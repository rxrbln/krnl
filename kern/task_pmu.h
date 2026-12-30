// Charge user-mode hardware counters to complete scheduler slices
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once
#include "internal.h"

#include "trace_writer.h"

namespace kern_int {
// Allocate only for task captures. Keep PerCpu and its cache layout unchanged.
struct TaskPmu {
    uint64_t base[7]{};
    uint64_t start = 0;
    uint32_t generation = 0;
    uint32_t tid = UINT32_MAX;
    bool owned = false, idle = false, fast = false;
};
inline kern::Vec<TaskPmu> task_pmus;

inline bool task_pmu_owned(hal::CpuId cpu) {
    return cpu < task_pmus.size() && task_pmus[cpu].owned;
}

// Only the tracing session that acquired the group can release it. A timed
// out mailbox still belongs to its target. Retry cleanup on stop or clear.
inline int32_t release_task_pmus() {
    int32_t error = 0;
    for (uint32_t cpu = 0; cpu < task_pmus.size(); ++cpu) {
        auto& pc = g_per_cpu[cpu];
        auto& state = task_pmus[cpu];
        if (!state.owned) continue;
        state.generation = 0;
        if (__atomic_load_n(&pc.reg_ack_seq, __ATOMIC_ACQUIRE) != pc.reg_req_seq) {
            error = abi::kErrBusy;
            continue;
        }
        if (__atomic_load_n(&pc.pmu_active, __ATOMIC_ACQUIRE)) {
            uint64_t val = 0;
            int32_t rc = cpu_reg_on(cpu, 0, &val, false, hal::PmuOp::kStop);
            if (rc < 0) {
                error = rc;
                continue;
            }
        }
        state.owned = false;
    }
    if (!error) task_pmus.release();
    return error;
}

inline int32_t validate_task_pmu_cpus(const char* s, size_t n) {
    uint32_t seen[64];
    size_t count = 0;
    for (size_t pos = 0;;) {
        size_t begin = pos;
        uint32_t cpu = 0;
        while (pos < n && s[pos] != ',') {
            unsigned d = s[pos++] - '0';
            if (d > 9 || cpu > (UINT32_MAX - d) / 10) return abi::kErrInval;
            cpu = cpu * 10 + d;
        }
        if (begin == pos) return abi::kErrInval;
        if (cpu >= g_cpu_limit || !g_online_cpus.test(cpu)) return abi::kErrNoEnt;
        for (size_t i = 0; i < count; ++i)
            if (seen[i] == cpu) return abi::kErrBusy;
        if (count < 64) seen[count++] = cpu;
        if (pos == n) return 0;
        ++pos;
    }
}

inline int32_t start_task_pmus(const char* s, size_t n) {
    if (!task_pmus.empty()) return abi::kErrBusy;
    if (int32_t rc = validate_task_pmu_cpus(s, n); rc < 0) return rc;
    if (!task_pmus.reserve(g_cpu_limit)) return abi::kErrNoMem;
    for (uint32_t i = 0; i < g_cpu_limit; ++i) task_pmus.push_back({});
    // The kernel lock serializes control. The caller rolls back the whole
    // list if any element fails, including a duplicate or a trailing comma.
    for (size_t pos = 0;;) {
        size_t begin = pos;
        uint32_t cpu = 0;
        while (pos < n && s[pos] != ',') {
            unsigned d = s[pos++] - '0';
            if (d > 9 || cpu > (UINT32_MAX - d) / 10) return abi::kErrInval;
            cpu = cpu * 10 + d;
        }
        if (begin == pos) return abi::kErrInval;
        if (cpu >= g_cpu_limit || !g_online_cpus.test(cpu)) return abi::kErrNoEnt;
        auto& pc = g_per_cpu[cpu];
        auto& state = task_pmus[cpu];
        if (state.owned || __atomic_load_n(&pc.reg_ack_seq, __ATOMIC_ACQUIRE) != pc.reg_req_seq ||
            __atomic_load_n(&pc.pmu_active, __ATOMIC_ACQUIRE)) return abi::kErrBusy;
        uint64_t val = 0;
        int32_t rc = cpu_reg_on(cpu, 0, &val, false, hal::PmuOp::kStart);
        state.owned = rc == abi::kErrTimedOut || __atomic_load_n(&pc.pmu_active, __ATOMIC_ACQUIRE);
        if (rc < 0) return rc;
        state.fast = g_hal->task_pmu_read != nullptr;
        state.generation = recorder::generation;
        state.tid = UINT32_MAX;
        state.idle = false;
        if (pos == n) return 0;
        ++pos;
    }
}

// Keep both paths in the raw counter domain, even if a hypervisor rejects
// RDPMC partway through a session. Retry the entire group on the slow path.
inline bool task_pmu_read(PerCpu& pc, TaskPmu& state, uint64_t* values) {
    using P = hal::PmuCounters;
    auto& p = pc.pmu;
    if (p.group != hal::PmuOp::kStart || !p.mask || !p.fixed_mask) return false;
    if (state.fast) {
        if (g_hal->task_pmu_read(values)) return true;
        state.fast = false;
    }
    if (g_hal->pmu(hal::PmuOp::kRead, p) != hal::kHwRegOk) return false;
    constexpr unsigned indices[] = {P::kInstructions, P::kCycles, P::kRefCycles, P::kRefs,
                                    P::kMisses, P::kBranches, P::kMispredicts};
    for (unsigned i = 0; i < 7; ++i) {
        const unsigned index = indices[i];
        values[i] = p.base[index] + p.value[index];
    }
    return true;
}

// Common slices fit three records. Preserve every bit for long slices.
inline void emit_task_slice(hal::CpuId cpu, uint64_t now, uint32_t tid, uint64_t duration, const uint64_t* v) {
    uint64_t bits = duration;
    for (unsigned i = 0; i < 7; ++i) bits |= v[i];
    // The kernel lock keeps the whole group contiguous in sequence order.
    // Reserve once, including when the physical slots wrap around the ring.
    auto& pc = g_per_cpu[cpu];
    if (pc.trace_records.empty()) return;
    const unsigned count = bits <= UINT32_MAX ? 3 : 8;
    const auto first = pc.trace_written;
    const auto seq = recorder::header.total + 1;
    pc.trace_written += count;
    recorder::header.total += count;
    auto* records = pc.trace_records.begin();
    auto put = [&](unsigned i, TraceEvent event, uint32_t a, uint32_t b, uint32_t c, uint8_t detail = 0) {
        records[(first + i) % recorder::capacity] = {now, seq + i, a, b, c, uint16_t(cpu), event, detail};
    };
    __builtin_prefetch(records + ((first + 8) % recorder::capacity), 1, 3);
    if (count == 3) {
        put(0, TraceEvent::PmuSlice, tid, duration, v[0]);
        put(1, TraceEvent::PmuCycles, v[1], v[2], v[3]);
        put(2, TraceEvent::PmuBranches, v[4], v[5], v[6]);
    } else {
        for (unsigned i = 0; i < 8; ++i) {
            uint64_t word = i ? v[i-1] : duration;
            put(i, TraceEvent::PmuWide, tid, word >> 32, uint32_t(word), i);
        }
    }
}

inline void task_pmu_switch(hal::CpuId cpu, uint32_t next, uint64_t now) {
    auto& pc = g_per_cpu[cpu];
    auto& state = task_pmus[cpu];
    // General counters exclude kernel execution. The switch-out reading
    // remains the baseline until the next task leaves idle.
    if (state.idle) {
        state.idle = next == UINT32_MAX;
        state.tid = next;
        state.start = now;
        return;
    }
    uint64_t values[7];
    if (!task_pmu_read(pc, state, values) || (state.tid != UINT32_MAX && now < state.start)) {
        recorder::emit(cpu, now, TraceEvent::PmuError, state.tid);
        state.generation = 0;
        return;
    }
    for (unsigned i = 0; i < 7; ++i) {
        const uint64_t value = values[i];
        values[i] = (value - state.base[i]) & (i < 3 ? pc.pmu.fixed_mask : pc.pmu.mask);
        state.base[i] = value;
    }
    if (state.tid != UINT32_MAX) emit_task_slice(cpu, now, state.tid, now - state.start, values);
    state.tid = next;
    state.idle = next == UINT32_MAX;
    state.start = now;
}

} // namespace kern_int
