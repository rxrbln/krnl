// Control and read system-wide trace captures through /proc/trace
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "internal.h"
#include "trace_writer.h"
#include "task_pmu.h"

namespace kern_int {
// Only paths holding the kernel lock may emit. In particular,
// never call from the unlocked timer fast path. The same lock serializes
// control and reads, so a sequence also orders equal timestamps across CPUs.
alignas(64) TraceMode trace_mode;
hal::CpuId g_trace_cpu;
using namespace recorder;
void recorder::trace_switch(hal::CpuId cpu, Task* next, const Task* previous) {
    const bool pmu = !task_pmus.empty() && task_pmus[cpu].generation == generation;
    const bool ipc = trace_mode == TraceMode::Ipc;
    const bool resume = next && next->trace_generation == generation;
    if (ipc && !resume && !pmu) return;
    const uint64_t now = stamp();
    if (pmu) task_pmu_switch(cpu, next ? next->id : UINT32_MAX, now);
    if (ipc) {
        if (resume) {
            next->trace_generation = 0;
            emit(cpu, now, TraceEvent::Resume, next->id);
        }
        return;
    }
    if (previous && previous->state == TaskState::kBlocked) {
        const Task& t = *previous;
        const uint8_t reason = t.blocked_req_id || t.batch_count ? 11 : t.blocked_irq != -1 ? 12 :
                               t.sleep_until ? 13 : static_cast<uint8_t>(t.wait_kind);
        emit(cpu, now, TraceEvent::Block, t.id, t.blocked_req_id, 0, reason);
    }
    emit(cpu, now, TraceEvent::Switch, next ? next->id : UINT32_MAX, 0, previous ? previous->id : UINT32_MAX);
    if (!resume) return;
    next->trace_generation = 0;
    if (!wake_limit_us || now < next->trace_ready_at) return;
    const uint64_t us = timer_to_us(now - next->trace_ready_at);
    if (us >= wake_limit_us) {
        emit(cpu, now, TraceEvent::SlowWake, next->id, wake_limit_us, us > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(us));
        (void)freeze();
    }
}

int32_t recorder::freeze() {
    header.state = 2;
    trace_mode = TraceMode::Off;
    if (++generation == 0) ++generation;
    return release_task_pmus();
}

uint64_t record_trace(TraceEvent event, uint32_t tid, uint32_t request, uint32_t value, uint8_t detail) {
    if (trace_mode == TraceMode::Ipc) {
        switch (event) {
        case TraceEvent::Submit: case TraceEvent::Batch: case TraceEvent::Async:
        case TraceEvent::Timeout: case TraceEvent::Cancel:
        case TraceEvent::SwapSubmit: case TraceEvent::SwapComplete:
            if (!selected(request)) return 0;
            break;
        case TraceEvent::Exit: case TraceEvent::Marker: break;
        default: return 0;
        }
    }
    const auto cpu = g_trace_cpu;
    const uint64_t now = stamp();
    emit(cpu, now, event, tid, request, value, detail);
    if (event == TraceEvent::FatalFault && freeze_fault) {
        emit(cpu, now, TraceEvent::FaultFreeze, tid, 0, value, detail);
        freeze();
    }
    return now;
}

// Classify once at registration. Paths and message contents stay out of the capture.
TraceEvent trace_device(const ServiceEndpoint& svc) {
    const auto& path = svc.path;
    if (str_starts_with(path.data(), path.size(), "/dev/blk") || str_eq(path.data(), path.size(), "/disk0"))
        return TraceEvent::Storage;
    if (str_starts_with(path.data(), path.size(), "/dev/net") || str_starts_with(path.data(), path.size(), "/dev/ether"))
        return TraceEvent::Network;
    return {};
}

static bool number(const char* s, size_t n, uint32_t& value) {
    value = 0;
    for (size_t i = 0; i < n; ++i) {
        const unsigned digit = s[i] - '0';
        if (digit > 9 || value > (UINT32_MAX - digit) / 10) return false;
        value = value * 10 + digit;
    }
    return n != 0;
}

static void clear_trace() {
    trace_mode = TraceMode::Off;
    if (++generation == 0) ++generation;
    header = {abi::kTraceMagic, 0, g_boot->timer_freq_hz, 0, 0};
    for (uint32_t c = 0; c < g_cpu_limit; ++c) {
        g_per_cpu[c].trace_records.release();
        g_per_cpu[c].trace_written = 0;
    }
}

int32_t trace_control(Task* t, const abi::Sqe& sqe) {
    if constexpr (!kHasTrace) return abi::kErrNotImpl;
    if (t->uid && !(t->caps & kCapSuper)) return abi::kErrPerm;
    char cmd[128];
    size_t n = 0;
    if (sqe.len > sizeof(cmd) || !write_payload(t, sqe, cmd, sizeof(cmd), n)) return abi::kErrInval;
    if (n && cmd[n - 1] == '\n') --n;
    uint32_t arg = 0;
    if (str_starts_with(cmd, n, "mark ")) {
        if (!tracing() || !number(cmd + 5, n - 5, arg)) return abi::kErrInval;
        trace(TraceEvent::Marker, t->id, 0, arg);
    } else if (str_eq(cmd, n, "stop")) {
        if (int32_t rc = tracing() ? freeze() : release_task_pmus(); rc < 0) return rc;
    } else if (str_eq(cmd, n, "clear")) {
        if (tracing()) return abi::kErrBusy;
        if (int32_t rc = release_task_pmus(); rc < 0) return rc;
        clear_trace();
    } else {
        const char* cpus = nullptr;
        size_t length = 0;
        for (size_t i = 5; i + 5 <= n; ++i) {
            if (!str_starts_with(cmd + i, n - i, " pmu ")) continue;
            cpus = cmd + i + 5;
            length = n - i - 5;
            n = i;
            break;
        }
        const bool tsc = str_eq(cmd, n, "start tsc");
        const bool fault = str_eq(cmd, n, "start fault");
        const bool ipc = str_starts_with(cmd, n, "start ipc ");
        if (ipc) {
            if (!number(cmd + 10, n - 10, arg) || !arg || arg > 65536) return abi::kErrInval;
        } else if (str_starts_with(cmd, n, "start wake ")) {
            if (!number(cmd + 11, n - 11, arg) || !arg) return abi::kErrInval;
        } else if (!fault && !tsc && !str_eq(cmd, n, "start")) return abi::kErrInval;
        if (header.state) return abi::kErrBusy;
        if (cpus) {
            if (int32_t rc = validate_task_pmu_cpus(cpus, length); rc < 0) return rc;
        }
        if (int32_t rc = release_task_pmus(); rc < 0) return rc;
        const uint64_t hz = tsc && g_hal->trace_tsc_hz ? g_hal->trace_tsc_hz() : 0;
        if (tsc && !hz) return abi::kErrNotImpl;
        clear_trace();
        for (uint32_t c = g_online_cpus.next(0); c != kern::CpuSet::kNone; c = g_online_cpus.next(c + 1)) {
            auto& records = g_per_cpu[c].trace_records;
            if (!records.reserve(capacity)) {
                clear_trace();
                return abi::kErrNoMem;
            }
            for (uint32_t i = 0; i < capacity; ++i) records.push_back({});
        }
        if (cpus) {
            int32_t rc = start_task_pmus(cpus, length);
            if (rc < 0) {
                int32_t cleanup = release_task_pmus();
                clear_trace();
                return cleanup < 0 ? cleanup : rc;
            }
        }
        wake_limit_us = ipc ? 0 : arg;
        freeze_fault = fault;
        raw_tsc = tsc;
        if (tsc) header.hz = hz;
        g_trace_cpu = current_cpu();
        header.state = 1;
        trace_mode = ipc ? TraceMode::Ipc : TraceMode::Full;
        if (ipc) {
            sample_limit = UINT32_MAX / arg;
            emit(g_trace_cpu, stamp(), TraceEvent::IpcSample, t->id, 0, arg);
        }
    }
    return static_cast<int32_t>(sqe.len);
}

// Header followed by physical ring slots. Only initialized records are
// exposed. The decoder sorts by sequence; no linearization buffer needed.
int32_t trace_read(Task* t, FdEntry& fd, const abi::Sqe& sqe) {
    if constexpr (!kHasTrace) return abi::kErrNotImpl;
    if (t->uid && !(t->caps & kCapSuper)) return abi::kErrPerm;
    uint64_t off = sqe.aux[1];
    if (!off) fd.epoch = generation;
    if (fd.epoch != generation) return abi::kErrReset;
    if (off < sizeof(header)) {
        uint64_t kept = 0;
        for (uint32_t c = 0; c < g_cpu_limit; ++c) {
            const auto n = g_per_cpu[c].trace_written;
            kept += n < capacity ? n : capacity;
        }
        header.lost = header.total - kept;
        return emit_read_result(sqe, &header, sizeof(header), false);
    }
    if (header.state != 2) return 0;
    off -= sizeof(header);
    for (uint32_t c = 0; c < g_cpu_limit; ++c) {
        const auto& pc = g_per_cpu[c];
        const size_t bytes = (pc.trace_written < capacity ? pc.trace_written : capacity) * sizeof(abi::TraceRecord);
        if (off < bytes) return emit_read_span(sqe, reinterpret_cast<const uint8_t*>(pc.trace_records.begin()) + off, bytes - off, false);
        off -= bytes;
    }
    return 0;
}
}
