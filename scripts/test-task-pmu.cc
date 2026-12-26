// Test task PMU raw readings, fallback and wrapping counters
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "kern/task_pmu.h"
#include <assert.h>

using namespace kern_int;
static hal::HalOps ops{};
const hal::HalOps* kern_int::g_hal = &ops;
static bool fault;
static int probes;
static bool fast(uint64_t* values) {
    ++probes;
    for (unsigned i=0; i<7; ++i) {
        values[i] = (i < 3 ? 65535 : 255) - i;
        if (fault && i==3) return false;
    }
    return true;
}
static int32_t slow(hal::PmuOp op, hal::PmuCounters& p) {
    assert(op == hal::PmuOp::kRead);
    for (unsigned i=0; i<hal::PmuCounters::kCount; ++i) p.value[i] = 10 + i;
    return hal::kHwRegOk;
}

static PerCpu cpus[3]{};
PerCpu* kern_int::g_per_cpu = cpus;
uint32_t kern_int::g_cpu_limit = 3;
static bool timeout, fail_stop;
int32_t kern_int::cpu_reg_on(hal::CpuId cpu, uint32_t, uint64_t*, bool, hal::PmuOp op, bool) {
    auto& pc = cpus[cpu];
    if (op == hal::PmuOp::kStart) {
        assert(!pc.pmu_active);
        if (timeout) {
            pc.reg_req_seq = 1;
            return abi::kErrTimedOut;
        }
        pc.pmu_active = true;
    } else {
        assert(op == hal::PmuOp::kStop && pc.pmu_active);
        if (fail_stop) return abi::kErrBusy;
        pc.pmu_active = false;
    }
    return 0;
}

static void lifecycle() {
    recorder::generation = 9;
    cpus[2].pmu_active = true;
    const char* bad[] = {"", "0,", "0,0", "0,1,2", "0,3", "0,-1", "4294967296"};
    for (const char* s : bad) {
        assert(start_task_pmus(s, __builtin_strlen(s)) < 0);
        assert(!release_task_pmus());
        assert(!cpus[0].pmu_active && !cpus[1].pmu_active && cpus[2].pmu_active);
    }
    assert(!start_task_pmus("0,1", 3));
    assert(task_pmus[0].generation == 9 && task_pmus[1].owned);
    fail_stop = true;
    assert(release_task_pmus() < 0 && task_pmus[0].owned && !task_pmus[1].generation);
    fail_stop = false;
    assert(!release_task_pmus() && !release_task_pmus());
    timeout = true;
    assert(start_task_pmus("1", 1) == abi::kErrTimedOut);
    assert(release_task_pmus() == abi::kErrBusy && task_pmus[1].owned);
    cpus[1].pmu_active = true;
    cpus[1].reg_ack_seq = 1;
    assert(!release_task_pmus() && !cpus[1].pmu_active && cpus[2].pmu_active);
}

// Back one recorder ring with host memory and exercise groups straddling
// its last slot. The normal vector implementation handles the allocation.
static abi::TraceRecord ring[recorder::capacity];
alignas(64) static uint8_t task_buf[kern::Pmm::kPageSize * 4];
hal::PhysAddr kern::Pmm::alloc_contiguous(size_t pages, PageUse) {
    const size_t bytes = pages * kPageSize;
    if (bytes == sizeof(ring)) return reinterpret_cast<uintptr_t>(ring);
    assert(bytes <= sizeof(task_buf));
    return reinterpret_cast<uintptr_t>(task_buf);
}
void kern::Pmm::free_contiguous(hal::PhysAddr, size_t) {}

static void record_groups() {
    static kern::Pmm pmm{};
    kern::PageHeap::pmm = &pmm;
    auto& pc = cpus[0];
    constexpr auto n = recorder::capacity;
    assert(pc.trace_records.reserve(n));
    for (unsigned i = 0; i < n; ++i) assert(pc.trace_records.push_back({}));
    uint64_t values[] = {1, 2, 3, 4, 5, 6, 7};
    pc.trace_written = recorder::header.total = n - 1;
    emit_task_slice(0, 100, 7, 10, values);
    assert(ring[n-1].event == TraceEvent::PmuSlice && ring[n-1].sequence == n);
    assert(ring[0].event == TraceEvent::PmuCycles && ring[0].tid == 2);
    assert(ring[1].event == TraceEvent::PmuBranches && ring[1].value == 7);
    assert(pc.trace_written == n + 2 && recorder::header.total == n + 2);
    pc.trace_written = recorder::header.total = 2*n - 3;
    values[6] += 1ull << 36;
    emit_task_slice(0, 120, 8, 20, values);
    for (unsigned i = 0; i < 8; ++i) {
        auto& e = ring[(n - 3 + i) % n];
        assert(e.event == TraceEvent::PmuWide && e.detail == i && e.sequence == 2*n - 2 + i);
        assert(((uint64_t(e.request) << 32) | e.value) == (i ? values[i-1] : 20));
    }
    assert(pc.trace_written == 2*n + 5 && recorder::header.total == 2*n + 5);
    pc.trace_records.release();
}

int main() {
    record_groups();
    lifecycle();
    PerCpu pc{};
    ops.task_pmu_read = fast;
    ops.pmu = slow;
    TaskPmu state;
    state.fast = true;
    uint64_t before[7]{}, after[7]{};
    assert(!task_pmu_read(pc, state, before) && !probes);
    auto& p = pc.pmu;
    p.group = hal::PmuOp::kStart;
    p.mask = 255;
    p.fixed_mask = 65535;
    for (unsigned i=0; i<hal::PmuCounters::kCount; ++i) p.base[i] = i<6 ? 250 : 65530;
    assert(task_pmu_read(pc, state, before) && probes==1);
    // No user execution during idle. The next switch-in must reuse the
    // switch-out baseline, while a fresh session always samples first.
    cpus[0].pmu = p;
    assert(task_pmus.empty() && !task_pmu_owned(0));
    assert(task_pmus.push_back({}));
    task_pmus[0].fast = true;
    task_pmu_switch(0, 1, 100);
    task_pmu_switch(0, UINT32_MAX, 110);
    assert(probes == 3 && task_pmus[0].idle);
    task_pmu_switch(0, 2, 200);
    assert(probes == 3 && !task_pmus[0].idle && task_pmus[0].start == 200);
    task_pmu_switch(0, 3, 220);
    assert(probes == 4);
    task_pmus.release();
    probes = 1;
    fault = true;
    assert(task_pmu_read(pc, state, after) && !state.fast && probes==2);
    for (unsigned i=0; i<7; ++i) {
        uint64_t mask = i<3 ? p.fixed_mask : p.mask;
        unsigned index = i<3 ? i+6 : i-3;
        assert(((after[i]-before[i]) & mask) == 5 + index + i);
    }
    assert(task_pmu_read(pc, state, after) && probes==2);
    ops.pmu = [](hal::PmuOp, hal::PmuCounters&) -> int32_t { return hal::kHwRegFault; };
    assert(!task_pmu_read(pc, state, after));
}
