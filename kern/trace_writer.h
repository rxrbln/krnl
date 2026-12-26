// Record kernel events in per-CPU trace buffers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once
#include "internal.h"

namespace kern_int {
namespace recorder {
void freeze();
inline constexpr uint32_t capacity = 4096;
inline abi::TraceHeader header{abi::kTraceMagic, 0, 0, 0, 0};
inline uint32_t generation;
inline uint32_t wake_limit_us;
inline bool freeze_fault;
inline uint32_t sample_limit;
inline bool raw_tsc;
inline uint64_t stamp() {
#ifdef __x86_64__
    // Only for opt-in profiling. No serialization fence, so these timestamps
    // may move relative to nearby instructions. Sequence orders the records.
    if (raw_tsc) {
        uint32_t lo, hi;
        asm volatile("rdtsc" : "=a"(lo), "=d"(hi) : : "memory");
        return (static_cast<uint64_t>(hi) << 32) | lo;
    }
#endif
    return g_hal->timer_now();
}

// Select the same subset at every IPC hook, including out-of-order replies.
// The multiplicative hash avoids repeatedly picking one slot of a batch.
inline bool selected(uint32_t request) {
    return trace_mode == TraceMode::Full || request * 2654435769u <= sample_limit;
}

// Events belonging to one transition share a timestamp. Sequence numbers
// preserve their order even when the timer has coarse resolution.
inline void emit(hal::CpuId cpu, uint64_t now, TraceEvent event, uint32_t tid, uint32_t request = 0,
                 uint32_t value = 0, uint8_t detail = 0) {
    auto& pc = g_per_cpu[cpu];
    if (pc.trace_records.empty()) return;
    const auto i = pc.trace_written++;
    auto* const records = pc.trace_records.begin();
    __builtin_prefetch(records + ((i + 8) % capacity), 1, 3);
    records[i % capacity] = {now, ++header.total, tid, request, value, static_cast<uint16_t>(cpu), event, detail};
}

inline void trace_reply(Task& t, uint32_t request, int32_t status) {
    if (!selected(request)) return;
    const uint64_t now = stamp();
    emit(g_trace_cpu, now, TraceEvent::Reply, t.id, request, status);
    // A partial batch reply is not a wakeup. In IPC mode any sampled
    // completion in the batch needs the client's eventual resume event.
    if (trace_mode == TraceMode::Ipc || !t.batch_count || t.batch_done + 1 == t.batch_count) {
        t.trace_ready_at = now;
        t.trace_generation = generation;
    }
}

inline void trace_wake(Task& t, uint64_t submitted) {
    // The submission and the wake of its waiting server are one transition.
    const uint64_t now = submitted ? submitted : (t.trace_generation == generation ? t.trace_ready_at : stamp());
    emit(g_trace_cpu, now, TraceEvent::Wake, t.id);
    if (wake_limit_us) {
        t.trace_ready_at = now;
        t.trace_generation = generation;
    } else t.trace_generation = 0;
}

inline void trace_switch(hal::CpuId cpu, Task* next, const Task* previous) {
    if (trace_mode == TraceMode::Ipc) {
        if (next && next->trace_generation == generation) {
            next->trace_generation = 0;
            emit(cpu, stamp(), TraceEvent::Resume, next->id);
        }
        return;
    }
    const uint64_t now = stamp();
    if (previous && previous->state == TaskState::kBlocked) {
        const Task& t = *previous;
        const uint8_t reason = t.blocked_req_id || t.batch_count ? 11 : t.blocked_irq != -1 ? 12 :
                               t.sleep_until ? 13 : static_cast<uint8_t>(t.wait_kind);
        emit(cpu, now, TraceEvent::Block, t.id, t.blocked_req_id, 0, reason);
    }
    emit(cpu, now, TraceEvent::Switch, next ? next->id : UINT32_MAX, 0, previous ? previous->id : UINT32_MAX);
    if (!next || next->trace_generation != generation) return;
    next->trace_generation = 0;
    if (!wake_limit_us || now < next->trace_ready_at) return;
    const uint64_t us = timer_to_us(now - next->trace_ready_at);
    if (us >= wake_limit_us) {
        emit(cpu, now, TraceEvent::SlowWake, next->id, wake_limit_us, us > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(us));
        freeze();
    }
}

inline void trace_service(const ServiceEndpoint& svc, const abi::IpcMsg& msg, uint32_t endpoint) {
    if (!selected(msg.req_id)) return;
    const auto cpu = g_trace_cpu;
    const uint32_t tid = g_tasks[g_per_cpu[cpu].current_idx].id;
    const uint64_t now = stamp();
    if (svc.trace_device != TraceEvent{})
        emit(cpu, now, svc.trace_device, tid, msg.req_id, msg.len, msg.op);
    emit(cpu, now, TraceEvent::Receive, tid, msg.req_id, endpoint, msg.op);
}

}
using recorder::trace_reply;
using recorder::trace_wake;
using recorder::trace_switch;
using recorder::trace_service;
} // namespace kern_int
