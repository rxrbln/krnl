// vrtl: VirtIO devices whose threads carry out several requests at once, of any queue
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_workers.h"

namespace vrtl {

void VirtioWorkers::work_signal(uint32_t threads) {
    __atomic_add_fetch(&_doorbell, 1u, __ATOMIC_SEQ_CST);
    if (__atomic_load_n(&_waiting, __ATOMIC_SEQ_CST)) futex_wake(_doorbell, threads);
}

void VirtioWorkers::work_wait(uint32_t seen) {
    __atomic_add_fetch(&_waiting, 1u, __ATOMIC_SEQ_CST);
    while (__atomic_load_n(&_doorbell, __ATOMIC_SEQ_CST) == seen) futex_wait(_doorbell, seen);
    __atomic_sub_fetch(&_waiting, 1u, __ATOMIC_SEQ_CST);
}

void VirtioWorkers::start() {
    for (uint32_t i = 0; i < _thread_count; ++i) _threads[i].start<VirtioWorkers, &VirtioWorkers::work>(*this);
}

void VirtioWorkers::stop() {
    unregister_ioevents();
    if (__atomic_exchange_n(&_stopping, true, __ATOMIC_SEQ_CST)) return;
    work_signal(0);
    for (uint32_t i = 0; i < _thread_count; ++i) _threads[i].join();
}

// running() is false: no thread takes another request.
void VirtioWorkers::reset() {
    for (uint32_t i = 0; i < queues(); ++i) {
        Guard guard(queue(i).mutex);
        __atomic_store_n(&_queue_slots[i].asked, uint8_t{0}, __ATOMIC_RELEASE);
    }
    for (uint32_t busy; (busy = __atomic_load_n(&_busy, __ATOMIC_SEQ_CST)) != 0;) futex_wait(_busy, busy);
}

void VirtioWorkers::work() {
    const uint32_t nq = queues();
    if (!nq) return;
    uint32_t start = __atomic_fetch_add(&_worker_next, 1u, __ATOMIC_RELAXED) % nq;
    Chain chain;
    while (!__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) {
        const uint32_t seen = work_count();
        bool any = false;
        auto drain = [&](uint32_t i) -> bool {
            if (!take(i, chain)) return false;
            any = true;
            uint32_t pending = 0;
            for (;;) {
                const uint16_t head = chain.head();
                const size_t written = request(i, chain);
                if (!finish_and_take(i, head, written, chain, pending)) break;
            }
            return true;
        };
        if (nq <= 64u) {
            for (uint32_t w = 0; w < (nq > 32u ? 2u : 1u); ++w) {
                uint32_t mask = __atomic_exchange_n(&_notified[w], 0u, __ATOMIC_ACQ_REL);
                while (mask) {
                    const uint32_t i = w * 32u + static_cast<uint32_t>(__builtin_ctz(mask));
                    mask &= mask - 1u;
                    if (i < nq) (void)drain(i);
                }
            }
        }
        if (!any) {
            for (uint32_t k = 0; k < nq && !__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE); ++k) (void)drain((start + k) % nq);
        }
        if (any) {
            start = (start + 1u) % nq;
            continue;
        }
        if (__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) break;
        __atomic_add_fetch(&_idle, 1u, __ATOMIC_SEQ_CST);
        bool waits = false;
        for (uint32_t k = 0; k < nq && running() && !__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE); ++k) {
            const uint32_t i = (start + k) % nq;
            ActiveSlot& slot = _queue_slots[i];
            if (__atomic_load_n(&slot.active, __ATOMIC_ACQUIRE) || __atomic_load_n(&slot.asked, __ATOMIC_ACQUIRE)) continue;
            Guard guard(queue(i).mutex);
            if (!running() || __atomic_load_n(&slot.active, __ATOMIC_ACQUIRE) || __atomic_load_n(&slot.asked, __ATOMIC_RELAXED)) continue;
            const bool more = queue(i).ask(_vm, true);
            if (!more && queue(i).enabled) __atomic_store_n(&slot.asked, uint8_t{1}, __ATOMIC_RELEASE);
            waits |= more;
        }
        if (!waits && !__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE)) work_wait(seen);
        __atomic_sub_fetch(&_idle, 1u, __ATOMIC_SEQ_CST);
    }
}

bool VirtioWorkers::take(uint32_t i, Chain& chain) {
    bool wake_peer = false;
    {
        Virtqueue& q = queue(i);
        Guard guard(q.mutex);
        if (__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE) || !running() || !q.pop(_vm, chain)) return false;
        (void)q.ask(_vm, false);
        __atomic_store_n(&_queue_slots[i].asked, uint8_t{0}, __ATOMIC_RELEASE);
        __atomic_add_fetch(&_queue_slots[i].active, 1u, __ATOMIC_SEQ_CST);
        __atomic_add_fetch(&_busy, 1u, __ATOMIC_SEQ_CST);
        wake_peer = __atomic_load_n(&_idle, __ATOMIC_RELAXED) && q.waiting(_vm);
    }
    if (wake_peer) work_signal(1);
    return true;
}

bool VirtioWorkers::finish_and_take(uint32_t i, uint16_t head, size_t written, Chain& next, uint32_t& pending) {
    constexpr uint32_t kMaxBatch = 16;
    bool fire_irq = false;
    uint16_t irq_vec = 0;
    bool wake_peer = false;
    bool took = false;
    {
        Virtqueue& q = queue(i);
        Guard guard(q.mutex);
        q.put(_vm, head, written);
        if (++pending >= kMaxBatch) {
            q.publish(_vm);
            if (running()) fire_irq = prepare_interrupt(i, irq_vec);
            pending = 0;
        }
        const bool alive = !__atomic_load_n(&_stopping, __ATOMIC_ACQUIRE) && running();
        if (alive && q.pop(_vm, next)) {
            wake_peer = __atomic_load_n(&_idle, __ATOMIC_RELAXED) && q.waiting(_vm);
            took = true;
        } else {
            if (pending) {
                q.publish(_vm);
                if (running()) fire_irq |= prepare_interrupt(i, irq_vec);
                pending = 0;
            }
            if (__atomic_sub_fetch(&_queue_slots[i].active, 1u, __ATOMIC_SEQ_CST) == 0u && alive) {
                const bool more = q.ask(_vm, true);
                if (more && running() && q.pop(_vm, next)) {
                    __atomic_add_fetch(&_queue_slots[i].active, 1u, __ATOMIC_SEQ_CST);
                    (void)q.ask(_vm, false);
                    __atomic_store_n(&_queue_slots[i].asked, uint8_t{0}, __ATOMIC_RELEASE);
                    wake_peer = __atomic_load_n(&_idle, __ATOMIC_RELAXED) && q.waiting(_vm);
                    took = true;
                } else {
                    __atomic_store_n(&_queue_slots[i].asked, uint8_t{1}, __ATOMIC_RELEASE);
                }
            }
        }
    }
    // Issue interrupt syscall and futex_wake strictly outside q.mutex.
    if (fire_irq) fire_interrupt(irq_vec);
    if (wake_peer) work_signal(1);
    if (took) return true;
    if (__atomic_sub_fetch(&_busy, 1u, __ATOMIC_SEQ_CST) == 0 && !running()) futex_wake(_busy);
    return false;
}

} // namespace vrtl
