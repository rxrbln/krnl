// Ends the wait of a server some time after an event, at no cost for the requests in between: a thread keeps the time
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "mem.h"
#include "ring_client.h"

namespace usr {

class WakeTimer {
public:
    // The timer lives as long as the server. nullptr: no memory
    static WakeTimer* make(abi::IoRing& ring, uint32_t ms) {
        WakeTimer* const t = usr::make<WakeTimer>();
        if (!t) return nullptr;
        t->ms_ = ms;
        if (thread_spawn(ring, reinterpret_cast<uintptr_t>(&WakeTimer::run), stack_start(t->stack_, sizeof(t->stack_)),
                         reinterpret_cast<uintptr_t>(t)) >= 0) return t;
        usr::free(t);
        return nullptr;
    }

    // It ends at most ms from now: one that runs already goes on.
    void start(abi::IoRing& ring) {
        if (__atomic_exchange_n(&running_, 1u, __ATOMIC_ACQ_REL) == 0u) (void)futex_wake(ring, &running_);
    }
    bool take_ended() { return __atomic_load_n(&ended_, __ATOMIC_ACQUIRE) != 0u && __atomic_exchange_n(&ended_, 0u, __ATOMIC_ACQ_REL) != 0u; }

    // For a kIpcRecvAny without another futex: also if the timer ended just before it
    void ends_wait(abi::Sqe& recv) const {
        recv.op_flags |= abi::kIpcRecvWakeFutex;
        recv.aux[2] = reinterpret_cast<uintptr_t>(&ended_);
        recv.offset = 0;
    }

    bool running() const { return __atomic_load_n(&running_, __ATOMIC_ACQUIRE) != 0u; }
    uint32_t ms() const { return ms_; }
    void end() { // in this order: an event that finds it running is not later than its end
        __atomic_store_n(&running_, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&ended_, 1u, __ATOMIC_RELEASE);
    }

private:
    static void run(uintptr_t arg) {
        WakeTimer& t = *reinterpret_cast<WakeTimer*>(arg);
        ring_init(t.ring_);
        for (;;) {
            while (!t.running()) (void)futex_wait(t.ring_, &t.running_, 0u);
            sleep_ms(t.ring_, t.ms_);
            t.end();
            (void)futex_wake(t.ring_, &t.ended_);
        }
    }

    abi::IoRing ring_;
    uint32_t running_ = 0, ended_ = 0, ms_ = 0;
    alignas(16) char stack_[4096];
};

} // namespace usr
