// Freestanding SMP spinlock for microkernel synchronization
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace kern {

inline void cpu_relax() {
#if defined(__x86_64__) || defined(__i386__)
    asm volatile("pause" ::: "memory");
#elif defined(__aarch64__)
    asm volatile("yield" ::: "memory");
#elif defined(__riscv)
    asm volatile("nop" ::: "memory");
#else
    asm volatile("" ::: "memory");
#endif
}

class SpinLock {
public:
    constexpr SpinLock() = default;

    void lock() {
        const uint16_t my = static_cast<uint16_t>(__atomic_fetch_add(&raw_, kNextInc, __ATOMIC_RELAXED) >> 16);
        while (serving_load() != my) {
            cpu_relax();
        }
    }

    template <typename PollFn>
    void lock_polling(PollFn&& poll, uintptr_t* spin_counter = nullptr) {
        const uint16_t my = static_cast<uint16_t>(__atomic_fetch_add(&raw_, kNextInc, __ATOMIC_RELAXED) >> 16);
        uintptr_t spins = 0;
        while (serving_load() != my) {
            poll();
            ++spins;
            cpu_relax();
        }
        if (spins > 0 && spin_counter != nullptr) {
            __atomic_fetch_add(spin_counter, spins, __ATOMIC_RELAXED);
        }
    }

    bool try_lock() {
        Ticket cur{__atomic_load_n(&raw_, __ATOMIC_RELAXED)};
        if (cur.p.serving != cur.p.next) return false;
        Ticket want = cur;
        want.p.next = static_cast<uint16_t>(want.p.next + 1u);
        return __atomic_compare_exchange_n(&raw_, &cur.raw, want.raw, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED);
    }

    void unlock() {
        const uint16_t cur = static_cast<uint16_t>(__atomic_load_n(&raw_, __ATOMIC_RELAXED));
        __atomic_store_n(&serving_slot(), static_cast<uint16_t>(cur + 1u), __ATOMIC_RELEASE);
    }

    void reset() {
        __atomic_store_n(&raw_, 0u, __ATOMIC_RELAXED);
    }

    bool is_locked() const {
        const Ticket t{__atomic_load_n(&raw_, __ATOMIC_RELAXED)};
        return t.p.serving != t.p.next;
    }

private:
    static constexpr uint32_t kNextInc = 0x10000u;
    union Ticket {
        uint32_t raw;
#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
        struct { uint16_t next, serving; } p;
#else
        struct { uint16_t serving, next; } p;
#endif
    };
    uint16_t serving_load() const {
        return static_cast<uint16_t>(__atomic_load_n(&raw_, __ATOMIC_ACQUIRE));
    }
    volatile uint16_t& serving_slot() const {
        auto* halves = reinterpret_cast<volatile uint16_t*>(&raw_);
#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
        return halves[1];
#else
        return halves[0];
#endif
    }

    alignas(64) mutable volatile uint32_t raw_ = 0u;
};

class SpinLockGuard {
public:
    explicit SpinLockGuard(SpinLock& lock) : lock_(lock) { lock_.lock(); }
    ~SpinLockGuard() { lock_.unlock(); }
    SpinLockGuard(const SpinLockGuard&) = delete;
    SpinLockGuard& operator=(const SpinLockGuard&) = delete;

private:
    SpinLock& lock_;
};

} // namespace kern
