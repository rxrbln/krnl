// The atomic operations that GCC calls for PA-RISC 1.1, which has no compare and exchange, and its 64-bit and bit helpers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <stddef.h>
#include <stdint.h>

#include "abi/hppa.h"

namespace {

#ifdef KRNL_KERNEL
// SMP-safe kernel atomics using a cache-line-aligned table of PA-RISC ldcw spinlocks.
// Unlocked = 1, locked = 0. Interrupts are masked while holding a slot lock.
struct alignas(64) KernelAtomicLock {
    uint32_t word = 1;
};
constexpr size_t kAtomicLockSlots = 64;
KernelAtomicLock g_atomic_locks[kAtomicLockSlots];

inline KernelAtomicLock& atomic_lock_for(const volatile void* p) {
    const uintptr_t h = reinterpret_cast<uintptr_t>(p) >> 3;
    return g_atomic_locks[(h ^ (h >> 6)) & (kAtomicLockSlots - 1)];
}

inline uint32_t atomic_lock_acquire(KernelAtomicLock& lock) {
    uint32_t old_psw = 0;
    asm volatile("rsm 1, %0" : "=r"(old_psw) :: "memory");
    volatile uint32_t* const wp = &lock.word;
    for (;;) {
        uint32_t v = 0;
#ifdef __LP64__
        asm volatile("ldcw,co 0(%1), %0" : "=r"(v) : "r"(wp) : "memory");
#else
        asm volatile("ldcw 0(%1), %0" : "=r"(v) : "r"(wp) : "memory");
#endif
        if (v != 0) break;
        while (*wp == 0) asm volatile("" ::: "memory");
    }
    asm volatile("sync" ::: "memory");
    return old_psw;
}

inline void atomic_lock_release(KernelAtomicLock& lock, uint32_t old_psw) {
    asm volatile("sync" ::: "memory");
    *static_cast<volatile uint32_t*>(&lock.word) = 1;
    asm volatile("sync" ::: "memory");
    if (old_psw & 1u) asm volatile("ssm 1, %%r0" ::: "memory");
}

template <typename T>
inline T cas(volatile T* p, T is, T now) {
    KernelAtomicLock& lock = atomic_lock_for(p);
    const uint32_t psw = atomic_lock_acquire(lock);
    const T seen = *p;
    if (seen == is) *p = now;
    atomic_lock_release(lock, psw);
    return seen;
}
inline uint32_t word_cas(volatile uint32_t* p, uint32_t is, uint32_t now) { return cas(p, is, now); }
inline uint64_t double_cas(volatile uint64_t* p, uint64_t is, uint64_t now) { return cas(p, is, now); }
#ifdef __LP64__
inline uint64_t load_double(const volatile void* p) {
    const uint64_t v = *static_cast<const volatile uint64_t*>(p);
    asm volatile("sync" ::: "memory");
    return v;
}
inline void store_double(volatile void* p, uint64_t v) {
    asm volatile("sync" ::: "memory");
    *static_cast<volatile uint64_t*>(p) = v;
    asm volatile("sync" ::: "memory");
}
#else
// 32-bit kernel runs with -mdisable-fpregs, so 64-bit loads/stores serialize via the same ldcw lock.
inline uint64_t load_double(const volatile void* p) {
    KernelAtomicLock& lock = atomic_lock_for(p);
    const uint32_t psw = atomic_lock_acquire(lock);
    const uint64_t v = *static_cast<const volatile uint64_t*>(p);
    atomic_lock_release(lock, psw);
    return v;
}
inline void store_double(volatile void* p, uint64_t v) {
    KernelAtomicLock& lock = atomic_lock_for(p);
    const uint32_t psw = atomic_lock_acquire(lock);
    *static_cast<volatile uint64_t*>(p) = v;
    atomic_lock_release(lock, psw);
}
#endif
#else
// SMP-safe userland CAS via fast kernel break traps (hashed by physical address, safe across CPUs & MAP_SHARED):
//   break 9, 0  (32-bit CAS): r26=ptr, r25=expected, r24=desired -> r28=seen
//   break 10, 0 (64-bit CAS):
//     64-bit: r26=ptr, r25=expected, r24=desired -> r28=seen
//     32-bit: r26=ptr, r25=exp_hi, r24=exp_lo, r23=des_hi, r22=des_lo -> r28=seen_hi, r29=seen_lo
inline uint32_t word_cas(volatile uint32_t* p, uint32_t is, uint32_t now) {
    register volatile uint32_t* r26 asm("r26") = p;
    register uint32_t r25 asm("r25") = is;
    register uint32_t r24 asm("r24") = now;
    register uint32_t r28 asm("r28");
    asm volatile("break 9, 0" : "=r"(r28) : "r"(r26), "r"(r25), "r"(r24) : "memory");
    return r28;
}
#ifdef __LP64__
inline uint64_t load_double(const volatile void* p) {
    const uint64_t v = *static_cast<const volatile uint64_t*>(p);
    asm volatile("sync" ::: "memory");
    return v;
}
inline void store_double(volatile void* p, uint64_t v) {
    asm volatile("sync" ::: "memory");
    *static_cast<volatile uint64_t*>(p) = v;
    asm volatile("sync" ::: "memory");
}
inline uint64_t double_cas(volatile uint64_t* p, uint64_t is, uint64_t now) {
    register volatile uint64_t* r26 asm("r26") = p;
    register uint64_t r25 asm("r25") = is;
    register uint64_t r24 asm("r24") = now;
    register uint64_t r28 asm("r28");
    asm volatile("break 10, 0" : "=r"(r28) : "r"(r26), "r"(r25), "r"(r24) : "memory");
    return r28;
}
#else
// A floating-point register loads and stores two words in one atomic instruction
union Double {
    uint64_t bits;
    double f;
};
inline uint64_t load_double(const volatile void* p) {
    Double d;
    asm volatile("fldds 0(%1),%0\n\tsync" : "=f"(d.f) : "r"(p) : "memory");
    return d.bits;
}
inline void store_double(volatile void* p, uint64_t v) {
    const Double d{v};
    asm volatile("sync\n\tfstds %0,0(%1)\n\tsync" : : "f"(d.f), "r"(p) : "memory");
}
inline uint64_t double_cas(volatile uint64_t* p, uint64_t is, uint64_t now) {
    register volatile uint64_t* r26 asm("r26") = p;
    register uint32_t r25 asm("r25") = static_cast<uint32_t>(is >> 32);
    register uint32_t r24 asm("r24") = static_cast<uint32_t>(is);
    register uint32_t r23 asm("r23") = static_cast<uint32_t>(now >> 32);
    register uint32_t r22 asm("r22") = static_cast<uint32_t>(now);
    register uint32_t r28 asm("r28");
    register uint32_t r29 asm("r29");
    asm volatile("break 10, 0" : "=r"(r28), "=r"(r29) : "r"(r26), "r"(r25), "r"(r24), "r"(r23), "r"(r22) : "memory");
    return (static_cast<uint64_t>(r28) << 32) | r29;
}
#endif
#endif

template <typename T, typename Op>
inline T two_words(volatile void* p, Op op) {
    for (;;) {
        const T old = load_double(p);
        T now = old;
        if (!op(now) || double_cas(static_cast<volatile uint64_t*>(p), old, now) == old) return old;
    }
}

} // namespace

#include "word_atomic.h"

// GCC calls the older names, too
#define SYNC_FETCH(size, type, name, op)                                                                             \
    extern "C" type __sync_fetch_and_##name##_##size(volatile void* p, type v) { return __atomic_fetch_##name##_##size(p, v, 0); } \
    extern "C" type __sync_##name##_and_fetch_##size(volatile void* p, type v) {                                     \
        return static_cast<type>(__atomic_fetch_##name##_##size(p, v, 0) op v);                                      \
    }
#define ATOMICS(size, type)                                                                                          \
    ATOMIC_PART(size, type)                                                                                          \
    SYNC_FETCH(size, type, add, +)                                                                                   \
    SYNC_FETCH(size, type, sub, -)                                                                                   \
    SYNC_FETCH(size, type, and, &)                                                                                   \
    SYNC_FETCH(size, type, or, |)                                                                                    \
    SYNC_FETCH(size, type, xor, ^)                                                                                   \
    extern "C" type __sync_lock_test_and_set_##size(volatile void* p, type v) { return __atomic_exchange_##size(p, v, 0); } \
    extern "C" type __sync_val_compare_and_swap_##size(volatile void* p, type is, type now) {                        \
        __atomic_compare_exchange_##size(p, &is, now, false, 0, 0);                                                  \
        return is;                                                                                                   \
    }
ATOMICS(1, uint8_t)
ATOMICS(2, uint16_t)
ATOMICS(4, uint32_t)
ATOMICS(8, uint64_t)

// SMP-safe atomic loads and stores with PA-RISC sync barrier when ordered
#define ATOMIC_ACCESS(size, type)                                                                                    \
    extern "C" type __atomic_load_##size(const volatile void* p, int mo) {                                           \
        const type v = *static_cast<const volatile type*>(p);                                                        \
        if (mo != __ATOMIC_RELAXED) asm volatile("sync" ::: "memory");                                               \
        return v;                                                                                                    \
    }                                                                                                                \
    extern "C" void __atomic_store_##size(volatile void* p, type v, int mo) {                                        \
        if (mo != __ATOMIC_RELAXED) asm volatile("sync" ::: "memory");                                               \
        *static_cast<volatile type*>(p) = v;                                                                         \
        if (mo == __ATOMIC_SEQ_CST) asm volatile("sync" ::: "memory");                                               \
    }
ATOMIC_ACCESS(1, uint8_t)
ATOMIC_ACCESS(2, uint16_t)
ATOMIC_ACCESS(4, uint32_t)

extern "C" {

#ifdef KRNL_KERNEL
uint32_t hppa_kernel_cas32(volatile uint32_t* p, uint32_t is, uint32_t now) { return word_cas(p, is, now); }
uint64_t hppa_kernel_cas64(volatile uint64_t* p, uint64_t is, uint64_t now) { return double_cas(p, is, now); }
#endif

uint64_t __atomic_load_8(const volatile void* p, int) { return load_double(p); }
void __atomic_store_8(volatile void* p, uint64_t v, int) { store_double(p, v); }
uint64_t __sync_load_8(const volatile void* p) { return load_double(p); }
void __sync_store_8(volatile void* p, uint64_t v) { store_double(p, v); }
void __sync_synchronize() { asm volatile("sync" ::: "memory"); }

uint64_t __muldi3(uint64_t a, uint64_t b) {
    const uint32_t a_lo = static_cast<uint32_t>(a);
    const uint32_t a_hi = static_cast<uint32_t>(a >> 32);
    const uint32_t b_lo = static_cast<uint32_t>(b);
    const uint32_t b_hi = static_cast<uint32_t>(b >> 32);
    const uint32_t a0 = a_lo & 0xFFFFu, a1 = a_lo >> 16;
    const uint32_t b0 = b_lo & 0xFFFFu, b1 = b_lo >> 16;
    const uint32_t p00 = a0 * b0;
    const uint32_t p01 = a0 * b1;
    const uint32_t p10 = a1 * b0;
    const uint32_t p11 = a1 * b1;
    const uint32_t mid = (p00 >> 16) + (p01 & 0xFFFFu) + (p10 & 0xFFFFu);
    const uint32_t lo = (p00 & 0xFFFFu) | (mid << 16);
    const uint32_t hi = p11 + (p01 >> 16) + (p10 >> 16) + (mid >> 16) + a_lo * b_hi + a_hi * b_lo;
    return (static_cast<uint64_t>(hi) << 32) | lo;
}

#ifdef __LP64__
unsigned __int128 __multi3(unsigned __int128 a, unsigned __int128 b) {
    const uint64_t a0 = static_cast<uint64_t>(a);
    const uint64_t a1 = static_cast<uint64_t>(a >> 64);
    const uint64_t b0 = static_cast<uint64_t>(b);
    const uint64_t b1 = static_cast<uint64_t>(b >> 64);
    const uint64_t al = a0 & 0xFFFFFFFFULL, ah = a0 >> 32;
    const uint64_t bl = b0 & 0xFFFFFFFFULL, bh = b0 >> 32;
    const uint64_t p00 = al * bl;
    const uint64_t p01 = al * bh;
    const uint64_t p10 = ah * bl;
    const uint64_t p11 = ah * bh;
    const uint64_t mid = (p00 >> 32) + (p01 & 0xFFFFFFFFULL) + (p10 & 0xFFFFFFFFULL);
    const uint64_t lo = (p00 & 0xFFFFFFFFULL) | (mid << 32);
    const uint64_t hi = p11 + (p01 >> 32) + (p10 >> 32) + (mid >> 32) + a0 * b1 + a1 * b0;
    return (static_cast<unsigned __int128>(hi) << 64) | lo;
}
#endif

int __clzsi2(uint32_t x) {
    if (!x) return 32;
    int n = 0;
    if ((x & 0xFFFF0000u) == 0) { n += 16; x <<= 16; }
    if ((x & 0xFF000000u) == 0) { n += 8;  x <<= 8; }
    if ((x & 0xF0000000u) == 0) { n += 4;  x <<= 4; }
    if ((x & 0xC0000000u) == 0) { n += 2;  x <<= 2; }
    if ((x & 0x80000000u) == 0) { n += 1; }
    return n;
}
int __ctzsi2(uint32_t x) {
    if (!x) return 32;
    int n = 0;
    if ((x & 0x0000FFFFu) == 0) { n += 16; x >>= 16; }
    if ((x & 0x000000FFu) == 0) { n += 8;  x >>= 8; }
    if ((x & 0x0000000Fu) == 0) { n += 4;  x >>= 4; }
    if ((x & 0x00000003u) == 0) { n += 2;  x >>= 2; }
    if ((x & 0x00000001u) == 0) { n += 1; }
    return n;
}
int __clzdi2(uint64_t x) {
    const uint32_t hi = static_cast<uint32_t>(x >> 32);
    return hi ? __clzsi2(hi) : 32 + __clzsi2(static_cast<uint32_t>(x));
}
int __ctzdi2(uint64_t x) {
    const uint32_t lo = static_cast<uint32_t>(x);
    return lo ? __ctzsi2(lo) : 32 + __ctzsi2(static_cast<uint32_t>(x >> 32));
}
int __ffssi2(uint32_t x) { return x ? __ctzsi2(x) + 1 : 0; }

#ifndef __LP64__
uint64_t __ashldi3(uint64_t a, int b) {
    if (b == 0) return a;
    const uint32_t lo = static_cast<uint32_t>(a);
    const uint32_t hi = static_cast<uint32_t>(a >> 32);
    if (b >= 32) return static_cast<uint64_t>(lo << (b - 32)) << 32;
    return (static_cast<uint64_t>((hi << b) | (lo >> (32 - b))) << 32) | (lo << b);
}

uint64_t __lshrdi3(uint64_t a, int b) {
    if (b == 0) return a;
    const uint32_t lo = static_cast<uint32_t>(a);
    const uint32_t hi = static_cast<uint32_t>(a >> 32);
    if (b >= 32) return hi >> (b - 32);
    return (static_cast<uint64_t>(hi >> b) << 32) | ((lo >> b) | (hi << (32 - b)));
}

int64_t __ashrdi3(int64_t a, int b) {
    if (b == 0) return a;
    const uint32_t lo = static_cast<uint32_t>(static_cast<uint64_t>(a));
    const int32_t  hi = static_cast<int32_t>(static_cast<uint64_t>(a) >> 32);
    if (b >= 32) {
        const uint32_t rlo = static_cast<uint32_t>(hi >> (b - 32));
        const uint32_t rhi = (hi < 0) ? 0xFFFFFFFFu : 0u;
        return static_cast<int64_t>((static_cast<uint64_t>(rhi) << 32) | rlo);
    }
    const uint32_t rhi = static_cast<uint32_t>(hi >> b);
    const uint32_t rlo = (lo >> b) | (static_cast<uint32_t>(hi) << (32 - b));
    return static_cast<int64_t>((static_cast<uint64_t>(rhi) << 32) | rlo);
}

int __cmpdi2(int64_t a, int64_t b) { return a < b ? 0 : (a > b ? 2 : 1); }
int __ucmpdi2(uint64_t a, uint64_t b) { return a < b ? 0 : (a > b ? 2 : 1); }
#endif

int __popcountsi2(uint32_t x) {
    x -= (x >> 1) & 0x55555555u;
    x = (x & 0x33333333u) + ((x >> 2) & 0x33333333u);
    return static_cast<int>((((x + (x >> 4)) & 0x0F0F0F0Fu) * 0x01010101u) >> 24);
}
int __popcountdi2(uint64_t x) {
    return __popcountsi2(static_cast<uint32_t>(x)) + __popcountsi2(static_cast<uint32_t>(x >> 32));
}

#ifndef __LP64__
uintptr_t __canonicalize_funcptr_for_compare(uintptr_t fptr) {
    if (fptr == 0 || fptr == static_cast<uintptr_t>(-1) || (fptr & 2u) == 0u) return fptr;
    return *reinterpret_cast<const uintptr_t*>(fptr & ~3u);
}
#endif

} // extern "C"
