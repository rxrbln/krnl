// The atomic operations that the compiler calls for SPARC V8, which has no compare and exchange, and its bit and shift helpers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <stddef.h>
#include <stdint.h>

namespace {

// sun4m runs on one CPU. A trap of the kernel compares and exchanges with traps off, so for signal handlers and every process that
// shares the memory, too; the kernel itself is not interrupted.
inline uint32_t word_cas(volatile uint32_t* p, uint32_t is, uint32_t now) {
#ifdef KRNL_KERNEL
    const uint32_t seen = *p;
    if (seen == is) *p = now;
    asm volatile("" ::: "memory");
    return seen;
#else
    register uintptr_t at asm("o0") = reinterpret_cast<uintptr_t>(p);
    register uint32_t want asm("o1") = is, to asm("o2") = now;
    asm volatile("ta 0x6e" : "+r"(at) : "r"(want), "r"(to) : "memory");
    return at;
#endif
}

inline uint64_t double_cas(volatile uint64_t* p, uint64_t is, uint64_t now) {
#ifdef KRNL_KERNEL
    const uint64_t seen = *p;
    if (seen == is) *p = now;
    asm volatile("" ::: "memory");
    return seen;
#else
    register uint32_t hi asm("o0") = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(p)), lo asm("o1");
    register uint32_t is_hi asm("o2") = static_cast<uint32_t>(is >> 32), is_lo asm("o3") = static_cast<uint32_t>(is);
    register uint32_t to_hi asm("o4") = static_cast<uint32_t>(now >> 32), to_lo asm("o5") = static_cast<uint32_t>(now);
    asm volatile("ta 0x6f" : "+r"(hi), "=r"(lo) : "r"(is_hi), "r"(is_lo), "r"(to_hi), "r"(to_lo) : "memory");
    return static_cast<uint64_t>(hi) << 32 | lo;
#endif
}

// One instruction, so whole on one CPU
inline uint64_t load_double(const volatile void* p) {
    register uint32_t hi asm("g2");
    register uint32_t lo asm("g3");
    asm volatile("ldd [%2], %%g2" : "=r"(hi), "=r"(lo) : "r"(p) : "memory");
    return static_cast<uint64_t>(hi) << 32 | lo;
}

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

ATOMIC_PART(1, uint8_t)
ATOMIC_PART(2, uint16_t)
ATOMIC_COMPARE_EXCHANGE(4, uint32_t)
ATOMIC_FETCHES(4, uint32_t)
ATOMIC_PART(8, uint64_t)

extern "C" {

uint8_t __atomic_load_1(const volatile void* p, int) {
    const uint8_t v = *static_cast<const volatile uint8_t*>(p);
    asm volatile("" ::: "memory");
    return v;
}
uint16_t __atomic_load_2(const volatile void* p, int) {
    const uint16_t v = *static_cast<const volatile uint16_t*>(p);
    asm volatile("" ::: "memory");
    return v;
}
uint32_t __atomic_load_4(const volatile void* p, int) {
    const uint32_t v = *static_cast<const volatile uint32_t*>(p);
    asm volatile("" ::: "memory");
    return v;
}
uint64_t __atomic_load_8(const volatile void* p, int) {
    return load_double(p);
}

void __atomic_store_1(volatile void* p, uint8_t v, int) {
    asm volatile("stbar" ::: "memory");
    *static_cast<volatile uint8_t*>(p) = v;
    asm volatile("stbar" ::: "memory");
}
void __atomic_store_2(volatile void* p, uint16_t v, int) {
    asm volatile("stbar" ::: "memory");
    *static_cast<volatile uint16_t*>(p) = v;
    asm volatile("stbar" ::: "memory");
}
void __atomic_store_4(volatile void* p, uint32_t v, int) {
    asm volatile("stbar" ::: "memory");
    *static_cast<volatile uint32_t*>(p) = v;
    asm volatile("stbar" ::: "memory");
}
void __atomic_store_8(volatile void* p, uint64_t v, int) {
    register uint32_t hi asm("g2") = static_cast<uint32_t>(v >> 32);
    register uint32_t lo asm("g3") = static_cast<uint32_t>(v);
    asm volatile("stbar; std %%g2, [%2]; stbar" : : "r"(hi), "r"(lo), "r"(p) : "memory");
}

uint32_t __atomic_exchange_4(volatile void* p, uint32_t v, int) {
    asm volatile("swap [%1], %0" : "+r"(v) : "r"(p) : "memory");
    return v;
}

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

} // extern "C"
