// Memory block primitives shared by libusr and libc
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace usr::memops {

// Word of any alignment and type; strict alignment targets load and store it by bytes
using Word [[gnu::may_alias, gnu::aligned(1)]] = uintptr_t;
constexpr size_t kW = sizeof(uintptr_t);

inline void copy_up(void* dst, const void* src, size_t n) {
    auto* d = static_cast<uint8_t*>(dst);
    const auto* s = static_cast<const uint8_t*>(src);
#if defined(__i386__)
    if (n >= 64u) {
        static uint8_t s_mmx = 0; // 0=unknown, 1=none, 2=mmx, 3=mmx+3dnow
        if (!s_mmx) {
            uint32_t a, b, c, dreg;
            asm volatile("cpuid" : "=a"(a), "=b"(b), "=c"(c), "=d"(dreg) : "a"(1u));
            if (dreg & (1u << 23)) {
                s_mmx = 2u;
                asm volatile("cpuid" : "=a"(a), "=b"(b), "=c"(c), "=d"(dreg) : "a"(0x80000000u));
                if (a >= 0x80000001u) {
                    asm volatile("cpuid" : "=a"(a), "=b"(b), "=c"(c), "=d"(dreg) : "a"(0x80000001u));
                    if (dreg & (1u << 31)) s_mmx = 3u;
                }
            } else {
                s_mmx = 1u;
            }
        }
        if (s_mmx >= 2u) {
            size_t chunks = n >> 6;
            asm volatile(
                "1:\n\t"
                "movq  0(%1), %%mm0\n\t"
                "movq  8(%1), %%mm1\n\t"
                "movq 16(%1), %%mm2\n\t"
                "movq 24(%1), %%mm3\n\t"
                "movq 32(%1), %%mm4\n\t"
                "movq 40(%1), %%mm5\n\t"
                "movq 48(%1), %%mm6\n\t"
                "movq 56(%1), %%mm7\n\t"
                "movq %%mm0,  0(%0)\n\t"
                "movq %%mm1,  8(%0)\n\t"
                "movq %%mm2, 16(%0)\n\t"
                "movq %%mm3, 24(%0)\n\t"
                "movq %%mm4, 32(%0)\n\t"
                "movq %%mm5, 40(%0)\n\t"
                "movq %%mm6, 48(%0)\n\t"
                "movq %%mm7, 56(%0)\n\t"
                "addl $64, %1\n\t"
                "addl $64, %0\n\t"
                "decl %2\n\t"
                "jnz 1b\n\t"
                : "+r"(d), "+r"(s), "+r"(chunks)
                :
                : "memory", "cc", "st", "st(1)", "st(2)", "st(3)", "st(4)", "st(5)", "st(6)", "st(7)");
            if (s_mmx == 3u) asm volatile("femms" ::: "memory");
            else asm volatile("emms" ::: "memory");
            n &= 63u;
        }
    }
    size_t dwords = n >> 2;
    if (dwords) {
        asm volatile("rep movsl" : "+D"(d), "+S"(s), "+c"(dwords) : : "memory");
        n &= 3u;
    }
    while (n--) *d++ = *s++;
#elif defined(__x86_64__)
    if (n >= 64u) {
        size_t qwords = n >> 3;
        asm volatile("rep movsq" : "+D"(d), "+S"(s), "+c"(qwords) : : "memory");
        n &= 7u;
    } else {
        for (; n >= kW; n -= kW, d += kW, s += kW) *reinterpret_cast<Word*>(d) = *reinterpret_cast<const Word*>(s);
    }
    while (n--) *d++ = *s++;
#else
    for (; n >= kW; n -= kW, d += kW, s += kW) *reinterpret_cast<Word*>(d) = *reinterpret_cast<const Word*>(s);
    while (n--) *d++ = *s++;
#endif
}

inline void copy_down(void* dst, const void* src, size_t n) {
    auto* d = static_cast<uint8_t*>(dst) + n;
    const auto* s = static_cast<const uint8_t*>(src) + n;
    for (; n >= kW; n -= kW) d -= kW, s -= kW, *reinterpret_cast<Word*>(d) = *reinterpret_cast<const Word*>(s);
    while (n--) *--d = *--s;
}

inline void fill(void* dst, uint8_t v, size_t n) {
    auto* d = static_cast<uint8_t*>(dst);
    const uintptr_t w = ~uintptr_t{0} / 0xffu * v; // v in every byte
#if defined(__i386__)
    if (n >= 64u) {
        static uint8_t s_mmx = 0;
        if (!s_mmx) {
            uint32_t a, b, c, dreg;
            asm volatile("cpuid" : "=a"(a), "=b"(b), "=c"(c), "=d"(dreg) : "a"(1u));
            if (dreg & (1u << 23)) {
                s_mmx = 2u;
                asm volatile("cpuid" : "=a"(a), "=b"(b), "=c"(c), "=d"(dreg) : "a"(0x80000000u));
                if (a >= 0x80000001u) {
                    asm volatile("cpuid" : "=a"(a), "=b"(b), "=c"(c), "=d"(dreg) : "a"(0x80000001u));
                    if (dreg & (1u << 31)) s_mmx = 3u;
                }
            } else {
                s_mmx = 1u;
            }
        }
        if (s_mmx >= 2u) {
            size_t chunks = n >> 6;
            const uint32_t w32 = static_cast<uint32_t>(w);
            asm volatile(
                "movd %2, %%mm0\n\t"
                "punpckldq %%mm0, %%mm0\n\t"
                "1:\n\t"
                "movq %%mm0,  0(%0)\n\t"
                "movq %%mm0,  8(%0)\n\t"
                "movq %%mm0, 16(%0)\n\t"
                "movq %%mm0, 24(%0)\n\t"
                "movq %%mm0, 32(%0)\n\t"
                "movq %%mm0, 40(%0)\n\t"
                "movq %%mm0, 48(%0)\n\t"
                "movq %%mm0, 56(%0)\n\t"
                "addl $64, %0\n\t"
                "decl %1\n\t"
                "jnz 1b\n\t"
                : "+r"(d), "+r"(chunks)
                : "r"(w32)
                : "memory", "cc", "st", "st(1)", "st(2)", "st(3)", "st(4)", "st(5)", "st(6)", "st(7)");
            if (s_mmx == 3u) asm volatile("femms" ::: "memory");
            else asm volatile("emms" ::: "memory");
            n &= 63u;
        }
    }
    size_t dwords = n >> 2;
    if (dwords) {
        asm volatile("rep stosl" : "+D"(d), "+c"(dwords) : "a"(w) : "memory");
        n &= 3u;
    }
    while (n--) *d++ = v;
#elif defined(__x86_64__)
    if (n >= 64u) {
        size_t qwords = n >> 3;
        asm volatile("rep stosq" : "+D"(d), "+c"(qwords) : "a"(w) : "memory");
        n &= 7u;
    } else {
        for (; n >= kW; n -= kW, d += kW) *reinterpret_cast<Word*>(d) = w;
    }
    while (n--) *d++ = v;
#else
    for (; n >= kW; n -= kW, d += kW) *reinterpret_cast<Word*>(d) = w;
    while (n--) *d++ = v;
#endif
}

inline int compare(const void* a, const void* b, size_t n) {
    const auto* x = static_cast<const uint8_t*>(a);
    const auto* y = static_cast<const uint8_t*>(b);
    for (; n >= kW && *reinterpret_cast<const Word*>(x) == *reinterpret_cast<const Word*>(y); n -= kW) x += kW, y += kW;
    for (; n; --n, ++x, ++y)
        if (*x != *y) return static_cast<int>(*x) - static_cast<int>(*y);
    return 0;
}

} // namespace usr::memops
