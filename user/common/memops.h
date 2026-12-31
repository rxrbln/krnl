// Memory block primitives shared by libusr and libc
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "hw/memwords.h"

namespace usr::memops {

using memwords::compare;
using memwords::copy_down;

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
#endif
    memwords::copy_up(d, s, n);
}

inline void fill(void* dst, uint8_t v, size_t n) {
    auto* d = static_cast<uint8_t*>(dst);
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
            const uint32_t w32 = 0x01010101u * v;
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
#endif
    memwords::fill(d, v, n);
}

} // namespace usr::memops
