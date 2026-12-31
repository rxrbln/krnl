// PAPR hypercalls of a partition (sc 1)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace hal::papr {

inline int64_t hcall(uint64_t op, uint64_t a1 = 0, uint64_t a2 = 0, uint64_t a3 = 0, uint64_t a4 = 0,
                     uint64_t* out1 = nullptr, uint64_t* out2 = nullptr, uint64_t a5 = 0, uint64_t* out3 = nullptr) {
    register uint64_t r3 asm("r3") = op;
    register uint64_t r4 asm("r4") = a1;
    register uint64_t r5 asm("r5") = a2;
    register uint64_t r6 asm("r6") = a3;
    register uint64_t r7 asm("r7") = a4;
    register uint64_t r8 asm("r8") = a5;
    asm volatile("sc 1"
                 : "+r"(r3), "+r"(r4), "+r"(r5), "+r"(r6), "+r"(r7), "+r"(r8)
                 :
                 : "r0", "r9", "r10", "r11", "r12", "cr0", "ctr", "xer", "memory");
    if (out1) *out1 = r4;
    if (out2) *out2 = r5;
    if (out3) *out3 = r6;
    return static_cast<int64_t>(r3);
}

} // namespace hal::papr
