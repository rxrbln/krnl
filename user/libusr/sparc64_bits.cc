// Freestanding bit-manipulation and 128-bit multiply helpers for UltraSPARC.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <stdint.h>

extern "C" int __clzsi2(uint32_t value) {
    int n = 0;
    for (unsigned half = 16; half; half /= 2) {
        if (value >> (32 - half)) continue;
        value <<= half;
        n += static_cast<int>(half);
    }
    return value ? n : 32;
}

extern "C" int __clzdi2(uint64_t value) {
    int n = 0;
    for (unsigned half = 32; half; half /= 2) {
        if (value >> (64 - half)) continue;
        value <<= half;
        n += static_cast<int>(half);
    }
    return value ? n : 64;
}

extern "C" int __ctzsi2(uint32_t value) {
    if (!value) return 32;
    int n = 0;
    for (unsigned half = 16; half; half /= 2) {
        if (value & ((uint32_t{1} << half) - 1u)) continue;
        value >>= half;
        n += static_cast<int>(half);
    }
    return n;
}

extern "C" int __ctzdi2(uint64_t value) {
    if (!value) return 64;
    int n = 0;
    for (unsigned half = 32; half; half /= 2) {
        if (value & ((uint64_t{1} << half) - 1u)) continue;
        value >>= half;
        n += static_cast<int>(half);
    }
    return n;
}

extern "C" int __popcountsi2(uint32_t value) {
    value -= (value >> 1) & 0x55555555u;
    value = (value & 0x33333333u) + ((value >> 2) & 0x33333333u);
    value = (value + (value >> 4)) & 0x0f0f0f0fu;
    return static_cast<int>((value * 0x01010101u) >> 24);
}

extern "C" int __popcountdi2(uint64_t value) {
    return __popcountsi2(static_cast<uint32_t>(value)) +
           __popcountsi2(static_cast<uint32_t>(value >> 32));
}

#ifdef __SIZEOF_INT128__
namespace {

uint64_t umul64_hi(uint64_t x, uint64_t y) {
    const uint64_t x0 = static_cast<uint32_t>(x);
    const uint64_t x1 = x >> 32;
    const uint64_t y0 = static_cast<uint32_t>(y);
    const uint64_t y1 = y >> 32;
    const uint64_t p00 = x0 * y0;
    const uint64_t p01 = x0 * y1;
    const uint64_t p10 = x1 * y0;
    const uint64_t p11 = x1 * y1;
    const uint64_t mid = (p00 >> 32) + static_cast<uint32_t>(p01) + static_cast<uint32_t>(p10);
    return p11 + (p01 >> 32) + (p10 >> 32) + (mid >> 32);
}

} // namespace

extern "C" __int128 __multi3(__int128 a, __int128 b) {
    const unsigned __int128 ua = static_cast<unsigned __int128>(a);
    const unsigned __int128 ub = static_cast<unsigned __int128>(b);
    const uint64_t a_lo = static_cast<uint64_t>(ua);
    const uint64_t a_hi = static_cast<uint64_t>(ua >> 64);
    const uint64_t b_lo = static_cast<uint64_t>(ub);
    const uint64_t b_hi = static_cast<uint64_t>(ub >> 64);
    const uint64_t lo = a_lo * b_lo;
    const uint64_t hi = umul64_hi(a_lo, b_lo) + a_lo * b_hi + a_hi * b_lo;
    return static_cast<__int128>((static_cast<unsigned __int128>(hi) << 64) | lo);
}
#endif
