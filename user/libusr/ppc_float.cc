// Freestanding 64-bit integer conversions for 32-bit PowerPC.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <stdint.h>

extern "C" double __floatdidf(int64_t value) {
    // Both halves convert exactly. The addition rounds only once.
    return static_cast<double>(static_cast<int32_t>(value >> 32)) * 0x1p32 +
           static_cast<double>(static_cast<uint32_t>(value));
}

extern "C" double __floatundidf(uint64_t value) {
    return static_cast<double>(static_cast<uint32_t>(value >> 32)) * 0x1p32 +
           static_cast<double>(static_cast<uint32_t>(value));
}

extern "C" float __floatundisf(uint64_t value) {
    // Above 2^53, preserve a sticky bit for the final rounding to float.
    // Otherwise rounding to double first could manufacture an exact tie.
    if ((value >> 53) && (value & 0x7ffu)) {
        value = (value & ~uint64_t{0x7ff}) | 0x800u;
    }
    const double hi = static_cast<double>(static_cast<uint32_t>(value >> 32));
    return static_cast<float>(hi * 0x1p32 + static_cast<double>(static_cast<uint32_t>(value)));
}

extern "C" float __floatdisf(int64_t value) {
    const uint64_t bits = static_cast<uint64_t>(value);
    return value < 0 ? -__floatundisf(0 - bits) : __floatundisf(bits);
}

extern "C" int64_t __fixdfdi(double value) {
    if (__builtin_isnan(value)) return 0;
    if (value >= 0x1p63) return INT64_MAX;
    if (value <= -0x1p63) return INT64_MIN;
    const double magnitude = __builtin_fabs(value);
    const uint32_t hi = static_cast<uint32_t>(magnitude * 0x1p-32);
    const uint32_t lo = static_cast<uint32_t>(magnitude - static_cast<double>(hi) * 0x1p32);
    const int64_t result = (static_cast<int64_t>(hi) << 32) | lo;
    return value < 0 ? -result : result;
}

extern "C" int64_t __fixsfdi(float value) {
    return __fixdfdi(value);
}

extern "C" uint64_t __fixunsdfdi(double value) {
    if (__builtin_isnan(value) || value <= 0.0) return 0;
    if (value >= 0x1p64) return UINT64_MAX;
    const uint32_t hi = static_cast<uint32_t>(value * 0x1p-32);
    const uint32_t lo = static_cast<uint32_t>(value - static_cast<double>(hi) * 0x1p32);
    return (static_cast<uint64_t>(hi) << 32) | lo;
}

extern "C" uint64_t __fixunssfdi(float value) {
    return __fixunsdfdi(value);
}
