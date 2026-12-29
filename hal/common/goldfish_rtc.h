// Goldfish real-time clock of QEMU's virtual machines: nanoseconds of Unix time
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace hal {

// TIME_LOW at 0 latches TIME_HIGH at 4, and is written after it.
inline uint64_t goldfish_unix_secs(uintptr_t base) {
    auto* const rtc = reinterpret_cast<const volatile uint32_t*>(base);
    const uint32_t lo = rtc[0], hi = rtc[1];
    return (uint64_t{hi} << 32 | lo) / 1'000'000'000u;
}

inline void goldfish_set_unix_secs(uintptr_t base, uint64_t secs) {
    auto* const rtc = reinterpret_cast<volatile uint32_t*>(base);
    const uint64_t ns = secs * 1'000'000'000u;
    if (ns / 1'000'000'000u != secs) return; // past the year 2554
    rtc[1] = static_cast<uint32_t>(ns >> 32);
    rtc[0] = static_cast<uint32_t>(ns);
}

} // namespace hal
