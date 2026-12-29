// Allwinner sun6i / sun20i-d1 RTC reader (calendar Y/M/D and linear-day modes)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "rtc.h"

namespace hal {

// Allwinner sun6i-rtc / sun20i-d1-rtc register offsets.
inline constexpr uint32_t kSunxiRtcYmdReg = 0x10;
inline constexpr uint32_t kSunxiRtcHmsReg = 0x14;

// Reads an Allwinner sun6i-compatible RTC through rd(reg_offset).
// When linear_day is true (sun20i-d1 / H616 / R329), RTC_YY_MM_DD[15:0] holds
// a linear day count since 1970-01-01. Otherwise (A64/H3/A31), [21:16] is year
// offset from base_year (1970), [11:8] is month (1..12), [4:0] is day (1..31).
// RTC_HH_MM_SS holds hour [20:16], minute [13:8], second [5:0].
// Returns Unix epoch seconds, or 0 if register fields are out of range.
template <typename Rd>
inline uint64_t sunxi_rtc_unix_secs_rd(Rd rd, bool linear_day = false, uint32_t base_year = 1970u) {
    uint32_t ymd = 0, hms = 0;
    for (int tries = 0; tries < 3; ++tries) {
        const uint32_t h1 = rd(kSunxiRtcHmsReg);
        ymd = rd(kSunxiRtcYmdReg);
        const uint32_t h2 = rd(kSunxiRtcHmsReg);
        hms = h2;
        if (h1 == h2) break; // no second rollover during read
    }

    const uint32_t hour = (hms >> 16) & 0x1Fu;
    const uint32_t min  = (hms >> 8) & 0x3Fu;
    const uint32_t sec  = hms & 0x3Fu;
    if (hour > 23u || min > 59u || sec > 59u) return 0;

    if (linear_day) {
        const uint32_t days = ymd & 0xFFFFu;
        return static_cast<uint64_t>(days) * 86400ULL +
               static_cast<uint64_t>(hour) * 3600ULL +
               static_cast<uint64_t>(min) * 60ULL +
               static_cast<uint64_t>(sec);
    }

    const uint32_t year  = base_year + ((ymd >> 16) & 0x3Fu);
    const uint32_t month = (ymd >> 8) & 0x0Fu;
    const uint32_t day   = ymd & 0x1Fu;
    if (month < 1u || month > 12u || day < 1u || day > 31u) return 0;
    return abi::civil_to_unix(year, month, day, hour, min, sec);
}

// MMIO convenience wrapper around sunxi_rtc_unix_secs_rd().
inline uint64_t sunxi_rtc_unix_secs(uintptr_t base, bool linear_day = false, uint32_t base_year = 1970u) {
    if (!base) return 0;
    return sunxi_rtc_unix_secs_rd(
        [base](uint32_t off) -> uint32_t {
            return *reinterpret_cast<const volatile uint32_t*>(base + off);
        },
        linear_day, base_year);
}

} // namespace hal
