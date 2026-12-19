// Shared calendar date-to-Unix-epoch conversion helpers for hardware RTCs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "abi/syscall.h"

namespace hal {

// Reads a slow clock chip once; later reads advance its time by the timer. 0 = there is no clock.
class BootClock {
public:
    template <typename ReadSecs>
    uint64_t now(ReadSecs read_secs, uint64_t ticks, uint32_t hz) {
        if (!read_) {
            secs_ = read_secs();
            ticks_ = ticks;
            read_ = true;
        }
        return (secs_ && hz) ? secs_ + (ticks - ticks_) / hz : 0;
    }

private:
    uint64_t secs_ = 0, ticks_ = 0;
    bool read_ = false;
};

inline uint8_t bcd_to_bin(uint8_t v) {
    return static_cast<uint8_t>((v & 0x0Fu) + ((v >> 4) * 10u));
}

inline bool is_leap_year(uint32_t y) {
    return ((y % 4u) == 0u && (y % 100u) != 0u) || ((y % 400u) == 0u);
}

// Convert UTC calendar date (year >= 1970) to Unix epoch seconds (32-bit safe, no 64-bit div).
inline uint64_t ymd_to_epoch(uint32_t year, uint32_t month, uint32_t day,
                             uint32_t hour, uint32_t min, uint32_t sec) {
    if (year < 1970u || month < 1u || month > 12u || day < 1u || day > 31u) {
        return 1767225600ULL; // 2026-01-01 00:00:00 UTC fallback
    }
    static constexpr uint16_t kMonthDays[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    uint32_t days = 0;
    for (uint32_t y = 1970u; y < year; ++y) {
        days += is_leap_year(y) ? 366u : 365u;
    }
    for (uint32_t m = 1u; m < month; ++m) {
        days += kMonthDays[m - 1u];
        if (m == 2u && is_leap_year(year)) ++days;
    }
    days += (day - 1u);
    return static_cast<uint64_t>(days) * 86400ULL +
           static_cast<uint64_t>(hour) * 3600ULL +
           static_cast<uint64_t>(min) * 60ULL +
           static_cast<uint64_t>(sec);
}

// Reads an MC146818-compatible clock through rd(reg); 0 when the chip reports no valid time.
// The two-digit year is taken as 20yy, as on the PC CMOS and the SGI O2.
template <typename Rd>
uint64_t mc146818_unix_secs(Rd rd) {
    for (int t = 0; t < 100000 && (rd(0x0A) & 0x80u) != 0u; ++t) {}
    uint8_t s = 0, mi = 0, h = 0, d = 0, mo = 0, y = 0;
    for (int tries = 0; tries < 3; ++tries) {
        s = rd(0x00); mi = rd(0x02); h = rd(0x04);
        d = rd(0x07); mo = rd(0x08); y = rd(0x09);
        if (rd(0x00) == s) break; // no rollover while reading
    }
    const uint8_t regb = rd(0x0B);
    if ((regb & 0x04u) == 0u) {
        s = bcd_to_bin(s); mi = bcd_to_bin(mi); h = static_cast<uint8_t>((h & 0x80u) | bcd_to_bin(h & 0x7Fu));
        d = bcd_to_bin(d); mo = bcd_to_bin(mo); y = bcd_to_bin(y);
    }
    if ((regb & 0x02u) == 0u && (h & 0x80u) != 0u) h = static_cast<uint8_t>(((h & 0x7Fu) + 12u) % 24u);
    h &= 0x7Fu;
    if (y > 99u || mo < 1u || mo > 12u || d < 1u || d > 31u || h > 23u || mi > 59u || s > 59u) return 0;
    return ymd_to_epoch(2000u + y, mo, d, h, mi, s);
}

} // namespace hal
