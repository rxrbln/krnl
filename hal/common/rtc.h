// Shared calendar date-to-Unix-epoch conversion helpers for hardware RTCs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "abi/calendar.h"
#include "abi/syscall.h"
#include "hw/mc146818.h"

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

using abi::bcd_to_bin;

// Reads an MC146818-compatible clock through rd(reg); 0 when the chip reports no valid time.
// The two-digit year is taken as 20yy, as on the PC CMOS and the SGI O2.
template <typename Rd>
uint64_t mc146818_unix_secs(Rd rd) {
    for (int t = 0; t < 100000 && (rd(hw::kRtcRegA) & hw::kRtcAUpdating) != 0u; ++t) {}
    uint8_t s = 0, mi = 0, h = 0, d = 0, mo = 0, y = 0;
    for (int tries = 0; tries < 3; ++tries) {
        s = rd(hw::kRtcSeconds); mi = rd(hw::kRtcMinutes); h = rd(hw::kRtcHours);
        d = rd(hw::kRtcDay); mo = rd(hw::kRtcMonth); y = rd(hw::kRtcYear);
        if (rd(hw::kRtcSeconds) == s) break; // no rollover while reading
    }
    const uint8_t regb = rd(hw::kRtcRegB);
    if ((regb & hw::kRtcBBinary) == 0u) {
        s = bcd_to_bin(s); mi = bcd_to_bin(mi); h = static_cast<uint8_t>((h & hw::kRtcHoursPm) | bcd_to_bin(h & 0x7Fu));
        d = bcd_to_bin(d); mo = bcd_to_bin(mo); y = bcd_to_bin(y);
    }
    if ((regb & hw::kRtcB24h) == 0u) h = static_cast<uint8_t>((h & 0x7Fu) % 12u + ((h & hw::kRtcHoursPm) != 0u ? 12u : 0u));
    if (y > 99u || mo < 1u || mo > 12u || d < 1u || d > 31u || h > 23u || mi > 59u || s > 59u) return 0;
    return abi::civil_to_unix(2000u + y, mo, d, h, mi, s);
}

// Sets such a clock through rd(reg) and wr(reg, value), in the format that its registers have.
template <typename Rd, typename Wr>
void mc146818_set_unix_secs(Rd rd, Wr wr, uint64_t secs) {
    const abi::CivilTime t = abi::unix_to_civil(secs);
    if (t.year < 2000u || t.year > 2099u) return;
    const uint8_t regb = rd(hw::kRtcRegB);
    const auto num = [regb](uint32_t v) {
        const auto b = static_cast<uint8_t>(v);
        return (regb & hw::kRtcBBinary) != 0u ? b : abi::bin_to_bcd(b);
    };
    uint8_t hours = num(t.hour);
    if ((regb & hw::kRtcB24h) == 0u)
        hours = static_cast<uint8_t>(num(t.hour % 12u != 0u ? t.hour % 12u : 12u) | (t.hour >= 12u ? hw::kRtcHoursPm : 0u));
    wr(hw::kRtcRegB, static_cast<uint8_t>(regb | hw::kRtcBSet)); // the clock waits
    wr(hw::kRtcSeconds, num(t.sec)); wr(hw::kRtcMinutes, num(t.min)); wr(hw::kRtcHours, hours);
    wr(hw::kRtcWeekday, num(t.weekday + 1u)); wr(hw::kRtcDay, num(t.day)); wr(hw::kRtcMonth, num(t.month));
    wr(hw::kRtcYear, num(t.year - 2000u));
    wr(hw::kRtcRegB, static_cast<uint8_t>(regb & ~hw::kRtcBSet));
}

} // namespace hal
