// Real-time clock of the BF51x, BF52x, BF531 to BF539 and BF54x. Its registers are random when its own supply comes up, and a write waits for the next
// second. The unused alarm keeps the mark that the clock has been set.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "bfin.h"
#include "abi/calendar.h"

namespace {

constexpr uint32_t kRtcStat = 0xFFC00300u, kRtcIctl = 0xFFC00304u, kRtcAlarm = 0xFFC00310u, kRtcPren = 0xFFC00314u;
constexpr uint32_t kRtcSet = 0x5AA5u << 17 | 13u << 12 | 42u << 6 | 27u; // day, hour, minute, second
constexpr uint32_t kRtcDays = 1u << 15;

void rtc_init() {
    bfin::write16(kRtcPren, 1u); // counts seconds, not periods of its crystal
    bfin::write16(kRtcIctl, 0u);
}

// The days count from 1970.
uint64_t rtc_unix_secs() {
    const uint32_t v = bfin::read32(kRtcStat);
    if (bfin::read32(kRtcAlarm) != kRtcSet) return 0;
    return uint64_t{v >> 17} * 86400u + (v >> 12 & 31u) * 3600u + (v >> 6 & 63u) * 60u + (v & 63u);
}

// Ignored when the clock has been set in the same second.
void rtc_set_unix_secs(uint64_t secs) {
    if (secs / 86400u >= kRtcDays) return;
    const abi::CivilTime t = abi::unix_to_civil(secs);
    bfin::write32(kRtcStat, static_cast<uint32_t>(secs / 86400u) << 17 | t.hour << 12 | t.min << 6 | t.sec);
    bfin::write32(kRtcAlarm, kRtcSet);
}

} // namespace
