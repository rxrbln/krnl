// Shared MC146818 PC CMOS RTC reader for x86 and x86_64 HALs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>
#include "rtc.h"

namespace hal::x86 {

template <typename InB, typename OutB>
inline uint8_t cmos_read(uint8_t reg, InB inb_fn, OutB outb_fn) {
    outb_fn(0x70u, reg);
    return inb_fn(0x71u);
}

template <typename OutB>
inline void cmos_write(uint8_t reg, uint8_t val, OutB outb_fn) {
    outb_fn(0x70u, reg);
    outb_fn(0x71u, val);
}

// The PC's clock
template <typename InB, typename OutB>
inline uint64_t cmos_rtc_unix_secs(InB inb_fn, OutB outb_fn) {
    return hal::mc146818_unix_secs([&](uint8_t reg) { return cmos_read(reg, inb_fn, outb_fn); });
}
template <typename InB, typename OutB>
inline void cmos_rtc_set_unix_secs(InB inb_fn, OutB outb_fn, uint64_t secs) {
    hal::mc146818_set_unix_secs([&](uint8_t reg) { return cmos_read(reg, inb_fn, outb_fn); },
                                [&](uint8_t reg, uint8_t v) { cmos_write(reg, v, outb_fn); }, secs);
}

// Arms the MC146818 CMOS RTC alarm `wake_secs` seconds in the future (1..86399) for ACPI S3 wake.
template <typename InB, typename OutB>
inline void cmos_rtc_arm_alarm(uint32_t wake_secs, InB inb_fn, OutB outb_fn) {
    if (wake_secs == 0u) return;
    if (wake_secs >= 86400u) wake_secs = 86399u;
    while ((cmos_read(0x0Au, inb_fn, outb_fn) & 0x80u) != 0) {}
    uint8_t sec  = cmos_read(0x00u, inb_fn, outb_fn);
    uint8_t min  = cmos_read(0x02u, inb_fn, outb_fn);
    uint8_t hour = cmos_read(0x04u, inb_fn, outb_fn);
    const uint8_t reg_b = cmos_read(0x0Bu, inb_fn, outb_fn);
    const bool is_bin = (reg_b & 0x04u) != 0;
    const bool is_24h = (reg_b & 0x02u) != 0;
    const bool pm = !is_24h && (hour & 0x80u) != 0;
    if (!is_bin) {
        sec  = hal::bcd_to_bin(sec);
        min  = hal::bcd_to_bin(min);
        hour = hal::bcd_to_bin(hour & 0x7Fu);
    } else {
        hour &= 0x7Fu;
    }
    if (!is_24h) {
        if (pm) hour = static_cast<uint8_t>((hour % 12u) + 12u);
        else if (hour == 12u) hour = 0u;
    }
    const uint32_t cur = static_cast<uint32_t>(hour) * 3600u + static_cast<uint32_t>(min) * 60u + sec;
    const uint32_t target = (cur + wake_secs) % 86400u;
    const uint8_t a_hour24 = static_cast<uint8_t>(target / 3600u);
    const uint8_t a_min    = static_cast<uint8_t>((target % 3600u) / 60u);
    const uint8_t a_sec    = static_cast<uint8_t>(target % 60u);
    auto enc = [is_bin](uint8_t v) -> uint8_t { return is_bin ? v : abi::bin_to_bcd(v); };
    uint8_t enc_hour = 0;
    if (is_24h) {
        enc_hour = enc(a_hour24);
    } else {
        const uint8_t pm_bit = a_hour24 >= 12u ? 0x80u : 0x00u;
        uint8_t h12 = static_cast<uint8_t>(a_hour24 % 12u);
        if (h12 == 0u) h12 = 12u;
        enc_hour = static_cast<uint8_t>(enc(h12) | pm_bit);
    }
    cmos_write(0x0Bu, static_cast<uint8_t>(reg_b & ~0x20u), outb_fn); // disable AIE while updating
    cmos_write(0x01u, enc(a_sec), outb_fn);
    cmos_write(0x03u, enc(a_min), outb_fn);
    cmos_write(0x05u, enc_hour, outb_fn);
    (void)cmos_read(0x0Cu, inb_fn, outb_fn); // clear stale AF flag
    cmos_write(0x0Bu, static_cast<uint8_t>(reg_b | 0x20u), outb_fn); // enable AIE
}

template <typename InB, typename OutB>
inline void cmos_rtc_disarm_alarm(InB inb_fn, OutB outb_fn) {
    const uint8_t reg_b = cmos_read(0x0Bu, inb_fn, outb_fn);
    cmos_write(0x0Bu, static_cast<uint8_t>(reg_b & ~0x20u), outb_fn);
    (void)cmos_read(0x0Cu, inb_fn, outb_fn);
}

} // namespace hal::x86
