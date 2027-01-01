// PINE A64+ shared CPU clock, AXP803 voltage sequencing and thermal limits
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "../../../power/cpu/governor.h"
#include "audio.h"
#include "hal/hal.h"

namespace pine::power {

inline uint64_t (*counter)();
inline uint64_t hz;
inline bool available;
inline unsigned temperature_mc;
inline bool throttled;
inline unsigned load;
inline uint64_t next_poll;

inline unsigned millivolts = 0;

inline void settle(unsigned us) {
    const uint64_t start = counter();
    while (counter() - start < hz * us / 1'000'000) {}
}

// AXP803 register 21h bit 7 is read-only DVM completion. The new
// selector may be visible before the output has finished changing.
inline bool read_rail(uint8_t& selector) {
    const uint64_t start = counter();
    bool retried = false;
    do {
        uint8_t supply;
        if (!pine::audio::pmic_byte(0x21, supply)) {
            if (retried) return false;
            retried = true;
            settle(200);
        } else if (supply & 0x80) {
            selector = supply & 0x7f;
            return true;
        } else settle(20);
    } while (counter() - start < hz / 1000);
    return false;
}

inline unsigned rail_mv(unsigned v) {
    return v <= 70 ? 500 + 10 * v : v <= 75 ? 1200 + 20 * (v - 70) : 0;
}

inline bool idle_clock() {
    using pine::audio::reg;
    return reg(0x01c20050) == 0x00020102 && (reg(0x01c20000) & 0x90031f33u) == 0x90001031u;
}

inline void init(uint64_t (*now)(), uint64_t rate) {
    counter = now;
    hz = rate;
    using namespace pine::audio;
    millivolts = 0;
    uint8_t id, supply, switches;
    if (pmic_byte(3, id) && (id & 0xcf) == 0x41 && pmic_byte(0x10, switches) && (switches & 2) &&
        read_rail(supply)) millivolts = rail_mv(supply);
    // Do not touch a different board or a firmware-selected clock plan.
    if (millivolts != 1100 || !idle_clock()) return;
    constexpr unsigned ccu = 0x01c20000, ths = 0x01c25000;
    reg(ccu + 0x068) = reg(ccu + 0x068) | 256;
    reg(ccu + 0x074) = 1u << 31;
    reg(ccu + 0x2d0) = reg(ccu + 0x2d0) | 256;
    asm volatile("dsb sy" ::: "memory");
    reg(ths + 0x40) = 0;
    const unsigned a = reg(0x01c14234), b = reg(0x01c14238);
    if ((a & 0xfff) && (a & 0xfff0000) && (b & 0xfff)) {
        reg(ths + 0x74) = a & 0x0fff0fff;
        reg(ths + 0x78) = b & 0xfff;
    }
    else return;
    next_poll = counter() + hz * ::power::kClusterIntervalUs / 1'000'000;
    available = true;
    // 24 MHz input, 20 us acquisition, four samples per 250 ms reading.
    reg(ths + 0x70) = 5;
    reg(ths + 0x44) = 365u << 12;
    reg(ths + 0x48) = 7u << 8;
    reg(ths) = 479;
    reg(ths + 0x40) = (479u << 16) | 7;
}

// All four cores share the AXP803 DCDC2 rail and PLL_CPUX.
inline unsigned frequency = 816;
inline bool fault = false;
inline bool set_pll(unsigned mhz) {
    using pine::audio::reg;
    constexpr unsigned pll = 0x01c20000, clk = pll + 0x50;
    const auto config = reg(clk);
    if (((config >> 16) & 3u) != 2 || (reg(pll) & 0x90031f33u) !=
        (0x90000031u | ((frequency / 48u - 1) << 8))) return false;
    // Run from the oscillator while the PLL is unlocked. Keep AXI /3 and ATB /2.
    reg(clk) = (config & ~0x30000u) | 0x10000u;
    (void)reg(clk);
    asm volatile("dsb sy; isb" ::: "memory");
    reg(pll) = 0x80000031u | ((mhz / 48u - 1) << 8);
    const uint64_t start = counter(), ms = hz / 1000;
    while ((reg(pll) & (1u << 28)) == 0 || counter() - start < ms / 50)
        if (counter() - start > ms) return false;
    reg(clk) = config;
    asm volatile("dsb sy; isb" ::: "memory");
    __atomic_store_n(&frequency, mhz, __ATOMIC_RELAXED);
    return true;
}

inline bool set_voltage(unsigned mv) {
    uint8_t current;
    if (!read_rail(current)) return false;
    const unsigned goal = mv <= 1200 ? (mv - 500) / 10 : 70 + (mv - 1200) / 20;
    if (current < 60 || current > 75 || goal < 60 || goal > 75) return false;
    // A missing acknowledgement does not say whether DCDC2 changed.
    // Read back each step. Retry only from the confirmed previous value,
    // at most once per ramp, and never skip a selector on a lost write.
    bool retried = false;
    while (current != goal) {
        uint8_t next = current < goal ? current + 1 : current - 1;
        const bool sent = pine::audio::pmic_byte(0x21, next, true);
        settle(sent ? 20 : 200);
        uint8_t actual;
        if (!read_rail(actual)) return false;
        if (actual != next) {
            if (actual != current || retried) return false;
            retried = true;
            continue;
        }
        current = actual;
    }
    settle(200);
    __atomic_store_n(&millivolts, mv, __ATOMIC_RELAXED);
    return true;
}

inline void stop_scaling(bool rail_failed) {
    // A failed ramp can leave the supply between operating points. Only
    // restore the boot voltage after confirming a locked 816 MHz clock.
    // A PLL failure must leave the rail alone, even on the oscillator.
    if (frequency > 816) (void)set_pll(816);
    if (rail_failed && frequency == 816 && idle_clock()) (void)set_voltage(1100);
    uint8_t actual;
    const unsigned mv_now = read_rail(actual) ? rail_mv(actual) : 0;
    __atomic_store_n(&millivolts, mv_now, __ATOMIC_RELAXED);
    __atomic_store_n(&fault, true, __ATOMIC_RELAXED);
}

inline void set_speed(unsigned mhz) {
    if (!available || fault || frequency == mhz) return;
    const unsigned mv = mhz == 1152 ? 1300 : mhz == 1008 ? 1200 : 1100;
    // Drop the clock before lowering the rail. Raise it only after the
    // regulator has reached and settled at the requested voltage.
    const bool faster = mhz > frequency;
    if (!faster && !set_pll(mhz)) return stop_scaling(false);
    if (!set_voltage(mv)) return stop_scaling(true);
    if (faster && !set_pll(mhz)) stop_scaling(false);
}

// Keep a thermal deadline even when the scheduler suppresses idle ticks.
// Only CPU 0 programs this clock and handles its deadline.
inline uint64_t deadline(uint64_t at) {
    return available && !fault && next_poll < at ? next_poll : at;
}

inline void poll(uint64_t now, void (*read_times)(hal::CpuTimes*, size_t)) {
    if (!available || fault || now < next_poll) return;
    next_poll = now + hz * ::power::kClusterIntervalUs / 1'000'000;

    static ::power::ClusterCpu cpus[4]{};
    hal::CpuTimes times[4]{};
    if (read_times) read_times(times, 4);
    for (unsigned i = 0; i < 4; ++i)
        cpus[i].sample(times[i].busy_us, times[i].idle_us, times[i].brief_us);
    const auto demand = ::power::cluster_demand(cpus, 4, 0xf, frequency, 1152);
    __atomic_store_n(&load, demand.load, __ATOMIC_RELAXED);

    using pine::audio::reg;
    static uint64_t fresh = 0;
    static bool hot = false;
    constexpr unsigned ths = 0x01c25000;
    if ((reg(ths + 0x48) & 0x700u) == 0x700u) {
        reg(ths + 0x48) = 0x700;
        fresh = now;
    }
    int peak = -40000;
    for (unsigned i = 0; i < 3; ++i) {
        const unsigned v = reg(ths + 0x80 + i * 4);
        const int temperature = 260890 - 117 * int(v & 4095);
        if (!v || v > 4095 || temperature < -20000) fresh = 0;
        if (temperature > peak) peak = temperature;
    }
    if (peak >= 70000) hot = true;
    if (peak < 62000) hot = false;
    const bool limited = !fresh || now - fresh > hz || hot || !(reg(ths + 0x74) & 4095);
    __atomic_store_n(&temperature_mc, unsigned(peak > 0 ? peak : 0), __ATOMIC_RELAXED);
    __atomic_store_n(&throttled, limited, __ATOMIC_RELAXED);
    // Round up to the lowest supported operating point satisfying demand.
    set_speed(limited || demand.speed <= 816 ? 816 : demand.speed <= 1008 ? 1008 : 1152);
}

inline bool report(hal::CpuPower& out) {
    if (!available) return false;
    out.mhz = __atomic_load_n(&frequency, __ATOMIC_RELAXED);
    out.mv = __atomic_load_n(&millivolts, __ATOMIC_RELAXED);
    out.peak_mc = __atomic_load_n(&temperature_mc, __ATOMIC_RELAXED);
    out.busy = __atomic_load_n(&load, __ATOMIC_RELAXED);
    out.limited = __atomic_load_n(&throttled, __ATOMIC_RELAXED);
    out.fault = __atomic_load_n(&fault, __ATOMIC_RELAXED);
    return true;
}

} // namespace pine::power
