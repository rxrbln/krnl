// Per-CPU event timer: the local APIC timer, measured against the HPET or PIT
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "x86_lapic.h"
#include "x86_stopwatch.h"

namespace hal::x86 {

class LapicTimer {
public:
    static constexpr uint8_t kVector = 0xF1;

    // clock_hz is the rate of timer_now(). Takes 10 ms, all CPUs have the same rate.
    void calibrate(const Lapic& lapic, const HpetState& hpet, uint64_t clock_hz) {
        if (!lapic.active() || clock_hz == 0 || clock_hz > 0xFFFFFFFFu) return;
        Stopwatch watch(hpet);
        const uint32_t from = watch.us();
        lapic.timer_masked(0xFFFFFFFFu);
        uint32_t us = 0;
        while (us < 10000u) us = watch.us() - from;
        const uint32_t count = 0xFFFFFFFFu - lapic.timer_count();
        lapic.timer_masked(0);
        const uint64_t hz = (static_cast<uint64_t>(count) * 1000000u) / us;
        if (hz == 0 || hz > 0xFFFFFFFFu) return;
        ratio_ = (hz << kShift) / clock_hz;
        hz_ = static_cast<uint32_t>(hz);
        lapic_ = &lapic;
    }

    bool active() const { return ratio_ != 0; }
    uint32_t hz() const { return hz_; }

    // Interrupts the calling CPU after delta clock ticks, or earlier when they exceed the 32-bit counter.
    void set(uint64_t delta) const {
        if (delta > 0xFFFFFFFFu) delta = 0xFFFFFFFFu;
        const uint64_t lo = (delta & 0xFFFFu) * ratio_, hi = (delta >> 16) * ratio_;
        const uint64_t count = (hi >> (kShift - 16u)) + (lo >> kShift) + 2u;
        lapic_->timer_oneshot(kVector, count > 0xFFFFFFFFu ? 0xFFFFFFFFu : static_cast<uint32_t>(count));
    }

private:
    static constexpr uint32_t kShift = 24;
    const Lapic* lapic_ = nullptr;
    uint64_t ratio_ = 0; // counts per clock tick
    uint32_t hz_ = 0;
};

} // namespace hal::x86
