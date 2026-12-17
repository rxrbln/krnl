// Waiting for a device: short waits spin, longer ones leave the CPU to others
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace gpu {

// Spins, then yields between polls, then sleeps scheduler ticks. Sys: yield(), sleep_ms(ms), now_us().
template <class Sys, class Cond> bool wait_for(const Sys& sys, Cond&& cond, uint32_t timeout_us) {
    constexpr uint32_t kSpinPolls = 64, kClockPolls = 128, kYieldPolls = 4096, kYieldUs = 20000, kSleepMs = 10;
    for (uint32_t i = 0; i < kSpinPolls; ++i)
        if (cond()) return true;
    // Sleeps last a whole scheduler tick, so waits of a frame or less only yield
    const uint32_t budget = timeout_us < kYieldUs ? timeout_us : kYieldUs;
    uint64_t t0 = 0;
    for (uint32_t i = 1;; ++i) {
        sys.yield();
        if (cond()) return true;
        if (i % kClockPolls) continue;
        const uint64_t t = sys.now_us();
        if (!t0) t0 = t;
        if (t - t0 >= budget || (!t && i >= kYieldPolls)) break;
    }
    for (uint32_t ms = (timeout_us - budget + 999) / 1000; ms;) {
        const uint32_t n = ms < kSleepMs ? ms : kSleepMs;
        sys.sleep_ms(n);
        if (cond()) return true;
        ms -= n;
    }
    return cond();
}

} // namespace gpu
