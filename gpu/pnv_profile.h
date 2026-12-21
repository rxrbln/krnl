// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include <stdint.h>

// Single GPU service thread only. Attribute each interval to the innermost
// active scope. Time outside these hooks includes client work and scheduling.
namespace pnvtime {
enum Zone { Outside, Commands, Fixed, Geometry, Driver, Present, Idle, Space, Commit, Count };
inline constexpr const char* labels[] = {" misc=", " cs=", " fixed=", " tnl=", " drv=", " pres=", " idle=", " space=", " kick="};
struct Stats {
    uint64_t ticks[Count]{}, calls[Count]{};
    uint64_t last{}, elapsed{}, fast{}, slow{}, direct{};
    uint64_t ring_bytes{}, vbo_draws{}, vbo_bytes{}, vbo_inline{}, vbo_reused{}, vertex_waits{};
    uint64_t state_hits{}, state_saved{}, state_emitted{};
    uint64_t fp_hits{}, fp_misses{}, fp_saved{}, fp_declines[8]{};
    uint32_t frame{};
    Zone active{};
    bool armed{}, running{};
};
inline Stats s;
inline unsigned options;
inline uint64_t blanks, timeouts;
inline uint64_t prior;
inline uint32_t intervals[900];
inline bool cache_head = false;
inline uint64_t cached, reads, blocked, blocked_ticks;
struct Poll {
    uint64_t since = 0;
    ~Poll() { if (since) blocked_ticks += now_impl() - since; }
    static uint64_t now_impl();
};
inline uint64_t now() {
#if defined(__x86_64__)
    uint32_t lo, hi;
    asm volatile("lfence; rdtsc" : "=a"(lo), "=d"(hi) :: "memory");
    return (uint64_t(hi) << 32) | lo;
#else
    return 0;
#endif
}
inline uint64_t Poll::now_impl() { return now(); }
inline void change(Zone z) {
    if (s.running) {
        const uint64_t t = now();
        s.ticks[s.active] += t - s.last;
        s.last = t;
    }
    s.active = z;
}
struct Scope {
    Zone old;
    explicit Scope(Zone z) : old(s.active) {
        if (s.running) ++s.calls[z];
        change(z);
    }
    ~Scope() { change(old); }
};
inline void present(uint64_t us) {
    ++s.frame;
    if (s.frame >= 60 && s.frame <= 960) {
        if (s.frame > 60) intervals[s.frame - 61] = uint32_t(us - prior);
        prior = us;
    }
    if (s.frame == 60) {
        s.elapsed = us;
        s.last = now();
        s.running = true;
    } else if (s.frame == 960) {
        change(s.active);
        s.elapsed = us - s.elapsed;
        s.running = s.armed = false;
        // Sort only after the timed window for nearest-rank percentiles.
        for (unsigned i = 1; i < 900; ++i) {
            const auto value = intervals[i];
            unsigned j = i;
            while (j && intervals[j - 1] > value) {
                intervals[j] = intervals[j - 1];
                --j;
            }
            intervals[j] = value;
        }
    }
}
}
