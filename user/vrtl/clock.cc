// vrtl: the host's time
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "clock.h"

#include "abi/vdso.h"
#include "libc/time.h"

namespace vrtl {

namespace {

uint64_t read_monotonic_ns() {
    timespec t{};
    clock_gettime(CLOCK_MONOTONIC, &t);
    return static_cast<uint64_t>(t.tv_sec) * 1'000'000'000ULL + static_cast<uint64_t>(t.tv_nsec);
}

#if defined(__x86_64__) || defined(__i386__)

constexpr uint64_t kCalibMinNs = 2'000'000ULL;       // 2 ms calibration window
constexpr uint64_t kReanchorNs = 1'000'000'000ULL;   // re-anchor every ~1 s
// Valid TSC frequency range: 200 MHz (scale = 5 << 32) .. 16 GHz (scale = (1 << 32) / 16)
constexpr uint64_t kMinScaleQ32 = (1ULL << 32) / 16u;
constexpr uint64_t kMaxScaleQ32 = 5ULL << 32;
constexpr uint64_t kBackwardJumpTicks = 1'000'000ULL;

struct alignas(64) FastClock {
    uint32_t avail;     // 0 = uninit, 1 = unavailable, 2 = invariant TSC ready
    uint32_t seq;       // seqlock: odd while updating base/scale
    alignas(8) uint64_t base_ns;
    alignas(8) uint64_t base_tsc;
    alignas(8) uint64_t scale_q32; // (dt_ns << 32) / dt_tsc
};

FastClock g_clock{};

inline uint64_t read_tsc_ordered() {
    uint32_t lo = 0, hi = 0;
    asm volatile("lfence\n\trdtsc" : "=a"(lo), "=d"(hi));
    return (static_cast<uint64_t>(hi) << 32) | lo;
}

inline uint64_t mul_q32(uint64_t delta, uint64_t scale_q32) {
#if defined(__SIZEOF_INT128__)
    return static_cast<uint64_t>((static_cast<unsigned __int128>(delta) * scale_q32) >> 32);
#else
    const uint64_t d_lo = delta & 0xFFFFFFFFULL;
    const uint64_t d_hi = delta >> 32;
    const uint64_t s_lo = scale_q32 & 0xFFFFFFFFULL;
    const uint64_t s_hi = scale_q32 >> 32;
    return ((d_hi * s_hi) << 32) + d_hi * s_lo + d_lo * s_hi + ((d_lo * s_lo) >> 32);
#endif
}

inline uint64_t div_q32(uint64_t dt_ns, uint64_t dt_tsc) {
    uint64_t num = dt_ns;
    uint64_t den = dt_tsc;
    while (num >= (1ULL << 32) && den > 1u) {
        num >>= 1;
        den >>= 1;
    }
    return den != 0 ? (num << 32) / den : 0;
}

inline uint64_t clamp_monotonic(uint64_t ns) {
    thread_local uint64_t tl_last_ns = 0;
    if (__builtin_expect(ns < tl_last_ns, 0)) return tl_last_ns;
    tl_last_ns = ns;
    return ns;
}

bool probe_invariant_tsc() {
    auto cpuid = [](uint32_t leaf, uint32_t& a, uint32_t& b, uint32_t& c, uint32_t& d) {
        a = leaf;
        c = 0;
        asm volatile("cpuid" : "+a"(a), "=b"(b), "+c"(c), "=d"(d));
    };
    uint32_t a = 0, b = 0, c = 0, d = 0;
#if defined(__i386__)
    cpuid(0u, a, b, c, d);
    if (a < 1u) return false;
    cpuid(1u, a, b, c, d);
    if ((d & (1u << 26)) == 0u) return false; // SSE2 required for lfence
#endif
    cpuid(0x80000000u, a, b, c, d);
    if (a < 0x80000007u) return false;
    cpuid(0x80000007u, a, b, c, d);
    return (d & (1u << 8)) != 0u; // Invariant TSC
}

#endif

} // namespace

uint64_t now_ns() {
#if defined(__x86_64__) || defined(__i386__)
    // Fast vDSO path: plain non-atomic reads inside the vDSO seqlock (zero x87, zero cmpxchg8b, works without SSE2).
    uint64_t vdso_ns = 0;
    if (__builtin_expect(abi::vdso_monotonic_ns(&vdso_ns), 1)) {
        return clamp_monotonic(vdso_ns);
    }

    uint32_t avail = __atomic_load_n(&g_clock.avail, __ATOMIC_ACQUIRE);
    if (__builtin_expect(avail == 0u, 0)) {
        avail = probe_invariant_tsc() ? 2u : 1u;
        __atomic_store_n(&g_clock.avail, avail, __ATOMIC_RELEASE);
    }
    if (__builtin_expect(avail == 1u, 0)) {
        return clamp_monotonic(read_monotonic_ns());
    }

    // Lock-free seqlock fast path: plain non-atomic field reads protected by seq + acquire fences.
    const uint32_t s1 = __atomic_load_n(&g_clock.seq, __ATOMIC_ACQUIRE);
    if (__builtin_expect((s1 & 1u) == 0u, 1)) {
        const uint64_t base_ns = g_clock.base_ns;
        const uint64_t base_tsc = g_clock.base_tsc;
        const uint64_t scale = g_clock.scale_q32;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (__builtin_expect(__atomic_load_n(&g_clock.seq, __ATOMIC_RELAXED) == s1 && scale != 0u, 1)) {
            const uint64_t tsc = read_tsc_ordered();
            if (__builtin_expect(tsc >= base_tsc, 1)) {
                const uint64_t delta_ns = mul_q32(tsc - base_tsc, scale);
                if (__builtin_expect(delta_ns < kReanchorNs, 1)) {
                    return clamp_monotonic(base_ns + delta_ns);
                }
            }
        }
    }

    // Slow path: initial anchor, calibration, periodic ~1s re-anchor, or backward TSC (S3/S4 resume).
    const uint64_t r0 = read_tsc_ordered();
    const uint64_t t_now = read_monotonic_ns();
    const uint64_t r1 = read_tsc_ordered();
    const uint64_t r_now = (r1 >= r0) ? (r0 + ((r1 - r0) >> 1)) : r1;

    uint32_t s = __atomic_load_n(&g_clock.seq, __ATOMIC_ACQUIRE);
    if ((s & 1u) == 0u &&
        __atomic_compare_exchange_n(&g_clock.seq, &s, s + 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
        __atomic_thread_fence(__ATOMIC_RELEASE);
        const uint64_t cur_base_ns = g_clock.base_ns;
        const uint64_t cur_base_tsc = g_clock.base_tsc;
        if (cur_base_ns == 0u) {
            g_clock.base_ns = t_now;
            g_clock.base_tsc = r_now;
            g_clock.scale_q32 = 0u;
        } else if (t_now <= cur_base_ns ||
                   (r_now < cur_base_tsc && (cur_base_tsc - r_now) > kBackwardJumpTicks)) {
            // TSC jumped backward (e.g. S3/S4 resume): drop calibration and re-anchor cleanly.
            g_clock.base_ns = t_now;
            g_clock.base_tsc = r_now;
            g_clock.scale_q32 = 0u;
        } else if (r_now > cur_base_tsc && (t_now - cur_base_ns) >= kCalibMinNs) {
            const uint64_t scale = div_q32(t_now - cur_base_ns, r_now - cur_base_tsc);
            if (scale >= kMinScaleQ32 && scale <= kMaxScaleQ32) {
                g_clock.scale_q32 = scale;
                g_clock.base_ns = t_now;
                g_clock.base_tsc = r_now;
            } else {
                // Out-of-range sample (e.g. preempted during calibration): re-anchor and retry.
                g_clock.base_ns = t_now;
                g_clock.base_tsc = r_now;
                g_clock.scale_q32 = 0u;
            }
        }
        __atomic_store_n(&g_clock.seq, s + 2u, __ATOMIC_RELEASE);
    }
    return clamp_monotonic(t_now);
#else
    uint64_t vdso_ns = 0;
    if (__builtin_expect(abi::vdso_monotonic_ns(&vdso_ns), 1)) return vdso_ns;
    return read_monotonic_ns();
#endif
}

} // namespace vrtl
