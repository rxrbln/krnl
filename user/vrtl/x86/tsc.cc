// vrtl: the time stamp counter of an x86 host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "clock.h"

#include "abi/vdso.h"
#include "hw/x86_cpuid.h"
#include "libc/poll.h"

namespace vrtl {

#if defined(__x86_64__) || defined(__i386__)
#if !defined(__linux__)
static const auto* const offsets = reinterpret_cast<const abi::VdsoTscOffsets*>(abi::kVdsoClockAddr + abi::kVdsoTscOffset);
#endif

uint64_t rdtsc() {
    uint32_t lo, hi;
#if !defined(__linux__)
    if (__atomic_load_n(&offsets->enabled, __ATOMIC_ACQUIRE)) {
        uint32_t cpu;
        asm volatile("rdtscp" : "=a"(lo), "=d"(hi), "=c"(cpu) : : "memory");
        const uint64_t offset = cpu < sizeof(offsets->cycles) / sizeof(uint64_t) ? offsets->cycles[cpu] : 0;
        return ((static_cast<uint64_t>(hi) << 32) | lo) + offset;
    }
#endif
#if defined(__x86_64__)
    asm volatile("lfence\n\trdtsc" : "=a"(lo), "=d"(hi));
#else
    asm volatile("rdtsc" : "=a"(lo), "=d"(hi));
#endif
    return static_cast<uint64_t>(hi) << 32 | lo;
}

uint32_t measure_tsc_khz() {
    using namespace hw::cpuid;
    auto cpuid = [](uint32_t leaf, uint32_t& a, uint32_t& b, uint32_t& c, uint32_t& d) {
        a = leaf, c = 0;
        asm volatile("cpuid" : "+a"(a), "=b"(b), "+c"(c), "=d"(d));
    };
    uint32_t a = 0, b = 0, c = 0, d = 0;
    cpuid(kLeafVendor, a, b, c, d);
    const uint32_t max_leaf = a;
    if (max_leaf >= kLeafTscCrystal) {
        cpuid(kLeafTscCrystal, a, b, c, d);
        if (a && b && c) {
            const uint64_t khz = uint64_t{c} * b / a / 1000u;
            if (khz > 0 && khz <= 0xFFFFFFFFu) return static_cast<uint32_t>(khz);
        }
    }
    if (max_leaf >= kLeafProcessorFreq) {
        cpuid(kLeafProcessorFreq, a, b, c, d);
        const uint32_t mhz = a & l16_eax::kBaseMhzMask;
        if (mhz) return mhz * 1000u;
    }
#if defined(__i386__)
    bool has_sse2 = false;
    if (max_leaf >= kLeafFeatures) {
        cpuid(kLeafFeatures, a, b, c, d);
        has_sse2 = (d & l1_edx::kSse2) != 0u;
    }
#endif
    auto rdtsc_serial = [&]() -> uint64_t {
#if !defined(__linux__)
        if (__atomic_load_n(&offsets->enabled, __ATOMIC_ACQUIRE)) {
            const uint64_t t = rdtsc();
#if defined(__x86_64__)
            asm volatile("lfence" ::: "memory");
#endif
            return t;
        }
#endif
#if defined(__x86_64__)
        uint32_t lo, hi;
        asm volatile("lfence\n\trdtsc\n\tlfence" : "=a"(lo), "=d"(hi));
        return static_cast<uint64_t>(hi) << 32 | lo;
#else
        if (has_sse2) {
            uint32_t lo, hi;
            asm volatile("lfence\n\trdtsc\n\tlfence" : "=a"(lo), "=d"(hi));
            return static_cast<uint64_t>(hi) << 32 | lo;
        }
        uint32_t sa = 0, sb = 0, sc = 0, sd = 0;
        cpuid(kLeafVendor, sa, sb, sc, sd);
        return rdtsc();
#endif
    };
    const uint64_t t0 = now_ns(), c0 = rdtsc_serial();
    poll(nullptr, 0, 5);
    const uint64_t t1 = now_ns(), c1 = rdtsc_serial();
    if (t1 <= t0 || c1 <= c0) return 1u;
    const uint64_t dt = t1 - t0, dc = c1 - c0;
    const uint64_t q = dc / dt;
    if (q > 0xFFFFFFFFu / 1'000'000u) return 0xFFFFFFFFu;
    const uint64_t rem = dc % dt;
    const uint64_t khz = q * 1'000'000u + (rem <= ~uint64_t{0} / 1'000'000u ? rem * 1'000'000u / dt : rem / (dt / 1'000'000u));
    return khz == 0 ? 1u : khz > 0xFFFFFFFFu ? 0xFFFFFFFFu : static_cast<uint32_t>(khz);
}
#elif defined(__aarch64__)
uint64_t rdtsc() {
    static uint64_t mult = 0;
    uint64_t cnt = 0;
    asm volatile("mrs %0, cntvct_el0" : "=r"(cnt));
    uint64_t m = __atomic_load_n(&mult, __ATOMIC_RELAXED);
    if (!m) {
        uint64_t freq = 0;
        asm volatile("mrs %0, cntfrq_el0" : "=r"(freq));
        m = freq ? (1'000'000'000ull << 32) / freq : (1ull << 32);
        __atomic_store_n(&mult, m, __ATOMIC_RELAXED);
    }
    return static_cast<uint64_t>((static_cast<unsigned __int128>(cnt) * m) >> 32);
}
uint32_t measure_tsc_khz() { return 1'000'000u; }
#else
uint64_t rdtsc() { return now_ns(); }
uint32_t measure_tsc_khz() { return 1'000'000u; }
#endif

} // namespace vrtl
