// Userspace vDSO clock data layout and lock-free monotonic clock reader
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "syscall.h"

namespace abi {

constexpr uintptr_t kX86VdsoAddr        = 0xFF000000u;
constexpr uintptr_t kX86VdsoClockOffset = 0x40u;
constexpr uint32_t  kVdsoClockMagic     = 0x4B564453u; // "KVDS"

// Per-ISA fixed read-only vDSO clock page VA (top page of the user window on non-x86 ISAs).
#if defined(__i386__)
constexpr uintptr_t kVdsoClockAddr = kX86VdsoAddr + kX86VdsoClockOffset;
#elif defined(__x86_64__) || defined(__aarch64__)
constexpr uintptr_t kVdsoClockAddr = 0x0000004FFFFFF000ULL; // 0x1000000000 + 256 GiB - 4 KiB
#elif defined(__riscv) && __riscv_xlen == 64
constexpr uintptr_t kVdsoClockAddr = 0x0000002FFFFFF000ULL; // 0x1000000000 + 128 GiB - 4 KiB
#elif defined(__powerpc64__)
constexpr uintptr_t kVdsoClockAddr = 0x000000103FFFF000ULL; // 0x1000000000 + 1 GiB - 4 KiB
#elif defined(__riscv) && __riscv_xlen == 32
constexpr uintptr_t kVdsoClockAddr = 0xBFFFF000u;           // top page of 3 GiB user window [0x00100000..0xC0000000)
#elif defined(__powerpc__)
constexpr uintptr_t kVdsoClockAddr = 0x3DFFF000u;           // 0x10000000 + 736 MiB - 4 KiB
#elif defined(__hppa__)
constexpr uintptr_t kVdsoClockAddr = 0x4FFFF000u;           // 0x10000000 + 1 GiB - 4 KiB
#elif defined(__m68k__) || defined(__i860__)
constexpr uintptr_t kVdsoClockAddr = 0x1DFFF000u;           // 0x10000000 + 224 MiB - 4 KiB
#elif defined(__sparc__) && defined(__arch64__)
constexpr uintptr_t kVdsoClockAddr = 0x000000004FFFE000ULL; // 0x10000000 + 1 GiB - 8 KiB
#elif defined(__ia64__)
constexpr uintptr_t kVdsoClockAddr = 0x00000010FFFFF000ULL; // 0x1000000000 + 4 GiB - 4 KiB
#elif defined(__alpha__)
constexpr uintptr_t kVdsoClockAddr = 0x00000010FFFFE000ULL; // 0x1000000000 + 4 GiB - 8 KiB
#else
constexpr uintptr_t kVdsoClockAddr = 0u;
#endif

enum class VdsoTscMode : uint32_t {
    kNone        = 0,
    kRdtsc       = 1,
    kLfenceRdtsc = 2,
    kRdtscp      = 3,
    kArchCounter = 4, // Fixed-frequency architectural counter (cntvct_el0, rdtime, mftb, %tick)
    kPpc601Rtc   = 5, // PowerPC 601 RTCU (SPR 4, seconds) + RTCL (SPR 5, nanoseconds)
};

struct alignas(64) VdsoClockData {
    uint32_t magic;       // kVdsoClockMagic when initialized by kernel
    uint32_t seq;         // seqlock: even = stable, odd = update in progress
    uint32_t tsc_mode;    // VdsoTscMode (0 = inactive -> fall back to /dev/time)
    uint32_t ns_mult;     // delta_ns = (delta_cycles * ns_mult) >> ns_shift
    uint32_t ns_shift;    // 0..63
    uint32_t base_nsec;   // nanoseconds [0..999999999] at calibration snapshot
    uint64_t base_cycles; // hardware counter at calibration snapshot
    uint64_t base_sec;    // whole seconds at calibration snapshot
    uint32_t counter_retry_mask; // Low bits to check for an unstable carry
};
static_assert(sizeof(VdsoClockData) == 64);

// Immutable after SMP startup. Older kernels zero the page beyond the clock data.
constexpr uintptr_t kVdsoCpuFeaturesOffset = sizeof(VdsoClockData);
// x86 only. RDTSCP returns the CPU index and counter together, even across
// migration. A zero flag (also on older kernels) means no adjustment is needed.
constexpr uintptr_t kVdsoTscOffset = 128;
struct alignas(8) VdsoTscOffsets {
    uint32_t enabled;
    uint32_t reserved;
    uint64_t cycles[(4096 - kX86VdsoClockOffset - kVdsoTscOffset) / 8 - 1];
};

constexpr uint32_t kCpuAes = 1u << 0;
constexpr uint32_t kCpuClmul = 1u << 1;
constexpr uint32_t kCpuSha256 = 1u << 2;
constexpr uint32_t kCpuSha512 = 1u << 3;
constexpr uint32_t kCpuSha1 = 1u << 4;
constexpr uint32_t kCpuAesDecrypt = 1u << 5; // RV64 Zknd is independent of Zkne

// RV64 only. Vector crypto bits use the riscv_hwprobe EXT_0 positions.
// kCpuRvv also guarantees kernel context switching for V.
constexpr uint32_t kCpuRvv = 1u << 6;
// RV64 only, for generated code.
constexpr uint32_t kCpuZba = 1u << 8;
constexpr uint32_t kCpuZbb = 1u << 9;
constexpr uint32_t kCpuZbs = 1u << 10;
constexpr uint32_t kCpuZicond = 1u << 11;
constexpr uint32_t kCpuZvbb = 1u << 17;
constexpr uint32_t kCpuZvbc = 1u << 18;
constexpr uint32_t kCpuZvkg = 1u << 20;
constexpr uint32_t kCpuZvkned = 1u << 21;
constexpr uint32_t kCpuZvknha = 1u << 22;
constexpr uint32_t kCpuZvknhb = 1u << 23;
constexpr uint32_t kCpuVectorCrypto = kCpuZvbb | kCpuZvbc | kCpuZvkg | kCpuZvkned | kCpuZvknha | kCpuZvknhb;

inline uint32_t vdso_cpu_features() {
    const auto* features = reinterpret_cast<const uint32_t*>(kVdsoClockAddr + kVdsoCpuFeaturesOffset);
    return *features;
}

template <typename Read>
inline uint64_t read_stable_counter(uint32_t mask, Read read) {
    for (unsigned retry = 0; ; ++retry) {
        const uint64_t t = read();
        if (!mask || ((t + 1) & mask) > 1 || retry == 149) return t;
    }
}

#if defined(__i386__) || defined(__x86_64__) || defined(__aarch64__) || \
    defined(__riscv) || defined(__powerpc__) || (defined(__sparc__) && defined(__arch64__)) || defined(__ia64__)
namespace vdso_detail {

inline void cpu_relax() {
#if defined(__i386__) || defined(__x86_64__)
    asm volatile("pause" ::: "memory");
#elif defined(__aarch64__)
    asm volatile("yield" ::: "memory");
#else
    asm volatile("" ::: "memory");
#endif
}

inline uint64_t read_counter(uint32_t mode) {
#if defined(__i386__) || defined(__x86_64__)
    uint32_t lo = 0, hi = 0;
    if (mode == static_cast<uint32_t>(VdsoTscMode::kRdtscp)) {
        asm volatile(".byte 0x0f, 0x01, 0xf9" : "=a"(lo), "=d"(hi) : : "ecx", "memory");
    } else if (mode == static_cast<uint32_t>(VdsoTscMode::kLfenceRdtsc)) {
        asm volatile(".byte 0x0f, 0xae, 0xe8\n\trdtsc" : "=a"(lo), "=d"(hi) : : "memory");
    } else {
        asm volatile("rdtsc" : "=a"(lo), "=d"(hi) : : "memory");
    }
    return (static_cast<uint64_t>(hi) << 32) | lo;
#elif defined(__aarch64__)
    (void)mode;
    uint64_t t = 0;
    asm volatile("isb\n\tmrs %0, cntvct_el0" : "=r"(t) :: "memory");
    return t;
#elif defined(__riscv) && __riscv_xlen == 64
    (void)mode;
    uint64_t t = 0;
    asm volatile("rdtime %0" : "=r"(t) :: "memory");
    return t;
#elif defined(__riscv)
    (void)mode;
    uint32_t hi1 = 0, lo = 0, hi2 = 0;
    do {
        asm volatile("rdtimeh %0" : "=r"(hi1) :: "memory");
        asm volatile("rdtime  %0" : "=r"(lo)  :: "memory");
        asm volatile("rdtimeh %0" : "=r"(hi2) :: "memory");
    } while (hi1 != hi2);
    return (static_cast<uint64_t>(hi1) << 32) | lo;
#elif defined(__powerpc64__)
    (void)mode;
    uint64_t tb = 0;
    asm volatile("mftb %0" : "=r"(tb) :: "memory");
    return tb;
#elif defined(__powerpc__)
    if (mode == static_cast<uint32_t>(VdsoTscMode::kPpc601Rtc)) {
        uint32_t s1 = 0, ns = 0, s2 = 0;
        do {
            asm volatile("mfspr %0, 4" : "=r"(s1) :: "memory");
            asm volatile("mfspr %0, 5" : "=r"(ns) :: "memory");
            asm volatile("mfspr %0, 4" : "=r"(s2) :: "memory");
        } while (s1 != s2);
        return static_cast<uint64_t>(s1) * 1000000000ULL + ns;
    }
    uint32_t hi1 = 0, lo = 0, hi2 = 0;
    do {
        asm volatile("mftbu %0" : "=r"(hi1) :: "memory");
        asm volatile("mftb  %0" : "=r"(lo)  :: "memory");
        asm volatile("mftbu %0" : "=r"(hi2) :: "memory");
    } while (hi1 != hi2);
    return (static_cast<uint64_t>(hi1) << 32) | lo;
#elif defined(__sparc__) && defined(__arch64__)
    (void)mode;
    uint64_t t = 0;
    asm volatile("rd %%tick, %0" : "=r"(t) :: "memory");
    return t & ~(1ULL << 63);
#elif defined(__ia64__)
    (void)mode;
    uint64_t t = 0;
    asm volatile("mov %0 = ar.itc" : "=r"(t) :: "memory");
    return t;
#endif
}

inline uint64_t scale_cycles(uint64_t cycles, uint32_t mult, uint32_t shift) {
    const uint64_t lo = (cycles & 0xFFFFFFFFULL) * mult;
    const uint64_t hi = (cycles >> 32) * mult;
    if (shift >= 32u) {
        return (hi + (lo >> 32)) >> (shift - 32u);
    }
    return (hi << (32u - shift)) + (lo >> shift);
}

} // namespace vdso_detail

inline bool vdso_monotonic_timespec(uint64_t* out_sec, uint32_t* out_nsec) {
#if defined(__linux__) || defined(__APPLE__) || defined(_WIN32)
    (void)out_sec;
    (void)out_nsec;
    return false;
#else
    const auto* v = reinterpret_cast<const VdsoClockData*>(kVdsoClockAddr);
    if (__atomic_load_n(&v->magic, __ATOMIC_ACQUIRE) != kVdsoClockMagic) return false;
    for (;;) {
        const uint32_t s0 = __atomic_load_n(&v->seq, __ATOMIC_ACQUIRE);
        if (s0 & 1u) {
            vdso_detail::cpu_relax();
            continue;
        }
        const uint32_t mode = v->tsc_mode;
        const uint32_t ns_mult = v->ns_mult;
        const uint32_t ns_shift = v->ns_shift;
        const uint32_t base_nsec = v->base_nsec;
        const uint64_t base_cycles = v->base_cycles;
        const uint64_t base_sec = v->base_sec;
        if (mode == 0u || ns_mult == 0u || ns_shift > 63u) {
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            if (__atomic_load_n(&v->seq, __ATOMIC_RELAXED) == s0) return false;
            continue;
        }
#if defined(__aarch64__)
        const uint64_t c = read_stable_counter(v->counter_retry_mask, [mode] { return vdso_detail::read_counter(mode); });
#else
        const uint64_t c = vdso_detail::read_counter(mode);
#endif
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (__atomic_load_n(&v->seq, __ATOMIC_RELAXED) != s0) continue;
        const uint64_t delta_c = static_cast<int64_t>(c - base_cycles) > 0 ? (c - base_cycles) : 0ULL;
        uint64_t nsec = static_cast<uint64_t>(base_nsec) + vdso_detail::scale_cycles(delta_c, ns_mult, ns_shift);
        uint64_t sec = base_sec;
        if (nsec >= 1000000000ULL) {
            if (nsec < 2000000000ULL) {
                ++sec;
                nsec -= 1000000000ULL;
            } else {
                uint32_t rem = 0;
                sec += divmod_u64_u32(nsec, 1000000000u, &rem);
                nsec = rem;
            }
        }
        *out_sec = sec;
        *out_nsec = static_cast<uint32_t>(nsec);
        return true;
    }
#endif
}

inline bool vdso_monotonic_ns(uint64_t* out_ns) {
#if defined(__linux__) || defined(__APPLE__) || defined(_WIN32)
    (void)out_ns;
    return false;
#else
    const auto* v = reinterpret_cast<const VdsoClockData*>(kVdsoClockAddr);
    if (__atomic_load_n(&v->magic, __ATOMIC_ACQUIRE) != kVdsoClockMagic) return false;
    for (;;) {
        const uint32_t s0 = __atomic_load_n(&v->seq, __ATOMIC_ACQUIRE);
        if (s0 & 1u) {
            vdso_detail::cpu_relax();
            continue;
        }
        const uint32_t mode = v->tsc_mode;
        const uint32_t ns_mult = v->ns_mult;
        const uint32_t ns_shift = v->ns_shift;
        const uint32_t base_nsec = v->base_nsec;
        const uint64_t base_cycles = v->base_cycles;
        const uint64_t base_sec = v->base_sec;
        if (mode == 0u || ns_mult == 0u || ns_shift > 63u) {
            __atomic_thread_fence(__ATOMIC_ACQUIRE);
            if (__atomic_load_n(&v->seq, __ATOMIC_RELAXED) == s0) return false;
            continue;
        }
#if defined(__aarch64__)
        const uint64_t c = read_stable_counter(v->counter_retry_mask, [mode] { return vdso_detail::read_counter(mode); });
#else
        const uint64_t c = vdso_detail::read_counter(mode);
#endif
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (__atomic_load_n(&v->seq, __ATOMIC_RELAXED) != s0) continue;
        const uint64_t delta_c = static_cast<int64_t>(c - base_cycles) > 0 ? (c - base_cycles) : 0ULL;
        *out_ns = base_sec * 1000000000ULL + static_cast<uint64_t>(base_nsec) +
                  vdso_detail::scale_cycles(delta_c, ns_mult, ns_shift);
        return true;
    }
#endif
}

inline bool vdso_monotonic_us(uint64_t* out_us) {
    uint64_t sec = 0;
    uint32_t nsec = 0;
    if (!vdso_monotonic_timespec(&sec, &nsec)) return false;
    *out_us = sec * 1000000ULL + (nsec / 1000u);
    return true;
}
#else
inline bool vdso_monotonic_timespec(uint64_t*, uint32_t*) { return false; }
inline bool vdso_monotonic_ns(uint64_t*) { return false; }
inline bool vdso_monotonic_us(uint64_t*) { return false; }
#endif

} // namespace abi
