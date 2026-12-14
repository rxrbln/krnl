// I2C core time base: cycle counter calibrated against /dev/time, spin-loop fallback
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/i2c.h"

#include "usr/usr.h"
#include "common/ring_client.h"

namespace i2c {
namespace {

uint32_t g_ticks_per_ms = 0;   // counter ticks per millisecond (0: no counter)
uint64_t g_loops_per_ms = 0;   // spin iterations per millisecond for the fallback
uint64_t g_virtual_us = 0;     // fallback clock advanced by udelay()

bool counter_read(uint64_t* v) {
#if defined(__x86_64__)
    uint32_t lo, hi;
    asm volatile("rdtsc" : "=a"(lo), "=d"(hi));
    *v = (static_cast<uint64_t>(hi) << 32) | lo;
    return true;
#elif defined(__i386__)
    static int has_tsc = -1;
    if (has_tsc < 0) {
        uint32_t f0, f1;
        asm volatile("pushfl; pushfl; popl %0; movl %0, %1; xorl $0x200000, %0; pushl %0; popfl;"
                     "pushfl; popl %0; popfl" : "=&r"(f0), "=&r"(f1));
        has_tsc = 0;
        if ((f0 ^ f1) & 0x200000u) {
            uint32_t a = 1, b, c = 0, d;
            asm volatile("cpuid" : "+a"(a), "=b"(b), "+c"(c), "=d"(d));
            has_tsc = (d & 0x10u) ? 1 : 0;
        }
    }
    if (!has_tsc) return false;
    uint32_t lo, hi;
    asm volatile("rdtsc" : "=a"(lo), "=d"(hi));
    *v = (static_cast<uint64_t>(hi) << 32) | lo;
    return true;
#elif defined(__powerpc64__)
    uint64_t tb;
    asm volatile("mftb %0" : "=r"(tb));
    *v = tb;
    return true;
#elif defined(__powerpc__)
    uint32_t hi, lo, hi2;
    do {
        asm volatile("mftbu %0; mftb %1; mftbu %2" : "=r"(hi), "=r"(lo), "=r"(hi2));
    } while (hi != hi2);
    *v = (static_cast<uint64_t>(hi) << 32) | lo;
    return true;
#else
    (void)v;
    return false; // aarch64/riscv64 HALs do not enable user counter access
#endif
}

uint64_t delay_ticks(uint32_t us, uint64_t ticks_per_ms) {
    const uint64_t scaled = us * ticks_per_ms + 999u;
    if constexpr (sizeof(uintptr_t) == 4) return abi::divmod_u64_u32(scaled, 1000u);
    return scaled / 1000u;
}

[[gnu::noinline]] void spin(uint64_t loops) {
    for (uint64_t i = 0; i < loops; ++i) asm volatile("" ::: "memory");
}

uint64_t read_time_us(abi::IoRing& ring) {
    const int32_t fd = usr::p9_open(ring, "/dev/time", abi::kOpenRead);
    if (fd < 0) return 0;
    char buf[96]{};
    const int32_t n = usr::p9_read(ring, fd, buf, sizeof(buf) - 1);
    usr::close(ring, fd);
    for (int32_t i = 0; i + 3 < n; ++i) {
        if (buf[i] != 'u' || buf[i + 1] != 's' || buf[i + 2] != '=') continue;
        uint64_t v = 0;
        for (int32_t j = i + 3; j < n && buf[j] >= '0' && buf[j] <= '9'; ++j) v = v * 10u + static_cast<uint64_t>(buf[j] - '0');
        return v;
    }
    return 0;
}

} // namespace

void clock_init(abi::IoRing& ring) {
    if (g_ticks_per_ms || g_loops_per_ms) return;
    constexpr uint64_t kWindowUs = 20000;
    const uint64_t t0 = read_time_us(ring);
    if (t0 == 0) {
        g_loops_per_ms = 1000000; // no /dev/time: assume a fast CPU, delays only get longer
        return;
    }
    uint64_t c0 = 0, c1 = 0, t1 = t0, loops = 0;
    const bool have_counter = counter_read(&c0);
    while (t1 - t0 < kWindowUs) {
        if (!have_counter) {
            spin(1000);
            loops += 1000;
        }
        t1 = read_time_us(ring);
        if (t1 < t0) break;
    }
    // 64-by-32 divisions through abi::divmod_u64_u32: no libgcc helpers on 32-bit targets.
    const uint32_t dt = (t1 > t0) ? static_cast<uint32_t>(t1 - t0) : 1u;
    if (have_counter && counter_read(&c1) && c1 > c0) {
        const uint64_t tpm = abi::divmod_u64_u32((c1 - c0) * 1000u, dt);
        g_ticks_per_ms = tpm > 0xFFFFFFFFu ? 0u : static_cast<uint32_t>(tpm);
    }
    if (!g_ticks_per_ms) {
        // The window includes /dev/time reads, so loops/ms is an underestimate: delays err long.
        g_loops_per_ms = loops ? abi::divmod_u64_u32(loops * 1000u, dt) : 1000000;
        if (g_loops_per_ms == 0) g_loops_per_ms = 1;
    }
}

uint64_t now_us() {
    uint64_t c = 0;
    if (g_ticks_per_ms && counter_read(&c)) {
        uint32_t rem = 0;
        const uint64_t ms = abi::divmod_u64_u32(c, g_ticks_per_ms, &rem);
        return ms * 1000u + abi::divmod_u64_u32(static_cast<uint64_t>(rem) * 1000u, g_ticks_per_ms);
    }
    return g_virtual_us;
}

void udelay(uint32_t us) {
    uint64_t c0 = 0;
    if (g_ticks_per_ms && counter_read(&c0)) {
        const uint64_t want = delay_ticks(us, g_ticks_per_ms);
        uint64_t c = c0;
        while (c - c0 < want) {
            asm volatile("" ::: "memory");
            counter_read(&c);
        }
        return;
    }
    const uint64_t lpm = g_loops_per_ms ? g_loops_per_ms : 1000000;
    spin(delay_ticks(us, lpm));
    g_virtual_us += us;
}

void msleep(abi::IoRing* ring, uint32_t ms) {
    if (ring && ms >= 10) {
        (void)usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kSleep, 0, 0, 0, ms, 0));
        g_virtual_us += static_cast<uint64_t>(ms) * 1000u;
        return;
    }
    udelay(ms * 1000u);
}

} // namespace i2c
