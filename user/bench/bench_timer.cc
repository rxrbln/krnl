// Timer sleep accuracy, jitter, and concurrent timer storm benchmark
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bench/bench_util.h"
#include "libc/stdlib.h"
#include "libc/sys/wait.h"

namespace {

bool bench_sleep_accuracy(uint32_t ms, uint32_t count) {
    const uint64_t target_us = static_cast<uint64_t>(ms) * 1000ULL;
    uint64_t min_over = UINT64_MAX, max_over = 0, sum_over = 0, sum_elap = 0;
    uint32_t early = 0;

    for (uint32_t i = 0; i < count; ++i) {
        const uint64_t t0 = bench::now_us();
        bench::sleep_ms(ms);
        const uint64_t t1 = bench::now_us();
        const uint64_t dt = (t1 >= t0) ? (t1 - t0) : 0;
        sum_elap += dt;
        const uint64_t over = (dt > target_us) ? (dt - target_us) : 0;
        if (dt + 15000ULL < target_us) {
            ++early;
        }
        if (over < min_over) min_over = over;
        if (over > max_over) max_over = over;
        sum_over += over;
    }

    const uint64_t avg_elap = sum_elap / count;
    const uint64_t avg_over = sum_over / count;
    printf("[bench_timer] sleep_%ums: n=%u avg_us=%llu over_us(min=%llu avg=%llu max=%llu) early=%u\n",
           ms, count,
           static_cast<unsigned long long>(avg_elap),
           static_cast<unsigned long long>(min_over),
           static_cast<unsigned long long>(avg_over),
           static_cast<unsigned long long>(max_over),
           early);
    return early == 0 && avg_elap > 0;
}

bool bench_timer_storm(uint32_t nchildren) {
    static constexpr uint32_t kDeadlines[6] = {10, 20, 30, 15, 25, 35};
    constexpr uint32_t kRounds = 3;
    constexpr uint32_t kMaxChildren = 16;
    if (nchildren < 1) nchildren = 1;
    if (nchildren > kMaxChildren) nchildren = kMaxChildren;

    pid_t pids[kMaxChildren]{};
    const uint64_t t0 = bench::now_us();

    for (uint32_t i = 0; i < nchildren; ++i) {
        const pid_t pid = fork();
        if (pid < 0) {
            printf("[bench_timer] fork() failed at child %u\n", i);
            for (uint32_t j = 0; j < i; ++j) {
                int st = 0;
                waitpid(pids[j], &st, 0);
            }
            return false;
        }
        if (pid == 0) {
            const uint64_t ct0 = bench::now_us();
            uint32_t total_ms = 0;
            for (uint32_t r = 0; r < kRounds; ++r) {
                const uint32_t d = kDeadlines[(i + r) % 6u];
                bench::sleep_ms(d);
                total_ms += d;
            }
            const uint64_t ct1 = bench::now_us();
            const uint64_t dt = (ct1 >= ct0) ? (ct1 - ct0) : 0;
            // Verify monotonic time advanced and didn't return immediately.
            _exit((dt >= static_cast<uint64_t>(total_ms) * 500ULL) ? 0 : 2);
        }
        pids[i] = pid;
    }

    uint32_t ok_cnt = 0;
    for (uint32_t i = 0; i < nchildren; ++i) {
        int st = -1;
        const pid_t w = waitpid(pids[i], &st, 0);
        if (w == pids[i] && st == 0) ++ok_cnt;
    }
    const uint64_t wall_us = bench::now_us() - t0;
    printf("[bench_timer] storm: children=%u rounds=%u ok=%u/%u wall_ms=%llu\n",
           nchildren, kRounds, ok_cnt, nchildren,
           static_cast<unsigned long long>(wall_us / 1000ULL));
    return ok_cnt == nchildren;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    uint32_t nchildren = 6;
    if (argc >= 2) {
        const int v = atoi(argv[1]);
        if (v >= 1 && v <= 16) nchildren = static_cast<uint32_t>(v);
    }

    printf("[bench_timer] start cpus=%u\n", bench::cpu_count());
    const bool ok10 = bench_sleep_accuracy(10, 20);
    const bool ok20 = bench_sleep_accuracy(20, 10);
    const bool ok50 = bench_sleep_accuracy(50, 5);
    const bool okst = bench_timer_storm(nchildren);
    const bool pass = ok10 && ok20 && ok50 && okst;
    printf("[bench_timer] %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}
