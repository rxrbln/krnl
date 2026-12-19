// SMP CPU-bound compute scaling and kernel lock contention benchmark
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bench/bench_util.h"
#include "libc/stdlib.h"
#include "libc/sys/wait.h"

namespace {

constexpr uint32_t kMaxWorkers = 4;

// Deterministic integer compute kernel (xorshift64* + bit-mix).
uint64_t compute_kernel(uint32_t iters) {
    uint64_t x = 0x9E3779B97F4A7C15ULL;
    uint64_t acc = 0xD1B54A32D192ED03ULL;
    for (uint32_t i = 0; i < iters; ++i) {
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        acc = (acc * 0x2545F4914F6CDD1DULL) ^ (x + i);
    }
    return acc;
}

bool run_cpu_scaling(uint32_t ncpus) {
#if __SIZEOF_POINTER__ == 8
    constexpr uint32_t kWorkIters = 6000000;
#else
    constexpr uint32_t kWorkIters = 1500000;
#endif
    const uint64_t expected = compute_kernel(1024);
    (void)expected;

    uint32_t counts[3] = {1, 2, ncpus > kMaxWorkers ? kMaxWorkers : ncpus};
    uint32_t nruns = 1;
    if (counts[2] >= 2) nruns = 2;
    if (counts[2] > 2) nruns = 3;

    uint64_t base_us = 0, ref_hash = 0;

    for (uint32_t r = 0; r < nruns; ++r) {
        const uint32_t w = counts[r];
        int pipes[kMaxWorkers][2];
        pid_t pids[kMaxWorkers]{};

        for (uint32_t i = 0; i < w; ++i) {
            if (pipe(pipes[i]) != 0) return false;
        }

        const uint64_t t0 = bench::now_us();
        for (uint32_t i = 0; i < w; ++i) {
            const pid_t pid = fork();
            if (pid < 0) return false;
            if (pid == 0) {
                for (uint32_t j = 0; j < w; ++j) {
                    close(pipes[j][0]);
                    if (j != i) close(pipes[j][1]);
                }
                const uint64_t h = compute_kernel(kWorkIters);
                (void)bench::write_all(pipes[i][1], &h, sizeof(h));
                close(pipes[i][1]);
                _exit(0);
            }
            pids[i] = pid;
            close(pipes[i][1]);
        }

        bool ok = true;
        for (uint32_t i = 0; i < w; ++i) {
            uint64_t h = 0;
            if (!bench::read_all(pipes[i][0], &h, sizeof(h))) ok = false;
            close(pipes[i][0]);
            int st = -1;
            if (waitpid(pids[i], &st, 0) != pids[i] || st != 0) ok = false;
            if (r == 0 && i == 0) ref_hash = h;
            else if (h != ref_hash) ok = false;
        }
        const uint64_t dt_us = bench::now_us() - t0;
        if (!ok) {
            printf("[bench_smp] cpu_scale workers=%u failed\n", w);
            return false;
        }
        if (r == 0) base_us = dt_us;

        // Aggregate throughput speedup relative to 1 worker: (w * base_us) / dt_us.
        const uint64_t sp_x100 = (dt_us > 0) ? ((base_us * 100ULL * w) / dt_us) : 100ULL;
        const uint64_t sp_int = sp_x100 / 100ULL;
        const uint32_t sp_dec = static_cast<uint32_t>(sp_x100 % 100ULL);
        printf("[bench_smp] cpu_scale: workers=%u wall_ms=%llu us=%llu speedup=%llu.%02ux\n",
               w,
               static_cast<unsigned long long>(dt_us / 1000ULL),
               static_cast<unsigned long long>(dt_us),
               static_cast<unsigned long long>(sp_int), sp_dec);
    }
    return true;
}

bool run_lock_contention(uint32_t ncpus) {
    constexpr uint32_t kItersPerWorker = 1000; // 3 syscalls/iter = 3000 ops/worker
    uint32_t counts[3] = {1, 2, ncpus > kMaxWorkers ? kMaxWorkers : ncpus};
    uint32_t nruns = 1;
    if (counts[2] >= 2) nruns = 2;
    if (counts[2] > 2) nruns = 3;

    for (uint32_t r = 0; r < nruns; ++r) {
        const uint32_t w = counts[r];
        pid_t pids[kMaxWorkers]{};

        bench::PerfSnap p0, p1;
        bench::read_perf(p0);
        const uint64_t t0 = bench::now_us();

        for (uint32_t i = 0; i < w; ++i) {
            const pid_t pid = fork();
            if (pid < 0) return false;
            if (pid == 0) {
                const int nfd = open("/dev/null", O_RDONLY);
                if (nfd < 0) _exit(1);
                char nbuf[16]{};
                char ubuf[96]{};
                for (uint32_t k = 0; k < kItersPerWorker; ++k) {
                    if (read(nfd, nbuf, sizeof(nbuf)) < 0) _exit(2);
                    bench::yield_cpu();
                    if (readfile(AT_FDCWD, "/proc/uptime", ubuf, sizeof(ubuf) - 1, 0) <= 0) _exit(3);
                }
                close(nfd);
                _exit(0);
            }
            pids[i] = pid;
        }

        uint32_t ok_cnt = 0;
        for (uint32_t i = 0; i < w; ++i) {
            int st = -1;
            if (waitpid(pids[i], &st, 0) == pids[i] && st == 0) ++ok_cnt;
        }
        const uint64_t dt_us = bench::now_us() - t0;
        bench::read_perf(p1);
        if (ok_cnt != w) {
            printf("[bench_smp] lock_contention workers=%u failed (%u/%u)\n", w, ok_cnt, w);
            return false;
        }

        const bench::PerfSnap pd = bench::diff_perf(p0, p1);
        const uint64_t total_ops = static_cast<uint64_t>(w) * kItersPerWorker * 3ULL;
        printf("[bench_smp] lock_contention: workers=%u wall_ms=%llu ops/s=%llu lspin=%llu sw=%llu sys=%llu\n",
               w,
               static_cast<unsigned long long>(dt_us / 1000ULL),
               static_cast<unsigned long long>(bench::rate_per_sec(total_ops, dt_us)),
               static_cast<unsigned long long>(pd.lspin),
               static_cast<unsigned long long>(pd.sw),
               static_cast<unsigned long long>(pd.sys));
    }
    return true;
}

} // namespace

extern "C" int main(void) {
    const uint32_t ncpus = bench::cpu_count();
    printf("[bench_smp] start cpus=%u\n", ncpus);
    const bool ok1 = run_cpu_scaling(ncpus);
    const bool ok2 = run_lock_contention(ncpus);
    const bool pass = ok1 && ok2;
    printf("[bench_smp] %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}
