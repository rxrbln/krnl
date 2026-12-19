// Combined multi-subsystem stability and endurance stress test
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bench/bench_util.h"
#include "libc/stdlib.h"
#include "libc/sys/wait.h"

namespace {

// (a) Fork/wait storm worker.
int worker_fork_storm(uint32_t round) {
    constexpr uint32_t kForks = 8;
    for (uint32_t i = 0; i < kForks; ++i) {
        const pid_t pid = fork();
        if (pid < 0) return 10;
        if (pid == 0) {
            volatile uint32_t acc = round * 17u + i;
            for (uint32_t k = 0; k < 1000; ++k) acc = acc * 33u + k;
            _exit(static_cast<int>((i + 1u) & 0x3Fu));
        }
        int st = -1;
        if (waitpid(pid, &st, 0) != pid || !WIFEXITED(st) || WEXITSTATUS(st) != static_cast<int>((i + 1u) & 0x3Fu)) {
            return 11;
        }
    }
    return 0;
}

// (b) Pipe producer/consumer flood with byte-pattern integrity check.
int worker_pipe_flood(uint32_t round) {
    int p[2] = {-1, -1};
    if (pipe(p) != 0) return 20;

    constexpr size_t kChunk = 512;
    constexpr uint32_t kChunks = 256; // 128 KiB
    const pid_t pid = fork();
    if (pid < 0) {
        close(p[0]); close(p[1]);
        return 21;
    }
    if (pid == 0) {
        close(p[0]);
        uint8_t buf[kChunk];
        for (uint32_t c = 0; c < kChunks; ++c) {
            for (size_t i = 0; i < kChunk; ++i) {
                buf[i] = static_cast<uint8_t>((round * 7u + c * 13u + i) & 0xFFu);
            }
            if (!bench::pipe_write_all(p[1], buf, kChunk)) _exit(22);
        }
        close(p[1]);
        _exit(0);
    }

    close(p[1]);
    uint8_t buf[kChunk];
    bool ok = true;
    for (uint32_t c = 0; c < kChunks; ++c) {
        if (!bench::read_all(p[0], buf, kChunk)) {
            ok = false;
            break;
        }
        for (size_t i = 0; i < kChunk; ++i) {
            const uint8_t exp = static_cast<uint8_t>((round * 7u + c * 13u + i) & 0xFFu);
            if (buf[i] != exp) {
                ok = false;
                break;
            }
        }
        if (!ok) break;
    }
    close(p[0]);
    int st = -1;
    const pid_t w = waitpid(pid, &st, 0);
    return (ok && w == pid && st == 0) ? 0 : 23;
}

// (c) Lazy alloc/touch/free + CoW faults.
int worker_vm_cow(uint32_t round) {
    abi::IoRing ring;
    usr::ring_init(ring);

    constexpr uint32_t kPages = 32; // 128 KiB
    constexpr size_t kBytes = static_cast<size_t>(kPages) * 4096u;
    uint8_t* mem = static_cast<uint8_t*>(
        bench::kmap_anon(ring, kBytes, abi::kProtRead | abi::kProtWrite | abi::kMapLazy));
    if (!mem) return 30;

    for (uint32_t p = 0; p < kPages; ++p) {
        volatile uint8_t* pg = mem + static_cast<size_t>(p) * 4096u;
        if (*pg != 0) {
            bench::kunmap_anon(ring, mem, kBytes);
            return 31;
        }
        *pg = static_cast<uint8_t>((0xC0u + round + p) & 0xFFu);
    }

    const pid_t pid = fork();
    if (pid < 0) {
        bench::kunmap_anon(ring, mem, kBytes);
        return 32;
    }
    if (pid == 0) {
        for (uint32_t p = 0; p < kPages; ++p) {
            volatile uint8_t* pg = mem + static_cast<size_t>(p) * 4096u;
            if (*pg != static_cast<uint8_t>((0xC0u + round + p) & 0xFFu)) _exit(33);
            *pg = static_cast<uint8_t>((0x55u ^ p) & 0xFFu);
        }
        _exit(0);
    }

    int st = -1;
    const pid_t w = waitpid(pid, &st, 0);
    bool intact = true;
    for (uint32_t p = 0; p < kPages; ++p) {
        if (mem[static_cast<size_t>(p) * 4096u] != static_cast<uint8_t>((0xC0u + round + p) & 0xFFu)) {
            intact = false;
            break;
        }
    }
    const bool um = bench::kunmap_anon(ring, mem, kBytes);
    return (w == pid && st == 0 && intact && um) ? 0 : 34;
}

// (d) Staggered timer sleeps.
int worker_timer_sleep(uint32_t round) {
    const uint64_t t0 = bench::now_us();
    const uint32_t d1 = 10u + (round % 3u) * 5u;
    const uint32_t d2 = 15u + (round % 2u) * 5u;
    bench::sleep_ms(d1);
    bench::sleep_ms(d2);
    const uint64_t t1 = bench::now_us();
    return (t1 > t0) ? 0 : 40;
}

// (e) /tmp & /proc VFS churn.
int worker_vfs_churn(uint32_t round) {
    char buf[256]{};
    for (uint32_t i = 0; i < 20; ++i) {
        if (readfile(AT_FDCWD, "/proc/uptime", buf, sizeof(buf) - 1, 0) <= 0) return 50;
        if (readfile(AT_FDCWD, "/proc/meminfo", buf, sizeof(buf) - 1, 0) <= 0) return 51;
        if (readfile(AT_FDCWD, "/proc/cpuinfo", buf, sizeof(buf) - 1, 0) <= 0) return 52;
    }

    // Exercise user-space tmpfs-srv via /tmp/note.
    char note[32]{};
    snprintf(note, sizeof(note), "stress-r%u", round);
    if (writefile(AT_FDCWD, "/tmp/note", note, strlen(note), 0) >= 0) {
        if (readfile(AT_FDCWD, "/tmp/note", buf, sizeof(buf) - 1, 0) <= 0) return 53;
    }

    // Also churn an ext2 temp file under /ext2/tmp if mounted and writable.
    char path[48]{};
    snprintf(path, sizeof(path), "/ext2/tmp/s_%u_%d", round, static_cast<int>(getpid()));
    if (writefile(AT_FDCWD, path, note, strlen(note), 0) >= 0) {
        memset(buf, 0, sizeof(buf));
        const ssize_t rn = readfile(AT_FDCWD, path, buf, sizeof(buf) - 1, 0);
        unlink(path);
        if (rn < static_cast<ssize_t>(strlen(note)) || strncmp(buf, note, strlen(note)) != 0) {
            return 54;
        }
    }
    return 0;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    uint32_t rounds = 4;
    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--rounds") == 0 && i + 1 < argc) {
            const int v = atoi(argv[++i]);
            if (v >= 1 && v <= 1000) rounds = static_cast<uint32_t>(v);
        } else if (argv[i][0] >= '0' && argv[i][0] <= '9') {
            const int v = atoi(argv[i]);
            if (v >= 1 && v <= 1000) rounds = static_cast<uint32_t>(v);
        }
    }

    printf("[bench_stress] start cpus=%u rounds=%u\n", bench::cpu_count(), rounds);

    bench::PerfSnap p0, p1;
    bench::MemSnap m0, m1;
    bench::read_perf(p0);
    bench::read_meminfo(m0);
    const uint64_t t0 = bench::now_us();

    bool all_ok = true;
    for (uint32_t r = 0; r < rounds; ++r) {
        constexpr uint32_t kWorkers = 5;
        pid_t pids[kWorkers]{};
        for (uint32_t w = 0; w < kWorkers; ++w) {
            const pid_t pid = fork();
            if (pid < 0) {
                printf("[bench_stress] round %u fork failed at worker %u\n", r, w);
                all_ok = false;
                for (uint32_t j = 0; j < w; ++j) {
                    int st = 0;
                    waitpid(pids[j], &st, 0);
                }
                break;
            }
            if (pid == 0) {
                int rc = 0;
                if (w == 0) rc = worker_fork_storm(r);
                else if (w == 1) rc = worker_pipe_flood(r);
                else if (w == 2) rc = worker_vm_cow(r);
                else if (w == 3) rc = worker_timer_sleep(r);
                else rc = worker_vfs_churn(r);
                _exit(rc);
            }
            pids[w] = pid;
        }
        if (!all_ok) break;

        uint32_t ok_cnt = 0;
        for (uint32_t w = 0; w < kWorkers; ++w) {
            int st = -1;
            const pid_t wp = waitpid(pids[w], &st, 0);
            if (wp == pids[w] && st == 0) {
                ++ok_cnt;
            } else {
                printf("[bench_stress] round %u worker %u failed (st=%d)\n", r, w, st);
                all_ok = false;
            }
        }
        printf("[bench_stress] round %u/%u: workers_ok=%u/%u\n", r + 1, rounds, ok_cnt, kWorkers);
    }

    const uint64_t dt_us = bench::now_us() - t0;
    bench::read_perf(p1);
    bench::read_meminfo(m1);
    const bench::PerfSnap pd = bench::diff_perf(p0, p1);
    const int64_t free_delta = static_cast<int64_t>(m1.free_pages) - static_cast<int64_t>(m0.free_pages);

    printf("[bench_stress] summary: ms=%llu sys=%llu sw=%llu ipc=%llu cow=%llu dem=%llu lspin=%llu free_delta=%lld\n",
           static_cast<unsigned long long>(dt_us / 1000ULL),
           static_cast<unsigned long long>(pd.sys),
           static_cast<unsigned long long>(pd.sw),
           static_cast<unsigned long long>(pd.ipc),
           static_cast<unsigned long long>(pd.cow),
           static_cast<unsigned long long>(pd.dem),
           static_cast<unsigned long long>(pd.lspin),
           static_cast<long long>(free_delta));
    printf("[bench_stress] %s\n", all_ok ? "PASS" : "FAIL");
    return all_ok ? 0 : 1;
}
