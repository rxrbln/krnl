// Syscall, IoRing batching, pipe, and VFS/IPC latency & throughput benchmark
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bench/bench_util.h"
#include "libc/stdlib.h"
#include "libc/sys/wait.h"

namespace {

bool bench_syscall_batching() {
    abi::IoRing ring;
    usr::ring_init(ring);

    // 1a. kYield single-call latency.
    constexpr uint32_t kYieldOps = 4000;
    const uint64_t yt0 = bench::now_us();
    for (uint32_t i = 0; i < kYieldOps; ++i) {
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kYield, 0, 0, 0, 0, i)) != 0) {
            printf("[bench_ipc] kYield failed at %u\n", i);
            return false;
        }
    }
    const uint64_t y_us = bench::now_us() - yt0;
    printf("[bench_ipc] yield_single: ops=%u us=%llu ns/op=%llu ops/s=%llu\n",
           kYieldOps,
           static_cast<unsigned long long>(y_us),
           static_cast<unsigned long long>(bench::ns_per_op(y_us, kYieldOps)),
           static_cast<unsigned long long>(bench::rate_per_sec(kYieldOps, y_us)));

    // 1b. read("/dev/null") single-call vs kRingEnter batch (kRingCapacity = 16 SQEs/trap).
    const int nfd = open("/dev/null", O_RDONLY);
    if (nfd < 0) {
        printf("[bench_ipc] open(/dev/null) failed\n");
        return false;
    }

    char scratch[16]{};
    constexpr uint32_t kSingleOps = 4000;
    const uint64_t st0 = bench::now_us();
    for (uint32_t i = 0; i < kSingleOps; ++i) {
        const int32_t r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kRead,
                                                             static_cast<uint32_t>(nfd),
                                                             reinterpret_cast<uintptr_t>(scratch),
                                                             sizeof(scratch), 0, i));
        if (r < 0) {
            close(nfd);
            return false;
        }
    }
    const uint64_t s_us = bench::now_us() - st0;
    printf("[bench_ipc] null_read_single: ops=%u us=%llu ns/op=%llu ops/s=%llu\n",
           kSingleOps,
           static_cast<unsigned long long>(s_us),
           static_cast<unsigned long long>(bench::ns_per_op(s_us, kSingleOps)),
           static_cast<unsigned long long>(bench::rate_per_sec(kSingleOps, s_us)));

    // Batch 64 ops per outer iteration using kRingCapacity (16) SQEs per sys_ring_enter.
    constexpr uint32_t kBatchSize = abi::kRingCapacity;
    constexpr uint32_t kBatchRounds = 1024; // 16384 total ops (256 x 64-op groups)
    constexpr uint32_t kBatchOps = kBatchRounds * kBatchSize;
    const uint64_t bt0 = bench::now_us();
    for (uint32_t r = 0; r < kBatchRounds; ++r) {
        for (uint32_t j = 0; j < kBatchSize; ++j) {
            usr::ring_push(ring, usr::make_sqe(abi::OpCode::kRead,
                                               static_cast<uint32_t>(nfd),
                                               reinterpret_cast<uintptr_t>(scratch),
                                               sizeof(scratch), 0, j));
        }
        abi::sys_ring_enter(&ring, 0);
        uint32_t got = 0;
        abi::Cqe cqe;
        while (usr::ring_pop_cqe(ring, cqe)) {
            if (cqe.result < 0) {
                close(nfd);
                return false;
            }
            ++got;
        }
        if (got != kBatchSize) {
            printf("[bench_ipc] batch CQE count mismatch: got=%u expected=%u\n", got, kBatchSize);
            close(nfd);
            return false;
        }
    }
    const uint64_t b_us = bench::now_us() - bt0;
    printf("[bench_ipc] null_read_batch%u: ops=%u us=%llu ns/op=%llu ops/s=%llu\n",
           kBatchSize, kBatchOps,
           static_cast<unsigned long long>(b_us),
           static_cast<unsigned long long>(bench::ns_per_op(b_us, kBatchOps)),
           static_cast<unsigned long long>(bench::rate_per_sec(kBatchOps, b_us)));

    close(nfd);
    return true;
}

bool bench_pipe_pingpong() {
    int p2c[2] = {-1, -1}, c2p[2] = {-1, -1};
    if (pipe(p2c) != 0 || pipe(c2p) != 0) {
        printf("[bench_ipc] pipe() failed\n");
        return false;
    }

    constexpr uint32_t kRounds = 2000;
    const pid_t pid = fork();
    if (pid < 0) {
        printf("[bench_ipc] fork() failed in pingpong\n");
        close(p2c[0]); close(p2c[1]);
        close(c2p[0]); close(c2p[1]);
        return false;
    }
    if (pid == 0) {
        close(p2c[1]);
        close(c2p[0]);
        uint8_t b = 0;
        for (uint32_t i = 0; i < kRounds; ++i) {
            if (read(p2c[0], &b, 1) != 1) _exit(1);
            if (write(c2p[1], &b, 1) != 1) _exit(2);
        }
        close(p2c[0]);
        close(c2p[1]);
        _exit(0);
    }

    close(p2c[0]);
    close(c2p[1]);
    bool ok = true;
    const uint64_t t0 = bench::now_us();
    for (uint32_t i = 0; i < kRounds; ++i) {
        const uint8_t tx = static_cast<uint8_t>(i & 0xFFu);
        uint8_t rx = 0;
        if (write(p2c[1], &tx, 1) != 1 || read(c2p[0], &rx, 1) != 1 || rx != tx) {
            ok = false;
            break;
        }
    }
    const uint64_t dt_us = bench::now_us() - t0;
    close(p2c[1]);
    close(c2p[0]);

    int st = -1;
    const pid_t w = waitpid(pid, &st, 0);
    if (w != pid || st != 0 || !ok) {
        printf("[bench_ipc] pipe_pingpong failed (ok=%d st=%d)\n", ok ? 1 : 0, st);
        return false;
    }
    const uint64_t us_per_rtt = dt_us / kRounds;
    const uint64_t ns_per_rtt = bench::ns_per_op(dt_us, kRounds);
    printf("[bench_ipc] pipe_pingpong: rtts=%u us=%llu us/rtt=%llu ns/rtt=%llu rtt/s=%llu\n",
           kRounds,
           static_cast<unsigned long long>(dt_us),
           static_cast<unsigned long long>(us_per_rtt),
           static_cast<unsigned long long>(ns_per_rtt),
           static_cast<unsigned long long>(bench::rate_per_sec(kRounds, dt_us)));
    return true;
}

bool bench_pipe_throughput() {
    int p[2] = {-1, -1};
    if (pipe(p) != 0) {
        printf("[bench_ipc] pipe() failed in throughput\n");
        return false;
    }

    constexpr size_t kChunk = 4096;
    constexpr uint32_t kChunks = 512; // 2 MiB
    constexpr uint64_t kTotalBytes = static_cast<uint64_t>(kChunk) * kChunks;

    const pid_t pid = fork();
    if (pid < 0) {
        close(p[0]); close(p[1]);
        return false;
    }
    if (pid == 0) {
        close(p[0]);
        uint8_t* buf = static_cast<uint8_t*>(malloc(kChunk));
        if (!buf) _exit(1);
        for (size_t i = 0; i < kChunk; ++i) buf[i] = static_cast<uint8_t>((i * 31u + 7u) & 0xFFu);
        for (uint32_t c = 0; c < kChunks; ++c) {
            buf[0] = static_cast<uint8_t>(c & 0xFFu);
            if (!bench::pipe_write_all(p[1], buf, kChunk)) {
                free(buf);
                _exit(2);
            }
        }
        free(buf);
        close(p[1]);
        _exit(0);
    }

    close(p[1]);
    uint8_t* buf = static_cast<uint8_t*>(malloc(kChunk));
    if (!buf) {
        close(p[0]);
        int st = 0;
        waitpid(pid, &st, 0);
        return false;
    }

    bool ok = true;
    const uint64_t t0 = bench::now_us();
    for (uint32_t c = 0; c < kChunks; ++c) {
        if (!bench::read_all(p[0], buf, kChunk) ||
            buf[0] != static_cast<uint8_t>(c & 0xFFu) ||
            buf[kChunk - 1] != static_cast<uint8_t>(((kChunk - 1) * 31u + 7u) & 0xFFu)) {
            ok = false;
            break;
        }
    }
    const uint64_t dt_us = bench::now_us() - t0;
    free(buf);
    close(p[0]);

    int st = -1;
    const pid_t w = waitpid(pid, &st, 0);
    if (w != pid || st != 0 || !ok) {
        printf("[bench_ipc] pipe_throughput failed (ok=%d st=%d)\n", ok ? 1 : 0, st);
        return false;
    }
    // MB/s (MiB/s): (kTotalBytes * 1000000 / 1048576) / dt_us = (2 * 1000000) / dt_us.
    const uint64_t mbs_x10 = (dt_us > 0) ? (20000000ULL / dt_us) : 0;
    const uint64_t mbs_int = mbs_x10 / 10ULL;
    const uint32_t mbs_dec = static_cast<uint32_t>(mbs_x10 % 10ULL);
    printf("[bench_ipc] pipe_throughput: bytes=%llu us=%llu MiB/s=%llu.%u\n",
           static_cast<unsigned long long>(kTotalBytes),
           static_cast<unsigned long long>(dt_us),
           static_cast<unsigned long long>(mbs_int), mbs_dec);
    return true;
}

bool bench_vfs_ipc() {
    constexpr uint32_t kOps = 2000;
    char buf[128]{};

    // 4a. /dev/zero open/read/close via readfile.
    bench::PerfSnap p0, p1;
    bench::read_perf(p0);
    const uint64_t zt0 = bench::now_us();
    for (uint32_t i = 0; i < kOps; ++i) {
        if (readfile(AT_FDCWD, "/dev/zero", buf, 64, 0) != 64) {
            printf("[bench_ipc] readfile(/dev/zero) failed\n");
            return false;
        }
    }
    const uint64_t z_us = bench::now_us() - zt0;
    bench::read_perf(p1);
    const bench::PerfSnap zd = bench::diff_perf(p0, p1);
    printf("[bench_ipc] vfs_dev_zero: ops=%u us=%llu ns/op=%llu ops/s=%llu ipc=%llu lspin=%llu\n",
           kOps,
           static_cast<unsigned long long>(z_us),
           static_cast<unsigned long long>(bench::ns_per_op(z_us, kOps)),
           static_cast<unsigned long long>(bench::rate_per_sec(kOps, z_us)),
           static_cast<unsigned long long>(zd.ipc),
           static_cast<unsigned long long>(zd.lspin));

    // 4b. /proc/uptime readfile round-trips.
    bench::read_perf(p0);
    const uint64_t ut0 = bench::now_us();
    for (uint32_t i = 0; i < kOps; ++i) {
        if (readfile(AT_FDCWD, "/proc/uptime", buf, sizeof(buf) - 1, 0) <= 0) {
            printf("[bench_ipc] readfile(/proc/uptime) failed\n");
            return false;
        }
    }
    const uint64_t u_us = bench::now_us() - ut0;
    bench::read_perf(p1);
    const bench::PerfSnap ud = bench::diff_perf(p0, p1);
    printf("[bench_ipc] vfs_proc_uptime: ops=%u us=%llu ns/op=%llu ops/s=%llu ipc=%llu lspin=%llu\n",
           kOps,
           static_cast<unsigned long long>(u_us),
           static_cast<unsigned long long>(bench::ns_per_op(u_us, kOps)),
           static_cast<unsigned long long>(bench::rate_per_sec(kOps, u_us)),
           static_cast<unsigned long long>(ud.ipc),
           static_cast<unsigned long long>(ud.lspin));

    // 4c. Real user-space IPC server round-trips via /tmp/note (tmpfs-srv).
    constexpr uint32_t kIpcOps = 500;
    const char* msg = "bench-ipc";
    if (writefile(AT_FDCWD, "/tmp/note", msg, 9, 0) >= 0) {
        bench::read_perf(p0);
        const uint64_t it0 = bench::now_us();
        for (uint32_t i = 0; i < kIpcOps; ++i) {
            if (readfile(AT_FDCWD, "/tmp/note", buf, sizeof(buf) - 1, 0) < 0) {
                printf("[bench_ipc] readfile(/tmp/note) failed at %u\n", i);
                return false;
            }
        }
        const uint64_t i_us = bench::now_us() - it0;
        bench::read_perf(p1);
        const bench::PerfSnap id = bench::diff_perf(p0, p1);
        printf("[bench_ipc] ipc_tmpfs_note: ops=%u us=%llu us/op=%llu ops/s=%llu ipc=%llu lspin=%llu\n",
               kIpcOps,
               static_cast<unsigned long long>(i_us),
               static_cast<unsigned long long>(i_us / kIpcOps),
               static_cast<unsigned long long>(bench::rate_per_sec(kIpcOps, i_us)),
               static_cast<unsigned long long>(id.ipc),
               static_cast<unsigned long long>(id.lspin));
    }

    return true;
}

} // namespace

extern "C" int main(void) {
    printf("[bench_ipc] start cpus=%u\n", bench::cpu_count());
    const bool ok1 = bench_syscall_batching();
    const bool ok2 = bench_pipe_pingpong();
    const bool ok3 = bench_pipe_throughput();
    const bool ok4 = bench_vfs_ipc();
    const bool pass = ok1 && ok2 && ok3 && ok4;
    printf("[bench_ipc] %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}
