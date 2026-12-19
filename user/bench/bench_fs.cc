// Filesystem sequential I/O, cache, metadata churn, and concurrent stress benchmark
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bench/bench_util.h"
#include "libc/dirent.h"
#include "libc/stdlib.h"
#include "libc/sys/stat.h"
#include "libc/sys/wait.h"

namespace {

bool probe_writable_dir(const char* dir) {
    char path[96]{};
    snprintf(path, sizeof(path), "%s/.bf_probe", dir);
    const int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC);
    if (fd < 0) return false;
    const ssize_t wn = write(fd, "ok", 2);
    close(fd);
    unlink(path);
    return wn == 2;
}

const char* pick_target_dir(int argc, char** argv) {
    if (argc >= 2 && argv[1][0] == '/') return argv[1];
    static constexpr const char* kCandidates[] = {"/ext2/tmp", "/ext2", "/tmp"};
    for (size_t i = 0; i < sizeof(kCandidates) / sizeof(kCandidates[0]); ++i) {
        if (probe_writable_dir(kCandidates[i])) return kCandidates[i];
    }
    return "/ext2/tmp";
}

void format_mibs(uint64_t bytes, uint64_t dt_us, uint64_t& mib_int, uint32_t& mib_dec) {
    if (dt_us == 0 || bytes == 0) {
        mib_int = 0;
        mib_dec = 0;
        return;
    }
    // (bytes / 1024) * 10000000 / (1024 * dt_us) = (kib * 9765) / dt_us (tenths of MiB/s).
    const uint64_t kib = bytes >> 10;
    const uint64_t x10 = (kib * 9766ULL) / dt_us;
    mib_int = x10 / 10ULL;
    mib_dec = static_cast<uint32_t>(x10 % 10ULL);
}

bool bench_seq_io(const char* dir) {
    char path[96]{};
    snprintf(path, sizeof(path), "%s/bf_seq.bin", dir);

    constexpr size_t kChunk = 4096;
    constexpr uint32_t kChunks = 128; // 512 KiB
    constexpr uint64_t kTotal = static_cast<uint64_t>(kChunk) * kChunks;

    uint8_t* buf = static_cast<uint8_t*>(malloc(kChunk));
    if (!buf) return false;

    // Sequential write.
    const int wfd = open(path, O_WRONLY | O_CREAT | O_TRUNC);
    if (wfd < 0) {
        free(buf);
        printf("[bench_fs] seq open write failed: %s\n", path);
        return false;
    }
    const uint64_t wt0 = bench::now_us();
    bool wok = true;
    for (uint32_t c = 0; c < kChunks; ++c) {
        for (size_t i = 0; i < kChunk; ++i) {
            buf[i] = static_cast<uint8_t>((c * 29u + i * 7u + 0x5Au) & 0xFFu);
        }
        if (!bench::write_all(wfd, buf, kChunk)) {
            wok = false;
            break;
        }
    }
    close(wfd);
    const uint64_t w_us = bench::now_us() - wt0;
    if (!wok) {
        free(buf);
        unlink(path);
        printf("[bench_fs] seq write failed\n");
        return false;
    }

    // Sequential read + integrity check.
    const int rfd = open(path, O_RDONLY);
    if (rfd < 0) {
        free(buf);
        unlink(path);
        printf("[bench_fs] seq open read failed\n");
        return false;
    }
    const uint64_t rt0 = bench::now_us();
    bool rok = true;
    for (uint32_t c = 0; c < kChunks; ++c) {
        if (!bench::read_all(rfd, buf, kChunk)) {
            rok = false;
            break;
        }
        for (size_t i = 0; i < kChunk; ++i) {
            const uint8_t exp = static_cast<uint8_t>((c * 29u + i * 7u + 0x5Au) & 0xFFu);
            if (buf[i] != exp) {
                rok = false;
                break;
            }
        }
        if (!rok) break;
    }
    close(rfd);
    const uint64_t r_us = bench::now_us() - rt0;
    free(buf);
    unlink(path);

    uint64_t wm_i = 0, rm_i = 0;
    uint32_t wm_d = 0, rm_d = 0;
    format_mibs(kTotal, w_us, wm_i, wm_d);
    format_mibs(kTotal, r_us, rm_i, rm_d);
    printf("[bench_fs] seq_512k: write_ms=%llu (%llu.%u MiB/s) read_ms=%llu (%llu.%u MiB/s) ok=%d\n",
           static_cast<unsigned long long>(w_us / 1000ULL),
           static_cast<unsigned long long>(wm_i), wm_d,
           static_cast<unsigned long long>(r_us / 1000ULL),
           static_cast<unsigned long long>(rm_i), rm_d,
           rok ? 1 : 0);
    return rok;
}

bool bench_hot_cache(const char* dir) {
    char path[96]{};
    snprintf(path, sizeof(path), "%s/bf_hot.bin", dir);

    constexpr size_t kChunk = 4096;
    constexpr uint32_t kChunks = 16;  // 64 KiB file
    constexpr uint32_t kRepeats = 16; // 1 MiB total re-reads
    constexpr uint64_t kTotal = static_cast<uint64_t>(kChunk) * kChunks * kRepeats;

    uint8_t* buf = static_cast<uint8_t*>(malloc(kChunk));
    if (!buf) return false;

    const int wfd = open(path, O_WRONLY | O_CREAT | O_TRUNC);
    if (wfd < 0) {
        free(buf);
        return false;
    }
    for (uint32_t c = 0; c < kChunks; ++c) {
        memset(buf, static_cast<int>(0x30u + c), kChunk);
        if (!bench::write_all(wfd, buf, kChunk)) {
            close(wfd);
            free(buf);
            unlink(path);
            return false;
        }
    }
    close(wfd);

    const uint64_t t0 = bench::now_us();
    bool ok = true;
    for (uint32_t r = 0; r < kRepeats && ok; ++r) {
        const int rfd = open(path, O_RDONLY);
        if (rfd < 0) {
            ok = false;
            break;
        }
        for (uint32_t c = 0; c < kChunks; ++c) {
            if (!bench::read_all(rfd, buf, kChunk) ||
                buf[0] != static_cast<uint8_t>(0x30u + c) ||
                buf[kChunk - 1] != static_cast<uint8_t>(0x30u + c)) {
                ok = false;
                break;
            }
        }
        close(rfd);
    }
    const uint64_t dt_us = bench::now_us() - t0;
    free(buf);
    unlink(path);

    uint64_t m_i = 0;
    uint32_t m_d = 0;
    format_mibs(kTotal, dt_us, m_i, m_d);
    const uint64_t total_reads = static_cast<uint64_t>(kRepeats) * kChunks;
    printf("[bench_fs] hot_cache: reads=%llu us=%llu (%llu.%u MiB/s) ops/s=%llu ok=%d\n",
           static_cast<unsigned long long>(total_reads),
           static_cast<unsigned long long>(dt_us),
           static_cast<unsigned long long>(m_i), m_d,
           static_cast<unsigned long long>(bench::rate_per_sec(total_reads, dt_us)),
           ok ? 1 : 0);
    return ok;
}

bool bench_metadata_churn(const char* dir) {
    char subdir[96]{};
    snprintf(subdir, sizeof(subdir), "%s/bf_meta", dir);
    (void)mkdir(subdir, 0755);

    constexpr uint32_t kFiles = 64;
    char path[128]{};
    char payload[32]{};
    char rbuf[32]{};

    const uint64_t t0 = bench::now_us();
    bool ok = true;

    // Create + write + stat + read all 64 small files.
    for (uint32_t i = 0; i < kFiles && ok; ++i) {
        snprintf(path, sizeof(path), "%s/f%u", subdir, i);
        const int plen = snprintf(payload, sizeof(payload), "meta-%u-ok", i);
        if (writefile(AT_FDCWD, path, payload, static_cast<size_t>(plen), 0) != plen) {
            ok = false;
            break;
        }
        struct stat st{};
        if (stat(path, &st) != 0 || !S_ISREG(st.st_mode) || st.st_size != static_cast<uint32_t>(plen)) {
            ok = false;
            break;
        }
        memset(rbuf, 0, sizeof(rbuf));
        const ssize_t rn = readfile(AT_FDCWD, path, rbuf, sizeof(rbuf) - 1, 0);
        if (rn != plen || strcmp(rbuf, payload) != 0) {
            ok = false;
            break;
        }
    }

    // Verify directory listing contains the created entries.
    uint32_t seen = 0;
    if (ok) {
        DIR* d = opendir(subdir);
        if (d) {
            struct dirent* ent;
            while ((ent = readdir(d)) != nullptr) {
                if (ent->d_name[0] == 'f') ++seen;
            }
            closedir(d);
        }
        if (seen < kFiles) ok = false;
    }

    // Unlink all 64 files.
    for (uint32_t i = 0; i < kFiles; ++i) {
        snprintf(path, sizeof(path), "%s/f%u", subdir, i);
        if (unlink(path) != 0) ok = false;
    }
    const uint64_t dt_us = bench::now_us() - t0;
    (void)rmdir(subdir);

    printf("[bench_fs] meta_churn: files=%u seen=%u ms=%llu files/s=%llu ok=%d\n",
           kFiles, seen,
           static_cast<unsigned long long>(dt_us / 1000ULL),
           static_cast<unsigned long long>(bench::rate_per_sec(kFiles, dt_us)),
           ok ? 1 : 0);
    return ok;
}

bool bench_concurrent_fs(const char* dir) {
    uint32_t workers = bench::cpu_count();
    if (workers < 2) workers = 2;
    if (workers > 4) workers = 4;

    constexpr size_t kChunk = 4096;
    constexpr uint32_t kChunks = 16; // 64 KiB per worker
    pid_t pids[4]{};

    bench::PerfSnap p0, p1;
    bench::read_perf(p0);
    const uint64_t t0 = bench::now_us();

    for (uint32_t w = 0; w < workers; ++w) {
        const pid_t pid = fork();
        if (pid < 0) {
            for (uint32_t j = 0; j < w; ++j) {
                int st = 0;
                waitpid(pids[j], &st, 0);
            }
            return false;
        }
        if (pid == 0) {
            char path[96]{};
            snprintf(path, sizeof(path), "%s/bf_w%u.bin", dir, w);
            uint8_t* buf = static_cast<uint8_t*>(malloc(kChunk));
            if (!buf) _exit(1);

            const int wfd = open(path, O_WRONLY | O_CREAT | O_TRUNC);
            if (wfd < 0) _exit(2);
            for (uint32_t c = 0; c < kChunks; ++c) {
                const uint8_t pat = static_cast<uint8_t>((w * 37u + c * 11u + 0x11u) & 0xFFu);
                memset(buf, pat, kChunk);
                if (!bench::write_all(wfd, buf, kChunk)) {
                    close(wfd);
                    unlink(path);
                    _exit(3);
                }
            }
            close(wfd);

            const int rfd = open(path, O_RDONLY);
            if (rfd < 0) {
                unlink(path);
                _exit(4);
            }
            for (uint32_t c = 0; c < kChunks; ++c) {
                const uint8_t pat = static_cast<uint8_t>((w * 37u + c * 11u + 0x11u) & 0xFFu);
                if (!bench::read_all(rfd, buf, kChunk) ||
                    buf[0] != pat || buf[kChunk - 1] != pat) {
                    close(rfd);
                    unlink(path);
                    _exit(5);
                }
            }
            close(rfd);
            free(buf);
            if (unlink(path) != 0) _exit(6);
            _exit(0);
        }
        pids[w] = pid;
    }

    uint32_t ok_cnt = 0;
    for (uint32_t w = 0; w < workers; ++w) {
        int st = -1;
        if (waitpid(pids[w], &st, 0) == pids[w] && st == 0) ++ok_cnt;
    }
    const uint64_t dt_us = bench::now_us() - t0;
    bench::read_perf(p1);
    const bench::PerfSnap pd = bench::diff_perf(p0, p1);

    // Total I/O = write + read = 2 * workers * 64 KiB.
    const uint64_t total_bytes = static_cast<uint64_t>(workers) * kChunk * kChunks * 2ULL;
    uint64_t m_i = 0;
    uint32_t m_d = 0;
    format_mibs(total_bytes, dt_us, m_i, m_d);
    printf("[bench_fs] concurrent: workers=%u ok=%u/%u ms=%llu (%llu.%u MiB/s) ipc=%llu lspin=%llu\n",
           workers, ok_cnt, workers,
           static_cast<unsigned long long>(dt_us / 1000ULL),
           static_cast<unsigned long long>(m_i), m_d,
           static_cast<unsigned long long>(pd.ipc),
           static_cast<unsigned long long>(pd.lspin));
    return ok_cnt == workers;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    const char* dir = pick_target_dir(argc, argv);
    printf("[bench_fs] start dir=%s cpus=%u\n", dir, bench::cpu_count());
    const bool ok1 = bench_seq_io(dir);
    const bool ok2 = bench_hot_cache(dir);
    const bool ok3 = bench_metadata_churn(dir);
    const bool ok4 = bench_concurrent_fs(dir);
    const bool pass = ok1 && ok2 && ok3 && ok4;
    printf("[bench_fs] %s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}
