// Shared timing, /proc snapshot, and formatting helpers for uKrnl benchmarks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/ring.h"
#include "abi/syscall.h"
#include "common/ring_client.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace bench {

struct PerfSnap {
    uint64_t ticks = 0;
    uint64_t sw = 0;
    uint64_t sys = 0;
    uint64_t ipc = 0;
    uint64_t zc = 0;
    uint64_t lspin = 0;
    uint64_t cow = 0;
    uint64_t dem = 0;
};

struct MemSnap {
    uint64_t free_pages = 0;
    uint64_t total_pages = 0;
};

inline uint64_t rate_per_sec(uint64_t ops, uint64_t elapsed_us) {
    if (elapsed_us == 0 || ops == 0) return 0;
    // Avoid uint64_t overflow when ops * 1,000,000 would exceed UINT64_MAX.
    if (ops <= 18000000000000ULL) {
        return (ops * 1000000ULL) / elapsed_us;
    }
    return ops / ((elapsed_us / 1000000ULL) + 1ULL);
}

inline uint64_t ns_per_op(uint64_t elapsed_us, uint64_t ops) {
    if (ops == 0) return 0;
    return (elapsed_us * 1000ULL) / ops;
}

inline bool parse_kv_u64(const char* buf, const char* key, uint64_t& out) {
    const size_t klen = strlen(key);
    const char* p = buf;
    while (*p != '\0') {
        if ((p == buf || p[-1] == ' ' || p[-1] == '\n' || p[-1] == '\t') &&
            strncmp(p, key, klen) == 0 && p[klen] == '=') {
            p += klen + 1;
            if (*p < '0' || *p > '9') return false;
            uint64_t v = 0;
            while (*p >= '0' && *p <= '9') {
                v = v * 10ULL + static_cast<uint64_t>(*p - '0');
                ++p;
            }
            out = v;
            return true;
        }
        ++p;
    }
    return false;
}

inline uint64_t now_us() {
    char buf[128]{};
    const ssize_t n = readfile(AT_FDCWD, "/dev/time", buf, sizeof(buf) - 1, 0);
    if (n <= 0) return 0;
    buf[n] = '\0';
    uint64_t us = 0;
    if (parse_kv_u64(buf, "us", us)) return us;
    uint64_t ms = 0;
    if (parse_kv_u64(buf, "uptime_ms", ms)) return ms * 1000ULL;
    return 0;
}

inline bool read_perf(PerfSnap& out) {
    out = PerfSnap{};
    char buf[512]{};
    const ssize_t n = readfile(AT_FDCWD, "/proc/perf", buf, sizeof(buf) - 1, 0);
    if (n <= 0) return false;
    buf[n] = '\0';
    // Only parse the first summary line to avoid matching per-CPU/per-task keys.
    char* nl = strchr(buf, '\n');
    if (nl) *nl = '\0';
    (void)parse_kv_u64(buf, "ticks", out.ticks);
    (void)parse_kv_u64(buf, "sw", out.sw);
    (void)parse_kv_u64(buf, "sys", out.sys);
    (void)parse_kv_u64(buf, "ipc", out.ipc);
    (void)parse_kv_u64(buf, "zc", out.zc);
    (void)parse_kv_u64(buf, "lspin", out.lspin);
    (void)parse_kv_u64(buf, "cow", out.cow);
    (void)parse_kv_u64(buf, "dem", out.dem);
    return true;
}

inline PerfSnap diff_perf(const PerfSnap& a, const PerfSnap& b) {
    PerfSnap d{};
    d.ticks = (b.ticks >= a.ticks) ? (b.ticks - a.ticks) : 0;
    d.sw    = (b.sw    >= a.sw)    ? (b.sw    - a.sw)    : 0;
    d.sys   = (b.sys   >= a.sys)   ? (b.sys   - a.sys)   : 0;
    d.ipc   = (b.ipc   >= a.ipc)   ? (b.ipc   - a.ipc)   : 0;
    d.zc    = (b.zc    >= a.zc)    ? (b.zc    - a.zc)    : 0;
    d.lspin = (b.lspin >= a.lspin) ? (b.lspin - a.lspin) : 0;
    d.cow   = (b.cow   >= a.cow)   ? (b.cow   - a.cow)   : 0;
    d.dem   = (b.dem   >= a.dem)   ? (b.dem   - a.dem)   : 0;
    return d;
}

inline bool read_meminfo(MemSnap& out) {
    out = MemSnap{};
    char buf[256]{};
    const ssize_t n = readfile(AT_FDCWD, "/proc/meminfo", buf, sizeof(buf) - 1, 0);
    if (n <= 0) return false;
    buf[n] = '\0';
    const bool ok_free = parse_kv_u64(buf, "free_pages", out.free_pages);
    (void)parse_kv_u64(buf, "total_pages", out.total_pages);
    return ok_free;
}

inline uint32_t cpu_count() {
    char buf[256]{};
    const ssize_t n = readfile(AT_FDCWD, "/proc/cpuinfo", buf, sizeof(buf) - 1, 0);
    if (n <= 0) return 1;
    buf[n] = '\0';
    uint64_t cpus = 0;
    if (parse_kv_u64(buf, "online", cpus) && cpus >= 1 && cpus <= 64) {
        return static_cast<uint32_t>(cpus);
    }
    if (parse_kv_u64(buf, "cpus", cpus) && cpus >= 1 && cpus <= 64) {
        return static_cast<uint32_t>(cpus);
    }
    return 1;
}

inline void sleep_ms(uint32_t ms) {
    if (ms == 0) {
        usleep(0);
        return;
    }
    usleep(ms * 1000u);
}

inline void yield_cpu() {
    usleep(0);
}

inline bool write_all(int fd, const void* buf, size_t len) {
    const uint8_t* p = static_cast<const uint8_t*>(buf);
    size_t off = 0;
    while (off < len) {
        errno = 0;
        const ssize_t n = write(fd, p + off, len - off);
        if (n < 0 && errno == EAGAIN) {
            yield_cpu();
            continue;
        }
        if (n <= 0) return false;
        off += static_cast<size_t>(n);
    }
    return true;
}

// Pipe writes bypass libc's SHM pwrite() path (>100 B) since kernel kPipeWrite
// copies directly from sqe.addr rather than kSqeFlagShm.
inline bool pipe_write_all(int fd, const void* buf, size_t len) {
    const uint8_t* p = static_cast<const uint8_t*>(buf);
    size_t off = 0;
    while (off < len) {
        const size_t chunk = (len - off > 96u) ? 96u : (len - off);
        errno = 0;
        const ssize_t n = write(fd, p + off, chunk);
        if (n < 0 && errno == EAGAIN) {
            yield_cpu();
            continue;
        }
        if (n <= 0) return false;
        off += static_cast<size_t>(n);
    }
    return true;
}

inline bool read_all(int fd, void* buf, size_t len) {
    uint8_t* p = static_cast<uint8_t*>(buf);
    size_t off = 0;
    while (off < len) {
        errno = 0;
        const ssize_t n = read(fd, p + off, len - off);
        if (n < 0 && errno == EAGAIN) {
            yield_cpu();
            continue;
        }
        if (n <= 0) return false;
        off += static_cast<size_t>(n);
    }
    return true;
}

inline void* kmap_anon(abi::IoRing& ring, size_t bytes, uint32_t flags) {
    uint64_t va = 0;
    abi::Sqe sqe = usr::make_sqe(abi::OpCode::kMap, 0, 0, static_cast<uint32_t>(bytes), flags, 300);
    sqe.aux[0] = reinterpret_cast<uintptr_t>(&va);
    if (usr::ring_call(ring, sqe) != 0 || va == 0) return nullptr;
    return reinterpret_cast<void*>(static_cast<uintptr_t>(va));
}

inline bool kunmap_anon(abi::IoRing& ring, void* addr, size_t bytes) {
    if (!addr || bytes == 0) return false;
    abi::Sqe sqe = usr::make_sqe(abi::OpCode::kUnmap, 0, reinterpret_cast<uintptr_t>(addr),
                                 static_cast<uint32_t>(bytes), 0, 301);
    return usr::ring_call(ring, sqe) == 0;
}

} // namespace bench
