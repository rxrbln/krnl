// End-to-end swap subsystem test: swapon, reclaim/swap-out, demand swap-in, fork, munmap, swapoff
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/ring.h"
#include "common/ring_client.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/poll.h"
#include <stdint.h>
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/mman.h"
#include "libc/sys/swap.h"
#include "libc/sys/wait.h"
#include "libc/time.h"
#include "libc/unistd.h"

namespace {

// Until EOF: under memory pressure a read may be short
bool read_proc(const char* path, char* buf, size_t cap) {
    const int fd = open(path, O_RDONLY);
    if (fd < 0) return false;
    size_t got = 0;
    ssize_t n = 0;
    while (got + 1u < cap && (n = read(fd, buf + got, cap - 1u - got)) > 0) got += static_cast<size_t>(n);
    close(fd);
    buf[got] = '\0';
    return n >= 0;
}

uint64_t parse_kv(const char* text, const char* key) {
    const char* p = strstr(text, key);
    if (!p) return 0;
    p += strlen(key);
    return static_cast<uint64_t>(strtoull(p, nullptr, 10));
}

bool create_swapfile(const char* path, size_t bytes) {
    const int fd = open(path, O_CREAT | O_TRUNC | O_RDWR, 0600);
    if (fd < 0) {
        fprintf(stderr, "swaptest: open %s failed (errno=%d)\n", path, errno);
        return false;
    }
    static uint8_t zero[4096];
    memset(zero, 0, sizeof(zero));
    size_t written = 0;
    while (written < bytes) {
        const size_t chunk = (bytes - written < sizeof(zero)) ? (bytes - written) : sizeof(zero);
        const ssize_t n = write(fd, zero, chunk);
        if (n <= 0) {
            fprintf(stderr, "swaptest: write %s failed at %zu (errno=%d)\n", path, written, errno);
            close(fd);
            return false;
        }
        written += static_cast<size_t>(n);
    }
    close(fd);
    return true;
}

uint64_t swapped_in() {
    char info[1024];
    return read_proc("/proc/meminfo", info, sizeof(info)) ? parse_kv(info, "swap_in=") : 0;
}

// The kernel copies from and to pages that may be on the disk: buffers, paths, structures and ranges of many pages.
bool kernel_copies(uint32_t* buf, size_t pages, const char* path) {
    int ends[2];
    if (pipe(ends) != 0) {
        fprintf(stderr, "swaptest: FAIL pipe (errno=%d)\n", errno);
        return false;
    }
    const auto refill = [&](size_t p) {
        uint32_t* const pg = buf + p * 1024u;
        memset(pg, 0, 4096);
        pg[0] = static_cast<uint32_t>(p ^ 0xA5A55A5Au);
        pg[511] = static_cast<uint32_t>((p * 2654435761u) ^ 0x13579BDFu);
        pg[1023] = static_cast<uint32_t>(~p);
    };
    static uint32_t page[1024];
    const auto write_page = [&](size_t p) {
        return write(ends[1], buf + p * 1024u, 4096) == 4096 && read(ends[0], page, 4096) == 4096 && page[0] == static_cast<uint32_t>(p ^ 0xA5A55A5Au);
    };
    const auto read_page = [&](size_t p) {
        for (uint32_t i = 0; i < 1024u; ++i) page[i] = static_cast<uint32_t>(p) + i;
        const bool ok = write(ends[1], page, 4096) == 4096 && read(ends[0], buf + p * 1024u, 4096) == 4096 && memcmp(buf + p * 1024u, page, 4096) == 0;
        refill(p);
        return ok;
    };
    const auto poll_page = [&](size_t p) {
        auto* const fds = reinterpret_cast<pollfd*>(buf + p * 1024u + 1020u);
        const uint32_t next = buf[(p + 1u) * 1024u];
        fds[0] = {ends[1], POLLOUT, 0};
        const int n = poll(fds, 1, 0);
        const bool ok = n == 1 && fds[0].revents == POLLOUT && buf[(p + 1u) * 1024u] == next;
        refill(p);
        return ok;
    };
    const auto zero_range = [&](size_t p) {
        constexpr size_t kPages = 40;
        if (p + kPages > pages) return true;
        const int fd = open("/dev/zero", O_RDONLY);
        const bool ok = fd >= 0 && read(fd, buf + p * 1024u, kPages * 4096u) == static_cast<ssize_t>(kPages * 4096u);
        close(fd);
        bool zero = true;
        for (size_t i = 0; i < kPages; ++i) {
            for (size_t w = 0; w < 1024u; ++w) zero = zero && buf[(p + i) * 1024u + w] == 0;
            refill(p + i);
        }
        return ok && zero;
    };
    const auto path_page = [&](size_t p) { // the names were written before the page went out
        const int fd = open(reinterpret_cast<const char*>(buf + p * 1024u + 600u), O_RDONLY);
        close(fd);
        return fd >= 0;
    };
    const auto run = [&](const char* what, size_t step, auto fn) {
        const uint64_t before = swapped_in();
        for (size_t p = 0; p + 1u < pages; p += step) {
            errno = 0;
            if (fn(p)) continue;
            fprintf(stderr, "swaptest: FAIL %s, page %zu (errno=%d)\n", what, p, errno);
            return false;
        }
        printf("swaptest: %s: %llu pages came in\n", what, static_cast<unsigned long long>(swapped_in() - before));
        return true;
    };
    for (size_t p = 0; p < pages; p += 7u) strncpy(reinterpret_cast<char*>(buf + p * 1024u + 600u), path, 1600);
    const bool ok = run("path", 7, path_page) && run("write()", 5, write_page) && run("read()", 5, [&](size_t p) { return p + 2u >= pages || read_page(p + 2u); }) && run("poll()", 11, poll_page) &&
                    run("read() of 40 pages", 97, zero_range);
    close(ends[0]), close(ends[1]);
    return ok;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    const char* path = (argc >= 2) ? argv[1] : "/swaptest.img"; // [on]: swap is on there already
    const bool is_blk = strncmp(path, "/dev/blk", 8) == 0;
    constexpr size_t kSwapBytes = 8u * 1024u * 1024u; // 8 MiB (fits on test-disk.img)

    // on: swapon has been done for path; lose: that too, and the area is overwritten while pages are out
    const bool lose = argc >= 3 && strcmp(argv[2], "lose") == 0;
    const unsigned hold = argc >= 4 && strcmp(argv[2], "hold") == 0 ? static_cast<unsigned>(atoi(argv[3])) : 0u; // s with pages out
    const bool on = lose || hold || (argc >= 3 && strcmp(argv[2], "on") == 0);
    if (!on && !is_blk) {
        printf("swaptest: creating %zu MiB swapfile %s\n", kSwapBytes >> 20, path);
        if (!create_swapfile(path, kSwapBytes)) return 1;
        if (swapon(path, 0) != 0) {
            fprintf(stderr, "swaptest: swapon(%s) failed (errno=%d)\n", path, errno);
            unlink(path);
            return 1;
        }
    } else if (!on) {
        const int fd = open(path, O_RDWR | O_EXCL);
        if (fd < 0) {
            fprintf(stderr, "swaptest: open(%s) failed (errno=%d)\n", path, errno);
            return 1;
        }
        abi::IoRing ring{};
        usr::ring_init(ring);
        abi::Sqe sq = usr::make_sqe(abi::OpCode::kSwap, static_cast<uint32_t>(fd),
                                    reinterpret_cast<uintptr_t>(path), static_cast<uint32_t>(strlen(path)),
                                    abi::kSwapOn, 1);
        sq.offset = 32u * 1024u * 1024u;
        const int32_t rc = usr::ring_call(ring, sq);
        close(fd);
        if (rc != 0) {
            fprintf(stderr, "swaptest: kSwapOn(%s) failed (err=%d)\n", path, static_cast<int>(rc));
            return 1;
        }
    }

    char info[1024];
    if (!read_proc("/proc/swaps", info, sizeof(info))) {
        fprintf(stderr, "swaptest: failed to read /proc/swaps\n");
        return 1;
    }
    printf("swaptest: /proc/swaps after swapon:\n%s", info);

    if (!read_proc("/proc/meminfo", info, sizeof(info))) {
        fprintf(stderr, "swaptest: failed to read /proc/meminfo\n");
        return 1;
    }
    const uint64_t free_pg = parse_kv(info, "free_pages=");
    const uint64_t sw_tot = parse_kv(info, "swap_total=");
    printf("swaptest: free_pages=%llu swap_total=%llu\n",
           static_cast<unsigned long long>(free_pg), static_cast<unsigned long long>(sw_tot));
    if (sw_tot == 0) {
        fprintf(stderr, "swaptest: swap_total is 0!\n");
        return 1;
    }

    // Allocate enough anonymous memory to push free_pages below the reclaim watermark and trigger swap-out.
    size_t target_pages = static_cast<size_t>(free_pg) + 256u;
    if (target_pages > 8192u) target_pages = 8192u; // cap at 32 MiB for quick test
    const size_t map_bytes = target_pages * 4096u;
    printf("swaptest: mapping %zu pages (%zu KiB) to exercise swap\n", target_pages, map_bytes >> 10);

    auto* buf = static_cast<uint32_t*>(mmap(nullptr, map_bytes, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0));
    if (buf == MAP_FAILED) {
        fprintf(stderr, "swaptest: mmap(%zu) failed (errno=%d)\n", map_bytes, errno);
        (void)swapoff(path);
        if (!is_blk) unlink(path);
        return 1;
    }

    const auto ms = [] {
        timespec ts{};
        clock_gettime(CLOCK_MONOTONIC, &ts);
        return static_cast<unsigned long long>(ts.tv_sec) * 1000u + static_cast<unsigned long long>(ts.tv_nsec) / 1000000u;
    };
    unsigned long long t0 = ms();
    // Touch every page with a unique deterministic pattern.
    for (size_t p = 0; p < target_pages; ++p) {
        uint32_t* pg = buf + p * 1024u;
        pg[0] = static_cast<uint32_t>(p ^ 0xA5A55A5Au);
        pg[511] = static_cast<uint32_t>((p * 2654435761u) ^ 0x13579BDFu);
        pg[1023] = static_cast<uint32_t>(~p);
    }

    if (read_proc("/proc/meminfo", info, sizeof(info))) {
        printf("swaptest: after write: free_pages=%llu swap_free=%llu swap_out=%llu swap_in=%llu ms=%llu\n",
               static_cast<unsigned long long>(parse_kv(info, "free_pages=")),
               static_cast<unsigned long long>(parse_kv(info, "swap_free=")),
               static_cast<unsigned long long>(parse_kv(info, "swap_out=")),
               static_cast<unsigned long long>(parse_kv(info, "swap_in=")), ms() - t0);
    }

    char own_path[40], own[512];
    snprintf(own_path, sizeof(own_path), "/proc/%d/status", static_cast<int>(getpid()));
    if (read_proc(own_path, own, sizeof(own))) printf("swaptest: own status: %s\n", own);

    if (hold) {
        printf("swaptest: holding for %u s\n", hold);
        fflush(stdout);
        sleep(hold);
    }

    if (lose) { // a writer beside the kernel: what comes in must not be loaded
        const int fd = open(path, O_RDWR);
        static uint8_t junk[65536];
        memset(junk, 0xEE, sizeof(junk));
        for (off_t at = 4096; fd >= 0 && at < (8 << 20); at += sizeof(junk)) (void)pwrite(fd, junk, sizeof(junk), at);
        if (fd >= 0) close(fd);
        printf("swaptest: overwrote 8 MiB of %s (fd=%d), verifying\n", path, fd);
        fflush(stdout);
    }

    t0 = ms();
    // Verify all pages (triggers demand swap-in for swapped-out pages).
    for (size_t p = 0; p < target_pages; ++p) {
        const uint32_t* pg = buf + p * 1024u;
        const uint32_t e0 = static_cast<uint32_t>(p ^ 0xA5A55A5Au);
        const uint32_t e1 = static_cast<uint32_t>((p * 2654435761u) ^ 0x13579BDFu);
        const uint32_t e2 = static_cast<uint32_t>(~p);
        if (pg[0] != e0 || pg[511] != e1 || pg[1023] != e2) {
            fprintf(stderr, "swaptest: DATA MISMATCH at page %zu: got (%x,%x,%x) expected (%x,%x,%x)\n",
                    p, pg[0], pg[511], pg[1023], e0, e1, e2);
            return 1;
        }
    }

    if (read_proc("/proc/meminfo", info, sizeof(info))) {
        printf("swaptest: after verify: free_pages=%llu swap_free=%llu swap_out=%llu swap_in=%llu ms=%llu\n",
               static_cast<unsigned long long>(parse_kv(info, "free_pages=")),
               static_cast<unsigned long long>(parse_kv(info, "swap_free=")),
               static_cast<unsigned long long>(parse_kv(info, "swap_out=")),
               static_cast<unsigned long long>(parse_kv(info, "swap_in=")), ms() - t0);
    }

    if (lose) {
        printf("swaptest: FAIL, no page was lost\n");
        return 1;
    }
    if (!kernel_copies(buf, target_pages, path)) return 1;

    // Fork test with potentially swapped pages. Pages shared after the fork cannot go out, and the child's first writes
    // need pages of their own: half of the buffer goes before.
    const size_t kept = target_pages / 2u;
    if (munmap(buf + kept * 1024u, map_bytes - kept * 4096u) != 0) {
        fprintf(stderr, "swaptest: munmap of half failed\n");
        return 1;
    }
    const pid_t pid = fork();
    if (pid < 0) {
        fprintf(stderr, "swaptest: fork failed (errno=%d)\n", errno);
        return 1;
    }
    if (pid == 0) {
        // Child verifies a stride of pages and exits.
        for (size_t p = 0; p < kept; p += 17u) {
            const uint32_t* pg = buf + p * 1024u;
            if (pg[0] != static_cast<uint32_t>(p ^ 0xA5A55A5Au)) _exit(2);
        }
        _exit(0);
    }
    int wstatus = 0;
    if (waitpid(pid, &wstatus, 0) < 0 || !WIFEXITED(wstatus) || WEXITSTATUS(wstatus) != 0) {
        fprintf(stderr, "swaptest: child failed (status=%d)\n", wstatus);
        return 1;
    }

    // Unmap the big buffer so swapoff has plenty of free RAM to pull any remaining pages back.
    if (munmap(buf, kept * 4096u) != 0) {
        fprintf(stderr, "swaptest: munmap failed\n");
        return 1;
    }

    if (swapoff(path) != 0) {
        fprintf(stderr, "swaptest: swapoff failed (errno=%d)\n", errno);
        if (!is_blk && !on) unlink(path);
        return 1;
    }

    if (!is_blk && !on) unlink(path);
    printf("swaptest: PASS!\n");
    return 0;
}
