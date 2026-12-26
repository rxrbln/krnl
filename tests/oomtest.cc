// Memory on demand: a heap larger than the memory, and the end of the process that uses all of it. Modes for
// test-swap: many (small processes beyond memory), keep (a pattern that has to come back from swap)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/proc_value.h"
#include "libc/fcntl.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/wait.h"
#include "libc/unistd.h"

namespace {

constexpr size_t kChunk = 16u << 20;
size_t g_page, g_chunks; // so many chunks are twice the free memory
int g_failed = 0;

void check(bool ok, const char* what) {
    printf("oomtest: %s %s\n", ok ? "PASS" : "FAIL", what);
    g_failed += !ok;
}

uint64_t free_pages() {
    char text[512]{};
    uint64_t n = 0;
    if (readfile(AT_FDCWD, "/proc/meminfo", text, sizeof(text) - 1u, 0) > 0) (void)usr::proc_value(text, "free_pages", n);
    return n;
}

// Runs f(chunk) for memory after memory in a process of its own; returns whether that was killed.
template <class F> bool ends(F&& f) {
    fflush(stdout);
    const pid_t child = fork();
    if (child == 0) {
        for (size_t i = 0; i < g_chunks; ++i)
            if (auto* p = static_cast<uint8_t*>(malloc(kChunk)); !p || !f(p)) _exit(1);
        _exit(0);
    }
    int status = 0;
    if (child < 0 || waitpid(child, &status, 0) != child) return false;
    if (!WIFSIGNALED(status)) printf("oomtest: status 0x%x\n", static_cast<unsigned>(status));
    return WIFSIGNALED(status) && WTERMSIG(status) == SIGKILL;
}

// Many small processes touch more memory than there is and hold it for `hold` seconds
int many(int count, unsigned hold) {
    constexpr size_t kEach = 960u << 10; // small: may touch below the margin
    auto* const kids = static_cast<pid_t*>(calloc(static_cast<size_t>(count), sizeof(pid_t)));
    if (!kids) return 1;
    uint64_t least = free_pages();
    fflush(stdout);
    int started = 0;
    for (; started < count; ++started) {
        const pid_t child = fork();
        if (child < 0) break;
        if (child == 0) {
            auto* const p = static_cast<volatile uint8_t*>(malloc(kEach));
            for (size_t i = 0; p && i < kEach; i += g_page) p[i] = 1;
            sleep(hold);
            _exit(p ? 0 : 1);
        }
        kids[started] = child;
    }
    for (unsigned ms = 0; ms < hold * 1000u; ms += 20u) {
        const uint64_t now = free_pages();
        least = now < least ? now : least;
        usleep(20000);
    }
    int killed = 0, ended = 0;
    for (int i = 0; i < started; ++i) {
        int status = 0;
        if (waitpid(kids[i], &status, 0) != kids[i]) continue;
        killed += WIFSIGNALED(status) && WTERMSIG(status) == SIGKILL;
        ended += WIFEXITED(status) && WEXITSTATUS(status) == 0;
    }
    free(kids);
    printf("oomtest: many: %d of %d started, %d killed, %d ended, least free %llu pages\n", started, count, killed, ended,
           static_cast<unsigned long long>(least));
    return 0;
}

uint64_t own_swapped() {
    char path[40], text[512]{};
    snprintf(path, sizeof(path), "/proc/%d/status", static_cast<int>(getpid()));
    uint64_t n = 0;
    if (readfile(AT_FDCWD, path, text, sizeof(text) - 1u, 0) > 0) (void)usr::proc_value(text, "swapped", n);
    return n;
}

// Fills kib of memory with a pattern of each page and reads it back every 500 ms for secs seconds, while the pages go
// out and come in again
int keep(size_t kib, unsigned secs) {
    const size_t words = kib * 1024u / sizeof(uint64_t), per_page = g_page / sizeof(uint64_t);
    auto* const p = static_cast<volatile uint64_t*>(malloc(words * sizeof(uint64_t)));
    if (!p) return 1;
    const auto pattern = [](size_t i) { return (uint64_t{i} * 0x9E3779B97F4A7C15ull) ^ 0x6B65657020706167ull; };
    for (size_t i = 0; i < words; ++i) p[i] = pattern(i);
    uint64_t most = 0;
    size_t bad = 0, rounds = 0;
    for (unsigned ms = 0; ms < secs * 1000u; ++rounds) {
        for (unsigned idle = 0; idle < 500u; idle += 100u, ms += 100u) {
            usleep(100000);
            const uint64_t out = own_swapped();
            most = out > most ? out : most;
        }
        for (size_t i = 0; i < words; i += per_page / 4u) bad += p[i] != pattern(i);
    }
    for (size_t i = 0; i < words; ++i) bad += p[i] != pattern(i);
    printf("oomtest: keep: %s %zu KiB in %zu rounds, %zu words differ, swapped up to %llu pages\n", bad ? "FAIL" : "PASS",
           kib, rounds, bad, static_cast<unsigned long long>(most));
    return bad != 0;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    g_page = static_cast<size_t>(sysconf(_SC_PAGESIZE));
    if (argc >= 2 && !strcmp(argv[1], "many"))
        return many(argc > 2 ? atoi(argv[2]) : 64, argc > 3 ? static_cast<unsigned>(atoi(argv[3])) : 8u);
    if (argc >= 2 && !strcmp(argv[1], "keep"))
        return keep(argc > 2 ? static_cast<size_t>(atoi(argv[2])) : 256u, argc > 3 ? static_cast<unsigned>(atoi(argv[3])) : 16u);
    const uint64_t before = free_pages();
    g_chunks = static_cast<size_t>(before * g_page / kChunk) * 2u + 2u;

    auto** const all = static_cast<uint8_t**>(calloc(g_chunks, sizeof(uint8_t*)));
    bool ok = before != 0 && all, zero = true;
    size_t count = 0;
    for (size_t i = 0; ok && i < g_chunks; ++i) {
        auto* p = static_cast<uint8_t*>(i & 1u ? calloc(1, kChunk) : malloc(kChunk));
        ok = p != nullptr;
        if (!ok) break;
        all[count++] = p;
        if (i & 1u) zero = zero && p[0] == 0 && p[kChunk / 2u] == 0 && p[kChunk - 1u] == 0;
        p[kChunk / 2u] = 1;
    }
    const uint64_t used = before - free_pages();
    printf("oomtest: %zu MiB of heap with %llu MiB free, %llu pages used\n", count * (kChunk >> 20),
           static_cast<unsigned long long>(before * g_page >> 20), static_cast<unsigned long long>(used));
    check(ok && used < before / 8u, "a heap larger than the memory");
    for (size_t i = 0; i < count; ++i) free(all[i]);
    free(all);

    constexpr size_t kDirty = 1u << 20;
    if (auto* p = static_cast<uint8_t*>(malloc(kDirty))) memset(p, 0xAA, kDirty), free(p);
    const auto* clean = static_cast<const uint8_t*>(calloc(1, kDirty));
    for (size_t i = 0; clean && i < kDirty; ++i) zero = zero && clean[i] == 0;
    check(clean && zero, "calloc gives zeroes");

    check(ends([](uint8_t* p) {
              for (size_t i = 0; i < kChunk; i += g_page) p[i] = 1;
              return true;
          }), "the process that uses all memory is killed");
    const int fd = open("/dev/zero", O_RDONLY);
    check(ends([fd](uint8_t* p) {
              for (size_t i = 0; i < kChunk; i += 65536u)
                  if (read(fd, p + i, 65536u) != 65536) return false;
              return true;
          }), "and the one that lets the kernel use it");
    close(fd);

    char text[64]{};
    const int file = open("/oomtest.tmp", O_RDWR | O_CREAT | O_TRUNC, 0600);
    check(file >= 0 && write(file, "alive", 5) == 5 && lseek(file, 0, SEEK_SET) == 0 && read(file, text, sizeof(text)) == 5 && !strcmp(text, "alive"), "the file system goes on");
    close(file), unlink("/oomtest.tmp");
    check(free_pages() + before / 8u > before, "its memory is free again");
    printf("oomtest: %s\n", g_failed ? "FAIL" : "PASS");
    return g_failed != 0;
}
