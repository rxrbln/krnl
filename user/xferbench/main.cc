// Transfer benchmark: speed and CPU time of the ways between the memory of a program and the GPU, in OpenGL and Vulkan
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Every transfer is waited for, and what arrived is checked with a draw or a copy by the GPU, outside the measured time.

#include "xferbench.h"

#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/time.h"
#include "libc/unistd.h"

#include <stdarg.h>

namespace xfer {

Options g_opt;
uint8_t* g_pattern;
char g_why[96];

namespace {

uint32_t g_refused, g_wrong, g_lines;
int g_server = -1;        // task of gpu-srv
double g_tick_us = 10000; // period of the timer that samples which task runs

// Time the CPUs were busy (exact), and what the timer saw of this program and of gpu-srv (samples)
struct Load {
    uint64_t busy_us = 0, program = 0, server = 0;
};
uint64_t g_load_cost; // busy time of reading a Load

struct Text {
    char* p = nullptr;
    size_t cap = 0;
    // Whole contents of a file, "" if there is none
    const char* read(const char* path) {
        const int fd = open(path, O_RDONLY);
        size_t n = 0;
        while (fd >= 0) {
            if (cap - n < 4096) {
                char* q = static_cast<char*>(realloc(p, cap * 2 + 8192));
                if (!q) break;
                p = q, cap = cap * 2 + 8192;
            }
            const ssize_t r = ::read(fd, p + n, cap - n - 1);
            if (r <= 0) break;
            n += static_cast<size_t>(r);
        }
        if (fd >= 0) close(fd);
        if (!p) return "";
        p[n] = 0;
        return p;
    }
};
Text g_text;

uint64_t number(const char* s, const char* key) {
    const char* p = s ? strstr(s, key) : nullptr;
    return p ? strtoull(p + strlen(key), nullptr, 10) : 0;
}

uint64_t task_ticks(const char* s, int pid) {
    char name[16];
    snprintf(name, sizeof(name), "\n#%d ", pid);
    const char* p = strstr(s, name);
    return p ? number(p, " t=") : 0;
}

Load load() {
    Load l;
    for (const char* p = g_text.read("/proc/cpuidle"); (p = strstr(p, "busy_us=")); ++p) l.busy_us += number(p, "busy_us=");
    const char* t = g_text.read("/proc/perf");
    l.program = task_ticks(t, getpid());
    l.server = g_server >= 0 ? task_ticks(t, g_server) : 0;
    return l;
}

void load_init() {
    const char* t = g_text.read("/dev/fb0/ctl");
    if (strstr(t, " pid=")) g_server = static_cast<int>(number(t, " pid="));
    t = g_text.read("/dev/time");
    if (const uint64_t ticks = number(t, "ticks=")) g_tick_us = static_cast<double>(number(t, "uptime_ms=")) * 1000.0 / static_cast<double>(ticks);
    const uint64_t a = load().busy_us;
    for (int i = 0; i < 15; ++i) (void)load();
    g_load_cost = (load().busy_us - a) / 16;
}

int by_value(const void* a, const void* b) {
    const double x = *static_cast<const double*>(a), y = *static_cast<const double*>(b);
    return x < y ? -1 : x > y;
}

struct Samples {
    double* v = nullptr;
    size_t n = 0, cap = 0;
    ~Samples() { free(v); }
    bool push(double x) {
        if (n == cap) {
            double* w = static_cast<double*>(realloc(v, (cap * 2 + 64) * sizeof(double)));
            if (!w) return false;
            v = w, cap = cap * 2 + 64;
        }
        return v[n++] = x, true;
    }
    double at(uint32_t percent) const { return v[(n - 1) * percent / 100]; }
};

const char* size_name(uint64_t bytes, char (&s)[16]) {
    const bool m = bytes >= 1u << 20;
    if (!bytes) return "-";
    if (bytes < 1024) return snprintf(s, sizeof(s), "%u B", static_cast<uint32_t>(bytes)), s;
    return snprintf(s, sizeof(s), "%u %s", static_cast<uint32_t>(bytes >> (m ? 20 : 10)), m ? "MiB" : "KiB"), s;
}

// Three significant digits
const char* digits(double v, char (&s)[16]) {
    return snprintf(s, sizeof(s), v < 10 ? "%.2f" : v < 100 ? "%.1f" : "%.0f", v), s;
}

void line(const char* path, uint64_t size) {
    char s[16];
    ++g_lines;
    printf("%-30s %8s ", path, size_name(size, s));
}

} // namespace

bool why(const char* format, ...) {
    va_list a;
    va_start(a, format);
    vsnprintf(g_why, sizeof(g_why), format, a);
    va_end(a);
    return false;
}

double now_us() {
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return static_cast<double>(t.tv_sec) * 1e6 + static_cast<double>(t.tv_nsec) / 1e3;
}

void refused(const char* path, uint64_t size) {
    line(path, size), ++g_refused;
    printf(" refused: %s\n", g_why[0] ? g_why : "no reason given");
    g_why[0] = 0;
}

void measure(const char* path, uint64_t size, uint64_t bytes, Transfer& t) {
    Samples s;
    Load sum;
    double total = 0;
    g_why[0] = 0;
    const double start = now_us(), min = g_opt.min_ms * 1000.0;
    // The first round makes the objects and is not counted. Checks may take longer than transfers: an end for slow machines
    for (uint32_t k = 0; s.n < 3 || total < min; k += t.batch) {
        if (s.n && now_us() - start > (s.n < 3 ? 1e8 : 20 * min)) break;
        if (!t.prepare(k)) return refused(path, size);
        const Load a = load();
        for (uint32_t i = 0; i < t.batch; ++i) {
            const double t0 = now_us();
            if (!t.run(k + i)) return refused(path, size);
            const double d = now_us() - t0;
            if (!k) continue;
            if (!s.push(d)) return why("out of memory"), refused(path, size);
            total += d;
        }
        const Load b = load();
        if (!t.check(k)) {
            line(path, size), ++g_wrong;
            printf(" WRONG DATA: %s\n", g_why);
            return;
        }
        if (!k) continue;
        const uint64_t busy = b.busy_us - a.busy_us;
        sum.busy_us += busy > g_load_cost ? busy - g_load_cost : 0;
        sum.program += b.program - a.program, sum.server += b.server - a.server;
    }
    qsort(s.v, s.n, sizeof(double), by_value);
    const double n = static_cast<double>(s.n), mid = s.at(50);
    char c[7][16];
    line(path, size);
    printf("%8s %9s %9s %9s %9s %9s %9s %6u\n", digits(static_cast<double>(bytes) / mid, c[0]), digits(mid, c[1]), digits(s.at(10), c[2]),
           digits(s.at(90), c[3]), digits(static_cast<double>(sum.busy_us) / n, c[4]),
           digits(static_cast<double>(sum.program) * g_tick_us / n, c[5]),
           digits(static_cast<double>(sum.server) * g_tick_us / n, c[6]), static_cast<uint32_t>(s.n));
}

} // namespace xfer

using namespace xfer;

namespace {

// Memory to memory, without the GPU: its time changes with the speed of the CPU, which can drop during a run
struct Copy final : Transfer {
    uint8_t* mem = static_cast<uint8_t*>(malloc(kMinSize + 64));
    uint8_t* to = mem + (64 - reinterpret_cast<uintptr_t>(mem) % 64); // its speed depends on the alignment
    Copy() { batch = 256; }
    ~Copy() { free(mem); }
    bool prepare(uint32_t) override { return mem || why("out of memory"); }
    bool run(uint32_t k) override {
        for (uint32_t i = 0; i < 64; ++i) {
            memcpy(to, source(k + i), kMinSize);
            __asm__ volatile("" ::: "memory");
        }
        return true;
    }
    bool check(uint32_t k) override { return !memcmp(to, source(k + batch - 1 + 63), kMinSize) || why("copy differs"); }
};

void cpu_speed() {
    Copy c;
    if (!g_opt.only) measure("cpu 64 copies, no GPU", kMinSize, 64 * kMinSize, c);
}

} // namespace

extern "C" int main(int argc, char** argv) {
    bool gl = true, vk = true;
    for (int i = 1; i < argc; ++i) {
        const char* a = argv[i];
        if (!strcmp(a, "gl")) vk = false;
        else if (!strcmp(a, "vk")) gl = false;
        else if (!strcmp(a, "-t") && i + 1 < argc) g_opt.min_ms = static_cast<uint32_t>(strtoul(argv[++i], nullptr, 10));
        else if (!strcmp(a, "-m") && i + 1 < argc) g_opt.max_size = uint64_t{strtoul(argv[++i], nullptr, 10)} << 10;
        else if (!strcmp(a, "-s") && i + 1 < argc) g_opt.min_size = strtoul(argv[++i], nullptr, 10) & ~uint64_t{3}, g_opt.step = 2;
        else if (!strcmp(a, "-p") && i + 1 < argc) g_opt.only = argv[++i];
        else return printf("usage: xferbench [gl|vk] [-t <ms per line>] [-s <smallest size in bytes, then doubled>] [-m <largest size in KiB>] [-p <part of a name>]\n"), 2;
    }
    if (!g_opt.min_size) return printf("[xferbench] sizes are multiples of 4 bytes\n"), 2;
    g_pattern = static_cast<uint8_t*>(malloc(g_opt.max_size + kSeeds * kSeedStep));
    if (!g_pattern) return printf("[xferbench] out of memory\n"), 1;
    for (uint64_t i = 0; i < (g_opt.max_size + kSeeds * kSeedStep) / 4; ++i) {
        const uint32_t w = static_cast<uint32_t>(i) * kMix;
        memcpy(g_pattern + i * 4, &w, 4);
    }
    load_init();
    printf("[xferbench] times in us for one transfer; CPU time: of all CPUs, then of this program and of gpu-srv from samples every %u us\n"
           "%-30s %8s %8s %9s %9s %9s %9s %9s %9s %6s\n", static_cast<uint32_t>(g_tick_us), "path", "size", "MB/s", "median", "10 %", "90 %",
           "CPU all", "program", "gpu-srv", "count");
    cpu_speed();
    if (gl) run_gl(), cpu_speed();
    if (vk) run_vk(), cpu_speed();
    free(g_pattern);
    printf("[xferbench] %u lines, %u refused, %u with wrong data\n", g_lines, g_refused, g_wrong);
    return g_wrong || !g_lines;
}
