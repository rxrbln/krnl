// Linux perf-like profiler CLI backed by /proc/perf (PMU, syscall, VM & PC sampling)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/wait.h"
#include "libc/time.h"
#include "libc/unistd.h"

namespace {

uint64_t now_ms() {
    timespec ts{};
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
    return static_cast<uint64_t>(ts.tv_sec) * 1000ULL + static_cast<uint64_t>(ts.tv_nsec) / 1000000ULL;
}

bool write_perf(const char* cmd) {
    const int fd = open("/proc/perf", O_WRONLY);
    if (fd < 0) return false;
    const size_t len = strlen(cmd);
    const ssize_t w = write(fd, cmd, len);
    close(fd);
    return w == static_cast<ssize_t>(len);
}

size_t read_perf(char* buf, size_t cap) {
    const int fd = open("/proc/perf", O_RDONLY);
    if (fd < 0) return 0;
    size_t got = 0;
    while (got + 1 < cap) {
        const ssize_t r = read(fd, buf + got, cap - 1 - got);
        if (r <= 0) break;
        got += static_cast<size_t>(r);
    }
    close(fd);
    buf[got] = '\0';
    return got;
}

bool kv_u64(const char* line, const char* key, uint64_t& out) {
    const size_t klen = strlen(key);
    for (const char* p = line; *p; ++p) {
        if ((p == line || p[-1] == ' ') && strncmp(p, key, klen) == 0 && p[klen] == '=') {
            out = strtoull(p + klen + 1, nullptr, 10);
            return true;
        }
    }
    return false;
}

unsigned detect_cpus(char* scratch, size_t cap) {
    if (!read_perf(scratch, cap)) return 1;
    uint64_t cpus = 1;
    kv_u64(scratch, "cpus", cpus);
    return cpus ? static_cast<unsigned>(cpus) : 1u;
}

struct TaskRow {
    unsigned id;
    char name[24];
    uint64_t t, u, k, g, sw, sys;
};

void print_rate(uint64_t val, double sec) {
    if (sec > 0.0) printf(" (%8.0f/s)", static_cast<double>(val) / sec);
}

void report(char* buf, double sec, bool vm_only, bool show_pc) {
    uint64_t sys = 0, sw = 0, ipc = 0, cow = 0, dem = 0, lspin = 0, cpus = 1;
    uint64_t tot_inst = 0, tot_cyc = 0, tot_ref = 0, tot_refs = 0, tot_miss = 0, tot_br = 0, tot_brm = 0;
    bool have_pmu = false, have_br = false;
    TaskRow tasks[128];
    size_t ntasks = 0;

    char* p = buf;
    bool hdr = false;
    while (*p) {
        char* nl = strchr(p, '\n');
        if (nl) *nl = '\0';
        if (!hdr && strncmp(p, "ticks=", 6) == 0) {
            hdr = true;
            kv_u64(p, "sys", sys);
            kv_u64(p, "sw", sw);
            kv_u64(p, "ipc", ipc);
            kv_u64(p, "cow", cow);
            kv_u64(p, "dem", dem);
            kv_u64(p, "lspin", lspin);
            kv_u64(p, "cpus", cpus);
        } else if (strncmp(p, "pmu ", 4) == 0 || strncmp(p, "llc ", 4) == 0) {
            uint64_t v = 0;
            have_pmu = true;
            if (kv_u64(p, "instructions", v)) tot_inst += v;
            if (kv_u64(p, "cycles", v)) tot_cyc += v;
            if (kv_u64(p, "ref_cycles", v)) tot_ref += v;
            if (kv_u64(p, "refs", v)) tot_refs += v;
            if (kv_u64(p, "misses", v)) tot_miss += v;
            if (kv_u64(p, "branches", v)) { tot_br += v; have_br = true; }
            if (kv_u64(p, "branch_misses", v)) tot_brm += v;
        } else if (p[0] == '#' && ntasks < 128) {
            TaskRow r{};
            char* sp = strchr(p, ' ');
            if (sp) {
                r.id = static_cast<unsigned>(strtoul(p + 1, nullptr, 10));
                const char* nm = sp + 1;
                const char* nend = strchr(nm, ' ');
                const size_t nlen = nend ? static_cast<size_t>(nend - nm) : strlen(nm);
                const size_t copy = nlen < sizeof(r.name) - 1 ? nlen : sizeof(r.name) - 1;
                memcpy(r.name, nm, copy);
                r.name[copy] = '\0';
                kv_u64(p, "t", r.t);
                kv_u64(p, "u", r.u);
                kv_u64(p, "k", r.k);
                kv_u64(p, "g", r.g);
                kv_u64(p, "sw", r.sw);
                kv_u64(p, "sys", r.sys);
                if (r.t > 0 || r.sys > 0) tasks[ntasks++] = r;
            }
        }
        if (!nl) break;
        *nl = '\n';
        p = nl + 1;
    }

    printf("\n Performance counter stats (%.3f s, %llu CPUs):\n\n", sec, static_cast<unsigned long long>(cpus));
    if (!vm_only) {
        printf("  %14llu  syscalls", static_cast<unsigned long long>(sys)); print_rate(sys, sec); printf("\n");
        printf("  %14llu  context-switches", static_cast<unsigned long long>(sw)); print_rate(sw, sec); printf("\n");
        printf("  %14llu  ipc-replies", static_cast<unsigned long long>(ipc)); print_rate(ipc, sec); printf("\n");
        printf("  %14llu  kern-lock-spins\n", static_cast<unsigned long long>(lspin));
        printf("  %14llu  page-faults (cow=%llu demand=%llu)\n",
               static_cast<unsigned long long>(cow + dem),
               static_cast<unsigned long long>(cow), static_cast<unsigned long long>(dem));
        if (have_pmu) {
            printf("\n");
            printf("  %14llu  cycles", static_cast<unsigned long long>(tot_cyc));
            if (tot_ref) printf("  (%.2f GHz est)", sec > 0.0 ? static_cast<double>(tot_cyc) / (sec * 1e9) : 0.0);
            printf("\n");
            printf("  %14llu  instructions", static_cast<unsigned long long>(tot_inst));
            if (tot_cyc) printf("  # %.2f insn per cycle", static_cast<double>(tot_inst) / static_cast<double>(tot_cyc));
            printf("\n");
            if (tot_refs) {
                printf("  %14llu  LLC-references\n", static_cast<unsigned long long>(tot_refs));
                printf("  %14llu  LLC-misses      # %.2f%% of LLC refs\n",
                       static_cast<unsigned long long>(tot_miss),
                       100.0 * static_cast<double>(tot_miss) / static_cast<double>(tot_refs));
            }
            if (have_br && tot_br) {
                printf("  %14llu  branches\n", static_cast<unsigned long long>(tot_br));
                printf("  %14llu  branch-misses   # %.2f%% of branches\n",
                       static_cast<unsigned long long>(tot_brm),
                       100.0 * static_cast<double>(tot_brm) / static_cast<double>(tot_br));
            }
        }
    }

    // Print ops / vm / vm_ops / vm_io / vm_mmio / PC lines directly from snapshot.
    bool printed_vm_hdr = false, printed_pc_hdr = false;
    p = buf;
    while (*p) {
        char* nl = strchr(p, '\n');
        if (nl) *nl = '\0';
        if (!vm_only && strncmp(p, "ops ", 4) == 0) {
            printf("\n Syscalls: %s\n", p + 4);
        } else if (strncmp(p, "vm ", 3) == 0 || strncmp(p, "vm_ops ", 7) == 0 ||
                   strncmp(p, "vm_io ", 6) == 0 || strncmp(p, "vm_mmio ", 8) == 0) {
            if (!printed_vm_hdr) { printf("\n VM statistics:\n"); printed_vm_hdr = true; }
            if (strncmp(p, "vm ", 3) == 0) {
                uint64_t ent = 0;
                kv_u64(p, "entries", ent);
                printf("  %s", p);
                print_rate(ent, sec);
                printf("\n");
            } else {
                printf("  %s\n", p);
            }
        } else if (show_pc && (strncmp(p, "pc ", 3) == 0 || strncmp(p, "kpc ", 4) == 0 ||
                               strncmp(p, "gpc ", 4) == 0 || strncmp(p, "kcall ", 6) == 0 ||
                               strncmp(p, "call ", 5) == 0)) {
            if (!printed_pc_hdr) { printf("\n PC samples:\n"); printed_pc_hdr = true; }
            printf("  %s\n", p);
        }
        if (!nl) break;
        p = nl + 1;
    }

    if (!vm_only && ntasks > 0) {
        // Simple selection sort descending by ticks.
        for (size_t i = 0; i < ntasks; ++i) {
            size_t best = i;
            for (size_t j = i + 1; j < ntasks; ++j)
                if (tasks[j].t > tasks[best].t || (tasks[j].t == tasks[best].t && tasks[j].sys > tasks[best].sys)) best = j;
            if (best != i) { const TaskRow tmp = tasks[i]; tasks[i] = tasks[best]; tasks[best] = tmp; }
        }
        printf("\n Top tasks:\n");
        printf("  %5s %-16s %6s %5s %5s %5s %10s %8s\n", "PID", "COMMAND", "TICKS", "USR", "SYS", "GST", "SYSCALLS", "SWITCHES");
        const size_t show = ntasks < 16 ? ntasks : 16;
        for (size_t i = 0; i < show; ++i) {
            const auto& r = tasks[i];
            printf("  %5u %-16s %6llu %5llu %5llu %5llu %10llu %8llu\n",
                   r.id, r.name,
                   static_cast<unsigned long long>(r.t), static_cast<unsigned long long>(r.u),
                   static_cast<unsigned long long>(r.k), static_cast<unsigned long long>(r.g),
                   static_cast<unsigned long long>(r.sys), static_cast<unsigned long long>(r.sw));
        }
    }
    printf("\n");
}

void usage() {
    fprintf(stderr,
            "usage: perf stat [-u] [-d SEC] [CMD [ARGS...]]\n"
            "       perf top  [-u] [-d SEC]\n"
            "       perf vm   [-d SEC]\n");
}

} // namespace

extern "C" int main(int argc, char** argv) {
    if (argc < 2) { usage(); return 2; }
    const char* sub = argv[1];
    const bool is_stat = strcmp(sub, "stat") == 0;
    const bool is_top = strcmp(sub, "top") == 0;
    const bool is_vm = strcmp(sub, "vm") == 0;
    if (!is_stat && !is_top && !is_vm) { usage(); return 2; }

    bool user_only = false;
    unsigned secs = 5;
    int argi = 2;
    while (argi < argc && argv[argi][0] == '-') {
        if (strcmp(argv[argi], "-u") == 0) { user_only = true; ++argi; }
        else if (strcmp(argv[argi], "-d") == 0 && argi + 1 < argc) {
            secs = static_cast<unsigned>(strtoul(argv[argi + 1], nullptr, 10));
            if (!secs) secs = 1;
            argi += 2;
        } else { usage(); return 2; }
    }

    static char buf[131072];
    const unsigned cpus = detect_cpus(buf, sizeof(buf));
    bool pmu_on[64]{};

    // Reset counters (and enable PC sampling for perf top).
    if (!write_perf(is_top ? "on 16384" : "reset")) {
        fprintf(stderr, "perf: cannot write /proc/perf (need root)\n");
        return 1;
    }
    if (!is_vm) {
        for (unsigned c = 0; c < cpus && c < 64u; ++c) {
            char cmd[32];
            snprintf(cmd, sizeof(cmd), user_only ? "pmu on %u" : "pmu on %u all", c);
            pmu_on[c] = write_perf(cmd);
        }
    }

    const uint64_t t0 = now_ms();
    int child_rc = 0;
    if (is_stat && argi < argc) {
        const pid_t pid = fork();
        if (pid == 0) {
            execvp(argv[argi], argv + argi);
            fprintf(stderr, "perf: exec %s failed\n", argv[argi]);
            _exit(127);
        }
        if (pid > 0) {
            int st = 0;
            waitpid(pid, &st, 0);
            child_rc = WIFEXITED(st) ? WEXITSTATUS(st) : 1;
        } else {
            fprintf(stderr, "perf: fork failed\n");
            child_rc = 1;
        }
    } else {
        sleep(secs);
    }
    const uint64_t t1 = now_ms();
    const double elapsed = t1 > t0 ? static_cast<double>(t1 - t0) / 1000.0 : static_cast<double>(secs);

    const size_t got = read_perf(buf, sizeof(buf));
    for (unsigned c = 0; c < cpus && c < 64u; ++c) {
        if (!pmu_on[c]) continue;
        char cmd[32];
        snprintf(cmd, sizeof(cmd), "pmu off %u", c);
        write_perf(cmd);
    }
    if (is_top) write_perf("off");

    if (!got) {
        fprintf(stderr, "perf: cannot read /proc/perf\n");
        return 1;
    }
    report(buf, elapsed, is_vm, is_top);
    return child_rc;
}
