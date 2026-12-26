// Host Linux userspace harness for vrtl's DOS software CPU + RIR native JIT (ARM64 / x86_64 / ...)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Usage:
//   vrtl_dos_bench [--scale N]                      run built-in x86 microbenchmarks (interp vs RIR JIT)
//   vrtl_dos_bench [--no-jit] [--jit-stats] [-m M] PROGRAM [ARGS...]   run any DOS .COM/.EXE on Linux

#include "host_vm.h"
#include "vrtl/x86/dos.h"
#include "vrtl/x86/linux_user.h"

#include <dlfcn.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <ucontext.h>
#include <unistd.h>
#include <algorithm>
#include <unordered_map>
#include <vector>

using namespace vrtl;

namespace {

// Built-in real-mode x86 .COM microbenchmarks:
//   input:  uint16_t outer_iters at [0x0082] (0 = default)
//   output: uint32_t checksum at [0x0090], exits via INT 21h / AX=4C00h

// 1) alu: outer * 10,000 iters * 5 insns (add, xor, add, dec, jnz)
static constexpr uint8_t kAluCom[] = {
    0x66, 0x31, 0xc0, 0x66, 0xbb, 0x78, 0x56, 0x34, 0x12, 0x66, 0xba, 0xf0, 0xde, 0xbc, 0x9a, 0x8b, 0x36, 0x82, 0x00,
    0x85, 0xf6, 0x75, 0x03, 0xbe, 0xe8, 0x03, 0xb9, 0x10, 0x27, 0x66, 0x01, 0xd8, 0x66, 0x31, 0xd3, 0x66, 0x81, 0xc2,
    0x37, 0x9e, 0x00, 0x00, 0x49, 0x75, 0xf0, 0x4e, 0x75, 0xea, 0x66, 0xa3, 0x90, 0x00, 0xb8, 0x00, 0x4c, 0xcd, 0x21,
};

// 2) mixed_pure: outer * 1,000 iters * 16 insns (movzx, add, xor, shl, add, imul, sub, test, jz/jmp, store, inc/mask, dec, jnz)
static constexpr uint8_t kPureCom[] = {
    0xbf, 0x7c, 0x01, 0xb9, 0x00, 0x01, 0xb8, 0x57, 0x13, 0x89, 0x05, 0x05, 0x69, 0x24, 0x31, 0xc8, 0x83, 0xc7, 0x02,
    0x49, 0x75, 0xf3, 0x66, 0x31, 0xc0, 0x66, 0xbb, 0x78, 0x56, 0x34, 0x12, 0x66, 0xba, 0xf0, 0xde, 0xbc, 0x9a, 0x8b,
    0x36, 0x82, 0x00, 0x85, 0xf6, 0x75, 0x03, 0xbe, 0xd0, 0x07, 0xb9, 0xe8, 0x03, 0x31, 0xff, 0x66, 0x0f, 0xb7, 0xad,
    0x7c, 0x01, 0x66, 0x01, 0xd8, 0x66, 0x31, 0xeb, 0x66, 0xc1, 0xe3, 0x05, 0x66, 0x01, 0xc2, 0x66, 0x6b, 0xeb, 0x03,
    0x66, 0x29, 0xe8, 0xf6, 0xc3, 0x01, 0x74, 0x05, 0x66, 0x31, 0xd0, 0xeb, 0x06, 0x66, 0x05, 0x11, 0x11, 0x00, 0x00,
    0x89, 0x85, 0x7c, 0x01, 0x83, 0xc7, 0x02, 0x81, 0xe7, 0xfe, 0x01, 0x49, 0x75, 0xc8, 0x4e, 0x75, 0xc0, 0x66, 0xa3,
    0x90, 0x00, 0xb8, 0x00, 0x4c, 0xcd, 0x21, 0x90, 0x90, 0x90,
};

// 3) mixed_rol: identical to mixed_pure but with `rol ebx, 5` (exercises JitCalls::step fallback)
static constexpr uint8_t kRolCom[] = {
    0xbf, 0x7c, 0x01, 0xb9, 0x00, 0x01, 0xb8, 0x57, 0x13, 0x89, 0x05, 0x05, 0x69, 0x24, 0x31, 0xc8, 0x83, 0xc7, 0x02,
    0x49, 0x75, 0xf3, 0x66, 0x31, 0xc0, 0x66, 0xbb, 0x78, 0x56, 0x34, 0x12, 0x66, 0xba, 0xf0, 0xde, 0xbc, 0x9a, 0x8b,
    0x36, 0x82, 0x00, 0x85, 0xf6, 0x75, 0x03, 0xbe, 0xd0, 0x07, 0xb9, 0xe8, 0x03, 0x31, 0xff, 0x66, 0x0f, 0xb7, 0xad,
    0x7c, 0x01, 0x66, 0x01, 0xd8, 0x66, 0x31, 0xeb, 0x66, 0xc1, 0xc3, 0x05, 0x66, 0x01, 0xc2, 0x66, 0x6b, 0xeb, 0x03,
    0x66, 0x29, 0xe8, 0xf6, 0xc3, 0x01, 0x74, 0x05, 0x66, 0x31, 0xd0, 0xeb, 0x06, 0x66, 0x05, 0x11, 0x11, 0x00, 0x00,
    0x89, 0x85, 0x7c, 0x01, 0x83, 0xc7, 0x02, 0x81, 0xe7, 0xfe, 0x01, 0x49, 0x75, 0xc8, 0x4e, 0x75, 0xc0, 0x66, 0xa3,
    0x90, 0x00, 0xb8, 0x00, 0x4c, 0xcd, 0x21, 0x90, 0x90, 0x90,
};

struct RunResult {
    bool ok = false;
    uint32_t sum = 0;
    uint64_t ns = 0;
    Jit::Counts jit{};
};

RunResult run_blob(const uint8_t* code, size_t len, uint16_t outer, bool jit) {
    char path[] = "/tmp/vrtl_dos_bench_XXXXXX";
    const int fd = mkstemp(path);
    if (fd < 0) return {};
    const bool wrote = write(fd, code, len) == static_cast<ssize_t>(len);
    close(fd);
    if (!wrote) return unlink(path), RunResult{};

    Vm vm;
    Console console;
    PciBus pci;
    if (!vm.create_software(16ull << 20)) return unlink(path), RunResult{};
    Dos dos(vm, console);
    Machine machine(vm, console, pci, &dos);
    machine.translate(jit);
    dos.set_ems(0);
    if (!dos.start(machine, path, 0, nullptr)) return unlink(path), RunResult{};
    unlink(path);

    abi::x86::VmRegs regs{};
    vm.get_regs(regs);
    const uint16_t psp = regs.ds.selector;
    vm.put(linear(psp, 0x82), outer);

    const uint64_t t0 = now_ns();
    const Stop stop = machine.run();
    const uint64_t dt = now_ns() - t0;

    RunResult r{};
    r.ok = stop == Stop::kPowerOff && dos.exit_code() == 0;
    r.sum = vm.get<uint32_t>(linear(psp, 0x90));
    r.ns = dt;
    r.jit = machine.cpu(0).interpreter().jit().counts();
    return r;
}

int run_benchmarks(uint32_t scale) {
    struct Case {
        const char* name;
        const uint8_t* code;
        size_t len;
        uint32_t base_outer;
        uint64_t insns_per_outer;
    };
    const Case cases[] = {
        {"alu", kAluCom, sizeof(kAluCom), 1000, 50000},
        {"mixed_pure", kPureCom, sizeof(kPureCom), 2000, 16000},
        {"mixed_rol", kRolCom, sizeof(kRolCom), 2000, 16000},
    };
    printf("%-12s %9s | %10s %9s | %10s %9s | %7s | %s\n",
           "benchmark", "insns", "interp ms", "interp", "jit ms", "jit MIPS", "speedup", "jit stats");
    printf("-----------------------------------------------------------------------------------------------\n");
    int rc = 0;
    for (const Case& c : cases) {
        uint32_t outer = c.base_outer * scale;
        if (outer > 65535u) outer = 65535u;
        const uint64_t insns = uint64_t{outer} * c.insns_per_outer;
        const RunResult interp = run_blob(c.code, c.len, static_cast<uint16_t>(outer), false);
        const RunResult jit = run_blob(c.code, c.len, static_cast<uint16_t>(outer), true);
        if (!interp.ok || !jit.ok || interp.sum != jit.sum) {
            fprintf(stderr, "FAILED %s: interp(ok=%d sum=%08x) jit(ok=%d sum=%08x)\n",
                    c.name, interp.ok, interp.sum, jit.ok, jit.sum);
            rc = 1;
            continue;
        }
        const double ims = static_cast<double>(interp.ns) / 1e6;
        const double jms = static_cast<double>(jit.ns) / 1e6;
        const double imips = static_cast<double>(insns) / (static_cast<double>(interp.ns) / 1e3);
        const double jmips = static_cast<double>(insns) / (static_cast<double>(jit.ns) / 1e3);
        const double speedup = ims / (jms > 0 ? jms : 1e-9);
        printf("%-12s %7.1fM | %10.2f %6.1f M | %10.2f %7.1f M | %6.2fx | tr=%u fail=%u ent=%llu sum=%08X\n",
               c.name, static_cast<double>(insns) / 1e6, ims, imips, jms, jmips, speedup,
               jit.jit.translated, jit.jit.failed, static_cast<unsigned long long>(jit.jit.entered), jit.sum);
    }
    return rc;
}

static constexpr size_t kMaxSamples = 131072;
static uintptr_t g_samples[kMaxSamples];
static volatile sig_atomic_t g_sample_count = 0;

static void prof_handler(int, siginfo_t*, void* uctx) {
    const int idx = g_sample_count;
    if (idx < static_cast<int>(kMaxSamples)) {
        const auto* uc = static_cast<const ucontext_t*>(uctx);
#if defined(__aarch64__)
        g_samples[idx] = static_cast<uintptr_t>(uc->uc_mcontext.pc);
#elif defined(__x86_64__)
        g_samples[idx] = static_cast<uintptr_t>(uc->uc_mcontext.gregs[REG_RIP]);
#else
        (void)uc;
        g_samples[idx] = 0;
#endif
        g_sample_count = idx + 1;
    }
}

static void prof_start() {
    g_sample_count = 0;
    struct sigaction sa{};
    sa.sa_sigaction = prof_handler;
    sa.sa_flags = SA_SIGINFO | SA_RESTART;
    sigaction(SIGPROF, &sa, nullptr);
    itimerval it{{0, 1000}, {0, 1000}};
    setitimer(ITIMER_PROF, &it, nullptr);
}

static void prof_stop_and_dump() {
    itimerval it{};
    setitimer(ITIMER_PROF, &it, nullptr);
    const int n = g_sample_count;
    if (!n) return;
    std::unordered_map<const char*, uint32_t> counts;
    for (int i = 0; i < n; ++i) {
        Dl_info info{};
        const char* name = (dladdr(reinterpret_cast<void*>(g_samples[i]), &info) && info.dli_sname) ? info.dli_sname : "<jit_or_unknown>";
        ++counts[name];
    }
    std::vector<std::pair<uint32_t, const char*>> top;
    for (const auto& [k, v] : counts) top.push_back({v, k});
    std::sort(top.begin(), top.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    fprintf(stderr, "=== SIGPROF (%d samples) ===\n", n);
    for (size_t i = 0; i < top.size() && i < 25; ++i)
        fprintf(stderr, "  %5.1f%% (%5u) %s\n", 100.0 * top[i].first / n, top[i].first, top[i].second);
}

int run_linux_user(int argc, char** argv, bool jit, bool stats, bool prof, uint64_t mib, const char* sysroot) {
    Vm vm;
    Console console;
    PciBus pci;
    const uint64_t vm_bytes = sizeof(uintptr_t) == 8 ? 4096ull : (mib << 20);
    if (!vm.create_software(vm_bytes, true)) return 1;
    LinuxUser user(vm, sysroot);
    Machine machine(vm, console, pci, &user);
    machine.translate(jit);
    if (!user.start(machine, argv[0], argc, argv, ::environ)) return 1;
    if (prof) prof_start();
    const uint64_t t0 = now_ns();
    const Stop stop = machine.run();
    const uint64_t us = (now_ns() - t0) / 1000u;
    if (prof) prof_stop_and_dump();
    if (stats) {
        const Jit::Counts c = machine.cpu(0).interpreter().jit().counts();
        fprintf(stderr, "vrtl_dos_bench: linux-user jit=%s translated=%u failed=%u entered=%llu inv=%llu elapsed_us=%llu\n",
                jit ? "on" : "off", c.translated, c.failed,
                static_cast<unsigned long long>(c.entered), static_cast<unsigned long long>(c.invalidations), static_cast<unsigned long long>(us));
    }
    if (stop == Stop::kPowerOff) return user.exit_code();
    fprintf(stderr, "vrtl_dos_bench: program %s\n", stop_name(stop));
    return 1;
}

int run_program(int argc, char** argv, bool jit, bool stats, bool prof, uint64_t mib, uint32_t ems) {
    Vm vm;
    Console console;
    PciBus pci;
    if (!vm.create_software(mib << 20)) return 1;
    Dos dos(vm, console);
    Machine machine(vm, console, pci, &dos);
    machine.translate(jit);
    dos.set_ems(ems);
    console.open();
    if (!dos.start(machine, argv[0], argc - 1, argv + 1)) return 1;
    if (prof) prof_start();
    const uint64_t t0 = now_ns();
    const Stop stop = machine.run();
    const uint64_t us = (now_ns() - t0) / 1000u;
    if (prof) prof_stop_and_dump();
    if (stats) {
        const Jit::Counts c = machine.cpu(0).interpreter().jit().counts();
        fprintf(stderr, "\r\nvrtl_dos_bench: jit=%s translated=%u failed=%u entered=%llu inv=%llu elapsed_us=%llu\r\n",
                jit ? "on" : "off", c.translated, c.failed,
                static_cast<unsigned long long>(c.entered), static_cast<unsigned long long>(c.invalidations), static_cast<unsigned long long>(us));
    }
    if (stop == Stop::kPowerOff) return dos.exit_code();
    console.flush();
    fprintf(stderr, "\r\nvrtl_dos_bench: program %s\r\n", stop_name(stop));
    return 1;
}

int run_kernel(const char* kernel, const char* initrd, const char* append, bool jit, bool stats, bool prof, uint64_t mib) {
    Image image, ramdisk;
    if (!image.read(kernel) || (initrd && !ramdisk.read(initrd))) return 1;
    Vm vm;
    Console console;
    PciBus pci;
    if (!vm.create_software(mib << 20, false)) return 1;
    if (!can_run_kernel(vm, 1) || !load_kernel(vm, image, ramdisk, append)) return 1;
    Machine machine(vm, console, pci);
    if (!machine.set_cpus(1)) return 1;
    machine.translate(jit);
    console.open();
    if (prof) prof_start();
    const uint64_t t0 = now_ns();
    const Stop stop = machine.run();
    const uint64_t us = (now_ns() - t0) / 1000u;
    if (prof) prof_stop_and_dump();
    if (stats) {
        const Jit::Counts c = machine.cpu(0).interpreter().jit().counts();
        fprintf(stderr, "\r\nvrtl_dos_bench: kernel jit=%s translated=%u failed=%u entered=%llu inv=%llu elapsed_us=%llu\r\n",
                jit ? "on" : "off", c.translated, c.failed,
                static_cast<unsigned long long>(c.entered), static_cast<unsigned long long>(c.invalidations), static_cast<unsigned long long>(us));
    }
    console.flush();
    fprintf(stderr, "\r\nvrtl_dos_bench: guest %s\r\n", stop_name(stop));
    return stop == Stop::kError ? 1 : 0;
}

} // namespace

int main(int argc, char** argv) {
    signal(SIGPIPE, SIG_IGN);
    bool jit = true, stats = false, prof = false;
    uint32_t scale = 1, ems = 8;
    uint64_t mib = 16;
    const char *kernel = nullptr, *initrd = nullptr, *append = "console=ttyS0 earlyprintk=serial,ttyS0,115200 noapic", *sysroot = nullptr;
    int i = 1;
    for (; i < argc && argv[i][0] == '-'; ++i) {
        if (!strcmp(argv[i], "--no-jit")) jit = false;
        else if (!strcmp(argv[i], "--jit")) jit = true;
        else if (!strcmp(argv[i], "--jit-stats")) stats = true;
        else if (!strcmp(argv[i], "--prof")) prof = true;
        else if (!strcmp(argv[i], "--scale") && i + 1 < argc) scale = static_cast<uint32_t>(atoi(argv[++i]));
        else if ((!strcmp(argv[i], "-m") || !strcmp(argv[i], "--memory")) && i + 1 < argc) mib = static_cast<uint64_t>(atoi(argv[++i]));
        else if (!strcmp(argv[i], "--ems") && i + 1 < argc) ems = static_cast<uint32_t>(atoi(argv[++i]));
        else if ((!strcmp(argv[i], "-L") || !strcmp(argv[i], "--sysroot")) && i + 1 < argc) sysroot = argv[++i];
        else if ((!strcmp(argv[i], "-k") || !strcmp(argv[i], "--kernel")) && i + 1 < argc) kernel = argv[++i];
        else if ((!strcmp(argv[i], "-i") || !strcmp(argv[i], "--initrd")) && i + 1 < argc) initrd = argv[++i];
        else if ((!strcmp(argv[i], "-a") || !strcmp(argv[i], "--append")) && i + 1 < argc) append = argv[++i];
        else if (!strcmp(argv[i], "--")) { ++i; break; }
        else {
            fprintf(stderr, "usage: %s [--scale N] | [--no-jit] [--jit-stats] [--prof] [-m MIB] [--ems MIB] [-L SYSROOT] [--kernel FILE [--initrd FILE] [--append ARGS]] [PROGRAM [ARGS...]]\n", argv[0]);
            return 2;
        }
    }
    if (kernel) return run_kernel(kernel, initrd, append, jit, stats, prof, mib < 64 ? 64 : mib);
    if (i < argc) {
        if (LinuxUser::is_elf(argv[i])) return run_linux_user(argc - i, argv + i, jit, stats, prof, mib < 64 ? 64 : mib, sysroot);
        return run_program(argc - i, argv + i, jit, stats, prof, mib, ems);
    }
    return run_benchmarks(scale ? scale : 1);
}
