// vrtl: runs IA-64 kernels (krnl/Linux) and Linux IA-64 user-space ELFs natively via Intel VT-i
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "machine.h"
#include "devices.h"
#include "linux_abi.h"
#include "options.h"
#include "virtio_console.h"
#include "vm.h"
#include "../x86/program.h"

#include "hw/ia64_vti.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"

using namespace vrtl;

namespace {

int usage(FILE* to) {
    fputs("usage: vrtl [OPTIONS] --kernel FILE\n"
          "       vrtl [OPTIONS] PROGRAM [ARGS]\n"
          "Runs an IA-64 kernel (ELF or flat image) or a Linux IA-64 user ELF natively via Intel VT-i,\n"
          "or an x86 program.\n"
          "Ctrl-A x ends it.\n"
          "  -m, --memory MIB                guest memory size (default 512)\n"
          "  -L, --sysroot DIR               sysroot prefix for dynamically linked Linux ELFs\n"
          "  -k, --kernel FILE\n"
          "  -a, --append ARGS               the command line of the kernel\n"
          "  -i, --initrd FILE\n"
          "      --smp CPUS\n"
          "  -d, --disk FILE[,ro]            an image or block device: a VirtIO disk\n"
          "      --share NAME=DIRECTORY[,ro]    by virtio-fs\n"
          "      --9p NAME=DIRECTORY[,ro]       by 9P\n"
          "      --net none|user|bridge=INTERFACE\n"
          "      --mac ADDRESS\n"
          "      --dns ADDRESS\n"
          "  -p, --publish [ADDRESS:]PORT:GUEST-PORT[/udp]\n"
          "      --vsock on|[ADDRESS:]PORT:GUEST-PORT\n"
          "      --sound auto|none           auto has a sound card if the host has one\n"
          "      --console serial|virtio     console device (default serial)\n"
          "  -h, --help\n",
          to);
    fputs(kProgramUsage, to);
    return to == stdout ? 0 : 2;
}

constexpr option kOptions[] = {
    {"memory", required_argument, nullptr, 'm'}, {"help", no_argument, nullptr, 'h'},         {"kernel", required_argument, nullptr, 'k'},
    {"append", required_argument, nullptr, 'a'}, {"initrd", required_argument, nullptr, 'i'}, {"smp", required_argument, nullptr, 0},
    {"disk", required_argument, nullptr, 'd'},   {"share", required_argument, nullptr, 0},    {"9p", required_argument, nullptr, 0},
    {"net", required_argument, nullptr, 0},      {"mac", required_argument, nullptr, 0},      {"dns", required_argument, nullptr, 0},
    {"publish", required_argument, nullptr, 'p'}, {"vsock", required_argument, nullptr, 0},   {"sound", required_argument, nullptr, 0},
    {"console", required_argument, nullptr, 0},
    {nullptr, 0, nullptr, 0},
};

// Runs a Linux IA-64 user-space ELF natively in metaphysical mode under Intel VT-i.
// Linux/ia64 `break 0x100000` (syscall nr in r15, args in out0..out5 = r32..r37, returns r8 + r10=-1 on error)
// traps directly to kVmExitVmmcall with vcr.iva == 0!
int run_linux_ia64(Vm& vm, const char* path, int argc, char* const* argv, const char* sysroot) {
    const uint64_t ram_bytes = vm.ram_size();
    uint8_t* const ram = vm.ram_at(0, ram_bytes);
    if (!ram || ram_bytes < (16u << 20)) return 1;

    LinuxAbi abi(sysroot);
    uint64_t entry = 0, sp = 0;
    if (!abi.load(LinuxArch::kIa64, path, argc, argv, nullptr, ram, ram_bytes, 0, entry, sp)) return 1;

    // Resolve Official Procedure Descriptor (.opd: [entry_ip, gp]) if entry points to non-exec data,
    // or use raw entry bundle address directly.
    uint64_t ip = entry, gp = 0;
    if (entry + 16u <= ram_bytes && (entry & 0xFu) == 0) {
        uint64_t opd[2]{};
        memcpy(opd, ram + entry, sizeof(opd));
        // Heuristic: if opd[0] lies within guest RAM and is 16-byte aligned and not an ELF bundle stop-bit pattern
        bool in_exec = false;
        for (const auto& [s, e] : abi.exec_maps()) {
            if (entry >= s && entry < e) { in_exec = true; break; }
        }
        if (!in_exec && opd[0] >= 0x1000u && opd[0] < ram_bytes && (opd[0] & 0xFu) == 0) {
            ip = opd[0];
            gp = opd[1];
        }
    }

    auto flush_icache = [&](uint64_t start, uint64_t end) {
        if (end > ram_bytes) end = ram_bytes;
        if (start < end) __builtin___clear_cache(reinterpret_cast<char*>(ram + start), reinterpret_cast<char*>(ram + end));
    };
    auto flush_dirty = [&]() {
        std::vector<std::pair<uint64_t, uint64_t>> dirty;
        if (!abi.take_dirty_exec(dirty)) return;
        if (dirty.empty()) flush_icache(0, ram_bytes);
        else for (const auto& [start, end] : dirty) flush_icache(start, end);
    };
    for (const auto& [start, end] : abi.exec_maps()) flush_icache(start, end);

    abi::VmRegs regs{};
    if (vm.call(vm.ring(), abi::kVmGetRegs, &regs, 0) != 0) return fputs("vrtl: cannot read IA-64 VM state\n", stderr), 1;
    // Place RSE backing store 8 MiB below stack pointer (grows upward, 512-byte aligned)
    const uint64_t bsp = (sp > (8u << 20)) ? ((sp - (8u << 20)) & ~511ULL) : 0x10000ULL;
    regs.iip = ip & ~0xFULL;
    regs.r[1] = gp;
    regs.r[12] = (sp - 16ULL) & ~15ULL;
    regs.pr = 1ULL;
    regs.vpsr = hw::ia64_vti::kPsrBn | hw::ia64_vti::kPsrIc; // physical/metaphysical mode, CPL 0, bank 1
    regs.iva = 0ULL;                                         // 0 -> break 0x100000 exits as kVmExitVmmcall
    regs.fpsr = hw::ia64_vti::kFpsrDefault;
    regs.rsc = 3ULL;
    regs.bsp = bsp;
    regs.bspstore = bsp;
    if (vm.call(vm.ring(), abi::kVmSetRegs, &regs, 0) != 0) return fputs("vrtl: VT-i rejected IA-64 Linux state\n", stderr), 1;

    abi::VmRun run{};
    for (;;) {
        const int32_t rc = vm.call(vm.ring(), abi::kVmRun, &run, 0);
        run.flags = 0;
        if (rc != 0) return fprintf(stderr, "vrtl: IA-64 VM run error %d\n", rc), 1;
        if (run.exit.reason == abi::kVmExitIntr) continue;
        if (run.exit.reason == abi::kVmExitVmmcall && run.exit.iim == abi::kIa64BreakLinuxSyscall) {
            // Linux/ia64 ABI: nr in r15 (run.gr[5]), args in r32..r37 (run.in_args[0..5]),
            // return value in r8 (run.gr[0]), error indicator in r10 (run.gr[2]: -1 on error, 0 on success).
            const int64_t ret = abi.syscall_ia64(run.gr[5], run.in_args[0], run.in_args[1], run.in_args[2],
                                                 run.in_args[3], run.in_args[4], run.in_args[5]);
            if (abi.stopped()) return abi.exit_code();
            flush_dirty();
            const bool err = ret < 0 && ret >= -4095;
            run.gr[0] = static_cast<uint64_t>(err ? -ret : ret); // r8
            run.gr[2] = err ? ~0ULL : 0ULL;                      // r10
            run.flags = abi::kVmRunGprs;
            continue;
        }
        fprintf(stderr, "vrtl: IA-64 Linux VM exited reason=%u vec=0x%llx iip=0x%llx ifa=0x%llx iim=0x%llx\n",
                run.exit.reason, static_cast<unsigned long long>(run.exit.vector),
                static_cast<unsigned long long>(run.exit.iip), static_cast<unsigned long long>(run.exit.ifa),
                static_cast<unsigned long long>(run.exit.iim));
        return 1;
    }
}

} // namespace

extern "C" int main(int argc, char** argv) {
    signal(SIGPIPE, SIG_IGN);
    constexpr unsigned long kMinMib = 16, kMaxMib = ia64::Machine::kMaxMib, kMaxCpus = 16;
    const char *kernel = nullptr, *append = "", *initrd = nullptr;
    GuestSpec spec;
    Program program;
    unsigned long mib = 256, cpus = 1;
    const char *name = nullptr, *value = nullptr;
    for (int got; (got = next_option(argc, argv, kOptions, name, value, kProgramOptions)) != 0;) {
        if (got < 0) return 2;
        auto is = [&name](const char* option) { return !strcmp(name, option); };
        if (is("help")) return usage(stdout);
        if (is("kernel")) kernel = value;
        else if (is("memory") && parse_number(name, value, kMinMib, kMaxMib, mib)) program.mib = mib;
        else if (is("append")) append = value;
        else if (is("initrd")) initrd = value;
        else if (program.parse(name, value) || spec.parse(name, value) ||
                 (is("smp") && parse_number(name, value, 1, kMaxCpus, cpus))) continue;
        else return bad_option(name, value), 2;
    }
    if (kernel ? optind != argc : optind >= argc && !program.boot) return usage(stderr);
    if (!spec.net.valid()) return fputs("vrtl: the options of the network do not fit together\n", stderr), 2;

    Vm vm;
    if (!kernel) {
        if (program.boot || LinuxAbi::probe_elf(argv[optind]) != LinuxArch::kIa64) {
            Console console;
            return program.run(vm, console, spec, argc - optind, argv + optind);
        }
        if (!vm.create(static_cast<uint64_t>(mib) << 20, false, 0)) return 1;
        return run_linux_ia64(vm, argv[optind], argc - optind, argv + optind, program.sysroot);
    }

    Console console;
    Image image, ramdisk;
    if (!image.read(kernel) || (initrd && !ramdisk.read(initrd)) ||
        !vm.create(static_cast<uint64_t>(mib) << 20, false, ia64::Machine::kRam)) return 1;
    Devices devices(ia64::Machine::kPciMmioBase, ia64::Machine::kPciIrqBase);
    if (!spec.add(vm, devices, static_cast<uint32_t>(cpus))) return 1;
    VirtioConsole* vcon = nullptr;
    if (spec.virtio_console) {
        vcon = new VirtioConsole(vm, console);
        if (!devices.add(vcon)) return 1;
    }
    ia64::Machine machine(vm, console, devices.pci, static_cast<uint32_t>(cpus));
    if (vcon) machine.set_virtio_console(vcon);
    if (!machine.load(image, ramdisk, append)) return 1;
    console.open();
    const Stop stop = machine.run();
    fprintf(stderr, "\r\nvrtl: guest %s\r\n", stop_name(stop));
    console.close();
    exit(stop == Stop::kError ? 1 : 0);
}
