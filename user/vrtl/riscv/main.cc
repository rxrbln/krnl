// vrtl: runs Linux and krnl in virtual machines of the kernel (RISC-V hypervisor extension)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "devices.h"
#include "machine.h"
#include "options.h"
#include "virtio_console.h"
#include "../linux_abi.h"
#include "../x86/program.h"

#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"

using namespace vrtl;

namespace {

int usage(FILE* to) {
    fputs("usage: vrtl [OPTIONS] --kernel FILE\n"
          "       vrtl [OPTIONS] PROGRAM [ARGS]\n"
          "Runs a RISC-V Linux image or ELF kernel with a serial console, a Linux RISC-V 64 user ELF or an x86 program.\n"
          "Ctrl-A x ends it.\n"
          "  -m, --memory MIB\n"
          "  -L, --sysroot DIR               sysroot prefix for dynamically linked Linux ELFs\n"
          "  -k, --kernel FILE\n"
          "  -a, --append ARGS               the command line of the kernel\n"
          "  -i, --initrd FILE\n"
          "      --smp HARTS\n"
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
    {"net", required_argument, nullptr, 0},      {"mac", required_argument, nullptr, 0},      {"dns", required_argument, nullptr, 0},      {"publish", required_argument, nullptr, 'p'},
    {"vsock", required_argument, nullptr, 0},    {"sound", required_argument, nullptr, 0},    {"console", required_argument, nullptr, 0},
    {nullptr, 0, nullptr, 0},
};

// Runs a Linux RISC-V 64 user-space ELF natively in VS-mode under the krnl H-extension hardware VM.
int run_linux_riscv(Vm& vm, const char* path, int argc, char* const* argv, const char* sysroot) {
    const uint64_t ram_bytes = vm.ram_size();
    uint8_t* const ram = vm.ram_at(0, ram_bytes);
    if (!ram || ram_bytes < (1u << 20)) return 1;

    LinuxAbi abi(sysroot);
    uint64_t entry = 0, sp = 0;
    if (!abi.load(LinuxArch::kRiscv64, path, argc, argv, nullptr, ram, ram_bytes, 0, entry, sp)) return 1;

    abi::VmRegs regs{};
    regs.pc = entry;
    regs.x[2] = sp;              // sp
    regs.supervisor = 1;         // VS-mode: ECALL traps directly to HS-mode (kVmExitVmmcall)
    regs.sstatus = 1ull << 13;   // FS = Initial (enable F/D floating-point instructions)
    if (vm.call(vm.ring(), abi::kVmSetRegs, &regs, 0) != 0) return fputs("vrtl: H-extension rejected RISC-V Linux state\n", stderr), 1;

    abi::VmRun run{};
    for (;;) {
        const int32_t rc = vm.call(vm.ring(), abi::kVmRun, &run, 0);
        run.flags = 0;
        if (rc != 0) return fprintf(stderr, "vrtl: RISC-V VM run error %d\n", rc), 1;
        if (run.exit.reason == abi::kVmExitIntr) continue;
        if (run.exit.reason == abi::kVmExitVmmcall) {
            const int64_t ret = abi.syscall_generic(run.a[7], run.a[0], run.a[1], run.a[2], run.a[3], run.a[4], run.a[5]);
            if (abi.stopped()) return abi.exit_code();
            run.a[0] = static_cast<uint64_t>(ret);
            run.flags = abi::kVmRunGprs | (abi.take_code_dirty() ? abi::kVmRunFlush : 0u);
            continue;
        }
        fprintf(stderr, "vrtl: RISC-V VM exited reason=%u pc=0x%llx cause=0x%llx tval=0x%llx\n", run.exit.reason,
                static_cast<unsigned long long>(run.pc), static_cast<unsigned long long>(run.exit.cause),
                static_cast<unsigned long long>(run.exit.tval));
        return 1;
    }
}

} // namespace

extern "C" int main(int argc, char** argv) {
    signal(SIGPIPE, SIG_IGN);
    constexpr unsigned long kMinMib = 16, kMaxMib = (riscv::Machine::kPorts > riscv::Machine::kRam ? riscv::Machine::kPorts - riscv::Machine::kRam : uint64_t{1} << 40) >> 20, kMaxHarts = 64;
    const char *kernel = nullptr, *append = "", *initrd = nullptr;
    GuestSpec spec;
    Program program;
    unsigned long mib = 128, harts = 1;
    const char *name = nullptr, *value = nullptr;
    for (int got; (got = next_option(argc, argv, kOptions, name, value, kProgramOptions)) != 0;) {
        if (got < 0) return 2;
        auto is = [&name](const char* option) { return !strcmp(name, option); };
        if (is("help")) return usage(stdout);
        if (is("kernel")) kernel = value;
        else if (is("memory") && parse_number(name, value, kMinMib, kMaxMib, mib)) program.mib = mib;
        else if (is("append")) append = value;
        else if (is("initrd")) initrd = value;
        else if (program.parse(name, value) || spec.parse(name, value) || (is("smp") && parse_number(name, value, 1, kMaxHarts, harts))) continue;
        else return bad_option(name, value), 2;
    }
    if (kernel ? optind != argc : optind >= argc && !program.boot) return usage(stderr);
    if (!spec.net.valid()) return fputs("vrtl: the options of the network do not fit together\n", stderr), 2;

    Vm vm;
    if (!kernel) {
        if (program.boot || LinuxAbi::probe_elf(argv[optind]) != LinuxArch::kRiscv64) {
            Console console;
            return program.run(vm, console, spec, argc - optind, argv + optind);
        }
        if (!vm.create(static_cast<uint64_t>(mib) << 20, false, 0)) return 1;
        return run_linux_riscv(vm, argv[optind], argc - optind, argv + optind, program.sysroot);
    }
    Console console;
    Image image, ramdisk;
    if (!image.read(kernel) || (initrd && !ramdisk.read(initrd)) || !vm.create(static_cast<uint64_t>(mib) << 20, false, riscv::Machine::kRam)) return 1;
    Devices devices(riscv::Machine::kPciMemory, riscv::Machine::kPciIrq);
    if (!spec.add(vm, devices, static_cast<uint32_t>(harts))) return 1;
    VirtioConsole* vcon = nullptr;
    if (spec.virtio_console) {
        vcon = new VirtioConsole(vm, console);
        if (!devices.add(vcon)) return 1;
    }
    riscv::Machine machine(vm, console, devices.pci, static_cast<uint32_t>(harts));
    if (vcon) machine.set_virtio_console(vcon);
    if (!machine.load(image, ramdisk, append)) return 1;
    console.open();
    const Stop stop = machine.run();
    fprintf(stderr, "\r\nvrtl: guest %s\r\n", stop_name(stop));
    console.close();
    exit(stop == Stop::kError ? 1 : 0); // the threads of the devices still run
}
