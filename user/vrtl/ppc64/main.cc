// vrtl: runs PowerPC 64 sPAPR Linux kernels and Linux PowerPC 64 user-space ELFs via nested PAPR
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "machine.h"
#include "devices.h"
#include "linux_abi.h"
#include "options.h"
#include "virtio_console.h"
#include "vm.h"
#include "../x86/program.h"

#include "abi/endian.h"
#include "hw/ppc_radix.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"

using namespace vrtl;

namespace {

int usage(FILE* to) {
    fputs("usage: vrtl [OPTIONS] --kernel FILE\n"
          "       vrtl [OPTIONS] PROGRAM [ARGS]\n"
          "Runs a PowerPC 64 sPAPR kernel (ELF or flat image) or a Linux PowerPC 64 user ELF via nested PAPR,\n"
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

// Runs a Linux PowerPC 64 user-space ELF (ppc64 big-endian or ppc64le little-endian) in real mode under PAPR nested KVM.
int run_linux_ppc64(Vm& vm, const char* path, int argc, char* const* argv, const char* sysroot) {
    using namespace hw::ppc;
    const uint64_t ram_bytes = vm.ram_size();
    uint8_t* const ram = vm.ram_at(0, ram_bytes);
    if (!ram || ram_bytes < (16u << 20)) return 1;

    LinuxAbi abi(sysroot);
    uint64_t entry = 0, sp = 0;
    if (!abi.load(LinuxArch::kPpc64, path, argc, argv, nullptr, ram, ram_bytes, 0, entry, sp)) return 1;

    // System Call vector at real address 0xC00: bridges Linux `sc` (nr in r0, args in r3..r8, CR0.SO error flag)
    // to hypercall `sc 1` (kVmExitVmmcall carries r3..r12 in VmRun::r[0..9]), preserving r9/r10/SRR0/SRR1 via SPRG0..3.
    static constexpr uint32_t kSyscallStub[] = {
        0x7D3043A6u, // mtsprg0 r9
        0x7D5143A6u, // mtsprg1 r10
        0x7D5A02A6u, // mfsrr0 r10
        0x7D5243A6u, // mtsprg2 r10               (save SRR0 before sc 1 overwrites it)
        0x7D5B02A6u, // mfsrr1 r10
        0x7D5343A6u, // mtsprg3 r10               (save SRR1 before sc 1 overwrites it)
        0x7C090378u, // mr r9, r0
        0x44000022u, // sc 1
        0x7D5242A6u, // mfsprg2 r10
        0x7D5A03A6u, // mtsrr0 r10                (restore SRR0)
        0x7D5342A6u, // mfsprg3 r10
        0x7D5B03A6u, // mtsrr1 r10                (restore SRR1)
        0x7D400026u, // mfcr r10
        0x554A0104u, // rlwinm r10, r10, 0, 4, 2   (clear CR0.SO without modifying CR)
        0x7D4A4B78u, // or r10, r10, r9            (merge CR0.SO error bit returned in r9)
        0x7D480120u, // mtcrf 0x80, r10            (update CR0 only)
        0x7D5142A6u, // mfsprg1 r10
        0x7D3042A6u, // mfsprg0 r9
        0x4C000024u, // rfid
    };
    memcpy(ram + kVecSyscall, kSyscallStub, sizeof(kSyscallStub));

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
    flush_icache(kVecSyscall, kVecSyscall + sizeof(kSyscallStub));

    abi::VmRegs regs{};
    if (vm.call(vm.ring(), abi::kVmGetRegs, &regs, 0) != 0) return fputs("vrtl: cannot read PowerPC VM state\n", stderr), 1;
    constexpr uint64_t kMsrVec = 1ull << 25, kMsrVsx = 1ull << 23;
    regs.nia = entry;
    regs.gpr[1] = sp;
    regs.gpr[2] = abi.ppc_toc(); // ELFv1 OPD TOC pointer (0 for ELFv2)
    regs.gpr[12] = entry;        // ELFv2 global entry point address
    regs.msr = kMsrSf | kMsrVec | kMsrVsx | kMsrMe | kMsrFp | kMsrRi | (abi::is_big_endian() ? 0ull : kMsrLe);
    regs.fscr = (1ull << 2) | (1ull << 8); // DSCR | TAR
    regs.lpcr = abi::is_big_endian() ? 0ull : kLpcrIle;
    if (vm.call(vm.ring(), abi::kVmSetRegs, &regs, 0) != 0) return fputs("vrtl: nested PAPR rejected PowerPC Linux state\n", stderr), 1;

    abi::VmRun run{};
    for (;;) {
        const int32_t rc = vm.call(vm.ring(), abi::kVmRun, &run, 0);
        run.flags = 0;
        if (rc != 0) return fprintf(stderr, "vrtl: PowerPC VM run error %d\n", rc), 1;
        if (run.exit.reason == abi::kVmExitIntr) continue;
        if (run.exit.reason == abi::kVmExitVmmcall) {
            const int64_t ret = abi.syscall_ppc64(run.r[6], run.r[0], run.r[1], run.r[2], run.r[3], run.r[4], run.r[5]);
            if (abi.stopped()) return abi.exit_code();
            flush_dirty();
            const bool err = ret < 0 && ret >= -4095;
            run.r[0] = static_cast<uint64_t>(err ? -ret : ret);
            run.r[6] = err ? 0x10000000ull : 0ull; // CR0.SO
            run.flags = abi::kVmRunGprs;
            continue;
        }
        fprintf(stderr, "vrtl: PowerPC VM exited reason=%u trap=0x%llx nia=0x%llx msr=0x%llx\n", run.exit.reason,
                static_cast<unsigned long long>(run.exit.trap), static_cast<unsigned long long>(run.exit.nia),
                static_cast<unsigned long long>(run.exit.msr));
        return 1;
    }
}

} // namespace

extern "C" int main(int argc, char** argv) {
    signal(SIGPIPE, SIG_IGN);
    constexpr unsigned long kMinMib = 16, kMaxMib = ppc64::Machine::kMaxMib, kMaxCpus = 64;
    const char *kernel = nullptr, *append = "", *initrd = nullptr;
    GuestSpec spec;
    Program program;
    unsigned long mib = 512, cpus = 1; // lazy SHM; default 512 MiB covers user ELFs and Linux kernels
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
        if (program.boot || LinuxAbi::probe_elf(argv[optind]) != LinuxArch::kPpc64) {
            Console console;
            return program.run(vm, console, spec, argc - optind, argv + optind);
        }
        if (!vm.create(static_cast<uint64_t>(mib) << 20, false, 0)) return 1;
        return run_linux_ppc64(vm, argv[optind], argc - optind, argv + optind, program.sysroot);
    }

    Console console;
    Image image, ramdisk;
    if (!image.read(kernel) || (initrd && !ramdisk.read(initrd)) ||
        !vm.create(static_cast<uint64_t>(mib) << 20, false, ppc64::Machine::kRam)) return 1;
    Devices devices(ppc64::Machine::kPciMmio, ppc64::Machine::kPciIrqBase);
    if (!spec.add(vm, devices, static_cast<uint32_t>(cpus))) return 1;
    VirtioConsole* vcon = nullptr;
    if (spec.virtio_console) {
        vcon = new VirtioConsole(vm, console);
        if (!devices.add(vcon)) return 1;
    }
    ppc64::Machine machine(vm, console, devices.pci, static_cast<uint32_t>(cpus));
    if (vcon) machine.set_virtio_console(vcon);
    if (!machine.load(image, ramdisk, append)) return 1;
    console.open();
    const Stop stop = machine.run();
    fprintf(stderr, "\r\nvrtl: guest %s\r\n", stop_name(stop));
    console.close();
    exit(stop == Stop::kError ? 1 : 0); // the threads of the devices still run
}
