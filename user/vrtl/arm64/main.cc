// vrtl: runs AArch64 kernels and programs (EL2), and x86 programs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "devices.h"
#include "machine.h"
#include "options.h"
#include "../linux_abi.h"
#include "../x86/program.h"
#include "../x86/virtio_gpu.h"

#include "hw/arm_el2.h"
#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"

using namespace vrtl;

namespace {

int usage(FILE* to) {
    fputs("usage: vrtl [OPTIONS] --kernel FILE\n"
          "       vrtl [OPTIONS] PROGRAM [ARGS]\n"
          "Runs an AArch64 Linux image or ELF kernel (EL2), a Linux AArch64 user ELF (EL2) or an x86 program.\n"
          "Ctrl-A x ends it.\n"
          "  -m, --memory MIB\n"
          "  -L, --sysroot DIR               sysroot prefix for dynamically linked Linux ELFs\n"
          "  -k, --kernel FILE\n"
          "  -a, --append ARGS               the command line of the kernel\n"
          "  -i, --initrd FILE\n"
          "      --smp CPUS                      up to 8 where the host has a GICv2\n"
          "  -d, --disk FILE[,ro]            an image or block device: a VirtIO disk or INT 13h hard disk\n"
          "      --share NAME=DIRECTORY[,ro]    by virtio-fs\n"
          "      --9p NAME=DIRECTORY[,ro]       by 9P\n"
          "      --net none|user|bridge=INTERFACE\n"
          "      --mac ADDRESS\n"
          "  -p, --publish [ADDRESS:]PORT:GUEST-PORT[/udp]\n"
          "      --vsock on|[ADDRESS:]PORT:GUEST-PORT\n"
          "      --sound SPEC                auto|none|all or comma-separated: virtio,sb16,gus,adlib,mpu401,speaker\n"
          "  -h, --help\n",
          to);
    fputs(kProgramUsage, to);
    return to == stdout ? 0 : 2;
}

constexpr option kOptions[] = {
    {"memory", required_argument, nullptr, 'm'},
      {"help", no_argument, nullptr, 'h'},        {"kernel", required_argument, nullptr, 'k'},
    {"append", required_argument, nullptr, 'a'}, {"initrd", required_argument, nullptr, 'i'}, {"smp", required_argument, nullptr, 0},
    {"disk", required_argument, nullptr, 'd'},   {"share", required_argument, nullptr, 0},    {"9p", required_argument, nullptr, 0},
    {"net", required_argument, nullptr, 0},      {"mac", required_argument, nullptr, 0},      {"dns", required_argument, nullptr, 0},      {"publish", required_argument, nullptr, 'p'},
    {"vsock", required_argument, nullptr, 0},    {"sound", required_argument, nullptr, 0},    {"console", required_argument, nullptr, 0},

    {nullptr, 0, nullptr, 0},
};

// Runs a Linux AArch64 user-space ELF natively in EL0 under the krnl EL2 hardware VM.
int run_linux_arm64(Vm& vm, const char* path, int argc, char* const* argv, const char* sysroot) {
    // Top 2 MiB is mapped EL1-only (AP=00): ARMv8 treats EL0-writable (AP=01) pages as implicitly PXN at EL1.
    constexpr uint64_t kReserved = 2u << 20;
    const uint64_t ram_bytes = vm.ram_size() & ~(kReserved - 1u);
    uint8_t* const ram = vm.ram_at(0, ram_bytes);
    if (!ram || ram_bytes < (8u << 20)) return 1;

    LinuxAbi abi(sysroot);
    uint64_t entry = 0, sp = 0;
    if (!abi.load(LinuxArch::kAArch64, path, argc, argv, nullptr, ram, ram_bytes, kReserved, entry, sp)) return 1;

    // Top 2 MiB (EL1-only): Stage-1 L1 table (4K), L2 table (4K), VBAR_EL1 vector table (4K), EL1 stack (4K).
    const uint64_t top = ram_bytes - kReserved;
    const uint64_t l1_gpa = top, l2_gpa = top + 4096u, vbar_gpa = top + 8192u, sp_el1_top = top + 16384u;
    memset(ram + top, 0, 16384u);

    auto* l1 = reinterpret_cast<uint64_t*>(ram + l1_gpa);
    auto* l2 = reinterpret_cast<uint64_t*>(ram + l2_gpa);
    const uint64_t top_gib = top >> 30;
    const uint64_t l1_count = top_gib + 1u > 4u ? (top_gib + 1u < 512u ? top_gib + 1u : 512u) : 4u;
    for (uint64_t i = 0; i < l1_count; ++i) l1[i] = (i == top_gib) ? (l2_gpa | 0x3ull) : ((i << 30) | 0x741ull);
    const uint64_t gib_base = top_gib << 30;
    for (uint64_t j = 0; j < 512u; ++j) {
        const uint64_t addr = gib_base + (j << 21);
        l2[j] = addr | (addr >= top ? 0x701ull : 0x741ull); // 0x701 = EL1 RWX, 0x741 = EL0+EL1 RW
    }

    // Current-EL sync vectors trap immediately (hvc #2) instead of looping; lower-EL AArch64 sync (0x400) bridges SVC -> HVC #0.
    static constexpr uint32_t kEl1Trap = 0xD4000042u; // hvc #2
    memcpy(ram + vbar_gpa + 0x000u, &kEl1Trap, sizeof(kEl1Trap));
    memcpy(ram + vbar_gpa + 0x200u, &kEl1Trap, sizeof(kEl1Trap));
    static constexpr uint32_t kSyncStub[] = {
        0xF81F0FE7u, // str x7, [sp, #-16]!
        0xD5385207u, // mrs x7, esr_el1
        0xD35AFCE7u, // lsr x7, x7, #26
        0xF10054FFu, // cmp x7, #0x15 (EC = SVC64)
        0x540000A1u, // b.ne +20 (hvc #1)
        0xAA0803E7u, // mov x7, x8
        0xD4000002u, // hvc #0
        0xF84107E7u, // ldr x7, [sp], #16
        0xD69F03E0u, // eret
        0xD4000022u, // hvc #1
    };
    memcpy(ram + vbar_gpa + 0x400u, kSyncStub, sizeof(kSyncStub));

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
    flush_icache(vbar_gpa, vbar_gpa + 4096u);

    abi::VmRegs regs{};
    regs.pc = entry;
    regs.sp_el0 = sp;
    regs.sp_el1 = sp_el1_top;
    regs.pstate = hw::arm::kSpsrEl0t;
    regs.cpacr_el1 = 3u << 20; // enable FP/ASIMD in EL0 & EL1
    regs.cntkctl_el1 = 3u;     // allow EL0 virtual/physical counter reads
    regs.mair_el1 = 0xFFull;   // Attr0 = Normal Inner/Outer WB RW-Allocate
    regs.tcr_el1 = 25u | (1u << 8) | (1u << 10) | (3u << 12) | (1u << 23); // T0SZ=25 (39-bit L1), WB/IS, 4K, EPD1=1
    regs.ttbr0_el1 = l1_gpa;
    regs.sctlr_el1 = KRNL_SCTLR_EL1 | 1u | (1u << 2) | (1u << 12) | (1u << 14) | (1u << 15) | (1u << 26); // M|C|I|DZE|UCT|UCI
    regs.vbar_el1 = vbar_gpa;
    if (vm.call(vm.ring(), abi::kVmSetRegs, &regs, 0) != 0) return fputs("vrtl: EL2 rejected AArch64 Linux state\n", stderr), 1;

    abi::VmRun run{};
    for (;;) {
        const int32_t rc = vm.call(vm.ring(), abi::kVmRun, &run, 0);
        run.flags = 0;
        if (rc != 0) return fprintf(stderr, "vrtl: EL2 VM run error %d\n", rc), 1;
        if (run.exit.reason == abi::kVmExitIntr) continue;
        if (run.exit.reason == abi::kVmExitVmmcall) {
            if ((run.exit.esr & 0xFFFFu) != 0u) {
                abi::VmRegs f{};
                vm.call(vm.ring(), abi::kVmGetRegs, &f, 0);
                fprintf(stderr, "vrtl: AArch64 EL0 fault esr=0x%llx far=0x%llx elr=0x%llx\n",
                        static_cast<unsigned long long>(f.esr_el1), static_cast<unsigned long long>(f.far_el1),
                        static_cast<unsigned long long>(f.elr_el1));
                return 1;
            }
            const int64_t ret = abi.syscall_generic(run.x[7], run.x[0], run.x[1], run.x[2], run.x[3], run.x[4], run.x[5]);
            if (abi.stopped()) return abi.exit_code();
            flush_dirty();
            run.x[0] = static_cast<uint64_t>(ret);
            run.flags = abi::kVmRunGprs;
            continue;
        }
        fprintf(stderr, "vrtl: AArch64 EL2 VM exited reason=%u pc=0x%llx esr=0x%llx far=0x%llx\n", run.exit.reason,
                static_cast<unsigned long long>(run.pc), static_cast<unsigned long long>(run.exit.esr),
                static_cast<unsigned long long>(run.exit.far));
        return 1;
    }
}

} // namespace

extern "C" int main(int argc, char** argv) {
    signal(SIGPIPE, SIG_IGN);
    constexpr unsigned long kMinKernelMib = 16, kMinDosMib = 2;
    abi::VmCaps caps{};
    // RAM is above all devices: up to the last address a guest has
    const unsigned long max_mib = Vm::query(caps) && caps.max_gpa > arm64::Machine::kRam + (kMinKernelMib << 20)
                                      ? static_cast<unsigned long>((caps.max_gpa - arm64::Machine::kRam) >> 20)
                                      : 1024;
    const char *kernel = nullptr, *append = "", *initrd = nullptr;
    const unsigned long max_cpus = arm64::Machine::max_cpus(caps) ? arm64::Machine::max_cpus(caps) : 1;
    GuestSpec spec;
    Program program;
    unsigned long mib = 128, cpus = 1;
    const char *name = nullptr, *value = nullptr;
    for (int got; (got = next_option(argc, argv, kOptions, name, value, kProgramOptions)) != 0;) {
        if (got < 0) return 2;
        auto is = [&name](const char* option) { return !strcmp(name, option); };
        if (is("help")) return usage(stdout);
        if (is("kernel")) kernel = value;
        else if (is("append")) append = value;
        else if (is("initrd")) initrd = value;
        else if (is("memory") && parse_number(name, value, kMinDosMib, max_mib, mib)) program.mib = mib;
        else if (program.parse(name, value) || spec.parse(name, value) || (is("smp") && parse_number(name, value, 1, max_cpus, cpus))) continue;
        else return bad_option(name, value), 2;
    }
    if (kernel ? optind != argc : optind >= argc && !program.boot) return usage(stderr);
    if (!spec.net.valid()) return fputs("vrtl: the options of the network do not fit together\n", stderr), 2;

    Vm vm;
    Console console;
    if (!kernel) {
        if (program.boot || LinuxAbi::probe_elf(argv[optind]) != LinuxArch::kAArch64) return program.run(vm, console, spec, argc - optind, argv + optind);
        if (!vm.create(static_cast<uint64_t>(mib) << 20, false, 0)) return 1;
        return run_linux_arm64(vm, argv[optind], argc - optind, argv + optind, program.sysroot);
    }
    if (mib < kMinKernelMib) return bad_option("memory", "too small"), 2;
    Image image, ramdisk;
    if (!image.read(kernel) || (initrd && !ramdisk.read(initrd)) || !vm.create(static_cast<uint64_t>(mib) << 20, false, arm64::Machine::kRam)) return 1;
    Devices devices(arm64::Machine::kPciMemory, arm64::Machine::kPciIrq);
    if (!spec.add(vm, devices, static_cast<uint32_t>(cpus))) return 1;
    if (spec.virtio_console && !devices.add_console(vm, console)) return 1;
    VirtioGpu* gpu = nullptr;
    VirtioInput* input = nullptr;
    if (program.window && VirtioGpu::possible(vm)) {
        gpu = new VirtioGpu(vm, kernel);
        input = new VirtioInput(vm);
        if (!devices.add(gpu) || !devices.add(input)) return 1;
    }
    arm64::Machine machine(vm, console, devices.pci, static_cast<uint32_t>(cpus));
    if (gpu && input) gpu->connect(machine, *input);
    if (!machine.load(image, ramdisk, append)) return 1;
    console.open();
    const Stop stop = machine.run();
    fprintf(stderr, "\r\nvrtl: guest %s\r\n", stop_name(stop));
    console.close();
    exit(stop == Stop::kError ? 1 : 0); // the threads of the devices still run
}
