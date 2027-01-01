// vrtl: runs AArch64 kernels (EL2) and DOS programs (x86 interpreter + RIR ARM64 JIT)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "devices.h"
#include "machine.h"
#include "options.h"
#include "../linux_abi.h"
#include "../x86/dos.h"
#include "../x86/linux_user.h"
#include "../x86/term_screen.h"
#include "../x86/vga_screen.h"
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
          "Runs an AArch64 Linux image or ELF kernel (EL2), a Linux AArch64 (EL2) or x86/x86-64 (RIR JIT) user ELF,\n"
          "or a DOS program via the x86 interpreter and RIR JIT.\n"
          "Ctrl-A x ends it.\n"
          "  -m, --memory MIB\n"
          "  -L, --sysroot DIR               sysroot prefix for dynamically linked Linux ELFs\n"
          "      --no-jit                    interpret x86 code, do not translate it with RIR\n"
          "      --jit-stats                 print x86 RIR JIT translation counts on exit\n"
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
          "      --screen auto|window|term|none\n"
          "      --ems MIB                   expanded memory for DOS (8), 0: none\n"
          "  -h, --help\n",
          to);
    return to == stdout ? 0 : 2;
}

constexpr option kOptions[] = {
    {"memory", required_argument, nullptr, 'm'}, {"jit", no_argument, nullptr, 0},           {"no-jit", no_argument, nullptr, 0},
    {"jit-stats", no_argument, nullptr, 0},      {"help", no_argument, nullptr, 'h'},        {"kernel", required_argument, nullptr, 'k'},
    {"append", required_argument, nullptr, 'a'}, {"initrd", required_argument, nullptr, 'i'}, {"smp", required_argument, nullptr, 0},
    {"disk", required_argument, nullptr, 'd'},   {"share", required_argument, nullptr, 0},    {"9p", required_argument, nullptr, 0},
    {"net", required_argument, nullptr, 0},      {"mac", required_argument, nullptr, 0},      {"dns", required_argument, nullptr, 0},      {"publish", required_argument, nullptr, 'p'},
    {"vsock", required_argument, nullptr, 0},    {"sound", required_argument, nullptr, 0},    {"console", required_argument, nullptr, 0}, {"screen", required_argument, nullptr, 0},
    {"ems", required_argument, nullptr, 0},      {"sysroot", required_argument, nullptr, 'L'},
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
    const char *kernel = nullptr, *append = "", *initrd = nullptr, *sysroot = nullptr;
    const unsigned long max_cpus = arm64::Machine::max_cpus(caps) ? arm64::Machine::max_cpus(caps) : 1;
    GuestSpec spec;
    bool window = true, window_text = false, term = false, jit = true, jit_stats = false, memory_set = false;
    unsigned long mib = 128, cpus = 1, ems = 8;
    const char *name = nullptr, *value = nullptr;
    for (int got; (got = next_option(argc, argv, kOptions, name, value)) != 0;) {
        if (got < 0) return 2;
        auto is = [&name](const char* option) { return !strcmp(name, option); };
        if (is("help")) return usage(stdout);
        if (is("kernel")) kernel = value;
        else if (is("append")) append = value;
        else if (is("initrd")) initrd = value;
        else if (is("sysroot")) sysroot = value;
        else if (is("jit")) jit = true;
        else if (is("no-jit")) jit = false;
        else if (is("jit-stats")) jit_stats = true;
        else if (is("ems") && parse_number(name, value, 0, 32, ems)) continue;
        else if (is("screen")) {
            if (!strcmp(value, "auto")) window = true, window_text = term = false;
            else if (!strcmp(value, "window")) window = window_text = true, term = false;
            else if (!strcmp(value, "term")) window = term = true, window_text = false;
            else if (!strcmp(value, "none")) window = window_text = term = false;
            else return bad_option(name, value), 2;
        } else if (is("memory") && parse_number(name, value, kMinDosMib, max_mib, mib)) {
            memory_set = true;
        } else if (spec.parse(name, value) || (is("smp") && parse_number(name, value, 1, max_cpus, cpus))) continue;
        else return bad_option(name, value), 2;
    }
    if (kernel ? optind != argc : optind >= argc) return usage(stderr);
    if (!spec.net.valid()) return fputs("vrtl: the options of the network do not fit together\n", stderr), 2;

    Vm vm;
    Console console;
    if (!kernel) {
        const LinuxArch elf_arch = LinuxAbi::probe_elf(argv[optind]);
        if (elf_arch == LinuxArch::kAArch64) {
            if (!vm.create(static_cast<uint64_t>(mib) << 20, false, 0)) return 1;
            return run_linux_arm64(vm, argv[optind], argc - optind, argv + optind, sysroot);
        }
        if (elf_arch == LinuxArch::kX86_64 || elf_arch == LinuxArch::kI386) {
            if (!vm.create_software(static_cast<uint64_t>(mib) << 20, true)) return 1;
            PciBus none;
            LinuxUser linux_user(vm, sysroot);
            Machine machine(vm, console, none, &linux_user);
            machine.translate(jit);
            if (!linux_user.start(machine, argv[optind], argc - optind, argv + optind)) return 1;
            const Stop stop = machine.run();
            if (stop == Stop::kPowerOff) return linux_user.exit_code();
            fprintf(stderr, "vrtl: program %s\n", stop_name(stop));
            return 1;
        }
        const uint64_t bytes = static_cast<uint64_t>(memory_set ? mib : 32) << 20;
        if (!vm.create_software(bytes)) return 1;
        PciBus none;
        Dos dos(vm, console);
        for (const char* disk : spec.disks)
            if (!dos.add_disk(disk)) return 1;
        const bool auto_mode = window && !window_text && !term;
        const bool auto_gpu = auto_mode && Window::possible(vm.ring());
        VgaScreen graphics(vm.ring(), argv[optind], window_text, auto_gpu);
        TermScreen text(console, auto_mode && !auto_gpu);
        Screens screen((term || (auto_mode && !auto_gpu)) ? &text : nullptr, &graphics);
        Machine machine(vm, console, none, &dos, window ? &screen : nullptr);
        machine.translate(jit);
        if (const uint32_t sm = spec.isa_sound_mask(true); sm && Sb16::available()) machine.add_sound(sm);
        dos.set_ems(static_cast<uint32_t>(ems));
        console.open();
        if (!dos.start(machine, argv[optind], argc - optind - 1, argv + optind + 1)) return 1;
        const uint64_t t0 = now_ns();
        const Stop stop = machine.run();
        const uint64_t elapsed_us = (now_ns() - t0) / 1000u;
        if (jit_stats) {
            const Jit::Counts c = machine.cpu(0).interpreter().jit().counts();
            fprintf(stderr, "\r\nvrtl: jit=%s translated=%u failed=%u entered=%llu elapsed_us=%llu\r\n",
                    jit ? "on" : "off", c.translated, c.failed,
                    static_cast<unsigned long long>(c.entered), static_cast<unsigned long long>(elapsed_us));
        }
        if (stop == Stop::kPowerOff) return dos.exit_code();
        console.flush();
        fprintf(stderr, "\r\nvrtl: program %s\r\n", stop_name(stop));
        return 1;
    }
    if (memory_set && mib < kMinKernelMib) return bad_option("memory", "too small"), 2;
    Image image, ramdisk;
    if (!image.read(kernel) || (initrd && !ramdisk.read(initrd)) || !vm.create(static_cast<uint64_t>(mib) << 20, false, arm64::Machine::kRam)) return 1;
    Devices devices(arm64::Machine::kPciMemory, arm64::Machine::kPciIrq);
    if (!spec.add(vm, devices, static_cast<uint32_t>(cpus))) return 1;
    if (spec.virtio_console && !devices.add_console(vm, console)) return 1;
    VirtioGpu* gpu = nullptr;
    VirtioInput* input = nullptr;
    if (window && VirtioGpu::possible(vm)) {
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
