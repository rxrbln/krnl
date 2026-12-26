// vrtl: runs DOS programs, Linux and krnl in virtual machines of the kernel (VM86, AMD SVM, Intel VT-x)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "container.h"
#include "devices.h"
#include "dos.h"
#include "linux_user.h"
#include "machine.h"
#include "options.h"
#include "virtio_9p.h"
#include "virtio_fs.h"
#include "virtio_gpu.h"
#include "virtio_snd.h"
#include "virtio_vsock.h"
#include "term_screen.h"
#include "vga_screen.h"

#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"

using namespace vrtl;

namespace {

int usage(FILE* to) {
    fputs("usage: vrtl [OPTIONS] --kernel FILE\n"
          "       vrtl [OPTIONS] PROGRAM [ARGS]\n"
          "       vrtl run [OPTIONS] IMAGE [COMMAND [ARGS]]\n"
          "Runs a Linux bzImage or a Multiboot kernel with a serial console, a Linux x86/x86-64 ELF binary,\n"
          "a DOS program whose drive C is the current directory, or a program of a container image (see vrtl run --help).\n"
          "Ctrl-A x ends it.\n"
          "  -m, --memory MIB\n"
          "  -L, --sysroot DIR               sysroot prefix for dynamically linked Linux x86/x86-64 ELFs\n"
          "      --no-jit                    interpret what the CPU cannot run, do not translate it\n"
          "      --software                  run in the software CPU/JIT instead of hardware virtualization (e.g. for unreal mode)\n"
          "      --sound auto|none           auto has a sound card if the host has one\n"
          "  -d, --disk FILE[,ro]            an image or block device: a VirtIO disk of a kernel, a hard disk of INT 13h\n"
          "  -h, --help\n"
          "Kernels:\n"
          "  -k, --kernel FILE\n"
          "  -a, --append ARGS               the command line of the kernel\n"
          "  -i, --initrd FILE\n"
          "      --smp CPUS\n"
          "      --share NAME=DIRECTORY[,ro]    by virtio-fs\n"
          "      --9p NAME=DIRECTORY[,ro]       by 9P\n"
          "      --net none|user|bridge=INTERFACE\n"
          "      --mac ADDRESS\n"
          "      --dns IP                    upstream IPv4 DNS server for user networking\n"
          "  -p, --publish [ADDRESS:]PORT:GUEST-PORT[/udp]\n"
          "      --vsock on|[ADDRESS:]PORT:GUEST-PORT\n"
          "      --screen auto|none          auto has a graphics card with keyboard and mouse if the host has a display\n"
          "DOS programs:\n"
          "      --screen auto|window|term|none   auto shows graphics and text-mode menus on the GPU (or terminal\n"
          "                                  fallback); term draws all text modes on the terminal\n"
          "      --ems MIB                   expanded memory (8), 0: none\n"
          "      --dpmi auto|on|off          DPMI 0.9 host (auto)\n"
          "  -D, --drive LETTER=DIR[,ro]     map an extra DOS drive letter\n"
          "      --cdrom ISO_OR_DIR          mount a CD-ROM image or directory with MSCDEX\n"
          "      --cycles N                  throttle DOS CPU to N instructions/ms (0: full speed)\n"
          "      --mhz N                     throttle DOS CPU to roughly N MHz (0: full speed)\n",
          to);
    return to == stdout ? 0 : 2;
}

constexpr option kOptions[] = {
    {"memory", required_argument, nullptr, 'm'}, {"jit", no_argument, nullptr, 0},           {"no-jit", no_argument, nullptr, 0},       {"software", no_argument, nullptr, 0},       {"help", no_argument, nullptr, 'h'},
    {"kernel", required_argument, nullptr, 'k'}, {"append", required_argument, nullptr, 'a'}, {"initrd", required_argument, nullptr, 'i'}, {"smp", required_argument, nullptr, 0},
    {"disk", required_argument, nullptr, 'd'},   {"share", required_argument, nullptr, 0},   {"9p", required_argument, nullptr, 0},     {"net", required_argument, nullptr, 0},
    {"mac", required_argument, nullptr, 0},      {"dns", required_argument, nullptr, 0},    {"publish", required_argument, nullptr, 'p'}, {"vsock", required_argument, nullptr, 0},  {"screen", required_argument, nullptr, 0},
    {"sound", required_argument, nullptr, 0},
    {"ems", required_argument, nullptr, 0},
    {"dpmi", required_argument, nullptr, 0},
    {"drive", required_argument, nullptr, 'D'},
    {"cdrom", required_argument, nullptr, 0},
    {"cycles", required_argument, nullptr, 0},
    {"mhz", required_argument, nullptr, 0},
    {"sysroot", required_argument, nullptr, 'L'},
    {nullptr, 0, nullptr, 0},
};

} // namespace

extern "C" int main(int argc, char** argv) {
    signal(SIGPIPE, SIG_IGN);
    if (argc > 1 && !strcmp(argv[1], "run")) return run_container(argc - 1, argv + 1);
    const char *kernel = nullptr, *append = "", *initrd = nullptr, *sysroot = nullptr;
    GuestSpec spec;
    bool window = true, window_text = false, term = false, jit = true, software = false, custom_mib = false;
    unsigned long mib = 128, cpus = 1, ems = 8, cycles = 0, mhz = 0;
    int dpmi_mode = 0;
    std::vector<const char*> drives, cdroms;
    constexpr unsigned long kMinMib = 2;
    const char *name = nullptr, *value = nullptr;
    for (int got; (got = next_option(argc, argv, kOptions, name, value)) != 0;) {
        if (got < 0) return 2;
        auto is = [&name](const char* option) { return !strcmp(name, option); };
        if (is("help")) return usage(stdout);
        if (is("kernel")) kernel = value;
        else if (is("append")) append = value;
        else if (is("initrd")) initrd = value;
        else if (is("sysroot")) sysroot = value;
        else if (is("software")) software = true;
        else if (is("drive")) drives.push_back(value);
        else if (is("cdrom")) cdroms.push_back(value);
        else if (is("dpmi") && (!strcmp(value, "auto") || !strcmp(value, "on") || !strcmp(value, "off"))) dpmi_mode = value[0] == 'a' ? 0 : value[1] == 'n' ? 1 : -1;
        else if (parse_switch(name, "jit", jit) || spec.parse(name, value)) continue;
        else if (is("screen") && (!strcmp(value, "auto") || !strcmp(value, "window") || !strcmp(value, "term") || !strcmp(value, "none"))) window = value[0] != 'n', window_text = value[0] == 'w', term = value[0] == 't';
        else if (is("memory") && parse_number(name, value, kMinMib, kMaxMib, mib)) custom_mib = true;
        else if ((is("smp") && parse_number(name, value, 1, kMaxCpus, cpus)) || (is("ems") && parse_number(name, value, 0, Ems::kMostMib, ems)) ||
                 (is("cycles") && parse_number(name, value, 0, 10'000'000, cycles)) || (is("mhz") && parse_number(name, value, 0, 1000, mhz))) continue;
        else return bad_option(name, value), 2;
    }
    if ((kernel == nullptr) == (optind == argc)) return usage(stderr);
    if (!spec.net.valid()) return fputs("vrtl: the options of the network do not fit together\n", stderr), 2;

    Vm vm;
    Console console;
    if (!kernel) {
        const LinuxArch elf_arch = LinuxAbi::probe_elf(argv[optind]);
        if (elf_arch == LinuxArch::kX86_64 || elf_arch == LinuxArch::kI386) {
            abi::VmCaps caps{};
            if (elf_arch == LinuxArch::kX86_64 && jit && Vm::query(caps) && (caps.caps & abi::kVmCapLong64)) {
                if (!vm.create(static_cast<uint64_t>(mib) << 20, false, 0)) return 1;
                return LinuxUser::run_hw(vm, argv[optind], argc - optind, argv + optind, nullptr, sysroot);
            }
#if defined(__linux__)
            const uint64_t vm_bytes = (elf_arch == LinuxArch::kX86_64 && sizeof(uintptr_t) == 8) ? 4096ull : (static_cast<uint64_t>(mib) << 20);
#else
            const uint64_t vm_bytes = static_cast<uint64_t>(mib) << 20;
#endif
            if (!vm.create_software(vm_bytes, true)) return 1;
            PciBus none;
            LinuxUser linux_user(vm, sysroot);
            Machine machine(vm, console, none, &linux_user);
            machine.translate(jit);
            if (!linux_user.start(machine, argv[optind], argc - optind, argv + optind)) return 1;
            const Machine::Stop stop = machine.run();
            if (stop == Machine::Stop::kPowerOff) return linux_user.exit_code();
            fprintf(stderr, "vrtl: program %s\n", Machine::stop_name(stop));
            return 1;
        }
        // Default DOS RAM to 32 MiB (plenty for DOS/DPMI and keeps 32-bit multi-context JIT chaining active).
        const unsigned long dos_mib = custom_mib ? mib : 32ul;
        abi::VmCaps caps{};
        const bool extended = software || !Vm::query(caps) || caps.backend == abi::kVmBackendNone || (caps.caps & (abi::kVmCapProtected32 | abi::kVmCapUser32));
        const uint64_t dos_bytes = extended ? static_cast<uint64_t>(dos_mib) << 20 : kRealMemory;
        if (!(software ? vm.create_software(dos_bytes, true) : vm.create(dos_bytes, true))) return 1;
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
        if (cycles || mhz) machine.set_cycles(static_cast<uint32_t>(cycles ? cycles : mhz * 400ul));
        if (spec.sound && Sb16::available()) machine.add_sound();
        dos.set_ems(static_cast<uint32_t>(ems));
        dos.set_dpmi(dpmi_mode);
        for (const char* drv : drives) {
            if (!drv[0] || drv[1] != '=' || !drv[2]) return bad_option("drive", drv), 2;
            std::string path(drv + 2);
            bool ro = false;
            if (path.size() > 3 && path.compare(path.size() - 3, 3, ",ro") == 0) path.resize(path.size() - 3), ro = true;
            if (!dos.add_drive(drv[0], path.c_str(), ro)) return 1;
        }
        for (const char* cd : cdroms)
            if (!dos.add_cdrom(cd)) return 1;
        console.open();
        if (!dos.start(machine, argv[optind], argc - optind - 1, argv + optind + 1)) return 1;
        const Machine::Stop stop = machine.run();
        if (stop == Machine::Stop::kPowerOff) return dos.exit_code();
        console.flush();
        fprintf(stderr, "\r\nvrtl: program %s\r\n", Machine::stop_name(stop));
        return 1;
    }
    Image image, ramdisk;
    if (!image.read(kernel) || (initrd && !ramdisk.read(initrd)) || !vm.create(static_cast<uint64_t>(mib) << 20)) return 1;
    if (!can_run_kernel(vm, static_cast<uint32_t>(cpus)) || !load_kernel(vm, image, ramdisk, append)) return 1;
    Devices devices;
    VirtioInput* input = nullptr;
    if (!spec.add(vm, devices, static_cast<uint32_t>(cpus))) return 1;
    VirtioGpu* gpu = nullptr;
    if (window && VirtioGpu::possible(vm)) {
        gpu = new VirtioGpu(vm, kernel), input = new VirtioInput(vm);
        if (!devices.add(gpu) || !devices.add(input)) return 1;
    }
    Machine machine(vm, console, devices.pci);
    if (gpu) gpu->connect(machine, *input);
    if (!machine.set_cpus(static_cast<uint32_t>(cpus))) return 1;
    console.open();
    machine.translate(jit);
    const Machine::Stop stop = machine.run();
    fprintf(stderr, "\r\nvrtl: guest %s\r\n", Machine::stop_name(stop));
    console.close();
    exit(stop == Machine::Stop::kError ? 1 : 0); // the threads of the devices still run
}
