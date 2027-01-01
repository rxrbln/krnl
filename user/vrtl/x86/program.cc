// vrtl: x86 programs (DOS, Windows, Linux), by the CPU's virtualization on a PC, or translated on any host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "program.h"

#include "dos.h"
#include "linux_user.h"
#include "machine.h"
#include "options.h"
#include "snapshot.h"
#include "term_screen.h"
#include "vga_screen.h"
#include "win.h"
#include "window.h"

#include "libc/fcntl.h"
#include "libc/getopt.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"

#include <string>
#include <string_view>

namespace vrtl {

const option kProgramOptions[] = {
    {"no-virt", no_argument, nullptr, 0},
    {"jit", no_argument, nullptr, 0},
    {"no-jit", no_argument, nullptr, 0},
    {"jit-stats", no_argument, nullptr, 0},
    {"no-gameport", no_argument, nullptr, 0},
    {"screen", required_argument, nullptr, 0},
    {"filter", required_argument, nullptr, 0},
    {"floppy", required_argument, nullptr, 'f'},
    {"boot", no_argument, nullptr, 0},
    {"load-state", required_argument, nullptr, 0},
    {"save-state", required_argument, nullptr, 0},
    {"ems", required_argument, nullptr, 0},
    {"dpmi", required_argument, nullptr, 0},
    {"drive", required_argument, nullptr, 'D'},
    {"cdrom", required_argument, nullptr, 0},
    {"cycles", required_argument, nullptr, 0},
    {"mhz", required_argument, nullptr, 0},
    {"sysroot", required_argument, nullptr, 'L'},
    {"env", required_argument, nullptr, 0},
    {"cwd", required_argument, nullptr, 0},
    {nullptr, 0, nullptr, 0},
};

const char* const kProgramUsage =
    "x86 programs:\n"
    "  -f, --floppy FILE[,ro]          attach a floppy image (A:/B:)\n"
    "      --boot                      boot MBR/floppy from attached --disk / --floppy\n"
    "      --no-virt                   run x86 code in vrtl's own CPU, also where the host could virtualize (e.g. for unreal mode)\n"
    "      --no-jit                    interpret x86 code, do not translate it\n"
    "      --jit-stats                 print the counts of the translation at the end\n"
    "      --load-state FILE           restore VM/DOS snapshot before running\n"
    "      --save-state FILE           save VM/DOS snapshot on exit\n"
    "      --screen auto|window|term|none   auto shows graphics and text-mode menus on the GPU (or terminal\n"
    "                                  fallback); term draws all text modes on the terminal\n"
    "      --filter SPEC               post-processing upscaling filter: none|nearest|linear|sharp|epx|scanlines|\n"
    "                                  crt|trinitron|slotmask|lcd|cas|bicubic|mono|amber|green|FILE.glsl|FILE.comp|\n"
    "                                  FILE.spv (optional +compute/+fragment and :p0,p1,p2,p3)\n"
    "      --no-gameport               leave DOS joystick port disconnected\n"
    "      --ems MIB                   expanded memory (8), 0: none\n"
    "      --dpmi auto|on|off          DPMI 1.0 host (auto)\n"
    "  -D, --drive LETTER=DIR[,ro]     map an extra DOS drive letter\n"
    "      --env NAME[=VALUE]          a variable in the environment of the DOS or Windows program; NAME alone removes it,\n"
    "                                  - all of them\n"
    "      --cwd DIR                   the directory where it starts, on one of its drives\n"
    "      --cdrom ISO_CUE_OR_DIR      mount an ISO/CUE image or directory for DOS or Windows\n"
    "      --cycles N                  throttle DOS CPU to N instructions/ms (0: full speed)\n"
    "      --mhz N                     throttle DOS CPU to roughly N MHz (0: full speed)\n";

namespace {

bool load_filter(const char* path, std::vector<uint8_t>& bytes) {
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return false;
    const off_t sz = lseek(fd, 0, SEEK_END);
    if (sz <= 0 || sz > (1 << 20)) { close(fd); return false; }
    lseek(fd, 0, SEEK_SET);
    bytes.resize(static_cast<size_t>(sz));
    size_t got = 0;
    while (got < bytes.size()) {
        const ssize_t n = read(fd, bytes.data() + got, bytes.size() - got);
        if (n <= 0) break;
        got += static_cast<size_t>(n);
    }
    close(fd);
    return got == bytes.size();
}

// LETTER=DIR and the ,ro and ,cd after it
bool parse_drive(const char* spec, char& letter, std::string& path, bool& ro, bool& cd) {
    if (!spec[0] || spec[1] != '=' || !spec[2]) return bad_option("drive", spec), false;
    letter = spec[0] >= 'a' && spec[0] <= 'z' ? static_cast<char>(spec[0] - 'a' + 'A') : spec[0];
    path = spec + 2, ro = cd = false;
    for (;; path.resize(path.size() - 3)) {
        const std::string_view end = path.size() > 3 ? std::string_view(path).substr(path.size() - 3) : std::string_view();
        if (end == ",ro") ro = true;
        else if (end == ",cd") cd = true;
        else return true;
    }
}

int ended(const char* kind, Stop stop, int exit_code) {
    if (stop == Stop::kPowerOff) return exit_code;
    fprintf(stderr, "\r\nvrtl: %s %s\r\n", kind, stop_name(stop));
    return 1;
}

} // namespace

Program::Program() {
    media::FilterSpec filter{};
    if (media::resolve_env_filter(filter, load_filter, "VRTL_FILTER")) Window::set_default_filter(filter);
}

bool Program::parse(const char* name, const char* value) {
    auto is = [&name](const char* option) { return !strcmp(name, option); };
    auto in = [&value](std::initializer_list<const char*> values) {
        for (const char* v : values)
            if (!strcmp(value, v)) return true;
        return false;
    };
    if (is("sysroot")) return sysroot = value, true;
    if (is("env")) return env.push_back(value), value[0] && (value[0] != '=' || strchr(value + 1, '=')); // "=C:" is a name of Windows
    if (is("cwd")) return ::access(cwd = value, X_OK) == 0;
    if (is("load-state")) return load_state = value, true;
    if (is("save-state")) return save_state = value, true;
    if (is("floppy")) return floppies.push_back(value), true;
    if (is("drive")) return drives.push_back(value), true;
    if (is("cdrom")) return cdroms.push_back(value), true;
    if (is("boot")) return boot = true;
    if (is("no-virt")) return software = true;
    if (is("jit-stats")) return jit_stats = true;
    if (parse_switch(name, "gameport", gameport) || parse_switch(name, "jit", jit)) return true;
    if (is("dpmi")) return dpmi = value[0] == 'a' ? 0 : value[1] == 'n' ? 1 : -1, in({"auto", "on", "off"});
    if (is("screen")) {
        window = value[0] != 'n', window_text = value[0] == 'w', term = value[0] == 't';
        return in({"auto", "window", "term", "none"});
    }
    if (is("filter")) {
        media::FilterSpec filter{};
        return media::parse_filter_spec(value, filter, load_filter) && (Window::set_default_filter(filter), true);
    }
    return (is("ems") && parse_number(name, value, 0, Ems::kMostMib, ems)) || (is("cycles") && parse_number(name, value, 0, 10'000'000, cycles)) ||
           (is("mhz") && parse_number(name, value, 0, 1000, mhz));
}

int Program::run(Vm& vm, Console& console, const GuestSpec& spec, int argc, char* const* argv) {
    const LinuxArch arch = boot ? LinuxArch::kNone : LinuxAbi::probe_elf(argv[0]);
    if (arch == LinuxArch::kX86_64 || arch == LinuxArch::kI386) return run_linux(vm, console, arch == LinuxArch::kX86_64, argc, argv);
    if (arch != LinuxArch::kNone) return fprintf(stderr, "vrtl: %s: an ELF program of another architecture\n", argv[0]), 1;
    if (!boot && (Win::is_pe32(argv[0]) || Win::is_ne16(argv[0]))) return run_windows(vm, console, spec.has_sound(), argc, argv);
    return run_dos(vm, console, spec, argc, argv);
}

Stop Program::run_machine(Machine& machine) {
    const uint64_t t0 = now_ns();
    const Stop stop = machine.run();
    if (jit_stats) {
        const Jit::Counts c = machine.cpu(0).interpreter().jit().counts();
        fprintf(stderr, "\r\nvrtl: jit=%s translated=%u failed=%u entered=%llu elapsed_us=%llu\r\n", jit ? "on" : "off", c.translated, c.failed,
                static_cast<unsigned long long>(c.entered), static_cast<unsigned long long>((now_ns() - t0) / 1000u));
    }
    return stop;
}

int Program::run_linux(Vm& vm, Console& console, bool long_mode, int argc, char* const* argv) {
    uint64_t bytes = static_cast<uint64_t>(mib ? mib : 128ul) << 20;
#if defined(__x86_64__)
    abi::VmCaps caps{};
    if (!software && long_mode && jit && Vm::query(caps) && (caps.caps & abi::kVmCapLong64)) {
        if (!vm.create(bytes, false, 0)) return 1;
        return LinuxUser::run_hw(vm, argv[0], argc, argv, nullptr, sysroot);
    }
#endif
#if defined(__linux__)
    if (long_mode && sizeof(uintptr_t) == 8) bytes = 4096;
#else
    (void)long_mode;
#endif
    if (!vm.create_software(bytes, true)) return 1;
    PciBus none;
    LinuxUser linux_user(vm, sysroot);
    Machine machine(vm, console, none, &linux_user);
    machine.translate(jit);
    if (!linux_user.start(machine, argv[0], argc, argv)) return 1;
    const Stop stop = run_machine(machine);
    return ended("program", stop, linux_user.exit_code());
}

// Those that child processes get, too; drives, variables and directory are given to each one anew.
std::vector<std::string> Program::own_options(char* const* argv) const {
    std::vector<const char*> anew = drives;
    anew.insert(anew.end(), env.begin(), env.end());
    if (cwd) anew.push_back(cwd);
    std::vector<std::string> out;
    for (char* const* a = argv - optind; a != argv; ++a) {
        const size_t size = strlen(*a) + 1u;
        const char* value = nullptr;
        for (const char* v : anew)
            if (reinterpret_cast<uintptr_t>(v) - reinterpret_cast<uintptr_t>(*a) < size) value = v;
        if (!value) out.push_back(*a);
        else if (value == *a) out.pop_back(); // the option before it
    }
    if (out.size() > 1u && out.back() == "--") out.pop_back();
    return out;
}

int Program::run_windows(Vm& vm, Console& console, bool sound, int argc, char* const* argv) {
    abi::VmCaps caps{};
    const bool has_hw = !software && Vm::query(caps) && caps.backend != abi::kVmBackendNone &&
                        (caps.caps & (abi::kVmCapProtected32 | abi::kVmCapUser32));
    const bool hw_user32 = has_hw && !(caps.caps & abi::kVmCapProtected32);
    const uint64_t bytes = static_cast<uint64_t>(mib ? mib : hw_user32 ? 96ul : 128ul) << 20;
    if (!(has_hw ? vm.create(bytes, hw_user32, 0) : vm.create_software(bytes, true))) return 1;
    PciBus none;
    Win win(vm, console, window, sound);
    for (const char* drive : drives) {
        char letter = 0;
        std::string path;
        bool ro = false, cd = false;
        if (!parse_drive(drive, letter, path, ro, cd)) return 2;
        win.add_drive(letter, path.c_str(), cd, ro);
    }
    for (size_t i = 0; i < cdroms.size() && 'D' + i <= 'Z'; ++i) win.add_drive(static_cast<char>('D' + i), cdroms[i], true, true);
    win.launcher(own_options(argv), env, cwd);
    Machine machine(vm, console, none, &win);
    machine.translate(jit);
    if (!win.start(machine, argv[0], argc, argv, static_cast<uint32_t>(tsc_max_mhz))) return 1;
    const Stop stop = run_machine(machine);
    return ended("win32 program", stop, win.exit_code());
}

int Program::run_dos(Vm& vm, Console& console, const GuestSpec& spec, int argc, char* const* argv) {
    // Default DOS RAM to 32 MiB (plenty for DOS/DPMI and keeps 32-bit multi-context JIT chaining active).
    abi::VmCaps caps{};
    // A 64-bit kernel without VT-x and SVM has only 32-bit ring 3: no real mode
    const bool translated = software || !Vm::query(caps) || caps.backend == abi::kVmBackendNone || !(caps.caps & (abi::kVmCapRealMode | abi::kVmCapProtected32));
    const bool extended = translated || (caps.caps & (abi::kVmCapProtected32 | abi::kVmCapUser32));
    const uint64_t dos_bytes = extended ? static_cast<uint64_t>(mib ? mib : 32ul) << 20 : kRealMemory;
    if (!(translated ? vm.create_software(dos_bytes, true) : vm.create(dos_bytes, true))) return 1;
    PciBus none;
    Dos dos(vm, console);
    for (const char* disk : spec.disks)
        if (!dos.add_disk(disk)) return 1;
    for (const char* flp : floppies)
        if (!dos.add_floppy(flp)) return 1;
    const bool auto_mode = window && !window_text && !term;
    const bool auto_gpu = auto_mode && Window::possible(vm.ring());
    const char* title = boot ? "vrtl PC" : argv[0];
    VgaScreen graphics(vm.ring(), title, window_text, auto_gpu);
    TermScreen text(console, auto_mode && !auto_gpu);
    Screens screen((term || (auto_mode && !auto_gpu)) ? &text : nullptr, &graphics);
    Machine machine(vm, console, none, &dos, window ? &screen : nullptr);
    if (!gameport) machine.disable_gameport();
    for (size_t i = 0; i < dos.disk_count() && i < 2; ++i) {
        uint64_t bytes = 0;
        bool ro = false;
        const int fd = dos.disk_fd(i, bytes, ro);
        if (fd >= 0) machine.ide().attach_disk(static_cast<int>(i), fd, bytes, false, ro);
    }
    for (size_t i = 0; i < dos.floppy_count() && i < 2; ++i) {
        uint64_t bytes = 0;
        bool ro = false;
        const int fd = dos.floppy_fd(i, bytes, ro);
        if (fd >= 0) machine.fdc().attach_floppy(static_cast<int>(i), fd, bytes, ro);
    }
    machine.translate(jit);
    if (cycles || mhz) machine.set_cycles(static_cast<uint32_t>(cycles ? cycles : mhz * 400ul));
    if (const uint32_t sm = spec.isa_sound_mask(true); sm && Sb16::available()) machine.add_sound(sm);
    dos.set_ems(static_cast<uint32_t>(ems));
    dos.set_dpmi(dpmi);
    for (const char* drive : drives) {
        char letter = 0;
        std::string path;
        bool ro = false, cd = false;
        if (!parse_drive(drive, letter, path, ro, cd)) return 2;
        if (!dos.add_drive(letter, path.c_str(), ro)) return 1;
    }
    for (const char* cd : cdroms)
        if (!dos.add_cdrom(cd)) return 1;
    dos.launcher(env, cwd);
    console.open();
    if (boot) {
        if (!dos.boot_disk(machine, dos.floppy_count() ? 0x00 : 0x80)) return 1;
    } else {
        if (!dos.start(machine, argv[0], argc - 1, argv + 1)) return 1;
    }
    if (load_state && !load_snapshot(machine, load_state)) return 1;
    const Stop stop = run_machine(machine);
    if (save_state) (void)save_snapshot(machine, save_state);
    if (stop != Stop::kPowerOff) console.flush();
    return ended("program", stop, dos.exit_code());
}

} // namespace vrtl
