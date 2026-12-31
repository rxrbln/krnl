// vrtl: x86 programs (DOS, Windows, Linux), by the CPU's virtualization on a PC, or translated on any host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "console.h"
#include "devices.h"
#include "jit.h"
#include "libc/getopt.h"
#include "stop.h"
#include "vm.h"

#include <vector>

namespace vrtl {

#if defined(__x86_64__) || defined(__i386__)
constexpr bool kPcHost = true;
#else
constexpr bool kPcHost = false;
#endif

extern const option kProgramOptions[];
extern const char* const kProgramUsage;

class Machine;

struct Program {
    std::vector<const char*> drives, cdroms, floppies, env;
    const char *cwd = nullptr, *sysroot = nullptr, *load_state = nullptr, *save_state = nullptr;
    unsigned long mib = 0, ems = 8, cycles = 0, mhz = 0, tsc_max_mhz = 0; // 0 MiB: what suits the kind of program
    int dpmi = 0;
    bool window = true, window_text = false, term = false, gameport = true, boot = false;
    bool jit = kHaveJit, jit_stats = false, software = !kPcHost;

    Program(); // with the filter of the environment
    bool parse(const char* option, const char* value); // false if it is another option or a wrong value
    int run(Vm& vm, Console& console, const GuestSpec& spec, int argc, char* const* argv); // argv[0] is the program

private:
    std::vector<std::string> own_options(char* const* argv) const;
    Stop run_machine(Machine& machine);
    int run_linux(Vm& vm, Console& console, bool long_mode, int argc, char* const* argv);
    int run_windows(Vm& vm, Console& console, bool sound, int argc, char* const* argv);
    int run_dos(Vm& vm, Console& console, const GuestSpec& spec, int argc, char* const* argv);
};

} // namespace vrtl
