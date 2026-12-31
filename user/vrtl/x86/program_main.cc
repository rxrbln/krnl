// vrtl on hosts without a machine of their own (riscv/, arm64/, ...): x86 programs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "options.h"
#include "program.h"

#include "libc/signal.h"
#include "libc/stdio.h"
#include "libc/string.h"

using namespace vrtl;

namespace {

int usage(FILE* to) {
    fputs("usage: vrtl [OPTIONS] PROGRAM [ARGS]\n"
          "Runs a DOS program whose drive C is the current directory, a Win32 PE32 executable or a Linux x86/x86-64 ELF binary.\n"
          "Ctrl-A x ends it.\n"
          "  -m, --memory MIB\n"
          "  -L, --sysroot DIR               sysroot prefix for dynamically linked Linux ELFs\n"
          "  -d, --disk FILE[,ro]            a hard disk of INT 13h\n"
          "      --sound SPEC                auto|none|all or comma-separated: virtio,sb16,gus,adlib,mpu401,speaker\n"
          "  -h, --help\n",
          to);
    fputs(kProgramUsage, to);
    return to == stdout ? 0 : 2;
}

constexpr option kOptions[] = {
    {"memory", required_argument, nullptr, 'm'}, {"disk", required_argument, nullptr, 'd'}, {"sound", required_argument, nullptr, 0},
    {"help", no_argument, nullptr, 'h'},         {nullptr, 0, nullptr, 0},
};

} // namespace

extern "C" int main(int argc, char** argv) {
    signal(SIGPIPE, SIG_IGN);
    constexpr unsigned long kMinMib = 2, kMaxMib = sizeof(uintptr_t) == 8 ? 3072 : 1024;
    GuestSpec spec;
    Program program;
    const char *name = nullptr, *value = nullptr;
    for (int got; (got = next_option(argc, argv, kOptions, name, value, kProgramOptions)) != 0;) {
        if (got < 0) return 2;
        if (!strcmp(name, "help")) return usage(stdout);
        if (program.parse(name, value) || spec.parse(name, value) || (!strcmp(name, "memory") && parse_number(name, value, kMinMib, kMaxMib, program.mib))) continue;
        return bad_option(name, value), 2;
    }
    if (optind >= argc && !program.boot) return usage(stderr);
    Vm vm;
    Console console;
    return program.run(vm, console, spec, argc - optind, argv + optind);
}
