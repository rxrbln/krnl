// Host target of the JIT compilations of the software GPU and vrtl
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "abi/vdso.h"
#include "codegen/jit.h"
#include "codegen/target.h"

#include <memory>

namespace gpu {

// A new target for each compilation (a reused one keeps state), null without a JIT backend for the host
inline std::unique_ptr<Target> jit_host_target() {
    const char* name = hostTarget();
    std::unique_ptr<Target> T(name ? targetByName(name) : nullptr);
    if (!T) return T;
    enableHostExts(*T, false);
#if defined(__i386__)
    // rivr's enableHostExts currently probes CPUID only on x86_64; enable
    // cmov + SSE2/SSSE3/SSE4.1 on 32-bit x86 hosts (e.g. Atom Z530) too.
    uint32_t id = 0;
    __asm__ volatile(
        "pushfl\n\t"
        "pushfl\n\t"
        "xorl $0x200000, (%%esp)\n\t"
        "popfl\n\t"
        "pushfl\n\t"
        "popl %0\n\t"
        "xorl (%%esp), %0\n\t"
        "popfl\n\t"
        : "=&r"(id) :: "cc", "memory");
    if (id & 0x200000u) {
        uint32_t max_leaf = 0, ebx = 0, ecx = 0, edx = 0;
        __asm__ volatile("cpuid" : "=a"(max_leaf), "=b"(ebx), "=c"(ecx), "=d"(edx) : "a"(0u), "c"(0u));
        if (max_leaf >= 1u) {
            uint32_t eax = 1u;
            __asm__ volatile("cpuid" : "+a"(eax), "=b"(ebx), "=c"(ecx), "=d"(edx) : "c"(0u));
            if (edx & (1u << 15)) T->enableExt({"cmov"});
            // krnl enables CR4.OSFXSR whenever FXSR (24) + SSE (25) are present.
            if ((edx & (1u << 24)) && (edx & (1u << 25))) {
                if (ecx & (1u << 19)) T->enableExt({"sse4.1"});
                else if (ecx & (1u << 9)) T->enableExt({"ssse3"});
                else if (edx & (1u << 26)) T->enableExt({"sse2"});
                else T->enableExt({"sse"});
            }
        }
    }
#elif defined(__riscv) && __riscv_xlen == 64 && !defined(__linux__)
    const uint32_t cpu = abi::vdso_cpu_features(); // Linux: riscv_hwprobe in enableHostExts
    if (cpu & abi::kCpuZba) T->enableExt({"zba"});
    if (cpu & abi::kCpuZbb) T->enableExt({"zbb"});
    if (cpu & abi::kCpuZbs) T->enableExt({"zbs"});
    if (cpu & abi::kCpuZicond) T->enableExt({"zicond"});
#elif defined(_ARCH_PWR7) && !defined(__linux__) // the CPU programs are built for (Linux: AT_HWCAP), AltiVec and VSX aside
    for (const char* ext : {"fsqrt", "fprnd", "isel", "fpcvt", "ldbrx", "popcntd"}) T->enableExt({ext});
#endif
    return T;
}

} // namespace gpu
