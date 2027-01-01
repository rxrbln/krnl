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
#if defined(__riscv) && __riscv_xlen == 64 && !defined(__linux__)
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
