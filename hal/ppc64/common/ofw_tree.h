// Device tree of the Open Firmware that started the kernel, both byte orders
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "../../common/ofw_claim.h"

extern "C" void hal_ofw_call(uint32_t* args); // ofw_call.S
extern "C" char _kernel_start[];

namespace hal::ppc64 {

// Flattens the tree into memory claimed from the firmware and keeps it at `at`, the end of the kernel image. To be called
// before the kernel takes over vectors and MMU.
inline hal::ofw::ClaimedTree ofw_tree(uint64_t at) {
    const auto call = [](uint32_t* args) { // its cells are big endian
        const uint32_t cells = 3 + args[1] + args[2];
        for (uint32_t i = 0; i < cells; ++i) args[i] = abi::cpu_to_be32(args[i]);
        hal_ofw_call(args);
        for (uint32_t i = 0; i < cells; ++i) args[i] = abi::be32_to_cpu(args[i]);
    };
    const hal::ofw::ClaimRange range{0x4000u, 0xfffff000u, reinterpret_cast<uint64_t>(_kernel_start), at};
    const hal::ofw::ClaimedTree tree = hal::ofw::flatten_claimed<uint32_t>(call, at, range);
    if (tree.size && tree.base != at) memmove(reinterpret_cast<void*>(at), reinterpret_cast<const void*>(uintptr_t{tree.base}), tree.size);
    return tree;
}

} // namespace hal::ppc64
