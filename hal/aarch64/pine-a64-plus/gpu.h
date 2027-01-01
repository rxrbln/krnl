// Allwinner A64 GPU clock and bus reset setup
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "../direct_map.h"

#include "abi/endian.h"
#include <stdint.h>

namespace pine {

inline bool enable_mali_clock(uint64_t (*now)(), uint64_t ticks_per_ms) {
    auto* const ccu = reinterpret_cast<volatile uint32_t*>(aarch64::kDirectBase + 0x01c20000);
    auto read = [ccu](unsigned reg) { return abi::le32_to_cpu(ccu[reg]); };
    auto write = [ccu](unsigned reg, uint32_t value) { ccu[reg] = abi::cpu_to_le32(value); };
    constexpr uint32_t kEnabled = 1u << 31, kLocked = 1u << 28, kBusGpu = 1u << 20;
    constexpr uint32_t kIntegerMode = 1u << 24;
    constexpr unsigned kPllGpu = 0x038 / 4, kBusGate = 0x064 / 4;
    constexpr unsigned kGpuClock = 0x1a0 / 4, kBusReset = 0x2c4 / 4;

    // Hold the module in reset while setting its clock to the A64 device tree's 432 MHz OPP.
    write(kBusReset, read(kBusReset) & ~kBusGpu);
    write(kGpuClock, 0);
    write(kPllGpu, kEnabled | kIntegerMode | ((18u - 1u) << 8)); // 24 MHz, N=18, M=1
    const uint64_t start = now();
    while (!(read(kPllGpu) & kLocked)) {
        if (now() - start >= ticks_per_ms * 10u) {
            write(kPllGpu, 0);
            return false;
        }
    }
    write(kBusGate, read(kBusGate) | kBusGpu);
    write(kGpuClock, kEnabled); // Divide PLL_GPU by one.
    write(kBusReset, read(kBusReset) | kBusGpu);
    asm volatile("dsb sy" ::: "memory");
    return true;
}

} // namespace pine
