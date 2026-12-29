// Extended state shared by SVM and VMX.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/vm.h"
#include "hw/x86_regs.h"

namespace hal::x86 {

// Zero disables virtualization. Architectural reset enables only x87.
// XSETBV is intercepted, XGETBV reads the physical XCR0 during guest execution.
struct GuestXsave {
    uint8_t xcr0 = 0;
    uint64_t forbidden() const { return xcr0 ? 0 : hw::kCr4Osxsave; }

    bool set(uint64_t cr4, unsigned cpl, uint64_t ecx, uint64_t eax, uint64_t edx, uint64_t& pending) {
        if (!xcr0 || !(cr4 & hw::kCr4Osxsave)) {
            pending = abi::kVmEventFault | hw::kVecUd;
            return false;
        }
        const uint32_t value = static_cast<uint32_t>(eax);
        // x87 is mandatory and YMM requires SSE. Never pass other host state through.
        if (cpl || static_cast<uint32_t>(ecx) || static_cast<uint32_t>(edx) || (value != 1 && value != 3 && value != 7)) {
            pending = abi::kVmEventFault | abi::kVmEventError | hw::kVecGp;
            return false;
        }
        asm volatile("xsetbv" : : "c"(0u), "a"(value), "d"(0u) : "memory");
        xcr0 = static_cast<uint8_t>(value);
        return true;
    }
};

} // namespace hal::x86
