// vrtl: virtual IA-64 PAL/SAL firmware, ACPI tables, and ia64-vpc handoff
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/vm.h"
#include "pci.h"
#include "vm.h"

#include <stdint.h>

namespace vrtl::ia64 {

class Firmware {
public:
    static constexpr uint64_t kHandoffAddr  = 0x00000000000FF000ULL;
    static constexpr uint64_t kHandoffMagic = 0x4D41523436414951ULL; // "QIA64RAM"
    static constexpr uint64_t kPalStubAddr  = 0x00000000000FE000ULL;
    static constexpr uint64_t kSalStubAddr  = 0x00000000000FE040ULL;
    static constexpr uint64_t kSalTableAddr = 0x00000000000FE200ULL;
    static constexpr uint64_t kAcpiBaseAddr = 0x00000000000FC000ULL;

    // Writes PAL/SAL hypercall stubs, ia64-vpc handoff block, SAL System Table, and ACPI tables into guest RAM.
    static bool install(Vm& vm, uint32_t cpus, uint64_t uart_base, uint32_t uart_irq,
                        uint64_t iosapic_base, uint64_t lsapic_base, uint64_t ecam_base,
                        uint64_t counter_hz);

    // Handle PAL static call (r28=idx, r29..r31=args -> r8=status, r9..r11=outs). Returns true if guest should halt (PAL_HALT_LIGHT).
    static bool handle_pal(abi::VmRun& run, uint32_t vcpu_id, uint64_t counter_hz);

    // Handle SAL call (r32=idx, r33..r39=args -> r8=status, r9..r11=outs).
    static void handle_sal(abi::VmRun& run, PciBus& pci, uint64_t counter_hz);
};

} // namespace vrtl::ia64
