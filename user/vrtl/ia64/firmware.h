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
    static constexpr uint64_t kAcpiBaseAddr   = 0x00000000000FC000ULL; // 4 KiB: RSDP/XSDT/MADT/SPCR/MCFG
    static constexpr uint64_t kEfiSystabAddr  = 0x00000000000FD000ULL; // 256 B: EFI_SYSTEM_TABLE + ConfigTable[2]
    static constexpr uint64_t kEfiMemmapAddr  = 0x00000000000FD100ULL; // 768 B: EFI_MEMORY_DESCRIPTOR[]
    static constexpr uint64_t kBootParamAddr  = 0x00000000000FD400ULL; // 256 B: Linux/ia64 ia64_boot_param (r28)
    static constexpr uint64_t kCmdlineAddr    = 0x00000000000FD800ULL; // 2 KiB: NUL-terminated kernel cmdline
    static constexpr uint64_t kPalStubAddr    = 0x00000000000FE000ULL; // PAL_PROC hypercall stub
    static constexpr uint64_t kSalStubAddr    = 0x00000000000FE040ULL; // SAL_PROC hypercall stub
    static constexpr uint64_t kSalTableAddr   = 0x00000000000FE200ULL; // SAL System Table ("SST_")
    static constexpr uint64_t kHandoffAddr    = 0x00000000000FF000ULL; // ia64-vpc QIA64RAM handoff block
    static constexpr uint64_t kHandoffMagic   = 0x4D41523436414951ULL; // "QIA64RAM"

    // Writes PAL/SAL hypercall stubs, ia64-vpc handoff block, SAL System Table, ACPI 2.0 tables,
    // EFI System Table + EFI memory map, cmdline, and Linux/ia64 ia64_boot_param into guest RAM.
    static bool install(Vm& vm, uint32_t cpus, uint64_t uart_base, uint32_t uart_irq,
                        uint64_t iosapic_base, uint64_t lsapic_base, uint64_t ecam_base,
                        uint64_t pci_mmio_base, uint64_t pci_io_base, uint64_t counter_hz,
                        const char* cmdline, uint64_t initrd_start, uint64_t initrd_size);

    // Handle PAL static call (r28=idx, r29..r31=args -> r8=status, r9..r11=outs). Returns true if guest should halt (PAL_HALT_LIGHT).
    static bool handle_pal(abi::VmRun& run, uint32_t vcpu_id, uint64_t counter_hz);

    // Handle SAL call (r32=idx, r33..r39=args -> r8=status, r9..r11=outs).
    static void handle_sal(abi::VmRun& run, PciBus& pci, uint64_t counter_hz);
};

} // namespace vrtl::ia64
