// CPU topology widths and IOAPIC destination validation
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define KRNL_HOST_TEST
#include "scripts/fake-kernel.h"

#include "abi/hwreg.h"
#include "hal/common/x86_ioapic.h"

int main() {
    static_assert(sizeof(hal::CpuTopology{}.hw_id) == sizeof(uint64_t));
    hal::AcpiInfo acpi{};
    hal::x86::MsiVectors vectors{};
    hal::x86::IoApic ioapic;
    bool touched = false;
    CHECK(!ioapic.init(acpi, 0x100, vectors,
                       [&](uintptr_t) {
                           touched = true;
                           return static_cast<volatile uint32_t*>(nullptr);
                       },
                       [&](size_t) {
                           touched = true;
                           return static_cast<void*>(nullptr);
                       }));
    CHECK(!touched);
    const char line[] = "cpu=3 hwid=0x8100000200 package=1";
    abi::CpuTopo topo;
    CHECK(abi::parse_cpu_topo(line, sizeof(line) - 1, &topo) && topo.cpu == 3 && topo.hw_id == 0x8100000200u && topo.package == 1);
    return fake::result("CPU topology and IOAPIC");
}
