// AMD-Vi event consumption and per-requester fault accounting.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include <cassert>
#include <cstring>

#include "../hal/common/x86_iommu.h"

int main() {
    using Iommu = hal::x86::AmdIommu;
    static uint64_t regs[2][0x4000 / 8];
    static uint32_t events[2][Iommu::kEvtRingBytes / 4];
    Iommu iommu{};
    iommu.ready = true;
    iommu.unit_count = 2;
    for (unsigned i = 0; i < 2; ++i) {
        auto& u = iommu.units[i];
        u.mmio = reinterpret_cast<uintptr_t>(regs[i]);
        u.evt_log = reinterpret_cast<uint8_t*>(events[i]);
        u.active = true;
        u.seg = i;
    }
    auto queue = [](unsigned unit, uint16_t bdf, uint32_t info, uint64_t addr) {
        auto& tail = regs[unit][Iommu::kRegEvtTail / 8];
        auto* event = events[unit] + tail / 4;
        event[0] = 0xabcd0000u | bdf;
        event[1] = info;
        event[2] = static_cast<uint32_t>(addr);
        event[3] = static_cast<uint32_t>(addr >> 32);
        tail = (tail + 16) % Iommu::kEvtRingBytes;
    };

    // Cross the end of the ring, ignoring an unrelated event.
    iommu.units[0].evt_head = regs[0][Iommu::kRegEvtTail / 8] = Iommu::kEvtRingBytes - 16;
    queue(0, 0x200, 0x20100000, 0x1000);
    queue(0, 0x406, 0x10000000, 0x2000);
    queue(0, 0x200, 0x20300001, 0x123456789abcdef0ull);
    queue(1, 0x200, 0x20200002, 0x3000);
    iommu.poll_events();
    iommu.poll_events(); // A second status read must not recount events.
    const auto& log = iommu.fault_log;
    const auto& nic = log.sources[0];
    assert(regs[0][Iommu::kRegEvtHead / 8] == 32 && regs[1][Iommu::kRegEvtHead / 8] == 16);
    assert(iommu.faults == 3 && nic.count == 2 && nic.segment == 0 && nic.bdf == 0x200);
    assert(nic.info == 0x20300001 && nic.address == 0x123456789abcdef0ull);
    assert(log.sources[1].count == 1 && log.sources[1].segment == 1 && log.sources[1].address == 0x3000);

    // BDF zero is valid. A full log still updates existing rows and the global summary.
    for (unsigned i = 0; i < 7; ++i) queue(0, i, 0x20100000, 0);
    iommu.poll_events();
    assert(log.sources[2].bdf == 0 && log.sources[2].count == 1);
    assert(log.untracked == 1 && iommu.last_fault_bdf == 6);
    queue(0, 0x200, 0x20100000, 0x4000);
    iommu.poll_events();
    assert(log.untracked == 1 && nic.count == 3 && nic.address == 0x4000);
    assert(iommu.faults == 11 && iommu.last_fault_bdf == 0x200 && iommu.last_fault_addr == 0x4000);
}
