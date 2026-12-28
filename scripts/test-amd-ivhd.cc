// AMD-Vi discovery with several IVHD descriptions per register block.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cassert>
#include <cstring>

#include "../hal/common/x86_iommu.h"

int main() {
    using Iommu = hal::x86::AmdIommu;
    alignas(4096) static uint64_t registers[2][0x4000 / 8];
    alignas(4096) static uint8_t table[Iommu::kDevTabBytes];
    alignas(4096) static uint8_t commands[Iommu::kMaxUnits * Iommu::kCmdRingBytes];
    alignas(4096) static uint8_t events[Iommu::kMaxUnits * Iommu::kEvtRingBytes];
    static uint64_t completions[Iommu::kMaxUnits];

    uint8_t ivrs[48 + 2 * (24 + 40 + 40)]{};
    size_t offset = 48;
    auto append = [&](uint8_t type, unsigned unit) {
        auto* block = ivrs + offset;
        block[0] = type;
        block[2] = type == 0x10 ? 24 : 40;
        block[4] = 2 + unit;
        const uint64_t base = reinterpret_cast<uintptr_t>(registers[unit]);
        std::memcpy(block + 8, &base, sizeof(base));
        offset += block[2];
    };
    for (unsigned unit = 0; unit < 2; ++unit) {
        append(0x10, unit);
        append(0x11, unit);
        append(0x40, unit);
    }

    // Fake MMIO never acknowledges commands. Discovery completes before that timeout.
    Iommu iommu{};
    iommu.init(ivrs, sizeof(ivrs), UINT64_MAX, table, commands, events, completions, nullptr, nullptr);
    assert(iommu.unit_count == 2);
    for (unsigned i = 0; i < 2; ++i) {
        assert(iommu.units[i].mmio == reinterpret_cast<uintptr_t>(registers[i]));
        assert(iommu.units[i].cmd_buf == commands + i * Iommu::kCmdRingBytes);
        assert(iommu.units[i].evt_log == events + i * Iommu::kEvtRingBytes);
    }
}
