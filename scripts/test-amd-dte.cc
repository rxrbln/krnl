// AMD-Vi mode-zero device table permissions.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cassert>
#include <cstring>

#include "../hal/common/x86_iommu.h"

int main() {
    using Iommu = hal::x86::AmdIommu;
    alignas(4096) static uint64_t table[Iommu::kDevTabBytes / 8];
    Iommu iommu{};
    iommu.devtab = reinterpret_cast<uint8_t*>(table);
    constexpr uint16_t bdf = 0x0200;
    const auto* entry = table + 4 * bdf;

    // Both entries need V and TV. Only passthrough grants DMA reads and writes.
    constexpr uint64_t valid = 3;
    constexpr uint64_t read_write = (1ULL << 61) | (1ULL << 62);
    iommu.set_dte_passthrough(bdf);
    assert(entry[0] == (valid | read_write));
    iommu.ready = true;
    iommu.detach_device(bdf);
    assert(entry[0] == (valid | read_write));

    auto& domain = iommu.domains[0];
    domain.used = true;
    domain.id = 1;
    assert(iommu.attach_device(domain.id, bdf));
    iommu.detach_device(bdf);
    assert(!iommu.is_device_attached(bdf));
    assert(entry[0] == valid);
    iommu.detach_device(bdf); // a second detach must never reopen a blocked entry
    assert(entry[0] == valid);
}
