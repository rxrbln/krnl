// Finds virtio-mmio devices in the slots of QEMU's virt machines
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hal/hal.h"

namespace hal {

struct VirtioSlots {
    static constexpr uint32_t kNet = 1, kBlk = 2; // device IDs
    static constexpr uint32_t kMagic = 0x74726976u;

    PhysAddr first; // 0 without slots
    uint32_t count, stride, irq; // the interrupt of the first, the next slots follow

    // `read32` reads a register at a physical address.
    template <typename Read> PhysAddr find(uint32_t id, Read read32) const {
        for (uint32_t i = 0; first && i < count; ++i) {
            const PhysAddr at = first + PhysAddr{i} * stride;
            if (read32(at) == kMagic && read32(at + 8) == id) return at;
        }
        return 0;
    }
    uint32_t irq_of(PhysAddr device) const { return device ? irq + static_cast<uint32_t>((device - first) / stride) : 0; }
};

} // namespace hal
