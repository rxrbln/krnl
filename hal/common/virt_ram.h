// QEMU virt RAM identity mapping for AArch64 and Sv39
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hal/hal.h"

namespace hal::virt {

// Both boards have contiguous RAM starting on a GiB boundary. Split the
// first GiB for the bootstrap mappings and the last for a partial bank.
// Complete intervening GiB spans need only a root descriptor.
struct RamMap {
    alignas(4096) uint64_t first[512], tail[512];

    template<class Block, class Table>
    void extend(uint64_t* root, uintptr_t start, const MemRegion* regions, uint32_t count,
                Block block, Table table) {
        constexpr uintptr_t gib = 1ULL << 30, step = 1ULL << 21;
        uintptr_t end = 0;
        for (uint32_t i = 0; i < count; ++i) {
            const uintptr_t limit = regions[i].base + regions[i].size;
            if (limit > end) end = limit;
        }
        for (uintptr_t pa = start; pa < end;) {
            const size_t slot = pa >> 30;
            if ((pa & (gib - 1)) == 0 && end - pa >= gib) {
                root[slot] = block(pa);
                pa += gib;
                continue;
            }
            uint64_t* entries = slot == (start >> 30) ? first : tail;
            do {
                entries[(pa >> 21) & 511] = block(pa);
                pa += step;
            } while (pa < end && (pa & (gib - 1)) != 0);
            // The ARM bootstrap table is already live when we extend it.
            if (!root[slot]) root[slot] = table(reinterpret_cast<uintptr_t>(entries));
        }
    }
};

} // namespace hal::virt
