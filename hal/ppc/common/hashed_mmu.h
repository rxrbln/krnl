// Hashed page table of the 32-bit PowerPC machines with one CPU: segment IDs, and RAM beyond the direct map
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hal/hal.h"

namespace hal::ppc {

// The segment ID of a program: steps of the golden ratio in 2^18, the groups for 2 GiB of RAM, spread programs that are
// large and use the same addresses over the page table. Those of the kernel's 16 segments are above.
constexpr uint32_t kMaxAspaces = 0x7FFFFFu, kKernVsidBase = 0x800000u;
constexpr uint32_t vsid_of(AspaceId aspace) { return aspace * 0x278DBu & kMaxAspaces; }

// Two kernel pages that each show one page of RAM, through entries of the hashed page table that stay: the first for
// the HAL's own copies, the second for the kernel (HalOps::high_page).
struct PageWindow {
    static constexpr uint32_t kVirt = 0xE0000000u; // in no BAT
    static constexpr uint32_t kPages = 2;
    uint32_t* entries[kPages]{};

    // In the new page table
    template <typename GroupFn, typename TagFn>
    void init(GroupFn pte_group, TagFn pte_tag) {
        constexpr uint32_t vsid = kKernVsidBase + (kVirt >> 28);
        for (uint32_t i = 0; i < kPages; ++i) {
            entries[i] = pte_group(vsid, kVirt + i * 4096u, false);
            while (entries[i][0] != 0) entries[i] += 2;
            entries[i][1] = kRam;
            entries[i][0] = pte_tag(vsid, kVirt + i * 4096u, false);
        }
        asm volatile("sync" ::: "memory");
    }

    uintptr_t map(PhysAddr pa, uint32_t page) const {
        const uint32_t at = static_cast<uint32_t>(pa), entry = (at & ~0xFFFu) | kRam, va = kVirt + page * 4096u;
        if (entries[page][1] != entry) {
            entries[page][1] = entry;
            asm volatile("sync; tlbie %0; sync; isync" : : "r"(va) : "memory");
        }
        return va + (at & 0xFFFu);
    }

private:
    static constexpr uint32_t kRam = 0x180u; // referenced, changed, cached, PP = 0: supervisor only
};

} // namespace hal::ppc
