// GMA 500 graphics memory table: the stolen memory at its start, as Linux sets it up instead of trusting the BIOS
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Documentation: Linux 7.1 drivers/gpu/drm/gma500 gtt.c, gem.c (psb_gem_mm_init), psb_drv.h

#pragma once

#include "drivers/intel-common/display_i915.h"

namespace fb::poulsbo {

constexpr uint16_t kPciGmchCtrl = 0x50;              // dword with GMCH_CTRL (0x52) in the upper half
constexpr uint32_t kGmchEnabled = 0x4u << 16;
constexpr uint16_t kPciStolenBase = 0x5C;            // BSM

// The BIOS puts the table right behind the stolen memory, with one page between them. 0: no believable answer
inline uint32_t stolen_pages(uint32_t base, uint32_t pgetbl) {
    const uint32_t table = pgetbl & ~0xFFFu;
    if (!base || (base & 0xFFFu) || table <= base + 4096u) return 0;
    const uint32_t pages = (table - base - 4096u) >> 12;
    return pages >= 16u && pages <= (256u << 20 >> 12) ? pages : 0;
}

// Entries that were wrong and are corrected now
template <class Read, class Write>
uint32_t map_stolen(Read rd, Write wr, uint32_t base, uint32_t pages) {
    uint32_t fixed = 0;
    for (uint32_t i = 0; i < pages; ++i) {
        const uint32_t want = (base + i * 4096u) | intel_disp::kGttPteValid;
        if ((rd(i) & (0xFFFFF000u | intel_disp::kGttPteValid)) == want) continue;
        wr(i, want);
        ++fixed;
    }
    return fixed;
}

} // namespace fb::poulsbo
