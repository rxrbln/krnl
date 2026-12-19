// PowerVR Rogue (BXE-4-32, JH7110) GPU MMU page-table layout and helpers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// DDK 1.19 Rogue GPU MMU: 40-bit device virtual addresses, three levels with
// 4 KiB data pages.  Page catalogue entries are 4 bytes (1024 entries), page
// directory and page table entries are 8 bytes (512 entries each).  Layout
// and protection bits follow rgxmmuinit.c / rgxmmudefs_km.h.

#pragma once

#include <stdint.h>

namespace pvr::rogue::mmu {

constexpr uint32_t kPageShift = 12u;
constexpr uint32_t kPageSize = 1u << kPageShift;
constexpr uint64_t kPageMask = ((uint64_t{1} << 40) - 1u) & ~uint64_t{kPageSize - 1u};

constexpr uint32_t kPcEntries = 1024u;
constexpr uint32_t kPdEntries = 512u;
constexpr uint32_t kPtEntries = 512u;
constexpr uint32_t kPcBytes = kPcEntries * 4u;
constexpr uint32_t kPdBytes = kPdEntries * 8u;
constexpr uint32_t kPtBytes = kPtEntries * 8u;

constexpr uint32_t kPcValid = 0x1u;
constexpr uint32_t kPcPending = 0x2u;
constexpr uint32_t kPcPdBaseMask = 0xFFFFFFF0u;
constexpr uint32_t kPcPdBaseShift = 4u;

constexpr uint64_t kPdValid = 1ULL << 0;
constexpr uint64_t kPdPending = 1ULL << 40;
constexpr uint64_t kPdPageSize4K = 0ULL << 1;
constexpr uint64_t kPdPtBaseMask = kPageMask;

constexpr uint64_t kPteValid = 1ULL << 0;
constexpr uint64_t kPteReadOnly = 1ULL << 1;
constexpr uint64_t kPteCacheCoherent = 1ULL << 2;
constexpr uint64_t kPteSlcBypass = 1ULL << 3;
constexpr uint64_t kPtePmSrc = 1ULL << 4;
constexpr uint64_t kPtePending = 1ULL << 5;
constexpr uint64_t kPtePmProtect = 1ULL << 62;
constexpr uint64_t kPtePageMask = kPageMask;

// 40-bit virtual address indices.
inline uint32_t pc_index(uint64_t va) {
    return static_cast<uint32_t>((va >> 30) & (kPcEntries - 1u));
}

inline uint32_t pd_index(uint64_t va) {
    return static_cast<uint32_t>((va >> 21) & (kPdEntries - 1u));
}

inline uint32_t pt_index(uint64_t va) {
    return static_cast<uint32_t>((va >> 12) & (kPtEntries - 1u));
}

// The 4-byte PC entry stores PA bits 39..12 in bits 31..4.
inline uint32_t pc_entry(uint64_t pd_pa) {
    return (static_cast<uint32_t>((pd_pa >> 12) << kPcPdBaseShift) & kPcPdBaseMask) |
           kPcValid;
}

// The 8-byte PDE stores PA bits 39..12 of the PT base, with a 4 KiB page size.
inline uint64_t pd_entry(uint64_t pt_pa) {
    return (pt_pa & kPdPtBaseMask) | kPdPageSize4K | kPdValid;
}

// The 8-byte PTE stores PA bits 39..12 plus the protection/control flags.
inline uint64_t pte_entry(uint64_t page_pa, uint64_t flags = 0) {
    return (page_pa & kPtePageMask) | (flags & ~kPtePageMask) | kPteValid;
}

} // namespace pvr::rogue::mmu
