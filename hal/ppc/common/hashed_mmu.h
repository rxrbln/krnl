// Hashed page table of the 32-bit PowerPC machines with one CPU: the programs' address spaces, and RAM beyond the
// direct map
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/vdso.h"
#include "hal/hal.h"
#include "../../common/aspace_registry.h"

namespace hal::ppc {

// Segments 1 to 3 are the program's, the devices it maps at their end. PReP has the kernel's RAM in segment 4.
constexpr uint32_t kSegmentSize = 1u << 28, kUserSegments = 3;
constexpr uintptr_t kUserVirtBase = kSegmentSize;
constexpr uintptr_t kApertureEnd = kUserVirtBase + kUserSegments * kSegmentSize;
constexpr size_t kDevAperture = 32u * 1024 * 1024;
constexpr size_t kUserVirtSize = kUserSegments * kSegmentSize - kDevAperture;
static_assert(kUserVirtBase + kUserVirtSize - 4096 == abi::kVdsoClockAddr,
              "programs read the vDSO page at the top of the user window");

// The segment IDs of the programs: steps of the golden ratio in 2^18, the groups for 2 GiB of RAM, spread programs that
// are large and use the same addresses over the page table. Those of the kernel's 16 segments are above.
constexpr uint32_t kVsidMask = 0x7FFFFFu, kKernVsidBase = 0x800000u, kMaxAspaces = kVsidMask / kUserSegments - 1;
constexpr uint32_t vsid_of(AspaceId aspace, uint32_t segment) {
    return (aspace * kUserSegments + segment) * 0x278DBu & kVsidMask;
}
constexpr uint32_t user_vsid(AspaceId aspace, VirtAddr va) { return vsid_of(aspace, static_cast<uint32_t>(va) >> 28); }

struct AspaceRec {
    uint64_t blocks[kUserSegments]{}; // of 4 MiB that have had pages
    uint32_t ptes = 0;
};
inline AspaceRegistry<AspaceRec> g_aspaces;
inline AspaceId g_loaded_aspace = 0xFFFFFFFFu;

// Groups of 8 entries of two words. The table holds the mappings of all address spaces.
constexpr uint32_t kPteValid = 1u << 31, kPteSecond = 1u << 6;
constexpr uint32_t kPtegWords = 16;
inline uint32_t* g_htab = nullptr;
inline uint32_t g_pteg_mask = 0;
inline uint32_t g_ram_end = 0;
inline uint32_t g_wimg_device = 0x28u; // cache-inhibited and guarded; the 601 has no guarded bit

// One group for two pages of RAM, as the architecture recommends: a power of two of at least 64 KiB.
constexpr uint32_t htab_bytes(uint32_t ram_size) {
    uint32_t size = 64u * 1024;
    while (size < ram_size / 128u) size *= 2u;
    return size;
}

// An empty table at `pa` of the direct map, the kernel's segments, and nothing in the TLB
inline void init_htab(uintptr_t direct_map, uint32_t pa, uint32_t bytes, uint32_t ram_size) {
    g_htab = reinterpret_cast<uint32_t*>(direct_map + pa);
    g_pteg_mask = bytes / (kPtegWords * 4u) - 1u;
    g_ram_end = ram_size;
    memset(g_htab, 0, bytes);
    asm volatile("sync; mtsdr1 %0; isync" : : "r"(pa | ((bytes >> 16) - 1u)) : "memory");
    // Ks = 0, Kp = 1
    for (uint32_t sr = 0; sr < 16u; ++sr)
        asm volatile("mtsrin %0, %1" : : "r"((1u << 29) | (kKernVsidBase + sr)), "r"(sr << 28));
    // tlbie clears the whole set an address selects: 128 of them on the 601, 64 on later CPUs. Few have tlbia.
    asm volatile("isync; sync" ::: "memory");
    for (uint32_t set = 0; set < 128u; ++set) asm volatile("tlbie %0" : : "r"(set * 4096u) : "memory");
    asm volatile("sync; isync" ::: "memory");
}

// First word of a page's entry, valid and in the first or second group.
constexpr uint32_t pte_tag(uint32_t vsid, VirtAddr va, bool second) {
    return kPteValid | (vsid << 7) | (second ? kPteSecond : 0u) | ((static_cast<uint32_t>(va) >> 22) & 0x3Fu);
}

inline uint32_t* pte_group(uint32_t vsid, VirtAddr va, bool second) {
    const uint32_t hash = vsid ^ ((static_cast<uint32_t>(va) >> 12) & 0xFFFFu);
    return g_htab + ((second ? ~hash : hash) & g_pteg_mask) * kPtegWords;
}

inline uint32_t* find_pte(uint32_t vsid, VirtAddr va) {
    for (bool second = false;; second = true) {
        uint32_t* g = pte_group(vsid, va, second);
        const uint32_t tag = pte_tag(vsid, va, second);
        for (uint32_t i = 0; i < kPtegWords; i += 2) if (g[i] == tag) return &g[i];
        if (second) return nullptr;
    }
}

// A page that has no entry yet, so none is in the TLB either. False when both groups are full.
inline bool insert_pte(uint32_t vsid, VirtAddr va, uint32_t pte1) {
    for (bool second = false;; second = true) {
        uint32_t* g = pte_group(vsid, va, second);
        for (uint32_t i = 0; i < kPtegWords; i += 2) {
            if (g[i] & kPteValid) continue;
            g[i + 1] = pte1;
            asm volatile("eieio" ::: "memory");
            g[i] = pte_tag(vsid, va, second);
            asm volatile("sync" ::: "memory");
            return true;
        }
        if (second) return false;
    }
}

inline void tlb_invalidate_page(VirtAddr va) {
    asm volatile("sync; tlbie %0; sync; isync" : : "r"(static_cast<uint32_t>(va)) : "memory");
}

inline AspaceId aspace_create() { return g_aspaces.alloc(); }

inline void aspace_destroy(AspaceId aspace) {
    AspaceRec* rec = g_aspaces.get(aspace);
    if (!rec) return;
    // Only the first word is cleared: once it is not valid, a concurrent insert may take the slot.
    for (uint32_t s = 0; s < kUserSegments; ++s) {
        for (uint64_t b = rec->blocks[s]; b && rec->ptes; b &= b - 1u) {
            const uint32_t base =
                kUserVirtBase + s * kSegmentSize + (static_cast<uint32_t>(__builtin_ctzll(b)) << 22);
            for (uint32_t i = 0; i < 1024u && rec->ptes; ++i) {
                uint32_t* pte = find_pte(user_vsid(aspace, base), base + i * 4096u);
                if (!pte) continue;
                *pte = 0;
                --rec->ptes;
            }
        }
    }
    // The ID, and with it the segment IDs, becomes reusable only after the TLB is clean.
    asm volatile("sync" ::: "memory");
    for (uint32_t set = 0; set < 128u; ++set)
        asm volatile("tlbie %0" : : "r"(kUserVirtBase + set * 4096u) : "memory");
    asm volatile("sync; isync" ::: "memory");
    g_aspaces.release(aspace);
}

inline bool aspace_query_page(AspaceId aspace, VirtAddr va, PhysAddr* out_pa, uint32_t* out_flags) {
    if (!g_aspaces.get(aspace)) return false;
    if ((va & 0xFFF) != 0 || va < kUserVirtBase || va >= kApertureEnd) return false;
    const uint32_t* pte = find_pte(user_vsid(aspace, va), va);
    if (!pte) return false;
    if (out_pa) *out_pa = static_cast<PhysAddr>(pte[1] & ~0xFFFu);
    if (out_flags) {
        const uint32_t pp = pte[1] & 3u, wimg = pte[1] & 0x28u;
        uint32_t fl = kMapProtNone;
        if (pp != 0u) {
            fl = kMapRead | kMapExec | (pp == 2u ? kMapWrite : 0u);
            if (wimg != 0u) fl |= kMapDevice;
            if (wimg == 0x20u && g_wimg_device != 0x20u) fl |= kMapWriteCombine;
        }
        *out_flags = fl;
    }
    return true;
}

inline bool aspace_map_page(AspaceId aspace, VirtAddr va, PhysAddr pa, uint32_t flags) {
    AspaceRec* rec = g_aspaces.get(aspace);
    if (!rec) return false;
    if ((va & 0xFFF) != 0 || (pa & 0xFFF) != 0) return false;
    if (va < kUserVirtBase || va >= kApertureEnd) return false;
    if (va >= kUserVirtBase + kUserVirtSize && flags != 0 && !(flags & kMapDevice)) return false;

    const uint32_t vsid = user_vsid(aspace, va);
    uint32_t* pte = find_pte(vsid, va);
    if (flags == 0) {
        if (!pte) return true;
        *pte = 0;
        --rec->ptes;
        tlb_invalidate_page(va);
        return true;
    }

    // Write-combining is cache-inhibited but not guarded: stores may be gathered.
    const uint32_t wimg = !(flags & kMapDevice) ? 0u : (flags & kMapWriteCombine) ? 0x20u : g_wimg_device;
    const uint32_t pp = (flags & kMapProtNone) ? 0u : (flags & kMapWrite) ? 2u : 3u; // with Kp = 1
    const uint32_t pte1 = (static_cast<uint32_t>(pa) & ~0xFFFu) | (1u << 8) | (1u << 7) | wimg | pp;
    if (pte) {
        pte[1] = pte1;
        tlb_invalidate_page(va);
        return true;
    }
    if (!insert_pte(vsid, va, pte1)) return false;
    const uint32_t at = static_cast<uint32_t>(va) - kUserVirtBase;
    rec->blocks[at / kSegmentSize] |= 1ull << (at % kSegmentSize >> 22);
    ++rec->ptes;
    return true;
}

inline void aspace_switch(AspaceId aspace) {
    if (g_loaded_aspace == aspace) return;
    g_loaded_aspace = aspace;
    const bool live = g_aspaces.get(aspace) != nullptr;
    for (uint32_t sr = 1; sr <= kUserSegments; ++sr) {
        const uint32_t val = (1u << 29) | (live ? vsid_of(aspace, sr) : 0u); // Kp = 1
        asm volatile("mtsrin %0, %1" : : "r"(val), "r"(sr << 28));
    }
    asm volatile("isync" ::: "memory");
}

// RAM of the loaded address space that the program itself can read or write
inline bool translate_user_page(VirtAddr va, bool write, PhysAddr* out_pa) {
    if (!g_aspaces.get(g_loaded_aspace)) return false;
    if (va < kUserVirtBase || va >= kUserVirtBase + kUserVirtSize) return false;
    const uint32_t* pte = find_pte(user_vsid(g_loaded_aspace, va), va);
    if (!pte) return false;
    const uint32_t pp = pte[1] & 3u;
    if ((pte[1] & 0x28u) != 0u || pp == 0u || (write && pp != 2u)) return false;
    const PhysAddr pa = pte[1] & ~0xFFFu;
    if (pa >= g_ram_end) return false;
    *out_pa = pa;
    return true;
}

// Two kernel pages that each show one page of RAM, through entries of the hashed page table that stay: the first for
// the HAL's own copies, the second for the kernel (HalOps::high_page).
struct PageWindow {
    static constexpr uint32_t kVirt = 0xE0000000u; // in no BAT
    static constexpr uint32_t kPages = 2;
    uint32_t* entries[kPages]{};

    // In the new page table
    void init() {
        constexpr uint32_t vsid = kKernVsidBase + (kVirt >> 28);
        for (uint32_t i = 0; i < kPages; ++i) {
            insert_pte(vsid, kVirt + i * 4096u, kRam);
            entries[i] = find_pte(vsid, kVirt + i * 4096u);
        }
    }

    uintptr_t map(PhysAddr pa, uint32_t page) const {
        const uint32_t at = static_cast<uint32_t>(pa), entry = (at & ~0xFFFu) | kRam, va = kVirt + page * 4096u;
        if (entries[page][1] != entry) {
            entries[page][1] = entry;
            tlb_invalidate_page(va);
        }
        return va + (at & 0xFFFu);
    }

private:
    static constexpr uint32_t kRam = 0x180u; // referenced, changed, cached, PP = 0: supervisor only
};

} // namespace hal::ppc
