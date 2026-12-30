// Shadow page tables for the guests of a 32-bit host whose CPU has no nested paging
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// The "virtual TLB" of Intel's SDM 3C (Virtualization of System Resources): the CPU runs on tables that start empty, page
// faults fill them from the guest's, and what flushes a TLB on real hardware drops entries.

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "hw/x86_regs.h"

namespace hal::x86 {

struct GuestPaging {
    uint64_t cr0, cr3, cr4;
};

// Memory: Mapping lookup(uint64_t gpa) ({hpa, writable}, hpa 0 = not mapped),
// T* at<T>(uint64_t hpa), T* guest_at<T>(uint64_t hpa, uint32_t level) for one address per level at a time,
// uint64_t alloc() (0 = none), void free(uint64_t hpa)
struct ShadowTables {
    enum class Fill { kDone, kGuestFault, kMmio, kNoMemory };
    static constexpr uint32_t kPresent = 1u << 0, kWrite = 1u << 1, kUser = 1u << 2, kAccessed = 1u << 5, kDirty = 1u << 6, kLarge = 1u << 7, kGlobal = 1u << 8;
    static constexpr uint32_t kHasLocal = 1u << 9, kHasLarge = 1u << 10, kHasGlobal = 1u << 11; // PDE software bits
    static constexpr uint32_t kShadowGlobal = 1u << 9; // PTE software bit: guest global page
    static constexpr uint32_t kFrame = 0xFFFFF000u;
    static constexpr uint32_t kPoolCap = 32u;

    uint64_t root = 0; // page directory
    uint32_t pool_count = 0;
    uint64_t pool[kPoolCap]{}; // recycled zeroed shadow PT pages avoiding PMM churn on CR3 flush

    // Handles the fault of an access (kWrite, kUser) to va. For kGuestFault error is the code to deliver, for kMmio gpa the address.
    // `replaced` becomes true if an already-present shadow PTE was updated (callers with VPID must invalidate `va`).
    template <class Memory> Fill fill(Memory& m, const GuestPaging& g, uint32_t va, uint32_t access, uint32_t& error, uint64_t& gpa, bool& mmio_write, bool& replaced) {
        replaced = false;
        Page page{va, kWrite | kUser | kDirty | kGlobal, false};
        mmio_write = (access & kWrite) != 0;
        if (g.cr0 & hw::kCr0Pg) {
            const Fill walked = walk(m, g, va, access, page, error, mmio_write);
            gpa = page.gpa;
            if (walked != Fill::kDone) return walked;
        }
        gpa = page.gpa;
        const auto mapped = m.lookup(gpa);
        const uint64_t hpa = mapped.hpa;
        const bool writable = hpa != 0 && mapped.writable;
        if (hpa == 0 || (hpa >> 32) != 0 || ((access & kWrite) && !writable)) {
            mmio_write = (access & kWrite) != 0;
            return Fill::kMmio;
        }

        uint32_t& pde = m.template at<uint32_t>(root)[va >> 22];
        if (!(pde & kPresent)) {
            const uint64_t table = alloc_pt(m);
            if (table == 0) return Fill::kNoMemory;
            pde = static_cast<uint32_t>(table) | kPresent | kWrite | kUser | kAccessed;
        }
        const bool is_global = (page.rights & kGlobal) != 0;
        pde |= (is_global ? kHasGlobal : kHasLocal) | (page.large ? kHasLarge : 0u);
        // A clean page stays read-only, so that its first write comes here and sets the guest's dirty bit.
        const uint32_t rights = (page.rights & kUser) | (writable && (page.rights & kDirty) ? page.rights & kWrite : 0u);
        uint32_t& pte = m.template at<uint32_t>(pde & kFrame)[va >> 12 & 1023u];
        replaced = (pte & kPresent) != 0;
        pte = (static_cast<uint32_t>(hpa) & kFrame) | rights | kPresent | kAccessed | kDirty | (is_global ? kShadowGlobal : 0u);
        return Fill::kDone;
    }

    template <class Memory> void drain_pool(Memory& m) {
        while (pool_count > 0u) m.free(pool[--pool_count]);
    }

    template <class Memory> void flush(Memory& m, bool global, bool release_pool = false) {
        if (root != 0) {
            auto* directory = m.template at<uint32_t>(root);
            for (uint32_t i = 0; i < 1024u; ++i) {
                if (!(directory[i] & kPresent)) continue;
                if (global || !(directory[i] & kHasGlobal)) {
                    if (global || (directory[i] & kHasLocal)) drop(m, directory[i], !release_pool);
                    continue;
                }
                if (!(directory[i] & kHasLocal)) continue;
                auto* pt = m.template at<uint32_t>(directory[i] & kFrame);
                bool any_global = false;
                for (uint32_t j = 0; j < 1024u; ++j) {
                    if (!(pt[j] & kPresent)) continue;
                    if (pt[j] & kShadowGlobal) any_global = true;
                    else pt[j] = 0;
                }
                if (!any_global) drop(m, directory[i], !release_pool);
                else directory[i] &= ~kHasLocal;
            }
        }
        if (release_pool) drain_pool(m);
    }

    // Returns true if a whole 4 MiB shadow PDE covering a large page was dropped (caller must flush more than one 4 KiB TLB entry).
    template <class Memory> bool invalidate(Memory& m, uint32_t va) {
        uint32_t& pde = m.template at<uint32_t>(root)[va >> 22];
        if (!(pde & kPresent)) return false;
        if (pde & kHasLarge) {
            drop(m, pde, true);
            return true;
        }
        m.template at<uint32_t>(pde & kFrame)[va >> 12 & 1023u] = 0;
        return false;
    }

private:
    struct Page {
        uint64_t gpa;
        uint32_t rights; // kWrite, kUser, kDirty, kGlobal
        bool     large;
    };

    template <class Memory> uint64_t alloc_pt(Memory& m) {
        if (pool_count > 0u) return pool[--pool_count];
        const uint64_t table = m.alloc();
        if (table != 0) memset(m.template at<void>(table), 0, 4096u);
        return table;
    }

    template <class Memory> void drop(Memory& m, uint32_t& pde, bool recycle) {
        const uint64_t pa = pde & kFrame;
        pde = 0;
        if (recycle && pool_count < kPoolCap) {
            memset(m.template at<void>(pa), 0, 4096u);
            pool[pool_count++] = pa;
        } else {
            m.free(pa);
        }
    }

    // Walks the guest's tables of 32-bit or PAE paging as the CPU does, with their accessed and dirty bits.
    template <class Memory> static Fill walk(Memory& m, const GuestPaging& g, uint32_t va, uint32_t access, Page& page, uint32_t& error, bool& mmio_write) {
        const bool pae = (g.cr4 & hw::kCr4Pae) != 0;
        const uint32_t index_mask = pae ? 511u : 1023u;
        constexpr uint64_t kPaeFrame = 0x000FFFFFFFFFF000ull;
        uint32_t rights = kWrite | kUser, shift = pae ? 21u : 22u;
        uint64_t table = g.cr3 & kFrame, entry = 0;
        error = access;
        if (pae) {
            page.gpa = (g.cr3 & 0xFFFFFFE0u) + (va >> 30) * 8u;
            const uint64_t at = m.lookup(page.gpa).hpa;
            if (at == 0) {
                mmio_write = false;
                return Fill::kMmio;
            }
            entry = *m.template guest_at<uint64_t>(at, 0);
            if (!(entry & kPresent)) return Fill::kGuestFault;
            table = entry & kPaeFrame;
        }
        uint32_t* used[2]{}; // the low words, with all flags
        uint64_t used_gpa[2]{};
        bool used_writable[2]{};
        for (uint32_t level = 0;; ++level, shift = 12u) {
            page.gpa = table + (va >> shift & index_mask) * (pae ? 8u : 4u);
            const auto mapped = m.lookup(page.gpa);
            if (mapped.hpa == 0) {
                mmio_write = false;
                return Fill::kMmio;
            }
            used[level] = m.template guest_at<uint32_t>(mapped.hpa, level);
            used_gpa[level] = page.gpa;
            used_writable[level] = mapped.writable;
            entry = pae ? *m.template guest_at<uint64_t>(mapped.hpa, level) : *used[level];
            if (!(entry & kPresent)) return Fill::kGuestFault;
            rights &= static_cast<uint32_t>(entry);
            page.large = level == 0 && (entry & kLarge) && (pae || (g.cr4 & hw::kCr4Pse));
            if (page.large || level == 1u) break;
            table = entry & (pae ? kPaeFrame : kFrame);
        }

        const bool open = !(access & kUser) && !(g.cr0 & hw::kCr0Wp); // the kernel may write to read-only pages
        if (((access & kUser) && !(rights & kUser)) || ((access & kWrite) && !(rights & kWrite) && !open)) {
            error |= kPresent;
            return Fill::kGuestFault;
        }
        if ((access & kWrite) && !(rights & kWrite)) rights = kWrite; // until user code faults on it
        for (uint32_t level = 0; level < 2u; ++level) {
            uint32_t* word = used[level];
            if (!word) continue;
            const bool leaf = page.large || level == 1u;
            const uint32_t flags = kAccessed | (leaf && (access & kWrite) ? kDirty : 0u);
            if ((*word & flags) != flags) {
                if (!used_writable[level]) {
                    page.gpa = used_gpa[level];
                    mmio_write = true;
                    return Fill::kMmio;
                }
                *word |= flags;
            }
        }
        const uint32_t low = static_cast<uint32_t>(entry) | (access & kWrite ? kDirty : 0u);
        page.rights = rights | (low & kDirty) | (g.cr4 & hw::kCr4Pge ? low & kGlobal : 0u);
        const uint64_t offset = va & ((1u << shift) - 1u);
        if (pae) page.gpa = (entry & kPaeFrame & ~static_cast<uint64_t>((1u << shift) - 1u)) | offset;
        else if (page.large) page.gpa = (entry & 0xFFC00000u) | (entry >> 13 & 0xFFu) << 32 | offset; // PSE-36
        else page.gpa = (entry & kFrame) | offset;
        return Fill::kDone;
    }
};

} // namespace hal::x86
