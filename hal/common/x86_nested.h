// Nested page tables: the four levels that AMD's NPT and Intel's EPT share
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace hal::x86 {

struct NestedBits {
    uint64_t table, leaf; // of entries for tables and pages
    uint64_t large;       // marks a 2 MiB (or 1 GiB when large_1g) page; 0 if the CPU has none
    uint64_t address;
    uint64_t large_leaf = 0; // optional override for large leaf (e.g. NX huge pages)
    bool large_1g = false;   // true if CPU supports 1 GiB PDPE leaf pages
};

// Maps contiguous pages of the host at gpa, or with hpa 0 none, in 1 GiB / 2 MiB pages where it can. CPUs may be walking the
// tables, so entries change at once and tables stay. `stale` becomes true if a CPU may remember what was
// there before. Memory: T* at<T>(uint64_t hpa), uint64_t alloc_page() (0 = none)
template <class Memory>
bool map_nested(Memory& m, uint64_t root, const NestedBits& bits, uint64_t gpa, uint64_t hpa, size_t pages, bool& stale, bool zap_on_oom = false) {
    constexpr uint64_t kPage = 4096, kEntries = 512, kLarge = kPage * kEntries;
    constexpr uint64_t kPages1G = kEntries * kEntries, kLarge1G = kPage * kPages1G, kMaxGpa = 1ULL << 48;
    if (pages == 0) return true;
    if ((gpa & (kPage - 1u)) != 0 || (hpa & (kPage - 1u)) != 0) return false;
    if ((gpa >> 48) != 0 || pages > (kMaxGpa - gpa) / kPage) return false;
    const uint64_t max_pa = (bits.address | (kPage - 1u)) + 1ULL;
    if (hpa != 0 && ((hpa & ~bits.address) != 0 || pages > (max_pa - hpa) / kPage)) return false;
    const uint64_t large_bits = bits.large_leaf ? bits.large_leaf : (bits.leaf | bits.large);
    auto set = [&stale](uint64_t& entry, uint64_t v) {
        stale |= entry != 0 && entry != v;
        if constexpr (sizeof(uintptr_t) == 8) {
            __atomic_store_n(&entry, v, __ATOMIC_RELEASE);
        } else { // not present while its halves differ
            auto* half = reinterpret_cast<uint32_t*>(&entry);
            __atomic_store_n(&half[0], 0u, __ATOMIC_RELEASE);
            __atomic_store_n(&half[1], static_cast<uint32_t>(v >> 32), __ATOMIC_RELEASE);
            __atomic_store_n(&half[0], static_cast<uint32_t>(v), __ATOMIC_RELEASE);
        }
    };
    for (uint64_t step = 0; pages != 0; pages -= step, gpa += step * kPage, hpa += hpa ? step * kPage : 0) {
        uint64_t* entry = m.template at<uint64_t>(root) + (gpa >> 39 & 511u);
        step = 1;
        uint32_t shift = 39;
        for (; shift > 12; shift -= 9) {
            if (shift == 30 && pages >= kPages1G && ((gpa | hpa) & (kLarge1G - 1u)) == 0 && (*entry == 0 || (*entry & bits.large))) {
                if (hpa == 0 || (bits.large_1g && bits.large)) {
                    set(*entry, hpa ? hpa | large_bits : 0);
                    step = kPages1G;
                    break;
                }
            }
            if (shift == 21 && pages >= kEntries && ((gpa | hpa) & (kLarge - 1u)) == 0 && (*entry == 0 || (*entry & bits.large))) {
                if (hpa == 0 || bits.large) {
                    set(*entry, hpa ? hpa | large_bits : 0);
                    step = kEntries;
                    break;
                }
            }
            if (*entry == 0 && hpa == 0) {
                step = (1ULL << (shift - 12u)) - (gpa >> 12 & ((1ULL << (shift - 12u)) - 1u));
                if (step > pages) step = pages;
                break;
            }
            const bool split_1g = (shift == 30 && (*entry & bits.large) != 0);
            const bool split_2m = (shift == 21 && (*entry & bits.large) != 0);
            if (*entry == 0 || split_1g || split_2m) {
                const uint64_t table = m.alloc_page(), old = *entry;
                if (table == 0) {
                    if (zap_on_oom && hpa == 0 && old != 0) {
                        // Lazy unmap without IOMMU: zap the large entry and let lazy faults refill surviving pages.
                        set(*entry, 0);
                        const uint64_t span = split_1g ? kPages1G : kEntries;
                        step = span - (gpa >> 12 & (span - 1u));
                        if (step > pages) step = pages;
                        break;
                    }
                    return false;
                }
                if (split_1g) {
                    // Split a 1 GiB PDPE leaf into 512 x 2 MiB PDE leaves, preserving large-leaf attributes.
                    for (uint64_t i = 0; i < kEntries; ++i) m.template at<uint64_t>(table)[i] = old + i * kLarge;
                } else {
                    const uint64_t restore = bits.large_leaf ? (bits.leaf & ~bits.large_leaf) : 0;
                    for (uint64_t i = 0; i < kEntries; ++i) m.template at<uint64_t>(table)[i] = old ? ((old & ~bits.large) | restore) + i * kPage : 0;
                }
                set(*entry, table | bits.table);
            }
            entry = m.template at<uint64_t>(*entry & bits.address) + (gpa >> (shift - 9u) & 511u);
        }
        if (shift == 12) set(*entry, hpa ? hpa | bits.leaf : 0);
    }
    return true;
}

} // namespace hal::x86
