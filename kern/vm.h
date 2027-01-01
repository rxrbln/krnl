// Per-address-space virtual memory map: sorted VMA list and SHM references
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "hal/hal.h"
#include "vec.h"

namespace kern {

enum class VmaKind : uint8_t { kFree = 0, kAnon = 1, kFile = 2, kMapped = 3 };

struct Vma {
    VmaKind       kind;
    uint8_t       flags;     // hal::kMapRead/Write/Exec | kPageFlagLazy | kPageFlagShared | kPageFlagCow
    uint8_t       has_guard; // 1 = unmapped guard page at [end, end + page_sz)
    static constexpr uint32_t kNoFd = 0xFFFFFFFFu;
    static constexpr uint32_t kProgram = 0xFFFFFFFEu; // mod_idx: pages of VmMap::program
    // kMapped holds a filesystem endpoint and epoch in svc_fd and mod_idx,
    // independent of descriptor reuse. The physical pages have their own pins.
    uint32_t      svc_fd;    // open VFS service fd for kFile (kNoFd = boot module / none)
    uint32_t      file_off;  // byte offset into backing file / boot module
    uint32_t      mod_idx;   // g_boot->modules index (for boot module kFile, 0xFFFFFFFF otherwise)
    hal::VirtAddr start;     // inclusive page-aligned VA
    hal::VirtAddr end;       // exclusive page-aligned VA
    bool writable_file = false;
    hal::VirtAddr mapped_lo = ~hal::VirtAddr{0}; // lowest VA ever mapped in [start, end)
    hal::VirtAddr mapped_hi = 0;                 // exclusive highest VA ever mapped

    void note_mapped(hal::VirtAddr lo, hal::VirtAddr hi) {
        if (lo >= hi) return;
        if (lo < mapped_lo) mapped_lo = lo;
        if (hi > mapped_hi) mapped_hi = hi;
    }
    bool has_mapped() const { return mapped_lo < mapped_hi; }
    void clamp_mapped() {
        if (mapped_lo < start) mapped_lo = start;
        if (mapped_hi > end) mapped_hi = end;
        if (mapped_lo >= mapped_hi) {
            mapped_lo = ~hal::VirtAddr{0};
            mapped_hi = 0;
        }
    }
};

// A process's reference to one SHM object: a mapping, the creator/DMA pin reference, or both.
struct ShmRef {
    uint32_t      id;
    uint32_t      pages;  // mapped pages (0 = not mapped)
    hal::VirtAddr va;     // mapped VA (0 = not mapped)
    uint8_t       owned;  // holds the creator/DMA pin reference
    uint8_t       guard;  // 1 = unmapped guard page after the mapping
    uint8_t       dma;    // 1 = the process knows a bus address of it
    uint8_t       flags;  // non-zero for sealed RO/RX mappings (hal::kMapRead | hal::kMapExec)
};

// A swapped-out anonymous page belonging to a process (sorted by va in VmMap::swaps).
struct SwapEntry {
    hal::VirtAddr va;
    uint32_t      slot; // 1-based swap slot index
    uint32_t      gen;  // of the swap area: an entry of another area never resolves there
};

// VMAs are sorted by start and never overlap including their guard pages,
// so both start and extent end are monotonic and searchable by bisection.
class VmMap {
public:
    Vec<Vma> vmas;
    Vec<ShmRef> shms; // sorted by id
    Vec<SwapEntry> swaps; // sorted by va
    uint32_t program = 0; // index + 1 of the file its kProgram areas come from (program.cc), 0 = none
    hal::VirtAddr mmap_base;

    static hal::VirtAddr extent_end(const Vma& v, size_t page) { return v.end + (v.has_guard ? page : 0u); }

    // Index of the first VMA whose extent (including guard) ends above va.
    size_t first_extent_above(hal::VirtAddr va, size_t page) const {
        size_t lo = 0, hi = vmas.size();
        while (lo < hi) {
            const size_t mid = lo + (hi - lo) / 2u;
            if (extent_end(vmas[mid], page) <= va) lo = mid + 1u; else hi = mid;
        }
        return lo;
    }

    // Index of the first VMA whose mapped range (excluding guard) ends above va.
    size_t first_end_above(hal::VirtAddr va) const {
        size_t lo = 0, hi = vmas.size();
        while (lo < hi) {
            const size_t mid = lo + (hi - lo) / 2u;
            if (vmas[mid].end <= va) lo = mid + 1u; else hi = mid;
        }
        return lo;
    }

    Vma* find(hal::VirtAddr va) {
        const size_t i = first_end_above(va);
        return (i < vmas.size() && vmas[i].start <= va) ? &vmas[i] : nullptr;
    }

    // First VMA whose extent intersects [start, end), or nullptr.
    const Vma* first_overlap(hal::VirtAddr start, hal::VirtAddr end, size_t page) const {
        const size_t i = first_extent_above(start, page);
        return (i < vmas.size() && vmas[i].start < end) ? &vmas[i] : nullptr;
    }

    bool overlaps(hal::VirtAddr start, hal::VirtAddr end, size_t page) const {
        return first_overlap(start, end, page) != nullptr;
    }

    static bool can_merge(const Vma& a, const Vma& b) {
        if (a.end != b.start || a.has_guard != 0) return false;
        if (a.kind != b.kind || (a.kind != VmaKind::kAnon && a.kind != VmaKind::kFile)) return false;
        if (a.flags != b.flags || a.svc_fd != b.svc_fd || a.mod_idx != b.mod_idx ||
            a.writable_file != b.writable_file) return false;
        if (a.kind == VmaKind::kFile &&
            static_cast<uint64_t>(a.file_off) + static_cast<uint64_t>(a.end - a.start) != b.file_off) {
            return false;
        }
        return true;
    }

    // Coalesces vmas[idx] with compatible adjacent neighbors (returns final index).
    size_t merge_around(size_t idx) {
        if (idx >= vmas.size()) return idx;
        while (idx + 1u < vmas.size() && can_merge(vmas[idx], vmas[idx + 1u])) {
            vmas[idx].end = vmas[idx + 1u].end;
            vmas[idx].has_guard = vmas[idx + 1u].has_guard;
            if (vmas[idx + 1u].has_mapped()) vmas[idx].note_mapped(vmas[idx + 1u].mapped_lo, vmas[idx + 1u].mapped_hi);
            vmas.erase(idx + 1u);
        }
        while (idx > 0u && can_merge(vmas[idx - 1u], vmas[idx])) {
            vmas[idx - 1u].end = vmas[idx].end;
            vmas[idx - 1u].has_guard = vmas[idx].has_guard;
            if (vmas[idx].has_mapped()) vmas[idx - 1u].note_mapped(vmas[idx].mapped_lo, vmas[idx].mapped_hi);
            vmas.erase(idx);
            --idx;
        }
        return idx;
    }

    // Inserts at its sorted position; fails on overlap or when out of memory.
    Vma* insert(const Vma& v, size_t page) {
        if (v.end <= v.start || overlaps(v.start, extent_end(v, page), page)) return nullptr;
        return vmas.insert(first_extent_above(v.start, page), v);
    }

    static hal::VirtAddr shm_extent_end(const ShmRef& r, size_t page) {
        return r.va + static_cast<hal::VirtAddr>(r.pages + r.guard) * page;
    }

    // First mapped SHM range (including its guard page) intersecting [start, end), or nullptr.
    const ShmRef* shm_overlap(hal::VirtAddr start, hal::VirtAddr end, size_t page) const {
        for (const ShmRef& r : shms) {
            if (r.va == 0) continue;
            if (start < shm_extent_end(r, page) && r.va < end) return &r;
        }
        return nullptr;
    }

    size_t shm_index(uint32_t id) const {
        size_t lo = 0, hi = shms.size();
        while (lo < hi) {
            const size_t mid = lo + (hi - lo) / 2u;
            if (shms[mid].id < id) lo = mid + 1u; else hi = mid;
        }
        return lo;
    }

    ShmRef* shm(uint32_t id) {
        const size_t i = shm_index(id);
        return (i < shms.size() && shms[i].id == id) ? &shms[i] : nullptr;
    }

    ShmRef* shm_add(uint32_t id) {
        if (ShmRef* r = shm(id)) return r;
        return shms.insert(shm_index(id), ShmRef{id, 0, 0, 0, 0, 0, 0});
    }

    // Drops the record once it holds neither a mapping nor the pin reference.
    void shm_drop_if_unused(uint32_t id) {
        const size_t i = shm_index(id);
        if (i < shms.size() && shms[i].id == id && shms[i].va == 0 && !shms[i].owned) shms.erase(i);
    }

    size_t swap_index(hal::VirtAddr va) const {
        size_t lo = 0, hi = swaps.size();
        while (lo < hi) {
            const size_t mid = lo + (hi - lo) / 2u;
            if (swaps[mid].va < va) lo = mid + 1u; else hi = mid;
        }
        return lo;
    }

    uint32_t swap_find(hal::VirtAddr va) const {
        const size_t i = swap_index(va);
        return (i < swaps.size() && swaps[i].va == va) ? swaps[i].slot : 0u;
    }

    bool has_swap_in(hal::VirtAddr start, hal::VirtAddr end) const {
        const size_t i = swap_index(start);
        return i < swaps.size() && swaps[i].va < end;
    }

    bool swap_set(hal::VirtAddr va, uint32_t slot, uint32_t gen) {
        const size_t i = swap_index(va);
        if (i < swaps.size() && swaps[i].va == va) {
            swaps[i].slot = slot;
            swaps[i].gen = gen;
            return true;
        }
        return swaps.insert(i, SwapEntry{va, slot, gen}) != nullptr;
    }

    uint32_t swap_erase(hal::VirtAddr va) {
        const size_t i = swap_index(va);
        if (i >= swaps.size() || swaps[i].va != va) return 0u;
        const uint32_t slot = swaps[i].slot;
        swaps.erase(i);
        return slot;
    }

    void clear() {
        vmas.clear();
        shms.clear();
        swaps.clear();
    }

    void release() {
        vmas.release();
        shms.release();
        swaps.release();
        mmap_base = 0;
    }
};

} // namespace kern
