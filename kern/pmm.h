// Physical memory manager interface
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hal/hal.h"
#include "spinlock.h"

namespace kern {

// What an allocated page is for, counted for /proc/meminfo. It stays with the page until the last reference is gone.
enum class PageUse : uint8_t { kKernel, kUser, kShm, kPageTable };

// Physical page allocator. Its bitmap and reference counts live in RAM found at boot and only cover areas
// with memory: each area (segment) gets a range of page indices, with one never-free index after it.
// Searches start at hints below which no fitting run begins. Part of the memory below 4 GiB is kept for
// devices that cannot reach more. RAM from high_mem on is outside of the kernel's direct map: only pages of
// programs and shared memory come from there, and first from there.
class Pmm {
public:
#if (defined(__sparc__) && defined(__arch64__)) || defined(__alpha__)
    static constexpr size_t kPageSize  = 8192;
    static constexpr size_t kPageShift = 13;
#else
    static constexpr size_t kPageSize  = 4096;
    static constexpr size_t kPageShift = 12;
#endif

    static constexpr size_t kPerCpuMagCap = 32;
    static constexpr size_t kPerCpuBatch  = kPerCpuMagCap / 2;

    void init(const hal::MemRegion* regions, uint32_t count, uintptr_t phys_direct_base = 0, uint32_t cpus = 1,
              hal::PhysAddr dma_end = 0, hal::PhysAddr high_mem = 0, bool flat = false);
    void set_cpu_id_fn(hal::CpuId (*fn)()) { cpu_id_fn_ = fn; }
    hal::PhysAddr alloc_page(PageUse use = PageUse::kKernel);
    hal::PhysAddr alloc_contiguous(size_t num_pages, PageUse use = PageUse::kKernel);
    hal::PhysAddr alloc_contiguous_below(size_t num_pages, hal::PhysAddr max_pa, size_t boundary = 0,
                                         PageUse use = PageUse::kKernel);
    hal::PhysAddr alloc_aligned(size_t num_pages, PageUse use); // a power of two, at a multiple of its size
    // One page that ends at or below max_pa. Searches on from where the last call left `from`, 0 at first.
    hal::PhysAddr alloc_page_below(hal::PhysAddr max_pa, size_t& from, PageUse use = PageUse::kKernel);
    void free_contiguous(hal::PhysAddr pa, size_t num_pages);
    // Takes these pages if all are free (kernel use), else none
    bool claim(hal::PhysAddr pa, size_t num_pages);
    bool retain_page(hal::PhysAddr pa);
    uint32_t ref_count(hal::PhysAddr pa) const;
    void free_page(hal::PhysAddr pa);
    void drain_per_cpu_caches(); // before an allocation fails, also of what `shortage` frees
    void (*shortage)() = nullptr;

    uint64_t total_usable_bytes() const { return total_usable_bytes_; }
    // Whether a program may have this many pages at once: the last ones are for first touches of memory it has already
    // (stack, BSS, heap, lazy mappings), which cannot return an error.
    bool can_spare(size_t num_pages) const {
        auto enough = [&] {
            const size_t free = free_for_programs();
            return free >= touch_reserve_ && num_pages <= free - touch_reserve_;
        };
        return enough() || (shortage && (shortage(), enough()));
    }
    // Whether any program may still touch new memory: the last pages are for servers and small processes.
    bool can_touch() const { return free_for_programs() > touch_reserve_ / 2u; }
    // Whether the kernel keeps its share of the memory it can reach itself (all when there is no high memory).
    bool low_to_spare(size_t num_pages) const { return zones_[0].free >= low_reserve_ + num_pages; }
    bool kernel_can_spare(size_t num_pages) const { return !high_mem_ || low_to_spare(num_pages); }
    size_t free_pages() const { return __atomic_load_n(&free_pages_, __ATOMIC_RELAXED); }
    // Without what is kept for the kernel where it cannot reach all memory
    size_t free_for_programs() const {
        const size_t free = free_pages(), low = __atomic_load_n(&zones_[0].free, __ATOMIC_RELAXED);
        const size_t kept = flat_ ? low : !high_mem_ ? 0 : low < low_reserve_ ? low : low_reserve_;
        return free > kept ? free - kept : 0;
    }
    size_t used_pages(PageUse use) const { return __atomic_load_n(&used_[static_cast<size_t>(use)], __ATOMIC_RELAXED); }
    size_t managed_pages() const { return managed_pages_; }
    size_t cached_pages() const;

    // Calls fn(pa) for every allocated physical page managed by Pmm (including PMM metadata).
    // Caller must hold g_kern_lock with APs quiesced and drain_per_cpu_caches() already called.
    template <typename Fn>
    void for_each_used_page(Fn&& fn) const {
        for (hal::PhysAddr pa = meta_pa_; pa < meta_end_; pa += kPageSize) {
            fn(pa);
        }
        for (size_t s = 0; s < segment_count_; ++s) {
            const Segment& seg = segments_[s];
            for (size_t k = 0; k < seg.pages; ++k) {
                const size_t idx = seg.first + k;
                if (!is_free(idx) && (refcnt_[idx] & kMaxRefs) != 0u) {
                    fn(seg.base + static_cast<hal::PhysAddr>(k) * kPageSize);
                }
            }
        }
    }

private:
    struct alignas(64) PerCpuMag {
        mutable SpinLock lock{};
        size_t count = 0;
        hal::PhysAddr pages[kPerCpuMagCap]{};
    };

    struct Segment {
        hal::PhysAddr base;
        size_t first; // page index of base
        size_t pages;
    };
    static constexpr size_t kNone = ~static_cast<size_t>(0);
    static constexpr size_t kOrders = 20;
    static constexpr uint32_t kUseShift = 30; // the PageUse is above the count
    static constexpr uint32_t kMaxRefs = (1u << kUseShift) - 1u;

    // Pages below or above high_mem or else 4 GiB, or in the dedicated DMA pool. No fitting run starts below hint[k].
    struct Zone {
        size_t begin, end;
        size_t free; // in the bitmap
        size_t hint[kOrders];
    };

    void lock() const;
    void unlock() const;
    hal::CpuId current_cpu_idx() const;
    size_t index_of(hal::PhysAddr pa) const; // kNone outside of RAM
    hal::PhysAddr addr_of(size_t idx) const;
    Zone& zone_of(size_t idx) { return idx < dma_zone_.end ? dma_zone_ : zones_[idx >= zones_[1].begin]; }
    static bool may_be_high(PageUse use) { return use == PageUse::kUser || use == PageUse::kShm; }
    // Zones to search for a request, in this order.
    struct ZoneOrder {
        size_t n, zone[2];
    };
    ZoneOrder zone_order(size_t num_pages, PageUse use) const;
    PerCpuMag& mag_of(hal::CpuId cpu, bool high) { return mags_[high_mem_ && high ? mag_count_ + cpu : cpu]; }
    size_t mags() const { return high_mem_ ? 2u * mag_count_ : mag_count_; }
    bool is_free(size_t idx) const;
    void set_free(size_t idx);
    void set_range_free(size_t idx, size_t count);
    void set_used(size_t idx);
    void take_run(size_t start, size_t count, PageUse use);
    void hand_out(size_t start, size_t count, PageUse use);
    size_t find_run(Zone& z, size_t num_pages);
    size_t find_page_below(hal::PhysAddr max_pa, size_t from) const;
    size_t alloc_batch_locked(hal::PhysAddr* out, size_t max_count, PageUse use);
    void free_batch_locked(const hal::PhysAddr* pages, size_t count);
    hal::PhysAddr alloc_contiguous_locked(size_t num_pages, PageUse use);
    hal::PhysAddr alloc_contiguous_below_locked(size_t num_pages, hal::PhysAddr max_pa, size_t boundary, PageUse use);
    hal::PhysAddr run_below(size_t num_pages, hal::PhysAddr max_pa, size_t boundary, PageUse use, size_t first);
    // Pages at the start that a request leaves alone while others are free: the DMA zone, or all that the kernel can use.
    size_t spared(hal::PhysAddr max_pa, PageUse use) const {
        if (high_mem_ && may_be_high(use) && max_pa > high_mem_) return zones_[1].begin;
        return max_pa > dma_end_ ? dma_zone_.end : 0;
    }
    bool may_take_spared(size_t num_pages, PageUse use) const {
        return !high_mem_ || !may_be_high(use) || (!flat_ && low_to_spare(num_pages));
    }
    hal::PhysAddr reach_of(hal::PhysAddr max_pa, PageUse use) const {
        return high_mem_ && !may_be_high(use) && max_pa > high_mem_ ? high_mem_ : max_pa;
    }

    Segment* segments_ = nullptr; // ascending
    size_t segment_count_ = 0;
    size_t managed_pages_ = 0;
    size_t free_pages_ = 0;
    size_t used_[4]{}; // by PageUse
    Zone zones_[2]{};
    Zone dma_zone_{};
    hal::PhysAddr dma_end_ = 0;
    hal::PhysAddr high_mem_ = 0; // 0 when the kernel reaches all RAM
    bool flat_ = false;          // flat memory: pages below high_mem are of no use to programs
    size_t low_reserve_ = 0;
    size_t touch_reserve_ = 0;
    uint64_t total_usable_bytes_ = 0;
    hal::PhysAddr meta_pa_ = 0;
    hal::PhysAddr meta_end_ = 0;
    uint32_t* bitmap_ = nullptr;
    uint32_t* refcnt_ = nullptr;
    hal::CpuId (*cpu_id_fn_)() = nullptr;
    mutable SpinLock lock_{};
    PerCpuMag* mags_ = nullptr; // one per CPU, a second set for high pages, behind the bitmap and the reference counts
    uint32_t mag_count_ = 0;
};

} // namespace kern
