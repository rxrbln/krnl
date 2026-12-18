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
// devices that cannot reach more.
class Pmm {
public:
#ifdef __sparc__
    static constexpr size_t kPageSize  = 8192;
    static constexpr size_t kPageShift = 13;
#else
    static constexpr size_t kPageSize  = 4096;
    static constexpr size_t kPageShift = 12;
#endif

    static constexpr size_t kPerCpuMagCap = 32;
    static constexpr size_t kPerCpuBatch  = kPerCpuMagCap / 2;

    void init(const hal::MemRegion* regions, uint32_t count, uintptr_t phys_direct_base = 0, uint32_t cpus = 1,
              hal::PhysAddr dma_end = 0);
    void set_cpu_id_fn(hal::CpuId (*fn)()) { cpu_id_fn_ = fn; }
    hal::PhysAddr alloc_page(PageUse use = PageUse::kKernel);
    hal::PhysAddr alloc_contiguous(size_t num_pages, PageUse use = PageUse::kKernel);
    hal::PhysAddr alloc_contiguous_below(size_t num_pages, hal::PhysAddr max_pa, size_t boundary = 0,
                                         PageUse use = PageUse::kKernel);
    // One page that ends at or below max_pa. Searches on from where the last call left `from`, 0 at first.
    hal::PhysAddr alloc_page_below(hal::PhysAddr max_pa, size_t& from, PageUse use = PageUse::kKernel);
    void free_contiguous(hal::PhysAddr pa, size_t num_pages);
    bool retain_page(hal::PhysAddr pa);
    uint32_t ref_count(hal::PhysAddr pa) const;
    void free_page(hal::PhysAddr pa);
    void drain_per_cpu_caches();

    uint64_t total_usable_bytes() const { return total_usable_bytes_; }
    // Whether a program may have this many pages at once: the last ones are for first touches of memory it has already
    // (stack, BSS, lazy mappings), which cannot return an error.
    bool can_spare(size_t num_pages) const {
        const size_t free = free_pages();
        return free >= touch_reserve_ && num_pages <= free - touch_reserve_;
    }
    size_t free_pages() const { return __atomic_load_n(&free_pages_, __ATOMIC_RELAXED); }
    size_t used_pages(PageUse use) const { return __atomic_load_n(&used_[static_cast<size_t>(use)], __ATOMIC_RELAXED); }
    size_t managed_pages() const { return managed_pages_; }
    size_t cached_pages() const;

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

    // Pages below or above 4 GiB, or in the dedicated DMA pool. No fitting run starts below hint[k].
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
    bool low_first(size_t num_pages) const;
    bool is_free(size_t idx) const;
    void set_free(size_t idx);
    void set_range_free(size_t idx, size_t count);
    void set_used(size_t idx);
    void take_run(size_t start, size_t count, PageUse use);
    void hand_out(size_t start, size_t count, PageUse use);
    size_t find_run(Zone& z, size_t num_pages);
    size_t find_page_below(hal::PhysAddr max_pa, size_t from) const;
    size_t alloc_batch_locked(hal::PhysAddr* out, size_t max_count);
    void free_batch_locked(const hal::PhysAddr* pages, size_t count);
    hal::PhysAddr alloc_contiguous_locked(size_t num_pages, PageUse use);
    hal::PhysAddr alloc_contiguous_below_locked(size_t num_pages, hal::PhysAddr max_pa, size_t boundary, PageUse use);

    Segment* segments_ = nullptr; // ascending
    size_t segment_count_ = 0;
    size_t managed_pages_ = 0;
    size_t free_pages_ = 0;
    size_t used_[4]{}; // by PageUse
    Zone zones_[2]{};
    Zone dma_zone_{};
    size_t low_reserve_ = 0;
    size_t touch_reserve_ = 0;
    uint64_t total_usable_bytes_ = 0;
    uint32_t* bitmap_ = nullptr;
    uint32_t* refcnt_ = nullptr;
    hal::CpuId (*cpu_id_fn_)() = nullptr;
    mutable SpinLock lock_{};
    PerCpuMag* mags_ = nullptr; // one per CPU, behind the bitmap and the reference counts
    uint32_t mag_count_ = 0;
};

} // namespace kern
