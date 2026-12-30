// Bitmap physical page allocator with per-CPU caches of single pages
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pmm.h"

namespace kern {

void Pmm::lock() const {
    lock_.lock();
}

void Pmm::unlock() const {
    lock_.unlock();
}

hal::CpuId Pmm::current_cpu_idx() const {
    if (!cpu_id_fn_) return 0u;
    const hal::CpuId id = cpu_id_fn_();
    return (id < mag_count_) ? id : 0u;
}

bool Pmm::is_free(size_t idx) const {
    return bitmap_ != nullptr && (bitmap_[idx / 32] & (1u << (idx % 32))) != 0;
}

void Pmm::set_free(size_t idx) {
    bitmap_[idx / 32] |= (1u << (idx % 32));
    Zone& z = zone_of(idx);
    ++z.free;
    for (size_t k = 0; k < kOrders; ++k) { // the earliest run this page can complete
        const size_t before = (static_cast<size_t>(1) << k) - 1u;
        const size_t start = idx - z.begin > before ? idx - before : z.begin;
        if (start < z.hint[k]) z.hint[k] = start;
    }
}

size_t Pmm::index_of(hal::PhysAddr pa) const {
    if ((pa & (kPageSize - 1)) != 0) return kNone;
    for (size_t i = segment_count_; i-- > 0;) {
        const Segment& s = segments_[i];
        if (pa < s.base) continue;
        const uint64_t off = static_cast<uint64_t>(pa - s.base) >> kPageShift;
        return off < s.pages ? s.first + static_cast<size_t>(off) : kNone;
    }
    return kNone;
}

hal::PhysAddr Pmm::addr_of(size_t idx) const {
    size_t i = segment_count_ - 1u;
    while (i > 0 && idx < segments_[i].first) --i;
    return segments_[i].base + (static_cast<hal::PhysAddr>(idx - segments_[i].first) << kPageShift);
}

// Without high memory from below 4 GiB until only the reserve is left there. With it, programs leave the reserve to the kernel.
Pmm::ZoneOrder Pmm::zone_order(size_t num_pages, PageUse use) const {
    if (!high_mem_) return low_to_spare(num_pages) ? ZoneOrder{2, {0, 1}} : ZoneOrder{2, {1, 0}};
    if (!may_be_high(use)) return {1, {0, 0}};
    return {may_take_spared(num_pages, use) ? 2u : 1u, {1, 0}};
}

void Pmm::set_used(size_t idx) {
    bitmap_[idx / 32] &= ~(1u << (idx % 32));
    --zone_of(idx).free;
}

void Pmm::set_range_free(size_t idx, size_t count) {
    while (count != 0) {
        const size_t bit = idx % 32u;
        size_t n = count < 32u - bit ? count : 32u - bit;
        Zone& z = zone_of(idx);
        if (n > z.end - idx) n = z.end - idx;
        const uint32_t mask = (n == 32u ? ~0u : (1u << n) - 1u) << bit;
        const auto added = static_cast<size_t>(__builtin_popcount(mask & ~bitmap_[idx / 32u]));
        bitmap_[idx / 32u] |= mask;
        z.free += added;
        free_pages_ += added;
        idx += n;
        count -= n;
    }
}

// The first reference to pages that are already marked as used.
void Pmm::hand_out(size_t start, size_t count, PageUse use) {
    const uint32_t first = static_cast<uint32_t>(use) << kUseShift | 1u;
    for (size_t k = 0; k < count; ++k) __atomic_store_n(&refcnt_[start + k], first, __ATOMIC_RELEASE);
    __atomic_fetch_sub(&free_pages_, count, __ATOMIC_RELAXED);
    __atomic_fetch_add(&used_[static_cast<size_t>(use)], count, __ATOMIC_RELAXED);
}

void Pmm::take_run(size_t start, size_t count, PageUse use) {
    for (size_t k = 0; k < count; ++k) set_used(start + k);
    hand_out(start, count, use);
}

size_t Pmm::cached_pages() const {
    size_t total = 0;
    for (size_t c = 0; c < mags(); ++c) {
        total += __atomic_load_n(&mags_[c].count, __ATOMIC_RELAXED);
    }
    return total;
}

void Pmm::init(const hal::MemRegion* regions, uint32_t count, uintptr_t phys_direct_base, uint32_t cpus,
               hal::PhysAddr dma_end, hal::PhysAddr high_mem, bool flat) {
    flat_ = flat;
    constexpr hal::PhysAddr kMask = kPageSize - 1;
    const uint64_t low_end = high_mem ? static_cast<uint64_t>(high_mem) : 1ULL << 32;
    segments_ = nullptr;
    segment_count_ = managed_pages_ = free_pages_ = low_reserve_ = touch_reserve_ = 0;
    for (size_t& n : used_) n = 0;
    total_usable_bytes_ = 0;
    bitmap_ = nullptr;
    refcnt_ = nullptr;
    lock_.reset();
    mags_ = nullptr;
    mag_count_ = 0;
    high_mem_ = high_mem;
    if (high_mem && dma_end >= high_mem) dma_end = 0; // all that the kernel uses itself is in reach of the devices

    // Calls fn(start, end) for the whole pages of each usable region, cut in two where high memory begins.
    auto each_region = [&](auto fn) {
        for (uint32_t i = 0; i < count; ++i) {
            const hal::PhysAddr start = (regions[i].base + kMask) & ~kMask, end = (regions[i].base + regions[i].size) & ~kMask;
            if (regions[i].kind != hal::kMemUsable || end <= start) continue;
            if (start < high_mem && end > high_mem) fn(start, high_mem), fn(high_mem, end);
            else fn(start, end);
        }
    };
    // Calls fn(start, end) for each segment in ascending order: regions joined over gaps that cost little to
    // cover, up to 64 MiB or 1/16 of the memory before them.
    auto each_segment = [&](auto fn) {
        hal::PhysAddr from = 0;
        for (bool more = true; more;) {
            hal::PhysAddr start = 0, end = 0;
            more = false;
            for (bool grown = true; grown;) {
                grown = false;
                hal::PhysAddr next = 0, next_end = 0;
                each_region([&](hal::PhysAddr s, hal::PhysAddr e) {
                    if (s < (more ? start : from) || (more && e <= end)) return;
                    if (next_end == 0 || s < next) next = s, next_end = e;
                });
                if (next_end == 0) break;
                if (more && start < high_mem && next >= high_mem) break;
                if (more && next > end) {
                    const uint64_t near = (end - start) / 16u > (64u << 20) ? (end - start) / 16u : (64u << 20);
                    if (next - end > near) break;
                }
                if (!more) start = next;
                end = next_end;
                more = grown = true;
            }
            if (more) fn(start, end);
            from = end;
        }
    };

    size_t pages = 0, segments = 0;
    each_region([&](hal::PhysAddr s, hal::PhysAddr e) { total_usable_bytes_ += e - s; });
    each_segment([&](hal::PhysAddr s, hal::PhysAddr e) {
        pages += static_cast<size_t>((e - s) >> kPageShift) + 1u;
        ++segments;
    });
    if (segments == 0) return;

    const size_t bitmap_bytes = (pages + 31) / 32 * sizeof(uint32_t);
    const size_t refcnt_bytes = pages * sizeof(uint32_t);
    auto align = [](size_t n, size_t a) { return (n + a - 1u) & ~(a - 1u); };
    const size_t segs_off = align(bitmap_bytes + refcnt_bytes, alignof(Segment));
    const size_t mags_off = align(segs_off + segments * sizeof(Segment), alignof(PerCpuMag));
    const size_t meta_bytes = align(mags_off + (high_mem ? 2u : 1u) * cpus * sizeof(PerCpuMag), kPageSize);

    // The metadata goes into the highest region with room, away from memory that devices need.
    hal::PhysAddr meta_pa = 0, meta_end = 0;
    each_region([&](hal::PhysAddr s, hal::PhysAddr e) {
        if (s < dma_end) s = dma_end;
        if (e <= s || (high_mem && s >= high_mem)) return;
        if (e - s >= meta_bytes && (meta_end == 0 || s > meta_pa)) meta_pa = s, meta_end = s + meta_bytes;
    });
    if (meta_end == 0) return;
    meta_pa_ = meta_pa;
    meta_end_ = meta_end;

    const uintptr_t meta_va = phys_direct_base + static_cast<uintptr_t>(meta_pa);
    memset(reinterpret_cast<void*>(meta_va), 0, meta_bytes);
    bitmap_ = reinterpret_cast<uint32_t*>(meta_va);
    refcnt_ = reinterpret_cast<uint32_t*>(meta_va + bitmap_bytes);
    segments_ = reinterpret_cast<Segment*>(meta_va + segs_off);
    mags_ = reinterpret_cast<PerCpuMag*>(meta_va + mags_off);
    mag_count_ = cpus;
    for (size_t c = 0; c < mags(); ++c) mags_[c].lock.reset();

    size_t low_pages = 0, dma_pages = 0;
    each_segment([&](hal::PhysAddr s, hal::PhysAddr e) {
        const auto n = static_cast<size_t>((e - s) >> kPageShift);
        segments_[segment_count_++] = Segment{s, managed_pages_, n};
        if (s < dma_end) {
            const auto below = static_cast<size_t>((dma_end - s) >> kPageShift);
            dma_pages = managed_pages_ + (below < n ? below : n + 1u);
        }
        if (static_cast<uint64_t>(s) < low_end) {
            const uint64_t below = (low_end - s) >> kPageShift;
            low_pages = managed_pages_ + (below < n ? static_cast<size_t>(below) : n + 1u);
        }
        managed_pages_ += n + 1u;
    });
    dma_zone_ = Zone{.begin = 0, .end = dma_pages, .free = 0, .hint = {}};
    dma_end_ = dma_end;
    zones_[0] = Zone{.begin = dma_pages, .end = low_pages, .free = 0, .hint = {}};
    zones_[1] = Zone{.begin = low_pages, .end = managed_pages_, .free = 0, .hint = {}};
    for (Zone& zone : zones_) for (size_t& hint : zone.hint) hint = zone.begin;

    each_region([&](hal::PhysAddr s, hal::PhysAddr e) {
        const hal::PhysAddr before = e < meta_pa ? e : meta_pa, after = s > meta_end ? s : meta_end;
        if (s < before) set_range_free(index_of(s), static_cast<size_t>((before - s) >> kPageShift));
        if (after < e) set_range_free(index_of(after), static_cast<size_t>((e - after) >> kPageShift));
    });
    if (high_mem) low_reserve_ = (zones_[1].free < zones_[0].free ? zones_[1].free : zones_[0].free) / 8u;
    else if (zones_[1].free != 0) low_reserve_ = zones_[0].free / 4u;
    // (in flat memory there are no first touches, only small processes)
    const size_t most = (flat ? 256u << 10 : 16u << 20) / kPageSize;
    touch_reserve_ = free_pages_ / 16u < most ? free_pages_ / 16u : most;
}

size_t Pmm::alloc_batch_locked(hal::PhysAddr* out, size_t max_count, PageUse use) {
    if (!bitmap_) return 0;
    const ZoneOrder order = zone_order(max_count, use);
    size_t got = 0;
    for (size_t pass = 0; pass < order.n && got < max_count; ++pass) {
        Zone& z = zones_[order.zone[pass]];
        while (z.free != 0 && got < max_count) {
            const size_t idx = find_run(z, 1);
            set_used(idx);
            __atomic_store_n(&refcnt_[idx], 0u, __ATOMIC_RELAXED);
            out[got++] = addr_of(idx);
        }
    }
    if (got == 0 && zones_[0].free == 0 && zones_[1].free == 0 && dma_zone_.free != 0) {
        while (dma_zone_.free != 0 && got < max_count) {
            const size_t idx = find_run(dma_zone_, 1);
            set_used(idx);
            __atomic_store_n(&refcnt_[idx], 0u, __ATOMIC_RELAXED);
            out[got++] = addr_of(idx);
        }
    }
    return got;
}

void Pmm::free_batch_locked(const hal::PhysAddr* pages, size_t count) {
    for (size_t i = 0; i < count; ++i) {
        const size_t idx = index_of(pages[i]);
        if (idx != kNone && !is_free(idx)) set_free(idx);
    }
}

void Pmm::drain_per_cpu_caches() {
    if (shortage) shortage();
    hal::PhysAddr tmp[kPerCpuMagCap];
    for (size_t c = 0; c < mags(); ++c) {
        size_t n = 0;
        mags_[c].lock.lock();
        n = mags_[c].count;
        for (size_t i = 0; i < n; ++i) tmp[i] = mags_[c].pages[i];
        mags_[c].count = 0;
        mags_[c].lock.unlock();
        if (n > 0) {
            lock();
            free_batch_locked(tmp, n);
            unlock();
        }
    }
}

hal::PhysAddr Pmm::alloc_page(PageUse use) {
    if (!bitmap_) return 0;
    PerCpuMag& mag = mag_of(current_cpu_idx(), may_be_high(use));

    // Fast path: pop from this CPU's order-0 magazine without touching global Pmm::lock_.
    mag.lock.lock();
    if (mag.count > 0) {
        const hal::PhysAddr pa = mag.pages[--mag.count];
        mag.lock.unlock();
        hand_out(index_of(pa), 1, use);
        return pa;
    }
    mag.lock.unlock();

    // Slow path: refill a batch from the global bitmap.
    hal::PhysAddr batch[kPerCpuBatch];
    lock();
    size_t got = alloc_batch_locked(batch, kPerCpuBatch, use);
    unlock();
    if (got == 0) {
        // Global bitmap exhausted; reclaim pages cached on other CPUs and retry once.
        drain_per_cpu_caches();
        lock();
        got = alloc_batch_locked(batch, kPerCpuBatch, use);
        unlock();
        if (got == 0) return 0;
    }

    const hal::PhysAddr ret = batch[0];
    hand_out(index_of(ret), 1, use);

    if (got > 1) {
        hal::PhysAddr overflow[kPerCpuBatch];
        size_t ov = 0;
        mag.lock.lock();
        for (size_t i = 1; i < got; ++i) {
            if (mag.count < kPerCpuMagCap) {
                mag.pages[mag.count++] = batch[i];
            } else {
                overflow[ov++] = batch[i];
            }
        }
        mag.lock.unlock();
        if (ov > 0) {
            lock();
            free_batch_locked(overflow, ov);
            unlock();
        }
    }
    return ret;
}

// First run of num_pages in the zone, kNone without one. The caller takes it, so the hint moves past it.
size_t Pmm::find_run(Zone& z, size_t num_pages) {
    size_t order = 0;
    while (order + 1u < kOrders && (num_pages >> (order + 1u)) != 0) ++order;
    const size_t unit = static_cast<size_t>(1) << order;
    size_t run = 0, seen = kNone, idx = z.hint[order];
    while (idx < z.end) {
        const uint32_t w = bitmap_[idx / 32u] >> (idx % 32u);
        const size_t left = 32u - idx % 32u;
        size_t n; // equal bits from here on
        if (w == 0) {
            n = left;
            run = 0;
        } else if ((w & 1u) == 0) {
            n = static_cast<size_t>(__builtin_ctz(w));
            run = 0;
        } else {
            n = ~w == 0 ? 32u : static_cast<size_t>(__builtin_ctz(~w));
            if (n > z.end - idx) n = z.end - idx;
            run += n;
            if (run >= unit && seen == kNone) seen = idx + n - run;
            if (run >= num_pages) {
                const size_t start = idx + n - run;
                z.hint[order] = seen == start ? start + num_pages : seen;
                return start;
            }
        }
        idx += n;
    }
    z.hint[order] = seen == kNone ? z.end : seen;
    return kNone;
}

hal::PhysAddr Pmm::alloc_contiguous_locked(size_t num_pages, PageUse use) {
    if (!bitmap_ || num_pages > managed_pages_) return 0;
    const ZoneOrder order = zone_order(num_pages, use);
    for (size_t pass = 0; pass < order.n; ++pass) {
        Zone& z = zones_[order.zone[pass]];
        const size_t start = z.free >= num_pages ? find_run(z, num_pages) : kNone;
        if (start == kNone) continue;
        take_run(start, num_pages, use);
        return addr_of(start);
    }
    return 0;
}

hal::PhysAddr Pmm::alloc_contiguous(size_t num_pages, PageUse use) {
    if (num_pages == 0) return 0;
    if (num_pages == 1) return alloc_page(use);
    lock();
    hal::PhysAddr pa = alloc_contiguous_locked(num_pages, use);
    unlock();
    if (pa == 0) {
        drain_per_cpu_caches();
        lock();
        pa = alloc_contiguous_locked(num_pages, use);
        unlock();
    }
    return pa;
}

hal::PhysAddr Pmm::alloc_aligned(size_t num_pages, PageUse use) {
    auto all_free = [&](size_t idx, size_t end) {
        for (size_t n; idx < end; idx += n) {
            const size_t bit = idx % 32u;
            n = end - idx < 32u - bit ? end - idx : 32u - bit;
            if (~(bitmap_[idx / 32u] >> bit) << (32u - n)) return false;
        }
        return true;
    };
    auto try_aligned = [&]() -> hal::PhysAddr {
        hal::PhysAddr pa = 0;
        for (size_t i = segment_count_; pa == 0 && i-- != 0;) { // high memory first: devices may need the other
            const Segment& s = segments_[i];
            if (high_mem_ && (s.base >= high_mem_ ? !may_be_high(use) : !may_take_spared(num_pages, use))) continue;
            size_t at = static_cast<size_t>(0u - static_cast<size_t>(s.base >> kPageShift)) & (num_pages - 1u);
            while (at + num_pages <= s.pages && (s.first + at < dma_zone_.end || !all_free(s.first + at, s.first + at + num_pages))) at += num_pages;
            if (at + num_pages > s.pages) continue;
            take_run(s.first + at, num_pages, use);
            pa = addr_of(s.first + at);
        }
        return pa;
    };
    lock();
    hal::PhysAddr pa = try_aligned();
    unlock();
    if (pa == 0) {
        drain_per_cpu_caches();
        lock();
        pa = try_aligned();
        unlock();
    }
    return pa;
}

hal::PhysAddr Pmm::alloc_contiguous_below_locked(size_t num_pages, hal::PhysAddr max_pa, size_t boundary, PageUse use) {
    max_pa = reach_of(max_pa, use);
    const size_t spare = spared(max_pa, use);
    const hal::PhysAddr pa = run_below(num_pages, max_pa, boundary, use, spare);
    return pa || !spare || !may_take_spared(num_pages, use) ? pa : run_below(num_pages, max_pa, boundary, use, 0);
}

// First run that ends at or below max_pa, among the pages from index `first` on.
hal::PhysAddr Pmm::run_below(size_t num_pages, hal::PhysAddr max_pa, size_t boundary, PageUse use, size_t first) {
    if (!bitmap_ || num_pages > managed_pages_) return 0;
    const hal::PhysAddr bytes = static_cast<hal::PhysAddr>(num_pages) << kPageShift;
    const hal::PhysAddr mask = boundary != 0 && (boundary & (boundary - 1u)) == 0 ? ~static_cast<hal::PhysAddr>(boundary - 1u) : 0;
    for (size_t i = 0; i < segment_count_; ++i) {
        const Segment& s = segments_[i];
        size_t run = 0;
        for (size_t p = 0; p < s.pages;) {
            const size_t idx = s.first + p;
            const hal::PhysAddr end = s.base + (static_cast<hal::PhysAddr>(p + 1u) << kPageShift);
            if (end > max_pa) break;
            if (idx < first) {
                p = first - s.first;
                run = 0;
                continue;
            }
            if (bitmap_[idx / 32u] == 0u) {
                p += 32u - idx % 32u;
                run = 0;
                continue;
            }
            run = is_free(idx) ? run + 1u : 0;
            ++p;
            if (run < num_pages) continue;
            if (((end - bytes) & mask) == ((end - 1u) & mask)) {
                take_run(idx + 1u - num_pages, num_pages, use);
                return end - bytes;
            }
            run = num_pages - 1u; // crosses the boundary: try one page on
        }
    }
    return 0;
}

hal::PhysAddr Pmm::alloc_contiguous_below(size_t num_pages, hal::PhysAddr max_pa, size_t boundary, PageUse use) {
    if (num_pages == 0) return 0;
    lock();
    hal::PhysAddr pa = alloc_contiguous_below_locked(num_pages, max_pa, boundary, use);
    unlock();
    if (pa == 0) {
        drain_per_cpu_caches();
        lock();
        pa = alloc_contiguous_below_locked(num_pages, max_pa, boundary, use);
        unlock();
    }
    return pa;
}

size_t Pmm::find_page_below(hal::PhysAddr max_pa, size_t from) const {
    for (size_t i = 0; i < segment_count_ && segments_[i].base < max_pa; ++i) {
        const Segment& s = segments_[i];
        const size_t below = static_cast<size_t>((max_pa - s.base) >> kPageShift);
        const size_t end = s.first + (below < s.pages ? below : s.pages);
        for (size_t idx = from > s.first ? from : s.first; idx < end;) {
            const uint32_t w = bitmap_[idx / 32u] >> (idx % 32u);
            if (w & 1u) return idx;
            idx += w ? static_cast<size_t>(__builtin_ctz(w)) : 32u - idx % 32u;
        }
    }
    return kNone;
}

hal::PhysAddr Pmm::alloc_page_below(hal::PhysAddr max_pa, size_t& from, PageUse use) {
    if (!bitmap_) return 0;
    max_pa = reach_of(max_pa, use);
    for (size_t pass = 0; pass < 2; ++pass) {
        lock();
        const size_t spare = spared(max_pa, use);
        size_t idx = find_page_below(max_pa, from > spare ? from : spare);
        if (idx == kNone && from < spare && may_take_spared(1, use)) idx = find_page_below(max_pa, from);
        if (idx != kNone) take_run(idx, 1, use);
        unlock();
        if (idx != kNone) {
            from = idx + 1u;
            return addr_of(idx);
        }
        from = 0;
        if (pass == 0) drain_per_cpu_caches();
    }
    return 0;
}

bool Pmm::claim(hal::PhysAddr pa, size_t num_pages) {
    if (!bitmap_ || num_pages == 0) return false;
    lock();
    bool all = true;
    for (size_t i = 0; i < num_pages && all; ++i) {
        const size_t idx = index_of(pa + static_cast<hal::PhysAddr>(i) * kPageSize);
        all = idx != kNone && is_free(idx) && (i == 0 || idx == index_of(pa) + i);
    }
    if (all) take_run(index_of(pa), num_pages, PageUse::kKernel);
    unlock();
    return all;
}

void Pmm::free_contiguous(hal::PhysAddr pa, size_t num_pages) {
    for (size_t i = 0; i < num_pages; ++i) {
        free_page(pa + static_cast<hal::PhysAddr>(i) * kPageSize);
    }
}

bool Pmm::retain_page(hal::PhysAddr pa) {
    const size_t idx = index_of(pa);
    if (idx == kNone) return false;
    uint32_t rc = __atomic_load_n(&refcnt_[idx], __ATOMIC_ACQUIRE);
    for (;;) {
        if (rc == 0 || (rc & kMaxRefs) == kMaxRefs) return false;
        if (__atomic_compare_exchange_n(&refcnt_[idx], &rc, rc + 1u, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            return true;
        }
    }
}

uint32_t Pmm::ref_count(hal::PhysAddr pa) const {
    const size_t idx = index_of(pa);
    return idx == kNone ? 0 : __atomic_load_n(&refcnt_[idx], __ATOMIC_ACQUIRE) & kMaxRefs;
}

void Pmm::free_page(hal::PhysAddr pa) {
    const size_t idx = index_of(pa);
    if (idx == kNone) return;

    // Lock-free atomic refcount decrement; only recycle the page when 1 -> 0.
    uint32_t rc = __atomic_load_n(&refcnt_[idx], __ATOMIC_ACQUIRE);
    for (;;) {
        if (rc == 0) return;
        const uint32_t left = (rc & kMaxRefs) > 1u ? rc - 1u : 0u;
        if (__atomic_compare_exchange_n(&refcnt_[idx], &rc, left, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            break;
        }
    }
    if ((rc & kMaxRefs) > 1u) return;
    __atomic_fetch_sub(&used_[rc >> kUseShift], 1u, __ATOMIC_RELAXED);

    if (idx < dma_zone_.end) {
        lock();
        set_free(idx);
        __atomic_fetch_add(&free_pages_, 1u, __ATOMIC_RELAXED);
        unlock();
        return;
    }

    PerCpuMag& mag = mag_of(current_cpu_idx(), pa >= high_mem_);

    // Fast path: push to this CPU's order-0 magazine without touching global Pmm::lock_.
    mag.lock.lock();
    if (mag.count < kPerCpuMagCap) {
        mag.pages[mag.count++] = pa;
        __atomic_fetch_add(&free_pages_, 1u, __ATOMIC_RELAXED);
        mag.lock.unlock();
        return;
    }

    // Magazine full: spill half + pa back to the global bitmap under Pmm::lock_.
    hal::PhysAddr spill[kPerCpuBatch + 1];
    size_t n = 0;
    while (n < kPerCpuBatch && mag.count > 0) {
        spill[n++] = mag.pages[--mag.count];
    }
    mag.lock.unlock();
    spill[n++] = pa;

    lock();
    free_batch_locked(spill, n);
    __atomic_fetch_add(&free_pages_, 1u, __ATOMIC_RELAXED);
    unlock();
}

} // namespace kern
