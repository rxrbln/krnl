// Boot-time memory and per-CPU records shared by the HALs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// CPU ids are dense: 0 is the boot CPU, the others follow the firmware's order. Records are sized by the
// CPU count found at boot and taken from the memory map before the kernel sees it.
#pragma once

#include "hal/hal.h"

namespace hal {

// Memory map found at boot. Neighbouring ranges are joined; when the list is full it moves to a larger place
// taken from the memory it describes.
class MemMap {
public:
    // reach: end of the memory the CPU can access while the map is built, through pointers at direct + address.
    explicit constexpr MemMap(uint64_t reach, uintptr_t direct = 0) : reach_(reach), direct_(direct) {}
    void set_direct(uintptr_t direct) { direct_ = direct; }

    MemRegion* begin() { return regions_; }
    MemRegion* end() { return regions_ + count_; }
    uint32_t count() const { return count_; }
    const MemRegion* alloc_regions() const { return allocs_; }
    uint32_t alloc_count() const { return alloc_count_; }
    void clear() { count_ = 0; }
    uint64_t lost() const { return lost_; } // bytes that could not be recorded

    void add(uint64_t base, uint64_t size) {
        if (size == 0) return;
        for (uint32_t i = 0; i < count_;) { // a range can join two others
            const MemRegion r = regions_[i];
            if (base + size != r.base && base != r.base + r.size) {
                ++i;
                continue;
            }
            base = base < r.base ? base : r.base;
            size += r.size;
            regions_[i] = regions_[--count_];
            i = 0;
        }
        if (count_ == cap_ && !grow()) {
            lost_ += size;
            return;
        }
        regions_[count_++] = MemRegion{.base = base, .size = size, .kind = kMemUsable, .reserved = 0};
    }

    // Takes zeroed pages below limit from the region with the most room there; nullptr when none fits.
    void* alloc(size_t bytes, uint64_t limit, size_t page = 4096) {
        const uint64_t mask = page - 1u, size = (static_cast<uint64_t>(bytes) + mask) & ~mask;
        MemRegion* best = nullptr;
        uint64_t most = size + 2u * page;
        for (MemRegion& r : *this) {
            const uint64_t end = r.base + r.size < limit ? r.base + r.size : limit;
            if (r.base >= end || end - r.base < most) continue;
            best = &r;
            most = end - r.base + 1u;
        }
        if (!best || size == 0) return nullptr;
        const uint64_t end = best->base + best->size;
        if (end <= limit) {
            const uint64_t pa = (end & ~mask) - size;
            best->size = pa - best->base;
            return zeroed(pa, size);
        }
        const uint64_t pa = (best->base + mask) & ~mask; // from the front of a region that crosses the limit
        best->base = pa + size;
        best->size = end - best->base;
        return zeroed(pa, size);
    }

    // Removes [base, base + size), splitting the region around it.
    void reserve(uint64_t base, uint64_t size, size_t page = 4096) {
        if (size == 0) return;
        const uint64_t mask = static_cast<uint64_t>(page - 1u);
        const uint64_t lo = base & ~mask;
        const uint64_t max_hi = ~uint64_t{0} & ~mask;
        const uint64_t hi = (base >= max_hi || size > max_hi - base)
            ? max_hi
            : ((base + size + mask) & ~mask);
        for (uint32_t i = 0; i < count_;) {
            const uint64_t start = regions_[i].base, end = start + regions_[i].size;
            if (lo >= end || hi <= start) {
                ++i;
                continue;
            }
            regions_[i].size = lo > start ? lo - start : 0;
            if (hi < end) add(hi, end - hi), i = 0; // moves entries
            else ++i;
        }
    }

    // Drops everything from limit on.
    void clip(uint64_t limit) {
        for (MemRegion& r : *this) {
            const uint64_t end = r.base + r.size;
            if (end <= limit) continue;
            lost_ += end - (r.base > limit ? r.base : limit);
            r.size = r.base < limit ? limit - r.base : 0;
        }
    }

private:
    void* zeroed(uint64_t pa, uint64_t size) {
        record_alloc(pa, size);
        auto* p = reinterpret_cast<uint8_t*>(direct_ + static_cast<uintptr_t>(pa));
        for (uint64_t i = 0; i < size; ++i) p[i] = 0;
        return p;
    }

    void record_alloc(uint64_t pa, uint64_t size) {
        if (size == 0) return;
        for (uint32_t i = 0; i < alloc_count_; ++i) {
            if (allocs_[i].base + allocs_[i].size == pa) {
                allocs_[i].size += size;
                return;
            }
            if (pa + size == allocs_[i].base) {
                allocs_[i].base = pa;
                allocs_[i].size += size;
                return;
            }
        }
        if (alloc_count_ < 64u) {
            allocs_[alloc_count_++] = MemRegion{.base = pa, .size = size, .kind = kMemReserved, .reserved = 0};
        }
    }

    bool grow() {
        constexpr uint64_t kPage = 8192; // the largest page size in use
        const uint64_t size = (2u * cap_ * sizeof(MemRegion) + kPage - 1u) & ~(kPage - 1u);
        for (MemRegion& r : *this) {
            const uint64_t pa = (r.base + kPage - 1u) & ~(kPage - 1u);
            if (pa + size > reach_ || pa + size >= r.base + r.size) continue;
            auto* to = static_cast<MemRegion*>(zeroed(pa, size));
            r.size -= pa + size - r.base;
            r.base = pa + size;
            for (uint32_t i = 0; i < count_; ++i) to[i] = regions_[i];
            regions_ = to;
            cap_ = static_cast<uint32_t>(size / sizeof(MemRegion));
            return true;
        }
        return false;
    }

    MemRegion first_[16]{};
    MemRegion allocs_[64]{};
    MemRegion* regions_ = first_;
    uint32_t count_ = 0, cap_ = 16, alloc_count_ = 0;
    uint64_t reach_, lost_ = 0;
    uintptr_t direct_;
};

// One T per CPU: the boot CPU's is static, the rest is one block from the memory map.
template <typename T>
class PerCpu {
public:
    T& operator[](CpuId cpu) { return cpu == 0 ? boot_ : more_[cpu - 1u]; }
    uint32_t count() const { return extra_ + 1u; }
    bool has(CpuId cpu) const { return cpu <= extra_; }

    // Grows to n CPUs; init(cpu, record) runs for each new, zeroed record.
    template <typename Init>
    bool grow(uint32_t n, MemMap& map, uint64_t limit, Init init) {
        if (n <= 1u || extra_ != 0u) return n <= extra_ + 1u;
        void* p = map.alloc(sizeof(T) * static_cast<size_t>(n - 1u), limit);
        if (!p) return false;
        more_ = static_cast<T*>(p);
        for (uint32_t c = 1; c < n; ++c) init(c, more_[c - 1u]);
        extra_ = n - 1u;
        return true;
    }

private:
    T boot_{};
    T* more_ = nullptr;
    uint32_t extra_ = 0;
};

// Stale-entry tracking for tagged TLBs: every change of an address space takes a new global generation,
// and a CPU must flush a tag unless it already flushed that generation. Slots are shared between tags:
// generations are unique, so a collision only costs a flush.
class TlbGenerations {
public:
    static uint64_t next() { return __atomic_add_fetch(&g_next_, 1u, __ATOMIC_ACQ_REL); }
    // True when the CPU must flush the tag; gen is the address space's current generation.
    bool take(AspaceId id, uint64_t gen) {
        uint64_t& s = seen_[id % kSlots];
        if (s == gen) return false;
        s = gen;
        return true;
    }
    // The calling CPU invalidated the changed page itself: prev -> gen needs no flush here.
    void advance(AspaceId id, uint64_t prev, uint64_t gen) {
        uint64_t& s = seen_[id % kSlots];
        if (s == prev) s = gen;
    }

private:
    static constexpr size_t kSlots = 64;
    static inline uint64_t g_next_ = 0;
    uint64_t seen_[kSlots]{};
};

} // namespace hal
