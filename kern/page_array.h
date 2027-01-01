// Dynamically PMM-backed page ownership array for ELF loading and tasks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hal/hal.h"
#include "pmm.h"
#include "vec.h"

namespace kern {

struct PageEntry {
    hal::PhysAddr pa;
    hal::VirtAddr va;
    uint8_t flags;
    uint8_t dma; // 1 = the process knows its bus address
};

// Dynamically-growing array of PageEntry backed by contiguous PMM pages.
// Plain value type with explicit clear(Pmm&) / transfer_from(Pmm&, PageArray&)
// so it can be embedded in Task (.bss) and returned by value in ElfLoadResult.
class PageArray {
public:
    void init() {
        data_ = nullptr;
        meta_pa_ = 0;
        meta_pages_ = 0;
        count_ = 0;
        cap_ = 0;
    }

    void clear(Pmm& pmm) {
        if (meta_pa_ != 0 && meta_pages_ > 0) {
            pmm.free_contiguous(meta_pa_, meta_pages_);
        }
        init();
    }

    void free_all_and_clear(Pmm& pmm) {
        for (size_t i = 0; i < count_; ++i) {
            if (data_[i].pa != 0) {
                pmm.free_page(data_[i].pa);
                data_[i].pa = 0;
            }
        }
        clear(pmm);
    }

    void free_all_but_dma(Pmm& pmm) {
        size_t kept = 0;
        for (size_t i = 0; i < count_; ++i) {
            if (data_[i].pa != 0 && data_[i].dma) data_[kept++] = data_[i];
            else if (data_[i].pa != 0) pmm.free_page(data_[i].pa);
        }
        count_ = kept;
    }

    bool reserve(Pmm& pmm, size_t needed) {
        if (needed <= cap_) return true;
        if (needed > (~static_cast<size_t>(0)) / sizeof(PageEntry)) return false;
        const size_t req_bytes = needed * sizeof(PageEntry);
        const size_t req_pages = (req_bytes + Pmm::kPageSize - 1u) / Pmm::kPageSize;
        if (req_pages == 0 || req_pages > pmm.managed_pages()) return false;
        size_t alloc_pages = (meta_pages_ > 0) ? (meta_pages_ * 2u) : 1u;
        while (alloc_pages < req_pages) {
            if (alloc_pages > (~static_cast<size_t>(0)) / 2u) {
                alloc_pages = req_pages;
                break;
            }
            alloc_pages *= 2u;
        }
        if (alloc_pages > pmm.managed_pages()) alloc_pages = req_pages;
        hal::PhysAddr new_pa = pmm.alloc_contiguous(alloc_pages);
        if (new_pa == 0 && alloc_pages > req_pages) {
            alloc_pages = req_pages;
            new_pa = pmm.alloc_contiguous(alloc_pages);
        }
        if (new_pa == 0) return false;
#if __SIZEOF_POINTER__ == 4
        if (new_pa + static_cast<uint64_t>(alloc_pages) * Pmm::kPageSize > 0xFFFFFFFFULL) {
            pmm.free_contiguous(new_pa, alloc_pages);
            return false;
        }
#endif
        PageEntry* new_data = phys_to_ptr(new_pa);
        for (size_t i = 0; i < count_; ++i) {
            new_data[i] = data_[i];
        }
        if (meta_pa_ != 0 && meta_pages_ > 0) {
            pmm.free_contiguous(meta_pa_, meta_pages_);
        }
        data_ = new_data;
        meta_pa_ = new_pa;
        meta_pages_ = alloc_pages;
        cap_ = (alloc_pages * Pmm::kPageSize) / sizeof(PageEntry);
        return true;
    }

    bool push(Pmm& pmm, hal::PhysAddr pa, hal::VirtAddr va, uint8_t flags, uint8_t dma = 0) {
        if (count_ >= cap_ && !reserve(pmm, count_ + 1u)) return false;
        data_[count_] = PageEntry{pa, va, flags, dma};
        ++count_;
        return true;
    }

    bool insert_by_va(Pmm& pmm, hal::PhysAddr pa, hal::VirtAddr va, uint8_t flags) {
        if (count_ >= cap_ && !reserve(pmm, count_ + 1u)) return false;
        size_t at = count_;
        while (at > 0 && data_[at - 1].va > va) {
            data_[at] = data_[at - 1];
            --at;
        }
        data_[at] = PageEntry{pa, va, flags, 0};
        ++count_;
        return true;
    }

    size_t find_by_va(hal::VirtAddr va) const {
        size_t lo = 0, hi = count_;
        while (lo < hi) {
            const size_t mid = lo + (hi - lo) / 2;
            if (data_[mid].va < va) lo = mid + 1;
            else hi = mid;
        }
        return lo < count_ && data_[lo].va == va ? lo : count_;
    }

    void pop() {
        if (count_ > 0) --count_;
    }

    void truncate(size_t new_count) {
        if (new_count < count_) count_ = new_count;
    }

    void transfer_from(Pmm& pmm, PageArray& other) {
        if (&other == this) return;
        clear(pmm);
        data_ = other.data_;
        meta_pa_ = other.meta_pa_;
        meta_pages_ = other.meta_pages_;
        count_ = other.count_;
        cap_ = other.cap_;
        other.init();
    }

    size_t size() const { return count_; }
    size_t capacity() const { return cap_; }
    bool empty() const { return count_ == 0; }
    PageEntry& operator[](size_t i) { return data_[i]; }
    const PageEntry& operator[](size_t i) const { return data_[i]; }

private:
    static PageEntry* phys_to_ptr(hal::PhysAddr pa) {
        return reinterpret_cast<PageEntry*>(PageHeap::direct_base + static_cast<uintptr_t>(pa));
    }

    PageEntry* data_;
    hal::PhysAddr meta_pa_;
    size_t meta_pages_;
    size_t count_;
    size_t cap_;
};

} // namespace kern
