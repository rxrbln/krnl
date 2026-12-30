// Growable PMM-backed array for trivially copyable kernel records
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "pmm.h"

namespace kern {

struct PageHeap {
    static inline Pmm* pmm = nullptr;
    static inline uintptr_t direct_base = 0;
    static inline hal::PhysAddr high_mem = 0;
    static inline void* (*high_page)(hal::PhysAddr pa) = nullptr;

    // Memory the kernel took for itself is always in the direct map.
    static bool direct(hal::PhysAddr pa) { return !high_mem || pa < high_mem; }

    // For pages of any use. The address of one outside of the direct map is good until this CPU asks for the next.
    static void* ptr(hal::PhysAddr pa) {
        return direct(pa) ? reinterpret_cast<void*>(direct_base + static_cast<uintptr_t>(pa)) : high_page(pa);
    }
};

// Constant-initialisable (no static constructor); storage doubles in whole pages on demand.
template <typename T>
class Vec {
public:
    size_t size() const { return size_; }
    bool empty() const { return size_ == 0; }
    T& operator[](size_t i) { return data_[i]; }
    const T& operator[](size_t i) const { return data_[i]; }
    T* begin() { return data_; }
    T* end() { return data_ + size_; }
    const T* begin() const { return data_; }
    const T* end() const { return data_ + size_; }

    T* push_back(const T& v) {
        if (size_ == cap_ && !grow(size_ + 1u)) return nullptr;
        data_[size_] = v;
        return &data_[size_++];
    }

    // Inserts before index i (i <= size()); returns nullptr when out of memory.
    T* insert(size_t i, const T& v) {
        if (i > size_) return nullptr;
        if (size_ == cap_ && !grow(size_ + 1u)) return nullptr;
        for (size_t j = size_; j > i; --j) data_[j] = data_[j - 1];
        data_[i] = v;
        ++size_;
        return &data_[i];
    }

    bool reserve(size_t n) { return n <= cap_ || grow(n); }

    void erase(size_t i) {
        if (i >= size_) return;
        for (size_t j = i + 1; j < size_; ++j) data_[j - 1] = data_[j];
        --size_;
    }

    void truncate(size_t n) {
        if (n < size_) size_ = n;
    }

    void clear() { size_ = 0; }

    // Exchanges the storage of two vectors
    void swap(Vec& o) {
        Vec t = *this;
        *this = o, o = t;
    }

    // Returns the storage pages; the vector is empty and reusable afterwards.
    void release() {
        if (pa_ != 0 && PageHeap::pmm) PageHeap::pmm->free_contiguous(pa_, pages_);
        data_ = nullptr;
        size_ = cap_ = pages_ = 0;
        pa_ = 0;
    }

private:
    bool grow(size_t need) {
        Pmm* pmm = PageHeap::pmm;
        if (!pmm || need > (~static_cast<size_t>(0)) / sizeof(T)) return false;
        const size_t bytes = need * sizeof(T);
        if (bytes > (~static_cast<size_t>(0)) - (Pmm::kPageSize - 1u)) return false;
        const size_t need_pages = (bytes + Pmm::kPageSize - 1u) / Pmm::kPageSize;
        if (need_pages == 0 || need_pages > (~static_cast<size_t>(0)) / Pmm::kPageSize) return false;
        size_t pages = pages_ ? (pages_ > (~static_cast<size_t>(0)) / 2u ? need_pages : pages_ * 2u) : 1u;
        while (pages < need_pages) {
            if (pages > (~static_cast<size_t>(0)) / 2u) {
                pages = need_pages;
                break;
            }
            pages *= 2u;
        }
        if (pages > (~static_cast<size_t>(0)) / Pmm::kPageSize) pages = need_pages;
        const hal::PhysAddr pa = pmm->alloc_contiguous(pages);
        if (pa == 0) return false;
#if __SIZEOF_POINTER__ == 4
        if (pa + static_cast<uint64_t>(pages) * Pmm::kPageSize > 0xFFFFFFFFULL) {
            pmm->free_contiguous(pa, pages);
            return false;
        }
#endif
        T* nd = reinterpret_cast<T*>(PageHeap::direct_base + static_cast<uintptr_t>(pa));
        for (size_t i = 0; i < size_; ++i) nd[i] = data_[i];
        if (pa_ != 0) pmm->free_contiguous(pa_, pages_);
        data_ = nd;
        pa_ = pa;
        pages_ = pages;
        cap_ = pages * Pmm::kPageSize / sizeof(T);
        return true;
    }

    T* data_ = nullptr;
    size_t size_ = 0;
    size_t cap_ = 0;
    hal::PhysAddr pa_ = 0;
    size_t pages_ = 0;
};

} // namespace kern
