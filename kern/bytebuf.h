// Runtime-sized byte buffer for per-task strings (argv, environment, cwd)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "vec.h"

namespace kern {

// Short contents live inline; longer ones move to whole PMM pages that grow on
// demand, so there is no fixed size cap. The type is trivial: an all-zero object
// (.bss) is a valid empty buffer, and the owner calls release() before it forgets
// the object. Copies alias the heap pages, so copy contents with assign(other).
class ByteBuf {
public:
    static constexpr size_t kInline = 47;

    const char* data() const { return heap_ ? heap_ : inline_; }
    char* data() { return heap_ ? heap_ : inline_; }
    size_t size() const { return len_; }
    bool empty() const { return len_ == 0; }

    // Ensures room for n bytes plus a NUL terminator, keeping the contents.
    bool reserve(size_t n) {
        if (n < capacity()) return true;
        Pmm* pmm = PageHeap::pmm;
        constexpr size_t kMaxPages = ((~static_cast<size_t>(0)) / 2u) / Pmm::kPageSize;
        if (!pmm || n >= kMaxPages * Pmm::kPageSize) return false;
        const size_t need_pages = (n / Pmm::kPageSize) + 1u;
        size_t pages = pages_ ? pages_ : 1u;
        while (pages < need_pages) {
            if (pages > kMaxPages / 2u) { pages = need_pages; break; }
            pages *= 2u;
        }
        const hal::PhysAddr pa = pmm->alloc_contiguous(pages);
        if (pa == 0) return false;
#if __SIZEOF_POINTER__ == 4
        if (pa + static_cast<uint64_t>(pages) * Pmm::kPageSize > 0xFFFFFFFFULL) {
            pmm->free_contiguous(pa, pages);
            return false;
        }
#endif
        char* nd = reinterpret_cast<char*>(PageHeap::direct_base + static_cast<uintptr_t>(pa));
        const char* od = data();
        for (size_t i = 0; i < len_; ++i) nd[i] = od[i];
        nd[len_] = '\0';
        free_heap();
        heap_ = nd;
        pa_ = pa;
        pages_ = pages;
        return true;
    }

    // Replaces the contents; on allocation failure the old contents stay.
    bool assign(const char* s, size_t n) {
        if (n >= capacity() && !grow_empty(n)) return false;
        char* d = data();
        for (size_t i = 0; i < n; ++i) d[i] = s[i];
        d[n] = '\0';
        len_ = n;
        return true;
    }
    bool assign(const ByteBuf& other) {
        if (&other == this) return true;
        return assign(other.data(), other.size());
    }

    // Sets the length after the caller filled data()[0..n) (needs reserve(n) first).
    void set_size(size_t n) {
        len_ = n;
        data()[n] = '\0';
    }

    void clear() { set_size(0); }

    // Returns any heap pages and leaves an empty buffer.
    void release() {
        free_heap();
        len_ = 0;
        inline_[0] = '\0';
    }

private:
    size_t capacity() const { return heap_ ? pages_ * Pmm::kPageSize : kInline + 1; }

    // Like reserve() without copying the old contents (they are about to be replaced).
    bool grow_empty(size_t n) {
        const size_t keep = len_;
        len_ = 0;
        const bool ok = reserve(n);
        if (!ok) len_ = keep;
        return ok;
    }

    void free_heap() {
        if (heap_ && PageHeap::pmm) PageHeap::pmm->free_contiguous(pa_, pages_);
        heap_ = nullptr;
        pa_ = 0;
        pages_ = 0;
    }

    char* heap_;
    hal::PhysAddr pa_;
    size_t pages_;
    size_t len_;
    char inline_[kInline + 1];
};

} // namespace kern
