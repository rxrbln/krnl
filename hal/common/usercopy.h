// Shared page-walking copy_from_user/copy_to_user and physical memory copy/zero helpers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hal/hal.h"

namespace hal {

template <typename PhysPtrFn>
inline void phys_write_bytes(PhysAddr pa, const void* src, size_t len, PhysPtrFn phys_ptr) {
    memcpy(reinterpret_cast<void*>(phys_ptr(pa)), src, len);
}

template <typename PhysPtrFn>
inline void phys_zero_bytes(PhysAddr pa, size_t len, PhysPtrFn phys_ptr) {
    memset(reinterpret_cast<void*>(phys_ptr(pa)), 0, len);
}

// Calls fn(address, bytes) for each page of a physical range, where phys_ptr is good for one page at a time.
template <size_t PageSize = 4096u, typename PhysPtrFn, typename Fn>
inline void each_phys_page(PhysAddr pa, size_t len, PhysPtrFn phys_ptr, Fn fn) {
    while (len != 0) {
        size_t chunk = PageSize - static_cast<size_t>(pa & (PageSize - 1u));
        if (chunk > len) chunk = len;
        fn(phys_ptr(pa), chunk);
        pa += chunk;
        len -= chunk;
    }
}

inline bool user_range_valid(VirtAddr addr, size_t len, VirtAddr base, size_t size) {
    const VirtAddr end = base + size;
    return addr >= base && addr <= end && len <= end - addr;
}

struct DefaultCopy {
    void operator()(void* dst, const void* src, size_t len) const {
        memcpy(dst, src, len);
    }
};

template <size_t PageSize = 4096u, typename TranslateFn, typename PhysPtrFn, typename CopyFn = DefaultCopy>
inline bool copy_from_user_pages(void* dst, VirtAddr src_va, size_t len, TranslateFn translate, PhysPtrFn phys_ptr,
                                 CopyFn copy = {}) {
    auto* out = static_cast<uint8_t*>(dst);
    size_t done = 0;
    while (done < len) {
        const VirtAddr va = src_va + done;
        PhysAddr pa = 0;
        if (!translate(va, false, &pa)) return false;
        const size_t off = static_cast<size_t>(va & (PageSize - 1u));
        size_t chunk = PageSize - off;
        if (chunk > len - done) chunk = len - done;
        copy(out + done, reinterpret_cast<const void*>(phys_ptr(pa + off)), chunk);
        done += chunk;
    }
    return true;
}

template <size_t PageSize = 4096u, typename TranslateFn, typename PhysPtrFn, typename CopyFn = DefaultCopy>
inline bool copy_to_user_pages(VirtAddr dst_va, const void* src, size_t len, TranslateFn translate, PhysPtrFn phys_ptr,
                               CopyFn copy = {}) {
    const auto* in = static_cast<const uint8_t*>(src);
    size_t done = 0;
    while (done < len) {
        const VirtAddr va = dst_va + done;
        PhysAddr pa = 0;
        if (!translate(va, true, &pa)) return false;
        const size_t off = static_cast<size_t>(va & (PageSize - 1u));
        size_t chunk = PageSize - off;
        if (chunk > len - done) chunk = len - done;
        copy(reinterpret_cast<void*>(phys_ptr(pa + off)), in + done, chunk);
        done += chunk;
    }
    return true;
}

} // namespace hal
