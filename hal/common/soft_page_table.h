// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Page table of one address space for CPUs whose hardware table is only a cache of translations, as the hashed
// one of PowerPC is. Two levels of 4 KiB tables from the kernel's allocator map up to 262144 pages.
#pragma once

#include "hal/hal.h"

namespace hal {

class SoftPageTable {
public:
    using ToVirt = uintptr_t (*)(PhysAddr); // 0 for physical pages the kernel cannot reach
    static constexpr size_t kFan = 4096 / sizeof(uint64_t), kMaxPages = kFan * kFan;

    bool init(const KernelCallbacks* cb, ToVirt to_virt) { return (root_ = page(cb, to_virt)) != 0; }

    void release(const KernelCallbacks* cb, ToVirt to_virt) {
        if (!root_) return;
        const uint64_t* const root = table(root_, to_virt);
        for (size_t i = 0; i < kFan; ++i)
            if (root[i]) cb->free_pt_page(static_cast<PhysAddr>(root[i]));
        cb->free_pt_page(root_);
        root_ = 0;
    }

    PhysAddr root() const { return root_; }

    // The entry of a page, in the format of the HAL; 0 = not mapped.
    uint64_t get(size_t idx, ToVirt to_virt) const {
        if (!root_ || idx >= kMaxPages) return 0;
        const uint64_t leaf = __atomic_load_n(&table(root_, to_virt)[idx / kFan], __ATOMIC_ACQUIRE);
        return leaf ? __atomic_load_n(&table(static_cast<PhysAddr>(leaf), to_virt)[idx % kFan], __ATOMIC_ACQUIRE) : 0;
    }

    // Returns false when there is no memory for the table.
    bool set(size_t idx, uint64_t entry, const KernelCallbacks* cb, ToVirt to_virt) {
        if (!root_ || idx >= kMaxPages) return false;
        uint64_t* const slot = &table(root_, to_virt)[idx / kFan];
        uint64_t leaf = __atomic_load_n(slot, __ATOMIC_ACQUIRE);
        if (!leaf) {
            if (!entry) return true;
            const PhysAddr pa = page(cb, to_virt);
            if (!pa) return false;
            uint64_t expected = 0;
            if (!__atomic_compare_exchange_n(slot, &expected, static_cast<uint64_t>(pa), false,
                                             __ATOMIC_RELEASE, __ATOMIC_ACQUIRE)) {
                cb->free_pt_page(pa);
                leaf = expected;
            } else {
                leaf = static_cast<uint64_t>(pa);
            }
        }
        __atomic_store_n(&table(static_cast<PhysAddr>(leaf), to_virt)[idx % kFan], entry, __ATOMIC_RELEASE);
        return true;
    }

    // fn(index, entry) for each mapped page.
    template <typename Fn>
    void for_each(ToVirt to_virt, Fn fn) const {
        for (size_t i = 0; root_ && i < kFan; ++i) {
            const uint64_t leaf = __atomic_load_n(&table(root_, to_virt)[i], __ATOMIC_ACQUIRE);
            for (size_t j = 0; leaf && j < kFan; ++j)
                if (const uint64_t e = __atomic_load_n(&table(static_cast<PhysAddr>(leaf), to_virt)[j], __ATOMIC_ACQUIRE))
                    fn(i * kFan + j, e);
        }
    }

private:
    static uint64_t* table(PhysAddr pa, ToVirt to_virt) { return reinterpret_cast<uint64_t*>(to_virt(pa)); }

    static PhysAddr page(const KernelCallbacks* cb, ToVirt to_virt) {
        const PhysAddr pa = cb && cb->alloc_pt_page ? cb->alloc_pt_page() : 0;
        if (!pa) return 0;
        if (!to_virt(pa)) return cb->free_pt_page(pa), 0;
        for (size_t i = 0; i < kFan; ++i) table(pa, to_virt)[i] = 0;
        return pa;
    }

    PhysAddr root_ = 0;
};

} // namespace hal
