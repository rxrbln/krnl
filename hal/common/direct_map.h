// Kernel map of all RAM for CPUs with 4 KiB pages and 512-entry tables
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "percpu.h"

namespace hal {

// Maps [base, end) from first_gib on; top has one entry per 512 GiB. Gigabytes only partly RAM get 2 MiB entries,
// so nothing else is mapped. New tables come from below table_limit; returns where they ran out, or end.
// Fmt: table(pa), block(pa) make entries, next(entry) is the table behind one or nullptr, phys(table) its address,
// kGiant allows 1 GiB blocks.
template <typename Fmt>
uint64_t map_direct_range(MemMap& mem, uint64_t* top, uint64_t base, uint64_t end, uint64_t first_gib, uint64_t table_limit, const Fmt& fmt) {
    constexpr uint64_t kGiB = 1ULL << 30, kBlock = 2ULL << 20;
    auto below = [&](uint64_t& entry) {
        uint64_t* t = fmt.next(entry);
        if (!t && (t = static_cast<uint64_t*>(mem.alloc(4096, table_limit)))) entry = fmt.table(fmt.phys(t));
        return t;
    };
    for (uint64_t pa = base & ~(kBlock - 1u); pa < end; pa = (pa & ~(kGiB - 1u)) + kGiB) {
        if ((pa >> 30) < first_gib) continue;
        uint64_t* gibs = below(top[pa >> 39]);
        if (!gibs) return pa;
        uint64_t& gib = gibs[(pa >> 30) & 511u];
        if (fmt.kGiant && (pa & (kGiB - 1u)) == 0 && end - pa >= kGiB) {
            gib = fmt.block(pa);
            continue;
        }
        uint64_t* blocks = below(gib);
        if (!blocks) return pa;
        for (uint64_t b = pa; b < end && (b >> 30) == (pa >> 30); b += kBlock) blocks[(b >> 21) & 511u] = fmt.block(b);
    }
    return end;
}

// Maps all RAM of mem. What stays without a table is dropped from it.
template <typename Fmt>
void map_direct(MemMap& mem, uint64_t* top, uint64_t first_gib, uint64_t table_limit, const Fmt& fmt) {
    for (uint32_t i = 0; i < mem.count(); ++i) {
        const uint64_t base = mem.begin()[i].base, end = base + mem.begin()[i].size;
        if (const uint64_t to = map_direct_range(mem, top, base, end, first_gib, table_limit, fmt); to < end) return mem.clip(to);
    }
}

// Whether pa is mapped by top.
template <typename Fmt>
bool direct_mapped(const uint64_t* top, uint64_t pa, const Fmt& fmt) {
    const uint64_t* t = fmt.next(top[pa >> 39]);
    if (!t) return false;
    const uint64_t gib = t[(pa >> 30) & 511u];
    if (!fmt.valid(gib)) return false;
    const uint64_t* b = fmt.next(gib);
    return !b || fmt.valid(b[(pa >> 21) & 511u]);
}

} // namespace hal
