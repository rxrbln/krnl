// vrtl: the memory above the first megabyte and its 64 KiB, which XMS and DPMI give to DOS programs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "high_memory.h"

#include "libc/string.h"
#include "machine.h"

#include <algorithm>

namespace vrtl {

uint32_t HighMemory::allocate(uint64_t bytes, Owner owner) {
    if (!bytes || bytes > 0xFFFFF000u) return 0;
    bytes = (bytes + kPage - 1u) & ~uint64_t{kPage - 1u};
    const uint64_t limit = _vm.ram_low_size();
    if (bytes > limit) return 0;
    uint64_t at = kRealMemory;
    size_t i = 0;
    for (; i < _blocks.size() && _blocks[i].base - at < bytes; ++i) at = uint64_t{_blocks[i].base} + _blocks[i].size;
    if (i == _blocks.size() && (at > limit || limit - at < bytes)) return 0;
    _blocks.insert(_blocks.begin() + static_cast<ptrdiff_t>(i), Block{static_cast<uint32_t>(at), static_cast<uint32_t>(bytes), owner});
    return static_cast<uint32_t>(at);
}

uint32_t HighMemory::allocate_at(uint32_t addr, uint64_t bytes, Owner owner) {
    if (!bytes || bytes > 0xFFFFF000u || (addr & (kPage - 1u)) != 0u || addr < kRealMemory) return 0;
    bytes = (bytes + kPage - 1u) & ~uint64_t{kPage - 1u};
    const uint64_t limit = _vm.ram_low_size();
    if (uint64_t{addr} > limit || bytes > limit - addr) return 0;
    const uint64_t req_end = uint64_t{addr} + bytes;
    const auto it = std::lower_bound(_blocks.begin(), _blocks.end(), addr, [](const Block& b, uint32_t a) { return b.base < a; });
    if (it != _blocks.begin()) {
        const Block& prev = *(it - 1);
        if (uint64_t{prev.base} + prev.size > addr) return 0;
    }
    if (it != _blocks.end() && it->base < req_end) return 0;
    _blocks.insert(it, Block{addr, static_cast<uint32_t>(bytes), owner});
    return addr;
}

size_t HighMemory::find(uint32_t base) const {
    const auto it = std::lower_bound(_blocks.begin(), _blocks.end(), base, [](const Block& b, uint32_t a) { return b.base < a; });
    if (it != _blocks.end() && it->base == base) return static_cast<size_t>(it - _blocks.begin());
    return _blocks.size();
}

bool HighMemory::owns(uint32_t base, Owner owner) const {
    const size_t i = find(base);
    return i < _blocks.size() && _blocks[i].owner == owner;
}

bool HighMemory::free(uint32_t base) {
    const size_t i = find(base);
    if (i == _blocks.size()) return false;
    _blocks.erase(_blocks.begin() + static_cast<ptrdiff_t>(i));
    return true;
}

void HighMemory::free_all(Owner owner) {
    size_t kept = 0;
    for (const Block& b : _blocks)
        if (b.owner != owner) _blocks[kept++] = b;
    _blocks.resize(kept);
}

uint32_t HighMemory::resize(uint32_t base, uint64_t bytes) {
    const size_t i = find(base);
    if (i == _blocks.size()) return 0;
    const Block b = _blocks[i];
    _blocks.erase(_blocks.begin() + static_cast<ptrdiff_t>(i));
    const uint32_t to = allocate(bytes, b.owner);
    const uint64_t kept = b.size < bytes ? b.size : bytes;
    uint8_t* const dst = to ? _vm.at(to, kept) : nullptr;
    const uint8_t* const src = _vm.at(base, kept);
    if (!dst || !src) {
        if (to) free(to);
        const auto ins = std::lower_bound(_blocks.begin(), _blocks.end(), b.base, [](const Block& x, uint32_t a) { return x.base < a; });
        _blocks.insert(ins, b);
        return 0;
    }
    if (to != base) memmove(dst, src, kept);
    return to;
}

uint32_t HighMemory::largest() const {
    const uint64_t limit = _vm.ram_low_size();
    uint64_t at = kRealMemory, most = 0;
    for (const Block& b : _blocks) {
        if (b.base - at > most) most = b.base - at;
        at = uint64_t{b.base} + b.size;
    }
    if (limit > at && limit - at > most) most = limit - at;
    return static_cast<uint32_t>(most < 0xFFFFF000u ? most : 0xFFFFF000u);
}

uint64_t HighMemory::free_bytes() const {
    const uint64_t limit = _vm.ram_low_size();
    uint64_t used = 0;
    for (const Block& b : _blocks) used += b.size;
    return limit > kRealMemory + used ? limit - kRealMemory - used : 0;
}

} // namespace vrtl
