// vrtl: the memory above the first megabyte and its 64 KiB, which XMS and DPMI give to DOS programs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "vm.h"

#include <vector>

namespace vrtl {

// Blocks of whole pages by their physical address, first fit
class HighMemory {
public:
    enum Owner : uint8_t { kXms, kDpmi };
    explicit HighMemory(Vm& vm) : _vm(vm) {}

    uint32_t allocate(uint64_t bytes, Owner owner); // the address, or 0
    uint32_t allocate_at(uint32_t addr, uint64_t bytes, Owner owner);
    bool owns(uint32_t base, Owner owner) const;
    bool free(uint32_t base);
    void free_all(Owner owner);
    // Another size, with the contents and perhaps at another place; 0: it stays as it is
    uint32_t resize(uint32_t base, uint64_t bytes);
    uint32_t largest() const; // free bytes in one piece
    uint64_t free_bytes() const;
    uint64_t end() const { return _vm.ram_low_size(); }

private:
    struct Block {
        uint32_t base, size;
        Owner owner;
    };
    static constexpr uint32_t kPage = 4096;
    size_t find(uint32_t base) const;

    Vm& _vm;
    std::vector<Block> _blocks; // sorted
};

} // namespace vrtl
