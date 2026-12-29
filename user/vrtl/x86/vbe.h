// vrtl: the modes of VBE and their linear memory, which the guest has at an address of its own and in banks
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "vm.h"

#include <stdint.h>
#include <vector>

namespace vrtl {

struct Picture;

struct VbeMode {
    static constexpr uint8_t kText = 0, kPlanes = 4;
    uint16_t number, width, height; // of text modes in characters
    uint8_t bits;                   // of a pixel: kText, kPlanes, 8, 15, 16, 24 or 32
    bool linear() const { return bits > kPlanes; }
    uint32_t bytes() const { return (bits + 7u) / 8u; }
};

class Vbe {
public:
    static constexpr uint32_t kBank = 0x10000;
    static const VbeMode* find(uint32_t number);
    static const VbeMode* modes(uint32_t& count);

    // Gets the memory when something asks for it first; false if the host has none.
    bool open(Vm& vm);
    uint32_t bytes() const { return static_cast<uint32_t>(_memory.bytes); }
    uint64_t address() const { return _address; } // of all of it, or 0
    const Vm::Memory& memory() const { return _memory; }
    uint8_t* at(uint32_t offset, uint32_t n) const { return offset <= bytes() && n <= bytes() - offset ? _memory.host + offset : nullptr; }

    bool fits(const VbeMode& m) const { return !m.linear() || m.width * m.bytes() * m.height <= bytes(); }
    void enter(const VbeMode& m) { _mode = &m, _pitch = m.width * m.bytes(), _start = 0, ++_dirty_gen, _dirty_bands = ~0ull, _band_hashes_valid = false; }
    void leave() { _mode = nullptr, ++_dirty_gen, _dirty_bands = ~0ull, _band_hashes_valid = false; }
    const VbeMode* mode() const { return _mode; } // one with linear memory, else null
    uint32_t dirty_gen() const { return _dirty_gen; }
    void invalidate_bands() const { _dirty_bands = ~0ull, _band_hashes_valid = false; }
    uint64_t scan_dirty_bands(uint64_t reg_h) const;

    uint32_t pitch() const { return _pitch; }
    uint32_t start() const { return _start; }
    bool set_pitch(uint32_t bytes);
    bool set_start(uint32_t offset); // the picture has to be within the memory
    uint32_t pixel(uint32_t x, uint32_t y) const;
    void set_pixel(uint32_t x, uint32_t y, uint32_t v);

    void render(const uint32_t (&colors)[256], Picture& p, uint64_t dirty_bands = ~0ull) const;

private:
    uint8_t* pixel_at(uint32_t x, uint32_t y) const;

    Vm::Memory _memory{};
    uint64_t _address = 0;
    const VbeMode* _mode = nullptr;
    uint32_t _pitch = 0, _start = 0, _dirty_gen = 0;
    mutable uint64_t _dirty_bands = ~0ull;
    mutable uint64_t _band_hashes[64]{};
    mutable uint64_t _last_scan_reg_h = 0;
    mutable bool _band_hashes_valid = false;
};

} // namespace vrtl
