// vrtl: the VGA's memory in planes, as the graphics controller shows it to the CPU
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vga.h"

namespace vrtl {

using namespace hw;

static constexpr uint32_t repeat(uint8_t v) { return v * 0x01010101u; }
static constexpr uint32_t planes(uint8_t mask) { return ((mask & 15u) * 0x00204081u & 0x01010101u) * 0xFFu; } // FFh for each plane of the mask

Vga::View Vga::view() const {
    if (_vbe.mode()) return View::kBank;
    if ((_gc[kVgaGcMisc] >> 2 & 3u) >= 2) return View::kRam; // it is at B0000h
    return _seq[kVgaSeqMemory] & kVgaSeqChain4 ? View::kChained : View::kPlanes;
}

void Vga::update_direct() {
    const uint8_t map = _seq[kVgaSeqMap] & 15u;
    if (view() == View::kPlanes && (_gc[kVgaGcMode] & 3u) == 0 && _gc[kVgaGcRotate] == 0 &&
        _gc[kVgaGcMask] == 0xFFu && _gc[kVgaGcSetEnable] == 0 && map && (map & (map - 1u)) == 0 &&
        _cells.size() >= kPlane && _bank < _cells.size() / kPlane) {
        _direct.base = reinterpret_cast<uint8_t*>(&_cells[static_cast<size_t>(_bank) * kPlane]) + __builtin_ctz(map);
        _direct.limit[0] = kPlane;
        _direct.limit[1] = kPlane - 1u;
        _direct.limit[2] = kPlane - 3u;
    } else {
        _direct.base = nullptr;
        _direct.limit[0] = _direct.limit[1] = _direct.limit[2] = 0;
    }
}

uint8_t Vga::load(uint32_t at) {
    _latch = _cells[cells(at + _bank * kPlane)];
    if (!(_gc[kVgaGcMode] & kVgaGcReadCompare)) return static_cast<uint8_t>(_latch >> (_gc[kVgaGcReadMap] & 3u) * 8u);
    uint32_t differ = (_latch ^ planes(_gc[kVgaGcCompare])) & planes(_gc[kVgaGcCare]);
    differ |= differ >> 16;
    return static_cast<uint8_t>(~(differ | differ >> 8));
}

void Vga::store(uint32_t at, uint8_t v) {
    const uint32_t written = planes(_seq[kVgaSeqMap]);
    if ((_gc[kVgaGcMode] & 3u) == 0 && _gc[kVgaGcRotate] == 0 && _gc[kVgaGcMask] == 0xFFu && _gc[kVgaGcSetEnable] == 0) {
        uint32_t& cell = _cells[cells(at + _bank * kPlane)];
        const uint32_t next = (cell & ~written) | (repeat(v) & written);
        if (next != cell) cell = next, ++_dirty_gen;
        return;
    }
    const uint32_t mode = _gc[kVgaGcMode] & 3u, rotate = _gc[kVgaGcRotate] & 7u;
    const uint8_t rotated = static_cast<uint8_t>(v >> rotate | v << (8u - rotate));
    uint32_t mask = repeat(_gc[kVgaGcMask]), data = _latch;
    if (mode != 1) {
        const uint32_t set = planes(_gc[kVgaGcSet]);
        if (mode == 0) {
            const uint32_t enabled = planes(_gc[kVgaGcSetEnable]);
            data = (repeat(rotated) & ~enabled) | (set & enabled);
        } else if (mode == 2) {
            data = planes(v);
        } else {
            data = set, mask &= repeat(rotated);
        }
        switch (_gc[kVgaGcRotate] >> 3 & 3u) {
        case 1: data &= _latch; break;
        case 2: data |= _latch; break;
        case 3: data ^= _latch; break;
        default: break;
        }
        data = (data & mask) | (_latch & ~mask);
    }
    uint32_t& cell = _cells[cells(at + _bank * kPlane)];
    const uint32_t next = (cell & ~written) | (data & written);
    if (next != cell) cell = next, ++_dirty_gen;
}

void Vga::store_bytes(uint32_t at, uint32_t n, uint64_t v) {
    if ((_gc[kVgaGcMode] & 3u) == 0 && _gc[kVgaGcRotate] == 0 && _gc[kVgaGcMask] == 0xFFu && _gc[kVgaGcSetEnable] == 0) {
        const uint32_t written = planes(_seq[kVgaSeqMap]);
        const uint32_t keep = ~written, base = at + _bank * kPlane, mask = static_cast<uint32_t>(_cells.size()) - 1u;
        bool dirty = false;
        for (uint32_t b = 0; b < n; ++b) {
            uint32_t& cell = _cells[(base + b) & mask];
            const uint32_t next = (cell & keep) | (repeat(static_cast<uint8_t>(v >> (b * 8u))) & written);
            if (next != cell) cell = next, dirty = true;
        }
        if (dirty) ++_dirty_gen;
        return;
    }
    for (uint32_t b = 0; b < n; ++b) store(at + b, static_cast<uint8_t>(v >> (b * 8u)));
}

void Vga::store_fill(uint32_t at, uint32_t count, uint64_t value, uint32_t size) {
    if ((_gc[kVgaGcMode] & 3u) == 0 && _gc[kVgaGcRotate] == 0 && _gc[kVgaGcMask] == 0xFFu && _gc[kVgaGcSetEnable] == 0) {
        const uint8_t map = _seq[kVgaSeqMap] & 15u;
        if (!map) return;
        const uint32_t total = count * size, mask = static_cast<uint32_t>(_cells.size()) - 1u;
        uint32_t base = at + _bank * kPlane;
        if (map == 0x0Fu && size == 1u) {
            const uint32_t rep = repeat(static_cast<uint8_t>(value));
            uint32_t* const c = _cells.data();
            for (uint32_t i = 0; i < total; ++i) c[(base + i) & mask] = rep;
            ++_dirty_gen;
            return;
        }
        if ((map & (map - 1u)) == 0 && (base & mask) + total <= _cells.size()) {
            uint8_t* dst = reinterpret_cast<uint8_t*>(&_cells[base & mask]) + __builtin_ctz(map);
            uint8_t pat[8];
            for (uint32_t b = 0; b < size; ++b) pat[b] = static_cast<uint8_t>(value >> (b * 8u));
            for (uint32_t i = 0; i < count; ++i)
                for (uint32_t b = 0; b < size; ++b, dst += 4u) *dst = pat[b];
            ++_dirty_gen;
            return;
        }
        const uint32_t written = planes(map), keep = ~written;
        uint32_t pat[8];
        for (uint32_t b = 0; b < size; ++b) pat[b] = repeat(static_cast<uint8_t>(value >> (b * 8u))) & written;
        uint32_t* const c = _cells.data();
        for (uint32_t i = 0; i < count; ++i, base += size)
            for (uint32_t b = 0; b < size; ++b) {
                uint32_t& cell = c[(base + b) & mask];
                cell = (cell & keep) | pat[b];
            }
        ++_dirty_gen;
        return;
    }
    for (uint32_t i = 0; i < count; ++i)
        for (uint32_t b = 0; b < size; ++b) store(at + i * size + b, static_cast<uint8_t>(value >> (b * 8u)));
}

void Vga::store_copy(uint32_t at, const uint8_t* src, uint32_t total_bytes) {
    if ((_gc[kVgaGcMode] & 3u) == 0 && _gc[kVgaGcRotate] == 0 && _gc[kVgaGcMask] == 0xFFu && _gc[kVgaGcSetEnable] == 0) {
        const uint8_t map = _seq[kVgaSeqMap] & 15u;
        if (!map) return;
        const uint32_t mask = static_cast<uint32_t>(_cells.size()) - 1u;
        const uint32_t base = at + _bank * kPlane;
        if ((map & (map - 1u)) == 0 && (base & mask) + total_bytes <= _cells.size()) {
            uint8_t* dst = reinterpret_cast<uint8_t*>(&_cells[base & mask]) + __builtin_ctz(map);
            for (uint32_t i = 0; i < total_bytes; ++i, dst += 4u) *dst = src[i];
            ++_dirty_gen;
            return;
        }
        const uint32_t written = planes(map), keep = ~written;
        uint32_t* const c = _cells.data();
        if (map == 0x0Fu) {
            for (uint32_t i = 0; i < total_bytes; ++i) c[(base + i) & mask] = repeat(src[i]);
        } else {
            for (uint32_t i = 0; i < total_bytes; ++i) {
                uint32_t& cell = c[(base + i) & mask];
                cell = (cell & keep) | (repeat(src[i]) & written);
            }
        }
        ++_dirty_gen;
        return;
    }
    for (uint32_t i = 0; i < total_bytes; ++i) store(at + i, src[i]);
}

// With chain 4 the low bits of an address select the plane and are 0 in the plane's address.
void Vga::unchain(const uint8_t* from) {
    for (uint32_t i = 0; i < kPlane; i += 4) __builtin_memcpy(&_cells[i], from + i, 4);
    ++_dirty_gen;
}

void Vga::chain(uint8_t* to) const {
    for (uint32_t i = 0; i < kPlane; i += 4) __builtin_memcpy(to + i, &_cells[i], 4);
}

uint8_t Vga::pixel(uint32_t cell, uint32_t bit) const { return static_cast<uint8_t>((_cells[cells(cell)] >> bit & 0x01010101u) * 0x10204080u >> 28); }

void Vga::set_pixel(uint32_t cell, uint32_t bit, uint8_t color) {
    uint32_t& c = _cells[cells(cell)];
    const uint32_t next = (c & ~(0x01010101u << bit)) | (planes(color) & 0x01010101u << bit);
    if (next != c) c = next, ++_dirty_gen;
}

} // namespace vrtl
