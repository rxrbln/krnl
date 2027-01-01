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
    _write_mask = planes(map);
    _bit_mask = repeat(_gc[kVgaGcMask]);
    _set_reset = planes(_gc[kVgaGcSet]);
    _set_enable = planes(_gc[kVgaGcSetEnable]);
    _simple_write0 = (_gc[kVgaGcMode] & 3u) == 0 && (_gc[kVgaGcRotate] & 0x1Fu) == 0 && _gc[kVgaGcMask] == 0xFFu && _gc[kVgaGcSetEnable] == 0;
    const bool single_plane = map && (map & (map - 1u)) == 0;
    const bool all_planes = map == 0x0Fu;
    if (view() == View::kPlanes && _simple_write0 && (single_plane || all_planes) &&
        _cells.size() >= kPlane && _bank < _cells.size() / kPlane) {
        _direct.base = reinterpret_cast<uint8_t*>(&_cells[static_cast<size_t>(_bank) * kPlane]) + (single_plane ? __builtin_ctz(map) : 0);
        _direct.limit[0] = kPlane;
        _direct.limit[1] = kPlane - 1u;
        _direct.limit[2] = kPlane - 3u;
        _direct.all_planes = all_planes ? 1u : 0u;
    } else {
        _direct.base = nullptr;
        _direct.limit[0] = _direct.limit[1] = _direct.limit[2] = 0;
        _direct.all_planes = 0;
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
    const uint32_t written = _write_mask;
    const uint32_t mode = _gc[kVgaGcMode] & 3u;
    const uint32_t idx = cells(at + _bank * kPlane);
    if (mode == 1u) {
        uint32_t& cell = _cells[idx];
        const uint32_t next = (cell & ~written) | (_latch & written);
        if (next != cell) cell = next, mark_planar_cell(idx), ++_dirty_gen;
        return;
    }
    if (_simple_write0) {
        uint32_t& cell = _cells[idx];
        const uint32_t next = (cell & ~written) | (repeat(v) & written);
        if (next != cell) cell = next, mark_planar_cell(idx), ++_dirty_gen;
        return;
    }
    const uint32_t rotate = _gc[kVgaGcRotate] & 7u;
    const uint8_t rotated = rotate ? static_cast<uint8_t>(v >> rotate | v << (8u - rotate)) : v;
    uint32_t mask = _bit_mask, data = _latch;
    if (mode == 0u) {
        data = (repeat(rotated) & ~_set_enable) | (_set_reset & _set_enable);
    } else if (mode == 2u) {
        data = planes(v);
    } else {
        data = _set_reset, mask &= repeat(rotated);
    }
    switch (_gc[kVgaGcRotate] >> 3 & 3u) {
    case 1: data &= _latch; break;
    case 2: data |= _latch; break;
    case 3: data ^= _latch; break;
    default: break;
    }
    data = (data & mask) | (_latch & ~mask);
    uint32_t& cell = _cells[idx];
    const uint32_t next = (cell & ~written) | (data & written);
    if (next != cell) cell = next, mark_planar_cell(idx), ++_dirty_gen;
}

void Vga::store_bytes(uint32_t at, uint32_t n, uint64_t v) {
    if (n > 8u) n = 8u;
    const uint32_t mode = _gc[kVgaGcMode] & 3u;
    if (mode == 1u) {
        const uint32_t written = _write_mask, keep = ~written, base = at + _bank * kPlane, mask = static_cast<uint32_t>(_cells.size()) - 1u;
        const uint32_t fill = _latch & written;
        bool dirty = false;
        for (uint32_t b = 0; b < n; ++b) {
            uint32_t& cell = _cells[(base + b) & mask];
            const uint32_t next = (cell & keep) | fill;
            if (next != cell) cell = next, dirty = true;
        }
        if (dirty) mark_planar_range(base & mask, n), ++_dirty_gen;
        return;
    }
    if (_simple_write0) {
        const uint32_t written = _write_mask;
        const uint32_t keep = ~written, base = at + _bank * kPlane, mask = static_cast<uint32_t>(_cells.size()) - 1u;
        bool dirty = false;
        for (uint32_t b = 0; b < n; ++b) {
            uint32_t& cell = _cells[(base + b) & mask];
            const uint32_t next = (cell & keep) | (repeat(static_cast<uint8_t>(v >> (b * 8u))) & written);
            if (next != cell) cell = next, dirty = true;
        }
        if (dirty) mark_planar_range(base & mask, n), ++_dirty_gen;
        return;
    }
    for (uint32_t b = 0; b < n; ++b) store(at + b, static_cast<uint8_t>(v >> (b * 8u)));
}

void Vga::store_fill(uint32_t at, uint32_t count, uint64_t value, uint32_t size) {
    if (!count || !size || size > 8u) return;
    if ((_gc[kVgaGcMode] & 3u) == 1u) {
        const uint32_t written = _write_mask;
        if (!written) return;
        const uint64_t total64 = uint64_t{count} * size;
        const uint32_t mask = static_cast<uint32_t>(_cells.size()) - 1u;
        const uint32_t base = at + _bank * kPlane;
        const uint32_t total = total64 > _cells.size() ? static_cast<uint32_t>(_cells.size()) : static_cast<uint32_t>(total64);
        const uint32_t start = base & mask;
        uint32_t* const c = _cells.data();
        if (written == 0xFFFFFFFFu) {
            if (total <= _cells.size() - start) {
                for (uint32_t i = 0; i < total; ++i) c[start + i] = _latch;
            } else {
                for (uint32_t i = 0; i < total; ++i) c[(base + i) & mask] = _latch;
            }
        } else {
            const uint32_t keep = ~written, fill = _latch & written;
            if (total <= _cells.size() - start) {
                for (uint32_t i = 0; i < total; ++i) c[start + i] = (c[start + i] & keep) | fill;
            } else {
                for (uint32_t i = 0; i < total; ++i) {
                    uint32_t& cell = c[(base + i) & mask];
                    cell = (cell & keep) | fill;
                }
            }
        }
        mark_planar_range(start, total);
        ++_dirty_gen;
        return;
    }
    if (_simple_write0) {
        const uint8_t map = _seq[kVgaSeqMap] & 15u;
        if (!map) return;
        const uint64_t total64 = uint64_t{count} * size;
        const uint32_t mask = static_cast<uint32_t>(_cells.size()) - 1u;
        uint32_t base = at + _bank * kPlane;
        const uint32_t start = base & mask;
        const uint32_t range_len = total64 > _cells.size() ? static_cast<uint32_t>(_cells.size()) : static_cast<uint32_t>(total64);
        if (map == 0x0Fu) {
            const uint8_t b0 = static_cast<uint8_t>(value);
            bool uniform = true;
            for (uint32_t b = 1u; b < size; ++b) {
                if (static_cast<uint8_t>(value >> (b * 8u)) != b0) { uniform = false; break; }
            }
            uint32_t* const c = _cells.data();
            if (uniform) {
                const uint32_t rep = repeat(b0);
                const uint32_t total = range_len;
                if (total <= _cells.size() - start) {
                    for (uint32_t i = 0; i < total; ++i) c[start + i] = rep;
                } else {
                    for (uint32_t i = 0; i < total; ++i) c[(base + i) & mask] = rep;
                }
            } else {
                uint32_t pat[8];
                for (uint32_t b = 0; b < size; ++b) pat[b] = repeat(static_cast<uint8_t>(value >> (b * 8u)));
                if (total64 <= _cells.size() - start) {
                    uint32_t* dst = c + start;
                    for (uint32_t i = 0; i < count; ++i, dst += size)
                        for (uint32_t b = 0; b < size; ++b) dst[b] = pat[b];
                } else {
                    for (uint32_t i = 0; i < count; ++i, base += size)
                        for (uint32_t b = 0; b < size; ++b) c[(base + b) & mask] = pat[b];
                }
            }
            mark_planar_range(start, range_len);
            ++_dirty_gen;
            return;
        }
        if ((map & (map - 1u)) == 0 && total64 <= _cells.size() - start) {
            uint8_t* dst = reinterpret_cast<uint8_t*>(&_cells[start]) + __builtin_ctz(map);
            uint8_t pat[8];
            for (uint32_t b = 0; b < size; ++b) pat[b] = static_cast<uint8_t>(value >> (b * 8u));
            for (uint32_t i = 0; i < count; ++i)
                for (uint32_t b = 0; b < size; ++b, dst += 4u) *dst = pat[b];
            mark_planar_range(start, range_len);
            ++_dirty_gen;
            return;
        }
        const uint32_t written = _write_mask, keep = ~written;
        uint32_t pat[8];
        for (uint32_t b = 0; b < size; ++b) pat[b] = repeat(static_cast<uint8_t>(value >> (b * 8u))) & written;
        uint32_t* const c = _cells.data();
        for (uint32_t i = 0; i < count; ++i, base += size)
            for (uint32_t b = 0; b < size; ++b) {
                uint32_t& cell = c[(base + b) & mask];
                cell = (cell & keep) | pat[b];
            }
        mark_planar_range(start, range_len);
        ++_dirty_gen;
        return;
    }
    // General precomputed-pattern fast path for all write modes (0/2/3, rotate, ALU, bit mask):
    // _latch is constant across store_fill(), so each byte of value maps to one fixed 32-bit cell value.
    const uint32_t written = _write_mask;
    if (!written) return;
    const uint32_t mode = _gc[kVgaGcMode] & 3u;
    const uint32_t rotate = _gc[kVgaGcRotate] & 7u;
    const uint32_t alu = (_gc[kVgaGcRotate] >> 3) & 3u;
    uint32_t pat[8];
    bool uniform = true;
    for (uint32_t b = 0; b < size; ++b) {
        const uint8_t vb = static_cast<uint8_t>(value >> (b * 8u));
        const uint8_t rotated = rotate ? static_cast<uint8_t>(vb >> rotate | vb << (8u - rotate)) : vb;
        uint32_t mask = _bit_mask, data = _latch;
        if (mode == 0u) data = (repeat(rotated) & ~_set_enable) | (_set_reset & _set_enable);
        else if (mode == 2u) data = planes(vb);
        else data = _set_reset, mask &= repeat(rotated);
        if (alu == 1u) data &= _latch;
        else if (alu == 2u) data |= _latch;
        else if (alu == 3u) data ^= _latch;
        data = (data & mask) | (_latch & ~mask);
        pat[b] = data & written;
        if (b && pat[b] != pat[0]) uniform = false;
    }
    const uint64_t total64 = uint64_t{count} * size;
    const uint32_t cmask = static_cast<uint32_t>(_cells.size()) - 1u;
    uint32_t base = at + _bank * kPlane;
    const uint32_t start = base & cmask;
    const uint32_t range_len = total64 > _cells.size() ? static_cast<uint32_t>(_cells.size()) : static_cast<uint32_t>(total64);
    const uint32_t keep = ~written;
    uint32_t* const c = _cells.data();
    if (uniform) {
        const uint32_t fill = pat[0];
        if (written == 0xFFFFFFFFu) {
            if (range_len <= _cells.size() - start) {
                for (uint32_t i = 0; i < range_len; ++i) c[start + i] = fill;
            } else {
                for (uint32_t i = 0; i < range_len; ++i) c[(base + i) & cmask] = fill;
            }
        } else if (range_len <= _cells.size() - start) {
            for (uint32_t i = 0; i < range_len; ++i) c[start + i] = (c[start + i] & keep) | fill;
        } else {
            for (uint32_t i = 0; i < range_len; ++i) {
                uint32_t& cell = c[(base + i) & cmask];
                cell = (cell & keep) | fill;
            }
        }
    } else if (written == 0xFFFFFFFFu && total64 <= _cells.size() - start) {
        uint32_t* dst = c + start;
        for (uint32_t i = 0; i < count; ++i, dst += size)
            for (uint32_t b = 0; b < size; ++b) dst[b] = pat[b];
    } else {
        for (uint32_t i = 0; i < count; ++i, base += size)
            for (uint32_t b = 0; b < size; ++b) {
                uint32_t& cell = c[(base + b) & cmask];
                cell = (cell & keep) | pat[b];
            }
    }
    mark_planar_range(start, range_len);
    ++_dirty_gen;
}

void Vga::store_copy(uint32_t at, const uint8_t* src, uint32_t total_bytes) {
    if (!total_bytes || !src) return;
    const uint32_t mode = _gc[kVgaGcMode] & 3u;
    if (mode == 1u) {
        store_fill(at, total_bytes, 0, 1u);
        return;
    }
    if (_simple_write0) {
        const uint8_t map = _seq[kVgaSeqMap] & 15u;
        if (!map) return;
        const uint32_t mask = static_cast<uint32_t>(_cells.size()) - 1u;
        const uint32_t base = at + _bank * kPlane;
        const uint32_t start = base & mask;
        if ((map & (map - 1u)) == 0 && total_bytes <= _cells.size() - start) {
            uint8_t* dst = reinterpret_cast<uint8_t*>(&_cells[start]) + __builtin_ctz(map);
            for (uint32_t i = 0; i < total_bytes; ++i, dst += 4u) *dst = src[i];
            mark_planar_range(start, total_bytes);
            ++_dirty_gen;
            return;
        }
        const uint32_t written = _write_mask, keep = ~written;
        uint32_t* const c = _cells.data();
        if (map == 0x0Fu) {
            if (total_bytes <= _cells.size() - start) {
                for (uint32_t i = 0; i < total_bytes; ++i) c[start + i] = repeat(src[i]);
            } else {
                for (uint32_t i = 0; i < total_bytes; ++i) c[(base + i) & mask] = repeat(src[i]);
            }
        } else {
            for (uint32_t i = 0; i < total_bytes; ++i) {
                uint32_t& cell = c[(base + i) & mask];
                cell = (cell & keep) | (repeat(src[i]) & written);
            }
        }
        mark_planar_range(start, total_bytes);
        ++_dirty_gen;
        return;
    }
    if (mode == 2u && (_gc[kVgaGcRotate] & 0x18u) == 0u && _bit_mask == 0xFFFFFFFFu) {
        const uint32_t written = _write_mask;
        if (!written) return;
        const uint32_t keep = ~written, cmask = static_cast<uint32_t>(_cells.size()) - 1u;
        const uint32_t base = at + _bank * kPlane, start = base & cmask;
        uint32_t* const c = _cells.data();
        if (written == 0xFFFFFFFFu && total_bytes <= _cells.size() - start) {
            for (uint32_t i = 0; i < total_bytes; ++i) c[start + i] = planes(src[i]);
        } else {
            for (uint32_t i = 0; i < total_bytes; ++i) {
                uint32_t& cell = c[(base + i) & cmask];
                cell = (cell & keep) | (planes(src[i]) & written);
            }
        }
        mark_planar_range(start, total_bytes);
        ++_dirty_gen;
        return;
    }
    for (uint32_t i = 0; i < total_bytes; ++i) store(at + i, src[i]);
}

void Vga::store_planes_copy(uint32_t to_at, uint32_t from_at, uint32_t total_bytes, uint32_t unit) {
    if (!total_bytes || !unit || unit > 8u) return;
    if ((_gc[kVgaGcMode] & 3u) == 1u && unit == 1u) {
        const uint32_t mask = static_cast<uint32_t>(_cells.size()) - 1u;
        const uint32_t to_base = (to_at + _bank * kPlane) & mask, from_base = (from_at + _bank * kPlane) & mask;
        const uint32_t written = _write_mask, keep = ~written;
        uint32_t* const c = _cells.data();
        if (written == 0xFFFFFFFFu && total_bytes <= _cells.size() - to_base && total_bytes <= _cells.size() - from_base &&
            !(to_base > from_base && to_base < from_base + total_bytes)) {
            __builtin_memmove(c + to_base, c + from_base, size_t{total_bytes} * sizeof(uint32_t));
            _latch = c[from_base + total_bytes - 1u];
            mark_planar_range(to_base, total_bytes);
            ++_dirty_gen;
            return;
        }
        for (uint32_t i = 0; i < total_bytes; ++i) {
            const uint32_t v = c[(from_base + i) & mask];
            _latch = v;
            uint32_t& dst = c[(to_base + i) & mask];
            dst = (dst & keep) | (v & written);
        }
        mark_planar_range(to_base, total_bytes);
        ++_dirty_gen;
        return;
    }
    for (uint32_t i = 0; i + unit <= total_bytes; i += unit) {
        uint8_t bytes[8];
        for (uint32_t b = 0; b < unit; ++b) bytes[b] = load(from_at + i + b);
        for (uint32_t b = 0; b < unit; ++b) store(to_at + i + b, bytes[b]);
    }
}

// With chain 4 the low bits of an address select the plane and are 0 in the plane's address.
void Vga::unchain(const uint8_t* from) {
    if (!from) return;
    for (uint32_t i = 0; i < kPlane; i += 4) __builtin_memcpy(&_cells[i], from + i, 4);
    _planar_dirty_pages = ~0ull;
    ++_dirty_gen;
}

void Vga::chain(uint8_t* to) const {
    if (!to) return;
    for (uint32_t i = 0; i < kPlane; i += 4) __builtin_memcpy(to + i, &_cells[i], 4);
}

uint8_t Vga::pixel(uint32_t cell, uint32_t bit) const { return static_cast<uint8_t>((_cells[cells(cell)] >> bit & 0x01010101u) * 0x10204080u >> 28); }

void Vga::set_pixel(uint32_t cell, uint32_t bit, uint8_t color) {
    const uint32_t idx = cells(cell);
    uint32_t& c = _cells[idx];
    const uint32_t next = (c & ~(0x01010101u << bit)) | (planes(color) & 0x01010101u << bit);
    if (next != c) c = next, mark_planar_cell(idx), ++_dirty_gen;
}

} // namespace vrtl
