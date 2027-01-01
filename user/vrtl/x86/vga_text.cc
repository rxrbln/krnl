// vrtl: the VGA's picture in the text modes
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vga.h"

#include "libc/string.h"
#include "vm.h"

namespace vrtl {

using namespace hw;

void Vga::render_text(Vm& vm, uint64_t now, Picture& p, uint64_t dirty_bands) const {
    const uint32_t columns = _crtc[kVgaCrtcColumns] + 1u, dots = _seq[kVgaSeqClock] & kVgaSeqDots8 ? 8 : 9, height = scans();
    const uint32_t cursor = static_cast<uint32_t>(_crtc[kVgaCrtcCursorHigh]) << 8 | _crtc[kVgaCrtcCursorLow], first = _crtc[kVgaCrtcCursorStart] & 0x1Fu, last = _crtc[kVgaCrtcCursorEnd] & 0x1Fu;
    const uint32_t underline = _crtc[kVgaCrtcUnderline] & 0x1Fu;
    const uint32_t blink = blink_step(now);
    const bool phase = (blink & 1u) != 0u, slow = (blink & 2u) != 0u, blinks = _attr[kVgaAttrMode] & kVgaAttrBlink, shown = phase && !(_crtc[kVgaCrtcCursorStart] & kVgaCrtcCursorOff);
    // Bit 3 of the attribute selects one of two fonts.
    const uint8_t map = _seq[kVgaSeqFont];
    const uint32_t fonts[2] = {font((map & 3u) | (map >> 2 & 4u)), font((map >> 2 & 3u) | (map >> 3 & 4u))};
    uint32_t colors[16];
    for (uint32_t i = 0; i < 16; ++i) colors[i] = palette(i);

    const uint32_t w = columns * dots, sy = doubled(), h = lines() / sy;
    const size_t npix = size_t{w} * h;
    if (p.width != w || p.height != h || p.format != abi::Fmt2d::kXrgb8888 || p.pixels.size() != npix) dirty_bands = ~0ull;
    p.width = w, p.sy = sy, p.height = h;
    if (p.pixels.size() != npix) p.pixels.resize(npix);
    if (!h) return;
    _line_buf.resize(size_t{columns + 1u} * dots); // a line, and what panning brings in
    const uint8_t* const mem = vm.at(base(), 0x8000u);
    const bool join_lines = (_attr[kVgaAttrMode] & kVgaAttrLines) != 0;
    const uint32_t* const cell_data = _cells.data();
    const uint32_t band_h = (h + 63u) >> 6;
    auto render_rows = [&](uint32_t y0, uint32_t y1) {
        constexpr uint32_t kMaxCachedCols = 256;
        uint32_t cell_bg[kMaxCachedCols], cell_fg[kMaxCachedCols], cell_glyph[kMaxCachedCols];
        uint8_t cell_flags[kMaxCachedCols]; // bit 0: join_lines, bit 1: underline_attr, bit 2: is_cursor
        uint32_t cached_addr = ~0u, cached_cols = 0;
        for (uint32_t y = y0; y < y1; ++y) {
            const Row r = row(y, p.sy, height);
            const uint32_t pan = dots == 8 ? r.pan & 7u : r.pan >= 8 ? 0 : r.pan + 1u;
            uint32_t* const row_dst = &p.pixels[size_t{y} * w];
            uint32_t* to = pan ? _line_buf.data() : row_dst;
            const uint32_t col_end = pan ? columns + 1u : columns;
            if (col_end <= kMaxCachedCols) {
                if (r.address != cached_addr || col_end > cached_cols) {
                    cached_addr = r.address;
                    cached_cols = col_end;
                    const uint32_t bg_mask = blinks ? 7u : 15u;
                    for (uint32_t column = 0; column < col_end; ++column) {
                        const uint32_t at = (r.address + column) & 0x3FFFu;
                        const uint8_t c = mem ? mem[at * 2u] : 0, a = mem ? mem[at * 2u + 1u] : 0;
                        const uint32_t back = colors[a >> 4 & bg_mask];
                        cell_bg[column] = back;
                        cell_fg[column] = (blinks && (a & 0x80u) && slow) ? back : colors[a & 15u];
                        cell_glyph[column] = fonts[a >> 3 & 1u] + c * kGlyph;
                        cell_flags[column] = static_cast<uint8_t>(
                            (((c & 0xE0u) == 0xC0u && join_lines) ? 1u : 0u) |
                            (((a & 0x77u) == 1u) ? 2u : 0u) |
                            ((shown && at == cursor) ? 4u : 0u));
                    }
                }
                const bool ul_scan = r.scan == underline;
                const bool cur_scan = shown && r.scan >= first && r.scan <= last;
                for (uint32_t column = 0; column < col_end; ++column, to += dots) {
                    const uint32_t back = cell_bg[column], fore = cell_fg[column];
                    const uint8_t fl = cell_flags[column];
                    uint32_t bits;
                    if ((ul_scan && (fl & 2u)) || (cur_scan && (fl & 4u))) {
                        bits = 0x1FFu;
                    } else {
                        bits = (cell_data[cell_glyph[column] + r.scan] >> 16 & 0xFFu) << 1;
                        if (fl & 1u) bits |= bits >> 1 & 1u;
                    }
                    if (bits == 0u) {
                        for (uint32_t x = 0; x < dots; ++x) to[x] = back;
                    } else if (bits == 0x1FFu) {
                        for (uint32_t x = 0; x < dots; ++x) to[x] = fore;
                    } else {
                        for (uint32_t x = 0; x < dots; ++x) to[x] = bits & (0x100u >> x) ? fore : back;
                    }
                }
            } else {
                for (uint32_t column = 0; column < col_end; ++column, to += dots) {
                    const uint32_t at = (r.address + column) & 0x3FFFu;
                    const uint8_t c = mem ? mem[at * 2u] : 0, a = mem ? mem[at * 2u + 1u] : 0;
                    const uint32_t back = colors[a >> 4 & (blinks ? 7u : 15u)], fore = blinks && (a & 0x80u) && slow ? back : colors[a & 15u];
                    uint32_t bits = (cell_data[fonts[a >> 3 & 1u] + c * kGlyph + r.scan] >> 16 & 0xFFu) << 1;
                    if ((c & 0xE0u) == 0xC0u && join_lines) bits |= bits >> 1 & 1u; // joins line drawing
                    if ((r.scan == underline && (a & 0x77u) == 1u) || (shown && at == cursor && r.scan >= first && r.scan <= last)) bits = 0x1FF;
                    if (bits == 0u) {
                        for (uint32_t x = 0; x < dots; ++x) to[x] = back;
                    } else if (bits == 0x1FFu) {
                        for (uint32_t x = 0; x < dots; ++x) to[x] = fore;
                    } else {
                        for (uint32_t x = 0; x < dots; ++x) to[x] = bits & 0x100u >> x ? fore : back;
                    }
                }
            }
            if (pan) memcpy(row_dst, _line_buf.data() + pan, w * sizeof(uint32_t));
        }
    };
    if (dirty_bands == ~0ull) {
        render_rows(0u, h);
        return;
    }
    for (uint64_t rem = dirty_bands; rem;) {
        const uint32_t b0 = static_cast<uint32_t>(__builtin_ctzll(rem));
        const uint64_t shifted = rem >> b0;
        const uint32_t run = (shifted == ~0ull) ? (64u - b0) : static_cast<uint32_t>(__builtin_ctzll(~shifted));
        rem &= (b0 + run >= 64u) ? 0ull : ~(((uint64_t{1} << run) - 1u) << b0);
        const uint32_t y0 = b0 * band_h;
        if (y0 >= h) break;
        const uint32_t y1 = (b0 + run) * band_h < h ? (b0 + run) * band_h : h;
        render_rows(y0, y1);
    }
}

void Vga::text_size(uint32_t& columns, uint32_t& rows) const { columns = _crtc[kVgaCrtcColumns] + 1u, rows = lines() / doubled() / scans(); }

void Vga::sync_text_shadow(Vm& vm) {
    if (graphics()) return;
    _text_shadow_base = base();
    const uint8_t* const mem = vm.at(_text_shadow_base, 0x8000u);
    if (!mem) return;
    _text_shadow.assign(mem, mem + 0x8000u);
}

void Vga::sync_text_byte(uint32_t addr, uint8_t v) {
    if (_text_shadow.size() < 0x8000u || addr < _text_shadow_base || addr - _text_shadow_base >= 0x8000u) return;
    _text_shadow[addr - _text_shadow_base] = v;
}

bool Vga::poll_text(Vm& vm) {
    if (_text_active || graphics() || _text_shadow.size() < 0x8000u) return _text_active;
    uint32_t cols = 0, rws = 0;
    text_size(cols, rws);
    const uint32_t bytes = cols * rws * 2u;
    const uint32_t cur_base = base();
    if (!bytes || bytes > 0x8000u || cur_base != _text_shadow_base) return false;
    const uint8_t* const mem = vm.at(cur_base, 0x8000u);
    if (!mem) return false;
    const uint32_t start_off = (start() * 2u) & 0x7FFFu;
    if (start_off + bytes <= 0x8000u) {
        if (memcmp(mem + start_off, _text_shadow.data() + start_off, bytes) != 0) _text_active = true;
    } else if (memcmp(mem, _text_shadow.data(), 0x8000u) != 0) {
        _text_active = true;
    }
    return _text_active;
}

void Vga::text(Vm& vm, Text& t) const {
    const uint32_t height = scans(), step = doubled(), cursor = static_cast<uint32_t>(_crtc[kVgaCrtcCursorHigh]) << 8 | _crtc[kVgaCrtcCursorLow];
    text_size(t.columns, t.rows);
    t.cells.resize(size_t{t.columns} * t.rows);
    t.blinks = _attr[kVgaAttrMode] & kVgaAttrBlink, t.cursor = false;
    const uint8_t* const mem = vm.at(base(), 0x8000u);
    for (uint32_t y = 0; y < t.rows; ++y) {
        const Row r = row(y * height, step, height);
        for (uint32_t x = 0; x < t.columns; ++x) {
            const uint32_t at = (r.address + x) & 0x3FFFu;
            t.cells[size_t{y} * t.columns + x] = mem ? static_cast<uint16_t>(mem[at * 2u] | mem[at * 2u + 1u] << 8) : 0;
            if (at == cursor && !(_crtc[kVgaCrtcCursorStart] & kVgaCrtcCursorOff)) t.cursor = true, t.cursor_row = y, t.cursor_column = x;
        }
    }
}

} // namespace vrtl
