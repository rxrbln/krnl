// vrtl: a VGA. In the modes with linear memory that is plain RAM of the guest; with planes each access comes here.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/drm.h"
#include "abi/endian.h"
#include "hw/vga.h"
#include "vbe.h"

#include <stdint.h>
#include <vector>

namespace vrtl {

class Vm;

inline uint64_t dirty_band_bits(uint32_t y0, uint32_t y1, uint32_t h) {
    if (!h || y0 >= y1 || y0 >= h) return 0ull;
    if (y1 > h) y1 = h;
    const uint32_t band_h = (h + 63u) >> 6;
    const uint32_t b0 = y0 / band_h;
    const uint32_t b1 = (y1 - 1u) / band_h;
    if (b0 >= 64u) return 0ull;
    const uint32_t last = b1 < 64u ? b1 : 63u;
    const uint32_t cnt = last - b0 + 1u;
    return cnt >= 64u ? ~0ull : (((uint64_t{1} << cnt) - 1u) << b0);
}

struct Picture {
    uint32_t width = 0, height = 0; // pixels
    uint32_t sx = 1, sy = 1;        // the size of each on the screen
    abi::Fmt2d format = abi::Fmt2d::kXrgb8888; // native pixel format (kXrgb8888, kRgb565, or kXrgb1555)
    std::vector<uint32_t> pixels{};   // 0x00RRGGBB (when format == kXrgb8888)
    std::vector<uint16_t> pixels16{}; // packed 16-bit pixels (when format == kRgb565 or kXrgb1555)

    bool is16() const { return format == abi::Fmt2d::kRgb565 || format == abi::Fmt2d::kXrgb1555; }
    size_t pixel_bytes() const { return is16() ? 2u : 4u; }
    const void* data() const { return is16() ? static_cast<const void*>(pixels16.data()) : static_cast<const void*>(pixels.data()); }
    void* data() { return is16() ? static_cast<void*>(pixels16.data()) : static_cast<void*>(pixels.data()); }
    size_t count() const { return is16() ? pixels16.size() : pixels.size(); }
};

class Vga {
public:
    Vga();

    static bool has(uint16_t port) { return port >= hw::kVgaFirst && port <= hw::kVgaLast; }
    void io(uint16_t port, bool in, uint8_t& v, uint64_t now);
    void write_dac_bulk(const uint8_t* src, uint32_t count);
    bool may_change_window(uint16_t port) const {
        return (port == hw::kVgaSeqData && _seq_index == hw::kVgaSeqMemory) ||
               (port == hw::kVgaGcData && _gc_index == hw::kVgaGcMisc);
    }
    bool needs_now(uint16_t port, bool in) const {
        if (in) return port == hw::kVgaStatus || port == hw::kVgaStatus - (hw::kVgaColorFirst - hw::kVgaFirst);
        if (port == hw::kVgaDacWrite || port == hw::kVgaAttrIndex) return true; // the line where a color changes
        if (!graphics()) return false;
        if (port == hw::kVgaCrtcData || port == hw::kVgaCrtcData - (hw::kVgaColorFirst - hw::kVgaFirst))
            return _crtc_index == hw::kVgaCrtcStartHigh || _crtc_index == hw::kVgaCrtcStartLow || _crtc_index == hw::kVgaCrtcPreset;
        return false;
    }

    // As a BIOS does: registers, palette and font of a mode; false if there is no such mode. text_lines: 200, 350 or 400
    bool set_mode(uint8_t mode, uint32_t text_lines = 400);
    bool set_mode(Vm& vm, const VbeMode& mode);
    void set_font(uint32_t height); // of 8, 14 or 16 lines, as the first one
    void set_crtc(uint32_t reg, uint8_t v) {
        if (reg >= hw::kVgaCrtcRegs) return;
        _crtc[reg] = v, ++_dirty_gen, ++_reg_gen;
        if (reg == hw::kVgaCrtcStartHigh || reg == hw::kVgaCrtcStartLow || reg == hw::kVgaCrtcPreset) sync_latch();
        update_beam();
    }
    void set_attr(uint32_t reg, uint8_t v) {
        if (reg >= hw::kVgaAttrRegs) return;
        _attr[reg] = v, ++_dirty_gen, ++_reg_gen;
        if (reg == hw::kVgaAttrPan) sync_latch();
    }
    void set_fonts(uint8_t v) { _seq[hw::kVgaSeqFont] = v, ++_dirty_gen, ++_reg_gen; }
    uint8_t crtc(uint32_t reg) const { return reg < hw::kVgaCrtcRegs ? _crtc[reg] : 0u; }
    uint8_t attr(uint32_t reg) const { return reg < hw::kVgaAttrRegs ? _attr[reg] : 0u; }
    uint8_t (&dac(uint32_t i))[3] { return ++_dirty_gen, ++_reg_gen, mark_dac_dirty(), _dac[i & 0xFFu]; }
    void set_dac_bits(uint32_t bits); // 6 or 8 for each color
    uint32_t dac_bits() const { return _dac_bits; }
    void set_glyph(uint32_t table, uint32_t c, uint32_t y, uint8_t v) {
        if (y >= kGlyph) return;
        *plane_byte(font(table) + (c & 0xFFu) * kGlyph + y, 4) = v, ++_dirty_gen;
    }
    uint32_t start() const { return _start_high << 16 | static_cast<uint32_t>(_crtc[hw::kVgaCrtcStartHigh]) << 8 | _crtc[hw::kVgaCrtcStartLow]; }
    uint32_t latched_start() const { return _latched_start; }
    void set_start(uint32_t at);
    uint32_t lines() const;
    Vbe& vbe() { return _vbe; }
    uint64_t frame_ns() const { return _beam.frame_ns; }
    uint64_t next_frame_ns(uint64_t now); // next VGA frame rollover for phase-locked display
    uint64_t retrace(uint64_t now) const; // when the next one begins
    uint64_t retrace_edge(uint64_t now) const; // when vertical retrace bit 3 next flips

    static constexpr uint32_t kWindow = 0xA0000, kWindowEnd = 0xC0000, kPlane = 0x10000, kGlyph = 32;
    // What the guest finds at kWindow: RAM, either any or the planes' memory by chain 4; the planes; or a bank of the linear memory
    enum class View : uint8_t { kRam, kChained, kPlanes, kBank };
    View view() const;
    bool is_planes_view() const {
        return !_vbe.mode() && ((_gc[hw::kVgaGcMisc] >> 2) & 3u) < 2u && !(_seq[hw::kVgaSeqMemory] & hw::kVgaSeqChain4);
    }
    uint32_t bank() const { return _bank; } // of 64 KiB
    struct Direct {
        uint8_t* base = nullptr;      // &_cells[_bank * kPlane] (+ single plane byte offset when all_planes == 0)
        uint32_t limit[3]{};          // valid offset limits for 1/2/4-byte Mode X writes (0 = inactive)
        mutable uint32_t dirty = 0;   // set to 1 by JIT inline Mode X stores
        uint32_t all_planes = 0;      // 1 when map == 0x0F (broadcast byte to all 4 planes)
    };
    const Direct* direct() const { return &_direct; }
    void note_dirty() const { _planar_dirty_pages = ~0ull; ++_dirty_gen; }
    void update_direct();
    void set_bank(uint32_t bank) { _bank = bank, ++_dirty_gen, ++_reg_gen, update_direct(); }
    uint32_t plane_bytes() const { return static_cast<uint32_t>(_cells.size()); }
    uint8_t load(uint32_t at);
    void store(uint32_t at, uint8_t v);
    void store_bytes(uint32_t at, uint32_t n, uint64_t v);
    void store_fill(uint32_t at, uint32_t count, uint64_t value, uint32_t size);
    void store_copy(uint32_t at, const uint8_t* src, uint32_t total_bytes);
    void store_planes_copy(uint32_t to_at, uint32_t from_at, uint32_t total_bytes, uint32_t unit);
    void unchain(const uint8_t* from); // the planes take over the linear memory
    void chain(uint8_t* to) const;
    void clear_planes() { _cells.assign(_cells.size(), 0), _planar_dirty_pages = ~0ull, ++_dirty_gen; }
    bool pel_pan_active() const { return _pel_pan_used; }
    // A pixel of the planes as a BIOS has it
    uint8_t pixel(uint32_t cell, uint32_t bit) const;
    void set_pixel(uint32_t cell, uint32_t bit, uint8_t color);

    bool graphics() const { return _gc[hw::kVgaGcMisc] & hw::kVgaGcGraphics; }
    bool text_active() const { return _text_active; }
    void mark_text_active() { _text_active = true; }
    void sync_text_shadow(Vm& vm);
    void sync_text_byte(uint32_t addr, uint8_t v);
    bool poll_text(Vm& vm);
    void render(Vm& vm, uint64_t now, Picture& p, uint64_t dirty_bands = ~0ull);
    bool render_if_changed(Vm& vm, uint64_t now, Picture& p, bool force = false);
    bool colors_by_line() const { return !_effect.empty() || !_changes.empty(); } // the program follows the beam
    uint64_t last_dirty_bands() const { return _last_dirty_bands; }
    // The screen of a text mode: the character of each cell with its attribute above, and the cursor if it is shown
    struct Text {
        uint32_t columns = 0, rows = 0;
        std::vector<uint16_t> cells{};
        bool cursor = false, blinks = false; // blinks: bit 7 of an attribute is not of the background
        uint32_t cursor_row = 0, cursor_column = 0;
    };
    void text(Vm& vm, Text& t) const;
    void text_size(uint32_t& columns, uint32_t& rows) const;
    void picture_size(uint32_t& width, uint32_t& height) const { width = _last_width, height = _last_height; } // of the last one

    // All registers, one after the other: f(void* data, size_t bytes)
    template <class F> void each_state(F f) {
        f(_seq, sizeof(_seq)), f(_crtc, sizeof(_crtc)), f(_gc, sizeof(_gc)), f(_attr, sizeof(_attr)), f(_dac, sizeof(_dac));
        for (uint8_t* r : {&_seq_index, &_crtc_index, &_gc_index, &_attr_index, &_misc, &_dac_mask, &_dac_read, &_dac_write, &_dac_part}) f(r, sizeof(*r));
        _dac_part %= 3u;
        ++_dirty_gen, ++_reg_gen, mark_dac_dirty();
        sync_latch();
        update_direct();
        update_beam();
    }

private:
    struct Row { // of the picture
        uint32_t address, scan, pan; // the CRTC's counters and the dots to skip
    };
    struct Beam {
        uint64_t line_ns, shown_ns, frame_ns;
        uint32_t total, shown, retrace, retrace_end; // lines
        uint32_t line_ns32, line_rcp, shown_ns32, shown_end_ns, retrace_start_ns, retrace_end_ns;
    };
    uint32_t color(uint8_t dac) const;
    const uint32_t (&dac_rgb() const)[256];
    uint32_t palette(uint32_t attribute) const;
    uint32_t base() const;
    static uint32_t font(uint32_t table) { return (table & 3u) * 0x4000u + (table >> 2 & 1u) * 0x2000u; }
    uint32_t cells(uint32_t at) const { return at & (static_cast<uint32_t>(_cells.size()) - 1u); }
    uint32_t scans() const { return (_crtc[hw::kVgaCrtcMaxScan] & 0x1Fu) + 1u; }
    uint32_t doubled() const { return _crtc[hw::kVgaCrtcMaxScan] & hw::kVgaCrtcDoubleScan ? 2 : 1; }
    uint32_t shift() const; // of the counter to the address in the planes
    Row row(uint32_t line, uint32_t step, uint32_t scans) const;
    uint32_t split_line() const;
    Beam beam() const;
    void update_beam();
    void sync_latch() const;
    uint64_t latch_frame(uint64_t now) const;
    uint8_t status(uint64_t now);
    void set_vertical(uint32_t lines);
    void set_scans(uint32_t height, bool doubled);
    void render_vga(Vm& vm, uint64_t now, Picture& p, uint64_t dirty_bands);
    void render_text(Vm& vm, uint32_t blink, Picture& p, uint32_t y0, uint32_t y1) const; // rows of the picture
    void render_cga(Vm& vm, Picture& p, uint32_t y0, uint32_t y1) const;
    void render_16(Picture& p, uint32_t y0, uint32_t y1) const;
    void render_256(Vm& vm, Picture& p, uint32_t y0, uint32_t y1) const;

    // Effects by the line: colors that change more than once while a frame is drawn, as for bars, skies or a status line of its own
    static constexpr uint32_t kPaletteFirst = 256, kChanging = kPaletteFirst + hw::kVgaAttrRegs, kNoLine = ~0u;
    struct Change {
        uint16_t line, index; // of the DAC, or a register of the attribute controller behind it
        uint8_t value[4];
    };
    struct Colors {
        uint8_t dac[256][3], attr[hw::kVgaAttrRegs];
    };
    Colors colors() const;
    void set_colors(const Colors& c);
    void set_color(const Change& c);
    uint32_t follow(uint64_t now, bool looks); // the beam's time in its frame
    uint32_t next_edge(uint32_t at) const;
    void end_frame(uint64_t frames);
    void find_line(uint64_t now);
    void write_dac(uint8_t v);
    void changing(); // before and after a change of a color
    void changed(uint32_t index, const uint8_t* value, uint32_t bytes);

    std::vector<Change> _changes{}, _effect{}; // of the frame that the beam draws, of the last one with an effect
    Colors _before{}, _effect_from{};          // the colors at the start of these
    uint32_t _change_at[kChanging]{};          // 1 + the last change of each in this frame
    uint32_t _line = kNoLine, _seen_at = 0;    // where a change shows, and the beam's time when it was looked at
    uint64_t _behind = 0, _frames_without = 0; // the time that it was held back for the program to see all lines
    bool _dac_changed = false, _has_before = false, _repeats = false;
    uint32_t blink_step(uint64_t now) const;
    uint64_t reg_fingerprint() const;
    uint64_t fingerprint(Vm& vm, uint64_t now, uint64_t reg_h) const;
    uint64_t scan_dirty_bands(Vm& vm, uint64_t now, uint64_t reg_h) const;

    uint8_t _seq[hw::kVgaSeqRegs]{}, _crtc[hw::kVgaCrtcRegs]{}, _gc[hw::kVgaGcRegs]{}, _attr[hw::kVgaAttrRegs]{};
    uint8_t _seq_index = 0, _crtc_index = 0, _gc_index = 0, _attr_index = 0, _misc = 0;
    bool _attr_data = false; // the next write to 3C0h is data
    uint8_t _dac[256][3]{}, _dac_mask = 0xFF, _dac_read = 0, _dac_write = 0, _dac_part = 0, _dac_state = 3, _dac_bits = 6;
    std::vector<uint32_t> _cells; // the byte of each plane at one address, plane 0 lowest; fonts are in plane 2
    uint32_t _latch = 0, _bank = 0, _start_high = 0;
    uint32_t _write_mask = 0xFFFFFFFFu, _bit_mask = 0xFFFFFFFFu, _set_reset = 0, _set_enable = 0;
    bool _simple_write0 = true;
    mutable uint32_t _dirty_gen = 1, _reg_gen = 1;
    mutable uint64_t _planar_dirty_pages = ~0ull;
    // the byte of one plane (its bit in map) in a cell; those of the next addresses follow every 4 bytes
    uint8_t* plane_byte(size_t cell, uint8_t map) {
        return reinterpret_cast<uint8_t*>(&_cells[cell]) + (__builtin_ctz(map) ^ (abi::is_big_endian() ? 3 : 0));
    }
    void mark_planar_cell(uint32_t idx) { _planar_dirty_pages |= uint64_t{1} << ((idx >> 10) & 63u); }
    void mark_planar_range(uint32_t start, uint32_t count) {
        if (count >= 65536u) { _planar_dirty_pages = ~0ull; return; }
        const uint32_t p0 = (start >> 10) & 63u, p1 = ((start + count - 1u) >> 10) & 63u;
        if (p0 <= p1) _planar_dirty_pages |= ((~0ull >> (63u - (p1 - p0))) << p0);
        else _planar_dirty_pages |= (~0ull << p0) | (~0ull >> (63u - p1));
    }
    void mark_dac_dirty() { _dac_dirty = true, _dac_hash_dirty = true; }
    mutable uint32_t _dac_rgb[256]{};
    mutable uint64_t _dac_hash = 0;
    mutable bool _dac_dirty = true, _dac_hash_dirty = true;
    Direct _direct{};
    Beam _beam{};
    mutable uint32_t _latched_start = 0;
    mutable uint8_t _latched_preset = 0, _latched_pan = 0;
    mutable bool _pel_pan_used = false;
    mutable uint64_t _frame_base = 0, _crtc_latch_frame = 0, _last_pan_ns = 0, _last_status_ns = 0;
    mutable uint64_t _blink_base = 0;
    mutable uint32_t _blink_tick = 0;
    mutable uint64_t _last_hash = 0, _last_reg_hash = 0;
    mutable uint64_t _last_dirty_bands = ~0ull;
    mutable uint64_t _band_hashes[64]{};
    mutable bool _band_hashes_valid = false;
    mutable abi::Fmt2d _last_fmt = abi::Fmt2d::kXrgb8888;
    mutable const void* _last_pixels_ptr = nullptr;
    mutable uint32_t _last_gen = 0, _last_reg_gen = 0, _last_width = 0, _last_height = 0;
    mutable uint8_t _anim_streak = 0;
    mutable std::vector<uint32_t> _line_buf;
    std::vector<uint8_t> _text_shadow;
    uint32_t _text_shadow_base = 0;
    bool _text_active = false;
    Vbe _vbe{};
};

// Fonts of code page 437
constexpr uint32_t kFont8 = 256 * 8, kFont14 = 256 * 14, kFont16 = 256 * 16;
extern const uint8_t* const g_font8;
extern const uint8_t* const g_font16;
constexpr uint32_t kFont14Skip = 1; // its lines are those of the 16 without the first and the last

} // namespace vrtl
