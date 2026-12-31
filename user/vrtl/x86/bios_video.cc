// vrtl: the BIOS: screen
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bios_data.h"
#include "dos.h"
#include "hw/vbe.h"

#include "libc/stdio.h"
#include "libc/string.h"

#include <algorithm>
#include <utility>

namespace vrtl {

using namespace hw;

constexpr uint8_t kMonoMode = 7, kVbe800 = 0x6A;
constexpr uint8_t kScan400 = 0x10, kScan200 = 0x80; // of the lines of text modes in the data area

uint32_t Bios::columns() const { return bda<uint16_t>(kWidth); }
uint32_t Bios::rows() const { return bda<uint8_t>(kLastRow) + 1u; }
uint32_t Bios::text_base() const { return bda<uint8_t>(kMode) == kMonoMode ? kMonoText : kText; }
uint32_t Bios::cell(uint8_t page, uint32_t row, uint32_t column) const { return text_base() + ((page * bda<uint16_t>(kPageBytes) + (row * columns() + column) * 2u) & 0x7FFFu); }

void Bios::set_mode(uint8_t mode) {
    const bool clear = !(mode & 0x80u);
    mode &= 0x7Fu;
    if (mode == kVbe800) return void(vbe_set_mode(0x102u | (clear ? 0 : kVbeModeKeep)));
    Vga& vga = _machine->vga();
    const uint8_t flags = bda<uint8_t>(kVideoLines);
    if (!vga.set_mode(mode, flags & kScan200 ? 200 : flags & kScan400 ? 400 : 350)) {
        _console.flush();
        fprintf(stderr, "\r\nvrtl: there is no video mode %02Xh\r\n", mode);
        return;
    }
    const uint32_t columns = vga.crtc(kVgaCrtcColumns) + 1u;
    if (!vga.graphics()) return enter_mode(mode, Layout::kText, columns, vga.lines() / (flags & kScan200 ? 2u : 1u), (vga.crtc(kVgaCrtcMaxScan) & 0x1Fu) + 1u, clear);
    if (mode == 0x13) return enter_mode(mode, Layout::k256, 320, 200, 8, clear);
    const uint32_t lines = mode >= 0x11 ? 480 : mode >= 0x0F ? 350 : 200;
    enter_mode(mode, mode <= 6 ? Layout::kCga : Layout::kPlanes, columns * 8u, lines, lines == 480 ? 16 : lines == 350 ? 14 : 8, clear);
}

// The data area for a mode that the VGA has. width: characters of text modes, else pixels
void Bios::enter_mode(uint8_t number, Layout layout, uint32_t width, uint32_t height, uint32_t char_height, bool clear) {
    _layout = layout, _width = width, _height = height, _vbe_mode = 0;
    _machine->update_window();
    const bool text = layout == Layout::kText, mono = number == kMonoMode || number == 0x0F;
    const uint32_t columns = text ? width : width / 8u, rows = height / char_height;
    // Pages have room for a power of two; the BIOS shows as many as there are.
    uint32_t bytes = text ? columns * rows * 2u : layout == Layout::kPlanes ? columns * height : layout == Layout::kCga ? 0x4000 : 0, page = bytes ? 0x800 : 0;
    while (page < bytes) page *= 2u;
    set_bda(kMode, number);
    set_bda(kWidth, static_cast<uint16_t>(columns));
    set_bda(kPageBytes, static_cast<uint16_t>(page));
    for (uint32_t i = 0; i < 8; ++i) set_bda(kCursor + i * 2u, static_cast<uint16_t>(0));
    set_bda(kCursorShape, static_cast<uint16_t>(char_height > 8 ? (char_height - 3u) << 8 | (char_height - 2u) : 0x0607u));
    set_bda(kPage, static_cast<uint8_t>(0));
    set_bda(kCrtc, static_cast<uint16_t>(mono ? kVgaCrtcIndex - (kVgaColorFirst - kVgaFirst) : kVgaCrtcIndex));
    set_bda(kEquipment, static_cast<uint16_t>((bda<uint16_t>(kEquipment) & ~0x30u) | (mono ? 0x30u : 0x20u)));
    set_bda(kLastRow, static_cast<uint8_t>(rows - 1u));
    set_bda(kCharHeight, static_cast<uint16_t>(char_height));
    const uint16_t font[2] = {static_cast<uint16_t>(char_height == 8 ? kRomFont8 : char_height == 14 ? kRomFont14 : kRomFont16), kRom};
    _vm.put(0x43 * 4u, font);
    show_cursor();
    if (!clear) return;
    Vga& vga = _machine->vga();
    switch (layout) {
    case Layout::kText:
        for (uint32_t i = 0; i < 0x4000; ++i) _vm.put(text_base() + i * 2u, static_cast<uint16_t>(0x0720));
        vga.sync_text_shadow(_vm);
        return;
    case Layout::kCga: _vm.zero(kText, 0x8000); return;
    case Layout::k256: _vm.zero(kGraphics, 0x10000); return;
    case Layout::kPlanes: return vga.clear_planes();
    case Layout::kLinear:
        if (uint8_t* const p = vga.vbe().at(0, vga.vbe().bytes())) memset(p, 0, vga.vbe().bytes());
        return;
    }
}

// The cursor of the shown page to the hardware
void Bios::show_cursor() {
    Vga& vga = _machine->vga();
    const uint8_t page = bda<uint8_t>(kPage);
    if (_layout == Layout::kPlanes) vga.set_start(page * bda<uint16_t>(kPageBytes));
    if (!text_mode()) return;
    const uint16_t at = bda<uint16_t>(kCursor + page * 2u), shape = bda<uint16_t>(kCursorShape);
    const uint32_t start = page * bda<uint16_t>(kPageBytes) / 2u, cursor = start + (at >> 8) * columns() + (at & 0xFFu), height = bda<uint16_t>(kCharHeight);
    // Programs know the shapes of the 8 lines of a CGA.
    uint32_t first = shape >> 8 & 0x1Fu, last = shape & 0x1Fu;
    if (height > 8 && last <= 7 && first <= last) first = first > 3 ? first + height - 8u - 1u : first * height / 8u, last = last > 3 ? last + height - 8u - 1u : (last + 1u) * height / 8u - 1u;
    vga.set_crtc(kVgaCrtcCursorStart, static_cast<uint8_t>(first | (shape >> 8 & kVgaCrtcCursorOff))), vga.set_crtc(kVgaCrtcCursorEnd, static_cast<uint8_t>(last));
    vga.set_crtc(kVgaCrtcCursorHigh, static_cast<uint8_t>(cursor >> 8)), vga.set_crtc(kVgaCrtcCursorLow, static_cast<uint8_t>(cursor));
    vga.set_crtc(kVgaCrtcStartHigh, static_cast<uint8_t>(start >> 8)), vga.set_crtc(kVgaCrtcStartLow, static_cast<uint8_t>(start));
}

// AH=1Bh: what the video system is and does
void Bios::video_state() {
    if (static_cast<uint16_t>(_g->rbx) != 0) return;
    const uint32_t to = linear(_g->es.selector, _g->rdi);
    const abi::Le<uint16_t> functions[2] = {kRomVideo, kRom};
    uint8_t state[64]{};
    memcpy(state, functions, sizeof(functions));
    for (uint32_t i = 0; i < 0x1E; ++i) state[4 + i] = bda<uint8_t>(kMode + i);
    state[0x22] = static_cast<uint8_t>(rows()), state[0x23] = bda<uint8_t>(kCharHeight), state[0x25] = 8; // VGA with a color monitor
    state[0x27] = _layout == Layout::k256 ? 0 : 16, state[0x28] = _layout == Layout::k256 ? 1 : 0; // colors
    state[0x29] = static_cast<uint8_t>(bda<uint16_t>(kPageBytes) ? 0x8000u / bda<uint16_t>(kPageBytes) : 1u);
    state[0x2A] = _height == 200 ? 0 : _height == 350 ? 1 : _height == 480 ? 3 : 2, state[0x31] = 3; // lines; 256 KiB
    _vm.put(to, state);
    set_low(_g->rax, 0x1B);
}

// Registers, data area and mode, for AH=1Ch and VBE
uint32_t Bios::save_video(uint32_t at, bool save, bool restore) {
    const uint32_t first = at;
    Vga& vga = _machine->vga();
    Vbe& vbe = vga.vbe();
    auto move = [&](void* data, size_t n) {
        uint8_t* const guest = _vm.at(at, n);
        if (guest && save) memcpy(guest, data, n);
        if (guest && restore) memcpy(data, guest, n);
        at += static_cast<uint32_t>(n);
    };
    struct {
        uint32_t mode, bank, pitch, start, width, height, dac_bits;
        uint8_t layout, pad[3];
    } s{vbe.mode() ? vbe.mode()->number : 0u, vga.bank(), vbe.pitch(), vbe.start(), _width, _height, vga.dac_bits(), static_cast<uint8_t>(_layout), {}};
    move(&s, sizeof(s));
    if (restore) {
        const VbeMode* const mode = Vbe::find(s.mode);
        const bool linear = mode && mode->linear() && vga.set_mode(_vm, *mode);
        if (linear) vbe.set_pitch(s.pitch), vbe.set_start(s.start);
        else vbe.leave();
        vga.set_bank(linear && vbe.bytes() && s.bank < vbe.bytes() / Vbe::kBank ? s.bank : 0u);
        if (s.dac_bits == 6 || s.dac_bits == 8) vga.set_dac_bits(s.dac_bits);
        _layout = linear ? Layout::kLinear : s.layout < static_cast<uint8_t>(Layout::kLinear) ? static_cast<Layout>(s.layout) : Layout::kText;
        if (linear) {
            _width = mode->width, _height = mode->height;
            _vbe_mode = mode->number;
        } else {
            _vbe_mode = 0;
            if (s.width > 0 && s.width <= 4096) _width = s.width;
            if (s.height > 0 && s.height <= 4096) _height = s.height;
        }
    }
    vga.each_state(move);
    for (const auto& [from, to] : {std::pair{kMode, kCrtc + 4u}, std::pair{kLastRow, kDisplay + 1u}}) {
        if (uint8_t* const b = _vm.at(0x400u + from, to - from)) move(b, to - from);
        else at += static_cast<uint32_t>(to - from);
    }
    if (restore) _machine->update_window();
    return at - first;
}

// --- Characters ---

void Bios::scroll(uint8_t lines, uint8_t attribute, uint32_t top, uint32_t left, uint32_t bottom, uint32_t right, bool down) {
    const uint32_t cols = std::min(columns(), 256u), rws = rows();
    if (!cols || !rws) return;
    if (bottom >= rws) bottom = rws - 1u;
    if (right >= cols) right = cols - 1u;
    if (top > bottom || left > right) return;
    const uint32_t height = bottom - top + 1u, n = lines == 0 || lines > height ? height : lines;
    const uint32_t raw_unit = bda<uint16_t>(kCharHeight);
    const uint32_t unit = text_mode() ? 1u : std::clamp(raw_unit, 1u, 32u);
    const uint8_t page = bda<uint8_t>(kPage);
    const uint32_t page_off = page * bda<uint16_t>(kPageBytes);
    const uint32_t tbase = text_base();
    Vbe& vbe = _machine->vga().vbe();
    const VbeMode* const vbe_mode = _layout == Layout::kLinear ? vbe.mode() : nullptr;
    for (uint32_t i = 0; i < height * unit; ++i) {
        const uint32_t to = down ? (bottom + 1u) * unit - 1u - i : top * unit + i;
        const bool blank = i >= (height - n) * unit;
        const uint32_t from = down ? to - n * unit : to + n * unit;
        if (text_mode()) {
            const uint32_t span = (right - left + 1u) * 2u;
            const uint32_t dst_off = (page_off + (to * cols + left) * 2u) & 0x7FFFu;
            const uint32_t src_off = (page_off + (from * cols + left) * 2u) & 0x7FFFu;
            if (dst_off + span <= 0x8000u && (blank || src_off + span <= 0x8000u)) {
                uint8_t* const dst = _vm.at(tbase + dst_off, span);
                if (dst) {
                    if (blank) {
                        const uint16_t fill = static_cast<uint16_t>(attribute << 8 | ' ');
                        for (uint32_t k = 0; k < span; k += 2u) memcpy(dst + k, &fill, 2u);
                    } else if (uint8_t* const src = _vm.at(tbase + src_off, span)) {
                        memmove(dst, src, span);
                    }
                    continue;
                }
            }
            for (uint32_t x = left; x <= right; ++x) _vm.put(cell(page, to, x), blank ? static_cast<uint16_t>(attribute << 8 | ' ') : _vm.get<uint16_t>(cell(page, from, x)));
        } else {
            if (to >= _height) continue;
            const bool src_ok = !blank && from < _height;
            const uint32_t x0 = left * 8u;
            const uint32_t x1 = std::min((right + 1u) * 8u, _width);
            if (x0 >= x1) continue;
            if (_layout == Layout::k256) {
                const uint32_t span = x1 - x0;
                if (uint8_t* const dst = _vm.at(kGraphics + to * _width + x0, span)) {
                    if (!src_ok) memset(dst, attribute, span);
                    else if (uint8_t* const src = _vm.at(kGraphics + from * _width + x0, span)) memmove(dst, src, span);
                    continue;
                }
            } else if (_layout == Layout::kLinear && vbe_mode) {
                const uint32_t bpp = vbe_mode->bytes();
                const uint32_t span = (x1 - x0) * bpp;
                const uint32_t pitch = vbe.pitch();
                const uint32_t base = vbe.start();
                if (uint8_t* const dst = vbe.at(base + to * pitch + x0 * bpp, span)) {
                    if (!src_ok) {
                        if (bpp == 1u) memset(dst, attribute, span);
                        else if (attribute == 0u) memset(dst, 0, span);
                        else {
                            for (uint32_t x = x0; x < x1; ++x) vbe.set_pixel(x, to, attribute);
                        }
                    } else if (uint8_t* const src = vbe.at(base + from * pitch + x0 * bpp, span)) {
                        memmove(dst, src, span);
                    }
                    continue;
                }
            }
            for (uint32_t x = x0; x < x1; ++x)
                plot(page, x, to, !src_ok ? attribute & 0x7Fu : pixel(page, x, from) & 0x7Fu);
        }
    }
    if (_layout == Layout::kLinear && vbe_mode) vbe.invalidate_bands();
    if (text_mode()) {
        if (attribute != 0x07u) _machine->vga().mark_text_active();
        else if (!_machine->vga().text_active()) _machine->vga().sync_text_shadow(_vm);
    }
}

void Bios::teletype(uint8_t c, uint8_t color) {
    const uint32_t cols = columns(), rws = rows();
    if (!cols || !rws) return;
    const uint8_t page = bda<uint8_t>(kPage);
    const uint16_t at = bda<uint16_t>(kCursor + page * 2u);
    uint32_t column = std::min<uint32_t>(at & 0xFFu, cols - 1u), row = std::min<uint32_t>(at >> 8, rws - 1u);
    if (c == '\b') column -= column ? 1u : 0u;
    else if (c == '\r') column = 0;
    else if (c == '\n') ++row;
    else if (c != 7) {
        if (text_mode()) {
            const uint32_t addr = cell(page, row, column);
            _vm.put(addr, c);
            if (_ansi_used) _vm.put(addr + 1u, _ansi_attr);
            _machine->vga().sync_text_byte(addr, c);
        } else {
            draw(page, c, color, row, column);
        }
        if (++column >= cols) column = 0, ++row;
    }
    if (row >= rws) {
        row = rws - 1u;
        scroll(1, text_mode() ? (_ansi_used ? _ansi_attr : _vm.get<uint8_t>(cell(page, row, column) + 1u)) : 0, 0, 0, row, cols - 1u, false);
    }
    set_bda(kCursor + page * 2u, static_cast<uint16_t>(row << 8 | column));
    show_cursor();
}

void Bios::ansi_exec(uint8_t cmd) {
    static constexpr uint8_t kAnsiToVga[8] = {0, 4, 2, 6, 1, 5, 3, 7};
    const uint32_t cols = columns(), rws = rows();
    if (!cols || !rws) return;
    const uint8_t page = bda<uint8_t>(kPage);
    const uint16_t at = bda<uint16_t>(kCursor + page * 2u);
    uint32_t col = at & 0xFFu, row = at >> 8;
    const uint32_t p0 = _ansi_nparams ? _ansi_params[0] : 0u;
    const uint32_t p1 = _ansi_nparams > 1u ? _ansi_params[1] : 0u;
    switch (cmd) {
    case 'H': case 'f': {
        row = p0 ? p0 - 1u : 0u;
        col = p1 ? p1 - 1u : 0u;
        if (row >= rws) row = rws - 1u;
        if (col >= cols) col = cols - 1u;
        set_bda(kCursor + page * 2u, static_cast<uint16_t>(row << 8 | col));
        show_cursor();
        return;
    }
    case 'A': row = row > (p0 ? p0 : 1u) ? row - (p0 ? p0 : 1u) : 0u; set_bda(kCursor + page * 2u, static_cast<uint16_t>(row << 8 | col)); show_cursor(); return;
    case 'B': row += p0 ? p0 : 1u; if (row >= rws) row = rws - 1u; set_bda(kCursor + page * 2u, static_cast<uint16_t>(row << 8 | col)); show_cursor(); return;
    case 'C': col += p0 ? p0 : 1u; if (col >= cols) col = cols - 1u; set_bda(kCursor + page * 2u, static_cast<uint16_t>(row << 8 | col)); show_cursor(); return;
    case 'D': col = col > (p0 ? p0 : 1u) ? col - (p0 ? p0 : 1u) : 0u; set_bda(kCursor + page * 2u, static_cast<uint16_t>(row << 8 | col)); show_cursor(); return;
    case 's': _ansi_saved = at; return;
    case 'u': set_bda(kCursor + page * 2u, _ansi_saved); show_cursor(); return;
    case 'J':
        if (p0 == 2u) {
            scroll(0, _ansi_attr, 0, 0, rws - 1u, cols - 1u, false);
            set_bda(kCursor + page * 2u, static_cast<uint16_t>(0));
            show_cursor();
        }
        return;
    case 'K':
        if (text_mode()) {
            for (uint32_t x = col; x < cols; ++x) _vm.put(cell(page, row, x), static_cast<uint16_t>(_ansi_attr << 8 | ' '));
            _machine->vga().mark_text_active();
        }
        return;
    case 'm': {
        _ansi_used = true;
        if (text_mode()) _machine->vga().mark_text_active();
        const uint32_t cnt = _ansi_nparams ? _ansi_nparams : 1u;
        for (uint32_t i = 0; i < cnt; ++i) {
            const uint16_t v = _ansi_nparams ? _ansi_params[i] : 0u;
            if (v == 0) _ansi_attr = 0x07;
            else if (v == 1) _ansi_attr |= 0x08;
            else if (v == 5) _ansi_attr |= 0x80;
            else if (v == 7) _ansi_attr = static_cast<uint8_t>(((_ansi_attr & 0x07u) << 4) | ((_ansi_attr >> 4) & 0x07u) | (_ansi_attr & 0x88u));
            else if (v >= 30 && v <= 37) _ansi_attr = static_cast<uint8_t>((_ansi_attr & 0xF8u) | kAnsiToVga[v - 30]);
            else if (v >= 40 && v <= 47) _ansi_attr = static_cast<uint8_t>((_ansi_attr & 0x8Fu) | (kAnsiToVga[v - 40] << 4));
        }
        return;
    }
    default: return;
    }
}

void Bios::put_char(uint8_t c, uint8_t color) {
    if (text_mode()) {
        if (_ansi_state == 0 && c == 0x1Bu) {
            _ansi_state = 1;
            return;
        }
        if (_ansi_state == 1) {
            if (c == '[') {
                _ansi_state = 2, _ansi_nparams = 0, _ansi_params[0] = 0;
                return;
            }
            _ansi_state = 0;
        } else if (_ansi_state == 2) {
            if (c >= '0' && c <= '9') {
                if (!_ansi_nparams) _ansi_nparams = 1, _ansi_params[0] = 0;
                _ansi_params[_ansi_nparams - 1u] = static_cast<uint16_t>(_ansi_params[_ansi_nparams - 1u] * 10u + (c - '0'));
                return;
            }
            if (c == ';') {
                if (!_ansi_nparams) _ansi_nparams = 1, _ansi_params[0] = 0;
                if (_ansi_nparams < 8u) _ansi_params[_ansi_nparams++] = 0;
                return;
            }
            if (c >= 0x40 && c <= 0x7E) {
                _ansi_state = 0;
                ansi_exec(c);
                return;
            }
            _ansi_state = 0;
        }
    }
    teletype(c, color);
    if (!_machine->screen_shown()) _console.write(c);
}

// --- Services ---

void Bios::video() {
    const uint8_t page = static_cast<uint8_t>(_g->rbx >> 8) & 7u, bl = static_cast<uint8_t>(_g->rbx);
    const uint32_t cursor = kCursor + page * 2u;
    const uint16_t at = bda<uint16_t>(cursor), cx = static_cast<uint16_t>(_g->rcx), dx = static_cast<uint16_t>(_g->rdx);
    const uint32_t row = at >> 8, column = at & 0xFFu;
    switch (ah()) {
    case 0x00: return set_mode(al());
    case 0x01: return set_bda(kCursorShape, cx), show_cursor();
    case 0x02: return set_bda(cursor, dx), show_cursor();
    case 0x03: return set16(_g->rcx, bda<uint16_t>(kCursorShape)), set16(_g->rdx, at);
    case 0x05: return set_bda(kPage, static_cast<uint8_t>(al() & 7u)), show_cursor();
    case 0x06:
    case 0x07: return scroll(al(), static_cast<uint8_t>(_g->rbx >> 8), cx >> 8, cx & 0xFFu, dx >> 8, dx & 0xFFu, ah() == 0x07);
    case 0x08: return set16(_g->rax, text_mode() ? _vm.get<uint16_t>(cell(page, row, column)) : 0);
    case 0x09:
    case 0x0A:
        if (!columns() || !rows()) return;
        if (text_mode()) _machine->vga().mark_text_active();
        for (uint32_t i = 0; i < cx && row * columns() + column + i < rows() * columns(); ++i) {
            const uint32_t x = column + i;
            if (!text_mode()) {
                draw(page, al(), bl, row + x / columns(), x % columns());
                continue;
            }
            _vm.put(cell(page, row, x), al());
            if (ah() == 0x09) _vm.put(cell(page, row, x) + 1u, bl);
        }
        return;
    case 0x0B: { // the palettes of a CGA
        Vga& vga = _machine->vga();
        if (page == 0) return vga.set_attr(0, static_cast<uint8_t>((bl & 7u) | (bl & 8u) << 1));
        for (uint32_t i = 1; i < 4; ++i) vga.set_attr(i, static_cast<uint8_t>((i * 2u + (bl & 1u)) | 0x10u));
        return;
    }
    case 0x0C: return plot(page, cx, dx, al());
    case 0x0D: return set_low(_g->rax, pixel(page, cx, dx));
    case 0x0E: return put_char(al(), bl);
    case 0x0F:
        set16(_g->rax, columns() << 8 | bda<uint8_t>(kMode));
        return set_high(_g->rbx, bda<uint8_t>(kPage));
    case 0x10: return palette();
    case 0x11: return fonts();
    case 0x12:
        if (bl == 0x10) return set16(_g->rbx, 3), set16(_g->rcx, 9); // color, 256 KiB
        if (bl == 0x30 && al() <= 2) set_bda(kVideoLines, static_cast<uint8_t>((bda<uint8_t>(kVideoLines) & ~(kScan200 | kScan400)) | (al() == 0 ? kScan200 : al() == 2 ? kScan400 : 0))); // with the next mode
        if (bl >= 0x30 && bl <= 0x36) set_low(_g->rax, 0x12);
        return;
    case 0x13: {
        if (text_mode()) _machine->vga().mark_text_active();
        const bool attributes = al() & 2u;
        uint32_t from = linear(_g->es.selector, _g->rbp);
        const uint32_t cols = columns(), rws = rows();
        if (!cols || !rws) return;
        uint32_t r = std::min<uint32_t>(dx >> 8, rws - 1u), col = std::min<uint32_t>(dx & 0xFFu, cols - 1u);
        for (uint32_t i = 0; i < cx; ++i) {
            const uint8_t c = _vm.get<uint8_t>(from++), a = attributes ? _vm.get<uint8_t>(from++) : bl;
            if (c == '\b') { if (col) --col; }
            else if (c == '\r') col = 0;
            else if (c == '\n') ++r;
            else if (c != 7) {
                if (text_mode()) {
                    const uint32_t addr = cell(page, r, col);
                    _vm.put(addr, static_cast<uint16_t>((uint16_t{a} << 8) | c));
                    _machine->vga().sync_text_byte(addr, c);
                } else {
                    draw(page, c, a, r, col);
                }
                if (++col >= cols) col = 0, ++r;
            }
            if (r >= rws) {
                r = rws - 1u;
                scroll(1, text_mode() ? a : 0, 0, 0, r, cols - 1u, false);
            }
            if (!_machine->screen_shown()) _console.write(c);
        }
        set_bda(cursor, (al() & 1u) ? static_cast<uint16_t>((r << 8) | col) : at);
        show_cursor();
        return;
    }
    case 0x1A:
        if (al() == 0) set_low(_g->rax, 0x1A), set16(_g->rbx, 0x0008); // VGA with a color monitor
        return;
    case 0x1B: return video_state();
    case 0x1C: {
        constexpr uint32_t kBlock = 64;
        const uint32_t to = linear(_g->es.selector, _g->rbx), n = save_video(to, al() == 1, al() == 2);
        if (al() == 0) set16(_g->rbx, (n + kBlock - 1u) / kBlock);
        return set_low(_g->rax, 0x1C);
    }
    case 0x4F: return set16(_g->rax, vbe() ? kVbeOk : kVbeFailed);
    default: return;
    }
}

} // namespace vrtl
