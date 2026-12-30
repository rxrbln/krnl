// vrtl: the BIOS: palette and fonts
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bios_data.h"
#include "dos.h"

namespace vrtl {

using namespace hw;

// INT 10h, AH=10h: attribute registers and palette
void Bios::palette() {
    Vga& vga = _machine->vga();
    const uint8_t bl = static_cast<uint8_t>(_g->rbx), bh = static_cast<uint8_t>(_g->rbx >> 8);
    const uint32_t es_dx = linear(_g->es.selector, _g->rdx), first = static_cast<uint16_t>(_g->rbx), n = static_cast<uint16_t>(_g->rcx);
    auto set_mode_bit = [&vga](uint8_t bit, bool on) { vga.set_attr(kVgaAttrMode, static_cast<uint8_t>(on ? vga.attr(kVgaAttrMode) | bit : vga.attr(kVgaAttrMode) & ~bit)); };
    const uint8_t mask = vga.dac_bits() == 8 ? 0xFF : 0x3F;
    switch (al()) {
    case 0x00:
        if (bl < kVgaAttrRegs) vga.set_attr(bl, bh);
        return;
    case 0x01: return vga.set_attr(kVgaAttrBorder, bh);
    case 0x02:
        for (uint32_t i = 0; i < 17; ++i) vga.set_attr(i < 16 ? i : kVgaAttrBorder, _vm.get<uint8_t>(es_dx + i));
        return;
    case 0x03: return set_mode_bit(kVgaAttrBlink, bl);
    case 0x07: return bl < kVgaAttrRegs ? set_high(_g->rbx, vga.attr(bl)) : void();
    case 0x08: return set_high(_g->rbx, vga.attr(kVgaAttrBorder));
    case 0x09:
        for (uint32_t i = 0; i < 17; ++i) _vm.put(es_dx + i, vga.attr(i < 16 ? i : kVgaAttrBorder));
        return;
    case 0x10: {
        uint8_t(&c)[3] = vga.dac(first);
        c[0] = static_cast<uint8_t>(_g->rdx >> 8 & mask), c[1] = static_cast<uint8_t>(_g->rcx >> 8 & mask), c[2] = static_cast<uint8_t>(_g->rcx & mask);
        return;
    }
    case 0x12:
    case 0x17: {
        const uint32_t cnt = n > 256u ? 256u : n;
        for (uint32_t i = 0; i < cnt * 3u; ++i) {
            uint8_t& c = vga.dac(first + i / 3u)[i % 3u];
            if (al() == 0x12) c = _vm.get<uint8_t>(es_dx + i) & mask;
            else _vm.put(es_dx + i, c);
        }
        return;
    }
    case 0x15: {
        const uint8_t(&c)[3] = vga.dac(first);
        set_high(_g->rdx, c[0]), set_high(_g->rcx, c[1]), set_low(_g->rcx, c[2]);
        return;
    }
    case 0x13: // 4 pages of 64 colors or 16 of 16
        if (bl == 0) return set_mode_bit(kVgaAttrSelect54, bh);
        return vga.set_attr(kVgaAttrSelect, static_cast<uint8_t>(vga.attr(kVgaAttrMode) & kVgaAttrSelect54 ? bh & 15u : (bh & 3u) << 2));
    case 0x1A: {
        const bool small = vga.attr(kVgaAttrMode) & kVgaAttrSelect54;
        const uint8_t select = vga.attr(kVgaAttrSelect);
        return set16(_g->rbx, static_cast<uint32_t>(small ? select & 15u : select >> 2 & 3u) << 8 | small);
    }
    case 0x1B: {
        const uint32_t cnt = n > 256u ? 256u : n;
        for (uint32_t i = 0; i < cnt; ++i) {
            uint8_t(&c)[3] = vga.dac(first + i);
            c[0] = c[1] = c[2] = static_cast<uint8_t>((c[0] * 77u + c[1] * 151u + c[2] * 28u) >> 8);
        }
        return;
    }
    default: return;
    }
}

// INT 10h, AH=11h: character generator
void Bios::fonts() {
    Vga& vga = _machine->vga();
    const uint8_t which = al() & 0x0Fu, bl = static_cast<uint8_t>(_g->rbx), bh = static_cast<uint8_t>(_g->rbx >> 8);
    struct Font { uint32_t at, height; };
    const Font rom = which == 1 ? Font{kRomFont14, 14} : which == 2 ? Font{kRomFont8, 8} : Font{kRomFont16, 16};
    if (al() < 0x20) {
        if (which == 3) return vga.set_fonts(bl);
        const bool user = which == 0;
        const uint32_t height = user ? bh : rom.height, from = user ? linear(_g->es.selector, _g->rbp) : linear(kRom, rom.at);
        const uint32_t first = user ? static_cast<uint16_t>(_g->rdx) : 0, n = user ? static_cast<uint16_t>(_g->rcx) : 256;
        if (!text_mode() || which > 4 || height == 0 || height > Vga::kGlyph) return;
        for (uint32_t i = 0; i < n * height; ++i) vga.set_glyph(bl, first + i / height, i % height, _vm.get<uint8_t>(from + i));
        if (al() < 0x10) return;
        const uint32_t rows = vga.lines() / (vga.crtc(kVgaCrtcMaxScan) & kVgaCrtcDoubleScan ? 2u : 1u) / height; // as many as fit
        if (!rows) return;
        set_bda(kCharHeight, static_cast<uint16_t>(height));
        set_bda(kLastRow, static_cast<uint8_t>(rows - 1u));
        set_bda(kPageBytes, static_cast<uint16_t>((rows * columns() * 2u + 0xFFu) & ~0xFFu));
        vga.set_crtc(kVgaCrtcMaxScan, static_cast<uint8_t>((vga.crtc(kVgaCrtcMaxScan) & ~0x1Fu) | (height - 1u)));
        return show_cursor();
    }
    if (al() == 0x30) {
        // The vectors, 8x14, 8x8, its upper half, and 8x16; the additions for 9 dots are empty.
        constexpr uint32_t kFonts[] = {0, 0, kRomFont14, kRomFont8, kRomFont8 + kFont8 / 2u, kRomNothing, kRomFont16, kRomNothing};
        uint16_t at[2] = {static_cast<uint16_t>(kFonts[bh & 7u]), kRom};
        if (bh < 2)
            for (uint32_t i = 0; i < 2; ++i) at[i] = _vm.get<uint16_t>((bh ? 0x43 : 0x1F) * 4u + i * 2u);
        set_seg(_g->es, at[1]), set16(_g->rbp, at[0]);
        set16(_g->rcx, bda<uint16_t>(kCharHeight));
        return set_low(_g->rdx, bda<uint8_t>(kLastRow));
    }
    if (al() > 0x24) return;
    const uint32_t height = al() == 0x21 ? static_cast<uint16_t>(_g->rcx) : al() == 0x22 ? 14 : al() == 0x23 ? 8 : 16;
    const uint16_t at[2] = {al() <= 0x21 ? static_cast<uint16_t>(_g->rbp) : static_cast<uint16_t>(height == 14 ? kRomFont14 : height == 8 ? kRomFont8 : kRomFont16), al() <= 0x21 ? _g->es.selector : kRom};
    _vm.put((al() == 0x20 ? 0x1F : 0x43) * 4u, at);
    if (al() == 0x20 || !height || text_mode()) return;
    set_bda(kCharHeight, static_cast<uint16_t>(height));
    const uint32_t rows = _height / height;
    if (rows) set_bda(kLastRow, static_cast<uint8_t>(rows - 1u));
}

} // namespace vrtl
