// Legacy 80x25 VGA text console for BIOS boot.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "ansi_text.h"

#include <stdint.h>

namespace hal::x86 {

template<uintptr_t kVgaTextBase>
struct VgaText : AnsiText<VgaText<kVgaTextBase>> {
    static constexpr uint32_t kVgaCols = 80;
    static constexpr uint32_t kVgaRows = 25;
    static constexpr uint16_t kBlank = 0x0720u;

    static constexpr uint32_t columns() { return kVgaCols; }
    static constexpr uint32_t rows() { return kVgaRows; }
    static volatile uint16_t* cells(uint32_t row) { return reinterpret_cast<volatile uint16_t*>(kVgaTextBase) + row * kVgaCols; }

    void clear() {
        for (uint32_t r = 0; r < kVgaRows; ++r) erase(r, 0, kVgaCols);
        this->row = this->col = 0;
    }

    void putc(char c) { this->feed(c); }

    void draw(uint32_t row, uint32_t col, uint8_t code, uint8_t attribute) { cells(row)[col] = static_cast<uint16_t>(attribute << 8 | code); }
    void erase(uint32_t row, uint32_t from, uint32_t to) {
        for (; from < to; ++from) cells(row)[from] = kBlank;
    }
    uint32_t advance() {
        auto* vga = cells(0);
        for (uint32_t i = 0; i < kVgaCols * (kVgaRows - 1u); ++i) vga[i] = vga[i + kVgaCols];
        erase(kVgaRows - 1u, 0, kVgaCols);
        return kVgaRows - 1u;
    }

    // A hidden cursor is placed below the screen: its shape is the firmware's.
    void update_cursor(void (*outb)(uint16_t, uint8_t)) const {
        const uint16_t pos = static_cast<uint16_t>(this->cursor_visible ? this->row * kVgaCols + this->col : kVgaRows * kVgaCols);
        outb(0x3D4u, 0x0Eu);
        outb(0x3D5u, static_cast<uint8_t>(pos >> 8));
        outb(0x3D4u, 0x0Fu);
        outb(0x3D5u, static_cast<uint8_t>(pos & 0xFFu));
    }
};

} // namespace hal::x86
