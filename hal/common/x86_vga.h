// Legacy 80x25 VGA text console for BIOS boot.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stdint.h>

namespace hal::x86 {

template<uintptr_t kVgaTextBase>
struct VgaText {
    static constexpr uint32_t kVgaCols = 80;
    static constexpr uint32_t kVgaRows = 25;
    uint32_t row = 0;
    uint32_t col = 0;
    uint8_t  esc = 0;  // 0=normal, 1=got ESC, 2=in CSI
    uint32_t csi_n = 0;
    bool     csi_has = false;

    void clear() {
        auto* vga = reinterpret_cast<volatile uint16_t*>(kVgaTextBase);
        for (uint32_t i = 0; i < kVgaCols * kVgaRows; ++i) vga[i] = 0x0720u;
        row = col = 0;
    }

    void putc(char c) {
        auto* vga = reinterpret_cast<volatile uint16_t*>(kVgaTextBase);
        if (esc == 1) {
            if (c == '[') { esc = 2; csi_n = 0; csi_has = false; return; }
            esc = 0;
        } else if (esc == 2) {
            if (c >= '0' && c <= '9') {
                csi_n = csi_n * 10u + static_cast<uint32_t>(c - '0');
                csi_has = true;
                return;
            }
            if (c == ';' || c == '?') return;
            const uint32_t n = csi_has && csi_n ? csi_n : 1u;
            esc = 0;
            if (c == 'K') {
                for (uint32_t i = col; i < kVgaCols; ++i) vga[row * kVgaCols + i] = 0x0720u;
            } else if (c == 'D') {
                col = (col > n) ? (col - n) : 0u;
            } else if (c == 'C') {
                col = (col + n < kVgaCols) ? (col + n) : (kVgaCols - 1u);
            } else if (c == 'H' || c == 'f') {
                row = 0; col = 0;
            } else if (c == 'J' && csi_n == 2u) {
                clear();
            }
            return;
        }
        if (c == '\x1b') {
            esc = 1;
            return;
        }
        if (c == '\r') {
            col = 0;
            return;
        }
        if (c == '\n') {
            col = 0;
            ++row;
        } else if (c == '\b') {
            if (col > 0) --col;
            return;
        } else if (c >= 0x20 && c < 0x7F) {
            vga[row * kVgaCols + col] = static_cast<uint16_t>(0x0700u | static_cast<uint8_t>(c));
            ++col;
            if (col >= kVgaCols) {
                col = 0;
                ++row;
            }
        }
        if (row >= kVgaRows) {
            for (uint32_t r = 1; r < kVgaRows; ++r) {
                for (uint32_t col = 0; col < kVgaCols; ++col) {
                    vga[(r - 1) * kVgaCols + col] = vga[r * kVgaCols + col];
                }
            }
            for (uint32_t col = 0; col < kVgaCols; ++col) {
                vga[(kVgaRows - 1) * kVgaCols + col] = 0x0720u;
            }
            row = kVgaRows - 1;
        }
    }

    void update_cursor(void (*outb)(uint16_t, uint8_t)) const {
        const uint16_t pos = static_cast<uint16_t>(row * kVgaCols + col);
        outb(0x3D4u, 0x0Eu);
        outb(0x3D5u, static_cast<uint8_t>(pos >> 8));
        outb(0x3D4u, 0x0Fu);
        outb(0x3D5u, static_cast<uint8_t>(pos & 0xFFu));
    }
};

} // namespace hal::x86
