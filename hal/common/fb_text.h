// Text console on a 32 bpp boot framebuffer: the embedded 8x8 font at double height
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "ansi_text.h"
#include "boot_mods.h"

namespace hal {

struct FbText : AnsiText<FbText> {
    static constexpr uint32_t kCellWidth = 8, kCellHeight = 16;

    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t stride = 0; // in pixels
    uint32_t fg = 0x00f0f4ff;
    volatile uint32_t* pixels = nullptr;
    uint32_t dirty_top = ~0u, dirty_bottom = 0; // rows changed since take_dirty(), for consoles that copy the frame

    uint32_t columns() const { return width / kCellWidth; }
    uint32_t rows() const { return height / kCellHeight; }

    void mark(uint32_t top, uint32_t bottom) {
        if (top < dirty_top) dirty_top = top;
        if (bottom > dirty_bottom) dirty_bottom = bottom > height ? height : bottom;
    }

    bool take_dirty(uint32_t& top, uint32_t& bottom) {
        if (dirty_top >= dirty_bottom) return false;
        top = dirty_top, bottom = dirty_bottom;
        dirty_top = ~0u, dirty_bottom = 0;
        return true;
    }

    void attach(uintptr_t address) {
        pixels = reinterpret_cast<volatile uint32_t*>(address);
        clear(0, height, 0, width);
    }

    void clear(uint32_t top, uint32_t bottom, uint32_t left, uint32_t right) {
        mark(top, bottom);
        for (uint32_t y = top; y < bottom; ++y)
            for (uint32_t x = left; x < right; ++x)
                pixels[y * stride + x] = 0;
    }

    void erase(uint32_t row, uint32_t from, uint32_t to) {
        clear(row * kCellHeight, (row + 1u) * kCellHeight, from * kCellWidth, to < columns() ? to * kCellWidth : width);
    }

    // Reading a framebuffer is slow, so the text goes on at the top instead of moving up.
    // Keep the first line visible so a KVM user can distinguish krnl from the boot loader.
    uint32_t advance() {
        const uint32_t row = rows() > 1u ? 1u : 0u;
        erase(row, 0, columns());
        return row;
    }

    // Colors of VGA text; the plain one is fg.
    uint32_t rgb(uint32_t color) const {
        if (color == kPlain) return fg;
        const uint32_t on = color & 8u ? 0xFFu : 0xAAu, off = color & 8u ? 0x55u : 0u;
        return (color & 4u ? on : off) << 16 | (color & 2u ? on : off) << 8 | (color & 1u ? on : off);
    }

    void draw(uint32_t row, uint32_t col, uint8_t code, uint8_t attribute) {
        const uint32_t ink = rgb(attribute & 15u), paper = attribute >> 4 ? rgb(attribute >> 4) : 0u;
        const uint32_t top = row * kCellHeight, left = col * kCellWidth;
        const uint8_t* glyph = g_mod_font8x8_start + 4 + code * 8; // PSF1
        mark(top, top + kCellHeight);
        for (uint32_t y = 0; y < kCellHeight; ++y)
            for (uint32_t x = 0; x < kCellWidth; ++x)
                pixels[(top + y) * stride + left + x] = glyph[y / 2] & (0x80u >> x) ? ink : paper;
    }

    // Draws or removes the cursor, an underline.
    void invert_cursor() {
        const uint32_t bottom = (row + 1u) * kCellHeight;
        mark(bottom - 2u, bottom);
        for (uint32_t y = bottom - 2u; y < bottom; ++y)
            for (uint32_t x = 0; x < kCellWidth; ++x) {
                volatile uint32_t& pixel = pixels[y * stride + col * kCellWidth + x];
                pixel = pixel ^ fg;
            }
    }

    void write(const char* str, size_t len) {
        if (!pixels || !columns() || !rows()) return;
        if (cursor_drawn) invert_cursor();
        for (size_t i = 0; i < len; ++i) feed(str[i]);
        cursor_drawn = cursor_visible;
        if (cursor_drawn) invert_cursor();
    }

private:
    bool cursor_drawn = false;
};

} // namespace hal
