// Text console on a 32 bpp boot framebuffer: the embedded 8x8 font at single or double height
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "ansi_text.h"
#include "boot_mods.h"

namespace hal {

template<uint32_t Height>
struct FramebufferText : AnsiText<FramebufferText<Height>> {
    using Base = AnsiText<FramebufferText<Height>>;
    static_assert(Height == 8 || Height == 16);
    static constexpr uint32_t kCellWidth = 8, kCellHeight = Height;

    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t stride = 0; // in pixels
    uint32_t fg = 0x00f0f4ff;
    uint32_t bg = 0;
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
        if (cached())
            for (uint32_t i = 0; i < rows() * columns(); ++i) cells[i] = 0;
        clear(0, height, 0, width);
    }

    void clear(uint32_t top, uint32_t bottom, uint32_t left, uint32_t right) {
        mark(top, bottom);
        for (uint32_t y = top; y < bottom; ++y)
            for (uint32_t x = left; x < right; ++x)
                pixels[y * stride + x] = bg;
    }

    void erase(uint32_t row, uint32_t from, uint32_t to) {
        if (cached())
            for (uint32_t c = from; c < to; ++c) cells[row * columns() + c] = 0;
        clear(row * kCellHeight, (row + 1u) * kCellHeight, from * kCellWidth, to < columns() ? to * kCellWidth : width);
    }

    uint32_t advance() {
        const uint32_t last = rows() - 1u;
        if (cached()) {
            // Avoid reading uncached video memory. Only repaint cells that change.
            const uint32_t cols = columns();
            for (uint32_t i = 0; i < last * cols; ++i) {
                const uint16_t next = cells[i + cols];
                if (cells[i] == next) continue;
                if (next) draw(i / cols, i % cols, next & 255u, next >> 8);
                else erase(i / cols, i % cols, i % cols + 1u);
            }
        } else {
            // Larger modes still scroll without an allocator during early boot.
            for (uint32_t y = 0; y < last * kCellHeight; ++y)
                for (uint32_t x = 0; x < width; ++x)
                    pixels[y * stride + x] = pixels[(y + kCellHeight) * stride + x];
        }
        mark(0, rows() * kCellHeight);
        erase(last, 0, columns());
        return last;
    }

    // Colors of VGA text; the plain one is fg.
    uint32_t rgb(uint32_t color) const {
        if (color == Base::kPlain) return fg;
        const uint32_t on = color & 8u ? 0xFFu : 0xAAu, off = color & 8u ? 0x55u : 0u;
        return (color & 4u ? on : off) << 16 | (color & 2u ? on : off) << 8 | (color & 1u ? on : off);
    }

    void draw(uint32_t row, uint32_t col, uint8_t code, uint8_t attribute) {
        if (cached()) cells[row * columns() + col] = static_cast<uint16_t>(attribute << 8 | code);
        const uint32_t ink = rgb(attribute & 15u), paper = attribute >> 4 ? rgb(attribute >> 4) : bg;
        const uint32_t top = row * kCellHeight, left = col * kCellWidth;
        const uint8_t* glyph = g_mod_font8x8_start + 4 + code * 8; // PSF1
        mark(top, top + kCellHeight);
        for (uint32_t y = 0; y < kCellHeight; ++y)
            for (uint32_t x = 0; x < kCellWidth; ++x)
                pixels[(top + y) * stride + left + x] = glyph[y / (Height / 8)] & (0x80u >> x) ? ink : paper;
    }

    // Draws or removes the cursor, an underline.
    void invert_cursor() {
        const uint32_t bottom = (this->row + 1u) * kCellHeight;
        mark(bottom - 2u, bottom);
        for (uint32_t y = bottom - 2u; y < bottom; ++y)
            for (uint32_t x = 0; x < kCellWidth; ++x) {
                volatile uint32_t& pixel = pixels[y * stride + this->col * kCellWidth + x];
                pixel = pixel ^ fg;
            }
    }

    void write(const char* str, size_t len) {
        if (!pixels || !columns() || !rows()) return;
        if (cursor_drawn) invert_cursor();
        for (size_t i = 0; i < len; ++i) this->feed(str[i]);
        cursor_drawn = this->cursor_visible;
        if (cursor_drawn) invert_cursor();
    }

private:
    bool cursor_drawn = false;
    static constexpr uint32_t kCapacity = (4096 / kCellWidth) * (2160 / kCellHeight);
    static inline uint16_t cells[kCapacity]{}; // zero-initialized in .bss (avoids .data bloat / .init_array)
    bool cached() const { return columns() && rows() <= kCapacity / columns(); }
};

struct FbText : FramebufferText<16> {};

} // namespace hal
