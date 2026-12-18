// Firmware HDMI framebuffer console for the PINE A64+
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hal/fdt.h"
#include "../../common/boot_mods.h"

namespace pine {

struct BootScreen {
    uint64_t phys = 0;
    uint64_t size = 0;
    bool hdmi = false;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t stride = 0;
    volatile uint32_t* pixels = nullptr;
    uint32_t x = 0;
    uint32_t y = 0;
    enum class Escape { Text, Esc, Csi, Unsupported } escape = Escape::Text;
    uint32_t parameter = 0;
    bool has_parameter = false;

    void discover(const hal::fdt::FdtView& fdt) {
        fdt.walk([&](const hal::fdt::Node& node) {
            if (phys || !node.is_okay() || !node.has_compatible("simple-framebuffer")) return;
            uint32_t len = 0;
            const auto* format = node.prop("format", &len);
            if (len != sizeof("x8r8g8b8") || format[len - 1] ||
                !hal::fdt::detail::str_eq(reinterpret_cast<const char*>(format), "x8r8g8b8")) return;

            const uint32_t w = node.prop_u32("width"), h = node.prop_u32("height");
            const uint32_t pitch = node.prop_u32("stride");
            const uint64_t bytes = static_cast<uint64_t>(pitch) * h;
            uint64_t addr = 0, capacity = 0;
            if (w < 8 || h < 16 || w > 4096 || h > 2160 || pitch % 4 ||
                pitch < w * 4 || bytes > 32 * 1024 * 1024 ||
                !node.get_reg(0, addr, capacity) || capacity < bytes || addr % 4 ||
                addr < 0x48000000 || addr >= 0xc0000000 || bytes > 0xc0000000 - addr) return;

            const auto* pipeline = node.prop("allwinner,pipeline", &len);
            hdmi = pipeline && len == sizeof("mixer1-lcd1-hdmi") && !pipeline[len - 1] &&
                   hal::fdt::detail::str_eq(reinterpret_cast<const char*>(pipeline), "mixer1-lcd1-hdmi");
            phys = addr;
            size = bytes;
            width = w;
            height = h;
            stride = pitch / 4;
        });
    }

    void attach(uintptr_t address) {
        pixels = reinterpret_cast<volatile uint32_t*>(address);
        clear(0, height, 0, width);
    }

    void clear(uint32_t top, uint32_t bottom, uint32_t left, uint32_t right) {
        for (uint32_t row = top; row < bottom; ++row)
            for (uint32_t col = left; col < right; ++col)
                pixels[row * stride + col] = 0;
    }

    void next_line() {
        x = 0;
        y += 16;
        // Keep the first line visible so a KVM user can distinguish krnl from U-Boot.
        if (y + 16 > height) y = height >= 32 ? 16 : 0;
        clear(y, y + 16, 0, width);
    }

    void csi(char command) {
        const uint32_t distance = (parameter ? parameter : 1u) * 8u;
        const uint32_t right_edge = width & ~7u;
        switch (command) {
        case 'C': x += distance < right_edge - x ? distance : right_edge - x; break;
        case 'D': x -= distance < x ? distance : x; break;
        case 'H': if (!has_parameter) x = y = 0; break;
        case 'J': if (parameter == 2) clear(0, height, 0, width); break;
        case 'K':
            if (parameter == 0) clear(y, y + 16, x, width);
            else if (parameter == 1) clear(y, y + 16, 0, x < right_edge ? x + 8u : width);
            else if (parameter == 2) clear(y, y + 16, 0, width);
            break;
        }
    }

    // Shell redraws use CSI. Keep the parser state across writes to /dev/kcons.
    bool consume_escape(char c) {
        if (c == '\x1b') {
            escape = Escape::Esc;
            return true;
        }
        if (escape == Escape::Text) return false;
        if (escape == Escape::Esc) {
            escape = c == '[' ? Escape::Csi : Escape::Text;
            parameter = 0;
            has_parameter = false;
            return true;
        }
        if (c >= '@' && c <= '~') {
            if (escape == Escape::Csi) csi(c);
            escape = Escape::Text;
        } else if (c >= '0' && c <= '9' && escape == Escape::Csi) {
            if (parameter < 4096) parameter = parameter * 10u + static_cast<uint32_t>(c - '0');
            has_parameter = true;
        } else if (c >= ' ' && c <= '?') {
            escape = Escape::Unsupported;
        } else {
            escape = Escape::Text;
            return false;
        }
        return true;
    }

    void put(char c) {
        if (!pixels || consume_escape(c)) return;
        if (c == '\r') { x = 0; return; }
        if (c == '\n') { next_line(); return; }
        if (c == '\b') { if (x >= 8) x -= 8; return; }
        if (c < ' ' || c > '~') return;
        if (x + 8 > width) next_line();

        // The embedded 8x8 font is PSF1. Double its height for HDMI text.
        const uint8_t* glyph = g_mod_font8x8_start + 4 + c * 8;
        for (uint32_t row = 0; row < 16; ++row)
            for (uint32_t col = 0; col < 8; ++col)
                pixels[(y + row) * stride + x + col] = glyph[row / 2] & (0x80u >> col) ? 0x00f0f4ff : 0;
        x += 8;
    }

    void write(const char* str, size_t len) {
        for (size_t i = 0; i < len; ++i) put(str[i]);
        if (pixels) asm volatile("dsb st" ::: "memory");
    }
};

} // namespace pine
