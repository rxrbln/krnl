// Register model of the JZ4780 display path: CGU (VPLL, pixel clock), LCD controller 0, DesignWare HDMI with its 3D TX PHY
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// It reports as violations what the manual forbids and what was seen to fail on the board.

#pragma once

#include <cstdint>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

namespace model {

constexpr uintptr_t kLcdc = 0x13050000, kHdmi = 0x10180000;
constexpr uint32_t kLp0 = 0x10000054, kVpll = 0x1000001c;
constexpr uint32_t kDmaBus = 0x30001000, kFrames = 0x0c000000; // descriptors above 512 MiB as the kernel may give them

struct Shown { // foregrounds of the frame being read
    uint32_t addr = 0, gap = 0;
    bool cursor = false;
    uint32_t cx = 0, cy = 0;
};

struct Model {
    uint64_t us = 0;
    std::vector<std::string> violations;
    std::vector<uint32_t> dma = std::vector<uint32_t>(5 * 1024, 0);

    // CGU: the state U-Boot leaves (888 MHz, pixel clock on VPLL)
    uint32_t vpll = 36u << 19 | 1u << 9 | 0x10 | 1, lp0 = 2u << 30;
    uint64_t vpll_lock_at = 0;
    uint32_t vpll_fail = 0; // so many changes do not lock

    // LCDC
    std::map<uint32_t, uint32_t> lcdc;
    bool scanning = false, stalled = false, stopping = false;
    uint64_t frame_end = 0, quick_done = 0;
    bool must_wait_quick = false;
    Shown shown;
    uint32_t frames = 0;

    // HDMI
    std::map<uint32_t, uint8_t> hdmi = {{0, 0x13}, {1, 0x1a}, {2, 0xa0}, {3, 0xc1}, {4, 0x10}, {6, 0xf2}, {0x3000, 0x10}, {0x4001, 0x7f}};
    std::map<uint8_t, uint16_t> phy;
    uint32_t phy_resets = 0, phy_starts = 0;
    bool plugged = true, phy_dead = false;
    uint64_t lock_at = 0;
    std::vector<uint8_t> edid;
    bool eeprom = true;
    uint64_t ddc_done = 0;
    uint8_t ddc_result = 0;
    uint32_t ddc_reads = 0, ddc_ext_reads = 0;

    void violation(const std::string& what) { violations.push_back(what); }

    // Hz of the pixel clock, 0 while it stands still
    uint64_t pixel_hz() const {
        if ((lp0 & 1u << 26) || (lp0 >> 30) != 2 || !(vpll & 1) || us < vpll_lock_at) return 0;
        const uint64_t m = (vpll >> 19) + 1, n = (vpll >> 13 & 0x3f) + 1, od = (vpll >> 9 & 0xf) + 1;
        return 48000000ull * m / n / od / ((lp0 & 0xff) + 1);
    }
    uint32_t reg(uint32_t r) { return lcdc[r]; }
    bool enabled() { return lcdc[0x30] & 8; }

    uint32_t desc(uint32_t bus, uint32_t word) {
        const uint64_t i = (uint64_t{bus} - kDmaBus) / 4 + word;
        if (bus < kDmaBus || i >= dma.size()) return violation("descriptor outside of the DMA memory"), 0;
        return dma[i];
    }

    uint64_t frame_us() {
        const uint64_t hz = pixel_hz(), ht = reg(0x0c) >> 16, vt = reg(0x0c) & 0xfff;
        return hz ? ht * vt * 1000000 / hz : 0;
    }

    // The descriptors are read at the start of every frame
    void frame_begin() {
        const uint32_t d0 = reg(0x40), d1 = reg(0x50), osdc = reg(0x100);
        const uint32_t w = (reg(0x10) & 0xfff) - (reg(0x10) >> 16 & 0xfff), h = (reg(0x14) & 0xfff) - (reg(0x14) >> 16 & 0xfff);
        frame_end = us + frame_us();
        if (desc(d0, 0) != d0 || desc(d1, 0) != d1) violation("a descriptor does not point to itself");
        const uint32_t size = desc(d0, 7), dw = (size & 0xfff) + 1, dh = (size >> 12 & 0xfff) + 1, cmd = desc(d0, 3);
        shown = {};
        shown.addr = desc(d0, 1), shown.gap = desc(d0, 4);
        if (dw != w || dh != h || desc(d0, 6) & 0xffffff) {
            violation("foreground 0 does not cover the screen");
            stalled = true;
        }
        if ((cmd & 0xffffff) != dw * dh || !(cmd & 1u << 26) || !(cmd & 1u << 30)) violation("command of foreground 0");
        if ((desc(d0, 5) != 0) != (shown.gap != 0) || (shown.gap && desc(d0, 5) != dw)) violation("page width of foreground 0");
        if (shown.addr % 256) violation("frame not aligned to a burst");
        if (!(osdc & 8)) violation("foreground 0 is off");
        const uint32_t weight = desc(d0, 6) >> 24 & 7;
        if (osdc & 0x10 && desc(d1, 3) & 1u << 26) {
            const uint32_t pos = desc(d1, 6), x = pos & 0xfff, y = pos >> 12 & 0xfff;
            if (desc(d1, 7) != (63u << 12 | 63)) violation("cursor size or plane alpha");
            if ((desc(d1, 3) & 0xffffff) != 4096 || desc(d1, 4) || desc(d1, 5)) violation("cursor length");
            if (x + 64 > w || y + 64 > h) violation("cursor outside of the screen");
            if (!(pos & 1u << 31) || (pos >> 24 & 7) != 1) violation("cursor blending");
            if (weight != 3) violation("foreground 0 is not weighted for the cursor");
            if ((reg(0x104) & 7) != 5) violation("format of foreground 1");
            shown.cursor = true, shown.cx = x, shown.cy = y;
        } else if (weight != 1) {
            violation("foreground 0 is dimmed without a cursor");
        }
    }

    void advance(uint32_t n) {
        const uint64_t to = us + n;
        while (scanning && !stalled && frame_end <= to) {
            us = frame_end;
            lcdc[0x34] |= 1u << 5;
            ++frames;
            if (stopping) {
                scanning = stopping = false;
                lcdc[0x34] |= 1;
                lcdc[0x30] &= ~8u;
            } else {
                frame_begin();
            }
        }
        us = to;
        if (quick_done && us >= quick_done) lcdc[0x34] |= 0x80, quick_done = 0, must_wait_quick = false;
    }

    void lcdc_write(uint32_t r, uint32_t v) {
        const uint32_t old = lcdc[r];
        if (enabled() && r != 0x30 && r != 0x34 && r != 0x100) violation("register written while the controller runs: " + std::to_string(r));
        if (r == 0x104 && !pixel_hz()) return; // seen on the board
        lcdc[r] = v;
        if (r != 0x30) return;
        if (!(old & 8) && (v & 8)) {
            if (!pixel_hz()) violation("enabled without a pixel clock");
            if (lcdc[0x34]) violation("enabled with old status");
            if (must_wait_quick) violation("enabled before the quick stop ended");
            if (v & 0x10) violation("enabled and disabled at once");
            scanning = true, stalled = stopping = false;
            frame_begin();
        } else if ((old & 8) && !(v & 8)) {
            if (v & 0x10) violation("quick stop with the disable bit");
            scanning = false;
            quick_done = us + 30, must_wait_quick = true;
        } else if ((v & 0x10) && !(old & 0x10)) {
            stopping = true;
        }
    }

    bool phy_ready() { return phy_starts && !phy_dead && (hdmi[0x3000] & 0x18) == 0x08 && pixel_hz() && scanning && us >= lock_at; }

    uint8_t hdmi_read(uint32_t r) {
        if (r == 0x3004) return static_cast<uint8_t>((plugged ? 0xf2 : 0) | (phy_ready() ? 1 : 0));
        if (r == 0x0105 && ddc_done && us >= ddc_done) hdmi[r] |= ddc_result, ddc_done = 0;
        return hdmi[r];
    }

    void ddc_start(uint8_t op) {
        const uint32_t at = hdmi[0x7e01] + (op == 2 ? 256u * hdmi[0x7e0a] : 0u);
        ddc_done = us + 400;
        const bool ok = plugged && eeprom && hdmi[0x7e00] == 0x50 && at < edid.size() && (op == 1 || (op == 2 && hdmi[0x7e08] == 0x30));
        ddc_result = ok ? 2 : 1;
        if (hdmi[0x0105] & 3) violation("DDC started with old status");
        ++(op == 2 ? ddc_ext_reads : ddc_reads);
        if (ok) hdmi[0x7e03] = edid[at];
    }

    uint32_t audio_reset = 0; // 1: the FIFO, 2: and the I2S clock domain
    uint32_t audio_starts = 0;
    uint32_t audio_n() { return hdmi[0x3202] << 16 | hdmi[0x3201] << 8 | hdmi[0x3200]; }
    void audio_start() {
        ++audio_starts;
        if (audio_reset != 2) violation("sound started without a reset of its input");
        if (hdmi[0x3100] != 0x21 || hdmi[0x3101] != 0x10 || hdmi[0x3206] != 4) violation("sound input: not I2S with 16 of 32 bits on line 0");
        if (!audio_n() || hdmi[0x3205] || hdmi[0x3204] || hdmi[0x3203]) violation("clock regeneration");
        if (!(hdmi[0x1000] & 8)) violation("sound without HDMI framing");
        if (hdmi[0x4001] & 3) violation("sound without the pixel or TMDS clock");
        audio_reset = 0;
    }

    void hdmi_write(uint32_t r, uint8_t v) {
        if (r == 0x0105 || r == 0x0108) { // write one to clear
            hdmi[r] = static_cast<uint8_t>(hdmi[r] & ~v);
            return;
        }
        const uint8_t old = hdmi[r];
        hdmi[r] = v;
        if (r == 0x7e04) ddc_start(v);
        if (r == 0x3100 && v == 0x80) audio_reset = 1;
        if (r == 0x4002 && !(v & 8) && audio_reset == 1) audio_reset = 2;
        if (r == 0x4001 && (old & 8) && !(v & 8)) audio_start();
        if (r == 0x4005 && v && !(hdmi[0x3000] & 0x10)) violation("PHY reset while it is powered");
        if (r == 0x4005 && !v && old) ++phy_resets, phy.clear();
        if (r == 0x3026) {
            if (hdmi[0x3020] != 0x69) violation("PHY I2C address");
            phy[hdmi[0x3021]] = static_cast<uint16_t>(hdmi[0x3022] << 8 | hdmi[0x3023]);
            hdmi[0x0108] |= 2;
        }
        if (r == 0x3000 && (v & 0x18) == 0x08 && (old & 0x18) != 0x08) {
            ++phy_starts, lock_at = us + 1500;
            if (phy.size() != 9) violation("PHY started without its values");
            if (!scanning) violation("PHY started without the LCD controller");
        }
    }

    uint32_t read(uint32_t a) {
        if (a == kVpll) return (vpll & ~0x10u) | (vpll & 1 && us >= vpll_lock_at ? 0x10u : 0);
        if (a == kLp0) return lp0 & ~(1u << 27);
        if (a >= kLcdc && a < kLcdc + 0x1800) return lcdc[a - kLcdc];
        if (a >= kHdmi && a < kHdmi + 0x20000 && a % 4 == 0) return hdmi_read((a - kHdmi) / 4);
        return violation("read outside of the registers"), 0;
    }

    void write(uint32_t a, uint32_t v) {
        if (a == kVpll) {
            if (enabled()) violation("PLL written under a running controller");
            if (!(lp0 & 1u << 26)) violation("PLL written with the pixel clock on");
            if ((v ^ vpll) & 0xfffffe00 && (v & 1)) violation("PLL dividers changed while it is on");
            if ((v ^ vpll) & 0x2c) violation("reserved PLL bits changed");
            const uint64_t vco = 48000000ull * ((v >> 19) + 1) / ((v >> 13 & 0x3f) + 1);
            if (v & 1 && (vco < 300000000 || vco > 1500000000)) violation("PLL oscillator out of range");
            if (v & 1 && !(vpll & 1)) {
                vpll_lock_at = vpll_fail ? ~uint64_t{0} : us + 700;
                if (vpll_fail) --vpll_fail;
            }
            vpll = v;
        } else if (a == kLp0) {
            if (enabled()) violation("pixel clock written under a running controller");
            if (!(v & 1u << 28)) violation("pixel clock divider written without change enable");
            if ((v ^ lp0) >> 30 && !(lp0 & 1u << 26)) violation("pixel clock source changed while it runs");
            lp0 = v;
        } else if (a >= kLcdc && a < kLcdc + 0x1800) {
            lcdc_write(a - kLcdc, v);
        } else if (a >= kHdmi && a < kHdmi + 0x20000 && a % 4 == 0) {
            hdmi_write((a - kHdmi) / 4, static_cast<uint8_t>(v));
        } else {
            violation("write outside of the registers");
        }
    }
};

} // namespace model
