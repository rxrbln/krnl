// GMA 500 LVDS panel: fixed timing from the EDID or the video BIOS table, its PLL and the panel fitter
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Documentation: Linux 7.1 drivers/gpu/drm/gma500 psb_intel_display.c, psb_intel_lvds.c, intel_bios.{h,c}

#pragma once

#include "drivers/common/mode.h"
#include "drivers/intel-common/display_i915.h"

namespace fb::poulsbo {

using modes::ModeTiming;
using intel_disp::Pipe;

constexpr uint32_t kVideoBios = 0xC0000u, kVideoBiosBytes = 0x20000u;

constexpr uint32_t kDpllLvdsP2By7   = 1u << 24; // else by 14
constexpr uint32_t kLvdsA0A2Up      = 3u << 8;
constexpr uint32_t kLvdsClkBMask    = 3u << 4;  // both bits: the panel takes two channels
constexpr uint32_t kPfitAutoScale   = (1u << 10) | (1u << 9) | (1u << 6) | (1u << 5); // both directions, bilinear
constexpr uint32_t kPfitDither      = 1u << 3;  // 8 to 6 bits
constexpr uint32_t kPanelRefKhz     = 96000;

constexpr uintptr_t kRegFwBlc1 = 0x20D8, kRegFwBlcSelf = 0x20E0, kRegFwBlc3 = 0x20EC, kRegBlcPwm = 0x61254;
constexpr uint32_t kPipeUnderrun = 1u << 31;
constexpr uint32_t kFifoEntries = 128, kMemMhz = 100; // the slower memory clock of the chip: the safe side

struct PanelPll {
    uint32_t n = 0, m1 = 0, m2 = 0, p1 = 0, p2 = 0, dot = 0;
};

struct VbtPanel {
    ModeTiming mode;
    bool dither = false;
};

// Closest dividers within the limits of the LVDS output (psb_intel_limits)
inline bool panel_pll(uint32_t khz, bool dual, PanelPll& out) {
    const uint32_t p2 = dual ? 7u : 14u;
    uint32_t best = khz / 50u + 1u; // more than 2% off is no match
    for (uint32_t m1 = 8; m1 <= 18; ++m1)
        for (uint32_t m2 = 3; m2 <= 7 && m2 < m1; ++m2)
            for (uint32_t n = 1; n <= 6; ++n) {
                const uint32_t m = 5u * (m1 + 2u) + m2 + 2u, vco = kPanelRefKhz * m / (n + 2u);
                if (m < 70 || m > 120 || vco < 1400000u || vco > 2800000u) continue;
                for (uint32_t p1 = 1; p1 <= 8; ++p1) {
                    const uint32_t dot = vco / (p1 * p2), err = dot > khz ? dot - khz : khz - dot;
                    if (p1 * p2 > 98 || err >= best) continue;
                    best = err;
                    out = {n, m1, m2, p1, p2, dot};
                }
            }
    return best <= khz / 50u;
}

inline bool panel_mode_ok(const ModeTiming& m) {
    return m.hdisplay >= 320 && m.vdisplay >= 200 && m.hdisplay <= 2048 && m.vdisplay <= 2048 && m.hsync_start >= m.hdisplay &&
           m.hsync_end > m.hsync_start && m.htotal >= m.hsync_end && m.vsync_start >= m.vdisplay && m.vsync_end > m.vsync_start &&
           m.vtotal >= m.vsync_end;
}

// Block of the BIOS data, its payload without the id and size bytes
inline const uint8_t* vbt_block(const uint8_t* bdb, size_t len, uint8_t id, size_t& size) {
    auto rd16 = [&](size_t at) { return static_cast<uint32_t>(bdb[at] | bdb[at + 1] << 8); };
    if (len < 22) return nullptr;
    const size_t end = rd16(20) < len ? rd16(20) : len;
    for (size_t at = rd16(18); at + 3 <= end;) {
        size = rd16(at + 1);
        if (at + 3 + size > end) return nullptr;
        if (bdb[at] == id) return bdb + at + 3;
        at += 3 + size;
    }
    return nullptr;
}

// Panel of the video BIOS table in a copy of the BIOS
inline bool vbt_panel(const uint8_t* rom, size_t len, VbtPanel& out) {
    constexpr size_t kFpTiming = 46, kDvoTiming = 18, kEntry = kFpTiming + kDvoTiming + 10; // lvds_fp_timing, _dvo_timing, _pnp_id
    size_t at = 0;
    while (at + 32 <= len && __builtin_memcmp(rom + at, "$VBT", 4) != 0) ++at;
    if (at + 32 > len) return false;
    const uint8_t* v = rom + at;
    const size_t off = static_cast<size_t>(v[28]) | size_t{v[29]} << 8 | size_t{v[30]} << 16 | size_t{v[31]} << 24;
    if (off >= len - at || len - at - off < 22 || __builtin_memcmp(v + off, "BIOS_DATA_BLOCK", 15) != 0) return false;
    const uint8_t* bdb = v + off;
    const size_t left = len - at - off;
    size_t options_len = 0, data_len = 0;
    const uint8_t* options = vbt_block(bdb, left, 40, options_len);
    const uint8_t* data = vbt_block(bdb, left, 42, data_len);
    if (!options || options_len < 3 || !data || options[0] >= 16) return false;
    const size_t entry = options[0] * kEntry;
    if (entry + kFpTiming + kDvoTiming > data_len) return false;
    const uint8_t* t = data + entry + kFpTiming;
    auto u16 = [](uint32_t x) { return static_cast<uint16_t>(x); };
    ModeTiming m;
    m.clock = static_cast<uint32_t>(t[0] | t[1] << 8) * 10u;
    m.hdisplay = u16(t[2] | (t[4] & 0xF0u) << 4);
    m.htotal = u16(m.hdisplay + (t[3] | (t[4] & 0x0Fu) << 8));
    m.vdisplay = u16(t[5] | (t[7] & 0xF0u) << 4);
    m.vtotal = u16(m.vdisplay + (t[6] | (t[7] & 0x0Fu) << 8));
    m.hsync_start = u16(m.hdisplay + (t[8] | (t[11] & 0xC0u) << 2));
    m.hsync_end = u16(m.hsync_start + (t[9] | (t[11] & 0x30u) << 4));
    m.vsync_start = u16(m.vdisplay + (t[10] >> 4 | (t[11] & 0x0Cu) << 2));
    m.vsync_end = u16(m.vsync_start + ((t[10] & 0x0Fu) | (t[11] & 0x03u) << 4));
    m.preferred = true;
    if (m.hsync_end > m.htotal) m.htotal = u16(m.hsync_end + 1);
    if (m.vsync_end > m.vtotal) m.vtotal = u16(m.vsync_end + 1);
    if (!m.clock || !panel_mode_ok(m)) return false;
    out = {m, (options[2] & 0x20u) != 0};
    return true;
}

// Timing that the pipe runs at; the clock stays 0
template <class Io>
ModeTiming live_timing(Io& io, Pipe pipe) {
    using namespace intel_disp;
    auto lo = [](uint32_t v) { return static_cast<uint16_t>((v & 0xFFFu) + 1u); };
    auto hi = [](uint32_t v) { return static_cast<uint16_t>((v >> 16 & 0xFFFu) + 1u); };
    const uint32_t ht = io.rd(htotal_reg(pipe)), hs = io.rd(hsync_reg(pipe)), vt = io.rd(vtotal_reg(pipe)), vs = io.rd(vsync_reg(pipe));
    ModeTiming m;
    m.hdisplay = lo(ht), m.htotal = hi(ht), m.hsync_start = lo(hs), m.hsync_end = hi(hs);
    m.vdisplay = lo(vt), m.vtotal = hi(vt), m.vsync_start = lo(vs), m.vsync_end = hi(vs);
    return m;
}

// The firmware lit the panel at its own size and not through the VGA timing: PLL and timing can stay
template <class Io>
bool panel_running(Io& io, const ModeTiming& panel) {
    using namespace intel_disp;
    const uint32_t dpll = io.rd(kRegDpllB), want = kDpllVcoEnable | kDpllVgaModeDis | kDpllModeLvds;
    const ModeTiming live = live_timing(io, Pipe::kB);
    return (io.rd(kRegPipeBConf) & kPipeConfEnable) && (dpll & (want | kDpllModeDacSerial)) == want &&
           (io.rd(kRegPpStatus) & kPpStatusOn) && live.hdisplay == panel.hdisplay && live.vdisplay == panel.vdisplay;
}

template <class Io>
bool wait_bit(Io& io, uintptr_t reg, uint32_t bit, bool set, uint32_t ms) {
    for (uint32_t t = 0;; ++t) {
        if (((io.rd(reg) & bit) != 0) == set) return true;
        if (t == ms) return false;
        io.delay_us(1000);
    }
}

// Level at which the only plane refills its FIFO (psbCalculateWaterMark of xf86-video-psb 0.32.1, psb_crtc.c:342)
inline uint32_t fifo_level(uint32_t khz, uint32_t bpp, bool wake) {
    auto drain = [&](uint32_t clocks) { return (clocks * (khz / 1000u * 10000u / kMemMhz / (512u / bpp)) + 5000u) / 10000u; };
    const uint32_t used = drain(16u * 10u) + (wake ? drain(100u) : 0u);
    return used < kFifoEntries ? kFifoEntries - used : 0u;
}

// The BIOS leaves the levels of its own mode; with both planes on they stay
template <class Io>
void set_watermarks(Io& io, uint32_t khz) {
    using namespace intel_disp;
    io.wr(kRegDspArb, 0x3F3Eu);
    if (khz && !(io.rd(dsp_cntr_reg(Pipe::kA)) & kDspPlaneEnable))
        io.wr(kRegFwBlc3, (io.rd(kRegFwBlc3) & ~0xFFFFu) | fifo_level(khz, 32, false) << 8 | fifo_level(khz, 32, true));
    (void)io.rd(kRegFwBlc1);
    io.wr(pipe_stat_reg(Pipe::kB), (io.rd(pipe_stat_reg(Pipe::kB)) & 0x7FFF0000u) | kPipeUnderrun); // from now on it tells of this mode
}

// Full brightness if the BIOS left none (psb_intel_lvds_init)
template <class Io>
void light_panel(Io& io) {
    const uint32_t pwm = io.rd(kRegBlcPwm), top = pwm >> 17 << 1;
    if (top && !(pwm & 0xFFFFu)) io.wr(kRegBlcPwm, pwm | top);
}

// Shows width x height at offset 0; a smaller picture than the panel is scaled. The LVDS port is on pipe B only.
template <class Io>
bool panel_set(Io& io, const ModeTiming& panel, bool dither, uint32_t width, uint32_t height, uint32_t pitch) {
    using namespace intel_disp;
    if (!width || !height || width > panel.hdisplay || height > panel.vdisplay) return false;
    const bool running = panel_running(io, panel);
    const uint32_t lvds = io.rd(kRegLvds);
    PanelPll pll;
    if (!running && !panel_pll(panel.clock, (lvds & kLvdsClkBMask) == kLvdsClkBMask, pll)) return false;
    dither = dither || (io.rd(kRegPfitCtrl) & kPfitDither);

    if (!running) {
        io.wr(kRegPpControl, (io.rd(kRegPpControl) & 0xFFFFu & ~kPpControlPowerOn) | kPpControlUnlock);
        (void)wait_bit(io, kRegPpStatus, kPpStatusOn, false, 1000);
    }
    io.wr(kRegVgaCntrl, kVgaDispDisable);
    io.wr(kRegDspBCntr, 0);
    io.wr(kRegDspBAddr, 0);
    io.delay_us(20000); // the plane goes off at the next frame
    io.wr(kRegPipeBConf, 0);
    (void)wait_bit(io, kRegPipeBConf, kPipeConfState, false, 100);
    io.delay_us(20000);
    io.wr(kRegPfitCtrl, 0);

    if (!running) {
        const uint32_t fp = pll.n << 16 | pll.m1 << 8 | pll.m2;
        const uint32_t dpll = kDpllVgaModeDis | kDpllModeLvds | kDpllDvoHighSpeed | (1u << (pll.p1 - 1u)) << 16 |
                              (pll.p2 == 7 ? kDpllLvdsP2By7 : 0u);
        io.wr(kRegFpb0, fp);
        io.wr(kRegFpb1, fp);
        io.wr(kRegDpllB, dpll);
        (void)io.rd(kRegDpllB);
        io.delay_us(150);
        io.wr(kRegLvds, lvds | kLvdsPortEn | kLvdsPipeBSel | kLvdsA0A2Up); // before the PLL starts
        (void)io.rd(kRegLvds);
        for (int i = 0; i < 2; ++i) {
            io.wr(kRegDpllB, dpll | kDpllVcoEnable);
            (void)io.rd(kRegDpllB);
            io.delay_us(150);
        }
        io.wr(kRegHTotalB, (panel.htotal - 1u) << 16 | (panel.hdisplay - 1u));
        io.wr(kRegHBlankB, (panel.htotal - 1u) << 16 | (panel.hdisplay - 1u));
        io.wr(kRegHSyncB, (panel.hsync_end - 1u) << 16 | (panel.hsync_start - 1u));
        io.wr(kRegVTotalB, (panel.vtotal - 1u) << 16 | (panel.vdisplay - 1u));
        io.wr(kRegVBlankB, (panel.vtotal - 1u) << 16 | (panel.vdisplay - 1u));
        io.wr(kRegVSyncB, (panel.vsync_end - 1u) << 16 | (panel.vsync_start - 1u));
    }
    const bool scale = width != panel.hdisplay || height != panel.vdisplay;
    io.wr(kRegPfitCtrl, (scale ? kPfitEnable | kPfitAutoScale : 0u) | (dither ? kPfitDither : 0u));
    io.wr(kRegDspBSize, (height - 1u) << 16 | (width - 1u));
    io.wr(kRegDspBPos, 0);
    io.wr(kRegPipeBSrc, (width - 1u) << 16 | (height - 1u));
    io.wr(kRegPipeBConf, kPipeConfEnable);
    (void)io.rd(kRegPipeBConf);
    for (uint32_t i = 0; i < 256; ++i) io.wr(kRegPaletteB + i * 4u, i << 16 | i << 8 | i);
    io.delay_us(20000);
    io.wr(kRegDspBStride, pitch);
    io.wr(kRegDspBCntr, kDspPlaneEnable | kDspPlaneGammaEn | kDspPlaneBgrx888 | kDspPlanePipeBSel);
    io.wr(kRegDspBAddr, 0);
    (void)io.rd(kRegDspBAddr);
    set_watermarks(io, panel.clock);
    io.wr(kRegPpControl, (io.rd(kRegPpControl) & 0xFFFFu) | kPpControlUnlock | kPpControlPowerOn);
    light_panel(io);
    return wait_bit(io, kRegPpStatus, kPpStatusOn, true, 1000);
}

} // namespace fb::poulsbo
