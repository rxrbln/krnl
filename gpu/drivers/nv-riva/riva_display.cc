// NVIDIA RIVA TNT to GeForce4 (NV04-NV2x): VGA CRTC with the extended registers, VPLL, display FIFO arbitration, DDC, flips
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-riva/riva_internal.h"

#include "common/klog.h"
#include "drivers/common/edid.h"
#include "drivers/common/vga_crtc.h"
#include "drivers/common/vga_io.h"
#include "drivers/nv-common/nv04_vga.h"

namespace fb::riva {

namespace {

modes::EdidInfo g_edid;

uint8_t vga_in(void* ctx, uintptr_t off) { return r8(static_cast<RivaDev*>(ctx)->regs, nv04::vga_window(off)); }
void vga_out(void* ctx, uintptr_t off, uint8_t v) { w8(static_cast<RivaDev*>(ctx)->regs, nv04::vga_window(off), v); }

} // namespace

vga::Io vga_of(RivaDev* d) {
    vga::Io io;
    io.ctx = d, io.in = vga_in, io.out = vga_out;
    return io;
}

const modes::EdidInfo& riva_edid() { return g_edid; }

void unlock(const RivaDev* d, const vga::Io& io, bool on) { nv04::unlock(io, d->chipset == 0x03, on); }

void read_edid(RivaDev* d) {
    const vga::Io io = vga_of(d);
    unlock(d, io, true);
    nv04::DdcPort port{io};
    i2c::BitBang ddc;
    edid_ddc_init(ddc, &nv04::kDdcOps, &port, "riva DDC");
    if (!edid_read_all(ddc.ad, d->edid) || !modes::edid_parse(d->edid.data(), d->edid.size(), g_edid) || !g_edid.valid) return;
    d->base.edid_data = d->edid.data(), d->base.edid_len = d->edid.size();
}

namespace {

uint32_t max_clock(const RivaDev* d) { return d->chipset == 0x04 ? 250000 : d->chipset == 0x05 ? 300000 : 350000; }

// Low water mark and burst of the CRTC FIFO: the simulations of the X driver (xf86-video-nv nv_hw.c), without video
// overlay on NV4 and with it on NV10; valid false keeps the registers as they are
struct Arb {
    uint32_t burst = 0, lwm = 0;
    bool valid = false;
};

Arb arb_nv4(int64_t pclk, int64_t mclk, int64_t nvclk, int64_t bpp, uint32_t cfg1) {
    const int64_t cas = cfg1 & 15u, pagemiss = (cfg1 >> 4 & 15u) + (cfg1 >> 31), cbs = 128, nvclks = 10, mclks = 13 + cas;
    int64_t mclk_extra = 3, clwm = 0;
    bool found = false, valid = true;
    while (!found) {
        found = valid = true;
        const int64_t us_m = (mclks + mclk_extra) * 1000000 / mclk, us_n = nvclks * 1000000 / nvclk, us_p = nvclks * 1000000 / pclk;
        const int64_t cpm_us = 3 * pagemiss * 1000000 / mclk;
        clwm = (cpm_us + us_m + us_n + us_p) * (pclk * bpp / 8) / 1000000 + 1;
        const int64_t m1 = clwm + cbs - 512, p1 = m1 * pclk / mclk * bpp / 8;
        if ((p1 < m1 && m1 > 0) || clwm > 519) {
            valid = false, found = mclk_extra == 0;
            --mclk_extra;
        }
        if (clwm < 384) clwm = 384;
    }
    return {3, static_cast<uint32_t>(clwm) >> 3, valid}; // bursts of 128 bytes
}

Arb arb_nv10(int64_t pclk, int64_t mclk, int64_t nvclk, int64_t bpp, uint32_t cfg1, bool wide, bool ddr) {
    const int64_t pagemiss = (cfg1 >> 4 & 15u) + (cfg1 >> 31), pclks = 4, nvclks = 9;
    const int64_t mclks = 18 + (!ddr ? (wide ? 2 : 4) : (wide ? 1 : 2)), mclk_extra = bpp == 32 ? 8 : 4;
    int64_t cbs = 512, min_mclk_extra = 18, clwm = 0;
    bool found = false, valid = true;
    while (!found) {
        found = valid = true;
        const int64_t us_m = (mclks + mclk_extra) * 1000000 / mclk, us_m_min = mclks * 1000000 / mclk;
        const int64_t us_min_extra = min_mclk_extra * 1000000 / mclk, us_n = nvclks * 1000000 / nvclk, us_p = pclks * 1000000 / pclk;
        const int64_t us_video = 2 * pagemiss * 1000000 / mclk + us_m, cpm_us = 2 * pagemiss * 1000000 / mclk;
        clwm = (us_video + cpm_us + us_m + us_n + us_p) * (pclk * bpp / 8) / 1000000 + 1;
        if (clwm / 8 * 8 < clwm) clwm += 8;
        const int64_t m1 = clwm + cbs - 1024, p2 = (us_m_min + us_n + us_p + us_min_extra) * pclk / 1000000 * bpp / 8;
        if (p2 < m1 && m1 > 0) {
            valid = found = false;
            if (min_mclk_extra) --min_mclk_extra;
            else if (cbs <= 32) found = true;
            else cbs /= 2;
        } else if (clwm > 1023) {
            valid = found = false;
            if (min_mclk_extra) --min_mclk_extra;
            else found = true;
        }
        if (clwm < 1024 - cbs + 8) clwm = 1024 - cbs + 8;
    }
    uint32_t burst = 0;
    for (int64_t b = cbs >> 4; b >>= 1;) ++burst;
    return {burst, static_cast<uint32_t>(clwm) >> 3, valid};
}

} // namespace

// Closest VPLL as CalcVClock searches it, with N rounded both ways: VCO 128 to 350 MHz, M by crystal, P 0 to 4; returns
// the clock it gives
uint32_t vpll_calc(uint32_t khz, uint32_t crystal, uint32_t& pll) {
    const uint32_t low_m = crystal == 13500 ? 7 : 8, high_m = crystal == 13500 ? 13 : 14;
    uint32_t best = ~0u, out = 0;
    for (uint32_t p = 0; p <= 4; ++p) {
        const uint32_t vco = khz << p;
        if (vco < 128000 || vco > 350000) continue;
        for (uint32_t m = low_m; m <= high_m; ++m) {
            for (uint32_t n = vco * m / crystal; n <= vco * m / crystal + 1; ++n) { // below and above the clock
                const uint32_t fvco = crystal * n / m, f = fvco >> p, delta = f > khz ? f - khz : khz - f;
                if (n > 255 || !n || fvco < 128000 || fvco > 350000) continue;
                if (delta < best) best = delta, out = f, pll = p << 16 | n << 8 | m;
            }
        }
    }
    return out;
}

bool riva_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth) {
    RivaDev* d = dev_of(self);
    if (!(self->depths & depth_bit(depth))) return false;
    const uint32_t cpp = depth_bpp(depth) / 8, pitch = (width * cpp + 63u) & ~63u;
    modes::ModeTiming m;
    if (!modes::mode_pick(g_edid.valid ? &g_edid : nullptr, width, height, max_clock(d), m) || m.flags & modes::kModeInterlace) return false;
    if (uint64_t{pitch} * height > vram_usable(d) || pitch / 8 > 0x7ff) return false;
    vga::Crtc c;
    if (!vga::crtc_from_mode(m, pitch / 8, c) || c.vtotal > 0x7ff || c.htotal > 0x1ff) return false;
    uint32_t pll = 0;
    const uint32_t vclk = vpll_calc(m.clock, d->crystal, pll);
    if (!vclk) return false;
    riva_wait_idle(self);

    const uint32_t mclk = riva_pll_khz(rd(d, kPramdacMpll), d->crystal), nvclk = riva_pll_khz(rd(d, kPramdacNvpll), d->crystal);
    const uint32_t cfg1 = rd(d, kPfbCfg1), bpp = cpp * 8;
    const bool wide = rd(d, kPextdevBoot0) & 0x10u;
    Arb arb;
    if (mclk && nvclk) arb = d->chipset < 0x10 ? arb_nv4(vclk, mclk, nvclk, bpp, cfg1) : arb_nv10(vclk, mclk, nvclk, bpp, cfg1, wide, rd(d, kPfbCfg0) & 1u);
    const nv04::CrtcExt ext = nv04::crtc_ext(c);

    const vga::Io io = vga_of(d);
    unlock(d, io, true);
    nv04::load_std(io, c);
    if (d->chipset >= 0x10) io.cr(0x41, ext.extra);
    io.cr(0x19, ext.repaint0);
    io.cr(0x1a, width < 1280 ? 0x04 : 0x00);
    io.cr(0x25, ext.screen);
    io.cr(0x28, static_cast<uint8_t>(cpp == 1 ? 1 : cpp == 2 ? 2 : 3));
    io.cr(0x2d, ext.horiz);
    io.cr(0x1c, static_cast<uint8_t>(io.cr(0x1c) & ~0x20u));
    if (arb.valid) io.cr(0x1b, static_cast<uint8_t>(arb.burst)), io.cr(0x20, static_cast<uint8_t>(arb.lwm));
    // the hardware cursor stays off; NV1x points it at its own area
    io.cr(0x30, d->chipset < 0x10 ? 0x00 : static_cast<uint8_t>(0x80u | (d->cursor_off >> 17)));
    io.cr(0x31, d->chipset < 0x10 ? 0xbc : static_cast<uint8_t>((d->cursor_off >> 11) << 2 & 0xfcu));
    io.cr(0x2f, d->chipset < 0x10 ? 0x00 : static_cast<uint8_t>(d->cursor_off >> 24));
    io.cr(0x39, 0xff);
    if (d->chipset < 0x10) {
        wr(d, kPfbCfg0, 0x00001114);
    } else {
        wr(d, 0x680404, rd(d, 0x680404) | 1u << 25);
        wr(d, 0x008704, 1), wr(d, 0x008140, 0), wr(d, 0x008920, 0), wr(d, 0x008924, 0);
        wr(d, 0x008908, d->vram - 1), wr(d, 0x00890c, d->vram - 1), wr(d, 0x001588, 0);
        wr(d, kPcrtcCursor, 0x02000100);
        wr(d, 0x600830, m.vdisplay - 3), wr(d, 0x600834, m.vdisplay - 1);
    }
    wr(d, kPramdacPllSel, 0x10000700);
    wr(d, kPramdacVpll, pll);
    wr(d, kPramdacGeneral, (depth == 16 ? 0x00101100u : 0x00100100u) | (depth != 8 ? 0x30u : 0u));
    wr(d, kPcrtcIntrEn, 0), wr(d, kPcrtcIntr, 1);
    wr(d, kPcrtcStart, 0);
    nv04::load_palette(io, depth);
    io.screen_off(false);

    d->scan_off = 0;
    self->width = width, self->height = height, self->pitch = pitch;
    self->set_depth(depth);
    self->fb_bytes = size_t{pitch} * height;
    if (d->ring)
        usr::KlogLine(*d->ring).s("[riva] mode ").u(width).s("x").u(height).s(" depth ").u(depth).s(", ").u(vclk).s(" kHz, FIFO burst ")
            .u(arb.burst).s(" lwm ").u(arb.lwm).s(arb.valid ? "" : " (no valid setting, kept)");
    return true;
}

// The CRTC takes the start address at the next frame; vsync: wait for the retrace in which it latched
bool riva_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    RivaDev* d = dev_of(self);
    if ((vram_off & 31u) || uint64_t{vram_off} + self->fb_bytes > vram_usable(d)) return false;
    wr(d, kPcrtcStart, vram_off);
    d->scan_off = vram_off;
    if (vsync && d->ring) vga_of(d).wait_vretrace();
    return true;
}

bool riva_display_init(RivaDev* d) {
    read_edid(d);
    modes::ModeTiming pref;
    uint32_t w = 1024, h = 768;
    if (g_edid.valid && modes::mode_preferred(g_edid, max_clock(d), pref)) w = pref.hdisplay, h = pref.vdisplay;
    // 32 bpp where front, back and depth buffer fit, else 16
    static constexpr uint32_t kDepths[] = {32, 16};
    for (const uint32_t depth : kDepths)
        if (uint64_t{w} * h * depth_bpp(depth) / 8 * 3 <= vram_usable(d) &&
            (riva_hw_set_mode(&d->base, w, h, depth) || riva_hw_set_mode(&d->base, 1024, 768, depth) || riva_hw_set_mode(&d->base, 640, 480, depth)))
            return true;
    return riva_hw_set_mode(&d->base, 640, 480, 16);
}

} // namespace fb::riva
