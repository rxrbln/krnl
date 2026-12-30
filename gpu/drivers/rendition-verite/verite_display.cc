// Rendition Verite V1000 / V2x00: CRT controller, Bt485A / integrated palette DAC, pixel clock PLL, DDC, scanout flips
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/rendition-verite/verite_internal.h"

#include "common/klog.h"
#include "drivers/common/edid.h"

namespace fb::verite {

namespace {

// CRT controller and DAC (spec 5.14, 5.16), byte registers of the DAC at 0xb0..0xbf
constexpr uint32_t kCrtcTest = 0x80, kCrtcHorz = 0x88, kCrtcVert = 0x8c, kCrtcOffset = 0x98, kPclkPll = 0xc0;
constexpr uint32_t kDacWrAdr = 0xb0, kDacData = 0xb1, kDacPixMask = 0xb2, kDacCr0 = 0xb6, kDacCr1 = 0xb8, kDacCr2 = 0xb9, kDacCr3 = 0xba;
constexpr uint32_t kCrtcFifo128 = 0x10, kDdcOe = 0x20, kDdcScl = 0x40, kDdcSda = 0x80, kVSyncHi = 0x100, kHSyncHi = 0x200,
                   kVSyncEn = 0x400, kHSyncEn = 0x800, kFrameDisplayed = 0x4000;
constexpr uint32_t kCrtcVertActive = 0xc00000; // CRTCStatus vertical state, 0: active display
constexpr uint32_t kRefHz = 14318180, kMaxClockV1000 = 135000, kMaxClock = 170000; // kHz limits (Bt485A 135 MHz / V2x00 170 MHz)
constexpr uint32_t kV1000Bt485LimitKhz = 110000; // Bt485A clock doubler threshold (xf86-video-rendition vmodes.c)
constexpr uint32_t kVideoLatency = 25;           // CRTCTest of the X driver

uint32_t max_clock(const VeriteDev* d) { return d->is_v1000() ? kMaxClockV1000 : kMaxClock; }

// DDC (V2x00): the clock pin is released by a 1, the data pin driven low while its output is enabled
void ddc_set(void* ctx, bool sda, bool scl) {
    auto* d = static_cast<VeriteDev*>(ctx);
    const uint32_t v = reg32(d, kCrtcCtl) & ~(kDdcOe | kDdcScl | kDdcSda);
    wreg32(d, kCrtcCtl, v | (scl ? kDdcScl : 0u) | (sda ? 0u : kDdcOe));
}
bool ddc_sda(void* ctx) { return reg32(static_cast<VeriteDev*>(ctx), kCrtcCtl) & kDdcSda; }
bool ddc_scl(void* ctx) { return reg32(static_cast<VeriteDev*>(ctx), kCrtcCtl) & kDdcScl; }
constexpr i2c::BitBangOps kDdcOps = {ddc_set, ddc_sda, ddc_scl};

modes::EdidInfo g_edid;

void read_edid(VeriteDev* d) {
    i2c::BitBang ddc;
    edid_ddc_init(ddc, &kDdcOps, d, "verite DDC");
    const bool ok = edid_read_all(ddc.ad, d->edid) && modes::edid_parse(d->edid.data(), d->edid.size(), g_edid) && g_edid.valid;
    ddc_set(d, true, true);
    if (ok) d->base.edid_data = d->edid.data(), d->base.edid_len = d->edid.size();
}

void wait_vblank(VeriteDev* d) {
    for (uint32_t i = 0; i < 100000 && !(reg32(d, kCrtcStatus) & kCrtcVertActive); ++i) {}
}

// The RGB332 TrueColor ramps for indexed 8 bit pixels
void load_palette(VeriteDev* d) {
    wait_vblank(d);
    wreg8(d, kDacWrAdr, 0);
    for (uint32_t i = 0; i < 256; ++i) {
        const uint32_t c = rgb332_palette(i);
        wreg8(d, kDacData, c >> 16 & 0xff), wreg8(d, kDacData, c >> 8 & 0xff), wreg8(d, kDacData, c & 0xff);
    }
}

// The X driver's DAC setup: extended access and 8 bit DAC, palette bypass for direct colour, cursor off,
// and Bt485A clock doubler in DACCOMMAND3 when V1000 pixel clock > 110 MHz
void program_dac(VeriteDev* d, uint32_t depth, bool double_clock) {
    wreg8(d, kDacCr0, 0x82);
    wreg8(d, kDacCr1, depth == 8 ? 0x40 : depth == 32 ? 0x10 : depth == 16 ? 0x38 : 0x30);
    wreg8(d, kDacCr2, 0x20);
    wreg8(d, kDacWrAdr, 0x01), wreg8(d, kDacCr3, double_clock ? kDacClkDoubler : 0u);
    wreg8(d, kDacPixMask, 0xff);
    if (depth == 8) load_palette(d);
}

// V1000 external PLL (DEVICE0 = 0xc0): shift out 20 serial bits MSB first, then read to latch (vmodes.c set_PLL)
void set_v1000_pll(VeriteDev* d, uint32_t value) {
    for (int b = 19; b >= 0; --b) wreg8(d, kPclkPll, static_cast<uint8_t>((value >> b) & 1u));
    (void)reg8(d, kPclkPll);
}

uint32_t scrn_fmt(uint32_t depth) { return depth == 8 ? 2u : depth == 15 ? 6u : depth == 16 ? 4u : 12u; }

// Horizontal fields count 8 pixel units less one, vertical lines less one
bool crtc_values(const modes::ModeTiming& m, uint32_t& horz, uint32_t& vert) {
    const uint32_t hfp = m.hsync_start - m.hdisplay, hs = m.hsync_end - m.hsync_start, hbp = m.htotal - m.hsync_end;
    const uint32_t vfp = m.vsync_start - m.vdisplay, vs = m.vsync_end - m.vsync_start, vbp = m.vtotal - m.vsync_end;
    if ((m.hdisplay | hfp | hs | hbp) & 7u || !hfp || !hs || !hbp || !vfp || !vs || !vbp) return false;
    if (m.hdisplay > 2048 || hbp > 512 || hs > 256 || hfp > 64 || m.vdisplay > 2048 || vbp > 64 || vs > 8 || vfp > 64) return false;
    horz = (m.hdisplay / 8 - 1) | (hbp / 8 - 1) << 9 | (hs / 8 - 1) << 16 | (hfp / 8 - 1) << 21;
    vert = (m.vdisplay - 1) | (vbp - 1) << 11 | (vs - 1) << 17 | (vfp - 1) << 20;
    return true;
}

// CRTCOffset as the X driver computes it from the line pitch and the display FIFO size
uint32_t crtc_offset(uint32_t pitch, uint32_t row, uint32_t fifo, uint32_t base) {
    uint32_t off = pitch - row + row % fifo;
    if (!((base & 7u) || row % fifo)) off += fifo;
    return off & 0xffffu;
}

} // namespace

// PClkPLL closest to khz within 1 %: f = 14.318 MHz * M / N / P, VCO 125..250 MHz, reference / N 1..3 MHz
bool pll_value(uint32_t khz, uint32_t& value, uint32_t& out_khz) {
    if (!khz || khz > kMaxClock) return false;
    const uint64_t want = uint64_t{khz} * 1000;
    uint64_t best = want;
    for (uint32_t n = 1; n < 64; ++n) {
        const uint64_t cmp = kRefHz / n;
        if (cmp < 1000000 || cmp > 3000000) continue;
        for (uint32_t m = 1; m < 256; ++m) {
            const uint64_t vco = uint64_t{kRefHz} * m / n;
            if (vco < 125000000 || vco > 250000000) continue;
            for (uint32_t p = 1; p < 16; ++p) {
                const uint64_t out = vco / p, diff = out > want ? out - want : want - out;
                if (diff < best) best = diff, value = n << 13 | p << 9 | m, out_khz = static_cast<uint32_t>(out / 1000);
            }
        }
    }
    return best <= want / 100;
}

// V1000 serial PLL (xf86-video-rendition vmodes.c V1000CalcClock + combineNMP):
// fVCO = 14.318 MHz * 2 * M / N in 25..135 MHz, ref / N in 0.2..5 MHz, out = fVCO / (1 << P), 2 <= M,N <= 129, 0 <= P <= 3.
// Above 110 MHz (Bt485A input limit) P is incremented and double_clock is set for DACCOMMAND3 bit 3.
bool v1000_pll_value(uint32_t khz, uint32_t& value, uint32_t& out_khz, bool& double_clock) {
    if (!khz || khz > kMaxClockV1000) return false;
    const uint64_t want = uint64_t{khz} * 1000;
    uint64_t best = want;
    uint32_t bm = 0, bn = 0, bp = 0, bout = 0;
    for (uint32_t p = 0; p < 4; ++p)
        for (uint32_t n = 2; n <= 129; ++n) {
            const uint64_t pcf = kRefHz / n;
            if (pcf < 200000 || pcf > 5000000) continue;
            for (uint32_t m = 2; m <= 129; ++m) {
                const uint64_t vco = uint64_t{kRefHz} * 2 * m / n;
                if (vco < 25000000 || vco > 135000000) continue;
                const uint64_t out = vco >> p, diff = out > want ? out - want : want - out;
                if (diff < best) best = diff, bm = m, bn = n, bp = p, bout = static_cast<uint32_t>(out / 1000);
            }
        }
    if (best > want / 100 || !bm) return false;
    double_clock = bout > kV1000Bt485LimitKhz;
    if (double_clock && bp < 3) ++bp;
    value = ((bm - 2u) << 10) | (bp << 8) | (bn - 2u);
    out_khz = bout;
    return true;
}

// Line pitch: a multiple of 8 bytes for the CRT controller that the pixel engine's stride codes address
uint32_t screen_pitch(uint32_t row, bool v1000) {
    for (uint32_t p = stride_fit(row, v1000); p; p = stride_fit(p + 1, v1000))
        if (!(p & 7u)) return p;
    return 0;
}

bool verite_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth) {
    VeriteDev* d = dev_of(self);
    if (!(self->depths & depth_bit(depth))) return false;
    const bool v1000 = d->is_v1000();
    const uint32_t cpp = depth_bpp(depth) / 8, pitch = screen_pitch(width * cpp, v1000);
    modes::ModeTiming m;
    uint32_t horz, vert, pll = 0, khz = 0;
    bool double_clock = false;
    if (!pitch || !modes::mode_pick(g_edid.valid ? &g_edid : nullptr, width, height, max_clock(d), m) || m.flags & modes::kModeInterlace ||
        !crtc_values(m, horz, vert) || uint64_t{pitch} * height > self->vram_bytes)
        return false;
    const bool pll_ok = v1000 ? v1000_pll_value(m.clock, pll, khz, double_clock) : pll_value(m.clock, pll, khz);
    if (!pll_ok) return false;
    verite_wait_idle(self);
    // Clock and memory timing changes lock up a running RISC
    const bool resume = d->uc_running;
    if (resume && !risc_hold(d)) return false;
    wreg8(d, kMode, kModeVesa);
    set_aperture(d, aperture_for(cpp));
    if (v1000) {
        wreg32(d, kMemCtl, (reg32(d, kMemCtl) & 0xdfffu) | kMemCtlDefaultRefresh);
        set_v1000_pll(d, pll);
    } else {
        wreg32(d, kMemCtl, reg32(d, kMemCtl) & ~0x3800u); // no refresh hold until blank, no address swizzle (native mode)
        wreg32(d, kPclkPll, pll);
    }
    sleep_ms(d, 1);
    program_dac(d, depth, double_clock);
    wreg32(d, kCrtcHorz, horz), wreg32(d, kCrtcVert, vert);
    const uint32_t fifo = uint64_t{khz} * cpp > 100000 ? 128u : 64u;
    const uint32_t fb_base = local_addr(d, 0);
    wreg32(d, kCrtcOffset, crtc_offset(pitch, width * cpp, fifo, fb_base));
    wreg32(d, kFrameBaseA, fb_base);
    wreg32(d, kCrtcTest, (reg32(d, kCrtcTest) & ~0x1fu) | kVideoLatency);
    wreg32(d, kCrtcCtl, kHSyncEn | kVSyncEn | (m.flags & modes::kModePHSync ? kHSyncHi : 0u) | (m.flags & modes::kModePVSync ? kVSyncHi : 0u) |
                            scrn_fmt(depth) | (fifo == 128 ? kCrtcFifo128 : 0u) | (v1000 ? 0u : kDdcScl) | kCrtcVideoEn);
    if (resume) wreg8(d, kDebug, static_cast<uint8_t>(reg8(d, kDebug) & ~kDebugHoldRisc));

    d->scan_off = 0;
    self->width = width, self->height = height, self->pitch = pitch;
    self->set_depth(depth);
    self->fb_bytes = size_t{pitch} * height;
    if (d->ring)
        usr::KlogLine(*d->ring).s("[verite] mode ").u(width).s("x").u(height).s(" ").u(depth).s(" bpp, ").u(khz).s(" kHz");
    return true;
}

// FrameBaseA is taken at the next frame; FrameDisplayed clears with the write and sets once it is shown
bool verite_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    VeriteDev* d = dev_of(self);
    if ((vram_off & 7u) || uint64_t{vram_off} + self->fb_bytes > self->vram_bytes) return false;
    wreg32(d, kFrameBaseA, local_addr(d, vram_off));
    d->scan_off = vram_off;
    if (!vsync) return true;
    const uint64_t start = now_us(d);
    while (!(reg32(d, kCrtcCtl) & kFrameDisplayed)) {
        if (!d->ring || now_us(d) - start > 100000) break; // no frame within 100 ms: the display is off
        sleep_ms(d, 1);
    }
    return true;
}

bool verite_display_init(VeriteDev* d) {
    g_edid = {};
    if (!d->is_v1000()) read_edid(d); // V1000 has no native DDC2 pins on CRTCCtl
    modes::ModeTiming pref;
    uint32_t w = 1024, h = 768;
    if (g_edid.valid && modes::mode_preferred(g_edid, max_clock(d), pref)) w = pref.hdisplay, h = pref.vdisplay;
    // 32 bpp where front, back (and a 16 bit depth buffer when 3D is present) fit, else 16
    static constexpr uint32_t kDepths[] = {32, 16};
    const uint32_t extra = d->has_3d ? 2u : 0u;
    for (const uint32_t depth : kDepths)
        if (uint64_t{w} * h * (depth_bpp(depth) / 4 + extra) <= d->base.vram_bytes &&
            (verite_hw_set_mode(&d->base, w, h, depth) || verite_hw_set_mode(&d->base, 1024, 768, depth) ||
             verite_hw_set_mode(&d->base, 640, 480, depth)))
            return true;
    return verite_hw_set_mode(&d->base, 640, 480, 16);
}

} // namespace fb::verite
