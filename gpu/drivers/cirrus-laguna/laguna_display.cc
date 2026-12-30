// Cirrus Logic CL-GD5464 / 5464BD / 5465 (Laguna3D): DDC, native mode set, VCLK3, tiles and FIFO, scanout flips
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// docs/cl-gd5465/KMS-NOTES.md sections 3-13: the 21 steps of the vendor mode set, its timing ranges and FIFO thresholds.
// The card has to be POSTed by its BIOS: no RDRAM initialisation is known.

#include "drivers/cirrus-laguna/laguna.h"

#include "common/klog.h"
#include "drivers/common/edid.h"
#include "drivers/common/vga_crtc.h"

namespace fb::laguna {

namespace {

constexpr uint32_t kRefHz = 14318180;
constexpr uint32_t kMinVco = 50000, kMaxVco = 230000; // kHz, the range of the vendor's PLL settings

// Highest pixel clock of the vendor's modes per depth (MODE65: 229.1, 189, 126, 94.5 MHz)
uint32_t max_clock(uint32_t cpp) { return cpp == 1 ? 229100 : cpp == 2 ? 189000 : cpp == 3 ? 126000 : 94500; }

uint8_t crr(LgDev* d, uint32_t n) { return r8(d->mmio, cr(n)); }
void crw(LgDev* d, uint32_t n, uint32_t v) { w8(d->mmio, cr(n), static_cast<uint8_t>(v)); }

// DDC: bit 7 SCL and bit 0 SDA, read-modify-write; 5465 revision 0 drives the outputs inverted
void ddc_set(void* ctx, bool sda, bool scl) {
    auto* d = static_cast<LgDev*>(ctx);
    const bool inv = d->is_5465() && d->rev == 0;
    const uint8_t v = static_cast<uint8_t>((r8(d->mmio, kDdcOut) & ~(kDdcScl | kDdcSda)) | (scl != inv ? kDdcScl : 0u) | (sda != inv ? kDdcSda : 0u));
    w8(d->mmio, kDdcOut, v);
}
bool ddc_sda(void* ctx) { return r8(static_cast<LgDev*>(ctx)->mmio, kDdcIn) & kDdcSda; }
bool ddc_scl(void* ctx) { return r8(static_cast<LgDev*>(ctx)->mmio, kDdcIn) & kDdcScl; }
constexpr i2c::BitBangOps kDdcOps = {ddc_set, ddc_sda, ddc_scl};

modes::EdidInfo g_edid;

void read_edid(LgDev* d) {
    i2c::BitBang ddc;
    edid_ddc_init(ddc, &kDdcOps, d, "laguna DDC");
    if (!edid_read_all(ddc.ad, d->edid) || !modes::edid_parse(d->edid.data(), d->edid.size(), g_edid) || !g_edid.valid) return;
    d->base.edid_data = d->edid.data(), d->base.edid_len = d->edid.size();
}

// The RGB332 ramps at 8 bits per pixel, an identity ramp for direct colour (8 bit DAC in the native modes)
void load_palette(LgDev* d, uint32_t depth) {
    w8(d->mmio, kPelMask, 0xff);
    w8(d->mmio, kPalWa, 0);
    for (uint32_t i = 0; i < 256; ++i) {
        const uint32_t c = depth == 8 ? rgb332_palette(i) : i * 0x010101u;
        w8(d->mmio, kPalData, static_cast<uint8_t>(c >> 16)), w8(d->mmio, kPalData, static_cast<uint8_t>(c >> 8)), w8(d->mmio, kPalData, static_cast<uint8_t>(c));
    }
    w8(d->mmio, kPalState, static_cast<uint8_t>(r8(d->mmio, kPalState) & ~kPalDacOff));
}

// Start address in 4 byte units: CR0D, CR0C, CR1B bits 0 and 3:2, CR1D bits 4:3, written in the vendor's order
void set_start(LgDev* d, uint32_t start) {
    crw(d, 0x1d, (crr(d, 0x1d) & ~0x18u) | (start >> 19 & 3u) << 3);
    crw(d, 0x1b, (crr(d, 0x1b) & ~0x0du) | (start >> 16 & 1u) | (start >> 17 & 3u) << 2);
    crw(d, 0x0c, start >> 8), crw(d, 0x0d, start);
}

} // namespace

// Retrace status in engine status bit 0, the vendor's helper on all chips but the 5462
bool wait_vretrace(LgDev* d) {
    const uint64_t start = now_us(d);
    for (uint32_t phase = 0; phase < 2; ++phase)
        for (uint32_t polls = 0; ((r32(d->mmio, kEngStatus) & kEsRetrace) != 0) != (phase != 0); ++polls) {
            if (!d->ring && polls > 64) return false; // no retrace without a display
            if (d->ring && now_us(d) - start > 100000) return false;
        }
    return true;
}

// VCLK = 14.31818 MHz * N / D / (1 + P), within the vendor's ranges and 0.5 %; P only below 50 MHz as the vendor
bool pll_values(uint32_t khz, uint32_t& n, uint32_t& den, uint32_t& post, uint32_t& out_khz) {
    if (khz < 12000 || khz > max_clock(1)) return false;
    const uint32_t p = khz < 50000 ? 1u : 0u;
    uint64_t best = ~0ull;
    for (uint32_t tn = 8; tn <= 126; ++tn)
        for (uint32_t td = 2; td <= 33; ++td) {
            const uint64_t vco = uint64_t{kRefHz} * tn / td / 1000;
            if (vco < kMinVco || vco > kMaxVco) continue;
            const uint64_t out = vco >> p, diff = out > khz ? out - khz : khz - out;
            if (diff < best) best = diff, n = tn, den = td, post = p, out_khz = static_cast<uint32_t>(out);
        }
    return best <= khz / 200;
}

// Display FIFO threshold by memory bandwidth: the largest the vendor programs at or below it (MODE65 appendix B); there is
// no formula. 0: beyond the vendor's modes.
uint32_t fifo_threshold(uint32_t khz, uint32_t bytes_pp) {
    static constexpr uint32_t kSteps[][2] = {{72, 18},  {112, 19}, {157, 22}, {189, 26}, {202, 29}, {229, 32},
                                             {243, 34}, {260, 35}, {270, 37}, {300, 41}, {365, 51}, {378, 54}};
    const uint32_t mbs = khz * bytes_pp / 1000;
    for (const auto& s : kSteps)
        if (mbs <= s[0]) return s[1];
    return 0;
}

// One pitch for the whole aperture, a power of two so that every 4 KiB aligned buffer starts a row at x 0
uint32_t global_pitch(uint32_t width, uint32_t cpp) {
    for (uint32_t p = 1024; p <= 4096; p *= 2)
        if (width * cpp <= p) return p;
    return 0;
}

// Physical RDRAM byte address of aperture coordinate (x_bytes, y) in tiled mode (KMS-NOTES.md sec. 7 & 15)
uint32_t tile_phys_addr(const LgDev* d, uint32_t x, uint32_t y) {
    if (!d->pitch) return 0;
    const uint32_t tw = d->pitch > 1024 ? 256u : 128u, th = 2048u / tw, tpl = d->pitch / tw;
    const uint32_t il = 1u << d->il, xt = x / tw, yt = y / th, yr = y % th;
    if (d->is_5465()) {
        const uint32_t page = (yt / il) * tpl + xt;
        const uint32_t bank = (page >> 9) * il + (xt + yt) % il;
        return (bank << 20) + ((page & 0x1ffu) << 11) + yr * tw + (x % tw);
    }
    // 5464 / 5464BD tile layout (546X.DR seg3:58a-5e2)
    const uint32_t tile = (((yt >> d->il) * tpl) << d->il) + (xt << d->il) + ((xt + yt) & (il - 1u));
    return tile * 2048u + yr * tw + (x % tw);
}

bool lg_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth) {
    LgDev* d = dev_of(self);
    if (!(self->depths & depth_bit(depth))) return false;
    const uint32_t cpp = depth_bpp(depth) / 8, pitch = global_pitch(width, cpp);
    if (!pitch || uint64_t{pitch} * height > d->vram) return false;
    modes::ModeTiming m;
    if (!modes::mode_pick(g_edid.valid ? &g_edid : nullptr, width, height, max_clock(cpp), m) || (m.flags & modes::kModeInterlace) ||
        m.htotal > 4096 || m.vtotal > 2048)
        return false;
    uint32_t pn, pd, pp, got;
    const uint32_t thr = fifo_threshold(m.clock, cpp);
    vga::Crtc c;
    if (!thr || !pll_values(m.clock, pn, pd, pp, got) || !vga::crtc_from_mode(m, pitch / 8, c)) return false;
    lg_wait_idle(self);

    // the texture heap is rows of the global pitch: its texels move to the new one
    const uint32_t old_pitch = d->pitch;
    gpu::Vec<uint8_t> saved;
    if (old_pitch && old_pitch != pitch) tex_save(d, saved);

    // the 256 byte tiles of the vendor's wide pitches, 128 byte tiles at 1024
    const bool is65 = d->is_5465(), wide = pitch > 1024;
    const uint32_t tw = wide ? 256u : 128u, tiles = pitch / tw, il = d->il;
    // 5465 DTTC[13:8] counts 128 byte fetches (decremented in post-step); 5464/5464BD count tiles per line
    const uint32_t dttc_cnt = is65 ? (width * cpp + 127u) / 128u : tiles;
    const uint32_t bpp_code = cpp == 1 ? 0u : cpp == 2 ? 1u : cpp == 3 ? 2u : 3u;
    const uint32_t format = cpp == 1 ? 0x0000u : depth == 15 ? 0x1600u : cpp == 2 ? 0x1400u : cpp == 3 ? 0x2400u : 0x3400u;
    const uintptr_t mm = d->mmio;
    if (d->legacy.ok()) d->legacy.sr(0x07, 0);
    crw(d, 0x11, crr(d, 0x11) & 0x7fu), crw(d, 0x17, crr(d, 0x17) & 0x7fu);
    w32(mm, kVsc, r32(mm, kVsc) | kVscNative);
    w32(mm, kDrawDef, r32(mm, kDrawDef) | kDrawDef5ec), w32(mm, kBitMask, ~0u), w32(mm, kDrawDef, r32(mm, kDrawDef) & ~kDrawDef5ec);
    w8(mm, kR405, 0), w16(mm, kFormat, 0);
    wait_vretrace(d);
    if (is65) w16(mm, kTileCtrl, static_cast<uint16_t>((r16(mm, kTileCtrl) & 0x00ffu) | il << 14 | 5u << 8));
    w8(mm, kTile, static_cast<uint8_t>(il << 6 | 5u));
    w8(mm, kPelMask, 0xff);
    if (d->legacy.ok()) d->legacy.gr(0x06, 0x05), d->legacy.gr(0x09, 0), d->legacy.gr(0x0a, 0), d->legacy.gr(0x0b, 0);
    // VCLK3: MISC clock select 3, SR0E then SR1E
    const uint8_t misc = static_cast<uint8_t>(c.misc | 0x0cu);
    w8(mm, kMisc, misc);
    if (d->legacy.ok()) d->legacy.misc(misc);
    w16(mm, kSr0e, static_cast<uint16_t>(pd << 1 | pp)), w16(mm, kSr1e, static_cast<uint16_t>(pn));
    // CR00-CR18, CR17 last restarts the CRTC; the extensions hold the high bits
    c.r[0x17] = 0xe3, c.r[0x14] = 0;
    for (uint32_t i = 0; i < 0x18; ++i)
        if (i != 0x11 && i != 0x17) crw(d, i, c.r[i]);
    crw(d, 0x11, c.r[0x11] & 0x7fu), crw(d, 0x18, c.r[0x18]), crw(d, 0x17, c.r[0x17]);
    const uint32_t start = d->scan_off >> 2;
    crw(d, 0x19, 0);
    crw(d, 0x1a, (c.hblank_end >> 6 & 3u) << 4 | (c.vblank_end >> 8 & 3u) << 6 | 0x02u); // double buffered start address
    crw(d, 0x1b, 0x22u | (c.offset >> 8 & 1u) << 4 | (start >> 16 & 1u) | (start >> 17 & 3u) << 2);
    crw(d, 0x1c, 0);
    crw(d, 0x1d, (c.offset >> 9 & 1u) | (start >> 19 & 3u) << 3);
    crw(d, 0x1e, (c.htotal >> 8 & 1u) << 7 | (c.hdisplay >> 8 & 1u) << 6 | (c.hblank_start >> 8 & 1u) << 5 | (c.hsync_start >> 8 & 1u) << 4 |
                     (c.vtotal >> 10 & 1u) << 3 | (c.vdisplay >> 10 & 1u) << 2 | (c.vblank_start >> 10 & 1u) << 1 | (c.vsync_start >> 10 & 1u));
    crw(d, 0x0c, start >> 8), crw(d, 0x0d, start);
    // tiles, fetches and the FIFO threshold, each after a retrace
    // DTTC bit 6 follows the tile width; on 5465 at pitch 4096 the vendor sets it only for high bandwidth modes
    const bool b6 = wide && (!is65 || pitch < 4096 || m.clock * cpp / 1000 > 330);
    wait_vretrace(d);
    w16(mm, kDttc, static_cast<uint16_t>(il << 14 | dttc_cnt << 8 | (b6 ? 0x40u : 0u) | thr));
    w8(mm, kTile, static_cast<uint8_t>(il << 6 | tiles));
    wait_vretrace(d);
    if (is65) w16(mm, kTileCtrl, static_cast<uint16_t>(il << 14 | tiles << 8 | 0x80u | (wide ? 0x40u : 0u)));
    w16(mm, kControl, static_cast<uint16_t>(bpp_code << 13 | (wide ? kCtlTile256 : 0u)));
    w16(mm, kFormat, static_cast<uint16_t>(r16(mm, kFormat) | format));
    wait_vretrace(d);
    w16(mm, kDttc, static_cast<uint16_t>(il << 14 | dttc_cnt << 8 | (b6 ? 0x40u : 0u) | thr));
    if (cpp == 1) w16(mm, kFormat, static_cast<uint16_t>(r16(mm, kFormat) | 0x0100u));
    w8(mm, kR405, 0), w8(mm, kR406, 0x0f);
    const uint32_t vsc = r32(mm, kVsc) | kVscNative;
    w32(mm, kVsc2, vsc), w32(mm, kVsc, vsc);
    w32(mm, kDrawDef, r32(mm, kDrawDef) | kDrawDef5ec), w32(mm, kBitMask, ~0u), w16(mm, kR5ec, 1), w32(mm, kDrawDef, r32(mm, kDrawDef) & ~kDrawDef5ec);
    w16(mm, kControl, static_cast<uint16_t>((r16(mm, kControl) & ~kCtlClear) | (is65 && d->rev >= 2 ? kCtlRev2 : 0u)));
    if (is65) {
        // the 5465 post steps: one fetch less, TILECTRL bit 0, VSC bit 10
        w16(mm, kDttc, static_cast<uint16_t>(r16(mm, kDttc) - 0x100u));
        w16(mm, kTileCtrl, static_cast<uint16_t>(r16(mm, kTileCtrl) | 1u));
        w32(mm, kVsc, r32(mm, kVsc) | kVscPost);
    }
    load_palette(d, depth);
    w32(mm, kEngClock, 0xc0u | (is65 && d->rev >= 2 ? 0x03000000u : 0u));

    d->pitch = pitch, d->last = 0, d->qfree = 0, d->bitmask = ~0u;
    shadow_reset(d);
    self->width = width, self->height = height, self->pitch = pitch, self->tex_pitch_align = pitch;
    self->set_depth(depth);
    self->fb_bytes = size_t{pitch} * height;
    if (old_pitch && old_pitch != pitch) tex_restore(d, old_pitch, saved);
    if (d->ring)
        usr::KlogLine(*d->ring).s("[laguna] mode ").u(width).s("x").u(height).s(" ").u(depth).s(" bpp, pitch ").u(pitch).s(", ").u(got).s(" kHz");
    return true;
}

// A flip waits while the engine refuses it (status bit 8); the double buffered start takes effect at the next retrace
bool lg_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    LgDev* d = dev_of(self);
    if ((vram_off & 3u) || uint64_t{vram_off} + self->fb_bytes > d->vram || (d->pitch && vram_off % d->pitch)) return false;
    // 5464 / 5464BD require 3-line Y steps at 24 bpp (KMS-NOTES.md sec. 8 & 15)
    if (!d->is_5465() && self->bpp == 24 && d->pitch && (vram_off / d->pitch) % 3u != 0) return false;
    const uint64_t start = now_us(d);
    while (r32(d->mmio, kEngStatus) & kEsFlip) {
        if (!d->ring || now_us(d) - start > 100000) break;
        sleep_ms(d, 1);
    }
    set_start(d, vram_off >> 2);
    d->scan_off = vram_off;
    if (vsync) wait_vretrace(d);
    return true;
}

bool lg_display_init(LgDev* d) {
#if defined(__i386__) || defined(__x86_64__)
    if (d->ring) d->legacy = vga::port_io();
#endif
    read_edid(d);
    modes::ModeTiming pref;
    uint32_t w = 1024, h = 768;
    if (g_edid.valid && modes::mode_preferred(g_edid, max_clock(2), pref)) w = pref.hdisplay, h = pref.vdisplay;
    // 32 bpp where front, back and depth buffer leave 2 MB for textures, else 16
    for (uint32_t depth = 32; depth >= 16; depth -= 16) {
        const uint64_t pitch = global_pitch(w, depth_bpp(depth) / 8);
        if (pitch && pitch * h * 3 + (2u << 20) <= d->vram && lg_hw_set_mode(&d->base, w, h, depth)) return true;
    }
    static constexpr uint32_t kSizes[][2] = {{1024, 768}, {800, 600}, {640, 480}};
    for (const auto& s : kSizes)
        if (uint64_t{2048} * s[1] * 3 <= d->vram && lg_hw_set_mode(&d->base, s[0], s[1], 16)) return true;
    return lg_hw_set_mode(&d->base, 640, 480, 16) || lg_hw_set_mode(&d->base, 640, 480, 8);
}

} // namespace fb::laguna
