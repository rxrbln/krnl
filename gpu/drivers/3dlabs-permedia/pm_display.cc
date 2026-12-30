// 3Dlabs Permedia 2 / 2v / 3 / GLINT R4: video timing, TI TVP4020 and RD RAMDACs, PLLs, DDC, cursor and flips
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/3dlabs-permedia/pm_internal.h"
#include "drivers/common/edid.h"
#include <abi/cursor.h>

namespace fb::pm {

namespace {

void wr(const PmDev* d, uint32_t off, uint32_t v) { glint::w32(d->mmio, off, v); }
uint32_t rd(const PmDev* d, uint32_t off) { return glint::r32(d->mmio, off); }

void tvp_index(const PmDev* d, uint8_t idx, uint8_t v) {
    wr(d, kDacWriteAddr, idx);
    wr(d, kDacIndexData, v);
}
void rd_index(const PmDev* d, uint32_t idx, uint8_t v) {
    wr(d, kRdIndexLow, idx & 0xff);
    wr(d, kRdIndexHigh, idx >> 8 & 0xff);
    wr(d, kRdData, v);
}
uint8_t rd_index_read(const PmDev* d, uint32_t idx) {
    wr(d, kRdIndexLow, idx & 0xff);
    wr(d, kRdIndexHigh, idx >> 8 & 0xff);
    return static_cast<uint8_t>(rd(d, kRdData));
}

// Shiftbpp of the X driver: pixels to units of the video unit, which moves 32 (Permedia 2) or 128 bits a clock
uint32_t shift_bpp(Chip chip, uint32_t bpp, uint32_t v) {
    const uint32_t lba = is_pm3_chip(chip) ? 4 : 2;
    switch (bpp) {
        case 8: return v >> lba;
        case 16: return v >> (lba - 1);
        case 24: return v * 3 >> lba;
        default: return v >> (lba - 2);
    }
}

// DDC lines of PMDDCData: an output bit set releases the line
void ddc_set(void* ctx, bool sda, bool scl) {
    wr(static_cast<PmDev*>(ctx), kDdcData, (sda ? kDdcDataOut : 0u) | (scl ? kDdcClkOut : 0u));
}
bool ddc_sda(void* ctx) { return rd(static_cast<PmDev*>(ctx), kDdcData) & kDdcDataIn; }
bool ddc_scl(void* ctx) { return rd(static_cast<PmDev*>(ctx), kDdcData) & kDdcClkIn; }
const i2c::BitBangOps kDdcOps = {ddc_set, ddc_sda, ddc_scl};

// 8 bits per pixel are RGB 3:3:2 through the palette, the other depths pass a linear ramp
void load_palette(const PmDev* d) {
    wr(d, kDacWriteAddr, 0);
    for (uint32_t i = 0; i < 256; ++i) {
        const uint32_t c = d->base.bpp == 8 ? rgb332_palette(i) : i * 0x010101u;
        wr(d, kDacData, c >> 16 & 0xff), wr(d, kDacData, c >> 8 & 0xff), wr(d, kDacData, c & 0xff);
    }
}

uint64_t frame_us(const PmDev* d) {
    const modes::ModeTiming& m = d->mode;
    return m.clock ? uint64_t{m.htotal} * m.vtotal * 1000 / m.clock + 1 : 20000;
}

uint32_t base_shift(const PmDev* d) { return is_pm3(d) ? 4 : 3; } // ScreenBase counts 64 or 128 bit words

uint64_t now_us(const PmDev* d) { return d->io ? usr::clock_us(*d->io) : 0; }
void sleep_1ms(const PmDev* d) {
    if (d->io) usr::sleep_ms(*d->io, 1);
}

} // namespace

uint32_t max_clock(Chip chip) { return is_pm3_chip(chip) ? 300000u : 230000u; }

// The TVP4020 PLL (X driver pm2_dac.c): f = ref * m / n within the VCO range, clock = f >> p
uint32_t tvp_pll(uint32_t khz, uint32_t ref, uint8_t& m, uint8_t& n, uint8_t& p) {
    uint32_t best = 0, err = 100000;
    for (uint32_t nn = 2; nn <= 14; ++nn)
        for (uint32_t mm = 2; mm <= 255; ++mm) {
            const uint32_t f = ref * mm / nn;
            if (f < kTvpVcoMin || f > kTvpVcoMax) continue;
            for (uint32_t pp = 0; pp <= 4; ++pp) {
                const uint32_t c = f >> pp, e = c > khz ? c - khz : khz - c;
                if (e < err) err = e, best = c, m = static_cast<uint8_t>(mm), n = static_cast<uint8_t>(nn), p = static_cast<uint8_t>(pp);
            }
        }
    return best;
}

// The RD PLL of the Permedia 2v (X driver pm2v_dac.c) for half the pixel clock: ref * f / (pre * 2^(post + 1))
uint32_t pm2v_pll(uint32_t khz, uint32_t ref, uint8_t& pre, uint8_t& fb, uint8_t& post) {
    uint32_t best = 0, err = 1000;
    for (uint32_t f = 1; f < 256; ++f)
        for (uint32_t pr = 1; pr < 256; ++pr)
            for (uint32_t po = 0; po < 2; ++po) {
                const uint32_t c = ref * f / (pr * (2u << po)), e = c > khz ? c - khz : khz - c;
                if (e < err) err = e, best = c, fb = static_cast<uint8_t>(f), pre = static_cast<uint8_t>(pr), post = static_cast<uint8_t>(po);
            }
    return best;
}

// The RD PLL of the Permedia 3 (X driver pm3_dac.c): VCO 200 to 622 MHz, 1 to 2 MHz after the prescaler
uint32_t pm3_pll(uint32_t khz, uint32_t ref, uint8_t& pre, uint8_t& fb, uint8_t& post) {
    const uint64_t req = uint64_t{khz} * 10, rf = uint64_t{ref} * 10; // 100 Hz units
    uint64_t lowest = 1000000, best = 0;
    for (uint32_t p = 0; p <= 5; ++p)
        for (uint32_t n = 1; n <= 255; ++n) {
            const uint64_t intref = rf / n;
            if (intref > 20000) continue;
            if (intref < 10000) break;
            uint64_t m = n * (uint64_t{1} << p) * req / (2 * rf);
            if (m > 255) break;
            for (uint32_t loop = m == 255 ? 1 : 2; loop-- > 0; ++m) {
                const uint64_t vco = 2 * rf * m / n;
                if (vco < 2000000 || vco > 6220000) continue;
                const uint64_t c = vco >> p, e = c > req ? c - req : req - c;
                if (e < lowest) lowest = e, best = c, pre = static_cast<uint8_t>(n), fb = static_cast<uint8_t>(m), post = static_cast<uint8_t>(p);
            }
        }
    return static_cast<uint32_t>(best / 10);
}

// The P4RD PLL of Permedia 4 / GLINT R4 (xf86-video-glint pm3_dac.c PM4DAC_CalculateClock, R4 PG sec. 5.2.6.5):
// fVCO = (ref * feedback) / (prescale + 1) in 200..400 MHz, clock = fVCO >> post (1 <= pre <= 12, 24 <= fb <= 80, 0 <= post <= 3)
uint32_t pm4_pll(uint32_t khz, uint32_t ref, uint8_t& pre, uint8_t& fb, uint8_t& post) {
    constexpr uint64_t kMinVco = 200000, kMaxVco = 400000;
    uint64_t lowest = 10000, best = 0;
    uint8_t best_m = 0xff;
    for (uint32_t p = 0; p <= 3; ++p) {
        const uint64_t shift = uint64_t{1} << p;
        for (uint32_t m = 1; m <= 12; ++m) {
            uint64_t n = (m + 1) * shift * khz / ref;
            if (n < 24 || n > 80) continue;
            for (uint32_t loop = n == 80 ? 1 : 2; loop-- > 0; ++n) {
                const uint64_t vco = uint64_t{ref} * n / (m + 1);
                if (vco < kMinVco || vco > kMaxVco) continue;
                const uint64_t c = vco >> p, e = c > khz ? c - khz : khz - c;
                if (e < lowest || (e == lowest && m < best_m))
                    lowest = e, best = c, best_m = static_cast<uint8_t>(m), pre = static_cast<uint8_t>(m), fb = static_cast<uint8_t>(n), post = static_cast<uint8_t>(p);
            }
        }
    }
    return static_cast<uint32_t>(best);
}

// Bytes of a screen row: Permedia 2 rows need partial products for the 3D engine, Permedia 3 / R4 rows any 32 pixels
uint32_t screen_pitch(Chip chip, uint32_t w, uint32_t bpp) {
    const uint32_t px = is_pm3_chip(chip) ? (w + 31) & ~31u : glint::pp_width(w);
    return px ? px * (bpp / 8) : 0;
}

bool video_regs(Chip chip, uint32_t ref, const modes::ModeTiming& m, uint32_t depth, uint32_t pitch, VideoRegs& v) {
    const uint32_t bpp = depth_bpp(depth);
    if (is_pm3_chip(chip) && bpp == 24) return false; // its video unit has 8, 16 and 32 bits per pixel
    const uint32_t px = pitch / (bpp / 8);
    const uint32_t hs = m.hsync_start - m.hdisplay, hw = m.hsync_end - m.hsync_start, vs = m.vsync_start - m.vdisplay,
                   vw = m.vsync_end - m.vsync_start;
    auto sh = [&](uint32_t x) { return shift_bpp(chip, bpp, x); };
    const bool ph = m.flags & modes::kModePHSync, pv = m.flags & modes::kModePVSync;
    v = {};
    v.htotal = sh(m.htotal), v.hs_end = sh(hs + hw), v.hs_start = sh(hs), v.hb_end = sh(m.htotal - m.hdisplay);
    v.vb_end = m.vtotal - m.vdisplay;
    v.video_control = kVideoEnable | 1u << 3 | 1u << 5; // syncs active high here, the RAMDAC inverts them
    if (is_pm3_chip(chip)) {
        v.htotal -= 1, v.hg_end = v.hb_end, v.stride = sh(px);
        v.vtotal = m.vtotal - 1, v.vs_end = vs + vw - 1, v.vs_start = vs - 1;
        v.video_control |= (bpp == 8 ? 0u : bpp == 16 ? 1u : 2u) << 19;
        v.clock = chip == Chip::kR4 ? pm4_pll(m.clock, ref, v.pll[0], v.pll[1], v.pll[2])
                                    : pm3_pll(m.clock, ref, v.pll[0], v.pll[1], v.pll[2]);
    } else {
        v.stride = sh(px >> 1);
        // the RAMDAC takes 64 bits a clock, the horizontal timings halve
        if (chip == Chip::kPm2v || bpp > 8) v.video_control |= 1u << 16, v.htotal >>= 1, v.hs_end >>= 1, v.hs_start >>= 1, v.hb_end >>= 1;
        if (chip == Chip::kPm2v) {
            v.vtotal = m.vtotal - 1, v.vs_end = vs + vw, v.vs_start = vs, v.htotal -= 1, v.hs_start -= 1;
            v.clock = 2 * pm2v_pll(m.clock / 2, ref, v.pll[0], v.pll[1], v.pll[2]);
        } else {
            v.vtotal = m.vtotal - 1, v.vs_end = vs + vw - 1, v.vs_start = vs - 1, v.htotal -= 1;
            v.clock = tvp_pll(m.clock, ref, v.pll[0], v.pll[1], v.pll[2]);
            v.pll[2] |= 0x08;
        }
        v.hg_end = v.hb_end;
    }
    if (chip == Chip::kPm2) {
        v.mcr = 0x02 | (ph ? 0 : 0x04) | (pv ? 0 : 0x08);
        const uint8_t tc = kTvpCmrTrueColor | kTvpCmrRgb | kTvpCmrGraphics;
        // 8 bits go through the palette, loaded with the RGB 3:3:2 ramps
        v.cmr = bpp == 8 ? kTvpCmrRgb | kTvpCmrGraphics | kTvpCmrCi8
              : depth == 15 ? tc | kTvpCmr5551 : bpp == 16 ? tc | kTvpCmr565 : bpp == 24 ? tc | kTvpCmrPacked : tc | kTvpCmr8888;
    } else {
        v.sync = (ph ? kRdSyncHHigh : 0u) | (pv ? kRdSyncVHigh : 0u);
        v.misc = kRdMisc8BitDac | (bpp > 8 ? kRdMiscDirectColor : 0u);
        v.pixel_size = bpp == 8 ? 0 : bpp == 16 ? 1 : bpp == 24 ? 4 : 2;
        v.color_format = bpp == 8 ? 0x2e : depth == 15 ? 0x61 : bpp == 16 ? 0x70 : bpp == 24 ? 0x60 : 0x20;
    }
    return v.clock != 0;
}

void pm_read_edid(PmDev* d) {
    i2c::BitBang ddc;
    edid_ddc_init(ddc, &kDdcOps, d, "permedia DDC");
    gpu::Vec<uint8_t> raw;
    if (edid_read_all(ddc.ad, raw) && modes::edid_parse(raw.data(), raw.size(), d->edid) && d->edid.valid) {
        d->base.edid_data = d->edid.raw.data(), d->base.edid_len = d->edid.raw.size();
        if (d->io) usr::KlogLine(*d->io).s("[permedia] EDID with ").u(static_cast<uint32_t>(d->edid.modes.size())).s(" timings");
    }
    wr(d, kDdcData, kDdcDataOut | kDdcClkOut);
}

bool pm_hw_set_mode(FbDev* self, uint32_t w, uint32_t h, uint32_t depth) {
    PmDev* d = dev_of(self);
    if (!(self->depths & depth_bit(depth))) return false;
    const uint32_t bpp = depth_bpp(depth), pitch = screen_pitch(d->chip, w, bpp);
    modes::ModeTiming m;
    VideoRegs v;
    if (!pitch || uint64_t{pitch} * h > self->vram_bytes) return false;
    if (!modes::mode_pick(d->edid.valid ? &d->edid : nullptr, w, h, max_clock(d->chip), m)) return false;
    if (!video_regs(d->chip, d->ref_khz, m, depth, pitch, v)) return false;
    pm_wait_idle(self);
    while (pm_hw_scanout_pending(self)) sleep_1ms(d);

    const uint32_t chip_config = rd(d, glint::kChipConfig) & (is_pm3(d) ? 0xfffffffdu : 0xffffffddu);
    // big-endian hosts: byte swapped apertures of the Permedia 2v and 3 (X driver); the Permedia 2 bits are not known
    uint32_t aperture = 0;
    if (abi::is_big_endian() && d->chip == Chip::kPm2v) aperture = bpp == 16 ? 2 : bpp == 32 ? 1 : 0;
    wr(d, glint::kAperture0, aperture), wr(d, glint::kAperture1, aperture);
    if (is_pm3(d)) {
        uint32_t by = (bpp == 8 ? 0u : bpp == 16 ? 1u : 2u) << 5;
        if (abi::is_big_endian()) by |= bpp == 16 ? 1u : bpp == 32 ? 3u : 0u;
        wr(d, kPm3MemBypassWriteMask, ~0u), wr(d, kPm3ByAperture1Mode, by), wr(d, kPm3ByAperture2Mode, by);
        wr(d, glint::kFifoDiscon, 7);
    } else {
        wr(d, kFbWriteMask, ~0u), wr(d, kBypassWriteMask, ~0u), wr(d, glint::kFifoDiscon, 1);
        if (d->chip == Chip::kPm2) wr(d, kDacReadMask, 0xff);
    }
    wr(d, kVideoControl, v.video_control & ~kVideoEnable);
    wr(d, kHgEnd, v.hg_end), wr(d, kScreenBase, 0), wr(d, glint::kVClkCtl, rd(d, glint::kVClkCtl) & ~3u);
    wr(d, kScreenStride, v.stride), wr(d, kHTotal, v.htotal), wr(d, kHbEnd, v.hb_end), wr(d, kHsStart, v.hs_start);
    wr(d, kHsEnd, v.hs_end), wr(d, kVTotal, v.vtotal), wr(d, kVbEnd, v.vb_end), wr(d, kVsStart, v.vs_start);
    wr(d, kVsEnd, v.vs_end), wr(d, glint::kChipConfig, chip_config);
    if (d->chip == Chip::kPm2) {
        tvp_index(d, kTvpMcr, v.mcr), tvp_index(d, kTvpMdcr, 0), tvp_index(d, kTvpCmr, v.cmr);
        tvp_index(d, kTvpClockAM, v.pll[0]), tvp_index(d, kTvpClockAN, v.pll[1]), tvp_index(d, kTvpClockAP, v.pll[2]);
    } else {
        wr(d, kRdIndexControl, 0);
        rd_index(d, kRdSyncControl, v.sync), rd_index(d, kRdMiscControl, v.misc), rd_index(d, kRdDacControl, 0);
        rd_index(d, kRdPixelSize, v.pixel_size), rd_index(d, kRdColorFormat, v.color_format);
        const uint8_t clock_control = rd_index_read(d, kRdClockControl) & 0xfc;
        rd_index(d, kRdDClk0Pre, v.pll[0]), rd_index(d, kRdDClk0Feedback, v.pll[1]), rd_index(d, kRdDClk0Post, v.pll[2]);
        rd_index(d, kRdClockControl, clock_control | 3);
    }
    if (is_pm3(d)) wr(d, kFifoControl, 0x905);
    wr(d, kVideoControl, v.video_control);

    self->width = w, self->height = h, self->pitch = pitch, self->fb_bytes = size_t{pitch} * h;
    (void)self->set_depth(depth);
    self->vram_heap_start = 0;
    d->mode = m, d->scanout = 0, d->flip_pending = false, d->engine_dirty = true;
    load_palette(d);
    if (bpp != 24) {
        (void)fill(d, 0, pitch / (bpp / 8), bpp / 8, pipe::Rect{0, 0, w, h}, 0, ~0u);
        pm_wait_idle(self);
    } else {
        for (size_t i = 0; i < self->fb_bytes; ++i) d->vram[i] = 0;
    }
    if (d->io) usr::KlogLine(*d->io).s("[permedia] mode ").u(w).s("x").u(h).s(" depth ").u(depth).s(", clock ").u(v.clock).s(" kHz");
    return true;
}

// The engine loads ScreenBase at the next frame blank, after the work queued before it (Windows driver, Linux glint)
bool pm_hw_queue_scanout(FbDev* self, uint32_t off) {
    PmDev* d = dev_of(self);
    if (off % (1u << base_shift(d)) || off + self->fb_bytes > self->vram_bytes || self->hw_lost || !room(d, 2)) return false;
    reg(d, glint::kSuspendUntilFrameBlank, off >> base_shift(d));
    d->flip_batch = glint::ring_kick(d->ring);
    d->flip_pending = true, d->flip_seen = false, d->scanout = off;
    return true;
}

// Latched once its batch passed and two frame starts followed (LineCount restarts at the vertical blank)
bool pm_hw_scanout_pending(FbDev* self) {
    PmDev* d = dev_of(self);
    if (!d->flip_pending) return false;
    if (!glint::ring_poll(d->ring, d->flip_batch)) return true;
    const uint32_t line = rd(d, kLineCount);
    const uint64_t now = now_us(d);
    if (!d->flip_seen) d->flip_seen = true, d->flip_done_us = now, d->flip_starts = 0, d->flip_line = line;
    d->flip_starts += line < d->flip_line;
    d->flip_line = line;
    if (d->flip_starts >= 2 || (d->io && now - d->flip_done_us > 2 * frame_us(d))) d->flip_pending = false;
    return d->flip_pending;
}

bool pm_hw_set_scanout(FbDev* self, uint32_t off, bool vsync) {
    PmDev* d = dev_of(self);
    if (vsync && !(d->flip_pending && off == d->scanout) && !pm_hw_queue_scanout(self, off)) return false;
    while (pm_hw_scanout_pending(self)) sleep_1ms(d);
    if (vsync || off == d->scanout) return true;
    if (off % (1u << base_shift(d)) || off + self->fb_bytes > self->vram_bytes) return false;
    wr(d, kScreenBase, off >> base_shift(d));
    d->scanout = off;
    return true;
}

// 64 x 64 in two colours: black where the image is dark, white where it is light
bool pm_hw_cursor_set(FbDev* self, const uint32_t* argb, uint32_t hot_x, uint32_t hot_y) {
    PmDev* d = dev_of(self);
    if (!argb) return false;
    d->cursor_hot_x = hot_x < 64 ? hot_x : 0, d->cursor_hot_y = hot_y < 64 ? hot_y : 0;
    auto kind = [&](uint32_t x, uint32_t y) { return abi::cursor::classify_argb(argb[y * 64 + x]); };
    if (d->chip == Chip::kPm2) {
        // two planes of 512 bytes, leftmost pixel in bit 7: colour, then mask (X11 mode, pm2fb)
        wr(d, kDacWriteAddr, 0);
        for (uint32_t plane = 0; plane < 2; ++plane)
            for (uint32_t y = 0; y < 64; ++y)
                for (uint32_t x = 0; x < 64; x += 8) {
                    uint32_t bits = 0;
                    for (uint32_t i = 0; i < 8; ++i) {
                        const uint8_t k = kind(x + i, y);
                        bits |= uint32_t{plane ? k != 0 : k == 2} << (7 - i);
                    }
                    wr(d, kDacCursorData, bits);
                }
        // cursor colours 0 and 1 from address 1, 0 is the overscan colour
        wr(d, kDacCursorColorAddr, 1);
        for (uint32_t i = 0; i < 6; ++i) wr(d, kDacCursorColorData, i < 3 ? 0 : 0xff);
    } else {
        // four pixels a byte, first pixel in the low bits: colour bit 2p, mask bit 2p + 1 (pm2fb, pm3fb)
        for (uint32_t i = 0; i < 1024; ++i) {
            uint32_t bits = 0;
            for (uint32_t p = 0; p < 4; ++p) {
                const uint8_t k = kind((i * 4 + p) % 64, i * 4 / 64);
                bits |= uint32_t{k == 2} << (2 * p) | uint32_t{k != 0} << (2 * p + 1);
            }
            rd_index(d, kRdCursorPattern + i, static_cast<uint8_t>(bits));
        }
        // Permedia 2v: background, foreground from entry 0; Permedia 3: foreground, background from entry 39 (X driver)
        const uint32_t fg = is_pm3(d) ? 39 : 3, bg = is_pm3(d) ? 42 : 0;
        for (uint32_t i = 0; i < 3; ++i) rd_index(d, kRdCursorPalette + fg + i, 0xff), rd_index(d, kRdCursorPalette + bg + i, 0);
        rd_index(d, kRdCursorHotX, static_cast<uint8_t>(d->cursor_hot_x)), rd_index(d, kRdCursorHotY, static_cast<uint8_t>(d->cursor_hot_y));
    }
    d->cursor_loaded = true;
    return true;
}

bool pm_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    PmDev* d = dev_of(self);
    if (!d->cursor_loaded) return false;
    if (d->chip == Chip::kPm2) {
        // the TVP4020 position is the bottom right corner: +64 (X driver; pm2fb takes +63, needs hw test)
        int32_t px = x + 64 - static_cast<int32_t>(d->cursor_hot_x), py = y + 64 - static_cast<int32_t>(d->cursor_hot_y);
        px = px < 0 ? 0 : px, py = py < 0 ? 0 : py;
        wr(d, kDacCursorXLsb, px & 0xff), wr(d, kDacCursorXMsb, px >> 8 & 7);
        wr(d, kDacCursorYLsb, py & 0xff), wr(d, kDacCursorYMsb, py >> 8 & 7);
        tvp_index(d, kTvpCursorControl, visible ? 0x43 : 0x40);
        return true;
    }
    // the RD RAMDAC position is that of the hot spot (pm3fb)
    const int32_t px = x < 0 ? 0 : x, py = y < 0 ? 0 : y;
    rd_index(d, kRdCursorXLow, px & 0xff), rd_index(d, kRdCursorXHigh, px >> 8 & 0xf);
    rd_index(d, kRdCursorYLow, py & 0xff), rd_index(d, kRdCursorYHigh, py >> 8 & 0xf);
    rd_index(d, kRdCursorMode, static_cast<uint8_t>(kRdCursorTypeX | (visible ? kRdCursorEnable : 0u)));
    return true;
}

} // namespace fb::pm
