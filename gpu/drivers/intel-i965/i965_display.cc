// intel-i965: i965_display
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "i965_internal.h"

namespace fb::i965 {


void i965_gpio_set_lines(void* ctx, bool sda_hi, bool scl_hi) {
    const auto* c = reinterpret_cast<const I965GpioI2cCtx*>(ctx);
    // Open-drain bit-bang: release high = input (DIR_OUT=0), drive low = output 0 (DIR_OUT=1, VAL_OUT=0).
    uint32_t v = kGpioClkDirMask | kGpioClkValMask | kGpioDataDirMask | kGpioDataValMask;
    if (!scl_hi) v |= kGpioClkDirOut;
    if (!sda_hi) v |= kGpioDataDirOut;
    w32(c->dev, c->reg, v);
    (void)r32(c->dev, c->reg);
}

bool i965_gpio_get_sda(void* ctx) {
    const auto* c = reinterpret_cast<const I965GpioI2cCtx*>(ctx);
    return (r32(c->dev, c->reg) & kGpioDataValIn) != 0u;
}

bool i965_gpio_get_scl(void* ctx) {
    const auto* c = reinterpret_cast<const I965GpioI2cCtx*>(ctx);
    return (r32(c->dev, c->reg) & kGpioClkValIn) != 0u;
}

bool i965_probe_edid_gpio(const I965Dev* d, uintptr_t gpio_reg, EdidModeInfo* out) {
    I965GpioI2cCtx ctx{d, gpio_reg};
    i2c::BitBang ddc;
    edid_ddc_init(ddc, &kI965GpioI2cOps, &ctx, "i965 GPIO DDC");
    return edid_read(ddc.ad, out);
}

// --- Dynamic GTT PTE Inspection & Mapping Helpers ---
[[maybe_unused]] bool i965_gtt_map_page(I965Dev* d, uint32_t page_idx, uint64_t phys_addr, bool valid) {
    if (!d || d->gtt_va == 0 || page_idx >= d->gtt_max_entries) return false;
    uint32_t pte = static_cast<uint32_t>(phys_addr & 0xFFFFF000ULL) |
                   static_cast<uint32_t>((phys_addr >> 28) & 0xFF0ULL);
    if (valid) pte |= kGttPteValid;
    mmio_w32(d->gtt_va, static_cast<uintptr_t>(page_idx) * 4u, pte);
    (void)mmio_r32(d->gtt_va, static_cast<uintptr_t>(page_idx) * 4u);
    asm volatile("" ::: "memory");
    return true;
}

bool i965_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (bpp != 32u) return false;

    const VesaModeTiming* m = find_vesa_mode(width, height);
    if (!m) return false;

    // Detect active LVDS laptop panel and SDVO/HDMI/DVI outputs before touching Pipe A.
    const uint32_t orig_lvds  = r32(d, kRegLvds);
    const uint32_t orig_sdvob = r32(d, kRegSdvob);
    const uint32_t orig_sdvoc = r32(d, kRegSdvoc);
    const bool lvds_on  = d->lvds_active || ((orig_lvds & kLvdsPortEn) != 0u);
    const bool sdvob_on = d->sdvob_active || ((orig_sdvob & (kSdvoEnable | kSdvoDetected)) != 0u);
    const bool sdvoc_on = d->sdvoc_active || ((orig_sdvoc & (kSdvoEnable | kSdvoDetected)) != 0u);
    if (lvds_on) d->lvds_active = true;
    if (sdvob_on) d->sdvob_active = true;
    if (sdvoc_on) d->sdvoc_active = true;

    uint32_t fp = 0, dpll = 0;
    if (!i965_calc_dpll(d->gen, m->dotclk_khz, lvds_on, &fp, &dpll)) return false;

    const uint32_t pitch = ((width * 4u) + 63u) & ~63u;
    const size_t fb_bytes = static_cast<size_t>(pitch) * height;
    if (fb_bytes > d->base.vram_bytes) return false;

    // Keep LVDS panel power sequencing enabled across modeset so laptop panels are not blanked.
    if (lvds_on) {
        const uint32_t pp = r32(d, kRegPpControl);
        w32(d, kRegPpControl, (pp & 0x0000FFFFu) | kPpControlUnlock | kPpControlPowerOn);
    }

    w32(d, kRegVgaCntrl, kVgaDispDisable);
    w32(d, kRegDspACntr, 0u);
    w32(d, kRegDspASurf, 0u);
    w32(d, kRegPipeAConf, 0u);
    mmio_flush(d);
    spin_delay(20000u);

    w32(d, kRegFpa0, fp);
    w32(d, kRegFpa1, fp);
    w32(d, kRegDpllA, dpll);
    w32(d, kRegDpllAMd, 0u);
    mmio_flush(d);
    spin_delay(40000u);

    w32(d, kRegHTotalA,  ((m->h_total - 1u) << 16) | (m->w - 1u));
    w32(d, kRegHBlankA,  ((m->h_total - 1u) << 16) | (m->w - 1u));
    w32(d, kRegHSyncA,   ((m->h_sync_end - 1u) << 16) | (m->h_sync_start - 1u));
    w32(d, kRegVTotalA,  ((m->v_total - 1u) << 16) | (m->h - 1u));
    w32(d, kRegVBlankA,  ((m->v_total - 1u) << 16) | (m->h - 1u));
    w32(d, kRegVSyncA,   ((m->v_sync_end - 1u) << 16) | (m->v_sync_start - 1u));
    w32(d, kRegPipeASrc, ((m->w - 1u) << 16) | (m->h - 1u));

    for (uint32_t i = 0; i < 256u; ++i) {
        w32(d, kRegPaletteA + i * 4u, (i << 16) | (i << 8) | i);
    }

    w32(d, kRegPipeAConf, kPipeConfEnable);
    mmio_flush(d);
    spin_delay(20000u);

    uint32_t adpa = kAdpaDacEnable;
    if (m->hsync_pos) adpa |= kAdpaHsyncHigh;
    if (m->vsync_pos) adpa |= kAdpaVsyncHigh;
    w32(d, kRegAdpa, adpa);

    if (lvds_on) {
        // Route Pipe A to LVDS while preserving BIOS panel channel/dither settings.
        w32(d, kRegLvds, (orig_lvds & ~kLvdsPipeSelMask) | kLvdsPortEn);
        const uint32_t pp = r32(d, kRegPpControl);
        w32(d, kRegPpControl, (pp & 0x0000FFFFu) | kPpControlUnlock | kPpControlPowerOn);
        for (uint32_t i = 0; i < 40000u; ++i) {
            if ((r32(d, kRegPpStatus) & kPpStatusOn) != 0u) break;
        }
    }
    if (sdvob_on) {
        uint32_t sdvob = (orig_sdvob & ~(kSdvoPipeSelMask | kSdvoHsyncHigh | kSdvoVsyncHigh)) | kSdvoEnable;
        if (m->hsync_pos) sdvob |= kSdvoHsyncHigh;
        if (m->vsync_pos) sdvob |= kSdvoVsyncHigh;
        w32(d, kRegSdvob, sdvob);
    }
    if (sdvoc_on) {
        uint32_t sdvoc = (orig_sdvoc & ~(kSdvoPipeSelMask | kSdvoHsyncHigh | kSdvoVsyncHigh)) | kSdvoEnable;
        if (m->hsync_pos) sdvoc |= kSdvoHsyncHigh;
        if (m->vsync_pos) sdvoc |= kSdvoVsyncHigh;
        w32(d, kRegSdvoc, sdvoc);
    }

    w32(d, kRegDspALinOff, 0u);
    w32(d, kRegDspATileOf, 0u);
    w32(d, kRegDspAStride, pitch);
    w32(d, kRegDspACntr, kDspPlaneEnable | kDspPlaneBgrx888);
    w32(d, kRegDspASurf, 0u);
    mmio_flush(d);

    d->base.width    = width;
    d->base.height   = height;
    d->base.pitch    = pitch;
    d->base.bpp      = 32u;
    d->base.fb_bytes = fb_bytes;
    d->state_dirty   = true;
    return true;
}

bool i965_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (vram_off >= d->base.vram_bytes) return false;
    if (vsync) {
        w32(d, kRegPipeAStat, kPipeStatVblank);
        for (uint32_t i = 0; i < 200000u; ++i) {
            if ((r32(d, kRegPipeAStat) & kPipeStatVblank) != 0u) break;
        }
    }
    w32(d, kRegDspALinOff, 0u);
    w32(d, kRegDspASurf, vram_off & ~0xFFFu);
    mmio_flush(d);
    return true;
}

// --- Hardware 64x64 ARGB8888 Cursor ---
bool i965_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (!argb64x64) return false;
    d->cur_hot_x = hot_x;
    d->cur_hot_y = hot_y;

    if (d->gen == I965Gen::kGen45) {
        auto* dst = reinterpret_cast<volatile uint32_t*>(
            reinterpret_cast<uintptr_t>(d->base.pixels) + d->cursor_gtt_off);
        for (uint32_t i = 0; i < 64u * 64u; ++i) dst[i] = argb64x64[i];
        w32(d, kRegCurABase, d->cursor_gtt_off);
    } else if (d->dma_va != 0 && d->dma_pa != 0) {
        auto* dst = reinterpret_cast<volatile uint32_t*>(d->dma_va + kCursorDmaOff);
        for (uint32_t i = 0; i < 64u * 64u; ++i) dst[i] = argb64x64[i];
        w32(d, kRegCurABase, d->dma_pa + kCursorDmaOff);
    } else {
        return false;
    }
    if (d->cur_visible) w32(d, kRegCurACntr, kCurModeArgb64x64);
    mmio_flush(d);
    return true;
}

bool i965_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    d->cur_x = x;
    d->cur_y = y;
    d->cur_visible = visible;
    if (!visible) {
        w32(d, kRegCurACntr, 0u);
        mmio_flush(d);
        return true;
    }
    const int32_t px = x - static_cast<int32_t>(d->cur_hot_x);
    const int32_t py = y - static_cast<int32_t>(d->cur_hot_y);
    const uint32_t x_enc = (px < 0) ? ((1u << 15) | (static_cast<uint32_t>(-px) & 0x7FFFu))
                                    : (static_cast<uint32_t>(px) & 0x7FFFu);
    const uint32_t y_enc = (py < 0) ? ((1u << 15) | (static_cast<uint32_t>(-py) & 0x7FFFu))
                                    : (static_cast<uint32_t>(py) & 0x7FFFu);
    w32(d, kRegCurAPos, (y_enc << 16) | x_enc);
    w32(d, kRegCurACntr, kCurModeArgb64x64);
    w32(d, kRegCurABase, (d->gen == I965Gen::kGen45) ? d->cursor_gtt_off : (d->dma_pa + kCursorDmaOff));
    mmio_flush(d);
    return true;
}

// --- Hardware 2D Blitter (XY_COLOR_BLT / XY_SRC_COPY_BLT / XY_MONO_SRC_COPY_IMMEDIATE_BLT) ---
bool i965_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (!d->ring_ready || w == 0u || h == 0u || pitch_px == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes) return false;
    if (!i965_ring_wait_space(d, 6u)) return false;

    const uint32_t pitch_bytes = pitch_px * 4u;
    i965_ring_emit(d, kXyColorBlt | kBltWriteAlpha | kBltWriteRgb | 4u);
    i965_ring_emit(d, kBltDepth32 | (0xF0u << 16) | (pitch_bytes & 0xFFFFu));
    i965_ring_emit(d, ((y & 0xFFFFu) << 16) | (x & 0xFFFFu));
    i965_ring_emit(d, (((y + h) & 0xFFFFu) << 16) | ((x + w) & 0xFFFFu));
    i965_ring_emit(d, dst_vram_off);
    i965_ring_emit(d, rgb);
    i965_ring_commit(d);
    d->last_engine = 1u;
    return true;
}

} // namespace fb::i965
