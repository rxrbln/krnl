// intel-i965: display modeset, scanout, cursor, and 2D color fill (Gen4 / Gen4.5 / Gen5 Ironlake)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "i965_internal.h"
#include "drivers/intel-common/display_i915.h"

namespace fb::i965 {

namespace {

void ilk_ensure_pch_panel_power(const I965Dev* d, bool wait_on) {
    uint32_t ctl = r32(d, kRegPchPpControl);
    if ((ctl & kPpControlPowerOn) == 0u) {
        w32(d, kRegPchPpControl, (ctl & 0x0000FFFFu) | kPpControlUnlock | kPpControlPowerOn);
        mmio_flush(d);
    }
    if (wait_on) {
        for (uint32_t i = 0; i < 100000u; ++i) {
            if ((r32(d, kRegPchPpStatus) & kPpStatusOn) != 0u) break;
            asm volatile("" ::: "memory");
        }
    }
}

void ilk_program_linear_palette(const I965Dev* d) {
    for (uint32_t i = 0; i < 256u; ++i) {
        w32(d, kRegIlkPaletteA + static_cast<uintptr_t>(i) * 4u, (i << 16) | (i << 8) | i);
    }
}

void ilk_wait_vblank(const I965Dev* d, uint32_t active_h) {
    const uint32_t start = r32(d, kRegPipeADsl) & 0x1FFFu;
    for (uint32_t i = 0; i < 200000u; ++i) {
        const uint32_t cur = r32(d, kRegPipeADsl) & 0x1FFFu;
        if (cur >= active_h || cur < start) break;
        asm volatile("" ::: "memory");
    }
}

bool ilk_hw_set_mode(I965Dev* d, const VesaModeTiming* m, uint32_t width, uint32_t height, uint32_t pitch, size_t fb_bytes) {
    const uint32_t orig_lvds  = r32(d, kRegPchLvds);
    const uint32_t orig_hdmib = r32(d, kRegPchHdmiB);
    const uint32_t orig_hdmic = r32(d, kRegPchHdmiC);
    const uint32_t orig_hdmid = r32(d, kRegPchHdmiD);
    const bool lvds_on  = d->lvds_active || ((orig_lvds & (kLvdsPortEn | kLvdsDetected)) != 0u);
    const bool hdmib_on = d->hdmi_b_active || ((orig_hdmib & (kSdvoEnable | kSdvoDetected)) != 0u);
    const bool hdmic_on = d->hdmi_c_active || ((orig_hdmic & (kSdvoEnable | kSdvoDetected)) != 0u);
    const bool hdmid_on = d->hdmi_d_active || ((orig_hdmid & (kSdvoEnable | kSdvoDetected)) != 0u);
    if (lvds_on)  d->lvds_active   = true;
    if (hdmib_on) d->hdmi_b_active = true;
    if (hdmic_on) d->hdmi_c_active = true;
    if (hdmid_on) d->hdmi_d_active = true;

    uint32_t fp = 0, dpll = 0;
    if (!i965_calc_dpll(I965Gen::kGen5, m->dotclk_khz, lvds_on, &fp, &dpll)) return false;

    // Keep PCH LVDS panel power sequencer enabled so laptop panels stay lit across modeset.
    if (lvds_on) ilk_ensure_pch_panel_power(d, false);

    // 1. Disable CPU VGA, primary plane, Pipe A, FDI TX/RX, and PCH Transcoder A.
    w32(d, kRegCpuVgaCntrl, kVgaDispDisable);
    w32(d, kRegDspACntr, 0u);
    w32(d, kRegDspASurf, 0u);
    w32(d, kRegPipeAConf, 0u);
    w32(d, kRegFdiTxACtl, r32(d, kRegFdiTxACtl) & ~kFdiEnable);
    w32(d, kRegFdiRxACtl, r32(d, kRegFdiRxACtl) & ~kFdiEnable);
    w32(d, kRegTransAConf, 0u);
    mmio_flush(d);
    spin_delay(20000u);

    // 2. Enable PCH non-spread reference clock and program PCH DPLL A.
    w32(d, kRegPchDrefCtl, kDrefCpuNonspread | kDrefNonspreadOn);
    w32(d, kRegPchFpa0, fp);
    w32(d, kRegPchFpa1, fp);
    w32(d, kRegPchDpllA, dpll);
    mmio_flush(d);
    spin_delay(40000u);

    // 3. Program CPU Pipe A timings and FDI M/N (270 MHz link clock, 24 bpp, 5% spread margin).
    constexpr uint32_t kFdiLinkKhz = 270000u;
    uint32_t fdi_lanes = static_cast<uint32_t>((uint64_t{m->dotclk_khz} * 24u * 21u / 20u + kFdiLinkKhz * 8u - 1u) /
                                               (kFdiLinkKhz * 8u));
    if (fdi_lanes < 1u) fdi_lanes = 1u;
    if (fdi_lanes > 4u) fdi_lanes = 4u;
    constexpr uint32_t kFdiN = 0x800000u;
    const uint32_t data_m = static_cast<uint32_t>((uint64_t{m->dotclk_khz} * 3u * kFdiN) / (uint64_t{fdi_lanes} * kFdiLinkKhz));
    const uint32_t link_m = static_cast<uint32_t>((uint64_t{m->dotclk_khz} * kFdiN) / kFdiLinkKhz);

    const uint32_t htotal = ((m->h_total - 1u) << 16) | (m->w - 1u);
    const uint32_t hblank = ((m->h_total - 1u) << 16) | (m->w - 1u);
    const uint32_t hsync  = ((m->h_sync_end - 1u) << 16) | (m->h_sync_start - 1u);
    const uint32_t vtotal = ((m->v_total - 1u) << 16) | (m->h - 1u);
    const uint32_t vblank = ((m->v_total - 1u) << 16) | (m->h - 1u);
    const uint32_t vsync  = ((m->v_sync_end - 1u) << 16) | (m->v_sync_start - 1u);

    w32(d, kRegHTotalA,    htotal);
    w32(d, kRegHBlankA,    hblank);
    w32(d, kRegHSyncA,     hsync);
    w32(d, kRegVTotalA,    vtotal);
    w32(d, kRegVBlankA,    vblank);
    w32(d, kRegVSyncA,     vsync);
    w32(d, kRegPipeASrc,   ((m->w - 1u) << 16) | (m->h - 1u));
    w32(d, kRegPipeADataM1, (63u << 25) | (data_m & 0x00FFFFFFu)); // TU=64
    w32(d, kRegPipeADataN1, kFdiN);
    w32(d, kRegPipeALinkM1, link_m & 0x00FFFFFFu);
    w32(d, kRegPipeALinkN1, kFdiN);

    // 4. Program PCH Transcoder A timings and FDI TU size.
    w32(d, kRegTransHTotalA, htotal);
    w32(d, kRegTransHBlankA, hblank);
    w32(d, kRegTransHSyncA,  hsync);
    w32(d, kRegTransVTotalA, vtotal);
    w32(d, kRegTransVBlankA, vblank);
    w32(d, kRegTransVSyncA,  vsync);
    w32(d, kRegFdiRxATuSize1, 63u << 25);

    ilk_program_linear_palette(d);

    // 5. Enable FDI PLLs, CPU Pipe A, FDI TX/RX link, and PCH Transcoder A.
    const uint32_t lane_bits = (fdi_lanes - 1u) << 19;
    w32(d, kRegFdiRxAMisc, 0x00200090u); // TP1->TP2 48 clocks, FDI delay 0x90
    w32(d, kRegFdiRxACtl, lane_bits | kFdiRxPllEn | kFdiPcdclkEn | kFdiRxEnhanced);
    w32(d, kRegFdiTxACtl, lane_bits | kFdiTxPllEn | kFdiTxEnhanced);
    mmio_flush(d);
    spin_delay(20000u);

    w32(d, kRegPipeAConf, kPipeConfEnable);
    w32(d, kRegFdiRxACtl, lane_bits | kFdiEnable | kFdiRxPllEn | kFdiPcdclkEn | kFdiRxEnhanced);
    w32(d, kRegFdiTxACtl, lane_bits | kFdiEnable | kFdiTxPllEn | kFdiTxEnhanced);
    mmio_flush(d);
    spin_delay(20000u);

    w32(d, kRegTransAConf, kPipeConfEnable);
    mmio_flush(d);

    // 6. Enable PCH analog CRT and any detected PCH LVDS / HDMI ports routed to Transcoder A.
    uint32_t adpa = kAdpaDacEnable;
    if (m->hsync_pos) adpa |= kAdpaHsyncHigh;
    if (m->vsync_pos) adpa |= kAdpaVsyncHigh;
    w32(d, kRegPchAdpa, adpa);

    if (lvds_on) {
        w32(d, kRegPchLvds, (orig_lvds & ~kLvdsPipeSelMask) | kLvdsPortEn);
        ilk_ensure_pch_panel_power(d, true);
    }
    const auto enable_hdmi = [&](uintptr_t reg, uint32_t orig) {
        uint32_t v = (orig & ~(kSdvoPipeSelMask | kSdvoHsyncHigh | kSdvoVsyncHigh)) | kSdvoEnable;
        if (m->hsync_pos) v |= kSdvoHsyncHigh;
        if (m->vsync_pos) v |= kSdvoVsyncHigh;
        w32(d, reg, v);
    };
    if (hdmib_on) enable_hdmi(kRegPchHdmiB, orig_hdmib);
    if (hdmic_on) enable_hdmi(kRegPchHdmiC, orig_hdmic);
    if (hdmid_on) enable_hdmi(kRegPchHdmiD, orig_hdmid);

    // 7. Enable CPU Primary Plane A.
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
    return true;
}

} // namespace

bool i965_probe_edid_gpio(const I965Dev* d, uintptr_t gpio_reg, EdidModeInfo* out) {
    return intel_disp::probe_edid_gpio(d->mmio, gpio_reg, out);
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

    const uint32_t pitch = ((width * 4u) + 63u) & ~63u;
    const size_t fb_bytes = static_cast<size_t>(pitch) * height;
    if (fb_bytes > d->base.vram_bytes) return false;

    if (i965_is_gen5(d->gen)) {
        return ilk_hw_set_mode(d, m, width, height, pitch, fb_bytes);
    }

    // Gen4 / Gen4.5 integrated GMCH modeset: detect active LVDS and SDVO outputs before touching Pipe A.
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

    // Keep LVDS panel power sequencing enabled across modeset so laptop panels are not blanked.
    if (lvds_on) intel_disp::ensure_lvds_panel_power(d->mmio, false);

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

    intel_disp::program_linear_palette(d->mmio, intel_disp::Pipe::kA);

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
        intel_disp::ensure_lvds_panel_power(d->mmio, true);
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
    return true;
}

bool i965_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (vram_off >= d->base.vram_bytes) return false;
    if (vsync) {
        if (i965_is_gen5(d->gen)) {
            ilk_wait_vblank(d, d->base.height > 0u ? d->base.height : 768u);
        } else {
            intel_disp::wait_vblank(d->mmio, intel_disp::Pipe::kA);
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

    if (i965_gtt_cursor(d->gen)) {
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
    const uint32_t pos = intel_disp::encode_cursor_pos(x, y, d->cur_hot_x, d->cur_hot_y);
    const uint32_t base = i965_gtt_cursor(d->gen) ? d->cursor_gtt_off : (d->dma_pa + kCursorDmaOff);
    intel_disp::set_cursor_hw(d->mmio, intel_disp::Pipe::kA, true, base, pos);
    mmio_flush(d);
    return true;
}

// --- Hardware 2D Blitter (XY_COLOR_BLT) ---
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
    return true;
}

} // namespace fb::i965
