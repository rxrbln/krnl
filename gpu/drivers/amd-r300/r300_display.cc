// amd-r300: r300_display
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "r300_internal.h"

namespace fb::r300 {


bool r300_ddc_get_sda(void* ctx) {
    auto* d = static_cast<R300Dev*>(ctx);
    if (d->is_r500) {
        return (r32(d, kRegDcGpioDdc1Y) & (1u << 8)) != 0u;
    }
    return (r32(d, kRegGpioVgaDdc) & (1u << 8)) != 0u;
}

bool r300_ddc_get_scl(void* ctx) {
    auto* d = static_cast<R300Dev*>(ctx);
    if (d->is_r500) {
        return (r32(d, kRegDcGpioDdc1Y) & (1u << 0)) != 0u;
    }
    return (r32(d, kRegGpioVgaDdc) & (1u << 9)) != 0u;
}

bool r300_probe_edid(R300Dev* d) {
    i2c::BitBang ddc;
    edid_ddc_init(ddc, &kR300DdcOps, d, d->is_r500 ? "avivo DDC1" : "r300 DDC");
    return edid_read(ddc.ad, &d->edid);
}

void r300_set_legacy_pll(R300Dev* d, uint32_t dotclk_khz) {
    // 27.00 MHz XTAL: pclk = (27000 * fb_div) / (ref_div * post_div)
    static constexpr uint32_t kPostDivs[]  = {1u, 2u, 4u, 8u, 3u, 6u, 12u};
    static constexpr uint32_t kPostCodes[] = {0u, 1u, 2u, 3u, 4u, 6u, 7u};
    const uint32_t ref_div = 12u;
    uint32_t best_fb = 116u, best_code = 2u, best_err = 0xFFFFFFFFu;
    for (size_t i = 0; i < sizeof(kPostDivs) / sizeof(kPostDivs[0]); ++i) {
        const uint32_t vco = dotclk_khz * kPostDivs[i];
        if (vco < 200000u || vco > 500000u) continue;
        const uint32_t fb = (vco * ref_div + 13500u) / 27000u;
        if (fb < 4u || fb > 511u) continue;
        const uint32_t clk = (27000u * fb) / (ref_div * kPostDivs[i]);
        const uint32_t err = (clk > dotclk_khz) ? (clk - dotclk_khz) : (dotclk_khz - clk);
        if (err < best_err) {
            best_err  = err;
            best_fb   = fb;
            best_code = kPostCodes[i];
        }
    }

    w_pll(d, kPllVclkEcpCntl, r_pll(d, kPllVclkEcpCntl) & ~3u);
    w_pll(d, kPllPpllCntl, r_pll(d, kPllPpllCntl) | kPpllReset | kPpllAtomicUpdateEn | kPpllVgaAtomicUpdateEn);
    w_pll(d, kPllPpllRefDiv, (r_pll(d, kPllPpllRefDiv) & ~0x3FFu) | (ref_div & 0x3FFu));
    w_pll(d, kPllPpllDiv3, (best_fb & 0x7FFu) | ((best_code & 0x7u) << 16));
    w_pll(d, kPllHTotalCntl, 0u);
    w32(d, kRegClockCntlIndex, (r32(d, kRegClockCntlIndex) & ~0x300u) | kPllDivSel3);
    w_pll(d, kPllPpllCntl, r_pll(d, kPllPpllCntl) & ~(kPpllReset | kPpllSleep));
    spin_delay(20000u);
    w_pll(d, kPllVclkEcpCntl, (r_pll(d, kPllVclkEcpCntl) & ~3u) | 3u);
}

// --- AVIVO P1PLL (R500) ---
void r500_set_avivo_pll(R300Dev* d, uint32_t dotclk_khz) {
    uint32_t best_ref = 2u, best_fb = 60u, best_post = 12u, best_err = 0xFFFFFFFFu;
    for (uint32_t ref = 2u; ref <= 16u; ++ref) {
        for (uint32_t post = 2u; post <= 32u; ++post) {
            const uint32_t vco = dotclk_khz * post;
            if (vco < 600000u || vco > 1200000u) continue;
            const uint32_t fb = (vco * ref + 13500u) / 27000u;
            if (fb < 16u || fb > 255u) continue;
            const uint32_t clk = (27000u * fb) / (ref * post);
            const uint32_t err = (clk > dotclk_khz) ? (clk - dotclk_khz) : (dotclk_khz - clk);
            if (err < best_err) {
                best_err  = err;
                best_ref  = ref;
                best_fb   = fb;
                best_post = post;
            }
        }
    }
    w32(d, kRegP1PllRefDiv, best_ref);
    w32(d, kRegP1PllFbDiv, best_fb << 16);
    w32(d, kRegP1PllPostDiv, best_post);
    w32(d, kRegP1PllCntl, r32(d, kRegP1PllCntl) | 1u);
    spin_delay(10000u);
}

// --- KMS Modesetting & Scanout ---
bool r300_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp) {
    if (bpp != 32u) return false;
    auto* d = reinterpret_cast<R300Dev*>(self);
    const VesaModeTiming* m = find_vesa_mode(width, height);
    if (!m) return false;

    const uint32_t pitch_align = d->is_r500 ? 64u : 16u;
    const uint32_t pitch_px = (width + pitch_align - 1u) & ~(pitch_align - 1u);
    const uint32_t pitch_bytes = pitch_px * 4u;
    const size_t fb_bytes = static_cast<size_t>(pitch_bytes) * height;
    if (fb_bytes > d->base.vram_bytes) return false;

    r300_hw_wait_idle(self);

    if (d->is_r500) {
        // AVIVO D1CRTC / D1GRPH modesetting
        w32(d, kRegD1VgaControl, 0u);
        w32(d, kRegVgaRenderControl, 0u);
        w32(d, kRegD1CrtcUpdateLock, 1u);
        w32(d, kRegD1CrtcControl, 0u);
        spin_delay(5000u);

        r500_set_avivo_pll(d, m->dotclk_khz);

        const uint32_t h_blank_start = m->h_total - m->h_sync_start + m->w;
        const uint32_t h_blank_end   = m->h_total - m->h_sync_start;
        const uint32_t v_blank_start = m->v_total - m->v_sync_start + m->h;
        const uint32_t v_blank_end   = m->v_total - m->v_sync_start;

        w32(d, kRegD1CrtcHTotal, m->h_total - 1u);
        w32(d, kRegD1CrtcHBlankStartEnd, (h_blank_end << 16) | (h_blank_start & 0xFFFFu));
        w32(d, kRegD1CrtcHSyncA, (m->h_sync_end - m->h_sync_start) << 16);
        w32(d, kRegD1CrtcHSyncACntl, m->hsync_pos ? 0u : 1u);

        w32(d, kRegD1CrtcVTotal, m->v_total - 1u);
        w32(d, kRegD1CrtcVBlankStartEnd, (v_blank_end << 16) | (v_blank_start & 0xFFFFu));
        w32(d, kRegD1CrtcVSyncA, (m->v_sync_end - m->v_sync_start) << 16);
        w32(d, kRegD1CrtcVSyncACntl, m->vsync_pos ? 0u : 1u);
        w32(d, kRegD1CrtcInterlaceCntl, 0u);
        w32(d, kRegD1CrtcBlankControl, 0u);

        const uint32_t fb_mc = d->mc_fb_base & 0xFFFFFF00u;
        w32(d, kRegD1GrphEnable, 1u);
        w32(d, kRegD1GrphControl, (2u << 0) | (0u << 8)); // 32bpp ARGB8888 linear
        w32(d, kRegD1GrphPrimaryAddr, fb_mc);
        w32(d, kRegD1GrphSecondaryAddr, fb_mc);
        w32(d, kRegD1GrphPitch, pitch_px);
        w32(d, kRegD1GrphSurfOffX, 0u);
        w32(d, kRegD1GrphSurfOffY, 0u);
        w32(d, kRegD1GrphXStart, 0u);
        w32(d, kRegD1GrphYStart, 0u);
        w32(d, kRegD1GrphXEnd, width);
        w32(d, kRegD1GrphYEnd, height);

        w32(d, kRegD1ModeDesktopSize, (width << 16) | height);
        w32(d, kRegD1ModeViewportStart, 0u);
        w32(d, kRegD1ModeViewportSize, (width << 16) | height);

        w32(d, kRegD1CrtcControl, 1u);
        w32(d, kRegD1CrtcUpdateLock, 0u);
    } else {
        // Legacy CRTC1 modesetting (R300 / R400)
        w32(d, kRegCrtcExtCntl, kCrtcVgaAtiLinear | kCrtcXcrtCntEn | (1u << 8));

        const uint32_t h_sync_wid = m->h_sync_end - m->h_sync_start;
        const uint32_t v_sync_wid = m->v_sync_end - m->v_sync_start;
        const uint32_t h_pol = m->hsync_pos ? 0u : 1u;
        const uint32_t v_pol = m->vsync_pos ? 0u : 1u;

        w32(d, kRegCrtcHTotalDisp, (((m->w / 8u) - 1u) << 16) | ((m->h_total / 8u) - 1u));
        w32(d, kRegCrtcHSyncStrtWid, (h_pol << 23) | (((h_sync_wid / 8u) & 0x3Fu) << 16) |
                                     ((m->h_sync_start - 1u) & 0x1FFFu));
        w32(d, kRegCrtcVTotalDisp, ((m->h - 1u) << 16) | (m->v_total - 1u));
        w32(d, kRegCrtcVSyncStrtWid, (v_pol << 23) | ((v_sync_wid & 0x1Fu) << 16) |
                                     ((m->v_sync_start - 1u) & 0x0FFFu));
        w32(d, kRegOvrClr, 0u);
        w32(d, kRegOvrWidLeftRight, 0u);
        w32(d, kRegOvrWidTopBottom, 0u);
        w32(d, kRegDisplayBaseAddr, d->mc_fb_base);
        w32(d, kRegCrtcOffset, 0u);
        w32(d, kRegCrtcOffsetCntl, 0u);
        const uint32_t pitch_chars = pitch_px / 8u;
        w32(d, kRegCrtcPitch, (pitch_chars << 16) | pitch_chars);

#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
        w32(d, kRegSurfaceCntl, 1u << 21);
#else
        w32(d, kRegSurfaceCntl, 0u);
#endif

        r300_set_legacy_pll(d, m->dotclk_khz);

        w32(d, kRegDacCntl, kDac8BitEn | kDacVgaAdrEn | kDacMaskAll);
        w32(d, kRegPaletteIndex, 0u);
        for (uint32_t i = 0; i < 256u; ++i) {
            w32(d, kRegPaletteData, (i << 16) | (i << 8) | i);
        }

        uint32_t gen = kCrtcPixWidth32 | kCrtcExtDispEn | kCrtcEn | kCrtcCurModeArgb;
        if (d->cur_visible) gen |= kCrtcCurEn;
        w32(d, kRegCrtcGenCntl, gen);
        w32(d, kRegCrtcExtCntl, kCrtcVgaAtiLinear | kCrtcXcrtCntEn | kCrtcCrtOn);
    }

    d->base.width       = width;
    d->base.height      = height;
    d->base.pitch       = pitch_bytes;
    d->base.bpp         = 32u;
    d->base.fb_bytes    = fb_bytes;
    d->scanout_vram_off = 0u;
    r300_invalidate_cache(d);
    r300_init_2d(d);
    return true;
}

bool r300_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (vram_off >= d->base.vram_bytes) return false;
    r300_sync_3d_to_2d(d);
    if (d->cp_enabled && d->cp_pending > 0u) {
        (void)r300_cp_flush(d);
    }

    if (d->is_r500) {
        const uint32_t surf_mc = (d->mc_fb_base + vram_off) & 0xFFFFFF00u;
        w32(d, kRegD1GrphFlipControl, vsync ? 0u : 1u);
        w32(d, kRegD1GrphUpdate, 1u << 16);
        w32(d, kRegD1GrphPrimaryAddr, surf_mc);
        w32(d, kRegD1GrphSecondaryAddr, surf_mc);
        w32(d, kRegD1GrphUpdate, 0u);
        if (vsync) {
            for (uint32_t i = 0; i < 200000u; ++i) {
                if ((r32(d, kRegD1GrphUpdate) & (1u << 8)) == 0u) break;
                asm volatile("" ::: "memory");
            }
        }
    } else {
        if (vsync) {
            const uint32_t vact = d->base.height ? d->base.height : 768u;
            auto in_vblank = [&]() -> bool {
                if ((r32(d, kRegCrtcStatus) & 1u) != 0u) return true;
                const uint32_t cur_line = (r32(d, kRegCrtcVlineCrnt) >> 16) & 0x7FFu;
                return cur_line >= vact;
            };
            for (uint32_t i = 0; i < 400000u && in_vblank(); ++i) {}
            for (uint32_t i = 0; i < 400000u && !in_vblank(); ++i) {}
        }
        w32(d, kRegCrtcOffsetCntl, 0u);
        w32(d, kRegCrtcOffset, vram_off & ~0x3Fu);
    }
    d->scanout_vram_off = vram_off;
    return true;
}

// --- 64x64 ARGB8888 Hardware Mouse Cursor ---
bool r300_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (d->cursor_va == 0) return false;
    auto* dst = reinterpret_cast<volatile uint32_t*>(d->cursor_va);
    if (argb64x64) {
        for (uint32_t i = 0; i < 64u * 64u; ++i) {
            dst[i] = abi::cpu_to_le32(argb64x64[i]);
        }
    } else {
        for (uint32_t i = 0; i < 64u * 64u; ++i) dst[i] = 0u;
    }
    r300_mb();

    d->cur_hot_x = hot_x & 63u;
    d->cur_hot_y = hot_y & 63u;
    d->cur_ready = true;

    if (d->is_r500) {
        const uint32_t cur_mc = (d->mc_fb_base + d->cursor_vram_off) & 0xFFFFFF00u;
        w32(d, kRegD1CurUpdate, 1u << 16);
        w32(d, kRegD1CurSurfaceAddr, cur_mc);
        w32(d, kRegD1CurSize, (63u << 16) | 63u);
        w32(d, kRegD1CurHotSpot, (d->cur_hot_x << 16) | d->cur_hot_y);
        w32(d, kRegD1CurControl, (d->cur_visible ? 1u : 0u) | (2u << 8)); // 24bpp + alpha premult
        w32(d, kRegD1CurUpdate, 0u);
    } else {
        w32(d, kRegCurOffset, d->cursor_vram_off & ~0x3Fu);
        uint32_t gen = (r32(d, kRegCrtcGenCntl) & ~kCrtcCurModeMask) | kCrtcCurModeArgb;
        w32(d, kRegCrtcGenCntl, gen);
    }
    return true;
}

bool r300_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (!d->cur_ready) return false;
    d->cur_x = x;
    d->cur_y = y;
    d->cur_visible = visible;

    if (d->is_r500) {
        const uint32_t cx = (x < 0) ? 0u : static_cast<uint32_t>(x);
        const uint32_t cy = (y < 0) ? 0u : static_cast<uint32_t>(y);
        w32(d, kRegD1CurUpdate, 1u << 16);
        w32(d, kRegD1CurPosition, ((cx & 0xFFFFu) << 16) | (cy & 0xFFFFu));
        w32(d, kRegD1CurControl, (visible ? 1u : 0u) | (2u << 8));
        w32(d, kRegD1CurUpdate, 0u);
    } else {
        int32_t px = x - static_cast<int32_t>(d->cur_hot_x);
        int32_t py = y - static_cast<int32_t>(d->cur_hot_y);
        uint32_t ox = 0u, oy = 0u;
        if (px < 0) { ox = static_cast<uint32_t>((-px < 64) ? -px : 63); px = 0; }
        if (py < 0) { oy = static_cast<uint32_t>((-py < 64) ? -py : 63); py = 0; }

        const uint32_t off = d->cursor_vram_off & ~0x3Fu;
        w32(d, kRegCurOffset, off | (1u << 31));
        w32(d, kRegCurHorzVertOff, (ox << 16) | oy);
        w32(d, kRegCurHorzVertPosn, (static_cast<uint32_t>(px) << 16) | static_cast<uint32_t>(py));
        w32(d, kRegCurOffset, off);

        uint32_t gen = (r32(d, kRegCrtcGenCntl) & ~kCrtcCurModeMask) | kCrtcCurModeArgb;
        if (visible) gen |= kCrtcCurEn;
        else gen &= ~kCrtcCurEn;
        w32(d, kRegCrtcGenCntl, gen);
    }
    return true;
}

} // namespace fb::r300
