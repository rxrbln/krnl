// ati-radeon: radeon_display
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "radeon_internal.h"

namespace fb::radeon {


void radeon_ddc_set(void* ctx, bool sda_hi, bool scl_hi) {
    // Active-low open-drain: EN=1 drives 0, EN=0 releases line high (pull-up).
    const auto* c = static_cast<const RadeonDdcCtx*>(ctx);
    uint32_t v = (1u << 24) | (1u << 25); // GPIO_MASK_0 | GPIO_MASK_1
    if (!sda_hi) v |= (1u << 16);
    if (!scl_hi) v |= (1u << 17);
    w32(c->mmio, c->reg, v);
}

bool radeon_ddc_get_sda(void* ctx) {
    const auto* c = static_cast<const RadeonDdcCtx*>(ctx);
    return (r32(c->mmio, c->reg) & (1u << 8)) != 0u;
}

bool radeon_ddc_get_scl(void* ctx) {
    const auto* c = static_cast<const RadeonDdcCtx*>(ctx);
    return (r32(c->mmio, c->reg) & (1u << 9)) != 0u; // GPIO_Y_1
}

// VGA connector DDC first, then the DVI DDC lines (as the Linux combios defaults for R100/RV100).
bool radeon_probe_edid(uintptr_t mmio, EdidModeInfo* out) {
    static constexpr uintptr_t kPorts[] = {kRegGpioVgaDdc, kRegGpioDviDdc};
    for (const uintptr_t reg : kPorts) {
        RadeonDdcCtx ctx{mmio, reg};
        i2c::BitBang ddc;
        edid_ddc_init(ddc, &kRadeonDdcOps, &ctx, reg == kRegGpioVgaDdc ? "radeon VGA DDC" : "radeon DVI DDC");
        const bool ok = edid_read(ddc.ad, out);
        w32(mmio, reg, 0u); // release both lines
        if (ok) return true;
    }
    return false;
}

bool radeon_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp) {
    if (bpp != 32u) return false;
    auto* r = reinterpret_cast<RadeonDev*>(self);
    const VesaModeTiming* m = find_vesa_mode(width, height);
    if (!m) return false;
    const RadeonPllParams* pll = nullptr;
    for (const auto& cand : kRadeonPllTable) {
        if (cand.dotclk_khz == m->dotclk_khz) { pll = &cand; break; }
    }
    if (!pll) return false;

    const uint32_t pitch_px = (width + 15u) & ~15u; // 64-byte aligned scanline stride
    const size_t fb_bytes = static_cast<size_t>(pitch_px) * 4u * height;
    if (fb_bytes > r->base.vram_bytes) return false;

    radeon_wait_idle(self);

    // 1. Blank CRTC1 display output while reprogramming timing & pixel PLL.
    w32(r->mmio, kRegCrtcExtCntl, kCrtcVgaAtiLinear | kCrtcXcrtCntEn | (1u << 8));

    // 2. Program CRTC1 horizontal & vertical VESA timings.
    const uint32_t hsync_wid = m->h_sync_end - m->h_sync_start;
    const uint32_t vsync_wid = m->v_sync_end - m->v_sync_start;
    const uint32_t hsync_pol = m->hsync_pos ? 0u : 1u;
    const uint32_t vsync_pol = m->vsync_pos ? 0u : 1u;
    const uint32_t h_total_disp = (((m->w / 8u) - 1u) << 16) | ((m->h_total / 8u) - 1u);
    const uint32_t h_sync = (hsync_pol << 23) | (((hsync_wid / 8u) & 0x3Fu) << 16) |
                            ((m->h_sync_start - 1u) & 0x1FFFu);
    const uint32_t v_total_disp = ((m->h - 1u) << 16) | (m->v_total - 1u);
    const uint32_t v_sync = (vsync_pol << 23) | ((vsync_wid & 0x1Fu) << 16) |
                            ((m->v_sync_start - 1u) & 0x0FFFu);

    w32(r->mmio, kRegCrtcHTotalDisp, h_total_disp);
    w32(r->mmio, kRegCrtcHSyncStrtWid, h_sync);
    w32(r->mmio, kRegCrtcVTotalDisp, v_total_disp);
    w32(r->mmio, kRegCrtcVSyncStrtWid, v_sync);
    w32(r->mmio, kRegOvrClr, 0u);
    w32(r->mmio, kRegOvrWidLeftRight, 0u);
    w32(r->mmio, kRegOvrWidTopBottom, 0u);
    w32(r->mmio, kRegDisplayBaseAddr, r->mc_fb_base);
    w32(r->mmio, kRegCrtcOffset, 0u);
    w32(r->mmio, kRegCrtcOffsetCntl, 0u);
    const uint32_t pitch_chars = pitch_px / 8u;
    w32(r->mmio, kRegCrtcPitch, (pitch_chars << 16) | pitch_chars);

    // 3. Configure linear aperture endianness (auto-swap 32bpp on big-endian hosts).
#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
    w32(r->mmio, kRegSurfaceCntl, 1u << 21); // NONSURF_AP0_SWP_32BPP
#else
    w32(r->mmio, kRegSurfaceCntl, 0u);
#endif

    // 4. Program Primary Pixel PLL (PPLL_DIV_3) for target VESA dot clock.
    w_pll(r->mmio, kPllVclkEcpCntl, (r_pll(r->mmio, kPllVclkEcpCntl) & ~3u) | 0u); // CPU clock during switch
    w_pll(r->mmio, kPllPpllCntl, r_pll(r->mmio, kPllPpllCntl) | kPpllReset | kPpllAtomicUpdateEn | kPpllVgaAtomicUpdateEn);
    w_pll(r->mmio, kPllPpllRefDiv, (r_pll(r->mmio, kPllPpllRefDiv) & ~0x3FFu) | (pll->ref_div & 0x3FFu));
    w_pll(r->mmio, kPllPpllDiv3, (pll->fb_div & 0x7FFu) | ((pll->post_code & 0x7u) << 16));
    w_pll(r->mmio, kPllHTotalCntl, 0u);
    w32(r->mmio, kRegClockCntlIndex, (r32(r->mmio, kRegClockCntlIndex) & ~0x300u) | kPllDivSel3);
    w_pll(r->mmio, kPllPpllCntl, r_pll(r->mmio, kPllPpllCntl) & ~(kPpllReset | kPpllSleep));
    spin_delay(20000u);
    rad_mb();
    w_pll(r->mmio, kPllVclkEcpCntl, (r_pll(r->mmio, kPllVclkEcpCntl) & ~3u) | 3u); // VCLK_SRC_PPLL_CLK

    // 5. Program 8-bit linear RAMDAC gamma palette (256 entries) & enable primary CRT DAC.
    w32(r->mmio, kRegDacCntl, kDac8BitEn | kDacVgaAdrEn | kDacMaskAll);
    w32(r->mmio, kRegPaletteIndex, 0u);
    for (uint32_t i = 0; i < 256u; ++i) {
        w32(r->mmio, kRegPaletteData, (i << 16) | (i << 8) | i);
    }

    // 6. Enable CRTC1 32bpp xRGB8888 native mode and unblank CRT output.
    uint32_t gen = kCrtcPixWidth32 | kCrtcExtDispEn | kCrtcEn;
    if (r->cursor_visible) gen |= kCrtcCurEn;
    w32(r->mmio, kRegCrtcGenCntl, gen);
    w32(r->mmio, kRegCrtcExtCntl, kCrtcVgaAtiLinear | kCrtcXcrtCntEn | kCrtcCrtOn);

    r->base.width    = width;
    r->base.height   = height;
    r->base.pitch    = pitch_px * 4u;
    r->base.bpp      = 32u;
    r->base.fb_bytes = fb_bytes;
    r->scanout_vram_off = 0u;
    radeon_invalidate_cache(r);
    radeon_init_2d(r);
    (void)radeon_hw_fill_rect(self, 0u, pitch_px, 0u, 0u, width, height, 0x00000000u);
    radeon_wait_idle(self);
    return true;
}

// --- Hardware Mouse Cursor (64x64 2bpp AND/XOR) ---
bool radeon_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    if (!argb64x64 || !r->base.pixels || r->base.vram_bytes < 16384u) return false;
    const uint32_t cur_off = static_cast<uint32_t>((r->base.vram_bytes - 4096u) & ~0xFFFu);
    uint8_t enc[1024];
    abi::cursor::encode_2bpp_and_xor_lsb(argb64x64, enc);
    auto* dst = reinterpret_cast<volatile uint8_t*>(r->base.pixels) + cur_off;
    for (size_t i = 0; i < sizeof(enc); ++i) dst[i] = enc[i];
    rad_mb();

    w32(r->mmio, kRegCurClr0, 0x00000000u);
    w32(r->mmio, kRegCurClr1, 0x00FFFFFFu);
    w32(r->mmio, kRegCurOffset, cur_off);
    r->cursor_vram_off = cur_off;
    r->cursor_hot_x = hot_x < 64u ? hot_x : 0u;
    r->cursor_hot_y = hot_y < 64u ? hot_y : 0u;
    r->cursor_ready = true;
    return true;
}

bool radeon_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    if (!r->cursor_ready) return false;
    int32_t px = x - static_cast<int32_t>(r->cursor_hot_x);
    int32_t py = y - static_cast<int32_t>(r->cursor_hot_y);
    uint32_t ox = 0, oy = 0;
    if (px < 0) { ox = static_cast<uint32_t>(-px < 64 ? -px : 63); px = 0; }
    if (py < 0) { oy = static_cast<uint32_t>(-py < 64 ? -py : 63); py = 0; }

    w32(r->mmio, kRegCurOffset, r->cursor_vram_off | (1u << 31)); // Lock cursor during pos update
    w32(r->mmio, kRegCurHorzVertOff, (ox << 16) | oy);
    w32(r->mmio, kRegCurHorzVertPosn, (static_cast<uint32_t>(px) << 16) | static_cast<uint32_t>(py));
    w32(r->mmio, kRegCurOffset, r->cursor_vram_off);

    uint32_t gen = r32(r->mmio, kRegCrtcGenCntl);
    if (visible) gen |= kCrtcCurEn;
    else gen &= ~kCrtcCurEn;
    w32(r->mmio, kRegCrtcGenCntl, gen);
    r->cursor_visible = visible;
    return true;
}

} // namespace fb::radeon
