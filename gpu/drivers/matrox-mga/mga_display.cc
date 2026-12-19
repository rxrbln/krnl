// matrox-mga: mga_display
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "mga_internal.h"

namespace fb::mga {


bool mga_ddc_get_sda(void* ctx) {
    const uintptr_t mmio = reinterpret_cast<uintptr_t>(ctx);
    return (r_dac(mmio, kDacXGenIoData) & kMgaDdcSdaBit) != 0u;
}

bool mga_ddc_get_scl(void* ctx) {
    const uintptr_t mmio = reinterpret_cast<uintptr_t>(ctx);
    return (r_dac(mmio, kDacXGenIoData) & kMgaDdcSclBit) != 0u;
}

// --- Hardware KMS Modesetting (CRTC + CRTCEXT + MGA1064 Pixel PLL C) ---

// G450 / G550 native dual-head DAC Pixel PLL C programming (matroxfb g450_pll.c).
void mga_g450_program_pixpllc(MgaDev* m, uint32_t clock_khz) {
    const uintptr_t mmio = m->mmio;
    constexpr uint32_t ref_freq = 27000u;
    constexpr uint32_t vco_min  = 256000u;
    constexpr uint32_t vco_max  = 600000u; // of cards whose BIOS does not name another
    constexpr uint32_t kNoMore  = 0x01FFFFFFu;

    auto vco2f = [](uint32_t p, uint32_t fvco) -> uint32_t {
        return (p & 0x40u) ? fvco : (fvco >> ((p & 3u) + 1u));
    };
    auto mnp2vco = [&](uint32_t mnp) -> uint32_t {
        const uint32_t dm = ((mnp >> 16) & 0xFFu) + 1u;
        const uint32_t dn = ((mnp >> 7) & 0x1FEu) + 4u;
        return (ref_freq * dn + (dm >> 1)) / dm;
    };
    auto next_pll = [&](uint32_t& fvco, uint32_t mnp) -> uint32_t {
        uint32_t dm = (mnp >> 16) & 0xFFu;
        uint32_t dp = mnp & 0xFFu;
        uint32_t dn = 0u;
        uint32_t tvco = fvco;
        do {
            if (dm == 0u || dm == 0xFFu) {
                if (dm == 0u) {
                    if (dp & 0x40u) return kNoMore;
                    if (dp & 3u) --dp; else dp = 0x40u;
                    tvco >>= 1;
                    if (tvco < vco_min) return kNoMore;
                    fvco = tvco;
                }
                dp &= 0x43u;
                if      (tvco < 550000u)  { /* dp |= 0x00u; */ }
                else if (tvco < 700000u)  dp |= 0x08u;
                else if (tvco < 1000000u) dp |= 0x10u;
                else if (tvco < 1150000u) dp |= 0x18u;
                else                      dp |= 0x20u;
                dm = 9u;
            } else {
                --dm;
            }
            dn = ((tvco * (dm + 1u) + ref_freq) / (ref_freq * 2u)) - 2u;
        } while (dn < 0x03u || dn > 0x7Au);
        return (dm << 16) | (dn << 8) | dp;
    };

    // Disable pixel clock & power up PLL C
    const uint8_t xpwr = r_dac(mmio, kDacXPwrCtrl);
    w_dac(mmio, kDacXPwrCtrl, static_cast<uint8_t>(xpwr & ~0x04u));
    uint8_t pixclk = r_dac(mmio, kDacXPixClkCtrl);
    pixclk |= 0x0Cu; // DIS (0x04) | PLL_UP (0x08)
    w_dac(mmio, kDacXPixClkCtrl, pixclk);
    w_dac(mmio, kDacXPwrCtrl, xpwr);

    uint8_t misc = static_cast<uint8_t>((r8(mmio, kMgaMiscIn) & ~0x0Cu) | 0x0Cu); // Select PLL C
    w8(mmio, kMgaMiscOut, misc);

    // Enumerate and sort all valid (M, N, P) candidates by frequency error
    uint32_t cands[64]{};
    uint32_t deltas[64]{};
    uint32_t count = 0u;
    uint32_t xvco = 0u;
    uint32_t p0 = 0x40u;
    if (clock_khz > (vco_max / 2u)) {
        xvco = (clock_khz > vco_max) ? vco_max : clock_khz;
    } else {
        p0 = 3u;
        uint32_t tvco = clock_khz << (p0 + 1u);
        while (p0 > 0u && tvco > vco_max) { --p0; tvco >>= 1; }
        if (tvco < vco_min) tvco = vco_min;
        xvco = tvco;
    }
    for (uint32_t mnp = next_pll(xvco, 0xFF0000u | p0); mnp != kNoMore && count < 64u; mnp = next_pll(xvco, mnp)) {
        const uint32_t vco = mnp2vco(mnp);
        const uint32_t fout = vco2f(mnp, vco);
        const uint32_t delta = (fout >= clock_khz) ? (fout - clock_khz) : (clock_khz - fout);
        uint32_t idx = count;
        while (idx > 0u && delta <= deltas[idx - 1u]) {
            if (delta == deltas[idx - 1u] && vco != mnp2vco(cands[idx - 1u]) && vco < (vco_min * 17u / 16u)) {
                break;
            }
            cands[idx] = cands[idx - 1u];
            deltas[idx] = deltas[idx - 1u];
            --idx;
        }
        cands[idx] = mnp;
        deltas[idx] = delta;
        ++count;
    }
    if (count == 0u) return;

    auto set_and_test = [&](uint32_t mnp) -> bool {
        w_dac(mmio, kDacXPixPllCM, static_cast<uint8_t>((mnp >> 16) & 0xFFu));
        w_dac(mmio, kDacXPixPllCN, static_cast<uint8_t>((mnp >> 8) & 0xFFu));
        w_dac(mmio, kDacXPixPllCP, static_cast<uint8_t>(mnp & 0xFFu));
        for (uint32_t j = 0; j < 1000u; ++j) {
            if ((r_dac(mmio, kDacXPixPllStat) & 0x40u) != 0u) {
                uint32_t ok = 0u;
                for (uint32_t k = 0; k < 100u; ++k) {
                    if ((r_dac(mmio, kDacXPixPllStat) & 0x40u) != 0u) ++ok;
                }
                return ok >= 90u;
            }
        }
        return false;
    };

    uint32_t chosen = cands[0];
    bool locked = false, some = false;
    for (uint32_t i = 0; i < count && !locked; ++i) {
        uint32_t tries[3]{};
        uint32_t ntry = 0u;
        const uint32_t base = cands[i];
        tries[ntry++] = base;
        if ((base & 0x38u) != 0x38u) tries[ntry++] = base + 8u;
        if ((base & 0x38u) != 0u)    tries[ntry++] = base - 8u;
        for (uint32_t t = 0; t < ntry && !locked; ++t) {
            // It has to lock at the frequencies around it, too
            bool margin = true;
            for (uint32_t d = 3; d > 0u && margin; --d) margin = set_and_test(tries[t] - (d << 8)) && set_and_test(tries[t] + (d << 8));
            if (!set_and_test(tries[t])) continue;
            if (margin || !some) chosen = tries[t], some = true;
            locked = margin;
        }
    }
    if (!locked) {
        w_dac(mmio, kDacXPixPllCM, static_cast<uint8_t>((chosen >> 16) & 0xFFu));
        w_dac(mmio, kDacXPixPllCN, static_cast<uint8_t>((chosen >> 8) & 0xFFu));
        w_dac(mmio, kDacXPixPllCP, static_cast<uint8_t>(chosen & 0xFFu));
    }

    // Program G450/G550 panel mode filter (matroxfb_DAC1064.c g450_set_plls)
    uint8_t pan = 0x38u;
    if (m->chipset == MgaChipset::kG550) {
        if      (clock_khz <  45000u) pan = 0x00u;
        else if (clock_khz <  55000u) pan = 0x08u;
        else if (clock_khz <  70000u) pan = 0x10u;
        else if (clock_khz <  85000u) pan = 0x18u;
        else if (clock_khz < 100000u) pan = 0x20u;
        else if (clock_khz < 115000u) pan = 0x28u;
        else if (clock_khz < 125000u) pan = 0x30u;
    } else {
        if      (clock_khz <  45000u) pan = 0x00u;
        else if (clock_khz <  65000u) pan = 0x08u;
        else if (clock_khz <  85000u) pan = 0x10u;
        else if (clock_khz < 105000u) pan = 0x18u;
        else if (clock_khz < 135000u) pan = 0x20u;
        else if (clock_khz < 160000u) pan = 0x28u;
        else if (clock_khz < 175000u) pan = 0x30u;
    }
    w_dac(mmio, kDacXPanMode, pan);

    // Select PLL source and re-enable pixel clock
    pixclk = static_cast<uint8_t>((r_dac(mmio, kDacXPixClkCtrl) & ~0x07u) | 0x01u); // SRC_PLL, EN
    w_dac(mmio, kDacXPixClkCtrl, pixclk);
}

void mga_program_pixpllc(MgaDev* m, uint32_t clock_khz) {
    if (m->is_g450_dac) {
        mga_g450_program_pixpllc(m, clock_khz);
        return;
    }
    // G400/G450/G550 reference clock = 27.0 MHz; G200/Storm = 14.318 MHz (mgag200_g200.c).
    const uint32_t ref_clk = mga_is_g400(m) ? 27000u : 14318u;
    const uint32_t vco_min = 50000u;
    uint32_t testp = 0;
    while (testp < 8u && (clock_khz * (testp + 1u)) < vco_min) {
        testp = (testp << 1) | 1u;
    }
    const uint32_t p = testp + 1u;
    const uint32_t target_vco = clock_khz * p;
    uint32_t best_delta = 0xFFFFFFFFu;
    uint32_t best_m = 1u, best_n = 8u;
    for (uint32_t tm = 1u; tm <= 31u; ++tm) {
        for (uint32_t tn = 7u; tn <= 127u; ++tn) {
            const uint32_t fvco = (ref_clk * (tn + 1u)) / (tm + 1u);
            const uint32_t d = (fvco >= target_vco) ? (fvco - target_vco) : (target_vco - fvco);
            if (d < best_delta) {
                best_delta = d;
                best_m = tm + 1u;
                best_n = tn + 1u;
            }
        }
    }
    const uint32_t fvco = (ref_clk * best_n) / best_m;
    uint8_t s = 3u;
    if (fvco < 100000u) s = 0u;
    else if (fvco < 140000u) s = 1u;
    else if (fvco < 180000u) s = 2u;

    uint8_t misc = r8(m->mmio, kMgaMiscIn);
    misc = static_cast<uint8_t>((misc & ~0x0Cu) | 0x08u); // Select MGA Pixel PLL C
    w8(m->mmio, kMgaMiscOut, misc);

    w_dac(m->mmio, kDacXPixPllCM, static_cast<uint8_t>(best_m - 1u));
    w_dac(m->mmio, kDacXPixPllCN, static_cast<uint8_t>(best_n - 1u));
    w_dac(m->mmio, kDacXPixPllCP, static_cast<uint8_t>((s << 3) | (p - 1u)));
}

// What a text mode leaves behind in the VGA part and the DAC
void mga_graphics_mode(MgaDev* m) {
    const uintptr_t mmio = m->mmio;
    constexpr uint8_t kGfx[9] = {0, 0, 0, 0, 0, 0x40, 0x05, 0x0F, 0xFF};
    for (uint8_t i = 0; i < 9u; ++i) {
        w8(mmio, kMgaGfxIndex, i);
        w8(mmio, kMgaGfxData, kGfx[i]);
    }
    constexpr uint8_t kAttrMode[5] = {0x41, 0xFF, 0x0F, 0, 0};
    for (uint8_t i = 0; i < 21u; ++i) {
        (void)r8(mmio, kMgaInSts1);
        w8(mmio, kMgaAttr, i);
        w8(mmio, kMgaAttr, i < 16u ? i : kAttrMode[i - 16u]);
    }
    (void)r8(mmio, kMgaInSts1);
    w8(mmio, kMgaAttr, 0x20u);
    w_crtc(mmio, 0x08, 0u);
    for (uint8_t i = 0x0A; i < 0x10u; ++i) w_crtc(mmio, i, 0u);
    w_ecrt(mmio, 0x04, 0u);
    if (!mga_is_storm(m)) w_ecrt(mmio, 0x06, 0x24u); // the display fetches with priority before its FIFO is nearly empty
    if (!mga_is_storm(m)) w_dac(mmio, kDacXVrefCtrl, 0x03u);
    w_dac(mmio, kDacXGenCtrl, 0x20u); // no sync on green
    w_dac(mmio, kDacXZoomCtrl, 0u);
    w_dac(mmio, kDacXMiscCtrl, m->is_g450_dac ? 0x19u : 0x1Fu); // DAC and palette on, 8 bits; no feature connector
    if (mga_is_g400(m)) w_dac(mmio, kDacXPanelDelay, 0x04u);
    if (m->is_g450_dac) w_dac(mmio, kDacXSyncCtrl, 0xCCu);
    // 32 bpp colours pass the palette
    w8(mmio, kMgaPalMask, 0xFFu);
    w8(mmio, kMgaDacIdx, 0u);
    for (uint32_t i = 0; i < 768u; ++i) w8(mmio, kMgaPalData, static_cast<uint8_t>(i / 3u));
}

bool mga_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (vram_off >= m->base.vram_bytes) return false;
    const uintptr_t mmio = m->mmio;
    // Async double-buffered flip when vsync==false: kick pending DMA without stalling the CPU.
    if (vsync) {
        mga_wait_idle(self);
    } else if (m->dma_enabled) {
        mga_dma_kick(m);
    } else {
        mga_wait_idle_mmio(mmio);
    }
    // mgag200_set_startadd(): startadd = byte_offset / 8; CRTCEXT0 written last (hardware latches at VBLANK).
    const uint32_t startadd = vram_off / 8u;
    const uint8_t crtcc = static_cast<uint8_t>((startadd >> 8) & 0xFFu);
    const uint8_t crtcd = static_cast<uint8_t>(startadd & 0xFFu);
    uint8_t crtcext0 = r_ecrt(mmio, 0x00);
    crtcext0 &= 0xB0u;
    crtcext0 |= static_cast<uint8_t>(((startadd >> 14) & 0x40u) | ((startadd >> 16) & 0x0Fu));
    w_crtc(mmio, 0x0C, crtcc);
    w_crtc(mmio, 0x0D, crtcd);
    w_ecrt(mmio, 0x00, crtcext0);
    if (vsync && vram_off != m->scanout_vram_off) {
        mga_vsync_arm(m, false);
        m->flip_pending = true;
        if (!m->dma_enabled) mga_flip_wait(m); // drawing starts with the next register
    }
    if (m->crtc2_enabled && m->crtc2_clone && mga_is_g400(m)) {
        const uint32_t aligned = vram_off & ~63u;
        w32(mmio, kMgaC2StartAdd0, aligned);
        w32(mmio, kMgaC2StartAdd1, aligned);
        m->crtc2_vram_off = aligned;
    }
    m->scanout_vram_off = vram_off;
    return true;
}

// --- G400/G450/G550 DualHead Secondary CRTC (CRTC2) ---

void mga_crtc2_disable(MgaDev* m) {
    if (!mga_is_g400(m)) return;
    const uintptr_t mmio = m->mmio;
    w32(mmio, kMgaC2Ctl, 0u);
    if (m->is_g450_dac) {
        const uint8_t disp = static_cast<uint8_t>(r_dac(mmio, kDacXDispCtrl) & ~0x0Cu);
        w_dac(mmio, kDacXDispCtrl, disp);
        const uint8_t pwr = static_cast<uint8_t>(r_dac(mmio, kDacXPwrCtrl) & ~0x08u);
        w_dac(mmio, kDacXPwrCtrl, pwr);
    }
    m->crtc2_enabled = false;
    m->crtc2_clone = false;
    m->crtc2_width = m->crtc2_height = 0u;
    m->crtc2_vram_off = 0u;
}

bool mga_crtc2_set_scanout(MgaDev* m, uint32_t vram_off) {
    if (!mga_is_g400(m) || !m->crtc2_enabled || vram_off >= m->base.vram_bytes) return false;
    const uint32_t aligned = vram_off & ~63u;
    w32(m->mmio, kMgaC2StartAdd0, aligned);
    w32(m->mmio, kMgaC2StartAdd1, aligned);
    m->crtc2_vram_off = aligned;
    return true;
}

bool mga_crtc2_set_mode(MgaDev* m, uint32_t width, uint32_t height, uint32_t vram_off, bool clone) {
    if (!mga_is_g400(m)) return false;
    const VesaModeTiming* mode = find_vesa_mode(width, height);
    if (!mode || vram_off >= m->base.vram_bytes) return false;
    const uintptr_t mmio = m->mmio;
    const uint32_t aligned_off = vram_off & ~63u;
    const uint32_t stride = (width * 4u + 63u) & ~63u;

    // Hold CRTC2 clock disabled while programming timings.
    w32(mmio, kMgaC2Ctl, 0x00000002u); // C2PIXCLKDIS
    w32(mmio, kMgaC2HParam, ((mode->w - 8u) << 16) | (mode->h_total - 8u));
    w32(mmio, kMgaC2HSync,  ((mode->h_sync_end - 8u) << 16) | (mode->h_sync_start - 8u));
    w32(mmio, kMgaC2VParam, ((mode->h - 1u) << 16) | (mode->v_total - 1u));
    w32(mmio, kMgaC2VSync,  ((mode->v_sync_end - 1u) << 16) | (mode->v_sync_start - 1u));
    w32(mmio, kMgaC2Preload, 0u);
    w32(mmio, kMgaC2StartAdd0, aligned_off);
    w32(mmio, kMgaC2StartAdd1, aligned_off);
    w32(mmio, kMgaC2Offset, stride);
    uint32_t c2misc = 0u;
    if (!mode->hsync_pos) c2misc |= 1u;
    if (!mode->vsync_pos) c2misc |= 2u;
    w32(mmio, kMgaC2Misc, c2misc);
    w32(mmio, kMgaC2Datactl, 0u);

    // Enable CRTC2 in 32-bpp RGB mode (C2DEPTH=2 << 20), sharing CRTC1 pixel clock (C2PIXCLKSEL=0).
    constexpr uint32_t kC2En32 = 0x00200001u;
    w32(mmio, kMgaC2Ctl, kC2En32 | 0x00000002u);
    w32(mmio, kMgaC2Ctl, kC2En32);

    if (m->is_g450_dac) {
        // Route DAC2 to CRTC2 (bits 3:2 = 2) and power DAC2 on (XPWRCTRL bit 3).
        const uint8_t disp = static_cast<uint8_t>((r_dac(mmio, kDacXDispCtrl) & ~0x0Cu) | 0x08u);
        w_dac(mmio, kDacXDispCtrl, disp);
        const uint8_t pwr = static_cast<uint8_t>(r_dac(mmio, kDacXPwrCtrl) | 0x08u);
        w_dac(mmio, kDacXPwrCtrl, pwr);
    }
    m->crtc2_enabled = true;
    m->crtc2_clone = clone;
    m->crtc2_width = width;
    m->crtc2_height = height;
    m->crtc2_vram_off = aligned_off;
    return true;
}

bool mga_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (bpp != 32u) return false;
    // If already in the requested mode, just ensure scanout origin & 2D engine are synced.
    if (m->base.width == width && m->base.height == height && m->base.bpp == bpp) {
        mga_init_2d(m);
        return true;
    }
    const VesaModeTiming* mode = find_vesa_mode(width, height);
    if (!mode) return false;

    const uintptr_t mmio = m->mmio;
    mga_wait_idle(self);

    // Unlock CRTC 0..7
    w_seq(mmio, 0x01, 0x21u); // 8 pixels per character, screen off
    w_seq(mmio, 0x02, 0x0Fu);
    w_seq(mmio, 0x03, 0x00u);
    w_seq(mmio, 0x04, 0x0Eu);
    uint8_t crtc11 = r_crtc(mmio, 0x11);
    w_crtc(mmio, 0x11, static_cast<uint8_t>(crtc11 & ~0x80u));

    uint32_t hdispend = mode->w / 8u - 1u;
    uint32_t hsyncstr = mode->h_sync_start / 8u - 1u;
    uint32_t hsyncend = mode->h_sync_end / 8u - 1u;
    uint32_t htotal   = mode->h_total / 8u - 1u;
    if ((htotal & 0x07u) == 0x06u || (htotal & 0x07u) == 0x04u) ++htotal;
    uint32_t hblkstr  = hdispend;
    uint32_t hblkend  = htotal;

    uint32_t vdispend = mode->h - 1u;
    uint32_t vsyncstr = mode->v_sync_start - 1u;
    uint32_t vsyncend = mode->v_sync_end - 1u;
    uint32_t vtotal   = mode->v_total - 2u;
    uint32_t vblkstr  = vdispend;
    uint32_t vblkend  = vtotal + 1u;
    uint32_t linecomp = vdispend;

    w_crtc(mmio, 0x00, static_cast<uint8_t>(htotal - 4u));
    w_crtc(mmio, 0x01, static_cast<uint8_t>(hdispend));
    w_crtc(mmio, 0x02, static_cast<uint8_t>(hblkstr));
    w_crtc(mmio, 0x03, static_cast<uint8_t>((hblkend & 0x1Fu) | 0x80u));
    w_crtc(mmio, 0x04, static_cast<uint8_t>(hsyncstr));
    w_crtc(mmio, 0x05, static_cast<uint8_t>(((hblkend & 0x20u) << 2) | (hsyncend & 0x1Fu)));
    w_crtc(mmio, 0x06, static_cast<uint8_t>(vtotal & 0xFFu));
    w_crtc(mmio, 0x07, static_cast<uint8_t>(
        ((vtotal & 0x100u) >> 8) | ((vdispend & 0x100u) >> 7) |
        ((vsyncstr & 0x100u) >> 6) | ((vblkstr & 0x100u) >> 5) |
        ((linecomp & 0x100u) >> 4) | ((vtotal & 0x200u) >> 4) |
        ((vdispend & 0x200u) >> 3) | ((vsyncstr & 0x200u) >> 2)));
    w_crtc(mmio, 0x09, static_cast<uint8_t>(((vblkstr & 0x200u) >> 4) | ((linecomp & 0x200u) >> 3)));
    w_crtc(mmio, 0x10, static_cast<uint8_t>(vsyncstr & 0xFFu));
    w_crtc(mmio, 0x11, static_cast<uint8_t>((vsyncend & 0x0Fu) | 0x20u));
    w_crtc(mmio, 0x12, static_cast<uint8_t>(vdispend & 0xFFu));
    w_crtc(mmio, 0x14, 0x00u);
    w_crtc(mmio, 0x15, static_cast<uint8_t>(vblkstr & 0xFFu));
    w_crtc(mmio, 0x16, static_cast<uint8_t>(vblkend & 0xFFu));
    w_crtc(mmio, 0x17, 0xC3u);
    w_crtc(mmio, 0x18, static_cast<uint8_t>(linecomp & 0xFFu));

    const uint8_t crtcext1 = static_cast<uint8_t>(
        (((htotal - 4u) & 0x100u) >> 8) | ((hblkstr & 0x100u) >> 7) |
        ((hsyncstr & 0x100u) >> 6) | (hblkend & 0x40u));
    const uint8_t crtcext2 = static_cast<uint8_t>(
        ((vtotal & 0xC00u) >> 10) | ((vdispend & 0x400u) >> 8) |
        ((vblkstr & 0xC00u) >> 7) | ((vsyncstr & 0xC00u) >> 5) |
        ((linecomp & 0x400u) >> 3));
    w_ecrt(mmio, 0x01, crtcext1);
    w_ecrt(mmio, 0x02, crtcext2);
    w_ecrt(mmio, 0x05, 0x00u);

    // 32-bpp format: CRTCEXT3 MGAMODE (0x80) | scale=3 (32-bpp), DAC XMULCTRL=0x07 (32-bpp).
    uint8_t crtcext3 = r_ecrt(mmio, 0x03);
    crtcext3 = static_cast<uint8_t>((crtcext3 & ~0x07u) | 0x83u);
    w_ecrt(mmio, 0x03, crtcext3);
    w_dac(mmio, kDacXMulCtrl, 0x07u);
    mga_graphics_mode(m);

    // Pitch in 16-byte units (CRTC 0x13 + CRTCEXT0 bits 5..4).
    const uint32_t pitch = width * 4u;
    const uint32_t offset = pitch / 16u;
    w_crtc(mmio, 0x13, static_cast<uint8_t>(offset & 0xFFu));
    uint8_t crtcext0 = r_ecrt(mmio, 0x00);
    crtcext0 = static_cast<uint8_t>((crtcext0 & ~0x30u) | ((offset >> 4) & 0x30u));
    w_ecrt(mmio, 0x00, crtcext0);

    // Sync polarity + Pixel PLL C.
    uint8_t misc = static_cast<uint8_t>(r8(mmio, kMgaMiscIn) | 0x01u);
    if (!mode->hsync_pos) misc |= 0x40u; else misc &= ~0x40u;
    if (!mode->vsync_pos) misc |= 0x80u; else misc &= ~0x80u;
    w8(mmio, kMgaMiscOut, misc);
    mga_program_pixpllc(m, mode->dotclk_khz);

    m->base.width    = width;
    m->base.height   = height;
    m->base.bpp      = 32u;
    m->base.pitch    = pitch;
    m->base.fb_bytes = static_cast<size_t>(pitch) * height;
    m->cur_pitch_px  = width;
    mga_hw_set_scanout(self, 0u, false);
    mga_init_2d(m);
    if (self->hw_fill_rect) (void)self->hw_fill_rect(self, 0u, width, 0u, 0u, width, height, 0u);
    mga_wait_idle(self);
    w_seq(mmio, 0x00, 0x03u);
    w_seq(mmio, 0x01, 0x01u);
    return true;
}

} // namespace fb::mga
