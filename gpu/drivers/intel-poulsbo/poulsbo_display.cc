// intel-poulsbo: poulsbo_display
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "poulsbo_internal.h"

namespace fb::poulsbo {


void psb_flush(FbDev* self) {
    // hw_flush kicks queued hardware rings without waiting; SGX 2D/3D submit directly.
    // Waiting here would defeat 1-frame async 3D/2D overlap on every ~HwFlushGuard()!
    (void)self;
}

void psb_stop(FbDev* self) {
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    d->sgx.stop();
    if (d->gtt_va != 0 && d->gtt_valid_pages > d->gtt_stolen_pages) {
        for (uint32_t p = d->gtt_stolen_pages; p < d->gtt_valid_pages; ++p) {
            mmio_w32(d->gtt_va, static_cast<uintptr_t>(p) * 4u, 0u);
        }
        (void)mmio_r32(d->gtt_va, static_cast<uintptr_t>(d->gtt_valid_pages - 1u) * 4u);
        d->gtt_valid_pages = d->gtt_stolen_pages;
    }
    if (d->ring) {
        for (uint32_t i = 0u; i < d->gtt_extra_count; ++i) {
            if (d->gtt_extra_handles[i] != 0u) {
                usr::shm_unmap(*d->ring, d->gtt_extra_handles[i]);
                d->gtt_extra_handles[i] = 0u;
            }
        }
    }
    d->gtt_extra_count = 0u;
}

bool psb_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    (void)d->sgx_pipe.flush_for_flip(vram_off);
    if (d->sgx.twod_ready()) {
        (void)d->sgx.twod_wait_idle();
    }
    // On Poulsbo (IS_PSB), DSP*BASE / DSP*ADDR (0x70184 / 0x71184) is the scanout base register.
    d->scanout_vram_off = intel_disp::set_plane_scanout(d->mmio, d->active_pipe, vram_off, vsync, false);
    return true;
}

bool psb_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp) {
    if (bpp != 32u) return false;
    auto* d = reinterpret_cast<PoulsboDev*>(self);

    // Preserve active BIOS LVDS panel mode (e.g., 1600x768 on Sony VAIO P) when requested.
    if (d->lvds_active && d->native_w != 0u && width == d->native_w && height == d->native_h) {
        const uint32_t pitch = d->native_pitch ? d->native_pitch : (((width + 15u) & ~15u) * 4u);
        const size_t fb_bytes = static_cast<size_t>(pitch) * height;
        if (fb_bytes > d->base.vram_bytes) return false;
        d->base.width    = width;
        d->base.height   = height;
        d->base.pitch    = pitch;
        d->base.bpp      = 32u;
        d->base.fb_bytes = fb_bytes;
        (void)psb_hw_set_scanout(self, 0u, true);
        return true;
    }

    const ModeTiming* m = intel_disp::find_mode(width, height);
    if (!m) return false;

    const uint32_t pitch_px = (width + 15u) & ~15u;
    const uint32_t pitch_bytes = pitch_px * 4u;
    const size_t fb_bytes = static_cast<size_t>(pitch_bytes) * height;
    if (fb_bytes > d->base.vram_bytes) return false;

    const uintptr_t mmio = d->mmio;
    const Pipe pipe = d->active_pipe;
    const uint32_t orig_lvds  = disp_r32(mmio, kRegLvds);
    const uint32_t orig_sdvob = disp_r32(mmio, kRegSdvob);
    const bool lvds_on  = d->lvds_active || ((orig_lvds & kLvdsPortEn) != 0u);
    const bool sdvob_on = d->sdvob_active || ((orig_sdvob & (kSdvoEnable | kSdvoDetected)) != 0u);

    if (lvds_on) {
        intel_disp::ensure_lvds_panel_power(mmio, false);
    }

    // 1. Disable VGA, active plane, and active pipe cleanly.
    disp_w32(mmio, kRegVgaCntrl, kVgaDispDisable);
    disp_w32(mmio, dsp_cntr_reg(pipe), 0u);
    disp_w32(mmio, dsp_addr_reg(pipe), 0u);
    disp_w32(mmio, pipe_conf_reg(pipe), 0u);
    for (uint32_t i = 0; i < 50000u; ++i) {
        if ((disp_r32(mmio, pipe_conf_reg(pipe)) & kPipeConfState) == 0u) break;
    }

    if (pipe == Pipe::kB && (disp_r32(mmio, kRegPfitCtrl) & kPfitEnable) != 0u) {
        disp_w32(mmio, kRegPfitCtrl, 0u);
    }

    // 2. Program DPLL for target VESA dot clock (96 MHz DREFCLK, P2 = /10).
    const uint32_t fp = ((m->n & 0x3Fu) << 16) | ((m->m1 & 0x3Fu) << 8) | (m->m2 & 0x3Fu);
    const uint32_t p1_bits = (1u << ((m->p1 - 1u) & 7u)) << 16;
    const uint32_t dpll_mode = lvds_on ? (kDpllModeLvds | kDpllDvoHighSpeed) : kDpllModeDacSerial;
    const uint32_t dpll = kDpllVcoEnable | kDpllVgaModeDis | dpll_mode | p1_bits;

    disp_w32(mmio, fp0_reg(pipe), fp);
    disp_w32(mmio, fp1_reg(pipe), fp);
    disp_w32(mmio, dpll_reg(pipe), dpll & ~kDpllVcoEnable);
    (void)disp_r32(mmio, dpll_reg(pipe));
    spin_delay(20000u);

    if (lvds_on) {
        uint32_t lvds = (orig_lvds & ~kLvdsPipeSelMask) | kLvdsPortEn;
        if (pipe == Pipe::kB) lvds |= kLvdsPipeBSel;
        disp_w32(mmio, kRegLvds, lvds);
        (void)disp_r32(mmio, kRegLvds);
    }

    disp_w32(mmio, dpll_reg(pipe), dpll);
    (void)disp_r32(mmio, dpll_reg(pipe));
    spin_delay(40000u);
    disp_w32(mmio, dpll_reg(pipe), dpll);
    (void)disp_r32(mmio, dpll_reg(pipe));
    spin_delay(20000u);

    // 3. Program Pipe timings, size, and position.
    intel_disp::program_pipe_timings(mmio, pipe, *m, true);

    // 4. Enable Pipe, linear palette, outputs, and primary plane.
    disp_w32(mmio, pipe_conf_reg(pipe), kPipeConfEnable);
    intel_disp::program_linear_palette(mmio, pipe);

    if (lvds_on) {
        intel_disp::ensure_lvds_panel_power(mmio, true);
    }
    if (sdvob_on && pipe == Pipe::kA) {
        uint32_t sdvob = (orig_sdvob & ~(kSdvoPipeSelMask | kSdvoHsyncHigh | kSdvoVsyncHigh)) | kSdvoEnable;
        if (m->hsync_pos) sdvob |= kSdvoHsyncHigh;
        if (m->vsync_pos) sdvob |= kSdvoVsyncHigh;
        disp_w32(mmio, kRegSdvob, sdvob);
    }

    disp_w32(mmio, kRegDspArb, 0x3F3Eu);
    disp_w32(mmio, dsp_stride_reg(pipe), pitch_bytes);
    uint32_t dspcntr = kDspPlaneEnable | kDspPlaneGammaEn | kDspPlaneBgrx888;
    if (pipe == Pipe::kB) dspcntr |= kDspPlanePipeBSel;
    disp_w32(mmio, dsp_cntr_reg(pipe), dspcntr);
    disp_w32(mmio, dsp_addr_reg(pipe), 0u);
    (void)disp_r32(mmio, dsp_addr_reg(pipe));

    d->base.width       = width;
    d->base.height      = height;
    d->base.pitch       = pitch_bytes;
    d->base.bpp         = 32u;
    d->base.fb_bytes    = fb_bytes;
    d->scanout_vram_off = 0u;
    return true;
}

// --- Hardware 64x64 ARGB8888 Cursor Hooks ---
bool psb_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    if (!argb64x64 || !d->cursor_va || !d->cursor_pa) return false;

    auto* dst = reinterpret_cast<volatile uint32_t*>(d->cursor_va);
    for (uint32_t i = 0; i < 64u * 64u; ++i) {
        dst[i] = abi::cpu_to_le32(argb64x64[i]);
    }
    psb_sgx_cache_flush(d, reinterpret_cast<const void*>(d->cursor_va), kPsbCursorBytes);

    d->cursor_hot_x = hot_x < 64u ? hot_x : 0u;
    d->cursor_hot_y = hot_y < 64u ? hot_y : 0u;
    d->cursor_ready = true;

    if (d->cursor_visible) {
        disp_w32(d->mmio, cur_cntr_reg(d->active_pipe), cursor_cntr_val(d->active_pipe, true));
        disp_w32(d->mmio, cur_base_reg(d->active_pipe), d->cursor_pa);
    }
    return true;
}

bool psb_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    if (!d->cursor_ready || !d->cursor_pa) return false;
    const uint32_t pos = intel_disp::encode_cursor_pos(x, y, d->cursor_hot_x, d->cursor_hot_y);
    intel_disp::set_cursor_hw(d->mmio, d->active_pipe, visible, d->cursor_pa, pos);
    d->cursor_visible = visible;
    return true;
}

// --- Hardware 2D Acceleration via PowerVR SGX 2D Block ---
bool psb_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                      uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    if (!d->sgx_vram_mapped || !d->sgx.twod_ready() || pitch_px == 0u) return false;
    const uint32_t pitch_bytes = pitch_px * 4u;
    if (static_cast<uint64_t>(dst_vram_off) + static_cast<uint64_t>(y + h) * pitch_bytes > d->sgx_mapped_bytes) {
        return false;
    }
    return d->sgx.twod_fill(dst_vram_off, pitch_bytes, x, y, w, h, 4u, rgb);
}

} // namespace fb::poulsbo
