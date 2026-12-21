// intel-i915: i915_display
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "i915_internal.h"
#include "common/klog.h"

namespace fb::i915 {

// Gen3 has a single fitter on Pipe B. The active fields of HTOTAL and
// VTOTAL describe the panel, whereas PIPEBSRC can still be VGA text size.
static void pineview_native_panel(I915Dev* d, Pipe plane, ActivePipeInfo& src) {
    const uintptr_t mmio = d->mmio;
    const uint32_t fit = disp_r32(mmio, kRegPfitCtrl);
    const uint32_t ht = disp_r32(mmio, kRegHTotalB);
    const uint32_t vt = disp_r32(mmio, kRegVTotalB);
    const uint32_t w = (ht & 0xffffu) + 1u, h = (vt & 0xffffu) + 1u;
    const uint32_t conf = disp_r32(mmio, kRegPipeBConf);
    if (!(fit & kPfitEnable) || !(conf & kPipeConfEnable) ||
        !(disp_r32(mmio, kRegDpllB) & kDpllVcoEnable) ||
        w < src.width || h < src.height || (w == src.width && h == src.height) ||
        w > 2048u || h > 2048u || (ht >> 16) < w || (vt >> 16) < h ||
        (ht >> 16) > 4095u || (vt >> 16) > 4095u ||
        ((w + 15u) & ~15u) * 4u * h > d->base.vram_bytes) return;

    const Pipe other = plane == Pipe::kA ? Pipe::kB : Pipe::kA;
    const uint32_t routed = kDspPlaneEnable | kDspPlanePipeBSel;
    if ((disp_r32(mmio, dsp_cntr_reg(other)) & routed) == routed) return;

    // Latch the plane disable before stopping the pipe. The caller sets
    // up the selected plane again even if we keep the scaled source.
    const uint32_t ctrl = disp_r32(mmio, dsp_cntr_reg(plane));
    if (ctrl & kDspPlaneEnable) {
        disp_w32(mmio, dsp_cntr_reg(plane), ctrl & ~kDspPlaneEnable);
        disp_w32(mmio, dsp_addr_reg(plane), disp_r32(mmio, dsp_addr_reg(plane)));
    }
    wait_vblank(mmio, Pipe::kB);
    disp_w32(mmio, kRegPipeBConf, conf & ~kPipeConfEnable);
    // PIPECONF state is Gen4+. On Gen3 wait for the scanline to stop.
    constexpr uintptr_t kPipeBDsl = 0x71000;
    uint32_t line = disp_r32(mmio, kPipeBDsl);
    for (unsigned i = 0; i < 50; ++i) {
        if (d->ring) usr::sleep_ms(*d->ring, 1u);
        const uint32_t next = disp_r32(mmio, kPipeBDsl);
        if (line == next && !(disp_r32(mmio, kRegPipeBConf) & kPipeConfEnable)) {
            const uint32_t old = disp_r32(mmio, kRegPipeBSrc);
            const uint32_t native = ((w - 1u) << 16) | (h - 1u);
            disp_w32(mmio, kRegPfitCtrl, fit & ~kPfitEnable);
            disp_w32(mmio, kRegPipeBSrc, native);
            if (disp_r32(mmio, kRegPipeBSrc) == native &&
                !(disp_r32(mmio, kRegPfitCtrl) & kPfitEnable)) {
                src.width = w;
                src.height = h;
            } else {
                disp_w32(mmio, kRegPipeBSrc, old);
                disp_w32(mmio, kRegPfitCtrl, fit);
            }
            break;
        }
        line = next;
    }
    disp_w32(mmio, kRegPipeBConf, conf);
    (void)disp_r32(mmio, kRegPipeBConf);
}

// Keep the firmware panel clock, timings and power sequencing.
bool i915_adopt_pineview_lvds(I915Dev* d) {
    const uintptr_t mmio = d->mmio;
    const uint32_t lvds = disp_r32(mmio, kRegLvds);
    if (!(lvds & kLvdsPortEn)) return false;
    const Pipe pipe = (lvds & kLvdsPipeBSel) ? Pipe::kB : Pipe::kA;
    auto src = read_active_pipe(mmio, pipe);
    if (d->ring) usr::KlogLine(*d->ring).s("pnv: LVDS ").x(lvds).s(" src ").x(disp_r32(mmio, pipe_src_reg(pipe)))
        .s(" ht ").x(disp_r32(mmio, htotal_reg(pipe))).s(" vt ").x(disp_r32(mmio, vtotal_reg(pipe)))
        .s(" fit ").x(disp_r32(mmio, kRegPfitCtrl)).s(" gtt ").x(disp_r32(mmio, kRegPgetblCtl));
    if (!src.enabled || src.width < 320u || src.height < 200u ||
        src.width > 2048u || src.height > 2048u) return false;
    if (((src.width + 15u) & ~15u) * 4u * src.height > d->base.vram_bytes) return false;

    // Gen3 planes can be routed independently. Prefer an existing plane
    // feeding this pipe, otherwise take a disabled plane.
    const uint32_t route = pipe == Pipe::kB ? kDspPlanePipeBSel : 0u;
    const Pipe other = pipe == Pipe::kB ? Pipe::kA : Pipe::kB;
    const uint32_t mask = kDspPlaneEnable | kDspPlanePipeBSel;
    const uint32_t a = disp_r32(mmio, dsp_cntr_reg(pipe));
    const uint32_t b = disp_r32(mmio, dsp_cntr_reg(other));
    Pipe plane = pipe;
    if ((a & mask) != (kDspPlaneEnable | route)) {
        if ((b & mask) == (kDspPlaneEnable | route)) plane = other;
        else if (a & kDspPlaneEnable) {
            if (b & kDspPlaneEnable) return false;
            plane = other;
        }
    }

    disp_w32(mmio, kRegVgaCntrl, disp_r32(mmio, kRegVgaCntrl) | kVgaDispDisable);
    if (pipe == Pipe::kB) pineview_native_panel(d, plane, src);
    const uint32_t pitch = ((src.width + 15u) & ~15u) * 4u;
    disp_w32(mmio, dsp_pos_reg(plane), 0u);
    disp_w32(mmio, dsp_size_reg(plane), ((src.height - 1u) << 16) | (src.width - 1u));
    disp_w32(mmio, dsp_stride_reg(plane), pitch);
    disp_w32(mmio, dsp_cntr_reg(plane), kDspPlaneEnable | kDspPlaneBgrx888 | route);
    // Pineview latches plane changes through DSPADDR, without a Gen4 DSPSURF.
    d->scanout_vram_off = set_plane_scanout(mmio, plane, 0u, false, false);
    d->display_pipe = pipe;
    d->display_plane = plane;
    d->base.width = src.width;
    d->base.height = src.height;
    d->base.pitch = pitch;
    d->base.bpp = 32u;
    d->base.fb_bytes = static_cast<size_t>(pitch) * src.height;
    if (d->ring) {
        usr::KlogLine(*d->ring).s("[i915] LVDS pipe ").s(pipe == Pipe::kB ? "B " : "A ")
            .u(src.width).s("x").u(src.height).s(" pfit=").x(disp_r32(mmio, kRegPfitCtrl), 8)
            .s(" htotal=").x(disp_r32(mmio, htotal_reg(pipe)), 8)
            .s(" vtotal=").x(disp_r32(mmio, vtotal_reg(pipe)), 8);
    }
    d->base.hw_set_mode = nullptr;
    return true;
}

bool i915_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp) {
    if (bpp != 32u) return false;
    auto* d = reinterpret_cast<I915Dev*>(self);
    const I915ModeTiming* m = intel_disp::find_mode(width, height);
    if (!m) return false;

    // 64-byte aligned scanline stride
    const uint32_t pitch_px = (width + 15u) & ~15u;
    const uint32_t pitch_bytes = pitch_px * 4u;
    const size_t fb_bytes = static_cast<size_t>(pitch_bytes) * height;
    if (fb_bytes > d->base.vram_bytes) return false;

    const uintptr_t mmio = d->mmio;

    // Detect active LVDS laptop panel and SDVO/HDMI/DVI outputs before touching Pipe A.
    const uint32_t orig_lvds  = r32(mmio, kRegLvds);
    const uint32_t orig_sdvob = r32(mmio, kRegSdvob);
    const uint32_t orig_sdvoc = r32(mmio, kRegSdvoc);
    const bool lvds_on  = d->lvds_active || ((orig_lvds & kLvdsPortEn) != 0u);
    const bool sdvob_on = d->sdvob_active || ((orig_sdvob & (kSdvoEnable | kSdvoDetected)) != 0u);
    const bool sdvoc_on = d->sdvoc_active || ((orig_sdvoc & (kSdvoEnable | kSdvoDetected)) != 0u);
    if (lvds_on) d->lvds_active = true;
    if (sdvob_on) d->sdvob_active = true;
    if (sdvoc_on) d->sdvoc_active = true;

    // Keep LVDS panel power sequencing enabled across modeset so laptop panels are not blanked.
    if (lvds_on) {
        intel_disp::ensure_lvds_panel_power(mmio, false);
    }

    // 1. Disable legacy VGA plane, Display Plane A, and Pipe A cleanly.
    w32(mmio, kRegVgaCntrl, kVgaDispDisable);
    w32(mmio, kRegDspACntr, 0u);
    w32(mmio, kRegDspAAddr, 0u);
    w32(mmio, kRegPipeAConf, 0u);
    for (uint32_t i = 0; i < 50000u; ++i) {
        if ((r32(mmio, kRegPipeAConf) & kPipeConfState) == 0u) break;
    }

    // 2. Program DPLL A & FPA0/FPA1 for target VESA dot clock (96 MHz DREFCLK, P2 = /10).
    const uint32_t fp = (d->gen == I915Gen::kPnv)
        ? (((1u << (m->pnv_n & 7u)) << 16) | (m->pnv_m2 & 0xFFu))
        : (((m->n & 0x3Fu) << 16) | ((m->m1 & 0x3Fu) << 8) | (m->m2 & 0x3Fu));
    const uint32_t p1_bits = (1u << ((m->p1 - 1u) & 7u)) << 16;
    const uint32_t dpll_mode = lvds_on ? kDpllModeLvds : kDpllModeDacSerial;
    const uint32_t dpll = kDpllVcoEnable | kDpllVgaModeDis | dpll_mode | p1_bits;

    w32(mmio, kRegFpa0, fp);
    w32(mmio, kRegFpa1, fp);
    w32(mmio, kRegDpllA, dpll & ~kDpllVcoEnable);
    (void)r32(mmio, kRegDpllA);
    w32(mmio, kRegDpllA, dpll);
    if (d->gen != I915Gen::kI915) {
        w32(mmio, kRegDpllAMd, 0u);
    }
    // Wait for DPLL warmup (Intel PRM requires >= 150 us)
    for (uint32_t i = 0; i < 40000u; ++i) i915_mb();
    w32(mmio, kRegDpllA, dpll);
    for (uint32_t i = 0; i < 20000u; ++i) i915_mb();

    // 3. Program Pipe A horizontal & vertical timing registers.
    intel_disp::program_pipe_timings(mmio, Pipe::kA, *m, false);

    // 4. Enable Pipe A, linear gamma palette, CRT DAC (ADPA), and active LVDS/SDVO outputs.
    w32(mmio, kRegPipeAConf, kPipeConfEnable);
    intel_disp::program_linear_palette(mmio, Pipe::kA);
    uint32_t adpa = kAdpaDacEnable;
    if (m->hsync_pos) adpa |= kAdpaHsyncHigh;
    if (m->vsync_pos) adpa |= kAdpaVsyncHigh;
    w32(mmio, kRegAdpa, adpa);

    if (lvds_on) {
        // Route Pipe A to LVDS while preserving BIOS panel channel/dither settings.
        w32(mmio, kRegLvds, (orig_lvds & ~kLvdsPipeSelMask) | kLvdsPortEn);
        intel_disp::ensure_lvds_panel_power(mmio, true);
    }
    if (sdvob_on) {
        uint32_t sdvob = (orig_sdvob & ~(kSdvoPipeSelMask | kSdvoHsyncHigh | kSdvoVsyncHigh)) | kSdvoEnable;
        if (m->hsync_pos) sdvob |= kSdvoHsyncHigh;
        if (m->vsync_pos) sdvob |= kSdvoVsyncHigh;
        w32(mmio, kRegSdvob, sdvob);
    }
    if (sdvoc_on) {
        uint32_t sdvoc = (orig_sdvoc & ~(kSdvoPipeSelMask | kSdvoHsyncHigh | kSdvoVsyncHigh)) | kSdvoEnable;
        if (m->hsync_pos) sdvoc |= kSdvoHsyncHigh;
        if (m->vsync_pos) sdvoc |= kSdvoVsyncHigh;
        w32(mmio, kRegSdvoc, sdvoc);
    }

    // 5. Enable Display Plane A (32bpp XRGB8888, linear scanout at VRAM offset 0).
    w32(mmio, kRegDspAStride, pitch_bytes);
    w32(mmio, kRegDspACntr, kDspPlaneEnable | kDspPlaneBgrx888);
    w32(mmio, kRegDspAAddr, 0u);
    if (is_g33_or_pnv(d->gen)) {
        w32(mmio, kRegDspASurf, 0u);
    }

    d->base.width    = width;
    d->base.height   = height;
    d->base.pitch    = pitch_bytes;
    d->base.bpp      = 32u;
    d->base.fb_bytes = fb_bytes;
    d->scanout_vram_off = 0u;
    i915_invalidate_cache(d);
    return true;
}

// --- Hardware 64x64 ARGB8888 Cursor ---
uint32_t i915_cursor_hw_base(const I915Dev* d) {
    // On i915/i945 CURABASE is a physical address; on G33/Pineview it is a GTT/VRAM offset.
    return is_g33_or_pnv(d->gen) ? d->cursor_vram_off : (d->dma_pa + kCursorDmaOff);
}

bool i915_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (!argb64x64 || !d->base.pixels || d->cursor_vram_off == 0u) return false;

    const uint32_t cur_vram = d->cursor_vram_off;
    auto* dst_vram = reinterpret_cast<volatile uint32_t*>(
        reinterpret_cast<volatile uint8_t*>(d->base.pixels) + cur_vram);
    auto* dst_dma = d->dma_va
        ? reinterpret_cast<volatile uint32_t*>(d->dma_va + kCursorDmaOff)
        : nullptr;

    for (uint32_t i = 0; i < 64u * 64u; ++i) {
        const uint32_t px = abi::cpu_to_le32(argb64x64[i]);
        dst_vram[i] = px;
        if (dst_dma) dst_dma[i] = px;
    }
    i915_mb();

    d->cursor_vram_off = cur_vram;
    d->cursor_hot_x = hot_x < 64u ? hot_x : 0u;
    d->cursor_hot_y = hot_y < 64u ? hot_y : 0u;
    d->cursor_ready = true;

    if (d->cursor_visible) {
        w32(d->mmio, cur_cntr_reg(d->display_pipe), cursor_cntr_val(d->display_pipe, true));
        w32(d->mmio, cur_base_reg(d->display_pipe), i915_cursor_hw_base(d));
    }
    return true;
}

bool i915_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (!d->cursor_ready) return false;
    const uint32_t pos = intel_disp::encode_cursor_pos(x, y, d->cursor_hot_x, d->cursor_hot_y);
    intel_disp::set_cursor_hw(d->mmio, d->display_pipe, visible, i915_cursor_hw_base(d), pos);
    d->cursor_visible = visible;
    return true;
}

// --- Hardware 2D Acceleration via Primary Ring Buffer ---
bool i915_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (!d->ring_ready || w == 0u || h == 0u || pitch_px == 0u) return false;
    const uint32_t pitch_bytes = pitch_px * 4u;
    if (pitch_bytes > 0xFFFFu) return false;
    if (static_cast<uint64_t>(dst_vram_off) + static_cast<uint64_t>(y + h) * pitch_bytes > d->base.vram_bytes) {
        return false;
    }

    if (!i915_ring_wait_space(d, 8u)) return false;
    if (d->last_engine == 2u) { i915_ring_emit(d, kMiFlush); d->cache_valid = false; }
    i915_ring_emit(d, kXyColorBlt | kBltWriteRgb | kBltWriteAlpha | 4u);
    i915_ring_emit(d, kBltDepth32 | (0xF0u << 16) | (pitch_bytes & 0xFFFFu));
    i915_ring_emit(d, (y << 16) | (x & 0xFFFFu));
    i915_ring_emit(d, ((y + h) << 16) | ((x + w) & 0xFFFFu));
    i915_ring_emit(d, dst_vram_off);
    i915_ring_emit(d, rgb);
    i915_ring_commit(d);
    d->last_engine = 1u;
    return true;
}

} // namespace fb::i915
