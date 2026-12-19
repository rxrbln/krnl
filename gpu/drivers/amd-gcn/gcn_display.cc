// amd-gcn: gcn_display
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gcn_drv_internal.h"

namespace fb::gcn {


void gcn_ddc_set_lines(void* ctx, bool sda_hi, bool scl_hi) {
    const auto* c = static_cast<const GcnDdcCtx*>(ctx);
    uint32_t en = 0u;
    if (!scl_hi) en |= kDdcClkBit;
    if (!sda_hi) en |= kDdcDataBit;
    w32(c->dev, c->base_reg + kDdcRegOffEn, en);
    (void)r32(c->dev, c->base_reg + kDdcRegOffEn);
}

bool gcn_ddc_get_sda(void* ctx) {
    const auto* c = static_cast<const GcnDdcCtx*>(ctx);
    return (r32(c->dev, c->base_reg + kDdcRegOffY) & kDdcDataBit) != 0u;
}

bool gcn_ddc_get_scl(void* ctx) {
    const auto* c = static_cast<const GcnDdcCtx*>(ctx);
    return (r32(c->dev, c->base_reg + kDdcRegOffY) & kDdcClkBit) != 0u;
}

bool gcn_probe_edid(const GcnDev* d, EdidModeInfo* out) {
    if (!out) return false;
    *out = EdidModeInfo{};
    const uintptr_t ddc1_mask = (d->gen == GcnGen::kVi) ? kRegDcGpioDdc1MaskDce10
                                                        : kRegDcGpioDdc1MaskDce68;
    for (uint32_t port = 0; port < kMaxDdcPorts; ++port) {
        const uintptr_t base = ddc1_mask + static_cast<uintptr_t>(port) * kDdcPortStride;
        const uint32_t saved_mask = r32(d, base);
        const uint32_t saved_en   = r32(d, base + kDdcRegOffEn);
        if (saved_mask == 0xFFFFFFFFu) continue;

        w32(d, base + kDdcRegOffA, 0u);
        w32(d, base + kDdcRegOffEn, 0u);
        w32(d, base, kDdcClkBit | kDdcDataBit);

        GcnDdcCtx ctx{d, base};
        i2c::BitBang ddc;
        edid_ddc_init(ddc, &kGcnDdcOps, &ctx, "dce DDC");
        const bool ok = edid_read(ddc.ad, out);

        // Restore DDC GPIO state so hardware DDC/AUX is untouched
        w32(d, base + kDdcRegOffEn, saved_en);
        w32(d, base, saved_mask);
        if (ok && out->valid) return true;
    }
    return false;
}

void gcn_wait_vblank(const GcnDev* d) {
    const uintptr_t off = d->crtc_off;
    const uint32_t ctrl = r32(d, kRegCrtcControl + off);
    if ((ctrl & 1u) == 0u || ctrl == 0xFFFFFFFFu) return;

    // Wait for exit of current vblank if already in it (bounded)
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((r32(d, kRegCrtcStatus + off) & 1u) == 0u) break;
        asm volatile("" ::: "memory");
    }
    // Wait for start of next vblank (bounded)
    for (uint32_t i = 0; i < 200000u; ++i) {
        if ((r32(d, kRegCrtcStatus + off) & 1u) != 0u) break;
        const uint32_t pos = r32(d, kRegCrtcStatusPosition + off) & 0xFFFFu;
        const uint32_t vb  = r32(d, kRegCrtcVBlankStartEnd + off) & 0xFFFFu;
        if (vb != 0u && pos >= vb) break;
        asm volatile("" ::: "memory");
    }
}

uintptr_t gcn_pipe_offset(const GcnDev* d, uint32_t pipe) {
    if (pipe >= kMaxDcePipes) return 0u;
    return (d->gen == GcnGen::kVi) ? kDcePipeOffsetsDce10[pipe]
                                   : kDcePipeOffsetsDce68[pipe];
}

// Legacy VGA off when the driver takes the display: its render engine redraws the text buffer into VRAM on a timer
void gcn_vga_off(GcnDev* d) {
    w32(d, kRegVgaHdpControl, r32(d, kRegVgaHdpControl) | (1u << 4));         // VGA_MEMORY_DISABLE
    w32(d, kRegVgaRenderControl, r32(d, kRegVgaRenderControl) & ~0x30000u);  // VGA_VSTATUS_CNTL
}

void gcn_detect_active_pipe(GcnDev* d) {
    d->crtc_id  = 0u;
    d->crtc_off = 0u;
    for (uint32_t pipe = 0; pipe < kMaxDcePipes; ++pipe) {
        const uintptr_t off = gcn_pipe_offset(d, pipe);
        const uint32_t crtc_ctrl = r32(d, kRegCrtcControl + off);
        const uint32_t grph_en   = r32(d, kRegGrphEnable + off);
        if (crtc_ctrl != 0xFFFFFFFFu && grph_en != 0xFFFFFFFFu &&
            (crtc_ctrl & 1u) != 0u && (grph_en & 1u) != 0u) {
            d->crtc_id  = pipe;
            d->crtc_off = off;
            return;
        }
    }
}

bool gcn_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (bpp != 32u) return false;

    const VesaModeTiming* m = find_vesa_mode(width, height);
    if (!m) return false;

    const uint32_t pitch_px = (width + 63u) & ~63u;
    const uint32_t pitch_bytes = pitch_px * 4u;
    const size_t fb_bytes = static_cast<size_t>(pitch_bytes) * height;
    if (fb_bytes > d->base.vram_bytes) return false;

    const uintptr_t off = d->crtc_off;

    // Clear initial framebuffer VRAM before exposing it on scanout
    gcn_clear_vram(d, 0u, pitch_px, width, height);

    // Disable legacy VGA on the active pipe & lock CRTC updates
    const uintptr_t vga_reg = (d->crtc_id < kMaxDcePipes) ? kDceVgaControlRegs[d->crtc_id]
                                                          : kRegD1VgaControl;
    w32(d, vga_reg, r32(d, vga_reg) & ~1u);
    gcn_vga_off(d);
    w32(d, kRegCrtcMasterUpdateLock + off, 1u);
    w32(d, kRegCrtcUpdateLock + off, 1u);

    // Program DCE CRTC timings
    const uint32_t h_blank_start = m->h_total - m->h_sync_start + m->w;
    const uint32_t h_blank_end   = m->h_total - m->h_sync_start;
    const uint32_t v_blank_start = m->v_total - m->v_sync_start + m->h;
    const uint32_t v_blank_end   = m->v_total - m->v_sync_start;

    w32(d, kRegCrtcHTotal + off, m->h_total - 1u);
    w32(d, kRegCrtcHBlankStartEnd + off, (h_blank_end << 16) | (h_blank_start & 0xFFFFu));
    w32(d, kRegCrtcHSyncA + off, (m->h_sync_end - m->h_sync_start) << 16);
    w32(d, kRegCrtcHSyncACntl + off, m->hsync_pos ? 0u : 1u);

    w32(d, kRegCrtcVTotal + off, m->v_total - 1u);
    w32(d, kRegCrtcVBlankStartEnd + off, (v_blank_end << 16) | (v_blank_start & 0xFFFFu));
    w32(d, kRegCrtcVSyncA + off, (m->v_sync_end - m->v_sync_start) << 16);
    w32(d, kRegCrtcVSyncACntl + off, m->vsync_pos ? 0u : 1u);
    w32(d, kRegCrtcInterlaceCntl + off, 0u);
    w32(d, kRegCrtcBlankControl + off, 0u);

    // Program DCE GRPH primary surface (32bpp ARGB8888 linear)
    const uint32_t fb_mc_lo = static_cast<uint32_t>(d->vram_mc_base & 0xFFFFFF00u);
    const uint32_t fb_mc_hi = static_cast<uint32_t>((d->vram_mc_base >> 32) & 0xFFu);
    w32(d, kRegGrphFlipControl + off, 0u);
    w32(d, kRegGrphEnable + off, 1u);
    w32(d, kRegGrphControl + off, (2u << 0) | (0u << 8)); // 32bpp ARGB8888, LINEAR_GENERAL
    w32(d, kRegGrphSwapCntl + off, 0u);
    w32(d, kRegGrphPrimaryAddrHi + off, fb_mc_hi);
    w32(d, kRegGrphPrimaryAddr + off, fb_mc_lo);
    w32(d, kRegGrphSecondaryAddrHi + off, fb_mc_hi);
    w32(d, kRegGrphSecondaryAddr + off, fb_mc_lo);
    w32(d, kRegGrphPitch + off, pitch_px);
    w32(d, kRegGrphSurfOffX + off, 0u);
    w32(d, kRegGrphSurfOffY + off, 0u);
    w32(d, kRegGrphXStart + off, 0u);
    w32(d, kRegGrphYStart + off, 0u);
    w32(d, kRegGrphXEnd + off, width);
    w32(d, kRegGrphYEnd + off, height);

    w32(d, kRegLbDataFormat + off, 0u);
    w32(d, (d->gen == GcnGen::kSi ? kRegDesktopHeightSi : kRegLbDesktopHeight) + off, height);
    w32(d, kRegSclMode + off, 0u);
    w32(d, kRegSclBypassControl + off, 0u);
    w32(d, kRegViewportStart + off, 0u);
    w32(d, kRegViewportSize + off, (width << 16) | ((height + 1u) & ~1u));
    w32(d, kRegSclUpdate + off, 0u);
    w32(d, kRegCrtcMasterUpdateMode + off, 0u);

    w32(d, kRegCrtcControl + off, 1u); // CRTC_MASTER_EN
    w32(d, kRegCrtcUpdateLock + off, 0u);
    w32(d, kRegCrtcMasterUpdateLock + off, 0u);

    // Bounded wait for GRPH update latch
    for (uint32_t i = 0; i < 50000u; ++i) {
        if ((r32(d, kRegGrphUpdate + off) & kGrphSurfaceUpdatePending) == 0u) break;
        asm volatile("" ::: "memory");
    }

    d->base.width    = width;
    d->base.height   = height;
    d->base.pitch    = pitch_bytes;
    d->base.bpp      = 32u;
    d->base.fb_bytes = fb_bytes;
    return true;
}

bool gcn_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (vram_off >= d->base.vram_bytes) return false;
    if (d->dbg_novsync) vsync = false;
    if (vsync && d->ring_ready && !d->dbg_cpu_flip && (r32(d, kRegCrtcControl + d->crtc_off) & 1u) &&
        gcn_ring_wait_space(d, 48u)) {
        // In the ring: the frame drawn and flushed (EOP fence), the address written, then the CP holds later work
        // until the flip is taken at vblank; the caller does not wait
        const uint64_t surf_mc = d->vram_mc_base + vram_off, wb = d->wb_mc + kWbFlipIdx * 4u;
        const uint32_t seq = ++d->flip_seq;
        const uintptr_t o = d->crtc_off;
        auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
        auto wreg = [&](uintptr_t reg, uint32_t v) {
            emit(pm4_type3(kPm4WriteData, 4u));
            emit(1u << 20); // DST_SEL register, WR_CONFIRM
            emit(static_cast<uint32_t>(reg >> 2));
            emit(0u);
            emit(v);
        };
        w32(d, kRegGrphFlipControl + o, 0u);
        gcn_emit_cache_sync(d, kCoherAll);
        pm4_event_write_eop(emit, kEventCacheFlushAndInvTs, kEventIdxEop, wb, 1u, 0u, seq, 0u, 0u);
        pm4_wait_reg_mem(emit, 3u | 1u << 4, static_cast<uint32_t>(wb), static_cast<uint32_t>(wb >> 32), seq,
                         0xFFFFFFFFu);
        wreg(kRegGrphPrimaryAddrHi + o, static_cast<uint32_t>(surf_mc >> 32) & 0xFFu);
        wreg(kRegGrphSecondaryAddrHi + o, static_cast<uint32_t>(surf_mc >> 32) & 0xFFu);
        wreg(kRegGrphSecondaryAddr + o, static_cast<uint32_t>(surf_mc) & 0xFFFFFF00u);
        wreg(kRegGrphPrimaryAddr + o, static_cast<uint32_t>(surf_mc) & 0xFFFFFF00u);
        pm4_wait_reg_mem(emit, 3u, static_cast<uint32_t>((kRegGrphUpdate + o) >> 2), 0u, 0u, kGrphSurfaceUpdatePending);
        gcn_ring_commit(d);
        ++d->cp_flips;
        return true;
    }

    if (d->ring_ready) gcn_wait_idle(self);
    gcn_hdp_flush(d);
    const uintptr_t off = d->crtc_off;
    const uint64_t surf_mc = d->vram_mc_base + vram_off;
    const uint32_t surf_lo = static_cast<uint32_t>(surf_mc & 0xFFFFFF00u);
    const uint32_t surf_hi = static_cast<uint32_t>((surf_mc >> 32) & 0xFFu);

    w32(d, kRegGrphFlipControl + off, vsync ? 0u : 1u);
    w32(d, kRegGrphUpdate + off, 1u << 16); // LOCK
    w32(d, kRegGrphPrimaryAddrHi + off, surf_hi);
    w32(d, kRegGrphPrimaryAddr + off, surf_lo);
    w32(d, kRegGrphSecondaryAddrHi + off, surf_hi);
    w32(d, kRegGrphSecondaryAddr + off, surf_lo);
    w32(d, kRegGrphUpdate + off, 0u); // UNLOCK

    if (vsync) {
        // GRPH_SURFACE_UPDATE_PENDING clears once the address is taken at vblank
        for (uint32_t i = 0; i < 200000u; ++i) {
            if ((r32(d, kRegGrphUpdate + off) & kGrphSurfaceUpdatePending) == 0u) break;
            asm volatile("" ::: "memory");
        }
    }
    return true;
}

bool gcn_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (d->cursor_va == 0) return false;
    auto* dst = reinterpret_cast<volatile uint32_t*>(d->cursor_va);
    if (argb64x64) {
        for (uint32_t i = 0; i < 64u * 64u; ++i) dst[i] = abi::cpu_to_le32(argb64x64[i]);
    } else {
        for (uint32_t i = 0; i < 64u * 64u; ++i) dst[i] = 0u;
    }
    gcn_hdp_flush(d);

    d->cur_hot_x = hot_x & 63u;
    d->cur_hot_y = hot_y & 63u;

    const uintptr_t off = d->crtc_off;
    const uint64_t cur_mc = d->vram_mc_base + d->cursor_vram_off;
    w32(d, kRegCurUpdate + off, 1u << 16);
    if (d->gen != GcnGen::kSi) {
        w32(d, kRegAlphaControl + off, r32(d, kRegAlphaControl + off) | 1u); // CURSOR_ALPHA_BLND_ENA
    }
    w32(d, kRegCurSurfaceAddrHi + off, static_cast<uint32_t>((cur_mc >> 32) & 0xFFu));
    w32(d, kRegCurSurfaceAddr + off, static_cast<uint32_t>(cur_mc & 0xFFFFFF00u));
    w32(d, kRegCurSize + off, (63u << 16) | 63u);
    w32(d, kRegCurHotSpot + off, (d->cur_hot_x << 16) | d->cur_hot_y);
    w32(d, kRegCurControl + off, (d->cur_visible ? 1u : 0u) | (2u << 8)); // 24bpp + premult alpha
    w32(d, kRegCurUpdate + off, 0u);
    return true;
}

bool gcn_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    d->cur_x = x;
    d->cur_y = y;
    d->cur_visible = visible;

    const uintptr_t off = d->crtc_off;
    int32_t px = x - static_cast<int32_t>(d->cur_hot_x);
    int32_t py = y - static_cast<int32_t>(d->cur_hot_y);
    uint32_t xorig = 0u, yorig = 0u;
    if (px < 0) {
        xorig = (-px > 63) ? 63u : static_cast<uint32_t>(-px);
        px = 0;
    }
    if (py < 0) {
        yorig = (-py > 63) ? 63u : static_cast<uint32_t>(-py);
        py = 0;
    }
    w32(d, kRegCurUpdate + off, 1u << 16);
    w32(d, kRegCurPosition + off, ((static_cast<uint32_t>(px) & 0xFFFFu) << 16) |
                                   (static_cast<uint32_t>(py) & 0xFFFFu));
    w32(d, kRegCurHotSpot + off, (xorig << 16) | yorig);
    w32(d, kRegCurSize + off, (63u << 16) | 63u);
    w32(d, kRegCurControl + off, (visible ? 1u : 0u) | (2u << 8));
    w32(d, kRegCurUpdate + off, 0u);
    return true;
}

// --- Dynamic Vertex Buffer Pool Allocator ---
void gcn_reserve_vb(GcnDev* d, uint32_t bytes) {
    const uint32_t aligned = (bytes + 255u) & ~255u;
    if (d->vb_write_off + aligned > d->vb_pool_bytes) {
        gcn_wait_idle(&d->base);
        d->vb_write_off = 0u;
    }
}

} // namespace fb::gcn
