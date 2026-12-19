// amd-r600: r600_display
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "r600_internal.h"

namespace fb::r600 {


bool r600_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (bpp != 32u) return false;

    const VesaModeTiming* m = find_vesa_mode(width, height);
    if (!m) return false;

    const uint32_t pitch_px = (width + 63u) & ~63u;
    const uint32_t pitch_bytes = pitch_px * 4u;
    const size_t fb_bytes = static_cast<size_t>(pitch_bytes) * height;
    if (fb_bytes > d->base.vram_bytes) return false;

    // Disable VGA & lock CRTC updates
    w32(d, kRegD1VgaControl, 0u);
    w32(d, kRegVgaRenderControl, 0u);
    w32(d, kRegD1CrtcUpdateLock, 1u);
    w32(d, kRegD1CrtcControl, 0u);
    spin_delay(5000u);

    (void)r600_set_pll(d, m->dotclk_khz);

    // Program AVIVO D1CRTC timings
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

    // Program AVIVO D1GRPH primary surface (32bpp ARGB8888 linear)
    const uint32_t fb_mc_lo = static_cast<uint32_t>(d->vram_mc_base & 0xFFFFFF00u);
    w32(d, kRegD1GrphEnable, 1u);
    w32(d, kRegD1GrphControl, (2u << 0) | (0u << 8)); // 32bpp ARGB8888
    w32(d, kRegD1GrphPrimaryAddr, fb_mc_lo);
    w32(d, kRegD1GrphSecondaryAddr, fb_mc_lo);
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

    w32(d, kRegD1CrtcControl, 1u); // CRTC_MASTER_EN
    w32(d, kRegD1CrtcUpdateLock, 0u);

    d->base.width    = width;
    d->base.height   = height;
    d->base.pitch    = pitch_bytes;
    d->base.bpp      = 32u;
    d->base.fb_bytes = fb_bytes;
    return true;
}

bool r600_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (vram_off >= d->base.vram_bytes) return false;

    const uint32_t surf_mc = static_cast<uint32_t>((d->vram_mc_base + vram_off) & 0xFFFFFF00u);
    w32(d, kRegD1GrphFlipControl, vsync ? 0u : 1u);
    w32(d, kRegD1GrphUpdate, 1u << 16); // LOCK
    w32(d, kRegD1GrphPrimaryAddr, surf_mc);
    w32(d, kRegD1GrphSecondaryAddr, surf_mc);
    w32(d, kRegD1GrphUpdate, 0u); // UNLOCK

    if (vsync) {
        for (uint32_t i = 0; i < 200000u; ++i) {
            if ((r32(d, kRegD1GrphUpdate) & (1u << 8)) == 0u) break;
            asm volatile("" ::: "memory");
        }
    }
    return true;
}

bool r600_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (d->cursor_va == 0) return false;
    auto* dst = reinterpret_cast<volatile uint32_t*>(d->cursor_va);
    if (argb64x64) {
        for (uint32_t i = 0; i < 64u * 64u; ++i) dst[i] = abi::cpu_to_le32(argb64x64[i]);
    } else {
        for (uint32_t i = 0; i < 64u * 64u; ++i) dst[i] = 0u;
    }
    asm volatile("" ::: "memory");
    d->cur_hot_x = hot_x & 63u;
    d->cur_hot_y = hot_y & 63u;

    const uint32_t cur_mc = static_cast<uint32_t>((d->vram_mc_base + d->cursor_vram_off) & 0xFFFFFF00u);
    w32(d, kRegD1CurUpdate, 1u << 16);
    w32(d, kRegD1CurSurfaceAddr, cur_mc);
    w32(d, kRegD1CurSize, (63u << 16) | 63u);
    w32(d, kRegD1CurHotSpot, (d->cur_hot_x << 16) | d->cur_hot_y);
    w32(d, kRegD1CurControl, (d->cur_visible ? 1u : 0u) | (2u << 8)); // 24bpp + alpha premult
    w32(d, kRegD1CurUpdate, 0u);
    return true;
}

bool r600_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    d->cur_x = x;
    d->cur_y = y;
    d->cur_visible = visible;

    const uint32_t cx = (x < 0) ? 0u : static_cast<uint32_t>(x);
    const uint32_t cy = (y < 0) ? 0u : static_cast<uint32_t>(y);
    w32(d, kRegD1CurUpdate, 1u << 16);
    w32(d, kRegD1CurPosition, ((cx & 0xFFFFu) << 16) | (cy & 0xFFFFu));
    w32(d, kRegD1CurControl, (visible ? 1u : 0u) | (2u << 8));
    w32(d, kRegD1CurUpdate, 0u);
    return true;
}

// --- Dynamic Vertex Buffer Pool Allocator ---
uint64_t r600_alloc_vb(R600Dev* d, uint32_t bytes, volatile uint32_t** out_cpu) {
    const uint32_t aligned = (bytes + 63u) & ~63u;
    if (d->vb_write_off + aligned > kVbPoolBytes) {
        d->vb_write_off = 0u;
    }
    const uint32_t off = d->vb_write_off;
    d->vb_write_off += aligned;
    *out_cpu = reinterpret_cast<volatile uint32_t*>(d->vb_va + off);
    return d->vram_mc_base + d->vb_vram_off + off;
}

} // namespace fb::r600
