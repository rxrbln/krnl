// amd-r300: r300_2d
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "r300_internal.h"

namespace fb::r300 {


void r300_init_2d(R300Dev* d) {
    r300_wait_fifo(d, 8u);
    w32(d, kRegDefaultScBottomR, (0x1FFFu << 16) | 0x1FFFu);
    w32(d, kRegScTopLeft, 0u);
    w32(d, kRegScBottomRight, (0x1FFFu << 16) | 0x1FFFu);
    w32(d, kRegDpWriteMask, 0xFFFFFFFFu);
    w32(d, kRegIsyncCntl, 0x0000001Fu); // Hardware 2D<->3D auto-sync
    r300_flush_caches_mmio(d);
    r300_invalidate_cache(d);
}

bool r300_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    if (w == 0u || h == 0u) return true;
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (pitch_px == 0u || pitch_px > 4096u || ((pitch_px * 4u) & 63u) != 0u || x > pitch_px || w > pitch_px - x) return false;
    const uint64_t hw_pitch = r300_hw_pitch_bytes(pitch_px, 4u);
    if (static_cast<uint64_t>(dst_vram_off) + (static_cast<uint64_t>(y) + h) * hw_pitch > d->base.vram_bytes) {
        return false;
    }
    r300_sync_3d_to_2d(d);
    r300_emit_reg(d, kRegDpGuiMasterCntl,
        kGmcDstPitchOffCntl | kGmcDst32Bpp | kGmcBrushSolidColor |
        kGmcRop3PatCopy | kGmcClrCmpCntlDis | kGmcAuxClipDis);
    r300_emit_reg(d, kRegDstPitchOffset, r300_pitch_offset_bpp(d->mc_fb_base, dst_vram_off, pitch_px, 4u));
    r300_emit_reg(d, kRegDpBrushFrgdClr, rgb & 0x00FFFFFFu);
    r300_emit_reg(d, kRegDpCntl, 3u);
    r300_emit_reg(d, kRegDstYX, (y << 16) | (x & 0xFFFFu));
    r300_emit_reg(d, kRegDstHeightWidth, (h << 16) | (w & 0xFFFFu));
    d->cp_2d_dirty = true;
    if (!d->cp_enabled) r300_hw_wait_idle(self);
    return true;
}

bool r300_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                     uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    if (w == 0u || h == 0u) return true;
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (pitch_px == 0u || pitch_px > 4096u || ((pitch_px * 4u) & 63u) != 0u || dx > pitch_px || w > pitch_px - dx ||
        sx > pitch_px || w > pitch_px - sx) return false;
    const uint64_t hw_pitch = r300_hw_pitch_bytes(pitch_px, 4u);
    if (static_cast<uint64_t>(dst_vram_off) + (static_cast<uint64_t>(dy) + h) * hw_pitch > d->base.vram_bytes) {
        return false;
    }
    if (static_cast<uint64_t>(src_vram_off) + (static_cast<uint64_t>(sy) + h) * hw_pitch > d->base.vram_bytes) {
        return false;
    }
    r300_sync_3d_to_2d(d);
    uint32_t dir = 3u;
    uint32_t sx_e = sx, sy_e = sy, dx_e = dx, dy_e = dy;
    if (dst_vram_off == src_vram_off) {
        if (dy > sy) { dir &= ~2u; sy_e += h - 1u; dy_e += h - 1u; }
        if (dx > sx) { dir &= ~1u; sx_e += w - 1u; dx_e += w - 1u; }
    }
    r300_emit_reg(d, kRegDpGuiMasterCntl,
        kGmcSrcPitchOffCntl | kGmcDstPitchOffCntl | kGmcDst32Bpp |
        kGmcSrcDatatypeColor | kGmcRop3SrcCopy | kGmcDpSrcSourceMem |
        kGmcClrCmpCntlDis | kGmcAuxClipDis);
    r300_emit_reg(d, kRegSrcPitchOffset, r300_pitch_offset_bpp(d->mc_fb_base, src_vram_off, pitch_px, 4u));
    r300_emit_reg(d, kRegDstPitchOffset, r300_pitch_offset_bpp(d->mc_fb_base, dst_vram_off, pitch_px, 4u));
    r300_emit_reg(d, kRegDpCntl, dir);
    r300_emit_reg(d, kRegSrcYX, (sy_e << 16) | (sx_e & 0xFFFFu));
    r300_emit_reg(d, kRegDstYX, (dy_e << 16) | (dx_e & 0xFFFFu));
    r300_emit_reg(d, kRegDstHeightWidth, (h << 16) | (w & 0xFFFFu));
    d->cp_2d_dirty = true;
    if (!d->cp_enabled) r300_hw_wait_idle(self);
    return true;
}

bool r300_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                           uint32_t fg_rgb, uint32_t bg_rgb,
                           const uint8_t* bits, size_t bits_len) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (!bits || w == 0u || h == 0u || (w & 7u) != 0u || pitch_px == 0u || pitch_px > 4096u || ((pitch_px * 4u) & 63u) != 0u) return false;
    if (x > pitch_px || w > pitch_px - x) return false;
    const uint64_t hw_pitch = r300_hw_pitch_bytes(pitch_px, 4u);
    if (static_cast<uint64_t>(dst_vram_off) + (static_cast<uint64_t>(y) + h) * hw_pitch > d->base.vram_bytes) {
        return false;
    }
    const size_t need_bytes = (w / 8u) * h;
    if (bits_len < need_bytes) return false;

    r300_sync_3d_to_2d(d);
    if (d->cp_enabled && d->cp_pending > 0u) {
        (void)r300_cp_flush(d);
    }

    r300_wait_fifo(d, 11u);
    w32(d, kRegDpGuiMasterCntl,
        kGmcDstPitchOffCntl | kGmcBrushNone | kGmcDst32Bpp |
        kGmcSrcDatatypeMonoFgBg | kGmcRop3SrcCopy | kGmcDpSrcSourceHost |
        kGmcClrCmpCntlDis | kGmcAuxClipDis);
    w32(d, kRegDpDatatype, r32(d, kRegDpDatatype) | kDpBytePixOrder);
    w32(d, kRegDstPitchOffset, r300_pitch_offset_bpp(d->mc_fb_base, dst_vram_off, pitch_px, 4u));
    w32(d, kRegDpSrcFrgdClr, fg_rgb & 0x00FFFFFFu);
    w32(d, kRegDpSrcBkgdClr, bg_rgb & 0x00FFFFFFu);
    w32(d, kRegDpWriteMask, 0xFFFFFFFFu);
    w32(d, kRegDpCntl, 3u);
    w32(d, kRegDstYX, (y << 16) | (x & 0xFFFFu));
    w32(d, kRegDstHeightWidth, (h << 16) | (w & 0xFFFFu));

    const size_t total_words = (need_bytes + 3u) / 4u;
    const size_t full_words = need_bytes / 4u;
    const size_t rem_bytes = need_bytes & 3u;
    uint32_t fifo = 0u;
    for (size_t i = 0; i < total_words; ++i) {
        if (fifo == 0u) {
            for (uint32_t spin = 0; spin < 200000u; ++spin) {
                fifo = r32(d, kRegRbbmStatus) & kRbbmFifoMask;
                if (fifo > 0u) break;
            }
        }
        uint32_t word = 0u;
        if (i < full_words) {
            word = abi::rd_le32(bits + i * 4u);
        } else if (rem_bytes > 0u) {
            uint8_t tail[4]{};
            for (size_t k = 0; k < rem_bytes; ++k) tail[k] = bits[full_words * 4u + k];
            word = abi::rd_le32(tail);
        }
        const uintptr_t reg = (i + 1u == total_words) ? kRegHostDataLast : kRegHostData0;
        w32(d, reg, word);
        if (fifo > 0u) --fifo;
    }

    r300_wait_idle_mmio(d);
    return true;
}

bool r300_hw_clear_z16(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                       uint32_t w, uint32_t h, uint16_t z16) {
    if (w == 0u || h == 0u) return true;
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (pitch_px == 0u || pitch_px > 4096u || ((pitch_px * 2u) & 63u) != 0u || w > pitch_px || h > 4095u) return false;
    const uint64_t hw_pitch = r300_hw_pitch_bytes(pitch_px, 2u);
    if (static_cast<uint64_t>(z_vram_off) + static_cast<uint64_t>(h) * hw_pitch > d->base.vram_bytes) {
        return false;
    }
    r300_sync_3d_to_2d(d);
    r300_emit_reg(d, kRegDpGuiMasterCntl,
        kGmcDstPitchOffCntl | kGmcDst16Bpp | kGmcBrushSolidColor |
        kGmcRop3PatCopy | kGmcClrCmpCntlDis | kGmcAuxClipDis);
    r300_emit_reg(d, kRegDstPitchOffset, r300_pitch_offset_bpp(d->mc_fb_base, z_vram_off, pitch_px, 2u));
    r300_emit_reg(d, kRegDpWriteMask, 0xFFFFFFFFu);
    r300_emit_reg(d, kRegDpBrushFrgdClr, static_cast<uint32_t>(z16));
    r300_emit_reg(d, kRegDpCntl, 3u);
    r300_emit_reg(d, kRegDstYX, 0u);
    r300_emit_reg(d, kRegDstHeightWidth, (h << 16) | (w & 0xFFFFu));
    d->cp_2d_dirty = true;
    if (!d->cp_enabled) r300_hw_wait_idle(self);
    return true;
}

bool r300_hw_clear_z24s8(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                         uint32_t w, uint32_t h, uint32_t z24_s8, uint32_t clear_mask) {
    if (w == 0u || h == 0u) return true;
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (pitch_px == 0u || pitch_px > 4096u || ((pitch_px * 4u) & 63u) != 0u || w > pitch_px || h > 4095u) return false;
    const uint64_t hw_pitch = r300_hw_pitch_bytes(pitch_px, 4u);
    if (static_cast<uint64_t>(z_vram_off) + static_cast<uint64_t>(h) * hw_pitch > d->base.vram_bytes) {
        return false;
    }
    const uint32_t wmask = ((clear_mask & 1u) ? 0x00FFFFFFu : 0u) |
                           ((clear_mask & 2u) ? 0xFF000000u : 0u);
    if (wmask == 0u) return true;
    r300_sync_3d_to_2d(d);
    r300_emit_reg(d, kRegDpGuiMasterCntl,
        kGmcDstPitchOffCntl | kGmcDst32Bpp | kGmcBrushSolidColor |
        kGmcRop3PatCopy | kGmcClrCmpCntlDis | kGmcAuxClipDis);
    r300_emit_reg(d, kRegDstPitchOffset, r300_pitch_offset_bpp(d->mc_fb_base, z_vram_off, pitch_px, 4u));
    r300_emit_reg(d, kRegDpWriteMask, wmask);
    r300_emit_reg(d, kRegDpBrushFrgdClr, z24_s8);
    r300_emit_reg(d, kRegDpCntl, 3u);
    r300_emit_reg(d, kRegDstYX, 0u);
    r300_emit_reg(d, kRegDstHeightWidth, (h << 16) | (w & 0xFFFFu));
    r300_emit_reg(d, kRegDpWriteMask, 0xFFFFFFFFu);
    d->cp_2d_dirty = true;
    if (!d->cp_enabled) r300_hw_wait_idle(self);
    return true;
}

// --- 3D State Setters ---
void r300_hw_set_3d_state(FbDev* self, uint32_t state_flags,
                          uint32_t sx, uint32_t sy, uint32_t sw, uint32_t sh) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    d->state_flags = state_flags;
    d->sc_x = sx; d->sc_y = sy; d->sc_w = sw; d->sc_h = sh;
}

} // namespace fb::r300
