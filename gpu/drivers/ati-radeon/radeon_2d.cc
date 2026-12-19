// ati-radeon: radeon_2d
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "radeon_internal.h"

namespace fb::radeon {


void radeon_copy(RadeonDev* r, uint32_t dst, uint32_t dpitch, uint32_t dx, uint32_t dy, uint32_t src, uint32_t spitch, uint32_t sx, uint32_t sy,
                 uint32_t w, uint32_t h, uint32_t cpp) {
    radeon_cp_flush_3d(r);
    radeon_invalidate_cache(r);
    uint32_t dir = 3u;
    if (dst == src) { // from the far end where the rectangles may overlap
        if (dy > sy) dir &= ~2u, sy += h - 1u, dy += h - 1u;
        if (dx > sx) dir &= ~1u, sx += w - 1u, dx += w - 1u;
    }
    radeon_emit_reg(r, kRegDpGuiMasterCntl, kGmcSrcPitchOffCntl | kGmcDstPitchOffCntl | (cpp == 2u ? kGmcDst16Bpp : kGmcDst32Bpp) |
                                                kGmcSrcDatatypeColor | kGmcRop3SrcCopy | kGmcDpSrcSourceMem | kGmcClrCmpCntlDis | kGmcAuxClipDis);
    radeon_emit_reg(r, kRegSrcPitchOffset, radeon_pitch_offset(r, src, spitch, cpp, sx));
    radeon_emit_reg(r, kRegDstPitchOffset, radeon_pitch_offset(r, dst, dpitch, cpp, dx));
    radeon_emit_reg(r, kRegDpCntl, dir);
    radeon_emit_reg(r, kRegSrcYX, sy << 16 | sx);
    radeon_emit_reg(r, kRegDstYX, dy << 16 | dx);
    radeon_emit_reg(r, kRegDstHeightWidth, h << 16 | w);
    if (!r->cp_enabled) radeon_wait_idle(&r->base);
}

// Rectangle of a buffer the 2D engine can address
bool radeon_rect_ok(const RadeonDev* r, uint32_t off, uint32_t pitch_px, uint32_t cpp, uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    if (pitch_px == 0u || pitch_px > 4096u || ((pitch_px * cpp) & 63u) != 0u || x > pitch_px || w > pitch_px - x || y > 8191u || h > 8191u) return false;
    return uint64_t{off} + (uint64_t{y} + h) * pitch_px * cpp <= r->base.vram_bytes;
}

bool radeon_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                         uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    if (w == 0u || h == 0u) return true;
    auto* r = reinterpret_cast<RadeonDev*>(self);
    if (!radeon_rect_ok(r, dst_vram_off, pitch_px, 4u, x, y, w, h)) return false;
    radeon_fill(r, dst_vram_off, pitch_px * 4u, 4u, {x, y, w, h}, rgb & 0x00FFFFFFu, ~0u);
    return true;
}

bool radeon_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                       uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    if (w == 0u || h == 0u) return true;
    auto* r = reinterpret_cast<RadeonDev*>(self);
    if (!radeon_rect_ok(r, dst_vram_off, pitch_px, 4u, dx, dy, w, h) || !radeon_rect_ok(r, src_vram_off, pitch_px, 4u, sx, sy, w, h)) return false;
    radeon_copy(r, dst_vram_off, pitch_px * 4u, dx, dy, src_vram_off, pitch_px * 4u, sx, sy, w, h, 4u);
    return true;
}

bool radeon_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                             uint32_t fg_rgb, uint32_t bg_rgb,
                             const uint8_t* bits, size_t bits_len) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    if (!bits || w == 0u || h == 0u || (w & 7u) != 0u || !radeon_rect_ok(r, dst_vram_off, pitch_px, 4u, x, y, w, h)) return false;
    const size_t row_bytes = w / 8u;
    const size_t need_bytes = row_bytes * h;
    if (bits_len < need_bytes) return false;

    // Drain any pending CP ring commands before direct HOST_DATA0 expansion.
    radeon_cp_flush_3d(r);
    radeon_invalidate_cache(r);
    if (r->cp_enabled && r->cp_pending > 0u) {
        (void)radeon_cp_flush(r);
    }
    const uintptr_t mmio = r->mmio;
    radeon_wait_fifo(mmio, 11u);
    w32(mmio, kRegDpGuiMasterCntl,
        kGmcDstPitchOffCntl | kGmcBrushNone | kGmcDst32Bpp |
        kGmcSrcDatatypeMonoFgBg | kGmcRop3SrcCopy | kGmcDpSrcSourceHost |
        kGmcClrCmpCntlDis | kGmcAuxClipDis);
    w32(mmio, kRegDpDatatype, r32(mmio, kRegDpDatatype) | kDpBytePixOrder);
    w32(mmio, kRegDstPitchOffset, radeon_pitch_offset(r, dst_vram_off, pitch_px * 4u, 4u, x));
    w32(mmio, kRegDpSrcFrgdClr, fg_rgb & 0x00FFFFFFu);
    w32(mmio, kRegDpSrcBkgdClr, bg_rgb & 0x00FFFFFFu);
    w32(mmio, kRegDpWriteMask, 0xFFFFFFFFu);
    w32(mmio, kRegDpCntl, 3u); // DST_X_LEFT_TO_RIGHT | DST_Y_TOP_TO_BOTTOM
    w32(mmio, kRegDstYX, (y << 16) | (x & 0xFFFFu));
    w32(mmio, kRegDstHeightWidth, (h << 16) | (w & 0xFFFFu));

    const size_t total_words = (need_bytes + 3u) / 4u;
    const size_t full_words = need_bytes / 4u;
    const size_t rem_bytes = need_bytes & 3u;

    uint32_t fifo = 0u;
    for (size_t i = 0; i < total_words; ++i) {
        if (fifo == 0u) {
            for (uint32_t spin = 0; spin < 200000u; ++spin) {
                fifo = r32(mmio, kRegRbbmStatus) & kRbbmFifoMask;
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
        w32(mmio, reg, word);
        if (fifo > 0u) --fifo;
    }

    radeon_wait_idle_mmio(r);
    return true;
}

bool radeon_hw_clear_z16(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                         uint32_t w, uint32_t h, uint16_t z16) {
    if (w == 0u || h == 0u) return true;
    auto* r = reinterpret_cast<RadeonDev*>(self);
    if (!radeon_rect_ok(r, z_vram_off, pitch_px, 2u, 0, 0, w, h)) return false;
    radeon_fill(r, z_vram_off, pitch_px * 2u, 2u, {0, 0, w, h}, z16, ~0u);
    return true;
}

bool radeon_hw_clear_z24s8(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                           uint32_t w, uint32_t h, uint32_t z24_s8, uint32_t clear_mask) {
    if (w == 0u || h == 0u) return true;
    auto* r = reinterpret_cast<RadeonDev*>(self);
    if (!radeon_rect_ok(r, z_vram_off, pitch_px, 4u, 0, 0, w, h)) return false;
    radeon_fill(r, z_vram_off, pitch_px * 4u, 4u, {0, 0, w, h}, z24_s8, (clear_mask & 1u ? 0x00FFFFFFu : 0u) | (clear_mask & 2u ? 0xFF000000u : 0u));
    return true;
}

// --- KMS Modesetting & Scanout ---
bool radeon_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    auto* r = reinterpret_cast<RadeonDev*>(self);
    radeon_cp_flush_3d(r);
    if (r->cp_enabled && r->cp_pending > 0u) {
        (void)radeon_cp_flush(r);
    }
    const uintptr_t mmio = r->mmio;
    if (vsync) {
        const uint32_t vact = r->base.height ? r->base.height : 768u;
        auto in_vblank = [&]() -> bool {
            if ((r32(mmio, kRegCrtcStatus) & 1u) != 0u) return true;
            const uint32_t cur_line = (r32(mmio, kRegCrtcVlineCrnt) >> 16) & 0x7FFu;
            return cur_line >= vact;
        };
        // Wait for leading edge of CRTC1 vertical blanking interval.
        for (uint32_t i = 0; i < 400000u && in_vblank(); ++i) {}
        for (uint32_t i = 0; i < 400000u && !in_vblank(); ++i) {}
    }
    w32(mmio, kRegCrtcOffsetCntl, 0u);
    w32(mmio, kRegCrtcOffset, vram_off & ~0x3Fu);
    r->scanout_vram_off = vram_off;
    return true;
}

} // namespace fb::radeon
