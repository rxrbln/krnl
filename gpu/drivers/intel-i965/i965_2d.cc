// intel-i965: i965_2d
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "i965_internal.h"

namespace fb::i965 {


bool i965_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                     uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (!d->ring_ready || w == 0u || h == 0u || pitch_px == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || src_vram_off >= d->base.vram_bytes) return false;
    if (!i965_ring_wait_space(d, 8u)) return false;

    const uint32_t pitch_bytes = pitch_px * 4u;
    i965_ring_emit(d, kXySrcCopyBlt | kBltWriteAlpha | kBltWriteRgb | 6u);
    i965_ring_emit(d, kBltDepth32 | (0xCCu << 16) | (pitch_bytes & 0xFFFFu));
    i965_ring_emit(d, ((dy & 0xFFFFu) << 16) | (dx & 0xFFFFu));
    i965_ring_emit(d, (((dy + h) & 0xFFFFu) << 16) | ((dx + w) & 0xFFFFu));
    i965_ring_emit(d, dst_vram_off);
    i965_ring_emit(d, ((sy & 0xFFFFu) << 16) | (sx & 0xFFFFu));
    i965_ring_emit(d, pitch_bytes & 0xFFFFu);
    i965_ring_emit(d, src_vram_off);
    i965_ring_commit(d);
    d->last_engine = 1u;
    return true;
}

bool i965_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                           uint32_t fg_rgb, uint32_t bg_rgb,
                           const uint8_t* bits, size_t bits_len) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (!d->ring_ready || !bits || w == 0u || h == 0u || pitch_px == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes) return false;
    const uint32_t row_bytes = (w + 7u) >> 3;
    const uint64_t total_bytes64 = static_cast<uint64_t>(row_bytes) * h;
    if (total_bytes64 > bits_len || total_bytes64 > 1000u) return false;
    const uint32_t total_bytes = static_cast<uint32_t>(total_bytes64);
    const uint32_t imm_dwords = (total_bytes + 3u) >> 2;
    if (imm_dwords > 250u) return false; // 5 + imm_dwords must fit in 8-bit length field (<= 255)
    if (!i965_ring_wait_space(d, 7u + imm_dwords)) return false;

    const uint32_t pitch_bytes = pitch_px * 4u;
    i965_ring_emit(d, kXyMonoSrcCopyImm | kBltWriteAlpha | kBltWriteRgb | ((5u + imm_dwords) & 0xFFu));
    i965_ring_emit(d, kBltDepth32 | (0xCCu << 16) | (pitch_bytes & 0xFFFFu));
    i965_ring_emit(d, ((y & 0xFFFFu) << 16) | (x & 0xFFFFu));
    i965_ring_emit(d, (((y + h) & 0xFFFFu) << 16) | ((x + w) & 0xFFFFu));
    i965_ring_emit(d, dst_vram_off);
    i965_ring_emit(d, bg_rgb);
    i965_ring_emit(d, fg_rgb);
    for (uint32_t i = 0; i < imm_dwords; ++i) {
        uint32_t dw = 0u;
        for (uint32_t b = 0; b < 4u; ++b) {
            const uint32_t idx = i * 4u + b;
            if (idx < total_bytes) dw |= static_cast<uint32_t>(bits[idx]) << (b * 8u);
        }
        i965_ring_emit(d, dw);
    }
    i965_ring_commit(d);
    return true;
}

bool i965_hw_clear_z16(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                       uint32_t w, uint32_t h, uint16_t z16) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    if (!d->ring_ready || w == 0u || h == 0u || pitch_px == 0u) return false;
    if (z_vram_off >= d->base.vram_bytes) return false;
    if (!i965_ring_wait_space(d, 6u)) return false;

    const uint32_t pitch_bytes = pitch_px * 2u;
    const uint32_t fill = (static_cast<uint32_t>(z16) << 16) | z16;
    i965_ring_emit(d, kXyColorBlt | 4u);
    i965_ring_emit(d, kBltDepth16 | (0xF0u << 16) | (pitch_bytes & 0xFFFFu));
    i965_ring_emit(d, 0u);
    i965_ring_emit(d, ((h & 0xFFFFu) << 16) | (w & 0xFFFFu));
    i965_ring_emit(d, z_vram_off);
    i965_ring_emit(d, fill);
    i965_ring_commit(d);
    d->last_engine = 1u;
    return true;
}

bool i965_hw_clear_z24s8(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                         uint32_t w, uint32_t h, uint32_t z24_s8, uint32_t /*clear_mask*/) {
    return i965_hw_fill_rect(self, z_vram_off, pitch_px, 0u, 0u, w, h, z24_s8);
}

// --- 3D State Setters ---
void i965_hw_set_3d_state(FbDev* self, uint32_t state_flags,
                          uint32_t sx, uint32_t sy, uint32_t sw, uint32_t sh) {
    auto* d = reinterpret_cast<I965Dev*>(self);
    d->state_flags = state_flags;
    d->scissor_x = sx; d->scissor_y = sy;
    d->scissor_w = sw; d->scissor_h = sh;
    d->state_dirty = true;
}

} // namespace fb::i965
