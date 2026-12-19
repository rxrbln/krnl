// amd-gcn: gcn_2d
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gcn_drv_internal.h"

namespace fb::gcn {


bool gcn_emit_dma_fill(GcnDev* d, uint64_t dst_mc, uint32_t data32, uint32_t bytes) {
    if (!d->ring_ready || bytes == 0u) return false;
    constexpr uint32_t kMaxDmaChunk = 0x1FFFFCu; // 4-byte aligned max <= 21-bit byte count (0x1FFFFF)
    auto emit = [d](uint32_t dw) { gcn_ring_emit(d, dw); };
    uint32_t off = 0u;
    while (off < bytes) {
        const uint32_t chunk = (bytes - off > kMaxDmaChunk) ? kMaxDmaChunk : (bytes - off);
        const uint64_t t = dst_mc + off;
        if (!gcn_ring_wait_space(d, 12u)) return false;
        if (d->gen == GcnGen::kSi) {
            emit(pm4_type3(kPm4CpDma, 5u));
            emit(data32);
            emit((2u << 29) | (1u << 31)); // SRC_SEL=DATA(2), CP_SYNC
            emit(static_cast<uint32_t>(t & 0xFFFFFFFFu));
            emit(static_cast<uint32_t>((t >> 32) & 0xFFu));
            emit(chunk);
        } else {
            emit(pm4_type3(kPm4DmaData, 6u));
            emit((2u << 29) | (0u << 20) | (1u << 31)); // SRC=DATA(2), DST=ADDR(0), CP_SYNC
            emit(data32);
            emit(0u);
            emit(static_cast<uint32_t>(t & 0xFFFFFFFFu));
            emit(static_cast<uint32_t>(t >> 32));
            emit(chunk);
        }
        off += chunk;
        if (off < bytes) gcn_ring_commit(d);
    }
    return true;
}

bool fill_rect_2d(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                      uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || w == 0u || h == 0u || pitch_px == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes) return false;
    gcn_pipe_flush_rt(d);

    const uint32_t px = rgb & 0x00FFFFFFu;
    if (x == 0u && w == pitch_px) {
        const uint64_t dst_mc = d->vram_mc_base + dst_vram_off + static_cast<uint64_t>(y) * pitch_px * 4u;
        const uint64_t total64 = static_cast<uint64_t>(w) * h * 4u;
        if (total64 <= d->base.vram_bytes - dst_vram_off && total64 <= 0xFFFFFFFFu) {
            if (!gcn_emit_dma_fill(d, dst_mc, px, static_cast<uint32_t>(total64))) return false;
            gcn_emit_cache_sync(d, kCoherCbActionEna | kCoherCb0DestBaseEna);
            return true;
        }
    }
    for (uint32_t row = 0; row < h; ++row) {
        const uint64_t dst_mc = d->vram_mc_base + dst_vram_off +
                                (static_cast<uint64_t>(y + row) * pitch_px + x) * 4u;
        if (!gcn_emit_dma_fill(d, dst_mc, px, w * 4u)) return false;
        if ((row & 63u) == 63u) gcn_ring_commit(d);
    }
    gcn_emit_cache_sync(d, kCoherCbActionEna | kCoherCb0DestBaseEna);
    return true;
}

bool blit_2d_do(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                    uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    gcn_op(d, 'b');
    if (!d->ring_ready || w == 0u || h == 0u || pitch_px == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || src_vram_off >= d->base.vram_bytes) return false;
    gcn_pipe_flush_rt(d);
    if (d->blit_draw && gcn_blit_2d_draw(d, dst_vram_off, src_vram_off, pitch_px, dx, dy, sx, sy, w, h)) return true;

    const bool reverse = (dst_vram_off == src_vram_off && dy > sy);
    // Same-scanline right-shift overlap cannot be done safely with forward CP DMA
    if (dst_vram_off == src_vram_off && dy == sy && dx > sx && dx < sx + w) {
        return false;
    }
    if (!reverse && dx == 0u && sx == 0u && w == pitch_px) {
        const uint64_t total64 = static_cast<uint64_t>(w) * h * 4u;
        const uint64_t dst_off = static_cast<uint64_t>(dst_vram_off) + static_cast<uint64_t>(dy) * pitch_px * 4u;
        const uint64_t src_off = static_cast<uint64_t>(src_vram_off) + static_cast<uint64_t>(sy) * pitch_px * 4u;
        if (total64 <= 0xFFFFFFFFu &&
            dst_off + total64 <= d->base.vram_bytes &&
            src_off + total64 <= d->base.vram_bytes) {
            if (!gcn_emit_dma_copy(d, d->vram_mc_base + dst_off, d->vram_mc_base + src_off,
                                   static_cast<uint32_t>(total64))) return false;
            gcn_emit_cache_sync(d, kCoherCbActionEna | kCoherCb0DestBaseEna);
            return true;
        }
    }
    for (uint32_t i = 0; i < h; ++i) {
        const uint32_t row = reverse ? (h - 1u - i) : i;
        const uint64_t dst_mc = d->vram_mc_base + dst_vram_off +
                                (static_cast<uint64_t>(dy + row) * pitch_px + dx) * 4u;
        const uint64_t src_mc = d->vram_mc_base + src_vram_off +
                                (static_cast<uint64_t>(sy + row) * pitch_px + sx) * 4u;
        if (!gcn_emit_dma_copy(d, dst_mc, src_mc, w * 4u)) return false;
        if ((i & 63u) == 63u) gcn_ring_commit(d);
    }
    gcn_emit_cache_sync(d, kCoherCbActionEna | kCoherCb0DestBaseEna);
    return true;
}

// The copy as a tracked operation: CPU writes to its source wait for its fence, to its destination for idle
bool blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                    uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    const bool clean = gcn_track_clean(d);
    if (!blit_2d_do(self, dst_vram_off, src_vram_off, pitch_px, dx, dy, sx, sy, w, h)) return false;
    const uint64_t pb = uint64_t{pitch_px} * 4u;
    auto rows = [&](uint32_t off, uint32_t x, uint32_t y) { return uint64_t{off} + y * pb + uint64_t{x} * 4u; };
    const bool ok = gcn_ring_wait_space(d, 6u) && gcn_track_fence(d) && clean &&
                    gcn_track_add(d, rows(src_vram_off, sx, sy), rows(src_vram_off, sx + w, sy + h - 1u), false) &&
                    gcn_track_add(d, rows(dst_vram_off, dx, dy), rows(dst_vram_off, dx + w, dy + h - 1u), true);
    gcn_track_done(d, ok);
    return true;
}

bool gcn_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                      uint32_t rgb) {
    gcn_op(reinterpret_cast<GcnDev*>(self), 'f');
    const bool ok = fill_rect_2d(self, dst_vram_off, pitch_px, x, y, w, h, rgb);
    const uint32_t v[7] = {dst_vram_off, pitch_px, x, y, w, h, rgb};
    gcn_trace_op(reinterpret_cast<GcnDev*>(self), "fill", v, 7u, ok);
    return ok;
}

bool gcn_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px, uint32_t dx, uint32_t dy,
                    uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    const bool ok = blit_2d(self, dst_vram_off, src_vram_off, pitch_px, dx, dy, sx, sy, w, h);
    const uint32_t v[9] = {dst_vram_off, src_vram_off, pitch_px, dx, dy, sx, sy, w, h};
    gcn_trace_op(reinterpret_cast<GcnDev*>(self), "blit2d", v, 9u, ok);
    return ok;
}

bool mono_1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
               uint32_t fg_rgb, uint32_t bg_rgb, const uint8_t* bits, size_t bits_len) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || !bits || w == 0u || h == 0u || pitch_px == 0u) return false;
    if (dst_vram_off >= d->base.vram_bytes || d->mono_va == 0) return false;
    const size_t row_bytes = (w + 7u) / 8u;
    if (bits_len < row_bytes * h) return false;
    if (static_cast<size_t>(w) * h * 4u > kMonoScratchBytes) return false;
    gcn_pipe_flush_rt(d);

    const uint32_t fg = abi::cpu_to_le32(fg_rgb & 0x00FFFFFFu);
    const uint32_t bg = abi::cpu_to_le32(bg_rgb & 0x00FFFFFFu);
    auto* scratch = reinterpret_cast<volatile uint32_t*>(d->mono_va);
    for (uint32_t row = 0; row < h; ++row) {
        const uint8_t* src_row = bits + row * row_bytes;
        volatile uint32_t* dst_row = scratch + row * w;
        for (uint32_t col = 0; col < w; ++col) {
            const bool set = ((src_row[col >> 3] >> (7u - (col & 7u))) & 1u) != 0u;
            dst_row[col] = set ? fg : bg;
        }
    }
    gcn_hdp_flush(d);

    for (uint32_t row = 0; row < h; ++row) {
        const uint64_t dst_mc = d->vram_mc_base + dst_vram_off +
                                (static_cast<uint64_t>(y + row) * pitch_px + x) * 4u;
        const uint64_t src_mc = d->vram_mc_base + d->mono_vram_off + static_cast<uint64_t>(row) * w * 4u;
        if (!gcn_emit_dma_copy(d, dst_mc, src_mc, w * 4u)) return false;
        if ((row & 63u) == 63u) gcn_ring_commit(d);
    }
    gcn_emit_cache_sync(d, kCoherCbActionEna | kCoherCb0DestBaseEna);
    gcn_ring_commit(d);
    return true;
}

bool gcn_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w,
                          uint32_t h, uint32_t fg_rgb, uint32_t bg_rgb, const uint8_t* bits, size_t bits_len) {
    const bool ok = mono_1bpp(self, dst_vram_off, pitch_px, x, y, w, h, fg_rgb, bg_rgb, bits, bits_len);
    const uint32_t v[8] = {dst_vram_off, pitch_px, x, y, w, h, fg_rgb, bg_rgb};
    gcn_trace_op(reinterpret_cast<GcnDev*>(self), "mono", v, 8u, ok);
    return ok;
}

bool gcn_hw_clear_z16(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                      uint32_t w, uint32_t h, uint16_t z16) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || w == 0u || h == 0u || pitch_px == 0u || z_vram_off >= d->base.vram_bytes) return false;
    gcn_pipe_flush_rt(d);
    if (d->last_z_clear_off != z_vram_off || d->last_z_clear_h != h) {
        d->last_z_off = 0xFFFFFFFFu;
    }
    d->last_z_clear_off = z_vram_off;
    d->last_z_clear_h   = h;
    // The whole Z plane of the BO's layout (pipe_zs_size): a constant fill does not depend on the tiling
    GcnZsLayout l;
    if (!gcn_zs_layout(gpu::pipe::PipeFmt::kZ16Unorm, w, h, pitch_px * 2u, l) || l.z_bytes > 0xFFFFFFFFu ||
        static_cast<uint64_t>(z_vram_off) + l.z_bytes > d->base.vram_bytes)
        return false;
    const uint32_t zpair = static_cast<uint32_t>(z16) | (static_cast<uint32_t>(z16) << 16);
    if (!gcn_emit_dma_fill(d, d->vram_mc_base + z_vram_off, zpair, static_cast<uint32_t>(l.z_bytes))) return false;
    gcn_emit_cache_sync(d, kCoherDbActionEna | kCoherDbDestBaseEna);
    return true;
}

bool gcn_hw_clear_z24s8(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                        uint32_t w, uint32_t h, uint32_t z24_s8, uint32_t clear_mask) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (!d->ring_ready || w == 0u || h == 0u || pitch_px == 0u || z_vram_off >= d->base.vram_bytes) return false;
    gcn_pipe_flush_rt(d);
    GcnZsLayout l;
    if (!gcn_zs_layout(gpu::pipe::PipeFmt::kZ24UnormS8Uint, w, h, pitch_px * 4u, l) || l.total > 0xFFFFFFFFu ||
        static_cast<uint64_t>(z_vram_off) + l.total > d->base.vram_bytes)
        return false;
    if (d->last_z_clear_off != z_vram_off || d->last_z_clear_h != h) {
        d->last_z_off = 0xFFFFFFFFu;
    }
    d->last_z_clear_off = z_vram_off;
    d->last_z_clear_h   = h;
    // Z_24 words hold the depth in bits 0-23; the stencil plane follows the Z plane
    if ((clear_mask & 1u) &&
        !gcn_emit_dma_fill(d, d->vram_mc_base + z_vram_off, z24_s8 & 0xFFFFFFu, static_cast<uint32_t>(l.z_bytes)))
        return false;
    if ((clear_mask & 2u) && !gcn_emit_dma_fill(d, d->vram_mc_base + z_vram_off + l.s_off, (z24_s8 >> 24) * 0x01010101u,
                                                 static_cast<uint32_t>(l.s_bytes)))
        return false;
    gcn_emit_cache_sync(d, kCoherDbActionEna | kCoherDbDestBaseEna);
    return true;
}

// --- 3D Pipeline State & Draw Hooks ---
void gcn_hw_set_3d_state(FbDev* self, uint32_t state_flags,
                         uint32_t sx, uint32_t sy, uint32_t sw, uint32_t sh) {
    auto* d = reinterpret_cast<GcnDev*>(self);
    if (d->state_flags == state_flags && d->sc_x == sx && d->sc_y == sy && d->sc_w == sw && d->sc_h == sh) {
        return;
    }
    d->state_flags = state_flags;
    d->sc_x = sx; d->sc_y = sy; d->sc_w = sw; d->sc_h = sh;
    d->state_dirty = true;
}

} // namespace fb::gcn
