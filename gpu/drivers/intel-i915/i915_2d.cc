// intel-i915: i915_2d
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "i915_internal.h"

namespace fb::i915 {


static bool copy32(FbDev* self, const Area& dst, const Area& src, uint32_t w, uint32_t h) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (!d->ring_ready || !w || !h) return false;
    const auto valid = [&](const Area& a) {
        return a.off <= 0xffffffffu && !(a.off & 3u) && !(a.pitch & 3u) && a.pitch < 32768u &&
               a.x < a.pitch / 4u && w <= a.pitch / 4u - a.x && a.y < 32768u && h <= 32767u - a.y &&
               a.off + uint64_t{a.y + h} * a.pitch <= vram_end(*self, a.off);
    };
    if (!valid(dst) || !valid(src)) return false;
    const uint32_t dx = dst.x, dy = dst.y, sx = src.x, sy = src.y;
    if (!i915_ring_wait_space(d, 10u)) return false;
    if (d->last_engine == 2u) { i915_ring_emit(d, kMiFlush); d->cache_valid = false; }
    i915_ring_emit(d, kXySrcCopyBlt | kBltWriteRgb | kBltWriteAlpha | 6u);
    i915_ring_emit(d, kBltDepth32 | (0xCCu << 16) | (dst.pitch));
    i915_ring_emit(d, (dy << 16) | (dx & 0xFFFFu));
    i915_ring_emit(d, ((dy + h) << 16) | ((dx + w) & 0xFFFFu));
    i915_ring_emit(d, static_cast<uint32_t>(dst.off));
    i915_ring_emit(d, (sy << 16) | (sx & 0xFFFFu));
    i915_ring_emit(d, src.pitch);
    i915_ring_emit(d, static_cast<uint32_t>(src.off));
    i915_ring_commit(d);
    d->last_engine = 1u;
    return true;
}

bool pineview_copy_area(FbDev* self, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes) {
    // Different strides are safe for disjoint allocations. Leave aliasing to the CPU.
    if (bytes != 4u || dst.off > 0xffffffffu || src.off > 0xffffffffu ||
        dst.y > 32767u || src.y > 32767u || h > 32767u) return false;
    if (dst.off < src.off + uint64_t{src.y + h} * src.pitch &&
        src.off < dst.off + uint64_t{dst.y + h} * dst.pitch) return false;
    return copy32(self, dst, src, w, h);
}

bool i915_hw_blit_2d(FbDev* self, uint32_t dst, uint32_t src, uint32_t pitch_px,
                     uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    if (pitch_px >= 8192u) return false;
    return copy32(self, {dst, pitch_px * 4u, dx, dy}, {src, pitch_px * 4u, sx, sy}, w, h);
}

bool i915_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                           uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                           uint32_t fg_rgb, uint32_t bg_rgb,
                           const uint8_t* bits, size_t bits_len) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (!d->ring_ready || !bits || w == 0u || h == 0u || (w & 7u) != 0u || pitch_px == 0u) return false;
    const uint32_t pitch_bytes = pitch_px * 4u;
    if (pitch_bytes > 0xFFFFu) return false;
    if (static_cast<uint64_t>(dst_vram_off) + static_cast<uint64_t>(y + h) * pitch_bytes > d->base.vram_bytes) {
        return false;
    }
    const size_t src_row_bytes = w >> 3;
    if (bits_len < src_row_bytes * h) return false;

    // XY_MONO_SRC_COPY_IMMEDIATE_BLT pads each scanline to a 16-bit word boundary,
    // and its 8-bit command length field holds at most 255 dwords (header 7 + up to 240 data dwords).
    const uint32_t hw_row_bytes = static_cast<uint32_t>((src_row_bytes + 1u) & ~1u);
    if (hw_row_bytes > 480u) return false;
    const uint32_t max_rows_per_band = 480u / hw_row_bytes;
    if (max_rows_per_band == 0u) return false;

    uint32_t row = 0u;
    while (row < h) {
        const uint32_t band_h = (h - row > max_rows_per_band) ? max_rows_per_band : (h - row);
        const uint32_t payload_bytes = band_h * hw_row_bytes;
        const uint32_t data_dwords = ((payload_bytes + 7u) & ~7u) >> 2; // QWORD-aligned immediate data
        const uint32_t total_dwords = 7u + data_dwords;
        if (!i915_ring_wait_space(d, total_dwords + 4u)) return false;
        if (d->last_engine == 2u) { i915_ring_emit(d, kMiFlush); d->cache_valid = false; }

        i915_ring_emit(d, kXyMonoSrcCopyImm | kBltWriteRgb | kBltWriteAlpha | ((5u + data_dwords) & 0xFFu));
        i915_ring_emit(d, kBltDepth32 | (0xCCu << 16) | (pitch_bytes & 0xFFFFu));
        i915_ring_emit(d, ((y + row) << 16) | (x & 0xFFFFu));
        i915_ring_emit(d, ((y + row + band_h) << 16) | ((x + w) & 0xFFFFu));
        i915_ring_emit(d, dst_vram_off);
        i915_ring_emit(d, bg_rgb & 0x00FFFFFFu);
        i915_ring_emit(d, fg_rgb & 0x00FFFFFFu);

        // Pack scanlines (each padded to 16-bit word boundary) into little-endian dwords.
        uint32_t accum = 0u;
        uint32_t byte_in_dw = 0u;
        uint32_t emitted_dw = 0u;
        auto push_byte = [&](uint8_t b) {
            accum |= static_cast<uint32_t>(b) << (byte_in_dw * 8u);
            ++byte_in_dw;
            if (byte_in_dw == 4u) {
                i915_ring_emit(d, accum);
                accum = 0u;
                byte_in_dw = 0u;
                ++emitted_dw;
            }
        };
        for (uint32_t r = 0u; r < band_h; ++r) {
            const uint8_t* src = bits + (row + r) * src_row_bytes;
            for (size_t i = 0; i < src_row_bytes; ++i) push_byte(src[i]);
            if ((src_row_bytes & 1u) != 0u) push_byte(0u);
        }
        if (byte_in_dw != 0u) {
            i915_ring_emit(d, accum);
            ++emitted_dw;
        }
        while (emitted_dw < data_dwords) {
            i915_ring_emit(d, 0u);
            ++emitted_dw;
        }
        i915_ring_commit(d);
        d->last_engine = 1u;
        row += band_h;
    }
    return true;
}

bool i915_hw_clear_z16(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                       uint32_t w, uint32_t h, uint16_t z16) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (!d->ring_ready || w == 0u || h == 0u || pitch_px == 0u) return false;
    const uint32_t pitch_bytes = pitch_px * 2u;
    if (pitch_bytes > 0xFFFFu) return false;
    if (static_cast<uint64_t>(z_vram_off) + static_cast<uint64_t>(h) * pitch_bytes > d->base.vram_bytes) {
        return false;
    }

    if (!i915_ring_wait_space(d, 8u)) return false;
    if (d->last_engine == 2u) { i915_ring_emit(d, kMiFlush); d->cache_valid = false; }
    const uint32_t fill_val = static_cast<uint32_t>(z16) | (static_cast<uint32_t>(z16) << 16);
    i915_ring_emit(d, kXyColorBlt | 4u);
    i915_ring_emit(d, kBltDepth16 | (0xF0u << 16) | (pitch_bytes & 0xFFFFu));
    i915_ring_emit(d, 0u);
    i915_ring_emit(d, (h << 16) | (w & 0xFFFFu));
    i915_ring_emit(d, z_vram_off);
    i915_ring_emit(d, fill_val);
    i915_ring_commit(d);
    d->last_engine = 1u;
    return true;
}

bool i915_hw_clear_z24s8(FbDev* self, uint32_t z_vram_off, uint32_t pitch_px,
                         uint32_t w, uint32_t h, uint32_t z24_s8, uint32_t clear_mask) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (!d->ring_ready || w == 0u || h == 0u || pitch_px == 0u) return false;
    const uint32_t pitch_bytes = pitch_px * 4u;
    if (pitch_bytes > 0xFFFFu) return false;
    if (static_cast<uint64_t>(z_vram_off) + static_cast<uint64_t>(h) * pitch_bytes > d->base.vram_bytes) {
        return false;
    }

    uint32_t ch_mask = 0u;
    if ((clear_mask & 1u) != 0u) ch_mask |= kBltWriteRgb;   // Low 24 bits = Z24
    if ((clear_mask & 2u) != 0u) ch_mask |= kBltWriteAlpha; // High 8 bits = S8
    if (ch_mask == 0u) return true;

    if (!i915_ring_wait_space(d, 8u)) return false;
    if (d->last_engine == 2u) { i915_ring_emit(d, kMiFlush); d->cache_valid = false; }
    i915_ring_emit(d, kXyColorBlt | ch_mask | 4u);
    i915_ring_emit(d, kBltDepth32 | (0xF0u << 16) | (pitch_bytes & 0xFFFFu));
    i915_ring_emit(d, 0u);
    i915_ring_emit(d, (h << 16) | (w & 0xFFFFu));
    i915_ring_emit(d, z_vram_off);
    i915_ring_emit(d, z24_s8);
    i915_ring_commit(d);
    d->last_engine = 1u;
    return true;
}

// --- 3D Pipeline State Hooks ---
void i915_hw_set_3d_state(FbDev* self, uint32_t state_flags,
                          uint32_t sx, uint32_t sy, uint32_t sw, uint32_t sh) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    d->state_flags = state_flags;
    d->sc_x = sx;
    d->sc_y = sy;
    d->sc_w = sw;
    d->sc_h = sh;
}

} // namespace fb::i915
