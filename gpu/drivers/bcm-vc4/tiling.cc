// VideoCore IV memory layouts: T and LT format, mipmap placement and CPU copies
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-vc4/tiling.h"

namespace fb::vc4 {

namespace {

constexpr uint32_t align(uint32_t v, uint32_t a) { return (v + a - 1) & ~(a - 1); }
constexpr uint32_t pot(uint32_t v) {
    uint32_t p = 1;
    while (p < v) p <<= 1;
    return p;
}

// Offset of microtile (ux, uy) of an image with row_utiles of them per row
uint32_t utile_offset(Tiling t, uint32_t row_utiles, uint32_t ux, uint32_t uy) {
    if (t == Tiling::kLt) return (uy * row_utiles + ux) * 64u;
    const uint32_t tiles = row_utiles >> 3, ty = uy >> 3;
    const bool odd = ty & 1u;
    const uint32_t tx = odd ? tiles - 1u - (ux >> 3) : ux >> 3;
    // subtile of the tile by position (right | lower << 1)
    static constexpr uint8_t kSub[2][4] = {{0, 3, 1, 2}, {2, 1, 3, 0}};
    const uint32_t sub = kSub[odd][(ux >> 2 & 1u) | (uy >> 2 & 1u) << 1];
    return (ty * tiles + tx) * 4096u + sub * 1024u + ((uy & 3u) * 4u + (ux & 3u)) * 64u;
}

} // namespace

bool setup_layout(uint32_t w, uint32_t h, uint32_t levels, uint32_t faces, uint32_t cpp, Layout& l) {
    l = {};
    if (!w || !h || w > 2048 || h > 2048 || !levels || levels > kMaxLevels || !faces || (cpp != 1 && cpp != 2 && cpp != 4 && cpp != 8)) return false;
    if ((w > h ? w : h) >> (levels - 1) == 0) return false;
    const uint32_t pw = pot(w), ph = pot(h), uw = utile_w(cpp), uh = utile_h(cpp);
    uint32_t at = 0;
    for (uint32_t i = levels; i-- > 0;) {
        Level& v = l.level[i];
        v.w = w >> i ? w >> i : 1, v.h = h >> i ? h >> i : 1;
        // the hardware derives the levels from the next power of two
        const uint32_t lw = !i ? w : pw >> i ? pw >> i : 1, lh = !i ? h : ph >> i ? ph >> i : 1;
        v.tiling = level_tiling(lw, lh, cpp);
        const uint32_t unit = v.tiling == Tiling::kT ? 8u : 1u;
        v.stride = align(lw, unit * uw) * cpp, v.padded_h = align(lh, unit * uh);
        v.offset = at, at += v.bytes();
    }
    const uint32_t shift = align(l.level[0].offset, kPage) - l.level[0].offset;
    for (uint32_t i = 0; i < levels; ++i) l.level[i].offset += shift;
    l.levels = levels, l.cpp = cpp, l.faces = faces;
    l.face_stride = align(at + shift, kPage), l.bytes = l.face_stride * faces;
    return true;
}

uint32_t pixel_offset(Tiling t, uint32_t stride, uint32_t cpp, uint32_t x, uint32_t y) {
    if (t == Tiling::kRaster) return y * stride + x * cpp;
    const uint32_t uw = utile_w(cpp), uh = utile_h(cpp);
    return utile_offset(t, stride / (uw * cpp), x / uw, y / uh) + (y % uh * uw + x % uw) * cpp;
}

void copy_rect(Tiling t, uint8_t* tiled, uint32_t stride, uint32_t cpp, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint8_t* rows,
               uint32_t pitch, bool to_tiled) {
    if (t == Tiling::kRaster) {
        for (uint32_t r = 0; r < h; ++r) {
            uint8_t *a = tiled + (y + r) * stride + x * cpp, *b = rows + r * pitch;
            if (to_tiled) __builtin_memcpy(a, b, w * cpp);
            else __builtin_memcpy(b, a, w * cpp);
        }
        return;
    }
    const uint32_t uw = utile_w(cpp), uh = utile_h(cpp), row = uw * cpp, per = stride / row;
    // microtile by microtile: the memory is write combining, so that whole ones go out in one burst
    for (uint32_t uy = y / uh; uy * uh < y + h; ++uy) {
        const uint32_t y0 = uy * uh < y ? y : uy * uh, y1 = (uy + 1) * uh < y + h ? (uy + 1) * uh : y + h;
        for (uint32_t ux = x / uw; ux * uw < x + w; ++ux) {
            const uint32_t x0 = ux * uw < x ? x : ux * uw, x1 = (ux + 1) * uw < x + w ? (ux + 1) * uw : x + w;
            uint8_t* a = tiled + utile_offset(t, per, ux, uy) + (y0 % uh) * row + (x0 % uw) * cpp;
            uint8_t* b = rows + (y0 - y) * pitch + (x0 - x) * cpp;
            for (uint32_t r = y0; r < y1; ++r, a += row, b += pitch) {
                if (to_tiled) __builtin_memcpy(a, b, (x1 - x0) * cpp);
                else __builtin_memcpy(b, a, (x1 - x0) * cpp);
            }
        }
    }
}

} // namespace fb::vc4
