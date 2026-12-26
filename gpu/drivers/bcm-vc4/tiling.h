// VideoCore IV memory layouts: T and LT format, mipmap placement and CPU copies
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

// Microtiles of 64 bytes hold rows of pixels. LT format has them in raster order. T format groups 4 x 4 of them to
// subtiles of 1 KiB and 2 x 2 of those to tiles of 4 KiB, which run left to right in even rows and right to left in odd
// ones (reference guide pages 105 - 107 and Mesa vc4_tiling.c). The TMU takes LT format for each level that is at most
// one subtile wide or high.
namespace fb::vc4 {

enum class Tiling : uint8_t { kRaster = 0, kT = 1, kLt = 2 }; // cl::MemFormat

constexpr uint32_t utile_w(uint32_t cpp) { return cpp == 1 || cpp == 2 ? 8u : cpp == 4 ? 4u : 2u; }
constexpr uint32_t utile_h(uint32_t cpp) { return cpp == 1 ? 8u : 4u; }
constexpr Tiling level_tiling(uint32_t w, uint32_t h, uint32_t cpp) {
    return w <= 4 * utile_w(cpp) || h <= 4 * utile_h(cpp) ? Tiling::kLt : Tiling::kT;
}

constexpr uint32_t kMaxLevels = 12; // 2048 to 1
constexpr uint32_t kPage = 4096;

struct Level {
    uint32_t offset = 0; // of face 0
    uint32_t stride = 0; // bytes of a row of pixels over all tiles
    uint32_t w = 0, h = 0, padded_h = 0;
    Tiling tiling = Tiling::kLt;
    uint32_t bytes() const { return stride * padded_h; }
};

struct Layout {
    Level level[kMaxLevels];
    uint32_t levels = 0, cpp = 0, faces = 1;
    uint32_t face_stride = 0; // a multiple of a page
    uint32_t bytes = 0;
};

// Level 0 starts at a page, the smaller levels lie before it with the smallest first. False for sizes beyond the TMU
bool setup_layout(uint32_t w, uint32_t h, uint32_t levels, uint32_t faces, uint32_t cpp, Layout& l);

// Byte offset of pixel (x, y) in a level of stride bytes per row
uint32_t pixel_offset(Tiling t, uint32_t stride, uint32_t cpp, uint32_t x, uint32_t y);
// Copies pixels [x, x + w) x [y, y + h) between the image at tiled and linear rows
void copy_rect(Tiling t, uint8_t* tiled, uint32_t stride, uint32_t cpp, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint8_t* rows,
               uint32_t pitch, bool to_tiled);

} // namespace fb::vc4
