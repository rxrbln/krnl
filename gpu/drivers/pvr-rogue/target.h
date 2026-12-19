// PowerVR Rogue BXE-4-32 render target geometry and PBE state encodings
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace pvr::rogue {

constexpr uint32_t kTileSizePx = 16u;

constexpr uint32_t align_up(uint32_t v, uint32_t a) { return (v + a - 1u) & ~(a - 1u); }
constexpr uint32_t ceil_div(uint32_t v, uint32_t d) { return v ? (v - 1u) / d + 1u : 0u; }

constexpr uint32_t next_pow2(uint32_t v) {
    if (v <= 1u) return 1u;
    --v;
    v |= v >> 1u;
    v |= v >> 2u;
    v |= v >> 4u;
    v |= v >> 8u;
    v |= v >> 16u;
    return v + 1u;
}

// Macro-tile / TPC geometry programmed into HWRTDATA_COMMON for one linear
// single-sampled colour target.
struct MtileInfo {
    uint32_t num_tiles_x = 0, num_tiles_y = 0;
    uint32_t mtile_x1 = 0, mtile_y1 = 0;
    uint32_t mtile_stride = 0;
    uint32_t te_screen = 0;
    uint32_t te_mtile1 = 0, te_mtile2 = 0;
    uint32_t tpc_size = 0;
    uint32_t rgn_header_size = 0;
    uint32_t isp_mtile_size = 0;
};

constexpr MtileInfo mtile_info(uint32_t width, uint32_t height) {
    MtileInfo m{};
    if (width == 0u || height == 0u) return m;
    m.num_tiles_x = ceil_div(width, kTileSizePx);
    m.num_tiles_y = ceil_div(height, kTileSizePx);
    m.mtile_x1 = 2u * ceil_div(m.num_tiles_x, 8u);
    m.mtile_y1 = 2u * ceil_div(m.num_tiles_y, 8u);
    const uint32_t x_tile_max = align_up(m.num_tiles_x, 2u) - 1u;
    const uint32_t y_tile_max = align_up(m.num_tiles_y, 2u) - 1u;
    m.mtile_stride = m.mtile_x1 * m.mtile_y1;
    m.te_screen = (y_tile_max << 12u) | x_tile_max;
    m.te_mtile1 = m.mtile_x1 << 18u;
    m.te_mtile2 = m.mtile_y1 << 18u;
    m.rgn_header_size = 4u * m.mtile_stride;
    m.isp_mtile_size = (m.mtile_x1 << 16u) | m.mtile_y1;
    const uint32_t nmx = 4u * m.mtile_x1, nmy = 4u * m.mtile_y1;
    const uint32_t mx = next_pow2(nmx), my = next_pow2(nmy);
    const uint32_t p2 = mx > my ? mx : my;
    m.tpc_size = align_up((p2 * p2) * 8u / 4u, 64u);
    return m;
}

// HWRTDATA_COMMON.ui32ScreenPixelMax (CR_PPP_SCREEN): x bits 0..14, y bits 16..30.
constexpr uint32_t screen_pixel_max(uint32_t width, uint32_t height) {
    return width && height ? (((height - 1u) << 16u) | (width - 1u)) : 0u;
}

// PBE channel source selectors for output memory byte N (PBE_WORD0_MRT0
// swiz_chan0..3).
enum : uint32_t {
    kPbeChan0 = 0u,
    kPbeChan1 = 1u,
    kPbeChan2 = 2u,
    kPbeChan3 = 3u,
    kPbeOne = 4u,
    kPbeZero = 5u,
};

// PBE_WORD0_MRT0: linear single-sampled colour target, no compression.
// swiz bytes are the source channels for destination memory bytes 0..3.
constexpr uint64_t pbe_word0(uint32_t stride_pixels, uint32_t swiz0, uint32_t swiz1,
                             uint32_t swiz2, uint32_t swiz3, uint32_t min_clip_x = 0u) {
    const uint32_t lo = (swiz0 << 20u) | (swiz1 << 23u) | (swiz2 << 26u) |
                        (swiz3 << 29u) | ((min_clip_x & 0x3fffu) << 6u);
    const uint32_t hi = 0x02000000u | (((stride_pixels ? stride_pixels - 1u : 0u) >> 1u) << 2u);
    return (uint64_t{hi} << 32u) | lo;
}

// PBE_WORD0_MRT0 swizzles for the gpu-srv linear formats (memory byte order).
constexpr uint64_t pbe_word0_rgba8(uint32_t stride_pixels, uint32_t min_clip_x = 0u) {
    return pbe_word0(stride_pixels, kPbeChan0, kPbeChan1, kPbeChan2, kPbeChan3, min_clip_x);
}
constexpr uint64_t pbe_word0_bgra8(uint32_t stride_pixels, uint32_t min_clip_x = 0u) {
    return pbe_word0(stride_pixels, kPbeChan2, kPbeChan1, kPbeChan0, kPbeChan3, min_clip_x);
}

// PBE_WORD1_MRT0: crop extents of a linear 2D target (inclusive).
constexpr uint64_t pbe_word1(uint32_t width, uint32_t height, uint32_t min_y = 0u) {
    if (!width || !height) return 0u;
    const uint32_t max_x = width - 1u, max_y = height - 1u;
    const uint32_t lo = (max_y & 0x3fffu) | ((min_y & 0x3fffu) << 14u);
    const uint32_t hi = (max_x & 0x3fffu);
    return (uint64_t{hi} << 32u) | lo;
}

// PBESTATE_STATE_WORD0/1 embedded in the pixel-event PDS data and EOT USC
// code: linear U8U8U8U8 UNORM target address (4-byte aligned, 40-bit).
constexpr uint32_t pbe_state_word0(uint64_t va) {
    return static_cast<uint32_t>(va >> 2u);
}
constexpr uint32_t pbe_state_word1(uint64_t va) {
    return 0x00082000u | static_cast<uint32_t>((va >> 34u) & 0x3fu);
}

// TA_STATE_TERMINATE0/1: 32x32-pixel block render range for the PPP
// termination update (full target, render_target 0).
struct PppTerminate {
    uint32_t word0 = 0, word1 = 0;
};
constexpr PppTerminate ppp_terminate(uint32_t width, uint32_t height, uint32_t clip_left = 0u,
                                     uint32_t clip_top = 0u) {
    PppTerminate t{};
    if (!width || !height) return t;
    const uint32_t right = ceil_div(width, 32u) - 1u;
    const uint32_t bottom = ceil_div(height, 32u) - 1u;
    t.word0 = ((right & 0x1ffu) << 18u) | ((clip_top & 0x1ffu) << 9u) | (bottom & 0x1ffu);
    t.word1 = (clip_left & 0x1ffu) << 23u;
    return t;
}

} // namespace pvr::rogue
