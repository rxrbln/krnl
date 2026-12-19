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

// IPF scissor table entry (two 32-bit words): x/y min/max are inclusive min
// and exclusive max in pixels.
constexpr uint32_t scissor_word0(uint32_t x0, uint32_t x1) {
    return ((x0 & 0xffffu) << 16u) | (x1 & 0xffffu);
}
constexpr uint32_t scissor_word1(uint32_t y0, uint32_t y1) {
    return ((y0 & 0xffffu) << 16u) | (y1 & 0xffffu);
}

// TA_REGION_CLIP0/1: block-aligned region clip (mode=OUTSIDE, 16-pixel blocks
// for the BXE 16x16 tile geometry), as programmed by the vendor driver.
constexpr uint32_t region_clip_align = 16u;
constexpr uint32_t region_clip0(uint32_t x, uint32_t w) {
    const uint32_t left = x / region_clip_align;
    const uint32_t right = w ? ceil_div(x + w, region_clip_align) - 1u : 0u;
    return 0x80000000u | ((left & 0x1ffu) << 16u) | (right & 0x1ffu);
}
constexpr uint32_t region_clip1(uint32_t y, uint32_t h) {
    const uint32_t top = y / region_clip_align;
    const uint32_t bottom = h ? ceil_div(y + h, region_clip_align) - 1u : 0u;
    return ((top & 0x1ffu) << 16u) | (bottom & 0x1ffu);
}

// ISP front/back ISPA word: depth comparison at bits 17..19, depth write
// disable at bit 21, stencil reference in bits 0..7.  With depth test off the
// baseline is ALWAYS with depth writes disabled.
constexpr uint32_t ispa_word(uint8_t depth_func, bool depth_test, bool depth_write,
                             uint8_t stencil_ref) {
    uint32_t v = 0x002e0000u; // ALWAYS, depth write disabled
    if (depth_test) {
        v = (uint32_t{depth_func & 7u} << 17u) |
            (depth_write ? 0u : (1u << 21u));
    }
    return v | (uint32_t{stencil_ref} & 0xffu);
}

// ISP ISPB word with stencil testing disabled: compare ALWAYS, all ops KEEP,
// both masks zero.
constexpr uint32_t kIspbStencilOff = 0x0e000000u;

// ISP front/back ISPB word: compare func bits 25..27, fail/zfail/zpass
// ops at 22..24/19..21/16..18, value mask bits 8..15, write mask bits 0..7.
constexpr uint32_t ispb_word(uint8_t func, uint8_t fail, uint8_t zfail,
                             uint8_t zpass, uint8_t mask, uint8_t writemask) {
    return ((uint32_t{func} & 7u) << 25u) |
           ((uint32_t{fail} & 7u) << 22u) |
           ((uint32_t{zfail} & 7u) << 19u) |
           ((uint32_t{zpass} & 7u) << 16u) |
           (uint32_t{mask} << 8u) |
           uint32_t{writemask};
}

// ISP_ZLSCTL: tile counts, depth format (0 F32Z, 1 24BITINT, 2 16BITINT),
// depth and force load/store bits, and packed D24S8 stencil load/store.
constexpr uint64_t zls_word(uint32_t tiles_x, uint32_t tiles_y, uint32_t zfmt,
                            bool stencil) {
    uint64_t v = (uint64_t{tiles_x ? tiles_x - 1u : 0u} << 3u) |
                 (uint64_t{tiles_y ? tiles_y - 1u : 0u} << 27u);
    v |= (uint64_t{zfmt & 3u} << 23u) | (uint64_t{zfmt & 3u} << 25u);
    v |= (uint64_t{1} << 15u) | (uint64_t{1} << 19u); // zloaden/zstoreen
    v |= (uint64_t{1} << 1u) | (uint64_t{1} << 2u);   // forcezload/forcezstore
    if (stencil) v |= (uint64_t{1} << 14u) | (uint64_t{1} << 18u); // sloaden/sstoreen
    return v;
}

// Packed Z24S8 clear: clear the low 24 depth bits when clear_depth is set,
// merge the high 8 stencil bits with smask when nonzero, preserving the
// opposite aspect.
constexpr uint32_t z24s8_clear_word(uint32_t old, bool clear_depth,
                                    uint32_t depth24, uint8_t stencil,
                                    uint8_t smask) {
    uint32_t w = old;
    if (clear_depth) w = (w & 0xff000000u) | (depth24 & 0xffffffu);
    if (smask) {
        const uint32_t hi = (((old >> 24u) & 0xffu) & ~uint32_t{smask}) |
                            (uint32_t{stencil} & smask);
        w = (w & 0x00ffffffu) | (hi << 24u);
    }
    return w;
}

// Hardware texture descriptor constants (TEXSTATE_IMAGE_WORD0/1 and
// TEXSTATE_SAMPLER_WORD0; Mesa 22.1.3 csbgen rogue/texstate.xml).
enum : uint32_t {
    kTexFmtA4R4G4B4 = 2u,
    kTexFmtA1R5G5B5 = 4u,
    kTexFmtR5G6B5 = 5u,
    kTexFmtU8U8U8U8 = 12u,
    kTexSwizSrc0 = 0u,
    kTexSwizSrc1 = 1u,
    kTexSwizSrc2 = 2u,
    kTexSwizSrc3 = 3u,
    kTexSwizOne = 4u,
    kTexSwizZero = 5u,
    kTexWrapRepeat = 0u,
    kTexWrapFlip = 1u,
    kTexWrapClampToEdge = 2u,
    kTexWrapFlipOnceThenClamp = 3u,
    kTexWrapClampToBorder = 4u,
    kTexWrapOglClamp = 5u,
    kTexFilterPoint = 0u,
    kTexFilterLinear = 1u,
    kTexSamplerZeroBias = 4095u, // 5.8 signed fixed point encodes 0.0
};

// Linear texture IMAGE_WORD0 (64-bit): STRIDE layout (textype=4), linear
// U8U8U8U8/etc format, channel swizzles, width/height minus one, samples.
// swiz0..3 select the source channel for output components 0..3
// (R,G,B,A); 4 = one, 5 = zero.
constexpr uint64_t tex_image_word0(uint32_t width, uint32_t height, uint32_t texformat,
                                   uint32_t swiz0, uint32_t swiz1, uint32_t swiz2,
                                   uint32_t swiz3, uint32_t minlod = 0u,
                                   uint32_t samples = 0u, uint32_t gamma = 0u) {
    return 4ull | (uint64_t{gamma & 3u} << 3u) | (uint64_t{swiz3 & 7u} << 5u) |
           (uint64_t{swiz2 & 7u} << 8u) | (uint64_t{swiz1 & 7u} << 11u) |
           (uint64_t{swiz0 & 7u} << 14u) | (uint64_t{minlod & 0x3ffu} << 17u) |
           (uint64_t{texformat & 0x7fu} << 27u) |
           (uint64_t{(width ? width - 1u : 0u) & 0x3fffu} << 34u) |
           (uint64_t{(height ? height - 1u : 0u) & 0x3fffu} << 48u) |
           (uint64_t{samples & 3u} << 62u);
}

// Linear STRIDE_IMAGE_WORD1 (64-bit): row stride in pixels minus one (15
// bits, so stride_px <= 32768), mipmaps_present bit 15, 4-byte aligned texture
// address in 32-bit units, alpha MSB flag for RGBA8/BGRA8 byte order, and the
// number of mip levels accessible from the base level (4 bits).
constexpr uint64_t tex_image_word1(uint32_t stride_px, uint64_t gpu_va,
                                   bool alpha_msb, uint32_t num_mip_levels = 1u,
                                   bool mipmaps_present = false) {
    const uint64_t texaddr = (gpu_va >> 2u) & ((uint64_t{1} << 38u) - 1u);
    return (uint64_t{(stride_px ? stride_px - 1u : 0u) & 0x7fffu}) |
           (mipmaps_present ? (uint64_t{1} << 15u) : 0ull) |
           (texaddr << 16u) | (alpha_msb ? (uint64_t{1} << 59u) : 0ull) |
           (uint64_t{num_mip_levels & 0xfu} << 60u);
}

// TEXSTATE_SAMPLER_WORD0 (64-bit, normalized coordinates, first milestone).
constexpr uint64_t tex_sampler_word0(uint32_t dadjust, uint32_t minlod, uint32_t maxlod,
                                     uint32_t magfilter, uint32_t minfilter,
                                     uint32_t mipfilter, uint32_t addrmode_u,
                                     uint32_t addrmode_v, uint32_t addrmode_w = 0u,
                                     uint32_t bordercolor = 0u, uint32_t compare = 0u,
                                     bool lumakey = false, bool lumakey_alphamult = false,
                                     bool non_normalized = false, uint32_t anisoctl = 0u) {
    return (uint64_t{dadjust & 0x1fffu}) |
           (uint64_t{minlod & 0x3ffu} << 13u) |
           (uint64_t{maxlod & 0x3ffu} << 23u) |
           (uint64_t{anisoctl & 7u} << 33u) |
           (uint64_t{magfilter & 3u} << 36u) |
           (uint64_t{minfilter & 3u} << 38u) |
           (uint64_t{mipfilter & 1u} << 40u) |
           (uint64_t{addrmode_u & 7u} << 41u) |
           (uint64_t{addrmode_v & 7u} << 44u) |
           (lumakey ? (uint64_t{1} << 47u) : 0ull) |
           (lumakey_alphamult ? (uint64_t{1} << 48u) : 0ull) |
           (non_normalized ? (uint64_t{1} << 49u) : 0ull) |
           (uint64_t{bordercolor & 0x3fu} << 50u) |
           (uint64_t{addrmode_w & 7u} << 56u) |
           (uint64_t{compare & 7u} << 59u);
}

// TA_STATE PPP data word layout after inserting TA_STATE_ISPDBSC and
// TA_STATE_PDS_TEXTUREDATABASE into the captured baseline (data starts at
// PPP+0x04; main VDM update covers 21 words at +0x04..+0x54).
constexpr uint32_t kPppHeaderOff = 0x04u;
constexpr uint32_t kPppIspCtlOff = 0x08u;
constexpr uint32_t kPppFrontIspaOff = 0x0cu;
constexpr uint32_t kPppFrontIspbOff = 0x10u;
constexpr uint32_t kPppBackIspaOff = 0x14u;
constexpr uint32_t kPppBackIspbOff = 0x18u;
constexpr uint32_t kPppIspDbscOff = 0x1cu;
constexpr uint32_t kPppPdsShaderBaseOff = 0x20u;
constexpr uint32_t kPppPdsTexUnicodeBaseOff = 0x24u;
constexpr uint32_t kPppPdsSizeInfo1Off = 0x28u;
constexpr uint32_t kPppPdsSizeInfo2Off = 0x2cu;
constexpr uint32_t kPppPdsVaryingBaseOff = 0x30u;
constexpr uint32_t kPppPdsTextureDataBaseOff = 0x34u;
constexpr uint32_t kPppRegionClip0Off = 0x38u;
constexpr uint32_t kPppRegionClip1Off = 0x3cu;
constexpr uint32_t kPppOutputSelOff = 0x40u;
constexpr uint32_t kPppVarying0Off = 0x44u;
constexpr uint32_t kPppVarying1Off = 0x48u;
constexpr uint32_t kPppVarying2Off = 0x4cu;
constexpr uint32_t kPppPppCtrlOff = 0x50u;
constexpr uint32_t kPppStreamOut0Off = 0x54u;
constexpr uint32_t kPppTerminateHeaderOff = 0x58u;
constexpr uint32_t kPppTerminate0Off = 0x5cu;
constexpr uint32_t kPppTerminate1Off = 0x60u;
constexpr uint32_t kPppBytes = 0x64u;
constexpr uint32_t kPppMainUpdateWords = 21u; // +0x04..+0x54 inclusive
constexpr uint32_t kPppHeaderPresIspDbsc = 1u << 5u;
constexpr uint32_t kPppHeaderPresPdsStatePtr2 = 1u << 8u;
constexpr uint32_t kPppSizeInfoTextureStateShift = 16u;
constexpr uint32_t kPppSizeInfo2UscSharedShift = 23u;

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
