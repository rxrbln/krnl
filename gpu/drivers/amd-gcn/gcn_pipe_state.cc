// AMD Radeon GCN (GFX6 SI / GFX7 CIK / GFX8 VI) gpu::pipe formats, shaders, and surface layouts
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/amd-gcn/gcn_pipe_internal.h"

namespace fb::gcn::pipe_priv {

// --- Format translation helpers ---

// Export format that carries every component the CB format stores and blends: 16-bit ABGR packs where the CB
// keeps at most 16 bits a component, 32-bit exports for 32-bit and 16-bit normalized components (the formats
// ac_choose_spi_color_formats chooses for blending with alpha)
uint32_t spi_col_fmt(uint32_t data_fmt, uint32_t num) {
    const bool sint = num == kCbNumSint, uint = num == kCbNumUint, norm = num == kCbNumUnorm || num == kCbNumSnorm;
    switch (data_fmt) {
        case kGcnCbFmt16: case kGcnCbFmt16_16: case kGcnCbFmt16_16_16_16:
            if (norm) return data_fmt == kGcnCbFmt16 ? kGcnSpi32Ar : kGcnSpi32Abgr;
            break;
        case kGcnCbFmt32: return kGcnSpi32Ar;
        case kGcnCbFmt32_32: case kGcnCbFmt32_32_32_32: return kGcnSpi32Abgr;
        default: break;
    }
    return uint ? kGcnSpiUint16Abgr : sint ? kGcnSpiSint16Abgr : kGcnSpiFp16Abgr;
}

CbFmtDesc map_cb_fmt(P::PipeFmt f) {
    CbFmtDesc d;
    switch (f) {
        case P::PipeFmt::kB8G8R8A8Unorm:     d = {kGcnCbFmt8_8_8_8,    kCbNumUnorm, 1u}; break;
        case P::PipeFmt::kB8G8R8A8Srgb:      d = {kGcnCbFmt8_8_8_8,    kCbNumSrgb,  1u}; break;
        case P::PipeFmt::kR8G8B8A8Srgb:      d = {kGcnCbFmt8_8_8_8,    kCbNumSrgb,  0u}; break;
        case P::PipeFmt::kB5G6R5Unorm:       d = {kGcnCbFmt5_6_5,      kCbNumUnorm, 2u}; break;
        case P::PipeFmt::kB5G5R5A1Unorm:     d = {kGcnCbFmt1_5_5_5,    kCbNumUnorm, 1u}; break;
        case P::PipeFmt::kB4G4R4A4Unorm:     d = {kGcnCbFmt4_4_4_4,    kCbNumUnorm, 1u}; break;
        case P::PipeFmt::kR10G10B10A2Unorm:  d = {kGcnCbFmt2_10_10_10, kCbNumUnorm, 0u}; break;
        case P::PipeFmt::kR10G10B10A2Uint:   d = {kGcnCbFmt2_10_10_10, kCbNumUint,  0u}; break;
        case P::PipeFmt::kR11G11B10Float:    d = {kGcnCbFmt10_11_11,   kCbNumFloat, 0u}; break;
        default: {
            // R, RG, RGBA of 8-, 16- or 32-bit components
            const P::FmtInfo& fi = P::fmt_info(f);
            if (fi.compressed || fi.bgra || fi.srgb || !fi.comps || fi.comps == 3u || fi.bytes % fi.comps) return {};
            const uint32_t cb = fi.bytes / fi.comps;
            static constexpr uint32_t k8[5] = {0u, kGcnCbFmt8, kGcnCbFmt8_8, 0u, kGcnCbFmt8_8_8_8};
            static constexpr uint32_t k16[5] = {0u, kGcnCbFmt16, kGcnCbFmt16_16, 0u, kGcnCbFmt16_16_16_16};
            static constexpr uint32_t k32[5] = {0u, kGcnCbFmt32, kGcnCbFmt32_32, 0u, kGcnCbFmt32_32_32_32};
            d.data_fmt = cb == 1u ? k8[fi.comps] : cb == 2u ? k16[fi.comps] : cb == 4u ? k32[fi.comps] : 0u;
            switch (fi.kind) {
                case P::kUnorm: d.num_type = kCbNumUnorm; break;
                case P::kSnorm: d.num_type = kCbNumSnorm; break;
                case P::kUint:  d.num_type = kCbNumUint; break;
                case P::kSint:  d.num_type = kCbNumSint; break;
                case P::kFloat: d.num_type = cb == 1u ? 0xFFu : kCbNumFloat; break;
                default:        d.num_type = 0xFFu; break;
            }
            if (!d.data_fmt || d.num_type == 0xFFu) return {};
            break;
        }
    }
    d.bpp = P::fmt_info(f).bytes;
    d.is_float = d.num_type == kCbNumFloat;
    d.col_fmt = spi_col_fmt(d.data_fmt, d.num_type);
    d.valid = true;
    return d;
}
// Components CB_SHADER_MASK enables for an export format
uint32_t spi_comp_mask(uint32_t col_fmt) {
    switch (col_fmt) {
        case kGcnSpiZero: return 0u;
        case kGcnSpi32R:  return 0x1u;
        case kGcnSpi32Gr: return 0x3u;
        case kGcnSpi32Ar: return 0x9u;
        default:          return 0xFu;
    }
}


ImgFmtDesc map_tex_fmt(P::PipeFmt f) {
    switch (f) {
        case P::PipeFmt::kR8G8B8A8Unorm: return {kGcnImgFmt8_8_8_8, kGcnImgNumUnorm, {4u, 5u, 6u, 7u}, 4u, true};
        case P::PipeFmt::kB8G8R8A8Unorm: return {kGcnImgFmt8_8_8_8, kGcnImgNumUnorm, {6u, 5u, 4u, 7u}, 4u, true};
        // bytes X, B, G, R: R G B from W Z Y, alpha one (CIK SQ_IMG_RSRC_WORD3 DST_SEL); sampled only
        case P::PipeFmt::kX8B8G8R8Unorm: return {kGcnImgFmt8_8_8_8, kGcnImgNumUnorm, {7u, 6u, 5u, 1u}, 4u, true};
        case P::PipeFmt::kR8Unorm:       return {kGcnImgFmt8,       kGcnImgNumUnorm, {4u, 0u, 0u, 1u}, 1u, true};
        case P::PipeFmt::kR8G8Unorm:     return {kGcnImgFmt8_8,     kGcnImgNumUnorm, {4u, 5u, 0u, 1u}, 2u, true};
        case P::PipeFmt::kB5G6R5Unorm:   return {kGcnImgFmt5_6_5,   kGcnImgNumUnorm, {6u, 5u, 4u, 1u}, 2u, true};
        case P::PipeFmt::kB5G5R5A1Unorm: return {kGcnImgFmt1_5_5_5, kGcnImgNumUnorm, {6u, 5u, 4u, 7u}, 2u, true};
        case P::PipeFmt::kB4G4R4A4Unorm: return {kGcnImgFmt4_4_4_4, kGcnImgNumUnorm, {6u, 5u, 4u, 7u}, 2u, true};
        case P::PipeFmt::kR32Float:      return {kGcnImgFmt32,      kGcnImgNumFloat, {4u, 0u, 0u, 1u}, 4u, true};
        case P::PipeFmt::kR32G32Float:   return {kGcnImgFmt32_32,   kGcnImgNumFloat, {4u, 5u, 0u, 1u}, 8u, true};
        case P::PipeFmt::kR32G32B32A32Float:
            return {kGcnImgFmt32_32_32_32, kGcnImgNumFloat, {4u, 5u, 6u, 7u}, 16u, true};
        case P::PipeFmt::kR16G16B16A16Float:
            return {kGcnImgFmt16_16_16_16, kGcnImgNumFloat, {4u, 5u, 6u, 7u}, 8u, true};
        case P::PipeFmt::kR10G10B10A2Unorm:
            return {kGcnImgFmt2_10_10_10, kGcnImgNumUnorm, {4u, 5u, 6u, 7u}, 4u, true};
        // Depth sources of internal blits; draws keep refusing depth textures
        case P::PipeFmt::kZ16Unorm:      return {kGcnImgFmt16,      kGcnImgNumUnorm, {4u, 0u, 0u, 1u}, 2u, true};
        case P::PipeFmt::kZ32Float:      return {kGcnImgFmt32,      kGcnImgNumFloat, {4u, 0u, 0u, 1u}, 4u, true};
        // Z_24 words and packed Z24S8 texels: depth from bits 0-23 (IMG_DATA_FORMAT_8_24, as Mesa samples Z_24)
        case P::PipeFmt::kZ24UnormS8Uint: return {kGcnImgFmt8_24,   kGcnImgNumUnorm, {4u, 0u, 0u, 1u}, 4u, true};
        // packed linear texels: the depth word of 32_32 (the DB layout samples its Z_32_FLOAT plane as kZ32Float)
        case P::PipeFmt::kZ32FloatS8X24Uint: return {kGcnImgFmt32_32, kGcnImgNumFloat, {4u, 0u, 0u, 1u}, 8u, true};
        case P::PipeFmt::kR10G10B10A2Uint:
            return {kGcnImgFmt2_10_10_10, kGcnImgNumUint, {4u, 5u, 6u, 7u}, 4u, true};
        case P::PipeFmt::kR8G8B8A8Srgb:  return {kGcnImgFmt8_8_8_8, kGcnImgNumSrgb,  {4u, 5u, 6u, 7u}, 4u, true};
        case P::PipeFmt::kB8G8R8A8Srgb:  return {kGcnImgFmt8_8_8_8, kGcnImgNumSrgb,  {6u, 5u, 4u, 7u}, 4u, true};
        case P::PipeFmt::kR11G11B10Float: return {kGcnImgFmt10_11_11, kGcnImgNumFloat, {4u, 5u, 6u, 1u}, 4u, true};
        case P::PipeFmt::kR9G9B9E5Float: return {kGcnImgFmt5_9_9_9, kGcnImgNumFloat, {4u, 5u, 6u, 1u}, 4u, true};
        // 4x4 blocks: bpp is the bytes of a block
        case P::PipeFmt::kBc1Unorm:      return {kGcnImgFmtBc1,      kGcnImgNumUnorm, {4u, 5u, 6u, 7u}, 8u, true};
        case P::PipeFmt::kBc1Srgb:       return {kGcnImgFmtBc1,      kGcnImgNumSrgb,  {4u, 5u, 6u, 7u}, 8u, true};
        case P::PipeFmt::kBc2Unorm:      return {kGcnImgFmtBc1 + 1u, kGcnImgNumUnorm, {4u, 5u, 6u, 7u}, 16u, true};
        case P::PipeFmt::kBc2Srgb:       return {kGcnImgFmtBc1 + 1u, kGcnImgNumSrgb,  {4u, 5u, 6u, 7u}, 16u, true};
        case P::PipeFmt::kBc3Unorm:      return {kGcnImgFmtBc1 + 2u, kGcnImgNumUnorm, {4u, 5u, 6u, 7u}, 16u, true};
        case P::PipeFmt::kBc3Srgb:       return {kGcnImgFmtBc1 + 2u, kGcnImgNumSrgb,  {4u, 5u, 6u, 7u}, 16u, true};
        case P::PipeFmt::kBc4Unorm:      return {kGcnImgFmtBc1 + 3u, kGcnImgNumUnorm, {4u, 0u, 0u, 1u}, 8u, true};
        case P::PipeFmt::kBc4Snorm:      return {kGcnImgFmtBc1 + 3u, kGcnImgNumSnorm, {4u, 0u, 0u, 1u}, 8u, true};
        case P::PipeFmt::kBc5Unorm:      return {kGcnImgFmtBc1 + 4u, kGcnImgNumUnorm, {4u, 5u, 0u, 1u}, 16u, true};
        case P::PipeFmt::kBc5Snorm:      return {kGcnImgFmtBc1 + 4u, kGcnImgNumSnorm, {4u, 5u, 0u, 1u}, 16u, true};
        // BC6H: the number format gives the signedness of the half floats (ac_translate_tex_numformat)
        case P::PipeFmt::kBc6hUfloat:    return {kGcnImgFmtBc1 + 5u, kGcnImgNumUnorm, {4u, 5u, 6u, 1u}, 16u, true};
        case P::PipeFmt::kBc6hSfloat:    return {kGcnImgFmtBc1 + 5u, kGcnImgNumSnorm, {4u, 5u, 6u, 1u}, 16u, true};
        case P::PipeFmt::kBc7Unorm:      return {kGcnImgFmtBc1 + 6u, kGcnImgNumUnorm, {4u, 5u, 6u, 7u}, 16u, true};
        case P::PipeFmt::kBc7Srgb:       return {kGcnImgFmtBc1 + 6u, kGcnImgNumSrgb,  {4u, 5u, 6u, 7u}, 16u, true};
        default: break;
    }
    // R, RG, RGBA of 8-, 16- or 32-bit components (R32 / R16 / R8 UINT are also the raw plane words of internal
    // depth copies); 96-bit texels have no mip chains and are not sampled
    const P::FmtInfo& fi = P::fmt_info(f);
    if (fi.compressed || fi.bgra || !fi.comps || fi.bytes % fi.comps) return {};
    uint32_t nf;
    switch (fi.kind) {
        case P::kUnorm: nf = kGcnImgNumUnorm; break;
        case P::kSnorm: nf = kGcnImgNumSnorm; break;
        case P::kUint:  nf = kGcnImgNumUint; break;
        case P::kSint:  nf = kGcnImgNumSint; break;
        case P::kFloat: nf = kGcnImgNumFloat; break;
        default: return {};
    }
    const uint32_t cb = fi.bytes / fi.comps;
    static constexpr uint32_t k8[5] = {0u, kGcnImgFmt8, kGcnImgFmt8_8, 0u, kGcnImgFmt8_8_8_8};
    static constexpr uint32_t k16[5] = {0u, kGcnImgFmt16, kGcnImgFmt16_16, 0u, kGcnImgFmt16_16_16_16};
    static constexpr uint32_t k32[5] = {0u, kGcnImgFmt32, kGcnImgFmt32_32, 0u, kGcnImgFmt32_32_32_32};
    const uint32_t df = cb == 1u ? k8[fi.comps] : cb == 2u ? k16[fi.comps] : cb == 4u ? k32[fi.comps] : 0u;
    if (!df || (nf == kGcnImgNumFloat && cb == 1u)) return {};
    ImgFmtDesc d{df, nf, {4u, 0u, 0u, 1u}, fi.bytes, true};
    for (uint32_t c = 1u; c < fi.comps; ++c) d.swz[c] = static_cast<uint8_t>(4u + c);
    return d;
}

// Row pitch in texels of LINEAR_GENERAL images: 256 bytes and at least 64 texels (addrlib's interleaved rule;
// Kabini reads rows of 8-byte texels 32 apart from 64)
// Vertex attribute formats by component size and kind (ac_get_vtx_format_info): 8 / 16 / 32-bit components, one,
// two or four of them (three only of 32 bits), and the packed 2_10_10_10 and 10_11_11; missing components read 0, 0, 1
VtxFmtDesc map_vtx_fmt(P::PipeFmt f) {
    if (!P::fmt_is_vertex(f)) return {};
    if (f == P::PipeFmt::kR10G10B10A2Unorm) return {kGcnBufFmt2_10_10_10, kGcnBufNumUnorm, {4u, 5u, 6u, 7u}, true};
    if (f == P::PipeFmt::kR11G11B10Float) return {kGcnBufFmt10_11_11, kGcnBufNumFloat, {4u, 5u, 6u, 1u}, true};
    const P::FmtInfo& fi = P::fmt_info(f);
    const uint32_t cb = fi.comps ? fi.bytes / fi.comps : 0u;
    if (fi.srgb || fi.comps * cb != fi.bytes || (fi.comps == 3u && cb != 4u) || (cb == 1u && fi.kind == P::kFloat))
        return {};
    static constexpr uint8_t kData[3][4] = {
        {kGcnBufFmt8, kGcnBufFmt8_8, 0u, kGcnBufFmt8_8_8_8},
        {kGcnBufFmt16, kGcnBufFmt16_16, 0u, kGcnBufFmt16_16_16_16},
        {kGcnBufFmt32, kGcnBufFmt32_32, kGcnBufFmt32_32_32, kGcnBufFmt32_32_32_32}};
    const uint32_t row = cb == 1u ? 0u : cb == 2u ? 1u : cb == 4u ? 2u : 3u;
    if (row > 2u || fi.comps < 1u || fi.comps > 4u) return {};
    uint32_t num = 0u;
    switch (fi.kind) {
        case P::kUnorm:   num = kGcnBufNumUnorm; break;
        case P::kSnorm:   num = kGcnBufNumSnorm; break;
        case P::kUscaled: num = kGcnBufNumUscaled; break;
        case P::kSscaled: num = kGcnBufNumSscaled; break;
        case P::kUint:    num = kGcnBufNumUint; break;
        case P::kSint:    num = kGcnBufNumSint; break;
        case P::kFloat:   num = kGcnBufNumFloat; break;
        default:          return {};
    }
    VtxFmtDesc d{kData[row][fi.comps - 1u], num, {4u, 0u, 0u, 1u}, true};
    for (uint32_t c = 1u; c < fi.comps; ++c) d.swz[c] = static_cast<uint8_t>(4u + c);
    if (fi.bgra) d.swz[0] = 6u, d.swz[2] = 4u;
    return d;
}

uint32_t map_cmp(abi::PipeCompare c) {
    switch (c) {
        case abi::PipeCompare::kNever:        return kGcnCmpNever;
        case abi::PipeCompare::kLess:         return kGcnCmpLess;
        case abi::PipeCompare::kEqual:        return kGcnCmpEqual;
        case abi::PipeCompare::kLessEqual:    return kGcnCmpLEqual;
        case abi::PipeCompare::kGreater:      return kGcnCmpGreater;
        case abi::PipeCompare::kNotEqual:     return kGcnCmpNotEqual;
        case abi::PipeCompare::kGreaterEqual: return kGcnCmpGEqual;
        default:                              return kGcnCmpAlways;
    }
}

uint32_t map_blend_factor(abi::PipeBlendFactor f) {
    switch (f) {
        case abi::PipeBlendFactor::kZero:               return kGcnBlendZero;
        case abi::PipeBlendFactor::kOne:                return kGcnBlendOne;
        case abi::PipeBlendFactor::kSrcColor:           return kGcnBlendSrcColor;
        case abi::PipeBlendFactor::kOneMinusSrcColor:   return kGcnBlendOneMinusSrcCol;
        case abi::PipeBlendFactor::kDstColor:           return kGcnBlendDstColor;
        case abi::PipeBlendFactor::kOneMinusDstColor:   return kGcnBlendOneMinusDstCol;
        case abi::PipeBlendFactor::kSrcAlpha:           return kGcnBlendSrcAlpha;
        case abi::PipeBlendFactor::kOneMinusSrcAlpha:   return kGcnBlendOneMinusSrcA;
        case abi::PipeBlendFactor::kDstAlpha:           return kGcnBlendDstAlpha;
        case abi::PipeBlendFactor::kOneMinusDstAlpha:   return kGcnBlendOneMinusDstA;
        case abi::PipeBlendFactor::kConstColor:         return kGcnBlendConstColor;
        case abi::PipeBlendFactor::kOneMinusConstColor: return kGcnBlendOneMinusConstCol;
        case abi::PipeBlendFactor::kConstAlpha:         return kGcnBlendConstAlpha;
        case abi::PipeBlendFactor::kOneMinusConstAlpha: return kGcnBlendOneMinusConstA;
        case abi::PipeBlendFactor::kSrcAlphaSaturate:   return kGcnBlendSrcAlphaSat;
        case abi::PipeBlendFactor::kSrc1Color:          return kGcnBlendSrc1Color;
        case abi::PipeBlendFactor::kOneMinusSrc1Color:  return kGcnBlendInvSrc1Color;
        case abi::PipeBlendFactor::kSrc1Alpha:          return kGcnBlendSrc1Alpha;
        case abi::PipeBlendFactor::kOneMinusSrc1Alpha:  return kGcnBlendInvSrc1Alpha;
        default:                                        return kGcnBlendOne;
    }
}

uint32_t map_blend_eq(abi::PipeBlendEq eq) {
    switch (eq) {
        case abi::PipeBlendEq::kAdd:             return 0u; // COMB_DST_PLUS_SRC
        case abi::PipeBlendEq::kSubtract:        return 1u; // COMB_SRC_MINUS_DST
        case abi::PipeBlendEq::kReverseSubtract: return 4u; // COMB_DST_MINUS_SRC
        case abi::PipeBlendEq::kMin:             return 2u; // COMB_MIN_DST_SRC
        case abi::PipeBlendEq::kMax:             return 3u; // COMB_MAX_DST_SRC
        default:                                 return 0u;
    }
}

uint32_t map_wrap(abi::PipeWrap w) {
    switch (w) {
        case abi::PipeWrap::kRepeat:         return 0u; // SQ_TEX_WRAP
        case abi::PipeWrap::kMirroredRepeat: return 1u; // SQ_TEX_MIRROR
        case abi::PipeWrap::kClampToEdge:    return 2u; // SQ_TEX_CLAMP_LAST_TEXEL
        case abi::PipeWrap::kClampToBorder:  return 6u; // SQ_TEX_CLAMP_BORDER
        case abi::PipeWrap::kClamp:          return 4u; // SQ_TEX_CLAMP_HALF_BORDER (radeonsi si_tex_wrap)
        case abi::PipeWrap::kMirrorClampToEdge: return 3u; // SQ_TEX_MIRROR_ONCE_LAST_TEXEL
        default:                             return 0u;
    }
}

uint32_t map_prim(abi::PipePrim p, bool* ok) {
    *ok = true;
    switch (p) {
        case abi::PipePrim::kPoints:        return kVgtPrimPointList;
        case abi::PipePrim::kLines:         return kVgtPrimLineList;
        case abi::PipePrim::kLineStrip:     return kVgtPrimLineStrip;
        case abi::PipePrim::kTriangles:     return kVgtPrimTriList;
        case abi::PipePrim::kTriangleStrip: return kVgtPrimTriStrip;
        case abi::PipePrim::kTriangleFan:   return kVgtPrimTriFan;
        case abi::PipePrim::kLineLoop:      return kVgtPrimLineLoop;
        case abi::PipePrim::kQuads:         return kVgtPrimQuadList;
        case abi::PipePrim::kQuadStrip:     return kVgtPrimQuadStrip;
        case abi::PipePrim::kPolygon:       return kVgtPrimPolygon;
        case abi::PipePrim::kLinesAdj:      return kVgtPrimLineListAdj; // without a GS the VS skips adjacent vertices
        case abi::PipePrim::kLineStripAdj:  return kVgtPrimLineStripAdj;
        case abi::PipePrim::kTrianglesAdj:  return kVgtPrimTriListAdj;
        case abi::PipePrim::kTriangleStripAdj: return kVgtPrimTriStripAdj;
        case abi::PipePrim::kPatches:       return kVgtPrimPatch; // VGT_LS_HS_CONFIG has the vertices
        default: *ok = false; return kVgtPrimTriList;
    }
}

// Typed buffer format of storage image and texel buffer elements (ac_vtx_format_info, BUF_DATA_FORMAT /
// BUF_NUM_FORMAT); stores do not swizzle, so only formats in R, G, B, A order
VtxFmtDesc map_img_fmt(P::PipeFmt f) {
    using F = P::PipeFmt;
    const P::FmtInfo& fi = P::fmt_info(f);
    switch (f) {
        case F::kR10G10B10A2Unorm: return {9u, kGcnBufNumUnorm, {4u, 5u, 6u, 7u}, true}; // 2_10_10_10
        case F::kR10G10B10A2Uint: return {9u, kGcnBufNumUint, {4u, 5u, 6u, 7u}, true};
        case F::kR11G11B10Float: return {6u, kGcnBufNumFloat, {4u, 5u, 6u, 1u}, true}; // 10_11_11
        case F::kB8G8R8A8Unorm: case F::kB8G8R8A8Srgb: case F::kR8G8B8A8Srgb: return {};
        default: break;
    }
    if (fi.compressed || !fi.comps || fi.bytes % fi.comps) return {};
    const uint32_t cb = fi.bytes / fi.comps;
    static constexpr uint32_t k8[5] = {0u, kGcnBufFmt8, kGcnBufFmt8_8, 0u, kGcnBufFmt8_8_8_8};
    static constexpr uint32_t k16[5] = {0u, kGcnBufFmt16, kGcnBufFmt16_16, 0u, kGcnBufFmt16_16_16_16};
    static constexpr uint32_t k32[5] = {0u, kGcnBufFmt32, kGcnBufFmt32_32, kGcnBufFmt32_32_32, kGcnBufFmt32_32_32_32};
    const uint32_t df = cb == 1u ? k8[fi.comps] : cb == 2u ? k16[fi.comps] : cb == 4u ? k32[fi.comps] : 0u;
    uint32_t nf;
    switch (fi.kind) {
        case P::kUnorm: nf = kGcnBufNumUnorm; break;
        case P::kSnorm: nf = kGcnBufNumSnorm; break;
        case P::kUint: nf = kGcnBufNumUint; break;
        case P::kSint: nf = kGcnBufNumSint; break;
        case P::kFloat: nf = cb == 1u ? 0xFFu : kGcnBufNumFloat; break;
        default: nf = 0xFFu; break;
    }
    if (!df || nf == 0xFFu) return {};
    VtxFmtDesc v{df, nf, {4u, 0u, 0u, 1u}, true};
    for (uint32_t c = 1u; c < fi.comps; ++c) v.swz[c] = static_cast<uint8_t>(4u + c);
    return v;
}

uint8_t compose_swz(const uint8_t fmt_swz[4], uint8_t swz_enum) {
    switch (swz_enum) {
        case abi::kPipeSwz0: return 0u;
        case abi::kPipeSwz1: return 1u;
        case abi::kPipeSwzR: return fmt_swz[0];
        case abi::kPipeSwzG: return fmt_swz[1];
        case abi::kPipeSwzB: return fmt_swz[2];
        case abi::kPipeSwzA: return fmt_swz[3];
        default:             return 0u;
    }
}

// SQ_RSRC_IMG_* type of a binding, 0 for targets the draws do not sample: the stored arrays keep an array type
// under 1D and 2D views (si_tex_dim takes the resource target unless the view is a cube)
uint32_t img_type(const P::Texture& t) {
    const bool layered = t.depth > 1u || t.first_layer;
    switch (t.target) {
        case abi::PipeTexTarget::k1D:        return layered ? kGcnImgType1DArray : kGcnImgType1D;
        case abi::PipeTexTarget::k2D:        return layered ? kGcnImgType2DArray : kGcnImgType2D;
        case abi::PipeTexTarget::kRect:      return kGcnImgType2D;
        case abi::PipeTexTarget::k3D:        return kGcnImgType3D;
        case abi::PipeTexTarget::k1DArray:   return kGcnImgType1DArray;
        case abi::PipeTexTarget::k2DArray:   return kGcnImgType2DArray;
        case abi::PipeTexTarget::kCube:
        case abi::PipeTexTarget::kCubeArray: return kGcnImgTypeCube;
        case abi::PipeTexTarget::k2DMS:      return layered ? kGcnImgType2DMsaaArray : kGcnImgType2DMsaa;
        case abi::PipeTexTarget::k2DMSArray: return kGcnImgType2DMsaaArray;
        default:                             return 0u;
    }
}

void write_vsharp(volatile uint32_t* dst, uint64_t mc, uint32_t stride, uint32_t num_records,
                  uint32_t data_fmt, uint32_t num_fmt, const uint8_t swz[4]) {
    dst[0] = abi::cpu_to_le32(static_cast<uint32_t>(mc & 0xFFFFFFFFu));
    dst[1] = abi::cpu_to_le32(static_cast<uint32_t>((mc >> 32) & 0xFFFFu) | ((stride & 0x3FFFu) << 16));
    dst[2] = abi::cpu_to_le32(num_records);
    dst[3] = abi::cpu_to_le32(static_cast<uint32_t>(swz[0]) |
                              (static_cast<uint32_t>(swz[1]) << 3) |
                              (static_cast<uint32_t>(swz[2]) << 6) |
                              (static_cast<uint32_t>(swz[3]) << 9) |
                              ((num_fmt & 0x7u) << 12) |
                              ((data_fmt & 0xFu) << 15));
}

// Ring V# (radeonsi si_set_ring_buffer / ESGS and GSVS descriptors): 32-bit dwords; swizzled ones with ELEMENT_SIZE 4
// bytes, INDEX_STRIDE istride (0..3: 8..64 lanes) and ADD_TID, whose DATA_FORMAT field is part of the stride on GFX8
void write_ring_vsharp(volatile uint32_t* dst, uint64_t mc, uint32_t stride, uint32_t num_records, bool swizzle,
                       uint32_t istride, GcnGen gen) {
    const uint8_t swz[4] = {4u, 5u, 6u, 7u};
    write_vsharp(dst, mc, stride, num_records, kGcnBufFmt32, kGcnBufNumFloat, swz);
    if (!swizzle) return;
    dst[1] = abi::cpu_to_le32(abi::le32_to_cpu(dst[1]) | 1u << 31);
    uint32_t w3 = abi::le32_to_cpu(dst[3]) | 1u << 19 | (istride & 3u) << 21 | 1u << 23;
    if (gen == GcnGen::kVi) w3 &= ~(0xFu << 15);
    dst[3] = abi::cpu_to_le32(w3);
}

// --- gpu::pipe Hooks ---
void pipe_caps_hook(FbDev* self, abi::PipeCaps& c) {
    c.level = static_cast<uint32_t>(abi::PipeLevel::kSm4);
    c.features = abi::kPipeFeatVertexHw | abi::kPipeFeatFlowControl | abi::kPipeFeatVsTexture | abi::kPipeFeatInteger |
                 abi::kPipeFeatNpot | abi::kPipeFeatIndepBlend | abi::kPipeFeatDepthClamp |
                 abi::kPipeFeatTexFloat | abi::kPipeFeatRtFloat | abi::kPipeFeatInstancing |
                 abi::kPipeFeatTex3d | abi::kPipeFeatTexCube | abi::kPipeFeatTexArray | abi::kPipeFeatTexCubeArray |
                 abi::kPipeFeatShadow | abi::kPipeFeatCubeFaces | abi::kPipeFeatTexOffset |
                 abi::kPipeFeatTexCompressed | abi::kPipeFeatTexRgtc | abi::kPipeFeatSrgb | abi::kPipeFeatFmtWide |
                 abi::kPipeFeatDepthFloat | abi::kPipeFeatDualSrc | abi::kPipeFeatStreamOut |
                 abi::kPipeFeatGeometry;
    c.features2 = abi::kPipeFeat2SrgbRender | abi::kPipeFeat2TexBptc | abi::kPipeFeat2CullDistance | abi::kPipeFeat2FineDerivatives | abi::kPipeFeat2TargetReads |
                  abi::kPipeFeat2MultiViewport | abi::kPipeFeat2DepthBounds | abi::kPipeFeat2PipelineStats |
                  abi::kPipeFeat2GroupVote | abi::kPipeFeat2HelperInput | abi::kPipeFeat2FloatExchange |
                  abi::kPipeFeat2Doubles | abi::kPipeFeat2DoubleFma | // native v_*_f64, the rest by lower_doubles()
                  abi::kPipeFeat2MirrorClamp;
    c.features2 |= abi::kPipeFeat2Tex3dTarget;
    // multisampled targets and textures in 2D macro tiles on CIK / VI, at the standard sample locations; sample
    // shading runs every sample
    if (gcn_dev(self)->compute) c.features |= abi::kPipeFeatCompute;
    c.sample_counts = 1u;
    if (gcn_dev(self)->gen != GcnGen::kSi && gcn_dev(self)->msaa_caps) {
        c.sample_counts |= 2u | 4u | 8u, c.features |= abi::kPipeFeatTexMs;
        c.features2 |= abi::kPipeFeat2SampleShading | abi::kPipeFeat2EmptySamples;
    }
    c.max_tex_size = 16384u; // T# WIDTH and HEIGHT minus one in 14 bits, kGcnMaxRtDim
    c.max_cube_size = 16384u;
    c.samples_bits = 63; // ZPASS_DONE counts below the valid bit
    c.max_tex3d_size = 2048u;
    c.max_layers = 2048u; // GFX6-8 (Mesa max_texture_array_layers)
    c.max_fs_units = kPipeMaxUnits;
    c.max_vs_units = kPipeMaxUnits;
    c.max_targets = kPipeMaxTargets;
    c.max_attribs = P::kMaxAttribs;
    c.max_varyings = GcnPipeShader::kMaxParams;
    c.max_cbuf_vec4s = 4096u; // 64 KiB buffers: offsets past the MUBUF immediate go through VGPR offsets
    c.max_vs_insts = 0u;
    c.max_fs_insts = 0u;
    c.max_temps = 0u;
    // workgroups of up to 16 waves on one CU; shared memory within the GFX6 LDS of 32 KiB per workgroup
    c.max_cs_threads = 1024u, c.max_cs_size_x = c.max_cs_size_y = 1024u, c.max_cs_size_z = 64u;
    c.max_cs_shared = 32768u, c.max_cs_storage_bufs = P::kMaxStorageBufs, c.max_cs_images = kGcnMaxImages;
    c.max_texel_buffer = kGcnMaxTexelBuffer;
    // graphics stages access storage buffers (32-bit byte offsets) and images through the tables their texture
    // table points to
    c.max_gfx_storage_bufs = kGcnGfxSbufs, c.max_storage_range = 1u << 31;
    if (gcn_dev(self)->gfx_stores) {
        c.features2 |= abi::kPipeFeat2FragmentStores | abi::kPipeFeat2VertexStores;
        c.max_gfx_images = kGcnMaxImages < P::kMaxGfxImages ? kGcnMaxImages : P::kMaxGfxImages;
    }
    // geometry shaders as radeonsi's legacy GS: 256 vertices of 1024 components; every output takes a vec4 of the
    // GSVS stride (below 16 KiB per GS lane)
    c.max_gs_vertices = 256u, c.max_gs_vec4s = 256u, c.max_gs_inputs = 32u, c.max_gs_outputs = GcnPipeShader::kMaxParams;
    c.max_vertex_streams = S::kMaxVertexStreams; // a GSVS region per stream, those above 0 for stream output
    // tessellation as radeonsi GFX6-8 (LS, HS, the TES in the VS or ES stage): 32 vec4s per vertex, 30 per patch
    // besides the levels; the outputs of all a patch's vertices within an offchip workgroup and the 32 KiB LDS
    if (gcn_dev(self)->tess) {
        c.features2 |= abi::kPipeFeat2Tessellation;
        c.max_patch_vertices = S::kMaxPatchVertices, c.max_tess_level = S::kMaxTessLevel;
        c.max_tess_vec4s = 32u, c.max_patch_vec4s = 30u, c.max_tess_total_vec4s = 1024u;
    }
    c.max_gather_comps = 4u; // TG4 with offsets on every target and format, LODQ
    c.max_aniso = 16u; // MAX_ANISO_RATIO 16:1
    c.max_xfb_components = 64u; // the stores of the VS (radeonsi: 4 vec4 x 16 per buffer)
    c.max_point_size = f32_bits(kGcnMaxPointSize);
    c.max_line_width = f32_bits(kGcnMaxPointSize);
}

// Compiles a module into the shader pool and makes it visible to the shader caches
GcnPipeShader* shader_upload(GcnDev* d, const S::Module& ir, const GcnCgOpts& opts) {
    if (!d->ring_ready || d->shader_va == 0) return no(d, "no command ring"), nullptr;

    GcnShaderProg prog{};
    GcnPipeShader meta{};
    GcnCgOpts o = opts;
    // Tonga (0x692x/0x693x) and Iceland/Topaz (0x690x): Mesa SGPRInitBug
    o.sgpr_init_bug = (d->device_id >= 0x6900u && d->device_id <= 0x690Fu) ||
                      (d->device_id >= 0x6920u && d->device_id <= 0x693Fu);
    if (!gcn_compile_pipe_shader(d->gen, ir, prog, meta, o)) return no(d, "GCN shader compile"), nullptr;

    auto* sh = gpu::make<GcnPipeShader>();
    if (!sh) return no(d, "out of memory"), nullptr;
    *sh = meta;
    sh->code_bytes = (prog.count * 4u + 255u) & ~255u;
    sh->code = static_cast<uint32_t*>(usr::malloc(sh->code_bytes));
    if (!sh->code || prog.overflow || !d->pipe_shaders.push(sh)) {
        usr::free(sh->code);
        gpu::destroy(sh);
        return no(d, "out of memory"), nullptr;
    }
    for (uint32_t i = 0; i < sh->code_bytes / 4u; ++i) sh->code[i] = i < prog.count ? prog.code[i] : 0xBF810000u;
    // The formats of the default exports, and the module that variants for other targets compile from
    if (sh->col_fmt == kGcnColFmtAuto) {
        sh->col_fmt = 0u;
        for (uint32_t i = 0u; i < kPipeMaxTargets; ++i)
            if (sh->mrt_mask >> i & 1u) sh->col_fmt |= (opts.exp_f32 ? kGcnSpi32Abgr : kGcnSpiFp16Abgr) << (i * 4u);
    }
    if (opts.so && opts.so->nbuf) { // the stream output a VS variant writes
        sh->so = gpu::make<GcnSoKey>();
        if (!sh->so || !sh->so->decl.resize(opts.so->ndecl)) {
            pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(sh));
            return no(d, "out of memory"), nullptr;
        }
        for (uint32_t i = 0; i < opts.so->ndecl; ++i) sh->so->decl[i] = opts.so->decl[i];
        sh->so->nbuf = opts.so->nbuf;
        for (uint32_t b = 0; b < opts.so->nbuf; ++b)
            sh->so->stride[b] = opts.so->buf[b].stride, sh->so->stream[b] = opts.so->buf[b].stream;
    }
    // the GS inputs an ES variant stores, the TCS inputs an LS variant stores, the TES inputs an HS variant stores
    auto keep = [&](gpu::Vec<GcnGsIn>& v, const GcnGsIn* in, uint32_t n) {
        if (!v.resize(n)) return false;
        for (uint32_t i = 0; i < n; ++i) v[i] = in[i];
        return true;
    };
    const bool hs_key = opts.hs;
    if ((opts.es || opts.ls || hs_key) && !sh->so) sh->so = gpu::make<GcnSoKey>();
    if (((opts.es || opts.ls || hs_key) && !sh->so) || (opts.es && !keep(sh->so->es, opts.es, opts.es_slots)) ||
        (opts.ls && !keep(sh->so->ls, opts.ls, opts.ls_slots)) ||
        (hs_key && (!keep(sh->so->tes_vtx, opts.tes_vtx, opts.tes_vtx_n) || !keep(sh->so->tes_patch, opts.tes_patch, opts.tes_patch_n)))) {
        pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(sh));
        return no(d, "out of memory"), nullptr;
    }
    const bool base = opts.col_fmt == kGcnColFmtAuto && !opts.so && !opts.es && !opts.vs_primid && !opts.ls && !hs_key;
    const bool vstage = ir.stage == S::Stage::kVertex || ir.stage == S::Stage::kTessCtrl || ir.stage == S::Stage::kTessEval;
    if (base && (ir.stage == S::Stage::kFragment || vstage) &&
        (!(sh->variants = gpu::make<GcnPsVariants>()) || !S::serialize(ir, sh->variants->wire))) {
        pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(sh));
        return no(d, "out of memory"), nullptr;
    }
    if (base && (ir.stage == S::Stage::kTessCtrl || ir.stage == S::Stage::kTessEval)) { // the inputs that key variants
        bool ok = (sh->tio = gpu::make<GcnTessIo>()) != nullptr;
        for (uint32_t i = 0; ok && i < ir.inputs.size(); ++i) {
            const S::Io& in = ir.inputs[i];
            if (S::patch_io(in.sem)) ok = sh->tio->patch.push({in.sem, in.index});
            else if (!S::prim_input(in.sem)) ok = sh->tio->vtx.push({in.sem, in.index});
        }
        if (!ok) {
            pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(sh));
            return no(d, "out of memory"), nullptr;
        }
        sh->tio->domain = ir.domain, sh->tio->spacing = ir.spacing, sh->tio->ccw = ir.ccw, sh->tio->points = ir.point_mode;
    }
    if (!code_resident(d, &sh, 1u)) {
        pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(sh));
        return no(d, "shader pool full"), nullptr;
    }
    return sh;
}

// The fragment shader compiled for the export formats of the bound targets and the broadcast of colour 0 to
// them (radeonsi's spi_shader_col_format key): fs itself or a variant compiled on first use
bool tri_prim(abi::PipePrim p);

// The vertex shader writing the bound stream output (radeonsi's legacy streamout in the VS): vs itself without
// stream output, else a variant compiled on first use for these captured outputs and strides
bool so_same(const GcnSoKey* k, const P::StreamOut& so) {
    if (!k || k->nbuf != so.nbuf || k->decl.size() != so.ndecl) return false;
    for (uint32_t b = 0; b < so.nbuf; ++b)
        if (k->stride[b] != so.buf[b].stride || k->stream[b] != so.buf[b].stream) return false;
    for (uint32_t i = 0; i < so.ndecl; ++i) {
        const P::StreamDecl &a = k->decl[i], &b = so.decl[i];
        if (a.sem != b.sem || a.index != b.index || a.first != b.first || a.count != b.count || a.buffer != b.buffer ||
            a.offset != b.offset)
            return false;
    }
    return true;
}
// Copy shader of a geometry shader (radeonsi si_generate_gs_copy_shader): GS output i is input i (generic i, as
// vertex shader inputs are), read from the GSVS ring and exported as a vertex shader would; outputs only a GS
// writes (primitive id, layer) make it a module that only this driver builds
void gs_copy_module(const GcnGsInfo& gi, S::Module& cm) {
    cm.stage = S::Stage::kVertex;
    for (uint32_t i = 0; i < gi.out.size(); ++i) {
        const S::Io& o = gi.out[i];
        const uint32_t in = cm.input(S::Sem::kGeneric, static_cast<uint8_t>(i));
        cm.emit(S::Op::kMov, S::odst(cm.output(o.sem, o.index, o.mask)), S::isrc(in));
    }
    cm.emit(S::Op::kRet);
}
// primid: without a GS the VS exports the VGT primitive id for an FS that reads it (radeonsi vs_export_prim_id)
// edge: the VS exports the edge flags of polygon edges (edge_flags)
GcnPipeShader* vs_for_stream(GcnDev* d, GcnPipeShader* vs, const P::State& st, const GcnGsInfo* gi = nullptr,
                             bool primid = false, bool edge = false) {
    if (!st.so.nbuf && !primid && !edge) return vs;
    if (!vs->variants) return no(d, "stream output variant"), nullptr;
    for (GcnPipeShader* v : vs->variants->list)
        if (!v->es && v->vs_primid == primid && v->edge_flag == edge && (st.so.nbuf ? so_same(v->so, st.so) : !v->so))
            return v;
    S::Module m;
    if (gi) gs_copy_module(*gi, m);
    else if (!S::deserialize(vs->variants->wire.data(), vs->variants->wire.size(), m))
        return no(d, "stream output variant"), nullptr;
    GcnCgOpts o;
    o.so = &st.so;
    o.gs_copy_max = vs->gs_copy ? vs->gs_max_vert : 0u, o.gs_copy_streams = vs->gs_copy ? vs->gs_streams : 1u;
    o.vs_primid = primid, o.edge_flag = edge;
    GcnPipeShader* v = shader_upload(d, m, o);
    if (!v) return no(d, "stream output variant"), nullptr;
    if (!vs->variants->list.push(v)) {
        pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(v));
        return no(d, "out of memory"), nullptr;
    }
    return v;
}

// The vertex shader before a geometry shader (radeonsi's ES): a variant storing the outputs the GS reads to their
// ESGS ring slots
GcnPipeShader* es_for(GcnDev* d, GcnPipeShader* vs, const GcnGsInfo& gi) {
    auto same = [&](const GcnPipeShader* v) {
        if (!v->es || !v->so || v->so->es.size() != gi.in.size()) return false;
        for (uint32_t i = 0; i < gi.in.size(); ++i)
            if (v->so->es[i].sem != gi.in[i].sem || v->so->es[i].index != gi.in[i].index) return false;
        return true;
    };
    if (!vs->variants) return no(d, "vertex shader variant"), nullptr;
    for (GcnPipeShader* v : vs->variants->list)
        if (same(v)) return v;
    S::Module m;
    if (!S::deserialize(vs->variants->wire.data(), vs->variants->wire.size(), m)) return no(d, "vertex shader variant"), nullptr;
    GcnCgOpts o;
    o.es = gi.in.data(), o.es_slots = gi.in.size();
    GcnPipeShader* v = shader_upload(d, m, o);
    if (!v) return no(d, "vertex shader variant"), nullptr;
    if (!vs->variants->list.push(v)) {
        pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(v));
        return no(d, "out of memory"), nullptr;
    }
    return v;
}

bool same_ins(const gpu::Vec<GcnGsIn>& a, const GcnGsIn* b, uint32_t n) {
    if (a.size() != n) return false;
    for (uint32_t i = 0; i < n; ++i)
        if (a[i].sem != b[i].sem || a[i].index != b[i].index) return false;
    return true;
}
// A variant of the shader created from a module, compiled on first use for these options
template <typename Same>
GcnPipeShader* variant_for(GcnDev* d, GcnPipeShader* sh, const GcnCgOpts& o, Same&& same) {
    if (!sh->variants) return no(d, "shader variant"), nullptr;
    for (GcnPipeShader* v : sh->variants->list)
        if (same(v)) return v;
    S::Module m;
    if (!S::deserialize(sh->variants->wire.data(), sh->variants->wire.size(), m)) return no(d, "shader variant"), nullptr;
    GcnPipeShader* v = shader_upload(d, m, o);
    if (!v) return no(d, "shader variant"), nullptr;
    if (!sh->variants->list.push(v)) {
        pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(v));
        return no(d, "out of memory"), nullptr;
    }
    return v;
}
// The vertex shader before a control shader (radeonsi's LS): a variant storing the outputs the TCS reads to their
// LDS slots
GcnPipeShader* ls_for(GcnDev* d, GcnPipeShader* vs, const GcnTessIo& tcs) {
    GcnCgOpts o;
    o.ls = tcs.vtx.data(), o.ls_slots = tcs.vtx.size();
    return variant_for(d, vs, o, [&](const GcnPipeShader* v) { return v->ls && v->so && same_ins(v->so->ls, o.ls, o.ls_slots); });
}
// The control shader as HS: a variant storing the outputs the TES reads to their offchip slots and the tess factors
// of its domain
GcnPipeShader* hs_for(GcnDev* d, GcnPipeShader* tcs, const GcnTessIo& tes) {
    GcnCgOpts o;
    o.tes_vtx = tes.vtx.data(), o.tes_vtx_n = tes.vtx.size(), o.tes_patch = tes.patch.data(), o.tes_patch_n = tes.patch.size();
    o.tes_domain = static_cast<uint8_t>(tes.domain), o.hs = true;
    auto same = [&](const GcnPipeShader* v) {
        return v != tcs && v->hs_domain == o.tes_domain && v->so && same_ins(v->so->tes_vtx, o.tes_vtx, o.tes_vtx_n) &&
               same_ins(v->so->tes_patch, o.tes_patch, o.tes_patch_n);
    };
    return variant_for(d, tcs, o, same);
}

// Vertices per input primitive of a geometry shader, and whether draws of p feed it
uint32_t gs_in_verts(S::GsPrim p) {
    switch (p) {
        case S::GsPrim::kPoints:        return 1u;
        case S::GsPrim::kLines:         return 2u;
        case S::GsPrim::kLinesAdj:      return 4u;
        case S::GsPrim::kTriangles:     return 3u;
        case S::GsPrim::kTrianglesAdj:  return 6u;
    }
    return 0u;
}
bool gs_takes(S::GsPrim g, abi::PipePrim p) {
    using PP = abi::PipePrim;
    switch (g) {
        case S::GsPrim::kPoints:       return p == PP::kPoints;
        case S::GsPrim::kLines:        return p == PP::kLines || p == PP::kLineStrip || p == PP::kLineLoop;
        case S::GsPrim::kLinesAdj:     return p == PP::kLinesAdj || p == PP::kLineStripAdj;
        case S::GsPrim::kTriangles:    return p == PP::kTriangles || p == PP::kTriangleStrip || p == PP::kTriangleFan;
        case S::GsPrim::kTrianglesAdj: return p == PP::kTrianglesAdj || p == PP::kTriangleStripAdj;
    }
    return false;
}

// Edge flags of the draw's vertices matter for polygons drawn as lines or points; the edges of geometry shader
// output all are boundaries
bool edge_flags(const P::State& st, abi::PipePrim p) {
    using PP = abi::PipePrim;
    const bool poly = p == PP::kTriangles || p == PP::kTriangleStrip || p == PP::kTriangleFan || p == PP::kQuads ||
                      p == PP::kQuadStrip || p == PP::kPolygon;
    return st.edge.on && !st.gs && !st.tes_ir && poly &&
           (st.rs.poly_front != abi::PipePolyMode::kFill || st.rs.poly_back != abi::PipePolyMode::kFill);
}

// The hardware stages of a draw: the vertex shader (as ES before a geometry shader), the GS and the shader in the
// VS stage (the vertex shader, else the GS copy shader), each with the stream output variant where it applies. With
// tessellation the vertex shader runs as LS, the control shader as HS, and the evaluation shader takes the vertex
// shader's place after them.
// The primitives the tessellator makes of the evaluation shader's patches
abi::PipePrim tes_prim(const GcnTessIo& t) {
    return t.points ? abi::PipePrim::kPoints : t.domain == S::Domain::kIsolines ? abi::PipePrim::kLines : abi::PipePrim::kTriangles;
}
bool draw_shaders(GcnDev* d, const P::State& st, abi::PipePrim prim, DrawShaders& ds) {
    GcnPipeShader* first = gcn_sh(st.vs);
    if (st.tes) {
        GcnPipeShader *tcs = gcn_sh(st.tcs), *tes = gcn_sh(st.tes);
        if (!d->tess) return no(d, "tessellation switched off");
        if (!tcs || !tcs->tio || !tes->tio) return no(d, "tessellation shaders");
        if (prim != abi::PipePrim::kPatches) return no(d, "tessellation of", pipe_ev(prim));
        ds.ls = ls_for(d, first, *tcs->tio);
        ds.hs = ds.ls ? hs_for(d, tcs, *tes->tio) : nullptr;
        if (!ds.hs) return false;
        first = ds.tes = tes, prim = tes_prim(*tes->tio);
    } else if (prim == abi::PipePrim::kPatches) {
        return no(d, "patches without tessellation");
    }
    if (!st.gs) {
        bool primid = false;
        const GcnPipeShader* fs = gcn_sh(st.fs);
        for (uint32_t k = 0u; k < fs->num_params; ++k) primid |= fs->varyings[k].sem == S::Sem::kPrimitiveId;
        ds.vx = ds.vs = vs_for_stream(d, first, st, nullptr, primid, !st.tes && edge_flags(st, prim));
        return ds.vs != nullptr;
    }
    ds.gs = gcn_sh(st.gs);
    if (!ds.gs->gsi) return no(d, "geometry shader");
    if (!gs_takes(ds.gs->gsi->in_prim, prim)) return no(d, "geometry input primitive", pipe_ev(prim));
    ds.vx = es_for(d, first, *ds.gs->gsi);
    ds.vs = ds.vx ? vs_for_stream(d, ds.gs->gsi->copy, st, ds.gs->gsi) : nullptr;
    return ds.vs != nullptr;
}

// Shader engines (amdgpu's max_shader_engines) of the GFX6-8 parts; 4 when unknown, which sizes rings large enough
uint32_t gcn_num_se(const GcnDev* d) {
    const uint16_t id = d->device_id;
    auto in = [id](uint16_t lo, uint16_t hi) { return id >= lo && id <= hi; };
    if (in(0x6780u, 0x679Fu) || in(0x6800u, 0x681Fu) || in(0x6640u, 0x665Fu) || in(0x67E0u, 0x67FFu) ||
        in(0x6980u, 0x699Fu))
        return 2u; // Tahiti, Pitcairn, Bonaire, Polaris 11 and 12
    if (in(0x6820u, 0x683Fu) || in(0x6600u, 0x663Fu) || in(0x6660u, 0x666Fu) || in(0x9830u, 0x983Fu) ||
        in(0x1304u, 0x131Du) || in(0x9850u, 0x985Fu) || in(0x6900u, 0x691Fu) || in(0x9870u, 0x987Fu) || id == 0x98E4u)
        return 1u; // Verde, Oland, Hainan, Kabini, Kaveri, Mullins, Topaz, Carrizo, Stoney
    return 4u;
}

// ESGS and GSVS ring bytes for the draw's ES and GS (radeonsi si_update_gs_ring_buffers): two waves of 64 lanes
// for each of 32 GS waves per SE, the ESGS ring at least the VGT's vertex reuse depth, 64 MiB per SE at most
void gs_ring_bytes(const GcnDev* d, const GcnPipeShader* gs, uint32_t& esgs, uint32_t& gsvs) {
    const uint64_t se = gcn_num_se(d), waves = 32u * se, align = 256u * se, cap = ((64ull << 20) - 256u) * se;
    const uint64_t es_stride = uint64_t{gs->esgs_slots} * 16u;
    const uint64_t reuse = (d->gen == GcnGen::kVi ? 32u : 16u) * se;
    uint64_t e = waves * 2u * 64u * es_stride * gs_in_verts(gs->gsi->in_prim);
    const uint64_t emin = es_stride * reuse * 64u;
    if (e < emin) e = emin;
    uint64_t g = waves * 2u * 64u * uint64_t{gs->gsvs_comps} * 4u * gs->gs_max_vert * gs->gs_streams;
    e = (e + align - 1u) / align * align, g = (g + align - 1u) / align * align;
    esgs = static_cast<uint32_t>(e < cap ? (e ? e : align) : cap);
    gsvs = static_cast<uint32_t>(g < cap ? g : cap);
}

void gs_rings_release(GcnDev* d) {
    if (!d->esgs_bytes && !d->gsvs_bytes) return;
    if (d->ring_ready) gcn_wait_idle(&d->base);
    if (d->base.vram_give) {
        if (d->esgs_bytes) d->base.vram_give(&d->base, d->esgs_off, d->esgs_bytes);
        if (d->gsvs_bytes) d->base.vram_give(&d->base, d->gsvs_off, d->gsvs_bytes);
    }
    d->esgs_bytes = d->gsvs_bytes = 0u;
}

// Rings of at least these sizes; growing them waits for the GPU and has the next GS draw program the new sizes
bool gs_rings(GcnDev* d, uint32_t esgs, uint32_t gsvs) {
    if (d->esgs_bytes >= esgs && d->gsvs_bytes >= gsvs) return true;
    if (!d->base.vram_take) return false;
    if (d->esgs_bytes > esgs) esgs = d->esgs_bytes;
    if (d->gsvs_bytes > gsvs) gsvs = d->gsvs_bytes;
    gs_rings_release(d);
    uint64_t eo = 0, go = 0;
    while (!d->base.vram_take(&d->base, esgs, 256u, eo))
        if (!code_evict(d, nullptr, 0u, false)) return false;
    while (!d->base.vram_take(&d->base, gsvs, 256u, go))
        if (!code_evict(d, nullptr, 0u, false)) {
            if (d->base.vram_give) d->base.vram_give(&d->base, eo, esgs);
            return false;
        }
    d->esgs_off = eo, d->gsvs_off = go, d->esgs_bytes = esgs, d->gsvs_bytes = gsvs, d->gs_rings_dirty = true;
    return true;
}

// --- Tessellation (radeonsi GFX6-8, ac_fill_tess_info, ac_compute_num_tess_patches) ---
// GFX8 parts of two or more SEs distribute patches over them (DISTRIBUTION_MODE)
bool distributed_tess(const GcnDev* d) { return d->gen == GcnGen::kVi && gcn_num_se(d) >= 2u; }
// The offchip ring of a workgroup's HS outputs: 8K dwords, 4K on Hawaii (more than 256 workgroups of 8K hang it)

void tess_rings_release(GcnDev* d) {
    if (!d->tess_bytes) return;
    if (d->ring_ready) gcn_wait_idle(&d->base);
    if (d->base.vram_give) d->base.vram_give(&d->base, d->tess_off, d->tess_bytes + d->tf_bytes);
    d->tess_bytes = d->tf_bytes = d->hs_offchip_wg = 0u;
}
// The offchip ring for 4 workgroups per CU (127 per SE from GFX7 but Carrizo and Stoney, 63 before) and the TF ring
// for 3 workgroups of 64 triangles per CU; the next tessellated draw programs them
bool tess_rings(GcnDev* d) {
    if (d->tess_bytes) return true;
    if (!d->base.vram_take) return false;
    const uint32_t se = gcn_num_se(d), cu = d->num_cu > se ? d->num_cu : se;
    const bool cz = dev_in(d, 0x9870u, 0x987Fu) || d->device_id == 0x98E4u;
    const uint32_t cap = d->gen != GcnGen::kSi && !cz ? 127u : 63u, per_se = 4u * (cu / se);
    const uint32_t wg = (per_se < cap ? per_se : cap) * se;
    const uint32_t off = wg * gcn_offchip_wg_bytes(d), tf = 64u * 16u * 3u * cu;
    uint64_t o = 0;
    while (!d->base.vram_take(&d->base, off + tf, 256u, o))
        if (!code_evict(d, nullptr, 0u, false)) return false;
    d->tess_off = o, d->tess_bytes = off, d->tf_bytes = tf, d->hs_offchip_wg = wg, d->tess_rings_dirty = true;
    return true;
}

// A tessellated draw's workgroups: patches per HS workgroup, LDS bytes, the HS and TES layout SGPRs
uint32_t offchip_bytes(uint32_t ocp, uint32_t vslots, uint32_t pslots, uint32_t np) {
    return (np * ocp * 16u + 255u) / 256u * 256u * vslots + (np * 16u + 255u) / 256u * 256u * pslots;
}
bool tess_layout(const GcnDev* d, const GcnPipeShader* hs, uint32_t icp, bool primid, TessLayout& t) {
    const uint32_t ocp = hs->hs_out_cp, wgb = gcn_offchip_wg_bytes(d);
    if (!icp || icp > S::kMaxPatchVertices || !ocp) return false;
    const uint32_t lds_patch = icp * hs->lds_in_stride + hs->lds_out_patch;
    const uint32_t tpp = icp > ocp ? icp : ocp;
    uint32_t np = 192u / tpp;
    if (np > 127u) np = 127u;
    if (gcn_num_se(d) > 1u && !distributed_tess(d) && np > 16u) np = 16u; // balanced over the SEs by the IA
    while (np > 1u && offchip_bytes(ocp, hs->tess_vtx_slots, hs->tess_patch_slots, np) > wgb) --np;
    if (lds_patch && np > 32768u / lds_patch) np = 32768u / lds_patch;
    if (!np) np = 1u;
    const uint32_t threads = np * tpp; // without a partly filled last wave
    if (threads > 64u && 64u - threads % 64u >= (tpp > 8u ? tpp : 8u)) np = (threads & ~63u) / tpp;
    if (d->gen == GcnGen::kSi) { // GFX6 power management: one wave per workgroup, one patch with the primitive id
        if (np > 64u / tpp) np = 64u / tpp;
        if (primid && gcn_num_se(d) == 1u) np = 1u;
    }
    if (!np) np = 1u;
    if (np * lds_patch > 32768u || offchip_bytes(ocp, hs->tess_vtx_slots, hs->tess_patch_slots, np) > wgb) return false;
    const uint32_t attr = (np * ocp * 16u + 255u) / 256u * 256u, pstr = (np * 16u + 255u) / 256u * 256u;
    t.patches = np, t.lds = np * lds_patch;
    const uint32_t in_patch = icp * hs->lds_in_stride;
    const uint32_t h[6] = {in_patch, np * in_patch, attr, attr * hs->tess_vtx_slots, pstr, icp};
    const uint32_t e[4] = {attr, attr * hs->tess_vtx_slots, pstr, ocp};
    for (uint32_t i = 0; i < 6; ++i) t.hs[i] = h[i];
    for (uint32_t i = 0; i < 4; ++i) t.tes[i] = e[i];
    return true;
}

// Blend state as the CB takes it: MIN and MAX ignore their factors, so second-colour factors there become ONE
bool min_max(abi::PipeBlendEq e) { return e == abi::PipeBlendEq::kMin || e == abi::PipeBlendEq::kMax; }
P::Blend cb_blend(const P::Blend& b) {
    P::Blend o = b;
    if (min_max(o.eq_rgb)) o.src_rgb = o.dst_rgb = abi::PipeBlendFactor::kOne;
    if (min_max(o.eq_a)) o.src_a = o.dst_a = abi::PipeBlendFactor::kOne;
    return o;
}
// Logic ops (ROP3, the same for all targets) act on UNORM and integer targets and replace their blending; GL
// ignores them on the others, which the CB cannot do in the same draw (logic_mixed)
bool logic_target(const P::Surface& s) {
    const CbFmtDesc cf = map_cb_fmt(s.fmt);
    return cf.num_type == kCbNumUnorm || cf.num_type == kCbNumUint || cf.num_type == kCbNumSint;
}
uint32_t logic_rop3(const P::State& st, bool* mixed) {
    if (mixed) *mixed = false;
    if (!st.ncolor || !st.blend[0].logic || st.blend[0].logic_op == abi::PipeLogicOp::kCopy) return 0xCCu;
    bool on = false, off = false;
    for (uint32_t i = 0u; i < st.ncolor && i < P::kMaxTargets; ++i)
        if (st.color[i].valid()) (logic_target(st.color[i]) ? on : off) = true;
    if (mixed) *mixed = on && off;
    if (!on) return 0xCCu;
    // GL order to the truth table of (source, destination), radeonsi's ROP3 = func | func << 4
    static constexpr uint8_t kFunc[16] = {0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15};
    const uint32_t f = kFunc[static_cast<uint32_t>(st.blend[0].logic_op) & 15u];
    return f | f << 4;
}
// Target 0 blends with the second colour (MRT1, CB_BLEND1_CONTROL ENABLE only, as radeonsi)
bool dual_src(const P::State& st) {
    return st.ncolor && st.color[0].valid() && !P::fmt_is_integer(st.color[0].fmt) && cb_blend(st.blend[0]).dual_source();
}

GcnPipeShader* fs_for_targets(GcnDev* d, GcnPipeShader* fs, const P::State& st, abi::PipePrim prim) {
    uint32_t key = 0u;
    for (uint32_t i = 0u; i < st.ncolor && i < kPipeMaxTargets; ++i) {
        const P::Surface& s = st.color[i];
        if (s.valid()) key |= map_cb_fmt(s.fmt).col_fmt << (i * 4u);
    }
    const uint8_t rt = fs->color0_all && st.ncolor > 1u ? static_cast<uint8_t>(st.ncolor) : 1u;
    // only the targets the shader writes have exports (SPI_SHADER_COL_FORMAT ZERO for the others)
    const uint32_t written = rt > 1u ? (1u << rt) - 1u : fs->mrt_mask;
    for (uint32_t i = 0u; i < kPipeMaxTargets; ++i)
        if (!(written >> i & 1u)) key &= ~(0xFu << (i * 4u));
    const bool dual = dual_src(st) && ((fs->mrt_mask & 1u) || fs->writes_color1);
    if (dual) key = map_cb_fmt(st.color[0].fmt).col_fmt * 0x11u; // MRT0 and MRT1 in target 0's format
    if (!fs->mrt_mask && !dual) key = fs->col_fmt; // no colour exports to adjust
    // raster state in the code: two-sided colour inputs, the colour clamp of float and normalized targets
    // but UNORM ones, which the CB clamps
    bool colors = false;
    for (uint32_t k = 0u; k < fs->num_params; ++k) colors |= fs->varyings[k].sem == S::Sem::kColor;
    uint8_t raster = (st.rs.flags & abi::kPipeRsTwoSide) && colors ? kGcnFsTwoSide : 0u;
    if ((st.rs.flags & abi::kPipeRsPolyStipple) && tri_prim(prim)) {
        if (st.rs.poly_front == abi::PipePolyMode::kFill) raster |= kGcnFsStippleFront;
        if (st.rs.poly_back == abi::PipePolyMode::kFill) raster |= kGcnFsStippleBack;
    }
    uint8_t clamp = 0u;
    if (st.rs.flags & abi::kPipeRsClampFragColor)
        for (uint32_t i = 0u; i < st.ncolor && i < kPipeMaxTargets; ++i) {
            const P::Surface& s = st.color[i];
            if (s.valid() && (written >> i & 1u) && !P::fmt_is_integer(s.fmt) && P::fmt_info(s.fmt).kind != P::kUnorm)
                clamp |= static_cast<uint8_t>(1u << i);
        }
    if (dual && (clamp & 1u)) clamp |= 2u; // the second colour clamps with the first
    // sample shading: every sample shaded (PS_ITER_SAMPLES), InterpS at the locations of the sample count
    const uint32_t n = P::target_samples(st);
    const bool ms = n > 1u && (st.rs.flags & abi::kPipeRsMultisample);
    if (ms && (fs->per_sample || st.ms.per_sample(n))) raster |= kGcnFsPerSample;
    const uint8_t samples = ms && fs->interp_sample ? static_cast<uint8_t>(n) : 0u;
    auto same = [&](const GcnPipeShader* v) {
        return v->col_fmt == key && v->rt_count == (fs->mrt_mask ? rt : fs->rt_count) && v->raster == raster &&
               v->clamp_mask == clamp && v->dual_src == dual && v->samples == samples;
    };
    if (same(fs)) return fs;
    if (!fs->variants) return no(d, "fragment shader variant"), nullptr;
    for (GcnPipeShader* v : fs->variants->list)
        if (same(v)) return v;
    S::Module m;
    if (!S::deserialize(fs->variants->wire.data(), fs->variants->wire.size(), m)) return no(d, "fragment shader variant"), nullptr;
    GcnCgOpts o;
    o.col_fmt = key, o.rt_count = fs->mrt_mask ? rt : fs->rt_count, o.raster = raster, o.clamp_mask = clamp;
    o.dual_src = dual, o.samples = samples;
    GcnPipeShader* v = shader_upload(d, m, o);
    if (v && !fs->variants->list.push(v)) {
        pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(v));
        return no(d, "out of memory"), nullptr;
    }
    return v;
}

// Geometry shader with its copy shader
GcnPipeShader* gs_create(GcnDev* d, const S::Module& ir) {
    auto* gi = gpu::make<GcnGsInfo>();
    if (!gi) return no(d, "out of memory"), nullptr;
    gi->in_prim = ir.gs_in, gi->out_prim = ir.gs_out, gi->invocations = ir.gs_invocations;
    bool ok = true;
    for (const S::Io& in : ir.inputs)
        if (!S::prim_input(in.sem)) ok &= gi->in.push({in.sem, in.index});
    for (const S::Io& o : ir.outputs) ok &= gi->out.push(o);
    S::Module cm;
    gs_copy_module(*gi, cm);
    // the GSVS V# stride of a GS lane's vertices takes 14 bits
    const uint64_t ncomp = uint64_t{ir.outputs.size()} * 4u;
    if (ncomp * ir.gs_max_vertices * 4u >= 16384u) {
        gpu::destroy(gi);
        return no(d, "geometry output size", static_cast<uint32_t>(ncomp * ir.gs_max_vertices)), nullptr;
    }
    GcnPipeShader* gs = ok ? shader_upload(d, ir, GcnCgOpts{}) : nullptr;
    if (gs) {
        GcnCgOpts co;
        co.gs_copy_max = ir.gs_max_vertices, co.gs_copy_streams = static_cast<uint8_t>(S::vertex_streams(ir));
        gi->copy = shader_upload(d, cm, co);
    }
    if (!gs || !gi->copy) {
        if (gs) pipe_shader_destroy_hook(&d->base, reinterpret_cast<P::Shader*>(gs));
        gpu::destroy(gi);
        return ok ? nullptr : (no(d, "out of memory"), nullptr);
    }
    gs->gsi = gi;
    return gs;
}

P::Shader* pipe_shader_create_hook(FbDev* self, const S::Module& ir) {
    GcnDev* d = gcn_dev(self);
    if (ir.stage == S::Stage::kGeometry) return reinterpret_cast<P::Shader*>(gs_create(d, ir));
    return reinterpret_cast<P::Shader*>(shader_upload(d, ir, GcnCgOpts{}));
}

void pipe_shader_destroy_hook(FbDev* self, P::Shader* s) {
    if (!s) return;
    GcnDev* d = gcn_dev(self);
    GcnPipeShader* sh = gcn_sh(s);
    if (sh->resident && d->ring_ready) gcn_wait_idle(self);
    code_free(d, sh);
    for (uint32_t i = 0; i < d->pipe_shaders.size(); ++i)
        if (d->pipe_shaders[i] == sh) {
            d->pipe_shaders[i] = d->pipe_shaders.back();
            d->pipe_shaders.pop();
            break;
        }
    if (sh->variants) {
        for (GcnPipeShader* v : sh->variants->list) pipe_shader_destroy_hook(self, reinterpret_cast<P::Shader*>(v));
        for (const GcnLineGs& g : sh->variants->line_gs) pipe_shader_destroy_hook(self, reinterpret_cast<P::Shader*>(g.gs));
        pipe_shader_destroy_hook(self, reinterpret_cast<P::Shader*>(sh->variants->line_fs));
        pipe_shader_destroy_hook(self, reinterpret_cast<P::Shader*>(sh->variants->point_fs));
        gpu::destroy(sh->variants);
    }
    if (sh->so) gpu::destroy(sh->so);
    if (sh->tio) gpu::destroy(sh->tio);
    if (sh->gsi) {
        if (sh->gsi->copy) pipe_shader_destroy_hook(self, reinterpret_cast<P::Shader*>(sh->gsi->copy));
        gpu::destroy(sh->gsi);
    }
    usr::free(sh->code);
    gpu::destroy(sh);
}

uint32_t map_stencil_op(abi::PipeStencilOp op) {
    switch (op) {
        case abi::PipeStencilOp::kZero:     return kGcnStencilZero;
        case abi::PipeStencilOp::kReplace:  return kGcnStencilReplace;
        case abi::PipeStencilOp::kIncrSat:  return kGcnStencilIncrClamp;
        case abi::PipeStencilOp::kDecrSat:  return kGcnStencilDecrClamp;
        case abi::PipeStencilOp::kInvert:   return kGcnStencilInvert;
        case abi::PipeStencilOp::kIncrWrap: return kGcnStencilIncrWrap;
        case abi::PipeStencilOp::kDecrWrap: return kGcnStencilDecrWrap;
        default:                            return kGcnStencilKeep;
    }
}

// Half of a size in pixels as 12.4 fixed point (PA_SU_POINT_SIZE, _MINMAX, PA_SU_LINE_CNTL)
uint32_t half_12p4(float px) {
    const float h = (px < kGcnMaxPointSize ? px : kGcnMaxPointSize) * 8.0f;
    return h > 0.0f ? static_cast<uint32_t>(h + 0.5f) : 0u;
}
// What the draw rasterizes: lines (line primitives, line polygon modes), points, filled polygons
bool tri_prim(abi::PipePrim p) {
    return p >= abi::PipePrim::kTriangles && p != abi::PipePrim::kLinesAdj && p != abi::PipePrim::kLineStripAdj;
}
bool line_raster(const P::State& st, abi::PipePrim p) {
    return (p != abi::PipePrim::kPoints && !tri_prim(p)) ||
           (tri_prim(p) && (st.rs.poly_front == abi::PipePolyMode::kLine || st.rs.poly_back == abi::PipePolyMode::kLine));
}
bool point_raster(const P::State& st, abi::PipePrim p) {
    return p == abi::PipePrim::kPoints ||
           (tri_prim(p) && (st.rs.poly_front == abi::PipePolyMode::kPoint || st.rs.poly_back == abi::PipePolyMode::kPoint));
}

uint32_t map_poly_mode(abi::PipePolyMode m) {
    switch (m) {
        case abi::PipePolyMode::kPoint: return 0u;
        case abi::PipePolyMode::kLine:  return 1u;
        default:                        return 2u;
    }
}

// Multisampled textures (pipe_tex_size) in 2D macro tiles, and render targets on their layers
bool ms_tex_layout(const GcnDev* d, const P::Texture& t, GcnMsLayout& l) {
    const bool t2d = t.target == abi::PipeTexTarget::k2D || t.target == abi::PipeTexTarget::k2DArray ||
                     t.target == abi::PipeTexTarget::k2DMS || t.target == abi::PipeTexTarget::k2DMSArray;
    return t.samples > 1u && t.driver_layout && t2d &&
           gcn_ms_layout(d, t.fmt, t.samples, t.width, t.height, t.depth, l) && l.bytes <= t.mem.size;
}
bool ms_surf_layout(const GcnDev* d, const P::Surface& s, GcnMsLayout& l) {
    return s.samples > 1u && !s.pitch && s.tex_width == s.width && s.tex_height == s.height && s.level == 0u &&
           uint64_t{s.layer} + (s.layers ? s.layers : 1u) <= s.depth &&
           gcn_ms_layout(d, s.fmt, s.samples, s.tex_width, s.tex_height, s.depth, l) && l.bytes <= s.mem.size;
}
// GPU address of the first slice of such a texture or surface at BO offset vram
uint64_t ms_base(const GcnDev* d, uint64_t vram, const GcnMsLayout& l) {
    const uint64_t mc = d->vram_mc_base + vram;
    return mc + l.start(mc);
}

// T# view of a multisampled texture: its colour or depth slices, or the stencil slices of a depth texture with stencil
// (stencil views, or driver_zs and kR8Uint in the driver's blits): first slice, pitch and tile mode index
bool ms_tex_view(const GcnDev* d, const P::Texture& t, MsView& v) {
    GcnMsLayout l;
    const bool stencil = t.stencil || (t.driver_zs && t.fmt == P::PipeFmt::kR8Uint);
    P::Texture z = t;
    if (stencil) z.fmt = t.stencil ? t.fmt : P::PipeFmt::kZ24UnormS8Uint, z.driver_layout = true, z.stencil = false;
    if (!ms_tex_layout(d, z, l)) return false;
    v.mc = ms_base(d, t.mem.vram, l) + (stencil ? l.s_off : 0u);
    v.pitch = l.c.pitch, v.tile = stencil ? l.s.tile_index : l.c.tile_index;
    return true;
}

// Depth in the DB layout: a single-level BO (pipe_zs_size) or a level of a depth texture (pipe_tex_size)
bool db_layout(const P::Surface& s) {
    return s.driver_zs || (!s.pitch && s.tex_width && P::fmt_info(s.fmt).kind == P::kDepth);
}
// The 1D layouts of single-sampled depth
bool zs_surf_layout(const P::Surface& s, GcnZsLayout& l) {
    if (s.samples > 1u) return false;
    if (s.driver_zs) return gcn_zs_layout(s.fmt, s.width, s.height, s.pitch, l);
    if (db_layout(s)) return gcn_zs_level(s.fmt, s.tex_width, s.tex_height, s.levels, s.level, l, s.depth, s.layer);
    return gcn_zs_layout(s.fmt, s.width, s.height, s.pitch, l);
}

// Why the DB cannot render zs (layout l); nullptr when it can. Linear depth surfaces stay with the CPU.
const char* zs_refusal(const GcnDev* d, const P::Surface& zs, GcnZsLayout& l, uint32_t& val) {
    GcnMsLayout ml;
    if (zs.samples > 1u) { // draws and clears (d): l holds the planes, no 1D layout
        if (!d || !ms_surf_layout(d, zs, ml) || !ml.depth) return "multisampled depth target layout";
        l = {}, l.stencil = ml.stencil, l.db_fmt = ml.db_fmt;
        return nullptr;
    }
    if (!zs_surf_layout(zs, l)) return val = pipe_ev(zs.fmt), "depth target format";
    if (!db_layout(zs)) return "depth target layout";
    if (zs.mem.vram & 255u) return "depth target alignment";
    if (l.total > zs.mem.size) return "depth target size";
    return nullptr;
}

// Layers of a depth texture level for the DB: Z and stencil slices each contiguous at the stride DB_DEPTH_SLICE
// gives, which needs the stencil plane at the depth pitch
bool zs_layered_ok(const GcnDev* d, const P::Surface& zs) {
    GcnZsLayout l;
    GcnMsLayout ml;
    if (zs.samples > 1u) return ms_surf_layout(d, zs, ml);
    if (!db_layout(zs) || zs.driver_zs || zs.layers > 2048u || !zs_surf_layout(zs, l)) return false;
    const uint32_t slices = zs.levels > 1u ? gcn_next_pow2(zs.depth) : zs.depth;
    return uint64_t{zs.layer} + zs.layers <= slices && (!l.stencil || l.s_bytes == uint64_t{l.pitch_px} * l.height_px);
}

// What HTILE adds to a depth BO with hiz on: the slack to its base alignment and its bytes
uint64_t hz_room(const GcnDev* d, const GcnZsLayout& l0, uint32_t slices) {
    GcnHtile h;
    return d->hiz && gcn_db_htile(d, l0.pitch_px, l0.height_px, slices, h) ? h.align - 256u + h.bytes : 0u;
}

uint64_t pipe_zs_size_hook(FbDev* self, abi::PipeFmt fmt, uint32_t width, uint32_t height, uint32_t pitch) {
    GcnZsLayout l;
    return gcn_zs_layout(fmt, width, height, pitch, l) ? l.total + hz_room(gcn_dev(self), l, 1u) : 0u;
}

// Holds the vertex pool while a draw is built: idle waits inside it (shader eviction, scratch) keep its allocations

// Colour textures with mip chains: the LINEAR_ALIGNED chain the texture unit addresses from level 0 (POW2_PAD);
// compressed textures, also single levels, tiled (GCN samples them tiled only)
bool col_chain(const P::Texture& t) {
    const ImgFmtDesc f = map_tex_fmt(t.fmt);
    return (t.levels > 1u || P::fmt_info(t.fmt).compressed) && t.samples <= 1u && f.valid && !f.internal && P::fmt_info(t.fmt).kind != P::kDepth &&
           img_type(t);
}
// Texels per element side: 4x4 blocks of compressed formats
// Tiled chains as radeonsi's si_choose_tiling: compressed always; others with tex_2d (the switch keeps them linear)
// but 1D targets, rows of at most 2 and 3D (no THICK modes here)
bool col_tiled(const GcnDev* d, const P::Texture& t) {
    return P::fmt_info(t.fmt).compressed ||
           (d->tex_2d && t.target != abi::PipeTexTarget::k3D && t.target != abi::PipeTexTarget::k1D &&
            t.target != abi::PipeTexTarget::k1DArray && t.height > 2u);
}
// Tiled chains in 2D_TILED_THIN1 for 2D textures and arrays over 16 texels each way, ARRAY_1D_TILED_THIN1
// otherwise; ml: the macro tile layout of 2D levels. A level 0 that degrades to 1D leaves the whole chain 1D,
// without the 2D base alignment.
bool col_tiling(const GcnDev* d, const P::Texture& t, GcnMacroLayout& ml, GcnTex2d& t2) {
    return col_tiled(d, t) && d->tex_2d && t.target != abi::PipeTexTarget::k3D && t.width > 16u &&
           t.height > 16u && gcn_tex_2d(d, P::fmt_info(t.fmt).bytes, ml, t2) &&
           gcn_tex_level0_macro(P::fmt_info(t.fmt).bytes, t.width, t.height, t.depth, false, t.levels, tex_blk(t.fmt),
                                gcn_interleave(d), &t2);
}
// The level and layer of a chain from the texture start (total included); 2D chains start at the first boundary
// of their base alignment in the BO, which pipe_tex_size_hook leaves room for
bool col_level(const GcnDev* d, const P::Texture& t, uint32_t level, uint32_t layer, GcnTexLevel& l,
               GcnMacroLayout* mlp = nullptr) {
    GcnMacroLayout ml;
    GcnTex2d t2;
    const bool two = col_tiling(d, t, ml, t2);
    if (!gcn_tex_level(P::fmt_info(t.fmt).bytes, t.width, t.height, t.depth, t.target == abi::PipeTexTarget::k3D,
                       t.levels, level, layer, l, tex_blk(t.fmt), col_tiled(d, t) ? gcn_interleave(d) : 0u,
                       two ? &t2 : nullptr))
        return false;
    if (mlp) *mlp = ml;
    if (two) {
        const uint64_t mc = d->vram_mc_base + t.mem.vram, a = t2.base_align;
        const uint64_t start = ((mc + a - 1u) & ~(a - 1u)) - mc;
        l.off += start, l.total += start;
    }
    return true;
}
bool col_chain_level(const GcnDev* d, const P::Texture& t, uint32_t level, uint32_t layer, GcnTexLevel& l,
                     GcnMacroLayout* ml) {
    return col_level(d, t, level, layer, l, ml) && l.total <= t.mem.size;
}
// col_chain_level at level 0, layer 0, as draws and dispatches sample chains: looked up by BO offset, laid out on
// a miss. A change of the settings or chip state that the layout depends on drops every entry.
size_t chain_slot(const GcnChainCache& c, uint64_t vram) {
    return static_cast<size_t>(((vram >> 8) * 0x9E3779B97F4A7C15ull) >> 32) & (c.slots.size() - 1u);
}
bool chain_same(const GcnChainEntry& e, const P::Texture& t) {
    return e.size == t.mem.size && e.width == t.width && e.height == t.height && e.depth == t.depth && e.levels == t.levels &&
           e.fmt == static_cast<uint32_t>(t.fmt) && e.target == static_cast<uint32_t>(t.target);
}
bool chain_grow(GcnChainCache& c) {
    gpu::Vec<GcnChainEntry> grown;
    if (!grown.resize(c.slots.size() ? c.slots.size() * 2u : 64u)) return false;
    gpu::Vec<GcnChainEntry> old = static_cast<gpu::Vec<GcnChainEntry>&&>(c.slots);
    c.slots = static_cast<gpu::Vec<GcnChainEntry>&&>(grown);
    for (const GcnChainEntry& e : old) {
        if (e.vram == ~0ull) continue;
        size_t i = chain_slot(c, e.vram);
        while (c.slots[i].vram != ~0ull) i = (i + 1u) & (c.slots.size() - 1u);
        c.slots[i] = e;
    }
    return true;
}
bool col_chain_level0(GcnDev* d, const P::Texture& t, GcnTexLevel& l) {
    GcnChainCache& c = d->chains;
    if (c.mc != d->vram_mc_base || c.addr_config != d->gb_addr_config || c.gen != static_cast<uint32_t>(d->gen) ||
        c.device_id != d->device_id || c.tex_2d != d->tex_2d) {
        for (GcnChainEntry& e : c.slots) e = GcnChainEntry{};
        c.used = 0u, c.mc = d->vram_mc_base, c.addr_config = d->gb_addr_config, c.gen = static_cast<uint32_t>(d->gen);
        c.device_id = d->device_id, c.tex_2d = d->tex_2d;
    }
    if (t.mem.vram == ~0ull || ((c.used + 1u) * 2u > c.slots.size() && !chain_grow(c))) return col_chain_level(d, t, 0u, 0u, l);
    size_t i = chain_slot(c, t.mem.vram);
    while (c.slots[i].vram != ~0ull && c.slots[i].vram != t.mem.vram) i = (i + 1u) & (c.slots.size() - 1u);
    GcnChainEntry& e = c.slots[i];
    if (e.vram == t.mem.vram && chain_same(e, t)) return l = e.l, e.ok;
    if (e.vram == ~0ull) ++c.used;
    e.vram = t.mem.vram, e.size = t.mem.size, e.width = t.width, e.height = t.height, e.depth = t.depth, e.levels = t.levels;
    e.fmt = static_cast<uint32_t>(t.fmt), e.target = static_cast<uint32_t>(t.target);
    e.ok = col_chain_level(d, t, 0u, 0u, e.l);
    return l = e.l, e.ok;
}
// Entries of BOs in [lo, hi) go: backward-shift deletion keeps the probe chains whole
void chain_forget(GcnChainCache& c, uint64_t lo, uint64_t hi) {
    const size_t mask = c.slots.size() - 1u;
    for (size_t i = 0u; i < c.slots.size(); ++i) {
        while (c.slots[i].vram >= lo && c.slots[i].vram < hi && c.slots[i].vram != ~0ull) {
            size_t hole = i, j = i;
            for (;;) {
                j = (j + 1u) & mask;
                if (c.slots[j].vram == ~0ull) break;
                const size_t home = chain_slot(c, c.slots[j].vram);
                if (((j - home) & mask) >= ((j - hole) & mask)) c.slots[hole] = c.slots[j], hole = j;
            }
            c.slots[hole] = GcnChainEntry{};
            --c.used;
        }
    }
}
// Colour surface of a level and layer of such a chain (pitch 0)
bool col_layout(const P::Surface& s) {
    return s.valid() && !s.pitch && s.tex_width && !s.driver_zs && s.samples <= 1u && P::fmt_info(s.fmt).kind != P::kDepth;
}
// The chain texture of a level surface
P::Texture chain_tex(const P::Surface& s) {
    P::Texture t;
    t.mem = s.mem, t.fmt = s.fmt, t.target = s.target, t.width = s.tex_width, t.height = s.tex_height;
    t.depth = s.depth ? s.depth : 1u, t.levels = s.levels, t.driver_layout = true;
    return t;
}
// A level of a tiled chain: its layout at layer 0 (the CB and the texture unit take the layer as a slice index)
bool col_tiled_level(const GcnDev* d, const P::Surface& s, GcnTexLevel& l) {
    return col_layout(s) && col_level(d, chain_tex(s), s.level, 0u, l) && l.total <= s.mem.size &&
           l.tile_index != kGcnTileLinearAligned;
}
// CMASK of a tiled chain's level 0 as ac_compute_cmask (GFX6-8): a nibble per 8x8 tile over the level 0 pitch and
// rows padded to the pipes' cache lines, a slice per layer, after the chain at pipes x 256 bytes. Only chains over
// 512x512 texels (radeonsi's too_small) with elements of at most 8 bytes; bytes: what it adds to the BO.
bool cmask_shape(const GcnDev* d, const P::Texture& t, GcnTexLevel& l0, GcnCmask& c) {
    const uint32_t bpe = P::fmt_info(t.fmt).bytes, n = t.depth ? t.depth : 1u;
    if (!d->fast_clear || P::fmt_info(t.fmt).compressed || bpe > 8u || t.samples > 1u || !col_tiled(d, t) ||
        uint64_t{t.width} * t.height * n <= 512u * 512u || !col_level(d, t, 0u, 0u, l0) ||
        l0.tile_index == kGcnTileLinearAligned)
        return false;
    const uint32_t pc = gcn_pipe_config(d), pipes = pc >= 16u ? 16u : pc >= 8u ? 8u : pc >= 4u ? 4u : 2u;
    const uint32_t clw = pipes >= 8u ? 64u : 32u, clh = pipes == 16u ? 64u : pipes == 2u ? 16u : 32u;
    const uint64_t w = (l0.pitch_px + clw * 8u - 1u) / (clw * 8u) * (clw * 8u);
    const uint64_t h = (l0.height + clh * 8u - 1u) / (clh * 8u) * (clh * 8u);
    c.align = pipes * 256u;
    const uint64_t slice = (w * h / 128u + c.align - 1u) / c.align * c.align;
    c.slice_tile_max = static_cast<uint32_t>(w * h / (128u * 128u)) - 1u;
    c.bytes = slice * n;
    return true;
}
// The CMASK of t's level 0 in its BO; false without one or when the BO has no room for it
bool col_cmask(const GcnDev* d, const P::Texture& t, GcnCmask& c) {
    GcnTexLevel l0;
    if (!cmask_shape(d, t, l0, c)) return false;
    const uint64_t mc = d->vram_mc_base + t.mem.vram, end = mc + l0.total;
    c.off = (end + c.align - 1u) / c.align * c.align - mc;
    return c.off + c.bytes <= t.mem.size;
}
GcnFastClear* fc_find(GcnDev* d, uint64_t vram) {
    for (GcnFastClear& f : d->fc)
        if (f.surf.mem.vram == vram) return &f;
    return nullptr;
}
void fc_drop(GcnDev* d, uint64_t lo, uint64_t hi) {
    for (size_t i = 0u; i < d->fc.size();) {
        if (d->fc[i].surf.mem.vram >= lo && d->fc[i].surf.mem.vram < hi) {
            d->fc[i] = d->fc.back();
            d->fc.pop();
        } else {
            ++i;
        }
    }
}
bool fc_eliminate(GcnDev* d, uint64_t vram);
bool fc_resolve_state(GcnDev* d, const P::State& st);
// Fast-cleared level 0s that t samples (from base_level 0) get their clear colour written first
bool fc_resolve_tex(GcnDev* d, const P::Texture& t, uint32_t level0) {
    return !d->fc.size() || !t.driver_layout || level0 || fc_eliminate(d, t.mem.vram);
}

// HTILE codes (ac_descriptors.h): ZMASK expanded, the full Z range, stencil unknown and expanded
constexpr uint32_t kHtileZUncompressed = 0xFFFC000Fu, kHtileZsUncompressed = 0xFFFFF3FFu;
// Level 0, all layers, of a single-sampled DB layout surface s; slices: those its HTILE covers (pow2-padded in chains)
bool hz_level0(const P::Surface& s, P::Surface& z, uint32_t& slices) {
    if (s.samples > 1u || !db_layout(s)) return false;
    z = s, z.level = 0u, z.layer = 0u, z.layers = s.driver_zs ? 1u : s.depth;
    if (!s.driver_zs) z.width = s.tex_width, z.height = s.tex_height;
    slices = s.driver_zs ? 1u : s.levels > 1u ? gcn_next_pow2(s.depth) : s.depth;
    return z.layers != 0u;
}
// HTILE of level 0 z in its BO: after every level at the HTILE base alignment; false when the BO has no room for it
bool hz_shape(const GcnDev* d, const P::Surface& z, uint32_t slices, GcnHtile& h, uint64_t& off) {
    GcnZsLayout l;
    if (!zs_surf_layout(z, l) || !gcn_db_htile(d, l.pitch_px, l.height_px, slices, h)) return false;
    const uint64_t mc = d->vram_mc_base + z.mem.vram, end = mc + l.total;
    off = (end + h.align - 1u) / h.align * h.align - mc;
    return off + h.bytes <= z.mem.size;
}
GcnHiz* hz_find(GcnDev* d, uint64_t vram) {
    for (GcnHiz& h : d->hz)
        if (h.surf.mem.vram == vram) return &h;
    return nullptr;
}
void hz_drop(GcnDev* d, uint64_t lo, uint64_t hi) {
    for (size_t i = 0u; i < d->hz.size();) {
        if (d->hz[i].surf.mem.vram >= lo && d->hz[i].surf.mem.vram < hi) {
            d->hz[i] = d->hz.back();
            d->hz.pop();
        } else {
            ++i;
        }
    }
}
// The HTILE record of level 0 s; nullptr for other levels and surfaces without one. make: with hiz on, a first
// bind makes it with the HTILE in the uncompressed state (radeonsi's initialisation) unless the caller fills it
GcnHiz* hz_of(GcnDev* d, const P::Surface& s, bool make, bool init) {
    P::Surface z;
    uint32_t slices = 0u;
    if (s.level || !hz_level0(s, z, slices)) return nullptr;
    GcnHiz* h = hz_find(d, s.mem.vram);
    if (h && h->surf.fmt == z.fmt && h->surf.width == z.width && h->surf.height == z.height &&
        h->surf.pitch == z.pitch && h->slices == slices)
        return h;
    if (h) hz_drop(d, s.mem.vram, s.mem.vram + 1u); // another surface in that BO
    GcnHtile ht;
    uint64_t off = 0u;
    if (!make || !d->hiz || !hz_shape(d, z, slices, ht, off) || !d->hz.push(GcnHiz{})) return nullptr;
    if (init && !gcn_emit_dma_fill(d, d->vram_mc_base + z.mem.vram + off,
                           P::fmt_has_stencil(z.fmt) ? kHtileZsUncompressed : kHtileZUncompressed,
                           static_cast<uint32_t>(ht.bytes))) {
        d->hz.pop();
        return nullptr;
    }
    gcn_emit_cache_sync(d, kCoherDbActionEna | kCoherDbDestBaseEna);
    h = &d->hz.back();
    h->surf = z, h->off = off, h->slice = ht.slice, h->slices = slices;
    return h;
}
bool hz_decompress(GcnDev* d, uint64_t vram);
// Level 0s with HTILE that a draw or dispatch samples or stores to as an image get decompressed first
bool hz_resolve_state(GcnDev* d, const P::State& st) {
    if (!d->hz.size() || &st == d->hz_st || &st == d->fce_st || &st == d->meta_st || &st == d->up_st) return true;
    for (const auto& stage : st.tex)
        for (const P::TexBinding& b : stage)
            if (b.tex.mem.size && !b.tex.base_level && !hz_decompress(d, b.tex.mem.vram)) return false;
    for (const P::Image& im : st.img)
        if (im.tex.mem.size && !im.level && !hz_decompress(d, im.tex.mem.vram)) return false;
    return true;
}

// The level and layer as the linear rows they are; unchanged when not a chain, out of its range or tiled
P::Surface col_linear(const GcnDev* d, const P::Surface& s) {
    GcnTexLevel l;
    const uint32_t bpe = P::fmt_info(s.fmt).bytes;
    if (!col_layout(s) || P::fmt_info(s.fmt).compressed || !col_level(d, chain_tex(s), s.level, s.layer, l) ||
        l.total > s.mem.size || l.tile_index != kGcnTileLinearAligned)
        return s;
    P::Surface o = s;
    // layered: the following slices of the level, contiguous at slice_bytes (checked by col_layered_ok)
    o.mem = {s.mem.vram + l.off, l.slice_bytes * (s.layers ? s.layers : 1u)}, o.pitch = l.pitch_px * bpe;
    o.layer_stride = l.slice_bytes;
    o.tex_width = o.tex_height = 0u, o.depth = o.levels = 1u, o.level = o.layer = 0u;
    return o;
}
// The CB takes the layers of a target as slices of SLICE_TILE_MAX (64-pixel units, rows in 8s) one after the
// other: chain levels store them so, linear surfaces when their layer stride is that slice
uint64_t cb_slice_bytes(const P::Surface& s, uint32_t bpp) {
    const uint32_t pitch_px = s.pitch / bpp;
    return uint64_t{pitch_px} * ((s.height + 7u) & ~7u) * bpp;
}
bool col_layered_ok(const GcnDev* d, const P::Surface& s) {
    GcnMsLayout ml;
    if (s.samples > 1u) return ms_surf_layout(d, s, ml);
    if (s.layers <= 1u) return true;
    if (col_layout(s)) {
        const bool is3d = s.target == abi::PipeTexTarget::k3D;
        const uint32_t n = is3d ? (s.depth >> s.level ? s.depth >> s.level : 1u) : s.depth;
        return uint64_t{s.layer} + s.layers <= n && s.layers <= 2048u;
    }
    const P::FmtInfo& fi = P::fmt_info(s.fmt);
    return s.layers <= 2048u && fi.bytes && s.pitch % fi.bytes == 0u && s.layer_stride == cb_slice_bytes(s, fi.bytes);
}

// Colour targets of a draw or clear as linear rows while it runs

// Colour mip chains in the LINEAR_ALIGNED chain; depth textures (1D, 2D, their arrays, cube maps, any levels) take
// the DB layout of every level and layer, as Mesa tiles every depth surface
uint32_t pipe_fmt_caps_hook(FbDev* self, abi::PipeFmt f);
uint64_t pipe_tex_size_hook(FbDev* self, const P::Texture& t) {
    GcnZsLayout l;
    if (t.samples > 1u) {
        GcnMsLayout ml;
        return (pipe_fmt_caps_hook(self, t.fmt) & abi::kFmtCapMultisample) &&
                       gcn_ms_layout(gcn_dev(self), t.fmt, t.samples, t.width, t.height, t.depth, ml)
                   ? ml.bytes : 0u;
    }
    if (col_chain(t)) {
        GcnDev* d = gcn_dev(self);
        GcnMacroLayout ml;
        GcnTex2d t2;
        GcnTexLevel cl;
        if (!col_level(d, t, 0u, 0u, cl)) return 0u;
        // the chain, and the slack to its base alignment from a 256-byte aligned BO start; CMASK after it
        GcnCmask cm;
        GcnTexLevel l0;
        const uint64_t cmask = cmask_shape(d, t, l0, cm) ? cm.align - 256u + cm.bytes : 0u;
        return cl.total - cl.off + (col_tiling(d, t, ml, t2) ? t2.base_align - 256u : 0u) + cmask;
    }
    if (P::fmt_info(t.fmt).kind != P::kDepth || t.samples > 1u || t.target == abi::PipeTexTarget::k3D ||
        !(img_type(t) || t.target == abi::PipeTexTarget::kRect))
        return 0u;
    if (!gcn_zs_level(t.fmt, t.width, t.height, t.levels, 0u, l, t.depth)) return 0u;
    return l.total + hz_room(gcn_dev(self), l, t.levels > 1u ? gcn_next_pow2(t.depth) : t.depth);
}

// Format capabilities from the maps draws use; blending as radeonsi offers it (colour targets but integer ones);
// multisampled targets on CIK / VI of the formats the texture unit also fetches
uint32_t pipe_fmt_caps_hook(FbDev* self, abi::PipeFmt f) {
    if (f == P::PipeFmt::kNone || f >= P::PipeFmt::kCount) return 0u;
    const P::FmtInfo& fi = P::fmt_info(f);
    uint32_t c = 0u;
    if (map_vtx_fmt(f).valid) c |= abi::kFmtCapVertex;
    if (map_img_fmt(f).valid) c |= abi::kFmtCapTexBuffer;
    const ImgFmtDesc tf = map_tex_fmt(f);
    if (tf.valid && !tf.internal && !P::fmt_is_integer(f)) c |= abi::kFmtCapFilter;
    const CbFmtDesc cf = map_cb_fmt(f);
    GcnZsLayout l;
    if (fi.kind == P::kDepth ? gcn_zs_layout(f, 8u, 8u, 8u * fi.bytes, l) : cf.valid && !cf.internal)
        c |= abi::kFmtCapRender;
    if (fi.kind != P::kDepth && cf.valid && !cf.internal && !P::fmt_is_integer(f)) c |= abi::kFmtCapBlend;
    GcnMsLayout ml;
    if ((c & abi::kFmtCapRender) && tf.valid && !tf.internal && gcn_dev(self)->msaa_caps &&
        gcn_ms_layout(gcn_dev(self), f, 2u, 8u, 8u, 1u, ml))
        c |= abi::kFmtCapMultisample;
    if (f == P::PipeFmt::kS8Uint) c |= abi::kFmtCapTexture; // stencil views: the STENCIL_8 plane as R8_UINT
    if (P::fmt_texture_by_caps(f) && tf.valid && !tf.internal) c |= abi::kFmtCapTexture;
    return c;
}

// Textures a stage samples: targets, formats and layouts the T# describes

} // namespace fb::gcn::pipe_priv
