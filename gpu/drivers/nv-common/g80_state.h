// G80-family state encodings shared by the Tesla and Fermi pipe backends: TIC formats, TSC, blend, vertex formats
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Tesla and Fermi share the texture header and sampler layouts (Mesa nv50/g80_texture.xml.h, nv50_sampler_state_create),
// the G80 surface and zeta formats and the OpenGL-style blend enums.

#pragma once

#include "abi/drm.h"
#include "core/pipe.h"
#include "core/util/sw_fmt.h"
#include <stdint.h>

namespace fb::nv::g80 {

namespace P = gpu::pipe;
using abi::PipeFmt;

constexpr uint32_t fu(float f) { return __builtin_bit_cast(uint32_t, f); }

// TIC component sizes, R data type, native swizzle sources, RT format and zeta format per texture PipeFmt
struct TexFmt {
    uint8_t size, type, src[4], rt, zeta;
};
// G80_TIC_TYPE and G80_TIC_SOURCE values (Mesa g80_texture.xml.h)
inline constexpr uint8_t kS = 1, kU = 2, kSi = 3, kUi = 4, kF = 7;
inline constexpr uint8_t kOneInt = 6, kOneFloat = 7;
inline constexpr TexFmt kTexFmt[] = {
    {},
    {0x08, kU, {4, 3, 2, 5}, 0xcf, 0}, // B8G8R8A8
    {0x08, kU, {2, 3, 4, 5}, 0xd5, 0}, // R8G8B8A8
    {0x15, kU, {4, 3, 2, 7}, 0xe8, 0}, // B5G6R5
    {0x12, kU, {4, 3, 2, 5}, 0, 0},    // B4G4R4A4 (texture only)
    {0x14, kU, {4, 3, 2, 5}, 0xe9, 0}, // B5G5R5A1
    {0x1d, kU, {2, 0, 0, 7}, 0xf3, 0}, // R8
    {0x18, kU, {2, 3, 0, 7}, 0xea, 0}, // R8G8
    {0x03, kF, {2, 3, 4, 5}, 0xca, 0}, // R16G16B16A16F
    {0x01, kF, {2, 3, 4, 5}, 0xc0, 0}, // R32G32B32A32F
    {0x0f, kF, {2, 0, 0, 7}, 0xe5, 0}, // R32F
    {0x1b, kF, {2, 0, 0, 7}, 0xf2, 0}, // R16F
    {0x09, kU, {2, 3, 4, 5}, 0xd1, 0}, // R10G10B10A2
    {0x3a, kU, {2, 2, 2, 7}, 0, 0x13}, // Z16
    {0x2b, kU, {2, 2, 2, 7}, 0, 0x16}, // Z24S8 (S8Z24 sizes)
    {0x2f, kF, {2, 2, 2, 7}, 0, 0x0a}, // Z32F
    {0x24, kU, {2, 3, 4, 5}, 0, 0},    // BC1
    {0x25, kU, {2, 3, 4, 5}, 0, 0},    // BC2
    {0x26, kU, {2, 3, 4, 5}, 0, 0},    // BC3
    {0x04, kF, {2, 3, 0, 7}, 0, 0},    // R32G32F (texture only)
    {},                                // R32G32B32F (vertex only)
    {0x0c, kF, {2, 3, 0, 7}, 0, 0},    // R16G16F (texture only)
    {0x08, kS, {2, 3, 4, 5}, 0, 0},    // R8G8B8A8 snorm (texture only)
    {0x08, kUi, {2, 3, 4, 5}, 0, 0},   // R8G8B8A8 uint
    {0x08, kSi, {2, 3, 4, 5}, 0, 0},   // R8G8B8A8 sint
    {0x0c, kU, {2, 3, 0, 7}, 0, 0},    // R16G16 (texture only)
    {0x0c, kS, {2, 3, 0, 7}, 0, 0},    // R16G16 snorm (texture only)
    {0x03, kU, {2, 3, 4, 5}, 0, 0},    // R16G16B16A16 (texture only)
    {0x03, kS, {2, 3, 4, 5}, 0, 0},    // R16G16B16A16 snorm (texture only)
};

// Formats after the table (Mesa nv50_formats.c sampler formats): integer, snorm, sRGB, packed float, RGTC, R16
inline const TexFmt& tex_fmt(PipeFmt f) {
    static constexpr TexFmt kNoFmt{};
    const uint32_t i = static_cast<uint32_t>(f);
    if (i < sizeof(kTexFmt) / sizeof(kTexFmt[0])) return kTexFmt[P::fmt_is_texture(f) ? i : 0];
    switch (f) {
    case PipeFmt::kR16G16Sint: { static constexpr TexFmt t{0x0c, kSi, {2, 3, 0, kOneInt}, 0, 0}; return t; }
    case PipeFmt::kR16G16B16A16Sint: { static constexpr TexFmt t{0x03, kSi, {2, 3, 4, 5}, 0, 0}; return t; }
    case PipeFmt::kR32Uint: { static constexpr TexFmt t{0x0f, kUi, {2, 0, 0, kOneInt}, 0, 0}; return t; }
    case PipeFmt::kR32G32Uint: { static constexpr TexFmt t{0x04, kUi, {2, 3, 0, kOneInt}, 0, 0}; return t; }
    case PipeFmt::kR32G32B32A32Uint: { static constexpr TexFmt t{0x01, kUi, {2, 3, 4, 5}, 0, 0}; return t; }
    case PipeFmt::kR32Sint: { static constexpr TexFmt t{0x0f, kSi, {2, 0, 0, kOneInt}, 0, 0}; return t; }
    case PipeFmt::kR32G32Sint: { static constexpr TexFmt t{0x04, kSi, {2, 3, 0, kOneInt}, 0, 0}; return t; }
    case PipeFmt::kR32G32B32A32Sint: { static constexpr TexFmt t{0x01, kSi, {2, 3, 4, 5}, 0, 0}; return t; }
    case PipeFmt::kR8Snorm: { static constexpr TexFmt t{0x1d, kS, {2, 0, 0, 7}, 0, 0}; return t; }
    case PipeFmt::kR8G8Snorm: { static constexpr TexFmt t{0x18, kS, {2, 3, 0, 7}, 0, 0}; return t; }
    case PipeFmt::kR8Uint: { static constexpr TexFmt t{0x1d, kUi, {2, 0, 0, kOneInt}, 0, 0}; return t; }
    case PipeFmt::kR8Sint: { static constexpr TexFmt t{0x1d, kSi, {2, 0, 0, kOneInt}, 0, 0}; return t; }
    case PipeFmt::kR8G8Uint: { static constexpr TexFmt t{0x18, kUi, {2, 3, 0, kOneInt}, 0, 0}; return t; }
    case PipeFmt::kR8G8Sint: { static constexpr TexFmt t{0x18, kSi, {2, 3, 0, kOneInt}, 0, 0}; return t; }
    case PipeFmt::kR16Uint: { static constexpr TexFmt t{0x1b, kUi, {2, 0, 0, kOneInt}, 0, 0}; return t; }
    case PipeFmt::kR16Sint: { static constexpr TexFmt t{0x1b, kSi, {2, 0, 0, kOneInt}, 0, 0}; return t; }
    case PipeFmt::kR16G16Uint: { static constexpr TexFmt t{0x0c, kUi, {2, 3, 0, kOneInt}, 0, 0}; return t; }
    case PipeFmt::kR16G16B16A16Uint: { static constexpr TexFmt t{0x03, kUi, {2, 3, 4, 5}, 0, 0}; return t; }
    case PipeFmt::kR8G8B8A8Srgb:
    case PipeFmt::kBc1Srgb:
    case PipeFmt::kBc2Srgb:
    case PipeFmt::kBc3Srgb: { // the unorm layouts with TIC SRGB_CONVERSION (tic2_srgb)
        constexpr PipeFmt kBase[] = {PipeFmt::kR8G8B8A8Unorm, PipeFmt::kBc1Unorm, PipeFmt::kBc2Unorm, PipeFmt::kBc3Unorm};
        const uint32_t k = f == PipeFmt::kR8G8B8A8Srgb ? 0 : 1 + (i - static_cast<uint32_t>(PipeFmt::kBc1Srgb));
        return kTexFmt[static_cast<uint32_t>(kBase[k])];
    }
    case PipeFmt::kB8G8R8A8Srgb: return kTexFmt[static_cast<uint32_t>(PipeFmt::kB8G8R8A8Unorm)];
    case PipeFmt::kZ32FloatS8X24Uint: { static constexpr TexFmt t{0x30, kF, {2, 2, 2, 7}, 0, 0x19}; return t; }
    case PipeFmt::kR11G11B10Float: { static constexpr TexFmt t{0x21, kF, {2, 3, 4, 7}, 0xe0, 0}; return t; }
    case PipeFmt::kR9G9B9E5Float: { static constexpr TexFmt t{0x20, kF, {2, 3, 4, 7}, 0, 0}; return t; }
    case PipeFmt::kR10G10B10A2Uint: { static constexpr TexFmt t{0x09, kUi, {2, 3, 4, 5}, 0, 0}; return t; }
    case PipeFmt::kBc4Unorm: { static constexpr TexFmt t{0x27, kU, {2, 0, 0, 7}, 0, 0}; return t; }
    case PipeFmt::kBc4Snorm: { static constexpr TexFmt t{0x27, kS, {2, 0, 0, 7}, 0, 0}; return t; }
    case PipeFmt::kBc5Unorm: { static constexpr TexFmt t{0x28, kU, {2, 3, 0, 7}, 0, 0}; return t; }
    case PipeFmt::kBc5Snorm: { static constexpr TexFmt t{0x28, kS, {2, 3, 0, 7}, 0, 0}; return t; }
    case PipeFmt::kR16Unorm: { static constexpr TexFmt t{0x1b, kU, {2, 0, 0, 7}, 0, 0}; return t; }
    case PipeFmt::kR16Snorm: { static constexpr TexFmt t{0x1b, kS, {2, 0, 0, 7}, 0, 0}; return t; }
    default: return kNoFmt;
    }
}

// Colour target formats beyond the sampled ones (Mesa nv50_formats.c render targets): sRGB, snorm, 16-bit
// normalized, two-component float and integer surfaces
inline uint8_t rt_fmt(PipeFmt f) {
    switch (f) {
    case PipeFmt::kR8G8B8A8Srgb: return 0xd6;
    case PipeFmt::kB8G8R8A8Srgb: return 0xd0;
    case PipeFmt::kR8G8B8A8Snorm: return 0xd7;
    case PipeFmt::kR8G8Snorm: return 0xeb;
    case PipeFmt::kR8Snorm: return 0xf4;
    case PipeFmt::kR16Unorm: return 0xee;
    case PipeFmt::kR16Snorm: return 0xef;
    case PipeFmt::kR16G16Unorm: return 0xda;
    case PipeFmt::kR16G16Snorm: return 0xdb;
    case PipeFmt::kR16G16B16A16Unorm: return 0xc6;
    case PipeFmt::kR16G16B16A16Snorm: return 0xc7;
    case PipeFmt::kR16G16Float: return 0xde;
    case PipeFmt::kR32G32Float: return 0xcb;
    case PipeFmt::kR8Uint: return 0xf6;
    case PipeFmt::kR8Sint: return 0xf5;
    case PipeFmt::kR8G8Uint: return 0xed;
    case PipeFmt::kR8G8Sint: return 0xec;
    case PipeFmt::kR8G8B8A8Uint: return 0xd9;
    case PipeFmt::kR8G8B8A8Sint: return 0xd8;
    case PipeFmt::kR16Uint: return 0xf1;
    case PipeFmt::kR16Sint: return 0xf0;
    case PipeFmt::kR16G16Uint: return 0xdd;
    case PipeFmt::kR16G16Sint: return 0xdc;
    case PipeFmt::kR16G16B16A16Uint: return 0xc9;
    case PipeFmt::kR16G16B16A16Sint: return 0xc8;
    case PipeFmt::kR32Uint: return 0xe4;
    case PipeFmt::kR32Sint: return 0xe3;
    case PipeFmt::kR32G32Uint: return 0xcd;
    case PipeFmt::kR32G32Sint: return 0xcc;
    case PipeFmt::kR32G32B32A32Uint: return 0xc2;
    case PipeFmt::kR32G32B32A32Sint: return 0xc1;
    case PipeFmt::kR10G10B10A2Uint: return 0xd2;
    default: return tex_fmt(f).rt;
    }
}

// TIC word 2 SRGB_CONVERSION (Mesa G80_TIC_2_SRGB_CONVERSION); the TSC sets its SRGB_CONVERSION bit always.
inline uint32_t tic2_srgb(PipeFmt f) { return P::fmt_info(f).srgb ? 0x400u : 0u; }

// Driver views (swizzle[0]): the stencil of a depth format as UINT in every component (Mesa X24S8_UINT,
// X32_S8X24_UINT: G8R24 and R32_B24G8 sizes reading G)
inline constexpr uint8_t kSwzStencil = 0x80;

// TIC word 0: format, component types (depth formats read as FLOAT) and the texture swizzle.
inline uint32_t tic_format(const P::Texture& t) {
    if (t.swizzle[0] == kSwzStencil)
        return (t.fmt == PipeFmt::kZ32FloatS8X24Uint ? 0x05u : 0x0du) | uint32_t{kUi} * (1u << 6 | 1u << 9 | 1u << 12 | 1u << 15) |
               3u * (1u << 18 | 1u << 21 | 1u << 24 | 1u << 27);
    if (t.stencil) { // kS8Uint view: G (the stencil) in R, through the view swizzle
        constexpr uint8_t src[4] = {3, 0, 0, kOneInt};
        uint32_t w = (t.fmt == PipeFmt::kZ32FloatS8X24Uint ? 0x05u : 0x0du) | uint32_t{kUi} * (1u << 6 | 1u << 9 | 1u << 12 | 1u << 15);
        for (uint32_t k = 0; k < 4; ++k) {
            const uint8_t s = t.swizzle[k];
            w |= uint32_t{s <= abi::kPipeSwzA ? src[s] : s == abi::kPipeSwz0 ? 0u : kOneInt} << (18 + 3 * k);
        }
        return w;
    }
    const TexFmt& f = tex_fmt(t.fmt);
    const uint32_t tg = f.zeta ? 4u : f.type;
    uint32_t w = f.size | uint32_t{f.type} << 6 | tg << 9 | tg << 12 | tg << 15;
    const uint32_t one = f.type == kSi || f.type == kUi ? kOneInt : kOneFloat;
    for (uint32_t k = 0; k < 4; ++k) {
        const uint8_t s = t.swizzle[k];
        const uint32_t src = s <= abi::kPipeSwzA ? f.src[s] : s == abi::kPipeSwz0 ? 0u : one;
        w |= src << (18 + 3 * k);
    }
    return w;
}

// Vertex attribute FORMAT size code and TYPE (UNORM 2, SNORM 1, UINT 4, SINT 3, FLOAT 7, USCALED 5, SSCALED 6).
inline bool vtx_code(PipeFmt f, uint32_t& size, uint32_t& type, bool& bgra) {
    if (!P::fmt_is_vertex(f)) return false;
    const P::FmtInfo& i = P::fmt_info(f);
    bgra = i.bgra;
    if (f == PipeFmt::kR10G10B10A2Unorm) return size = 0x30, type = 2, true;
    if (f == PipeFmt::kR11G11B10Float) return size = 0x31, type = 7, true; // Mesa nv50 ATTRIB_FORMAT_11_11_10 FLOAT
    constexpr uint32_t kSize[3][4] = {{0x1d, 0x18, 0x13, 0x0a}, {0x1b, 0x0f, 0x05, 0x03}, {0x12, 0x04, 0x02, 0x01}};
    if (!i.comps || i.comps > 4) return false;
    const uint32_t cb = i.bytes / i.comps;
    const uint32_t row = cb == 1 ? 0 : cb == 2 ? 1 : cb == 4 ? 2 : 3;
    constexpr uint32_t kType[] = {2, 1, 4, 3, 7, 5, 6}; // kUnorm.. kSscaled
    if (row > 2 || i.kind >= sizeof(kType) / sizeof(kType[0])) return false;
    size = kSize[row][i.comps - 1], type = kType[i.kind];
    return true;
}

inline uint32_t lod_fixed(float f, float lo_, float hi_, uint32_t mask) {
    if (!(f >= lo_)) f = lo_;
    if (f > hi_) f = hi_;
    return static_cast<uint32_t>(static_cast<int32_t>(f * 256.0f)) & mask;
}

// The TSC border colour bypasses the TIC swizzle, so it is swizzled here by the view it samples with (Mesa
// PIPE_QUIRK_TEXTURE_BORDER_COLOR_SWIZZLE_NV50)
inline void make_tsc(const P::Sampler& s, const P::Texture& t, uint32_t* w) {
    // repeat, mirrored repeat, clamp to edge, border, mirror once clamp to edge, CLAMP_OGL (G80_TSC_WRAP_*)
    constexpr uint32_t kWrap[] = {0, 1, 2, 3, 5, 4};
    auto wrap = [&](abi::PipeWrap m) { return kWrap[static_cast<uint32_t>(m) < 6 ? static_cast<uint32_t>(m) : 0]; };
    w[0] = 0x00026000 | wrap(s.wrap[0]) | wrap(s.wrap[1]) << 3 | wrap(s.wrap[2]) << 6;
    w[1] = (s.mag == abi::PipeFilter::kLinear ? 2u : 1u) | (s.min == abi::PipeFilter::kLinear ? 0x20u : 0x10u) |
           (s.mip == abi::PipeMipFilter::kLinear ? 0xc0u : s.mip == abi::PipeMipFilter::kNearest ? 0x80u : 0x40u);
    const uint32_t an = s.max_aniso;
    if (an >= 16) w[0] |= 7u << 20;
    else if (an >= 12) w[0] |= 6u << 20;
    else {
        w[0] |= (an >> 1) << 20;
        if (an >= 4) w[1] |= 6u << 26;
        else if (an >= 2) w[1] |= 4u << 26;
    }
    if (s.compare != abi::kPipeNone) w[0] |= 1u << 9 | (s.compare & 7) << 10;
    w[1] |= lod_fixed(s.lod_bias, -16.0f, 15.0f, 0x1fff) << 12;
    w[2] = lod_fixed(s.max_lod, 0.0f, 15.0f, 0xfff) << 12 | lod_fixed(s.min_lod, 0.0f, 15.0f, 0xfff);
    const uint8_t type = tex_fmt(t.fmt).type;
    const uint32_t one = type == kSi || type == kUi ? 1u : fu(1.0f);
    uint32_t b[4];
    float c[4];
    // shadow samplers compare the border depth in R (Mesa swizzles it by the user swizzle only, not the depth mode)
    const bool raw = s.compare != abi::kPipeNone;
    for (uint32_t k = 0; k < 4; ++k) {
        const uint8_t sel = raw ? static_cast<uint8_t>(abi::kPipeSwzR + k) : t.swizzle[k];
        b[k] = sel <= abi::kPipeSwzA ? fu(s.border[sel]) : sel == abi::kPipeSwz1 ? one : 0u;
        c[k] = sel <= abi::kPipeSwzA ? s.border[sel] : sel == abi::kPipeSwz1 ? 1.0f : 0.0f;
    }
    // sRGB-encoded border colour for sRGB textures in 2 31:24, 3 19:12 and 27:20 (Mesa nv50_sampler_state_create)
    w[2] |= gpu::sw::srgb_encode8(c[0]) << 24;
    w[3] = gpu::sw::srgb_encode8(c[1]) << 12 | gpu::sw::srgb_encode8(c[2]) << 20;
    for (uint32_t k = 0; k < 4; ++k) w[4 + k] = b[k];
}

inline uint32_t blend_fac(abi::PipeBlendFactor f, bool alpha) {
    using F = abi::PipeBlendFactor;
    switch (f) {
    case F::kZero: return 0x4000;
    case F::kOne: return 0x4001;
    case F::kSrcColor: return alpha ? 0x4302 : 0x4300;
    case F::kOneMinusSrcColor: return alpha ? 0x4303 : 0x4301;
    case F::kSrcAlpha: return 0x4302;
    case F::kOneMinusSrcAlpha: return 0x4303;
    case F::kDstAlpha: return 0x4304;
    case F::kOneMinusDstAlpha: return 0x4305;
    case F::kDstColor: return alpha ? 0x4304 : 0x4306;
    case F::kOneMinusDstColor: return alpha ? 0x4305 : 0x4307;
    case F::kSrcAlphaSaturate: return alpha ? 0x4001 : 0x4308; // GL: (1, 1, 1, 1) for alpha
    case F::kConstColor: return alpha ? 0xc003 : 0xc001;
    case F::kOneMinusConstColor: return alpha ? 0xc004 : 0xc002;
    case F::kConstAlpha: return 0xc003;
    case F::kOneMinusConstAlpha: return 0xc004;
    case F::kSrc1Color: return alpha ? 0xc902 : 0xc900;
    case F::kOneMinusSrc1Color: return alpha ? 0xc903 : 0xc901;
    case F::kSrc1Alpha: return 0xc902;
    case F::kOneMinusSrc1Alpha: return 0xc903;
    }
    return 0x4001;
}

inline uint32_t blend_eq(abi::PipeBlendEq e) {
    constexpr uint32_t kEq[] = {0x8006, 0x800a, 0x800b, 0x8007, 0x8008};
    const uint32_t i = static_cast<uint32_t>(e);
    return kEq[i < 5 ? i : 0];
}

inline uint32_t color_mask(uint8_t m) {
    return ((m & 1) ? 0x0001u : 0u) | ((m & 2) ? 0x0010u : 0u) | ((m & 4) ? 0x0100u : 0u) | ((m & 8) ? 0x1000u : 0u);
}

// Driver constants c[0] shared by the G80 and SM20 code generators: render target size and reciprocals,
// FragCoord.y and PointCoord.t transforms.
inline void aux_words(uint32_t flags, uint32_t coord_row, uint32_t fb_w, uint32_t fb_h, uint32_t* w) {
    const float W = static_cast<float>(fb_w), H = static_cast<float>(fb_h);
    const gpu::pipe::CoordRows fc = gpu::pipe::coord_rows(flags, coord_row, fb_h);
    const bool pc_ll = flags & abi::kPipeRsPointSpriteLowerLeft;
    w[0] = fu(W), w[1] = fu(H), w[2] = fu(1.0f / W), w[3] = fu(1.0f / H);
    w[4] = fu(fc.scale), w[5] = fu(fc.offset);
    w[6] = fu(pc_ll ? -1.0f : 1.0f), w[7] = fu(pc_ll ? 1.0f : 0.0f);
}

// 2D engine blit step (source pixels per destination pixel) in signed 32.32 fixed point, by 32-bit long
// division (dst <= 16384), negated for a mirrored axis (Mesa nv50_blit_eng2d).
inline uint64_t step_32_32(uint32_t src, uint32_t dst, bool mirror) {
    const uint32_t r = src % dst, h = (r << 16) / dst, r2 = (r << 16) % dst;
    const uint64_t v = uint64_t{src / dst} << 32 | (h << 16 | (r2 << 16) / dst);
    return mirror ? 0 - v : v;
}

// Destination pixels [d0, d0 + n) of a 2D engine blit axis: pixel d0 + i samples source o + step * i (32.32).
struct BlitSpan {
    uint32_t d0, n;
    int64_t o, step;
};

// 2D engine positions address texel centres (centre origin): pixel i reads o + step * i, rounded or filtered around it.
// GL samples at destination pixel centres, so the origin moves by half a step less half a texel (verified on G86;
// Mesa nv50/nvc0 send scaled blits to the 3D engine). Upscales from texel 0 start in [-0.5, 0): a span of their own.
// Nearest: GL samples texel floor(s), s lies on a texel edge for some pixels (16 to 90: s = 4.0 at the 23rd), and the
// engine takes the lower texel there (G86). GL positions are multiples of 1 / (2 dn): a quarter of that moves ties up.
inline uint32_t blit_axis(uint32_t d0, uint32_t dn, uint32_t s0, uint32_t sn, bool mirror, bool nearest, BlitSpan out[2]) {
    const auto step = static_cast<int64_t>(step_32_32(sn, dn, mirror));
    constexpr int64_t kHalf = int64_t{1} << 31;
    const int64_t tie = nearest && sn != dn ? (int64_t{1} << 30) / dn : 0;
    const int64_t o = (mirror ? (int64_t{s0 + sn - 1} << 32) + kHalf : (int64_t{s0} << 32) - kHalf) + step / 2 + tie;
    // pixels at negative positions, a prefix (a suffix when mirrored); only upscales (|step| < 1) start in [-0.5, 0)
    const int64_t low = mirror ? o + step * int64_t{dn - 1} : o;
    uint32_t k = 0;
    if (low < 0) {
        const auto neg = static_cast<uint32_t>(-low), st = static_cast<uint32_t>(mirror ? -step : step);
        k = neg / st + (neg % st != 0);
        if (k > dn) k = dn;
    }
    uint32_t n = 0;
    if (!mirror && k) out[n++] = {d0, k, int64_t{s0} << 32, 0};
    if (k < dn) out[n++] = {mirror ? d0 : d0 + k, dn - k, mirror ? o : o + step * k, step};
    if (mirror && k) out[n++] = {d0 + dn - k, k, int64_t{s0} << 32, 0};
    return n;
}

// Formats the 2D engine copies only unconverted (NV50_ENG2D_NOCONVERT_FORMATS).
inline bool noconv_2d(uint32_t f) { return f == 0xe5 || f == 0xee || f == 0xef || f == 0xf2 || f == 0xf3 || f == 0xf4 || f == 0xf7; }
// Surface formats of the G80 2D engine (Mesa NV50_ENG2D_SUPPORTED_FORMATS); others are a DATA_ERROR on DST_FORMAT
inline bool surf_2d(uint32_t f) { return f >= 0xc0 && (0xff0843e080608409ull >> (f - 0xc0) & 1); }

} // namespace fb::nv::g80
