// VIA Chrome9 HD (VX900): Full 3D pipeline (MRT, Cube/3D/Mip/Aniso/Border/X8Z24/R32F, HW TCL, Queries)
// Ported from René Rebe's Linux DRM Chrome9 driver (chrome9_engine.c, chrome9_query.c).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/via-chrome9/chrome9_internal.h"

namespace fb::chrome9 {

namespace {

uint32_t f2u(float f) {
    uint32_t u = 0;
    __builtin_memcpy(&u, &f, 4u);
    return u;
}

uint32_t clamp_u8(float v) {
    if (v <= 0.0f) return 0u;
    if (v >= 1.0f) return 255u;
    return static_cast<uint32_t>(v * 255.0f + 0.5f);
}

uint32_t clamp_u10(float v) {
    if (v <= 0.0f) return 0u;
    if (v >= 1.0f) return 0x400u;
    return static_cast<uint32_t>(v * 1024.0f + 0.5f);
}

uint32_t ilog2_u32(uint32_t v) {
    uint32_t r = 0u;
    while (v > 1u) { v >>= 1; ++r; }
    return r;
}

bool is_pow2(uint32_t v) {
    return v != 0u && (v & (v - 1u)) == 0u;
}

uint32_t popcount32(uint32_t v) {
    uint32_t c = 0u;
    while (v) { v &= v - 1u; ++c; }
    return c;
}

uint32_t encode_compare(abi::PipeCompare c) {
    switch (c) {
        case abi::PipeCompare::kNever:        return 0u;
        case abi::PipeCompare::kLess:         return 1u;
        case abi::PipeCompare::kEqual:        return 2u;
        case abi::PipeCompare::kLessEqual:    return 3u;
        case abi::PipeCompare::kGreater:      return 4u;
        case abi::PipeCompare::kNotEqual:     return 5u;
        case abi::PipeCompare::kGreaterEqual: return 6u;
        case abi::PipeCompare::kAlways:       return 7u;
        default:                              return 7u;
    }
}

uint32_t encode_stencil_op(abi::PipeStencilOp op) {
    switch (op) {
        case abi::PipeStencilOp::kKeep:     return 0u;
        case abi::PipeStencilOp::kZero:     return 1u;
        case abi::PipeStencilOp::kReplace:  return 2u;
        case abi::PipeStencilOp::kIncrSat:  return 3u;
        case abi::PipeStencilOp::kDecrSat:  return 4u;
        case abi::PipeStencilOp::kInvert:   return 5u;
        case abi::PipeStencilOp::kIncrWrap: return 6u;
        case abi::PipeStencilOp::kDecrWrap: return 7u;
        default:                            return 0u;
    }
}

uint32_t blend_factor_code(abi::PipeBlendFactor f, bool alpha) {
    switch (f) {
        case abi::PipeBlendFactor::kZero:                 return alpha ? 0x09u : 0x05u;
        case abi::PipeBlendFactor::kOne:                  return alpha ? 0x19u : 0x15u;
        case abi::PipeBlendFactor::kSrcAlpha:             return alpha ? 0x01u : 0x02u;
        case abi::PipeBlendFactor::kOneMinusSrcAlpha:     return alpha ? 0x11u : 0x12u;
        case abi::PipeBlendFactor::kSrcColor:             return alpha ? 0x01u : 0x00u;
        case abi::PipeBlendFactor::kOneMinusSrcColor:     return alpha ? 0x11u : 0x10u;
        case abi::PipeBlendFactor::kDstAlpha:             return alpha ? 0x02u : 0x03u;
        case abi::PipeBlendFactor::kOneMinusDstAlpha:     return alpha ? 0x12u : 0x13u;
        case abi::PipeBlendFactor::kDstColor:             return alpha ? 0x02u : 0x01u;
        case abi::PipeBlendFactor::kOneMinusDstColor:     return alpha ? 0x12u : 0x11u;
        case abi::PipeBlendFactor::kSrcAlphaSaturate:     return alpha ? 0x19u : 0x08u;
        case abi::PipeBlendFactor::kConstColor:
        case abi::PipeBlendFactor::kConstAlpha:           return alpha ? 0x09u : 0x05u;
        case abi::PipeBlendFactor::kOneMinusConstColor:
        case abi::PipeBlendFactor::kOneMinusConstAlpha:   return alpha ? 0x19u : 0x15u;
        default:                                          return alpha ? 0x19u : 0x15u;
    }
}

void lower_blend_lane(abi::PipeBlendEq eq, abi::PipeBlendFactor sf, abi::PipeBlendFactor df,
                      bool alpha, uint32_t& a, uint32_t& b, abi::PipeBlendFactor out_f[2]) {
    uint32_t src = alpha ? 1u : 0u;
    uint32_t dst = alpha ? 2u : 1u;
    uint32_t op = 0u;
    if (eq == abi::PipeBlendEq::kSubtract) {
        op = 1u;
    } else if (eq == abi::PipeBlendEq::kReverseSubtract) {
        op = 1u;
        const uint32_t ts = src; src = dst; dst = ts;
        const auto tf = sf; sf = df; df = tf;
    } else if (eq == abi::PipeBlendEq::kMin || eq == abi::PipeBlendEq::kMax) {
        op = (eq == abi::PipeBlendEq::kMin) ? 3u : 2u;
        const uint32_t ts = src; src = dst; dst = ts;
        sf = abi::PipeBlendFactor::kOne;
        df = abi::PipeBlendFactor::kOne;
    }
    a = (src << 10) | (blend_factor_code(sf, alpha) << 4);
    b = (op << 14) | (dst << 8) | (blend_factor_code(df, alpha) << 2);
    out_f[0] = sf;
    out_f[1] = df;
}

uint32_t blend_const_lane(abi::PipeBlendFactor f, const uint32_t c10[4], uint32_t c) {
    switch (f) {
        case abi::PipeBlendFactor::kConstColor:
        case abi::PipeBlendFactor::kOneMinusConstColor: return c10[c];
        case abi::PipeBlendFactor::kConstAlpha:
        case abi::PipeBlendFactor::kOneMinusConstAlpha: return c10[3];
        default: return 0u;
    }
}

uint32_t encode_wrap(abi::PipeWrap w) {
    switch (w) {
        case abi::PipeWrap::kClampToBorder:     return 0u;
        case abi::PipeWrap::kClampToEdge:       return 1u;
        case abi::PipeWrap::kRepeat:            return 2u;
        case abi::PipeWrap::kMirroredRepeat:    return 3u;
        case abi::PipeWrap::kMirrorClampToEdge: return 7u;
        default:                                return 2u;
    }
}

uint32_t encode_tex_fmt(abi::PipeFmt fmt) {
    switch (fmt) {
        case abi::PipeFmt::kB8G8R8A8Unorm:  return 0x99u;
        case abi::PipeFmt::kB5G6R5Unorm:    return 0x89u;
        case abi::PipeFmt::kB5G5R5A1Unorm:  return 0x8Au;
        case abi::PipeFmt::kB4G4R4A4Unorm:  return 0x8Bu;
        case abi::PipeFmt::kR8Unorm:        return 0x13u;
        case abi::PipeFmt::kR8G8Unorm:      return 0x15u;
        case abi::PipeFmt::kBc1Unorm:       return 0x29u;
        case abi::PipeFmt::kBc2Unorm:       return 0x2Au;
        case abi::PipeFmt::kBc3Unorm:       return 0x2Bu;
        case abi::PipeFmt::kR32Float:       return 0xF5u;
        case abi::PipeFmt::kZ24UnormS8Uint: return 0xFEu;
        default:                            return 0x99u;
    }
}

uint32_t encode_rt_fmt(abi::PipeFmt fmt) {
    switch (fmt) {
        case abi::PipeFmt::kB8G8R8A8Unorm: return 0x99u;
        case abi::PipeFmt::kB5G6R5Unorm:   return 0x89u;
        case abi::PipeFmt::kB5G5R5A1Unorm: return 0x8Au;
        case abi::PipeFmt::kB4G4R4A4Unorm: return 0x8Bu;
        case abi::PipeFmt::kR32Float:      return 0xF5u;
        default:                           return 0x99u;
    }
}

// Native Chrome9 vertex element format byte (components-1 << 6 | type << 1 | norm) and dword width
bool encode_vtx_fmt(abi::PipeFmt fmt, uint8_t& native, uint8_t& dwords) {
    switch (fmt) {
        case abi::PipeFmt::kR32Float:          native = 0x02u; dwords = 1u; return true;
        case abi::PipeFmt::kR32G32Float:       native = 0x42u; dwords = 2u; return true;
        case abi::PipeFmt::kR32G32B32Float:    native = 0x82u; dwords = 3u; return true;
        case abi::PipeFmt::kR32G32B32A32Float: native = 0xC2u; dwords = 4u; return true;
        case abi::PipeFmt::kB8G8R8A8Unorm:     native = 0xD1u; dwords = 1u; return true;
        case abi::PipeFmt::kR8G8B8A8Unorm:     native = 0xD1u; dwords = 1u; return true;
        default: return false;
    }
}

void build_fe_config(const PsProgram& prog, uint32_t clip_mask, uint32_t cfg[10]) {
    constexpr uint32_t kDef[10] = {
        0x00000001u, 0x01002521u, 0x08010100u,
        0x04000000u, 0x05000000u, 0x0D810000u,
        0x09000000u, 0x0A000000u,
        0x02000000u, 0x03000000u,
    };
    __builtin_memcpy(cfg, kDef, sizeof(kDef));
    cfg[0] |= (prog.active_texture_count << 4);
    cfg[2] |= prog.varying_count;
    for (uint32_t i = 0; i < prog.varying_count; ++i) {
        const uint32_t pw = prog.varying_width[i];
        uint32_t cap = prog.texture_count ? 3u : 4u;
        if (prog.varying_alu_width[i] > cap) cap = prog.varying_alu_width[i];
        const uint32_t cw = (pw < cap) ? pw : cap;
        const uint32_t cword  = (i < 3u) ? 1u : (i < 6u) ? 8u : 9u;
        const uint32_t cshift = ((i < 3u) ? i : (i < 6u) ? (i - 3u) : (i - 6u)) * 8u;
        cfg[cword] &= ~(0xFFu << cshift);
        cfg[cword] |= (0x20u | (i << 2) | (cw - 1u)) << cshift;

        uint32_t word = 2u, shift = 8u * (i + 1u);
        if (i >= 2u && i < 5u) { word = 6u; shift = 8u * (i - 2u); }
        else if (i >= 5u)      { word = 7u; shift = 8u * (i - 5u); }
        cfg[word] &= ~(0xFFu << shift);
        cfg[word] |= (pw - 1u) << shift;
    }
    if (clip_mask != 0u) {
        const uint32_t planes = popcount32(clip_mask);
        const uint32_t groups = (planes + 2u) / 3u;
        uint32_t a05 = 0x05000000u;
        for (uint32_t g = 0; g < groups; ++g) {
            const uint32_t coord = prog.varying_count + g;
            const uint32_t rem = planes - 3u * g;
            const uint32_t dim = ((rem < 3u) ? rem : 3u) - 1u;
            a05 |= ((1u << 7) | (coord << 2) | dim) << (8u * g);
            uint32_t word = 2u, shift = 8u * (coord + 1u);
            if (coord >= 2u && coord < 5u) { word = 6u; shift = 8u * (coord - 2u); }
            else if (coord >= 5u)          { word = 7u; shift = 8u * (coord - 5u); }
            cfg[word] &= ~(0xFFu << shift);
            cfg[word] |= dim << shift;
        }
        cfg[2] = (cfg[2] & ~0x1Fu) | (prog.varying_count + groups);
        cfg[4] = a05;
    }
}

void build_link_words(const PsProgram& prog, uint32_t clip_mask, uint32_t link[4]) {
    static constexpr uint8_t kVarLink[5] = {0, 0x8u, 0xCu, 0xEu, 0xFu};
    link[0] = 0x25F60000u; link[1] = 0x26000000u;
    link[2] = 0x28FF0000u; link[3] = 0x29000000u;
    for (uint32_t v = 0; v < prog.varying_count; ++v) {
        const uint32_t pw = prog.varying_width[v];
        uint32_t cap = prog.texture_count ? 3u : 4u;
        if (prog.varying_alu_width[v] > cap) cap = prog.varying_alu_width[v];
        const uint32_t cw = (pw < cap) ? pw : cap;
        const uint32_t sh = 12u - 4u * (v & 3u);
        link[(v < 4u) ? 0u : 1u] |= static_cast<uint32_t>(kVarLink[pw]) << sh;
        link[(v < 4u) ? 2u : 3u] |= static_cast<uint32_t>(kVarLink[cw]) << sh;
    }
    if (clip_mask != 0u) {
        const uint32_t planes = popcount32(clip_mask);
        const uint32_t groups = (planes + 2u) / 3u;
        for (uint32_t g = 0; g < groups; ++g) {
            const uint32_t c = prog.varying_count + g;
            const uint32_t rem = planes - 3u * g;
            const uint32_t lanes = (rem < 3u) ? rem : 3u;
            link[(c < 4u) ? 0u : 1u] |= static_cast<uint32_t>(kVarLink[lanes]) << (12u - 4u * (c & 3u));
        }
    }
}

uint32_t build_raster_state(const PsProgram& prog, uint32_t vertex_count, uint32_t raster[40]) {
    constexpr uint32_t kZeroVar[26] = {
        0x00000206u, 0x010000C2u, 0x020041D1u, 0x030052D0u,
        0x04006342u, 0x1200001Fu, 0x61800000u, 0x622081FFu,
        0x20000000u, 0x23004F02u, 0x24000000u, 0x25F6CC00u,
        0x28FFCC00u, 0x40800000u, 0x41400000u, 0x4200493Fu,
        0x43800000u, 0x44400000u, 0x4500493Fu, 0x46800000u,
        0x47400000u, 0x4800003Fu, 0x49000000u, 0x50000000u,
        0x51000000u, 0x52147FFFu,
    };
    static constexpr uint8_t kVarFmt[5] = {0, 0x02u, 0x42u, 0x82u, 0xC2u};

    if (prog.varying_count == 0u) {
        __builtin_memcpy(raster, kZeroVar, sizeof(kZeroVar));
        raster[10] |= vertex_count;
        return 26u;
    }
    uint32_t stride = 6u;
    for (uint32_t i = 0; i < prog.varying_count; ++i) stride += prog.varying_width[i];
    raster[0] = ((2u + prog.varying_count) << 8) | stride;
    raster[1] = 0x010000C2u;
    raster[2] = 0x020041D1u;
    raster[3] = 0x030052D1u;
    uint32_t off = 6u;
    for (uint32_t i = 0; i < prog.varying_count; ++i) {
        const uint32_t w = prog.varying_width[i];
        raster[4u + i] = ((4u + i) << 24) | (off << 12) | ((3u + i) << 8) | kVarFmt[w];
        off += w;
    }
    uint32_t idx = 4u + prog.varying_count;
    raster[idx++] = 0x12000000u | ((1u << (3u + prog.varying_count)) - 1u);
    raster[idx++] = 0x61800000u | ((prog.varying_count > 4u) ? (4u << 20) : 0u);
    raster[idx++] = 0x620081FFu | ((2u + prog.varying_count) << 20);
    raster[idx++] = 0x20000000u;
    raster[idx++] = 0x23004F02u;
    raster[idx++] = 0x24000000u | vertex_count;

    uint32_t link[4]{};
    build_link_words(prog, 0u, link);
    for (uint32_t k = 0; k < 4u; ++k) raster[idx++] = link[k];

    raster[idx++] = 0x40800000u; raster[idx++] = 0x41400000u; raster[idx++] = 0x4200493Fu;
    raster[idx++] = 0x43800000u; raster[idx++] = 0x44400000u; raster[idx++] = 0x4500493Fu;
    raster[idx++] = 0x46800000u; raster[idx++] = 0x47400000u; raster[idx++] = 0x4800003Fu;
    raster[idx++] = 0x49000000u; raster[idx++] = 0x50000000u; raster[idx++] = 0x51000000u;
    raster[idx++] = 0x52147FFFu;
    return idx;
}

// Full texture unit emission: 2D, 3D, Cube, mipmap table, anisotropy, border color, X8Z24, R32F
void emit_texture_unit(uint32_t*& p, uint32_t unit, const gpu::pipe::TexBinding& tb) {
    const auto& tv = tb.tex;
    const auto& samp = tb.samp;
    const bool cube   = (tv.target == abi::PipeTexTarget::kCube);
    const bool volume = (tv.target == abi::PipeTexTarget::k3D);
    const uint32_t base = static_cast<uint32_t>(tv.mem.vram);
    const uint32_t w = tv.width ? tv.width : 1u;
    const uint32_t h = tv.height ? tv.height : 1u;
    const uint32_t d = volume ? (tv.depth ? tv.depth : 1u) : 1u;
    const uint32_t log_sz = (ilog2_u32(h) << 4) | ilog2_u32(w);
    const bool pot = !cube && is_pow2(w) && is_pow2(h);

    uint32_t image[11]{};
    uint32_t n = 0u;
    image[n++] = base >> 8;
    if (cube) {
        const uint64_t face_stride = gpu::pipe::level_bytes(tv.fmt, w, h, 0u);
        for (uint32_t face = 1u; face < 6u; ++face) {
            image[n++] = (face << 24) | static_cast<uint32_t>((base + face * face_stride) >> 8);
        }
    }
    image[n++] = cube ? 0x18001300u : volume ? 0x18001200u : 0x18001100u; // local SL
    image[n++] = 0x20000000u | (h << 12) | w;
    image[n++] = 0x21000000u | d;
    image[n++] = 0x22000000u | (pot ? (1u << 15) : 0u) | (volume ? (ilog2_u32(d) << 8) : 0u) | log_sz;
    image[n++] = 0x30000000u | (encode_tex_fmt(tv.fmt) << 16) |
                 ((tv.fmt == abi::PipeFmt::kZ24UnormS8Uint) ? 0x2000u : 0u);
    emit_h2(p, 0x440u, 0x0000043Cu, (unit << 24) | 0x00020000u, image, n);

    // Mipmap level table (1003) when multiple levels are present and not POT-derived
    if (tv.levels > 1u && !pot) {
        uint32_t mip[8]{};
        uint64_t off = gpu::pipe::level_bytes(tv.fmt, w, h, 0u);
        const uint32_t ml = (tv.levels - 1u < 8u) ? (tv.levels - 1u) : 8u;
        for (uint32_t l = 1u; l <= ml; ++l) {
            mip[l - 1u] = static_cast<uint32_t>(off >> 8); // SL location (bits 31:30 = 00)
            off += gpu::pipe::level_bytes(tv.fmt, w, h, l);
        }
        emit_h3(p, 0x10030000u | (unit << 3), mip, 8u);
    }

    const uint32_t mag  = (samp.mag == abi::PipeFilter::kLinear) ? 1u : 0u;
    const uint32_t minf = (samp.min == abi::PipeFilter::kLinear) ? 1u : 0u;
    const uint32_t mipf = (samp.mip == abi::PipeMipFilter::kLinear) ? 2u
                        : (samp.mip == abi::PipeMipFilter::kNearest) ? 1u : 0u;
    const uint32_t ws = encode_wrap(samp.wrap[0]);
    const uint32_t wt = encode_wrap(samp.wrap[1]);
    const uint32_t wr = encode_wrap(samp.wrap[2]);
    const uint32_t lod_min = (samp.min_lod > 0.0f) ? static_cast<uint32_t>(samp.min_lod) : 0u;
    const uint32_t lod_max = (tv.levels > 1u) ? (tv.levels - 1u) : 0u;
    const int32_t  bias_s55 = static_cast<int32_t>(samp.lod_bias * 32.0f);

    uint32_t sampler[8]{};
    sampler[0] = 0x30000000u | ((static_cast<uint32_t>(bias_s55) & 0x3FFu) << 12) |
                 ((lod_max & 0x3Fu) << 6) | (lod_min & 0x3Fu);
    if (samp.max_aniso >= 2u) {
        const uint32_t aniso = (samp.max_aniso > 16u) ? 16u : samp.max_aniso;
        sampler[1] = 0x31000000u | (aniso << 16) | (2u << 13) | (2u << 10) | (2u << 7) | (2u << 4) | mipf;
    } else {
        sampler[1] = 0x31100000u | (mag << 13) | (minf << 10) | (mag << 7) | (minf << 4) | mipf;
    }
    sampler[2] = 0x32000000u | (wt << 3) | ws |
                 (volume ? ((mag << 19) | (minf << 16) | (wr << 6)) : 0x40u);

    const bool has_border = (samp.wrap[0] == abi::PipeWrap::kClampToBorder ||
                             samp.wrap[1] == abi::PipeWrap::kClampToBorder ||
                             (volume && samp.wrap[2] == abi::PipeWrap::kClampToBorder));
    uint32_t sc = 4u;
    if (has_border) {
        sampler[3] = 0x35000000u | (clamp_u10(samp.border[0]) << 12) | clamp_u10(samp.border[1]);
        sampler[4] = 0x36000000u | (clamp_u10(samp.border[2]) << 12) | clamp_u10(samp.border[3]);
        sampler[5] = sampler[6] = sampler[7] = 0xCC000000u;
        sc = 8u;
    } else {
        sampler[3] = 0xCCCCCCCCu;
    }
    emit_h2(p, 0x440u, 0x0000043Cu, (unit << 24) | 0x20020000u, sampler, sc);
}

// Shared render-target (MRT 1..4 or depth-only scratch), blend, depth/stencil/Fast-Z, scissor state builder
void build_rt_and_common(Chrome9Dev& d, const gpu::pipe::State& st, const PsProgram& prog,
                         bool is_tcl, uint32_t clip_mask, uint32_t sprite_mask, bool edge_aa,
                         uint32_t dst_state[28], uint32_t& dst_n,
                         uint32_t common[32], uint32_t& common_n, uint32_t clip[4]) {
    const bool depth_only = (st.ncolor == 0u || !st.color[0].valid());
    const uint32_t rt_addr  = depth_only ? d.depth_only_rt_vram : static_cast<uint32_t>(st.color[0].mem.vram);
    const uint32_t rt_pitch = depth_only ? 256u : st.color[0].pitch;
    const uint32_t rt_w     = depth_only ? st.zs.width : st.color[0].width;
    const uint32_t rt_h     = depth_only ? st.zs.height : st.color[0].height;
    const abi::PipeFmt rt_fmt = depth_only ? abi::PipeFmt::kB8G8R8A8Unorm : st.color[0].fmt;
    const bool is_r32f = (!depth_only && rt_fmt == abi::PipeFmt::kR32Float);

    const auto& zb = st.zs;
    const auto& bl = st.blend[0];
    const bool depth_active = (st.ds.depth_test || st.ds.depth_write) && zb.valid();
    const bool blend_en = !is_r32f && !depth_only && bl.enable;
    const bool alpha_test_en = !is_r32f && st.ff && (st.ff->alpha_func != abi::PipeCompare::kAlways);

    dst_state[0] = 0x50000000u | (rt_addr >> 8);
    dst_state[1] = 0x51000000u; // local SL memory
    dst_state[2] = 0x52000000u | (encode_rt_fmt(rt_fmt) << 16) | (rt_pitch >> 5);

    const uint32_t c10[4] = {
        clamp_u10(st.blend_color[0]), clamp_u10(st.blend_color[1]),
        clamp_u10(st.blend_color[2]), clamp_u10(st.blend_color[3]),
    };
    uint32_t a00 = is_r32f ? 0u : 0x00000001u;
    if (blend_en) a00 |= (1u << 4);
    if (alpha_test_en) a00 |= (1u << 20);

    uint32_t cmask = 0u;
    if (!depth_only) {
        if (bl.color_mask & 1u) cmask |= (1u << 2);
        if (bl.color_mask & 2u) cmask |= (1u << 1);
        if (bl.color_mask & 4u) cmask |= (1u << 0);
        if (bl.color_mask & 8u) cmask |= (1u << 3);
    }
    if (is_r32f) cmask = 0xFu;
    const uint32_t a53 = 0x53010C00u | cmask;

    uint32_t rgb_a = 0, rgb_b = 0, alp_a = 0, alp_b = 0;
    abi::PipeBlendFactor rgb_f[2]{}, alp_f[2]{};
    lower_blend_lane(bl.eq_rgb, bl.src_rgb, bl.dst_rgb, false, rgb_a, rgb_b, rgb_f);
    lower_blend_lane(bl.eq_a, bl.src_a, bl.dst_a, true, alp_a, alp_b, alp_f);
    const uint32_t rgb_clamp = (bl.eq_rgb == abi::PipeBlendEq::kSubtract ||
                                bl.eq_rgb == abi::PipeBlendEq::kReverseSubtract) ? (1u << 16) : 0u;
    const uint32_t alp_clamp = (bl.eq_a == abi::PipeBlendEq::kSubtract ||
                                bl.eq_a == abi::PipeBlendEq::kReverseSubtract) ? (1u << 16) : 0u;

    for (uint32_t i = 0; i < 8u; ++i) dst_state[3u + i] = (0x38u + i) << 24;
    for (uint32_t i = 0; i < 2u; ++i) {
        dst_state[3u + 1u + 3u * i] |= blend_const_lane(rgb_f[i], c10, 0u) << 12;
        dst_state[3u + 2u + 3u * i] |= (blend_const_lane(rgb_f[i], c10, 1u) << 12) |
                                        blend_const_lane(rgb_f[i], c10, 2u);
        dst_state[3u + 6u + i]      |= blend_const_lane(alp_f[i], c10, 3u);
    }
    dst_state[11] = 0x34000000u | rgb_clamp | rgb_a;
    dst_state[12] = 0x35000000u | rgb_b;
    dst_state[13] = 0x36000000u | alp_clamp | alp_a;
    dst_state[14] = 0x37000000u | alp_b;

    uint32_t aref = alpha_test_en ? clamp_u8(st.ff->alpha_ref) : 0u;
    aref = (aref == 255u) ? 0x400u : ((aref << 2) | (aref >> 6));
    const uint32_t afunc = alpha_test_en ? encode_compare(st.ff->alpha_func) : 7u;
    const uint32_t a33 = 0x33000000u | (afunc << 12) | aref;
    dst_state[15] = a33;
    dst_n = 16u;

    // MRT targets 1..3 (A58..A5B, A60..A63, A68..A6B)
    const uint32_t mrt_count = depth_only ? 1u : (st.ncolor > kMaxMrtTargets ? kMaxMrtTargets : st.ncolor);
    for (uint32_t i = 1u; i < mrt_count; ++i) {
        if (!st.color[i].valid()) continue;
        const uint32_t reg = (0x50u + 8u * i) << 24;
        dst_state[dst_n++] = reg | (static_cast<uint32_t>(st.color[i].mem.vram) >> 8);
        dst_state[dst_n++] = (reg + (1u << 24)); // local SL
        dst_state[dst_n++] = (reg + (2u << 24)) | (encode_rt_fmt(st.color[i].fmt) << 16) | (st.color[i].pitch >> 5);
        dst_state[dst_n++] = (reg + (3u << 24)) | (a53 & 0x00FFFFFFu);
        a00 |= ((a00 & 1u) ? (1u << i) : 0u) | ((a00 & (1u << 4)) ? (1u << (4u + i)) : 0u);
    }

    common[0] = 0x860000FFu;
    common[1] = 0x870000FFu;
    common[2] = a53;
    common[3] = a00;
    common[4] = 0x01CE1540u;
    common[5] = 0x88001ED0u;
    common[6] = 0x89000800u;
    common_n = 7u;

    if (depth_active) {
        common[4] = 0x01CE1548u | (st.ds.depth_write ? (1u << 2) : 0u);
        common[common_n++] = 0x10000000u | (static_cast<uint32_t>(zb.mem.vram) >> 8);
        common[common_n++] = 0x11000000u | ((zb.pitch >> 5) << 13); // local SL
        const bool d24 = (zb.fmt == abi::PipeFmt::kZ24UnormS8Uint);
        common[common_n++] = d24 ? 0x123E0000u : 0x12380000u;
        const uint32_t dfunc = st.ds.depth_test ? encode_compare(st.ds.depth_func) : 7u;
        common[common_n++] = 0x13000000u | (dfunc << 16) | (prog.depth_output ? (1u << 23) : 0u);
        if (d24 && d.fast_z_armed) {
            common[common_n++] = 0x14FFFF00u;
            common[common_n++] = 0x150000FFu;
            common[common_n++] = 0x27000301u | ((d.fast_z_index & 7u) << 12);
        } else {
            common[common_n++] = 0x27000000u;
        }
        common[common_n++] = 0x16000000u; common[common_n++] = 0x17000000u;
        common[common_n++] = 0x18000000u; common[common_n++] = 0x19800000u;
        common[common_n++] = 0x1A800000u; common[common_n++] = 0x1B803FBFu;
    }
    if (mrt_count > 1u) common[4] |= ((mrt_count - 1u) << 14);
    common[common_n++] = 0x1E000000u;
    common[common_n++] = 0x1F000000u;
    common[common_n++] = 0x20007FFFu;
    if (depth_active) {
        if (st.ds.stencil) {
            common[4] |= (1u << 4);
            const auto& f0 = st.ds.front;
            const auto& f1 = st.ds.back;
            common[common_n++] = 0x23000000u | (static_cast<uint32_t>(f0.ref) << 16) |
                                 (static_cast<uint32_t>(f0.mask) << 8) | f0.writemask;
            common[common_n++] = 0x24000000u | (encode_compare(f0.func) << 16) |
                                 (encode_stencil_op(f0.fail) << 6) |
                                 (encode_stencil_op(f0.zfail) << 3) | encode_stencil_op(f0.zpass);
            common[common_n++] = 0x25000000u | (static_cast<uint32_t>(f1.ref) << 16) |
                                 (static_cast<uint32_t>(f1.mask) << 8) | f1.writemask;
            common[common_n++] = 0x26000000u | (encode_compare(f1.func) << 16) |
                                 (encode_stencil_op(f1.fail) << 6) |
                                 (encode_stencil_op(f1.zfail) << 3) | encode_stencil_op(f1.zpass);
        } else {
            common[common_n++] = 0x2300FFFFu; common[common_n++] = 0x24070000u;
            common[common_n++] = 0x2500FFFFu; common[common_n++] = 0x26070000u;
        }
        common[common_n++] = a33;
    }

    if (is_tcl) {
        common[4] |= 0x00100800u; // clip engine enable
        if (st.rs.cull == abi::PipeCull::kFront || st.rs.cull == abi::PipeCull::kBack) {
            common[4] |= (1u << 7);
        }
        if (sprite_mask != 0u) common[4] |= (1u << 21);
        if (edge_aa && !is_r32f) common[4] |= (1u << 5);
        (void)clip_mask;
    }

    clip[0] = 0x80000000u | rt_h;
    clip[1] = 0x81000000u | rt_w;
    clip[2] = 0x82000000u | rt_h;
    clip[3] = 0x83000000u | rt_w;
    if (st.scissor_en) {
        const uint32_t x0 = st.scissor.x;
        const uint32_t y0 = st.scissor.y;
        const uint32_t x1 = (x0 + st.scissor.w < rt_w) ? (x0 + st.scissor.w) : rt_w;
        const uint32_t y1 = (y0 + st.scissor.h < rt_h) ? (y0 + st.scissor.h) : rt_h;
        clip[2] = 0x82000000u | (y0 << 12) | y1;
        clip[3] = 0x83000000u | (x0 << 12) | x1;
    }
}

void emit_3d_tail(Chrome9Dev& d, uint32_t*& p) {
    uint32_t fence_id = 0u;
    (void)emit_fe33(d, p, fence_id);
    const uint32_t sync[2] = {kReg2dSync, 0x00800000u};
    const uint32_t status[4] = {0x1C000000u, 0x1D000000u, 0xCCCCCCCCu, 0xCCCCCCCCu};
    emit_h0(p, sync, 1u);
    emit_h2(p, 0x440u, 0x0000043Cu, 0x00010000u, status, 4u);
    emit_h2(p, 0x420u, 0x0000041Cu, 0x00300000u, nullptr, 0u);
}

} // namespace

// ===========================================================================
// Pipe Caps & Clear
// ===========================================================================
void pipe_caps(FbDev*, abi::PipeCaps& caps) {
    caps.level          = static_cast<uint32_t>(abi::PipeLevel::kSm2);
    caps.hw_level       = static_cast<uint32_t>(abi::PipeLevel::kSm2);
    caps.features       = abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatFallback |
                          abi::kPipeFeatNpot | abi::kPipeFeatTex3d | abi::kPipeFeatTexCube |
                          abi::kPipeFeatTexCompressed | abi::kPipeFeatTexFloat |
                          abi::kPipeFeatRtFloat | abi::kPipeFeatShadow;
    caps.features2      = abi::kPipeFeat2MirrorClamp;
    caps.features2 |= abi::kPipeFeat2Tex3dTarget;
    caps.max_tex_size   = 2048u;
    caps.max_tex3d_size = 256u;
    caps.max_cube_size  = 2048u;
    caps.max_fs_units   = kPsMaxTextures;
    caps.max_targets    = kMaxMrtTargets;
    caps.max_attribs    = kVsMaxInputs;
    caps.max_varyings   = kPsMaxVaryings;
    caps.max_cbuf_vec4s = kPsMaxConsts;
    caps.max_vs_insts   = kVsMaxInsns;
    caps.max_fs_insts   = kPsMaxAlu;
    caps.max_temps      = kPsMaxPhysTemps;
    caps.max_aniso      = 16u;
    caps.samples_bits   = 32u;
}

bool pipe_clear(FbDev* self, gpu::pipe::State& st, const gpu::pipe::Clear& clear) {
    Chrome9Dev* d = dev_of(self);
    if (!d->ring_ready) return false;

    const uint32_t fb_w = st.color[0].valid() ? st.color[0].width : st.zs.width;
    const uint32_t fb_h = st.color[0].valid() ? st.color[0].height : st.zs.height;
    const uint32_t x = st.scissor_en ? st.scissor.x : 0u;
    const uint32_t y = st.scissor_en ? st.scissor.y : 0u;
    const uint32_t w = st.scissor_en ? st.scissor.w : fb_w;
    const uint32_t h = st.scissor_en ? st.scissor.h : fb_h;
    if (w == 0u || h == 0u) return true;

    if ((clear.mask & abi::kPipeClearColor) != 0u) {
        const uint32_t col = (clamp_u8(clear.color[3]) << 24) |
                             (clamp_u8(clear.color[0]) << 16) |
                             (clamp_u8(clear.color[1]) << 8) |
                             clamp_u8(clear.color[2]);
        for (uint32_t i = 0; i < st.ncolor && i < kMaxMrtTargets; ++i) {
            if (!st.color[i].valid()) continue;
            const uint32_t px = (st.color[i].fmt == abi::PipeFmt::kR32Float) ? f2u(clear.color[0]) : col;
            if (!hw_fill_area(self, Area{st.color[i].mem.vram, st.color[i].pitch, x, y}, w, h, 4u, px)) return false;
        }
    }
    if ((clear.mask & (abi::kPipeClearDepth | abi::kPipeClearStencil)) != 0u && st.zs.valid()) {
        const auto& zb = st.zs;
        if (zb.fmt == abi::PipeFmt::kZ24UnormS8Uint) {
            const uint32_t z24 = static_cast<uint32_t>(clear.depth * 16777215.0f + 0.5f) & 0x00FFFFFFu;
            const uint32_t val = (static_cast<uint32_t>(clear.stencil) << 24) | z24;
            if (!hw_fill_area(self, Area{zb.mem.vram, zb.pitch, x, y}, w, h, 4u, val)) return false;
            // Arm Fast-Z when full D24S8 buffer is cleared to 1.0
            if (!st.scissor_en && clear.depth >= 0.999999f) {
                d->fast_z_armed = true;
                d->fast_z_index = (d->fast_z_index + 1u) & 7u;
            } else {
                d->fast_z_armed = false;
            }
        } else if (zb.fmt == abi::PipeFmt::kZ16Unorm) {
            d->fast_z_armed = false;
            const uint32_t z16 = static_cast<uint32_t>(clear.depth * 65535.0f + 0.5f) & 0xFFFFu;
            auto* dst = reinterpret_cast<volatile uint16_t*>(d->vram + zb.mem.vram);
            const uint32_t stride = zb.pitch / 2u;
            hw_wait_idle(self);
            for (uint32_t row = y; row < y + h; ++row) {
                for (uint32_t col = x; col < x + w; ++col) {
                    dst[row * stride + col] = abi::cpu_to_le16(static_cast<uint16_t>(z16));
                }
            }
        }
    }
    return true;
}

// ===========================================================================
// Hardware TCL Programmable Pipeline (pipe_draw_supported / pipe_draw)
// ===========================================================================
bool pipe_draw_supported(FbDev* self, const gpu::pipe::State& st, const gpu::pipe::Draw& draw) {
    Chrome9Dev* d = dev_of(self);
    if (!d->ring_ready || draw.count == 0u || draw.instances != 1u) return false;
    if (st.vs == nullptr || st.fs == nullptr) return false;

    const auto* vsh = reinterpret_cast<const Chrome9Shader*>(st.vs);
    const auto* fsh = reinterpret_cast<const Chrome9Shader*>(st.fs);
    if (!vsh->valid || vsh->stage != gpu::shader::Stage::kVertex) return false;
    if (!fsh->valid || fsh->stage != gpu::shader::Stage::kFragment) return false;

    // Validate render targets (1..4 MRT or depth-only)
    if (st.ncolor > kMaxMrtTargets) return false;
    if (st.ncolor == 0u || !st.color[0].valid()) {
        if (!st.zs.valid() || d->depth_only_rt_vram == 0u) return false;
    } else {
        for (uint32_t i = 0; i < st.ncolor; ++i) {
            if (!st.color[i].valid()) continue;
            if (st.color[i].mem.vram >= d->base.vram_bytes || (st.color[i].mem.vram & 255u) != 0u ||
                (st.color[i].pitch & 31u) != 0u) return false;
        }
    }

    // Native HW TCL topologies
    switch (draw.prim) {
        case abi::PipePrim::kTriangles:
        case abi::PipePrim::kTriangleStrip:
        case abi::PipePrim::kTriangleFan:
        case abi::PipePrim::kLines:
        case abi::PipePrim::kLineStrip:
        case abi::PipePrim::kPoints:
            break;
        default:
            return false;
    }

    // Validate vertex attributes
    if (st.nattrib == 0u || st.nattrib > kVsMaxInputs) return false;
    for (uint32_t i = 0; i < st.nattrib; ++i) {
        uint8_t nat = 0, dw = 0;
        if (!encode_vtx_fmt(st.attrib[i].fmt, nat, dw)) return false;
        const auto& vb = st.vb[st.attrib[i].slot];
        if (vb.mem.size == 0u || vb.mem.vram >= d->base.vram_bytes) return false;
    }
    if (draw.indexed && (st.ib.index_bytes != 2u && st.ib.index_bytes != 4u)) return false;
    return true;
}

bool pipe_draw(FbDev* self, gpu::pipe::State& st, const gpu::pipe::Draw& draw) {
    Chrome9Dev* d = dev_of(self);
    if (!pipe_draw_supported(self, st, draw)) return false;

    const auto* vsh = reinterpret_cast<const Chrome9Shader*>(st.vs);
    const auto* fsh = reinterpret_cast<const Chrome9Shader*>(st.fs);
    const VsProgram& vs = vsh->vs;
    const PsProgram& ps = fsh->ps;

    // 1. Resolve topology & A20/A23 raster words
    uint32_t a20_topo = 0u;
    uint32_t a23_prim = 2u; // triangles
    if (draw.prim == abi::PipePrim::kTriangleStrip)      a20_topo = 0x1C7800u;
    else if (draw.prim == abi::PipePrim::kTriangleFan)   a20_topo = 0x1C5C00u;
    else if (draw.prim == abi::PipePrim::kLines)         a23_prim = 1u;
    else if (draw.prim == abi::PipePrim::kLineStrip)   { a20_topo = 0x206000u; a23_prim = 1u; }
    else if (draw.prim == abi::PipePrim::kPoints)        a23_prim = 0u;

    const bool cull_cw = (st.rs.cull == abi::PipeCull::kFront && (st.rs.flags & abi::kPipeRsFrontCcw) == 0u) ||
                         (st.rs.cull == abi::PipeCull::kBack  && (st.rs.flags & abi::kPipeRsFrontCcw) != 0u);
    const bool flat = (st.rs.flags & abi::kPipeRsFlatShade) != 0u;
    uint32_t a23 = (cull_cw ? 0x23004E00u : 0x23004F00u) & ~0x7000u;
    if (a23_prim == 0u)      a23 |= 0x1000u;
    else if (a23_prim == 1u) a23 |= 1u | (flat ? 0x2000u : 0x4000u);
    else {
        const bool wire = (st.rs.poly_front == abi::PipePolyMode::kLine);
        a23 |= (wire ? 0x29u : 2u) | (flat ? 0x3000u : 0x4000u);
    }

    const uint32_t sprite_mask = (st.rs.flags & abi::kPipeRsPointSprite) ? ((1u << ps.varying_count) - 1u) : 0u;
    const bool edge_aa = (st.rs.flags & abi::kPipeRsLineSmooth) != 0u;

    // 2. Build RT + common + clip + FE config
    uint32_t dst_state[28]{}, common[32]{}, clip[4]{}, fe_cfg[10]{};
    uint32_t dst_n = 0u, common_n = 0u;
    build_rt_and_common(*d, st, ps, true, vs.clip_mask, sprite_mask, edge_aa,
                        dst_state, dst_n, common, common_n, clip);
    build_fe_config(ps, vs.clip_mask, fe_cfg);

    // 3. Build viewport rows (32030400) and clip-engine viewport (A40..A48)
    const float sx = st.vp.w * 0.5f;
    const float sy = st.vp.h * 0.5f;
    const float sz = st.vp.zfar - st.vp.znear;
    const float ox = st.vp.x + sx;
    const float oy = st.vp.y + sy;
    const float oz = st.vp.znear;
    // VS finalizer uses [2^19, 2^20) snap domain (786432.0f + ox/oy)
    const uint32_t vp_rows[8] = {
        f2u(sx), f2u(sy), f2u(sz), f2u(786432.0f + ox),
        f2u(786432.0f + oy), f2u(oz), 0u, 0u,
    };

    // 4. Resolve vertex layout & stride for Stage A inline vertex submission
    uint8_t el_nat[kVsMaxInputs]{}, el_dw[kVsMaxInputs]{}, el_off[kVsMaxInputs]{};
    uint32_t stride_dw = 0u;
    for (uint32_t i = 0; i < st.nattrib; ++i) {
        encode_vtx_fmt(st.attrib[i].fmt, el_nat[i], el_dw[i]);
        el_off[i] = static_cast<uint8_t>(stride_dw);
        stride_dw += el_dw[i];
    }
    if (stride_dw == 0u) return false;
    const uint32_t max_verts = (kStagingDwords - 2048u) / stride_dw;
    if (draw.count > max_verts) return false;

    // 5. Build TCL raster state (0x00040000)
    uint32_t raster[48]{};
    uint32_t ri = 0u;
    const uint32_t planes = popcount32(vs.clip_mask);
    const uint32_t groups = (planes + 2u) / 3u;
    const uint32_t outputs = (ps.varying_count || groups) ? (3u + ps.varying_count + groups) : 5u;
    const uint32_t max_io = (outputs > vs.input_count) ? outputs : vs.input_count;
    raster[ri++] = ((st.nattrib - 1u) << 8) | stride_dw | 0x540000u; // NaN primitive kill
    for (uint32_t e = 0; e < st.nattrib; ++e) {
        raster[ri++] = ((1u + e) << 24) | (static_cast<uint32_t>(el_off[e]) << 12) |
                       (static_cast<uint32_t>(st.attrib[e].location) << 8) | el_nat[e];
    }
    raster[ri++] = 0x12000000u | ((1u << max_io) - 1u);
    uint32_t a61 = vs.a61;
    const uint32_t extra = ps.varying_count + groups;
    if (vs.writes_point_size) a61 |= ((extra > 3u ? 4u : 1u) << 20);
    else if (extra > 4u)      a61 |= (4u << 20);
    raster[ri++] = a61;
    raster[ri++] = vs.a62;
    raster[ri++] = 0x20000000u | a20_topo;
    raster[ri++] = a23;
    raster[ri++] = 0x24000000u | draw.count;

    uint32_t link[4]{};
    build_link_words(ps, vs.clip_mask, link);
    if (vs.writes_point_size) link[0] |= (1u << 19);
    for (uint32_t k = 0; k < 4u; ++k) raster[ri++] = link[k];

    if (a23_prim == 0u) {
        const uint32_t psz = f2u(st.rs.point_size > 1.0f ? st.rs.point_size : 1.0f) >> 8;
        raster[ri++] = 0x2A000000u | psz;
        raster[ri++] = 0x2B000000u | psz;
    }
    raster[ri++] = 0x2F582000u | sprite_mask;

    const uint32_t clip_vp_s[3] = {f2u(sx), f2u(sy), f2u(sz)};
    const uint32_t clip_vp_o[3] = {f2u(ox), f2u(oy), f2u(oz)};
    for (uint32_t e = 0; e < 3u; ++e) {
        raster[ri++] = ((0x40u + 3u * e) << 24) | (clip_vp_s[e] & 0x00FFFFFFu);
        raster[ri++] = ((0x41u + 3u * e) << 24) | (clip_vp_o[e] & 0x00FFFFFFu);
        raster[ri++] = ((0x42u + 3u * e) << 24) | ((clip_vp_o[e] >> 24) << 8) | (clip_vp_s[e] >> 24);
    }
    raster[ri++] = 0x49000000u; raster[ri++] = 0x50000000u;
    raster[ri++] = 0x51000000u; raster[ri++] = 0x52147FFFu;

    // 6. Gather live VS and PS constant buffers
    uint32_t vs_consts[kVsMaxConsts * 4u]{};
    __builtin_memcpy(vs_consts, vs.constants, vs.constant_count * 4u * sizeof(uint32_t));
    if (st.cb[0][0].cpu != nullptr) {
        const auto* cbd = reinterpret_cast<const uint32_t*>(st.cb[0][0].cpu);
        const uint32_t nv = st.cb[0][0].bytes / 16u;
        for (uint32_t i = 0; i < vs.constant_count; ++i) {
            const uint32_t idx = vsh->const_cb0_map[i];
            if (idx != 0xFFu && idx < nv) {
                for (uint32_t c = 0; c < 4u; ++c) vs_consts[i * 4u + c] = cbd[idx * 4u + c];
            }
        }
    }
    uint32_t ps_consts[kPsMaxConsts * 4u]{};
    __builtin_memcpy(ps_consts, ps.constants, ps.constant_count * 4u * sizeof(uint32_t));
    if (st.cb[1][0].cpu != nullptr) {
        const auto* cbd = reinterpret_cast<const uint32_t*>(st.cb[1][0].cpu);
        const uint32_t nv = st.cb[1][0].bytes / 16u;
        for (uint32_t i = 0; i < ps.constant_count; ++i) {
            const uint32_t idx = fsh->const_cb0_map[i];
            if (idx != 0xFFu && idx < nv) {
                for (uint32_t c = 0; c < 4u; ++c) ps_consts[i * 4u + c] = cbd[idx * 4u + c];
            }
        }
    }

    // 7. Emit command packet into staging buffer
    uint32_t* p = d->staging;
    const uint32_t pre_sync[2] = {kReg2dSync, 0x00800000u};
    emit_h0(p, pre_sync, 1u);
    if (st.count_samples && d->active_query) emit_occlusion_reset(p);
    emit_h2(p, 0x440u, 0x0000043Cu, 0x00010000u, dst_state, dst_n);
    for (uint32_t u = 0; u < ps.texture_count; ++u) {
        if (st.tex[1][u].bound()) emit_texture_unit(p, u, st.tex[1][u]);
    }
    emit_h2(p, 0x440u, 0x0000043Cu, 0x00010000u, common, common_n);
    emit_h2(p, 0x440u, 0x0000043Cu, 0xFE020000u, fe_cfg, 10u);
    emit_h2(p, 0x440u, 0x0000043Cu, 0x00040000u, raster, ri);

    if (ps.constant_count > 0u) {
        const uint32_t first = (ps.constant_count < 16u) ? ps.constant_count : 16u;
        emit_h3(p, 0x22030000u, ps_consts, first * 4u);
        if (ps.constant_count > 16u) emit_h3(p, 0x22030080u, ps_consts + 64u, (ps.constant_count - 16u) * 4u);
    }
    if (vs.constant_count > 0u) emit_h3(p, 0x32030000u, vs_consts, vs.constant_count * 4u);
    emit_h3(p, 0x32030400u, vp_rows, 8u);
    const uint32_t vs_int[4] = {0u, 0u, 0u, 0u};
    emit_h2(p, 0x440u, 0x0000043Cu, 0x33030000u, vs_int, 4u);
    emit_h2(p, 0x440u, 0x0000043Cu, 0x00010000u, clip, 4u);
    emit_h2(p, 0x440u, 0x0000043Cu, 0x31030000u, &vs.records[0][0], vs.record_count * 4u);
    emit_h2(p, 0x440u, 0x0000043Cu, 0x00040000u, &vs.a60, 1u);

    if (ps.depth_output) {
        const uint32_t misc_z[1] = {0x8A820000u};
        emit_h2(p, 0x440u, 0x0000043Cu, 0x00010000u, misc_z, 1u);
    } else if (ps.position_used) {
        const uint32_t misc_loc[1] = {0x8A020000u};
        emit_h2(p, 0x440u, 0x0000043Cu, 0x00010000u, misc_loc, 1u);
    }
    emit_h2(p, 0x440u, 0x0000043Cu, 0x00010000u, ps.controls, 12u);
    emit_h3(p, 0x20030000u, &ps.alu[0][0], ps.alu_count * 4u);
    if (ps.tau_count > 0u) emit_h3(p, 0x21030000u, ps.tau, ps.tau_count);

    // Stream application vertices (counted H3 packet)
    while ((reinterpret_cast<uintptr_t>(p) & 15u) != 0u) *p++ = 0xCC000000u;
    uint32_t* vhdr = p;
    p += 4u;
    for (uint32_t k = 0; k < draw.count; ++k) {
        uint32_t vi = draw.first + k;
        if (draw.indexed) {
            const uintptr_t ib_ptr = d->vram + static_cast<uintptr_t>(st.ib.mem.vram) +
                                     static_cast<uintptr_t>(draw.first + k) * st.ib.index_bytes;
            const uint32_t raw_idx = (st.ib.index_bytes == 2u)
                ? abi::le16_to_cpu(*reinterpret_cast<const uint16_t*>(ib_ptr))
                : abi::le32_to_cpu(*reinterpret_cast<const uint32_t*>(ib_ptr));
            vi = static_cast<uint32_t>(static_cast<int32_t>(raw_idx) + draw.base_vertex);
        }
        for (uint32_t e = 0; e < st.nattrib; ++e) {
            const auto& vb = st.vb[st.attrib[e].slot];
            const uintptr_t src = d->vram + static_cast<uintptr_t>(vb.mem.vram) +
                                  static_cast<uintptr_t>(vi) * vb.stride + st.attrib[e].offset;
            const auto* w = reinterpret_cast<const uint32_t*>(src);
            for (uint32_t c = 0; c < el_dw[e]; ++c) *p++ = abi::le32_to_cpu(w[c]);
        }
    }
    vhdr[0] = 0xFE03043Cu;
    vhdr[1] = static_cast<uint32_t>(p - vhdr - 4u);
    vhdr[2] = 0x00000000u;
    vhdr[3] = 0xCC000000u;

    if (st.count_samples && d->active_query) {
        const uint32_t qaddr = d->query_vram + d->active_query->slot * 16u;
        emit_occlusion_snapshot(p, qaddr);
    }
    emit_3d_tail(*d, p);
    return submit_segment(*d, p, false);
}

// ===========================================================================
// Fixed-function / Software T&L Path (draw_tris)
// ===========================================================================
bool draw_tris(FbDev* self, const gpu::pipe::State& st, const tnl::Batch& batch) {
    Chrome9Dev* d = dev_of(self);
    if (!d->ring_ready || batch.verts < 3u) return false;
    const bool depth_only = (st.ncolor == 0u || !st.color[0].valid());
    if (depth_only && (!st.zs.valid() || d->depth_only_rt_vram == 0u)) return false;

    PsProgram ff_ps{};
    const PsProgram* prog = nullptr;
    uint32_t ps_consts[kPsMaxConsts * 4u]{};
    uint32_t tex_units = 0u;

    if (st.fs != nullptr) {
        const auto* sh = reinterpret_cast<const Chrome9Shader*>(st.fs);
        if (!sh->valid) return false;
        prog = &sh->ps;
        tex_units = prog->texture_count;
        __builtin_memcpy(ps_consts, prog->constants, prog->constant_count * 4u * sizeof(uint32_t));
        if (st.cb[1][0].cpu != nullptr) {
            const auto* cbd = reinterpret_cast<const uint32_t*>(st.cb[1][0].cpu);
            const uint32_t cb_vec4s = st.cb[1][0].bytes / 16u;
            for (uint32_t i = 0; i < prog->constant_count; ++i) {
                const uint32_t idx = sh->const_cb0_map[i];
                if (idx != 0xFFu && idx < cb_vec4s) {
                    for (uint32_t c = 0; c < 4u; ++c) ps_consts[i * 4u + c] = cbd[idx * 4u + c];
                }
            }
        }
    } else {
        for (uint32_t u = 0; u < 2u; ++u) {
            if (st.tex[1][u].bound() && st.tex[1][u].tex.width > 0u && st.tex[1][u].tex.height > 0u) {
                tex_units = u + 1u;
            }
        }
        if (!ps_build_fixed(tex_units, st.ff ? &st.ff->unit[0] : nullptr,
                            st.ff ? &st.ff->unit[1] : nullptr, ff_ps)) {
            return false;
        }
        prog = &ff_ps;
        __builtin_memcpy(ps_consts, prog->constants, prog->constant_count * 4u * sizeof(uint32_t));
    }

    uint32_t dst_state[28]{}, common[32]{}, clip[4]{}, fe_cfg[10]{};
    uint32_t dst_n = 0u, common_n = 0u;
    build_rt_and_common(*d, st, *prog, false, 0u, 0u, false, dst_state, dst_n, common, common_n, clip);
    build_fe_config(*prog, 0u, fe_cfg);

    constexpr uint32_t kVsPrefix[16] = {
        0x00380150u, 0x00000000u, 0x00000000u, 0x0008010Fu,
        0x0008014Cu, 0x00100150u, 0x00384154u, 0x0004021Fu,
        0x0008414Cu, 0x00000000u, 0x00000000u, 0x0008422Fu,
        0x0008814Cu, 0x00000000u, 0x00000000u, 0x0008423Fu,
    };
    constexpr uint32_t kVsFloatConsts[8] = {
        0x3F800000u, 0x3F800000u, 0x3F800000u, 0x3F800000u,
        0x49400000u, 0x49400000u, 0x00000000u, 0x00000000u,
    };
    constexpr uint32_t kVsIntConsts[4] = {0u, 0u, 0u, 0u};

    uint32_t vs_prog[4u * (4u + kPsMaxVaryings)]{};
    __builtin_memcpy(vs_prog, kVsPrefix, sizeof(kVsPrefix));
    for (uint32_t i = 0; i < prog->varying_count; ++i) {
        uint32_t* rec = vs_prog + 16u + i * 4u;
        rec[0] = 0x0008C14Cu + i * 0x00004000u;
        rec[3] = (0x00080280u + i * 0x10u) | ((1u << prog->varying_width[i]) - 1u);
    }
    const uint32_t vs_ctl[1] = {0x60800000u | (3u + prog->varying_count)};

    uint32_t vtx_dw = 6u;
    for (uint32_t i = 0; i < prog->varying_count; ++i) vtx_dw += prog->varying_width[i];
    const uint32_t max_verts_chunk = ((kStagingDwords - 1024u) / vtx_dw) / 3u * 3u;
    if (max_verts_chunk < 3u) return false;

    uint32_t v = 0u;
    while (v + 3u <= batch.verts) {
        uint32_t chunk = batch.verts - v;
        chunk -= chunk % 3u;
        if (chunk > max_verts_chunk) chunk = max_verts_chunk;

        uint32_t* p = d->staging;
        const uint32_t pre_sync[2] = {kReg2dSync, 0x00800000u};
        emit_h0(p, pre_sync, 1u);
        if (st.count_samples && d->active_query) emit_occlusion_reset(p);
        emit_h2(p, 0x440u, 0x0000043Cu, 0x00010000u, dst_state, dst_n);
        for (uint32_t u = 0; u < tex_units; ++u) {
            if (st.tex[1][u].bound()) emit_texture_unit(p, u, st.tex[1][u]);
        }
        emit_h2(p, 0x440u, 0x0000043Cu, 0x00010000u, common, common_n);
        emit_h2(p, 0x440u, 0x0000043Cu, 0xFE020000u, fe_cfg, 10u);

        uint32_t raster[40]{};
        const uint32_t raster_n = build_raster_state(*prog, chunk, raster);
        emit_h2(p, 0x440u, 0x0000043Cu, 0x00040000u, raster, raster_n);

        if (prog->constant_count > 0u) {
            const uint32_t first = (prog->constant_count < 16u) ? prog->constant_count : 16u;
            emit_h3(p, 0x22030000u, ps_consts, first * 4u);
            if (prog->constant_count > 16u) emit_h3(p, 0x22030080u, ps_consts + 64u, (prog->constant_count - 16u) * 4u);
        }
        emit_h3(p, 0x32030400u, kVsFloatConsts, 8u);
        emit_h2(p, 0x440u, 0x0000043Cu, 0x33030000u, kVsIntConsts, 4u);
        emit_h2(p, 0x440u, 0x0000043Cu, 0x00010000u, clip, 4u);
        emit_h2(p, 0x440u, 0x0000043Cu, 0x31030000u, vs_prog, 4u * (4u + prog->varying_count));
        emit_h2(p, 0x440u, 0x0000043Cu, 0x00040000u, vs_ctl, 1u);

        if (prog->depth_output) {
            const uint32_t misc_z[1] = {0x8A820000u};
            emit_h2(p, 0x440u, 0x0000043Cu, 0x00010000u, misc_z, 1u);
        } else if (prog->position_used) {
            const uint32_t misc_loc[1] = {0x8A020000u};
            emit_h2(p, 0x440u, 0x0000043Cu, 0x00010000u, misc_loc, 1u);
        }
        emit_h2(p, 0x440u, 0x0000043Cu, 0x00010000u, prog->controls, 12u);
        emit_h3(p, 0x20030000u, &prog->alu[0][0], prog->alu_count * 4u);
        if (prog->tau_count > 0u) emit_h3(p, 0x21030000u, prog->tau, prog->tau_count);

        while ((reinterpret_cast<uintptr_t>(p) & 15u) != 0u) *p++ = 0xCC000000u;
        uint32_t* vhdr = p;
        p += 4u;
        for (uint32_t i = 0; i < chunk; ++i) {
            const tnl::Vertex& vx = batch.vertex(v + i);
            *p++ = f2u(vx.x); *p++ = f2u(vx.y); *p++ = f2u(vx.z); *p++ = f2u(vx.rhw);
            *p++ = tnl::color_with_spec(vx); *p++ = 0u;
            for (uint32_t u = 0; u < prog->varying_count; ++u) {
                const float* tc = batch.tex(v + i, prog->varying_logical[u]);
                for (uint32_t c = 0; c < prog->varying_width[u]; ++c) *p++ = f2u(tc ? tc[c] : 0.0f);
            }
        }
        vhdr[0] = 0xFE03043Cu;
        vhdr[1] = static_cast<uint32_t>(p - vhdr - 4u);
        vhdr[2] = 0x00000000u;
        vhdr[3] = 0xCC000000u;

        if (st.count_samples && d->active_query) {
            const uint32_t qaddr = d->query_vram + d->active_query->slot * 16u;
            emit_occlusion_snapshot(p, qaddr);
        }
        emit_3d_tail(*d, p);
        if (!submit_segment(*d, p, false)) return false;
        v += chunk;
    }
    return true;
}

// ===========================================================================
// Hardware Occlusion Queries (PPC type 0x17 HZOcclusionCNT in SL memory)
// ===========================================================================
gpu::pipe::Query* pipe_query_create(FbDev* self, abi::PipeQueryType type, uint32_t) {
    Chrome9Dev* d = dev_of(self);
    if (type != abi::PipeQueryType::kSamplesPassed || !d->ring_ready) return nullptr;
    for (uint32_t i = 0; i < kMaxQueries; ++i) {
        if (!d->queries[i].in_use) {
            d->queries[i] = Chrome9Query{};
            d->queries[i].in_use = true;
            d->queries[i].slot = i;
            return reinterpret_cast<gpu::pipe::Query*>(&d->queries[i]);
        }
    }
    return nullptr;
}

void pipe_query_destroy(FbDev* self, gpu::pipe::Query* q) {
    Chrome9Dev* d = dev_of(self);
    if (!q) return;
    auto* cq = reinterpret_cast<Chrome9Query*>(q);
    if (d->active_query == cq) d->active_query = nullptr;
    cq->in_use = false;
}

bool pipe_query_begin(FbDev* self, gpu::pipe::Query* q) {
    Chrome9Dev* d = dev_of(self);
    if (!q) return false;
    auto* cq = reinterpret_cast<Chrome9Query*>(q);
    cq->active = true;
    cq->ended  = false;
    cq->accum  = 0u;
    auto* slot = reinterpret_cast<volatile uint32_t*>(d->vram + d->query_vram + cq->slot * 16u);
    slot[0] = 0u;
    slot[1] = 0u;
    io_barrier();
    d->active_query = cq;
    return true;
}

bool pipe_query_end(FbDev* self, gpu::pipe::Query* q) {
    Chrome9Dev* d = dev_of(self);
    if (!q) return false;
    auto* cq = reinterpret_cast<Chrome9Query*>(q);
    cq->active = false;
    cq->ended  = true;
    cq->fence  = hw_fence(self);
    if (d->active_query == cq) d->active_query = nullptr;
    return true;
}

QueryState pipe_query_result(FbDev* self, gpu::pipe::Query* q, bool wait, uint64_t& value) {
    Chrome9Dev* d = dev_of(self);
    if (!q) return QueryState::kLost;
    auto* cq = reinterpret_cast<Chrome9Query*>(q);
    if (!cq->ended) return QueryState::kPending;
    if (!hw_fence_passed(self, cq->fence)) {
        if (!wait) return QueryState::kPending;
        hw_wait_idle(self);
    }
    const auto* slot = reinterpret_cast<const volatile uint32_t*>(d->vram + d->query_vram + cq->slot * 16u);
    value = abi::le32_to_cpu(slot[0]);
    return QueryState::kReady;
}

} // namespace fb::chrome9
