// ARM Mali-400 (Utgard) PP render state, blend, and texture descriptor packing
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "abi/drm.h"
#include "abi/endian.h"
#include "core/pipe.h"
#include "drivers/mali-400/pp_codegen.h"
#include "drivers/mali-400/pp_lower.h"

namespace fb::pp {

// Mali-400 Blend Func (Mesa Lima common.xml)
constexpr uint32_t kBlendSub    = 0u;
constexpr uint32_t kBlendRevSub = 1u;
constexpr uint32_t kBlendAdd    = 2u;
constexpr uint32_t kBlendLogic  = 3u;
constexpr uint32_t kBlendMin    = 4u;
constexpr uint32_t kBlendMax    = 5u;

// Mali-400 Blend Factors
constexpr uint32_t kFactorSrcColor        = 0u;
constexpr uint32_t kFactorDstColor        = 1u;
constexpr uint32_t kFactorConstColor      = 2u;
constexpr uint32_t kFactorZero            = 3u;
constexpr uint32_t kFactorSrcAlphaSat     = 4u;
constexpr uint32_t kFactorInvSrcColor     = 8u;
constexpr uint32_t kFactorInvDstColor     = 9u;
constexpr uint32_t kFactorInvConstColor   = 10u;
constexpr uint32_t kFactorOne             = 11u;
constexpr uint32_t kFactorSrcAlpha        = 16u;
constexpr uint32_t kFactorDstAlpha        = 17u;
constexpr uint32_t kFactorConstAlpha      = 18u;
constexpr uint32_t kFactorInvSrcAlpha     = 24u;
constexpr uint32_t kFactorInvDstAlpha     = 25u;
constexpr uint32_t kFactorInvConstAlpha   = 26u;

inline bool map_blend_func(abi::PipeBlendEq eq, uint32_t& out) {
    switch (eq) {
    case abi::PipeBlendEq::kAdd:             out = kBlendAdd; return true;
    case abi::PipeBlendEq::kSubtract:        out = kBlendSub; return true;
    case abi::PipeBlendEq::kReverseSubtract: out = kBlendRevSub; return true;
    case abi::PipeBlendEq::kMin:             out = kBlendMin; return true;
    case abi::PipeBlendEq::kMax:             out = kBlendMax; return true;
    default:                                 return false;
    }
}

inline bool map_blend_factor(abi::PipeBlendFactor f, bool alpha_chan, uint32_t& out) {
    uint32_t v = 0u;
    switch (f) {
    case abi::PipeBlendFactor::kZero:               v = kFactorZero; break;
    case abi::PipeBlendFactor::kOne:                v = kFactorOne; break;
    case abi::PipeBlendFactor::kSrcColor:           v = kFactorSrcColor; break;
    case abi::PipeBlendFactor::kOneMinusSrcColor:   v = kFactorInvSrcColor; break;
    case abi::PipeBlendFactor::kDstColor:           v = kFactorDstColor; break;
    case abi::PipeBlendFactor::kOneMinusDstColor:   v = kFactorInvDstColor; break;
    case abi::PipeBlendFactor::kSrcAlpha:           v = kFactorSrcAlpha; break;
    case abi::PipeBlendFactor::kOneMinusSrcAlpha:   v = kFactorInvSrcAlpha; break;
    case abi::PipeBlendFactor::kDstAlpha:           v = kFactorDstAlpha; break;
    case abi::PipeBlendFactor::kOneMinusDstAlpha:   v = kFactorInvDstAlpha; break;
    case abi::PipeBlendFactor::kConstColor:         v = kFactorConstColor; break;
    case abi::PipeBlendFactor::kOneMinusConstColor: v = kFactorInvConstColor; break;
    case abi::PipeBlendFactor::kConstAlpha:         v = kFactorConstAlpha; break;
    case abi::PipeBlendFactor::kOneMinusConstAlpha: v = kFactorInvConstAlpha; break;
    case abi::PipeBlendFactor::kSrcAlphaSaturate:
        v = alpha_chan ? kFactorOne : kFactorSrcAlphaSat;
        break;
    default:
        return false;
    }
    out = alpha_chan ? (v & 0xFu) : v;
    return true;
}

inline uint8_t to_unorm8(float f) {
    if (f <= 0.0f) return 0u;
    if (f >= 1.0f) return 255u;
    return static_cast<uint8_t>(f * 255.0f + 0.5f);
}

inline uint16_t to_unorm16(float f) {
    if (f <= 0.0f) return 0u;
    if (f >= 1.0f) return 65535u;
    return static_cast<uint16_t>(f * 65535.0f + 0.5f);
}

// Pack Mali-400 PP render state words 0..2 for blend color, blend equation/factors, and color mask.
inline bool pack_blend_words(const gpu::pipe::Blend& b, const float blend_color[4], uint32_t out_w[3]) {
    if (b.logic || b.dual_source()) return false;
    const uint32_t cb = to_unorm8(blend_color[2]);
    const uint32_t cg = to_unorm8(blend_color[1]);
    const uint32_t cr = to_unorm8(blend_color[0]);
    const uint32_t ca = to_unorm8(blend_color[3]);
    out_w[0] = cb | (cg << 16);
    out_w[1] = cr | (ca << 16);

    const uint32_t mask = uint32_t(b.color_mask & 0xFu);
    if (!b.enable) {
        const uint32_t replace = (kFactorZero << 20) | (kFactorOne << 16) |
                                 (kFactorZero << 11) | (kFactorOne << 6) |
                                 (kBlendAdd << 3) | kBlendAdd;
        out_w[2] = (mask << 28) | (0xCu << 24) | replace;
        return true;
    }

    uint32_t f_rgb = 0u, f_a = 0u, s_rgb = 0u, d_rgb = 0u, s_a = 0u, d_a = 0u;
    if (!map_blend_func(b.eq_rgb, f_rgb) || !map_blend_func(b.eq_a, f_a)) return false;
    if (!map_blend_factor(b.src_rgb, false, s_rgb) || !map_blend_factor(b.dst_rgb, false, d_rgb)) return false;
    if (!map_blend_factor(b.src_a, true, s_a) || !map_blend_factor(b.dst_a, true, d_a)) return false;

    if (b.eq_rgb == abi::PipeBlendEq::kMin || b.eq_rgb == abi::PipeBlendEq::kMax) {
        s_rgb = kFactorOne;
        d_rgb = kFactorZero;
    }
    if (b.eq_a == abi::PipeBlendEq::kMin || b.eq_a == abi::PipeBlendEq::kMax) {
        s_a = kFactorOne;
        d_a = kFactorZero;
    }

    out_w[2] = (mask << 28) | (0xCu << 24) |
               (d_a << 20) | (s_a << 16) |
               (d_rgb << 11) | (s_rgb << 6) |
               (f_a << 3) | f_rgb;
    return true;
}

// Compute Mali-400 PP uniform_count encoding from byte size of FP16 uniform buffer (Lima lima_draw.c).
inline uint32_t encode_uniform_count(uint32_t bytes) {
    if (bytes < 8u) return 0u;
    uint32_t q = bytes >> 3;
    uint32_t lb = 0u;
    while (q > 1u) { q >>= 1; ++lb; }
    const uint32_t rem_mask = (1u << (lb + 3u)) - 1u;
    if (bytes & rem_mask) ++lb;
    return lb > 0xFu ? 0xFu : lb;
}

// Fixed-function GL stores the rounded UNORM8 alpha reference as a float.
// Read it for each draw, since changing glAlphaFunc's reference reuses the shader.
inline bool alpha_reference(const CompiledFragment& fs, const gpu::pipe::State& st, uint8_t& ref) {
    ref = 0;
    if (fs.alpha_func == abi::PipeCompare::kAlways) return true;
    const auto& cb = st.cb[gpu::pipe::kStageFs][0];
    if (!cb.cpu || fs.alpha_word >= cb.bytes / 4u) return false;
    const auto bits = abi::rd_le32(cb.cpu + fs.alpha_word * 4u);
    const float f = __builtin_bit_cast(float, bits);
    if (!(f >= 0.0f && f <= 255.0f) || float(uint8_t(f)) != f) return false;
    ref = uint8_t(f);
    return true;
}

struct RenderStateConfig {
    gpu::pipe::Blend blend{};
    float            blend_color[4]{};
    abi::PipeCompare depth_func = abi::PipeCompare::kAlways;
    bool             depth_write = false;
    uint32_t         shader_va = 0u;
    uint32_t         first_instr_words = 3u;
    uint32_t         varying_count = 1u;
    uint32_t         varyings_va = 0u;
    uint32_t         uniform_ptrs_va = 0u;
    uint32_t         uniform_bytes = 0u;
    uint32_t         tex_ptrs_va = 0u;
    uint32_t         sampler_count = 0u;
    abi::PipeCompare alpha_func = abi::PipeCompare::kAlways;
    uint8_t          alpha_ref = 0;
    bool             uses_discard = false;
};

// Pack all 16 little-endian words of a Mali-400 PP Render State Descriptor.
inline bool pack_render_state(const RenderStateConfig& c, uint32_t state_le[16]) {
    if (c.sampler_count > kMaxTextures || (c.sampler_count && !c.tex_ptrs_va)) return false;
    uint32_t bw[3]{};
    if (!pack_blend_words(c.blend, c.blend_color, bw)) return false;

    const bool has_uniforms = (c.uniform_bytes > 0u && c.uniform_ptrs_va != 0u);
    const bool has_samplers = (c.sampler_count > 0u && c.tex_ptrs_va != 0u);
    const bool early_z = !c.uses_discard && c.alpha_func == abi::PipeCompare::kAlways;
    const bool pixel_kill = !c.blend.enable && (c.blend.color_mask == 0xFu) && early_z;
    const uint32_t var_stride_qwords = (c.varying_count * 16u) / 8u;

    uint32_t w[16]{};
    w[0] = bw[0];
    w[1] = bw[1];
    w[2] = bw[2];
    w[3] = uint32_t(c.depth_write) | (uint32_t(c.depth_func) << 1) | (3u << 4);
    w[4] = 0xFFFF0000u; // viewport near=0, far=1 (UNORM16)
    w[5] = 7u;          // stencil front ALWAYS
    w[6] = 7u;          // stencil back ALWAYS
    w[7] = uint32_t(c.alpha_ref) << 16;
    w[8] = 0xF000u | (2u << 10) | uint32_t(c.alpha_func); // sample_mask=0xF, draw_mode=Triangles(2)
    w[9] = (c.shader_va & ~31u) | (c.first_instr_words & 31u);
    w[10] = 0u; // all varyings Vec4 FP32 (0)
    w[11] = has_uniforms ? ((c.uniform_ptrs_va & ~15u) | encode_uniform_count(c.uniform_bytes)) : 0u;
    w[12] = has_samplers ? (c.tex_ptrs_va & ~15u) : 0u;
    w[13] = (var_stride_qwords & 0x1Fu)
          | (has_samplers ? (1u << 5) : 0u)
          | (has_uniforms ? (1u << 7) : 0u)
          | (early_z ? (1u << 9) : 0u)
          | (pixel_kill ? (1u << 12) : 0u)
          | ((c.sampler_count & 0x3FFFu) << 14);
    w[14] = has_uniforms ? (1u << 16) : 0u;
    w[15] = c.varyings_va & ~15u;

    for (unsigned i = 0; i < 16u; ++i) state_le[i] = abi::cpu_to_le32(w[i]);
    return true;
}

inline uint32_t map_tex_wrap(abi::PipeWrap w) {
    switch (w) {
    case abi::PipeWrap::kRepeat:            return 0u;
    case abi::PipeWrap::kClampToEdge:       return 1u;
    case abi::PipeWrap::kClamp:             return 2u;
    case abi::PipeWrap::kClampToBorder:     return 3u;
    case abi::PipeWrap::kMirroredRepeat:    return 4u;
    case abi::PipeWrap::kMirrorClampToEdge: return 5u;
    default:                                return 1u;
    }
}

// Pack a 64-byte Mali-400 linear 2D Texture Descriptor (common.xml "Texture Descriptor").
// tex_va must be 256-byte aligned; pixel data is RGBA8888 (swap_rb=true) or BGRA8888 (swap_rb=false).
inline void pack_texture_desc(uint32_t desc_le[16], uint32_t tex_va, uint32_t width, uint32_t height,
                              uint32_t pitch, const gpu::pipe::Sampler& samp, bool swap_rb = true) {
    uint32_t w[16]{};
    constexpr uint32_t kFmtRgba8888 = 0x16u;
    const bool min_n = (samp.min == abi::PipeFilter::kNearest);
    const bool mag_n = (samp.mag == abi::PipeFilter::kNearest);
    const uint32_t ws = map_tex_wrap(samp.wrap[0]);
    const uint32_t wt = map_tex_wrap(samp.wrap[1]);
    const uint32_t wr = map_tex_wrap(samp.wrap[2]);
    const uint32_t br = to_unorm16(samp.border[0]);
    const uint32_t bg = to_unorm16(samp.border[1]);
    const uint32_t bb = to_unorm16(samp.border[2]);
    const uint32_t ba = to_unorm16(samp.border[3]);

    w[0] = kFmtRgba8888 | (swap_rb ? (1u << 7) : 0u) | ((pitch & 0x7FFFu) << 16);
    w[1] = (samp.unnormalized ? (1u << 7) : 0u) | (1u << 10); // Sampler Dim = 2D (1)
    w[2] = (1u << 8) // Has Stride
         | (min_n ? (1u << 11) : 0u)
         | (mag_n ? (1u << 12) : 0u)
         | (ws << 13) | (wt << 16) | (wr << 19)
         | ((width & 0x3FFu) << 22);
    w[3] = ((width >> 10) & 7u) | ((height & 0x1FFFu) << 3) | (1u << 16) | (br << 29);
    w[4] = (br >> 3) | (bg << 13) | (bb << 29);
    w[5] = (bb >> 3) | (ba << 13);
    w[6] = ((tex_va >> 6) & 3u) << 30; // Layout = Linear (0), Mip0 low 2 bits
    w[7] = tex_va >> 8;

    for (unsigned i = 0; i < 16u; ++i) desc_le[i] = abi::cpu_to_le32(w[i]);
}

// Interleave the low four bits of (x XOR y) and y within a 16x16 tile.
constexpr unsigned tile_index(unsigned x, unsigned y) {
    auto spread = [](unsigned n) {
        n = (n | (n << 2)) & 0x33u;
        return (n | (n << 1)) & 0x55u;
    };
    return spread(x ^ y) | (spread(y) << 1);
}

// Each mip address occupies 26 bits beginning at descriptor bit 222.
// The level-zero address is already installed by pack_texture_desc.
inline void mip_address(uint32_t desc[16], unsigned level, uint32_t va) {
    const unsigned bit = 222u + level * 26u;
    const unsigned word = bit / 32u, shift = bit % 32u;
    const uint32_t addr = va >> 6;
    desc[word] |= abi::cpu_to_le32(addr << shift);
    if (shift > 6u) desc[word + 1] |= abi::cpu_to_le32(addr >> (32u - shift));
}

} // namespace fb::pp
