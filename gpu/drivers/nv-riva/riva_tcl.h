// What the celsius (NV1x) and kelvin (NV2x) classes share: texture, target and blend codes, and the register combiner
// stages of the GL texture environments as nouveau_vieux nv10/nv20 set them up (rnndb nv_3ddefs.xml:241-343)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/drm.h"
#include "core/shader/fmath.h"
#include "drivers/nv-riva/riva_internal.h"
#include "drivers/nv-riva/riva_tcl_regs.h"

namespace fb::riva {

namespace tcl {

inline uint32_t tex_code(abi::PipeFmt f) {
    switch (f) {
    case abi::PipeFmt::kB8G8R8A8Unorm: return kTfA8R8G8B8;
    case abi::PipeFmt::kB5G6R5Unorm: return kTfR5G6B5;
    case abi::PipeFmt::kB4G4R4A4Unorm: return kTfA4R4G4B4;
    case abi::PipeFmt::kB5G5R5A1Unorm: return kTfA1R5G5B5;
    default: return 0;
    }
}
inline uint32_t rt_code(abi::PipeFmt f) { return f == abi::PipeFmt::kB8G8R8A8Unorm ? kRtA8R8G8B8 : f == abi::PipeFmt::kB5G6R5Unorm ? kRtR5G6B5 : 0; }

inline uint32_t blend_code(abi::PipeBlendFactor f) {
    using F = abi::PipeBlendFactor;
    switch (f) {
    case F::kZero: return 0;
    case F::kOne: return 1;
    case F::kSrcColor: return 0x300;
    case F::kOneMinusSrcColor: return 0x301;
    case F::kSrcAlpha: return 0x302;
    case F::kOneMinusSrcAlpha: return 0x303;
    case F::kDstAlpha: return 0x304;
    case F::kOneMinusDstAlpha: return 0x305;
    case F::kDstColor: return 0x306;
    case F::kOneMinusDstColor: return 0x307;
    case F::kSrcAlphaSaturate: return 0x308;
    case F::kConstColor: return 0x8001;
    case F::kOneMinusConstColor: return 0x8002;
    case F::kConstAlpha: return 0x8003;
    case F::kOneMinusConstAlpha: return 0x8004;
    default: return ~0u;
    }
}
constexpr uint32_t kBlendFactors = (1u << 14) - 1; // kZero to kOneMinusConstAlpha
constexpr uint32_t kSrcFactors = kBlendFactors | 1u << static_cast<uint32_t>(abi::PipeBlendFactor::kSrcAlphaSaturate);

// The immediate vertex methods of a class
struct VtxMethods {
    uint32_t begin_end, col, col2, fog, pos;
    uint32_t (*tex)(uint32_t unit);
};

// Triangles of window positions times w, which identity matrices leave so: the engine divides and interpolates with w;
// units: those with coordinates, zmax: the largest depth value
inline void draw_tris(RivaDev* d, const VtxMethods& mt, uint32_t units, bool fog, float zmax, const tnl::Batch& b) {
    namespace fm = gpu::fmath;
    push1(d, kSc3d, mt.begin_end, kBeginTriangles);
    const uint32_t tris = b.verts / 3;
    // Kelvin keeps current attributes until they change. Establish both
    // colors at the start of each batch, then send only changed values.
    uint32_t last_color = 0, last_spec = 0;
    const bool retain = is_kelvin(d);
    for (uint32_t i = 0; i < 3 * tris; ++i) {
        const tnl::Vertex& v = b.vertex(i);
        const uint32_t a = v.argb, s = v.spec;
        if (!retain || !i || a != last_color) push1(d, kSc3d, mt.col, (a & 0xff00ff00u) | (a >> 16 & 0xffu) | (a & 0xffu) << 16);
        if (!retain || !i || (s & 0xffffffu) != last_spec) push1(d, kSc3d, mt.col2, (s >> 16 & 0xffu) | (s & 0xff00u) | (s & 0xffu) << 16);
        last_color = a, last_spec = s & 0xffffffu;
        for (uint32_t u = 0; units >> u; ++u)
            if (units >> u & 1u) {
                uint32_t q[4] = {0, 0, 0, fm::bits(1.0f)};
                if (u < b.units) {
                    const float* t = b.tex(i, u);
                    for (uint32_t k = 0; k < 4; ++k) q[k] = fm::bits(t[k]);
                }
                push(d, kSc3d, mt.tex(u), q, 4);
            }
        if (fog) push1(d, kSc3d, mt.fog, fm::bits(1.0f - static_cast<float>(s >> 24) / 255.0f));
        const float w = v.rhw > 0.0f ? 1.0f / v.rhw : 65536.0f;
        const uint32_t p[4] = {fm::bits(v.x * w), fm::bits(v.y * w), fm::bits(fm::clamp(v.z, 0.0f, 1.0f) * zmax * w), fm::bits(w)};
        push(d, kSc3d, mt.pos, p, 4);
    }
    push1(d, kSc3d, mt.begin_end, kBeginStop);
    d->triangles += tris;
}

} // namespace tcl

namespace rc {

// The stage of one unit; constant: the register its environment colour is in
struct Combiner {
    uint32_t unit, units, constant;
    bool ok = true;
    uint32_t source(uint32_t src) {
        using abi::PipeEnvSrc;
        switch (static_cast<PipeEnvSrc>(src)) {
        case PipeEnvSrc::kTexture: return tcl::kRcTexture0 + unit;
        case PipeEnvSrc::kConstant: return constant;
        case PipeEnvSrc::kPrimary: return tcl::kRcPrimary;
        case PipeEnvSrc::kPrevious: return unit ? tcl::kRcSpare0 : tcl::kRcPrimary;
        default:
            if (src >= static_cast<uint32_t>(PipeEnvSrc::kTexture0) && src < static_cast<uint32_t>(PipeEnvSrc::kTexture0) + units)
                return tcl::kRcTexture0 + src - static_cast<uint32_t>(PipeEnvSrc::kTexture0);
            return ok = false, tcl::kRcZero;
        }
    }
    // An argument: inverted for 1 - x (invert), or expanded to [-1, 1] (normalize)
    uint32_t arg(const uint32_t* src, const uint32_t* opnd, uint32_t i, bool alpha, bool invert, bool normalize) {
        const uint32_t o = opnd[i] & 3u;
        const bool neg = (o & 1u) != invert;
        const uint32_t map = normalize ? (neg ? tcl::kRcExpandNegate : tcl::kRcExpand) : (neg ? tcl::kRcInvert : tcl::kRcIdentity);
        return source(src[i]) | (alpha || o >= 2 ? tcl::kRcAlpha : 0u) | map;
    }
    static constexpr uint32_t one(bool negative) { return tcl::kRcZero | (negative ? tcl::kRcExpand : tcl::kRcInvert); }
    // Inputs and output of one portion, the result in spare0; ok false for an operation the stage has not
    void build(uint32_t op, const uint32_t* src, const uint32_t* opnd, uint32_t shift, bool alpha, uint32_t& in, uint32_t& out) {
        using abi::PipeEnvOp;
        uint32_t a = arg(src, opnd, 0, alpha, false, false), b = one(false), c = tcl::kRcZero, d = tcl::kRcZero;
        out = tcl::kRcSpare0 << tcl::kRcOutAbShift;
        switch (static_cast<PipeEnvOp>(op)) {
        case PipeEnvOp::kReplace: break;
        case PipeEnvOp::kModulate: b = arg(src, opnd, 1, alpha, false, false); break;
        case PipeEnvOp::kAdd:
        case PipeEnvOp::kAddSigned:
            c = arg(src, opnd, 1, alpha, false, false), d = one(false);
            out = tcl::kRcSpare0 << tcl::kRcOutSumShift | (static_cast<PipeEnvOp>(op) == PipeEnvOp::kAddSigned ? tcl::kRcBias : 0u);
            break;
        case PipeEnvOp::kInterpolate:
            b = arg(src, opnd, 2, alpha, false, false), c = arg(src, opnd, 1, alpha, false, false), d = arg(src, opnd, 2, alpha, true, false);
            out = tcl::kRcSpare0 << tcl::kRcOutSumShift;
            break;
        case PipeEnvOp::kSubtract:
            c = arg(src, opnd, 1, alpha, false, false), d = one(true);
            out = tcl::kRcSpare0 << tcl::kRcOutSumShift;
            break;
        case PipeEnvOp::kDot3Rgb:
        case PipeEnvOp::kDot3Rgba:
            if (alpha) ok = false;
            a = arg(src, opnd, 0, false, false, true), b = arg(src, opnd, 1, false, false, true);
            out |= tcl::kRcAbDot;
            break;
        default: ok = false; break;
        }
        if (shift > 2) ok = false;
        out |= shift == 2 ? tcl::kRcScale4 : shift == 1 ? tcl::kRcScale2 : 0u;
        in = a << tcl::kRcShiftA | b << tcl::kRcShiftB | c << tcl::kRcShiftC | d << tcl::kRcShiftD;
    }
    // A stage that passes the previous colour on to spare0
    static void pass(bool first, uint32_t& in_rgb, uint32_t& out_rgb, uint32_t& in_a, uint32_t& out_a) {
        const uint32_t prev = first ? tcl::kRcPrimary : tcl::kRcSpare0;
        in_rgb = prev << tcl::kRcShiftA | one(false) << tcl::kRcShiftB;
        in_a = (prev | tcl::kRcAlpha) << tcl::kRcShiftA | one(false) << tcl::kRcShiftB;
        out_rgb = out_a = tcl::kRcSpare0 << tcl::kRcOutAbShift;
    }
};

// The final combiner x = A * B + (1 - A) * C + D, alpha G: fog between spare0 (with the secondary colour) and the fog
// colour; g: the register alpha comes from (spare0, or its blue)
inline void final_words(bool fog, bool sum, uint32_t g, uint32_t out[2]) {
    using namespace tcl;
    const uint32_t a = fog ? kRcFog | kRcAlpha : Combiner::one(false), c = fog ? kRcFog : kRcZero;
    const uint32_t b = sum ? kRcSpare0PlusSecondary : kRcSpare0;
    out[0] = a << kRcShiftA | b << kRcShiftB | c << kRcShiftC;
    out[1] = g << kRcShiftC | (sum ? kRcFinalClampSum : 0u);
}

} // namespace rc
} // namespace fb::riva
