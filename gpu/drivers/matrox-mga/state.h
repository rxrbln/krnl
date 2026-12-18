// Fixed-function state of the pipe commands as Matrox MGA register values
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/fmath.h"
#include "drivers/common/tnl.h"
#include "drivers/fb_drv.h"

namespace fb::mga {

namespace pipe = gpu::pipe;
namespace fm = gpu::fmath;
using abi::PipeEnvOp;
using abi::PipeEnvOperand;
using abi::PipeEnvSrc;
using abi::PipeFmt;

inline void note(const FbDev* dev, const char* mode) {
    if (dev->mode_missing) dev->mode_missing(dev, mode);
}
inline uint32_t unorm8(float v) { return static_cast<uint32_t>(static_cast<int32_t>(fm::clamp(v, 0.0f, 1.0f) * 255.0f + 0.5f)); }

// TEXCTL, TEXCTL2
constexpr uint32_t kTcClampV = 1u << 27, kTcClampU = 1u << 28, kTcModulate = 1u << 29;
constexpr uint32_t kTc2DecalBlend = 1u << 0, kTc2Idecal = 1u << 1, kTc2DecalDis = 1u << 2, kTc2KeyTransDis = 1u << 4,
                   kTc2Border = 1u << 5, kTc2Specular = 1u << 6, kTc2Dual = 1u << 7, kTc2Magic = 1u << 15,
                   kTc2BumpEn = 1u << 21, kTc2Map1 = 1u << 31;
// ALPHACTRL alpha select
constexpr uint32_t kAselTexture = 0, kAselDiffuse = 1u << 24, kAselModulated = 2u << 24;

// TDUALSTAGE0/1. Colour: arg1 is the texture, arg2 another source, each optionally as its alpha and inverted; a scalar
// takes the place of either in the multiplier, which can feed the adder.
enum : uint32_t {
    kTdArg2Diffuse = 0, kTdArg2Fcol = 2, kTdArg2Prev = 3,
    kTdScaleDiffuse = 0, kTdScaleFcol = 4, kTdScaleTexture = 8, kTdScalePrev = 0x10,
    kTdArg1Alpha = 0x20, kTdArg1Inv = 0x40, kTdArg2Alpha = 0x80, kTdArg2Inv = 0x100,
    kTdScale1Inv = 0x200, kTdScale2Inv = 0x400, kTdArg1Scale = 0x800, kTdArg2Scale = 0x1000,
    kTdAdd1Mul = 0x2000, kTdAdd2Mul = 0x4000, kTdMul2x = 0x8000, kTdMul4x = 0x10000,
    kTdAddAdd = 0x20000, kTdAdd2x = 0x40000, kTdAddBias = 0x80000, kTdBlend = 0x100000,
    kTdSelArg2 = 0x200000, kTdSelAdd = 0x400000, kTdSelMul = 0x600000,
    kTdaArg1Inv = 0x800000, kTdaArg2Fcol = 0x1000000, kTdaArg2Prev = 0x3000000, kTdaArg2Inv = 0x4000000,
    kTdaAdd = 0x8000000, kTdaAddBias = 0x10000000, kTdaAdd2x = 0x20000000, kTdaMul2x = 0x10000000, kTdaMul4x = 0x20000000,
    kTdaSelArg2 = 0x40000000, kTdaSelAdd = 0x80000000, kTdaSelMul = 0xC0000000,
};
constexpr uint32_t kTdPass = kTdArg2Prev | kTdSelArg2 | kTdaArg2Prev | kTdaSelArg2;

struct Combine {
    uint32_t stages = 0;    // texture stages, 0: untextured
    uint32_t unit[2] = {};  // of the state, for each stage
    uint32_t td[2] = {};    // G400: TDUALSTAGE0/1
    uint32_t fcol = 0;      // the one constant both share
    uint32_t ctl = 0, ctl2 = 0, alpha_sel = kAselDiffuse;
    bool double_color = false; // twice the vertex colour, G200 has no scale
    bool bump = false;         // G400/G450 EMBM: stage 0 perturbs stage 1 coordinates
    uint32_t bump_mat[4] = {}; // signed 2.6 fixed-point 2x2 bump matrix (M00, M01, M10, M11)
    uint32_t bump_scale = 0x40u, bump_offset = 0u;
};

inline uint32_t pack_bump_s2_6(float v) {
    const int32_t q = fm::iround(fm::clamp(v, -2.0f, 1.984375f) * 64.0f);
    return static_cast<uint32_t>(q) & 0xFFu;
}

// FCOL, claimed by component
struct Constant {
    uint32_t value = 0, used = 0;
    bool claim(uint32_t v, uint32_t mask) {
        if ((value ^ v) & used & mask) return false;
        return value = (value & ~mask) | (v & mask), used |= mask, true;
    }
};
inline uint32_t pack_constant(const float* c) {
    return unorm8(c[3]) << 24 | unorm8(c[0]) << 16 | unorm8(c[1]) << 8 | unorm8(c[2]);
}

// One stage of the G400 combiner
struct Stage {
    const abi::PipeTexEnv& e;
    uint32_t unit, index; // of the state and of the hardware
    bool primary;         // the diffuse colour is an input
    Constant& fcol;

    PipeEnvSrc source(uint32_t s) const {
        if (s == static_cast<uint32_t>(PipeEnvSrc::kTexture0) + unit) return PipeEnvSrc::kTexture;
        const auto src = static_cast<PipeEnvSrc>(s);
        return src == PipeEnvSrc::kPrevious && !index ? PipeEnvSrc::kPrimary : src;
    }
    enum Slot : uint8_t { kArg1, kArg2, kScale };
    bool color_arg(uint32_t i, Slot slot, uint32_t& bits, Constant& fc) const {
        const PipeEnvSrc src = source(e.src_rgb[i]);
        const uint32_t operand = e.operand_rgb[i];
        const bool inv = operand & 1u, alpha = operand >= static_cast<uint32_t>(PipeEnvOperand::kAlpha);
        const uint32_t c = pack_constant(e.constant);
        if (src >= PipeEnvSrc::kTexture0 || (src == PipeEnvSrc::kPrimary && !primary)) return false;
        if (slot == kScale) {
            const bool gray = src == PipeEnvSrc::kConstant && (c & 255u) == (c >> 8 & 255u) && (c & 255u) == (c >> 16 & 255u);
            if (!alpha && !gray) return false;
            if (src == PipeEnvSrc::kConstant && !fc.claim(alpha ? c : c << 24, 0xff000000u)) return false;
            bits |= inv ? kTdScale1Inv | kTdScale2Inv : 0u;
            bits |= src == PipeEnvSrc::kTexture ? kTdScaleTexture : src == PipeEnvSrc::kConstant ? kTdScaleFcol
                    : src == PipeEnvSrc::kPrevious ? kTdScalePrev : kTdScaleDiffuse;
            return true;
        }
        if ((src == PipeEnvSrc::kTexture) != (slot == kArg1)) return false;
        if (slot == kArg1) return bits |= (alpha ? kTdArg1Alpha : 0u) | (inv ? kTdArg1Inv : 0u), true;
        if (src == PipeEnvSrc::kConstant && !fc.claim(c, alpha ? 0xff000000u : 0xffffffu)) return false;
        bits |= (alpha ? kTdArg2Alpha : 0u) | (inv ? kTdArg2Inv : 0u);
        bits |= src == PipeEnvSrc::kConstant ? kTdArg2Fcol : src == PipeEnvSrc::kPrevious ? kTdArg2Prev : kTdArg2Diffuse;
        return true;
    }
    // Argument i in slot a, argument j in slot b, argument 2 as the scalar where the mode has three
    bool color_args(uint32_t n, uint32_t i, Slot a, uint32_t j, Slot b, uint32_t& bits) const {
        uint32_t r = 0;
        Constant fc = fcol;
        if (!color_arg(i, a, r, fc) || (n > 1 && !color_arg(j, b, r, fc)) || (n > 2 && !color_arg(2, kScale, r, fc))) return false;
        return bits = r, fcol = fc, true;
    }
    bool alpha_args(uint32_t n, uint32_t i, uint32_t j, uint32_t& bits) const { // i is arg1, j arg2; n 1: only j
        uint32_t r = 0;
        const auto inv = [&](uint32_t k) { return (e.operand_a[k] & 1u) != 0; };
        if (n > 1) {
            if (source(e.src_a[i]) != PipeEnvSrc::kTexture) return false;
            r |= inv(i) ? kTdaArg1Inv : 0u;
        }
        const PipeEnvSrc src = source(e.src_a[j]);
        if (src == PipeEnvSrc::kTexture || src >= PipeEnvSrc::kTexture0 || (src == PipeEnvSrc::kPrimary && !primary)) return false;
        if (src == PipeEnvSrc::kConstant && !fcol.claim(pack_constant(e.constant), 0xff000000u)) return false;
        r |= inv(j) ? kTdaArg2Inv : 0u;
        r |= src == PipeEnvSrc::kConstant ? kTdaArg2Fcol : src == PipeEnvSrc::kPrevious ? kTdaArg2Prev : 0u;
        return bits = r, true;
    }

    bool color(uint32_t& td, bool& dual, bool& scale) const {
        const uint32_t shift = e.shift_rgb;
        const auto op = static_cast<PipeEnvOp>(e.op_rgb);
        uint32_t r = 0;
        switch (op) {
        case PipeEnvOp::kReplace:
            scale |= shift != 0;
            if (color_args(1, 0, kArg1, 0, kArg1, r)) return td |= r, true;
            return color_args(1, 0, kArg2, 0, kArg2, r) && (td |= r | kTdSelArg2, true);
        case PipeEnvOp::kModulate:
            if (color_args(2, 0, kArg1, 1, kArg2, r) || color_args(2, 1, kArg1, 0, kArg2, r)) {
            } else if (color_args(2, 0, kArg1, 1, kScale, r) || color_args(2, 1, kArg1, 0, kScale, r)) {
                r |= kTdArg2Scale;
            } else if (color_args(2, 0, kArg2, 1, kScale, r) || color_args(2, 1, kArg2, 0, kScale, r)) {
                r |= kTdArg1Scale;
            } else {
                return false;
            }
            td |= r | kTdSelMul | (shift == 1 ? kTdMul2x : shift == 2 ? kTdMul4x : 0u);
            return true;
        case PipeEnvOp::kAdd:
        case PipeEnvOp::kAddSigned:
            if (!color_args(2, 0, kArg1, 1, kArg2, r) && !color_args(2, 1, kArg1, 0, kArg2, r)) return false;
            r |= kTdAddAdd | kTdSelAdd | (op == PipeEnvOp::kAddSigned ? kTdAddBias : 0u);
            break;
        case PipeEnvOp::kSubtract: // a - b = (1 - b) - (1 - a)
            if (color_args(2, 0, kArg1, 1, kArg2, r)) r |= kTdSelAdd;
            else if (color_args(2, 1, kArg1, 0, kArg2, r)) r = (r ^ (kTdArg1Inv | kTdArg2Inv)) | kTdSelAdd;
            else return false;
            break;
        case PipeEnvOp::kInterpolate: { // scale1 * arg2 + scale2 * arg1, with one of the two scalars inverted
            constexpr uint32_t kMix = kTdArg1Scale | kTdBlend | kTdAdd1Mul | kTdAdd2Mul | kTdAddAdd | kTdSelAdd;
            if (color_args(3, 0, kArg1, 1, kArg2, r)) r = (r | kMix) ^ kTdScale1Inv;
            else if (color_args(3, 1, kArg1, 0, kArg2, r)) r = ((r | kMix) ^ (kTdArg1Scale | kTdArg2Scale)) ^ kTdScale2Inv;
            else return false;
            dual = true;
            break;
        }
        default: return false;
        }
        scale |= shift > 1;
        td |= r | (shift ? kTdAdd2x : 0u);
        return true;
    }
    bool alpha(uint32_t& td, bool& scale) const {
        const uint32_t shift = e.shift_a;
        const auto op = static_cast<PipeEnvOp>(e.op_a);
        uint32_t r = 0;
        if (op == PipeEnvOp::kReplace) {
            scale |= shift != 0;
            if (source(e.src_a[0]) == PipeEnvSrc::kTexture) return td |= e.operand_a[0] & 1u ? kTdaArg1Inv : 0u, true;
            return alpha_args(1, 0, 0, r) && (td |= r | kTdaSelArg2, true);
        }
        const bool direct = alpha_args(2, 0, 1, r);
        if (!direct && !alpha_args(2, 1, 0, r)) return false;
        switch (op) {
        case PipeEnvOp::kModulate: td |= r | kTdaSelMul | (shift == 1 ? kTdaMul2x : shift == 2 ? kTdaMul4x : 0u); return true;
        case PipeEnvOp::kAdd: r |= kTdaAdd; break;
        case PipeEnvOp::kAddSigned: r |= kTdaAdd | kTdaAddBias; break;
        case PipeEnvOp::kSubtract: r ^= direct ? 0u : kTdaArg1Inv | kTdaArg2Inv; break;
        default: return false;
        }
        scale |= shift > 1;
        td |= r | kTdaSelAdd | (shift ? kTdaAdd2x : 0u);
        return true;
    }
};

// GL_BLEND: the constant times the texture colour plus the previous colour times one minus the texture colour
inline bool env_is_blend(const Stage& s) {
    const abi::PipeTexEnv& e = s.e;
    constexpr auto kColor = static_cast<uint32_t>(PipeEnvOperand::kColor);
    return e.op_rgb == static_cast<uint32_t>(PipeEnvOp::kInterpolate) && !e.shift_rgb && s.source(e.src_rgb[0]) == PipeEnvSrc::kConstant &&
           e.src_rgb[1] == static_cast<uint32_t>(PipeEnvSrc::kPrevious) && s.source(e.src_rgb[2]) == PipeEnvSrc::kTexture &&
           e.operand_rgb[0] == kColor && e.operand_rgb[1] == kColor && e.operand_rgb[2] == kColor;
}
inline bool alpha_is_blend(const Stage& s) {
    const abi::PipeTexEnv& e = s.e;
    constexpr auto kAlpha = static_cast<uint32_t>(PipeEnvOperand::kAlpha);
    return e.op_a == static_cast<uint32_t>(PipeEnvOp::kInterpolate) && !e.shift_a && s.source(e.src_a[0]) == PipeEnvSrc::kConstant &&
           e.src_a[1] == static_cast<uint32_t>(PipeEnvSrc::kPrevious) && s.source(e.src_a[2]) == PipeEnvSrc::kTexture &&
           e.operand_a[0] == kAlpha && e.operand_a[1] == kAlpha && e.operand_a[2] == kAlpha;
}

// The second stage of GL_BLEND adds the constant, as the scalar of the texture: one gray level
inline uint32_t blend_second(const FbDev* dev, const Stage& s, bool alpha_blend, uint32_t& fcol) {
    const uint32_t c = pack_constant(s.e.constant), r = c >> 16 & 255u, g = c >> 8 & 255u, b = c & 255u;
    if (r != g || g != b) note(dev, "coloured GL_BLEND constant");
    const uint32_t gray = (r + g + b + 1u) / 3u;
    uint32_t td = kTdArg2Prev | kTdaArg2Prev;
    if (gray) td |= kTdScaleFcol | kTdArg2Scale | kTdAdd1Mul | kTdAddAdd | kTdSelAdd, fcol = gray << 24;
    else td |= kTdSelArg2;
    const uint32_t a = c >> 24;
    if (alpha_blend && a && a != 255u) note(dev, "GL_BLEND constant alpha");
    return td | (alpha_blend && a > 127u ? kTdaAdd | kTdaSelAdd : kTdaSelArg2);
}

// Texture environments on the two stages of the G400. `dual`: the second one can be used.
inline Combine combine_g400(const FbDev* dev, const pipe::State& st, uint32_t units, bool dual) {
    Combine c;
    c.alpha_sel = units ? kAselTexture : kAselDiffuse;
    Constant fcol;
    for (uint32_t m = units; m; m &= m - 1) {
        const auto u = static_cast<uint32_t>(__builtin_ctz(m));
        if (c.stages == (dual ? 2u : 1u)) {
            note(dev, "another texture unit");
            break;
        }
        const uint32_t i = c.stages++;
        // the second stage sees the diffuse colour only after an adder or multiplier of the first
        const Stage s{st.ff->unit[u].env, u, i, !i || (c.td[0] & (kTdSelAdd | kTdaSelAdd)), fcol};
        uint32_t td = 0;
        bool need_dual = false, scale = false;
        c.unit[i] = u;
        const bool last = !(m & (m - 1));
        if (!i && dual && !last && static_cast<PipeEnvOp>(s.e.op_rgb) == PipeEnvOp::kBump) {
            c.bump = true;
            c.ctl2 |= kTc2BumpEn;
            const bool any_m = s.e.constant[0] != 0.0f || s.e.constant[1] != 0.0f || s.e.constant[2] != 0.0f || s.e.constant[3] != 0.0f;
            c.bump_mat[0] = pack_bump_s2_6(any_m ? s.e.constant[0] : 1.0f);
            c.bump_mat[1] = pack_bump_s2_6(any_m ? s.e.constant[1] : 0.0f);
            c.bump_mat[2] = pack_bump_s2_6(any_m ? s.e.constant[2] : 0.0f);
            c.bump_mat[3] = pack_bump_s2_6(any_m ? s.e.constant[3] : 1.0f);
            c.bump_scale = 0x40u << (s.e.shift_rgb & 3u);
            c.td[0] = kTdArg2Diffuse | kTdSelArg2 | kTdaSelArg2;
            continue;
        }
        if (env_is_blend(s) || alpha_is_blend(s)) {
            const bool rgb = env_is_blend(s), a = alpha_is_blend(s), room = !i && last && dual;
            if (!rgb) (void)s.color(td, need_dual, scale);
            else td |= kTdArg1Inv | (i ? kTdArg2Prev : kTdArg2Diffuse) | kTdSelMul;
            if (a) td |= kTdaArg1Inv | (i ? kTdaArg2Prev : 0u) | kTdaSelMul;
            else if (!s.alpha(td, scale)) note(dev, "texture environment"), td |= (i ? kTdaArg2Prev : 0u) | kTdaSelMul;
            if (rgb && room) {
                if (fcol.used) note(dev, "GL_BLEND constant with another one");
                c.td[0] = td, c.td[1] = blend_second(dev, s, a, c.fcol), c.unit[1] = u, c.stages = 2;
                return c;
            }
            const uint32_t lost = (rgb ? 0xffffffu : 0u) | (a ? 0xff000000u : 0u); // takes the second stage
            if (pack_constant(s.e.constant) & lost) note(dev, "GL_BLEND constant");
        } else {
            uint32_t rgb = 0, a = 0;
            if (!s.color(rgb, need_dual, scale) || (need_dual && !dual)) {
                note(dev, "texture environment");
                rgb = (i ? kTdArg2Prev : kTdArg2Diffuse) | kTdSelMul, need_dual = false;
            }
            if (!s.alpha(a, scale)) note(dev, "texture environment"), a = (i ? kTdaArg2Prev : 0u) | kTdaSelMul;
            td = rgb | a;
        }
        if (scale) note(dev, "texture environment scale");
        c.td[i] = td;
        if (need_dual && !i && last) c.stages = 2, c.unit[1] = u, c.td[1] = kTdPass;
        if (c.stages == 2 && !i) break;
    }
    if (c.stages < 2) c.td[1] = c.td[0];
    c.fcol = fcol.value;
    return c;
}

// The fixed modes of the G200's only unit
inline Combine combine_g200(const FbDev* dev, const pipe::State& st, uint32_t units) {
    Combine c;
    if (!units) return c;
    const auto u = static_cast<uint32_t>(__builtin_ctz(units));
    if (units & (units - 1)) note(dev, "another texture unit");
    c.stages = 1, c.unit[0] = u;
    const abi::PipeTexEnv& e = st.ff->unit[u].env;
    enum Arg { kOther, kTex, kFrag };
    auto arg = [u](uint32_t s, uint32_t operand, PipeEnvOperand want) {
        if (operand != static_cast<uint32_t>(want)) return kOther;
        const auto src = static_cast<PipeEnvSrc>(s);
        return src == PipeEnvSrc::kTexture || s == static_cast<uint32_t>(PipeEnvSrc::kTexture0) + u ? kTex
               : src == PipeEnvSrc::kPrimary || src == PipeEnvSrc::kPrevious ? kFrag : kOther;
    };
    auto rgb = [&](uint32_t i) { return arg(e.src_rgb[i], e.operand_rgb[i], PipeEnvOperand::kColor); };
    auto alpha = [&](uint32_t i) { return arg(e.src_a[i], e.operand_a[i], PipeEnvOperand::kAlpha); };
    const auto op = static_cast<PipeEnvOp>(e.op_rgb), op_a = static_cast<PipeEnvOp>(e.op_a);
    bool ok = true, scale = e.shift_a != 0;
    if (op == PipeEnvOp::kReplace && rgb(0) == kTex) {
        scale |= e.shift_rgb != 0;
    } else if (op == PipeEnvOp::kReplace && rgb(0) == kFrag) {
        c.ctl2 |= kTc2Idecal, scale |= e.shift_rgb != 0;
    } else if (op == PipeEnvOp::kInterpolate && rgb(0) == kTex && rgb(1) == kFrag && arg(e.src_rgb[2], e.operand_rgb[2], PipeEnvOperand::kAlpha) == kTex) {
        c.ctl2 |= kTc2DecalBlend, scale |= e.shift_rgb != 0;
    } else {
        ok = op == PipeEnvOp::kModulate && (rgb(0) ^ rgb(1)) == (kTex ^ kFrag) && rgb(0);
        c.ctl |= kTcModulate, c.double_color = ok && e.shift_rgb != 0, scale |= e.shift_rgb > 1;
    }
    if (op_a == PipeEnvOp::kReplace && alpha(0) == kTex) {
        c.alpha_sel = kAselTexture;
    } else if (op_a != PipeEnvOp::kReplace || alpha(0) != kFrag) {
        ok &= op_a == PipeEnvOp::kModulate && (alpha(0) ^ alpha(1)) == (kTex ^ kFrag) && alpha(0);
        c.alpha_sel = kAselModulated;
        if (c.ctl2 & kTc2Idecal) c.ctl |= kTcModulate, c.ctl2 |= kTc2DecalDis;
    }
    if (!ok) note(dev, "texture environment");
    if (scale) note(dev, "texture environment scale");
    return c;
}

// Texture registers of one unit
struct TexRegs {
    uint32_t ctl = 0, ctl2 = 0, filter = 0, border = 0, org[5] = {}, width = 0, height = 0;
    bool operator==(const TexRegs&) const = default;
};

// Levels follow each other at multiples of 32 bytes, as the G400 computes their addresses
inline uint32_t level_dim(uint32_t d, uint32_t l) { return d >> l ? d >> l : 1u; }
// Pixels from row to row: the width, but render targets of other sizes than powers of two have what the engine takes
inline uint32_t level_pitch(const pipe::Texture& t, uint32_t l) {
    return t.width & (t.width - 1u) ? (t.width + 31u) & ~31u : level_dim(t.width, l);
}
inline uint32_t level_size(const pipe::Texture& t, uint32_t l) {
    return (level_pitch(t, l) * level_dim(t.height, l) * pipe::fmt_info(t.fmt).bytes + 31u) & ~31u;
}
inline uint32_t level_offset(const pipe::Texture& t, uint32_t l) {
    uint32_t o = 0;
    for (uint32_t i = 0; i < l; ++i) o += level_size(t, i);
    return o;
}
inline uint32_t face_size(const pipe::Texture& t) {
    return t.target == abi::PipeTexTarget::kCube ? level_offset(t, t.levels) : 0u;
}
// Select cube map face 0..5 (+X,-X,+Y,-Y,+Z,-Z) and project (s,t,r) -> (u,v) in [0,1].
inline uint32_t cube_project(float s, float t, float r, float& u, float& v) {
    const float ax = fm::fabs(s), ay = fm::fabs(t), az = fm::fabs(r);
    float ma = 1.0f, sc = 0.0f, tc = 0.0f;
    uint32_t face = 0u;
    if (ax >= ay && ax >= az) {
        ma = ax > 1e-12f ? ax : 1e-12f;
        if (s >= 0.0f) { face = 0u; sc = -r; tc = -t; } // +X
        else           { face = 1u; sc =  r; tc = -t; } // -X
    } else if (ay >= ax && ay >= az) {
        ma = ay > 1e-12f ? ay : 1e-12f;
        if (t >= 0.0f) { face = 2u; sc =  s; tc =  r; } // +Y
        else           { face = 3u; sc =  s; tc = -r; } // -Y
    } else {
        ma = az > 1e-12f ? az : 1e-12f;
        if (r >= 0.0f) { face = 4u; sc =  s; tc = -t; } // +Z
        else           { face = 5u; sc = -s; tc = -t; } // -Z
    }
    const float inv = 0.5f / ma;
    u = sc * inv + 0.5f;
    v = tc * inv + 0.5f;
    return face;
}
inline uint32_t log2_floor(uint32_t v) { return 31u - static_cast<uint32_t>(__builtin_clz(v | 1u)); }
inline bool sampled_fmt(PipeFmt f) {
    return f == PipeFmt::kB8G8R8A8Unorm || f == PipeFmt::kB5G6R5Unorm || f == PipeFmt::kB4G4R4A4Unorm || f == PipeFmt::kB5G5R5A1Unorm;
}

// warp: the vertices go through the WARP, which scales the coordinates by other factors than the TMR registers
inline TexRegs texture_regs(const FbDev* dev, const pipe::TexBinding& b, const Combine& c, bool g400, bool warp) {
    const pipe::Texture& t = b.tex;
    const pipe::Sampler& s = b.samp;
    TexRegs r;
    const bool mip = s.mip != abi::PipeMipFilter::kNone;
    const uint32_t top = t.levels - 1u;
    uint32_t first = t.base_level < top ? t.base_level : top, last = first;
    if (mip) { // no LOD clamps: the range selects the levels
        const uint32_t end = t.max_level < top ? t.max_level : top;
        if (s.min_lod > 0.0f) first += static_cast<uint32_t>(fm::ifloor(fm::min(s.min_lod, 16.0f)));
        first = first < end ? first : end;
        last = t.base_level + static_cast<uint32_t>(fm::ifloor(fm::clamp(s.max_lod, 0.0f, 16.0f) + 0.5f));
        last = last < end ? last : end, last = last > first ? last : first;
        const uint32_t most = first + (g400 ? 10u : 4u);
        last = last < most ? last : most;
        // the G400 takes no level below 32 bytes but the last
        for (uint32_t l = first; g400 && l < last; ++l)
            if (level_dim(t.width, l) * level_dim(t.height, l) * pipe::fmt_info(t.fmt).bytes <= 32u) last = l;
        if (s.lod_bias != 0.0f) note(dev, "texture LOD bias");
    }
    if (s.max_aniso > 1) note(dev, "anisotropic filter");
    const uint32_t w = level_dim(t.width, first), h = level_dim(t.height, first), lw = log2_floor(w), lh = log2_floor(h);

    bool border = false, edge = false;
    auto wrap = [&](abi::PipeWrap m, uint32_t bit) {
        if (m == abi::PipeWrap::kRepeat) return 0u;
        if (m == abi::PipeWrap::kMirroredRepeat) return note(dev, "mirrored repeat"), 0u;
        if (m != abi::PipeWrap::kClamp && m != abi::PipeWrap::kClampToEdge) note(dev, "texture wrap mode");
        (m == abi::PipeWrap::kClamp || m == abi::PipeWrap::kClampToBorder ? border : edge) = true;
        return bit;
    };
    const uint32_t clamp = wrap(s.wrap[0], kTcClampU) | wrap(s.wrap[1], kTcClampV);
    if (border && edge) note(dev, "GL_CLAMP with clamp to edge"), border = false;

    const uint32_t fmt = t.fmt == PipeFmt::kB5G6R5Unorm ? 0x00400003u // alpha reads one
                         : t.fmt == PipeFmt::kB4G4R4A4Unorm ? 4u : t.fmt == PipeFmt::kB5G5R5A1Unorm ? 2u : 6u;
    r.ctl = 0x02000100u | fmt | (w & 0x7ffu) << 9 | clamp | c.ctl;
    r.ctl2 = (g400 ? kTc2Magic : 0u) | kTc2KeyTransDis | (border ? kTc2Border : 0u) | c.ctl2;

    const bool lin = tnl::min_filter(s) == abi::PipeFilter::kLinear, mag = s.mag == abi::PipeFilter::kLinear;
    const uint32_t min = !mip ? (lin ? 2u : 0u) : s.mip == abi::PipeMipFilter::kNearest ? (lin ? 0xau : 8u) : lin ? 0xcu : 9u;
    const uint32_t maps = last - first;
    // magnification starts at a LOD of 0.5 instead of 0 as GL has it for this pair of filters
    r.filter = 0x00100000u | min | (mag ? 0x20u : 0u) | (mag && mip && !lin ? 0x20u : 0x10u) << 21 | (maps & 7u) << 29 | (maps >> 3) << 18;
    r.border = pack_constant(s.border) | (t.fmt == PipeFmt::kB5G6R5Unorm ? 0xff000000u : 0u); // has the components of the texture
    const uint32_t tw = warp ? (g400 ? 11u : 28u) : 4u, warp_bit = warp ? 0x40u : 0u;
    r.width = (w - 1u) << 18 | ((10u - lw - 8u) & 63u) << 9 | (((lw + tw) & 63u) | warp_bit);
    r.height = (h - 1u) << 18 | ((10u - lh - 8u) & 63u) << 9 | (((lh + tw) & 63u) | warp_bit);

    const auto base = static_cast<uint32_t>(t.mem.vram);
    r.org[0] = base + level_offset(t, first);
    if (g400) r.org[0] |= 4u, r.org[1] = level_size(t, first);
    else for (uint32_t l = 1; l < 5; ++l) r.org[l] = base + level_offset(t, first + l < last ? first + l : last);
    return r;
}

// Depth comparison of DWGCTL; never has none
inline uint32_t zmode(abi::PipeCompare f) {
    constexpr uint8_t kMode[8] = {0, 4, 2, 5, 6, 3, 7, 0};
    return uint32_t{kMode[static_cast<uint32_t>(f) & 7u]} << 8;
}

// DWGCTL of a batch without the opcode; false: no pixel passes
inline bool dwgctl(const FbDev* dev, const pipe::State& st, bool stencil, uint32_t stipple, uint32_t& out) {
    const pipe::DepthStencil& ds = st.ds;
    const bool z = ds.depth_test && st.zs.valid();
    if (z && ds.depth_func == abi::PipeCompare::kNever) {
        if (!stencil) return false;
        note(dev, "stencil with depth test never");
    }
    out = 0x00004000u | (z ? zmode(ds.depth_func) : 0u) | (z && ds.depth_write ? 0x30u : 0x70u) | stipple << 20;
    // raster operation of s and d, bit n: result for s = n / 2, d = n % 2
    uint32_t rop = 0xcu;
    if (st.blend[0].logic) {
        constexpr uint8_t kRop[16] = {0x0, 0x8, 0x4, 0xc, 0x2, 0xa, 0x6, 0xe, 0x1, 0x9, 0x5, 0xd, 0x3, 0xb, 0x7, 0xf};
        rop = kRop[static_cast<uint32_t>(st.blend[0].logic_op) & 15u];
    }
    out |= rop << 16;
    return true;
}

inline uint32_t alphactrl(const FbDev* dev, const pipe::State& st, uint32_t alpha_sel) {
    using F = abi::PipeBlendFactor;
    constexpr uint8_t kNone = 0xff;
    constexpr uint8_t kSrc[15] = {0, 1, kNone, kNone, 2, 3, 4, 5, 6, 7, kNone, kNone, kNone, kNone, 8};
    constexpr uint8_t kDst[15] = {0, 1, 2, 3, kNone, kNone, 4, 5, 6, 7, kNone, kNone, kNone, kNone, kNone};
    const pipe::Blend& b = st.blend[0];
    uint32_t src = 1, dst = 0;
    if (b.enable && !b.logic) {
        auto factor = [&](const uint8_t* map, F f, uint32_t instead) -> uint32_t {
            const auto i = static_cast<uint32_t>(f);
            if (i < 15 && map[i] != kNone) return map[i];
            return note(dev, "blend factor"), instead;
        };
        src = factor(kSrc, b.src_rgb, 1), dst = factor(kDst, b.dst_rgb, 1);
        if (b.eq_rgb != abi::PipeBlendEq::kAdd) note(dev, "blend equation");
        if (b.src_a != b.src_rgb || b.dst_a != b.dst_rgb || b.eq_a != b.eq_rgb) note(dev, "separate alpha blending");
        if (src == 8 && !dst) note(dev, "alpha saturate without a destination factor");
    }
    uint32_t r = 0x100u | src | dst << 4 | alpha_sel;
    const abi::PipeCompare f = st.ff->alpha_func;
    if (f != abi::PipeCompare::kAlways) {
        constexpr uint8_t kMode[8] = {4, 4, 2, 5, 6, 3, 7, 0}; // never: less than 0
        const uint32_t ref = f == abi::PipeCompare::kNever ? 0u : unorm8(st.ff->alpha_ref);
        r |= 0x1000u | uint32_t{kMode[static_cast<uint32_t>(f) & 7u]} << 13 | ref << 16;
    }
    return r;
}

inline void stencil_regs(const FbDev* dev, const pipe::State& st, uint32_t& reg, uint32_t& ctl) {
    const pipe::Stencil &s = st.ds.front, &b = st.ds.back;
    if (s.func != b.func || s.fail != b.fail || s.zfail != b.zfail || s.zpass != b.zpass || s.ref != b.ref || s.mask != b.mask ||
        s.writemask != b.writemask)
        note(dev, "two-sided stencil");
    constexpr uint8_t kMode[8] = {1, 4, 2, 5, 6, 3, 7, 0}; // the operations are in the order of the hardware
    reg = s.ref | uint32_t{s.mask} << 8 | uint32_t{s.writemask} << 16;
    ctl = kMode[static_cast<uint32_t>(s.func) & 7u] | static_cast<uint32_t>(s.fail) << 3 | static_cast<uint32_t>(s.zfail) << 6 |
          static_cast<uint32_t>(s.zpass) << 9;
}

// Bits of a pixel the colour mask (bit 0 red) lets through, for PLNWT
inline uint32_t plane_mask(PipeFmt f, uint32_t m) {
    const bool r = m & 1u, g = m & 2u, b = m & 4u, a = m & 8u;
    if (f == PipeFmt::kB5G6R5Unorm) {
        const uint32_t p = (r ? 0xf800u : 0u) | (g ? 0x7e0u : 0u) | (b ? 0x1fu : 0u);
        return p | p << 16;
    }
    return (r ? 0xff0000u : 0u) | (g ? 0xff00u : 0u) | (b ? 0xffu : 0u) | (a ? 0xff000000u : 0u);
}

// One of the 16 patterns of 4x4 pixels, bit 4 y + x; others take that of the closest coverage
inline uint32_t stipple_index(const FbDev* dev, const pipe::State& st, uint32_t h) {
    constexpr uint16_t kPattern[16] = {0xffff, 0xa5a5, 0x5a5a, 0xa0a0, 0x5050, 0x0a0a, 0x0505, 0x8020,
                                       0x0401, 0x1040, 0x0208, 0x0802, 0x4010, 0x0104, 0x2080, 0x0000};
    const pipe::CoordRows cr = pipe::coord_rows(st.rs.flags, st.rs.coord_row, h);
    uint32_t tile = 0, bits = 0;
    bool regular = true;
    for (uint32_t y = 0; y < 32; ++y) {
        const uint32_t row = st.rs.poly_stipple[static_cast<uint32_t>(fm::ifloor(cr.scale * (static_cast<float>(y) + 0.5f) + cr.offset)) & 31u];
        bits += static_cast<uint32_t>(__builtin_popcount(row));
        uint32_t n = 0; // x % 4 == i at bit i
        for (uint32_t i = 0; i < 4; ++i) n |= (row >> (31u - i) & 1u) << i;
        for (uint32_t x = 0; x < 32; ++x) regular &= (row >> (31u - x) & 1u) == (n >> (x & 3u) & 1u);
        if (y < 4) tile |= n << 4 * y;
        else regular &= (tile >> 4 * (y & 3u) & 15u) == n;
    }
    uint32_t best = 0, off = ~0u;
    for (uint32_t i = 0; i < 16; ++i) {
        if (regular && kPattern[i] == tile) return i;
        const int32_t d = __builtin_popcount(kPattern[i]) * 64 - static_cast<int32_t>(bits);
        const auto a = static_cast<uint32_t>(d < 0 ? -d : d);
        if (a < off) off = a, best = i;
    }
    note(dev, "polygon stipple pattern");
    return best;
}

} // namespace fb::mga
