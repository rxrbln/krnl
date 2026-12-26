// Matrox Parhelia: WARP microcode loader, full 3D state emission, combiner, pipe_clear, draw_tris
// Ported from René Rebe's Linux DRM & Mesa Parhelia drivers (parhelia_warp.c, p3d_state.c).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/matrox-parhelia/parhelia_internal.h"

namespace fb::parhelia {

namespace {

// Open-source assembled WARP microcode (from git-parhelia/driver/gpu/drm/parhelia/parhelia_warp.c).
// Constant loader: streams vec4s from vertex port into WARP constant file c[0..].
constexpr uint32_t kWarpConstLoader[] = {
    0x00083E00u, 0x00440000u, 0xB89A2249u,
    0x00000200u, 0x00040000u, 0x14C00000u,
    0x00080200u, 0x00440000u, 0x301A21A2u,
};

constexpr uint32_t kWarpPassthrough[] = {
    0x00083E00u, 0x00440000u, 0xB89A2249u,
    0x0800BEBFu, 0x00440215u, 0xBA9A2249u,
    0x08087E00u, 0x00440015u, 0xB89A2249u,
    0x00000200u, 0x00040000u, 0x14C00000u,
    0x00080200u, 0x00440000u, 0x301A21A2u,
};

constexpr uint32_t kWarpTextured[] = {
    0x00083E00u, 0x00440000u, 0xB89A2249u,
    0x08087EBFu, 0x00440215u, 0xB89A2249u,
    0x0078023Fu, 0x00440200u, 0xB01A21A2u,
    0x00000200u, 0x00040000u, 0x14C00000u,
    0x00080200u, 0x00440000u, 0x301A21A2u,
};

constexpr uint32_t kWarpMultitex[] = {
    0x00083E00u, 0x00440000u, 0xB89A2249u,
    0x0800BEBFu, 0x00440215u, 0xBA9A2249u,
    0x08087E00u, 0x00440015u, 0xB89A2249u,
    0x0078023Fu, 0x00440200u, 0xB01A21A2u,
    0x0088024Fu, 0x00440200u, 0xB01A21A2u,
    0x00000200u, 0x00040000u, 0x14C00000u,
    0x00080200u, 0x00440000u, 0x301A21A2u,
};

// Hardware-verified Parhelia compare mask (parhelia3d.h: b0=EQ, b1=LT, b2=GT).
uint32_t encode_compare(abi::PipeCompare c) {
    switch (c) {
        case abi::PipeCompare::kNever:        return 0u;
        case abi::PipeCompare::kEqual:        return 1u;
        case abi::PipeCompare::kLess:         return 2u;
        case abi::PipeCompare::kLessEqual:    return 3u;
        case abi::PipeCompare::kGreater:      return 4u;
        case abi::PipeCompare::kGreaterEqual: return 5u;
        case abi::PipeCompare::kNotEqual:     return 6u;
        case abi::PipeCompare::kAlways:       return 7u;
        default:                              return 7u;
    }
}

uint32_t encode_stencil_op(abi::PipeStencilOp op) {
    switch (op) {
        case abi::PipeStencilOp::kKeep:     return 0u;
        case abi::PipeStencilOp::kReplace:  return 1u;
        case abi::PipeStencilOp::kInvert:   return 2u;
        case abi::PipeStencilOp::kZero:     return 3u;
        case abi::PipeStencilOp::kIncrWrap: return 4u;
        case abi::PipeStencilOp::kDecrWrap: return 5u;
        case abi::PipeStencilOp::kIncrSat:  return 6u;
        case abi::PipeStencilOp::kDecrSat:  return 7u;
        default:                            return 0u;
    }
}

// Hardware-verified Parhelia BLENDCTL factor codes (parhelia3d.h).
uint32_t encode_blend_factor(abi::PipeBlendFactor f, bool alpha_pipe) {
    switch (f) {
        case abi::PipeBlendFactor::kZero:                 return 0x0u;
        case abi::PipeBlendFactor::kOne:                  return 0x1u;
        case abi::PipeBlendFactor::kConstColor:           return alpha_pipe ? 0xEu : 0x2u;
        case abi::PipeBlendFactor::kOneMinusConstColor:   return alpha_pipe ? 0xFu : 0x3u;
        case abi::PipeBlendFactor::kSrcColor:             return alpha_pipe ? 0x6u : 0x4u;
        case abi::PipeBlendFactor::kOneMinusSrcColor:     return alpha_pipe ? 0x7u : 0x5u;
        case abi::PipeBlendFactor::kSrcAlpha:             return 0x6u;
        case abi::PipeBlendFactor::kOneMinusSrcAlpha:     return 0x7u;
        case abi::PipeBlendFactor::kDstColor:             return alpha_pipe ? 0xAu : 0x8u;
        case abi::PipeBlendFactor::kOneMinusDstColor:     return alpha_pipe ? 0xBu : 0x9u;
        case abi::PipeBlendFactor::kDstAlpha:             return 0xAu;
        case abi::PipeBlendFactor::kOneMinusDstAlpha:     return 0xBu;
        case abi::PipeBlendFactor::kSrcAlphaSaturate:     return alpha_pipe ? 0x1u : 0xCu;
        case abi::PipeBlendFactor::kConstAlpha:           return 0xEu;
        case abi::PipeBlendFactor::kOneMinusConstAlpha:   return 0xFu;
        default:                                          return 0x1u;
    }
}

uint32_t encode_blend_eq(abi::PipeBlendEq op) {
    switch (op) {
        case abi::PipeBlendEq::kAdd:             return 0u;
        case abi::PipeBlendEq::kSubtract:        return 1u;
        case abi::PipeBlendEq::kReverseSubtract: return 2u;
        case abi::PipeBlendEq::kMin:             return 5u;
        case abi::PipeBlendEq::kMax:             return 6u;
        default:                                 return 0u;
    }
}

uint32_t encode_wrap(abi::PipeWrap w) {
    switch (w) {
        case abi::PipeWrap::kRepeat:         return 0u;
        case abi::PipeWrap::kClampToEdge:    return 1u;
        case abi::PipeWrap::kMirroredRepeat: return 4u;
        case abi::PipeWrap::kClampToBorder:  return 7u;
        default:                             return 0u;
    }
}

uint32_t f2u(float f) {
    uint32_t u = 0;
    __builtin_memcpy(&u, &f, sizeof(u));
    return u;
}

uint32_t clamp_u8(float v) {
    if (v <= 0.0f) return 0u;
    if (v >= 1.0f) return 255u;
    return static_cast<uint32_t>(v * 255.0f + 0.5f);
}

uint32_t clamp_u10(float v) {
    if (v <= 0.0f) return 0u;
    if (v >= 1.0f) return 1023u;
    return static_cast<uint32_t>(v * 1023.0f + 0.5f);
}

uint32_t fog_depth24(float v) {
    if (v <= 0.0f) return 0u;
    if (v >= 1.0f) return 0x00FFFFFFu;
    return static_cast<uint32_t>(static_cast<double>(v) * 16777215.0 + 0.5) & 0x00FFFFFFu;
}

// Signed Q1.10 combiner constant pair (p3d_comb_const_word).
uint32_t comb_const_word(float lo, float hi) {
    int32_t a = static_cast<int32_t>(lo * 1024.0f);
    int32_t b = static_cast<int32_t>(hi * 1024.0f);
    if (a > 0x3FF) a = 0x3FF;
    if (a <= -1024) a = -1024;
    if (b > 0x3FF) b = 0x3FF;
    if (b <= -1024) b = -1024;
    return (static_cast<uint32_t>(a) & 0x7FFu) | ((static_cast<uint32_t>(b) & 0x7FFu) << 16);
}

// Combiner slot walk order (p3d_comb_slot): pair 3 skipped.
constexpr uint8_t kCombSlots[kCombMaxInst] = {0, 2, 4, 8, 10, 1, 3, 5, 9, 11};

uint32_t comb_sources_word(const CombHalf& h, uint32_t slot) {
    if (!h.used) return slot | (4u << 5); // MOV r0, r0
    return slot |
           ((static_cast<uint32_t>(h.src[0].reg) & 0x1Fu) << 5) |
           ((static_cast<uint32_t>(h.src[0].mod) & 0xFu) << 10) |
           ((static_cast<uint32_t>(h.src[1].reg) & 0x1Fu) << 14) |
           ((static_cast<uint32_t>(h.src[1].mod) & 0xFu) << 19) |
           ((static_cast<uint32_t>(h.src[2].reg) & 0x1Fu) << 23) |
           ((static_cast<uint32_t>(h.src[2].mod) & 0xFu) << 28);
}

uint32_t comb_opcode_word(const CombHalf& h, bool alpha_half) {
    if (!h.used) return (2u << 9) | (4u << 20); // MOV r0, r0
    const uint32_t w = ((static_cast<uint32_t>(h.op) & 0x3Fu) << 9) |
                       (static_cast<uint32_t>(h.src[0].rep) & 7u) |
                       ((static_cast<uint32_t>(h.src[1].rep) & 7u) << 3) |
                       ((static_cast<uint32_t>(h.src[2].rep) & 7u) << 6) |
                       ((static_cast<uint32_t>(h.scale) & 7u) << 17) |
                       ((static_cast<uint32_t>(h.dst) & 0xFu) << 20) |
                       ((h.sat ? 1u : 0u) << 24);
    return alpha_half ? (w & ~0x124u) : w;
}

bool emit_texenv_stage(ParheliaDev& d, uint32_t slot, uint32_t treg, bool first,
                       const gpu::pipe::FixedUnit* fu) {
    const uint32_t tex = (treg & 0x1Fu) << 5;
    const uint32_t prev = first ? 0x10u : 4u; // v0 or r0
    uint32_t rgb = 0, alpha = 0, rgbop = 0, alphaop = 0, c0ra = 0, c0bg = 0;

    const abi::PipeEnvOp op = fu ? static_cast<abi::PipeEnvOp>(fu->env.op_rgb)
                                 : abi::PipeEnvOp::kModulate;
    switch (op) {
        case abi::PipeEnvOp::kReplace:
            rgb = slot | tex;
            alpha = tex;
            rgbop = alphaop = 0x01400400u;
            break;
        case abi::PipeEnvOp::kAdd:
        case abi::PipeEnvOp::kAddSigned:
            rgb = slot | tex | (prev << 14);
            alpha = tex | (prev << 23);
            rgbop = 0x01400C00u;
            alphaop = 0x01400000u;
            break;
        case abi::PipeEnvOp::kSubtract:
            rgb = slot | tex | (prev << 14);
            alpha = tex | (prev << 23);
            rgbop = 0x01400E00u;
            alphaop = 0x01400000u;
            break;
        case abi::PipeEnvOp::kInterpolate:
            if (fu && fu->env.src_rgb[0] == static_cast<uint32_t>(abi::PipeEnvSrc::kConstant)) {
                // GL_BLEND: LRP(c0, PREV, TEX)
                rgb = slot | (0xEu << 5) | (prev << 14) | (treg << 23);
                alpha = tex | (prev << 23);
                rgbop = 0x01400A00u;
                alphaop = 0x01400000u;
                c0ra = comb_const_word(fu->env.constant[0], fu->env.constant[3]);
                c0bg = comb_const_word(fu->env.constant[2], fu->env.constant[1]);
            } else {
                // GL_DECAL: LRP(TEX, PREV, TEX.a)
                rgb = slot | tex | (prev << 14) | (treg << 23);
                alpha = prev << 5;
                rgbop = 0x01400B00u;
                alphaop = 0x01400400u;
            }
            break;
        case abi::PipeEnvOp::kDot3Rgb:
        case abi::PipeEnvOp::kDot3Rgba:
            rgb = slot | tex | (prev << 14);
            alpha = tex | (prev << 14);
            rgbop = alphaop = 0x01401000u; // DP3
            break;
        case abi::PipeEnvOp::kModulate:
        default:
            rgb = slot | tex | (prev << 23);
            alpha = tex | (prev << 23);
            rgbop = alphaop = 0x01400000u;
            break;
    }

    const Rw rw[8] = {
        {kRCombRgb,    rgb},
        {kRCombAlpha,  alpha},
        {kRCombRgb1,   rgbop},
        {kRCombAlpha1, alphaop},
        {0x1278u,      c0ra},
        {0x127Cu,      c0bg},
        {0x1280u,      0u},
        {0x1284u,      0u},
    };
    return cs_reglist(d, rw, 8u);
}

uint32_t tex_format_code(gpu::pipe::PipeFmt f, uint32_t& texelcode_out) {
    switch (f) {
        case gpu::pipe::PipeFmt::kB5G6R5Unorm:
            texelcode_out = 3u; // log2(16/2)
            return kFmtRgb565;
        case gpu::pipe::PipeFmt::kR8Unorm:
            texelcode_out = 4u;
            return 0x11u;
        default:
            texelcode_out = 2u; // log2(16/4)
            return kFmtArgb8888;
    }
}

uint32_t p3d_vtxcap(uint32_t dw_per_vtx) {
    return 0x321000u / (dw_per_vtx * 4u);
}

} // namespace

void upload_warp_prog(ParheliaDev& d, uint32_t addr, const uint32_t* words, size_t count) {
    // WARP instruction store MMIO port: 0x0800 = address, 0x0804/0x0808/0x080C = 96-bit instruction.
    for (size_t i = 0; i + 2 < count; i += 3) {
        w32(d.mmio, 0x0800u, addr + static_cast<uint32_t>(i / 3));
        w32(d.mmio, 0x0804u, words[i + 0]);
        w32(d.mmio, 0x0808u, words[i + 1]);
        w32(d.mmio, 0x080Cu, words[i + 2]);
    }
}

bool warp_init(ParheliaDev& d) {
    upload_warp_prog(d, kWarpAddrConstLoader, kWarpConstLoader, sizeof(kWarpConstLoader) / 4u);
    upload_warp_prog(d, kWarpAddrPassthrough, kWarpPassthrough, sizeof(kWarpPassthrough) / 4u);
    upload_warp_prog(d, kWarpAddrTextured, kWarpTextured, sizeof(kWarpTextured) / 4u);
    upload_warp_prog(d, kWarpAddrMultitex, kWarpMultitex, sizeof(kWarpMultitex) / 4u);
    return true;
}

bool emit_comb_pad(ParheliaDev& d, uint32_t slot) {
    const Rw rw[4] = {
        {kRCombRgb,    0x80u | slot},
        {kRCombAlpha,  0x80u},
        {kRCombRgb1,   0x00400400u},
        {kRCombAlpha1, 0x00400400u},
    };
    return cs_reglist(d, rw, 4u);
}

bool emit_comb_program(ParheliaDev& d, const CombProgram& prog, uint32_t first_slot) {
    uint32_t emitted = first_slot;
    for (uint32_t i = 0; i < prog.count && emitted < kCombQuantum; ++i, ++emitted) {
        const CombInst& in = prog.inst[i];
        const uint32_t slot = kCombSlots[emitted];
        const Rw rw[8] = {
            {kRCombRgb,    comb_sources_word(in.rgb, slot)},
            {kRCombAlpha,  comb_sources_word(in.alpha, 0u)},
            {kRCombRgb1,   comb_opcode_word(in.rgb, false)},
            {kRCombAlpha1, comb_opcode_word(in.alpha, true)},
            {0x1278u,      in.has_const[0] ? comb_const_word(in.constant[0][0], in.constant[0][3]) : 0u},
            {0x127Cu,      in.has_const[0] ? comb_const_word(in.constant[0][2], in.constant[0][1]) : 0u},
            {0x1280u,      in.has_const[1] ? comb_const_word(in.constant[1][0], in.constant[1][3]) : 0u},
            {0x1284u,      in.has_const[1] ? comb_const_word(in.constant[1][2], in.constant[1][1]) : 0u},
        };
        if (!cs_reglist(d, rw, 8u)) return false;
    }
    for (; emitted < kCombQuantum; ++emitted) {
        if (!emit_comb_pad(d, kCombSlots[emitted])) return false;
    }
    return true;
}

void pipe_caps(FbDev* self, abi::PipeCaps& caps) {
    auto* d = reinterpret_cast<ParheliaDev*>(self);
    caps.hw_level = static_cast<uint32_t>(abi::PipeLevel::kSm2);
    caps.features = abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatFallback |
                    abi::kPipeFeatTex3d | abi::kPipeFeatTexCube;
    caps.features2 |= abi::kPipeFeat2Tex3dTarget;
    caps.max_fs_units = d && d->chip ? d->chip->tex_units : 2u;
    caps.max_targets = 1u;
    caps.max_tex_size = 2048u;
    caps.max_vs_insts = 128u;
    caps.max_fs_insts = kCombQuantum;
}

bool pipe_clear(FbDev* self, gpu::pipe::State& st, const gpu::pipe::Clear& clear) {
    auto* d = reinterpret_cast<ParheliaDev*>(self);
    if (!d || !d->engine_ok || d->hung) return false;

    const uint32_t x = st.scissor_en ? st.scissor.x : 0u;
    const uint32_t y = st.scissor_en ? st.scissor.y : 0u;
    const uint32_t w = st.scissor_en ? st.scissor.w : st.color[0].width;
    const uint32_t h = st.scissor_en ? st.scissor.h : st.color[0].height;
    if (w == 0u || h == 0u) return true;

    if ((clear.mask & abi::kPipeClearColor) != 0u && st.color[0].valid()) {
        const uint32_t argb = (clamp_u8(clear.color[3]) << 24) | (clamp_u8(clear.color[0]) << 16) |
                              (clamp_u8(clear.color[1]) << 8) | clamp_u8(clear.color[2]);
        const uint32_t cpp = (st.color[0].fmt == gpu::pipe::PipeFmt::kB5G6R5Unorm) ? 2u : 4u;
        const uint32_t val = (cpp == 2u)
            ? (((clamp_u8(clear.color[0]) >> 3) << 11) | ((clamp_u8(clear.color[1]) >> 2) << 5) |
               (clamp_u8(clear.color[2]) >> 3))
            : argb;
        if (!hw_fill_area(self, Area{st.color[0].mem.vram, st.color[0].pitch, x, y}, w, h, cpp, val)) {
            return false;
        }
    }

    if ((clear.mask & (abi::kPipeClearDepth | abi::kPipeClearStencil)) != 0u && st.zs.valid()) {
        const uint32_t z24 = fog_depth24(clear.depth);
        const uint32_t s8 = static_cast<uint32_t>(clear.stencil & 0xFFu);
        const uint32_t word = (s8 << 24) | z24;
        uint32_t mask = 0u;
        if (clear.mask & abi::kPipeClearDepth)   mask |= 0x00FFFFFFu;
        if (clear.mask & abi::kPipeClearStencil) mask |= 0xFF000000u;

        const uint32_t z_pitch_px = st.zs.pitch / 4u;
        const uint32_t cfg = surf_cfg(z_pitch_px, kFmtS8Z24);
        const Rw rw[11] = {
            {kRSurf0Base,     static_cast<uint32_t>(st.zs.mem.vram)},
            {kRSurf0Base + 4, cfg},
            {kRSurf1Base,     static_cast<uint32_t>(st.zs.mem.vram)},
            {kRSurf1Base + 4, cfg},
            {kRPlanemaskHi,   0xFFFFFFFFu},
            {kRColMask,       mask},
            {kRDwgCtl,        kDwgCtlSolid},
            {kRFcol,          word},
            {kRSrcXy,         0u},
            {kRDstXy,         (y << 16) | (x & 0xFFFFu)},
            {kRLen,           (h << 16) | (w & 0xFFFFu)},
        };
        if (!cs_reglist(*d, rw, 11u)) return false;
        // Full-surface depth clear also arms hardware Z-init banks (p3d_emit_depth_control).
        if (!st.scissor_en && (clear.mask & abi::kPipeClearDepth) != 0u) {
            const uint32_t zinit_op = (d->chip->output_family == OutputFamily::kOriginal)
                                      ? kZInitLoadOrig : kZInitLoad;
            if (!emit_depth_control(*d, static_cast<uint32_t>(st.zs.mem.vram), z_pitch_px,
                                    zinit_op, true, word, kDwgCtlIdle)) {
                return false;
            }
        }
        if (!cs_submit(*d, false)) return false;
    }
    return true;
}

bool emit_depth_control(ParheliaDev& d, uint32_t z_base, uint32_t z_pitch_px,
                        uint32_t control, bool load, uint32_t value, uint32_t resume) {
    Rw rw[6];
    size_t n = 0;
    rw[n++] = {kRSurf1Base,     z_base};
    rw[n++] = {kRSurf1Base + 4, surf_cfg(z_pitch_px, kFmtS8Z24, 2u)};
    rw[n++] = {kP3dBreak,       0u};
    if (load) rw[n++] = {kRZInit, value};
    rw[n++] = {kRDwgCtl,        control};
    rw[n++] = {kRDwgCtl,        resume};
    return cs_reglist(d, rw, n);
}

bool emit_faa_resolve(ParheliaDev& d, uint32_t color_base, uint32_t color_pitch_px, uint32_t color_fmt) {
    const Rw rw[7] = {
        {kRSurf0Base,     color_base},
        {kRSurf0Base + 4, surf_cfg(color_pitch_px, color_fmt, 2u)},
        {0x1230u,         0u},
        {0x1234u,         kFaaSlot2Cfg},
        {kRGuardband,     kFaaResolveGuard},
        {kRDwgCtl,        kFaaResolveDwgCtl},
        {kRDwgCtl,        kFaaResolve},
    };
    return cs_reglist(d, rw, 7u);
}

bool emit_3d_state(ParheliaDev& d, const gpu::pipe::State& st, uint32_t units, bool faa) {
    const bool is_lx_or_p690 = (d.chip->output_family != OutputFamily::kOriginal);

    // 1. Scissor, RasterMode, AA threshold, Line Stipple.
    const uint32_t sc_x0 = st.scissor_en ? st.scissor.x : 0u;
    const uint32_t sc_y0 = st.scissor_en ? st.scissor.y : 0u;
    const uint32_t sc_x1 = st.scissor_en ? (st.scissor.x + st.scissor.w) : st.color[0].width;
    const uint32_t sc_y1 = st.scissor_en ? (st.scissor.y + st.scissor.h) : st.color[0].height;
    const Rw rast_rw[5] = {
        {kRScissorMin,  (sc_y0 << 16) | (sc_x0 & 0xFFFFu)},
        {kRScissorMax,  (sc_y1 << 16) | (sc_x1 & 0xFFFFu)},
        {kRRasterMode,  faa ? 0x0BB80025u : 0x0BB80024u},
        {kRThresholdAa, faa ? 0x007FFFFFu : 0x007FE000u},
        {kRLineStipple, (static_cast<uint32_t>(st.rs.line_factor ? st.rs.line_factor : 1u) << 16) |
                        (st.rs.line_pattern & 0xFFFFu)},
    };
    if (!cs_reglist(d, rast_rw, 5u)) return false;

    // 2. Hardware Fog unit (0x12d4..0x12dc).
    const bool fog_on = st.ff && st.ff->fog != abi::PipeFog::kOff;
    uint32_t fog_reg = 0u, fog_start = 0u, fog_end = 0x00FFFFFFu;
    if (fog_on) {
        const uint32_t fmode = (st.ff->fog == abi::PipeFog::kLinear) ? 0u
                             : (st.ff->fog == abi::PipeFog::kExp) ? 1u : 2u;
        fog_reg = 1u | (fmode << 1) |
                  (clamp_u8(st.ff->fog_color[2]) << 6) |
                  (clamp_u8(st.ff->fog_color[1]) << 15) |
                  (clamp_u8(st.ff->fog_color[0]) << 24);
        fog_start = fog_depth24(st.ff->fog_start);
        fog_end = fog_depth24(st.ff->fog_end);
    }
    const Rw fog_rw[3] = {
        {kRFog,      fog_reg},
        {kRFogStart, fog_start},
        {kRFogEnd,   fog_end},
    };
    if (!cs_reglist(d, fog_rw, 3u)) return false;

    // 3. Blend + Alpha Test + Blend Constants (0x12e4..0x12f0).
    const auto& bl = st.blend[0];
    uint32_t blend_reg = 0x01000000u;
    if (bl.enable && !bl.logic) {
        const uint32_t eq_rgb = encode_blend_eq(bl.eq_rgb);
        const uint32_t eq_a   = encode_blend_eq(bl.eq_a);
        blend_reg = 1u |
                    (encode_blend_factor(bl.src_rgb, false) << 1) |
                    (encode_blend_factor(bl.dst_rgb, false) << 5) |
                    (encode_blend_factor(bl.src_a, true) << 9) |
                    (encode_blend_factor(bl.dst_a, true) << 13) |
                    (eq_rgb << 17) | (eq_a << 20) | 0x01000000u;
    }
    const bool alpha_on = st.ff && st.ff->alpha_func != abi::PipeCompare::kAlways;
    const uint32_t alpha_reg = alpha_on
        ? (1u | (encode_compare(st.ff->alpha_func) << 1) | (clamp_u8(st.ff->alpha_ref) << 8))
        : (encode_compare(abi::PipeCompare::kAlways) << 1);
    const uint32_t bc_rg = clamp_u10(st.blend_color[0]) | (clamp_u10(st.blend_color[1]) << 16);
    const uint32_t bc_ba = clamp_u10(st.blend_color[2]) | (clamp_u10(st.blend_color[3]) << 16);
    const Rw blend_rw[4] = {
        {kRBlend,        blend_reg},
        {kRAlphaTest,    alpha_reg},
        {kRBlendConstBa, bc_ba},
        {kRBlendConstRg, bc_rg},
    };
    if (!cs_reglist(d, blend_rw, 4u)) return false;

    // 4. Depth & Stencil (0x12c8, 0x12cc, 0x12d0, z-clip 0x12c0/0x12c4).
    const uint32_t zfunc_reg =
        ((faa ? 7u : 8u) << 17) |
        (st.ds.depth_test ? 1u : (faa ? 1u : 0u)) |
        (encode_compare(st.ds.depth_test ? st.ds.depth_func : (faa ? abi::PipeCompare::kAlways : abi::PipeCompare::kLess)) << 1) |
        (st.ds.stencil ? (1u << 4) : 0u) |
        (encode_compare(st.ds.stencil ? st.ds.front.func : abi::PipeCompare::kAlways) << 5) |
        (encode_stencil_op(st.ds.stencil ? st.ds.front.fail : abi::PipeStencilOp::kKeep) << 8) |
        (encode_stencil_op(st.ds.stencil ? st.ds.front.zfail : abi::PipeStencilOp::kKeep) << 11) |
        (encode_stencil_op(st.ds.stencil ? st.ds.front.zpass : abi::PipeStencilOp::kKeep) << 14);
    const uint32_t sref_reg = ((st.ds.stencil ? st.ds.front.mask : 0xFFu) & (faa ? ~1u : ~0u)) |
                              (static_cast<uint32_t>(st.ds.stencil ? st.ds.front.ref : 0u) << 8);
    const uint32_t zwrite_reg = ((st.ds.stencil ? st.ds.front.writemask : 0xFFu) & (faa ? ~1u : ~0u)) |
                                ((st.ds.depth_test && st.ds.depth_write) ? 0x100u : 0u);
    const Rw ds_rw[5] = {
        {kRZFunc,       zfunc_reg},
        {kRStencilRef,  sref_reg},
        {kRZWrite,      zwrite_reg},
        {0x12C0u,       0x80000000u},
        {0x12C4u,       0x7FFFFFFFu},
    };
    if (!cs_reglist(d, ds_rw, 5u)) return false;

    // 5. Render target & depth surfaces, colour mask, MemLevels, DWGCTL, guardband.
    const uint32_t color_cpp = (st.color[0].fmt == gpu::pipe::PipeFmt::kB5G6R5Unorm) ? 2u : 4u;
    const uint32_t color_fmt = (color_cpp == 2u) ? kFmtRgb565 : kFmtArgb8888;
    uint32_t col_mask = 0xFFFFFFFFu;
    if (color_cpp == 2u) {
        const uint32_t m = ((bl.color_mask & 4u) ? 0x001Fu : 0u) |
                           ((bl.color_mask & 2u) ? 0x07E0u : 0u) |
                           ((bl.color_mask & 1u) ? 0xF800u : 0u);
        col_mask = m | (m << 16);
    } else {
        col_mask = ((bl.color_mask & 4u) ? 0x000000FFu : 0u) |
                   ((bl.color_mask & 2u) ? 0x0000FF00u : 0u) |
                   ((bl.color_mask & 1u) ? 0x00FF0000u : 0u) |
                   ((bl.color_mask & 8u) ? 0xFF000000u : 0u);
    }
    const Rw surf_rw[4] = {
        {kRSurf0Base,     static_cast<uint32_t>(st.color[0].mem.vram)},
        {kRSurf0Base + 4, surf_cfg(st.color[0].pitch / color_cpp, color_fmt, 2u)},
        {0x1230u,         0u},
        {0x1234u,         faa ? kFaaSlot2Cfg : 0x32020000u},
    };
    if (!cs_reglist(d, surf_rw, 4u)) return false;
    if (st.zs.valid()) {
        const Rw z_rw[2] = {
            {kRSurf1Base,     static_cast<uint32_t>(st.zs.mem.vram)},
            {kRSurf1Base + 4, surf_cfg(st.zs.pitch / 4u, kFmtS8Z24, 2u)},
        };
        if (!cs_reglist(d, z_rw, 2u)) return false;
    }

    const uint32_t memlevels = faa ? kFaaMemlevels
        : ((static_cast<uint64_t>(st.color[0].width) * st.color[0].height > 250000u)
           ? 0x3FFF9084u : 0x3FFF8842u);
    const uint32_t rop = bl.logic ? (static_cast<uint32_t>(bl.logic_op) & 0xFu) : 0xCu;
    const uint32_t dwgctl = (rop << 4) | 3u;
    const uint32_t guardband = faa ? kFaaDrawGuard
                             : (is_lx_or_p690 ? 0x41F80000u : 0x42000000u);
    const Rw misc_rw[6] = {
        {0x1318u,     0u},
        {kRFcol,      0u},
        {kRColMask,   col_mask},
        {kRWatermark, memlevels},
        {kRDwgCtl,    dwgctl},
        {kRGuardband, guardband},
    };
    if (!cs_reglist(d, misc_rw, 6u)) return false;

    // 6. Texture unit reset & binding (supports 2D, Cube, Volume, mipmaps, border colour).
    const Rw tex_reset[5] = {
        {0x121Cu,          0u},
        {kRTexEnable,      0x0001000Fu},
        {kRTexEnable + 4,  0u},
        {kRTexEnable + 8,  0u},
        {kRTexEnable + 12, 0u},
    };
    if (!cs_reglist(d, tex_reset, 5u)) return false;

    if (units > 0u) {
        for (uint32_t u = 0; u < units && u < 4u; ++u) {
            const auto& tb = st.tex[1][u];
            if (!tb.bound() || tb.tex.width == 0u || tb.tex.height == 0u) continue;
            const auto& tex = tb.tex;
            const auto& smp = tb.samp;
            uint32_t texelcode = 2u;
            const uint32_t t_fmt = tex_format_code(tex.fmt, texelcode);
            const uint32_t t_type = (tex.target == abi::PipeTexTarget::kCube) ? 1u
                                  : (tex.target == abi::PipeTexTarget::k3D) ? 2u : 0u;
            const uint32_t coord_mode = (t_type != 0u) ? 6u : 4u;
            const uint32_t minf = (smp.min == abi::PipeFilter::kLinear) ? 2u : 0u;
            const uint32_t magf = (smp.mag == abi::PipeFilter::kLinear) ? 2u : 0u;
            const uint32_t mipf = (smp.mip == abi::PipeMipFilter::kLinear) ? 2u
                                : (smp.mip == abi::PipeMipFilter::kNearest) ? 1u : 0u;
            const uint32_t filt = 0x01C01000u | minf | (magf << 3) | (mipf << 6);
            const uint32_t wrap = 0xF0000000u | encode_wrap(smp.wrap[0]) |
                                  (encode_wrap(smp.wrap[1]) << 3) | (encode_wrap(smp.wrap[2]) << 6);
            const uint32_t max_lvl = tex.levels > 1u ? ((tex.levels - 1u) & 0xFu) : 0u;
            const uint32_t slices = tex.depth > 1u ? (tex.depth & 0xFFFu) : 1u;
            const uint32_t pipes = is_lx_or_p690 ? (u == 0u ? 1u : (u == 1u ? 4u : (1u << u)))
                                                 : (units > 2u ? (1u << u) : (0x3u << (2u * u)));
            const uint32_t border = (clamp_u8(smp.border[3]) << 24) | (clamp_u8(smp.border[0]) << 16) |
                                    (clamp_u8(smp.border[1]) << 8) | clamp_u8(smp.border[2]);
            const Rw tu_rw[11] = {
                {kRTexEnable + u * 4u, 0x00000100u | (coord_mode << 16) | pipes},
                {kRTexSurfBase,        static_cast<uint32_t>(tex.mem.vram)},
                {kRTexSurfW,           (tex.width & 0x3FFFu) | (texelcode << 16) | (t_type << 19) | (t_fmt << 24)},
                {kRTexSurfH,           (tex.height & 0x3FFFu) | (slices << 16) | (max_lvl << 28)},
                {kRTexFilter,          filt},
                {kRTexWrap,            wrap},
                {0x11D4u,              0u},
                {0x11D8u,              0u},
                {0x11CCu,              0xFFFFFFFFu},
                {0x11D0u,              0u},
                {kRTexBorder,          border},
            };
            if (!cs_reglist(d, tu_rw, 11u)) return false;
        }
        const Rw tunk_rw[3] = {
            {kRTexUnk10Fc, 0x3E4CCCCDu},
            {kRTexUnk1330, 0x3E4CCCCDu},
            {kRTexUnk1334, 0x3F800000u},
        };
        if (!cs_reglist(d, tunk_rw, 3u)) return false;
    }
    return true;
}

bool draw_tris(FbDev* self, const gpu::pipe::State& st, const tnl::Batch& batch) {
    auto* d = reinterpret_cast<ParheliaDev*>(self);
    if (!d || !d->engine_ok || !d->warp_ok || d->hung || !d->vtx_cpu) return false;
    if (batch.verts < 3u) return true;
    if (!st.color[0].valid()) return false;

    const bool is_lx_or_p690 = (d->chip->output_family != OutputFamily::kOriginal);
    const bool faa = (st.color[0].samples > 1u);
    const uint32_t max_units = d->chip->tex_units;
    const uint32_t units = batch.units > max_units ? max_units : batch.units;
    const uint32_t dw_per_vtx = 5u + units * 2u; // x, y, z, rhw, packed_argb [, s0, t0 ...]
    const uint32_t warp_entry = (units == 0u) ? kWarpAddrPassthrough
                              : (units == 1u) ? kWarpAddrTextured
                                              : kWarpAddrMultitex;
    const bool fog_on = st.ff && st.ff->fog != abi::PipeFog::kOff;

    if (!cs_begin(*d) || !emit_3d_state(*d, st, units, faa)) return false;

    // Vertex format, attribute descriptors (xyzw + packed ARGB + st0..stN), ATTR_MAP0/1.
    const Rw vfmt_rw[4] = {
        {0x1120u, 0x45FFC5FFu},
        {0x1124u, 0xC5FF45FFu},
        {0x1128u, 0u},
        {0x112Cu, 0x3F800000u},
    };
    if (!cs_reglist(*d, vfmt_rw, 4u)) return false;

    Rw desc[8];
    size_t nd = 0;
    desc[nd++] = {kRDesc, 0x23C00000u};
    desc[nd++] = {kRDesc, (units == 0u ? 0x80000000u : 0u) | 0x20456040u};
    for (uint32_t u = 0; u < units; ++u) {
        const bool last = (u + 1u == units);
        desc[nd++] = {kRDesc, (last ? 0x80000000u : 0u) | 0x20C00000u |
                              ((7u + u) << 16) | ((5u + 2u * u) << 4)};
    }
    desc[nd++] = {kRDesc, 0u};

    uint32_t attr_present = 0x0003u | (fog_on ? 0x20u : 0u);
    for (uint32_t u = 0; u < units; ++u) attr_present |= (0x100u << u);
    const Rw attr_rw[3] = {
        {kRAttrPresent, attr_present},
        {kRAttrMap0,    0x00287210u},
        {kRAttrMap1,    0x00006543u},
    };
    if (!cs_reglist(*d, attr_rw, 3u)) return false;

    const uint32_t cull_bits = (st.rs.cull == abi::PipeCull::kFront) ? 1u
                             : (st.rs.cull == abi::PipeCull::kBack)  ? 2u : 0u;
    const uint32_t pipectl = (0x0200200Cu & ~0x03001003u) | (2u << 24) | cull_bits;
    const Rw warp_bind[3] = {
        {kRWarpEntry,  warp_entry},
        {kRWarpEntry2, warp_entry},
        {kRWarpPage,   2u},
    };
    if (!cs_bindpacket(*d, kWarpModeTri, warp_bind, 3u, true)) return false;

    const Rw pipe_rw[7] = {
        {kRStrobe,   0u},
        {kRWarpMode, kWarpModeTri},
        {kRWarpMode, kWarpModeTri},
        {kRWarpMode, 2u},
        {kRPipeCtl,  pipectl},
        {0x111Cu,    0x00000FDBu},
        {0x1144u,    0u},
    };
    if (!cs_reglist(*d, pipe_rw, 7u)) return false;

    const Rw vfetch_rw[3] = {
        {kRVtxCapHi,  0u},
        {kRVtxCap,    p3d_vtxcap(dw_per_vtx)},
        {kRDescIndex, 0u},
    };
    if (!cs_reglist(*d, vfetch_rw, 3u) || !cs_reglist(*d, desc, nd)) return false;

    // Fragment Combiner stages (pipe merge + texenv + pads).
    if (units > 0u) {

        // Pipe-merge stage in slot 0 (ADD t0, t0, t1), then texenv stages + pads.
        const Rw merge0[8] = {
            {kRCombRgb,    0x00004000u},
            {kRCombAlpha,  0x00004000u},
            {kRCombRgb1,   0x00000C00u},
            {kRCombAlpha1, 0x00000C00u},
            {0x1278u, 0u}, {0x127Cu, 0u}, {0x1280u, 0u}, {0x1284u, 0u},
        };
        if (!cs_reglist(*d, merge0, 8u)) return false;

        if (units == 1u) {
            if (!emit_texenv_stage(*d, 2u, 0u, true, st.ff ? &st.ff->unit[0] : nullptr)) return false;
            if (!emit_comb_pad(*d, 4u) || !emit_comb_pad(*d, 8u) || !emit_comb_pad(*d, 10u)) return false;
        } else {
            const uint32_t ta1 = is_lx_or_p690 ? 0x00004040u : 0x0000C040u;
            const Rw merge1[8] = {
                {kRCombRgb,    ta1 | 2u},
                {kRCombAlpha,  ta1},
                {kRCombRgb1,   0x00100C00u},
                {kRCombAlpha1, 0x00100C00u},
                {0x1278u, 0u}, {0x127Cu, 0u}, {0x1280u, 0u}, {0x1284u, 0u},
            };
            if (!cs_reglist(*d, merge1, 8u)) return false;
            if (!emit_texenv_stage(*d, 4u, 0u, true, st.ff ? &st.ff->unit[0] : nullptr)) return false;
            if (!emit_texenv_stage(*d, 8u, 1u, false, st.ff ? &st.ff->unit[1] : nullptr)) return false;
            if (!emit_comb_pad(*d, 10u)) return false;
        }
    } else {
        // Untextured: MOV_sat r0, v0 in slot 0 + identity pads in 2/4/8/10.
        const Rw untex[8] = {
            {kRCombRgb,    0x00000200u},
            {kRCombAlpha,  0x00000200u},
            {kRCombRgb1,   0x01400400u},
            {kRCombAlpha1, 0x01400400u},
            {0x1278u, 0u}, {0x127Cu, 0u}, {0x1280u, 0u}, {0x1284u, 0u},
        };
        if (!cs_reglist(*d, untex, 8u)) return false;
        if (!emit_comb_pad(*d, 2u) || !emit_comb_pad(*d, 4u) ||
            !emit_comb_pad(*d, 8u) || !emit_comb_pad(*d, 10u)) return false;
    }

    // 9. Stream 0 bind + PRIMWORD + 0x97 draw packets (avoiding 9-vertex erratum).
    const Rw draw_arm[3] = {
        {kRPrimWord, 0x00063002u}, // triangles, PCI bus-master fetch
        {kRStream0,  3u},
        {kRStride0,  4u},
    };
    if (!cs_reglist(*d, draw_arm, 3u)) return false;

    const uint32_t max_verts_buf = (kVtxBytes / 4u) / dw_per_vtx;
    uint32_t v = 0;
    while (v + 3u <= batch.verts) {
        uint32_t chunk = batch.verts - v;
        chunk -= chunk % 3u;
        if (chunk > 24u) chunk = 24u; // Vendor 8-triangle cadence
        if (chunk == 9u) chunk = 6u;  // Avoid Parhelia 9-vertex hardware erratum
        if (d->vtx_len + chunk * dw_per_vtx > max_verts_buf * dw_per_vtx) {
            if (!cs_submit(*d, true) || !cs_begin(*d)) return false;
        }
        const uint32_t vstart_dw = d->vtx_len;
        uint32_t* out = d->vtx_cpu + vstart_dw;
        for (uint32_t i = 0; i < chunk; ++i) {
            const tnl::Vertex& vx = batch.vertex(v + i);
            *out++ = abi::cpu_to_le32(f2u(vx.x));
            *out++ = abi::cpu_to_le32(f2u(vx.y));
            *out++ = abi::cpu_to_le32(f2u(vx.z));
            *out++ = abi::cpu_to_le32(f2u(vx.rhw));
            *out++ = abi::cpu_to_le32(tnl::color_with_spec(vx));
            for (uint32_t u = 0; u < units; ++u) {
                const float* tc = batch.tex(v + i, u);
                *out++ = abi::cpu_to_le32(f2u(tc[0]));
                *out++ = abi::cpu_to_le32(f2u(tc[1]));
            }
        }
        d->vtx_len += chunk * dw_per_vtx;
        const uint32_t bus_start = d->vtx_bus + vstart_dw * 4u;
        const uint32_t bus_end   = d->vtx_bus + d->vtx_len * 4u;
        if (!cs_draw_vtx(*d, dw_per_vtx, bus_start, bus_end)) return false;
        v += chunk;
    }

    return cs_submit(*d, false);
}

} // namespace fb::parhelia
