// Intel 3D pipeline state, the parts Gen7.5 and Gen12 have in common: API enums, URB split, constants, surfaces and viewports
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// The templates fill the structures of the generation's genxml header, whose fields have the same names there.

#pragma once

#include "render.h"

namespace fb::INTEL_NS {

namespace P = gpu::pipe;
namespace S = gpu::shader;

inline constexpr float kHwMaxLod = 14.0f;
// Barycentric interpolation bits of eu::Program::bary_mask (WM BarycentricInterpolationMode order)
inline constexpr uint32_t kBaryNonPersp = 0x38;

inline uint32_t fbits(float f) {
    uint32_t u;
    __builtin_memcpy(&u, &f, 4);
    return u;
}

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
inline float minf(float a, float b) { return a < b ? a : b; }
inline float maxf(float a, float b) { return a > b ? a : b; }
inline uint64_t minu(uint64_t a, uint64_t b) { return a < b ? a : b; }
inline uint64_t maxu(uint64_t a, uint64_t b) { return a > b ? a : b; }

// Round to nearest through int32: 32-bit ppc lacks the 64-bit float conversion helpers.
inline float roundf_(float v) {
    v = clampf(v, -1e9f, 1e9f);
    return static_cast<float>(static_cast<int32_t>(v >= 0 ? v + 0.5f : v - 0.5f));
}

// The URB behind the push constants: entries of each stage and where they start, in chunks of 8 KB
struct UrbSplit {
    uint32_t vs = 0, hs = 0, ds = 0, gs = 0;
    uint32_t vs_start = 0, hs_start = 0, ds_start = 0, gs_start = 0;
};

struct UrbLimits {
    uint32_t kb, push_kb;                    // push constants come first
    uint32_t vs_min, vs_max, gs_min, gs_max; // entries
    uint32_t hs_min = 0, hs_max = 0, ds_min = 0, ds_max = 0;
};

// Each stage gets its minimum and a share of the rest by what it could use (intel_get_urb_config).
inline UrbSplit urb_split(const UrbLimits& l, const UrbRows& rows) {
    struct Stage {
        uint32_t rows, min, max, n = 0, want = 0;
        uint32_t chunks(uint32_t count) const { return (count * rows * 64 + 8191) / 8192; }
        uint32_t entries() const {
            if (!rows) return 0;
            const uint32_t c = n * 8192 / (rows * 64), e = c < max ? c : max;
            return rows < 9 ? e & ~7u : e;
        }
    };
    Stage st[] = {{rows.vs, l.vs_min, l.vs_max}, {rows.hs, l.hs_min, l.hs_max}, {rows.ds, l.ds_min, l.ds_max}, {rows.gs, l.gs_min, l.gs_max}};
    uint32_t room = (l.kb - l.push_kb) / 8, wants = 0;
    for (Stage& x : st) {
        if (!x.rows) continue;
        x.n = x.chunks(x.rows < 9 ? (x.min + 7) & ~7u : x.min), x.want = x.chunks(x.max) - x.n;
        room -= x.n, wants += x.want;
    }
    room = room < wants ? room : wants;
    for (Stage& x : st) {
        if (!x.want) continue;
        const uint32_t more = (x.want * room + wants / 2) / wants;
        x.n += more, room -= more, wants -= x.want;
    }
    uint32_t start[4], at = l.push_kb / 8; // stages without entries start at the beginning
    for (uint32_t i = 0; i < 4; ++i) start[i] = st[i].rows ? at : l.push_kb / 8, at += st[i].n;
    return {st[0].entries(), st[1].entries(), st[2].entries(), st[3].entries(), start[0], start[1], start[2], start[3]};
}

template <class T> uint32_t* put_cmd(Batch& b, const T& s) {
    uint32_t* p = b.dw(T::kLength);
    if (p) s.pack(p);
    return p;
}

// GL_CLAMP has no TCM mode: nearest filtering clamps to the edge texel, linear filtering clamps to the border
// with the shader clamping the coordinates to [0, 1] (clamp_variant, like i965's gl_clamp_mask).
inline uint32_t wrap_mode(abi::PipeWrap w, bool linear) {
    switch (w) {
    case abi::PipeWrap::kClamp: return linear ? 4 : 2;
    case abi::PipeWrap::kRepeat: return 0;            // TCM_WRAP
    case abi::PipeWrap::kMirroredRepeat: return 1;    // TCM_MIRROR
    case abi::PipeWrap::kClampToEdge: return 2;       // TCM_CLAMP
    case abi::PipeWrap::kClampToBorder: return 4;     // TCM_CLAMP_BORDER
    case abi::PipeWrap::kMirrorClampToEdge: return 5; // TCM_MIRROR_ONCE
    }
    return 0;
}

// Hardware compare functions (3D_Compare_Function) per abi::PipeCompare.
inline constexpr uint32_t kCmp[] = {1, 2, 3, 4, 5, 6, 7, 0};
// SAMPLER_STATE ShadowFunction passes when the comparison is false (iris translate_shadow_func).
inline constexpr uint32_t kShadowCmp[] = {0, 4, 6, 2, 7, 3, 5, 1};

// Hardware stencil operations (3D_Stencil_Operation) per abi::PipeStencilOp.
inline uint32_t stencil_op(abi::PipeStencilOp o) {
    constexpr uint32_t kOp[] = {0, 1, 2, 3, 4, 7, 5, 6};
    return kOp[static_cast<uint32_t>(o) & 7];
}

inline uint32_t cmp_func(abi::PipeCompare c, const uint32_t* table) {
    const uint32_t i = static_cast<uint32_t>(c);
    return table[i < 8 ? i : 7];
}

// All of SAMPLER_STATE but the LOD clamp mode
template <class SAMPLER_STATE> SAMPLER_STATE sampler_state(const P::Sampler& s, const HwSurf& t, uint32_t border_off) {
    SAMPLER_STATE x;
    const bool filter = !t.integer;
    const bool lin_min = filter && s.min == abi::PipeFilter::kLinear;
    const bool lin_mag = filter && s.mag == abi::PipeFilter::kLinear;
    x.MinModeFilter = lin_min ? SAMPLER_STATE::MAPFILTER_LINEAR : SAMPLER_STATE::MAPFILTER_NEAREST;
    x.MagModeFilter = lin_mag ? SAMPLER_STATE::MAPFILTER_LINEAR : SAMPLER_STATE::MAPFILTER_NEAREST;
    x.MipModeFilter = s.mip == abi::PipeMipFilter::kNone      ? SAMPLER_STATE::MIPFILTER_NONE
                      : s.mip == abi::PipeMipFilter::kNearest || !filter ? SAMPLER_STATE::MIPFILTER_NEAREST
                                                                         : SAMPLER_STATE::MIPFILTER_LINEAR;
    if (s.max_aniso >= 2 && filter) {
        if (lin_min) x.MinModeFilter = SAMPLER_STATE::MAPFILTER_ANISOTROPIC;
        if constexpr (requires { x.AnisotropicAlgorithm; }) x.AnisotropicAlgorithm = lin_min; // since Gen7
        if (lin_mag) x.MagModeFilter = SAMPLER_STATE::MAPFILTER_ANISOTROPIC;
        const uint32_t r = (s.max_aniso - 2) / 2;
        x.MaximumAnisotropy = r > SAMPLER_STATE::RATIO161 ? SAMPLER_STATE::RATIO161 : r;
    }
    x.UAddressMinFilterRoundingEnable = x.VAddressMinFilterRoundingEnable = x.RAddressMinFilterRoundingEnable = lin_min;
    x.UAddressMagFilterRoundingEnable = x.VAddressMagFilterRoundingEnable = x.RAddressMagFilterRoundingEnable = lin_mag;
    if (s.compare != abi::kPipeNone) x.ShadowFunction = cmp_func(static_cast<abi::PipeCompare>(s.compare), kShadowCmp);
    x.MinLOD = clampf(s.min_lod, 0.0f, kHwMaxLod), x.MaxLOD = clampf(s.max_lod, 0.0f, kHwMaxLod);
    if (s.mip == abi::PipeMipFilter::kNone && x.MinLOD > 0.0f) x.MinLOD = 0.0f, x.MagModeFilter = x.MinModeFilter; // always the base level
    x.TextureLODBias = clampf(s.lod_bias, -16.0f, 15.0f);
    if (t.type == kSurftypeCube && !s.cube_faces) {
        // seamless cube filtering, all coordinates in CUBE mode (i965 genX_state_upload.c)
        // UNVERIFIED: edge texels against the software pipe's cube sampling
        x.CubeSurfaceControlMode = 1; // override
        x.TCXAddressControlMode = x.TCYAddressControlMode = x.TCZAddressControlMode = 3;
    } else {
        const bool linear = s.min == abi::PipeFilter::kLinear || s.mag == abi::PipeFilter::kLinear;
        x.TCXAddressControlMode = wrap_mode(s.wrap[0], linear);
        x.TCYAddressControlMode = wrap_mode(s.wrap[1], linear);
        x.TCZAddressControlMode = wrap_mode(s.wrap[2], linear);
    }
    x.NonnormalizedCoordinateEnable = s.unnormalized;
    x.BorderColorPointer = border_off;
    return x;
}

// BLENDFACTOR_* (3D_Color_Buffer_Blend_Factor); destination alpha is 1 for targets without alpha, the second
// source's with alpha to one, which the hardware applies to the first only
inline uint32_t blend_factor(abi::PipeBlendFactor f, bool dst_alpha_one, bool src1_alpha_one) {
    using F = abi::PipeBlendFactor;
    switch (f) {
    case F::kZero: return 0x11;
    case F::kOne: return 0x01;
    case F::kSrcColor: return 0x02;
    case F::kOneMinusSrcColor: return 0x12;
    case F::kDstColor: return 0x05;
    case F::kOneMinusDstColor: return 0x15;
    case F::kSrcAlpha: return 0x03;
    case F::kOneMinusSrcAlpha: return 0x13;
    case F::kDstAlpha: return dst_alpha_one ? 0x01 : 0x04;
    case F::kOneMinusDstAlpha: return dst_alpha_one ? 0x11 : 0x14;
    case F::kConstColor: return 0x07;
    case F::kOneMinusConstColor: return 0x17;
    case F::kConstAlpha: return 0x08;
    case F::kOneMinusConstAlpha: return 0x18;
    case F::kSrcAlphaSaturate: return dst_alpha_one ? 0x11 : 0x06; // min(As, 1 - 1) = 0
    case F::kSrc1Color: return 0x09;
    case F::kOneMinusSrc1Color: return 0x19;
    case F::kSrc1Alpha: return src1_alpha_one ? 0x01 : 0x0a;
    case F::kOneMinusSrc1Alpha: return src1_alpha_one ? 0x11 : 0x1a;
    }
    return 0x01;
}

// GL logic op order to LOGICOP_*, whose bit n is the result for source / destination bits s d = n.
inline uint32_t logic_op(abi::PipeLogicOp op) {
    constexpr uint8_t kMap[] = {0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15}, kCopy = 12;
    const auto k = static_cast<uint32_t>(op);
    return k < sizeof(kMap) ? kMap[k] : kCopy;
}

// MIN / MAX ignore the factors in GL; program ONE like i965 (brw_cc.c).
template <class BLEND_STATE_ENTRY>
void blend_entry(BLEND_STATE_ENTRY& e, const P::Blend& bl, bool integer, bool alpha_one, bool to_one) {
    e.ColorBufferBlendEnable = bl.enable && !integer && !bl.logic;
    e.LogicOpEnable = bl.logic, e.LogicOpFunction = logic_op(bl.logic_op);
    const bool mm_c = bl.eq_rgb == abi::PipeBlendEq::kMin || bl.eq_rgb == abi::PipeBlendEq::kMax;
    const bool mm_a = bl.eq_a == abi::PipeBlendEq::kMin || bl.eq_a == abi::PipeBlendEq::kMax;
    e.SourceBlendFactor = mm_c ? 1 : blend_factor(bl.src_rgb, alpha_one, to_one);
    e.DestinationBlendFactor = mm_c ? 1 : blend_factor(bl.dst_rgb, alpha_one, to_one);
    e.SourceAlphaBlendFactor = mm_a ? 1 : blend_factor(bl.src_a, alpha_one, to_one);
    e.DestinationAlphaBlendFactor = mm_a ? 1 : blend_factor(bl.dst_a, alpha_one, to_one);
    e.ColorBlendFunction = static_cast<uint32_t>(bl.eq_rgb);
    e.AlphaBlendFunction = static_cast<uint32_t>(bl.eq_a);
    e.WriteDisableRed = !(bl.color_mask & 1), e.WriteDisableGreen = !(bl.color_mask & 2);
    e.WriteDisableBlue = !(bl.color_mask & 4), e.WriteDisableAlpha = !(bl.color_mask & 8);
    e.PreBlendColorClampEnable = e.PostBlendColorClampEnable = true;
    e.ColorClampRange = BLEND_STATE_ENTRY::COLORCLAMP_RTFORMAT;
}

inline bool indep_alpha(const P::Blend& b) {
    return b.enable && (b.src_rgb != b.src_a || b.dst_rgb != b.dst_a || b.eq_rgb != b.eq_a);
}

inline uint32_t topology(const DrawSetup& s) {
    switch (s.draw.prim) {
    case abi::PipePrim::kPoints: return 1;
    case abi::PipePrim::kLines: return 2;
    case abi::PipePrim::kLineLoop: return 16;
    case abi::PipePrim::kLineStrip: return 3;
    case abi::PipePrim::kTriangles: return 4;
    case abi::PipePrim::kTriangleStrip: return 5;
    case abi::PipePrim::kTriangleFan: return 6;
    case abi::PipePrim::kQuads: return 7;      // _3DPRIM_QUADLIST
    case abi::PipePrim::kQuadStrip: return 8;  // _3DPRIM_QUADSTRIP
    case abi::PipePrim::kPolygon: return 0x0e; // _3DPRIM_POLYGON
    case abi::PipePrim::kLinesAdj: return 9;   // _3DPRIM_LINELIST_ADJ and following
    case abi::PipePrim::kLineStripAdj: return 10;
    case abi::PipePrim::kTrianglesAdj: return 11;
    case abi::PipePrim::kTriangleStripAdj: return 12;
    case abi::PipePrim::kPatches: return 0x20 + s.patch_vertices - 1; // _3DPRIM_PATCHLIST_1 and following
    }
    return 4;
}

inline bool points_or_lines(const DrawSetup& s) {
    if (s.rs.poly_front != abi::PipePolyMode::kFill || s.rs.poly_back != abi::PipePolyMode::kFill) return true;
    if (s.gs) return s.gs_out != S::GsPrim::kTriangles;
    if (s.tes) return s.point_mode || s.domain == S::Domain::kIsolines;
    const abi::PipePrim p = s.draw.prim;
    return p == abi::PipePrim::kPoints || p == abi::PipePrim::kLines || p == abi::PipePrim::kLineLoop ||
           p == abi::PipePrim::kLineStrip || p == abi::PipePrim::kLinesAdj || p == abi::PipePrim::kLineStripAdj;
}

inline uint32_t fill_mode(abi::PipePolyMode m) {
    return m == abi::PipePolyMode::kLine ? 1 : m == abi::PipePolyMode::kPoint ? 2 : 0;
}

// Binding table size: render targets 0..7, textures from kBtTex, pulled constants from kBtCbuf, storage buffers from kBtBuf,
// images up to image_end, gathers from kBtGather.
inline uint32_t bt_entries(const eu::Program& p, bool fs, uint32_t nrt, uint32_t image_end = 0) {
    uint32_t n = fs ? 1 : 0;
    if (fs) {
        for (uint32_t i = 0; i < P::kMaxTargets; ++i)
            if (p.color_mask >> i & 1) n = n > i + 1 ? n : i + 1;
        n = n > nrt ? n : nrt;
    }
    for (uint32_t u = 0; u < eu::kMaxTexUnits; ++u)
        if (p.tex_mask >> u & 1) n = n > eu::kBtTex + u + 1 ? n : eu::kBtTex + u + 1;
    if (p.pull.size()) n = eu::kBtCbuf + static_cast<uint32_t>(p.pull.size());
    if (p.sbuf_mask) n = eu::kBtBuf + 32 - static_cast<uint32_t>(__builtin_clz(p.sbuf_mask));
    if (p.gather_mask) n = eu::kBtGather + 32 - static_cast<uint32_t>(__builtin_clz(p.gather_mask));
    return image_end > n ? image_end : n;
}

inline uint32_t sampler_count(uint32_t n) {
    const uint32_t c = (n + 3) / 4;
    return c > 4 ? 4 : c;
}

struct StageState {
    uint32_t bt = 0, nbt = 0;        // binding table offset and entries
    uint32_t samplers = 0, nsamp = 0; // SAMPLER_STATE table
    uint32_t push = 0;               // push constant buffer offset
};

// Writes eu::Program::push vec4s, gathered from the constant buffers and the driver values, to the state at offset out.
// copied: the command streamer fills in some of them, copy(b, to, from) with the state offset and GPU address of a dword
template <class Copy>
void push_data(Batch& b, const eu::Program& p, const HwCbuf* cb, const HwCbuf& drv, uint32_t out, bool& copied, Copy&& copy) {
    for (uint32_t k = 0; k < p.push.size() && k < 2 * p.push_regs; ++k) {
        const eu::PushRef& r = p.push[k];
        uint32_t* dst = &b.state[out / 4 + 4 * k];
        if (r.binding != eu::kDriverCb && r.binding >= P::kMaxCbufs) continue;
        const HwCbuf& c = r.binding == eu::kDriverCb ? drv : cb[r.binding];
        const uint64_t at = uint64_t{r.vec4} * 16;
        if (at >= c.bytes) continue; // beyond the bound range: zero, also the rest of a vec4
        const uint32_t n = c.bytes - at < 16 ? static_cast<uint32_t>(c.bytes - at) / 4 : 4;
        if (c.cpu) {
            __builtin_memcpy(dst, c.cpu + at, n * 4);
        } else {
            // UBO data in VRAM: copied by the command streamer ahead of the constant fetch
            // UNVERIFIED: visibility to the push constant fetch after the CS-stall / constant-invalidate PIPE_CONTROL
            copied = true;
            for (uint32_t w = 0; w < n; ++w) copy(b, out + 16 * k + 4 * w, c.addr + at + 4 * w);
        }
    }
}

template <class Copy>
bool push_constants(Batch& b, const eu::Program& p, const StageBind& bind, const uint32_t drv[4], uint32_t& out, bool& copied, Copy&& copy) {
    if (!p.push_regs) return true;
    uint32_t all[eu::kCsSizes][4]; // with the sizes of images
    const bool images = bind.image_end;
    __builtin_memcpy(all[0], drv, 16);
    if (images) __builtin_memcpy(all[1], bind.driver[1], sizeof(all) - 16);
    uint32_t* q = nullptr;
    out = b.alloc(p.push_regs * 32, 32, &q);
    if (q) push_data(b, p, bind.cb, {reinterpret_cast<const uint8_t*>(all), 0, images ? uint32_t{sizeof(all)} : 16u}, out, copied, copy);
    return !b.oom;
}

// Surface states and binding table of one stage with nrt render targets. Hw describes the generation: kSurf and kAddr are the size of
// RENDER_SURFACE_STATE and the place of the address in it, surf() and raw() fill it, sampler() and border() the others.
template <class Hw>
bool stage_surfaces(Batch& b, const HwSurf* rt, uint32_t nrt, const StageBind& bind, const eu::Program& p, uint32_t null_ss,
                    StageState& st) {
    for (uint32_t i = 0; i < st.nbt; ++i) b.state[st.bt / 4 + i] = null_ss;
    for (uint32_t i = 0; i < nrt && i < st.nbt; ++i) {
        if (!rt[i].bound()) continue; // unbound target keeps the null surface
        uint32_t* q = nullptr;
        const uint32_t off = b.alloc(Hw::kSurf, Hw::kSurf, &q);
        if (!q) return false;
        Hw::surf(q, rt[i], true);
        b.state[st.bt / 4 + i] = off;
    }
    for (uint32_t u = 0; u < eu::kMaxTexUnits; ++u) {
        if (!(p.tex_mask >> u & 1)) continue;
        uint32_t* q = nullptr;
        const uint32_t off = b.alloc(Hw::kSurf, Hw::kSurf, &q);
        if (!q) return false;
        Hw::surf(q, bind.tex[u], false);
        if (bind.tex[u].local) b.reloc_state(off + Hw::kAddr, true);
        b.state[st.bt / 4 + eu::kBtTex + u] = off;
        if (!(p.gather_mask >> u & 1)) continue;
        HwSurf t = bind.tex[u];
        if (!gather_surface(t)) {
            b.state[st.bt / 4 + eu::kBtGather + u] = off;
            continue;
        }
        const uint32_t own = b.alloc(Hw::kSurf, Hw::kSurf, &q);
        if (!q) return false;
        Hw::surf(q, t, false);
        if (t.local) b.reloc_state(own + Hw::kAddr, true);
        b.state[st.bt / 4 + eu::kBtGather + u] = own;
    }
    for (uint32_t k = 0; k < p.pull.size(); ++k) {
        const uint16_t n = p.pull[k];
        if (n >= P::kMaxCbufs) continue;
        const HwCbuf& c = bind.cb[n];
        if (!c.bytes) continue;
        uint64_t addr = c.addr;
        uint32_t data = 0;
        if (c.cpu) {
            data = b.put(c.cpu, c.bytes, 64);
            if (b.oom) return false;
            addr = data;
        }
        uint32_t* q = nullptr;
        const uint32_t off = b.alloc(Hw::kSurf, Hw::kSurf, &q);
        if (!q) return false;
        Hw::raw(q, addr, c.bytes);
        if (c.cpu) b.reloc_state(off + Hw::kAddr);
        b.state[st.bt / 4 + eu::kBtCbuf + k] = off;
    }
    for (uint32_t k = 0; k < eu::kMaxBufs; ++k) {
        if (!(p.sbuf_mask >> k & 1) || !bind.buf[k].bytes) continue;
        uint32_t* q = nullptr;
        const uint32_t off = b.alloc(Hw::kSurf, Hw::kSurf, &q);
        if (!q) return false;
        Hw::raw(q, bind.buf[k].addr, bind.buf[k].bytes);
        b.state[st.bt / 4 + eu::kBtBuf + k] = off;
    }
    for (const ImageSurf& i : bind.images) {
        uint32_t* q = nullptr;
        const uint32_t off = b.alloc(Hw::kSurf, Hw::kSurf, &q);
        if (!q) return false;
        if (i.surf.pitch == 1 && !i.surf.format) Hw::raw(q, i.surf.addr, i.surf.width);
        else Hw::surf(q, i.surf, i.surf.native); // one level, as a target
        b.state[st.bt / 4 + i.bti] = off;
    }
    // samplers and border colours
    uint32_t n = 0;
    for (uint32_t u = 0; u < eu::kMaxTexUnits; ++u)
        if (p.tex_mask >> u & 1) n = u + 1;
    st.nsamp = n;
    if (!n) return true;
    uint32_t border[eu::kMaxTexUnits] = {};
    for (uint32_t u = 0; u < n; ++u) {
        if (!(p.tex_mask >> u & 1)) continue;
        border[u] = Hw::border(b, bind.samp[u], bind.tex[u]);
    }
    uint32_t* q = nullptr;
    st.samplers = b.alloc(16 * n, 32, &q);
    if (!q) return false;
    for (uint32_t u = 0; u < n; ++u)
        if (p.tex_mask >> u & 1) Hw::sampler(&b.state[st.samplers / 4 + 4 * u], bind.samp[u], bind.tex[u], border[u]);
    return !b.oom;
}

template <class Hw>
bool stage_surfaces(Batch& b, const DrawSetup& s, const StageBind& bind, const eu::Program& p, uint32_t null_ss,
                    StageState& st) {
    return stage_surfaces<Hw>(b, s.rt, p.stage == S::Stage::kFragment ? s.nrt : 0, bind, p, null_ss, st);
}

// Fragment input k reads the VUE slot of the matching vertex output (-1: none).
inline int32_t vue_slot(const eu::Program& vs, const eu::FsInput& in) {
    for (uint32_t k = 0; k < vs.vue.size(); ++k)
        if (vs.vue[k].sem == in.sem && vs.vue[k].index == in.index) return static_cast<int32_t>(k + 2);
    return -1;
}

// Stream output declarations of a vertex stream: VUE slots in buffer order with holes for skipped components, at most 128.
// used: the buffers written
template <class SO_DECL>
bool stream_decls(const P::StreamOut& so, const eu::Program& vs, gpu::Vec<SO_DECL>& decls, uint32_t& used, uint32_t stream = 0) {
    uint32_t next[abi::kPipeMaxStreamBuffers] = {};
    for (uint32_t i = 0; i < so.ndecl; ++i) {
        const P::StreamDecl& d = so.decl[i];
        if (d.stream != stream) continue;
        SO_DECL e;
        e.OutputBufferSlot = d.buffer;
        used |= 1u << d.buffer;
        for (uint32_t hole = (d.offset - next[d.buffer]) / 4; hole;) {
            const uint32_t n = hole < 4 ? hole : 4;
            e.HoleFlag = true, e.ComponentMask = (1u << n) - 1;
            if (!decls.push(e)) return false;
            hole -= n;
        }
        next[d.buffer] = d.offset + d.count * 4u;
        uint32_t first = d.first;
        int32_t slot = vue_slot(vs, {d.sem, d.index});
        if (d.sem == S::Sem::kPosition) slot = 1;
        if (d.sem == S::Sem::kLayer) slot = vs.layer ? 0 : -1, first = 1; // header dword
        if (d.sem == S::Sem::kViewport) slot = vs.viewport ? 0 : -1, first = 2;
        if (d.sem == S::Sem::kPointSize) slot = vs.point_size ? 0 : -1, first = 3;
        e.HoleFlag = slot < 0, e.RegisterIndex = slot < 0 ? 0 : static_cast<uint32_t>(slot);
        e.ComponentMask = ((1u << d.count) - 1) << (slot < 0 ? 0 : first);
        if (!decls.push(e)) return false;
    }
    return decls.size() <= 128;
}

// Where each fragment shader input comes from: attr, and all of sbe but the attribute count.
// prim_id(k, a): attribute k is the primitive id no shader wrote
template <class Attr, class Sbe, class PrimId>
bool sbe_attributes(const DrawSetup& s, const eu::Program& vs, const eu::Program& fs, Sbe& sbe, Attr* attr, PrimId&& prim_id) {
    // The attributes are read from 32 slots at most
    int32_t first = static_cast<int32_t>(fs.fs_first_slot);
    if (!first) {
        for (const eu::FsInput& in : fs.fs_inputs)
            if (const int32_t slot = vue_slot(vs, in); slot >= 0 && (!first || slot < first)) first = slot;
        first = first ? first & ~1 : 2;
    }
    int32_t last = first;
    for (uint32_t k = 0; k < fs.fs_inputs.size(); ++k) {
        const eu::FsInput& in = fs.fs_inputs[k];
        if (in.hole) continue;
        Attr none; // attributes without swizzle are placed where they are read
        Attr& a = k < eu::kSwizAttrs ? attr[k] : none;
        if (in.flat) sbe.ConstantInterpolationEnable |= 1u << k;
        if (in.sem == S::Sem::kPointCoord) {
            sbe.PointSpriteTextureCoordinateEnable |= 1u << k;
            continue;
        }
        const int32_t slot = vue_slot(vs, in);
        if (slot < 0 && in.sem == S::Sem::kPrimitiveId) {
            prim_id(k, a);
            continue;
        }
        if (slot < 0) {
            a.ComponentOverrideX = a.ComponentOverrideY = a.ComponentOverrideZ = a.ComponentOverrideW = true;
            a.ConstantSource = Attr::CONST_0001_FLOAT;
            continue;
        }
        a.SourceAttribute = static_cast<uint32_t>(slot - first);
        if (k >= eu::kSwizAttrs && slot != first + static_cast<int32_t>(k)) return false;
        const bool facing = (s.rs.flags & abi::kPipeRsTwoSide) && in.sem == S::Sem::kColor &&
                            vue_slot(vs, {S::Sem::kBackColor, in.index}) == slot + 1;
        if (facing) a.SwizzleSelect = Attr::INPUTATTR_FACING;
        last = slot + facing > last ? slot + facing : last;
    }
    sbe.AttributeSwizzleEnable = true;
    if (last - first >= 32) return false;
    sbe.VertexURBEntryReadOffset = static_cast<uint32_t>(first) / 2;
    sbe.VertexURBEntryReadLength = static_cast<uint32_t>(last - first) / 2 + 1;
    sbe.PointSpriteTextureCoordinateOrigin =
        s.rs.flags & abi::kPipeRsPointSpriteLowerLeft ? Sbe::LOWERLEFT : Sbe::UPPERLEFT;
    return true;
}

// Viewport transform and guardband of SF_CLIP_VIEWPORT, half: pixels from its centre to the edges
template <class SF_CLIP_VIEWPORT> SF_CLIP_VIEWPORT sf_viewport(const DrawSetup& s, const P::Viewport& v, float half = 16384.0f) {
    const bool halfz = s.rs.flags & abi::kPipeRsClipHalfZ;
    SF_CLIP_VIEWPORT vp;
    vp.ViewportMatrixElementm00 = v.w * 0.5f, vp.ViewportMatrixElementm11 = v.h * 0.5f;
    vp.ViewportMatrixElementm22 = halfz ? v.zfar - v.znear : (v.zfar - v.znear) * 0.5f;
    vp.ViewportMatrixElementm30 = v.x + v.w * 0.5f, vp.ViewportMatrixElementm31 = v.y + v.h * 0.5f;
    vp.ViewportMatrixElementm32 = halfz ? v.znear : (v.zfar + v.znear) * 0.5f;
    // intel_calculate_guardband_size: guardband centred on the render area
    const float m00 = vp.ViewportMatrixElementm00, m11 = vp.ViewportMatrixElementm11;
    const float m30 = vp.ViewportMatrixElementm30, m31 = vp.ViewportMatrixElementm31;
    const float fw = static_cast<float>(s.fb_width), fh = static_cast<float>(s.fb_height);
    if (m00 != 0 && m11 != 0) {
        const float x0 = minf(0, minf(m30 + m00, m30 - m00)), x1 = maxf(fw, maxf(m30 + m00, m30 - m00));
        const float y0 = minf(0, minf(m31 + m11, m31 - m11)), y1 = maxf(fh, maxf(m31 + m11, m31 - m11));
        const float gx0 = (x0 + x1) / 2 - half, gx1 = (x0 + x1) / 2 + half;
        const float gy0 = (y0 + y1) / 2 - half, gy1 = (y0 + y1) / 2 + half;
        vp.XMinClipGuardband = (gx0 - m30) / m00, vp.XMaxClipGuardband = (gx1 - m30) / m00;
        const float ya = (gy0 - m31) / m11, yb = (gy1 - m31) / m11;
        vp.YMinClipGuardband = minf(ya, yb), vp.YMaxClipGuardband = maxf(ya, yb);
    }
    return vp;
}

// viewport: also cut at the viewport, as the guardband is larger and the extents test only exists since Gen8
template <class SCISSOR_RECT> SCISSOR_RECT scissor_rect(const P::View& s, bool viewport = false) {
    uint64_t x0 = 0, y0 = 0, x1 = 0x10000, y1 = 0x10000; // x1, y1 exclusive; the whole range without both
    if (s.scissor_en) {
        x0 = s.scissor.x, y0 = s.scissor.y;
        x1 = minu(x1, x0 + s.scissor.w), y1 = minu(y1, y0 + s.scissor.h);
    }
    if (viewport) {
        auto first = [](float v) { // pixel with its centre at or behind v
            v = clampf(v, 0.0f, 65536.0f);
            const auto n = static_cast<uint32_t>(v);
            return uint64_t{n} + (v - static_cast<float>(n) > 0.5f);
        };
        const P::Viewport& v = s.vp;
        x0 = maxu(x0, first(minf(v.x, v.x + v.w))), x1 = minu(x1, first(maxf(v.x, v.x + v.w)));
        y0 = maxu(y0, first(minf(v.y, v.y + v.h))), y1 = minu(y1, first(maxf(v.y, v.y + v.h)));
    }
    SCISSOR_RECT sc;
    if (x0 >= x1 || y0 >= y1) {
        sc.ScissorRectangleXMin = sc.ScissorRectangleYMin = 1; // empty (iris)
    } else {
        sc.ScissorRectangleXMin = static_cast<uint32_t>(x0), sc.ScissorRectangleXMax = static_cast<uint32_t>(x1 - 1);
        sc.ScissorRectangleYMin = static_cast<uint32_t>(y0), sc.ScissorRectangleYMax = static_cast<uint32_t>(y1 - 1);
    }
    return sc;
}

} // namespace fb::INTEL_NS
