// NVIDIA GeForce 256, GeForce2 and GeForce4 MX (NV10, NV11, NV15, NV17, NV18): PGRAPH and the transform pipe as
// nouveau sets them up for a channel, and the fixed-function triangles of the shared T&L layer on celsius with two
// register combiner stages, swizzled textures and render targets
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-riva/riva_celsius_regs.h"
#include "drivers/nv-riva/riva_layout.h"
#include "drivers/nv-riva/riva_tcl.h"

namespace fb::riva {

namespace fm = gpu::fmath;

namespace celsius {
namespace {

using abi::PipeCompare;
using abi::PipeEnvOp;
using abi::PipeTexTarget;
using abi::PipeWrap;
using fixed::note;
using rc::Combiner;

constexpr uint32_t bit(auto e) { return 1u << static_cast<uint32_t>(e); }
constexpr uint32_t kTailBytes = 256; // texture bases; levels below one that is not aligned
constexpr uint32_t kSc = kScTcl;     // the subchannel of the 3D class

void c1(RivaDev* d, uint32_t m, uint32_t v) { push1(d, kSc, m, v); }
void cn(RivaDev* d, uint32_t m, const uint32_t* v, uint32_t n) { push(d, kSc, m, v, n); }
uint32_t fbits(float f) { return fm::bits(f); }
bool nv15(const RivaDev* d) { return d->chipset >= 0x11; } // the class of NV11 and NV15 on
bool nv17(const RivaDev* d) { return d->chipset >= 0x17; }

struct Unit {
    uint32_t offset = 0, format = 0, enable = 0, filter = 0, npot_pitch = 0, npot_size = 0;
    uint32_t tail_src = 0, tail_len = 0;
};

struct Ctx {
    Place color, zeta;
    uint32_t rt[6] = {}; // RT_HORIZ to ZETA_OFFSET
    uint32_t clip_h = 0, clip_v = 0;
    float zmax = 16777215.0f;
    uint32_t enables[5] = {}; // alpha function, blend, cull, depth test, dither
    uint32_t raster[16] = {}; // ALPHA_FUNC_FUNC to STENCIL_OP_ZPASS
    uint32_t stencil_en = 0, logic[2] = {}, fog[4] = {};
    float fog_k[3] = {};
    uint32_t rc[12] = {}; // RC_IN_ALPHA(0) to RC_FINAL1: in alpha, in rgb, colours, out alpha, out rgb, final
    Unit unit[cv::kUnits];
    uint32_t units = 0; // with coordinates and a texture
    bool fog_on = false, none = false;
};

// --- register combiners: one stage per unit, the environment colour of unit u in CONSTANT_COLOR u ---

void combiners(const FbDev* dev, const pipe::Fixed& f, uint32_t units, bool sum, Ctx& c) {
    uint32_t* in_a = c.rc;
    uint32_t *in_rgb = c.rc + 2, *color = c.rc + 4, *out_a = c.rc + 6, *out_rgb = c.rc + 8;
    const uint32_t n = units > 1 ? 2u : 1u;
    bool blue = false; // spare0's alpha is in its blue: DOT3_RGBA without an alpha portion
    for (uint32_t u = 0; u < n; ++u) {
        color[u] = fixed::pack_constant(f.unit[u].env.constant);
        if (!(units >> u & 1u)) {
            Combiner::pass(!u, in_rgb[u], out_rgb[u], in_a[u], out_a[u]);
            if (blue) in_a[u] &= ~(tcl::kRcAlpha << tcl::kRcShiftA);
            blue = false;
            continue;
        }
        const abi::PipeTexEnv& e = f.unit[u].env;
        Combiner cb{u, cv::kUnits, tcl::kRcConst0 + u};
        cb.build(e.op_rgb, e.src_rgb, e.operand_rgb, e.shift_rgb, false, in_rgb[u], out_rgb[u]);
        const bool dot3a = static_cast<PipeEnvOp>(e.op_rgb) == PipeEnvOp::kDot3Rgba;
        if (dot3a) {
            // the dot product is in each colour channel: alpha reads take blue, at the colour's scale
            if (e.shift_a != e.shift_rgb) note(dev, "DOT3_RGBA with its own alpha scale");
            in_a[u] = out_a[u] = 0;
        } else {
            cb.build(e.op_a, e.src_a, e.operand_a, e.shift_a, true, in_a[u], out_a[u]);
        }
        if (blue) { // reads of the previous alpha: blue in the alpha portion, the colour in the RGB portion
            for (uint32_t k = 0; k < 4; ++k) {
                const uint32_t sh = 8 * k, rgb = in_rgb[u] >> sh & 0xffu, a = in_a[u] >> sh & 0xffu;
                if ((rgb & 15u) == tcl::kRcSpare0) in_rgb[u] &= ~(tcl::kRcAlpha << sh);
                if ((a & 15u) == tcl::kRcSpare0) in_a[u] &= ~(tcl::kRcAlpha << sh);
            }
        }
        blue = dot3a;
        if (!cb.ok) note(dev, "texture environment");
    }
    out_rgb[1] |= (n > 1 ? cv::kRcOpTwo : cv::kRcOpOne) << cv::kRcOpShift;
    rc::final_words(c.fog_on, sum, tcl::kRcSpare0 | (blue ? 0u : tcl::kRcAlpha), c.rc + 10);
}

uint32_t lod_fixed(float v) { return static_cast<uint32_t>(fm::iround(fm::clamp(v, 0.0f, 15.0f) * 256.0f)) & cv::kTeLodMask; }

uint32_t rect_code(PipeFmt f) {
    return f == PipeFmt::kB8G8R8A8Unorm ? cv::kTfA8R8G8B8Rect : f == PipeFmt::kB5G6R5Unorm ? cv::kTfR5G6B5Rect : f == PipeFmt::kB5G5R5A1Unorm ? cv::kTfA1R5G5B5Rect : 0;
}

uint32_t wrap_code(const FbDev* dev, PipeWrap m, bool nearest) {
    switch (m) {
    case PipeWrap::kRepeat: return tcl::kWrapRepeat;
    case PipeWrap::kMirroredRepeat: return tcl::kWrapMirror;
    case PipeWrap::kClampToEdge: return tcl::kWrapEdge;
    case PipeWrap::kClamp:
        if (!nearest) note(dev, "GL_CLAMP with a linear filter");
        return tcl::kWrapEdge;
    default: note(dev, "texture border colour"); return tcl::kWrapEdge;
    }
}

// A rectangle texture: one level in rows, texel coordinates; the exact width (nouveau_vieux sends it rounded up to
// even, nv10_state_tex.c:200, docs/RIVA.md)
bool rect_texture(RivaDev* d, Ctx& c, uint32_t u, const pipe::TexBinding& tb) {
    const FbDev* dev = &d->base;
    const pipe::Texture& t = tb.tex;
    const pipe::Sampler& sm = tb.samp;
    const uint32_t fmt = rect_code(t.fmt), cpp = pipe::fmt_info(t.fmt).bytes;
    const uint32_t pitch = t.pitch ? t.pitch : fixed::align_to(t.width * cpp, cv::kRectPitchAlign);
    if (!fmt || t.mem.vram > UINT32_MAX || (t.mem.vram & (kTexAlign - 1)) || (pitch & (cv::kRectPitchAlign - 1)) || pitch >= 65536 || t.width > kMaxCoord ||
        t.height > kMaxCoord)
        return pipe_decline(*dev, "riva celsius: rectangle texture", static_cast<uint32_t>(t.fmt));
    const bool nearest = sm.mag == abi::PipeFilter::kNearest && tnl::min_filter(sm) == abi::PipeFilter::kNearest;
    const uint32_t ws = wrap_code(dev, sm.wrap[0], nearest), wt = wrap_code(dev, sm.wrap[1], nearest);
    Unit& o = c.unit[u];
    o.offset = static_cast<uint32_t>(t.mem.vram);
    o.format = cv::kTfDma0 | cv::kTfOrigins | cv::kTfLevel1 | fmt << cv::kTfFmtShift | fixed::log2_floor(t.width) << cv::kTfLog2UShift |
               fixed::log2_floor(t.height) << cv::kTfLog2VShift | ws << cv::kTfWrapSShift | wt << cv::kTfWrapTShift;
    o.enable = cv::kTeEnable;
    const uint32_t minf = tnl::min_filter(sm) == abi::PipeFilter::kLinear ? tcl::kFilterLinear : tcl::kFilterNearest;
    const uint32_t magf = sm.mag == abi::PipeFilter::kLinear ? tcl::kFilterLinear : tcl::kFilterNearest;
    o.filter = minf << cv::kTfiMinShift | magf << cv::kTfiMagShift;
    o.npot_pitch = pitch << 16, o.npot_size = t.width << 16 | t.height;
    return true;
}

// Texture of a unit: the base level by the offset, its levels with the clamps of the level of detail
bool texture(RivaDev* d, Ctx& c, uint32_t u, const pipe::TexBinding& tb) {
    const FbDev* dev = &d->base;
    const pipe::Texture& t = tb.tex;
    const pipe::Sampler& sm = tb.samp;
    if (t.target == PipeTexTarget::kRect) return rect_texture(d, c, u, tb);
    Layout l;
    const uint32_t fmt = tcl::tex_code(t.fmt);
    if (!fmt || (t.target != PipeTexTarget::k2D && t.target != PipeTexTarget::k1D) || !t.driver_layout || !l.init(t.fmt, t.width, t.height, t.levels) ||
        t.mem.vram > UINT32_MAX)
        return pipe_decline(*dev, "riva celsius: texture", static_cast<uint32_t>(t.fmt));
    uint32_t base = fm::min(t.base_level, t.levels - 1u), last = fm::min(t.max_level, t.levels - 1u);
    if (last < base) last = base;
    const bool mip = sm.mip != abi::PipeMipFilter::kNone && last > base;
    const float shift = mip ? fm::clamp(fm::floor(sm.min_lod), 0.0f, static_cast<float>(last - base)) : 0.0f; // moves the base
    base += static_cast<uint32_t>(shift);
    const uint32_t levels = last - base + 1;
    const float top = static_cast<float>(levels - 1);
    const float min_lod = fm::clamp(sm.min_lod - shift, 0.0f, top), max_lod = fm::clamp(sm.max_lod - shift, 0.0f, top);
    const uint32_t w = fm::max(t.width >> base, 1u), h = fm::max(t.height >> base, 1u);
    uint32_t at = static_cast<uint32_t>(t.mem.vram) + l.off[base];
    if (at & (kTexAlign - 1)) { // the levels from the base on in the tail area of the unit
        const uint32_t len = l.off[base + levels] - l.off[base];
        if (len > kTailBytes) return pipe_decline(*dev, "riva celsius: texture base level alignment");
        c.unit[u].tail_src = at, c.unit[u].tail_len = len;
        at = d->scratch_off + u * kTailBytes;
    }
    const bool nearest = sm.mag == abi::PipeFilter::kNearest && tnl::min_filter(sm) == abi::PipeFilter::kNearest;
    const uint32_t ws = wrap_code(dev, sm.wrap[0], nearest), wt = t.target == PipeTexTarget::k1D ? tcl::kWrapRepeat : wrap_code(dev, sm.wrap[1], nearest);
    Unit& o = c.unit[u];
    o.offset = at;
    o.format = cv::kTfDma0 | cv::kTfOrigins | cv::kTfLevel1 | (mip ? cv::kTfMipmap : 0u) | fmt << cv::kTfFmtShift | fixed::log2_floor(w) << cv::kTfLog2UShift |
               fixed::log2_floor(h) << cv::kTfLog2VShift | ws << cv::kTfWrapSShift | wt << cv::kTfWrapTShift;
    o.enable = cv::kTeEnable | lod_fixed(max_lod) << cv::kTeMaxLodShift | lod_fixed(min_lod) << cv::kTeMinLodShift;
    uint32_t minf = tnl::min_filter(sm) == abi::PipeFilter::kLinear ? tcl::kFilterLinear : tcl::kFilterNearest;
    if (mip) minf += sm.mip == abi::PipeMipFilter::kNearest ? 2 : 4;
    const uint32_t magf = sm.mag == abi::PipeFilter::kLinear ? tcl::kFilterLinear : tcl::kFilterNearest;
    const int32_t bias = fm::iround(fm::clamp(sm.lod_bias, -16.0f, 15.99f) * 256.0f);
    o.filter = (static_cast<uint32_t>(bias) & cv::kTfiBiasMask) | minf << cv::kTfiMinShift | magf << cv::kTfiMagShift;
    return true;
}

bool target(RivaDev* d, const pipe::Surface& cs, const pipe::State& st, bool want_z, Ctx& c, bool touch = true) {
    const FbDev* dev = &d->base;
    const uint32_t cfmt = tcl::rt_code(cs.fmt);
    if (!cfmt || !place_of(d, cs, c.color, touch) || cs.width > kMaxCoord || cs.height > kMaxCoord)
        return pipe_decline(*dev, "riva celsius: colour target", static_cast<uint32_t>(cs.fmt));
    const uint32_t cpp = pipe::fmt_info(cs.fmt).bytes;
    const PipeFmt zf = cpp == 4 ? PipeFmt::kZ24UnormS8Uint : PipeFmt::kZ16Unorm;
    c.zeta = c.color;
    c.zmax = zf == PipeFmt::kZ16Unorm ? 65535.0f : 16777215.0f;
    bool zs = false;
    if (want_z) {
        if (st.zs.fmt != zf) {
            note(dev, "depth buffer of another size than the colour pixels");
        } else if (!place_of(d, st.zs, c.zeta, touch) || c.zeta.swz != c.color.swz || st.zs.width < cs.width || st.zs.height < cs.height ||
                   (c.zeta.swz && (c.zeta.log2w != c.color.log2w || c.zeta.log2h != c.color.log2h))) {
            return pipe_decline(*dev, "riva celsius: depth target");
        } else {
            zs = true;
        }
    }
    if (!zs) c.zeta = c.color;
    c.rt[2] = (c.color.swz ? tcl::kRtSwizzled | c.color.log2w << cv::kRtLog2WShift | c.color.log2h << cv::kRtLog2HShift : tcl::kRtLinear) | cfmt |
              (zf == PipeFmt::kZ16Unorm ? tcl::kRtZ16 : cv::kRtZ24S8);
    c.rt[3] = c.zeta.pitch << 16 | c.color.pitch, c.rt[4] = c.color.off, c.rt[5] = c.zeta.off;
    c.clip_h = (cs.width - 1) << 16 | cv::kClipEnable, c.clip_v = (cs.height - 1) << 16 | cv::kClipEnable;
    pipe::Rect r;
    if (!fixed::clip_rect(st, cs.width, cs.height, r)) c.none = true;
    c.rt[0] = r.w << 16 | r.x, c.rt[1] = r.h << 16 | r.y;
    return true;
}

// touch false: the query of fixed_exact, no tile regions are taken
bool build(RivaDev* d, const pipe::State& st, Ctx& c, bool touch = true) {
    const FbDev* dev = &d->base;
    c = {};
    if (!st.ncolor || !st.color[0].valid()) return pipe_decline(*dev, "riva celsius: no colour target");
    const pipe::Surface& cs = st.color[0];
    const pipe::Fixed& f = *st.ff;
    const bool want_z = st.zs.valid() && (st.ds.depth_test || st.ds.stencil);
    if (!target(d, cs, st, want_z, c, touch)) return false;
    const bool zs = want_z && st.zs.fmt == (pipe::fmt_info(cs.fmt).bytes == 4 ? PipeFmt::kZ24UnormS8Uint : PipeFmt::kZ16Unorm);

    // Alpha test, blending, depth and stencil in GL terms
    const pipe::Blend& b = st.blend[0];
    const bool test_z = zs && st.ds.depth_test;
    c.enables[0] = f.alpha_func != PipeCompare::kAlways;
    c.raster[0] = tcl::kGlNever + static_cast<uint32_t>(f.alpha_func), c.raster[1] = fixed::unorm8(f.alpha_ref);
    c.raster[2] = 1, c.raster[3] = 0, c.raster[5] = tcl::kBlendAdd;
    if (b.logic && !nv15(d)) note(dev, "logic operation");
    if (b.logic && nv15(d)) {
        c.logic[0] = 1, c.logic[1] = tcl::kLogicClear + static_cast<uint32_t>(b.logic_op);
    } else if (b.enable && !b.logic) {
        if (b.src_a != b.src_rgb || b.dst_a != b.dst_rgb || b.eq_a != b.eq_rgb) note(dev, "separate alpha blending");
        const bool src_ok = tcl::kSrcFactors & bit(b.src_rgb), dst_ok = tcl::kBlendFactors & bit(b.dst_rgb);
        if (!src_ok || !dst_ok) note(dev, "blend factor");
        c.enables[1] = 1;
        c.raster[2] = src_ok ? tcl::blend_code(b.src_rgb) : 1u, c.raster[3] = dst_ok ? tcl::blend_code(b.dst_rgb) : 0u;
        c.raster[4] = fixed::pack_constant(st.blend_color);
        c.raster[5] = static_cast<uint32_t>(b.eq_rgb) < 5 ? tcl::kBlendEqs[static_cast<uint32_t>(b.eq_rgb)] : tcl::kBlendAdd;
    }
    if (!c.logic[0]) c.logic[1] = tcl::kLogicCopy;
    c.enables[3] = test_z;
    c.raster[6] = tcl::kGlNever + static_cast<uint32_t>(test_z ? st.ds.depth_func : PipeCompare::kAlways);
    const uint32_t m = b.color_mask;
    c.raster[7] = (m & 1u ? 1u << 16 : 0u) | (m & 2u ? 1u << 8 : 0u) | (m & 4u ? 1u : 0u) | (m & 8u ? 1u << 24 : 0u);
    c.raster[8] = test_z && st.ds.depth_write;
    c.raster[9] = 0xff, c.raster[10] = tcl::kGlNever + static_cast<uint32_t>(PipeCompare::kAlways), c.raster[12] = 0xff;
    c.raster[13] = c.raster[14] = c.raster[15] = tcl::kStencilKeep;
    if (zs && st.ds.stencil) {
        if (st.zs.fmt != PipeFmt::kZ24UnormS8Uint) {
            note(dev, "stencil");
        } else {
            const pipe::Stencil& s = st.ds.front;
            c.stencil_en = 1;
            c.raster[9] = s.writemask & 0xffu, c.raster[10] = tcl::kGlNever + static_cast<uint32_t>(s.func), c.raster[11] = s.ref & 0xffu, c.raster[12] = s.mask & 0xffu;
            c.raster[13] = tcl::kStencilOps[static_cast<uint32_t>(s.fail) & 7u], c.raster[14] = tcl::kStencilOps[static_cast<uint32_t>(s.zfail) & 7u];
            c.raster[15] = tcl::kStencilOps[static_cast<uint32_t>(s.zpass) & 7u];
        }
    }
    if (st.rs.flags & abi::kPipeRsPolyStipple) note(dev, "polygon stipple");

    // Fog by the factor the T&L layer computed: the coordinate 1 - f with the linear coefficients {2, -1}
    c.fog_on = f.fog != abi::PipeFog::kOff;
    const float fc[4] = {f.fog_color[2], f.fog_color[1], f.fog_color[0], 1.0f}; // R in the low byte
    c.fog[0] = tcl::kFogLinear, c.fog[1] = cv::kFogCoordFog, c.fog[2] = c.fog_on, c.fog[3] = fixed::pack_constant(fc);
    c.fog_k[0] = 2.0f, c.fog_k[1] = -1.0f;

    const uint32_t units = tnl::tex_units(st);
    if (units & ~((1u << cv::kUnits) - 1u)) note(dev, "texture units");
    c.units = units & ((1u << cv::kUnits) - 1u);
    for (uint32_t u = 0; u < cv::kUnits; ++u)
        if ((c.units >> u & 1u) && !texture(d, c, u, st.tex[1][u])) return false;
    combiners(dev, f, c.units, pipe::color_sum(f), c);
    return true;
}

void emit(RivaDev* d, const Ctx& c) {
    for (uint32_t u = 0; u < cv::kUnits; ++u)
        if (c.unit[u].tail_len) { // the engine is idle before the CPU touches what a draw may still sample
            riva_wait_idle(&d->base);
            uint8_t buf[kTailBytes];
            vram_bytes(d, c.unit[u].tail_src, buf, c.unit[u].tail_len, false);
            vram_bytes(d, c.unit[u].offset, buf, c.unit[u].tail_len, true);
        }
    cn(d, tcl::kRtHoriz, c.rt, 6);
    c1(d, tcl::kClipHoriz, c.clip_h), c1(d, tcl::kClipVert, c.clip_v);
    cn(d, tcl::kAlphaFuncEnable, c.enables, 5);
    c1(d, tcl::kStencilEnable, c.stencil_en);
    cn(d, tcl::kAlphaFunc, c.raster, 16);
    if (nv15(d)) cn(d, cv::kLogicOpEnable, c.logic, 2);
    cn(d, tcl::kFogMode, c.fog, 4);
    const uint32_t k[3] = {fbits(c.fog_k[0]), fbits(c.fog_k[1]), fbits(c.fog_k[2])};
    cn(d, cv::kFogCoeff, k, 3);
    uint32_t off[2], fmt[2], en[2], fil[2], np[2], ns[2];
    for (uint32_t u = 0; u < cv::kUnits; ++u) {
        const Unit& o = c.unit[u];
        const bool on = c.units >> u & 1u;
        off[u] = on ? o.offset : 0, fmt[u] = on ? o.format : 0, en[u] = on ? o.enable : 0, fil[u] = on ? o.filter : 0;
        np[u] = on ? o.npot_pitch : 0, ns[u] = on ? o.npot_size : 0;
    }
    cn(d, cv::tex_offset(0), off, 2), cn(d, cv::tex_format(0), fmt, 2), cn(d, cv::tex_enable(0), en, 2), cn(d, cv::tex_filter(0), fil, 2);
    cn(d, cv::tex_npot_pitch(0), np, 2), cn(d, cv::tex_npot_size(0), ns, 2);
    cn(d, tcl::kRcInAlpha, c.rc, 12);
}

constexpr tcl::VtxMethods kVtx = {cv::kBeginEnd, cv::kVtxCol4i, cv::kVtxCol23i, cv::kVtxFog1f, cv::kVtxPos4f, cv::vtx_tex4f};
void draw(RivaDev* d, const Ctx& c, const tnl::Batch& b) { tcl::draw_tris(d, kVtx, c.units, c.fog_on, c.zmax, b); }

bool celsius_draw_tris(FbDev* self, const pipe::State& st, const tnl::Batch& b) {
    RivaDev* d = dev_of(self);
    if (d->dead) return pipe_decline(*self, "riva: engine locked up");
    Ctx c;
    if (!build(d, st, c)) return false;
    if (c.none || b.verts < 3) return true;
    emit(d, c);
    draw(d, c, b);
    push_kick(d);
    return true;
}

// Two triangles over a swizzled target: colour, depth and stencil with their masks
bool clear_tris(RivaDev* d, const pipe::State& st, const pipe::Clear& clr, bool color, bool depth, bool stencil) {
    pipe::State s;
    pipe::Fixed f;
    tnl::Batch b;
    float data[6 * 6];
    clear_state(st, clr, color, depth, stencil, s, f, data, b);
    Ctx c;
    if (!build(d, s, c)) return false;
    if (c.none) return true;
    emit(d, c);
    draw(d, c, b);
    push_kick(d);
    ++d->clears_3d;
    return true;
}

bool celsius_pipe_clear(FbDev* self, pipe::State& st, const pipe::Clear& clr) { return riva_clear(self, st, clr, clear_tris); }

void celsius_pipe_caps(FbDev* self, abi::PipeCaps& c) {
    c.level = static_cast<uint32_t>(abi::PipeLevel::kFixed);
    c.features = abi::kPipeFeatHw;
    c.max_tex_size = 1u << kMaxTexLog2, c.max_fs_units = cv::kUnits, c.max_targets = 1, c.max_attribs = pipe::kMaxAttribs;
    c.max_point_size = c.max_line_width = fm::bits(64.0f);
    c.env_ops = bit(PipeEnvOp::kReplace) | bit(PipeEnvOp::kModulate) | bit(PipeEnvOp::kAdd) | bit(PipeEnvOp::kAddSigned) | bit(PipeEnvOp::kInterpolate) |
                bit(PipeEnvOp::kSubtract) | bit(PipeEnvOp::kDot3Rgb) | bit(PipeEnvOp::kDot3Rgba);
    c.blend_src = tcl::kSrcFactors, c.blend_dst = tcl::kBlendFactors;
    c.blend_eqs = 0x1f;
    c.stencil_ops = 0xff;
    c.tex_wraps = bit(PipeWrap::kRepeat) | bit(PipeWrap::kMirroredRepeat) | bit(PipeWrap::kClampToEdge) | bit(PipeWrap::kClamp);
    c.fixed_flags = abi::kPipeFixedColorMask | abi::kPipeFixedCrossbar | abi::kPipeFixedRect | (nv15(dev_of(self)) ? abi::kPipeFixedLogicOp : 0u);
}

// FbDev::fixed_exact: the notes of build, except closest modes of common paths (docs/gpu-3d-interface.md)
bool celsius_fixed_exact(FbDev* self, const pipe::State& st) {
    static const char* const kKept[] = {"GL_CLAMP with a linear filter", nullptr};
    return fixed_exact_by_notes(*self, [&] {
        Ctx c;
        build(dev_of(self), st, c, false);
    }, kKept);
}

// nouveau's initial transform pipe of a channel (nv10.c:630-780) as blocks of zeros and the words that are not
struct PipeBlock {
    uint32_t addr, words;
};
struct PipeWord {
    uint32_t addr, v;
};
constexpr PipeBlock kPipeBlocks[] = {{0x6400, 236}, {0x6800, 188}, {0x6c00, 12}, {0x7000, 76}, {0x7400, 48}, {0x7800, 48}, {0x4400, 32}, {0x0000, 16}, {0x0040, 4}};
constexpr uint32_t kOne = 0x3f800000, kTwo = 0x40000000, kHalf = 0x3f000000, kPipeMagic = 0x7149f2ca;
constexpr PipeWord kPipeWords[] = {
    {0x6400 + 4 * 211, kOne}, {0x6400 + 4 * 212, kTwo}, {0x6400 + 4 * 213, kTwo}, {0x6400 + 4 * 214, kTwo}, {0x6400 + 4 * 215, kTwo},
    {0x6400 + 4 * 218, kOne}, {0x6400 + 4 * 220, kHalf}, {0x6400 + 4 * 221, kHalf}, {0x6400 + 4 * 226, kOne}, {0x6400 + 4 * 232, kOne},
    {0x6400 + 4 * 233, kOne}, {0x6400 + 4 * 234, kOne}, {0x6400 + 4 * 235, kOne}, {0x6800 + 4 * 162, kOne}, {0x6c00 + 4 * 4, 0xbf800000},
    {0x7000 + 4 * 12, kPipeMagic}, {0x7000 + 4 * 16, kPipeMagic}, {0x7000 + 4 * 20, kPipeMagic}, {0x7000 + 4 * 24, kPipeMagic},
    {0x7000 + 4 * 28, kPipeMagic}, {0x7000 + 4 * 32, kPipeMagic}, {0x7000 + 4 * 36, kPipeMagic}, {0x7000 + 4 * 40, kPipeMagic},
};

void pipe_block(RivaDev* d, uint32_t addr, uint32_t words) {
    wr(d, cv::kGrPipeAddress, addr);
    for (uint32_t i = 0; i < words; ++i) {
        uint32_t v = 0;
        for (const PipeWord& w : kPipeWords) v = w.addr == addr + 4 * i ? w.v : v;
        wr(d, cv::kGrPipeData, v);
    }
}

void idle(RivaDev* d) {
    for (uint32_t i = 0; i < 2000 && rd(d, kGrStatus); ++i) sleep_ms(d, 1);
}

} // namespace

void combiner_methods(const FbDev* dev, const pipe::Fixed& f, uint32_t units, uint32_t* methods) {
    Ctx c;
    c.fog_on = f.fog != abi::PipeFog::kOff;
    combiners(dev, f, units, pipe::color_sum(f), c);
    __builtin_memcpy(methods + tcl::kRcInAlpha / 4, c.rc, sizeof(c.rc));
}
} // namespace celsius

// nouveau's nv10_gr_init, the context of a new channel (nv10_gr_chan_new) in the registers, as no switch loads it
// for channel 0, and its transform pipe the way nv10_gr_load_pipe loads it; the tile regions of PGRAPH as PFB has them
void celsius_pgraph(RivaDev* d) {
    using namespace cv;
    wr(d, kGrIntr, ~0u), wr(d, kGrIntrEn, 0);
    wr(d, kGrDebug0, ~0u), wr(d, kGrDebug0, 0);
    wr(d, kGrDebug1, 0x00118700), wr(d, kGrDebug2, 0x25f92ad9), wr(d, kGrDebug3, 0x55de0830 | 1u << 29 | 1u << 31);
    if (d->chipset >= 0x17) {
        wr(d, kGrDebug4, 0x1f000000), wr(d, 0x400a10, 0x03ff3fb6), wr(d, 0x400838, 0x002f8684);
        wr(d, 0x40083c, 0x00115f3f), wr(d, 0x4006b0, 0x40000020);
    } else {
        wr(d, kGrDebug4, 0);
    }
    for (uint32_t i = 0; i < 5; ++i) wr(d, kGrCtxSwitch + 4 * i, 0);
    wr(d, kGrState, ~0u);
    // the context of channel 0 loaded, as nv10_gr_load_context leaves it (nv10.c:903-904)
    wr(d, kGrCtxUser, 0), wr(d, kGrCtxCtl10, 0x10010100), wr(d, kGrFfintfcSt2, 0x08000000);
    wr(d, 0x400e88, 0x08000000), wr(d, 0x400e9c, 0x4b7fffff), wr(d, 0x400514, 0x0001ffff);
    wr(d, 0x400e10, 0x00001000), wr(d, 0x400e14, 0x00001000), wr(d, 0x400e30, 0x00080008), wr(d, 0x400e34, 0x00080008);
    if (d->chipset >= 0x17) wr(d, 0x400eac, 0x0fff0000), wr(d, 0x400eb0, 0x0fff0000), wr(d, 0x400ec0, 0x80), wr(d, 0x400ed0, 0x80);
    wr(d, kGrFifo, 1);
    wr(d, kGrSurface, (rd(d, kGrSurface) & 0x0007ff00u) | 0x00020100u);
    for (uint32_t i = 0; i < 32; ++i) wr(d, 0x400b00 + 4 * i, rd(d, kPfbTile + 4 * i));
    wr(d, 0x400640, 0), wr(d, 0x400644, 0), wr(d, 0x400684, d->vram - 1), wr(d, 0x400688, d->vram - 1);
    wr(d, 0x400810, 0), wr(d, 0x400608, ~0u);
    // the transform pipe: nv10_gr_load_pipe (nv10.c:579-627) with the state of nv10_gr_create_pipe
    celsius::idle(d);
    const uint32_t xf0 = rd(d, kGrXfmode0), xf1 = rd(d, kGrXfmode1);
    wr(d, kGrXfmode0, 0x10000000), wr(d, kGrXfmode1, 0);
    wr(d, kGrPipeAddress, 0x64c0);
    for (uint32_t i = 0; i < 8; ++i) wr(d, kGrPipeData, i < 4 ? celsius::kOne : 0u);
    wr(d, kGrPipeAddress, 0x6ab0);
    for (uint32_t i = 0; i < 3; ++i) wr(d, kGrPipeData, celsius::kOne);
    wr(d, kGrPipeAddress, 0x6a80);
    for (uint32_t i = 0; i < 3; ++i) wr(d, kGrPipeData, 0);
    wr(d, kGrPipeAddress, 0x0040), wr(d, kGrPipeData, 8);
    celsius::pipe_block(d, 0x0200, 48);
    celsius::idle(d);
    wr(d, kGrXfmode0, xf0), wr(d, kGrXfmode1, xf1);
    for (const celsius::PipeBlock& b : celsius::kPipeBlocks) celsius::pipe_block(d, b.addr, b.words);
    celsius::idle(d);
}

// The 3D state of the channel as nouveau_vieux's nv10_hwctx_init sends it, then the transform of the draws
void celsius_channel(RivaDev* d) {
    using namespace celsius;
    const uint32_t vram = kHandle + kObjVram;
    push1(d, kSc, kMthdObject, kHandle + kObjTcl);
    const uint32_t dma[2] = {vram, vram};
    cn(d, tcl::kDmaTex0, dma, 2), cn(d, tcl::kDmaColor, dma, 2);
    const uint32_t zero[16] = {};
    cn(d, tcl::kRtHoriz, zero, 2);
    for (uint32_t i = 0; i < tcl::kClipWindows; ++i) {
        c1(d, tcl::kClipHoriz + 4 * i, i ? 0u : 0x7ffu << 16 | 0x800u);
        c1(d, tcl::kClipVert + 4 * i, i ? 0u : 0x7ffu << 16 | 0x800u);
    }
    c1(d, tcl::kUnk290, 0x10 << 16 | 1), c1(d, cv::kProvokingVertex, 0);
    if (nv17(d)) cn(d, cv::kUnk01ac, dma, 2), c1(d, cv::kUnk0d84, 3), c1(d, cv::kColorMaskEnable, 1);
    if (nv15(d)) {
        const uint32_t flip[3] = {0, 1, 2};
        cn(d, cv::kFlipSetRead, flip, 3);
    }
    c1(d, tcl::kFogEnable, 0), c1(d, tcl::kAlphaFuncEnable, 0);
    const uint32_t alpha[2] = {tcl::kGlNever + 7, 0};
    cn(d, tcl::kAlphaFunc, alpha, 2), cn(d, cv::tex_enable(0), zero, 2);
    c1(d, tcl::kBlendEnable, 0), cn(d, tcl::kDitherEnable, zero, 2), c1(d, tcl::kLineSmoothEnable, 0);
    cn(d, cv::kVertexWeightEnable, zero, 2);
    const uint32_t blend[4] = {1, 0, 0, tcl::kBlendAdd};
    cn(d, tcl::kBlendSrc, blend, 4);
    const uint32_t stencil[8] = {0xff, tcl::kGlNever + 7, 0, 0xff, tcl::kStencilKeep, tcl::kStencilKeep, tcl::kStencilKeep, tcl::kShadeSmooth};
    cn(d, tcl::kStencilMask, stencil, 8);
    c1(d, cv::kNormalizeEnable, 0), cn(d, tcl::kFogEnable, zero, 2), c1(d, tcl::kLightModel, 0), c1(d, cv::kSeparateSpecular, 0);
    c1(d, cv::kEnabledLights, 0), cn(d, tcl::kPolyOffsetPointEnable, zero, 3);
    c1(d, tcl::kDepthFunc, tcl::kGlNever + 1), c1(d, tcl::kDepthWrite, 0), c1(d, tcl::kDepthTestEnable, 0);
    cn(d, tcl::kPolyOffsetFactor, zero, 2);
    c1(d, cv::kPointSize, 8), cn(d, tcl::kPointParamsEnable, zero, 2), c1(d, tcl::kLineWidth, 8), c1(d, tcl::kLineSmoothEnable, 0);
    const uint32_t poly[2] = {tcl::kPolyFill, tcl::kPolyFill}, cull[2] = {tcl::kCullBack, tcl::kFrontCcw};
    cn(d, tcl::kPolyModeFront, poly, 2), cn(d, tcl::kCullFace, cull, 2);
    c1(d, tcl::kPolySmoothEnable, 0), c1(d, tcl::kCullEnable, 0);
    cn(d, cv::kTexGenMode, zero, 8), cn(d, cv::kTexMatrixEnable, zero, 2);
    c1(d, tcl::kColorMask, 0x01010101), c1(d, cv::kEdgeflagEnable, 1);
    // positions through an identity projection (nouveau_vieux puts the whole transform there, nv10_state_tnl.c:485-496),
    // modelview 0 as eye space (VIEW_MATRIX_ENABLE 6, nv10_context.c:371); the translation without the window offset
    c1(d, cv::kViewMatrixEnable, cv::kViewModelview0 | cv::kViewProjection);
    uint32_t identity[16];
    for (uint32_t i = 0; i < 16; ++i) identity[i] = fbits(i % 5 ? 0.0f : 1.0f);
    cn(d, cv::kModelview0, identity, 16), cn(d, cv::kProjection, identity, 16);
    const uint32_t translate[4] = {fbits(-cv::kWindowBias), fbits(-cv::kWindowBias), 0, 0};
    cn(d, cv::kViewportTranslate, translate, 4);
    const uint32_t range[2] = {0, fbits(16777215.0f)};
    cn(d, tcl::kDepthRangeNear, range, 2);
}

void celsius_pipe(FbDev& b) {
    b.pipe_caps = celsius::celsius_pipe_caps;
    b.pipe_clear = celsius::celsius_pipe_clear, b.draw_tris = celsius::celsius_draw_tris, b.fixed_exact = celsius::celsius_fixed_exact;
}

} // namespace fb::riva
