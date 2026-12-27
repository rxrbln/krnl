// NVIDIA GeForce3 and GeForce4 Ti (NV20, NV25, NV28): PGRAPH and the graphics context of channel 0 as nouveau sets
// them up, and the fixed-function triangles of the shared T&L layer on kelvin (as nouveau_vieux nv20 draws), with
// register combiners for four texture units, swizzled textures and render targets, hardware clears
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-riva/riva_kelvin_regs.h"
#include "drivers/nv-riva/riva_layout.h"
#include "drivers/nv-riva/riva_tcl.h"
#include "drivers/nv-common/nv_tile.h"

namespace fb::riva {

namespace fm = gpu::fmath;

namespace kelvin {
namespace {

using abi::PipeBlendFactor;
using abi::PipeCompare;
using abi::PipeEnvOp;
using abi::PipeTexTarget;
using abi::PipeWrap;
using fixed::note;

constexpr uint32_t bit(auto e) { return 1u << static_cast<uint32_t>(e); }
constexpr uint32_t kTexAlign = 128, kTailBytes = 256; // texture bases; levels below one that is not aligned

void inst_w(RivaDev* d, uint32_t at, uint32_t v) { wr(d, kPramin + at, v); }
void rdi(RivaDev* d, uint32_t index, uint32_t v) { wr(d, kGrRdiIndex, index), wr(d, kGrRdiData, v); }
void k1(RivaDev* d, uint32_t m, uint32_t v) { push1(d, kScTcl, m, v); }
void kn(RivaDev* d, uint32_t m, const uint32_t* v, uint32_t n) { push(d, kScTcl, m, v, n); }
uint32_t fbits(float f) { return fm::bits(f); }

// The graphics context nouveau's nv20_gr_chan_new and nv25_gr_chan_new give a new channel, for channel 0
void write_context(RivaDev* d, uint32_t at) {
    const bool nv25 = d->chipset >= 0x25;
    const uint32_t bytes = nv25 ? kv::kGrCtxBytes25 : kv::kGrCtxBytes20;
    for (uint32_t i = 0; i < bytes; i += 4) inst_w(d, at + i, 0);
    auto w = [&](uint32_t off, uint32_t v) { inst_w(d, at + off, v); };
    auto fill = [&](uint32_t from, uint32_t to, uint32_t v) {
        for (uint32_t i = from; i <= to; i += 4) w(i, v);
    };
    auto kelvin_tex = [&](uint32_t from, uint32_t to) {
        for (uint32_t i = from; i <= to; i += 16) w(i, 0x10700ff9), w(i + 4, 0x0436086c), w(i + 8, 0x000c001b);
    };
    if (!nv25) {
        w(0x0000, 0x00000001), w(0x033c, 0xffff0000), w(0x03a0, 0x0fff0000), w(0x03a4, 0x0fff0000);
        w(0x047c, 0x00000101), w(0x0490, 0x00000111), w(0x04a8, 0x44400000);
        fill(0x04d4, 0x04e0, 0x00030303), fill(0x04f4, 0x0500, 0x00080000), fill(0x050c, 0x0518, 0x01012000);
        fill(0x051c, 0x0528, 0x000105b8), fill(0x052c, 0x0538, 0x00080008), fill(0x055c, 0x0598, 0x07ff0000);
        w(0x05a4, 0x4b7fffff), w(0x05fc, 0x00000001), w(0x0604, 0x00004000), w(0x0610, 0x00000001);
        w(0x0618, 0x00040000), w(0x061c, 0x00010000);
        kelvin_tex(0x1c1c, 0x248c);
        w(0x281c, 0x3f800000), w(0x2830, 0x3f800000), w(0x285c, 0x40000000), w(0x2860, 0x3f800000);
        w(0x2864, 0x3f000000), w(0x286c, 0x40000000), w(0x2870, 0x3f800000), w(0x2878, 0xbf800000);
        w(0x2880, 0xbf800000), w(0x34a4, 0x000fe000), w(0x3530, 0x000003f8), w(0x3540, 0x002fe000);
        fill(0x355c, 0x3578, 0x001c527c);
    } else {
        w(0x0028, 0x00000001), w(0x035c, 0xffff0000), w(0x03c0, 0x0fff0000), w(0x03c4, 0x0fff0000);
        w(0x049c, 0x00000101), w(0x04b0, 0x00000111), w(0x04c8, 0x00000080), w(0x04cc, 0xffff0000);
        w(0x04d0, 0x00000001), w(0x04e4, 0x44400000), w(0x04fc, 0x4b800000);
        fill(0x0510, 0x051c, 0x00030303), fill(0x0530, 0x053c, 0x00080000), fill(0x0548, 0x0554, 0x01012000);
        fill(0x0558, 0x0564, 0x000105b8), fill(0x0568, 0x0574, 0x00080008), fill(0x0598, 0x05d4, 0x07ff0000);
        w(0x05e0, 0x4b7fffff), w(0x0620, 0x00000080), w(0x0624, 0x30201000), w(0x0628, 0x70605040);
        w(0x062c, 0xb0a09080), w(0x0630, 0xf0e0d0c0), w(0x0664, 0x00000001), w(0x066c, 0x00004000);
        w(0x0678, 0x00000001), w(0x0680, 0x00040000), w(0x0684, 0x00010000);
        kelvin_tex(0x1b04, 0x2374);
        w(0x2704, 0x3f800000), w(0x2718, 0x3f800000), w(0x2744, 0x40000000), w(0x2748, 0x3f800000);
        w(0x274c, 0x3f000000), w(0x2754, 0x40000000), w(0x2758, 0x3f800000), w(0x2760, 0xbf800000);
        w(0x2768, 0xbf800000), w(0x308c, 0x000fe000), w(0x3108, 0x000003f8), w(0x3468, 0x002fe000);
        fill(0x3484, 0x34a0, 0x001c527c);
    }
}

// --- state of a draw ---

struct Unit {
    uint32_t offset = 0, format = 0, wrap = 0, enable = 0, filter = 0, border = 0;
    uint32_t npot_pitch = 0, npot_size = 0;
    uint32_t tail_src = 0, tail_len = 0;
};

struct Ctx {
    Place color, zeta;
    uint32_t rt[6] = {}; // RT_HORIZ to ZETA_OFFSET
    uint32_t clip_h = 0, clip_v = 0, hierz_pitch = 0;
    float zmax = 16777215.0f;
    uint32_t enables[5] = {};  // alpha function, blend, cull, depth test, dither
    uint32_t raster[16] = {};  // ALPHA_FUNC_FUNC to STENCIL_OP_ZPASS
    uint32_t stencil_en = 0, logic[2] = {}, fog[4] = {}, stipple_en = 0, stipple[32] = {};
    float fog_k[3] = {};
    uint32_t rc_in_a[kv::kMaxCombiners] = {}, rc_in_rgb[kv::kMaxCombiners] = {}, rc_out_a[kv::kMaxCombiners] = {}, rc_out_rgb[kv::kMaxCombiners] = {};
    uint32_t rc_const[kv::kMaxCombiners] = {}, rc_final[2] = {}, rc_enable = 0, shader_op = 0;
    Unit unit[kv::kUnits];
    uint32_t units = 0; // with coordinates and a texture
    bool fog_on = false, none = false;
};

// --- register combiners: one stage per unit, two for DOT3_RGBA with its own alpha scale ---

using rc::Combiner;

void combiners(const FbDev* dev, const pipe::Fixed& f, uint32_t units, bool sum, Ctx& c) {
    const uint32_t n = units ? 32u - static_cast<uint32_t>(__builtin_clz(units)) : 1u;
    uint32_t s = 0; // stage
    for (uint32_t u = 0; u < n; ++u, ++s) {
        if (!(units >> u & 1u)) {
            Combiner::pass(!u, c.rc_in_rgb[s], c.rc_out_rgb[s], c.rc_in_a[s], c.rc_out_a[s]);
            continue;
        }
        const abi::PipeTexEnv& e = f.unit[u].env;
        Combiner cb{u, kv::kUnits, kv::kRcConst0};
        c.rc_const[s] = fixed::pack_constant(e.constant);
        const bool dot3a = static_cast<PipeEnvOp>(e.op_rgb) == PipeEnvOp::kDot3Rgba;
        if (dot3a && e.shift_a != e.shift_rgb) {
            // the alpha portion has no dot product: one stage makes it at the alpha scale in spare1, the next one
            // the colour at its scale, with alpha from spare1
            uint32_t in, out;
            cb.build(e.op_rgb, e.src_rgb, e.operand_rgb, e.shift_a, false, in, out);
            c.rc_in_rgb[s] = in, c.rc_out_rgb[s] = (out & ~(15u << kv::kRcOutAbShift)) | kv::kRcSpare1 << kv::kRcOutAbShift | kv::kRcAbBlueToAlpha;
            c.rc_in_a[s] = c.rc_out_a[s] = 0;
            ++s, c.rc_const[s] = c.rc_const[s - 1];
            c.rc_in_a[s] = (kv::kRcSpare1 | kv::kRcAlpha) << kv::kRcShiftA | Combiner::one(false) << kv::kRcShiftB;
            c.rc_out_a[s] = kv::kRcSpare0 << kv::kRcOutAbShift;
            cb.build(e.op_rgb, e.src_rgb, e.operand_rgb, e.shift_rgb, false, c.rc_in_rgb[s], c.rc_out_rgb[s]);
        } else {
            cb.build(e.op_rgb, e.src_rgb, e.operand_rgb, e.shift_rgb, false, c.rc_in_rgb[s], c.rc_out_rgb[s]);
            if (dot3a) c.rc_in_a[s] = c.rc_out_a[s] = 0, c.rc_out_rgb[s] |= kv::kRcAbBlueToAlpha; // alpha from the dot product
            else cb.build(e.op_a, e.src_a, e.operand_a, e.shift_a, true, c.rc_in_a[s], c.rc_out_a[s]);
        }
        if (!cb.ok) note(dev, "texture environment");
    }
    rc::final_words(c.fog_on, sum, kv::kRcSpare0 | kv::kRcAlpha, c.rc_final);
    c.rc_enable = s | kv::kRcUniqueC0;
}

uint32_t wrap_code(PipeWrap w) {
    switch (w) {
    case PipeWrap::kRepeat: return kv::kWrapRepeat;
    case PipeWrap::kMirroredRepeat: return kv::kWrapMirror;
    case PipeWrap::kClampToEdge: return kv::kWrapEdge;
    case PipeWrap::kClampToBorder: return kv::kWrapBorder;
    case PipeWrap::kClamp: return kv::kWrapClampGl;
    default: return 0;
    }
}
uint32_t lod_fixed(float v) { return static_cast<uint32_t>(fm::iround(fm::clamp(v, 0.0f, 15.0f) * 256.0f)) & kv::kTeLodMask; }

// Texture of a unit: the base level by the offset, its levels with the clamps of the level of detail
bool texture(RivaDev* d, Ctx& c, uint32_t u, const pipe::TexBinding& tb) {
    const FbDev* dev = &d->base;
    const pipe::Texture& t = tb.tex;
    const pipe::Sampler& sm = tb.samp;
    Layout l;
    const uint32_t fmt = tcl::tex_code(t.fmt);
    const bool cube = t.target == PipeTexTarget::kCube, vol = t.target == PipeTexTarget::k3D;
    if (!fmt || (t.target != PipeTexTarget::k2D && t.target != PipeTexTarget::k1D && !cube && !vol) || !t.driver_layout ||
        !l.init(t.fmt, t.width, t.height, t.levels, vol ? t.depth : 1u) || t.mem.vram > UINT32_MAX)
        return pipe_decline(*dev, "riva kelvin: texture", static_cast<uint32_t>(t.fmt));
    uint32_t base = fm::min(t.base_level, t.levels - 1u), last = fm::min(t.max_level, t.levels - 1u);
    if (last < base) last = base;
    // the faces of a cube map lie apart by their whole chains: its levels stay from 0 on, a base level without mipmaps
    // and with one filter is the level of detail clamped to it with the nearest mipmap
    uint32_t pick = 0;
    if (cube && base) {
        if ((sm.mip != abi::PipeMipFilter::kNone && last > base) || tnl::min_filter(sm) != sm.mag) return pipe_decline(*dev, "riva kelvin: cube map base level");
        pick = base, base = 0, last = t.levels - 1u;
    }
    if (cube && (t.mem.vram & (kTexAlign - 1))) return pipe_decline(*dev, "riva kelvin: cube map alignment");
    // the clamped level of detail picks the filter for magnification or minification, with mipmaps or without
    const bool mip = (sm.mip != abi::PipeMipFilter::kNone && last > base) || pick;
    const float shift = mip && !cube ? fm::clamp(fm::floor(sm.min_lod), 0.0f, static_cast<float>(last - base)) : 0.0f; // moves the base
    base += static_cast<uint32_t>(shift);
    const uint32_t levels = last - base + 1;
    const float top = static_cast<float>(levels - 1);
    const float min_lod = pick ? static_cast<float>(pick) : fm::clamp(sm.min_lod - shift, 0.0f, top);
    const float max_lod = pick ? static_cast<float>(pick) : fm::clamp(sm.max_lod - shift, 0.0f, top);
    const uint32_t w = fm::max(t.width >> base, 1u), h = fm::max(t.height >> base, 1u), dp = vol ? fm::max(t.depth >> base, 1u) : 1u;
    uint32_t at = static_cast<uint32_t>(t.mem.vram) + l.off[base];
    if (at & (kTexAlign - 1)) { // the levels from the base on in the tail area of the unit
        const uint32_t len = l.off[base + levels] - l.off[base];
        if (len > kTailBytes) return pipe_decline(*dev, "riva kelvin: texture base level alignment");
        c.unit[u].tail_src = at, c.unit[u].tail_len = len;
        at = d->scratch_off + u * kTailBytes;
    }
    const uint32_t ws = wrap_code(sm.wrap[0]), wt = t.target == PipeTexTarget::k1D ? kv::kWrapEdge : wrap_code(sm.wrap[1]);
    const uint32_t wr = cube || vol ? wrap_code(sm.wrap[2]) : kv::kWrapEdge;
    if (!ws || !wt || !wr) return pipe_decline(*dev, "riva kelvin: wrap mode");
    Unit& o = c.unit[u];
    o.offset = at;
    o.format = kv::kTfDma0 | kv::kTfBorderColor | (vol ? kv::kTf3d : kv::kTf2d) | (cube ? kv::kTfCubic : 0u) | fmt << kv::kTfFmtShift |
               (cube ? t.levels : levels) << kv::kTfLevelsShift | fixed::log2_floor(w) << kv::kTfLog2UShift | fixed::log2_floor(h) << kv::kTfLog2VShift |
               fixed::log2_floor(dp) << kv::kTfLog2PShift;
    o.wrap = ws | wt << 8 | wr << 16;
    o.enable = kv::kTeEnable | lod_fixed(max_lod) << kv::kTeMaxLodShift | lod_fixed(min_lod) << kv::kTeMinLodShift;
    uint32_t minf = tnl::min_filter(sm) == abi::PipeFilter::kLinear ? kv::kFilterLinear : kv::kFilterNearest;
    if (mip) minf += pick || sm.mip == abi::PipeMipFilter::kNearest ? 2 : 4;
    const uint32_t magf = sm.mag == abi::PipeFilter::kLinear ? kv::kFilterLinear : kv::kFilterNearest;
    const int32_t bias = fm::iround(fm::clamp(sm.lod_bias, -16.0f, 15.99f) * 256.0f);
    o.filter = (static_cast<uint32_t>(bias) & kv::kTfiBiasMask) | kv::kTfiKernel | minf << kv::kTfiMinShift | magf << kv::kTfiMagShift;
    const float* bc = sm.border;
    const float border[4] = {bc[0], bc[1], bc[2], t.fmt == PipeFmt::kB5G6R5Unorm ? 1.0f : bc[3]};
    o.border = fixed::pack_constant(border);
    c.shader_op |= (cube ? kv::kShaderTextureCube : vol ? kv::kShaderTexture3d : kv::kShaderTexture2d) << 5 * u;
    return true;
}

bool target(RivaDev* d, const pipe::Surface& cs, const pipe::State* st, bool want_z, Ctx& c, bool touch = true) {
    const FbDev* dev = &d->base;
    const uint32_t cfmt = tcl::rt_code(cs.fmt);
    if (!cfmt || !place_of(d, cs, c.color, touch) || cs.width > kMaxCoord || cs.height > kMaxCoord)
        return pipe_decline(*dev, "riva kelvin: colour target", static_cast<uint32_t>(cs.fmt));
    const uint32_t cpp = pipe::fmt_info(cs.fmt).bytes;
    const PipeFmt zf = cpp == 4 ? PipeFmt::kZ24UnormS8Uint : PipeFmt::kZ16Unorm;
    c.zeta = c.color;
    c.zmax = zf == PipeFmt::kZ16Unorm ? 65535.0f : 16777215.0f;
    bool zs = false;
    if (st && want_z) {
        if (st->zs.fmt != zf) {
            note(dev, "depth buffer of another size than the colour pixels");
        } else if (!place_of(d, st->zs, c.zeta, touch) || c.zeta.swz != c.color.swz || st->zs.width < cs.width || st->zs.height < cs.height ||
                   (c.zeta.swz && (c.zeta.log2w != c.color.log2w || c.zeta.log2h != c.color.log2h))) {
            return pipe_decline(*dev, "riva kelvin: depth target");
        } else if (d->hierz_off && uint64_t{fixed::align_to(cs.width, 128)} * fixed::align_to(cs.height, 2) > kelvin_hierz_bytes(d)) {
            return pipe_decline(*dev, "riva kelvin: depth target beyond the hierarchical depth buffer");
        } else {
            zs = true;
            c.hierz_pitch = fixed::align_to(cs.width, 128);
        }
    }
    if (!zs) c.zeta = c.color;
    c.rt[2] = (c.color.swz ? kv::kRtSwizzled | c.color.log2w << kv::kRtLog2WShift | c.color.log2h << kv::kRtLog2HShift : kv::kRtLinear) | cfmt |
              (zf == PipeFmt::kZ16Unorm ? kv::kRtZ16 : kv::kRtZ24S8);
    c.rt[3] = c.zeta.pitch << 16 | c.color.pitch, c.rt[4] = c.color.off, c.rt[5] = c.zeta.off;
    c.clip_h = (cs.width - 1) << 16, c.clip_v = (cs.height - 1) << 16;
    pipe::Rect r{0, 0, cs.width, cs.height};
    if (st && !fixed::clip_rect(*st, cs.width, cs.height, r)) c.none = true;
    c.rt[0] = r.w << 16 | r.x, c.rt[1] = r.h << 16 | r.y;
    return true;
}

// touch false: the query of fixed_exact, no tile regions are taken
bool build(RivaDev* d, const pipe::State& st, Ctx& c, bool touch = true) {
    const FbDev* dev = &d->base;
    c = {};
    if (!st.ncolor || !st.color[0].valid()) return pipe_decline(*dev, "riva kelvin: no colour target");
    const pipe::Surface& cs = st.color[0];
    const pipe::Fixed& f = *st.ff;
    const bool want_z = st.zs.valid() && (st.ds.depth_test || st.ds.stencil);
    if (!target(d, cs, &st, want_z, c, touch)) return false;
    const bool zs = want_z && st.zs.fmt == (pipe::fmt_info(cs.fmt).bytes == 4 ? PipeFmt::kZ24UnormS8Uint : PipeFmt::kZ16Unorm);

    // Alpha test, blending, depth and stencil in GL terms
    const pipe::Blend& b = st.blend[0];
    const bool test_z = zs && st.ds.depth_test;
    c.enables[0] = f.alpha_func != PipeCompare::kAlways;
    c.raster[0] = kv::kGlNever + static_cast<uint32_t>(f.alpha_func), c.raster[1] = fixed::unorm8(f.alpha_ref);
    c.raster[2] = 1, c.raster[3] = 0, c.raster[5] = kv::kBlendAdd;
    if (b.logic) {
        c.logic[0] = 1, c.logic[1] = 0x1500 + static_cast<uint32_t>(b.logic_op);
    } else if (b.enable) {
        if (b.src_a != b.src_rgb || b.dst_a != b.dst_rgb || b.eq_a != b.eq_rgb) note(dev, "separate alpha blending");
        const bool src_ok = tcl::kSrcFactors & bit(b.src_rgb), dst_ok = tcl::kBlendFactors & bit(b.dst_rgb);
        if (!src_ok || !dst_ok) note(dev, "blend factor");
        c.enables[1] = 1;
        c.raster[2] = src_ok ? tcl::blend_code(b.src_rgb) : 1u, c.raster[3] = dst_ok ? tcl::blend_code(b.dst_rgb) : 0u;
        c.raster[4] = fixed::pack_constant(st.blend_color);
        c.raster[5] = static_cast<uint32_t>(b.eq_rgb) < 5 ? kv::kBlendEqs[static_cast<uint32_t>(b.eq_rgb)] : kv::kBlendAdd;
    }
    if (!b.logic) c.logic[1] = kv::kLogicCopy;
    c.enables[3] = test_z;
    c.raster[6] = kv::kGlNever + static_cast<uint32_t>(test_z ? st.ds.depth_func : PipeCompare::kAlways);
    const uint32_t m = b.color_mask;
    c.raster[7] = (m & 1u ? 1u << 16 : 0u) | (m & 2u ? 1u << 8 : 0u) | (m & 4u ? 1u : 0u) | (m & 8u ? 1u << 24 : 0u);
    c.raster[8] = test_z && st.ds.depth_write;
    c.raster[9] = 0xff, c.raster[10] = kv::kGlNever + static_cast<uint32_t>(PipeCompare::kAlways), c.raster[12] = 0xff;
    c.raster[13] = c.raster[14] = c.raster[15] = kv::kStencilKeep;
    if (zs && st.ds.stencil) {
        if (st.zs.fmt != PipeFmt::kZ24UnormS8Uint) {
            note(dev, "stencil");
        } else {
            const pipe::Stencil& s = st.ds.front;
            c.stencil_en = 1;
            c.raster[9] = s.writemask & 0xffu, c.raster[10] = kv::kGlNever + static_cast<uint32_t>(s.func), c.raster[11] = s.ref & 0xffu, c.raster[12] = s.mask & 0xffu;
            c.raster[13] = kv::kStencilOps[static_cast<uint32_t>(s.fail) & 7u], c.raster[14] = kv::kStencilOps[static_cast<uint32_t>(s.zfail) & 7u];
            c.raster[15] = kv::kStencilOps[static_cast<uint32_t>(s.zpass) & 7u];
        }
    }
    if (st.rs.flags & abi::kPipeRsPolyStipple) { // rows of the pattern by memory row
        c.stipple_en = 1;
        const bool flip = st.rs.flags & abi::kPipeRsFragCoordLowerLeft;
        for (uint32_t r = 0; r < 32; ++r) c.stipple[r] = st.rs.poly_stipple[(flip ? cs.height - 1 - r : r) & 31u];
    }

    // Fog by the factor the T&L layer computed: the coordinate 1 - f with the linear coefficients {2, -1}
    c.fog_on = f.fog != abi::PipeFog::kOff;
    const float fc[4] = {f.fog_color[2], f.fog_color[1], f.fog_color[0], 1.0f}; // R in the low byte
    c.fog[0] = kv::kFogLinear, c.fog[1] = kv::kFogCoordFog, c.fog[2] = c.fog_on, c.fog[3] = fixed::pack_constant(fc);
    c.fog_k[0] = 2.0f, c.fog_k[1] = -1.0f;

    // Units with a texture: one combiner stage each, a stage that passes the colour on for those between
    const uint32_t units = tnl::tex_units(st);
    if (units & ~((1u << kv::kUnits) - 1u)) note(dev, "texture units");
    c.units = units & ((1u << kv::kUnits) - 1u);
    for (uint32_t u = 0; u < kv::kUnits; ++u)
        if ((c.units >> u & 1u) && !texture(d, c, u, st.tex[1][u])) return false;
    combiners(dev, f, c.units, pipe::color_sum(f), c);
    return true;
}

template <class Put> void rc_emit(const Ctx& c, Put put) {
    put(kv::kRcInAlpha, c.rc_in_a, kv::kMaxCombiners);
    put(kv::kRcFinal0, c.rc_final, 2);
    put(kv::kRcConstColor0, c.rc_const, kv::kMaxCombiners);
    put(kv::kRcOutAlpha, c.rc_out_a, kv::kMaxCombiners);
    put(kv::kRcInRgb, c.rc_in_rgb, kv::kMaxCombiners);
    put(kv::kRcOutRgb, c.rc_out_rgb, kv::kMaxCombiners);
    put(kv::kRcEnable, &c.rc_enable, 1);
}

void emit_target(RivaDev* d, const Ctx& c) {
    kn(d, kv::kRtHoriz, c.rt, 6);
    k1(d, kv::kClipHoriz, c.clip_h), k1(d, kv::kClipVert, c.clip_v);
    if (d->hierz_off) {
        const uint32_t hz[2] = {c.hierz_pitch ? c.hierz_pitch : fixed::align_to(kv::kHierzMaxW, 128), d->hierz_off};
        kn(d, kv::kHierzPitch, hz, 2);
    }
}

void emit(RivaDev* d, const Ctx& c) {
    for (uint32_t u = 0; u < kv::kUnits; ++u)
        if (c.unit[u].tail_len) { // the engine is idle before the CPU touches what a draw may still sample
            riva_wait_idle(&d->base);
            uint8_t buf[kTailBytes];
            vram_bytes(d, c.unit[u].tail_src, buf, c.unit[u].tail_len, false);
            vram_bytes(d, c.unit[u].offset, buf, c.unit[u].tail_len, true);
        }
    emit_target(d, c);
    kn(d, kv::kAlphaFuncEnable, c.enables, 5);
    k1(d, kv::kStencilEnable, c.stencil_en);
    kn(d, kv::kAlphaFunc, c.raster, 16);
    kn(d, kv::kLogicOpEnable, c.logic, 2);
    k1(d, kv::kPolyStippleEnable, c.stipple_en);
    if (c.stipple_en) kn(d, kv::kPolyStipple, c.stipple, 32);
    kn(d, kv::kFogMode, c.fog, 4);
    const uint32_t k[3] = {fbits(c.fog_k[0]), fbits(c.fog_k[1]), fbits(c.fog_k[2])};
    kn(d, kv::kFogCoeff, k, 3);
    for (uint32_t u = 0; u < kv::kUnits; ++u) {
        const Unit& o = c.unit[u];
        if (!(c.units >> u & 1u)) {
            k1(d, kv::tex_enable(u), 0);
            continue;
        }
        const uint32_t w[4] = {o.offset, o.format, o.wrap, o.enable};
        kn(d, kv::tex_offset(u), w, 4);
        if (o.npot_pitch) k1(d, kv::tex_npot_pitch(u), o.npot_pitch), k1(d, kv::tex_npot_size(u), o.npot_size);
        k1(d, kv::tex_filter(u), o.filter), k1(d, kv::tex_border(u), o.border);
    }
    k1(d, kv::kTexShaderOp, c.shader_op);
    rc_emit(c, [d](uint32_t m, const uint32_t* v, uint32_t n) { kn(d, m, v, n); });
}

// Window positions times w through the identity: the engine divides and interpolates with w
constexpr tcl::VtxMethods kVtx = {kv::kBeginEnd, kv::kVtxCol4i, kv::kVtxCol23i, kv::kVtxFog1f, kv::kVtxPos4f, kv::vtx_tex4f};
void draw(RivaDev* d, const Ctx& c, const tnl::Batch& b) { tcl::draw_tris(d, kVtx, c.units, c.fog_on, c.zmax, b); }

// Class 0x597 lacks the NV20 POINT_SMOOTH_ENABLE method. Use the first
// point sprite coordinate to filter an alpha disk instead. Its immutable
// A4R4G4B4 texels follow all four mip tails in the reserved scratch page.
constexpr uint32_t kPointMask = kv::kUnits * kTailBytes;
constexpr uint32_t kPointSide = 32;
static_assert(kPointMask + kPointSide * kPointSide * 2 <= kScratchBytes);
void init_point_mask(RivaDev* d) {
    for (uint32_t y = 0; y < kPointSide; ++y) {
        for (uint32_t x = 0; x < kPointSide; x += 2) {
            const float dx = float(x) - 15.5f, dy = float(y) - 15.5f;
            const uint32_t alpha = fixed::unorm8(16.5f - fm::sqrt(dx * dx + dy * dy)) >> 4;
            auto& word = d->base.pixels[((d->scratch_off + kPointMask) >> 2) + (swizzle(kPointSide, kPointSide, x, y) >> 1)];
            // Write both adjacent texels together without reading video memory.
            const float next = dx + 1;
            const uint32_t adjacent = fixed::unorm8(16.5f - fm::sqrt(next * next + dy * dy)) >> 4;
            word = abi::cpu_to_le32(0x0fff0fffu | (alpha << 12) | (adjacent << 28));
        }
    }
}

// For smooth points the disk multiplies only source alpha. With depth
// writes off and standard source-alpha blending its corners are invisible.
bool setup_points(const pipe::State& st, Ctx& c, uint32_t scratch) {
    const pipe::Fixed& f = *st.ff;
    const auto& blend = st.blend[0];
    if (c.units || (st.rs.flags & (abi::kPipeRsPointSprite | abi::kPipeRsProgPointSize | abi::kPipeRsPolyStipple)) ||
        !(st.rs.point_size >= 1 && st.rs.point_size <= 64) ||
        !(f.point_min >= 0 && f.point_min < f.point_max && f.point_max <= 64) ||
        !(f.point_atten[0] > 0 && f.point_atten[1] >= 0 && f.point_atten[2] >= 0)) return false;
    // Aliased points need round-to-nearest sizing. Kelvin truncates them.
    if (!(st.rs.flags & abi::kPipeRsPointSmooth)) return false;
    if (st.ds.depth_write || !blend.enable || blend.logic || blend.src_rgb != PipeBlendFactor::kSrcAlpha ||
        blend.dst_rgb != PipeBlendFactor::kOneMinusSrcAlpha || blend.eq_rgb != abi::PipeBlendEq::kAdd ||
        f.alpha_func != PipeCompare::kAlways) return false;
    Unit& o = c.unit[0];
    o.offset = scratch + kPointMask;
    o.format = kv::kTfDma0 | kv::kTfBorderColor | kv::kTf2d | kv::kTfA4R4G4B4 << kv::kTfFmtShift |
               1u << kv::kTfLevelsShift | 5u << kv::kTfLog2UShift | 5u << kv::kTfLog2VShift;
    o.wrap = kv::kWrapEdge * 0x10101u;
    o.enable = kv::kTeEnable;
    o.filter = kv::kTfiKernel | kv::kFilterLinear << kv::kTfiMinShift | kv::kFilterLinear << kv::kTfiMagShift;
    c.units = 1;
    c.shader_op = kv::kShaderTexture2d;
    c.rc_in_a[0] = (kv::kRcPrimary | kv::kRcAlpha) << kv::kRcShiftA | (kv::kRcTexture0 | kv::kRcAlpha) << kv::kRcShiftB;
    c.rc_out_a[0] = kv::kRcSpare0 << kv::kRcOutAbShift;
    return true;
}

constexpr uint32_t kModelView = 0x480, kPointParams = 0xa30;
void emit_points(RivaDev* d, const pipe::State& st) {
    const pipe::Fixed& f = *st.ff;
    k1(d, kv::kUnka1c, 0x101); // enable point sprites and replace unit 0 coordinates
    k1(d, kv::kPointSize, fbits(fm::clamp(st.rs.point_size, f.point_min, f.point_max)));
    if (f.point_atten[0] == 1 && !f.point_atten[1] && !f.point_atten[2]) return;
    uint32_t mv[16];
    for (unsigned i = 0; i < 4; ++i)
        for (unsigned j = 0; j < 4; ++j) mv[4*i+j] = fbits(f.modelview.m[4*j+i]);
    kn(d, kModelView, mv, 16);
    // As on NV2A, clamp the reciprocal square root in a normalized range,
    // then scale by (max-min) and bias by min. Fold size into attenuation.
    const float span = f.point_max - f.point_min, scale = span / st.rs.point_size, k = scale * scale;
    const uint32_t params[] = {fbits(k * f.point_atten[0]), fbits(k * f.point_atten[1]), fbits(k * f.point_atten[2]),
                               fbits(span), 0, 0, fbits(-f.point_min / span), fbits(f.point_min)};
    kn(d, kPointParams, params, 8);
    k1(d, kv::kPointParamsEnable, 1);
}

// Kelvin's fixed projection takes row-major object-to-window coordinates
// before division. Bake viewport scale and bias into the four rows once.
bool draw_object(FbDev* self, const pipe::State& st, const tnl::ObjectDraw& b) {
    RivaDev* d = dev_of(self);
    const auto& f = *st.ff;
    const bool lit = f.light_flags & abi::kPipeLtEnable;
    const bool points = b.prim == abi::PipePrim::kPoints;
    if (points && (d->chipset != 0x28 || lit)) return false;
    const bool flat = !points && (st.rs.flags & abi::kPipeRsFlatShade);
    if (d->dead || (flat && (st.rs.flags & abi::kPipeRsFlatFirst)) ||
        st.rs.cull == abi::PipeCull::kFrontAndBack || st.ds.stencil ||
        st.vp.znear != 0 || st.vp.zfar <= 0 || st.vp.zfar > 1) return false;
    if (lit && (!b.direction || f.lights != 1 || f.light[0].position[3] != 0 ||
                f.light[0].spot_cos != -1 || (f.track & 15u) != 3u ||
                !(f.light_flags & abi::kPipeLtNormalize))) return false;
    if (lit) for (unsigned i = 0; i < 3; ++i)
        if (f.mat[0].specular[i] || f.mat[0].emission[i]) return false;
    Ctx c;
    if (!build(d, st, c)) return false;
    if (c.none) return true;
    const uint32_t stream_units = c.units; // sprite coordinates are generated in hardware
    if (points && !setup_points(st, c, d->scratch_off)) return false;
    c.enables[2] = !points && st.rs.cull != abi::PipeCull::kNone;
    emit(d, c);
    if (c.enables[2]) {
        k1(d, kv::kCullFace, st.rs.cull == abi::PipeCull::kBack ? kv::kCullBack : 0x404);
        k1(d, kv::kFrontFace, st.rs.flags & abi::kPipeRsFrontCcw ? kv::kFrontCcw : 0x900);
    }
    if (points) emit_points(d, st);
    if (flat) k1(d, kv::kShadeModel, 0x1d00);
    const float sx = st.vp.w * .5f, sy = st.vp.h * .5f;
    uint32_t mat[16], identity[16];
    for (unsigned j = 0; j < 4; ++j) {
        const float* p = b.mvp + 4*j;
        mat[j] = fbits(sx*p[0] + (sx+st.vp.x)*p[3]);
        mat[j+4] = fbits(sy*p[1] + (sy+st.vp.y)*p[3]);
        mat[j+8] = fbits(.5f*c.zmax*st.vp.zfar*(p[2]+p[3]));
        mat[j+12] = fbits(p[3]);
    }
    kn(d, kv::kProjection, mat, 16);
    const bool short_z = st.vp.zfar != 1 || c.zmax != 16777215.0f;
    if (short_z) k1(d, kv::kDepthRangeNear + 4, fbits((c.zmax+1)*st.vp.zfar));
    if (lit) {
        uint32_t inv[16] = {}, ambient[3], diffuse[3], dir[3], zero[3] = {};
        for (unsigned i = 0; i < 3; ++i) {
            for (unsigned j = 0; j < 3; ++j) inv[4*i+j] = fbits(b.normal_matrix[3*j+i]);
            ambient[i] = fbits(f.ambient[i]+f.light[0].ambient[i]);
            diffuse[i] = fbits(f.light[0].diffuse[i]);
            dir[i] = fbits(b.direction[i]);
        }
        inv[15] = fbits(1);
        kn(d, 0x580, inv, 16);
        k1(d, 0x298, 0x14);
        kn(d, 0xa10, ambient, 3);
        kn(d, 0x3a8, zero, 3);
        kn(d, 0x1000, zero, 3);
        kn(d, 0x100c, diffuse, 3);
        kn(d, 0x1018, zero, 3);
        kn(d, 0x1034, dir, 3);
        k1(d, kv::kNormalizeEnable, 1);
        k1(d, kv::kEnabledLights, 1);
        k1(d, kv::kLightingEnable, 1);
    }
    uint32_t fmt[13];
    for (auto& v : fmt) v = 2;
    fmt[0] = (b.pos_size << 4) | 2;
    if (lit) fmt[2] = 0x32;
    fmt[3] = 0x44;
    uint32_t stride = b.pos_size + (lit ? 4 : 1);
    for (unsigned u = 0; stream_units >> u; ++u)
        if (stream_units >> u & 1u) {
            const uint32_t size = b.uv_mask >> u & 1u ? 2 : 4;
            fmt[9+u] = (size << 4) | 2;
            stride += size;
        }
    kn(d, 0x1760, fmt, 13);
    k1(d, kv::kBeginEnd, static_cast<uint32_t>(b.prim)+1);
    for (uint32_t i = 0; i < b.count && !d->dead;) {
        const uint32_t n = b.count-i < 64 ? b.count-i : 64;
        const uint32_t words = n * stride;
        push_wait(d, words + 1);
        if (d->dead) return false;
        // One non-incrementing inline array packet. push_wait reserved
        // contiguous space for the entire packet, including the header.
        auto* dst = d->base.pixels + (d->push_off >> 2) + d->cur;
        auto put = [&](uint32_t v) { *dst++ = abi::cpu_to_le32(v); };
        put(0x40000000u | push_hdr(kScTcl, 0x1818, words));
        const uint32_t end = i + n;
        if (b.xyzw_normal && lit && !stream_units && b.pos_size == 4) {
            const uint32_t a = b.argb;
            const uint32_t rgba = (a & 0xff00ff00u) | (a >> 16 & 255u) | (a & 255u) << 16;
            for (; i < end; ++i) {
                const uint32_t id = b.index16 ? abi::rd_le16(b.index16 + 2*i) : i;
                if (id >= b.records) break;
                const uint8_t* src = b.xyzw_normal + id * 28;
                for (unsigned k = 0; k < 7; ++k) put(abi::rd_le32(src + k*4));
                put(rgba);
            }
        }
        for (; i < end; ++i) {
            tnl::ObjectVertex v;
            b.fetch(b.context, i, v);
            for (uint32_t j = 0; j < b.pos_size; ++j) put(fbits(v.position[j]));
            if (lit) for (uint32_t j = 0; j < 3; ++j) put(fbits(v.normal[j]));
            const uint32_t a = v.argb;
            put((a & 0xff00ff00u) | (a >> 16 & 255u) | (a & 255u) << 16);
            for (unsigned u = 0; stream_units >> u; ++u)
                for (unsigned j = 0; j < (fmt[9+u] >> 4); ++j) put(fbits(v.tex[u][j]));
        }
        d->cur += words + 1;
        d->words += words + 1;
        d->free -= words + 1;
    }
    k1(d, kv::kBeginEnd, 0);
    for (auto& v : fmt) v = 2;
    kn(d, 0x1760, fmt, 13);
    if (lit) {
        k1(d, kv::kLightingEnable, 0);
        k1(d, kv::kEnabledLights, 0);
        k1(d, kv::kNormalizeEnable, 0);
        k1(d, 0x298, 0);
        d->lit_vertices += b.count;
    }
    if (flat) k1(d, kv::kShadeModel, kv::kShadeSmooth);
    for (unsigned i = 0; i < 16; ++i) identity[i] = fbits(i % 5 ? 0 : 1);
    kn(d, kv::kProjection, identity, 16);
    if (points) {
        k1(d, kv::kPointParamsEnable, 0);
        k1(d, kv::kPointSize, fbits(1.0f));
        kn(d, kModelView, identity, 16);
        k1(d, kv::kUnka1c, 0x800);
        k1(d, kv::tex_enable(0), 0);
        k1(d, kv::kTexShaderOp, 0);
    }
    if (short_z) k1(d, kv::kDepthRangeNear + 4, fbits(16777216.0f));
    d->transformed += b.count;
    if (b.prim == abi::PipePrim::kTriangles) d->triangles += b.count / 3;
    else if (b.prim == abi::PipePrim::kQuads) d->triangles += (b.count / 4) * 2;
    else if (!points && b.count >= 3) d->triangles += b.prim == abi::PipePrim::kQuadStrip ? (b.count - 2) & ~1u : b.count - 2;
    push_kick(d);
    return true;
}

bool kelvin_draw_tris(FbDev* self, const pipe::State& st, const tnl::Batch& b) {
    RivaDev* d = dev_of(self);
    if (d->dead) return pipe_decline(*self, "riva: engine locked up");
    Ctx c;
    if (!build(d, st, c)) return false;
    if (c.none || b.verts < 3) return true;
    emit(d, c);
    d->host_vertices += b.verts;
    draw(d, c, b);
    push_kick(d);
    return true;
}

// Stencil under a write mask by two triangles that replace it; colour and depth stay
bool masked_stencil(RivaDev* d, const pipe::State& st, const pipe::Clear& clr) {
    pipe::Fixed f{};
    pipe::State s = st;
    s.ff = &f, s.ds = {}, s.blend[0] = {}, s.blend[0].color_mask = 0, s.rs.flags = 0;
    s.ds.stencil = true, s.ds.front.func = PipeCompare::kAlways, s.ds.front.ref = clr.stencil, s.ds.front.mask = 0xff;
    s.ds.front.fail = s.ds.front.zfail = s.ds.front.zpass = abi::PipeStencilOp::kReplace, s.ds.front.writemask = st.ds.front.writemask;
    for (auto& u : s.tex[1]) u = {};
    Ctx c;
    if (!build(d, s, c)) return false;
    if (c.none) return true;
    const float w = static_cast<float>(st.color[0].width), h = static_cast<float>(st.color[0].height);
    float data[6 * 6];
    static constexpr uint8_t kCorner[6] = {0, 1, 2, 2, 1, 3};
    for (uint32_t i = 0; i < 6; ++i) {
        const tnl::Vertex vx = {kCorner[i] & 1 ? w : 0.0f, kCorner[i] & 2 ? h : 0.0f, 0.0f, 1.0f, 0xff000000u, 0xff000000u};
        __builtin_memcpy(&data[i * 6], &vx, sizeof(vx));
    }
    tnl::Batch b;
    b.data = data, b.verts = 6, b.stride = 6;
    emit(d, c);
    draw(d, c, b);
    return true;
}

// CLEAR_BUFFERS within the scissor rectangle: colour channels by the mask, depth, stencil
bool kelvin_pipe_clear(FbDev* self, pipe::State& st, const pipe::Clear& clr) {
    RivaDev* d = dev_of(self);
    if (d->dead) return pipe_decline(*self, "riva: engine locked up");
    const bool all = clr.mask & abi::kPipeClearNoMasks;
    const bool want_c = (clr.mask & abi::kPipeClearColor) && st.ncolor && st.color[0].valid();
    const bool want_z = (clr.mask & abi::kPipeClearDepth) && st.zs.valid() && (all || st.ds.depth_write);
    const uint32_t smask = all ? 0xffu : st.ds.front.writemask & 0xffu;
    const bool want_s = (clr.mask & abi::kPipeClearStencil) && st.zs.valid() && st.zs.fmt == PipeFmt::kZ24UnormS8Uint && smask;
    if (!want_c && !want_z && !want_s) return true;
    // the engine pairs depth only with colour of its size, else zeta is the colour: two clears
    const bool colour = st.ncolor && st.color[0].valid();
    if ((want_z || want_s) && colour && st.zs.fmt != (pipe::fmt_info(st.color[0].fmt).bytes == 4 ? PipeFmt::kZ24UnormS8Uint : PipeFmt::kZ16Unorm)) {
        const pipe::Surface zs = st.zs;
        const uint32_t n = st.ncolor;
        pipe::Clear cc = clr, zc = clr;
        cc.mask &= ~(abi::kPipeClearDepth | abi::kPipeClearStencil), zc.mask &= ~abi::kPipeClearColor;
        st.zs = {};
        bool ok = !want_c || kelvin_pipe_clear(self, st, cc);
        st.zs = zs, st.ncolor = 0;
        ok = ok && kelvin_pipe_clear(self, st, zc);
        st.ncolor = n;
        return ok;
    }
    // without a colour target, the depth buffer stands in for it and its channels stay
    pipe::Surface cs = want_c || (st.ncolor && st.color[0].valid()) ? st.color[0] : st.zs;
    if (!st.ncolor || !st.color[0].valid()) cs.fmt = st.zs.fmt == PipeFmt::kZ16Unorm ? PipeFmt::kB5G6R5Unorm : PipeFmt::kB8G8R8A8Unorm;
    Ctx c;
    if (!target(d, cs, &st, want_z || want_s, c)) return false;
    if (c.none) return true;
    uint32_t bits = 0;
    if (want_c) {
        const uint32_t m = all ? 15u : st.blend[0].color_mask;
        bits |= (m & 1u ? kv::kClearR : 0u) | (m & 2u ? kv::kClearG : 0u) | (m & 4u ? kv::kClearB : 0u) | (m & 8u ? kv::kClearA : 0u);
    }
    uint32_t px = fixed::pack_constant(clr.color);
    if (cs.fmt == PipeFmt::kB5G6R5Unorm) {
        auto q = [](float v, float m) { return static_cast<uint32_t>(fm::iround(fm::clamp(v, 0.0f, 1.0f) * m)); };
        px = q(clr.color[0], 31) << 11 | q(clr.color[1], 63) << 5 | q(clr.color[2], 31);
    }
    const bool z16 = st.zs.fmt == PipeFmt::kZ16Unorm;
    const double z = static_cast<double>(fm::clamp(clr.depth, 0.0f, 1.0f));
    const uint32_t zv = static_cast<uint32_t>(static_cast<int32_t>(z * (z16 ? 65535.0 : 16777215.0) + 0.5));
    if (want_z) bits |= kv::kClearZ;
    if (want_s && smask == 0xff) bits |= kv::kClearStencil;
    emit_target(d, c);
    if (bits) {
        // On NV28, leaving depth writes enabled from the previous draw
        // can reject geometry after a clear (glgears followed by Quake).
        // CLEAR_BUFFERS uses its own mask. emit() restores the draw mask.
        if (d->chipset == 0x28 && want_z) k1(d, kv::kDepthWrite, 0);
        k1(d, kv::kClearValue, px), k1(d, kv::kClearDepthValue, z16 ? zv : zv << 8 | clr.stencil);
        k1(d, kv::kClearBuffers, bits);
        ++d->clears_3d;
    }
    if (want_s && smask != 0xff) {
        if (!st.ncolor || !st.color[0].valid()) return pipe_decline(*self, "riva kelvin: masked stencil clear without colour");
        if (!masked_stencil(d, st, clr)) return false;
    }
    push_kick(d);
    return true;
}

void kelvin_pipe_caps(FbDev*, abi::PipeCaps& c) {
    c.level = static_cast<uint32_t>(abi::PipeLevel::kFixed);
    c.features = abi::kPipeFeatHw | abi::kPipeFeatTexCube | abi::kPipeFeatTex3d;
    c.max_tex3d_size = 1u << kMaxTex3dLog2, c.max_cube_size = 1u << kMaxTexLog2;
    c.max_tex_size = 1u << kMaxTexLog2, c.max_fs_units = kv::kUnits, c.max_targets = 1, c.max_attribs = pipe::kMaxAttribs;
    c.max_point_size = c.max_line_width = fm::bits(64.0f);
    c.env_ops = bit(PipeEnvOp::kReplace) | bit(PipeEnvOp::kModulate) | bit(PipeEnvOp::kAdd) | bit(PipeEnvOp::kAddSigned) | bit(PipeEnvOp::kInterpolate) |
                bit(PipeEnvOp::kSubtract) | bit(PipeEnvOp::kDot3Rgb) | bit(PipeEnvOp::kDot3Rgba);
    c.blend_src = tcl::kSrcFactors, c.blend_dst = tcl::kBlendFactors;
    c.blend_eqs = 0x1f;
    c.stencil_ops = 0xff;
    c.tex_wraps = bit(PipeWrap::kRepeat) | bit(PipeWrap::kMirroredRepeat) | bit(PipeWrap::kClampToEdge) | bit(PipeWrap::kClampToBorder) | bit(PipeWrap::kClamp);
    c.fixed_flags = abi::kPipeFixedColorMask | abi::kPipeFixedCrossbar | abi::kPipeFixedLogicOp | abi::kPipeFixedPolyStipple;
}

// FbDev::fixed_exact: the notes of build (docs/gpu-3d-interface.md)
bool kelvin_fixed_exact(FbDev* self, const pipe::State& st) {
    return fixed_exact_by_notes(*self, [&] {
        Ctx c;
        build(dev_of(self), st, c, false);
    });
}

} // namespace

void combiner_methods(const FbDev* dev, const pipe::Fixed& f, uint32_t units, uint32_t* methods) {
    Ctx c;
    c.fog_on = f.fog != abi::PipeFog::kOff;
    combiners(dev, f, units, pipe::color_sum(f), c);
    rc_emit(c, [methods](uint32_t m, const uint32_t* v, uint32_t n) { __builtin_memcpy(methods + m / 4, v, n * 4); });
}
} // namespace kelvin

// Copy a linear framebuffer rectangle directly into a swizzled texture.
// Rectangle coordinates are in texels. Reversing T handles GL's opposite Y origin.
bool kelvin_rect_copy(RivaDev* d, const pipe::Surface& ds, const pipe::Rect& dr, const pipe::Surface& ss, const pipe::Rect& sr, bool mirror_y) {
    if (d->dead || ds.fmt != PipeFmt::kB8G8R8A8Unorm || ss.fmt != ds.fmt || ds.driver_zs || ss.driver_zs ||
        ss.tiling || ds.target != abi::PipeTexTarget::k2D || ds.layers != 1 || ss.layers != 1 ||
        dr.w != sr.w || dr.h != sr.h || !dr.w || !dr.h || ss.width > kMaxCoord || ss.height > kMaxCoord ||
        uint64_t{sr.x} + sr.w > ss.width || uint64_t{sr.y} + sr.h > ss.height ||
        uint64_t{dr.x} + dr.w > ds.width || uint64_t{dr.y} + dr.h > ds.height ||
        (ss.mem.vram & (kelvin::kTexAlign - 1)) || ss.mem.vram >= d->base.vram_bytes || ds.mem.vram >= d->base.vram_bytes ||
        ss.mem.size > d->base.vram_bytes - ss.mem.vram || ds.mem.size > d->base.vram_bytes - ds.mem.vram ||
        uint64_t{ss.pitch} * ss.height > ss.mem.size ||
        (ss.mem.vram < ds.mem.vram + ds.mem.size && ds.mem.vram < ss.mem.vram + ss.mem.size)) return false;
    Place sp;
    if (!place_of(d, ss, sp) || sp.swz) return false;
    // No scissor or depth surface. Set up a replace pass without a full
    // pipe::State on the server stack.
    kelvin::Ctx c;
    if (!kelvin::target(d, ds, nullptr, false, c) || !c.color.swz ||
        uint64_t{c.color.off} + uint64_t{ds.width} * ds.height * 4 > ds.mem.vram + ds.mem.size) return false;
    c.raster[0] = c.raster[6] = c.raster[10] = kv::kGlNever + 7;
    c.raster[2] = 1, c.raster[5] = kv::kBlendAdd, c.raster[7] = 0x01010101;
    c.raster[9] = c.raster[12] = 0xff;
    c.raster[13] = c.raster[14] = c.raster[15] = kv::kStencilKeep;
    c.logic[1] = kv::kLogicCopy;
    c.fog[0] = kv::kFogLinear, c.fog[1] = kv::kFogCoordFog;
    c.rc_enable = 1 | kv::kRcUniqueC0;
    rc::final_words(false, false, kv::kRcSpare0 | kv::kRcAlpha, c.rc_final);
    c.units = 1, c.shader_op = kv::kShaderTexture2d;
    kelvin::Unit& o = c.unit[0];
    o.offset = sp.off;
    o.format = kv::kTfDma0 | kv::kTfBorderColor | kv::kTf2d | kv::kTfA8R8G8B8Rect << kv::kTfFmtShift |
               1u << kv::kTfLevelsShift | fixed::log2_floor(ss.width) << kv::kTfLog2UShift | fixed::log2_floor(ss.height) << kv::kTfLog2VShift;
    o.wrap = kv::kWrapEdge * 0x10101u, o.enable = kv::kTeEnable;
    o.filter = kv::kTfiKernel | kv::kFilterNearest << kv::kTfiMinShift | kv::kFilterNearest << kv::kTfiMagShift;
    o.npot_pitch = sp.pitch << 16, o.npot_size = ss.width << 16 | ss.height;
    c.rc_in_rgb[0] = kv::kRcTexture0 << kv::kRcShiftA | kelvin::Combiner::one(false) << kv::kRcShiftB;
    c.rc_in_a[0] = c.rc_in_rgb[0] | kv::kRcAlpha << kv::kRcShiftA;
    c.rc_out_rgb[0] = c.rc_out_a[0] = kv::kRcSpare0 << kv::kRcOutAbShift;
    float data[6 * 10];
    static constexpr uint8_t corner[6] = {0, 1, 2, 2, 1, 3};
    for (unsigned i = 0; i < 6; ++i) {
        const bool right = corner[i] & 1, bottom = corner[i] & 2;
        const tnl::Vertex v = {float(dr.x + (right ? dr.w : 0)), float(dr.y + (bottom ? dr.h : 0)), 0, 1, ~0u, 0};
        float* p = data + 10 * i;
        __builtin_memcpy(p, &v, sizeof(v));
        p[6] = float(sr.x + (right ? sr.w : 0)), p[7] = float(sr.y + (bottom != mirror_y ? sr.h : 0));
        p[8] = 0, p[9] = 1;
    }
    tnl::Batch batch;
    batch.data = data, batch.verts = 6, batch.stride = 10, batch.units = 1;
    kelvin::emit(d, c);
    kelvin::draw(d, c, batch);
    push_kick(d);
    return true;
}

uint32_t kelvin_hierz_bytes(const RivaDev* d) {
    return d->chipset >= 0x25 ? fixed::align_to(kv::kHierzMaxW, 128) * fixed::align_to(kv::kHierzMaxH, 2) : 0u;
}

// nouveau's nv20_gr_init with the table of contexts and the context of channel 0 its channel setup writes, then the
// tile regions of PGRAPH as PFB has them (nv20_gr_tile)
void kelvin_pgraph(RivaDev* d) {
    using namespace kv;
    for (uint32_t i = 0; i < kCtxTableBytes; i += 4) kelvin::inst_w(d, kCtxTable + i, 0);
    kelvin::write_context(d, kGrCtx);
    kelvin::inst_w(d, kCtxTable, kGrCtx >> 4);
    wr(d, kGrCtxTable, kCtxTable >> 4);
    const bool nv20 = d->chipset == 0x20;
    wr(d, kGrRdiIndex, nv20 ? 0x003d0000 : 0x02c80000);
    for (uint32_t i = 0; i < (nv20 ? 15u : 32u); ++i) wr(d, kGrRdiData, 0);
    for (uint32_t i = 0; i < 2000 && rd(d, kGrStatus); ++i) sleep_ms(d, 1);
    wr(d, kGrIntr, ~0u), wr(d, kGrIntrEn, ~0u);
    wr(d, kGrDebug0, ~0u), wr(d, kGrDebug0, 0);
    wr(d, kGrDebug1, 0x00118700), wr(d, kGrDebug3, kDebug3AutoCtx), wr(d, kGrDebug4, 0), wr(d, 0x40009c, 0x40);
    if (d->chipset >= 0x25) {
        wr(d, 0x400890, 0x00a8cfff), wr(d, 0x400610, 0x304b1fb6), wr(d, 0x400b80, 0x1cbd3883);
        wr(d, 0x400b84, 0x44000000), wr(d, 0x400098, 0x40000080), wr(d, 0x400b88, 0xff);
    } else {
        wr(d, 0x400880, 0x0008c7df), wr(d, 0x400094, 5), wr(d, 0x400b80, 0x45eae20e), wr(d, 0x400b84, 0x24000000);
        wr(d, 0x400098, 0x40), kelvin::rdi(d, 0x00e00038, 0x30), kelvin::rdi(d, 0x00e10038, 0x30);
    }
    wr(d, 0x4009a0, rd(d, kPfbUnk324)), kelvin::rdi(d, 0x00ea000c, rd(d, kPfbUnk324));
    wr(d, kGrCtxControl, 0x10000100), wr(d, kGrState, ~0u);
    wr(d, kGrSurface, rd(d, kGrSurface) & 0x0007ff00u), wr(d, kGrSurface, rd(d, kGrSurface) | 0x00020100u);
    const uint32_t vramsz = (d->bar1 ? d->bar1 : d->vram) - 1;
    wr(d, 0x4009a4, rd(d, kPfbCfg0)), wr(d, 0x4009a8, rd(d, kPfbCfg1));
    kelvin::rdi(d, 0x00ea0000, rd(d, kPfbCfg0)), kelvin::rdi(d, 0x00ea0004, rd(d, kPfbCfg1));
    wr(d, 0x400820, 0), wr(d, 0x400824, 0), wr(d, 0x400864, vramsz - 1), wr(d, 0x400868, vramsz - 1);
    wr(d, 0x400b20, 0), wr(d, 0x400b04, ~0u);
    wr(d, kGrClipMinX, 0), wr(d, kGrClipMinY, 0), wr(d, kGrClipMaxX, 0x7fff), wr(d, kGrClipMaxY, 0x7fff);
    const nv::TileRegs t = nv::tile_regs(d->chipset);
    for (uint32_t i = 0; i < t.regions; ++i)
        nv::tile_set_gr(d, t, i, rd(d, t.pfb + 16 * i), rd(d, t.pfb + 16 * i + 4), rd(d, t.pfb + 16 * i + 8), rd(d, t.pfb_zcomp + 4 * i));
}

// The 3D state of the channel as nouveau_vieux's nv20_hwctx_init sends it; objects for notifies, fences, queries
// and vertex buffers the driver has not stay unbound
void kelvin_channel(RivaDev* d) {
    if (d->chipset == 0x28) kelvin::init_point_mask(d);
    using namespace kelvin;
    const bool nv25 = d->chipset >= 0x25;
    const uint32_t vram = kHandle + kObjVram;
    const uint32_t dma[2] = {vram, vram};
    kn(d, kv::kDmaTex0, dma, 2), kn(d, kv::kDmaColor, dma, 2);
    const uint32_t zero2[2] = {};
    kn(d, kv::kRtHoriz, zero2, 2);
    k1(d, kv::kClipHoriz, 0xfffu << 16), k1(d, kv::kClipVert, 0xfffu << 16);
    for (uint32_t i = 1; i < kv::kClipWindows; ++i) k1(d, kv::kClipHoriz + 4 * i, 0), k1(d, kv::kClipVert + 4 * i, 0);
    k1(d, kv::kClipMode, 0);
    const uint32_t u17e0[3] = {0, 0, fbits(1.0f)};
    kn(d, kv::kUnk17e0, u17e0, 3);
    if (nv25) {
        k1(d, kv::kTexRcomp, kv::kRcompLequal | 0xdb0);
    } else {
        k1(d, kv::kUnk1e68, 0x4b800000), k1(d, kv::kTexRcomp, kv::kRcompLequal);
    }
    k1(d, kv::kUnk290, 0x10 << 16 | 1), k1(d, kv::kUnk9fc, 0), k1(d, kv::kUnk1d80, 1), k1(d, kv::kUnk9f8, 4);
    const uint32_t u17ec[3] = {0, fbits(1.0f), 0};
    kn(d, kv::kUnk17ec, u17ec, 3);
    if (nv25) k1(d, kv::kUnk1d88, 3), k1(d, kv::kDmaHierz, vram), k1(d, kv::kUnk1ac, vram);
    k1(d, kv::kUnk1e98, 0); // DMA_NOTIFY is unbound.
    const uint32_t flip[3] = {0, 1, 2};
    kn(d, kv::kFlipSetRead, flip, 3);
    if (nv25) k1(d, kv::kUnk1da4, 0);
    kn(d, kv::kRtHoriz, zero2, 2);
    k1(d, kv::kAlphaFuncEnable, 0);
    const uint32_t alpha[2] = {kv::kGlNever + 7, 0};
    kn(d, kv::kAlphaFunc, alpha, 2);
    for (uint32_t u = 0; u < kv::kUnits; ++u) k1(d, kv::tex_enable(u), 0);
    k1(d, kv::kTexShaderOp, 0), k1(d, kv::kTexShaderCull, 0);
    const uint32_t rc_in_a[4] = {0x30d410d0, 0, 0, 0}, rc_out[4] = {0x00000c00, 0, 0, 0}, rc_in_rgb[4] = {0x20c400c0, 0, 0, 0};
    const uint32_t rc_final[2] = {0x130e0300, 0x0c091c80}, rc_const[4] = {0x035125a0, 0, 0x40002000, 0};
    kn(d, kv::kRcInAlpha, rc_in_a, 4), kn(d, kv::kRcOutRgb, rc_out, 4), k1(d, kv::kRcEnable, 0x00011101);
    kn(d, kv::kRcFinal0, rc_final, 2), kn(d, kv::kRcOutAlpha, rc_out, 4), kn(d, kv::kRcInRgb, rc_in_rgb, 4);
    kn(d, kv::kRcColor0, zero2, 2), kn(d, kv::kRcConstColor0, rc_const, 4);
    k1(d, kv::kMultisample, 0xffff0000), k1(d, kv::kBlendEnable, 0), k1(d, kv::kDitherEnable, 0), k1(d, kv::kStencilEnable, 0);
    const uint32_t blend[4] = {1, 0, 0, kv::kBlendAdd};
    kn(d, kv::kBlendSrc, blend, 4);
    const uint32_t stencil[7] = {0xff, kv::kGlNever + 7, 0, 0xff, kv::kStencilKeep, kv::kStencilKeep, kv::kStencilKeep};
    kn(d, kv::kStencilMask, stencil, 7);
    const uint32_t logic[2] = {0, kv::kLogicCopy};
    kn(d, kv::kLogicOpEnable, logic, 2);
    k1(d, kv::kUnk17cc, 0);
    if (nv25) k1(d, kv::kUnk1d84, 1);
    k1(d, kv::kLightingEnable, 0), k1(d, kv::kLightModel, kv::kLightViewerNonlocal), k1(d, kv::kSeparateSpecular, 0);
    k1(d, kv::kLightTwoSide, 0), k1(d, kv::kEnabledLights, 0), k1(d, kv::kNormalizeEnable, 0);
    uint32_t ones[32];
    for (uint32_t& o : ones) o = ~0u;
    kn(d, kv::kPolyStipple, ones, 32);
    const uint32_t zero4[16] = {};
    kn(d, kv::kPolyOffsetPointEnable, zero4, 3);
    k1(d, kv::kDepthFunc, kv::kGlNever + 1), k1(d, kv::kDepthWrite, 0), k1(d, kv::kDepthTestEnable, 0);
    kn(d, kv::kPolyOffsetFactor, zero4, 2);
    k1(d, kv::kDepthClamp, 1);
    if (!nv25) k1(d, kv::kUnk1d84, 3);
    k1(d, kv::kPointSize, nv25 ? fbits(1.0f) : 8);
    if (nv25) k1(d, kv::kPointParamsEnable, 0), k1(d, kv::kUnka1c, 0x800);
    else kn(d, kv::kPointParamsEnable, zero4, 2);
    k1(d, kv::kLineWidth, 8), k1(d, kv::kLineSmoothEnable, 0);
    const uint32_t poly[2] = {kv::kPolyFill, kv::kPolyFill}, cull[2] = {kv::kCullBack, kv::kFrontCcw};
    kn(d, kv::kPolyModeFront, poly, 2), kn(d, kv::kCullFace, cull, 2);
    k1(d, kv::kPolySmoothEnable, 0), k1(d, kv::kCullEnable, 0), k1(d, kv::kShadeModel, kv::kShadeSmooth), k1(d, kv::kPolyStippleEnable, 0);
    kn(d, kv::kTexGenMode, zero4, 16);
    const uint32_t fog_k[3] = {fbits(1.5f), fbits(-0.090168f), 0}, fog[2] = {kv::kFogExp, kv::kFogCoordFog};
    kn(d, kv::kFogCoeff, fog_k, 3), kn(d, kv::kFogMode, fog, 2), kn(d, kv::kFogEnable, zero2, 2);
    k1(d, kv::kEngine, kv::kEngineFixed);
    for (uint32_t u = 0; u < kv::kUnits; ++u) k1(d, kv::kTexMatrixEnable + 4 * u, 0);
    uint32_t attr[4 * 15];
    const float first[12] = {1, 0, 0, 1, 0, 0, 1, 1, 1, 1, 1, 1};
    for (uint32_t i = 0; i < 4 * 15; ++i) attr[i] = fbits(i < 12 ? first[i] : i % 4 == 3 ? 1.0f : 0.0f);
    kn(d, kv::kVtxAttr4f + 16, attr, 4 * 15);
    k1(d, kv::kEdgeflagEnable, 1), k1(d, kv::kColorMask, 0x00010101), k1(d, kv::kClearValue, 0);
    const uint32_t range[2] = {0, fbits(16777216.0f)};
    kn(d, kv::kDepthRangeNear, range, 2);
    const uint32_t translate[4] = {0, 0, 0, fbits(16777215.0f)}, scale[4] = {0, 0, fbits(16777215.0f * 0.5f), fbits(65535.0f)};
    kn(d, kv::kViewportTranslate, translate, 4), kn(d, kv::kViewportScale, scale, 4);
    // the transform of the draws: window positions in, as nouveau_vieux's viewport translation has no w
    uint32_t identity[16];
    for (uint32_t i = 0; i < 16; ++i) identity[i] = fbits(i % 5 ? 0.0f : 1.0f);
    kn(d, kv::kProjection, identity, 16);
    kn(d, kv::kViewportTranslate, zero4, 4);
}

void kelvin_pipe(FbDev& b) {
    if (dev_of(&b)->chipset == 0x28) b.draw_object = kelvin::draw_object;
    b.pipe_caps = kelvin::kelvin_pipe_caps;
    b.pipe_clear = kelvin::kelvin_pipe_clear, b.draw_tris = kelvin::kelvin_draw_tris, b.fixed_exact = kelvin::kelvin_fixed_exact;
}

} // namespace fb::riva
