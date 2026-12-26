// NVIDIA GF100 and Kepler 3D state shared by nv-fermi and nv-kepler: formats, TIC, targets, fixed-function state,
// vertex fetch, stream output, constant uploads, 2D engine blits and query reports
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Method encodings follow Mesa src/gallium/drivers/nouveau/nvc0 (nvc0_state_validate.c, nvc0_state.c, nvc0_vbo.c,
// nvc0_tex.c, nvc0_surface.c) as summarized in docs/nv-fermi-3d.md; the Kepler class headers (cla097.h) keep these
// methods at the same offsets. Pb is nv::Pb of the driver's channel.

#pragma once

#include "drivers/nv-common/gf100_layout.h"
#include "drivers/nv-common/gpu.h"
#include "drivers/nv-common/img_fmt.h"
#include "drivers/nv-common/pushbuf.h"
#include "core/shader/ir.h"
#include "core/vec.h"

namespace fb::nv::gf100 {

using abi::PipeFmt;
using g80::fu;
using g80::tex_fmt;
using g80::TexFmt;

// Both drivers bind the 3D object on subchannel 0 and the 2D object on subchannel 3
inline constexpr uint32_t k3d = 0, k2d = 3;

constexpr uint32_t hi(uint64_t va) { return static_cast<uint32_t>(va >> 32) & 0xff; }
constexpr uint32_t lo(uint64_t va) { return static_cast<uint32_t>(va); }

// ABI comparison 0..7 (GL order) and stencil ops to the OGL method enums.
constexpr uint32_t nv_cmp(uint32_t f) { return 0x200 + (f > 7 ? 7 : f); }
constexpr uint32_t nv_stencil_op(uint32_t op) {
    constexpr uint32_t kOps[] = {0x1e00, 0x0000, 0x1e01, 0x1e02, 0x1e03, 0x150a, 0x8507, 0x8508};
    return op < 8 ? kOps[op] : kOps[0];
}

inline uint64_t gpu_va(const Gpu& d, uint64_t base, const P::Mem& m) { return base + d.scanout_vram + m.vram; }
inline bool in_fb(const Gpu& d, const P::Mem& m, uint64_t bytes) {
    return bytes && m.vram <= d.base.vram_bytes && bytes <= d.base.vram_bytes - m.vram;
}
inline bool overlaps(const P::Mem& a, const P::Mem& b) { return a.vram < b.vram + b.size && b.vram < a.vram + a.size; }

// Texel buffer elements (Mesa nvc0_screen max_texel_buffer_elements; TIC 4 WIDTH has 30 bits)
inline constexpr uint32_t kTexelBufferMax = 1u << 27;
inline constexpr uint32_t kMaxStride = 4095, kMaxOffset = 1u << 14;
inline constexpr uint32_t kInactiveAttr = 0x3a400040, kConstAttr = 0x38200040; // FLOAT 32 (x4 for VTX_ATTR_DEFINE) | CONST

// ---- formats ----

// VM alias whose PTE kind matches the block-linear layout of the format.
inline uint64_t bl_base(PipeFmt f) {
    switch (f) {
    case PipeFmt::kZ16Unorm: return kVmZ16Base;
    case PipeFmt::kZ24UnormS8Uint: return kVmZ24Base;
    case PipeFmt::kZ32Float: return kVmZ32FBase;
    case PipeFmt::kZ32FloatS8X24Uint: return kVmZ32S8Base;
    default: return kVmBlBase;
    }
}

// VERTEX_ATTRIB_FORMAT size and type bits; 0 = not fetchable.
inline uint32_t vtx_fmt(PipeFmt f) {
    uint32_t size, type;
    bool bgra;
    if (!g80::vtx_code(f, size, type, bgra)) return 0;
    return size << 21 | type << 27 | (bgra ? 0x80000000u : 0u);
}

// Texel buffer format: the texture table, R32_G32_B32 (GF100 and later, envytools g80_texture.xml) for RGB32
inline const TexFmt& buf_fmt(PipeFmt f) {
    using namespace g80;
    static constexpr TexFmt kNone{}, kRgb32F{0x02, kF, {2, 3, 4, kOneFloat}, 0, 0}, kRgb32Ui{0x02, kUi, {2, 3, 4, kOneInt}, 0, 0},
                            kRgb32Si{0x02, kSi, {2, 3, 4, kOneInt}, 0, 0};
    if (f == PipeFmt::kR32G32B32Float) return kRgb32F;
    if (f == PipeFmt::kR32G32B32Uint) return kRgb32Ui;
    if (f == PipeFmt::kR32G32B32Sint) return kRgb32Si;
    const P::FmtInfo& fi = P::fmt_info(f);
    return P::fmt_is_texture(f) && !fi.compressed && fi.kind != P::kDepth ? tex_fmt(f) : kNone;
}

// Colour target format (Mesa nv50_formats.c render targets: integer, snorm, sRGB, 16-bit normalized and more)
inline uint32_t rt_code(PipeFmt f) {
    const P::FmtInfo& fi = P::fmt_info(f);
    return f == PipeFmt::kNone || f >= PipeFmt::kCount || fi.compressed || fi.kind == P::kDepth ? 0u : g80::rt_fmt(f);
}

inline bool int_target(const P::Surface& s) { return s.valid() && P::fmt_is_integer(s.fmt); }

// Formats as the draws, textures and vertex fetch accept them: colour targets of g80::rt_fmt (integer ones without
// blending), texel buffers, multisampled targets
inline uint32_t fmt_caps(PipeFmt f) {
    uint32_t c = vtx_fmt(f) ? abi::kFmtCapVertex : 0u;
    if (f == PipeFmt::kNone || f >= PipeFmt::kCount) return c;
    if (buf_fmt(f).size) c |= abi::kFmtCapTexBuffer;
    if (!P::fmt_is_texture(f)) return c;
    const TexFmt& t = tex_fmt(f);
    const bool integer = P::fmt_is_integer(f);
    if (t.size && !integer) c |= abi::kFmtCapFilter | (P::fmt_texture_by_caps(f) ? abi::kFmtCapTexture : 0u);
    const bool zs = t.zeta != 0;
    const bool colour = rt_code(f) != 0;
    if (zs || colour) c |= abi::kFmtCapRender | abi::kFmtCapMultisample; // uncompressed kinds of any sample count
    if (colour && !integer) c |= abi::kFmtCapBlend;
    return c;
}

// Block-linear size of a texture in the driver layout, 0 when it has none
inline uint64_t tex_size(const P::Texture& t) {
    if (!P::fmt_is_texture(t.fmt) || !tex_fmt(t.fmt).size || !t.levels || t.levels > 15) return 0;
    if (t.samples > 1 && (!(fmt_caps(t.fmt) & abi::kFmtCapMultisample) || !ms_shape(t.samples).mode || t.levels != 1 ||
                          (t.target != abi::PipeTexTarget::k2DMS && t.target != abi::PipeTexTarget::k2DMSArray &&
                           t.target != abi::PipeTexTarget::k2D)))
        return 0;
    return align_up(tex_layout(t).size, 4096);
}

// ---- TIC (the GF100 TEXHEAD layout, also Kepler's cla097tex.h V1 header) ----

inline void make_tic(const Gpu& d, const P::Texture& t, uint32_t* w) {
    if (t.target == abi::PipeTexTarget::kBuffer) { // Mesa gf100_create_texture_view linear branch
        const uint64_t va = gpu_va(d, kVmBase, t.mem);
        w[0] = g80::tic_format(buf_fmt(t.fmt), t.swizzle);
        w[1] = lo(va);
        // 0x1000 | BORDER_SOURCE_COLOR | LAYOUT_PITCH | ONE_D_BUFFER, unnormalized; TIC 4 holds the texel count
        w[2] = 0x40059000u | hi(va) | g80::tic2_srgb(t.fmt);
        w[3] = 0, w[4] = t.width;
        w[5] = w[6] = w[7] = 0;
        return;
    }
    w[0] = g80::tic_format(t);
    const Layout ly = tex_layout(t);
    using T = abi::PipeTexTarget;
    // views start at their first layer (layer-major storage)
    const uint64_t va = gpu_va(d, bl_base(t.fmt), t.mem) + (ly.l3d ? 0 : uint64_t{t.first_layer} * ly.layer_stride);
    uint32_t type = 0x4000, depth_field = P::view_layers(t);
    switch (t.target) {
    case T::k1D: type = 0x0000; break;
    case T::k2D: case T::kRect: type = 0x4000; break;
    case T::k3D: type = 0x8000; break;
    case T::kCube: type = 0xc000, depth_field /= 6; break;
    case T::k1DArray: type = 0x10000; break;
    case T::k2DArray: type = 0x14000; break;
    case T::kCubeArray: type = 0x20000, depth_field /= 6; break;
    case T::k2DMS: type = 0x4000; break;
    case T::k2DMSArray: type = 0x14000; break;
    case T::kBuffer: break; // above
    }
    w[1] = lo(va);
    w[2] = 0x00001000 | 0x40000000 | (t.target == T::kRect ? 0u : 0x80000000u) | hi(va) | type |
           (ly.tile0 & 0x0f0) << 18 | (ly.tile0 & 0xf00) << 17 | g80::tic2_srgb(t.fmt);
    w[3] = 0x00300000;
    w[4] = 0x80000000 | t.width;
    w[5] = (t.height & 0xffff) | (depth_field & 0xfff) << 16 | (t.levels - 1) << 28;
    w[6] = 0x03000000;
    // MULTISAMPLE_COUNT: the sizes stay in pixels, TLD takes the sample (envytools g80_texture.xml)
    w[7] = (t.max_level & 0xf) << 4 | (t.base_level & 0xf) | ms_shape(t.samples).mode << 12;
}

// Buffer textures the TIC can describe: format, size and 16-byte alignment
inline bool buf_tex_ok(const Gpu& d, const P::Texture& t) {
    return buf_fmt(t.fmt).size && t.width && t.width <= kTexelBufferMax && uint64_t{t.width} * P::fmt_info(t.fmt).bytes <= t.mem.size &&
           in_fb(d, t.mem, t.mem.size) && !(gpu_va(d, kVmBase, t.mem) & 15);
}

// ---- framebuffer ----

struct Fb {
    uint32_t w = 0, h = 0;
    bool any_linear = false;
    uint32_t samples = 0; // of the targets, 0 none bound
};

// Level extent and address of a render surface; linear surfaces carry their own pitch.
inline bool surf_level(const P::Surface& s, Level& lv, Layout& ly) {
    if (s.pitch) {
        lv = {};
        lv.width = s.width, lv.height = s.height, lv.pitch = s.pitch;
        return uint64_t{s.pitch} * s.height <= s.mem.size;
    }
    if (s.level >= s.levels) return false;
    const MsShape m = ms_shape(s.samples); // multisampled: the extent in samples
    ly = tex_layout(s.fmt, s.target, s.tex_width << m.sx, s.tex_height << m.sy, s.depth, s.levels, s.level, &lv);
    const uint32_t slices = ly.l3d ? lv.depth : ly.layers;
    return s.layer < slices && ly.size <= s.mem.size;
}

// Targets render in the sample count they agree on: RT and ZETA sizes count samples, MULTISAMPLE_MODE the pattern
inline bool fb_samples(Gpu& d, Fb& fb, const P::Surface& s) {
    const uint32_t n = s.samples ? s.samples : 1;
    if (n > 1 && (s.pitch || !ms_shape(n).mode)) return no(d, "multisampled target layout or count", n);
    if (fb.samples && fb.samples != n) return no(d, "targets of different sample counts");
    fb.samples = n;
    return true;
}

template <class Pb> bool emit_color(Gpu& d, Pb& pb, uint32_t i, const P::Surface& s, Fb& fb) {
    if (!s.valid()) { // unbound target: format 0 discards its colour
        pb.sq(k3d, 0x0800 + i * 0x40, 0, 0, 64, 0, 0, 0, 1, 0, 0);
        return true;
    }
    const uint32_t rt = rt_code(s.fmt);
    Level lv;
    Layout ly;
    if (!rt) return no(d, "colour target format", ev(s.fmt));
    if (!surf_level(s, lv, ly)) return no(d, "colour target level or size");
    if (!fb_samples(d, fb, s)) return false;
    if (s.pitch) {
        const uint64_t va = gpu_va(d, kVmBase, s.mem);
        pb.sq(k3d, 0x0800 + i * 0x40, hi(va), lo(va), s.pitch, s.height, rt, 0x1000, 1, 0, 0);
        fb.any_linear = true;
    } else {
        const uint64_t va = gpu_va(d, kVmBlBase, s.mem) + lv.off;
        pb.sq(k3d, 0x0800 + i * 0x40, hi(va), lo(va), lv.width, lv.height, rt, (ly.l3d ? 1u << 16 : 0u) | lv.tile,
              s.layer + 1, static_cast<uint32_t>(ly.layer_stride >> 2), s.layer);
    }
    const MsShape m = ms_shape(s.samples);
    fb.w = fb.w < lv.width >> m.sx ? fb.w : lv.width >> m.sx;
    fb.h = fb.h < lv.height >> m.sy ? fb.h : lv.height >> m.sy;
    return true;
}

// Colour targets, zeta, window size, RT_CONTROL and MULTISAMPLE_MODE; Pb needs kFbWords
inline constexpr uint32_t kFbWords = 8 * 11 + 28;
template <class Pb> bool emit_fb(Gpu& d, Pb& pb, const P::State& st, Fb& fb) {
    fb = {0xffffffffu, 0xffffffffu, false};
    pb.imm(k3d, 0x15b8, 1); // FRAMEBUFFER_SRGB: sRGB targets encode
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (!emit_color(d, pb, i, st.color[i], fb)) return false;
    if (st.zs.valid()) {
        const P::Surface& z = st.zs;
        Level lv;
        Layout ly;
        if (fb.any_linear || z.pitch) return no(d, "linear colour or depth target with a depth target");
        if (!tex_fmt(z.fmt).zeta) return no(d, "depth target format", ev(z.fmt));
        if (!surf_level(z, lv, ly)) return no(d, "depth target level or size");
        if (!fb_samples(d, fb, z)) return false;
        const uint64_t va = gpu_va(d, bl_base(z.fmt), z.mem) + lv.off;
        const bool two_d = z.target == abi::PipeTexTarget::k2D || z.target == abi::PipeTexTarget::kRect;
        pb.sq(k3d, 0x0fe0, hi(va), lo(va), tex_fmt(z.fmt).zeta, lv.tile, static_cast<uint32_t>(ly.layer_stride >> 2));
        pb.imm(k3d, 0x1538, 1);
        pb.sq(k3d, 0x1228, lv.width, lv.height, (two_d ? 1u << 16 : 0u) | (z.layer + 1));
        pb.sq(k3d, 0x179c, z.layer);
        const MsShape m = ms_shape(fb.samples);
        fb.w = fb.w < lv.width >> m.sx ? fb.w : lv.width >> m.sx;
        fb.h = fb.h < lv.height >> m.sy ? fb.h : lv.height >> m.sy;
    } else {
        pb.imm(k3d, 0x1538, 0);
    }
    uint32_t count = st.ncolor;
    if (!st.ncolor && !st.zs.valid()) {
        pb.sq(k3d, 0x0800, 0, 0, 64, 0, 0, 0, 1, 0, 0); // null RT keeps an attachment-less pass rasterizing
        fb.w = fb.h = 16384;
        count = 1;
    }
    if (fb.w > 16384) fb.w = fb.h = 16384;
    pb.sq(k3d, 0x0ff4, fb.w << 16, fb.h << 16);
    pb.sq(k3d, 0x121c, 076543210u << 4 | count);
    pb.imm(k3d, 0x15d0, ms_shape(fb.samples).mode);
    return true;
}

// ---- fixed-function state ----

inline int32_t round_i(float f) { return static_cast<int32_t>(f >= 0 ? f + 0.5f : f - 0.5f); }
inline float fabs_(float f) { return f < 0 ? -f : f; }

template <class Pb> void emit_viewport(Pb& pb, const P::State& st) {
    const P::Viewport& v = st.vp;
    const bool halfz = st.rs.flags & abi::kPipeRsClipHalfZ;
    const float sx = v.w * 0.5f, sy = v.h * 0.5f, tx = v.x + sx, ty = v.y + sy;
    const float sz = halfz ? v.zfar - v.znear : (v.zfar - v.znear) * 0.5f;
    const float tz = halfz ? v.znear : (v.zfar + v.znear) * 0.5f;
    pb.sq(k3d, 0x0a00, fu(sx), fu(sy), fu(sz), fu(tx), fu(ty), fu(tz));
    auto clamp16 = [](int32_t x) { return static_cast<uint32_t>(x < 0 ? 0 : x > 0xffff ? 0xffff : x); };
    const float x0 = tx - fabs_(sx), y0 = ty - fabs_(sy);
    const uint32_t x = clamp16(round_i(x0 > 0 ? x0 : 0)), y = clamp16(round_i(y0 > 0 ? y0 : 0));
    const uint32_t w = clamp16(round_i(tx + fabs_(sx)) - static_cast<int32_t>(x));
    const uint32_t h = clamp16(round_i(ty + fabs_(sy)) - static_cast<int32_t>(y));
    pb.sq(k3d, 0x0c00, w << 16 | x, h << 16 | y);
    const float zmin = v.znear < v.zfar ? v.znear : v.zfar, zmax = v.znear < v.zfar ? v.zfar : v.znear;
    pb.sq(k3d, 0x0c08, fu(zmin), fu(zmax));
    if (st.scissor_en) {
        const P::Rect& r = st.scissor;
        const uint32_t x1 = r.x + r.w > 0xffff ? 0xffff : r.x + r.w, y1 = r.y + r.h > 0xffff ? 0xffff : r.y + r.h;
        const uint32_t x0s = r.x > 0xffff ? 0xffff : r.x, y0s = r.y > 0xffff ? 0xffff : r.y;
        pb.sq(k3d, 0x0e04, x1 << 16 | x0s, y1 << 16 | y0s);
    } else {
        pb.sq(k3d, 0x0e04, 0xffff0000, 0xffff0000);
    }
}

// MULTISAMPLE_ENABLE, MSAA_MASK and MULTISAMPLE_CTRL (gf100_3d.xml); alpha to coverage and alpha to one also apply
// to single-sampled targets (pipe contract, as nv-tesla)
template <class Pb> void emit_ms(Pb& pb, const P::State& st, uint32_t samples) {
    const bool ms = samples > 1, alpha = st.ms.alpha_to_coverage || st.ms.alpha_to_one;
    const uint32_t m = st.ms.mask & 0xffffu;
    pb.imm(k3d, 0x1534, (ms && (st.rs.flags & abi::kPipeRsMultisample)) || (!ms && alpha) ? 1 : 0);
    pb.sq(k3d, 0x0fbc, m, m, m, m);
    pb.imm(k3d, 0x153c, (st.ms.alpha_to_coverage ? 1u : 0u) | (st.ms.alpha_to_one ? 0x10u : 0u));
}

template <class Pb> void emit_raster(Pb& pb, const P::Raster& rs) {
    const uint32_t f = rs.flags;
    pb.imm(k3d, 0x1684, (f & abi::kPipeRsFlatFirst) ? 0 : 1);
    pb.imm(k3d, 0x1688, 0);
    pb.imm(k3d, 0x2600, 0);
    pb.sq(k3d, 0x13a8, (f & abi::kPipeRsClampFragColor) ? 0x11111111u : 0u); // FRAG_COLOR_CLAMP_EN (nvc0_state.c)
    pb.imm(k3d, 0x037c, (f & abi::kPipeRsDiscard) ? 0 : 1); // RASTERIZE_ENABLE
    const bool smooth = f & abi::kPipeRsLineSmooth;
    pb.imm(k3d, 0x1570, smooth ? 1 : 0);
    pb.sq(k3d, smooth ? 0x13b0 : 0x13b4, fu(rs.line_width));
    pb.imm(k3d, 0x166c, 0);
    const bool prog_ps = f & abi::kPipeRsProgPointSize;
    pb.imm(k3d, 0x1910, prog_ps ? 1 : 0);
    if (!prog_ps) pb.sq(k3d, 0x1518, fu(rs.point_size));
    pb.sq(k3d, 0x1604, 0x4); // origin upper left; the shader flips PointCoord via driver constants
    pb.imm(k3d, 0x1520, (f & abi::kPipeRsPointSprite) ? 1 : 0);
    pb.imm(k3d, 0x1658, 0);
    auto poly = [](abi::PipePolyMode m) {
        return m == abi::PipePolyMode::kPoint ? 0x1b00u : m == abi::PipePolyMode::kLine ? 0x1b01u : 0x1b02u;
    };
    const uint32_t pf = poly(rs.poly_front), pbk = poly(rs.poly_back);
    pb.sq(k3d, 0x0dac, pf);
    pb.sq(k3d, 0x0db0, pbk);
    pb.sq(k3d, 0x02ec, (pf == 0x1b01 || pbk == 0x1b01) ? 0x200 : 0x60); // what Mesa's polygon-mode macro writes
    pb.imm(k3d, 0x0db4, 0);
    constexpr uint32_t kCull[] = {0x0405, 0x0404, 0x0405, 0x0408};
    const uint32_t cull = static_cast<uint32_t>(rs.cull);
    pb.sq(k3d, 0x1918, cull ? 1 : 0, (f & abi::kPipeRsFrontCcw) ? 0x0901 : 0x0900, kCull[cull < 4 ? cull : 0]);
    pb.imm(k3d, 0x168c, 0);
    const uint32_t opt = (f & abi::kPipeRsOffsetPoint) ? 1 : 0, oln = (f & abi::kPipeRsOffsetLine) ? 1 : 0,
                   ofl = (f & abi::kPipeRsOffsetFill) ? 1 : 0;
    pb.sq(k3d, 0x0dc0, opt, oln, ofl);
    if (opt | oln | ofl) {
        pb.sq(k3d, 0x156c, fu(rs.offset_factor));
        pb.sq(k3d, 0x15bc, fu(rs.offset_units * 2.0f));
        pb.sq(k3d, 0x187c, fu(rs.offset_clamp));
    }
    pb.sq(k3d, 0x193c, (f & abi::kPipeRsDepthClamp) ? 0x2u | 0x8u | 0x10u | 0x2000u : 0x2u);
    pb.imm(k3d, 0x0d7c, (f & abi::kPipeRsClipHalfZ) ? 1 : 0);
    pb.imm(k3d, 0x1924, 0);
    pb.sq(k3d, 0x1940, 0);
}

// Factors of a second colour the program does not deliver are undefined in the APIs: no blending. Integer targets
// do not blend either (the APIs' rule; Mesa's state tracker clears their enables, nvc0 does not)
inline bool dual_missing(const P::State& st, uint32_t i, bool fs_dual) { return st.blend[i].dual_source() && (i || !st.fs || !fs_dual); }

// fs_dual: the fragment program delivers the second colour of dual source blending
template <class Pb> void emit_blend(Pb& pb, const P::State& st, bool fs_dual) {
    using g80::blend_eq;
    using g80::blend_fac;
    using g80::color_mask;
    const uint32_t n = st.ncolor ? st.ncolor : 1;
    bool same = true;
    for (uint32_t i = 1; i < n; ++i)
        same = same && __builtin_memcmp(&st.blend[i], &st.blend[0], sizeof(P::Blend)) == 0;
    // dual source blending only reaches target 0
    same = same && (n == 1 || !st.blend[0].dual_source());
    // LOGIC_OP_ENABLE, LOGIC_OP (GL enum) replace blending (Mesa nvc0_blend_state_create)
    const bool logic = st.blend[0].logic;
    pb.sq(k3d, 0x19c4, logic ? 1 : 0, 0x1500u + static_cast<uint32_t>(st.blend[0].logic_op));
    pb.imm(k3d, 0x12e4, same ? 0 : 1);
    if (same) {
        const P::Blend& b = st.blend[0];
        const bool on = b.enable && !logic && !dual_missing(st, 0, fs_dual);
        for (uint32_t i = 0; i < P::kMaxTargets; ++i) pb.sq(k3d, 0x1360 + i * 4, on && !int_target(st.color[i]) ? 1 : 0);
        if (b.enable) {
            pb.sq(k3d, 0x1340, blend_eq(b.eq_rgb), blend_fac(b.src_rgb, false), blend_fac(b.dst_rgb, false),
                  blend_eq(b.eq_a), blend_fac(b.src_a, true));
            pb.sq(k3d, 0x1358, blend_fac(b.dst_a, true));
        }
        pb.imm(k3d, 0x0f90, 1);
        pb.sq(k3d, 0x1a00, color_mask(b.color_mask));
    } else {
        pb.imm(k3d, 0x0f90, 0);
        for (uint32_t i = 0; i < n; ++i) {
            const P::Blend& b = st.blend[i];
            pb.sq(k3d, 0x1360 + i * 4, b.enable && !logic && !dual_missing(st, i, fs_dual) && !int_target(st.color[i]) ? 1 : 0);
            pb.sq(k3d, 0x1e00 + i * 0x20, 1, blend_eq(b.eq_rgb), blend_fac(b.src_rgb, false),
                  blend_fac(b.dst_rgb, false), blend_eq(b.eq_a), blend_fac(b.src_a, true), blend_fac(b.dst_a, true));
            pb.sq(k3d, 0x1a00 + i * 4, color_mask(b.color_mask));
        }
    }
    pb.sq(k3d, 0x131c, fu(st.blend_color[0]), fu(st.blend_color[1]), fu(st.blend_color[2]), fu(st.blend_color[3]));
}

// GL and Vulkan: without a depth (stencil) buffer the test passes and nothing is written.
template <class Pb> void emit_ds(Pb& pb, const P::State& st) {
    const P::DepthStencil& ds = st.ds;
    const bool has_z = st.zs.valid(), has_s = has_z && P::fmt_has_stencil(st.zs.fmt);
    const bool zt = has_z && ds.depth_test;
    pb.imm(k3d, 0x12cc, zt ? 1 : 0);
    pb.imm(k3d, 0x12e8, zt && ds.depth_write ? 1 : 0);
    pb.sq(k3d, 0x130c, nv_cmp(static_cast<uint32_t>(ds.depth_func)));
    // DEPTH_BOUNDS_EN and DEPTH_BOUNDS(0..1) (nvc0_3d.xml.h, Mesa nvc0_zsa_state_create)
    pb.imm(k3d, 0x19bc, has_z && ds.bounds ? 1 : 0);
    if (has_z && ds.bounds) pb.sq(k3d, 0x0f9c, fu(ds.zmin), fu(ds.zmax));
    pb.imm(k3d, 0x12ec, 0);
    if (has_s && ds.stencil) {
        const P::Stencil &f = ds.front, &b = ds.back;
        auto op = [](abi::PipeStencilOp o) { return nv_stencil_op(static_cast<uint32_t>(o)); };
        pb.sq(k3d, 0x1380, 1, op(f.fail), op(f.zfail), op(f.zpass), nv_cmp(static_cast<uint32_t>(f.func)));
        pb.sq(k3d, 0x1394, f.ref, f.mask, f.writemask);
        pb.sq(k3d, 0x1594, 1, op(b.fail), op(b.zfail), op(b.zpass), nv_cmp(static_cast<uint32_t>(b.func)));
        pb.sq(k3d, 0x0f54, b.ref, b.writemask, b.mask);
    } else {
        pb.imm(k3d, 0x1380, 0);
        pb.imm(k3d, 0x1594, 0);
    }
}

inline void aux_words(const P::State& st, const Fb& fb, uint32_t* w) { g80::aux_words(st.rs.flags, st.rs.coord_row, fb.w, fb.h, w); }

// ---- constants ----

// CB_POS/CB_DATA upload into the selected buffer on subchannel subc: ordered with draws, no fence needed
// (nvc0_cb_bo_push). Ctx is what the driver's nv::Pb writes through.
template <class Ctx> void cb_data(Ctx& r, uint32_t subc, uint64_t va, uint32_t size, uint32_t off, const uint32_t* w, uint32_t n) {
    while (n) {
        const uint32_t k = n < 2046 ? n : 2046;
        Pb<Ctx> pb(r, 6 + k);
        if (!pb.ok()) return;
        pb.sq(subc, 0x2380, size, hi(va), lo(va));
        pb.one_inc(subc, 0x238c, 1 + k);
        pb.word(off);
        for (uint32_t i = 0; i < k; ++i) pb.word(w[i]);
        w += k, off += k * 4, n -= k;
    }
}

// User constants of a CPU-side buffer kept in shadow sh; words that differ (all with fresh) go out through
// upload(first word, words). size: the bound size, a multiple of 256 up to max bytes.
template <class Upload>
bool cb_shadow_update(Gpu& d, const P::CBuf& cb, uint32_t max, gpu::Vec<uint32_t>& sh, bool force, uint32_t& size, Upload&& upload) {
    if (!cb.cpu || !cb.bytes) return no(d, "constant buffer source");
    const uint32_t words = (cb.bytes < max ? cb.bytes : max) / 4;
    size = static_cast<uint32_t>(align_up(words * 4ull, 256));
    const bool fresh = sh.size() != words || force;
    if (fresh && !sh.resize(words)) return no(d, "out of memory");
    uint32_t first = words, last = 0;
    for (uint32_t i = 0; i < words; ++i) {
        uint32_t v;
        __builtin_memcpy(&v, cb.cpu + i * 4, 4);
        v = abi::le32_to_cpu(v);
        if (fresh || sh[i] != v) {
            if (first == words) first = i;
            last = i;
            sh[i] = v;
        }
    }
    if (first < words) upload(first, last - first + 1);
    return true;
}

// A buffer object as constant buffer: 256-byte aligned start keeps the rounded size inside the 4 KiB BO
inline bool cb_bo(Gpu& d, const P::CBuf& cb, uint32_t max, uint64_t& va, uint32_t& size) {
    if ((cb.mem.vram & 0xff) || !cb.bytes) return no(d, "constant buffer alignment or size");
    va = gpu_va(d, kVmBase, cb.mem);
    size = static_cast<uint32_t>(align_up(cb.bytes < max ? cb.bytes : max, 256));
    return true;
}

// ---- storage buffers and images (Sm20 contract tables at buf_info and img_info of c[0]) ----

inline uint64_t img_va(const Gpu& d, const P::Image& im) {
    return gpu_va(d, im.tex.target == abi::PipeTexTarget::kBuffer ? kVmBase : kVmBlBase, im.tex.mem);
}

// c[0] words a program reads: the driver words and the buffer table, then the info of its images
inline uint32_t storage_aux_words(uint32_t nimg, uint32_t buf_info, uint32_t img_info) {
    return (nimg ? img_info + nvf::kSm20ImgInfoStride * nimg : buf_info + 16 * nvf::kSm20MaxBufs) / 4;
}

inline bool storage_aux(Gpu& d, uint32_t sbuf_mask, const P::Mem* sbuf, uint32_t nsbuf, const ImgSlot* img, uint32_t nimg,
                        uint32_t buf_info, uint32_t img_info, uint32_t* aux) {
    if (sbuf_mask >> (nsbuf < nvf::kSm20MaxBufs ? nsbuf : nvf::kSm20MaxBufs)) return no(d, "storage buffer binding");
    for (uint32_t b = 0; b < nvf::kSm20MaxBufs; ++b) { // unbound ones have 0 bytes, so every access is dropped
        uint32_t* w = aux + (buf_info + 16 * b) / 4;
        w[0] = w[1] = w[2] = w[3] = 0;
        if (!(sbuf_mask >> b & 1) || !sbuf[b].size) continue;
        const P::Mem& m = sbuf[b];
        if (!in_fb(d, m, m.size)) return no(d, "storage buffer outside VRAM", b);
        const uint64_t va = gpu_va(d, kVmBase, m);
        w[0] = lo(va), w[1] = static_cast<uint32_t>(va >> 32);
        w[2] = static_cast<uint32_t>((m.size > 0xffffffffu ? 0xffffffffu : m.size) & ~3ull);
    }
    for (uint32_t k = 0; k < nimg; ++k)
        __builtin_memcpy(aux + (img_info + nvf::kSm20ImgInfoStride * k) / 4, img[k].info, nvf::kSm20ImgInfoStride);
    return true;
}

// Slots of the bound levels and the program variant for their formats (variant(shell, key of 32 units)); the surface
// slot path cannot store formats without an rt format, the global path converts every format itself
template <class Prog, class Variant>
const Prog* image_program(Gpu& d, const Prog* p, const gpu::shader::Module& ir, const P::Image* bound, uint32_t units, bool global,
                          ImgSlot* img, uint32_t& nimg, Variant&& variant) {
    nimg = 0;
    if (!p->img_shell) return p;
    nvf::Sm20Image key[32];
    for (const gpu::shader::Image& im : ir.images) {
        if (im.unit >= units) return no(d, "image unit", im.unit), nullptr;
        const P::Image& b = bound[im.unit];
        if (!b.bound()) continue;
        ImgSlot s;
        if (!in_fb(d, b.tex.mem, b.tex.mem.size) || !img_slot(b, img_va(d, b), s)) return no(d, "storage image", im.unit), nullptr;
        if (im.writes && s.raw && !global) return no(d, "storage image format without stores", ev(b.tex.fmt)), nullptr;
        key[im.unit] = s.key;
    }
    p = variant(*const_cast<Prog*>(p), key);
    if (!p) return no(d, "shader for the bound images"), nullptr;
    for (uint32_t u = 0; u < 32; ++u) {
        if (!(p->img_units >> u & 1)) continue;
        if (key[u].fmt.bits[0]) img_slot(bound[u], img_va(d, bound[u]), img[nimg]);
        else img[nimg].words[4] = 0x14000; // unbound, as Mesa nvc0_validate_suf
        ++nimg;
    }
    return p;
}

// ---- vertex input ----

// Attribute formats and vertex streams of the locations in input_mask (the vertex program's); Pb needs kVertexWords
inline constexpr uint32_t kVertexWords = 16 * 6 + 1 + P::kMaxAttribs + 32 * 9;
template <class Pb> bool emit_vertex(Gpu& d, Pb& pb, const P::State& st, uint32_t input_mask) {
    uint32_t fmt[P::kMaxAttribs];
    uint32_t used_vb = 0, extra = 0; // extra: locations fetched through array 16 + location (offset >= 16 KiB)
    for (uint32_t loc = 0; loc < P::kMaxAttribs; ++loc) {
        fmt[loc] = kInactiveAttr;
        if (!(input_mask & (1u << loc))) continue;
        const P::Attrib* at = nullptr;
        for (uint32_t i = 0; i < st.nattrib; ++i)
            if (st.attrib[i].location == loc) at = &st.attrib[i];
        if (!at || at->slot >= P::kMaxVertexBuffers || !st.vb[at->slot].mem.size) {
            fmt[loc] = kConstAttr;
            pb.sq(k3d, 0x114c, 0x74400 | loc, st.attrib_value[loc][0], st.attrib_value[loc][1],
                  st.attrib_value[loc][2], st.attrib_value[loc][3]);
            continue;
        }
        const uint32_t vf = vtx_fmt(at->fmt);
        if (!vf) return no(d, "vertex attribute format", ev(at->fmt));
        if (st.vb[at->slot].stride > kMaxStride) return no(d, "vertex buffer stride", st.vb[at->slot].stride);
        if (at->offset < kMaxOffset) {
            fmt[loc] = vf | at->offset << 7 | at->slot;
            used_vb |= 1u << at->slot;
        } else {
            fmt[loc] = vf | (16 + loc);
            extra |= 1u << loc;
        }
    }
    pb.hdr(kPbIncr, k3d, 0x1160, P::kMaxAttribs);
    for (uint32_t v : fmt) pb.word(v);
    for (uint32_t i = 0; i < 32; ++i) {
        const bool from_vb = i < 16 && (used_vb & (1u << i));
        const bool ext = i >= 16 && (extra & (1u << (i - 16)));
        if (!from_vb && !ext) {
            pb.sq(k3d, 0x1c00 + i * 0x10, 0);
            continue;
        }
        const P::Attrib* at = nullptr;
        if (ext)
            for (uint32_t k = 0; k < st.nattrib; ++k)
                if (st.attrib[k].location == i - 16) at = &st.attrib[k];
        const P::VertexBuffer& vb = st.vb[ext ? at->slot : i];
        uint64_t va = gpu_va(d, kVmBase, vb.mem);
        const uint64_t end = va + vb.mem.size - 1;
        if (ext) {
            if (at->offset >= vb.mem.size) return false;
            va += at->offset;
        }
        pb.sq(k3d, 0x1c00 + i * 0x10, 0x1000 | vb.stride, hi(va), lo(va), vb.divisor);
        pb.sq(k3d, 0x1f00 + i * 8, hi(end), lo(end));
        pb.sq(k3d, 0x1880 + i * 4, vb.divisor ? 1 : 0);
    }
    return true;
}

// ---- stream output (transform feedback, envytools gf100_3d.xml TFB) ----

inline constexpr uint32_t kSoComps = 128; // TFB_VARYING_LOCS: 32 words of one byte per component
inline constexpr uint32_t kQueryGetSoOffset = 0x0d005002u; // write position of TFB buffer << 5 (the "TFB query 0xd" of envytools)

struct SoSetup {
    uint32_t n = 0;
    struct Buf {
        uint64_t va = 0;
        uint32_t size = 0, offset = 0, stride = 0, count = 0;
        uint8_t loc[kSoComps];
    } buf[abi::kPipeMaxStreamBuffers];
};

// Output word (sm20_attr_addr / 4) per captured component of buffer b; 0xff skips one (memory stays), also for
// outputs the program does not write (out_words: Sm20Program::out_words of the vertex program)
inline bool so_locs(const P::StreamOut& so, const uint32_t* out_words, uint32_t b, SoSetup::Buf& sb) {
    __builtin_memset(sb.loc, 0xff, sizeof(sb.loc));
    sb.count = 0;
    for (uint32_t i = 0; i < so.ndecl; ++i) {
        const P::StreamDecl& sd = so.decl[i];
        if (sd.buffer != b) continue;
        const uint32_t a = nvf::sm20_attr_addr(gpu::shader::Stage::kVertex, true, sd.sem, sd.index);
        if (a == ~0u || sd.offset % 4 || sd.first + sd.count > 4 || sd.stream) return false;
        for (uint32_t k = 0; k < sd.count; ++k) {
            const uint32_t at = sd.offset / 4 + k, w = a / 4 + sd.first + k;
            if (at >= kSoComps) return false;
            if (out_words[w / 32] >> (w % 32) & 1) sb.loc[at] = static_cast<uint8_t>(w);
            sb.count = at + 1 > sb.count ? at + 1 : sb.count;
        }
    }
    return true;
}

// Buffer b of a draw that records, starting at offset 0 (so_prepare of the drivers adds appending)
inline bool so_buffer(Gpu& d, const P::StreamOut& so, const uint32_t* out_words, uint32_t b, SoSetup::Buf& sb) {
    const P::StreamBuffer& pb = so.buf[b];
    if (!pb.mem.size || !in_fb(d, pb.mem, pb.mem.size) || (gpu_va(d, kVmBase, pb.mem) & 3) || pb.stride % 4 || pb.stride > 2048 ||
        pb.stream || !so_locs(so, out_words, b, sb))
        return no(d, "stream output buffer or declarations", b);
    sb.va = gpu_va(d, kVmBase, pb.mem), sb.stride = pb.stride;
    sb.size = pb.mem.size < 0x7ffffffcu ? static_cast<uint32_t>(pb.mem.size) & ~3u : 0x7ffffffcu;
    sb.offset = 0;
    return true;
}

inline constexpr uint32_t kSoWords = abi::kPipeMaxStreamBuffers * (4 + 1 + kSoComps / 4 + 6) + 1;
template <class Pb> void emit_so(Pb& pb, const SoSetup& s) {
    for (uint32_t b = 0; b < abi::kPipeMaxStreamBuffers; ++b) {
        if (b >= s.n) {
            pb.sq(k3d, 0x0380 + b * 0x20, 0);
            pb.sq(k3d, 0x0704 + b * 0x10, 0);
            continue;
        }
        const SoSetup::Buf& sb = s.buf[b];
        pb.sq(k3d, 0x0700 + b * 0x10, 0, sb.count, sb.stride); // TFB_STREAM, TFB_VARYING_COUNT, TFB_BUFFER_STRIDE
        const uint32_t words = (sb.count + 3) / 4;
        if (words) {
            pb.hdr(kPbIncr, k3d, 0x2800 + b * 0x80, words);
            for (uint32_t i = 0; i < words; ++i)
                pb.word(uint32_t{sb.loc[4 * i]} | uint32_t{sb.loc[4 * i + 1]} << 8 | uint32_t{sb.loc[4 * i + 2]} << 16 |
                        uint32_t{sb.loc[4 * i + 3]} << 24);
        }
        pb.sq(k3d, 0x0380 + b * 0x20, 1, hi(sb.va), lo(sb.va), sb.size, sb.offset);
    }
    pb.imm(k3d, 0x0744, 1); // TFB_ENABLE
}

// ---- clears ----

// CLEAR_COLOR words of a target: floats, or integers clamped to the target's components (as gpu::sw)
inline void clear_words(const P::Surface& s, const P::Clear& cl, uint32_t* w) {
    if (!int_target(s)) {
        for (uint32_t k = 0; k < 4; ++k) w[k] = fu(cl.color[k]);
        return;
    }
    const ImgFmt f = img_fmt(s.fmt);
    for (uint32_t k = 0; k < 4; ++k) {
        const uint32_t b = f.bits[k] ? f.bits[k] : 32, v = cl.color_bits[k];
        if (f.kind == kImgSint) {
            const int64_t lo_ = -(int64_t{1} << (b - 1)), hi_ = (int64_t{1} << (b - 1)) - 1, x = static_cast<int32_t>(v);
            w[k] = static_cast<uint32_t>(static_cast<int32_t>(x < lo_ ? lo_ : x > hi_ ? hi_ : x));
        } else {
            const uint64_t hi_ = (uint64_t{1} << b) - 1;
            w[k] = static_cast<uint32_t>(v > hi_ ? hi_ : v);
        }
    }
}

// Window, clear values and CLEAR_BUFFERS of a pipe clear after emit_fb; Pb needs kClearWords
inline constexpr uint32_t kClearWords = 32 + 17 * P::kMaxTargets;
template <class Pb> void emit_clear(Pb& pb, const P::State& st, const P::Clear& cl, const Fb& fb) {
    const bool masks = !(cl.mask & abi::kPipeClearNoMasks);
    uint32_t x0 = 0, y0 = 0, x1 = fb.w, y1 = fb.h;
    if (st.scissor_en) {
        const P::Rect& r = st.scissor;
        x0 = r.x < x1 ? r.x : x1, y0 = r.y < y1 ? r.y : y1;
        x1 = uint64_t{r.x} + r.w < x1 ? r.x + r.w : x1, y1 = uint64_t{r.y} + r.h < y1 ? r.y + r.h : y1;
    }
    if (x1 <= x0 || y1 <= y0) return;
    pb.sq(k3d, 0x0ff4, (x1 - x0) << 16 | x0, (y1 - y0) << 16 | y0);
    uint32_t zs_mode = 0;
    if (st.zs.valid()) {
        if ((cl.mask & abi::kPipeClearDepth) && (!masks || st.ds.depth_write)) {
            pb.sq(k3d, 0x0d90, fu(cl.depth < 0.0f ? 0.0f : cl.depth > 1.0f ? 1.0f : cl.depth));
            zs_mode |= 1;
        }
        const uint8_t wm = masks ? st.ds.front.writemask : 0xff;
        if ((cl.mask & abi::kPipeClearStencil) && P::fmt_has_stencil(st.zs.fmt) && wm) {
            pb.sq(k3d, 0x0da0, cl.stencil);
            if (wm != 0xff) { // CLEAR_FLAGS.STENCIL_MASK applies the front write mask (UNVERIFIED on hardware)
                pb.sq(k3d, 0x139c, wm);
                pb.sq(k3d, 0x10f8, 1);
            }
            zs_mode |= 2;
        }
    }
    bool first = true;
    if (cl.mask & abi::kPipeClearColor) {
        // one CLEAR_COLOR for each set of targets with the same words
        uint32_t words[P::kMaxTargets][4];
        bool done[P::kMaxTargets]{};
        for (uint32_t i = 0; i < st.ncolor; ++i) clear_words(st.color[i], cl, words[i]);
        for (uint32_t i = 0; i < st.ncolor; ++i) {
            if (done[i] || !st.color[i].valid()) continue;
            pb.sq(k3d, 0x0d80, words[i][0], words[i][1], words[i][2], words[i][3]);
            for (uint32_t j = i; j < st.ncolor; ++j) {
                if (done[j] || !st.color[j].valid() || __builtin_memcmp(words[j], words[i], sizeof(words[i])) != 0) continue;
                done[j] = true;
                const uint8_t m = masks ? st.blend[j].color_mask : 0xf;
                const uint32_t mode = (m & 0xf) << 2;
                if (!mode && !(first && zs_mode)) continue;
                pb.sq(k3d, 0x19d0, mode | j << 6 | (first ? zs_mode : 0));
                first = false;
            }
        }
    }
    if (first && zs_mode) pb.sq(k3d, 0x19d0, zs_mode);
    pb.sq(k3d, 0x10f8, 0);
    pb.sq(k3d, 0x0ff4, fb.w << 16, fb.h << 16);
}

// ---- 2D engine (FERMI_TWOD_A on both) ----

// Surface setup (nvc0_2d_texture_set): pitch, or block-linear with the layer folded into the address.
template <class Pb> bool surf_2d(Gpu& d, Pb& pb, uint32_t mthd, const P::Surface& s, uint32_t fmt) {
    Level lv;
    Layout ly;
    if (!surf_level(s, lv, ly)) return no(d, "blit surface level or size");
    if (s.pitch) {
        const uint64_t va = gpu_va(d, kVmBase, s.mem);
        pb.sq(k2d, mthd, fmt, 1);
        pb.sq(k2d, mthd + 0x14, s.pitch, s.width, s.height, hi(va), lo(va));
    } else {
        const uint64_t va = gpu_va(d, bl_base(s.fmt), s.mem) + lv.off + (ly.l3d ? 0 : uint64_t{s.layer} * ly.layer_stride);
        pb.sq(k2d, mthd, fmt, 0, lv.tile, lv.depth, ly.l3d ? s.layer : 0);
        pb.sq(k2d, mthd + 0x18, lv.width, lv.height, hi(va), lo(va));
    }
    return true;
}

// Surface format copying texels of this size unconverted (the same format on both sides)
inline uint32_t raw_2d(uint32_t bytes) {
    return bytes == 1 ? 0xf3u : bytes == 2 ? 0xeeu : bytes == 4 ? 0xcfu : bytes == 8 ? 0xcau : bytes == 16 ? 0xc0u : 0u;
}

// Destination rectangle, steps and source origin per span (32.32 halves); BLIT_SRC_Y_INT starts each blit
inline constexpr uint32_t kBlitWords = 32 + 4 * 13;
template <class Pb> void emit_blit_spans(Pb& pb, const g80::BlitSpan* xs, uint32_t nx, const g80::BlitSpan* ys, uint32_t ny) {
    const auto frac32 = [](int64_t v) { return static_cast<uint32_t>(v); };
    const auto int32 = [](int64_t v) { return static_cast<uint32_t>(static_cast<uint64_t>(v) >> 32); };
    for (uint32_t j = 0; j < ny; ++j)
        for (uint32_t i = 0; i < nx; ++i) {
            const g80::BlitSpan &x = xs[i], &y = ys[j];
            pb.sq(k2d, 0x08b0, x.d0, y.d0, x.n, y.n, frac32(x.step), int32(x.step), frac32(y.step), int32(y.step),
                  frac32(x.o), int32(x.o), frac32(y.o), int32(y.o));
        }
}

// The formats of a single-sampled blit (dst, src rt formats), false when the 2D engine cannot convert them
inline bool blit_fmts(PipeFmt dst, PipeFmt src, uint32_t& df, uint32_t& sf) {
    df = tex_fmt(dst).rt, sf = tex_fmt(src).rt;
    return df && sf && (df == sf || (!g80::noconv_2d(df) && !g80::noconv_2d(sf)));
}

// A scaled colour blit (pipe_blit) of the 2D engine after both surface setups; Pb needs kBlitWords
template <class Pb>
bool emit_blit(Gpu& d, Pb& pb, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
               abi::PipeFilter filter, uint32_t df, uint32_t sf) {
    g80::BlitSpan xs[2], ys[2];
    const bool near = filter == abi::PipeFilter::kNearest;
    const uint32_t nx = g80::blit_axis(dr.x, dr.w, sr.x, sr.w, false, near, xs);
    const uint32_t ny = g80::blit_axis(dr.y, dr.h, sr.y, sr.h, false, near, ys);
    if (!surf_2d(d, pb, 0x0200, dst, df) || !surf_2d(d, pb, 0x0230, src, sf)) return false;
    pb.imm(k2d, 0x02b8, 0);
    const bool single = src.fmt == PipeFmt::kR8Unorm || src.fmt == PipeFmt::kR16Float || src.fmt == PipeFmt::kR32Float;
    const bool premult = df != sf && single; // missing channels read as 0 (and alpha 1) like Mesa's eng2d path
    if (premult) pb.sq(k2d, 0x02a8, 0xffff0000, 5);
    const bool scaled = dr.w != sr.w || dr.h != sr.h;
    pb.imm(k2d, 0x088c, scaled && filter == abi::PipeFilter::kLinear ? 0x10 : 0);
    emit_blit_spans(pb, xs, nx, ys, ny);
    if (premult) pb.sq(k2d, 0x02ac, 3);
    return true;
}

// ---- multisampled blits (kPipeBlitRegion) ----
// The samples of a pixel are a 2^sx x 2^sy block of a plain block-linear image (envytools g80-surface): copies
// between equal counts, from 1 to all samples and of sample 0 run on the 2D engine in sample space; colour
// resolves average the samples in a draw that fetches each with TLD.

// Destination pixels [x0, x0 + w) x [y0, y0 + h) from source pixels shifted by (ox, oy): spans of 2D positions
// (centre origin, pixel i reads o + step * i) on the sample grids of both surfaces, after both surface setups
template <class Pb>
bool emit_ms_blit(Gpu& d, Pb& pb, const P::Surface& dst, const P::Surface& src, uint32_t df, uint32_t sf, uint32_t x0, uint32_t y0,
                  uint32_t w, uint32_t h, int32_t ox, int32_t oy) {
    const MsShape md = ms_shape(dst.samples), ms = ms_shape(src.samples);
    g80::BlitSpan xs[2], ys[2];
    uint32_t nx = 1, ny = 1;
    const uint32_t sx0 = static_cast<uint32_t>(int32_t(x0) + ox), sy0 = static_cast<uint32_t>(int32_t(y0) + oy);
    if (md.mode && !ms.mode) { // every sample of a pixel from it: GL nearest upscaling
        nx = g80::blit_axis(x0 << md.sx, w << md.sx, sx0, w, false, true, xs);
        ny = g80::blit_axis(y0 << md.sy, h << md.sy, sy0, h, false, true, ys);
    } else { // equal counts sample by sample, or sample 0 (the block's top-left) of each pixel
        const uint32_t kx = md.mode ? 1u : 1u << ms.sx, ky = md.mode ? 1u : 1u << ms.sy;
        xs[0] = {x0 << md.sx, w << md.sx, int64_t{sx0} << ms.sx << 32, int64_t{kx} << 32};
        ys[0] = {y0 << md.sy, h << md.sy, int64_t{sy0} << ms.sy << 32, int64_t{ky} << 32};
    }
    if (!surf_2d(d, pb, 0x0200, dst, df) || !surf_2d(d, pb, 0x0230, src, sf)) return false;
    pb.imm(k2d, 0x02b8, 0);
    pb.imm(k2d, 0x088c, 0); // point sampling
    emit_blit_spans(pb, xs, nx, ys, ny);
    return true;
}

// A multisampled blit region the drivers run: on the 2D engine (df/sf formats) or as a colour resolve draw
struct MsBlit {
    enum Kind { kNothing, k2d, kResolve } kind = kNothing;
    uint32_t df = 0, sf = 0, x0 = 0, y0 = 0, w = 0, h = 0;
    int32_t ox = 0, oy = 0;
};

// gpu-srv passes unscaled blits between equal counts or with one side single-sampled; false: refused
inline bool ms_blit_plan(Gpu& d, const P::Surface& dst, const P::Surface& src, const P::Blit& b, MsBlit& out) {
    out = {};
    const bool mx = (b.dst[0] > b.dst[2]) != (b.src[0] > b.src[2]), my = (b.dst[1] > b.dst[3]) != (b.src[1] > b.src[3]);
    if (mx || my) return no(d, "mirrored multisampled blit");
    if (dst.pitch || src.pitch || dst.level || src.level) return no(d, "multisampled blit layout");
    const auto lo_ = [](int32_t a, int32_t z) { return a < z ? a : z; };
    const int32_t dx = lo_(b.dst[0], b.dst[2]), dy = lo_(b.dst[1], b.dst[3]), ox = lo_(b.src[0], b.src[2]) - dx,
                  oy = lo_(b.src[1], b.src[3]) - dy;
    const int64_t w = b.dst[2] > b.dst[0] ? int64_t{b.dst[2]} - b.dst[0] : int64_t{b.dst[0]} - b.dst[2];
    const int64_t h = b.dst[3] > b.dst[1] ? int64_t{b.dst[3]} - b.dst[1] : int64_t{b.dst[1]} - b.dst[3];
    // the destination pixels inside the clip, the destination and the source
    const auto span = [](int64_t a, int64_t n, int64_t clip0, int64_t clipn, int64_t dn, int64_t o, int64_t sn, uint32_t& p0,
                         uint32_t& p1) {
        int64_t s = a, e = a + n;
        s = s > clip0 ? s : clip0, e = e < clip0 + clipn ? e : clip0 + clipn;
        s = s > 0 ? s : 0, e = e < dn ? e : dn;
        s = s > -o ? s : -o, e = e < sn - o ? e : sn - o;
        p0 = static_cast<uint32_t>(s), p1 = static_cast<uint32_t>(e > s ? e : s);
    };
    uint32_t x0, x1, y0, y1;
    span(dx, w, b.clip.x, b.clip.w, dst.width, ox, src.width, x0, x1);
    span(dy, h, b.clip.y, b.clip.h, dst.height, oy, src.height, y0, y1);
    if (x0 == x1 || y0 == y1) return true;
    out.x0 = x0, out.y0 = y0, out.w = x1 - x0, out.h = y1 - y0, out.ox = ox, out.oy = oy;
    const bool zs = b.mask & (abi::kPipeBlitDepth | abi::kPipeBlitStencil);
    if (zs) { // the whole texels of one depth format; single aspects of packed depth/stencil are not here
        const uint32_t all = abi::kPipeBlitDepth | (P::fmt_has_stencil(dst.fmt) ? abi::kPipeBlitStencil : 0u);
        if (dst.fmt != src.fmt || (b.mask & all) != all) return no(d, "multisampled depth/stencil blit aspects");
        out.df = out.sf = raw_2d(P::fmt_info(dst.fmt).bytes);
        if (!out.df) return false;
        out.kind = MsBlit::k2d;
        return true;
    }
    if (src.samples > 1 && dst.samples <= 1 && !P::fmt_is_integer(src.fmt)) {
        out.kind = MsBlit::kResolve;
        return true;
    }
    uint32_t df = tex_fmt(dst.fmt).rt, sf = tex_fmt(src.fmt).rt;
    if (dst.fmt == src.fmt) df = sf = raw_2d(P::fmt_info(dst.fmt).bytes);
    if (!df || !sf || (df != sf && (g80::noconv_2d(df) || g80::noconv_2d(sf))))
        return no(d, "multisampled blit formats dst<<8|src", ev(dst.fmt) << 8 | ev(src.fmt));
    out.df = df, out.sf = sf, out.kind = MsBlit::k2d;
    return true;
}

// One triangle over the viewport from the vertex id: (-1, -1), (3, -1), (-1, 3)
inline bool blit_vs_ir(gpu::shader::Module& m) {
    namespace S = gpu::shader;
    m.stage = S::Stage::kVertex;
    const uint32_t id = m.input(S::Sem::kVertexId, 0, S::Interp::kFlat, 0x1);
    const uint32_t out = m.output(S::Sem::kPosition);
    const uint32_t k = m.imm_u(1, 2, 1, 0), f = m.imm_f(4.0f, -1.0f, 0.0f, 1.0f), r = m.temp();
    m.emit(S::Op::kAnd, S::rdst(r, 0x3), S::isrc(id, S::swz_rep(0)), S::msrc(k)); // id & 1, id & 2
    m.emit(S::Op::kShl, S::rdst(r, 0x2), S::rsrc(r), S::msrc(k, S::swz_rep(2)));  // (id & 2) << 1
    m.emit(S::Op::kShl, S::rdst(r, 0x1), S::rsrc(r), S::msrc(k, S::swz_rep(1)));  // (id & 1) << 2
    m.emit(S::Op::kI2F, S::rdst(r, 0x3), S::rsrc(r));
    m.emit(S::Op::kAdd, S::odst(out, 0x3), S::rsrc(r), S::msrc(f, S::swz_rep(1)));
    m.emit(S::Op::kMov, S::odst(out, 0xc), S::msrc(f, S::swz(0, 0, 2, 3)));
    return !m.failed();
}

// The average of the n samples of source pixel (window position + c0.xy, layer c0.z) of unit 0
inline bool resolve_fs_ir(gpu::shader::Module& m, uint32_t n) {
    namespace S = gpu::shader;
    m.stage = S::Stage::kFragment;
    const uint32_t pos = m.input(S::Sem::kFragCoord, 0, S::Interp::kNoPerspective, 0x3);
    const uint32_t out = m.output(S::Sem::kColor, 0);
    m.cbuf(0, 1);
    m.sampler(0, S::TexTarget::k2DMSArray);
    const uint32_t r = m.temp(), t = m.temp(), acc = m.temp();
    m.emit(S::Op::kF2I, S::rdst(r, 0x3), S::isrc(pos));
    m.emit(S::Op::kIAdd, S::rdst(r, 0x3), S::rsrc(r), S::csrc(0, 0));
    m.emit(S::Op::kMov, S::rdst(r, 0x4), S::csrc(0, 0));
    for (uint32_t s = 0; s < n; ++s) {
        S::Inst& in = m.emit(S::Op::kTxf, S::rdst(s ? t : acc), S::rsrc(r, S::swz(0, 1, 2, 2)), S::msrc(m.imm_u(s, 0, 0, 0)));
        in.unit = 0, in.target = S::TexTarget::k2DMSArray;
        if (s) m.emit(S::Op::kAdd, S::rdst(acc), S::rsrc(acc), S::rsrc(t));
    }
    m.emit(S::Op::kMul, S::odst(out), S::rsrc(acc), S::msrc(m.imm_f(1.0f / float(n), 0, 0, 0), S::swz_rep(0)));
    return !m.failed();
}

// The resolve draw state over [x0, x0 + w) x [y0, y0 + h) of dst; cb: the 4 words of c[1] it reads (kept by the caller)
inline void resolve_state(const P::Surface& dst, const P::Surface& src, const MsBlit& m, P::State& st, uint32_t (&cb)[4]) {
    st.ncolor = 1, st.color[0] = dst;
    st.vp = {float(m.x0), float(m.y0), float(m.w), float(m.h), 0.0f, 1.0f};
    st.scissor_en = true, st.scissor = {m.x0, m.y0, m.w, m.h};
    P::Texture& t = st.tex[1][0].tex;
    t.mem = src.mem, t.fmt = src.fmt, t.target = abi::PipeTexTarget::k2DMSArray, t.driver_layout = true;
    t.width = src.tex_width, t.height = src.tex_height, t.depth = src.depth, t.levels = 1, t.samples = src.samples;
    cb[0] = static_cast<uint32_t>(m.ox), cb[1] = static_cast<uint32_t>(m.oy), cb[2] = src.layer, cb[3] = 0;
    st.cb[1][0] = {reinterpret_cast<const uint8_t*>(cb), {}, sizeof cb};
}

// ---- queries (Mesa nvc0_query_hw.c) ----
// Occlusion interval: COUNTER_RESET at begin, a SAMPLECNT short report {sequence, count, time} (QUERY_GET 0x0100f002)
// at end, complete once the slot's first word holds the sequence. Counter intervals: every draw while one is open gets
// a pair of long reports {u64 count, u64 time} around it. No geometry or tessellation stages here: their counters
// stay 0; compute invocations are counted by the CPU. QUERY_GET of the counters by the drivers' kCounterType
// (nvc0_hw_query_begin, PIPE_QUERY_PIPELINE_STATISTICS)
inline constexpr abi::PipeQueryType kCounterType[] = {
    abi::PipeQueryType::kPrimsGenerated, abi::PipeQueryType::kIaVertices, abi::PipeQueryType::kIaPrims,
    abi::PipeQueryType::kVsInvocations,  abi::PipeQueryType::kGsInvocations, abi::PipeQueryType::kGsPrims,
    abi::PipeQueryType::kClipInvocations, abi::PipeQueryType::kClipPrims,  abi::PipeQueryType::kFsInvocations};
inline constexpr uint32_t kCounters = sizeof(kCounterType) / sizeof(kCounterType[0]);
inline constexpr uint32_t kQueryGetCounter[kCounters] = {
    0x09005002u,              // PRIMITIVES_GENERATED, stream 0
    0x00801002u, 0x01801002u, // VFETCH vertices, primitives
    0x02802002u,              // VP launches
    0x03806002u, 0x04806002u, // GP launches, primitives out
    0x07804002u, 0x08804002u, // RAST primitives before and after clipping
    0x0980a002u,              // ROP pixels (Mesa's ps_invocations; whether it counts invocations exactly is unverified)
};
inline constexpr uint32_t kQueryGetSamples = 0x0100f002u;

// ---- object defaults ----

// 2D engine defaults (Mesa nvc0_screen_create after binding FERMI_TWOD_A)
template <class Pb> void emit_2d_defaults(Pb& pb) {
    pb.sq(k2d, 0x0260, 0);
    pb.sq(k2d, 0x02ac, 3);
    pb.sq(k2d, 0x0290, 0);
    pb.sq(k2d, 0x029c, 0);
    pb.sq(k2d, 0x0884, 0x3f);
    pb.sq(k2d, 0x0888, 1);
    pb.sq(k2d, 0x026c, 1);
    pb.sq(k2d, 0x02b8, 0);
}

// GPU addresses of the areas the 3D object needs (Mesa nvc0_screen_create)
struct Areas {
    uint64_t code, runout, tls, tls_size, vab, tic, tsc;
    uint32_t tex_entries;
};

// 3D defaults in the order of Mesa nvc0_screen_create (its macros replaced by direct methods); kepler: KEPLER_A/B
// without the GF100-only methods (CSAA, TEX_MISC, TEX_LIMITS: not in cla097.h) and with the NVE4 additions
inline constexpr uint32_t kDefaultsWords = 400;
template <class Pb> void emit_3d_defaults(Pb& pb, const Areas& a, bool kepler) {
    pb.sq(k3d, 0x1558, 1);
    pb.sq(k3d, 0x0de4, 0x17);
    pb.sq(k3d, 0x19cc, 0);
    pb.sq(k3d, 0x19e0, 0, 0, 0, 0, 0, 0, 0, 0);
    pb.sq(k3d, 0x121c, 1);
    if (!kepler) pb.sq(k3d, 0x15b4, 0); // CSAA_ENABLE, not in cla097.h
    pb.sq(k3d, 0x1534, 0);
    pb.sq(k3d, 0x15d0, 0);
    pb.sq(k3d, 0x153c, 0);
    pb.sq(k3d, 0x020c, 1);
    pb.sq(k3d, 0x0de8, 1);
    pb.sq(k3d, 0x133c, 1);
    pb.sq(k3d, 0x135c, 0);
    pb.sq(k3d, 0x12d4, 0x1d01);
    if (!kepler) pb.sq(k3d, 0x1664, 0); // TEX_MISC
    else pb.sq(k3d, 0x2608, 0); // SET_BINDLESS_TEXTURE: texture handles in c[0] (nv-kepler/cg/kep_cg.h)
    pb.sq(k3d, 0x0d64, 8);
    pb.sq(k3d, 0x151c, 1);
    if (kepler) pb.sq(k3d, 0x0308, 3); // SET_L1_CONFIGURATION 48 KiB shared (Mesa NVC1+ CACHE_SPLIT)
    pb.sq(k3d, 0x10cc, 0xff);
    pb.sq(k3d, 0x10e0, 0xff, 0xff);
    pb.sq(k3d, 0x10ec, 0xff, 0xff);
    pb.sq(k3d, 0x074c, 0x3f);
    pb.sq(k3d, 0x16a8, 0x00030003);
    pb.sq(k3d, 0x1794, 0x00020002);
    pb.sq(k3d, 0x12ac, 0);
    pb.sq(k3d, 0x0218, 0x10);
    pb.sq(k3d, 0x10fc, 0x10);
    pb.sq(k3d, 0x1290, 0x10);
    pb.sq(k3d, 0x12d8, 0x10, 0x10);
    pb.sq(k3d, 0x1140, 0x10);
    pb.sq(k3d, 0x1610, 0x0e);
    pb.sq(k3d, 0x164c, 0x1000);
    pb.sq(k3d, 0x030c, 0);
    pb.sq(k3d, 0x0300, 3);
    pb.sq(k3d, 0x02d0, 0x3fffff);
    pb.sq(k3d, 0x0fdc, 1);
    pb.sq(k3d, 0x19c0, 1);
    pb.sq(k3d, 0x075c, 3);
    if (kepler) pb.sq(k3d, 0x07fc, 1); // SET_TEXTURE_INSTRUCTION_OPERAND (Mesa nvc0_magic_3d_init, NVE4)
    pb.sq(k3d, 0x1608, hi(a.code), lo(a.code));
    pb.sq(k3d, 0x0f84, hi(a.runout), lo(a.runout));
    pb.sq(k3d, 0x0790, hi(a.tls), lo(a.tls), static_cast<uint32_t>(a.tls_size >> 32), static_cast<uint32_t>(a.tls_size));
    pb.sq(k3d, 0x07a0, 0);
    pb.sq(k3d, 0x077c, 0xff000000);
    pb.sq(k3d, 0x17bc, hi(a.vab), lo(a.vab), 3);
    pb.sq(k3d, 0x1574, hi(a.tic), lo(a.tic), a.tex_entries - 1);
    pb.sq(k3d, 0x155c, hi(a.tsc), lo(a.tsc), a.tex_entries - 1);
    pb.sq(k3d, 0x13ac, 0);
    pb.sq(k3d, 0x0df8, 0, 0);
    pb.sq(k3d, 0x1590, 0x3f);
    pb.sq(k3d, 0x1950, 0);
    pb.sq(k3d, 0x0d00, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    pb.sq(k3d, 0x194c, 0);
    pb.sq(k3d, 0x197c, 0);
    pb.sq(k3d, 0x10f8, 0);
    pb.sq(k3d, 0x192c, 1);
    for (uint32_t i = 0; i < 16; ++i) pb.sq(k3d, 0x0c08 + i * 16, fu(0.0f), fu(1.0f));
    pb.sq(k3d, 0x193c, 0x2);
    for (uint32_t i = 0; i < 16; ++i) pb.sq(k3d, 0x0e00 + i * 16, 1, 0x40000000, 0x40000000);
    pb.sq(k3d, 0x0dac, 0x1b02);
    pb.sq(k3d, 0x0db0, 0x1b02);
    pb.sq(k3d, 0x037c, 1);
    pb.sq(k3d, 0x0fac, 1);
    pb.sq(k3d, 0x2100, 0x40);
    pb.sq(k3d, 0x15cc, 0);
    pb.sq(k3d, 0x20c0, 0x30);
    pb.sq(k3d, 0x02ec, 0x60);
    pb.sq(k3d, 0x0dcc, 3);
    pb.sq(k3d, 0x2080, 0x20);
    pb.sq(k3d, 0x2000, 0x00);
    pb.sq(k3d, 0x1604, 0);
    pb.sq(k3d, 0x165c, 0);
    pb.imm(k3d, 0x15e4, 1);
    for (uint32_t s = 0; s < 5 && !kepler; ++s) pb.sq(k3d, 0x2200 + s * 0x10, 0x54); // TEX_LIMITS
    pb.sq(k3d, 0x1234, 0);
}

// Rasterizer, vertex fetch and clip state defaults (nv-fermi: also what its fixed-function draws rely on)
inline constexpr uint32_t kFixedDefaultsWords = 64;
template <class Pb> void emit_fixed_defaults(Pb& pb) {
    pb.sq(k3d, 0x1684, 1);
    pb.sq(k3d, 0x1688, 0);
    pb.sq(k3d, 0x2600, 0);
    pb.sq(k3d, 0x13a8, 0);
    pb.sq(k3d, 0x1570, 0);
    pb.sq(k3d, 0x13b4, fu(1.0f));
    pb.sq(k3d, 0x166c, 0);
    pb.sq(k3d, 0x1910, 0);
    pb.sq(k3d, 0x1520, 0);
    pb.sq(k3d, 0x1658, 0);
    pb.sq(k3d, 0x0db4, 0);
    pb.sq(k3d, 0x1918, 0, 0x0901, 0x0405);
    pb.sq(k3d, 0x168c, 0);
    pb.sq(k3d, 0x0dc0, 0, 0, 0);
    pb.sq(k3d, 0x0d7c, 0);
    pb.sq(k3d, 0x1924, 0);
    pb.sq(k3d, 0x0fbc, 0xffff, 0xffff, 0xffff, 0xffff);
    pb.sq(k3d, 0x0744, 0);
    pb.sq(k3d, 0x1644, 0);
    pb.sq(k3d, 0x1434, 0);
    pb.sq(k3d, 0x1118, 0);
    pb.sq(k3d, 0x1438, 0);
    pb.sq(k3d, 0x1880, 0, 0, 0, 0, 0);
    pb.sq(k3d, 0x1c00, 0, 0, 0, 0);
}

// Mesa nvc0_screen_resize_tls_area: l[] of 32 threads plus a 0x200 call stack per warp, warps per MP (GF100 48,
// Kepler 64), 32 KiB aligned per MP, 128 KiB aligned in all
inline uint64_t tls_bytes(uint32_t thread, uint32_t warps, uint32_t mps) {
    const uint64_t per_mp = ((thread * 32ull + 0x200) * warps + 0x7fff) & ~0x7fffull;
    return (per_mp * mps + 0x1ffff) & ~0x1ffffull;
}

// ---- capabilities ----

// What both generations report (Mesa nvc0_screen); units: texture units per stage
inline void caps(abi::PipeCaps& c, uint32_t units) {
    c.level = static_cast<uint32_t>(abi::PipeLevel::kSm4);
    c.features = abi::kPipeFeatVertexHw | abi::kPipeFeatFlowControl | abi::kPipeFeatVsTexture | abi::kPipeFeatInteger |
                 abi::kPipeFeatNpot | abi::kPipeFeatTex3d | abi::kPipeFeatTexCube | abi::kPipeFeatTexArray |
                 abi::kPipeFeatTexFloat | abi::kPipeFeatRtFloat | abi::kPipeFeatTexCompressed |
                 abi::kPipeFeatInstancing | abi::kPipeFeatIndepBlend | abi::kPipeFeatDepthClamp | abi::kPipeFeatShadow |
                 abi::kPipeFeatTexCubeArray | abi::kPipeFeatTexOffset | abi::kPipeFeatDualSrc | abi::kPipeFeatCubeFaces;
    c.features |= abi::kPipeFeatTexRgtc; // TIC formats DXN1 0x27 and DXN2 0x28 (envytools g80_texture.xml)
    // zeta Z32_S8_X24_FLOAT 0x19 (g80_defs.xml) through the Z32_S8 storage kind alias, TIC ZF32_X24S8
    c.features |= abi::kPipeFeatDepthFloat;
    // TFB buffers and varying locations (gf100_3d.xml), RASTERIZE_ENABLE for kPipeRsDiscard; stream 0 only
    c.features |= abi::kPipeFeatStreamOut;
    c.max_xfb_components = kSoComps;
    // snorm, 16-bit normalized, packed float and integer formats sample (the TIC table) and render (rt_fmt); sRGB
    // targets encode with FRAMEBUFFER_SRGB, sRGB textures decode
    c.features |= abi::kPipeFeatFmtWide | abi::kPipeFeatSrgb;
    c.max_tex_size = c.max_cube_size = 16384, c.max_tex3d_size = 2048, c.max_layers = 2048;
    c.max_fs_units = c.max_vs_units = units, c.max_targets = P::kMaxTargets, c.max_attribs = P::kMaxAttribs;
    c.max_varyings = 0x1f0 / 16, c.max_cbuf_vec4s = 65536 / 16;
    c.max_vs_insts = c.max_fs_insts = c.max_temps = 0; // registers spill to local memory
    c.max_point_size = fu(63.0f), c.max_line_width = fu(10.0f);
    c.max_aniso = 16; // TSC MAX_ANISOTROPY up to 16 (make_tsc)
    c.features2 = abi::kPipeFeat2MirrorClamp | abi::kPipeFeat2SrgbRender; // TSC MIRROR_ONCE_CLAMP_TO_EDGE (make_tsc, Mesa nvc0)
    c.features2 |= abi::kPipeFeat2DepthBounds | abi::kPipeFeat2PipelineStats; // Mesa nvc0: depth_bounds_test, PIPELINE_STATISTICS
    c.features2 |= abi::kPipeFeat2FineDerivatives | abi::kPipeFeat2TargetReads;
    c.features2 |= abi::kPipeFeat2Tex3dTarget;
    c.samples_bits = 32; // per report; intervals sum in 64 bits
    // Mesa nvc0: 1024 threads, 48 KiB shared; storage buffers by the c[0] table of the SM20 contract
    c.features |= abi::kPipeFeatCompute;
    c.max_cs_threads = 1024, c.max_cs_size_x = 1024, c.max_cs_size_y = 1024, c.max_cs_size_z = 64;
    c.max_cs_shared = 48 * 1024, c.max_cs_storage_bufs = nvf::kSm20MaxBufs, c.max_cs_images = nvf::kSm20MaxImages;
    // Graphics stages: storage buffers, stores and images in both (Mesa nvc0: all stages)
    c.features2 |= abi::kPipeFeat2FragmentStores | abi::kPipeFeat2VertexStores | abi::kPipeFeat2FloatExchange;
    c.max_gfx_storage_bufs = nvf::kSm20MaxBufs, c.max_gfx_images = nvf::kSm20MaxImages;
    c.max_storage_range = 1u << 31; // 32-bit offsets in the shader
    c.max_texel_buffer = kTexelBufferMax;
    c.point_size_gran = c.line_width_gran = fu(0.1f);
    // MS2/MS4/MS8 (g80_msaa_mode); TLD fetches by sample. Locations as Mesa nvc0_get_sample_locations reports them
    c.sample_counts = 1 | 2 | 4 | 8;
    c.features |= abi::kPipeFeatTexMs;
    static constexpr uint8_t kMs2[] = {0x44, 0xcc}, kMs4[] = {0x26, 0x6e, 0xa2, 0xea},
                             kMs8[] = {0x71, 0x35, 0xd3, 0xb7, 0x59, 0x1f, 0xfb, 0x9d};
    __builtin_memcpy(c.sample_pos[0], kMs2, sizeof kMs2), __builtin_memcpy(c.sample_pos[1], kMs4, sizeof kMs4);
    __builtin_memcpy(c.sample_pos[2], kMs8, sizeof kMs8);
}

} // namespace fb::nv::gf100
