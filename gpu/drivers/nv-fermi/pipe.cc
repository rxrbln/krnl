// NVIDIA GF100 programmable pipeline: gpu::pipe draws, clears, block-linear textures and transfers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pipe_int.h"
#include "sm20.h"
#include "cg/sm20_cg.h"

#include "core/mem.h"
#include "core/vec.h"
#include "../nv-common/g80_state.h"

// Method encodings follow Mesa src/gallium/drivers/nouveau/nvc0 (nvc0_state_validate.c, nvc0_state.c,
// nvc0_vbo.c, nvc0_tex.c, nvc0_miptree.c, nvc0_transfer.c) as summarized in docs/nv-fermi-3d.md.
namespace fb::nvf {

using abi::PipeFmt;

namespace {

constexpr uint32_t kHwStage[P::kGfxStages] = {0, 4}; // VP, FP bind groups
constexpr uint32_t kTexPipe = kTexEntries - kTexAccel;
constexpr uint32_t kStagingShift = 18, kStagingSegs = 8; // 8 x 256 KiB: one maximum texture row per segment
constexpr uint32_t kMaxStride = 4095, kMaxOffset = 1u << 14;
constexpr uint32_t kInactiveAttr = 0x3a400040, kConstAttr = 0x38200040; // FLOAT 32 (x4 for VTX_ATTR_DEFINE) | CONST

// SAMPLECNT_ENABLE: draws count samples only with count_samples (FbDev::pipe_query_*); clears and fixed-function draws never
void samplecnt(Pb& pb, PipeCtx& c, bool on) {
    if (c.samplecnt == on) return;
    pb.imm(k3d, 0x1514, on ? 1u : 0u);
    c.samplecnt = on;
}
bool prims_report(Device& d, PipeCtx& c, const P::State& st, QSlot (&pq)[kCounters][2], uint32_t e);

uint32_t mip(uint32_t v, uint32_t l) { return (v >> l) ? v >> l : 1; }

// ---- formats ----

using nv::ev;
using nv::no;
using nv::g80::tex_fmt;
using nv::g80::TexFmt;

// VM alias whose PTE kind matches the block-linear layout of the format.
uint64_t bl_base(PipeFmt f) {
    switch (f) {
    case PipeFmt::kZ16Unorm: return kVmZ16Base;
    case PipeFmt::kZ24UnormS8Uint: return kVmZ24Base;
    case PipeFmt::kZ32Float: return kVmZ32FBase;
    default: return kVmBlBase;
    }
}

// VERTEX_ATTRIB_FORMAT size and type bits; 0 = not fetchable.
uint32_t vtx_fmt(PipeFmt f) {
    uint32_t size, type;
    bool bgra;
    if (!nv::g80::vtx_code(f, size, type, bgra)) return 0;
    return size << 21 | type << 27 | (bgra ? 0x80000000u : 0u);
}

// ---- block-linear layout (nvc0_miptree_init_layout_tiled) ----

uint32_t tile_mode(uint32_t ny, uint32_t nz, bool l3d) {
    uint32_t t = ny > 64 ? 0x40 : ny > 32 ? 0x30 : ny > 16 ? 0x20 : ny > 8 ? 0x10 : 0;
    if (!l3d) return t;
    if (t > 0x20) t = 0x20;
    if (nz > 16 && t < 0x20) return t | 0x500;
    if (nz > 8) return t | 0x400;
    if (nz > 4) return t | 0x300;
    if (nz > 2) return t | 0x200;
    if (nz > 1) return t | 0x100;
    return t;
}

struct Level {
    uint64_t off = 0;
    uint32_t pitch = 0, tile = 0, nbx = 0, nby = 0, depth = 1, width = 0, height = 0;
};

struct Layout {
    uint32_t cpp = 0, layers = 1, tile0 = 0;
    bool l3d = false;
    uint64_t layer_stride = 0, size = 0;
};

// Layout of the whole texture and, when `want` < levels, of that level.
Layout tex_layout(PipeFmt fmt, abi::PipeTexTarget target, uint32_t w0, uint32_t h0, uint32_t d0, uint32_t levels,
                  uint32_t want = ~0u, Level* out = nullptr) {
    const P::FmtInfo& fi = P::fmt_info(fmt);
    Layout ly;
    ly.cpp = fi.bytes;
    ly.l3d = target == abi::PipeTexTarget::k3D;
    ly.layers = ly.l3d ? 1 : d0;
    uint64_t total = 0;
    for (uint32_t l = 0; l < levels; ++l) {
        Level lv;
        lv.width = mip(w0, l), lv.height = mip(h0, l), lv.depth = ly.l3d ? mip(d0, l) : 1;
        lv.nbx = fi.compressed ? (lv.width + 3) / 4 : lv.width;
        lv.nby = fi.compressed ? (lv.height + 3) / 4 : lv.height;
        lv.tile = tile_mode(lv.nby, lv.depth, ly.l3d);
        lv.pitch = static_cast<uint32_t>(align_up(uint64_t{lv.nbx} * ly.cpp, 64));
        lv.off = total;
        if (!l) ly.tile0 = lv.tile;
        if (l == want && out) *out = lv;
        total += uint64_t{lv.pitch} * align_up(lv.nby, 8u << ((lv.tile >> 4) & 0xf)) *
                 align_up(lv.depth, 1u << ((lv.tile >> 8) & 0xf));
    }
    const uint32_t t = ly.tile0;
    ly.layer_stride = ly.layers > 1 ? align_up(total, 512ull << ((t + (t >> 4) + (t >> 8)) & 0xf)) : total;
    ly.size = ly.layer_stride * ly.layers;
    return ly;
}

Layout tex_layout(const P::Texture& t, uint32_t want = ~0u, Level* out = nullptr) {
    return tex_layout(t.fmt, t.target, t.width, t.height, t.depth, t.levels, want, out);
}


// ---- TIC / TSC ----

void make_tic(const Device& d, const P::Texture& t, uint32_t* w) {
    w[0] = nv::g80::tic_format(t);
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
    case T::kBuffer: case T::k2DMS: case T::k2DMSArray: break; // not offered by pipe_caps
    }
    w[1] = lo(va);
    w[2] = 0x00001000 | 0x40000000 | (t.target == T::kRect ? 0u : 0x80000000u) | hi(va) | type |
           (ly.tile0 & 0x0f0) << 18 | (ly.tile0 & 0xf00) << 17 | nv::g80::tic2_srgb(t.fmt);
    w[3] = 0x00300000;
    w[4] = 0x80000000 | t.width;
    w[5] = (t.height & 0xffff) | (depth_field & 0xfff) << 16 | (t.levels - 1) << 28;
    w[6] = 0x03000000;
    w[7] = (t.max_level & 0xf) << 4 | (t.base_level & 0xf);
}

using nv::g80::make_tsc;

} // namespace

// Pipe-owned TIC/TSC pair for (stage, unit); rewritten only when its contents change. May wait.
bool tex_entry(Device& d, uint32_t stage, uint32_t unit, const P::TexBinding& tb, uint32_t& idx, bool& written) {
    PipeCtx& c = ctx(d);
    Accel& a = *d.accel;
    uint32_t w[16];
    make_tic(d, tb.tex, w);
    if (tb.samp.unnormalized) w[2] &= ~0x80000000u; // NORMALIZED_COORDS
    make_tsc(tb.samp, tb.tex, w + 8);
    PipeCtx::TexCache& tc = c.tex[stage][unit];
    const uint16_t owner = static_cast<uint16_t>(stage * P::kMaxUnits + unit + 1);
    if (!(tc.valid && c.tex_owner[tc.idx] == owner && __builtin_memcmp(tc.words, w, sizeof(w)) == 0)) {
        const uint32_t i = c.tex_next;
        c.tex_next = (c.tex_next + 1) % kTexPipe;
        wait_seq(d, c.tex_seq[i]);
        const uint64_t at = uint64_t{kTexAccel + i} * 32;
        for (uint32_t k = 0; k < 8; ++k) {
            d.vwr32(a.txc.vram + at + k * 4, w[k]);
            d.vwr32(a.txc.vram + 0x10000 + at + k * 4, w[8 + k]);
        }
        __builtin_memcpy(tc.words, w, sizeof(w));
        tc.idx = i, tc.valid = true;
        c.tex_owner[i] = owner;
        written = true;
    }
    c.tex_seq[tc.idx] = next_seq(d);
    idx = kTexAccel + tc.idx;
    return true;
}

namespace {

// ---- framebuffer ----

struct Fb {
    uint32_t w = 0, h = 0;
    bool any_linear = false;
};

// Level extent and address of a render surface; linear surfaces carry their own pitch.
bool surf_level(const P::Surface& s, Level& lv, Layout& ly) {
    if (s.pitch) {
        lv = {};
        lv.width = s.width, lv.height = s.height, lv.pitch = s.pitch;
        return uint64_t{s.pitch} * s.height <= s.mem.size;
    }
    if (s.level >= s.levels) return false;
    ly = tex_layout(s.fmt, s.target, s.tex_width, s.tex_height, s.depth, s.levels, s.level, &lv);
    const uint32_t slices = ly.l3d ? lv.depth : ly.layers;
    return s.layer < slices && ly.size <= s.mem.size;
}

bool emit_color(Device& d, Pb& pb, uint32_t i, const P::Surface& s, Fb& fb) {
    if (!s.valid()) { // unbound target: format 0 discards its colour
        pb.sq(k3d, 0x0800 + i * 0x40, 0, 0, 64, 0, 0, 0, 1, 0, 0);
        return true;
    }
    const TexFmt& f = tex_fmt(s.fmt);
    Level lv;
    Layout ly;
    if (!f.rt) return no(d, "colour target format", ev(s.fmt));
    if (!surf_level(s, lv, ly)) return no(d, "colour target level or size");
    if (s.pitch) {
        const uint64_t va = gpu_va(d, kVmBase, s.mem);
        pb.sq(k3d, 0x0800 + i * 0x40, hi(va), lo(va), s.pitch, s.height, f.rt, 0x1000, 1, 0, 0);
        fb.any_linear = true;
    } else {
        const uint64_t va = gpu_va(d, kVmBlBase, s.mem) + lv.off;
        pb.sq(k3d, 0x0800 + i * 0x40, hi(va), lo(va), lv.width, lv.height, f.rt, (ly.l3d ? 1u << 16 : 0u) | lv.tile,
              s.layer + 1, static_cast<uint32_t>(ly.layer_stride >> 2), s.layer);
    }
    fb.w = fb.w < lv.width ? fb.w : lv.width;
    fb.h = fb.h < lv.height ? fb.h : lv.height;
    return true;
}

bool emit_fb(Device& d, Pb& pb, const P::State& st, Fb& fb) {
    fb = {0xffffffffu, 0xffffffffu, false};
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (!emit_color(d, pb, i, st.color[i], fb)) return false;
    if (st.zs.valid()) {
        const P::Surface& z = st.zs;
        Level lv;
        Layout ly;
        if (fb.any_linear || z.pitch) return no(d, "linear colour or depth target with a depth target");
        if (!tex_fmt(z.fmt).zeta || z.fmt == PipeFmt::kZ32FloatS8X24Uint) return no(d, "depth target format", ev(z.fmt));
        if (!surf_level(z, lv, ly)) return no(d, "depth target level or size");
        const uint64_t va = gpu_va(d, bl_base(z.fmt), z.mem) + lv.off;
        const bool two_d = z.target == abi::PipeTexTarget::k2D || z.target == abi::PipeTexTarget::kRect;
        pb.sq(k3d, 0x0fe0, hi(va), lo(va), tex_fmt(z.fmt).zeta, lv.tile, static_cast<uint32_t>(ly.layer_stride >> 2));
        pb.imm(k3d, 0x1538, 1);
        pb.sq(k3d, 0x1228, lv.width, lv.height, (two_d ? 1u << 16 : 0u) | (z.layer + 1));
        pb.sq(k3d, 0x179c, z.layer);
        fb.w = fb.w < lv.width ? fb.w : lv.width;
        fb.h = fb.h < lv.height ? fb.h : lv.height;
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
    pb.imm(k3d, 0x15d0, 0);
    return true;
}

// ---- fixed-function state ----

int32_t round_i(float f) { return static_cast<int32_t>(f >= 0 ? f + 0.5f : f - 0.5f); }
float fabs_(float f) { return f < 0 ? -f : f; }

void emit_viewport(Pb& pb, const P::State& st) {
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

void emit_raster(Pb& pb, const P::Raster& rs) {
    const uint32_t f = rs.flags;
    pb.imm(k3d, 0x1684, (f & abi::kPipeRsFlatFirst) ? 0 : 1);
    pb.imm(k3d, 0x1688, 0);
    pb.imm(k3d, 0x2600, 0);
    pb.sq(k3d, 0x13a8, (f & abi::kPipeRsClampFragColor) ? 0x11111111u : 0u); // FRAG_COLOR_CLAMP_EN (nvc0_state.c)
    pb.imm(k3d, 0x1534, 0);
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

using nv::g80::blend_eq;
using nv::g80::blend_fac;
using nv::g80::color_mask;

// Factors of a second colour the program does not deliver are undefined in the APIs: no blending
bool dual_missing(const P::State& st, uint32_t i) {
    return st.blend[i].dual_source() && (i || !st.fs || !prog(st.fs)->dual_source);
}

void emit_blend(Pb& pb, const P::State& st) {
    const uint32_t n = st.ncolor ? st.ncolor : 1;
    bool same = true;
    for (uint32_t i = 1; i < n; ++i)
        same = same && __builtin_memcmp(&st.blend[i], &st.blend[0], sizeof(P::Blend)) == 0;
    // dual source blending only reaches target 0
    same = same && (n == 1 || !st.blend[0].dual_source());
    pb.imm(k3d, 0x19c4, 0);
    pb.imm(k3d, 0x12e4, same ? 0 : 1);
    if (same) {
        const P::Blend& b = st.blend[0];
        const bool on = b.enable && !dual_missing(st, 0);
        for (uint32_t i = 0; i < P::kMaxTargets; ++i) pb.sq(k3d, 0x1360 + i * 4, on ? 1 : 0);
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
            pb.sq(k3d, 0x1360 + i * 4, b.enable && !dual_missing(st, i) ? 1 : 0);
            pb.sq(k3d, 0x1e00 + i * 0x20, 1, blend_eq(b.eq_rgb), blend_fac(b.src_rgb, false),
                  blend_fac(b.dst_rgb, false), blend_eq(b.eq_a), blend_fac(b.src_a, true), blend_fac(b.dst_a, true));
            pb.sq(k3d, 0x1a00 + i * 4, color_mask(b.color_mask));
        }
    }
    pb.sq(k3d, 0x131c, fu(st.blend_color[0]), fu(st.blend_color[1]), fu(st.blend_color[2]), fu(st.blend_color[3]));
}

// GL and Vulkan: without a depth (stencil) buffer the test passes and nothing is written.
void emit_ds(Pb& pb, const P::State& st) {
    const P::DepthStencil& ds = st.ds;
    const bool has_z = st.zs.valid(), has_s = has_z && st.zs.fmt == PipeFmt::kZ24UnormS8Uint;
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

// ---- constants ----

void aux_words(const P::State& st, const Fb& fb, uint32_t* w) { nv::g80::aux_words(st.rs.flags, st.rs.coord_row, fb.w, fb.h, w); }

} // namespace

// CB_POS/CB_DATA upload into the selected buffer: ordered with draws, no fence needed (nvc0_cb_bo_push).
void cb_data(Device& d, uint32_t subc, uint64_t va, uint32_t size, uint32_t off, const uint32_t* w, uint32_t n) {
    while (n) {
        const uint32_t k = n < 2046 ? n : 2046;
        Pb pb(d, 6 + k);
        if (!pb.ok()) return;
        pb.sq(subc, 0x2380, size, hi(va), lo(va));
        pb.one_inc(subc, 0x238c, 1 + k);
        pb.word(off);
        for (uint32_t i = 0; i < k; ++i) pb.word(w[i]);
        w += k, off += k * 4, n -= k;
    }
}

namespace {

void cb_bind(Pb& pb, PipeCtx& c, uint32_t s, uint32_t slot, uint64_t va, uint32_t size) {
    PipeCtx::Slot& sl = c.slot[s][slot];
    if (c.valid && sl.va == va && sl.size == size) return;
    pb.sq(k3d, 0x2380, size, hi(va), lo(va));
    pb.imm(k3d, 0x2410 + kHwStage[s] * 0x20, slot << 4 | 1);
    sl = {va, size};
}

} // namespace

// Stage s uploads its user constants on its own subchannel: compute into its ucb range on the COMPUTE object
bool cb_source(Device& d, uint32_t s, uint32_t b, const P::CBuf& cb, uint64_t& va, uint32_t& size) {
    PipeCtx& c = ctx(d);
    if (cb.mem.size) { // buffer object: 256-byte aligned start keeps the rounded size inside the 4 KiB BO
        if ((cb.mem.vram & 0xff) || !cb.bytes) return no(d, "constant buffer alignment or size");
        va = gpu_va(d, kVmBase, cb.mem);
        size = static_cast<uint32_t>(align_up(cb.bytes < kCbMax ? cb.bytes : kCbMax, 256));
        return true;
    }
    if (!cb.cpu || !cb.bytes) return no(d, "constant buffer source");
    const uint32_t words = (cb.bytes < kCbMax ? cb.bytes : kCbMax) / 4;
    va = c.ucb.va() + (uint64_t{s} * P::kMaxCbufs + b) * kCbMax;
    size = static_cast<uint32_t>(align_up(words * 4ull, 256));
    gpu::Vec<uint32_t>& sh = c.cb_shadow[s][b];
    const bool fresh = sh.size() != words || (s != kStageCs && !c.valid);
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
    if (first < words) cb_data(d, s == kStageCs ? kCp : k3d, va, size, first * 4, sh.data() + first, last - first + 1);
    return true;
}

namespace {

bool emit_cbufs(Device& d, const P::State& st, const Fb& fb, const Program* const* progs) {
    PipeCtx& c = ctx(d);
    for (uint32_t s = 0; s < P::kGfxStages; ++s) {
        const Program* p = progs[s];
        if (!p) continue;
        uint32_t aux[8];
        aux_words(st, fb, aux);
        const uint64_t aux_va = c.aux.va() + s * kAuxBytes;
        if (!c.valid || __builtin_memcmp(aux, c.aux_shadow[s], sizeof(aux)) != 0) {
            cb_data(d, k3d, aux_va, kAuxBytes, 0, aux, 8);
            __builtin_memcpy(c.aux_shadow[s], aux, sizeof(aux));
        }
        {
            Pb pb(d, 8);
            if (!pb.ok()) return no(d, "push buffer");
            cb_bind(pb, c, s, 0, aux_va, kAuxBytes);
        }
        for (uint32_t b = 0; b < P::kMaxCbufs; ++b) {
            if (!(p->cbuf_mask & (1u << b))) continue;
            if (b >= kCbUser) return no(d, "constant buffer slot", b + 1);
            uint64_t va;
            uint32_t size;
            if (!cb_source(d, s, b, st.cb[s][b], va, size)) return false;
            Pb pb(d, 8);
            if (!pb.ok()) return no(d, "push buffer");
            cb_bind(pb, c, s, b + 1, va, size);
        }
    }
    return true;
}

// ---- vertex input ----

bool emit_vertex(Device& d, Pb& pb, const P::State& st, const Program& vs) {
    uint32_t fmt[P::kMaxAttribs];
    uint32_t used_vb = 0, extra = 0; // extra: locations fetched through array 16 + location (offset >= 16 KiB)
    for (uint32_t loc = 0; loc < P::kMaxAttribs; ++loc) {
        fmt[loc] = kInactiveAttr;
        if (!(vs.input_mask & (1u << loc))) continue;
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
    pb.hdr(0x20000000, k3d, 0x1160, P::kMaxAttribs);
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

// Ranges a draw renders into; sampling them later needs a texture cache barrier.
void note_written(PipeCtx& c, const P::State& st) {
    c.cp_tex_dirty = true;
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (st.color[i].valid() && !c.rt_written.push(st.color[i].mem)) c.rt_written.clear();
    if (st.zs.valid() && !c.rt_written.push(st.zs.mem)) c.rt_written.clear();
}

} // namespace

bool overlaps(const P::Mem& a, const P::Mem& b) { return a.vram < b.vram + b.size && b.vram < a.vram + a.size; }

void serialize_if_busy(Device& d) {
    PipeCtx& c = ctx(d);
    if (!c.gr_busy) return;
    Pb pb(d, 2);
    if (!pb.ok()) return;
    pb.imm(k3d, 0x0110, 0);
    c.gr_busy = false;
}

namespace {

bool same(const void* a, const void* b, size_t n) { return __builtin_memcmp(a, b, n) == 0; }

// ---- hooks ----

bool pipe_draw(FbDev* self, P::State& st, const P::Draw& dr) {
    Device& d = dev(self);
    Accel& a = *d.accel;
    PipeCtx& c = ctx(d);
    if (!st.fs && !c.null_fs) {
        gpu::shader::Module m;
        m.stage = gpu::shader::Stage::kFragment;
        m.emit(gpu::shader::Op::kRet);
        if (m.failed() || !(c.null_fs = program_create(d, m))) return no(d, "null fragment program");
    }
    const Program* progs[P::kGfxStages] = {st.vs ? prog(st.vs) : nullptr, st.fs ? prog(st.fs) : c.null_fs};
    if (!progs[0] || !progs[1] || progs[0]->stage != 0 || progs[1]->stage != 1) return no(d, "program pair");
    if (!dr.count) return no(d, "empty draw");
    if (dr.indexed && (!st.ib.index_bytes || st.ib.index_bytes > 4 || st.ib.index_bytes == 3))
        return no(d, "index size", st.ib.index_bytes);
    if (!a.pipe_state) c.valid = false;

    // Texture entries and barriers first: allocation may wait on fences.
    uint32_t tic[P::kGfxStages][kHwUnits]{};
    uint32_t tex_mask[P::kGfxStages]{};
    bool tex_written = false, tex_barrier = c.tex_dirty;
    for (uint32_t s = 0; s < P::kGfxStages; ++s)
        for (uint32_t u = 0; u < P::kMaxUnits; ++u) {
            if (!(progs[s]->tex_mask & (1u << u))) continue;
            if (u >= kHwUnits) return no(d, "texture unit", u);
            const P::TexBinding& tb = st.tex[s][progs[s]->unit_src[u]];
            if (!tb.bound()) return no(d, "unbound texture unit", u);
            if (!tex_entry(d, s, u, tb, tic[s][u], tex_written)) return false;
            tex_mask[s] |= 1u << u;
            for (const P::Mem& m : c.rt_written)
                if (overlaps(m, tb.tex.mem)) tex_barrier = true;
        }

    Fb fb;
    {
        Pb pb(d, 160 + kPipeLeaveWords);
        if (!pb.ok()) return no(d, "push buffer");
        if (a.code_dirty || c.mem_dirty) pb.sq(k3d, 0x021c, 0x1011);
        a.code_dirty = false;
        if (tex_barrier) {
            pb.imm(k3d, 0x0110, 0);
            pb.imm(k3d, 0x1338, 0);
            c.rt_written.clear();
            c.tex_dirty = false;
        }
        if (!emit_fb(d, pb, st, fb)) return false;
    }
    a.pipe_state = true;
    {
        Pb pb(d, 200);
        if (!pb.ok()) return no(d, "push buffer");
        const P::State& l = c.last;
        if (!c.valid || !same(&l.vp, &st.vp, sizeof(st.vp)) || l.scissor_en != st.scissor_en ||
            !same(&l.scissor, &st.scissor, sizeof(st.scissor)) || (l.rs.flags ^ st.rs.flags) & abi::kPipeRsClipHalfZ)
            emit_viewport(pb, st);
        if (!c.valid || !same(&l.rs, &st.rs, sizeof(st.rs))) emit_raster(pb, st.rs);
        if (!c.valid || l.rs.clip_mask != st.rs.clip_mask || l.vs != st.vs)
            pb.sq(k3d, 0x1510, st.rs.clip_mask & progs[0]->clip_mask);
        if (!c.valid || l.ncolor != st.ncolor || !same(l.blend, st.blend, sizeof(st.blend)) ||
            !same(l.blend_color, st.blend_color, sizeof(st.blend_color)) || (st.blend[0].dual_source() && l.fs != st.fs))
            emit_blend(pb, st);
        if (!c.valid || !same(&l.ds, &st.ds, sizeof(st.ds)) || l.zs.fmt != st.zs.fmt || l.zs.valid() != st.zs.valid())
            emit_ds(pb, st);
        if (!c.valid || l.vs != st.vs || l.fs != st.fs) {
            const Program &vp = *progs[0], &fp = *progs[1];
            pb.sq(k3d, 0x2040, 0x11, static_cast<uint32_t>(vp.off));
            pb.sq(k3d, 0x204c, vp.gprs);
            pb.sq(k3d, 0x2140, 0x51, static_cast<uint32_t>(fp.off));
            pb.sq(k3d, 0x214c, fp.gprs);
            pb.sq(k3d, 0x0360, 0x20164010, 0x20);
            pb.sq(k3d, 0x196c, fp.writes_depth ? 0x11 : 0);
            pb.sq(k3d, 0x0210, fp.early_z ? 1 : 0);
        }
    }
    if (!emit_cbufs(d, st, fb, progs)) return false;
    {
        Pb pb(d, 8 + 2 * (2 + 2 * kHwUnits));
        if (!pb.ok()) return no(d, "push buffer");
        if (tex_written) {
            pb.imm(k3d, 0x1334, 0);
            pb.imm(k3d, 0x1330, 0);
        }
        for (uint32_t s = 0; s < P::kGfxStages; ++s) {
            if (!tex_mask[s]) continue;
            const uint32_t hs = kHwStage[s];
            uint32_t n = 0;
            for (uint32_t u = 0; u < kHwUnits; ++u) n += (tex_mask[s] >> u) & 1;
            pb.ni(k3d, 0x2400 + hs * 0x20, n);
            for (uint32_t u = 0; u < kHwUnits; ++u)
                if (tex_mask[s] & (1u << u)) pb.word(tic[s][u] << 12 | u << 4 | 1);
            pb.ni(k3d, 0x2404 + hs * 0x20, n);
            for (uint32_t u = 0; u < kHwUnits; ++u)
                if (tex_mask[s] & (1u << u)) pb.word(tic[s][u] << 9 | u << 1 | 1);
        }
    }
    {
        Pb pb(d, 16 * 6 + 20 + 32 * 9 + 24);
        if (!pb.ok()) return no(d, "push buffer");
        if (!emit_vertex(d, pb, st, *progs[0])) return false;
        if (c.mem_dirty) pb.imm(k3d, 0x142c, 0);
        const uint32_t bias = dr.indexed ? static_cast<uint32_t>(dr.base_vertex) : 0;
        if (!c.valid || bias != c.index_bias) {
            pb.sq(k3d, 0x1434, bias);
            pb.sq(k3d, 0x1118, bias);
            c.index_bias = bias;
        }
        pb.sq(k3d, 0x1438, dr.base_instance);
        const uint32_t restart = dr.indexed && st.ib.restart ? 1u : 0u;
        if (!c.valid || restart != c.restart || (restart && st.ib.restart_index != c.restart_index)) {
            pb.sq(k3d, 0x1644, restart, st.ib.restart_index);
            c.restart = restart, c.restart_index = st.ib.restart_index;
        }
        if (dr.indexed) {
            const uint64_t va = gpu_va(d, kVmBase, st.ib.mem), end = va + st.ib.mem.size - 1;
            pb.sq(k3d, 0x17c8, hi(va), lo(va), hi(end), lo(end), st.ib.index_bytes >> 1);
        }
    }
    c.mem_dirty = false;

    {
        Pb pb(d, 2);
        if (!pb.ok()) return no(d, "push buffer");
        samplecnt(pb, c, st.count_samples);
    }
    QSlot pq[kCounters][2]{};
    if (!prims_report(d, c, st, pq, 0)) return false;
    const uint32_t prim = static_cast<uint32_t>(dr.prim);
    constexpr uint32_t kBatch = 4096;
    for (uint32_t done = 0; done < dr.instances;) {
        const uint32_t n = dr.instances - done < kBatch ? dr.instances - done : kBatch;
        Pb pb(d, n * 7 + 4);
        if (!pb.ok()) return false;
        for (uint32_t i = 0; i < n; ++i, ++done) {
            pb.imm(k3d, 0x1618, prim | (done ? 0x04000000u : 0u));
            pb.sq(k3d, dr.indexed ? 0x17dc : 0x0d74, dr.first, dr.count);
            pb.imm(k3d, 0x1614, 0);
        }
    }
    if (!prims_report(d, c, st, pq, 1)) return false;
    note_written(c, st);
    __builtin_memcpy(&c.last, &st, sizeof(st));
    c.valid = c.gr_busy = true;
    return true;
}

bool pipe_clear(FbDev* self, P::State& st, const P::Clear& cl) {
    Device& d = dev(self);
    Accel& a = *d.accel;
    PipeCtx& c = ctx(d);
    if (!a.pipe_state) c.valid = false;
    const bool masks = !(cl.mask & abi::kPipeClearNoMasks);
    Pb pb(d, 142 + 12 * P::kMaxTargets + kPipeLeaveWords);
    if (!pb.ok()) return no(d, "push buffer");
    samplecnt(pb, c, false); // clears add no samples
    Fb fb;
    if (!emit_fb(d, pb, st, fb)) return false;
    a.pipe_state = true;
    c.valid = false; // RT/zeta changed outside the draw diff
    uint32_t x0 = 0, y0 = 0, x1 = fb.w, y1 = fb.h;
    if (st.scissor_en) {
        const P::Rect& r = st.scissor;
        x0 = r.x < x1 ? r.x : x1, y0 = r.y < y1 ? r.y : y1;
        x1 = uint64_t{r.x} + r.w < x1 ? r.x + r.w : x1, y1 = uint64_t{r.y} + r.h < y1 ? r.y + r.h : y1;
    }
    if (x1 <= x0 || y1 <= y0) return true;
    pb.sq(k3d, 0x0ff4, (x1 - x0) << 16 | x0, (y1 - y0) << 16 | y0);
    uint32_t zs_mode = 0;
    if (st.zs.valid()) {
        if ((cl.mask & abi::kPipeClearDepth) && (!masks || st.ds.depth_write)) {
            pb.sq(k3d, 0x0d90, fu(cl.depth < 0.0f ? 0.0f : cl.depth > 1.0f ? 1.0f : cl.depth));
            zs_mode |= 1;
        }
        const uint8_t wm = masks ? st.ds.front.writemask : 0xff;
        if ((cl.mask & abi::kPipeClearStencil) && st.zs.fmt == PipeFmt::kZ24UnormS8Uint && wm) {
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
        pb.sq(k3d, 0x0d80, fu(cl.color[0]), fu(cl.color[1]), fu(cl.color[2]), fu(cl.color[3]));
        for (uint32_t i = 0; i < st.ncolor; ++i) {
            if (!st.color[i].valid()) continue;
            const uint8_t m = masks ? st.blend[i].color_mask : 0xf;
            const uint32_t mode = (m & 0xf) << 2;
            if (!mode && !(first && zs_mode)) continue;
            pb.sq(k3d, 0x19d0, mode | i << 6 | (first ? zs_mode : 0));
            first = false;
        }
    }
    if (first && zs_mode) pb.sq(k3d, 0x19d0, zs_mode);
    pb.sq(k3d, 0x10f8, 0);
    pb.sq(k3d, 0x0ff4, fb.w << 16, fb.h << 16);
    note_written(c, st);
    c.gr_busy = true;
    return true;
}

bool pipe_write(FbDev* self, uint64_t dst, const void* data, uint32_t bytes) {
    Device& d = dev(self);
    serialize_if_busy(d);
    m2mf_push(d, d.scanout_vram + dst, data, bytes);
    ctx(d).mem_dirty = ctx(d).tex_dirty = ctx(d).cp_tex_dirty = true;
    return true;
}

// Linear copy in 128 KiB lines (nvc0_m2mf_copy_linear).
bool pipe_copy(FbDev* self, uint64_t dst, uint64_t src, uint64_t bytes) {
    Device& d = dev(self);
    serialize_if_busy(d);
    uint64_t dva = kVmBase + d.scanout_vram + dst, sva = kVmBase + d.scanout_vram + src;
    while (bytes) {
        const uint32_t n = bytes < (1u << 17) ? static_cast<uint32_t>(bytes) : 1u << 17;
        Pb pb(d, 10);
        if (!pb.ok()) return false;
        pb.sq(kM2mf, 0x0238, hi(dva), lo(dva));
        pb.sq(kM2mf, 0x030c, hi(sva), lo(sva));
        pb.sq(kM2mf, 0x031c, n, 1);
        pb.sq(kM2mf, 0x0300, 0x100110);
        dva += n, sva += n, bytes -= n;
    }
    ctx(d).mem_dirty = ctx(d).tex_dirty = ctx(d).cp_tex_dirty = true;
    return true;
}

uint64_t pipe_tex_size(FbDev*, const P::Texture& t) {
    // Z32_S8_X24 has no VM view of its storage kind here
    if (!P::fmt_is_texture(t.fmt) || !tex_fmt(t.fmt).size || t.fmt == PipeFmt::kZ32FloatS8X24Uint || !t.levels || t.levels > 15) return 0;
    return align_up(tex_layout(t).size, 4096);
}

// Rows staged linearly in the CPU pool, then M2MF into the block-linear level (nvc0_m2mf_transfer_rect).
bool pipe_tex_write(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y,
                    uint32_t w, uint32_t h, const void* data) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    Level lv;
    const Layout ly = tex_layout(t, level, &lv);
    if (level >= t.levels || ly.size > t.mem.size || !w || !h) return false;
    const P::FmtInfo& fi = P::fmt_info(t.fmt);
    const uint32_t bx = fi.compressed ? x / 4 : x, by = fi.compressed ? y / 4 : y;
    const uint32_t nbx = fi.compressed ? (w + 3) / 4 : w, nby = fi.compressed ? (h + 3) / 4 : h;
    const uint32_t slices = ly.l3d ? lv.depth : ly.layers;
    if (layer >= slices || uint64_t{bx} + nbx > lv.nbx || uint64_t{by} + nby > lv.nby) return false;
    const uint32_t row = nbx * ly.cpp;
    const uint32_t rows_per = static_cast<uint32_t>(c.staging.seg_bytes()) / row; // segments are 256 KiB
    if (!rows_per) return false;
    serialize_if_busy(d);
    const uint64_t base = gpu_va(d, bl_base(t.fmt), t.mem) + lv.off + (ly.l3d ? 0 : uint64_t{layer} * ly.layer_stride);
    const auto* src = static_cast<const uint8_t*>(data);
    for (uint32_t done = 0; done < nby;) {
        const uint32_t n = nby - done < rows_per ? nby - done : rows_per;
        const uint32_t lines = n < 2047 ? n : 2047;
        uint64_t stage;
        if (!c.staging.alloc(d, uint64_t{row} * lines, 256, stage)) return false;
        for (uint64_t i = 0; i < uint64_t{row} * lines; i += 4) {
            uint32_t v = 0;
            __builtin_memcpy(&v, src + i, i + 4 <= uint64_t{row} * lines ? 4 : row * lines - i);
            d.vwr32(stage + i, abi::le32_to_cpu(v));
        }
        const uint64_t sva = kVmBase + stage;
        Pb pb(d, 24);
        if (!pb.ok()) return false;
        pb.sq(kM2mf, 0x0314, row);
        pb.sq(kM2mf, 0x0220, lv.tile, lv.nbx * ly.cpp, lv.nby, lv.depth, ly.l3d ? layer : 0);
        pb.sq(kM2mf, 0x030c, hi(sva), lo(sva));
        pb.sq(kM2mf, 0x0238, hi(base), lo(base));
        pb.sq(kM2mf, 0x034c, bx * ly.cpp, by + done);
        pb.sq(kM2mf, 0x031c, row, lines);
        pb.sq(kM2mf, 0x0300, 0x100010);
        src += uint64_t{row} * lines;
        done += lines;
    }
    c.tex_dirty = c.cp_tex_dirty = true;
    return true;
}

// M2MF from the block-linear level into the CPU pool, then CPU reads once the fence passed.
bool pipe_tex_read(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y,
                   uint32_t w, uint32_t h, void* data) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    Level lv;
    const Layout ly = tex_layout(t, level, &lv);
    if (level >= t.levels || ly.size > t.mem.size || !w || !h) return false;
    const P::FmtInfo& fi = P::fmt_info(t.fmt);
    const uint32_t bx = fi.compressed ? x / 4 : x, by = fi.compressed ? y / 4 : y;
    const uint32_t nbx = fi.compressed ? (w + 3) / 4 : w, nby = fi.compressed ? (h + 3) / 4 : h;
    const uint32_t slices = ly.l3d ? lv.depth : ly.layers;
    if (layer >= slices || uint64_t{bx} + nbx > lv.nbx || uint64_t{by} + nby > lv.nby) return false;
    const uint32_t row = nbx * ly.cpp;
    const uint32_t rows_per = static_cast<uint32_t>(c.staging.seg_bytes()) / row;
    if (!rows_per) return false;
    serialize_if_busy(d);
    const uint64_t base = gpu_va(d, bl_base(t.fmt), t.mem) + lv.off + (ly.l3d ? 0 : uint64_t{layer} * ly.layer_stride);
    auto* dst = static_cast<uint8_t*>(data);
    for (uint32_t done = 0; done < nby;) {
        const uint32_t n = nby - done < rows_per ? nby - done : rows_per;
        const uint32_t lines = n < 2047 ? n : 2047;
        const uint64_t bytes = uint64_t{row} * lines;
        uint64_t stage;
        if (!c.staging.alloc(d, bytes, 256, stage)) return false;
        const uint64_t dva = kVmBase + stage;
        {
            Pb pb(d, 24);
            if (!pb.ok()) return false;
            pb.sq(kM2mf, 0x0204, lv.tile, lv.nbx * ly.cpp, lv.nby, lv.depth, ly.l3d ? layer : 0);
            pb.sq(kM2mf, 0x0318, row);
            pb.sq(kM2mf, 0x030c, hi(base), lo(base));
            pb.sq(kM2mf, 0x0238, hi(dva), lo(dva));
            pb.sq(kM2mf, 0x0344, bx * ly.cpp, by + done);
            pb.sq(kM2mf, 0x031c, row, lines);
            pb.sq(kM2mf, 0x0300, 0x100100);
        }
        if (!fence_wait(d, fence_emit(d))) return false;
        for (uint64_t i = 0; i < bytes; i += 4) {
            const uint32_t v = abi::cpu_to_le32(d.vrd32(stage + i));
            __builtin_memcpy(dst + i, &v, i + 4 <= bytes ? 4 : bytes - i);
        }
        dst += bytes;
        done += lines;
    }
    return true;
}

// 2D surface setup (nvc0_2d_texture_set): pitch, or block-linear with the layer folded into the address.
bool surf_2d(Device& d, Pb& pb, uint32_t mthd, const P::Surface& s, uint32_t fmt) {
    Level lv;
    Layout ly;
    if (!surf_level(s, lv, ly)) return no(d, "blit surface level or size");
    if (s.pitch) {
        const uint64_t va = gpu_va(d, kVmBase, s.mem);
        pb.sq(k2d, mthd, fmt, 1);
        pb.sq(k2d, mthd + 0x14, s.pitch, s.width, s.height, hi(va), lo(va));
    } else {
        const uint64_t va = gpu_va(d, kVmBlBase, s.mem) + lv.off + (ly.l3d ? 0 : uint64_t{s.layer} * ly.layer_stride);
        pb.sq(k2d, mthd, fmt, 0, lv.tile, lv.depth, ly.l3d ? s.layer : 0);
        pb.sq(k2d, mthd + 0x18, lv.width, lv.height, hi(va), lo(va));
    }
    return true;
}

// Mirrored blits are not verified on Fermi hardware yet; gpu-srv splits or emulates them.
bool pipe_blit(FbDev* self, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
               abi::PipeFilter filter, bool mirror_x, bool mirror_y) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    const uint32_t df = tex_fmt(dst.fmt).rt, sf = tex_fmt(src.fmt).rt;
    if (!dr.w || !dr.h || !sr.w || !sr.h) return true;
    if (mirror_x || mirror_y) return no(d, "mirrored blit");
    if (!df || !sf || (df != sf && (nv::g80::noconv_2d(df) || nv::g80::noconv_2d(sf))))
        return no(d, "blit formats dst<<8|src", ev(dst.fmt) << 8 | ev(src.fmt));
    if (dr.w > 16384 || dr.h > 16384) return no(d, "blit size");
    serialize_if_busy(d);
    nv::g80::BlitSpan xs[2], ys[2];
    const bool near = filter == abi::PipeFilter::kNearest;
    const uint32_t nx = nv::g80::blit_axis(dr.x, dr.w, sr.x, sr.w, false, near, xs);
    const uint32_t ny = nv::g80::blit_axis(dr.y, dr.h, sr.y, sr.h, false, near, ys);
    Pb pb(d, 32 + 4 * 13);
    if (!pb.ok()) return no(d, "push buffer");
    if (!surf_2d(d, pb, 0x0200, dst, df) || !surf_2d(d, pb, 0x0230, src, sf)) return false;
    pb.imm(k2d, 0x02b8, 0);
    const bool single = src.fmt == PipeFmt::kR8Unorm || src.fmt == PipeFmt::kR16Float || src.fmt == PipeFmt::kR32Float;
    const bool premult = df != sf && single; // missing channels read as 0 (and alpha 1) like Mesa's eng2d path
    if (premult) pb.sq(k2d, 0x02a8, 0xffff0000, 5);
    const bool scaled = dr.w != sr.w || dr.h != sr.h;
    pb.imm(k2d, 0x088c, scaled && filter == abi::PipeFilter::kLinear ? 0x10 : 0);
    // destination rectangle, steps and source origin per span (32.32 halves); BLIT_SRC_Y_INT starts each blit
    const auto frac32 = [](int64_t v) { return static_cast<uint32_t>(v); };
    const auto int32 = [](int64_t v) { return static_cast<uint32_t>(static_cast<uint64_t>(v) >> 32); };
    for (uint32_t j = 0; j < ny; ++j)
        for (uint32_t i = 0; i < nx; ++i) {
            const nv::g80::BlitSpan &x = xs[i], &y = ys[j];
            pb.sq(k2d, 0x08b0, x.d0, y.d0, x.n, y.n, frac32(x.step), int32(x.step), frac32(y.step), int32(y.step),
                  frac32(x.o), int32(x.o), frac32(y.o), int32(y.o));
        }
    if (premult) pb.sq(k2d, 0x02ac, 3);
    if (!c.rt_written.push(dst.mem)) c.rt_written.clear();
    c.tex_dirty = c.gr_busy = true;
    return true;
}

// ---- queries (Mesa nvc0_query_hw.c) ----
// Occlusion interval: COUNTER_RESET at begin, a SAMPLECNT short report {sequence, count, time} (QUERY_GET 0x0100f002)
// at end, complete once the slot's first word holds the sequence. gpu-srv keeps one interval open at a time.
// Counter intervals: every draw while one is open gets a pair of long reports {u64 count, u64 time} around it; they
// No geometry or tessellation stages here: their counters stay 0; compute invocations are counted by the CPU.
} // namespace

struct HwQuery {
    gpu::Vec<QSlot> pend; // ended intervals whose reports are outstanding; counters: begin and end pairs
    QSlot open{};         // occlusion: the end report's slot
    bool active = false;
    bool fence = false, cpu = false;
    bool cs = false;   // kCsInvocations, counted by pipe_dispatch
    int8_t prims = -1; // counter: index into kQueryGetCounter
    uint32_t seq = 0;  // fence: its sequence once ended
    uint64_t total = 0;
};

namespace {

// QUERY_GET of the counters by kCounterType (nvc0_hw_query_begin, PIPE_QUERY_PIPELINE_STATISTICS)
constexpr uint32_t kQueryGetCounter[kCounters] = {
    0x09005002u,              // PRIMITIVES_GENERATED, stream 0
    0x00801002u, 0x01801002u, // VFETCH vertices, primitives
    0x02802002u,              // VP launches
    0x03806002u, 0x04806002u, // GP launches, primitives out
    0x07804002u, 0x08804002u, // RAST primitives before and after clipping
    0x0980a002u,              // ROP pixels (Mesa's ps_invocations; whether it counts invocations exactly is unverified)
};
constexpr uint32_t kQueryGetSamples = 0x0100f002u;

int counter_index(abi::PipeQueryType t) {
    for (uint32_t k = 0; k < kCounters; ++k)
        if (kCounterType[k] == t) return static_cast<int>(k);
    return -1;
}

HwQuery* hwq(P::Query* q) { return reinterpret_cast<HwQuery*>(q); }

bool query_get(Device& d, const QSlot& s, uint32_t get) {
    Pb pb(d, 5);
    if (!pb.ok()) return false;
    const uint64_t va = kVmBase + s.vram;
    pb.sq(k3d, 0x1b00, hi(va), lo(va), s.seq, get);
    return true;
}

bool report_done(Device& d, const QSlot& s, uint32_t& count) {
    if (s.fence) return count = 0, fence_done(d, s.seq);
    volatile uint32_t* p = d.cpu32(s.vram);
    if (abi::le32_to_cpu(p[0]) != s.seq) return false;
    count = abi::le32_to_cpu(p[1]);
    return true;
}

uint64_t report_count(Device& d, const QSlot& s) {
    volatile uint32_t* p = d.cpu32(s.vram);
    return abi::le32_to_cpu(p[0]) | uint64_t{abi::le32_to_cpu(p[1])} << 32;
}

bool slot_alloc(Device& d, PipeCtx& c, QSlot& s) {
    uint32_t n;
    for (size_t i = 0; i < c.qorphans.size();) {
        if (!report_done(d, c.qorphans[i], n)) {
            ++i;
            continue;
        }
        if (!c.qfree.push(c.qorphans[i].vram)) return false;
        c.qorphans[i] = c.qorphans.back();
        c.qorphans.pop();
    }
    if (c.qfree.empty()) {
        constexpr uint64_t kPage = 0x1000;
        const Mem m = d.alloc(d.cpu_heap, kPage, kPage);
        if (!m) return false;
        if (!c.qpages.push(m)) return d.cpu_heap.release(m.vram, m.size), false;
        for (uint64_t off = kPage; off; off -= 16)
            if (!c.qfree.push(m.vram + off - 16)) return false;
    }
    s.vram = c.qfree.back();
    c.qfree.pop();
    if (!++c.qseq) ++c.qseq;
    s.seq = c.qseq, s.fence = false;
    *d.cpu32(s.vram) = abi::cpu_to_le32(~s.seq); // not complete until the report lands
    return true;
}

// Report e (0 before, 1 after the draw) of each open counter interval; the pair joins it with the draw's fence
bool prims_report(Device& d, PipeCtx& c, const P::State& st, QSlot (&pq)[kCounters][2], uint32_t e) {
    for (uint32_t k = 0; k < kCounters; ++k) {
        HwQuery* h = c.prims[k];
        if (k < 1 ? !st.count_prims : !st.count_stats) continue;
        if (!h || (e && !pq[k][0].vram)) continue;
        if ((!e && !h->pend.reserve(h->pend.size() + 2)) || !slot_alloc(d, c, pq[k][e])) return no(d, "query report slot");
        if (!query_get(d, pq[k][e], kQueryGetCounter[k])) return no(d, "push buffer");
        if (!e) continue;
        pq[k][0].seq = pq[k][1].seq = next_seq(d), pq[k][0].fence = pq[k][1].fence = true;
        (void)h->pend.push(pq[k][0]), (void)h->pend.push(pq[k][1]); // reserved before the draw
    }
    return true;
}

P::Query* query_create(FbDev*, abi::PipeQueryType type, uint32_t stream) {
    using T = abi::PipeQueryType;
    if (stream) return nullptr;
    const int counter = counter_index(type);
    const bool cpu = type == T::kCsInvocations || type == T::kTcsPatches || type == T::kTesInvocations;
    if (type != T::kSamplesPassed && type != T::kFence && counter < 0 && !cpu) return nullptr;
    HwQuery* h = gpu::make<HwQuery>();
    if (h) h->fence = type == T::kFence, h->cpu = cpu, h->cs = type == T::kCsInvocations, h->prims = static_cast<int8_t>(counter);
    return reinterpret_cast<P::Query*>(h);
}

void query_destroy(FbDev* self, P::Query* q) {
    Device& d = dev(self);
    HwQuery* h = hwq(q);
    if (!h) return;
    if (!d.chan.lost && d.accel && d.accel->pipe) {
        PipeCtx& c = ctx(d);
        for (const QSlot& s : h->pend) (void)c.qorphans.push(s);
        if (c.cs_inv == h) c.cs_inv = nullptr;
        if (h->prims >= 0 && c.prims[h->prims] == h) c.prims[h->prims] = nullptr;
        else if (h->active && !h->fence && !h->cpu) (void)c.qfree.push(h->open.vram); // no report was requested
    }
    gpu::destroy(h);
}

bool query_begin(FbDev* self, P::Query* q) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    HwQuery* h = hwq(q);
    if (h->active) return no(d, "query open");
    if (h->cs) c.cs_inv = h;
    if (h->fence || h->cpu) return h->active = true;
    if (h->prims >= 0) {
        if (c.prims[h->prims]) return no(d, "counter query open");
        c.prims[h->prims] = h, h->active = true;
        return true;
    }
    if (!h->pend.reserve(h->pend.size() + 1) || !slot_alloc(d, c, h->open)) return no(d, "query report slot");
    Pb pb(d, 2);
    if (!pb.ok()) return (void)c.qfree.push(h->open.vram), no(d, "push buffer");
    pb.imm(k3d, 0x1530, 1); // COUNTER_RESET_SAMPLECNT
    h->active = true;
    return true;
}

bool query_end(FbDev* self, P::Query* q) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    HwQuery* h = hwq(q);
    if (!h->active) return false;
    if (h->fence) return h->seq = fence_emit(d), h->active = false, true;
    if (h->cs && c.cs_inv == h) c.cs_inv = nullptr;
    if (h->cpu) return h->active = false, true;
    if (h->prims >= 0) return c.prims[h->prims] = nullptr, h->active = false, true;
    Pb pb(d, 7);
    if (!pb.ok()) return false;
    const uint64_t va = kVmBase + h->open.vram;
    pb.sq(k3d, 0x1b00, hi(va), lo(va), h->open.seq, kQueryGetSamples);
    samplecnt(pb, c, false);
    h->active = false;
    (void)h->pend.push(h->open); // reserved at begin
    return true;
}

QueryState query_result(FbDev* self, P::Query* q, bool wait, uint64_t& value) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    HwQuery* h = hwq(q);
    if (h->cpu) return value = h->total, QueryState::kReady;
    if (h->fence) {
        if (h->seq && !fence_done(d, h->seq)) {
            if (!wait) return push_kick(d), QueryState::kPending;
            if (!fence_wait(d, h->seq)) return QueryState::kLost;
        }
        return value = 0, QueryState::kReady;
    }
    auto collect = [&] {
        uint32_t n, m;
        const bool pairs = h->prims >= 0;
        for (size_t i = 0; pairs && i + 1 < h->pend.size();) {
            if (!report_done(d, h->pend[i], n) || !report_done(d, h->pend[i + 1], m)) {
                i += 2;
                continue;
            }
            h->total += report_count(d, h->pend[i + 1]) - report_count(d, h->pend[i]);
            (void)c.qfree.push(h->pend[i].vram), (void)c.qfree.push(h->pend[i + 1].vram);
            // the last pair moves into the gap, keeping begin and end adjacent
            const size_t last = h->pend.size() - 2;
            h->pend[i] = h->pend[last], h->pend[i + 1] = h->pend[last + 1];
            h->pend.pop(), h->pend.pop();
        }
        for (size_t i = 0; !pairs && i < h->pend.size();) {
            if (!report_done(d, h->pend[i], n)) {
                ++i;
                continue;
            }
            h->total += n;
            (void)c.qfree.push(h->pend[i].vram);
            h->pend[i] = h->pend.back();
            h->pend.pop();
        }
        return h->pend.empty();
    };
    if (!collect()) {
        if (d.chan.lost) return QueryState::kLost; // the reports will not come
        if (!wait && h->prims >= 0 && !fence_done(d, h->pend.back().seq) && d.chan.seq < h->pend.back().seq)
            (void)fence_emit(d); // the reports' fence
        if (!wait) return push_kick(d), QueryState::kPending;
        if (!fence_wait(d, fence_emit(d))) return QueryState::kLost;
        if (!d.mmio.wait(2000 * kMsec, collect)) return d.fail("pipe: query report timeout"), QueryState::kLost;
    }
    value = h->total;
    return QueryState::kReady;
}

} // namespace

void pipe_cs_invocations(Device& d, uint64_t n) {
    if (ctx(d).cs_inv) ctx(d).cs_inv->total += n;
}

bool pipe_init(Device& d) {
    auto* c = gpu::make<PipeCtx>();
    if (!c) return d.fail("pipe: no memory");
    d.accel->pipe = c;
    c->aux = d.alloc(d.gpu_heap, kAuxBytes * P::kGfxStages, 0x100);
    c->ucb = d.alloc(d.gpu_heap, uint64_t{kCbMax} * kCbStages * P::kMaxCbufs, 0x100);
    c->cp_aux = d.alloc(d.gpu_heap, kCpAuxBytes, 0x100);
    if (!d.accel->code_heap.init(kCodeAccel, kCodeSize - kCodeAccel)) return d.fail("pipe: no memory");
    if (!c->aux || !c->ucb || !c->cp_aux || !c->staging.init(d, d.cpu_heap, kStagingShift, kStagingSegs))
        return d.fail("pipe: no vram");
    return true;
}

// Restores what the fixed-function draws expect after the pipe path programmed the 3D object.
void pipe_leave(Device& d, Pb& pb) {
    Accel& a = *d.accel;
    PipeCtx& c = ctx(d);
    emit_fixed_defaults(pb);
    pb.sq(k3d, 0x0c08, fu(0.0f), fu(1.0f));
    pb.sq(k3d, 0x193c, 0x2);
    pb.sq(k3d, 0x0dac, 0x1b02);
    pb.sq(k3d, 0x0db0, 0x1b02);
    pb.sq(k3d, 0x02ec, 0x60);
    pb.sq(k3d, 0x1510, 0);
    pb.sq(k3d, 0x1604, 0);
    pb.sq(k3d, 0x0210, 0);
    pb.sq(k3d, 0x037c, 1);
    for (uint32_t i = 1; i < 32; ++i) pb.sq(k3d, 0x1c00 + i * 0x10, 0);
    const uint64_t cbva = a.cb.va();
    pb.sq(k3d, 0x2380, cb::kSize, hi(cbva), lo(cbva));
    pb.imm(k3d, 0x2410, 1);
    pb.imm(k3d, 0x2490, 1);
    samplecnt(pb, c, false);
    a.pipe_state = false;
    c.valid = false;
}

void pipe_forget(Device& d, const Program* p) {
    PipeCtx& c = ctx(d);
    // A new program may reuse the address, so a pointer match must not skip SP_START_ID.
    if (c.last.vs == handle(const_cast<Program*>(p)) || c.last.fs == handle(const_cast<Program*>(p))) c.valid = false;
}

// GF100 limits as Mesa's nvc0_screen reports them; units are bounded by TEX_LIMITS (16 per stage).
void pipe_caps(FbDev*, abi::PipeCaps& c) {
    c.level = static_cast<uint32_t>(abi::PipeLevel::kSm4);
    c.features = abi::kPipeFeatVertexHw | abi::kPipeFeatFlowControl | abi::kPipeFeatVsTexture | abi::kPipeFeatInteger |
                 abi::kPipeFeatNpot | abi::kPipeFeatTex3d | abi::kPipeFeatTexCube | abi::kPipeFeatTexArray |
                 abi::kPipeFeatTexFloat | abi::kPipeFeatRtFloat | abi::kPipeFeatTexCompressed |
                 abi::kPipeFeatInstancing | abi::kPipeFeatIndepBlend | abi::kPipeFeatDepthClamp | abi::kPipeFeatShadow |
                 abi::kPipeFeatTexCubeArray | abi::kPipeFeatTexOffset | abi::kPipeFeatDualSrc;
    c.max_tex_size = c.max_cube_size = 16384, c.max_tex3d_size = 2048, c.max_layers = 2048;
    c.max_fs_units = c.max_vs_units = kHwUnits, c.max_targets = P::kMaxTargets, c.max_attribs = P::kMaxAttribs;
    c.max_varyings = 0x1f0 / 16, c.max_cbuf_vec4s = kCbMax / 16;
    c.max_vs_insts = c.max_fs_insts = c.max_temps = 0; // registers spill to local memory
    c.max_point_size = fu(63.0f), c.max_line_width = fu(10.0f);
    c.max_aniso = 16; // TSC MAX_ANISOTROPY up to 16 (make_tsc)
    c.features2 = abi::kPipeFeat2MirrorClamp; // TSC MIRROR_ONCE_CLAMP_TO_EDGE (make_tsc, Mesa nvc0)
    c.features2 |= abi::kPipeFeat2DepthBounds | abi::kPipeFeat2PipelineStats; // Mesa nvc0: depth_bounds_test, PIPELINE_STATISTICS
    c.features2 |= abi::kPipeFeat2FineDerivatives | abi::kPipeFeat2TargetReads;
    c.samples_bits = 32; // per report; intervals sum in 64 bits
    // Mesa nvc0 on Fermi: 1024 threads, 48 KiB shared (CACHE_SPLIT); storage buffers by the c[0] table of the
    // SM20 contract, no storage images yet
    c.features |= abi::kPipeFeatCompute;
    c.max_cs_threads = 1024, c.max_cs_size_x = 1024, c.max_cs_size_y = 1024, c.max_cs_size_z = 64;
    c.max_cs_shared = 48 * 1024, c.max_cs_storage_bufs = kSm20MaxBufs, c.max_cs_images = 0;
    c.point_size_gran = c.line_width_gran = fu(0.1f);
}

// Formats as this backend's draws, textures and vertex fetch accept them: colour targets of the TIC table (sRGB
// formats share the unorm entry without encoding, so they do not render), no texel buffers, no multisampling
uint32_t pipe_fmt_caps(FbDev*, PipeFmt f) {
    uint32_t c = vtx_fmt(f) ? abi::kFmtCapVertex : 0u;
    if (f == PipeFmt::kNone || f >= PipeFmt::kCount || !P::fmt_is_texture(f)) return c;
    const P::FmtInfo& fi = P::fmt_info(f);
    const TexFmt& t = tex_fmt(f);
    const bool integer = P::fmt_is_integer(f);
    if (t.size && !integer) c |= abi::kFmtCapFilter;
    const bool zs = t.zeta && f != PipeFmt::kZ32FloatS8X24Uint;
    const bool colour = t.rt && !fi.srgb && !fi.compressed && fi.kind != P::kDepth;
    if (zs || colour) c |= abi::kFmtCapRender;
    if (colour && !integer) c |= abi::kFmtCapBlend;
    return c;
}

void pipe_hook(Device& d) {
    FbDev& b = d.base;
    b.pipe_caps = pipe_caps;
    b.pipe_fmt_caps = pipe_fmt_caps;
    b.pipe_shader_create = [](FbDev* self, const gpu::shader::Module& ir) {
        return handle(program_create(dev(self), ir));
    };
    b.pipe_shader_destroy = [](FbDev* self, P::Shader* sh) { program_destroy(dev(self), prog(sh)); };
    b.pipe_draw = pipe_draw;
    b.pipe_clear = pipe_clear;
    b.pipe_write = pipe_write;
    b.pipe_copy = pipe_copy;
    b.pipe_blit = pipe_blit;
    b.pipe_tex_size = pipe_tex_size;
    b.pipe_tex_write = pipe_tex_write;
    b.pipe_2d_pitch = 128;
    b.pipe_tex_views = true;
    b.pipe_tex_read = pipe_tex_read;
    b.pipe_query_create = query_create;
    b.pipe_query_destroy = query_destroy;
    b.pipe_query_begin = query_begin;
    b.pipe_query_end = query_end;
    b.pipe_query_result = query_result;
    b.pipe_dispatch = pipe_dispatch;
}

} // namespace fb::nvf
