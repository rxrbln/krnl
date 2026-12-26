// VideoCore IV clears and blits drawn as rectangles
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/mem.h"
#include "drivers/bcm-vc4/pipe.h"
#include "drivers/bcm-vc4/texture.h"

namespace fb::vc4 {

namespace P = gpu::pipe;
namespace S = gpu::shader;

namespace {

// Vertex shader: position and texture coordinate; fragment shaders: constant 0, one sample
struct RectProgs {
    S::Module vs, fs[2];
    P::Shader *vs_obj = nullptr, *fs_obj[2] = {};
    // Opening the batch of a rectangle may take others first, which copy a target in or back
    P::State st[3];
    uint32_t depth = 0;
    uint32_t color[4] = {};
};
RectProgs* g_rect = nullptr;

struct Nested {
    RectProgs* r;
    explicit Nested(RectProgs* p) : r(p) {}
    ~Nested() { if (r) --r->depth; }
    Nested(const Nested&) = delete;
    Nested& operator=(const Nested&) = delete;
    P::State& st() const { return r->st[r->depth - 1]; }
};

bool build(RectProgs& r) {
    S::Module& v = r.vs;
    v.stage = S::Stage::kVertex;
    const uint32_t pos = v.input(S::Sem::kGeneric, 0), uv = v.input(S::Sem::kGeneric, 1);
    v.emit(S::Op::kMov, S::odst(v.output(S::Sem::kPosition)), S::isrc(pos));
    v.emit(S::Op::kMov, S::odst(v.output(S::Sem::kGeneric, 0)), S::isrc(uv));
    for (uint32_t i = 0; i < 2; ++i) {
        S::Module& f = r.fs[i];
        f.stage = S::Stage::kFragment;
        if (!i) {
            f.cbuf(0, 1);
            f.emit(S::Op::kMov, S::odst(f.output(S::Sem::kColor, 0)), S::csrc(0, 0));
        } else {
            f.sampler(0, S::TexTarget::k2D);
            const uint32_t in = f.input(S::Sem::kGeneric, 0), t = f.temp();
            S::Inst& s = f.emit(S::Op::kTex, S::rdst(t), S::isrc(in));
            s.unit = 0, s.target = S::TexTarget::k2D;
            f.emit(S::Op::kMov, S::odst(f.output(S::Sem::kColor, 0)), S::rsrc(t));
        }
        if (f.failed() || !(r.fs_obj[i] = shader_new(f))) return false;
    }
    return !v.failed() && (r.vs_obj = shader_new(v));
}

void drop(RectProgs* r) {
    if (!r) return;
    shader_free(r->vs_obj), shader_free(r->fs_obj[0]), shader_free(r->fs_obj[1]);
    gpu::destroy(r);
}

// Takes a state for a rectangle with fragment shader fs; Nested gives it back
RectProgs* rect(uint32_t fs) {
    if (!g_rect) {
        RectProgs* r = gpu::make<RectProgs>();
        if (!r || !build(*r)) return drop(r), nullptr;
        g_rect = r;
    }
    RectProgs& r = *g_rect;
    if (r.depth == sizeof r.st / sizeof r.st[0]) return nullptr;
    P::State& st = r.st[r.depth++];
    new (&st) P::State(); // in place: the state is too large for the stack
    st.vs = r.vs_obj, st.vs_ir = &r.vs, st.fs = r.fs_obj[fs], st.fs_ir = &r.fs[fs];
    st.rs.flags |= abi::kPipeRsClipHalfZ; // clip z is window z
    return &r;
}

// v: position in clip space (x, y, z, w) and texture coordinate of the four corners of a strip
bool draw_rect(P::State& st, const float (&v)[24]) {
    if (!batch_use(st)) return false; // before the vertices, which a flush would hand to the job before
    uint8_t* cpu = nullptr;
    uint32_t gpu = 0;
    if (!g_pipe.arena.alloc(*g_pipe.dev, sizeof v, 16, cpu, gpu)) return false;
    for (uint32_t i = 0; i < 24; ++i) abi::wr_le32(cpu + i * 4, __builtin_bit_cast(uint32_t, v[i]));
    st.vb[0].mem = {kSysBase + (gpu & (kRamEnd - 1)), sizeof v}, st.vb[0].stride = 24;
    st.attrib[0] = {0, 0, abi::PipeFmt::kR32G32B32A32Float, 0};
    st.attrib[1] = {1, 0, abi::PipeFmt::kR32G32Float, 16};
    st.nattrib = 2;
    P::Draw d;
    d.prim = abi::PipePrim::kTriangleStrip, d.count = 4;
    return draw_state(st, d);
}

// Depth and stencil move as the colours of the same words
P::Surface as_color(const P::Surface& s) {
    P::Surface c = s;
    if (!format(s.fmt).zs || s.pitch) return c;
    c.fmt = abi::PipeFmt::kR8G8B8A8Unorm;
    if (s.driver_zs) c.driver_zs = false, c.tiling = kColorTiling;
    return c;
}

// A surface as a texture whose only level is the surface; tw, th: its size
bool source(const P::Surface& s, P::Texture& t, uint32_t& tw, uint32_t& th) {
    t = {};
    t.mem = s.mem, t.fmt = s.fmt;
    const uint32_t cpp = format(s.fmt).cpp;
    tw = s.width, th = s.height;
    if (s.tiling == kColorTiling) {
        t.width = s.width, t.height = s.height, t.tiling = kColorTiling;
    } else if (s.pitch) {
        if (cpp != 4 || s.pitch % 4) return false;
        t.width = tw = s.pitch / 4, t.height = s.height, t.tiling = kRasterTexels;
    } else if (!s.driver_zs && s.target == abi::PipeTexTarget::k2D && !s.layer) {
        t.width = s.tex_width, t.height = s.tex_height, t.levels = s.levels, t.driver_layout = true;
        t.base_level = t.max_level = s.level;
    } else {
        return false;
    }
    return true;
}

} // namespace

bool shader_clear(const P::State& in, const P::Clear& c) {
    RectProgs* r = rect(0);
    if (!r) return false;
    const Nested use(r);
    P::State& st = use.st();
    const bool masks = !(c.mask & abi::kPipeClearNoMasks), depth = c.mask & abi::kPipeClearDepth;
    st.ncolor = in.ncolor, st.zs = in.zs, st.stencil = in.stencil;
    if (st.ncolor) st.color[0] = in.color[0];
    TargetKey color, zs;
    if (!batch_targets(st, color, zs)) return false;
    uint32_t w = ~0u, h = ~0u;
    const TargetKey* keys[2] = {&color, &zs};
    for (const TargetKey* k : keys)
        if (k->addr) w = k->w < w ? k->w : w, h = k->h < h ? k->h : h;
    st.vp = {0, 0, static_cast<float>(w), static_cast<float>(h), 0, 1};
    st.scissor_en = in.scissor_en, st.scissor = in.scissor;
    st.blend[0].color_mask = c.mask & abi::kPipeClearColor ? (masks ? in.blend[0].color_mask : 0xfu) : 0u;
    for (uint32_t k = 0; k < 4; ++k) r->color[k] = __builtin_bit_cast(uint32_t, c.color[k]);
    st.ds.depth_test = depth, st.ds.depth_func = abi::PipeCompare::kAlways;
    st.ds.depth_write = depth && (!masks || in.ds.depth_write);
    if (c.mask & abi::kPipeClearStencil) {
        st.ds.stencil = true;
        P::Stencil* side[2] = {&st.ds.front, &st.ds.back};
        for (P::Stencil* s : side) { // GL clears with the front's mask
            *s = {};
            s->func = abi::PipeCompare::kAlways, s->fail = s->zfail = s->zpass = abi::PipeStencilOp::kReplace;
            s->ref = c.stencil, s->writemask = masks ? in.ds.front.writemask : 0xffu;
        }
    }
    st.cb[1][0].cpu = reinterpret_cast<const uint8_t*>(r->color), st.cb[1][0].bytes = sizeof r->color;
    const float z = depth ? (c.depth > 0.0f ? (c.depth < 1.0f ? c.depth : 1.0f) : 0.0f) : 0.0f;
    const float v[24] = {-1, -1, z, 1, 0, 0, 1, -1, z, 1, 0, 0, -1, 1, z, 1, 0, 0, 1, 1, z, 1, 0, 0};
    return draw_rect(st, v);
}

bool draw_blit(const P::Surface& to, const P::Rect& dr, const P::Surface& from, const P::Rect& sr, abi::PipeFilter filter, bool mirror_x,
               bool mirror_y) {
    if (!to.valid() || !from.valid() || to.samples != 1 || from.samples != 1) return false;
    const bool zs = format(to.fmt).zs || format(from.fmt).zs;
    if (zs && (to.fmt != from.fmt || filter != abi::PipeFilter::kNearest)) return false;
    const P::Surface dst = as_color(to), src = as_color(from);
    if (!format(dst.fmt).target || !format(src.fmt).ok()) return false;
    RectProgs* r = rect(1);
    if (!r) return false;
    const Nested use(r);
    P::State& st = use.st();
    uint32_t tw = 0, th = 0;
    P::Texture& t = st.tex[1][0].tex;
    if (!source(src, t, tw, th)) return false;
    // linear images are read by address, without a filter
    if (t.tiling == kRasterTexels && filter != abi::PipeFilter::kNearest) return false;
    P::Sampler& smp = st.tex[1][0].samp;
    smp.wrap[0] = smp.wrap[1] = smp.wrap[2] = abi::PipeWrap::kClampToEdge;
    smp.min = smp.mag = filter, smp.mip = abi::PipeMipFilter::kNone;
    st.color[0] = dst, st.ncolor = 1;
    const float dw = static_cast<float>(dst.width), dh = static_cast<float>(dst.height);
    st.vp = {0, 0, dw, dh, 0, 1};
    st.scissor_en = true, st.scissor = dr;
    const float x0 = 2.0f * static_cast<float>(dr.x) / dw - 1.0f, x1 = 2.0f * static_cast<float>(dr.x + dr.w) / dw - 1.0f;
    const float y0 = 2.0f * static_cast<float>(dr.y) / dh - 1.0f, y1 = 2.0f * static_cast<float>(dr.y + dr.h) / dh - 1.0f;
    const float sw = static_cast<float>(tw), sh = static_cast<float>(th);
    float s0 = static_cast<float>(sr.x) / sw, s1 = static_cast<float>(sr.x + sr.w) / sw;
    float t0 = static_cast<float>(sr.y) / sh, t1 = static_cast<float>(sr.y + sr.h) / sh;
    if (mirror_x) { const float s = s0; s0 = s1, s1 = s; }
    if (mirror_y) { const float s = t0; t0 = t1, t1 = s; }
    const float v[24] = {x0, y0, 0, 1, s0, t0, x1, y0, 0, 1, s1, t0, x0, y1, 0, 1, s0, t1, x1, y1, 0, 1, s1, t1};
    return draw_rect(st, v);
}

} // namespace fb::vc4
