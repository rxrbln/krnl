// Transform, lighting, clipping and triangle setup for fixed-function 3D hardware
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pnv_profile.h"
#include "drivers/common/tnl.h"
#include "drivers/common/tnl_sse2.h"
#include "drivers/common/tnl_jit.h"
#include "drivers/common/x86_simd.h"

#include <initializer_list>

#include "core/mem.h"
#include "core/util/sw_fmt.h"
#include "drivers/fb_drv.h"

namespace fb::tnl {
namespace {

namespace pipe = gpu::pipe;
namespace fm = gpu::fmath;
using abi::PipePrim;
using abi::PipeTexGen;

constexpr uint32_t kBatchVerts = 3 * 512;
constexpr uint32_t kCache = 32;
constexpr uint64_t kNoKey = ~uint64_t{0}; // no vertex id
constexpr uint32_t kFrustum = 6, kPlanes = kFrustum + abi::kPipeFixedClipPlanes;
constexpr uint32_t kMaxPoly = 3 + kPlanes, kScratch = 2 * kPlanes; // every plane adds one vertex, creates two

// A transformed vertex, followed by s, t, r, q of every unit
struct TV {
    // linear in clip space
    float clip[4], eye[4];
    float color[2][4], second[2][4]; // front, back
    float fog;
    // derived
    float win[4]; // x, y, z, 1/w
    float psize;
    uint32_t code; // clip planes the vertex is outside of
    uint32_t argb[2], spec_rgb[2], fog8; // pre-packed colours and fog for store()
    bool edge, packed, color_unpacked;
};
constexpr uint32_t kLinear = __builtin_offsetof(TV, win) / sizeof(float);
static_assert(sizeof(TV) % sizeof(float) == 0);
constexpr uint32_t kHead = sizeof(Vertex) / sizeof(float), kMaxOut = kHead + 4 * abi::kPipeFixedUnits; // floats

float dot3(const float* a, const float* b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
float dot4(const float* a, const float* b) { return dot3(a, b) + a[3] * b[3]; }
void normalize(float* v) {
    const float l = dot3(v, v);
    if (l > 0.0f) {
        const float k = fm::rsqrt(l);
        v[0] *= k, v[1] *= k, v[2] *= k;
    }
}
void mul(const pipe::Mat4& a, const float* v, float* o) {
    if (simd::caps().dnow) {
        simd::mul4_3dnow(a.m, v, o);
        return;
    }
    for (uint32_t r = 0; r < 4; ++r) o[r] = a.m[r] * v[0] + a.m[4 + r] * v[1] + a.m[8 + r] * v[2] + a.m[12 + r] * v[3];
}
void mul3(const pipe::Mat4& a, const float* v, float* o) {
    if (simd::caps().dnow) {
        simd::mul3_3dnow(a.m, v, o);
        return;
    }
    for (uint32_t r = 0; r < 4; ++r) o[r] = a.m[r] * v[0] + a.m[4 + r] * v[1] + a.m[8 + r] * v[2] + a.m[12 + r];
}
bool identity(const pipe::Mat4& a) {
    const pipe::Mat4 one;
    for (uint32_t i = 0; i < 16; ++i)
        if (a.m[i] != one.m[i]) return false;
    return true;
}

// Source of one vertex attribute
struct Fetch {
    const uint8_t* base = nullptr; // nullptr: the current value
    uint64_t size = 0;
    uint32_t stride = 0, divisor = 0, bytes = 0, floats = 0; // floats: components when they are 32-bit floats
    abi::PipeFmt fmt = abi::PipeFmt::kNone;
    float value[4] = {0, 0, 0, 1};
};

struct Engine {
    FbDev* dev;
    Tris tris; // FbDev::draw_tris or the stand-in of the draw, which takes no direct sink
    const pipe::State* st;
    const pipe::Fixed* ff;
    const pipe::Draw* d;
    Cursor* at;

    uint32_t units, unit_mask;
    uint32_t vstride, ostride; // floats of a TV and of an output vertex
    uint32_t flags;            // raster flags
    uint32_t codes;            // clip planes in use
    bool lit, two_side, sum, need_eye, need_normal, need_texgen, atten_psize, half_z, sprites, fast_shade;
    const pipe::State* last_st = nullptr;
    const pipe::Fixed* last_ff = nullptr;
    FbDev* last_dev = nullptr;
    uint32_t g_fixed = 0, g_matrix = 0, g_vertex = 0, g_vp = 0;
    float const_color[4] = {1, 1, 1, 1};
    uint32_t const_argb = 0xffffffffu;
    bool direct_rgba8 = false, direct_bgra8 = false;
    float sx, cx, sy, cy, sz, cz, zunit;
    float eff_cx = 0, eff_cy = 0, eff_sz = 0, eff_cz = 0;
    float lim[4]; // x from, to, y from, to: the part of the view volume that is drawn, normalized
    float range[4];      // x from, to, y from, to: pixels the device takes (FbDev::tnl_coord_min, max) within the guard
    bool limited = false; // points and lines can reach beyond range
    simd::VpSimd vp_simd;
#if defined(__x86_64__) && defined(__SSE2__)
    PackedViewport packed_vp;
#endif
    mvp_jit::ProjKernel transform4 = nullptr;
    uint32_t transform_first = 0, transform_mask = 0;
    bool transform_valid = false;
    alignas(16) float transform_vp[16];
    alignas(16) float transform_clip[16];
    alignas(16) float transform_win[16];
    bool direct_baked_xy = false, direct_baked_z = false, direct_simple_uv = false, direct_no_repeat = false, direct_nothing = false;
    float point_size, clamped_psize, line_width;
    bool aa_lines = false, aa_points = false; // smooth lines and points as alpha ramps (coverage_alpha())
    uint32_t clamped_psize_bits = 0x3f800000u;
    pipe::Mat4 mvp;
    float nm[9]; // columns
    Fetch pos, normal, color, second, fog, tex[abi::kPipeFixedUnits], material[abi::kPipeMatSlots];
    uint32_t vmat; // material slots read from vertices
    bool tex_id[abi::kPipeFixedUnits];
    struct Lamp {
        uint32_t index;
        float dir[3], half[3], spot[3]; // dir, half: directional lights only
    } lamp[abi::kPipeFixedLights];
    uint32_t lamps;

    gpu::Vec<float> vtx; // kCache shaded vertices, then kScratch from clipping
    uint64_t key[kCache];
    uint32_t next, scratch;
    gpu::Vec<float> out;
    uint32_t nout;
    bool fill; // kind of the triangles in out
    bool back, outline_back; // the facing of the out triangles, of the polygon whose outline or vertices are drawn
    uint32_t extra; // work beyond one unit per vertex
    bool ok;
    DirectSink sink;
    bool direct;

    TV* slot(uint32_t i) { return reinterpret_cast<TV*>(vtx.data() + size_t{i} * vstride); }
    float* tc(TV* v) const { return reinterpret_cast<float*>(v + 1); }
    const float* tc(const TV* v) const { return reinterpret_cast<const float*>(v + 1); }

    void note(const char* mode) const {
        if (dev->mode_missing) dev->mode_missing(dev, mode);
    }

    Fetch source(uint32_t location) const;
    void load(const Fetch& f, uint32_t id, float* o) const;
    bool setup();
    void shade(uint32_t id, TV* v);
    void shade_fast(uint32_t id, TV* v);
    void light(TV* v, const float* n, const float* color, const float (*vm)[4]) const;
    void texgen(TV* v, const float* obj, const float* n) const;
    float dist(const TV* v, uint32_t plane) const;
    void window(TV* v) const;
    void pack(TV* v) const;
    void finish(TV* v);
    TV* get(uint32_t id, uint32_t (&pin)[3], uint32_t k);

    bool flush();
    void store(float* o, TV* v, uint32_t face, TV* flat, float offset) const;
    void emit_direct_tri(TV* v0, TV* v1, TV* v2, uint32_t face, TV* flat, float offset);
    void kind(bool filled);
    float* append();
    TV* lerp(TV* a, TV* b, float t);
    void tri(uint32_t a, uint32_t b, uint32_t c, uint32_t edges, uint32_t prov);
    void polygon(TV* const* v, const uint8_t* fl, uint32_t n, TV* prov);
    void line_prim(uint32_t a, uint32_t b);
    void line(TV* a, TV* b, uint32_t face, float offset, TV* flat);
    void quad(const float (&corner)[4][kMaxOut]);
    void cut_tri(const float* a, const float* b, const float* c);
    void point_prim(uint32_t a);
    void point(TV* v, uint32_t face, float offset, TV* flat);
    void tri_out(const float* a, const float* b, const float* c);
    void smooth_piece(const float* s, const float* e);
    void smooth_point(TV* v, uint32_t face, float offset, TV* flat);

    uint32_t index(uint32_t i, bool& restart) const;
    void end_strip();
    void put(uint32_t id, bool last);
    Result run(uint32_t& budget);
};

Fetch Engine::source(uint32_t location) const {
    Fetch f;
    for (uint32_t i = 0; i < 4; ++i) f.value[i] = fm::from_bits(st->attrib_value[location][i]);
    for (uint32_t i = 0; i < st->nattrib; ++i) {
        const pipe::Attrib& a = st->attrib[i];
        if (a.location != location) continue;
        const pipe::VertexBuffer& vb = st->vb[a.slot];
        const pipe::FmtInfo& fi = pipe::fmt_info(a.fmt);
        if (!vb.mem.size || a.offset > vb.mem.size) continue;
        f.base = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(vb.mem.vram)) + a.offset;
        f.size = vb.mem.size - a.offset, f.stride = vb.stride, f.divisor = vb.divisor;
        f.fmt = a.fmt, f.bytes = fi.bytes;
        f.floats = fi.kind == pipe::kFloat && fi.bytes == fi.comps * 4u ? fi.comps : 0;
    }
    return f;
}

void Engine::load(const Fetch& f, uint32_t id, float* o) const {
    if (!f.base) return (void)__builtin_memcpy(o, f.value, 16);
    const uint32_t e = f.divisor ? d->base_instance + at->instance / f.divisor : id;
    const uint64_t off = uint64_t{e} * f.stride;
    const uint8_t* p = f.size >= f.bytes && off <= f.size - f.bytes ? f.base + off : nullptr;
    if (f.floats) {
        if (!p) {
            o[0] = o[1] = o[2] = 0.0f, o[3] = 1.0f;
            return;
        }
        for (uint32_t i = 0; i < f.floats; ++i) o[i] = gpu::sw::ldf(p + 4 * i);
        for (uint32_t i = f.floats; i < 3u; ++i) o[i] = 0.0f;
        if (f.floats < 4u) o[3] = 1.0f;
        return;
    }
    o[0] = o[1] = o[2] = 0.0f, o[3] = 1.0f;
    if (!p) return;
    uint32_t raw[4];
    gpu::sw::fetch_attr(f.fmt, p, raw);
    const uint8_t kind = pipe::fmt_info(f.fmt).kind;
    for (uint32_t i = 0; i < 4; ++i)
        o[i] = kind == pipe::kUint ? static_cast<float>(raw[i])
               : kind == pipe::kSint ? static_cast<float>(static_cast<int32_t>(raw[i])) : fm::from_bits(raw[i]);
}

// Whether the alpha of the primary colour reaches the blended output as a factor (texture environments that replace
// or modulate it, no scale): smooth primitives then draw their coverage (GL 2.1 section 3.12) as vertex alpha
bool coverage_alpha(const pipe::State& st) {
    if (!st.ncolor || !st.blend[0].enable || !st.ff) return false;
    using Op = abi::PipeEnvOp;
    using Src = abi::PipeEnvSrc;
    const uint32_t mask = tex_units(st);
    bool carried = true; // the previous alpha is the primary's times a factor
    for (uint32_t u = 0; u < abi::kPipeFixedUnits; ++u) {
        if (!(mask >> u & 1u)) continue;
        const abi::PipeTexEnv& e = st.ff->unit[u].env;
        auto carrier = [&](uint32_t i) {
            const auto src = static_cast<Src>(e.src_a[i]);
            return (src == Src::kPrimary || (src == Src::kPrevious && carried)) && e.operand_a[i] == static_cast<uint32_t>(abi::PipeEnvOperand::kAlpha);
        };
        auto other = [&](uint32_t i) { return static_cast<Src>(e.src_a[i]) != Src::kPrimary && static_cast<Src>(e.src_a[i]) != Src::kPrevious; };
        const auto op = static_cast<Op>(e.op_a);
        if (e.shift_a) return false;
        if (op == Op::kReplace) carried = carrier(0);
        else if (op == Op::kModulate) carried = (carrier(0) && other(1)) || (carrier(1) && other(0));
        else return false;
        if (!carried) return false;
    }
    return carried;
}

bool Engine::setup() {
    const bool same = st == last_st && ff == last_ff && dev == last_dev;
    last_st = st, last_ff = ff, last_dev = dev;
    const bool d_fixed = !same || !st->gen_fixed || st->gen_fixed != g_fixed;
    const bool d_matrix = !same || !st->gen_matrix || st->gen_matrix != g_matrix;
    const bool d_vertex = !same || !st->gen_vertex || st->gen_vertex != g_vertex;
    const bool d_vp = !same || !st->gen_vp || st->gen_vp != g_vp;

    if (d_fixed) {
        const abi::PipeTexGen kOff = PipeTexGen::kOff;
        unit_mask = tex_units(*st), units = unit_mask ? 32u - static_cast<uint32_t>(__builtin_clz(unit_mask)) : 0u;
        vstride = sizeof(TV) / sizeof(float) + units * 4u, ostride = kHead + units * 4u;
        flags = st->rs.flags, half_z = flags & abi::kPipeRsClipHalfZ, sprites = flags & abi::kPipeRsPointSprite;
        lit = ff->light_flags & abi::kPipeLtEnable, two_side = lit && (flags & abi::kPipeRsTwoSide);
        sum = pipe::color_sum(*ff);
        codes = ((1u << kFrustum) - 1u) | st->rs.clip_mask << kFrustum;
        const bool attenuate = ff->point_atten[1] != 0.0f || ff->point_atten[2] != 0.0f;
        const bool fog_eye = ff->fog != abi::PipeFog::kOff && !(ff->frag_flags & abi::kPipeFragFogCoord);
        need_eye = lit || fog_eye || st->rs.clip_mask || attenuate, need_normal = lit, need_texgen = false;
        atten_psize = ff->point_atten[0] != 1.0f || ff->point_atten[1] != 0.0f || ff->point_atten[2] != 0.0f;
        for (uint32_t u = 0; u < units; ++u) {
            tex_id[u] = identity(ff->unit[u].matrix);
            if (!tex_id[u]) need_texgen = true;
            for (PipeTexGen g : ff->unit[u].gen) {
                if (g != kOff) need_texgen = true;
                need_eye |= g != kOff && g != PipeTexGen::kObjectLinear && g != PipeTexGen::kNormal;
                need_normal |= g >= PipeTexGen::kSphere;
            }
        }
        lamps = 0;
        for (uint32_t i = 0; lit && i < abi::kPipeFixedLights; ++i) {
            if (!(ff->lights >> i & 1u)) continue;
            const abi::PipeLight& l = ff->light[i];
            Lamp& p = lamp[lamps++];
            p.index = i;
            for (uint32_t k = 0; k < 3; ++k) p.dir[k] = l.position[k], p.spot[k] = l.spot_dir[k];
            normalize(p.dir), normalize(p.spot);
            for (uint32_t k = 0; k < 3; ++k) p.half[k] = p.dir[k] + (k == 2 ? 1.0f : 0.0f);
            normalize(p.half);
        }
        vmat = lit ? ff->track / abi::kPipeMatVertex : 0u;
        g_fixed = st->gen_fixed;
    }

    if (d_matrix) {
        for (uint32_t c = 0; c < 4; ++c) mul(ff->projection, ff->modelview.m + 4 * c, mvp.m + 4 * c);
        if (need_normal) {
            // inverse transpose of the upper 3x3: the cofactors over the determinant
            const float* m = ff->modelview.m;
            for (uint32_t c = 0; c < 3; ++c) {
                const uint32_t c1 = (c + 1) % 3 * 4, c2 = (c + 2) % 3 * 4;
                for (uint32_t r = 0; r < 3; ++r) {
                    const uint32_t r1 = (r + 1) % 3, r2 = (r + 2) % 3;
                    nm[c * 3 + r] = m[c1 + r1] * m[c2 + r2] - m[c1 + r2] * m[c2 + r1];
                }
            }
            const float det = m[0] * nm[0] + m[1] * nm[1] + m[2] * nm[2];
            float k = det != 0.0f ? 1.0f / det : 1.0f;
            if (ff->light_flags & abi::kPipeLtRescaleNormal) { // by the last row of the inverse
                const float l = dot3(nm + 6, nm + 6);
                if (l > 0.0f) k = fm::rsqrt(l) * (k < 0.0f ? -1.0f : 1.0f);
            }
            for (float& n : nm) n *= k;
        }
        g_matrix = st->gen_matrix;
    }

    if (d_vertex) {
        pos = source(abi::kFixedPosition), normal = source(abi::kFixedNormal), color = source(abi::kFixedColor);
        second = source(abi::kFixedSecondary), fog = source(abi::kFixedFogCoord);
        for (uint32_t u = 0; u < units; ++u) tex[u] = source(abi::kFixedTexCoord + u);
        for (uint32_t i = 0; i < abi::kPipeMatSlots; ++i)
            if (vmat >> i & 1u) material[i] = source(abi::kFixedMaterial[i]);
        for (uint32_t k = 0; k < 4u; ++k) const_color[k] = fm::clamp(color.value[k], 0.0f, 1.0f);
        auto u8 = [](float x) { return x > 0.0f ? static_cast<uint32_t>(static_cast<int32_t>(fm::min(x, 1.0f) * 255.0f + 0.5f)) : 0u; };
        const_argb = u8(const_color[3]) << 24 | u8(const_color[0]) << 16 | u8(const_color[1]) << 8 | u8(const_color[2]);
        direct_rgba8 = color.base && color.fmt == abi::PipeFmt::kR8G8B8A8Unorm;
        direct_bgra8 = color.base && color.fmt == abi::PipeFmt::kB8G8R8A8Unorm;
        g_vertex = st->gen_vertex;
    }

    if (d_vp) {
        const pipe::Viewport& vp = st->vp;
        sx = vp.w * 0.5f, cx = vp.x + sx, sy = vp.h * 0.5f, cy = vp.y + sy;
        sz = half_z ? vp.zfar - vp.znear : (vp.zfar - vp.znear) * 0.5f, cz = half_z ? vp.znear : (vp.zfar + vp.znear) * 0.5f;
        const pipe::Surface& target = st->ncolor && st->color[0].valid() ? st->color[0] : st->zs;
        const float size[2] = {static_cast<float>(target.width), static_cast<float>(target.height)};
        limited = false;
        for (uint32_t i = 0; i < 2; ++i) { // the hardware has a limited range of coordinates
            const float s = i ? sy : sx;
            float& c = i ? cy : cx;
            const float from = fm::max(-kGuard, dev->tnl_coord_min), to = fm::max(from, fm::min(size[i] + kGuard, dev->tnl_coord_max));
            range[2 * i] = from, range[2 * i + 1] = to;
            limited |= dev->tnl_coord_min > -kPointReach || dev->tnl_coord_max < size[i] + kPointReach;
            if (s == 0.0f) c = fm::clamp(c, from, to);
            float lo = s != 0.0f ? (from - c) / s : -1.0f, hi = s != 0.0f ? (to - c) / s : 1.0f;
            if (lo > hi) {
                const float t = lo;
                lo = hi, hi = t;
            }
            // A view volume beyond the range shrinks to the nearer bound, so that degenerate vertices stay within it too
            lim[2 * i] = fm::max(lo, fm::min(hi, -1.0f)), lim[2 * i + 1] = fm::min(hi, fm::max(lo, 1.0f));
        }
        // two steps, one can round to the same stored value
        zunit = st->zs.fmt == abi::PipeFmt::kZ16Unorm ? 2.0f / 65536.0f : 2.0f / 16777216.0f;
        point_size = st->rs.point_size, clamped_psize = fm::clamp(point_size, ff->point_min, ff->point_max);
        clamped_psize_bits = fm::bits(clamped_psize);
        line_width = fm::max(fm::round_even(st->rs.line_width), 1.0f);
        if (flags & abi::kPipeRsLineSmooth) note("smooth lines");
        if (flags & abi::kPipeRsDepthClamp) note("depth clamp");
        vp_simd = {{lim[0], lim[2]}, {lim[1], lim[3]}, {sx, sy}, {cx, cy}, {half_z ? 0.0f : -1.0f, 1.0f}, {sz, cz}, {1e-20f, 1e-20f}};
        g_vp = st->gen_vp;
    }

    aa_lines = (flags & abi::kPipeRsLineSmooth) && coverage_alpha(*st);
    aa_points = (flags & abi::kPipeRsPointSmooth) && !sprites && coverage_alpha(*st);

    fast_shade = !need_eye && !need_normal && !lit && !need_texgen && !atten_psize &&
                 ff->fog == abi::PipeFog::kOff && !st->edge.on && !st->rs.clip_mask &&
                 (pos.floats == 2u || pos.floats == 3u) && !sum && !two_side;

    for (uint64_t& k : key) k = kNoKey;
    next = scratch = nout = extra = 0, ok = fill = true, direct = back = outline_back = false;
    direct_baked_xy = direct_baked_z = direct_simple_uv = direct_no_repeat = direct_nothing = false;
    if (dev->draw_begin && tris == dev->draw_tris && d->prim >= PipePrim::kTriangles &&
        st->rs.poly_front == abi::PipePolyMode::kFill && st->rs.poly_back == abi::PipePolyMode::kFill &&
        st->rs.cull != abi::PipeCull::kFrontAndBack) {
        bool nothing = false, failed = false;
        direct = dev->draw_begin(dev, *st, true, sink, nothing, failed);
        if (failed) return ok = false, false;
        if (nothing) return direct_nothing = true, true;
    }
    if (direct) {
        const bool any_offset = (flags & (abi::kPipeRsOffsetFill | abi::kPipeRsOffsetLine | abi::kPipeRsOffsetPoint)) != 0u;
        direct_baked_xy = true;
        direct_baked_z = !any_offset;
        eff_cx = cx + sink.x_bias, eff_cy = cy + sink.y_bias;
        eff_sz = direct_baked_z ? sz * sink.zscale : sz;
        eff_cz = direct_baked_z ? cz * sink.zscale : cz;
        direct_simple_uv = !need_texgen;
        direct_no_repeat = true;
        for (uint32_t s = 0; s < sink.stages; ++s) {
            const uint32_t u = sink.unit[s];
            if ((tex[u].base && (tex[u].floats == 0u || tex[u].floats > 3u)) || !tex_id[u] ||
                (!tex[u].base && tex[u].value[3] != 1.0f))
                direct_simple_uv = false;
            if (sink.repeat[s][0] || sink.repeat[s][1]) direct_no_repeat = false;
        }
    } else {
        eff_cx = cx, eff_cy = cy, eff_sz = sz, eff_cz = cz;
    }
    transform_valid = false;
    transform4 = jit_transform && fast_shade && d->count >= 4 && pos.base &&
                 pos.floats == 3 && !pos.divisor ? mvp_jit::lookup_proj(pos.stride) : nullptr;
    if (transform4) {
        const float vp16[16] = {
            lim[0], lim[2], half_z ? 0.0f : -1.0f, 0.0f,
            lim[1], lim[3], 1.0f, 1.0f,
            sx, sy, eff_sz, 0.0f,
            eff_cx, eff_cy, eff_cz, 0.0f,
        };
        __builtin_memcpy(transform_vp, vp16, sizeof(vp16));
    }
#if defined(__x86_64__) && defined(__SSE2__)
    if ((simd_transform || jit_transform) && fast_shade)
        packed_vp = PackedViewport{{lim[0], lim[2], half_z ? 0.0f : -1.0f, 0.0f}, {lim[1], lim[3], 1.0f, 1.0f},
                     {sx, sy, eff_sz, 0.0f}, {eff_cx, eff_cy, eff_cz, 0.0f}};
#endif
    vp_simd.bias[0] = eff_cx, vp_simd.bias[1] = eff_cy;
    vp_simd.z_sb[0] = eff_sz, vp_simd.z_sb[1] = eff_cz;
    const size_t nv = size_t{kCache + kScratch} * vstride, no = size_t{kBatchVerts} * ostride;
    return (vtx.size() >= nv || vtx.resize(nv)) && (out.size() >= no || out.resize(no));
}

// GL 2.1 section 2.14.1 for one or both faces
void Engine::light(TV* v, const float* n, const float* vc, const float (*vm)[4]) const {
    const float eye_w = v->eye[3] != 0.0f ? 1.0f / v->eye[3] : 1.0f;
    const float e[3] = {v->eye[0] * eye_w, v->eye[1] * eye_w, v->eye[2] * eye_w};
    float view[3] = {-e[0], -e[1], -e[2]};
    const bool local = ff->light_flags & abi::kPipeLtLocalViewer;
    if (local) normalize(view);
    const abi::PipeMaterial* m = ff->mat;
    const float* mat[2][4];
    for (uint32_t f = 0; f < 2; ++f) {
        const float* own[4] = {m[f].ambient, m[f].diffuse, m[f].specular, m[f].emission};
        for (uint32_t k = 0; k < 4; ++k)
            mat[f][k] = vmat >> (4 * f + k) & 1u ? vm[4 * f + k] : ff->track >> (4 * f + k) & 1u ? vc : own[k];
        for (uint32_t c = 0; c < 3; ++c) v->color[f][c] = mat[f][3][c] + ff->ambient[c] * mat[f][0][c], v->second[f][c] = 0.0f;
        v->color[f][3] = mat[f][1][3], v->second[f][3] = 0.0f;
    }
    float spec[2][3] = {};
    for (uint32_t i = 0; i < lamps; ++i) {
        const Lamp& p = lamp[i];
        const abi::PipeLight& l = ff->light[p.index];
        float dir[3] = {p.dir[0], p.dir[1], p.dir[2]}, k = 1.0f;
        if (l.position[3] != 0.0f) {
            const float iw = 1.0f / l.position[3];
            for (uint32_t c = 0; c < 3; ++c) dir[c] = l.position[c] * iw - e[c];
            const float dd = dot3(dir, dir), dist = fm::sqrt(dd);
            if (dist > 0.0f)
                for (float& c : dir) c /= dist;
            const float a = l.attenuation[0] + l.attenuation[1] * dist + l.attenuation[2] * dd;
            k = a > 0.0f ? 1.0f / a : 1.0f;
        }
        if (l.spot_cos != -1.0f) {
            const float sd = -dot3(dir, p.spot);
            if (sd < l.spot_cos) continue;
            if (l.spot_exponent != 0.0f) k *= fm::pow(fm::max(sd, 0.0f), l.spot_exponent);
        }
        float half[3] = {p.half[0], p.half[1], p.half[2]};
        if (local || l.position[3] != 0.0f) {
            for (uint32_t c = 0; c < 3; ++c) half[c] = dir[c] + (local ? view[c] : c == 2 ? 1.0f : 0.0f);
            normalize(half);
        }
        const float ndl = dot3(n, dir), ndh = dot3(n, half);
        for (uint32_t f = 0; f < (two_side ? 2u : 1u); ++f) {
            const float nl = fm::max(f ? -ndl : ndl, 0.0f), nh = f ? -ndh : ndh, sh = vmat >> 8 & 1u ? vm[8][f] : m[f].shininess;
            for (uint32_t c = 0; c < 3; ++c)
                v->color[f][c] += k * (l.ambient[c] * mat[f][0][c] + nl * l.diffuse[c] * mat[f][1][c]);
            if (!(nl > 0.0f) || !(nh > 0.0f)) continue;
            const float s = k * (sh > 0.0f ? fm::pow(nh, sh) : 1.0f);
            for (uint32_t c = 0; c < 3; ++c) spec[f][c] += s * l.specular[c] * mat[f][2][c];
        }
    }
    const bool sep = ff->light_flags & abi::kPipeLtSepSpecular;
    for (uint32_t f = 0; f < 2; ++f)
        for (uint32_t c = 0; c < 3; ++c) (sep ? v->second : v->color)[f][c] += spec[f][c];
    // clamped before interpolation (GL 2.1 section 2.14.6)
    for (uint32_t f = 0; f < 2; ++f)
        for (uint32_t c = 0; c < 4; ++c)
            v->color[f][c] = fm::clamp(v->color[f][c], 0.0f, 1.0f), v->second[f][c] = fm::clamp(v->second[f][c], 0.0f, 1.0f);
}

// GL 2.1 section 2.11.4, then the texture matrix
void Engine::texgen(TV* v, const float* obj, const float* n) const {
    float refl[3], sphere[2];
    bool have = false;
    for (uint32_t u = 0; u < units; ++u) {
        const pipe::FixedUnit& t = ff->unit[u];
        float* c = tc(v) + 4 * u;
        for (uint32_t k = 0; k < 4; ++k) {
            const PipeTexGen g = t.gen[k];
            if (g == PipeTexGen::kOff) continue;
            if ((g == PipeTexGen::kSphere || g == PipeTexGen::kReflection) && !have) {
                float e[3] = {v->eye[0], v->eye[1], v->eye[2]};
                normalize(e);
                const float two = 2.0f * dot3(n, e);
                for (uint32_t i = 0; i < 3; ++i) refl[i] = e[i] - two * n[i];
                const float z = refl[2] + 1.0f, l = refl[0] * refl[0] + refl[1] * refl[1] + z * z;
                const float m = l > 0.0f ? 0.5f * fm::rsqrt(l) : 0.0f;
                sphere[0] = refl[0] * m + 0.5f, sphere[1] = refl[1] * m + 0.5f, have = true;
            }
            switch (g) {
            case PipeTexGen::kObjectLinear: c[k] = dot4(obj, t.plane[k]); break;
            case PipeTexGen::kEyeLinear: c[k] = dot4(v->eye, t.plane[k]); break;
            case PipeTexGen::kSphere: c[k] = k < 2 ? sphere[k] : c[k]; break;
            case PipeTexGen::kReflection: c[k] = k < 3 ? refl[k] : c[k]; break;
            case PipeTexGen::kNormal: c[k] = k < 3 ? n[k] : c[k]; break;
            default: break;
            }
        }
        if (tex_id[u]) continue;
        const float in[4] = {c[0], c[1], c[2], c[3]};
        mul(t.matrix, in, c);
    }
}

void Engine::shade(uint32_t id, TV* v) {
    float obj[4], n[4] = {0, 0, 1, 0}, c[4];
    load(pos, id, obj);
    if (pos.floats == 3u) {
        mul3(mvp, obj, v->clip);
        if (need_eye) mul3(ff->modelview, obj, v->eye);
        else v->eye[0] = v->eye[1] = v->eye[2] = v->eye[3] = 0.0f;
    } else {
        mul(mvp, obj, v->clip);
        if (need_eye) mul(ff->modelview, obj, v->eye);
        else v->eye[0] = v->eye[1] = v->eye[2] = v->eye[3] = 0.0f;
    }
    if (need_normal) {
        load(normal, id, c);
        for (uint32_t r = 0; r < 3; ++r) n[r] = nm[r] * c[0] + nm[3 + r] * c[1] + nm[6 + r] * c[2];
        if (ff->light_flags & abi::kPipeLtNormalize) normalize(n);
    }
    load(color, id, c);
    if (lit) {
        float vm[abi::kPipeMatSlots][4];
        for (uint32_t m = vmat; m; m &= m - 1) {
            const auto i = static_cast<uint32_t>(__builtin_ctz(m));
            load(material[i], id, vm[i]);
        }
        light(v, n, c, vm);
    } else {
        const uint32_t faces = two_side ? 2u : 1u;
        float s[4] = {};
        if (sum) load(second, id, s);
        for (uint32_t f = 0; f < faces; ++f) {
            for (uint32_t k = 0; k < 4; ++k) v->color[f][k] = fm::clamp(c[k], 0.0f, 1.0f);
            if (sum) {
                for (uint32_t k = 0; k < 3; ++k) v->second[f][k] = fm::clamp(s[k], 0.0f, 1.0f);
                v->second[f][3] = 0.0f;
            }
        }
    }
    for (uint32_t u = 0; u < units; ++u) load(tex[u], id, tc(v) + 4 * u);
    if (need_texgen) texgen(v, obj, n);

    v->fog = 1.0f;
    if (ff->fog != abi::PipeFog::kOff) {
        float z = v->eye[2];
        if (ff->frag_flags & abi::kPipeFragFogCoord) load(fog, id, n), z = n[0];
        z = fm::fabs(z);
        const float dz = ff->fog_density * z, span = ff->fog_end - ff->fog_start;
        const float f = ff->fog == abi::PipeFog::kLinear ? (span != 0.0f ? (ff->fog_end - z) / span : 1.0f)
                        : fm::exp(ff->fog == abi::PipeFog::kExp ? -dz : -dz * dz);
        v->fog = fm::clamp(f, 0.0f, 1.0f);
    }
    if (atten_psize) {
        v->psize = point_size;
        const float dd = dot3(v->eye, v->eye);
        const float a = ff->point_atten[0] + ff->point_atten[1] * fm::sqrt(dd) + ff->point_atten[2] * dd;
        if (a > 0.0f) v->psize *= fm::rsqrt(a);
        v->psize = fm::clamp(v->psize, ff->point_min, ff->point_max);
    } else {
        v->psize = clamped_psize;
    }

    v->edge = true;
    if (st->edge.on) {
        const uint64_t off = uint64_t{id} * st->edge.stride;
        if (off < st->edge.mem.size) v->edge = *reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(st->edge.mem.vram + off)) != 0;
    }
    finish(v);
}

void Engine::shade_fast(uint32_t id, TV* v) {
    float obj[4];
    const float* psrc = obj;
    if (pos.base && pos.floats == 3u) {
        const uint32_t e = pos.divisor ? d->base_instance + at->instance / pos.divisor : id;
        const uint64_t off = uint64_t{e} * pos.stride;
        if (pos.size >= 12u && off <= pos.size - 12u) {
            psrc = reinterpret_cast<const float*>(pos.base + off);
        } else {
            obj[0] = obj[1] = obj[2] = 0.0f;
        }
    } else if (pos.base && pos.floats == 2u) {
        const uint32_t e = pos.divisor ? d->base_instance + at->instance / pos.divisor : id;
        const uint64_t off = uint64_t{e} * pos.stride;
        if (pos.size >= 8u && off <= pos.size - 8u) {
            const auto* p = reinterpret_cast<const float*>(pos.base + off);
            obj[0] = p[0], obj[1] = p[1], obj[2] = 0.0f;
        } else {
            obj[0] = obj[1] = obj[2] = 0.0f;
        }
    } else {
        load(pos, id, obj);
    }
    const bool use_dnow = simd::caps().dnow;
    uint32_t code = 0u;
    bool projected = use_dnow;
    if (transform4 && (!transform_valid || id - transform_first >= 4)) {
        const uint64_t off = uint64_t{id} * pos.stride;
        const int64_t index = int64_t{id} - d->base_vertex;
        const bool in_range = d->indexed ? index >= d->min_index && index + 3 <= d->max_index
                                         : id >= d->first && id - d->first <= d->count - 4;
        if (id <= 0xfffffffcu && in_range && off + 3u * pos.stride + 12u <= pos.size) {
            transform_mask = transform4(mvp.m, pos.base + off, transform_vp, transform_clip, transform_win);
            ++jit_batches;
            transform_valid = true;
            transform_first = id;
        }
    }
    if (transform4 && transform_valid && id - transform_first < 4) {
        const uint32_t k = id - transform_first;
        __builtin_memcpy(v->clip, transform_clip + 4 * k, sizeof(v->clip));
        __builtin_memcpy(v->win, transform_win + 4 * k, sizeof(v->win));
        projected = (transform_mask >> k & 1u) != 0;
    } else
#if defined(__x86_64__) && defined(__SSE2__)
    if (simd_transform || jit_transform) {
        projected = packed_vp.project(mvp.m, psrc, v->clip, v->win);
    } else
#endif
    if (use_dnow) {
        code = simd::mul3_win_3dnow(mvp.m, psrc, &vp_simd, v->clip, v->win);
    } else {
        mul3(mvp, psrc, v->clip);
    }
    bool packed = true;
    if (!color.base) {
        v->argb[0] = const_argb;
        v->spec_rgb[0] = 0u;
        v->fog8 = 0xff000000u;
        v->color_unpacked = false;
    } else if (direct_rgba8 || direct_bgra8) {
        const uint32_t e = color.divisor ? d->base_instance + at->instance / color.divisor : id;
        const uint64_t off = uint64_t{e} * color.stride;
        if (color.size >= 4u && off <= color.size - 4u) {
            const uint32_t raw = gpu::sw::ld32(color.base + off);
            v->argb[0] = direct_rgba8
                ? ((raw & 0xff00ff00u) | ((raw & 0xffu) << 16) | ((raw >> 16) & 0xffu))
                : raw;
        } else {
            v->argb[0] = 0xff000000u;
        }
        v->spec_rgb[0] = 0u;
        v->fog8 = 0xff000000u;
        v->color_unpacked = false;
    } else {
        load(color, id, v->color[0]);
        for (uint32_t k = 0; k < 4u; ++k) v->color[0][k] = fm::clamp(v->color[0][k], 0.0f, 1.0f);
        v->color_unpacked = true;
        packed = false;
    }
    for (uint32_t u = 0; u < units; ++u) {
        float* dst = tc(v) + 4u * u;
        const Fetch& f = tex[u];
        if (f.base && f.floats == 2u) {
            const uint32_t e = f.divisor ? d->base_instance + at->instance / f.divisor : id;
            const uint64_t off = uint64_t{e} * f.stride;
            if (f.size >= 8u && off <= f.size - 8u) {
                uint32_t b0 = gpu::sw::ld32(f.base + off);
                uint32_t b1 = gpu::sw::ld32(f.base + off + 4u);
                if ((b0 & 0x7f800000u) == 0x7f800000u) b0 = 0u;
                if ((b1 & 0x7f800000u) == 0x7f800000u) b1 = 0u;
                auto* udst = reinterpret_cast<uint32_t*>(dst);
                udst[0] = b0, udst[1] = b1, udst[2] = 0u, udst[3] = 0x3f800000u;
            } else {
                auto* udst = reinterpret_cast<uint32_t*>(dst);
                udst[0] = 0u, udst[1] = 0u, udst[2] = 0u, udst[3] = 0x3f800000u;
            }
        } else {
            load(f, id, dst);
            for (uint32_t i = 0; i < 4u; ++i)
                if (!fm::isfinite(dst[i])) dst[i] = 0.0f;
        }
    }
    __builtin_memcpy(&v->fog, "\x00\x00\x80\x3f", 4u);
    __builtin_memcpy(&v->psize, &clamped_psize_bits, 4u);
    v->edge = true;
    v->packed = packed;
    if (!projected) {
        const float* c = v->clip;
        const float w = c[3];
        if (!((half_z ? c[2] : c[2] + w) >= 0.0f)) code |= 1u << 0;
        if (!(w - c[2] >= 0.0f))                   code |= 1u << 1;
        if (!(c[0] - lim[0] * w >= 0.0f))          code |= 1u << 2;
        if (!(lim[1] * w - c[0] >= 0.0f))          code |= 1u << 3;
        if (!(c[1] - lim[2] * w >= 0.0f))          code |= 1u << 4;
        if (!(lim[3] * w - c[1] >= 0.0f))          code |= 1u << 5;
        if (!code) window(v);
    }
    v->code = code;
}

float Engine::dist(const TV* v, uint32_t plane) const {
    const float* c = v->clip;
    switch (plane) {
    case 0: return half_z ? c[2] : c[2] + c[3];
    case 1: return c[3] - c[2];
    case 2: return c[0] - lim[0] * c[3];
    case 3: return lim[1] * c[3] - c[0];
    case 4: return c[1] - lim[2] * c[3];
    case 5: return lim[3] * c[3] - c[1];
    default: return dot4(v->eye, ff->clip[plane - kFrustum]);
    }
}

void Engine::window(TV* v) const {
    const float w = v->clip[3] > 1e-20f ? v->clip[3] : 1e-20f;
    const float iw = simd::caps().dnow ? simd::rcp_3dnow(w) : (1.0f / w);
    auto ndc = [](float p, float lo, float hi) { return p > lo ? (p < hi ? p : hi) : lo; };
    v->win[0] = eff_cx + ndc(v->clip[0] * iw, lim[0], lim[1]) * sx;
    v->win[1] = eff_cy + ndc(v->clip[1] * iw, lim[2], lim[3]) * sy;
    v->win[2] = eff_cz + ndc(v->clip[2] * iw, half_z ? 0.0f : -1.0f, 1.0f) * eff_sz;
    v->win[3] = iw > 1e-20f ? iw : 1e-20f;
}

static inline uint32_t unorm8(float v) { return v > 0.0f ? static_cast<uint32_t>(static_cast<int32_t>(fm::min(v, 1.0f) * 255.0f + 0.5f)) : 0u; } // NaN: 0

void Engine::pack(TV* v) const {
    const uint32_t faces = two_side ? 2u : 1u;
    for (uint32_t f = 0; f < faces; ++f) {
        const float* c = v->color[f];
        v->argb[f] = unorm8(c[3]) << 24 | unorm8(c[0]) << 16 | unorm8(c[1]) << 8 | unorm8(c[2]);
        if (sum) {
            const float* s = v->second[f];
            v->spec_rgb[f] = unorm8(s[0]) << 16 | unorm8(s[1]) << 8 | unorm8(s[2]);
        } else {
            v->spec_rgb[f] = 0u;
        }
    }
    v->fog8 = (ff->fog != abi::PipeFog::kOff) ? (unorm8(v->fog) << 24) : 0xff000000u;
    float* t = tc(v);
    for (uint32_t i = 0; i < units * 4u; ++i)
        if (!fm::isfinite(t[i])) t[i] = 0.0f;
    v->packed = true;
}

void Engine::finish(TV* v) {
    const float* c = v->clip;
    const float w = c[3];
    uint32_t code = 0u;
    if (!((half_z ? c[2] : c[2] + w) >= 0.0f)) code |= 1u << 0;
    if (!(w - c[2] >= 0.0f))                   code |= 1u << 1;
    if (!(c[0] - lim[0] * w >= 0.0f))          code |= 1u << 2;
    if (!(lim[1] * w - c[0] >= 0.0f))          code |= 1u << 3;
    if (!(c[1] - lim[2] * w >= 0.0f))          code |= 1u << 4;
    if (!(lim[3] * w - c[1] >= 0.0f))          code |= 1u << 5;
    if (st->rs.clip_mask) {
        for (uint32_t m = st->rs.clip_mask; m; m &= m - 1) {
            const auto p = static_cast<uint32_t>(__builtin_ctz(m));
            if (!(dot4(v->eye, ff->clip[p]) >= 0.0f)) code |= 1u << (kFrustum + p);
        }
    }
    v->code = code;
    v->packed = false;
    v->color_unpacked = true;
    if (!code) window(v);
}

// Vertex k of a primitive, shaded unless it is in the cache; slots in pin[0 .. k) keep their vertices.
// 4-way set-associative over kCache=32 (8 sets x 4 ways): at most 4 comparisons per vertex, and k <= 2 < 4
// guarantees at least 2 unpinned ways in the set.
TV* Engine::get(uint32_t id, uint32_t (&pin)[3], uint32_t k) {
    constexpr uint32_t kWays = 4u, kSets = kCache / kWays;
    const uint32_t base = (id & (kSets - 1u)) * kWays;
    for (uint32_t w = 0; w < kWays; ++w)
        if (key[base + w] == id) return slot(pin[k] = base + w);
    uint32_t w = next & (kWays - 1u);
    auto pinned = [&](uint32_t s) {
        for (uint32_t i = 0; i < k; ++i)
            if (pin[i] == s) return true;
        return false;
    };
    while (pinned(base + w)) w = (w + 1u) & (kWays - 1u);
    const uint32_t i = pin[k] = base + w;
    next = (w + 1u) & (kWays - 1u);
    if (fast_shade) shade_fast(id, slot(i));
    else shade(id, slot(i));
    key[i] = id;
    return slot(i);
}

bool Engine::flush() {
    if (direct) {
        direct = false;
        if (ok && sink.flush) ok = sink.flush(dev, sink, false);
    }
    if (nout && ok) {
        const Batch b{out.data(), ostride, nout, units, fill, back};
        ok = tris(dev, *st, b);
    }
    nout = 0;
    return ok;
}

static inline uint32_t twice_argb(uint32_t c) {
    uint32_t r = c & 0xff000000u;
    for (uint32_t k = 0; k < 24u; k += 8u) {
        const uint32_t v = (c >> k & 255u) * 2u;
        r |= (v < 255u ? v : 255u) << k;
    }
    return r;
}

static inline uint32_t add_spec_argb(uint32_t argb, uint32_t spec_rgb) {
    if (!spec_rgb) return argb;
    uint32_t r = argb & 0xff000000u;
    for (uint32_t k = 0; k < 24u; k += 8u) {
        const uint32_t c = (argb >> k & 255u) + (spec_rgb >> k & 255u);
        r |= (c < 255u ? c : 255u) << k;
    }
    return r;
}

void Engine::emit_direct_tri(TV* v0, TV* v1, TV* v2, uint32_t face, TV* flat, float offset) {
    if (!sink.tri_left) {
        if (!sink.flush(dev, sink, true)) {
            ok = false;
            direct = false;
            return;
        }
    }
    TV* vs[3] = {v0, v1, v2};
    for (uint32_t k = 0; k < 3u; ++k)
        if (!vs[k]->packed) pack(vs[k]);
    if (flat && !flat->packed) pack(flat);

    const uint32_t stages = sink.stages;
    const uint32_t words = sink.words;
    const bool two = stages == 2u;
    const bool has_offset = offset != 0.0f;
    const bool simple = !has_offset && !sum && !sink.sum && !sink.fog && !sink.double_color;
    uint32_t* o = sink.dst;

    if (simple && direct_simple_uv && direct_baked_xy && direct_baked_z) {
        const uint32_t flat_argb = flat ? abi::cpu_to_le32(flat->argb[face]) : 0u;
        if (direct_no_repeat) {
            const uint32_t u0 = sink.unit[0] * 4u, u1 = sink.unit[1] * 4u;
            for (uint32_t k = 0; k < 3u; ++k, o += words) {
                const TV* v = vs[k];
                __builtin_memcpy(o, v->win, 16u);
                o[4] = flat ? flat_argb : abi::cpu_to_le32(v->argb[face]);
                o[5] = abi::cpu_to_le32(0xff000000u);
                if (stages) {
                    const float* t = tc(v);
                    __builtin_memcpy(o + 6, t + u0, 8u);
                    if (two) __builtin_memcpy(o + 8, t + u1, 8u);
                } else {
                    o[6] = 0u;
                    o[7] = 0u;
                }
            }
        } else {
            const uint32_t u0 = sink.unit[0] * 4u, u1 = sink.unit[1] * 4u;
            const float* t0_0 = tc(vs[0]) + u0;
            const float* t1_0 = tc(vs[1]) + u0;
            const float* t2_0 = tc(vs[2]) + u0;
            auto repeat_shift = [](float a, float b, float c) -> float {
                float lo = a < b ? a : b;
                if (c < lo) lo = c;
                if (lo >= 0.0f && lo < 1.0f) return 0.0f;
                if (!(lo > -1e6f && lo < 1e6f)) return 0.0f;
                const int32_t fl = static_cast<int32_t>(lo);
                return static_cast<float>(lo < static_cast<float>(fl) ? fl - 1 : fl);
            };
            const float sh00 = sink.repeat[0][0] ? repeat_shift(t0_0[0], t1_0[0], t2_0[0]) : 0.0f;
            const float sh01 = sink.repeat[0][1] ? repeat_shift(t0_0[1], t1_0[1], t2_0[1]) : 0.0f;
            float sh10 = 0.0f, sh11 = 0.0f;
            if (two && (sink.repeat[1][0] || sink.repeat[1][1])) {
                const float* t0_1 = tc(vs[0]) + u1;
                const float* t1_1 = tc(vs[1]) + u1;
                const float* t2_1 = tc(vs[2]) + u1;
                if (sink.repeat[1][0]) sh10 = repeat_shift(t0_1[0], t1_1[0], t2_1[0]);
                if (sink.repeat[1][1]) sh11 = repeat_shift(t0_1[1], t1_1[1], t2_1[1]);
            }
            const bool sh0 = sh00 != 0.0f || sh01 != 0.0f;
            const bool sh1 = two && (sh10 != 0.0f || sh11 != 0.0f);
            for (uint32_t k = 0; k < 3u; ++k, o += words) {
                const TV* v = vs[k];
                __builtin_memcpy(o, v->win, 16u);
                o[4] = flat ? flat_argb : abi::cpu_to_le32(v->argb[face]);
                o[5] = abi::cpu_to_le32(0xff000000u);
                const float* t = tc(v);
                if (!sh0) {
                    __builtin_memcpy(o + 6, t + u0, 8u);
                } else {
                    o[6] = abi::cpu_to_le32(fm::bits(t[u0] - sh00));
                    o[7] = abi::cpu_to_le32(fm::bits(t[u0 + 1u] - sh01));
                }
                if (two) {
                    if (!sh1) {
                        __builtin_memcpy(o + 8, t + u1, 8u);
                    } else {
                        o[8] = abi::cpu_to_le32(fm::bits(t[u1] - sh10));
                        o[9] = abi::cpu_to_le32(fm::bits(t[u1 + 1u] - sh11));
                    }
                }
            }
        }
        sink.dst = o;
        ++sink.tri_emitted;
        --sink.tri_left;
        return;
    }

    float u[2][3][2], q[3] = {1.0f, 1.0f, 1.0f};
    bool all_q1 = true;
    for (uint32_t s = 0; s < stages; ++s) {
        const uint32_t unit = sink.unit[s];
        for (uint32_t k = 0; k < 3u; ++k) {
            const float* t = tc(vs[k]) + unit * 4u;
            if (t[3] == 1.0f) {
                if (!s) q[k] = 1.0f;
                else if (fm::fabs(1.0f - q[k]) > 1e-4f * q[k]) note("projective texture on one of two units");
                u[s][k][0] = t[0], u[s][k][1] = t[1];
            } else {
                all_q1 = false;
                const float qv = t[3] > 1e-6f ? t[3] : 1e-6f;
                if (!s) q[k] = qv;
                else if (fm::fabs(qv - q[k]) > 1e-4f * qv) note("projective texture on one of two units");
                u[s][k][0] = t[0] / qv, u[s][k][1] = t[1] / qv;
            }
        }
        for (uint32_t c = 0; c < 2u; ++c) {
            if (!sink.repeat[s][c]) continue;
            const float lo = fm::min(fm::min(u[s][0][c], u[s][1][c]), u[s][2][c]);
            if (!(fm::fabs(lo) < 1e6f) || (lo >= 0.0f && lo < 1.0f)) continue;
            const float by = fm::floor(lo);
            u[s][0][c] -= by, u[s][1][c] -= by, u[s][2][c] -= by;
        }
    }

    const float xb = direct_baked_xy ? 0.0f : sink.x_bias;
    const float yb = direct_baked_xy ? 0.0f : sink.y_bias;
    const float zs = direct_baked_z ? 1.0f : sink.zscale;
    if (simple) {
        const uint32_t flat_argb = flat ? abi::cpu_to_le32(flat->argb[face]) : 0u;
        for (uint32_t k = 0; k < 3u; ++k, o += words) {
            const TV* v = vs[k];
            o[0] = abi::cpu_to_le32(fm::bits(v->win[0] + xb));
            o[1] = abi::cpu_to_le32(fm::bits(v->win[1] + yb));
            o[2] = abi::cpu_to_le32(fm::bits(v->win[2] * zs));
            o[3] = abi::cpu_to_le32(fm::bits(all_q1 ? v->win[3] : v->win[3] * q[k]));
            o[4] = flat ? flat_argb : abi::cpu_to_le32(v->argb[face]);
            o[5] = abi::cpu_to_le32(0xff000000u);
            if (stages) {
                o[6] = abi::cpu_to_le32(fm::bits(u[0][k][0]));
                o[7] = abi::cpu_to_le32(fm::bits(u[0][k][1]));
                if (two) {
                    o[8] = abi::cpu_to_le32(fm::bits(u[1][k][0]));
                    o[9] = abi::cpu_to_le32(fm::bits(u[1][k][1]));
                }
            } else {
                o[6] = 0u;
                o[7] = 0u;
            }
        }
    } else {
        for (uint32_t k = 0; k < 3u; ++k, o += words) {
            const TV* v = vs[k];
            const TV* fl = flat ? flat : v;
            const float z = has_offset ? fm::clamp(v->win[2] + offset, 0.0f, 1.0f) : v->win[2];
            uint32_t argb = sink.sum ? fl->argb[face] : add_spec_argb(fl->argb[face], fl->spec_rgb[face]);
            if (sink.double_color) argb = twice_argb(argb);
            const uint32_t spec = (sink.fog ? v->fog8 : 0xff000000u) | (sink.sum ? fl->spec_rgb[face] : 0u);
            o[0] = abi::cpu_to_le32(fm::bits(v->win[0] + xb));
            o[1] = abi::cpu_to_le32(fm::bits(v->win[1] + yb));
            o[2] = abi::cpu_to_le32(fm::bits(z * zs));
            o[3] = abi::cpu_to_le32(fm::bits(all_q1 ? v->win[3] : v->win[3] * q[k]));
            o[4] = abi::cpu_to_le32(argb);
            o[5] = abi::cpu_to_le32(spec);
            if (stages) {
                o[6] = abi::cpu_to_le32(fm::bits(u[0][k][0]));
                o[7] = abi::cpu_to_le32(fm::bits(u[0][k][1]));
                if (two) {
                    o[8] = abi::cpu_to_le32(fm::bits(u[1][k][0]));
                    o[9] = abi::cpu_to_le32(fm::bits(u[1][k][1]));
                }
            } else {
                o[6] = 0u;
                o[7] = 0u;
            }
        }
    }
    sink.dst = o;
    ++sink.tri_emitted;
    --sink.tri_left;
}

// v as an output vertex with the colours of one face; flat: the provoking vertex with flat shading, else v
void Engine::store(float* o, TV* v, uint32_t face, TV* flat, float offset) const {
    if (!v->packed) pack(v);
    if (flat != v && !flat->packed) pack(flat);
    Vertex& w = *reinterpret_cast<Vertex*>(o);
    w.x = v->win[0], w.y = v->win[1];
    w.z = offset != 0.0f ? fm::clamp(v->win[2] + offset, 0.0f, 1.0f) : v->win[2];
    w.rhw = v->win[3];
    w.argb = flat->argb[face];
    w.spec = v->fog8 | flat->spec_rgb[face];
    if (units) __builtin_memcpy(o + kHead, tc(v), units * 16u);
}

void Engine::kind(bool filled) {
    const bool bk = !filled && outline_back;
    if (fill != filled || back != bk) flush(), fill = filled, back = bk;
}

float* Engine::append() {
    if (nout == kBatchVerts) flush(); // a multiple of 3, only full between triangles
    return out.data() + size_t{nout++} * ostride;
}

TV* Engine::lerp(TV* a, TV* b, float t) {
    if (scratch == kScratch) return nullptr;
    auto ensure_color = [](TV* v) {
        if (v->color_unpacked) return;
        const uint32_t c = v->argb[0];
        constexpr float kInv255 = 1.0f / 255.0f;
        v->color[0][0] = static_cast<float>((c >> 16) & 255u) * kInv255;
        v->color[0][1] = static_cast<float>((c >> 8) & 255u) * kInv255;
        v->color[0][2] = static_cast<float>(c & 255u) * kInv255;
        v->color[0][3] = static_cast<float>(c >> 24) * kInv255;
        v->color_unpacked = true;
    };
    ensure_color(a);
    ensure_color(b);
    TV* n = slot(kCache + scratch++);
    auto mix = [t](float* o, const float* x, const float* y, uint32_t c) {
        for (uint32_t i = 0; i < c; ++i) o[i] = x[i] + (y[i] - x[i]) * t;
    };
    mix(reinterpret_cast<float*>(n), reinterpret_cast<const float*>(a), reinterpret_cast<const float*>(b), kLinear);
    mix(tc(n), tc(a), tc(b), units * 4u);
    n->psize = a->psize, n->code = 0, n->edge = true, n->packed = false, n->color_unpacked = true;
    return n;
}

// edges: bit k is set when the edge from vertex k to the next is a boundary of the polygon the triangle is part of
void Engine::tri(uint32_t a, uint32_t b, uint32_t c, uint32_t edges, uint32_t prov) {
    const abi::PipeCull cull = st->rs.cull;
    if (cull == abi::PipeCull::kFrontAndBack) return;
    uint32_t pin[3];
    TV* v[3] = {get(a, pin, 0), get(b, pin, 1), get(c, pin, 2)};
    if (v[0]->code & v[1]->code & v[2]->code) return;
    const uint32_t any = v[0]->code | v[1]->code | v[2]->code;
    uint8_t fl[2][kMaxPoly]; // bit 0: boundary edge, bit 1: vertex of the polygon
    for (uint32_t k = 0; k < 3; ++k) fl[0][k] = static_cast<uint8_t>(2u | (edges >> k & 1u));
    if (!any) return polygon(v, fl[0], 3, v[prov]);

    TV* poly[2][kMaxPoly] = {{v[0], v[1], v[2]}};
    uint32_t n = 3, cur = 0;
    scratch = 0;
    for (uint32_t m = any; m && n >= 3; m &= m - 1) {
        const auto p = static_cast<uint32_t>(__builtin_ctz(m));
        TV **in = poly[cur], **to = poly[cur ^ 1];
        uint8_t *fin = fl[cur], *fto = fl[cur ^ 1];
        uint32_t k = 0;
        for (uint32_t i = 0; i < n; ++i) {
            TV *x = in[i], *y = in[(i + 1) % n];
            const float dx = dist(x, p), dy = dist(y, p);
            const bool ix = dx >= 0.0f, iy = dy >= 0.0f;
            if (ix && k < kMaxPoly) to[k] = x, fto[k++] = fin[i];
            if (ix == iy) continue;
            // always from the inside vertex: neighbours sharing the edge get the same point
            TV* z = ix ? lerp(x, y, dx / (dx - dy)) : lerp(y, x, dy / (dy - dx));
            if (!z || k == kMaxPoly) return;
            to[k] = z, fto[k++] = ix ? 1 : fin[i] & 1; // the edge along the plane is a boundary
        }
        n = k, cur ^= 1;
    }
    if (n < 3) return;
    for (uint32_t i = 0; i < n; ++i)
        if (poly[cur][i]->code || !(fl[cur][i] & 2)) window(poly[cur][i]);
    polygon(poly[cur], fl[cur], n, v[prov]);
}

void Engine::polygon(TV* const* v, const uint8_t* fl, uint32_t n, TV* prov) {
    float area = 0.0f;
    uint32_t bi = 1;
    if (n == 3u) {
        area = (v[1]->win[0] - v[0]->win[0]) * (v[2]->win[1] - v[0]->win[1]) -
               (v[2]->win[0] - v[0]->win[0]) * (v[1]->win[1] - v[0]->win[1]);
    } else {
        float best = 0.0f;
        for (uint32_t i = 1; i + 1 < n; ++i) {
            const float a = (v[i]->win[0] - v[0]->win[0]) * (v[i + 1]->win[1] - v[0]->win[1]) -
                            (v[i + 1]->win[0] - v[0]->win[0]) * (v[i]->win[1] - v[0]->win[1]);
            area += a;
            if (fm::fabs(a) > best) best = fm::fabs(a), bi = i;
        }
    }
    if (area != area) return;
    // zero area is back-facing, drawn in polygon modes line and point (GL 4.6 section 14.6.1)
    const bool front = area != 0.0f && (area < 0.0f) == ((flags & abi::kPipeRsFrontCcw) != 0u); // y down
    if (st->rs.cull == (front ? abi::PipeCull::kFront : abi::PipeCull::kBack)) return;
    const uint32_t face = front || !two_side ? 0 : 1;
    const abi::PipePolyMode mode = front ? st->rs.poly_front : st->rs.poly_back;
    if (area == 0.0f && mode == abi::PipePolyMode::kFill) return;
    float offset = 0.0f;
    if (flags & (mode == abi::PipePolyMode::kFill ? abi::kPipeRsOffsetFill
                 : mode == abi::PipePolyMode::kLine ? abi::kPipeRsOffsetLine : abi::kPipeRsOffsetPoint)) {
        const float *p = v[0]->win, *q = v[bi]->win, *r = v[bi + 1]->win;
        const float ax = q[0] - p[0], ay = q[1] - p[1], az = q[2] - p[2], bx = r[0] - p[0], by = r[1] - p[1], bz = r[2] - p[2];
        const float det = ax * by - bx * ay, k = det != 0.0f ? 1.0f / det : 0.0f;
        const float slope = fm::max(fm::fabs((az * by - bz * ay) * k), fm::fabs((bz * ax - az * bx) * k));
        offset = slope * st->rs.offset_factor + zunit * st->rs.offset_units;
        if (st->rs.offset_clamp > 0.0f) offset = fm::min(offset, st->rs.offset_clamp);
        else if (st->rs.offset_clamp < 0.0f) offset = fm::max(offset, st->rs.offset_clamp);
    }
    const bool flat = flags & abi::kPipeRsFlatShade;
    if (mode == abi::PipePolyMode::kFill) {
        kind(true);
        if (!direct && dev->draw_begin && tris == dev->draw_tris && ok) {
            bool nothing = false, failed = false;
            direct = dev->draw_begin(dev, *st, true, sink, nothing, failed);
            if (failed) { ok = false; return; }
            if (nothing) return;
        }
        if (direct) {
            for (uint32_t i = 1; i + 1 < n && ok; ++i)
                emit_direct_tri(v[0], v[i], v[i + 1], face, flat ? prov : nullptr, offset);
            return;
        }
        for (uint32_t i = 1; i + 1 < n; ++i)
            for (uint32_t k = 0; k < 3; ++k) {
                TV* w = v[k ? i + k - 1 : 0];
                store(append(), w, face, flat ? prov : w, offset);
            }
        return;
    }
    if (mode == abi::PipePolyMode::kLine) at->stipple = 0;
    outline_back = !front;
    for (uint32_t i = 0; i < n; ++i) {
        if (mode == abi::PipePolyMode::kPoint) {
            if (fl[i] & 1) point(v[i], face, offset, flat ? prov : v[i]);
        } else if (fl[i] & 1) {
            line(v[i], v[(i + 1) % n], face, offset, flat ? prov : nullptr);
        }
    }
    outline_back = false;
}

void Engine::line_prim(uint32_t ia, uint32_t ib) {
    uint32_t pin[3];
    TV *a = get(ia, pin, 0), *b = get(ib, pin, 1);
    if (a->code & b->code) return;
    TV* flat = flags & abi::kPipeRsFlatShade ? (flags & abi::kPipeRsFlatFirst ? a : b) : nullptr;
    float t0 = 0.0f, t1 = 1.0f;
    for (uint32_t m = a->code | b->code; m; m &= m - 1) {
        const auto p = static_cast<uint32_t>(__builtin_ctz(m));
        const float da = dist(a, p), db = dist(b, p);
        if (!(da >= 0.0f)) t0 = fm::max(t0, da / (da - db));
        else t1 = fm::min(t1, da / (da - db));
    }
    if (!(t0 < t1)) return;
    scratch = 0;
    TV *x = a, *y = b;
    if (TV* n = a->code ? lerp(a, b, t0) : nullptr) window(n), x = n;
    if (TV* n = b->code ? lerp(a, b, t1) : nullptr) window(n), y = n;
    line(x, y, 0, 0.0f, flat);
}

void lerp_out(float* o, const float* a, const float* b, float t, uint32_t floats);

void Engine::quad(const float (&corner)[4][kMaxOut]) {
    constexpr uint8_t kOrder[6] = {0, 1, 2, 0, 2, 3};
    kind(false);
    bool inside = true;
    for (uint32_t k = 0; limited && k < 4; ++k)
        inside &= corner[k][0] >= range[0] && corner[k][0] <= range[1] && corner[k][1] >= range[2] && corner[k][1] <= range[3];
    if (!inside) return cut_tri(corner[0], corner[1], corner[2]), cut_tri(corner[0], corner[2], corner[3]);
    for (uint8_t k : kOrder) __builtin_memcpy(append(), corner[k], size_t{ostride} * 4u);
}

// A triangle of a point or line cut to the device's range on the screen, where its parameters are planar
void Engine::cut_tri(const float* a, const float* b, const float* c) {
    float poly[2][7][kMaxOut]; // three corners and one more per edge of the range
    uint32_t n = 3, cur = 0;
    __builtin_memcpy(poly[0][0], a, size_t{ostride} * 4u), __builtin_memcpy(poly[0][1], b, size_t{ostride} * 4u);
    __builtin_memcpy(poly[0][2], c, size_t{ostride} * 4u);
    for (uint32_t e = 0; e < 4 && n >= 3; ++e) {
        const uint32_t axis = e >> 1;
        const float edge = range[e], sign = e & 1u ? -1.0f : 1.0f;
        uint32_t m = 0;
        for (uint32_t i = 0; i < n; ++i) {
            const float *p = poly[cur][i], *q = poly[cur][(i + 1) % n];
            const float dp = (p[axis] - edge) * sign, dq = (q[axis] - edge) * sign;
            if (dp >= 0.0f) __builtin_memcpy(poly[cur ^ 1][m++], p, size_t{ostride} * 4u);
            if ((dp >= 0.0f) != (dq >= 0.0f)) {
                float* o = poly[cur ^ 1][m++];
                lerp_out(o, p, q, dp / (dp - dq), ostride);
                o[axis] = edge;
            }
        }
        n = m, cur ^= 1;
    }
    for (uint32_t i = 1; i + 1 < n; ++i)
        for (uint32_t k : {uint32_t{0}, i, i + 1}) __builtin_memcpy(append(), poly[cur][k], size_t{ostride} * 4u);
}

// The point at t between two output vertices: linear on the screen, texture coordinates with perspective
void lerp_out(float* o, const float* a, const float* b, float t, uint32_t floats) {
    for (uint32_t i = 0; i < 4; ++i) o[i] = a[i] + (b[i] - a[i]) * t;
    const Vertex &va = *reinterpret_cast<const Vertex*>(a), &vb = *reinterpret_cast<const Vertex*>(b);
    Vertex& vo = *reinterpret_cast<Vertex*>(o);
    auto bytes = [t](uint32_t x, uint32_t y) {
        uint32_t r = 0;
        for (uint32_t k = 0; k < 32; k += 8) {
            const float p = static_cast<float>(x >> k & 255u), q = static_cast<float>(y >> k & 255u);
            r |= static_cast<uint32_t>(static_cast<int32_t>(p + (q - p) * t + 0.5f)) << k;
        }
        return r;
    };
    vo.argb = bytes(va.argb, vb.argb), vo.spec = bytes(va.spec, vb.spec);
    for (uint32_t i = kHead; i < floats; ++i) o[i] = (a[i] * va.rhw + (b[i] * vb.rhw - a[i] * va.rhw) * t) / vo.rhw;
}

// Aliased lines (GL 2.1 sections 3.4.1, 3.4.2) as parallelograms of the line's width along the minor axis
void Engine::line(TV* a, TV* b, uint32_t face, float offset, TV* flat) {
    const float dx = b->win[0] - a->win[0], dy = b->win[1] - a->win[1];
    const bool xmajor = fm::fabs(dx) >= fm::fabs(dy);
    const float major = xmajor ? dx : dy, len = fm::fabs(major), half = line_width * 0.5f;
    if (!(len > 0.0f)) return;
    float end[2][kMaxOut], corner[4][kMaxOut];
    store(end[0], a, face, flat ? flat : a, offset), store(end[1], b, face, flat ? flat : b, offset);
    if (aa_lines && (!(flags & abi::kPipeRsLineStipple) || st->rs.line_pattern == 0xffffu)) return smooth_piece(end[0], end[1]);
    // A centre on an end edge is in at the start and out at the end (sw_pipe's tie rule): top-left gives that going
    // right or down; going left or up the ends of aliased lines move back by the finest step common to the hardware
    if (major < 0.0f && !aa_lines)
        for (float* e : end) e[0] -= dx * 0.0625f / len, e[1] -= dy * 0.0625f / len;
    auto piece = [&](const float* s, const float* e) {
        if (aa_lines) return smooth_piece(s, e);
        for (uint32_t k = 0; k < 4; ++k) {
            __builtin_memcpy(corner[k], k == 0 || k == 3 ? s : e, size_t{ostride} * 4u);
            corner[k][xmajor ? 1 : 0] += k < 2 ? -half : half;
        }
        quad(corner);
    };
    const uint32_t pattern = st->rs.line_pattern, factor = st->rs.line_factor;
    if (!(flags & abi::kPipeRsLineStipple) || pattern == 0xffffu) return piece(end[0], end[1]);
    // Distance from the start to the centre of the first pixel, and how many centres there are
    const float from = end[0][xmajor ? 0 : 1], to = major > 0.0f ? from : -from;
    const float lead = -fm::floor(0.5f - to) + 0.5f - to;
    const auto pixels = static_cast<uint32_t>(fm::iround(fm::max(-fm::floor(lead - fm::min(len, 65536.0f)), 0.0f)));
    auto on = [&](uint32_t i) { return (pattern >> (i / factor & 15u) & 1u) != 0u; };
    for (uint32_t i = 0, j; i < pixels; i = j) {
        const bool draw = on(at->stipple + i);
        for (j = i; j < pixels && on(at->stipple + j) == draw;) j += factor - (at->stipple + j) % factor;
        if (!draw) continue;
        float s[kMaxOut], e[kMaxOut]; // cut halfway between pixel centres
        lerp_out(s, end[0], end[1], i ? (static_cast<float>(i) + lead - 0.5f) / len : 0.0f, ostride);
        lerp_out(e, end[0], end[1], j < pixels ? (static_cast<float>(j) + lead - 0.5f) / len : 1.0f, ostride);
        piece(s, e), ++extra;
    }
    at->stipple += pixels;
}

void Engine::point_prim(uint32_t a) {
    uint32_t pin[3];
    TV* v = get(a, pin, 0);
    if (!v->code) point(v, 0, 0.0f, v); // clipped by the centre
}

// Aliased points cover whole pixels (GL 2.1 section 3.3.1), sprites their exact square
void Engine::point(TV* v, uint32_t face, float offset, TV* flat) {
    if (aa_points) return smooth_point(v, face, offset, flat);
    const float size = sprites ? v->psize : fm::max(fm::round_even(v->psize), 1.0f);
    float x = v->win[0] - size * 0.5f, y = v->win[1] - size * 0.5f;
    // GL 2.1 3.4.1 centres on GL's pixel grid, whose y may run against the rows: ties go to the other row then
    if (!sprites) x = fm::floor(x + 0.5f), y = flags & abi::kPipeRsWindowLowerLeft ? fm::ceil(y - 0.5f) : fm::floor(y + 0.5f);
    float corner[4][kMaxOut];
    for (uint32_t k = 0; k < 4; ++k) {
        float* o = corner[k];
        const bool right = k == 1 || k == 2, low = k >= 2;
        store(o, v, face, flat, offset);
        o[0] = x + (right ? size : 0.0f), o[1] = y + (low ? size : 0.0f);
        for (uint32_t u = 0; sprites && u < units; ++u) {
            if (!(ff->unit[u].flags & abi::kPipeEnvCoordReplace)) continue;
            float* t = o + kHead + 4 * u;
            t[0] = right ? 1.0f : 0.0f, t[1] = low != ((flags & abi::kPipeRsPointSpriteLowerLeft) != 0u) ? 1.0f : 0.0f;
            t[2] = 0.0f, t[3] = 1.0f;
        }
    }
    quad(corner);
}

void Engine::tri_out(const float* a, const float* b, const float* c) {
    if ((b[0] - a[0]) * (c[1] - a[1]) == (b[1] - a[1]) * (c[0] - a[0])) return; // a ramp without width covers nothing
    kind(false);
    bool inside = true;
    for (const float* p : {a, b, c}) inside &= !limited || (p[0] >= range[0] && p[0] <= range[1] && p[1] >= range[2] && p[1] <= range[3]);
    if (!inside) return cut_tri(a, b, c);
    for (const float* p : {a, b, c}) __builtin_memcpy(append(), p, size_t{ostride} * 4u);
}

namespace {
void scale_alpha(float* o, float k) {
    Vertex& w = *reinterpret_cast<Vertex*>(o);
    const auto a = static_cast<uint32_t>(static_cast<int32_t>(static_cast<float>(w.argb >> 24) * k + 0.5f));
    w.argb = (w.argb & 0xffffffu) | (a > 255u ? 255u : a) << 24;
}
} // namespace

// A smooth line (GL 2.1 section 3.4.2): its rectangle with a ramp of the alpha over one pixel at each edge, from the
// coverage of a pixel half inside to none, instead of the box filter's coverage of each pixel; ends keep their
// attributes beyond them
void Engine::smooth_piece(const float* s, const float* e) {
    const float dx = e[0] - s[0], dy = e[1] - s[1], len = fm::sqrt(dx * dx + dy * dy);
    if (!(len > 0.0f)) return;
    const float ux = dx / len, uy = dy / len, width = fm::max(st->rs.line_width, 0.0625f), half = width * 0.5f;
    const float in_h = fm::max(half - 0.5f, 0.0f), out_h = half + 0.5f, in_l = fm::min(0.5f, len * 0.5f);
    const float peak = fm::min(width, 1.0f) * fm::min(len, 1.0f);
    float in[4][kMaxOut], out[4][kMaxOut];
    for (uint32_t k = 0; k < 4; ++k) { // around: start right, end right, end left, start left
        const bool at_end = k == 1 || k == 2, left = k >= 2;
        const float* src = at_end ? e : s;
        __builtin_memcpy(in[k], src, size_t{ostride} * 4u), __builtin_memcpy(out[k], src, size_t{ostride} * 4u);
        const float along_in = at_end ? -in_l : in_l, along_out = at_end ? 0.5f : -0.5f, side = left ? -1.0f : 1.0f;
        in[k][0] += ux * along_in - uy * side * in_h, in[k][1] += uy * along_in + ux * side * in_h;
        out[k][0] += ux * along_out - uy * side * out_h, out[k][1] += uy * along_out + ux * side * out_h;
        scale_alpha(in[k], peak), scale_alpha(out[k], 0.0f);
    }
    tri_out(in[0], in[1], in[2]), tri_out(in[0], in[2], in[3]);
    for (uint32_t k = 0; k < 4; ++k) {
        const uint32_t n = (k + 1) & 3u;
        tri_out(out[k], out[n], in[n]), tri_out(out[k], in[n], in[k]);
    }
}

// A smooth point (GL 2.1 section 3.3.2): a disc whose alpha ramps from one pixel inside its rim to none at it, as the
// software pipe and Mesa's draw module approximate the area
void Engine::smooth_point(TV* v, uint32_t face, float offset, TV* flat) {
    const float r_out = fm::max(v->psize, 0.0625f) * 0.5f, r_in = fm::max(r_out - 1.0f, 0.0f), peak = fm::min(r_out, 1.0f);
    const auto n = static_cast<uint32_t>(fm::clamp(fm::ceil(r_out * 2.0f), 4.0f, 32.0f)) * 2u; // segments, below a pixel's error
    float c[kMaxOut], in[2][kMaxOut], out[2][kMaxOut];
    store(c, v, face, flat, offset);
    scale_alpha(c, peak);
    const float x = c[0], y = c[1];
    auto ring = [&](float* o, float r, uint32_t i, float k) {
        const float t = 6.2831853f * static_cast<float>(i % n) / static_cast<float>(n);
        store(o, v, face, flat, offset), scale_alpha(o, k);
        o[0] = x + r * fm::cos(t), o[1] = y + r * fm::sin(t);
    };
    ring(in[0], r_in, 0, peak), ring(out[0], r_out, 0, 0.0f);
    for (uint32_t i = 1; i <= n; ++i) {
        float* a_in = in[(i - 1) & 1u];
        float* a_out = out[(i - 1) & 1u];
        float* b_in = in[i & 1u];
        float* b_out = out[i & 1u];
        ring(b_in, r_in, i, peak), ring(b_out, r_out, i, 0.0f);
        if (r_in > 0.0f) tri_out(c, a_in, b_in);
        tri_out(a_out, b_out, b_in), tri_out(a_out, b_in, a_in);
    }
}

// Vertex id of position i; restart: the index separates primitives
uint32_t Engine::index(uint32_t i, bool& restart) const {
    restart = false;
    if (!d->indexed) return d->first + i;
    const pipe::IndexBuffer& ib = st->ib;
    const uint64_t off = (uint64_t{d->first} + i) * ib.index_bytes;
    uint32_t raw = 0;
    if (off + ib.index_bytes <= ib.mem.size) {
        const auto* p = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(ib.mem.vram + off));
        raw = ib.index_bytes == 1 ? *p : ib.index_bytes == 2 ? gpu::sw::ld16(p) : gpu::sw::ld32(p);
    }
    restart = ib.restart && raw == ib.restart_index; // none of a narrower type equals a larger one (GL 4.6 section 10.3.6)
    return raw + static_cast<uint32_t>(d->base_vertex);
}

void Engine::end_strip() {
    if (d->prim == PipePrim::kLineLoop && at->n >= 2) line_prim(at->b, at->first);
    at->n = 0, at->stipple = 0;
}

// Next vertex of the current strip; last: the strip or the draw ends with it
void Engine::put(uint32_t id, bool last) {
    Cursor& c = *at;
    const uint32_t n = c.n++;
    const bool first = flags & abi::kPipeRsFlatFirst;
    auto edge = [this](uint32_t v) -> uint32_t {
        if (!st->edge.on) return 1u;
        uint32_t pin[3];
        return get(v, pin, 0)->edge;
    };
    auto edges = [&](uint32_t x, uint32_t y, uint32_t z, uint32_t mask) {
        return mask & (edge(x) | edge(y) << 1 | edge(z) << 2);
    };
    switch (d->prim) {
    case PipePrim::kPoints: point_prim(id); break;
    case PipePrim::kLines:
        if (n & 1) c.stipple = 0, line_prim(c.b, id);
        break;
    case PipePrim::kLineLoop:
        if (!n) c.first = id;
        [[fallthrough]];
    case PipePrim::kLineStrip:
        if (n) line_prim(c.b, id);
        break;
    case PipePrim::kTriangles:
        if (n % 3 == 0) c.a = id;
        else if (n % 3 == 2) tri(c.a, c.b, id, edges(c.a, c.b, id, 7), first ? 0 : 2);
        break;
    case PipePrim::kTriangleStrip:
        // odd triangles swap two vertices to keep the orientation, not the provoking one
        if (n >= 2 && !(n & 1)) tri(c.a, c.b, id, 7, first ? 0 : 2);
        else if (n >= 2) first ? tri(c.a, id, c.b, 7, 0) : tri(c.b, c.a, id, 7, 2);
        c.a = c.b;
        break;
    case PipePrim::kTriangleFan:
        if (!n) c.first = id;
        else if (n >= 2) tri(c.first, c.b, id, 7, first ? 1 : 2);
        break;
    // Quads split along the diagonal to their last vertex
    case PipePrim::kQuads:
        if (n % 4 == 0) c.first = id;
        else if (n % 4 == 1) c.a = id;
        else if (n % 4 == 3)
            tri(c.first, c.a, id, edges(c.first, c.a, id, 5), 2), tri(c.a, c.b, id, edges(c.a, c.b, id, 3), 2);
        break;
    case PipePrim::kQuadStrip:
        if (n >= 3 && (n & 1)) tri(c.first, c.a, id, 3, 2), tri(c.b, c.first, id, 5, 2);
        c.first = c.a, c.a = c.b;
        break;
    case PipePrim::kPolygon:
        if (!n) c.first = id;
        else if (n >= 2) tri(c.first, c.b, id, edges(c.first, c.b, id, (n == 2 ? 1u : 0u) | 2u | (last ? 4u : 0u)), 0);
        break;
    default: break;
    }
    c.b = id;
}

Result Engine::run(uint32_t& budget) {
    if (!setup()) return Result::kFailed;
    if (pnvtime::s.running) {
        (fast_shade ? pnvtime::s.fast : pnvtime::s.slow)++;
        if (direct) ++pnvtime::s.direct;
    }
    if (direct_nothing) return Result::kDone;
    const uint32_t remaining = d->count - at->pos;
    // Keep independent primitives whole across scheduling slices. As in the
    // clipped path, charge the final primitive even if it exhausts the slice.
    const uint32_t group = d->prim == PipePrim::kTriangles ? 3 : d->prim == PipePrim::kQuads ? 4 :
                           d->prim == PipePrim::kPoints ? 1 : 0;
    const uint32_t room = group ? (budget < group ? group : budget - budget % group) : budget;
    const uint32_t part = remaining <= room ? remaining : group ? room : 0;
    if (dev->draw_object && tris == dev->draw_tris && !direct && !at->n && !at->instance &&
        d->instances == 1 && part && (!d->indexed || !st->ib.restart) &&
        (d->prim >= PipePrim::kTriangles || d->prim == PipePrim::kPoints) && st->rs.poly_front == abi::PipePolyMode::kFill &&
        st->rs.poly_back == abi::PipePolyMode::kFill && !st->edge.on && !st->rs.clip_mask &&
        !(flags & (abi::kPipeRsDepthClamp | abi::kPipeRsOffsetFill | abi::kPipeRsClipHalfZ)) &&
        !need_texgen && !sum && !two_side && !vmat && ff->fog == abi::PipeFog::kOff) {
        uint32_t uv_mask = 0;
        for (uint32_t u = 0; u < units; ++u)
            if (tex[u].floats && tex[u].floats <= 2) uv_mask |= 1u << u;
        ObjectDraw batch{d->prim, part, pos.floats && pos.floats <= 3 ? 3u : 4u, uv_mask, mvp.m, nm, lit && lamps == 1 ? lamp[0].dir : nullptr, this,
            [](void* ctx, uint32_t i, ObjectVertex& v) {
                auto& e = *static_cast<Engine*>(ctx);
                bool restart;
                const uint32_t id = e.index(e.at->pos + i, restart);
                e.load(e.pos, id, v.position);
                v.argb = e.const_argb;
                if (e.color.base) {
                    float color[4];
                    e.load(e.color, id, color);
                    v.argb = unorm8(color[3]) << 24 | unorm8(color[0]) << 16 | unorm8(color[1]) << 8 | unorm8(color[2]);
                }
                if (e.lit) e.load(e.normal, id, v.normal);
                for (uint32_t u = 0; u < e.units; ++u)
                    if (e.unit_mask >> u & 1u) e.load(e.tex[u], id, v.tex[u]);
            }};
        // A display list can supply the inline array verbatim apart from the
        // constant colour. Preserve the generic fetch for partial records.
        if (lit && !unit_mask && !color.base && pos.base && pos.floats == 4 && pos.stride == 28 &&
            !pos.divisor && pos.size >= 28 && normal.base == pos.base + 16 && normal.floats == 3 &&
            normal.stride == 28 && !normal.divisor && normal.size == pos.size - 16) {
            const uint64_t first = uint64_t{d->first} + at->pos;
            if (d->indexed && !d->base_vertex && st->ib.index_bytes == 2 && (first + part) * 2 <= st->ib.mem.size) {
                batch.xyzw_normal = pos.base;
                batch.index16 = reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(st->ib.mem.vram)) + first * 2;
                batch.records = pos.size / 28;
            } else if (!d->indexed && first + part <= pos.size / 28) {
                batch.xyzw_normal = pos.base + first * 28;
                batch.records = part;
            }
            batch.argb = const_argb;
        }
        if (dev->draw_object(dev, *st, batch)) {
            budget = budget > part ? budget - part : 0;
            at->pos += part;
            if (at->pos < d->count) return Result::kMore;
            at->pos = 0;
            ++at->instance;
            return Result::kDone;
        }
    }
    // Only report missing point smoothing when the host has to handle points.
    if ((flags & abi::kPipeRsPointSmooth) && !sprites &&
        (d->prim == PipePrim::kPoints || (d->prim >= PipePrim::kTriangles &&
         (st->rs.poly_front == abi::PipePolyMode::kPoint || st->rs.poly_back == abi::PipePolyMode::kPoint))))
        note("smooth points");
    Cursor& c = *at;
    if (d->prim == PipePrim::kTriangles && fast_shade && direct && direct_simple_uv &&
        direct_baked_xy && direct_baked_z && d->instances == 1u &&
        (!d->indexed || !st->ib.restart) && c.n == 0u && (c.pos % 3u) == 0u) {
        const abi::PipeCull cull = st->rs.cull;
        if (cull == abi::PipeCull::kFrontAndBack) {
            c.pos = 0u, ++c.instance;
            return flush() ? Result::kDone : Result::kFailed;
        }
        const bool flat = (flags & abi::kPipeRsFlatShade) != 0u;
        const uint32_t prov = (flags & abi::kPipeRsFlatFirst) ? 0u : 2u;
        const bool ccw = (flags & abi::kPipeRsFrontCcw) != 0u;
        const bool idx = d->indexed;
        const uint32_t ib_bytes = idx ? st->ib.index_bytes : 0u;
        const auto* ib_base = idx ? reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(st->ib.mem.vram)) : nullptr;
        const uint64_t ib_size = idx ? st->ib.mem.size : 0u;
        const uint32_t base_v = static_cast<uint32_t>(d->base_vertex);
        auto fetch_id = [&](uint32_t p) -> uint32_t {
            if (!idx) return d->first + p;
            const uint64_t off = (uint64_t{d->first} + p) * ib_bytes;
            if (off + ib_bytes > ib_size) return base_v;
            const uint8_t* ptr = ib_base + off;
            return (ib_bytes == 2u ? gpu::sw::ld16(ptr) : ib_bytes == 4u ? gpu::sw::ld32(ptr) : uint32_t{*ptr}) + base_v;
        };
        const uint32_t limit = d->count - (d->count % 3u);
        while (c.pos < limit) {
            const uint32_t i0 = fetch_id(c.pos);
            const uint32_t i1 = fetch_id(c.pos + 1u);
            const uint32_t i2 = fetch_id(c.pos + 2u);
            c.pos += 3u;
            uint32_t pin[3];
            TV* v0 = get(i0, pin, 0u);
            TV* v1 = get(i1, pin, 1u);
            TV* v2 = get(i2, pin, 2u);
            const uint32_t any = v0->code | v1->code | v2->code;
            if (!any) {
                const float area = (v1->win[0] - v0->win[0]) * (v2->win[1] - v0->win[1]) -
                                   (v2->win[0] - v0->win[0]) * (v1->win[1] - v0->win[1]);
                if (area != 0.0f) {
                    const bool front = (area < 0.0f) == ccw;
                    if (cull != (front ? abi::PipeCull::kFront : abi::PipeCull::kBack)) {
                        emit_direct_tri(v0, v1, v2, 0u, flat ? (prov ? v2 : v0) : nullptr, 0.0f);
                    }
                }
            } else if (!(v0->code & v1->code & v2->code)) {
                tri(i0, i1, i2, 7u, prov);
            }
            if (!ok) return Result::kFailed;
            const uint32_t used = 3u + extra;
            extra = 0u, budget = budget > used ? budget - used : 0u;
            if (!budget && c.pos < limit) return flush() ? Result::kMore : Result::kFailed;
        }
        c.pos = 0u, ++c.instance;
        return flush() ? Result::kDone : Result::kFailed;
    }
    for (;;) {
        bool restart, sep = false;
        const uint32_t id = index(c.pos, restart);
        const bool end = ++c.pos == d->count;
        if (restart) {
            end_strip();
        } else {
            if (!end && d->indexed && st->ib.restart) (void)index(c.pos, sep);
            put(id, end || sep);
        }
        if (end) {
            end_strip();
            c.pos = 0, ++c.instance;
            for (uint64_t& k : key) k = kNoKey; // attributes may step per instance
        }
        const uint32_t used = 1 + extra;
        extra = 0, budget = budget > used ? budget - used : 0;
        if (!ok) return Result::kFailed;
        if (c.instance == d->instances) return flush() ? Result::kDone : Result::kFailed;
        if (!budget) return flush() ? Result::kMore : Result::kFailed;
    }
}

Engine* g_engine; // one draw runs at a time, its buffers are kept

} // namespace

uint32_t tex_units(const pipe::State& st) {
    uint32_t m = 0;
    for (uint32_t u = 0; st.ff && u < abi::kPipeFixedUnits; ++u)
        if ((st.ff->unit[u].flags & abi::kPipeEnvEnable) && st.tex[1][u].bound()) m |= 1u << u;
    return m;
}

void forget(const pipe::State& st) {
    if (g_engine && g_engine->last_st == &st) {
        g_engine->last_st = nullptr;
        g_engine->last_ff = nullptr;
        g_engine->last_dev = nullptr;
    }
}

Result draw(FbDev* dev, const pipe::State& st, const pipe::Draw& d, Cursor& at, uint32_t& budget, Tris tris) {
    pnvtime::Scope timing(pnvtime::Geometry);
    if (!tris) tris = dev->draw_tris;
    if (!tris || !st.ff || d.prim > PipePrim::kPolygon || (d.indexed && !st.ib.index_bytes)) return Result::kFailed;
    if (!d.count || at.instance >= d.instances || (st.rs.flags & abi::kPipeRsDiscard)) return Result::kDone;
    if (!g_engine && !(g_engine = gpu::make<Engine>())) return Result::kFailed;
    g_engine->dev = dev, g_engine->tris = tris, g_engine->st = &st, g_engine->ff = st.ff, g_engine->d = &d, g_engine->at = &at;
    return g_engine->run(budget);
}

} // namespace fb::tnl
