// Draw fallback on the CPU: vertex program, clipping, culling, polygon modes, offset, line stipple, smooth lines
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/util/fallback_geom.h"
#include "abi/endian.h"
#include "common/mem.h"
#include "core/util/geom_rules.h"
#include "core/util/sw_fmt.h"

namespace fb::fallback {

namespace P = gpu::pipe;
namespace S = gpu::shader;
namespace ip = gpu::shader::interp;
namespace fm = gpu::fmath;
namespace gr = gpu::geom_rules;
using abi::PipeFmt;
using abi::PipePrim;

namespace {

constexpr uint32_t kOut = 8; // vertex words: clip position, window x, y, z and 1 / w, the outputs, the clip distances
constexpr uint32_t kNone = ~0u;
constexpr uint32_t kUserPlane = 7; // planes: x, y and z both ways, w > 0, then the user clip distances
constexpr float kWMin = 1e-30f;
enum : uint8_t { kSmooth, kLinear, kFlat };
constexpr uint8_t kEdge = 1, kDead = 2;

float f(uint32_t w) { return __builtin_bit_cast(float, w); }
uint32_t u(float x) { return __builtin_bit_cast(uint32_t, x); }

struct In {
    S::Sem sem = S::Sem::kGeneric;
    PipeFmt fmt = PipeFmt::kNone;
    const uint8_t* base = nullptr;
    uint64_t size = 0;
    uint32_t offset = 0, stride = 0, divisor = 0;
    uint32_t value[4] = {};
};

struct Ctx {
    const P::State& st;
    const P::Draw& d;
    const ip::Program* vs;
    const Params& p;
    Output& out;
    ip::Machine m;
    gpu::Vec<In> ins;
    uint32_t nout = 0, ncd = 0, stride = 0, pos = kNone;
    gpu::Vec<uint8_t> interp;  // of each carried output
    gpu::Vec<uint32_t> cd;     // enabled clip distances: output << 2 | component, kNone when not written
    gpu::Vec<uint32_t> pairs;  // two-sided colour: colour << 16 | back colour, carried outputs
    gpu::Vec<uint8_t> planes;
    gpu::Vec<uint32_t> pool, scratch; // shaded vertices, those of the primitive at hand
    gpu::Vec<uint8_t> flags;          // of the shaded vertices
    gpu::Vec<uint32_t> ids;           // shaded vertex of each position of the draw, kNone at restarts
    gpu::Vec<uint32_t> keys, slots;   // indexed draws: vertex id to shaded vertex
    gpu::Vec<uint32_t> cur, nxt;      // polygon being clipped
    gpu::Vec<uint8_t> fl, nfl;        // its edge flags: the edge to the next vertex is a boundary edge
    gpu::Vec<int32_t> snapped;        // its window x, then y, on the subpixel grid of the software pipe
    gpu::Vec<uint32_t> part[4];       // its pieces on either side of the depth range bounds
    gr::Range zr{0.0f, 1.0f};         // the depth range the offset vertices are clamped to, with zclamp
    bool zclamp = false;
    const uint8_t *ib = nullptr, *edge = nullptr;
    uint32_t instance = 0, counter = 0;
    float sx = 0, sy = 0, sz = 0, tx = 0, ty = 0, tz = 0;
    bool last = true, front_ccw = true, two_side = false, smooth = false, stipple = false, oom = false;
    bool outline_back = false; // the polygon whose outline or vertices are put is a back face

    Ctx(const P::State& s, const P::Draw& dr, const ip::Program* v, const Params& pa, Output& o)
        : st(s), d(dr), vs(v), p(pa), out(o) {}

    uint32_t* pv(uint32_t i) { return pool.data() + size_t{i} * stride; }
    uint32_t* sv(uint32_t i) { return scratch.data() + size_t{i} * stride; }
    uint32_t* outw(uint32_t* v, uint32_t i) { return v + kOut + i * 4u; }

    bool setup();
    void shade(const uint32_t* vid, const uint32_t* slot, uint32_t n);
    bool shade_draw();
    void segment(uint32_t s0, uint32_t n);

    float dist(const uint32_t* v, uint32_t pl) const {
        const float x = f(v[0]), y = f(v[1]), z = f(v[2]), w = f(v[3]);
        switch (pl) {
        case 0: return w + x;
        case 1: return w - x;
        case 2: return w + y;
        case 3: return w - y;
        case 4: return (st.rs.flags & abi::kPipeRsClipHalfZ) ? z : z + w;
        case 5: return w - z;
        case 6: return w - kWMin;
        default: return f(v[kOut + nout * 4u + pl - kUserPlane]);
        }
    }
    // a vertex the view volume's plane pl cut exactly on it, so that edges along the viewport lie on its border
    void on_plane(uint32_t* v, uint32_t pl) const {
        if (pl >= 6) return;
        const float w = f(v[3]);
        v[pl >> 1] = u(pl == 4 && (st.rs.flags & abi::kPipeRsClipHalfZ) ? 0.0f : pl & 1u ? w : -w);
    }
    uint32_t copy_in(uint32_t pool_vertex);
    uint32_t alloc() {
        const size_t at = scratch.size();
        if (!scratch.resize(at + stride)) return oom = true, kNone;
        return static_cast<uint32_t>(at / stride);
    }
    void flat(uint32_t s, const uint32_t* from) {
        for (uint32_t i = 0; i < nout; ++i)
            if (interp[i] == kFlat) __builtin_memcpy(outw(sv(s), i), outw(const_cast<uint32_t*>(from), i), 16);
    }
    void window(uint32_t s) {
        uint32_t* v = sv(s);
        const float q = 1.0f / f(v[3]);
        v[4] = u(gr::window(f(v[0]), q, sx, tx)), v[5] = u(gr::window(f(v[1]), q, sy, ty)), v[6] = u(gr::window(f(v[2]), q, sz, tz));
        v[7] = u(q);
    }
    // clip position components in mask from the window position
    void to_clip(uint32_t* v, uint32_t mask) {
        const float w = f(v[3]), s[3] = {sx, sy, sz}, t[3] = {tx, ty, tz};
        for (uint32_t c = 0; c < 3; ++c)
            if (mask >> c & 1u) v[c] = u(s[c] != 0.0f ? (f(v[4 + c]) - t[c]) / s[c] * w : 0.0f);
    }
    uint32_t lerp(uint32_t a, uint32_t b, float t);
    uint32_t screen_lerp(uint32_t a, uint32_t b, float t);
    void put(uint32_t s, Kind k, float ox = 0.0f, float oy = 0.0f, const float* geo = nullptr);
    void emit_line(uint32_t a, uint32_t b);
    void line_out(uint32_t a, uint32_t b);
    void point(uint32_t a);
    void line(uint32_t a, uint32_t b, uint32_t pv, bool reset);
    void polygon(const uint32_t* v, uint32_t n, uint32_t pv);
    bool split(const gpu::Vec<uint32_t>& in, float d, gpu::Vec<uint32_t>& lo, gpu::Vec<uint32_t>& hi);
    void fill();
};

bool Ctx::setup() {
    const S::Module& ir = *st.vs_ir;
    const ip::Info& vi = ip::info(vs);
    nout = static_cast<uint32_t>(out.outputs.size());
    for (uint32_t k = 0; k < 8; ++k)
        if (st.rs.clip_mask >> k & 1u) {
            uint32_t src = kNone;
            for (uint32_t o = 0; o < vi.outputs; ++o) {
                const S::Io& io = ip::output(vs, o);
                if (io.sem == S::Sem::kClipDist && io.index == k / 4u && (io.mask >> (k % 4u) & 1u)) src = o << 2 | k % 4u;
            }
            if (!cd.push(src)) return false;
        }
    ncd = static_cast<uint32_t>(cd.size());
    stride = kOut + nout * 4u + ncd;
    out.stride = 4u + nout * 4u + (p.coverage ? 4u : 0u);
    for (uint32_t o = 0; o < vi.outputs; ++o)
        if (ip::output(vs, o).sem == S::Sem::kPosition) pos = o;
    if (pos == kNone) return false;
    const uint32_t fl_ = st.rs.flags;
    for (uint32_t i = 0; i < nout; ++i) {
        const S::Io& io = ip::output(vs, out.outputs[i]);
        uint8_t k = kSmooth;
        const S::Sem want = io.sem == S::Sem::kBackColor ? S::Sem::kColor : io.sem;
        for (uint32_t j = 0; st.fs_ir && j < st.fs_ir->inputs.size(); ++j) {
            const S::Io& in = st.fs_ir->inputs[j];
            if (in.sem == want && in.index == io.index)
                k = in.interp == S::Interp::kFlat ? kFlat : in.interp == S::Interp::kNoPerspective ? kLinear : kSmooth;
        }
        if ((fl_ & abi::kPipeRsFlatShade) && (io.sem == S::Sem::kColor || io.sem == S::Sem::kBackColor)) k = kFlat;
        if (!interp.push(k)) return false;
    }
    if (fl_ & abi::kPipeRsTwoSide)
        for (uint32_t i = 0; i < nout; ++i) {
            const S::Io& c = ip::output(vs, out.outputs[i]);
            if (c.sem != S::Sem::kColor) continue;
            for (uint32_t j = 0; j < nout; ++j) {
                const S::Io& b = ip::output(vs, out.outputs[j]);
                if (b.sem == S::Sem::kBackColor && b.index == c.index && !pairs.push(i << 16 | j)) return false;
            }
        }
    // w first, so that the other planes see finite positions; x and y clip to the viewport as in draw_pipe_clip.c
    if (!planes.push(6)) return false;
    if (!(fl_ & abi::kPipeRsDepthClamp) && (!planes.push(4) || !planes.push(5))) return false;
    for (uint8_t pl = 0; pl < 4; ++pl)
        if (!planes.push(pl)) return false;
    for (uint32_t k = 0; k < ncd; ++k)
        if (!planes.push(static_cast<uint8_t>(kUserPlane + k))) return false;

    const P::Viewport& v = st.vp;
    sx = v.w * 0.5f, sy = v.h * 0.5f, tx = v.x + sx, ty = v.y + sy;
    if (fl_ & abi::kPipeRsClipHalfZ) sz = v.zfar - v.znear, tz = v.znear;
    else sz = (v.zfar - v.znear) * 0.5f, tz = (v.zfar + v.znear) * 0.5f;
    last = !(fl_ & abi::kPipeRsFlatFirst), front_ccw = fl_ & abi::kPipeRsFrontCcw, two_side = fl_ & abi::kPipeRsTwoSide;
    smooth = fl_ & abi::kPipeRsLineSmooth, stipple = fl_ & abi::kPipeRsLineStipple;

    if (!m.bind(vs)) return false;
    for (const S::ConstBuf& cb : ir.cbufs) {
        if (cb.binding >= P::kMaxCbufs) continue;
        uint32_t bytes = 0;
        const uint8_t* c = p.cbuf(st.cb[0][cb.binding], bytes);
        m.set_cbuf(cb.binding, c, c ? bytes : 0u);
    }
    for (uint32_t i = 0; i < vi.inputs; ++i) {
        const S::Io& io = ip::input(vs, i);
        In in;
        in.sem = io.sem;
        if (io.sem == S::Sem::kGeneric && io.index < P::kMaxAttribs) {
            const uint32_t loc = io.index;
            for (uint32_t c = 0; c < 4; ++c) in.value[c] = st.attrib_value[loc][c];
            for (uint32_t a = 0; a < st.nattrib && a < P::kMaxAttribs; ++a) {
                const P::Attrib& at = st.attrib[a];
                if (at.location != loc || at.slot >= P::kMaxVertexBuffers || !P::fmt_is_vertex(at.fmt)) continue;
                const P::VertexBuffer& vb = st.vb[at.slot];
                in.fmt = at.fmt, in.base = p.mem(vb.mem), in.size = vb.mem.size;
                in.offset = at.offset, in.stride = vb.stride, in.divisor = vb.divisor;
            }
        }
        if (!ins.push(in)) return false;
    }
    if (d.indexed) {
        const uint32_t b = st.ib.index_bytes;
        if (b != 1 && b != 2 && b != 4) return false;
        ib = p.mem(st.ib.mem);
    }
    if (st.edge.on) edge = p.mem(st.edge.mem);
    return true;
}

void Ctx::shade(const uint32_t* vid, const uint32_t* slot, uint32_t n) {
    for (uint32_t i = 0; i < ins.size(); ++i) {
        const In& in = ins[i];
        for (uint32_t l = 0; l < n; ++l) {
            uint32_t v[4] = {in.value[0], in.value[1], in.value[2], in.value[3]};
            if (in.sem == S::Sem::kVertexId) {
                v[0] = v[1] = v[2] = v[3] = vid[l];
            } else if (in.sem == S::Sem::kInstanceId) {
                v[0] = v[1] = v[2] = v[3] = instance;
            } else if (in.sem != S::Sem::kGeneric) {
                v[0] = v[1] = v[2] = v[3] = 0;
            } else if (in.fmt != PipeFmt::kNone) {
                const uint64_t elem = in.divisor ? uint64_t{d.base_instance} + instance / in.divisor : vid[l];
                const uint64_t off = in.offset + elem * in.stride, bytes = P::fmt_info(in.fmt).bytes;
                gpu::sw::fetch_attr(in.fmt, in.base && off <= in.size && bytes <= in.size - off ? in.base + off : nullptr, v);
            }
            ip::Reg* r = m.in(i, 0, l / ip::kLanes);
            for (uint32_t c = 0; c < 4; ++c) r->v[c][l % ip::kLanes] = v[c];
        }
    }
    const uint32_t alive = m.run((1u << n) - 1u, false);
    for (uint32_t l = 0; l < n; ++l) {
        const uint32_t g = l / ip::kLanes, k = l % ip::kLanes;
        uint32_t* v = pv(slot[l]);
        const ip::Reg& ps = *m.out(pos, g);
        bool dead = !(alive >> l & 1u);
        for (uint32_t c = 0; c < 4; ++c) v[c] = ps.v[c][k], dead |= !fm::isfinite(f(v[c]));
        for (uint32_t i = 0; i < nout; ++i) {
            const ip::Reg& r = *m.out(out.outputs[i], g);
            for (uint32_t c = 0; c < 4; ++c) v[kOut + i * 4u + c] = r.v[c][k];
        }
        for (uint32_t j = 0; j < ncd; ++j)
            v[kOut + nout * 4u + j] = cd[j] == kNone ? 0u : m.out(cd[j] >> 2, g)->v[cd[j] & 3u][k];
        uint8_t e = kEdge;
        if (edge) {
            const uint64_t off = uint64_t{vid[l]} * st.edge.stride;
            e = off < st.edge.mem.size && !edge[off] ? 0 : kEdge;
        }
        flags[slot[l]] = static_cast<uint8_t>(e | (dead ? kDead : 0));
    }
}

bool Ctx::shade_draw() {
    pool.clear(), flags.clear();
    if (!ids.resize(d.count)) return false;
    uint32_t mask = 0;
    if (d.indexed) {
        uint32_t n = 16;
        while (n < d.count * 2u && n < (1u << 30)) n *= 2;
        if (!keys.resize(n) || !slots.resize(n)) return false;
        for (uint32_t i = 0; i < n; ++i) slots[i] = kNone;
        mask = n - 1u;
    }
    uint32_t vids[ip::kRunLanes], sl[ip::kRunLanes], np = 0;
    const uint32_t size = st.ib.index_bytes;
    for (uint32_t i = 0; i < d.count; ++i) {
        uint32_t vid = d.first + i;
        if (d.indexed) {
            const uint64_t off = (uint64_t{d.first} + i) * size;
            uint32_t raw = 0;
            if (ib && off + size <= st.ib.mem.size)
                raw = size == 1 ? ib[off] : size == 2 ? abi::rd_le16(ib + off) : abi::rd_le32(ib + off);
            if (st.ib.restart && raw == st.ib.restart_index) {
                ids[i] = kNone;
                continue;
            }
            vid = raw + static_cast<uint32_t>(d.base_vertex);
            uint32_t h = (vid * 0x9e3779b1u) & mask;
            while (slots[h] != kNone && keys[h] != vid) h = (h + 1u) & mask;
            if (slots[h] != kNone) {
                ids[i] = slots[h];
                continue;
            }
            keys[h] = vid, slots[h] = static_cast<uint32_t>(flags.size());
        }
        const uint32_t s = static_cast<uint32_t>(flags.size());
        if (!pool.resize(pool.size() + stride) || !flags.push(0)) return false;
        ids[i] = s, vids[np] = vid, sl[np] = s;
        if (++np == ip::kRunLanes) shade(vids, sl, np), np = 0;
    }
    if (np) shade(vids, sl, np);
    return true;
}

uint32_t Ctx::copy_in(uint32_t v) {
    const uint32_t s = alloc();
    if (s != kNone) __builtin_memcpy(sv(s), pv(v), size_t{stride} * 4u);
    return s;
}

// Clip space point at t from a (inside) to b; noperspective outputs at the matching window parameter
uint32_t Ctx::lerp(uint32_t a, uint32_t b, float t) {
    const uint32_t n = alloc();
    if (n == kNone) return kNone;
    const uint32_t *x = sv(a), *y = sv(b);
    uint32_t* r = sv(n);
    for (uint32_t c = 0; c < 4; ++c) r[c] = u(gr::lerp(f(x[c]), f(y[c]), t));
    const float ts = gr::window_t(t, f(x[3]), f(y[3]));
    for (uint32_t i = 0; i < nout; ++i) {
        const uint32_t at = kOut + i * 4u;
        const float k = interp[i] == kLinear ? ts : t;
        for (uint32_t c = 0; c < 4; ++c)
            r[at + c] = interp[i] == kFlat ? x[at + c] : u(gr::lerp(f(x[at + c]), f(y[at + c]), k));
    }
    for (uint32_t j = 0; j < ncd; ++j) {
        const uint32_t at = kOut + nout * 4u + j;
        r[at] = u(gr::lerp(f(x[at]), f(y[at]), t));
    }
    return n;
}

// Window space point at t from a to b (stipple dashes): perspective-correct outputs, the clip position from the viewport
uint32_t Ctx::screen_lerp(uint32_t a, uint32_t b, float t) {
    const uint32_t n = alloc();
    if (n == kNone) return kNone;
    const uint32_t *x = sv(a), *y = sv(b);
    uint32_t* r = sv(n);
    for (uint32_t c = 4; c < 8; ++c) r[c] = u(f(x[c]) + (f(y[c]) - f(x[c])) * t);
    const float qa = f(x[7]), qb = f(y[7]), q = f(r[7]);
    const float ka = q != 0.0f ? (1.0f - t) * qa / q : 1.0f - t, kb = q != 0.0f ? t * qb / q : t;
    r[3] = u(1.0f / q);
    to_clip(r, 7);
    for (uint32_t i = 0; i < nout; ++i) {
        const uint32_t at = kOut + i * 4u;
        for (uint32_t c = 0; c < 4; ++c) {
            const float va = f(x[at + c]), vb = f(y[at + c]);
            r[at + c] = interp[i] == kFlat ? x[at + c] : interp[i] == kLinear ? u(va + (vb - va) * t) : u(va * ka + vb * kb);
        }
    }
    return n;
}

// The vertex for the hardware, its window position moved by (ox, oy)
void Ctx::put(uint32_t s, Kind k, float ox, float oy, const float* geo) {
    const bool back = k != Kind::kTriangles && outline_back;
    if (out.runs.empty() || out.runs.back().kind != k || out.runs.back().back != back) {
        if (!out.runs.push({k, static_cast<uint32_t>(out.words.size() / out.stride), 0, back})) return void(oom = true);
    }
    const size_t at = out.words.size();
    if (!out.words.resize(at + out.stride)) return void(oom = true);
    uint32_t* w = out.words.data() + at;
    uint32_t* v = sv(s);
    uint32_t c[8];
    __builtin_memcpy(c, v, 32);
    uint32_t mask = 0;
    if (ox != 0.0f || oy != 0.0f) c[4] = u(f(c[4]) + ox), c[5] = u(f(c[5]) + oy), mask = 3;
    if (zclamp) c[6] = u(fm::clamp(f(c[6]), zr.lo, zr.hi)), mask |= 4;
    if (mask) to_clip(c, mask);
    __builtin_memcpy(w, c, 16);
    __builtin_memcpy(w + 4, v + kOut, size_t{nout} * 16u);
    if (p.coverage)
        for (uint32_t i = 0; i < 4; ++i) w[4u + nout * 4u + i] = geo ? u(geo[i]) : 0u;
    ++out.runs.back().count;
}

// A smooth line as draw's aaline stage makes it (grate_draw_fallback.c aaline_quad): half a pixel longer at both
// ends, half the width plus half a pixel wide, at least one, with the coverage geometry of nir_lower_aaline_fs
void Ctx::emit_line(uint32_t a, uint32_t b) {
    const float dx = f(sv(b)[4]) - f(sv(a)[4]), dy = f(sv(b)[5]) - f(sv(a)[5]);
    if (smooth) {
        const float lw = st.rs.line_width, hw = lw <= 1.0f ? 1.0f : 0.5f * lw + 0.5f;
        const float len = fm::sqrt(dx * dx + dy * dy), c = len > 0.0f ? dx / len : 1.0f, s = len > 0.0f ? dy / len : 0.0f;
        const float hl = 0.5f * len + 0.5f;
        static constexpr uint8_t kTri[6] = {2, 1, 0, 3, 1, 2};
        for (uint8_t k : kTri) {
            const float l = k < 2 ? -0.5f : 0.5f, w = k & 1 ? -hw : hw;
            const float geo[4] = {k & 1 ? hw : -hw, hw, k < 2 ? -hl : hl, hl};
            put(k < 2 ? a : b, Kind::kAaQuads, l * c - w * s, l * s + w * c, geo);
        }
        return;
    }
    // the rasterizer lights the pixel centres in [min, max) of the major axis, GL (end, start] for a line running
    // down it: such a line moves a subpixel step up (grate_draw_fallback.c correct_line)
    const bool ymajor = fm::fabs(dx) < fm::fabs(dy);
    const float n = (ymajor ? dy : dx) < 0.0f ? p.line_nudge : 0.0f;
    uint32_t seg[4] = {a, b, kNone, kNone}, ns = 2;
    if (zclamp) {
        // the half-open pieces of an offset line light its pixels, each clamping its depth as the fragments
        const float za = f(sv(a)[6]), zb = f(sv(b)[6]);
        const float bound[2] = {zr.lo, zr.hi};
        float t[2];
        uint32_t nt = 0;
        for (float d : bound)
            if ((za < d && zb > d) || (za > d && zb < d)) t[nt++] = (d - za) / (zb - za);
        if (nt == 2 && t[1] < t[0]) {
            const float k = t[0];
            t[0] = t[1], t[1] = k;
        }
        for (uint32_t i = 0; i < nt; ++i) {
            const uint32_t x = screen_lerp(a, b, t[i]);
            if (x == kNone) return;
            seg[ns - 1] = x, seg[ns++] = b;
        }
    }
    for (uint32_t i = 0; i + 1u < ns; ++i) {
        put(seg[i], Kind::kLines, ymajor ? 0.0f : n, ymajor ? n : 0.0f);
        put(seg[i + 1u], Kind::kLines, ymajor ? 0.0f : n, ymajor ? n : 0.0f);
    }
}

// Line stipple (GL 2.1 section 3.4.2): one pattern bit per fragment, as the software pipe counts them (the length for
// smooth lines as draw's stipple stage), the counter going on across the lines until a reset
void Ctx::line_out(uint32_t a, uint32_t b) {
    if (!stipple) return emit_line(a, b);
    const float dx = f(sv(b)[4]) - f(sv(a)[4]), dy = f(sv(b)[5]) - f(sv(a)[5]);
    const uint32_t factor = st.rs.line_factor ? st.rs.line_factor : 1u, pattern = st.rs.line_pattern;
    auto dash = [&](float t0, float t1) {
        const uint32_t s0 = t0 > 0.0f ? screen_lerp(a, b, t0) : a, s1 = t1 < 1.0f ? screen_lerp(a, b, t1) : b;
        if (s0 != kNone && s1 != kNone) emit_line(s0, s1);
    };
    auto bit = [&](uint32_t i) { return pattern >> ((counter + i) / factor & 15u) & 1u; };
    if (!smooth) {
        // one pattern bit per fragment, dashes cut at the pixel borders between fragments; with the rasterizer's grid
        // the fragments of the line on it, cut where the line crosses the grid
        const float fs = static_cast<float>(p.subpixels);
        auto grid = [&](float w) { return p.subpixels ? static_cast<float>(fm::iround(w * fs)) / fs : w; };
        const float gx = grid(f(sv(b)[4])) - grid(f(sv(a)[4])), gy = grid(f(sv(b)[5])) - grid(f(sv(a)[5]));
        const uint32_t c = fm::fabs(gx) < fm::fabs(gy) ? 5u : 4u, o = 9u - c;
        const float a0 = grid(f(sv(a)[c])), b0 = grid(f(sv(b)[c])), a1 = grid(f(sv(a)[o])), b1 = grid(f(sv(b)[o]));
        const gr::LineSpan sp = gr::line_span(a0, b0);
        // a dash end at window parameter t, on the line between the ends on the grid at major coordinate m
        auto at = [&](float t, float m) -> uint32_t {
            const uint32_t v = screen_lerp(a, b, t);
            if (v != kNone) {
                uint32_t* r = sv(v);
                r[c] = u(m), r[o] = u(a1 + (b1 - a1) * t);
                to_clip(r, 3);
            }
            return v;
        };
        auto border = [&](uint32_t i) -> uint32_t {
            const int32_t k = sp.first + static_cast<int32_t>(i) * sp.step;
            const float m = gr::grid_cut(static_cast<float>(sp.step > 0 ? k : k + 1), a0, b0, a1, b1, p.subpixels), t = (m - a0) / (b0 - a0);
            if (!(t > 0.0f) || !(t < 1.0f)) return t > 0.0f ? b : a;
            return p.subpixels ? at(t, m) : screen_lerp(a, b, t);
        };
        for (uint32_t i = 0; i < sp.count; ++i) {
            if (!bit(i)) continue;
            uint32_t e = i;
            while (e + 1u < sp.count && bit(e + 1u)) ++e;
            const uint32_t s0 = i ? border(i) : p.subpixels ? at(0.0f, a0) : a;
            const uint32_t s1 = e + 1u < sp.count ? border(e + 1u) : p.subpixels ? at(1.0f, b0) : b;
            if (s0 != kNone && s1 != kNone) emit_line(s0, s1);
            i = e;
        }
        counter += sp.count;
        return;
    }
    const float len = fm::sqrt(dx * dx + dy * dy);
    const uint32_t n = fm::isfinite(len) ? static_cast<uint32_t>(fm::ceil(len)) : 0u;
    bool on = false;
    uint32_t start = 0;
    for (uint32_t i = 0; i < n; ++i) {
        if (bit(i) == on) continue;
        if (on) dash(static_cast<float>(start) / len, static_cast<float>(i) / len);
        else start = i;
        on = !on;
    }
    if (on && static_cast<float>(start) < len) dash(static_cast<float>(start) / len, 1.0f);
    counter += n;
}

// Points are clipped by their centre
void Ctx::point(uint32_t a) {
    if (flags[a] & kDead) return;
    for (uint8_t pl : planes)
        if (!(dist(pv(a), pl) >= 0.0f)) return;
    scratch.clear();
    const uint32_t s = copy_in(a);
    if (s == kNone) return;
    window(s);
    put(s, Kind::kPoints);
}

void Ctx::line(uint32_t a, uint32_t b, uint32_t prov, bool reset) {
    if (reset) counter = 0;
    if ((flags[a] | flags[b]) & kDead) return;
    scratch.clear();
    const uint32_t sa = copy_in(a), sb = copy_in(b);
    if (sa == kNone || sb == kNone) return;
    flat(sa, pv(prov)), flat(sb, pv(prov));
    float t0 = 0.0f, t1 = 1.0f;
    for (uint8_t pl : planes) {
        const float da = dist(sv(sa), pl), db = dist(sv(sb), pl);
        const bool ia = da >= 0.0f, ib_ = db >= 0.0f;
        if (!ia && !ib_) return;
        if (!ia) t0 = fm::max(t0, gr::clip_t(da, db));
        else if (!ib_) t1 = fm::min(t1, gr::clip_t(da, db));
    }
    if (!(t0 < t1)) return;
    const uint32_t na = t0 > 0.0f ? lerp(sa, sb, t0) : sa, nb = t1 < 1.0f ? lerp(sa, sb, t1) : sb;
    if (na == kNone || nb == kNone) return;
    window(na), window(nb);
    line_out(na, nb);
}

// A polygon through clipping, culling, two-sided colour, offset and its face's mode. Clipping keeps the boundary
// edges; the new ones along every clip plane are boundary edges (GL 4.6 compatibility 13.7, as the software pipe)
void Ctx::polygon(const uint32_t* v, uint32_t n, uint32_t prov) {
    for (uint32_t j = 0; j < n; ++j)
        if (flags[v[j]] & kDead) return;
    scratch.clear(), cur.clear(), fl.clear();
    for (uint32_t j = 0; j < n; ++j) {
        const uint32_t s = copy_in(v[j]);
        if (s == kNone || !cur.push(s) || !fl.push(flags[v[j]] & kEdge)) return void(oom = true);
        flat(s, pv(v[prov]));
    }
    for (uint8_t pl : planes) {
        bool all = true, none = true;
        for (uint32_t s : cur) {
            const bool in = dist(sv(s), pl) >= 0.0f;
            all &= in, none &= !in;
        }
        if (all) continue;
        if (none) return;
        nxt.clear(), nfl.clear();
        for (uint32_t i = 0; i < cur.size(); ++i) {
            const uint32_t a = cur[i], b = cur[(i + 1u) % cur.size()];
            const float da = dist(sv(a), pl), db = dist(sv(b), pl);
            const bool ia = da >= 0.0f, ib_ = db >= 0.0f;
            if (ia && (!nxt.push(a) || !nfl.push(fl[i]))) return void(oom = true);
            if (ia == ib_) continue;
            const uint32_t x = ia ? lerp(a, b, gr::clip_t(da, db)) : lerp(b, a, gr::clip_t(db, da));
            const uint8_t e = ia ? kEdge : fl[i];
            if (x == kNone || !nxt.push(x) || !nfl.push(e)) return void(oom = true);
            on_plane(sv(x), pl);
        }
        cur.swap(nxt), fl.swap(nfl);
        if (cur.size() < 3) return;
    }
    n = static_cast<uint32_t>(cur.size());
    for (uint32_t s : cur) window(s);
    // facing and culling from the snapped positions, as the software pipe: zero area is a back face, which modes LINE
    // and POINT draw (GL 4.6 14.6.1)
    if (!snapped.resize(size_t{n} * 2u)) return void(oom = true);
    int32_t *X = snapped.data(), *Y = X + n;
    for (uint32_t i = 0; i < n; ++i) X[i] = gr::snap(f(sv(cur[i])[4])), Y[i] = gr::snap(f(sv(cur[i])[5]));
    uint32_t bi;
    const int64_t area = gr::fan_area(X, Y, n, bi);
    const bool front = area && (area < 0) == front_ccw;
    const abi::PipeCull cull = st.rs.cull;
    if (cull == abi::PipeCull::kFrontAndBack || (cull == abi::PipeCull::kFront && front) ||
        (cull == abi::PipeCull::kBack && !front))
        return;
    const abi::PipePolyMode mode = front ? st.rs.poly_front : st.rs.poly_back;
    if (!area && mode == abi::PipePolyMode::kFill) return;
    // lines and points have no facing for the hardware: their colours are those of the polygon's face
    if (two_side && !front && mode != abi::PipePolyMode::kFill)
        for (uint32_t s : cur)
            for (uint32_t pr : pairs) __builtin_memcpy(outw(sv(s), pr >> 16), outw(sv(s), pr & 0xffffu), 16);
    const uint32_t oflag = mode == abi::PipePolyMode::kFill   ? abi::kPipeRsOffsetFill
                           : mode == abi::PipePolyMode::kLine ? abi::kPipeRsOffsetLine
                                                              : abi::kPipeRsOffsetPoint;
    if (st.rs.flags & oflag) {
        const int32_t tx[3] = {X[0], X[bi], X[bi + 1u]}, ty[3] = {Y[0], Y[bi], Y[bi + 1u]};
        const float z[3] = {f(sv(cur[0])[6]), f(sv(cur[bi])[6]), f(sv(cur[bi + 1u])[6])};
        float zmax = 0.0f;
        for (uint32_t s : cur) zmax = fm::max(zmax, fm::fabs(f(sv(s)[6])));
        const float o = gr::offset(tx, ty, z, p.zres, zmax, st.rs);
        for (uint32_t s : cur) sv(s)[6] = u(f(sv(s)[6]) + o), to_clip(sv(s), 4);
        zr = gr::depth_range(st.vp.znear, st.vp.zfar, st.rs.flags & abi::kPipeRsDepthClamp);
        zclamp = !p.clamps_depth;
    }
    outline_back = !front;
    if (mode == abi::PipePolyMode::kFill) {
        fill();
    } else if (mode == abi::PipePolyMode::kLine) {
        counter = 0;
        for (uint32_t i = 0; i < n; ++i)
            if (fl[i]) line_out(cur[i], cur[(i + 1u) % n]);
    } else {
        for (uint32_t i = 0; i < n; ++i)
            if (fl[i]) put(cur[i], Kind::kPoints);
    }
    zclamp = outline_back = false;
}

// The pieces of polygon in with window depth at most d (lo) and at least d (hi), sharing the vertices of the cut at
// depth d, interpolated from the end below d
bool Ctx::split(const gpu::Vec<uint32_t>& in, float d, gpu::Vec<uint32_t>& lo, gpu::Vec<uint32_t>& hi) {
    lo.clear(), hi.clear();
    bool below = false, above = false;
    for (uint32_t s : in) below |= f(sv(s)[6]) < d, above |= f(sv(s)[6]) > d;
    for (uint32_t i = 0; i < in.size(); ++i) {
        const uint32_t a = in[i], b = in[(i + 1u) % in.size()];
        const float da = f(sv(a)[6]) - d, db = f(sv(b)[6]) - d;
        if (!above || !below) {
            if (!(above ? hi : lo).push(a)) return false;
            continue;
        }
        if ((da <= 0.0f && !lo.push(a)) || (da >= 0.0f && !hi.push(a))) return false;
        if ((da < 0.0f && db > 0.0f) || (da > 0.0f && db < 0.0f)) {
            const uint32_t x = da < 0.0f ? screen_lerp(a, b, gr::clip_t(da, db)) : screen_lerp(b, a, gr::clip_t(db, da));
            if (x == kNone || !lo.push(x) || !hi.push(x)) return false;
            sv(x)[6] = u(d);
        }
    }
    return true;
}

// Filled polygons; with the offset split where the depth leaves its range, so that each piece clamps as the fragments
void Ctx::fill() {
    auto fan = [&](const gpu::Vec<uint32_t>& v) {
        for (uint32_t i = 1; i + 1u < v.size(); ++i) put(v[0], Kind::kTriangles), put(v[i], Kind::kTriangles), put(v[i + 1u], Kind::kTriangles);
    };
    if (!zclamp) return fan(cur);
    if (!split(cur, zr.hi, part[0], part[1]) || !split(part[0], zr.lo, part[2], part[3])) return void(oom = true);
    fan(part[2]), fan(part[3]), fan(part[1]);
}

void Ctx::segment(uint32_t s0, uint32_t n) {
    if (d.prim == PipePrim::kPolygon) {
        // one outline, the provoking vertex first in both conventions
        if (n >= 3) polygon(ids.data() + s0, n, 0);
        return;
    }
    outlines(d.prim, s0, n, last, [&](const uint32_t* o, uint32_t k, uint32_t prov) {
        uint32_t v[4];
        for (uint32_t j = 0; j < k; ++j) v[j] = ids[o[j]];
        if (k == 1) point(v[0]);
        else if (k == 2) line(v[0], v[1], v[prov], d.prim == PipePrim::kLines || o[0] == s0);
        else polygon(v, k, prov);
    });
}

} // namespace

bool carried(const S::Module& vs, gpu::Vec<uint32_t>& out) {
    out.clear();
    for (uint32_t o = 0; o < vs.outputs.size(); ++o) {
        const S::Sem s = vs.outputs[o].sem;
        if (s != S::Sem::kPosition && s != S::Sem::kClipDist && s != S::Sem::kCullDist && !out.push(o)) return false;
    }
    return true;
}

bool run(const P::State& st, const P::Draw& d, const ip::Program* vs, const Params& p, Output& out) {
    out.words.clear(), out.runs.clear();
    if (!st.vs_ir || !vs || !carried(*st.vs_ir, out.outputs)) return false;
    void* mem = usr::malloc(sizeof(Ctx));
    if (!mem) return false;
    Ctx* c = new (mem) Ctx(st, d, vs, p, out);
    bool ok = c->setup();
    if (ok && st.vp.w > 0.0f && st.vp.h != 0.0f) {
        for (c->instance = 0; ok && c->instance < d.instances; ++c->instance) {
            ok = c->shade_draw();
            for (uint32_t i = 0, s0 = 0; ok && i <= d.count; ++i) {
                if (i < d.count && c->ids[i] != kNone) continue;
                c->segment(s0, i - s0);
                s0 = i + 1u;
            }
        }
    }
    ok = ok && !c->oom && !out.words.failed() && !out.runs.failed();
    usr::destroy(c);
    return ok;
}

} // namespace fb::fallback
