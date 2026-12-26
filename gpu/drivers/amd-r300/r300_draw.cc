// amd-r300: programmable draws: fragment shaders on the pixel shader, the vertex stage on the PVS (r300_tcl.cc) or,
// where it cannot run, on the CPU (fallback_geom.cc) with its primitives as triangles in window space through the bypass
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/amd-r300/r300_pipe.h"
#include "drivers/amd-r300/r300_fs.h"
#include "drivers/amd-r300/r300_tcl.h"
#include "common/mem.h"
#include "core/util/geom_rules.h"

namespace fb::r300::prog {

namespace S = gpu::shader;
namespace ip = gpu::shader::interp;
using abi::PipePrim;

namespace {

// A fragment program for one draw state
struct Variant {
    fs::Key key;
    fs::Program fs;
    bool ok = false;
    const char* why = nullptr;
};

// A PVS program of a vertex shader: with a copy of the position for gl_FragCoord, depth clamp, linear outputs
struct CardVs {
    bool wpos = false, depth_clamp = false, psize = false, grid = false; // psize: the point size copied to tcl::kPsizeTex
    gpu::Vec<uint32_t> linear;
    tcl::Vs* vs = nullptr;
};

struct Shader {
    S::Stage stage = S::Stage::kVertex;
    ip::Program* cpu = nullptr;  // vertex shader: the CPU's program
    gpu::Vec<CardVs*> card;      // and the PVS's
    gpu::Vec<Variant*> variants;
};

// The VS outputs that feed noperspective fragment inputs
bool linear_outputs(const pipe::State& st, gpu::Vec<uint32_t>& o) {
    o.clear();
    for (const S::Io& in : st.fs_ir->inputs)
        if (in.interp == S::Interp::kNoPerspective)
            for (uint32_t i = 0; i < st.vs_ir->outputs.size(); ++i)
                if (st.vs_ir->outputs[i].sem == in.sem && st.vs_ir->outputs[i].index == in.index) (void)o.push(i);
    return !o.failed();
}

// The shader's PVS program for the draw, made on first use
tcl::Vs* card_vs(R300Dev* d, const pipe::State& st, Shader* vs, bool wpos, bool clamp, bool psize) {
    const bool grid = (st.rs.flags & abi::kPipeRsProgPointSize) && !(st.rs.flags & abi::kPipeRsPointSprite);
    gpu::Vec<uint32_t>& lin = d->pipe->linear;
    if (!linear_outputs(st, lin)) return nullptr;
    for (CardVs* c : vs->card) {
        bool same = c->wpos == wpos && c->depth_clamp == clamp && c->psize == psize && c->grid == grid && c->linear.size() == lin.size();
        for (uint32_t i = 0; same && i < lin.size(); ++i) same = c->linear[i] == lin[i];
        if (same) return c->vs;
    }
    CardVs* c = usr::make<CardVs>();
    if (!c) return nullptr;
    c->wpos = wpos, c->depth_clamp = clamp, c->psize = psize, c->grid = grid;
    if (!c->linear.copy_from(lin) || !vs->card.push(c)) return usr::destroy(c), nullptr;
    return c->vs = tcl::create(*st.vs_ir, d->is_r500, wpos, clamp, psize, grid, lin);
}

Shader* obj(pipe::Shader* s) { return reinterpret_cast<Shader*>(s); }

const uint8_t* mem_cpu(const pipe::Mem& m) {
    return m.size ? reinterpret_cast<const uint8_t*>(const_cast<const uint32_t*>(g_r300.base.pixels)) + m.vram : nullptr;
}
const uint8_t* cbuf_cpu(const pipe::CBuf& c, uint32_t& bytes) {
    bytes = c.bytes;
    if (c.cpu) return c.cpu;
    if (!c.mem.size) return bytes = 0, nullptr;
    if (bytes > c.mem.size || !bytes) bytes = static_cast<uint32_t>(c.mem.size);
    return mem_cpu(c.mem);
}

bool polygons(PipePrim p) { return p != PipePrim::kPoints && p != PipePrim::kLines && p != PipePrim::kLineStrip && p != PipePrim::kLineLoop; }

// Stipples in the fragment program: polygon stipple of filled polygons on both paths, line stipple of independent lines on
// chips with vertex engines (the GA's stipple coordinate); the pattern on the first unit the shader leaves free
// cpu: the draw takes the CPU's vertex stage, whose points are real squares
fs::Key key_of(const R300Dev* d, const pipe::State& st, PipePrim prim, bool cpu) {
    fs::Key k;
    k.r500 = d->is_r500;
    k.targets = static_cast<uint8_t>(st.ncolor ? st.ncolor : 1u);
    const uint32_t f = st.rs.flags;
    const bool fill = st.rs.poly_front == abi::PipePolyMode::kFill && st.rs.poly_back == abi::PipePolyMode::kFill;
    if ((f & abi::kPipeRsPolyStipple) && polygons(prim) && fill) k.stipple = fs::kStipplePoly;
    else if ((f & abi::kPipeRsLineStipple) && d->chip->vert_fpus && prim == PipePrim::kLines) k.stipple = fs::kStippleLine;
    uint32_t used = 0;
    for (const S::Sampler& s : st.fs_ir->samplers) used |= 1u << s.unit;
    while (k.stipple_unit < kTexUnits && (used >> k.stipple_unit & 1u)) ++k.stipple_unit;
    if (k.stipple_unit == kTexUnits) k.stipple = fs::kStippleNone, k.stipple_unit = 0;
    if (k.stipple == fs::kStippleNone) k.stipple_unit = 0;
    if (d->is_r500)
        for (const S::Sampler& s : st.fs_ir->samplers)
            if (s.unit < fs::kUnits) k.femu[s.unit] = float_emu(st.tex[pipe::kStageFs][s.unit]);
    if (d->chip->vert_fpus) k.clip = static_cast<uint8_t>(st.rs.clip_mask); // the CPU's vertex stage clips itself
    k.depth_clamp = f & abi::kPipeRsDepthClamp;
    // offset the SU cannot do: clamped, or into the program's depth with depth clamp; filled faces only
    k.offset = d->is_r500 && polygons(prim) && fill && (f & abi::kPipeRsOffsetFill) && (st.rs.offset_clamp != 0.0f || k.depth_clamp);
    // the position copy holds the vertices' x, y across the width of points and lines
    bool coord = false;
    for (const S::Io& in : st.fs_ir->inputs) coord |= in.sem == S::Sem::kFragCoord;
    k.fbuf_xy = coord && d->is_r500 && d->pipe->fbuf_xy && !(polygons(prim) && fill);
    if (coord && !d->is_r500 && d->chip->vert_fpus && !cpu && prim == PipePrim::kPoints) {
        bool psize = false;
        for (const S::Io& o : st.vs_ir->outputs) psize |= o.sem == S::Sem::kPointSize;
        k.pt_xy = psize && (f & abi::kPipeRsProgPointSize) ? 2 : 1;
    }
    return k;
}

// The binding of the stipple pattern, written to the reserved VRAM when it changed (after the work reading it)
pipe::TexBinding stipple_texture(R300Dev* d, const pipe::State& st, bool poly) {
    R300Pipe& g = *d->pipe;
    pipe::TexBinding b;
    pipe::Texture& t = b.tex;
    t.fmt = PipeFmt::kR8Unorm, t.width = poly ? 32u : 16u, t.height = poly ? 32u : 1u;
    t.mem.vram = d->ring_vram_off - kRingOffRel + (poly ? kPolyStippleOffRel : kLineStippleOffRel), t.mem.size = 2048;
    b.samp.min = b.samp.mag = abi::PipeFilter::kNearest, b.samp.mip = abi::PipeMipFilter::kNone;
    b.samp.wrap[0] = b.samp.wrap[1] = abi::PipeWrap::kRepeat;
    const bool same = poly ? g.poly_stipple_valid && !__builtin_memcmp(g.poly_stipple, st.rs.poly_stipple, sizeof g.poly_stipple)
                           : g.line_stipple_valid && g.line_stipple == st.rs.line_pattern;
    if (same) return b;
    if (poly ? g.poly_stipple_valid : g.line_stipple_valid) r300_hw_wait_idle(&d->base);
    const Layout l(t, rv350_mode(d));
    volatile uint8_t* px = reinterpret_cast<volatile uint8_t*>(d->base.pixels) + t.mem.vram;
    for (uint32_t y = 0; y < t.height; ++y)
        for (uint32_t x = 0; x < t.width; ++x) {
            const uint32_t bit = poly ? st.rs.poly_stipple[y] >> (31u - x) & 1u : uint32_t{st.rs.line_pattern} >> x & 1u;
            px[y * l.pitch(0) + x] = bit ? 0xffu : 0u;
        }
    if (poly) __builtin_memcpy(g.poly_stipple, st.rs.poly_stipple, sizeof g.poly_stipple), g.poly_stipple_valid = true;
    else g.line_stipple = st.rs.line_pattern, g.line_stipple_valid = true;
    r300_emit_reg(d, kRegTxInvalTags, 0u);
    return b;
}

Variant* variant(Shader& sh, const S::Module& ir, const fs::Key& key) {
    for (Variant* v : sh.variants)
        if (v->key == key) return v;
    Variant* v = usr::make<Variant>();
    if (!v) return nullptr;
    v->key = key;
    v->ok = fs::compile(ir, key, v->fs, &v->why);
    if (!sh.variants.push(v)) {
        usr::destroy(v);
        return nullptr;
    }
    return v;
}

// --- Inputs of the fragment program: one texture coordinate slot of the rasterizer each ---

enum Src : uint8_t { kOutput, kWpos, kPointCoord, kStippleOn, kNone }; // kStippleOn: a set bit of the line pattern
struct Slot {
    Src src = kNone;
    uint32_t out = 0, back = ~0u; // words of the output in a vertex of fallback::Output, of the back colour
    bool linear = false;          // noperspective: times w, the program takes 1 / w
};

struct Plan {
    Regs regs;
    float stipple_on = 0.0f; // the line stipple coordinate of a set pattern bit
    Variant* v = nullptr;
    Slot slot[kRsSlots];
    uint32_t nslots = 0, vsize = 0, psize = ~0u; // words of the point size output
    bool two_side = false;
    bool cpu = false; // the CPU's vertex stage, which offsets the vertices itself
    float sx = 0, sy = 0, sz = 0, tx = 0, ty = 0, tz = 0; // viewport
    pipe::Rect fb;
};

// Words of VS output (sem, index) in a vertex of o, ~0u: not carried
uint32_t out_word(const S::Module& vs, const fallback::Output& o, S::Sem sem, uint8_t index) {
    for (uint32_t i = 0; i < o.outputs.size(); ++i) {
        const S::Io& io = vs.outputs[o.outputs[i]];
        if (io.sem == sem && io.index == index) return 4u + 4u * i;
    }
    return ~0u;
}

// The draw state's checks of what the card takes, the fragment program among them
bool check(R300Dev* d, const pipe::State& st, PipePrim prim, const char*& why, Variant*& v, bool cpu) {
    if (!st.vs || !st.fs || !st.vs_ir || !st.fs_ir) return why = "draw: shaders", false;
    if (st.gs || st.tcs || st.tes) return why = "draw: geometry or tessellation", false;
    if (st.so.nbuf || (st.rs.flags & abi::kPipeRsDiscard)) return why = "draw: stream output", false;
    if (st.ncolor > kTargets) return why = "draw: render targets", false;
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (!st.color[i].valid() || !target_fmt(st.color[i].fmt, d->is_r500)) return why = "draw: colour target", false;
    // float targets: no logic op, blending of FP16 only and of all targets alike (one COMB_FCN clamps or not)
    bool fl = false, fixed = false;
    for (uint32_t i = 0; i < st.ncolor; ++i) (float_target(st.color[i].fmt) ? fl : fixed) = true;
    if (fl && st.blend[0].logic) return why = "draw: logic op on a float target", false;
    if (fl && st.blend[0].enable && !st.blend[0].logic) {
        if (fixed) return why = "draw: blending of float and fixed-point targets", false;
        for (uint32_t i = 0; i < st.ncolor; ++i)
            if (st.color[i].fmt == PipeFmt::kR32G32B32A32Float) return why = "draw: blending of an FP32 target", false;
    }
    if (st.zs.valid() && !depth_fmt(st.zs.fmt)) return why = "draw: depth format", false;
    if (st.views > 1) return why = "draw: viewports", false;
    // alpha to one after alpha to mask: the FG takes alpha from the program for both (r3xx FG_ALPHA_FUNC)
    if (target_samples(st) > 1 && (st.rs.flags & abi::kPipeRsMultisample) && st.ms.alpha_to_one) return why = "draw: alpha to one", false;
    // one invocation per pixel (r5xx 10.8)
    if ((st.rs.flags & abi::kPipeRsMultisample) && st.ms.per_sample(target_samples(st))) return why = "draw: sample shading", false;
    v = variant(*obj(st.fs), *st.fs_ir, key_of(d, st, prim, cpu));
    if (!v) return why = "draw: out of memory", false;
    if (!v->ok) return why = v->why ? v->why : "draw: fragment program", false;
    if (v->fs.inputs.size() > kRsSlots) return why = "draw: fragment inputs", false;
    for (uint32_t u = 0; u < fs::kUnits; ++u)
        if ((v->fs.units >> u & 1u) && !(v->key.stipple && u == v->key.stipple_unit) && !texture_ok(st.tex[pipe::kStageFs][u], max_dim(d), d->pipe->npot_mips, d->is_r500))
            return why = "draw: texture", false;
    return true;
}

// Constants of the program at draw time
void fill_consts(const pipe::State& st, const pipe::Rect& fb, fs::Program& p, const Plan& pl) {
    us::Program& u = p.prog;
    u.consts.clear();
    const pipe::CoordRows cr = pipe::coord_rows(st.rs.flags, st.rs.coord_row, fb.h);
    for (const fs::Const& c : p.consts) {
        float k[4] = {};
        switch (c.kind) {
        case fs::ConstKind::kImm: __builtin_memcpy(k, c.imm, sizeof(k)); break;
        case fs::ConstKind::kCbuf: {
            uint32_t bytes = 0;
            const uint8_t* b = c.buf < pipe::kMaxCbufs ? cbuf_cpu(st.cb[pipe::kStageFs][c.buf], bytes) : nullptr;
            if (b && uint64_t{c.index} * 16u + 16u <= bytes) __builtin_memcpy(k, b + c.index * 16u, sizeof(k));
            break;
        }
        case fs::ConstKind::kRectScale: {
            const pipe::Texture& t = st.tex[pipe::kStageFs][c.unit].tex;
            k[0] = 1.0f / static_cast<float>(t.width ? t.width : 1u), k[1] = 1.0f / static_cast<float>(t.height ? t.height : 1u);
            break;
        }
        case fs::ConstKind::kWposScale: k[0] = pl.sx, k[1] = cr.scale * pl.sy, k[2] = pl.sz; break;
        case fs::ConstKind::kWposOffset: k[0] = pl.tx, k[1] = cr.scale * pl.ty + cr.offset, k[2] = pl.tz; break;
        case fs::ConstKind::kFbufXy: k[0] = 1.0f, k[1] = cr.scale, k[2] = 0.5f, k[3] = cr.scale * 0.5f + cr.offset; break;
        case fs::ConstKind::kPointXy: { // as r300_tcl.cc's GA_POINT_SIZE, T down with GA_POINT_T0 1 at the lower left
            const uint32_t hp = static_cast<uint32_t>(point_width(st.rs.flags, st.rs.point_size) * (kSubpixels / 2u) + 0.5f);
            const bool lower = st.rs.flags & abi::kPipeRsPointSpriteLowerLeft;
            k[0] = static_cast<float>(2u * hp) / static_cast<float>(kSubpixels), k[1] = lower ? -cr.scale : cr.scale;
            k[2] = static_cast<float>(kSubpixels / 2u), k[3] = kMaxPointSize * static_cast<float>(kSubpixels / 2u);
            break;
        }
        case fs::ConstKind::kOffset: {
            const float c = st.rs.offset_clamp, inf = 3.0e38f, r = st.zs.fmt == PipeFmt::kZ16Unorm ? 2.0f / 65536.0f : 2.0f / 16777216.0f;
            k[0] = pl.cpu ? 0.0f : st.rs.offset_factor, k[1] = pl.cpu ? 0.0f : st.rs.offset_units * r;
            k[2] = c < 0.0f ? c : -inf, k[3] = c > 0.0f ? c : inf;
            break;
        }
        case fs::ConstKind::kShadow: { // the results of c.index on (r, 0, 0, 1) through the swizzle
            const pipe::TexBinding& b = st.tex[pipe::kStageFs][c.unit];
            const uint32_t f = b.samp.compare;
            const bool none = f > static_cast<uint32_t>(abi::PipeCompare::kAlways);
            const float r = c.index == 3 ? (none ? 1.0f : 0.0f) : !none && pipe::compare_fn(f, static_cast<int>(c.index) - 1) ? 1.0f : 0.0f;
            for (uint32_t i = 0; i < 4; ++i) {
                const uint8_t z = b.tex.swizzle[i];
                k[i] = z == abi::kPipeSwzR ? r : (z == abi::kPipeSwzA || z == abi::kPipeSwz1) && c.index != 3 ? 1.0f : 0.0f;
            }
            break;
        }
        case fs::ConstKind::kTexSize: {
            const pipe::TexBinding& b = st.tex[pipe::kStageFs][c.unit];
            uint32_t first, last;
            tx_levels_emu(b, first, last);
            const float e[3] = {static_cast<float>(Layout::dim(b.tex.width, first)), static_cast<float>(Layout::dim(b.tex.height, first)),
                                static_cast<float>(b.tex.target == PipeTexTarget::k3D ? Layout::dim(b.tex.depth, first) : 1u)};
            for (uint32_t i = 0; i < 3; ++i) k[i] = c.index ? 1.0f / e[i] : e[i];
            k[3] = c.index ? 0.0f : static_cast<float>(last - first);
            break;
        }
        case fs::ConstKind::kTexLod: {
            const pipe::Sampler& s = st.tex[pipe::kStageFs][c.unit].samp;
            k[0] = s.min_lod, k[1] = s.max_lod, k[2] = s.lod_bias, k[3] = s.max_lod_bias;
            break;
        }
        case fs::ConstKind::kTexBorder: {
            const pipe::TexBinding& b = st.tex[pipe::kStageFs][c.unit];
            float v[4];
            pipe::fmt_border(b.tex.fmt, b.samp.border, v);
            for (uint32_t i = 0; i < 4; ++i) {
                const uint8_t z = b.tex.swizzle[i];
                k[i] = z <= abi::kPipeSwzA ? v[z] : z == abi::kPipeSwz1 ? 1.0f : 0.0f;
            }
            break;
        }
        case fs::ConstKind::kDepthRange: {
            const float n = st.rs.flags & abi::kPipeRsClipHalfZ ? pl.tz : pl.tz - pl.sz, f = pl.tz + pl.sz;
            k[0] = n < f ? n : f, k[1] = n < f ? f : n;
            break;
        }
        }
        (void)u.add_const(k);
    }
}

// Vertices of nslots float4 texture coordinates after position and 1/w, each slot to the program's temporary
void vertex_regs(const R300Dev* d, const fs::Program& p, Plan& pl) {
    Regs& r = pl.regs;
    const uint32_t n = pl.nslots;
    for (uint32_t i = 0; i <= n; ++i) {
        const uint32_t w = psc(kPscFloat4, i ? kGaTex0 + i - 1u : kGaPos, i == n);
        r[kPsc0 + i / 2u] |= w << (i & 1u ? 16 : 0);
        r[kPscExt0 + i / 2u] |= kPscExtXyzw << (i & 1u ? 16 : 0);
    }
    r[kVtxStateCntl] = 0x5555u; // as the fixed-function vertices, UNVERIFIED: Mesa r300_state_derived.c:328-331
    r[kVsmVtxAssm] = 1u | ((1u << n) - 1u) << 10;
    r[kOutVtxFmt0] = kOutPos;
    for (uint32_t k = 0; k < n; ++k) r[kOutVtxFmt1] |= 4u << 3 * k;
    pl.vsize = 4u + 4u * n;
    r[kVtxSize] = pl.vsize;
    for (uint32_t i = 0; i < n; ++i) {
        const uint32_t temp = p.inputs[i].temp;
        if (d->is_r500) {
            r[kRsIp0 + i] = 4u * i | (4u * i + 1u) << 6 | (4u * i + 2u) << 12 | (4u * i + 3u) << 18;
            r[kRsInst0 + i] = p.inputs[i].io == fs::kFbufXy ? i << 12 | kRsColFbuf | temp << 18 : i | 1u << 4 | temp << 5;
        } else {
            r[kRsIp0 + i] = 4u * i | 0u << 13 | 1u << 16 | 2u << 19 | 3u << 22;
            r[kRsInst0 + i] = i | 1u << 3 | temp << 6;
        }
    }
    r[kRsCount] = rs_count(4u * n, 0u);
    r[kRsInstCount] = n ? n - 1u : 0u;
}

// The registers of the draw; false with why when the card cannot take it, failed when it took a part
bool plan(R300Dev* d, const pipe::State& st, PipePrim prim, Plan& pl, const char*& why, bool& skip, bool cpu = false) {
    skip = false;
    if (!check(d, st, prim, why, pl.v, cpu)) return false;
    fs::Program& p = pl.v->fs;
    const pipe::Surface& zs = st.zs;
    uint32_t w = max_dim(d), h = w;
    if (st.ncolor) w = st.color[0].width, h = st.color[0].height;
    for (uint32_t i = 1; i < st.ncolor; ++i) w = w < st.color[i].width ? w : st.color[i].width, h = h < st.color[i].height ? h : st.color[i].height;
    if (zs.valid()) w = w < zs.width ? w : zs.width, h = h < zs.height ? h : zs.height;
    if (!st.ncolor && !zs.valid()) return why = "draw: no target", false;
    pipe::Rect clip;
    if (!clip_rect(st, w, h, clip)) return skip = true, true;
    Regs& r = pl.regs;
    scissor_regs(d, clip, r), bypass_regs(d, r);
    if (!target_regs(d, st.color, st.ncolor, zs, r)) return why = "draw: targets", false;
    const pipe::Viewport& vp = st.vp;
    pl.sx = vp.w * 0.5f, pl.sy = vp.h * 0.5f, pl.tx = vp.x + pl.sx, pl.ty = vp.y + pl.sy;
    if (st.rs.flags & abi::kPipeRsClipHalfZ) pl.sz = vp.zfar - vp.znear, pl.tz = vp.znear;
    else pl.sz = (vp.zfar - vp.znear) * 0.5f, pl.tz = (vp.zfar + vp.znear) * 0.5f;
    // textures
    for (uint32_t u = 0; u < fs::kUnits; ++u) {
        if (!(p.units >> u & 1u)) continue;
        const bool stipple = pl.v->key.stipple && u == pl.v->key.stipple_unit;
        const pipe::TexBinding stb = stipple ? stipple_texture(d, st, pl.v->key.stipple == fs::kStipplePoly) : pipe::TexBinding{};
        const pipe::TexBinding& tb = stipple ? stb : st.tex[pipe::kStageFs][u];
        if (!stipple) hyperz_texture(d, tb.tex);
        const TexRegs t = texture_regs(tb, u, d->mc_fb_base, rv350_mode(d), r400_up(d), d->is_r500, p.shadow >> u & 1u, p.emulated >> u & 1u);
        r.unit(u, kTxFilter0) = t.filter0, r.unit(u, kTxFilter1) = t.filter1, r.unit(u, kTxFormat0) = t.format0;
        r.unit(u, kTxFormat1) = t.format1, r.unit(u, kTxFormat2) = t.format2, r.unit(u, kTxOffsetReg) = t.offset;
        r.unit(u, kTxBorder) = t.border, r.unit(u, kUsFormat) = t.us_format;
        const pipe::Sampler& sm = tb.samp;
        if (tb.tex.target == PipeTexTarget::kCube && !sm.cube_faces && (sm.min == abi::PipeFilter::kLinear || sm.mag == abi::PipeFilter::kLinear))
            note(&d->base, "filter across cube map edges");
    }
    r[kTxEnable] = p.units;
    // program, its constants and outputs
    pl.fb = {0, 0, w, h};
    fill_consts(st, pl.fb, p, pl);
    if (!p.prog.ok || !program_regs(d, p.prog, r)) return why = "draw: fragment program", false;
    if (p.depth) r[kUsWFmt] = 1u, r[kFgDepthSrc] = 1u; // W24 from the shader (r3xx US_W_FMT, FG_DEPTH_SRC)
    fragment_regs(d, st, st.ncolor != 0, r, polygons(prim));
    if (zs.valid()) {
        hyperz_regs(d, zs, r);
        // HiZ takes the interpolated depth of every fragment, which a program that kills or writes it changes
        if (!p.depth && !p.kills) hiz_draw(d, st, r);
        else if (st.ds.depth_test && st.ds.depth_write) d->pipe->hiz_live = false;
    }
    pl.two_side = st.rs.flags & abi::kPipeRsTwoSide;
    if ((st.rs.flags & abi::kPipeRsPolyStipple) && polygons(prim) && pl.v->key.stipple != fs::kStipplePoly) note(&d->base, "polygon stipple of unfilled faces");
    if (st.rs.flags & (abi::kPipeRsLineSmooth | abi::kPipeRsPointSmooth)) note(&d->base, "smooth points and lines");
    return true;
}

// The slots' sources in the vertices of the CPU's vertex stage
void link(const pipe::State& st, const fallback::Output& o, Plan& pl) {
    const fs::Program& p = pl.v->fs;
    pl.nslots = p.inputs.size();
    for (uint32_t i = 0; i < pl.nslots; ++i) {
        Slot& s = pl.slot[i];
        s = {};
        const fs::Input& in = p.inputs[i];
        if (in.io == fs::kWpos || in.io == fs::kStipple) { // the fallback stipples lines itself
            s.src = in.io == fs::kWpos ? kWpos : kStippleOn;
            pl.stipple_on = (static_cast<float>(__builtin_ctz(st.rs.line_pattern | 0x10000u) & 15) + 0.5f) / 16.0f;
            continue;
        }
        // zeros: the CPU's vertex stage has clipped; the RS's pixel position; point inputs of the PVS only
        if (in.io == fs::kClip0 || in.io == fs::kClip0 + 1 || in.io == fs::kFbufXy || in.io == fs::kPtSt || in.io == fs::kPtSize) continue;
        const S::Io& io = st.fs_ir->inputs[in.io];
        if (io.sem == S::Sem::kPointCoord) {
            s.src = kPointCoord;
            continue;
        }
        s.out = out_word(*st.vs_ir, o, io.sem, io.index);
        s.src = s.out != ~0u ? kOutput : kNone, s.linear = io.interp == S::Interp::kNoPerspective;
        if (io.sem == S::Sem::kColor && pl.two_side) s.back = out_word(*st.vs_ir, o, S::Sem::kBackColor, io.index);
    }
    pl.psize = (st.rs.flags & abi::kPipeRsProgPointSize) ? out_word(*st.vs_ir, o, S::Sem::kPointSize, 0) : ~0u;
}

float fw(uint32_t w) { return fm::from_bits(w); }

// A vertex in window space: x, y, z, 1/w
struct Win {
    float x, y, z, w;
};
Win window(const Plan& pl, const uint32_t* v) {
    const float w = fw(v[3]), rw = 1.0f / w;
    namespace gr = gpu::geom_rules;
    return {gr::window(fw(v[0]), rw, pl.sx, pl.tx), gr::window(fw(v[1]), rw, pl.sy, pl.ty), gr::window(fw(v[2]), rw, pl.sz, pl.tz), w};
}

// Appends a vertex at window position p of the CPU's vertex v; pc: the point coordinate, back: the back colours
bool put(R300Pipe& g, const Plan& pl, const uint32_t* v, const Win& p, const float* pc, bool back) {
    if (!g.verts.reserve(g.verts.size() + pl.vsize)) return false;
    const float rw = 1.0f / p.w;
    (void)g.verts.push(fm::bits(p.x)), (void)g.verts.push(fm::bits(p.y)), (void)g.verts.push(fm::bits(p.z)), (void)g.verts.push(fm::bits(rw));
    for (uint32_t i = 0; i < pl.nslots; ++i) {
        const Slot& s = pl.slot[i];
        float c[4] = {0.0f, 0.0f, 0.0f, 1.0f};
        switch (s.src) {
        case kOutput: {
            const uint32_t at = back && s.back != ~0u ? s.back : s.out;
            for (uint32_t k = 0; k < 4; ++k) c[k] = fw(v[at + k]) * (s.linear ? p.w : 1.0f);
            break;
        }
        case kWpos: // the clip position of the window position
            c[0] = (p.x - pl.tx) / pl.sx * p.w, c[1] = (p.y - pl.ty) / pl.sy * p.w;
            c[2] = pl.sz != 0.0f ? (p.z - pl.tz) / pl.sz * p.w : 0.0f, c[3] = p.w;
            break;
        case kPointCoord:
            if (pc) c[0] = pc[0], c[1] = pc[1];
            break;
        case kStippleOn:
            c[1] = pl.stipple_on;
            break;
        case kNone: break;
        }
        for (float x : c) (void)g.verts.push(fm::bits(x));
    }
    return true;
}

// A run of vertices from here on with this facing (R300Pipe::faces) and ER_TRI
bool mark(R300Pipe& g, const Plan& pl, uint32_t face, uint32_t er) {
    const uint32_t run = er << 2 | face;
    return (!g.faces.empty() && (g.faces.back() & 63u) == run) || g.faces.push(g.verts.size() / pl.vsize << 6 | run);
}

// Aliased lines (GL 2.1 3.4.1, 3.4.2) as parallelograms of their width along the minor axis, as the software pipe,
// with its tie rule by the edge rules of the line's direction
bool line(R300Pipe& g, const pipe::State& st, const Plan& pl, const uint32_t* a, const uint32_t* b, uint32_t face) {
    const Win e[2] = {window(pl, a), window(pl, b)};
    const float dx = e[1].x - e[0].x, dy = e[1].y - e[0].y;
    const bool xmajor = fm::fabs(dx) >= fm::fabs(dy);
    const float d = xmajor ? dx : dy, half = fm::max(fm::round_even(st.rs.line_width), 1.0f) * 0.5f;
    if (!(fm::fabs(d) > 0.0f)) return true;
    const uint32_t dir = xmajor ? (dx > 0.0f ? 0u : 1u) : (dy > 0.0f ? 2u : 4u) + (dx > 0.0f ? 0u : 1u);
    if (!mark(g, pl, face, kEdgeLineTris[dir])) return false;
    const uint32_t* src[2] = {a, b};
    constexpr uint8_t kOrder[6] = {0, 1, 2, 0, 2, 3};
    for (uint8_t k : kOrder) {
        const uint32_t n = k == 0 || k == 3 ? 0u : 1u;
        Win p = e[n];
        (xmajor ? p.y : p.x) += k < 2 ? -half : half;
        if (!put(g, pl, src[n], p, nullptr, false)) return false;
    }
    return true;
}

// Points as squares of their size around the centre: sprites (GL 4.6 14.4.1) cover the pixel centres in the square,
// others the pixels of their integer width on GL's grid (GL 2.1 3.4.1), whose y may run against the rows. The edges lie
// between pixel centres, so that snapping to subpixels cannot change the coverage; the sprite coordinates are those of
// the square at the edges
bool point(R300Pipe& g, const pipe::State& st, const Plan& pl, const uint32_t* v) {
    const Win c = window(pl, v);
    const uint32_t f = st.rs.flags;
    const bool lower = f & abi::kPipeRsPointSpriteLowerLeft;
    const float size = point_width(f, pl.psize != ~0u ? fw(v[pl.psize]) : st.rs.point_size);
    const float x0 = c.x - size * 0.5f, y0 = c.y - size * 0.5f;
    float ex[2] = {fm::ceil(x0 - 0.5f), fm::ceil(x0 + size - 0.5f)}, ey[2] = {fm::ceil(y0 - 0.5f), fm::ceil(y0 + size - 0.5f)};
    if (!(f & abi::kPipeRsPointSprite)) {
        ex[0] = fm::floor(x0 + 0.5f), ey[0] = f & abi::kPipeRsWindowLowerLeft ? fm::ceil(y0 - 0.5f) : fm::floor(y0 + 0.5f);
        ex[1] = ex[0] + size, ey[1] = ey[0] + size;
    }
    if (!(ex[1] > ex[0] && ey[1] > ey[0])) return true;
    constexpr uint8_t kOrder[6] = {0, 1, 2, 0, 2, 3};
    for (uint8_t k : kOrder) {
        const bool right = k == 1 || k == 2, low = k >= 2;
        Win p = c;
        p.x = ex[right], p.y = ey[low];
        const float s = (p.x - x0) / size, t = (p.y - y0) / size;
        const float pc[2] = {s, lower ? 1.0f - t : t};
        if (!put(g, pl, v, p, pc, false)) return false;
    }
    return true;
}

// The window space vertices of the CPU's primitives
bool expand(R300Pipe& g, const pipe::State& st, const Plan& pl, const fallback::Output& o) {
    g.verts.clear(), g.faces.clear();
    const bool ccw = st.rs.flags & abi::kPipeRsFrontCcw;
    for (const fallback::Run& r : o.runs) {
        const uint32_t* v = o.words.data() + size_t{r.first} * o.stride;
        const uint32_t face = r.kind == fallback::Kind::kTriangles ? 0u : r.back ? 2u : 1u;
        if (r.kind != fallback::Kind::kLines && !mark(g, pl, face, kEdgeTopLeft)) return false;
        switch (r.kind) {
        case fallback::Kind::kTriangles:
            for (uint32_t i = 0; i + 2u < r.count; i += 3) {
                const uint32_t* t[3] = {v + i * o.stride, v + (i + 1u) * o.stride, v + (i + 2u) * o.stride};
                const Win p[3] = {window(pl, t[0]), window(pl, t[1]), window(pl, t[2])};
                bool back = false;
                if (pl.two_side) { // facing as fallback_geom.cc: zero area is a back face
                    const float area = (p[1].x - p[0].x) * (p[2].y - p[0].y) - (p[2].x - p[0].x) * (p[1].y - p[0].y);
                    back = !(area != 0.0f && (area < 0.0f) == ccw);
                }
                for (uint32_t k = 0; k < 3; ++k)
                    if (!put(g, pl, t[k], p[k], nullptr, back)) return false;
            }
            break;
        case fallback::Kind::kLines:
            for (uint32_t i = 0; i + 1u < r.count; i += 2)
                if (!line(g, st, pl, v + i * o.stride, v + (i + 1u) * o.stride, face)) return false;
            break;
        case fallback::Kind::kPoints:
            for (uint32_t i = 0; i < r.count; ++i)
                if (!point(g, st, pl, v + i * o.stride)) return false;
            break;
        case fallback::Kind::kAaQuads: break; // without Params::coverage none
        }
    }
    return !g.verts.failed();
}

// --- Hooks ---

pipe::Shader* shader_create(FbDev* self, const S::Module& ir) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    if (ir.stage != S::Stage::kVertex && ir.stage != S::Stage::kFragment) return nullptr;
    Shader* s = usr::make<Shader>();
    if (!s) return nullptr;
    s->stage = ir.stage;
    if (ir.stage == S::Stage::kFragment) {
        fs::Key k;
        k.r500 = d->is_r500;
        Variant* v = variant(*s, ir, k);
        if (!v || !v->ok) {
            if (v) pipe_decline(d->base, v->why ? v->why : "fragment program");
            for (Variant* x : s->variants) usr::destroy(x);
            usr::destroy(s);
            return nullptr;
        }
    }
    return reinterpret_cast<pipe::Shader*>(s);
}

void shader_destroy(FbDev*, pipe::Shader* sh) {
    Shader* s = obj(sh);
    if (!s) return;
    if (s->cpu) ip::destroy(s->cpu);
    for (CardVs* c : s->card) tcl::destroy(c->vs), usr::destroy(c);
    for (Variant* v : s->variants) usr::destroy(v);
    usr::destroy(s);
}

bool draw_supported(FbDev* self, const pipe::State& st, const pipe::Draw& dr) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    const char* why = nullptr;
    Variant* v = nullptr;
    if (dr.prim == PipePrim::kPatches || !check(d, st, dr.prim, why, v, false)) return pipe_decline(d->base, why ? why : "draw: primitive");
    return true;
}

bool draw(FbDev* self, pipe::State& st, const pipe::Draw& dr) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    R300Pipe& g = *d->pipe;
    if (!dr.supported && !draw_supported(self, st, dr)) return false;
    Shader* vs = obj(st.vs);
    Plan pl;
    const char* why = nullptr;
    bool skip;
    if (st.zs.valid()) hyperz_begin(d, st.zs);
    if (!plan(d, st, dr.prim, pl, why, skip)) return pipe_decline(d->base, why);
    if (skip) return true;
    // the vertex stage on the card's PVS, else on the CPU
    const bool wpos = tcl::wants_wpos(pl.v->fs);
    tcl::Vs* card = d->chip->vert_fpus ? card_vs(d, st, vs, wpos, pl.v->fs.depth_clamp, pl.v->key.pt_xy == 2) : nullptr;
    if (tcl::usable(d, st, dr, card, pl.v->fs, why) && tcl::draw(d, st, dr, *card, pl.v->fs, pl.regs)) return true;
    if (pl.v->key.pt_xy && (!plan(d, st, dr.prim, pl, why, skip, true) || skip)) return skip || pipe_decline(d->base, why);
    if (!vs->cpu && !(vs->cpu = ip::create(*st.vs_ir))) return pipe_decline(d->base, "draw: out of memory");
    fallback::Params fp;
    fp.mem = mem_cpu, fp.cbuf = cbuf_cpu, fp.subpixels = kSubpixels;
    fp.zres = (st.zs.fmt == PipeFmt::kZ16Unorm ? 2.0f / 65536.0f : 2.0f / 16777216.0f); // two steps of the depth buffer, as the sw pipe
    fp.clamps_depth = true; // the fragment program to the depth range with depth clamp, else [0, 1] (UNVERIFIED, emulator)
    fallback::Output& o = g.fallback;
    if (!fallback::run(st, dr, vs->cpu, fp, o)) return pipe_decline(d->base, "draw: vertices");
    if (o.runs.empty()) return true;
    if (pl.v->fs.offset) {
        pl.cpu = true, fill_consts(st, pl.fb, pl.v->fs, pl);
        if (!program_regs(d, pl.v->fs.prog, pl.regs)) return pipe_decline(d->base, "draw: fragment program");
    }
    link(st, o, pl);
    vertex_regs(d, pl.v->fs, pl);
    if (!expand(g, st, pl, o)) return pipe_decline(d->base, "draw: out of memory");
    const uint32_t* w = g.verts.data();
    auto vertex = [&](uint32_t i, auto& out) {
        for (uint32_t k = 0; k < pl.vsize; ++k) out(w[i * pl.vsize + k]);
    };
    auto send = [&](uint32_t at, uint32_t n) {
        uint32_t refs[2];
        if (!face_refs(d, st, pl.regs, refs)) {
            send_state(d, pl.regs, st.count_samples);
            send_tris(d, pl.vsize, n, [&](uint32_t i, auto& out) { vertex(at + i, out); });
            return;
        }
        face_runs(st, n, [&](uint32_t i) { return Xy{fm::from_bits(w[(at + i) * pl.vsize]), fm::from_bits(w[(at + i) * pl.vsize + 1u])}; },
                  [&](uint32_t first, uint32_t count, bool back) {
                      pl.regs[kStencilRef] = refs[back];
                      send_state(d, pl.regs, st.count_samples);
                      send_tris(d, pl.vsize, count, [&](uint32_t i, auto& out) { vertex(at + first + i, out); });
                  });
    };
    const uint32_t n = g.verts.size() / pl.vsize;
    // the CPU's outlines and vertices of unfilled polygons have no facing for the SU: the stencil state of their polygon's
    // face; lines the edge rule of their direction
    const bool faces = pl.regs[kZbCntl] & kZbStencilFrontBack;
    const uint32_t zb = pl.regs[kZbCntl], zs = pl.regs[kZsCntl], ref = pl.regs[kStencilRef], er = pl.regs[kScEdgeRule] & ~31u;
    for (uint32_t k = 0, at = 0; k < g.faces.size(); ++k) {
        const uint32_t run = g.faces[k] & 63u, end = k + 1u < g.faces.size() ? g.faces[k + 1u] >> 6 : n;
        if (k + 1u < g.faces.size() && !faces && ((g.faces[k + 1u] ^ run) & 60u) == 0) continue; // same rule, facing unused
        if (faces && (run & 3u)) face_stencil(st, pl.regs, (run & 3u) == 2u);
        else if (faces) pl.regs[kZbCntl] = zb, pl.regs[kZsCntl] = zs, pl.regs[kStencilRef] = ref;
        pl.regs[kScEdgeRule] = er | run >> 2;
        if (end > at) send(at, end - at);
        at = end;
    }
    return true;
}

} // namespace

} // namespace fb::r300::prog

namespace fb::r300 {

void r300_init_programmable(R300Dev* d) {
    FbDev& b = d->base;
    b.pipe_shader_create = prog::shader_create, b.pipe_shader_destroy = prog::shader_destroy;
    b.pipe_draw_supported = prog::draw_supported, b.pipe_draw = prog::draw;
}

} // namespace fb::r300
