// Intel internal rectangle draws: scaled blits, texel copies into shadows, masked clears and text
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "render.h"
#include "core/mem.h"

namespace fb::INTEL_NS {

namespace {

namespace P = gpu::pipe;
namespace S = gpu::shader;

// Rect draws share a batch until its state reaches this size (binding tables stay below 64 KB).
constexpr uint32_t kRectBatchState = 32 * 1024;

// Position and texture coordinate pass through.
S::Module rect_vs() {
    S::Module m;
    m.stage = S::Stage::kVertex;
    const uint32_t pos = m.input(S::Sem::kGeneric, 0), tc = m.input(S::Sem::kGeneric, 1);
    const uint32_t opos = m.output(S::Sem::kPosition), otc = m.output(S::Sem::kGeneric, 0);
    m.emit(S::Op::kMov, S::odst(opos), S::isrc(pos));
    m.emit(S::Op::kMov, S::odst(otc), S::isrc(tc));
    return m;
}

// Filtered sample of unit 0 (2D) at the interpolated normalized coordinate, as colour or depth.
S::Module sample_fs(bool depth) {
    S::Module m;
    m.stage = S::Stage::kFragment;
    const uint32_t tc = m.input(S::Sem::kGeneric, 0, S::Interp::kNoPerspective);
    const uint32_t o = depth ? m.output(S::Sem::kDepth, 0, 1) : m.output(S::Sem::kColor);
    m.sampler(0, S::TexTarget::k2D);
    S::Inst& in = m.emit(S::Op::kTex, S::odst(o, depth ? 1 : 15), S::isrc(tc));
    in.unit = 0, in.target = S::TexTarget::k2D;
    return m;
}

// Texel fetch of unit 0 at the floored texel coordinate: integer formats and bit-exact copies.
S::Module fetch_fs() {
    S::Module m;
    m.stage = S::Stage::kFragment;
    const uint32_t tc = m.input(S::Sem::kGeneric, 0, S::Interp::kNoPerspective);
    const uint32_t o = m.output(S::Sem::kColor);
    m.sampler(0, S::TexTarget::k2D, S::TexRet::kUint);
    const uint32_t t = m.temp();
    m.emit(S::Op::kFloor, S::rdst(t, 3), S::isrc(tc));
    m.emit(S::Op::kF2I, S::rdst(t, 3), S::rsrc(t));
    m.emit(S::Op::kMov, S::rdst(t, 4), S::msrc(m.imm_u(0, 0, 0, 0)));
    S::Inst& f = m.emit(S::Op::kTxf, S::odst(o), S::rsrc(t), S::rsrc(t, S::swz_rep(2)));
    f.unit = 0, f.target = S::TexTarget::k2D;
    return m;
}

// Source texel of the pixel t.xy of a scaled blit: vec4s k to k + 2 are what step_consts() makes of P::BlitSteps.
// Interpolated coordinates would round samples on a texel edge to either side.
void step_texel(S::Module& m, uint32_t t, uint32_t n, uint16_t k) {
    const auto ZW = S::swz(2, 3, 2, 3);
    m.emit(S::Op::kISub, S::rdst(t, 3), S::rsrc(t), S::csrc(0, k));
    m.emit(S::Op::kISub, S::rdst(n, 3), S::msrc(m.imm_u(0, 0, 0, 0)), S::rsrc(t));
    m.emit(S::Op::kIMax, S::rdst(t, 3), S::rsrc(t), S::rsrc(n));
    m.emit(S::Op::kIMul, S::rdst(t, 3), S::rsrc(t), S::csrc(0, k + 1u));
    m.emit(S::Op::kIAdd, S::rdst(t, 3), S::rsrc(t), S::csrc(0, k + 1u, ZW));
    m.emit(S::Op::kUDiv, S::rdst(t, 3), S::rsrc(t), S::csrc(0, k + 2u));
    m.emit(S::Op::kIAdd, S::rdst(t, 3), S::rsrc(t), S::csrc(0, k, ZW));
}

void step_consts(uint32_t k[12], const P::BlitSteps& x, const P::BlitSteps& y) {
    const uint32_t v[12] = {static_cast<uint32_t>(x.origin), static_cast<uint32_t>(y.origin), static_cast<uint32_t>(x.first),
                            static_cast<uint32_t>(y.first), x.step, y.step, x.rest, y.rest, x.div, y.div};
    __builtin_memcpy(k, v, sizeof(v));
}

// Texel fetch of unit 0 for scaled blits. depth: of a float texture, for the depth of the pixel
S::Module nearest_fs(bool depth) {
    S::Module m;
    m.stage = S::Stage::kFragment;
    const uint32_t tc = m.input(S::Sem::kGeneric, 0, S::Interp::kNoPerspective);
    const uint32_t o = depth ? m.output(S::Sem::kDepth, 0, 1) : m.output(S::Sem::kColor);
    m.sampler(0, S::TexTarget::k2D, depth ? S::TexRet::kFloat : S::TexRet::kUint);
    m.cbuf(0, 3);
    const uint32_t t = m.temp(), n = m.temp();
    m.emit(S::Op::kFloor, S::rdst(t, 3), S::isrc(tc));
    m.emit(S::Op::kF2I, S::rdst(t, 3), S::rsrc(t));
    step_texel(m, t, n, 0);
    m.emit(S::Op::kMov, S::rdst(t, 4), S::msrc(m.imm_u(0, 0, 0, 0)));
    S::Inst& f = m.emit(S::Op::kTxf, S::odst(o, depth ? 1 : 15), S::rsrc(t), S::rsrc(t, S::swz_rep(2)));
    f.unit = 0, f.target = S::TexTarget::k2D;
    return m;
}

// Constant output from c0: clears (raw bits, so integer targets receive exact values).
S::Module const_fs() {
    S::Module m;
    m.stage = S::Stage::kFragment;
    const uint32_t o = m.output(S::Sem::kColor);
    m.cbuf(0, 1);
    m.emit(S::Op::kMov, S::odst(o), S::csrc(0, 0));
    return m;
}

// Glyph bits for one mono draw: c0 = (fg, bg, words per row), then rows of 32-bit words, leftmost pixel in bit 31.
constexpr uint32_t kMonoVec4s = 1024, kMonoWords = (kMonoVec4s - 1) * 4;

// Raw fg or bg by the glyph bit at the floored texture coordinate.
S::Module mono_fs() {
    S::Module m;
    m.stage = S::Stage::kFragment;
    const uint32_t tc = m.input(S::Sem::kGeneric, 0, S::Interp::kNoPerspective);
    const uint32_t o = m.output(S::Sem::kColor);
    m.cbuf(0, kMonoVec4s);
    const uint32_t t = m.temp(), v = m.temp(), sel = m.temp();
    const auto X = S::swz_rep(0), Y = S::swz_rep(1), Z = S::swz_rep(2), W = S::swz_rep(3);
    const uint32_t k = m.imm_u(5, 2, 3, 0), lanes = m.imm_u(0, 1, 2, 3);
    m.emit(S::Op::kFloor, S::rdst(t, 3), S::isrc(tc));
    m.emit(S::Op::kF2I, S::rdst(t, 3), S::rsrc(t));
    m.emit(S::Op::kIMul, S::rdst(t, 4), S::rsrc(t, Y), S::csrc(0, 0, Z));
    m.emit(S::Op::kUShr, S::rdst(t, 8), S::rsrc(t, X), S::msrc(k, X));
    m.emit(S::Op::kIAdd, S::rdst(t, 4), S::rsrc(t, Z), S::rsrc(t, W)); // word index
    m.emit(S::Op::kUShr, S::rdst(t, 8), S::rsrc(t, Z), S::msrc(k, Y));
    S::Src word = S::csrc(0, 1);
    word.rel = t, word.rel_comp = 3;
    m.emit(S::Op::kMov, S::rdst(v), word);
    m.emit(S::Op::kAnd, S::rdst(t, 4), S::rsrc(t, Z), S::msrc(k, Z));
    m.emit(S::Op::kIEq, S::rdst(sel), S::rsrc(t, Z), S::msrc(lanes));
    m.emit(S::Op::kSel, S::rdst(v), S::rsrc(sel), S::rsrc(v), S::msrc(k, W));
    m.emit(S::Op::kOr, S::rdst(v, 3), S::rsrc(v), S::rsrc(v, S::swz(2, 3, 2, 3)));
    m.emit(S::Op::kOr, S::rdst(v, 1), S::rsrc(v, X), S::rsrc(v, Y));
    m.emit(S::Op::kShl, S::rdst(v, 1), S::rsrc(v, X), S::rsrc(t, X)); // count & 31
    m.emit(S::Op::kILt, S::rdst(v, 1), S::rsrc(v, X), S::msrc(k, W));
    m.emit(S::Op::kSel, S::odst(o), S::rsrc(v, X), S::csrc(0, 0, X), S::csrc(0, 0, Y));
    return m;
}

// Average of the samples of unit 0: layers of an array, or fetched by number (ms)
S::Module resolve_fs(uint32_t samples, bool ms) {
    S::Module m;
    m.stage = S::Stage::kFragment;
    const uint32_t tc = m.input(S::Sem::kGeneric, 0, S::Interp::kNoPerspective);
    const uint32_t o = m.output(S::Sem::kColor);
    const S::TexTarget target = ms ? S::TexTarget::k2DMS : S::TexTarget::k2DArray;
    m.sampler(0, target);
    const uint32_t t = m.temp(), v = m.temp(), sum = m.temp();
    m.emit(S::Op::kFloor, S::rdst(t, 3), S::isrc(tc));
    m.emit(S::Op::kF2I, S::rdst(t, 3), S::rsrc(t));
    m.emit(S::Op::kMov, S::rdst(t, 8), S::msrc(m.imm_u(0, 0, 0, 0)));
    for (uint32_t i = 0; i < samples; ++i) {
        m.emit(S::Op::kMov, S::rdst(t, ms ? 8 : 4), S::msrc(m.imm_u(i, i, i, i)));
        S::Inst& f = m.emit(S::Op::kTxf, S::rdst(i ? v : sum), S::rsrc(t), S::rsrc(t, S::swz_rep(3)));
        f.unit = 0, f.target = target;
        if (i) m.emit(S::Op::kAdd, S::rdst(sum), S::rsrc(sum), S::rsrc(v));
    }
    const float k = 1.0f / static_cast<float>(samples);
    m.emit(S::Op::kMul, S::odst(o), S::rsrc(sum), S::msrc(m.imm_f(k, k, k, k)));
    return m;
}

// W tiles interleave the address bits of 8 x 8 texels, the rest agrees with Y tiles twice as wide and half as high
// (isl_tiled_memcpy.c). p.xy = the texel of one tiling at the place of texel t of the other; q is overwritten.
void tile_swizzle(S::Module& m, uint32_t p, uint32_t t, uint32_t q, bool to_w) {
    auto one = [&](uint32_t v) { return S::msrc(m.imm_u(v, v, v, v)); };
    // ORs the bits of one coordinate, moved up (left > 0) or down, into component c of p
    auto bits = [&](uint32_t c, bool y, uint32_t mask, int32_t left) {
        m.emit(S::Op::kAnd, S::rdst(q, 1), S::rsrc(t, S::swz_rep(y)), one(mask));
        if (left > 0) m.emit(S::Op::kShl, S::rdst(q, 1), S::rsrc(q, S::swz_rep(0)), one(static_cast<uint32_t>(left)));
        if (left < 0) m.emit(S::Op::kUShr, S::rdst(q, 1), S::rsrc(q, S::swz_rep(0)), one(static_cast<uint32_t>(-left)));
        m.emit(S::Op::kOr, S::rdst(p, static_cast<uint8_t>(1u << c)), S::rsrc(p, S::swz_rep(static_cast<uint8_t>(c))),
               S::rsrc(q, S::swz_rep(0)));
    };
    m.emit(S::Op::kMov, S::rdst(p, 3), one(0));
    if (to_w) {
        bits(0, false, ~15u, -1), bits(0, true, 1, 2), bits(0, false, 4, -1), bits(0, false, 1, 0);
        bits(1, true, ~1u, 1), bits(1, false, 8, -2), bits(1, false, 2, -1);
    } else {
        bits(0, false, ~7u, 1), bits(0, true, 2, 2), bits(0, false, 2, 1), bits(0, true, 1, 1), bits(0, false, 1, 0);
        bits(1, true, ~3u, -1), bits(1, false, 4, -2);
    }
}

// Depth and stencil texel copy (ZsCopy): c0 = dl, sl, c1 = scale, offset, c2 = destination pixel bounds.
// w: both are images in W tiles seen as Y tiles, c3 = first texel of the destination and the source.
// scaled: c4 to c6 (step_texel) give the source pixel instead of c1.
S::Module zs_fs(bool w, bool scaled) {
    S::Module m;
    m.stage = S::Stage::kFragment;
    const uint32_t tc = m.input(S::Sem::kGeneric, 0, S::Interp::kNoPerspective);
    const uint32_t o = m.output(S::Sem::kColor);
    m.sampler(0, S::TexTarget::k2D, S::TexRet::kUint);
    m.cbuf(0, scaled ? 7 : w ? 4 : 3);
    const uint32_t t = m.temp(), p = m.temp(), s = m.temp(), q = m.temp(), n = m.temp();
    const uint32_t one = m.imm_u(1, 1, 1, 1);
    const auto XY = S::swz(0, 1, 0, 1), ZW = S::swz(2, 3, 2, 3);
    m.emit(S::Op::kFloor, S::rdst(t, 3), S::isrc(tc));
    m.emit(S::Op::kF2I, S::rdst(t, 3), S::rsrc(t));
    if (w) {
        tile_swizzle(m, p, t, q, true);
        m.emit(S::Op::kMov, S::rdst(t, 3), S::rsrc(p));
        m.emit(S::Op::kISub, S::rdst(t, 3), S::rsrc(t), S::csrc(0, 3, XY));
    }
    // pixel p and sample bits s of the destination texel t
    m.emit(S::Op::kIAdd, S::rdst(n, 3), S::csrc(0, 0, XY), S::msrc(one));
    m.emit(S::Op::kIShr, S::rdst(p, 3), S::rsrc(t), S::rsrc(n));
    m.emit(S::Op::kShl, S::rdst(p, 3), S::rsrc(p), S::msrc(one));
    m.emit(S::Op::kAnd, S::rdst(s, 3), S::rsrc(t), S::msrc(one));
    m.emit(S::Op::kOr, S::rdst(p, 3), S::rsrc(p), S::rsrc(s));
    // without samples of its own the destination takes sample 0 everywhere
    m.emit(S::Op::kIShr, S::rdst(s, 3), S::rsrc(t), S::msrc(one));
    m.emit(S::Op::kShl, S::rdst(n, 3), S::msrc(one), S::csrc(0, 0, XY));
    m.emit(S::Op::kISub, S::rdst(n, 3), S::rsrc(n), S::msrc(one));
    m.emit(S::Op::kAnd, S::rdst(s, 3), S::rsrc(s), S::rsrc(n));
    m.emit(S::Op::kILt, S::rdst(q, 3), S::rsrc(p), S::csrc(0, 2, XY));
    m.emit(S::Op::kIGe, S::rdst(q, 12), S::rsrc(p, XY), S::csrc(0, 2));
    m.emit(S::Op::kOr, S::rdst(q, 3), S::rsrc(q), S::rsrc(q, ZW));
    m.emit(S::Op::kOr, S::rdst(q, 1), S::rsrc(q), S::rsrc(q, S::swz_rep(1)));
    m.emit(S::Op::kKill, S::Dst{}, S::rsrc(q));
    // source texel
    if (scaled) {
        step_texel(m, p, n, 4);
    } else {
        m.emit(S::Op::kIMul, S::rdst(p, 3), S::rsrc(p), S::csrc(0, 1, XY));
        m.emit(S::Op::kIAdd, S::rdst(p, 3), S::rsrc(p), S::csrc(0, 1, ZW));
    }
    m.emit(S::Op::kShl, S::rdst(n, 3), S::msrc(one), S::csrc(0, 0, ZW));
    m.emit(S::Op::kISub, S::rdst(n, 3), S::rsrc(n), S::msrc(one));
    m.emit(S::Op::kAnd, S::rdst(s, 3), S::rsrc(s), S::rsrc(n));
    m.emit(S::Op::kShl, S::rdst(s, 3), S::rsrc(s), S::msrc(one));
    m.emit(S::Op::kAnd, S::rdst(q, 3), S::rsrc(p), S::msrc(one));
    m.emit(S::Op::kOr, S::rdst(s, 3), S::rsrc(s), S::rsrc(q));
    m.emit(S::Op::kIShr, S::rdst(p, 3), S::rsrc(p), S::msrc(one));
    m.emit(S::Op::kIAdd, S::rdst(n, 3), S::csrc(0, 0, ZW), S::msrc(one));
    m.emit(S::Op::kShl, S::rdst(p, 3), S::rsrc(p), S::rsrc(n));
    m.emit(S::Op::kOr, S::rdst(p, 3), S::rsrc(p), S::rsrc(s));
    if (w) {
        m.emit(S::Op::kIAdd, S::rdst(t, 3), S::rsrc(p), S::csrc(0, 3, ZW));
        tile_swizzle(m, p, t, q, false);
    }
    m.emit(S::Op::kMov, S::rdst(p, 4), S::msrc(m.imm_u(0, 0, 0, 0)));
    S::Inst& f = m.emit(S::Op::kTxf, S::odst(o), S::rsrc(p), S::rsrc(p, S::swz_rep(2)));
    f.unit = 0, f.target = S::TexTarget::k2D;
    return m;
}

// Texel copy between a linear surface and an image in W tiles, which is bound as a surface of Y tiles. to: the W tiles are
// the target. c0 = width, height, first texel of the rectangle in W tiles (else of the image), c1 = first texel read
S::Module w_fs(bool to) {
    S::Module m;
    m.stage = S::Stage::kFragment;
    const uint32_t tc = m.input(S::Sem::kGeneric, 0, S::Interp::kNoPerspective), o = m.output(S::Sem::kColor);
    m.sampler(0, S::TexTarget::k2D, S::TexRet::kUint);
    m.cbuf(0, 2);
    const uint32_t t = m.temp(), p = m.temp(), q = m.temp();
    const auto X = S::swz_rep(0), Y = S::swz_rep(1), Z = S::swz_rep(2), ZW = S::swz(2, 3, 2, 3);
    const uint32_t zero = m.imm_u(0, 0, 0, 0);
    m.emit(S::Op::kFloor, S::rdst(t, 3), S::isrc(tc));
    m.emit(S::Op::kF2I, S::rdst(t, 3), S::rsrc(t));
    m.emit(S::Op::kMov, S::rdst(p, 4), S::msrc(zero));
    if (to) {
        tile_swizzle(m, p, t, q, true);
        m.emit(S::Op::kISub, S::rdst(p, 3), S::rsrc(p), S::csrc(0, 0, ZW));
        m.emit(S::Op::kIGe, S::rdst(q, 3), S::rsrc(p), S::csrc(0, 0));
        m.emit(S::Op::kOr, S::rdst(q, 1), S::rsrc(q, X), S::rsrc(q, Y));
        m.emit(S::Op::kILt, S::rdst(t, 3), S::rsrc(p), S::msrc(zero));
        m.emit(S::Op::kOr, S::rdst(t, 1), S::rsrc(t, X), S::rsrc(t, Y));
        m.emit(S::Op::kOr, S::rdst(q, 1), S::rsrc(q, X), S::rsrc(t, X));
        m.emit(S::Op::kKill, S::Dst{}, S::rsrc(q, X));
        m.emit(S::Op::kIAdd, S::rdst(p, 3), S::rsrc(p), S::csrc(0, 1));
    } else {
        m.emit(S::Op::kIAdd, S::rdst(t, 3), S::rsrc(t), S::csrc(0, 0, ZW));
        tile_swizzle(m, p, t, q, false);
    }
    S::Inst& f = m.emit(S::Op::kTxf, S::odst(o), S::rsrc(p), S::rsrc(p, Z));
    f.unit = 0, f.target = S::TexTarget::k2D;
    return m;
}

// No outputs: depth-only pipe draws without a fragment shader.
S::Module empty_fs() {
    S::Module m;
    m.stage = S::Stage::kFragment;
    return m;
}

HwShader* build(Device& d, const S::Module& m, const char* name) {
    const char* err = nullptr;
    if (!S::validate(m, &err)) {
        d.log("render: internal shader invalid:", ~0ull, name);
        return nullptr;
    }
    HwShader* s = shader_create(d, m, eu::CgOptions{});
    if (!s) d.log("render: internal shader did not compile:", ~0ull, name);
    return s;
}

float ndc(uint32_t v, uint32_t size) { return 2.0f * static_cast<float>(v) / static_cast<float>(size) - 1.0f; }

// Accumulates rect draws into batches.
struct RectBatch {
    Device& d;
    Batch b;
    DrawSetup* s = nullptr;
    bool ok = true;
    explicit RectBatch(Device& dev) : d(dev), s(gpu::make<DrawSetup>()) { ok = s != nullptr; }
    ~RectBatch() { gpu::destroy(s); }

    // Fresh draw state for a rectangle r of dst; texture coordinates per corner (x0, y0, x1, y1).
    DrawSetup& begin(const HwSurf& dst, const P::Rect& r, const float tc[4], const HwShader* fs) {
        *s = DrawSetup{};
        const uint32_t w = dst.level_w(), h = dst.level_h();
        const float x0 = ndc(r.x, w), x1 = ndc(r.x + r.w, w), y0 = ndc(r.y, h), y1 = ndc(r.y + r.h, h);
        const float v[4][8] = {
            {x0, y0, 0, 1, tc[0], tc[1], 0, 1},
            {x1, y0, 0, 1, tc[2], tc[1], 0, 1},
            {x0, y1, 0, 1, tc[0], tc[3], 0, 1},
            {x1, y1, 0, 1, tc[2], tc[3], 0, 1},
        };
        s->vb[0].addr = b.put(v, sizeof(v), 64), s->vb[0].size = sizeof(v), s->vb[0].stride = 32;
        s->vb[0].local = true;
        for (uint32_t l = 0; l < 2; ++l) {
            s->elem[l].vb = 0, s->elem[l].offset = 16 * l, s->elem[l].format = 0; // R32G32B32A32_FLOAT
            s->elem[l].comps = 4, s->elem_valid[l] = true;
        }
        s->vs = d.r3d->rect_vs, s->fs = fs;
        s->rt[0] = dst, s->nrt = 1;
        s->rt_alpha_one[0] = false;
        s->view[0].vp = {0, 0, static_cast<float>(w), static_cast<float>(h), 0, 1};
        s->rs.flags = abi::kPipeRsFrontCcw, s->rs.cull = abi::PipeCull::kNone;
        s->fb_width = w, s->fb_height = h;
        s->draw.prim = abi::PipePrim::kTriangleStrip, s->draw.count = 4, s->draw.instances = 1;
        return *s;
    }

    bool draw() {
        ok = ok && emit_draw(d, b, *s);
        if (ok) emit_finish(b);
        if (ok && b.state.size() * 4 >= kRectBatchState) ok = flush();
        return ok;
    }

    bool flush() {
        if (ok && b.cmd.size()) ok = render_submit(d, b);
        b.reset();
        return ok;
    }
};

uint32_t align8(uint32_t v) { return (v + 7) & ~7u; }

// First texel of the level and layer of s in its W tiles: level 1 is below level 0, the others are to the right of it
TexPos w_pos(const HwSurf& s) {
    TexPos p;
    p.x = s.lod > 1 ? align8(minify(s.width, 1)) : 0, p.y = s.layer * s.qpitch + (s.lod ? align8(s.height) : 0);
    for (uint32_t l = 2; l < s.lod; ++l) p.y += align8(minify(s.height, l));
    return p;
}

// The surface of Y tiles over the W tiles s up to the end of its level and layer, or over a part of wider ones (TileParts)
HwSurf w_view(HwSurf s, uint32_t max_dim) {
    s.height = (w_pos(s).y + align8(s.level_h())) / 2, s.width = s.pitch <= max_dim ? s.pitch : (s.width + 63) / 64 * 128;
    s.lod = s.min_lod = s.layer = 0, s.depth = 1, s.qpitch = 0, s.w_tiled = s.mip_rows = false;
    return s;
}

// The rectangle of w_view() with the 8 x 8 blocks of r
P::Rect w_rect(const P::Rect& r, const TexPos& at) {
    const uint32_t x = r.x & ~7u, y = r.y & ~7u;
    return {(x + at.x) * 2, (y + at.y) / 2, (align8(r.x + r.w) - x) * 2, (align8(r.y + r.h) - y) / 2};
}

uint32_t texel_bytes(uint32_t format) {
    for (uint32_t n = 1; n <= 16; n *= 2)
        if (format == fmt_uint_alias(n)) return n;
    return 4; // R8G8B8A8_UINT
}

// An image for copies. Samples next to each other, W tiles seen as Y tiles and the layers before the image can make its surface
// larger than the hardware allows; parts of it are surfaces of their own then, which start with the tile of their first texel.
struct TileParts {
    HwSurf s;
    uint32_t at[2] = {}, tile[2], max[2]; // texels: first one of the image, size of a tile, limit from the start of a tile on
    bool whole;                           // needs no parts

    TileParts(const Device& d, const HwSurf& surf) : s(surf) {
        const uint32_t dim = hw_caps(d).max_dim;
        max[0] = max[1] = dim;
        if (s.w_tiled) {
            const TexPos p = w_pos(s);
            at[0] = p.x, at[1] = p.y, tile[0] = tile[1] = 64, max[0] = dim / 2, max[1] = dim * 2;
            whole = s.pitch <= dim && p.y + align8(s.level_h()) <= max[1];
        } else {
            at[1] = s.layer * s.qpitch, tile[0] = 128 / texel_bytes(s.format), tile[1] = 32;
            whole = !s.tiled_y || (s.width <= dim && s.height <= dim);
        }
    }

    uint32_t room(uint32_t axis, uint32_t first) const { return whole ? ~0u : max[axis] - (at[axis] + first) % tile[axis]; }

    // The surface with the texels r of the image, which become those of the surface
    HwSurf part(P::Rect& r) const {
        HwSurf o = s;
        if (whole) return o;
        const uint32_t x = at[0] + r.x, y = at[1] + r.y;
        o.addr += uint64_t{y / tile[1]} * 32 * s.pitch + uint64_t{x / tile[0]} * 4096;
        r.x = x % tile[0], r.y = y % tile[1];
        o.width = r.x + r.w, o.height = r.y + r.h, o.depth = 1, o.bytes = 0;
        o.lod = o.min_lod = o.layer = o.qpitch = 0, o.mip_rows = o.native = false;
        return o;
    }
};

} // namespace

bool rect_init(Device& d) {
    Render& r = *d.r3d;
    r.rect_vs = build(d, rect_vs(), "rect_vs");
    r.rect_sample = build(d, sample_fs(false), "sample_fs");
    r.rect_fetch = build(d, fetch_fs(), "fetch_fs");
    r.rect_nearest = build(d, nearest_fs(false), "nearest_fs");
    r.rect_const = build(d, const_fs(), "const_fs");
    r.rect_mono = build(d, mono_fs(), "mono_fs");
    r.rect_zs[0] = build(d, zs_fs(false, false), "zs_fs");
    r.empty_fs = build(d, empty_fs(), "empty_fs");
    return r.rect_vs && r.rect_sample && r.rect_fetch && r.rect_nearest && r.rect_const && r.rect_mono && r.rect_zs[0] && r.empty_fs;
}

bool rect_clear_color(Device& d, const HwSurf& dst, const P::Rect& r, const uint32_t c[4], uint8_t mask) {
    RectBatch rb(d);
    if (!rb.ok) return false;
    const float tc[4] = {};
    DrawSetup& s = rb.begin(dst, r, tc, d.r3d->rect_const);
    s.samples = dst.samples;
    s.blend[0].color_mask = mask;
    s.stage[1].cb[0].cpu = reinterpret_cast<const uint8_t*>(c), s.stage[1].cb[0].bytes = 16;
    return rb.draw() && rb.flush();
}

// Stencil replace without colour target: honours any write mask.
bool rect_clear_zs(Device& d, const HwSurf* depth, float z, const HwSurf* stencil, uint8_t smask, uint8_t v, const P::Rect& r) {
    RectBatch rb(d);
    if (!rb.ok || (!depth && !stencil)) return rb.ok;
    const float tc[4] = {};
    const HwSurf& dst = depth ? *depth : *stencil;
    DrawSetup& s = rb.begin(dst, r, tc, d.r3d->empty_fs);
    if (rb.b.oom) return false;
    s.nrt = 0, s.samples = dst.samples;
    if (depth) {
        s.depth = *depth, s.has_depth = true;
        s.ds.depth_test = s.ds.depth_write = true, s.ds.depth_func = abi::PipeCompare::kAlways;
        s.rs.flags |= abi::kPipeRsClipHalfZ | abi::kPipeRsDepthClamp;
        const float zc = z < 0.0f ? 0.0f : z > 1.0f ? 1.0f : z;
        for (uint32_t k = 0; k < 4; ++k) __builtin_memcpy(&rb.b.state[s.vb[0].addr / 4 + 8 * k + 2], &zc, 4);
    }
    if (stencil) {
        s.stencil = *stencil, s.has_stencil = true;
        s.ds.stencil = true;
        s.ds.front.zpass = abi::PipeStencilOp::kReplace;
        s.ds.front.ref = v, s.ds.front.writemask = smask;
        s.ds.back = s.ds.front;
    }
    return rb.draw() && rb.flush();
}

bool rect_resolve(Device& d, const HwSurf& dst, const P::Rect& dr, const HwSurf& src, uint32_t samples, const P::Rect& sr,
                  bool mirror_x, bool mirror_y) {
    HwShader*& fs = d.r3d->rect_resolve[__builtin_ctz(samples) - 1];
    if (!fs && !(fs = build(d, resolve_fs(samples, hw_caps(d).ms_blocks), "resolve_fs"))) return false;
    RectBatch rb(d);
    if (!rb.ok) return false;
    const float x0 = static_cast<float>(sr.x), x1 = static_cast<float>(sr.x + sr.w);
    const float y0 = static_cast<float>(sr.y), y1 = static_cast<float>(sr.y + sr.h);
    const float tc[4] = {mirror_x ? x1 : x0, mirror_y ? y1 : y0, mirror_x ? x0 : x1, mirror_y ? y0 : y1};
    DrawSetup& s = rb.begin(dst, dr, tc, fs);
    HwSurf& t = s.stage[1].tex[0] = src;
    if (!hw_caps(d).ms_blocks) t.layer *= samples, t.samples = 1, t.depth = samples; // the samples are slices of an array
    s.stage[1].samp[0].min = s.stage[1].samp[0].mag = abi::PipeFilter::kNearest, s.stage[1].samp[0].mip = abi::PipeMipFilter::kNone;
    return rb.draw() && rb.flush();
}

bool rect_copy_zs(Device& d, const ZsCopy& c) {
    struct Range {
        uint32_t at, n;
    };
    const bool w = c.dst.w_tiled;
    if (w != c.src.w_tiled) return false;
    HwShader*& fs = d.r3d->rect_zs[(w ? 1 : 0) + (c.scaled ? 2 : 0)];
    if (!fs && !(fs = build(d, zs_fs(w, c.scaled), "zs_fs"))) return false;
    RectBatch rb(d);
    if (!rb.ok) return false;
    const TileParts to(d, c.dst), from(d, c.src);
    const uint32_t max_dim = hw_caps(d).max_dim;
    // texels of pixels, whole blocks when samples are interleaved
    const auto texels = [](const Range& p, uint32_t l) {
        const uint32_t first = p.at & ~1u, end = (p.at + p.n + 1) & ~1u;
        return l ? Range{first << l, (end - first) << l} : p;
    };
    const auto source = [&](uint32_t axis, const Range& p) { // pixels read, as zs_fs() finds them
        const auto pixel = [&](uint32_t v) {
            const P::BlitSteps& b = c.steps[axis];
            if (!c.scaled) return c.scale[axis] * static_cast<int32_t>(v) + c.offset[axis];
            const int32_t n = static_cast<int32_t>(v) - b.origin;
            return b.first + static_cast<int32_t>((static_cast<uint32_t>(n < 0 ? -n : n) * b.step + b.rest) / b.div);
        };
        const int32_t a = pixel(p.at), b = pixel(p.at + p.n - 1);
        return Range{static_cast<uint32_t>(a < b ? a : b), static_cast<uint32_t>(a < b ? b - a : a - b) + 1};
    };
    const auto fit = [&](uint32_t axis, Range p) {
        for (;; p.n = (p.n + 1) / 2) {
            const Range t = texels(p, c.dl[axis]), f = texels(source(axis, p), c.sl[axis]);
            if (t.n <= to.room(axis, t.at) && f.n <= from.room(axis, f.at)) return p;
        }
    };
    const auto draw = [&](const Range& x, const Range& y) {
        const Range tx = texels(x, c.dl[0]), ty = texels(y, c.dl[1]);
        const Range fx = texels(source(0, x), c.sl[0]), fy = texels(source(1, y), c.sl[1]);
        P::Rect t{tx.at, ty.at, tx.n, ty.n}, r = t, f{fx.at, fy.at, fx.n, fy.n}; // the program finds pixels by the texels t of the image
        const HwSurf dst = to.part(r), src = from.part(f);
        const TexPos at = w ? w_pos(src) : TexPos{};
        // pixels of the source before its part
        const int32_t sx = static_cast<int32_t>(fx.at - f.x) >> c.sl[0], sy = static_cast<int32_t>(fy.at - f.y) >> c.sl[1];
        if (w) t = w_rect(t, {to.at[0], to.at[1]}), r = w_rect(r, w_pos(dst));
        const float tc[4] = {static_cast<float>(t.x), static_cast<float>(t.y), static_cast<float>(t.x + t.w), static_cast<float>(t.y + t.h)};
        int32_t k[28] = {static_cast<int32_t>(c.dl[0]), static_cast<int32_t>(c.dl[1]), static_cast<int32_t>(c.sl[0]),
                         static_cast<int32_t>(c.sl[1]), c.scale[0], c.scale[1], c.offset[0] - sx, c.offset[1] - sy,
                         static_cast<int32_t>(x.at), static_cast<int32_t>(y.at), static_cast<int32_t>(x.at + x.n),
                         static_cast<int32_t>(y.at + y.n)};
        if (w) {
            k[12] = static_cast<int32_t>(to.at[0]), k[13] = static_cast<int32_t>(to.at[1]);
            k[14] = static_cast<int32_t>(at.x), k[15] = static_cast<int32_t>(at.y);
        }
        if (c.scaled) {
            P::BlitSteps bx = c.steps[0], by = c.steps[1];
            bx.first -= sx, by.first -= sy;
            step_consts(reinterpret_cast<uint32_t*>(k + 16), bx, by);
        }
        DrawSetup& s = rb.begin(w ? w_view(dst, max_dim) : dst, r, tc, fs);
        s.blend[0].color_mask = c.mask;
        s.stage[1].cb[0].cpu = reinterpret_cast<const uint8_t*>(k), s.stage[1].cb[0].bytes = c.scaled ? sizeof(k) : w ? 64 : 48;
        s.stage[1].tex[0] = w ? w_view(src, max_dim) : src;
        s.stage[1].samp[0].min = s.stage[1].samp[0].mag = abi::PipeFilter::kNearest, s.stage[1].samp[0].mip = abi::PipeMipFilter::kNone;
        return rb.draw();
    };
    for (Range y{c.r.y, 0}; y.at < c.r.y + c.r.h && rb.ok; y.at += y.n) {
        y = fit(1, {y.at, c.r.y + c.r.h - y.at});
        for (Range x{c.r.x, 0}; x.at < c.r.x + c.r.w && rb.ok; x.at += x.n) draw(x = fit(0, {x.at, c.r.x + c.r.w - x.at}), y);
    }
    return rb.flush();
}

bool rect_blit(Device& d, const HwSurf& dst, const P::Rect& dr, const HwSurf& src, const P::Rect& sr,
               abi::PipeFilter f, bool integer, bool mirror_x, bool mirror_y) {
    const auto i = [](uint32_t v) { return static_cast<int32_t>(v); };
    P::Blit b;
    b.dst[0] = i(dr.x), b.dst[1] = i(dr.y), b.dst[2] = i(dr.x + dr.w), b.dst[3] = i(dr.y + dr.h);
    b.src[mirror_x ? 2 : 0] = i(sr.x), b.src[mirror_x ? 0 : 2] = i(sr.x + sr.w);
    b.src[mirror_y ? 3 : 1] = i(sr.y), b.src[mirror_y ? 1 : 3] = i(sr.y + sr.h);
    return rect_blit(d, dst, dr, src, b, f, integer);
}

bool rect_blit(Device& d, const HwSurf& dst, const P::Rect& dr, const HwSurf& src, const P::Blit& b, abi::PipeFilter f,
               bool integer, bool depth) {
    RectBatch rb(d);
    if (!rb.ok) return false;
    const bool fetch = integer || f == abi::PipeFilter::kNearest;
    if (depth && !d.r3d->rect_depth[!fetch] &&
        !(d.r3d->rect_depth[!fetch] = build(d, fetch ? nearest_fs(true) : sample_fs(true), "depth_fs")))
        return false;
    const auto to_depth = [&](DrawSetup& s) {
        s.nrt = 0, s.depth = dst, s.has_depth = true, s.fs = d.r3d->rect_depth[!fetch];
        s.ds.depth_test = s.ds.depth_write = true, s.ds.depth_func = abi::PipeCompare::kAlways;
        s.rs.flags |= abi::kPipeRsClipHalfZ | abi::kPipeRsDepthClamp;
    };
    P::Blit part = b;
    part.clip = dr;
    const uint32_t sw = src.level_w(), sh = src.level_h();
    const P::BlitSpan x = P::blit_span(part, 0, dst.level_w(), sw), y = P::blit_span(part, 1, dst.level_h(), sh);
    if (x.empty() || y.empty()) return true;
    const P::Rect r{x.p0, y.p0, x.p1 - x.p0, y.p1 - y.p0};
    if (fetch && (depth || !P::unscaled(b))) {
        uint32_t k[12];
        step_consts(k, P::blit_steps(b, 0, x.p0, x.p1, sw), P::blit_steps(b, 1, y.p0, y.p1, sh));
        const float px[4] = {static_cast<float>(x.p0), static_cast<float>(y.p0), static_cast<float>(x.p1), static_cast<float>(y.p1)};
        DrawSetup& s = rb.begin(dst, r, px, d.r3d->rect_nearest);
        s.stage[1].cb[0].cpu = reinterpret_cast<const uint8_t*>(k), s.stage[1].cb[0].bytes = sizeof(k);
        s.stage[1].tex[0] = src;
        if (depth) to_depth(s);
        return rb.draw() && rb.flush();
    }
    float tc[4] = {x.s0, y.s0, x.s1, y.s1};
    if (!fetch) {
        tc[0] /= static_cast<float>(sw), tc[2] /= static_cast<float>(sw);
        tc[1] /= static_cast<float>(sh), tc[3] /= static_cast<float>(sh);
    }
    DrawSetup& s = rb.begin(dst, r, tc, fetch ? d.r3d->rect_fetch : d.r3d->rect_sample);
    s.stage[1].tex[0] = src;
    P::Sampler& sm = s.stage[1].samp[0];
    sm.wrap[0] = sm.wrap[1] = sm.wrap[2] = abi::PipeWrap::kClampToEdge;
    sm.min = sm.mag = f, sm.mip = abi::PipeMipFilter::kNone;
    sm.min_lod = sm.max_lod = 0;
    if (depth) to_depth(s);
    return rb.draw() && rb.flush();
}

bool rect_upload(Device& d, uint64_t va, uint64_t pitch, const uint8_t* data, uint32_t row, uint32_t rows) {
    constexpr uint32_t kMaxBulk = 2u << 20;
    const uint32_t max_dim = hw_caps(d).max_dim;
    uint32_t bpp = 4; // texel size that fits the alignment
    while ((va | pitch | row) & (bpp - 1)) bpp /= 2;
    const uint32_t max_row = max_dim * bpp;
    if (rows > 1 && (row > max_row || pitch > hw_caps(d).max_pitch)) {
        for (uint32_t r = 0; r < rows; ++r)
            if (!rect_upload(d, va + r * pitch, row, data + size_t{r} * row, row, 1)) return false;
        return true;
    }
    if (row > max_row) { // one long row as a rectangle and its rest
        const uint32_t n = row / max_row, rest = row % max_row;
        return rect_upload(d, va, max_row, data, max_row, n) &&
               (!rest || rect_upload(d, va + uint64_t{n} * max_row, rest, data + size_t{n} * max_row, rest, 1));
    }
    const uint32_t fit = kMaxBulk / row, band = fit < max_dim ? fit : max_dim;
    RectBatch rb(d);
    for (uint32_t y = 0; y < rows && rb.ok; y += band) {
        const uint32_t n = rows - y < band ? rows - y : band;
        HwSurf dst, src;
        dst.addr = va + y * pitch, dst.format = fmt_uint_alias(bpp), dst.integer = true;
        dst.width = row / bpp, dst.height = n, dst.pitch = rows > 1 ? static_cast<uint32_t>(pitch) : row;
        src = dst, src.addr = 0, src.pitch = row, src.local = true;
        const float tc[4] = {0, 0, static_cast<float>(dst.width), static_cast<float>(n)};
        DrawSetup& s = rb.begin(dst, P::Rect{0, 0, dst.width, n}, tc, d.r3d->rect_fetch);
        s.stage[1].tex[0] = src;
        s.stage[1].samp[0].min = s.stage[1].samp[0].mag = abi::PipeFilter::kNearest, s.stage[1].samp[0].mip = abi::PipeMipFilter::kNone;
        rb.b.bulk = data + size_t{y} * row, rb.b.bulk_bytes = row * n;
        rb.draw(), rb.flush();
    }
    return rb.ok;
}

bool rect_copies(Device& d, const CopyRect* c, uint32_t n, const void* bulk, uint32_t bulk_bytes) {
    RectBatch rb(d);
    if (!rb.ok) return false;
    const uint32_t max_dim = hw_caps(d).max_dim;
    const auto draw = [&](HwSurf dst, HwSurf src, P::Rect r, P::Rect from, uint8_t mask) {
        const HwShader* fs = d.r3d->rect_fetch;
        uint32_t k[8] = {r.w, r.h};
        const bool to = dst.w_tiled;
        if (to || src.w_tiled) {
            HwSurf& w = to ? dst : src;
            const TexPos at = w_pos(w);
            k[2] = at.x, k[3] = at.y;
            HwShader*& x = d.r3d->rect_w[to];
            if (!x && !(x = build(d, w_fs(to), "w_fs"))) return false;
            fs = x, w = w_view(w, max_dim);
            if (to) k[2] += r.x, k[3] += r.y, k[4] = from.x, k[5] = from.y, from = r = w_rect(r, at);
        }
        const float tc[4] = {static_cast<float>(from.x), static_cast<float>(from.y), static_cast<float>(from.x + from.w),
                             static_cast<float>(from.y + from.h)};
        DrawSetup& s = rb.begin(dst, r, tc, fs);
        s.blend[0].color_mask = mask;
        s.stage[1].cb[0].cpu = reinterpret_cast<const uint8_t*>(k), s.stage[1].cb[0].bytes = sizeof(k);
        s.stage[1].tex[0] = src;
        P::Sampler& sm = s.stage[1].samp[0];
        sm.min = sm.mag = abi::PipeFilter::kNearest, sm.mip = abi::PipeMipFilter::kNone;
        rb.b.bulk = bulk, rb.b.bulk_bytes = bulk_bytes;
        return rb.draw();
    };
    for (uint32_t i = 0; i < n; ++i) {
        const TileParts to(d, c[i].dst), from(d, c[i].src);
        const auto fit = [&](uint32_t axis, uint32_t rest, uint32_t dst, uint32_t src) {
            const uint32_t a = to.room(axis, dst), b = from.room(axis, src), least = a < b ? a : b;
            return rest < least ? rest : least;
        };
        for (uint32_t y = 0, h; y < c[i].h; y += h) {
            h = fit(1, c[i].h - y, c[i].dy + y, c[i].sy + y);
            for (uint32_t x = 0, w; x < c[i].w; x += w) {
                w = fit(0, c[i].w - x, c[i].dx + x, c[i].sx + x);
                P::Rect r{c[i].dx + x, c[i].dy + y, w, h}, f{c[i].sx + x, c[i].sy + y, w, h};
                const HwSurf dst = to.part(r), src = from.part(f);
                if (!draw(dst, src, r, f, c[i].mask)) return false;
            }
        }
    }
    return rb.flush();
}

// Opaque 1 bpp text, rows of (w + 7) / 8 bytes with the leftmost pixel in bit 7. The Gfx12 layout of the blitter's
// text commands is not published, so the glyph bits are expanded by a fragment shader.
bool rect_mono(Device& d, const HwSurf& dst, const P::Rect& r, uint32_t fg, uint32_t bg, const uint8_t* bits) {
    const uint32_t row = (r.w + 7) / 8, words = (r.w + 31) / 32;
    if (!words || words > kMonoWords) return false;
    const uint32_t band = kMonoWords / words;
    gpu::Vec<uint32_t> c;
    RectBatch rb(d);
    if (!rb.ok) return false;
    for (uint32_t y0 = 0; y0 < r.h && rb.ok; y0 += band) {
        const uint32_t n = r.h - y0 < band ? r.h - y0 : band;
        const size_t used = 4 + size_t{words} * n;
        c.clear();
        if (!c.resize((used + 3) & ~size_t{3})) return false;
        __builtin_memset(c.data(), 0, c.size() * 4);
        c[0] = fg, c[1] = bg, c[2] = words;
        for (uint32_t y = 0; y < n; ++y, bits += row)
            for (uint32_t b = 0; b < row; ++b) c[4 + size_t{y} * words + b / 4] |= uint32_t{bits[b]} << (24 - 8 * (b % 4));
        const float tc[4] = {0, 0, static_cast<float>(r.w), static_cast<float>(n)};
        DrawSetup& s = rb.begin(dst, P::Rect{r.x, r.y + y0, r.w, n}, tc, d.r3d->rect_mono);
        s.stage[1].cb[0].cpu = reinterpret_cast<const uint8_t*>(c.data()), s.stage[1].cb[0].bytes = static_cast<uint32_t>(c.size() * 4);
        rb.draw();
    }
    return rb.flush();
}

} // namespace fb::INTEL_NS
