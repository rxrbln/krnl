// VMware SVGA3D: geometry shaders of the driver for primitives D3D10 rasterizes differently from GL
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/vmware-svga/expand.h"

// Wide points, point sprites, wide or stippled lines and triangles in polygon mode line or point become triangle strips
// in window coordinates, clipped and shaped as GL 3.2 sections 3.4 to 3.6 ask (the rules of the shared software pipe),
// then given in the clip space of D3D's viewport over the whole target. D3D clips nothing of them; the scissor bounds
// them as in GL.
namespace fb::svga {
namespace {

namespace S = gpu::shader;
using S::Op;
using S::Sem;

constexpr float kWMin = 1e-30f, kMaxWide = 4096.0f;

struct Gen {
    const ExpandKey& k;
    S::Module& m;
    gpu::Vec<uint32_t> in, out; // IR input and output of each VS output register, ~0 for none
    uint32_t pos = ~0u, psize = ~0u, prim_in = ~0u, prim_out = ~0u, sprite = ~0u, stip = ~0u, aa = ~0u, inst = ~0u;
    uint32_t count = ~0u; // kExpandLineCount: the temp of the segment's advance
    gpu::Vec<uint32_t> clips, culls; // VS output registers of clip and cull distances
    uint32_t word = ~0u, off = ~0u; // triangles: their word, the polygon offset (x)
    uint32_t snx = ~0u, sny = ~0u, snz = ~0u, snv = ~0u; // triangles: snapped window x, y, z / w per vertex, all w > 0
    bool oom = false;

    Gen(const ExpandKey& key, S::Module& mod) : k(key), m(mod) {}
    S::Src c(uint32_t row, uint8_t s = S::kSwzId) { return S::csrc(kSm4DriverCb, row, s); }
    S::Src f(float x, float y, float z, float w) { return S::msrc(m.imm_f(x, y, z, w)); }
    S::Src f1(float x) { return f(x, x, x, x); }
    S::Src u(uint32_t x, uint32_t y, uint32_t z, uint32_t w) { return S::msrc(m.imm_u(x, y, z, w)); }
    S::Src u1(uint32_t x) { return u(x, x, x, x); }
    static S::Src rep(S::Src s, uint8_t comp) { return S::swizzled(s, S::swz_rep(comp)); }
    void op(Op o, S::Dst d, S::Src a, S::Src b = {}, S::Src cc = {}) { m.emit(o, d, a, b, cc); }
    bool tri() const { return k.kind == kExpandTriLines || k.kind == kExpandTriPoints; }

    // The VS outputs pass on, but the point size and the distances, which apply here
    bool io(S::GsPrim gs_in, uint32_t max_vertices) {
        const bool counting = k.kind == kExpandLineCount;
        m.stage = S::Stage::kGeometry, m.gs_in = gs_in, m.gs_max_vertices = max_vertices;
        m.gs_out = counting ? S::GsPrim::kPoints : S::GsPrim::kTriangles;
        m.cbuf(kSm4DriverCb, kSm4DriverVec4s);
        if (!in.resize(k.vin.size()) || !out.resize(k.vin.size())) return false;
        for (uint32_t r = 0; r < k.vin.size(); ++r) {
            const ExpandIn& v = k.vin[r];
            in[r] = out[r] = ~0u;
            if (v.sem == Sem::kLayer || v.sem == Sem::kViewport || v.sem == Sem::kPrimitiveId) continue;
            in[r] = m.input(v.sem, v.index);
            if (v.sem == Sem::kPosition) pos = r, out[r] = counting ? ~0u : m.output(Sem::kPosition);
            else if (v.sem == Sem::kPointSize) psize = r;
            else if (v.sem == Sem::kClipDist) (void)clips.push(r);
            else if (v.sem == Sem::kCullDist) (void)culls.push(r);
            else if (v.sem == kSm4InstVar.sem && v.index == kSm4InstVar.index) inst = r;
            else if (!counting) out[r] = m.output(v.sem, v.index);
        }
        if (counting) count = m.temp(), out[pos] = m.output(kSm4CountVar.sem, kSm4CountVar.index, 0x1);
        if (k.prim_id || tri() || k.strip) prim_in = m.input(Sem::kPrimitiveId);
        if (k.prim_id) prim_out = m.output(Sem::kPrimitiveId);
        if (k.sprite) sprite = m.output(kSm4SpriteVar.sem, kSm4SpriteVar.index);
        if (k.stipple && !k.aa) stip = m.output(kSm4StippleVar.sem, kSm4StippleVar.index, 0x7);
        if (k.aa && !counting) aa = m.output(kSm4AaVar.sem, kSm4AaVar.index), (void)m.output(kSm4AaFlat.sem, kSm4AaFlat.index);
        if (tri() || k.strip) m.sampler(0, S::TexTarget::kBuffer, S::TexRet::kUint);
        if (k.strip) m.sampler(1, S::TexTarget::kBuffer, S::TexRet::kUint);
        return pos != ~0u && !m.failed();
    }

    // x of bools b becomes the AND of its components
    void all(uint32_t b) {
        op(Op::kAnd, S::rdst(b, 0x3), S::rsrc(b), S::rsrc(b, S::swz(2, 3, 2, 3)));
        op(Op::kAnd, S::rdst(b, 0x1), S::rsrc(b), S::rsrc(b, S::swz_rep(1)));
    }
    void any(uint32_t b) {
        op(Op::kOr, S::rdst(b, 0x3), S::rsrc(b), S::rsrc(b, S::swz(2, 3, 2, 3)));
        op(Op::kOr, S::rdst(b, 0x1), S::rsrc(b), S::rsrc(b, S::swz_rep(1)));
    }
    // Distances of a VS output register at a vertex: unwritten components 0, disabled clip distances 1 (no plane)
    void distances(uint32_t t, uint32_t vtx, uint32_t r, bool clip) {
        const uint8_t mk = k.vin[r].mask;
        op(Op::kMov, S::rdst(t), f1(0));
        if (mk) op(Op::kMov, S::rdst(t, mk), S::gsrc(vtx, in[r]));
        if (clip) op(Op::kSel, S::rdst(t), c(kSm4RowClip + k.vin[r].index), S::rsrc(t), f1(1));
    }
    // The view volume planes (x, y within w, line_dist of the software pipe) and near, far, w at a position
    void planes(uint32_t xy, uint32_t zw, S::Src p) {
        op(Op::kMul, S::rdst(xy), S::swizzled(p, S::swz(0, 0, 1, 1)), f(1, -1, 1, -1));
        op(Op::kAdd, S::rdst(xy), S::rsrc(xy), rep(p, 3));
        op(Op::kMul, S::rdst(zw, 0x1), rep(p, 3), c(kSm4RowGs + 2, S::swz_rep(2)));
        op(Op::kAdd, S::rdst(zw, 0x1), S::rsrc(zw, S::swz_rep(0)), rep(p, 2));
        op(Op::kAdd, S::rdst(zw, 0x2), rep(p, 3), S::neg(rep(p, 2)));
        op(Op::kSel, S::rdst(zw, 0x3), c(kSm4RowGs + 2, S::swz_rep(3)), f1(1), S::rsrc(zw)); // depth clamp
        op(Op::kAdd, S::rdst(zw, 0x4), rep(p, 3), f1(-kWMin));
        op(Op::kMov, S::rdst(zw, 0x8), f1(1));
    }
    // Window coordinates as the software pipe's to_window(): (x, y, z / w) in win, 1 / w in win.w
    void window(S::Src p, uint32_t win) {
        op(Op::kDiv, S::rdst(win, 0x8), f1(1.0f), rep(p, 3));
        op(Op::kMul, S::rdst(win, 0x7), p, S::rsrc(win, S::swz_rep(3)));
        op(Op::kMul, S::rdst(win, 0x3), S::rsrc(win), c(kSm4RowGs, S::swz(2, 3, 2, 3)));
        op(Op::kAdd, S::rdst(win, 0x3), S::rsrc(win), c(kSm4RowGs));
    }
    // The output position: window (x, y) at normalized depth zn and clip w in D3D's clip space of the whole target, the
    // window depth sz zn + cz (+ the polygon offset) in D3D's depth range [lo, hi]
    void place(S::Src xy, S::Src zn, S::Src w) {
        const uint32_t t = m.temp();
        op(Op::kMul, S::rdst(t, 0x3), xy, c(kSm4RowGs + 1));
        op(Op::kAdd, S::rdst(t, 0x3), S::rsrc(t), f(-1.0f, 1.0f, 0, 0));
        op(Op::kMad, S::rdst(t, 0x4), zn, c(kSm4RowGs + 2, S::swz_rep(0)), c(kSm4RowGs + 2, S::swz_rep(1)));
        if (off != ~0u) op(Op::kAdd, S::rdst(t, 0x4), S::rsrc(t), S::rsrc(off, S::swz_rep(0)));
        op(Op::kMul, S::rdst(t, 0x4), S::rsrc(t), c(kSm4RowGs + 3, S::swz_rep(0)));
        op(Op::kMul, S::rdst(t, 0x7), S::rsrc(t), w);
        op(Op::kMov, S::rdst(t, 0x8), w);
        op(Op::kMov, S::odst(out[pos]), S::rsrc(t));
    }
    // Outputs that are the same at every vertex of the primitive: flat values, the primitive id
    void constant_outputs(uint32_t prov) {
        for (uint32_t r = 0; r < k.vin.size(); ++r)
            if (out[r] != ~0u && r != pos && (k.flat >> r & 1))
                op(Op::kMov, S::odst(out[r]), S::gsrc(prov, in[r]));
        if (prim_out != ~0u) {
            if (tri()) op(Op::kUShr, S::odst(prim_out), S::rsrc(word, S::swz_rep(0)), u1(3));
            else op(Op::kMov, S::odst(prim_out), S::isrc(prim_in));
        }
    }

    // A point at input vertex vtx: the square of its size around the centre's window position, dropped when the centre
    // is outside the view volume, near, far, w or an enabled clip plane (point_prim and point of the software pipe).
    // flip: x of a temp, the sign of the strip's area (triangles: 1 front, -1 back), or none
    void point(uint32_t vtx, uint32_t flip) {
        const S::Src p = S::gsrc(vtx, in[pos]);
        const uint32_t vis = m.temp(), d = m.temp(), e = m.temp(), win = m.temp(), h = m.temp(), q = m.temp();
        planes(d, e, p);
        op(Op::kSge, S::rdst(vis), S::rsrc(d), f1(0));
        op(Op::kSge, S::rdst(e), S::rsrc(e), f1(0));
        op(Op::kAnd, S::rdst(vis), S::rsrc(vis), S::rsrc(e));
        for (uint32_t r : clips) {
            distances(d, vtx, r, true);
            op(Op::kSge, S::rdst(d), S::rsrc(d), f1(0));
            op(Op::kAnd, S::rdst(vis), S::rsrc(vis), S::rsrc(d));
        }
        if (!tri())
            for (uint32_t r : culls) { // culled when a written distance is negative
                op(Op::kMov, S::rdst(d), f1(1));
                op(Op::kMov, S::rdst(d, k.vin[r].mask), S::gsrc(vtx, in[r]));
                op(Op::kSge, S::rdst(d), S::rsrc(d), f1(0));
                op(Op::kAnd, S::rdst(vis), S::rsrc(vis), S::rsrc(d));
            }
        all(vis);
        m.emit(Op::kIf, {}, S::rsrc(vis, S::swz_rep(0)));
        window(p, win);
        if (k.prog_size && psize != ~0u) {
            op(Op::kMax, S::rdst(h, 0x1), rep(S::gsrc(vtx, in[psize]), 0), f1(1.0f));
            op(Op::kMin, S::rdst(h, 0x1), S::rsrc(h, S::swz_rep(0)), f1(kMaxWide));
        } else {
            op(Op::kMov, S::rdst(h, 0x1), c(kSm4RowGs + 1, S::swz_rep(2)));
        }
        if (k.grid) { // GL 2.1 section 3.4.1: odd widths centred at floor(x) + 1/2, even ones at floor(x + 1/2)
            op(Op::kRound, S::rdst(h, 0x1), S::rsrc(h, S::swz_rep(0)));
            op(Op::kMax, S::rdst(h, 0x1), S::rsrc(h, S::swz_rep(0)), f1(1.0f));
            op(Op::kMul, S::rdst(q, 0x1), S::rsrc(h, S::swz_rep(0)), f1(0.5f));
            op(Op::kFract, S::rdst(q, 0x1), S::rsrc(q, S::swz_rep(0)));
            op(Op::kSne, S::rdst(q, 0x1), S::rsrc(q, S::swz_rep(0)), f1(0.0f));
            // rows against GL's y: ceil(y) - 1/2 and ceil(y - 1/2), as -floor(-y) of the same rules
            if (k.win_lower) op(Op::kMul, S::rdst(win, 0x2), S::rsrc(win), f1(-1.0f));
            op(Op::kAdd, S::rdst(q, 0x6), S::rsrc(win, S::swz(0, 0, 1, 1)), f1(0.5f));
            op(Op::kSel, S::rdst(q, 0x6), S::rsrc(q, S::swz_rep(0)), S::rsrc(win, S::swz(0, 0, 1, 1)), S::rsrc(q));
            op(Op::kFloor, S::rdst(q, 0x6), S::rsrc(q));
            op(Op::kSel, S::rdst(win, 0x3), S::rsrc(q, S::swz_rep(0)), f1(0.5f), f1(0.0f));
            op(Op::kAdd, S::rdst(win, 0x3), S::rsrc(win), S::rsrc(q, S::swz(1, 2, 2, 2)));
            if (k.win_lower) op(Op::kMul, S::rdst(win, 0x2), S::rsrc(win), f1(-1.0f));
        }
        op(Op::kMul, S::rdst(h, 0x1), S::rsrc(h, S::swz_rep(0)), f1(0.5f));
        if (aa != ~0u) // antialiased: the radius in z; the square holds every pixel centre of nonzero coverage
            op(Op::kMov, S::rdst(h, 0xc), S::rsrc(h, S::swz(0, 0, 0, 3))), op(Op::kMov, S::rdst(h, 0x8), f1(0));
        // x mirrored for an area of the strip's sign flip: its corners right top, left top, right bottom, left bottom
        // have a negative area
        if (flip != ~0u) op(Op::kMul, S::rdst(h, 0x2), S::rsrc(h, S::swz_rep(0)), S::neg(S::rsrc(flip, S::swz_rep(0))));
        else op(Op::kMov, S::rdst(h, 0x2), S::rsrc(h, S::swz_rep(0)));
        static constexpr float kSx[4] = {1, -1, 1, -1}, kSy[4] = {-1, -1, 1, 1};
        for (uint32_t v = 0; v < 4; ++v) {
            op(Op::kMul, S::rdst(q, 0x3), S::rsrc(h, S::swz(1, 0, 1, 0)), f(kSx[v], kSy[v], 0, 0));
            op(Op::kAdd, S::rdst(q, 0x3), S::rsrc(win), S::rsrc(q));
            place(S::rsrc(q), rep(S::rsrc(win), 2), rep(p, 3));
            for (uint32_t r = 0; r < k.vin.size(); ++r)
                if (out[r] != ~0u && r != pos && !(tri() && (k.flat >> r & 1))) op(Op::kMov, S::odst(out[r]), S::gsrc(vtx, in[r]));
            if (tri()) constant_outputs(k.first ? 0 : 2);
            else if (prim_out != ~0u) op(Op::kMov, S::odst(prim_out), S::isrc(prim_in));
            if (sprite != ~0u) { // s from the side the corner is on
                const float t = kSy[v] > 0 ? 1.0f : 0.0f;
                op(Op::kMul, S::rdst(q, 0x4), S::rsrc(h, S::swz_rep(1)), f1(kSx[v]));
                op(Op::kSlt, S::rdst(q, 0x4), f1(0), S::rsrc(q, S::swz_rep(2)));
                op(Op::kSel, S::rdst(q, 0x1), S::rsrc(q, S::swz_rep(2)), f1(1), f1(0));
                op(Op::kMov, S::rdst(q, 0xe), f(0, k.sprite_lower ? 1.0f - t : t, 0, 1));
                op(Op::kMov, S::odst(sprite), S::rsrc(q));
            }
            if (aa != ~0u) {
                op(Op::kMov, S::odst(aa), S::rsrc(win, S::swz(0, 1, 3, 3)));
                op(Op::kMov, S::odst(aa + 1), S::rsrc(h, S::swz(2, 3, 3, 3)));
            }
            m.emit(Op::kEmit);
        }
        m.emit(Op::kEndIf);
        if (tri()) m.emit(Op::kEndPrim);
    }

    // The centre of the first pixel the rasteriser lights along the major axis (geom_rules.h line_span with back) in
    // sp.x, with number their count in se.y (a uint)
    void span(uint32_t xm, uint32_t wa, uint32_t wb, uint32_t dd, uint32_t sp, uint32_t se, bool number) {
        // major coordinates of both ends, snapped to sub-pixels with halves away from zero: sp.z at a, se.z at b
        op(Op::kSel, S::rdst(sp, 0x1), S::rsrc(xm, S::swz_rep(0)), S::rsrc(wa, S::swz_rep(0)), S::rsrc(wa, S::swz_rep(1)));
        op(Op::kSel, S::rdst(se, 0x1), S::rsrc(xm, S::swz_rep(0)), S::rsrc(wb, S::swz_rep(0)), S::rsrc(wb, S::swz_rep(1)));
        op(Op::kSel, S::rdst(sp, 0x2), S::rsrc(xm, S::swz_rep(0)), S::rsrc(dd, S::swz_rep(0)), S::rsrc(dd, S::swz_rep(1)));
        const uint32_t ends[2] = {sp, se};
        for (uint32_t t : ends) {
            op(Op::kMax, S::rdst(t, 0x1), S::rsrc(t, S::swz_rep(0)), f1(-131072.0f));
            op(Op::kMin, S::rdst(t, 0x1), S::rsrc(t, S::swz_rep(0)), f1(131072.0f));
            op(Op::kMad, S::rdst(t, 0x4), S::abs(S::rsrc(t, S::swz_rep(0))), f1(256.0f), f1(0.5f));
            op(Op::kFloor, S::rdst(t, 0x4), S::rsrc(t, S::swz_rep(2)));
            op(Op::kSlt, S::rdst(t, 0x8), S::rsrc(t, S::swz_rep(0)), f1(0));
            op(Op::kSel, S::rdst(t, 0x4), S::rsrc(t, S::swz_rep(3)), S::neg(S::rsrc(t, S::swz_rep(2))), S::rsrc(t, S::swz_rep(2)));
        }
        // forward: pixels ceil((a - 129) / 256) to floor((b - 130) / 256), backward floor((a - 128) / 256) down to
        // ceil((b - 127) / 256); the first one's centre in sp.x, their number in se.y
        op(Op::kSlt, S::rdst(sp, 0x8), f1(0), S::rsrc(sp, S::swz_rep(1)));
        op(Op::kSel, S::rdst(sp, 0x2), S::rsrc(sp, S::swz_rep(3)), f1(-129.0f), f1(-128.0f));
        op(Op::kAdd, S::rdst(sp, 0x2), S::rsrc(sp, S::swz_rep(2)), S::rsrc(sp, S::swz_rep(1)));
        op(Op::kMul, S::rdst(sp, 0x2), S::rsrc(sp, S::swz_rep(1)), f1(1.0f / 256.0f));
        op(Op::kCeil, S::rdst(sp, 0x4), S::rsrc(sp, S::swz_rep(1)));
        op(Op::kFloor, S::rdst(sp, 0x1), S::rsrc(sp, S::swz_rep(1)));
        op(Op::kSel, S::rdst(sp, 0x1), S::rsrc(sp, S::swz_rep(3)), S::rsrc(sp, S::swz_rep(2)), S::rsrc(sp, S::swz_rep(0)));
        if (number) {
            op(Op::kSel, S::rdst(se, 0x2), S::rsrc(sp, S::swz_rep(3)), f1(-130.0f), f1(-127.0f));
            op(Op::kAdd, S::rdst(se, 0x2), S::rsrc(se, S::swz_rep(2)), S::rsrc(se, S::swz_rep(1)));
            op(Op::kMul, S::rdst(se, 0x2), S::rsrc(se, S::swz_rep(1)), f1(1.0f / 256.0f));
            op(Op::kFloor, S::rdst(se, 0x1), S::rsrc(se, S::swz_rep(1)));
            op(Op::kCeil, S::rdst(se, 0x4), S::rsrc(se, S::swz_rep(1)));
            // the last pixel minus the first one, both ways, plus one
            op(Op::kSel, S::rdst(se, 0x2), S::rsrc(sp, S::swz_rep(3)), S::rsrc(se, S::swz_rep(0)), S::rsrc(sp, S::swz_rep(0)));
            op(Op::kSel, S::rdst(se, 0x8), S::rsrc(sp, S::swz_rep(3)), S::rsrc(sp, S::swz_rep(0)), S::rsrc(se, S::swz_rep(2)));
            op(Op::kAdd, S::rdst(se, 0x2), S::rsrc(se, S::swz_rep(1)), S::neg(S::rsrc(se, S::swz_rep(3))));
            op(Op::kAdd, S::rdst(se, 0x2), S::rsrc(se, S::swz_rep(1)), f1(1.0f));
            op(Op::kMax, S::rdst(se, 0x2), S::rsrc(se, S::swz_rep(1)), f1(0.0f));
            op(Op::kF2U, S::rdst(se, 0x2), S::rsrc(se, S::swz_rep(1)));
        }
        op(Op::kAdd, S::rdst(sp, 0x1), S::rsrc(sp, S::swz_rep(0)), f1(0.5f));
    }

    // A line from input vertex ia to ib: clipped to the view volume, near, far, w and the enabled clip planes, then the
    // parallelogram of its width along the minor axis with both ends one sub-pixel back along the major axis (the
    // software pipe's lines with Raster::line_back). Flat values of the provoking vertex, the others at each corner's
    // t. Triangles: flip as for point(), cnt.x the stipple counter at its start, which it advances by its fragments
    void segment(uint32_t ia, uint32_t ib, uint32_t flip, uint32_t cnt) {
        const S::Src pa = S::gsrc(ia, in[pos]), pb = S::gsrc(ib, in[pos]);
        const uint32_t t01 = m.temp(), rej = m.temp(), da = m.temp(), db = m.temp(), ea = m.temp(), eb = m.temp();
        const uint32_t oa = m.temp(), ob = m.temp(), tt = m.temp(), q = m.temp();
        op(Op::kMov, S::rdst(t01, 0x3), f(0, 1, 0, 0));
        op(Op::kMov, S::rdst(rej, 0x1), u1(0));
        // Four planes with the distances da at a and db at b: rejected when both are out, else t0 the latest entry,
        // t1 the earliest exit
        auto clip4 = [&]() {
            op(Op::kSlt, S::rdst(oa), S::rsrc(da), f1(0));
            op(Op::kSlt, S::rdst(ob), S::rsrc(db), f1(0));
            op(Op::kAnd, S::rdst(q), S::rsrc(oa), S::rsrc(ob));
            any(q);
            op(Op::kOr, S::rdst(rej, 0x1), S::rsrc(rej), S::rsrc(q));
            op(Op::kAdd, S::rdst(tt), S::rsrc(da), S::neg(S::rsrc(db)));
            op(Op::kDiv, S::rdst(tt), S::rsrc(da), S::rsrc(tt));
            op(Op::kSel, S::rdst(q), S::rsrc(oa), S::rsrc(tt), f1(0));
            op(Op::kMax, S::rdst(q, 0x3), S::rsrc(q), S::rsrc(q, S::swz(2, 3, 2, 3)));
            op(Op::kMax, S::rdst(q, 0x1), S::rsrc(q), S::rsrc(q, S::swz_rep(1)));
            op(Op::kMax, S::rdst(t01, 0x1), S::rsrc(t01), S::rsrc(q, S::swz_rep(0)));
            op(Op::kNot, S::rdst(oa), S::rsrc(oa));
            op(Op::kAnd, S::rdst(ob), S::rsrc(ob), S::rsrc(oa));
            op(Op::kSel, S::rdst(q), S::rsrc(ob), S::rsrc(tt), f1(1));
            op(Op::kMin, S::rdst(q, 0x3), S::rsrc(q), S::rsrc(q, S::swz(2, 3, 2, 3)));
            op(Op::kMin, S::rdst(q, 0x1), S::rsrc(q), S::rsrc(q, S::swz_rep(1)));
            op(Op::kMin, S::rdst(t01, 0x2), S::rsrc(t01), S::rsrc(q, S::swz_rep(0)));
        };
        planes(da, ea, pa), planes(db, eb, pb);
        clip4();
        op(Op::kMov, S::rdst(da), S::rsrc(ea)), op(Op::kMov, S::rdst(db), S::rsrc(eb));
        clip4();
        for (uint32_t r : clips) {
            distances(da, ia, r, true), distances(db, ib, r, true);
            clip4();
        }
        if (!tri())
            for (uint32_t r : culls) { // culled when a distance is negative at both ends
                distances(da, ia, r, false), distances(db, ib, r, false);
                op(Op::kSlt, S::rdst(oa), S::rsrc(da), f1(0));
                op(Op::kSlt, S::rdst(ob), S::rsrc(db), f1(0));
                op(Op::kAnd, S::rdst(q), S::rsrc(oa), S::rsrc(ob));
                any(q);
                op(Op::kOr, S::rdst(rej, 0x1), S::rsrc(rej), S::rsrc(q));
            }
        op(Op::kSlt, S::rdst(q, 0x1), S::rsrc(t01, S::swz_rep(0)), S::rsrc(t01, S::swz_rep(1)));
        op(Op::kNot, S::rdst(rej, 0x1), S::rsrc(rej));
        op(Op::kAnd, S::rdst(rej, 0x1), S::rsrc(rej), S::rsrc(q));
        m.emit(Op::kIf, {}, S::rsrc(rej, S::swz_rep(0)));

        // The ends: a + (b - a) t at t0 > 0 and t1 < 1; values without perspective at the parameter of the window
        // positions (lerp_vtx); flat ones not at all
        gpu::Vec<uint32_t> va, vb;
        if (!va.resize(k.vin.size()) || !vb.resize(k.vin.size())) return (void)(oom = true);
        const uint32_t cut = m.temp(), us = m.temp();
        op(Op::kSlt, S::rdst(cut, 0x1), f1(0), S::rsrc(t01, S::swz_rep(0)));
        op(Op::kSlt, S::rdst(cut, 0x2), S::rsrc(t01, S::swz_rep(1)), f1(1));
        if (k.nopersp) { // us = t wb / ((1 - t) wa + t wb), or t where that is 0
            for (uint8_t e = 0; e < 2; ++e) {
                const S::Src t = S::rsrc(t01, S::swz_rep(e));
                const uint8_t mk = static_cast<uint8_t>(1u << e);
                op(Op::kAdd, S::rdst(q, 0x1), f1(1), S::neg(t));
                op(Op::kMul, S::rdst(q, 0x1), S::rsrc(q, S::swz_rep(0)), rep(pa, 3));
                op(Op::kMul, S::rdst(q, 0x2), t, rep(pb, 3));
                op(Op::kAdd, S::rdst(q, 0x1), S::rsrc(q, S::swz_rep(0)), S::rsrc(q, S::swz_rep(1)));
                op(Op::kDiv, S::rdst(q, 0x4), S::rsrc(q, S::swz_rep(1)), S::rsrc(q, S::swz_rep(0)));
                op(Op::kSne, S::rdst(q, 0x8), S::rsrc(q, S::swz_rep(0)), f1(0));
                op(Op::kSel, S::rdst(us, mk), S::rsrc(q, S::swz_rep(3)), S::rsrc(q, S::swz_rep(2)), t);
            }
        }
        for (uint32_t r = 0; r < k.vin.size(); ++r) {
            va[r] = vb[r] = ~0u;
            if (out[r] == ~0u || (k.flat >> r & 1 && r != pos)) continue;
            const S::Src A = S::gsrc(ia, in[r]), B = S::gsrc(ib, in[r]);
            const bool np = k.nopersp >> r & 1 && r != pos;
            va[r] = m.temp(), vb[r] = m.temp();
            op(Op::kAdd, S::rdst(q), B, S::neg(A));
            op(Op::kMul, S::rdst(va[r]), S::rsrc(q), S::rsrc(np ? us : t01, S::swz_rep(0)));
            op(Op::kAdd, S::rdst(va[r]), A, S::rsrc(va[r]));
            op(Op::kSel, S::rdst(va[r]), S::rsrc(cut, S::swz_rep(0)), S::rsrc(va[r]), A);
            op(Op::kMul, S::rdst(vb[r]), S::rsrc(q), S::rsrc(np ? us : t01, S::swz_rep(1)));
            op(Op::kAdd, S::rdst(vb[r]), A, S::rsrc(vb[r]));
            op(Op::kSel, S::rdst(vb[r]), S::rsrc(cut, S::swz_rep(1)), S::rsrc(vb[r]), B);
        }
        const uint32_t wa = m.temp(), wb = m.temp(), dd = m.temp(), o = m.temp(), sh = m.temp(), cw = m.temp(), xm = m.temp();
        window(S::rsrc(va[pos]), wa), window(S::rsrc(vb[pos]), wb);
        op(Op::kAdd, S::rdst(dd, 0x3), S::rsrc(wb), S::neg(S::rsrc(wa)));
        op(Op::kSne, S::rdst(q, 0x3), S::rsrc(dd), f1(0));
        op(Op::kOr, S::rdst(q, 0x1), S::rsrc(q, S::swz_rep(0)), S::rsrc(q, S::swz_rep(1)));
        m.emit(Op::kIf, {}, S::rsrc(q, S::swz_rep(0)));
        // x major: the offset (0, h) and the ends a sub-pixel back along x; else (h, 0) and along y
        op(Op::kSge, S::rdst(xm, 0x1), S::abs(S::rsrc(dd, S::swz_rep(0))), S::abs(S::rsrc(dd, S::swz_rep(1))));
        if (count != ~0u) { // the advance of the stipple counter: the fragments, or the length of antialiased lines
            const uint32_t sp = m.temp(), se = m.temp();
            if (k.aa) {
                op(Op::kMul, S::rdst(se, 0x3), S::rsrc(dd), S::rsrc(dd));
                op(Op::kAdd, S::rdst(se, 0x1), S::rsrc(se, S::swz_rep(0)), S::rsrc(se, S::swz_rep(1)));
                op(Op::kSqrt, S::rdst(count, 0x1), S::rsrc(se, S::swz_rep(0)));
            } else {
                span(xm, wa, wb, dd, sp, se, true);
                op(Op::kMov, S::rdst(count, 0x1), S::rsrc(se, S::swz_rep(1)));
            }
            m.emit(Op::kEndIf);
            m.emit(Op::kEndIf);
            return;
        }
        op(Op::kSel, S::rdst(o, 0x1), S::rsrc(xm, S::swz_rep(0)), f1(0), c(kSm4RowGs + 1, S::swz_rep(2)));
        op(Op::kSel, S::rdst(o, 0x2), S::rsrc(xm, S::swz_rep(0)), c(kSm4RowGs + 1, S::swz_rep(2)), f1(0));
        const uint32_t ln = m.temp();
        if (aa != ~0u) { // antialiased: the rectangle of the width around the segment, a pixel larger all round
            op(Op::kMul, S::rdst(ln, 0x3), S::rsrc(dd), S::rsrc(dd));
            op(Op::kAdd, S::rdst(ln, 0x1), S::rsrc(ln, S::swz_rep(0)), S::rsrc(ln, S::swz_rep(1)));
            op(Op::kSqrt, S::rdst(ln, 0x1), S::rsrc(ln, S::swz_rep(0)));
            op(Op::kMov, S::rdst(ln, 0x2), c(kSm4RowGs + 1, S::swz_rep(2)));
            op(Op::kMov, S::rdst(ln, 0xc), cnt != ~0u ? S::rsrc(cnt, S::swz(0, 0, 0, 3)) : f1(0));
            op(Op::kMov, S::rdst(ln, 0x8), f1(0));
            op(Op::kDiv, S::rdst(sh, 0x3), S::rsrc(dd), S::rsrc(ln, S::swz_rep(0)));
            op(Op::kAdd, S::rdst(q, 0x1), S::rsrc(ln, S::swz_rep(1)), f1(1.0f));
            op(Op::kMul, S::rdst(o, 0x3), S::rsrc(sh, S::swz(1, 0, 1, 0)), S::rsrc(q, S::swz_rep(0)));
            op(Op::kMov, S::rdst(o, 0x1), S::neg(S::rsrc(o, S::swz_rep(0))));
        }
        if (flip != ~0u) { // the strip b - o, a - o, b + o has the area -2 cross(b - a, o): of the sign flip
            op(Op::kMul, S::rdst(q, 0x1), S::rsrc(dd, S::swz_rep(0)), S::rsrc(o, S::swz_rep(1)));
            op(Op::kMul, S::rdst(q, 0x2), S::rsrc(dd, S::swz_rep(1)), S::rsrc(o, S::swz_rep(0)));
            op(Op::kAdd, S::rdst(q, 0x1), S::rsrc(q, S::swz_rep(0)), S::neg(S::rsrc(q, S::swz_rep(1))));
            op(Op::kMul, S::rdst(q, 0x1), S::rsrc(q, S::swz_rep(0)), S::rsrc(flip, S::swz_rep(0)));
            op(Op::kSlt, S::rdst(q, 0x1), f1(0), S::rsrc(q, S::swz_rep(0)));
            op(Op::kSel, S::rdst(o, 0x3), S::rsrc(q, S::swz_rep(0)), S::neg(S::rsrc(o)), S::rsrc(o));
        }
        if (aa == ~0u) {
            op(Op::kSlt, S::rdst(sh, 0x3), f1(0), S::rsrc(dd));
            op(Op::kSel, S::rdst(sh, 0x3), S::rsrc(sh), c(kSm4RowGs + 1, S::swz_rep(3)), S::neg(c(kSm4RowGs + 1, S::swz_rep(3))));
            op(Op::kSel, S::rdst(sh, 0x1), S::rsrc(xm, S::swz_rep(0)), S::rsrc(sh, S::swz_rep(0)), f1(0));
            op(Op::kSel, S::rdst(sh, 0x2), S::rsrc(xm, S::swz_rep(0)), f1(0), S::rsrc(sh, S::swz_rep(1)));
        }
        const uint32_t sp = m.temp(), se = m.temp();
        if (stip != ~0u) span(xm, wa, wb, dd, sp, se, cnt != ~0u);
        // the corners' t = (p - a).(b - a) / |b - a|^2 (GL 4.6 equation 14.5): il.x = 1 / |b - a|^2, il.y = qb - qa,
        // il.z = zb - za of the window depths, il.w the smallest 1 / w a corner takes
        const uint32_t il = m.temp(), tc = m.temp(), qw = m.temp(), sn = m.temp();
        op(Op::kDp2, S::rdst(il, 0x1), S::rsrc(dd), S::rsrc(dd));
        op(Op::kDiv, S::rdst(il, 0x1), f1(1.0f), S::rsrc(il, S::swz_rep(0)));
        op(Op::kAdd, S::rdst(il, 0x6), S::rsrc(wb, S::swz(0, 3, 2, 0)), S::neg(S::rsrc(wa, S::swz(0, 3, 2, 0))));
        op(Op::kMin, S::rdst(il, 0x8), S::rsrc(wa, S::swz_rep(3)), S::rsrc(wb, S::swz_rep(3)));
        op(Op::kMul, S::rdst(il, 0x8), S::rsrc(il, S::swz_rep(3)), f1(0.5f));
        // b - o, a - o, b + o, a + o
        const uint32_t prov = tri() ? (k.first ? 0 : 2) : k.first ? ia : ib;
        for (uint32_t v = 0; v < 4; ++v) {
            const bool at_b = !(v & 1);
            // antialiased: a pixel beyond both ends, then the side (the software pipe's order), else a sub-pixel back
            if (aa != ~0u) {
                op(Op::kAdd, S::rdst(cw, 0x3), S::rsrc(at_b ? wb : wa), at_b ? S::rsrc(sh) : S::neg(S::rsrc(sh)));
                op(Op::kAdd, S::rdst(cw, 0x3), S::rsrc(cw), v < 2 ? S::neg(S::rsrc(o)) : S::rsrc(o));
            } else {
                op(Op::kMul, S::rdst(cw, 0x3), S::rsrc(o), f1(v < 2 ? -1.0f : 1.0f));
                op(Op::kAdd, S::rdst(cw, 0x3), S::rsrc(at_b ? wb : wa), S::rsrc(cw));
                op(Op::kAdd, S::rdst(cw, 0x3), S::rsrc(cw), S::neg(S::rsrc(sh)));
            }
            // on the rasteriser's grid (gr::snap: clamped, 1/256 pixel, halves away from zero), where the reference
            // takes the corner's t
            op(Op::kMax, S::rdst(cw, 0x3), S::rsrc(cw), f1(-131072.0f));
            op(Op::kMin, S::rdst(cw, 0x3), S::rsrc(cw), f1(131072.0f));
            op(Op::kMad, S::rdst(sn, 0x3), S::abs(S::rsrc(cw)), f1(256.0f), f1(0.5f));
            op(Op::kFloor, S::rdst(sn, 0x3), S::rsrc(sn));
            op(Op::kSlt, S::rdst(sn, 0xc), S::rsrc(cw, S::swz(0, 1, 0, 1)), f1(0));
            op(Op::kSel, S::rdst(sn, 0x3), S::rsrc(sn, S::swz(2, 3, 2, 3)), S::neg(S::rsrc(sn)), S::rsrc(sn));
            op(Op::kMul, S::rdst(cw, 0x3), S::rsrc(sn), f1(1.0f / 256.0f));
            // tc: t, q = 1 / w (kept above half the ends' smaller one), the clip parameter t qb / q, the depth
            op(Op::kAdd, S::rdst(tc, 0x3), S::rsrc(cw), S::neg(S::rsrc(wa)));
            op(Op::kDp2, S::rdst(tc, 0x1), S::rsrc(tc), S::rsrc(dd));
            op(Op::kMul, S::rdst(tc, 0x1), S::rsrc(tc, S::swz_rep(0)), S::rsrc(il, S::swz_rep(0)));
            op(Op::kMad, S::rdst(tc, 0x2), S::rsrc(tc, S::swz_rep(0)), S::rsrc(il, S::swz_rep(1)), S::rsrc(wa, S::swz_rep(3)));
            op(Op::kMax, S::rdst(tc, 0x2), S::rsrc(tc, S::swz_rep(1)), S::rsrc(il, S::swz_rep(3)));
            op(Op::kMul, S::rdst(tc, 0x4), S::rsrc(tc, S::swz_rep(0)), S::rsrc(wb, S::swz_rep(3)));
            op(Op::kDiv, S::rdst(tc, 0x4), S::rsrc(tc, S::swz_rep(2)), S::rsrc(tc, S::swz_rep(1)));
            op(Op::kMad, S::rdst(tc, 0x8), S::rsrc(tc, S::swz_rep(0)), S::rsrc(il, S::swz_rep(2)), S::rsrc(wa, S::swz_rep(2)));
            op(Op::kDiv, S::rdst(qw, 0x1), f1(1.0f), S::rsrc(tc, S::swz_rep(1)));
            place(S::rsrc(cw), S::rsrc(tc, S::swz_rep(3)), S::rsrc(qw, S::swz_rep(0)));
            for (uint32_t r = 0; r < k.vin.size(); ++r)
                if (out[r] != ~0u && r != pos && va[r] != ~0u) {
                    op(Op::kAdd, S::rdst(q), S::rsrc(vb[r]), S::neg(S::rsrc(va[r])));
                    op(Op::kMad, S::odst(out[r]), S::rsrc(q), S::rsrc(tc, S::swz_rep(k.nopersp >> r & 1 ? 0 : 2)), S::rsrc(va[r]));
                }
            constant_outputs(prov);
            if (sprite != ~0u) op(Op::kMov, S::odst(sprite), f(0, 0, 0, 1)); // kPointCoord of lines
            if (aa != ~0u) {
                op(Op::kMov, S::rdst(cw, 0x3), S::rsrc(wa));
                op(Op::kMov, S::rdst(cw, 0xc), S::rsrc(sh, S::swz(0, 0, 0, 1)));
                op(Op::kMov, S::odst(aa), S::rsrc(cw));
                op(Op::kMov, S::odst(aa + 1), S::rsrc(ln));
            }
            if (stip != ~0u) { // the start along the major axis, y major, the counter there
                op(Op::kMov, S::rdst(cw, 0x1), S::rsrc(sp, S::swz_rep(0)));
                op(Op::kNot, S::rdst(cw, 0x2), S::rsrc(xm, S::swz_rep(0)));
                op(Op::kMov, S::rdst(cw, 0x4), cnt != ~0u ? S::rsrc(cnt, S::swz_rep(0)) : u1(0));
                op(Op::kMov, S::odst(stip, 0x7), S::rsrc(cw));
            }
            m.emit(Op::kEmit);
        }
        if (tri()) m.emit(Op::kEndPrim);
        if (stip != ~0u && cnt != ~0u) op(Op::kIAdd, S::rdst(cnt, 0x1), S::rsrc(cnt, S::swz_rep(0)), S::rsrc(se, S::swz_rep(1)));
        if (aa != ~0u && cnt != ~0u) op(Op::kAdd, S::rdst(cnt, 0x1), S::rsrc(cnt, S::swz_rep(0)), S::rsrc(ln, S::swz_rep(0)));
        m.emit(Op::kEndIf);
        m.emit(Op::kEndIf);
    }

    // det of the components a, b, c of the three input positions into x of t, as det(p0, p1 - p0, p2 - p0): 0 where
    // two positions are the same
    void det3(uint32_t t, uint8_t a, uint8_t b, uint8_t cc) {
        const S::Src p0 = S::gsrc(0, in[pos]), p1 = S::gsrc(1, in[pos]), p2 = S::gsrc(2, in[pos]);
        const uint8_t sw = S::swz(a, b, cc, cc);
        const uint32_t e1 = m.temp(), e2 = m.temp(), x = m.temp();
        op(Op::kAdd, S::rdst(e1, 0x7), S::swizzled(p1, sw), S::neg(S::swizzled(p0, sw)));
        op(Op::kAdd, S::rdst(e2, 0x7), S::swizzled(p2, sw), S::neg(S::swizzled(p0, sw)));
        op(Op::kMul, S::rdst(x, 0x7), S::rsrc(e1, S::swz(1, 2, 0, 0)), S::rsrc(e2, S::swz(2, 0, 1, 1)));
        op(Op::kMul, S::rdst(t, 0x7), S::rsrc(e1, S::swz(2, 0, 1, 1)), S::rsrc(e2, S::swz(1, 2, 0, 0)));
        op(Op::kAdd, S::rdst(x, 0x7), S::rsrc(x), S::neg(S::rsrc(t)));
        op(Op::kDp3, S::rdst(t, 0x1), S::swizzled(p0, sw), S::rsrc(x));
    }

    // fc.x: 1 where the triangle faces front, -1 back, 0 without area. With all w > 0 the exact sign of the area of
    // the snapped window positions (polygon() of the software pipe) in 13-bit limbs, else that of det(x, y, w)
    void facing(uint32_t fc) {
        const uint32_t X = snx = m.temp(), Y = sny = m.temp(), Z = snz = m.temp(), vis = snv = m.temp();
        const uint32_t wv = m.temp(), t = m.temp(), f = m.temp(), s = m.temp(), h = m.temp(), l = m.temp();
        const uint32_t A = m.temp(), B = m.temp();
        for (uint32_t v = 0; v < 3; ++v) {
            const S::Src p = S::gsrc(v, in[pos]);
            const uint8_t mk = static_cast<uint8_t>(1u << v);
            window(p, wv);
            op(Op::kMov, S::rdst(X, mk), rep(S::rsrc(wv), 0));
            op(Op::kMov, S::rdst(Y, mk), rep(S::rsrc(wv), 1));
            op(Op::kMov, S::rdst(Z, mk), rep(S::rsrc(wv), 2));
            op(Op::kSlt, S::rdst(vis, mk), f1(0), rep(p, 3));
        }
        op(Op::kMov, S::rdst(vis, 0x8), u1(~0u));
        all(vis);
        const uint32_t xy[2] = {X, Y};
        for (uint32_t z : xy) { // gr::snap: clamped, times 256 with halves away from zero
            op(Op::kMax, S::rdst(z, 0x7), S::rsrc(z), f1(-131072.0f));
            op(Op::kMin, S::rdst(z, 0x7), S::rsrc(z), f1(131072.0f));
            op(Op::kMad, S::rdst(t, 0x7), S::abs(S::rsrc(z)), f1(256.0f), f1(0.5f));
            op(Op::kSlt, S::rdst(wv, 0x7), S::rsrc(z), f1(0));
            op(Op::kSel, S::rdst(t, 0x7), S::rsrc(wv), S::neg(S::rsrc(t)), S::rsrc(t));
            op(Op::kF2I, S::rdst(z, 0x7), S::rsrc(t)); // truncates: the floor
        }
        // f = (x1 - x0, y2 - y0, x2 - x0, y1 - y0): the area is f.x f.y - f.z f.w
        op(Op::kISub, S::rdst(f, 0x5), S::rsrc(X, S::swz(1, 1, 2, 2)), S::rsrc(X, S::swz_rep(0)));
        op(Op::kISub, S::rdst(f, 0xa), S::rsrc(Y, S::swz(0, 2, 0, 1)), S::rsrc(Y, S::swz_rep(0)));
        op(Op::kXor, S::rdst(s, 0x3), S::rsrc(f, S::swz(0, 2, 0, 2)), S::rsrc(f, S::swz(1, 3, 1, 3)));
        op(Op::kILt, S::rdst(s, 0x3), S::rsrc(s), u1(0));
        op(Op::kIAbs, S::rdst(f), S::rsrc(f));
        op(Op::kUShr, S::rdst(h), S::rsrc(f), u1(13));
        op(Op::kAnd, S::rdst(l), S::rsrc(f), u1(0x1fff));
        // each product as (high, middle, low) limbs of 2^26, 2^13 and 1, negated by its sign, then their difference
        for (uint32_t k2 = 0; k2 < 2; ++k2) {
            const uint32_t P = k2 ? B : A;
            const uint8_t a = static_cast<uint8_t>(2 * k2), b = static_cast<uint8_t>(2 * k2 + 1);
            op(Op::kIMul, S::rdst(P, 0x1), S::rsrc(h, S::swz_rep(a)), S::rsrc(h, S::swz_rep(b)));
            op(Op::kIMul, S::rdst(P, 0x2), S::rsrc(h, S::swz_rep(a)), S::rsrc(l, S::swz_rep(b)));
            op(Op::kIMul, S::rdst(t, 0x2), S::rsrc(l, S::swz_rep(a)), S::rsrc(h, S::swz_rep(b)));
            op(Op::kIAdd, S::rdst(P, 0x2), S::rsrc(P), S::rsrc(t));
            op(Op::kIMul, S::rdst(P, 0x4), S::rsrc(l, S::swz_rep(a)), S::rsrc(l, S::swz_rep(b)));
            op(Op::kINeg, S::rdst(t, 0x7), S::rsrc(P));
            op(Op::kSel, S::rdst(P, 0x7), S::rsrc(s, S::swz_rep(k2)), S::rsrc(t), S::rsrc(P));
        }
        op(Op::kISub, S::rdst(A, 0x7), S::rsrc(A), S::rsrc(B));
        // carries from the low limb up: the high limb then gives the sign, else any rest is positive
        op(Op::kIShr, S::rdst(t, 0x4), S::rsrc(A, S::swz_rep(2)), u1(13));
        op(Op::kAnd, S::rdst(A, 0x4), S::rsrc(A, S::swz_rep(2)), u1(0x1fff));
        op(Op::kIAdd, S::rdst(A, 0x2), S::rsrc(A, S::swz_rep(1)), S::rsrc(t, S::swz_rep(2)));
        op(Op::kIShr, S::rdst(t, 0x2), S::rsrc(A, S::swz_rep(1)), u1(13));
        op(Op::kAnd, S::rdst(A, 0x2), S::rsrc(A, S::swz_rep(1)), u1(0x1fff));
        op(Op::kIAdd, S::rdst(A, 0x1), S::rsrc(A, S::swz_rep(0)), S::rsrc(t, S::swz_rep(1)));
        op(Op::kOr, S::rdst(t, 0x1), S::rsrc(A, S::swz_rep(1)), S::rsrc(A, S::swz_rep(2)));
        op(Op::kIEq, S::rdst(t, 0x2), S::rsrc(A, S::swz_rep(0)), u1(0));
        op(Op::kAnd, S::rdst(t, 0x1), S::rsrc(t, S::swz_rep(0)), S::rsrc(t, S::swz_rep(1)));
        op(Op::kILt, S::rdst(t, 0x2), u1(0), S::rsrc(A, S::swz_rep(0)));
        op(Op::kOr, S::rdst(t, 0x1), S::rsrc(t, S::swz_rep(0)), S::rsrc(t, S::swz_rep(1)));
        op(Op::kILt, S::rdst(t, 0x2), S::rsrc(A, S::swz_rep(0)), u1(0));
        op(Op::kSel, S::rdst(t, 0x4), S::rsrc(t, S::swz_rep(1)), f1(-1), f1(0));
        op(Op::kSel, S::rdst(t, 0x4), S::rsrc(t, S::swz_rep(0)), f1(1), S::rsrc(t, S::swz_rep(2)));
        op(Op::kMul, S::rdst(t, 0x4), S::rsrc(t, S::swz_rep(2)), c(kSm4RowGs + 5, S::swz_rep(3)));
        det3(fc, 0, 1, 3);
        op(Op::kSlt, S::rdst(t, 0x1), f1(0), S::rsrc(fc, S::swz_rep(0)));
        op(Op::kSlt, S::rdst(t, 0x2), S::rsrc(fc, S::swz_rep(0)), f1(0));
        op(Op::kSel, S::rdst(t, 0x2), S::rsrc(t, S::swz_rep(1)), f1(-1), f1(0));
        op(Op::kSel, S::rdst(t, 0x1), S::rsrc(t, S::swz_rep(0)), f1(1), S::rsrc(t, S::swz_rep(1)));
        op(Op::kMul, S::rdst(t, 0x1), S::rsrc(t, S::swz_rep(0)), c(kSm4RowGs + 4, S::swz_rep(1)));
        op(Op::kSel, S::rdst(fc, 0x1), S::rsrc(vis, S::swz_rep(0)), S::rsrc(t, S::swz_rep(2)), S::rsrc(t, S::swz_rep(0)));
    }
};

// A point: the square around the centre (point() above)
const char* points(const ExpandKey& k, S::Module& m) {
    Gen g(k, m);
    if (!g.io(S::GsPrim::kPoints, 4)) return "geometry shader inputs";
    g.point(0, ~0u);
    return m.failed() ? "out of memory" : nullptr;
}

// A line; of a strip with the stipple counter at its start: 0 for the first segment, else the inclusive sum of the
// scan before it (unit 1) at the instance's segments plus the primitive id
const char* lines(const ExpandKey& k, S::Module& m) {
    Gen g(k, m);
    if (!g.io(S::GsPrim::kLines, 4)) return "geometry shader inputs";
    uint32_t cnt = ~0u;
    if (k.strip) {
        const uint32_t w = m.temp(), q = m.temp(), x = m.temp();
        cnt = m.temp();
        g.op(Op::kIAdd, S::rdst(q, 0x1), S::isrc(g.prim_in, S::swz_rep(0)), g.c(kSm4RowGs + 4, S::swz_rep(3)));
        S::Inst& lw = m.emit(Op::kTxf, S::rdst(w, 0x1), S::rsrc(q, S::swz_rep(0)), g.u1(0));
        lw.unit = 0, lw.target = S::TexTarget::kBuffer;
        if (g.inst != ~0u) {
            g.op(Op::kIMul, S::rdst(q, 0x2), Gen::rep(S::gsrc(0, g.in[g.inst]), 0), g.c(kSm4RowGs + 6, S::swz_rep(0)));
            g.op(Op::kIAdd, S::rdst(q, 0x2), S::rsrc(q, S::swz_rep(1)), S::isrc(g.prim_in, S::swz_rep(0)));
        } else {
            g.op(Op::kMov, S::rdst(q, 0x2), S::isrc(g.prim_in, S::swz_rep(0)));
        }
        g.op(Op::kIAdd, S::rdst(q, 0x2), S::rsrc(q, S::swz_rep(1)), g.u1(~0u));
        S::Inst& ls = m.emit(Op::kTxf, S::rdst(x, 0x1), S::rsrc(q, S::swz_rep(1)), g.u1(0));
        ls.unit = 1, ls.target = S::TexTarget::kBuffer;
        g.op(Op::kSel, S::rdst(cnt, 0x1), S::rsrc(w, S::swz_rep(0)), S::rsrc(x, S::swz_rep(0)), g.u1(0));
    }
    g.segment(0, 1, ~0u, cnt);
    return m.failed() || g.oom ? "out of memory" : nullptr;
}

// The stipple advance of a segment as one point of stream output, 0 where nothing of it is drawn
const char* line_count(const ExpandKey& k, S::Module& m) {
    Gen g(k, m);
    if (!g.io(S::GsPrim::kLines, 1)) return "geometry shader inputs";
    g.op(Op::kMov, S::rdst(g.count, 0x1), g.u1(0));
    g.segment(0, 1, ~0u, ~0u);
    g.op(Op::kMov, S::odst(g.out[g.pos], 0x1), S::rsrc(g.count, S::swz_rep(0)));
    m.emit(Op::kEmit);
    return m.failed() || g.oom ? "out of memory" : nullptr;
}

// A pass of the segmented scan (expand.h): the value of the instance's segment plus those kExpandScanRadix - 1 steps
// back within its strip, by stream output of a point list; floats for antialiased lines
const char* scan(const ExpandKey& k, S::Module& m) {
    Gen g(k, m);
    m.stage = S::Stage::kVertex;
    m.cbuf(kSm4DriverCb, kSm4DriverVec4s);
    const uint32_t vid = m.input(Sem::kVertexId), iid = m.input(Sem::kInstanceId);
    const uint32_t pos = m.output(Sem::kPosition), val = m.output(kSm4CountVar.sem, kSm4CountVar.index, 0x1);
    m.sampler(0, S::TexTarget::kBuffer, S::TexRet::kUint), m.sampler(1, S::TexTarget::kBuffer, S::TexRet::kUint);
    const uint32_t t = m.temp(), v = m.temp(), q = m.temp(), x = m.temp();
    auto ld = [&](uint32_t dst, uint8_t mask, S::Src at, uint32_t unit) {
        S::Inst& in = m.emit(Op::kTxf, S::rdst(dst, mask), at, g.u1(0));
        in.unit = unit, in.target = S::TexTarget::kBuffer;
    };
    // t.x the segment's number in its strip, t.y the element of the instance's segment
    g.op(Op::kIAdd, S::rdst(t, 0x1), S::isrc(vid, S::swz_rep(0)), g.c(kSm4RowGs + 4, S::swz_rep(3)));
    ld(t, 0x1, S::rsrc(t, S::swz_rep(0)), 0); // the texel's x into x
    g.op(Op::kIMul, S::rdst(t, 0x2), S::isrc(iid, S::swz_rep(0)), g.c(kSm4RowGs + 6, S::swz_rep(0)));
    g.op(Op::kIAdd, S::rdst(t, 0x2), S::rsrc(t, S::swz_rep(1)), S::isrc(vid, S::swz_rep(0)));
    ld(v, 0x1, S::rsrc(t, S::swz_rep(1)), 1);
    for (uint32_t r = 1; r < kExpandScanRadix; ++r) {
        g.op(Op::kIMul, S::rdst(q, 0x1), g.c(kSm4RowGs + 6, S::swz_rep(1)), g.u1(r));
        g.op(Op::kUGe, S::rdst(q, 0x2), S::rsrc(t, S::swz_rep(0)), S::rsrc(q, S::swz_rep(0)));
        m.emit(Op::kIf, {}, S::rsrc(q, S::swz_rep(1)));
        g.op(Op::kISub, S::rdst(q, 0x1), S::rsrc(t, S::swz_rep(1)), S::rsrc(q, S::swz_rep(0)));
        ld(x, 0x1, S::rsrc(q, S::swz_rep(0)), 1);
        g.op(k.aa ? Op::kAdd : Op::kIAdd, S::rdst(v, 0x1), S::rsrc(v, S::swz_rep(0)), S::rsrc(x, S::swz_rep(0)));
        m.emit(Op::kEndIf);
    }
    g.op(Op::kMov, S::odst(val, 0x1), S::rsrc(v, S::swz_rep(0)));
    g.op(Op::kMov, S::odst(pos), g.f(2.0f, 2.0f, 0.0f, 1.0f)); // outside the view volume: stream output only
    return m.failed() ? "out of memory" : nullptr;
}

// A triangle in polygon mode line or point (GL 3.2 section 3.6.4): its facing from the clip positions (the sign of the
// area of the visible part of any triangle is that of det(x, y, w)), culled by face and cull distances, then the
// boundary edges of its word as lines with one stipple counter from vertex 0 on, or their first vertices as points;
// strips of the triangle's facing for D3D's face of the stencil test and SV_IsFrontFace. The polygon offset comes from
// the depth slope of the plane through the positions.
const char* tris(const ExpandKey& k, S::Module& m) {
    Gen g(k, m);
    if (!g.io(S::GsPrim::kTriangles, 12)) return "geometry shader inputs";
    const uint32_t w = g.word = m.temp(), fc = m.temp(), q = m.temp();
    g.op(Op::kIAdd, S::rdst(q, 0x1), S::isrc(g.prim_in, S::swz_rep(0)), g.c(kSm4RowGs + 4, S::swz_rep(3)));
    S::Inst& ld = m.emit(Op::kTxf, S::rdst(w), S::rsrc(q, S::swz_rep(0)), g.u1(0));
    ld.unit = 0, ld.target = S::TexTarget::kBuffer;
    // Facing: fc.x the area's sign as the face of D3D's strips wants it (1 front, -1 back), fc.y drawn; zero area
    // is back-facing (GL 4.6 section 14.6.1)
    g.facing(fc);
    g.op(Op::kSeq, S::rdst(q, 0x1), S::rsrc(fc, S::swz_rep(0)), g.f1(0));
    g.op(Op::kSel, S::rdst(fc, 0x1), S::rsrc(q, S::swz_rep(0)), g.f1(-1), S::rsrc(fc, S::swz_rep(0)));
    g.op(Op::kSlt, S::rdst(q, 0x1), g.f1(0), S::rsrc(fc, S::swz_rep(0)));
    g.op(Op::kSlt, S::rdst(q, 0x2), S::rsrc(fc, S::swz_rep(0)), g.f1(0));
    g.op(Op::kAnd, S::rdst(q, 0xc), g.c(kSm4RowGs + 4, S::swz_rep(2)), g.u(0, 0, 1, 2));
    g.op(Op::kIEq, S::rdst(q, 0xc), S::rsrc(q), g.u1(0));
    g.op(Op::kAnd, S::rdst(q, 0x3), S::rsrc(q), S::rsrc(q, S::swz(2, 3, 2, 3)));
    g.op(Op::kOr, S::rdst(fc, 0x2), S::rsrc(q, S::swz_rep(0)), S::rsrc(q, S::swz_rep(1)));
    for (uint32_t r : g.culls) { // culled when a distance is negative at all three vertices
        const uint32_t d0 = m.temp(), d1 = m.temp();
        g.distances(d0, 0, r, false), g.distances(d1, 1, r, false);
        g.op(Op::kMax, S::rdst(d0), S::rsrc(d0), S::rsrc(d1));
        g.distances(d1, 2, r, false);
        g.op(Op::kMax, S::rdst(d0), S::rsrc(d0), S::rsrc(d1));
        g.op(Op::kSlt, S::rdst(d0), S::rsrc(d0), g.f1(0));
        g.any(d0);
        g.op(Op::kNot, S::rdst(d0, 0x1), S::rsrc(d0, S::swz_rep(0)));
        g.op(Op::kAnd, S::rdst(fc, 0x2), S::rsrc(fc, S::swz_rep(1)), S::rsrc(d0, S::swz_rep(0)));
    }
    m.emit(Op::kIf, {}, S::rsrc(fc, S::swz_rep(1)));
    if (k.offset) { // o = m factor + r units, clamped (geom_rules.h offset); NaN gives 0
        const uint32_t o = g.off = m.temp(), d = m.temp();
        g.det3(d, 1, 2, 3); // the plane's normal: dz/dx of z / w over x / w is -det(y, z, w) / det(x, y, w)
        g.det3(q, 0, 2, 3);
        g.op(Op::kMov, S::rdst(d, 0x2), S::rsrc(q, S::swz_rep(0)));
        g.det3(q, 0, 1, 3);
        g.op(Op::kDiv, S::rdst(d, 0x3), S::rsrc(d), S::rsrc(q, S::swz_rep(0)));
        g.op(Op::kMul, S::rdst(d, 0x3), S::abs(S::rsrc(d)), g.c(kSm4RowGs + 5));
        { // all w > 0: from the snapped positions and window depths as the software pipe (geom_rules.h offset)
            const uint32_t e = m.temp(), z = m.temp(), t2 = m.temp(), t3 = m.temp();
            g.op(Op::kISub, S::rdst(e, 0x5), S::rsrc(g.snx, S::swz(1, 1, 2, 2)), S::rsrc(g.snx, S::swz_rep(0)));
            g.op(Op::kISub, S::rdst(e, 0xa), S::rsrc(g.sny, S::swz(1, 1, 2, 2)), S::rsrc(g.sny, S::swz_rep(0)));
            g.op(Op::kI2F, S::rdst(e), S::rsrc(e));
            g.op(Op::kMul, S::rdst(z, 0x7), S::rsrc(g.snz), g.c(kSm4RowGs + 2, S::swz_rep(0)));
            g.op(Op::kAdd, S::rdst(z, 0x7), S::rsrc(z), g.c(kSm4RowGs + 5, S::swz_rep(2)));
            g.op(Op::kAdd, S::rdst(z, 0x6), S::rsrc(z), S::neg(S::rsrc(z, S::swz_rep(0))));
            g.op(Op::kMul, S::rdst(t2, 0x3), S::rsrc(z, S::swz(1, 2, 0, 0)), S::rsrc(e, S::swz(3, 0, 0, 0)));
            g.op(Op::kMul, S::rdst(t3, 0x3), S::rsrc(z, S::swz(2, 1, 0, 0)), S::rsrc(e, S::swz(1, 2, 0, 0)));
            g.op(Op::kAdd, S::rdst(t2, 0x3), S::rsrc(t2), S::neg(S::rsrc(t3)));
            g.op(Op::kMul, S::rdst(t3, 0x1), S::rsrc(e, S::swz_rep(0)), S::rsrc(e, S::swz_rep(3)));
            g.op(Op::kMul, S::rdst(t3, 0x2), S::rsrc(e, S::swz_rep(2)), S::rsrc(e, S::swz_rep(1)));
            g.op(Op::kAdd, S::rdst(t3, 0x1), S::rsrc(t3, S::swz_rep(0)), S::neg(S::rsrc(t3, S::swz_rep(1))));
            g.op(Op::kMul, S::rdst(t2, 0x3), S::rsrc(t2), g.f1(256.0f));
            g.op(Op::kDiv, S::rdst(t2, 0x3), S::rsrc(t2), S::rsrc(t3, S::swz_rep(0)));
            g.op(Op::kSel, S::rdst(d, 0x3), S::rsrc(g.snv, S::swz_rep(0)), S::abs(S::rsrc(t2)), S::rsrc(d));
        }
        g.op(Op::kMax, S::rdst(o, 0x1), S::rsrc(d, S::swz_rep(0)), S::rsrc(d, S::swz_rep(1)));
        g.op(Op::kMul, S::rdst(o, 0x1), S::rsrc(o, S::swz_rep(0)), g.c(kSm4RowGs + 3, S::swz_rep(1)));
        // r: the constant, or 2^(e - 23) of the largest window depth exponent e of the vertices in front of the eye
        g.op(Op::kMov, S::rdst(d, 0x1), g.c(kSm4RowGs + 4, S::swz_rep(0)));
        g.op(Op::kIEq, S::rdst(d, 0x2), S::rsrc(d, S::swz_rep(0)), g.u1(0));
        m.emit(Op::kIf, {}, S::rsrc(d, S::swz_rep(1)));
        g.op(Op::kMov, S::rdst(d, 0x4), g.f1(0));
        // without depth clamping clipped to the window depths of near (cz - sz, or cz for half z) and far (cz + sz)
        const uint32_t lim = m.temp();
        g.op(Op::kMul, S::rdst(lim, 0x1), g.c(kSm4RowGs + 2, S::swz_rep(0)), g.c(kSm4RowGs + 2, S::swz_rep(2)));
        g.op(Op::kAdd, S::rdst(lim, 0x1), g.c(kSm4RowGs + 5, S::swz_rep(2)), S::neg(S::rsrc(lim, S::swz_rep(0))));
        g.op(Op::kAdd, S::rdst(lim, 0x2), g.c(kSm4RowGs + 5, S::swz_rep(2)), g.c(kSm4RowGs + 2, S::swz_rep(0)));
        g.op(Op::kMin, S::rdst(lim, 0x4), S::rsrc(lim, S::swz_rep(0)), S::rsrc(lim, S::swz_rep(1)));
        g.op(Op::kMax, S::rdst(lim, 0x8), S::rsrc(lim, S::swz_rep(0)), S::rsrc(lim, S::swz_rep(1)));
        g.op(Op::kSel, S::rdst(lim, 0xc), g.c(kSm4RowGs + 2, S::swz_rep(3)), g.f(0, 0, -3e38f, 3e38f), S::rsrc(lim));
        for (uint32_t v = 0; v < 3; ++v) {
            const S::Src p = S::gsrc(v, g.in[g.pos]);
            g.op(Op::kDiv, S::rdst(q, 0x1), Gen::rep(p, 2), Gen::rep(p, 3));
            g.op(Op::kMad, S::rdst(q, 0x1), S::rsrc(q, S::swz_rep(0)), g.c(kSm4RowGs + 2, S::swz_rep(0)),
                 g.c(kSm4RowGs + 5, S::swz_rep(2)));
            g.op(Op::kMax, S::rdst(q, 0x1), S::rsrc(q, S::swz_rep(0)), S::rsrc(lim, S::swz_rep(2)));
            g.op(Op::kMin, S::rdst(q, 0x1), S::rsrc(q, S::swz_rep(0)), S::rsrc(lim, S::swz_rep(3)));
            g.op(Op::kSlt, S::rdst(q, 0x2), g.f1(0), Gen::rep(p, 3));
            g.op(Op::kSel, S::rdst(q, 0x1), S::rsrc(q, S::swz_rep(1)), S::abs(S::rsrc(q, S::swz_rep(0))), g.f1(0));
            g.op(Op::kMax, S::rdst(d, 0x4), S::rsrc(d, S::swz_rep(2)), S::rsrc(q, S::swz_rep(0)));
        }
        g.op(Op::kUShr, S::rdst(d, 0x4), S::rsrc(d, S::swz_rep(2)), g.u1(23));
        g.op(Op::kAnd, S::rdst(d, 0x4), S::rsrc(d, S::swz_rep(2)), g.u1(0xff));
        g.op(Op::kIAdd, S::rdst(d, 0x4), S::rsrc(d, S::swz_rep(2)), g.u1(static_cast<uint32_t>(-23)));
        g.op(Op::kIMax, S::rdst(d, 0x4), S::rsrc(d, S::swz_rep(2)), g.u1(1));
        g.op(Op::kShl, S::rdst(d, 0x1), S::rsrc(d, S::swz_rep(2)), g.u1(23));
        m.emit(Op::kEndIf);
        g.op(Op::kMad, S::rdst(o, 0x1), S::rsrc(d, S::swz_rep(0)), g.c(kSm4RowGs + 3, S::swz_rep(2)), S::rsrc(o, S::swz_rep(0)));
        const S::Src cl = g.c(kSm4RowGs + 3, S::swz_rep(3));
        g.op(Op::kSlt, S::rdst(d, 0x1), g.f1(0), cl);
        g.op(Op::kSlt, S::rdst(d, 0x2), cl, g.f1(0));
        g.op(Op::kMin, S::rdst(q, 0x1), S::rsrc(o, S::swz_rep(0)), cl);
        g.op(Op::kMax, S::rdst(q, 0x2), S::rsrc(o, S::swz_rep(0)), cl);
        g.op(Op::kSel, S::rdst(o, 0x1), S::rsrc(d, S::swz_rep(0)), S::rsrc(q, S::swz_rep(0)), S::rsrc(o, S::swz_rep(0)));
        g.op(Op::kSel, S::rdst(o, 0x1), S::rsrc(d, S::swz_rep(1)), S::rsrc(q, S::swz_rep(1)), S::rsrc(o, S::swz_rep(0)));
        g.op(Op::kSeq, S::rdst(d, 0x1), S::rsrc(o, S::swz_rep(0)), S::rsrc(o, S::swz_rep(0)));
        g.op(Op::kSel, S::rdst(o, 0x1), S::rsrc(d, S::swz_rep(0)), S::rsrc(o, S::swz_rep(0)), g.f1(0));
    }
    // the stipple counter: of fragments, antialiased of the lengths (a float)
    const uint32_t cnt = k.kind == kExpandTriLines && k.stipple ? m.temp() : ~0u;
    if (cnt != ~0u) g.op(Op::kMov, S::rdst(cnt, 0x1), g.u1(0));
    for (uint32_t e = 0; e < 3; ++e) {
        g.op(Op::kAnd, S::rdst(q, 0x1), S::rsrc(w, S::swz_rep(0)), g.u1(1u << e));
        m.emit(Op::kIf, {}, S::rsrc(q, S::swz_rep(0)));
        if (k.kind == kExpandTriLines) g.segment(e, (e + 1) % 3, fc, cnt);
        else g.point(e, fc);
        m.emit(Op::kEndIf);
    }
    m.emit(Op::kEndIf);
    return m.failed() || g.oom ? "out of memory" : nullptr;
}

} // namespace

bool ExpandKey::same(const ExpandKey& o) const {
    if (kind != o.kind || aa != o.aa || strip != o.strip || prog_size != o.prog_size || sprite != o.sprite || sprite_lower != o.sprite_lower ||
        grid != o.grid || win_lower != o.win_lower ||
        prim_id != o.prim_id || first != o.first || stipple != o.stipple || offset != o.offset || flat != o.flat ||
        nopersp != o.nopersp || vin.size() != o.vin.size())
        return false;
    for (size_t i = 0; i < vin.size(); ++i)
        if (vin[i].sem != o.vin[i].sem || vin[i].index != o.vin[i].index || vin[i].mask != o.vin[i].mask) return false;
    return true;
}

bool ExpandKey::copy(const ExpandKey& o) {
    kind = o.kind, prog_size = o.prog_size, sprite = o.sprite, sprite_lower = o.sprite_lower, prim_id = o.prim_id;
    grid = o.grid, win_lower = o.win_lower;
    first = o.first, stipple = o.stipple, offset = o.offset, flat = o.flat, nopersp = o.nopersp, aa = o.aa;
    strip = o.strip;
    vin.clear();
    return vin.append(o.vin.data(), o.vin.size());
}

const char* expand_gs(const ExpandKey& k, S::Module& m) {
    m = S::Module{};
    const char* e = k.kind == kExpandPoints ? points(k, m) : k.kind == kExpandLines ? lines(k, m)
                  : k.kind == kExpandTriLines || k.kind == kExpandTriPoints ? tris(k, m)
                  : k.kind == kExpandLineCount ? line_count(k, m) : k.kind == kExpandScan ? scan(k, m) : "expansion kind";
    const char* verr = nullptr;
    if (!e && !S::validate(m, &verr)) e = verr ? verr : "invalid geometry shader";
    return e;
}

} // namespace fb::svga
