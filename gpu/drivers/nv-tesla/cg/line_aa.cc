// Antialiased lines as quads with a coverage fragment program variant
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-tesla/cg/line_aa.h"

namespace fb::nvt {

namespace S = gpu::shader;

namespace {

constexpr float kWMin = 1e-5f;     // segments are clipped to w >= kWMin before the window-space expansion
constexpr float kLenMin2 = 1e-12f; // squared window length below which a segment has no area

uint32_t bits(float f) {
    uint32_t u;
    __builtin_memcpy(&u, &f, 4);
    return u;
}

S::Src rep(S::Src s, uint8_t c) { return S::swizzled(s, S::swz_rep(c)); }

} // namespace

void line_aa_params(float vp_w, float vp_h, float width, bool stipple, uint32_t factor, uint32_t pattern, uint32_t* w) {
    const float hw = (width < 1.0f ? 1.0f : width) * 0.5f;
    const uint32_t f = stipple && factor ? factor : 1u;
    w[0] = bits((vp_w < 0 ? -vp_w : vp_w) * 0.5f), w[1] = bits((vp_h < 0 ? -vp_h : vp_h) * 0.5f), w[2] = bits(hw), w[3] = 0;
    w[4] = bits(static_cast<float>(f)), w[5] = stipple ? pattern & 0xffffu : 0xffffu, w[6] = bits(1.0f / static_cast<float>(f));
    w[7] = 0;
}

bool line_aa_gs(const gpu::Vec<S::Io>& vs_out, uint64_t flat, bool first, S::Module& m) {
    using S::Op;
    m = S::Module{};
    m.stage = S::Stage::kGeometry, m.gs_in = S::GsPrim::kLines, m.gs_out = S::GsPrim::kTriangles, m.gs_max_vertices = 4;
    if (vs_out.size() + 1 > S::kMaxIo) return false;
    gpu::Vec<uint32_t> ins, outs;
    uint32_t pos = S::kNoRel, pos_out = 0;
    for (const S::Io& io : vs_out) {
        if (io.sem == S::Sem::kLayer || io.sem == S::Sem::kViewport || io.sem == S::Sem::kPrimitiveId) return false;
        const bool skip = io.sem == S::Sem::kPointSize; // no points come out
        const uint32_t i = skip ? S::kNoRel : m.input(io.sem, io.index, S::Interp::kSmooth, io.mask);
        const uint32_t o = skip ? S::kNoRel : m.output(io.sem, io.index, io.mask);
        if (!ins.push(i) || !outs.push(o)) return false;
        if (io.sem == S::Sem::kPosition) pos = i, pos_out = o;
    }
    if (pos == S::kNoRel) return false;
    const uint32_t lv = m.output(S::Sem::kGeneric, kLineVarying, 0xf);
    m.cbuf(0, kLineAaVec4s);
    const S::Src c0 = S::csrc(0, 0), p0 = S::gsrc(0, pos), p1 = S::gsrc(1, pos);
    const uint32_t kc = m.imm_f(kWMin, kLenMin2, 1.0f, 0.25f), k01 = m.imm_f(0.0f, 1.0f, -1.0f, 0.0f);
    const S::Src eps = S::msrc(kc, S::swz_rep(0)), lmin = S::msrc(kc, S::swz_rep(1)), one = S::msrc(kc, S::swz_rep(2));
    const uint32_t w = m.temp(), cnd = m.temp(), d = m.temp(), t = m.temp(), q0 = m.temp(), q1 = m.temp(), s = m.temp();
    const uint32_t dir = m.temp(), ext = m.temp(), ep = m.temp(), tv = m.temp(), off = m.temp(), vp = m.temp(), x = m.temp();
    // w of both ends; a segment entirely at w < kWMin is not drawn
    m.emit(Op::kMov, S::rdst(w, 0x1), rep(p0, 3));
    m.emit(Op::kMov, S::rdst(w, 0x2), rep(p1, 3));
    m.emit(Op::kSlt, S::rdst(cnd, 0x3), S::rsrc(w), eps);
    m.emit(Op::kAnd, S::rdst(cnd, 0x4), S::rsrc(cnd, S::swz_rep(0)), S::rsrc(cnd, S::swz_rep(1)));
    m.emit(Op::kIf, {}, S::rsrc(cnd, S::swz_rep(2)));
    m.emit(Op::kRet);
    m.emit(Op::kEndIf);
    // clipped parameters t.x (start), t.y (end) along d = p1 - p0
    m.emit(Op::kAdd, S::rdst(d), p1, S::neg(p0));
    m.emit(Op::kAdd, S::rdst(x, 0x1), eps, S::neg(S::rsrc(w, S::swz_rep(0))));
    m.emit(Op::kAdd, S::rdst(x, 0x2), S::rsrc(w, S::swz_rep(1)), S::neg(S::rsrc(w, S::swz_rep(0))));
    m.emit(Op::kDiv, S::rdst(x, 0x1), S::rsrc(x, S::swz_rep(0)), S::rsrc(x, S::swz_rep(1)));
    m.emit(Op::kSel, S::rdst(t, 0x1), S::rsrc(cnd, S::swz_rep(0)), S::rsrc(x, S::swz_rep(0)), S::msrc(k01, S::swz_rep(0)));
    m.emit(Op::kSel, S::rdst(t, 0x2), S::rsrc(cnd, S::swz_rep(1)), S::rsrc(x, S::swz_rep(0)), S::msrc(k01, S::swz_rep(1)));
    m.emit(Op::kMad, S::rdst(q0), S::rsrc(d), S::rsrc(t, S::swz_rep(0)), p0);
    m.emit(Op::kMad, S::rdst(q1), S::rsrc(d), S::rsrc(t, S::swz_rep(1)), p0);
    // window positions s.xy (start), s.zw (end) relative to the viewport centre
    m.emit(Op::kRcp, S::rdst(x, 0x1), S::rsrc(q0, S::swz_rep(3)));
    m.emit(Op::kRcp, S::rdst(x, 0x2), S::rsrc(q1, S::swz_rep(3)));
    m.emit(Op::kMul, S::rdst(s, 0x3), S::rsrc(q0), S::rsrc(x, S::swz_rep(0)));
    m.emit(Op::kMul, S::rdst(s, 0xc), S::rsrc(q1, S::swz(0, 1, 0, 1)), S::rsrc(x, S::swz_rep(1)));
    m.emit(Op::kMul, S::rdst(s), S::rsrc(s), S::swizzled(c0, S::swz(0, 1, 0, 1)));
    // dir.xy unit direction, dir.zw normal, x.x length, x.y 1 / length; no area: not drawn
    m.emit(Op::kAdd, S::rdst(dir, 0x3), S::rsrc(s, S::swz(2, 3, 2, 3)), S::neg(S::rsrc(s)));
    m.emit(Op::kDp2, S::rdst(x, 0x4), S::rsrc(dir), S::rsrc(dir));
    m.emit(Op::kSlt, S::rdst(cnd, 0x1), S::rsrc(x, S::swz_rep(2)), lmin);
    m.emit(Op::kIf, {}, S::rsrc(cnd, S::swz_rep(0)));
    m.emit(Op::kRet);
    m.emit(Op::kEndIf);
    m.emit(Op::kRsq, S::rdst(x, 0x2), S::rsrc(x, S::swz_rep(2)));
    m.emit(Op::kMul, S::rdst(x, 0x1), S::rsrc(x, S::swz_rep(2)), S::rsrc(x, S::swz_rep(1)));
    m.emit(Op::kMul, S::rdst(dir, 0x3), S::rsrc(dir), S::rsrc(x, S::swz_rep(1)));
    m.emit(Op::kMov, S::rdst(dir, 0xc), S::rsrc(dir, S::swz(0, 0, 1, 0)));
    m.emit(Op::kMov, S::rdst(dir, 0x4), S::neg(S::rsrc(dir, S::swz_rep(1))));
    // Ends one pixel out at window parameters u = -1 / length and 1 + 1 / length, as homogeneous parameters
    // th = u wa / (wb + u (wa - wb)); where that denominator gets small the end moves out at constant w instead.
    // ext.xy: th, ext.zw: the extra window offset along the line
    m.emit(Op::kMov, S::rdst(ext, 0x1), S::neg(S::rsrc(x, S::swz_rep(1))));
    m.emit(Op::kAdd, S::rdst(ext, 0x2), S::rsrc(x, S::swz_rep(1)), one);
    m.emit(Op::kAdd, S::rdst(cnd, 0x1), S::rsrc(q0, S::swz_rep(3)), S::neg(S::rsrc(q1, S::swz_rep(3))));
    m.emit(Op::kMad, S::rdst(cnd, 0x6), S::rsrc(ext, S::swz(0, 0, 1, 0)), S::rsrc(cnd, S::swz_rep(0)), S::rsrc(q1, S::swz_rep(3)));
    m.emit(Op::kMul, S::rdst(ep, 0x3), S::rsrc(ext), S::rsrc(q0, S::swz_rep(3)));
    m.emit(Op::kDiv, S::rdst(ep, 0x3), S::rsrc(ep), S::rsrc(cnd, S::swz(1, 2, 1, 2)));
    m.emit(Op::kMin, S::rdst(cnd, 0x1), S::rsrc(q0, S::swz_rep(3)), S::rsrc(q1, S::swz_rep(3)));
    m.emit(Op::kMul, S::rdst(cnd, 0x1), S::rsrc(cnd, S::swz_rep(0)), S::msrc(kc, S::swz_rep(3)));
    m.emit(Op::kSlt, S::rdst(cnd, 0x6), S::rsrc(cnd, S::swz_rep(0)), S::rsrc(cnd));
    m.emit(Op::kSel, S::rdst(ext, 0x3), S::rsrc(cnd, S::swz(1, 2, 1, 2)), S::rsrc(ep), S::msrc(k01));
    m.emit(Op::kSel, S::rdst(ext, 0xc), S::rsrc(cnd, S::swz(1, 1, 1, 2)), S::msrc(k01, S::swz_rep(0)),
           S::msrc(k01, S::swz(0, 0, 2, 1)));
    // vertex parameters along the clipped segment: tv.x start, tv.y end; the reach across, e = half width + 1
    m.emit(Op::kAdd, S::rdst(x, 0x4), S::rsrc(t, S::swz_rep(1)), S::neg(S::rsrc(t, S::swz_rep(0))));
    m.emit(Op::kMad, S::rdst(tv, 0x3), S::rsrc(ext), S::rsrc(x, S::swz_rep(2)), S::rsrc(t, S::swz_rep(0)));
    m.emit(Op::kAdd, S::rdst(x, 0x8), S::swizzled(c0, S::swz_rep(2)), one);
    m.emit(Op::kRcp, S::rdst(vp, 0x1), S::swizzled(c0, S::swz_rep(0)));
    m.emit(Op::kRcp, S::rdst(vp, 0x2), S::swizzled(c0, S::swz_rep(1)));
    m.emit(Op::kAdd, S::rdst(d), S::rsrc(q1), S::neg(S::rsrc(q0)));
    for (uint32_t end = 0; end < 2; ++end)
        for (uint32_t side = 0; side < 2; ++side) {
            const S::Src th = S::rsrc(ext, S::swz_rep(static_cast<uint8_t>(end))), along = S::rsrc(ext, S::swz_rep(static_cast<uint8_t>(2 + end)));
            const S::Src e = side ? S::rsrc(x, S::swz_rep(3)) : S::neg(S::rsrc(x, S::swz_rep(3)));
            // window offset: along the line by `along`, across by -e / +e; in clip space times w / viewport scale
            m.emit(Op::kMul, S::rdst(off, 0x3), S::rsrc(dir), along);
            m.emit(Op::kMad, S::rdst(off, 0x3), S::rsrc(dir, S::swz(2, 3, 2, 3)), e, S::rsrc(off));
            m.emit(Op::kMul, S::rdst(off, 0x3), S::rsrc(off), S::rsrc(vp));
            m.emit(Op::kMad, S::rdst(cnd), S::rsrc(d), th, S::rsrc(q0));
            m.emit(Op::kMad, S::rdst(cnd, 0x3), S::rsrc(off), S::rsrc(cnd, S::swz_rep(3)), S::rsrc(cnd));
            m.emit(Op::kMov, S::odst(pos_out), S::rsrc(cnd));
            const S::Src tp = S::rsrc(tv, S::swz_rep(static_cast<uint8_t>(end)));
            for (uint32_t i = 0; i < vs_out.size(); ++i) {
                if (ins[i] == S::kNoRel || ins[i] == pos) continue;
                const uint8_t mk = vs_out[i].mask;
                if (i < 64 && (flat >> i & 1)) {
                    m.emit(Op::kMov, S::odst(outs[i], mk), S::gsrc(first ? 0 : 1, ins[i]));
                    continue;
                }
                m.emit(Op::kAdd, S::rdst(off, mk), S::gsrc(1, ins[i]), S::neg(S::gsrc(0, ins[i])));
                m.emit(Op::kMad, S::odst(outs[i], mk), S::rsrc(off), tp, S::gsrc(0, ins[i]));
            }
            // (across, along, length, half width): along runs from -1 at the start to length + 1 at the end
            m.emit(Op::kMov, S::rdst(off, 0x1), e);
            if (end) m.emit(Op::kAdd, S::rdst(off, 0x2), S::rsrc(x, S::swz_rep(0)), one);
            else m.emit(Op::kMov, S::rdst(off, 0x2), S::neg(one));
            m.emit(Op::kMov, S::rdst(off, 0x4), S::rsrc(x, S::swz_rep(0)));
            m.emit(Op::kMov, S::rdst(off, 0x8), S::swizzled(c0, S::swz_rep(2)));
            m.emit(Op::kMov, S::odst(lv), S::rsrc(off));
            m.emit(Op::kEmit);
        }
    m.emit(Op::kEndPrim);
    m.emit(Op::kRet);
    return !m.failed();
}

bool line_aa_fs(const S::Module& in, S::Module& out, uint16_t* b) {
    using S::Op;
    out = S::Module{};
    if (in.stage != S::Stage::kFragment || !out.copy_header(in)) return false;
    for (const S::Io& io : in.inputs)
        if (io.sem == S::Sem::kGeneric && io.index == kLineVarying) return false;
    uint16_t bind = 0;
    for (const S::ConstBuf& cb : in.cbufs)
        if (cb.binding >= bind) bind = static_cast<uint16_t>(cb.binding + 1);
    *b = bind;
    out.cbuf(bind, kLineAaVec4s);
    const uint32_t lv = out.input(S::Sem::kGeneric, kLineVarying, S::Interp::kNoPerspective, 0xf);
    const uint32_t yes = out.imm_u(~0u, ~0u, ~0u, ~0u);
    // colour outputs go to temps, written out with the coverage applied before each return
    gpu::Vec<uint32_t> shadow;
    gpu::Vec<uint8_t> wmask;
    for (const S::Io& io : in.outputs)
        if (!shadow.push(io.sem == S::Sem::kColor ? out.temp() : S::kNoRel) || !wmask.push(0)) return false;
    const S::Src lvs = S::isrc(lv), c1 = S::csrc(bind, 1);
    const uint32_t cov = out.temp(), a = out.temp(), s = out.temp(), k = out.temp();
    const uint32_t kh = out.imm_f(0.5f, -0.5f, 0.0f, 1.0f), k15 = out.imm_u(15, 1, 0, 0);
    // across: [a - 0.5, a + 0.5] within [-hw, hw]
    out.emit(Op::kAdd, S::rdst(a, 0x3), rep(lvs, 0), S::msrc(kh));
    out.emit(Op::kMin, S::rdst(a, 0x1), S::rsrc(a, S::swz_rep(0)), rep(lvs, 3));
    out.emit(Op::kMax, S::rdst(a, 0x2), S::rsrc(a, S::swz_rep(1)), S::neg(rep(lvs, 3)));
    S::Inst& ca = out.emit(Op::kAdd, S::rdst(a, 0x4), S::rsrc(a, S::swz_rep(0)), S::neg(S::rsrc(a, S::swz_rep(1))));
    ca.dst.sat = true;
    // along: [lo, hi] = [s - 0.5, s + 0.5] within [0, length], the stipple bits of the at most two pattern
    // units it spans weighted by their share
    out.emit(Op::kAdd, S::rdst(s, 0x3), rep(lvs, 1), S::msrc(kh, S::swz(1, 0, 1, 0)));
    out.emit(Op::kMax, S::rdst(s, 0x1), S::rsrc(s, S::swz_rep(0)), S::msrc(kh, S::swz_rep(2)));
    out.emit(Op::kMin, S::rdst(s, 0x2), S::rsrc(s, S::swz_rep(1)), rep(lvs, 2));
    out.emit(Op::kMul, S::rdst(s, 0x4), S::rsrc(s, S::swz_rep(0)), S::swizzled(c1, S::swz_rep(2)));
    out.emit(Op::kFloor, S::rdst(s, 0x4), S::rsrc(s, S::swz_rep(2)));
    out.emit(Op::kF2I, S::rdst(k, 0x1), S::rsrc(s, S::swz_rep(2)));
    out.emit(Op::kMad, S::rdst(s, 0x8), S::rsrc(s, S::swz_rep(2)), S::swizzled(c1, S::swz_rep(0)), S::swizzled(c1, S::swz_rep(0)));
    out.emit(Op::kIAdd, S::rdst(k, 0x2), S::rsrc(k, S::swz_rep(0)), S::msrc(k15, S::swz_rep(1)));
    out.emit(Op::kAnd, S::rdst(k, 0x3), S::rsrc(k), S::msrc(k15, S::swz_rep(0)));
    out.emit(Op::kUShr, S::rdst(k, 0x3), S::swizzled(c1, S::swz_rep(1)), S::rsrc(k));
    out.emit(Op::kAnd, S::rdst(k, 0x3), S::rsrc(k), S::msrc(k15, S::swz_rep(1)));
    out.emit(Op::kU2F, S::rdst(k, 0x3), S::rsrc(k));
    out.emit(Op::kMin, S::rdst(s, 0x4), S::rsrc(s, S::swz_rep(1)), S::rsrc(s, S::swz_rep(3)));
    out.emit(Op::kAdd, S::rdst(s, 0x4), S::rsrc(s, S::swz_rep(2)), S::neg(S::rsrc(s, S::swz_rep(0))));
    out.emit(Op::kAdd, S::rdst(s, 0x8), S::rsrc(s, S::swz_rep(1)), S::neg(S::rsrc(s, S::swz_rep(3))));
    out.emit(Op::kMax, S::rdst(s, 0x8), S::rsrc(s, S::swz_rep(3)), S::msrc(kh, S::swz_rep(2)));
    out.emit(Op::kMul, S::rdst(s, 0x4), S::rsrc(k, S::swz_rep(0)), S::rsrc(s, S::swz_rep(2)));
    S::Inst& cs = out.emit(Op::kMad, S::rdst(s, 0x4), S::rsrc(k, S::swz_rep(1)), S::rsrc(s, S::swz_rep(3)), S::rsrc(s, S::swz_rep(2)));
    cs.dst.sat = true;
    out.emit(Op::kMul, S::rdst(cov, 0x1), S::rsrc(a, S::swz_rep(2)), S::rsrc(s, S::swz_rep(2)));
    for (const S::Inst& i : in.code) {
        if (i.dst.file == S::File::kOutput && i.dst.index < shadow.size() && shadow[i.dst.index] != S::kNoRel) {
            if (i.dst.rel != S::kNoRel) return false;
            wmask[i.dst.index] |= i.dst.mask;
        }
    }
    auto epilogue = [&] {
        for (uint32_t o = 0; o < shadow.size(); ++o) {
            if (shadow[o] == S::kNoRel || !wmask[o]) continue;
            if (wmask[o] & 7) out.emit(Op::kMov, S::odst(o, wmask[o] & 7), S::rsrc(shadow[o]));
            if (wmask[o] & 8) out.emit(Op::kMul, S::odst(o, 8), S::rsrc(shadow[o]), S::rsrc(cov, S::swz_rep(0)));
        }
    };
    int depth = 0;
    bool last_ret = false;
    for (const S::Inst& src : in.code) {
        S::Inst i = src;
        if (i.op == Op::kIf || i.op == Op::kLoop) ++depth;
        if (i.op == Op::kEndIf || i.op == Op::kEndLoop) --depth;
        if (i.op == Op::kRet) epilogue();
        last_ret = i.op == Op::kRet && depth == 0;
        if (i.dst.file == S::File::kOutput && i.dst.index < shadow.size() && shadow[i.dst.index] != S::kNoRel)
            i.dst.file = S::File::kTemp, i.dst.index = shadow[i.dst.index];
        for (S::Src& x : i.src)
            if (x.file == S::File::kInput && x.index < in.inputs.size() && in.inputs[x.index].sem == S::Sem::kFrontFace)
                x.file = S::File::kImm, x.index = yes, x.rel = S::kNoRel;
        out.code.push(i);
    }
    if (!last_ret) epilogue();
    return !out.failed();
}

} // namespace fb::nvt
