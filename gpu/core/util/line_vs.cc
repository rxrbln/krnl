// Smooth and stippled lines without a geometry stage: the vertex stage of segment instances, fragment variants
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/util/line_vs.h"
#include "core/util/prim_aa.h"

namespace gpu::core::util {

namespace S = gpu::shader;
using S::Op;

namespace {

constexpr float kWMin = 1e-30f;    // the software pipe's w clip plane
constexpr float kSnapMax = 131072.0f; // window coordinates are clamped there before snapping

uint32_t bits(float f) {
    uint32_t u;
    __builtin_memcpy(&u, &f, 4);
    return u;
}

S::Src rep(S::Src s, uint8_t c) { return S::swizzled(s, S::swz_rep(c)); }
S::Src rs(uint32_t t, uint8_t c) { return S::rsrc(t, S::swz_rep(c)); }

// One run of the user's code: inputs replaced by the sources of in_map, temps from tbase, outputs into the temps of out_tmp
bool inline_run(const S::Module& vs, S::Module& m, uint32_t tbase, const gpu::Vec<S::Src>& in_map, const gpu::Vec<uint32_t>& out_tmp) {
    size_t end = vs.code.size();
    while (end && vs.code[end - 1].op == Op::kRet) --end;
    // returns before the end leave a loop around the run; inside the user's loops they would leave those only
    bool wrap = false;
    int32_t loops = 0;
    for (size_t i = 0; i < end; ++i) {
        const Op op = vs.code[i].op;
        loops += op == Op::kLoop, loops -= op == Op::kEndLoop;
        if (op == Op::kRet && loops) return false;
        wrap |= op == Op::kRet;
        if (S::op_info(op).cls == S::OpClass::kMem || op == Op::kEmit || op == Op::kEndPrim) return false;
    }
    if (wrap) m.emit(Op::kLoop);
    for (size_t i = 0; i < end; ++i) {
        S::Inst t = vs.code[i];
        if (t.op == Op::kRet) {
            m.emit(Op::kBreak);
            continue;
        }
        if (t.dst.file == S::File::kOutput) {
            if (t.dst.rel != S::kNoRel || t.dst.index >= out_tmp.size()) return false;
            t.dst.file = S::File::kTemp, t.dst.index = out_tmp[t.dst.index];
        } else if (t.dst.file == S::File::kTemp) {
            t.dst.index += tbase;
            if (t.dst.rel != S::kNoRel) t.dst.rel += tbase;
        }
        for (S::Src& s : t.src) {
            if (s.file == S::File::kInput) {
                if (s.rel != S::kNoRel || s.index >= in_map.size()) return false;
                const S::Src& r = in_map[s.index];
                uint8_t sw = 0;
                for (uint8_t c = 0; c < 4; ++c) sw |= static_cast<uint8_t>(S::swz_comp(r.swizzle, S::swz_comp(s.swizzle, c)) << 2 * c);
                s.file = r.file, s.buf = r.buf, s.index = r.index, s.swizzle = sw;
                continue;
            } else if (s.file == S::File::kOutput) {
                return false;
            } else if (s.file == S::File::kTemp) {
                s.index += tbase;
            }
            if (s.file != S::File::kNone && s.file != S::File::kInput && s.rel != S::kNoRel) s.rel += tbase;
        }
        if (!m.code.push(t)) return false;
    }
    if (wrap) m.emit(Op::kBreak), m.emit(Op::kEndLoop);
    return true;
}

// dst = sign(v) floor(|v| + 1/2), the software pipe's iround
void round_away(S::Module& m, uint32_t dst, uint32_t v, uint32_t tmp, S::Src half) {
    m.emit(Op::kAdd, S::rdst(dst), S::abs(S::rsrc(v)), half);
    m.emit(Op::kFloor, S::rdst(dst), S::rsrc(dst));
    m.emit(Op::kSlt, S::rdst(tmp), S::rsrc(v), S::msrc(m.imm_f(0.0f, 0.0f, 0.0f, 0.0f)));
    m.emit(Op::kSel, S::rdst(dst), S::rsrc(tmp), S::neg(S::rsrc(dst)), S::rsrc(dst));
}

// dst.c = the half float in the low 16 bits of h.c as a float: zero and subnormals by U2F, normals rebiased,
// infinities and NaNs with all exponent bits
void half_float(S::Module& m, uint32_t dst, uint8_t c, uint32_t h, uint32_t t) {
    const uint8_t mk = static_cast<uint8_t>(1u << c);
    const uint32_t k = m.imm_u(0x7fff, 0x8000, 0x38000000, 0x7f800000), k2 = m.imm_u(13, 16, 0x400, 0x7c00);
    const S::Src hc = rs(h, c);
    m.emit(Op::kAnd, S::rdst(t, 0x1), hc, S::msrc(k, S::swz_rep(0)));                 // t.x magnitude
    m.emit(Op::kAnd, S::rdst(t, 0x2), hc, S::msrc(k, S::swz_rep(1)));
    m.emit(Op::kShl, S::rdst(t, 0x2), rs(t, 1), S::msrc(k2, S::swz_rep(1)));          // t.y sign
    m.emit(Op::kShl, S::rdst(t, 0x4), rs(t, 0), S::msrc(k2, S::swz_rep(0)));
    m.emit(Op::kOr, S::rdst(t, 0x8), rs(t, 2), S::msrc(k, S::swz_rep(3)));            // t.w infinity or NaN
    m.emit(Op::kIAdd, S::rdst(t, 0x4), rs(t, 2), S::msrc(k, S::swz_rep(2)));          // t.z normal
    m.emit(Op::kUGe, S::rdst(dst, mk), rs(t, 0), S::msrc(k2, S::swz_rep(3)));
    m.emit(Op::kSel, S::rdst(t, 0x4), rs(dst, c), rs(t, 3), rs(t, 2));
    m.emit(Op::kU2F, S::rdst(t, 0x8), rs(t, 0));
    m.emit(Op::kMul, S::rdst(t, 0x8), rs(t, 3), S::msrc(m.imm_f(0x1p-24f, 0.0f, 0.0f, 0.0f), S::swz_rep(0)));
    m.emit(Op::kULt, S::rdst(dst, mk), rs(t, 0), S::msrc(k2, S::swz_rep(2)));
    m.emit(Op::kSel, S::rdst(t, 0x4), rs(dst, c), rs(t, 3), rs(t, 2));
    m.emit(Op::kOr, S::rdst(dst, mk), rs(t, 2), rs(t, 1));
}

// dst = the attribute of format f at the vertex in vtx (integer, at most c.z) from storage buffer unit, at byte
// offset c.x + vertex * stride c.y, (0, 0, 0, 1) filling up
bool pull_attr(S::Module& m, abi::PipeFmt f, uint8_t unit, S::Src vtx, S::Src c, uint32_t dst) {
    const pipe::FmtInfo& fi = pipe::fmt_info(f);
    const uint32_t sz = fi.bytes / fi.comps;
    const bool ints = fi.kind == pipe::kUint || fi.kind == pipe::kSint;
    const uint32_t a = m.temp(), raw = m.temp(), u = m.temp(), t = m.temp();
    m.emit(Op::kUMin, S::rdst(a, 0x1), vtx, S::swizzled(c, S::swz_rep(2)));
    m.emit(Op::kIMul, S::rdst(a, 0x1), rs(a, 0), S::swizzled(c, S::swz_rep(1)));
    m.emit(Op::kIAdd, S::rdst(a, 0x1), rs(a, 0), S::swizzled(c, S::swz_rep(0)));
    m.emit(Op::kLdG, S::rdst(raw, static_cast<uint8_t>((1u << (fi.bytes + 3) / 4) - 1)), rs(a, 0)).unit = unit;
    m.emit(Op::kMov, S::rdst(dst), S::msrc(ints ? m.imm_u(0, 0, 0, 1) : m.imm_f(0.0f, 0.0f, 0.0f, 1.0f)));
    const uint32_t ks = m.imm_u(32 - 8 * sz, sz == 1 ? 0xff : 0xffff, 0, 0);
    const float inv = sz == 1 ? 1.0f / 255.0f : 1.0f / 65535.0f, sinv = sz == 1 ? 1.0f / 127.0f : 1.0f / 32767.0f;
    const uint32_t kf = m.imm_f(inv, sinv, -1.0f, 0.0f);
    for (uint32_t c = 0; c < fi.comps; ++c) {
        const uint8_t dc = static_cast<uint8_t>(fi.bgra && c != 1 && c != 3 ? 2 - c : c), mk = static_cast<uint8_t>(1u << dc);
        const uint32_t byte = c * sz;
        // u.c = the component's bits, sign extended for snorm, sint and sscaled
        if (sz == 4) {
            m.emit(Op::kMov, S::rdst(u, mk), rs(raw, static_cast<uint8_t>(byte / 4)));
        } else {
            m.emit(Op::kUShr, S::rdst(u, mk), rs(raw, static_cast<uint8_t>(byte / 4)), S::msrc(m.imm_u(byte % 4 * 8, 0, 0, 0), S::swz_rep(0)));
            if (fi.kind == pipe::kSnorm || fi.kind == pipe::kSint || fi.kind == pipe::kSscaled) {
                m.emit(Op::kShl, S::rdst(u, mk), rs(u, dc), S::msrc(ks, S::swz_rep(0)));
                m.emit(Op::kIShr, S::rdst(u, mk), rs(u, dc), S::msrc(ks, S::swz_rep(0)));
            } else {
                m.emit(Op::kAnd, S::rdst(u, mk), rs(u, dc), S::msrc(ks, S::swz_rep(1)));
            }
        }
        switch (fi.kind) {
        case pipe::kUnorm:
            if (sz == 4) return false;
            m.emit(Op::kU2F, S::rdst(dst, mk), rs(u, dc));
            m.emit(Op::kMul, S::rdst(dst, mk), rs(dst, dc), S::msrc(kf, S::swz_rep(0)));
            break;
        case pipe::kSnorm:
            if (sz == 4) return false;
            m.emit(Op::kI2F, S::rdst(dst, mk), rs(u, dc));
            m.emit(Op::kMul, S::rdst(dst, mk), rs(dst, dc), S::msrc(kf, S::swz_rep(1)));
            m.emit(Op::kMax, S::rdst(dst, mk), rs(dst, dc), S::msrc(kf, S::swz_rep(2)));
            break;
        case pipe::kUint:
        case pipe::kSint: m.emit(Op::kMov, S::rdst(dst, mk), rs(u, dc)); break;
        case pipe::kUscaled: m.emit(Op::kU2F, S::rdst(dst, mk), rs(u, dc)); break;
        case pipe::kSscaled: m.emit(Op::kI2F, S::rdst(dst, mk), rs(u, dc)); break;
        case pipe::kFloat:
            if (sz == 4) m.emit(Op::kMov, S::rdst(dst, mk), rs(u, dc));
            else if (sz == 2) half_float(m, dst, dc, u, t);
            else return false;
            break;
        default: return false;
        }
    }
    return true;
}

struct Clip {
    uint32_t da, db, t, c, x, lo, hi, rj, q0, q1, w, r, kg;
};

Clip clip_temps(S::Module& m) {
    Clip k;
    k.da = m.temp(), k.db = m.temp(), k.t = m.temp(), k.c = m.temp(), k.x = m.temp(), k.lo = m.temp(), k.hi = m.temp();
    k.rj = m.temp(), k.q0 = m.temp(), k.q1 = m.temp(), k.w = m.temp(), k.r = m.temp(), k.kg = 0;
    return k;
}

// dst = a + (b - a) t.at of each value at a clipped end (moved.z), else the end
void lerp_at(S::Module& m, uint32_t x, uint32_t t, uint32_t dst, S::Src a, S::Src b, uint32_t at, uint32_t moved, uint8_t mask) {
    m.emit(Op::kAdd, S::rdst(x, mask), b, S::neg(a));
    m.emit(Op::kMul, S::rdst(x, mask), S::rsrc(x), rs(t, static_cast<uint8_t>(at)));
    m.emit(Op::kAdd, S::rdst(x, mask), S::rsrc(x), a);
    m.emit(Op::kSel, S::rdst(dst, mask), rs(moved, 2), S::rsrc(x), at ? b : a);
}

// Segment pa-pb clipped in the temps of k as GL clips lines: rj.x > 0 rejects, t.xy the parameters of the clipped
// ends, lo.z / hi.z whether they moved, q0 / q1 their clip positions, w their window positions on the grid (start
// .xy, end .zw); c0 the viewport vec4 of line_vs_params()
void clip_segment(S::Module& m, Clip& k, S::Src pa, S::Src pb, S::Src c0, bool zclip, bool halfz, uint32_t subpixel_bits) {
    const uint32_t k01 = m.imm_f(0.0f, 1.0f, 0.5f, -1.0f), ksg = m.imm_f(1.0f, -1.0f, 1.0f, -1.0f);
    const S::Src zero = S::msrc(k01, S::swz_rep(0)), one = S::msrc(k01, S::swz_rep(1)), half = S::msrc(k01, S::swz_rep(2));
    const uint32_t da = k.da, db = k.db, t = k.t, c = k.c, x = k.x, lo = k.lo, hi = k.hi, rj = k.rj;
    const uint32_t q0 = k.q0, q1 = k.q1, w = k.w, r = k.r;
    uint32_t& kg = k.kg;
    // Plane distances of both ends, (x + w, w - x, y + w, w - y), then (near, far, w - min, w - min); a segment
    // outside one plane is rejected, else clipped to [lo, hi] along it (the software pipe's line_prim)
    for (uint32_t g = 0; g < 2; ++g) {
        for (uint32_t e = 0; e < 2; ++e) {
            const S::Src p = e ? pb : pa;
            const uint32_t d = e ? db : da;
            if (!g) {
                m.emit(Op::kMad, S::rdst(d), S::swizzled(p, S::swz(0, 0, 1, 1)), S::msrc(ksg), rep(p, 3));
                continue;
            }
            if (zclip && halfz) m.emit(Op::kMov, S::rdst(d, 0x1), rep(p, 2));
            else if (zclip) m.emit(Op::kAdd, S::rdst(d, 0x1), rep(p, 2), rep(p, 3));
            if (zclip) m.emit(Op::kAdd, S::rdst(d, 0x2), rep(p, 3), S::neg(rep(p, 2)));
            else m.emit(Op::kMov, S::rdst(d, 0x3), one);
            m.emit(Op::kAdd, S::rdst(d, 0xc), rep(p, 3), S::msrc(m.imm_f(-kWMin, -kWMin, -kWMin, -kWMin)));
        }
        m.emit(Op::kMax, S::rdst(x), S::rsrc(da), S::rsrc(db));
        m.emit(Op::kSlt, S::rdst(x), S::rsrc(x), zero);
        m.emit(Op::kSel, S::rdst(x), S::rsrc(x), one, zero);
        if (g) m.emit(Op::kMax, S::rdst(rj), S::rsrc(rj), S::rsrc(x));
        else m.emit(Op::kMov, S::rdst(rj), S::rsrc(x));
        m.emit(Op::kAdd, S::rdst(c), S::rsrc(da), S::neg(S::rsrc(db)));
        m.emit(Op::kDiv, S::rdst(c), S::rsrc(da), S::rsrc(c));
        m.emit(Op::kSlt, S::rdst(x), S::rsrc(da), zero);
        m.emit(Op::kSel, S::rdst(x), S::rsrc(x), S::rsrc(c), zero);
        if (g) m.emit(Op::kMax, S::rdst(lo), S::rsrc(lo), S::rsrc(x));
        else m.emit(Op::kMov, S::rdst(lo), S::rsrc(x));
        m.emit(Op::kSlt, S::rdst(x), S::rsrc(db), zero);
        m.emit(Op::kSel, S::rdst(x), S::rsrc(x), S::rsrc(c), one);
        if (g) m.emit(Op::kMin, S::rdst(hi), S::rsrc(hi), S::rsrc(x));
        else m.emit(Op::kMov, S::rdst(hi), S::rsrc(x));
    }
    // t.x = start parameter, t.y = end parameter; rj.x > 0 rejects
    m.emit(Op::kMax, S::rdst(lo, 0x3), S::rsrc(lo), S::rsrc(lo, S::swz(2, 3, 2, 3)));
    m.emit(Op::kMax, S::rdst(t, 0x1), rs(lo, 0), rs(lo, 1));
    m.emit(Op::kMin, S::rdst(hi, 0x3), S::rsrc(hi), S::rsrc(hi, S::swz(2, 3, 2, 3)));
    m.emit(Op::kMin, S::rdst(t, 0x2), rs(hi, 0), rs(hi, 1));
    m.emit(Op::kMax, S::rdst(rj, 0x3), S::rsrc(rj), S::rsrc(rj, S::swz(2, 3, 2, 3)));
    m.emit(Op::kMax, S::rdst(rj, 0x1), rs(rj, 0), rs(rj, 1));
    m.emit(Op::kSlt, S::rdst(x, 0x1), rs(t, 0), rs(t, 1));
    m.emit(Op::kSel, S::rdst(x, 0x1), rs(x, 0), zero, one);
    m.emit(Op::kMax, S::rdst(rj, 0x1), rs(rj, 0), rs(x, 0));
    // clipped: lo.zw / hi.zw say whether the start / end moved
    m.emit(Op::kSlt, S::rdst(lo, 0x4), zero, rs(t, 0));
    m.emit(Op::kSlt, S::rdst(hi, 0x4), rs(t, 1), one);
    lerp_at(m, x, t, q0, pa, pb, 0, lo, 0xf);
    lerp_at(m, x, t, q1, pa, pb, 1, hi, 0xf);
    // window positions (o + c (1 / w) s) w.xy start, w.zw end, clamped and on the grid; 1 / w divided, as reciprocals
    // may be approximate, and window positions on a tie of the grid snap either way
    m.emit(Op::kDiv, S::rdst(x, 0x1), one, rs(q0, 3));
    m.emit(Op::kDiv, S::rdst(x, 0x2), one, rs(q1, 3));
    m.emit(Op::kMul, S::rdst(w, 0x3), S::rsrc(q0), rs(x, 0));
    m.emit(Op::kMul, S::rdst(w, 0xc), S::rsrc(q1, S::swz(0, 1, 0, 1)), rs(x, 1));
    m.emit(Op::kMul, S::rdst(w), S::rsrc(w), S::swizzled(c0, S::swz(0, 1, 0, 1)));
    m.emit(Op::kAdd, S::rdst(w), S::rsrc(w), S::swizzled(c0, S::swz(2, 3, 2, 3)));
    const uint32_t kc = m.imm_f(kSnapMax, -kSnapMax, 0.0f, 0.0f);
    m.emit(Op::kMin, S::rdst(w), S::rsrc(w), S::msrc(kc, S::swz_rep(0)));
    m.emit(Op::kMax, S::rdst(w), S::rsrc(w), S::msrc(kc, S::swz_rep(1)));
    const float grid = static_cast<float>(1u << (subpixel_bits >= 1 && subpixel_bits <= 7 ? subpixel_bits : 8));
    kg = m.imm_f(grid, 1.0f / grid, 0.0f, 0.0f);
    m.emit(Op::kMul, S::rdst(x), S::rsrc(w), S::msrc(kg, S::swz_rep(0)));
    round_away(m, w, x, r, half);
    m.emit(Op::kMul, S::rdst(w), S::rsrc(w), S::msrc(kg, S::swz_rep(1)));
}

// Quad corner e (e.x end, e.y side, booleans) of the segment clipped in k: q.x its t along the clipped segment,
// q.y its 1 / w, q.z its clip parameter, q.w its w; returns the temp of its clip position. No length rejects (rj).
// c0, c1: the vec4s of line_vs_params()
uint32_t quad_corner(S::Module& m, const Clip& cl, uint32_t e, uint32_t k, S::Src c0, S::Src c1, bool zclip, bool halfz, bool zclamped) {
    const uint32_t x = cl.x, rj = cl.rj, w = cl.w, r = cl.r, kg = cl.kg, q0 = cl.q0, q1 = cl.q1;
    const uint32_t k01 = m.imm_f(0.0f, 1.0f, 0.5f, -1.0f);
    const S::Src zero = S::msrc(k01, S::swz_rep(0)), one = S::msrc(k01, S::swz_rep(1)), half = S::msrc(k01, S::swz_rep(2));
    const S::Src end = rs(e, 0);
    // u = unit direction, n = normal times (half width + 1); no length rejects
    const uint32_t d = m.temp(), n = m.temp(), p = m.temp();
    m.emit(Op::kAdd, S::rdst(d, 0x3), S::rsrc(w, S::swz(2, 3, 2, 3)), S::neg(S::rsrc(w)));
    m.emit(Op::kDp2, S::rdst(d, 0x4), S::rsrc(d), S::rsrc(d));
    m.emit(Op::kSeq, S::rdst(x, 0x1), rs(d, 2), zero);
    m.emit(Op::kSel, S::rdst(x, 0x1), rs(x, 0), one, zero);
    m.emit(Op::kMax, S::rdst(rj, 0x1), rs(rj, 0), rs(x, 0));
    m.emit(Op::kSqrt, S::rdst(d, 0x4), rs(d, 2));
    m.emit(Op::kDiv, S::rdst(d, 0x3), S::rsrc(d), rs(d, 2));
    m.emit(Op::kAdd, S::rdst(x, 0x1), S::swizzled(c1, S::swz_rep(2)), one);
    m.emit(Op::kMul, S::rdst(n, 0x3), S::rsrc(d, S::swz(1, 0, 1, 0)), rs(x, 0));
    m.emit(Op::kMov, S::rdst(n, 0x1), S::neg(rs(n, 0)));
    // 1 / w (iw.x start, iw.y end) and normalized z (iw.z start, iw.w end) of the clipped ends
    const uint32_t iw = m.temp();
    m.emit(Op::kDiv, S::rdst(iw, 0x1), one, rs(q0, 3));
    m.emit(Op::kDiv, S::rdst(iw, 0x2), one, rs(q1, 3));
    m.emit(Op::kMul, S::rdst(iw, 0x4), rs(q0, 2), rs(iw, 0));
    m.emit(Op::kMul, S::rdst(iw, 0x8), rs(q1, 2), rs(iw, 1));
    // window corner: end + u or start - u, then -n (right) or +n (left), on the grid; not past an end where 1 / w
    // falls below 1/64 of the end's (w > 0 clip) or, with clipped quads, the depth leaves the clip range
    const bool zcut = zclip && !zclamped;
    const uint32_t zt = m.temp(), kh = m.imm_f(1.0f / 64.0f, halfz ? 0.0f : -1.0f, 1.0f, 0.0f);
    m.emit(Op::kSel, S::rdst(x, 0x3), end, S::rsrc(d), S::neg(S::rsrc(d)));
    m.emit(Op::kDiv, S::rdst(zt, 0x1), one, rs(d, 2));
    m.emit(Op::kAdd, S::rdst(zt, 0x2), rs(zt, 0), one);
    m.emit(Op::kSel, S::rdst(zt, 0x1), end, rs(zt, 1), S::neg(rs(zt, 0)));
    m.emit(Op::kAdd, S::rdst(zt, 0x2), rs(iw, 1), S::neg(rs(iw, 0)));
    m.emit(Op::kMad, S::rdst(zt, 0x2), rs(zt, 0), rs(zt, 1), rs(iw, 0));
    m.emit(Op::kSel, S::rdst(zt, 0x4), end, rs(iw, 1), rs(iw, 0));
    m.emit(Op::kMul, S::rdst(zt, 0x4), rs(zt, 2), S::msrc(kh, S::swz_rep(0)));
    m.emit(Op::kSlt, S::rdst(zt, 0x8), rs(zt, 1), rs(zt, 2));
    if (zcut) {
        m.emit(Op::kAdd, S::rdst(zt, 0x2), rs(iw, 3), S::neg(rs(iw, 2)));
        m.emit(Op::kMad, S::rdst(zt, 0x1), rs(zt, 0), rs(zt, 1), rs(iw, 2));
        m.emit(Op::kSlt, S::rdst(zt, 0x2), rs(zt, 0), S::msrc(kh, S::swz_rep(1)));
        m.emit(Op::kSlt, S::rdst(zt, 0x4), S::msrc(kh, S::swz_rep(2)), rs(zt, 0));
        // or by selects: booleans only as conditions on cores without integers
        m.emit(Op::kSel, S::rdst(zt, 0x8), rs(zt, 3), one, zero);
        m.emit(Op::kSel, S::rdst(zt, 0x8), rs(zt, 1), one, rs(zt, 3));
        m.emit(Op::kSel, S::rdst(zt, 0x8), rs(zt, 2), one, rs(zt, 3));
    }
    m.emit(Op::kSel, S::rdst(x, 0x3), rs(zt, 3), zero, S::rsrc(x));
    m.emit(Op::kSel, S::rdst(p, 0x3), end, S::rsrc(w, S::swz(2, 3, 2, 3)), S::rsrc(w));
    m.emit(Op::kAdd, S::rdst(p, 0x3), S::rsrc(p), S::rsrc(x));
    m.emit(Op::kSel, S::rdst(x, 0x3), rs(e, 1), S::rsrc(n), S::neg(S::rsrc(n)));
    m.emit(Op::kAdd, S::rdst(p, 0x3), S::rsrc(p), S::rsrc(x));
    m.emit(Op::kMul, S::rdst(x), S::rsrc(p, S::swz(0, 1, 0, 1)), S::msrc(kg, S::swz_rep(0)));
    round_away(m, p, x, r, half);
    m.emit(Op::kMul, S::rdst(p, 0x3), S::rsrc(p), S::msrc(kg, S::swz_rep(1)));
    // the corner's t = (p - start).u / length (GL 4.6 equation 14.5); 1 / w and window z are linear in t, the
    // values at the clip parameter t (1 / w end) / (1 / w corner)
    m.emit(Op::kAdd, S::rdst(x, 0x3), S::rsrc(p), S::neg(S::rsrc(w)));
    m.emit(Op::kDp2, S::rdst(k, 0x1), S::rsrc(x), S::rsrc(d));
    m.emit(Op::kDiv, S::rdst(k, 0x1), rs(k, 0), rs(d, 2));
    m.emit(Op::kAdd, S::rdst(x, 0x1), rs(iw, 1), S::neg(rs(iw, 0)));
    m.emit(Op::kMad, S::rdst(k, 0x2), rs(k, 0), rs(x, 0), rs(iw, 0));
    m.emit(Op::kMul, S::rdst(x, 0x1), rs(k, 0), rs(iw, 1));
    m.emit(Op::kDiv, S::rdst(k, 0x4), rs(x, 0), rs(k, 1));
    m.emit(Op::kDiv, S::rdst(k, 0x8), one, rs(k, 1));
    m.emit(Op::kAdd, S::rdst(x, 0x1), rs(iw, 3), S::neg(rs(iw, 2)));
    m.emit(Op::kMad, S::rdst(iw, 0x4), rs(k, 0), rs(x, 0), rs(iw, 2));
    // the grid may leave such a corner just past the plane
    if (zcut) {
        m.emit(Op::kMax, S::rdst(iw, 0x4), rs(iw, 2), S::msrc(kh, S::swz_rep(1)));
        m.emit(Op::kMin, S::rdst(iw, 0x4), rs(iw, 2), S::msrc(kh, S::swz_rep(2)));
    }
    // clip position of the corner at its own z and w
    m.emit(Op::kAdd, S::rdst(p, 0x3), S::rsrc(p), S::neg(S::swizzled(c0, S::swz(2, 3, 2, 3))));
    m.emit(Op::kMul, S::rdst(p, 0x3), S::rsrc(p), c1);
    m.emit(Op::kMul, S::rdst(p, 0x3), S::rsrc(p), rs(k, 3));
    m.emit(Op::kMul, S::rdst(p, 0x4), rs(iw, 2), rs(k, 3));
    m.emit(Op::kMov, S::rdst(p, 0x8), rs(k, 3));
    return p;
}

// cnt.c += the stipple counter's steps over the clipped segment w (start .xy, end .zw): with quad its length (the
// software pipe's smooth lines), else its major axis pixels (geom_rules line_span); a and p are scratch
void seg_count(S::Module& m, uint32_t w, bool quad, uint32_t a, uint32_t p, uint32_t cnt, uint8_t c) {
    const S::Src cs = rs(cnt, c);
    const S::Dst cd = S::rdst(cnt, static_cast<uint8_t>(1u << c));
    m.emit(Op::kAdd, S::rdst(a, 0x3), S::rsrc(w, S::swz(2, 3, 2, 3)), S::neg(S::rsrc(w)));
    if (quad) {
        m.emit(Op::kDp2, S::rdst(a, 0x1), S::rsrc(a), S::rsrc(a));
        m.emit(Op::kSqrt, S::rdst(a, 0x2), rs(a, 0));
        m.emit(Op::kAdd, cd, cs, rs(a, 1));
        return;
    }
    m.emit(Op::kSlt, S::rdst(a, 0x4), S::abs(rs(a, 0)), S::abs(rs(a, 1)));
    m.emit(Op::kSel, S::rdst(p, 0x3), rs(a, 2), S::rsrc(w, S::swz(1, 3, 1, 3)), S::rsrc(w, S::swz(0, 2, 0, 2)));
    m.emit(Op::kSlt, S::rdst(a, 0x1), rs(p, 0), rs(p, 1));
    m.emit(Op::kAdd, S::rdst(p, 0x3), S::rsrc(p), S::msrc(m.imm_f(-0.5f, -0.5f, -0.5f, -0.5f)));
    m.emit(Op::kCeil, S::rdst(p, 0xc), S::rsrc(p, S::swz(0, 1, 0, 1)));
    m.emit(Op::kFloor, S::rdst(p, 0x3), S::rsrc(p));
    m.emit(Op::kAdd, S::rdst(a, 0x2), rs(p, 3), S::neg(rs(p, 2)));
    m.emit(Op::kAdd, S::rdst(a, 0x4), rs(p, 0), S::neg(rs(p, 1)));
    m.emit(Op::kSel, S::rdst(a, 0x2), rs(a, 0), rs(a, 1), rs(a, 2));
    m.emit(Op::kAdd, cd, cs, rs(a, 1));
}

// dst = the value of a / b at the quad corner of q (quad_corner), perspective-correct unless noperspective
void quad_value(S::Module& m, const Clip& cl, uint32_t q, S::Dst dst, S::Src a, S::Src b, bool noperspective) {
    const uint8_t mask = dst.mask;
    lerp_at(m, cl.x, cl.t, cl.r, a, b, 0, cl.lo, mask);
    lerp_at(m, cl.x, cl.t, cl.c, a, b, 1, cl.hi, mask);
    m.emit(Op::kAdd, S::rdst(cl.x, mask), S::rsrc(cl.c), S::neg(S::rsrc(cl.r)));
    m.emit(Op::kMad, dst, S::rsrc(cl.x), rs(q, noperspective ? 0 : 2), S::rsrc(cl.r));
}


// kLineCountVarying of a segment: back from its start to the strip's first vertex (the draw's first position or the
// vertex after a restart index), each earlier vertex run through the user's code at temps T3, the counter steps of
// its segments summed (seg_count); O(n^2) runs for a strip of n vertices
bool strip_count(const S::Module& vs, const LineVs& o, S::Module& m, uint32_t T3, uint32_t ps, const gpu::Vec<S::Src>& amap, S::Src pa,
                 S::Src c0) {
    const LinePull& pl = o.pull;
    const S::Src c2 = S::csrc(o.binding, kLineVsVec4s);
    const uint32_t out = m.output(S::Sem::kGeneric, kLineCountVarying, 0x1);
    const uint32_t sc = m.temp(), nx = m.temp(), vk = m.temp(), a = m.temp(), p = m.temp();
    Clip cl = clip_temps(m);
    gpu::Vec<S::Src> map;
    gpu::Vec<uint32_t> outs;
    uint32_t pos = 0;
    for (uint32_t i = 0; i < vs.outputs.size(); ++i) {
        if (vs.outputs[i].sem == S::Sem::kPosition) pos = i;
        if (!outs.push(m.temp())) return false;
    }
    // the pulled attributes of each location into a temp of its own
    uint32_t at[pipe::kMaxAttribs];
    for (uint32_t l = 0; l < pipe::kMaxAttribs; ++l) at[l] = pl.attribs >> l & 1 ? m.temp() : S::kNoRel;
    for (uint32_t i = 0; i < vs.inputs.size(); ++i) {
        const S::Io& io = vs.inputs[i];
        S::Src s = amap[i];
        if (io.sem == S::Sem::kVertexId) s = rs(vk, 0);
        else if (io.sem == S::Sem::kGeneric && io.index < pipe::kMaxAttribs && at[io.index] != S::kNoRel) s = S::rsrc(at[io.index]);
        if (!map.push(s)) return false;
    }
    const uint32_t k = m.imm_f(0.0f, 0.5f, 0.0f, 0.0f);
    m.emit(Op::kMov, S::rdst(sc, 0x1), S::msrc(k, S::swz_rep(0)));
    m.emit(Op::kMov, S::rdst(sc, 0x2), rs(ps, 0));
    m.emit(Op::kMov, S::rdst(nx), pa);
    m.emit(Op::kLoop);
    m.emit(Op::kIAdd, S::rdst(sc, 0x2), rs(sc, 1), S::msrc(m.imm_u(~0u, ~0u, ~0u, ~0u), S::swz_rep(0)));
    m.emit(Op::kILt, S::rdst(a, 0x1), rs(sc, 1), S::swizzled(c2, S::swz_rep(3)));
    m.emit(Op::kIf, {}, rs(a, 0));
    m.emit(Op::kBreak);
    m.emit(Op::kEndIf);
    if (pl.index_bytes) {
        const uint32_t ki = m.imm_u(pl.index_bytes == 4 ? 2 : pl.index_bytes - 1, ~3u, 3, pl.index_bytes == 1 ? 0xff : 0xffff);
        m.emit(Op::kShl, S::rdst(a, 0x1), rs(sc, 1), S::msrc(ki, S::swz_rep(0)));
        m.emit(Op::kIAdd, S::rdst(a, 0x1), rs(a, 0), S::swizzled(c2, S::swz_rep(0)));
        if (pl.index_bytes != 4) {
            m.emit(Op::kAnd, S::rdst(a, 0x2), rs(a, 0), S::msrc(ki, S::swz_rep(2)));
            m.emit(Op::kShl, S::rdst(a, 0x2), rs(a, 1), S::msrc(m.imm_u(3, 3, 3, 3), S::swz_rep(0)));
            m.emit(Op::kAnd, S::rdst(a, 0x1), rs(a, 0), S::msrc(ki, S::swz_rep(1)));
        }
        m.emit(Op::kLdG, S::rdst(vk, 0x1), rs(a, 0)).unit = pl.index_unit;
        if (pl.index_bytes != 4) {
            m.emit(Op::kUShr, S::rdst(vk, 0x1), rs(vk, 0), rs(a, 1));
            m.emit(Op::kAnd, S::rdst(vk, 0x1), rs(vk, 0), S::msrc(ki, S::swz_rep(3)));
        }
        if (pl.restart) {
            m.emit(Op::kIEq, S::rdst(a, 0x1), rs(vk, 0), S::swizzled(c2, S::swz_rep(2)));
            m.emit(Op::kIf, {}, rs(a, 0));
            m.emit(Op::kBreak);
            m.emit(Op::kEndIf);
        }
        m.emit(Op::kIAdd, S::rdst(vk, 0x1), rs(vk, 0), S::swizzled(c2, S::swz_rep(1)));
    } else {
        m.emit(Op::kMov, S::rdst(vk, 0x1), rs(sc, 1));
    }
    uint32_t j = 0;
    for (uint32_t l = 0; l < pipe::kMaxAttribs; ++l)
        if (at[l] != S::kNoRel && !pull_attr(m, pl.fmt[l], pl.unit[l], rs(vk, 0), S::csrc(o.binding, kLineVsVec4s + 1 + j++), at[l]))
            return false;
    if (!inline_run(vs, m, T3, map, outs)) return false;
    clip_segment(m, cl, S::rsrc(outs[pos]), S::rsrc(nx), c0, o.zclip, o.halfz, o.subpixel_bits);
    m.emit(Op::kSlt, S::rdst(a, 0x1), rs(cl.rj, 0), S::msrc(k, S::swz_rep(1)));
    m.emit(Op::kIf, {}, rs(a, 0));
    seg_count(m, cl.w, o.quad, a, p, sc, 0);
    m.emit(Op::kEndIf);
    m.emit(Op::kMov, S::rdst(nx), S::rsrc(outs[pos]));
    m.emit(Op::kEndLoop);
    m.emit(Op::kMov, S::odst(out, 0x1), rs(sc, 0));
    return !m.failed();
}

} // namespace

bool line_pull_format(abi::PipeFmt f) {
    if (!pipe::fmt_is_vertex(f) || f == abi::PipeFmt::kR10G10B10A2Unorm || f == abi::PipeFmt::kR11G11B10Float) return false;
    const pipe::FmtInfo& fi = pipe::fmt_info(f);
    if (!fi.comps || fi.bytes % fi.comps) return false;
    const uint32_t sz = fi.bytes / fi.comps;
    return sz == 1 || sz == 2 || sz == 4;
}

uint32_t line_vs_vec4s(const LineVs& o) {
    if (!o.pull.index_bytes && !o.pull.attribs) return kLineVsVec4s;
    return kLineVsVec4s + 1 + static_cast<uint32_t>(__builtin_popcount(o.pull.attribs));
}

void line_vs_params(const pipe::Viewport& vp, float width, uint32_t* w, uint32_t instance) {
    const float sx = vp.w * 0.5f, sy = vp.h * 0.5f;
    w[0] = bits(sx), w[1] = bits(sy), w[2] = bits(vp.x + sx), w[3] = bits(vp.y + sy);
    w[4] = bits(1.0f / sx), w[5] = bits(1.0f / sy), w[6] = bits((width < 1.0f ? 1.0f : width) * 0.5f), w[7] = instance;
}

bool line_vs(const S::Module& vs, const LineVs& o, S::Module& m) {
    m = S::Module{};
    if (vs.stage != S::Stage::kVertex || !m.copy_header(vs)) return false;
    for (const S::Io& io : vs.inputs)
        if (io.sem == S::Sem::kGeneric ? io.index >= kLineVidLoc : io.sem != S::Sem::kVertexId && io.sem != S::Sem::kInstanceId)
            return false;
    for (const S::ConstBuf& cb : vs.cbufs)
        if (cb.binding == o.binding) return false;
    const LinePull& pl = o.pull;
    const bool pull = pl.index_bytes || pl.attribs;
    if ((pl.index_bytes && pl.index_bytes != 1 && pl.index_bytes != 2 && pl.index_bytes != 4) || (pl.attribs >> pipe::kMaxAttribs))
        return false;
    for (uint32_t l = 0; l < pipe::kMaxAttribs; ++l)
        if ((pl.attribs >> l & 1) && !line_pull_format(pl.fmt[l])) return false;
    uint32_t pos = S::kNoRel;
    for (uint32_t i = 0; i < vs.outputs.size(); ++i) {
        const S::Sem s = vs.outputs[i].sem;
        if (s == S::Sem::kLayer || s == S::Sem::kViewport || s == S::Sem::kClipDist || s == S::Sem::kCullDist) return false;
        if (s == S::Sem::kGeneric && vs.outputs[i].index == kLineSegVarying) return false;
        if (s == S::Sem::kPosition) pos = i;
    }
    if (pos == S::kNoRel || vs.outputs.size() + (o.strip_count ? 2 : 1) > S::kMaxIo || vs.inputs.size() * 2 + 1 > S::kMaxIo) return false;
    // the strip's earlier vertices: every generic input from memory, or the same at both ends
    if (o.strip_count) {
        if (!pull) return false;
        for (uint32_t i = 0; i < vs.inputs.size(); ++i) {
            const S::Io& io = vs.inputs[i];
            if (io.sem == S::Sem::kGeneric && !(io.index < pipe::kMaxAttribs && (pl.attribs >> io.index & 1)) && !(i < 64 && (o.same >> i & 1)))
                return false;
        }
    }
    // the end's run has temps and arrays of its own
    const uint32_t T = vs.temps;
    m.temp(T);
    for (const S::TempArray& a : vs.arrays) m.array(a.first + T, a.len);
    // and the runs over the strip's earlier vertices
    const uint32_t T3 = o.strip_count ? m.temp(T) : 0;
    if (o.strip_count)
        for (const S::TempArray& a : vs.arrays) m.array(a.first + T3, a.len);
    // the inputs anew: generic ones at the start's and the end's location, the ids
    gpu::Vec<S::Src> amap, bmap;
    gpu::Vec<uint32_t> oa, ob;
    uint32_t vid[2] = {S::kNoRel, S::kNoRel};
    auto add_vid = [&] {
        for (uint32_t e = 0; e < 2; ++e)
            if (vid[e] == S::kNoRel) vid[e] = m.input(S::Sem::kGeneric, static_cast<uint8_t>(kLineVidLoc | (e ? kLineEndLoc : 0)), S::Interp::kSmooth, 0x1);
    };
    m.inputs.clear();
    if (pull) add_vid();
    for (uint32_t i = 0; i < vs.inputs.size(); ++i) {
        const S::Io& io = vs.inputs[i];
        S::Src a, b;
        if (io.sem == S::Sem::kInstanceId) {
            a = b = S::csrc(o.binding, 1, S::swz_rep(3));
        } else if (io.sem == S::Sem::kVertexId) {
            add_vid();
        } else if (io.index < pipe::kMaxAttribs && (pl.attribs >> io.index & 1)) {
            // read from memory below
        } else {
            a = S::isrc(m.input(S::Sem::kGeneric, io.index, S::Interp::kSmooth, io.mask));
            b = i < 64 && (o.same >> i & 1) ? a : S::isrc(m.input(S::Sem::kGeneric, static_cast<uint8_t>(io.index | kLineEndLoc), S::Interp::kSmooth, io.mask));
        }
        if (!amap.push(a) || !bmap.push(b)) return false;
    }
    // the ids as integers; indexed: t = the indices' vertices, rr.x = 1.0 where an end is at the restart index
    const uint32_t rr = pl.restart && pl.index_bytes ? m.temp() : S::kNoRel;
    if (pull) m.cbuf(o.binding, line_vs_vec4s(o));
    const uint32_t ps = o.strip_count ? m.temp() : S::kNoRel; // .x the start's position in the draw
    if (vid[0] != S::kNoRel) {
        const uint32_t t = m.temp();
        for (uint32_t e = 0; e < 2; ++e) m.emit(Op::kF2I, S::rdst(t, static_cast<uint8_t>(1u << e)), S::isrc(vid[e], S::swz_rep(0)));
        if (ps != S::kNoRel) m.emit(Op::kMov, S::rdst(ps, 0x1), rs(t, 0));
        if (pl.index_bytes) {
            const S::Src c2 = S::csrc(o.binding, kLineVsVec4s);
            const uint32_t a = m.temp(), sh = m.temp(), d = m.temp();
            const uint32_t k = m.imm_u(pl.index_bytes == 4 ? 2 : pl.index_bytes - 1, ~3u, 3, pl.index_bytes == 1 ? 0xff : 0xffff);
            m.emit(Op::kShl, S::rdst(a, 0x3), S::rsrc(t), S::msrc(k, S::swz_rep(0)));
            m.emit(Op::kIAdd, S::rdst(a, 0x3), S::rsrc(a), S::swizzled(c2, S::swz_rep(0)));
            if (pl.index_bytes != 4) {
                m.emit(Op::kAnd, S::rdst(sh, 0x3), S::rsrc(a), S::msrc(k, S::swz_rep(2)));
                m.emit(Op::kShl, S::rdst(sh, 0x3), S::rsrc(sh), S::msrc(m.imm_u(3, 3, 3, 3)));
                m.emit(Op::kAnd, S::rdst(a, 0x3), S::rsrc(a), S::msrc(k, S::swz_rep(1)));
            }
            m.sbuf(pl.index_unit, false);
            for (uint32_t e = 0; e < 2; ++e) {
                m.emit(Op::kLdG, S::rdst(d, 0x1), rs(a, static_cast<uint8_t>(e))).unit = pl.index_unit;
                m.emit(Op::kMov, S::rdst(t, static_cast<uint8_t>(1u << e)), rs(d, 0));
            }
            if (pl.index_bytes != 4) {
                m.emit(Op::kUShr, S::rdst(t, 0x3), S::rsrc(t), S::rsrc(sh));
                m.emit(Op::kAnd, S::rdst(t, 0x3), S::rsrc(t), S::msrc(k, S::swz_rep(3)));
            }
            if (rr != S::kNoRel) {
                m.emit(Op::kIEq, S::rdst(d, 0x3), S::rsrc(t), S::swizzled(c2, S::swz_rep(2)));
                m.emit(Op::kOr, S::rdst(d, 0x1), rs(d, 0), rs(d, 1));
                const uint32_t k01 = m.imm_f(1.0f, 0.0f, 0.0f, 0.0f);
                m.emit(Op::kSel, S::rdst(rr, 0x1), rs(d, 0), S::msrc(k01, S::swz_rep(0)), S::msrc(k01, S::swz_rep(1)));
            }
            m.emit(Op::kIAdd, S::rdst(t, 0x3), S::rsrc(t), S::swizzled(c2, S::swz_rep(1)));
        }
        for (uint32_t i = 0; i < vs.inputs.size(); ++i)
            if (vs.inputs[i].sem == S::Sem::kVertexId) amap[i] = S::rsrc(t, S::swz_rep(0)), bmap[i] = S::rsrc(t, S::swz_rep(1));
        // the pulled attributes of both ends
        uint32_t j = 0;
        for (uint32_t l = 0; l < pipe::kMaxAttribs; ++l) {
            if (!(pl.attribs >> l & 1)) continue;
            const S::Src c = S::csrc(o.binding, kLineVsVec4s + 1 + j++);
            uint32_t at[2] = {S::kNoRel, S::kNoRel};
            for (uint32_t i = 0; i < vs.inputs.size(); ++i) {
                const S::Io& io = vs.inputs[i];
                if (io.sem != S::Sem::kGeneric || io.index != l) continue;
                if (at[0] == S::kNoRel) {
                    m.sbuf(pl.unit[l], false);
                    for (uint32_t e = 0; e < 2; ++e) {
                        at[e] = m.temp();
                        if (!pull_attr(m, pl.fmt[l], pl.unit[l], rs(t, static_cast<uint8_t>(e)), c, at[e]))
                            return false;
                    }
                }
                amap[i] = S::rsrc(at[0]), bmap[i] = S::rsrc(at[1]);
            }
        }
    }
    const uint32_t corner = m.input(S::Sem::kGeneric, kLineCornerLoc, S::Interp::kSmooth, 0x1);
    const uint32_t seg = m.output(S::Sem::kGeneric, kLineSegVarying);
    if (!pull) m.cbuf(o.binding, kLineVsVec4s);
    for (uint32_t i = 0; i < vs.outputs.size(); ++i)
        if (!oa.push(m.temp()) || !ob.push(m.temp())) return false;
    if (!inline_run(vs, m, 0, amap, oa) || !inline_run(vs, m, T, bmap, ob)) return false;

    const S::Src c0 = S::csrc(o.binding, 0), c1 = S::csrc(o.binding, 1);
    const S::Src pa = S::rsrc(oa[pos]), pb = S::rsrc(ob[pos]);
    const uint32_t k01 = m.imm_f(0.0f, 1.0f, 0.5f, -1.0f);
    const S::Src zero = S::msrc(k01, S::swz_rep(0)), half = S::msrc(k01, S::swz_rep(2));
    Clip cl = clip_temps(m);
    clip_segment(m, cl, pa, pb, c0, o.zclip, o.halfz, o.subpixel_bits);
    const uint32_t x = cl.x, rj = cl.rj, w = cl.w;
    m.emit(Op::kMov, S::odst(seg), S::rsrc(w));
    if (o.strip_count && !strip_count(vs, o, m, T3, ps, amap, pa, c0)) return false;

    // corner: e.x end, e.y side (quads: c = end + 2 side), as booleans
    const uint32_t e = m.temp();
    if (o.quad) {
        m.emit(Op::kMul, S::rdst(e, 0x3), S::isrc(corner, S::swz_rep(0)), half);
        m.emit(Op::kFract, S::rdst(e, 0x1), rs(e, 0));
        m.emit(Op::kAdd, S::rdst(e, 0x1), rs(e, 0), rs(e, 0));
        m.emit(Op::kFloor, S::rdst(e, 0x2), rs(e, 1));
        m.emit(Op::kSlt, S::rdst(e, 0x3), half, S::rsrc(e));
    } else {
        m.emit(Op::kSlt, S::rdst(e, 0x1), half, S::isrc(corner, S::swz_rep(0)));
    }
    const S::Src end = rs(e, 0);
    // quads: k.x = the corner's t along the clipped segment, k.y = its 1 / w, k.z = its clip parameter, k.w = its w
    const uint32_t k = m.temp();
    if (o.quad) {
        const uint32_t p = quad_corner(m, cl, e, k, c0, c1, o.zclip, o.halfz, o.zclamped);
        if (rr != S::kNoRel) m.emit(Op::kMax, S::rdst(rj, 0x1), rs(rj, 0), rs(rr, 0));
        m.emit(Op::kSlt, S::rdst(x, 0x1), zero, rs(rj, 0));
        m.emit(Op::kSel, S::odst(pos), rs(x, 0), S::msrc(k01, S::swz(0, 0, 0, 3)), S::rsrc(p));
    } else if (rr != S::kNoRel) {
        m.emit(Op::kSel, S::rdst(x), end, pb, pa);
        m.emit(Op::kSel, S::odst(pos), rs(rr, 0), S::msrc(k01, S::swz(0, 0, 0, 3)), S::rsrc(x));
    } else {
        m.emit(Op::kSel, S::odst(pos), end, pb, pa);
    }
    for (uint32_t i = 0; i < vs.outputs.size(); ++i) {
        const S::Io& io = vs.outputs[i];
        if (i == pos || io.sem == S::Sem::kPointSize) continue;
        if (i < 64 && (o.flat >> i & 1)) {
            m.emit(Op::kMov, S::odst(i, io.mask), S::rsrc(o.first ? oa[i] : ob[i]));
            continue;
        }
        if (!o.quad) {
            m.emit(Op::kSel, S::odst(i, io.mask), end, S::rsrc(ob[i]), S::rsrc(oa[i]));
            continue;
        }
        quad_value(m, cl, k, S::odst(i, io.mask), S::rsrc(oa[i]), S::rsrc(ob[i]), io.interp == S::Interp::kNoPerspective);
    }
    return !m.failed();
}

bool line_gs(const S::Module& in, const LineGs& o, S::Module& m) {
    m = S::Module{};
    if (in.stage != S::Stage::kGeometry || in.gs_out != S::GsPrim::kLines) return false;
    S::Module low;
    const S::Module* gs = &in;
    if (in.gs_invocations > 1) {
        if (S::lower_gs_invocations(in, low)) return false;
        gs = &low;
    }
    if (!m.copy_header(*gs)) return false;
    for (const S::ConstBuf& cb : gs->cbufs)
        if (cb.binding == o.binding) return false;
    uint32_t pos = S::kNoRel;
    const uint32_t n = static_cast<uint32_t>(gs->outputs.size()), nv = gs->gs_max_vertices;
    for (uint32_t i = 0; i < n; ++i) {
        const S::Io& io = gs->outputs[i];
        if (io.sem == S::Sem::kGeneric && (io.index == kLineSegVarying || io.index == kLineCountVarying)) return false;
        if (io.sem == S::Sem::kPosition) pos = i;
    }
    const uint32_t per = o.quad ? 4 : 2, mv = nv > 1 ? per * (nv - 1) : per;
    if (pos == S::kNoRel || n + 2 > S::kMaxIo || mv > S::kMaxGsVertices) return false;
    m.gs_max_vertices = static_cast<uint16_t>(mv);
    if (o.quad) m.gs_out = S::GsPrim::kTriangles;
    const uint32_t seg = m.output(S::Sem::kGeneric, kLineSegVarying), cnt = m.output(S::Sem::kGeneric, kLineCountVarying, 0x1);
    m.cbuf(o.binding, kLineVsVec4s);
    // the user's outputs go to cur; prev holds the vertex before; v.x = a vertex before, .y counter, .z vertices
    const uint32_t cur = m.temp(n), prev = m.temp(n), v = m.temp(), a = m.temp(), p = m.temp();
    Clip cl = clip_temps(m);
    const uint32_t k01 = m.imm_f(0.0f, 1.0f, 0.5f, -0.5f), kn = m.imm_f(static_cast<float>(nv), 0.0f, 0.0f, 0.0f);
    const S::Src zero = S::msrc(k01, S::swz_rep(0)), one = S::msrc(k01, S::swz_rep(1)), half = S::msrc(k01, S::swz_rep(2));
    m.emit(Op::kMov, S::rdst(v, 0x7), zero);
    auto outs = [&](uint32_t from) {
        for (uint32_t i = 0; i < n; ++i) m.emit(Op::kMov, S::odst(i, gs->outputs[i].mask), S::rsrc(from + i));
        m.emit(Op::kMov, S::odst(seg), S::rsrc(cl.w));
        m.emit(Op::kMov, S::odst(cnt, 0x1), rs(v, 1));
        m.emit(Op::kEmit);
    };
    for (const S::Inst& src : gs->code) {
        for (const S::Src& s : src.src)
            if (s.file == S::File::kOutput) return false;
        if (src.dst.file == S::File::kOutput && src.dst.rel != S::kNoRel) return false;
        if (src.op == Op::kEmit) {
            // vertices past max_vertices are dropped; a segment from the one before, unless it is rejected
            m.emit(Op::kSlt, S::rdst(a, 0x1), rs(v, 2), S::msrc(kn, S::swz_rep(0)));
            m.emit(Op::kIf, {}, rs(a, 0));
            m.emit(Op::kAdd, S::rdst(v, 0x4), rs(v, 2), one);
            m.emit(Op::kIf, {}, rs(v, 0));
            clip_segment(m, cl, S::rsrc(prev + pos), S::rsrc(cur + pos), S::csrc(o.binding, 0), o.zclip, o.halfz, o.subpixel_bits);
            const uint32_t w = cl.w;
            if (o.quad) { // no length rejects
                m.emit(Op::kAdd, S::rdst(a, 0x3), S::rsrc(w, S::swz(2, 3, 2, 3)), S::neg(S::rsrc(w)));
                m.emit(Op::kDp2, S::rdst(a, 0x4), S::rsrc(a), S::rsrc(a));
                m.emit(Op::kSeq, S::rdst(a, 0x1), rs(a, 2), zero);
                m.emit(Op::kSel, S::rdst(a, 0x1), rs(a, 0), one, zero);
                m.emit(Op::kMax, S::rdst(cl.rj, 0x1), rs(cl.rj, 0), rs(a, 0));
            }
            m.emit(Op::kSlt, S::rdst(a, 0x1), rs(cl.rj, 0), half);
            m.emit(Op::kIf, {}, rs(a, 0));
            if (o.quad) {
                // corners 0 to 3: c = end + 2 side, a triangle strip as line_vs's
                const uint32_t cc = m.temp(), e = m.temp(), q = m.temp();
                m.emit(Op::kMov, S::rdst(cc, 0x1), zero);
                m.emit(Op::kLoop);
                m.emit(Op::kSlt, S::rdst(e, 0x1), S::msrc(m.imm_f(3.5f, 3.5f, 3.5f, 3.5f), S::swz_rep(0)), rs(cc, 0));
                m.emit(Op::kIf, {}, rs(e, 0));
                m.emit(Op::kBreak);
                m.emit(Op::kEndIf);
                m.emit(Op::kMul, S::rdst(e, 0x3), rs(cc, 0), half);
                m.emit(Op::kFract, S::rdst(e, 0x1), rs(e, 0));
                m.emit(Op::kAdd, S::rdst(e, 0x1), rs(e, 0), rs(e, 0));
                m.emit(Op::kFloor, S::rdst(e, 0x2), rs(e, 1));
                m.emit(Op::kSlt, S::rdst(e, 0x3), half, S::rsrc(e));
                const uint32_t cp = quad_corner(m, cl, e, q, S::csrc(o.binding, 0), S::csrc(o.binding, 1), o.zclip, o.halfz, o.zclamped);
                for (uint32_t i = 0; i < n; ++i) {
                    const S::Io& io = gs->outputs[i];
                    const S::Dst d = S::odst(i, io.mask);
                    const bool fl = (i < 64 && (o.flat >> i & 1)) || io.sem == S::Sem::kPrimitiveId || io.sem == S::Sem::kLayer ||
                                    io.sem == S::Sem::kViewport || io.sem == S::Sem::kPointSize;
                    if (i == pos) m.emit(Op::kMov, d, S::rsrc(cp));
                    else if (fl) m.emit(Op::kMov, d, S::rsrc((o.first ? prev : cur) + i));
                    else quad_value(m, cl, q, d, S::rsrc(prev + i), S::rsrc(cur + i), io.interp == S::Interp::kNoPerspective);
                }
                m.emit(Op::kMov, S::odst(seg), S::rsrc(w));
                m.emit(Op::kMov, S::odst(cnt, 0x1), rs(v, 1));
                m.emit(Op::kEmit);
                m.emit(Op::kAdd, S::rdst(cc, 0x1), rs(cc, 0), one);
                m.emit(Op::kEndLoop);
                m.emit(Op::kEndPrim);
                seg_count(m, w, true, a, p, v, 1);
                m.emit(Op::kEndIf);
                m.emit(Op::kEndIf);
                for (uint32_t i = 0; i < n; ++i) m.emit(Op::kMov, S::rdst(prev + i), S::rsrc(cur + i));
                m.emit(Op::kMov, S::rdst(v, 0x1), one);
                m.emit(Op::kEndIf);
                continue;
            }
            outs(prev);
            outs(cur);
            m.emit(Op::kEndPrim);
            seg_count(m, w, false, a, p, v, 1);
            m.emit(Op::kEndIf);
            m.emit(Op::kEndIf);
            for (uint32_t i = 0; i < n; ++i) m.emit(Op::kMov, S::rdst(prev + i), S::rsrc(cur + i));
            m.emit(Op::kMov, S::rdst(v, 0x1), one);
            m.emit(Op::kEndIf);
            continue;
        }
        if (src.op == Op::kEndPrim) {
            m.emit(Op::kMov, S::rdst(v, 0x3), zero);
            continue;
        }
        S::Inst c = src;
        if (c.dst.file == S::File::kOutput) c.dst.file = S::File::kTemp, c.dst.index += cur;
        if (!m.code.push(c)) return false;
    }
    return !m.failed();
}

bool line_pass_gs(const gpu::Vec<S::Io>& vs_out, bool prim_id, S::Module& m, bool adj) {
    m = S::Module{};
    m.stage = S::Stage::kGeometry, m.gs_in = adj ? S::GsPrim::kLinesAdj : S::GsPrim::kLines, m.gs_out = S::GsPrim::kLines, m.gs_max_vertices = 2;
    if (vs_out.size() + (prim_id ? 1 : 0) > S::kMaxIo) return false;
    gpu::Vec<uint32_t> ins, outs;
    for (const S::Io& io : vs_out) {
        if (io.sem == S::Sem::kLayer || io.sem == S::Sem::kViewport) return false;
        if (!ins.push(m.input(io.sem, io.index, io.interp, io.mask)) || !outs.push(m.output(io.sem, io.index, io.mask))) return false;
    }
    const uint32_t pi = prim_id ? m.input(S::Sem::kPrimitiveId, 0, S::Interp::kFlat, 0x1) : 0;
    const uint32_t po = prim_id ? m.output(S::Sem::kPrimitiveId, 0, 0x1) : 0;
    for (uint32_t v = 0; v < 2; ++v) {
        for (uint32_t i = 0; i < ins.size(); ++i) m.emit(Op::kMov, S::odst(outs[i], vs_out[i].mask), S::gsrc(adj ? v + 1 : v, ins[i]));
        if (prim_id) m.emit(Op::kMov, S::odst(po, 0x1), S::isrc(pi, S::swz_rep(0)));
        m.emit(Op::kEmit);
    }
    m.emit(Op::kEndPrim);
    m.emit(Op::kRet);
    return !m.failed();
}

void line_fs_params(uint32_t factor, uint32_t pattern, float width, uint32_t* w) {
    const uint32_t f = factor ? factor : 1u;
    for (uint32_t i = 0; i < 16; ++i) w[i] = bits(pattern >> i & 1u ? 1.0f : 0.0f);
    w[16] = bits(static_cast<float>(f)), w[17] = bits(1.0f / static_cast<float>(f));
    w[18] = bits((width < 1.0f ? 1.0f : width) * 0.5f), w[19] = 0;
}

namespace {

struct FsCtx {
    uint16_t bind;
    bool quad, stipple, count;
};

// dst.x = pattern bit of the integer in idx.x (0 to 15) as 0.0 / 1.0: compared with each index, no integers
void pattern_bit(S::Module& o, uint16_t bind, uint32_t dst, S::Src idx, uint32_t tmp) {
    o.emit(Op::kMov, S::rdst(dst), S::msrc(o.imm_f(0.0f, 0.0f, 0.0f, 0.0f)));
    for (uint32_t j = 0; j < 4; ++j) {
        const float b = static_cast<float>(4 * j);
        o.emit(Op::kSeq, S::rdst(tmp), idx, S::msrc(o.imm_f(b, b + 1.0f, b + 2.0f, b + 3.0f)));
        o.emit(Op::kSel, S::rdst(dst), S::rsrc(tmp), S::csrc(bind, j), S::rsrc(dst));
    }
    o.emit(Op::kDp4, S::rdst(dst, 0x1), S::rsrc(dst), S::msrc(o.imm_f(1.0f, 1.0f, 1.0f, 1.0f)));
}

// idx.x = q - 16 floor(q / 16)
void mod16(S::Module& o, uint32_t idx, S::Src q) {
    o.emit(Op::kMul, S::rdst(idx, 0x1), q, S::msrc(o.imm_f(0.0625f, 0.0625f, 0.0625f, 0.0625f)));
    o.emit(Op::kFloor, S::rdst(idx, 0x1), rs(idx, 0));
    o.emit(Op::kMad, S::rdst(idx, 0x1), rs(idx, 0), S::msrc(o.imm_f(-16.0f, -16.0f, -16.0f, -16.0f)), q);
}

uint32_t line_cov(S::Module& o, const void* ctx) {
    const FsCtx& x = *static_cast<const FsCtx*>(ctx);
    o.cbuf(x.bind, kLineFsVec4s);
    const uint32_t fci = o.input(S::Sem::kFragCoord, 0, S::Interp::kSmooth, 0x3);
    const uint32_t sgi = o.input(S::Sem::kGeneric, kLineSegVarying, S::Interp::kFlat, 0xf);
    const S::Src fc = S::isrc(fci), sg = S::isrc(sgi), c4 = S::csrc(x.bind, 4);
    const bool count = x.stipple && x.count;
    const S::Src cnt = count ? rep(S::isrc(o.input(S::Sem::kGeneric, kLineCountVarying, S::Interp::kFlat, 0x1)), 0) : S::Src{};
    const uint32_t kh = o.imm_f(0.5f, -0.5f, 0.0f, 1.0f);
    const S::Src half = S::msrc(kh, S::swz_rep(0)), zero = S::msrc(kh, S::swz_rep(2)), one = S::msrc(kh, S::swz_rep(3));
    const uint32_t cov = o.temp(), d = o.temp(), p = o.temp(), a = o.temp(), s = o.temp(), k = o.temp(), b = o.temp(), tmp = o.temp();
    if (!x.quad) {
        // the pixel's counter (k - first) step along the major axis of the snapped ends (geom_rules line_span)
        o.emit(Op::kAdd, S::rdst(d, 0x3), S::swizzled(sg, S::swz(2, 3, 2, 3)), S::neg(sg));
        o.emit(Op::kSlt, S::rdst(d, 0x4), S::abs(rep(S::rsrc(d), 0)), S::abs(rep(S::rsrc(d), 1)));
        o.emit(Op::kSel, S::rdst(a, 0x7), rs(d, 2), S::swizzled(sg, S::swz(1, 3, 1, 1)), S::swizzled(sg, S::swz(0, 2, 0, 0)));
        o.emit(Op::kSel, S::rdst(a, 0x4), rs(d, 2), rep(fc, 1), rep(fc, 0));
        o.emit(Op::kAdd, S::rdst(a, 0x4), rs(a, 2), S::msrc(kh, S::swz_rep(1)));
        // step > 0: first = ceil(a - 1 / 2); else floor(a - 1 / 2)
        o.emit(Op::kSlt, S::rdst(s, 0x1), rs(a, 0), rs(a, 1));
        o.emit(Op::kAdd, S::rdst(p, 0x1), rs(a, 0), S::msrc(kh, S::swz_rep(1)));
        o.emit(Op::kCeil, S::rdst(p, 0x1), rs(p, 0));
        o.emit(Op::kAdd, S::rdst(p, 0x2), rs(a, 0), S::msrc(kh, S::swz_rep(1)));
        o.emit(Op::kFloor, S::rdst(p, 0x2), rs(p, 1));
        o.emit(Op::kSel, S::rdst(p, 0x1), rs(s, 0), rs(p, 0), rs(p, 1));
        o.emit(Op::kAdd, S::rdst(p, 0x1), rs(a, 2), S::neg(rs(p, 0)));
        o.emit(Op::kSel, S::rdst(p, 0x1), rs(s, 0), rs(p, 0), S::neg(rs(p, 0)));
        if (!x.stipple) {
            o.emit(Op::kMov, S::rdst(cov, 0x1), one);
            return cov;
        }
        // bit floor(i / factor) & 15 of the pattern; i + 1/2 keeps the quotient off the integers
        if (count) o.emit(Op::kAdd, S::rdst(p, 0x1), rs(p, 0), cnt);
        o.emit(Op::kAdd, S::rdst(p, 0x1), rs(p, 0), half);
        o.emit(Op::kMul, S::rdst(p, 0x1), rs(p, 0), rep(c4, 1));
        o.emit(Op::kFloor, S::rdst(p, 0x1), rs(p, 0));
        mod16(o, k, rs(p, 0));
        pattern_bit(o, x.bind, cov, rs(k, 0), tmp);
        return cov;
    }
    // Coverage of the pixel square in the frame of the line (the software pipe's line_coverage): across [-hw, hw],
    // along [0, length]
    o.emit(Op::kAdd, S::rdst(d, 0x3), S::swizzled(sg, S::swz(2, 3, 2, 3)), S::neg(sg));
    o.emit(Op::kDp2, S::rdst(d, 0x4), S::rsrc(d), S::rsrc(d));
    o.emit(Op::kSqrt, S::rdst(d, 0x4), rs(d, 2));
    o.emit(Op::kDiv, S::rdst(d, 0x3), S::rsrc(d), rs(d, 2));
    o.emit(Op::kAdd, S::rdst(p, 0x3), fc, S::neg(sg));
    o.emit(Op::kDp2, S::rdst(p, 0x4), S::rsrc(p), S::rsrc(d));
    o.emit(Op::kMul, S::rdst(a, 0x3), S::rsrc(p, S::swz(1, 0, 1, 0)), S::rsrc(d));
    o.emit(Op::kAdd, S::rdst(p, 0x8), rs(a, 0), S::neg(rs(a, 1)));
    // across: min(d + 1/2, hw) - max(d - 1/2, -hw), saturated
    o.emit(Op::kAdd, S::rdst(a, 0x3), rs(p, 3), S::msrc(kh));
    o.emit(Op::kMin, S::rdst(a, 0x1), rs(a, 0), rep(c4, 2));
    o.emit(Op::kMax, S::rdst(a, 0x2), rs(a, 1), S::neg(rep(c4, 2)));
    S::Inst& ac = o.emit(Op::kAdd, S::rdst(a, 0x4), rs(a, 0), S::neg(rs(a, 1)));
    ac.dst.sat = true;
    // along: [lo, hi] = [max(c - 1/2, 0), min(c + 1/2, length)]
    o.emit(Op::kAdd, S::rdst(s, 0x3), rs(p, 2), S::msrc(kh, S::swz(1, 0, 1, 0)));
    o.emit(Op::kMax, S::rdst(s, 0x1), rs(s, 0), zero);
    o.emit(Op::kMin, S::rdst(s, 0x2), rs(s, 1), rs(d, 2));
    if (!x.stipple) {
        o.emit(Op::kAdd, S::rdst(s, 0x4), rs(s, 1), S::neg(rs(s, 0)));
        o.emit(Op::kMax, S::rdst(s, 0x4), rs(s, 2), zero);
    } else {
        // the at most two pattern units k0, k0 + 1 the range meets, each weighted by its share
        if (count) o.emit(Op::kAdd, S::rdst(s, 0x3), S::rsrc(s), cnt);
        o.emit(Op::kMul, S::rdst(k, 0x1), rs(s, 0), rep(c4, 1));
        o.emit(Op::kFloor, S::rdst(k, 0x1), rs(k, 0));
        o.emit(Op::kAdd, S::rdst(k, 0x2), rs(k, 0), one);
        o.emit(Op::kMul, S::rdst(k, 0x4), rs(k, 1), rep(c4, 0));
        o.emit(Op::kMin, S::rdst(b, 0x1), rs(k, 2), rs(s, 1));
        o.emit(Op::kAdd, S::rdst(b, 0x1), rs(b, 0), S::neg(rs(s, 0)));
        o.emit(Op::kAdd, S::rdst(b, 0x2), rs(s, 1), S::neg(rs(k, 2)));
        o.emit(Op::kMax, S::rdst(s, 0xc), S::rsrc(b, S::swz(0, 0, 0, 1)), zero);
        mod16(o, b, rs(k, 0));
        pattern_bit(o, x.bind, p, rs(b, 0), tmp);
        mod16(o, b, rs(k, 1));
        pattern_bit(o, x.bind, k, rs(b, 0), tmp);
        o.emit(Op::kMul, S::rdst(s, 0x4), rs(p, 0), rs(s, 2));
        o.emit(Op::kMad, S::rdst(s, 0x4), rs(k, 0), rs(s, 3), rs(s, 2));
    }
    o.emit(Op::kMul, S::rdst(cov, 0x1), rs(a, 2), rs(s, 2));
    return cov;
}

} // namespace

bool line_fs(const S::Module& in, bool quad, bool stipple, S::Module& out, uint16_t* b, bool count) {
    out = S::Module{};
    if (in.stage != S::Stage::kFragment || !out.copy_header(in)) return false;
    for (const S::Io& io : in.inputs)
        if (io.sem == S::Sem::kGeneric && (io.index == kLineSegVarying || io.index == kLineCountVarying)) return false;
    uint16_t bind = 0;
    for (const S::ConstBuf& cb : in.cbufs)
        if (cb.binding >= bind) bind = static_cast<uint16_t>(cb.binding + 1);
    *b = bind;
    const FsCtx ctx{bind, quad, stipple, count};
    CovVariant cv;
    cv.front_true = true, cv.scale = quad, cv.kill = quad || stipple;
    return coverage_variant(in, out, cv, line_cov, &ctx);
}

} // namespace gpu::core::util
