// Shader IR operations on doubles out of fewer ones, or out of 32-bit integer operations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/ir.h"

namespace gpu::shader {
namespace {

constexpr uint32_t kSign = 0x80000000u, kInfHi = 0x7ff00000u, kNanHi = 0x7ff80000u, kOneHi = 0x3ff00000u, kFracHi = 0xfffffu, kImplicit = 0x100000u;

uint32_t f2u(float f) {
    uint32_t u;
    __builtin_memcpy(&u, &f, 4);
    return u;
}

bool eval(Op op, uint32_t a, uint32_t b, uint32_t c, uint32_t& r) {
    const auto ia = static_cast<int32_t>(a), ib = static_cast<int32_t>(b);
    const auto mask = [](bool t) { return t ? ~0u : 0u; };
    switch (op) {
    case Op::kMov: r = a; return true;
    case Op::kSel: r = a ? b : c; return true;
    case Op::kIAdd: r = a + b; return true;
    case Op::kISub: r = a - b; return true;
    case Op::kIMul: r = a * b; return true;
    case Op::kIMin: r = ia < ib ? a : b; return true;
    case Op::kIMax: r = ia > ib ? a : b; return true;
    case Op::kUMin: r = a < b ? a : b; return true;
    case Op::kShl: r = a << (b & 31); return true;
    case Op::kUShr: r = a >> (b & 31); return true;
    case Op::kIShr: r = static_cast<uint32_t>(ia >> (b & 31)); return true;
    case Op::kAnd: r = a & b; return true;
    case Op::kOr: r = a | b; return true;
    case Op::kXor: r = a ^ b; return true;
    case Op::kNot: r = ~a; return true;
    case Op::kILt: r = mask(ia < ib); return true;
    case Op::kIGe: r = mask(ia >= ib); return true;
    case Op::kIEq: r = mask(a == b); return true;
    case Op::kINe: r = mask(a != b); return true;
    case Op::kULt: r = mask(a < b); return true;
    case Op::kUGe: r = mask(a >= b); return true;
    default: return false;
    }
}

// In integer code a value is component k of a Src for double k of the result, and a double two of them (Pair)
struct Lower {
    Module& m;
    uint32_t native;
    uint32_t imm0;    // first immediate of this pass
    bool in_turn;     // large integer code once, in a loop over both doubles
    uint8_t mask = 3; // doubles of the operation at hand

    struct Pair {
        Src h, l;
    };
    struct Num { // finite: mantissa with 53 bits, biased exponent; nz: not zero or denormal, inf: infinity or NaN
        Src h, l, e, nz, inf, nan;
    };

    bool has(Op op) const { return native & double_bit(op); }
    bool arith() const { return has(Op::kDAdd) && has(Op::kDMul); }

    // Constants, shared between all operations of the module
    Src pair(uint32_t x, uint32_t y) {
        for (uint32_t i = imm0; i < m.imm.size(); i += 4) {
            uint32_t px = 4, py = 4;
            for (uint32_t c = 4; c--;) {
                if (m.imm[i + c] == x) px = c;
                if (m.imm[i + c] == y) py = c;
            }
            if (px < 4 && py < 4) return msrc(i / 4, swz(static_cast<uint8_t>(px), static_cast<uint8_t>(py), static_cast<uint8_t>(px), static_cast<uint8_t>(py)));
        }
        if (x == y) { // a lane not used yet
            const uint32_t i = static_cast<uint32_t>(m.imm.size());
            if (i > imm0 && m.imm[i - 1] == m.imm[i - 4]) {
                uint32_t c = 3;
                while (c > 1 && m.imm[i - 4 + c - 1] == m.imm[i - 4]) --c;
                m.imm[i - 4 + c] = x;
                return msrc(i / 4 - 1, swz_rep(static_cast<uint8_t>(c)));
            }
        }
        return msrc(m.imm_u(x, y, x, x), x == y ? swz_rep(0) : swz(0, 1, 0, 1));
    }
    Src k(uint32_t v) { return pair(v, v); }
    Src kf(float f) { return k(f2u(f)); }
    bool known(const Src& s, uint32_t c, uint32_t& v) const {
        if (s.file != File::kImm || s.neg || s.abs || s.index * 4 + 3 >= m.imm.size()) return false;
        v = m.imm[s.index * 4 + swz_comp(s.swizzle, static_cast<uint8_t>(c))];
        return true;
    }
    bool is(const Src& s, uint32_t v) const {
        uint32_t x, y;
        return known(s, 0, x) && known(s, 1, y) && x == v && y == v;
    }

    Src var() { return rsrc(m.temp()); }
    void set(const Src& v, Op op, const Src& a, const Src& b = {}, const Src& c = {}) { m.emit(op, rdst(v.index, mask), a, b, c); }
    Src op(Op o, const Src& a, const Src& b = {}, const Src& c = {}) {
        const uint8_t n = op_info(o).srcs;
        uint32_t v[2][3] = {}, r[2] = {};
        bool all = true;
        for (uint32_t i = 0; i < 2; ++i)
            for (uint8_t s = 0; s < n; ++s) all = all && known(s == 0 ? a : s == 1 ? b : c, i, v[i][s]);
        if (all && eval(o, v[0][0], v[0][1], v[0][2], r[0]) && eval(o, v[1][0], v[1][1], v[1][2], r[1])) return pair(r[0], r[1]);
        const bool zero_neutral = o == Op::kIAdd || o == Op::kISub || o == Op::kOr || o == Op::kXor || o == Op::kShl || o == Op::kUShr;
        if (zero_neutral && is(b, 0)) return a;
        if ((o == Op::kIAdd || o == Op::kOr) && is(a, 0)) return b;
        if ((o == Op::kAnd && (is(a, 0) || is(b, 0))) || (o == Op::kShl && is(a, 0)) || (o == Op::kIMul && (is(a, 0) || is(b, 0)))) return k(0);
        if (o == Op::kAnd && is(b, ~0u)) return a;
        if (o == Op::kAnd && is(a, ~0u)) return b;
        if (o == Op::kSel && is(a, 0)) return c;
        if (o == Op::kSel && is(a, ~0u)) return b;
        const Src t = var();
        set(t, o, a, b, c);
        return t;
    }
    Src add(const Src& a, const Src& b) { return op(Op::kIAdd, a, b); }
    Src add(const Src& a, int32_t b) { return op(Op::kIAdd, a, k(static_cast<uint32_t>(b))); }
    Src sub(const Src& a, const Src& b) { return op(Op::kISub, a, b); }
    Src mul(const Src& a, const Src& b) { return op(Op::kIMul, a, b); }
    Src shl(const Src& a, uint32_t n) { return op(Op::kShl, a, k(n)); }
    Src shr(const Src& a, uint32_t n) { return op(Op::kUShr, a, k(n)); }
    Src sar(const Src& a, uint32_t n) { return op(Op::kIShr, a, k(n)); }
    Src band(const Src& a, const Src& b) { return op(Op::kAnd, a, b); }
    Src band(const Src& a, uint32_t b) { return op(Op::kAnd, a, k(b)); }
    Src bor(const Src& a, const Src& b) { return op(Op::kOr, a, b); }
    Src bor(const Src& a, uint32_t b) { return op(Op::kOr, a, k(b)); }
    Src bxor(const Src& a, const Src& b) { return op(Op::kXor, a, b); }
    Src inv(const Src& a) { return op(Op::kNot, a); }
    Src sel(const Src& c, const Src& a, const Src& b) { return op(Op::kSel, c, a, b); }
    Src sel(const Src& c, uint32_t a, const Src& b) { return op(Op::kSel, c, k(a), b); }
    Src eq(const Src& a, uint32_t b) { return op(Op::kIEq, a, k(b)); }
    Src lt(const Src& a, int32_t b) { return op(Op::kILt, a, k(static_cast<uint32_t>(b))); }
    Src ge(const Src& a, int32_t b) { return op(Op::kIGe, a, k(static_cast<uint32_t>(b))); }
    Src ult(const Src& a, const Src& b) { return op(Op::kULt, a, b); }
    Src one_if(const Src& a) { return op(Op::kUMin, a, k(1)); } // a != 0
    Src f(Op o, const Src& a, const Src& b = {}, const Src& c = {}) { return op(o, a, b, c); }

    // Words of a source double, read in place where no modifier or relative index is in the way
    Pair load(const Src& s) {
        const uint8_t x = swz_comp(s.swizzle, 0) & 1, y = swz_comp(s.swizzle, 1) & 1;
        Src v = s;
        v.neg = v.abs = false;
        if (s.rel != kNoRel) {
            v = rsrc(m.temp());
            Src t = s;
            t.neg = t.abs = false, t.swizzle = double_swizzle(s.swizzle);
            m.emit(Op::kMov, rdst(v.index, double_words(mask)), t);
        }
        const uint8_t a = s.rel != kNoRel ? 0 : static_cast<uint8_t>(2 * x), b = s.rel != kNoRel ? 2 : static_cast<uint8_t>(2 * y);
        Pair p{v, v};
        p.l.swizzle = swz(a, b, a, b);
        p.h.swizzle = swz(static_cast<uint8_t>(a + 1), static_cast<uint8_t>(b + 1), static_cast<uint8_t>(a + 1), static_cast<uint8_t>(b + 1));
        if (s.abs) p.h = band(p.h, ~kSign);
        if (s.neg) p.h = bxor(p.h, k(kSign));
        return p;
    }
    // 32-bit operand of a conversion
    Src load32(const Src& s) {
        if (s.rel == kNoRel) return s;
        return op(Op::kMov, s);
    }
    void put(const Dst& d, const Pair& p) {
        Dst l = d, h = d;
        l.mask &= 0x5, h.mask &= 0xa;
        m.emit(Op::kMov, l, swizzled(p.l, swz(0, 0, 1, 1)));
        m.emit(Op::kMov, h, swizzled(p.h, swz(0, 0, 1, 1)));
    }
    Src join(const Pair& p) {
        const uint32_t t = m.temp();
        put(rdst(t, double_words(mask)), p);
        return rsrc(t);
    }

    Num unpack(const Pair& p, bool special = true) {
        Num n;
        n.e = band(shr(p.h, 20), 0x7ff);
        n.h = bor(band(p.h, kFracHi), kImplicit), n.l = p.l;
        n.nz = op(Op::kINe, n.e, k(0));
        if (special) n.inf = eq(n.e, 0x7ff), n.nan = band(bor(shl(p.h, 12), p.l), n.inf);
        return n;
    }

    // Mantissa h:l with its highest bit at 63 and a sticky bit 0, rounded to nearest even. e1 is the biased exponent - 1,
    // below -1 for a zero and above 2046 for an infinity. Results below the smallest normal number become 0.
    Pair round_pack(const Src& sign, Src e1, const Pair& v, bool in_range = false) {
        const Src lo = bor(shr(v.l, 11), shl(v.h, 21));
        const Src up = ult(k(kSign), bor(shl(v.l, 21), band(lo, 1)));
        Pair r;
        r.l = sub(lo, up);
        const Src carry = band(eq(r.l, 0), up);
        if (!in_range) e1 = op(Op::kIMin, op(Op::kIMax, e1, k(static_cast<uint32_t>(-2))), k(2046));
        r.h = add(shr(v.h, 11), shl(e1, 20));
        if (!in_range) r.h = op(Op::kIMin, r.h, k(kInfHi)); // the carry stays positive
        r.h = sub(r.h, carry);
        if (!in_range) {
            const Src under = lt(r.h, kImplicit), over = ge(r.h, kInfHi);
            r.l = sel(bor(under, over), 0, r.l);
            r.h = sel(under, 0, op(Op::kIMin, r.h, k(kInfHi)));
        }
        r.h = bor(r.h, sign);
        return r;
    }

    // Words w[0] (lowest) to w[n - 1] shifted right by d < 32 n, bit 0 collects what falls out
    void shr_sticky(Src* w, uint32_t n, const Src& d) {
        Src lost = k(0);
        for (uint32_t j = n / 2; j; j /= 2) {
            const Src t = band(d, 32 * j);
            Src low = w[0];
            for (uint32_t i = 1; i < j; ++i) low = bor(low, w[i]);
            lost = bor(lost, sel(t, low, k(0)));
            for (uint32_t i = 0; i < n; ++i) w[i] = sel(t, i + j < n ? w[i + j] : k(0), w[i]);
        }
        const Src left = inv(d);
        lost = bor(lost, op(Op::kShl, shl(w[0], 1), left));
        for (uint32_t i = 0; i < n; ++i) {
            const Src low = op(Op::kUShr, w[i], d);
            w[i] = i + 1 < n ? bor(low, op(Op::kShl, shl(w[i + 1], 1), left)) : low;
        }
        w[0] = bor(w[0], one_if(lost));
    }

    // Words shifted left until the highest bit is set; returns the count, w[n - 1] stays 0 where all are
    Src normalize(Src* w, uint32_t n) {
        Src count = k(0);
        for (uint32_t j = n / 2; j; j /= 2) {
            Src top = w[n - 1];
            for (uint32_t i = 1; i < j; ++i) top = bor(top, w[n - 1 - i]);
            const Src z = eq(top, 0);
            for (uint32_t i = n; i--;) w[i] = sel(z, i >= j ? w[i - j] : k(0), w[i]);
            count = add(count, band(z, 32 * j));
        }
        // without the second highest bit the conversion to float cannot round up to the next power of two
        const Src top = f(Op::kU2F, band(w[n - 1], inv(shr(w[n - 1], 1))));
        const Src s = sub(k(158), shr(top, 23)), right = inv(s);
        for (uint32_t i = n; i--;) {
            const Src high = op(Op::kShl, w[i], s);
            w[i] = i ? bor(high, op(Op::kUShr, shr(w[i - 1], 1), right)) : high;
        }
        return add(count, s);
    }
    // The same for a highest bit at 62 or 63
    void normalize1(Pair& v, Src& e1) {
        const Src n = shr(inv(v.h), 31);
        v.h = bor(op(Op::kShl, v.h, n), band(shr(v.l, 31), n));
        v.l = op(Op::kShl, v.l, n);
        e1 = sub(e1, n);
    }

    Pair soft_add(const Pair& a, const Pair& b) {
        const Src xa = band(a.h, ~kSign), xb = band(b.h, ~kSign);
        const Src swap = bor(ult(xa, xb), band(op(Op::kIEq, xa, xb), ult(a.l, b.l)));
        const Pair p{sel(swap, b.h, a.h), sel(swap, b.l, a.l)}, q{sel(swap, a.h, b.h), sel(swap, a.l, b.l)};
        const Num x = unpack(p, false), y = unpack(q, false);
        const Src differ = sar(bxor(p.h, q.h), 31);
        // the larger one has its highest bit at 62, room for a carry
        const Src xh = bor(shl(x.h, 10), shr(x.l, 22)), xl = shl(x.l, 10);
        Src w[2] = {band(shl(y.l, 10), y.nz), band(bor(shl(y.h, 10), shr(y.l, 22)), y.nz)};
        shr_sticky(w, 2, op(Op::kUMin, sub(x.e, y.e), k(63)));
        w[0] = sub(bxor(w[0], differ), differ);
        w[1] = sub(bxor(w[1], differ), band(differ, eq(w[0], 0)));
        w[0] = add(w[0], xl);
        w[1] = sub(add(w[1], xh), ult(w[0], xl));
        const Src n = normalize(w, 2);
        const Src zero = bor(eq(w[1], 0), eq(x.e, 0));
        const Src sign = band(sel(zero, band(p.h, q.h), p.h), kSign);
        Pair r = round_pack(sign, sel(zero, static_cast<uint32_t>(-2), sub(x.e, n)), {w[1], w[0]});
        // infinities and NaNs are the larger operand, opposite infinities give a NaN
        const Src inf = eq(x.e, 0x7ff), nan = band(band(differ, eq(y.e, 0x7ff)), kNanHi ^ kInfHi);
        return {sel(inf, bor(p.h, nan), r.h), sel(inf, p.l, r.l)};
    }

    // The 106 bits of a product: its digits of 14 bits are the low bits of d, d[6] has all higher ones
    void product(const Num& a, const Num& b, Src* d) {
        constexpr uint32_t kM = 0x3fff;
        Src x[4], y[4];
        for (uint32_t i = 0; i < 2; ++i) {
            const Num& n = i ? b : a;
            Src* l = i ? y : x;
            l[0] = band(n.l, kM), l[1] = band(shr(n.l, 14), kM), l[2] = band(bor(shr(n.l, 28), shl(n.h, 4)), kM), l[3] = shr(n.h, 10);
        }
        for (uint32_t s = 0; s < 7; ++s)
            for (uint32_t i = s > 3 ? s - 3 : 0; i < 4 && i <= s; ++i) {
                const Src p = mul(x[i], y[s - i]);
                d[s] = i == (s > 3 ? s - 3 : 0) ? p : add(d[s], p);
            }
        for (uint32_t i = 1; i < 7; ++i) d[i] = add(d[i], shr(d[i - 1], 14));
    }

    Pair soft_mul(const Pair& a, const Pair& b) {
        constexpr uint32_t kM = 0x3fff;
        const Num x = unpack(a), y = unpack(b);
        Src d[7];
        product(x, y, d);
        const Src low = one_if(shl(bor(bor(d[0], d[1]), d[2]), 18));
        Pair v;
        v.h = bor(shl(d[6], 10), shr(band(d[5], kM), 4));
        v.l = bor(bor(shl(d[5], 28), shl(band(d[4], kM), 14)), bor(band(d[3], kM), low));
        const Src inf = bor(x.inf, y.inf), nz = band(x.nz, y.nz);
        Src e1 = add(add(x.e, y.e), -1023);
        normalize1(v, e1);
        e1 = sel(nz, sel(inf, 4000, e1), k(static_cast<uint32_t>(-2)));
        Pair r = round_pack(band(bxor(a.h, b.h), kSign), e1, v);
        r.h = sel(bor(bor(x.nan, y.nan), band(inf, inv(nz))), kNanHi, r.h);
        return r;
    }

    // Product and addend in 128 bits with the highest bit at 126 or 125
    Pair soft_fma(const Pair& a, const Pair& b, const Pair& c) {
        constexpr uint32_t kM = 0x3fff;
        const Num x = unpack(a), y = unpack(b), z = unpack(c);
        const Src pnz = band(x.nz, y.nz), pinf = bor(x.inf, y.inf), psign = bxor(a.h, b.h);
        Src d[7];
        product(x, y, d);
        for (uint32_t i = 0; i < 6; ++i) d[i] = band(d[i], kM);
        Src p[4] = {shl(d[0], 21), bor(bor(shr(d[0], 11), shl(d[1], 3)), bor(shl(d[2], 17), shl(d[3], 31))),
                    bor(bor(shr(d[3], 1), shl(d[4], 13)), shl(d[5], 27)), bor(shr(d[5], 5), shl(d[6], 9))};
        Src q[4] = {k(0), k(0), shl(z.l, 10), bor(shl(z.h, 10), shr(z.l, 22))};
        for (Src& s : p) s = band(s, pnz);
        for (Src& s : q) s = band(s, z.nz);
        const Src pe = sel(pnz, add(add(x.e, y.e), -1022), k(static_cast<uint32_t>(-4000))), swap = op(Op::kILt, pe, z.e);
        for (uint32_t i = 0; i < 4; ++i) {
            const Src t = p[i];
            p[i] = sel(swap, q[i], t), q[i] = sel(swap, t, q[i]);
        }
        const Src e = sel(swap, z.e, pe), differ = sar(bxor(psign, c.h), 31);
        shr_sticky(q, 4, op(Op::kUMin, sub(e, sel(swap, pe, z.e)), k(127)));
        // p - q or p + q, then the magnitude, as the product is not normalized
        Src carry = differ;
        for (uint32_t i = 0; i < 4; ++i) {
            const Src t = bxor(q[i], differ), s = add(p[i], t);
            const Src r = sub(s, carry);
            carry = bor(ult(s, t), band(carry, eq(r, 0)));
            p[i] = r;
        }
        const Src neg = band(differ, sar(p[3], 31));
        carry = neg;
        for (uint32_t i = 0; i < 4; ++i) {
            p[i] = sub(bxor(p[i], neg), carry);
            if (i < 3) carry = band(carry, eq(p[i], 0));
        }
        const Src n = normalize(p, 4);
        const Src zero = eq(p[3], 0), big = sel(swap, c.h, psign);
        const Src sign = band(sel(zero, band(psign, c.h), bxor(big, neg)), kSign);
        const Src low = one_if(bor(p[0], p[1]));
        Pair r = round_pack(sign, sel(zero, static_cast<uint32_t>(-2), sub(e, n)), {p[3], bor(p[2], low)});
        const Src inf = bor(pinf, z.inf);
        const Src nan = bor(bor(bor(x.nan, y.nan), z.nan), bor(band(pinf, inv(pnz)), band(band(pinf, z.inf), differ)));
        r.h = sel(inf, bor(band(sel(pinf, psign, c.h), kSign), kInfHi), r.h);
        return {sel(nan, kNanHi, r.h), sel(inf, 0, r.l)};
    }

    void loop_until_zero(const Src& n) {
        m.emit(Op::kIEq, rdst(n.index, 0x2), swizzled(n, swz_rep(0)), k(0));
        m.emit(Op::kIf, {}, swizzled(n, swz_rep(1)));
        m.emit(Op::kBreak);
        m.emit(Op::kEndIf);
        m.emit(Op::kEndLoop);
    }
    // Remainder in digits of 18 bits, the highest one signed: r = (r << bits) - q * d
    void remainder(Src* r, uint32_t bits, const Src& q, const Src* d) {
        Src carry = k(0);
        for (uint32_t i = 0; i < 3; ++i) {
            const Src t = add(sub(shl(r[i], bits), mul(q, d[i])), carry);
            if (i < 2) carry = sar(t, 18), set(r[i], Op::kAnd, t, k(0x3ffff));
            else set(r[i], Op::kMov, t);
        }
    }
    Src digit(const Src* r, const Src& scale) { // rounded r * scale
        const Src t = f(Op::kMad, f(Op::kI2F, r[1]), kf(0x1p-18f), f(Op::kI2F, r[2]));
        return f(Op::kF2I, f(Op::kRound, f(Op::kMul, t, scale)));
    }
    void split18(const Num& n, Src* d) {
        d[0] = band(n.l, 0x3ffff), d[1] = band(bor(shr(n.l, 18), shl(n.h, 14)), 0x3ffff), d[2] = shr(n.h, 4);
    }

    // Long division with signed digits of 12 bits, estimated in single precision; correctly rounded
    Pair soft_div(const Pair& a, const Pair& b) {
        const Num x = unpack(a), y = unpack(b);
        Src r[3], d[3], init[3];
        split18(x, init), split18(y, d);
        for (uint32_t i = 0; i < 3; ++i) r[i] = var(), set(r[i], Op::kMov, init[i]);
        const Src scale = f(Op::kMul, f(Op::kRcp, f(Op::kMad, f(Op::kI2F, d[1]), kf(0x1p-18f), f(Op::kI2F, d[2]))), kf(4096.0f));
        const Pair v{var(), var()};
        set(v.h, Op::kMov, k(0)), set(v.l, Op::kMov, k(0));
        const Src n = var();
        m.emit(Op::kMov, rdst(n.index, 0x1), k(5));
        m.emit(Op::kLoop);
        const Src q = digit(r, scale);
        remainder(r, 12, q, d);
        const Src lo = shl(v.l, 12);
        set(v.h, Op::kIAdd, bor(shl(v.h, 12), shr(v.l, 20)), sar(q, 31));
        set(v.l, Op::kIAdd, lo, q);
        set(v.h, Op::kISub, v.h, ult(v.l, lo));
        m.emit(Op::kIAdd, rdst(n.index, 0x1), swizzled(n, swz_rep(0)), k(~0u));
        loop_until_zero(n);
        // a * 2^60 / b: one less for a negative remainder, then 3 places up
        const Src neg = sar(r[2], 31), ql = add(v.l, neg), qh = add(v.h, band(neg, eq(v.l, 0)));
        const Src sticky = one_if(bor(bor(r[0], r[1]), r[2]));
        Pair t{bor(shl(qh, 3), shr(ql, 29)), bor(shl(ql, 3), sticky)};
        Src e1 = add(sub(x.e, y.e), 1022);
        normalize1(t, e1);
        const Src inf = bor(x.inf, inv(y.nz)), zero = bor(y.inf, inv(x.nz));
        e1 = sel(zero, static_cast<uint32_t>(-2), sel(inf, 4000, e1));
        Pair o = round_pack(band(bxor(a.h, b.h), kSign), e1, t);
        o.h = sel(bor(bor(x.nan, y.nan), band(inf, zero)), kNanHi, o.h);
        return o;
    }

    // Root in digits of 9 bits after a start value of 18 bits, r = 2^n * (a - s * s); correctly rounded
    Pair soft_sqrt(const Pair& a) {
        const Num x = unpack(a, false);
        const Src odd = band(x.e, 1), one = bxor(odd, k(1));
        const Src h = bor(op(Op::kShl, x.h, one), band(shr(x.l, 31), one)), l = op(Op::kShl, x.l, one); // 1 to 4, 52 places
        const Src est = f(Op::kSqrt, f(Op::kU2F, bor(shl(h, 10), shr(l, 22))));
        const Src s0 = f(Op::kF2I, f(Op::kRound, f(Op::kMul, est, kf(8.0f))));
        Src r[3] = {var(), var(), var()}, d[3];
        set(r[0], Op::kMov, k(0));
        set(r[1], Op::kAnd, shl(l, 2), k(0x3ffff));
        set(r[2], Op::kISub, bor(shl(h, 16), shr(l, 16)), mul(s0, s0));
        d[2] = shl(s0, 1); // twice the root: d[2], c1, c0
        const Src c1 = var(), c0 = var(), n = var();
        const Src scale = f(Op::kMul, f(Op::kRcp, f(Op::kI2F, d[2])), kf(512.0f));
        set(c1, Op::kMov, k(0)), set(c0, Op::kMov, k(0));
        m.emit(Op::kMov, rdst(n.index, 0x1), k(1u << 27)); // the place of the digit
        m.emit(Op::kLoop);
        const Src q = digit(r, scale), place = swizzled(n, swz_rep(0));
        const Src v1 = mul(q, shr(place, 18)), v0 = mul(q, band(place, 0x3ffff));
        d[1] = add(c1, v1), d[0] = add(c0, v0);
        set(c1, Op::kIAdd, d[1], v1), set(c0, Op::kIAdd, d[0], v0);
        remainder(r, 9, q, d);
        m.emit(Op::kUShr, rdst(n.index, 0x1), place, k(9));
        loop_until_zero(n);
        // s0 * 2^45 + c1 / 2 * 2^27 + c0 / 2 * 2^9, the last one less 1 for a negative remainder
        const Src p1 = sar(c1, 1), p0 = add(sar(c0, 1), sar(r[2], 31)), lo = shl(p1, 27), t = add(lo, shl(p0, 9));
        const Src hi = sub(add(add(shl(s0, 13), sar(p1, 5)), sar(p0, 31)), ult(t, lo));
        const Src sticky = one_if(bor(bor(r[0], r[1]), r[2]));
        const Pair o = round_pack(k(0), shr(add(add(x.e, odd), 1020), 1), {hi, bor(t, sticky)}, true);
        // zeros, denormals, negative numbers, infinity, NaN
        const Src normal = ult(add(a.h, -static_cast<int32_t>(kImplicit)), k(kInfHi - kImplicit));
        const Src other = sel(x.nz, sel(lt(a.h, 0), kNanHi, a.h), band(a.h, kSign));
        return {sel(normal, o.h, other), sel(normal, o.l, band(a.l, x.nz))};
    }

    // Two's complement numbers in the order of the doubles; both zeros are 0
    Pair order(const Pair& a) {
        const Src s = sar(a.h, 31), l = sub(bxor(a.l, s), s);
        return {sub(bxor(band(a.h, ~kSign), s), band(s, eq(l, 0))), l};
    }
    Src less(const Pair& a, const Pair& b) {
        const Pair x = order(a), y = order(b);
        return bor(op(Op::kILt, x.h, y.h), band(op(Op::kIEq, x.h, y.h), ult(x.l, y.l)));
    }
    Src is_nan(const Pair& a) { return ult(k(kInfHi), bor(band(a.h, ~kSign), one_if(a.l))); }
    Src soft_compare(Op o, const Pair& a, const Pair& b) {
        if (o == Op::kDLt || o == Op::kDGe) {
            const Src l = less(a, b), nan = bor(is_nan(a), is_nan(b));
            return o == Op::kDLt ? band(l, inv(nan)) : inv(bor(l, nan));
        }
        const Src same = band(op(Op::kIEq, a.h, b.h), op(Op::kIEq, a.l, b.l));
        const Src zeros = eq(bor(shl(bor(a.h, b.h), 1), bor(a.l, b.l)), 0);
        const Src r = band(bor(same, zeros), inv(is_nan(a)));
        return o == Op::kDEq ? r : inv(r);
    }

    // Floor, ceil, trunc and round: add to the magnitude what carries into the integer places, then clear the others
    Pair soft_round(Op o, const Pair& a) {
        const Src e = add(band(shr(a.h, 20), 0x7ff), -1023);
        const Src high = lt(e, 20), big = ge(e, 52), small = lt(e, 0);
        const Src fh = sel(high, op(Op::kUShr, k(kFracHi), e), k(0));
        const Src fl = sel(big, 0, sel(high, ~0u, op(Op::kUShr, k(~0u), add(e, -20))));
        Pair v = a;
        Src tiny = k(0); // result for magnitudes below 1
        const Src sign = band(a.h, kSign);
        if (o == Op::kDFloor || o == Op::kDCeil) {
            const Src s = o == Op::kDFloor ? sar(a.h, 31) : inv(sar(a.h, 31));
            v.l = add(a.l, band(fl, s));
            v.h = sub(add(a.h, band(fh, s)), ult(v.l, a.l));
            tiny = band(band(s, op(Op::kINe, bor(shl(a.h, 1), a.l), k(0))), kOneHi);
        } else if (o == Op::kDRound) {
            // half of the last integer place less one, and one for an odd integer
            const Src last = op(Op::kUShr, sel(lt(e, 21), a.h, a.l), sub(k(20), e));
            const Src half = bor(shr(fl, 1), shl(fh, 31)), x = add(a.l, half), odd = sel(big, 0, band(last, 1));
            v.l = add(x, odd);
            v.h = sub(sub(add(a.h, shr(fh, 1)), ult(x, half)), ult(v.l, odd));
            tiny = band(band(eq(e, ~0u), op(Op::kINe, bor(shl(a.h, 12), a.l), k(0))), kOneHi);
        }
        v.h = band(v.h, inv(fh)), v.l = band(v.l, inv(fl));
        return {sel(small, bor(tiny, sign), v.h), sel(small, 0, v.l)};
    }

    Pair from_float(const Src& s) {
        const Src a = band(s, ~kSign), inf = op(Op::kUGe, a, k(0x7f800000u)), normal = op(Op::kUGe, a, k(0x00800000u));
        const Src h = add(add(shr(a, 3), 0x38000000), band(inf, 0x38000000u));
        return {bor(band(h, normal), band(s, kSign)), band(shl(s, 29), normal)};
    }
    Pair from_int(const Src& s, bool sgn) {
        Src w[1] = {sgn ? op(Op::kIAbs, s) : s};
        const Src zero = eq(w[0], 0);
        const Src n = normalize(w, 1);
        Src h = add(shr(w[0], 11), shl(sub(k(1023 + 31 - 1), n), 20));
        h = sel(zero, 0, h);
        return {sgn ? bor(h, band(s, kSign)) : h, shl(w[0], 21)};
    }
    Src to_float(const Pair& a) {
        const Src x = band(a.h, ~kSign);
        const Src r = bor(shl(add(x, -0x38000000), 3), shr(a.l, 29));
        Src v = sub(r, ult(k(kSign), bor(shl(a.l, 3), band(r, 1))));
        v = sel(op(Op::kUGe, x, k(0x47f00000u)), 0x7f800000u, v);
        v = sel(ult(x, k(0x38100000u)), 0, v);
        return bor(sel(is_nan(a), 0x7fc00000u, v), band(a.h, kSign));
    }
    Src to_int(const Pair& a, bool sgn) {
        const Src v = bor(bor(shl(a.h, 11), shr(a.l, 21)), kSign), neg = sar(a.h, 31);
        const Src right = sub(k(1023 + 31), band(shr(a.h, 20), 0x7ff));
        Src r = sel(ge(right, 32), 0, op(Op::kUShr, v, right));
        if (!sgn) return band(sel(lt(right, 0), ~0u, r), inv(neg));
        r = sel(lt(right, 1), sub(k(0x7fffffffu), neg), r);
        return sub(bxor(r, neg), neg);
    }
    Pair sign_of(const Pair& a) {
        const Src nz = op(Op::kINe, bor(shl(a.h, 1), a.l), k(0));
        return {bor(band(nz, kOneHi), band(a.h, kSign)), k(0)};
    }
    Pair soft_sat(const Pair& a) {
        const Src out = bor(lt(a.h, 0), ge(a.h, kOneHi));
        return {op(Op::kIMax, op(Op::kIMin, a.h, k(kOneHi)), k(0)), sel(out, 0, a.l)};
    }

    // Doubles in registers, results of hardware operations or of others that are lowered in turn
    Src D(Op o, const Src& a, const Src& b = {}, const Src& c = {}, bool exact = false) {
        Inst i;
        i.op = o, i.dst = rdst(m.temp(), mask), i.src[0] = a, i.src[1] = b, i.src[2] = c, i.exact = exact;
        lower(i);
        return rsrc(i.dst.index);
    }
    Src mad(const Src& a, const Src& b, const Src& c) { return D(has(Op::kDFma) ? Op::kDFma : Op::kDMad, a, b, c); }
    Src less_than(const Src& a, const Src& b) { return has(Op::kDLt) ? D(Op::kDLt, a, b) : less(load(a), load(b)); }
    Src kd(uint32_t h, uint32_t l = 0) {
        for (uint32_t i = imm0; i < m.imm.size(); i += 4)
            if (m.imm[i] == l && m.imm[i + 1] == h && m.imm[i + 2] == l && m.imm[i + 3] == h) return msrc(i / 4);
        return msrc(m.imm_u(l, h, l, h));
    }
    Src dsel(const Src& c, const Src& a, const Src& b) {
        const Src x = interleave(load(a)), y = interleave(load(b));
        const uint32_t t = m.temp();
        m.emit(Op::kSel, rdst(t, double_words(mask)), swizzled(c, swz(0, 0, 1, 1)), x, y);
        return rsrc(t);
    }
    // Words of a double as one operand
    Src interleave(const Pair& p) {
        if (p.l.file != p.h.file || p.l.index != p.h.index || p.l.buf != p.h.buf) return join(p);
        Src s = p.l;
        s.swizzle = swz(swz_comp(p.l.swizzle, 0), swz_comp(p.h.swizzle, 0), swz_comp(p.l.swizzle, 1), swz_comp(p.h.swizzle, 1));
        return s;
    }

    // a / b, or 1 / b, on the mantissas: a start value in single precision and two Newton steps
    Src newton_div(const Src* a, const Src& b) {
        const Pair y = load(b), x = a ? load(*a) : Pair{k(kOneHi), k(0)};
        auto special = [&](const Src& e) { return op(Op::kUGe, add(e, -1), k(0x7fe)); };
        auto mantissa = [&](const Pair& p, const Src& sp) { return join({sel(sp, p.h, bor(band(p.h, kSign | kFracHi), kOneHi)), p.l}); };
        const Src ey = band(shr(y.h, 20), 0x7ff), sy = special(ey), d = mantissa(y, sy);
        const Src start = f(Op::kRcp, D(Op::kD2F, d)), one = kd(kOneHi);
        Src v = D(Op::kF2D, start), sp = sy, other = v;
        for (uint32_t i = 0; i < 2; ++i) v = mad(v, mad(neg(d), v, one), v);
        Src ex = k(1023);
        if (a) {
            ex = band(shr(x.h, 20), 0x7ff);
            const Src sx = special(ex), n = mantissa(x, sx), q = D(Op::kDMul, n, v);
            v = mad(mad(neg(d), q, n), v, q);
            sp = bor(sx, sy), other = D(Op::kF2D, f(Op::kMul, D(Op::kD2F, n), start));
        }
        // two factors, as the power of two may be no double
        const Src p = sub(ex, ey), p1 = sar(p, 1);
        v = D(Op::kDMul, v, join({shl(add(p1, 1023), 20), k(0)}));
        v = D(Op::kDMul, v, join({shl(add(sub(p, p1), 1023), 20), k(0)}));
        return dsel(sp, other, v);
    }
    Src newton_root(Op o, const Src& a) {
        const Pair x = load(a);
        const Src t = add(x.h, -static_cast<int32_t>(kImplicit)), positive = ult(t, k(kInfHi - kImplicit));
        const Src normal = ult(band(t, ~kSign), k(kInfHi - kImplicit)); // the single precision root of a negative one is a NaN
        // 0.5 to 2, with the parity of the exponent
        const Src h = sel(normal, add(band(x.h, 0x801fffff), 0x3fe00000), x.h), n = join({h, x.l});
        const Src single = D(Op::kD2F, n), half = kd(0x3fe00000);
        Src y = D(Op::kF2D, f(Op::kRsq, single)), v = y, other = y;
        if (o == Op::kDSqrt) {
            v = D(Op::kDMul, n, y), y = D(Op::kDMul, y, half);
            const Src r = mad(neg(v), y, half);
            v = mad(v, r, v), y = mad(y, r, y);
            v = mad(mad(neg(v), v, n), y, v);
            other = D(Op::kF2D, f(Op::kSqrt, single));
        } else {
            for (uint32_t i = 0; i < 2; ++i) {
                const Src r = mad(neg(D(Op::kDMul, n, v)), v, kd(kOneHi));
                v = mad(D(Op::kDMul, v, half), r, v);
            }
        }
        const Src p = sar(sub(x.h, h), 1);
        const Pair r = load(v);
        return dsel(positive, join({o == Op::kDSqrt ? add(r.h, p) : sub(r.h, p), r.l}), other);
    }
    // Adding 2^52 rounds to an integer, half to even
    Src add_round(Op o, const Src& a) {
        const bool trunc = o == Op::kDTrunc;
        const Pair x = load(a);
        const Src mag = abs(a), sign = band(x.h, kSign), small = ult(band(x.h, ~kSign), k(0x43300000));
        const auto signed_small = [&](const Src& d) {
            const Pair r = load(d);
            return join({sel(small, bor(r.h, sign), x.h), sel(small, r.l, x.l)});
        };
        Src v = D(Op::kDAdd, D(Op::kDAdd, mag, kd(0x43300000), {}, true), kd(0xc3300000), {}, true);
        if (!trunc) v = signed_small(v);
        if (o == Op::kDRound) return v;
        const Src src = trunc ? mag : a, off = D(Op::kDAdd, v, kd(o == Op::kDCeil ? kOneHi : kOneHi | kSign));
        v = dsel(o == Op::kDCeil ? less_than(v, src) : less_than(src, v), off, v);
        if (trunc) return signed_small(v);
        if (o == Op::kDFloor) return v;
        const Pair r = load(v);
        return join({bor(r.h, sign), r.l});
    }

    // Operations whose integer code is larger than a loop around it
    bool large(Op o) const {
        switch (o) {
        case Op::kDAdd: case Op::kDMul: case Op::kDMad: case Op::kDFma: return !has(o);
        case Op::kDDiv: case Op::kDRcp: case Op::kDSqrt: case Op::kDRsq: return !has(o) && !arith();
        case Op::kDFract: return !has(o) && !has(Op::kDAdd);
        default: return false;
        }
    }
    // Double 1, then double 0: the operands move down in their registers, the results up
    void loop_over(const Inst& in) {
        const uint32_t res = m.temp(), step = m.temp();
        const Src n = var();
        Inst i = in;
        i.dst = rdst(step, 1), i.dst.sat = in.dst.sat;
        for (uint8_t s = 0; s < op_info(in.op).srcs; ++s) {
            Src t = in.src[s];
            t.neg = t.abs = false, t.swizzle = double_swizzle(swz(swz_comp(t.swizzle, 1), swz_comp(t.swizzle, 0), 0, 0));
            i.src[s].file = File::kTemp, i.src[s].index = m.temp(), i.src[s].buf = 0, i.src[s].rel = kNoRel, i.src[s].swizzle = kSwzId;
            m.emit(Op::kMov, rdst(i.src[s].index), t);
        }
        m.emit(Op::kMov, rdst(res), k(0));
        m.emit(Op::kMov, rdst(n.index, 0x1), k(2));
        m.emit(Op::kLoop);
        lower(i);
        m.emit(Op::kMov, rdst(res, 0xc), rsrc(res, swz(0, 1, 0, 1)));
        m.emit(Op::kMov, rdst(res, 0x3), rsrc(step));
        for (uint8_t s = 0; s < op_info(in.op).srcs; ++s) m.emit(Op::kMov, rdst(i.src[s].index, 0x3), rsrc(i.src[s].index, swz(2, 3, 2, 3)));
        m.emit(Op::kIAdd, rdst(n.index, 0x1), swizzled(n, swz_rep(0)), k(~0u));
        loop_until_zero(n);
        Dst d = in.dst;
        d.mask = kMaskAll, d.sat = false;
        m.emit(Op::kMov, d, rsrc(res));
    }

    void lower(const Inst& in);
};

void Lower::lower(const Inst& in) {
    if (!is_double(in.op) || has(in.op)) {
        m.code.push(in);
        return;
    }
    if (in_turn && in.dst.mask == 3 && large(in.op)) return loop_over(in);
    mask = in.dst.mask;
    const Src& a = in.src[0];
    const Src& b = in.src[1];
    Src words, reg; // a 32-bit result, or a double in a register instead of p
    Pair p;
    switch (in.op) {
    case Op::kDAdd: p = soft_add(load(a), load(b)); break;
    case Op::kDMul: p = soft_mul(load(a), load(b)); break;
    case Op::kDMad: reg = D(Op::kDAdd, D(Op::kDMul, a, b), in.src[2]); break;
    case Op::kDFma: p = soft_fma(load(a), load(b), load(in.src[2])); break;
    case Op::kDDiv:
        if (arith()) reg = newton_div(&a, b);
        else p = soft_div(load(a), load(b));
        break;
    case Op::kDRcp:
        if (arith()) reg = newton_div(nullptr, a);
        else p = soft_div({k(kOneHi), k(0)}, load(a));
        break;
    case Op::kDSqrt:
        if (arith()) reg = newton_root(in.op, a);
        else p = soft_sqrt(load(a));
        break;
    case Op::kDRsq:
        if (arith()) reg = newton_root(in.op, a);
        else p = soft_div({k(kOneHi), k(0)}, soft_sqrt(load(a)));
        break;
    case Op::kDMin:
    case Op::kDMax: reg = dsel(in.op == Op::kDMin ? less_than(b, a) : less_than(a, b), b, a); break;
    case Op::kDFloor:
    case Op::kDCeil:
    case Op::kDTrunc:
    case Op::kDRound:
        if (has(Op::kDAdd)) reg = add_round(in.op, a);
        else p = soft_round(in.op, load(a));
        break;
    case Op::kDFract: { // the difference may round to 1
        p = load(D(Op::kDAdd, a, neg(D(Op::kDFloor, a))));
        const Src one = eq(p.h, kOneHi);
        p = {sel(one, kOneHi - 1, p.h), sel(one, ~0u, p.l)};
        break;
    }
    case Op::kDSign: p = sign_of(load(a)); break;
    case Op::kF2D: p = from_float(load32(a)); break;
    case Op::kI2D:
    case Op::kU2D:
        if (has(Op::kDAdd)) { // the low word of 2^52 + x
            const bool sgn = in.op == Op::kI2D;
            const Src w = load32(a);
            reg = D(Op::kDAdd, join({k(0x43300000), sgn ? bxor(w, k(kSign)) : w}), kd(0xc3300000, sgn ? kSign : 0), {}, true);
        } else {
            p = from_int(load32(a), in.op == Op::kI2D);
        }
        break;
    case Op::kDLt:
    case Op::kDGe:
    case Op::kDEq:
    case Op::kDNe: words = soft_compare(in.op, load(a), load(b)); break;
    case Op::kD2F: words = to_float(load(a)); break;
    case Op::kD2I:
    case Op::kD2U: words = to_int(load(a), in.op == Op::kD2I); break;
    default: break;
    }
    Dst d = in.dst;
    d.sat = false;
    if (!double_result(in.op)) {
        m.emit(Op::kMov, d, words);
        return;
    }
    if (in.dst.sat && has(Op::kDAdd)) {
        if (reg.file == File::kNone) reg = join(p);
        m.emit(Op::kDAdd, in.dst, reg, kd(kSign));
        return;
    }
    if (in.dst.sat) p = soft_sat(reg.file == File::kNone ? p : load(reg)), reg = {};
    if (d.rel != kNoRel && reg.file == File::kNone) reg = join(p); // the index may be in the array
    d.mask = double_words(mask);
    if (reg.file != File::kNone) m.emit(Op::kMov, d, reg);
    else put(d, p);
}

} // namespace

bool lower_doubles(const Module& in, uint32_t native, Module& out, bool in_turn) {
    if (!out.copy_header(in)) return false;
    out.code.clear();
    Lower l{out, native, static_cast<uint32_t>(in.imm.size()), in_turn};
    for (const Inst& i : in.code) l.lower(i);
    return !out.failed();
}

} // namespace gpu::shader
