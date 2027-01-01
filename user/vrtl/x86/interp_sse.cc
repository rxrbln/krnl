// vrtl: baseline SSE/SSE2 emulation for x86-64 software execution
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "interp.h"

#include "abi/endian.h"
#include "libc/math.h"
#include "libc/string.h"
#include "x86_alu.h"

namespace vrtl {

using namespace hw;

namespace {

// Lanes from the lowest bits up in two 64-bit halves of the host's byte order
template <class T, uint32_t N> struct Lanes {
    using Lane [[gnu::may_alias]] = T; // the same bytes as lanes of other types
    Lane v[N];
    static constexpr uint32_t at(uint32_t i) { return abi::is_big_endian() ? i ^ (8u / sizeof(T) - 1u) : i; }
    Lane& operator[](uint32_t i) { return v[at(i)]; }
    const Lane& operator[](uint32_t i) const { return v[at(i)]; }
};

union Xmm {
    Lanes<uint64_t, 2> u64;
    Lanes<int64_t, 2> i64;
    Lanes<uint32_t, 4> u32;
    Lanes<int32_t, 4> i32;
    Lanes<uint16_t, 8> u16;
    Lanes<int16_t, 8> i16;
    Lanes<uint8_t, 16> u8;
    Lanes<int8_t, 16> i8;
    Lanes<float, 4> f32;
    Lanes<double, 2> f64;
};

static_assert(sizeof(Xmm) == 16);

bool fcmp_pred(uint32_t pred, double a, double b) {
    const bool un = (a != a) || (b != b);
    switch (pred & 7u) {
    case 0: return !un && a == b;
    case 1: return !un && a < b;
    case 2: return !un && a <= b;
    case 3: return un;
    case 4: return un || a != b;
    case 5: return un || !(a < b);
    case 6: return un || !(a <= b);
    default: return !un;
    }
}

uint64_t quiet(double v) {
    uint64_t b = 0;
    memcpy(&b, &v, 8);
    return b | 0x0008000000000000ull;
}
uint64_t quiet(float v) {
    uint32_t b = 0;
    memcpy(&b, &v, 4);
    return static_cast<uint64_t>(b & 0x80000000u) << 32 | 0x7FF8000000000000ull | static_cast<uint64_t>(b & 0x7FFFFFu) << 29;
}

// r or, where that is a NaN, x86's whatever the host makes: the first operand that is one, quiet, else the negative default
template <class R, class T> R result(R r, T a, T b) {
    if (r == r) return r;
    const uint64_t q = a != a ? quiet(a) : b != b ? quiet(b) : 0xFFF8000000000000ull;
    const uint32_t s = static_cast<uint32_t>(q >> 32 & 0x80000000u) | 0x7F800000u | static_cast<uint32_t>(q >> 29 & 0x7FFFFFu);
    if constexpr (sizeof(R) == 8) memcpy(&r, &q, 8);
    else memcpy(&r, &s, 4);
    return r;
}

template <class T> T fbin(uint32_t op, T a, T b) {
    switch (op) {
    case 0x58: return result<T>(a + b, a, b);
    case 0x59: return result<T>(a * b, a, b);
    case 0x5C: return result<T>(a - b, a, b);
    default: return result<T>(a / b, a, b);
    }
}
template <class T> T add(T a, T b) { return fbin(0x58, a, b); }
template <class T> bool fpick(uint32_t op, T a, T b) { return op == 0x5D ? a < b : a > b; }

template <class R, class T> R to(T v) { return result(static_cast<R>(v), v, v); }
double root(double v) { return result(sqrt(v), v, v); }
float root(float v) { return result(static_cast<float>(sqrt(static_cast<double>(v))), v, v); }
float rcp(float v) { return result(1.0f / v, v, v); }
float rsqrt(float v) { return result(static_cast<float>(1.0 / sqrt(static_cast<double>(v))), v, v); }

double round_fp(double v, uint32_t rc) {
    if (v != v || v == 0.0) return v;
    const double av = v < 0.0 ? -v : v;
    if (av >= 4503599627370496.0) return v;
    double r = 0.0;
    switch (rc & 3u) {
    case 0: { // round to nearest even
        const double f = floor(v);
        const double diff = v - f;
        if (diff > 0.5) r = f + 1.0;
        else if (diff < 0.5) r = f;
        else r = (static_cast<int64_t>(f) & 1) == 0 ? f : f + 1.0;
        break;
    }
    case 1: r = floor(v); break;
    case 2: r = ceil(v); break;
    default: r = v < 0.0 ? ceil(v) : floor(v); break;
    }
    if (r == 0.0 && v < 0.0) return -0.0;
    return r;
}

float round_fp32(float v, uint32_t rc) {
    return (v != v || v == 0.0f) ? v : static_cast<float>(round_fp(static_cast<double>(v), rc));
}

int64_t round_nearest_i64(double v, uint32_t rc) {
    if (v != v) return INT64_MIN;
    const double r = round_fp(v, rc);
    if (r != r || r >= 9223372036854775808.0 || r < -9223372036854775808.0) return INT64_MIN;
    return static_cast<int64_t>(r);
}

int32_t round_nearest_i32(double v, uint32_t rc) {
    if (v != v) return INT32_MIN;
    const double r = round_fp(v, rc);
    if (r != r || r >= 2147483648.0 || r < -2147483648.0) return INT32_MIN;
    return static_cast<int32_t>(r);
}

int64_t trunc_i64(double v) {
    if (v != v || v >= 9223372036854775808.0 || v < -9223372036854775808.0) return INT64_MIN;
    return static_cast<int64_t>(v);
}

int32_t trunc_i32(double v) {
    if (v != v || v >= 2147483648.0 || v < -2147483648.0) return INT32_MIN;
    return static_cast<int32_t>(v);
}

template <class T> T clamp_s(int64_t v, int64_t lo, int64_t hi) {
    return static_cast<T>(v < lo ? lo : v > hi ? hi : v);
}

} // namespace

bool Interpreter::step_sse(const Insn& in) {
    const uint32_t op = in.op & 0xFFu;
    const uint64_t next = _g.rip + in.len;
    const bool f3 = in.rep == 0xF3, f2 = in.rep == 0xF2, p66 = in.p66 && !f3 && !f2;
    const bool is_mmx = !p66 && !f2 && !f3 &&
                        (op == 0x77 || (op >= 0x60 && op <= 0x76) || op == 0x7E || op == 0x7F || op == 0xC4 || op == 0xC5 ||
                         (op >= 0xD1 && op <= 0xFF && op != 0xD6 && op != 0xE6 && op != 0xF0));
    if (is_mmx && (_g.cr0 & kCr0Ne) && _x87.unmasked_error()) return raise_fault(kVecMf);
    const uint32_t r = is_mmx ? (in.reg & 7u) : (in.reg & 15u), rm = is_mmx ? (in.rm & 7u) : (in.rm & 15u);
    const bool mem = in.mod != 3;

    auto rd_xmm = [&](uint32_t idx) -> Xmm {
        Xmm x{};
        if (is_mmx) {
            x.u64[0] = _x87.mm(idx);
        } else {
            x.u64[0] = _sse.xmm[idx][0], x.u64[1] = _sse.xmm[idx][1];
        }
        return x;
    };
    auto wr_xmm = [&](uint32_t idx, const Xmm& x) {
        if (is_mmx) _x87.set_mm(idx, x.u64[0]);
        else _sse.xmm[idx][0] = x.u64[0], _sse.xmm[idx][1] = x.u64[1];
    };
    auto ld128 = [&](bool aligned = true) -> Xmm {
        if (!mem) return rd_xmm(rm);
        Xmm x{};
        if (is_mmx) {
            x.u64[0] = load(linear(in.seg, offset(in), 8, false), 8);
            return x;
        }
        const uint64_t va = linear(in.seg, offset(in), 16, false);
        if (!_ok) return x;
        if (aligned && (va & 15u) != 0) {
            _ok = false;
            raise_fault(kVecGp, true, 0);
            return x;
        }
        const uint64_t va2 = _mode == 8 ? (va + 8u) : ((va + 8u) & 0xFFFFFFFFu);
        x.u64[0] = load(va, 8), x.u64[1] = load(va2, 8);
        return x;
    };
    auto st128 = [&](const Xmm& x, bool aligned = true) {
        if (!mem) return wr_xmm(rm, x);
        if (is_mmx) {
            store(linear(in.seg, offset(in), 8, true), 8, x.u64[0]);
            return;
        }
        const uint64_t va = linear(in.seg, offset(in), 16, true);
        if (!_ok) return;
        if (aligned && (va & 15u) != 0) {
            _ok = false;
            raise_fault(kVecGp, true, 0);
            return;
        }
        const uint64_t va2 = _mode == 8 ? (va + 8u) : ((va + 8u) & 0xFFFFFFFFu);
        const uint64_t end_va = _mode == 8 ? (va + 15u) : ((va + 15u) & 0xFFFFFFFFu);
        if (_linux_user) {
            if (!user_ptr(va, 16u)) {
                _access_fault = true;
                _access_write = true;
                _access_address = static_cast<uint32_t>(va);
                _ok = false;
                return;
            }
        } else if ((va & 0xFFFu) + 16u > 4096u && (!page(va, true) || !page(end_va, true))) {
            return;
        }
        store(va, 8, x.u64[0]), store(va2, 8, x.u64[1]);
    };
    auto ld64 = [&]() -> uint64_t {
        if (!mem) return is_mmx ? _x87.mm(rm) : _sse.xmm[rm][0];
        return load(linear(in.seg, offset(in), 8, false), 8);
    };
    auto ld32 = [&]() -> uint32_t {
        if (!mem) return static_cast<uint32_t>(_sse.xmm[rm][0]);
        return static_cast<uint32_t>(load(linear(in.seg, offset(in), 4, false), 4));
    };

    switch (op) {
    case 0x77: _x87.emms(); break; // EMMS

    case 0x10: // MOVUPS / MOVUPD / MOVSS / MOVSD (load)
    case 0x28: { // MOVAPS / MOVAPD (load)
        if (op == 0x28 && (f2 || f3)) return false;
        if (f3) {
            const uint32_t v = ld32();
            if (!_ok) return false;
            Xmm d = mem ? Xmm{} : rd_xmm(r);
            d.u32[0] = v;
            wr_xmm(r, d);
        } else if (f2) {
            const uint64_t v = ld64();
            if (!_ok) return false;
            Xmm d = mem ? Xmm{} : rd_xmm(r);
            d.u64[0] = v;
            wr_xmm(r, d);
        } else {
            const Xmm s = ld128(op == 0x28);
            if (!_ok) return false;
            wr_xmm(r, s);
        }
        break;
    }
    case 0x11: // MOVUPS / MOVUPD / MOVSS / MOVSD (store)
    case 0x29: // MOVAPS / MOVAPD (store)
    case 0x2B: { // MOVNTPS / MOVNTPD
        if ((op == 0x29 || op == 0x2B) && (f2 || f3)) return false;
        if (op == 0x2B && !mem) return false;
        const Xmm s = rd_xmm(r);
        if (f3) {
            if (mem) store(linear(in.seg, offset(in), 4, true), 4, s.u32[0]);
            else {
                Xmm d = rd_xmm(rm);
                d.u32[0] = s.u32[0];
                wr_xmm(rm, d);
            }
        } else if (f2) {
            if (mem) store(linear(in.seg, offset(in), 8, true), 8, s.u64[0]);
            else {
                Xmm d = rd_xmm(rm);
                d.u64[0] = s.u64[0];
                wr_xmm(rm, d);
            }
        } else {
            st128(s, op != 0x11);
        }
        break;
    }
    case 0x12: { // MOVLPS / MOVLPD / MOVHLPS / MOVDDUP (F2) / MOVSLDUP (F3)
        if (f2) {
            const uint64_t v = ld64();
            if (!_ok) return false;
            Xmm d{};
            d.u64[0] = d.u64[1] = v;
            wr_xmm(r, d);
        } else if (f3) {
            const Xmm s = ld128();
            if (!_ok) return false;
            Xmm d{};
            d.u32[0] = d.u32[1] = s.u32[0], d.u32[2] = d.u32[3] = s.u32[2];
            wr_xmm(r, d);
        } else {
            Xmm d = rd_xmm(r);
            if (mem) d.u64[0] = ld64();
            else d.u64[0] = _sse.xmm[rm][1];
            if (!_ok) return false;
            wr_xmm(r, d);
        }
        break;
    }
    case 0x13: // MOVLPS / MOVLPD store
        if (!mem) return false;
        store(linear(in.seg, offset(in), 8, true), 8, _sse.xmm[r][0]);
        break;
    case 0x14: case 0x15: { // UNPCKLPS/D, UNPCKHPS/D
        if (f2 || f3) return false;
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        if (p66) {
            const uint32_t k = op == 0x14 ? 0u : 1u;
            d.u64[0] = a.u64[k], d.u64[1] = b.u64[k];
        } else {
            const uint32_t k = op == 0x14 ? 0u : 2u;
            d.u32[0] = a.u32[k], d.u32[1] = b.u32[k], d.u32[2] = a.u32[k + 1u], d.u32[3] = b.u32[k + 1u];
        }
        wr_xmm(r, d);
        break;
    }
    case 0x16: { // MOVHPS / MOVHPD / MOVLHPS / MOVSHDUP (F3)
        if (f3) {
            const Xmm s = ld128();
            if (!_ok) return false;
            Xmm d{};
            d.u32[0] = d.u32[1] = s.u32[1], d.u32[2] = d.u32[3] = s.u32[3];
            wr_xmm(r, d);
        } else {
            Xmm d = rd_xmm(r);
            d.u64[1] = ld64();
            if (!_ok) return false;
            wr_xmm(r, d);
        }
        break;
    }
    case 0x17: // MOVHPS / MOVHPD store
        if (!mem) return false;
        store(linear(in.seg, offset(in), 8, true), 8, _sse.xmm[r][1]);
        break;

    case 0x2A: { // CVTSI2SS (F3) / CVTSI2SD (F2)
        const uint32_t bytes = in.size == 8 ? 8u : 4u;
        const uint64_t raw = get(operand(in, bytes, false), bytes, in.rex);
        if (!_ok) return false;
        const int64_t iv = bytes == 8 ? static_cast<int64_t>(raw) : static_cast<int32_t>(raw);
        Xmm d = rd_xmm(r);
        if (f3) d.f32[0] = static_cast<float>(iv);
        else if (f2) d.f64[0] = static_cast<double>(iv);
        else return false;
        wr_xmm(r, d);
        break;
    }
    case 0x2C: case 0x2D: { // CVTTSS2SI / CVTTSD2SI / CVTSS2SI / CVTSD2SI
        const uint32_t bytes = in.size == 8 ? 8u : 4u;
        double v = 0;
        if (f3) {
            const uint32_t raw = ld32();
            if (!_ok) return false;
            float f = 0;
            memcpy(&f, &raw, 4);
            v = f;
        } else if (f2) {
            const uint64_t raw = ld64();
            if (!_ok) return false;
            memcpy(&v, &raw, 8);
        } else {
            return false;
        }
        const uint32_t rc = (_sse.mxcsr >> 13) & 3u;
        const uint64_t res = op == 0x2C
            ? (bytes == 8 ? static_cast<uint64_t>(trunc_i64(v)) : static_cast<uint64_t>(static_cast<uint32_t>(trunc_i32(v))))
            : (bytes == 8 ? static_cast<uint64_t>(round_nearest_i64(v, rc)) : static_cast<uint64_t>(static_cast<uint32_t>(round_nearest_i32(v, rc))));
        set_reg(in.reg, bytes, in.rex, res);
        break;
    }
    case 0x2E: case 0x2F: { // UCOMISS/D, COMISS/D
        if (f2 || f3) return false;
        double a = 0, b = 0;
        const Xmm xa = rd_xmm(r);
        if (p66) {
            a = xa.f64[0];
            const uint64_t raw = ld64();
            if (!_ok) return false;
            memcpy(&b, &raw, 8);
        } else {
            a = xa.f32[0];
            const uint32_t raw = ld32();
            if (!_ok) return false;
            float f = 0;
            memcpy(&f, &raw, 4);
            b = f;
        }
        uint64_t f = 0;
        if (a != a || b != b) f = kEflagsZf | kEflagsPf | kEflagsCf;
        else if (a == b) f = kEflagsZf;
        else if (a < b) f = kEflagsCf;
        _g.rflags = (_g.rflags & ~Alu::kAll) | f;
        break;
    }

    case 0x50: { // MOVMSKPS / MOVMSKPD
        if (mem) return false;
        const Xmm s = rd_xmm(rm);
        uint32_t m = 0;
        if (p66) {
            if (s.u64[0] >> 63) m |= 1u;
            if (s.u64[1] >> 63) m |= 2u;
        } else {
            for (uint32_t i = 0; i < 4; ++i)
                if (s.u32[i] >> 31) m |= 1u << i;
        }
        set_reg(in.reg, 4, in.rex, m);
        break;
    }
    case 0x51: { // SQRTPS / SQRTPD / SQRTSS / SQRTSD
        Xmm d = rd_xmm(r);
        if (f3) {
            const uint32_t raw = ld32();
            if (!_ok) return false;
            float f = 0;
            memcpy(&f, &raw, 4);
            d.f32[0] = root(f);
        } else if (f2) {
            const uint64_t raw = ld64();
            if (!_ok) return false;
            double v = 0;
            memcpy(&v, &raw, 8);
            d.f64[0] = root(v);
        } else {
            const Xmm s = ld128();
            if (!_ok) return false;
            if (p66) {
                d.f64[0] = root(s.f64[0]), d.f64[1] = root(s.f64[1]);
            } else {
                for (uint32_t i = 0; i < 4; ++i) d.f32[i] = root(s.f32[i]);
            }
        }
        wr_xmm(r, d);
        break;
    }
    case 0x52: case 0x53: { // RSQRTPS / RSQRTSS (52), RCPPS / RCPSS (53)
        if (p66 || f2) return false;
        Xmm d = rd_xmm(r);
        if (f3) {
            const uint32_t raw = ld32();
            if (!_ok) return false;
            float f = 0;
            memcpy(&f, &raw, 4);
            d.f32[0] = op == 0x52 ? rsqrt(f) : rcp(f);
        } else {
            const Xmm s = ld128();
            if (!_ok) return false;
            for (uint32_t i = 0; i < 4; ++i) d.f32[i] = op == 0x52 ? rsqrt(s.f32[i]) : rcp(s.f32[i]);
        }
        wr_xmm(r, d);
        break;
    }
    case 0x54: case 0x55: case 0x56: case 0x57: { // AND / ANDN / OR / XOR PS/PD
        if (f2 || f3) return false;
        Xmm a = rd_xmm(r);
        const Xmm b = ld128();
        if (!_ok) return false;
        for (uint32_t i = 0; i < 2; ++i) {
            if (op == 0x54) a.u64[i] &= b.u64[i];
            else if (op == 0x55) a.u64[i] = ~a.u64[i] & b.u64[i];
            else if (op == 0x56) a.u64[i] |= b.u64[i];
            else a.u64[i] ^= b.u64[i];
        }
        wr_xmm(r, a);
        break;
    }
    case 0x58: case 0x59: case 0x5C: case 0x5D: case 0x5E: case 0x5F: { // ADD / MUL / SUB / MIN / DIV / MAX
        const bool wide = p66 || f2, pick = op == 0x5D || op == 0x5F;
        Xmm d = rd_xmm(r), s{};
        if (f3) s.u32[0] = ld32();
        else if (f2) s.u64[0] = ld64();
        else s = ld128();
        if (!_ok) return false;
        const uint32_t lanes = f2 || f3 ? 1u : p66 ? 2u : 4u;
        if (pick) { // the second operand's bits unless the first compares: chosen apart, as words, or a compiler moves them in x87 registers
            uint32_t second = 0;
            for (uint32_t i = 0; i < lanes; ++i)
                if (!(wide ? fpick(op, d.f64[i], s.f64[i]) : fpick(op, d.f32[i], s.f32[i]))) second |= (wide ? 3u : 1u) << i * (wide ? 2u : 1u);
            Xmm to = rd_xmm(r);
            for (uint32_t i = 0; i < 4; ++i)
                if (second >> i & 1u) to.u32[i] = s.u32[i];
            wr_xmm(r, to);
            break;
        }
        for (uint32_t i = 0; i < lanes; ++i) {
            if (wide) d.f64[i] = fbin(op, d.f64[i], s.f64[i]);
            else d.f32[i] = fbin(op, d.f32[i], s.f32[i]);
        }
        wr_xmm(r, d);
        break;
    }
    case 0x5A: { // CVTPS2PD / CVTPD2PS / CVTSS2SD / CVTSD2SS
        Xmm d = rd_xmm(r);
        if (f3) {
            const uint32_t raw = ld32();
            if (!_ok) return false;
            float f = 0;
            memcpy(&f, &raw, 4);
            d.f64[0] = to<double>(f);
        } else if (f2) {
            const uint64_t raw = ld64();
            if (!_ok) return false;
            double v = 0;
            memcpy(&v, &raw, 8);
            d.f32[0] = to<float>(v);
        } else if (p66) {
            const Xmm s = ld128();
            if (!_ok) return false;
            d = Xmm{};
            d.f32[0] = to<float>(s.f64[0]), d.f32[1] = to<float>(s.f64[1]);
        } else {
            const uint64_t raw = ld64();
            if (!_ok) return false;
            Xmm s{};
            s.u64[0] = raw;
            d.f64[0] = to<double>(s.f32[0]), d.f64[1] = to<double>(s.f32[1]);
        }
        wr_xmm(r, d);
        break;
    }
    case 0x5B: { // CVTDQ2PS / CVTPS2DQ / CVTTPS2DQ
        if (f2) return false;
        const Xmm s = ld128();
        if (!_ok) return false;
        Xmm d{};
        if (f3) {
            for (uint32_t i = 0; i < 4; ++i) d.i32[i] = trunc_i32(s.f32[i]);
        } else if (p66) {
            const uint32_t rc = (_sse.mxcsr >> 13) & 3u;
            for (uint32_t i = 0; i < 4; ++i) d.i32[i] = round_nearest_i32(s.f32[i], rc);
        } else {
            for (uint32_t i = 0; i < 4; ++i) d.f32[i] = static_cast<float>(s.i32[i]);
        }
        wr_xmm(r, d);
        break;
    }

    case 0x60: case 0x61: case 0x62: case 0x6C:
    case 0x68: case 0x69: case 0x6A: case 0x6D: { // PUNPCKL/H BW/WD/DQ/QDQ
        const Xmm a = rd_xmm(r);
        Xmm b{};
        if (is_mmx && (op == 0x60 || op == 0x61 || op == 0x62)) {
            b.u32[0] = mem ? static_cast<uint32_t>(load(linear(in.seg, offset(in), 4, false), 4)) : static_cast<uint32_t>(_x87.mm(rm));
        } else {
            b = ld128();
        }
        if (!_ok) return false;
        Xmm d{};
        const bool hi = op == 0x68 || op == 0x69 || op == 0x6A || op == 0x6D;
        const uint32_t base = is_mmx ? (hi ? 4u : 0u) : (hi ? 8u : 0u);
        if (op == 0x60 || op == 0x68) {
            const uint32_t n = is_mmx ? 4u : 8u;
            for (uint32_t i = 0; i < n; ++i) d.u8[2 * i] = a.u8[i + base], d.u8[2 * i + 1] = b.u8[i + base];
        } else if (op == 0x61 || op == 0x69) {
            const uint32_t n = is_mmx ? 2u : 4u, hb = base >> 1;
            for (uint32_t i = 0; i < n; ++i) d.u16[2 * i] = a.u16[i + hb], d.u16[2 * i + 1] = b.u16[i + hb];
        } else if (op == 0x62 || op == 0x6A) {
            const uint32_t n = is_mmx ? 1u : 2u, hb = base >> 2;
            for (uint32_t i = 0; i < n; ++i) d.u32[2 * i] = a.u32[i + hb], d.u32[2 * i + 1] = b.u32[i + hb];
        } else {
            if (is_mmx) return false;
            d.u64[0] = a.u64[hi ? 1 : 0], d.u64[1] = b.u64[hi ? 1 : 0];
        }
        wr_xmm(r, d);
        break;
    }
    case 0x63: case 0x67: case 0x6B: { // PACKSSWB / PACKUSWB / PACKSSDW
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        const uint32_t nw = is_mmx ? 4u : 8u, nd = is_mmx ? 2u : 4u;
        if (op == 0x63) {
            for (uint32_t i = 0; i < nw; ++i) d.i8[i] = clamp_s<int8_t>(a.i16[i], -128, 127), d.i8[i + nw] = clamp_s<int8_t>(b.i16[i], -128, 127);
        } else if (op == 0x67) {
            for (uint32_t i = 0; i < nw; ++i) d.u8[i] = clamp_s<uint8_t>(a.i16[i], 0, 255), d.u8[i + nw] = clamp_s<uint8_t>(b.i16[i], 0, 255);
        } else {
            for (uint32_t i = 0; i < nd; ++i) d.i16[i] = clamp_s<int16_t>(a.i32[i], -32768, 32767), d.i16[i + nd] = clamp_s<int16_t>(b.i32[i], -32768, 32767);
        }
        wr_xmm(r, d);
        break;
    }
    case 0x64: case 0x65: case 0x66:
    case 0x74: case 0x75: case 0x76: { // PCMPGT / PCMPEQ B/W/D
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        const bool eq = op >= 0x74;
        const uint32_t k = op & 3u;
        if (k == 0) for (uint32_t i = 0; i < 16; ++i) d.u8[i] = (eq ? a.i8[i] == b.i8[i] : a.i8[i] > b.i8[i]) ? 0xFFu : 0u;
        else if (k == 1) for (uint32_t i = 0; i < 8; ++i) d.u16[i] = (eq ? a.i16[i] == b.i16[i] : a.i16[i] > b.i16[i]) ? 0xFFFFu : 0u;
        else for (uint32_t i = 0; i < 4; ++i) d.u32[i] = (eq ? a.i32[i] == b.i32[i] : a.i32[i] > b.i32[i]) ? 0xFFFFFFFFu : 0u;
        wr_xmm(r, d);
        break;
    }
    case 0x6E: { // MOVD / MOVQ xmm, r/m32/64
        const uint32_t bytes = in.size == 8 ? 8u : 4u;
        const uint64_t v = get(operand(in, bytes, false), bytes, in.rex);
        if (!_ok) return false;
        Xmm d{};
        d.u64[0] = v;
        wr_xmm(r, d);
        break;
    }
    case 0x7E: { // MOVD/MOVQ r/m, mm/xmm or MOVQ xmm, xmm/m64 (F3)
        if (f3) {
            const uint64_t v = ld64();
            if (!_ok) return false;
            Xmm d{};
            d.u64[0] = v;
            wr_xmm(r, d);
        } else {
            const uint32_t bytes = in.size == 8 ? 8u : 4u;
            const uint64_t val = is_mmx ? _x87.mm(r) : _sse.xmm[r][0];
            put(operand(in, bytes, true), bytes, in.rex, bytes == 8 ? val : (val & 0xFFFFFFFFu));
        }
        break;
    }
    case 0x6F: { // MOVQ mm, mm/m64 or MOVDQA (66) / MOVDQU (F3) load
        if (f2) return false;
        const Xmm s = ld128(!f3);
        if (!_ok) return false;
        wr_xmm(r, s);
        break;
    }
    case 0x7F: // MOVQ mm/m64, mm or MOVDQA (66) / MOVDQU (F3) store
    case 0xE7: // MOVNTQ / MOVNTDQ
        if (f2 || (op == 0xE7 && (f3 || !mem))) return false;
        st128(rd_xmm(r), !f3);
        break;
    case 0xD6: { // MOVQ xmm/m64, xmm (66) / MOVQ2DQ (F3) / MOVDQ2Q (F2)
        if (f3 && !mem) {
            _sse.xmm[r][0] = _x87.mm(rm & 7u), _sse.xmm[r][1] = 0;
        } else if (f2 && !mem) {
            _x87.set_mm(r & 7u, _sse.xmm[rm][0]);
        } else if (p66) {
            if (mem) store(linear(in.seg, offset(in), 8, true), 8, _sse.xmm[r][0]);
            else _sse.xmm[rm][0] = _sse.xmm[r][0], _sse.xmm[rm][1] = 0;
        } else {
            return false;
        }
        break;
    }
    case 0x70: { // PSHUFW (MMX) / PSHUFD (66) / PSHUFHW (F3) / PSHUFLW (F2)
        const Xmm s = ld128();
        if (!_ok) return false;
        Xmm d = s;
        const uint32_t imm = static_cast<uint32_t>(in.imm) & 0xFFu;
        if (is_mmx) {
            for (uint32_t i = 0; i < 4; ++i) d.u16[i] = s.u16[(imm >> (2 * i)) & 3u];
        } else if (p66) {
            for (uint32_t i = 0; i < 4; ++i) d.u32[i] = s.u32[(imm >> (2 * i)) & 3u];
        } else if (f3) {
            for (uint32_t i = 0; i < 4; ++i) d.u16[4 + i] = s.u16[4 + ((imm >> (2 * i)) & 3u)];
        } else if (f2) {
            for (uint32_t i = 0; i < 4; ++i) d.u16[i] = s.u16[(imm >> (2 * i)) & 3u];
        } else {
            return false;
        }
        wr_xmm(r, d);
        break;
    }
    case 0x71: case 0x72: case 0x73: { // PSRL/PSRA/PSLL/PSRLDQ/PSLLDQ imm8
        if (mem) return false;
        Xmm d = rd_xmm(rm);
        const uint32_t sub = in.reg & 7u, cnt = static_cast<uint32_t>(in.imm) & 0xFFu;
        if (op == 0x71) {
            for (uint32_t i = 0; i < 8; ++i) {
                if (sub == 2) d.u16[i] = cnt >= 16 ? 0 : static_cast<uint16_t>(d.u16[i] >> cnt);
                else if (sub == 4) d.i16[i] = static_cast<int16_t>(d.i16[i] >> (cnt >= 16 ? 15u : cnt));
                else if (sub == 6) d.u16[i] = cnt >= 16 ? 0 : static_cast<uint16_t>(d.u16[i] << cnt);
                else return false;
            }
        } else if (op == 0x72) {
            for (uint32_t i = 0; i < 4; ++i) {
                if (sub == 2) d.u32[i] = cnt >= 32 ? 0 : d.u32[i] >> cnt;
                else if (sub == 4) d.i32[i] = d.i32[i] >> (cnt >= 32 ? 31u : cnt);
                else if (sub == 6) d.u32[i] = cnt >= 32 ? 0 : d.u32[i] << cnt;
                else return false;
            }
        } else if (sub == 2 || sub == 6) {
            for (uint32_t i = 0; i < 2; ++i) d.u64[i] = cnt >= 64 ? 0 : (sub == 2 ? d.u64[i] >> cnt : d.u64[i] << cnt);
        } else if (sub == 3 || sub == 7) { // PSRLDQ / PSLLDQ (byte shift, SSE2 only)
            if (is_mmx) return false;
            Xmm out{};
            for (uint32_t i = 0; i < 16; ++i) {
                if (sub == 3) out.u8[i] = i + cnt < 16 ? d.u8[i + cnt] : 0;
                else out.u8[i] = i >= cnt ? d.u8[i - cnt] : 0;
            }
            d = out;
        } else {
            return false;
        }
        wr_xmm(rm, d);
        break;
    }

    case 0xC2: { // CMPPS / CMPPD / CMPSS / CMPSD
        const uint32_t pred = static_cast<uint32_t>(in.imm) & 7u;
        Xmm d = rd_xmm(r);
        if (f3) {
            const uint32_t raw = ld32();
            if (!_ok) return false;
            float b = 0;
            memcpy(&b, &raw, 4);
            d.u32[0] = fcmp_pred(pred, d.f32[0], b) ? 0xFFFFFFFFu : 0u;
        } else if (f2) {
            const uint64_t raw = ld64();
            if (!_ok) return false;
            double b = 0;
            memcpy(&b, &raw, 8);
            d.u64[0] = fcmp_pred(pred, d.f64[0], b) ? ~0ull : 0ull;
        } else {
            const Xmm s = ld128();
            if (!_ok) return false;
            if (p66) for (uint32_t i = 0; i < 2; ++i) d.u64[i] = fcmp_pred(pred, d.f64[i], s.f64[i]) ? ~0ull : 0ull;
            else for (uint32_t i = 0; i < 4; ++i) d.u32[i] = fcmp_pred(pred, d.f32[i], s.f32[i]) ? 0xFFFFFFFFu : 0u;
        }
        wr_xmm(r, d);
        break;
    }
    case 0xC4: { // PINSRW
        const uint16_t v = static_cast<uint16_t>(get(operand(in, 2, false), 2, in.rex));
        if (!_ok) return false;
        Xmm d = rd_xmm(r);
        d.u16[static_cast<uint32_t>(in.imm) & (is_mmx ? 3u : 7u)] = v;
        wr_xmm(r, d);
        break;
    }
    case 0xC5: { // PEXTRW
        if (mem) return false;
        const Xmm s = rd_xmm(rm);
        set_reg(in.reg, 4, in.rex, s.u16[static_cast<uint32_t>(in.imm) & (is_mmx ? 3u : 7u)]);
        break;
    }
    case 0xC6: { // SHUFPS / SHUFPD
        if (f2 || f3) return false;
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        const uint32_t imm = static_cast<uint32_t>(in.imm) & 0xFFu;
        if (p66) {
            d.u64[0] = a.u64[imm & 1u], d.u64[1] = b.u64[(imm >> 1) & 1u];
        } else {
            d.u32[0] = a.u32[imm & 3u], d.u32[1] = a.u32[(imm >> 2) & 3u];
            d.u32[2] = b.u32[(imm >> 4) & 3u], d.u32[3] = b.u32[(imm >> 6) & 3u];
        }
        wr_xmm(r, d);
        break;
    }

    case 0x7C: case 0x7D: { // HADDPD (66) / HADDPS (F2) / HSUBPD (66) / HSUBPS (F2)
        if (!p66 && !f2) return false;
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        const uint32_t o = op == 0x7D ? 0x5C : 0x58;
        if (p66) {
            d.f64[0] = fbin(o, a.f64[0], a.f64[1]), d.f64[1] = fbin(o, b.f64[0], b.f64[1]);
        } else {
            d.f32[0] = fbin(o, a.f32[0], a.f32[1]), d.f32[1] = fbin(o, a.f32[2], a.f32[3]);
            d.f32[2] = fbin(o, b.f32[0], b.f32[1]), d.f32[3] = fbin(o, b.f32[2], b.f32[3]);
        }
        wr_xmm(r, d);
        break;
    }
    case 0xD0: { // ADDSUBPD (66) / ADDSUBPS (F2)
        if (!p66 && !f2) return false;
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        if (p66) {
            d.f64[0] = fbin(0x5C, a.f64[0], b.f64[0]), d.f64[1] = add(a.f64[1], b.f64[1]);
        } else {
            for (uint32_t i = 0; i < 4; ++i) d.f32[i] = fbin(i & 1u ? 0x58 : 0x5C, a.f32[i], b.f32[i]);
        }
        wr_xmm(r, d);
        break;
    }

    case 0xD7: { // PMOVMSKB
        if (mem) return false;
        const Xmm s = rd_xmm(rm);
        uint32_t m = 0;
        const uint32_t n = is_mmx ? 8u : 16u;
        for (uint32_t i = 0; i < n; ++i)
            if (s.u8[i] & 0x80u) m |= 1u << i;
        set_reg(in.reg, 4, in.rex, m);
        break;
    }
    case 0xDB: case 0xDF: case 0xEB: case 0xEF: { // PAND / PANDN / POR / PXOR
        Xmm a = rd_xmm(r);
        const Xmm b = ld128();
        if (!_ok) return false;
        for (uint32_t i = 0; i < 2; ++i) {
            if (op == 0xDB) a.u64[i] &= b.u64[i];
            else if (op == 0xDF) a.u64[i] = ~a.u64[i] & b.u64[i];
            else if (op == 0xEB) a.u64[i] |= b.u64[i];
            else a.u64[i] ^= b.u64[i];
        }
        wr_xmm(r, a);
        break;
    }
    case 0xD1: case 0xD2: case 0xD3: case 0xE1: case 0xE2: case 0xF1: case 0xF2: case 0xF3: { // PSRL/PSRA/PSLL reg
        Xmm a = rd_xmm(r);
        const Xmm b = ld128();
        if (!_ok) return false;
        const uint64_t cnt = b.u64[0];
        const uint32_t kind = op & 3u; // 1=W, 2=D, 3=Q
        if (kind == 1) {
            for (uint32_t i = 0; i < 8; ++i) {
                if (op == 0xD1) a.u16[i] = cnt >= 16 ? 0 : static_cast<uint16_t>(a.u16[i] >> cnt);
                else if (op == 0xE1) a.i16[i] = static_cast<int16_t>(a.i16[i] >> (cnt >= 16 ? 15u : cnt));
                else a.u16[i] = cnt >= 16 ? 0 : static_cast<uint16_t>(a.u16[i] << cnt);
            }
        } else if (kind == 2) {
            for (uint32_t i = 0; i < 4; ++i) {
                if (op == 0xD2) a.u32[i] = cnt >= 32 ? 0 : a.u32[i] >> cnt;
                else if (op == 0xE2) a.i32[i] = a.i32[i] >> (cnt >= 32 ? 31u : cnt);
                else a.u32[i] = cnt >= 32 ? 0 : a.u32[i] << cnt;
            }
        } else {
            for (uint32_t i = 0; i < 2; ++i) a.u64[i] = cnt >= 64 ? 0 : (op == 0xD3 ? a.u64[i] >> cnt : a.u64[i] << cnt);
        }
        wr_xmm(r, a);
        break;
    }
    case 0xD4: case 0xFB: case 0xFC: case 0xFD: case 0xFE:
    case 0xF8: case 0xF9: case 0xFA: { // PADD/PSUB B/W/D/Q
        Xmm a = rd_xmm(r);
        const Xmm b = ld128();
        if (!_ok) return false;
        if (op == 0xFC) for (uint32_t i = 0; i < 16; ++i) a.u8[i] = static_cast<uint8_t>(a.u8[i] + b.u8[i]);
        else if (op == 0xFD) for (uint32_t i = 0; i < 8; ++i) a.u16[i] = static_cast<uint16_t>(a.u16[i] + b.u16[i]);
        else if (op == 0xFE) for (uint32_t i = 0; i < 4; ++i) a.u32[i] += b.u32[i];
        else if (op == 0xD4) for (uint32_t i = 0; i < 2; ++i) a.u64[i] += b.u64[i];
        else if (op == 0xF8) for (uint32_t i = 0; i < 16; ++i) a.u8[i] = static_cast<uint8_t>(a.u8[i] - b.u8[i]);
        else if (op == 0xF9) for (uint32_t i = 0; i < 8; ++i) a.u16[i] = static_cast<uint16_t>(a.u16[i] - b.u16[i]);
        else if (op == 0xFA) for (uint32_t i = 0; i < 4; ++i) a.u32[i] -= b.u32[i];
        else for (uint32_t i = 0; i < 2; ++i) a.u64[i] -= b.u64[i];
        wr_xmm(r, a);
        break;
    }
    case 0xD5: case 0xE4: case 0xE5: case 0xF4: case 0xF5: { // PMULLW / PMULHUW / PMULHW / PMULUDQ / PMADDWD
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        if (op == 0xD5) for (uint32_t i = 0; i < 8; ++i) d.u16[i] = static_cast<uint16_t>(a.i16[i] * b.i16[i]);
        else if (op == 0xE4) for (uint32_t i = 0; i < 8; ++i) d.u16[i] = static_cast<uint16_t>((static_cast<uint32_t>(a.u16[i]) * b.u16[i]) >> 16);
        else if (op == 0xE5) for (uint32_t i = 0; i < 8; ++i) d.u16[i] = static_cast<uint16_t>((static_cast<int32_t>(a.i16[i]) * b.i16[i]) >> 16);
        else if (op == 0xF4) for (uint32_t i = 0; i < 2; ++i) d.u64[i] = static_cast<uint64_t>(a.u32[2 * i]) * b.u32[2 * i];
        else for (uint32_t i = 0; i < 4; ++i) {
            const uint32_t p0 = static_cast<uint32_t>(static_cast<int32_t>(a.i16[2 * i]) * static_cast<int32_t>(b.i16[2 * i]));
            const uint32_t p1 = static_cast<uint32_t>(static_cast<int32_t>(a.i16[2 * i + 1]) * static_cast<int32_t>(b.i16[2 * i + 1]));
            d.u32[i] = p0 + p1;
        }
        wr_xmm(r, d);
        break;
    }
    case 0xD8: case 0xD9: case 0xDC: case 0xDD: case 0xE8: case 0xE9: case 0xEC: case 0xED: { // saturating add/sub
        Xmm a = rd_xmm(r);
        const Xmm b = ld128();
        if (!_ok) return false;
        if (op == 0xD8) for (uint32_t i = 0; i < 16; ++i) a.u8[i] = a.u8[i] > b.u8[i] ? static_cast<uint8_t>(a.u8[i] - b.u8[i]) : 0;
        else if (op == 0xD9) for (uint32_t i = 0; i < 8; ++i) a.u16[i] = a.u16[i] > b.u16[i] ? static_cast<uint16_t>(a.u16[i] - b.u16[i]) : 0;
        else if (op == 0xDC) for (uint32_t i = 0; i < 16; ++i) a.u8[i] = clamp_s<uint8_t>(a.u8[i] + b.u8[i], 0, 255);
        else if (op == 0xDD) for (uint32_t i = 0; i < 8; ++i) a.u16[i] = clamp_s<uint16_t>(a.u16[i] + b.u16[i], 0, 65535);
        else if (op == 0xE8) for (uint32_t i = 0; i < 16; ++i) a.i8[i] = clamp_s<int8_t>(a.i8[i] - b.i8[i], -128, 127);
        else if (op == 0xE9) for (uint32_t i = 0; i < 8; ++i) a.i16[i] = clamp_s<int16_t>(a.i16[i] - b.i16[i], -32768, 32767);
        else if (op == 0xEC) for (uint32_t i = 0; i < 16; ++i) a.i8[i] = clamp_s<int8_t>(a.i8[i] + b.i8[i], -128, 127);
        else for (uint32_t i = 0; i < 8; ++i) a.i16[i] = clamp_s<int16_t>(a.i16[i] + b.i16[i], -32768, 32767);
        wr_xmm(r, a);
        break;
    }
    case 0xDA: case 0xDE: case 0xEA: case 0xEE: case 0xE0: case 0xE3: { // PMIN/PMAX/PAVG
        Xmm a = rd_xmm(r);
        const Xmm b = ld128();
        if (!_ok) return false;
        if (op == 0xDA) for (uint32_t i = 0; i < 16; ++i) a.u8[i] = a.u8[i] < b.u8[i] ? a.u8[i] : b.u8[i];
        else if (op == 0xDE) for (uint32_t i = 0; i < 16; ++i) a.u8[i] = a.u8[i] > b.u8[i] ? a.u8[i] : b.u8[i];
        else if (op == 0xEA) for (uint32_t i = 0; i < 8; ++i) a.i16[i] = a.i16[i] < b.i16[i] ? a.i16[i] : b.i16[i];
        else if (op == 0xEE) for (uint32_t i = 0; i < 8; ++i) a.i16[i] = a.i16[i] > b.i16[i] ? a.i16[i] : b.i16[i];
        else if (op == 0xE0) for (uint32_t i = 0; i < 16; ++i) a.u8[i] = static_cast<uint8_t>((a.u8[i] + b.u8[i] + 1u) >> 1);
        else for (uint32_t i = 0; i < 8; ++i) a.u16[i] = static_cast<uint16_t>((a.u16[i] + b.u16[i] + 1u) >> 1);
        wr_xmm(r, a);
        break;
    }
    case 0xE6: { // CVTDQ2PD (F3) / CVTPD2DQ (F2) / CVTTPD2DQ (66)
        Xmm d{};
        if (f3) {
            const uint64_t raw = ld64();
            if (!_ok) return false;
            Xmm s{};
            s.u64[0] = raw;
            d.f64[0] = s.i32[0], d.f64[1] = s.i32[1];
        } else if (f2 || p66) {
            const Xmm s = ld128();
            if (!_ok) return false;
            const uint32_t rc = (_sse.mxcsr >> 13) & 3u;
            d.i32[0] = p66 ? trunc_i32(s.f64[0]) : round_nearest_i32(s.f64[0], rc);
            d.i32[1] = p66 ? trunc_i32(s.f64[1]) : round_nearest_i32(s.f64[1], rc);
        } else {
            return false;
        }
        wr_xmm(r, d);
        break;
    }
    case 0xF0: { // LDDQU (F2)
        if (!f2 || !mem) return false;
        const Xmm s = ld128(false);
        if (!_ok) return false;
        wr_xmm(r, s);
        break;
    }
    case 0xF6: { // PSADBW
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        for (uint32_t h = 0; h < 2; ++h) {
            uint32_t s = 0;
            for (uint32_t i = 0; i < 8; ++i) {
                const int diff = static_cast<int>(a.u8[h * 8 + i]) - static_cast<int>(b.u8[h * 8 + i]);
                s += static_cast<uint32_t>(diff < 0 ? -diff : diff);
            }
            d.u64[h] = s;
        }
        wr_xmm(r, d);
        break;
    }
    default:
        return false;
    }
    if (_ok) _g.rip = next;
    return _ok;
}

bool Interpreter::step_sse_38(const Insn& in) {
    const uint32_t op = in.op & 0xFFu;
    const uint64_t next = _g.rip + in.len;
    if (in.rep != 0) return false;
    const bool p66 = in.p66;
    const bool is_ssse3 = op <= 0x0B || (op >= 0x1C && op <= 0x1E);
    if (!p66 && !is_ssse3) return false;
    const bool is_mmx = !p66;
    if (is_mmx && (_g.cr0 & kCr0Ne) && _x87.unmasked_error()) return raise_fault(kVecMf);
    const uint32_t r = is_mmx ? (in.reg & 7u) : (in.reg & 15u), rm = is_mmx ? (in.rm & 7u) : (in.rm & 15u);
    const bool mem = in.mod != 3;

    auto rd_xmm = [&](uint32_t idx) -> Xmm {
        Xmm x{};
        if (is_mmx) x.u64[0] = _x87.mm(idx);
        else x.u64[0] = _sse.xmm[idx][0], x.u64[1] = _sse.xmm[idx][1];
        return x;
    };
    auto wr_xmm = [&](uint32_t idx, const Xmm& x) {
        if (is_mmx) _x87.set_mm(idx, x.u64[0]);
        else _sse.xmm[idx][0] = x.u64[0], _sse.xmm[idx][1] = x.u64[1];
    };
    auto ld128 = [&]() -> Xmm {
        if (!mem) return rd_xmm(rm);
        Xmm x{};
        if (is_mmx) {
            x.u64[0] = load(linear(in.seg, offset(in), 8, false), 8);
            return x;
        }
        const uint64_t va = linear(in.seg, offset(in), 16, false);
        if (!_ok) return x;
        if ((va & 15u) != 0) {
            _ok = false;
            raise_fault(kVecGp, true, 0);
            return x;
        }
        const uint64_t va2 = _mode == 8 ? (va + 8u) : ((va + 8u) & 0xFFFFFFFFu);
        x.u64[0] = load(va, 8), x.u64[1] = load(va2, 8);
        return x;
    };
    auto ld_sub = [&](uint32_t bytes) -> Xmm {
        if (!mem) return rd_xmm(rm);
        Xmm x{};
        x.u64[0] = load(linear(in.seg, offset(in), bytes, false), bytes);
        return x;
    };

    switch (op) {
    case 0x00: { // PSHUFB
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        const uint32_t nb = is_mmx ? 8u : 16u, mask = nb - 1u;
        for (uint32_t i = 0; i < nb; ++i) d.u8[i] = (b.u8[i] & 0x80u) ? 0u : a.u8[b.u8[i] & mask];
        wr_xmm(r, d);
        break;
    }
    case 0x01: case 0x05: { // PHADDW / PHSUBW
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        const uint32_t half = is_mmx ? 2u : 4u;
        for (uint32_t i = 0; i < half; ++i) {
            d.u16[i] = static_cast<uint16_t>(op == 0x01 ? a.u16[2 * i] + a.u16[2 * i + 1] : a.u16[2 * i] - a.u16[2 * i + 1]);
            d.u16[i + half] = static_cast<uint16_t>(op == 0x01 ? b.u16[2 * i] + b.u16[2 * i + 1] : b.u16[2 * i] - b.u16[2 * i + 1]);
        }
        wr_xmm(r, d);
        break;
    }
    case 0x02: case 0x06: { // PHADDD / PHSUBD
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        const uint32_t half = is_mmx ? 1u : 2u;
        for (uint32_t i = 0; i < half; ++i) {
            d.u32[i] = op == 0x02 ? a.u32[2 * i] + a.u32[2 * i + 1] : a.u32[2 * i] - a.u32[2 * i + 1];
            d.u32[i + half] = op == 0x02 ? b.u32[2 * i] + b.u32[2 * i + 1] : b.u32[2 * i] - b.u32[2 * i + 1];
        }
        wr_xmm(r, d);
        break;
    }
    case 0x03: case 0x07: { // PHADDSW / PHSUBSW
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        const uint32_t half = is_mmx ? 2u : 4u;
        for (uint32_t i = 0; i < half; ++i) {
            const int32_t sa = op == 0x03 ? static_cast<int32_t>(a.i16[2 * i]) + a.i16[2 * i + 1] : static_cast<int32_t>(a.i16[2 * i]) - a.i16[2 * i + 1];
            const int32_t sb = op == 0x03 ? static_cast<int32_t>(b.i16[2 * i]) + b.i16[2 * i + 1] : static_cast<int32_t>(b.i16[2 * i]) - b.i16[2 * i + 1];
            d.i16[i] = clamp_s<int16_t>(sa, -32768, 32767);
            d.i16[i + half] = clamp_s<int16_t>(sb, -32768, 32767);
        }
        wr_xmm(r, d);
        break;
    }
    case 0x04: { // PMADDUBSW
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        const uint32_t nw = is_mmx ? 4u : 8u;
        for (uint32_t i = 0; i < nw; ++i) {
            const int32_t s = static_cast<int32_t>(a.u8[2 * i]) * b.i8[2 * i] + static_cast<int32_t>(a.u8[2 * i + 1]) * b.i8[2 * i + 1];
            d.i16[i] = clamp_s<int16_t>(s, -32768, 32767);
        }
        wr_xmm(r, d);
        break;
    }
    case 0x08: case 0x09: case 0x0A: { // PSIGNB / PSIGNW / PSIGND
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        if (op == 0x08) {
            const uint32_t n = is_mmx ? 8u : 16u;
            for (uint32_t i = 0; i < n; ++i) d.u8[i] = b.i8[i] < 0 ? static_cast<uint8_t>(0u - a.u8[i]) : b.i8[i] == 0 ? 0u : a.u8[i];
        } else if (op == 0x09) {
            const uint32_t n = is_mmx ? 4u : 8u;
            for (uint32_t i = 0; i < n; ++i) d.u16[i] = b.i16[i] < 0 ? static_cast<uint16_t>(0u - a.u16[i]) : b.i16[i] == 0 ? 0u : a.u16[i];
        } else {
            const uint32_t n = is_mmx ? 2u : 4u;
            for (uint32_t i = 0; i < n; ++i) d.u32[i] = b.i32[i] < 0 ? (0u - a.u32[i]) : b.i32[i] == 0 ? 0u : a.u32[i];
        }
        wr_xmm(r, d);
        break;
    }
    case 0x0B: { // PMULHRSW
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        const uint32_t nw = is_mmx ? 4u : 8u;
        for (uint32_t i = 0; i < nw; ++i) {
            const int32_t prod = static_cast<int32_t>(a.i16[i]) * static_cast<int32_t>(b.i16[i]);
            d.u16[i] = static_cast<uint16_t>(((prod >> 14) + 1) >> 1);
        }
        wr_xmm(r, d);
        break;
    }
    case 0x1C: case 0x1D: case 0x1E: { // PABSB / PABSW / PABSD
        const Xmm b = ld128();
        if (!_ok) return false;
        Xmm d{};
        if (op == 0x1C) {
            const uint32_t n = is_mmx ? 8u : 16u;
            for (uint32_t i = 0; i < n; ++i) d.u8[i] = b.i8[i] < 0 ? static_cast<uint8_t>(0u - b.u8[i]) : b.u8[i];
        } else if (op == 0x1D) {
            const uint32_t n = is_mmx ? 4u : 8u;
            for (uint32_t i = 0; i < n; ++i) d.u16[i] = b.i16[i] < 0 ? static_cast<uint16_t>(0u - b.u16[i]) : b.u16[i];
        } else {
            const uint32_t n = is_mmx ? 2u : 4u;
            for (uint32_t i = 0; i < n; ++i) d.u32[i] = b.i32[i] < 0 ? (0u - b.u32[i]) : b.u32[i];
        }
        wr_xmm(r, d);
        break;
    }
    case 0x10: case 0x14: case 0x15: { // PBLENDVB / BLENDVPS / BLENDVPD (mask = XMM0)
        const Xmm a = rd_xmm(r), b = ld128(), m = rd_xmm(0);
        if (!_ok) return false;
        Xmm d{};
        if (op == 0x10) for (uint32_t i = 0; i < 16; ++i) d.u8[i] = (m.u8[i] & 0x80u) ? b.u8[i] : a.u8[i];
        else if (op == 0x14) for (uint32_t i = 0; i < 4; ++i) d.u32[i] = (m.u32[i] >> 31) ? b.u32[i] : a.u32[i];
        else for (uint32_t i = 0; i < 2; ++i) d.u64[i] = (m.u64[i] >> 63) ? b.u64[i] : a.u64[i];
        wr_xmm(r, d);
        break;
    }
    case 0x17: { // PTEST
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        const bool zf = ((a.u64[0] & b.u64[0]) | (a.u64[1] & b.u64[1])) == 0;
        const bool cf = ((~a.u64[0] & b.u64[0]) | (~a.u64[1] & b.u64[1])) == 0;
        _g.rflags = (_g.rflags & ~Alu::kAll) | (zf ? kEflagsZf : 0u) | (cf ? kEflagsCf : 0u);
        break;
    }
    case 0x20: case 0x21: case 0x22: case 0x23: case 0x24: case 0x25:
    case 0x30: case 0x31: case 0x32: case 0x33: case 0x34: case 0x35: { // PMOVSX / PMOVZX
        const uint32_t k = op & 7u;
        const uint32_t mbytes = (k == 0 || k == 3 || k == 5) ? 8u : (k == 1 || k == 4) ? 4u : 2u;
        const Xmm s = ld_sub(mbytes);
        if (!_ok) return false;
        Xmm d{};
        const bool sx = op < 0x30;
        if (k == 0) for (uint32_t i = 0; i < 8; ++i) if (sx) d.i16[i] = s.i8[i]; else d.u16[i] = s.u8[i];
        else if (k == 1) for (uint32_t i = 0; i < 4; ++i) if (sx) d.i32[i] = s.i8[i]; else d.u32[i] = s.u8[i];
        else if (k == 2) for (uint32_t i = 0; i < 2; ++i) if (sx) d.i64[i] = s.i8[i]; else d.u64[i] = s.u8[i];
        else if (k == 3) for (uint32_t i = 0; i < 4; ++i) if (sx) d.i32[i] = s.i16[i]; else d.u32[i] = s.u16[i];
        else if (k == 4) for (uint32_t i = 0; i < 2; ++i) if (sx) d.i64[i] = s.i16[i]; else d.u64[i] = s.u16[i];
        else for (uint32_t i = 0; i < 2; ++i) if (sx) d.i64[i] = s.i32[i]; else d.u64[i] = s.u32[i];
        wr_xmm(r, d);
        break;
    }
    case 0x28: { // PMULDQ
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        d.i64[0] = static_cast<int64_t>(a.i32[0]) * static_cast<int64_t>(b.i32[0]);
        d.i64[1] = static_cast<int64_t>(a.i32[2]) * static_cast<int64_t>(b.i32[2]);
        wr_xmm(r, d);
        break;
    }
    case 0x29: case 0x37: { // PCMPEQQ / PCMPGTQ
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        for (uint32_t i = 0; i < 2; ++i)
            d.u64[i] = (op == 0x29 ? a.u64[i] == b.u64[i] : a.i64[i] > b.i64[i]) ? ~0ull : 0ull;
        wr_xmm(r, d);
        break;
    }
    case 0x2A: { // MOVNTDQA
        if (!mem) return false;
        const Xmm s = ld128();
        if (!_ok) return false;
        wr_xmm(r, s);
        break;
    }
    case 0x2B: { // PACKUSDW
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        for (uint32_t i = 0; i < 4; ++i) {
            d.u16[i] = clamp_s<uint16_t>(a.i32[i], 0, 65535);
            d.u16[i + 4] = clamp_s<uint16_t>(b.i32[i], 0, 65535);
        }
        wr_xmm(r, d);
        break;
    }
    case 0x38: case 0x39: case 0x3A: case 0x3B:
    case 0x3C: case 0x3D: case 0x3E: case 0x3F: { // PMIN/PMAX SB/SD/UW/UD
        Xmm a = rd_xmm(r);
        const Xmm b = ld128();
        if (!_ok) return false;
        if (op == 0x38) for (uint32_t i = 0; i < 16; ++i) a.i8[i] = a.i8[i] < b.i8[i] ? a.i8[i] : b.i8[i];
        else if (op == 0x39) for (uint32_t i = 0; i < 4; ++i) a.i32[i] = a.i32[i] < b.i32[i] ? a.i32[i] : b.i32[i];
        else if (op == 0x3A) for (uint32_t i = 0; i < 8; ++i) a.u16[i] = a.u16[i] < b.u16[i] ? a.u16[i] : b.u16[i];
        else if (op == 0x3B) for (uint32_t i = 0; i < 4; ++i) a.u32[i] = a.u32[i] < b.u32[i] ? a.u32[i] : b.u32[i];
        else if (op == 0x3C) for (uint32_t i = 0; i < 16; ++i) a.i8[i] = a.i8[i] > b.i8[i] ? a.i8[i] : b.i8[i];
        else if (op == 0x3D) for (uint32_t i = 0; i < 4; ++i) a.i32[i] = a.i32[i] > b.i32[i] ? a.i32[i] : b.i32[i];
        else if (op == 0x3E) for (uint32_t i = 0; i < 8; ++i) a.u16[i] = a.u16[i] > b.u16[i] ? a.u16[i] : b.u16[i];
        else for (uint32_t i = 0; i < 4; ++i) a.u32[i] = a.u32[i] > b.u32[i] ? a.u32[i] : b.u32[i];
        wr_xmm(r, a);
        break;
    }
    case 0x40: { // PMULLD
        Xmm a = rd_xmm(r);
        const Xmm b = ld128();
        if (!_ok) return false;
        for (uint32_t i = 0; i < 4; ++i) a.u32[i] *= b.u32[i];
        wr_xmm(r, a);
        break;
    }
    case 0x41: { // PHMINPOSUW
        const Xmm b = ld128();
        if (!_ok) return false;
        uint16_t best = b.u16[0], idx = 0;
        for (uint32_t i = 1; i < 8; ++i)
            if (b.u16[i] < best) best = b.u16[i], idx = static_cast<uint16_t>(i);
        Xmm d{};
        d.u16[0] = best, d.u16[1] = idx;
        wr_xmm(r, d);
        break;
    }
    default:
        return false;
    }
    if (_ok) _g.rip = next;
    return _ok;
}

bool Interpreter::step_sse_3a(const Insn& in) {
    const uint32_t op = in.op & 0xFFu;
    const uint64_t next = _g.rip + in.len;
    if (in.rep != 0) return false;
    const bool p66 = in.p66;
    if (!p66 && op != 0x0F) return false;
    const bool is_mmx = !p66;
    if (is_mmx && (_g.cr0 & kCr0Ne) && _x87.unmasked_error()) return raise_fault(kVecMf);
    const uint32_t r = is_mmx ? (in.reg & 7u) : (in.reg & 15u), rm = is_mmx ? (in.rm & 7u) : (in.rm & 15u);
    const uint32_t imm = static_cast<uint32_t>(in.imm) & 0xFFu;
    const bool mem = in.mod != 3;

    auto rd_xmm = [&](uint32_t idx) -> Xmm {
        Xmm x{};
        if (is_mmx) x.u64[0] = _x87.mm(idx);
        else x.u64[0] = _sse.xmm[idx][0], x.u64[1] = _sse.xmm[idx][1];
        return x;
    };
    auto wr_xmm = [&](uint32_t idx, const Xmm& x) {
        if (is_mmx) _x87.set_mm(idx, x.u64[0]);
        else _sse.xmm[idx][0] = x.u64[0], _sse.xmm[idx][1] = x.u64[1];
    };
    auto ld128 = [&]() -> Xmm {
        if (!mem) return rd_xmm(rm);
        Xmm x{};
        if (is_mmx) {
            x.u64[0] = load(linear(in.seg, offset(in), 8, false), 8);
            return x;
        }
        const uint64_t va = linear(in.seg, offset(in), 16, false);
        if (!_ok) return x;
        if ((va & 15u) != 0) {
            _ok = false;
            raise_fault(kVecGp, true, 0);
            return x;
        }
        const uint64_t va2 = _mode == 8 ? (va + 8u) : ((va + 8u) & 0xFFFFFFFFu);
        x.u64[0] = load(va, 8), x.u64[1] = load(va2, 8);
        return x;
    };
    auto ld64 = [&]() -> uint64_t {
        return mem ? load(linear(in.seg, offset(in), 8, false), 8) : _sse.xmm[rm][0];
    };
    auto ld32 = [&]() -> uint32_t {
        return mem ? static_cast<uint32_t>(load(linear(in.seg, offset(in), 4, false), 4)) : static_cast<uint32_t>(_sse.xmm[rm][0]);
    };

    switch (op) {
    case 0x08: case 0x09: case 0x0A: case 0x0B: { // ROUNDPS / ROUNDPD / ROUNDSS / ROUNDSD
        const uint32_t rc = (imm & 4u) ? ((_sse.mxcsr >> 13) & 3u) : (imm & 3u);
        if (op == 0x08) {
            const Xmm s = ld128();
            if (!_ok) return false;
            Xmm d{};
            for (uint32_t i = 0; i < 4; ++i) d.f32[i] = round_fp32(s.f32[i], rc);
            wr_xmm(r, d);
        } else if (op == 0x09) {
            const Xmm s = ld128();
            if (!_ok) return false;
            Xmm d{};
            for (uint32_t i = 0; i < 2; ++i) d.f64[i] = round_fp(s.f64[i], rc);
            wr_xmm(r, d);
        } else if (op == 0x0A) {
            const uint32_t raw = ld32();
            if (!_ok) return false;
            float f = 0;
            memcpy(&f, &raw, 4);
            Xmm d = rd_xmm(r);
            d.f32[0] = round_fp32(f, rc);
            wr_xmm(r, d);
        } else {
            const uint64_t raw = ld64();
            if (!_ok) return false;
            double v = 0;
            memcpy(&v, &raw, 8);
            Xmm d = rd_xmm(r);
            d.f64[0] = round_fp(v, rc);
            wr_xmm(r, d);
        }
        break;
    }
    case 0x0C: case 0x0D: case 0x0E: { // BLENDPS / BLENDPD / PBLENDW
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        Xmm d{};
        if (op == 0x0C) for (uint32_t i = 0; i < 4; ++i) d.u32[i] = ((imm >> i) & 1u) ? b.u32[i] : a.u32[i];
        else if (op == 0x0D) for (uint32_t i = 0; i < 2; ++i) d.u64[i] = ((imm >> i) & 1u) ? b.u64[i] : a.u64[i];
        else for (uint32_t i = 0; i < 8; ++i) d.u16[i] = ((imm >> i) & 1u) ? b.u16[i] : a.u16[i];
        wr_xmm(r, d);
        break;
    }
    case 0x0F: { // PALIGNR
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        const uint32_t nb = is_mmx ? 8u : 16u;
        uint8_t buf[32]{};
        for (uint32_t i = 0; i < nb; ++i) buf[i] = b.u8[i], buf[i + nb] = a.u8[i];
        Xmm d{};
        for (uint32_t i = 0; i < nb; ++i) d.u8[i] = i + imm < 2u * nb ? buf[i + imm] : 0u;
        wr_xmm(r, d);
        break;
    }
    case 0x14: { // PEXTRB
        const uint8_t v = rd_xmm(r).u8[imm & 15u];
        if (mem) store(linear(in.seg, offset(in), 1, true), 1, v);
        else set_reg(in.rm, in.size == 8 ? 8u : 4u, in.rex, v);
        break;
    }
    case 0x15: { // PEXTRW (SSE4.1)
        const uint16_t v = rd_xmm(r).u16[imm & 7u];
        if (mem) store(linear(in.seg, offset(in), 2, true), 2, v);
        else set_reg(in.rm, in.size == 8 ? 8u : 4u, in.rex, v);
        break;
    }
    case 0x16: { // PEXTRD / PEXTRQ
        const Xmm s = rd_xmm(r);
        if (in.size == 8) put(operand(in, 8, true), 8, in.rex, s.u64[imm & 1u]);
        else put(operand(in, 4, true), 4, in.rex, s.u32[imm & 3u]);
        break;
    }
    case 0x17: { // EXTRACTPS
        const uint32_t v = rd_xmm(r).u32[imm & 3u];
        if (mem) store(linear(in.seg, offset(in), 4, true), 4, v);
        else set_reg(in.rm, 4, in.rex, v);
        break;
    }
    case 0x20: { // PINSRB
        const uint64_t v = mem ? load(linear(in.seg, offset(in), 1, false), 1) : (gpr(in.rm) & 0xFFu);
        if (!_ok) return false;
        Xmm d = rd_xmm(r);
        d.u8[imm & 15u] = static_cast<uint8_t>(v);
        wr_xmm(r, d);
        break;
    }
    case 0x21: { // INSERTPS
        const uint32_t tmp = mem ? ld32() : rd_xmm(rm).u32[(imm >> 6) & 3u];
        if (!_ok) return false;
        Xmm d = rd_xmm(r);
        d.u32[(imm >> 4) & 3u] = tmp;
        for (uint32_t i = 0; i < 4; ++i)
            if ((imm >> i) & 1u) d.u32[i] = 0u;
        wr_xmm(r, d);
        break;
    }
    case 0x22: { // PINSRD / PINSRQ
        const uint32_t bytes = in.size == 8 ? 8u : 4u;
        const uint64_t v = get(operand(in, bytes, false), bytes, in.rex);
        if (!_ok) return false;
        Xmm d = rd_xmm(r);
        if (bytes == 8) d.u64[imm & 1u] = v;
        else d.u32[imm & 3u] = static_cast<uint32_t>(v);
        wr_xmm(r, d);
        break;
    }
    case 0x40: { // DPPS
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        float t[4];
        for (uint32_t i = 0; i < 4; ++i) t[i] = ((imm >> (4u + i)) & 1u) ? fbin(0x59, a.f32[i], b.f32[i]) : 0.0f;
        const float sum = add(add(t[0], t[1]), add(t[2], t[3]));
        Xmm d{};
        for (uint32_t i = 0; i < 4; ++i) d.f32[i] = ((imm >> i) & 1u) ? sum : 0.0f;
        wr_xmm(r, d);
        break;
    }
    case 0x41: { // DPPD
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        const double t0 = (imm & 0x10u) ? fbin(0x59, a.f64[0], b.f64[0]) : 0.0;
        const double t1 = (imm & 0x20u) ? fbin(0x59, a.f64[1], b.f64[1]) : 0.0;
        const double sum = add(t0, t1);
        Xmm d{};
        d.f64[0] = (imm & 0x01u) ? sum : 0.0;
        d.f64[1] = (imm & 0x02u) ? sum : 0.0;
        wr_xmm(r, d);
        break;
    }
    case 0x42: { // MPSADBW
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        const uint32_t src_off = (imm & 3u) * 4u, dst_off = ((imm >> 2) & 1u) * 4u;
        Xmm d{};
        for (uint32_t i = 0; i < 8; ++i) {
            uint32_t s = 0;
            for (uint32_t j = 0; j < 4; ++j) {
                const int diff = static_cast<int>(a.u8[dst_off + i + j]) - static_cast<int>(b.u8[src_off + j]);
                s += static_cast<uint32_t>(diff < 0 ? -diff : diff);
            }
            d.u16[i] = static_cast<uint16_t>(s);
        }
        wr_xmm(r, d);
        break;
    }
    case 0x60: case 0x61: case 0x62: case 0x63: { // PCMPESTRM / PCMPESTRI / PCMPISTRM / PCMPISTRI
        const Xmm a = rd_xmm(r), b = ld128();
        if (!_ok) return false;
        const bool explicit_len = op == 0x60 || op == 0x61;
        const bool is_mask = op == 0x60 || op == 0x62;
        const bool is_word = (imm & 1u) != 0, is_signed = (imm & 2u) != 0;
        const uint32_t lanes = is_word ? 8u : 16u;
        auto elem = [&](const Xmm& x, uint32_t idx) -> int32_t {
            if (is_word) return is_signed ? static_cast<int32_t>(x.i16[idx]) : static_cast<int32_t>(x.u16[idx]);
            return is_signed ? static_cast<int32_t>(x.i8[idx]) : static_cast<int32_t>(x.u8[idx]);
        };
        uint32_t len_a = lanes, len_b = lanes;
        if (explicit_len) {
            auto clamp_len = [&](uint64_t raw) -> uint32_t {
                const int64_t sv = in.size == 8 ? static_cast<int64_t>(raw) : static_cast<int64_t>(static_cast<int32_t>(raw));
                const uint64_t av = sv < 0 ? (0ull - static_cast<uint64_t>(sv)) : static_cast<uint64_t>(sv);
                return av > lanes ? lanes : static_cast<uint32_t>(av);
            };
            len_a = clamp_len(_g.rax);
            len_b = clamp_len(_g.rdx);
        } else {
            for (uint32_t i = 0; i < lanes; ++i)
                if (elem(a, i) == 0) { len_a = i; break; }
            for (uint32_t i = 0; i < lanes; ++i)
                if (elem(b, i) == 0) { len_b = i; break; }
        }
        const uint32_t agg = (imm >> 2) & 3u;
        uint32_t res1 = 0;
        if (agg == 0) { // Equal Any
            for (uint32_t j = 0; j < len_b; ++j) {
                const int32_t bj = elem(b, j);
                for (uint32_t i = 0; i < len_a; ++i)
                    if (elem(a, i) == bj) { res1 |= 1u << j; break; }
            }
        } else if (agg == 1) { // Ranges
            for (uint32_t j = 0; j < len_b; ++j) {
                const int32_t bj = elem(b, j);
                for (uint32_t i = 0; i + 1u < len_a; i += 2u)
                    if (bj >= elem(a, i) && bj <= elem(a, i + 1u)) { res1 |= 1u << j; break; }
            }
        } else if (agg == 2) { // Equal Each
            for (uint32_t j = 0; j < lanes; ++j) {
                const bool va = j < len_a, vb = j < len_b;
                if ((!va && !vb) || (va && vb && elem(a, j) == elem(b, j))) res1 |= 1u << j;
            }
        } else { // Equal Ordered
            for (uint32_t j = 0; j < lanes; ++j) {
                bool match = true;
                for (uint32_t k = 0; k < lanes - j; ++k) {
                    if (k >= len_a) break;
                    if (j + k >= len_b || elem(a, k) != elem(b, j + k)) { match = false; break; }
                }
                if (match) res1 |= 1u << j;
            }
        }
        const uint32_t all_mask = (1u << lanes) - 1u;
        const uint32_t pol = (imm >> 4) & 3u;
        uint32_t res2 = res1;
        if (pol == 1) res2 = (~res1) & all_mask;
        else if (pol == 3) res2 = res1 ^ (len_b >= lanes ? all_mask : ((1u << len_b) - 1u));

        if (is_mask) {
            Xmm out{};
            if ((imm & 0x40u) == 0) {
                out.u64[0] = res2;
            } else if (is_word) {
                for (uint32_t j = 0; j < 8; ++j) out.u16[j] = ((res2 >> j) & 1u) ? 0xFFFFu : 0u;
            } else {
                for (uint32_t j = 0; j < 16; ++j) out.u8[j] = ((res2 >> j) & 1u) ? 0xFFu : 0u;
            }
            wr_xmm(0, out);
        } else {
            uint32_t idx = lanes;
            if (res2 != 0) idx = (imm & 0x40u) ? static_cast<uint32_t>(31 - __builtin_clz(res2)) : static_cast<uint32_t>(__builtin_ctz(res2));
            set_reg(1, 4, true, idx);
        }
        _g.rflags = (_g.rflags & ~Alu::kAll) | (res2 ? kEflagsCf : 0u) | (len_b < lanes ? kEflagsZf : 0u) |
                    (len_a < lanes ? kEflagsSf : 0u) | ((res2 & 1u) ? kEflagsOf : 0u);
        break;
    }
    default:
        return false;
    }
    if (_ok) _g.rip = next;
    return _ok;
}

} // namespace vrtl
