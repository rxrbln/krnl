// vrtl: baseline SSE/SSE2 emulation for x86-64 software execution
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "interp.h"

#include "libc/math.h"
#include "libc/string.h"
#include "x86_alu.h"

namespace vrtl {

using namespace hw;

namespace {

union Xmm {
    uint64_t u64[2];
    int64_t i64[2];
    uint32_t u32[4];
    int32_t i32[4];
    uint16_t u16[8];
    int16_t i16[8];
    uint8_t u8[16];
    int8_t i8[16];
    float f32[4];
    double f64[2];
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

template <class T> T fbin(uint32_t op, T a, T b) {
    switch (op) {
    case 0x58: return a + b;
    case 0x59: return a * b;
    case 0x5C: return a - b;
    case 0x5D: return a < b ? a : b;
    case 0x5E: return a / b;
    case 0x5F: return a > b ? a : b;
    default: return a;
    }
}

int64_t round_nearest_i64(double v) {
    if (v != v) return INT64_MIN;
    const double r = v >= 0.0 ? floor(v + 0.5) : ceil(v - 0.5);
    if (r >= 9223372036854775808.0 || r < -9223372036854775808.0) return INT64_MIN;
    return static_cast<int64_t>(r);
}

int32_t round_nearest_i32(double v) {
    if (v != v) return INT32_MIN;
    const double r = v >= 0.0 ? floor(v + 0.5) : ceil(v - 0.5);
    if (r >= 2147483648.0 || r < -2147483648.0) return INT32_MIN;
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
    auto ld128 = [&]() -> Xmm {
        if (!mem) return rd_xmm(rm);
        Xmm x{};
        if (is_mmx) {
            x.u64[0] = load(linear(in.seg, offset(in), 8, false), 8);
            return x;
        }
        const uint64_t va = linear(in.seg, offset(in), 16, false);
        x.u64[0] = load(va, 8), x.u64[1] = load(va + 8u, 8);
        return x;
    };
    auto st128 = [&](const Xmm& x) {
        if (!mem) return wr_xmm(rm, x);
        if (is_mmx) {
            store(linear(in.seg, offset(in), 8, true), 8, x.u64[0]);
            return;
        }
        const uint64_t va = linear(in.seg, offset(in), 16, true);
        store(va, 8, x.u64[0]), store(va + 8u, 8, x.u64[1]);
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
            const Xmm s = ld128();
            if (!_ok) return false;
            wr_xmm(r, s);
        }
        break;
    }
    case 0x11: // MOVUPS / MOVUPD / MOVSS / MOVSD (store)
    case 0x29: // MOVAPS / MOVAPD (store)
    case 0x2B: { // MOVNTPS / MOVNTPD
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
            st128(s);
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
        const uint64_t res = op == 0x2C
            ? (bytes == 8 ? static_cast<uint64_t>(trunc_i64(v)) : static_cast<uint64_t>(static_cast<uint32_t>(trunc_i32(v))))
            : (bytes == 8 ? static_cast<uint64_t>(round_nearest_i64(v)) : static_cast<uint64_t>(static_cast<uint32_t>(round_nearest_i32(v))));
        set_reg(in.reg, bytes, in.rex, res);
        break;
    }
    case 0x2E: case 0x2F: { // UCOMISS/D, COMISS/D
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
            d.f32[0] = static_cast<float>(sqrt(static_cast<double>(f)));
        } else if (f2) {
            const uint64_t raw = ld64();
            if (!_ok) return false;
            double v = 0;
            memcpy(&v, &raw, 8);
            d.f64[0] = sqrt(v);
        } else {
            const Xmm s = ld128();
            if (!_ok) return false;
            if (p66) {
                d.f64[0] = sqrt(s.f64[0]), d.f64[1] = sqrt(s.f64[1]);
            } else {
                for (uint32_t i = 0; i < 4; ++i) d.f32[i] = static_cast<float>(sqrt(static_cast<double>(s.f32[i])));
            }
        }
        wr_xmm(r, d);
        break;
    }
    case 0x54: case 0x55: case 0x56: case 0x57: { // AND / ANDN / OR / XOR PS/PD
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
        Xmm d = rd_xmm(r);
        if (f3) {
            const uint32_t raw = ld32();
            if (!_ok) return false;
            float b = 0;
            memcpy(&b, &raw, 4);
            d.f32[0] = fbin(op, d.f32[0], b);
        } else if (f2) {
            const uint64_t raw = ld64();
            if (!_ok) return false;
            double b = 0;
            memcpy(&b, &raw, 8);
            d.f64[0] = fbin(op, d.f64[0], b);
        } else {
            const Xmm s = ld128();
            if (!_ok) return false;
            if (p66) {
                for (uint32_t i = 0; i < 2; ++i) d.f64[i] = fbin(op, d.f64[i], s.f64[i]);
            } else {
                for (uint32_t i = 0; i < 4; ++i) d.f32[i] = fbin(op, d.f32[i], s.f32[i]);
            }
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
            d.f64[0] = static_cast<double>(f);
        } else if (f2) {
            const uint64_t raw = ld64();
            if (!_ok) return false;
            double v = 0;
            memcpy(&v, &raw, 8);
            d.f32[0] = static_cast<float>(v);
        } else if (p66) {
            const Xmm s = ld128();
            if (!_ok) return false;
            d = Xmm{};
            d.f32[0] = static_cast<float>(s.f64[0]), d.f32[1] = static_cast<float>(s.f64[1]);
        } else {
            const uint64_t raw = ld64();
            if (!_ok) return false;
            Xmm s{};
            s.u64[0] = raw;
            d.f64[0] = s.f32[0], d.f64[1] = s.f32[1];
        }
        wr_xmm(r, d);
        break;
    }
    case 0x5B: { // CVTDQ2PS / CVTPS2DQ / CVTTPS2DQ
        const Xmm s = ld128();
        if (!_ok) return false;
        Xmm d{};
        if (f3) {
            for (uint32_t i = 0; i < 4; ++i) d.i32[i] = trunc_i32(s.f32[i]);
        } else if (p66) {
            for (uint32_t i = 0; i < 4; ++i) d.i32[i] = round_nearest_i32(s.f32[i]);
        } else {
            for (uint32_t i = 0; i < 4; ++i) d.f32[i] = static_cast<float>(s.i32[i]);
        }
        wr_xmm(r, d);
        break;
    }

    case 0x60: case 0x61: case 0x62: case 0x6C:
    case 0x68: case 0x69: case 0x6A: case 0x6D: { // PUNPCKL/H BW/WD/DQ/QDQ
        const Xmm a = rd_xmm(r), b = ld128();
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
        const Xmm s = ld128();
        if (!_ok) return false;
        wr_xmm(r, s);
        break;
    }
    case 0x7F: // MOVQ mm/m64, mm or MOVDQA (66) / MOVDQU (F3) store
    case 0xE7: // MOVNTQ / MOVNTDQ
        st128(rd_xmm(r));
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
        } else if (sub == 3 || sub == 7) { // PSRLDQ / PSLLDQ (byte shift)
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
        else for (uint32_t i = 0; i < 4; ++i) d.i32[i] = static_cast<int32_t>(a.i16[2 * i]) * b.i16[2 * i] + static_cast<int32_t>(a.i16[2 * i + 1]) * b.i16[2 * i + 1];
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
            d.i32[0] = p66 ? trunc_i32(s.f64[0]) : round_nearest_i32(s.f64[0]);
            d.i32[1] = p66 ? trunc_i32(s.f64[1]) : round_nearest_i32(s.f64[1]);
        } else {
            return false;
        }
        wr_xmm(r, d);
        break;
    }
    case 0xF0: { // LDDQU (F2)
        if (!f2 || !mem) return false;
        const Xmm s = ld128();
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

} // namespace vrtl
