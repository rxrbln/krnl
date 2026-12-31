// vrtl: 64-bit IEEE-754 double x87 FPU emulation for software execution
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "interp.h"

#include "libc/math.h"
#include "libc/string.h"
#include "machine.h"
#include "x86_alu.h"

namespace vrtl {

using namespace hw;

namespace {

constexpr uint16_t kC0 = 1u << 8, kC1 = 1u << 9, kC2 = 1u << 10, kC3 = 1u << 14;

double read_f32(uint64_t raw) {
    const uint32_t bits = static_cast<uint32_t>(raw);
    float v = 0;
    memcpy(&v, &bits, sizeof(v));
    return static_cast<double>(v);
}

uint32_t write_f32(double v) {
    const float f = static_cast<float>(v);
    uint32_t bits = 0;
    memcpy(&bits, &f, sizeof(bits));
    return bits;
}

double read_f64(uint64_t raw) {
    double v = 0;
    memcpy(&v, &raw, sizeof(v));
    return v;
}

uint64_t write_f64(double v) {
    uint64_t bits = 0;
    memcpy(&bits, &v, sizeof(bits));
    return bits;
}

// Converts an 80-bit x87 memory operand to 64-bit IEEE-754 double.
double from_f80(const uint8_t b[10]) {
    uint64_t sig = 0;
    uint16_t se = 0;
    memcpy(&sig, b, 8);
    memcpy(&se, b + 8, 2);
    const bool sign = (se & 0x8000u) != 0;
    const int exp = (se & 0x7FFFu);
    if (exp == 0 && sig == 0) return sign ? -0.0 : 0.0;
    if (exp == 0x7FFF) {
        if ((sig & 0x7FFFFFFFFFFFFFFFull) == 0) return sign ? -INFINITY : INFINITY;
        return NAN;
    }
    const int eff_exp = exp == 0 ? 1 : exp;
    const double v = ldexp(static_cast<double>(sig), eff_exp - 16383 - 63);
    return sign ? -v : v;
}

// Converts a 64-bit IEEE-754 double to an 80-bit x87 memory operand.
void to_f80(double v, uint8_t b[10]) {
    uint64_t bits = write_f64(v);
    const uint16_t sign = static_cast<uint16_t>((bits >> 48) & 0x8000u);
    const uint64_t exp64 = (bits >> 52) & 0x7FFu;
    const uint64_t frac = bits & 0x000FFFFFFFFFFFFFull;
    uint64_t sig = 0;
    uint16_t se = sign;
    if (exp64 == 0) {
        if (frac != 0) {
            int e = 16383 - 1022;
            uint64_t m = frac << 11;
            while ((m & (1ull << 63)) == 0) m <<= 1, --e;
            sig = m, se = static_cast<uint16_t>(sign | static_cast<uint16_t>(e));
        }
    } else if (exp64 == 0x7FFu) {
        se = static_cast<uint16_t>(sign | 0x7FFFu);
        sig = (1ull << 63) | (frac << 11);
    } else {
        se = static_cast<uint16_t>(sign | static_cast<uint16_t>(exp64 - 1023u + 16383u));
        sig = (1ull << 63) | (frac << 11);
    }
    memcpy(b, &sig, 8);
    memcpy(b + 8, &se, 2);
}

double round_cw(double v, uint16_t cw) {
    switch ((cw >> 10) & 3u) {
    case 1: return floor(v);
    case 2: return ceil(v);
    case 3: return trunc(v);
    default: return rint(v);
    }
}

uint16_t to_i16(const X87& f, double v, bool& invalid, bool truncate = false) {
    const double r = truncate ? trunc(v) : round_cw(v, f.cw);
    if (!isfinite(r) || r < -32768.0 || r > 32767.0) {
        invalid = true;
        return 0x8000u;
    }
    return static_cast<uint16_t>(static_cast<int16_t>(r));
}

uint32_t to_i32(const X87& f, double v, bool& invalid, bool truncate = false) {
    const double r = truncate ? trunc(v) : round_cw(v, f.cw);
    if (!isfinite(r) || r < -2147483648.0 || r > 2147483647.0) {
        invalid = true;
        return 0x80000000u;
    }
    return static_cast<uint32_t>(static_cast<int32_t>(r));
}

uint64_t to_i64(const X87& f, double v, bool& invalid, bool truncate = false) {
    const double r = truncate ? trunc(v) : round_cw(v, f.cw);
    if (!isfinite(r) || r < -9223372036854775808.0 || r >= 9223372036854775808.0) {
        invalid = true;
        return 0x8000000000000000ull;
    }
    return static_cast<uint64_t>(static_cast<int64_t>(r));
}

void set_cc(X87& f, double a, double b) {
    f.sw &= static_cast<uint16_t>(~(kC0 | kC1 | kC2 | kC3));
    if (isnan(a) || isnan(b)) f.sw |= kC0 | kC2 | kC3;
    else if (a < b) f.sw |= kC0;
    else if (a == b) f.sw |= kC3;
}

void set_eflags_cc(uint64_t& rflags, double a, double b) {
    rflags &= ~(kEflagsZf | kEflagsPf | kEflagsCf | kEflagsOf | kEflagsSf | kEflagsAf);
    if (isnan(a) || isnan(b)) rflags |= kEflagsZf | kEflagsPf | kEflagsCf;
    else if (a < b) rflags |= kEflagsCf;
    else if (a == b) rflags |= kEflagsZf;
}

double arith(X87& f, uint32_t op, double a, double b) {
    switch (op) {
    case 0:
        if (isinf(a) && isinf(b) && signbit(a) != signbit(b)) f.raise(X87::kExcInvalid);
        return a + b;
    case 1:
        if ((a == 0.0 && isinf(b)) || (b == 0.0 && isinf(a))) f.raise(X87::kExcInvalid);
        return a * b;
    case 4:
        if (isinf(a) && isinf(b) && signbit(a) == signbit(b)) f.raise(X87::kExcInvalid);
        return a - b;
    case 5:
        if (isinf(a) && isinf(b) && signbit(a) == signbit(b)) f.raise(X87::kExcInvalid);
        return b - a;
    case 6:
        if (b == 0.0) f.raise((a == 0.0 || isnan(a)) ? X87::kExcInvalid : X87::kExcZeroDiv);
        else if (isinf(a) && isinf(b)) f.raise(X87::kExcInvalid);
        return a / b;
    case 7:
        if (a == 0.0) f.raise((b == 0.0 || isnan(b)) ? X87::kExcInvalid : X87::kExcZeroDiv);
        else if (isinf(a) && isinf(b)) f.raise(X87::kExcInvalid);
        return b / a;
    default: return a;
    }
}

} // namespace

bool Interpreter::step_x87(const Insn& in) {
    if (!_machine.vm().software()) return false;
    const uint32_t op = in.op;
    const uint64_t next = _g.rip + in.len;
    if (op == 0x9B) { // FWAIT / WAIT
        if (_x87.unmasked_error()) {
            _machine.fpu_error();
            _last = true;
        }
        _g.rip = next;
        return true;
    }
    const uint32_t reg = in.reg & 7u, rm = in.rm & 7u;
    const bool mem = in.mod != 3;
    auto addr = [&](uint32_t bytes, bool write) { return linear(in.seg, offset(in), bytes, write); };

    switch (op) {
    case 0xD8: {
        const double b = mem ? read_f32(load(addr(4, false), 4)) : _x87.reg(rm);
        if (!_ok) return false;
        if (reg == 2 || reg == 3) {
            set_cc(_x87, _x87.reg(0), b);
            if (reg == 3) _x87.pop();
        } else {
            _x87.reg(0) = arith(_x87, reg, _x87.reg(0), b);
            _x87.refresh_tag(0);
        }
        break;
    }
    case 0xD9:
        if (mem) {
            switch (reg) {
            case 0: {
                const double v = read_f32(load(addr(4, false), 4));
                if (!_ok) return false;
                _x87.push(v);
                break;
            }
            case 2: case 3:
                store(addr(4, true), 4, write_f32(_x87.reg(0)));
                if (!_ok) return false;
                if (reg == 3) _x87.pop();
                break;
            case 4: { // FLDENV
                const uint32_t env = in.size == 2 ? 14u : 28u;
                const uint32_t stride = in.size == 2 ? 2u : 4u;
                const uint64_t va = addr(env, false);
                const uint16_t cw = static_cast<uint16_t>(load(va, 2));
                const uint16_t sw = static_cast<uint16_t>(load(va + stride, 2));
                const uint16_t tw = static_cast<uint16_t>(load(va + stride * 2u, 2));
                if (!_ok) return false;
                _x87.cw = cw, _x87.sw = sw, _x87.tw = tw;
                break;
            }
            case 5: {
                const uint16_t cw = static_cast<uint16_t>(load(addr(2, false), 2));
                if (!_ok) return false;
                _x87.cw = cw;
                break;
            }
            case 6: { // FNSTENV
                const uint32_t env = in.size == 2 ? 14u : 28u;
                const uint32_t stride = in.size == 2 ? 2u : 4u;
                const uint64_t va = addr(env, true);
                for (uint32_t i = 0; i < env; ++i) store(va + i, 1, 0);
                store(va, 2, _x87.cw);
                store(va + stride, 2, _x87.sw);
                store(va + stride * 2u, 2, _x87.tw);
                if (!_ok) return false;
                _x87.cw |= 0x3Fu;
                break;
            }
            case 7:
                store(addr(2, true), 2, _x87.cw);
                if (!_ok) return false;
                break;
            default: return false;
            }
        } else {
            const uint32_t sub = reg << 3 | rm;
            if (reg == 0) {
                if (_x87.has_i64(rm)) _x87.push_i64(_x87.reg_i64(rm));
                else _x87.push(_x87.reg(rm));
            } else if (reg == 1) {
                const uint32_t p0 = _x87.phys(0), pm = _x87.phys(rm);
                const uint16_t t0 = _x87.tag(0), tm = _x87.tag(rm);
                const double t = _x87.st[p0];
                _x87.st[p0] = _x87.st[pm], _x87.st[pm] = t;
                _x87.set_tag_phys(p0, tm), _x87.set_tag_phys(pm, t0);
                _x87.swap_i64_phys(p0, pm);
            } else switch (sub) {
            case 0x10: break; // FNOP
            case 0x20: {
                _x87.reg(0) = -_x87.reg(0);
                if (_x87.has_i64(0)) {
                    const int64_t iv = _x87.reg_i64(0);
                    if (iv != (-9223372036854775807ll - 1ll)) _x87.set_i64_phys(_x87.phys(0), -iv);
                    else _x87.clear_i64(0);
                }
                break;
            }
            case 0x21: {
                _x87.reg(0) = fabs(_x87.reg(0));
                if (_x87.has_i64(0)) {
                    const int64_t iv = _x87.reg_i64(0);
                    if (iv != (-9223372036854775807ll - 1ll)) _x87.set_i64_phys(_x87.phys(0), iv < 0 ? -iv : iv);
                    else _x87.clear_i64(0);
                }
                break;
            }
            case 0x24: set_cc(_x87, _x87.reg(0), 0.0); break;
            case 0x25: { // FXAM
                const double v = _x87.reg(0);
                _x87.sw &= static_cast<uint16_t>(~(kC0 | kC1 | kC2 | kC3));
                if (signbit(v)) _x87.sw |= kC1;
                if (_x87.is_empty(0)) _x87.sw |= kC0 | kC3;
                else if (isnan(v)) _x87.sw |= kC0;
                else if (isinf(v)) _x87.sw |= kC0 | kC2;
                else if (v == 0.0) _x87.sw |= kC3;
                else if (fabs(v) < 2.2250738585072014e-308) _x87.sw |= kC2 | kC3; // subnormal
                else _x87.sw |= kC2;
                break;
            }
            case 0x28: _x87.push(1.0); break;
            case 0x29: _x87.push(3.32192809488736234787); break; // log2(10)
            case 0x2A: _x87.push(1.44269504088896340736); break; // log2(e)
            case 0x2B: _x87.push(3.14159265358979323846); break; // pi
            case 0x2C: _x87.push(0.30102999566398119521); break; // log10(2)
            case 0x2D: _x87.push(0.69314718055994530942); break; // ln(2)
            case 0x2E: _x87.push(0.0); break;
            case 0x30: _x87.reg(0) = exp2(_x87.reg(0)) - 1.0; _x87.refresh_tag(0); break;
            case 0x31: {
                const double x = _x87.pop();
                if (x < 0.0) _x87.raise(X87::kExcInvalid);
                else if (x == 0.0) _x87.raise(X87::kExcZeroDiv);
                _x87.reg(0) *= log2(x);
                _x87.refresh_tag(0);
                break;
            }
            case 0x32: _x87.reg(0) = tan(_x87.reg(0)); _x87.refresh_tag(0); _x87.push(1.0); _x87.sw &= static_cast<uint16_t>(~kC2); break;
            case 0x33: { const double x = _x87.pop(); _x87.reg(0) = atan2(_x87.reg(0), x); _x87.refresh_tag(0); break; }
            case 0x34: { // FXTRACT
                const double v = _x87.reg(0);
                if (isnan(v)) {
                    _x87.push(v);
                } else if (isinf(v)) {
                    _x87.reg(0) = INFINITY;
                    _x87.refresh_tag(0);
                    _x87.push(v);
                } else if (v == 0.0) {
                    _x87.raise(X87::kExcZeroDiv);
                    _x87.reg(0) = -INFINITY;
                    _x87.refresh_tag(0);
                    _x87.push(v);
                } else {
                    int exp = 0;
                    const double m = frexp(v, &exp);
                    _x87.reg(0) = static_cast<double>(exp - 1);
                    _x87.refresh_tag(0);
                    _x87.push(m * 2.0);
                }
                break;
            }
            case 0x35: { // FPREM1
                int q = 0;
                const double a = _x87.reg(0), b = _x87.reg(1);
                if (b == 0.0 || isinf(a)) _x87.raise(X87::kExcInvalid);
                _x87.reg(0) = remquo(a, b, &q);
                _x87.refresh_tag(0);
                _x87.sw &= static_cast<uint16_t>(~(kC0 | kC1 | kC2 | kC3));
                const uint32_t uq = q < 0 ? (0u - static_cast<uint32_t>(q)) : static_cast<uint32_t>(q);
                if (uq & 1u) _x87.sw |= kC1;
                if (uq & 2u) _x87.sw |= kC3;
                if (uq & 4u) _x87.sw |= kC0;
                break;
            }
            case 0x36: // FDECSTP
                _x87.set_top((_x87.top() - 1u) & 7u);
                _x87.sw &= static_cast<uint16_t>(~kC1);
                break;
            case 0x37: // FINCSTP
                _x87.set_top((_x87.top() + 1u) & 7u);
                _x87.sw &= static_cast<uint16_t>(~kC1);
                break;
            case 0x38: { // FPREM
                const double a = _x87.reg(0), b = _x87.reg(1);
                if (b == 0.0 || isinf(a)) _x87.raise(X87::kExcInvalid);
                const double r = fmod(a, b);
                _x87.reg(0) = r;
                _x87.refresh_tag(0);
                _x87.sw &= static_cast<uint16_t>(~(kC0 | kC1 | kC2 | kC3));
                if (isfinite(a) && isfinite(b) && b != 0.0) {
                    const double ab = fabs(b);
                    const double r8 = ab < 1e300 ? fmod(fabs(a), ldexp(ab, 3)) : fabs(a);
                    const double diff = r8 - fabs(r);
                    const double qd = diff > 0.0 ? trunc(diff / ab + 0.5) : 0.0;
                    const uint32_t uq = (isfinite(qd) && qd >= 0.0 && qd < 4294967296.0) ? (static_cast<uint32_t>(qd) & 7u) : 0u;
                    if (uq & 1u) _x87.sw |= kC1;
                    if (uq & 2u) _x87.sw |= kC3;
                    if (uq & 4u) _x87.sw |= kC0;
                }
                break;
            }
            case 0x39: { // FYL2XP1
                const double x = _x87.pop();
                if (x < -1.0 || (_x87.reg(0) == 0.0 && (x == -1.0 || isinf(x)))) _x87.raise(X87::kExcInvalid);
                else if (x == -1.0) _x87.raise(X87::kExcZeroDiv);
                _x87.reg(0) *= log1p(x) * 1.44269504088896340736;
                _x87.refresh_tag(0);
                break;
            }
            case 0x3A: {
                if (_x87.reg(0) < 0.0) _x87.raise(X87::kExcInvalid);
                _x87.reg(0) = sqrt(_x87.reg(0));
                _x87.refresh_tag(0);
                break;
            }
            case 0x3B: { const double v = _x87.reg(0); _x87.reg(0) = sin(v); _x87.refresh_tag(0); _x87.push(cos(v)); _x87.sw &= static_cast<uint16_t>(~kC2); break; }
            case 0x3C: _x87.reg(0) = round_cw(_x87.reg(0), _x87.cw); _x87.refresh_tag(0); break;
            case 0x3D: {
                const double s = _x87.reg(1);
                if (isnan(s)) _x87.reg(0) = NAN;
                else {
                    const double t = trunc(s);
                    const int exp = t > 32768.0 ? 32768 : t < -32768.0 ? -32768 : static_cast<int>(t);
                    _x87.reg(0) = ldexp(_x87.reg(0), exp);
                }
                _x87.refresh_tag(0);
                break;
            }
            case 0x3E: _x87.reg(0) = sin(_x87.reg(0)); _x87.refresh_tag(0); _x87.sw &= static_cast<uint16_t>(~kC2); break;
            case 0x3F: _x87.reg(0) = cos(_x87.reg(0)); _x87.refresh_tag(0); _x87.sw &= static_cast<uint16_t>(~kC2); break;
            default: return false;
            }
        }
        break;
    case 0xDA:
        if (mem) {
            const double b = static_cast<double>(static_cast<int32_t>(load(addr(4, false), 4)));
            if (!_ok) return false;
            if (reg == 2 || reg == 3) {
                set_cc(_x87, _x87.reg(0), b);
                if (reg == 3) _x87.pop();
            } else {
                _x87.reg(0) = arith(_x87, reg, _x87.reg(0), b);
                _x87.refresh_tag(0);
            }
        } else if (reg == 5 && rm == 1) { // FUCOMPP
            set_cc(_x87, _x87.reg(0), _x87.reg(1));
            _x87.pop(), _x87.pop();
        } else if (reg < 4) { // FCMOVB/E/BE/U
            constexpr uint32_t kCc[] = {0x2, 0x4, 0x6, 0xA};
            if (Alu{_g.rflags, 4}.condition(kCc[reg])) {
                _x87.reg(0) = _x87.reg(rm);
                _x87.set_tag_phys(_x87.phys(0), _x87.tag(rm));
                _x87.copy_i64_phys(_x87.phys(0), _x87.phys(rm));
            }
        } else {
            return false;
        }
        break;
    case 0xDB:
        if (mem) {
            switch (reg) {
            case 0: {
                const int32_t v = static_cast<int32_t>(load(addr(4, false), 4));
                if (!_ok) return false;
                _x87.push(static_cast<double>(v));
                break;
            }
            case 1: { // FISTTP m32int (SSE3)
                bool inv = false;
                const uint32_t iv = to_i32(_x87, _x87.reg(0), inv, true);
                store(addr(4, true), 4, iv);
                if (!_ok) return false;
                if (inv) _x87.raise(X87::kExcInvalid);
                _x87.pop();
                break;
            }
            case 2: case 3: {
                bool inv = false;
                const uint32_t iv = to_i32(_x87, _x87.reg(0), inv);
                store(addr(4, true), 4, iv);
                if (!_ok) return false;
                if (inv) _x87.raise(X87::kExcInvalid);
                if (reg == 3) _x87.pop();
                break;
            }
            case 5: {
                const uint64_t va = addr(10, false);
                uint8_t b[10];
                for (uint32_t i = 0; i < 10; ++i) b[i] = static_cast<uint8_t>(load(va + i, 1));
                if (!_ok) return false;
                uint64_t sig = 0;
                uint16_t se = 0;
                memcpy(&sig, b, 8);
                memcpy(&se, b + 8, 2);
                int64_t iv = 0;
                if (X87::f80_to_i64(sig, se, iv)) _x87.push_i64(iv);
                else _x87.push(from_f80(b));
                break;
            }
            case 7: {
                const uint64_t va = addr(10, true);
                uint8_t b[10];
                if (_x87.has_i64(0)) {
                    uint64_t sig = 0;
                    uint16_t se = 0;
                    X87::i64_to_f80(_x87.reg_i64(0), sig, se);
                    memcpy(b, &sig, 8);
                    memcpy(b + 8, &se, 2);
                } else {
                    to_f80(_x87.reg(0), b);
                }
                for (uint32_t i = 0; i < 10; ++i) store(va + i, 1, b[i]);
                if (!_ok) return false;
                _x87.pop();
                break;
            }
            default: return false;
            }
        } else if (reg < 4) { // FCMOVNB/NE/NBE/NU
            constexpr uint32_t kCc[] = {0x3, 0x5, 0x7, 0xB};
            if (Alu{_g.rflags, 4}.condition(kCc[reg])) {
                _x87.reg(0) = _x87.reg(rm);
                _x87.set_tag_phys(_x87.phys(0), _x87.tag(rm));
                _x87.copy_i64_phys(_x87.phys(0), _x87.phys(rm));
            }
        } else if (reg == 4 && rm == 2) {
            _x87.clear_exceptions(); // FNCLEX
        } else if (reg == 4 && rm == 3) {
            _x87.reset(); // FNINIT
        } else if (reg == 4 && (rm == 0 || rm == 1 || rm == 4)) {
            // FNENI (DB E0), FNDISI (DB E1), FNSETPM (DB E4): legacy 8087/287 NOPs on 387+
        } else if (reg == 5 || reg == 6) {
            set_eflags_cc(_g.rflags, _x87.reg(0), _x87.reg(rm)); // FUCOMI / FCOMI
        } else {
            return false;
        }
        break;
    case 0xDC:
        if (mem) {
            const double b = read_f64(load(addr(8, false), 8));
            if (!_ok) return false;
            if (reg == 2 || reg == 3) {
                set_cc(_x87, _x87.reg(0), b);
                if (reg == 3) _x87.pop();
            } else {
                _x87.reg(0) = arith(_x87, reg, _x87.reg(0), b);
                _x87.refresh_tag(0);
            }
        } else {
            if (reg == 2 || reg == 3) return false;
            constexpr uint32_t kMap[] = {0, 1, 0, 0, 5, 4, 7, 6}; // DC C0..FF: ST(i) op= ST(0) (sub/div reversed in encoding)
            _x87.reg(rm) = arith(_x87, kMap[reg], _x87.reg(rm), _x87.reg(0));
            _x87.refresh_tag(rm);
        }
        break;
    case 0xDD:
        if (mem) {
            switch (reg) {
            case 0: {
                const double v = read_f64(load(addr(8, false), 8));
                if (!_ok) return false;
                _x87.push(v);
                break;
            }
            case 1: { // FISTTP m64int (SSE3)
                bool inv = false;
                const uint64_t iv = _x87.has_i64(0) ? static_cast<uint64_t>(_x87.reg_i64(0)) : to_i64(_x87, _x87.reg(0), inv, true);
                store(addr(8, true), 8, iv);
                if (!_ok) return false;
                if (inv) _x87.raise(X87::kExcInvalid);
                _x87.pop();
                break;
            }
            case 2: case 3:
                store(addr(8, true), 8, write_f64(_x87.reg(0)));
                if (!_ok) return false;
                if (reg == 3) _x87.pop();
                break;
            case 4: { // FRSTOR
                const uint32_t env = in.size == 2 ? 14u : 28u;
                const uint32_t stride = in.size == 2 ? 2u : 4u;
                const uint64_t va = addr(env + 80u, false);
                const uint16_t cw = static_cast<uint16_t>(load(va, 2));
                const uint16_t sw = static_cast<uint16_t>(load(va + stride, 2));
                const uint16_t tw = static_cast<uint16_t>(load(va + stride * 2u, 2));
                double regs[8]{};
                int64_t i64_regs[8]{};
                uint8_t i64_valid = 0;
                for (uint32_t i = 0; i < 8; ++i) {
                    uint8_t b[10];
                    for (uint32_t j = 0; j < 10; ++j) b[j] = static_cast<uint8_t>(load(va + env + i * 10u + j, 1));
                    uint64_t sig = 0;
                    uint16_t se = 0;
                    memcpy(&sig, b, 8);
                    memcpy(&se, b + 8, 2);
                    if (X87::f80_to_i64(sig, se, i64_regs[i])) i64_valid |= static_cast<uint8_t>(1u << i);
                    regs[i] = from_f80(b);
                }
                if (!_ok) return false;
                _x87.cw = cw, _x87.sw = sw, _x87.tw = tw, _x87.i64_mask = 0;
                for (uint32_t i = 0; i < 8; ++i) {
                    _x87.reg(i) = regs[i];
                    if ((i64_valid >> i) & 1u) _x87.set_i64_phys(_x87.phys(i), i64_regs[i]);
                }
                break;
            }
            case 6: { // FNSAVE
                const uint32_t env = in.size == 2 ? 14u : 28u;
                const uint32_t stride = in.size == 2 ? 2u : 4u;
                const uint64_t va = addr(env + 80u, true);
                for (uint32_t i = 0; i < env; ++i) store(va + i, 1, 0);
                store(va, 2, _x87.cw);
                store(va + stride, 2, _x87.sw);
                store(va + stride * 2u, 2, _x87.tw);
                for (uint32_t i = 0; i < 8; ++i) {
                    uint8_t b[10];
                    if (_x87.has_i64(i)) {
                        uint64_t sig = 0;
                        uint16_t se = 0;
                        X87::i64_to_f80(_x87.reg_i64(i), sig, se);
                        memcpy(b, &sig, 8);
                        memcpy(b + 8, &se, 2);
                    } else {
                        to_f80(_x87.reg(i), b);
                    }
                    for (uint32_t j = 0; j < 10; ++j) store(va + env + i * 10u + j, 1, b[j]);
                }
                if (!_ok) return false;
                _x87.reset();
                break;
            }
            case 7:
                store(addr(2, true), 2, _x87.sw);
                if (!_ok) return false;
                break;
            default: return false;
            }
        } else {
            switch (reg) {
            case 0: _x87.tw |= static_cast<uint16_t>(3u << (((_x87.top() + rm) & 7u) * 2u)); _x87.clear_i64(rm); break; // FFREE
            case 2: _x87.reg(rm) = _x87.reg(0); _x87.set_tag_phys(_x87.phys(rm), _x87.tag(0)); _x87.copy_i64_phys(_x87.phys(rm), _x87.phys(0)); break;
            case 3: _x87.reg(rm) = _x87.reg(0); _x87.set_tag_phys(_x87.phys(rm), _x87.tag(0)); _x87.copy_i64_phys(_x87.phys(rm), _x87.phys(0)); _x87.pop(); break;
            case 4: set_cc(_x87, _x87.reg(0), _x87.reg(rm)); break;
            case 5: set_cc(_x87, _x87.reg(0), _x87.reg(rm)); _x87.pop(); break;
            default: return false;
            }
        }
        break;
    case 0xDE:
        if (mem) {
            const double b = static_cast<double>(static_cast<int16_t>(load(addr(2, false), 2)));
            if (!_ok) return false;
            if (reg == 2 || reg == 3) {
                set_cc(_x87, _x87.reg(0), b);
                if (reg == 3) _x87.pop();
            } else {
                _x87.reg(0) = arith(_x87, reg, _x87.reg(0), b);
                _x87.refresh_tag(0);
            }
        } else if (reg == 3 && rm == 1) { // FCOMPP
            set_cc(_x87, _x87.reg(0), _x87.reg(1));
            _x87.pop(), _x87.pop();
        } else {
            if (reg == 2 || reg == 3) return false;
            constexpr uint32_t kMap[] = {0, 1, 0, 0, 5, 4, 7, 6};
            _x87.reg(rm) = arith(_x87, kMap[reg], _x87.reg(rm), _x87.reg(0));
            _x87.refresh_tag(rm);
            _x87.pop();
        }
        break;
    case 0xDF:
        if (mem) {
            switch (reg) {
            case 0: {
                const int16_t v = static_cast<int16_t>(load(addr(2, false), 2));
                if (!_ok) return false;
                _x87.push(static_cast<double>(v));
                break;
            }
            case 1: { // FISTTP m16int (SSE3)
                bool inv = false;
                const uint16_t iv = to_i16(_x87, _x87.reg(0), inv, true);
                store(addr(2, true), 2, iv);
                if (!_ok) return false;
                if (inv) _x87.raise(X87::kExcInvalid);
                _x87.pop();
                break;
            }
            case 2: case 3: {
                bool inv = false;
                const uint16_t iv = to_i16(_x87, _x87.reg(0), inv);
                store(addr(2, true), 2, iv);
                if (!_ok) return false;
                if (inv) _x87.raise(X87::kExcInvalid);
                if (reg == 3) _x87.pop();
                break;
            }
            case 4: { // FBLD m80bcd
                const uint64_t va = addr(10, false);
                uint8_t b[10];
                for (uint32_t i = 0; i < 10; ++i) b[i] = static_cast<uint8_t>(load(va + i, 1));
                if (!_ok) return false;
                double v = 0.0;
                for (int i = 8; i >= 0; --i) v = v * 100.0 + static_cast<double>((b[i] >> 4) * 10u + (b[i] & 0xFu));
                _x87.push((b[9] & 0x80u) ? -v : v);
                break;
            }
            case 5: {
                const int64_t v = static_cast<int64_t>(load(addr(8, false), 8));
                if (!_ok) return false;
                _x87.push_i64(v);
                break;
            }
            case 6: { // FBSTP m80bcd
                const uint64_t va = addr(10, true);
                const double r = round_cw(_x87.reg(0), _x87.cw);
                uint8_t b[10]{};
                if (!isfinite(r) || fabs(r) >= 1e18) {
                    _x87.raise(X87::kExcInvalid);
                    b[7] = 0xC0u, b[8] = 0xFFu, b[9] = 0xFFu;
                } else {
                    uint64_t n = static_cast<uint64_t>(fabs(r));
                    for (uint32_t i = 0; i < 9; ++i) {
                        const uint32_t pair = static_cast<uint32_t>(n % 100u);
                        n /= 100u;
                        b[i] = static_cast<uint8_t>(((pair / 10u) << 4) | (pair % 10u));
                    }
                    if (signbit(r)) b[9] = 0x80u;
                }
                for (uint32_t i = 0; i < 10; ++i) store(va + i, 1, b[i]);
                if (!_ok) return false;
                _x87.pop();
                break;
            }
            case 7: {
                bool inv = false;
                const uint64_t iv = _x87.has_i64(0) ? static_cast<uint64_t>(_x87.reg_i64(0)) : to_i64(_x87, _x87.reg(0), inv);
                store(addr(8, true), 8, iv);
                if (!_ok) return false;
                if (inv) _x87.raise(X87::kExcInvalid);
                _x87.pop();
                break;
            }
            default: return false;
            }
        } else if (reg == 0) { // FFREEP ST(i) (0xDF C0+i)
            _x87.set_tag_phys(_x87.phys(rm), 3u);
            _x87.clear_i64(rm);
            _x87.pop();
        } else if (reg == 4 && rm == 0) { // FNSTSW AX
            set_reg(0, 2, true, _x87.sw);
        } else if (reg == 5 || reg == 6) { // FUCOMIP / FCOMIP
            set_eflags_cc(_g.rflags, _x87.reg(0), _x87.reg(rm));
            _x87.pop();
        } else {
            return false;
        }
        break;
    default: return false;
    }
    _g.rip = next;
    return _ok;
}

} // namespace vrtl
