// vrtl: the registers and instructions of the x87 for software execution
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "x87.h"

#include "hw/x86_regs.h"
#include "libc/string.h"

namespace vrtl {

uint16_t X87::tags() const {
    uint32_t r = 0;
    for (uint32_t p = 0; p < 8; ++p) {
        const F80 v = get_phys(p);
        const uint32_t empty = (tw >> (p * 2u)) & 3u;
        r |= (empty ? empty : v.zero() ? 1u : v.normal() ? 0u : 2u) << (p * 2u);
    }
    return static_cast<uint16_t>(r);
}

void X87::set_tags(uint16_t tags) {
    for (uint32_t p = 0; p < 8; ++p) set_empty_phys(p, ((tags >> (p * 2u)) & 3u) == 3u);
}

void X87::narrow() {
    if ((cw & 0x300u) == 0x300u) return;
    for (uint32_t p = 0; p < 8; ++p) {
        if (!((wide >> p) & 1u)) continue;
        const bool empty = ((tw >> (p * 2u)) & 3u) == 3u;
        set_phys(p, get_phys(p)), set_empty_phys(p, empty);
    }
}

bool X87::extended(bool nearest) {
    if ((cw & (nearest ? 0xF00u : 0x300u)) != 0x300u || !masked()) return false;
    for (uint32_t p = 0; p < 8; ++p) {
        const F80 v = contents(p);
        if (v.unsupported() && ((tw >> (p * 2u)) & 3u) != 3u) return false;
        st[p] = v.sig, se[p] = v.se, wide = static_cast<uint8_t>(wide | 1u << p);
    }
    unseen = 0;
    return true;
}

void X87::push(F80 v) {
    const uint32_t t = phys(7);
    if (is_empty(7)) {
        sw &= static_cast<uint16_t>(~kC1Bit);
    } else {
        sw |= kExcStack | kC1Bit;
        raise(kExcInvalid);
        if (!(cw & kExcInvalid)) return;
        v = F80::indefinite();
    }
    set_top(t);
    set(0, v);
}

bool X87::full() {
    if (is_empty(7)) return false;
    if (cw & kExcInvalid) set(0, F80::indefinite());
    push({});
    return true;
}

void X87::pop() {
    if (is_empty(0)) {
        sw = static_cast<uint16_t>((sw | kExcStack) & ~kC1Bit);
        raise(kExcInvalid);
        if (!(cw & kExcInvalid)) return;
    }
    set_empty_phys(top(), true);
    set_top(top() + 1u);
}

uint32_t X87::loads(uint32_t op, uint32_t reg) {
    switch (op) {
    case 0xD8: case 0xDA: return 4;
    case 0xD9: return reg == 0 ? 4 : 0;
    case 0xDB: return reg == 0 ? 4 : reg == 5 ? 10 : 0;
    case 0xDC: return 8;
    case 0xDD: return reg == 0 ? 8 : 0;
    case 0xDE: return 2;
    case 0xDF: return reg == 0 ? 2 : reg == 4 ? 10 : reg == 5 ? 8 : 0;
    default: return 0;
    }
}

uint32_t X87::stores(uint32_t op, uint32_t reg) {
    switch (op) {
    case 0xD9: return reg == 2 || reg == 3 ? 4 : 0;
    case 0xDB: return reg >= 1 && reg <= 3 ? 4 : reg == 7 ? 10 : 0;
    case 0xDD: return reg >= 1 && reg <= 3 ? 8 : 0;
    case 0xDF: return reg >= 1 && reg <= 3 ? 2 : reg == 6 ? 10 : reg == 7 ? 8 : 0;
    default: return 0;
    }
}

void X87::load(uint32_t op, uint32_t reg, Operand v) {
    F80 b;
    switch (op) {
    case 0xD8: case 0xD9: b = F80::from_f32(static_cast<uint32_t>(v.low)); break;
    case 0xDA: b = F80::from_i64(static_cast<int32_t>(v.low)); break;
    case 0xDB:
        if (reg == 0) b = F80::from_i64(static_cast<int32_t>(v.low));
        else b = {v.low, v.high}, unseen |= b.unsupported();
        break;
    case 0xDC: case 0xDD: b = F80::from_f64(v.low); break;
    case 0xDE: b = F80::from_i64(static_cast<int16_t>(v.low)); break;
    default:
        if (reg == 0) b = F80::from_i64(static_cast<int16_t>(v.low));
        else if (reg == 5) b = F80::from_i64(static_cast<int64_t>(v.low));
        else b = F80::from_bcd(v.low, v.high);
        break;
    }
    if (!(op & 1u)) {
        if (reg != 2 && reg != 3) (void)arithmetic(reg, 0, b);
        else if (compare(b, false) && reg == 3) pop();
        return;
    }
    if (b.signalling() && op != 0xDB) {
        raise(kExcInvalid), b.sig |= F80::kQuiet;
        if (!(cw & kExcInvalid)) return;
    }
    push(b);
}

X87::Operand X87::store(uint32_t op, uint32_t reg) {
    F80Unit u(cw);
    const F80 v = get(0);
    const bool truncate = reg == 1; // FISTTP
    Operand r;
    switch (op) {
    case 0xD9: r.low = u.to_f32(v); break;
    case 0xDB:
        if (reg == 7) r = {v.sig, v.se};
        else r.low = u.to_int(v, 4, truncate);
        break;
    case 0xDD: r.low = truncate ? u.to_int(v, 8, true) : u.to_f64(v); break;
    default:
        if (reg == 6) u.to_bcd(v, r.low, r.high);
        else r.low = u.to_int(v, reg == 7 ? 8 : 2, truncate);
        break;
    }
    pending = u.raised & static_cast<uint16_t>(~kExcPrecision);
    return r;
}

void X87::stored(uint32_t, uint32_t reg) {
    if (pending) raise(pending);
    if (reg != 2 && !refused()) pop();
}

bool X87::arithmetic(uint32_t kind, uint32_t to, F80 b) {
    F80Unit u(cw);
    const F80 a = get(to);
    F80 r;
    switch (kind) {
    case 0: r = u.add(a, b); break;
    case 1: r = u.mul(a, b); break;
    case 4: r = u.add(a, b, true); break;
    case 5: r = u.add(b, a, true); break;
    case 6: r = u.div(a, b); break;
    default: r = u.div(b, a); break;
    }
    if (!raise_from(u)) return false;
    set(to, r);
    return true;
}

void X87::arithmetic(uint32_t kind, uint32_t to, Source source, uint64_t b, bool pops) {
    bool done = false;
    switch (source) {
    case Source::kRegister: done = arithmetic(kind, to, get(static_cast<uint32_t>(b))); break;
    case Source::kFloat: done = arithmetic(kind, to, F80::from_f32(static_cast<uint32_t>(b))); break;
    case Source::kDouble: done = arithmetic(kind, to, F80::from_f64(b)); break;
    case Source::kInt: done = arithmetic(kind, to, F80::from_i64(static_cast<int64_t>(b))); break;
    }
    if (pops && done) pop();
}

bool X87::compare(F80 b, bool quiet) {
    static constexpr uint16_t kCodes[] = {kC0, kC3, 0, kC0 | kC2 | kC3};
    F80Unit u(cw);
    const F80Unit::Order order = u.compare(get(0), b, quiet);
    if (!raise_from(u)) return false;
    sw = static_cast<uint16_t>((sw & ~kCondition) | kCodes[static_cast<uint32_t>(order)]);
    return true;
}

uint32_t X87::compare_flags(uint32_t rm, bool quiet) {
    static constexpr uint32_t kFlags[] = {hw::kEflagsCf, hw::kEflagsZf, 0, hw::kEflagsZf | hw::kEflagsPf | hw::kEflagsCf};
    F80Unit u(cw);
    const F80Unit::Order order = u.compare(get(0), get(rm), quiet);
    return raise_from(u) ? kFlags[static_cast<uint32_t>(order)] : kNoFlags;
}

bool X87::execute(uint32_t op, uint32_t reg, uint32_t rm) {
    const uint32_t reversed = reg >= 4 ? reg ^ 1u : reg; // of the forms with the result in ST(i)
    switch (op) {
    case 0xD8:
        if (reg != 2 && reg != 3) return (void)arithmetic(reg, 0, get(rm)), true;
        if (compare(get(rm), false) && reg == 3) pop();
        return true;
    case 0xD9:
        if (reg == 0) {
            if (is_empty(rm)) {
                sw = static_cast<uint16_t>((sw | kExcStack) & ~kC1Bit);
                raise(kExcInvalid);
                if (!(cw & kExcInvalid)) return true;
                return push(F80::indefinite()), true;
            }
            return push(get(rm)), true;
        }
        if (reg == 1) {
            const F80 a = get(0), b = get(rm);
            const bool ea = is_empty(0), eb = is_empty(rm);
            set(0, b), set(rm, a);
            set_empty_phys(phys(0), eb), set_empty_phys(phys(rm), ea);
            return true;
        }
        return function(reg << 3 | rm);
    case 0xDA:
        if (reg != 5 || rm != 1) return false; // FUCOMPP
        if (compare(get(1), true)) pop(), pop();
        return true;
    case 0xDB:
        if (reg != 4 || rm > 4) return false;
        if (rm == 2) clear_exceptions();
        else if (rm == 3) reset();
        return true; // FNENI, FNDISI, FNSETPM: of the 8087 and 287
    case 0xDC:
        if (reg == 2 || reg == 3) return false;
        return (void)arithmetic(reversed, rm, get(0)), true;
    case 0xDD:
        switch (reg) {
        case 0: set_empty_phys(phys(rm), true); return true; // FFREE
        case 2: case 3: copy(rm, 0); break;
        case 4: case 5:
            if (!compare(get(rm), true)) return true;
            break;
        default: return false;
        }
        if (reg & 1u) pop();
        return true;
    case 0xDE:
        if (reg == 3 && rm == 1) { // FCOMPP
            if (compare(get(1), false)) pop(), pop();
            return true;
        }
        if (reg == 2 || reg == 3) return false;
        if (arithmetic(reversed, rm, get(0))) pop();
        return true;
    case 0xDF:
        if (reg != 0) return false;
        set_empty_phys(phys(rm), true), set_empty_phys(top(), true); // FFREEP: an empty top is no error
        set_top(top() + 1u);
        return true;
    default: return false;
    }
}

// 0xD9 with a register form from 0x10 on
bool X87::function(uint32_t which) {
    F80Unit u(cw);
    const F80 a = get(0);
    auto finish = [&](F80 v) {
        if (raise_from(u)) set(0, v);
        return true;
    };
    auto finish_popped = [&](F80 v) { // the result replaces ST(1)
        if (raise_from(u)) set(1, v), pop();
        return true;
    };
    switch (which) {
    case 0x10: return true; // FNOP
    case 0x20: return set(0, {a.sig, static_cast<uint16_t>(a.se ^ F80::kSign)}), true;
    case 0x21: return set(0, {a.sig, static_cast<uint16_t>(a.se & ~F80::kSign)}), true;
    case 0x24: return (void)compare({}, false), true;
    case 0x25: { // FXAM
        uint32_t c = a.neg() ? kC1Bit : 0u;
        if (is_empty(0)) c |= kC0 | kC3;
        else if (a.nan()) c |= kC0;
        else if (a.inf()) c |= kC0 | kC2;
        else if (a.zero()) c |= kC3;
        else if (a.exp() == 0) c |= kC2 | kC3;
        else if (a.normal()) c |= kC2;
        sw = static_cast<uint16_t>((sw & ~kCondition) | c);
        return true;
    }
    case 0x28: case 0x29: case 0x2A: case 0x2B: case 0x2C: case 0x2D: case 0x2E: return push(u.constant(static_cast<F80Unit::Constant>(which - 0x28u))), true;
    case 0x30: return finish(u.exp2m1(a));
    case 0x31: return finish_popped(u.ylog2(get(1), a));
    case 0x33: return finish_popped(u.atan2(get(1), a));
    case 0x39: return finish_popped(u.ylog2p1(get(1), a));
    case 0x34: { // FXTRACT
        if (full()) return true;
        F80 exponent;
        const F80 significand = u.extract(a, exponent);
        if (raise_from(u)) set(0, exponent), push(significand);
        return true;
    }
    case 0x35: case 0x38: { // FPREM1, FPREM
        uint32_t q = 0;
        bool partial = false;
        const F80 r = u.rem(a, get(1), which == 0x35, q, partial);
        if (!raise_from(u)) return true;
        set(0, r);
        const uint32_t c = r.nan() ? sw & (kC3 | kC0) // as the processors leave them
                         : partial    ? kC2
                                      : (q & 1u ? kC1Bit : 0u) | (q & 2u ? kC3 : 0u) | (q & 4u ? kC0 : 0u);
        sw = static_cast<uint16_t>((sw & ~kCondition) | c);
        return true;
    }
    case 0x36: case 0x37: // FDECSTP, FINCSTP
        set_top(which == 0x36 ? top() - 1u : top() + 1u);
        sw &= static_cast<uint16_t>(~kC1Bit);
        return true;
    case 0x3A: return finish(u.sqrt(a));
    case 0x3C: return finish(u.round_int(a));
    case 0x3D: return finish(u.scale(a, get(1)));
    case 0x32: case 0x3B: case 0x3E: case 0x3F: { // FPTAN, FSINCOS, FSIN, FCOS
        if (which <= 0x3B && full()) return true;
        if (!F80Unit::reducible(a)) return sw |= kC2, true;
        sw &= static_cast<uint16_t>(~kC2);
        if (which == 0x3F) return finish(u.cos(a));
        const F80 first = which == 0x32 ? u.tan(a) : u.sin(a);
        if (!raise_from(u)) return true;
        set(0, first);
        if (which == 0x32) push(a.nan() || a.inf() || a.unsupported() ? get(0) : u.constant(F80Unit::Constant::kOne));
        else if (which == 0x3B) push(u.cos(a));
        return true;
    }
    default: return false;
    }
}

} // namespace vrtl
