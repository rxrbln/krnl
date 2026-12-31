// vrtl: the 80-bit numbers of the x87 in the integer registers of a 64-bit host
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Fpu::kExtended: significands of 64 bits, rounding to the nearest where that matters and all exceptions masked. Each value is a
// significand and a word of sign and exponent; numbers with an exponent of kNear are normal. The others are left to F80Unit.

#ifdef GPU_HAVE_RIVR_JIT
#include "jit.h"
#include "jit_lower.h"

namespace vrtl {

namespace {
constexpr uint32_t kNearFirst = 0x3000, kNearBits = 13; // 2^-4095 to 2^4096: no sum, product or double nearby leaves the normal numbers
constexpr uint32_t kBias = 16383;
} // namespace

Extended Lowering::extended_get(uint32_t i) {
    const uint32_t s = (_env.x87_delta + i) & 7u;
    if (!_env.x87[s]) {
        const Value top = _b.load(4, _x87_top_slot), idx = s ? _b.op(::Op::Add, top, _b.c(s)) : top;
        _env.x87[s] = _b.load(8, x87_slot(idx)), _env.x87_se[s] = _b.load(2, x87_se_slot(idx));
        _env.x87_from[s] = nullptr;
    }
    return {_env.x87[s], _env.x87_se[s], _env.x87_from[s], _env.x87_from_bytes[s]};
}

void Lowering::extended_set(uint32_t i, Extended v) {
    x87_set(i, v.sig, false);
    const uint32_t s = (_env.x87_delta + i) & 7u;
    _env.x87_se[s] = v.se, _env.x87_from[s] = v.from, _env.x87_from_bytes[s] = v.from_bytes;
}

void Lowering::extended_push(Extended v) {
    x87_push(v.sig, false);
    const uint32_t s = _env.x87_delta & 7u;
    _env.x87_se[s] = v.se, _env.x87_from[s] = v.from, _env.x87_from_bytes[s] = v.from_bytes;
}

Extended Lowering::extended_call(uint32_t code, Extended a, Extended b) {
    const Value zero = _b.c(0), ses = _b.op(::Op::Or, a.se ? a.se : zero, b.se ? _b.op(::Op::Shl, b.se, _b.c(16)) : zero);
    const Value sig = _b.call(helper(Helper::kX87Number), {_state, _b.c(code), a.sig, b.sig ? b.sig : zero, ses}, true);
    return {sig, kept(2, offsetof(JitState, x87_high))};
}

Extended Lowering::extended_phi(Extended a, Extended b) {
    const auto phi = [&](Value x, Value y) {
        const Value p = _b.f->newInst(::Op::Phi, IT_W, _b.bb);
        addArg(p, x), addArg(p, y);
        return p;
    };
    const Extended r{phi(a.sig, b.sig), phi(a.se, b.se)};
    _b.add(r.sig), _b.add(r.se);
    return r;
}

// The result of the block that is being built, or for k what the helper makes of a and b
template <class F>
Extended Lowering::extended_or_call(Value k, uint32_t code, Extended a, Extended b, F usual) {
    Block *const fast = _b.block(), *const other = _b.block(), *const done = _b.block();
    _b.br(k, other, fast, RirBuilder::kNever);
    _b.bb = fast;
    const Extended r = usual(other);
    _b.br(done);
    _b.bb = other;
    const Extended o = extended_call(code, a, b);
    _b.br(done);
    _b.bb = done;
    return extended_phi(r, o);
}

// hi and lo with the leading bit in hi, to the nearest number of 64 bits and to the even one of two
Extended Lowering::extended_round(Value hi, Value lo, Value e, Value sign) {
    const Value up = _b.op(::Op::And, _b.op(::Op::ShrL, lo, _b.c(63)), _b.op(::Op::Or, is(::Op::Ne, _b.op(::Op::Shl, lo, _b.c(1)), _b.c(0)), hi));
    const Value sum = _b.op(::Op::Add, hi, up), over = is(::Op::Eq, sum, _b.c(0));
    return {_b.op(::Op::Or, sum, _b.op(::Op::Shl, over, _b.c(63))), _b.op(::Op::Or, _b.op(::Op::Add, e, over), sign)};
}

Extended Lowering::extended_arithmetic(uint32_t kind, Extended a, Extended b) {
    x87_nearest();
    if (kind == 5 || kind == 7) std::swap(a, b), --kind;
    if (kind == 6) return extended_call(kind, a, b);
    const Value c1 = _b.c(1), c63 = _b.c(63), kExp = _b.c(F80::kMaxExp), kSign = _b.c(F80::kSign);
    const Value ea = _b.op(::Op::And, a.se, kExp), eb = _b.op(::Op::And, b.se, kExp), first = _b.c(kNearFirst);
    const Value far = _b.op(::Op::ShrL, _b.op(::Op::Or, _b.op(::Op::Sub, ea, first), _b.op(::Op::Sub, eb, first)), _b.c(kNearBits));
    if (kind == 1)
        return extended_or_call(far, kind, a, b, [&](Block*) -> Extended {
            const Value hi = _b.op(::Op::MulHU, a.sig, b.sig), lo = _b.op(::Op::Mul, a.sig, b.sig), top = _b.op(::Op::ShrL, hi, c63), n = _b.flip(top);
            const Value e = _b.op(::Op::Add, _b.op(::Op::Sub, _b.op(::Op::Add, ea, eb), _b.c(kBias)), top);
            return extended_round(_b.op(::Op::Or, _b.op(::Op::Shl, hi, n), _b.op(::Op::And, _b.op(::Op::ShrL, lo, c63), n)), _b.op(::Op::Shl, lo, n), e,
                                  _b.op(::Op::And, _b.op(::Op::Xor, a.se, b.se), kSign));
        });
    return extended_or_call(far, kind, a, b, [&](Block* other) -> Extended {
        const Value sb = kind == 4 ? _b.op(::Op::Xor, b.se, kSign) : b.se;
        const Value swap = _b.op(::Op::Or, is(::Op::LtU, ea, eb), _b.op(::Op::And, is(::Op::Eq, ea, eb), is(::Op::LtU, a.sig, b.sig)));
        const Value x = _b.select(swap, b.sig, a.sig), y = _b.select(swap, a.sig, b.sig), se = _b.select(swap, sb, a.se); // the larger one first
        const Value e = _b.op(::Op::And, se, kExp), sign = _b.op(::Op::And, se, kSign), apart = _b.op(::Op::Sub, e, _b.op(::Op::Xor, _b.op(::Op::Xor, ea, eb), e));
        Block *const close = _b.block(), *const plus = _b.block(), *const minus = _b.block(), *const some = _b.block(), *const sum = _b.block();
        _b.br(is(::Op::LtU, apart, _b.c(64)), close, other, RirBuilder::kAlways);
        _b.bb = close;
        const Value yh = _b.op(::Op::ShrL, y, apart), yl = _b.op(::Op::Shl, _b.op(::Op::Shl, y, c1), _b.op(::Op::Xor, apart, c63));
        _b.br(_b.op(::Op::And, _b.op(::Op::Xor, a.se, sb), kSign), minus, plus);
        _b.bb = plus;
        const Value s = _b.op(::Op::Add, x, yh), c = is(::Op::LtU, s, x);
        const Value hp = _b.op(::Op::Or, _b.op(::Op::ShrL, s, c), _b.op(::Op::Shl, c, c63)), ep = _b.op(::Op::Add, e, c);
        const Value lp = _b.op(::Op::Or, _b.op(::Op::Or, _b.op(::Op::ShrL, yl, c), _b.op(::Op::And, yl, c)), _b.op(::Op::Shl, _b.op(::Op::And, s, c), c63));
        _b.br(sum);
        _b.bb = minus;
        const Value l = _b.op(::Op::Sub, _b.c(0), yl), h = _b.op(::Op::Sub, _b.op(::Op::Sub, x, yh), is(::Op::Ne, yl, _b.c(0)));
        _b.br(h, some, other, RirBuilder::kAlways);
        _b.bb = some;
        const Value n = _b.op(::Op::Clz, h, 64);
        const Value hm = _b.op(::Op::Or, _b.op(::Op::Shl, h, n), _b.op(::Op::ShrL, _b.op(::Op::ShrL, l, c1), _b.op(::Op::Xor, n, c63)));
        const Value lm = _b.op(::Op::Shl, l, n), em = _b.op(::Op::Sub, e, n);
        _b.br(sum);
        _b.bb = sum;
        const Extended v = extended_phi({hp, ep}, {hm, em});
        const Value lo = _b.f->newInst(::Op::Phi, IT_W, sum);
        addArg(lo, lp), addArg(lo, lm);
        _b.add(lo);
        return extended_round(v.sig, lo, v.se, sign);
    });
}

// A float or a double, of precision bits with the leading one and exp_bits of exponent
Extended Lowering::extended_from(Value bits, uint32_t precision, uint32_t exp_bits) {
    const uint32_t max = (1u << exp_bits) - 1u;
    const Value e = _b.op(::Op::And, _b.op(::Op::ShrL, bits, _b.c(precision - 1u)), _b.c(max));
    const Value other = is(::Op::LeU, _b.c(max - 1u), _b.op(::Op::Sub, e, _b.c(1)));
    return extended_or_call(other, precision == 24 ? JitCalls::kX87FromF32 : JitCalls::kX87FromF64, {bits, nullptr}, {}, [&](Block*) -> Extended {
        const Value sign = _b.op(::Op::Shl, _b.op(::Op::ShrL, bits, _b.c(precision - 1u + exp_bits)), _b.c(15));
        return {_b.op(::Op::Or, _b.op(::Op::Shl, bits, _b.c(64u - precision)), _b.c64(F80::kOne)), _b.op(::Op::Or, _b.op(::Op::Add, e, _b.c(kBias - (max >> 1))), sign)};
    });
}

Extended Lowering::extended_from_int(Value v) {
    const Value sign = _b.op(::Op::ShrL, v, _b.c(63)), minus = _b.op(::Op::Sub, _b.c(0), sign);
    const Value size = _b.op(::Op::Sub, _b.op(::Op::Xor, v, minus), minus), n = _b.op(::Op::Clz, _b.op(::Op::Or, size, _b.c(1)), 64);
    const Value se = _b.op(::Op::Or, _b.op(::Op::Sub, _b.c(kBias + 63u), n), _b.op(::Op::Shl, sign, _b.c(15)));
    return {_b.op(::Op::Shl, size, n), _b.select(v, se, _b.c(0))};
}

Value Lowering::extended_to(Extended v, uint32_t precision, uint32_t exp_bits) {
    x87_nearest();
    const uint32_t max = (1u << exp_bits) - 1u, low = 64u - precision;
    const Value e = _b.op(::Op::Sub, _b.op(::Op::And, v.se, _b.c(F80::kMaxExp)), _b.c(kBias - (max >> 1) + 1u)); // less one, for the leading bit
    const Value other = is(::Op::LeU, _b.c(max - 2u), e);
    return extended_or_call(other, precision == 24 ? JitCalls::kX87ToF32 : JitCalls::kX87ToF64, v, {}, [&](Block*) -> Extended {
               const Value m = _b.op(::Op::ShrL, v.sig, _b.c(low)), rest = _b.op(::Op::And, v.sig, _b.c64((1ull << low) - 1u));
               const Value up = is(::Op::LtU, _b.c64(1ull << (low - 1u)), _b.op(::Op::Add, rest, _b.op(::Op::And, m, _b.c(1))));
               const Value size = _b.op(::Op::Add, _b.op(::Op::Add, _b.op(::Op::Shl, e, _b.c(precision - 1u)), m), up);
               return {_b.op(::Op::Or, size, _b.op(::Op::Shl, _b.op(::Op::ShrL, v.se, _b.c(15)), _b.c(precision - 1u + exp_bits))), _b.c(0)};
           }).sig;
}

// The bits that a store of v writes, if v was loaded in the same format: programs copy memory by such pairs. Null: it has to be converted
Value Lowering::extended_copy(Extended v, uint32_t bytes, bool integer) {
    if (!v.from || (integer ? v.from_bytes < Extended::kInteger || v.from_bytes - Extended::kInteger > bytes : v.from_bytes != bytes)) return nullptr;
    if (integer) return v.from;
    const uint32_t quiet = bytes == 4 ? 22 : 51; // the load has made a signaling NaN a quiet one
    const Value size = _b.op(::Op::Shl, v.from, _b.c(bytes == 4 ? 33 : 1)), nan = is(::Op::LtU, _b.c64(bytes == 4 ? 0xFF00000000000000ull : 0xFFE0000000000000ull), size);
    return _b.op(::Op::Or, v.from, _b.op(::Op::Shl, nan, _b.c(quiet)));
}

// False: by the functions of X87
bool Lowering::extended_x87(const JitInsn& n) {
    const Insn& in = n.in;
    const uint32_t op = in.op, r = in.reg & 7u, rm = in.rm & 7u;
    const bool compares = r == 2 || r == 3;
    const auto arithmetic = [&](uint32_t to, uint32_t kind, Extended b) { extended_set(to, extended_arithmetic(kind, extended_get(to), b)); };
    const auto compare = [&](Extended b, bool quiet) { return extended_call(quiet ? JitCalls::kX87CompareQuiet : JitCalls::kX87Compare, extended_get(0), b).sig; };
    const auto status = [&](Value flags) { // CF, PF and ZF as C0, C2 and C3
        const size_t sw_off = offsetof(JitState, x87) + offsetof(X87, sw);
        keep(2, sw_off, _b.op(::Op::Or, _b.op(::Op::And, kept(2, sw_off), _b.c(0xFFFFu & ~uint32_t{X87::kCondition})), _b.op(::Op::Shl, flags, _b.c(8))));
    };
    const auto pop = [&](bool k) {
        if (k) x87_pop();
    };
    if (in.mod != 3) {
        const uint32_t loads = X87::loads(op, r), bytes = loads + X87::stores(op, r);
        const auto ld = [&](uint32_t size) {
            const Value ca = cached_addr(in, size, false);
            return ca ? guest_load(size, ca) : load(in.seg, offset(in), size);
        };
        if (op == 0xDF && (r == 4 || r == 6)) return false; // FBLD, FBSTP
        if (bytes == 10) {
            const Value ca = cached_addr(in, 10, !loads), first = ca ? nullptr : offset(in), more = ca ? _b.at(ca, 8) : _mode64 ? _b.at(first, 8) : _b.sum(first, _b.c(8));
            if (loads) {
                const Extended v{ca ? guest_load(8, ca) : load(in.seg, first, 8), ca ? guest_load(2, more) : load(in.seg, more, 2)};
                x87_only_if(_b.op(::Op::Or, _b.op(::Op::ShrL, v.sig, _b.c(63)), is(::Op::Eq, _b.op(::Op::And, v.se, _b.c(F80::kMaxExp)), _b.c(0)))); // no unsupported one
                return extended_push(v), true;
            }
            const Extended v = extended_get(0);
            if (ca) invalidate_cw_mem(), guest_store(8, ca, v.sig), guest_store(2, more, v.se);
            else store(in.seg, first, 8, v.sig), store(in.seg, more, 2, v.se);
            return x87_pop(), true;
        }
        if (loads) {
            const bool number = op == 0xD8 || op == 0xD9 || op == 0xDC || op == 0xDD;
            const Value from = number ? ld(loads) : _b.sext(ld(loads), loads);
            Extended v = !number ? extended_from_int(from) : loads == 4 ? extended_from(from, 24, 8) : extended_from(from, 53, 11);
            v.from = from, v.from_bytes = static_cast<uint8_t>(loads + (number ? 0 : Extended::kInteger));
            if (op & 1u) extended_push(v);
            else if (!compares) arithmetic(0, r, v);
            else status(compare(v, false)), pop(r == 3);
            return true;
        }
        const bool number = op == 0xD9 || (op == 0xDD && r != 1);
        const Extended v = extended_get(0);
        Value bits = extended_copy(v, bytes, !number);
        if (!bits) bits = number ? extended_to(v, op == 0xD9 ? 24 : 53, op == 0xD9 ? 8 : 11)
                                 : extended_call((r == 1 ? JitCalls::kX87ToIntTruncated : JitCalls::kX87ToInt) | bytes << 8, v).sig;
        if (const Value ca = cached_addr(in, bytes, true)) invalidate_cw_mem(), guest_store(bytes, ca, bits);
        else store(in.seg, offset(in), bytes, bits);
        return pop(r != 2), true;
    }
    if ((op == 0xDA || op == 0xDB) && r < 4) { // FCMOV
        static constexpr uint32_t kCc[4] = {0x2, 0x4, 0x6, 0xA};
        const Value k = condition(kCc[r] | (op & 1u));
        const Extended a = extended_get(0), b = extended_get(rm);
        return extended_set(0, {_b.select(k, b.sig, a.sig), _b.select(k, b.se, a.se)}), true;
    }
    if ((op == 0xDB || op == 0xDF) && (r == 5 || r == 6)) { // FUCOMI, FCOMI
        const Value flags = compare(extended_get(rm), r == 5);
        const size_t rf_off = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
        keep(4, rf_off, _b.op(::Op::Or, _b.op(::Op::And, kept(4, rf_off), _b.c(~0x8D5u)), flags));
        set_flags({});
        return pop(op == 0xDF), true;
    }
    switch (op) {
    case 0xD8:
        if (!compares) return arithmetic(0, r, extended_get(rm)), true;
        return status(compare(extended_get(rm), false)), pop(r == 3), true;
    case 0xD9: {
        const Extended a = extended_get(r == 0 ? rm : 0);
        if (r == 0) return extended_push(a), true;
        if (r == 1) {
            const Extended b = extended_get(rm);
            return extended_set(0, b), extended_set(rm, a), true;
        }
        switch (r << 3 | rm) {
        case 0x20: return extended_set(0, {a.sig, _b.op(::Op::Xor, a.se, _b.c(F80::kSign))}), true;
        case 0x21: return extended_set(0, {a.sig, _b.op(::Op::And, a.se, _b.c(F80::kMaxExp))}), true;
        case 0x24: return status(compare({_b.c(0), _b.c(0)}, false)), true;
        case 0x28: return extended_push({_b.c64(F80::kOne), _b.c(kBias)}), true;
        case 0x2E: return extended_push({_b.c(0), _b.c(0)}), true;
        case 0x3A: return extended_set(0, extended_call(JitCalls::kX87Sqrt, a)), true;
        default: return false;
        }
    }
    case 0xDC: case 0xDE:
        if (compares) return false;
        arithmetic(rm, r >= 4 ? r ^ 1u : r, extended_get(0));
        return pop(op == 0xDE), true;
    case 0xDD:
        if (r < 2) return false;
        if (compares) extended_set(rm, extended_get(0));
        else status(compare(extended_get(rm), true));
        return pop((r & 1u) != 0), true;
    default: return false;
    }
}

} // namespace vrtl
#endif
