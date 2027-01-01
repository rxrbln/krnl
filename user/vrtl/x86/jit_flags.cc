// vrtl: flags of translated code, from the operation that set them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#ifdef GPU_HAVE_RIVR_JIT
#include "jit_lower.h"

namespace vrtl {

void Lowering::materialize_reach_flags() {
    if (_env.flags.op != FlagOp::kNone || _env.flags_settled || _env.reach_flags.kind != FlagSummary::kKnown) return;
    const FlagSummary rf = _env.reach_flags;
    _env.reach_flags = {};
    const uint8_t sz = rf.size;
    switch (rf.op) {
    case FlagOp::kLogic: {
        const Value a = load_flag_slot(1);
        _env.flags = {FlagOp::kLogic, sz, a, nullptr, nullptr, a};
        break;
    }
    case FlagOp::kSub:
        if (rf.no_carry) {
            const Value a = load_flag_slot(1), b = load_flag_slot(2);
            _env.flags = {FlagOp::kSub, sz, a, b, nullptr, _b.zext(_b.op(::Op::Sub, a, b), sz)};
        }
        break;
    case FlagOp::kAdd:
        if (rf.no_carry) {
            const Value a = load_flag_slot(1), b = load_flag_slot(2);
            _env.flags = {FlagOp::kAdd, sz, a, b, nullptr, _b.sum(a, b, sz)};
        }
        break;
    case FlagOp::kInc: {
        const Value a = load_flag_slot(1), cf = load_flag_slot(2);
        _env.flags = {FlagOp::kInc, sz, a, cf, nullptr, _b.zext(_b.op(::Op::Add, a, _b.c(1)), sz)};
        break;
    }
    case FlagOp::kDec: {
        const Value a = load_flag_slot(1), cf = load_flag_slot(2);
        _env.flags = {FlagOp::kDec, sz, a, cf, nullptr, _b.zext(_b.op(::Op::Sub, a, _b.c(1)), sz)};
        break;
    }
    case FlagOp::kProduct:
        _env.flags = {FlagOp::kProduct, sz, load_flag_slot(1), nullptr, nullptr, nullptr};
        break;
    case FlagOp::kShl: {
        const Value a = load_flag_slot(1), b = load_flag_slot(2);
        _env.flags = {FlagOp::kShl, sz, a, b, nullptr, _b.zext(_b.op(::Op::Shl, a, b), sz)};
        break;
    }
    case FlagOp::kShr: {
        const Value a = load_flag_slot(1), b = load_flag_slot(2);
        _env.flags = {FlagOp::kShr, sz, a, b, nullptr, _b.op(::Op::ShrL, a, b)};
        break;
    }
    case FlagOp::kSar: {
        const Value a = load_flag_slot(1), b = load_flag_slot(2);
        _env.flags = {FlagOp::kSar, sz, a, b, nullptr, _b.zext(_b.op(::Op::ShrA, _b.sext(a, sz), b), sz)};
        break;
    }
    default: break;
    }
}

void Lowering::settle_rflags() {
    if (_env.flags_settled) {
        sync_flags();
        return;
    }
    sync_flags();
    if (_uses_flags || _writes_flags) {
        Block *const settle = _b.block(), *const go = _b.block();
        _b.br(is(::Op::Ne, load_flag_slot(0), _b.c(0)), settle, go, RirBuilder::kNever);
        _b.bb = settle;
        _b.call(helper(Helper::kCondition), {_state, _b.c(0)}, true);
        store_flag_slot(0, _b.c(0));
        _b.br(go);
        _b.bb = go;
    }
    _env.flags = {};
    _env.reach_flags = {};
    _env.flags_dirty = false;
    _env.flags_settled = true;
}

// The carry as 0 or 1
Value Lowering::carry() {
    if (_env.flags_settled) return _b.op(::Op::And, kept(4, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags)), _b.c(1));
    materialize_reach_flags();
    const Flags& f = _env.flags;
    switch (f.op) {
    case FlagOp::kAdd: return f.c ? _b.op(::Op::Or, is(::Op::LtU, f.r, f.a), _b.op(::Op::And, f.c, is(::Op::Eq, f.r, f.a))) : is(::Op::LtU, f.r, f.a);
    case FlagOp::kSub: return f.c ? _b.op(::Op::Or, is(::Op::LtU, f.a, f.b), _b.op(::Op::And, f.c, is(::Op::Eq, f.a, f.b))) : is(::Op::LtU, f.a, f.b);
    case FlagOp::kLogic: return _b.c(0);
    case FlagOp::kInc:
    case FlagOp::kDec: return f.b;
    case FlagOp::kShl: return _b.op(::Op::And, _b.op(::Op::ShrL, f.a, _b.op(::Op::Sub, _b.c(f.size * 8u), f.b)), _b.c(1));
    case FlagOp::kShr:
    case FlagOp::kSar: return _b.op(::Op::And, _b.op(::Op::ShrL, f.a, _b.op(::Op::Sub, f.b, _b.c(1))), _b.c(1));
    case FlagOp::kShld: return _b.op(::Op::And, _b.op(::Op::ShrL, f.a, _b.op(::Op::Sub, _b.c(f.size * 8u), f.c)), _b.c(1));
    case FlagOp::kShrd: return _b.op(::Op::And, _b.op(::Op::ShrL, f.a, _b.op(::Op::Sub, f.c, _b.c(1))), _b.c(1));
    case FlagOp::kProduct: return f.a;
    default: break;
    }
    constexpr uint32_t kBelow = 2;
    const uint32_t def_sz = _shape.mode;
    const uint32_t kAddDef = static_cast<uint32_t>(FlagOp::kAdd) | (def_sz << 8);
    const uint32_t kShlDef = static_cast<uint32_t>(FlagOp::kShl) | (def_sz << 8);
    const uint32_t kShrDef = static_cast<uint32_t>(FlagOp::kShr) | (def_sz << 8);
    const uint32_t kSarDef = static_cast<uint32_t>(FlagOp::kSar) | (def_sz << 8);
    flush_flags();
    Block *const settled = _b.block(), *const not_settled = _b.block(), *const is_incdec = _b.block(), *const chk_logic = _b.block(),
          *const is_logic = _b.block(), *const chk_sub = _b.block(), *const is_sub = _b.block(), *const chk_add = _b.block(), *const is_add = _b.block(),
          *const chk_prod = _b.block(), *const is_prod = _b.block(), *const chk_shl = _b.block(), *const is_shl = _b.block(),
          *const chk_shr = _b.block(), *const is_shr = _b.block(), *const slow = _b.block(), *const join = _b.block();
    const Value pending = load_flag_slot(0);
    const Value op = _b.op(::Op::And, pending, _b.c(0xFFu));
    _b.br(is(::Op::Eq, op, _b.c(0)), settled, not_settled, RirBuilder::kLikely);
    _b.bb = settled;
    const Value fast = _b.op(::Op::And, kept(4, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags)), _b.c(1));
    _b.br(join);
    _b.bb = not_settled;
    const Value is_step = _b.op(::Op::Or, is(::Op::Eq, op, _b.c(static_cast<uint32_t>(FlagOp::kInc))), is(::Op::Eq, op, _b.c(static_cast<uint32_t>(FlagOp::kDec))));
    _b.br(is_step, is_incdec, chk_logic, RirBuilder::kLikely);
    _b.bb = is_incdec;
    const Value kept_cf = load_flag_slot(2);
    _b.br(join);
    _b.bb = chk_logic;
    _b.br(is(::Op::Eq, op, _b.c(static_cast<uint32_t>(FlagOp::kLogic))), is_logic, chk_sub, RirBuilder::kLikely);
    _b.bb = is_logic;
    const Value zero_cf = _b.c(0);
    _b.br(join);
    _b.bb = chk_sub;
    const Value sub_noc = _b.op(::Op::And, is(::Op::Eq, op, _b.c(static_cast<uint32_t>(FlagOp::kSub))), is(::Op::Eq, load_flag_slot(3), _b.c(0)));
    _b.br(sub_noc, is_sub, chk_add, RirBuilder::kLikely);
    _b.bb = is_sub;
    const Value sub_cf = is(::Op::LtU, load_flag_slot(1), load_flag_slot(2));
    _b.br(join);
    _b.bb = chk_add;
    const Value add_noc = _b.op(::Op::And, is(::Op::Eq, pending, _b.c(kAddDef)), is(::Op::Eq, load_flag_slot(3), _b.c(0)));
    _b.br(add_noc, is_add, chk_prod, RirBuilder::kLikely);
    _b.bb = is_add;
    const Value aa = load_flag_slot(1), ab = load_flag_slot(2);
    const Value add_cf = is(::Op::LtU, _b.sum(aa, ab, def_sz), aa);
    _b.br(join);
    _b.bb = chk_prod;
    _b.br(is(::Op::Eq, op, _b.c(static_cast<uint32_t>(FlagOp::kProduct))), is_prod, chk_shl, RirBuilder::kLikely);
    _b.bb = is_prod;
    const Value prod_cf = load_flag_slot(1);
    _b.br(join);
    _b.bb = chk_shl;
    Value shl_ok = is(::Op::Eq, pending, _b.c(kShlDef));
    if (def_sz < 4) shl_ok = _b.op(::Op::And, shl_ok, is(::Op::LtU, load_flag_slot(2), _b.c(def_sz * 8u)));
    _b.br(shl_ok, is_shl, chk_shr, RirBuilder::kLikely);
    _b.bb = is_shl;
    const Value shl_cf = _b.op(::Op::And, _b.op(::Op::ShrL, load_flag_slot(1), _b.op(::Op::Sub, _b.c(def_sz * 8u), load_flag_slot(2))), _b.c(1));
    _b.br(join);
    _b.bb = chk_shr;
    Value shr_ok = _b.op(::Op::Or, is(::Op::Eq, pending, _b.c(kShrDef)), is(::Op::Eq, pending, _b.c(kSarDef)));
    if (def_sz < 4) shr_ok = _b.op(::Op::And, shr_ok, is(::Op::LtU, load_flag_slot(2), _b.c(def_sz * 8u)));
    _b.br(shr_ok, is_shr, slow, RirBuilder::kAlways);
    _b.bb = is_shr;
    const Value shr_cf = _b.op(::Op::And, _b.op(::Op::ShrL, load_flag_slot(1), _b.op(::Op::Sub, load_flag_slot(2), _b.c(1))), _b.c(1));
    _b.br(join);
    _b.bb = slow;
    sync_flags();
    const Value called = _b.call(helper(Helper::kCondition), {_state, _b.c(kBelow)}, true);
    store_flag_slot(0, _b.c(0));
    _b.br(join);
    _b.bb = join;
    const Value v = _b.f->newInst(::Op::Phi, IT_W, join);
    addArg(v, fast), addArg(v, kept_cf), addArg(v, zero_cf), addArg(v, sub_cf), addArg(v, add_cf), addArg(v, prod_cf), addArg(v, shl_cf), addArg(v, shr_cf), addArg(v, called);
    return _b.add(v);
}

// As 0 or 1, or nullptr if that takes a call
Value Lowering::overflow() {
    materialize_reach_flags();
    const Flags& f = _env.flags;
    const uint64_t sign = f.size ? uint64_t{1} << (f.size * 8u - 1u) : 0;
    auto sign_val = [&](uint64_t v) { return _mode64 ? _b.c64(v) : _b.c(static_cast<uint32_t>(v)); };
    auto differ = [&](Value a, Value b) { return _b.op(::Op::Xor, a, b); };
    switch (f.op) {
    case FlagOp::kAdd: return top(_b.op(::Op::And, differ(f.a, f.r), differ(f.b, f.r)), f.size);
    case FlagOp::kSub: return top(_b.op(::Op::And, differ(f.a, f.b), differ(f.a, f.r)), f.size);
    case FlagOp::kLogic: return _b.c(0);
    case FlagOp::kInc: return is(::Op::Eq, f.r, sign_val(sign));
    case FlagOp::kDec: return is(::Op::Eq, f.r, sign_val(sign - 1u));
    case FlagOp::kShl: return _b.op(::Op::Xor, top(f.r, f.size), carry());
    case FlagOp::kShr: return top(f.a, f.size);
    case FlagOp::kSar: return _b.c(0);
    case FlagOp::kShld:
    case FlagOp::kShrd: return top(differ(f.a, f.r), f.size);
    case FlagOp::kProduct: return f.a;
    default: return nullptr;
    }
}

// The condition cc of Jcc, SETcc and CMOVcc as 0 or 1
Value Lowering::condition(uint32_t cc) {
    if (cc & 1u) return _b.flip(condition(cc & 14u));
    materialize_reach_flags();
    const Flags& f = _env.flags;
    const bool compare = f.op == FlagOp::kSub && !f.c;
    auto zero = [&] { return f.op == FlagOp::kProduct ? _b.c(0) : compare ? is(::Op::Eq, f.a, f.b) : is(::Op::Eq, f.r, _b.c(0)); };
    auto sign = [&] { return f.op == FlagOp::kProduct ? _b.c(0) : top(f.r, f.size); };
    if (f.op != FlagOp::kNone) {
        Value less = nullptr;
        switch (cc) {
        case 0x0:
            if (const Value o = overflow()) return o;
            break;
        case 0x2: return carry();
        case 0x4: return zero();
        case 0x6: return compare ? is(::Op::LeU, f.a, f.b) : _b.op(::Op::Or, carry(), zero());
        case 0x8: return sign();
        case 0xA:
            if (f.op != FlagOp::kProduct && f.r) {
                const Value x = _b.op(::Op::And, _b.op(::Op::Xor, f.r, _b.op(::Op::ShrL, f.r, _b.c(4))), _b.c(15));
                return _b.op(::Op::And, _b.op(::Op::ShrL, _b.c(0x9669u), x), _b.c(1));
            }
            break;
        case 0xC:
        case 0xE:
            if (compare) return is(cc == 0xC ? ::Op::LtS : ::Op::LeS, _b.sext(f.a, f.size), _b.sext(f.b, f.size));
            if (f.op == FlagOp::kDec) return is(::Op::LeS, _b.sext(f.a, f.size), _b.c(cc == 0xC ? 0 : 1));
            if (f.op == FlagOp::kInc) return is(::Op::LtS, _b.sext(f.a, f.size), cc == 0xC ? (_b.wide ? _b.c64(~0ull) : _b.c(~0u)) : _b.c(0));
            if (const Value o = overflow()) less = _b.op(::Op::Xor, sign(), o);
            if (less) return cc == 0xC ? less : _b.op(::Op::Or, less, zero());
            break;
        default: break;
        }
    }
    auto read_rflags = [&]() -> Value {
        const Value rf = kept(4, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags));
        auto bit = [&](uint32_t shift) { return _b.op(::Op::And, shift ? _b.op(::Op::ShrL, rf, _b.c(shift)) : rf, _b.c(1)); };
        switch (cc) {
        case 0x0: return bit(11); // OF
        case 0x2: return bit(0);  // CF
        case 0x4: return bit(6);  // ZF
        case 0x6: return is(::Op::Ne, _b.op(::Op::And, rf, _b.c(0x41u)), _b.c(0)); // CF | ZF
        case 0x8: return bit(7);  // SF
        case 0xA: return bit(2);  // PF
        case 0xC: return _b.op(::Op::Xor, bit(7), bit(11)); // SF != OF
        default: return _b.op(::Op::Or, _b.op(::Op::Xor, bit(7), bit(11)), bit(6)); // (SF != OF) | ZF
        }
    };
    if (_env.flags_settled) return read_rflags();
    flush_flags();
    Block *const settled = _b.block(), *const not_settled = _b.block(), *const slow = _b.block(), *const join = _b.block();
    const Value pending = load_flag_slot(0);
    _b.br(is(::Op::Eq, pending, _b.c(0)), settled, not_settled, RirBuilder::kLikely);
    _b.bb = settled;
    const Value fast = read_rflags();
    Value phi_vals[16]{};
    uint32_t nphi = 0;
    auto join_val = [&](Value x) {
        phi_vals[nphi++] = x;
        _b.br(join);
    };
    join_val(fast);
    _b.bb = not_settled;
    const Value fop = _b.op(::Op::And, pending, _b.c(0xFFu));
    const uint32_t def_sz = _shape.mode;
    const uint32_t kLogicDef = static_cast<uint32_t>(FlagOp::kLogic) | (def_sz << 8);
    const uint32_t kSubDef = static_cast<uint32_t>(FlagOp::kSub) | (def_sz << 8);
    const uint32_t kAddDef = static_cast<uint32_t>(FlagOp::kAdd) | (def_sz << 8);
    const uint32_t kIncDef = static_cast<uint32_t>(FlagOp::kInc) | (def_sz << 8);
    const uint32_t kDecDef = static_cast<uint32_t>(FlagOp::kDec) | (def_sz << 8);
    const uint32_t kShlDef = static_cast<uint32_t>(FlagOp::kShl) | (def_sz << 8);
    const uint32_t kShrDef = static_cast<uint32_t>(FlagOp::kShr) | (def_sz << 8);
    const uint32_t kSarDef = static_cast<uint32_t>(FlagOp::kSar) | (def_sz << 8);
    constexpr uint32_t kLogic1 = static_cast<uint32_t>(FlagOp::kLogic) | (1u << 8);
    constexpr uint32_t kSub1 = static_cast<uint32_t>(FlagOp::kSub) | (1u << 8);
    auto guard_shift = [&](Value cond) {
        return def_sz < 4 ? _b.op(::Op::And, cond, is(::Op::LtU, load_flag_slot(2), _b.c(def_sz * 8u))) : cond;
    };
    if (cc == 0x4) {
        Block *const is_logic = _b.block(), *const chk_sub = _b.block(), *const is_sub = _b.block(), *const chk_dec = _b.block(), *const is_dec = _b.block(),
              *const chk_add = _b.block(), *const is_add = _b.block(), *const chk_shl = _b.block(), *const is_shl = _b.block(),
              *const chk_shr = _b.block(), *const is_shr = _b.block(), *const chk_sar = _b.block(), *const is_sar = _b.block();
        _b.br(is(::Op::Eq, fop, _b.c(static_cast<uint32_t>(FlagOp::kLogic))), is_logic, chk_sub, RirBuilder::kLikely);
        _b.bb = is_logic;
        join_val(is(::Op::Eq, load_flag_slot(1), _b.c(0)));
        _b.bb = chk_sub;
        const Value sub_noc = _b.op(::Op::And, is(::Op::Eq, fop, _b.c(static_cast<uint32_t>(FlagOp::kSub))), is(::Op::Eq, load_flag_slot(3), _b.c(0)));
        _b.br(sub_noc, is_sub, chk_dec, RirBuilder::kLikely);
        _b.bb = is_sub;
        join_val(is(::Op::Eq, load_flag_slot(1), load_flag_slot(2)));
        _b.bb = chk_dec;
        _b.br(is(::Op::Eq, fop, _b.c(static_cast<uint32_t>(FlagOp::kDec))), is_dec, chk_add, RirBuilder::kLikely);
        _b.bb = is_dec;
        join_val(is(::Op::Eq, load_flag_slot(1), _b.c(1)));
        _b.bb = chk_add;
        const Value add_noc = _b.op(::Op::And, is(::Op::Eq, pending, _b.c(kAddDef)), is(::Op::Eq, load_flag_slot(3), _b.c(0)));
        const Value is_inc = is(::Op::Eq, pending, _b.c(kIncDef));
        _b.br(_b.op(::Op::Or, add_noc, is_inc), is_add, chk_shl, RirBuilder::kLikely);
        _b.bb = is_add;
        const Value add_b = _b.select(is_inc, _b.c(1), load_flag_slot(2));
        join_val(is(::Op::Eq, _b.sum(load_flag_slot(1), add_b, def_sz), _b.c(0)));
        _b.bb = chk_shl;
        _b.br(guard_shift(is(::Op::Eq, pending, _b.c(kShlDef))), is_shl, chk_shr, RirBuilder::kLikely);
        _b.bb = is_shl;
        join_val(is(::Op::Eq, _b.zext(_b.op(::Op::Shl, load_flag_slot(1), load_flag_slot(2)), def_sz), _b.c(0)));
        _b.bb = chk_shr;
        _b.br(guard_shift(is(::Op::Eq, pending, _b.c(kShrDef))), is_shr, chk_sar, RirBuilder::kLikely);
        _b.bb = is_shr;
        join_val(is(::Op::Eq, _b.op(::Op::ShrL, load_flag_slot(1), load_flag_slot(2)), _b.c(0)));
        _b.bb = chk_sar;
        _b.br(guard_shift(is(::Op::Eq, pending, _b.c(kSarDef))), is_sar, slow, RirBuilder::kAlways);
        _b.bb = is_sar;
        join_val(is(::Op::Eq, _b.zext(_b.op(::Op::ShrA, _b.sext(load_flag_slot(1), def_sz), load_flag_slot(2)), def_sz), _b.c(0)));
    } else if (cc == 0x2 || cc == 0x6) {
        Block *const is_sub = _b.block(), *const chk_logic = _b.block(), *const is_logic = _b.block();
        const Value sub_noc = _b.op(::Op::And, is(::Op::Eq, fop, _b.c(static_cast<uint32_t>(FlagOp::kSub))), is(::Op::Eq, load_flag_slot(3), _b.c(0)));
        _b.br(sub_noc, is_sub, chk_logic, RirBuilder::kLikely);
        _b.bb = is_sub;
        const Value a = load_flag_slot(1), b = load_flag_slot(2);
        join_val(cc == 0x2 ? is(::Op::LtU, a, b) : is(::Op::LeU, a, b));
        _b.bb = chk_logic;
        if (cc == 0x2) {
            Block *const chk_prod = _b.block(), *const is_prod = _b.block(), *const chk_shl = _b.block(), *const is_shl = _b.block(),
                  *const chk_shr = _b.block(), *const is_shr = _b.block();
            _b.br(is(::Op::Eq, fop, _b.c(static_cast<uint32_t>(FlagOp::kLogic))), is_logic, chk_prod, RirBuilder::kLikely);
            _b.bb = is_logic;
            join_val(_b.c(0));
            _b.bb = chk_prod;
            _b.br(is(::Op::Eq, fop, _b.c(static_cast<uint32_t>(FlagOp::kProduct))), is_prod, chk_shl, RirBuilder::kLikely);
            _b.bb = is_prod;
            join_val(load_flag_slot(1));
            _b.bb = chk_shl;
            _b.br(guard_shift(is(::Op::Eq, pending, _b.c(kShlDef))), is_shl, chk_shr, RirBuilder::kLikely);
            _b.bb = is_shl;
            join_val(_b.op(::Op::And, _b.op(::Op::ShrL, load_flag_slot(1), _b.op(::Op::Sub, _b.c(def_sz * 8u), load_flag_slot(2))), _b.c(1)));
            _b.bb = chk_shr;
            _b.br(guard_shift(_b.op(::Op::Or, is(::Op::Eq, pending, _b.c(kShrDef)), is(::Op::Eq, pending, _b.c(kSarDef)))), is_shr, slow, RirBuilder::kAlways);
            _b.bb = is_shr;
            join_val(_b.op(::Op::And, _b.op(::Op::ShrL, load_flag_slot(1), _b.op(::Op::Sub, load_flag_slot(2), _b.c(1))), _b.c(1)));
        } else {
            _b.br(is(::Op::Eq, fop, _b.c(static_cast<uint32_t>(FlagOp::kLogic))), is_logic, slow, RirBuilder::kAlways);
            _b.bb = is_logic;
            join_val(is(::Op::Eq, load_flag_slot(1), _b.c(0)));
        }
    } else if (cc == 0x0) {
        Block *const is_logic = _b.block(), *const chk_prod = _b.block(), *const is_prod = _b.block();
        _b.br(is(::Op::Eq, fop, _b.c(static_cast<uint32_t>(FlagOp::kLogic))), is_logic, chk_prod, RirBuilder::kLikely);
        _b.bb = is_logic;
        join_val(_b.c(0));
        _b.bb = chk_prod;
        _b.br(is(::Op::Eq, fop, _b.c(static_cast<uint32_t>(FlagOp::kProduct))), is_prod, slow, RirBuilder::kAlways);
        _b.bb = is_prod;
        join_val(load_flag_slot(1));
    } else if (cc == 0xA) {
        auto parity_of = [&](Value r) {
            const Value x = _b.op(::Op::And, _b.op(::Op::Xor, r, _b.op(::Op::ShrL, r, _b.c(4))), _b.c(15));
            return _b.op(::Op::And, _b.op(::Op::ShrL, _b.c(0x9669u), x), _b.c(1));
        };
        Block *const is_logic = _b.block(), *const chk_sub = _b.block(), *const is_sub = _b.block();
        _b.br(is(::Op::Eq, fop, _b.c(static_cast<uint32_t>(FlagOp::kLogic))), is_logic, chk_sub, RirBuilder::kLikely);
        _b.bb = is_logic;
        join_val(parity_of(load_flag_slot(1)));
        _b.bb = chk_sub;
        const Value sub_noc = _b.op(::Op::And, is(::Op::Eq, fop, _b.c(static_cast<uint32_t>(FlagOp::kSub))), is(::Op::Eq, load_flag_slot(3), _b.c(0)));
        _b.br(sub_noc, is_sub, slow, RirBuilder::kAlways);
        _b.bb = is_sub;
        join_val(parity_of(_b.op(::Op::Sub, load_flag_slot(1), load_flag_slot(2))));
    } else if (cc == 0xC || cc == 0xE) {
        Block *const is_sub = _b.block(), *const chk_logic = _b.block(), *const is_logic = _b.block(),
              *const chk_sub1 = _b.block(), *const is_sub1 = _b.block(), *const chk_l1 = _b.block(), *const is_l1 = _b.block();
        const Value sub_noc = _b.op(::Op::And, is(::Op::Eq, pending, _b.c(kSubDef)), is(::Op::Eq, load_flag_slot(3), _b.c(0)));
        _b.br(sub_noc, is_sub, chk_logic, RirBuilder::kLikely);
        _b.bb = is_sub;
        const Value a = load_flag_slot(1), b = load_flag_slot(2);
        join_val(is(cc == 0xC ? ::Op::LtS : ::Op::LeS, _b.sext(a, def_sz), _b.sext(b, def_sz)));
        _b.bb = chk_logic;
        if (_mode64) {
            constexpr uint32_t kSub4 = static_cast<uint32_t>(FlagOp::kSub) | (4u << 8);
            constexpr uint32_t kLogic4 = static_cast<uint32_t>(FlagOp::kLogic) | (4u << 8);
            Block *const is_sub4 = _b.block(), *const chk_l8 = _b.block(), *const chk_l4 = _b.block(), *const is_l4 = _b.block();
            const Value sub4_noc = _b.op(::Op::And, is(::Op::Eq, pending, _b.c(kSub4)), is(::Op::Eq, load_flag_slot(3), _b.c(0)));
            _b.br(sub4_noc, is_sub4, chk_l8, RirBuilder::kLikely);
            _b.bb = is_sub4;
            join_val(is(cc == 0xC ? ::Op::LtS : ::Op::LeS, _b.sext(load_flag_slot(1), 4), _b.sext(load_flag_slot(2), 4)));
            _b.bb = chk_l8;
            _b.br(is(::Op::Eq, pending, _b.c(kLogicDef)), is_logic, chk_l4, RirBuilder::kLikely);
            _b.bb = is_logic;
            const Value la = load_flag_slot(1);
            join_val(cc == 0xC ? top(la, def_sz) : _b.op(::Op::Or, top(la, def_sz), is(::Op::Eq, la, _b.c(0))));
            _b.bb = chk_l4;
            _b.br(is(::Op::Eq, pending, _b.c(kLogic4)), is_l4, chk_sub1, RirBuilder::kLikely);
            _b.bb = is_l4;
            const Value la4 = load_flag_slot(1);
            join_val(cc == 0xC ? top(la4, 4) : _b.op(::Op::Or, top(la4, 4), is(::Op::Eq, la4, _b.c(0))));
        } else {
            _b.br(is(::Op::Eq, pending, _b.c(kLogicDef)), is_logic, chk_sub1, RirBuilder::kLikely);
            _b.bb = is_logic;
            const Value la = load_flag_slot(1);
            join_val(cc == 0xC ? top(la, def_sz) : _b.op(::Op::Or, top(la, def_sz), is(::Op::Eq, la, _b.c(0))));
        }
        _b.bb = chk_sub1;
        const Value sub1_noc = _b.op(::Op::And, is(::Op::Eq, pending, _b.c(kSub1)), is(::Op::Eq, load_flag_slot(3), _b.c(0)));
        _b.br(sub1_noc, is_sub1, chk_l1, RirBuilder::kLikely);
        _b.bb = is_sub1;
        join_val(is(cc == 0xC ? ::Op::LtS : ::Op::LeS, _b.sext(load_flag_slot(1), 1), _b.sext(load_flag_slot(2), 1)));
        _b.bb = chk_l1;
        Block *const chk_dec = _b.block(), *const is_dec = _b.block(), *const chk_inc = _b.block(), *const is_inc = _b.block(),
              *const chk_add = _b.block(), *const is_add = _b.block();
        _b.br(is(::Op::Eq, pending, _b.c(kLogic1)), is_l1, chk_dec, RirBuilder::kLikely);
        _b.bb = is_l1;
        const Value la1 = load_flag_slot(1);
        join_val(cc == 0xC ? top(la1, 1) : _b.op(::Op::Or, top(la1, 1), is(::Op::Eq, la1, _b.c(0))));
        _b.bb = chk_dec;
        _b.br(is(::Op::Eq, pending, _b.c(kDecDef)), is_dec, chk_inc, RirBuilder::kLikely);
        _b.bb = is_dec;
        join_val(is(::Op::LeS, _b.sext(load_flag_slot(1), def_sz), _b.c(cc == 0xC ? 0 : 1)));
        _b.bb = chk_inc;
        _b.br(is(::Op::Eq, pending, _b.c(kIncDef)), is_inc, chk_add, RirBuilder::kLikely);
        _b.bb = is_inc;
        join_val(is(::Op::LtS, _b.sext(load_flag_slot(1), def_sz), cc == 0xC ? (_b.wide ? _b.c64(~0ull) : _b.c(~0u)) : _b.c(0)));
        _b.bb = chk_add;
        const Value add_noc = _b.op(::Op::And, is(::Op::Eq, pending, _b.c(kAddDef)), is(::Op::Eq, load_flag_slot(3), _b.c(0)));
        _b.br(add_noc, is_add, slow, RirBuilder::kAlways);
        _b.bb = is_add;
        const Value aa = load_flag_slot(1), ab = load_flag_slot(2);
        const Value ar = _b.sum(aa, ab, def_sz);
        const Value aless = top(_b.op(::Op::Xor, ar, _b.op(::Op::And, _b.op(::Op::Xor, aa, ar), _b.op(::Op::Xor, ab, ar))), def_sz);
        join_val(cc == 0xC ? aless : _b.op(::Op::Or, aless, is(::Op::Eq, ar, _b.c(0))));
    } else if (cc == 0x8) {
        Block *const is_logic = _b.block(), *const chk_sub = _b.block(), *const is_sub = _b.block(), *const chk_add = _b.block(), *const is_add = _b.block(),
              *const chk_l1 = _b.block(), *const is_l1 = _b.block(), *const chk_sub1 = _b.block(), *const is_sub1 = _b.block(),
              *const chk_shl = _b.block(), *const is_shl = _b.block(), *const chk_shr = _b.block(), *const is_shr = _b.block(),
              *const chk_sar = _b.block(), *const is_sar = _b.block();
        _b.br(is(::Op::Eq, pending, _b.c(kLogicDef)), is_logic, chk_sub, RirBuilder::kLikely);
        _b.bb = is_logic;
        join_val(top(load_flag_slot(1), def_sz));
        _b.bb = chk_sub;
        const Value sub_noc = _b.op(::Op::And, is(::Op::Eq, pending, _b.c(kSubDef)), is(::Op::Eq, load_flag_slot(3), _b.c(0)));
        _b.br(sub_noc, is_sub, chk_add, RirBuilder::kLikely);
        _b.bb = is_sub;
        join_val(top(_b.zext(_b.op(::Op::Sub, load_flag_slot(1), load_flag_slot(2)), def_sz), def_sz));
        _b.bb = chk_add;
        const Value add_noc = _b.op(::Op::And, is(::Op::Eq, pending, _b.c(kAddDef)), is(::Op::Eq, load_flag_slot(3), _b.c(0)));
        const Value is_dec = is(::Op::Eq, pending, _b.c(kDecDef));
        if (_mode64) {
            constexpr uint32_t kLogic4 = static_cast<uint32_t>(FlagOp::kLogic) | (4u << 8);
            Block *const chk_l4 = _b.block(), *const is_l4 = _b.block();
            _b.br(_b.op(::Op::Or, add_noc, is_dec), is_add, chk_l4, RirBuilder::kLikely);
            _b.bb = is_add;
            const Value add_b = _b.select(is_dec, _b.c64(~0ull), load_flag_slot(2));
            join_val(top(_b.sum(load_flag_slot(1), add_b, def_sz), def_sz));
            _b.bb = chk_l4;
            _b.br(is(::Op::Eq, pending, _b.c(kLogic4)), is_l4, chk_l1, RirBuilder::kLikely);
            _b.bb = is_l4;
            join_val(top(load_flag_slot(1), 4));
        } else {
            _b.br(_b.op(::Op::Or, add_noc, is_dec), is_add, chk_l1, RirBuilder::kLikely);
            _b.bb = is_add;
            const Value add_b = _b.select(is_dec, _b.c(0xFFFFFFFFu), load_flag_slot(2));
            join_val(top(_b.sum(load_flag_slot(1), add_b, def_sz), def_sz));
        }
        _b.bb = chk_l1;
        _b.br(is(::Op::Eq, pending, _b.c(kLogic1)), is_l1, chk_sub1, RirBuilder::kLikely);
        _b.bb = is_l1;
        join_val(top(load_flag_slot(1), 1));
        _b.bb = chk_sub1;
        const Value sub1_noc = _b.op(::Op::And, is(::Op::Eq, pending, _b.c(kSub1)), is(::Op::Eq, load_flag_slot(3), _b.c(0)));
        _b.br(sub1_noc, is_sub1, chk_shl, RirBuilder::kLikely);
        _b.bb = is_sub1;
        join_val(top(_b.zext(_b.op(::Op::Sub, load_flag_slot(1), load_flag_slot(2)), 1), 1));
        _b.bb = chk_shl;
        _b.br(guard_shift(is(::Op::Eq, pending, _b.c(kShlDef))), is_shl, chk_shr, RirBuilder::kLikely);
        _b.bb = is_shl;
        join_val(top(_b.zext(_b.op(::Op::Shl, load_flag_slot(1), load_flag_slot(2)), def_sz), def_sz));
        _b.bb = chk_shr;
        _b.br(guard_shift(is(::Op::Eq, pending, _b.c(kShrDef))), is_shr, chk_sar, RirBuilder::kLikely);
        _b.bb = is_shr;
        join_val(_b.c(0));
        _b.bb = chk_sar;
        _b.br(guard_shift(is(::Op::Eq, pending, _b.c(kSarDef))), is_sar, slow, RirBuilder::kAlways);
        _b.bb = is_sar;
        join_val(top(load_flag_slot(1), def_sz));
    } else {
        _b.br(slow);
    }
    _b.bb = slow;
    sync_flags();
    const Value called = _b.call(helper(Helper::kCondition), {_state, _b.c(cc)}, true);
    store_flag_slot(0, _b.c(0));
    join_val(called);
    _b.bb = join;
    const Value v = _b.f->newInst(::Op::Phi, IT_W, join);
    for (uint32_t i = 0; i < nphi; ++i) addArg(v, phi_vals[i]);
    return _b.add(v);
}

} // namespace vrtl
#endif
