// vrtl: lowers the common instructions of the guest to RIR
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#ifdef GPU_HAVE_RIVR_JIT
#include "jit_lower.h"
#include "hw/x86_regs.h"

#include <stddef.h>

namespace vrtl {

static constexpr uint8_t kAx = 0, kCx = 1, kDx = 2, kSp = 4, kBp = 5, kSi = 6, kDi = 7;

static int8_t known_x87_rc(Value v, uint32_t depth = 0) {
    if (!v || depth > 4u) return -1;
    if (v->op == ::Op::Const) return static_cast<int8_t>((static_cast<uint64_t>(v->imm) >> 10) & 3u);
    if (v->op == ::Op::ZExt) return v->imm >= 12 ? known_x87_rc(v->args[0], depth + 1u) : -1;
    if (v->op == ::Op::And && v->args.n >= 2 && v->args[1]->op == ::Op::Const) {
        const uint64_t m = static_cast<uint64_t>(v->args[1]->imm);
        if ((m & 0x0C00ull) == 0) return 0;
        if ((m & 0x0C00ull) == 0x0C00ull) return known_x87_rc(v->args[0], depth + 1u);
        return -1;
    }
    if (v->op == ::Op::Or && v->args.n >= 2) {
        if (known_x87_rc(v->args[0], depth + 1u) == 3 || known_x87_rc(v->args[1], depth + 1u) == 3) return 3;
        return -1;
    }
    if (v->op == ::Op::Shl && v->args.n >= 2 && v->args[1]->op == ::Op::Const && v->args[1]->imm == 8) {
        const Value inner = v->args[0];
        if (inner->op == ::Op::Const) return static_cast<int8_t>((static_cast<uint64_t>(inner->imm) >> 2) & 3u);
        if (inner->op == ::Op::Or && inner->args.n >= 2) {
            auto has_c = [](Value x) { return x->op == ::Op::Const && ((static_cast<uint64_t>(x->imm) & 0x0Cull) == 0x0Cull); };
            if (has_c(inner->args[0]) || has_c(inner->args[1])) return 3;
        }
    }
    return -1;
}

void Lowering::set_real_seg(uint32_t seg, Value sel) {
    constexpr size_t kSegOff[] = {offsetof(abi::x86::VmRegs, es), offsetof(abi::x86::VmRegs, cs), offsetof(abi::x86::VmRegs, ss),
                                  offsetof(abi::x86::VmRegs, ds), offsetof(abi::x86::VmRegs, fs), offsetof(abi::x86::VmRegs, gs)};
    const size_t vm_off = offsetof(JitState, g) + kSegOff[seg];
    const Value s16 = _b.zext(sel, 2), base = _b.op(::Op::Shl, s16, _b.c(4));
    keep(2, vm_off + offsetof(abi::x86::VmSeg, selector), s16);
    keep(2, vm_off + offsetof(abi::x86::VmSeg, attrib), _b.c(hw::kSegData16));
    keep(4, vm_off + offsetof(abi::x86::VmSeg, limit), _b.c(0xFFFFu));
    if (_b.wide) {
        keep(8, vm_off + offsetof(abi::x86::VmSeg, base), base);
    } else {
        keep(4, vm_off + offsetof(abi::x86::VmSeg, base), base);
        keep(4, vm_off + offsetof(abi::x86::VmSeg, base) + 4u, _b.c(0));
    }
    keep(4, offsetof(JitState, segments) + seg * sizeof(JitState::Segment) + offsetof(JitState::Segment, base), base);
    for (AddrCache& c : _env.addrs)
        if (c.seg == seg) c = AddrCache{};
    invalidate_cw_mem();
}

// Zero extended from the operand's size
Value Lowering::immediate(const JitInsn& n, uint32_t bytes) {
    if (n.patched && n.in.imm_bytes) {
        const uint64_t va = _region.base + n.rip + n.in.len - n.in.imm_bytes;
        if (!_mode64 && Jit::direct_field(_shape, va, _region.direct_end, _region.high_end)) {
            Value v = guest_load(n.in.imm_bytes, _b.op(::Op::Add, _direct_ram, _b.c(static_cast<uint32_t>(va))));
            if (n.in.imm_bytes < bytes) v = _b.sext(v, n.in.imm_bytes);
            return _b.zext(v, bytes);
        }
        return _b.zext(patched(n.in.imm), bytes);
    }
    if (_mode64) {
        const uint64_t mask = bytes == 8 ? ~0ull : (1ull << (bytes * 8u)) - 1u;
        return _b.c64(static_cast<uint64_t>(n.in.imm) & mask);
    }
    return _b.c(static_cast<uint32_t>(n.in.imm) & (bytes == 4 ? ~0u : (1u << bytes * 8u) - 1u));
}

// The operations of the opcodes 00h to 3Fh
Value Lowering::arithmetic(uint32_t which, Value a, Value b, uint32_t bytes, Flags& flags, bool live_flags) {
    constexpr ::Op kOps[] = {::Op::Add, ::Op::Or, ::Op::Add, ::Op::Sub, ::Op::And, ::Op::Sub, ::Op::Xor, ::Op::Sub};
    const bool adds = which == 0 || which == 2, logic = which == 1 || which == 4 || which == 6;
    if (_fast_tier && _has_carry && !live_flags && (which == 2 || which == 3)) {
        const uint32_t wb = _b.wide ? 8u : 4u;
        const Flags& pf = _env.flags;
        const FlagOp want_op = which == 2 ? FlagOp::kAdd : FlagOp::kSub;
        const ::Op prev_ir = which == 2 ? ::Op::Add : ::Op::Sub;
        if (bytes == wb && pf.op == want_op && !pf.c && pf.size == wb && pf.r && pf.r->op == prev_ir &&
            _b.bb->insts.n > 0 && _b.bb->insts.back() == pf.r &&
            a->op != ::Op::Const && (b->op != ::Op::Const || (b->imm >= INT32_MIN && b->imm <= INT32_MAX))) {
            return _b.op3(which == 2 ? ::Op::AddC : ::Op::SubC, a, b, pf.r);
        }
    }
    const Value c = which == 2 || which == 3 ? carry() : nullptr;
    Value r = _b.op(kOps[which], a, b);
    if (logic) {
        flags = {FlagOp::kLogic, static_cast<uint8_t>(bytes), r, nullptr, nullptr, r};
        return r;
    }
    if (c) r = _b.op(kOps[which], r, c);
    r = _b.zext(r, bytes);
    flags = {adds ? FlagOp::kAdd : FlagOp::kSub, static_cast<uint8_t>(bytes), a, b, c, r};
    return r;
}

// INC and DEC, which keep the carry
Value Lowering::count(Value a, uint32_t bytes, bool down, Flags& flags, bool live_cf) {
    const Value c = live_cf ? carry() : _b.c(0), r = _b.zext(_b.op(down ? ::Op::Sub : ::Op::Add, a, _b.c(1)), bytes);
    flags = {down ? FlagOp::kDec : FlagOp::kInc, static_cast<uint8_t>(bytes), a, c, nullptr, r};
    return r;
}

// SHL, SHR and SAR by less than the operand's width
void Lowering::shift(uint32_t which, const Place& p, uint32_t bytes, uint32_t n, uint8_t live_flags, bool rex) {
    const Value a = get(p, bytes, rex), by = _b.c(n);
    const bool left = which == 4 || which == 6;
    const Value r = left ? _b.zext(_b.op(::Op::Shl, a, by), bytes) : which == 5 ? _b.op(::Op::ShrL, a, by) : _b.zext(_b.op(::Op::ShrA, _b.sext(a, bytes), by), bytes);
    put(p, bytes, r, rex);
    if (live_flags) set_flags({left ? FlagOp::kShl : which == 5 ? FlagOp::kShr : FlagOp::kSar, static_cast<uint8_t>(bytes), a, by, nullptr, r});
}

// SHLD and SHRD of 32 or 64 bits by less
void Lowering::shift_double(const Insn& in, uint8_t live_flags) {
    const uint32_t bytes = in.size, bits = bytes * 8u;
    const uint32_t n = static_cast<uint32_t>(in.imm) & (bits - 1u), rest = bits - n;
    const bool right = in.op & 8u;
    const Place p = place(in, bytes);
    const Value a = get(p, bytes, in.rex), b = reg(in.reg, bytes, in.rex);
    const Value kept = _b.op(right ? ::Op::ShrL : ::Op::Shl, a, _b.c(n)), moved = _b.op(right ? ::Op::Shl : ::Op::ShrL, b, _b.c(rest));
    const Value r = _b.zext(_b.op(::Op::Or, kept, moved), bytes);
    put(p, bytes, r, in.rex);
    if (live_flags) set_flags({right ? FlagOp::kShrd : FlagOp::kShld, static_cast<uint8_t>(bytes), a, b, _b.c(n), r});
}

// Signed high-word product (uses native MulHS when target supports FT_MULHS, else MulHU identity)
Value Lowering::mulhs(Value a, Value b) {
    if (_has_mulhs) return _b.op(::Op::MulHS, a, b);
    const Value hu = _b.op(::Op::MulHU, a, b);
    const uint32_t sh = _b.wide ? 63u : 31u;
    const Value sa = _b.op(::Op::And, _b.op(::Op::ShrA, a, _b.c(sh)), b);
    const Value sb = _b.op(::Op::And, _b.op(::Op::ShrA, b, _b.c(sh)), a);
    return _b.op(::Op::Sub, _b.op(::Op::Sub, hu, sa), sb);
}

// Two words of 32 bits
void Lowering::multiply(Value a, Value b, bool sign, Value& low, Value& high) {
    if (_b.wide) {
        const Value r = sign ? _b.op(::Op::Mul, _b.sext(a, 4), _b.sext(b, 4)) : _b.op(::Op::Mul, a, b);
        low = _b.zext(r, 4), high = _b.op(::Op::ShrL, r, _b.c(32));
    } else {
        low = _b.op(::Op::Mul, a, b), high = sign ? mulhs(a, b) : _b.op(::Op::MulHU, a, b);
    }
}

// IMUL with the result in a register
void Lowering::multiply_low(const Insn& in, Value a, Value b, uint8_t live_flags) {
    const uint32_t bytes = in.size;
    Value low = nullptr, more = nullptr;
    if (bytes == 8) {
        low = _b.op(::Op::Mul, a, b);
        if (live_flags) {
            const Value high = mulhs(a, b);
            more = is(::Op::Ne, high, _b.op(::Op::ShrA, low, _b.c(63)));
        }
    } else if (bytes == 4) {
        Value high = nullptr;
        multiply(a, b, true, low, high);
        if (live_flags) more = is(::Op::Ne, high, _b.zext(_b.op(::Op::ShrA, _b.sext(low, 4), _b.c(31)), 4));
    } else {
        const Value r = _b.op(::Op::Mul, _b.sext(a, bytes), _b.sext(b, bytes));
        low = _b.zext(r, bytes);
        if (live_flags) more = is(::Op::Ne, r, _b.sext(r, bytes));
    }
    set_reg(in.reg, bytes, low, in.rex);
    if (live_flags) set_flags({FlagOp::kProduct, static_cast<uint8_t>(bytes), more, nullptr, nullptr, nullptr});
}

bool Lowering::plain(const JitInsn& n, uint8_t live_flags) {
    const Insn& in = n.in;
    const uint32_t op = in.op, bytes = in.size, which = in.reg & 7u;
    const bool flags_dead = live_flags == 0;
    Flags flags{};
    if (op < 0x40 && (op & 7u) < 6) {
        const uint32_t kind = op >> 3;
        const bool to_reg = op & 2u, keeps = kind == 7;
        if (op & 4u) {
            const Value r = arithmetic(kind, reg(kAx, bytes, true), immediate(n, bytes), bytes, flags, live_flags != 0);
            if (!keeps) set_reg(kAx, bytes, r, true);
        } else if (in.mod == 3 && (kind == 5 || kind == 6) && in.reg == in.rm) {
            const Value z = bytes == 8 ? _b.c64(0) : _b.c(0);
            set_reg(in.reg, bytes, z, in.rex);
            flags = {FlagOp::kLogic, static_cast<uint8_t>(bytes), z, nullptr, nullptr, z};
        } else {
            const bool is_rmw = !keeps && !to_reg;
            const Value ca = !is_rmw ? cached_addr(in, bytes, false) : nullptr;
            const Place p = ca ? Place{true, 0, in.seg, nullptr, ca} : place(in, is_rmw ? bytes : 0u);
            const Value m = get(p, bytes, in.rex), v = reg(in.reg, bytes, in.rex),
                        r = to_reg ? arithmetic(kind, v, m, bytes, flags, live_flags != 0) : arithmetic(kind, m, v, bytes, flags, live_flags != 0);
            if (!keeps) to_reg ? set_reg(in.reg, bytes, r, in.rex) : put(p, bytes, r, in.rex);
        }
        if (live_flags) set_flags(flags);
        return true;
    }
    switch (op) {
    case 0x06: case 0x0E: case 0x16: case 0x1E: {
        constexpr size_t kSegOff[] = {offsetof(abi::x86::VmRegs, es), offsetof(abi::x86::VmRegs, cs), offsetof(abi::x86::VmRegs, ss), offsetof(abi::x86::VmRegs, ds)};
        push(bytes, kept(2, offsetof(JitState, g) + kSegOff[op >> 3 & 3u]));
        return true;
    }
    case 0x07: case 0x1F: {
        const size_t seg_off = op == 0x07 ? offsetof(abi::x86::VmRegs, es) : offsetof(abi::x86::VmRegs, ds);
        const Value sp = stack(0), sel = _b.zext(load(kSs, sp, bytes), 2);
        if (_shape.direct & 64u) {
            set_reg(kSp, _shape.stack, stack(static_cast<int32_t>(bytes)), true);
            set_real_seg(op == 0x07 ? kEs : kDs, sel);
            return true;
        }
        Block* const same = _b.block();
        _b.br(is(::Op::Eq, sel, kept(2, offsetof(JitState, g) + seg_off)), same, retry(), RirBuilder::kAlways);
        _b.bb = same;
        set_reg(kSp, _shape.stack, stack(static_cast<int32_t>(bytes)), true);
        return true;
    }
    case 0x8C: {
        constexpr size_t kSegOff[] = {offsetof(abi::x86::VmRegs, es), offsetof(abi::x86::VmRegs, cs), offsetof(abi::x86::VmRegs, ss),
                                      offsetof(abi::x86::VmRegs, ds), offsetof(abi::x86::VmRegs, fs), offsetof(abi::x86::VmRegs, gs)};
        if (which >= 6) return false;
        const uint32_t w = in.mod == 3 ? bytes : 2u;
        put(place(in), w, kept(2, offsetof(JitState, g) + kSegOff[which]), in.rex);
        return true;
    }
    case 0x8E: {
        constexpr size_t kSegOff[] = {offsetof(abi::x86::VmRegs, es), offsetof(abi::x86::VmRegs, cs), offsetof(abi::x86::VmRegs, ss),
                                      offsetof(abi::x86::VmRegs, ds), offsetof(abi::x86::VmRegs, fs), offsetof(abi::x86::VmRegs, gs)};
        if (which >= 6 || which == 1 || which == 2) return false;
        const Value sel = get(place(in), 2, in.rex);
        if (_shape.direct & 64u) {
            set_real_seg(which, sel);
            return true;
        }
        // In 32-bit protected mode (e.g. i386 Linux TLS), GDT entries for FS/GS can be
        // updated in place and reloaded with the same selector; always fall back to load_seg().
        if (which == 4 || which == 5) return false;
        Block* const same = _b.block();
        _b.br(is(::Op::Eq, sel, kept(2, offsetof(JitState, g) + kSegOff[which])), same, retry(), RirBuilder::kAlways);
        _b.bb = same;
        return true;
    }
    case 0xC4: case 0xC5: {
        if (!(_shape.direct & 64u) || in.mod == 3 || bytes != 2) return false;
        const Value v = load(in.seg, offset(in), 4);
        set_reg(in.reg, 2, _b.zext(v, 2), in.rex);
        set_real_seg(op == 0xC4 ? kEs : kDs, _b.op(::Op::ShrL, v, _b.c(16)));
        return true;
    }
    case 0xEC: case 0xED: {
        const Value ok = call(Helper::kPortIn, {_state, reg(kDx, 2, true), _b.c(bytes)}, true);
        Block *const next = _b.block(), *const fail = _b.block();
        _b.br(ok, next, fail, RirBuilder::kAlways);
        const Env saved = _env;
        _b.bb = fail;
        Block* const done = _b.block();
        _b.br(kept(4, offsetof(JitState, retry)), retry(), done, RirBuilder::kNever);
        _b.bb = done;
        set_reg(kAx, bytes, kept(bytes, offsetof(JitState, io_val)), true);
        _b.br(leaving(rip_const(n.rip + in.len), false));
        _env = saved;
        _b.bb = next;
        set_reg(kAx, bytes, kept(bytes, offsetof(JitState, io_val)), true);
        return true;
    }
    case 0xEE: case 0xEF: {
        const Value ok = call(Helper::kPortOut, {_state, reg(kDx, 2, true), reg(kAx, bytes, true), _b.c(bytes)}, true);
        Block *const next = _b.block(), *const fail = _b.block();
        _b.br(ok, next, fail, RirBuilder::kAlways);
        _b.bb = fail;
        _b.br(kept(4, offsetof(JitState, retry)), retry(), leaving(rip_const(n.rip + in.len), false), RirBuilder::kNever);
        _b.bb = next;
        return true;
    }
    case 0xFA: {
        const Value cpl = _b.op(::Op::And, _b.op(::Op::ShrL, kept(2, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, ss) + offsetof(abi::x86::VmSeg, attrib)), _b.c(5)), _b.c(3));
        Block* const ring0 = _b.block();
        _b.br(is(::Op::Eq, cpl, _b.c(0)), ring0, retry(), RirBuilder::kAlways);
        _b.bb = ring0;
        const size_t rf = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
        keep(4, rf, _b.op(::Op::And, kept(4, rf), _b.c(~static_cast<uint32_t>(hw::kEflagsIf))));
        return true;
    }
    case 0xFC: case 0xFD: {
        const size_t rf = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
        const Value f = kept(4, rf);
        keep(4, rf, op == 0xFC ? _b.op(::Op::And, f, _b.c(~static_cast<uint32_t>(hw::kEflagsDf))) : _b.op(::Op::Or, f, _b.c(static_cast<uint32_t>(hw::kEflagsDf))));
        return true;
    }
    case 0x40: case 0x41: case 0x42: case 0x43: case 0x44: case 0x45: case 0x46: case 0x47:
    case 0x48: case 0x49: case 0x4A: case 0x4B: case 0x4C: case 0x4D: case 0x4E: case 0x4F: {
        const Value a = reg(in.rm, bytes, true);
        if (live_flags & kOther) {
            set_reg(in.rm, bytes, count(a, bytes, op & 8u, flags, (live_flags & kCf) != 0), true);
            set_flags(flags);
        } else {
            set_reg(in.rm, bytes, _b.zext(_b.op(op & 8u ? ::Op::Sub : ::Op::Add, a, _b.c(1)), bytes), true);
        }
        return true;
    }
    case 0x50: case 0x51: case 0x52: case 0x53: case 0x54: case 0x55: case 0x56: case 0x57: push(bytes, reg(in.rm, bytes, true)); return true;
    case 0x58: case 0x59: case 0x5A: case 0x5B: case 0x5C: case 0x5D: case 0x5E: case 0x5F: {
        const Value sp = stack(0), v = load(kSs, sp, bytes);
        set_reg(kSp, _shape.stack, stack(static_cast<int32_t>(bytes)), true);
        set_reg(in.rm, bytes, v, true);
        return true;
    }
    case 0x60: { // PUSHA / PUSHAD
        const Value orig_sp = reg(kSp, bytes, true);
        const Value vals[8] = {reg(0, bytes, true), reg(1, bytes, true), reg(2, bytes, true), reg(3, bytes, true),
                               orig_sp, reg(5, bytes, true), reg(6, bytes, true), reg(7, bytes, true)};
        if ((_shape.flat >> kSs & 1u) || ((_shape.direct & 64u) != 0 && _shape.stack == 2)) {
            const uint32_t total = 8u * bytes;
            const Value new_sp = stack(-static_cast<int32_t>(total));
            const Value addr = access(kSs, new_sp, total, true, retry());
            invalidate_cw_mem();
            for (uint32_t i = 0; i < 8; ++i) guest_store(bytes, _b.at(addr, (7u - i) * bytes), vals[i]);
            set_reg(kSp, _shape.stack, new_sp, true);
            return true;
        }
        for (uint32_t i = 8; i-- > 0;) store(kSs, stack(-static_cast<int32_t>((i + 1u) * bytes)), bytes, vals[i]);
        set_reg(kSp, _shape.stack, stack(-static_cast<int32_t>(8u * bytes)), true);
        return true;
    }
    case 0x61: { // POPA / POPAD
        if ((_shape.flat >> kSs & 1u) || ((_shape.direct & 64u) != 0 && _shape.stack == 2)) {
            const uint32_t total = 8u * bytes;
            const Value sp = stack(0);
            const Value addr = access(kSs, sp, total, false, retry());
            for (uint32_t i = 0; i < 8; ++i)
                if (7u - i != kSp) set_reg(7u - i, bytes, guest_load(bytes, _b.at(addr, i * bytes)), true);
            set_reg(kSp, _shape.stack, stack(static_cast<int32_t>(total)), true);
            return true;
        }
        Value vals[8]{};
        for (uint32_t i = 0; i < 8; ++i) vals[7u - i] = load(kSs, stack(static_cast<int32_t>(i * bytes)), bytes);
        for (uint32_t i = 0; i < 8; ++i)
            if (i != kSp) set_reg(i, bytes, vals[i], true);
        set_reg(kSp, _shape.stack, stack(static_cast<int32_t>(8u * bytes)), true);
        return true;
    }
    case 0x63: {
        if (!_mode64) return false;
        const uint32_t from = bytes == 2 ? 2u : 4u;
        const Value ca = cached_addr(in, from, false);
        const Value v = ca ? guest_load(from, ca) : get(place(in), from, in.rex);
        set_reg(in.reg, bytes, bytes == 8 ? _b.sext(v, 4) : v, in.rex);
        return true;
    }
    case 0x68: case 0x6A: push(bytes, immediate(n, bytes)); return true;
    case 0x69: case 0x6B: {
        const Value ca = cached_addr(in, bytes, false);
        const Value m = ca ? guest_load(bytes, ca) : get(place(in), bytes, in.rex);
        multiply_low(in, m, immediate(n, bytes), live_flags);
        return true;
    }
    case 0x80: case 0x81: case 0x83: {
        const Value ca = which == 7 ? cached_addr(in, bytes, false) : nullptr;
        const Place p = ca ? Place{true, 0, in.seg, nullptr, ca} : place(in, which != 7 ? bytes : 0u);
        const Value r = arithmetic(which, get(p, bytes, in.rex), immediate(n, bytes), bytes, flags, live_flags != 0);
        if (which != 7) put(p, bytes, r, in.rex);
        if (live_flags) set_flags(flags);
        return true;
    }
    case 0x84: case 0x85: {
        const Value ca = cached_addr(in, bytes, false);
        const Value m = ca ? guest_load(bytes, ca) : get(place(in), bytes, in.rex);
        arithmetic(4, m, reg(in.reg, bytes, in.rex), bytes, flags);
        if (live_flags) set_flags(flags);
        return true;
    }
    case 0x86: case 0x87: {
        const Place p = place(in, bytes);
        const Value v = get(p, bytes, in.rex);
        put(p, bytes, reg(in.reg, bytes, in.rex), in.rex);
        set_reg(in.reg, bytes, v, in.rex);
        return true;
    }
    case 0x88: case 0x89: {
        const Value v = reg(in.reg, bytes, in.rex);
        if (const Value a = cached_addr(in, bytes, true)) {
            guest_store(bytes, a, v);
            if (bytes == 2) {
                const int8_t rc = known_x87_rc(v);
                if (rc >= 0) {
                    _env.cw_mem_addr = a;
                    _env.cw_mem_base = (in.index == kNoReg && in.base != kNoReg) ? gpr(in.base) : nullptr;
                    _env.cw_mem_disp = in.disp;
                    _env.cw_mem_seg = in.index == kNoReg ? static_cast<uint8_t>(in.seg) : 0xFFu;
                    _env.cw_mem_rc = rc;
                } else {
                    invalidate_cw_mem();
                }
            } else {
                invalidate_cw_mem();
            }
        } else {
            put(place(in), bytes, v, in.rex);
        }
        return true;
    }
    case 0x8A: case 0x8B: {
        if (const Value a = cached_addr(in, bytes, false)) set_reg(in.reg, bytes, guest_load(bytes, a), in.rex);
        else set_reg(in.reg, bytes, get(place(in), bytes, in.rex), in.rex);
        return true;
    }
    case 0x8D:
        if (in.mod == 3) return false;
        set_reg(in.reg, bytes, _b.zext(offset(in), bytes), in.rex);
        return true;
    case 0x8F: { // POP r/m
        if (which) return false;
        const Value sp = stack(0), v = load(kSs, sp, bytes);
        const Value new_sp = stack(static_cast<int32_t>(bytes));
        if (in.mod == 3) {
            set_reg(kSp, _shape.stack, new_sp, true);
            set_reg(in.rm, bytes, v, in.rex);
        } else {
            Value ea = nullptr;
            if (in.base == kSp || in.index == kSp) {
                // Intel SDM: POP [ESP/RSP + disp] computes EA using post-pop SP, while a store fault must roll back SP.
                const Value saved_sp = _env.gpr[kSp];
                const uint16_t saved_dirty = _env.dirty;
                set_reg(kSp, _shape.stack, new_sp, true);
                ea = offset(in);
                _env.gpr[kSp] = saved_sp;
                _env.dirty = saved_dirty;
            } else {
                ea = offset(in);
            }
            store(in.seg, ea, bytes, v);
            set_reg(kSp, _shape.stack, new_sp, true);
        }
        return true;
    }
    case 0x90: case 0x91: case 0x92: case 0x93: case 0x94: case 0x95: case 0x96: case 0x97: {
        if (in.rm == kAx) return true;
        const Value v = reg(in.rm, bytes, true);
        set_reg(in.rm, bytes, reg(kAx, bytes, true), true), set_reg(kAx, bytes, v, true);
        return true;
    }
    case 0x98: set_reg(kAx, bytes, _b.zext(_b.sext(reg(kAx, bytes / 2u, true), bytes / 2u), bytes), true); return true;
    case 0x99: set_reg(kDx, bytes, _b.zext(_b.op(::Op::ShrA, _b.sext(reg(kAx, bytes, true), bytes), _b.c(_b.wide ? 63u : 31u)), bytes), true); return true;
    case 0x9B: { // FWAIT / WAIT
        if (!(_shape.direct & 8u)) return false;
        x87_no_error();
        return true;
    }
    case 0x9E: { // SAHF
        settle_rflags();
        const size_t rf_off = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
        const Value ah = reg(kAx + 4u, 1, false);
        keep(4, rf_off, _b.op(::Op::Or, _b.op(::Op::And, kept(4, rf_off), _b.c(~0xD5u)), _b.op(::Op::And, ah, _b.c(0xD5u))));
        set_flags({});
        return true;
    }
    case 0x9F: { // LAHF
        settle_rflags();
        const Value rf = kept(4, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags));
        set_reg(kAx + 4u, 1, _b.op(::Op::Or, _b.op(::Op::And, rf, _b.c(0xD5u)), _b.c(2u)), false);
        return true;
    }
    case 0x9C: { // PUSHF / PUSHFD / PUSHFQ
        if (!_mode64 && !(_shape.direct & (16u | 64u)) && !(_shape.mode == 4 && (_shape.direct & 3u) == 3u)) return false;
        settle_rflags();
        const size_t rf_off = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
        Value v = kept(bytes, rf_off);
        if (bytes == 8) v = _b.op(::Op::And, v, _b.c64(~(hw::kEflagsVm | hw::kEflagsRf)));
        else if (bytes == 4) v = _b.op(::Op::And, v, _b.c(~static_cast<uint32_t>(hw::kEflagsVm | hw::kEflagsRf)));
        v = _b.op(::Op::Or, v, _b.c(static_cast<uint32_t>(hw::kEflagsFixed)));
        push(bytes, v);
        return true;
    }
    case 0x9D: { // POPF / POPFD / POPFQ
        const Value sp = stack(0), v = load(kSs, sp, bytes);
        const uint32_t rf_sz = bytes == 8 ? 8u : 4u;
        const size_t rf = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
        const Value cur_rf = kept(rf_sz, rf);
        auto rf_c = [&](uint64_t val) { return rf_sz == 8 ? _b.c64(val) : _b.c(static_cast<uint32_t>(val)); };
        const Value tf_zero = is(::Op::Eq, _b.op(::Op::And, v, rf_c(hw::kEflagsTf)), rf_c(0));
        if (_shape.direct & 16u) {
            Block* const fast = _b.block();
            _b.br(tf_zero, fast, retry(), RirBuilder::kAlways);
            _b.bb = fast;
            set_reg(kSp, _shape.stack, stack(static_cast<int32_t>(bytes)), true);
            const uint64_t may = bytes == 2 ? 0x4DD5ull : 0x244DD5ull;
            keep(rf_sz, rf, _b.op(::Op::Or, _b.op(::Op::And, cur_rf, rf_c(~may)), _b.op(::Op::And, v, rf_c(may))));
            set_flags({});
            return true;
        }
        const Value enabling_if = _b.op(::Op::And, _b.op(::Op::Not, cur_rf), v);
        const Value irq_block = _b.op(::Op::And, is(::Op::Ne, _b.op(::Op::And, enabling_if, rf_c(hw::kEflagsIf)), rf_c(0)),
                                      is(::Op::Ne, kept(4, offsetof(JitState, irq_pending)), _b.c(0)));
        const Value no_irq = is(::Op::Eq, irq_block, _b.c(0));
        if (_shape.direct & 64u) {
            Block* const fast = _b.block();
            _b.br(_b.op(::Op::And, tf_zero, no_irq), fast, retry(), RirBuilder::kAlways);
            _b.bb = fast;
            set_reg(kSp, _shape.stack, stack(static_cast<int32_t>(bytes)), true);
            const uint64_t may = bytes == 2 ? 0x7FD5ull : 0x247FD5ull;
            keep(rf_sz, rf, _b.op(::Op::Or, _b.op(::Op::And, cur_rf, rf_c(~may)), _b.op(::Op::And, v, rf_c(may))));
            set_flags({});
            return true;
        }
        const Value cpl = _b.op(::Op::And, _b.op(::Op::ShrL, kept(2, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, ss) + offsetof(abi::x86::VmSeg, attrib)), _b.c(5)), _b.c(3));
        const Value ring0 = is(::Op::Eq, cpl, _b.c(0));
        Value priv_ok = ring0;
        if (!_mode64 && (_shape.direct & 3u) == 3u) {
            const Value no_vm = is(::Op::Eq, _b.op(::Op::And, cur_rf, rf_c(hw::kEflagsVm)), rf_c(0));
            const Value iopl3 = is(::Op::Eq, _b.op(::Op::And, cur_rf, rf_c(hw::kEflagsIopl)), rf_c(hw::kEflagsIopl));
            priv_ok = _b.op(::Op::And, no_vm, _b.op(::Op::Or, ring0, iopl3));
        } else if (!_mode64) {
            priv_ok = _b.op(::Op::And, ring0, is(::Op::Eq, _b.op(::Op::And, cur_rf, rf_c(hw::kEflagsVm)), rf_c(0)));
        }
        const Value ok = _b.op(::Op::And, _b.op(::Op::And, priv_ok, tf_zero), no_irq);
        Block* const fast = _b.block();
        _b.br(ok, fast, retry(), RirBuilder::kAlways);
        _b.bb = fast;
        set_reg(kSp, _shape.stack, stack(static_cast<int32_t>(bytes)), true);
        const uint64_t may_r0 = bytes == 2 ? 0x7FD5ull : 0x247FD5ull;
        const uint64_t may_r3 = bytes == 2 ? 0x4FD5ull : 0x244FD5ull;
        const Value may = (!_mode64 && (_shape.direct & 3u) == 3u) ? _b.select(ring0, rf_c(may_r0), rf_c(may_r3)) : rf_c(may_r0);
        keep(rf_sz, rf, _b.op(::Op::Or, _b.op(::Op::And, cur_rf, _b.op(::Op::Not, may)), _b.op(::Op::And, v, may)));
        set_flags({});
        return true;
    }
    case 0xA0: case 0xA1: case 0xA2: case 0xA3: {
        const Value at = offset(in);
        if (op & 2u) store(in.seg, at, bytes, reg(kAx, bytes, true));
        else set_reg(kAx, bytes, load(in.seg, at, bytes), true);
        return true;
    }
    case 0xA4: case 0xA5: case 0xAA: case 0xAB: {
        if ((in.rep && in.rep != 0xF3) || bytes > gpr_bytes()) return false;
        const bool from = (op & 0xFEu) == 0xA4;
        if (!in.rep) {
            const Value di = reg(kDi, in.address, true);
            const Value df = _b.op(::Op::And, kept(4, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags)), _b.c(hw::kEflagsDf));
            const Value delta = _b.select(is(::Op::Ne, df, _b.c(0)), _mode64 ? _b.c64(0ull - bytes) : _b.c(0u - bytes), _b.c(bytes));
            if (from) {
                const Value si = reg(kSi, in.address, true);
                const Value v = load(in.seg, si, bytes);
                store(kEs, di, bytes, v);
                set_reg(kSi, in.address, _b.zext(_b.op(::Op::Add, si, delta), in.address), true);
            } else {
                store(kEs, di, bytes, reg(kAx, bytes, true));
            }
            set_reg(kDi, in.address, _b.zext(_b.op(::Op::Add, di, delta), in.address), true);
            return true;
        }
        const uint32_t gb = gpr_bytes();
        const Value cnt = reg(kCx, in.address, true);
        const Value orig_di = gpr(kDi), orig_cx = gpr(kCx);
        const Value orig_si = from ? gpr(kSi) : nullptr;
        const Value orig_ax = !from ? gpr(kAx) : nullptr;
        const Env saved_env = _env;
        const bool flat_direct32 = !_mode64 && _shape.mode == 4 && in.address == 4 && (_shape.direct & 3u) == 3u &&
                                   (_shape.flat >> kEs & 1u) && (!from || (_shape.flat >> in.seg & 1u));
        const bool flat_arena = (_shape.direct & 16u) != 0 && in.address == _shape.mode &&
                                (_mode64 ? (!from || (in.seg != kFs && in.seg != kGs))
                                         : ((_shape.flat >> kEs & 1u) && (!from || (_shape.flat >> in.seg & 1u))));
        const bool can_inline = flat_direct32 || flat_arena;
        Block *const do_rep = _b.block(), *const done = _b.block();
        _b.br(is(::Op::Ne, cnt, in.address == 8 ? _b.c64(0) : _b.c(0)), do_rep, done, RirBuilder::kLikely);
        _b.bb = do_rep;
        Value fast_di = nullptr, fast_si = nullptr, fast_cx = nullptr;
        if (can_inline) {
            Block *const chk_bounds = _b.block(), *const chk_clean = _b.block(), *const fast_bb = _b.block(), *const slow_rep = _b.block();
            const Value rf = kept(4, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags));
            Value pre_ok = is(::Op::Eq, _b.op(::Op::And, rf, _b.c(static_cast<uint32_t>(hw::kEflagsDf | hw::kEflagsTf))), _b.c(0));
            const uint32_t max_cnt = 4096u / bytes;
            pre_ok = _b.op(::Op::And, pre_ok, is(::Op::LeU, cnt, _mode64 ? _b.c64(max_cnt) : _b.c(max_cnt)));
            Value val_byte = nullptr;
            if (!from) {
                val_byte = _b.zext(orig_ax, 1);
                if (bytes > 1) {
                    const Value val_full = _b.zext(orig_ax, bytes);
                    const Value spread = bytes == 2 ? _b.op(::Op::Mul, val_byte, _b.c(0x0101u))
                                       : bytes == 4 ? _b.op(::Op::Mul, val_byte, _b.c(0x01010101u))
                                                    : _b.op(::Op::Mul, val_byte, _b.c64(0x0101010101010101ull));
                    pre_ok = _b.op(::Op::And, pre_ok, is(::Op::Eq, val_full, spread));
                }
            }
            _b.br(pre_ok, chk_bounds, slow_rep, RirBuilder::kLikely);
            _b.bb = chk_bounds;
            const uint32_t sh = bytes == 1 ? 0u : bytes == 2 ? 1u : bytes == 4 ? 2u : 3u;
            const Value byte_count = sh ? _b.op(::Op::Shl, cnt, _b.c(sh)) : cnt;
            const Value dst_w = _mode64 ? orig_di : _b.zext(orig_di, 4);
            const Value src_w = from ? (_mode64 ? orig_si : _b.zext(orig_si, 4)) : nullptr;
            const Value dend = flat_direct32 ? kept(4, offsetof(JitState, direct_end)) : nullptr;
            auto in_ram = [&](Value va_w) -> Value {
                if (flat_arena) {
                    return _b.op(::Op::And, is(::Op::LeU, byte_count, _arena_size),
                                 is(::Op::LeU, va_w, _b.op(::Op::Sub, _arena_size, byte_count)));
                }
                const Value rel = _b.zext(_b.op(::Op::Sub, va_w, _b.c(0x100000u)), 4);
                const Value hi_ok = _b.op(::Op::And, is(::Op::LeU, byte_count, _high_span),
                                          is(::Op::LeU, rel, _b.op(::Op::Sub, _high_span, byte_count)));
                const Value lo_ok = _b.op(::Op::And, is(::Op::LeU, byte_count, dend),
                                          is(::Op::LeU, va_w, _b.op(::Op::Sub, dend, byte_count)));
                return _b.op(::Op::Or, hi_ok, lo_ok);
            };
            Value bounds_ok = in_ram(dst_w);
            if (from) {
                const Value dst_end = _b.op(::Op::Add, dst_w, byte_count);
                const Value src_end = _b.op(::Op::Add, src_w, byte_count);
                const Value no_overlap = _b.op(::Op::Or, is(::Op::LeU, dst_end, src_w), is(::Op::LeU, src_end, dst_w));
                bounds_ok = _b.op(::Op::And, _b.op(::Op::And, bounds_ok, in_ram(src_w)), no_overlap);
            }
            _b.br(bounds_ok, chk_clean, slow_rep, RirBuilder::kLikely);
            _b.bb = chk_clean;
            const Value dst_last = _b.op(::Op::Add, dst_w, _b.op(::Op::Sub, byte_count, _mode64 ? _b.c64(1) : _b.c(1)));
            const Value pm0 = _b.load(1, _b.op(::Op::Add, _page_map, _b.op(::Op::ShrL, dst_w, _b.c(JitState::kPageShift))));
            const Value pm1 = _b.load(1, _b.op(::Op::Add, _page_map, _b.op(::Op::ShrL, dst_last, _b.c(JitState::kPageShift))));
            _b.br(is(::Op::Eq, _b.op(::Op::Or, pm0, pm1), _b.c(0)), fast_bb, slow_rep, RirBuilder::kAlways);
            _b.bb = fast_bb;
            const bool add_base = !flat_arena || !_mode64 || (_shape.direct & 32u) != 0;
            const Value dst_host = add_base ? _b.op(::Op::Add, _direct_ram, dst_w) : dst_w;
            if (from) {
                const Value src_host = add_base ? _b.op(::Op::Add, _direct_ram, src_w) : src_w;
                _b.add(_b.f->newInst(::Op::MemCopy, IT_VOID, _b.bb, IRFunc::zeroLoc, dst_host, src_host, byte_count));
                fast_si = _mode64 ? _b.op(::Op::Add, orig_si, byte_count) : _b.zext(_b.op(::Op::Add, orig_si, byte_count), 4);
            } else {
                _b.add(_b.f->newInst(::Op::MemSet, IT_VOID, _b.bb, IRFunc::zeroLoc, dst_host, val_byte, byte_count));
            }
            invalidate_cw_mem();
            fast_di = _mode64 ? _b.op(::Op::Add, orig_di, byte_count) : _b.zext(_b.op(::Op::Add, orig_di, byte_count), 4);
            fast_cx = _mode64 ? _b.c64(0) : _b.c(0);
            _b.br(done);
            _b.bb = slow_rep;
        }
        if (from) keep(gb, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rsi), orig_si);
        else keep(gb, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rax), orig_ax);
        keep(gb, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rdi), orig_di);
        keep(gb, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rcx), orig_cx);
        keep_region();
        const Value ok = call(Helper::kRepString, {_state, _b.word(reinterpret_cast<intptr_t>(&n.in))}, true);
        const Value new_di = kept(gb, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rdi));
        const Value new_si = from ? kept(gb, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rsi)) : nullptr;
        const Value new_cx = kept(gb, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rcx));
        set_reg(kDi, gb, new_di, true);
        if (from) set_reg(kSi, gb, new_si, true);
        set_reg(kCx, gb, new_cx, true);
        Block *const next = _b.block(), *const fail = _b.block();
        _b.br(ok, next, fail, RirBuilder::kAlways);
        _b.bb = fail;
        _b.br(kept(4, offsetof(JitState, retry)), retry(), leaving(rip_const(n.rip + in.len), false), RirBuilder::kNever);
        _b.bb = next;
        _b.br(done);
        _b.bb = done;
        _env = saved_env;
        const Value phi_di = _b.f->newInst(::Op::Phi, IT_W, done);
        addArg(phi_di, orig_di);
        if (can_inline) addArg(phi_di, fast_di);
        addArg(phi_di, new_di);
        const Value res_di = _b.add(phi_di);
        const Value phi_cx = _b.f->newInst(::Op::Phi, IT_W, done);
        addArg(phi_cx, orig_cx);
        if (can_inline) addArg(phi_cx, fast_cx);
        addArg(phi_cx, new_cx);
        const Value res_cx = _b.add(phi_cx);
        Value res_si = nullptr;
        if (from) {
            const Value phi_si = _b.f->newInst(::Op::Phi, IT_W, done);
            addArg(phi_si, orig_si);
            if (can_inline) addArg(phi_si, fast_si);
            addArg(phi_si, new_si);
            res_si = _b.add(phi_si);
        }
        set_reg(kDi, gb, res_di, true);
        if (from) set_reg(kSi, gb, res_si, true);
        set_reg(kCx, gb, res_cx, true);
        for (AddrCache& c : _env.addrs) c = AddrCache{};
        _env.hoist_ok = 0;
        _env.no_hoist = true;
        invalidate_cw_mem();
        return true;
    }
    case 0xA6: case 0xA7: case 0xAE: case 0xAF: {
        if (bytes > gpr_bytes()) return false;
        const bool is_cmps = (op & 0xFEu) == 0xA6;
        if (!in.rep) {
            const Value di = reg(kDi, in.address, true);
            const Value df = _b.op(::Op::And, kept(4, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags)), _b.c(hw::kEflagsDf));
            const Value delta = _b.select(is(::Op::Ne, df, _b.c(0)), _mode64 ? _b.c64(0ull - bytes) : _b.c(0u - bytes), _b.c(bytes));
            if (is_cmps) {
                const Value si = reg(kSi, in.address, true);
                const Value a = load(in.seg, si, bytes);
                const Value b = load(kEs, di, bytes);
                arithmetic(7, a, b, bytes, flags);
                set_reg(kSi, in.address, _b.zext(_b.op(::Op::Add, si, delta), in.address), true);
            } else {
                const Value b = load(kEs, di, bytes);
                arithmetic(7, reg(kAx, bytes, true), b, bytes, flags);
            }
            set_reg(kDi, in.address, _b.zext(_b.op(::Op::Add, di, delta), in.address), true);
            if (live_flags) set_flags(flags);
            return true;
        }
        flush_flags();
        _env.flags = {}, _env.reach_flags = {}, _env.flags_dirty = false, _env.flags_settled = false;
        const uint32_t gb = gpr_bytes();
        const Value cnt = reg(kCx, in.address, true);
        const Value orig_di = gpr(kDi), orig_cx = gpr(kCx);
        const Value orig_si = is_cmps ? gpr(kSi) : nullptr;
        const Value orig_ax = !is_cmps ? gpr(kAx) : nullptr;
        const Env saved_env = _env;
        Block *const do_rep = _b.block(), *const done = _b.block();
        _b.br(is(::Op::Ne, cnt, in.address == 8 ? _b.c64(0) : _b.c(0)), do_rep, done, RirBuilder::kLikely);
        _b.bb = do_rep;
        settle_rflags();
        _env.flags = {}, _env.flags_dirty = false;
        if (is_cmps) keep(gb, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rsi), orig_si);
        else keep(gb, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rax), orig_ax);
        keep(gb, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rdi), orig_di);
        keep(gb, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rcx), orig_cx);
        keep_region();
        const Value ok = call(Helper::kRepString, {_state, _b.word(reinterpret_cast<intptr_t>(&n.in))}, true);
        const Value new_di = kept(gb, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rdi));
        const Value new_si = is_cmps ? kept(gb, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rsi)) : nullptr;
        const Value new_cx = kept(gb, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rcx));
        set_reg(kDi, gb, new_di, true);
        if (is_cmps) set_reg(kSi, gb, new_si, true);
        set_reg(kCx, gb, new_cx, true);
        Block *const next = _b.block(), *const fail = _b.block();
        _b.br(ok, next, fail, RirBuilder::kAlways);
        _b.bb = fail;
        _b.br(kept(4, offsetof(JitState, retry)), retry(), leaving(rip_const(n.rip + in.len), false), RirBuilder::kNever);
        _b.bb = next;
        _b.br(done);
        _b.bb = done;
        _env = saved_env;
        const Value phi_di = _b.f->newInst(::Op::Phi, IT_W, done);
        addArg(phi_di, orig_di), addArg(phi_di, new_di);
        const Value res_di = _b.add(phi_di);
        const Value phi_cx = _b.f->newInst(::Op::Phi, IT_W, done);
        addArg(phi_cx, orig_cx), addArg(phi_cx, new_cx);
        const Value res_cx = _b.add(phi_cx);
        Value res_si = nullptr;
        if (is_cmps) {
            const Value phi_si = _b.f->newInst(::Op::Phi, IT_W, done);
            addArg(phi_si, orig_si), addArg(phi_si, new_si);
            res_si = _b.add(phi_si);
        }
        set_reg(kDi, gb, res_di, true);
        if (is_cmps) set_reg(kSi, gb, res_si, true);
        set_reg(kCx, gb, res_cx, true);
        for (AddrCache& c : _env.addrs) c = AddrCache{};
        _env.hoist_ok = 0;
        return true;
    }
    case 0xAC: case 0xAD: {
        if (in.rep || bytes > gpr_bytes()) return false;
        const Value si = reg(kSi, in.address, true);
        const Value v = load(in.seg, si, bytes);
        const Value df = _b.op(::Op::And, kept(4, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags)), _b.c(hw::kEflagsDf));
        const Value delta = _b.select(is(::Op::Ne, df, _b.c(0)), _mode64 ? _b.c64(0ull - bytes) : _b.c(0u - bytes), _b.c(bytes));
        set_reg(kAx, bytes, v, true);
        set_reg(kSi, in.address, _b.zext(_b.op(::Op::Add, si, delta), in.address), true);
        return true;
    }
    case 0xA8: case 0xA9:
        arithmetic(4, reg(kAx, bytes, true), immediate(n, bytes), bytes, flags);
        if (live_flags) set_flags(flags);
        return true;
    case 0xB0: case 0xB1: case 0xB2: case 0xB3: case 0xB4: case 0xB5: case 0xB6: case 0xB7:
    case 0xB8: case 0xB9: case 0xBA: case 0xBB: case 0xBC: case 0xBD: case 0xBE: case 0xBF: set_reg(in.rm, bytes, immediate(n, bytes), in.rex); return true;
    case 0xC0: case 0xC1: case 0xD0: case 0xD1: {
        const uint32_t smask = bytes == 8 ? 63u : 31u;
        const uint32_t by = op < 0xD0 ? static_cast<uint32_t>(in.imm) & smask : 1u;
        if (n.patched) return false;
        if (by == 0 && in.mod == 3) {
            if (_mode64 && bytes == 4) set_reg(in.rm, 4, reg(in.rm, 4, in.rex), in.rex);
            return true;
        }
        if ((which == 0 || which == 1) && by > 0) {
            const uint32_t w = bytes * 8u, rot = by % w;
            const Place p = place(in, bytes);
            const Value a = get(p, bytes, in.rex);
            Value r = a;
            if (rot) {
                r = _b.op(which == 0 ? ::Op::RotL : ::Op::RotR, a, _b.c(rot), w);
                put(p, bytes, r, in.rex);
            } else if (p.memory) {
                put(p, bytes, a, in.rex);
            }
            if (live_flags) {
                const Value cf = which == 0 ? _b.op(::Op::And, r, _b.c(1)) : top(r, bytes);
                if (!(live_flags & ~kCf)) {
                    set_flags({FlagOp::kProduct, static_cast<uint8_t>(bytes), cf, nullptr, nullptr, nullptr});
                } else {
                    settle_rflags();
                    const Value of = which == 0 ? _b.op(::Op::Xor, top(r, bytes), cf)
                                                : _b.op(::Op::Xor, top(r, bytes), _b.op(::Op::And, _b.op(::Op::ShrL, r, _b.c(w - 2u)), _b.c(1)));
                    const size_t rf_off = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
                    const Value rf = _b.op(::Op::And, kept(4, rf_off), _b.c(~static_cast<uint32_t>(hw::kEflagsCf | hw::kEflagsOf)));
                    keep(4, rf_off, _b.op(::Op::Or, rf, _b.op(::Op::Or, cf, _b.op(::Op::Shl, of, _b.c(11)))));
                    set_flags({});
                }
            }
            return true;
        }
        if ((which == 2 || which == 3) && by > 0) {
            const uint32_t w = bytes * 8u, k = by % (w + 1u);
            const Place p = place(in, bytes);
            const Value a = get(p, bytes, in.rex), old_cf = carry();
            Value r = a, cf = old_cf;
            if (k) {
                if (which == 2) { // RCL
                    cf = _b.op(::Op::And, (w - k) ? _b.op(::Op::ShrL, a, _b.c(w - k)) : a, _b.c(1));
                    Value res = (k > 1) ? _b.op(::Op::Shl, old_cf, _b.c(k - 1u)) : old_cf;
                    if (k < w) res = _b.op(::Op::Or, res, _b.op(::Op::Shl, a, _b.c(k)));
                    if (k > 1) res = _b.op(::Op::Or, res, _b.op(::Op::ShrL, a, _b.c(w + 1u - k)));
                    r = _b.zext(res, bytes);
                } else { // RCR
                    cf = _b.op(::Op::And, (k > 1) ? _b.op(::Op::ShrL, a, _b.c(k - 1u)) : a, _b.c(1));
                    Value res = (w - k) ? _b.op(::Op::Shl, old_cf, _b.c(w - k)) : old_cf;
                    if (k < w) res = _b.op(::Op::Or, res, _b.op(::Op::ShrL, a, _b.c(k)));
                    if (k > 1) res = _b.op(::Op::Or, res, _b.op(::Op::Shl, a, _b.c(w + 1u - k)));
                    r = _b.zext(res, bytes);
                }
                put(p, bytes, r, in.rex);
            } else if (p.memory) {
                put(p, bytes, a, in.rex);
            }
            if (live_flags) {
                if (!(live_flags & ~kCf)) {
                    set_flags({FlagOp::kProduct, static_cast<uint8_t>(bytes), cf, nullptr, nullptr, nullptr});
                } else {
                    settle_rflags();
                    const Value of = which == 2 ? _b.op(::Op::Xor, top(r, bytes), cf)
                                                : _b.op(::Op::Xor, top(r, bytes), _b.op(::Op::And, _b.op(::Op::ShrL, r, _b.c(w - 2u)), _b.c(1)));
                    const size_t rf_off = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
                    const Value rf = _b.op(::Op::And, kept(4, rf_off), _b.c(~static_cast<uint32_t>(hw::kEflagsCf | hw::kEflagsOf)));
                    keep(4, rf_off, _b.op(::Op::Or, rf, _b.op(::Op::Or, cf, _b.op(::Op::Shl, of, _b.c(11)))));
                    set_flags({});
                }
            }
            return true;
        }
        if (which < 4 || by == 0 || by >= bytes * 8u) return false;
        shift(which, place(in, bytes), bytes, by, live_flags, in.rex);
        return true;
    }
    case 0xD7: {
        const Value at = _b.zext(_b.op(::Op::Add, reg(3, in.address, true), reg(kAx, 1, false)), in.address);
        set_reg(kAx, 1, load(in.seg, at, 1), false);
        return true;
    }
    case 0xD2: case 0xD3: {
        if (which == 0 || which == 1) {
            const uint32_t bits = bytes * 8u;
            const Place p = place(in, bytes);
            const Value a = get(p, bytes, in.rex), cnt = _b.op(::Op::And, reg(kCx, 1, true), _b.c(bytes == 8 ? 63u : 31u));
            const Value r = _b.op(which == 0 ? ::Op::RotL : ::Op::RotR, a, cnt, bits);
            put(p, bytes, r, in.rex);
            if (!flags_dead) {
                if (!(live_flags & ~kCf)) {
                    const Value rot_cf = which == 0 ? _b.op(::Op::And, r, _b.c(1)) : top(r, bytes);
                    const Value cf = _b.select(is(::Op::Ne, cnt, _b.c(0)), rot_cf, carry());
                    set_flags({FlagOp::kProduct, static_cast<uint8_t>(bytes), cf, nullptr, nullptr, nullptr});
                } else {
                    settle_rflags();
                    Block *const nz = _b.block(), *const done = _b.block();
                    _b.br(is(::Op::Ne, cnt, _b.c(0)), nz, done, RirBuilder::kLikely);
                    _b.bb = nz;
                    const Value cf = which == 0 ? _b.op(::Op::And, r, _b.c(1)) : top(r, bytes);
                    const Value of = which == 0 ? _b.op(::Op::Xor, top(r, bytes), cf)
                                                : _b.op(::Op::Xor, top(r, bytes), _b.op(::Op::And, _b.op(::Op::ShrL, r, _b.c(bits - 2u)), _b.c(1)));
                    const size_t rf_off = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
                    const Value rf = _b.op(::Op::And, kept(4, rf_off), _b.c(~static_cast<uint32_t>(hw::kEflagsCf | hw::kEflagsOf)));
                    keep(4, rf_off, _b.op(::Op::Or, rf, _b.op(::Op::Or, cf, _b.op(::Op::Shl, of, _b.c(11)))));
                    _b.br(done);
                    _b.bb = done;
                    _env.flags = {};
                    _env.reach_flags = {};
                    _env.flags_dirty = false;
                }
            }
            return true;
        }
        if (which < 4) return false;
        const Place p = place(in, bytes);
        const Value a = get(p, bytes, in.rex), by = _b.op(::Op::And, reg(kCx, 1, true), _b.c(bytes == 8 ? 63u : 31u));
        const bool left = which == 4 || which == 6;
        Value r = left ? _b.zext(_b.op(::Op::Shl, a, by), bytes)
                       : which == 5 ? _b.op(::Op::ShrL, a, by) : _b.zext(_b.op(::Op::ShrA, _b.sext(a, bytes), by), bytes);
        if (bytes < 4) {
            const uint32_t bits = bytes * 8u;
            const Value ov = which == 7 ? _b.zext(_b.op(::Op::ShrA, _b.sext(a, bytes), _b.c(bits - 1u)), bytes) : _b.c(0);
            r = _b.select(is(::Op::LtU, by, _b.c(bits)), r, ov);
        }
        put(p, bytes, r, in.rex);
        if (live_flags) {
            flush_flags();
            Block *const nz = _b.block(), *const done = _b.block();
            _b.br(is(::Op::Ne, by, _b.c(0)), nz, done, RirBuilder::kLikely);
            _b.bb = nz;
            const FlagOp fop = left ? FlagOp::kShl : which == 5 ? FlagOp::kShr : FlagOp::kSar;
            store_flag_slot(0, _b.c(static_cast<uint32_t>(fop) | (bytes << 8)));
            store_flag_slot(1, a);
            store_flag_slot(2, by);
            _b.br(done);
            _b.bb = done;
            _env.flags = {};
            _env.reach_flags = {};
            _env.flags_dirty = false;
            _env.flags_settled = false;
        }
        return true;
    }
    case 0xC6: case 0xC7:
        if (which) return false;
        if (const Value a = cached_addr(in, bytes, true)) {
            const Value iv = immediate(n, bytes);
            guest_store(bytes, a, iv);
            if (bytes == 2) {
                const int8_t rc = known_x87_rc(iv);
                if (rc >= 0) {
                    _env.cw_mem_addr = a;
                    _env.cw_mem_base = (in.index == kNoReg && in.base != kNoReg) ? gpr(in.base) : nullptr;
                    _env.cw_mem_disp = in.disp;
                    _env.cw_mem_seg = in.index == kNoReg ? static_cast<uint8_t>(in.seg) : 0xFFu;
                    _env.cw_mem_rc = rc;
                } else {
                    invalidate_cw_mem();
                }
            } else {
                invalidate_cw_mem();
            }
        } else {
            put(place(in), bytes, immediate(n, bytes), in.rex);
        }
        return true;
    case 0xC8: { // ENTER imm16, 0
        if (n.patched || (in.imm & 31u)) return false;
        const uint32_t frame = static_cast<uint32_t>(in.disp) & 0xFFFFu;
        const Value new_bp = stack(-static_cast<int32_t>(bytes));
        store(kSs, new_bp, bytes, reg(kBp, bytes, true));
        set_reg(kBp, bytes, bytes < _shape.stack ? _b.zext(new_bp, bytes) : new_bp, true);
        set_reg(kSp, _shape.stack, _b.zext(frame ? _b.op(::Op::Sub, new_bp, _b.c(frame)) : new_bp, _shape.stack), true);
        return true;
    }
    case 0xC9: {
        const Value sp = _b.zext(gpr(kBp), _shape.stack), v = load(kSs, sp, bytes);
        set_reg(kSp, _shape.stack, _b.zext(_b.op(::Op::Add, sp, _b.c(bytes)), _shape.stack), true);
        set_reg(kBp, bytes, v, true);
        return true;
    }
    case 0xF5: case 0xF8: case 0xF9: {
        if (!live_flags) return true;
        if (!(live_flags & ~kCf)) {
            const Value cf = op == 0xF8 ? _b.c(0) : op == 0xF9 ? _b.c(1) : _b.flip(carry());
            set_flags({FlagOp::kProduct, 4, cf, nullptr, nullptr, nullptr});
            return true;
        }
        settle_rflags();
        const size_t rf_off = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
        const Value rf = kept(4, rf_off);
        keep(4, rf_off, op == 0xF8 ? _b.op(::Op::And, rf, _b.c(~1u)) : op == 0xF9 ? _b.op(::Op::Or, rf, _b.c(1u)) : _b.op(::Op::Xor, rf, _b.c(1u)));
        set_flags({});
        return true;
    }
    case 0xF6: case 0xF7: {
        if (which < 2) {
            const Value ca = cached_addr(in, bytes, false);
            const Value m = ca ? guest_load(bytes, ca) : get(place(in), bytes, in.rex);
            arithmetic(4, m, immediate(n, bytes), bytes, flags);
            if (live_flags) set_flags(flags);
            return true;
        }
        if (which < 4) {
            const Place p = place(in, bytes);
            const Value v = get(p, bytes, in.rex);
            if (which == 2) {
                put(p, bytes, _b.zext(_b.op(::Op::Not, v), bytes), in.rex);
                return true;
            }
            put(p, bytes, arithmetic(5, _b.c(0), v, bytes, flags), in.rex);
            if (live_flags) set_flags(flags);
            return true;
        }
        if (which <= 5) {
            const Value ca = cached_addr(in, bytes, false);
            const Value b = ca ? guest_load(bytes, ca) : get(place(in), bytes, in.rex);
            if (bytes == 1) {
                const Value a = reg(kAx, 1, true);
                const Value r = which == 5 ? _b.zext(_b.op(::Op::Mul, _b.sext(a, 1), _b.sext(b, 1)), 2) : _b.op(::Op::Mul, a, b);
                set_reg(kAx, 2, r, true);
                if (live_flags) {
                    const Value more = which == 4 ? is(::Op::Ne, _b.op(::Op::ShrL, r, _b.c(8)), _b.c(0))
                                                  : is(::Op::Ne, _b.sext(r, 2), _b.sext(r, 1));
                    set_flags({FlagOp::kProduct, 1, more, nullptr, nullptr, nullptr});
                }
                return true;
            }
            if (bytes == 2) {
                const Value a = reg(kAx, 2, true);
                const Value r = which == 5 ? _b.zext(_b.op(::Op::Mul, _b.sext(a, 2), _b.sext(b, 2)), 4) : _b.op(::Op::Mul, a, b);
                set_reg(kAx, 2, _b.zext(r, 2), true);
                set_reg(kDx, 2, _b.op(::Op::ShrL, r, _b.c(16)), true);
                if (live_flags) {
                    const Value more = which == 4 ? is(::Op::Ne, _b.op(::Op::ShrL, r, _b.c(16)), _b.c(0))
                                                  : is(::Op::Ne, _b.sext(r, 4), _b.sext(r, 2));
                    set_flags({FlagOp::kProduct, 2, more, nullptr, nullptr, nullptr});
                }
                return true;
            }
            if (bytes == 8) {
                const Value a = reg(kAx, 8, true);
                const Value low = _b.op(::Op::Mul, a, b);
                const Value high = which == 5 ? mulhs(a, b) : _b.op(::Op::MulHU, a, b);
                set_reg(kAx, 8, low, true), set_reg(kDx, 8, high, true);
                if (live_flags) {
                    const Value expected = which == 4 ? _b.c64(0) : _b.op(::Op::ShrA, low, _b.c(63));
                    set_flags({FlagOp::kProduct, 8, is(::Op::Ne, high, expected), nullptr, nullptr, nullptr});
                }
                return true;
            }
            Value low = nullptr, high = nullptr;
            multiply(reg(kAx, 4, true), b, which == 5, low, high);
            set_reg(kAx, 4, low, true), set_reg(kDx, 4, high, true);
            if (live_flags) {
                const Value expected = which == 4 ? _b.c(0) : _b.zext(_b.op(::Op::ShrA, _b.sext(low, 4), _b.c(31)), 4);
                set_flags({FlagOp::kProduct, 4, is(::Op::Ne, high, expected), nullptr, nullptr, nullptr});
            }
            return true;
        }
        if (bytes > 2 && !_b.wide) return false;
        const bool sign = which == 7;
        const Value ca = cached_addr(in, bytes, false);
        const Value div_raw = ca ? guest_load(bytes, ca) : get(place(in), bytes, in.rex);
        Block* const nz = _b.block();
        _b.br(is(::Op::Eq, div_raw, bytes == 8 ? _b.c64(0) : _b.c(0)), retry(), nz, RirBuilder::kNever);
        _b.bb = nz;
        if (bytes == 1) {
            const Value num = sign ? _b.sext(reg(kAx, 2, true), 2) : reg(kAx, 2, true);
            const Value den = sign ? _b.sext(div_raw, 1) : div_raw;
            const Value q = _b.op(sign ? ::Op::DivS : ::Op::DivU, num, den);
            const Value r = _b.op(sign ? ::Op::RemS : ::Op::RemU, num, den);
            const Value fits = sign ? is(::Op::Eq, _b.sext(q, 1), q) : is(::Op::Eq, _b.zext(q, 1), q);
            Block* const ok = _b.block();
            _b.br(fits, ok, retry(), RirBuilder::kAlways);
            _b.bb = ok;
            set_reg(kAx, 2, _b.op(::Op::Or, _b.zext(q, 1), _b.op(::Op::Shl, _b.zext(r, 1), _b.c(8))), true);
            return true;
        }
        if (bytes == 2) {
            const Value raw_num = _b.op(::Op::Or, reg(kAx, 2, true), _b.op(::Op::Shl, reg(kDx, 2, true), _b.c(16)));
            const Value num = sign ? _b.sext(raw_num, 4) : raw_num;
            const Value den = sign ? _b.sext(div_raw, 2) : div_raw;
            if (sign && !_b.wide) {
                Block* const safe = _b.block();
                const Value min_neg = _b.op(::Op::And, is(::Op::Eq, num, _b.c(0x80000000u)), is(::Op::Eq, den, _b.c(0xFFFFFFFFu)));
                _b.br(min_neg, retry(), safe, RirBuilder::kNever);
                _b.bb = safe;
            }
            const Value q = _b.op(sign ? ::Op::DivS : ::Op::DivU, num, den);
            const Value r = _b.op(sign ? ::Op::RemS : ::Op::RemU, num, den);
            const Value fits = sign ? is(::Op::Eq, _b.sext(q, 2), q) : is(::Op::Eq, _b.zext(q, 2), q);
            Block* const ok = _b.block();
            _b.br(fits, ok, retry(), RirBuilder::kAlways);
            _b.bb = ok;
            set_reg(kAx, 2, _b.zext(q, 2), true);
            set_reg(kDx, 2, _b.zext(r, 2), true);
            return true;
        }
        if (bytes == 8) {
            // 64-bit DIV/IDIV fast path: RDX == 0 (unsigned) or RDX == sign-ext(RAX) (signed); retry on 128-bit or INT64_MIN / -1.
            const Value lo = reg(kAx, 8, true), hi = reg(kDx, 8, true);
            const Value fast = sign ? _b.op(::Op::And, is(::Op::Eq, hi, _b.op(::Op::ShrA, lo, _b.c(63))),
                                            _b.op(::Op::Xor, _b.op(::Op::And, is(::Op::Eq, lo, _b.word(static_cast<intptr_t>(1ull << 63))),
                                                                   is(::Op::Eq, div_raw, _b.word(-1))),
                                                  _b.c(1)))
                                    : is(::Op::Eq, hi, _b.c64(0));
            Block* const ok = _b.block();
            _b.br(fast, ok, retry(), RirBuilder::kAlways);
            _b.bb = ok;
            const Value q = _b.op(sign ? ::Op::DivS : ::Op::DivU, lo, div_raw);
            const Value r = _b.op(sign ? ::Op::RemS : ::Op::RemU, lo, div_raw);
            set_reg(kAx, 8, q, true);
            set_reg(kDx, 8, r, true);
            return true;
        }
        // 32-bit DIV/IDIV on 64-bit host: EDX:EAX / divisor -> EAX = q, EDX = r; retry on div-by-zero or overflow.
        const Value num = _b.op(::Op::Or, reg(kAx, 4, true), _b.op(::Op::Shl, reg(kDx, 4, true), _b.c(32)));
        const Value den = sign ? _b.sext(div_raw, 4) : div_raw;
        if (sign) {
            // Avoid host INT64_MIN / -1 trap (cannot fit in 32-bit quotient anyway).
            Block* const safe = _b.block();
            const Value min_neg = _b.op(::Op::And, is(::Op::Eq, num, _b.word(static_cast<intptr_t>(1ull << 63))), is(::Op::Eq, den, _b.word(-1)));
            _b.br(min_neg, retry(), safe, RirBuilder::kNever);
            _b.bb = safe;
        }
        const Value q = _b.op(sign ? ::Op::DivS : ::Op::DivU, num, den);
        const Value r = _b.op(sign ? ::Op::RemS : ::Op::RemU, num, den);
        const Value fits = sign ? is(::Op::Eq, _b.sext(q, 4), q) : is(::Op::Eq, _b.zext(q, 4), q);
        Block* const ok = _b.block();
        _b.br(fits, ok, retry(), RirBuilder::kAlways);
        _b.bb = ok;
        set_reg(kAx, 4, _b.zext(q, 4), true);
        set_reg(kDx, 4, _b.zext(r, 4), true);
        return true;
    }
    case 0xD8: case 0xD9: case 0xDA: case 0xDB: case 0xDC: case 0xDD: case 0xDE: case 0xDF:
        return (_shape.direct & 8u) && plain_x87(n);
    case 0xFE: case 0xFF: {
        if (which < 2) {
            const Place p = place(in, bytes);
            const Value a = get(p, bytes, in.rex);
            if (live_flags & kOther) {
                put(p, bytes, count(a, bytes, which == 1, flags, (live_flags & kCf) != 0), in.rex);
                set_flags(flags);
            } else {
                put(p, bytes, _b.zext(_b.op(which == 1 ? ::Op::Sub : ::Op::Add, a, _b.c(1)), bytes), in.rex);
            }
            return true;
        }
        if (which != 6 || op == 0xFE) return false;
        const Value ca = cached_addr(in, bytes, false);
        push(bytes, ca ? guest_load(bytes, ca) : get(place(in), bytes, in.rex));
        return true;
    }
    default: return false;
    }
}

bool Lowering::plain_0f(const JitInsn& n, uint8_t live_flags) {
    const Insn& in = n.in;
    const uint32_t op = in.op & 0xFFu, bytes = in.size;
    if ((in.op & ~0xFFu) == kOp0F38) {
        if ((op == 0xF0 || op == 0xF1) && in.rep == 0 && in.mod != 3 && (bytes == 2 || bytes == 4 || (bytes == 8 && _b.wide))) {
            auto swap_v = [&](Value v) {
                return bytes == 2 ? _b.op(::Op::Or, _b.op(::Op::ShrL, v, _b.c(8)), _b.op(::Op::Shl, _b.zext(v, 1), _b.c(8)))
                                  : _b.op(::Op::Bswap, v, bytes * 8);
            };
            if (op == 0xF0) set_reg(in.reg, bytes, swap_v(load(in.seg, offset(in), bytes)), in.rex);
            else store(in.seg, offset(in), bytes, swap_v(reg(in.reg, bytes, in.rex)));
            return true;
        }
        return (_shape.direct & 8u) && plain_sse(n);
    }
    if ((in.op & ~0xFFu) == kOp0F3A) return false;
    if ((op & 0xF0u) == 0x90) {
        const Place p = place(in);
        put(p, 1, condition(op & 15u), in.rex);
        return true;
    }
    if ((op & 0xF0u) == 0x40) {
        const Value ca = cached_addr(in, bytes, false);
        const Value v = ca ? guest_load(bytes, ca) : get(place(in), bytes, in.rex);
        set_reg(in.reg, bytes, _b.select(condition(op & 15u), v, reg(in.reg, bytes, in.rex)), in.rex);
        return true;
    }
    if ((op & 0xF8u) == 0xC8 && (bytes == 4 || bytes == 8)) {
        set_reg(in.rm, bytes, _b.op(::Op::Bswap, reg(in.rm, bytes, true), bytes * 8), true);
        return true;
    }
    switch (op) {
    case 0x01: {
        if ((in.reg & 7u) != 7) return false;
        const Value cpl = _b.op(::Op::And, _b.op(::Op::ShrL, kept(2, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, ss) + offsetof(abi::x86::VmSeg, attrib)), _b.c(5)), _b.c(3));
        Block* const ring0 = _b.block();
        _b.br(is(::Op::Eq, cpl, _b.c(0)), ring0, retry(), RirBuilder::kAlways);
        _b.bb = ring0;
        if (in.mod == 3) {
            if (!_mode64 || (in.rm & 7u) != 0) return false; // SWAPGS
            const size_t gs_off = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, gs) + offsetof(abi::x86::VmSeg, base);
            const size_t kgs_off = offsetof(JitState, kernel_gs_base);
            const Value a = kept(8, gs_off), b = kept(8, kgs_off);
            keep(8, gs_off, b);
            keep(8, kgs_off, a);
            for (AddrCache& c : _env.addrs)
                if (c.seg == kGs) c = AddrCache{};
            return true;
        }
        const Value ok = call(Helper::kInvlpg, {_state, _b.c(in.seg), offset(in)}, true);
        Block* const cont = _b.block();
        _b.br(ok, cont, leaving(rip_const(n.rip + in.len), false), RirBuilder::kLikely);
        _b.bb = cont;
        for (AddrCache& c : _env.addrs) c = AddrCache{};
        _env.hoist_ok = 0;
        _env.no_hoist = true;
        return true;
    }
    case 0x20: {
        if (in.mod != 3 || in.reg != 2) return false;
        const Value cpl = _b.op(::Op::And, _b.op(::Op::ShrL, kept(2, offsetof(JitState, g) + offsetof(abi::x86::VmRegs, ss) + offsetof(abi::x86::VmSeg, attrib)), _b.c(5)), _b.c(3));
        Block* const ring0 = _b.block();
        _b.br(is(::Op::Eq, cpl, _b.c(0)), ring0, retry(), RirBuilder::kAlways);
        _b.bb = ring0;
        set_reg(in.rm, gpr_bytes(), kept(gpr_bytes(), offsetof(JitState, cr2)), true);
        return true;
    }
    case 0x31: {
        if (!_b.wide) return false;
        const Value tsc = call(Helper::kRdtsc, {_state}, true);
        set_reg(kAx, 4, _b.zext(tsc, 4), true);
        set_reg(kDx, 4, _b.op(::Op::ShrL, tsc, _b.c(32)), true);
        return true;
    }
    case 0xA0: case 0xA8: {
        const size_t off = op == 0xA0 ? offsetof(abi::x86::VmRegs, fs) : offsetof(abi::x86::VmRegs, gs);
        push(bytes, kept(2, offsetof(JitState, g) + off));
        return true;
    }
    case 0xA1: case 0xA9: {
        if (!(_shape.direct & 64u)) return false; // protected mode FS/GS POP must reload GDT descriptor
        const Value sp = stack(0), sel = _b.zext(load(kSs, sp, bytes), 2);
        set_reg(kSp, _shape.stack, stack(static_cast<int32_t>(bytes)), true);
        set_real_seg(op == 0xA1 ? kFs : kGs, sel);
        return true;
    }
    case 0xA4: case 0xAC:
        if (n.patched || (bytes != 4 && bytes != 8)) return false;
        if (!(in.imm & (bytes * 8u - 1u))) return in.mod == 3;
        shift_double(in, live_flags);
        return true;
    case 0xA5: case 0xAD: {
        if (bytes != 4 && bytes != 8) return false;
        const uint32_t bits = bytes * 8u;
        const Place p = place(in, bytes);
        const Value a = get(p, bytes, in.rex), b = reg(in.reg, bytes, in.rex), cnt = _b.op(::Op::And, reg(kCx, 1, true), _b.c(bits - 1u));
        const bool right = op & 8u;
        const Value kept = _b.op(right ? ::Op::ShrL : ::Op::Shl, a, cnt);
        const Value inv = _b.op(::Op::Sub, _b.c(bits), cnt);
        const Value moved = _b.select(is(::Op::Eq, cnt, _b.c(0)), _b.c(0), _b.op(right ? ::Op::Shl : ::Op::ShrL, b, inv));
        const Value res = _b.zext(_b.op(::Op::Or, kept, moved), bytes);
        if (p.memory) {
            if (live_flags) flush_flags();
            Block *const nz = _b.block(), *const done = _b.block();
            _b.br(is(::Op::Ne, cnt, _b.c(0)), nz, done, RirBuilder::kLikely);
            _b.bb = nz;
            put(p, bytes, res, in.rex);
            if (live_flags) {
                const FlagOp fop = right ? FlagOp::kShrd : FlagOp::kShld;
                store_flag_slot(0, _b.c(static_cast<uint32_t>(fop) | (bytes << 8)));
                store_flag_slot(1, a);
                store_flag_slot(2, b);
                store_flag_slot(3, cnt);
            }
            _b.br(done);
            _b.bb = done;
            if (live_flags) {
                _env.flags = {};
                _env.reach_flags = {};
                _env.flags_dirty = false;
                _env.flags_settled = false;
            }
            return true;
        }
        if (_mode64 && bytes == 4) {
            set_reg(in.rm, 8, _b.select(is(::Op::Eq, cnt, _b.c(0)), gpr(in.rm), res), true);
        } else {
            put(p, bytes, res, in.rex);
        }
        if (live_flags) {
            flush_flags();
            Block *const nz = _b.block(), *const done = _b.block();
            _b.br(is(::Op::Ne, cnt, _b.c(0)), nz, done, RirBuilder::kLikely);
            _b.bb = nz;
            const FlagOp fop = right ? FlagOp::kShrd : FlagOp::kShld;
            store_flag_slot(0, _b.c(static_cast<uint32_t>(fop) | (bytes << 8)));
            store_flag_slot(1, a);
            store_flag_slot(2, b);
            store_flag_slot(3, cnt);
            _b.br(done);
            _b.bb = done;
            _env.flags = {};
            _env.reach_flags = {};
            _env.flags_dirty = false;
            _env.flags_settled = false;
        }
        return true;
    }
    case 0xA3: case 0xAB: case 0xB3: case 0xBB: case 0xBA: {
        // BT / BTS / BTR / BTC for register and memory operands
        if ((op == 0xBA && n.patched) || (bytes != 2 && bytes != 4 && bytes != 8)) return false;
        const uint32_t kind = op == 0xBA ? (in.reg & 7u) : ((op - 0xA3u) >> 3) + 4u;
        if (kind < 4 || kind > 7) return false;
        if (in.mod == 3 && kind == 4 && !live_flags) return true;
        const uint32_t bmask = bytes * 8u - 1u;
        Value bit = nullptr;
        Place p{};
        if (in.mod == 3) {
            p = {false, in.rm, kDs, nullptr, nullptr};
            bit = op == 0xBA ? _b.c(static_cast<uint32_t>(in.imm) & bmask) : _b.op(::Op::And, reg(in.reg, bytes, in.rex), _b.c(bmask));
        } else if (op == 0xBA) {
            bit = _b.c(static_cast<uint32_t>(in.imm) & bmask);
            const Value ca = cached_addr(in, bytes, kind > 4);
            p = ca ? Place{true, 0, in.seg, nullptr, ca} : place(in, kind > 4 ? bytes : 0u);
        } else {
            Value off = offset(in);
            const Value raw_idx = reg(in.reg, bytes, in.rex);
            const Value byte_off = _b.op(::Op::And, _b.op(::Op::ShrA, _b.sext(raw_idx, bytes), _b.c(3)),
                                         _b.word(static_cast<intptr_t>(~static_cast<uintptr_t>(bytes - 1u))));
            off = _b.zext(_b.op(::Op::Add, off, byte_off), in.address);
            bit = _b.op(::Op::And, raw_idx, _b.c(bmask));
            const Value addr = (kind > 4 && !(_shape.direct & 3u)) ? access(in.seg, off, bytes, true, retry()) : nullptr;
            p = {true, 0, in.seg, off, addr};
        }
        const Value a = get(p, bytes, in.rex);
        if (kind > 4) {
            const Value mask = _b.op(::Op::Shl, _b.c(1), bit);
            const Value res = kind == 5 ? _b.zext(_b.op(::Op::Or, a, mask), bytes)
                            : kind == 6 ? _b.op(::Op::And, a, _b.zext(_b.op(::Op::Not, mask), bytes))
                                        : _b.zext(_b.op(::Op::Xor, a, mask), bytes);
            put(p, bytes, res, in.rex);
        }
        if (live_flags) {
            const Value cf = _b.op(::Op::And, _b.op(::Op::ShrL, a, bit), _b.c(1));
            if (!(live_flags & ~kCf)) {
                set_flags({FlagOp::kProduct, static_cast<uint8_t>(bytes), cf, nullptr, nullptr, nullptr});
            } else {
                settle_rflags();
                const size_t rf_off = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
                keep(4, rf_off, _b.op(::Op::Or, _b.op(::Op::And, kept(4, rf_off), _b.c(~1u)), cf));
                set_flags({});
            }
        }
        return true;
    }
    case 0x0D: case 0x18: case 0x19: case 0x1A: case 0x1B: case 0x1C: case 0x1D: case 0x1E: case 0x1F:
        return true;
    case 0xAE:
        return in.mod == 3;
    case 0xB0: case 0xB1: { // CMPXCHG
        const Place p = place(in, bytes);
        const Value dst = get(p, bytes, in.rex), acc = reg(kAx, bytes, in.rex), old_ax = gpr(kAx);
        Flags flags{};
        arithmetic(7, acc, dst, bytes, flags);
        const Value eq = is(::Op::Eq, acc, dst), src = reg(in.reg, bytes, in.rex);
        if (p.memory) {
            Block *const hit = _b.block(), *const done = _b.block();
            _b.br(eq, hit, done, RirBuilder::kLikely);
            _b.bb = hit;
            put(p, bytes, src, in.rex);
            _b.br(done);
            _b.bb = done;
        } else {
            put(p, bytes, _b.select(eq, src, dst), in.rex);
        }
        const Value cur_ax = gpr(kAx);
        Value ax_miss = dst;
        if (bytes < 4) {
            const uint64_t keep_m = ~((1ull << (bytes * 8u)) - 1u);
            ax_miss = _b.op(::Op::Or, _b.op(::Op::And, old_ax, _mode64 ? _b.c64(keep_m) : _b.c(static_cast<uint32_t>(keep_m))), dst);
        } else if (bytes == 4 && _mode64) {
            ax_miss = _b.zext(dst, 4);
        }
        set_reg(kAx, gpr_bytes(), _b.select(eq, cur_ax, ax_miss), true);
        if (live_flags) set_flags(flags);
        return true;
    }
    case 0xC0: case 0xC1: { // XADD
        const Place p = place(in, bytes);
        const Value dst = get(p, bytes, in.rex), src = reg(in.reg, bytes, in.rex);
        Flags flags{};
        const Value sum = arithmetic(0, dst, src, bytes, flags);
        if (p.memory) {
            put(p, bytes, sum, in.rex);
            set_reg(in.reg, bytes, dst, in.rex);
        } else {
            set_reg(in.reg, bytes, dst, in.rex);
            put(p, bytes, sum, in.rex);
        }
        if (live_flags) set_flags(flags);
        return true;
    }
    case 0xAF: {
        const Value ca = cached_addr(in, bytes, false);
        const Value m = ca ? guest_load(bytes, ca) : get(place(in), bytes, in.rex);
        multiply_low(in, reg(in.reg, bytes, in.rex), m, live_flags);
        return true;
    }
    case 0xB6: case 0xB7: case 0xBE: case 0xBF: {
        const uint32_t from = op & 1u ? 2 : 1;
        const Value ca = cached_addr(in, from, false);
        const Value v = ca ? guest_load(from, ca) : get(place(in), from, in.rex);
        set_reg(in.reg, bytes, op & 8u ? _b.zext(_b.sext(v, from), bytes) : v, in.rex);
        return true;
    }
    case 0xB8: { // POPCNT (F3)
        if (in.rep != 0xF3 || (bytes != 2 && bytes != 4 && (bytes != 8 || !_b.wide))) return false;
        const Value v = get(place(in), bytes, in.rex);
        set_reg(in.reg, bytes, _b.op(::Op::Popcnt, v, bytes == 8 ? 64 : 32), in.rex);
        if (live_flags) {
            const Value zf = is(::Op::Eq, v, bytes == 8 ? _b.c64(0) : _b.c(0));
            const size_t rf_off = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
            const Value rf = _b.op(::Op::And, kept(4, rf_off), _b.c(~0x8D5u));
            keep(4, rf_off, _b.op(::Op::Or, rf, _b.op(::Op::Shl, zf, _b.c(6))));
            set_flags({});
        }
        return true;
    }
    case 0xBC: case 0xBD: {
        if (bytes != 2 && bytes != 4 && bytes != 8) return false;
        const uint32_t bits = bytes * 8u, op_bits = bytes == 8 ? 64u : 32u;
        const Value v = get(place(in), bytes, in.rex);
        const Value nz = is(::Op::Ne, v, bytes == 8 ? _b.c64(0) : _b.c(0));
        Value bit = nullptr;
        if (op == 0xBC) {
            bit = _b.op(::Op::Ctz, v, op_bits);
        } else if (in.rep == 0xF3) {
            const Value clz = _b.op(::Op::Clz, v, op_bits);
            bit = bytes == 2 ? _b.op(::Op::Sub, clz, _b.c(16)) : clz;
        } else {
            bit = _b.op(::Op::Sub, _b.c(op_bits - 1u), _b.op(::Op::Clz, v, op_bits));
        }
        const Value res = in.rep == 0xF3 ? _b.select(nz, _b.zext(bit, bytes), _b.c(bits)) : nullptr;
        if (in.rep == 0xF3) {
            set_reg(in.reg, bytes, res, in.rex);
        } else if (bytes == 2) {
            set_reg(in.reg, 2, _b.select(nz, _b.zext(bit, 2), reg(in.reg, 2, in.rex)), in.rex);
        } else {
            set_reg(in.reg, gpr_bytes(), _b.select(nz, _b.zext(bit, bytes), gpr(in.reg)), true);
        }
        if (live_flags) {
            settle_rflags();
            const size_t rf_off = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
            if (in.rep == 0xF3) {
                const Value cf = _b.flip(nz);
                const Value zf = is(::Op::Eq, res, _b.c(0));
                const Value rf = _b.op(::Op::And, kept(4, rf_off), _b.c(~static_cast<uint32_t>(hw::kEflagsCf | hw::kEflagsZf)));
                keep(4, rf_off, _b.op(::Op::Or, rf, _b.op(::Op::Or, cf, _b.op(::Op::Shl, zf, _b.c(6)))));
            } else {
                const Value rf = _b.op(::Op::And, kept(4, rf_off), _b.c(~static_cast<uint32_t>(hw::kEflagsZf)));
                keep(4, rf_off, _b.op(::Op::Or, rf, _b.op(::Op::Shl, _b.flip(nz), _b.c(6))));
            }
            set_flags({});
        }
        return true;
    }
    default: return (_shape.direct & 8u) && plain_sse(n);
    }
}

bool Lowering::supports_sse(const Insn& in) const {
    const uint32_t op = in.op & 0xFFu;
    const bool f2 = in.rep == 0xF2, f3 = in.rep == 0xF3, p66 = in.p66 && !f2 && !f3;
    if ((in.op & ~0xFFu) == kOp0F38) {
        if (!p66 || !_b.wide) return false;
        if (op == 0x00) return _has_v128 && _has_vperm; // PSHUFB (SSSE3)
        return op == 0x17 || op == 0x40; // PTEST, PMULLD (SSE4.1)
    }
    if ((in.op & ~0xFFu) != kOp0F) return false;
    if (f2 || f3) {
        if (op == 0x2C) return _b.wide || in.size != 8;
        return op == 0x10 || op == 0x11 || op == 0x2A || op == 0x51 || op == 0x58 || op == 0x59 || op == 0x5A || op == 0x5C || op == 0x5D || op == 0x5E || op == 0x5F ||
               (f3 && _b.wide && (op == 0x5B || op == 0x6F || op == 0x7E || op == 0x7F));
    }
    if (op == 0x2E || op == 0x2F) return true;
    if ((op == 0x57 || (p66 && op == 0xEF)) && in.mod == 3 && (in.reg & 15u) == (in.rm & 15u)) return true;
    if (!_b.wide) return false;
    if (op == 0x12 || op == 0x16) return in.mod != 3 || !p66; // MOVLPS/LPD/HPS/HPD (mem) / MOVHLPS/MOVLHPS (reg)
    if (op == 0x13 || op == 0x17) return in.mod != 3; // MOVLPS/LPD/HPS/HPD store
    if (op == 0x50) return in.mod == 3; // MOVMSKPS / MOVMSKPD
    if (op == 0x5B) return !p66; // CVTDQ2PS
    if (op == 0xC6) return true; // SHUFPS / SHUFPD
    if (op == 0x10 || op == 0x11 || op == 0x28 || op == 0x29 || (op >= 0x54 && op <= 0x57) ||
        op == 0x51 || op == 0x58 || op == 0x59 || op == 0x5C || op == 0x5D || op == 0x5E || op == 0x5F ||
        (p66 && (op == 0x6F || op == 0x7F))) return true;
    if (!p66) return false;
    switch (op) {
    case 0x60: case 0x61: case 0x62: case 0x68: case 0x69: case 0x6A: case 0x6C: case 0x6D: // PUNPCK*
    case 0x64: case 0x65: case 0x66: // PCMPGTB / W / D
    case 0x6E: case 0x7E: case 0xD6: // MOVD / MOVQ
    case 0x70: // PSHUFD
    case 0x74: case 0x75: case 0x76: // PCMPEQB / W / D
    case 0xD4: case 0xF8: case 0xF9: case 0xFA: case 0xFB: case 0xFC: case 0xFD: case 0xFE: // PADD / PSUB B/W/D/Q
    case 0xD5: // PMULLW
    case 0xDA: case 0xDE: // PMINUB / PMAXUB
    case 0xDB: case 0xDF: case 0xEB: case 0xEF: // PAND / PANDN / POR / PXOR
        return true;
    case 0xD7: return in.mod == 3; // PMOVMSKB
    case 0x72: return in.mod == 3 && ((in.reg & 7u) == 2 || (in.reg & 7u) == 4 || (in.reg & 7u) == 6); // PSRLD/PSRAD/PSLLD imm8
    case 0x73: {
        const uint32_t sub = in.reg & 7u, cnt = static_cast<uint32_t>(in.imm) & 0xFFu;
        return in.mod == 3 && (sub == 3 || sub == 7) && (_has_v128 || cnt == 4 || cnt == 8); // PSRLDQ / PSLLDQ
    }
    default: return false;
    }
}

bool Lowering::plain_sse(const JitInsn& n) {
    const Insn& in = n.in;
    if ((n.patched && in.imm_bytes) || !supports_sse(in)) return false;
    const uint32_t op = in.op & 0xFFu, r = in.reg & 15u, rm = in.rm & 15u;
    const bool mem = in.mod != 3, f2 = in.rep == 0xF2, f3 = in.rep == 0xF3;
    auto xmm_off = [](uint32_t idx) { return kXmm + (idx & 15u) * 16u; };
    auto xmm_ptr = [&](uint32_t idx, uint32_t bytes = 8) { return state_at(xmm_off(idx), bytes); };
    auto xmm_sd = [&](uint32_t idx) { return (_xmm_slots_mask >> (idx & 15u) & 1u) ? _xmm_slot[idx & 15u] : xmm_ptr(idx); };
    auto xmm_ss = [&](uint32_t idx) { return (_xmm_ss_mask >> (idx & 15u) & 1u) ? _xmm_slot[idx & 15u] : xmm_ptr(idx, 4); };
    auto xmm_v128 = [&](uint32_t idx) { return (_xmm_v128_mask >> (idx & 15u) & 1u) ? _xmm_slot[idx & 15u] : xmm_ptr(idx); };
    auto zero_q = [&](size_t off) {
        if (_b.wide) keep(8, off, _b.c64(0));
        else keep(4, off, _b.c(0)), keep(4, off + 4u, _b.c(0));
    };

    auto sse_mem = [&](uint32_t bytes, bool write) -> Value {
        if (write) invalidate_cw_mem();
        if (const Value ca = cached_addr(in, bytes, write)) return ca;
        return access(in.seg, offset(in), bytes, write, retry());
    };
    auto operand = [&]() -> Value { // 16 bytes in the order of the registers
        if (!mem) return xmm_v128(rm);
        const Value from = sse_mem(16, false);
        if (!abi::is_big_endian() && !_strict) return from;
        const Value copy = _b.slot(16, 16);
        for (uint32_t at = 0; at < 16; at += 8) _b.store(8, _b.at(copy, at), guest_load(8, _b.at(from, at)));
        return copy;
    };
    auto part = [&](Value x, uint32_t at, uint32_t bytes) { return _b.at(x, abi::is_big_endian() ? at ^ (8u - bytes) : at); };

    if ((in.op & ~0xFFu) == kOp0F38) {
        if (op == 0x00) { // PSHUFB (SSSE3)
            const Value dst = xmm_v128(r), src = operand();
            _b.vstore(IT_V8, dst, vperm(IT_V8, _b.vload(IT_V8, dst), _b.vload(IT_V8, src)));
            return true;
        }
        if (op == 0x17) { // PTEST (SSE4.1)
            Value zf = nullptr, cf = nullptr;
            if (_has_v128) {
                const Value a = _b.vload(IT_V64, xmm_v128(r));
                const Value b = _b.vload(IT_V64, operand());
                const Value ab = _b.vop(::Op::And, IT_V64, a, b);
                const Value nab = _b.vop(::Op::And, IT_V64, _b.vunary(::Op::Not, IT_V64, a), b);
                zf = is(::Op::Eq, _b.op(::Op::Or, vextract(ab, 0, 8), vextract(ab, 1, 8)), _b.c64(0));
                cf = is(::Op::Eq, _b.op(::Op::Or, vextract(nab, 0, 8), vextract(nab, 1, 8)), _b.c64(0));
            } else {
                const Value src = operand();
                const Value a0 = kept(8, xmm_off(r)), a1 = kept(8, xmm_off(r) + 8u);
                const Value b0 = _b.load(8, src), b1 = _b.load(8, _b.at(src, 8));
                zf = is(::Op::Eq, _b.op(::Op::Or, _b.op(::Op::And, a0, b0), _b.op(::Op::And, a1, b1)), _b.c64(0));
                cf = is(::Op::Eq, _b.op(::Op::Or, _b.op(::Op::And, _b.op(::Op::Not, a0), b0), _b.op(::Op::And, _b.op(::Op::Not, a1), b1)), _b.c64(0));
            }
            const size_t rf_off = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
            const Value fl = _b.op(::Op::Or, cf, _b.op(::Op::Shl, zf, _b.c(6)));
            keep(4, rf_off, _b.op(::Op::Or, _b.op(::Op::And, kept(4, rf_off), _b.c(~0x8D5u)), fl));
            set_flags({});
            return true;
        }
        if (op == 0x40) { // PMULLD (SSE4.1)
            const Value src = operand();
            if (_has_v128) {
                const Value dst = xmm_v128(r);
                _b.vstore(IT_V32, dst, _b.vop(::Op::Mul, IT_V32, _b.vload(IT_V32, dst), _b.vload(IT_V32, src)));
                return true;
            }
            const Value dst = xmm_ptr(r);
            for (uint32_t lane = 0; lane < 4; ++lane) {
                const uint32_t off = lane * 4u;
                _b.store(4, part(dst, off, 4), _b.zext(_b.op(::Op::Mul, _b.load(4, part(dst, off, 4)), _b.load(4, part(src, off, 4))), 4));
            }
            return true;
        }
        return false;
    }

    if ((f2 || f3) && op != 0x5B && op != 0x6F && op != 0x7E && op != 0x7F) {
        const uint32_t fb = f2 ? 8u : 4u;
        const u8 fty = f2 ? IT_F64 : IT_F32;
        auto dst_fp = [&](uint32_t idx) { return f2 ? xmm_sd(idx) : xmm_ss(idx); };
        auto load_fp = [&] {
            if (!mem) return _b.fload(fb, dst_fp(rm));
            if (const Value ca = cached_addr(in, fb, false)) return guest_fload(fb, ca);
            return f2 ? load_f64(in.seg, offset(in)) : guest_fload(4, access(in.seg, offset(in), 4, false, retry()));
        };
        if (op == 0x10) { // MOVSD / MOVSS load
            const Value v = load_fp();
            _b.fstore(fb, dst_fp(r), v);
            if (mem) {
                if (f3) keep(4, xmm_off(r) + 4u, _b.c(0));
                zero_q(xmm_off(r) + 8u);
            }
            return true;
        }
        if (op == 0x11) { // MOVSD / MOVSS store
            const Value v = _b.fload(fb, dst_fp(r));
            if (mem) {
                invalidate_cw_mem();
                if (const Value ca = cached_addr(in, fb, true)) guest_fstore(fb, ca, v);
                else if (f2) store_f64(in.seg, offset(in), v);
                else guest_fstore(4, access(in.seg, offset(in), 4, true, retry()), v);
            } else {
                _b.fstore(fb, dst_fp(rm), v);
            }
            return true;
        }
        if (op == 0x2A) { // CVTSI2SD / CVTSI2SS
            const uint32_t bytes = in.size == 8 ? 8u : 4u;
            const Value ca = cached_addr(in, bytes, false);
            const Value iv = ca ? guest_load(bytes, ca) : get(place(in), bytes, in.rex);
            _b.fstore(fb, dst_fp(r), _b.itof(bytes == 8 ? iv : _b.sext(iv, 4), fty));
            return true;
        }
        if (op == 0x2C) { // CVTTSD2SI / CVTTSS2SI
            const uint32_t bytes = in.size == 8 ? 8u : 4u;
            const Value v = load_fp();
            const Value lo = f2 ? _b.f64(bytes == 8 ? static_cast<int64_t>(0xC3E0000000000000ull) : static_cast<int64_t>(0xC1E0000000000000ull))
                                : _b.f32(bytes == 8 ? static_cast<int32_t>(0xDF000000u) : static_cast<int32_t>(0xCF000000u));
            const Value hi = f2 ? _b.f64(bytes == 8 ? static_cast<int64_t>(0x43E0000000000000ull) : static_cast<int64_t>(0x41E0000000000000ull))
                                : _b.f32(bytes == 8 ? static_cast<int32_t>(0x5F000000u) : static_cast<int32_t>(0x4F000000u));
            const Value ok = _b.op(::Op::And, _b.fcmp(::Op::FLe, lo, v), _b.fcmp(::Op::FLt, v, hi));
            const Value indef = bytes == 8 ? _b.c64(0x8000000000000000ull) : _b.c(0x80000000u);
            set_reg(in.reg, bytes, _b.select(ok, _b.ftoi(v, bytes), indef), in.rex);
            return true;
        }
        if (op == 0x5A) { // CVTSD2SS (F2) / CVTSS2SD (F3)
            const Value v = _b.fconv(f2 ? IT_F32 : IT_F64, load_fp());
            if (!kHostNans) unless_nan(number(v));
            _b.fstore(f2 ? 4u : 8u, f2 ? xmm_ss(r) : xmm_sd(r), v);
            return true;
        }
        const Value b = load_fp();
        Value res = nullptr;
        if (op == 0x51) {
            res = _b.funary(::Op::FSqrt, b, fty);
        } else {
            const Value a = _b.fload(fb, dst_fp(r));
            const ::Op fo = op == 0x58 ? ::Op::FAdd : op == 0x59 ? ::Op::FMul : op == 0x5C ? ::Op::FSub :
                            op == 0x5D ? ::Op::FMin : op == 0x5E ? ::Op::FDiv : ::Op::FMax;
            res = _b.fop(fo, a, b, fty);
        }
        if (!kHostNans && op != 0x5D && op != 0x5F) unless_nan(number(res));
        _b.fstore(fb, dst_fp(r), res);
        return true;
    }
    if (op == 0x2E || op == 0x2F) { // UCOMISD/SS / COMISD/SS
        const bool is_sd = in.p66;
        const Value a = _b.fload(is_sd ? 8u : 4u, is_sd ? xmm_sd(r) : xmm_ss(r));
        Value b = nullptr;
        if (!mem) b = _b.fload(is_sd ? 8u : 4u, is_sd ? xmm_sd(rm) : xmm_ss(rm));
        else if (const Value ca = cached_addr(in, is_sd ? 8u : 4u, false)) b = guest_fload(is_sd ? 8u : 4u, ca);
        else b = is_sd ? load_f64(in.seg, offset(in)) : guest_fload(4, access(in.seg, offset(in), 4, false, retry()));
        const Value lt = _b.fcmp(::Op::FLt, a, b);
        const Value eq = _b.fcmp(::Op::FEq, a, b);
        const Value gt = _b.fcmp(::Op::FLt, b, a);
        const Value un = _b.op(::Op::Xor, _b.op(::Op::Or, _b.op(::Op::Or, lt, eq), gt), _b.c(1));
        const Value cf = _b.op(::Op::Or, lt, un);
        const Value zf = _b.op(::Op::Or, eq, un);
        const Value fl = _b.op(::Op::Or, _b.op(::Op::Or, cf, _b.op(::Op::Shl, zf, _b.c(6))), _b.op(::Op::Shl, un, _b.c(2)));
        const size_t rf_off = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
        keep(4, rf_off, _b.op(::Op::Or, _b.op(::Op::And, kept(4, rf_off), _b.c(~0x8D5u)), fl));
        set_flags({});
        return true;
    }
    if ((op == 0x57 || op == 0xEF) && !mem && r == rm) { // XORPS/PD / PXOR self-zero
        if (_xmm_v128_mask >> r & 1u) _b.vstore(IT_V32, _xmm_slot[r], vsplat(IT_V32, _b.c(0)));
        else if (_xmm_slots_mask >> r & 1u) _b.fstore(8, _xmm_slot[r], _b.f64(0)), zero_q(xmm_off(r) + 8u);
        else if (_xmm_ss_mask >> r & 1u) _b.fstore(4, _xmm_slot[r], _b.f32(0)), keep(4, xmm_off(r) + 4u, _b.c(0)), zero_q(xmm_off(r) + 8u);
        else zero_q(xmm_off(r)), zero_q(xmm_off(r) + 8u);
        return true;
    }
    if (op == 0x12 || op == 0x13 || op == 0x16 || op == 0x17) { // MOVLPS / MOVLPD / MOVHLPS / MOVHPS / MOVHPD / MOVLHPS
        if (op == 0x13 || op == 0x17) {
            const uint32_t lane = op == 0x17 ? 1u : 0u;
            const Value val = _has_v128 ? vextract(_b.vload(IT_V64, xmm_v128(r)), lane, 8) : kept(8, xmm_off(r) + lane * 8u);
            guest_store(8, sse_mem(8, true), val);
            return true;
        }
        const uint32_t lane = op == 0x16 ? 1u : 0u;
        if (mem) {
            const Value v = guest_load(8, sse_mem(8, false));
            if (_has_v128) _b.vstore(IT_V64, xmm_v128(r), _b.vinsert_lane(IT_V64, _b.vload(IT_V64, xmm_v128(r)), v, lane, 8));
            else keep(8, xmm_off(r) + lane * 8u, v);
        } else if (op == 0x12) { // MOVHLPS: dst.lo = src.hi, dst.hi unchanged
            if (_has_v128) _b.vstore(IT_V64, xmm_v128(r), vzip(IT_V64, _b.vload(IT_V64, xmm_v128(rm)), _b.vload(IT_V64, xmm_v128(r)), 1));
            else keep(8, xmm_off(r), kept(8, xmm_off(rm) + 8u));
        } else { // MOVLHPS: dst.hi = src.lo, dst.lo unchanged
            if (_has_v128) _b.vstore(IT_V64, xmm_v128(r), vzip(IT_V64, _b.vload(IT_V64, xmm_v128(r)), _b.vload(IT_V64, xmm_v128(rm)), 0));
            else keep(8, xmm_off(r) + 8u, kept(8, xmm_off(rm)));
        }
        return true;
    }
    if (op == 0x50) { // MOVMSKPS / MOVMSKPD
        if (_has_v128) {
            const u8 vty = in.p66 ? IT_VF64 : IT_VF32;
            set_reg(in.reg, 4, vmask(_b.vload(vty, xmm_v128(rm))), in.rex);
            return true;
        }
        const Value lo = kept(8, xmm_off(rm)), hi = kept(8, xmm_off(rm) + 8u);
        Value m = nullptr;
        if (in.p66) {
            m = _b.op(::Op::Or, _b.op(::Op::ShrL, lo, _b.c(63)), _b.op(::Op::Shl, _b.op(::Op::ShrL, hi, _b.c(63)), _b.c(1)));
        } else {
            const Value b0 = _b.op(::Op::And, _b.op(::Op::ShrL, lo, _b.c(31)), _b.c(1));
            const Value b1 = _b.op(::Op::Shl, _b.op(::Op::ShrL, lo, _b.c(63)), _b.c(1));
            const Value b2 = _b.op(::Op::Shl, _b.op(::Op::And, _b.op(::Op::ShrL, hi, _b.c(31)), _b.c(1)), _b.c(2));
            const Value b3 = _b.op(::Op::Shl, _b.op(::Op::ShrL, hi, _b.c(63)), _b.c(3));
            m = _b.op(::Op::Or, _b.op(::Op::Or, b0, b1), _b.op(::Op::Or, b2, b3));
        }
        set_reg(in.reg, 4, m, in.rex);
        return true;
    }
    if (op == 0x5B) { // CVTDQ2PS (0F 5B) / CVTTPS2DQ (F3 0F 5B)
        const Value src = operand();
        if (_has_v128) {
            const Value dst = xmm_v128(r);
            if (f3) _b.vstore(IT_V32, dst, vftoi(IT_V32, _b.vload(IT_VF32, src)));
            else _b.vstore(IT_VF32, dst, vitof(IT_VF32, _b.vload(IT_V32, src)));
            return true;
        }
        const Value dst = xmm_ptr(r);
        if (f3) {
            const Value lo = _b.f32(static_cast<int32_t>(0xCF000000u)), hi = _b.f32(static_cast<int32_t>(0x4F000000u));
            for (uint32_t lane = 0; lane < 4; ++lane) {
                const uint32_t off = lane * 4u;
                const Value v = _b.fload(4, part(src, off, 4));
                const Value ok = _b.op(::Op::And, _b.fcmp(::Op::FLe, lo, v), _b.fcmp(::Op::FLt, v, hi));
                _b.store(4, part(dst, off, 4), _b.select(ok, _b.ftoi(v, 4), _b.c(0x80000000u)));
            }
        } else {
            for (uint32_t lane = 0; lane < 4; ++lane) {
                const uint32_t off = lane * 4u;
                _b.fstore(4, part(dst, off, 4), _b.itof(_b.sext(_b.load(4, part(src, off, 4)), 4), IT_F32));
            }
        }
        return true;
    }
    if (op == 0x51 || op == 0x58 || op == 0x59 || op == 0x5C || op == 0x5D || op == 0x5E || op == 0x5F) { // SQRT/ADD/MUL/SUB/MIN/DIV/MAX PS/PD
        const bool pd = in.p66;
        const Value src = operand();
        const Value dst = _has_v128 ? xmm_v128(r) : xmm_ptr(r);
        const ::Op fo = op == 0x58 ? ::Op::FAdd : op == 0x59 ? ::Op::FMul : op == 0x5C ? ::Op::FSub :
                        op == 0x5D ? ::Op::FMin : op == 0x5E ? ::Op::FDiv : ::Op::FMax;
        if (_has_v128) {
            const u8 vty = pd ? IT_VF64 : IT_VF32;
            const Value bv = _b.vload(vty, src);
            const Value rv = op == 0x51 ? _b.vunary(::Op::FSqrt, vty, bv) : _b.vop(fo, vty, _b.vload(vty, dst), bv);
            _b.vstore(vty, dst, rv);
            return true;
        }
        const uint32_t fb = pd ? 8u : 4u, lanes = pd ? 2u : 4u;
        const u8 fty = pd ? IT_F64 : IT_F32;
        Value res[4], numbers = nullptr;
        for (uint32_t lane = 0; lane < lanes; ++lane) {
            const uint32_t off = lane * fb;
            const Value sp = part(src, off, fb), dp = part(dst, off, fb);
            const Value bv = _b.fload(fb, sp);
            res[lane] = op == 0x51 ? _b.funary(::Op::FSqrt, bv, fty) : _b.fop(fo, _b.fload(fb, dp), bv, fty);
            const Value ok = number(res[lane]);
            numbers = numbers ? _b.op(::Op::And, numbers, ok) : ok;
        }
        if (!kHostNans && op != 0x5D && op != 0x5F) unless_nan(numbers);
        for (uint32_t lane = 0; lane < lanes; ++lane) _b.fstore(fb, part(dst, lane * fb, fb), res[lane]);
        return true;
    }
    if (op == 0x64 || op == 0x65 || op == 0x66) { // PCMPGTB / W / D
        const Value src = operand();
        if (_has_v128) {
            const u8 vty = op == 0x64 ? IT_V8 : op == 0x65 ? IT_V16 : IT_V32;
            const Value dst = xmm_v128(r);
            _b.vstore(vty, dst, _b.vop(::Op::LtS, vty, _b.vload(vty, src), _b.vload(vty, dst)));
            return true;
        }
        const uint32_t lb = op == 0x64 ? 1u : op == 0x65 ? 2u : 4u, lanes = 16u / lb;
        const Value dst = xmm_ptr(r);
        for (uint32_t lane = 0; lane < lanes; ++lane) {
            const uint32_t off = lane * lb;
            const Value a = _b.sext(_b.load(lb, part(dst, off, lb)), lb);
            const Value b = _b.sext(_b.load(lb, part(src, off, lb)), lb);
            _b.store(lb, part(dst, off, lb), _b.select(is(::Op::LtS, b, a), _b.c(~0u), _b.c(0)));
        }
        return true;
    }
    if (op == 0x74 || op == 0x75 || op == 0x76) { // PCMPEQB / W / D
        if (!mem && r == rm) {
            if (_has_v128) {
                _b.vstore(IT_V32, xmm_v128(r), vsplat(IT_V32, _b.c(~0u)));
            } else {
                keep(8, xmm_off(r), _b.c64(~0ull));
                keep(8, xmm_off(r) + 8u, _b.c64(~0ull));
            }
            return true;
        }
        const Value src = operand();
        if (_has_v128) {
            const u8 vty = op == 0x74 ? IT_V8 : op == 0x75 ? IT_V16 : IT_V32;
            const Value dst = xmm_v128(r);
            _b.vstore(vty, dst, _b.vop(::Op::Eq, vty, _b.vload(vty, dst), _b.vload(vty, src)));
            return true;
        }
        const uint32_t shift = op == 0x74 ? 7u : op == 0x75 ? 15u : 31u;
        const uint64_t mask = op == 0x74 ? 0x7F7F7F7F7F7F7F7Full : op == 0x75 ? 0x7FFF7FFF7FFF7FFFull : 0x7FFFFFFF7FFFFFFFull;
        const Value vm = _b.c64(mask), vhi = _b.c64(~mask);
        auto cmp = [&](Value a, Value b) {
            const Value x = _b.op(::Op::Xor, a, b);
            const Value nz = _b.op(::Op::And, _b.op(::Op::Or, _b.op(::Op::Add, _b.op(::Op::And, x, vm), vm), x), vhi);
            const Value eq = _b.op(::Op::Xor, nz, vhi);
            return _b.op(::Op::Or, _b.op(::Op::Sub, eq, _b.op(::Op::ShrL, eq, _b.c(shift))), eq);
        };
        const Value slo = _b.load(8, src), shi = _b.load(8, _b.at(src, 8));
        keep(8, xmm_off(r), cmp(kept(8, xmm_off(r)), slo));
        keep(8, xmm_off(r) + 8u, cmp(kept(8, xmm_off(r) + 8u), shi));
        return true;
    }
    if (op == 0xD5) { // PMULLW
        const Value src = operand();
        if (_has_v128) {
            const Value dst = xmm_v128(r);
            _b.vstore(IT_V16, dst, _b.vop(::Op::Mul, IT_V16, _b.vload(IT_V16, dst), _b.vload(IT_V16, src)));
            return true;
        }
        const Value dst = xmm_ptr(r);
        for (uint32_t lane = 0; lane < 8; ++lane) {
            const uint32_t off = lane * 2u;
            _b.store(2, part(dst, off, 2), _b.zext(_b.op(::Op::Mul, _b.load(2, part(dst, off, 2)), _b.load(2, part(src, off, 2))), 2));
        }
        return true;
    }
    if (op == 0xD7) { // PMOVMSKB
        if (_has_v128) {
            set_reg(in.reg, 4, vmask(_b.vload(IT_V8, xmm_v128(rm))), in.rex);
            return true;
        }
        auto gather = [&](Value q) {
            const Value s = _b.op(::Op::And, q, _b.c64(0x8080808080808080ull));
            return _b.op(::Op::ShrL, _b.op(::Op::Mul, s, _b.c64(0x0002040810204081ull)), _b.c(56));
        };
        const Value lo = gather(kept(8, xmm_off(rm))), hi = gather(kept(8, xmm_off(rm) + 8u));
        set_reg(in.reg, 4, _b.op(::Op::Or, lo, _b.op(::Op::Shl, hi, _b.c(8))), in.rex);
        return true;
    }
    if (op == 0xC6) { // SHUFPS / SHUFPD
        const uint8_t imm = static_cast<uint8_t>(in.imm & 0xFFu);
        const Value src = operand();
        if (_has_v128) {
            const Value dst = xmm_v128(r);
            if (in.p66) {
                const Value a = _b.vload(IT_V64, dst), b = _b.vload(IT_V64, src);
                const uint32_t sel = imm & 3u;
                const Value res = sel == 0 ? vzip(IT_V64, a, b, 0)
                                : sel == 3 ? vzip(IT_V64, a, b, 1)
                                : sel == 1 ? vzip(IT_V64, vswap(IT_V64, a), b, 0)
                                           : vzip(IT_V64, a, vswap(IT_V64, b), 0);
                _b.vstore(IT_V64, dst, res);
            } else if (!mem && r == rm) {
                _b.vstore(IT_V32, dst, _b.vshuffle(_b.vload(IT_V32, dst), imm));
            } else if (imm == 0x88 || imm == 0xDD) {
                _b.vstore(IT_V32, dst, vzip(IT_V32, _b.vload(IT_V32, dst), _b.vload(IT_V32, src), imm == 0x88 ? 2 : 3));
            } else if (imm == 0x44 || imm == 0xEE) {
                _b.vstore(IT_V64, dst, vzip(IT_V64, _b.vload(IT_V64, dst), _b.vload(IT_V64, src), imm == 0x44 ? 0 : 1));
            } else {
                const uint8_t sa = static_cast<uint8_t>((imm & 3u) | (((imm >> 2) & 3u) << 4));
                const uint8_t sb = static_cast<uint8_t>(((imm >> 4) & 3u) | (((imm >> 6) & 3u) << 4));
                const Value a = _b.vshuffle(_b.vload(IT_V32, dst), sa);
                const Value b = _b.vshuffle(_b.vload(IT_V32, src), sb);
                _b.vstore(IT_V32, dst, vzip(IT_V32, a, b, 2));
            }
            return true;
        }
        const Value alo = kept(8, xmm_off(r)), ahi = kept(8, xmm_off(r) + 8u);
        const Value blo = _b.load(8, src), bhi = _b.load(8, _b.at(src, 8));
        if (in.p66) {
            keep(8, xmm_off(r), (imm & 1u) ? ahi : alo);
            keep(8, xmm_off(r) + 8u, (imm & 2u) ? bhi : blo);
        } else {
            const Value aw[4] = {_b.zext(alo, 4), _b.op(::Op::ShrL, alo, _b.c(32)), _b.zext(ahi, 4), _b.op(::Op::ShrL, ahi, _b.c(32))};
            const Value bw[4] = {_b.zext(blo, 4), _b.op(::Op::ShrL, blo, _b.c(32)), _b.zext(bhi, 4), _b.op(::Op::ShrL, bhi, _b.c(32))};
            keep(8, xmm_off(r), _b.op(::Op::Or, aw[imm & 3u], _b.op(::Op::Shl, aw[(imm >> 2) & 3u], _b.c(32))));
            keep(8, xmm_off(r) + 8u, _b.op(::Op::Or, bw[(imm >> 4) & 3u], _b.op(::Op::Shl, bw[(imm >> 6) & 3u], _b.c(32))));
        }
        return true;
    }
    if (op == 0x70) { // PSHUFD
        const Value src = operand();
        const uint8_t imm = static_cast<uint8_t>(in.imm & 0xFFu);
        if (_has_v128) {
            _b.vstore(IT_V32, xmm_v128(r), _b.vshuffle(_b.vload(IT_V32, src), imm));
            return true;
        }
        const Value slo = _b.load(8, src), shi = _b.load(8, _b.at(src, 8));
        const Value w[4] = {_b.zext(slo, 4), _b.op(::Op::ShrL, slo, _b.c(32)), _b.zext(shi, 4), _b.op(::Op::ShrL, shi, _b.c(32))};
        keep(8, xmm_off(r), _b.op(::Op::Or, w[imm & 3u], _b.op(::Op::Shl, w[(imm >> 2) & 3u], _b.c(32))));
        keep(8, xmm_off(r) + 8u, _b.op(::Op::Or, w[(imm >> 4) & 3u], _b.op(::Op::Shl, w[(imm >> 6) & 3u], _b.c(32))));
        return true;
    }
    if (op == 0x6E || op == 0x7E || op == 0xD6) { // MOVD / MOVQ
        if (f3 && op == 0x7E) { // MOVQ xmm, xmm/m64
            const Value v = mem ? guest_load(8, sse_mem(8, false)) : kept(8, xmm_off(rm));
            keep(8, xmm_off(r), v);
            keep(8, xmm_off(r) + 8u, _b.c64(0));
            return true;
        }
        if (op == 0xD6) { // MOVQ xmm/m64, xmm
            const Value v = kept(8, xmm_off(r));
            if (mem) guest_store(8, sse_mem(8, true), v);
            else keep(8, xmm_off(rm), v), keep(8, xmm_off(rm) + 8u, _b.c64(0));
            return true;
        }
        const uint32_t bytes = in.size == 8 ? 8u : 4u;
        if (op == 0x6E) {
            const Value ca = cached_addr(in, bytes, false);
            const Value v = ca ? guest_load(bytes, ca) : get(place(in), bytes, in.rex);
            keep(8, xmm_off(r), bytes == 8 ? v : _b.zext(v, 4));
            keep(8, xmm_off(r) + 8u, _b.c64(0));
        } else {
            if (const Value ca = cached_addr(in, bytes, true)) invalidate_cw_mem(), guest_store(bytes, ca, kept(bytes, xmm_off(r)));
            else put(place(in), bytes, kept(bytes, xmm_off(r)), in.rex);
        }
        return true;
    }
    if (op == 0xDB || op == 0xDF || op == 0xEB || op == 0xEF || (op >= 0x54 && op <= 0x57)) { // PAND / PANDN / POR / PXOR / AND / ANDN / OR / XOR PS/PD
        const Value src = operand();
        if (_has_v128) {
            const Value dst = xmm_v128(r);
            const Value av = _b.vload(IT_V32, dst), bv = _b.vload(IT_V32, src);
            if (op == 0xDF || op == 0x55) {
                _b.vstore(IT_V32, dst, _b.vop(::Op::And, IT_V32, _b.vunary(::Op::Not, IT_V32, av), bv));
            } else {
                const ::Op vo = (op == 0xDB || op == 0x54) ? ::Op::And : (op == 0xEB || op == 0x56) ? ::Op::Or : ::Op::Xor;
                _b.vstore(IT_V32, dst, _b.vop(vo, IT_V32, av, bv));
            }
            return true;
        }
        const Value slo = _b.load(8, src), shi = _b.load(8, _b.at(src, 8));
        const Value alo = kept(8, xmm_off(r)), ahi = kept(8, xmm_off(r) + 8u);
        auto comb = [&](Value a, Value b) {
            if (op == 0xDF || op == 0x55) return _b.op(::Op::And, _b.op(::Op::Not, a), b);
            return _b.op((op == 0xDB || op == 0x54) ? ::Op::And : (op == 0xEB || op == 0x56) ? ::Op::Or : ::Op::Xor, a, b);
        };
        keep(8, xmm_off(r), comb(alo, slo));
        keep(8, xmm_off(r) + 8u, comb(ahi, shi));
        return true;
    }
    if (op == 0xD4 || op == 0xFB || (op >= 0xF8 && op <= 0xFE)) { // PADD / PSUB B/W/D/Q
        const Value src = operand();
        const bool is_add = op == 0xD4 || op >= 0xFC;
        if (_has_v128) {
            const u8 vty = (op == 0xFC || op == 0xF8) ? IT_V8 : (op == 0xFD || op == 0xF9) ? IT_V16 : (op == 0xFE || op == 0xFA) ? IT_V32 : IT_V64;
            const Value dst = xmm_v128(r);
            _b.vstore(vty, dst, _b.vop(is_add ? ::Op::Add : ::Op::Sub, vty, _b.vload(vty, dst), _b.vload(vty, src)));
            return true;
        }
        const Value slo = _b.load(8, src), shi = _b.load(8, _b.at(src, 8));
        const Value alo = kept(8, xmm_off(r)), ahi = kept(8, xmm_off(r) + 8u);
        if (op == 0xD4 || op == 0xFB) {
            const ::Op ao = is_add ? ::Op::Add : ::Op::Sub;
            keep(8, xmm_off(r), _b.op(ao, alo, slo));
            keep(8, xmm_off(r) + 8u, _b.op(ao, ahi, shi));
        } else if (op == 0xFA || op == 0xFE) {
            const ::Op ao = is_add ? ::Op::Add : ::Op::Sub;
            auto pair32 = [&](Value a, Value b) {
                const Value lo = _b.zext(_b.op(ao, a, b), 4);
                const Value hi = _b.op(::Op::Shl, _b.op(ao, _b.op(::Op::ShrL, a, _b.c(32)), _b.op(::Op::ShrL, b, _b.c(32))), _b.c(32));
                return _b.op(::Op::Or, lo, hi);
            };
            keep(8, xmm_off(r), pair32(alo, slo));
            keep(8, xmm_off(r) + 8u, pair32(ahi, shi));
        } else {
            const uint64_t mask = (op == 0xFC || op == 0xF8) ? 0x7F7F7F7F7F7F7F7Full : 0x7FFF7FFF7FFF7FFFull;
            const Value vm = _b.c64(mask), vhi = _b.c64(~mask);
            auto lane = [&](Value a, Value b) {
                if (is_add) return _b.op(::Op::Xor, _b.op(::Op::Add, _b.op(::Op::And, a, vm), _b.op(::Op::And, b, vm)), _b.op(::Op::And, _b.op(::Op::Xor, a, b), vhi));
                return _b.op(::Op::Xor, _b.op(::Op::Sub, _b.op(::Op::Or, a, vhi), _b.op(::Op::And, b, vm)), _b.op(::Op::And, _b.op(::Op::Xor, a, _b.op(::Op::Not, b)), vhi));
            };
            keep(8, xmm_off(r), lane(alo, slo));
            keep(8, xmm_off(r) + 8u, lane(ahi, shi));
        }
        return true;
    }
    if (op == 0xDA || op == 0xDE) { // PMINUB / PMAXUB
        const Value src = operand();
        if (_has_v128) {
            const Value dst = xmm_v128(r);
            _b.vstore(IT_V8, dst, _b.vop(op == 0xDA ? ::Op::UMin : ::Op::UMax, IT_V8, _b.vload(IT_V8, dst), _b.vload(IT_V8, src)));
            return true;
        }
        const Value vm = _b.c64(0x7F7F7F7F7F7F7F7Full), vhi = _b.c64(0x8080808080808080ull);
        auto minmax = [&](Value a, Value b) {
            const Value d = _b.op(::Op::Sub, _b.op(::Op::Or, a, vhi), _b.op(::Op::And, b, vm));
            const Value lt = _b.op(::Op::And, _b.op(::Op::Or, _b.op(::Op::And, _b.op(::Op::Not, a), b), _b.op(::Op::And, _b.op(::Op::Not, _b.op(::Op::Xor, a, b)), _b.op(::Op::Not, d))), vhi);
            const Value mask = _b.op(::Op::Or, _b.op(::Op::Sub, lt, _b.op(::Op::ShrL, lt, _b.c(7))), lt);
            return _b.op(::Op::Xor, op == 0xDA ? b : a, _b.op(::Op::And, _b.op(::Op::Xor, a, b), mask));
        };
        const Value slo = _b.load(8, src), shi = _b.load(8, _b.at(src, 8));
        keep(8, xmm_off(r), minmax(kept(8, xmm_off(r)), slo));
        keep(8, xmm_off(r) + 8u, minmax(kept(8, xmm_off(r) + 8u), shi));
        return true;
    }
    if (op == 0x60 || op == 0x68 || op == 0x61 || op == 0x69 || op == 0x62 || op == 0x6A || op == 0x6C || op == 0x6D) { // PUNPCK*
        const bool hi = op == 0x68 || op == 0x69 || op == 0x6A || op == 0x6D;
        const Value src = operand();
        if (_has_v128) {
            const u8 vty = (op == 0x60 || op == 0x68) ? IT_V8 : (op == 0x61 || op == 0x69) ? IT_V16 : (op == 0x62 || op == 0x6A) ? IT_V32 : IT_V64;
            const Value dst = xmm_v128(r);
            _b.vstore(vty, dst, vzip(vty, _b.vload(vty, dst), _b.vload(vty, src), hi ? 1 : 0));
            return true;
        }
        const uint32_t half = hi ? 8u : 0u;
        const Value a = kept(8, xmm_off(r) + half), b = _b.load(8, _b.at(src, half));
        if (op == 0x6C || op == 0x6D) {
            keep(8, xmm_off(r), a);
            keep(8, xmm_off(r) + 8u, b);
            return true;
        }
        const Value alo = _b.zext(a, 4), blo = _b.zext(b, 4);
        const Value ahi = _b.op(::Op::ShrL, a, _b.c(32)), bhi = _b.op(::Op::ShrL, b, _b.c(32));
        if ((op & 3u) == 0) { // PUNPCKLBW / HBW
            auto spread8 = [&](Value v) {
                v = _b.op(::Op::And, _b.op(::Op::Or, v, _b.op(::Op::Shl, v, _b.c(16))), _b.c64(0x0000FFFF0000FFFFull));
                return _b.op(::Op::And, _b.op(::Op::Or, v, _b.op(::Op::Shl, v, _b.c(8))), _b.c64(0x00FF00FF00FF00FFull));
            };
            keep(8, xmm_off(r), _b.op(::Op::Or, spread8(alo), _b.op(::Op::Shl, spread8(blo), _b.c(8))));
            keep(8, xmm_off(r) + 8u, _b.op(::Op::Or, spread8(ahi), _b.op(::Op::Shl, spread8(bhi), _b.c(8))));
        } else if ((op & 3u) == 1) { // PUNPCKLWD / HWD
            auto spread16 = [&](Value v) {
                return _b.op(::Op::And, _b.op(::Op::Or, v, _b.op(::Op::Shl, v, _b.c(16))), _b.c64(0x0000FFFF0000FFFFull));
            };
            keep(8, xmm_off(r), _b.op(::Op::Or, spread16(alo), _b.op(::Op::Shl, spread16(blo), _b.c(16))));
            keep(8, xmm_off(r) + 8u, _b.op(::Op::Or, spread16(ahi), _b.op(::Op::Shl, spread16(bhi), _b.c(16))));
        } else { // PUNPCKLDQ / HDQ
            keep(8, xmm_off(r), _b.op(::Op::Or, alo, _b.op(::Op::Shl, blo, _b.c(32))));
            keep(8, xmm_off(r) + 8u, _b.op(::Op::Or, ahi, _b.op(::Op::Shl, bhi, _b.c(32))));
        }
        return true;
    }
    if (op == 0x72) { // PSRLD / PSRAD / PSLLD imm8
        const uint32_t sub = in.reg & 7u, cnt = static_cast<uint32_t>(in.imm) & 0xFFu;
        if (_has_v128) {
            if (cnt == 0) return true;
            const Value dst = xmm_v128(rm);
            if ((sub == 2 || sub == 6) && cnt >= 32) {
                _b.vstore(IT_V32, dst, vsplat(IT_V32, _b.c(0)));
                return true;
            }
            const uint32_t sh = (sub == 4 && cnt >= 32) ? 31u : cnt;
            const ::Op vo = sub == 2 ? ::Op::ShrL : sub == 4 ? ::Op::ShrA : ::Op::Shl;
            _b.vstore(IT_V32, dst, _b.vop(vo, IT_V32, _b.vload(IT_V32, dst), _b.c(sh)));
            return true;
        }
        const Value dst = xmm_ptr(rm);
        for (uint32_t i = 0; i < 4; ++i) {
            const Value v = _b.load(4, part(dst, i * 4u, 4));
            Value res = nullptr;
            if (sub == 2) res = cnt >= 32 ? _b.c(0) : _b.op(::Op::ShrL, v, _b.c(cnt));
            else if (sub == 4) res = _b.zext(_b.op(::Op::ShrA, _b.sext(v, 4), _b.c(cnt >= 32 ? 31u : cnt)), 4);
            else res = cnt >= 32 ? _b.c(0) : _b.zext(_b.op(::Op::Shl, v, _b.c(cnt)), 4);
            _b.store(4, part(dst, i * 4u, 4), res);
        }
        return true;
    }
    if (op == 0x73) { // PSRLDQ / PSLLDQ
        const uint32_t sub = in.reg & 7u, cnt = static_cast<uint32_t>(in.imm) & 0xFFu;
        if (_has_v128) {
            const Value dst = xmm_v128(rm);
            const Value v = _b.vload(IT_V32, dst);
            _b.vstore(IT_V32, dst, sub == 3 ? _b.vbyte_shr(v, static_cast<uint8_t>(cnt)) : _b.vbyte_shl(v, static_cast<uint8_t>(cnt)));
            return true;
        }
        const size_t off = xmm_off(rm);
        if (cnt == 8) {
            if (sub == 3) keep(8, off, kept(8, off + 8u)), keep(8, off + 8u, _b.c64(0));
            else keep(8, off + 8u, kept(8, off)), keep(8, off, _b.c64(0));
        } else {
            if (sub == 3) {
                const Value v1 = kept(4, off + 4u), v2 = kept(4, off + 8u), v3 = kept(4, off + 12u);
                keep(4, off, v1), keep(4, off + 4u, v2), keep(4, off + 8u, v3), keep(4, off + 12u, _b.c(0));
            } else {
                const Value v0 = kept(4, off), v1 = kept(4, off + 4u), v2 = kept(4, off + 8u);
                keep(4, off + 12u, v2), keep(4, off + 8u, v1), keep(4, off + 4u, v0), keep(4, off, _b.c(0));
            }
        }
        return true;
    }
    // 16-byte MOVUPS / MOVAPS / MOVAPD / MOVDQA / MOVDQU (64-bit mode)
    const bool is_store = op == 0x11 || op == 0x29 || op == 0x7F;
    if (!mem && (op == 0x28 || op == 0x29)) {
        const uint32_t dst = is_store ? rm : r, src = is_store ? r : rm;
        const bool dst_sd = (_xmm_slots_mask >> dst & 1u) != 0, src_sd = (_xmm_slots_mask >> src & 1u) != 0;
        const bool dst_ss = (_xmm_ss_mask >> dst & 1u) != 0, src_ss = (_xmm_ss_mask >> src & 1u) != 0;
        const bool dst_v = (_xmm_v128_mask >> dst & 1u) != 0, src_v = (_xmm_v128_mask >> src & 1u) != 0;
        if (dst_v && (src_sd || src_ss)) {
            if (src_sd) _b.fstore(8, xmm_ptr(src), _b.fload(8, _xmm_slot[src]));
            else _b.fstore(4, xmm_ptr(src, 4), _b.fload(4, _xmm_slot[src]));
            _b.vstore(IT_V32, _xmm_slot[dst], _b.vload(IT_V32, xmm_ptr(src)));
            return true;
        }
        if (src_v && (dst_sd || dst_ss)) {
            _b.vstore(IT_V32, xmm_ptr(dst), _b.vload(IT_V32, _xmm_slot[src]));
            if (dst_sd) _b.fstore(8, _xmm_slot[dst], _b.fload(8, xmm_ptr(dst)));
            else _b.fstore(4, _xmm_slot[dst], _b.fload(4, xmm_ptr(dst, 4)));
            return true;
        }
        if (dst_sd || src_sd || dst_ss || src_ss) {
            if (dst_sd && src_sd) {
                _b.fstore(8, _xmm_slot[dst], _b.fload(8, _xmm_slot[src]));
                keep(8, xmm_off(dst) + 8u, kept(8, xmm_off(src) + 8u));
            } else if (dst_ss && src_ss) {
                _b.fstore(4, _xmm_slot[dst], _b.fload(4, _xmm_slot[src]));
                keep(4, xmm_off(dst) + 4u, kept(4, xmm_off(src) + 4u));
                keep(8, xmm_off(dst) + 8u, kept(8, xmm_off(src) + 8u));
            } else {
                if (src_sd) _b.fstore(8, xmm_ptr(src), _b.fload(8, _xmm_slot[src]));
                else if (src_ss) _b.fstore(4, xmm_ptr(src, 4), _b.fload(4, _xmm_slot[src]));
                const Value lo = kept(8, xmm_off(src)), hi = kept(8, xmm_off(src) + 8u);
                keep(8, xmm_off(dst), lo);
                keep(8, xmm_off(dst) + 8u, hi);
                if (dst_sd) _b.fstore(8, _xmm_slot[dst], _b.fload(8, xmm_ptr(dst)));
                else if (dst_ss) _b.fstore(4, _xmm_slot[dst], _b.fload(4, xmm_ptr(dst, 4)));
            }
            return true;
        }
    }
    if (_has_v128) {
        if (is_store) {
            const Value v = _b.vload(IT_V32, xmm_v128(r));
            _b.vstore(IT_V32, mem ? sse_mem(16, true) : xmm_v128(rm), v);
        } else {
            const Value v = _b.vload(IT_V32, operand());
            _b.vstore(IT_V32, xmm_v128(r), v);
        }
        return true;
    }
    if (is_store) {
        const Value lo = kept(8, xmm_off(r)), hi = kept(8, xmm_off(r) + 8u);
        if (mem) {
            const Value addr = sse_mem(16, true);
            guest_store(8, addr, lo);
            guest_store(8, _b.at(addr, 8), hi);
        } else {
            keep(8, xmm_off(rm), lo);
            keep(8, xmm_off(rm) + 8u, hi);
        }
    } else {
        if (mem) {
            const Value addr = sse_mem(16, false);
            keep(8, xmm_off(r), guest_load(8, addr));
            keep(8, xmm_off(r) + 8u, guest_load(8, _b.at(addr, 8)));
        } else {
            keep(8, xmm_off(r), kept(8, xmm_off(rm)));
            keep(8, xmm_off(r) + 8u, kept(8, xmm_off(rm) + 8u));
        }
    }
    return true;
}

Value Lowering::x87_slot(Value idx) {
    const Value base = _b.at(_state, static_cast<uint32_t>(offsetof(JitState, x87) + offsetof(X87, st)));
    return _b.op(::Op::Add, base, _b.op(::Op::Shl, _b.op(::Op::And, idx, _b.c(7)), _b.c(3)));
}

Value Lowering::x87_se_slot(Value idx) {
    const Value base = _b.at(_state, static_cast<uint32_t>(offsetof(JitState, x87) + offsetof(X87, se)));
    return _b.op(::Op::Add, base, _b.op(::Op::Shl, _b.op(::Op::And, idx, _b.c(7)), _b.c(1)));
}

Value Lowering::x87_get(uint32_t i) {
    const uint32_t s = (_env.x87_delta + i) & 7u;
    if (!_env.x87[s]) {
        const Value top = _b.load(4, _x87_top_slot);
        _env.x87[s] = _b.fload(8, x87_slot(s ? _b.op(::Op::Add, top, _b.c(s)) : top));
        _env.x87_single = static_cast<uint8_t>(_env.x87_single & ~(1u << s));
    }
    return _env.x87[s];
}

void Lowering::x87_set(uint32_t i, Value v, bool single) {
    const uint32_t s = (_env.x87_delta + i) & 7u;
    _env.x87[s] = v;
    _env.x87_single = static_cast<uint8_t>((_env.x87_single & ~(1u << s)) | static_cast<uint32_t>(single) << s);
    _env.x87_dirty = static_cast<uint8_t>(_env.x87_dirty | (1u << s));
}

void Lowering::x87_push(Value v, bool single) {
    _env.x87_delta = static_cast<uint8_t>((_env.x87_delta - 1u) & 7u);
    const uint8_t bit = static_cast<uint8_t>(1u << _env.x87_delta);
    _env.x87_valid = static_cast<uint8_t>(_env.x87_valid | bit);
    _env.x87_empty = static_cast<uint8_t>(_env.x87_empty & ~bit);
    x87_set(0, v, single);
}

void Lowering::x87_pop() {
    const uint32_t s = _env.x87_delta & 7u;
    const uint8_t bit = static_cast<uint8_t>(1u << s);
    _env.x87[s] = nullptr;
    _env.x87_dirty = static_cast<uint8_t>(_env.x87_dirty & ~bit);
    _env.x87_empty = static_cast<uint8_t>(_env.x87_empty | bit);
    _env.x87_valid = static_cast<uint8_t>(_env.x87_valid & ~bit);
    _env.x87_delta = static_cast<uint8_t>((_env.x87_delta + 1u) & 7u);
}

// One that is not a number raises an exception, or not.
void Lowering::x87_ordered(Value a, Value b) { x87_only_if(_b.op(::Op::Or, _b.fcmp(::Op::FLe, a, b), _b.fcmp(::Op::FLt, b, a))); }

void Lowering::x87_cmp(Value a, Value b) {
    x87_ordered(a, b);
    const Value cc = _b.op(::Op::Or, _b.op(::Op::Shl, _b.fcmp(::Op::FLt, a, b), _b.c(8)), _b.op(::Op::Shl, _b.fcmp(::Op::FEq, a, b), _b.c(14)));
    const size_t sw_off = offsetof(JitState, x87) + offsetof(X87, sw);
    keep(2, sw_off, _b.op(::Op::Or, _b.op(::Op::And, kept(2, sw_off), _b.c(0xB8FFu)), cc));
}

Value Lowering::x87_sqrt(Value v, bool single) {
    x87_nearest();
    const Value zero = _b.f64(0);
    x87_only_if(_b.fcmp(::Op::FLe, zero, v));
    const Value r = _b.funary(::Op::FSqrt, v);
    if (_fpu == Fpu::kDouble) return r;
    if (!single) x87_only_if(is(::Op::Ne, _b.op(::Op::And, half_of(r, false), _b.c(0x1FFFFFFFu)), _b.c(0x10000000u)));
    return _b.fconv(IT_F64, x87_to_single(r));
}

Value Lowering::fselect(Value cond, Value tval, Value fval) {
    Block *const tb = _b.block(), *const done = _b.block();
    _b.br(cond, tb, done);
    _b.bb = tb;
    _b.br(done);
    _b.bb = done;
    const Value p = _b.f->newInst(::Op::Phi, IT_F64, done);
    addArg(p, fval), addArg(p, tval);
    return _b.add(p);
}

Value Lowering::x87_round(Value v, bool for_ftoi, uint32_t int_bytes) {
    const Value one = _b.f64(0x3FF0000000000000LL);
    const Value zero_f = _b.f64(0);
    auto round_even = [&](Value x, bool guard_large) -> Value {
        if (has_fround(FR_EVEN)) return _b.fround(x, FR_EVEN);
        Block *const neg_bb = _b.block(), *const pos_bb = _b.block(), *const near_done = _b.block();
        if (guard_large) {
            Block* const small_bb = _b.block();
            _b.br(_b.fcmp(::Op::FLt, _b.funary(::Op::FAbs, x), _b.f64(0x4330000000000000LL)), small_bb, near_done, RirBuilder::kLikely);
            _b.bb = small_bb;
        }
        _b.br(_b.fcmp(::Op::FLt, x, zero_f), neg_bb, pos_bb);
        auto round_magic = [&](Value m) {
            return _b.fop(::Op::FSub, _b.fop(::Op::FAdd, x, m), m);
        };
        _b.bb = neg_bb;
        const Value rn = round_magic(_b.f64(static_cast<int64_t>(0xC330000000000000ULL)));
        _b.br(near_done);
        _b.bb = pos_bb;
        const Value rp = round_magic(_b.f64(0x4330000000000000LL));
        _b.br(near_done);
        _b.bb = near_done;
        const Value phi = _b.f->newInst(::Op::Phi, IT_F64, near_done);
        if (guard_large) addArg(phi, x);
        addArg(phi, rn), addArg(phi, rp);
        return _b.add(phi);
    };
    auto do_trunc = [&]() -> Value {
        if (for_ftoi) return v;
        if (has_fround(FR_TRUNC)) return _b.fround(v, FR_TRUNC);
        const Value re = round_even(v, true);
        const Value fl = fselect(_b.fcmp(::Op::FLt, v, re), _b.fop(::Op::FSub, re, one), re);
        const Value cl = fselect(_b.fcmp(::Op::FLt, re, v), _b.fop(::Op::FAdd, re, one), re);
        return fselect(_b.fcmp(::Op::FLt, v, zero_f), cl, fl);
    };
    auto do_floor = [&]() -> Value {
        if (has_fround(FR_FLOOR)) return _b.fround(v, FR_FLOOR);
        const Value re = round_even(v, true);
        return fselect(_b.fcmp(::Op::FLt, v, re), _b.fop(::Op::FSub, re, one), re);
    };
    auto do_ceil = [&]() -> Value {
        if (has_fround(FR_CEIL)) return _b.fround(v, FR_CEIL);
        const Value re = round_even(v, true);
        return fselect(_b.fcmp(::Op::FLt, re, v), _b.fop(::Op::FAdd, re, one), re);
    };
    const bool need_guard = !for_ftoi || int_bytes == 8;
    const int8_t known_rc = _x87_nearest ? int8_t{0} : _env.x87_rc_const;
    if (known_rc == 3) return do_trunc();
    if (known_rc == 0) return round_even(v, need_guard);
    if (known_rc == 1) return do_floor();
    if (known_rc == 2) return do_ceil();
    const size_t cw_off = offsetof(JitState, x87) + offsetof(X87, cw);
    const Value rc = _x87_rc ? _x87_rc : _b.op(::Op::And, _b.op(::Op::ShrL, kept(2, cw_off), _b.c(10)), _b.c(3));
    Block *const near_bb = _b.block(), *const not_near = _b.block(), *const trunc_bb = _b.block(),
          *const floor_ceil = _b.block(), *const floor_bb = _b.block(), *const ceil_bb = _b.block(), *const done_bb = _b.block();
    _b.br(is(::Op::Eq, rc, _b.c(0)), near_bb, not_near, RirBuilder::kLikely);
    _b.bb = not_near;
    _b.br(is(::Op::Eq, rc, _b.c(3)), trunc_bb, floor_ceil, RirBuilder::kLikely);
    _b.bb = floor_ceil;
    _b.br(is(::Op::Eq, rc, _b.c(1)), floor_bb, ceil_bb);
    _b.bb = near_bb;
    const Value r_near = round_even(v, need_guard);
    _b.br(done_bb);
    _b.bb = trunc_bb;
    const Value r_trunc = do_trunc();
    _b.br(done_bb);
    _b.bb = floor_bb;
    const Value r_floor = do_floor();
    _b.br(done_bb);
    _b.bb = ceil_bb;
    const Value r_ceil = do_ceil();
    _b.br(done_bb);
    _b.bb = done_bb;
    const Value rv = _b.f->newInst(::Op::Phi, IT_F64, done_bb);
    addArg(rv, r_near), addArg(rv, r_trunc), addArg(rv, r_floor), addArg(rv, r_ceil);
    return _b.add(rv);
}

bool Lowering::supports_x87(const Insn& in) const {
    const uint32_t op = in.op, r = in.reg & 7u, rm = in.rm & 7u;
    if (in.mod != 3) {
        const uint32_t bytes = X87::loads(op, r) + X87::stores(op, r);
        return bytes ? bytes != 10 || in.address != 2 : (op == 0xD9 && r == 5) || ((op == 0xD9 || op == 0xDD) && r == 7);
    }
    if ((op == 0xDA || op == 0xDB) && r < 4) return true;
    if ((op == 0xDB || op == 0xDF) && (r == 5 || r == 6)) return true;
    if (op == 0xDF && r == 4) return rm == 0;
    X87 any;
    return any.execute(op, r, rm);
}

// With doubles as the registers
bool Lowering::inlines_x87(const Insn& in) const {
    if (_fpu == Fpu::kExtended) return true;
    if (_fpu == Fpu::kAny || _fpu == Fpu::kHost) return false;
    const uint32_t op = in.op, r = in.reg & 7u, rm = in.rm & 7u;
    const bool mem = in.mod != 3;
    switch (op) {
    case 0xD9:
        if (mem) return r == 0 || r == 2 || r == 3;
        if (r <= 1) return true;
        {
            const uint32_t sub = r << 3 | rm;
            return sub == 0x10 || sub == 0x20 || sub == 0x21 || sub == 0x24 || sub == 0x28 || sub == 0x2E || sub == 0x36 || sub == 0x37 || sub == 0x3A || sub == 0x3C;
        }
    case 0xDB: return mem ? r <= 3 : r != 4;
    case 0xDD: return !mem || r == 0 || r == 2 || r == 3 || (_b.wide && r == 1);
    case 0xDF: return mem ? r <= 3 || (_b.wide && (r == 5 || r == 7)) : r != 0;
    default: return true;
    }
}

// Whether the state is as the region's code wants it
Value Lowering::x87_fits(bool nearest) {
    if (_fpu == Fpu::kExtended) {
        const uint32_t control = (nearest ? 0xF00u : 0x300u) | X87::kReported;
        const Value cw = _b.op(::Op::Xor, _b.op(::Op::And, kept(2, offsetof(JitState, x87) + offsetof(X87, cw)), _b.c(control)), _b.c(0x300u | X87::kReported));
        static_assert(offsetof(X87, unseen) == offsetof(X87, wide) + 1u && offsetof(X87, wide) % 2u == 0);
        const Value wide = _b.op(::Op::Xor, kept(2, offsetof(JitState, x87) + offsetof(X87, wide)), _b.c(abi::is_big_endian() ? 0xFF00u : 0xFFu));
        return is(::Op::Eq, _b.op(::Op::Or, cw, wide), _b.c(0));
    }
    const Value cw = _b.op(::Op::And, kept(2, offsetof(JitState, x87) + offsetof(X87, cw)), _b.c(nearest ? 0xF00u : 0x300u));
    Value other = _b.op(::Op::Xor, cw, _b.c(_fpu == Fpu::kDouble ? 0x200u : 0u));
    if (_shape.flat & JitShape::kNumericError) other = _b.op(::Op::Or, other, x87_error(offsetof(X87, sw), X87::kExcInvalid)); // doubles report a NaN late
    return is(::Op::Eq, _b.op(::Op::Or, other, kept(1, offsetof(JitState, x87) + offsetof(X87, wide))), _b.c(0));
}

Value Lowering::x87_extended(bool nearest) {
    return _b.call(helper(Helper::kX87), {_state, _b.c(static_cast<uint32_t>(JitCalls::X87Part::kExtended) << 16 | static_cast<uint32_t>(nearest)), _b.c(0), _b.c(0), _b.c(0)}, true);
}

void Lowering::check_x87(uint64_t next) {
    Block* const ok = _b.block();
    if (_fpu == Fpu::kExtended) { // a call only for what is not as it was left here
        Block* const other = _b.block();
        _b.br(x87_fits(false), ok, other, RirBuilder::kAlways);
        _b.bb = other;
        _b.br(x87_extended(false), ok, leaving(rip_const(next), false), RirBuilder::kAlways);
    } else {
        _b.br(x87_fits(false), ok, leaving(rip_const(next), false), RirBuilder::kAlways);
    }
    _b.bb = ok;
}

// The exceptions of a field of the x87's state, and of more, that are not masked
Value Lowering::x87_error(size_t field, uint32_t more) {
    const Value exc = kept(2, offsetof(JitState, x87) + field), cw = kept(2, offsetof(JitState, x87) + offsetof(X87, cw));
    return _b.op(::Op::And, _b.op(::Op::And, more ? _b.op(::Op::Or, exc, _b.c(more)) : exc, _b.op(::Op::Not, cw)), _b.c(X87::kExcMask));
}

void Lowering::x87_no_error(size_t field) { // the interpreter raises it
    Block* const ok = _b.block();
    _b.br(is(::Op::Eq, x87_error(field), _b.c(0)), ok, retry(), RirBuilder::kAlways);
    _b.bb = ok;
}

// What doubles cannot do, for the interpreter
void Lowering::x87_only_if(Value k) {
    Block *const here = _b.bb, *const ok = _b.block(), *const miss = _b.block();
    _b.bb = miss;
    keep(4, offsetof(JitState, fpu_miss), _b.c(1));
    _b.br(retry());
    _b.bb = here;
    _b.br(k, ok, miss, RirBuilder::kAlways);
    _b.bb = ok;
}

// Arithmetic of the host rounds to the nearest.
void Lowering::x87_nearest() {
    if (_x87_nearest || _env.x87_rc_const == 0) return;
    x87_only_if(is(::Op::Eq, _b.op(::Op::And, kept(2, offsetof(JitState, x87) + offsetof(X87, cw)), _b.c(0xC00u)), _b.c(0)));
    _env.x87_rc_const = 0;
}

Value Lowering::half_of(Value v, bool high) {
    if (_b.wide) {
        const Value bits = _b.bitcast(IT_W, v);
        return high ? _b.op(::Op::ShrL, bits, _b.c(32)) : bits;
    }
    const Value slot = _x87_tmp_slot ? _x87_tmp_slot : _b.slot(8, 8);
    _b.fstore(8, slot, v);
    return _b.load(4, _b.at(slot, high != abi::is_big_endian() ? 4u : 0u));
}

// What FST m64 writes for v: a double that was only loaded may still be a signaling NaN, which the x87 reports and makes a quiet one.
Value Lowering::x87_quiet(Value v) {
    switch (v->op) {
    case ::Op::FAdd: case ::Op::FSub: case ::Op::FMul: case ::Op::FDiv: case ::Op::FSqrt: case ::Op::FConv: case ::Op::IToF: return v;
    default: break;
    }
    const auto invalid = [&](Value nan, Value high, uint32_t quiet) {
        const size_t sw_off = offsetof(JitState, x87) + offsetof(X87, sw);
        keep(2, sw_off, _b.op(::Op::Or, kept(2, sw_off), _b.op(::Op::And, nan, _b.op(::Op::Not, _b.op(::Op::ShrL, high, _b.c(quiet))))));
        return _b.op(::Op::Or, high, _b.op(::Op::Shl, nan, _b.c(quiet)));
    };
    if (_b.wide) {
        const Value bits = _b.bitcast(IT_W, v);
        return _b.bitcast(IT_F64, invalid(is(::Op::LtU, _b.c64(0xFFE0000000000000ull), _b.op(::Op::Shl, bits, _b.c(1))), bits, 51));
    }
    const Value slot = _x87_tmp_slot ? _x87_tmp_slot : _b.slot(8, 8);
    const Value high_slot = _b.at(slot, abi::is_big_endian() ? 0u : 4u), low_slot = _b.at(slot, abi::is_big_endian() ? 4u : 0u);
    _b.fstore(8, slot, v);
    const Value high = _b.load(4, high_slot), size = _b.op(::Op::Or, _b.op(::Op::Shl, high, _b.c(1)), is(::Op::Ne, _b.load(4, low_slot), _b.c(0)));
    _b.store(4, high_slot, invalid(is(::Op::LtU, _b.c(0xFFE00000u), size), high, 19));
    return _b.fload(8, slot);
}

// v, the result a op b, rounded to single precision, in a region of that or for FST m32. The exponents of the x87 reach further than
// those of floats, and zeros have to be exact.
Value Lowering::x87_to_single(Value v, uint32_t kind, Value a, Value b) {
    const Value f = _b.fconv(IT_F32, v);
    const Value size = _b.zext(_b.op(::Op::Sub, _b.op(::Op::And, _b.bitcast(IT_W, f), _b.c(0x7FFFFFFFu)), _b.c(0x01000000u)), 4);
    x87_in_range(is(::Op::LtU, size, _b.c(0x7E800000u)), v, kind, a, b);
    return f;
}

void Lowering::x87_in_range(Value k, Value r, uint32_t kind, Value a, Value b) {
    Block *const other = _b.block(), *const done = _b.block();
    _b.br(k, done, other, RirBuilder::kAlways);
    _b.bb = other;
    const Value zero = _b.f64(0);
    Value exact = _b.fcmp(::Op::FEq, r, zero);
    if (kind == 1) exact = _b.op(::Op::And, exact, _b.op(::Op::Or, _b.fcmp(::Op::FEq, a, zero), _b.fcmp(::Op::FEq, b, zero)));
    else if (kind == 6) exact = _b.op(::Op::And, exact, _b.fcmp(::Op::FEq, a, zero));
    x87_only_if(exact);
    _b.br(done);
    _b.bb = done;
}

Value Lowering::x87_arith(uint32_t kind, Value a, Value b, bool single) {
    x87_nearest();
    if (kind == 5 || kind == 7) {
        const Value t = a;
        a = b, b = t, --kind;
    }
    const Value r = _b.fop(kind == 0 ? ::Op::FAdd : kind == 4 ? ::Op::FSub : kind == 1 ? ::Op::FMul : ::Op::FDiv, a, b);
    if (_fpu == Fpu::kDouble) {
        const Value high = half_of(r, true), size = _b.zext(_b.op(::Op::Sub, _b.op(::Op::And, high, _b.c(0x7FFFFFFFu)), _b.c(0x00200000u)), 4);
        if (kind == 0 || kind == 4) x87_only_if(is(::Op::Ne, _b.op(::Op::And, high, _b.c(0x7FF00000u)), _b.c(0x7FF00000u)));
        else x87_in_range(is(::Op::LtU, size, _b.c(0x7FD00000u)), r, kind, a, b);
        return r;
    }
    // Rounded twice, which is right for operands of 24 bits (Figueroa, "When is double rounding innocuous?"), and else unless
    // the first result is in the middle between two of the second.
    if (!single) {
        Block *const middle = _b.block(), *const sure = _b.block();
        _b.br(is(::Op::Eq, _b.op(::Op::And, half_of(r, false), _b.c(0x1FFFFFFFu)), _b.c(0x10000000u)), middle, sure, RirBuilder::kNever);
        _b.bb = middle;
        x87_only_if(is(::Op::Eq, _b.op(::Op::And, _b.op(::Op::Or, half_of(a, false), half_of(b, false)), _b.c(0x1FFFFFFFu)), _b.c(0)));
        _b.br(sure);
        _b.bb = sure;
    }
    return _b.fconv(IT_F64, x87_to_single(r, kind, a, b));
}

// An instruction by the functions of X87, in any state. It accesses memory before it changes anything.
void Lowering::call_x87(const JitInsn& n) {
    const Insn& in = n.in;
    const uint32_t op = in.op, r = in.reg & 7u, rm = in.rm & 7u;
    if (_uses_x87) sync_x87_top();
    for (Value& v : _env.x87) v = nullptr; // the call may change them
    const auto call_as = [&](JitCalls::X87Part part, uint32_t code, Value low, Value mid, Value high) {
        const Value zero = _b.c(0);
        return _b.call(helper(Helper::kX87), {_state, _b.c(code | static_cast<uint32_t>(part) << 16), low ? low : zero, mid ? mid : zero, high ? high : zero}, true);
    };
    const auto call = [&](JitCalls::X87Part part, Value low = nullptr, Value mid = nullptr, Value high = nullptr) { return call_as(part, op | r << 8 | rm << 12, low, mid, high); };
    const auto arithmetic = [&](uint32_t kind, uint32_t to, X87::Source source, Value b, Value high, bool pops) {
        call_as(JitCalls::X87Part::kArithmetic, kind | static_cast<uint32_t>(source) << 4 | static_cast<uint32_t>(pops) << 7 | to << 8, b, high, nullptr);
    };
    const bool computes = !(op & 1u) && r != 2 && r != 3;
    bool may_widen = true;
    const uint32_t loads = in.mod == 3 ? 0u : X87::loads(op, r), stores = in.mod == 3 ? 0u : X87::stores(op, r);
    if (const uint32_t bytes = loads + stores) {
        const Value host = cached_addr(in, bytes, stores != 0);
        const Value first = host ? nullptr : offset(in);
        const uint32_t word = std::min(bytes, _b.wide ? 8u : 4u);
        auto place = [&](uint32_t at) { return host ? _b.at(host, at) : !at ? first : _mode64 ? _b.at(first, at) : _b.sum(first, _b.c(at)); };
        if (loads) {
            auto part = [&](uint32_t at, uint32_t size) { return host ? guest_load(size, place(at)) : load(in.seg, place(at), size); };
            const Value low = part(0, word), mid = word == 4 && bytes >= 8 ? part(4, 4) : nullptr;
            if (!computes) {
                call(JitCalls::X87Part::kLoad, low, mid, bytes == 10 ? part(8, 2) : nullptr);
            } else if (op & 2u) {
                const Value v = _b.sext(low, bytes);
                arithmetic(r, 0, X87::Source::kInt, v, _b.wide ? nullptr : _b.op(::Op::ShrA, v, _b.c(31)), false);
            } else {
                arithmetic(r, 0, op == 0xD8 ? X87::Source::kFloat : X87::Source::kDouble, low, mid, false);
            }
        } else {
            may_widen = false;
            auto part = [&](uint32_t at, uint32_t size, Value v) {
                if (host) invalidate_cw_mem(), guest_store(size, place(at), v);
                else store(in.seg, place(at), size, v);
            };
            const Value low = call(JitCalls::X87Part::kStore);
            x87_no_error(offsetof(X87, pending));
            const Value mid = word == 4 && bytes >= 8 ? kept(4, offsetof(JitState, x87_mid)) : nullptr;
            const Value high = bytes == 10 ? kept(2, offsetof(JitState, x87_high)) : nullptr;
            part(0, word, low);
            if (mid) part(4, 4, mid);
            if (high) part(8, 2, high);
            call(JitCalls::X87Part::kStored);
        }
    } else if ((op == 0xDA || op == 0xDB) && r < 4) { // FCMOV
        static constexpr uint32_t kCc[4] = {0x2, 0x4, 0x6, 0xA};
        may_widen = false;
        Block *const take = _b.block(), *const done = _b.block();
        _b.br(condition(kCc[r] | (op & 1u)), take, done);
        _b.bb = take;
        call(JitCalls::X87Part::kCopy);
        _b.br(done);
        _b.bb = done;
    } else if ((op == 0xDB || op == 0xDF) && (r == 5 || r == 6)) { // FUCOMI, FCOMI and with a pop
        may_widen = false;
        const Value fl = call(JitCalls::X87Part::kFlags);
        const size_t rf_off = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
        const Value before = kept(4, rf_off);
        keep(4, rf_off, _b.select(is(::Op::Eq, fl, _b.c(X87::kNoFlags)), before, _b.op(::Op::Or, _b.op(::Op::And, before, _b.c(~0x8D5u)), fl)));
        set_flags({});
    } else if (computes && op != 0xDA) {
        const bool other = op != 0xD8; // the result in ST(i), where the kinds mean the reverse
        arithmetic(other && r >= 4 ? r ^ 1u : r, other ? rm : 0u, X87::Source::kRegister, _b.c(other ? 0u : rm), nullptr, op == 0xDE);
    } else {
        call(JitCalls::X87Part::kExecute);
    }
    if (!_uses_x87) return;
    _b.store(4, _x87_top_slot, _b.op(::Op::And, _b.op(::Op::ShrL, kept(2, offsetof(JitState, x87) + offsetof(X87, sw)), _b.c(11)), _b.c(7)));
    if (_fpu == Fpu::kExtended) _b.store(1, _b.at(_state, static_cast<uint32_t>(offsetof(JitState, x87) + offsetof(X87, wide))), _b.c(0xFF)); // empty ones may not have been
    else if (may_widen) check_x87(n.rip + in.len);
}

bool Lowering::plain_x87(const JitInsn& n) {
    if (_fpu == Fpu::kHost) return host_x87(n);
    const Insn& in = n.in;
    if (!supports_x87(in)) return false;
    const uint32_t op = in.op, r = in.reg & 7u, rm = in.rm & 7u;
    const bool mem = in.mod != 3;
    if (!_uses_x87 && (_shape.flat & JitShape::kNumericError) && X87::waits(op, mem, r, rm)) x87_no_error();
    const size_t sw_off = offsetof(JitState, x87) + offsetof(X87, sw), cw_off = offsetof(JitState, x87) + offsetof(X87, cw);
    auto ld_int = [&](uint32_t bytes) -> Value {
        if (const Value ca = cached_addr(in, bytes, false)) return guest_load(bytes, ca);
        return load(in.seg, offset(in), bytes);
    };
    auto st_int = [&](uint32_t bytes, Value v) {
        if (const Value ca = cached_addr(in, bytes, true)) invalidate_cw_mem(), guest_store(bytes, ca, v);
        else store(in.seg, offset(in), bytes, v);
    };
    if (mem && op == 0xD9 && r == 5) { // FLDCW
        const Value ca = cached_addr(in, 2, false);
        const Value cw = ca ? guest_load(2, ca) : load(in.seg, offset(in), 2);
        keep(2, cw_off, cw);
        const bool cw_hit = ca && _env.cw_mem_rc >= 0 &&
            (ca == _env.cw_mem_addr ||
             (in.index == kNoReg && _env.cw_mem_seg == static_cast<uint8_t>(in.seg) &&
              _env.cw_mem_disp == in.disp &&
              _env.cw_mem_base == (in.base != kNoReg ? gpr(in.base) : nullptr)));
        if (cw_hit) _env.x87_rc_const = _env.cw_mem_rc;
        else _env.x87_rc_const = known_x87_rc(cw);
        if (_uses_x87) check_x87(n.rip + in.len);
        return true;
    }
    if (mem && op == 0xD9 && r == 7) return st_int(2, kept(2, cw_off)), true;
    if ((mem && op == 0xDD && r == 7) || (!mem && op == 0xDF && r == 4)) { // FNSTSW
        Value sw = kept(2, sw_off);
        if (_uses_x87) {
            Value top = _b.load(4, _x87_top_slot);
            if (_env.x87_delta) top = _b.op(::Op::And, _b.op(::Op::Add, top, _b.c(_env.x87_delta)), _b.c(7));
            sw = _b.op(::Op::Or, _b.op(::Op::And, sw, _b.c(0xC7FFu)), _b.op(::Op::Shl, top, _b.c(11)));
        }
        if (mem) st_int(2, sw);
        else set_reg(kAx, 2, sw);
        return true;
    }
    if (!mem && op == 0xDB && r == 4 && rm == 2) return keep(2, sw_off, _b.op(::Op::And, kept(2, sw_off), _b.c(0x7F00u))), true; // FNCLEX
    if (_fpu == Fpu::kExtended) {
        if (!extended_x87(n)) call_x87(n);
        return true;
    }
    const bool rounds = rounds_x87(in);
    if (!inlines_x87(in) || (rounds && !_x87_nearest && _env.x87_rc_const > 0)) return call_x87(n), true;

    auto single = [&](uint32_t i) { return (_env.x87_single >> ((_env.x87_delta + i) & 7u) & 1u) != 0; };
    auto arith = [&](uint32_t to, uint32_t kind, Value b, bool b_single) { x87_set(to, x87_arith(kind, x87_get(to), b, single(to) && b_single), _fpu == Fpu::kSingle); };
    auto ld_f32 = [&]() -> Value {
        if (const Value ca = cached_addr(in, 4, false)) return _b.fconv(IT_F64, guest_fload(4, ca));
        return _b.fconv(IT_F64, _b.bitcast(IT_F32, load(in.seg, offset(in), 4)));
    };
    auto ld_f64 = [&]() -> Value {
        if (const Value ca = cached_addr(in, 8, false)) return guest_fload(8, ca);
        return load_f64(in.seg, offset(in));
    };
    auto st_f64 = [&](Value v) {
        if (const Value ca = cached_addr(in, 8, true)) invalidate_cw_mem(), guest_fstore(8, ca, v);
        else store_f64(in.seg, offset(in), v);
    };
    auto ld_i32 = [&]() -> Value { return _b.itof(_b.sext(ld_int(4), 4)); };
    auto ld_i16 = [&]() -> Value { return _b.itof(_b.sext(ld_int(2), 2)); };
    auto with_memory = [&](Value b, bool b_single) {
        if (r != 2 && r != 3) return arith(0, r, b, b_single);
        x87_cmp(x87_get(0), b);
        if (r == 3) x87_pop();
    };
    auto fcmov = [&](uint32_t cc) {
        const Value cond = condition(cc);
        const Value a = x87_get(0), b = x87_get(rm);
        const bool both = single(0) && single(rm);
        Block *const take = _b.block(), *const done = _b.block();
        _b.br(cond, take, done);
        _b.bb = take;
        _b.br(done);
        _b.bb = done;
        const Value phi = _b.f->newInst(::Op::Phi, IT_F64, done);
        addArg(phi, a), addArg(phi, b);
        x87_set(0, _b.add(phi), both);
    };
    auto fist = [&](uint32_t bytes, bool pop, bool trunc_always = false) {
        const Value v = x87_get(0);
        const Value rv = trunc_always ? v : x87_round(v, true, bytes);
        const Value lo = _b.f64(bytes == 2 ? static_cast<int64_t>(0xC0E0000000000000ULL)
                              : bytes == 4 ? static_cast<int64_t>(0xC1E0000000000000ULL)
                                           : static_cast<int64_t>(0xC3E0000000000000ULL));
        const Value hi = _b.f64(bytes == 2 ? static_cast<int64_t>(0x40E0000000000000ULL)
                              : bytes == 4 ? static_cast<int64_t>(0x41E0000000000000ULL)
                                           : static_cast<int64_t>(0x43E0000000000000ULL));
        x87_only_if(_b.op(::Op::And, _b.fcmp(::Op::FLe, lo, rv), _b.fcmp(::Op::FLt, rv, hi)));
        st_int(bytes, _b.ftoi(rv, bytes == 2 ? 4u : bytes));
        if (pop) x87_pop();
    };
    auto compare_flags = [&] { // FUCOMI, FCOMI
        const Value a = x87_get(0), b = x87_get(rm);
        x87_ordered(a, b);
        const Value fl = _b.op(::Op::Or, _b.fcmp(::Op::FLt, a, b), _b.op(::Op::Shl, _b.fcmp(::Op::FEq, a, b), _b.c(6)));
        const size_t rf_off = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
        keep(4, rf_off, _b.op(::Op::Or, _b.op(::Op::And, kept(4, rf_off), _b.c(~0x8D5u)), fl));
        set_flags({});
    };
    constexpr uint32_t kReversed[] = {0, 1, 0, 0, 5, 4, 7, 6}; // of the forms with the result in ST(i)

    switch (op) {
    case 0xD8:
        if (mem) with_memory(ld_f32(), true);
        else with_memory(x87_get(rm), single(rm));
        return true;
    case 0xD9:
        if (mem) {
            if (r == 0) { // one that signals is for the interpreter
                const Value v = ld_f32();
                x87_only_if(_b.fcmp(::Op::FEq, v, v));
                return x87_push(v, true), true;
            }
            x87_nearest();
            st_int(4, _b.zext(_b.bitcast(IT_W, x87_to_single(x87_get(0))), 4));
            if (r == 3) x87_pop();
        } else if (r == 0) {
            x87_push(x87_get(rm), single(rm));
        } else if (r == 1) {
            const Value a = x87_get(0), b = x87_get(rm);
            const bool sa = single(0), sb = single(rm);
            x87_set(0, b, sb), x87_set(rm, a, sa);
        } else {
            const uint32_t sub = r << 3 | rm;
            switch (sub) {
            case 0x20: x87_set(0, _b.funary(::Op::FNeg, x87_get(0)), single(0)); break;
            case 0x21: x87_set(0, _b.funary(::Op::FAbs, x87_get(0)), single(0)); break;
            case 0x24: x87_cmp(x87_get(0), _b.f64(0)); break;
            case 0x28: x87_push(_b.f64(0x3FF0000000000000LL), true); break;
            case 0x2E: x87_push(_b.f64(0), true); break;
            case 0x36: // FDECSTP
            case 0x37: // FINCSTP
                _env.x87_delta = static_cast<uint8_t>((_env.x87_delta + (sub == 0x37 ? 1u : 7u)) & 7u);
                keep(2, sw_off, _b.op(::Op::And, kept(2, sw_off), _b.c(0xFDFFu)));
                break;
            case 0x3A: x87_set(0, x87_sqrt(x87_get(0), single(0)), _fpu == Fpu::kSingle); break;
            case 0x3C: { // FRNDINT, where a zero has the sign of the number
                const Value v = x87_get(0), whole = x87_round(v, false, 8), zero = _b.f64(0);
                x87_set(0, fselect(_b.fcmp(::Op::FEq, whole, zero), _b.fop(::Op::FMul, v, zero), whole), single(0));
                break;
            }
            default: break; // FNOP
            }
        }
        return true;
    case 0xDA:
        if (mem) {
            with_memory(ld_i32(), false);
        } else if (r < 4) { // FCMOVB / FCMOVE / FCMOVBE / FCMOVU
            static constexpr uint32_t kCc[4] = {0x2, 0x4, 0x6, 0xA};
            fcmov(kCc[r]);
        } else { // FUCOMPP
            x87_cmp(x87_get(0), x87_get(1));
            x87_pop(), x87_pop();
        }
        return true;
    case 0xDB:
        if (mem) {
            if (r == 0) x87_push(ld_i32());
            else fist(4, r == 1 || r == 3, r == 1);
        } else if (r < 4) { // FCMOVNB / FCMOVNE / FCMOVNBE / FCMOVNU
            static constexpr uint32_t kCc[4] = {0x3, 0x5, 0x7, 0xB};
            fcmov(kCc[r]);
        } else {
            compare_flags();
        }
        return true;
    case 0xDC:
        if (mem) with_memory(ld_f64(), false);
        else arith(rm, kReversed[r], x87_get(0), single(0));
        return true;
    case 0xDD:
        if (mem) {
            if (r == 0) x87_push(ld_f64());
            else if (r == 1) fist(8, true, true); // FISTTP m64
            else {
                st_f64(x87_quiet(x87_get(0)));
                if (r == 3) x87_pop();
            }
        } else if (r == 0) { // FFREE ST(i)
            const uint32_t s = (_env.x87_delta + rm) & 7u;
            const uint8_t bit = static_cast<uint8_t>(1u << s);
            _env.x87[s] = nullptr;
            _env.x87_dirty = static_cast<uint8_t>(_env.x87_dirty & ~bit);
            _env.x87_empty = static_cast<uint8_t>(_env.x87_empty | bit);
            _env.x87_valid = static_cast<uint8_t>(_env.x87_valid & ~bit);
        } else if (r == 2 || r == 3) {
            x87_set(rm, x87_get(0), single(0));
            if (r == 3) x87_pop();
        } else {
            x87_cmp(x87_get(0), x87_get(rm));
            if (r == 5) x87_pop();
        }
        return true;
    case 0xDE:
        if (mem) {
            with_memory(ld_i16(), true);
        } else if (r == 3) { // FCOMPP
            x87_cmp(x87_get(0), x87_get(1));
            x87_pop(), x87_pop();
        } else {
            arith(rm, kReversed[r], x87_get(0), single(0));
            x87_pop();
        }
        return true;
    default:
        if (mem) {
            if (r == 0) {
                x87_push(ld_i16(), true);
            } else if (r == 5) {
                const Value v = ld_int(8);
                x87_only_if(is(::Op::LeU, _b.op(::Op::Add, v, _b.c64(1ull << 53)), _b.c64(1ull << 54)));
                x87_push(_b.itof(v));
            } else {
                fist(r == 7 ? 8u : 2u, r == 1 || r == 3 || r == 7, r == 1);
            }
        } else { // FUCOMIP / FCOMIP
            compare_flags();
            x87_pop();
        }
        return true;
    }
}

} // namespace vrtl
#endif
