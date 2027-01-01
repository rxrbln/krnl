// vrtl: builds functions of RIR
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "codegen/target.h"
#include "comp/ir.h"

#include <initializer_list>
#include <stdint.h>

namespace vrtl {

using Value = ::Inst*;

// Values are words of the host; those of the guest are zero extended in them.
struct RirBuilder {
    IRFunc* f;
    Block* bb = nullptr;
    bool wide; // words of 64 bits

    Value add(Value i) {
        bb->insts.push(i);
        return i;
    }
    Value word(intptr_t v) { return add(f->newConst(v, IT_W, bb)); }
    Value c(uint32_t v) { return word(wide ? static_cast<intptr_t>(uint64_t{v}) : static_cast<intptr_t>(static_cast<int32_t>(v))); }
    Value c64(uint64_t v) { return word(static_cast<intptr_t>(v)); }
    Value f32(int32_t bits) { return add(f->newConst(bits, IT_F32, bb)); }
    Value f64(int64_t bits) { return add(f->newConst(bits, IT_F64, bb)); }
    Value op(::Op o, Value a, int64_t imm = 0) {
        const Value i = f->newInst(o, IT_W, bb, IRFunc::zeroLoc, a);
        i->imm = imm;
        return add(i);
    }
    Value op(::Op o, Value a, Value b) { return add(f->newInst(o, IT_W, bb, IRFunc::zeroLoc, a, b)); }
    Value op(::Op o, Value a, Value b, int64_t imm) {
        const Value i = f->newInst(o, IT_W, bb, IRFunc::zeroLoc, a, b);
        i->imm = imm;
        return add(i);
    }
    Value fop(::Op o, Value a, Value b, u8 ty = IT_F64) { return add(f->newInst(o, ty, bb, IRFunc::zeroLoc, a, b)); }
    Value funary(::Op o, Value a, u8 ty = IT_F64) { return add(f->newInst(o, ty, bb, IRFunc::zeroLoc, a)); }
    Value fround(Value a, FRoundMode mode, u8 ty = IT_F64) {
        const Value i = f->newInst(::Op::FRound, ty, bb, IRFunc::zeroLoc, a);
        i->imm = mode;
        return add(i);
    }
    Value fcmp(::Op o, Value a, Value b) { return add(f->newInst(o, IT_W, bb, IRFunc::zeroLoc, a, b)); }
    Value itof(Value a, u8 ty = IT_F64) {
        const Value i = f->newInst(::Op::IToF, ty, bb, IRFunc::zeroLoc, a);
        i->sign = true;
        return add(i);
    }
    Value ftoi(Value a, uint32_t bytes) {
        const Value i = f->newInst(::Op::FToI, IT_W, bb, IRFunc::zeroLoc, a);
        i->sign = true;
        i->size = static_cast<u8>(bytes);
        return add(i);
    }
    Value fconv(u8 ty, Value a) { return add(f->newInst(::Op::FConv, ty, bb, IRFunc::zeroLoc, a)); }
    Value bitcast(u8 ty, Value a) { return add(f->newInst(::Op::Bitcast, ty, bb, IRFunc::zeroLoc, a)); }
    // any: the address may be one that does not fit the size
    Value fload(uint32_t bytes, Value address, bool any = false) {
        const Value i = f->newInst(::Op::Load, bytes == 4 ? IT_F32 : IT_F64, bb, IRFunc::zeroLoc, address);
        i->size = static_cast<u8>(bytes);
        i->aux = any;
        return add(i);
    }
    void fstore(uint32_t bytes, Value address, Value v, bool any = false) {
        const Value i = f->newInst(::Op::Store, IT_VOID, bb, IRFunc::zeroLoc, address, v);
        i->size = static_cast<u8>(bytes);
        i->aux = any;
        add(i);
    }
    Value select(Value k, Value a, Value b) { return add(f->newInst(::Op::Select, IT_W, bb, IRFunc::zeroLoc, k, a, b)); }

    // The low bytes of v, extended
    Value zext(Value v, uint32_t bytes) {
        if (bytes == 8) return v;
        if (v->op == ::Op::Const) {
            const uint32_t mask = bytes == 1 ? 0xFFu : bytes == 2 ? 0xFFFFu : 0xFFFFFFFFu;
            const uint64_t raw = static_cast<uint64_t>(v->imm);
            const uint64_t masked = raw & mask;
            if (wide ? raw == masked : (bytes == 4 || (raw & 0xFFFFFFFFull) == masked)) return v;
            return c(static_cast<uint32_t>(masked));
        }
        if (bytes == 4) {
            if (!wide) return v;
            if ((v->op == ::Op::ZExt && v->imm <= 32) || (v->op == ::Op::Load && v->size <= 4 && !v->sign) ||
                (v->op == ::Op::And && v->args.n >= 2 && v->args[1]->op == ::Op::Const && static_cast<uint64_t>(v->args[1]->imm) <= 0xFFFFFFFFull) ||
                (v->op == ::Op::ShrL && v->args.n >= 2 && v->args[1]->op == ::Op::Const && v->args[1]->imm >= 32 && v->args[1]->imm < 64) ||
                (v->op >= ::Op::Eq && v->op <= ::Op::LeU) ||
                ((v->op == ::Op::RotL || v->op == ::Op::RotR || v->op == ::Op::Bswap || v->op == ::Op::Clz || v->op == ::Op::Ctz || v->op == ::Op::Popcnt) && v->imm <= 32))
                return v;
            return op(::Op::ZExt, v, 32);
        }
        const uint32_t mask = bytes == 1 ? 0xFFu : 0xFFFFu;
        if ((v->op == ::Op::Load && v->size <= bytes && !v->sign) ||
            (v->op == ::Op::And && v->args.n >= 2 && v->args[1]->op == ::Op::Const && static_cast<uint64_t>(v->args[1]->imm) <= mask) ||
            (v->op >= ::Op::Eq && v->op <= ::Op::LeU))
            return v;
        return op(::Op::And, v, c(mask));
    }
    Value sext(Value v, uint32_t bytes) {
        if (bytes == 8 || (bytes == 4 && !wide)) return v;
        return op(::Op::SExt, v, static_cast<int64_t>(bytes) * 8);
    }
    Value sum(Value a, Value b, uint32_t bytes = 4) { return zext(op(::Op::Add, a, b), bytes); }
    Value flip(Value k) { return op(::Op::Xor, k, c(1)); }

    Value at(Value base, uint32_t offset) { return offset ? op(::Op::Add, base, word(static_cast<intptr_t>(offset))) : base; }
    Value slot(uint32_t bytes, uint32_t align) {
        const u32 idx = f->slots.n;
        f->slots.push(Slot{bytes, align});
        const Value i = f->newInst(::Op::Slot, IT_W, bb);
        i->imm = idx;
        return add(i);
    }
    Value load(uint32_t bytes, Value address, bool any = false) {
        const Value i = f->newInst(::Op::Load, IT_W, bb, IRFunc::zeroLoc, address);
        i->size = static_cast<u8>(bytes);
        i->aux = any;
        return add(i);
    }
    void store(uint32_t bytes, Value address, Value v, bool any = false) {
        const Value i = f->newInst(::Op::Store, IT_VOID, bb, IRFunc::zeroLoc, address, v);
        i->size = static_cast<u8>(bytes);
        i->aux = any;
        add(i);
    }
    Value load_trap(uint32_t bytes, Value address, Block* handler_bb) {
        const Value i = f->newInst(::Op::LoadTrap, IT_W, bb, IRFunc::zeroLoc, address);
        i->size = static_cast<u8>(bytes);
        i->tgt[0] = handler_bb;
        f->hasTraps = true;
        return add(i);
    }
    void store_trap(uint32_t bytes, Value address, Value v, Block* handler_bb) {
        const Value i = f->newInst(::Op::StoreTrap, IT_VOID, bb, IRFunc::zeroLoc, address, v);
        i->size = static_cast<u8>(bytes);
        i->tgt[0] = handler_bb;
        f->hasTraps = true;
        add(i);
    }
    Value op3(::Op o, Value a, Value b, Value c_val) {
        return add(f->newInst(o, IT_W, bb, IRFunc::zeroLoc, a, b, c_val));
    }

    // Vectors of 16 bytes. Big-endian hosts have the lanes of little-endian ones from the end on, the first lane last.
    static constexpr bool kFromEnd = abi::is_big_endian();
    static constexpr uint32_t lane_of(uint32_t lane, uint32_t bytes) { return kFromEnd ? 16u / bytes - 1u - lane : lane; }
    Value vload(u8 ty, Value address, bool aligned = false) {
        const u32 lb = laneBytes(ty);
        const Value i = f->newInst(::Op::VLoad, ty, bb, IRFunc::zeroLoc, address, c(16u / lb));
        i->size = static_cast<u8>(lb);
        i->aux = aligned ? 2 : 0;
        return add(i);
    }
    void vstore(u8 ty, Value address, Value v, bool aligned = false) {
        const u32 lb = laneBytes(ty);
        const Value i = f->newInst(::Op::VStore, IT_VOID, bb, IRFunc::zeroLoc, address, v, c(16u / lb));
        i->size = static_cast<u8>(lb);
        i->aux = aligned ? 2 : 0;
        add(i);
    }
    Value vop(::Op o, u8 ty, Value a, Value b) { return add(f->newInst(o, ty, bb, IRFunc::zeroLoc, a, b)); }
    Value vunary(::Op o, u8 ty, Value a, int64_t imm = 0) {
        const Value i = f->newInst(o, ty, bb, IRFunc::zeroLoc, a);
        i->imm = imm;
        return add(i);
    }
    Value vselect(u8 ty, Value mask, Value a, Value b) { return add(f->newInst(::Op::Select, ty, bb, IRFunc::zeroLoc, mask, a, b)); }
    Value vsplat(u8 ty, Value scalar) { return vunary(::Op::VSplat, ty, scalar); }
    Value vswap(u8 ty, Value v) { return vunary(::Op::VSwap, ty, v); }
    Value vall(Value mask) { return add(f->newInst(::Op::VAll, IT_W, bb, IRFunc::zeroLoc, mask)); }
    Value vmask(Value v) {
        const Value i = f->newInst(::Op::VMask, IT_W, bb, IRFunc::zeroLoc, v);
        i->imm = kFromEnd;
        return add(i);
    }
    Value vconvert(::Op o, u8 ty, Value v) { // between signed integers and floats
        const Value i = f->newInst(o, ty, bb, IRFunc::zeroLoc, v);
        i->sign = true;
        return add(i);
    }
    Value vzip(u8 ty, Value a, Value b, uint32_t kind) { // kind: that of Op::VZip
        const Value i = f->newInst(::Op::VZip, ty, bb, IRFunc::zeroLoc, kFromEnd ? b : a, kFromEnd ? a : b);
        i->imm = kind ^ (kFromEnd ? 1u : 0u);
        return add(i);
    }
    Value vshuffle(Value v, uint32_t from) { // two bits for each of four lanes
        uint32_t imm = 0;
        for (uint32_t lane = 0; lane < 4; ++lane) imm |= lane_of(from >> 2u * lane & 3u, 4) << 2u * lane_of(lane, 4);
        return vunary(::Op::VShuffle, IT_V32, v, imm);
    }
    Value vbyte_shift(Value v, uint32_t count, bool left) { return vunary(left != kFromEnd ? ::Op::VByteShiftL : ::Op::VByteShiftR, IT_V32, v, count); }
    Value vinsert(u8 ty, Value v, Value scalar, uint32_t lane, uint32_t bytes) {
        const Value i = f->newInst(::Op::VInsertLane, ty, bb, IRFunc::zeroLoc, v, scalar);
        i->size = static_cast<u8>(bytes);
        i->imm = lane_of(lane, bytes);
        return add(i);
    }
    Value vextract(Value v, uint32_t lane, uint32_t bytes) {
        const Value i = f->newInst(::Op::VExtract, IT_W, bb, IRFunc::zeroLoc, v);
        i->size = static_cast<u8>(bytes);
        i->imm = lane_of(lane, bytes);
        return add(i);
    }

    Value call(uint32_t function, std::initializer_list<Value> args, bool result) {
        const Value i = f->newInst(::Op::Call, result ? IT_W : IT_VOID, bb);
        i->imm = function;
        for (const Value a : args) addArg(i, a);
        return add(i);
    }
    void tail_call(uint32_t function, std::initializer_list<Value> args) {
        const Value i = f->newInst(::Op::Call, IT_VOID, bb);
        i->imm = function;
        i->aux |= CALL_TAIL;
        for (const Value a : args) addArg(i, a);
        add(i);
        ret();
    }
    void tail_call_ind(uint32_t sig, Value fn, Value arg) {
        const Value i = f->newInst(::Op::CallInd, IT_VOID, bb);
        i->imm = sig;
        i->aux |= CALL_TAIL;
        addArg(i, fn), addArg(i, arg);
        add(i);
        ret();
    }
    void tail_call_ind(uint32_t sig, Value fn, std::initializer_list<Value> args) {
        const Value i = f->newInst(::Op::CallInd, IT_VOID, bb);
        i->imm = sig;
        i->aux |= CALL_TAIL;
        addArg(i, fn);
        for (const Value a : args) addArg(i, a);
        add(i);
        ret();
    }

    Block* block() { return f->newBlock(nullptr); }
    void link(Block* to) {
        bb->succs.push(to);
        to->preds.push(bb);
    }
    void br(Block* to) {
        const Value i = f->newInst(::Op::Br, IT_VOID, bb);
        i->tgt[0] = to;
        add(i);
        link(to);
    }
    void patch_jmp(Block* fallback, uint32_t tag) {
        irEmitPatchJmp(f, bb, fallback, tag);
    }
    static constexpr uint32_t kUnknown = 0, kNever = 1, kUnlikely = 2, kLikely = 1000, kAlways = 1001; // aux of CondBr: 1 + the probability in 1/1000
    void br(Value k, Block* yes, Block* no, uint32_t probability = kUnknown) {
        const Value i = f->newInst(::Op::CondBr, IT_VOID, bb, IRFunc::zeroLoc, k);
        i->tgt[0] = yes, i->tgt[1] = no;
        i->aux = probability;
        add(i);
        link(yes), link(no);
    }
    void ret() { add(f->newInst(::Op::Ret, IT_VOID, bb)); }
};

} // namespace vrtl
