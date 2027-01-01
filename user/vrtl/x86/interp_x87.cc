// vrtl: the x87 instructions in the interpreter
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "interp.h"

#include "machine.h"
#include "x86_alu.h"

namespace vrtl {

using namespace hw;

bool Interpreter::step_x87(const Insn& in) {
    if (!_machine.vm().software()) return false;
    const uint32_t op = in.op;
    const uint64_t next = _g.rip + in.len;
    const bool waits = op == 0x9B || X87::waits(op, in.mod != 3, in.reg & 7u, in.rm & 7u);
    if (waits && (_g.cr0 & kCr0Ne) && _x87.unmasked_error()) return raise_fault(kVecMf);
    if (op == 0x9B) { // FWAIT / WAIT
        if (_x87.unmasked_error()) {
            _machine.fpu_error();
            _last = true;
        }
        _g.rip = next;
        return true;
    }
    const uint32_t reg = in.reg & 7u, rm = in.rm & 7u;
    const bool pending = _x87.unmasked_error(), control = in.mod != 3 && (op == 0xD9 || op == 0xDD) && reg >= 4;
    auto addr = [&](uint32_t bytes, bool write) { return linear(in.seg, offset(in), bytes, write); };
    if (in.mod == 3) {
        if (reg < 4 && (op == 0xDA || op == 0xDB)) { // FCMOVB, E, BE, U and their opposites
            constexpr uint32_t kCc[] = {0x2, 0x4, 0x6, 0xA};
            if (Alu{_g.rflags, 4}.condition(kCc[reg] | (op & 1u))) _x87.copy(0, rm);
        } else if ((op == 0xDB || op == 0xDF) && (reg == 5 || reg == 6)) { // FUCOMI, FCOMI, FUCOMIP, FCOMIP
            if (const uint32_t fl = _x87.compare_flags(rm, reg == 5); fl != X87::kNoFlags) {
                _g.rflags = (_g.rflags & ~uint64_t{kEflagsZf | kEflagsPf | kEflagsCf | kEflagsOf | kEflagsSf | kEflagsAf}) | fl;
                if (op == 0xDF) _x87.pop();
            }
        } else if (op == 0xDF && reg == 4 && rm == 0) { // FNSTSW AX
            set_reg(0, 2, true, _x87.sw);
        } else if (!_x87.execute(op, reg, rm)) {
            return false;
        }
    } else if (const uint32_t n = X87::loads(op, reg)) {
        const uint64_t va = addr(n, false);
        X87::Operand v{load(va, n < 8 ? n : 8), 0};
        if (n > 8) v.high = static_cast<uint16_t>(load(va + 8, 2));
        if (!_ok) return false;
        _x87.load(op, reg, v);
    } else if (const uint32_t m = X87::stores(op, reg)) {
        const X87::Operand v = _x87.store(op, reg);
        if (!_x87.refused()) {
            const uint64_t va = addr(m, true);
            store(va, m < 8 ? m : 8, v.low);
            if (m > 8) store(va + 8, 2, v.high);
            if (!_ok) return false;
        }
        _x87.stored(op, reg);
    } else if (op == 0xD9 && reg == 5) { // FLDCW
        const uint16_t cw = static_cast<uint16_t>(load(addr(2, false), 2));
        if (!_ok) return false;
        _x87.cw = cw;
    } else if ((op == 0xD9 || op == 0xDD) && reg == 7) { // FNSTCW, FNSTSW
        store(addr(2, true), 2, op == 0xD9 ? _x87.cw : _x87.sw);
    } else if ((op == 0xD9 || op == 0xDD) && (reg == 4 || reg == 6)) { // FLDENV, FRSTOR, FNSTENV, FNSAVE
        const uint32_t stride = in.size == 2 ? 2u : 4u, env = stride * 7u, registers = op == 0xDD ? 8u : 0u;
        const uint64_t va = addr(env + registers * 10u, reg == 6);
        if (reg == 4) {
            X87 x = _x87;
            x.cw = static_cast<uint16_t>(load(va, 2));
            x.sw = static_cast<uint16_t>(load(va + stride, 2));
            const uint16_t tags = static_cast<uint16_t>(load(va + stride * 2u, 2));
            for (uint32_t i = 0; i < registers; ++i) {
                const uint64_t at = va + env + i * 10u;
                x.set(i, {load(at, 8), static_cast<uint16_t>(load(at + 8, 2))});
            }
            if (!_ok) return false;
            x.set_tags(tags), x.unseen = 1;
            _x87 = x;
        } else {
            for (uint32_t i = 0; i < env; i += 2) store(va + i, 2, 0);
            if (stride == 4 && (_g.cr0 & kCr0Pe)) store(va + 12, 4, _x87.error_ip);
            store(va, 2, _x87.cw);
            store(va + stride, 2, _x87.sw);
            store(va + stride * 2u, 2, _x87.tags());
            for (uint32_t i = 0; i < registers; ++i) {
                const F80 v = _x87.contents(_x87.phys(i));
                store(va + env + i * 10u, 8, v.sig);
                store(va + env + i * 10u + 8, 2, v.se);
            }
            if (!_ok) return false;
            if (registers) _x87.reset();
            else _x87.cw |= 0x3Fu;
        }
    } else {
        return false;
    }
    if (!pending && !control && _x87.unmasked_error()) _x87.error_ip = static_cast<uint32_t>(_g.rip);
    _g.rip = next;
    return _ok;
}

} // namespace vrtl
