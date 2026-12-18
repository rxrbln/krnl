// Utgard geometry processor instruction encoding and register forwarding
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"

namespace fb::gp {

enum class File { kNone, kReg, kAttr, kUniform, kVarying };
struct Ref {
    File file = File::kNone;
    unsigned index = 0, lane = 0;
    bool operator==(const Ref&) const = default;
};

constexpr Ref attr(unsigned i, unsigned lane = 0) { return {File::kAttr, i, lane}; }
constexpr Ref reg(unsigned i, unsigned lane = 0) { return {File::kReg, i, lane}; }
constexpr Ref uniform(unsigned i, unsigned lane = 0) { return {File::kUniform, i, lane}; }
constexpr Ref varying(unsigned i, unsigned lane = 0) { return {File::kVarying, i, lane}; }

enum class Op { kMov, kNeg, kAdd, kSub, kMul, kMin, kMax, kGe, kLt, kFloor, kSign, kSelect, kRcp, kRsq, kExp2, kLog2 };

// Field positions and ALU selectors from Mesa's Lima GP ISA description
// (src/gallium/drivers/lima/ir/gp/codegen.h). Encode explicitly so the
// instruction stream has the same layout on all hosts.
struct Instruction {
    static constexpr unsigned kUnused = 21, kIdentity = 22, kNoStore = 7;
    unsigned mul[4] = {kUnused, kUnused, kUnused, kUnused};
    unsigned acc[4] = {kUnused, kUnused, kUnused, kUnused};
    unsigned neg_mul = 0, neg_acc = 0, mul_op = 0, acc_op = 0;
    unsigned complex_op = 0, complex_src = kUnused, pass_op = 2, pass_src = kUnused;
    unsigned load = 0, bank0 = 0, bank1 = 0;
    bool used_load = false, used_bank0 = false, used_bank1 = false;
    unsigned store[4] = {kNoStore, kNoStore, kNoStore, kNoStore};
    unsigned target[2]{};

    // One uniform and two register ports. Only port zero fetches attributes.
    unsigned read(Ref r) {
        if (r.file == File::kUniform) {
            if (used_load && load != r.index) return kUnused;
            used_load = true;
            load = r.index;
            return 12 + r.lane;
        }
        if (r.file == File::kReg && (!used_bank1 || bank1 == r.index)) {
            used_bank1 = true;
            bank1 = r.index;
            return 4 + r.lane;
        }
        const unsigned id = r.index | (r.file == File::kAttr ? 16u : 0u);
        if (used_bank0 && bank0 != id) return kUnused;
        used_bank0 = true;
        bank0 = id;
        return r.lane;
    }

    void write(Ref dst, unsigned unit) {
        target[dst.lane / 2] = dst.index | (dst.file == File::kVarying ? 16u : 0u);
        store[dst.lane] = unit;
    }

    void encode(uint32_t* w) const {
        w[0] = abi::cpu_to_le32(mul[0] | (mul[1] << 5) | (mul[2] << 10) | (mul[3] << 15) |
                                (neg_mul << 20) | (acc[0] << 22) | (acc[1] << 27));
        w[1] = abi::cpu_to_le32(acc[2] | (acc[3] << 5) | (neg_acc << 10) | (load << 14) |
                                (7u << 23) | (bank0 << 26) | (bank1 << 31));
        w[2] = abi::cpu_to_le32((bank1 >> 1) | (store[0] << 7) | (store[1] << 10) | (store[2] << 13) |
                                (store[3] << 16) | (acc_op << 19) | (complex_op << 22) |
                                (target[0] << 26) | (target[1] << 31));
        w[3] = abi::cpu_to_le32((target[1] >> 1) | (mul_op << 4) | (pass_op << 7) |
                                (complex_src << 10) | (pass_src << 15));
    }
};

struct Program {
    static constexpr unsigned kLimit = 512;
    uint32_t words[kLimit][4];
    unsigned count = 0, prefetch = 0;

    bool copy4(Ref dst, Ref src) {
        if (dst.lane || src.lane || !writable(dst) || !readable(src)) return false;
        Instruction i;
        // A register vector may have a mix of pending and committed lanes.
        if (src.file == File::kReg) {
            for (unsigned k = 0; k < 4; ++k) {
                src.lane = dst.lane = k;
                if (!emit(Op::kMov, dst, src)) return false;
            }
            return true;
        }
        const unsigned base = i.read(src);
        // Two multiplier identities and two additions of negative zero.
        for (unsigned n = 0; n < 2; ++n) {
            i.mul[n * 2] = base + n;
            i.mul[n * 2 + 1] = Instruction::kIdentity;
            i.acc[n * 2] = base + 2 + n;
            i.acc[n * 2 + 1] = Instruction::kIdentity;
            i.store[n] = 2 + n;
            i.store[n + 2] = n;
            i.target[n] = dst.index | (dst.file == File::kVarying ? 16u : 0u);
        }
        i.neg_acc = 10;
        return issue(i);
    }

    // kSelect takes (condition, if_true, if_false), using GP floating-point flags.
    bool emit(Op op, Ref dst, Ref a, Ref b = {}, Ref c = {}) {
        const unsigned arity = op == Op::kSelect ? 3 : op >= Op::kAdd && op <= Op::kLt ? 2 : 1;
        if (!writable(dst) || !readable(a) || (arity > 1 && !readable(b)) || (arity > 2 && !readable(c))) return false;
        const Ref operands[] = {a, b, c};
        unsigned src[3]{}, staged[3]{};
        Instruction i;
        // An operand that needs an occupied port can be moved through
        // the pass unit in either of the preceding two instructions.
        for (unsigned k = 0; k < arity; ++k) {
            if (staged[k]) src[k] = staged[k] == count ? 20 : 23;
            else src[k] = source(i, operands[k]);
            if (src[k] == Instruction::kUnused) {
                Instruction move;
                move.pass_src = source(move, operands[k]);
                if (!issue(move)) return false;
                staged[k] = count;
                i = {};
                k = ~0u;
            }
        }
        switch (op) {
        case Op::kMov:
        case Op::kNeg:
        case Op::kMul:
            i.mul[0] = src[0];
            i.mul[1] = op == Op::kMul ? src[1] : Instruction::kIdentity;
            i.neg_mul = op == Op::kNeg;
            i.write(dst, 2);
            break;
        case Op::kSelect:
            i.mul_op = 4;
            i.mul[0] = src[2];
            i.mul[1] = src[0];
            i.mul[2] = src[1];
            i.write(dst, 2);
            break;
        case Op::kAdd:
        case Op::kSub:
        case Op::kMin:
        case Op::kMax:
        case Op::kGe:
        case Op::kLt:
        case Op::kFloor:
        case Op::kSign:
            i.acc_op = op == Op::kFloor ? 1 : op == Op::kSign ? 2 : op == Op::kGe ? 4 :
                       op == Op::kLt ? 5 : op == Op::kMin ? 6 : op == Op::kMax ? 7 : 0;
            i.acc[0] = src[0];
            i.acc[1] = src[1];
            i.neg_acc = op == Op::kSub ? 2 : 0;
            i.write(dst, 0);
            break;
        case Op::kRsq:
        case Op::kRcp:
        case Op::kExp2:
        case Op::kLog2:
            return complex(i, op, dst, src[0]);
        }
        return issue(i);
    }

private:
    static bool readable(Ref r) {
        return r.lane < 4 && (r.file == File::kUniform ? r.index < 512 :
                              (r.file == File::kReg || r.file == File::kAttr) && r.index < 16);
    }
    static bool writable(Ref r) {
        return r.lane < 4 && (r.file == File::kReg || r.file == File::kVarying) && r.index < 16;
    }
    // A general register write is available three instructions later.
    // Before then use the producing ALU's one- or two-cycle bypass.
    struct Write {
        unsigned cycle = 0, unit = 0;
    } written[64]{};

    unsigned source(Instruction& i, Ref r) const {
        if (r.file == File::kReg) {
            const Write& w = written[r.index * 4 + r.lane];
            if (w.cycle && w.cycle == count) return 16 + w.unit;
            if (w.cycle && w.cycle + 1 == count) return w.unit == 4 ? 23 : 24 + w.unit;
        }
        return i.read(r);
    }

    // The complex unit and the multiplier's complex2 stage consume the
    // same argument. Complex1 combines both results with that argument
    // and takes two cycles, so only the two-cycle MUL0 bypass can read it.
    bool complex(Instruction& i, Op op, Ref dst, unsigned src) {
        if (op == Op::kExp2) {
            i.pass_op = 4;
            i.pass_src = src;
            if (!issue(i)) return false;
            i = {};
            src = 20; // Previous pass.
        }
        i.complex_op = op == Op::kRsq ? 4 : op == Op::kRcp ? 5 : op == Op::kExp2 ? 2 : 3;
        i.mul_op = 3;
        i.complex_src = i.pass_src = i.mul[0] = i.mul[1] = src;
        if (!issue(i)) return false;

        Instruction combine;
        combine.mul_op = 1;
        combine.mul[0] = combine.mul[2] = 22; // Previous complex.
        combine.mul[1] = 18;                  // Previous MUL0.
        combine.mul[3] = 20;                  // Previous pass.
        if (!issue(combine) || !issue({})) return false;
        Instruction result;
        result.pass_op = op == Op::kLog2 ? 5 : 2;
        result.pass_src = 26;
        result.write(dst, 4);
        return issue(result);
    }

    bool issue(const Instruction& i) {
        if (count == kLimit) return false;
        if (i.bank0 & 16u) prefetch = count;
        i.encode(words[count++]);
        for (unsigned k = 0; k < 4; ++k) {
            const unsigned index = i.target[k / 2];
            if (index < 16 && i.store[k] != Instruction::kNoStore)
                written[4 * index + k] = {count, i.store[k]};
        }
        return true;
    }
};

} // namespace fb::gp
