// G80 code generator internal representation: pre-encoded long instructions with virtual register slots
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/vec.h"
#include "drivers/nv-tesla/cg/g80.h"
#include "drivers/nv-tesla/cg/g80_cg.h"

namespace fb::nvt::cg {

using gpu::Vec;
using g80::Insn;

inline constexpr uint32_t kNoV = 0xffffffffu;
inline constexpr unsigned kSlots = 4;
inline constexpr uint8_t kSlotPos[kSlots] = {g80::kPosD, g80::kPosA, g80::kPosB, g80::kPosC};

enum class Kind : uint8_t {
    kNormal,
    kLabel,  // pseudo, no code; target = label id
    kBra,    // target = label
    kJoinAt, // pushes the reconvergence point target (falls through)
    kPreBrk, // pushes the loop exit target (falls through)
    kBrk,    // CFG successor = target (loop exit label)
    kExit,   // nop with the exit flag
};

struct Ref {
    uint32_t v = kNoV; // virtual register
    uint8_t sub = 0;   // component within a register tuple
    uint8_t half = 0;  // 1 / 2: the low / high 16-bit half register of it (field 2 * reg + 1 for high)
};

struct LInst {
    Insn bits = 0;           // encoding with zero register fields for the slots in use
    Ref slot[kSlots];        // registers ORed into kSlotPos after allocation
    uint8_t defs = 0;        // bit per slot that is written
    Kind kind = Kind::kNormal;
    bool partial = false;    // writes only some lanes or components: the def also reads the old value
    uint32_t target = 0;     // label id
    uint32_t imp_off = 0, imp_n = 0; // implicit uses in Lir::imp (exit keeps FP outputs alive)
    // in the long immediate form (word 0 & 3 == 1, word 1 & 3 == 3) these bits belong to the immediate
    [[nodiscard]] bool predicated() const {
        return kind != Kind::kLabel && !((bits & 3) == 1 && ((bits >> 32) & 3) == 3) && g80::predicated(bits) &&
               ((bits >> 39) & 0x1f) != 0;
    }
};

struct VReg {
    uint8_t size = 1;      // consecutive registers
    int8_t fixed = -1;     // precolored register
    bool nospill = false;  // spill temporaries and precolored registers
};

struct Lir {
    Vec<LInst> code;
    Vec<VReg> vregs;
    Vec<uint32_t> imp;
    uint32_t labels = 0;
    uint32_t local_bytes = 0; // temp arrays; spill slots are appended by the allocator

    uint32_t vreg(uint8_t size = 1) {
        VReg r;
        r.size = size;
        vregs.push(r);
        return static_cast<uint32_t>(vregs.size() - 1);
    }
    uint32_t fixed(uint8_t phys) {
        VReg r;
        r.fixed = static_cast<int8_t>(phys), r.nospill = true;
        vregs.push(r);
        return static_cast<uint32_t>(vregs.size() - 1);
    }
    uint32_t label() { return labels++; }
    LInst& put(Insn bits, Kind k = Kind::kNormal, uint32_t target = 0) {
        LInst i;
        i.bits = bits, i.kind = k, i.target = target;
        if (!code.push(i)) return sink_ = i; // failed() reports it
        return code.back();
    }
    void place(uint32_t l) { put(0, Kind::kLabel, l); }
    [[nodiscard]] bool failed() const { return code.failed() || vregs.failed() || imp.failed(); }

private:
    LInst sink_;
};

inline bool ends_block(Kind k) { return k == Kind::kBra || k == Kind::kBrk || k == Kind::kExit; }

// Per instruction uses and defs (whole vregs; tuples are one unit); partial and predicated defs also read
template <class F> void for_uses(const Lir& L, const LInst& in, F f) {
    for (unsigned s = 0; s < kSlots; ++s) {
        if (in.slot[s].v == kNoV) continue;
        const bool def = (in.defs >> s) & 1;
        if (!def || in.partial || in.predicated()) f(in.slot[s].v);
    }
    for (uint32_t k = 0; k < in.imp_n; ++k) f(L.imp[in.imp_off + k]);
}
template <class F> void for_defs(const LInst& in, F f) {
    for (unsigned s = 0; s < kSlots; ++s)
        if (in.slot[s].v != kNoV && ((in.defs >> s) & 1)) f(in.slot[s].v);
}

// Blocks and per vreg block liveness (bitsets of words per block)
struct Live {
    Vec<uint32_t> bstart; // block first instructions, plus the code size
    Vec<uint32_t> lin, lout;
    size_t nb = 0, words = 0;
};

const char* liveness(const Lir& L, Live& lv);

// Heap sort of indices by key (no allocation)
template <class Key> void sort_idx(uint32_t* a, size_t n, Key key) {
    auto sift = [&](size_t i, size_t m) {
        for (;;) {
            size_t c = 2 * i + 1;
            if (c >= m) return;
            if (c + 1 < m && key(a[c]) < key(a[c + 1])) ++c;
            if (!(key(a[i]) < key(a[c]))) return;
            const uint32_t t = a[i];
            a[i] = a[c], a[c] = t, i = c;
        }
    };
    for (size_t i = n / 2; i-- > 0;) sift(i, n);
    for (size_t m = n; m > 1; --m) {
        const uint32_t t = a[0];
        a[0] = a[m - 1], a[m - 1] = t;
        sift(0, m - 1);
    }
}

// isel.cc: IR to LIR, fills the program state
const char* select(const gpu::shader::Module& m, const G80Options& o, Lir& L, G80Program& p);
// peep.cc: copies of a register the block set to zero read $r63 instead
const char* zero_copies(Lir& L);
// peep.cc: side effect free instructions whose result is never read go
const char* drop_dead(Lir& L);
// peep.cc: constants loaded inside loops are loaded once in front of them
const char* hoist_consts(Lir& L);
// peep.cc: constants loaded again in a block read the register of the first load
const char* same_consts(Lir& L);
// peep.cc: moves repeating an earlier move of the block whose registers are unchanged go
const char* same_moves(Lir& L);
// peep.cc: word stores to l[] in one block merge into b64 / b128 stores of register tuples
const char* vector_stores(Lir& L);
const char* vector_loads(Lir& L);
// peep.cc: copies into and out of texture tuples fold into the defs and uses of their values
const char* tuple_moves(Lir& L, bool results);
// peep.cc: small IF / ELSE arms become predicated instructions
const char* if_convert(Lir& L);
// peep.cc: compares feeding only a $c test write the $c register themselves
const char* fuse_conditions(Lir& L);
// peep.cc: VP results computed right before their o[] store are written to o[] by the computing instruction
const char* fuse_outputs(Lir& L);
// ra.cc: scalar moves between vregs with disjoint live ranges vanish (one vreg for both)
const char* coalesce(Lir& L, bool into_fixed);
// ra.cc: liveness based linear scan allocation with spilling; returns per vreg registers in phys
const char* allocate(Lir& L, uint32_t max_gprs, Vec<uint8_t>& phys, uint32_t& gprs, uint32_t& spills);
// emit.cc: final instruction words and the relocation list
const char* encode(const Lir& L, const Vec<uint8_t>& phys, Vec<uint32_t>& out, Vec<G80Reloc>& relocs, uint32_t& insns);

} // namespace fb::nvt::cg
