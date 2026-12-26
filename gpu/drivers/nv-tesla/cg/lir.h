// G80 code generator internal representation: pre-encoded long instructions with virtual register slots
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/vec.h"
#include "drivers/nv-common/cg_lir.h"
#include "drivers/nv-tesla/cg/g80.h"
#include "drivers/nv-tesla/cg/g80_cg.h"

namespace fb::nvt::cg {

using gpu::Vec;
using g80::Insn;
using nv_cg::kNoV;
using nv_cg::kSlots;
using nv_cg::VReg;
using nv_cg::Interval;
using nv_cg::Live;
using nv_cg::sort_idx;
using nv_cg::for_uses;
using nv_cg::for_defs;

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

using Lir = nv_cg::LirBase<LInst, Insn, Kind>;

inline bool ends_block(Kind k) { return k == Kind::kBra || k == Kind::kBrk || k == Kind::kExit; }

const char* liveness(const Lir& L, Live& lv);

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
// peep.cc: issue independent fragment texture reads ahead of multiply/add chains
void early_tex(Lir& L);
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
