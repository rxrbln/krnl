// Intel shader compiler internals: EU instructions with virtual GRF operands
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/intel-xe/eu/cg.h"
#include "drivers/intel-xe/eu/gen.h"

namespace fb::xe::eu::cg {

using gpu::Vec;

inline constexpr uint32_t kNoV = 0xffffffffu;

inline constexpr uint32_t kFirstGrf = 2;          // g0 and g1 hold thread state for the whole program
inline constexpr uint32_t kMaxScratch = 2u << 20; // bytes per thread
inline uint32_t max_cs_threads(const CgOptions& o) {
    return o.cs_threads ? o.cs_threads : o.gen && o.gen->verx10 < 70 ? kMaxCsThreads6 : kMaxCsThreads;
}

// Sets of channels that a thread runs one after the other: more than one where the threads of Gfx6 are too few for a workgroup
inline uint32_t cs_sets(const gpu::shader::Module& m, const CgOptions& o, uint32_t simd) {
    const uint32_t all = simd * max_cs_threads(o), n = m.local_size[0] * m.local_size[1] * m.local_size[2];
    return o.gen && o.gen->verx10 < 70 ? (n + all - 1) / all : 1;
}

// Virtual register of size GRFs. Payloads and responses of messages need consecutive registers; a message that ends the
// thread must be sourced from g112 and up. Before Gfx7 payloads are in message registers, which cannot be read.
enum class RegKind : uint8_t { kValue, kPayload, kLastPayload, kResponse };
struct VReg {
    uint8_t size = 1;
    RegKind kind = RegKind::kValue;
};

// One EU instruction; the nr of an operand with a virtual register counts GRFs from its start until allocation.
// GRFs NoMask instructions write or read are written by NoMask instructions only, values of f0.0 stay in their block.
struct VInst {
    Inst i;
    uint32_t vd = kNoV, vs[3] = {kNoV, kNoV, kNoV};
    bool partial = false; // leaves parts of the GRFs it writes unchanged whatever the channel mask: the def also reads
    uint8_t order = 0;    // kOrder*: place among the memory accesses of compute shaders
};
inline constexpr uint8_t kOrderRead = 1, kOrderWrite = 2; // reads pass each other, nothing passes a write or barrier
bool def_reads(const VInst& v);
const char* blocks_of(const Vec<VInst>& code, Vec<CfgBlock>& bl, Vec<CfgEdge>& edges, Vec<uint32_t>& block_of);

// Graph colouring allocation of the virtual registers, values to GRFs below hi. Thread payload registers below payload
// are free after their last use; entry-live registers are zeroed. Values that find no register live in scratch memory,
// appended to scratch (spill). kNoRoom when the thread payload leaves no registers to spill with.
const char* allocate(Vec<VInst>& code, const Vec<VReg>& regs, uint32_t payload, uint32_t hi, bool spill, uint32_t& scratch,
                     uint32_t& spilled, const Gen& g);
inline constexpr const char kPressure[] = "out of registers"; // without spill
inline constexpr const char kNoRoom[] = "thread payload leaves too few registers";

struct Spill {
    static constexpr uint32_t kEntries = 5; // three sources, a destination and one to keep
    static constexpr uint32_t kMrfs = 3;    // message registers of a header and the data
    // Entries, the message header, and the data of a write behind it where messages have a single payload; Gfx12.5 keeps
    // the byte offsets of 16 lanes behind them
    static constexpr uint32_t regs(uint32_t unit, const Gen& g) {
        return (kEntries + (g.mrfs ? 0 : g.split_send ? 1 : 2)) * unit + (g.scratch_lsc ? 2 : 0);
    }
    uint32_t unit = 1, first = 0;  // entry size, first register of the cache
    uint32_t base = 0, bytes = 0;  // scratch area
    Vec<uint32_t> slot;            // byte offset per register, kNoV when it has a GRF
};
const char* insert_spills(Vec<VInst>& code, const Vec<VReg>& regs, const Spill& sp, const Gen& g);

// Copy and immediate propagation, redundant compares, bit field combining and dead code (opt.cc). With in_place, values
// returned by messages are used and values sent are computed in place, which fixed message registers do not allow.
const char* optimize(Vec<VInst>& code, Vec<VReg>& regs, uint32_t payload, uint32_t simd, bool in_place, const Gen& g);
// Operations on doubles the hardware has (double_bit() of each); lower_doubles() makes the others of them (fp64.cc).
uint32_t native_doubles(const Gen& g);
float start_error(const Gen& g); // largest relative error of INV, RSQ and SQRT, for lower_doubles()
inline constexpr uint32_t kDoubleDenormals = 1u << 6, kHalfDenormals = 1u << 10; // cr0.0 (SKL vol 7, ICL vol 9)
Inst keep_denormals(uint32_t bits); // first instruction of programs on doubles in stages whose state has no such bit, or on HF
// Immediates of instructions that take none, and all doubles become scalars of registers written at the start of the program.
const char* lower_constants(Vec<VInst>& code, Vec<VReg>& regs, const Gen& g = gfx12());
// Reorders each basic block for latency while the registers in use stay below limit (sched.cc).
const char* schedule(Vec<VInst>& code, const Vec<VReg>& regs, uint32_t payload, uint32_t limit, const Gen& g);

// CS on Gfx6: the scratch memory of the thread in g0, for programs that use it (compute60.cc). thread: GRF of CsThread6
const char* cs6_scratch(Vec<Inst>& prog, uint32_t thread);

// Doubles as 32-bit code for hardware without them, before compile_width() and once for both widths (cg.cc).
const char* integer_doubles(const gpu::shader::Module& m, gpu::shader::Module& out);

// Rewrites instructions to the forms older generations have, with align16 operands for 3 sources (legalize.cc).
const char* legalize(Vec<Inst>& prog, const Gen& g);

// One dispatch width of compile(), returning the final instruction list (after scoreboard lowering) for host tests.
const char* compile_width(const gpu::shader::Module& m, const CgOptions& o, uint32_t simd, Program& p, Vec<Inst>* list,
                          bool spill = true);

} // namespace fb::xe::eu::cg
