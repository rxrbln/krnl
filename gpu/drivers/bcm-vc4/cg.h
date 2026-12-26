// VideoCore IV shader compiler internals: scalar low-level IR between selection, allocation and scheduling
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/bcm-vc4/compiler.h"
#include "drivers/bcm-vc4/qpu.h"

namespace fb::vc4::cg {

using qpu::AddOp;
using qpu::Cond;
using qpu::MulOp;
using qpu::Pack;
using qpu::Unpack;

inline constexpr uint32_t kNone = ~0u;

struct Opd {
    enum class K : uint8_t {
        kNone, kV, kImm, // virtual register, small immediate index
        kUnif,           // the instruction's Uniform
        kR4, kR5,        // result of the unit before, C coefficient of the varying before
        kPeri,           // peripheral read: address v, file b
        kFifo,           // varying or VPM read: address v, from either file
    } k = K::kNone;
    uint32_t v = 0;
    Unpack up = Unpack::kNone;
    bool b = false;
};
inline Opd vreg(uint32_t v, Unpack u = Unpack::kNone) { return {Opd::K::kV, v, u, false}; }
inline Opd simm(uint8_t i) { return {Opd::K::kImm, i, Unpack::kNone, false}; }
inline Opd r4(Unpack u = Unpack::kNone) { return {Opd::K::kR4, 0, u, false}; }
inline Opd r5() { return {Opd::K::kR5, 0, Unpack::kNone, false}; }
inline Opd peri(uint8_t addr, bool file_b) { return {Opd::K::kPeri, addr, Unpack::kNone, file_b}; }
inline Opd fifo(uint8_t addr) { return {Opd::K::kFifo, addr, Unpack::kNone, false}; }

struct Dst {
    enum class K : uint8_t { kNop, kV, kPeri } k = K::kNop;
    uint32_t v = 0;
    uint8_t file = 0; // kPeri: 0 either, 1 file A, 2 file B
};
inline Dst dvreg(uint32_t v) { return {Dst::K::kV, v, 0}; }
inline Dst dperi(uint8_t w, uint8_t file = 0) { return {Dst::K::kPeri, w, file}; }

enum class Unit : uint8_t {
    kAdd, kMul,
    kMov,  // copies the bits on either unit
    kSat8, // v8adds (aop kV8adds) or v8subs on either unit
};

struct Inst {
    enum class Kind : uint8_t {
        kAlu, kSig,
        kBranch,
        kReset, // points the uniform stream at the block's first word: src[0] is its base address
    } kind = Kind::kAlu;
    Unit unit = Unit::kAdd;
    AddOp aop = AddOp::kNop;
    MulOp mop = MulOp::kNop;
    uint8_t rot = 0; // mul: elements the result moves up
    Dst dst;
    Opd src[2];
    Pack pack = Pack::kNone; // of a file A result, or the colour conversion of kMul
    Cond cond = Cond::kAlways;
    bool sf = false;
    qpu::Sig sig = qpu::Sig::kNone; // kSig
    bool has_unif = false;          // takes u: as an operand, or as the setup of a TMU write
    Uniform u;
    qpu::BrCond bcond = qpu::BrCond::kAlways;
    uint32_t target = kNone;        // block
};

enum VregFlag : uint8_t {
    kFileA = 1,   // register file A: read with an unpack or written with a pack
    kAccOnly = 2, // accumulator: input of a rotation
};
struct VregInfo {
    uint8_t flags = 0;
    int8_t fixed = -1; // Loc::code() of the fragment payload
};

// Blocks are consecutive ranges of code; block b ends where b + 1 starts, a branch is the last instruction
struct Func {
    bool fs = false;
    gpu::Vec<Inst> code;
    gpu::Vec<uint32_t> block_start;
    gpu::Vec<VregInfo> vregs;
    bool threadable = false; // has texture lookups, and no control flow
    uint32_t blocks() const { return static_cast<uint32_t>(block_start.size()); }
    uint32_t block_end(uint32_t b) const {
        return b + 1 < block_start.size() ? block_start[b + 1] : static_cast<uint32_t>(code.size());
    }
};

// Physical register: file A and B of 32 each, then the accumulators r0 - r3. r3 is not allocated: the scheduler moves
// operands through it that collide on a file's read port
struct Loc {
    static constexpr uint8_t kB = 32, kAcc = 64, kScratch = kAcc + 3;
    uint8_t n = kAcc;
    bool a() const { return n < kB; }
    bool b() const { return n >= kB && n < kAcc; }
    bool acc() const { return n >= kAcc; }
};

inline int num_src(const Inst& i) {
    if (i.kind == Inst::Kind::kReset) return 1;
    if (i.kind != Inst::Kind::kAlu) return 0;
    if (i.unit == Unit::kMov || i.rot) return 1;
    if (i.unit == Unit::kAdd && (i.aop == AddOp::kFtoi || i.aop == AddOp::kItof || i.aop == AddOp::kNot || i.aop == AddOp::kClz)) return 1;
    return 2;
}
// The write leaves bits of the old value in place
inline bool keeps_old(const Inst& i) {
    return i.kind == Inst::Kind::kAlu && i.dst.k == Dst::K::kV && (i.cond != Cond::kAlways || (i.pack != Pack::kNone && i.pack != Pack::k8888));
}
// Operands are floats to the unpack units (page 31)
inline bool float_in(const Inst& i) {
    if (i.unit == Unit::kMul) return i.mop == MulOp::kFmul;
    return i.unit == Unit::kAdd && ((i.aop >= AddOp::kFadd && i.aop <= AddOp::kFtoi));
}

// Zero-initialises vregs read before any write on some path, drops dead code; read[v]: v is still read
bool prepare(Func& f, gpu::Vec<uint8_t>& read, const char** why);
// A register for every vreg, with half of the files for two threads
bool allocate(const Func& f, bool threaded, gpu::Vec<Loc>& loc, const char** why);
// Resolves operands that collide on a read port, schedules, encodes and orders the uniforms
bool schedule(Func& f, gpu::Vec<Loc>& loc, bool threaded, Program& out, const char** why);

} // namespace fb::vc4::cg
