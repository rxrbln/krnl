// V3D shader compiler internals: scalar low-level IR between selection, register allocation and scheduling
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "compiler.h"
#include "qpu.h"

namespace fb::v3d::cg {

using qpu::AddOp;
using qpu::MulOp;

inline constexpr uint32_t kNone = ~0u;

// Source operand: virtual register, small immediate index, or the C coefficient that ldvary writes
// implicitly (r5 on 4.2, rf0 on 7.1)
struct Opd {
    enum class K : uint8_t { kNone, kV, kImm, kC } k = K::kNone;
    uint32_t v = 0;
    qpu::Unpack up = qpu::Unpack::kNone;
};
inline Opd vreg(uint32_t v, qpu::Unpack u = qpu::Unpack::kNone) { return {Opd::K::kV, v, u}; }
inline Opd simm(uint8_t i) { return {Opd::K::kImm, i, qpu::Unpack::kNone}; }
inline Opd coef() { return {Opd::K::kC, 0, qpu::Unpack::kNone}; }

struct Dst {
    enum class K : uint8_t { kNop, kV, kMagic } k = K::kNop;
    uint32_t v = 0;
};
inline Dst dvreg(uint32_t v) { return {Dst::K::kV, v}; }
inline Dst dmagic(uint8_t w) { return {Dst::K::kMagic, w}; }

// Unit of an ALU instruction; kMov and kAddSub run on either
enum class Unit : uint8_t { kAdd, kMul, kMov, kAddSub };

enum InstFlag : uint16_t {
    kSfu = 1,        // result readable two instructions later
    kLastThrsw = 2,  // thread switch into the last segment, emitted as two thrsw signals
    kThrend = 4,     // program end
    kTlb = 8,        // TLB access, or MSF read / write (ordered with them)
    kTmu = 16,       // TMU register write, wrtmuc or ldtmu
    kVpm = 32,       // VPM access
    kRtop = 64,      // multop / umul24
};

struct Inst {
    enum class Kind : uint8_t { kAlu, kSig, kBranch } kind = Kind::kAlu;
    Unit unit = Unit::kAdd;
    AddOp aop = AddOp::kNop;
    MulOp mop = MulOp::kNop;
    Dst dst;
    Opd src[2];
    qpu::Pack pack = qpu::Pack::kNone;
    qpu::Cond cond = qpu::Cond::kNone;
    qpu::PushFlag pf = qpu::PushFlag::kNone;
    qpu::UpdateFlag uf = qpu::UpdateFlag::kNone;
    uint32_t sig = 0; // kSig: ldunifrf, ldtmu, ldvary, wrtmuc or thrsw
    Dst sig_dst;
    bool unif = false; // consumes the uniform u (branches: the offset, filled in at layout)
    Uniform u;
    qpu::BranchCond bcond = qpu::BranchCond::kAlways;
    qpu::Msfign msfign = qpu::Msfign::kNone;
    uint32_t target = kNone; // branch target block
    uint16_t flags = 0;
};

enum VregFlag : uint8_t {
    kRfOnly = 1, // register file only (4.2 accumulators excluded)
};

struct VregInfo {
    uint8_t flags = 0;
    int8_t fixed = -1; // precoloured register file index (fragment payload)
};

// Blocks are consecutive ranges of code; block b ends where b + 1 starts, a branch is the last instruction
struct Func {
    uint32_t ver = 42;
    bool fs = false;
    gpu::Vec<Inst> code;
    gpu::Vec<uint32_t> block_start;
    gpu::Vec<VregInfo> vregs;
    uint32_t max_threads = 4; // the TMU input FIFO holds 16 / threads writes per lookup
    uint32_t blocks() const { return static_cast<uint32_t>(block_start.size()); }
    uint32_t block_end(uint32_t b) const {
        return b + 1 < block_start.size() ? block_start[b + 1] : static_cast<uint32_t>(code.size());
    }
};

// Physical location of a vreg: register file index or 4.2 accumulator
struct Loc {
    bool acc = false;
    uint8_t n = 0;
};

int num_src(const Inst& i);
// Whether an instruction writes vreg v only under a condition (the old value stays live)
inline bool cond_write(const Inst& i) { return i.cond != qpu::Cond::kNone; }

// Zero-initialises vregs read before any write on some path, then drops dead code
bool prepare(Func& f, const char** why);
// Register allocation for a thread count; fills loc for every vreg
bool allocate(const Func& f, uint32_t threads, gpu::Vec<Loc>& loc, const char** why);
// Scheduling, encoding and uniform stream
bool schedule(const Func& f, const gpu::Vec<Loc>& loc, uint32_t threads, Program& out, const char** why);

inline bool is_sfu(AddOp op) {
    return op == AddOp::kRecip || op == AddOp::kRsqrt || op == AddOp::kExp || op == AddOp::kLog ||
           op == AddOp::kSin || op == AddOp::kRsqrt2;
}

} // namespace fb::v3d::cg
