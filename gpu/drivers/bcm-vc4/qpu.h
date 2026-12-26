// VideoCore IV QPU instructions: encoding, decoding, restrictions and disassembly
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"

// Numbers and page references are of the VideoCore IV 3D Architecture Reference Guide (VideoCoreIV-AG100-R),
// section 3; where its text is shifted by a table row, Mesa vc4_qpu_defines.h confirms the value.
namespace fb::vc4::qpu {

enum class Sig : uint8_t { // page 29
    kBreak, kNone, kThrsw, kEnd, kWaitSb, kUnlockSb, kLastThrsw, kCovLoad, kColorLoad, kColorLoadEnd, kLdtmu0, kLdtmu1,
    kAlphaLoad, kSmallImm, kLoadImm, kBranch,
};

enum class AddOp : uint8_t { // page 35
    kNop, kFadd, kFsub, kFmin, kFmax, kFminabs, kFmaxabs, kFtoi, kItof,
    kAdd = 12, kSub, kShr, kAsr, kRor, kShl, kMin, kMax, kAnd, kOr, kXor, kNot, kClz,
    kV8adds = 30, kV8subs,
};
enum class MulOp : uint8_t { kNop, kFmul, kMul24, kV8muld, kV8min, kV8max, kV8adds, kV8subs }; // page 36

enum class Cond : uint8_t { kNever, kAlways, kZs, kZc, kNs, kNc, kCs, kCc }; // page 28
enum class BrCond : uint8_t { // page 34
    kAllZs, kAllZc, kAnyZs, kAnyZc, kAllNs, kAllNc, kAnyNs, kAnyNc, kAllCs, kAllCc, kAnyCs, kAnyCc, kAlways = 15,
};

enum Mux : uint8_t { kR0, kR1, kR2, kR3, kR4, kR5, kMuxA, kMuxB }; // page 28

// Unpack of a register file A operand, or of r4 with pm set (pages 31, 32)
enum class Unpack : uint8_t { kNone, k16a, k16b, k8dRep, k8a, k8b, k8c, k8d };
// Pack of a register file A result (page 31); with pm set only kNone, k8888 and k8a - k8d, of the mul unit's colour
enum class Pack : uint8_t {
    kNone, k16a, k16b, k8888, k8a, k8b, k8c, k8d, k32Sat, k16aSat, k16bSat, k8888Sat, k8aSat, k8bSat, k8cSat, k8dSat,
};

// Register addresses (pages 37, 38); 0 - 31 are the files
namespace rd {
enum : uint8_t { kUnif = 32, kVary = 35, kElemQpu = 38, kNop = 39, kXy = 41, kMsRev = 42, kVpm = 48, kVpmBusy, kVpmWait, kMutex };
}
namespace wr {
enum : uint8_t {
    kR0 = 32, kR1, kR2, kR3, kTmuNoswap, kR5, kHostInt, kNop, kUnifAddr, kQuadXy, kMsRev, kStencil, kTlbZ, kTlbColorMs, kTlbColor,
    kTlbAlpha, kVpm, kVpmSetup, kVpmAddr, kMutex, kRecip, kRsqrt, kExp, kLog, kTmu0S, kTmu0T, kTmu0R, kTmu0B, kTmu1S, kTmu1T,
    kTmu1R, kTmu1B,
};
}

struct Instr {
    Sig sig = Sig::kNone;
    // ALU, and the destinations and conditions of load immediate
    Unpack unpack = Unpack::kNone;
    bool pm = false;
    Pack pack = Pack::kNone;
    Cond cond_add = Cond::kNever, cond_mul = Cond::kNever;
    bool sf = false, ws = false;
    uint8_t waddr_add = wr::kNop, waddr_mul = wr::kNop;
    AddOp op_add = AddOp::kNop;
    MulOp op_mul = MulOp::kNop;
    uint8_t raddr_a = rd::kNop, raddr_b = rd::kNop; // raddr_b holds the small immediate with Sig::kSmallImm
    uint8_t add_a = 0, add_b = 0, mul_a = 0, mul_b = 0;
    uint32_t imm = 0; // load immediate, or the branch offset in bytes from the fourth instruction after it
    BrCond br = BrCond::kAlways;
    bool br_rel = true, br_reg = false;
    uint8_t br_raddr_a = 0;
};

bool encode(const Instr& i, uint64_t& w);
bool decode(uint64_t w, Instr& i);

// Small immediate for a 32-bit value (page 29)
bool small_imm(uint32_t v, uint8_t& index);
uint32_t small_imm_value(uint8_t index);

inline bool is_sfu(uint8_t w) { return w >= wr::kRecip && w <= wr::kLog; }
inline bool is_tmu(uint8_t w) { return w >= wr::kTmu0S && w <= wr::kTmu1B; }
inline bool is_tlb(uint8_t w) { return w >= wr::kTlbZ && w <= wr::kTlbAlpha; }
bool reads_mux(const Instr& i, uint8_t mux);
bool reads_a(const Instr& i, uint8_t raddr); // through a mux of an operation in use
bool reads_b(const Instr& i, uint8_t raddr);
// Accesses to closely coupled peripherals, of which an instruction may do one (page 37)
uint32_t peripherals(const Instr& i);
bool touches_tlb(const Instr& i);
inline bool reads_uniform(const Instr& i) { return i.sig != Sig::kBranch && (reads_a(i, rd::kUnif) || reads_b(i, rd::kUnif)); }
// Words of the uniform stream an instruction takes: a uniform read, and the setup of a TMU write unless that is an S alone,
// a memory lookup (page 40). params: coordinates written since the last S of both TMUs, updated
uint32_t uniforms(const Instr& i, uint32_t (&params)[2]);

// The restrictions of page 37 on a whole program; at: the instruction that breaks one
bool validate(const uint64_t* code, uint32_t n, bool fragment, bool threaded, const char** why, uint32_t* at = nullptr);

// GPU memory order
inline void store(uint64_t* p, uint64_t w) { *p = abi::cpu_to_le64(w); }

// One line of text, 0-terminated within cap
size_t disasm(uint64_t w, char* out, size_t cap);

} // namespace fb::vc4::qpu
