// Evergreen (Juniper XT) native compute shaders: VLIW5 LS codegen, LDS, RAT UAVs and DISPATCH_DIRECT.
// Register & ISA layout: Mesa r600/evergreen_compute.c, evergreend.h, eg_sq.h, r600_isa.c.
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "core/pipe.h"
#include "core/shader/ir.h"
#include "cp.h"

namespace fb::juniper::compute {

using namespace gpu::shader;

// Evergreen compute PM4 opcode and register offsets (evergreend.h / evergreen_compute.c)
inline constexpr uint32_t kPm4DispatchDirect = 0x15;
inline constexpr uint32_t kRegVgtPrimitiveType = 0x8958;
inline constexpr uint32_t kRegVgtNumIndices = 0x8970;
inline constexpr uint32_t kRegVgtComputeStartX = 0x899c;
inline constexpr uint32_t kRegVgtComputeStartY = 0x89a0;
inline constexpr uint32_t kRegVgtComputeStartZ = 0x89a4;
inline constexpr uint32_t kRegVgtComputeThreadGroupSize = 0x89ac;
inline constexpr uint32_t kRegSqThreadResMgmt1 = 0x8c18;
inline constexpr uint32_t kRegSqThreadResMgmt2 = 0x8c1c;
inline constexpr uint32_t kRegSqStackResMgmt1 = 0x8c20;
inline constexpr uint32_t kRegSqStackResMgmt2 = 0x8c24;
inline constexpr uint32_t kRegSqStackResMgmt3 = 0x8c28;
inline constexpr uint32_t kRegSqLdsResMgmt = 0x8e2c;

inline constexpr uint32_t kRegCbTargetMask = 0x28238;
inline constexpr uint32_t kRegSpiComputeInputCntl = 0x286e8;
inline constexpr uint32_t kRegSpiComputeNumThreadX = 0x286ec;
inline constexpr uint32_t kRegSpiComputeNumThreadY = 0x286f0;
inline constexpr uint32_t kRegSpiComputeNumThreadZ = 0x286f4;
inline constexpr uint32_t kRegSqDynGprResLimit1 = 0x28838;
inline constexpr uint32_t kRegSqPgmStartLs = 0x288d0;
inline constexpr uint32_t kRegSqPgmResLs = 0x288d4;
inline constexpr uint32_t kRegSqPgmResLs2 = 0x288d8;
inline constexpr uint32_t kRegSqLdsAlloc = 0x288e8;
inline constexpr uint32_t kRegVgtGsMode = 0x28a40;
inline constexpr uint32_t kRegVgtShaderStagesEn = 0x28b54;
inline constexpr uint32_t kRegCbColor0Base = 0x28c60;
inline constexpr uint32_t kRegCbColorStride = 0x3c;
inline constexpr uint32_t kRegSqLoopConstLs0 = 0x3a200 + 160 * 4;

inline constexpr uint32_t kLsResourceBase = 320; // SQ_FETCH_RESOURCE_LS_OFFSET on Evergreen
inline constexpr uint32_t kMaxComputeSbufs = 8;  // RAT0..RAT7 (Evergreen supports up to 12 RATs)
inline constexpr uint32_t kMaxSharedBytes = 32 * 1024;
inline constexpr uint32_t kMaxWorkgroupThreads = 1024;

// Evergreen ISA constants (eg_sq.h / r600_isa.c)
inline constexpr uint32_t kCfBarrier = 1u << 31;
inline constexpr uint32_t kCfEnd = 1u << 21;
inline constexpr uint32_t kCfAlu = 8u << 26;
inline constexpr uint32_t kCfVtx = 0x02u << 22;
inline constexpr uint32_t kCfMemRatNocache = 0x57u << 22;
inline constexpr uint32_t kRatStoreRaw = 0x02u;

inline constexpr uint32_t kSrcZero = 248, kSrcOne = 249, kSrcOneInt = 250, kSrcLiteral = 253, kSrcLdsOqA = 0xdd;
inline constexpr uint32_t kOpAdd = 0x00, kOpMul = 0x02, kOpMax = 0x03, kOpMin = 0x04;
inline constexpr uint32_t kOpSetE = 0x08, kOpSetGt = 0x09, kOpSetGe = 0x0a, kOpSetNe = 0x0b;
inline constexpr uint32_t kOpMov = 0x19, kOpAndInt = 0x30, kOpOrInt = 0x31, kOpXorInt = 0x32, kOpNotInt = 0x33;
inline constexpr uint32_t kOpAddInt = 0x34, kOpSubInt = 0x35, kOpMaxInt = 0x36, kOpMinInt = 0x37;
inline constexpr uint32_t kOpMaxUint = 0x38, kOpMinUint = 0x39;
inline constexpr uint32_t kOpSetEInt = 0x3a, kOpSetGtInt = 0x3b, kOpSetGeInt = 0x3c, kOpSetNeInt = 0x3d;
inline constexpr uint32_t kOpSetGtUint = 0x3e, kOpSetGeUint = 0x3f;
inline constexpr uint32_t kOpGroupBarrier = 0x54;
inline constexpr uint32_t kOpFltToInt = 0x6b, kOpIntToFlt = 0x6c, kOpUintToFlt = 0x6d;
inline constexpr uint32_t kOpAshrInt = 0x70, kOpLshrInt = 0x71, kOpLshlInt = 0x72, kOpMulloInt = 0x73;
inline constexpr uint32_t kOpMulloUint = 0x75, kOpFltToUint = 0x79;
inline constexpr uint32_t kOp3MulAdd = 0x14, kOp3CndEInt = 0x1c, kOp3LdsIdx = 0x11;
inline constexpr uint32_t kLdsWrite = 0x0d, kLdsReadRet = 0x32;

struct CompileResult {
    uint32_t cf_words = 0;
    uint32_t total_qwords = 0;
    uint32_t gprs = 0;
    uint32_t stack = 1;
    uint32_t sbuf_read_mask = 0;
    uint32_t sbuf_write_mask = 0;
    uint32_t shared_bytes = 0;
    const char* error = nullptr;
};

struct Operand {
    uint32_t reg = kSrcZero, ch = 0, bits = 0;
    bool neg = false, abs = false;
};

// Evergreen LS (compute) VLIW5 compiler:
//   Hardware SPI_COMPUTE_INPUT_CNTL (TID_IN_GROUP_ENA | TGID_ENA | DISABLE_INDEX_PACK):
//     R0.xyz = LocalInvocationID (u32)
//     R1.xyz = WorkGroupID       (u32)
//   Pre-computed in prologue:
//     R2.xyz = GlobalInvocationID = R1 * local_size + R0
//     R3.xyz = NumWorkGroups (passed as literals for this dispatch)
//     R3.w   = LocalInvocationIndex = (R0.z * local_size.y + R0.y) * local_size.x + R0.x
//   IR temps start at R4; scratch regs sit at work..work+2.
struct ComputeCompiler {
    volatile uint32_t* code = nullptr;
    uint32_t max_qwords = 4096; // 32 KiB
    const Module& m;
    const gpu::pipe::CBuf* cb = nullptr;
    const uint32_t (&groups)[3];
    const volatile uint32_t* pixels = nullptr;
    uint64_t vram = 0, heap_start = 0;

    uint32_t cf = 0, at = 256, start = 256;
    uint32_t temp_base = 4;
    uint32_t work = 4;
    uint32_t gprs = 8;
    uint32_t sbuf_read = 0, sbuf_write = 0;
    const char* error = nullptr;

    void put(uint32_t n, uint32_t w0, uint32_t w1) {
        if (n >= max_qwords) { error = "CS code size"; return; }
        code[2 * n] = abi::cpu_to_le32(w0);
        code[2 * n + 1] = abi::cpu_to_le32(w1);
    }
    void flow(uint32_t w0, uint32_t w1) {
        if (cf >= 256) { error = "CS CF size"; return; }
        put(cf++, w0, w1);
    }
    void flush_alu() {
        if (at != start) flow(start, kCfBarrier | kCfAlu | ((at - start - 1) << 18));
        start = at;
    }

    uint32_t read_uniform(uint32_t slot, uint32_t offset) {
        if (!cb || slot >= gpu::pipe::kMaxCbufs) { error = "CS cb slot"; return 0; }
        const auto& b = cb[slot];
        if (offset + 4 > b.bytes) { error = "CS cb range"; return 0; }
        if (b.cpu) return abi::rd_le32(b.cpu + offset);
        if (pixels && heap_start && b.mem.vram >= heap_start && !(b.mem.vram & 3) &&
            offset + 4 <= b.mem.size && b.mem.vram <= vram && b.mem.size <= vram - b.mem.vram)
            return abi::le32_to_cpu(pixels[(b.mem.vram + offset) / 4]);
        error = "CS cb address";
        return 0;
    }

    Operand source(const Src& s, uint32_t lane) {
        const uint32_t k = swz_comp(s.swizzle, lane);
        if (s.rel != kNoRel) { error = "CS relative"; return {}; }
        if (s.file == File::kNone) return {};
        if (s.file == File::kTemp) {
            if (s.index >= m.temps) { error = "CS temp"; return {}; }
            return {temp_base + s.index, k, 0, s.neg, s.abs};
        }
        if (s.file == File::kInput) {
            if (s.index >= m.inputs.size()) { error = "CS input"; return {}; }
            const Sem sem = m.inputs[s.index].sem;
            if (sem == Sem::kLocalId) return {0, k, 0, false, false};
            if (sem == Sem::kGroupId) return {1, k, 0, false, false};
            if (sem == Sem::kGlobalId) return {2, k, 0, false, false};
            if (sem == Sem::kNumGroups) return {3, k < 3 ? k : 0u, 0, false, false};
            if (sem == Sem::kLocalIndex) return {3, 3, 0, false, false};
            error = "CS input sem";
            return {};
        }
        uint32_t val = 0;
        if (s.file == File::kImm) {
            if (s.index >= m.imm.size() / 4) { error = "CS imm"; return {}; }
            val = m.imm[s.index * 4 + k];
        } else if (s.file == File::kConst) {
            if (s.index > UINT32_MAX / 16) { error = "CS cb index"; return {}; }
            val = read_uniform(s.buf, s.index * 16 + k * 4);
        } else {
            error = "CS file";
            return {};
        }
        if (s.abs) val &= 0x7fffffffu;
        if (s.neg) val ^= 0x80000000u;
        if (val == 0) return {kSrcZero, 0, 0};
        if (val == 1) return {kSrcOneInt, 0, 0};
        if (val == 0x3f800000u) return {kSrcOne, 0, 0};
        return {kSrcLiteral, 0, val};
    }

    // Single-slot OP2 ALU group (optional 1-2 literals)
    void alu2(uint32_t op, uint32_t dst, uint32_t ch, Operand a, Operand b, bool sat = false) {
        uint32_t lits[2]{}, nlit = 0;
        if (a.reg == kSrcLiteral) { a.ch = nlit; lits[nlit++] = a.bits; }
        if (b.reg == kSrcLiteral) { b.ch = nlit; lits[nlit++] = b.bits; }
        if (at - start + 1 + (nlit ? 1 : 0) > 128) flush_alu();
        const uint32_t w0 = kCfBarrier | a.reg | (a.ch << 10) | (uint32_t(a.neg) << 12) |
                            (b.reg << 13) | (b.ch << 23) | (uint32_t(b.neg) << 25);
        const uint32_t w1 = uint32_t(a.abs) | (uint32_t(b.abs) << 1) | (1u << 4) | (op << 7) |
                            (dst << 21) | (ch << 29) | (uint32_t(sat) << 31);
        put(at++, w0, w1);
        if (nlit) put(at++, lits[0], lits[1]);
    }

    void alu3(uint32_t op3, uint32_t dst, uint32_t ch, Operand a, Operand b, Operand c) {
        uint32_t lits[4]{}, nlit = 0;
        if (a.reg == kSrcLiteral) { a.ch = nlit; lits[nlit++] = a.bits; }
        if (b.reg == kSrcLiteral) { b.ch = nlit; lits[nlit++] = b.bits; }
        if (c.reg == kSrcLiteral) { c.ch = nlit; lits[nlit++] = c.bits; }
        const uint32_t lit_q = (nlit + 1) / 2;
        if (at - start + 1 + lit_q > 128) flush_alu();
        const uint32_t w0 = kCfBarrier | a.reg | (a.ch << 10) | (uint32_t(a.neg) << 12) |
                            (b.reg << 13) | (b.ch << 23) | (uint32_t(b.neg) << 25);
        const uint32_t w1 = c.reg | (c.ch << 10) | (uint32_t(c.neg) << 12) | (op3 << 13) |
                            (dst << 21) | (ch << 29);
        put(at++, w0, w1);
        for (uint32_t i = 0; i < nlit; i += 2) put(at++, lits[i], lits[i + 1]);
    }

    void group_barrier() {
        if (at - start + 1 > 128) flush_alu();
        put(at++, kCfBarrier, (kOpGroupBarrier << 7));
    }

    void lds_write(uint32_t addr_reg, uint32_t addr_ch, uint32_t val_reg, uint32_t val_ch) {
        if (at - start + 1 > 128) flush_alu();
        const uint32_t w0 = kCfBarrier | addr_reg | (addr_ch << 10) | (val_reg << 13) | (val_ch << 23);
        const uint32_t w1 = (kOp3LdsIdx << 13) | (kLdsWrite << 21);
        put(at++, w0, w1);
    }

    void lds_read(uint32_t dst_reg, uint32_t dst_ch, uint32_t addr_reg, uint32_t addr_ch) {
        if (at - start + 2 > 128) flush_alu();
        const uint32_t w0 = kCfBarrier | addr_reg | (addr_ch << 10);
        const uint32_t w1 = (kOp3LdsIdx << 13) | (kLdsReadRet << 21);
        put(at++, w0, w1);
        alu2(kOpMov, dst_reg, dst_ch, {kSrcLdsOqA, 0}, {});
    }

    // VTX fetch 32-bit dword from LS storage buffer `unit` at dword index `idx_reg.x` -> `dst_reg.ch`
    void vtx_load_u32(uint32_t unit, uint32_t dst_reg, uint32_t dst_ch, uint32_t idx_reg) {
        flush_alu();
        if (at & 1) ++at; // VTX clauses require 16-byte (2-qword) alignment
        const uint32_t vtx_at = at;
        // VTX_WORD0: VTX_INST=0, FETCH_TYPE=2 (NO_INDEX_OFFSET), BUFFER_ID=unit, SRC_GPR=idx_reg, SRC_SEL_X=0
        const uint32_t vw0 = (2u << 5) | ((unit & 0xffu) << 8) | ((idx_reg & 0x7fu) << 16);
        // VTX_WORD1: DST_GPR=dst_reg, DST_SEL_X..W, USE_CONST_FIELDS=0, DATA_FORMAT=0x16 (FMT_32), NUM_FORMAT=1 (INT)
        uint32_t sel[4] = {7, 7, 7, 7};
        sel[dst_ch] = 0; // X
        const uint32_t vw1 = (dst_reg & 0x7fu) | (sel[0] << 9) | (sel[1] << 12) | (sel[2] << 15) | (sel[3] << 18) |
                             (0x16u << 22) | (1u << 28);
        const uint32_t vw2 = 1u << 16; // MEGA_FETCH
        put(at++, vw0, vw1);
        put(at++, vw2, 0);
        start = at;
        flow(vtx_at, kCfBarrier | kCfVtx); // COUNT=0 (1 fetch)
    }

    // CF_MEM_RAT_NOCACHE STORE_RAW (0x02) of `val_reg` to RAT `unit` at dword index `idx_reg.x`
    void rat_store_raw(uint32_t unit, uint32_t idx_reg, uint32_t val_reg, uint32_t mask) {
        flush_alu();
        const uint32_t w0 = (unit & 0xfu) | (kRatStoreRaw << 4) | (1u << 13) |
                            ((val_reg & 0x7fu) << 15) | ((idx_reg & 0x7fu) << 23);
        const uint32_t w1 = ((mask & 0xfu) << 12) | kCfMemRatNocache | kCfBarrier;
        flow(w0, w1);
    }

    void emit_prologue() {
        // R2.xyz = GlobalInvocationID = R1.xyz * local_size + R0.xyz
        for (uint32_t c = 0; c < 3; ++c) {
            alu2(kOpMulloUint, work, c, {1, c}, {kSrcLiteral, 0, m.local_size[c]});
            alu2(kOpAddInt, 2, c, {work, c}, {0, c});
            // R3.xyz = NumWorkGroups
            alu2(kOpMov, 3, c, {kSrcLiteral, 0, groups[c]}, {});
        }
        // R3.w = LocalInvocationIndex = (R0.z * ly + R0.y) * lx + R0.x
        alu2(kOpMulloUint, work, 0, {0, 2}, {kSrcLiteral, 0, m.local_size[1]});
        alu2(kOpAddInt, work, 0, {work, 0}, {0, 1});
        alu2(kOpMulloUint, work, 0, {work, 0}, {kSrcLiteral, 0, m.local_size[0]});
        alu2(kOpAddInt, 3, 3, {work, 0}, {0, 0});
    }

    void emit_inst(const Inst& ins) {
        if (ins.op == Op::kNop || ins.op == Op::kRet) return;
        if (ins.op == Op::kBarrier || ins.op == Op::kMemBar) {
            group_barrier();
            return;
        }
        if (ins.op == Op::kLdG) {
            if (ins.unit >= kMaxComputeSbufs) { error = "CS sbuf unit"; return; }
            sbuf_read |= 1u << ins.unit;
            const uint32_t dst = ins.dst.file == File::kTemp && ins.dst.index < m.temps ? temp_base + ins.dst.index : work;
            const Operand base_off = source(ins.src[0], 0);
            // Convert byte offset -> dword index (>> 2) in work.x
            alu2(kOpLshrInt, work, 0, base_off, {kSrcLiteral, 0, 2});
            for (uint32_t c = 0; c < 4; ++c) {
                if (!(ins.dst.mask & (1u << c))) continue;
                if (c > 0) alu2(kOpAddInt, work, 0, {work, 0}, {kSrcOneInt, 0});
                vtx_load_u32(ins.unit, dst, c, work);
            }
            return;
        }
        if (ins.op == Op::kStG) {
            if (ins.unit >= kMaxComputeSbufs) { error = "CS sbuf unit"; return; }
            sbuf_write |= 1u << ins.unit;
            const Operand base_off = source(ins.src[0], 0);
            // Index in dwords (byte_off >> 2) into work.x; values packed into work+1
            alu2(kOpLshrInt, work, 0, base_off, {kSrcLiteral, 0, 2});
            for (uint32_t c = 0; c < 4; ++c) {
                if (!(ins.dst.mask & (1u << c))) continue;
                alu2(kOpMov, work + 1, c, source(ins.src[1], c), {});
            }
            rat_store_raw(ins.unit, work, work + 1, ins.dst.mask);
            return;
        }
        if (ins.op == Op::kLdS) {
            const uint32_t dst = ins.dst.file == File::kTemp && ins.dst.index < m.temps ? temp_base + ins.dst.index : work;
            alu2(kOpMov, work, 0, source(ins.src[0], 0), {});
            for (uint32_t c = 0; c < 4; ++c) {
                if (!(ins.dst.mask & (1u << c))) continue;
                if (c > 0) alu2(kOpAddInt, work, 0, {work, 0}, {kSrcLiteral, 0, 4});
                lds_read(dst, c, work, 0);
            }
            return;
        }
        if (ins.op == Op::kStS) {
            alu2(kOpMov, work, 0, source(ins.src[0], 0), {});
            for (uint32_t c = 0; c < 4; ++c) {
                if (!(ins.dst.mask & (1u << c))) continue;
                if (c > 0) alu2(kOpAddInt, work, 0, {work, 0}, {kSrcLiteral, 0, 4});
                alu2(kOpMov, work + 1, 0, source(ins.src[1], c), {});
                lds_write(work, 0, work + 1, 0);
            }
            return;
        }

        if (ins.dst.file != File::kTemp || ins.dst.index >= m.temps) { error = "CS dst"; return; }
        const uint32_t dst = temp_base + ins.dst.index;
        for (uint32_t c = 0; c < 4; ++c) {
            if (!(ins.dst.mask & (1u << c))) continue;
            const Operand a = source(ins.src[0], c);
            const Operand b = ins.src[1].file != File::kNone ? source(ins.src[1], c) : Operand{};
            if (error) return;
            switch (ins.op) {
            case Op::kMov:  alu2(kOpMov, dst, c, a, {}, ins.dst.sat); break;
            case Op::kAdd:  alu2(kOpAdd, dst, c, a, b, ins.dst.sat); break;
            case Op::kMul:  alu2(kOpMul, dst, c, a, b, ins.dst.sat); break;
            case Op::kMad:  alu3(kOp3MulAdd, dst, c, a, b, source(ins.src[2], c)); break;
            case Op::kMin:  alu2(kOpMin, dst, c, a, b, ins.dst.sat); break;
            case Op::kMax:  alu2(kOpMax, dst, c, a, b, ins.dst.sat); break;
            case Op::kSlt:  alu2(kOpSetGt, dst, c, b, a); break;
            case Op::kSle:  alu2(kOpSetGe, dst, c, b, a); break;
            case Op::kSeq:  alu2(kOpSetE, dst, c, a, b); break;
            case Op::kSne:  alu2(kOpSetNe, dst, c, a, b); break;
            case Op::kSge:  alu2(kOpSetGe, dst, c, a, b); break;
            case Op::kSgt:  alu2(kOpSetGt, dst, c, a, b); break;
            case Op::kIAdd: alu2(kOpAddInt, dst, c, a, b); break;
            case Op::kISub: alu2(kOpSubInt, dst, c, a, b); break;
            case Op::kIMul: alu2(kOpMulloInt, dst, c, a, b); break;
            case Op::kIMin: alu2(kOpMinInt, dst, c, a, b); break;
            case Op::kIMax: alu2(kOpMaxInt, dst, c, a, b); break;
            case Op::kUMin: alu2(kOpMinUint, dst, c, a, b); break;
            case Op::kUMax: alu2(kOpMaxUint, dst, c, a, b); break;
            case Op::kAnd:  alu2(kOpAndInt, dst, c, a, b); break;
            case Op::kOr:   alu2(kOpOrInt, dst, c, a, b); break;
            case Op::kXor:  alu2(kOpXorInt, dst, c, a, b); break;
            case Op::kNot:  alu2(kOpNotInt, dst, c, a, {}); break;
            case Op::kShl:  alu2(kOpLshlInt, dst, c, a, b); break;
            case Op::kIShr: alu2(kOpAshrInt, dst, c, a, b); break;
            case Op::kUShr: alu2(kOpLshrInt, dst, c, a, b); break;
            case Op::kIEq:  alu2(kOpSetEInt, dst, c, a, b); break;
            case Op::kINe:  alu2(kOpSetNeInt, dst, c, a, b); break;
            case Op::kILt:  alu2(kOpSetGtInt, dst, c, b, a); break;
            case Op::kIGe:  alu2(kOpSetGeInt, dst, c, a, b); break;
            case Op::kULt:  alu2(kOpSetGtUint, dst, c, b, a); break;
            case Op::kUGe:  alu2(kOpSetGeUint, dst, c, a, b); break;
            case Op::kI2F:  alu2(kOpIntToFlt, dst, c, a, {}); break;
            case Op::kU2F:  alu2(kOpUintToFlt, dst, c, a, {}); break;
            case Op::kF2I:  alu2(kOpFltToInt, dst, c, a, {}); break;
            case Op::kF2U:  alu2(kOpFltToUint, dst, c, a, {}); break;
            case Op::kSel:  alu3(kOp3CndEInt, dst, c, a, source(ins.src[2], c), b); break;
            default: error = "CS unsupported op"; return;
            }
        }
    }

    CompileResult run() {
        CompileResult r;
        if (m.stage != Stage::kCompute) { r.error = "CS stage"; return r; }
        if (m.temps > 100) { r.error = "CS GPR limit"; return r; }
        if (m.shared_bytes > kMaxSharedBytes) { r.error = "CS LDS limit"; return r; }
        work = temp_base + m.temps;
        gprs = work + 3;
        emit_prologue();
        for (const Inst& ins : m.code) {
            emit_inst(ins);
            if (error) { r.error = error; return r; }
        }
        flush_alu();
        // End of program CF_NOP with END_OF_PROGRAM + BARRIER
        flow(0, kCfEnd | kCfBarrier);
        if (error) { r.error = error; return r; }
        r.cf_words = cf;
        r.total_qwords = at;
        r.gprs = gprs;
        r.stack = 2;
        r.sbuf_read_mask = sbuf_read;
        r.sbuf_write_mask = sbuf_write;
        r.shared_bytes = m.shared_bytes;
        return r;
    }
};

// Emit Evergreen compute state + RAT UAVs + LS VTX resources + DISPATCH_DIRECT packet sequence.
// `cmd` must provide packet(), packet_compute(), emit(), set_compute(), resource_compute(), sync().
template <class Cmd>
bool emit_dispatch(Cmd& c, uint64_t code_mc, const CompileResult& cr, const uint32_t (&local_size)[3],
                   const uint32_t (&groups)[3], const uint64_t* sbuf_mc, const uint32_t* sbuf_bytes,
                   uint32_t nsbuf) {
    const uint32_t group_size = local_size[0] * local_size[1] * local_size[2];
    if (!group_size || group_size > kMaxWorkgroupThreads || local_size[2] > 64) return false;
    if (!groups[0] || !groups[1] || !groups[2]) return true;
    const uint32_t lds_dwords = (cr.shared_bytes + 3u) / 4u;
    if (lds_dwords > 8192) return false;
    const uint32_t num_waves = (group_size + 63u) / 64u; // Juniper: 4 quad-pipes * 16 = 64

    c.packet(0x28, 2); // CONTEXT_CONTROL
    c.emit(0x80000000u);
    c.emit(0x80000000u);
    c.sync(0x09900000u); // SH, VC, TC cache flush

    // Evergreen compute config registers (evergreen_init_atom_start_compute_cs)
    c.set_compute(kRegVgtPrimitiveType, 1u); // POINTLIST
    c.set_compute(kRegSqThreadResMgmt1, 0u);
    c.set_compute(kRegSqThreadResMgmt2, 128u << 8); // 128 LS threads on Juniper
    c.set_compute(kRegSqStackResMgmt1, 0u);
    c.set_compute(kRegSqStackResMgmt2, 0u);
    c.set_compute(kRegSqStackResMgmt3, 512u << 16);
    c.set_compute(kRegSqLdsResMgmt, 8192u << 16); // 32 KiB LDS for LS

    // Compute context registers (PKT3C SET_CONTEXT_REG)
    c.set_compute(kRegSqDynGprResLimit1, 0x3def7bdeu);
    c.set_compute(kRegVgtGsMode, (1u << 14) | (1u << 11)); // COMPUTE_MODE | PARTIAL_THD_AT_EOI
    c.set_compute(kRegVgtShaderStagesEn, 2u);              // CS_ON
    c.set_compute(kRegSpiComputeInputCntl, 1u | 2u | 4u);  // TID_IN_GROUP | TGID | DISABLE_INDEX_PACK
    c.set_compute(kRegSqLoopConstLs0, 0x01000fffu);

    // Bind storage buffers: RAT UAVs (CB_COLOR0..7 with RAT=1) for writes, LS VTX resources (320+i) for reads
    uint32_t target_mask = 0;
    for (uint32_t i = 0; i < nsbuf && i < kMaxComputeSbufs; ++i) {
        if ((cr.sbuf_read_mask >> i) & 1u) {
            const uint32_t sz = sbuf_bytes[i] ? sbuf_bytes[i] - 1 : 0;
            const uint32_t vtx[8] = {
                uint32_t(sbuf_mc[i]), sz, uint32_t(sbuf_mc[i] >> 32) | (4u << 8),
                (0u << 3) | (7u << 6) | (7u << 9) | (7u << 12), 0, 0, 0, 3u << 30,
            };
            c.resource_compute(kLsResourceBase + i, vtx);
        }
        if ((cr.sbuf_write_mask >> i) & 1u) {
            target_mask |= 0xfu << (4 * i);
            const uint32_t base_reg = kRegCbColor0Base + i * kRegCbColorStride;
            const uint32_t base256 = uint32_t(sbuf_mc[i] >> 8);
            const uint32_t elems = sbuf_bytes[i] / 4u;
            const uint32_t pitch = elems > 8 ? (elems / 8 - 1) & 0x3ffu : 0u;
            c.set_compute(base_reg + 0x00, base256);                   // CB_COLORn_BASE
            c.set_compute(base_reg + 0x04, pitch);                     // CB_COLORn_PITCH
            c.set_compute(base_reg + 0x08, 0u);                        // CB_COLORn_SLICE
            c.set_compute(base_reg + 0x0c, 0u);                        // CB_COLORn_VIEW
            // CB_COLORn_INFO: FORMAT=COLOR_32 (0x16<<2), NUMBER_TYPE=UINT (4<<8), RAT=1 (1<<26), LINEAR_GENERAL
            c.set_compute(base_reg + 0x10, (0x16u << 2) | (4u << 8) | (1u << 26));
            c.set_compute(base_reg + 0x14, 1u << 4);                   // CB_COLORn_ATTRIB (NON_DISP_TILING)
            c.set_compute(base_reg + 0x18, elems ? (elems - 1) & 0xffffu : 0u); // CB_COLORn_DIM
        }
    }
    c.set_compute(kRegCbTargetMask, target_mask);

    // Bind LS compute shader & workgroup dimensions
    c.set_compute(kRegSqPgmStartLs, uint32_t(code_mc >> 8));
    c.set_compute(kRegSqPgmResLs, (cr.gprs & 0xffu) | ((cr.stack & 0xffu) << 8) | (1u << 28));
    c.set_compute(kRegSqPgmResLs2, 0u);
    c.set_compute(kRegSpiComputeNumThreadX, local_size[0]);
    c.set_compute(kRegSpiComputeNumThreadY, local_size[1]);
    c.set_compute(kRegSpiComputeNumThreadZ, local_size[2]);
    c.set_compute(kRegSqLdsAlloc, lds_dwords | (num_waves << 14));

    // Dispatch config registers + PKT3C(PKT3_DISPATCH_DIRECT, 3)
    c.set_compute(kRegVgtNumIndices, group_size);
    c.set_compute(kRegVgtComputeStartX, 0u);
    c.set_compute(kRegVgtComputeStartY, 0u);
    c.set_compute(kRegVgtComputeStartZ, 0u);
    c.set_compute(kRegVgtComputeThreadGroupSize, group_size);

    c.packet_compute(kPm4DispatchDirect, 4);
    c.emit(groups[0]);
    c.emit(groups[1]);
    c.emit(groups[2]);
    c.emit(1u); // VGT_DISPATCH_INITIATOR = COMPUTE_SHADER_EN

    c.sync(0x06004040u); // CB / RAT writeback + cache flush
    return true;
}

} // namespace fb::juniper::compute
