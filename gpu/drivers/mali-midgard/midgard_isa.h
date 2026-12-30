// ARM Mali Midgard 128-bit VLIW ISA encoder
// Cross-checked against Mesa Panfrost compiler/midgard/midgard.h and midgard_emit.c
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace fb::midgard::isa {

// ---- Bundle Tags (low nibble = current bundle tag, high nibble = lookahead next bundle tag) ----

constexpr uint8_t kTagInvalid        = 0x0u;
constexpr uint8_t kTagBreak          = 0x1u; // End of shader / terminate
constexpr uint8_t kTagTex4Vtx        = 0x2u; // Texture in vertex/compute shader (1 quadword)
constexpr uint8_t kTagTex4           = 0x3u; // Texture in fragment shader (1 quadword)
constexpr uint8_t kTagTex4Barrier    = 0x4u; // Barrier / texture with barrier (1 quadword)
constexpr uint8_t kTagLdSt4          = 0x5u; // Load/Store pair (1 quadword)
constexpr uint8_t kTagAlu4           = 0x8u; // ALU bundle, 1 quadword (16B)
constexpr uint8_t kTagAlu8           = 0x9u; // ALU bundle, 2 quadwords (32B)
constexpr uint8_t kTagAlu12          = 0xAu; // ALU bundle, 3 quadwords (48B)
constexpr uint8_t kTagAlu16          = 0xBu; // ALU bundle, 4 quadwords (64B)
constexpr uint8_t kTagAlu4Writeout   = 0xCu; // ALU bundle + writeout, 1 quadword
constexpr uint8_t kTagAlu8Writeout   = 0xDu; // ALU bundle + writeout, 2 quadwords
constexpr uint8_t kTagAlu12Writeout  = 0xEu; // ALU bundle + writeout, 3 quadwords
constexpr uint8_t kTagAlu16Writeout  = 0xFu; // ALU bundle + writeout, 4 quadwords

constexpr bool is_alu_tag(uint8_t tag) { return tag >= kTagAlu4; }

constexpr uint32_t tag_quadwords(uint8_t tag) {
    if (tag >= kTagAlu4Writeout) return uint32_t(tag - kTagAlu4Writeout) + 1u;
    if (tag >= kTagAlu4) return uint32_t(tag - kTagAlu4) + 1u;
    return (tag == kTagInvalid) ? 0u : 1u;
}

// ---- ALU Control Word Unit Enable Bits ----

constexpr uint32_t kAluEnabVmul      = 1u << 17;
constexpr uint32_t kAluEnabSadd      = 1u << 19;
constexpr uint32_t kAluEnabVadd      = 1u << 21;
constexpr uint32_t kAluEnabSmul      = 1u << 23;
constexpr uint32_t kAluEnabVlut      = 1u << 25;
constexpr uint32_t kAluEnabBrCompact = 1u << 26;
constexpr uint32_t kAluEnabBranch    = 1u << 27;

// ---- Midgard Register File ----

constexpr uint8_t kMaxWorkRegs       = 16u; // r0..r15
constexpr uint8_t kRegUniformEnd     = 24u; // Push uniforms occupy [24 - uniform_count, 23]
constexpr uint8_t kRegUnused         = 24u; // Pipeline-only register / unused operand
constexpr uint8_t kRegPipe1          = 25u; // Pipeline-only register
constexpr uint8_t kRegConstant       = 26u; // Embedded 128-bit constant quadword in ALU bundle
constexpr uint8_t kRegLdStBase       = 26u; // r26..r27 load/store registers
constexpr uint8_t kRegTexBase        = 28u; // r28..r29 texture registers
constexpr uint8_t kRegSelect         = 31u; // r31 branch/csel condition register

// Load/Store 3-bit special register selectors (arg_reg / index_reg)
constexpr uint8_t kLdStRegR26        = 0u;
constexpr uint8_t kLdStRegR27        = 1u;
constexpr uint8_t kLdStRegPcSp       = 2u; // xy = PC, zw = SP
constexpr uint8_t kLdStRegLocalPtr   = 3u; // xy = TLS ptr, zw = WLS ptr
constexpr uint8_t kLdStRegLocalId    = 4u; // gl_LocalInvocationID
constexpr uint8_t kLdStRegGroupId    = 5u; // gl_WorkGroupID
constexpr uint8_t kLdStRegGlobalId   = 6u; // gl_GlobalInvocationID
constexpr uint8_t kLdStRegZero       = 7u; // Always 0

// ---- ALU Opcodes (midgard.h) ----

enum class AluOp : uint8_t {
    kFAdd       = 0x10,
    kFMul       = 0x14,
    kFMin       = 0x28,
    kFMax       = 0x2C,
    kFMov       = 0x30,
    kFRoundEven = 0x34,
    kFTrunc     = 0x35,
    kFFloor     = 0x36,
    kFCeil      = 0x37,
    kFFma       = 0x38, // VLUT only (scalarized)
    kFDot3      = 0x3C, // VMUL only
    kFDot3r     = 0x3D,
    kFDot4      = 0x3E, // VMUL only
    kIAdd       = 0x40,
    kISub       = 0x46,
    kIMul       = 0x58,
    kIMin       = 0x60,
    kUMin       = 0x61,
    kIMax       = 0x62,
    kUMax       = 0x63,
    kIAsr       = 0x68,
    kILsr       = 0x69,
    kIShl       = 0x6E,
    kIAnd       = 0x70,
    kIOr        = 0x71,
    kINand      = 0x72, // ~(a & b)
    kINor       = 0x73, // ~(a | b)
    kIAndNot    = 0x74, // a & ~b
    kIOrNot     = 0x75, // a | ~b
    kIXor       = 0x76,
    kINxor      = 0x77,
    kIMov       = 0x7B,
    kFEq        = 0x80,
    kFNe        = 0x81,
    kFLt        = 0x82,
    kFLe        = 0x83,
    kF2IRtz     = 0x99,
    kF2URtz     = 0x9D,
    kIEq        = 0xA0,
    kINe        = 0xA1,
    kULt        = 0xA2,
    kULe        = 0xA3,
    kILt        = 0xA4,
    kILe        = 0xA5,
    kI2FRte     = 0xB8,
    kU2FRte     = 0xBC,
    kICselV     = 0xC0, // VADD (vector condition from previous VMUL)
    kICsel      = 0xC1, // VADD/SMUL (scalar condition from previous SADD)
    kFCselV     = 0xC4,
    kFCsel      = 0xC5,
    kFRcp       = 0xF0, // VLUT
    kFRsqrt     = 0xF2, // VLUT
    kFSqrt      = 0xF3, // VLUT
    kFExp2      = 0xF4, // VLUT
    kFLog2      = 0xF5, // VLUT
    kFSinPi     = 0xF6, // VLUT: sin(pi * x)
    kFCosPi     = 0xF7, // VLUT: cos(pi * x)
};

// ALU modifiers & modes
constexpr uint8_t kFloatModAbs       = 1u << 0;
constexpr uint8_t kFloatModNeg       = 1u << 1;

constexpr uint8_t kOutModNone        = 0u;
constexpr uint8_t kOutModClamp0Inf   = 1u;
constexpr uint8_t kOutModClampM1_1   = 2u;
constexpr uint8_t kOutModClamp0_1    = 3u;
constexpr uint8_t kOutModIntKeepLo   = 2u; // Required for int ops with shrink_mode = none

constexpr uint8_t kRegMode8          = 0u;
constexpr uint8_t kRegMode16         = 1u;
constexpr uint8_t kRegMode32         = 2u;
constexpr uint8_t kRegMode64         = 3u;

constexpr uint8_t kShrinkLower       = 0u;
constexpr uint8_t kShrinkUpper       = 1u;
constexpr uint8_t kShrinkNone        = 2u;

constexpr uint8_t kExpandPassthrough = 0u;

constexpr uint8_t kSwzXYZW           = 0xE4u; // (0 | 1<<2 | 2<<4 | 3<<6)
constexpr uint8_t kSwzXXXX           = 0x00u;
constexpr uint8_t kSwzYYYY           = 0x55u;
constexpr uint8_t kSwzZZZZ           = 0xAAu;
constexpr uint8_t kSwzWWWW           = 0xFFu;

constexpr uint8_t swizzle4(uint8_t x, uint8_t y, uint8_t z, uint8_t w) {
    return static_cast<uint8_t>((x & 3u) | ((y & 3u) << 2) | ((z & 3u) << 4) | ((w & 3u) << 6));
}

// Expand 4-bit vec4 writemask into Midgard 8-bit vector ALU writemask (2 bits per 32-bit lane)
constexpr uint8_t expand_mask32(uint8_t mask4) {
    return static_cast<uint8_t>(((mask4 & 1u) ? 0x03u : 0u) |
                                ((mask4 & 2u) ? 0x0Cu : 0u) |
                                ((mask4 & 4u) ? 0x30u : 0u) |
                                ((mask4 & 8u) ? 0xC0u : 0u));
}

// ---- Branch / Writeout Opcodes & Conditions ----

enum class BranchOp : uint8_t {
    kUncond          = 1,
    kCond            = 2,
    kDiscard         = 4,
    kTilebufPending  = 6,
    kWriteout        = 7,
};

enum class Cond : uint8_t {
    kWrite0 = 0,
    kFalse  = 1,
    kTrue   = 2,
    kAlways = 3,
};

constexpr uint8_t kCallModeDefault = 1u;

// ---- Encoding Primitives ----

// Register word (16 bits)
constexpr uint16_t pack_reg_info(uint8_t src1, uint8_t src2, uint8_t dst, bool src2_imm = false) {
    return static_cast<uint16_t>((src1 & 0x1Fu) |
                                 ((src2 & 0x1Fu) << 5) |
                                 ((dst & 0x1Fu) << 10) |
                                 (src2_imm ? (1u << 15) : 0u));
}

// Vector ALU source operand (13 bits)
constexpr uint16_t pack_vec_src(uint8_t swz = kSwzXYZW, uint8_t mod = 0u, uint8_t expand = kExpandPassthrough) {
    return static_cast<uint16_t>((mod & 3u) | ((expand & 7u) << 2) | (uint16_t(swz) << 5));
}

// Inline 16-bit constant split between src2_reg[4:0] (top 5 bits) and vec_alu.src2 (13 bits)
constexpr uint8_t inline_imm_hi5(uint16_t imm16) { return static_cast<uint8_t>((imm16 >> 11) & 0x1Fu); }
constexpr uint16_t pack_vec_inline_imm(uint16_t imm16) {
    const uint16_t lo11 = imm16 & 0x7FFu;
    const uint16_t enc = static_cast<uint16_t>(((lo11 >> 8) & 7u) | ((lo11 & 0xFFu) << 3));
    return static_cast<uint16_t>(enc << 2);
}

// Vector ALU instruction (48 bits -> 3 uint16_t words)
struct VecAlu {
    uint8_t  src1_reg = kRegUnused;
    uint8_t  src2_reg = kRegUnused;
    uint8_t  dst_reg  = kRegUnused;
    bool     src2_imm = false;
    uint16_t imm16    = 0;
    AluOp    op       = AluOp::kFMov;
    uint8_t  reg_mode = kRegMode32;
    uint16_t src1     = pack_vec_src();
    uint16_t src2     = pack_vec_src();
    uint8_t  shrink   = kShrinkNone;
    uint8_t  outmod   = kOutModNone;
    uint8_t  mask8    = 0xFFu;

    uint16_t reg_word() const {
        return pack_reg_info(src1_reg, src2_imm ? inline_imm_hi5(imm16) : src2_reg, dst_reg, src2_imm);
    }

    uint64_t body48() const {
        const uint16_t s2 = src2_imm ? pack_vec_inline_imm(imm16) : src2;
        return uint64_t(uint8_t(op)) |
               (uint64_t(reg_mode & 3u) << 8) |
               (uint64_t(src1 & 0x1FFFu) << 10) |
               (uint64_t(s2 & 0x1FFFu) << 23) |
               (uint64_t(shrink & 3u) << 36) |
               (uint64_t(outmod & 3u) << 38) |
               (uint64_t(mask8) << 40);
    }
};

// Scalar ALU source operand (6 bits)
constexpr uint8_t pack_scal_src(uint8_t comp, uint8_t mod = 0u, bool full = true) {
    const uint8_t c = full ? static_cast<uint8_t>((comp & 3u) << 1) : (comp & 7u);
    return static_cast<uint8_t>((mod & 3u) | (full ? 4u : 0u) | ((c & 7u) << 3));
}

constexpr uint16_t pack_scal_inline_imm(uint16_t imm16) {
    const uint16_t lo11 = imm16 & 0x7FFu;
    return static_cast<uint16_t>(((lo11 >> 9) & 3u) |
                                 ((lo11 >> 6) & 4u) |
                                 ((lo11 >> 2) & 0x38u) |
                                 ((lo11 & 0x3Fu) << 6));
}

// Scalar ALU instruction (32 bits -> 2 uint16_t words)
struct ScalAlu {
    uint8_t  src1_reg = kRegUnused;
    uint8_t  src2_reg = kRegUnused;
    uint8_t  dst_reg  = kRegUnused;
    bool     src2_imm = false;
    uint16_t imm16    = 0;
    AluOp    op       = AluOp::kFMov;
    uint8_t  src1     = pack_scal_src(0u);
    uint8_t  src2     = pack_scal_src(0u);
    uint8_t  outmod   = kOutModNone;
    bool     out_full = true;
    uint8_t  out_comp = 0u;

    uint16_t reg_word() const {
        return pack_reg_info(src1_reg, src2_imm ? inline_imm_hi5(imm16) : src2_reg, dst_reg, src2_imm);
    }

    uint32_t body32() const {
        const uint16_t s2 = src2_imm ? pack_scal_inline_imm(imm16) : uint16_t(src2 & 0x3Fu);
        const uint8_t oc = out_full ? static_cast<uint8_t>((out_comp & 3u) << 1) : (out_comp & 7u);
        return uint32_t(uint8_t(op)) |
               (uint32_t(src1 & 0x3Fu) << 8) |
               (uint32_t(s2 & 0x7FFu) << 14) |
               (uint32_t(outmod & 3u) << 26) |
               (out_full ? (1u << 28) : 0u) |
               (uint32_t(oc & 7u) << 29);
    }
};

// Compact branch (16 bits)
constexpr uint16_t pack_branch_uncond_compact(uint8_t dest_tag, int8_t qw_offset) {
    return static_cast<uint16_t>((uint32_t(BranchOp::kUncond) & 7u) |
                                 ((uint32_t(dest_tag) & 0xFu) << 3) |
                                 ((uint32_t(kCallModeDefault) & 3u) << 7) |
                                 ((uint32_t(static_cast<uint8_t>(qw_offset)) & 0x7Fu) << 9));
}

constexpr uint16_t pack_branch_cond_compact(BranchOp op, uint8_t dest_tag, int8_t qw_offset, Cond cond) {
    return static_cast<uint16_t>((uint32_t(op) & 7u) |
                                 ((uint32_t(dest_tag) & 0xFu) << 3) |
                                 ((uint32_t(static_cast<uint8_t>(qw_offset)) & 0x7Fu) << 7) |
                                 ((uint32_t(cond) & 3u) << 14));
}

// Extended branch (48 bits -> 3 uint16_t words)
constexpr uint16_t replicate_cond_lut(Cond cond) {
    const uint16_t c = uint16_t(cond) & 3u;
    return static_cast<uint16_t>(c | (c << 2) | (c << 4) | (c << 6) |
                                 (c << 8) | (c << 10) | (c << 12) | (c << 14));
}

constexpr uint64_t pack_branch_extended(BranchOp op, uint8_t dest_tag, int32_t qw_offset, Cond cond,
                                        uint8_t call_mode = kCallModeDefault) {
    return (uint64_t(uint8_t(op)) & 7ull) |
           ((uint64_t(dest_tag) & 0xFull) << 3) |
           ((uint64_t(call_mode) & 3ull) << 7) |
           ((uint64_t(static_cast<uint32_t>(qw_offset)) & 0x7FFFFFull) << 9) |
           (uint64_t(replicate_cond_lut(cond)) << 32);
}

// ---- ALU VLIW Bundle Builder (emits 1..4 quadwords = 16..64 bytes) ----

struct AluBundle {
    bool     has_vmul = false;
    bool     has_sadd = false;
    bool     has_vadd = false;
    bool     has_smul = false;
    bool     has_vlut = false;
    bool     has_br_compact = false;
    bool     has_br_ext = false;
    bool     has_const = false;
    bool     is_writeout = false;
    VecAlu   vmul;
    ScalAlu  sadd;
    VecAlu   vadd;
    ScalAlu  smul;
    VecAlu   vlut;
    uint16_t br_compact = 0;
    uint64_t br_ext = 0;
    uint32_t consts[4]{};

    uint32_t encode(uint8_t out[64], uint8_t& out_tag, uint8_t next_tag = kTagBreak) const {
        for (uint32_t i = 0; i < 64u; ++i) out[i] = 0u;
        uint32_t ctrl = 0u;
        uint32_t pos = 4u; // 4-byte control word first

        // 1. Register words (2 bytes each, in fixed unit order: VMUL, SADD, VADD, SMUL, VLUT)
        auto wr16 = [&](uint16_t v) {
            out[pos++] = static_cast<uint8_t>(v & 0xFFu);
            out[pos++] = static_cast<uint8_t>(v >> 8);
        };
        auto wr32 = [&](uint32_t v) {
            wr16(static_cast<uint16_t>(v & 0xFFFFu));
            wr16(static_cast<uint16_t>(v >> 16));
        };
        auto wr48 = [&](uint64_t v) {
            wr16(static_cast<uint16_t>(v & 0xFFFFu));
            wr16(static_cast<uint16_t>((v >> 16) & 0xFFFFu));
            wr16(static_cast<uint16_t>((v >> 32) & 0xFFFFu));
        };

        if (has_vmul) { ctrl |= kAluEnabVmul; wr16(vmul.reg_word()); }
        if (has_sadd) { ctrl |= kAluEnabSadd; wr16(sadd.reg_word()); }
        if (has_vadd) { ctrl |= kAluEnabVadd; wr16(vadd.reg_word()); }
        if (has_smul) { ctrl |= kAluEnabSmul; wr16(smul.reg_word()); }
        if (has_vlut) { ctrl |= kAluEnabVlut; wr16(vlut.reg_word()); }

        // 2. Instruction bodies (in fixed unit order)
        if (has_vmul) wr48(vmul.body48());
        if (has_sadd) wr32(sadd.body32());
        if (has_vadd) wr48(vadd.body48());
        if (has_smul) wr32(smul.body32());
        if (has_vlut) wr48(vlut.body48());
        if (has_br_compact) { ctrl |= kAluEnabBrCompact; wr16(br_compact); }
        if (has_br_ext)     { ctrl |= kAluEnabBranch;    wr48(br_ext); }

        // 3. Pad to 16-byte quadword boundary
        if (pos & 15u) pos = (pos + 15u) & ~15u;

        // 4. Optional embedded 128-bit constant quadword (referenced via r26)
        if (has_const) {
            for (uint32_t i = 0; i < 4u; ++i) wr32(consts[i]);
        }

        const uint32_t qws = pos / 16u;
        uint8_t tag = static_cast<uint8_t>(kTagAlu4 + (qws - 1u));
        if (is_writeout) tag = static_cast<uint8_t>(tag + 4u);
        out_tag = tag;

        ctrl |= uint32_t(tag & 0xFu) | (uint32_t(next_tag & 0xFu) << 4);
        out[0] = static_cast<uint8_t>(ctrl & 0xFFu);
        out[1] = static_cast<uint8_t>((ctrl >> 8) & 0xFFu);
        out[2] = static_cast<uint8_t>((ctrl >> 16) & 0xFFu);
        out[3] = static_cast<uint8_t>((ctrl >> 24) & 0xFFu);
        return pos;
    }
};

// ---- Load / Store Opcodes & 60-bit Instruction Words ----

enum class LdStOp : uint8_t {
    kNop             = 0x03,
    kLea             = 0x0C,
    kLdStMov         = 0x10,
    kAtomicAdd       = 0x40,
    kAtomicAnd       = 0x44,
    kAtomicOr        = 0x48,
    kAtomicXor       = 0x4C,
    kAtomicIMin      = 0x50,
    kAtomicUMin      = 0x54,
    kAtomicIMax      = 0x58,
    kAtomicUMax      = 0x5C,
    kAtomicXchg      = 0x60,
    kAtomicCmpXchg   = 0x64,
    kLd32            = 0x88,
    kLd64            = 0x8C,
    kLd128           = 0x90,
    kLdAttr32        = 0x94,
    kLdAttr16        = 0x95,
    kLdAttr32U       = 0x96,
    kLdAttr32I       = 0x97,
    kLdVary32        = 0x98,
    kLdVary16        = 0x99,
    kLdVary32U       = 0x9A,
    kLdVary32I       = 0x9B,
    kLdSpecial32F    = 0x9C,
    kLdSpecial32U    = 0x9E,
    kLdSpecial32I    = 0x9F,
    kLdUbo32         = 0xA8,
    kLdUbo64         = 0xAC,
    kLdUbo128        = 0xB0,
    kLdTilebuf32F    = 0xB8,
    kSt32            = 0xC8,
    kSt64            = 0xCC,
    kSt128           = 0xD0,
    kStVary32        = 0xD4,
    kStVary16        = 0xD5,
    kStVary32U       = 0xD6,
    kStVary32I       = 0xD7,
    kStSpecial32F    = 0xDC,
    kStSpecial32U    = 0xDE,
};

constexpr uint8_t kIndexAddrU64 = 1u;
constexpr uint8_t kIndexAddrU32 = 2u;
constexpr uint8_t kIndexAddrS32 = 3u;

// Varying interpolation parameters (packed into signed_offset[8:0] for ld_vary)
constexpr uint16_t pack_varying_params(bool flat, bool perspective, bool centroid = false, bool sample = false) {
    return static_cast<uint16_t>((flat ? (1u << 3) : 0u) |
                                 (perspective ? (1u << 4) : 0u) |
                                 (centroid ? (1u << 5) : 0u) |
                                 (sample ? (1u << 6) : 0u));
}

struct LdStWord {
    LdStOp  op = LdStOp::kNop;
    uint8_t reg = 0;            // dest reg (0..31) for loads; src reg & 1 (r26/r27) for stores
    uint8_t mask = 0xFu;        // 4-bit component mask
    uint8_t swizzle = kSwzXYZW;
    uint8_t arg_comp = 0;
    uint8_t arg_reg = kLdStRegZero;
    bool    bitsize_toggle = false; // 64-bit addr enable, or bit 5 of imm UBO index
    uint8_t index_format = 0;       // kIndexAddr* or attrib table flags
    uint8_t index_comp = 0;
    uint8_t index_reg = kLdStRegZero;
    uint8_t index_shift = 0;
    int32_t signed_offset = 0;      // 18-bit signed

    uint64_t pack60() const {
        return uint64_t(uint8_t(op)) |
               (uint64_t(reg & 0x1Fu) << 8) |
               (uint64_t(mask & 0xFu) << 13) |
               (uint64_t(swizzle) << 17) |
               (uint64_t(arg_comp & 3u) << 25) |
               (uint64_t(arg_reg & 7u) << 27) |
               (bitsize_toggle ? (1ull << 30) : 0ull) |
               (uint64_t(index_format & 3u) << 31) |
               (uint64_t(index_comp & 3u) << 33) |
               (uint64_t(index_reg & 7u) << 35) |
               (uint64_t(index_shift & 0xFu) << 38) |
               ((uint64_t(static_cast<uint32_t>(signed_offset)) & 0x3FFFFull) << 42);
    }
};

inline LdStWord make_ldst_nop() {
    LdStWord w{};
    w.op = LdStOp::kNop;
    w.mask = 0u;
    w.swizzle = 0u;
    w.arg_reg = 0u;
    w.index_reg = 0u;
    return w;
}

inline LdStWord make_ldst_mov(uint8_t dst_reg, uint8_t ldst_arg_reg, uint8_t mask = 0x7u, uint8_t swz = 0x24u) {
    LdStWord w{};
    w.op = LdStOp::kLdStMov;
    w.reg = dst_reg;
    w.mask = mask;
    w.swizzle = swz; // xyzx = (0 | 1<<2 | 2<<4 | 0<<6) = 0x24
    w.arg_reg = ldst_arg_reg;
    w.index_reg = kLdStRegZero;
    return w;
}

inline LdStWord make_ld_attr(uint8_t dst_reg, uint32_t attr_idx, uint8_t mask = 0xFu, LdStOp op = LdStOp::kLdAttr32) {
    LdStWord w{};
    w.op = op;
    w.reg = dst_reg;
    w.mask = mask;
    w.swizzle = kSwzXYZW;
    w.arg_reg = kLdStRegZero;
    w.index_reg = kLdStRegZero;
    w.index_format = 1u; // primary attribute table, auto32
    w.signed_offset = static_cast<int32_t>(attr_idx << 9);
    return w;
}

inline LdStWord make_ld_vary(uint8_t dst_reg, uint32_t vary_idx, bool flat, bool perspective,
                             uint8_t mask = 0xFu, LdStOp op = LdStOp::kLdVary32) {
    LdStWord w{};
    w.op = op;
    w.reg = dst_reg;
    w.mask = mask;
    w.swizzle = kSwzXYZW;
    w.arg_reg = kLdStRegZero;
    w.index_reg = kLdStRegZero;
    w.index_format = 2u; // secondary table (varyings)
    w.signed_offset = static_cast<int32_t>((vary_idx << 9) | pack_varying_params(flat, perspective));
    return w;
}

inline LdStWord make_st_vary(uint8_t src_ldst_reg, uint32_t vary_idx, uint8_t mask = 0xFu,
                             LdStOp op = LdStOp::kStVary32) {
    LdStWord w{};
    w.op = op;
    w.reg = src_ldst_reg & 1u; // r26 -> 0, r27 -> 1
    w.mask = mask;
    w.swizzle = kSwzXYZW;
    w.arg_reg = kLdStRegZero;
    w.index_reg = kLdStRegZero;
    w.index_format = 2u; // secondary table (varyings)
    w.signed_offset = static_cast<int32_t>(vary_idx << 9);
    return w;
}

inline LdStWord make_ld_ubo128_imm(uint8_t dst_reg, uint32_t ubo_idx, uint32_t vec4_idx, uint8_t mask = 0xFu) {
    LdStWord w{};
    w.op = LdStOp::kLdUbo128;
    w.reg = dst_reg;
    w.mask = mask;
    w.swizzle = kSwzXYZW;
    // Pack UBO index immediate across arg_comp, arg_reg, bitsize_toggle, index_format (helpers.h)
    w.arg_comp = static_cast<uint8_t>(ubo_idx & 3u);
    w.arg_reg = static_cast<uint8_t>((ubo_idx >> 2) & 7u);
    w.bitsize_toggle = ((ubo_idx >> 5) & 1u) != 0u;
    w.index_format = static_cast<uint8_t>((ubo_idx >> 6) & 3u);
    w.index_reg = kLdStRegZero;
    w.signed_offset = static_cast<int32_t>((vec4_idx << 2) | 1u); // bit 0 = immediate UBO index
    return w;
}

inline LdStWord make_ld_mem(LdStOp op, uint8_t dst_reg, uint8_t base_ldst_reg, uint8_t base_comp,
                            uint8_t idx_ldst_reg, uint8_t idx_comp, int32_t byte_off = 0, uint8_t mask = 0xFu) {
    LdStWord w{};
    w.op = op;
    w.reg = dst_reg;
    w.mask = mask;
    w.swizzle = kSwzXYZW;
    w.arg_reg = base_ldst_reg;
    w.arg_comp = base_comp;
    w.bitsize_toggle = true; // 64-bit base pointer
    w.index_format = kIndexAddrU32;
    w.index_reg = idx_ldst_reg;
    w.index_comp = idx_comp;
    w.signed_offset = byte_off;
    return w;
}

inline LdStWord make_st_mem(LdStOp op, uint8_t src_ldst_reg, uint8_t base_ldst_reg, uint8_t base_comp,
                            uint8_t idx_ldst_reg, uint8_t idx_comp, int32_t byte_off = 0, uint8_t mask = 0xFu) {
    LdStWord w{};
    w.op = op;
    w.reg = src_ldst_reg & 1u;
    w.mask = mask;
    w.swizzle = kSwzXYZW;
    w.arg_reg = base_ldst_reg;
    w.arg_comp = base_comp;
    w.bitsize_toggle = true; // 64-bit base pointer
    w.index_format = kIndexAddrU32;
    w.index_reg = idx_ldst_reg;
    w.index_comp = idx_comp;
    w.signed_offset = byte_off;
    return w;
}

inline LdStWord make_ld_special(uint8_t dst_reg, uint32_t selector, uint8_t mask = 0xFu,
                                LdStOp op = LdStOp::kLdSpecial32F) {
    LdStWord w{};
    w.op = op;
    w.reg = dst_reg;
    w.mask = mask;
    w.swizzle = kSwzXYZW;
    w.arg_reg = kLdStRegZero;
    w.index_reg = kLdStRegZero;
    w.signed_offset = static_cast<int32_t>(selector << 9);
    return w;
}

// Pack two 60-bit Load/Store words into a 128-bit (16-byte) Midgard LD/ST bundle
inline void pack_ldst_bundle(uint8_t out[16], const LdStWord& w0, const LdStWord& w1, uint8_t next_tag = kTagBreak) {
    const uint64_t a = w0.pack60();
    const uint64_t b = w1.pack60();
    const uint64_t lo = uint64_t(kTagLdSt4 & 0xFu) | (uint64_t(next_tag & 0xFu) << 4) | (a << 8);
    const uint64_t hi = (a >> 56) | (b << 4);
    for (uint32_t i = 0; i < 8u; ++i) {
        out[i]      = static_cast<uint8_t>((lo >> (i * 8u)) & 0xFFu);
        out[8u + i] = static_cast<uint8_t>((hi >> (i * 8u)) & 0xFFu);
    }
}

// ---- Texture & Barrier Bundle (128 bits = 16 bytes) ----

enum class TexOp : uint8_t {
    kNormal     = 1,
    kGradient   = 2,
    kFetch      = 4,
    kBarrier    = 11,
    kDerivative = 13,
};

constexpr uint8_t kTexModeNormal = 1u;
constexpr uint8_t kTexModeShadow = 5u;
constexpr uint8_t kTexModeDfdx   = 0u;
constexpr uint8_t kTexModeDfdy   = 1u;

constexpr uint8_t kTexExecNone   = 3u;

constexpr uint8_t kSamplerFloat  = 1u;
constexpr uint8_t kSamplerUint   = 2u;
constexpr uint8_t kSamplerSint   = 3u;

struct TexWord {
    uint8_t  tag = kTagTex4;
    TexOp    op = TexOp::kNormal;
    uint8_t  mode = kTexModeNormal;
    uint8_t  exec = kTexExecNone;
    uint8_t  dim = 2u; // 0=Cube, 1=1D, 2=2D, 3=3D
    bool     lod_reg = false;
    bool     in_reg_sel = false;  // 0=r28, 1=r29
    uint8_t  in_swizzle = kSwzXYZW;
    uint8_t  sampler_type = kSamplerFloat;
    bool     out_reg_sel = false; // 0=r28, 1=r29
    uint8_t  mask = 0xFu;
    uint8_t  outmod = kOutModNone;
    uint8_t  out_swizzle = kSwzXYZW;
    uint8_t  out_of_order = 0u;
    uint16_t offset12 = 0u;
    uint8_t  bias = 0u;
    int8_t   bias_int = 0;
    uint16_t sampler_handle = 0u;
    uint16_t texture_handle = 0u;

    void encode(uint8_t out[16], uint8_t next_tag = kTagBreak) const {
        const uint64_t lo = uint64_t(tag & 0xFu) |
                            (uint64_t(next_tag & 0xFu) << 4) |
                            (uint64_t(uint8_t(op) & 0xFu) << 8) |
                            (uint64_t(mode & 0xFu) << 12) |
                            (uint64_t(exec & 3u) << 16) |
                            (uint64_t(dim & 3u) << 18) |
                            (lod_reg ? (1ull << 22) : 0ull) |
                            (1ull << 24) | // in_reg_full = 1 (32-bit)
                            (in_reg_sel ? (1ull << 25) : 0ull) |
                            (uint64_t(in_swizzle) << 27) |
                            (1ull << 37) | // out_full = 1 (32-bit)
                            (uint64_t(sampler_type & 3u) << 38) |
                            (out_reg_sel ? (1ull << 40) : 0ull) |
                            (uint64_t(mask & 0xFu) << 42) |
                            (uint64_t(outmod & 3u) << 46) |
                            (uint64_t(out_swizzle) << 48) |
                            (uint64_t(out_of_order & 0xFu) << 56);
        const uint64_t hi = (uint64_t(offset12 & 0xFFFu) << 4) |
                            (uint64_t(bias) << 16) |
                            (uint64_t(static_cast<uint8_t>(bias_int)) << 24) |
                            (uint64_t(sampler_handle) << 32) |
                            (uint64_t(texture_handle) << 48);
        for (uint32_t i = 0; i < 8u; ++i) {
            out[i]      = static_cast<uint8_t>((lo >> (i * 8u)) & 0xFFu);
            out[8u + i] = static_cast<uint8_t>((hi >> (i * 8u)) & 0xFFu);
        }
    }
};

// Texture/memory barrier instruction (TAG_TEXTURE_4_BARRIER, op = 11, cont = 1, last = 1)
inline void pack_barrier_bundle(uint8_t out[16], uint8_t next_tag = kTagBreak) {
    for (uint32_t i = 0; i < 16u; ++i) out[i] = 0u;
    const uint32_t w0 = uint32_t(kTagTex4Barrier & 0xFu) |
                        (uint32_t(next_tag & 0xFu) << 4) |
                        (uint32_t(TexOp::kBarrier) << 8) |
                        (1u << 16) | // cont
                        (1u << 17);  // last
    out[0] = static_cast<uint8_t>(w0 & 0xFFu);
    out[1] = static_cast<uint8_t>((w0 >> 8) & 0xFFu);
    out[2] = static_cast<uint8_t>((w0 >> 16) & 0xFFu);
    out[3] = static_cast<uint8_t>((w0 >> 24) & 0xFFu);
}

// Helper to patch the 4-bit next_tag lookahead nibble in byte 0 of any Midgard bundle
inline void patch_next_tag(uint8_t* bundle_bytes, uint8_t next_tag) {
    bundle_bytes[0] = static_cast<uint8_t>((bundle_bytes[0] & 0x0Fu) | ((next_tag & 0x0Fu) << 4));
}

} // namespace fb::midgard::isa
