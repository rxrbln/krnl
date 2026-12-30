// ARM Mali Bifrost (JM v7) ISA instruction & clause encoder
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"
#include "core/vec.h"

namespace gpu::shader { struct Module; }

namespace fb::bifrost::isa {

// ============================================================================
// Bifrost Clause Header & Control Enums (Panfrost compiler/bifrost/bifrost.h)
// ============================================================================

enum class MessageType : uint8_t {
    kNone      = 0u,
    kVarying   = 1u,
    kAttribute = 2u,
    kTex       = 3u,
    kVarTex    = 4u,
    kLoad      = 5u,
    kStore     = 6u,
    kAtomic    = 7u,
    kBarrier   = 8u,
    kBlend     = 9u,
    kTile      = 10u,
    kZStencil  = 12u,
    kAtest     = 13u,
    kJob       = 14u,
    k64Bit     = 15u,
};

enum class Flow : uint8_t {
    kEnd          = 0u, // End-of-shader
    kNbtbPc       = 1u,
    kNbtbUncond   = 2u,
    kNbtb         = 3u, // Non back-to-back, no reconvergence
    kBtbUncond    = 4u,
    kBtbNone      = 5u, // Back-to-back, no reconvergence
    kWeUncond     = 6u,
    kWe           = 7u,
};

enum class SrcPort : uint8_t {
    kPort0   = 0u,
    kPort1   = 1u,
    kPort2   = 2u,
    kStage   = 3u,
    kFauLo   = 4u,
    kFauHi   = 5u,
    kPassFma = 6u,
    kPassAdd = 7u,
};

enum class Clamp : uint8_t {
    kNone       = 0u,
    kClamp0Inf  = 1u,
    kClampM1To1 = 2u,
    kClamp0To1  = 3u,
};

enum class RoundMode : uint8_t {
    kNone = 0u, // Round to nearest even
    kRtp  = 1u, // Ceil (+inf)
    kRtn  = 2u, // Floor (-inf)
    kRtz  = 3u, // Trunc (toward zero)
};

enum class Cmpf : uint8_t {
    kEq = 0u,
    kGt = 1u,
    kGe = 2u,
    kNe = 3u,
    kLt = 4u,
    kLe = 5u,
};

enum class CmpResult : uint8_t {
    kI1 = 0u, // 0 / 1 (int)
    kF1 = 1u, // 0.0f / 1.0f
    kM1 = 2u, // 0 / 0xFFFFFFFF (bool mask)
};

// Bifrost FAU special indices
constexpr uint8_t kFauZero        = 0u;
constexpr uint8_t kFauLaneId      = 1u;
constexpr uint8_t kFauWarpId      = 2u;
constexpr uint8_t kFauCoreId      = 3u;
constexpr uint8_t kFauFbSize      = 4u;
constexpr uint8_t kFauAtestDatum  = 5u;
constexpr uint8_t kFauSample      = 6u;
constexpr uint8_t fau_blend_desc(uint8_t rt) { return uint8_t(8u + (rt & 7u)); }
constexpr uint8_t fau_uniform(uint8_t pair_idx) { return uint8_t(0x80u | (pair_idx & 0x7Fu)); }

// Embedded constant slot (0..5) -> FAU upper nibble (disassemble.c const_fau_to_idx inverse)
constexpr uint8_t fau_const_slot(uint8_t idx, uint64_t val64) {
    constexpr uint8_t kSlotMap[6] = {4u, 5u, 6u, 7u, 2u, 3u};
    const uint8_t hi = idx < 6u ? kSlotMap[idx] : 4u;
    return uint8_t((hi << 4) | (val64 & 0xFu));
}

// Preload register indices on Bifrost v7
constexpr uint8_t kRegPosPtrLo       = 58u;
constexpr uint8_t kRegPosPtrHi       = 59u;
constexpr uint8_t kRegVertexId       = 61u;
constexpr uint8_t kRegInstanceId     = 62u;
constexpr uint8_t kRegFragPosXy      = 59u;
constexpr uint8_t kRegCoverage       = 60u;
constexpr uint8_t kRegSampleId       = 61u;
// Compute preload registers (Bifrost v7 RSD Preload Compute)
constexpr uint8_t kRegLocalId        = 55u; // local invocation ID XYZ packed / X
constexpr uint8_t kRegWorkgroupIdX   = 56u;
constexpr uint8_t kRegWorkgroupIdY   = 57u;
constexpr uint8_t kRegWorkgroupIdZ   = 58u;
constexpr uint8_t kRegGlobalIdX      = 59u;
constexpr uint8_t kRegGlobalIdY      = 60u;
constexpr uint8_t kRegGlobalIdZ      = 61u;

// Clause Header (45 bits)
struct Header {
    uint8_t     ftz = 0u;
    bool        suppress_inf = false;
    bool        suppress_nan = false;
    uint8_t     float_exceptions = 0u;
    Flow        flow_control = Flow::kEnd;
    bool        terminate_discarded = false;
    bool        next_clause_prefetch = false;
    bool        staging_barrier = false;
    uint8_t     staging_register = 0u;
    uint8_t     dependency_wait = 0u;
    uint8_t     dependency_slot = 0u;
    MessageType message_type = MessageType::kNone;
    MessageType next_message_type = MessageType::kNone;
};

constexpr uint64_t pack_header(const Header& h) {
    return (uint64_t(h.ftz & 3u) << 5)
         | (h.suppress_inf ? (1ULL << 7) : 0ULL)
         | (h.suppress_nan ? (1ULL << 8) : 0ULL)
         | (uint64_t(h.float_exceptions & 3u) << 9)
         | (uint64_t(static_cast<uint8_t>(h.flow_control) & 7u) << 11)
         | (h.terminate_discarded ? (1ULL << 15) : 0ULL)
         | (h.next_clause_prefetch ? (1ULL << 16) : 0ULL)
         | (h.staging_barrier ? (1ULL << 17) : 0ULL)
         | (uint64_t(h.staging_register & 0x3Fu) << 18)
         | (uint64_t(h.dependency_wait) << 24)
         | (uint64_t(h.dependency_slot & 7u) << 32)
         | (uint64_t(static_cast<uint8_t>(h.message_type) & 0x1Fu) << 35)
         | (uint64_t(static_cast<uint8_t>(h.next_message_type) & 0x1Fu) << 40);
}

// ============================================================================
// Register Control Block (35 bits per tuple)
// ============================================================================

enum class RegOp : uint8_t {
    kIdle    = 0u,
    kRead    = 1u,
    kWrite   = 2u,
    kWriteLo = 3u,
    kWriteHi = 4u,
};

struct RegCtrl {
    uint8_t slot[4]{};
    bool    enabled[2]{};
    RegOp   slot2_op = RegOp::kIdle;
    RegOp   slot3_op = RegOp::kIdle;
    bool    slot3_fma = false;
    uint8_t fau_idx = 0u;
    bool    first_instruction = false;
};

constexpr uint8_t reg_mode_encode(RegOp s2, RegOp s3, bool s3_fma, bool first_ins) {
    if (s2 == RegOp::kIdle && s3 == RegOp::kIdle) {
        return first_ins ? 16u : 27u; // BIFROST_IDLE_1 : BIFROST_IDLE
    }
    if (s2 == RegOp::kRead) {
        if (s3 == RegOp::kIdle)    return 20u; // R_I
        if (s3 == RegOp::kWriteLo) return s3_fma ? 1u : 4u;
        if (s3 == RegOp::kWriteHi) return s3_fma ? 2u : 5u;
        if (s3 == RegOp::kWrite)   return s3_fma ? 3u : 6u;
    } else if (s2 == RegOp::kIdle) {
        if (s3 == RegOp::kWrite)   return s3_fma ? 17u : 21u;
        if (s3 == RegOp::kWriteLo) return s3_fma ? 18u : 22u;
        if (s3 == RegOp::kWriteHi) return s3_fma ? 19u : 23u;
    } else if (s2 == RegOp::kWrite && s3 == RegOp::kWrite && !s3_fma) {
        return 15u; // W_W_ADD (FMA writes slot 2, ADD writes slot 3)
    }
    return first_ins ? 16u : 27u;
}

inline uint64_t pack_regs(RegCtrl r) {
    // Ensure slot[1] > slot[0] when both enabled (required for 63-x trick)
    if (r.enabled[0] && r.enabled[1] && r.slot[1] < r.slot[0]) {
        const uint8_t tmp = r.slot[0];
        r.slot[0] = r.slot[1];
        r.slot[1] = tmp;
    }

    const uint8_t mode = reg_mode_encode(r.slot2_op, r.slot3_op, r.slot3_fma, r.first_instruction);
    uint32_t ctrl = 0u;
    bool r2_eq_r3 = false;

    if (r.first_instruction) {
        ctrl = (mode & 0x7u) | ((mode & 0x10u) >> 1);
        if (r.slot2_op == RegOp::kIdle || r.slot3_op == RegOp::kIdle) {
            r2_eq_r3 = true;
        }
    } else {
        ctrl = mode & 0xFu;
        r2_eq_r3 = (mode & 0x10u) != 0u;
    }

    uint32_t reg0 = 0u, reg1 = 0u, enc_ctrl = 0u;
    if (r.enabled[1]) {
        uint8_t s0 = r.slot[0];
        uint8_t s1 = r.slot[1];
        if (s0 > 31u) {
            s0 = uint8_t(63u - s0);
            s1 = uint8_t(63u - s1);
        }
        enc_ctrl = ctrl;
        reg1 = s1 & 0x3Fu;
        reg0 = s0 & 0x1Fu;
    } else {
        enc_ctrl = 0u;
        reg1 = (ctrl << 2) & 0x3Cu;
        if (r.enabled[0]) {
            reg1 |= (r.slot[0] >> 5) & 1u;
            reg0 = r.slot[0] & 0x1Fu;
        } else {
            reg1 |= 2u; // bit 1 set: slot 0 disabled
        }
    }

    uint8_t s2 = r.slot[2] & 0x3Fu;
    uint8_t s3 = r.slot[3] & 0x3Fu;
    if (r2_eq_r3) {
        if (r.slot2_op != RegOp::kIdle) s3 = s2;
        else                            s2 = s3;
    } else if (!r.first_instruction && s2 == s3) {
        // Mode expects r2 != r3; pick a distinct unused register for whichever side is idle
        if (r.slot2_op == RegOp::kIdle)      s2 = uint8_t((s3 + 1u) & 0x3Fu);
        else if (r.slot3_op == RegOp::kIdle) s3 = uint8_t((s2 + 1u) & 0x3Fu);
    }

    return uint64_t(r.fau_idx)
         | (uint64_t(s3) << 8)
         | (uint64_t(s2) << 14)
         | (uint64_t(reg0) << 20)
         | (uint64_t(reg1) << 25)
         | (uint64_t(enc_ctrl & 0xFu) << 31);
}

// ============================================================================
// FMA Unit Instruction Encoders (23 bits, bifrost/ISA.xml)
// ============================================================================

constexpr uint32_t fma_nop() { return 0x701963u; }

constexpr uint32_t fma_mov_i32(SrcPort s0) {
    return 0x701968u | (static_cast<uint32_t>(s0) & 7u);
}

constexpr uint32_t fma_fma_f32(SrcPort s0, SrcPort s1, SrcPort s2,
                               bool neg0 = false, bool neg1 = false, bool neg2 = false,
                               bool abs0 = false, bool abs1 = false, bool abs2 = false,
                               Clamp clamp = Clamp::kNone) {
    const uint32_t prod_neg = (neg0 != neg1) ? 1u : 0u;
    return (static_cast<uint32_t>(s0) & 7u)
         | ((static_cast<uint32_t>(s1) & 7u) << 3)
         | ((static_cast<uint32_t>(s2) & 7u) << 6)
         | (abs0 ? (1u << 12) : 0u)
         | ((static_cast<uint32_t>(clamp) & 3u) << 15)
         | (prod_neg << 17)
         | (neg2 ? (1u << 18) : 0u)
         | (abs1 ? (1u << 19) : 0u)
         | (abs2 ? (1u << 20) : 0u);
}

constexpr uint32_t fma_fadd_f32(SrcPort s0, SrcPort s1,
                                bool neg0 = false, bool neg1 = false,
                                bool abs0 = false, bool abs1 = false,
                                Clamp clamp = Clamp::kNone) {
    return 0x2c0000u
         | (static_cast<uint32_t>(s0) & 7u)
         | ((static_cast<uint32_t>(s1) & 7u) << 3)
         | (abs1 ? (1u << 6) : 0u)
         | (neg0 ? (1u << 7) : 0u)
         | (neg1 ? (1u << 8) : 0u)
         | (abs0 ? (1u << 12) : 0u)
         | ((static_cast<uint32_t>(clamp) & 3u) << 15);
}

constexpr uint32_t fma_fcmp_f32(SrcPort s0, SrcPort s1, Cmpf cmpf,
                                CmpResult res = CmpResult::kM1,
                                bool neg0 = false, bool neg1 = false,
                                bool abs0 = false, bool abs1 = false) {
    return 0x240000u
         | (static_cast<uint32_t>(s0) & 7u)
         | ((static_cast<uint32_t>(s1) & 7u) << 3)
         | (abs1 ? (1u << 6) : 0u)
         | (neg0 ? (1u << 7) : 0u)
         | (neg1 ? (1u << 8) : 0u)
         | (abs0 ? (1u << 12) : 0u)
         | ((static_cast<uint32_t>(cmpf) & 7u) << 13)
         | ((static_cast<uint32_t>(res) & 3u) << 16);
}

constexpr uint32_t fma_csel_f32(SrcPort s0, SrcPort s1, SrcPort s2, SrcPort s3, Cmpf cmpf) {
    if (cmpf == Cmpf::kLt || cmpf == Cmpf::kLe) {
        const SrcPort t = s0; s0 = s1; s1 = t;
        cmpf = (cmpf == Cmpf::kLt) ? Cmpf::kGt : Cmpf::kGe;
    }
    if (cmpf == Cmpf::kNe) {
        const SrcPort t = s2; s2 = s3; s3 = t;
        cmpf = Cmpf::kEq;
    }
    const uint32_t derived = (cmpf == Cmpf::kEq) ? 0u : (cmpf == Cmpf::kGt) ? 1u : 2u;
    return 0x2e0000u
         | (static_cast<uint32_t>(s0) & 7u)
         | ((static_cast<uint32_t>(s1) & 7u) << 3)
         | ((static_cast<uint32_t>(s2) & 7u) << 6)
         | ((static_cast<uint32_t>(s3) & 7u) << 9)
         | (derived << 12);
}

constexpr uint32_t fma_fround_f32(SrcPort s0, RoundMode r, bool neg0 = false, bool abs0 = false) {
    return 0x70c020u
         | (static_cast<uint32_t>(s0) & 7u)
         | (1u << 3) // widen0 = none
         | (abs0 ? (1u << 7) : 0u)
         | (neg0 ? (1u << 8) : 0u)
         | ((static_cast<uint32_t>(r) & 3u) << 9);
}

// Integer FMA-unit ops for compute addressing & buffer offsets (bifrost/ISA.xml)
constexpr uint32_t fma_iadd_i32(SrcPort s0, SrcPort s1) {
    return 0x440000u | (static_cast<uint32_t>(s0) & 7u) | ((static_cast<uint32_t>(s1) & 7u) << 3);
}
constexpr uint32_t fma_isub_i32(SrcPort s0, SrcPort s1) {
    return 0x441000u | (static_cast<uint32_t>(s0) & 7u) | ((static_cast<uint32_t>(s1) & 7u) << 3);
}
constexpr uint32_t fma_imul_i32(SrcPort s0, SrcPort s1) {
    return 0x450000u | (static_cast<uint32_t>(s0) & 7u) | ((static_cast<uint32_t>(s1) & 7u) << 3);
}
constexpr uint32_t fma_lshift_or_i32(SrcPort s0, SrcPort s1, SrcPort s2) {
    return 0x500000u | (static_cast<uint32_t>(s0) & 7u) | ((static_cast<uint32_t>(s1) & 7u) << 3)
         | ((static_cast<uint32_t>(s2) & 7u) << 6);
}
constexpr uint32_t fma_u32_to_f32(SrcPort s0) {
    return 0x70c800u | (static_cast<uint32_t>(s0) & 7u);
}
constexpr uint32_t fma_s32_to_f32(SrcPort s0) {
    return 0x70c400u | (static_cast<uint32_t>(s0) & 7u);
}

// ============================================================================
// ADD Unit Instruction Encoders (20 bits, bifrost/ISA.xml)
// ============================================================================

constexpr uint32_t add_nop() { return 0x3d964u; }

constexpr uint32_t add_mov_i32(SrcPort s0) {
    return 0x3d968u | (static_cast<uint32_t>(s0) & 7u);
}

constexpr uint32_t add_fadd_f32(SrcPort s0, SrcPort s1,
                                bool neg0 = false, bool neg1 = false,
                                bool abs0 = false, bool abs1 = false,
                                Clamp clamp = Clamp::kNone) {
    return 0x20000u
         | (static_cast<uint32_t>(s0) & 7u)
         | ((static_cast<uint32_t>(s1) & 7u) << 3)
         | (abs1 ? (1u << 6) : 0u)
         | (neg0 ? (1u << 7) : 0u)
         | (neg1 ? (1u << 8) : 0u)
         | ((static_cast<uint32_t>(clamp) & 3u) << 11)
         | (abs0 ? (1u << 15) : 0u);
}

constexpr uint32_t add_fmax_f32(SrcPort s0, SrcPort s1,
                                bool neg0 = false, bool neg1 = false,
                                bool abs0 = false, bool abs1 = false,
                                Clamp clamp = Clamp::kNone) {
    return (static_cast<uint32_t>(s0) & 7u)
         | ((static_cast<uint32_t>(s1) & 7u) << 3)
         | (abs1 ? (1u << 6) : 0u)
         | (neg0 ? (1u << 7) : 0u)
         | (neg1 ? (1u << 8) : 0u)
         | ((static_cast<uint32_t>(clamp) & 3u) << 11)
         | (abs0 ? (1u << 15) : 0u);
}

constexpr uint32_t add_fmin_f32(SrcPort s0, SrcPort s1,
                                bool neg0 = false, bool neg1 = false,
                                bool abs0 = false, bool abs1 = false,
                                Clamp clamp = Clamp::kNone) {
    return 0x10000u | add_fmax_f32(s0, s1, neg0, neg1, abs0, abs1, clamp);
}

constexpr uint32_t add_frcp_f32(SrcPort s0, bool neg0 = false, bool abs0 = false) {
    return 0x66000u
         | (static_cast<uint32_t>(s0) & 7u)
         | (neg0 ? (1u << 3) : 0u)
         | (abs0 ? (1u << 4) : 0u);
}

constexpr uint32_t add_frsq_f32(SrcPort s0, bool neg0 = false, bool abs0 = false) {
    return 0x66100u
         | (static_cast<uint32_t>(s0) & 7u)
         | (neg0 ? (1u << 3) : 0u)
         | (abs0 ? (1u << 4) : 0u);
}

// LD_VAR_IMM (f32): vecsize_m1 = 0..3 (1..4 components), sample_update: 0=center+store, 10=center+clobber
constexpr uint32_t add_ld_var_imm_f32(SrcPort sample_src, uint8_t index,
                                      uint8_t vecsize_m1 = 3u, uint8_t sample_update = 0u) {
    return 0x50000u
         | (static_cast<uint32_t>(sample_src) & 7u)
         | ((uint32_t(index) & 0x1Fu) << 3)
         | ((uint32_t(vecsize_m1) & 3u) << 8)
         | ((uint32_t(sample_update) & 0xFu) << 10);
}

// LD_VAR_FLAT_IMM (f32): function = 3 (none)
constexpr uint32_t add_ld_var_flat_imm_f32(uint8_t index, uint8_t vecsize_m1 = 3u) {
    return 0x53800u
         | 3u
         | ((uint32_t(index) & 0x1Fu) << 3)
         | ((uint32_t(vecsize_m1) & 3u) << 8);
}

// LD_ATTR_IMM (f32): register_format = 1 (f32)
constexpr uint32_t add_ld_attr_imm_f32(SrcPort vid_src, SrcPort iid_src,
                                       uint8_t attr_idx, uint8_t vecsize_m1 = 3u) {
    return 0x40000u
         | (static_cast<uint32_t>(vid_src) & 7u)
         | ((static_cast<uint32_t>(iid_src) & 7u) << 3)
         | ((uint32_t(attr_idx) & 0xFu) << 6)
         | ((uint32_t(vecsize_m1) & 3u) << 11)
         | (1u << 13);
}

// ST_CVT (vertex position / varying store): staging read from clause.staging_register
constexpr uint32_t add_st_cvt(SrcPort ptr_lo, SrcPort ptr_hi, SrcPort fmt_src, uint8_t vecsize_m1 = 3u) {
    return 0xc9800u
         | (static_cast<uint32_t>(ptr_lo) & 7u)
         | ((static_cast<uint32_t>(ptr_hi) & 7u) << 3)
         | ((static_cast<uint32_t>(fmt_src) & 7u) << 6)
         | ((uint32_t(vecsize_m1) & 3u) << 9);
}

// ATEST (f32 alpha): widen1 = 1 (none)
constexpr uint32_t add_atest(SrcPort cov_src, SrcPort alpha_src) {
    return 0xc8f00u
         | (static_cast<uint32_t>(cov_src) & 7u)
         | ((static_cast<uint32_t>(alpha_src) & 7u) << 3)
         | (1u << 6);
}

// BLEND: staging read from color regs, src0=coverage, src1=blend_desc.lo, src2=blend_desc.hi
constexpr uint32_t add_blend(SrcPort cov_src, SrcPort desc_lo_src, SrcPort desc_hi_src) {
    return 0xca800u
         | (static_cast<uint32_t>(cov_src) & 7u)
         | ((static_cast<uint32_t>(desc_lo_src) & 7u) << 3)
         | ((static_cast<uint32_t>(desc_hi_src) & 7u) << 6);
}

// TEXS_2D.f32: staging write 4 f32 regs
constexpr uint32_t add_texs_2d_f32(SrcPort u_src, SrcPort v_src,
                                   uint8_t tex_idx, uint8_t samp_idx,
                                   bool zero_lod = true, bool skip = false) {
    return 0x58000u
         | (static_cast<uint32_t>(u_src) & 7u)
         | ((static_cast<uint32_t>(v_src) & 7u) << 3)
         | ((uint32_t(tex_idx) & 7u) << 6)
         | (skip ? (1u << 9) : 0u)
         | ((uint32_t(samp_idx) & 7u) << 10)
         | (zero_lod ? (1u << 13) : 0u);
}

// DISCARD.f32: widen0=none, widen1=none (derived[10:8] = 4)
constexpr uint32_t add_discard_f32(SrcPort s0, SrcPort s1, Cmpf cmpf) {
    if (cmpf == Cmpf::kGt || cmpf == Cmpf::kGe) {
        const SrcPort t = s0; s0 = s1; s1 = t;
        cmpf = (cmpf == Cmpf::kGt) ? Cmpf::kLt : Cmpf::kLe;
    }
    const uint32_t derived = (cmpf == Cmpf::kEq) ? 0u : (cmpf == Cmpf::kNe) ? 1u : (cmpf == Cmpf::kLt) ? 2u : 3u;
    return 0xc8800u
         | (static_cast<uint32_t>(s0) & 7u)
         | ((static_cast<uint32_t>(s1) & 7u) << 3)
         | (derived << 6)
         | (4u << 8);
}

// Compute global/shared buffer loads, stores, and workgroup barrier (bifrost/ISA.xml)
// seg: 0 = global, 1 = wls (shared)
constexpr uint32_t add_load_i32(SrcPort addr_lo, SrcPort addr_hi, uint8_t seg = 0u) {
    return 0xc0000u | (static_cast<uint32_t>(addr_lo) & 7u) | ((static_cast<uint32_t>(addr_hi) & 7u) << 3)
         | ((uint32_t(seg) & 3u) << 6);
}
constexpr uint32_t add_load_i128(SrcPort addr_lo, SrcPort addr_hi, uint8_t seg = 0u) {
    return 0xc0c00u | (static_cast<uint32_t>(addr_lo) & 7u) | ((static_cast<uint32_t>(addr_hi) & 7u) << 3)
         | ((uint32_t(seg) & 3u) << 6);
}
constexpr uint32_t add_store_i32(SrcPort addr_lo, SrcPort addr_hi, uint8_t seg = 0u) {
    return 0xc4000u | (static_cast<uint32_t>(addr_lo) & 7u) | ((static_cast<uint32_t>(addr_hi) & 7u) << 3)
         | ((uint32_t(seg) & 3u) << 6);
}
constexpr uint32_t add_store_i128(SrcPort addr_lo, SrcPort addr_hi, uint8_t seg = 0u) {
    return 0xc4c00u | (static_cast<uint32_t>(addr_lo) & 7u) | ((static_cast<uint32_t>(addr_hi) & 7u) << 3)
         | ((uint32_t(seg) & 3u) << 6);
}
constexpr uint32_t add_barrier() {
    return 0x3d970u; // BARRIER (MessageType::kBarrier)
}

// ============================================================================
// 78-bit Tuple & 128-bit Clause Quadword Packing (bi_pack.c exact layout)
// ============================================================================

struct PackedTuple {
    uint64_t lo = 0; // bits [63:0]
    uint16_t hi = 0; // bits [77:64] (14 bits)
};

constexpr PackedTuple pack_tuple(uint64_t regs35, uint32_t fma23, uint32_t add20) {
    const uint64_t a = add20 & 0xFFFFFu;
    const uint64_t f = fma23 & 0x7FFFFFu;
    const uint64_t r = regs35 & ((1ULL << 35) - 1ULL);
    return {
        r | (f << 35) | ((a & 0x3Fu) << 58),
        static_cast<uint16_t>(a >> 6)
    };
}

struct Quadword {
    uint64_t lo = 0;
    uint64_t hi = 0;
};
static_assert(sizeof(Quadword) == 16);

namespace detail {

enum Subword : uint8_t {
    kLit0 = 0, kLit1, kLit2, kLit3, kLit4, kLit5, kLit6, kLit7,
    kT0 = 8, kT1, kT2, kT3, kT4, kT5, kT6, kT7,
    kHdr = 16, kRes = 17, kEc = 18, kM = 19, kZ = 20,
    kU0 = 32, kU1, kU2, kU3, kU4, kU5, kU6, kU7,
    kU23 = 55, kU56 = 88,
};

struct ClauseFmt {
    uint8_t fmt;
    uint8_t pos;
    Subword t1, t2, t3;
    Subword s0_s3, s4, s5_s6, s7;
};

inline constexpr ClauseFmt kFormats[14] = {
    {  0, 0, kLit0, kLit5, kU0,   kT0, kT0, kHdr, kHdr },
    {  0, 0, kZ,    kLit1, kU0,   kT0, kT0, kHdr, kHdr },
    {  1, 1, kZ,    kLit0, kLit3, kT1, kT1, kRes, kU1  },
    {  2, 1, kLit0, kLit4, kU1,   kT1, kT1, kT2,  kT2  },
    {  3, 2, kZ,    kLit0, kLit4, kEc, kM,  kT2,  kU2  },
    {  4, 2, kLit0, kLit0, kLit1, kT3, kT3, kT2,  kU23 },
    {  4, 2, kZ,    kLit0, kLit5, kT3, kT3, kT2,  kU23 },
    {  5, 2, kLit2, kU3,   kU2,   kT3, kT3, kT2,  kEc  },
    {  6, 3, kZ,    kLit2, kU4,   kT4, kT4, kEc,  kEc  },
    {  7, 3, kLit1, kLit4, kU4,   kT4, kT4, kT5,  kT5  },
    {  8, 4, kZ,    kLit0, kLit6, kEc, kM,  kT5,  kU5  },
    {  9, 4, kZ,    kLit0, kLit7, kT6, kT6, kT5,  kU56 },
    { 10, 4, kLit3, kU6,   kU5,   kT6, kT6, kT5,  kEc  },
    { 11, 5, kZ,    kLit3, kU7,   kT7, kT7, kEc,  kEc  },
};

inline uint8_t tuple_upper(uint8_t idx, const PackedTuple* tuples) {
    return static_cast<uint8_t>((tuples[idx].hi >> 11) & 7u);
}

inline uint64_t tuple_bits(uint8_t idx, const PackedTuple* tuples, unsigned off, unsigned nbits) {
    const PackedTuple& t = tuples[idx];
    const uint64_t lo = t.lo >> off;
    const uint64_t hi = (off == 0u) ? 0ULL
                      : (off > 64u) ? (uint64_t(t.hi) >> (off - 64u))
                                    : (uint64_t(t.hi) << (64u - off));
    return (lo | hi) & ((1ULL << nbits) - 1ULL);
}

inline uint8_t pack_lu(Subword w, const PackedTuple* tuples) {
    return (w >= kU0) ? tuple_upper(uint8_t(w - kU0), tuples) : uint8_t(w - kLit0);
}

inline Quadword pack_format_word(uint8_t fmt_idx, const PackedTuple* tuples,
                                 uint64_t header, uint64_t ec0, uint16_t m0, bool z) {
    const ClauseFmt& f = kFormats[fmt_idx];
    uint8_t sync = uint8_t((pack_lu(f.t3, tuples) << 0) | (pack_lu(f.t2, tuples) << 3));
    sync |= uint8_t(((f.t1 == kZ) ? (z ? 1u : 0u) : uint32_t(f.t1 - kLit0)) << 6);

    const uint64_t s0_s3 = (f.s0_s3 == kEc) ? ec0 : tuple_bits(uint8_t(f.s0_s3 - kT0), tuples, 0u, 60u);

    auto sub15 = [&](Subword w, unsigned tuple_sub) -> uint16_t {
        if (w == kHdr) return static_cast<uint16_t>((header >> 30) & 0x7FFFu);
        if (w == kM)   return m0;
        if (w == kEc)  return static_cast<uint16_t>((f.fmt == 5u || f.fmt == 10u) ? (ec0 & 0x7FFFu) : ((ec0 >> 45) & 0x7FFFu));
        if (w == kU23) return static_cast<uint16_t>((tuple_upper(2u, tuples) << 12) | (tuple_upper(3u, tuples) << 9));
        if (w == kU56) return static_cast<uint16_t>((tuple_upper(5u, tuples) << 12) | (tuple_upper(6u, tuples) << 9));
        if (w >= kU0 && w <= kU7) return static_cast<uint16_t>(tuple_upper(uint8_t(w - kU0), tuples) << 12);
        return static_cast<uint16_t>(tuple_bits(uint8_t(w - kT0), tuples, tuple_sub * 15u, 15u));
    };

    const uint16_t s4 = sub15(f.s4, 4u);
    uint32_t s5_s6 = 0u;
    if (f.s5_s6 == kHdr)      s5_s6 = static_cast<uint32_t>(header & 0x3FFFFFFFu);
    else if (f.s5_s6 == kRes) s5_s6 = 0u;
    else if (f.s5_s6 == kEc)  s5_s6 = static_cast<uint32_t>((ec0 >> 15) & 0x3FFFFFFFu);
    else {
        const unsigned ts = (f.fmt == 2u || f.fmt == 7u) ? 0u : 3u;
        s5_s6 = static_cast<uint32_t>(tuple_bits(uint8_t(f.s5_s6 - kT0), tuples, ts * 15u, 30u));
    }
    const uint16_t s7 = sub15(f.s7, 2u);

    Quadword q{};
    q.lo = uint64_t(sync) | ((s0_s3 & ((1ULL << 56) - 1ULL)) << 8);
    q.hi = (s0_s3 >> 56) | (uint64_t(s4) << 4) | (uint64_t(s5_s6) << 19) | (uint64_t(s7) << 49);
    return q;
}

inline Quadword pack_const_word(uint8_t tuple_count, uint8_t word_idx, bool more,
                                uint64_t c0, uint64_t c1) {
    static constexpr uint8_t kPosLut[8][3] = {
        {0, 0, 0}, {1, 0, 0}, {3, 0, 0}, {2, 5, 0},
        {4, 8, 0}, {7, 11, 14}, {6, 10, 13}, {9, 12, 0},
    };
    const uint64_t pos = kPosLut[tuple_count - 1u][word_idx] & 0xFu;
    const uint64_t tag = more ? 0x3ULL : 0x7ULL; // BIFROST_FMTC_CONSTANTS : BIFROST_FMTC_FINAL
    const uint64_t imm1 = (c0 >> 4) & ((1ULL << 60) - 1ULL);
    const uint64_t imm2 = (c1 >> 4) & ((1ULL << 60) - 1ULL);
    Quadword q{};
    q.lo = pos | (tag << 4) | (imm1 << 8);
    q.hi = (imm1 >> 56) | (imm2 << 4);
    return q;
}

} // namespace detail

struct Clause {
    Header      header{};
    PackedTuple tuples[8]{};
    uint8_t     tuple_count = 0u;
    uint64_t    constants[6]{};
    uint8_t     constant_count = 0u;
};

// Emit a Bifrost clause (1..8 tuples + 0..6 64-bit constants) into little-endian quadwords.
inline bool emit_clause(const Clause& c, gpu::Vec<Quadword>& out) {
    if (c.tuple_count < 1u || c.tuple_count > 8u || c.constant_count > 6u) return false;

    const bool ec0_packed = (c.tuple_count == 3u || c.tuple_count == 5u ||
                             c.tuple_count == 6u || c.tuple_count == 8u);
    const uint8_t eff_consts = (ec0_packed && c.constant_count == 0u) ? 1u : c.constant_count;
    const uint8_t rem_consts = static_cast<uint8_t>(eff_consts - (ec0_packed ? 1u : 0u));
    const uint8_t const_quads = static_cast<uint8_t>((rem_consts + 1u) / 2u);

    const uint64_t hdr = pack_header(c.header);
    const uint64_t ec0 = (c.constants[0] >> 4) & ((1ULL << 60) - 1ULL);

    static constexpr uint8_t kCounts[8] = {1, 2, 3, 3, 4, 5, 5, 6};
    static constexpr uint8_t kIndices[8][6] = {
        {1, 0, 0, 0, 0, 0},
        {0, 2, 0, 0, 0, 0},
        {0, 3, 4, 0, 0, 0},
        {0, 3, 6, 0, 0, 0},
        {0, 3, 7, 8, 0, 0},
        {0, 3, 5, 9, 10, 0},
        {0, 3, 5, 9, 11, 0},
        {0, 3, 5, 9, 12, 13},
    };

    const uint8_t nq = kCounts[c.tuple_count - 1u];
    const bool z = (const_quads == 0u);
    for (uint8_t p = 0u; p < nq; ++p) {
        Quadword q = detail::pack_format_word(kIndices[c.tuple_count - 1u][p],
                                              c.tuples, hdr, ec0, 0u, z);
        q.lo = abi::cpu_to_le64(q.lo);
        q.hi = abi::cpu_to_le64(q.hi);
        if (!out.push(q)) return false;
    }

    for (uint8_t w = 0u; w < const_quads; ++w) {
        const uint8_t base = static_cast<uint8_t>(w * 2u + (ec0_packed ? 1u : 0u));
        const uint64_t c0 = base < 6u ? c.constants[base] : 0ULL;
        const uint64_t c1 = (base + 1u) < 6u ? c.constants[base + 1u] : 0ULL;
        Quadword q = detail::pack_const_word(c.tuple_count, w, (w + 1u) < const_quads, c0, c1);
        q.lo = abi::cpu_to_le64(q.lo);
        q.hi = abi::cpu_to_le64(q.hi);
        if (!out.push(q)) return false;
    }
    return true;
}

// IEEE CRC-32 checksum over encoded shader bytes (for shader caching and integrity tests)
inline uint32_t shader_crc32(const void* data, size_t bytes) {
    const auto* p = static_cast<const uint8_t*>(data);
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < bytes; ++i) {
        crc ^= p[i];
        for (unsigned b = 0; b < 8u; ++b) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

// ============================================================================
// Compiled Bifrost Shader Program (lowered from gpu::shader::Module IR)
// ============================================================================

struct UniformBinding {
    uint16_t buf = 0;
    uint32_t word_off = 0; // 32-bit word offset in constant buffer
    uint8_t  push_word = 0; // 32-bit word index in push uniform buffer (0..127)
};

struct CompiledShader {
    gpu::Vec<Quadword> code;
    uint32_t crc32 = 0;
    bool     is_fragment = true;
    bool     is_compute = false;
    uint8_t  varying_count = 0;
    uint8_t  varying_inputs[8]{};  // IR input indices mapped to varying slots 0..7
    bool     varying_flat[8]{};
    uint8_t  vs_varying_count = 0; // VS non-position outputs written to varying buffer
    uint8_t  vs_var_base_push_word = 0xFFu; // push uniform pair holding VS varying output buffer VA
    uint8_t  texture_count = 0;
    uint8_t  sampler_count = 0;
    uint8_t  tex_units[8]{};       // IR sampler unit for hardware tex/sampler slot 0..7
    uint8_t  attr_count = 0;
    uint8_t  push_uniform_words = 0;
    UniformBinding uniforms[64]{};
    uint8_t  uniform_count = 0;
    uint32_t sbuf_mask = 0;        // bitmask of compute storage buffers 0..7
    uint8_t  sbuf_push_word[8]{};  // even push_word index holding 64-bit GPU VA for each sbuf
    uint32_t local_size[3]{1u, 1u, 1u};
    uint32_t shared_bytes = 0;
    bool     uses_discard = false;
    bool     uses_barrier = false;
    bool     preload_coverage = true;
    bool     preload_sample_id = false;
    bool     preload_frag_pos = false;
    bool     preload_vertex_id = false;
    bool     preload_instance_id = false;
    bool     preload_pos_ptr = false;
    bool     preload_local_id = false;
    bool     preload_wg_id = false;
    bool     preload_global_id = false;
    uint32_t max_reg_used = 4;
};

// Lower a validated gpu::shader::Module (vertex, fragment, or compute) into Bifrost ISA clauses.
bool compile_shader(const gpu::shader::Module& ir, CompiledShader& out);

// Convenience emitters for standard built-in shaders (solid, vertex-colored, textured)
bool emit_solid_fs(float r, float g, float b, float a, CompiledShader& out);
bool emit_varying_color_fs(uint8_t var_idx, bool flat, CompiledShader& out);
bool emit_textured_fs(uint8_t uv_var_idx, uint8_t tex_slot, bool modulate_color,
                      uint8_t color_var_idx, CompiledShader& out);

} // namespace fb::bifrost::isa
