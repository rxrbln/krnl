// ARM Mali-400 (Utgard) Pixel Processor VLIW instruction encoder
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"

namespace fb::pp {

// IEEE-754 float32 -> float16 (round to nearest even) for PP inline constants and uniforms.
inline uint16_t f32_bits_to_f16(uint32_t bits) {
    const uint32_t sign = (bits >> 16) & 0x8000u;
    const int32_t exp = int32_t((bits >> 23) & 0xFFu) - 127;
    const uint32_t mant = bits & 0x7FFFFFu;

    if (exp == 128) {
        // Inf or NaN
        return static_cast<uint16_t>(sign | 0x7C00u | (mant ? (0x200u | (mant >> 13)) : 0u));
    }
    if (exp > 15) {
        // Clamp overflow to max finite FP16 (65504.0) or Inf
        return static_cast<uint16_t>(sign | 0x7C00u);
    }
    if (exp >= -14) {
        const uint32_t he = uint32_t(exp + 15);
        uint32_t hm = mant >> 13;
        const uint32_t rem = mant & 0x1FFFu;
        if (rem > 0x1000u || (rem == 0x1000u && (hm & 1u))) {
            ++hm;
            if (hm == 0x400u) {
                hm = 0u;
                if (he + 1u >= 31u) return static_cast<uint16_t>(sign | 0x7C00u);
                return static_cast<uint16_t>(sign | ((he + 1u) << 10));
            }
        }
        return static_cast<uint16_t>(sign | (he << 10) | hm);
    }
    if (exp >= -24) {
        // Subnormal
        const uint32_t m = mant | 0x800000u;
        const uint32_t shift = uint32_t(-14 - exp) + 13u;
        uint32_t hm = m >> shift;
        const uint32_t half = 1u << (shift - 1u);
        const uint32_t rem = m & ((1u << shift) - 1u);
        if (rem > half || (rem == half && (hm & 1u))) ++hm;
        return static_cast<uint16_t>(sign | hm);
    }
    return static_cast<uint16_t>(sign);
}

inline uint16_t f32_to_f16(float f) {
    return f32_bits_to_f16(__builtin_bit_cast(uint32_t, f));
}

// PP VLIW field slot indices (matching Mesa Lima ir/pp/codegen.h)
enum FieldSlot : uint8_t {
    kFieldVarying   = 0u,
    kFieldSampler   = 1u,
    kFieldUniform   = 2u,
    kFieldVec4Mul   = 3u,
    kFieldFloatMul  = 4u,
    kFieldVec4Acc   = 5u,
    kFieldFloatAcc  = 6u,
    kFieldCombine   = 7u,
    kFieldTempWrite = 8u,
    kFieldBranch    = 9u,
    kFieldConst0    = 10u,
    kFieldConst1    = 11u,
    kFieldCount     = 12u,
};

inline constexpr uint8_t kFieldBits[kFieldCount] = {
    34u, 62u, 41u, 43u, 30u, 44u, 31u, 30u, 41u, 73u, 64u, 64u
};

// Special vec4 register indices (general purpose registers are 0..5; 0 = frag_color)
constexpr uint8_t kRegFragColor = 0u;
constexpr uint8_t kRegConst0    = 12u;
constexpr uint8_t kRegConst1    = 13u;
constexpr uint8_t kRegTexture   = 14u;
constexpr uint8_t kRegUniform   = 15u;
constexpr uint8_t kRegDiscard   = 15u;

// Swizzle helper: 4 x 2-bit lane selectors (x=0, y=1, z=2, w=3)
constexpr uint8_t pack_swz(uint8_t x, uint8_t y, uint8_t z, uint8_t w) {
    return uint8_t((x & 3u) | ((y & 3u) << 2) | ((z & 3u) << 4) | ((w & 3u) << 6));
}
constexpr uint8_t kSwzXyzw = pack_swz(0u, 1u, 2u, 3u);
constexpr uint8_t swz_splat(uint8_t c) { return pack_swz(c, c, c, c); }

enum class OutMod : uint8_t {
    kNone          = 0u,
    kClampFraction = 1u, // clamp [0, 1]
    kClampPositive = 2u, // clamp [0, +inf)
    kRound         = 3u,
};

// Vec4 / Float Mul ops (0..7 = multiply with power-of-2 shift; 0 = shift 0)
enum class MulOp : uint8_t {
    kMul  = 0x00u,
    kMul2 = 0x01u, // product scaled by two
    kNot  = 0x08u,
    kAnd  = 0x09u,
    kOr   = 0x0Au,
    kXor  = 0x0Bu,
    kNe   = 0x0Cu,
    kGt   = 0x0Du,
    kGe   = 0x0Eu,
    kEq   = 0x0Fu,
    kMin  = 0x10u,
    kMax  = 0x11u,
    kMov  = 0x1Fu, // result = arg0
};

// Vec4 / Float Acc ops
enum class AccOp : uint8_t {
    kAdd   = 0x00u,
    kFract = 0x04u,
    kNe    = 0x08u,
    kGt    = 0x09u,
    kGe    = 0x0Au,
    kEq    = 0x0Bu,
    kFloor = 0x0Cu,
    kCeil  = 0x0Du,
    kMin   = 0x0Eu,
    kMax   = 0x0Fu,
    kSum3  = 0x10u, // vec4_acc only: x + y + z
    kSum4  = 0x11u, // vec4_acc only: x + y + z + w
    kDfdx  = 0x14u,
    kDfdy  = 0x15u,
    kSel   = 0x17u, // (^fmul ? arg0 : arg1)
    kMov   = 0x1Fu, // vec4_acc: result = arg0; float_acc: result = arg1
};

// Result combiner scalar ops
enum class CombineOp : uint8_t {
    kRcp   = 0u,
    kMov   = 1u,
    kSqrt  = 2u,
    kRsqrt = 3u,
    kExp2  = 4u,
    kLog2  = 5u,
    kSin   = 6u,
    kCos   = 7u,
    kAtan  = 8u,
    kAtan2 = 9u,
};

// ============================================================================
// Variable-Length VLIW Field Structs (encoded bit-exact via BitWriter)
// ============================================================================

struct VaryingField {
    bool    active = false;
    bool    from_reg = false;
    uint8_t perspective = 0u;   // 0=none, 2=z, 3=w
    uint8_t source_type = 0u;   // imm: 0=varying, 2=fragcoord/cube, 3=pointcoord/frontface; reg: 1=generic
    // imm mode fields
    uint8_t alignment = 3u;     // 0=float, 1=vec2, 3=vec4
    uint8_t offset_vector = 15u;// 15 = direct (no register offset)
    uint8_t offset_scalar = 0u;
    uint8_t index = 0u;         // varying index
    // reg mode fields
    bool    normalize = false;
    uint8_t src_reg = 0u;
    bool    src_neg = false;
    bool    src_abs = false;
    uint8_t src_swizzle = kSwzXyzw;
    // common dest
    uint8_t dest = kRegFragColor;
    uint8_t mask = 0xFu;
};

struct SamplerField {
    bool     active = false;
    uint8_t  lod_bias = 0u;
    uint8_t  index_offset = 0u;
    bool     explicit_lod = false;
    bool     lod_bias_en = false;
    uint8_t  type = 0x00u;      // 0x00 = generic (2D/3D/rect), 0x1F = cube
    bool     offset_en = false;
    uint16_t index = 0u;        // sampler / texture unit index
};

struct UniformField {
    bool     active = false;
    uint8_t  source = 0u;       // 0 = uniform, 3 = temporary
    uint8_t  alignment = 2u;    // 0=float, 1=vec2, 2=vec4
    uint8_t  offset_reg = 0u;
    bool     offset_en = false;
    uint16_t index = 0u;        // index in uniform buffer (in units of alignment)
};

struct Vec4MulField {
    bool    active = false;
    uint8_t arg0_src = 0u;
    uint8_t arg0_swz = kSwzXyzw;
    bool    arg0_abs = false;
    bool    arg0_neg = false;
    uint8_t arg1_src = 0u;
    uint8_t arg1_swz = 0u;
    bool    arg1_abs = false;
    bool    arg1_neg = false;
    uint8_t dest = 0u;
    uint8_t mask = 0xFu;
    OutMod  outmod = OutMod::kNone;
    MulOp   op = MulOp::kMov;
};

struct FloatMulField {
    bool    active = false;
    uint8_t arg0_src = 0u; // scalar reg (vec4_reg * 4 + lane)
    bool    arg0_abs = false;
    bool    arg0_neg = false;
    uint8_t arg1_src = 0u;
    bool    arg1_abs = false;
    bool    arg1_neg = false;
    uint8_t dest = 0u;
    bool    output_en = true;
    OutMod  outmod = OutMod::kNone;
    MulOp   op = MulOp::kMov;
};

struct Vec4AccField {
    bool    active = false;
    uint8_t arg0_src = 0u;
    uint8_t arg0_swz = kSwzXyzw;
    bool    arg0_abs = false;
    bool    arg0_neg = false;
    uint8_t arg1_src = 0u;
    uint8_t arg1_swz = 0u;
    bool    arg1_abs = false;
    bool    arg1_neg = false;
    uint8_t dest = 0u;
    uint8_t mask = 0xFu;
    OutMod  outmod = OutMod::kNone;
    AccOp   op = AccOp::kMov;
    bool    mul_in = false; // take arg0 from vec4_mul output in same instruction
};

struct FloatAccField {
    bool    active = false;
    uint8_t arg0_src = 0u;
    bool    arg0_abs = false;
    bool    arg0_neg = false;
    uint8_t arg1_src = 0u;
    bool    arg1_abs = false;
    bool    arg1_neg = false;
    uint8_t dest = 0u;
    bool    output_en = true;
    OutMod  outmod = OutMod::kNone;
    AccOp   op = AccOp::kMov;
    bool    mul_in = false; // take arg0 from float_mul output in same instruction
};

struct CombineField {
    bool      active = false;
    bool      dest_vec = false;
    bool      src_vec = false;
    CombineOp op = CombineOp::kMov;
    bool      arg1_abs = false;
    bool      arg1_neg = false;
    uint8_t   arg1_src = 0u;
    bool      arg0_abs = false;
    bool      arg0_neg = false;
    uint8_t   arg0_src = 0u;
    OutMod    outmod = OutMod::kNone;
    uint8_t   dest = 0u;
    // vector mode (scalar * vec4)
    uint8_t   vec_arg1_swz = kSwzXyzw;
    uint8_t   vec_arg1_src = 0u;
    uint8_t   vec_mask = 0xFu;
    uint8_t   vec_dest = 0u;
};

struct TempWriteField {
    bool     active = false;
    bool     fb_read = false;
    bool     fb_color = true;
    uint8_t  fb_dest = 0u;
    uint8_t  src_reg = 0u;
    uint8_t  alignment = 2u;
    uint8_t  offset_reg = 0u;
    bool     offset_en = false;
    uint16_t index = 0u;
};

struct BranchField {
    bool    active = false;
    bool    discard = false;
    uint8_t arg0_src = 0u;
    uint8_t arg1_src = 0u;
    bool    cond_gt = false;
    bool    cond_eq = false;
    bool    cond_lt = false;
    int32_t target = 0; // relative dword offset
    uint8_t next_count = 0u;
};

struct ConstField {
    bool     active = false;
    uint16_t fp16[4]{};
};

// One VLIW bundle instruction
struct Instruction {
    bool           stop = false;
    bool           sync = false;
    VaryingField   varying{};
    SamplerField   sampler{};
    UniformField   uniform{};
    Vec4MulField   vec4_mul{};
    FloatMulField  float_mul{};
    Vec4AccField   vec4_acc{};
    FloatAccField  float_acc{};
    CombineField   combine{};
    TempWriteField temp_write{};
    BranchField    branch{};
    ConstField     const0{};
    ConstField     const1{};
};

// Portable bit-stream writer packing fields LSB-first into little-endian 32-bit words.
struct BitWriter {
    uint32_t words[16]{};
    uint32_t bit_pos = 0u;

    void put(uint64_t val, uint32_t nbits) {
        if (!nbits) return;
        uint64_t masked = (nbits >= 64u) ? val : (val & ((1ULL << nbits) - 1ULL));
        uint32_t rem = nbits;
        while (rem > 0u) {
            const uint32_t widx = bit_pos >> 5;
            const uint32_t boff = bit_pos & 31u;
            const uint32_t take = (32u - boff < rem) ? (32u - boff) : rem;
            const uint32_t chunk = static_cast<uint32_t>(masked & ((take == 32u) ? 0xFFFFFFFFULL : ((1ULL << take) - 1ULL)));
            if (widx < 16u) words[widx] |= (chunk << boff);
            masked >>= take;
            bit_pos += take;
            rem -= take;
        }
    }

    uint32_t word_count() const { return (bit_pos + 31u) >> 5; }
};

inline uint32_t encode_instruction(const Instruction& ins, uint32_t* out_words, uint32_t cap_words) {
    BitWriter bw;
    uint32_t fields = 0u;

    if (ins.varying.active) {
        fields |= 1u << kFieldVarying;
        const auto& v = ins.varying;
        if (!v.from_reg) {
            bw.put(v.perspective, 2u);
            bw.put(v.source_type, 2u);
            bw.put(0u, 1u);
            bw.put(v.alignment, 2u);
            bw.put(0u, 3u);
            bw.put(v.offset_vector, 4u);
            bw.put(0u, 2u);
            bw.put(v.offset_scalar, 2u);
            bw.put(v.index, 6u);
            bw.put(v.dest, 4u);
            bw.put(v.mask, 4u);
            bw.put(0u, 2u);
        } else {
            bw.put(v.perspective, 2u);
            bw.put(v.source_type ? v.source_type : 1u, 2u);
            bw.put(0u, 2u);
            bw.put(v.normalize ? 1u : 0u, 1u);
            bw.put(0u, 3u);
            bw.put(v.src_reg, 4u);
            bw.put(v.src_neg ? 1u : 0u, 1u);
            bw.put(v.src_abs ? 1u : 0u, 1u);
            bw.put(v.src_swizzle, 8u);
            bw.put(v.dest, 4u);
            bw.put(v.mask, 4u);
            bw.put(0u, 2u);
        }
    }

    if (ins.sampler.active) {
        fields |= 1u << kFieldSampler;
        const auto& s = ins.sampler;
        bw.put(s.lod_bias, 6u);
        bw.put(s.index_offset, 6u);
        bw.put(0u, 5u);
        bw.put(s.explicit_lod ? 1u : 0u, 1u);
        bw.put(s.lod_bias_en ? 1u : 0u, 1u);
        bw.put(0u, 5u);
        bw.put(s.type, 5u);
        bw.put(s.offset_en ? 1u : 0u, 1u);
        bw.put(s.index, 12u);
        bw.put(0x39001u, 20u); // hardware magic constant from Mesa Lima
    }

    if (ins.uniform.active) {
        fields |= 1u << kFieldUniform;
        const auto& u = ins.uniform;
        bw.put(u.source, 2u);
        bw.put(0u, 8u);
        bw.put(u.alignment, 2u);
        bw.put(0u, 6u);
        bw.put(u.offset_reg, 6u);
        bw.put(u.offset_en ? 1u : 0u, 1u);
        bw.put(u.index, 16u);
    }

    if (ins.vec4_mul.active) {
        fields |= 1u << kFieldVec4Mul;
        const auto& m = ins.vec4_mul;
        bw.put(m.arg0_src, 4u);
        bw.put(m.arg0_swz, 8u);
        bw.put(m.arg0_abs ? 1u : 0u, 1u);
        bw.put(m.arg0_neg ? 1u : 0u, 1u);
        bw.put(m.arg1_src, 4u);
        bw.put(m.arg1_swz, 8u);
        bw.put(m.arg1_abs ? 1u : 0u, 1u);
        bw.put(m.arg1_neg ? 1u : 0u, 1u);
        bw.put(m.dest, 4u);
        bw.put(m.mask, 4u);
        bw.put(static_cast<uint8_t>(m.outmod), 2u);
        bw.put(static_cast<uint8_t>(m.op), 5u);
    }

    if (ins.float_mul.active) {
        fields |= 1u << kFieldFloatMul;
        const auto& m = ins.float_mul;
        bw.put(m.arg0_src, 6u);
        bw.put(m.arg0_abs ? 1u : 0u, 1u);
        bw.put(m.arg0_neg ? 1u : 0u, 1u);
        bw.put(m.arg1_src, 6u);
        bw.put(m.arg1_abs ? 1u : 0u, 1u);
        bw.put(m.arg1_neg ? 1u : 0u, 1u);
        bw.put(m.dest, 6u);
        bw.put(m.output_en ? 1u : 0u, 1u);
        bw.put(static_cast<uint8_t>(m.outmod), 2u);
        bw.put(static_cast<uint8_t>(m.op), 5u);
    }

    if (ins.vec4_acc.active) {
        fields |= 1u << kFieldVec4Acc;
        const auto& a = ins.vec4_acc;
        bw.put(a.arg0_src, 4u);
        bw.put(a.arg0_swz, 8u);
        bw.put(a.arg0_abs ? 1u : 0u, 1u);
        bw.put(a.arg0_neg ? 1u : 0u, 1u);
        bw.put(a.arg1_src, 4u);
        bw.put(a.arg1_swz, 8u);
        bw.put(a.arg1_abs ? 1u : 0u, 1u);
        bw.put(a.arg1_neg ? 1u : 0u, 1u);
        bw.put(a.dest, 4u);
        bw.put(a.mask, 4u);
        bw.put(static_cast<uint8_t>(a.outmod), 2u);
        bw.put(static_cast<uint8_t>(a.op), 5u);
        bw.put(a.mul_in ? 1u : 0u, 1u);
    }

    if (ins.float_acc.active) {
        fields |= 1u << kFieldFloatAcc;
        const auto& a = ins.float_acc;
        bw.put(a.arg0_src, 6u);
        bw.put(a.arg0_abs ? 1u : 0u, 1u);
        bw.put(a.arg0_neg ? 1u : 0u, 1u);
        bw.put(a.arg1_src, 6u);
        bw.put(a.arg1_abs ? 1u : 0u, 1u);
        bw.put(a.arg1_neg ? 1u : 0u, 1u);
        bw.put(a.dest, 6u);
        bw.put(a.output_en ? 1u : 0u, 1u);
        bw.put(static_cast<uint8_t>(a.outmod), 2u);
        bw.put(static_cast<uint8_t>(a.op), 5u);
        bw.put(a.mul_in ? 1u : 0u, 1u);
    }

    if (ins.combine.active) {
        fields |= 1u << kFieldCombine;
        const auto& c = ins.combine;
        if (!c.dest_vec && !c.src_vec) {
            bw.put(0u, 1u);
            bw.put(0u, 1u);
            bw.put(static_cast<uint8_t>(c.op), 4u);
            bw.put(c.arg1_abs ? 1u : 0u, 1u);
            bw.put(c.arg1_neg ? 1u : 0u, 1u);
            bw.put(c.arg1_src, 6u);
            bw.put(c.arg0_abs ? 1u : 0u, 1u);
            bw.put(c.arg0_neg ? 1u : 0u, 1u);
            bw.put(c.arg0_src, 6u);
            bw.put(static_cast<uint8_t>(c.outmod), 2u);
            bw.put(c.dest, 6u);
        } else {
            bw.put(1u, 1u);
            bw.put(1u, 1u);
            bw.put(c.vec_arg1_swz, 8u);
            bw.put(c.vec_arg1_src, 4u);
            bw.put(c.arg0_abs ? 1u : 0u, 1u);
            bw.put(c.arg0_neg ? 1u : 0u, 1u);
            bw.put(c.arg0_src, 6u);
            bw.put(c.vec_mask, 4u);
            bw.put(c.vec_dest, 4u);
        }
    }

    if (ins.temp_write.active) {
        fields |= 1u << kFieldTempWrite;
        const auto& t = ins.temp_write;
        if (t.fb_read) {
            bw.put(t.fb_color ? 1u : 0u, 1u);
            bw.put(0x07u, 5u);
            bw.put(t.fb_dest, 4u);
            bw.put(0x2u, 31u);
        } else {
            bw.put(3u, 2u);
            bw.put(0u, 2u);
            bw.put(t.src_reg, 6u);
            bw.put(t.alignment, 2u);
            bw.put(0u, 6u);
            bw.put(t.offset_reg, 6u);
            bw.put(t.offset_en ? 1u : 0u, 1u);
            bw.put(t.index, 16u);
        }
    }

    if (ins.branch.active) {
        fields |= 1u << kFieldBranch;
        const auto& b = ins.branch;
        if (b.discard) {
            bw.put(0x007F0003u, 32u);
            bw.put(0x00000000u, 32u);
            bw.put(0x000u, 9u);
        } else {
            bw.put(0u, 4u);
            bw.put(b.arg1_src, 6u);
            bw.put(b.arg0_src, 6u);
            bw.put(b.cond_gt ? 1u : 0u, 1u);
            bw.put(b.cond_eq ? 1u : 0u, 1u);
            bw.put(b.cond_lt ? 1u : 0u, 1u);
            bw.put(0u, 22u);
            bw.put(static_cast<uint32_t>(b.target) & 0x7FFFFFFu, 27u);
            bw.put(b.next_count, 5u);
        }
    }

    if (ins.const0.active) {
        fields |= 1u << kFieldConst0;
        for (unsigned k = 0; k < 4u; ++k) bw.put(ins.const0.fp16[k], 16u);
    }

    if (ins.const1.active) {
        fields |= 1u << kFieldConst1;
        for (unsigned k = 0; k < 4u; ++k) bw.put(ins.const1.fp16[k], 16u);
    }

    const uint32_t payload_words = bw.word_count();
    const uint32_t total_words = payload_words + 1u;
    if (total_words > cap_words || total_words > 31u) return 0u;

    const bool sync = ins.sync || ins.sampler.active ||
                      (ins.vec4_acc.active && (ins.vec4_acc.op == AccOp::kDfdx || ins.vec4_acc.op == AccOp::kDfdy)) ||
                      (ins.float_acc.active && (ins.float_acc.op == AccOp::kDfdx || ins.float_acc.op == AccOp::kDfdy));

    const uint32_t ctrl = (total_words & 0x1Fu)
                        | (ins.stop ? (1u << 5) : 0u)
                        | (sync ? (1u << 6) : 0u)
                        | ((fields & 0xFFFu) << 7);

    out_words[0] = abi::cpu_to_le32(ctrl);
    for (uint32_t i = 0u; i < payload_words; ++i) {
        out_words[1u + i] = abi::cpu_to_le32(bw.words[i]);
    }
    return total_words;
}

struct Program {
    // Leave room for unrolled lighting, including the power sequence.
    // PpAux reserves space for a full program before joining a pass.
    static constexpr uint32_t kMaxWords = 768u;
    uint32_t words[kMaxWords]{};
    uint32_t word_count = 0u;
    uint32_t first_instr_words = 0u;
    uint32_t last_ctrl_idx = 0u;
    uint32_t instr_count = 0u;

    void clear() {
        word_count = 0u;
        first_instr_words = 0u;
        last_ctrl_idx = 0u;
        instr_count = 0u;
    }

    bool emit(const Instruction& ins) {
        if (word_count >= kMaxWords) return false;
        const uint32_t pos = word_count;
        const uint32_t n = encode_instruction(ins, words + pos, kMaxWords - pos);
        if (!n) return false;

        if (instr_count == 0u) {
            first_instr_words = n;
        } else {
            // Patch previous instruction's next_count [24:19] and prefetch [25]
            uint32_t prev = abi::le32_to_cpu(words[last_ctrl_idx]);
            prev = (prev & ~(0x7Fu << 19)) | ((n & 0x3Fu) << 19) | (1u << 25);
            words[last_ctrl_idx] = abi::cpu_to_le32(prev);
        }
        last_ctrl_idx = pos;
        word_count += n;
        ++instr_count;
        return true;
    }

    void mark_stop() {
        if (instr_count == 0u) return;
        uint32_t last = abi::le32_to_cpu(words[last_ctrl_idx]);
        last |= (1u << 5);
        words[last_ctrl_idx] = abi::cpu_to_le32(last);
    }
};

} // namespace fb::pp
