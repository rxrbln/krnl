// Arm Mali Valhall (v10) 64-bit shader ISA encoder: ALU, control flow, varying/attribute/buffer load-store, texture, blend
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace fb::valhall::isa {

// Flow control in bits 62:59 (ISA.xml enum "Flow")
enum class Flow : uint8_t {
    kNone         = 0,
    kWait0        = 1,
    kWait1        = 2,
    kWait01       = 3,
    kWait2        = 4,
    kWait02       = 5,
    kWait12       = 6,
    kWait012      = 7,
    kWait0126     = 8,
    kWait         = 9,
    kReconverge   = 10,
    kWaitResource = 12,
    kDiscard      = 13,
    kEnd          = 15,
};

// FAU page in bits 58:57
enum class FauPage : uint8_t {
    kPage0 = 0, // uniforms u0..u63, immediates, warp_id, framebuffer_size, atest_datum, sample, blend_descriptor_0..7
    kPage1 = 1, // thread_local_pointer, workgroup_local_pointer, resource_table_pointer
    kPage3 = 3, // lane_id, core_id, shader_output, program_counter
};

enum class Clamp : uint8_t { kNone = 0, k0Inf = 1, kM1_1 = 2, k0_1 = 3 };
enum class RoundMode : uint8_t { kRte = 0, kRtp = 1, kRtn = 2, kRtz = 3 };
enum class Cond : uint8_t { kEq = 0, kGt = 1, kGe = 2, kNe = 3, kLt = 4, kLe = 5, kGtLt = 6, kTotal = 7 };
enum class CmpResult : uint8_t { kI1 = 0, kF1 = 1, kM1 = 2, kU1 = 3 };
enum class MuxMode : uint8_t { kNeg = 0, kIntZero = 1, kFpZero = 2, kBit = 3 };
enum class RegFmt : uint8_t { kAuto = 0, kF32 = 2, kF16 = 3, kS32 = 4, kS16 = 5, kU32 = 6, kU16 = 7 };
enum class VecSize : uint8_t { kV1 = 0, kV2 = 1, kV3 = 2, kV4 = 3 };
enum class MemAccess : uint8_t { kNone = 0, kIStream = 1, kEStream = 2, kForce = 3 };
enum class SampleMode : uint8_t { kCenter = 0, kCentroid = 1, kSample = 2, kExplicit = 3 };
enum class UpdateMode : uint8_t { kStore = 0, kRetrieve = 1, kClobber = 3 };
enum class TexDim : uint8_t { k1D = 0, k2D = 1, k3D = 2, kCube = 3 };
enum class TexLod : uint8_t { kZero = 0, kComputed = 1, kExplicit = 4, kComputedBias = 5, kGrdesc = 6 };
enum class TexRegType : uint8_t { kF = 1, kU = 2, kS = 3 };

// Valhall 32-entry inline immediate lookup table (ISA.xml LUT "Immediates")
inline constexpr uint32_t kImmLut[32] = {
    0x00000000u, 0xFFFFFFFFu, 0x7FFFFFFFu, 0xFAFCFDFEu, 0x01000000u, 0x80002000u, 0x70605030u, 0xC0B0A090u,
    0x03020100u, 0x07060504u, 0x0B0A0908u, 0x0F0E0D0Cu, 0x13121110u, 0x17161514u, 0x1B1A1918u, 0x1F1E1D1Cu,
    0x3F800000u, 0x3DCCCCCDu, 0x3EA2F983u, 0x3F317218u, 0x40490FDBu, 0x00000000u, 0x477FFF00u, 0x5C005BF8u,
    0x2E660000u, 0x34000000u, 0x38000000u, 0x3C000000u, 0x40000000u, 0x44000000u, 0x48000000u, 0x42480000u,
};

// Source operand encodings (8-bit field)
constexpr uint8_t reg(uint32_t r, bool discard = false) { return uint8_t((r & 63u) | (discard ? 0x40u : 0u)); }
constexpr uint8_t uniform(uint32_t u) { return uint8_t(0x80u | (u & 63u)); } // 32-bit word u (pair u/2, lane u&1)
constexpr uint8_t imm_lut(uint32_t idx) { return uint8_t(0xC0u | (idx & 31u)); }
constexpr uint8_t fau_special(uint32_t slot, uint32_t word = 0) {
    return uint8_t(0xE0u | ((slot & 15u) << 1) | (word & 1u));
}

// Common inline immediate source codes
constexpr uint8_t kImmZero    = imm_lut(0);  // 0x00000000 / 0.0f
constexpr uint8_t kImmAllOnes = imm_lut(1);  // 0xFFFFFFFF
constexpr uint8_t kImmOneF    = imm_lut(16); // 0x3F800000 (1.0f)
constexpr uint8_t kImmTwoF    = imm_lut(28); // 0x40000000 (2.0f)

// Page 0 FAU special slots
constexpr uint8_t kFauWarpId      = fau_special(2, 0);
constexpr uint8_t kFauFbSize      = fau_special(4, 0);
constexpr uint8_t kFauAtestDatum  = fau_special(5, 0);
constexpr uint8_t kFauSample      = fau_special(6, 0);
constexpr uint8_t fau_blend_desc(uint32_t rt, uint32_t word = 0) { return fau_special(8u + (rt & 7u), word); }

// Page 1 FAU special slots (requires FauPage::kPage1)
constexpr uint8_t kFauTlsPtrLo    = fau_special(1, 0);
constexpr uint8_t kFauTlsPtrHi    = fau_special(1, 1);
constexpr uint8_t kFauWlsPtrLo    = fau_special(3, 0);
constexpr uint8_t kFauWlsPtrHi    = fau_special(3, 1);
constexpr uint8_t kFauResTableLo  = fau_special(7, 0);
constexpr uint8_t kFauResTableHi  = fau_special(7, 1);

// Page 3 FAU special slots (requires FauPage::kPage3)
constexpr uint8_t kFauLaneId      = fau_special(1, 0);
constexpr uint8_t kFauCoreId      = fau_special(3, 0);
constexpr uint8_t kFauShaderOut   = fau_special(4, 0);

// Returns LUT index 0..31 if v matches an inline constant, or -1 if not in the LUT.
constexpr int32_t find_imm_lut(uint32_t v) {
    for (int32_t i = 0; i < 32; ++i) {
        if (i == 21) continue; // duplicate 0
        if (kImmLut[i] == v) return i;
    }
    return -1;
}

namespace detail {
constexpr uint64_t hdr(uint32_t opcode, Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return (uint64_t(opcode & 0x1FFu) << 48) | (uint64_t(uint8_t(page) & 3u) << 57) | (uint64_t(uint8_t(flow) & 15u) << 59);
}
constexpr uint64_t alu_dst(uint32_t r) { return (uint64_t(0xC0u | (r & 63u))) << 40; }
constexpr uint64_t unused_dst() { return uint64_t(0xC0u) << 40; }
constexpr uint64_t sr_write(uint32_t r, uint32_t count) {
    return (uint64_t(0x80u | (r & 63u)) << 40) | (uint64_t(count & 7u) << 33);
}
constexpr uint64_t sr_read(uint32_t r, uint32_t count) {
    return (uint64_t(0x40u | (r & 63u)) << 40) | (uint64_t(count & 7u) << 33);
}
constexpr uint64_t absneg(uint32_t idx, bool neg, bool abs) {
    const uint32_t bit = 34u + (2u - idx) * 2u;
    return (neg ? (1ull << bit) : 0ull) | (abs ? (1ull << (bit + 1u)) : 0ull);
}
} // namespace detail

// --- Control flow & misc ---

constexpr uint64_t nop(Flow flow = Flow::kNone) {
    return detail::hdr(0x00u, flow) | detail::unused_dst();
}

// Relative branch in instruction units (PC += 8 * (offset + 1) when condition holds).
// eq=false: branch if src != 0; eq=true: branch if src == 0.
constexpr uint64_t branchz(uint8_t src, int32_t offset, bool eq = false, Flow flow = Flow::kReconverge,
                           FauPage page = FauPage::kPage0) {
    return detail::hdr(0x1Fu, flow, page) | detail::unused_dst() | uint64_t(src) |
           ((uint64_t(uint32_t(offset)) & 0x7FFFFFFull) << 8) | (eq ? (1ull << 36) : 0ull);
}

constexpr uint64_t barrier(uint32_t slot = 7u, Flow flow = Flow::kWait) {
    return detail::hdr(0x45u, flow) | detail::unused_dst() | (uint64_t(slot & 7u) << 30);
}

constexpr uint64_t discard_f32(uint8_t s0, uint8_t s1, Cond cond, Flow flow = Flow::kNone,
                               FauPage page = FauPage::kPage0) {
    return detail::hdr(0x20u, flow, page) | detail::unused_dst() | uint64_t(s0) | (uint64_t(s1) << 8) |
           (uint64_t(uint8_t(cond) & 7u) << 32);
}

// --- Moves & immediates ---

constexpr uint64_t mov_i32(uint32_t dst, uint8_t src, Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0x91u, flow, page) | detail::alu_dst(dst) | uint64_t(src);
}

// Canonical 32-bit immediate load: iadd_imm_i32(dst, kImmZero, imm32)
constexpr uint64_t iadd_imm_i32(uint32_t dst, uint8_t src, uint32_t imm32, Flow flow = Flow::kNone,
                                FauPage page = FauPage::kPage0) {
    return detail::hdr(0x110u, flow, page) | detail::alu_dst(dst) | uint64_t(src) | (uint64_t(imm32) << 8);
}

// --- Floating-point ALU ---

constexpr uint64_t fma_f32(uint32_t dst, uint8_t s0, uint8_t s1, uint8_t s2,
                           bool neg0 = false, bool abs0 = false,
                           bool neg1 = false, bool abs1 = false,
                           bool neg2 = false, bool abs2 = false,
                           Clamp clamp = Clamp::kNone, RoundMode round = RoundMode::kRte,
                           Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0xB2u, flow, page) | detail::alu_dst(dst) |
           uint64_t(s0) | (uint64_t(s1) << 8) | (uint64_t(s2) << 16) |
           (uint64_t(uint8_t(round) & 3u) << 30) | (uint64_t(uint8_t(clamp) & 3u) << 32) |
           detail::absneg(0, neg0, abs0) | detail::absneg(1, neg1, abs1) | detail::absneg(2, neg2, abs2);
}

// Valhall has no dedicated FMUL.f32; canonical multiply is FMA.f32 dst, s0, s1, -0.0
constexpr uint64_t fmul_f32(uint32_t dst, uint8_t s0, uint8_t s1,
                            bool neg0 = false, bool abs0 = false,
                            bool neg1 = false, bool abs1 = false,
                            Clamp clamp = Clamp::kNone, RoundMode round = RoundMode::kRte,
                            Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return fma_f32(dst, s0, s1, kImmZero, neg0, abs0, neg1, abs1, true, false, clamp, round, flow, page);
}

constexpr uint64_t fadd_f32(uint32_t dst, uint8_t s0, uint8_t s1,
                            bool neg0 = false, bool abs0 = false,
                            bool neg1 = false, bool abs1 = false,
                            Clamp clamp = Clamp::kNone, RoundMode round = RoundMode::kRte,
                            Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0xA4u, flow, page) | detail::alu_dst(dst) |
           uint64_t(s0) | (uint64_t(s1) << 8) |
           (uint64_t(uint8_t(round) & 3u) << 30) | (uint64_t(uint8_t(clamp) & 3u) << 32) |
           detail::absneg(0, neg0, abs0) | detail::absneg(1, neg1, abs1);
}

constexpr uint64_t fmin_f32(uint32_t dst, uint8_t s0, uint8_t s1,
                            bool neg0 = false, bool abs0 = false,
                            bool neg1 = false, bool abs1 = false,
                            Clamp clamp = Clamp::kNone, Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0xA4u, flow, page) | detail::alu_dst(dst) |
           uint64_t(s0) | (uint64_t(s1) << 8) | (0x2ull << 16) |
           (uint64_t(uint8_t(clamp) & 3u) << 32) |
           detail::absneg(0, neg0, abs0) | detail::absneg(1, neg1, abs1);
}

constexpr uint64_t fmax_f32(uint32_t dst, uint8_t s0, uint8_t s1,
                            bool neg0 = false, bool abs0 = false,
                            bool neg1 = false, bool abs1 = false,
                            Clamp clamp = Clamp::kNone, Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0xA4u, flow, page) | detail::alu_dst(dst) |
           uint64_t(s0) | (uint64_t(s1) << 8) | (0x3ull << 16) |
           (uint64_t(uint8_t(clamp) & 3u) << 32) |
           detail::absneg(0, neg0, abs0) | detail::absneg(1, neg1, abs1);
}

constexpr uint64_t frcp_f32(uint32_t dst, uint8_t s0, bool neg0 = false, bool abs0 = false,
                            Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0x9Cu, flow, page) | detail::alu_dst(dst) | uint64_t(s0) | detail::absneg(0, neg0, abs0);
}

constexpr uint64_t frsq_f32(uint32_t dst, uint8_t s0, bool neg0 = false, bool abs0 = false,
                            Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0x9Cu, flow, page) | detail::alu_dst(dst) | uint64_t(s0) | (0x2ull << 16) |
           detail::absneg(0, neg0, abs0);
}

constexpr uint64_t fround_f32(uint32_t dst, uint8_t s0, RoundMode round, bool neg0 = false, bool abs0 = false,
                              Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0x90u, flow, page) | detail::alu_dst(dst) | uint64_t(s0) | (0xDull << 16) |
           (uint64_t(uint8_t(round) & 3u) << 30) | detail::absneg(0, neg0, abs0);
}

// --- Integer ALU & conversions ---

constexpr uint64_t iadd_u32(uint32_t dst, uint8_t s0, uint8_t s1, bool sat = false,
                            Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0xA0u, flow, page) | detail::alu_dst(dst) | uint64_t(s0) | (uint64_t(s1) << 8) |
           (sat ? (1ull << 30) : 0ull);
}

constexpr uint64_t iadd_s32(uint32_t dst, uint8_t s0, uint8_t s1, bool sat = false,
                            Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0xA8u, flow, page) | detail::alu_dst(dst) | uint64_t(s0) | (uint64_t(s1) << 8) |
           (sat ? (1ull << 30) : 0ull);
}

constexpr uint64_t imul_i32(uint32_t dst, uint8_t s0, uint8_t s1, bool sat = false,
                            Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0xA0u, flow, page) | detail::alu_dst(dst) | uint64_t(s0) | (uint64_t(s1) << 8) |
           (0xAull << 16) | (sat ? (1ull << 30) : 0ull);
}

constexpr uint64_t iabs_s32(uint32_t dst, uint8_t s0, Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0x91u, flow, page) | detail::alu_dst(dst) | uint64_t(s0) | (0x8ull << 16);
}

// 64-bit address calculation: [dst:dst+1] = s0_64 + (u64(s1_32) << shift)
constexpr uint64_t shaddx_u64(uint32_t dst_pair, uint8_t s0_pair, uint8_t s1_w0, uint32_t shift,
                              Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0x1A3u, flow, page) | detail::alu_dst(dst_pair) | uint64_t(s0_pair) | (uint64_t(s1_w0) << 8) |
           (0x7ull << 16) | (uint64_t(shift & 7u) << 20) | (0x8ull << 26); // .w0 zero-extend 32->64
}

// Bitwise + shift: dst = ((a << shift) op b) [with optional ~b and ~result]
// Note: shift uses byte lane .b00 (widen=4 at bits 29:26).
constexpr uint64_t lshift_and_i32(uint32_t dst, uint8_t a, uint8_t shift, uint8_t b,
                                  bool not_b = false, bool not_res = false,
                                  Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0xB4u, flow, page) | detail::alu_dst(dst) |
           uint64_t(a) | (uint64_t(shift) << 8) | (uint64_t(b) << 16) |
           (0x100ull << 24) | (0x4ull << 26) | (not_res ? (1ull << 30) : 0ull) | (not_b ? (1ull << 35) : 0ull);
}

constexpr uint64_t lshift_or_i32(uint32_t dst, uint8_t a, uint8_t shift, uint8_t b,
                                 bool not_b = false, bool not_res = false,
                                 Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0xB4u, flow, page) | detail::alu_dst(dst) |
           uint64_t(a) | (uint64_t(shift) << 8) | (uint64_t(b) << 16) |
           (0x101ull << 24) | (0x4ull << 26) | (not_res ? (1ull << 30) : 0ull) | (not_b ? (1ull << 35) : 0ull);
}

constexpr uint64_t lshift_xor_i32(uint32_t dst, uint8_t a, uint8_t shift, uint8_t b,
                                  bool not_b = false, bool not_res = false,
                                  Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0xB4u, flow, page) | detail::alu_dst(dst) |
           uint64_t(a) | (uint64_t(shift) << 8) | (uint64_t(b) << 16) |
           (0x102ull << 24) | (0x4ull << 26) | (not_res ? (1ull << 30) : 0ull) | (not_b ? (1ull << 35) : 0ull);
}

constexpr uint64_t rshift_and_i32(uint32_t dst, uint8_t a, uint8_t shift, uint8_t b,
                                  bool arithmetic = false, bool not_b = false, bool not_res = false,
                                  Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0xB4u, flow, page) | detail::alu_dst(dst) |
           uint64_t(a) | (uint64_t(shift) << 8) | (uint64_t(b) << 16) |
           (0x4ull << 26) | (not_res ? (1ull << 30) : 0ull) | (arithmetic ? (1ull << 34) : 0ull) |
           (not_b ? (1ull << 35) : 0ull);
}

// Comparisons & select
constexpr uint64_t fcmp_or_f32(uint32_t dst, uint8_t s0, uint8_t s1, uint8_t s2, Cond cond,
                               CmpResult res = CmpResult::kM1,
                               bool neg0 = false, bool abs0 = false, bool neg1 = false, bool abs1 = false,
                               Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0xF4u, flow, page) | detail::alu_dst(dst) |
           uint64_t(s0) | (uint64_t(s1) << 8) | (uint64_t(s2) << 16) |
           (uint64_t(uint8_t(res) & 3u) << 30) | (uint64_t(uint8_t(cond) & 7u) << 32) |
           detail::absneg(0, neg0, abs0) | detail::absneg(1, neg1, abs1);
}

constexpr uint64_t icmp_or_u32(uint32_t dst, uint8_t s0, uint8_t s1, uint8_t s2, Cond cond,
                               CmpResult res = CmpResult::kM1, Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0xF0u, flow, page) | detail::alu_dst(dst) |
           uint64_t(s0) | (uint64_t(s1) << 8) | (uint64_t(s2) << 16) |
           (uint64_t(uint8_t(res) & 3u) << 30) | (uint64_t(uint8_t(cond) & 7u) << 32);
}

constexpr uint64_t icmp_or_s32(uint32_t dst, uint8_t s0, uint8_t s1, uint8_t s2, Cond cond,
                               CmpResult res = CmpResult::kM1, Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0xF8u, flow, page) | detail::alu_dst(dst) |
           uint64_t(s0) | (uint64_t(s1) << 8) | (uint64_t(s2) << 16) |
           (uint64_t(uint8_t(res) & 3u) << 30) | (uint64_t(uint8_t(cond) & 7u) << 32);
}

// MUX.i32 dst, true_val, false_val, cond (kIntZero: cond != 0 ? true_val : false_val)
constexpr uint64_t mux_i32(uint32_t dst, uint8_t tval, uint8_t fval, uint8_t cond,
                           MuxMode mode = MuxMode::kIntZero, Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0xB8u, flow, page) | detail::alu_dst(dst) |
           uint64_t(tval) | (uint64_t(fval) << 8) | (uint64_t(cond) << 16) |
           (uint64_t(uint8_t(mode) & 3u) << 32);
}

// Type conversions
constexpr uint64_t s32_to_f32(uint32_t dst, uint8_t s0, RoundMode round = RoundMode::kRte,
                              Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0x90u, flow, page) | detail::alu_dst(dst) | uint64_t(s0) | (0x9ull << 16) |
           (uint64_t(uint8_t(round) & 3u) << 30);
}

constexpr uint64_t u32_to_f32(uint32_t dst, uint8_t s0, RoundMode round = RoundMode::kRte,
                              Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0x90u, flow, page) | detail::alu_dst(dst) | uint64_t(s0) | (0x19ull << 16) |
           (uint64_t(uint8_t(round) & 3u) << 30);
}

constexpr uint64_t f32_to_s32(uint32_t dst, uint8_t s0, RoundMode round = RoundMode::kRtz,
                              bool neg0 = false, bool abs0 = false,
                              Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0x90u, flow, page) | detail::alu_dst(dst) | uint64_t(s0) | (0xCull << 16) |
           (uint64_t(uint8_t(round) & 3u) << 30) | detail::absneg(0, neg0, abs0);
}

constexpr uint64_t f32_to_u32(uint32_t dst, uint8_t s0, RoundMode round = RoundMode::kRtz,
                              bool neg0 = false, bool abs0 = false,
                              Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0x90u, flow, page) | detail::alu_dst(dst) | uint64_t(s0) | (0x1Cull << 16) |
           (uint64_t(uint8_t(round) & 3u) << 30) | detail::absneg(0, neg0, abs0);
}

// --- Vertex / Varying / Buffer / Global Load & Store ---

// Load vertex attribute from resource table `table`, entry `index` at (vid, iid).
constexpr uint64_t ld_attr_imm(uint32_t sr_base, uint32_t sr_count, VecSize vs, RegFmt fmt,
                               uint8_t src_vid, uint8_t src_iid, uint32_t table, uint32_t index,
                               uint32_t slot = 0u, Flow flow = Flow::kNone) {
    return detail::hdr(0x66u, flow) | detail::sr_write(sr_base, sr_count) |
           uint64_t(src_vid) | (uint64_t(src_iid) << 8) |
           (uint64_t(table & 15u) << 16) | (uint64_t(index & 15u) << 20) |
           (uint64_t(uint8_t(fmt) & 7u) << 24) | (uint64_t(uint8_t(vs) & 3u) << 28) |
           (uint64_t(slot & 7u) << 30);
}

// Interpolate varying from varying descriptor table `table`, entry `index`.
constexpr uint64_t ld_var_imm(uint32_t sr_base, uint32_t sr_count, VecSize vs, RegFmt fmt,
                              uint8_t src_bary, uint32_t table, uint32_t index,
                              SampleMode sample = SampleMode::kCenter, UpdateMode update = UpdateMode::kStore,
                              uint32_t slot = 0u, Flow flow = Flow::kNone) {
    return detail::hdr(0x54u, flow) | detail::sr_write(sr_base, sr_count) |
           uint64_t(src_bary) | (uint64_t(table & 15u) << 8) | (uint64_t(index & 0xFFu) << 12) |
           (uint64_t(uint8_t(fmt) & 7u) << 24) | (uint64_t(uint8_t(vs) & 3u) << 28) |
           (uint64_t(slot & 7u) << 30) | (uint64_t(uint8_t(update) & 3u) << 36) |
           (uint64_t(uint8_t(sample) & 3u) << 38);
}

// Load flat varying from table `table`, entry `index`.
constexpr uint64_t ld_var_flat_imm(uint32_t sr_base, uint32_t sr_count, VecSize vs, RegFmt fmt,
                                   uint32_t table, uint32_t index,
                                   uint32_t slot = 0u, Flow flow = Flow::kNone) {
    return detail::hdr(0x41u, flow) | detail::sr_write(sr_base, sr_count) |
           (uint64_t(table & 15u) << 8) | (uint64_t(index & 0xFFu) << 12) |
           (uint64_t(uint8_t(fmt) & 7u) << 24) | (uint64_t(uint8_t(vs) & 3u) << 28) |
           (uint64_t(slot & 7u) << 30);
}

// Load effective 64-bit buffer address into [sr_base : sr_base+1] from resource table `table`, entry `index`.
constexpr uint64_t lea_buf_imm(uint32_t sr_base, uint8_t src_index, uint32_t table, uint32_t index,
                               uint32_t slot = 0u, Flow flow = Flow::kNone) {
    return detail::hdr(0x5Eu, flow) | detail::sr_write(sr_base, 2u) |
           uint64_t(src_index) | (uint64_t(table & 15u) << 8) | (uint64_t(index & 0xFFu) << 12) |
           (uint64_t(slot & 7u) << 30);
}

// Global / buffer 32-bit load: @sr_base = *(u32*)(addr64 + offset)
constexpr uint64_t load_i32(uint32_t sr_base, uint8_t addr_pair, int16_t offset = 0,
                            bool is_unsigned = true, MemAccess access = MemAccess::kNone,
                            uint32_t slot = 0u, Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0x60u, flow, page) | detail::sr_write(sr_base, 1u) |
           uint64_t(addr_pair) | (uint64_t(uint16_t(offset)) << 8) |
           (uint64_t(uint8_t(access) & 3u) << 24) | (0x3ull << 27) |
           (uint64_t(slot & 7u) << 30) | (is_unsigned ? (1ull << 39) : 0ull);
}

// Global / buffer 128-bit load: @sr_base..sr_base+3 = *(u32[4]*)(addr64 + offset)
constexpr uint64_t load_i128(uint32_t sr_base, uint8_t addr_pair, int16_t offset = 0,
                             bool is_unsigned = true, MemAccess access = MemAccess::kNone,
                             uint32_t slot = 0u, Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0x60u, flow, page) | detail::sr_write(sr_base, 4u) |
           uint64_t(addr_pair) | (uint64_t(uint16_t(offset)) << 8) |
           (uint64_t(uint8_t(access) & 3u) << 24) | (0x7ull << 27) |
           (uint64_t(slot & 7u) << 30) | (0x7ull << 36) | (is_unsigned ? (1ull << 39) : 0ull);
}

// Global / buffer 32-bit store: *(u32*)(addr64 + offset) = @sr_base
constexpr uint64_t store_i32(uint32_t sr_base, uint8_t addr_pair, int16_t offset = 0,
                             MemAccess access = MemAccess::kNone, uint32_t slot = 0u,
                             Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0x61u, flow, page) | detail::sr_read(sr_base, 1u) |
           uint64_t(addr_pair) | (uint64_t(uint16_t(offset)) << 8) |
           (uint64_t(uint8_t(access) & 3u) << 24) | (0x3ull << 27) | (uint64_t(slot & 7u) << 30);
}

// Global / buffer 128-bit store: *(u32[4]*)(addr64 + offset) = @sr_base..sr_base+3
constexpr uint64_t store_i128(uint32_t sr_base, uint8_t addr_pair, int16_t offset = 0,
                              MemAccess access = MemAccess::kNone, uint32_t slot = 0u,
                              Flow flow = Flow::kNone, FauPage page = FauPage::kPage0) {
    return detail::hdr(0x61u, flow, page) | detail::sr_read(sr_base, 4u) |
           uint64_t(addr_pair) | (uint64_t(uint16_t(offset)) << 8) |
           (uint64_t(uint8_t(access) & 3u) << 24) | (0x7ull << 27) | (uint64_t(slot & 7u) << 30);
}

// Convenience aliases for buffer memory operations (used after LEA_BUF_IMM)
constexpr uint64_t ld_buffer_i32(uint32_t sr_base, uint8_t addr_pair, int16_t offset = 0,
                                 uint32_t slot = 0u, Flow flow = Flow::kNone) {
    return load_i32(sr_base, addr_pair, offset, true, MemAccess::kNone, slot, flow);
}
constexpr uint64_t ld_buffer_i128(uint32_t sr_base, uint8_t addr_pair, int16_t offset = 0,
                                  uint32_t slot = 0u, Flow flow = Flow::kNone) {
    return load_i128(sr_base, addr_pair, offset, true, MemAccess::kNone, slot, flow);
}
constexpr uint64_t st_buffer_i32(uint32_t sr_base, uint8_t addr_pair, int16_t offset = 0,
                                 uint32_t slot = 0u, Flow flow = Flow::kNone) {
    return store_i32(sr_base, addr_pair, offset, MemAccess::kNone, slot, flow);
}
constexpr uint64_t st_buffer_i128(uint32_t sr_base, uint8_t addr_pair, int16_t offset = 0,
                                  uint32_t slot = 0u, Flow flow = Flow::kNone) {
    return store_i128(sr_base, addr_pair, offset, MemAccess::kNone, slot, flow);
}

// --- Texture sampling ---

// TEX_SINGLE: samples texture/sampler pair via 64-bit tex_desc_src (uniform pair or reg pair)
// Coordinates in @sr_src..sr_src+sr_read_count-1; texel result written to @sr_dst..sr_dst+sr_write_count-1.
constexpr uint64_t tex_single(uint32_t sr_dst, uint32_t sr_write_count, uint32_t sr_src, uint32_t sr_read_count,
                              uint8_t tex_desc_src, TexDim dim = TexDim::k2D, uint32_t write_mask = 0xFu,
                              TexRegType rtype = TexRegType::kF, bool reg_width_32 = true,
                              TexLod lod_mode = TexLod::kComputed, bool array_en = false, bool shadow = false,
                              bool texel_offset = false, bool skip = false, uint32_t slot = 0u,
                              Flow flow = Flow::kNone) {
    return detail::hdr(0x128u, flow) | uint64_t(tex_desc_src) |
           (array_en ? (1ull << 10) : 0ull) | (texel_offset ? (1ull << 11) : 0ull) |
           (shadow ? (1ull << 12) : 0ull) | (uint64_t(uint8_t(lod_mode) & 7u) << 13) |
           (uint64_t(sr_dst & 63u) << 16) | (uint64_t(write_mask & 15u) << 22) |
           (uint64_t(uint8_t(rtype) & 3u) << 26) | (uint64_t(uint8_t(dim) & 3u) << 28) |
           (uint64_t(slot & 7u) << 30) | (uint64_t(sr_read_count & 7u) << 33) |
           (uint64_t((sr_write_count - 1u) & 7u) << 36) | (skip ? (1ull << 39) : 0ull) |
           (uint64_t(sr_src & 63u) << 40) | (reg_width_32 ? (1ull << 46) : 0ull);
}

// --- Fragment output (ATEST & BLEND) ---

constexpr uint64_t atest(uint32_t sr_cov_dst, uint8_t src_cov, uint8_t src_alpha,
                         uint8_t src_datum = kFauAtestDatum, Flow flow = Flow::kDiscard) {
    return detail::hdr(0x7Du, flow) | detail::sr_write(sr_cov_dst, 1u) |
           uint64_t(src_cov) | (uint64_t(src_alpha) << 8) | (uint64_t(src_datum) << 16);
}

constexpr uint64_t blend(uint32_t sr_color, uint32_t sr_count, VecSize vs, RegFmt fmt,
                         uint8_t blend_desc_src, uint8_t src_cov = reg(60),
                         uint8_t target_offset = 0u, uint32_t slot = 0u, Flow flow = Flow::kEnd) {
    return detail::hdr(0x7Fu, flow) | detail::sr_read(sr_color, sr_count) |
           uint64_t(blend_desc_src) | (uint64_t(target_offset) << 8) | (uint64_t(src_cov) << 16) |
           (uint64_t(uint8_t(fmt) & 7u) << 24) | (uint64_t(uint8_t(vs) & 3u) << 28) |
           (uint64_t(slot & 7u) << 30);
}

} // namespace fb::valhall::isa
