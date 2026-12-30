// NVIDIA Turing / Ampere / Ada (SM75 / SM80 / SM86 / SM89) 128-bit SASS encoder, inline control words & SPH v3/v4
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Encodings follow Mesa src/nouveau/compiler/nak/sm70_encode.rs and sph.rs (clC597 / clC697 / clC797 / clC997).

#pragma once

#include "drivers/nv-fermi/sm20.h"
#include "drivers/nv-kepler/cg/sm30.h"
#include <stddef.h>
#include <stdint.h>

namespace fb::tur::cg {

using nvf::Insn;
using nvf::kBadInsn;

// SM75+ (Turing/Ampere/Ada) uses fixed 128-bit instructions with an inline 23-bit scheduling control word
// packed directly into bits [127:105] (hi bits [63:41]) — no external scheduling bundle header.
struct Insn128 {
    uint64_t lo = 0; // bits [63:0]
    uint64_t hi = 0; // bits [127:64]
    constexpr bool operator==(const Insn128&) const = default;
};

inline constexpr Insn128 kBadInsn128{~uint64_t{0}, ~uint64_t{0}};

inline constexpr unsigned kSphV3Words = 20; // 80 bytes (Turing compat / Volta)
inline constexpr unsigned kSphV4Words = 32; // 128 bytes (Turing SM75 / Ampere SM80-86 / Ada SM89)

inline constexpr uint8_t kRz = 255;
inline constexpr uint8_t kUrz = 63;
inline constexpr uint8_t kPt = 7;

// Inline 23-bit scheduling control word in bits [127:105] (hi bits [63:41], NAK sm70_encode.rs set_instr_deps):
//   bits 105..108 (ctrl  0..3) : stall delay (0..15 cycles)
//   bit  109      (ctrl  4)    : yield flag (0 = yield, 1 = no-yield / keep warp)
//   bits 110..112 (ctrl  5..7) : write dependency barrier (0..5, 7 = none)
//   bits 113..115 (ctrl  8..10): read dependency barrier  (0..5, 7 = none)
//   bits 116..121 (ctrl 11..16): wait dependency barrier bitmask (6 bits, barriers 0..5)
//   bits 122..125 (ctrl 17..20): register reuse mask (4 bits)
//   bits 126..127 (ctrl 21..22): reserved / batch_t (0)
[[nodiscard]] constexpr uint32_t ctrl_word(uint8_t stall, bool no_yield = true, uint8_t wr_bar = 7, uint8_t rd_bar = 7,
                                           uint8_t wt_mask = 0, uint8_t reuse = 0) {
    return (uint32_t{stall} & 0xfu) | (uint32_t{no_yield ? 1u : 0u} << 4) | ((uint32_t{wr_bar} & 7u) << 5) |
           ((uint32_t{rd_bar} & 7u) << 8) | ((uint32_t{wt_mask} & 0x3fu) << 11) | ((uint32_t{reuse} & 0xfu) << 17);
}

[[nodiscard]] constexpr Insn128 with_ctrl(Insn128 insn, uint32_t ctrl23) {
    insn.hi = (insn.hi & ((uint64_t{1} << 41) - 1)) | (uint64_t{ctrl23 & 0x7fffffu} << 41);
    return insn;
}

[[nodiscard]] constexpr uint64_t insn_bits(Insn128 insn, unsigned lo, unsigned n) {
    const uint64_t mask = n >= 64 ? ~uint64_t{0} : (uint64_t{1} << n) - 1;
    if (lo + n <= 64) return (insn.lo >> lo) & mask;
    if (lo >= 64) return (insn.hi >> (lo - 64)) & mask;
    const unsigned lo_n = 64 - lo;
    return ((insn.lo >> lo) | (insn.hi << lo_n)) & mask;
}

constexpr void set_bits(Insn128& insn, unsigned lo, unsigned n, uint64_t v) {
    const uint64_t mask = n >= 64 ? ~uint64_t{0} : (uint64_t{1} << n) - 1;
    const uint64_t x = v & mask;
    if (lo + n <= 64) {
        insn.lo = (insn.lo & ~(mask << lo)) | (x << lo);
    } else if (lo >= 64) {
        insn.hi = (insn.hi & ~(mask << (lo - 64))) | (x << (lo - 64));
    } else {
        const unsigned lo_n = 64 - lo;
        const uint64_t lo_m = (uint64_t{1} << lo_n) - 1;
        const uint64_t hi_m = (uint64_t{1} << (n - lo_n)) - 1;
        insn.lo = (insn.lo & ~(lo_m << lo)) | ((x & lo_m) << lo);
        insn.hi = (insn.hi & ~hi_m) | ((x >> lo_n) & hi_m);
    }
}

// Shader Program Header v3 (20 words = 80 bytes) / v4 (32 words = 128 bytes, clc797sph.h / NAK sph.rs).
struct SphDesc {
    uint8_t shader_type = 1; // 1=VS, 2=TCS, 3=TES, 4=GS, 5=PS
    bool mrt_enable = false;
    bool kills_pixels = false;
    bool does_global_store = false;
    bool does_load_or_store = false;
    bool does_fp64 = false;
    bool isbe_space_sharing = false;
    bool reads_interlock_ticket = false; // SPH v4 PS
    bool uses_inner_coverage = false;    // SPH v4 PS
    uint8_t stream_out_mask = 0;
    uint32_t local_mem_low = 0;
    uint32_t local_mem_high = 0;
    uint32_t local_mem_crs = 0;
    uint8_t gs_output_prim = 0;
    uint8_t gs_threads_per_prim = 1;
    uint16_t gs_max_output_verts = 0;
    uint32_t vtg_imap[8] = {}; // VTG input attribute bitmap (a[] words 0..255)
    uint32_t vtg_omap[7] = {}; // VTG output attribute bitmap (a[] words 16..239)
    uint8_t ps_imap[256] = {}; // PS per-word interpolation mode (0 unused, 1 flat, 2 perspective, 3 linear)
    uint8_t ps_color_rts = 0;  // PS colour render target bitmask
    bool ps_writes_depth = false;
};

void build_sph_v3(const SphDesc& d, uint32_t (&h)[kSphV3Words]);
void build_sph_v4(const SphDesc& d, uint32_t (&h)[kSphV4Words]);

// ---- Direct SM75 / SM80 / SM86 / SM89 128-bit instruction builders (Mesa NAK sm70_encode.rs) ----

// Memory ordering modes for LD/ST/LDG/STG/ATOMG (differs between SM75 and SM80/SM86/SM89)
enum class MemOrder : uint8_t { kWeak = 0, kConstant = 1, kStrongCta = 2, kStrongGpu = 3, kStrongSys = 4 };

// Common header: opcode in [11:0], guard pred in [14:12], guard not in [15]
[[nodiscard]] constexpr Insn128 sm75_base(uint16_t opc12, uint8_t pred = kPt, bool pred_neg = false) {
    Insn128 i{};
    set_bits(i, 0, 12, opc12);
    set_bits(i, 12, 3, pred);
    set_bits(i, 15, 1, pred_neg ? 1u : 0u);
    return i;
}

// Helper for SM75 vs SM80+ memory ordering bits [80:77] (NAK set_mem_order)
constexpr void set_mem_order_bits(Insn128& i, MemOrder ord, unsigned sm) {
    if (sm < 80) {
        // SM75: [78:77] scope (0=CTA, 2=GPU, 3=Sys), [80:79] order (0=Const, 1=Weak, 2=Strong)
        uint32_t scope = 0, order = 1;
        switch (ord) {
        case MemOrder::kConstant:  scope = 3; order = 0; break;
        case MemOrder::kWeak:      scope = 0; order = 1; break;
        case MemOrder::kStrongCta: scope = 0; order = 2; break;
        case MemOrder::kStrongGpu: scope = 2; order = 2; break;
        case MemOrder::kStrongSys: scope = 3; order = 2; break;
        }
        set_bits(i, 77, 2, scope);
        set_bits(i, 79, 2, order);
    } else {
        // SM80 / SM86 / SM89: unified 4-bit field [80:77]
        uint32_t v = 0;
        switch (ord) {
        case MemOrder::kWeak:      v = 0x0; break;
        case MemOrder::kConstant:  v = 0x4; break;
        case MemOrder::kStrongCta: v = 0x5; break;
        case MemOrder::kStrongGpu: v = 0x7; break;
        case MemOrder::kStrongSys: v = 0xa; break;
        }
        set_bits(i, 77, 4, v);
    }
}

[[nodiscard]] constexpr Insn128 sm75_nop(uint8_t pred = kPt, bool pred_neg = false) {
    return sm75_base(0x918, pred, pred_neg);
}

[[nodiscard]] constexpr Insn128 sm75_exit(uint8_t pred = kPt, bool pred_neg = false) {
    Insn128 i = sm75_base(0x94d, pred, pred_neg);
    set_bits(i, 87, 3, kPt);
    return i;
}

[[nodiscard]] constexpr Insn128 sm75_kill(uint8_t pred = kPt, bool pred_neg = false) {
    Insn128 i = sm75_base(0x95b, pred, pred_neg);
    set_bits(i, 87, 3, kPt);
    return i;
}

// BRA: opcode 0x947, signed 48-bit relative offset in dwords (rel_bytes >> 2) in [81:34], cond pred in [90:87]
[[nodiscard]] constexpr Insn128 sm75_bra(int64_t rel_bytes, uint8_t pred = kPt, bool pred_neg = false) {
    Insn128 i = sm75_base(0x947, pred, pred_neg);
    const int64_t rel_dw = rel_bytes >> 2;
    set_bits(i, 34, 48, static_cast<uint64_t>(rel_dw));
    set_bits(i, 87, 3, kPt);
    return i;
}

// BSSY: opcode 0x945, bar dst in [19:16], signed 48-bit relative offset in dwords in [81:34]
[[nodiscard]] constexpr Insn128 sm75_bssy(uint8_t bar_reg, int64_t rel_bytes) {
    Insn128 i = sm75_base(0x945);
    set_bits(i, 16, 4, bar_reg);
    set_bits(i, 34, 48, static_cast<uint64_t>(rel_bytes >> 2));
    return i;
}

// BSYNC: opcode 0x941, bar src in [19:16], cond pred in [90:87]
[[nodiscard]] constexpr Insn128 sm75_bsync(uint8_t bar_reg, uint8_t pred = kPt, bool pred_neg = false) {
    Insn128 i = sm75_base(0x941, pred, pred_neg);
    set_bits(i, 16, 4, bar_reg);
    set_bits(i, 87, 3, kPt);
    return i;
}

// WARPSYNC: opcode 0x948 (form 4 imm mask in [63:32])
[[nodiscard]] constexpr Insn128 sm75_warpsync(uint32_t member_mask = 0xffffffffu) {
    Insn128 i = sm75_base(0x948);
    set_bits(i, 32, 32, member_mask);
    return i;
}

// MOV (base 0x002): form 1 reg (0x202), form 4 imm32 (0x802), form 5 cbuf (0xa02)
[[nodiscard]] constexpr Insn128 sm75_mov_r(uint8_t dst, uint8_t src, uint8_t quad_lanes = 0xf) {
    Insn128 i = sm75_base(0x002 | (1u << 9));
    set_bits(i, 16, 8, dst);
    set_bits(i, 32, 8, src);
    set_bits(i, 72, 4, quad_lanes);
    return i;
}

[[nodiscard]] constexpr Insn128 sm75_mov_i(uint8_t dst, uint32_t imm32, uint8_t quad_lanes = 0xf) {
    Insn128 i = sm75_base(0x002 | (4u << 9));
    set_bits(i, 16, 8, dst);
    set_bits(i, 32, 32, imm32);
    set_bits(i, 72, 4, quad_lanes);
    return i;
}

[[nodiscard]] constexpr Insn128 sm75_mov_c(uint8_t dst, uint8_t bank, uint16_t byte_off, uint8_t quad_lanes = 0xf) {
    Insn128 i = sm75_base(0x002 | (5u << 9));
    set_bits(i, 16, 8, dst);
    set_bits(i, 38, 16, byte_off);
    set_bits(i, 54, 5, bank);
    set_bits(i, 72, 4, quad_lanes);
    return i;
}

// FFMA (base 0x023): form 1 reg (0x223)
[[nodiscard]] constexpr Insn128 sm75_ffma_r(uint8_t dst, uint8_t a, uint8_t b, uint8_t c, bool ftz = false,
                                            bool sat = false, bool dnz = false, uint8_t rnd = 0) {
    Insn128 i = sm75_base(0x023 | (1u << 9));
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, a);
    set_bits(i, 32, 8, b);
    set_bits(i, 64, 8, c);
    set_bits(i, 76, 1, dnz ? 1u : 0u);
    set_bits(i, 77, 1, sat ? 1u : 0u);
    set_bits(i, 78, 2, rnd);
    set_bits(i, 80, 1, ftz ? 1u : 0u);
    return i;
}

// FADD (base 0x021): form 1 reg (0x221)
[[nodiscard]] constexpr Insn128 sm75_fadd_r(uint8_t dst, uint8_t a, uint8_t b, bool ftz = false, bool sat = false,
                                            uint8_t rnd = 0) {
    Insn128 i = sm75_base(0x021 | (1u << 9));
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, a);
    set_bits(i, 32, 8, b);
    set_bits(i, 77, 1, sat ? 1u : 0u);
    set_bits(i, 78, 2, rnd);
    set_bits(i, 80, 1, ftz ? 1u : 0u);
    return i;
}

// FMUL (base 0x020): form 1 reg (0x220), src2 = RZ, PDIV = 4 in [86:84]
[[nodiscard]] constexpr Insn128 sm75_fmul_r(uint8_t dst, uint8_t a, uint8_t b, bool ftz = false, bool sat = false,
                                            bool dnz = false, uint8_t rnd = 0) {
    Insn128 i = sm75_base(0x020 | (1u << 9));
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, a);
    set_bits(i, 32, 8, b);
    set_bits(i, 64, 8, kRz);
    set_bits(i, 76, 1, dnz ? 1u : 0u);
    set_bits(i, 77, 1, sat ? 1u : 0u);
    set_bits(i, 78, 2, rnd);
    set_bits(i, 80, 1, ftz ? 1u : 0u);
    set_bits(i, 84, 3, 4u); // PDIV = 1.0
    return i;
}

// IADD3 (base 0x010): dst = (+/-a) + (+/-b) + (+/-c), carry-out preds in [83:81]/[86:84]
[[nodiscard]] constexpr Insn128 sm75_iadd3_r(uint8_t dst, uint8_t a, uint8_t b, uint8_t c, bool neg_a = false,
                                             bool neg_b = false, bool neg_c = false, uint8_t p_out0 = kPt,
                                             uint8_t p_out1 = kPt, uint8_t p_in0 = kPt, bool p_in0_not = true) {
    Insn128 i = sm75_base(0x010 | (1u << 9));
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, a);
    set_bits(i, 32, 8, b);
    set_bits(i, 64, 8, c);
    set_bits(i, 72, 1, neg_a ? 1u : 0u);
    set_bits(i, 63, 1, neg_b ? 1u : 0u);
    set_bits(i, 75, 1, neg_c ? 1u : 0u);
    set_bits(i, 77, 3, kPt);
    set_bits(i, 80, 1, 1u); // !PT = false carry-in 1
    set_bits(i, 81, 3, p_out0);
    set_bits(i, 84, 3, p_out1);
    set_bits(i, 87, 3, p_in0);
    set_bits(i, 90, 1, p_in0_not ? 1u : 0u);
    return i;
}

// IMAD (base 0x024): dst = a * b + c (signed bit at 73, pred dst at [83:81])
[[nodiscard]] constexpr Insn128 sm75_imad_r(uint8_t dst, uint8_t a, uint8_t b, uint8_t c, bool sgn = false) {
    Insn128 i = sm75_base(0x024 | (1u << 9));
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, a);
    set_bits(i, 32, 8, b);
    set_bits(i, 64, 8, c);
    set_bits(i, 73, 1, sgn ? 1u : 0u);
    set_bits(i, 81, 3, kPt);
    return i;
}

// IMAD.WIDE (base 0x025): 32x32 + 64 -> 64
[[nodiscard]] constexpr Insn128 sm75_imad_wide_r(uint8_t dst, uint8_t a, uint8_t b, uint8_t c, bool sgn = false) {
    Insn128 i = sm75_base(0x025 | (1u << 9));
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, a);
    set_bits(i, 32, 8, b);
    set_bits(i, 64, 8, c);
    set_bits(i, 73, 1, sgn ? 1u : 0u);
    set_bits(i, 81, 3, kPt);
    return i;
}

// ISETP (base 0x00c): pd0 in [83:81], pd1 in [86:84], accum in [89:87]/90, sgn at 73, lop in [75:74], cond3 in [78:76]
[[nodiscard]] constexpr Insn128 sm75_isetp_r(uint8_t pd0, uint8_t pd1, uint8_t cond3, bool sgn, uint8_t a, uint8_t b,
                                             uint8_t psrc = kPt, bool psrc_inv = false, uint8_t lop = 0,
                                             bool ex = false) {
    Insn128 i = sm75_base(0x00c | (1u << 9));
    set_bits(i, 24, 8, a);
    set_bits(i, 32, 8, b);
    set_bits(i, 68, 3, kPt); // low_cmp = PT
    set_bits(i, 72, 1, ex ? 1u : 0u);
    set_bits(i, 73, 1, sgn ? 1u : 0u);
    set_bits(i, 74, 2, lop);
    set_bits(i, 76, 3, cond3);
    set_bits(i, 81, 3, pd0);
    set_bits(i, 84, 3, pd1);
    set_bits(i, 87, 3, psrc);
    set_bits(i, 90, 1, psrc_inv ? 1u : 0u);
    return i;
}

// FSETP (base 0x00b): pd0 in [83:81], pd1 in [86:84], accum in [89:87]/90, lop in [75:74], cond4 in [79:76], ftz at 80
[[nodiscard]] constexpr Insn128 sm75_fsetp_r(uint8_t pd0, uint8_t pd1, uint8_t cond4, uint8_t a, uint8_t b,
                                             bool ftz = false, uint8_t psrc = kPt, bool psrc_inv = false,
                                             uint8_t lop = 0) {
    Insn128 i = sm75_base(0x00b | (1u << 9));
    set_bits(i, 24, 8, a);
    set_bits(i, 32, 8, b);
    set_bits(i, 74, 2, lop);
    set_bits(i, 76, 4, cond4);
    set_bits(i, 80, 1, ftz ? 1u : 0u);
    set_bits(i, 81, 3, pd0);
    set_bits(i, 84, 3, pd1);
    set_bits(i, 87, 3, psrc);
    set_bits(i, 90, 1, psrc_inv ? 1u : 0u);
    return i;
}

// SEL (base 0x007): dst = psrc ? a : b (cond in [89:87], inv at 90)
[[nodiscard]] constexpr Insn128 sm75_sel_r(uint8_t dst, uint8_t a, uint8_t b, uint8_t psrc, bool inv = false) {
    Insn128 i = sm75_base(0x007 | (1u << 9));
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, a);
    set_bits(i, 32, 8, b);
    set_bits(i, 87, 3, psrc);
    set_bits(i, 90, 1, inv ? 1u : 0u);
    return i;
}

// SHF (base 0x019): funnel shift (dtype: 0=I64, 1=U64, 2=I32, 3=U32 in [74:73], wrap at 75, right at 76, hi at 80)
[[nodiscard]] constexpr Insn128 sm75_shf_r(uint8_t dst, uint8_t lo_reg, uint8_t shift_reg, uint8_t hi_reg, bool right,
                                           uint8_t dtype = 3, bool wrap = false, bool dst_hi = false) {
    Insn128 i = sm75_base(0x019 | (1u << 9));
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, lo_reg);
    set_bits(i, 32, 8, shift_reg);
    set_bits(i, 64, 8, hi_reg);
    set_bits(i, 73, 2, dtype);
    set_bits(i, 75, 1, wrap ? 1u : 0u);
    set_bits(i, 76, 1, right ? 1u : 0u);
    set_bits(i, 80, 1, dst_hi ? 1u : 0u);
    return i;
}

[[nodiscard]] constexpr Insn128 sm75_shf_i(uint8_t dst, uint8_t lo_reg, uint32_t shift_imm, uint8_t hi_reg, bool right,
                                           uint8_t dtype = 3, bool wrap = false, bool dst_hi = false) {
    Insn128 i = sm75_base(0x019 | (4u << 9));
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, lo_reg);
    set_bits(i, 32, 32, shift_imm);
    set_bits(i, 64, 8, hi_reg);
    set_bits(i, 73, 2, dtype);
    set_bits(i, 75, 1, wrap ? 1u : 0u);
    set_bits(i, 76, 1, right ? 1u : 0u);
    set_bits(i, 80, 1, dst_hi ? 1u : 0u);
    return i;
}

// LOP3.LUT (base 0x012): 3-input arbitrary boolean truth table in [79:72] (A=0xf0, B=0xcc, C=0xaa)
[[nodiscard]] constexpr Insn128 sm75_lop3_r(uint8_t dst, uint8_t a, uint8_t b, uint8_t c, uint8_t lut) {
    Insn128 i = sm75_base(0x012 | (1u << 9));
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, a);
    set_bits(i, 32, 8, b);
    set_bits(i, 64, 8, c);
    set_bits(i, 72, 8, lut);
    set_bits(i, 81, 3, kPt);
    set_bits(i, 87, 3, kPt);
    set_bits(i, 90, 1, 1u); // !PT = false
    return i;
}

[[nodiscard]] constexpr Insn128 sm75_lop3_i(uint8_t dst, uint8_t a, uint32_t imm32, uint8_t c, uint8_t lut) {
    Insn128 i = sm75_base(0x012 | (4u << 9));
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, a);
    set_bits(i, 32, 32, imm32);
    set_bits(i, 64, 8, c);
    set_bits(i, 72, 8, lut);
    set_bits(i, 81, 3, kPt);
    set_bits(i, 87, 3, kPt);
    set_bits(i, 90, 1, 1u);
    return i;
}

// LD (generic, 0x980) / LDG (global, 0x981): SM75+ UGPR mode (URZ=63 in [37:32], bit 91=1, bit 72=1, e64 at bit 90)
// mem_type: 0=U8, 1=I8, 2=U16, 3=I16, 4=B32, 5=B64, 6=B128
[[nodiscard]] constexpr Insn128 sm75_ld(uint8_t dst, uint8_t addr, int32_t off24, uint8_t mem_type, bool e64 = true,
                                        unsigned sm = 75, MemOrder ord = MemOrder::kStrongGpu) {
    Insn128 i = sm75_base(0x980);
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, addr);
    set_bits(i, 32, 6, kUrz);
    set_bits(i, 40, 24, static_cast<uint32_t>(off24));
    set_bits(i, 64, 3, kPt);
    set_bits(i, 72, 1, 1u); // URZ treated as 64-bit
    set_bits(i, 73, 3, mem_type);
    set_mem_order_bits(i, ord, sm);
    set_bits(i, 81, 3, kPt);
    set_bits(i, 84, 3, 1u); // Normal eviction priority
    set_bits(i, 90, 1, e64 ? 1u : 0u);
    set_bits(i, 91, 1, 1u); // UGPR mode
    return i;
}

[[nodiscard]] constexpr Insn128 sm75_ldg(uint8_t dst, uint8_t addr, int32_t off24, uint8_t mem_type, bool e64 = true,
                                         unsigned sm = 75, MemOrder ord = MemOrder::kStrongGpu) {
    Insn128 i = sm75_ld(dst, addr, off24, mem_type, e64, sm, ord);
    set_bits(i, 0, 12, 0x981);
    return i;
}

// ST (generic, 0x985) / STG (global, 0x986): SM75+ UGPR mode (data in [39:32], URZ=63 in [69:64], bit 91=1)
[[nodiscard]] constexpr Insn128 sm75_st(uint8_t data, uint8_t addr, int32_t off24, uint8_t mem_type, bool e64 = true,
                                        unsigned sm = 75, MemOrder ord = MemOrder::kStrongGpu) {
    Insn128 i = sm75_base(0x985);
    set_bits(i, 24, 8, addr);
    set_bits(i, 32, 8, data);
    set_bits(i, 40, 24, static_cast<uint32_t>(off24));
    set_bits(i, 64, 6, kUrz);
    set_bits(i, 72, 1, 1u);
    set_bits(i, 73, 3, mem_type);
    set_mem_order_bits(i, ord, sm);
    set_bits(i, 84, 3, 1u);
    set_bits(i, 90, 1, e64 ? 1u : 0u);
    set_bits(i, 91, 1, 1u);
    return i;
}

[[nodiscard]] constexpr Insn128 sm75_stg(uint8_t data, uint8_t addr, int32_t off24, uint8_t mem_type, bool e64 = true,
                                         unsigned sm = 75, MemOrder ord = MemOrder::kStrongGpu) {
    Insn128 i = sm75_st(data, addr, off24, mem_type, e64, sm, ord);
    set_bits(i, 0, 12, 0x986);
    return i;
}

// LDL (0x983) / STL (0x987) / LDS (0x984) / STS (0x988)
[[nodiscard]] constexpr Insn128 sm75_ldl(uint8_t dst, uint8_t addr, int32_t off24, uint8_t mem_type) {
    Insn128 i = sm75_base(0x983);
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, addr);
    set_bits(i, 32, 6, kUrz);
    set_bits(i, 40, 24, static_cast<uint32_t>(off24));
    set_bits(i, 73, 3, mem_type);
    set_bits(i, 84, 3, 1u);
    set_bits(i, 91, 1, 1u);
    return i;
}

[[nodiscard]] constexpr Insn128 sm75_stl(uint8_t data, uint8_t addr, int32_t off24, uint8_t mem_type) {
    Insn128 i = sm75_base(0x987);
    set_bits(i, 24, 8, addr);
    set_bits(i, 32, 8, data);
    set_bits(i, 40, 24, static_cast<uint32_t>(off24));
    set_bits(i, 64, 6, kUrz);
    set_bits(i, 73, 3, mem_type);
    set_bits(i, 84, 3, 1u);
    set_bits(i, 91, 1, 1u);
    return i;
}

[[nodiscard]] constexpr Insn128 sm75_lds(uint8_t dst, uint8_t addr, int32_t off24, uint8_t mem_type) {
    Insn128 i = sm75_base(0x984);
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, addr);
    set_bits(i, 32, 6, kUrz);
    set_bits(i, 40, 24, static_cast<uint32_t>(off24));
    set_bits(i, 73, 3, mem_type);
    set_bits(i, 91, 1, 1u);
    return i;
}

[[nodiscard]] constexpr Insn128 sm75_sts(uint8_t data, uint8_t addr, int32_t off24, uint8_t mem_type) {
    Insn128 i = sm75_base(0x988);
    set_bits(i, 24, 8, addr);
    set_bits(i, 32, 8, data);
    set_bits(i, 40, 24, static_cast<uint32_t>(off24));
    set_bits(i, 64, 6, kUrz);
    set_bits(i, 73, 3, mem_type);
    set_bits(i, 91, 1, 1u);
    return i;
}

// LDC (0xb82): dst [23:16], offset reg [31:24], byte_off [53:38], bank [58:54], mem_type [75:73]
[[nodiscard]] constexpr Insn128 sm75_ldc(uint8_t dst, uint8_t bank, uint16_t byte_off, uint8_t off_reg,
                                         uint8_t mem_type = 4) {
    Insn128 i = sm75_base(0xb82);
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, off_reg);
    set_bits(i, 38, 16, byte_off);
    set_bits(i, 54, 5, bank);
    set_bits(i, 73, 3, mem_type);
    return i;
}

// ALD (0x321): dst [23:16], idx [31:24], vtx [39:32], addr10 [49:40], comps-1 [75:74]
[[nodiscard]] constexpr Insn128 sm75_ald(uint8_t dst, uint16_t addr10, uint8_t comps, uint8_t idx = kRz,
                                         uint8_t vtx = kRz, bool patch = false, bool phys = false, bool out = false) {
    Insn128 i = sm75_base(0x321);
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, idx);
    set_bits(i, 32, 8, vtx);
    set_bits(i, 40, 10, addr10);
    set_bits(i, 74, 2, (comps - 1u) & 3u);
    set_bits(i, 76, 1, patch ? 1u : 0u);
    set_bits(i, 77, 1, phys ? 1u : 0u);
    set_bits(i, 79, 1, out ? 1u : 0u);
    return i;
}

// AST (0x322): idx [31:24], data [39:32], addr10 [49:40], vtx [71:64], comps-1 [75:74]
[[nodiscard]] constexpr Insn128 sm75_ast(uint8_t data, uint16_t addr10, uint8_t comps, uint8_t idx = kRz,
                                         uint8_t vtx = kRz, bool patch = false, bool phys = false) {
    Insn128 i = sm75_base(0x322);
    set_bits(i, 24, 8, idx);
    set_bits(i, 32, 8, data);
    set_bits(i, 40, 10, addr10);
    set_bits(i, 64, 8, vtx);
    set_bits(i, 74, 2, (comps - 1u) & 3u);
    set_bits(i, 76, 1, patch ? 1u : 0u);
    set_bits(i, 77, 1, phys ? 1u : 0u);
    return i;
}

// IPA (0x326): dst [23:16], offset reg [39:32], addr/4 [71:64], loc [77:76], freq [79:78], pdst [83:81]=PT
[[nodiscard]] constexpr Insn128 sm75_ipa(uint8_t dst, uint16_t addr_bytes, uint8_t freq = 0, uint8_t loc = 0,
                                         uint8_t off_reg = kRz) {
    Insn128 i = sm75_base(0x326);
    set_bits(i, 16, 8, dst);
    set_bits(i, 32, 8, off_reg);
    set_bits(i, 64, 8, (addr_bytes >> 2) & 0xffu);
    set_bits(i, 76, 2, loc);
    set_bits(i, 78, 2, freq);
    set_bits(i, 81, 3, kPt);
    return i;
}

// TEX (CBuf handle 0xb60): dst0 [23:16], dst1 [71:64]=RZ, src0 [31:24], src1 [39:32],
// handle word offset [53:40] + bank [58:54], dim [63:61], mask [75:72], aoffi 76, ndv 77, shadow 78, lodm [89:87], nodep 90
[[nodiscard]] constexpr Insn128 sm75_tex(uint8_t dst, uint8_t src0, uint8_t src1, uint16_t handle_word, uint8_t dim3,
                                         uint8_t mask, uint8_t lodm = 0, bool shadow = false, bool aoffi = false,
                                         bool ndv = false, bool nodep = false, uint8_t bank = 0) {
    Insn128 i = sm75_base(0xb60);
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, src0);
    set_bits(i, 32, 8, src1);
    set_bits(i, 40, 14, handle_word);
    set_bits(i, 54, 5, bank);
    set_bits(i, 61, 3, dim3);
    set_bits(i, 64, 8, kRz);
    set_bits(i, 72, 4, mask);
    set_bits(i, 76, 1, aoffi ? 1u : 0u);
    set_bits(i, 77, 1, ndv ? 1u : 0u);
    set_bits(i, 78, 1, shadow ? 1u : 0u);
    set_bits(i, 81, 3, kPt);
    set_bits(i, 84, 3, 1u); // Normal eviction priority
    set_bits(i, 87, 3, lodm);
    set_bits(i, 90, 1, nodep ? 1u : 0u);
    return i;
}

// TLD (CBuf handle 0xb66): texel fetch
[[nodiscard]] constexpr Insn128 sm75_tld(uint8_t dst, uint8_t src0, uint8_t src1, uint16_t handle_word, uint8_t dim3,
                                         uint8_t mask, uint8_t lodm = 1, bool ms = false, bool aoffi = false,
                                         bool nodep = false, uint8_t bank = 0) {
    Insn128 i = sm75_base(0xb66);
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, src0);
    set_bits(i, 32, 8, src1);
    set_bits(i, 40, 14, handle_word);
    set_bits(i, 54, 5, bank);
    set_bits(i, 61, 3, dim3);
    set_bits(i, 64, 8, kRz);
    set_bits(i, 72, 4, mask);
    set_bits(i, 76, 1, aoffi ? 1u : 0u);
    set_bits(i, 78, 1, ms ? 1u : 0u);
    set_bits(i, 81, 3, kPt);
    set_bits(i, 84, 3, 1u);
    set_bits(i, 87, 3, lodm);
    set_bits(i, 90, 1, nodep ? 1u : 0u);
    return i;
}

// S2R (0x919): dst [23:16], special register index [79:72]
[[nodiscard]] constexpr Insn128 sm75_s2r(uint8_t dst, uint8_t sv) {
    Insn128 i = sm75_base(0x919);
    set_bits(i, 16, 8, dst);
    set_bits(i, 72, 8, sv);
    return i;
}

// BAR.SYNC 0 (0xb1d)
[[nodiscard]] constexpr Insn128 sm75_bar_sync() { return sm75_base(0xb1d); }

// MEMBAR (0x992): scope in [78:76] (0=CTA, 2=GPU, 3=System)
[[nodiscard]] constexpr Insn128 sm75_membar(uint8_t scope = 2) {
    Insn128 i = sm75_base(0x992);
    set_bits(i, 76, 3, scope);
    return i;
}

// ATOMG (0x9a8 with dst, UGPR mode: URZ in [69:64], e64 at 70, u_e64 at 72, dtype [75:73], subop [90:87], bit 91=1)
[[nodiscard]] constexpr Insn128 sm75_atomg(uint8_t dst, uint8_t addr, uint8_t data, int32_t off24, uint8_t subop,
                                           uint8_t dtype, bool e64 = true, unsigned sm = 75,
                                           MemOrder ord = MemOrder::kStrongGpu) {
    Insn128 i = sm75_base(0x9a8);
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, addr);
    set_bits(i, 32, 8, data);
    set_bits(i, 40, 24, static_cast<uint32_t>(off24));
    set_bits(i, 64, 6, kUrz);
    set_bits(i, 70, 1, e64 ? 1u : 0u);
    set_bits(i, 72, 1, 1u);
    set_bits(i, 73, 3, dtype);
    set_mem_order_bits(i, ord, sm);
    set_bits(i, 81, 3, kPt);
    set_bits(i, 84, 3, 1u);
    set_bits(i, 87, 4, subop);
    set_bits(i, 91, 1, 1u);
    return i;
}

// ATOMG.CAS (0x3a9): separate cmpr ([39:32]) and data ([71:64]), e64 at 72
[[nodiscard]] constexpr Insn128 sm75_atomg_cas(uint8_t dst, uint8_t addr, uint8_t cmpr, uint8_t data, int32_t off24,
                                               bool u64 = false, bool e64 = true, unsigned sm = 75,
                                               MemOrder ord = MemOrder::kStrongGpu) {
    Insn128 i = sm75_base(0x3a9);
    set_bits(i, 16, 8, dst);
    set_bits(i, 24, 8, addr);
    set_bits(i, 32, 8, cmpr);
    set_bits(i, 40, 24, static_cast<uint32_t>(off24));
    set_bits(i, 64, 8, data);
    set_bits(i, 72, 1, e64 ? 1u : 0u);
    set_bits(i, 73, 3, u64 ? 2u : 0u); // 0=U32, 2=U64
    set_mem_order_bits(i, ord, sm);
    set_bits(i, 81, 3, kPt);
    set_bits(i, 84, 3, 1u);
    return i;
}

// Re-encodes one final GK104 LIR instruction word (with physical registers, immediates, branch offsets in bytes,
// and texture handles filled in) into a 128-bit SM75/SM80/SM86/SM89 SASS instruction, or kBadInsn128 on error.
[[nodiscard]] Insn128 sm75_encode(Insn gk104_word, unsigned sm = 75);

} // namespace fb::tur::cg
