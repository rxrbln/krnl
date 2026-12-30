// NVIDIA Maxwell / Pascal (SM50 / SM52 / SM60 / SM61) SASS instruction encoder, scheduling words and SPH v3
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/nv-fermi/sm20.h"
#include "drivers/nv-kepler/cg/sm30.h"
#include <stddef.h>
#include <stdint.h>

namespace fb::max::cg {

using nvf::Insn;
using nvf::kBadInsn;

// Maxwell / Pascal instructions are grouped in 32-byte bundles: one 64-bit scheduling control word followed by
// three 64-bit SASS instructions (Mesa nv50_ir_emit_gm107.cpp, NAK sm50.rs).
inline constexpr unsigned kGroup = 3;
inline constexpr unsigned kSphV3Words = 20;

// 21-bit scheduling control slot per instruction in a 3-instruction bundle:
//   bits  0..3 : stall count (0..15 cycles)
//   bit   4    : yield hint (0 = yield, 1 = keep warp / no-yield)
//   bits  5..7 : write dependency barrier (0..5, 7 = none)
//   bits  8..10: read dependency barrier  (0..5, 7 = none)
//   bits 11..16: wait dependency barrier bitmask (6 bits, barrier 0..5)
//   bits 17..20: register reuse flags (4 bits)
[[nodiscard]] constexpr uint32_t sched_slot(uint8_t stall, bool no_yield = true, uint8_t wr_bar = 7, uint8_t rd_bar = 7,
                                            uint8_t wt_mask = 0, uint8_t reuse = 0) {
    return (uint32_t{stall} & 0xfu) | (uint32_t{no_yield ? 1u : 0u} << 4) | ((uint32_t{wr_bar} & 7u) << 5) |
           ((uint32_t{rd_bar} & 7u) << 8) | ((uint32_t{wt_mask} & 0x3fu) << 11) | ((uint32_t{reuse} & 0xfu) << 17);
}

[[nodiscard]] constexpr Insn sched_sm50(const uint32_t (&slots)[kGroup]) {
    return (Insn{slots[0]} & 0x1fffffull) | ((Insn{slots[1]} & 0x1fffffull) << 21) |
           ((Insn{slots[2]} & 0x1fffffull) << 42);
}

// Maxwell / Pascal Shader Program Header version 3 (cla097sph.h / clb097 / clc097 / NAK sph.rs).
struct SphV3Desc {
    uint8_t shader_type = 1; // 1=VS, 2=TCS, 3=TES, 4=GS, 5=PS
    bool mrt_enable = false;
    bool kills_pixels = false;
    bool does_global_store = false;
    bool does_load_or_store = false;
    bool does_fp64 = false;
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

void build_sph_v3(const SphV3Desc& d, uint32_t (&h)[kSphV3Words]);

// ---- Direct SM50 / SM52 / SM60 / SM61 instruction builders (Mesa nv50_ir_emit_gm107.cpp / NAK sm50.rs) ----

inline constexpr uint8_t kRz = 255;
inline constexpr uint8_t kPt = 7;

[[nodiscard]] constexpr Insn sm50_base(uint16_t opc, uint8_t pred = kPt, bool pred_neg = false) {
    return (Insn{opc} << 48) | (Insn{pred & 7u} << 16) | (Insn{pred_neg ? 1u : 0u} << 19);
}

[[nodiscard]] constexpr Insn sm50_nop(uint8_t pred = kPt, bool pred_neg = false) {
    return sm50_base(0x50b0, pred, pred_neg);
}
[[nodiscard]] constexpr Insn sm50_exit(uint8_t pred = kPt, bool pred_neg = false) {
    return sm50_base(0xe300, pred, pred_neg) | 0xfu;
}
[[nodiscard]] constexpr Insn sm50_kill(uint8_t pred = kPt, bool pred_neg = false) {
    return sm50_base(0xe330, pred, pred_neg) | 0xfu;
}
[[nodiscard]] constexpr Insn sm50_bra(int32_t rel_bytes, uint8_t pred = kPt, bool pred_neg = false) {
    return sm50_base(0xe240, pred, pred_neg) | 0xfu | (Insn{uint32_t(rel_bytes) & 0xffffffu} << 20);
}
[[nodiscard]] constexpr Insn sm50_ssy(int32_t rel_bytes) {
    return (Insn{0xe290u} << 48) | (Insn{uint32_t(rel_bytes) & 0xffffffu} << 20);
}
[[nodiscard]] constexpr Insn sm50_sync(uint8_t pred = kPt, bool pred_neg = false) {
    return sm50_base(0xf0f8, pred, pred_neg) | 0xfu;
}
[[nodiscard]] constexpr Insn sm50_mov_r(uint8_t dst, uint8_t src, uint8_t lanes = 0xf) {
    return sm50_base(0x5c98) | dst | (Insn{src} << 20) | (Insn{lanes & 0xfu} << 39);
}
[[nodiscard]] constexpr Insn sm50_mov32i(uint8_t dst, uint32_t imm, uint8_t lanes = 0xf) {
    return sm50_base(0x0100) | dst | (Insn{lanes & 0xfu} << 12) | (Insn{imm} << 20);
}
[[nodiscard]] constexpr Insn sm50_fadd_r(uint8_t dst, uint8_t a, uint8_t b, bool ftz = false, bool sat = false) {
    return sm50_base(0x5c58) | dst | (Insn{a} << 8) | (Insn{b} << 20) | (Insn{ftz ? 1u : 0u} << 44) |
           (Insn{sat ? 1u : 0u} << 50);
}
[[nodiscard]] constexpr Insn sm50_fmul_r(uint8_t dst, uint8_t a, uint8_t b, bool ftz = false, bool sat = false) {
    return sm50_base(0x5c68) | dst | (Insn{a} << 8) | (Insn{b} << 20) | (Insn{ftz ? 1u : 0u} << 44) |
           (Insn{sat ? 1u : 0u} << 50);
}
[[nodiscard]] constexpr Insn sm50_ffma_r(uint8_t dst, uint8_t a, uint8_t b, uint8_t c, bool ftz = false,
                                         bool sat = false) {
    return sm50_base(0x5980) | dst | (Insn{a} << 8) | (Insn{b} << 20) | (Insn{c} << 39) |
           (Insn{sat ? 1u : 0u} << 50) | (Insn{ftz ? 1u : 0u} << 53);
}
[[nodiscard]] constexpr Insn sm50_iadd_r(uint8_t dst, uint8_t a, uint8_t b, bool neg_b = false, bool cc = false,
                                         bool x = false) {
    return sm50_base(0x5c10) | dst | (Insn{a} << 8) | (Insn{b} << 20) | (Insn{x ? 1u : 0u} << 43) |
           (Insn{cc ? 1u : 0u} << 47) | (Insn{neg_b ? 1u : 0u} << 48);
}
// SM50+ 3-input integer add: dst = (+/-a + +/-b) [shift] + +/-c [+ carry]
[[nodiscard]] constexpr Insn sm50_iadd3_r(uint8_t dst, uint8_t a, uint8_t b, uint8_t c, bool neg_a = false,
                                          bool neg_b = false, bool neg_c = false, bool cc = false, bool x = false,
                                          uint8_t shift = 0) {
    return sm50_base(0x5cc0) | dst | (Insn{a} << 8) | (Insn{b} << 20) | (Insn{shift & 3u} << 35) | (Insn{c} << 39) |
           (Insn{cc ? 1u : 0u} << 47) | (Insn{x ? 1u : 0u} << 48) | (Insn{neg_c ? 1u : 0u} << 49) |
           (Insn{neg_b ? 1u : 0u} << 50) | (Insn{neg_a ? 1u : 0u} << 51);
}
[[nodiscard]] constexpr Insn sm50_isetp_r(uint8_t pd0, uint8_t pd1, uint8_t cond3, bool sgn, uint8_t a, uint8_t b,
                                          uint8_t psrc = kPt, uint8_t lop = 0) {
    return sm50_base(0x5b60) | (pd1 & 7u) | (Insn{pd0 & 7u} << 3) | (Insn{a} << 8) | (Insn{b} << 20) |
           (Insn{psrc & 7u} << 39) | (Insn{lop & 3u} << 45) | (Insn{sgn ? 1u : 0u} << 48) |
           (Insn{cond3 & 7u} << 49);
}
[[nodiscard]] constexpr Insn sm50_fsetp_r(uint8_t pd0, uint8_t pd1, uint8_t cond4, uint8_t a, uint8_t b,
                                          bool ftz = false, uint8_t psrc = kPt, uint8_t lop = 0) {
    return sm50_base(0x5bb0) | (pd1 & 7u) | (Insn{pd0 & 7u} << 3) | (Insn{a} << 8) | (Insn{b} << 20) |
           (Insn{psrc & 7u} << 39) | (Insn{lop & 3u} << 45) | (Insn{ftz ? 1u : 0u} << 47) |
           (Insn{cond4 & 0xfu} << 48);
}
[[nodiscard]] constexpr Insn sm50_sel_r(uint8_t dst, uint8_t a, uint8_t b, uint8_t psrc, bool inv = false) {
    return sm50_base(0x5ca0) | dst | (Insn{a} << 8) | (Insn{b} << 20) | (Insn{psrc & 7u} << 39) |
           (Insn{inv ? 1u : 0u} << 42);
}
[[nodiscard]] constexpr Insn sm50_shl_r(uint8_t dst, uint8_t a, uint8_t b, bool wrap = false) {
    return sm50_base(0x5c48) | dst | (Insn{a} << 8) | (Insn{b} << 20) | (Insn{wrap ? 1u : 0u} << 39);
}
[[nodiscard]] constexpr Insn sm50_shr_r(uint8_t dst, uint8_t a, uint8_t b, bool sgn = false, bool wrap = false) {
    return sm50_base(0x5c28) | dst | (Insn{a} << 8) | (Insn{b} << 20) | (Insn{wrap ? 1u : 0u} << 39) |
           (Insn{sgn ? 1u : 0u} << 48);
}
[[nodiscard]] constexpr Insn sm50_lop_r(uint8_t dst, uint8_t lop, uint8_t a, uint8_t b, bool inv_a = false,
                                        bool inv_b = false) {
    return sm50_base(0x5c40) | dst | (Insn{a} << 8) | (Insn{b} << 20) | (Insn{inv_a ? 1u : 0u} << 39) |
           (Insn{inv_b ? 1u : 0u} << 40) | (Insn{lop & 3u} << 41) | (Insn{7u} << 48);
}
[[nodiscard]] constexpr Insn sm50_ld(uint8_t dst, uint8_t addr, int32_t off, uint8_t mem_type, bool e64 = true,
                                     uint8_t cache = 0) {
    return sm50_base(0x8000) | dst | (Insn{addr} << 8) | (Insn{uint32_t(off)} << 20) | (Insn{e64 ? 1u : 0u} << 52) |
           (Insn{mem_type & 7u} << 53) | (Insn{cache & 3u} << 56) | (Insn{7u} << 58);
}
[[nodiscard]] constexpr Insn sm50_st(uint8_t data, uint8_t addr, int32_t off, uint8_t mem_type, bool e64 = true,
                                     uint8_t cache = 0) {
    return sm50_base(0xa000) | data | (Insn{addr} << 8) | (Insn{uint32_t(off)} << 20) | (Insn{e64 ? 1u : 0u} << 52) |
           (Insn{mem_type & 7u} << 53) | (Insn{cache & 3u} << 56) | (Insn{7u} << 58);
}
[[nodiscard]] constexpr Insn sm50_ldg(uint8_t dst, uint8_t addr, int32_t off24, uint8_t mem_type, bool e64 = true,
                                      uint8_t cache = 0) {
    return sm50_base(0xeed0) | dst | (Insn{addr} << 8) | (Insn{uint32_t(off24) & 0xffffffu} << 20) |
           (Insn{e64 ? 1u : 0u} << 45) | (Insn{cache & 3u} << 46) | (Insn{mem_type & 7u} << 48);
}
[[nodiscard]] constexpr Insn sm50_stg(uint8_t data, uint8_t addr, int32_t off24, uint8_t mem_type, bool e64 = true,
                                      uint8_t cache = 0) {
    return sm50_base(0xeed8) | data | (Insn{addr} << 8) | (Insn{uint32_t(off24) & 0xffffffu} << 20) |
           (Insn{e64 ? 1u : 0u} << 45) | (Insn{cache & 3u} << 46) | (Insn{mem_type & 7u} << 48);
}
[[nodiscard]] constexpr Insn sm50_ald(uint8_t dst, uint16_t addr10, uint8_t comps, uint8_t idx = kRz,
                                      uint8_t vtx = kRz) {
    return sm50_base(0xefd8) | dst | (Insn{idx} << 8) | (Insn{addr10 & 0x3ffu} << 20) | (Insn{vtx} << 39) |
           (Insn{(comps - 1u) & 3u} << 47);
}
[[nodiscard]] constexpr Insn sm50_ast(uint8_t data, uint16_t addr10, uint8_t comps, uint8_t idx = kRz,
                                      uint8_t vtx = kRz) {
    return sm50_base(0xeff0) | data | (Insn{idx} << 8) | (Insn{addr10 & 0x3ffu} << 20) | (Insn{vtx} << 39) |
           (Insn{(comps - 1u) & 3u} << 47);
}
[[nodiscard]] constexpr Insn sm50_ipa(uint8_t dst, uint16_t addr10, uint8_t mode, uint8_t sample = 0,
                                      uint8_t w = kRz, uint8_t idx = kRz, uint8_t off_reg = kRz, bool sat = false) {
    return sm50_base(0xe000) | dst | (Insn{idx} << 8) | (Insn{w} << 20) | (Insn{addr10 & 0x3ffu} << 28) |
           (Insn{idx != kRz ? 1u : 0u} << 38) | (Insn{off_reg} << 39) | (Insn{7u} << 47) |
           (Insn{sat ? 1u : 0u} << 51) | (Insn{sample & 3u} << 52) | (Insn{mode & 3u} << 54);
}
[[nodiscard]] constexpr Insn sm50_tex(uint8_t dst, uint8_t src0, uint8_t src1, uint16_t handle, uint8_t dim,
                                      bool array, uint8_t mask, uint8_t lodm = 0, bool shadow = false,
                                      bool aoffi = false, bool ndv = false) {
    return sm50_base(0xc038) | dst | (Insn{src0} << 8) | (Insn{src1} << 20) | (Insn{array ? 1u : 0u} << 28) |
           (Insn{dim & 3u} << 29) | (Insn{mask & 0xfu} << 31) | (Insn{ndv ? 1u : 0u} << 35) |
           (Insn{handle & 0x1fffu} << 36) | (Insn{shadow ? 1u : 0u} << 50) | (Insn{aoffi ? 1u : 0u} << 54) |
           (Insn{lodm & 3u} << 55);
}
[[nodiscard]] constexpr Insn sm50_tld(uint8_t dst, uint8_t src0, uint8_t src1, uint16_t handle, uint8_t dim,
                                      bool array, uint8_t mask, bool lod = false, bool ms = false,
                                      bool aoffi = false) {
    return sm50_base(0xdc38) | dst | (Insn{src0} << 8) | (Insn{src1} << 20) | (Insn{array ? 1u : 0u} << 28) |
           (Insn{dim & 3u} << 29) | (Insn{mask & 0xfu} << 31) | (Insn{aoffi ? 1u : 0u} << 35) |
           (Insn{handle & 0x1fffu} << 36) | (Insn{ms ? 1u : 0u} << 50) | (Insn{lod ? 1u : 0u} << 55);
}
[[nodiscard]] constexpr Insn sm50_s2r(uint8_t dst, uint8_t sv) {
    return sm50_base(0xf0c8) | dst | (Insn{sv} << 20);
}
[[nodiscard]] constexpr Insn sm50_bar_sync(uint8_t bar_id = 0, uint16_t count = 0) {
    return sm50_base(0xf0a8) | (Insn{bar_id} << 8) | (Insn{count & 0xfffu} << 20) | (Insn{0x80u} << 32) |
           (Insn{7u} << 39) | (Insn{1u} << 43) | (Insn{1u} << 44);
}
[[nodiscard]] constexpr Insn sm50_atomg(uint8_t dst, uint8_t addr, uint8_t data, int32_t off20, uint8_t subop,
                                        uint8_t dtype, bool e64 = true) {
    return sm50_base(0xed00) | dst | (Insn{addr} << 8) | (Insn{data} << 20) | (Insn{uint32_t(off20) & 0xfffffu} << 28) |
           (Insn{e64 ? 1u : 0u} << 48) | (Insn{dtype & 7u} << 49) | (Insn{subop & 0xfu} << 52);
}
[[nodiscard]] constexpr Insn sm50_atomg_cas(uint8_t dst, uint8_t addr, uint8_t data_pair, int32_t off20,
                                            bool u64 = false, bool e64 = true) {
    return sm50_base(0xee00) | dst | (Insn{addr} << 8) | (Insn{data_pair} << 20) |
           (Insn{uint32_t(off20) & 0xfffffu} << 28) | (Insn{e64 ? 1u : 0u} << 48) | (Insn{u64 ? 1u : 0u} << 49) |
           (Insn{15u} << 52);
}

// Re-encodes one final GK104 LIR instruction word (with registers, immediates, branch offsets and texture handles
// filled in) into a Maxwell/Pascal SM50/SM52/SM60/SM61 SASS word, or kBadInsn on unsupported / malformed input.
[[nodiscard]] Insn sm50_encode(Insn gk104_word);

} // namespace fb::max::cg
