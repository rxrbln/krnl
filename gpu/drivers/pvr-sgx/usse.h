// PowerVR SGX535 USSE Instruction Encoder & Fragment Shader Compiler
// Ported 1:1 from usse_isa.{h,c} and usse_cg.c of the open-source SGX535 driver.
// Completely bus-, display-, and OS-agnostic (freestanding C++20).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/ir.h"
#include "drivers/pvr-sgx/state.h"
#include <stddef.h>
#include <stdint.h>

namespace pvr::sgx {

enum UsseBank : uint8_t {
    kUsseTemp = 0,
    kUsseOut,
    kUssePa,
    kUsseSa,
    kUsseConst,
    kUsseImmb,
    kUsseInternal,
    kUsseIndex,
    kUsseBankCount
};

constexpr uint8_t kUsseCZero = 48u; // c48..c51 = 0.0f
constexpr uint8_t kUsseCOne  = 52u; // c52..c55 = 1.0f

enum UsseOp : uint8_t {
    kUsseMad = 0,
    kUsseAdm,
    kUsseMsa,
    kUsseSubFlr,
    kUsseRcp,
    kUsseRsq,
    kUsseLog,
    kUsseExp,
    kUsseDp,
    kUsseMin,
    kUsseMax,
    kUsseDsx,
    kUsseDsy,
    kUsseMov,
    kUsseMovc,
    kUssePckU8F32,
    kUsseUnpckF32U8,
    kUsseSmp,
    kUsseLimm,
    kUsseSmlsi,
    kUsseEmit,
    kUsseNop,
    kUsseBa,
    kUsseBr,
    kUsseTest,
    kUsseWdf,
    kUsseSopwm,
    kUsseAnd,
    kUsseOr,
    kUsseXor,
    kUsseShl,
    kUsseShr,
    kUsseAsr,
    kUsseRol,
    kUsseRaw,
    kUsseOpCount
};

enum UsseMovcTest : uint8_t {
    kUsseMovcTz = 0,
    kUsseMovcTnz,
    kUsseMovcTn,
    kUsseMovcTpz
};

enum UsseSopSel : uint8_t {
    kUsseSopZero = 0,
    kUsseSopSrcAlphaSat,
    kUsseSopSrc1,
    kUsseSopSrc1Alpha,
    kUsseSopSrc2 = 6,
    kUsseSopSrc2Alpha
};

enum UsseSopOp : uint8_t {
    kUsseSopAdd = 0,
    kUsseSopSub,
    kUsseSopMin,
    kUsseSopMax
};

struct UsseOperand {
    uint8_t bank = kUsseTemp;
    uint8_t num = 0;
    uint8_t neg = 0;
    uint8_t abs = 0;
    uint8_t comp = 0;
    uint8_t inv = 0;
};

struct UsseInsn {
    uint8_t     op = kUsseNop;
    UsseOperand dst{};
    UsseOperand src[3]{};

    uint8_t  mask = 1u;
    uint8_t  repeat = 0u;
    uint8_t  skipinv = 1u;
    uint8_t  nosched = 0u;
    uint8_t  end = 0u;
    uint8_t  syncstart = 0u;
    uint8_t  pred = 0u;

    uint8_t  movc_test = kUsseMovcTz;
    uint8_t  movc_type = 0u;
    uint8_t  test_type = 0u;
    uint8_t  test_chan = 0u;
    uint8_t  test_alu = 0u;
    uint8_t  test_pdst = 0u;
    uint8_t  test_wr = 0u;
    uint8_t  bytemask = 0xFu;
    uint8_t  scale = 0u;
    uint8_t  emit_target = 0u;
    uint8_t  emit_freep = 0u;
    uint8_t  smp_dim = 2u;
    uint8_t  smp_drc = 0u;
    uint8_t  sop_sel1 = 0u, sop_sel2 = 0u, sop_mod1 = 0u, sop_mod2 = 0u;
    uint8_t  sop_cop = 0u, sop_aop = 0u, sop_wmask = 0xFu;

    uint32_t imm = 0u;
    uint32_t raw_w1 = 0u;
    int32_t  offset = 0;
};

// Encode one SGX535 USSE instruction to its 64-bit hardware word (lo32 | hi32<<32).
bool usse_encode(const UsseInsn& in, uint64_t& out);

// Check that a compiled program is non-empty and its last instruction carries .end.
bool usse_program_has_end(const uint64_t* code, uint32_t count);

constexpr uint8_t kUsseTestTaz     = 0x03u;
constexpr uint8_t kUsseTestTanz    = 0x05u;
constexpr uint8_t kUsseTestNat     = 0x09u;
constexpr uint8_t kUsseTestAluFadd = 0x00u;
constexpr uint8_t kUsseTestAluAnd  = 0x30u;

// Compiled SGX535 fragment shader output.
constexpr uint32_t kMaxFragInsns = 1024u;
constexpr uint32_t kMaxFragSaDwords = 128u;
constexpr uint32_t kMaxFragTexUnits = 4u;
constexpr uint32_t kMaxDepTexUnits = 4u;

struct CompiledFrag {
    uint64_t code[kMaxFragInsns]{};
    uint32_t ninsns = 0u;
    uint32_t ntemps = 4u;

    bool     uses_color = false;
    bool     color_unpacked_f32 = false; // Iterate color_input as 4 raw F32 floats in pa[0..3]
    bool     has_kill = false;
    uint32_t color_input = 0u; // FS input index for color
    uint32_t ntex = 0u;
    uint32_t tex_unit[kMaxFragTexUnits]{};
    uint32_t tex_input[kMaxFragTexUnits]{}; // FS input index for UV

    // Dependent texture units sampled via USSE SMP2D + WDF using 3-dword SA descriptors {ctl, fmt, addr}.
    uint32_t ndep_tex = 0u;
    uint32_t dep_tex_unit[kMaxDepTexUnits]{};
    uint32_t dep_tex_sa[kMaxDepTexUnits]{};
    uint32_t txl_unit_mask = 0u; // Sampler units sampled via Op::kTxl (LOD 0.0; requires nlevels == 1)

    // Optional constant buffer usage (mapped into sa0..sa[cb_vec4_count*4-1]),
    // followed by dependent texture descriptors in sa[dep_tex_sa[dt]..+2].
    uint32_t sa_dwords = 0u;
    uint16_t cb_buf = 0u;
    uint32_t cb_vec4_count = 0u;
    uint32_t fast_bail = 0u; // Diagnostic: why packed SOPWM fast path was skipped (0 = hit fast path)
};

// Build fast-path fragment programs (1-3 instructions, bit-exact SGX535 encodings).
bool build_frag_color(const BlendDesc& blend, uint32_t blend_const, bool dst_rgba, CompiledFrag& out);
bool build_frag_tex_replace(const BlendDesc& blend, uint32_t blend_const, bool dst_rgba, CompiledFrag& out);
bool build_frag_tex_modulate(const BlendDesc& blend, uint32_t blend_const, bool dst_rgba, CompiledFrag& out);
bool build_frag_dual_tex_modulate(const BlendDesc& blend, uint32_t blend_const, bool dst_rgba, CompiledFrag& out);

// Compile a krnl gpu::shader::Module fragment shader to SGX535 USSE machine code.
// Returns false if the shader uses unsupported features (caller falls back to SwPipe).
bool compile_fragment_ir(const gpu::shader::Module& ir,
                         const BlendDesc& blend, uint32_t blend_const,
                         bool dst_rgba, CompiledFrag& out,
                         uint32_t* fail_reason = nullptr);

// Compiled SGX535 hardware vertex shader (HW T&L, uniforms materialized via LIMM).
constexpr uint32_t kMaxVertInsns  = 1024u;
constexpr uint32_t kMaxVertLimms  = 512u;
constexpr uint32_t kMaxVertInputs = 8u;

struct LimRef {
    uint16_t insn     = 0u; // Instruction index in CompiledVert::code[]
    uint16_t cb_dword = 0u; // Dword index inside constant buffer (vec4_index * 4 + comp)
    uint8_t  cb_buf   = 0u; // Constant buffer slot
};

struct CompiledVert {
    uint64_t code[kMaxVertInsns]{};
    uint32_t ninsns = 0u;
    uint32_t ntemps = 8u;

    LimRef   limms[kMaxVertLimms]{};
    uint32_t nlimms = 0u;

    uint32_t ninputs = 0u;
    uint8_t  in_idx[kMaxVertInputs]{};    // Index into vs.inputs[]
    uint8_t  in_pa_off[kMaxVertInputs]{}; // Starting PA register in [0..vtx_in_floats-1]
    uint8_t  in_ncomp[kMaxVertInputs]{};  // Component count (1..4)
    uint32_t vtx_in_floats  = 0u;         // Padded input width (record_floats() <= 32)
    uint32_t vtx_out_floats = 11u;        // Emitted MTE output width
};

// Compile a krnl gpu::shader::Module vertex shader to SGX535 USSE machine code for HW T&L.
// Emits homogeneous clip-space position o[0..3], base color o[4..7], and texcoords o[8..].
bool compile_vertex_ir(const gpu::shader::Module& vs,
                       const gpu::shader::Module& fs,
                       const CompiledFrag& cf,
                       CompiledVert& out,
                       uint32_t* fail_reason = nullptr);

// Ultra-compact ~38-instruction, 8-temp USSE vertex shader for MVP * pos + passthrough color/texcoords.
bool build_vert_mvp(uint16_t mvp_cb, uint16_t mvp_vec4,
                    uint8_t pos_in_idx, bool has_col, uint8_t col_in_idx, bool col_sat,
                    uint32_t ntex, const uint8_t* tex_in_idx,
                    bool color_unpacked_f32, CompiledVert& out);

// Patch LIMM uniform immediates in a per-draw USSE vertex shader copy at `usse_buf + byte_off/4`.
void patch_vertex_uniforms(uint32_t* usse_buf, uint32_t byte_off,
                           const CompiledVert& cv,
                           const uint32_t* const* cbuf_ptrs,
                           const uint32_t* cbuf_dwords,
                           uint32_t ncbufs);

} // namespace pvr::sgx
