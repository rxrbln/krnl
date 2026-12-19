// PowerVR Rogue BXE-4-32 USC instruction encoder and small fragment shader emitter
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Instruction encodings follow Mesa 22.1.3 Imagination Rogue tables
// (src/imagination/rogue/rogue_encode.c, MIT), validated against the captured
// vendor shaders and Mesa's host compiler output.

#pragma once

#include "core/shader/ir.h"
#include <stdint.h>

namespace pvr::rogue::usc {

struct Reg {
    uint8_t bank = 0; // 0 const/internal/pixel-out, 1 temp, 2 vertex-in, 3 coeff, 4 shared
    uint16_t num = 0;
};

constexpr Reg temp(uint16_t n) { return {1u, n}; }
constexpr Reg const_reg(uint16_t n) { return {0u, n}; }
constexpr Reg internal(uint16_t n) { return {0u, static_cast<uint16_t>(36u + n)}; }
constexpr Reg pixout(uint16_t n) { return {0u, static_cast<uint16_t>(32u + n)}; }
constexpr Reg coeff(uint16_t n) { return {3u, n}; }
constexpr Reg shared(uint16_t n) { return {4u, n}; }

// Low-level instruction encoders. Each writes the full template (including
// padding bytes) and returns its byte count.
uint32_t enc_nop(uint8_t* out);
uint32_t enc_end_frag(uint8_t* out);
uint32_t enc_end_vert(uint8_t* out);
// WDF control group; `pad` (even, up to 14) appends pco-style align padding
// and extends the group header length (pad=2 emits the captured 03 80 6a ff
// f1 ff form).
uint32_t enc_wdf(uint8_t* out, uint32_t drc, uint32_t pad = 0u);
// 14-byte smp2d instruction group for normalized float 2D sampling with four
// channels: s0=image state, s1=coordinates (two consecutive temps), s2=sampler
// state, s3=const0 (unused), s4=result base. Returns 0 if the operands need an
// encoding outside the supported variants.
uint32_t enc_smp2d(uint8_t* out, Reg dst, uint32_t drc, Reg coord, Reg image,
                   Reg sampler, uint32_t channels, bool fcnorm = true,
                   bool nncoords = false);
// 16-byte repeat-4 unpck.u8888.scale group: unpacks the packed PIXOUT
// destination colour into four consecutive float temps starting at dst.
// Returns 0 if dst is not a temp register with number <= 63.
uint32_t enc_unpck_u8888(uint8_t* out, Reg dst);
uint32_t enc_ditr(uint8_t* out, Reg dst, uint32_t drc, Reg coeff, uint32_t count,
                  uint32_t perspective_ctrl, Reg wcoeff, bool sat = false);
uint32_t enc_pixiter_w(uint8_t* out, Reg dst, uint32_t drc, Reg coeff, Reg wcoeff,
                       uint32_t components, bool sat = false);
uint32_t enc_max(uint8_t* out, Reg dst, Reg src0, Reg src1);
uint32_t enc_min(uint8_t* out, Reg dst, Reg src0, Reg src1);
uint32_t enc_pack_u8888(uint8_t* out, Reg dst, Reg src);
uint32_t enc_mov(uint8_t* out, Reg dst, Reg src, bool olchk = false);
uint32_t enc_mov_imm(uint8_t* out, Reg dst, uint32_t imm);
uint32_t enc_fma(uint8_t* out, Reg dst, Reg src0, Reg src1, Reg src2, bool sat = false,
                   bool s0_neg = false, bool s0_abs = false);
uint32_t enc_mul(uint8_t* out, Reg dst, Reg src0, Reg src1, bool sat = false,
                 bool s0_flr = false);
// Single-source float op (`sngl` group): rcp, rsq, log2 and exp2.  Emits the
// compact 8-byte PCO form when both registers fit 1-bit bank / 6-bit index,
// otherwise the extended PCO form (even byte length, word padded with 0xff).
enum class SnglOp : uint32_t { kRcp = 0, kRsq = 1, kLog2 = 2, kExp2 = 3 };
uint32_t enc_sngl(uint8_t* out, Reg dst, Reg src, SnglOp op);

// Constant register aliases for common float values.
constexpr uint16_t kConstZero = 0u; // 0.0f
constexpr uint16_t kConstOne = 64u; // 1.0f

// Raw blend state (numeric values match abi::PipeBlendFactor / PipeBlendEq).
struct FragBlend {
    bool enable = false;
    uint8_t src_rgb = 0, dst_rgb = 0, eq_rgb = 0;
    uint8_t src_a = 0, dst_a = 0, eq_a = 0;
    uint8_t color_mask = 0xfu;
    float color[4] = {};
    bool active() const { return enable || color_mask != 0xfu; }
};

constexpr uint32_t kMaxTextureUnits = 2u;

// Fragment constant-buffer bytes supplied to compile_fragment for kConst
// sources (inline GLSL/fixed-function constants, binding 0..15).  Buffers
// with a null data pointer are treated as unavailable and decline the draw.
struct FragConsts {
    static constexpr uint32_t kMaxBufs = 16u;
    const uint8_t* data[kMaxBufs]{};
    uint32_t bytes[kMaxBufs]{};
};

struct FragProgram {
    static constexpr uint32_t kMaxBytes = 2048u;
    uint8_t code[kMaxBytes]{};
    uint32_t bytes = 0;
    uint32_t temps = 0; // scalar temp registers required (r0..temps-1)
    uint32_t input_index = 0;
    bool uses_varying = false;
    bool perspective = false;
    uint32_t input_count = 1u; // number of vec4 inputs (1..4)
    bool uses_texture = false; // at least one 2D float sampler/kTex present
    uint32_t texture_unit = 0; // last sampled unit (compatibility/diagnostics)
    uint32_t texture_mask = 0; // bit per unit sampled by the fragment shader
    const char* why = nullptr;
};

// Compile the supported fragment shader subset: one kColor0 output, zero to
// four vec4 varying inputs, up to two 2D float samplers, scalar float ops
// Mov/Max/Min/Mul/Mad/Add/Fma/Dp2/Dp3/Dp4, Rcp/Rsq/Sqrt/Log2/Exp2/Floor/
// Fract/Div/Pow and Tex/Txp with swizzles, immediates, kConst sources from
// the supplied FragConsts buffers and saturate.  Optional fixed-function
// blending/colour mask reads the destination from PIXOUT and is lowered into
// the fragment program (no vendor PFO link needed). Everything else is
// declined.
bool compile_fragment(const gpu::shader::Module& ir, FragProgram& out,
                      bool perspective = false, const FragBlend& blend = {},
                      const FragConsts* consts = nullptr);

} // namespace pvr::rogue::usc
