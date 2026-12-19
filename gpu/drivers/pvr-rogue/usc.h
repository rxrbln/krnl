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

// Low-level instruction encoders. Each writes the full template (including
// padding bytes) and returns its byte count.
uint32_t enc_nop(uint8_t* out);
uint32_t enc_end_frag(uint8_t* out);
uint32_t enc_end_vert(uint8_t* out);
uint32_t enc_wdf(uint8_t* out, uint32_t drc);
uint32_t enc_ditr(uint8_t* out, Reg dst, uint32_t drc, Reg coeff, uint32_t count,
                  uint32_t perspective_ctrl, Reg wcoeff, bool sat = false);
uint32_t enc_pixiter_w(uint8_t* out, Reg dst, uint32_t drc, Reg coeff, Reg wcoeff,
                       uint32_t components, bool sat = false);
uint32_t enc_max(uint8_t* out, Reg dst, Reg src0, Reg src1);
uint32_t enc_min(uint8_t* out, Reg dst, Reg src0, Reg src1);
uint32_t enc_pack_u8888(uint8_t* out, Reg dst, Reg src);
uint32_t enc_mov(uint8_t* out, Reg dst, Reg src, bool olchk = false);
uint32_t enc_mov_imm(uint8_t* out, Reg dst, uint32_t imm);
uint32_t enc_fma(uint8_t* out, Reg dst, Reg src0, Reg src1, Reg src2, bool sat = false);
uint32_t enc_mul(uint8_t* out, Reg dst, Reg src0, Reg src1, bool sat = false);

// Constant register aliases for common float values.
constexpr uint16_t kConstZero = 0u; // 0.0f
constexpr uint16_t kConstOne = 64u; // 1.0f

struct FragProgram {
    static constexpr uint32_t kMaxBytes = 2048u;
    uint8_t code[kMaxBytes]{};
    uint32_t bytes = 0;
    uint32_t temps = 0; // scalar temp registers required (r0..temps-1)
    uint32_t input_index = 0;
    bool uses_varying = false;
    bool perspective = false;
    uint32_t input_count = 1u; // number of vec4 inputs (1..4)
    const char* why = nullptr;
};

// Compile the supported fragment shader subset: one kColor0 output, up to four
// vec4 varying inputs, scalar float ops Mov/Max/Min/Mul/Mad/Add/Fma with
// swizzles, immediates and saturate. Everything else is declined.
bool compile_fragment(const gpu::shader::Module& ir, FragProgram& out,
                      bool perspective = false);

} // namespace pvr::rogue::usc
