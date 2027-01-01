// ARM Mali-400 (Utgard) Pixel Processor shader lowering interface
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "abi/drm.h"
#include "drivers/mali-400/pp_codegen.h"

namespace gpu::shader { struct Module; }
namespace gpu::pipe { struct DrawConstant; }

namespace fb::pp {

constexpr uint32_t kMaxVaryings = 4u;
// Reserve the ES 2.0 fragment sampler minimum in every draw state.
constexpr uint32_t kMaxTextures = 8u;
constexpr uint32_t kMaxUniformVec4s = 32u;

struct UniformSlot {
    uint16_t buf = 0u;
    uint32_t vec4_index = 0u;
};

struct CompiledFragment {
    Program     program{};
    uint8_t     varying_count = 0u;
    uint8_t     varying_inputs[kMaxVaryings]{}; // IR input indices mapped to varying slots 0..3
    bool        varying_flat[kMaxVaryings]{};
    uint8_t     texture_count = 0u;
    uint8_t     tex_units[kMaxTextures]{};      // IR sampler units mapped to dense hardware slots
    uint8_t     uniform_vec4s = 0u;
    UniformSlot uniforms[kMaxUniformVec4s]{};
    abi::PipeCompare alpha_func = abi::PipeCompare::kAlways;
    uint32_t    alpha_word = 0; // scalar in fragment constant buffer 0
    bool        uses_discard = false;
    bool        uses_fragcoord = false;

    // When every input color is white, a texture modulation can replace
    // the initial varying load and multiply with one sampler instruction.
    uint32_t white_sample[9]{};
    uint8_t white_words = 0;
    uint8_t after_sample = 0;

    uint32_t upload(uint32_t* dst, bool white) const {
        if (white && white_words) {
            __builtin_memcpy(dst, white_sample, white_words * sizeof(uint32_t));
            __builtin_memcpy(dst + white_words, program.words + after_sample,
                             (program.word_count - after_sample) * sizeof(uint32_t));
            return white_words;
        }
        __builtin_memcpy(dst, program.words, program.word_count * sizeof(uint32_t));
        return program.first_instr_words;
    }
};

// Lower a validated fragment gpu::shader::Module IR into Mali-400 PP VLIW instructions.
bool compile_fragment(const gpu::shader::Module& ir, CompiledFragment& out, bool compact = false,
                      const gpu::pipe::DrawConstant* draw = nullptr);

} // namespace fb::pp
