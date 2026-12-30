// ARM Mali-400 (Utgard) Pixel Processor shader lowering interface
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "drivers/mali-400/pp_codegen.h"

namespace gpu::shader { struct Module; }

namespace fb::pp {

constexpr uint32_t kMaxVaryings = 4u;
constexpr uint32_t kMaxTextures = 4u;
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
    uint8_t     tex_units[kMaxTextures]{};      // IR sampler units mapped to hardware slots 0..3
    uint8_t     uniform_vec4s = 0u;
    UniformSlot uniforms[kMaxUniformVec4s]{};
    bool        uses_discard = false;
    bool        uses_fragcoord = false;
};

// Lower a validated fragment gpu::shader::Module IR into Mali-400 PP VLIW instructions.
bool compile_fragment(const gpu::shader::Module& ir, CompiledFragment& out);

} // namespace fb::pp
