// ARM Mali Midgard VLIW shader compiler interface (gpu::shader::Module -> Midgard binary)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "core/shader/ir.h"
#include "core/vec.h"
#include "drivers/mali-midgard/midgard_isa.h"

namespace fb::midgard {

constexpr uint32_t kMaxMidgardVaryings = 16u;
constexpr uint32_t kMaxMidgardAttribs  = 16u;
constexpr uint32_t kSysUboSlot         = 15u; // Dedicated UBO slot for SSBO base pointers & compute num_groups

struct CompiledMidgardShader {
    gpu::shader::Stage stage = gpu::shader::Stage::kVertex;
    gpu::Vec<uint8_t>  code;
    uint8_t  first_tag = isa::kTagBreak;
    uint8_t  work_reg_count = 1u;
    uint8_t  uniform_count = 0u;
    uint8_t  ubo_count = 0u;
    uint16_t attrib_count = 0u;
    uint16_t varying_count = 0u;
    uint16_t texture_count = 0u;
    uint16_t sampler_count = 0u;
    uint32_t bundle_count = 0u;
    uint32_t quadword_count = 0u;
    uint32_t local_size[3] = {1u, 1u, 1u};
    uint32_t shared_bytes = 0u;
    bool     uses_discard = false;
    bool     early_depth = true;
    bool     writes_depth = false;
    bool     uses_barrier = false;
    bool     has_side_effects = false;
    bool     uses_tex = false;
    bool     uses_sys_ubo = false;
    bool     uses_vertex_id = false;
    bool     uses_instance_id = false;
    uint8_t  num_color_outs = 0u;
    // Varying slot mapping: for VS outputs (slot 0 = position, 1.. = user varyings) & FS inputs
    uint8_t  pos_out_idx = 0xFFu;
    uint8_t  depth_out_idx = 0xFFu;
    uint8_t  color_out_idx[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu};
    uint8_t  vary_sem[kMaxMidgardVaryings]{};
    uint8_t  vary_sem_idx[kMaxMidgardVaryings]{};
    uint8_t  attr_loc[kMaxMidgardAttribs]{};
    const char* error = nullptr;
};

bool compile_midgard_shader(const gpu::shader::Module& mod, CompiledMidgardShader& out);

} // namespace fb::midgard
