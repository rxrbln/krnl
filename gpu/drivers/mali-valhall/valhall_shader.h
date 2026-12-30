// Arm Mali Valhall (v10) shader compiler: lowers gpu::shader::Module (VS/FS/CS) to 64-bit Valhall ISA
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>
#include "common/vec.h"
#include "core/shader/ir.h"
#include "drivers/mali-valhall/desc.h"

namespace fb::valhall {

// Resource table indices shared between compiler and pipe descriptor setup
constexpr uint32_t kTableIo      = 0u; // VS: attributes, FS: varyings, CS: storage buffers
constexpr uint32_t kTableBuf     = 1u; // VS: pos/varying output buffers, all stages: UBOs (entries 2..17)
constexpr uint32_t kTableTex     = 2u; // Texture descriptors (entries 0..15)
constexpr uint32_t kTableSampler = 3u; // Sampler descriptors (entries 0..15)

// Compiled Valhall v10 shader binary + pipeline metadata
struct CompiledShader {
    gpu::shader::Stage stage = gpu::shader::Stage::kVertex;
    usr::Vec<uint64_t> words; // Valhall 64-bit instructions
    uint16_t preload = 0;     // SPD preload bitmask (R48..R63)
    uint32_t max_reg = 0;     // highest GP register used (0..54)
    uint32_t fau_count = 0;   // number of 64-bit FAU uniform slots used (0..32)
    uint32_t num_varyings = 0;
    uint32_t num_attribs = 0;
    uint32_t num_color_outs = 0;
    uint32_t local_size[3] = {1, 1, 1};
    uint32_t shared_bytes = 0;
    bool uses_discard = false;
    bool early_depth = true;
    bool uses_tex = false;
    bool writes_depth = false;
    const char* error = nullptr;

    desc::Stage hw_stage() const {
        if (stage == gpu::shader::Stage::kVertex) return desc::Stage::kVertex;
        if (stage == gpu::shader::Stage::kFragment) return desc::Stage::kFragment;
        return desc::Stage::kCompute;
    }

    desc::RegAlloc reg_alloc() const {
        return max_reg < 32u && preload == 0u ? desc::RegAlloc::k32PerThread : desc::RegAlloc::k64PerThread;
    }
};

// Compiles a validated gpu::shader::Module (kVertex, kFragment, or kCompute) into Valhall v10 ISA.
bool compile_shader(const gpu::shader::Module& mod, CompiledShader& out);

} // namespace fb::valhall
