// ARM Mali Midgard (JM v4/v5) 3D, compute, and 2D-via-3D pipe backend for gpu-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "common/vec.h"
#include "core/pipe.h"
#include "core/util/range_heap.h"
#include "drivers/fb_drv.h"
#include "drivers/mali-midgard/midgard_device.h"
#include "drivers/mali-midgard/midgard_shader.h"

namespace fb::midgard {

struct MidgardShader {
    gpu::shader::Stage stage = gpu::shader::Stage::kVertex;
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
    uint8_t  attr_loc[kMaxMidgardAttribs]{};
    MidgardBo code_bo;

    uint64_t shader_pc() const { return (code_bo.va & ~0xFull) | uint64_t(first_tag & 0xFu); }
};

class MidgardPipe {
public:
    MidgardDevice* dev = nullptr;
    FbDev* display = nullptr;
    const char* reason = nullptr;

    uint64_t draws = 0;
    uint64_t clears = 0;
    uint64_t dispatches = 0;
    uint64_t shaders_live = 0;

    bool init(MidgardDevice& d, FbDev& fb);
    void shutdown();
    void attach(FbDev& fb);
    bool ready() const { return ready_; }

    // GPU VA bridge for gpu-srv BOs (VRAM [0, vram_bytes) + sys allocations above)
    uint64_t va_of(uint64_t off) const { return kPipeVaBase + off; }
    bool sys_take(uint64_t bytes, uint64_t& off, uint8_t*& cpu, uint64_t& size);
    uint64_t sys_give(uint64_t off);
    bool sys_map(const uint64_t* bus, uint32_t count, uint32_t page, uint8_t* cpu, uint64_t& off);
    void sys_unmap(uint64_t off);
    uint8_t* sys_cpu(uint64_t off, uint64_t bytes) const;

    // Programmable pipeline entry points
    void caps(abi::PipeCaps& c) const;
    uint32_t fmt_caps(abi::PipeFmt fmt) const;
    gpu::pipe::Shader* shader_create(const gpu::shader::Module& mod);
    void shader_destroy(gpu::pipe::Shader* sh);
    bool draw_supported(const gpu::pipe::State& st, const gpu::pipe::Draw& dr);
    bool draw(gpu::pipe::State& st, const gpu::pipe::Draw& dr);
    bool clear(gpu::pipe::State& st, const gpu::pipe::Clear& cl);
    bool dispatch_supported(const gpu::pipe::State& st, const gpu::pipe::Dispatch& dp);
    bool dispatch(gpu::pipe::State& st, const gpu::pipe::Dispatch& dp);

private:
    struct SysMap {
        uint64_t  off = 0, size = 0;
        uint8_t*  cpu = nullptr;
        MidgardBo bo;
        bool      owned = false;
    };

    bool ready_ = false;
    uint64_t vram_bytes_ = 0;
    gpu::RangeHeap sys_heap_;
    usr::Vec<SysMap> sys_maps_;

    // Persistent GPU arenas for descriptors, tiler heap, polygon list, TLS/WLS, and vertex varyings
    MidgardBo desc_bo_;
    MidgardBo tiler_heap_bo_;
    MidgardBo poly_list_bo_;
    MidgardBo tls_bo_;
    MidgardBo var_pos_bo_;
    uint32_t  desc_pos_ = 0;

    bool fail(const char* why) { reason = why; return false; }
    void reset_desc_arena() { desc_pos_ = 0u; }
    void* alloc_desc(uint32_t bytes, uint32_t align, uint64_t& gpu_va);

    bool emit_stage_bindings(const gpu::pipe::State& st, uint32_t stage, const MidgardShader& sh,
                             const uint32_t num_groups[3],
                             uint64_t& ubos_va, uint64_t& textures_va, uint64_t& samplers_va);
};

} // namespace fb::midgard
