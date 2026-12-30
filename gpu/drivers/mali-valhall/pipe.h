// Arm Mali Valhall (v10) CSF 3D graphics & compute pipe backend for gpu-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>
#include "common/vec.h"
#include "core/pipe.h"
#include "core/util/range_heap.h"
#include "drivers/fb_drv.h"
#include "drivers/mali-valhall/desc.h"
#include "drivers/mali-valhall/device.h"
#include "drivers/mali-valhall/valhall_shader.h"

namespace fb::valhall {

// GPU virtual address base for gpu-srv VRAM/system offsets (4 GiB in AS1 48-bit VA space)
constexpr uint64_t kPipeVaBase   = 1ull << 32;
constexpr uint64_t kPipeSysReach = 256ull << 20;

struct ValhallShader {
    gpu::shader::Stage stage = gpu::shader::Stage::kVertex;
    uint16_t preload = 0;
    uint32_t fau_count = 0;
    uint32_t num_varyings = 0;
    uint32_t num_attribs = 0;
    uint32_t num_color_outs = 0;
    uint32_t local_size[3] = {1, 1, 1};
    uint32_t shared_bytes = 0;
    uint32_t inst_count = 0;
    bool uses_discard = false;
    bool early_depth = true;
    bool uses_tex = false;
    bool writes_depth = false;
    Bo code_bo;
    Bo spd_bo;
};

class ValhallPipe {
public:
    Device* dev = nullptr;
    Group* group = nullptr;
    FbDev* display = nullptr;
    const char* reason = nullptr;

    uint64_t draws = 0, clears = 0, dispatches = 0, shaders_live = 0;
    uint64_t last_seq = 0;

    bool init(Device& d, Group& g, FbDev& fb);
    void shutdown();
    void attach(FbDev& fb);

    // GPU address space bridge for gpu-srv (VRAM [0, vram_bytes) + hw_sys_take / hw_sys_map above)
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

    bool ready() const { return ready_; }

private:
    struct SysMap {
        uint64_t off = 0, size = 0;
        uint8_t* cpu = nullptr;
        Bo bo;         // populated for sys_take; empty for sys_map
        bool owned = false;
    };

    bool ready_ = false;
    uint64_t vram_bytes_ = 0;
    gpu::RangeHeap sys_heap_;
    usr::Vec<SysMap> sys_maps_;

    // Persistent GPU resources for 3D tiler, TLS/WLS, descriptors, and command streams
    Bo tiler_heap_bo_;
    Bo poly_list_bo_;
    Bo geom_buf_bo_;
    Bo tls_bo_;
    Bo var_pos_bo_;
    Bo sample_loc_bo_;
    Bo desc_bo_;
    Bo cs_bo_;
    uint32_t desc_pos_ = 0;
    uint32_t cs_pos_ = 0;

    bool fail(const char* why) { reason = why; return false; }
    void* alloc_desc(uint32_t bytes, uint32_t align, uint64_t& gpu_va);
    bool submit_cs(const uint64_t* words, uint32_t count);

    bool build_stage_resources(const gpu::pipe::State& st, uint32_t stage, const ValhallShader& sh,
                               uint64_t& srt_va, uint64_t& fau_va, uint32_t& fau_words, uint64_t& tsd_va);
};

} // namespace fb::valhall
