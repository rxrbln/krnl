// Broadcom V3D pipe hooks: memory, fences and the work of gpu-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/bcm-v3d/batch.h"

namespace fb {
struct FbDev;
}

namespace fb::v3d {

// hw_sys_take memory and the GPU work that uses it
struct SysBo {
    Bo bo;
    uint64_t seq = 0;      // last submitted job that uses it
    bool in_batch = false; // a draw of the open batch uses it
};

struct Pipe {
    Device* dev = nullptr;
    Queue queue;
    Arena arena;
    Batch batch;
    bcm::BoList<SysBo> sys;
    gpu::Vec<uint32_t> batch_bos; // GPU addresses of the BOs the open batch uses
    gpu::Vec<uint8_t> view; // the CPU's linear rows of a tiled colour BO (color_cpu_begin)
    gpu::Vec<Bo> oq_pages;       // occlusion counters
    gpu::Vec<uint32_t> oq_free;  // free counter slots
    uint32_t oq_addr = 0;        // counter of the open occlusion query, 0: none
};
extern Pipe g_pipe;

// The sys BO with [gpu, gpu + bytes), nullptr if none
SysBo* sys_find(uint32_t gpu, uint64_t bytes);
// The open batch reads or writes [off, off + bytes) (offsets as in gpu::pipe::Mem)
void batch_uses(uint64_t off, uint64_t bytes);
// batch_copy as a job of its own, ordered with CPU access to both images
bool tlb_copy(const TargetKey& dst, const TargetKey& src, const gpu::pipe::Rect& r);
// Maps the display memory at FbDev::vram_bus when that changed (a mode set), after all work on the old one
void display_sync(FbDev* self);
// The GPU reaches [off, off + bytes): sys memory, or display memory while it is mapped
bool reachable(uint64_t off, uint64_t bytes);
// Every buffer, texture and target of st is reachable
bool state_reachable(const gpu::pipe::State& st, bool indexed);
// Submits the open batch
bool flush(Device& d);
// Waits for all queued work (FbDev::hw_wait_idle)
void wait_idle_hook(FbDev* self);
// Memory of passed jobs goes back
void reclaim(Device& d);
// The memory, fence and clear hooks; drawing comes with the shader compiler
void attach_memory(FbDev& fb, Device& d);

} // namespace fb::v3d
