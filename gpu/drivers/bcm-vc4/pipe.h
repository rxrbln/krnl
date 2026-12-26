// VideoCore IV pipe: memory of gpu-srv, batches of draws and the hooks of the 3D interface
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "core/pipe.h"
#include "drivers/bcm-common/arena.h"
#include "drivers/bcm-vc4/compiler.h"
#include "drivers/bcm-vc4/format.h"
#include "drivers/bcm-vc4/frame.h"
#include "drivers/bcm-vc4/job.h"
#include "drivers/bcm-vc4/tiling.h"
#include "drivers/fb_drv.h"

namespace fb::vc4 {

using Arena = bcm::Arena<Device, Bo, Queue, 128u * 1024u>;

// Offsets of gpu::pipe::Mem: the display memory from 0 on, then all RAM by its physical address
constexpr uint64_t kSysBase = kRamEnd;
constexpr uint64_t kIdleUs = 30000000u; // longer than kJobLimitUs: the hang check ends a job before

// hw_sys_take memory and the GPU work that uses it
struct SysBo {
    Bo bo;
    uint64_t seq = 0, write_seq = 0;             // last jobs that use and write it
    bool in_batch = false, batch_writes = false; // the open batch does
};

// A level of an image as the tile buffer loads and stores it
struct TargetKey {
    uint32_t addr = 0;
    uint32_t stride = 0, unit = 1; // pixels of a row in memory, and what it is a multiple of
    uint32_t w = 0, h = 0;
    abi::PipeFmt fmt = abi::PipeFmt::kNone;
    cl::MemFormat mem = cl::kRaster;
    bool partial = false; // the rows go on behind the image: stores beyond it hit other pixels
    bool operator==(const TargetKey&) const = default;
};

// HW-2116: more draws in one binning list lock it up (Mesa vc4_draw.c:36). Batches end before
constexpr uint32_t kDrawLimit = 0x1ef0, kMaxDraws = kDrawLimit - 1024;

// The draws to one set of targets, binned together and rendered at flush
struct Batch {
    bool open = false;
    TargetKey color, zs; // as bound
    TargetKey drawn;     // the colour image rendered to: color, or a copy in the stride of the depth image
    gpu::pipe::Surface copied; // valid: what drawn goes back to
    Frame frame;
    cl::List bcl;
    gpu::Vec<uint8_t> state; // the state packets of the last draw
    uint32_t draws = 0, tile_mem = 0;
    uint64_t bin_after = 0;
    bool color_clear = false, zs_clear = false, color_written = false, zs_used = false, zs_written = false;
    uint32_t x0 = ~0u, y0 = ~0u, x1 = 0, y1 = 0; // pixels touched
};

struct TileSlot {
    Bo bo;
    uint64_t seq = 0; // last job with it
};

struct Pipe {
    Device* dev = nullptr;
    FbDev* fb = nullptr;
    Queue queue;
    Arena arena;
    Batch batch;
    TileSlot slot[2]; // two frames: one bins while the other renders
    uint32_t next_slot = 0;
    Bo copy; // Batch::drawn in the stride of a depth image
    bcm::BoList<SysBo> sys;
    gpu::Vec<uint32_t> batch_bos; // GPU addresses of the BOs the open batch uses
    gpu::Vec<uint8_t> view;       // the CPU's linear rows of a tiled colour BO
    uint64_t display_bus = 0;     // FbDev::vram_bus the queued work was built with
};
extern Pipe g_pipe;

// Bus address of a pipe memory offset, 0: the GPU cannot reach it
uint32_t gpu_addr(uint64_t off, uint64_t bytes);
// The open batch reads or writes [off, off + bytes)
SysBo* batch_uses(uint64_t off, uint64_t bytes, bool write);
// Before work on the display memory: its place may have changed with a mode set
void display_sync();
uint8_t* cpu_addr(uint64_t off, uint64_t bytes);
// CPU access in order with queued GPU work: what uses the memory finishes first, for reads what writes it
bool cpu_ready(uint64_t off, uint64_t bytes, bool write);
void wait_idle();
void reclaim();

// batch.cc
bool key_of(const gpu::pipe::Surface& s, TargetKey& k);
bool batch_targets(const gpu::pipe::State& st, TargetKey& color, TargetKey& zs);
// Opens a batch for the targets of st, flushing the open one if they differ or it has no room for so many draws
bool batch_use(const gpu::pipe::State& st, uint32_t draws = 1);
// A clear of whole targets before any draw becomes the clear of the tile buffer; false: it needs a draw
bool batch_clear(const gpu::pipe::State& st, const gpu::pipe::Clear& c);
bool batch_flush();
// List bytes in job memory, in chunks linked by branches
bool place_list(const cl::List& l, uint32_t& start, uint32_t& end);

// draw.cc, clear.cc
bool draw_state(gpu::pipe::State& st, const gpu::pipe::Draw& dr);
gpu::pipe::Shader* shader_new(const gpu::shader::Module& ir);
void shader_free(gpu::pipe::Shader* sh);
void attach_draw(FbDev& fb);
bool shader_clear(const gpu::pipe::State& st, const gpu::pipe::Clear& c);
// Pixels sr of src to dr of dst with a textured rectangle; src: a colour image in the driver's layout
bool draw_blit(const gpu::pipe::Surface& dst, const gpu::pipe::Rect& dr, const gpu::pipe::Surface& src, const gpu::pipe::Rect& sr,
               abi::PipeFilter filter, bool mirror_x, bool mirror_y);

// pipe.cc, query.cc
void attach_memory(FbDev& fb, Device& d);
void attach_queries(FbDev& fb);

// selftest.cc: a frame binned and rendered to memory
bool selftest(Device& d, Queue& q);

} // namespace fb::vc4
