// NVIDIA Fermi (GF100) driver internal device state and subsystem interfaces
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/nv-common/gpu.h"
#include "drivers/nv-common/gr_gf100.h"
#include "drivers/nv-common/nvdec.h"
#include "drivers/nv-common/pushbuf.h"
#include "drivers/nv-common/vm_gf100.h"

namespace fb::nvf {

using nv::kCpuPoolSize;
using nv::kMsec;
using nv::kVmBase;
using nv::Mem;
using nv::Mmio;
using nv::Pramin;
using nv::VramHeap;

using nv::gf100::GrTopo;
using nv::gf100::kGpcMax;
using nv::gf100::kTpcMax;

using nv::gf100::kKindBlColor;
using nv::gf100::kKindPitch;
using nv::gf100::kKindZ16;
using nv::gf100::kKindZ24S8;
using nv::gf100::kKindZ32F;
using nv::gf100::kKindZ32S8;
using nv::gf100::kVmBlBase;
using nv::gf100::kVmZ16Base;
using nv::gf100::kVmZ24Base;
using nv::gf100::kVmZ32FBase;
using nv::gf100::kVmZ32S8Base;

inline constexpr uint64_t kUserdSize = 128 * 0x1000;

struct Gr {
    GrTopo topo;
    uint32_t ctx_size = 0;
    Mem mmu_wr, mmu_rd, pagepool, bundle_cb, attrib_cb, ctx, mmio_list;
};

struct Chan {
    Mem inst, userd, gpfifo, push, fence, runlist;
    uint32_t id = 0;
    uint32_t gp_put = 0, gp_entries = 0;
    uint32_t push_put = 0, push_words = 0, push_start = 0;
    uint32_t seq = 0, seq_kicked = 0;
    bool work = false;       // methods queued after the last fence
    bool lost = false;       // a wait timed out: the channel is not used again
    uint32_t work_count = 0; // GpuWork::count: changes with every push, not with fences
};

struct Accel;

// GF100 state on top of the shared Tesla/Fermi device (VRAM heaps, display).
struct Device : nv::Gpu {
    Mem vm_pd, bar_inst, bar_pd;
    Gr gr;
    Chan chan;
    Accel* accel = nullptr;
    nv::NvdecState* nvdec = nullptr;
};

inline Device& dev(FbDev* self) { return static_cast<Device&>(*reinterpret_cast<nv::Gpu*>(self)); }

// vm.cc
bool vm_init(Device& d);
void vm_flush(Device& d);

// fifo.cc
bool fifo_init(Device& d);
bool chan_init(Device& d);
bool chan_start(Device& d);
volatile uint32_t* push_reserve(Device& d, uint32_t words);
void push_commit(Device& d, volatile uint32_t* end);
void push_kick(Device& d);
uint32_t fence_emit(Device& d);
bool fence_wait(Device& d, uint32_t seq, uint64_t timeout_ns = 2000 * kMsec);
[[nodiscard]] bool fence_done(Device& d, uint32_t seq);
inline uint32_t fence_value(Device& d) { return d.vrd32(d.chan.fence.vram); }
bool hw_work(FbDev* self, uint32_t n, GpuWork& w);
void fifo_poll_errors(Device& d);
// lost.cc
void chan_lost(Device& d); // once: marks the channel and the device lost (hw_lost) and calls FbDev::gpu_reset

// gr.cc
bool gr_init(Device& d);
bool gr_ctx_init(Device& d);
void gr_poll_errors(Device& d);

// accel.cc
bool accel_init(Device& d);
void accel_hook(Device& d);
// lost.cc: gives the channel up and drops the 2D hooks and 3D flags; the pipe hooks stay, gpu-srv refuses
// their work while hw_lost
void accel_lost(Device& d);

using Pb = nv::Pb<Device>;

} // namespace fb::nvf
