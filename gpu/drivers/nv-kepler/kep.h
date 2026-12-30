// NVIDIA Kepler (GK104-GK208) driver internal device state and subsystem interfaces
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/nv-common/gpu.h"
#include "drivers/nv-common/gr_gf100.h"
#include "drivers/nv-common/nvdec.h"
#include "drivers/nv-common/pushbuf.h"
#include "drivers/nv-common/vm_gf100.h"
#include "drivers/nv-kepler/grfw.h"
#include "core/vec.h"

namespace fb::kep {

using nv::kCpuPoolSize;
using nv::kMsec;
using nv::kVmBase;
using nv::Mem;
using nv::Mmio;
using nv::Pramin;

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

// Classes of NVIDIA's class headers (open-gpu-doc classes/*/README.txt).
inline constexpr uint32_t kClassChannel = 0xa06f; // KEPLER_CHANNEL_GPFIFO_A
inline constexpr uint32_t kClassCopy = 0xa0b5;    // KEPLER_DMA_COPY_A
inline constexpr uint32_t kClass2d = 0x902d;      // FERMI_TWOD_A

struct Chip {
    uint16_t chipset;
    const char* name;
    uint16_t cls3d, cls_compute, cls_i2m, disp_core;
    uint8_t sm;            // shader model: 30 (GK104/106/107) or 35 (GK110, GK208)
    uint32_t pbdma_timeout; // 0x04012c per PBDMA (nouveau gk208_runq_init), 0: left alone
};
const Chip* chip_find(uint32_t chipset);

// Engine types of the device info table at 0x022700 (nouveau gk104_top_parse).
enum class EngType : uint8_t { kGr = 0, kCe0 = 1, kCe1 = 2, kCe2 = 3, kMspdec = 8, kNvdec = 16, kOther = 0xff };

struct Engine {
    EngType type = EngType::kOther;
    int8_t engine = -1, runlist = -1, intr = -1, reset = -1, fault = -1;
    uint32_t addr = 0;
};

// Parses the device info table; false when it lists no engine.
bool top_parse(const Mmio& m, gpu::Vec<Engine>& out);

// One GPFIFO channel on one runlist.
struct Chan {
    Mem inst, gpfifo, push, fence, runlist;
    uint32_t id = 0, runl = 0;
    uint32_t gp_put = 0, gp_entries = 0;
    uint32_t push_put = 0, push_words = 0, push_start = 0;
    uint32_t seq = 0, seq_kicked = 0;
    bool work = false;       // methods queued after the last fence
    bool lost = false;       // a wait timed out: the channel is not used again
    uint32_t work_count = 0; // GpuWork::count: changes with every push, not with fences
};

struct Gr {
    nv::gf100::GrTopo topo;
    GrFw fw;
    uint32_t ctx_size = 0, zcull_size = 0, pm_size = 0;
    Mem mmu_wr, mmu_rd, pagepool, bundle_cb, attrib_cb, ctx, golden, mmio_list;
    uint32_t mmio_pairs = 0;
    int32_t chan = -1; // channel of the GR engine
};

struct PipeCtx;

struct Device : nv::Gpu {
    const Chip* chip = nullptr;
    Mem vm_pd, bar_inst, bar_pd, userd;
    uint32_t userd_chans = 0;
    uint32_t pbdma_mask = 0;
    gpu::Vec<Engine> engines;
    gpu::Vec<Chan> chans;
    int32_t ce_chan = -1; // channel of the copy engine used for 2D
    int32_t nvdec_chan = -1; // channel of the MSPDEC/NVDEC engine
    nv::NvdecState* nvdec = nullptr;
    FwLoader fw_loader;
    Gr gr;
    // Cross-channel order (fifo.cc push_reserve): [t * chans + s] is Chan::work_count of channel s when channel t
    // last waited for it
    gpu::Vec<uint32_t> synced;
    PipeCtx* pipe = nullptr; // programmable pipeline (pipe.h), after gr_init
};

inline Device& dev(FbDev* self) { return static_cast<Device&>(*reinterpret_cast<nv::Gpu*>(self)); }

// vm.cc
bool vm_init(Device& d);
void vm_flush(Device& d);

// fifo.cc
bool fifo_init(Device& d);
// Creates a channel on the runlist of `e`; returns its index in d.chans or -1.
int32_t chan_new(Device& d, const Engine& e);
bool fifo_poll_errors(Device& d);

// Push buffer and fences of one channel; Ring is what nv::Pb and the shared ring helpers write through.
struct Ring {
    Device& dev;
    Chan& chan;
    volatile uint8_t* bar1;
    const char*& status;
    Ring(Device& d, Chan& c) : dev(d), chan(c), bar1(d.bar1), status(d.status) {}
    [[nodiscard]] volatile uint32_t* cpu32(uint64_t vram) const { return dev.cpu32(vram); }
    bool fail(const char* why) { return dev.fail(why); }
};
// Before the words: a GPU wait for the work queued on the other channels since this one last waited for it, so all
// channels run in submission order.
volatile uint32_t* push_reserve(Ring& r, uint32_t words);
void push_commit(Ring& r, volatile uint32_t* end);
void push_kick(Ring& r);
uint32_t fence_emit(Ring& r);
bool fence_wait(Ring& r, uint32_t seq, uint64_t timeout_ns = 2000 * kMsec);
[[nodiscard]] bool fence_done(Ring& r, uint32_t seq);
uint32_t fence_value(Ring& r);
void chan_lost(Ring& r);
void chans_idle(Device& d); // every channel with work outstanding

using Pb = nv::Pb<Ring>;

// gr.cc: PGRAPH with run-time microcode and tables, the golden context and the GR channel with its objects
bool gr_init(Device& d);
// gr_init with d.fw_loader reading the firmware directories (grload.cc).
bool gr_init_files(Device& d, abi::IoRing& ring);
void gr_poll_errors(Device& d);
// Subchannels of the GR channel.
inline constexpr uint32_t kSubc3d = 0, kSubcCompute = 1, kSubcI2m = 2, kSubc2d = 3;

// ce.cc
// One side of a copy: pitch linear (pitch > 0) or block-linear with GF100 GOBs; x and width in bytes.
struct CeSurf {
    uint64_t va = 0;
    uint32_t pitch = 0;
    uint32_t width = 0, height = 0, depth = 1; // block-linear level
    uint8_t bh = 0, bd = 0;                    // log2 GOBs per block in y and z
    uint32_t x = 0, y = 0, z = 0;
};
bool ce_surf_ok(const CeSurf& s, uint32_t w_bytes, uint32_t h);
// Queues a copy of w_bytes x h on the copy engine channel; callers fence it as needed.
bool ce_copy(Device& d, const CeSurf& dst, const CeSurf& src, uint32_t w_bytes, uint32_t h);
bool ce_init(Device& d);
void ce_hook(Device& d);
void ce_lost(Device& d);

} // namespace fb::kep
