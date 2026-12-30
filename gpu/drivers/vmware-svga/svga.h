// VMware SVGA II driver state, register access and the command FIFO
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/util/wait.h"
#include "core/vec.h"
#include "drivers/fb_drv.h"
#include "drivers/vmware-svga/svga_io.h"
#include "drivers/vmware-svga/svga3d_regs.h"
#include "drivers/vmware-svga/svga_regs.h"

namespace fb::svga {

constexpr uint32_t kTimeoutUs = 2000000;
inline uint32_t lo(uint64_t v) { return static_cast<uint32_t>(v); }
inline uint32_t hi(uint64_t v) { return static_cast<uint32_t>(v >> 32); }

// A screen depth of FbDev and how the device shows it: bits per pixel, SVGA_REG_DEPTH and the colour masks
struct DepthMode {
    uint32_t depth, bpp, svga_depth, red, green, blue;
};

// A guest-backed memory object: its pages and the page table the device walks
struct Mob {
    uint32_t id = kInvalidId, depth = 0;
    uint64_t root = 0; // page number of the only data page or of the top table page
    DevMem data, pt;
};

// Ids of one kind of object, below the size of its table
struct IdPool {
    gpu::Vec<uint8_t> used;
    uint32_t limit = 0, hint = 0;
    uint32_t take();
    void give(uint32_t id);
};

struct SysBo;

// What a surface of the device is: SVGA3dSurfaceFormat, the low surface flags, sizes; layers counts cube faces
struct ResDesc {
    uint32_t fmt = 0, flags = 0, flags_hi = 0, w = 1, h = 1, depth = 1, levels = 1, layers = 1, samples = 1;
    bool operator==(const ResDesc&) const = default;
};

// A surface of the device over the pages of a BO, from their start; the device works on a copy of its own
struct Res {
    uint32_t sid = kInvalidId;
    SysBo* bo = nullptr;
    ResDesc desc;
    uint32_t bytes = 0;  // of the pages it covers
    uint32_t gen = 0;    // contents of the pages its copy holds, 0: none
    bool dirty = false;  // the device wrote its copy since
};

// A BO of gpu-srv in system memory (hw_sys_take, or the pages of a shared buffer through hw_sys_map) as a MOB
struct SysBo {
    uint64_t off = 0;    // in the offsets of gpu-srv, past the frame buffer
    uint8_t* cpu = nullptr;
    uint32_t bytes = 0;
    bool shared = false; // clients write the pages whenever they like
    Mob mob;             // owns the pages unless shared
    uint32_t gen = 1;    // changes whenever the pages do
    Res* front = nullptr; // the surface whose copy is newer than the pages
    uint64_t busy = 0;   // fence of the last command that reads or writes the pages
    gpu::Vec<Res*> res;
};

// A command buffer: the header, then the commands, in one contiguous range
struct CmdBuf {
    enum State : uint8_t { kFree, kQueued, kSent, kDone }; // kQueued: waits for a full queue, kDone: retired out of order
    DevMem mem;
    uint64_t seq = 0;             // its fence
    uint32_t bytes = 0, start = 0; // commands; the first one the device runs, past a refused command
    uint32_t flags = 0, cid = 0;
    State state = kFree;
};

struct SvgaDev;

// SVGA3D state: command buffers, object tables and one DX context
struct Gb {
    bool dx = false, ready = false; // the device offers a DX context; it is set up
    bool cb = false, lost = false;  // command buffers carry all commands; the device stopped taking them
    uint32_t cap2 = 0, cb_max = 0;
    uint64_t cb_id = 0;
    gpu::Vec<uint32_t> devcaps;
    static constexpr uint32_t kRingSlots = 8; // below SVGA_CB_MAX_QUEUED_PER_CONTEXT (S:257)
    CmdBuf ring[kRingSlots]; // filled at open, in flight from tail on
    CmdBuf dc;             // the device queue
    uint32_t open = 0, tail = 0;
    uint64_t seq_last = 0, seq_done = 0;
    uint32_t errors = 0, error_cmd = 0, queue_full = 0; // refused commands, the last one's id; full queues met
    Mob otable[kOtCount];
    uint32_t ot_entries[kOtCount] = {};
    IdPool mobs, surfaces, dx_contexts, rt_views;
    struct Px* px = nullptr; // the pipe's objects (pipe.cc)
    struct Qx* qx = nullptr; // queries (query.cc)
    gpu::Vec<SysBo*> bos; // by offset
    uint64_t sys_base = 0, sys_end = 0;
    bool st_on = false;     // screen target 0 shows a surface, the frame buffer in BAR 1 is hidden
    uint32_t st_sid = kInvalidId, st_w = 0, st_h = 0, st_max_w = 0, st_max_h = 0, st_shows = 0;
    uint32_t cid = kInvalidId;
    Mob ctx_mob, cotable[kCoCount];
};

struct SvgaDev {
    FbDev base;
    Sys sys;
    uint16_t port = 0;
    volatile uint32_t* fifo = nullptr;
    uint32_t fifo_bytes = 0, fifo_min = 0, next = 0; // next: our copy of SVGA_FIFO_NEXT_CMD
    uintptr_t vram = 0;
    uint64_t vram_size = 0;
    uint32_t caps = 0, fifo_caps = 0, max_w = 0, max_h = 0;
    bool lost = false; // the device stopped taking commands
    bool rects_ok = false; // rect commands arrive at the current mode
    uint64_t probe_after_us = 0;
    uint32_t rects = 0; // rect commands sent
    gpu::Vec<uint32_t> cmd;            // the command being built
    uint64_t fence_seq = 0, fence_done = 0;
    gpu::Vec<uint32_t> cursor;         // last shape, 64x64 ARGB, to define again at another depth
    uint32_t cursor_hx = 0, cursor_hy = 0;
    Gb gb;

    uint32_t rd(uint32_t reg) const {
        port_out32(port + kIndexPort, reg);
        return port_in32(port + kValuePort);
    }
    void wr(uint32_t reg, uint32_t v) const {
        port_out32(port + kIndexPort, reg);
        port_out32(port + kValuePort, v);
    }
    uint32_t fifo_rd(uint32_t i) const { return abi::le32_to_cpu(fifo[i]); }
    void fifo_wr(uint32_t i, uint32_t v) const { fifo[i] = abi::cpu_to_le32(v); }
    bool fifo_has(uint32_t reg) const { return reg * 4u < fifo_min; }
    template <class Cond> bool wait_for(Cond&& cond) const { return gpu::wait_for(sys, cond, kTimeoutUs); }

    // Starts a command; words follow with put(), fifo_commit() hands it to the device
    void begin(uint32_t id) { cmd.clear(), cmd.push(id); }
    void put(uint32_t w) { cmd.push(w); }
};

inline SvgaDev& dev(FbDev* self) { return *reinterpret_cast<SvgaDev*>(self); }

bool fifo_init(SvgaDev& d);
bool fifo_commit(SvgaDev& d);
void fifo_ping(SvgaDev& d, uint32_t reason);
bool sync_idle(SvgaDev& d);

bool cb_init(SvgaDev& d);
void cb_fini(SvgaDev& d);
// Room for a command of `words` in the open buffer, of the DX context or not; valid until the next call
uint32_t* cmd_space(SvgaDev& d, bool dx, uint32_t words);
bool cb_flush(SvgaDev& d);
bool cb_passed(SvgaDev& d, uint64_t seq);
bool cb_wait(SvgaDev& d, uint64_t seq);
bool cb_idle(SvgaDev& d);
uint64_t cb_fence(SvgaDev& d);
template <class... W> bool put3d(SvgaDev& d, bool dx, uint32_t id, W... body) {
    uint32_t* w = cmd_space(d, dx, 2u + sizeof...(body));
    if (!w) return false;
    uint32_t i = 2;
    w[0] = abi::cpu_to_le32(id), w[1] = abi::cpu_to_le32(static_cast<uint32_t>(sizeof...(body) * 4u));
    ((w[i++] = abi::cpu_to_le32(static_cast<uint32_t>(body))), ...);
    return true;
}

inline bool put3dv(SvgaDev& d, bool dx, uint32_t id, const uint32_t* body, uint32_t n) {
    uint32_t* w = cmd_space(d, dx, 2u + n);
    if (!w) return false;
    w[0] = abi::cpu_to_le32(id), w[1] = abi::cpu_to_le32(n * 4u);
    for (uint32_t i = 0; i < n; ++i) w[2 + i] = abi::cpu_to_le32(body[i]);
    return true;
}

bool cotable_grow(SvgaDev& d, uint32_t type, uint32_t bytes);
bool gb_probe(SvgaDev& d);
bool gb_init(SvgaDev& d);
void gb_fini(SvgaDev& d);
bool mob_create(SvgaDev& d, uint32_t bytes, Mob& m);
bool mob_create_pages(SvgaDev& d, Mob& m);
void mob_destroy(SvgaDev& d, Mob& m);
// Memory of gpu-srv (mem.cc)
void mem_init(SvgaDev& d);
void mem_hooks(FbDev& b);
SysBo* bo_take(SvgaDev& d, uint32_t bytes);
SysBo* bo_map(SvgaDev& d, const uint64_t* bus, uint32_t count, uint32_t page, uint8_t* cpu);
void bo_give(SvgaDev& d, SysBo* bo);
SysBo* bo_at(SvgaDev& d, uint64_t off, uint64_t bytes = 1);
// The surface of that description over bo, defined at first use
Res* res_get(SvgaDev& d, SysBo& bo, const ResDesc& desc);
uint32_t res_bytes(const ResDesc& desc);
uint32_t res_offset(const ResDesc& desc, uint32_t level, uint32_t layer); // of an image in the pages
uint32_t res_pitch(const ResDesc& desc, uint32_t level);
// Before the device reads r, after it wrote r; before the CPU reads the pages, before and after it writes them
bool res_use(SvgaDev& d, Res& r);
void res_wrote(Res& r);
bool bo_cpu_read(SvgaDev& d, SysBo& bo);
bool bo_cpu_write(SvgaDev& d, SysBo& bo, bool partial);
void bo_cpu_wrote(SysBo& bo);
bool mem_read_all(SvgaDev& d);  // every copy newer than its pages written back, then idle
void mem_submit_end(SvgaDev& d); // the end of a submission: shared pages may have changed
uint32_t fmt_block(uint32_t fmt, uint32_t& bw, uint32_t& bh); // bytes of a block of the SVGA3D format

// Display of surfaces through screen target 0 (display.cc)
ResDesc color_desc(const SvgaDev& d, abi::PipeFmt fmt, uint32_t w, uint32_t h);
void display_hooks(FbDev& b);

// The programmable pipe (pipe.cc)
void pipe_hooks(FbDev& b);
uint32_t co_take(SvgaDev& d, uint32_t type); // an id of a DX context object table, which grows as needed
void co_give(SvgaDev& d, uint32_t type, uint32_t id);
// Queries (query.cc): what draws count, samples or primitives (generated, written); query_sync before every draw
// command with what it counts, 0 for the driver's own
constexpr uint32_t kQueryOcc = 1u, kQueryPrims = 2u, kQueryGs = 4u; // kQueryGs: kQueryPrims of a GL program's GS
void query_hooks(FbDev& b);
bool query_sync(SvgaDev& d, uint32_t counts);
void query_fini(SvgaDev& d);
void pipe_fini(SvgaDev& d);
void pipe_drop_sid(SvgaDev& d, uint32_t sid); // views of a surface that goes
void display_legacy(SvgaDev& d); // back to the frame buffer in BAR 1
uint32_t rt_view_create(SvgaDev& d, const Res& s);
void rt_view_destroy(SvgaDev& d, uint32_t view);
bool rt_view_clear(SvgaDev& d, uint32_t view, const float rgba[4]);

} // namespace fb::svga
