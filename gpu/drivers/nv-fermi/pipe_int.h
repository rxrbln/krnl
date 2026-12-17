// NVIDIA GF100 programmable pipeline: state shared by the draw path (pipe.cc) and compute (compute.cc)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "prog.h"

#include "core/pipe.h"
#include "core/vec.h"

namespace fb::nvf {

namespace P = gpu::pipe;

struct QSlot {
    uint64_t vram;
    uint32_t seq;
    bool fence = false; // seq is the fence sequence of a report without a sequence word
};
struct HwQuery;
// Query types the 3D counters report, per draw
inline constexpr abi::PipeQueryType kCounterType[] = {
    abi::PipeQueryType::kPrimsGenerated, abi::PipeQueryType::kIaVertices, abi::PipeQueryType::kIaPrims,
    abi::PipeQueryType::kVsInvocations,  abi::PipeQueryType::kGsInvocations, abi::PipeQueryType::kGsPrims,
    abi::PipeQueryType::kClipInvocations, abi::PipeQueryType::kClipPrims,  abi::PipeQueryType::kFsInvocations};
inline constexpr uint32_t kCounters = sizeof(kCounterType) / sizeof(kCounterType[0]);

inline constexpr uint32_t kStageCs = 2, kCbStages = P::kGfxStages + 1; // gpu::pipe stage of compute
inline constexpr uint32_t kAuxBytes = 256, kCbMax = 65536, kCbUser = 15;
inline constexpr uint32_t kCpAuxBytes = 512; // compute c[0]: storage buffer info (Sm20 contract)
inline constexpr uint32_t kHwUnits = 16;     // TEX_LIMITS 0x54: 16 samplers, 32 textures per stage

struct PipeCtx {
    struct Slot { // per stage constant buffer slot c[n] as last bound
        uint64_t va = 0;
        uint32_t size = 0;
    };
    struct TexCache {
        uint32_t words[16]{};
        uint32_t idx = 0;
        bool valid = false;
    };
    Mem aux, ucb, cp_aux;
    Ring staging;
    uint32_t aux_shadow[P::kGfxStages][8]{};
    gpu::Vec<uint32_t> cb_shadow[kCbStages][P::kMaxCbufs];
    Slot slot[P::kGfxStages][16];
    TexCache tex[kCbStages][P::kMaxUnits];
    uint32_t tex_seq[kTexEntries - kTexAccel]{};
    uint16_t tex_owner[kTexEntries - kTexAccel]{};
    uint32_t tex_next = 0;
    gpu::Vec<P::Mem> rt_written; // render target ranges written since the last texture-cache barrier
    P::State last;               // state as emitted, compared section by section
    bool valid = false;          // `last` and the slot/aux shadows match the hardware
    bool mem_dirty = true;       // buffer contents changed since the last draw
    bool tex_dirty = true;       // texture contents changed since the last draw
    bool gr_busy = false;        // 3D work since the last SERIALIZE
    bool cp_tex_dirty = true;    // texture contents changed since the last dispatch
    uint32_t index_bias = 0, restart = ~0u, restart_index = 0;
    Program* null_fs = nullptr; // bound when the state has no fragment shader (depth-only passes)
    // Query reports: 16-byte slots in CPU-visible VRAM pages
    gpu::Vec<Mem> qpages;
    gpu::Vec<uint64_t> qfree;
    gpu::Vec<QSlot> qorphans; // slots of destroyed queries the GPU may still write
    uint32_t qseq = 0;
    HwQuery* prims[kCounters]{}; // open counter intervals, counted per draw
    HwQuery* cs_inv = nullptr;   // open compute invocation interval, counted by the CPU (as Mesa nvc0)
    bool samplecnt = false;      // SAMPLECNT_ENABLE as last emitted
};

inline PipeCtx& ctx(Device& d) { return *d.accel->pipe; }
inline uint64_t gpu_va(const Device& d, uint64_t base, const P::Mem& m) { return base + d.scanout_vram + m.vram; }
inline uint64_t align_up(uint64_t v, uint64_t a) { return (v + a - 1) & ~(a - 1); }

// pipe.cc
// Pipe-owned TIC/TSC pair for (stage, unit); rewritten only when its contents change. May wait.
bool tex_entry(Device& d, uint32_t stage, uint32_t unit, const P::TexBinding& tb, uint32_t& idx, bool& written);
// CB_POS/CB_DATA upload on subchannel subc into the buffer at va
void cb_data(Device& d, uint32_t subc, uint64_t va, uint32_t size, uint32_t off, const uint32_t* w, uint32_t n);
// Address and bound size of IR constant buffer b of stage s; user constants are uploaded first. May fail.
bool cb_source(Device& d, uint32_t s, uint32_t b, const P::CBuf& cb, uint64_t& va, uint32_t& size);
void serialize_if_busy(Device& d);
bool overlaps(const P::Mem& a, const P::Mem& b);
void pipe_cs_invocations(Device& d, uint64_t n);

// compute.cc
bool pipe_dispatch(FbDev* self, P::State& st, const P::Dispatch& dp);

} // namespace fb::nvf
