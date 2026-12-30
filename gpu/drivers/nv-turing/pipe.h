// NVIDIA Turing / Ampere / Ada programmable pipeline: state shared by programs (prog.cc), draws (pipe.cc) & compute
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "tur.h"
#include "qmd.h"
#include "drivers/nv-turing/cg/tur_cg.h"
#include "drivers/nv-common/gf100_3d.h"
#include "drivers/nv-common/pipe_query.h"
#include "drivers/nv-common/seg_ring.h"

#include "core/pipe.h"
#include "core/util/range_heap.h"
#include "core/vec.h"

namespace fb::tur {

namespace P = gpu::pipe;
using nv::HwQuery;
using nv::QSlot;
using nv::gf100::hi;
using nv::gf100::ImgSlot;
using nv::gf100::lo;
using nv::gf100::kCounters;

inline constexpr uint32_t k3d = kSubc3d, kCp = kSubcCompute, kI2m = kSubcI2m, k2d = kSubc2d;
static_assert(k3d == nv::gf100::k3d && k2d == nv::gf100::k2d);
inline constexpr uint32_t kTexEntries = 2048;
inline constexpr uint64_t kCodeSize = 2048 * 1024, kCodeMax = 8u << 20, kCodePad = 0x800;
inline constexpr uint32_t kTlsThreadMin = 2048;
inline constexpr uint32_t kStageCs = 2, kCbStages = P::kGfxStages + 1;
inline constexpr uint32_t kAuxBytes = 0x400, kCbMax = 65536, kCbUser = 15;
inline constexpr uint32_t kCpCbUser = 7; // QMD constant buffers 1..7 (c[0] = aux)
inline constexpr uint32_t kQmdBytes = kQmdWords * 4;
inline constexpr uint32_t kI2mMax = 4096;
static_assert(kTurAuxBytes <= kAuxBytes);

struct GrRing : Ring {
    nv::VramHeap& cpu_heap;
    const Mmio& mmio;
    nv::Sys& sys;
    GrRing(Device& d, Chan& c) : Ring(d, c), cpu_heap(d.cpu_heap), mmio(d.mmio), sys(d.sys) {}
    Mem alloc(nv::VramHeap& h, uint64_t size, uint64_t align) { return dev.alloc(h, size, align); }
};

inline uint32_t next_seq(Ring& r) { return r.chan.seq + 1; }
inline void wait_seq(Ring& r, uint32_t seq) {
    if (seq && !fence_done(r, seq)) (void)fence_wait(r, seq);
}

struct Program {
    uint32_t stage = 0;
    uint64_t at = 0, bytes = 0;
    uint32_t off = 0;
    uint8_t gprs = 0;
    uint32_t local_bytes = 0;
    uint32_t cbuf_mask = 0;
    uint32_t tex_mask = 0;
    uint32_t input_mask = 0;
    uint8_t clip_mask = 0;
    uint32_t out_words[8] = {};
    bool writes_depth = false, kills = false, early_z = false;
    bool dual_source = false;
    uint32_t shared_bytes = 0;
    uint32_t sbuf_mask = 0;
    bool barriers = false;
    bool stores = false;
    uint32_t img_units = 0;
    bool img_shell = false, img_failed = false;
    nvf::Sm20Image img_key[32];
    Program* img_variants = nullptr;
    Program* img_next = nullptr;
};

inline Program* prog(P::Shader* s) { return reinterpret_cast<Program*>(s); }
inline P::Shader* handle(Program* p) { return reinterpret_cast<P::Shader*>(p); }

struct PipeCtx {
    struct Slot {
        uint64_t va = 0;
        uint32_t size = 0;
    };
    explicit PipeCtx(Device& d, Chan& gr_chan, Chan& ce_chan) : gr(d, gr_chan), ce(d, ce_chan) {}
    GrRing gr;
    Ring ce;
    Mem code, txc, runout, tls, vab, aux, ucb;
    gpu::RangeHeap code_heap;
    uint32_t tls_thread = kTlsThreadMin;
    nv::SegRing<Ring> staging;
    nv::SegRing<Ring> launch;
    bool code_dirty = true;
    uint32_t aux_shadow[P::kGfxStages][kAuxBytes / 4]{};
    uint32_t aux_shadow_n[P::kGfxStages]{};
    const Program* last_prog[P::kGfxStages]{};
    gpu::Vec<uint32_t> cb_shadow[P::kGfxStages][P::kMaxCbufs];
    Slot slot[P::kGfxStages][16];
    nv::TexCache tex[kCbStages][P::kMaxUnits];
    uint32_t tex_seq[kTexEntries]{};
    uint16_t tex_owner[kTexEntries]{};
    uint32_t tex_next = 0;
    gpu::Vec<P::Mem> rt_written;
    P::State last;
    bool valid = false;
    bool mem_dirty = true;
    bool tex_dirty = true;
    bool gr_busy = false;
    uint32_t index_bias = 0, restart = ~0u, restart_index = 0;
    Program* null_fs = nullptr;
    Program *blit_vs = nullptr, *resolve_fs[3] = {};
    gpu::Vec<Mem> qpages;
    gpu::Vec<uint64_t> qfree;
    gpu::Vec<QSlot> qorphans;
    uint32_t qseq = 0;
    HwQuery* prims[kCounters]{};
    HwQuery* cs_inv = nullptr;
    bool samplecnt = false;
    struct SoPos {
        uint64_t va = 0, size = 0;
        QSlot q{};
    };
    gpu::Vec<SoPos> so_pos;
};

inline PipeCtx& ctx(Device& d) { return *d.pipe; }

// prog.cc
Program* program_create(Device& d, const gpu::shader::Module& ir);
Program* program_variant(Device& d, Program& shell, const gpu::shader::Module& ir, const nvf::Sm20Image* key);
void program_destroy(Device& d, Program* p);
bool tls_reserve(Device& d, uint32_t bytes);
bool i2m_write(Device& d, uint64_t va, const void* src, uint32_t bytes);

// pipe.cc
bool pipe_init(Device& d);
void pipe_forget(Device& d, const Program* p);
void serialize_if_busy(Device& d);
bool tex_entry(Device& d, uint32_t stage, uint32_t unit, const P::TexBinding& tb, uint32_t& handle, bool& written);
void emit_cp_setup(Device& d, Pb& pb);
inline constexpr uint32_t kCpSetupWords = 64 + 74;

// compute.cc
uint32_t spa_version(uint8_t sm);
bool pipe_dispatch(FbDev* self, P::State& st, const P::Dispatch& dp);
void pipe_cs_invocations(Device& d, uint64_t n);
const Program* image_program(Device& d, const Program* p, const gpu::shader::Module& ir, const P::Image* bound,
                             uint32_t units, ImgSlot* img, uint32_t& nimg);
bool storage_aux(Device& d, const Program& p, const P::Mem* sbuf, uint32_t nsbuf, const ImgSlot* img, uint32_t nimg,
                 uint32_t* aux);
uint32_t storage_aux_words(uint32_t nimg);

} // namespace fb::tur
