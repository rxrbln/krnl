// Intel Xe (DG1, Meteor Lake, Xe2): commands and indirect state that draws and dispatches share
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/intel-common/render_state.h"
#include "render_gen.h"

// render_state.cc, render_depth.cc and render_compute.cc are built once per generation; *125.cc and *200.cc set XE_VERX10
#ifndef XE_VERX10
#define XE_VERX10 120
#endif
#if XE_VERX10 == 125
#include "xe_genxml125.h"
#define XE_GEN g125
namespace fb::xe::g125 {
namespace gx = gx125;
}
#elif XE_VERX10 >= 200
#include "xe_genxml200.h"
#define XE_GEN g200
namespace fb::xe::g200 {
namespace gx = gx200;
// Gfx20+ replaces 3DSTATE_DRAWING_RECTANGLE with the FAST form of the same fields (Mesa: _3DSTATE_DRAWING_RECTANGLE)
using T3DSTATE_DRAWING_RECTANGLE = gx200::T3DSTATE_DRAWING_RECTANGLE_FAST;
}
#else
#include "xe_genxml.h"
#define XE_GEN g120
#endif

namespace fb::xe::XE_GEN {

#if XE_VERX10 >= 125
// MOCS index 1 (L3 and L4 write-back) << 1: Meteor Lake (mtl_mocs_table in xe_tables.h, Mesa isl.c isl_device_setup_mocs)
inline constexpr uint32_t kMocs = 2;
#else
// MOCS index 5 (WB, L3) << 1: DG1 table (i915 intel_mocs.c dg1_mocs_table, Mesa isl_mocs)
inline constexpr uint32_t kMocs = 10;
#endif

// render_state.cc
void pipe_control(Batch& b, const gx::PIPE_CONTROL& pc, uint32_t scratch); // scratch: offset a post-sync operation writes to
void end_of_pipe(Batch& b, uint32_t scratch, bool depth);
void base_addresses(Batch& b, uint32_t scratch); // flushes, points the state bases at the batch and invalidates the read caches
void lri(Batch& b, uint32_t reg, uint32_t v);
void store_counter(Batch& b, uint32_t kind, uint64_t addr); // without a stall, kind: CountKind but not kCountSamples
void copy_dword(Batch& b, uint32_t to, uint64_t from); // by the command streamer, to the state at offset to
void fill_rss(uint32_t* p, const HwSurf& h, bool rt);
void fill_raw(uint32_t* p, uint64_t addr, uint32_t bytes);
void fill_sampler(uint32_t* p, const P::Sampler& s, const HwSurf& t, uint32_t border_off);
uint32_t border_color(Batch& b, const P::Sampler& s, const HwSurf& t);
gx::T3DSTATE_SAMPLE_PATTERN sample_pattern();

// render_depth.cc
void depth_workarounds(Device& d, Batch& b, bool d16, uint32_t scratch); // before the buffers change to or from D16
void depth_buffers(Batch& b, const HwSurf* depth, const HwSurf* stencil, uint32_t scratch);

// render.h functions of this generation, in kState
bool emit_draw(Device& d, Batch& b, const DrawSetup& s, bool next, const UrbRows& rows);
void emit_finish(Device& d, Batch& b);
bool scratch_grow(Device& d, ScratchStage k, uint32_t need);
bool emit_store(Device& d, Batch& b, uint64_t va, uint64_t pitch, const void* data, uint32_t row, uint32_t rows, bool first);
void timestamp(Device& d, Batch& b, uint64_t addr);
bool emit_compute(Device& d, Batch& b, const ComputeSetup& s);
uint64_t hiz_size(const Device& d, const P::Texture& t);
bool hiz_place(const Device& d, const P::Texture& t, uint32_t level, HizSurf& out);
bool emit_hiz(Device& d, Batch& b, const HwSurf& depth, HizOp op, const HwSurf* stencil, uint8_t value, bool first);

// For stage_surfaces()
struct Hw {
    static constexpr uint32_t kSurf = 64, kAddr = 32;
    static constexpr auto surf = fill_rss;
    static constexpr auto raw = fill_raw, storage = fill_raw;
    static constexpr auto sampler = fill_sampler;
    static constexpr auto border = border_color;
};

} // namespace fb::xe::XE_GEN
