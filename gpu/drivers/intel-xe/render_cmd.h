// Intel Xe (DG1): commands and indirect state that draws and dispatches share
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/intel-common/render_state.h"
#include "xe_genxml.h"

namespace fb::xe {

// MOCS index 5 (WB, L3) << 1: DG1 table (i915 intel_mocs.c dg1_mocs_table, Mesa isl_mocs)
inline constexpr uint32_t kMocs = 10;

// render_state.cc
void pipe_control(Batch& b, const gx::PIPE_CONTROL& pc, uint32_t scratch); // scratch: offset a post-sync operation writes to
void end_of_pipe(Batch& b, uint32_t scratch, bool depth);
void base_addresses(Batch& b, uint32_t scratch); // flushes, points the state bases at the batch and invalidates the read caches
void lri(Batch& b, uint32_t reg, uint32_t v);
void copy_dword(Batch& b, uint32_t to, uint64_t from); // by the command streamer, to the state at offset to
void fill_rss(uint32_t* p, const HwSurf& h, bool rt);
void fill_raw(uint32_t* p, uint64_t addr, uint32_t bytes);
void fill_sampler(uint32_t* p, const P::Sampler& s, const HwSurf& t, uint32_t border_off);
uint32_t border_color(Batch& b, const P::Sampler& s, const HwSurf& t);
uint32_t scratch_code(uint32_t bytes);
gx::T3DSTATE_SAMPLE_PATTERN sample_pattern();

// render_depth.cc
void depth_workarounds(Device& d, Batch& b, bool d16, uint32_t scratch); // before the buffers change to or from D16
void depth_buffers(Batch& b, const HwSurf* depth, const HwSurf* stencil, uint32_t scratch);

// For stage_surfaces()
struct Hw {
    static constexpr uint32_t kSurf = 64, kAddr = 32;
    static constexpr auto surf = fill_rss;
    static constexpr auto raw = fill_raw;
    static constexpr auto sampler = fill_sampler;
    static constexpr auto border = border_color;
};

} // namespace fb::xe
