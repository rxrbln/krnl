// Intel Xe: choice of the 3D and compute state by the graphics IP version
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "render_gen.h"

namespace fb::xe {

namespace {

const StateGen& gen(const Device& d) {
    return d.gfx >= 2000 ? g200::kState : d.gfx >= 1250 ? g125::kState : g120::kState;
}

// UNVERIFIED: Mesa XEHP_PLACEHOLDER_THREADS_AND_URB (intel_device_info.c), GS Wa_18040209780, URB chosen low
constexpr Gfx125Limits kGfx125Limits[] = {
    {1270, 1274, 546, 312, 336, 546, 64, 112, 256, 32}, // Meteor Lake, Arrow Lake
    {2000, 2099, 546, 336, 336, 546, 64, 112, 256, 32}, // Battlemage (Xe2_HPG)
};

constexpr bool hs_threads_ok() {
    for (const Gfx125Limits& l : kGfx125Limits)
        if (l.hs / 2 <= gpu::shader::kMaxPatchVertices) return false;
    return true;
}
static_assert(hs_threads_ok()); // Wa_1604578095

} // namespace

const Gfx125Limits& gfx125_limits(const Device& d) {
    for (const Gfx125Limits& l : kGfx125Limits)
        if (d.gfx >= l.ip_first && d.gfx <= l.ip_last) return l;
    return kGfx125Limits[0];
}

bool emit_draw(Device& d, Batch& b, const DrawSetup& s, bool next, const UrbRows& rows) { return gen(d).draw(d, b, s, next, rows); }

void emit_finish(Device& d, Batch& b) { gen(d).finish(d, b); }

bool scratch_grow(Device& d, ScratchStage k, uint32_t need) { return gen(d).scratch_grow(d, k, need); }

bool scratch_ready(Device& d, const DrawSetup& s) {
    return scratch_grow(d, kScratchVs, s.vs->prog.scratch) && scratch_grow(d, kScratchFs, s.fs->prog.scratch) &&
           (!s.gs || scratch_grow(d, kScratchGs, s.gs->prog.scratch)) &&
           (!s.tes || (scratch_grow(d, kScratchHs, s.tcs->prog.scratch) && scratch_grow(d, kScratchDs, s.tes->prog.scratch)));
}

bool emit_store(Device& d, Batch& b, uint64_t va, uint64_t pitch, const void* data, uint32_t row, uint32_t rows, bool first) {
    return gen(d).store(d, b, va, pitch, data, row, rows, first);
}

void timestamp(Device& d, Batch& b, uint64_t addr) { gen(d).timestamp(d, b, addr); }

bool emit_compute(Device& d, Batch& b, const ComputeSetup& s) { return gen(d).compute(d, b, s); }

uint64_t hiz_size(const Device& d, const gpu::pipe::Texture& t) { return gen(d).hiz_size(d, t); }

bool hiz_place(const Device& d, const gpu::pipe::Texture& t, uint32_t level, HizSurf& out) { return gen(d).hiz_place(d, t, level, out); }

bool emit_hiz(Device& d, Batch& b, const HwSurf& depth, HizOp op, const HwSurf* stencil, uint8_t value, bool first) {
    return gen(d).hiz(d, b, depth, op, stencil, value, first);
}

} // namespace fb::xe
