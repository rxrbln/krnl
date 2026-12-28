// Intel Xe: the 3D and compute state of each generation behind the functions of render.h
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/intel-common/render.h"

namespace fb::xe {

// One per build of render_state.cc, render_depth.cc and render_compute.cc (g120: DG1, g125: Meteor Lake, g200: Xe2)
struct StateGen {
    bool (*draw)(Device& d, Batch& b, const DrawSetup& s, bool next, const UrbRows& rows);
    void (*finish)(Device& d, Batch& b);
    bool (*scratch_grow)(Device& d, ScratchStage stage, uint32_t need);
    bool (*store)(Device& d, Batch& b, uint64_t va, uint64_t pitch, const void* data, uint32_t row, uint32_t rows, bool first);
    void (*timestamp)(Device& d, Batch& b, uint64_t addr);
    bool (*compute)(Device& d, Batch& b, const ComputeSetup& s);
    uint64_t (*hiz_size)(const Device& d, const gpu::pipe::Texture& t);
    bool (*hiz_place)(const Device& d, const gpu::pipe::Texture& t, uint32_t level, HizSurf& out);
    bool (*hiz)(Device& d, Batch& b, const HwSurf& depth, HizOp op, const HwSurf* stencil, uint8_t value, bool first);
};

// Gfx12.5 thread counts and URB size, which the GuC hwconfig table tells; one row per range of GMD_ID versions
struct Gfx125Limits {
    uint16_t ip_first, ip_last;
    uint32_t vs, gs, hs, ds;         // threads
    uint32_t ps_per_psd, cs_per_dss; // threads
    uint32_t urb_kb, push_kb;
};
const Gfx125Limits& gfx125_limits(const Device& d);

namespace g120 {
extern const StateGen kState;
}
namespace g125 {
extern const StateGen kState;
}
namespace g200 {
extern const StateGen kState;
}

} // namespace fb::xe
