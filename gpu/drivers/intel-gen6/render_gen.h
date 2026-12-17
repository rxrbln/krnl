// Intel Gen6 to Gen7.5: what the 3D pipeline state of each generation provides
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/intel-common/render.h"

namespace fb::gen6 {

// One per render_state*.cc, whose packets only fit their generation. The functions of render.h call the device's.
struct StateGen {
    bool (*draw)(Device& d, Batch& b, const DrawSetup& s, bool next, const UrbRows& rows);
    void (*end_of_pipe)(Batch& b); // the command streamer waits until everything before is in memory
    void (*timestamp)(Batch& b, uint64_t addr);
    void (*threads)(const Device& d, uint32_t n[3]); // of the stages in the order of Render::scratch
};
extern const StateGen kState60, kState75;

// emit_compute() of the generations
bool compute60(Device& d, Batch& b, const ComputeSetup& s);
bool compute75(Device& d, Batch& b, const ComputeSetup& s);

bool emit_hiz75(Device& d, Batch& b, const HwSurf& depth, HizOp op, const HwSurf* stencil, uint8_t value);

inline uint32_t subslices(const Device& d) { return 1u << (d.chip->gt - 1); } // of Haswell

} // namespace fb::gen6
