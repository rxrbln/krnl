// VideoCore IV draw state: the packets of the binning list and the stencil setup of the fragment shader
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/pipe.h"
#include "drivers/bcm-vc4/cl.h"

namespace fb::vc4 {

struct Window {
    uint32_t x0 = 0, y0 = 0, x1 = 0, y1 = 0; // [x0, x1)
    bool empty() const { return x0 >= x1 || y0 >= y1; }
};
// Viewport and scissor inside targets of w x h
Window clip_of(const gpu::pipe::State& st, uint32_t w, uint32_t h);

// Clip z to window z: scale and offset (out)
float viewport_z(const gpu::pipe::State& st, float& offset);

// Setup words of the stencil test (reference guide page 47): one per face, or one for both, and the write masks where
// the words cannot encode them
struct StencilWords {
    uint32_t word[3] = {}, faces = 0;
    bool masks = false;
};
StencilWords stencil_words(const gpu::pipe::DepthStencil& ds);
bool same_face(const gpu::pipe::Stencil& a, const gpu::pipe::Stencil& b);

// polygons: culling and offset apply; fs_z: the shader discards or writes depth; varyings: those with flat shading
void state_packets(cl::List& l, const gpu::pipe::State& st, const Window& clip, bool zs, bool polygons, bool fs_z, uint32_t flat);

} // namespace fb::vc4
