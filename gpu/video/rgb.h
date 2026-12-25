// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Linear XRGB8888 to native video surfaces. One thread owns whole output
// words, including every luma sample covered by its chroma footprint.
#pragma once
#include "video/frame.h"
#include "core/shader/ir.h"

namespace gpu::video::rgb {
constexpr unsigned threads = 64;
constexpr unsigned columns(Format f) { return f == Format::P010 || f == Format::YUYV ? 2 : 4; }
constexpr unsigned rows(Format f) {
    return f == Format::NV12 || f == Format::P010 || f == Format::YUV440 ? 2 : 1;
}

struct Params {
    uint32_t width, src_pitch, pitch, uv;
    int32_t yr, yg, yb, black;
    int32_t ur, ug, ub, center;
    int32_t vr, vg, vb, peak;
};
static_assert(sizeof(Params) == 64);

bool setup(Params& p, FrameInfo& h, Format format, uint32_t width, uint32_t height,
           uint32_t src_pitch, uint32_t matrix, bool full);

bool build(shader::Module& m, Format f);
} // namespace gpu::video::rgb
