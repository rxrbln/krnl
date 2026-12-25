// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Direct YUV to XRGB8888 presentation using the shared compute IR.
#pragma once

#include "core/shader/ir.h"
#include "video/frame.h"

namespace gpu::video::nv12 {
constexpr unsigned threads = 64;

// Four vec4 constants. Source dimensions are the visible extent, while
// chroma starts after all the coded luma rows, including any bottom crop.
struct Params {
    uint32_t width, pitch, stride, uv;
    uint32_t left, top, w, h;
    uint32_t dx, dy, gain, bias;
    int32_t rv, gu, gv, bu;
};
static_assert(sizeof(Params) == 64);

bool setup(Params& p, uint32_t width, uint32_t height, uint32_t pitch,
           uint32_t sw, uint32_t sh, uint32_t stride, uint32_t uv, uint32_t matrix, bool full,
           Format format = Format::NV12);

// Backends with tiled decode surfaces specialize the byte address at shader
// creation. The sampling, matrix and output logic stay common.
struct Builder {
    shader::Module& m;
    unsigned reg = 0, component = 0;

    shader::Src imm(uint32_t value);
    shader::Src op(shader::Op code, shader::Src a, shader::Src b);

    using Address = shader::Src (*)(Builder&, shader::Src x, shader::Src y, shader::Src stride);
    bool build(Format format, Address address);
};

bool build(shader::Module& m, Format format = Format::NV12);
} // namespace gpu::video::nv12
