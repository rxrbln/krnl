// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "video/nv12.h"
#include "video/rgb.h"

namespace gpu::video {
// Both compute shaders bind the destination at 0, source at 1 and one
// constant buffer. Backends supply addresses and cache the compiled IR.
struct Conversion {
    static constexpr unsigned threads = rgb::threads;
    static_assert(threads == nv12::threads && sizeof(rgb::Params) == sizeof(nv12::Params));
    static constexpr unsigned formats = static_cast<unsigned>(Format::YUV440) + 1;
    Format format;
    bool to_rgb;
    uint32_t input, output, groups_x, groups_y;
    union {
        rgb::Params yuv;
        nv12::Params rgb_out;
    };

    unsigned key() const { return unsigned(format) + (to_rgb ? formats : 0); }
    bool build(shader::Module& m) const;

    bool from_rgb(FrameInfo& h, Format f, uint32_t w, uint32_t height, uint32_t pitch,
                  uint32_t matrix, bool full);

    bool present(const FrameInfo& h, uint32_t stride, uint32_t w, uint32_t height, uint32_t pitch);
};
} // namespace gpu::video
