// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "convert.h"

namespace gpu::video {
bool Conversion::build(shader::Module& m) const {
    return to_rgb ? nv12::build(m, format) : rgb::build(m, format);
}

bool Conversion::from_rgb(FrameInfo& h, Format f, uint32_t w, uint32_t height, uint32_t pitch,
                          uint32_t matrix, bool full) {
    yuv = {};
    if (!rgb::setup(yuv, h, f, w, height, pitch, matrix, full)) return false;
    format = f;
    to_rgb = false;
    input = (height - 1) * pitch + w * 4;
    output = h.plane_offset(h.planes(), yuv.pitch, height);
    const unsigned span = threads * rgb::columns(f);
    groups_x = (w + span - 1) / span;
    groups_y = height / rgb::rows(f);
    return true;
}

bool Conversion::present(const FrameInfo& h, uint32_t stride, uint32_t w, uint32_t height, uint32_t pitch) {
    format = h.native();
    to_rgb = true;
    rgb_out = {};
    if (unsigned(format) >= formats || !h.valid_extent() || uint64_t{stride} * h.height > UINT32_MAX / 3 ||
        !nv12::setup(rgb_out, w, height, pitch, h.visible_width, h.visible_height,
                     stride, stride * h.height, h.matrix, h.full_range, format)) return false;
    const uint64_t bytes = uint64_t{height - 1} * pitch + w * 4;
    if (bytes > UINT32_MAX) return false;
    input = h.plane_offset(h.planes(), stride, h.height);
    output = static_cast<uint32_t>(bytes);
    groups_x = (w + threads - 1) / threads;
    groups_y = height;
    return true;
}
} // namespace gpu::video
