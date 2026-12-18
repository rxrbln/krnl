// Host-addressed linear 32-bit surfaces and staged triangle bounds
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/fmath.h"
#include "core/util/sw_pipe.h"

namespace fb::raster32 {

inline bool valid_surface(const gpu::pipe::Surface& s) {
    const uint64_t row = 4ull * s.width;
    return s.width && s.height && s.width <= 16384 && s.height <= 16384 && s.pitch >= row &&
           s.mem.vram && s.mem.vram <= UINTPTR_MAX && s.mem.size <= UINTPTR_MAX - s.mem.vram &&
           (s.height - 1ull) * s.pitch + row <= s.mem.size && s.layers == 1 && !s.tiling && !s.driver_zs;
}

inline uint8_t* at(const gpu::pipe::Surface& s, uint32_t x, uint32_t y) {
    return reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(s.mem.vram + uint64_t{y} * s.pitch + 4u * x));
}

// Restrict staging to a conservative screen-space bounding box. Moving the
// origin by whole pixels preserves the sample locations and edge equations.
inline bool bounds(const gpu::sw::RasterBatch& batch, gpu::pipe::Rect& box) {
    if (batch.vertices.empty()) return false;
    namespace fm = gpu::fmath;
    const auto& r = batch.clip;
    float x0 = r.x + r.w, y0 = r.y + r.h, x1 = r.x, y1 = r.y;
    for (const auto& v : batch.vertices) {
        x0 = fm::min(x0, v.x), y0 = fm::min(y0, v.y);
        x1 = fm::max(x1, v.x), y1 = fm::max(y1, v.y);
    }
    x0 = fm::max(r.x, fm::floor(x0)), y0 = fm::max(r.y, fm::floor(y0));
    x1 = fm::min(r.x + r.w, fm::ceil(x1)), y1 = fm::min(r.y + r.h, fm::ceil(y1));
    if (!(x0 < x1 && y0 < y1)) return false;
    box = {uint32_t(x0), uint32_t(y0), uint32_t(x1 - x0), uint32_t(y1 - y0)};
    return true;
}

inline bool bounds(gpu::sw::RasterBatch& batch, gpu::pipe::Rect& box, float limit) {
    if (!bounds(batch, box)) return false;
    for (auto& v : batch.vertices) {
        v.x -= box.x;
        v.y -= box.y;
        if (!(v.x >= -limit && v.x < limit && v.y >= -limit && v.y < limit) ||
            !(v.inv_w > 0) || !gpu::fmath::isfinite(v.inv_w)) return false;
    }
    return true;
}

} // namespace fb::raster32
