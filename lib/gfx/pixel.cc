// Effects of single pixels in memory, by the spans that come from glsl/
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "matrix.h"
#include "pixel_gen.h"

namespace gfx {

bool apply(const Surface& s, const Matrix& m) {
    if (s.w <= 0 || s.h <= 0 || !s.pixels || s.format == Format::A8 || s.pitch < static_cast<size_t>(s.w) * pixel_bytes(s.format)) return false;
    if (s.format == Format::RgbaF && s.pitch % sizeof(float) != 0) return false;
    pixel::MatrixNumbers n;
    for (size_t i = 0; i < 20; ++i) n.matrix[i % 5][i / 5] = m.m[i];
    for (int y = 0; y < s.h; ++y) {
        uint8_t* at = static_cast<uint8_t*>(s.pixels) + static_cast<size_t>(y) * s.pitch;
        if (s.format == Format::Rgba8) pixel::matrix(at, at, s.w, n);
        else pixel::matrix(reinterpret_cast<float*>(at), reinterpret_cast<float*>(at), s.w, n);
    }
    return true;
}

} // namespace gfx
