// Colour matrix in memory
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "matrix.h"

#include <algorithm>

namespace gfx {

namespace {

// `one` is the value of 1 in the samples
template <class T> void row(T* p, int w, const float* m, float one) {
    for (int x = 0; x < w; ++x, p += 4) {
        const float a = static_cast<float>(p[3]) / one;
        const float k = a > 0.0f ? 1.0f / (a * one) : 0.0f;
        const float r = static_cast<float>(p[0]) * k, g = static_cast<float>(p[1]) * k, b = static_cast<float>(p[2]) * k;
        const auto out = [&](const float* c) { return std::clamp(c[0] * r + c[1] * g + c[2] * b + c[3] * a + c[4], 0.0f, 1.0f); };
        const float na = out(m + 15) * one, half = one > 1.0f ? 0.5f : 0.0f;
        p[0] = static_cast<T>(out(m) * na + half);
        p[1] = static_cast<T>(out(m + 5) * na + half);
        p[2] = static_cast<T>(out(m + 10) * na + half);
        p[3] = static_cast<T>(na + half);
    }
}

} // namespace

bool apply(const Surface& s, const Matrix& m) {
    if (s.w <= 0 || s.h <= 0 || !s.pixels || s.format == Format::A8 || s.pitch < static_cast<size_t>(s.w) * pixel_bytes(s.format)) return false;
    if (s.format == Format::RgbaF && s.pitch % sizeof(float) != 0) return false;
    for (int y = 0; y < s.h; ++y) {
        uint8_t* at = static_cast<uint8_t*>(s.pixels) + static_cast<size_t>(y) * s.pitch;
        if (s.format == Format::Rgba8) row(at, s.w, m.m, 255.0f);
        else row(reinterpret_cast<float*>(at), s.w, m.m, 1.0f);
    }
    return true;
}

} // namespace gfx
