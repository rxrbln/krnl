// Effects of single pixels in memory, by the spans that come from glsl/
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pixel_numbers.h"

namespace gfx {

namespace {

template <class T> void blend_pixels(T* out, const T* top, const T* below, int n, Blend mode) {
    using Span = void (*)(T*, const T*, const T*, int);
#define GFX_SPAN(name) [](T* o, const T* t, const T* b, int count) { pixel::name(o, t, b, count, {}); },
    static constexpr Span kSpans[] = {GFX_BLENDS(GFX_SPAN)};
#undef GFX_SPAN
    static_assert(sizeof(kSpans) / sizeof(kSpans[0]) == kBlends);
    kSpans[static_cast<size_t>(mode)](out, top, below, n);
}

} // namespace

void blend(uint8_t* out, const uint8_t* top, const uint8_t* below, int n, Blend mode) { blend_pixels(out, top, below, n, mode); }
void blend(float* out, const float* top, const float* below, int n, Blend mode) { blend_pixels(out, top, below, n, mode); }

void composite(uint8_t* out, const uint8_t* top, const uint8_t* below, int n, const Composite& c) { pixel::composite(out, top, below, n, numbers_of(c)); }

BlendSource blend_source(Blend mode) {
#define GFX_NAME(name) #name,
    static constexpr const char* kNames[] = {GFX_BLENDS(GFX_NAME)};
#undef GFX_NAME
    return {kNames[static_cast<size_t>(mode)], pixel::blend_glsl};
}

bool apply(const Surface& s, const Matrix& m) {
    if (s.w <= 0 || s.h <= 0 || !s.pixels || s.format == Format::A8 || s.pitch < static_cast<size_t>(s.w) * pixel_bytes(s.format)) return false;
    if (s.format == Format::RgbaF && s.pitch % sizeof(float) != 0) return false;
    const pixel::MatrixNumbers n = numbers_of(m);
    for (int y = 0; y < s.h; ++y) {
        uint8_t* at = static_cast<uint8_t*>(s.pixels) + static_cast<size_t>(y) * s.pitch;
        if (s.format == Format::Rgba8) pixel::matrix(at, at, s.w, n);
        else pixel::matrix(reinterpret_cast<float*>(at), reinterpret_cast<float*>(at), s.w, n);
    }
    return true;
}

} // namespace gfx
