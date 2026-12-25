// Rasterisation rules shared by the software pipe and the CPU geometry fallback: snapping, culling, polygon offset
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/pipe.h"
#include "core/shader/fmath.h"

namespace gpu::geom_rules {

// The subpixel grid of the software rasteriser: facing, culling and the depth slope come from the snapped triangle
constexpr int32_t kSubBits = 8, kSub = 1 << kSubBits;
constexpr float kSnapMax = 131072.0f; // window coordinates beyond the guard band, products of two below 2^53

inline int32_t snap(float w) { return fmath::iround(fmath::clamp(w, -kSnapMax, kSnapMax) * kSub); }
// On a card's grid of 2^-bits pixel (1 - 7) in steps of 1/256: rounded once from the float, not through 1/256
inline int32_t snap(float w, uint32_t bits) {
    return fmath::iround(fmath::clamp(w, -kSnapMax, kSnapMax) * static_cast<float>(1 << bits)) * (1 << (kSubBits - static_cast<int32_t>(bits)));
}
// The same grid, truncated toward -inf
inline int32_t snap_floor(float w, uint32_t bits) {
    return static_cast<int32_t>(fmath::floor(fmath::clamp(w, -kSnapMax, kSnapMax) * static_cast<float>(1 << bits))) * (1 << (kSubBits - static_cast<int32_t>(bits)));
}

// Twice the signed area of the fan of n snapped vertices (y down: negative is counter-clockwise), bi the first vertex
// of its triangle (0, bi, bi + 1) of the largest area
inline int64_t fan_area(const int32_t* X, const int32_t* Y, uint32_t n, uint32_t& bi) {
    int64_t area = 0, best = 0;
    bi = 1;
    for (uint32_t i = 1; i + 1 < n; ++i) {
        const int64_t a = int64_t{X[i] - X[0]} * (Y[i + 1] - Y[0]) - int64_t{X[i + 1] - X[0]} * (Y[i] - Y[0]);
        area += a;
        if ((a < 0 ? -a : a) > best) best = a < 0 ? -a : a, bi = i;
    }
    return area;
}

// o = m factor + r units of a triangle of nonzero snapped area, m = max(|dz/dx|, |dz/dy|) in double from the snapped
// positions; r is the window depth of one unit, 0 for float depth with zmax the largest depth magnitude of the primitive
inline float offset(const int32_t* X, const int32_t* Y, const float* z, float r, float zmax, const pipe::Raster& rs) {
    const double ax = X[1] - X[0], ay = Y[1] - Y[0], bx = X[2] - X[0], by = Y[2] - Y[0];
    const double area = ax * by - bx * ay;
    double m = 0.0;
    if (area != 0.0) {
        const double z1 = double(z[1]) - double(z[0]), z2 = double(z[2]) - double(z[0]);
        const double dzdx = (z1 * by - z2 * ay) * kSub / area, dzdy = (z2 * ax - z1 * bx) * kSub / area;
        const double mx = dzdx < 0.0 ? -dzdx : dzdx, my = dzdy < 0.0 ? -dzdy : dzdy;
        m = mx > my ? mx : my;
    }
    if (!r) { // float depth: 2^(e - 23) for the largest depth exponent of the primitive
        const int32_t e = static_cast<int32_t>((fmath::bits(zmax) >> 23) & 0xff) - 23;
        r = fmath::from_bits(static_cast<uint32_t>(e > 1 ? e : 1) << 23);
    }
    float o = static_cast<float>(m * rs.offset_factor + double(r) * rs.offset_units);
    const float c = rs.offset_clamp;
    if (c > 0.0f) o = fmath::min(o, c);
    else if (c < 0.0f) o = fmath::max(o, c);
    return fmath::isnan(o) ? 0.0f : o;
}

// Aliased lines (GL 2.1 section 3.4.1): the pixels along the major axis from window coordinate a to b whose centres
// the software rasteriser lights, between the snapped ends with a centre on a in and one on b out (diamond exit), with
// back both ends a subpixel back (Raster::line_back); the stipple counter advances once per pixel (GL 2.1 3.4.2)
struct LineSpan {
    int32_t first, step; // pixel of the first fragment, +1 or -1
    uint32_t count;
};
inline LineSpan line_span(float a, float b, bool back = false) {
    const int32_t step = b > a ? 1 : -1, up = back ? -step : step < 0 ? 1 : 0, A = snap(a) + up, B = snap(b) + up;
    const int32_t lo = step > 0 ? A : B, hi = step > 0 ? B : A; // centres in [lo, hi)
    const int32_t k0 = -((kSub / 2 - lo) >> kSubBits), k1 = (hi - 1 - kSub / 2) >> kSubBits;
    if (k1 < k0) return {k0, step, 0u};
    return {step > 0 ? k0 : k1, step, static_cast<uint32_t>(k1 - k0 + 1)};
}

// Where a stipple dash cut at the major axis border k (between the pixel centres k - 1/2 and k + 1/2) of a line from
// (a0, a1) to (b0, b1), major and minor, ends: at k + j / sub, |j| < sub / 2, where the minor coordinate is nearest the
// rasterizer's grid of sub per pixel (ties to the smaller |j|), so that snapping keeps the end on the line; sub 0: k
inline float grid_cut(float k, float a0, float b0, float a1, float b1, uint32_t sub) {
    if (sub < 2u || a0 == b0) return k;
    const float s = (b1 - a1) / (b0 - a0), fs = static_cast<float>(sub);
    float best = k, err = 1.0f;
    for (int32_t i = 0; i < static_cast<int32_t>(sub) - 1; ++i) {
        const int32_t m = i & 1 ? -((i + 1) >> 1) : i >> 1; // 0, -1, 1, -2, 2, ...
        const float x = k + static_cast<float>(m) / fs, y = fmath::clamp(a1 + (x - a0) * s, -kSnapMax, kSnapMax) * fs;
        const float e = fmath::fabs(y - static_cast<float>(fmath::iround(y)));
        if (e < err) err = e, best = x;
    }
    return best;
}

// Clipping (GL 4.6 section 13.7): the parameter where the edge from a (distance da) to b (db) crosses the plane,
// from the end inside; values there, those without perspective at the window space parameter
inline float clip_t(float da, float db) { return da / (da - db); }
inline float lerp(float a, float b, float t) { return a + (b - a) * t; }
inline float window_t(float t, float wa, float wb) {
    const float wd = (1.0f - t) * wa + t * wb;
    return wd != 0.0f ? t * wb / wd : t;
}
// Window coordinate of clip coordinate c with iw = 1 / w, viewport scale s and centre o
inline float window(float c, float iw, float s, float o) { return o + c * iw * s; }

// Window depth after the offset is clamped to [lo, hi]: [0, 1], or the depth range with depth clamping
struct Range {
    float lo, hi;
};
inline Range depth_range(float znear, float zfar, bool depth_clamp) {
    const float zn = fmath::clamp(znear, 0.0f, 1.0f), zf = fmath::clamp(zfar, 0.0f, 1.0f);
    return depth_clamp ? Range{fmath::min(zn, zf), fmath::max(zn, zf)} : Range{0.0f, 1.0f};
}

} // namespace gpu::geom_rules
