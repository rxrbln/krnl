// The definitions of lib/gfx, calculated slowly in doubles and without the code of the library
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "gfx/blur.h"
#include "gfx/matrix.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace gfx_test {

inline std::vector<double> reference_kernel(double sigma) { // K(-r) .. K(r)
    if (sigma <= 0.05) return {1.0};
    if (sigma < 2.0) {
        const int r = static_cast<int>(std::ceil(3.0 * sigma));
        std::vector<double> k;
        double sum = 0.0;
        for (int i = -r; i <= r; ++i) k.push_back(std::exp(-i * i / (2.0 * sigma * sigma))), sum += k.back();
        for (double& v : k) v /= sum;
        return k;
    }
    // The widest box of whole samples with less than a third of the variance, and equal parts of the two beside it for the rest
    const double var = sigma * sigma / 3.0;
    int r = 0;
    while ((r + 1.0) * (r + 2.0) / 3.0 <= var) ++r;
    double squares = 0.0;
    for (int i = -r; i <= r; ++i) squares += static_cast<double>(i) * i;
    const double edge = (var * (2 * r + 1) - squares) / (2.0 * ((r + 1.0) * (r + 1.0) - var));
    std::vector<double> box(static_cast<size_t>(2 * r + 3), 1.0 / (2 * r + 1 + 2 * edge));
    box.front() *= edge, box.back() *= edge;
    std::vector<double> k = box;
    for (int pass = 1; pass < 3; ++pass) {
        std::vector<double> next(k.size() + box.size() - 1);
        for (size_t i = 0; i < k.size(); ++i) for (size_t j = 0; j < box.size(); ++j) next[i + j] += k[i] * box[j];
        k = next;
    }
    return k;
}

struct Plane {
    int w = 0, h = 0, n = 0;
    std::vector<double> v;
};

// The part `area` of the blurred picture, which may reach beyond it
inline Plane reference_blur(const Plane& src, const gfx::Area& area, const gfx::Blur& b) {
    const std::vector<double> kx = reference_kernel(static_cast<double>(b.sigma_x)), ky = reference_kernel(static_cast<double>(b.sigma_y));
    const bool repeat = b.edge == gfx::Edge::Repeat;
    const auto line = [&](const std::vector<double>& k, int at, int size, auto&& read) {
        const int r = static_cast<int>(k.size() / 2);
        double sum = 0.0;
        for (int i = -r; i <= r; ++i) {
            const int p = at + i;
            if (p >= 0 && p < size) sum += k[static_cast<size_t>(i + r)] * read(p);
            else if (repeat) sum += k[static_cast<size_t>(i + r)] * read(p < 0 ? 0 : size - 1);
        }
        return sum;
    };
    Plane mid{area.x1 - area.x0, src.h, src.n, {}}, out{area.x1 - area.x0, area.y1 - area.y0, src.n, {}};
    const auto at = [](const Plane& p, int x, int y, int c) { return p.v[(static_cast<size_t>(y) * static_cast<size_t>(p.w) + static_cast<size_t>(x)) * static_cast<size_t>(p.n) + static_cast<size_t>(c)]; };
    for (int y = 0; y < mid.h; ++y) for (int x = 0; x < mid.w; ++x) for (int c = 0; c < src.n; ++c)
        mid.v.push_back(line(kx, x + area.x0, src.w, [&](int p) { return at(src, p, y, c); }));
    for (int y = 0; y < out.h; ++y) for (int x = 0; x < out.w; ++x) for (int c = 0; c < src.n; ++c)
        out.v.push_back(line(ky, y + area.y0, src.h, [&](int p) { return at(mid, x, p, c); }));
    return out;
}

inline Plane reference_matrix(Plane p, const gfx::Matrix& m) {
    for (size_t i = 0; i < p.v.size(); i += 4) {
        const double a = p.v[i + 3] / 255.0, c[5] = {a > 0 ? p.v[i] / 255.0 / a : 0.0, a > 0 ? p.v[i + 1] / 255.0 / a : 0.0, a > 0 ? p.v[i + 2] / 255.0 / a : 0.0, a, 1.0};
        double o[4] = {};
        for (size_t r = 0; r < 4; ++r) {
            for (size_t k = 0; k < 5; ++k) o[r] += static_cast<double>(m.m[r * 5 + k]) * c[k];
            o[r] = std::clamp(o[r], 0.0, 1.0);
        }
        for (size_t r = 0; r < 4; ++r) p.v[i + r] = (r < 3 ? o[r] * o[3] : o[3]) * 255.0;
    }
    return p;
}

// Part of a picture, with nothing beyond it
inline Plane crop(const Plane& p, const gfx::Area& a) {
    Plane out{a.x1 - a.x0, a.y1 - a.y0, p.n, {}};
    for (int y = a.y0; y < a.y1; ++y) for (int x = a.x0; x < a.x1; ++x) for (int c = 0; c < p.n; ++c)
        out.v.push_back(x < 0 || y < 0 || x >= p.w || y >= p.h ? 0.0 : p.v[(static_cast<size_t>(y) * static_cast<size_t>(p.w) + static_cast<size_t>(x)) * static_cast<size_t>(p.n) + static_cast<size_t>(c)]);
    return out;
}

template <class T> Plane plane_of(const std::vector<T>& px, int w, int h, int n) { return {w, h, n, std::vector<double>(px.begin(), px.end())}; }
template <class T> double largest_difference(const std::vector<T>& a, const Plane& b) {
    double worst = a.size() == b.v.size() ? 0.0 : 1e9;
    for (size_t i = 0; i < a.size() && i < b.v.size(); ++i) worst = std::max(worst, std::fabs(static_cast<double>(a[i]) - b.v[i]));
    return worst;
}

// Hard edges, noise and empty parts, the worst that a page has
inline std::vector<uint8_t> test_picture(int w, int h, int n, uint32_t seed) {
    std::vector<uint8_t> px(static_cast<size_t>(w) * static_cast<size_t>(h) * static_cast<size_t>(n));
    for (int y = 0; y < h; ++y) for (int x = 0; x < w; ++x) {
        seed = seed * 1664525u + 1013904223u;
        const int kind = (x * 3 / w + y * 2 / h) % 4;
        const uint32_t a = kind == 0 ? 255u : kind == 1 ? (seed >> 24) : kind == 2 ? 0u : ((x / 7 + y / 5) % 2 ? 255u : 0u);
        uint8_t* p = px.data() + (static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)) * static_cast<size_t>(n);
        p[n - 1] = static_cast<uint8_t>(a);
        for (int c = 0; c + 1 < n; ++c) p[c] = static_cast<uint8_t>((kind == 3 ? 255u : (seed >> (8 * c)) & 255u) * a / 255u);
    }
    return px;
}

} // namespace gfx_test
