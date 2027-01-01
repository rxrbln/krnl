// The definitions of lib/gfx, calculated slowly in doubles and without the code of the library
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "gfx/effect.h"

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

// One colour channel, not premultiplied, by IEC 61966-2-1
inline double reference_curve(double c, gfx::Space to) {
    c = std::clamp(c, 0.0, 1.0);
    if (to == gfx::Space::Linear) return c <= 0.04045 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4);
    return c <= 0.0031308 ? c * 12.92 : 1.055 * std::pow(c, 1.0 / 2.4) - 0.055;
}

inline double reference_composite(const gfx::Composite& c, double t, double b, double ta, double ba) {
    using Op = gfx::Composite::Op;
    switch (c.op) {
    case Op::Over: return t + b * (1.0 - ta);
    case Op::In: return t * ba;
    case Op::Out: return t * (1.0 - ba);
    case Op::Atop: return t * ba + b * (1.0 - ta);
    case Op::Xor: return t * (1.0 - ba) + b * (1.0 - ta);
    case Op::Lighter: return t + b;
    case Op::Arithmetic: break;
    }
    return static_cast<double>(c.k[0]) * t * b + static_cast<double>(c.k[1]) * t + static_cast<double>(c.k[2]) * b + static_cast<double>(c.k[3]);
}

// Compositing 1, 10: colours that are not premultiplied, as the specification writes them
inline void reference_blend(gfx::Blend mode, const double* cb, const double* cs, double* o) {
    using B = gfx::Blend;
    const auto lum = [](const double* c) { return 0.3 * c[0] + 0.59 * c[1] + 0.11 * c[2]; };
    const auto sat = [](const double* c) { return std::max({c[0], c[1], c[2]}) - std::min({c[0], c[1], c[2]}); };
    const auto set_lum = [&](const double* c, double l) {
        const double d = l - lum(c);
        for (int k = 0; k < 3; ++k) o[k] = c[k] + d;
        const double y = lum(o), n = std::min({o[0], o[1], o[2]}), x = std::max({o[0], o[1], o[2]});
        for (int k = 0; k < 3; ++k) {
            if (n < 0.0) o[k] = y + (o[k] - y) * y / (y - n);
            if (x > 1.0) o[k] = y + (o[k] - y) * (1.0 - y) / (x - y);
        }
    };
    double t[3];
    const auto set_sat = [&](const double* c, double s) { // the least 0, the largest s
        const double least = std::min({c[0], c[1], c[2]}), range = sat(c);
        for (int k = 0; k < 3; ++k) t[k] = range > 0.0 ? (c[k] - least) * s / range : 0.0;
    };
    if (mode == B::Hue) { set_sat(cs, sat(cb)); set_lum(t, lum(cb)); return; }
    if (mode == B::Saturation) { set_sat(cb, sat(cs)); set_lum(t, lum(cb)); return; }
    if (mode == B::Color) { set_lum(cs, lum(cb)); return; }
    if (mode == B::Luminosity) { set_lum(cb, lum(cs)); return; }
    const auto hard = [](double b, double s) { return s <= 0.5 ? b * 2.0 * s : b + (2.0 * s - 1.0) - b * (2.0 * s - 1.0); };
    for (int k = 0; k < 3; ++k) {
        const double b = cb[k], s = cs[k], d = b <= 0.25 ? ((16.0 * b - 12.0) * b + 4.0) * b : std::sqrt(b);
        switch (mode) {
        case B::Multiply: o[k] = b * s; break;
        case B::Screen: o[k] = b + s - b * s; break;
        case B::Overlay: o[k] = hard(s, b); break;
        case B::Darken: o[k] = std::min(b, s); break;
        case B::Lighten: o[k] = std::max(b, s); break;
        case B::ColorDodge: o[k] = b == 0.0 ? 0.0 : s >= 1.0 ? 1.0 : std::min(1.0, b / (1.0 - s)); break;
        case B::ColorBurn: o[k] = b >= 1.0 ? 1.0 : s <= 0.0 ? 0.0 : 1.0 - std::min(1.0, (1.0 - b) / s); break;
        case B::HardLight: o[k] = hard(b, s); break;
        case B::SoftLight: o[k] = s <= 0.5 ? b - (1.0 - 2.0 * s) * b * (1.0 - b) : b + (2.0 * s - 1.0) * (d - b); break;
        case B::Difference: o[k] = std::fabs(b - s); break;
        case B::Exclusion: o[k] = b + s - 2.0 * b * s; break;
        default: o[k] = 1e9;
        }
    }
}

// A graph on a picture of RGBA with `pad` pixels of nothing around it, enough for all that the steps move and spread; then the part `area`
inline Plane reference_graph(const Plane& src, const std::vector<gfx::Effect>& graph, int pad, const gfx::Area& area) {
    using gfx::Effect;
    const gfx::Area all{-pad, -pad, src.w + pad, src.h + pad};
    std::vector<Plane> made{crop(src, all)};
    const int w = made[0].w, h = made[0].h;
    for (size_t i = 0; i < graph.size(); ++i) {
        const Effect& e = graph[i];
        const auto input = [&](int k) -> const Plane& { return made[static_cast<size_t>(e.input(k, i) + 1)]; };
        Plane out{w, h, 4, std::vector<double>(made[0].v.size(), 0.0)};
        const auto each = [&](auto&& f) { for (size_t at = 0; at < out.v.size(); at += 4) f(at); };
        switch (e.kind) {
        case Effect::Kind::Caller: break; // has a test of its own
        case Effect::Kind::Blur: // what repeats are the edges of the source
            out = e.repeats() ? reference_blur(crop(input(0), {pad, pad, pad + src.w, pad + src.h}), all, e.blur) : reference_blur(input(0), {0, 0, w, h}, e.blur);
            break;
        case Effect::Kind::Matrix: out = reference_matrix(input(0), e.matrix); break;
        case Effect::Kind::Offset: out = crop(input(0), {-e.offset.dx, -e.offset.dy, w - e.offset.dx, h - e.offset.dy}); break;
        case Effect::Kind::Flood:
            each([&](size_t at) { for (size_t c = 0; c < 4; ++c) out.v[at + c] = static_cast<double>(e.flood.c[c]) * 255.0; });
            break;
        case Effect::Kind::Composite: {
            const Plane &t = input(0), &b = input(1);
            each([&](size_t at) {
                const double ta = t.v[at + 3] / 255.0, ba = b.v[at + 3] / 255.0, a = std::clamp(reference_composite(e.composite, ta, ba, ta, ba), 0.0, 1.0);
                for (size_t c = 0; c < 3; ++c) out.v[at + c] = std::clamp(reference_composite(e.composite, t.v[at + c] / 255.0, b.v[at + c] / 255.0, ta, ba), 0.0, a) * 255.0;
                out.v[at + 3] = a * 255.0;
            });
            break;
        }
        case Effect::Kind::Blend: {
            const Plane &t = input(0), &b = input(1);
            each([&](size_t at) {
                const double ta = t.v[at + 3] / 255.0, ba = b.v[at + 3] / 255.0;
                double cs[3], cb[3], o[3];
                for (size_t c = 0; c < 3; ++c) cs[c] = ta > 0.0 ? t.v[at + c] / 255.0 / ta : 0.0, cb[c] = ba > 0.0 ? b.v[at + c] / 255.0 / ba : 0.0;
                reference_blend(e.blend, cb, cs, o);
                for (size_t c = 0; c < 3; ++c) out.v[at + c] = 255.0 * (ta * (1.0 - ba) * cs[c] + ba * (1.0 - ta) * cb[c] + ta * ba * o[c]);
                out.v[at + 3] = 255.0 * (ta + ba - ta * ba);
            });
            break;
        }
        case Effect::Kind::Transfer: {
            const Plane& in = input(0);
            each([&](size_t at) {
                const double a = in.v[at + 3] / 255.0;
                double c[4];
                for (size_t k = 4; k-- > 0;) {
                    const double v = k == 3 ? a : a > 0.0 ? in.v[at + k] / 255.0 / a : 0.0, y = static_cast<double>(e.transfer.exponent[k]);
                    c[k] = std::clamp(static_cast<double>(e.transfer.amplitude[k]) * std::pow(v, y) + static_cast<double>(e.transfer.offset[k]), 0.0, 1.0);
                    out.v[at + k] = 255.0 * (k == 3 ? c[3] : c[k] * c[3]);
                }
            });
            break;
        }
        case Effect::Kind::Space: {
            const Plane& in = input(0);
            each([&](size_t at) {
                const double a = in.v[at + 3];
                for (size_t c = 0; c < 3; ++c) out.v[at + c] = a > 0.0 ? reference_curve(in.v[at + c] / a, e.space) * a : 0.0;
                out.v[at + 3] = a;
            });
            break;
        }
        }
        if (e.cut) for (int y = 0; y < h; ++y) for (int x = 0; x < w; ++x) {
            if (x - pad >= e.keep.x0 && x - pad < e.keep.x1 && y - pad >= e.keep.y0 && y - pad < e.keep.y1) continue;
            for (int c = 0; c < 4; ++c) out.v[(static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)) * 4u + static_cast<size_t>(c)] = 0.0;
        }
        made.push_back(std::move(out));
    }
    return crop(made.back(), {area.x0 + pad, area.y0 + pad, area.x1 + pad, area.y1 + pad});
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
