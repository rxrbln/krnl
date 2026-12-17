// Fixed-function tessellator: edge subdivision, concentric rings and the triangles between them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/util/sw_tess.h"

namespace gpu::tess {
namespace {

using shader::Domain;
using shader::Spacing;

// Levels and positions have 16 fraction bits: x and kOne - x on a shared edge are exact
constexpr uint32_t kOne = 1u << 16, kHalf = kOne / 2;
constexpr float kToFloat = 1.0f / 65536.0f;

// Subdivision of one edge into n segments, symmetric about its middle
struct Edge {
    uint32_t n = 1;
    uint32_t lo = 1, hi = 1;    // segments of the enclosing levels with equal spacing
    uint32_t frac = 0;          // position of the level between them
    uint32_t split = 0xffffffffu; // points of the first half after this one do not exist at level lo

    uint32_t at(uint32_t i) const {
        if (2 * i == n) return kHalf;
        if (2 * i > n) return kOne - at(n - i);
        const uint32_t a = ((i > split ? i - 1 : i) * kOne + lo / 2) / lo, b = (i * kOne + hi / 2) / hi; // below 1/2
        return (a * (kOne - frac) + b * frac + kHalf) >> 16;
    }
};

// Clamped level of an edge; kOne for NaN as for everything below the range
uint32_t clamp_level(float f, uint32_t lo, uint32_t hi) {
    if (!(f > static_cast<float>(lo))) return lo * kOne;
    return f >= static_cast<float>(hi) ? hi * kOne : static_cast<uint32_t>(f * 65536.0f);
}

uint32_t level(Spacing s, float f) {
    if (s == Spacing::kFractionalEven) return clamp_level(f, 2, 64);
    if (s == Spacing::kFractionalOdd) return clamp_level(f, 1, 63);
    const uint32_t l = clamp_level(f, 1, 64), up = (l + kOne - 1) & ~(kOne - 1);
    // a fraction below the fixed point precision still rounds up
    return up == l && l < 64 * kOne && f > static_cast<float>(l >> 16) ? l + kOne : up;
}

Edge edge(Spacing s, uint32_t l) {
    Edge e;
    if (s == Spacing::kEqual) return e.n = e.lo = e.hi = l >> 16, e;
    const uint32_t odd = s == Spacing::kFractionalOdd;
    const uint32_t half = (l + odd * kOne + 1) / 2, fl = half >> 16;
    e.frac = half & (kOne - 1), e.lo = 2 * fl - odd, e.hi = e.frac ? e.lo + 2 : e.lo, e.n = e.hi;
    if (!e.frac) return e;
    // the new point follows the one whose number is twice that of the segments beyond the last power of two
    const uint32_t k = fl - odd;
    e.split = k ? 2 * (k - (1u << (31 - __builtin_clz(k)))) + 1 : 0;
    return e;
}

struct Builder {
    Patch& out;
    bool flip;
    uint32_t point(uint32_t u, uint32_t v) {
        out.points.push({static_cast<float>(u) * kToFloat, static_cast<float>(v) * kToFloat});
        return static_cast<uint32_t>(out.points.size() - 1);
    }
    // a, b, c counter-clockwise with u to the right and v up
    void tri(uint32_t a, uint32_t b, uint32_t c) {
        const uint32_t i[3] = {a, flip ? c : b, flip ? b : c};
        out.index.append(i, 3);
    }
    // Closes the strip between a side of a ring and the parallel side of the next one inside, both counter-clockwise
    void stitch(const uint32_t* o, uint32_t no, const uint32_t* i, uint32_t ni) {
        uint32_t a = 0, b = 0;
        while (a < no || b < ni) {
            // the side whose next segment has its middle first goes on
            const bool outer = b == ni || (a < no && (2 * a + 1) * ni <= (2 * b + 1) * no);
            if (outer) tri(o[a], o[a + 1], i[b]), ++a;
            else tri(o[a], i[b + 1], i[b]), ++b;
        }
    }
};

// A closed ring of points with the first point of each of its sides
struct Ring {
    Vec<uint32_t> p; // the first point again at the end
    uint32_t side[5] = {};
};

void close(Ring& r, uint32_t sides) {
    r.side[sides] = static_cast<uint32_t>(r.p.size());
    const uint32_t start = r.p[0]; // push() may move the elements
    r.p.push(start);
}

void join(Builder& b, const Ring& o, const Ring& i, uint32_t sides) {
    for (uint32_t s = 0; s < sides; ++s)
        b.stitch(&o.p[o.side[s]], o.side[s + 1] - o.side[s], &i.p[i.side[s]], i.side[s + 1] - i.side[s]);
}

// Sides of a triangle counter-clockwise from (0, 1): u = 0, v = 0, w = 0; inset d from each of them
void triangle_ring(Builder& b, const Edge (&e)[3], uint32_t first, uint32_t inset, Ring& r) {
    r.p.clear();
    for (uint32_t s = 0; s < 3; ++s) {
        r.side[s] = static_cast<uint32_t>(r.p.size());
        for (uint32_t i = first; i < e[s].n - first; ++i) {
            const uint32_t t = e[s].at(i) - inset / 2, w = kOne - t - inset; // along the side from its start
            s == 0 ? r.p.push(b.point(inset, w)) : s == 1 ? r.p.push(b.point(t, inset)) : r.p.push(b.point(w, t));
        }
    }
    close(r, 3);
}

bool triangles(Builder& b, Spacing sp, const float* outer, float inner) {
    const uint32_t lo[3] = {level(sp, outer[0]), level(sp, outer[1]), level(sp, outer[2])};
    uint32_t li = level(sp, inner);
    if (li == kOne) {
        if (lo[0] == kOne && lo[1] == kOne && lo[2] == kOne) {
            const uint32_t p[3] = {b.point(0, kOne), b.point(0, 0), b.point(kOne, 0)};
            return b.tri(p[0], p[1], p[2]), true;
        }
        li = sp == Spacing::kEqual ? 2 * kOne : kOne + 1;
    }
    const Edge e = edge(sp, li), eo[3] = {edge(sp, lo[0]), edge(sp, lo[1]), edge(sp, lo[2])}, ei[3] = {e, e, e};
    Ring r[2];
    triangle_ring(b, eo, 0, 0, r[0]);
    uint32_t k = 1;
    for (; 2 * k < e.n; ++k) {
        Ring &o = r[(k - 1) & 1], &i = r[k & 1];
        triangle_ring(b, ei, k, (e.at(k) * 2 + 1) / 3, i);
        join(b, o, i, 3);
        if (i.p.failed()) return false;
    }
    const Ring& last = r[(k - 1) & 1];
    if (e.n & 1) return b.tri(last.p[0], last.p[1], last.p[2]), true;
    const uint32_t c = b.point((kOne + 1) / 3, (kOne + 1) / 3);
    for (uint32_t i = 0; i + 1 < last.p.size(); ++i) b.tri(last.p[i], last.p[i + 1], c);
    return true;
}

bool quads(Builder& b, Spacing sp, const float* outer, const float* inner) {
    uint32_t lo[4], li[2];
    bool one = true;
    for (uint32_t i = 0; i < 4; ++i) lo[i] = level(sp, outer[i]), one = one && lo[i] == kOne;
    for (uint32_t i = 0; i < 2; ++i) li[i] = level(sp, inner[i]), one = one && li[i] == kOne;
    if (one) {
        const uint32_t p[4] = {b.point(0, kOne), b.point(0, 0), b.point(kOne, 0), b.point(kOne, kOne)};
        return b.tri(p[0], p[1], p[2]), b.tri(p[0], p[2], p[3]), true;
    }
    for (uint32_t& l : li)
        if (l == kOne) l = sp == Spacing::kEqual ? 2 * kOne : kOne + 1;
    const Edge eu = edge(sp, li[0]), ev = edge(sp, li[1]);
    // points of the inner rectangle, columns 1 to eu.n - 1 and rows 1 to ev.n - 1
    const uint32_t w = eu.n - 1, h = ev.n - 1, first = static_cast<uint32_t>(b.out.points.size());
    for (uint32_t y = 1; y <= h; ++y)
        for (uint32_t x = 1; x <= w; ++x) b.point(eu.at(x), ev.at(y));
    auto at = [&](uint32_t x, uint32_t y) { return first + y * w + x; };
    for (uint32_t y = 0; y + 1 < h; ++y)
        for (uint32_t x = 0; x + 1 < w; ++x) {
            // diagonals point to the centre
            const uint32_t p[4] = {at(x, y), at(x + 1, y), at(x + 1, y + 1), at(x, y + 1)};
            const uint32_t d = (2 * x + 2 > w) != (2 * y + 2 > h);
            b.tri(p[d], p[d + 1], p[d + 2]), b.tri(p[d], p[d + 2], p[(d + 3) & 3]);
        }
    // sides counter-clockwise from (0, 1): u = 0, v = 0, u = 1, v = 1, which are outer levels 0 to 3
    Ring o, i;
    for (uint32_t s = 0; s < 4; ++s) {
        const Edge e = edge(sp, lo[s]);
        o.side[s] = static_cast<uint32_t>(o.p.size()), i.side[s] = static_cast<uint32_t>(i.p.size());
        for (uint32_t k = 0; k < e.n; ++k) {
            const uint32_t t = e.at(k), r = kOne - t;
            o.p.push(s == 0 ? b.point(0, r) : s == 1 ? b.point(t, 0) : s == 2 ? b.point(kOne, t) : b.point(r, kOne));
        }
        for (uint32_t k = 0; k + 1 < (s & 1 ? w : h); ++k)
            i.p.push(s == 0 ? at(0, h - 1 - k) : s == 1 ? at(k, 0) : s == 2 ? at(w - 1, k) : at(w - 1 - k, h - 1));
    }
    if (i.p.empty()) i.p.push(first);
    else close(i, 4);
    close(o, 4);
    if (o.p.failed() || i.p.failed()) return false;
    join(b, o, i, 4);
    return true;
}

void lines(Builder& b, Spacing sp, const float* outer) {
    const Edge rows = edge(Spacing::kEqual, level(Spacing::kEqual, outer[0])), e = edge(sp, level(sp, outer[1]));
    for (uint32_t y = 0; y < rows.n; ++y)
        for (uint32_t x = 0; x <= e.n; ++x) {
            const uint32_t i[2] = {b.point(e.at(x), rows.at(y)) - 1, static_cast<uint32_t>(b.out.points.size() - 1)};
            if (x) b.out.index.append(i, 2);
        }
}

} // namespace

bool tessellate(Domain domain, Spacing spacing, bool ccw, bool point_mode, const float outer[4], const float inner[2],
                Patch& out) {
    out.points.clear(), out.index.clear();
    for (uint32_t i = 0; i < shader::outer_levels(domain); ++i)
        if (!(outer[i] > 0.0f)) return true;
    Builder b{out, !ccw};
    bool ok = true;
    if (domain == Domain::kTriangles) ok = triangles(b, spacing, outer, inner[0]);
    else if (domain == Domain::kQuads) ok = quads(b, spacing, outer, inner);
    else lines(b, spacing, outer);
    if (point_mode) {
        out.index.clear();
        for (uint32_t i = 0; i < out.points.size(); ++i) out.index.push(i);
    }
    return ok && !out.points.failed() && !out.index.failed();
}

} // namespace gpu::tess
