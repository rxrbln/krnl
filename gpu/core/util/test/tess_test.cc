// Host test of the fixed-function tessellator: coverage, orientation, shared edges, and Mesa's tessellator as reference
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/util/sw_tess.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#ifdef MESA_REF
#include "tessellator.hpp"
#endif

namespace usr {
void* malloc(size_t n) { return ::malloc(n); }
void free(void* p) { ::free(p); }
void* realloc(void* p, size_t n) { return ::realloc(p, n); }
} // namespace usr

using namespace gpu;
using shader::Domain;
using shader::Spacing;

namespace {

int g_fail = 0, g_checks = 0;
uint32_t g_seed = 1;
uint32_t rnd() { return g_seed = g_seed * 1664525u + 1013904223u, g_seed >> 8; }

struct Case {
    Domain d;
    Spacing s;
    bool ccw, points;
    float o[4], i[2];
};

void fail(const Case& c, const char* what, double a = 0, double b = 0) {
    if (++g_fail > 20) return;
    printf("FAIL %s (%g, %g): domain %d spacing %d ccw %d points %d outer %g %g %g %g inner %g %g\n", what, a, b, int(c.d), int(c.s),
           c.ccw, c.points, c.o[0], c.o[1], c.o[2], c.o[3], c.i[0], c.i[1]);
}

int cmp_point(const void* a, const void* b) {
    const auto *p = static_cast<const tess::Point*>(a), *q = static_cast<const tess::Point*>(b);
    return p->u != q->u ? (p->u < q->u ? -1 : 1) : p->v != q->v ? (p->v < q->v ? -1 : 1) : 0;
}

int cmp_u64(const void* a, const void* b) {
    const uint64_t x = *static_cast<const uint64_t*>(a), y = *static_cast<const uint64_t*>(b);
    return x < y ? -1 : x > y;
}

// Segments of an outer edge by the specification
uint32_t segments(Spacing s, float l) {
    if (s == Spacing::kEqual) return uint32_t(ceilf(fminf(fmaxf(l, 1), 64)));
    if (s == Spacing::kFractionalEven) return 2 * uint32_t(ceilf(fminf(fmaxf(l, 2), 64) / 2));
    return 2 * uint32_t(ceilf((fminf(fmaxf(l, 1), 63) + 1) / 2)) - 1;
}

void check(const Case& c) {
    ++g_checks;
    tess::Patch p;
    if (!tess::tessellate(c.d, c.s, c.ccw, c.points, c.o, c.i, p)) return fail(c, "out of memory");
    bool culled = false;
    for (uint32_t k = 0; k < shader::outer_levels(c.d); ++k) culled |= !(c.o[k] > 0);
    if (culled != (p.index.size() == 0)) return fail(c, "culling");
    if (culled) return;
    const uint32_t n = uint32_t(p.points.size()), ni = uint32_t(p.index.size());
    const bool tri = c.d == Domain::kTriangles;
    for (uint32_t i : p.index)
        if (i >= n) return fail(c, "index out of range", i, n);
    for (const tess::Point& q : p.points)
        if (!(q.u >= 0 && q.v >= 0 && q.u <= 1 && q.v <= 1 && (!tri || q.u + q.v <= 1))) return fail(c, "point outside", q.u, q.v);
    if (c.d == Domain::kIsolines) {
        const uint32_t rows = segments(Spacing::kEqual, c.o[0]), seg = segments(c.s, c.o[1]);
        if (n != rows * (seg + 1) || ni != (c.points ? n : rows * seg * 2)) fail(c, "line count", n, ni);
    } else {
        uint32_t on[4] = {};
        for (const tess::Point& q : p.points) {
            on[0] += q.u == 0, on[1] += q.v == 0;
            if (tri) on[2] += q.u + q.v == 1;
            else on[2] += q.u == 1, on[3] += q.v == 1;
        }
        // rings of an inner level just above 1 may lie on the edge
        const bool thin = c.s == Spacing::kFractionalOdd && (!(c.i[0] > 1.01f) || (!tri && !(c.i[1] > 1.01f)));
        for (uint32_t k = 0; k < shader::outer_levels(c.d); ++k)
            if (const uint32_t want = segments(c.s, c.o[k]) + 1; thin ? on[k] < want : on[k] != want) fail(c, "points on an outer edge", on[k], segments(c.s, c.o[k]) + 1);
        if (c.points) {
            if (ni != n) fail(c, "point mode");
        } else {
            double area = 0;
            uint32_t border = 0;
            Vec<uint64_t> e;
            for (uint32_t i = 0; i < ni; i += 3) {
                const uint32_t* t = &p.index[i];
                const tess::Point &a = p.points[t[0]], &b = p.points[t[1]], &d = p.points[t[2]];
                const double s = ((double(b.u) - a.u) * (double(d.v) - a.v) - (double(b.v) - a.v) * (double(d.u) - a.u)) / 2 * (c.ccw ? 1 : -1);
                if (s < -1e-9) fail(c, "orientation", s);
                area += s;
                for (uint32_t k = 0; k < 3; ++k) {
                    const uint64_t x = t[k], y = t[(k + 1) % 3];
                    e.push(x < y ? x << 32 | y : y << 32 | x);
                }
            }
            if (fabs(area - (tri ? 0.5 : 1.0)) > 1e-6) fail(c, "area", area);
            qsort(e.data(), e.size(), 8, cmp_u64);
            for (uint32_t i = 0; i < e.size();) {
                uint32_t k = i;
                while (k < e.size() && e[k] == e[i]) ++k;
                if (k - i > 2) fail(c, "edge of more than two triangles");
                border += k - i == 1;
                i = k;
            }
            uint32_t want = 0;
            for (uint32_t k = 0; k < shader::outer_levels(c.d); ++k) want += segments(c.s, c.o[k]);
            if (border != want) fail(c, "border edges", border, want);
        }
    }
#ifdef MESA_REF
    static CHWTessellator* ref = new CHWTessellator;
    ref->Init(c.s == Spacing::kEqual ? PIPE_TESSELLATOR_PARTITIONING_INTEGER : c.s == Spacing::kFractionalOdd
                  ? PIPE_TESSELLATOR_PARTITIONING_FRACTIONAL_ODD : PIPE_TESSELLATOR_PARTITIONING_FRACTIONAL_EVEN,
              c.points ? PIPE_TESSELLATOR_OUTPUT_POINT : c.d == Domain::kIsolines ? PIPE_TESSELLATOR_OUTPUT_LINE
              : c.ccw ? PIPE_TESSELLATOR_OUTPUT_TRIANGLE_CW : PIPE_TESSELLATOR_OUTPUT_TRIANGLE_CCW); // there v points down
    if (tri) ref->TessellateTriDomain(c.o[0], c.o[1], c.o[2], c.i[0]);
    else if (c.d == Domain::kQuads) ref->TessellateQuadDomain(c.o[0], c.o[1], c.o[2], c.o[3], c.i[0], c.i[1]);
    else ref->TessellateIsoLineDomain(c.o[0], c.o[1]);
    if (uint32_t(ref->GetPointCount()) != n || uint32_t(ref->GetIndexCount()) != ni) return fail(c, "counts of the reference", ref->GetPointCount(), n);
    Vec<tess::Point> q;
    const DOMAIN_POINT* r = ref->GetPoints();
    if (ni >= 3 && !c.points && c.d != Domain::kIsolines) {
        const int* x = reinterpret_cast<const int*>(ref->GetIndices());
        double s = 0;
        for (uint32_t i = 0; i < ni; i += 3) {
            const DOMAIN_POINT &a = r[x[i]], &b = r[x[i + 1]], &d = r[x[i + 2]];
            s += (double(b.u) - a.u) * (double(d.v) - a.v) - (double(b.v) - a.v) * (double(d.u) - a.u);
        }
        if ((s > 0) != c.ccw) fail(c, "orientation of the reference");
    }
    for (uint32_t i = 0; i < n; ++i) q.push({r[i].u, r[i].v});
    // every point of the reference has one of ours next to it
    constexpr float kTol = 1.0f / 1024;
    qsort(q.data(), n, sizeof(tess::Point), cmp_point);
    qsort(p.points.data(), n, sizeof(tess::Point), cmp_point);
    for (uint32_t i = 0, at = 0; i < n; ++i) {
        while (p.points[at].u < q[i].u - kTol) ++at;
        bool hit = false;
        for (uint32_t k = at; k < n && p.points[k].u <= q[i].u + kTol && !hit; ++k) hit = fabsf(p.points[k].v - q[i].v) <= kTol;
        if (!hit) return fail(c, "point of the reference missing", q[i].u, q[i].v);
    }
#endif
}

} // namespace

int main() {
    const float special[] = {0, -1, NAN, 0.5f, 1, 1.0001f, 1.5f, 2, 2.0001f, 2.5f, 3, 3.5f, 4, 5, 7.25f, 8, 16, 33.3f, 63, 63.5f, 64, 100, INFINITY};
    constexpr uint32_t kSpecial = sizeof(special) / sizeof(special[0]);
    for (uint32_t d = 0; d < 3; ++d)
        for (uint32_t s = 0; s < 3; ++s) {
            for (uint32_t k = 0; k < 4; ++k)
                for (float o : special)
                    for (float i : special) {
                        Case c{Domain(d), Spacing(s), (k & 1) != 0, (k & 2) != 0, {o, o, o, o}, {i, i}};
                        check(c);
                    }
            for (uint32_t n = 0; n < 1500; ++n) {
                Case c{Domain(d), Spacing(s), (rnd() & 1) != 0, (rnd() & 7) == 0, {}, {}};
                auto pick = [&] { return rnd() % 4 == 0 ? special[3 + rnd() % (kSpecial - 3)] : float(rnd() % 6600) / (rnd() & 1 ? 100.0f : 800.0f) + 0.01f; };
                for (float& f : c.o) f = pick();
                for (float& f : c.i) f = pick();
                check(c);
            }
        }
#ifdef MESA_REF
    printf("%s: %d cases, %d failures, with Mesa's tessellator\n", g_fail ? "FAILED" : "ok", g_checks, g_fail);
#else
    printf("%s: %d cases, %d failures, without reference\n", g_fail ? "FAILED" : "ok", g_checks, g_fail);
#endif
    return g_fail != 0;
}
