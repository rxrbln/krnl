// Primitive conversion to point, line and triangle lists: fans, loops, quads, polygons, restarts and fill modes
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/pipe.h"

// Depends on the pipe types only, for any driver whose hardware lacks some primitives
namespace fb::prim {

using abi::PipePrim;

inline bool tri_prim(PipePrim p) {
    return p == PipePrim::kTriangles || p == PipePrim::kTriangleStrip || p == PipePrim::kTriangleFan ||
           p == PipePrim::kQuads || p == PipePrim::kQuadStrip || p == PipePrim::kPolygon;
}
inline bool line_prim(PipePrim p) { return p == PipePrim::kLines || p == PipePrim::kLineLoop || p == PipePrim::kLineStrip; }

// Fill mode of the drawn faces: -1 when front and back differ (grate_draw.c unfilled_mode)
inline int unfilled_mode(const gpu::pipe::Raster& rs) {
    if (rs.cull == abi::PipeCull::kBack) return static_cast<int>(rs.poly_front);
    if (rs.cull == abi::PipeCull::kFront) return static_cast<int>(rs.poly_back);
    return rs.poly_front == rs.poly_back ? static_cast<int>(rs.poly_front) : -1;
}

// ---- index lists ----

inline uint32_t read_index(const uint8_t* p, uint32_t size, uint32_t i) {
    if (size == 1) return p[i];
    if (size == 2) return static_cast<uint32_t>(p[i * 2u] | p[i * 2u + 1u] << 8);
    return static_cast<uint32_t>(p[i * 4u]) | static_cast<uint32_t>(p[i * 4u + 1u]) << 8 |
           static_cast<uint32_t>(p[i * 4u + 2u]) << 16 | static_cast<uint32_t>(p[i * 4u + 3u]) << 24;
}

struct Source {
    const uint8_t* idx = nullptr; // indexed: the draw's first index
    uint32_t size = 0;            // 0: vertex first + i
    uint32_t first = 0;
    bool restart = false;
    uint32_t restart_index = ~0u;
    uint32_t at(uint32_t i) const { return size ? read_index(idx, size, i) : first + i; }
    bool is_restart(uint32_t i) const { return size && restart && read_index(idx, size, i) == restart_index; }
};

// Primitives of a segment as outlines (vertex positions in the draw) with the position of the provoking vertex;
// the outline keeps the orientation of the primitive (GL 2.1 2.6.1, ARB_provoking_vertex table 2.11a)
template <class F> void outlines(PipePrim p, uint32_t s0, uint32_t n, bool last, F&& f) {
    uint32_t o[4];
    switch (p) {
    case PipePrim::kPoints:
        for (uint32_t i = 0; i < n; ++i) o[0] = s0 + i, f(o, 1u, 0u);
        break;
    case PipePrim::kLines:
        for (uint32_t i = 0; i + 1u < n; i += 2) o[0] = s0 + i, o[1] = s0 + i + 1u, f(o, 2u, last ? 1u : 0u);
        break;
    case PipePrim::kLineStrip: case PipePrim::kLineLoop:
        for (uint32_t i = 0; i + 1u < n; ++i) o[0] = s0 + i, o[1] = s0 + i + 1u, f(o, 2u, last ? 1u : 0u);
        if (p == PipePrim::kLineLoop && n > 2) o[0] = s0 + n - 1u, o[1] = s0, f(o, 2u, last ? 1u : 0u);
        break;
    case PipePrim::kTriangles:
        for (uint32_t i = 0; i + 2u < n; i += 3) o[0] = s0 + i, o[1] = s0 + i + 1u, o[2] = s0 + i + 2u, f(o, 3u, last ? 2u : 0u);
        break;
    case PipePrim::kTriangleStrip:
        for (uint32_t i = 0; i + 2u < n; ++i) {
            const bool odd = i & 1u;
            o[0] = s0 + i + (odd ? 1u : 0u), o[1] = s0 + i + (odd ? 0u : 1u), o[2] = s0 + i + 2u;
            f(o, 3u, last ? 2u : odd ? 1u : 0u);
        }
        break;
    case PipePrim::kTriangleFan:
        for (uint32_t i = 1; i + 1u < n; ++i) o[0] = s0, o[1] = s0 + i, o[2] = s0 + i + 1u, f(o, 3u, last ? 2u : 1u);
        break;
    case PipePrim::kQuads:
        for (uint32_t i = 0; i + 3u < n; i += 4)
            o[0] = s0 + i, o[1] = s0 + i + 1u, o[2] = s0 + i + 2u, o[3] = s0 + i + 3u, f(o, 4u, last ? 3u : 0u);
        break;
    case PipePrim::kQuadStrip:
        for (uint32_t i = 0; i + 3u < n; i += 2)
            o[0] = s0 + i, o[1] = s0 + i + 1u, o[2] = s0 + i + 3u, o[3] = s0 + i + 2u, f(o, 4u, last ? 2u : 0u);
        break;
    default: break;
    }
}

// Converted draw: a list of points, lines or triangles
struct Converted {
    gpu::Vec<uint32_t> idx;
    PipePrim prim = PipePrim::kTriangles;
};

// edge: the CPU view of the edge flags, one byte every edge_stride bytes per vertex, or null
// to_end: filled triangles and lines end with their provoking vertex also when that is the first of the primitive, for
// hardware that takes flat values from the last vertex only
inline bool convert(const Source& src, PipePrim p, uint32_t count, bool last, int fill, const uint8_t* edge,
                    uint32_t edge_stride, Converted& out, bool to_end = false) {
    out.idx.clear();
    const bool polygon = p == PipePrim::kPolygon;
    const bool tris = tri_prim(p);
    out.prim = !tris ? (p == PipePrim::kPoints ? PipePrim::kPoints : PipePrim::kLines)
                     : fill == static_cast<int>(abi::PipePolyMode::kPoint) ? PipePrim::kPoints
                     : fill == static_cast<int>(abi::PipePolyMode::kLine)  ? PipePrim::kLines : PipePrim::kTriangles;
    bool ok = true;
    auto vert = [&](uint32_t pos) { ok &= out.idx.push(src.at(pos)); };
    auto flag = [&](uint32_t pos) {
        return !edge || edge[uint64_t{src.at(pos)} * edge_stride] != 0;
    };
    auto emit = [&](const uint32_t* o, uint32_t n, uint32_t pv) {
        if (!tris || out.prim == PipePrim::kTriangles) {
            if (n <= 3) {
                for (uint32_t k = 0; k < n; ++k) vert(o[to_end ? (pv + 1u + k) % n : k]);
                return;
            }
            // fan around the provoking vertex at the end (last) or the start (first)
            uint32_t r[4];
            for (uint32_t k = 0; k < n; ++k) r[k] = o[(pv + (last || to_end ? 1u : 0u) + k) % n];
            for (uint32_t k = 1; k + 1u < n; ++k) {
                if (last || to_end) vert(r[k - 1u]), vert(r[k]), vert(r[n - 1u]);
                else vert(r[0]), vert(r[k]), vert(r[k + 1u]);
            }
            return;
        }
        for (uint32_t k = 0; k < n; ++k) {
            if (!flag(o[k])) continue;
            vert(o[k]);
            if (out.prim == PipePrim::kLines) vert(o[(k + 1u) % n]);
        }
    };
    uint32_t s0 = 0;
    for (uint32_t i = 0; i <= count && ok; ++i) {
        if (i < count && !src.is_restart(i)) continue;
        const uint32_t n = i - s0;
        if (polygon) {
            // a polygon: one outline, provoking vertex first in both conventions
            gpu::Vec<uint32_t> o;
            for (uint32_t k = 0; k < n && ok; ++k) ok &= o.push(s0 + k);
            if (ok && n >= 3) {
                if (out.prim == PipePrim::kTriangles)
                    for (uint32_t k = 1; k + 1u < n; ++k) {
                        if (last || to_end) vert(o[k]), vert(o[k + 1u]), vert(o[0]);
                        else vert(o[0]), vert(o[k]), vert(o[k + 1u]);
                    }
                else
                    for (uint32_t k = 0; k < n; ++k) {
                        if (!flag(o[k])) continue;
                        vert(o[k]);
                        if (out.prim == PipePrim::kLines) vert(o[(k + 1u) % n]);
                    }
            }
        } else {
            outlines(p, s0, n, last, emit);
        }
        s0 = i + 1u;
    }
    return ok;
}

} // namespace fb::prim
