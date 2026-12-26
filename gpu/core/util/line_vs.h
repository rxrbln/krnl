// Smooth and stippled lines for drivers without a geometry stage: each segment is an instance, the vertex stage reads
// the inputs of both ends, runs the user's code for each and places the corners; fragment variants cover and stipple
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/pipe.h"
#include "core/shader/ir.h"
#include <stdint.h>

namespace gpu::core::util {

// Generic vertex inputs the vertex stage adds: those of the segment's end at location | kLineEndLoc (the user's at
// their location are the start's), the corner number in .x of kLineCornerLoc (float: 0 to 3, or 0 and 1), the
// vertex id of the start in .x of kLineVidLoc and of the end at kLineVidLoc | kLineEndLoc (floats, for kVertexId)
inline constexpr uint8_t kLineEndLoc = 0x80, kLineCornerLoc = 0x7f, kLineVidLoc = 0x7e;
// Flat varying: the window positions of the clipped segment's start (.xy) and end (.zw) on the rasterizer's grid
inline constexpr uint8_t kLineSegVarying = 0xfe;
// Flat varying of line_fs() with count: .x the stipple counter at the segment's start (pixels along the major axis,
// with quad the length), for the segments of a strip or outline drawn apart (a geometry stage's strips)
inline constexpr uint8_t kLineCountVarying = 0xfd;
inline constexpr uint32_t kLineVsVec4s = 2, kLineFsVec4s = 5;

// Indexed draws and vertex data the vertex stage reads from memory (LdG, offsets and strides multiples of 4): the
// kLineVidLoc inputs are then the positions of the ends in the draw, each end's index read from storage buffer
// index_unit at index byte offset + position * index_bytes, its vertex the index plus the base vertex
struct LinePull {
    uint8_t index_bytes = 0; // 1, 2 or 4; 0: the positions are the vertices
    uint8_t index_unit = 0;
    bool restart = false;    // segments with an end at the restart index are rejected (strips)
    uint32_t attribs = 0;    // generic input locations (< pipe::kMaxAttribs) both ends read from memory
    abi::PipeFmt fmt[pipe::kMaxAttribs] = {};
    uint8_t unit[pipe::kMaxAttribs] = {}; // storage buffer of each location's vertex buffer
};

struct LineVs {
    // Quads: corners 0 to 3 are a triangle strip (start and end on one side, then on the other) of the window
    // rectangle half the width plus one pixel to each side and one pixel beyond the ends, with the values at their t
    // along the clipped segment (GL 4.6 equation 14.5; noperspective outputs at t itself). Else two corners, the ends
    // as the user's code gives them, for the rasterizer's own lines
    bool quad = false;
    bool halfz = false, zclip = true; // clip range [0, w] or [-w, w] of z; near and far planes clip
    // the quads are drawn with depth clamp: corners past an end on the near or far plane keep its coverage. Else
    // they stay at that end, inside the clip range, and pixels past it are not drawn
    bool zclamped = false;
    uint32_t subpixel_bits = 4;       // window positions on the grid of 2^-bits pixel (1 to 7), else of 1/256
    uint64_t flat = 0;                // outputs from the provoking end (bit per output of the user's module)
    bool first = false;               // the provoking end is the start
    uint16_t binding = 0;             // constant buffer of line_vs_params()
    uint64_t same = 0;                // inputs (bit per input of the user's module) the end reads at the start's location
    LinePull pull;
    // Stippled strips and loops: kLineCountVarying (for line_fs(count)) of the strip's segments before, each earlier
    // vertex of the strip run through the user's code, O(n^2) runs for a strip of n vertices. Needs the pull of every
    // generic input that is not in same; the strip begins at the draw's first position (vec4 2 .w) or after a restart
    bool strip_count = false;
};

// Formats of LinePull::fmt: vertex formats of 8, 16 and 32-bit components, no packed formats
bool line_pull_format(abi::PipeFmt f);
// Constant vec4s of line_vs(o): with a pull, vec4 2 = (index byte offset, base vertex, restart index, the draw's first
// position for strip_count) as integers,
// vec4 3 + j = (byte offset, stride, last vertex) of the j-th location of attribs: vertices past the last one (restart
// indices among them) read the last
uint32_t line_vs_vec4s(const LineVs& o);

// vec4 0 = (viewport scale x, y, centre x, y), vec4 1 = (1 / scale x, 1 / scale y, half width, instance id as an
// integer); width at least 1
void line_vs_params(const pipe::Viewport& vp, float width, uint32_t* w, uint32_t instance = 0);

// Vertex module for the segments of module vs. Clips each segment as GL clips lines (view volume, w > 0), the
// near and far planes with zclip. kInstanceId reads line_vs_params()'s instance, kVertexId the floats of kLineVidLoc
// (indexed: the vertex of the index).
// False for other system value inputs, outputs of layers, viewports, clip or cull distances, memory operations,
// relative input or output addressing, returns inside loops.
bool line_vs(const gpu::shader::Module& vs, const LineVs& o, gpu::shader::Module& out);

// Geometry module of gs for stippled line strips drawn with line_fs(count) by a rasterizer whose counter does not
// restart per strip: each segment of an output strip is a strip of its own, both ends with the flat kLineSegVarying
// of the clipped segment (as line_vs) and kLineCountVarying, the major axis pixels of the strip's segments before it
// (geom_rules line_span). With quad each segment is line_vs's quad of four corners (smooth lines, line_fs(quad)), the
// counter the length of the segments before it; outputs with a flat bit take the provoking end's values. Its
// max_vertices are 2 (or 4 with quad) times (max_vertices - 1); vertices past max_vertices, undefined in GL, are
// dropped. Constants of line_vs_params() at binding.
// False for other output primitives than line strips, output reads, relative output addressing, too many outputs or
// vertices.
struct LineGs {
    bool quad = false;
    bool halfz = false, zclip = true, zclamped = false; // as LineVs
    uint64_t flat = 0;  // outputs (bit per output of gs) from the provoking end
    bool first = false; // the provoking end is the start
    uint32_t subpixel_bits = 4; // as LineVs
    uint16_t binding = 0;
};
bool line_gs(const gpu::shader::Module& gs, const LineGs& o, gpu::shader::Module& out);
// For line_gs() without a geometry stage: the geometry module that passes each segment of a vertex stage with
// outputs vs_out on as a strip of its two ends, with prim_id the primitive id too; adj: of lines with adjacency, whose
// outer vertices it drops as GL draws them without a geometry stage. False for layer and viewport outputs, which a
// driver whose vertex stage writes them (kPipeFeat2VertexLayer) would pass on instead.
bool line_pass_gs(const gpu::Vec<gpu::shader::Io>& vs_out, bool prim_id, gpu::shader::Module& m, bool adj = false);

// Polygon modes LINE and POINT from a geometry stage's triangles (outline_gs). Generic outputs it reads and drops: the
// position of the vertex in the draw (.x, float) for the inner edges of quads and polygons and the first vertex
// convention of strips and fans, and the edge flag (.x non-zero: the edge from the vertex is a boundary edge)
inline constexpr uint8_t kOutlinePosVarying = 0xfc, kOutlineEdgeVarying = 0xfb;
inline constexpr uint32_t kOutlineVec4s = 5;
inline constexpr float kOutlineGuard = 65536.0f; // as the software pipe's: window coordinates stay in float range

// kQuads: line_gs()'s quads of the boundary edges (line_fs(quad, count)); kLines: each boundary edge a strip of two
// vertices with kLineSegVarying and kLineCountVarying (line_fs(count) for stipple, else the rasterizer's lines);
// kPoints: the vertices starting a boundary edge
enum class OutlineMode : uint8_t { kQuads, kLines, kPoints };
// The draw's primitive, for the boundary edges: every edge of a triangle; of the two triangles of a quad (and of a
// quad strip's quads) and of a polygon's fan only those between neighbours in the primitive (kOutlinePosVarying)
enum class OutlinePrim : uint8_t { kTriangles, kQuads, kQuadStrip, kPolygon };
// The provoking vertex of flat outputs: the triangle's last or first in the output strip, or by kOutlinePosVarying the
// first vertex convention of strips (the lowest position) and fans (the middle one)
enum class OutlineProvoke : uint8_t { kLast, kFirst, kFirstMin, kFirstMid };

// Geometry module of gs (triangle strips out) for polygon modes LINE and POINT: each triangle clipped as GL clips
// polygons (GL 2.1 section 2.12: view volume, near and far planes with zclip, w > 0; edges along the planes are
// boundary edges, cut edges keep their flags) in the software pipe's order (guard band, near, far, w; then faced by
// its window area, zero area a back face, culled to the faces drawn and offset by the slope of its largest fan
// triangle from vertex 0; then the view's sides), its boundary edges or vertices from vertex 0 on: the triangle's
// first vertex, the provoking one in the first vertex convention, while it is kept. The stipple counter
// (kLineCountVarying) restarts per triangle and runs on over skipped edges. Outputs keep the values at the clipped
// vertices (linear in clip space), flat ones the provoking vertex's. False for other output primitives, output reads,
// relative output addressing, too many outputs or vertices.
struct OutlineGs {
    OutlineMode mode = OutlineMode::kQuads;
    OutlinePrim prim = OutlinePrim::kTriangles;
    OutlineProvoke provoke = OutlineProvoke::kLast;
    bool front = true, back = true;   // faces drawn
    bool front_positive = false;      // front faces have a positive area in the window space of the constants
    bool halfz = false, zclip = true; // as LineVs; drawn with depth clamp, as the outline is clipped and offset
    bool offset = false;
    uint64_t flat = 0;                // outputs (bit per output of gs) flat
    uint32_t subpixel_bits = 4;       // as LineVs
    uint16_t binding = 0;             // constants of outline_params()
};
// vec4 0, 1 = line_vs_params(); vec4 2 = (depth scale, depth centre, offset factor, offset units); vec4 3 = (r, the
// window depth of one unit, 0 for float depth; offset clamp; vertices of a polygon; 0); vec4 4 = the guard band
// (x low, x high, y low, y high) in normalized coordinates: kOutlineGuard pixels around the viewport's centre
void outline_params(const pipe::Viewport& vp, float width, const pipe::Raster& rs, float r, uint32_t polygon_vertices,
                    uint32_t* w);
bool outline_gs(const gpu::shader::Module& gs, const OutlineGs& o, gpu::shader::Module& out);
// For outline_gs() without a geometry stage: each triangle of a vertex stage with outputs vs_out as a strip of its
// three vertices (adj: vertices 0, 2 and 4 of triangles with adjacency), with prim_id the primitive id too
bool tri_pass_gs(const gpu::Vec<gpu::shader::Io>& vs_out, bool prim_id, gpu::shader::Module& m, bool adj = false);

// vec4 0-3: the 16 stipple pattern bits as 0.0 / 1.0, vec4 4 = (factor, 1 / factor, half width, 0); factor at least 1
void line_fs_params(uint32_t factor, uint32_t pattern, float width, uint32_t* w);

// Fragment variant of module in for the segments of line_vs(): `quad` multiplies the alpha of the colour outputs by the
// coverage of the pixel square (GL 2.1 section 3.4.2) and kills pixels it does not cover, else the rasterizer drew
// the line. With stipple, pixels are killed by the pattern (aliased: one counter step per pixel along the major axis,
// GL 2.1 section 3.4.2) or their coverage weighted with it, the counter restarting at each segment. Constants at
// binding *b (the first free one). FragCoord has to be the window position of line_vs_params' viewport (y down).
// With count the counter starts at kLineCountVarying instead of 0. False when in reads kLineSegVarying or
// kLineCountVarying or addresses colour outputs relatively.
bool line_fs(const gpu::shader::Module& in, bool quad, bool stipple, gpu::shader::Module& out, uint16_t* b, bool count = false);

} // namespace gpu::core::util
