// Transform, lighting, clipping and triangle setup for fixed-function 3D hardware
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/pipe.h"

namespace fb {
struct FbDev;
}

namespace fb::tnl {
// Optional fast paths. A display driver opts in after probing the device.
#define FB_TNL_PACKED_TRANSFORMS 1
inline bool simd_transform = false;
inline bool jit_transform = false;
inline uint64_t jit_batches = 0;

// Farthest vertices in pixels beyond the edges of the target, whatever the client asks for: 1024 for filled polygons,
// 1057 for lines (half of pipe::kMaxLineWidth and the shift of their ends more), 2049 for points (half of
// pipe::kMaxPointSize and rounding). With targets of 2048 pixels, coordinates are within -2049 and 4097. A device with
// a smaller range sets FbDev::tnl_coord_min and tnl_coord_max: all three stay within it.
constexpr float kGuard = 1024.0f, kLineReach = kGuard + gpu::pipe::kMaxLineWidth * 0.5f + 1.0f,
                kPointReach = kGuard + gpu::pipe::kMaxPointSize * 0.5f + 1.0f;

// Framebuffer coordinates with y down, z in [0, 1]. Colours are 0xAARRGGBB. `spec` has the secondary colour, 0 unless it
// is to be added after texturing, and in the top byte the fog factor, 255 for no fog.
struct Vertex {
    float x, y, z, rhw;
    uint32_t argb, spec;
};

// Primary plus secondary colour, for hardware that cannot add them per pixel
inline uint32_t color_with_spec(const Vertex& v) {
    uint32_t r = v.argb & 0xff000000u;
    for (uint32_t k = 0; k < 24; k += 8) {
        const uint32_t c = (v.argb >> k & 255u) + (v.spec >> k & 255u);
        r |= (c < 255u ? c : 255u) << k;
    }
    return r;
}

// Three vertices per triangle, in order. After each Vertex follow s, t, r, q of every unit below `units`; q is not
// divided out. Coordinates interpolate with perspective (rhw), colours and fog linearly on the screen.
struct Batch {
    const float* data = nullptr;
    uint32_t stride = 0; // floats per vertex
    uint32_t verts = 0, units = 0;
    bool fill = true; // of filled polygons, not of points and lines: the polygon stipple applies and kGuard is the reach
    bool back = false; // outlines or vertices of back faces (unfilled polygon modes): the back's stencil state applies
    const Vertex& vertex(uint32_t i) const { return *reinterpret_cast<const Vertex*>(data + size_t{i} * stride); }
    const float* tex(uint32_t i, uint32_t unit) const {
        return data + size_t{i} * stride + sizeof(Vertex) / sizeof(float) + unit * 4u;
    }
};

// Object-space inputs for hardware T&L. The shared fetcher handles index
// buffers, bounds checks, constant attributes and format conversion.
struct ObjectVertex {
    float position[4], normal[4], tex[abi::kPipeFixedUnits][4];
    uint32_t argb;
};
struct ObjectDraw {
    abi::PipePrim prim;
    uint32_t count;
    uint32_t pos_size, uv_mask;
    const float *mvp, *normal_matrix, *direction;
    void* context;
    void (*fetch)(void*, uint32_t, ObjectVertex&);
    // Optional contiguous little-endian XYZW + normal records, constant diffuse colour.
    const uint8_t* xyzw_normal = nullptr;
    const uint8_t* index16 = nullptr;
    uint32_t records = 0, argb = 0;
};

// Optional direct vertex DMA sink (e.g. Matrox WARP secondary DMA) that bypasses the intermediate Batch buffer.
struct DirectSink {
    uint32_t* dst = nullptr;     // current write pointer in DMA vertex buffer
    uint32_t tri_left = 0;       // triangles remaining in current DMA chunk
    uint32_t tri_emitted = 0;    // triangles written into current chunk so far
    uint32_t words = 0;          // uint32 words per vertex (8 or 10)
    uint32_t stages = 0;         // active texture stages (0, 1, or 2)
    uint32_t unit[2] = {};       // GL texture unit index for each stage
    bool repeat[2][2] = {};      // wrap repeat per stage & axis
    bool sum = false;            // secondary specular passed in spec RGB
    bool fog = false;            // fog factor passed in spec alpha
    bool double_color = false;   // G200 2x color boost
    float zscale = 1.0f;         // Z scale factor
    float x_bias = -0.5f;        // WARP x pixel-center bias
    float y_bias = -0.375f;      // WARP y pixel-center bias
    bool (*flush)(FbDev* self, DirectSink& sink, bool more) = nullptr;
};

// Position of a draw that is executed in parts
struct Cursor {
    uint32_t instance = 0, pos = 0; // next index
    uint32_t n = 0;                 // vertices since the last restart
    uint32_t first = 0, a = 0, b = 0; // vertex ids the primitive assembly still needs
    uint32_t stipple = 0;             // pixels into the line stipple pattern
};

enum class Result { kDone, kMore, kFailed };

// Forget state before its storage can be reused by another client.
void forget(const gpu::pipe::State& st);

using Tris = bool (*)(FbDev* dev, const gpu::pipe::State& st, const Batch& batch);

// Runs a draw whose Mem ranges for vertices, indices and edge flags are CPU addresses through FbDev::draw_tris (or tris),
// from `at` on. Takes the vertices it processed off `budget` and returns kMore when that is used up before the end.
Result draw(FbDev* dev, const gpu::pipe::State& st, const gpu::pipe::Draw& d, Cursor& at, uint32_t& budget, Tris tris = nullptr);

// Units with a texture to sample, as a mask
uint32_t tex_units(const gpu::pipe::State& st);

// The filter for minification, which is never used when the level of detail ends at 0
inline abi::PipeFilter min_filter(const gpu::pipe::Sampler& s) { return s.max_lod > 0.0f || s.min_lod > 0.0f ? s.min : s.mag; }

} // namespace fb::tnl
