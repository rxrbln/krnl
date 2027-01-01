// Software execution of the programmable pipeline (interpreted shaders, GL 2.1 / Vulkan 1.0 rasterization)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/pipe.h"
#include "core/shader/interp.h"

// Fallback for drivers without a programmable backend. Shaders are compiled once with
// sw_shader_create() (same contract as FbDev::pipe_shader_create) and the returned handle is
// stored in State::vs / State::fs. A draw whose vs/fs handle is null but whose vs_ir/fs_ir is set
// compiles that module just for the draw (correct, but slow). Without a fragment shader only
// depth/stencil are processed. Mem offsets are relative to vram; with vram == nullptr they are CPU
// addresses (gpu-srv software mode). All Mem ranges are re-checked against vram_size; memory outside
// a range is never read or written (out-of-range vertex, index and texel fetches return 0).
namespace gpu::sw {

// Level, features and limits of this implementation (abi::PipeCaps without size / hw_level).
void sw_pipe_caps(abi::PipeCaps& caps);
uint32_t sw_pipe_fmt_caps(abi::PipeFmt fmt); // abi::kFmtCap*

pipe::Shader* sw_shader_create(const shader::Module& ir); // ir must have passed shader::validate()
void sw_shader_destroy(pipe::Shader* sh);
const shader::interp::Program* sw_shader_program(const pipe::Shader* sh);

// Runs the compute shader st.cs (or st.cs_ir) over the workgroups of d with the stage 2 constants and textures,
// st.sbuf and st.img; accesses outside a bound range read 0 and are not written.
bool sw_pipe_dispatch(uint8_t* vram, uint64_t vram_size, const pipe::State& st, const pipe::Dispatch& d);

// Shared vertex processing for drivers with hardware triangle rasterization.
// A batch contains whole triangles after assembly, clipping and culling. The
// requested fragment input already accounts for provoking and back colours.
struct RasterVertex {
    float x, y, z, inv_w; // window coordinates and reciprocal clip w
    float value[4];
};
constexpr uint32_t kMaxRasterInputs = 4u;
struct RasterInput {
    uint32_t off = 0, off_back = 0;
    bool flat = false;
    bool np = false;
};
struct RasterBatch {
    Vec<RasterVertex> vertices;
    uint32_t input = 0, limit = 0;
    pipe::Rect clip{};
    bool perspective = false; // the selected varying is perspective-corrected
    // Multi-input packing: when ninputs > 1, inputs[0] is stored in
    // RasterVertex::value and inputs[1..] in `extra` ((ninputs-1)*4 floats per
    // vertex, in vertex order).
    uint32_t ninputs = 0;
    RasterInput inputs[kMaxRasterInputs]{};
    // With prims, export just these original fragment inputs after a
    // driver has removed unused varyings. Zero selects all inputs.
    uint8_t selected = 0, selection[kMaxRasterInputs]{};
    Vec<float> extra;
    // In: points, lines, polygon modes point and line, line stipple and smooth lines and points become triangles
    // (GL 4.6 sections 14.4 to 14.6 as the software rasterizer draws them on the grid of subpixel_bits: aliased
    // lines and points as rectangles of the pixels lit, edges between pixel centres); smooth ones need the fragment
    // program variants of prim_aa.h, PointCoord and the line coverage input (generic kLineVarying) come with the
    // vertices, front facing as 1.0 / 0.0. The polygon stipple is the caller's (prim_aa.h poly_stipple_fs). Inputs may mix
    // flat and noperspective.
    bool prims = false;
    bool clip_to_view = false; // clip triangles to the viewport for hardware with a small coordinate range
    uint8_t subpixel_bits = 0; // in: vertices on the caller's grid of 2^-bits pixel like pipe::Raster's; 0: that of the state
    // Out with prims: kinds drawn (kBatchTris, kBatchLines, kBatchPoints), polygon offset already in the depth
    uint8_t kinds = 0;
    bool offset_baked = false;
};
enum : uint8_t { kBatchTris = 1, kBatchLines = 2, kBatchPoints = 4 };
// RasterBatch::kinds of draw as a prims batch: the primitive, or the polygon modes of the faces not culled
uint8_t batch_kinds(const pipe::State& st, const pipe::Draw& draw);
// hw_bias: the caller's rasterizer applies polygon offset (fill) itself; prims: RasterBatch::prims
bool can_prepare_triangles(const pipe::State& st, const pipe::Draw& draw, bool hw_bias = false, bool prims = false);
bool prepare_triangles(const pipe::State& st, const pipe::Draw& draw, RasterBatch& batch, bool hw_bias = false);

// Shared geometry/tessellation frontend for hardware drivers: runs VS -> (TCS -> tess -> TES) -> (GS)
// and outputs clip-space primitives grouped by (prim, layer, view) for hardware rasterization & FS.
struct GeomBatch {
    struct Span {
        abi::PipePrim prim;
        uint32_t layer;
        uint32_t view;
        uint32_t first;
        uint32_t count;
        float point_size;
    };
    uint32_t nparams = 0;
    const uint8_t* params = nullptr; // FS input indices to pack after clip-space position
    uint32_t max_verts = 1u << 20;
    Vec<float> verts;                // (4 + 4 * nparams) floats per vertex
    Vec<Span> spans;
    pipe::PrimCount stats{};
};
bool prepare_geometry(uint8_t* vram, uint64_t vram_size, const pipe::State& st, const pipe::Draw& draw, GeomBatch& batch,
                      bool use_sw_shaders = false);

// samples: when set, the samples that pass the depth/stencil tests and are not discarded are added to it
// A server can report progress during long raster passes, including a
// single draw with many overlapping primitives. No callback for standalone use.
bool sw_pipe_draw(uint8_t* vram, uint64_t vram_size, const pipe::State& st, const pipe::Draw& draw,
                  uint64_t* samples = nullptr, pipe::PrimCount* prims = nullptr, void (*progress)() = nullptr);
bool sw_pipe_clear(uint8_t* vram, uint64_t vram_size, const pipe::State& st, const pipe::Clear& clear);
// The texel of fmt that a colour clear writes (integer formats from color_bits); false for formats without one
bool sw_pack_clear(abi::PipeFmt fmt, const pipe::Clear& clear, uint8_t out[16]);
// Scaled copy between color surfaces with format conversion; same-format unscaled copies are exact
// (and the only form allowed for depth/stencil). Rects must lie inside both surfaces.
bool sw_pipe_blit(uint8_t* vram, uint64_t vram_size, const pipe::Surface& dst, const pipe::Rect& dr,
                  const pipe::Surface& src, const pipe::Rect& sr, abi::PipeFilter filter);
// glBlitFramebuffer semantics (pipe::Blit): mirroring, clipping, linear scaling, depth/stencil aspects.
bool sw_pipe_blit_region(uint8_t* vram, uint64_t vram_size, const pipe::Surface& dst, const pipe::Surface& src,
                         const pipe::Blit& b);

} // namespace gpu::sw
