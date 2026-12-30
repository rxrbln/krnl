// VMware SVGA3D: shader IR as Direct3D 10 shader model 4 token streams (VGPU10)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/ir.h"
#include "core/vec.h"

namespace fb::svga {

constexpr uint32_t kSm4Units = 16;    // SVGA3D_DX_MAX_SAMPLERS
constexpr uint32_t kSm5Uavs = 8;      // SVGA3D_DX_MAX_UAVIEWS (D3D11 CS 5.0)
constexpr uint32_t kSm4DriverCb = 15; // the driver's own constants, the last of SVGA3D_DX_MAX_CONSTBUFFERS
// Their vec4s. VS and GS: row 0 position scales (x, y, z) and the vertex id bias (bits), row 1 biases times w, rows 2
// and 3 clip distance enables (all bits or 0), rows from kSm4RowGs on those of the driver's geometry shaders.
// FS: row 0 FragCoord.y = row * x + y (pipe::coord_rows) and the stipple row = y * z + w (integers), row 1 the line
// stipple pattern and factor and the first triangle word, rows from kSm4RowStipple on the 32 rows of the polygon
// stipple.
constexpr uint32_t kSm4RowBias = 1, kSm4RowClip = 2, kSm4RowGs = 4, kSm4RowStipple = 8;
// FS resource of the triangle words (expand.h), the first of them at row 1 z
constexpr uint32_t kSm4WordsUnit = kSm4Units;
constexpr uint32_t kSm4DriverVec4s = kSm4RowStipple + 32;

// A varying: output registers in order, by what the IR calls them
struct Sm4Var {
    gpu::shader::Sem sem;
    uint8_t index;
};
// Outputs of the driver's geometry shaders: the line stipple start (window x or y, y major, counter), flat, and the
// point sprite coordinate the FS reads as kPointCoord
constexpr Sm4Var kSm4StippleVar = {gpu::shader::Sem::kGeneric, 0xff}, kSm4SpriteVar = {gpu::shader::Sem::kTexCoord, 0xfe};
// Antialiased lines and points: the pixel centre in the line's frame (along, across from its start) or from the point's
// centre, without perspective; flat the line's length, half width and stipple counter at its start, or the radius
constexpr Sm4Var kSm4AaVar = {gpu::shader::Sem::kTexCoord, 0xfd}, kSm4AaFlat = {gpu::shader::Sem::kTexCoord, 0xfc};
// The instance id a VS passes to the driver's GS of stippled strips; the count of a segment the counting GS writes
constexpr Sm4Var kSm4InstVar = {gpu::shader::Sem::kGeneric, 0xfb}, kSm4CountVar = {gpu::shader::Sem::kGeneric, 0};

// What a variant of a shader depends on besides the IR
struct Sm4Key {
    gpu::Vec<Sm4Var> link; // GS, FS: the outputs of the stage before by register
    uint8_t swz[kSm4Units][4] = {};  // abi::kPipeSwz* of each unit's texture
    bool two_side = false, flat_color = false, sm41 = false, sm5 = false;
    bool raw_pos = false;   // VS before a GS, the driver's GS: position and distances pass as they are
    bool all_front = false; // FS: every primitive is front facing (the driver's expanded points and lines)
    bool poly_stipple = false, line_stipple = false; // FS: fragments outside the pattern are discarded
    bool prim_words = false; // FS: kPrimitiveId from the triangle words (GL's of translated quads and polygons)
    uint8_t aa = 0;          // FS: 1 antialiased line, 2 point: alpha times the coverage, discarded without
    bool per_sample = false; // FS: varyings at each sample's position, which runs the FS per sample (SM4.1)
    bool so_raw = false;     // VS: system value outputs also as written, in plain registers after the others
    bool center = false;     // FS: no multisample rasterization: sample index 0, sample inputs at the pixel centre
    bool no_layer = false;   // GS: the layer goes nowhere (no layered targets, GL 4.6 section 9.8)
    uint16_t cube_faces = 0; // units of cube maps without seamless filtering: 2D array views of the faces
    bool same(const Sm4Key& o) const;
    bool copy(const Sm4Key& o);
};

// Identity swizzles of every unit
void sm4_key_init(Sm4Key& k);
// Token stream of a vertex, geometry or fragment shader; nullptr or why SM4 cannot express it. VS, GS: outputs gets
// the link.
const char* sm4_emit(const gpu::shader::Module& m, const Sm4Key& key, gpu::Vec<uint32_t>& out,
                     gpu::Vec<Sm4Var>* outputs = nullptr);

} // namespace fb::svga
