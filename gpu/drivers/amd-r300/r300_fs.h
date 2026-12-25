// amd-r300: fragment shaders of the shader IR as programs of the R300 to R500 pixel shader (US)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/ir.h"
#include "drivers/amd-r300/r300_us.h"

namespace fb::r300::fs {

constexpr uint32_t kUnits = 16;
constexpr uint8_t kWpos = 0xff;    // Input::io of the clip position kFragCoord is computed from
constexpr uint8_t kStipple = 0xfe; // Input::io of the line stipple coordinate in y
constexpr uint8_t kPtSt = 0xf9;    // Input::io of the GA's stuffed point (S, T) for Key::pt_xy
constexpr uint8_t kPtSize = 0xf8;  // Input::io of the copy of the program's point size (tcl::kPsizeTex)
constexpr uint8_t kFbufXy = 0xfa;  // Input::io of the R500 RS's pixel position (RS_INST COL_CN 2, "fbuffer XY00")
constexpr uint8_t kClip0 = 0xfc;   // Input::io of clip distances 4n..4n+3 the program reads for Key::clip only: kClip0 + n
enum : uint8_t { kStippleNone, kStippleLine, kStipplePoly };
// Key::femu of a unit the program filters, floats the TX only point samples (r5xx 1.2): filters, mipmap filter
// (PipeMipFilter), axes whose taps outside read the border, axes of GL_CLAMP (coordinates clamped to [0, 1] first)
constexpr uint16_t kFeOn = 1, kFeMagLin = 2, kFeMinLin = 4;
constexpr uint32_t kFeMipShift = 3, kFeBorderShift = 5, kFeClampShift = 8;
// cube maps: the wraps of s and t in two bits each, kFeEdge also for border and GL_CLAMP
constexpr uint32_t kFeWrapShift = 11, kFeEdge = 0, kFeRepeat = 1, kFeMirror = 2, kFeMirrorEdge = 3;

// Draw state the code depends on
struct Key {
    bool r500 = false;
    uint8_t targets = 1; // colour targets bound: those kColor 0 goes to with Module::color0_all
    // a pattern on stipple_unit kills the fragment: at the line's stipple coordinate, or at the window position / 32
    uint8_t stipple = kStippleNone, stipple_unit = 0;
    uint8_t clip = 0; // clip distances: the fragment is killed where an interpolated one is negative
    bool depth_clamp = false; // the depth written clamped to the depth range, from the unclipped window z without output
    bool offset = false;      // R500: polygon offset of filled faces in the program, from the derivatives of window z
    bool fbuf_xy = false;     // R500: gl_FragCoord.xy from the RS's pixel position (points and lines)
    uint8_t pt_xy = 0;        // points: gl_FragCoord.xy from the centre and the stuffed (S, T); 1 fixed, 2 program size
    uint16_t femu[kUnits] = {}; // the program filters the unit's texels (kFeOn and the others), 0: the TX samples
    bool operator==(const Key&) const = default;
};

// Where a constant register's value comes from at draw time
enum class ConstKind : uint8_t {
    kImm,
    kCbuf,       // vec4 `index` of constant buffer `buf`
    kRectScale,  // 1 / width, 1 / height of the texture on `unit`
    kWposScale,  // viewport: window x, y, z per normalized device coordinate
    kWposOffset, // and the window coordinates of the origin
    kDepthRange, // the smaller and the larger of the near and far depth
    kOffset,     // polygon offset: factor, units in depth, the clamp as lower and upper bound of the offset
    kFbufXy,     // gl_FragCoord.xy of the RS's pixel position: x, y scale, x, y offset
    kPointXy,    // Key::pt_xy: fixed size, T direction in gl_FragCoord.y, half size range in subpixels
    // depth compare on `unit`, results as vectors after the swizzle: `index` 0 of reference < texel, 1 of ==, 2 of >,
    // 3 the factor of the depth itself (no compare)
    kShadow,
    kTexSize,   // Key::femu on `unit`: width, height, depth of the first level, the last level after it
    kTexLod,    // its sampler's min and max LOD, LOD bias, the limit of the bias
    kTexBorder, // its border colour in the format, after the swizzle
};
struct Const {
    ConstKind kind = ConstKind::kImm;
    uint8_t unit = 0;
    uint16_t buf = 0;
    uint32_t index = 0;
    float imm[4] = {};
};

// An input the rasterizer writes to temporary `temp`: IR input `io` (kPointCoord: from the driver), or with kWpos
// the clip position
struct Input {
    uint8_t io = 0, temp = 0;
    uint8_t mask = 0; // components the program reads
};

struct Program {
    us::Program prog; // prog.consts are filled per draw
    us::R300Code r300; // the words of prog
    gpu::Vec<uint32_t> r500;
    gpu::Vec<Const> consts;
    gpu::Vec<Input> inputs;
    uint8_t targets = 0; // bit n: render target n written
    bool depth = false;  // writes the depth
    bool kills = false;
    uint16_t units = 0; // texture units sampled
    uint16_t shadow = 0; // of them with depth compare: the depth in all components (texture_regs raw)
    uint16_t emulated = 0; // of them the program filters (Key::femu, texture_regs emu)
    uint8_t stipple = kStippleNone; // Key::stipple
    uint8_t clip = 0;               // Key::clip
    bool depth_clamp = false;       // Key::depth_clamp
    bool offset = false;            // Key::offset
    bool frag_xy = false;           // reads gl_FragCoord.xy, not only z and 1 / w
};

// false with the reason in why when the hardware cannot run the module
bool compile(const gpu::shader::Module& m, const Key& key, Program& out, const char** why);

} // namespace fb::r300::fs
