// VideoCore IV shader compiler: krnl shader IR to QPU programs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "abi/drm.h"
#include "core/pipe.h"
#include "core/shader/ir.h"
#include "core/vec.h"

namespace fb::vc4 {

inline constexpr uint32_t kMaxAttribs = 8;       // of a shader record (reference guide page 80)
inline constexpr uint32_t kMaxVaryings = 32;     // scalars: 8 vec4, as Mesa vc4_screen.c claims
inline constexpr uint32_t kMaxUnits = 16;

// One 32-bit word of the uniform stream, in consumption order: `value` for kConstant, else what the kind names
enum class UniformKind : uint8_t {
    kConstant,
    kStreamAddr,       // GPU address of this stream
    kCbufWord,         // word at byte offset b of constant buffer a
    kCbufAddr,         // GPU address of constant buffer a, plus byte offset b
    kTexP0,            // texture unit a: address, type, cube bit, levels
    kTexP1,            // size, filters, wrap modes; TexKey::rows: bytes of a row
    kTexP2,            // cube face stride | value (bit 0: the bias is the level)
    kTexBorder,        // border colour as a texel of the unit's format
    kTexScaleX,        // f32: 1 / width, for rectangles
    kTexScaleY,        // f32: 1 / height
    kTexLodBias,       // f32: of the sampler
    kTexLevel,         // f32: base level (TexKey::lod)
    kTexSizeX,         // f32: width of level 0
    kTexSizeY,         // f32
    kTexLodLow,        // f32: smallest and largest level a lookup may take
    kTexLodHigh,       // f32
    kViewportXScale,   // f32: half the viewport width in 1/16 pixels
    kViewportYScale,   // f32
    kViewportZScale,   // f32
    kViewportZOffset,  // f32
    kFragCoordYScale,  // f32: FragCoord.y = row * scale + offset (gpu::pipe::coord_rows())
    kFragCoordYOffset, // f32
    kBlendColor,       // unorm8 x 4 in the byte order of the target
    kBlendAlpha,       // the constant alpha in all four bytes
    kStippleAddr,      // GPU address of the 32 rows of the polygon stipple
    kStencil,          // stencil setup word a: 0 front, 1 back, 2 write masks
};

struct Uniform {
    UniformKind kind = UniformKind::kConstant;
    uint32_t a = 0, b = 0;
    uint32_t value = 0;
};

// A scalar varying; the order of a fragment program's list is the order the vertex program writes
struct VaryingSlot {
    gpu::shader::Sem sem = gpu::shader::Sem::kGeneric;
    uint8_t index = 0, comp = 0;
    bool flat = false;
};

// What the shader does about a texture unit
struct TexKey {
    bool depth = false;                 // the word has the depth in the upper 24 bits (Z24S8 sampled as RGBA8888)
    uint8_t swizzle[4] = {0, 1, 2, 3};  // component of the returned word, 4: zero, 5: one
    uint8_t compare = 0xff;             // abi::PipeCompare of a shadow sampler, 0xff none
    bool clamp_s = false, clamp_t = false; // GL_CLAMP: coordinates limited to [0, 1], filtered with the border
    bool border = false;                // a wrap mode reads the border colour
    bool lod_bias = false;              // of the sampler
    // The TMU knows neither a base level nor LOD limits: kFixed samples level kTexLevel alone, kShader works the LOD out
    enum Lod : uint8_t { kHardware, kFixed, kShader } lod = kHardware;
    bool mirror_s = false, mirror_t = false; // mirrored once: the magnitude of the coordinate
    bool srgb = false;                  // colours decode to linear after the filter
    // Rows of 32-bit pixels at kTexP0, kTexP1 bytes apart, read by address: HW-2898, the TMU's own raster order
    // needs widths that are powers of two (reference guide page 109)
    bool rows = false;
    bool operator==(const TexKey&) const = default;
};

struct FsKey {
    // Colour target: none, or the byte that takes red (0 for RGBA, 2 for BGRA); alpha that is not stored reads 1
    bool color = false;
    uint8_t red_byte = 0;
    bool dst_alpha = true;
    gpu::pipe::Blend blend;
    bool zs = false;                  // depth or stencil test: the shader writes Z
    uint8_t stencil = 0;              // kStencil words to set up: 0, 1 (both faces alike) or 2
    bool stencil_masks = false;       // write masks the setup word cannot encode
    bool is_points = false, is_lines = false;
    bool point_coord_upper_left = false;
    bool two_side = false;            // colour inputs take the back colours on back faces
    bool flat_colors = false;
    uint8_t clip_mask = 0;            // user clip distances: fragments with a negative one vanish
    bool poly_stipple = false;
    TexKey tex[kMaxUnits];
};

struct VsKey {
    const VaryingSlot* varyings = nullptr; // Program::fs_inputs of the fragment program
    uint32_t num_varyings = 0;
    bool point_size = false;               // the shader's point size goes to the VPM
    bool clip_half_z = false;              // the near plane is z = 0: the hardware clips at -w
    abi::PipeFmt attr[kMaxAttribs] = {};   // vertex format of each location, kNone: four floats
};

struct Program {
    gpu::Vec<uint64_t> code;     // QPU words in CPU order; qpu::store() for GPU memory
    gpu::Vec<Uniform> uniforms;  // in consumption order
    bool threaded = false;       // two threads per QPU
    // Vertex and coordinate programs: 32-bit words read of each location, in location order
    uint8_t attr_words[kMaxAttribs] = {};
    bool point_size = false;
    uint32_t vpm_out = 0;        // rows written
    // Fragment programs
    gpu::Vec<VaryingSlot> fs_inputs;
    bool discards = false, writes_z = false; // depth of its own, or fragments that vanish: no early Z update
};

// Fail with a reason in *why for IR the hardware cannot run; out is then undefined
bool compile_fs(const gpu::shader::Module& ir, const FsKey& key, Program& out, const char** why);
// coord: the coordinate (binning) shader instead of the vertex shader of the same module
bool compile_vs(const gpu::shader::Module& ir, const VsKey& key, bool coord, Program& out, const char** why);

// Words of memory a vertex of the format takes, 0 if the shaders cannot convert it
uint32_t attr_words(abi::PipeFmt f);

} // namespace fb::vc4
