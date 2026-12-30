// Vivante GC shader compiler: shared shader IR to GC instructions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/pipe.h"
#include "core/shader/ir.h"
#include "core/vec.h"
#include "drivers/vivante-gc/hwdb.h"

namespace fb::viv {

// What the shader cores of a generation offer (Mesa etnaviv_compiler.c:33-85, etnaviv_asm.c:30-75)
struct ShaderLimits {
    int halti = -1;
    uint32_t temps = 64, uniforms = 168, instructions = 256, varyings = 8;
    bool sign_floor_ceil = false, sqrt_trig = false, fast_transcendentals = false;
    bool one_const_limit = true;
    uint32_t fs_units = 8, vs_units = 4, vs_sampler_base = 8; // sampler units, TEX_ID of vertex unit 0
    uint32_t rts = 1; // render targets: 8 from HALTI2, 4 from HALTI0 (Mesa etnaviv_screen.c:754-762)
    bool movai = false; // MOVAI loads the address register from integers (chipMinorFeatures7 SUPPORT_MOVAI)
    bool ints() const { return halti >= 2; }       // integer types and opcodes, booleans 0 / ~0
    bool immediates() const { return halti >= 2; } // inline immediates in register group 7
};
ShaderLimits shader_limits(const Ident& id);

// Compiled vertex or fragment shader. Temps: inputs first (vertex attributes from t0, fragment shaders t0 = the
// position and the varyings from t1), then outputs, the module's temps and scratch registers.
struct Shader {
    static constexpr uint8_t kNoReg = 0xff;
    gpu::shader::Stage stage = gpu::shader::Stage::kVertex;
    gpu::Vec<uint32_t> code; // 4 words per instruction
    uint32_t temps = 0;
    // Uniforms in vec4s: constant buffers at cbuf_base (in the order of Module::cbufs; indexed ones with a zero vec4
    // behind each and, before HALTI2, one ahead of the first), the uniform inputs from in_uniform_base
    // (CgOptions::uniform_inputs in input order), the driver's from drv_base, then the immediates
    gpu::Vec<uint32_t> cbuf_base;
    uint32_t in_uniform_base = 0, drv_base = 0, imm_base = 0;
    // Driver uniforms, a vec4 each, of a sampler unit of the module: kDrvTexSize the base level's width, height
    // (1D arrays: layers), depth or layers, and the level count as integers (TXS at LOD 0); kDrvTexScale 1 / width,
    // 1 / height of the base level as floats
    // kDrvTexDims the base level's width, height and depth as floats and the last mipmap level from the base;
    // kDrvBorder the border colour as a texel; kDrvTexLod the sampler's LOD bias, minimum and maximum LOD;
    // kDrvSbufAddr the GPU address of storage buffer `unit` in .x (LdG, HALTI2);
    // kDrvNumGroups (groups x, y, z, 0) and kDrvLocalSize (local x, y, z, x*y) for compute shaders
    enum : uint8_t {
        kDrvTexSize, kDrvTexScale, kDrvTexDims, kDrvBorder, kDrvDepth, kDrvDepthOffset, kDrvTexLod, kDrvSbufAddr,
        kDrvNumGroups, kDrvLocalSize,
    };
    struct Drv {
        uint8_t kind, unit;
    };
    gpu::Vec<Drv> drv;
    // TXF samples through a spare TE unit of the stage (TEX_ID) set to the texture of a module unit with nearest
    // filters and levels, no bias and the whole LOD range
    struct Fetch {
        uint8_t unit, tex_id;
    };
    gpu::Vec<Fetch> fetch;
    gpu::Vec<uint32_t> imm; // 4 words per vec4
    uint32_t uniforms = 0;
    gpu::Vec<uint8_t> in_reg, out_reg; // temp of each Module input and output; kNoReg for uniform inputs
    bool kills = false;
    uint8_t smooth_reg = kNoReg; // CgOptions::point_smooth
    uint8_t zw_reg = kNoReg;     // CgOptions::depth_clamp: the VS output, the FS input of clip z and w
    uint8_t clip_reg[2] = {kNoReg, kNoReg}; // CgOptions::clip: the FS input of clip distances 4n..4n+3
    uint8_t clip_extra = 0;      // groups n of clip_reg that are varyings behind the others (the module does not read them)
    uint8_t stipple_unit = kNoReg; // CgOptions::stipple
    uint32_t local_size[3] = {1, 1, 1}; // compute workgroup dimensions
    uint32_t shared_bytes = 0;          // compute local memory size

    uint32_t instructions() const { return static_cast<uint32_t>(code.size() / 4); }
};

// Changes of the pipe that the shader takes over: the PA clips z to [0, w] (D3D), GL's [-w, w] becomes (z + w) / 2;
// the PE stores A8R8G8B8, targets in R/B order get the colour swapped
struct CgOptions {
    bool clip_halfz = false; // vertex shader: GL depth range to the PA's
    uint8_t swap_rb = 0;     // fragment shader: colour outputs (bit per index) .zyxw
    uint32_t uniform_inputs = 0; // vertex shader: inputs (bit per Module input) read from uniforms, not fetched
    bool front_ccw = false;  // fragment shader: front faces are counter-clockwise
    bool two_side = false;   // fragment shader: colour inputs take varyings of the back colours on back faces
    float psize_max = 0.0f;  // vertex shader: point size clamped to [1, psize_max], 0: not
    float psize_add = 0.0f;  // vertex shader: added to the point size after that
    bool face_front = false; // fragment shader: the front face input is front (points and lines)
    bool pcoord_flip = false; // fragment shader: the point coordinate's t from the bottom
    // fragment shader: alpha times the coverage of a round point (Mesa nir_lower_point_smooth) by a point coordinate
    // varying behind the others (Shader::smooth_reg), the points one pixel larger on each side; uncovered pixels killed
    bool point_smooth = false;
    // Depth clamp without z clipping: the VS passes clip z and w as a varying (Shader::zw_reg) and writes z = 0; the FS
    // takes the window depth from it (kDrvDepth: scale, offset, the range), with the polygon offset by its derivatives
    // (depth_offset, kDrvDepthOffset: factor, units in depth), and writes it clamped to the range
    bool depth_clamp = false, depth_offset = false;
    // fragment shader: pixels where the polygon stipple texture (32 x 32, repeated, through the spare unit
    // Shader::stipple_unit) reads 0 at FragCoord / 32 are killed (Mesa util_pstipple)
    bool stipple = false;
    // fragment shader: enabled clip distances (no core clips by them): pixels where one interpolates below 0 are
    // killed (Mesa nir_lower_clip_fs), the VS's kClipDist outputs passed as varyings (Shader::clip_reg)
    uint8_t clip = 0;
    uint32_t tex[gpu::pipe::kMaxUnits] = {}; // per sampler unit of the module: kTex* below
    bool operator==(const CgOptions&) const = default;
};

// What the shader does for the TE (Mesa etnaviv_nir_lower_texture.c: nir_lower_tex_shadow, swizzle_result): bits 0-11
// the result components from the texel, 3 bits each (0-3 x-w, 4 zero, 5 one) with kTexSwizzle; the reference to src2
// and TEXLDLPCF for TEXLDL with kTexHwCompare; the compare in the shader (PipeCompare in bits 16-18) with kTexCompare;
// coordinates in texels scaled with kTexUnnormalized. Wraps the state TE lacks, per axis k (s, t, r), the TE clamping
// to the edge: kTexBorder << k mixes the border colour by the filter's weight inside the level (kTexLinear: linear,
// else nearest), kTexGlClamp << k clamps the coordinate to [0, 1] first (GL_CLAMP), kTexMirror << k takes its
// absolute value (mirror-clamp; implicit LODs become TEXLDD with the derivatives of the coordinates). kTexLevels: the
// shader computes the LOD and picks the levels and filters (border colour with mipmaps or minification and
// magnification filters that differ), fetching each level with TEXLDL; kTexLinear is then the magnification filter,
// kTexMinLinear the minification one, kTexMipLinear blends two levels
constexpr uint32_t kTexLevels = 1u << 29, kTexMinLinear = 1u << 30, kTexMipLinear = 1u << 31;
constexpr uint32_t kTexSwizzle = 1u << 12, kTexHwCompare = 1u << 13, kTexCompare = 1u << 14, kTexUnnormalized = 1u << 15;
constexpr uint32_t kTexBorder = 1u << 19, kTexGlClamp = 1u << 22, kTexMirror = 1u << 25, kTexLinear = 1u << 28;
constexpr uint32_t kTexWraps = 0x1ffu << 19;
constexpr uint32_t tex_swizzle(const uint8_t s[4]) {
    return kTexSwizzle | s[0] | uint32_t{s[1]} << 3 | uint32_t{s[2]} << 6 | uint32_t{s[3]} << 9;
}

// nullptr when done, else why the module does not compile for these cores
const char* cg_compile(const ShaderLimits& lim, const gpu::shader::Module& m, Shader& out, const CgOptions& opt = {});

} // namespace fb::viv
