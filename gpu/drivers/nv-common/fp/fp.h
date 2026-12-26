// NV30 / NV40 fragment program compiler: krnl shader IR to fragment programs of GeForce FX, GeForce 6/7 and RSX
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "core/shader/ir.h"
#include "core/vec.h"

// Fragment programs live in video memory: 128-bit instructions, each one with a constant source followed by that
// constant. Uniforms are patched into those slots by the driver before upload. There are no integers: integer IR
// values are kept as floats, booleans as 1.0 / 0.0. Colour results go to half registers H0, H4, H6, H8 (R0, R2, R3,
// R4), depth to R1.z (nouveau nvfx_fragprog.c:151-180, RPCS3 FragmentProgramDecompiler.cpp:20-75).
// NV4x runs if/else with IFE and loops with REP / BRK; NV3x has no flow control: if/else is predicated and loops
// are refused. return and continue are flags that predicate the writes after them.
namespace fb::nv::fp {

enum class Isa : uint8_t { kNv30, kNv40 };

struct Target {
    Isa isa;
    uint32_t slots;     // instruction slots, inline constants included
    uint8_t temps;      // fp32 registers
    uint8_t targets;    // colour results
    uint8_t texcoords;  // texcoord inputs
    bool branches;      // IFE, REP, BRK
    bool facing;        // FACING input
};
// Slots: 4096 as nouveau nv30_screen.c (PIPE_SHADER_CAP_MAX_INSTRUCTIONS); temps: 32 as its MAX_TEMPS;
// NV3x: two colour results (nvfx_fragprog.c:961), 8 texcoords, no FACING (nvfx_shader.h:201)
inline constexpr Target kNv40{Isa::kNv40, 4096, 32, 4, 10, true, true};
inline constexpr Target kNv30{Isa::kNv30, 4096, 32, 2, 8, false, false};

constexpr uint32_t kRepCount = 255; // iterations of a loop: the 8-bit REP count
constexpr uint8_t kNoTexcoord = 0xff;

// Colour target that stores other channels than the program writes: R8 as B8, RG8 as G8B8 (RSX, rsx-3d-features.md)
enum class Remap : uint8_t { kNone, kRtoB, kRGtoGB };

// Pipeline state a program variant depends on
// A depth buffer read as bytes (native depth formats return 0 without a comparison on the RSX): Z24S8 through
// A8R8G8B8, Z16 through A8L8, the depth rebuilt in the program, bilinear by four taps, then the view swizzle;
// kZ16X16: Z16 through X16, the depth in y as the unit filters it (RSX)
enum class ZKind : uint8_t { kNone, kZ24, kZ16, kZ16X16 };
struct ZRead {
    ZKind kind = ZKind::kNone;
    bool linear = false;
    bool texels = false;           // the hardware takes texel coordinates (rectangle codes)
    uint8_t swz[4] = {0, 1, 2, 3}; // of (depth, 0, 0, 1); 4 / 5 the constants 0 / 1
    bool operator==(const ZRead& o) const {
        return kind == o.kind && linear == o.linear && texels == o.texels && swz[0] == o.swz[0] && swz[1] == o.swz[1] &&
               swz[2] == o.swz[2] && swz[3] == o.swz[3];
    }
};

// The texel result swizzled in the program: 0-3 its components, 4 / 5 the constants 0 / 1 (RSX identity remap)
struct TexSwz {
    uint8_t s[4] = {0, 1, 2, 3};
    bool identity() const { return s[0] == 0 && s[1] == 1 && s[2] == 2 && s[3] == 3; }
    bool operator==(const TexSwz& o) const { return s[0] == o.s[0] && s[1] == o.s[1] && s[2] == o.s[2] && s[3] == o.s[3]; }
};

// A 32-bit float texture filtered in the program (the unit cannot filter them): nearest taps by TXL at texel centres,
// the LOD from DDX / DDY, the lerps; the unit wraps each tap (GL_CLAMP: the coordinate clamped, taps beyond the border),
// on cube maps the program (wrap, per face)
enum class Wrap : uint8_t { kRepeat, kMirror, kEdge, kBorder, kMirrorEdge };
struct FiltF32 {
    bool on = false;
    uint8_t dims = 2;    // 1-3
    bool texels = false; // rectangle: texel coordinates, one level
    bool min_lin = false, mag_lin = false;
    uint8_t mip = 0;   // 0 none, 1 nearest, 2 linear
    uint8_t clamp = 0; // GL_CLAMP axes
    bool cube = false;
    Wrap wrap[2] = {}; // cube: of s, t (GL_CLAMP: kBorder)
    bool operator==(const FiltF32& o) const {
        return on == o.on && dims == o.dims && texels == o.texels && min_lin == o.min_lin && mag_lin == o.mag_lin && mip == o.mip &&
               clamp == o.clamp && cube == o.cube && wrap[0] == o.wrap[0] && wrap[1] == o.wrap[1];
    }
};

struct Key {
    uint8_t targets = 1;      // bound colour targets: gl_FragColor goes to each
    bool pcoord_flip = false; // point coordinate origin lower left: t = 1 - t of the hardware's upper left one
    Remap remap[4] = {};
    bool fp32_out = false;    // NV4x FP32 targets: colours from R0, R2-R4 with FP_CONTROL 0x40 (H exports are FP16)
    uint16_t unnorm = 0;      // NV3x units of linear textures (rectangle codes): normalized s, t scaled by the size
    ZRead zread[16] = {};     // depth buffers read without comparison, per unit
    TexSwz tswz[16] = {};     // view swizzles the texture unit cannot apply, per unit
    bool ddy_neg = false;     // NV4x ORIGIN_INVERTED: DDY runs against the inverted window y, its source negated
    bool stipple = false;     // the driver's polygon stipple variant of the program (compiled from that module)
    bool point_aa = false;    // the smooth point variant (prim_aa point_aa_fs)
    bool point_ms = false;    // the multisampled round point variant (nv40_pipe.h point_ms_fs)
    FiltF32 f32[16] = {};     // 32-bit float textures filtered in the program, per unit
};

// Uniform component patched into the program: words[word] takes component comp of vec4 index of buffer buf
enum class Conv : uint8_t { kFloat, kInt, kBool }; // as is, i32 to float, non-zero to 1.0
constexpr uint16_t kTexSizeBuf = 0xfff0; // Patch::buf: width, height, 1 / width, 1 / height (comp 0-3) of unit index
constexpr uint16_t kTexLevelBuf = 0xfff1; // base level width, height, depth, last level - base level
constexpr uint16_t kTexLodBuf = 0xfff2;   // sampler LOD bias, min LOD, max LOD, max LOD bias
constexpr uint16_t kTexBorderBuf = 0xfff3; // sampler border colour
constexpr uint16_t kPointSampleBuf = 0xfff4; // the pass's sample offset from the pixel centre (point_ms_fs)
struct Patch {
    uint32_t word = 0;
    uint16_t buf = 0;
    uint32_t index = 0;
    uint8_t comp = 0;
    Conv conv = Conv::kFloat;
};

struct Program {
    gpu::Vec<uint32_t> words; // host order, 4 per slot; gpu_word() gives the memory image
    gpu::Vec<Patch> patches;
    uint32_t control = 0;     // FP_CONTROL
    uint32_t texcoords = 0;   // bit n: texcoord n read
    uint8_t pcoord = kNoTexcoord; // texcoord the point sprite coordinate replaces
    uint16_t units = 0;       // texture units sampled
    uint8_t colors = 0;       // bit n: colour result n written
    bool depth = false, kills = false;
    uint32_t slots() const { return static_cast<uint32_t>(words.size() / 4); }
};

// Fails with a reason in *why for what the hardware cannot run exactly; out is undefined then.
bool compile(const gpu::shader::Module& fs, const Target& t, const Key& k, Program& out, const char** why);

// Word as a 32-bit word of the program's memory: a GPU in big-endian mode (nouveau on big-endian hosts, the RSX)
// fetches the program in 16-bit halves, so the halfwords are swapped (nouveau nv30_fragprog.c:44-58, René Rebe's RSX
// Mesa patch nv30_fragprog_word()); patched constants the same as instructions
constexpr uint32_t gpu_word(uint32_t w, bool big_endian_gpu) { return big_endian_gpu ? w >> 16 | w << 16 : w; }

// Value of a patch for the raw 32-bit uniform component
inline uint32_t patch_value(const Patch& p, uint32_t raw) {
    float f;
    switch (p.conv) {
    case Conv::kInt: f = static_cast<float>(static_cast<int32_t>(raw)); break;
    case Conv::kBool: f = raw ? 1.0f : 0.0f; break;
    default: return raw;
    }
    uint32_t u;
    __builtin_memcpy(&u, &f, 4);
    return u;
}

} // namespace fb::nv::fp
