// Software pipeline texture sampling for the shader interpreter
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/pipe.h"
#include "core/shader/interp.h"
#include "core/shader/vec.h"

namespace gpu::sw {

constexpr uint32_t kTexMaxLevels = 33; // 32-bit extents have at most 33 mip levels

struct TexLevel {
    uint64_t off, slice; // byte offset of the level, bytes per layer / 3D slice
    uint32_t w, h, d;    // d: 3D depth of the level or layer count
    uint32_t pitch;      // bytes per texel row or 4x4 block row
    bool ok;             // level data lies inside the texture memory range
};

struct TexUnit;
using TexLevelFn = void (*)(const TexUnit& u, uint32_t level, const float c[3], const int8_t off[3], uint32_t layer,
                            bool linear, float ref, float out[4]);
using TexFetchFn = void (*)(const TexUnit& u, const TexLevel& lv, uint32_t x, uint32_t y, uint32_t layer, float out[4]);
// Raw (sign-extended) components of integer formats
using TexFetchIFn = void (*)(const TexUnit& u, const TexLevel& lv, uint32_t x, uint32_t y, uint32_t layer, uint32_t out[4]);

// Implicit-LOD lookup of a 2x2 quad in one 2D level, coordinates in texels; the four components per lane
using TexQuadFn = void (*)(const TexUnit& u, uint32_t level, VF x, VF y, bool linear, VF out[4]);

struct TexUnit {
    bool ok;
    const uint8_t* base;
    pipe::Texture tex;
    pipe::Sampler samp;
    uint32_t levels, base_level, last_level;
    uint32_t dims; // addressing dimensions of the texture: 1, 2 or 3
    abi::PipeWrap wrap[3];
    bool compare;
    bool cube; // seamless: texels past a face edge come from the adjacent face
    TexLevelFn sample;
    TexFetchFn fetch;
    TexQuadFn quad;      // null if lanes have to be sampled one by one
    TexFetchIFn fetch_i; // integer formats only, sampled without filtering
    TexLevel lv[kTexMaxLevels];
};

// Per-stage sampling state; units are set up lazily from the bindings on first use in a draw.
struct TexStage {
    const uint8_t* vram;
    uint64_t vram_size;
    const pipe::TexBinding* binds; // pipe::State::tex[stage]
    uint32_t ready;
    TexUnit unit[pipe::kMaxUnits];
};

void tex_stage_init(TexStage& ts, const uint8_t* vram, uint64_t vram_size, const pipe::TexBinding* binds);
void tex_sample(void* stage, const shader::interp::TexReq& req); // shader::interp::TexFn

} // namespace gpu::sw
