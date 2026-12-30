// NVIDIA Maxwell / Pascal (SM50 / SM52 / SM60 / SM61) shader compiler: IR to SPH v3 + 3-insn scheduled SASS
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/nv-fermi/cg/sm20_cg.h"

namespace fb::max {

// Driver contract:
//  - c[0] layout matches Kepler (nv-kepler/cg/kep_cg.h): 0x00..0x1f driver constants, 0x20..0x9f bindless texture
//    handles (32 x u32: TIC in 0..19, TSC in 20..31), 0xa0..0x19f storage buffer info, 0x1a0..0x39f image info.
//  - sm (Chip::sm): 50 (GM107/GM108), 52 (GM200/GM204/GM206), 60 (GP100), 61 (GP102/GP104/GP106/GP107/GP108).
//  - code = 20 SPH v3 words (graphics; none for compute), followed by 32-byte bundles: one 64-bit scheduling
//    control word (3 x 21-bit slots) and three 64-bit SM50/SM52/SM61 SASS instructions.
//  - Graphics shaders sit at SP_START_ID = 0x30 modulo 0x80 so the first bundle starts 0x80-aligned; compute
//    programs start 0x80-aligned (no SPH). Branches are relative; code is position-independent.
inline constexpr uint32_t kMaxTexHandles = 0x20, kMaxMaxTex = 32;
inline constexpr uint32_t kMaxBufInfo = kMaxTexHandles + 4 * kMaxMaxTex;                                 // 0xa0
inline constexpr uint32_t kMaxImgInfo = kMaxBufInfo + 16 * nvf::kSm20MaxBufs;                            // 0x1a0
inline constexpr uint32_t kMaxAuxBytes = kMaxImgInfo + nvf::kSm20ImgInfoStride * nvf::kSm20MaxImages;    // 0x3a0
static_assert(kMaxBufInfo / 4 <= 0x80 && kMaxAuxBytes % 16 == 0);

// Compiles a validated gpu::shader::Module for SM 50, 52, 60, or 61; on failure *err explains the reason.
bool max_compile(const gpu::shader::Module& m, unsigned sm, const nvf::Sm20Options& o, nvf::Sm20Program& p,
                 const char** err);

} // namespace fb::max
