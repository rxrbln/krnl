// NVIDIA Turing / Ampere / Ada (SM75 / SM80 / SM86 / SM89) shader compiler: IR to SPH v4 + 128-bit SASS
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/nv-fermi/cg/sm20_cg.h"

namespace fb::tur {

// Driver contract:
//  - c[0] layout: 0x00..0x1f driver constants, 0x20..0x9f bindless texture handles (32 x u32: TIC in 0..19,
//    TSC in 20..31), 0xa0..0x19f storage buffer info, 0x1a0..0x39f image info.
//  - sm (Chip::sm): 75 (TU102..TU117), 80 (GA100), 86 (GA102..GA107), 89 (AD102..AD107).
//  - code = 32 SPH v4 words (128 bytes, graphics; none for compute), followed by 128-bit (16-byte) SM75+
//    SASS instructions with inline 23-bit scheduling control words in bits [127:105].
//  - Graphics shaders sit 0x80-aligned so the SPH v4 occupies [0x00..0x7f] and code begins at 0x80; compute
//    programs sit 0x80-aligned with no SPH. Branches are relative; code is position-independent.
inline constexpr uint32_t kTurTexHandles = 0x20, kTurMaxTex = 32;
inline constexpr uint32_t kTurBufInfo = kTurTexHandles + 4 * kTurMaxTex;                              // 0xa0
inline constexpr uint32_t kTurImgInfo = kTurBufInfo + 16 * nvf::kSm20MaxBufs;                         // 0x1a0
inline constexpr uint32_t kTurAuxBytes = kTurImgInfo + nvf::kSm20ImgInfoStride * nvf::kSm20MaxImages; // 0x3a0
static_assert(kTurBufInfo / 4 <= 0x80 && kTurAuxBytes % 16 == 0);

// Compiles a validated gpu::shader::Module for SM 75, 80, 86, or 89; on failure *err explains the reason.
bool tur_compile(const gpu::shader::Module& m, unsigned sm, const nvf::Sm20Options& o, nvf::Sm20Program& p,
                 const char** err);

} // namespace fb::tur
