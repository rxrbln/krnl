// Block codec: BC1 - BC3 (S3TC DXT1/3/5), BC4 and BC5 (RGTC), BC6H and BC7 (BPTC), ETC2 and EAC
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stdint.h>

#include "abi/drm.h"

namespace gpu::bc {

// Bytes of a 4x4 block, 0 for other formats
constexpr uint32_t block_bytes(abi::PipeFmt f) {
    switch (f) {
    case abi::PipeFmt::kBc1Unorm: case abi::PipeFmt::kBc1Srgb: case abi::PipeFmt::kBc4Unorm: case abi::PipeFmt::kBc4Snorm:
    case abi::PipeFmt::kEtc2Rgb8Unorm: case abi::PipeFmt::kEtc2Rgb8Srgb: case abi::PipeFmt::kEtc2Rgb8A1Unorm: case abi::PipeFmt::kEtc2Rgb8A1Srgb:
    case abi::PipeFmt::kEacR11Unorm: case abi::PipeFmt::kEacR11Snorm: return 8u;
    case abi::PipeFmt::kBc5Unorm: case abi::PipeFmt::kBc5Snorm:
    case abi::PipeFmt::kBc6hUfloat: case abi::PipeFmt::kBc6hSfloat: case abi::PipeFmt::kBc7Unorm: case abi::PipeFmt::kBc7Srgb:
    case abi::PipeFmt::kBc2Unorm: case abi::PipeFmt::kBc3Unorm: case abi::PipeFmt::kBc2Srgb: case abi::PipeFmt::kBc3Srgb:
    case abi::PipeFmt::kEtc2Rgba8Unorm: case abi::PipeFmt::kEtc2Rgba8Srgb: case abi::PipeFmt::kEacRg11Unorm: case abi::PipeFmt::kEacRg11Snorm: return 16u;
    default: return 0u;
    }
}

// Format of the same blocks without the sRGB encoding; the codec works on stored values
constexpr abi::PipeFmt linear_fmt(abi::PipeFmt f) {
    return f == abi::PipeFmt::kBc1Srgb ? abi::PipeFmt::kBc1Unorm : f == abi::PipeFmt::kBc2Srgb ? abi::PipeFmt::kBc2Unorm
         : f == abi::PipeFmt::kBc3Srgb ? abi::PipeFmt::kBc3Unorm : f == abi::PipeFmt::kBc7Srgb ? abi::PipeFmt::kBc7Unorm
         : f == abi::PipeFmt::kEtc2Rgb8Srgb ? abi::PipeFmt::kEtc2Rgb8Unorm : f == abi::PipeFmt::kEtc2Rgb8A1Srgb ? abi::PipeFmt::kEtc2Rgb8A1Unorm
         : f == abi::PipeFmt::kEtc2Rgba8Srgb ? abi::PipeFmt::kEtc2Rgba8Unorm : f;
}

constexpr bool is_etc2(abi::PipeFmt f) { return f >= abi::PipeFmt::kEtc2Rgb8Unorm && f <= abi::PipeFmt::kEacRg11Snorm; }
constexpr bool is_eac(abi::PipeFmt f) { return f >= abi::PipeFmt::kEacR11Unorm && f <= abi::PipeFmt::kEacRg11Snorm; } // red and green, 11 bits
constexpr bool eac_signed(abi::PipeFmt f) { return f == abi::PipeFmt::kEacR11Snorm || f == abi::PipeFmt::kEacRg11Snorm; }

constexpr bool is_signed(abi::PipeFmt f) { return f == abi::PipeFmt::kBc4Snorm || f == abi::PipeFmt::kBc5Snorm || eac_signed(f); }

// BC6H and EAC texels take more than 8 bits a component: the codec handles them as half floats
constexpr bool is_wide(abi::PipeFmt f) { return f == abi::PipeFmt::kBc6hUfloat || f == abi::PipeFmt::kBc6hSfloat || is_eac(f); }

// All but the wide ones: 16 texels in row order as R, G, B, A bytes; components of signed formats are stored plus 128
void decode(abi::PipeFmt f, const uint8_t* block, uint8_t rgba[64]);

// punch: BC1 stores alpha below 128 as transparent black, otherwise it ignores alpha
void encode(abi::PipeFmt f, const uint8_t rgba[64], bool punch, uint8_t* block);

// Wide formats: 16 texels as R, G, B half floats
void decode_float(abi::PipeFmt f, const uint8_t* block, uint16_t rgb[48]);
void encode_float(abi::PipeFmt f, const uint16_t rgb[48], uint8_t* block);

} // namespace gpu::bc
