// VideoCore IV texture and render target formats
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/pipe.h"

namespace fb::vc4 {

// Texture data types (reference guide page 42)
enum class TexType : uint8_t { kRgba8888 = 0, kRgbx8888 = 1, kRgba4444 = 2, kRgba5551 = 3, kRgb565 = 4, kLuminance = 5, kAlpha = 6, kLumAlpha = 7 };

struct Format {
    uint8_t cpp = 0;       // bytes of a texel in GPU memory, 0: not a format of the hardware
    TexType type = TexType::kRgba8888;
    uint8_t swizzle[4] = {0, 1, 2, 3}; // byte of the TMU's 8888 word for each component, 4: zero, 5: one
    bool target = false;   // the tile buffer stores it
    uint8_t red_byte = 0;  // of the target's word
    bool alpha = false;    // the target has alpha
    bool zs = false;       // Z24 in the upper bits, stencil in the lower byte
    bool srgb = false;     // decoded in the shader
    enum Convert : uint8_t { kNone, kRotate5551, kZ24S8, kZ16 } convert = kNone; // of texels the CPU reads and writes
    bool ok() const { return cpp != 0; }
};

// After Mesa src/gallium/drivers/vc4/vc4_formats.c:71 vc4_format_table, whose components X - W are bytes 0 - 3
constexpr Format format(abi::PipeFmt f) {
    using F = abi::PipeFmt;
    switch (f) {
    case F::kR8G8B8A8Unorm: return {4, TexType::kRgba8888, {0, 1, 2, 3}, true, 0, true};
    case F::kB8G8R8A8Unorm: return {4, TexType::kRgba8888, {2, 1, 0, 3}, true, 2, true};
    case F::kR8G8B8A8Srgb: return {4, TexType::kRgba8888, {0, 1, 2, 3}, false, 0, true, false, true};
    case F::kB8G8R8A8Srgb: return {4, TexType::kRgba8888, {2, 1, 0, 3}, false, 2, true, false, true};
    case F::kB5G6R5Unorm: return {2, TexType::kRgb565, {0, 1, 2, 5}, true, 0, false};
    case F::kB4G4R4A4Unorm: return {2, TexType::kRgba4444, {1, 2, 3, 0}};
    case F::kB5G5R5A1Unorm: return {2, TexType::kRgba5551, {0, 1, 2, 3}, false, 0, false, false, false, Format::kRotate5551};
    case F::kR8Unorm: return {1, TexType::kAlpha, {3, 4, 4, 5}};
    case F::kR8G8Unorm: return {2, TexType::kLumAlpha, {0, 3, 4, 5}};
    case F::kZ24UnormS8Uint: return {4, TexType::kRgba8888, {0, 4, 4, 5}, false, 0, false, true, false, Format::kZ24S8};
    case F::kZ16Unorm: return {4, TexType::kRgba8888, {0, 4, 4, 5}, false, 0, false, true, false, Format::kZ16};
    default: return {};
    }
}

} // namespace fb::vc4
