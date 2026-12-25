// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include <stdint.h>

namespace abi {
// Native packed readback. Planar formats use the same byte pitch for all
// planes. YUV444 and YUV440 use separate Y, Cb, Cr planes in that order.
enum class VideoFormat : uint32_t { NV12, P010, Y8, YUYV, YUV444, YUV440 };

// One independently decodable H.264 picture. Tightly packed NV12 is followed
// by space for Annex B headers and slices in the same client-owned mapping.
constexpr uint32_t kAvcOutputBytes = 4u << 20;
constexpr uint32_t avc_input_bytes(uint32_t width, uint32_t height) {
    if (!width || width > 1920 || (width & 15) || height < 16 || height > 1088 || (height & 1)) return 0;
    return width * height * 3 / 2;
}
} // namespace abi
