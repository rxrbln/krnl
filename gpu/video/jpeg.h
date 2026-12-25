// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Baseline sequential JPEG. Each MJPEG frame supplies its own tables and
// one interleaved scan. Entropy decoding is performed by the JPEG engine.
#pragma once
#include "abi/jpeg.h"
#include "video/frame.h"

namespace gpu::video {
bool parse_jpeg(const uint8_t* data, uint32_t size, FrameInfo& out);
} // namespace gpu::video
