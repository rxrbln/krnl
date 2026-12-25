// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "abi/video.h"

namespace gpu::video {
inline constexpr uint8_t avc_aud[] = {0, 0, 0, 1, 9, 0x10}; // primary_pic_type I

// Parameter sets for progressive, single-slice independent IDRs. Both the
// frame number and POC LSB in the matching slice header occupy four bits.
unsigned avc_headers(uint8_t* dst, unsigned capacity, unsigned width, unsigned height, bool cabac);
} // namespace gpu::video
