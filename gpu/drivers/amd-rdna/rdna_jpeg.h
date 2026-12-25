// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "video/frame.h"

namespace fb::rdna {
struct Device;
struct JpegEngine {
    uint32_t stage = 0, base = 0, tail = 0;
};
bool jpeg_start(Device&);
bool jpeg_submit(Device&, uint32_t page, uint32_t seq, uint32_t bytes, const gpu::video::FrameInfo&);
} // namespace fb::rdna
