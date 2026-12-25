// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "drivers/intel-common/render.h"
#include "avc_packets.h"
#include "video/decode.h"
#include "video/nv12.h"

namespace fb::gen8 {

// Y tiles are 128 x 32 bytes. A run of 16 bytes advances one column
// (512 bytes), and every eight columns advance to the next tile.
bool video_shader(gpu::shader::Module& m);

bool video_present(Device& d, HwShader*& cs, bool& reading, uint64_t src, gpu::video::Output out,
                   const gpu::video::H264& layout, const gpu::video::FrameInfo& h);

} // namespace fb::gen8
