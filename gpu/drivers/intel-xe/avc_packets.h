// Intel Gen12/Xe VDBOX/MFX AVC short-format decode commands
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/intel-common/avc_layout.h"
#include "drivers/intel-common/avc_packets.h"

namespace fb::xe::avc {
using namespace fb::intel::avc;

inline unsigned build(uint32_t* dst, unsigned capacity, uint32_t base, const gpu::video::Picture& pic,
                      const H264& prev, const uint8_t* data) {
    return build_packets<false>(dst, capacity, base, pic, prev, data);
}
} // namespace fb::xe::avc
