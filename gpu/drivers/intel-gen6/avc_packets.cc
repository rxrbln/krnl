// Haswell GT2 AVC short-format decode batch
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "avc_packets.h"
#include "drivers/intel-common/avc_packets.h"

namespace fb::gen6::avc {
unsigned build(uint32_t* dst, unsigned capacity, uint32_t base, const gpu::video::Picture& pic,
               const H264& prev, const uint8_t* data) {
    return build_packets<true>(dst, capacity, base, pic, prev, data);
}
} // namespace fb::gen6::avc
