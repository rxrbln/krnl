// Haswell GT2 AVC short-format decode commands
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once
#include "drivers/intel-common/avc_layout.h"

namespace fb::gen6::avc {
using namespace fb::intel::avc;

// Caller serializes jobs in this session and supplies page-aligned GGTT
// storage. data points at the first three-byte Annex B prefix, after SPS/PPS.
unsigned build(uint32_t* dst, unsigned capacity, uint32_t base, const gpu::video::Picture& pic,
               const H264& prev, const uint8_t* data);
} // namespace fb::gen6::avc
