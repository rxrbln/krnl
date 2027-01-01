// Intel Poulsbo MSVDX prepacked VLC tables for MPEG-2, MPEG-4/H.263, and VC-1/WMV9.
//
// Extracted 1:1 from intel-poulsbo/driver/va/{psb_MPEG2.c,psb_MPEG4.c,vc1_vlc.c,vc1_idx.c}.
//
// Copyright (c) 2007 Intel Corporation. All Rights Reserved.
// Copyright (c) Imagination Technologies Limited, UK
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only AND MIT

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace fb::poulsbo {

constexpr uint32_t kMpeg2VlcTableCount = 382u;
constexpr uint32_t kMpeg4VlcTableCount = 967u;
constexpr uint32_t kVc1VlcTableCount   = 7045u;
constexpr uint32_t kVc1VlcIndexCount   = 83u;

extern const uint16_t kMpeg2VlcTableData[kMpeg2VlcTableCount];
extern const uint16_t kMpeg4VlcTableData[kMpeg4VlcTableCount];
extern const uint16_t kVc1VlcTableData[kVc1VlcTableCount];
// Packed as (initial_opcode << 28) | (initial_width << 25) | (length << 16) | start_addr
extern const uint32_t kVc1VlcIndexData[kVc1VlcIndexCount];

} // namespace fb::poulsbo
