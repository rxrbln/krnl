// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Kaby Lake MFX AVC VLD, progressive short format. Field definitions:
// Intel media-driver mhw_vdbox_mfx_hwcmd_g9_kbl.h and mhw_vdbox_mfx_g9_X.h.
#pragma once
#include "video/h264.h"

namespace fb::gen8::avc {
using gpu::video::H264;
constexpr uint32_t bitstream = 0;
constexpr uint32_t slots = gpu::video::max_h264_refs + 1;
constexpr uint32_t page(uint32_t n) { return (n + 4095) & ~4095u; }
constexpr uint32_t pitch(const H264& h) { return (h.width + 127) & ~127u; }
constexpr uint32_t uv_offset(const H264& h) { return pitch(h) * ((h.height + 31) & ~31u); }
constexpr uint32_t image(const H264& h) { return uv_offset(h) + pitch(h) * ((h.height / 2 + 31) & ~31u); }
// One cache line per macroblock column, multiplied by each row store's depth.
constexpr uint32_t row(const H264& h) { return page(h.width * 4); }
constexpr uint32_t scratch = bitstream + gpu::video::max_access_unit + 4096;
constexpr uint32_t surface(const H264& h, unsigned slot) { return scratch + 9 * row(h) + slot * image(h); }
// Two cache lines per macroblock for temporal direct motion vectors.
constexpr uint32_t mv(const H264& h, unsigned slot) { return surface(h, slots) + slot * page(h.width * h.height / 2); }
constexpr uint32_t bytes(const H264& h) { return mv(h, slots); }

// Caller serializes jobs in this session and supplies page-aligned PPGTT
// storage. data points at the first three-byte Annex B prefix, after SPS/PPS.
unsigned build(uint32_t* dst, unsigned capacity, uint32_t base, const gpu::video::Picture& pic,
               const H264& prev, const uint8_t* data);
} // namespace fb::gen8::avc
