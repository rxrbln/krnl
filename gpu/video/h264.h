// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Progressive Annex B access units. All offsets are relative
// to a server-owned snapshot. No pointers into mutable client memory persist.
#pragma once
#include "video/frame.h"

namespace gpu::video {
constexpr unsigned max_h264_refs = 6;
struct Reference {
    uint32_t frame = 0, slot = 0;
    int32_t poc = 0;
    bool long_term = false;
};
struct H264 : FrameInfo {
    uint32_t max_refs = 0, num_refs = 0;
    Reference refs[max_h264_refs]{};
    uint32_t l0 = 0, l1 = 0, weighted_bipred = 0;
    bool weighted_pred = false, reference = false;
    bool fixed_frame_rate = false;
    uint32_t profile = 0, level = 0, frame_bits = 0, poc_type = 0, poc_bits = 0;
    uint32_t frame = 0, slot = 0, sps = 0, pps = 0;
    int32_t qp = 0, chroma = 0, second_chroma = 0;
    bool direct = false, cabac = false, deblock = false, constrained = false, transform8 = false;
};
struct Picture {
    H264 state;
    uint32_t offset = 0, size = 0;
    bool idr = false;
};

bool parse(const H264& previous, const uint8_t* data, uint32_t size, Picture& out);
} // namespace gpu::video
