// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// VCN3 HEVC decode ABI, rvcn_dec_message_hevc_t in AMD ac_vcn_dec.h.
#pragma once
#include "rdna_vcn_packets.h"
#include "video/hevc.h"

namespace fb::rdna::vcn {
struct HevcParams {
    uint32_t sps, pps;
    uint8_t chroma, luma_depth, chroma_depth, poc_bits;
    uint8_t buffering, min_cb, diff_cb, min_tb;
    uint8_t diff_tb, inter_depth, intra_depth, pcm[4], extra_bits;
    uint8_t short_sets, long_refs, l0, l1;
    int8_t cb, cr, beta, tc;
    uint8_t qp_depth, columns, rows, parallel_merge;
    uint16_t column_width[19], row_height[21];
    int8_t qp;
    uint8_t delta_pocs, current, reserved;
    int32_t poc;
    uint8_t slots[16];
    int32_t orders[16];
    uint8_t before[8], after[8], long_term[8], scaling_dc[8];
    uint8_t highest_tid, non_reference, p010_mode, msb_mode, luma_10to8, chroma_10to8, reserved2[2];
    uint8_t direct[2][15], padding[2];
    uint32_t rps_bits;
    uint8_t reserved3[16];
};
static_assert(sizeof(HevcParams) == 296 && __builtin_offsetof(HevcParams, rps_bits) == 276);

struct HevcMessage {
    Header header;
    Index codec;
    Decode decode;
    HevcParams hevc;
};

static_assert(sizeof(HevcMessage) <= ib);
static_assert(gpu::video::max_hevc_refs == references);

HevcMessage hevc_picture(uint32_t handle, uint32_t seq, const gpu::video::Hevc& h,
                         const gpu::video::Hevc&, uint32_t bytes);
} // namespace fb::rdna::vcn
