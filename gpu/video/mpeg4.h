// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// MPEG-4 Part 2 (ISO/IEC 14496-2) and Short Video Header (H.263) access unit parser.
#pragma once

#include "video/frame.h"

namespace gpu::video {

struct Mpeg4 : FrameInfo {
    // VOL parameters
    uint32_t profile = 0; // 0=Simple, 2=ASP
    uint32_t vop_width = 0, vop_height = 0;
    uint32_t time_inc_res = 0;
    uint32_t quant_precision = 5;
    uint32_t sprite_enable = 0; // 0=none, 1=static, 2=GMC
    uint32_t sprite_warping_points = 0;
    uint32_t sprite_warping_accuracy = 0;
    bool short_video_header = false;
    bool interlaced = false;
    bool obmc_disable = true;
    bool quant_type = false; // 0=H.263, 1=MPEG
    bool quarter_sample = false;
    bool resync_marker_disable = true;
    bool data_partitioned = false;
    bool reversible_vlc = false;
    bool has_vol = false;

    // VOP parameters
    uint32_t vop_coding_type = 0; // 0=I, 1=P, 2=B, 3=S
    uint32_t bwd_ref_coding_type = 0;
    uint32_t intra_dc_vlc_thr = 0;
    uint32_t vop_quant = 1;
    uint32_t fcode_forward = 1;
    uint32_t fcode_backward = 1;
    uint32_t vop_bit_offset = 0; // bit offset (0..7) within first slice byte
    uint32_t trd = 0, trb = 0;
    bool vop_coded = true;
    bool vop_rounding_type = false;
    bool top_field_first = false;
    bool alternate_vertical_scan = false;

    // Short video header (H.263) fields
    uint32_t num_gobs_in_vop = 0;
    uint32_t num_mbs_in_gob = 0;

    // GMC trajectory
    int16_t sprite_du[4]{};
    int16_t sprite_dv[4]{};

    // Quantization matrices in standard zigzag scan order
    uint8_t intra_matrix[64]{};
    uint8_t non_intra_matrix[64]{};
    bool load_intra_matrix = false;
    bool load_non_intra_matrix = false;

    // Timestamp & reference slot tracking (slots 0..2)
    uint32_t slot = 0;
    uint32_t fwd_slot = 0, bwd_slot = 0;
    bool has_fwd = false, has_bwd = false;
    int64_t time_base = 0;
    int64_t last_time_base = 0;
    int64_t last_non_b_time = 0;
    int64_t prev_non_b_time = 0;
    uint32_t prev_anchor_coding_type = 0;
};

bool parse_mpeg4(const Mpeg4& previous, const uint8_t* data, uint32_t size,
                 Mpeg4& out, uint32_t& offset, uint32_t& bytes, bool& idr);

} // namespace gpu::video
