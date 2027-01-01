// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// MPEG-2 (ISO/IEC 13818-2) elementary stream access unit parser.
#pragma once

#include "video/frame.h"

namespace gpu::video {

struct Mpeg2 : FrameInfo {
    uint32_t horizontal_size = 0, vertical_size = 0;
    uint32_t picture_coding_type = 0; // 1=I, 2=P, 3=B
    uint32_t temporal_reference = 0;
    uint32_t f_code = 0; // [0][0]<<12 | [0][1]<<8 | [1][0]<<4 | [1][1]
    uint32_t intra_dc_precision = 0;
    uint32_t picture_structure = 3; // 1=top, 2=bottom, 3=frame
    bool progressive_sequence = true;
    bool low_delay = false;
    bool top_field_first = false;
    bool frame_pred_frame_dct = true;
    bool concealment_motion_vectors = false;
    bool q_scale_type = false;
    bool intra_vlc_format = false;
    bool alternate_scan = false;
    bool is_first_field = true;
    bool has_seq = false;

    // Reference frame slot tracking (slots 0..2: at most 2 active refs + 1 target)
    uint32_t slot = 0;
    uint32_t fwd_slot = 0, bwd_slot = 0;
    bool has_fwd = false, has_bwd = false;
    int32_t gop_poc = 0;
    int32_t max_poc = -1;

    // Quantization matrices in standard zigzag scan order
    uint8_t intra_matrix[64]{};
    uint8_t non_intra_matrix[64]{};
    bool load_intra_matrix = false;
    bool load_non_intra_matrix = false;
};

bool parse_mpeg2(const Mpeg2& previous, const uint8_t* data, uint32_t size,
                 Mpeg2& out, uint32_t& offset, uint32_t& bytes, bool& idr);

} // namespace gpu::video
