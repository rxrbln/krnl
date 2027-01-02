// VP9 profiles 0 and 2 (10-bit) uncompressed header and reference state
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include "video/frame.h"

namespace gpu::video {
struct Vp9 : FrameInfo {
    bool key_frame = false, intra_only = false, show_frame = false, show_existing = false;
    bool error_resilient = false, high_precision_mv = false, use_prev_mvs = false;
    bool refresh_context = false, parallel_mode = false;
    uint8_t reset_context = 0, context_idx = 0; // as coded, before setup_past_independence
    uint8_t frame_filter = 0, sign_bias[4]{}, refresh_flags = 0;
    // Physical surface IDs. LAST, GOLDEN and ALTREF precede refresh.
    uint8_t refs[3]{}, slot = 0, slots[8]{}, mv_slot = 0;
    uint8_t tile_cols_log2 = 0, tile_rows_log2 = 0;
    uint8_t lf_level = 0, lf_sharpness = 0, base_q = 0;
    int8_t delta_q_y_dc = 0, delta_q_uv_dc = 0, delta_q_uv_ac = 0;
    bool lossless = false, lf_delta_enabled = false;
    int8_t lf_ref_deltas[4]{1, 0, -1, -1}, lf_mode_deltas[2]{};
    bool seg_enabled = false, seg_update_map = false, seg_temporal = false, seg_abs = false;
    uint8_t seg_tree_probs[7]{}, seg_pred_probs[3]{};
    bool seg_feature_enabled[8][4]{};
    int16_t seg_feature_data[8][4]{};
    uint8_t uncompressed_size = 0;
    uint16_t header_size = 0;
};

bool parse_vp9(const Vp9& prev, const uint8_t* data, uint32_t size, Vp9& out);
} // namespace gpu::video
