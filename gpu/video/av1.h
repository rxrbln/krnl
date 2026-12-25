// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Low-overhead AV1, one shown key/inter frame per access unit, Main 8/10-bit 4:2:0 or 8-bit monochrome.
#pragma once
#include "frame.h"

namespace gpu::video {
struct Av1Sequence : FrameInfo {
    bool use_128x128_superblock = false;
    bool enable_filter_intra = false, enable_intra_edge_filter = false;
    bool enable_interintra_compound = false, enable_masked_compound = false;
    bool enable_warped_motion = false, enable_dual_filter = false;
    bool enable_jnt_comp = false, enable_ref_frame_mvs = false, enable_cdef = false;
    uint8_t screen_tools = 0, integer_mv = 0, order_hint_bits = 0;
};
struct Av1 : Av1Sequence {
    uint32_t slot = 0;
    uint8_t frame_type = 0, primary_ref_frame = 7, frame_offset = 0, refresh_frame_flags = 0;
    uint8_t ref_frame_map[8]{}, ref_frame_offset[8]{}, frame_refs[7]{}, ref_frame_sign_bias[7]{};
    bool disable_cdf_update = false, disable_frame_end_update_cdf = false;
    bool allow_screen_content_tools = false, force_integer_mv = false;
    bool allow_high_precision_mv = false, is_motion_mode_switchable = false;
    bool use_ref_frame_mvs = false, allow_warped_motion = false;
    bool mode_ref_delta_enabled = false, mode_ref_delta_update = false;
    bool delta_q_present = false, delta_lf_present = false, delta_lf_multi = false;
    bool reduced_tx_set = false, skip_mode_present = false, coded_lossless = false;
    uint8_t interp_filter = 0, tx_mode = 0, reference_mode = 0;
    uint8_t filter_level[2]{}, filter_level_u = 0, filter_level_v = 0, sharpness_level = 0;
    int8_t ref_deltas[8]{1, 0, 0, 0, -1, 0, -1, -1}, mode_deltas[2]{};
    uint8_t base_qindex = 0, delta_q_res = 0, delta_lf_res = 0;
    int8_t y_dc_delta_q = 0, u_dc_delta_q = 0, u_ac_delta_q = 0;
    uint8_t cdef_damping = 3, cdef_bits = 0, cdef_strengths[8]{}, cdef_uv_strengths[8]{};
    uint32_t tile_offset = 0, tile_size = 0;
};

bool parse_av1(const Av1& previous, const uint8_t* data, uint32_t size,
               Av1& out, uint32_t& offset, uint32_t& bytes, bool& idr);
} // namespace gpu::video
