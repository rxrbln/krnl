// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "rdna_av1.h"

namespace fb::rdna::vcn {
Av1Message av1_picture(uint32_t handle, uint32_t seq, const gpu::video::Av1& h,
                       const gpu::video::Av1&, uint32_t bytes) {
    Av1Message m{};
    m.header = {40, sizeof(m), 2, 1, handle, seq, {2, 56, sizeof(m.decode), 0}};
    m.codec = {0x11, 56 + sizeof(m.decode), sizeof(m.av1), 0};
    m.decode = common_decode(0x13, h, bytes);
    auto& a = m.av1;
    const bool monochrome = h.format == gpu::video::Format::Y8;
    a.flags = 1u | (h.disable_cdf_update << 1) | (!h.disable_frame_end_update_cdf << 2) |
              (h.allow_high_precision_mv << 5) | (monochrome << 6) | (h.skip_mode_present << 7) |
              (h.enable_filter_intra << 9) | (h.enable_intra_edge_filter << 10) |
              (h.enable_interintra_compound << 11) | (h.enable_masked_compound << 12) |
              (h.allow_warped_motion << 13) | (h.enable_dual_filter << 14) |
              ((h.order_hint_bits != 0) << 15) | (h.enable_jnt_comp << 16) |
              (h.use_ref_frame_mvs << 17) | (h.allow_screen_content_tools << 18) |
              (h.force_integer_mv << 19) | (h.mode_ref_delta_enabled << 20) |
              (h.mode_ref_delta_update << 21) | (h.delta_q_present << 22) |
              (h.delta_lf_present << 23) | (h.reduced_tx_set << 24) |
              (h.delta_lf_multi << 28) | (h.is_motion_mode_switchable << 29) |
              (!h.refresh_frame_flags << 30) | (uint32_t(!h.enable_ref_frame_mvs) << 31);
    a.frame_offset = h.frame_offset;
    a.frame_type = h.frame_type;
    a.primary_ref_frame = h.primary_ref_frame;
    a.curr_pic_idx = h.slot;
    a.sb_size = h.use_128x128_superblock;
    a.interp_filter = h.interp_filter;
    for (unsigned i = 0; i < 2; ++i) {
        a.filter_level[i] = h.filter_level[i];
        a.mode_deltas[i] = h.mode_deltas[i];
    }
    a.filter_level_u = h.filter_level_u;
    a.filter_level_v = h.filter_level_v;
    a.sharpness = h.sharpness_level;
    a.base_qindex = h.base_qindex;
    a.y_dc = h.y_dc_delta_q;
    a.u_dc = a.v_dc = h.u_dc_delta_q;
    a.u_ac = a.v_ac = h.u_ac_delta_q;
    a.qm_y = a.qm_u = a.qm_v = -1;
    a.delta_q_res = 1 << h.delta_q_res;
    a.delta_lf_res = 1 << h.delta_lf_res;
    a.tile_cols = a.tile_rows = 1;
    a.tx_mode = h.tx_mode;
    a.reference_mode = h.reference_mode ? 2 : 0;
    a.chroma_format = monochrome ? 0 : 1;
    a.luma_depth = a.chroma_depth = h.ten_bit ? 2 : 0;
    a.p010_mode = a.msb_mode = h.ten_bit;
    a.tile_size_bytes = 0xff;
    const unsigned sb = h.use_128x128_superblock ? 128 : 64;
    a.tile_col_start_sb[1] = (h.width + sb - 1) / sb;
    a.tile_row_start_sb[1] = (h.height + sb - 1) / sb;
    a.max_width = a.width = a.upscaled_width = h.width;
    a.max_height = a.height = h.height;
    a.superres_denom = 8;
    a.order_hint_bits = h.order_hint_bits;

    // Firmware needs all eight physical slots other than the destination.
    // Several logical AV1 references may point to a single physical picture.
    for (unsigned i = 0; i < 8; ++i) {
        a.ref_frame_map[i] = i + (i >= h.slot);
        a.ref_deltas[i] = h.ref_deltas[i];
        a.global_motion[i].matrix[2] = a.global_motion[i].matrix[5] = 1 << 16;
        a.cdef_strengths[i] = h.cdef_strengths[i];
        a.cdef_uv_strengths[i] = h.cdef_uv_strengths[i];
    }
    for (unsigned i = 0; i < 7; ++i) {
        a.frame_refs[i] = h.frame_type ? h.ref_frame_map[h.frame_refs[i]] : 0x7f;
        a.ref_frame_sign_bias[i] = h.ref_frame_sign_bias[i];
    }
    a.coded_lossless = h.coded_lossless;
    a.seg_lossless_flag = h.coded_lossless ? 0xff : 0;
    a.cdef_damping = h.cdef_damping;
    a.cdef_bits = h.cdef_bits;
    a.tile_info[0] = {h.tile_offset, h.tile_size};
    return m;
}
} // namespace fb::rdna::vcn
