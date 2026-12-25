// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Navi 23 AV1 Main, VCN3 ABI documented in AMD's ac_vcn_dec.h.
#pragma once
#include "rdna_vcn_packets.h"
#include "video/av1.h"

namespace fb::rdna::vcn {
void seed_av1(uint8_t* hardware);

struct Av1Codec {
    uint32_t flags, frame_id, frame_offset;
    uint8_t profile, annexb, frame_type, primary_ref_frame, curr_pic_idx;
    uint8_t sb_size, interp_filter, filter_level[2], filter_level_u, filter_level_v, sharpness;
    int8_t ref_deltas[8], mode_deltas[2];
    uint8_t base_qindex;
    int8_t y_dc, u_dc, v_dc, u_ac, v_ac, qm_y, qm_u, qm_v, delta_q_res, delta_lf_res;
    uint8_t tile_cols, tile_rows, tx_mode, reference_mode, chroma_format;
    uint32_t tile_size_bytes, context_update_tile_id, tile_col_start_sb[65], tile_row_start_sb[65];
    uint32_t max_width, max_height, width, height, upscaled_width;
    uint8_t superres_denom, order_hint_bits, ref_frame_map[8];
    uint32_t ref_frame_offset[8];
    uint8_t frame_refs[7], ref_frame_sign_bias[7], luma_depth, chroma_depth;
    int32_t feature_data[8][8];
    uint8_t feature_mask[8], cdef_damping, cdef_bits;
    uint16_t cdef_strengths[16], cdef_uv_strengths[16];
    uint8_t restoration_type[3], restoration_size[3], p010_mode, msb_mode, luma_10to8, chroma_10to8;
    uint8_t preskip_segid, last_active_segid, seg_lossless_flag, coded_lossless;
    uint16_t film_grain[83];
    uint32_t uncompressed_header_size;
    struct Motion {
        uint32_t type;
        int32_t matrix[8];
        int16_t shear[4];
    } global_motion[8];
    struct Tile { uint32_t offset, size; } tile_info[256];
    uint8_t reserved[3];
    uint32_t intrabc_workaround;
};
static_assert(sizeof(Av1Codec) == 3584 && __builtin_offsetof(Av1Codec, tile_info) == 1528);

struct Av1Message {
    Header header;
    Index codec;
    Decode decode;
    Av1Codec av1;
};
static_assert(sizeof(Av1Message) <= ib);
// PROB_TBL_BUFFER holds a 256-byte segment table and 20 KiB of film grain data.
// Both stay zero for the supported streams.
static_assert(scaling + 256 + 20 * 1024 <= bitstream);

Av1Message av1_picture(uint32_t handle, uint32_t seq, const gpu::video::Av1& h,
                       const gpu::video::Av1&, uint32_t bytes);
} // namespace fb::rdna::vcn
