// Intel Poulsbo MSVDX MPEG-2 command buffer and slice header builder.
//
// Ported 1:1 from intel-poulsbo/driver/va/psb_MPEG2.c and hwdefs/msvdx_vec_mpeg2_reg_io2.h.
// OS- and bus-agnostic so host unit tests can validate complete MSVDX MPEG-2 command streams.
//
// Copyright (c) 2007 Intel Corporation. All Rights Reserved.
// Copyright (c) Imagination Technologies Limited, UK
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only AND MIT

#pragma once

#include "msvdx_h264.h"
#include "msvdx_vlc_tables.h"
#include "video/mpeg2.h"

namespace fb::poulsbo {

// --- MPEG-2 VEC register offsets (relative to kRegMsvdxVecOff = 0x0800) ---
constexpr uint32_t kRegVecMpeg2FePps0  = kRegMsvdxVecOff + 0x060Cu;
constexpr uint32_t kRegVecMpeg2FePps1  = kRegMsvdxVecOff + 0x0610u;
constexpr uint32_t kRegVecMpeg2FeSlice = kRegMsvdxVecOff + 0x0614u;
constexpr uint32_t kRegVecMpeg2BeSps0  = kRegMsvdxVecOff + 0x0650u;
constexpr uint32_t kRegVecMpeg2BeSps1  = kRegMsvdxVecOff + 0x0654u;
constexpr uint32_t kRegVecMpeg2BePps0  = kRegMsvdxVecOff + 0x0658u;
constexpr uint32_t kRegVecMpeg2BePps1  = kRegMsvdxVecOff + 0x065Cu;
constexpr uint32_t kRegVecMpeg2BePps2  = kRegMsvdxVecOff + 0x0660u;
constexpr uint32_t kRegVecMpeg2BeSlice = kRegMsvdxVecOff + 0x0664u;

// Precalculated MPEG-2 VLC table register values (1:1 psb_MPEG2.c)
constexpr uint32_t kMpeg2VlcAddr0   = 0x00006000u;
constexpr uint32_t kMpeg2VlcAddr1   = 0x0003f017u;
constexpr uint32_t kMpeg2VlcAddr2   = 0x000ab0e5u;
constexpr uint32_t kMpeg2VlcAddr3   = 0x0000016eu;
constexpr uint32_t kMpeg2VlcWidth0  = 0x0016c6edu;
constexpr uint32_t kMpeg2VlcOpcode0 = 0x00002805u;

struct MsvdxMpeg2Slice {
    uint32_t slice_vertical_position = 0; // 0-based (slice_start_code - 1)
    uint32_t quantiser_scale_code = 1;    // 1..31
    uint32_t macroblock_offset = 0;       // bit offset from slice start code (00 00 01 xx)
};

// Parse an ISO/IEC 13818-2 slice header starting at `00 00 01 xx` (0x01 <= xx <= 0xAF).
inline bool msvdx_parse_mpeg2_slice_hdr(const uint8_t* slice, uint32_t bytes,
                                        MsvdxMpeg2Slice& out) {
    out = {};
    if (bytes < 5u || slice[0] != 0u || slice[1] != 0u || slice[2] != 1u ||
        slice[3] < 0x01u || slice[3] > 0xAFu) {
        return false;
    }
    out.slice_vertical_position = static_cast<uint32_t>(slice[3]) - 1u;

    uint32_t bit = 32u;
    auto read_bits = [&](uint32_t n) -> uint32_t {
        uint32_t v = 0u;
        while (n--) {
            const uint32_t byte_i = bit >> 3;
            if (byte_i >= bytes) return 0u;
            v = (v << 1) | ((slice[byte_i] >> (7u - (bit & 7u))) & 1u);
            ++bit;
        }
        return v;
    };

    out.quantiser_scale_code = read_bits(5u);
    if (out.quantiser_scale_code == 0u) return false;
    // Both intra_slice_flag=1 (+ 8 bits) and extra_bit_slice=1 (+ 8 bits) consume 9 bits each,
    // terminated by extra_bit_slice=0 (1 bit).
    while ((bit >> 3) < bytes && read_bits(1u)) {
        (void)read_bits(8u);
    }
    if ((bit >> 3) >= bytes) return false;
    out.macroblock_offset = bit;
    return true;
}

struct MsvdxMpeg2Buffers {
    uint32_t vlc_table_va = 0;
    uint32_t target_luma_va = 0;
    uint32_t target_chroma_va = 0;
    uint32_t fwd_luma_va = 0;
    uint32_t fwd_chroma_va = 0;
    uint32_t bwd_luma_va = 0;
    uint32_t bwd_chroma_va = 0;
    uint32_t first_field_coding_type = 0; // coding type of 1st field when decoding 2nd field
};

// Emit one MPEG-2 slice into `cb` and queue its FW_VA_RENDER message (1:1 psb_MPEG2.c).
inline bool msvdx_emit_mpeg2_slice(MsvdxCmdBuf& cb,
                                   const gpu::video::Mpeg2& m,
                                   const MsvdxSurfaceLayout& layout,
                                   const MsvdxMpeg2Buffers& bufs,
                                   const MsvdxMpeg2Slice& s,
                                   uint32_t& prev_slice_vpos,
                                   uint32_t context_id,
                                   uint32_t bitstream_va,
                                   uint32_t bitstream_bytes) {
    if (!cb.has_room_for_msg() || !bitstream_bytes || !m.width || !m.height) return false;

    const uint32_t mb_w = m.width >> 4;
    const uint32_t mb_h = m.height >> 4;
    const uint32_t pic_size = (((m.height - 1u) & 0xfffu) << 12) | ((m.width - 1u) & 0xfffu);
    const uint32_t operating_mode =
        ((layout.stride_mode & 7u) << 24) |
        (1u << 20) | // CODEC_PROFILE = MPEG2 Main
        (3u << 16) | // CODEC_MODE = MPEG2
        (1u << 13) | // ASYNC_MODE = VDMC only
        (1u << 12);  // CHROMA_FORMAT = 4:2:0

    const uint32_t fe_pps0 =
        ((m.alternate_scan ? 1u : 0u) << 9) |
        ((m.q_scale_type ? 1u : 0u) << 8) |
        ((m.intra_dc_precision & 3u) << 6) |
        ((m.top_field_first ? 1u : 0u) << 5) |
        ((m.concealment_motion_vectors ? 1u : 0u) << 4) |
        ((m.frame_pred_frame_dct ? 1u : 0u) << 3) |
        ((m.picture_structure & 3u) << 1) |
        (m.intra_vlc_format ? 1u : 0u);

    const uint32_t fe_pps1 =
        ((m.picture_coding_type & 7u) << 16) |
        (m.f_code & 0xffffu);

    const uint32_t be_sps0 = (mb_w - 1u) & 0x7fu;
    const uint32_t be_sps1 = (mb_h - 1u) & 0x7fu;

    const uint32_t be_pps0 =
        ((m.frame_pred_frame_dct ? 1u : 0u) << 9) |
        ((m.q_scale_type ? 1u : 0u) << 8) |
        ((m.intra_dc_precision & 3u) << 6) |
        ((m.alternate_scan ? 1u : 0u) << 3);

    const uint32_t be_pps1 = m.f_code & 0xffffu;

    const uint32_t be_pps2 =
        ((m.picture_coding_type & 7u) << 4) |
        ((m.top_field_first ? 1u : 0u) << 3) |
        ((m.concealment_motion_vectors ? 1u : 0u) << 2) |
        (m.picture_structure & 3u);

    const uint32_t first_in_row = (prev_slice_vpos != s.slice_vertical_position) ? 1u : 0u;
    const uint32_t fe_slice =
        (first_in_row << 28) |
        ((s.slice_vertical_position & 0x7fu) << 21) |
        ((s.quantiser_scale_code & 0x1fu) << 16);

    uint32_t be_slice =
        (first_in_row << 13) |
        ((s.slice_vertical_position & 0x7fu) << 5) |
        (s.quantiser_scale_code & 0x1fu);
    if (!m.is_first_field) {
        if (m.picture_coding_type == 2u && bufs.first_field_coding_type == 1u) {
            be_slice |= (1u << 15); // BE_IP_PAIR_FLAG
        }
        be_slice |= (1u << 14); // BE_SECOND_FIELD_FLAG
    }

    // 1. FE_state (CMD_HEADER + slice_params placeholder + 2 unused LLDMA slots)
    cb.emit(kCmdHeader);
    uint32_t* p_slice_params = cb.cmd_ptr();
    cb.emit(0u);
    cb.emit(0u);
    cb.emit(0u);

    // 2. VLC tables (psb__MPEG2_write_VLC_tables)
    cb.reg_start();
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVlcTableAddr0 + 0u, kMpeg2VlcAddr0);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVlcTableAddr0 + 4u, kMpeg2VlcAddr1);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVlcTableAddr0 + 8u, kMpeg2VlcAddr2);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVlcTableAddr0 + 12u, kMpeg2VlcAddr3);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVlcTableWidth0, kMpeg2VlcWidth0);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVlcTableOpcode0, kMpeg2VlcOpcode0);
    cb.reg_end();
    cb.lldma_write_cmd(bufs.vlc_table_va, kMpeg2VlcTableCount * sizeof(uint16_t), 0u,
                       MsvdxLldmaKind::kVlcTable);

    // 3. Shift-register bitstream setup + LLDMA (flags = 0, no RBDU unescaping)
    cb.emit(kCmdSrSetup);
    cb.emit(s.macroblock_offset);
    cb.emit(bitstream_bytes);
    cb.lldma_write_cmd(bitstream_va, bitstream_bytes, 0u, MsvdxLldmaKind::kBitstream);

    // 4. Operating mode & target surfaces (psb__MPEG2_set_operating_mode)
    cb.rendec_start();
    cb.rendec_chunk_start(kRegCmdsDisplayPicSize);
    cb.emit(pic_size); // DISPLAY_PICTURE_SIZE
    cb.emit(pic_size); // CODED_PICTURE_SIZE
    cb.emit(operating_mode);
    cb.emit(bufs.target_luma_va);
    cb.emit(bufs.target_chroma_va);
    cb.rendec_chunk_end();
    cb.rendec_end();

    // 5. Reference picture base addresses (psb__MPEG2_set_reference_pictures)
    cb.rendec_start();
    cb.rendec_chunk_start(kRegCmdsRefPicBaseAddrs);
    if (m.picture_coding_type == 1u) {
        cb.emit(0u); cb.emit(0u); cb.emit(0u); cb.emit(0u);
    } else if (m.picture_coding_type == 2u) {
        if (m.is_first_field) {
            cb.emit(bufs.fwd_luma_va); cb.emit(bufs.fwd_chroma_va);
            cb.emit(0u); cb.emit(0u);
        } else {
            cb.emit(bufs.target_luma_va); cb.emit(bufs.target_chroma_va);
            cb.emit(bufs.fwd_luma_va); cb.emit(bufs.fwd_chroma_va);
        }
    } else {
        // B-picture: backward ref at index 0, forward ref at index 1
        cb.emit(bufs.bwd_luma_va); cb.emit(bufs.bwd_chroma_va);
        cb.emit(bufs.fwd_luma_va); cb.emit(bufs.fwd_chroma_va);
    }
    cb.rendec_chunk_end();
    cb.rendec_end();

    // 6. FE & BE picture/slice headers (psb__MPEG2_set_picture_header)
    cb.reg_start();
    cb.reg_set(kMsvdxMtxRegBase + kRegVecMpeg2FePps0, fe_pps0);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecMpeg2FePps1, fe_pps1);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecMpeg2FeSlice, fe_slice);
    cb.reg_end();

    cb.rendec_start();
    cb.rendec_chunk_start(kRegVecMpeg2BeSps0);
    cb.emit(be_sps0);
    cb.emit(be_sps1);
    cb.emit(be_pps0);
    cb.emit(be_pps1);
    cb.emit(be_pps2);
    cb.emit(be_slice);
    cb.rendec_chunk_end();
    cb.rendec_end();
    prev_slice_vpos = s.slice_vertical_position;

    // 7. Slice params (psb__MPEG2_set_slice_params)
    const uint32_t slice_params =
        (((m.picture_structure - 1u) & 3u) << 2) |
        ((m.picture_coding_type == 4u ? 0u : (m.picture_coding_type - 1u)) & 3u);
    cb.rendec_start();
    cb.rendec_chunk_start(kRegCmdsSliceParams);
    cb.emit(slice_params);
    if (cb.ok()) *p_slice_params = slice_params;
    cb.rendec_chunk_end();
    cb.rendec_end();

    // 8. Quantization matrices (psb__MPEG2_write_qmatrices: non-intra at +0, intra at +64)
    cb.rendec_start();
    cb.rendec_chunk_start(kRegMsvdxVecIqramOff);
    for (uint32_t i = 0; i < 64u; i += 4u) {
        const uint32_t w =
            uint32_t{m.non_intra_matrix[kMsvdxScan0[i + 0u]]} |
            (uint32_t{m.non_intra_matrix[kMsvdxScan0[i + 1u]]} << 8) |
            (uint32_t{m.non_intra_matrix[kMsvdxScan0[i + 2u]]} << 16) |
            (uint32_t{m.non_intra_matrix[kMsvdxScan0[i + 3u]]} << 24);
        cb.emit(w);
    }
    for (uint32_t i = 0; i < 64u; i += 4u) {
        const uint32_t w =
            uint32_t{m.intra_matrix[kMsvdxScan0[i + 0u]]} |
            (uint32_t{m.intra_matrix[kMsvdxScan0[i + 1u]]} << 8) |
            (uint32_t{m.intra_matrix[kMsvdxScan0[i + 2u]]} << 16) |
            (uint32_t{m.intra_matrix[kMsvdxScan0[i + 3u]]} << 24);
        cb.emit(w);
    }
    cb.rendec_chunk_end();
    cb.rendec_end();

    // 9. EntDec FE & BE control (psb__MPEG2_set_ent_dec: profile=1 Main, mode=3 MPEG2)
    constexpr uint32_t kMpeg2Entdec = (1u << 3) | 3u;
    cb.reg_start();
    cb.reg_set(kMsvdxMtxRegBase + kRegVecEntdecFeCtrl, kMpeg2Entdec);
    cb.reg_end();

    cb.rendec_start();
    cb.rendec_chunk_start(kRegVecEntdecBeCtrl);
    cb.emit(kMpeg2Entdec);
    cb.rendec_chunk_end();
    cb.rendec_end();

    // 10. CMD_COMPLETION + render message
    const uint32_t last_mb = (((mb_h - 1u) & 0xffu) << 8) | ((mb_w - 1u) & 0xffu);
    return cb.finish_slice(context_id, operating_mode, 0u, last_mb, 0u);
}

} // namespace fb::poulsbo
