// Intel Poulsbo MSVDX MPEG-4 Part 2 / H.263 command buffer and video packet builder.
//
// Ported 1:1 from intel-poulsbo/driver/va/psb_MPEG4.c and hwdefs/msvdx_vec_mpeg4_reg_io2.h.
// OS- and bus-agnostic so host unit tests can validate complete MSVDX MPEG-4 command streams.
//
// Copyright (c) 2007 Intel Corporation. All Rights Reserved.
// Copyright (c) Imagination Technologies Limited, UK
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only AND MIT

#pragma once

#include "msvdx_h264.h"
#include "msvdx_vlc_tables.h"
#include "video/mpeg4.h"

namespace fb::poulsbo {

// --- MPEG-4 VEC register offsets (relative to kRegMsvdxVecOff = 0x0800) ---
constexpr uint32_t kRegVecMpeg4FeSps0         = kRegMsvdxVecOff + 0x0600u;
constexpr uint32_t kRegVecMpeg4FeVopSps0      = kRegMsvdxVecOff + 0x0604u;
constexpr uint32_t kRegVecMpeg4FeVopPps0      = kRegMsvdxVecOff + 0x0608u;
constexpr uint32_t kRegVecMpeg4FePicshPps0    = kRegMsvdxVecOff + 0x060Cu;
constexpr uint32_t kRegVecMpeg4FeSlice0       = kRegMsvdxVecOff + 0x0610u;

constexpr uint32_t kRegVecMpeg4BeSps0         = kRegMsvdxVecOff + 0x0650u;
constexpr uint32_t kRegVecMpeg4BeSps1         = kRegMsvdxVecOff + 0x0654u;
constexpr uint32_t kRegVecMpeg4BeVopSps0      = kRegMsvdxVecOff + 0x0658u;
constexpr uint32_t kRegVecMpeg4BeVopSps1      = kRegMsvdxVecOff + 0x065Cu;
constexpr uint32_t kRegVecMpeg4BeVopPps0      = kRegMsvdxVecOff + 0x0660u;
constexpr uint32_t kRegVecMpeg4BePicshPps0    = kRegMsvdxVecOff + 0x0664u;
constexpr uint32_t kRegVecMpeg4BeGmcX         = kRegMsvdxVecOff + 0x0668u;
constexpr uint32_t kRegVecMpeg4BeGmcY         = kRegMsvdxVecOff + 0x066Cu;
constexpr uint32_t kRegVecMpeg4BeSlice0       = kRegMsvdxVecOff + 0x0670u;
constexpr uint32_t kRegVecMpeg4BeVopTrb       = kRegMsvdxVecOff + 0x0674u;
constexpr uint32_t kRegVecMpeg4BeVopTrd       = kRegMsvdxVecOff + 0x0678u;
constexpr uint32_t kRegVecMpeg4BeParamBase    = kRegMsvdxVecOff + 0x06ECu;
constexpr uint32_t kRegVecMpeg4BeColParamBase = kRegMsvdxVecOff + 0x06F8u;

// FE state save/restore size (0xB40 - 0x700 = 1088 bytes, 1:1 psb_MPEG4.c)
constexpr uint32_t kMpeg4FeStateSaveBytes = 0x0440u;

// Precalculated MPEG-4 VLC table register values (1:1 psb_MPEG4.c)
inline constexpr uint32_t kMpeg4VlcAddrs[9] = {
    0x00005800u, 0x0001f828u, 0x0002b854u,
    0x0002f85cu, 0x0004d089u, 0x0008f0aau,
    0x00149988u, 0x001d8b9eu, 0x000003c3u,
};
constexpr uint32_t kMpeg4VlcWidth0  = 0x09a596edu;
constexpr uint32_t kMpeg4VlcWidth1  = 0x0006d6dbu;
constexpr uint32_t kMpeg4VlcOpcode0 = 0x50009a0au;
constexpr uint32_t kMpeg4VlcOpcode1 = 0x00000001u;

inline uint32_t msvdx_mpeg4_colocated_bytes(uint32_t width, uint32_t height) {
    const uint32_t mb_in_pic = (width >> 4) * (height >> 4) + 4u;
    return (mb_in_pic * 200u + 0xfffu) & ~0xfffu;
}

struct MsvdxMpeg4Buffers {
    uint32_t vlc_table_va = 0;
    uint32_t fe_state_va = 0;
    uint32_t target_luma_va = 0;
    uint32_t target_chroma_va = 0;
    uint32_t target_colocated_va = 0;
    uint32_t fwd_luma_va = 0;
    uint32_t fwd_chroma_va = 0;
    uint32_t fwd_colocated_va = 0;
    uint32_t bwd_luma_va = 0;
    uint32_t bwd_chroma_va = 0;
    uint32_t bwd_colocated_va = 0;
};

struct MsvdxMpeg4Slice {
    uint32_t macroblock_number = 0;
    uint32_t macroblock_offset = 0; // bit offset within first byte of slice payload
    uint32_t quant_scale = 1;
    uint32_t data_offset = 0;       // byte offset within VOP payload
    uint32_t data_size = 0;
};

// Emit one MPEG-4/H.263 slice (video packet) into `cb` (1:1 psb__MPEG4_process_slice).
inline bool msvdx_emit_mpeg4_slice(MsvdxCmdBuf& cb,
                                   const gpu::video::Mpeg4& m,
                                   const MsvdxSurfaceLayout& layout,
                                   const MsvdxMpeg4Buffers& bufs,
                                   const MsvdxMpeg4Slice& s,
                                   uint32_t context_id,
                                   uint32_t slice_va) {
    if (!cb.has_room_for_msg() || !s.data_size || !m.width || !m.height) return false;

    const uint32_t mb_w = m.width >> 4;
    const uint32_t mb_h = m.height >> 4;
    const uint32_t mb_x = s.macroblock_number % mb_w;
    const uint32_t mb_y = s.macroblock_number / mb_w;
    const uint32_t coding = m.vop_coding_type & 3u;
    const uint32_t profile = m.profile & 3u;
    const bool short_hdr = m.short_video_header;

    // Null refs fall back to target surface for MMU fault protection (1:1 psb_MPEG4.c)
    const uint32_t fwd_y   = bufs.fwd_luma_va      ? bufs.fwd_luma_va      : bufs.target_luma_va;
    const uint32_t fwd_uv  = bufs.fwd_chroma_va    ? bufs.fwd_chroma_va    : bufs.target_chroma_va;
    const uint32_t fwd_col = bufs.fwd_colocated_va ? bufs.fwd_colocated_va : bufs.target_colocated_va;
    const uint32_t bwd_y   = bufs.bwd_luma_va      ? bufs.bwd_luma_va      : bufs.target_luma_va;
    const uint32_t bwd_uv  = bufs.bwd_chroma_va    ? bufs.bwd_chroma_va    : bufs.target_chroma_va;
    const uint32_t bwd_col = bufs.bwd_colocated_va ? bufs.bwd_colocated_va : bufs.target_colocated_va;

    const uint32_t display_size = (((m.vop_height - 1u) & 0xfffu) << 12) |
                                  ((m.vop_width - 1u) & 0xfffu);
    const uint32_t coded_size = (((m.height - 1u) & 0xfffu) << 12) |
                                ((m.width - 1u) & 0xfffu);
    const uint32_t operating_mode =
        ((layout.stride_mode & 7u) << 24) |
        (profile << 20) |
        (4u << 16) | // CODEC_MODE = MPEG4
        (1u << 13) | // ASYNC_MODE = VDMC only
        (1u << 12) | // CHROMA_FORMAT = 4:2:0
        ((m.interlaced ? 1u : 0u) << 11);

    const uint32_t fe_ctrl = (profile << 3) | 4u;
    const uint32_t fe_sps0 =
        ((short_hdr ? 1u : 0u) << 10) |
        (profile << 8) |
        ((mb_w - 1u) & 0x7fu);
    const uint32_t fe_vop_sps0 =
        (((mb_h - 1u) & 0x7fu) << 9) |
        ((m.quant_precision & 0xfu) << 5) |
        ((m.sprite_warping_points & 1u) << 4) |
        ((m.sprite_enable == 2u ? 1u : 0u) << 3) |
        ((m.reversible_vlc ? 1u : 0u) << 2) |
        ((m.data_partitioned ? 1u : 0u) << 1) |
        (m.interlaced ? 1u : 0u);
    const uint32_t fe_picsh_pps0 =
        ((m.num_mbs_in_gob & 0x1ffu) << 6) |
        ((m.num_gobs_in_vop & 0x1fu) << 1) |
        (coding & 1u);
    const uint32_t fe_vop_pps0 =
        ((m.bwd_ref_coding_type & 3u) << 27) |
        ((m.fcode_backward & 7u) << 24) |
        ((m.fcode_forward & 7u) << 21) |
        ((m.intra_dc_vlc_thr & 7u) << 18) |
        (coding << 16);
    const uint32_t fe_slice0 =
        ((s.quant_scale & 0x1ffu) << 14) |
        ((mb_y & 0x7fu) << 7) |
        (mb_x & 0x7fu);

    const uint32_t be_sps0 = ((short_hdr ? 1u : 0u) << 2) | profile;
    const uint32_t be_sps1 = (((mb_w - 1u) & 0x7fu) << 7) | ((mb_h - 1u) & 0x7fu);
    const uint32_t be_vop_sps0 =
        ((m.quant_type ? 1u : 0u) << 2) |
        ((m.obmc_disable ? 1u : 0u) << 1) |
        (m.quarter_sample ? 1u : 0u);
    const uint32_t be_vop_sps1 =
        ((m.sprite_warping_accuracy & 3u) << 4) |
        ((m.sprite_warping_points & 1u) << 3) |
        ((m.sprite_enable == 2u ? 1u : 0u) << 2) |
        ((m.data_partitioned ? 1u : 0u) << 1) |
        (m.interlaced ? 1u : 0u);

    const uint32_t rnd = (coding == 0u || coding == 2u) ? 0u : (m.vop_rounding_type ? 1u : 0u);
    uint32_t be_vop_pps0 = 0u;
    if (!short_hdr) {
        be_vop_pps0 =
            ((m.fcode_backward & 7u) << 8) |
            ((m.fcode_forward & 7u) << 5) |
            ((m.alternate_vertical_scan ? 1u : 0u) << 4) |
            ((m.top_field_first ? 1u : 0u) << 3) |
            (rnd << 2) |
            coding;
    } else {
        be_vop_pps0 =
            (1u << 5) | // Always 1 in short header mode (6.3.5.2)
            ((m.alternate_vertical_scan ? 1u : 0u) << 4) |
            ((m.top_field_first ? 1u : 0u) << 3) |
            coding;
    }
    const uint32_t be_picsh_pps0 = coding & 1u;

    // 1. Shift-register bitstream setup + LLDMA (psb__MPEG4_process_slice emits this first)
    cb.emit(kCmdSrSetup);
    cb.emit(s.macroblock_offset);
    cb.emit(s.data_size);
    cb.lldma_write_cmd(slice_va, s.data_size, 0u, MsvdxLldmaKind::kBitstream);

    // 2. FE state save/restore (psb__MPEG4_FE_state)
    cb.emit(kCmdHeader);
    uint32_t* p_slice_params = cb.cmd_ptr();
    cb.emit(0u);
    const uint32_t save_off = cb.lldma_create(bufs.fe_state_va, kMpeg4FeStateSaveBytes, 0u,
                                              MsvdxLldmaKind::kMpeg4FeStateSave);
    cb.emit(cb.gpu_va() + save_off);
    const uint32_t restore_off = cb.lldma_create(bufs.fe_state_va, kMpeg4FeStateSaveBytes, 0u,
                                                 MsvdxLldmaKind::kMpeg4FeStateRestore);
    cb.emit(cb.gpu_va() + restore_off);

    // 3. VLC tables (psb__MPEG4_write_VLC_tables)
    cb.reg_start();
    for (uint32_t i = 0; i < 9u; ++i) {
        cb.reg_set(kMsvdxMtxRegBase + kRegVecVlcTableAddr0 + i * 4u, kMpeg4VlcAddrs[i]);
    }
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVlcTableWidth0, kMpeg4VlcWidth0);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVlcTableWidth1, kMpeg4VlcWidth1);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVlcTableOpcode0, kMpeg4VlcOpcode0);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVlcTableOpcode1, kMpeg4VlcOpcode1);
    cb.reg_end();
    cb.lldma_write_cmd(bufs.vlc_table_va, kMpeg4VlcTableCount * sizeof(uint16_t), 0u,
                       MsvdxLldmaKind::kVlcTable);

    // 4. Picture params & references (psb__MPEG4_set_picture_params)
    cb.rendec_start();
    cb.rendec_chunk_start(kRegVecMpeg4BeParamBase);
    cb.emit(bufs.target_colocated_va);
    cb.rendec_chunk_end();

    cb.rendec_chunk_start(kRegVecMpeg4BeColParamBase);
    cb.emit(coding == 2u ? bwd_col : fwd_col);
    cb.rendec_chunk_end();

    cb.rendec_chunk_start(kRegCmdsDisplayPicSize);
    cb.emit(display_size);
    cb.emit(coded_size);
    cb.emit(operating_mode);
    cb.emit(bufs.target_luma_va);
    cb.emit(bufs.target_chroma_va);
    cb.rendec_chunk_end();

    cb.rendec_chunk_start(kRegCmdsRefPicBaseAddrs);
    if (coding == 2u) {
        // B-VOP: backward ref first, forward ref second
        cb.emit(bwd_y); cb.emit(bwd_uv);
        cb.emit(fwd_y); cb.emit(fwd_uv);
    } else {
        cb.emit(fwd_y); cb.emit(fwd_uv);
        cb.emit(bwd_y); cb.emit(bwd_uv);
    }
    cb.rendec_chunk_end();
    cb.rendec_end();

    // 5. Front-end registers (psb__MPEG4_set_frontend_registers)
    cb.reg_start();
    cb.reg_set(kMsvdxMtxRegBase + kRegVecMpeg4FeSlice0, fe_slice0);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecEntdecFeCtrl, fe_ctrl);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecMpeg4FeSps0, fe_sps0);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecMpeg4FeVopSps0, fe_vop_sps0);
    if (short_hdr) {
        cb.reg_set(kMsvdxMtxRegBase + kRegVecMpeg4FePicshPps0, fe_picsh_pps0);
    }
    cb.reg_set(kMsvdxMtxRegBase + kRegVecMpeg4FeVopPps0, fe_vop_pps0);
    cb.reg_end();

    // 6. Back-end registers (psb__MPEG4_set_backend_registers)
    cb.rendec_start();
    cb.rendec_chunk_start(kRegVecMpeg4BeSps0);
    cb.emit(be_sps0);
    cb.emit(be_sps1);
    cb.rendec_chunk_end();

    cb.rendec_chunk_start(kRegVecMpeg4BeVopSps0);
    if (!short_hdr) {
        cb.emit(be_vop_sps0);
        cb.emit(be_vop_sps1);
        cb.emit(be_vop_pps0);
    } else {
        cb.emit(0u);
        cb.emit(0u);
        cb.emit(be_vop_pps0);
        cb.emit(be_picsh_pps0);
    }
    cb.rendec_chunk_end();

    if (!short_hdr && m.sprite_enable == 2u && coding == 3u) {
        const uint32_t idx = (m.sprite_du[0] || m.sprite_dv[0]) ? 0u : 1u;
        cb.rendec_chunk_start(kRegVecMpeg4BeGmcX);
        cb.emit(static_cast<uint32_t>(m.sprite_du[idx]) & 0x3fffu);
        cb.emit(static_cast<uint32_t>(m.sprite_dv[idx]) & 0x3fffu);
        cb.rendec_chunk_end();
    }

    cb.rendec_chunk_start(kRegVecMpeg4BeSlice0);
    cb.emit(((mb_y & 0x7fu) << 7) | (mb_x & 0x7fu));
    cb.emit(m.trb & 0xffffu);
    cb.emit(m.trd & 0xffffu);
    cb.rendec_chunk_end();

    const uint32_t slice_params =
        (rnd << 22) |
        ((m.sprite_warping_accuracy & 0x1fu) << 17) |
        ((m.quarter_sample ? 1u : 0u) << 16) |
        (2u << 2) | // SLICE_FIELD_TYPE = frame
        coding;
    cb.rendec_chunk_start(kRegCmdsSliceParams);
    cb.emit(slice_params);
    if (cb.ok()) *p_slice_params = slice_params;
    cb.rendec_chunk_end();

    cb.rendec_chunk_start(kRegVecEntdecBeCtrl);
    cb.emit(fe_ctrl);
    cb.rendec_chunk_end();
    cb.rendec_end();

    // 7. Quantization matrices (psb__MPEG4_write_qmatrices)
    cb.rendec_start();
    cb.rendec_chunk_start(kRegMsvdxVecIqramOff);
    if (m.load_non_intra_matrix) {
        for (uint32_t i = 0; i < 64u; i += 4u) {
            cb.emit(uint32_t{m.non_intra_matrix[kMsvdxScan0[i + 0u]]} |
                    (uint32_t{m.non_intra_matrix[kMsvdxScan0[i + 1u]]} << 8) |
                    (uint32_t{m.non_intra_matrix[kMsvdxScan0[i + 2u]]} << 16) |
                    (uint32_t{m.non_intra_matrix[kMsvdxScan0[i + 3u]]} << 24));
        }
    } else {
        for (uint32_t i = 0; i < 16u; ++i) cb.emit(0u);
    }
    if (m.load_intra_matrix) {
        for (uint32_t i = 0; i < 64u; i += 4u) {
            cb.emit(uint32_t{m.intra_matrix[kMsvdxScan0[i + 0u]]} |
                    (uint32_t{m.intra_matrix[kMsvdxScan0[i + 1u]]} << 8) |
                    (uint32_t{m.intra_matrix[kMsvdxScan0[i + 2u]]} << 16) |
                    (uint32_t{m.intra_matrix[kMsvdxScan0[i + 3u]]} << 24));
        }
    } else {
        for (uint32_t i = 0; i < 16u; ++i) cb.emit(0u);
    }
    cb.rendec_chunk_end();
    cb.rendec_end();

    // 8. CMD_COMPLETION + render message
    const uint32_t first_mb = ((mb_y & 0xffu) << 8) | (mb_x & 0xffu);
    const uint32_t last_mb = (((mb_h - 1u) & 0xffu) << 8) | ((mb_w - 1u) & 0xffu);
    return cb.finish_slice(context_id, operating_mode, first_mb, last_mb, 0u);
}

// Split an MPEG-4 VOP payload on resync markers (1:1 psb__MPEG4_process_packets) and
// invoke `emit_fn(const MsvdxMpeg4Slice&)` for each resulting video packet.
template <typename EmitFn>
inline bool msvdx_mpeg4_for_each_packet(const gpu::video::Mpeg4& m,
                                        const uint8_t* payload, uint32_t payload_bytes,
                                        EmitFn&& emit_fn) {
    MsvdxMpeg4Slice pkt{};
    pkt.macroblock_number = 0u;
    pkt.macroblock_offset = m.vop_bit_offset;
    pkt.quant_scale = m.vop_quant;
    pkt.data_offset = 0u;
    pkt.data_size = payload_bytes;

    if (m.resync_marker_disable || m.short_video_header || m.data_partitioned) {
        return emit_fn(pkt);
    }

    const uint32_t mbs = (m.width >> 4) * (m.height >> 4);
    auto log2_bits = [](uint32_t v) -> uint32_t {
        uint32_t bits = 0u;
        while (v) { v >>= 1; ++bits; }
        return bits;
    };
    auto get_bits = [&](uint32_t& bit, uint32_t count) -> uint32_t {
        uint32_t val = 0u;
        while (count--) {
            const uint32_t byte_i = bit >> 3;
            val <<= 1;
            if (byte_i < payload_bytes) {
                val |= (payload[byte_i] >> (7u - (bit & 7u))) & 1u;
            }
            ++bit;
        }
        return val;
    };

    uint32_t prefix = 16u;
    if (m.vop_coding_type == 0u) {
        prefix = 16u;
    } else if (m.vop_coding_type == 2u) {
        uint32_t mx = m.fcode_forward > m.fcode_backward ? m.fcode_forward : m.fcode_backward;
        if (mx < 2u) mx = 2u;
        prefix = mx + 15u;
    } else {
        prefix = m.fcode_forward + 15u;
    }

    const uint32_t mb_bits = log2_bits(mbs - 1u);
    const uint32_t inc_bits = m.time_inc_res > 1u ? log2_bits(m.time_inc_res - 1u) : 1u;
    uint32_t start = 0u;

    for (uint32_t i = 1u; i + 2u < payload_bytes; ++i) {
        if (payload[i] || payload[i + 1u]) continue;

        uint32_t bit = i * 8u;
        bool ok = true;
        for (uint32_t z = 0u; z < prefix; ++z) {
            if (get_bits(bit, 1u)) { ok = false; break; }
        }
        if (!ok || !get_bits(bit, 1u)) continue;

        const uint32_t mb = get_bits(bit, mb_bits);
        if (mb == 0u || mb >= mbs || mb <= pkt.macroblock_number) continue;
        const uint32_t quant = get_bits(bit, m.quant_precision);

        if (get_bits(bit, 1u)) { // header_extension_code
            while (get_bits(bit, 1u) && (bit >> 3) < payload_bytes) {}
            bit += 1u + inc_bits + 1u + 2u + 3u;
            if (m.vop_coding_type != 0u) bit += 3u;
            if (m.vop_coding_type == 2u) bit += 3u;
            if (m.vop_coding_type == 3u) continue;
        }
        if ((bit >> 3) >= payload_bytes) continue;

        pkt.data_offset = start;
        pkt.data_size = i - start;
        if (!emit_fn(pkt)) return false;

        pkt.macroblock_number = mb;
        if (quant) pkt.quant_scale = quant;
        pkt.macroblock_offset = bit & 7u;
        start = bit >> 3;
        i = start;
    }

    pkt.data_offset = start;
    pkt.data_size = payload_bytes - start;
    return emit_fn(pkt);
}

} // namespace fb::poulsbo
