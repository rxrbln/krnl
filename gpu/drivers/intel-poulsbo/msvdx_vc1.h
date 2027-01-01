// Intel Poulsbo MSVDX VC-1 / WMV9 command buffer and dynamic VLC builder.
//
// Ported 1:1 from intel-poulsbo/driver/va/{psb_VC1.c,vc1_defs.h} and hwdefs/msvdx_vec_vc1_reg_io2.h.
// OS- and bus-agnostic so host unit tests can validate complete MSVDX VC-1 command streams.
//
// Copyright (c) 2007 Intel Corporation. All Rights Reserved.
// Copyright (c) Imagination Technologies Limited, UK
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only AND MIT

#pragma once

#include "msvdx_h264.h"
#include "msvdx_vlc_tables.h"
#include "video/vc1.h"

namespace fb::poulsbo {

// --- VC-1 VEC register offsets (relative to kRegMsvdxVecOff = 0x0800) ---
constexpr uint32_t kRegVecVc1FeSps0         = kRegMsvdxVecOff + 0x0400u;
constexpr uint32_t kRegVecVc1FePps0         = kRegMsvdxVecOff + 0x0404u;
constexpr uint32_t kRegVecVc1FePps1         = kRegMsvdxVecOff + 0x0408u;
constexpr uint32_t kRegVecVc1FePps2         = kRegMsvdxVecOff + 0x040Cu;
constexpr uint32_t kRegVecVc1FeMvdLite0     = kRegMsvdxVecOff + 0x0410u;
constexpr uint32_t kRegVecVc1FeMvdLite1     = kRegMsvdxVecOff + 0x0414u;
constexpr uint32_t kRegVecVc1FeBitplane0    = kRegMsvdxVecOff + 0x0418u;

constexpr uint32_t kRegVecVc1BeSps0         = kRegMsvdxVecOff + 0x0450u;
constexpr uint32_t kRegVecVc1BeSps1         = kRegMsvdxVecOff + 0x0454u;
constexpr uint32_t kRegVecVc1BeSps2         = kRegMsvdxVecOff + 0x0458u;
constexpr uint32_t kRegVecVc1BePps2         = kRegMsvdxVecOff + 0x0460u;
constexpr uint32_t kRegVecVc1BePps0         = kRegMsvdxVecOff + 0x0464u;
constexpr uint32_t kRegVecVc1BePps1         = kRegMsvdxVecOff + 0x0468u;
constexpr uint32_t kRegVecVc1BeMvd0         = kRegMsvdxVecOff + 0x046Cu;
constexpr uint32_t kRegVecVc1BeMvd1         = kRegMsvdxVecOff + 0x0470u;
constexpr uint32_t kRegVecVc1BeMvd2         = kRegMsvdxVecOff + 0x0474u;
constexpr uint32_t kRegVecVc1BeMvd3         = kRegMsvdxVecOff + 0x0478u;
constexpr uint32_t kRegVecVc1BeMvd4         = kRegMsvdxVecOff + 0x047Cu;
constexpr uint32_t kRegVecVc1BeMvd5         = kRegMsvdxVecOff + 0x0480u;
constexpr uint32_t kRegVecVc1BeParamBase    = kRegMsvdxVecOff + 0x04ECu;
constexpr uint32_t kRegVecVc1BeColParamBase = kRegMsvdxVecOff + 0x04F8u;

constexpr uint32_t kVc1PreloadBytes = 12u;          // sizeof(VC1PRELOAD)
constexpr uint32_t kVc1AuxMsbBytes  = 1024u * 1024u;
constexpr uint32_t kVc1MbParamStride = 128u;

inline uint32_t msvdx_vc1_colocated_bytes(uint32_t width, uint32_t height) {
    const uint32_t size_mb = (width >> 4) * (height >> 4);
    return (size_mb + 1u) * 2u * kVc1MbParamStride + 0x2000u;
}

// Per-stream persistent VC-1 reference state (1:1 psb_VC1.c)
struct MsvdxVc1State {
    bool ref0_range_red = false;
    bool ref1_range_red = false;
    uint8_t fcm_ref0 = 0u;
    uint8_t fcm_ref1 = 0u;
    uint8_t fcm_ref2 = 0u;
    bool tff_fwd = false;
    bool tff_bwd = false;

    void reset() { *this = {}; }

    // Call once per decoded picture after all slices complete (1:1 psb_VC1_EndPicture).
    void end_picture(const gpu::video::Vc1& v) {
        const bool is_ref = (v.picture_type == gpu::video::kVc1PicI ||
                             v.picture_type == gpu::video::kVc1PicP);
        if (is_ref) {
            fcm_ref2 = static_cast<uint8_t>(v.frame_coding_mode & 3u);
            if (v.frame_coding_mode != gpu::video::kVc1FcmFieldInterl || !v.is_first_field) {
                tff_bwd = v.top_field_first;
            }
        }
        ref1_range_red = ref0_range_red;
        if (is_ref) {
            ref0_range_red = v.range_reduction_frame;
        }
    }
};

struct MsvdxVc1Buffers {
    uint32_t vlc_table_va = 0;
    uint32_t preload_va = 0;
    uint32_t aux_msb_va = 0;
    uint32_t bitplane_va = 0;
    uint32_t target_luma_va = 0;
    uint32_t target_chroma_va = 0;
    uint32_t target_colocated_va = 0;
    // Range-mapped output surface (equals target_* when range mapping is disabled)
    uint32_t deblock_luma_va = 0;
    uint32_t deblock_chroma_va = 0;
    uint32_t fwd_luma_va = 0;
    uint32_t fwd_chroma_va = 0;
    uint32_t fwd_colocated_va = 0;
    uint32_t bwd_luma_va = 0;
    uint32_t bwd_chroma_va = 0;
    uint32_t bwd_colocated_va = 0;
};

namespace vc1_detail {

// Table indices into kVc1VlcIndexData[83] (1:1 psb_VC1.c VC1_eVLCTables)
enum : uint8_t {
    kVlcFourMv0        = 1,
    kVlcHighMotChrDc   = 5,
    kVlcHighMotInter   = 6,
    kVlcHighMotIntra   = 7,
    kVlcHighMotLumDc   = 8,
    kVlcHighRateInter  = 9,
    kVlcHighRateIntra  = 10,
    kVlcHighRateSubblk = 11,
    kVlcHighRateTtblk  = 12,
    kVlcHighRateTtmb   = 13,
    kVlcIPicCbpcy      = 14,
    kVlcIlace2Mvp0     = 15,
    kVlcIlace4MvMb0    = 19,
    kVlcIlaceNon4MvMb0 = 23,
    kVlcIlaceCbpcy0    = 27,
    kVlcLowMotChrDc    = 35,
    kVlcLowMotInter    = 36,
    kVlcLowMotIntra    = 37,
    kVlcLowMotLumDc    = 38,
    kVlcLowRateSubblk  = 39,
    kVlcLowRateTtblk   = 40,
    kVlcLowRateTtmb    = 41,
    kVlcMedRateSubblk  = 42,
    kVlcMedRateTtblk   = 43,
    kVlcMedRateTtmb    = 44,
    kVlcMidRateInter   = 45,
    kVlcMidRateIntra   = 46,
    kVlcMixedMvMb0     = 47,
    kVlcProgMvDiff0    = 55,
    kVlcOneFieldMv0    = 59,
    kVlcOneMvMb0       = 63,
    kVlcPPicCbpcy0     = 71,
    kVlcTwoFieldMv0    = 75,
};

struct TableInfo {
    uint16_t start = 0;
    uint16_t len = 0;
    uint16_t width = 0;
    uint16_t opcode = 0;
    uint16_t ram_loc = 0;
};

inline TableInfo extract_table(uint8_t idx) {
    const uint32_t packed = kVc1VlcIndexData[idx < kVc1VlcIndexCount ? idx : 0u];
    TableInfo t{};
    t.start  = static_cast<uint16_t>(packed & 0xffffu);
    t.len    = static_cast<uint16_t>((packed >> 16) & 0x1ffu);
    t.width  = static_cast<uint16_t>((packed >> 25) & 0x7u);
    t.opcode = static_cast<uint16_t>((packed >> 28) & 0x3u);
    return t;
}

inline void select_12_tables(const gpu::video::Vc1& v, uint32_t eff_mv_mode, TableInfo out[12]) {
    using namespace gpu::video;
    const bool is_intra = (v.picture_type == kVc1PicI || v.picture_type == kVc1PicBI);
    const bool is_inter = (v.picture_type == kVc1PicP || v.picture_type == kVc1PicB);
    const bool prog = (!v.interlace || v.frame_coding_mode == kVc1FcmProgressive);

    // 0: CBPCY
    uint8_t tab = kVlcIPicCbpcy;
    if (is_intra) {
        tab = kVlcIPicCbpcy;
    } else if (prog) {
        tab = static_cast<uint8_t>(kVlcPPicCbpcy0 + (v.cbp_table & 3u));
    } else {
        tab = static_cast<uint8_t>(kVlcIlaceCbpcy0 + (v.cbp_table & 7u));
    }
    out[0] = extract_table(tab);

    // 1: 4MV pattern
    out[1] = extract_table(static_cast<uint8_t>(kVlcFourMv0 + (v.four_mv_bp_table & 3u)));

    // 2: 2MV pattern
    out[2] = extract_table(static_cast<uint8_t>(kVlcIlace2Mvp0 + (v.two_mv_bp_table & 3u)));

    // 3: MV diff table
    if (prog) {
        tab = static_cast<uint8_t>(kVlcProgMvDiff0 + (v.mv_table & 3u));
    } else if ((is_inter && v.frame_coding_mode == kVc1FcmFrameInterl) ||
               (v.picture_type == kVc1PicP && v.frame_coding_mode == kVc1FcmFieldInterl &&
                v.num_ref_pics == 0u)) {
        tab = static_cast<uint8_t>(kVlcOneFieldMv0 + (v.mv_table & 3u));
    } else {
        tab = static_cast<uint8_t>(kVlcTwoFieldMv0 + (v.mv_table & 7u));
    }
    out[3] = extract_table(tab);

    // 4: MBMODE table
    tab = 0u;
    if (v.interlace && v.frame_coding_mode > kVc1FcmProgressive && is_inter) {
        if (v.frame_coding_mode == kVc1FcmFieldInterl) {
            tab = static_cast<uint8_t>((eff_mv_mode == kVc1MvMixed ? kVlcMixedMvMb0 : kVlcOneMvMb0) +
                                       (v.mb_mode_table & 7u));
        } else if (v.frame_coding_mode == kVc1FcmFrameInterl) {
            tab = static_cast<uint8_t>((v.four_mv_switch ? kVlcIlace4MvMb0 : kVlcIlaceNon4MvMb0) +
                                       (v.mb_mode_table & 3u));
        }
    }
    out[4] = extract_table(tab);

    // 5, 6, 7: TTMB, TTBLK, SUBBLKPAT
    if (v.pquant <= 4u) {
        out[5] = extract_table(kVlcHighRateTtmb);
        out[6] = extract_table(kVlcHighRateTtblk);
        out[7] = extract_table(kVlcHighRateSubblk);
    } else if (v.pquant <= 12u) {
        out[5] = extract_table(kVlcMedRateTtmb);
        out[6] = extract_table(kVlcMedRateTtblk);
        out[7] = extract_table(kVlcMedRateSubblk);
    } else {
        out[5] = extract_table(kVlcLowRateTtmb);
        out[6] = extract_table(kVlcLowRateTtblk);
        out[7] = extract_table(kVlcLowRateSubblk);
    }

    // 8, 9: Intra & Inter AC VLC tables
    static constexpr uint8_t kIntraLt9[3] = { kVlcHighRateIntra, kVlcHighMotIntra, kVlcMidRateIntra };
    static constexpr uint8_t kInterLt9[3] = { kVlcHighRateInter, kVlcHighMotInter, kVlcMidRateInter };
    static constexpr uint8_t kIntraGt8[3] = { kVlcLowMotIntra,   kVlcHighMotIntra, kVlcMidRateIntra };
    static constexpr uint8_t kInterGt8[3] = { kVlcLowMotInter,   kVlcHighMotInter, kVlcMidRateInter };

    const uint32_t intra_idx = (is_intra ? v.transacfrm2 : v.transacfrm) % 3u;
    const uint32_t inter_idx = v.transacfrm % 3u;
    out[8] = extract_table(v.pqindex_gt8 ? kIntraGt8[intra_idx] : kIntraLt9[intra_idx]);
    out[9] = extract_table(v.pqindex_gt8 ? kInterGt8[inter_idx] : kInterLt9[inter_idx]);

    // 10, 11: Intra DC Luma & Chroma diff VLC
    if (v.transdctab == 0u) {
        out[10] = extract_table(kVlcLowMotLumDc);
        out[11] = extract_table(kVlcLowMotChrDc);
    } else {
        out[10] = extract_table(kVlcHighMotLumDc);
        out[11] = extract_table(kVlcHighMotChrDc);
    }
}

} // namespace vc1_detail

// Emit one VC-1 / WMV9 slice into `cb` and queue its FW_VA_RENDER message (1:1 psb_VC1.c).
inline bool msvdx_emit_vc1_slice(MsvdxCmdBuf& cb,
                                 const gpu::video::Vc1& v,
                                 MsvdxVc1State& state,
                                 const MsvdxSurfaceLayout& layout,
                                 const MsvdxVc1Buffers& bufs,
                                 uint32_t slice_vertical_pos,
                                 uint32_t slice_bit_offset,
                                 bool is_first_slice,
                                 uint32_t context_id,
                                 uint32_t bitstream_va,
                                 uint32_t bitstream_bytes) {
    using namespace gpu::video;
    if (!cb.has_room_for_msg() || !bitstream_bytes || !v.width || !v.height) return false;
    if (v.picture_type == kVc1PicSkipped) return false;

    const bool adv = (v.profile == kVc1ProfileAdvanced);
    const uint32_t fcm = adv ? v.frame_coding_mode : kVc1FcmProgressive;
    const bool tff = (fcm == kVc1FcmProgressive || fcm == kVc1FcmFrameInterl) ? true : v.top_field_first;
    const bool is_intra = (v.picture_type == kVc1PicI || v.picture_type == kVc1PicBI);
    const bool is_inter = (v.picture_type == kVc1PicP || v.picture_type == kVc1PicB);
    const bool is_ref   = (v.picture_type == kVc1PicI || v.picture_type == kVc1PicP);

    const uint32_t mb_w = v.width >> 4;
    const uint32_t mb_h = (adv && fcm == kVc1FcmFieldInterl) ? ((v.height >> 4) / 2u) : (v.height >> 4);
    const uint32_t ref_dist = v.refdist_flag ? v.ref_dist : 0u;

    // Effective MV mode (1:1 psb__VC1_process_picture_param)
    uint32_t mv_mode_reg = v.mv_mode;
    uint32_t eff_mv_mode = (v.mv_mode == kVc1MvIntComp) ? v.mv_mode2 : v.mv_mode;
    if (fcm == kVc1FcmFrameInterl && is_inter) {
        eff_mv_mode = (v.picture_type == kVc1PicP && v.four_mv_switch) ? kVc1MvMixed : kVc1Mv1Mv;
        mv_mode_reg = eff_mv_mode;
    }
    const uint32_t half_pel = (eff_mv_mode == kVc1Mv1Mv || eff_mv_mode == kVc1MvMixed) ? 0u : 1u;

    // IZZ scan index (1:1 psb__vc1_get_izz_scan_index)
    uint32_t scan_index = 0u;
    if (fcm == kVc1FcmFrameInterl)      scan_index = 3u;
    else if (is_intra)                  scan_index = 4u;
    else if (!adv)                      scan_index = 0u;
    else if (fcm == kVc1FcmProgressive) scan_index = 1u;
    else                                scan_index = 2u;

    const uint32_t pull_back_x = 16u * mb_w * 4u - 4u;
    const uint32_t pull_back_y = 16u * ((v.height + 15u) >> 4) * 4u - 4u;
    const uint32_t extend_x = v.extended_dmv ? (v.dmv_range & 1u) : 0u;
    const uint32_t extend_y = v.extended_dmv ? ((v.dmv_range >> 1) & 1u) : 0u;

    // ScaleFactor & RefFrmDist for B pictures (SMPTE 421M Table 40 / Fig 66)
    uint32_t scale_factor = 0u;
    uint32_t frpd = 0u, brpd = 0u;
    if (v.picture_type == kVc1PicB && v.b_fraction < 21u) {
        static constexpr uint16_t kInv[8] = { 256, 128, 85, 64, 51, 43, 37, 32 };
        static constexpr uint8_t kDen[21] = { 2,3,3,4,4,5,5,5,5,6,6,7,7,7,7,7,7,8,8,8,8 };
        static constexpr uint8_t kNum[21] = { 1,1,2,1,3,1,2,3,4,1,5,1,2,3,4,5,6,1,3,5,7 };
        scale_factor = uint32_t{kNum[v.b_fraction]} * kInv[kDen[v.b_fraction] - 1u];
    }

    // Intensity compensation & range reduction -> mode_config
    uint32_t mode_config = 0u;
    uint32_t lum_scale1 = 0u, lum_shift1 = 0u;
    if (v.picture_type == kVc1PicP) {
        if (fcm != kVc1FcmFrameInterl) {
            if (v.intensity_compensation ||
                (fcm == kVc1FcmProgressive && v.mv_mode == kVc1MvIntComp)) {
                mode_config = 0x3u;
                lum_scale1 = v.luma_scale & 0x3fu;
                lum_shift1 = v.luma_shift & 0x3fu;
            }
        } else if (v.intensity_compensation) {
            mode_config = 0x3u;
        }
    }
    if (v.profile == kVc1ProfileMain) {
        if (v.picture_type == kVc1PicP) {
            if (v.range_reduction_frame && !state.ref0_range_red)      mode_config |= (1u << 2);
            else if (!v.range_reduction_frame && state.ref0_range_red) mode_config |= (2u << 2);
        } else if (v.picture_type == kVc1PicB) {
            if (state.ref0_range_red && !state.ref1_range_red)      mode_config |= (1u << 2);
            else if (!state.ref0_range_red && state.ref1_range_red) mode_config |= (2u << 2);
        }
    }

    // Update per-picture FCM/TFF reference history once on first slice
    if (is_first_slice) {
        if (is_ref) {
            state.fcm_ref1 = state.fcm_ref2;
            state.tff_fwd = state.tff_bwd;
        }
    }

    const uint32_t slice_field_type = 2u; // progressive / interlaced frame
    const uint32_t bottom_field = 1u;
    const uint32_t deblock_y  = bufs.deblock_luma_va   ? bufs.deblock_luma_va   : bufs.target_luma_va;
    const uint32_t deblock_uv = bufs.deblock_chroma_va ? bufs.deblock_chroma_va : bufs.target_chroma_va;

    // 1. CMD_HEADER_VC1 + Preload Save/Restore LLDMAs (psb__VC1_FE_state)
    cb.emit(kCmdHeaderVc1);
    uint32_t* p_range_mapping_base = cb.cmd_ptr();
    cb.emit(0u);
    cb.emit(deblock_uv);
    uint32_t* p_slice_params = cb.cmd_ptr();
    cb.emit(0u);
    const uint32_t save_off = cb.lldma_create(bufs.preload_va, kVc1PreloadBytes, 0u,
                                              MsvdxLldmaKind::kVc1PreloadSave);
    cb.emit(cb.gpu_va() + save_off);
    const uint32_t restore_off = cb.lldma_create(bufs.preload_va, kVc1PreloadBytes, 0u,
                                                 MsvdxLldmaKind::kVc1PreloadRestore);
    cb.emit(cb.gpu_va() + restore_off);

    // 2. Dynamic 12-table VLC selection & DMA upload (psb__VC1_write_VLC_tables + build)
    vc1_detail::TableInfo tables[12];
    vc1_detail::select_12_tables(v, eff_mv_mode, tables);
    uint16_t ram_loc = 0u;
    for (uint32_t i = 0; i < 12u; ++i) {
        if (ram_loc & 3u) ram_loc = static_cast<uint16_t>(ram_loc + (4u - (ram_loc & 3u)));
        tables[i].ram_loc = ram_loc;
        cb.lldma_write_cmd(bufs.vlc_table_va + uint32_t{tables[i].start} * sizeof(uint16_t),
                           uint32_t{tables[i].len} * sizeof(uint16_t),
                           uint32_t{ram_loc} * sizeof(uint32_t),
                           MsvdxLldmaKind::kVlcTable);
        ram_loc = static_cast<uint16_t>(ram_loc + tables[i].len);
    }

    cb.reg_start();
    for (uint32_t i = 0; i < 6u; ++i) {
        const uint32_t val = (uint32_t{tables[i * 2u + 1u].ram_loc & 0x7ffu} << 11) |
                             uint32_t{tables[i * 2u].ram_loc & 0x7ffu};
        cb.reg_set(kMsvdxMtxRegBase + kRegVecVlcTableAddr0 + i * 4u, val);
    }
    uint32_t width0 = 0u, opcode0 = 0u;
    for (uint32_t i = 0; i < 10u; ++i) width0 |= (uint32_t{tables[i].width & 7u} << (i * 3u));
    const uint32_t width1 = uint32_t{tables[10].width & 7u} |
                            (uint32_t{tables[11].width & 7u} << 3);
    for (uint32_t i = 0; i < 12u; ++i) opcode0 |= (uint32_t{tables[i].opcode & 3u} << (i * 2u));
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVlcTableWidth0, width0);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVlcTableWidth1, width1);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVlcTableOpcode0, opcode0);
    cb.reg_end();

    // 3. Bitstream shift-register setup + LLDMA (RBDU extraction only for Advanced Profile)
    cb.emit(kCmdSrSetup | (adv ? kCmdEnableRbduExtraction : 0u));
    cb.emit(slice_bit_offset);
    cb.emit(bitstream_bytes);
    cb.lldma_write_cmd(bitstream_va, bitstream_bytes, 0u, MsvdxLldmaKind::kBitstream);

    // 4. Sequence registers (psb__VC1_load_sequence_registers)
    const uint32_t entdec_ctrl = ((v.profile & 3u) << 3) | 2u;
    const uint32_t fe_sps0 =
        ((v.syncmarker ? 1u : 0u) << 2) |
        ((v.vstransform ? 1u : 0u) << 1) |
        (v.interlace ? 1u : 0u);
    cb.reg_start();
    cb.reg_set(kMsvdxMtxRegBase + kRegVecEntdecFeCtrl, entdec_ctrl);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVc1FeSps0, fe_sps0);
    cb.reg_end();

    cb.rendec_start();
    cb.rendec_chunk_start(kRegVecEntdecBeCtrl);
    cb.emit(entdec_ctrl);
    cb.rendec_chunk_end();
    cb.rendec_end();

    // 5. Picture registers (psb__VC1_load_picture_registers)
    const bool enable_mvd_lite = (v.picture_type == kVc1PicP) &&
                                 (!v.interlace || fcm == kVc1FcmProgressive || fcm == kVc1FcmFieldInterl);
    const uint32_t fe_pps0 =
        (((mb_w - 1u) & 0x7fu) << 19) |
        (((mb_h - 1u) & 0x7fu) << 12) |
        ((slice_vertical_pos & 0x7fu) << 5) |
        ((v.picture_type & 7u) << 2) |
        (fcm & 3u);
    const uint32_t fe_pps1 =
        (0u << 29) | // BP_FORMAT = 0 (3-plane interleaved)
        ((v.bitplane_present & 7u) << 26) |
        ((v.raw_coding & 0x7fu) << 19) |
        ((mv_mode_reg & 7u) << 16) |
        ((v.mv_mode2 & 3u) << 13) |
        ((v.mb_level_tt ? 1u : 0u) << 12) |
        ((v.frame_level_tt & 3u) << 10) |
        ((v.b_fraction & 0x1fu) << 5) |
        ((v.condover & 3u) << 2) |
        ((extend_x & 1u) << 1) |
        (extend_y & 1u);

    const bool vopdquant_present =
        (adv && v.dquant != 0u) ||
        (!adv && is_inter && v.dquant != 0u);
    const bool dquant_inframe =
        (v.dquant == 2u) || ((v.dquant == 1u || v.dquant == 3u) && v.dq_frame);
    const uint32_t fe_pps2 =
        ((v.dq_edge & 3u) << 24) |
        ((v.dquant & 3u) << 22) |
        ((vopdquant_present ? 1u : 0u) << 21) |
        ((v.pquant & 0x1fu) << 16) |
        ((v.half_qp ? 1u : 0u) << 15) |
        ((v.dq_frame ? 1u : 0u) << 14) |
        ((dquant_inframe ? 1u : 0u) << 13) |
        ((v.alt_pquant & 0x1fu) << 8) |
        ((v.dq_profile & 3u) << 6) |
        ((v.dq_bilevel ? 1u : 0u) << 5) |
        ((v.pqindex_gt8 ? 1u : 0u) << 4) |
        ((v.transacfrm & 3u) << 2) |
        (v.transacfrm2 & 3u);

    const uint32_t fe_mvd_lite0 =
        ((enable_mvd_lite ? 1u : 0u) << 30) |
        ((pull_back_x & 0x3fffu) << 16) |
        (pull_back_y & 0x3fffu);
    const uint32_t fe_mvd_lite1 =
        ((tff ? 1u : 0u) << 30) |
        ((ref_dist & 0x1fu) << 22) |
        ((v.num_ref_pics & 1u) << 21) |
        ((v.ref_field_ind & 1u) << 20) |
        ((v.mv_range & 3u) << 18) |
        ((half_pel & 1u) << 17) |
        ((bottom_field & 1u) << 16) |
        ((adv ? 1u : 0u) << 15);

    cb.reg_start();
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVc1FePps0, fe_pps0);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVc1FePps1, fe_pps1);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVc1FePps2, fe_pps2);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVc1FeMvdLite0, fe_mvd_lite0);
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVc1FeMvdLite1, fe_mvd_lite1);
    cb.reg_end();

    // 6. Bitplane base address (psb__VC1_setup_bitplane)
    cb.reg_start();
    cb.reg_set(kMsvdxMtxRegBase + kRegVecVc1FeBitplane0,
               v.bitplane_present ? bufs.bitplane_va : 0u);
    cb.reg_end();

    // 7. RENDEC back-end commands & registers (psb__VC1_send_rendec_params)
    const uint32_t display_size = (((v.coded_height - 1u) & 0xfffu) << 12) |
                                  ((v.coded_width - 1u) & 0xfffu);
    const uint32_t coded_size = (((v.height - 1u) & 0xfffu) << 12) |
                                ((v.width - 1u) & 0xfffu);
    const uint32_t operating_mode =
        ((layout.stride_mode & 7u) << 24) |
        ((v.profile & 3u) << 20) |
        (2u << 16) | // CODEC_MODE = VC-1
        (0u << 13) | // ASYNC_MODE = 0 (sync / preload for VC-1)
        (1u << 12) | // CHROMA_FORMAT = 4:2:0
        (((fcm & 2u) >> 1) << 11) |
        ((v.overlap ? 1u : 0u) << 10) |
        ((v.condover & 3u) << 8) |
        (v.pquant & 0x1fu);

    cb.rendec_start();

    // CHUNK 1: DISPLAY_PICTURE_SIZE..AUX_MSB
    cb.rendec_chunk_start(kRegCmdsDisplayPicSize);
    cb.emit(display_size);
    cb.emit(coded_size);
    cb.emit(operating_mode);
    cb.emit(bufs.target_luma_va);
    cb.emit(bufs.target_chroma_va);
    cb.emit(bufs.aux_msb_va);
    cb.rendec_chunk_end();

    // CHUNK 2: MC_CACHE_CONFIGURATION + VC1_INTENSITY_COMPENSATION_PARAMETER
    cb.rendec_chunk_start(kRegCmdsMcCacheConfig);
    cb.emit((72u << 12) | 4u);
    cb.emit((lum_shift1 << 6) | lum_scale1);
    cb.rendec_chunk_end();

    // CHUNK 3: VC1 range mapping + backward/prev IC
    const uint32_t range_map_ctrl =
        ((v.range_mapuv_flag ? 1u : 0u) << 7) |
        ((v.range_mapuv & 7u) << 4) |
        ((v.range_mapy_flag ? 1u : 0u) << 3) |
        (v.range_mapy & 7u);
    cb.rendec_chunk_start(kRegCmdsVc1LumaRangeMap);
    cb.emit(deblock_y);
    cb.emit(deblock_uv);
    cb.emit(range_map_ctrl);
    if (cb.ok()) *p_range_mapping_base = deblock_y | range_map_ctrl;
    cb.emit(0u); // VC1_INTENSITY_COMPENSATION_BACKWARD
    cb.rendec_chunk_end();

    // CHUNK 4: Reference pictures (P and B only: [0]=current, [1]=forward, [2]=backward)
    if (!is_intra) {
        cb.rendec_chunk_start(kRegCmdsRefPicBaseAddrs);
        cb.emit(bufs.target_luma_va);
        cb.emit(bufs.target_chroma_va);
        if (bufs.fwd_luma_va) {
            cb.emit(bufs.fwd_luma_va);
            cb.emit(bufs.fwd_chroma_va);
        }
        if (v.picture_type == kVc1PicB && bufs.bwd_luma_va) {
            cb.emit(bufs.bwd_luma_va);
            cb.emit(bufs.bwd_chroma_va);
        }
        cb.rendec_chunk_end();
    }

    // CHUNK 5: SLICE_PARAMS (BI is sent as I = 0)
    const uint32_t subpel_mode =
        (eff_mv_mode == kVc1Mv1MvHalfBilinear && fcm != kVc1FcmFrameInterl) ? 0u : 1u;
    const uint32_t slice_code_type =
        (v.picture_type == kVc1PicBI) ? 0u : (v.picture_type & 3u);
    const uint32_t slice_params =
        ((v.rounding_control ? 1u : 0u) << 22) |
        ((mode_config & 0x1fu) << 17) |
        (subpel_mode << 16) |
        ((v.fastuvmc ? 1u : 0u) << 15) |
        ((v.loopfilter ? 1u : 0u) << 14) |
        ((slice_field_type & 3u) << 2) |
        slice_code_type;
    cb.rendec_chunk_start(kRegCmdsSliceParams);
    cb.emit(slice_params);
    if (cb.ok()) *p_slice_params = slice_params;
    cb.rendec_chunk_end();

    // CHUNK 6: BE_SPS0..2
    cb.rendec_chunk_start(kRegVecVc1BeSps0);
    cb.emit(((v.extended_dmv ? 1u : 0u) << 3) |
            ((v.extended_mv ? 1u : 0u) << 2) |
            ((v.fastuvmc ? 1u : 0u) << 1) |
            (v.interlace ? 1u : 0u));
    cb.emit((mb_h - 1u) & 0x7fu);
    cb.emit((mb_w - 1u) & 0x7fu);
    cb.rendec_chunk_end();

    // CHUNK 6b: BE_PPS2, BE_PPS0, BE_PPS1, BE_MVD0..5
    cb.rendec_chunk_start(kRegVecVc1BePps2);
    cb.emit((uint32_t{state.fcm_ref2 & 3u} << 4) |
            (uint32_t{state.fcm_ref1 & 3u} << 2) |
            uint32_t{state.fcm_ref0 & 3u});
    cb.emit((((v.picture_type == kVc1PicB || v.condover == 0u) ? 0u : 1u) << 14) |
            ((v.pquantizer ? 1u : 0u) << 13) |
            ((state.tff_bwd ? 1u : 0u) << 12) |
            ((state.tff_fwd ? 1u : 0u) << 11) |
            ((tff ? 1u : 0u) << 10) |
            ((!v.is_first_field ? 1u : 0u) << 9) |
            ((v.half_qp ? 1u : 0u) << 8) |
            ((v.b_fraction & 0x1fu) << 3) |
            ((fcm & 3u) << 1) |
            (v.rounding_control ? 1u : 0u));
    cb.emit(((extend_y & 1u) << 16) |
            ((extend_x & 1u) << 15) |
            ((v.pquantizer ? 3u : 2u) << 13) |
            ((v.pquant & 0x1fu) << 8) |
            ((mv_mode_reg & 7u) << 5) |
            ((v.mv_mode2 & 3u) << 3) |
            (v.picture_type & 7u));
    cb.emit(((brpd & 0x1fu) << 8) | (frpd & 0x1fu));
    cb.emit(scale_factor & 0x7ffu);
    cb.emit(pull_back_x & 0x3fffu);
    cb.emit(pull_back_y & 0x3fffu);
    cb.emit(slice_vertical_pos & 0x7fu);
    cb.emit(((scan_index & 7u) << 12) |
            ((ref_dist & 0x1fu) << 7) |
            ((v.num_ref_pics & 1u) << 6) |
            ((v.ref_field_ind & 1u) << 5) |
            ((v.mv_range & 3u) << 3) |
            ((half_pel & 1u) << 2) |
            ((bottom_field & 1u) << 1) |
            (adv ? 1u : 0u));
    cb.rendec_chunk_end();

    // CHUNK 6c: BE_PARAM_BASE_ADDR
    cb.rendec_chunk_start(kRegVecVc1BeParamBase);
    cb.emit(v.picture_type == kVc1PicB ? bufs.fwd_colocated_va : bufs.target_colocated_va);
    cb.rendec_chunk_end();

    // CHUNK 6d: BE_COLPARAM_BASE_ADDR (P and B only)
    if (!is_intra) {
        cb.rendec_chunk_start(kRegVecVc1BeColParamBase);
        cb.emit(v.picture_type == kVc1PicB ? bufs.bwd_colocated_va : bufs.fwd_colocated_va);
        cb.rendec_chunk_end();
    }

    cb.rendec_end();

    // 8. CMD_COMPLETION + render message
    const uint32_t last_mb = (((mb_h - 1u) & 0xffu) << 8) | ((mb_w - 1u) & 0xffu);
    uint32_t flags = 0u;
    if (is_first_slice) flags |= kFwRenderIsFirstSlice;
    if (v.bitplane_present) flags |= kFwRenderVc1Bitplane;
    return cb.finish_slice(context_id, operating_mode, 0u, last_mb, flags);
}

} // namespace fb::poulsbo
