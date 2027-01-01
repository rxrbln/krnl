// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// VC-1 / WMV9 (SMPTE 421M) Advanced Profile (Annex E) and Simple/Main Profile (RCV) parser.
#pragma once

#include "video/frame.h"

namespace gpu::video {

// SMPTE 421M / MSVDX picture types (matches WMF_ePTYPE)
constexpr uint32_t kVc1PicI       = 0u;
constexpr uint32_t kVc1PicP       = 1u;
constexpr uint32_t kVc1PicB       = 2u;
constexpr uint32_t kVc1PicBI      = 3u;
constexpr uint32_t kVc1PicSkipped = 4u;

// SMPTE 421M / MSVDX profiles (matches WMF_eProfile)
constexpr uint32_t kVc1ProfileSimple   = 0u;
constexpr uint32_t kVc1ProfileMain     = 1u;
constexpr uint32_t kVc1ProfileAdvanced = 2u;

// SMPTE 421M / MSVDX frame coding mode (matches VC1_FCM_*)
constexpr uint32_t kVc1FcmProgressive = 0u;
constexpr uint32_t kVc1FcmFrameInterl = 2u;
constexpr uint32_t kVc1FcmFieldInterl = 3u;

// MSVDX MVMODE values (matches WMF_MVMODE_*)
constexpr uint32_t kVc1Mv1Mv             = 0u;
constexpr uint32_t kVc1Mv1MvHalfBilinear = 1u;
constexpr uint32_t kVc1Mv1MvHalfBicubic  = 2u;
constexpr uint32_t kVc1MvMixed           = 3u;
constexpr uint32_t kVc1MvIntComp         = 4u;

// Bitplane bit positions (matches psb_VC1.c bitplane_present and raw_coding layout)
constexpr uint32_t kVc1BpBit2 = 0x04u; // I/BI: overflags, P: mv_type_mb, B: forward_mb
constexpr uint32_t kVc1BpBit1 = 0x02u; // I/BI: ac_pred,   P: skip_mb,    B: skip_mb
constexpr uint32_t kVc1BpBit0 = 0x01u; // I/BI: field_tx,  P: unused,     B: direct_mb

// Raw-coding bitmask positions matching MSVDX CR_VEC_VC1_FE_PPS1::VC1_FE_RAWCODINGFLAG (7 bits)
constexpr uint32_t kVc1RawMvTypeMb  = 1u << 0;
constexpr uint32_t kVc1RawDirectMb  = 1u << 1;
constexpr uint32_t kVc1RawSkipMb    = 1u << 2;
constexpr uint32_t kVc1RawFieldTx   = 1u << 3;
constexpr uint32_t kVc1RawForwardMb = 1u << 4;
constexpr uint32_t kVc1RawAcPred    = 1u << 5;
constexpr uint32_t kVc1RawOverflags = 1u << 6;

struct Vc1 : FrameInfo {
    // Sequence & Entry-Point header fields
    uint32_t profile = kVc1ProfileAdvanced;
    uint32_t coded_width = 0, coded_height = 0;
    uint32_t max_bframes = 0;
    uint32_t dquant = 0;
    uint32_t quantizer = 0; // 0=implicit, 1=explicit, 2=non-uniform, 3=uniform
    bool interlace = false;
    bool syncmarker = false;
    bool overlap = false;
    bool multires = false;
    bool rangered = false;
    bool finterpflag = false;
    bool tfcntrflag = false;
    bool pulldown = false;
    bool psf = false;
    bool panscan_flag = false;
    bool refdist_flag = false;
    bool loopfilter = false;
    bool fastuvmc = false;
    bool extended_mv = false;
    bool extended_dmv = false;
    bool vstransform = false;
    bool postprocflag = false;
    bool range_mapy_flag = false;
    uint32_t range_mapy = 0;
    bool range_mapuv_flag = false;
    uint32_t range_mapuv = 0;
    bool has_seq = false;

    // Picture header fields
    uint32_t picture_type = kVc1PicI;
    uint32_t frame_coding_mode = kVc1FcmProgressive;
    bool top_field_first = true;
    bool is_first_field = true;
    bool intensity_compensation = false;
    bool range_reduction_frame = false;
    bool rounding_control = false;
    uint32_t condover = 0; // MSVDX coded CONDOVER: 0=none, 2=all, 3=select
    uint32_t b_fraction = 0; // 5-bit BFRACTION table index (0..22)
    uint32_t ref_dist = 0;
    uint32_t num_ref_pics = 0;
    uint32_t ref_field_ind = 0;

    // Motion vector fields
    uint32_t mv_mode = kVc1Mv1Mv;
    uint32_t mv_mode2 = kVc1Mv1Mv;
    uint32_t mv_table = 0;
    uint32_t cbp_table = 0;
    uint32_t mb_mode_table = 0;
    uint32_t two_mv_bp_table = 0;
    uint32_t four_mv_bp_table = 0;
    uint32_t four_mv_switch = 0;
    uint32_t mv_range = 0;
    uint32_t dmv_range = 0;
    uint32_t luma_scale = 0;
    uint32_t luma_shift = 0;

    // Quantizer fields
    uint32_t pquant = 1;
    bool pquantizer = true; // 1=uniform, 0=non-uniform
    bool half_qp = false;
    bool pqindex_gt8 = false;
    bool dq_frame = false;
    uint32_t dq_profile = 0;
    uint32_t dq_edge = 0;
    bool dq_bilevel = false;
    uint32_t alt_pquant = 0;

    // Transform fields
    bool mb_level_tt = false;
    uint32_t frame_level_tt = 0;
    uint32_t transacfrm = 0;
    uint32_t transacfrm2 = 0;
    uint32_t transdctab = 0;

    // Bitplane summary (decoded on demand into DMA buffer by vc1_decode_bitplanes)
    uint32_t bitplane_present = 0; // 3-bit mask: kVc1BpBit{2,1,0}
    uint32_t raw_coding = 0;       // 7-bit mask: kVc1Raw*
    // Bit offset (in unescaped RBDU bits from slice data start `data + offset`) of each coded bitplane
    uint32_t bp_bit_pos[3]{};
    bool bp_coded[3]{}; // true if bitplane i (0=bit0, 1=bit1, 2=bit2) needs decoding from bitstream

    // Slice payload offset info (relative to slice data start `data + offset`)
    uint32_t slice_bit_offset = 0; // bit offset of macroblock layer from first slice byte

    // Reference slot tracking (slots 0..2) and display order
    uint32_t slot = 0;
    uint32_t fwd_slot = 0, bwd_slot = 0;
    bool has_fwd = false, has_bwd = false;
    int32_t anchor_poc = 0;
    int32_t prev_anchor_poc = 0;
    uint32_t b_count = 0;
};

bool parse_vc1(const Vc1& previous, const uint8_t* data, uint32_t size,
               Vc1& out, uint32_t& offset, uint32_t& bytes, bool& idr);

// Decode VC-1 compressed bitplanes (NORM-2/NORM-6/ROW-SKIP/COL-SKIP/DIFF-2/DIFF-6/RAW)
// into MSVDX's 3-plane interleaved 4-bit/MB buffer ((mb_w * mb_h + 1) / 2 bytes).
bool vc1_decode_bitplanes(const Vc1& v, const uint8_t* slice_data, uint32_t slice_bytes,
                          uint8_t* out_bp, uint32_t out_bytes);

} // namespace gpu::video
