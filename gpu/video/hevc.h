// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Progressive Main and Main 10, one independent slice per Annex B access unit.
// Keep all reference marking in the parser, independent of GPU slot encoding.
#pragma once
#include "video/frame.h"

namespace gpu::video {
constexpr unsigned max_hevc_refs = 6;
struct Hevc : FrameInfo {
    uint32_t sps = 0, pps = 0, max_refs = 0, poc_bits = 0;
    uint32_t min_cb = 0, diff_cb = 0, min_tb = 0, diff_tb = 0;
    uint32_t inter_depth = 0, intra_depth = 0;
    bool amp = false, sao = false, temporal_mvp = false, smoothing = false;
    bool sign_hiding = false, cabac_init = false, constrained = false, transform_skip = false;
    bool cu_qp_delta = false, chroma_offsets = false, weighted_pred = false, weighted_bipred = false;
    bool bypass = false, wpp = false, loop_filter = false, deblock_override = false, deblock_disabled = false;
    uint32_t extra_bits = 0, l0 = 0, l1 = 0, qp_depth = 0, parallel_merge = 0;
    int32_t qp = 0, cb = 0, cr = 0, beta = 0, tc = 0;

    struct Ref { int32_t poc; uint32_t slot; bool used; };
    Ref refs[max_hevc_refs + 1]{};
    uint32_t num_refs = 0, slot = 0, rps_bits = 0;
    int32_t prev_tid0 = 0;
    bool reference = false;

    // Short-format decoders consume the slice header themselves. Preserve
    // its effective values for engines with a long-format interface too.
    struct Slice {
        uint32_t header_bytes = 0, type = 0, active[2]{}, collocated = 0, max_merge = 0;
        bool temporal = false, from_l0 = true, mvd_l1_zero = false, cabac_init = false;
        bool sao_luma = false, sao_chroma = false, disabled = false, loop_filter = false;
        int32_t qp = 0, cb = 0, cr = 0, beta = 0, tc = 0;
        uint32_t luma_denom = 0, chroma_denom = 0;
        struct Weight {
            bool luma, chroma;
            int8_t delta[3], offset[3]; // Y, Cb, Cr
        } weights[2][15]{};
    } slice;
};

bool parse_hevc(const Hevc& previous, const uint8_t* data, uint32_t size,
                Hevc& h, uint32_t& offset, uint32_t& bytes, bool& idr);
} // namespace gpu::video
