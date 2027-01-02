// Kaby Lake HCP long-format HEVC decode. Intel PRM volumes 2a and 10.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "hcp.h"
#include "video/decode.h"

namespace fb::gen8::hevc {
using gpu::video::Hevc;

// Scaling lists are disabled in the parser's Main and Main 10 subset. The HCP still
// needs every matrix loaded, including the separate DC values at 16/32.
inline bool picture(hcp::Batch& b, const Hevc& h) {
    for (unsigned size = 0; size < 4; ++size) {
        for (unsigned inter = 0; inter < 2; ++inter) {
            for (unsigned plane = 0; plane < (size == 3 ? 1u : 3u); ++plane) {
                auto* q = b.command(0x04, 18); // HCP_QM_STATE
                if (!q) return false;
                q[1] = inter | (size << 1) | (plane << 3) | (size >= 2 ? 16 << 5 : 0);
                for (unsigned j = 2; j < (size ? 18u : 6u); ++j) q[j] = 0x10101010;
            }
        }
    }

    auto* p = b.command(0x10, 31); // HCP_PIC_STATE
    if (!p) return false;
    p[1] = ((h.width >> h.min_cb) - 1) | (((h.height >> h.min_cb) - 1) << 16);
    p[2] = (h.min_cb - 3) | ((h.min_cb + h.diff_cb - 3) << 2) |
           ((h.min_tb - 2) << 4) | ((h.min_tb + h.diff_tb - 2) << 6);
    p[4] = (h.sao << 3) | (h.cu_qp_delta << 5) | (h.qp_depth << 6) | (h.constrained << 9) |
           (h.parallel_merge << 10) | (h.sign_hiding << 13) | (h.wpp << 16) |
           (h.weighted_bipred << 18) | (h.weighted_pred << 19) | (h.transform_skip << 22) |
           (h.amp << 23) | (h.bypass << 25) | (h.smoothing << 26);
    const unsigned depth_minus8 = h.ten_bit ? 2 : 0;
    p[5] = (h.cb & 31) | ((h.cr & 31) << 5) | (h.intra_depth << 10) | (h.inter_depth << 13) |
           (depth_minus8 << 24) | (depth_minus8 << 27);
    return true;
}

inline bool emit(hcp::Batch& b, const gpu::video::AccessUnit& pic,
                 const gpu::video::AccessUnit&, const uint8_t* data) {
    const auto& h = pic.hevc;
    const auto& s = h.slice;
    if (!data || !h.valid_extent() || h.format != gpu::video::Format::NV12 ||
        s.qp < (h.ten_bit ? -12 : 0) || s.qp > 51 ||
        h.min_cb < 3 || h.min_cb > 6 || h.slot > gpu::video::max_hevc_refs || h.num_refs > gpu::video::max_hevc_refs + 1 ||
        s.type > 2 || s.header_bytes < 6 || s.header_bytes > 65535 || s.header_bytes >= pic.size ||
        pic.size > gpu::video::max_access_unit || data[0] || data[1] || data[2] != 1) return false;

    // H.265 8.3.4. The parser preserves nearest-first order within each
    // direction. L0 takes past pictures first, L1 future pictures first.
    // Without list modification the sequence repeats to fill the list.
    const Hevc::Ref* refs[2][15];
    const unsigned lists = 2 - s.type;
    if (lists && (!s.max_merge || s.max_merge > 5)) return false;
    bool low_delay = lists != 0;
    unsigned collocated = 0;
    for (unsigned l = 0; l < lists; ++l) {
        const unsigned count = s.active[l];
        if (!count || count > 15) return false;
        unsigned n = 0;
        for (unsigned pass = 0; pass < 2; ++pass) {
            for (unsigned i = 0; i < h.num_refs && n < count; ++i) {
                const auto& r = h.refs[i];
                if (!r.used || (r.poc > h.poc) != bool(l ^ pass)) continue;
                if (r.slot > gpu::video::max_hevc_refs || r.slot == h.slot) return false;
                refs[l][n++] = &r;
                if (r.poc >= h.poc) low_delay = false;
            }
        }
        if (!n) return false;
        for (unsigned i = n; i < count; ++i) refs[l][i] = refs[l][i - n];
        if (s.temporal && l == !s.from_l0) {
            if (s.collocated >= count) return false;
            collocated = refs[l][s.collocated]->slot;
        }
    }

    if (!picture(b, h)) return false;
    auto* slice = b.command(0x14, 11); // HCP_SLICE_STATE, one slice per frame
    if (!slice) return false;
    // Main 10 permits negative SliceQpY. HCP uses a separate sign bit.
    const unsigned qp = s.qp < 0 ? -s.qp : s.qp;
    slice[3] = s.type | (1 << 2) | ((s.qp < 0) << 3) | (s.temporal << 5) | (qp << 6) |
               ((s.cb & 31) << 12) | ((s.cr & 31) << 17);
    slice[4] = s.disabled | ((s.tc & 15) << 1) | ((s.beta & 15) << 5) |
               (s.loop_filter << 10) | (s.sao_chroma << 11) | (s.sao_luma << 12) |
               (s.mvd_l1_zero << 13) | (low_delay << 14) | ((s.temporal && s.from_l0) << 15) |
               (s.chroma_denom << 16) | (s.luma_denom << 19) | (s.cabac_init << 22) |
               (lists ? (s.max_merge - 1) << 23 : 0) | (collocated << 26);
    slice[5] = s.header_bytes;

    for (unsigned l = 0; l < lists; ++l) {
        auto* idx = b.command(0x12, 18); // HCP_REF_IDX_STATE
        if (!idx) return false;
        idx[1] = l | ((s.active[l] - 1) << 1);
        for (unsigned i = 0; i < s.active[l]; ++i) {
            const auto& r = *refs[l][i];
            const auto& w = s.weights[l][i];
            const int64_t tb = int64_t(h.poc) - r.poc;
            idx[2 + i] = uint8_t(tb < -128 ? -128 : tb > 127 ? 127 : tb) |
                         (r.slot << 8) | (w.chroma << 11) | (w.luma << 12);
        }
    }
    if (s.type == 0 ? h.weighted_bipred : h.weighted_pred) {
        for (unsigned l = 0; l < lists; ++l) {
            auto* wp = b.command(0x13, 34); // HCP_WEIGHTOFFSET_STATE
            if (!wp) return false;
            wp[1] = l;
            for (unsigned i = 0; i < s.active[l]; ++i) {
                const auto& w = s.weights[l][i];
                auto pair = [&](unsigned j) -> uint32_t {
                    return uint8_t(w.delta[j]) | (uint8_t(w.offset[j]) << 8);
                };
                wp[2 + i] = pair(0);
                wp[18 + i] = pair(1) | (pair(2) << 16);
            }
        }
    }

    auto* bsd = b.command(0x20, 3); // HCP_BSD_OBJECT, from the Annex B prefix
    if (!bsd) return false;
    bsd[1] = pic.size;
    return true;
}
} // namespace fb::gen8::hevc
