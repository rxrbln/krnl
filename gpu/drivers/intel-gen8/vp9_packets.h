// Kaby Lake HCP VP9 decode. Intel PRM volumes 2a (commands) and 10 (probability layout).
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "hcp.h"
#include "video/decode.h"
#include "media/video_vp9_tables.h"

namespace fb::gen8::vp9 {
using gpu::video::AccessUnit;
using gpu::video::Vp9;
namespace tab = media::vp9_detail::tab;

// One 32-cacheline probability table per VP9 frame context. An extra page
// holds temporary intra probabilities or a non-refreshing frame's input.
constexpr unsigned table_size = 2048, stride = 4096, scratch = 4;
constexpr unsigned inter = 1667, partition = 1756, chroma = 1920, segmentation = 2010;

inline bool intra(const Vp9& h) { return h.key_frame || h.intra_only; }

inline unsigned context(const Vp9& h) {
    return intra(h) || !h.refresh_context ? scratch : h.context_idx;
}

// Intel's Stream-in Probability Table packs only the defined contexts of
// each transform size and coefficient band, then pads to a cache line.
inline void defaults(uint8_t* p) {
    using namespace tab;
    __builtin_memset(p, 0, table_size);
    unsigned offset = 0;
    for (unsigned size = 1; size <= 3; ++size)
        for (auto& row : default_tx_probs[size]) {
            __builtin_memcpy(p + offset, row, size);
            offset += size;
        }
    offset = 64;
    for (auto& size : default_coef_probs)
        for (auto& plane : size)
            for (auto& ref : plane)
                for (unsigned band = 0; band < 6; ++band) {
                    const unsigned bytes = band ? 18 : 9;
                    __builtin_memcpy(p + offset, ref[band], bytes);
                    offset += bytes;
                }

    auto copy = [p](unsigned pos, const auto& values) {
        __builtin_memcpy(p + pos, &values, sizeof(values));
    };
    copy(1664, default_skip_prob);
    copy(inter, default_inter_mode_probs);
    copy(1688, default_interp_filter_probs);
    copy(1696, default_is_inter_prob);
    copy(1700, default_comp_mode_prob);
    copy(1705, default_single_ref_prob);
    copy(1715, default_comp_ref_prob);
    copy(1720, default_y_mode_probs);
    copy(partition, default_partition_probs);
    copy(1804, default_mv_joint_probs);
    for (unsigned i = 0; i < 2; ++i) {
        unsigned base = 1807 + i * 22;
        p[base] = default_mv_sign_prob[i];
        copy(base + 1, default_mv_class_probs[i]);
        p[base + 11] = default_mv_class0_bit_prob[i];
        copy(base + 12, default_mv_bits_prob[i]);
    }
    // Bytes 1851..1872 follow VP9 mv_probs() order on 5916, even
    // where PRM vol. 10 lists different offsets. Each component's
    // class-zero values precede its other classes in both passes.
    for (unsigned i = 0; i < 2; ++i) {
        copy(1851 + i * 9, default_mv_class0_fr_probs[i]);
        copy(1857 + i * 9, default_mv_fr_probs[i]);
        p[1869 + i * 2] = default_mv_class0_hp_prob[i];
        p[1870 + i * 2] = default_mv_hp_prob[i];
    }
    copy(chroma, default_uv_mode_probs);
    __builtin_memset(p + segmentation, 255, 10);
}

// Called only after the last VCS fence. VP9 6.2 resets contexts before
// forcing the selected index to zero, even for a single-context reset.
inline void prepare(uint8_t* pages, const Vp9& h, const Vp9& prev) {
    auto* temp = pages + scratch * stride;
    if (h.key_frame || h.error_resilient || (h.intra_only && h.reset_context == 3)) {
        defaults(pages);
        for (unsigned i = 1; i < 4; ++i)
            __builtin_memcpy(pages + i * stride, pages, table_size);
    } else {
        // Intra pictures use fixed partition and UV mode probabilities.
        // Only TX, coefficient and skip updates survive in context zero.
        if (intra(prev) && prev.refresh_context) __builtin_memcpy(pages, temp, inter);
        if (h.intra_only && h.reset_context == 2) defaults(pages + h.context_idx * stride);
    }
    auto* p = pages + context(h) * stride;
    if (intra(h)) {
        __builtin_memcpy(p, pages, inter);
        __builtin_memset(p + inter, 0, table_size - inter);
        __builtin_memcpy(p + partition, tab::kf_partition_probs, sizeof(tab::kf_partition_probs));
        __builtin_memcpy(p + chroma, tab::kf_uv_mode_probs, sizeof(tab::kf_uv_mode_probs));
    } else if (p == temp) {
        unsigned idx = h.error_resilient ? 0 : h.context_idx;
        __builtin_memcpy(p, pages + idx * stride, table_size);
    }
    // Segment probabilities belong to the uncompressed header, outside
    // the four adaptive contexts.
    if (h.seg_enabled && h.seg_update_map) {
        __builtin_memcpy(p + segmentation, h.seg_tree_probs, 7);
        __builtin_memcpy(p + segmentation + 7, h.seg_pred_probs, 3);
    } else {
        __builtin_memset(p + segmentation, 255, 10);
    }
}

inline unsigned clip(int value, int max) {
    return value < 0 ? 0 : value > max ? max : value;
}

// HCP_VP9_SEGMENT_STATE takes dequantizers and the final loop-filter
// levels for all reference/mode pairs, not the coded deltas (VP9 8.6, 8.8).
inline void segment(uint32_t* s, const Vp9& h, unsigned id) {
    const auto* enabled = h.seg_feature_enabled[id];
    const auto* data = h.seg_feature_data[id];
    auto adjust = [&](unsigned feature, int base, int max) {
        if (!h.seg_enabled || !enabled[feature]) return unsigned(base);
        return clip((h.seg_abs ? 0 : base) + data[feature], max);
    };
    s[1] = id;
    if (h.seg_enabled) {
        s[2] = enabled[3];
        if (enabled[2] && !intra(h)) s[2] |= 8u | (unsigned(data[2]) << 1);
    }
    if (h.lf_level) {
        const int level = adjust(1, h.lf_level, 63);
        const int scale = 1 << (h.lf_level >> 5);
        for (unsigned ref = 0; ref < 4; ++ref)
            for (unsigned mode = 0; mode < 2; ++mode) {
                int delta = h.lf_ref_deltas[ref] + (ref ? h.lf_mode_deltas[mode] : 0);
                unsigned value = clip(level + (h.lf_delta_enabled ? delta * scale : 0), 63);
                s[3 + ref / 2] |= value << ((ref % 2) * 16 + mode * 8);
            }
    }
    const int q = adjust(0, h.base_q, 255);
    const auto dc = tab::dc_qlookup[h.ten_bit], ac = tab::ac_qlookup[h.ten_bit];
    s[5] = dc[clip(q + h.delta_q_y_dc, 255)] | (ac[q] << 16);
    s[6] = dc[clip(q + h.delta_q_uv_dc, 255)] | (ac[clip(q + h.delta_q_uv_ac, 255)] << 16);
}

inline bool emit(hcp::Batch& b, const AccessUnit& pic, const AccessUnit& prev,
                 const uint8_t*, uint8_t* probabilities) {
    const auto& h = pic.vp9;
    const auto& last = prev.vp9;
    if (!probabilities || h.show_existing || !h.valid_extent() || h.context_idx > 3 ||
        !h.uncompressed_size || !h.header_size || unsigned(h.uncompressed_size) + h.header_size >= pic.size)
        return false;

    for (unsigned i = 0; i < (h.seg_enabled ? 8u : 1u); ++i) {
        auto* s = b.command(0x32, 8);
        if (!s) return false;
        segment(s, h, i);
    }
    auto* p = b.command(0x30, 13); // HCP_VP9_PIC_STATE, decoder ends at DW12
    if (!p) return false;
    const bool adapt = !h.error_resilient && !h.parallel_mode;
    const bool temporal_mv = h.use_prev_mvs && !intra(last);
    const bool independent = intra(h) || h.error_resilient;
    p[1] = ((h.width - 1) | 7u) | (((h.height - 1) | 7u) << 16);
    p[2] = unsigned(!h.key_frame) | (adapt << 1) | (h.intra_only << 2) | (h.high_precision_mv << 3) |
           (h.frame_filter << 4) | (h.sign_bias[1] << 7) | (h.sign_bias[2] << 8) |
           (h.sign_bias[3] << 9) | (temporal_mv << 10) | ((!last.key_frame && last.width) << 13) |
           (h.refresh_context << 14) | (h.error_resilient << 15) | (h.parallel_mode << 16) |
           (h.lf_level << 17) | (h.lf_sharpness << 23) | (h.seg_enabled << 26) |
           (h.seg_update_map << 27) | ((h.seg_temporal && !intra(h)) << 28) | (h.lossless << 29) |
           ((h.seg_enabled && h.seg_update_map) << 30) | (unsigned(independent) << 31);
    p[3] = h.tile_cols_log2 | (h.tile_rows_log2 << 8);
    if (h.ten_bit) p[3] |= (2u << 28) | (2u << 24); // Profile Level, BitDepthMinus8
    if (!intra(h)) {
        for (unsigned i = 0; i < 3; ++i) {
            p[4 + i] = 0x40004000; // fixed-size references, unity in U2.14
            p[7 + i] = (h.width - 1) | ((h.height - 1) << 16);
        }
    }
    p[10] = h.uncompressed_size | (unsigned(h.header_size) << 16);
    p[11] = 2; // default post-Dec13 motion compensation scaling

    auto* bsd = b.command(0x20, 3); // HCP_BSD_OBJECT, one per frame
    if (!bsd) return false;
    bsd[1] = pic.size - h.uncompressed_size;
    bsd[2] = h.uncompressed_size;
    prepare(probabilities, h, last);
    return true;
}
} // namespace fb::gen8::vp9
