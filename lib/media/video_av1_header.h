// AV1 sequence and frame headers (AV1 Bitstream & Decoding Process Specification, sections 5.5, 5.9 and 7.20)
// Copyright (C) 2026-2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/video_av1_dsp.h"
#include "media/video_vp9.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace media::av1_detail {

using vp9_detail::BitReader;

enum FrameType : uint8_t { KEY_FRAME, INTER_FRAME, INTRA_ONLY_FRAME, SWITCH_FRAME };
enum SegmentFeature : uint8_t { SEG_ALT_Q, SEG_ALT_LF, SEG_REF_FRAME = 5, SEG_SKIP, SEG_GLOBALMV, SEG_FEATURES };
enum RestorationType : uint8_t { RESTORE_NONE, RESTORE_WIENER, RESTORE_SGRPROJ, RESTORE_SWITCHABLE };
enum TxMode : uint8_t { ONLY_4X4, TX_MODE_LARGEST, TX_MODE_SELECT };

// The largest picture of level 6, so that a few bytes cannot ask for any amount of memory
inline constexpr uint64_t kMaxPictureSamples = 35651584;

constexpr int tile_log2(uint32_t size, uint32_t target) {
    int k = 0;
    while ((static_cast<uint64_t>(size) << k) < target) ++k;
    return k;
}

struct ColorInfo {
    uint8_t primaries = 2, transfer = 2, matrix = 2; // 2 is unspecified
    bool full_range = false;
};

struct SequenceHeader {
    struct OperatingPoint {
        uint16_t idc = 0;
        bool decoder_model = false;
    };
    uint8_t profile = 0;
    bool still_picture = false, reduced_still = false;
    bool decoder_model_info = false, equal_picture_interval = false;
    uint8_t buffer_delay_length = 0, buffer_removal_time_length = 0, presentation_time_length = 0;
    std::vector<OperatingPoint> operating_points;
    uint8_t width_bits = 0, height_bits = 0;
    uint32_t max_width = 0, max_height = 0;
    bool frame_ids = false;
    uint8_t delta_frame_id_length = 0, frame_id_length = 0;
    bool sb128 = false, filter_intra = false, intra_edge_filter = false;
    bool interintra_compound = false, masked_compound = false, warped_motion = false, dual_filter = false;
    bool order_hint = false, jnt_comp = false, ref_frame_mvs = false;
    uint8_t order_hint_bits = 0;
    uint8_t force_screen_content = 2, force_integer_mv = 2; // 2 is chosen per frame
    bool superres = false, cdef = false, restoration = false, film_grain = false;
    uint8_t bit_depth = 8;
    bool mono = false, separate_uv_delta_q = false;
    uint8_t ss_x = 1, ss_y = 1;
    ColorInfo color;

    int planes() const { return mono ? 1 : 3; }

    int relative_dist(int a, int b) const {
        if (!order_hint) return 0;
        const int half = 1 << (order_hint_bits - 1);
        return ((a - b) & (half - 1)) - ((a - b) & half);
    }

    bool parse(BitReader& br) {
        *this = SequenceHeader{};
        profile = static_cast<uint8_t>(br.read(3));
        if (profile > 2) return false;
        still_picture = br.read(1);
        reduced_still = br.read(1);
        if (reduced_still) {
            if (!still_picture) return false;
            br.read(5); // seq_level_idx
            operating_points.resize(1);
        } else {
            parse_operating_points(br);
        }
        width_bits = static_cast<uint8_t>(br.read(4) + 1);
        height_bits = static_cast<uint8_t>(br.read(4) + 1);
        max_width = br.read(width_bits) + 1;
        max_height = br.read(height_bits) + 1;
        if (!reduced_still) frame_ids = br.read(1);
        if (frame_ids) {
            delta_frame_id_length = static_cast<uint8_t>(br.read(4) + 2);
            frame_id_length = static_cast<uint8_t>(br.read(3) + delta_frame_id_length + 1);
            if (frame_id_length > 16) return false;
        }
        sb128 = br.read(1);
        filter_intra = br.read(1);
        intra_edge_filter = br.read(1);
        if (!reduced_still) {
            interintra_compound = br.read(1);
            masked_compound = br.read(1);
            warped_motion = br.read(1);
            dual_filter = br.read(1);
            order_hint = br.read(1);
            if (order_hint) {
                jnt_comp = br.read(1);
                ref_frame_mvs = br.read(1);
            }
            force_screen_content = br.read(1) ? 2 : static_cast<uint8_t>(br.read(1));
            if (force_screen_content > 0) force_integer_mv = br.read(1) ? 2 : static_cast<uint8_t>(br.read(1));
            if (order_hint) order_hint_bits = static_cast<uint8_t>(br.read(3) + 1);
        }
        superres = br.read(1);
        cdef = br.read(1);
        restoration = br.read(1);
        if (!parse_color(br)) return false;
        film_grain = br.read(1);
        return !br.overrun();
    }

private:
    void parse_operating_points(BitReader& br) {
        if (br.read(1)) { // timing_info_present_flag
            br.read(32);
            br.read(32);
            equal_picture_interval = br.read(1);
            if (equal_picture_interval) br.read_uvlc();
            decoder_model_info = br.read(1);
            if (decoder_model_info) {
                buffer_delay_length = static_cast<uint8_t>(br.read(5) + 1);
                br.read(32);
                buffer_removal_time_length = static_cast<uint8_t>(br.read(5) + 1);
                presentation_time_length = static_cast<uint8_t>(br.read(5) + 1);
            }
        }
        const bool display_delay = br.read(1);
        operating_points.resize(br.read(5) + 1);
        for (OperatingPoint& op : operating_points) {
            op.idc = static_cast<uint16_t>(br.read(12));
            if (br.read(5) > 7) br.read(1); // seq_level_idx, seq_tier
            if (decoder_model_info) op.decoder_model = br.read(1);
            if (op.decoder_model) {
                br.read(buffer_delay_length);
                br.read(buffer_delay_length);
                br.read(1);
            }
            if (display_delay && br.read(1)) br.read(4);
        }
    }

    bool parse_color(BitReader& br) {
        const bool high = br.read(1);
        bit_depth = high ? 10 : 8;
        if (profile == 2 && high && br.read(1)) bit_depth = 12;
        mono = profile != 1 && br.read(1);
        if (br.read(1)) {
            color.primaries = static_cast<uint8_t>(br.read(8));
            color.transfer = static_cast<uint8_t>(br.read(8));
            color.matrix = static_cast<uint8_t>(br.read(8));
        }
        if (mono) {
            color.full_range = br.read(1);
            return true;
        }
        if (color.primaries == 1 && color.transfer == 13 && color.matrix == 0) { // sRGB
            color.full_range = true;
            ss_x = ss_y = 0;
            if (profile == 0 || (profile == 2 && bit_depth != 12)) return false;
        } else {
            color.full_range = br.read(1);
            if (profile == 0) {
                ss_x = ss_y = 1;
            } else if (profile == 1) {
                ss_x = ss_y = 0;
            } else if (bit_depth == 12) {
                ss_x = static_cast<uint8_t>(br.read(1));
                ss_y = ss_x ? static_cast<uint8_t>(br.read(1)) : 0;
            } else {
                ss_x = 1;
                ss_y = 0;
            }
            if (ss_x && ss_y) br.read(2); // chroma_sample_position
        }
        if (color.matrix == 0 && (ss_x || ss_y)) return false;
        separate_uv_delta_q = br.read(1);
        return true;
    }
};

// The uncompressed header and restoration syntax use the same subexponential
// code, with raw bits for global motion and range-coded bits for restoration.
template<class More, class Literal, class Uniform>
inline int read_subexp_with_ref(int low, int high, int k, int ref, More more, Literal literal, Uniform uniform) {
    const int count = high - low;
    int pos = 0, value = 0;
    for (int i = 0;; ++i) {
        const int bits = i ? k + i - 1 : k;
        if (count <= pos + 3 * (1 << bits)) {
            value = pos + uniform(count - pos);
            break;
        }
        if (!more()) {
            value = pos + literal(bits);
            break;
        }
        pos += 1 << bits;
    }
    const int r = ref - low;
    if (2 * r <= count) return low + vp9_detail::inv_recenter_nonneg(value, r);
    return high - 1 - vp9_detail::inv_recenter_nonneg(value, count - 1 - r);
}

struct FrameHeader {
    bool show_existing = false;
    uint8_t existing_idx = 0;
    FrameType type = KEY_FRAME;
    bool show = true, showable = false, error_resilient = true;
    bool disable_cdf_update = false, screen_content = false, intrabc = false, reduced_tx_set = false;
    uint8_t refresh_flags = 0xff, invalid_slots = 0;
    uint16_t frame_id = 0;
    uint8_t order_hint = 0, primary_ref_frame = 7; // PRIMARY_REF_NONE
    uint8_t ref_frame_idx[7] = {}; // LAST through ALTREF to reference slot
    uint8_t ref_order_hint[8] = {}; // indexed by reference name (1..7)
    bool allow_high_precision_mv = false, force_integer_mv = false, use_ref_frame_mvs = false;
    uint8_t interpolation_filter = 0;
    bool is_motion_mode_switchable = false, reference_select = false, skip_mode_present = false;
    uint8_t skip_mode_frame[2] = {};
    bool allow_warped_motion = false;
    uint8_t gm_type[8] = {}; // identity, translation, rotation and zoom, affine
    int32_t gm_params[8][6] = {};
    bool disable_frame_end_update_cdf = false;
    uint16_t context_update_tile_id = 0;
    uint32_t width = 0, height = 0, upscaled_width = 0; // width is the one of the coded frame
    uint8_t superres_denom = 8;
    int mi_cols = 0, mi_rows = 0;

    std::vector<int> tile_col_starts, tile_row_starts; // in units of 4x4 samples, with the end of the last one
    uint8_t tile_cols_log2 = 0, tile_rows_log2 = 0, tile_size_bytes = 4;

    uint8_t base_q = 0;
    int8_t delta_q_dc[3] = {}, delta_q_ac[3] = {};
    bool qmatrix = false;
    uint8_t qm_level[3] = {15, 15, 15};

    bool seg_enabled = false, seg_id_pre_skip = false;
    bool seg_update_map = false, seg_temporal_update = false;
    uint8_t last_active_segment = 0;
    bool seg_feature[8][SEG_FEATURES] = {};
    int16_t seg_data[8][SEG_FEATURES] = {};

    bool delta_q = false, delta_lf = false, delta_lf_multi = false;
    uint8_t delta_q_res = 0, delta_lf_res = 0;
    bool lossless[8] = {}, coded_lossless = false, all_lossless = false;

    uint8_t lf_level[4] = {}, lf_sharpness = 0;
    bool lf_delta = false;
    int8_t lf_ref_deltas[8] = {1, 0, 0, 0, -1, 0, -1, -1}, lf_mode_deltas[2] = {};

    uint8_t cdef_damping = 3, cdef_bits = 0;
    uint8_t cdef_strength[2][8][2] = {}; // luma or chroma, primary and secondary

    RestorationType lr_type[3] = {};
    uint8_t lr_size_log2[3] = {};
    TxMode tx_mode = ONLY_4X4;
    FilmGrain grain;

    int tile_cols() const { return static_cast<int>(tile_col_starts.size()) - 1; }
    int tile_rows() const { return static_cast<int>(tile_row_starts.size()) - 1; }
    bool intra() const { return type == KEY_FRAME || type == INTRA_ONLY_FRAME; }
    bool seg_active(int segment, int feature) const { return seg_enabled && seg_feature[segment][feature]; }

    // Section 7.12.2, without the changes of a block
    int segment_qindex(int segment, int base) const {
        return seg_active(segment, SEG_ALT_Q) ? std::clamp(base + seg_data[segment][SEG_ALT_Q], 0, 255) : base;
    }

    bool parse(BitReader& br, const SequenceHeader& seq, int temporal_id, int spatial_id,
               const FrameHeader* const* refs = nullptr) {
        if (!seq.reduced_still) {
            show_existing = br.read(1);
            if (show_existing) {
                existing_idx = static_cast<uint8_t>(br.read(3));
                if (seq.decoder_model_info && !seq.equal_picture_interval) br.read(seq.presentation_time_length);
                if (!refs || !refs[existing_idx]) return false;
                const FrameHeader& saved = *refs[existing_idx];
                if (seq.frame_ids && br.read(seq.frame_id_length) != saved.frame_id) return false;
                type = saved.type;
                refresh_flags = type == KEY_FRAME ? 0xff : 0;
                return !br.overrun();
            }
            type = static_cast<FrameType>(br.read(2));
            show = br.read(1);
            if (show && seq.decoder_model_info && !seq.equal_picture_interval) br.read(seq.presentation_time_length);
            showable = show ? type != KEY_FRAME : br.read(1) != 0;
            error_resilient = type == SWITCH_FRAME || (type == KEY_FRAME && show) || br.read(1);
        }
        disable_cdf_update = br.read(1);
        screen_content = seq.force_screen_content == 2 ? br.read(1) != 0 : seq.force_screen_content != 0;
        if (screen_content) force_integer_mv = seq.force_integer_mv == 2 ? br.read(1) != 0 : seq.force_integer_mv != 0;
        if (intra()) force_integer_mv = true;
        if (seq.frame_ids) {
            frame_id = static_cast<uint16_t>(br.read(seq.frame_id_length));
            const int mask = (1 << seq.frame_id_length) - 1;
            for (int i = 0; refs && i < 8; ++i) {
                if (refs[i] && ((frame_id - refs[i]->frame_id) & mask) > (1 << seq.delta_frame_id_length))
                    invalid_slots |= 1u << i;
            }
        }
        const bool size_override = type == SWITCH_FRAME || (!seq.reduced_still && br.read(1));
        order_hint = static_cast<uint8_t>(br.read(seq.order_hint_bits));
        if (!intra() && !error_resilient) primary_ref_frame = static_cast<uint8_t>(br.read(3));
        if (seq.decoder_model_info && br.read(1)) {
            for (const auto& op : seq.operating_points) {
                const bool used = op.idc == 0 || (((op.idc >> temporal_id) & 1) && ((op.idc >> (spatial_id + 8)) & 1));
                if (op.decoder_model && used) br.read(seq.buffer_removal_time_length);
            }
        }
        if (!(type == KEY_FRAME && show) && type != SWITCH_FRAME) refresh_flags = static_cast<uint8_t>(br.read(8));
        if (type == INTRA_ONLY_FRAME && refresh_flags == 0xff) return false;
        if ((!intra() || refresh_flags != 0xff) && error_resilient && seq.order_hint) {
            for (int i = 0; i < 8; ++i) {
                const uint32_t hint = br.read(seq.order_hint_bits);
                if (refs && refs[i] && refs[i]->order_hint != hint) invalid_slots |= 1u << i;
            }
        }

        if (!intra() && (!refs || !parse_refs(br, seq, refs))) return false;
        const FrameHeader* primary = primary_ref_frame == 7 ? nullptr : refs[ref_frame_idx[primary_ref_frame]];
        if (!parse_size(br, seq, size_override, refs)) return false;
        if (intra()) {
            if (screen_content && upscaled_width == width) intrabc = br.read(1);
        } else {
            allow_high_precision_mv = !force_integer_mv && br.read(1);
            interpolation_filter = br.read(1) ? 4 : static_cast<uint8_t>(br.read(2));
            is_motion_mode_switchable = br.read(1);
            use_ref_frame_mvs = !error_resilient && seq.ref_frame_mvs && br.read(1);
        }
        disable_frame_end_update_cdf = seq.reduced_still || disable_cdf_update || br.read(1);
        if (!parse_tiles(br, seq)) return false;
        parse_quantization(br, seq);
        parse_segmentation(br, primary);
        parse_deltas(br);
        coded_lossless = true;
        for (int s = 0; s < 8; ++s) {
            lossless[s] = segment_qindex(s, base_q) == 0;
            for (int p = 0; p < 3; ++p) lossless[s] = lossless[s] && !delta_q_dc[p] && !delta_q_ac[p];
            coded_lossless = coded_lossless && lossless[s];
        }
        if (coded_lossless && delta_q) return false;
        all_lossless = coded_lossless && width == upscaled_width;
        parse_loop_filter(br, seq, primary);
        parse_cdef(br, seq);
        parse_restoration(br, seq);
        if (!coded_lossless) tx_mode = br.read(1) ? TX_MODE_SELECT : TX_MODE_LARGEST;
        reference_select = !intra() && br.read(1);
        if (reference_select && seq.order_hint) parse_skip_mode(br, seq);
        allow_warped_motion = !intra() && !error_resilient && seq.warped_motion && br.read(1);
        reduced_tx_set = br.read(1);
        parse_global_motion(br, primary);
        return parse_film_grain(br, seq, refs) && !br.overrun();
    }

private:
    // Section 7.8. Unwrap slot order about the current picture. For equal
    // hints a latest search takes the last slot, an earliest search the first.
    bool short_refs(BitReader& br, const SequenceHeader& seq, const FrameHeader* const* refs) {
        int dist[8], earliest = 0;
        bool used[8] = {};
        for (int i = 0; i < 8; ++i) {
            dist[i] = seq.relative_dist(refs[i] ? refs[i]->order_hint : 0, order_hint);
            if (dist[i] < dist[earliest]) earliest = i;
        }
        int slot[7] = {-1, -1, -1, -1, -1, -1, -1};
        slot[0] = static_cast<int>(br.read(3)); // LAST
        slot[3] = static_cast<int>(br.read(3)); // GOLDEN
        if (dist[slot[0]] >= 0 || dist[slot[3]] >= 0) return false;
        used[slot[0]] = used[slot[3]] = true;
        const auto take = [&](bool backward, bool latest) {
            int best = -1;
            for (int i = 0; i < 8; ++i) {
                if (used[i] || (dist[i] >= 0) != backward) continue;
                if (best < 0 || (latest ? dist[i] >= dist[best] : dist[i] < dist[best])) best = i;
            }
            if (best >= 0) used[best] = true;
            return best;
        };
        slot[6] = take(true, true); // ALTREF
        slot[4] = take(true, false); // BWDREF
        slot[5] = take(true, false); // ALTREF2
        for (int i = 0; i < 7; ++i) {
            if (slot[i] < 0) slot[i] = take(false, true);
            ref_frame_idx[i] = static_cast<uint8_t>(slot[i] < 0 ? earliest : slot[i]);
        }
        return true;
    }

    bool parse_refs(BitReader& br, const SequenceHeader& seq, const FrameHeader* const* refs) {
        const bool abbreviated = seq.order_hint && br.read(1);
        if (abbreviated && !short_refs(br, seq, refs)) return false;
        for (int i = 0; i < 7; ++i) {
            if (!abbreviated) ref_frame_idx[i] = static_cast<uint8_t>(br.read(3));
            const int slot = ref_frame_idx[i];
            if (!refs[slot] || (invalid_slots & (1 << slot))) return false;
            if (seq.frame_ids) {
                const uint32_t delta = br.read(seq.delta_frame_id_length) + 1;
                if (((frame_id - delta) & ((1u << seq.frame_id_length) - 1)) != refs[slot]->frame_id) return false;
            }
            ref_order_hint[i + 1] = refs[slot]->order_hint;
        }
        return !br.overrun();
    }

    void parse_skip_mode(BitReader& br, const SequenceHeader& seq) {
        // Choose the closest earlier picture and the closest later one.
        // If no later picture is available, use two distinct earlier hints.
        const auto nearest = [&](int hint, int sign) {
            int best = 0;
            for (int i = 1; i <= 7; ++i) {
                if (seq.relative_dist(ref_order_hint[i], hint) * sign <= 0) continue;
                if (!best || seq.relative_dist(ref_order_hint[i], ref_order_hint[best]) * sign < 0) best = i;
            }
            return best;
        };
        const int first = nearest(order_hint, -1);
        if (!first) return;
        int second = nearest(order_hint, 1);
        if (!second) second = nearest(ref_order_hint[first], -1);
        if (!second) return;
        skip_mode_frame[0] = static_cast<uint8_t>(std::min(first, second));
        skip_mode_frame[1] = static_cast<uint8_t>(std::max(first, second));
        skip_mode_present = br.read(1);
    }

    void parse_global_motion(BitReader& br, const FrameHeader* primary) {
        constexpr int one = 1 << 16;
        for (int ref = 1; ref <= 7; ++ref) {
            int32_t* params = gm_params[ref];
            params[2] = params[5] = one;
            if (intra() || !br.read(1)) continue;
            const int type = br.read(1) ? 2 : br.read(1) ? 1 : 3;
            gm_type[ref] = static_cast<uint8_t>(type);
            // Parameters are kept in 16-bit fixed point but coded with
            // different precision for translation and affine components.
            const auto param = [&](int i) {
                const int limit = type == 1 ? 1 << (8 + allow_high_precision_mv) : 1 << 12;
                const int prec = i >= 2 ? 15 : type == 1 ? 2 + allow_high_precision_mv : 6;
                const int shift = 16 - prec, diag = (i == 2 || i == 5) ? one : 0;
                const int previous = primary ? primary->gm_params[ref][i] : diag;
                const int delta = read_subexp_with_ref(-limit, limit + 1, 3, (previous - diag) >> shift,
                    [&] { return br.read(1); }, [&](int bits) { return static_cast<int>(br.read(bits)); },
                    [&](int n) { return static_cast<int>(br.read_ns(n)); });
                return diag + delta * (1 << shift);
            };
            if (type >= 2) {
                params[2] = param(2);
                params[3] = param(3);
                params[4] = type == 3 ? param(4) : -params[3];
                params[5] = type == 3 ? param(5) : params[2];
            }
            params[0] = param(0);
            params[1] = param(1);
        }
    }

    bool parse_size(BitReader& br, const SequenceHeader& seq, bool size_override, const FrameHeader* const* refs) {
        const FrameHeader* inherited = nullptr;
        if (!intra() && size_override && !error_resilient) {
            for (uint8_t idx : ref_frame_idx) {
                if (br.read(1)) {
                    inherited = refs[idx];
                    break;
                }
            }
        }
        if (inherited) {
            upscaled_width = inherited->upscaled_width;
            height = inherited->height;
        } else {
            upscaled_width = size_override ? br.read(seq.width_bits) + 1 : seq.max_width;
            height = size_override ? br.read(seq.height_bits) + 1 : seq.max_height;
        }
        // SVT-AV1 writes frames that are larger than the sequence allows, other decoders take them
        if (static_cast<uint64_t>(upscaled_width) * height > kMaxPictureSamples) return false;
        if (seq.superres && br.read(1)) superres_denom = static_cast<uint8_t>(br.read(3) + 9);
        width = (upscaled_width * 8 + superres_denom / 2) / superres_denom;
        if (superres_denom != 8 && width >= upscaled_width) return false;
        mi_cols = static_cast<int>(2 * ((width + 7) >> 3));
        mi_rows = static_cast<int>(2 * ((height + 7) >> 3));
        if (!inherited && br.read(1)) br.read(32); // render_size
        return !br.overrun();
    }

    bool parse_tiles(BitReader& br, const SequenceHeader& seq) {
        const int shift = seq.sb128 ? 5 : 4, size_log2 = shift + 2;
        const int sb_cols = (mi_cols + (1 << shift) - 1) >> shift, sb_rows = (mi_rows + (1 << shift) - 1) >> shift;
        const int max_width_sb = 4096 >> size_log2;
        const int area = sb_rows * sb_cols;
        const int min_log2_cols = tile_log2(static_cast<uint32_t>(max_width_sb), static_cast<uint32_t>(sb_cols));
        const int max_log2_cols = tile_log2(1, static_cast<uint32_t>(std::min(sb_cols, 64)));
        const int max_log2_rows = tile_log2(1, static_cast<uint32_t>(std::min(sb_rows, 64)));
        const int min_log2 = std::max(min_log2_cols, tile_log2((4096u * 2304u) >> (2 * size_log2), static_cast<uint32_t>(area)));
        int cols_log2 = min_log2_cols, rows_log2 = 0;
        tile_col_starts.clear();
        tile_row_starts.clear();
        if (br.read(1)) { // uniform_tile_spacing_flag
            while (cols_log2 < max_log2_cols && br.read(1)) ++cols_log2;
            const int w = (sb_cols + (1 << cols_log2) - 1) >> cols_log2;
            for (int s = 0; s < sb_cols; s += w) tile_col_starts.push_back(s << shift);
            rows_log2 = std::max(min_log2 - cols_log2, 0);
            while (rows_log2 < max_log2_rows && br.read(1)) ++rows_log2;
            const int h = (sb_rows + (1 << rows_log2) - 1) >> rows_log2;
            for (int s = 0; s < sb_rows; s += h) tile_row_starts.push_back(s << shift);
        } else {
            int widest = 1;
            for (int s = 0; s < sb_cols;) {
                tile_col_starts.push_back(s << shift);
                const int w = static_cast<int>(br.read_ns(static_cast<uint32_t>(std::min(sb_cols - s, max_width_sb)))) + 1;
                widest = std::max(widest, w);
                s += w;
            }
            cols_log2 = tile_log2(1, static_cast<uint32_t>(tile_col_starts.size()));
            const int max_area = min_log2 > 0 ? area >> (min_log2 + 1) : area, max_height = std::max(max_area / widest, 1);
            for (int s = 0; s < sb_rows;) {
                tile_row_starts.push_back(s << shift);
                s += static_cast<int>(br.read_ns(static_cast<uint32_t>(std::min(sb_rows - s, max_height)))) + 1;
            }
            rows_log2 = tile_log2(1, static_cast<uint32_t>(tile_row_starts.size()));
        }
        if (tile_col_starts.size() > 64 || tile_row_starts.size() > 64) return false;
        tile_col_starts.push_back(mi_cols);
        tile_row_starts.push_back(mi_rows);
        tile_cols_log2 = static_cast<uint8_t>(cols_log2);
        tile_rows_log2 = static_cast<uint8_t>(rows_log2);
        if (cols_log2 > 0 || rows_log2 > 0) {
            context_update_tile_id = static_cast<uint16_t>(br.read(static_cast<unsigned>(cols_log2 + rows_log2)));
            if (context_update_tile_id >= tile_cols() * tile_rows()) return false;
            tile_size_bytes = static_cast<uint8_t>(br.read(2) + 1);
        }
        return !br.overrun();
    }

    void parse_quantization(BitReader& br, const SequenceHeader& seq) {
        const auto delta = [&] { return static_cast<int8_t>(br.read(1) ? br.read_su(7) : 0); };
        base_q = static_cast<uint8_t>(br.read(8));
        delta_q_dc[0] = delta();
        if (!seq.mono) {
            const bool diff = seq.separate_uv_delta_q && br.read(1);
            delta_q_dc[1] = delta();
            delta_q_ac[1] = delta();
            delta_q_dc[2] = diff ? delta() : delta_q_dc[1];
            delta_q_ac[2] = diff ? delta() : delta_q_ac[1];
        }
        qmatrix = br.read(1);
        if (qmatrix) {
            qm_level[0] = static_cast<uint8_t>(br.read(4));
            qm_level[1] = static_cast<uint8_t>(br.read(4));
            qm_level[2] = seq.separate_uv_delta_q ? static_cast<uint8_t>(br.read(4)) : qm_level[1];
        }
    }

    void parse_segmentation(BitReader& br, const FrameHeader* primary) {
        static constexpr uint8_t kBits[SEG_FEATURES] = {8, 6, 6, 6, 6, 3, 0, 0};
        static constexpr int kMax[SEG_FEATURES] = {255, 63, 63, 63, 63, 7, 0, 0};
        seg_enabled = br.read(1);
        if (!seg_enabled) return;
        seg_update_map = !primary || br.read(1);
        seg_temporal_update = primary && seg_update_map && br.read(1);
        if (primary && !br.read(1)) {
            seg_id_pre_skip = primary->seg_id_pre_skip;
            last_active_segment = primary->last_active_segment;
            std::memcpy(seg_feature, primary->seg_feature, sizeof(seg_feature));
            std::memcpy(seg_data, primary->seg_data, sizeof(seg_data));
            return;
        }
        for (int s = 0; s < 8; ++s) {
            for (int f = 0; f < SEG_FEATURES; ++f) {
                seg_feature[s][f] = br.read(1);
                if (!seg_feature[s][f]) continue;
                const int v = f < SEG_REF_FRAME ? br.read_su(kBits[f] + 1u) : static_cast<int>(br.read(kBits[f]));
                seg_data[s][f] = static_cast<int16_t>(std::clamp(v, f < SEG_REF_FRAME ? -kMax[f] : 0, kMax[f]));
                last_active_segment = static_cast<uint8_t>(s);
                seg_id_pre_skip = seg_id_pre_skip || f >= SEG_REF_FRAME;
            }
        }
    }

    void parse_deltas(BitReader& br) {
        delta_q = base_q > 0 && br.read(1);
        if (!delta_q) return;
        delta_q_res = static_cast<uint8_t>(br.read(2));
        delta_lf = !intrabc && br.read(1);
        if (!delta_lf) return;
        delta_lf_res = static_cast<uint8_t>(br.read(2));
        delta_lf_multi = br.read(1);
    }

    void parse_loop_filter(BitReader& br, const SequenceHeader& seq, const FrameHeader* primary) {
        if (coded_lossless || intrabc) return;
        if (primary) {
            std::memcpy(lf_ref_deltas, primary->lf_ref_deltas, sizeof(lf_ref_deltas));
            std::memcpy(lf_mode_deltas, primary->lf_mode_deltas, sizeof(lf_mode_deltas));
        }
        lf_level[0] = static_cast<uint8_t>(br.read(6));
        lf_level[1] = static_cast<uint8_t>(br.read(6));
        if (!seq.mono && (lf_level[0] || lf_level[1])) {
            lf_level[2] = static_cast<uint8_t>(br.read(6));
            lf_level[3] = static_cast<uint8_t>(br.read(6));
        }
        lf_sharpness = static_cast<uint8_t>(br.read(3));
        lf_delta = br.read(1);
        if (!lf_delta || !br.read(1)) return;
        for (int8_t& d : lf_ref_deltas)
            if (br.read(1)) d = static_cast<int8_t>(br.read_su(7));
        for (int8_t& d : lf_mode_deltas)
            if (br.read(1)) d = static_cast<int8_t>(br.read_su(7));
    }

    void parse_cdef(BitReader& br, const SequenceHeader& seq) {
        if (coded_lossless || intrabc || !seq.cdef) return;
        cdef_damping = static_cast<uint8_t>(br.read(2) + 3);
        cdef_bits = static_cast<uint8_t>(br.read(2));
        for (int i = 0; i < 1 << cdef_bits; ++i) {
            for (int c = 0; c < (seq.mono ? 1 : 2); ++c) {
                cdef_strength[c][i][0] = static_cast<uint8_t>(br.read(4));
                const uint32_t sec = br.read(2);
                cdef_strength[c][i][1] = static_cast<uint8_t>(sec == 3 ? 4 : sec);
            }
        }
    }

    void parse_restoration(BitReader& br, const SequenceHeader& seq) {
        static constexpr RestorationType kRemap[4] = {RESTORE_NONE, RESTORE_SWITCHABLE, RESTORE_WIENER, RESTORE_SGRPROJ};
        if (all_lossless || intrabc || !seq.restoration) return;
        bool used = false, used_chroma = false;
        for (int p = 0; p < seq.planes(); ++p) {
            lr_type[p] = kRemap[br.read(2)];
            used = used || lr_type[p] != RESTORE_NONE;
            used_chroma = used_chroma || (p && lr_type[p] != RESTORE_NONE);
        }
        if (!used) return;
        uint32_t shift = br.read(1);
        if (seq.sb128) ++shift;
        else if (shift) shift += br.read(1);
        const uint32_t uv_shift = seq.ss_x && seq.ss_y && used_chroma ? br.read(1) : 0;
        lr_size_log2[0] = static_cast<uint8_t>(6 + shift);
        lr_size_log2[1] = lr_size_log2[2] = static_cast<uint8_t>(6 + shift - uv_shift);
    }

    bool parse_film_grain(BitReader& br, const SequenceHeader& seq, const FrameHeader* const* refs) {
        if (!seq.film_grain || (!show && !showable) || !br.read(1)) return true;
        grain.apply = true;
        grain.seed = static_cast<uint16_t>(br.read(16));
        if (type == INTER_FRAME && !br.read(1)) {
            const uint8_t idx = static_cast<uint8_t>(br.read(3));
            for (uint8_t slot : ref_frame_idx) {
                if (slot != idx) continue;
                const uint16_t seed = grain.seed;
                grain = refs[slot]->grain;
                grain.seed = seed;
                return true;
            }
            return false;
        }
        static constexpr uint32_t kMaxPoints[3] = {14, 10, 10};
        const auto points = [&](int p) {
            const uint32_t n = br.read(4);
            if (n > kMaxPoints[p]) return false;
            for (uint32_t i = 0; i < n; ++i) {
                for (uint8_t& v : grain.point[p][i]) v = static_cast<uint8_t>(br.read(8));
                if (i && grain.point[p][i][0] <= grain.point[p][i - 1][0]) return false;
            }
            grain.points[p] = static_cast<uint8_t>(n);
            return true;
        };
        if (!points(0)) return false;
        grain.chroma_from_luma = !seq.mono && br.read(1);
        if (!seq.mono && !grain.chroma_from_luma && !(seq.ss_x && seq.ss_y && !grain.points[0])) {
            if (!points(1) || !points(2)) return false;
            if (seq.ss_x && seq.ss_y && !grain.points[1] != !grain.points[2]) return false;
        }
        grain.scaling_shift = static_cast<uint8_t>(br.read(2) + 8);
        grain.lag = static_cast<uint8_t>(br.read(2));
        const int positions = 2 * grain.lag * (grain.lag + 1);
        for (int p = 0; p < 3; ++p) {
            if (!grain.points[p] && !(p && grain.chroma_from_luma)) continue;
            const int n = positions + (p && grain.points[0]);
            for (int i = 0; i < n; ++i) grain.coef[p][i] = static_cast<int8_t>(static_cast<int>(br.read(8)) - 128);
        }
        grain.ar_shift = static_cast<uint8_t>(br.read(2) + 6);
        grain.scale_shift = static_cast<uint8_t>(br.read(2));
        for (int c = 0; c < 2; ++c) {
            if (!grain.points[c + 1]) continue;
            grain.mult[c] = static_cast<int16_t>(static_cast<int>(br.read(8)) - 128);
            grain.luma_mult[c] = static_cast<int16_t>(static_cast<int>(br.read(8)) - 128);
            grain.offset[c] = static_cast<int16_t>(static_cast<int>(br.read(9)) - 256);
        }
        grain.overlap = br.read(1);
        grain.clip = br.read(1);
        return true;
    }
};

} // namespace media::av1_detail
