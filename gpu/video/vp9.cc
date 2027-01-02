// VP9 Bitstream & Decoding Process Specification v0.7, sections 6.2, 7.2 and 8.10.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "vp9.h"

namespace gpu::video {
namespace {
struct Header {
    const uint8_t* data;
    uint32_t size, bit = 0;
    bool ok = true;

    unsigned read(unsigned n = 1) {
        if (n > size * 8 - bit) {
            ok = false;
            return 0;
        }
        unsigned value = 0;
        while (n--) {
            value = (value << 1) | ((data[bit / 8] >> (7 - bit % 8)) & 1);
            ++bit;
        }
        return value;
    }

    int delta(unsigned n) {
        int v = read(n);
        return read() ? -v : v;
    }
};

bool geometry(Header& b, const Vp9& prev, Vp9& h) {
    h.key_frame = !b.read();
    h.show_frame = b.read();
    h.error_resilient = b.read();
    if (!h.key_frame) {
        if (!prev.width) return false; // require a key frame on open
        h.intra_only = !h.show_frame && b.read();
        if (!h.error_resilient) h.reset_context = b.read(2);
    }

    bool from_ref = false;
    if (h.key_frame || h.intra_only) {
        if (b.read(24) != 0x498342) return false;
        // Intra-only pictures omit color_config only in profile 0.
        const bool colour = h.key_frame || h.ten_bit;
        if (h.ten_bit && b.read()) return false; // ten_or_twelve_bit
        // VP9 colour space to ISO/IEC 23091-2 matrix coefficients.
        constexpr uint8_t matrix[] = {2, 6, 1, 6, 7, 9};
        unsigned cs = colour ? b.read(3) : 1;
        if (cs >= sizeof(matrix)) return false;
        h.matrix = matrix[cs];
        h.full_range = colour && b.read();
        h.refresh_flags = h.key_frame ? 255 : b.read(8);
    } else {
        h.matrix = prev.matrix;
        h.full_range = prev.full_range;
        h.refresh_flags = b.read(8);
        for (unsigned i = 0; i < 3; ++i) {
            h.refs[i] = prev.slots[b.read(3)];
            unsigned bias = b.read();
            if (!h.error_resilient) h.sign_bias[i + 1] = bias;
        }
        // A session has a single coded size, shared by every reference.
        from_ref = b.read() || b.read() || b.read();
        h.use_prev_mvs = !h.error_resilient && prev.show_frame;
    }
    h.visible_width = h.width = from_ref ? prev.width : b.read(16) + 1;
    h.visible_height = h.height = from_ref ? prev.height : b.read(16) + 1;
    if (!h.valid_extent() || ((h.width | h.height) & 1)) return false;
    if (prev.width && (prev.width != h.width || prev.height != h.height)) return false;
    if (b.read()) b.read(32); // render dimensions do not affect reconstruction
    if (!h.key_frame && !h.intra_only) {
        h.high_precision_mv = b.read();
        constexpr uint8_t filter[] = {1, 0, 2, 3};
        h.frame_filter = b.read() ? 4 : filter[b.read(2)];
    }
    return b.ok;
}

void filters(Header& b, const Vp9& prev, Vp9& h) {
    // setup_past_independence resets the persistent deltas and segment features.
    if (!h.key_frame && !h.intra_only && !h.error_resilient) {
        __builtin_memcpy(h.lf_ref_deltas, prev.lf_ref_deltas, sizeof(h.lf_ref_deltas));
        __builtin_memcpy(h.lf_mode_deltas, prev.lf_mode_deltas, sizeof(h.lf_mode_deltas));
        __builtin_memcpy(h.seg_feature_enabled, prev.seg_feature_enabled, sizeof(h.seg_feature_enabled));
        __builtin_memcpy(h.seg_feature_data, prev.seg_feature_data, sizeof(h.seg_feature_data));
        h.seg_abs = prev.seg_abs;
    }
    h.lf_level = b.read(6);
    h.lf_sharpness = b.read(3);
    h.lf_delta_enabled = b.read();
    if (h.lf_delta_enabled && b.read()) {
        for (auto& d : h.lf_ref_deltas) if (b.read()) d = b.delta(6);
        for (auto& d : h.lf_mode_deltas) if (b.read()) d = b.delta(6);
    }
    h.base_q = b.read(8);
    if (b.read()) h.delta_q_y_dc = b.delta(4);
    if (b.read()) h.delta_q_uv_dc = b.delta(4);
    if (b.read()) h.delta_q_uv_ac = b.delta(4);
    h.lossless = !h.base_q && !h.delta_q_y_dc && !h.delta_q_uv_dc && !h.delta_q_uv_ac;

    h.seg_enabled = b.read();
    if (!h.seg_enabled) return;
    h.seg_update_map = b.read();
    if (h.seg_update_map) {
        for (auto& p : h.seg_tree_probs) p = b.read() ? b.read(8) : 255;
        h.seg_temporal = b.read();
        for (auto& p : h.seg_pred_probs) p = h.seg_temporal && b.read() ? b.read(8) : 255;
    }
    if (!b.read()) return; // segmentation_update_data
    h.seg_abs = b.read();
    for (unsigned i = 0; i < 8; ++i) {
        for (unsigned j = 0; j < 4; ++j) {
            h.seg_feature_enabled[i][j] = b.read();
            int value = 0; // SKIP has no payload.
            if (h.seg_feature_enabled[i][j]) {
                if (j < 2) value = b.delta(j ? 6 : 8); // ALT_LF or ALT_Q
                else if (j == 2) value = b.read(2); // REF_FRAME
            }
            h.seg_feature_data[i][j] = value;
        }
    }
}

bool tiles(Header& b, Vp9& h) {
    // The widest accepted picture has 60 superblocks, below the 64-column limit.
    unsigned cols = (h.width + 63) / 64;
    while (cols >= 8 && b.read()) {
        ++h.tile_cols_log2;
        cols >>= 1;
    }
    h.tile_rows_log2 = b.read();
    if (h.tile_rows_log2) h.tile_rows_log2 += b.read();
    h.header_size = b.read(16);
    if (b.read((-b.bit) & 7) || !b.ok || !h.header_size) return false;
    h.uncompressed_size = b.bit / 8;
    unsigned pos = h.uncompressed_size + h.header_size;
    // Validate each sized tile before exposing the packet to hardware.
    unsigned count = 1u << (h.tile_cols_log2 + h.tile_rows_log2);
    if (pos >= b.size || (b.data[h.uncompressed_size] & 128)) return false;
    for (unsigned i = 1; i < count; ++i) {
        if (b.size - pos < 4) return false;
        unsigned n = 0;
        for (unsigned j = 0; j < 4; ++j) n = (n << 8) | b.data[pos++];
        if (!n || n >= b.size - pos) return false;
        pos += n;
    }
    return true;
}
} // namespace

bool parse_vp9(const Vp9& prev, const uint8_t* data, uint32_t size, Vp9& h) {
    if (!data || !size || size > max_access_unit) return false;
    Header b{data, size};
    if (b.read(2) != 2 || b.read()) return false; // marker and profile_low_bit (4:2:0 only)
    h = {};
    h.ten_bit = b.read(); // profile_high_bit selects profile 2, restricted to 10-bit
    if (prev.width && prev.ten_bit != h.ten_bit) return false;
    if (b.read()) {
        if (size != 1 || !prev.width) return false;
        static_cast<FrameInfo&>(h) = prev;
        h.show_existing = h.show_frame = true;
        h.slot = prev.slots[b.read(3)];
        return h.slot < 9;
    }
    if (!geometry(b, prev, h)) return false;
    h.refresh_context = !h.error_resilient && b.read();
    h.parallel_mode = h.error_resilient || b.read();
    h.context_idx = b.read(2);
    filters(b, prev, h);
    if (!tiles(b, h)) return false;

    // References are pinned until the submission succeeds. A ninth surface
    // always suffices for reconstruction with eight live map entries.
    unsigned used = 0;
    for (auto slot : prev.slots) {
        if (slot >= 9) return false;
        used |= 1u << slot;
    }
    h.mv_slot = prev.width ? prev.mv_slot ^ 1 : 0;
    h.slot = h.key_frame ? 0 : __builtin_ctz(~used);
    for (unsigned i = 0; i < 8; ++i)
        h.slots[i] = (h.refresh_flags & (1u << i)) ? h.slot : prev.slots[i];
    return true;
}
} // namespace gpu::video
