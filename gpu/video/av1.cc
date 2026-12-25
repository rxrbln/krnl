// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "av1.h"

namespace gpu::video {
namespace {
namespace av1 {
struct Reader {
    const uint8_t* data;
    uint32_t size, bit = 0;
    bool ok = true;
    unsigned read(unsigned n = 1) {
        if (n > size * 8 - bit) {
            ok = false;
            return 0;
        }
        unsigned v = 0;
        while (n--) {
            v = v * 2 + ((data[bit / 8] >> (7 - bit % 8)) & 1);
            ++bit;
        }
        return v;
    }
    int delta() { return read() ? int(read(7) ^ 64) - 64 : 0; }
    bool align() { return !read((8 - bit % 8) % 8) && ok; }
};

bool sequence(Reader& b, Av1Sequence& s) {
    // Profile 0, non-still, no timing model or initial delay, one operating point.
    if (b.read(12) || b.read(12)) return false;
    unsigned level = b.read(5);
    if (level >= 24 && level != 31) return false;
    if (level > 7) b.read(); // tier
    unsigned wb = b.read(4) + 1;
    unsigned hb = b.read(4) + 1;
    s.visible_width = s.width = b.read(wb) + 1;
    s.visible_height = s.height = b.read(hb) + 1;
    if (s.width < 64 || s.width > max_width || s.height < 64 || s.height > max_height ||
        ((s.width | s.height) & 1) || b.read()) return false; // frame ids
    s.use_128x128_superblock = b.read();
    s.enable_filter_intra = b.read();
    s.enable_intra_edge_filter = b.read();
    s.enable_interintra_compound = b.read();
    s.enable_masked_compound = b.read();
    s.enable_warped_motion = b.read();
    s.enable_dual_filter = b.read();
    bool hints = b.read();
    if (hints) {
        s.enable_jnt_comp = b.read();
        s.enable_ref_frame_mvs = b.read();
    }
    s.screen_tools = b.read() ? 2 : b.read();
    if (s.screen_tools) s.integer_mv = b.read() ? 2 : b.read();
    if (hints) s.order_hint_bits = b.read(3) + 1;
    if (b.read()) return false; // superres
    s.enable_cdef = b.read();
    if (b.read()) return false; // restoration
    s.ten_bit = b.read(); // Main profile high_bitdepth
    if (b.read()) {
        if (s.ten_bit) return false;
        s.format = Format::Y8;
    }
    if (b.read()) {
        b.read(16); // primaries, transfer characteristics
        s.matrix = b.read(8);
        if (!s.matrix) return false;
    }
    s.full_range = b.read();
    if (s.format != Format::Y8) {
        b.read(2); // chroma sample position
        if (b.read()) return false; // separate_uv_delta_q
    }
    return !b.read() && b.read() && b.align() && b.bit == b.size * 8;
}

bool filters(Reader& b, Av1& f) {
    f.base_qindex = b.read(8);
    f.y_dc_delta_q = b.delta();
    const bool chroma = f.format != Format::Y8;
    if (chroma) {
        f.u_dc_delta_q = b.delta();
        f.u_ac_delta_q = b.delta();
    }
    if (b.read(2)) return false; // custom quant matrices or segmentation
    f.coded_lossless = !(f.base_qindex || f.y_dc_delta_q || f.u_dc_delta_q || f.u_ac_delta_q);
    f.delta_q_present = f.base_qindex && b.read();
    if (f.delta_q_present) {
        f.delta_q_res = b.read(2);
        f.delta_lf_present = b.read();
        if (f.delta_lf_present) {
            f.delta_lf_res = b.read(2);
            f.delta_lf_multi = b.read();
        }
    }
    if (f.coded_lossless) return b.ok;
    f.filter_level[0] = b.read(6);
    f.filter_level[1] = b.read(6);
    if (chroma && (f.filter_level[0] || f.filter_level[1])) {
        f.filter_level_u = b.read(6);
        f.filter_level_v = b.read(6);
    }
    f.sharpness_level = b.read(3);
    f.mode_ref_delta_enabled = b.read();
    // Only the default loop filter deltas are retained across frames.
    if (f.mode_ref_delta_enabled && b.read()) return false;
    if (f.enable_cdef) {
        f.cdef_damping = b.read(2) + 3;
        f.cdef_bits = b.read(2);
        for (unsigned i = 0; i < (1u << f.cdef_bits); ++i) {
            f.cdef_strengths[i] = b.read(6);
            if (chroma) f.cdef_uv_strengths[i] = b.read(6);
        }
    }
    f.tx_mode = 1 + b.read();
    return b.ok;
}

// Apply the previous frame's refresh mask only after successful submission.
// Keep the pre-refresh map available to the hardware for this picture.
bool references(Reader& b, const Av1& prev, Av1& f, bool& skip_allowed) {
    if (f.order_hint_bits && b.read()) return false; // short signaling
    unsigned occupied = 0;
    for (unsigned i = 0; i < 8; ++i) {
        bool refresh = prev.refresh_frame_flags & (1u << i);
        f.ref_frame_map[i] = refresh ? prev.slot : prev.ref_frame_map[i];
        f.ref_frame_offset[i] = refresh ? prev.frame_offset : prev.ref_frame_offset[i];
        if (f.ref_frame_map[i] >= 9) return false;
        occupied |= 1u << f.ref_frame_map[i];
    }
    f.slot = __builtin_ctz(~occupied);
    int past = 0;
    bool future = false;
    for (unsigned i = 0; i < 7; ++i) {
        unsigned idx = f.frame_refs[i] = b.read(3);
        if (!f.order_hint_bits) continue;
        unsigned range = 1u << f.order_hint_bits;
        int delta = (f.ref_frame_offset[idx] - f.frame_offset) & (range - 1);
        if (delta >= int(range / 2)) delta -= int(range);
        f.ref_frame_sign_bias[i] = delta > 0;
        if (delta > 0) future = true;
        if (delta < 0) {
            if (past && past != delta) skip_allowed = true;
            past = delta;
        }
    }
    skip_allowed |= future && past;
    return b.ok;
}

bool frame(Reader& b, const Av1& prev, Av1& f, bool new_sequence) {
    if (!f.width || b.read()) return false; // show_existing_frame
    f.frame_type = b.read(2);
    bool inter = f.frame_type == 1;
    if (f.frame_type > 1 || !b.read() || (inter && (new_sequence || b.read()))) return false;
    f.disable_cdf_update = b.read();
    f.allow_screen_content_tools = f.screen_tools == 2 ? b.read() : f.screen_tools;
    if (f.allow_screen_content_tools)
        f.force_integer_mv = f.integer_mv == 2 ? b.read() : f.integer_mv;
    if (b.read()) return false; // size override
    f.frame_offset = b.read(f.order_hint_bits);
    bool skip_allowed = false;
    if (inter) {
        f.primary_ref_frame = b.read(3);
        f.refresh_frame_flags = b.read(8);
        if (!references(b, prev, f, skip_allowed)) return false;
        f.poc = prev.poc == INT32_MAX ? 0 : prev.poc + 1;
    } else {
        f.force_integer_mv = true;
        f.refresh_frame_flags = 255;
        for (auto& idx : f.ref_frame_map) idx = 255;
        f.poc = 0;
    }
    if (b.read()) return false; // different render size
    if (inter) {
        f.allow_high_precision_mv = !f.force_integer_mv && b.read();
        f.interp_filter = b.read() ? 4 : b.read(2);
        f.is_motion_mode_switchable = b.read();
        f.use_ref_frame_mvs = f.enable_ref_frame_mvs && b.read();
    } else if (f.allow_screen_content_tools && b.read()) return false; // intrabc
    f.disable_frame_end_update_cdf = f.disable_cdf_update || b.read();
    // The supported dimensions fit one tile. Each axis with more than
    // one superblock signals whether to split it further.
    unsigned sb = f.use_128x128_superblock ? 128 : 64;
    if (!b.read() || (f.width > sb && b.read()) || (f.height > sb && b.read())) return false;
    if (!filters(b, f)) return false;
    f.reference_mode = inter && b.read();
    f.skip_mode_present = f.reference_mode && skip_allowed && b.read();
    f.allow_warped_motion = inter && f.enable_warped_motion && b.read();
    f.reduced_tx_set = b.read();
    if (inter && b.read(7)) return false; // non-identity global motion
    return b.align() && b.bit / 8 < b.size;
}
} // namespace av1
} // namespace

bool parse_av1(const Av1& previous, const uint8_t* data, uint32_t size,
               Av1& out, uint32_t& offset, uint32_t& bytes, bool& idr) {
    if (!data || !size || size > max_access_unit) return false;
    Av1 f{};
    static_cast<Av1Sequence&>(f) = previous;
    bool got_sequence = false, picture = false;
    uint32_t pos = 0, frame_start = 0;
    while (pos < size) {
        uint32_t start = pos;
        unsigned header = data[pos++];
        if ((header & 0x87) != 2) return false; // sized, single layer, reserved bits clear
        unsigned type = header >> 3;
        uint64_t n = 0;
        for (unsigned shift = 0;; shift += 7) {
            if (pos == size || shift >= 56) return false;
            uint8_t v = data[pos++];
            n |= uint64_t(v & 127) << shift;
            if (!(v & 128)) break;
        }
        if (n > size - pos) return false;
        av1::Reader b{data + pos, uint32_t(n)};
        if (type == 1) {
            if (picture || got_sequence) return false;
            f = Av1{};
            if (!av1::sequence(b, f)) return false;
            got_sequence = true;
        } else if (type == 2) {
            if (start || n) return false;
        } else if (type == 6) {
            if (picture || !av1::frame(b, previous, f, got_sequence)) return false;
            picture = true;
            frame_start = start;
            f.tile_offset = pos - start + b.bit / 8;
            f.tile_size = uint32_t(n) - b.bit / 8;
        } else if (type != 15) return false;
        pos += uint32_t(n);
    }
    if (!picture) return false;
    offset = frame_start;
    bytes = f.tile_offset + f.tile_size;
    idr = f.frame_type == 0;
    out = f;
    return true;
}
} // namespace gpu::video
