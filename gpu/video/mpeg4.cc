// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// MPEG-4 Part 2 (ISO/IEC 14496-2) & H.263 Short Video Header access unit parser.

#include "mpeg4.h"
#include "annexb.h"

namespace gpu::video {
namespace {

// ISO/IEC 14496-2 default MPEG intra & non-intra quant matrices (zigzag order)
constexpr uint8_t kDefaultMpeg4Intra[64] = {
     8, 17, 17, 18, 18, 18, 19, 19,
    19, 19, 21, 21, 21, 21, 21, 22,
    22, 22, 22, 22, 22, 23, 23, 23,
    23, 23, 23, 23, 24, 24, 24, 24,
    24, 24, 24, 24, 25, 25, 25, 25,
    25, 25, 25, 27, 27, 27, 27, 27,
    27, 28, 28, 28, 28, 28, 30, 30,
    30, 30, 32, 32, 32, 35, 35, 38,
};

constexpr uint8_t kDefaultMpeg4NonIntra[64] = {
    16, 17, 17, 18, 18, 18, 19, 19,
    19, 19, 20, 20, 20, 20, 20, 21,
    21, 21, 21, 21, 21, 22, 22, 22,
    22, 22, 22, 22, 23, 23, 23, 23,
    23, 23, 23, 23, 24, 24, 24, 24,
    24, 24, 24, 25, 25, 25, 25, 25,
    25, 27, 27, 27, 27, 27, 28, 28,
    28, 28, 30, 30, 30, 32, 32, 35,
};

struct RawBits {
    const uint8_t* base;
    const uint8_t* p;
    const uint8_t* end;
    uint32_t buf = 0;
    unsigned nbits = 0;
    uint32_t consumed = 0;
    bool ok = true;

    RawBits(const uint8_t* b, const uint8_t* e) : base(b), p(b), end(e) {}

    uint32_t read(unsigned n) {
        uint32_t v = 0;
        while (n--) {
            if (!nbits) {
                if (p >= end) { ok = false; return 0; }
                buf = *p++;
                nbits = 8;
            }
            v = (v << 1) | ((buf >> --nbits) & 1u);
            ++consumed;
        }
        return v;
    }
};

unsigned log2_bits(uint32_t v) {
    unsigned bits = 0;
    while (v) { v >>= 1; ++bits; }
    return bits ? bits : 1u;
}

void read_quant_matrix(RawBits& b, uint8_t out[64]) {
    uint8_t last = 8u;
    for (unsigned i = 0; i < 64u; ++i) {
        const uint32_t v = b.read(8);
        if (v == 0u) {
            for (unsigned j = i; j < 64u; ++j) out[j] = last;
            return;
        }
        last = static_cast<uint8_t>(v);
        out[i] = last;
    }
}

bool parse_vol(RawBits& b, Mpeg4& m) {
    (void)b.read(1); // random_accessible_vol
    const uint32_t type_ind = b.read(8);
    uint32_t verid = 1u;
    if (b.read(1)) { // is_object_layer_identifier
        verid = b.read(4);
        (void)b.read(3); // priority
    }
    const uint32_t ar = b.read(4);
    if (ar == 15u) (void)b.read(16); // par_width, par_height
    if (b.read(1)) { // vol_control_parameters
        (void)b.read(2); // chroma_format
        (void)b.read(1); // low_delay
        if (b.read(1)) { // vbv_parameters
            (void)b.read(16); (void)b.read(16); (void)b.read(16);
            (void)b.read(15); (void)b.read(16);
        }
    }
    const uint32_t shape = b.read(2);
    if (shape != 0u) return false; // rectangular only
    if (!b.read(1)) return false; // marker
    m.time_inc_res = b.read(16);
    if (!m.time_inc_res) return false;
    if (!b.read(1)) return false; // marker
    if (b.read(1)) { // fixed_vop_rate
        const uint32_t inc = b.read(log2_bits(m.time_inc_res - 1u));
        if (inc) {
            m.num_units_in_tick = inc;
            m.time_scale = m.time_inc_res;
        }
    }
    if (!b.read(1)) return false; // marker
    m.vop_width = b.read(13);
    if (!b.read(1)) return false; // marker
    m.vop_height = b.read(13);
    if (!b.read(1)) return false; // marker
    m.interlaced = b.read(1) != 0u;
    m.obmc_disable = b.read(1) != 0u;
    m.sprite_enable = b.read(verid == 1u ? 1u : 2u);
    if (m.sprite_enable == 1u) return false; // static sprite unsupported
    m.sprite_warping_points = 0;
    m.sprite_warping_accuracy = 0;
    if (m.sprite_enable == 2u) { // GMC
        m.sprite_warping_points = b.read(6);
        m.sprite_warping_accuracy = b.read(2);
        (void)b.read(1); // brightness_change
    }
    m.quant_precision = 5u;
    if (b.read(1)) { // not_8_bit
        m.quant_precision = b.read(4);
        if (b.read(4) != 8u) return false; // 8-bit samples only
    }
    m.quant_type = b.read(1) != 0u;
    m.load_intra_matrix = false;
    m.load_non_intra_matrix = false;
    if (m.quant_type) {
        if (b.read(1)) {
            read_quant_matrix(b, m.intra_matrix);
        } else {
            __builtin_memcpy(m.intra_matrix, kDefaultMpeg4Intra, 64);
        }
        m.load_intra_matrix = true;
        if (b.read(1)) {
            read_quant_matrix(b, m.non_intra_matrix);
        } else {
            __builtin_memcpy(m.non_intra_matrix, kDefaultMpeg4NonIntra, 64);
        }
        m.load_non_intra_matrix = true;
    }
    m.quarter_sample = (verid != 1u) ? (b.read(1) != 0u) : false;
    const bool comp_est_dis = b.read(1) != 0u;
    if (!comp_est_dis) return false; // complexity estimation headers unsupported
    m.resync_marker_disable = b.read(1) != 0u;
    m.data_partitioned = b.read(1) != 0u;
    if (m.data_partitioned) return false; // data partitioning not supported on MSVDX
    m.reversible_vlc = false;
    if (m.data_partitioned) m.reversible_vlc = b.read(1) != 0u;

    m.short_video_header = false;
    const bool asp = (type_ind == 17u) || m.interlaced || m.quant_type || m.quarter_sample || (m.sprite_enable == 2u);
    m.profile = asp ? 2u : 0u;
    m.has_vol = true;
    return b.ok && m.vop_width >= 16u && m.vop_height >= 16u;
}

bool parse_short_hdr(const uint8_t* data, uint32_t size, Mpeg4& m, uint32_t& bit_pos) {
    // H.263 / MPEG-4 short video header: 22-bit start code 0000 0000 0000 0000 1000 00
    RawBits b(data, data + size);
    if (b.read(22) != 0x20u) return false;
    (void)b.read(8); // temporal_reference
    if (b.read(1) != 1u) return false; // marker
    if (b.read(1) != 0u) return false; // zero_bit
    (void)b.read(3); // split_screen, document_camera, full_picture_freeze
    const uint32_t fmt = b.read(3);
    static constexpr uint16_t kW[6] = { 0, 128, 176, 352, 704, 1408 };
    static constexpr uint16_t kH[6] = { 0, 96, 144, 288, 576, 1152 };
    static constexpr uint8_t kGobs[6] = { 0, 6, 9, 18, 18, 18 };
    static constexpr uint16_t kMbsGob[6] = { 0, 8, 11, 22, 88, 352 };
    if (fmt < 1u || fmt > 5u) return false;
    m.vop_width = kW[fmt];
    m.vop_height = kH[fmt];
    m.num_gobs_in_vop = kGobs[fmt];
    m.num_mbs_in_gob = kMbsGob[fmt];
    m.vop_coding_type = b.read(1); // 0=I, 1=P
    if (b.read(4) != 0u) return false; // four_reserved_zero_bits
    m.vop_quant = b.read(5);
    if (b.read(1) != 0u) return false; // zero_bit
    while (b.read(1)) (void)b.read(8); // pei + psupp
    m.short_video_header = true;
    m.has_vol = true;
    m.vop_coded = true;
    m.profile = 0u;
    m.quant_precision = 5u;
    m.fcode_forward = 1u;
    m.fcode_backward = 1u;
    m.time_inc_res = 30000u;
    bit_pos = b.consumed;
    return b.ok;
}

} // namespace

bool parse_mpeg4(const Mpeg4& previous, const uint8_t* data, uint32_t size,
                 Mpeg4& out, uint32_t& offset, uint32_t& bytes, bool& idr) {
    if (!data || size < 5u || size > max_access_unit) return false;
    Mpeg4 m = previous;

    // Check for H.263 Short Video Header (22-bit 0x000020 -> bytes 00 00 80..83)
    if (data[0] == 0u && data[1] == 0u && (data[2] & 0xFCu) == 0x80u) {
        uint32_t bit_pos = 0;
        if (!parse_short_hdr(data, size, m, bit_pos)) return false;
        const uint32_t mb_w = (m.vop_width + 15u) >> 4;
        const uint32_t mb_h = (m.vop_height + 15u) >> 4;
        m.width = mb_w * 16u;
        m.height = mb_h * 16u;
        m.visible_width = m.vop_width;
        m.visible_height = m.vop_height;
        m.format = Format::NV12;
        m.max_reorder = 0u;
        m.vop_bit_offset = bit_pos & 7u;
        const bool key = (m.vop_coding_type == 0u);
        if (!key && !previous.has_bwd) return false;
        m.poc = key ? 0 : previous.poc + 1;
        m.slot = key ? 0u : ((previous.bwd_slot + 1u) % 2u);
        m.fwd_slot = previous.bwd_slot;
        m.has_fwd = !key && previous.has_bwd;
        m.bwd_slot = m.slot;
        m.has_bwd = true;
        out = m;
        offset = bit_pos >> 3;
        bytes = size - offset;
        idr = key;
        return bytes > 0u;
    }

    bool got_vol = false, got_vop = false;
    uint32_t vop_data_start = 0, vop_data_end = 0;

    uint32_t pos = start_code(data, 0u, size);
    while (pos + 4u <= size) {
        const uint8_t code = data[pos + 3u];
        const uint32_t next = start_code(data, pos + 4u, size);
        if (code >= 0x20u && code <= 0x2Fu) { // VOL header
            if (got_vop) break;
            RawBits b(data + pos + 4u, data + next);
            if (!parse_vol(b, m)) return false;
            got_vol = true;
        } else if (code == 0xB3u) { // GOV header
            if (got_vop) break;
            RawBits b(data + pos + 4u, data + next);
            const uint32_t hrs = b.read(5);
            const uint32_t mins = b.read(6);
            (void)b.read(1); // marker
            const uint32_t secs = b.read(6);
            if (b.ok) m.time_base = static_cast<int64_t>(hrs * 3600u + mins * 60u + secs);
        } else if (code == 0xB6u) { // VOP header
            if (!m.has_vol || got_vop) return false;
            RawBits b(data + pos + 4u, data + next);
            m.vop_coding_type = b.read(2);
            if (m.vop_coding_type == 3u && m.sprite_enable != 2u) return false;
            uint32_t mod_tb = 0;
            while (b.ok && b.read(1)) ++mod_tb;
            if (!b.read(1)) return false; // marker
            const uint32_t time_inc = b.read(log2_bits(m.time_inc_res - 1u));
            if (!b.read(1)) return false; // marker
            m.vop_coded = b.read(1) != 0u;
            m.vop_rounding_type = false;
            m.intra_dc_vlc_thr = 0u;
            m.top_field_first = false;
            m.alternate_vertical_scan = false;
            m.fcode_forward = 1u;
            m.fcode_backward = 1u;
            if (m.vop_coded) {
                if (m.vop_coding_type == 1u || (m.vop_coding_type == 3u && m.sprite_enable == 2u)) {
                    m.vop_rounding_type = b.read(1) != 0u;
                }
                m.intra_dc_vlc_thr = b.read(3);
                if (m.interlaced) {
                    m.top_field_first = b.read(1) != 0u;
                    m.alternate_vertical_scan = b.read(1) != 0u;
                }
                if (m.vop_coding_type == 3u && m.sprite_enable == 2u && m.sprite_warping_points > 0u) {
                    // Skip GMC warping points (not supported by simplified parser)
                    return false;
                }
                m.vop_quant = b.read(m.quant_precision);
                if (m.vop_coding_type != 0u) m.fcode_forward = b.read(3);
                if (m.vop_coding_type == 2u) m.fcode_backward = b.read(3);
                if (m.fcode_forward == 0u) m.fcode_forward = 1u;
                if (m.fcode_backward == 0u) m.fcode_backward = 1u;
            }
            if (!b.ok) return false;

            // Compute time & TRD/TRB (ISO/IEC 14496-2 7.7.2.2)
            if (m.vop_coding_type != 2u) {
                m.last_time_base = m.time_base;
                m.time_base += mod_tb;
                const int64_t t = m.time_base * m.time_inc_res + time_inc;
                m.prev_non_b_time = m.last_non_b_time;
                m.last_non_b_time = t;
                if (m.last_non_b_time > m.prev_non_b_time) {
                    m.trd = static_cast<uint32_t>(m.last_non_b_time - m.prev_non_b_time);
                }
                m.poc = static_cast<int32_t>(t);
            } else {
                const int64_t t = (m.last_time_base + mod_tb) * m.time_inc_res + time_inc;
                m.trb = (t > m.prev_non_b_time) ? static_cast<uint32_t>(t - m.prev_non_b_time) : 0u;
                m.poc = static_cast<int32_t>(t);
            }

            m.vop_bit_offset = b.consumed & 7u;
            vop_data_start = pos + 4u + (b.consumed >> 3);
            vop_data_end = next;
            got_vop = true;
            break;
        }
        pos = next;
    }

    if (!m.has_vol || !got_vop) return false;
    if (m.vop_width > max_width || m.vop_height > max_height) return false;
    if ((m.vop_width | m.vop_height) & 1u) return false;

    m.width = ((m.vop_width + 15u) >> 4) * 16u;
    m.height = ((m.vop_height + 15u) >> 4) * 16u;
    m.visible_width = m.vop_width;
    m.visible_height = m.vop_height;
    m.format = Format::NV12;
    m.max_reorder = (m.profile == 2u) ? 1u : 0u;

    if (m.vop_coding_type == 1u && !previous.has_bwd) return false;
    if (m.vop_coding_type == 2u && (!previous.has_fwd || !previous.has_bwd)) return false;

    const bool key = (m.vop_coding_type == 0u) && (got_vol || !previous.has_vol);
    if (key) {
        m.slot = 0u;
        m.has_fwd = false;
        m.has_bwd = true;
        m.bwd_slot = 0u;
        m.bwd_ref_coding_type = 0u;
        m.prev_anchor_coding_type = 0u;
    } else if (m.vop_coding_type != 2u) {
        const uint32_t new_fwd = previous.bwd_slot;
        uint32_t next_slot = (previous.bwd_slot + 1u) % 3u;
        if (previous.has_fwd && next_slot == previous.fwd_slot) next_slot = (next_slot + 1u) % 3u;
        m.slot = next_slot;
        m.fwd_slot = new_fwd;
        m.has_fwd = previous.has_bwd;
        m.bwd_slot = next_slot;
        m.has_bwd = true;
        m.bwd_ref_coding_type = previous.prev_anchor_coding_type;
        m.prev_anchor_coding_type = m.vop_coding_type;
    } else {
        uint32_t b_slot = 0u;
        while (b_slot < 3u && (b_slot == previous.fwd_slot || b_slot == previous.bwd_slot)) ++b_slot;
        m.slot = b_slot < 3u ? b_slot : 2u;
        m.bwd_ref_coding_type = previous.prev_anchor_coding_type;
    }

    out = m;
    offset = vop_data_start;
    bytes = (vop_data_end > vop_data_start) ? (vop_data_end - vop_data_start) : 1u;
    if (offset > size || bytes > size - offset) {
        offset = 0;
        bytes = size;
    }
    idr = key;
    return true;
}

} // namespace gpu::video
