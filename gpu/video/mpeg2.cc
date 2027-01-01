// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// MPEG-2 (ISO/IEC 13818-2) elementary stream access unit parser.

#include "mpeg2.h"
#include "annexb.h"

namespace gpu::video {
namespace {

// ISO/IEC 13818-2 default intra quantizer matrix (in zigzag order).
constexpr uint8_t kDefaultIntraMatrix[64] = {
     8, 16, 16, 19, 16, 19, 22, 22,
    22, 22, 22, 22, 26, 24, 26, 27,
    27, 27, 26, 26, 26, 26, 27, 27,
    27, 29, 29, 29, 34, 34, 34, 29,
    29, 29, 27, 27, 29, 29, 32, 32,
    34, 34, 37, 38, 37, 35, 35, 34,
    35, 38, 38, 40, 40, 40, 48, 48,
    46, 46, 56, 56, 58, 69, 69, 83,
};

// Table 6-4: frame_rate_code -> {num_units_in_tick, time_scale}
constexpr uint32_t kFrameRateNum[9] = { 0, 1001, 1, 1, 1001, 1, 1, 1001, 1 };
constexpr uint32_t kFrameRateDen[9] = { 0, 24000, 24, 25, 30000, 30, 50, 60000, 60 };

struct RawBits {
    const uint8_t* p;
    const uint8_t* end;
    uint32_t buf = 0;
    unsigned nbits = 0;
    bool ok = true;

    RawBits(const uint8_t* b, const uint8_t* e) : p(b), end(e) {}

    uint32_t read(unsigned n) {
        uint32_t v = 0;
        while (n--) {
            if (!nbits) {
                if (p >= end) { ok = false; return 0; }
                buf = *p++;
                nbits = 8;
            }
            v = (v << 1) | ((buf >> --nbits) & 1u);
        }
        return v;
    }
};

uint32_t find_sc(const uint8_t* data, uint32_t at, uint32_t size) {
    return start_code(data, at, size);
}

bool parse_seq_hdr(RawBits& b, Mpeg2& m) {
    m.horizontal_size = b.read(12);
    m.vertical_size = b.read(12);
    (void)b.read(4); // aspect_ratio_information
    const uint32_t frc = b.read(4);
    if (frc >= 1u && frc <= 8u) {
        m.num_units_in_tick = kFrameRateNum[frc];
        m.time_scale = kFrameRateDen[frc];
    }
    (void)b.read(18); // bit_rate_value
    if (!b.read(1)) return false; // marker
    (void)b.read(10); // vbv_buffer_size_value
    (void)b.read(1);  // constrained_parameters_flag
    if (b.read(1)) {
        for (unsigned i = 0; i < 64u; ++i) m.intra_matrix[i] = static_cast<uint8_t>(b.read(8));
    } else {
        __builtin_memcpy(m.intra_matrix, kDefaultIntraMatrix, 64);
    }
    m.load_intra_matrix = true;
    if (b.read(1)) {
        for (unsigned i = 0; i < 64u; ++i) m.non_intra_matrix[i] = static_cast<uint8_t>(b.read(8));
    } else {
        __builtin_memset(m.non_intra_matrix, 16, 64);
    }
    m.load_non_intra_matrix = true;
    m.progressive_sequence = true;
    m.low_delay = false;
    m.has_seq = true;
    return b.ok && m.horizontal_size >= 16u && m.vertical_size >= 16u;
}

bool parse_ext(RawBits& b, Mpeg2& m) {
    const uint32_t id = b.read(4);
    if (id == 1u) { // Sequence extension
        (void)b.read(8); // profile_and_level_indication
        m.progressive_sequence = b.read(1) != 0u;
        const uint32_t chroma = b.read(2);
        if (chroma != 1u) return false; // 4:2:0 only
        m.horizontal_size |= b.read(2) << 12;
        m.vertical_size |= b.read(2) << 12;
        (void)b.read(12); // bit_rate_extension
        if (!b.read(1)) return false; // marker
        (void)b.read(8);  // vbv_buffer_size_extension
        m.low_delay = b.read(1) != 0u;
        const uint32_t ext_n = b.read(2);
        const uint32_t ext_d = b.read(5);
        if (m.time_scale && m.num_units_in_tick) {
            m.time_scale *= (ext_n + 1u);
            m.num_units_in_tick *= (ext_d + 1u);
        }
        return b.ok;
    }
    if (id == 3u) { // Quant matrix extension
        if (b.read(1)) {
            for (unsigned i = 0; i < 64u; ++i) m.intra_matrix[i] = static_cast<uint8_t>(b.read(8));
            m.load_intra_matrix = true;
        }
        if (b.read(1)) {
            for (unsigned i = 0; i < 64u; ++i) m.non_intra_matrix[i] = static_cast<uint8_t>(b.read(8));
            m.load_non_intra_matrix = true;
        }
        return b.ok;
    }
    if (id == 8u) { // Picture coding extension
        const uint32_t f00 = b.read(4);
        const uint32_t f01 = b.read(4);
        const uint32_t f10 = b.read(4);
        const uint32_t f11 = b.read(4);
        m.f_code = (f00 << 12) | (f01 << 8) | (f10 << 4) | f11;
        m.intra_dc_precision = b.read(2);
        m.picture_structure = b.read(2);
        if (m.picture_structure == 0u) return false;
        m.top_field_first = b.read(1) != 0u;
        m.frame_pred_frame_dct = b.read(1) != 0u;
        m.concealment_motion_vectors = b.read(1) != 0u;
        m.q_scale_type = b.read(1) != 0u;
        m.intra_vlc_format = b.read(1) != 0u;
        m.alternate_scan = b.read(1) != 0u;
        (void)b.read(1); // repeat_first_field
        (void)b.read(1); // chroma_420_type
        (void)b.read(1); // progressive_frame
        return b.ok;
    }
    return true;
}

bool parse_pic_hdr(RawBits& b, Mpeg2& m) {
    m.temporal_reference = b.read(10);
    m.picture_coding_type = b.read(3);
    if (m.picture_coding_type < 1u || m.picture_coding_type > 3u) return false;
    (void)b.read(16); // vbv_delay
    // Defaults if no Picture Coding Extension follows (MPEG-1 compatibility)
    m.picture_structure = 3u;
    m.intra_dc_precision = 0u;
    m.top_field_first = false;
    m.frame_pred_frame_dct = true;
    m.concealment_motion_vectors = false;
    m.q_scale_type = false;
    m.intra_vlc_format = false;
    m.alternate_scan = false;
    m.f_code = 0xFFFFu;
    if (m.picture_coding_type == 2u || m.picture_coding_type == 3u) {
        (void)b.read(1); // full_pel_forward_vector
        const uint32_t ff = b.read(3);
        m.f_code = (ff << 12) | (ff << 8) | 0xFFu;
    }
    if (m.picture_coding_type == 3u) {
        (void)b.read(1); // full_pel_backward_vector
        const uint32_t bf = b.read(3);
        m.f_code = (m.f_code & 0xFF00u) | (bf << 4) | bf;
    }
    return b.ok;
}

} // namespace

bool parse_mpeg2(const Mpeg2& previous, const uint8_t* data, uint32_t size,
                 Mpeg2& out, uint32_t& offset, uint32_t& bytes, bool& idr) {
    if (!data || !size || size > max_access_unit) return false;
    Mpeg2 m = previous;
    bool got_seq = false, got_gop = false, got_pic = false, got_slice = false;
    uint32_t first_slice = 0, last_end = 0;

    uint32_t pos = find_sc(data, 0u, size);
    while (pos + 4u <= size) {
        const uint8_t code = data[pos + 3u];
        const uint32_t next = find_sc(data, pos + 4u, size);
        if (code == 0xB3u) { // Sequence header
            if (got_pic) break;
            RawBits b(data + pos + 4u, data + next);
            if (!parse_seq_hdr(b, m)) return false;
            got_seq = true;
        } else if (code == 0xB5u) { // Extension
            RawBits b(data + pos + 4u, data + next);
            if (!parse_ext(b, m)) return false;
        } else if (code == 0xB8u) { // GOP header
            if (got_pic) break;
            got_gop = true;
        } else if (code == 0x00u) { // Picture header
            if (got_pic) break;
            RawBits b(data + pos + 4u, data + next);
            if (!parse_pic_hdr(b, m)) return false;
            got_pic = true;
        } else if (code >= 0x01u && code <= 0xAFu) { // Slice
            if (!got_pic) return false;
            if (!got_slice) {
                first_slice = pos;
                got_slice = true;
            }
            last_end = next;
        }
        pos = next;
    }

    if (!m.has_seq || !got_pic || !got_slice) return false;
    if (m.horizontal_size > max_width || m.vertical_size > max_height) return false;
    if ((m.horizontal_size | m.vertical_size) & 1u) return false;

    const uint32_t mb_w = (m.horizontal_size + 15u) >> 4;
    const uint32_t mb_h = m.progressive_sequence
                        ? ((m.vertical_size + 15u) >> 4)
                        : (((m.vertical_size + 31u) >> 5) * 2u);
    m.width = mb_w * 16u;
    m.height = mb_h * 16u;
    m.visible_width = m.horizontal_size;
    m.visible_height = m.vertical_size;
    m.format = Format::NV12;
    m.max_reorder = m.low_delay ? 0u : 1u;

    // Field pictures: track whether this is first or second field of a pair
    const bool prev_incomplete_field = (previous.picture_structure != 3u) && previous.is_first_field;
    if (m.picture_structure != 3u && prev_incomplete_field &&
        m.picture_structure != previous.picture_structure) {
        m.is_first_field = false;
    } else {
        m.is_first_field = true;
    }

    // Validate reference availability
    if (m.picture_coding_type == 2u && !previous.has_bwd && m.is_first_field) return false;
    if (m.picture_coding_type == 3u && (!previous.has_fwd || !previous.has_bwd)) return false;

    // GOP / POC monotonic timeline
    const bool key = (m.picture_coding_type == 1u) && (got_seq || got_gop || !previous.has_seq);
    if (key) {
        m.gop_poc = 0;
        m.max_poc = -1;
    } else if (got_gop) {
        m.gop_poc = previous.max_poc + 1;
    }
    m.poc = m.gop_poc + static_cast<int32_t>(m.temporal_reference);
    if (m.poc > m.max_poc) m.max_poc = m.poc;

    // Assign stable rolling slot in {0, 1, 2}
    if (!m.is_first_field) {
        m.slot = previous.slot;
    } else if (key) {
        m.slot = 0u;
        m.has_fwd = false;
        m.has_bwd = true;
        m.bwd_slot = 0u;
    } else if (m.picture_coding_type == 1u || m.picture_coding_type == 2u) {
        // New anchor: previous bwd becomes fwd, allocate new slot != previous bwd
        const uint32_t new_fwd = previous.bwd_slot;
        uint32_t next_slot = (previous.bwd_slot + 1u) % 3u;
        if (previous.has_fwd && next_slot == previous.fwd_slot) next_slot = (next_slot + 1u) % 3u;
        m.slot = next_slot;
        m.fwd_slot = new_fwd;
        m.has_fwd = previous.has_bwd;
        m.bwd_slot = next_slot;
        m.has_bwd = true;
    } else {
        // B picture: uses existing fwd & bwd, decodes into the 3rd slot
        uint32_t b_slot = 0u;
        while (b_slot < 3u && (b_slot == previous.fwd_slot || b_slot == previous.bwd_slot)) ++b_slot;
        m.slot = b_slot < 3u ? b_slot : 2u;
    }

    out = m;
    offset = first_slice;
    bytes = last_end - first_slice;
    idr = key;
    return bytes > 0u;
}

} // namespace gpu::video
