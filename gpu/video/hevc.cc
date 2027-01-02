// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "hevc.h"
#include "annexb.h"

namespace gpu::video {
namespace {
bool vui(Bits& b, Hevc& h) {
    if (b.read() && b.read(8) == 255) b.read(32);
    if (b.read()) b.read();
    if (b.read()) {
        b.read(3);
        h.full_range = b.read();
        if (b.read()) {
            b.read(16);
            h.matrix = b.read(8);
        }
    }
    if (b.read()) {
        b.ue(5);
        b.ue(5);
    }
    b.read(); // neutral_chroma_indication_flag
    if (b.read()) return false; // field sequence
    b.read();
    if (b.read()) return false; // separate display window
    if (b.read()) {
        h.num_units_in_tick = b.read(32);
        h.time_scale = b.read(32);
        if (!h.num_units_in_tick || !h.time_scale || b.read() || b.read()) return false;
    }
    if (b.read()) {
        b.read(3);
        b.ue(4095);
        b.ue(16);
        b.ue(16);
        b.ue(15);
        b.ue(15);
    }
    return b.ok;
}

bool sequence(Bits& b, Hevc& h) {
    b.read(4); // VPS id
    if (b.read(3) || !b.read()) return false; // single temporal layer
    if (b.read(2)) return false;
    b.read(); // tier
    const unsigned profile = b.read(5);
    if (profile != 1 && profile != 2) return false;
    b.read(32); // profile compatibility
    b.read();
    if (b.read()) return false; // interlaced source
    b.read(46);
    if (b.read(8) > 156) return false;
    h.sps = b.ue(15);
    if (b.ue(3) != 1) return false;
    h.width = b.ue(max_width);
    h.height = b.ue(max_height);
    if (h.width < 64 || h.height < 64) return false;
    h.visible_width = h.width;
    h.visible_height = h.height;
    if (b.read()) {
        if (b.ue(0)) return false;
        h.visible_width -= 2 * b.ue(h.width / 2 - 1);
        if (b.ue(0)) return false;
        h.visible_height -= 2 * b.ue(h.height / 2 - 1);
    }
    const unsigned depth = b.ue(2);
    if (b.ue(2) != depth || (depth && (depth != 2 || profile != 2))) return false;
    h.ten_bit = depth == 2;
    h.poc_bits = 4 + b.ue(12);
    b.read(); // sub-layer ordering info
    h.max_refs = b.ue(max_hevc_refs);
    h.max_reorder = b.ue(h.max_refs);
    b.ue(0xffffff);
    h.min_cb = 3 + b.ue(3);
    h.diff_cb = b.ue(6 - h.min_cb);
    const unsigned ctb = h.min_cb + h.diff_cb;
    if (ctb < 4 || ((h.width | h.height) & ((1u << h.min_cb) - 1))) return false;
    h.min_tb = 2 + b.ue(h.min_cb - 3);
    h.diff_tb = b.ue((ctb < 5 ? ctb : 5) - h.min_tb);
    h.inter_depth = b.ue(ctb - h.min_tb);
    h.intra_depth = b.ue(ctb - h.min_tb);
    if (b.read()) return false; // custom scaling
    h.amp = b.read();
    h.sao = b.read();
    if (b.read() || b.ue(0) || b.read()) return false; // PCM, SPS RPS, long-term references
    h.temporal_mvp = b.read();
    h.smoothing = b.read();
    if (b.read() && !vui(b, h)) return false;
    return !b.read() && b.trailing(); // extensions
}

bool parameters(Bits& b, Hevc& h) {
    h.pps = b.ue(63);
    if (b.ue(15) != h.sps || b.read() || b.read()) return false;
    h.extra_bits = b.read(3);
    h.sign_hiding = b.read();
    h.cabac_init = b.read();
    h.l0 = b.ue(14);
    h.l1 = b.ue(14);
    h.qp = b.se(h.ten_bit ? 38 : 26);
    if (h.qp > 25) return false;
    h.constrained = b.read();
    h.transform_skip = b.read();
    h.cu_qp_delta = b.read();
    if (h.cu_qp_delta) h.qp_depth = b.ue(h.diff_cb);
    h.cb = b.se(12);
    h.cr = b.se(12);
    h.chroma_offsets = b.read();
    h.weighted_pred = b.read();
    h.weighted_bipred = b.read();
    h.bypass = b.read();
    if (b.read()) return false; // tiles
    h.wpp = b.read();
    h.loop_filter = b.read();
    if (b.read()) {
        h.deblock_override = b.read();
        h.deblock_disabled = b.read();
        if (!h.deblock_disabled) {
            h.beta = b.se(6);
            h.tc = b.se(6);
        }
    }
    if (b.read() || b.read()) return false; // scaling list, list modification
    h.parallel_merge = b.ue(h.min_cb + h.diff_cb - 2);
    return !b.read() && !b.read() && b.trailing();
}

// Explicit short-term RPS entries are ordered nearest-first within each
// direction. Keep unused entries for future frames but omit them from L0/L1.
bool hevc_references(Bits& b, const Hevc& previous, Hevc& h, bool intra) {
    const int64_t range = 1 << h.poc_bits;
    const int64_t last = previous.prev_tid0;
    const int64_t low = last & (range - 1);
    const int64_t lsb = b.read(h.poc_bits);
    int64_t poc = last - low + lsb;
    if (low - lsb >= range / 2) poc += range;
    else if (lsb - low > range / 2) poc -= range;
    if (poc < INT32_MIN || poc > INT32_MAX || b.read()) return false;
    h.poc = poc;
    const unsigned start = b.consumed;
    const unsigned negative = b.ue(h.max_refs);
    const unsigned positive = b.ue(h.max_refs - negative);
    unsigned occupied = 0, used = 0;
    for (unsigned direction = 0; direction < 2; ++direction) {
        int64_t target = poc;
        for (unsigned i = 0; i < (direction ? positive : negative); ++i) {
            int delta = 1 + b.ue(32767);
            target += direction ? delta : -delta;
            unsigned j = 0;
            while (j < previous.num_refs && previous.refs[j].poc != target) ++j;
            if (j == previous.num_refs || !b.ok) return false;
            auto& ref = h.refs[h.num_refs++];
            ref = previous.refs[j];
            ref.used = b.read();
            occupied |= 1u << ref.slot;
            used += ref.used;
        }
    }
    h.rps_bits = b.consumed - start;
    h.slot = __builtin_ctz(~occupied);
    return b.ok && (intra || used);
}

// H.265 7.4.7.3, with high_precision_offsets_enabled_flag inferred as 0.
bool hevc_weights(Bits& b, Hevc::Slice& s, unsigned list, unsigned& total) {
    const auto count = s.active[list];
    auto* weights = s.weights[list];
    for (unsigned i = 0; i < count; ++i) weights[i].luma = b.read();
    for (unsigned i = 0; i < count; ++i) weights[i].chroma = b.read();
    for (unsigned i = 0; i < count; ++i) {
        auto& w = weights[i];
        total += w.luma + 2 * w.chroma;
        if (total > 24) return false;
        for (unsigned j = 0; j < 3; ++j) {
            if (!(j ? w.chroma : w.luma)) continue;
            int delta = b.se(128);
            int offset = b.se(j ? 512 : 128);
            if (delta > 127 || offset > (j ? 511 : 127)) return false;
            if (j) {
                // The implicit unit weight cancels the half-range bias.
                offset -= (128 * delta) >> s.chroma_denom;
                offset = offset < -128 ? -128 : offset > 127 ? 127 : offset;
            }
            w.delta[j] = delta;
            w.offset[j] = offset;
        }
    }
    return b.ok;
}

bool hevc_inter(Bits& b, Hevc& h) {
    auto& s = h.slice;
    const bool bipred = s.type == 0;
    const bool override = b.read();
    s.active[0] = 1 + (override ? b.ue(14) : h.l0);
    if (bipred) {
        s.active[1] = 1 + (override ? b.ue(14) : h.l1);
        s.mvd_l1_zero = b.read();
    }
    s.cabac_init = h.cabac_init && b.read();
    if (s.temporal) {
        s.from_l0 = !bipred || b.read();
        unsigned count = s.active[!s.from_l0];
        if (count > 1) s.collocated = b.ue(count - 1);
    }
    if (bipred ? h.weighted_bipred : h.weighted_pred) {
        s.luma_denom = b.ue(7);
        int chroma = int(s.luma_denom) + b.se(7);
        if (chroma < 0 || chroma > 7) return false;
        s.chroma_denom = chroma;
        unsigned total = 0;
        if (!hevc_weights(b, s, 0, total) || (bipred && !hevc_weights(b, s, 1, total))) return false;
    }
    s.max_merge = 5 - b.ue(4);
    return b.ok;
}

bool hevc_slice(Bits& b, const Hevc& previous, Hevc& h, bool idr) {
    if (!b.read()) return false;
    if (idr) b.read();
    if (b.ue(63) != h.pps) return false;
    b.read(h.extra_bits);
    auto& s = h.slice;
    s = {};
    s.type = b.ue(2);
    h.num_refs = h.slot = h.rps_bits = 0;
    h.poc = 0;
    if (idr) {
        if (s.type != 2) return false;
    } else if (!hevc_references(b, previous, h, s.type == 2)) return false;
    if (h.reference) {
        h.prev_tid0 = h.poc;
        h.refs[h.num_refs++] = {h.poc, h.slot, false};
    }
    s.temporal = !idr && h.temporal_mvp && b.read();
    s.sao_luma = h.sao && b.read();
    s.sao_chroma = h.sao && b.read();
    if (s.type != 2 && !hevc_inter(b, h)) return false;
    s.qp = 26 + h.qp + b.se(h.ten_bit ? 63 : 51);
    if (s.qp < (h.ten_bit ? -12 : 0) || s.qp > 51) return false;
    if (h.chroma_offsets) {
        s.cb = b.se(12);
        s.cr = b.se(12);
        if (h.cb + s.cb < -12 || h.cb + s.cb > 12 || h.cr + s.cr < -12 || h.cr + s.cr > 12) return false;
    }
    s.disabled = h.deblock_disabled;
    s.beta = h.beta;
    s.tc = h.tc;
    if (h.deblock_override && b.read()) {
        s.disabled = b.read();
        if (!s.disabled) {
            s.beta = b.se(6);
            s.tc = b.se(6);
        }
    }
    s.loop_filter = h.loop_filter && (s.sao_luma || s.sao_chroma || !s.disabled) && b.read();
    if (h.wpp) {
        unsigned entries = b.ue((h.height - 1) >> (h.min_cb + h.diff_cb));
        if (entries) {
            unsigned bits = 1 + b.ue(31);
            while (entries--) b.read(bits);
        }
    }
    // byte_alignment() followed by at least one byte of CABAC data.
    if (!b.read() || b.read((8 - b.consumed % 8) % 8)) return false;
    return b.ok;
}
} // namespace

bool parse_hevc(const Hevc& previous, const uint8_t* data, uint32_t size,
                Hevc& h, uint32_t& offset, uint32_t& bytes, bool& idr) {
    if (!size || size > max_access_unit) return false;
    h = previous;
    bool sps = false, pps = false, picture = false;
    uint32_t pos = start_code(data, 0, size);
    for (uint32_t i = 0; i < pos; ++i) if (data[i]) return false;
    while (pos < size) {
        const uint32_t begin = pos + 3;
        if (begin + 2 >= size || (data[begin] & 0x81) || data[begin + 1] != 1) return false;
        uint32_t next = start_code(data, begin + 2, size);
        uint32_t end = next;
        while (end > begin + 2 && !data[end - 1]) --end;
        if (end == begin + 2) return false;
        Bits b(data + begin + 2, data + end);
        const unsigned kind = data[begin] >> 1;
        if (kind == 33) {
            h = {};
            if (picture || sps || !sequence(b, h)) return false;
            sps = true;
        } else if (kind == 34) {
            if (picture || !sps || pps || !parameters(b, h)) return false;
            pps = true;
        } else if (kind <= 1 || kind == 19 || kind == 20) {
            idr = kind >= 19;
            if (picture || !h.width || sps != pps || (sps && !idr)) return false;
            h.reference = idr || kind == 1;
            if (!hevc_slice(b, previous, h, idr)) return false;
            if (b.next_byte() == data + end) return false;
            h.slice.header_bytes = b.next_byte() - (data + pos);
            offset = pos;
            bytes = end - pos;
            picture = true;
        } else if (picture ? kind != 40 : (kind != 32 && kind != 35 && kind != 39)) return false;
        pos = next;
    }
    return picture;
}
} // namespace gpu::video
