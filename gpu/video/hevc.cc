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

void hevc_weights(Bits& b, unsigned count) {
    bool luma[15], chroma[15];
    for (unsigned i = 0; i < count; ++i) luma[i] = b.read();
    for (unsigned i = 0; i < count; ++i) chroma[i] = b.read();
    for (unsigned i = 0; i < count; ++i) {
        if (luma[i]) {
            b.se(128);
            b.se(128);
        }
        if (chroma[i]) for (unsigned j = 0; j < 2; ++j) {
            b.se(128);
            b.se(512);
        }
    }
}

bool hevc_inter(Bits& b, const Hevc& h, bool bipred, bool temporal) {
    unsigned l0 = h.l0, l1 = h.l1;
    if (b.read()) {
        l0 = b.ue(14);
        if (bipred) l1 = b.ue(14);
    }
    if (bipred) b.read(); // mvd_l1_zero_flag
    if (h.cabac_init) b.read();
    if (temporal) {
        unsigned list = (!bipred || b.read()) ? l0 : l1;
        if (list) b.ue(list); // collocated_ref_idx
    }
    if (bipred ? h.weighted_bipred : h.weighted_pred) {
        int32_t denom = b.ue(7);
        int32_t chroma = denom + b.se(7);
        if (chroma < 0 || chroma > 7) return false;
        hevc_weights(b, l0 + 1);
        if (bipred) hevc_weights(b, l1 + 1);
    }
    b.ue(4); // five_minus_max_num_merge_cand
    return b.ok;
}

bool hevc_slice(Bits& b, const Hevc& previous, Hevc& h, bool idr) {
    if (!b.read()) return false;
    if (idr) b.read();
    if (b.ue(63) != h.pps) return false;
    b.read(h.extra_bits);
    const unsigned type = b.ue(2);
    h.num_refs = h.slot = h.rps_bits = 0;
    h.poc = 0;
    if (idr) {
        if (type != 2) return false;
    } else if (!hevc_references(b, previous, h, type == 2)) return false;
    if (h.reference) {
        h.prev_tid0 = h.poc;
        h.refs[h.num_refs++] = {h.poc, h.slot, false};
    }
    bool temporal = !idr && h.temporal_mvp && b.read();
    bool sao = h.sao && b.read(2);
    if (type != 2 && !hevc_inter(b, h, type == 0, temporal)) return false;
    int qp = 26 + h.qp + b.se(h.ten_bit ? 63 : 51);
    if (qp < (h.ten_bit ? -12 : 0) || qp > 51) return false;
    if (h.chroma_offsets) {
        int cb = h.cb + b.se(12);
        int cr = h.cr + b.se(12);
        if (cb < -12 || cb > 12 || cr < -12 || cr > 12) return false;
    }
    bool disabled = h.deblock_disabled;
    if (h.deblock_override && b.read()) {
        disabled = b.read();
        if (!disabled) {
            b.se(6);
            b.se(6);
        }
    }
    if (h.loop_filter && (sao || !disabled)) b.read();
    if (h.wpp) {
        unsigned entries = b.ue((h.height - 1) >> (h.min_cb + h.diff_cb));
        if (entries) {
            unsigned bits = 1 + b.ue(31);
            while (entries--) b.read(bits);
        }
    }
    // byte_alignment() followed by at least one byte of CABAC data.
    if (!b.read() || b.read((8 - b.consumed % 8) % 8)) return false;
    b.read(8);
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
            offset = pos;
            bytes = end - pos;
            picture = true;
        } else if (picture ? kind != 40 : (kind != 32 && kind != 35 && kind != 39)) return false;
        pos = next;
    }
    return picture;
}
} // namespace gpu::video
