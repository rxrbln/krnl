// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "h264.h"
#include "annexb.h"

namespace gpu::video {
namespace {
void hrd(Bits& b) {
    unsigned count = b.ue(31) + 1;
    b.read(8);
    while (count--) {
        b.ue(0xffffff);
        b.ue(0xffffff);
        b.read();
    }
    b.read(20);
}

bool vui(Bits& b, H264& h) {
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
    if (b.read()) {
        h.num_units_in_tick = b.read(32);
        h.time_scale = b.read(32);
        h.fixed_frame_rate = b.read();
        if (!h.time_scale || !h.num_units_in_tick) return false;
    }
    bool nal = b.read();
    if (nal) hrd(b);
    bool vcl = b.read();
    if (vcl) hrd(b);
    if (nal || vcl) b.read();
    b.read(); // pic_struct_present_flag
    if (b.read()) {
        b.read();
        for (unsigned i = 0; i < 4; ++i) b.ue(16);
        h.max_reorder = b.ue(max_h264_refs);
        unsigned buffering = b.ue(16);
        if (buffering < h.max_refs || buffering < h.max_reorder) return false;
    }
    return b.ok;
}

bool sequence(Bits& b, H264& h) {
    h.profile = b.read(8);
    b.read(8);
    h.level = b.read(8);
    h.sps = b.ue(31);
    if (h.profile == 100) {
        if (b.ue(3) != 1 || b.ue(6) || b.ue(6) || b.read() || b.read()) return false;
    } else if (h.profile != 66 && h.profile != 77) return false;
    h.frame_bits = 4 + b.ue(12);
    h.poc_type = b.ue(2);
    if (h.poc_type == 1) return false;
    h.poc_bits = h.poc_type == 0 ? 4 + b.ue(12) : 0;
    h.max_refs = b.ue(max_h264_refs);
    if (b.read()) return false; // gaps in frame_num
    h.max_reorder = h.poc_type == 0 && h.profile != 66 ? h.max_refs : 0;
    h.width = 16 * (1 + b.ue(max_width / 16 - 1));
    h.height = 16 * (1 + b.ue(max_height / 16 - 1));
    if (!b.read()) return false;
    h.direct = b.read();
    h.visible_width = h.width;
    h.visible_height = h.height;
    if (b.read()) {
        if (b.ue(0)) return false;
        h.visible_width -= 2 * b.ue(h.width / 2 - 1);
        if (b.ue(0)) return false;
        h.visible_height -= 2 * b.ue(h.height / 2 - 1);
    }
    if (b.read() && !vui(b, h)) return false;
    return b.trailing() && h.level <= 52 && h.width >= 64 && h.height >= 64;
}

bool parameters(Bits& b, H264& h) {
    h.pps = b.ue(255);
    if (b.ue(31) != h.sps) return false;
    h.cabac = b.read();
    if (b.read() || b.ue(7)) return false;
    h.l0 = b.ue(15) + 1;
    h.l1 = b.ue(15) + 1;
    h.weighted_pred = b.read();
    h.weighted_bipred = b.read(2);
    if (h.weighted_bipred == 3) return false;
    h.qp = b.se(26);
    if (h.qp > 25 || b.se(26)) return false;
    h.chroma = h.second_chroma = b.se(12);
    h.deblock = b.read();
    h.constrained = b.read();
    if (b.read()) return false;
    h.transform8 = false;
    if (!b.trailing()) {
        h.transform8 = b.read();
        if (b.read()) return false;
        h.second_chroma = b.se(12);
    }
    return b.trailing();
}

// The engine parses list reordering and weights itself. Walk each table
// here to locate reference marking and check every short-term selector.
bool list(Bits& b, const H264& h, unsigned active) {
    if (!b.read()) return b.ok;
    const uint32_t mask = (1u << h.frame_bits) - 1;
    uint32_t pred = h.frame;
    for (unsigned i = 0; i <= active; ++i) {
        unsigned op = b.ue(3);
        if (op == 3) return b.ok;
        if (op == 2 || i == active) return false;
        unsigned step = b.ue(mask) + 1;
        pred = (op ? pred + step : pred - step) & mask;
        unsigned j = 0;
        while (j < h.num_refs && h.refs[j].frame != pred) ++j;
        if (j == h.num_refs) return false;
    }
    return false;
}

void weights(Bits& b, unsigned active) {
    for (unsigned i = 0; i < active; ++i) {
        if (b.read()) {
            b.se(128);
            b.se(128);
        }
        if (b.read()) for (unsigned j = 0; j < 4; ++j) b.se(128);
    }
}

struct Slice {
    uint32_t first = 0, frame = 0, poc_lsb = 0, idr_id = 0;
    uint32_t remove = 0; // bit per previous DPB entry
    bool adaptive = false;
};

bool slice(Bits& b, bool idr, const H264& h, Slice& s) {
    s.first = b.ue(h.width * h.height / 256 - 1);
    const unsigned type = b.ue(9) % 5;
    if (type > 2 || (idr && type != 2) || b.ue(255) != h.pps) return false;
    s.frame = b.read(h.frame_bits);
    if (idr) {
        if (s.frame || !h.reference) return false;
        s.idr_id = b.ue(65535);
    }
    if (!h.poc_type) s.poc_lsb = b.read(h.poc_bits);
    if (type != 2) {
        if (!h.num_refs || s.frame != h.frame) return false;
        if (type == 1) b.read(); // direct_spatial_mv_pred_flag
        unsigned l0 = h.l0, l1 = h.l1;
        if (b.read()) {
            l0 = b.ue(15) + 1;
            if (type == 1) l1 = b.ue(15) + 1;
        }
        if (!list(b, h, l0) || (type == 1 && !list(b, h, l1))) return false;
        if ((!type && h.weighted_pred) || (type == 1 && h.weighted_bipred == 1)) {
            b.ue(7);
            b.ue(7);
            weights(b, l0);
            if (type == 1) weights(b, l1);
        }
    }
    if (idr) {
        b.read();
        if (b.read()) return false; // no long-term pictures
    } else if (h.reference && (s.adaptive = b.read())) {
        // MMCO 1 covers short-term eviction, including hierarchical B frames.
        const unsigned mask = (1u << h.frame_bits) - 1;
        while (unsigned op = b.ue(6)) {
            if (op != 1) return false;
            unsigned victim = (s.frame - b.ue(mask) - 1) & mask;
            unsigned i = 0;
            while (i < h.num_refs && h.refs[i].frame != victim) ++i;
            if (i == h.num_refs || (s.remove & (1u << i))) return false;
            s.remove |= 1u << i;
        }
    }
    if (type != 2 && h.cabac) b.ue(2);
    const int qp = 26 + h.qp + b.se(51);
    if (h.deblock && b.ue(2) != 1) {
        b.se(6);
        b.se(6);
    }
    return b.ok && qp >= 0 && qp <= 51;
}

// Use the last reference picture for POC wrap, never the last displayed
// picture. Keep the old DPB intact until the new picture has a free slot.
bool finish(H264& h, const Slice& s, bool idr) {
    if (idr) h.num_refs = 0;
    int64_t last = h.num_refs ? h.refs[h.num_refs - 1].poc : 0;
    int64_t poc = 0;
    if (h.poc_type == 0) {
        int64_t range = 1 << h.poc_bits;
        int64_t low = last & (range - 1);
        poc = last - low + s.poc_lsb;
        if (low - s.poc_lsb >= range / 2) poc += range;
        else if (s.poc_lsb - low > range / 2) poc -= range;
    } else if (!idr) poc = last + (h.reference ? 2 : 1);
    if (poc < INT32_MIN || poc > INT32_MAX) return false;
    h.poc = static_cast<int32_t>(poc);
    h.frame = s.frame;
    uint32_t used = 0;
    for (unsigned i = 0; i < h.num_refs; ++i) used |= 1u << h.refs[i].slot;
    h.slot = 0;
    while (used & (1u << h.slot)) ++h.slot;
    if (h.reference && h.max_refs) {
        uint32_t remove = s.remove;
        if (!s.adaptive && h.num_refs == h.max_refs) remove = 1;
        unsigned count = 0;
        for (unsigned i = 0; i < h.num_refs; ++i)
            if (!(remove & (1u << i))) h.refs[count++] = h.refs[i];
        if (count >= h.max_refs) return false;
        h.refs[count++] = {h.frame, h.slot, h.poc};
        h.num_refs = count;
    }
    return true;
}
} // namespace

bool parse(const H264& previous, const uint8_t* data, uint32_t size, Picture& out) {
    if (!size || size > max_access_unit) return false;
    H264 h = previous;
    Slice first{};
    unsigned last_mb = 0;
    bool got_sps = false, got_pps = false, picture = false;
    uint32_t pos = start_code(data, 0, size);
    for (uint32_t i = 0; i < pos; ++i) if (data[i]) return false;
    while (pos < size) {
        const uint32_t begin = pos + 3;
        if (begin >= size || data[begin] & 0x80) return false;
        uint32_t next = start_code(data, begin + 1, size);
        uint32_t end = next;
        while (end > begin + 1 && !data[end - 1]) --end;
        if (end <= begin + 1) return false;
        Bits b(data + begin + 1, data + end);
        const unsigned kind = data[begin] & 31;
        if (kind == 7) {
            h = {};
            if (picture || got_sps || !sequence(b, h)) return false;
            got_sps = true;
        } else if (kind == 8) {
            if (picture || !got_sps || got_pps || !parameters(b, h)) return false;
            got_pps = true;
        } else if (kind == 1 || kind == 5) {
            const bool idr = kind == 5;
            bool reference = data[begin] & 0x60;
            if (!h.width || got_sps != got_pps || (got_sps && !idr)) return false;
            if (!picture) {
                h.reference = reference;
                h.frame = idr ? 0 : ((previous.frame + unsigned(previous.reference)) & ((1u << h.frame_bits) - 1));
                if (!slice(b, idr, h, first) || first.first || first.frame != h.frame) return false;
                out.idr = idr;
                out.offset = pos;
                picture = true;
            } else {
                Slice s{};
                if (idr != out.idr || reference != h.reference || !slice(b, idr, h, s) ||
                    s.first <= last_mb || s.frame != first.frame || s.poc_lsb != first.poc_lsb ||
                    s.idr_id != first.idr_id || s.adaptive != first.adaptive || s.remove != first.remove) return false;
                last_mb = s.first;
            }
            out.size = end - out.offset;
        } else if (picture || (kind != 6 && kind != 9 && kind != 12)) return false;
        pos = next;
    }
    if (!picture || !finish(h, first, out.idr)) return false;
    out.state = h;
    return true;
}
} // namespace gpu::video
