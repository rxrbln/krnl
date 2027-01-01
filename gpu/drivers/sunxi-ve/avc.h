// Allwinner A64 Video Engine H.264 slice and reference table packing.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "video/annexb.h"
#include "video/h264.h"

namespace fb::ve {
using gpu::video::Bits;
using gpu::video::H264;

// The shared Annex B parser checks DPB mutations, PPS and all slices. The VE
// also needs the exact header length, explicit reference lists and weights.
struct Slice {
    uint32_t sps{}, pps{}, shs{}, shs2{}, qp{}, bits{}, denom{};
    uint32_t refs[2][8]{}, weights[2][96]{};
    bool weighted{};

    static uint32_t weight(Bits& b) {
        const auto scale = b.se(128);
        const auto offset = b.se(128);
        return (uint32_t(scale) & 511) | ((uint32_t(offset) & 511) << 16);
    }

    void read_weights(Bits& b, unsigned list, unsigned count) {
        for (unsigned i = 0; i < count; ++i) {
            weights[list][i] = b.read() ? weight(b) : 1u << (denom & 7);
            const bool chroma = b.read();
            for (unsigned c = 0; c < 2; ++c)
                weights[list][32 + i * 2 + c] = chroma ? weight(b) : 1u << (denom >> 4);
        }
    }

    bool reference_list(Bits& b, const H264& h, const H264& prev, unsigned list, unsigned count,
                        unsigned type, unsigned* order) {
        // Initial list order is most recent first for P, nearest past/future
        // picture first for B. The other temporal direction follows it.
        const unsigned n = prev.num_refs;
        if (!n || n > gpu::video::max_h264_refs || count > 16) return false;
        auto before = [&](unsigned a, unsigned z) {
            if (!type) return a > z;
            const auto x = prev.refs[a].poc, y = prev.refs[z].poc;
            if ((x < h.poc) != (y < h.poc)) return (x < h.poc) != bool(list);
            return x < h.poc ? x > y : x < y;
        };
        unsigned sorted[32]{};
        for (unsigned i = 0; i < n; ++i) {
            unsigned j = i;
            while (j && before(i, sorted[j - 1])) {
                sorted[j] = sorted[j - 1];
                --j;
            }
            sorted[j] = i;
        }
        if (!list) {
            for (unsigned i = 0; i < n; ++i) order[i] = sorted[i];
        } else if (n > 1 && !__builtin_memcmp(order, sorted, n * sizeof(unsigned))) {
            const auto tmp = sorted[0];
            sorted[0] = sorted[1];
            sorted[1] = tmp;
        }

        unsigned length = n;
        if (b.read()) {
            unsigned pred = h.frame, mask = (1u << h.frame_bits) - 1;
            for (unsigned pos = 0; b.ok; ++pos) {
                unsigned op = b.ue(3);
                if (op == 3) break;
                if (op == 2 || pos == count || pos > length) return false;
                unsigned step = b.ue(mask) + 1;
                pred = (op ? pred + step : pred - step) & mask;
                unsigned ref = 0;
                while (ref < n && prev.refs[ref].frame != pred) ++ref;
                if (ref == n) return false;
                unsigned at = pos;
                while (at < length && sorted[at] != ref) ++at;
                if (at == length) ++length;
                while (at > pos) {
                    sorted[at] = sorted[at - 1];
                    --at;
                }
                sorted[pos] = ref;
            }
        }
        if (length < count) return false;
        for (unsigned i = 0; i < count; ++i) {
            const unsigned slot = prev.refs[sorted[i]].slot;
            if (slot > gpu::video::max_h264_refs) return false;
            refs[list][i / 4] |= (slot << 1) << ((i % 4) * 8);
        }
        return b.ok;
    }

    bool read(const H264& h, const H264& prev, const uint8_t* nal, uint32_t bytes) {
        if (bytes < 2 || !h.width || !h.height || h.frame_bits > 16 || h.poc_bits > 16) return false;
        Bits b(nal + 1, nal + bytes);
        const unsigned first = b.ue(h.width * h.height / 256 - 1), type = b.ue(9) % 5;
        if (type > 2 || b.ue(255) != h.pps || b.read(h.frame_bits) != h.frame) return false;
        const bool idr = (nal[0] & 31) == 5;
        if (idr) b.ue(65535);
        if (!h.poc_type) b.read(h.poc_bits);
        unsigned l0 = 1, l1 = 1, direct = 0;
        if (type != 2) {
            if (type == 1) direct = b.read();
            l0 = h.l0;
            if (type == 1) l1 = h.l1;
            if (b.read()) {
                l0 = b.ue(15) + 1;
                if (type == 1) l1 = b.ue(15) + 1;
            }
            unsigned order[gpu::video::max_h264_refs]{};
            if (!reference_list(b, h, prev, 0, l0, type, order) ||
                (type == 1 && !reference_list(b, h, prev, 1, l1, type, order))) return false;
            weighted = type ? h.weighted_bipred == 1 : h.weighted_pred;
            if (weighted) {
                denom = b.ue(7);
                denom |= b.ue(7) << 4;
                read_weights(b, 0, l0);
                if (type) read_weights(b, 1, l1);
            }
        }
        if (idr) b.read(2);
        else if (h.reference && b.read()) {
            while (const unsigned op = b.ue(6)) {
                if (op != 1) return false;
                b.ue((1u << h.frame_bits) - 1);
            }
        }
        const unsigned cabac = type != 2 && h.cabac ? b.ue(2) : 0;
        const int q = 26 + h.qp + b.se(51);
        const unsigned filter = h.deblock ? b.ue(2) : 0;
        unsigned alpha = 0, beta = 0;
        if (h.deblock && filter != 1) {
            alpha = b.se(6) & 15;
            beta = b.se(6) & 15;
        }
        if (!b.ok || q < 0 || q > 51) return false;
        bits = 8 + b.consumed; // NAL header and unescaped RBSP bits
        const unsigned cols = h.width / 16;
        sps = (1u << 19) | (1u << 18) | (unsigned(h.direct) << 16) |
              ((cols - 1) << 8) | (h.height / 16 - 1);
        pps = (unsigned(h.cabac) << 15) | ((l0 - 1) << 10) | ((l1 - 1) << 5) |
              (unsigned(h.weighted_pred) << 4) | (h.weighted_bipred << 2) |
              (unsigned(h.constrained) << 1) | unsigned(h.transform8);
        shs = ((first % cols) << 24) | ((first / cols) << 16) | (unsigned(h.reference) << 12) |
              (type << 8) | (unsigned(!first) << 5) | (direct << 2) | cabac;
        shs2 = ((l0 - 1) << 24) | ((l1 - 1) << 16) | (1u << 12) | (filter << 8) | (alpha << 4) | beta;
        qp = (1u << 24) | ((h.second_chroma & 63u) << 16) | ((h.chroma & 63u) << 8) | unsigned(q);
        return true;
    }
};
} // namespace fb::ve
