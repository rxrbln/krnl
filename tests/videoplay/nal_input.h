// Progressive AVC and HEVC samples for the krnl video decoder.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <vector>

namespace videoplay {
class NalInput {
    using Bytes = std::vector<uint8_t>;
    static constexpr size_t limit = 1u << 20;
    unsigned prefix = 0;
    Bytes headers;
    bool hevc = false;

    unsigned type(uint8_t byte) const { return hevc ? (byte >> 1) & 63 : byte & 31; }

    // Validate lengths before growing the access unit. A four-byte length
    // in the range 256..511 has the same leading bytes as a start code.
    bool append(Bytes& out, const Bytes& src, size_t& pos, unsigned n, unsigned kind = 0) {
        if (src.size() - pos < n) return false;
        uint32_t bytes = 0;
        while (n--) bytes = (bytes << 8) | src[pos++];
        if (bytes < (hevc ? 2u : 1u) || bytes > src.size() - pos || out.size() > limit - 4 ||
            bytes > limit - 4 - out.size() || (kind && type(src[pos]) != kind)) return false;
        out.insert(out.end(), {0, 0, 0, 1});
        out.insert(out.end(), src.data() + pos, src.data() + pos + bytes);
        pos += bytes;
        return true;
    }

    // ISO/IEC 14496-15, HEVCDecoderConfigurationRecord. The sample
    // length size is independent of the 16-bit lengths inside hvcC.
    bool hvcc(const Bytes& c) {
        if (c.size() < 23 || c[0] != 1) return false;
        prefix = (c[21] & 3) + 1;
        if (prefix == 3) return false;
        size_t pos = 23;
        bool sps = false, pps = false;
        for (unsigned a = 0; a < c[22]; ++a) {
            if (c.size() - pos < 3) return false;
            unsigned kind = c[pos++] & 63;
            unsigned count = (c[pos] << 8) | c[pos + 1];
            pos += 2;
            while (count--) {
                if ((kind == 33 && sps) || (kind == 34 && pps)) return false;
                const auto before = headers.size();
                if (!kind || !append(headers, c, pos, 2, kind)) return false;
                if (kind < 32 || kind > 34) headers.resize(before); // SEI
                sps |= kind == 33;
                pps |= kind == 34;
            }
        }
        return pos == c.size() && sps == pps;
    }

public:
    bool open(const Bytes& config, bool h265 = false) {
        hevc = h265;
        prefix = 0;
        headers.clear();
        if (config.empty()) return true; // Annex B demuxer
        if (hevc) return hvcc(config);
        if (config.size() < 7 || config[0] != 1 || (config[5] & 31) != 1) return false;
        prefix = (config[4] & 3) + 1;
        size_t pos = 6;
        // The DRM parser supports one active SPS and PPS per sequence.
        return prefix != 3 && append(headers, config, pos, 2, 7) &&
               pos < config.size() && config[pos++] == 1 && append(headers, config, pos, 2, 8);
    }

    bool packet(const Bytes& data, Bytes& out) {
        if (data.empty() || data.size() > limit) return false;
        if (!prefix) {
            out = data;
            return true;
        }
        out.clear();
        size_t pos = 0;
        bool sps = false, pps = false;
        while (pos < data.size()) {
            const auto begin = out.size();
            if (!append(out, data, pos, prefix)) return false;
            const unsigned kind = type(out[begin + 4]);
            sps |= kind == (hevc ? 33u : 7u);
            pps |= kind == (hevc ? 34u : 8u);
        }
        // Encoders using repeat-headers already carry the parameter sets
        // in their IDR samples. A duplicate SPS/PPS pair is invalid here.
        if (sps != pps) return false;
        if (!sps && !headers.empty()) {
            if (out.size() > limit - headers.size()) return false;
            out.insert(out.begin(), headers.begin(), headers.end());
        }
        headers.clear();
        return true;
    }
};
} // namespace videoplay
