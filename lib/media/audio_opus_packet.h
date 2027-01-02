// Opus: layout of a packet (RFC 6716, section 3 and appendix B)
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace media::opus {

enum class Mode : uint8_t { None, Silk, Hybrid, Celt };

// What the first byte of a packet says: table 2
struct Config {
    Mode mode;
    int end_band;  // of the CELT layer
    int silk_khz;  // internal rate of the SILK layer
    int samples;   // of a frame at 48 kHz
    int channels;

    explicit Config(uint8_t toc) {
        static constexpr uint8_t kCeltEnd[4] = {13, 17, 19, 21};
        const int c = toc >> 3;
        channels = toc & 4 ? 2 : 1;
        if (c < 12) {
            mode = Mode::Silk;
            silk_khz = 8 + 4 * (c >> 2);
            end_band = c < 4 ? 13 : 17;
            samples = (c & 3) == 3 ? 2880 : 480 << (c & 3);
        } else if (c < 16) {
            mode = Mode::Hybrid;
            silk_khz = 16;
            end_band = c < 14 ? 19 : 21;
            samples = 480 << (c & 1);
        } else {
            mode = Mode::Celt;
            silk_khz = 0;
            end_band = kCeltEnd[(c - 16) >> 2];
            samples = 120 << (c & 3);
        }
    }
};

struct Slice {
    const uint8_t* data;
    size_t size;
};

// Section 3.2; in a self-delimited packet (appendix B) the last frame has a length, too. Returns the used bytes, 0 if the
// packet is not valid.
inline size_t split_packet(const uint8_t* data, size_t size, bool delimited, std::vector<Slice>& frames) {
    constexpr size_t kMaxFrameBytes = 1275;
    frames.clear();
    if (!size) return 0;
    size_t at = 1, end = size;
    auto length = [&](size_t& v) {
        if (at >= end) return false;
        v = data[at++];
        if (v < 252) return true;
        if (at >= end) return false;
        v += size_t(data[at++]) * 4;
        return true;
    };

    const int code = data[0] & 3;
    size_t count = code == 0 ? 1 : 2, padding = 0;
    bool equal = code < 2;
    if (code == 3) {
        if (at >= end) return 0;
        const uint8_t v = data[at++];
        count = v & 63;
        equal = !(v & 128);
        if (!count || count * size_t(Config(data[0]).samples) > 5760) return 0;
        if (v & 64) {
            uint8_t p;
            do {
                if (at >= end) return 0;
                p = data[at++];
                padding += p == 255 ? 254 : p;
            } while (p == 255);
            if (padding > end - at) return 0;
            if (!delimited) end -= padding;
        }
    }

    std::vector<size_t> sizes(count);
    size_t sum = 0;
    if (!equal)
        for (size_t i = 0; i + 1 < count; i++) {
            if (!length(sizes[i])) return 0;
            sum += sizes[i];
        }
    if (delimited) {
        if (!length(sizes[count - 1])) return 0;
        if (equal) std::fill(sizes.begin(), sizes.end(), sizes[count - 1]), sum = sizes[0] * (count - 1);
    } else if (equal) {
        if ((end - at) % count) return 0;
        std::fill(sizes.begin(), sizes.end(), (end - at) / count);
        sum = sizes[0] * (count - 1);
    } else {
        if (sum > end - at) return 0;
        sizes[count - 1] = end - at - sum;
    }
    sum += sizes[count - 1];
    if (sizes[count - 1] > kMaxFrameBytes || sum > end - at || (delimited && padding > end - at - sum)) return 0;
    for (const size_t n : sizes) {
        frames.push_back({data + at, n});
        at += n;
    }
    return at + padding;
}

// Samples of a packet at 48 kHz, 0 if it is not valid
inline int packet_samples(const uint8_t* data, size_t size) {
    if (!size) return 0;
    const int code = data[0] & 3, count = code == 0 ? 1 : code < 3 ? 2 : size > 1 ? data[1] & 63 : 0;
    const int n = count * Config(data[0]).samples;
    return n <= 5760 ? n : 0;
}

} // namespace media::opus
