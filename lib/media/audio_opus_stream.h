// Opus: packets and frames of one elementary stream (RFC 6716, sections 3 and 4)
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/audio_opus_celt.h"
#include "media/audio_opus_silk.h"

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

class StreamDecoder {
public:
    explicit StreamDecoder(int channels) : channels_(channels), celt_(channels), silk_(channels) {}

    int channels() const { return channels_; }
    // State of the range decoder after the last frame; an encoder has the same.
    uint32_t final_range() const { return final_range_; }

    void reset() {
        celt_.reset();
        silk_.reset();
        last_ = Mode::None;
        early_ = false;
        frame_ = 960;
        final_range_ = 0;
    }

    // Appends the samples of a packet, interleaved, at 48 kHz. Returns the used bytes, 0 if the packet is not valid.
    size_t decode(const uint8_t* data, size_t size, bool delimited, std::vector<float>& out) {
        const size_t used = split_packet(data, size, delimited, frames_);
        if (!used) return 0;
        const Config c(data[0]);
        frame_ = c.samples;
        for (const Slice& f : frames_) {
            const size_t at = out.size();
            out.resize(at + size_t(c.samples * channels_));
            frame(c, f, out.data() + at);
        }
        return used;
    }

    // Appends a replacement for a packet of this many samples that did not arrive, 0: as many as in the last frame.
    void conceal(int samples, std::vector<float>& out) {
        const size_t at = out.size(), n = size_t(samples ? samples : frame_);
        out.resize(at + n * size_t(channels_));
        replace(int(n), out.data() + at);
        final_range_ = 0;
    }

private:
    static constexpr int kFade = celt::kOverlap; // 2.5 ms

    // Section 4.5: layers, and the changes between them
    void frame(const Config& c, const Slice& f, float* out) {
        const int n = c.samples;
        // No data means that the encoder sent nothing.
        if (f.size <= 1) {
            replace(n, out);
            final_range_ = 0;
            return;
        }
        const Mode before = last_;
        const bool was_early = early_, silk = c.mode != Mode::Celt, change = before != Mode::None && before != c.mode;
        float old[2 * 2 * kFade], redundant[2 * 2 * kFade];
        // Without help of the encoder the old layer goes on for a while and fades out.
        bool leave = change && (silk ? before == Mode::Celt : !was_early);
        const int old_size = std::min(2 * kFade, n);
        if (leave && !silk) replace(old_size, old);

        RangeDecoder rd(f.data, f.size);
        if (silk) {
            const int ms = std::max(10, n / 48);
            if (before == Mode::Celt) silk_.reset();
            speech_.resize(size_t(ms * 48 * channels_));
            silk_.decode(rd, c.silk_khz, c.channels, ms, speech_.data());
        }

        // Section 4.5.1: 5 ms of CELT for the change, at the end of the frame
        bool help = false, to_silk = false;
        size_t size = f.size, help_size = 0;
        const bool hybrid = c.mode == Mode::Hybrid;
        if (silk && rd.tell() + 17 + (hybrid ? 20 : 0) <= rd.bits() && (!hybrid || rd.bit_logp(12))) {
            to_silk = rd.bit_logp(1);
            help_size = hybrid ? rd.uint(256) + 2 : f.size - size_t(rd.tell() + 7) / 8;
            help = help_size <= f.size && int(f.size - help_size) * 8 >= rd.tell();
            size = help ? f.size - help_size : 0;
            if (help) rd.shrink(help_size);
        }
        uint32_t help_range = 0;
        const auto decode_help = [&] {
            RangeDecoder r(f.data + size, help_size);
            celt_.decode(r, 1, c.channels, 0, c.end_band, redundant);
            help_range = celt_.final_range();
        };

        end_band_ = c.end_band;
        if (help) leave = false;
        if (leave && silk) replace(old_size, old);
        if (help && to_silk) decode_help();

        if (c.mode == Mode::Silk) {
            std::fill_n(out, n * channels_, 0.f);
            if (before == Mode::Hybrid && !(help && to_silk && was_early)) {
                static constexpr uint8_t kSilence[2] = {0xff, 0xff};
                RangeDecoder r(kSilence, 2);
                celt_.decode(r, 0, c.channels, 0, c.end_band, out);
            }
        } else {
            if (change && !was_early) celt_.reset();
            const int lm = level(n), start = hybrid ? kHybridStart : 0;
            if (size > 1) celt_.decode(rd, lm, c.channels, start, c.end_band, out);
            else celt_.conceal(lm, start, c.end_band, out);
        }
        if (silk)
            for (int i = 0; i < n * channels_; i++) out[i] += speech_[size_t(i)];

        const int part = kFade * channels_;
        if (help && !to_silk) {
            celt_.reset();
            decode_help();
            float* end = out + n * channels_ - part;
            fade(end, redundant + part, end);
        }
        if (help && to_silk) {
            std::copy_n(redundant, part, out);
            fade(redundant + part, out + part, out + part);
        }
        if (leave && n >= 2 * kFade) {
            std::copy_n(old, part, out);
            fade(old + part, out + part, out + part);
        } else if (leave) {
            fade(old, out, out);
        }
        final_range_ = size > 1 ? rd.range() ^ help_range : 0;
        last_ = c.mode;
        early_ = help && !to_silk;
    }

    // Goes on with what was heard last.
    void replace(int n, float* out) {
        for (int at = 0; at < n;) {
            const int lm = std::min(level(n - at), celt::kMaxLm), part = std::min(celt::kShortSize << lm, n - at);
            float* o = out + at * channels_;
            const bool silk = last_ == Mode::Silk || last_ == Mode::Hybrid;
            if (last_ == Mode::None || last_ == Mode::Silk || part < celt::kShortSize) std::fill_n(o, part * channels_, 0.f);
            else celt_.conceal(lm, silk ? kHybridStart : 0, end_band_, o);
            if (silk) {
                const int ms = part > 480 ? 20 : 10;
                speech_.resize(size_t(ms * 48 * channels_));
                silk_.conceal(ms, speech_.data());
                for (int i = 0; i < part * channels_; i++) o[i] += speech_[size_t(i)];
            }
            at += part;
        }
        early_ = false;
    }

    static constexpr int kHybridStart = 17;
    // Largest lm with kShortSize << lm samples
    static int level(int samples) { return std::max(0, ilog(uint32_t(samples / celt::kShortSize)) - 1); }

    void fade(const float* from, const float* to, float* out) const {
        for (int i = 0; i < kFade; i++) {
            const float w = celt_.window()[i] * celt_.window()[i];
            for (int c = 0; c < channels_; c++) {
                const int k = i * channels_ + c;
                out[k] = w * to[k] + (1 - w) * from[k];
            }
        }
    }

    int channels_;
    celt::CeltDecoder celt_;
    silk::SilkDecoder silk_;
    std::vector<Slice> frames_;
    std::vector<float> speech_;
    Mode last_ = Mode::None;
    bool early_ = false; // the last frame had the start of CELT with it
    int frame_ = 960, end_band_ = celt::kBands;
    uint32_t final_range_ = 0;
};

} // namespace media::opus
