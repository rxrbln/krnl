// Opus audio decoder (RFC 6716, RFC 8251) with the stream headers of Ogg, Matroska and MP4 (RFC 7845)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "media/audio_opus_stream.h"
#include "media/types.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace media {

class OpusAudioDecoder final : public AudioDecoder {
public:
    bool open(const StreamInfo& stream) override {
        if (stream.codec != CodecId::Opus) return false;
        pre_skip_ = 0;
        gain_ = 1;
        channels_ = std::clamp(stream.channels, 1u, 2u);
        coupled_ = channels_ - 1;
        mapping_ = {0, 1};
        size_t streams = 1;
        if (!stream.extradata.empty() && !parse_header(stream.extradata.data(), stream.extradata.size(), streams)) return false;
        streams_.clear();
        for (size_t i = 0; i < streams; i++) streams_.emplace_back(i < coupled_ ? 2 : 1);
        reset();
        return true;
    }

    void reset() override {
        for (auto& s : streams_) s.reset();
        started_ = false;
        skip_ = 0;
    }

    // XOR of the final states of the range decoders, for tests against other decoders
    uint32_t final_range() const {
        uint32_t r = 0;
        for (const auto& s : streams_) r ^= s.final_range();
        return r;
    }

    // An empty packet stands for one that was lost.
    bool decode(const Packet& pkt, AudioFrame& out) override {
        // The samples before the start are only to be dropped there, not after a seek.
        if (!started_ && (pkt.pts_us == kNoPts || pkt.pts_us <= 0)) skip_ = pre_skip_;
        started_ = true;

        const uint8_t* data = pkt.data.data();
        size_t left = pkt.data.size(), frames = 0;
        for (size_t i = 0; i < streams_.size(); i++) {
            auto& s = streams_[i];
            std::vector<float>& pcm = pcm_.size() > i ? pcm_[i] : pcm_.emplace_back();
            pcm.clear();
            if (pkt.data.empty()) {
                s.conceal(0, pcm);
            } else {
                const size_t used = s.decode(data, left, i + 1 < streams_.size(), pcm);
                if (!used) return false;
                data += used;
                left -= used;
            }
            const size_t n = pcm.size() / size_t(s.channels());
            if (i && n != frames) return false;
            frames = n;
        }

        const size_t from = std::min(skip_, frames);
        skip_ -= from;
        out.sample_rate = 48000;
        out.channels = channels_;
        out.pts_us = pkt.pts_us == kNoPts ? kNoPts : pkt.pts_us + int64_t(from) * 1000000 / 48000;
        out.frames = uint32_t(frames - from);
        out.samples.assign(size_t(out.frames) * channels_, 0.f);
        for (size_t c = 0; c < channels_; c++) {
            const size_t m = mapping_[c];
            if (m == 255) continue; // silent
            const size_t s = m < 2 * coupled_ ? m / 2 : m - coupled_;
            const size_t step = size_t(streams_[s].channels());
            const float* p = pcm_[s].data() + from * step + (m < 2 * coupled_ ? m % 2 : 0);
            float* q = out.samples.data() + c;
            for (uint32_t i = 0; i < out.frames; i++, p += step, q += channels_) *q = std::clamp(*p * gain_, -1.f, 1.f);
        }
        return out.frames > 0;
    }

private:
    // OpusHead (RFC 7845, section 5.1) has little endian numbers, the dOps box of MP4 big endian ones and version 0.
    bool parse_header(const uint8_t* p, size_t n, size_t& streams) {
        bool big = false;
        if (n >= 8 && std::memcmp(p, "OpusHead", 8) == 0) {
            p += 8, n -= 8;
            if (n < 1 || p[0] >> 4) return false;
        } else {
            if (n >= 8 && std::memcmp(p + 4, "dOps", 4) == 0) p += 8, n -= 8;
            if (n < 1 || p[0]) return false;
            big = true;
        }
        if (n < 11) return false;
        const auto u16 = [&](size_t at) { return big ? abi::rd_be16(p + at) : abi::rd_le16(p + at); };
        const uint8_t family = p[10];
        channels_ = p[1];
        pre_skip_ = u16(2);
        gain_ = std::pow(10.f, float(int16_t(u16(8))) / (20 * 256.f));
        if (!channels_) return false;
        if (family == 0) {
            coupled_ = channels_ - 1;
            return channels_ <= 2;
        }
        // Family 1 has the channel order of Vorbis, 255 none.
        if ((family != 1 && family != 255) || (family == 1 && channels_ > 8) || n < size_t(13) + channels_) return false;
        streams = p[11];
        coupled_ = p[12];
        mapping_.assign(p + 13, p + 13 + channels_);
        if (!streams || coupled_ > streams || streams + coupled_ > 255) return false;
        return std::all_of(mapping_.begin(), mapping_.end(), [&](uint8_t m) { return m == 255 || m < streams + coupled_; });
    }

    std::vector<opus::StreamDecoder> streams_;
    std::vector<std::vector<float>> pcm_;
    std::vector<uint8_t> mapping_; // channel of the streams for each channel of the output
    uint32_t channels_ = 2;
    size_t coupled_ = 1, pre_skip_ = 0, skip_ = 0;
    float gain_ = 1;
    bool started_ = false;
};

} // namespace media
