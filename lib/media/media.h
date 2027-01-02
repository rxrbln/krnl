// Shared krnl/lib/media umbrella header and high-level MediaPipeline
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/audio.h"
#include "media/capture.h"
#include "media/demux.h"
#include "media/encode.h"
#include "media/filter.h"
#include "media/image.h"
#include "media/jit.h"
#include "media/mux.h"
#include "media/rtmp.h"
#include "media/types.h"
#include "media/video.h"
#include "media/webrtc.h"

#include <memory>
#include <vector>

namespace media {

// High-level reusable demux + audio/video decode pipeline for apps, browsers, and system services.
class MediaPipeline {
public:
    bool open(const uint8_t* data, size_t size, VideoDecoderFactory hw_video_factory = nullptr) {
        close();
        demuxer_ = open_demuxer(data, size);
        if (!demuxer_) return false;

        audio_idx_ = demuxer_->find_stream(MediaType::Audio);
        video_idx_ = demuxer_->find_stream(MediaType::Video);
        const auto& ss = demuxer_->streams();

        if (audio_idx_ >= 0 && static_cast<size_t>(audio_idx_) < ss.size()) {
            audio_dec_ = create_audio_decoder(ss[static_cast<size_t>(audio_idx_)]);
        }
        if (video_idx_ >= 0 && static_cast<size_t>(video_idx_) < ss.size()) {
            video_dec_ = create_video_decoder(ss[static_cast<size_t>(video_idx_)], hw_video_factory);
        }
        return true;
    }

    void close() {
        demuxer_.reset();
        audio_dec_.reset();
        video_dec_.reset();
        audio_idx_ = -1;
        video_idx_ = -1;
        audio_read_ = audio_skip_ = {};
    }

    // For a stream that grows: goes on after the last packet that `before` has decoded from less of it, with its decoder,
    // as sound needs what was before
    void continue_audio(MediaPipeline& before) {
        const StreamInfo *now = audio_stream(), *was = before.audio_stream();
        if (!now || !was || !audio_dec_) return;
        if (before.audio_dec_ && now->codec == was->codec && now->sample_rate == was->sample_rate && now->channels == was->channels &&
            now->extradata == was->extradata)
            audio_dec_ = std::move(before.audio_dec_);
        audio_read_ = audio_skip_ = before.audio_read_;
        if (audio_skip_.pts_us != kNoPts) demuxer_->seek_us(audio_skip_.pts_us);
    }

    std::vector<PacketTime> new_packet_times(MediaType type, size_t known_bytes) const {
        const int i = demuxer_ ? demuxer_->find_stream(type) : -1;
        return i < 0 ? std::vector<PacketTime>{} : demuxer_->new_packet_times(static_cast<uint32_t>(i), known_bytes);
    }

    bool is_open() const { return demuxer_ != nullptr; }
    ContainerId container() const { return demuxer_ ? demuxer_->container() : ContainerId::Unknown; }
    int64_t duration_us() const { return demuxer_ ? demuxer_->duration_us() : 0; }
    const std::vector<StreamInfo>& streams() const {
        static const std::vector<StreamInfo> kEmpty;
        return demuxer_ ? demuxer_->streams() : kEmpty;
    }
    const StreamInfo* audio_stream() const {
        if (!demuxer_ || audio_idx_ < 0) return nullptr;
        return &demuxer_->streams()[static_cast<size_t>(audio_idx_)];
    }
    const StreamInfo* video_stream() const {
        if (!demuxer_ || video_idx_ < 0) return nullptr;
        return &demuxer_->streams()[static_cast<size_t>(video_idx_)];
    }
    bool has_audio_decoder() const { return audio_dec_ != nullptr; }
    bool has_video_decoder() const { return video_dec_ != nullptr; }

    bool seek_us(int64_t pts_us) {
        if (!demuxer_) return false;
        if (audio_dec_) audio_dec_->reset();
        if (video_dec_) video_dec_->reset();
        audio_read_ = audio_skip_ = {};
        return demuxer_->seek_us(pts_us);
    }

    // Reads and decodes the next packet; sets *got_audio or *got_video when decoded.
    // Returns false on EOF.
    bool step(AudioFrame* out_audio, bool* got_audio, VideoFrame* out_video, bool* got_video) {
        if (got_audio) *got_audio = false;
        if (got_video) *got_video = false;
        if (!demuxer_) return false;

        Packet pkt;
        while (demuxer_->read_packet(pkt)) {
            if (static_cast<int>(pkt.stream_index) == audio_idx_ && audio_dec_ && out_audio) {
                if (pkt.pts_us != kNoPts ? audio_skip_.pts_us != kNoPts && pkt.pts_us <= audio_skip_.pts_us
                                         : audio_skip_.packets && audio_skip_.packets--)
                    continue;
                ++audio_read_.packets;
                if (pkt.pts_us != kNoPts) audio_read_.pts_us = pkt.pts_us;
                if (audio_dec_->decode(pkt, *out_audio)) {
                    // What lies before 0 is the delay of the encoder.
                    const int64_t pts = out_audio->pts_us, early = pts != kNoPts && pts < 0 ? -pts : 0;
                    if (early || pkt.trim_us) out_audio->cut(std::max(early, -pkt.trim_us), pkt.trim_us);
                    if (!out_audio->frames) continue;
                    if (got_audio) *got_audio = true;
                    return true;
                }
            } else if (static_cast<int>(pkt.stream_index) == video_idx_ && video_dec_ && out_video) {
                if (video_dec_->decode(pkt, *out_video)) {
                    if (got_video) *got_video = true;
                    return true;
                }
            }
        }
        return false;
    }

    // Convenience helper: decode entire audio track into a single AudioFrame (optionally resampled).
    bool decode_all_audio(AudioFrame& out, uint32_t target_rate = 0, uint32_t target_channels = 0, float gain = 1.0f) {
        out = AudioFrame{};
        if (!demuxer_ || !audio_dec_ || audio_idx_ < 0) return false;
        demuxer_->seek_us(0);

        AudioFrame raw;
        AudioFrame chunk;
        bool got_a = false;
        while (step(&chunk, &got_a, nullptr, nullptr)) {
            if (!got_a || !chunk.valid()) continue;
            if (raw.sample_rate == 0) {
                raw.sample_rate = chunk.sample_rate;
                raw.channels = chunk.channels;
                raw.pts_us = chunk.pts_us;
            }
            if (chunk.sample_rate == raw.sample_rate && chunk.channels == raw.channels) {
                raw.samples.insert(raw.samples.end(), chunk.samples.begin(), chunk.samples.end());
                raw.frames += chunk.frames;
            }
        }
        if (!raw.valid()) return false;
        if ((target_rate > 0 && target_rate != raw.sample_rate) ||
            (target_channels > 0 && target_channels != raw.channels) ||
            gain != 1.0f) {
            uint32_t dr = target_rate ? target_rate : raw.sample_rate;
            uint32_t dc = target_channels ? target_channels : raw.channels;
            AudioResampler::convert(raw, dr, dc, gain, out);
        } else {
            out = std::move(raw);
        }
        return out.valid();
    }

private:
    std::unique_ptr<Demuxer>      demuxer_;
    std::unique_ptr<AudioDecoder> audio_dec_;
    std::unique_ptr<VideoDecoder> video_dec_;
    int audio_idx_ = -1;
    int video_idx_ = -1;
    struct AudioPlace {
        int64_t pts_us = kNoPts;
        size_t packets = 0;
    };
    AudioPlace audio_read_, audio_skip_; // the last packet that was decoded; up to where they are left out
};

} // namespace media
