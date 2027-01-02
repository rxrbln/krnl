// Central system-wide media codec multiplexer: audio, video (auto HW + SW), images & plugins
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/audio.h"
#include "media/codec.h"
#include "media/image.h"
#include "media/types.h"
#include "media/video.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace media {

// Unified streaming audio decoder interface returned by MediaCodecMux::open_audio_*().
// Uses the seamless windowed-sinc AudioResampler from lib/media/audio.h when converting rates.
class AudioStream {
public:
    virtual ~AudioStream() = default;

    const KrnlAudioInfo& info() const { return info_; }

    // Decodes up to `max_frames` interleaved float32 frames in the stream's native rate & channels.
    // Returns 0 on EOF.
    virtual size_t read_f32(float* dst, size_t max_frames) = 0;

    // Optional bit-exact MSB-aligned int32_t decode in native rate & channels (preserves full 24/32-bit PCM/FLAC).
    // Returns 0 if not supported or on EOF.
    virtual size_t read_s32(int32_t* dst, size_t max_frames) {
        (void)dst;
        (void)max_frames;
        return 0;
    }

    // Decodes up to `max_frames` interleaved PCM frames at native or requested (out_rate, out_ch, out_bits)
    // and explicit byte order (`pcm_flags` from KrnlPcmFlags).
    // Supported out_bits: 0 (stream native), 8 (unsigned 8-bit), 16 (signed 16-bit), 24 (packed 3-byte signed),
    // 32 (signed 32-bit or IEEE float32 when kKrnlPcmFloat is set). Returns 0 on EOF.
    size_t read_pcm(void* dst, size_t max_frames, uint32_t out_rate = 0, uint32_t out_ch = 0,
                    uint32_t out_bits = 0, uint32_t pcm_flags = kKrnlPcmHostEndian);

    // Convenience: interleaved host-endian int16_t samples (resampling/mixing when out_rate/out_ch differ).
    size_t read_s16le(int16_t* dst, size_t max_frames, uint32_t out_rate = 0, uint32_t out_ch = 0);

    bool seek_us(int64_t pts_us);

protected:
    virtual bool seek_stream_us(int64_t pts_us) {
        (void)pts_us;
        return false;
    }

    KrnlAudioInfo info_{};

private:
    AudioResampler       resampler_{};
    uint32_t             resamp_rate_ = 0;
    uint32_t             resamp_ch_ = 0;
    bool                 resamp_eof_ = false;
    std::vector<float>   resamp_fifo_{};
    size_t               resamp_pos_ = 0;
    std::vector<float>   scratch_f32_{};
    std::vector<int32_t> scratch_s32_{};
};

// Unified A/V container + audio + video session returned by MediaCodecMux::open_media_*().
class MediaSession {
public:
    bool open(std::vector<uint8_t>&& bytes, bool allow_hw_video = true);

    const KrnlMediaInfo& info() const { return info_; }
    bool has_audio() const { return info_.has_audio != 0; }
    bool has_video() const { return info_.has_video != 0; }
    bool is_hw_video() const { return info_.video.hw_accelerated != 0; }

    // Decodes the next audio or video frame (draining buffered/reordered video frames at EOF).
    // Returns kKrnlMediaStepAudio, kKrnlMediaStepVideo, or kKrnlMediaStepEof.
    uint32_t step(AudioFrame* out_audio, VideoFrame* out_video,
                  bool want_audio = true, bool want_video = true);
    bool     seek_us(int64_t pts_us);

    const AudioFrame& last_audio() const { return last_audio_; }
    const VideoFrame& last_video() const { return last_video_; }

private:
    std::vector<uint8_t>          buf_;
    std::unique_ptr<class Demuxer> demuxer_;
    std::unique_ptr<AudioDecoder> audio_dec_;
    std::unique_ptr<VideoDecoder> video_dec_;
    int                           audio_idx_ = -1;
    int                           video_idx_ = -1;
    bool                          demux_eof_ = false;
    KrnlMediaInfo                 info_{};
    AudioFrame                    last_audio_{};
    VideoFrame                    last_video_{};
};

// Central system-wide media codec registry & automatic multiplexer.
// Probes in priority order:
//   - Audio: registered / /lib/media & /lib/audio plugins -> lib/media containers+decoders -> libsndsynth MIDI/OPL3
//   - Video: registered / /lib/media plugins -> automatic GPU/DRM HW video decode -> built-in SW decoders
//   - Image: registered / /lib/media plugins -> built-in PNG/JPEG/JXL/GIF/WebP/BMP/PNM/QOI
class MediaCodecMux {
public:
    static MediaCodecMux& instance();

    // Plugin registration & /lib/media/*.so (+ /lib/audio/*.so) scanning.
    bool   register_audio_plugin(const KrnlAudioDecoderPlugin* plugin);
    bool   register_video_plugin(const KrnlVideoDecoderPlugin* plugin);
    bool   register_image_plugin(const KrnlImageDecoderPlugin* plugin);
    size_t scan_plugins(const char* dir_path = nullptr);

    // 1. Streaming audio open
    std::unique_ptr<AudioStream> open_audio_memory(const uint8_t* data, size_t size,
                                                   const char* hint_ext = nullptr,
                                                   const char* sf2_path = nullptr);
    std::unique_ptr<AudioStream> open_audio_file(const char* path, const char* sf2_path = nullptr);

    // 2. Full A/V session open (demux + auto audio + auto HW/SW video)
    std::unique_ptr<MediaSession> open_media_memory(const uint8_t* data, size_t size,
                                                    bool allow_hw_video = true);
    std::unique_ptr<MediaSession> open_media_file(const char* path, bool allow_hw_video = true);

    // 3. Direct automatic codec instantiation (for apps like brwsr that run their own demuxer/MSE)
    std::unique_ptr<AudioDecoder> create_audio_decoder_auto(const StreamInfo& stream);
    std::unique_ptr<VideoDecoder> create_video_decoder_auto(const StreamInfo& stream,
                                                            bool allow_hw = true,
                                                            bool* out_hw = nullptr);

    // 4. Image auto-probing & decoding
    bool probe_image(const uint8_t* data, size_t size, KrnlImageInfo& out_info);
    bool decode_image(const uint8_t* data, size_t size, ImageFrame& out_frame, std::string* out_codec = nullptr);

    // 5. Codec & active HW capability listing
    std::string list_codecs();

    // Compatibility aliases matching AudioCodecMux
    bool register_plugin(const KrnlAudioDecoderPlugin* plugin) { return register_audio_plugin(plugin); }
    std::unique_ptr<AudioStream> open_memory(const uint8_t* data, size_t size,
                                             const char* hint_ext = nullptr,
                                             const char* sf2_path = nullptr) {
        return open_audio_memory(data, size, hint_ext, sf2_path);
    }
    std::unique_ptr<AudioStream> open_file(const char* path, const char* sf2_path = nullptr) {
        return open_audio_file(path, sf2_path);
    }

private:
    MediaCodecMux() = default;
    void ensure_default_plugins_scanned();

    std::vector<const KrnlAudioDecoderPlugin*> audio_plugins_;
    std::vector<const KrnlVideoDecoderPlugin*> video_plugins_;
    std::vector<const KrnlImageDecoderPlugin*> image_plugins_;
    bool scanned_default_dirs_ = false;
};

using AudioCodecMux = MediaCodecMux;

} // namespace media
