// Central audio codec multiplexer: unified streaming decode across all system audio codecs & plugins
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/types.h"
#include "snd/audio_codec.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace media {

// Stateful streaming linear resampler & channel mixer (maintains phase cleanly across chunks).
class StreamResampler {
public:
    void reset(uint32_t src_rate, uint32_t src_ch, uint32_t dst_rate, uint32_t dst_ch);
    // Resamples interleaved float32 frames from `src` (`src_frames` frames) into `out` (appending).
    void push(const float* src, size_t src_frames, std::vector<float>& out);

private:
    uint32_t src_rate_ = 0;
    uint32_t src_ch_ = 0;
    uint32_t dst_rate_ = 0;
    uint32_t dst_ch_ = 0;
    double   phase_ = 0.0;
    bool     have_prev_ = false;
    float    prev_[8]{};
};

// Unified streaming audio decoder interface returned by AudioCodecMux::open().
class AudioStream {
public:
    virtual ~AudioStream() = default;

    const KrnlAudioInfo& info() const { return info_; }

    // Decodes up to `max_frames` interleaved float32 frames in the stream's native rate & channels.
    // Returns 0 on EOF.
    virtual size_t read_f32(float* dst, size_t max_frames) = 0;

    // Decodes up to `max_frames` interleaved S16_LE frames, resampling/mixing to (out_rate, out_ch)
    // when non-zero and differing from the native stream format. Returns 0 on EOF.
    size_t read_s16le(int16_t* dst, size_t max_frames, uint32_t out_rate = 0, uint32_t out_ch = 0);

    virtual bool seek_us(int64_t pts_us) {
        (void)pts_us;
        return false;
    }

protected:
    KrnlAudioInfo info_{};

private:
    StreamResampler    resampler_{};
    uint32_t           resamp_rate_ = 0;
    uint32_t           resamp_ch_ = 0;
    std::vector<float> resamp_fifo_{};
    size_t             resamp_pos_ = 0;
    std::vector<float> scratch_f32_{};
};

// Central system-wide audio codec registry & multiplexer.
// Probes in priority order:
//   1. Registered runtime / /lib/audio/*.so plugin decoders
//   2. Built-in lib/media containers & decoders (WAV, AIFF, AU, FLAC, ADTS AAC, MP4/M4A, WebM/MKV, Ogg/Opus/FLAC)
//   3. Built-in libsndsynth renderers (Standard MIDI File .mid, raw OPL3 .opl)
class AudioCodecMux {
public:
    static AudioCodecMux& instance();

    // Register a custom or dynamically loaded codec plugin.
    bool register_plugin(const KrnlAudioDecoderPlugin* plugin);

    // Scan a directory (default "/lib/audio") for *.so codec plugins exporting krnl_audio_codec_plugin().
    size_t scan_plugins(const char* dir_path = nullptr);

    // Open an audio stream from an in-memory buffer (copies data so caller need not keep buffer alive).
    std::unique_ptr<AudioStream> open_memory(const uint8_t* data, size_t size,
                                             const char* hint_ext = nullptr,
                                             const char* sf2_path = nullptr);

    // Open an audio stream from a file path.
    std::unique_ptr<AudioStream> open_file(const char* path, const char* sf2_path = nullptr);

    // Human-readable summary of all built-in + registered codecs/containers.
    std::string list_codecs() const;

private:
    AudioCodecMux() = default;

    std::vector<const KrnlAudioDecoderPlugin*> plugins_;
    bool scanned_default_dir_ = false;
};

} // namespace media
