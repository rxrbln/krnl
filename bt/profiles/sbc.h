// Bluetooth SBC (Subband Codec) Encoder (A2DP v1.3) for krnl
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace bt {

constexpr uint8_t kSbcSyncword  = 0x9Cu;
constexpr uint8_t kMsbcSyncword = 0xADu;
constexpr size_t  kMsbcFrameLen = 57u;
constexpr size_t  kMsbcPcmSamples = 120u;

enum class SbcMode : uint8_t {
    kMono        = 0,
    kDualChannel = 1,
    kStereo      = 2,
    kJointStereo = 3,
};

enum class SbcAlloc : uint8_t {
    kLoudness = 0,
    kSnr      = 1,
};

struct SbcConfig {
    uint32_t freq     = 44100; // 16000, 32000, 44100, 48000
    uint8_t  blocks   = 16;    // 4, 8, 12, 16 (or 15 for mSBC)
    uint8_t  subbands = 8;     // 4, 8
    SbcMode  mode     = SbcMode::kJointStereo;
    SbcAlloc alloc    = SbcAlloc::kLoudness;
    uint8_t  bitpool  = 53;    // 2..250 (default 53 for 44.1kHz, 51 for 48kHz)
    bool     msbc     = false; // HFP 1.7 wideband mSBC (0xAD syncword, 16kHz, 15blk, 8sb, mono, bp=26)
};

// Standard HFP 1.7 mSBC configuration (57 bytes/frame, 120 mono samples @ 16 kHz)
inline SbcConfig msbc_config() {
    SbcConfig cfg{};
    cfg.freq     = 16000;
    cfg.blocks   = 15;
    cfg.subbands = 8;
    cfg.mode     = SbcMode::kMono;
    cfg.alloc    = SbcAlloc::kLoudness;
    cfg.bitpool  = 26;
    cfg.msbc     = true;
    return cfg;
}

// Returns true if all fields in cfg are valid per A2DP v1.3 Section 12.
bool sbc_config_valid(const SbcConfig& cfg);

// Number of audio channels (1 for Mono, 2 otherwise).
inline uint8_t sbc_channels(const SbcConfig& cfg) {
    return (cfg.mode == SbcMode::kMono) ? 1u : 2u;
}

// Number of PCM frames (per channel) consumed by one SBC frame (blocks * subbands).
inline size_t sbc_pcm_frames_per_sbc_frame(const SbcConfig& cfg) {
    return static_cast<size_t>(cfg.blocks) * static_cast<size_t>(cfg.subbands);
}

// Exact encoded SBC frame size in bytes per A2DP v1.3 Section 12.9 (0 if invalid).
size_t sbc_frame_length(const SbcConfig& cfg);

// Freestanding fixed-point integer SBC encoder (no FPU/MMX/SSE required).
class SbcEncoder {
public:
    SbcEncoder() = default;

    bool init(const SbcConfig& cfg);
    void reset();

    bool is_initialized() const { return initialized_; }
    const SbcConfig& config() const { return cfg_; }
    size_t frame_length() const { return frame_len_; }
    size_t pcm_frames_per_frame() const { return sbc_pcm_frames_per_sbc_frame(cfg_); }

    // Encodes `blocks * subbands` interleaved 16-bit signed PCM frames
    // (mono: 1 sample/frame, stereo/dual/joint: 2 samples/frame [L, R]).
    // Returns encoded frame length in bytes, or 0 on error / insufficient out_cap.
    size_t encode_frame(const int16_t* pcm_interleaved, uint8_t* out, size_t out_cap);

private:
    void analyze_4(int ch, const int16_t* pcm, int stride, int32_t out_sb[16][8]);
    void analyze_8(int ch, const int16_t* pcm, int stride, int32_t out_sb[16][8]);

    SbcConfig cfg_{};
    bool      initialized_ = false;
    uint8_t   freq_idx_ = 2;
    uint8_t   blocks_idx_ = 3;
    size_t    frame_len_ = 0;

    // Polyphase analysis filterbank delay lines (up to 2 channels x 80 taps)
    int16_t   x_[2][80]{};
};

// Freestanding fixed-point integer SBC & mSBC decoder (A2DP v1.3 Section 12.7 + HFP 1.7 mSBC).
class SbcDecoder {
public:
    SbcDecoder() = default;

    void reset();

    const SbcConfig& last_config() const { return cfg_; }
    size_t last_frame_length() const { return last_frame_len_; }

    // Parses a 4-byte SBC/mSBC header without decoding audio. Returns expected frame size in bytes, or 0 if invalid.
    static size_t parse_header(const uint8_t* frame, size_t len, SbcConfig& out_cfg);

    // Decodes one SBC or mSBC frame into interleaved 16-bit signed PCM (`out_pcm`, capacity in int16_t samples).
    // Returns number of PCM frames produced (blocks * subbands), or 0 on sync/CRC/length error.
    // If `bytes_consumed` is non-null, writes the exact SBC frame size consumed.
    size_t decode_frame(const uint8_t* frame, size_t frame_len,
                        int16_t* out_pcm, size_t out_sample_cap,
                        size_t* bytes_consumed = nullptr);

private:
    void synthesize_4(int ch, const int32_t sb[16][8], int nblk, int16_t* pcm, int stride);
    void synthesize_8(int ch, const int32_t sb[16][8], int nblk, int16_t* pcm, int stride);

    SbcConfig cfg_{};
    size_t    last_frame_len_ = 0;

    // Polyphase synthesis filterbank delay lines (up to 2 channels x 160 taps, Q15)
    int32_t   v_[2][160]{};
};

} // namespace bt
