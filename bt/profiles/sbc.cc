// Bluetooth SBC (Subband Codec) Encoder (A2DP v1.3) for krnl
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bt/profiles/sbc.h"

namespace bt {

namespace {

// A2DP v1.3 Appendix B Table B.1: 4-subband 40-tap prototype filter (Q20 fixed-point)
constexpr int32_t kProto4Q20[40] = {
          0,     563,    1564,    2867,    4024,    4081,    1956,   -3209,
      11444,   21431,   30278,   33758,   27134,    6430,  -30222,  -81418,
     142180,  204460,  258617,  295518,  308612,  295518,  258617,  204460,
    -142180,  -81418,  -30222,    6430,   27134,   33758,   30278,   21431,
     -11444,   -3209,    1956,    4081,    4024,    2867,    1564,     563,
};

// A2DP v1.3 Appendix B Table B.2: 8-subband 80-tap prototype filter (Q20 fixed-point)
constexpr int32_t kProto8Q20[80] = {
          0,     164,     360,     582,     864,    1195,    1548,    1870,
       2110,    2206,    2091,    1695,     946,    -187,   -1730,   -3667,
       5934,    8419,   10966,   13366,   15364,   16677,   17009,   16063,
      13566,    9288,    3066,   -5155,  -15352,  -27378,  -40973,  -55771,
      71302,   87016,  102315,  116598,  129252,  139738,  147591,  152452,
     154094,  152452,  147591,  139738,  129252,  116598,  102315,   87016,
     -71302,  -55771,  -40973,  -27378,  -15352,   -5155,    3066,    9288,
      13566,   16063,   17009,   16677,   15364,   13366,   10966,    8419,
      -5934,   -3667,   -1730,    -187,     946,    1695,    2091,    2206,
       2110,    1870,    1548,    1195,     864,     582,     360,     164,
};

// Cosine modulation matrices M[k][i] = cos((k + 0.5) * (i - M/2) * pi / M) in Q15
constexpr int32_t kCos4Q15[4][8] = {
    { 23170,  30274,  32768,  30274,  23170,  12540,      0, -12540},
    {-23170,  12540,  32768,  12540, -23170, -30274,      0,  30274},
    {-23170, -12540,  32768, -12540, -23170,  30274,      0, -30274},
    { 23170, -30274,  32768, -30274,  23170, -12540,      0,  12540},
};

constexpr int32_t kCos8Q15[8][16] = {
    { 23170,  27246,  30274,  32138,  32768,  32138,  30274,  27246,  23170,  18205,  12540,   6393,      0,  -6393, -12540, -18205},
    {-23170,  -6393,  12540,  27246,  32768,  27246,  12540,  -6393, -23170, -32138, -30274, -18205,      0,  18205,  30274,  32138},
    {-23170, -32138, -12540,  18205,  32768,  18205, -12540, -32138, -23170,   6393,  30274,  27246,      0, -27246, -30274,  -6393},
    { 23170, -18205, -30274,   6393,  32768,   6393, -30274, -18205,  23170,  27246, -12540, -32138,      0,  32138,  12540, -27246},
    { 23170,  18205, -30274,  -6393,  32768,  -6393, -30274,  18205,  23170, -27246, -12540,  32138,      0, -32138,  12540,  27246},
    {-23170,  32138, -12540, -18205,  32768, -18205, -12540,  32138, -23170,  -6393,  30274, -27246,      0,  27246, -30274,   6393},
    {-23170,   6393,  12540, -27246,  32768, -27246,  12540,   6393, -23170,  32138, -30274,  18205,      0, -18205,  30274, -32138},
    { 23170, -27246,  30274, -32138,  32768, -32138,  30274, -27246,  23170, -18205,  12540,  -6393,      0,   6393, -12540,  18205},
};

// A2DP v1.3 Table 12.18 & 12.19: Loudness offset tables
constexpr int8_t kOffset4[4][4] = {
    {-1,  0,  0,  0}, // 16 kHz
    {-2,  0,  0,  1}, // 32 kHz
    {-2,  0,  0,  1}, // 44.1 kHz
    {-2,  0,  0,  1}, // 48 kHz
};

constexpr int8_t kOffset8[4][8] = {
    {-2,  0,  0,  0,  0,  0,  0,  1}, // 16 kHz
    {-3,  0,  0,  0,  0,  0,  1,  2}, // 32 kHz
    {-4,  0,  0,  0,  0,  0,  1,  2}, // 44.1 kHz
    {-4,  0,  0,  0,  0,  0,  1,  2}, // 48 kHz
};

int freq_to_index(uint32_t freq) {
    switch (freq) {
        case 16000: return 0;
        case 32000: return 1;
        case 44100: return 2;
        case 48000: return 3;
        default:    return -1;
    }
}

int blocks_to_index(uint8_t blocks) {
    switch (blocks) {
        case 4:  return 0;
        case 8:  return 1;
        case 12: return 2;
        case 16: return 3;
        default: return -1;
    }
}

uint32_t index_to_freq(uint8_t idx) {
    static constexpr uint32_t kFreqs[4] = {16000u, 32000u, 44100u, 48000u};
    return kFreqs[idx & 3u];
}

uint8_t index_to_blocks(uint8_t idx) {
    static constexpr uint8_t kBlocks[4] = {4u, 8u, 12u, 16u};
    return kBlocks[idx & 3u];
}

inline int16_t clamp_i16(int64_t v) {
    if (v > 32767LL) return 32767;
    if (v < -32768LL) return -32768;
    return static_cast<int16_t>(v);
}

// MSB-first bitstream reader
class BitReader {
public:
    BitReader(const uint8_t* buf, size_t len) : buf_(buf), len_(len) {}

    bool read(int nbits, uint32_t& out) {
        uint32_t v = 0;
        for (int i = 0; i < nbits; ++i) {
            if (byte_pos_ >= len_) return false;
            const uint8_t bit = static_cast<uint8_t>((buf_[byte_pos_] >> (7 - bit_pos_)) & 1u);
            v = (v << 1) | bit;
            ++bit_pos_;
            if (bit_pos_ == 8) {
                bit_pos_ = 0;
                ++byte_pos_;
            }
        }
        out = v;
        return true;
    }

private:
    const uint8_t* buf_ = nullptr;
    size_t         len_ = 0;
    size_t         byte_pos_ = 0;
    int            bit_pos_ = 0;
};

inline int32_t clamp_i32(int64_t v) {
    constexpr int64_t kMax = 2147483647LL;
    constexpr int64_t kMin = -2147483647LL;
    if (v > kMax) return static_cast<int32_t>(kMax);
    if (v < kMin) return static_cast<int32_t>(kMin);
    return static_cast<int32_t>(v);
}

inline uint8_t compute_scale_factor(int64_t max_abs_q15) {
    uint8_t sf = 0;
    // scalefactor = 2^(sf + 1), in Q15 = 1LL << (sf + 16)
    while (sf < 15u && max_abs_q15 >= (1LL << (sf + 16))) {
        ++sf;
    }
    return sf;
}

// CRC-8 with generator polynomial 0x1D, initial value 0x0F (A2DP v1.3 Section 12.6.1)
class SbcCrc8 {
public:
    void feed_bits(uint32_t val, int nbits) {
        for (int i = nbits - 1; i >= 0; --i) {
            const uint8_t bit = static_cast<uint8_t>((val >> i) & 1u);
            const bool xor_poly = (((crc_ & 0x80u) != 0u) ^ (bit != 0u));
            crc_ = static_cast<uint8_t>((crc_ << 1) ^ (xor_poly ? 0x1Du : 0x00u));
        }
    }
    uint8_t value() const { return crc_; }

private:
    uint8_t crc_ = 0x0Fu;
};

// MSB-first bitstream writer
class BitWriter {
public:
    BitWriter(uint8_t* buf, size_t cap) : buf_(buf), cap_(cap) {}

    void write(uint32_t val, int nbits) {
        for (int i = nbits - 1; i >= 0; --i) {
            cur_ = static_cast<uint8_t>((cur_ << 1) | ((val >> i) & 1u));
            ++bit_pos_;
            if (bit_pos_ == 8) {
                if (byte_pos_ < cap_) buf_[byte_pos_] = cur_;
                ++byte_pos_;
                cur_ = 0;
                bit_pos_ = 0;
            }
        }
    }

    void flush_zero_pad() {
        if (bit_pos_ > 0) {
            cur_ = static_cast<uint8_t>(cur_ << (8 - bit_pos_));
            if (byte_pos_ < cap_) buf_[byte_pos_] = cur_;
            ++byte_pos_;
            cur_ = 0;
            bit_pos_ = 0;
        }
    }

    size_t bytes_written() const { return byte_pos_; }

private:
    uint8_t* buf_ = nullptr;
    size_t   cap_ = 0;
    size_t   byte_pos_ = 0;
    uint8_t  cur_ = 0;
    int      bit_pos_ = 0;
};

void compute_bitneed(const SbcConfig& cfg, uint8_t freq_idx,
                     const uint8_t scale_factor[2][8], int nch,
                     int bitneed[2][8]) {
    const int nsb = cfg.subbands;
    for (int ch = 0; ch < nch; ++ch) {
        for (int sb = 0; sb < nsb; ++sb) {
            if (cfg.alloc == SbcAlloc::kSnr) {
                bitneed[ch][sb] = static_cast<int>(scale_factor[ch][sb]);
            } else {
                if (scale_factor[ch][sb] == 0) {
                    bitneed[ch][sb] = -5;
                } else {
                    const int off = (nsb == 4) ? kOffset4[freq_idx][sb]
                                               : kOffset8[freq_idx][sb];
                    const int loudness = static_cast<int>(scale_factor[ch][sb]) - off;
                    bitneed[ch][sb] = (loudness > 0) ? (loudness / 2) : loudness;
                }
            }
        }
    }
}

void allocate_bits_single_channel(const int bitneed[8], int nsb, int bitpool, uint8_t bits[8]) {
    int max_bn = bitneed[0];
    for (int sb = 1; sb < nsb; ++sb) {
        if (bitneed[sb] > max_bn) max_bn = bitneed[sb];
    }

    int bitcount = 0;
    int slicecount = 0;
    int bitslice = max_bn + 1;
    do {
        --bitslice;
        bitcount += slicecount;
        slicecount = 0;
        for (int sb = 0; sb < nsb; ++sb) {
            if (bitneed[sb] > bitslice + 1 && bitneed[sb] < bitslice + 16) {
                ++slicecount;
            } else if (bitneed[sb] == bitslice + 1) {
                slicecount += 2;
            }
        }
    } while (bitcount + slicecount < bitpool);

    if (bitcount + slicecount == bitpool) {
        bitcount += slicecount;
        --bitslice;
    }

    for (int sb = 0; sb < nsb; ++sb) {
        if (bitneed[sb] < bitslice + 2) {
            bits[sb] = 0;
        } else {
            int b = bitneed[sb] - bitslice;
            if (b > 16) b = 16;
            bits[sb] = static_cast<uint8_t>(b);
        }
    }

    for (int sb = 0; sb < nsb && bitcount < bitpool; ++sb) {
        if (bits[sb] >= 2 && bits[sb] < 16) {
            ++bits[sb];
            ++bitcount;
        } else if (bitneed[sb] == bitslice + 1 && bitpool > bitcount + 1) {
            bits[sb] = 2;
            bitcount += 2;
        }
    }

    for (int sb = 0; sb < nsb && bitcount < bitpool; ++sb) {
        if (bits[sb] < 16) {
            ++bits[sb];
            ++bitcount;
        }
    }
}

void allocate_bits_stereo(const int bitneed[2][8], int nsb, int bitpool, uint8_t bits[2][8]) {
    int max_bn = bitneed[0][0];
    for (int ch = 0; ch < 2; ++ch) {
        for (int sb = 0; sb < nsb; ++sb) {
            if (bitneed[ch][sb] > max_bn) max_bn = bitneed[ch][sb];
        }
    }

    int bitcount = 0;
    int slicecount = 0;
    int bitslice = max_bn + 1;
    do {
        --bitslice;
        bitcount += slicecount;
        slicecount = 0;
        for (int ch = 0; ch < 2; ++ch) {
            for (int sb = 0; sb < nsb; ++sb) {
                if (bitneed[ch][sb] > bitslice + 1 && bitneed[ch][sb] < bitslice + 16) {
                    ++slicecount;
                } else if (bitneed[ch][sb] == bitslice + 1) {
                    slicecount += 2;
                }
            }
        }
    } while (bitcount + slicecount < bitpool);

    if (bitcount + slicecount == bitpool) {
        bitcount += slicecount;
        --bitslice;
    }

    for (int ch = 0; ch < 2; ++ch) {
        for (int sb = 0; sb < nsb; ++sb) {
            if (bitneed[ch][sb] < bitslice + 2) {
                bits[ch][sb] = 0;
            } else {
                int b = bitneed[ch][sb] - bitslice;
                if (b > 16) b = 16;
                bits[ch][sb] = static_cast<uint8_t>(b);
            }
        }
    }

    // Spec 12.6.3.2: distribute remaining bits in sb-outer, ch-inner order
    for (int sb = 0; sb < nsb && bitcount < bitpool; ++sb) {
        for (int ch = 0; ch < 2 && bitcount < bitpool; ++ch) {
            if (bits[ch][sb] >= 2 && bits[ch][sb] < 16) {
                ++bits[ch][sb];
                ++bitcount;
            } else if (bitneed[ch][sb] == bitslice + 1 && bitpool > bitcount + 1) {
                bits[ch][sb] = 2;
                bitcount += 2;
            }
        }
    }

    for (int sb = 0; sb < nsb && bitcount < bitpool; ++sb) {
        for (int ch = 0; ch < 2 && bitcount < bitpool; ++ch) {
            if (bits[ch][sb] < 16) {
                ++bits[ch][sb];
                ++bitcount;
            }
        }
    }
}

} // namespace

bool sbc_config_valid(const SbcConfig& cfg) {
    if (cfg.msbc) {
        return cfg.freq == 16000u && cfg.blocks == 15u && cfg.subbands == 8u &&
               cfg.mode == SbcMode::kMono && cfg.alloc == SbcAlloc::kLoudness &&
               cfg.bitpool == 26u;
    }
    if (freq_to_index(cfg.freq) < 0) return false;
    if (blocks_to_index(cfg.blocks) < 0) return false;
    if (cfg.subbands != 4u && cfg.subbands != 8u) return false;
    if (cfg.bitpool < 2u || cfg.bitpool > 250u) return false;

    // A2DP v1.3 Table 12.23 max bitpool constraints
    const uint32_t max_bp = (cfg.mode == SbcMode::kMono || cfg.mode == SbcMode::kDualChannel)
                                ? (16u * cfg.subbands)
                                : (32u * cfg.subbands);
    if (cfg.bitpool > max_bp) return false;
    return true;
}

size_t sbc_frame_length(const SbcConfig& cfg) {
    if (!sbc_config_valid(cfg)) return 0;

    const size_t nch = sbc_channels(cfg);
    const size_t nsb = cfg.subbands;
    const size_t nblk = cfg.blocks;
    const size_t bp = cfg.bitpool;
    const size_t join = (cfg.mode == SbcMode::kJointStereo) ? 1u : 0u;

    const size_t sf_bytes = (4u * nsb * nch) / 8u;
    size_t audio_bits = 0;
    if (cfg.mode == SbcMode::kMono || cfg.mode == SbcMode::kDualChannel) {
        audio_bits = nblk * nch * bp;
    } else {
        audio_bits = join * nsb + nblk * bp;
    }
    return 4u + sf_bytes + ((audio_bits + 7u) / 8u);
}

bool SbcEncoder::init(const SbcConfig& cfg) {
    if (!sbc_config_valid(cfg)) {
        initialized_ = false;
        frame_len_ = 0;
        return false;
    }
    cfg_ = cfg;
    freq_idx_ = static_cast<uint8_t>(freq_to_index(cfg.freq));
    blocks_idx_ = cfg.msbc ? 0u : static_cast<uint8_t>(blocks_to_index(cfg.blocks));
    frame_len_ = sbc_frame_length(cfg);
    initialized_ = true;
    reset();
    return true;
}

void SbcEncoder::reset() {
    for (int ch = 0; ch < 2; ++ch) {
        for (int i = 0; i < 80; ++i) {
            x_[ch][i] = 0;
        }
    }
}

void SbcEncoder::analyze_4(int ch, const int16_t* pcm, int stride, int32_t out_sb[16][8]) {
    constexpr int M = 4;
    constexpr int L = 40;
    int16_t* x = x_[ch];
    const int nblk = cfg_.blocks;

    for (int blk = 0; blk < nblk; ++blk) {
        for (int i = L - 1; i >= M; --i) {
            x[i] = x[i - M];
        }
        for (int i = 0; i < M; ++i) {
            x[M - 1 - i] = pcm[(blk * M + i) * stride];
        }

        int64_t y[8];
        for (int i = 0; i < 8; ++i) {
            int64_t acc = 0;
            for (int j = 0; j < 5; ++j) {
                const int idx = i + j * 8;
                acc += static_cast<int64_t>(kProto4Q20[idx]) * static_cast<int64_t>(x[idx]);
            }
            y[i] = acc; // Q20
        }

        for (int k = 0; k < M; ++k) {
            int64_t sum = 0;
            for (int i = 0; i < 8; ++i) {
                sum += y[i] * static_cast<int64_t>(kCos4Q15[k][i]);
            }
            // Q20 * Q15 = Q35 -> shift right 20 -> Q15
            out_sb[blk][k] = clamp_i32(sum >> 20);
        }
    }
}

void SbcEncoder::analyze_8(int ch, const int16_t* pcm, int stride, int32_t out_sb[16][8]) {
    constexpr int M = 8;
    constexpr int L = 80;
    int16_t* x = x_[ch];
    const int nblk = cfg_.blocks;

    for (int blk = 0; blk < nblk; ++blk) {
        for (int i = L - 1; i >= M; --i) {
            x[i] = x[i - M];
        }
        for (int i = 0; i < M; ++i) {
            x[M - 1 - i] = pcm[(blk * M + i) * stride];
        }

        int64_t y[16];
        for (int i = 0; i < 16; ++i) {
            int64_t acc = 0;
            for (int j = 0; j < 5; ++j) {
                const int idx = i + j * 16;
                acc += static_cast<int64_t>(kProto8Q20[idx]) * static_cast<int64_t>(x[idx]);
            }
            y[i] = acc; // Q20
        }

        for (int k = 0; k < M; ++k) {
            int64_t sum = 0;
            for (int i = 0; i < 16; ++i) {
                sum += y[i] * static_cast<int64_t>(kCos8Q15[k][i]);
            }
            // Q20 * Q15 = Q35 -> shift right 20 -> Q15
            out_sb[blk][k] = clamp_i32(sum >> 20);
        }
    }
}

size_t SbcEncoder::encode_frame(const int16_t* pcm_interleaved, uint8_t* out, size_t out_cap) {
    if (!initialized_ || !pcm_interleaved || !out || out_cap < frame_len_) return 0;

    const int nch  = sbc_channels(cfg_);
    const int nblk = cfg_.blocks;
    const int nsb  = cfg_.subbands;

    // 1. Polyphase analysis filterbank (produces Q15 subband samples)
    int32_t sb_sample[2][16][8]{};
    for (int ch = 0; ch < nch; ++ch) {
        if (nsb == 4) {
            analyze_4(ch, pcm_interleaved + ch, nch, sb_sample[ch]);
        } else {
            analyze_8(ch, pcm_interleaved + ch, nch, sb_sample[ch]);
        }
    }

    // 2. Scale factors
    uint8_t scale_factor[2][8]{};
    for (int ch = 0; ch < nch; ++ch) {
        for (int sb = 0; sb < nsb; ++sb) {
            int64_t max_abs = 0;
            for (int blk = 0; blk < nblk; ++blk) {
                int64_t v = sb_sample[ch][blk][sb];
                if (v < 0) v = -v;
                if (v > max_abs) max_abs = v;
            }
            scale_factor[ch][sb] = compute_scale_factor(max_abs);
        }
    }

    // 3. Joint Stereo correlation (A2DP v1.3 Section 12.6.5)
    uint8_t join[8]{};
    if (cfg_.mode == SbcMode::kJointStereo) {
        // Note: join[nsb - 1] is always 0 per spec
        for (int sb = 0; sb < nsb - 1; ++sb) {
            int32_t sum_s[16];
            int32_t diff_s[16];
            int64_t max_sum = 0;
            int64_t max_diff = 0;

            for (int blk = 0; blk < nblk; ++blk) {
                const int64_t l = sb_sample[0][blk][sb];
                const int64_t r = sb_sample[1][blk][sb];
                const int64_t s = (l + r) >> 1;
                const int64_t d = (l - r) >> 1;
                sum_s[blk] = clamp_i32(s);
                diff_s[blk] = clamp_i32(d);
                const int64_t as = (s < 0) ? -s : s;
                const int64_t ad = (d < 0) ? -d : d;
                if (as > max_sum) max_sum = as;
                if (ad > max_diff) max_diff = ad;
            }

            const uint8_t sf_sum = compute_scale_factor(max_sum);
            const uint8_t sf_diff = compute_scale_factor(max_diff);

            if (static_cast<int>(scale_factor[0][sb]) + static_cast<int>(scale_factor[1][sb]) >
                static_cast<int>(sf_sum) + static_cast<int>(sf_diff)) {
                join[sb] = 1u;
                scale_factor[0][sb] = sf_sum;
                scale_factor[1][sb] = sf_diff;
                for (int blk = 0; blk < nblk; ++blk) {
                    sb_sample[0][blk][sb] = sum_s[blk];
                    sb_sample[1][blk][sb] = diff_s[blk];
                }
            }
        }
    }

    // 4. Bit allocation (A2DP v1.3 Section 12.6.3)
    int bitneed[2][8]{};
    compute_bitneed(cfg_, freq_idx_, scale_factor, nch, bitneed);

    uint8_t bits[2][8]{};
    if (cfg_.mode == SbcMode::kMono || cfg_.mode == SbcMode::kDualChannel) {
        for (int ch = 0; ch < nch; ++ch) {
            allocate_bits_single_channel(bitneed[ch], nsb, cfg_.bitpool, bits[ch]);
        }
    } else {
        allocate_bits_stereo(bitneed, nsb, cfg_.bitpool, bits);
    }

    // 5. Frame Header + CRC-8 (A2DP v1.3 Section 12.6.1 / HFP 1.7 mSBC)
    const uint8_t hdr1 = cfg_.msbc ? 0x00u : static_cast<uint8_t>(
        (freq_idx_ << 6) |
        (blocks_idx_ << 4) |
        (static_cast<uint8_t>(cfg_.mode) << 2) |
        (static_cast<uint8_t>(cfg_.alloc) << 1) |
        ((nsb == 8) ? 1u : 0u));
    const uint8_t hdr2 = cfg_.msbc ? 0x00u : cfg_.bitpool;

    SbcCrc8 crc;
    crc.feed_bits(hdr1, 8);
    crc.feed_bits(hdr2, 8);
    if (cfg_.mode == SbcMode::kJointStereo) {
        for (int sb = 0; sb < nsb; ++sb) {
            crc.feed_bits(join[sb], 1);
        }
    }
    for (int ch = 0; ch < nch; ++ch) {
        for (int sb = 0; sb < nsb; ++sb) {
            crc.feed_bits(scale_factor[ch][sb], 4);
        }
    }

    out[0] = cfg_.msbc ? kMsbcSyncword : kSbcSyncword;
    out[1] = hdr1;
    out[2] = hdr2;
    out[3] = crc.value();

    // 6. Pack Join bits, Scale Factors, and Quantized Audio Samples
    BitWriter bw(out + 4, out_cap - 4);

    if (cfg_.mode == SbcMode::kJointStereo) {
        for (int sb = 0; sb < nsb; ++sb) {
            bw.write(join[sb], 1);
        }
    }

    for (int ch = 0; ch < nch; ++ch) {
        for (int sb = 0; sb < nsb; ++sb) {
            bw.write(scale_factor[ch][sb], 4);
        }
    }

    for (int blk = 0; blk < nblk; ++blk) {
        for (int ch = 0; ch < nch; ++ch) {
            for (int sb = 0; sb < nsb; ++sb) {
                const uint8_t b = bits[ch][sb];
                if (b == 0u) continue;

                const uint8_t sf = scale_factor[ch][sb];
                const int64_t levels = (1LL << b) - 1LL;
                const int64_t sf_q15 = 1LL << (sf + 16); // 2^(sf+1) in Q15
                const int64_t sample = static_cast<int64_t>(sb_sample[ch][blk][sb]);

                // audio_sample = floor(((sample / 2^(sf+1)) + 1.0) * levels / 2.0)
                int64_t q = ((sample + sf_q15) * levels) >> (sf + 17);
                if (q < 0) q = 0;
                if (q >= levels) q = levels - 1;

                bw.write(static_cast<uint32_t>(q), b);
            }
        }
    }

    bw.flush_zero_pad();
    return 4u + bw.bytes_written();
}

// --- SbcDecoder ---

void SbcDecoder::reset() {
    last_frame_len_ = 0;
    for (int ch = 0; ch < 2; ++ch) {
        for (int i = 0; i < 160; ++i) {
            v_[ch][i] = 0;
        }
    }
}

size_t SbcDecoder::parse_header(const uint8_t* frame, size_t len, SbcConfig& out_cfg) {
    if (!frame || len < 4u) return 0u;
    if (frame[0] == kMsbcSyncword) {
        out_cfg = msbc_config();
        return kMsbcFrameLen;
    }
    if (frame[0] != kSbcSyncword) return 0u;

    const uint8_t hdr1 = frame[1];
    SbcConfig cfg{};
    cfg.freq     = index_to_freq(static_cast<uint8_t>((hdr1 >> 6) & 0x03u));
    cfg.blocks   = index_to_blocks(static_cast<uint8_t>((hdr1 >> 4) & 0x03u));
    cfg.mode     = static_cast<SbcMode>((hdr1 >> 2) & 0x03u);
    cfg.alloc    = ((hdr1 >> 1) & 0x01u) ? SbcAlloc::kSnr : SbcAlloc::kLoudness;
    cfg.subbands = (hdr1 & 0x01u) ? 8u : 4u;
    cfg.bitpool  = frame[2];
    cfg.msbc     = false;

    const size_t flen = sbc_frame_length(cfg);
    if (flen == 0u) return 0u;
    out_cfg = cfg;
    return flen;
}

void SbcDecoder::synthesize_4(int ch, const int32_t sb[16][8], int nblk, int16_t* pcm, int stride) {
    constexpr int M = 4;
    int32_t* v = v_[ch];

    for (int blk = 0; blk < nblk; ++blk) {
        // Shift delay line by 2*M = 8
        for (int i = 79; i >= 8; --i) v[i] = v[i - 8];

        // Matrixing: V[i] = sum_k N[i][k] * S[blk][k]
        // N[i][k] = (i < M) ? kCos4Q15[k][i + M] : -kCos4Q15[k][i - M]
        for (int i = 0; i < 8; ++i) {
            int64_t sum = 0;
            for (int k = 0; k < M; ++k) {
                const int32_t c = (i < M) ? kCos4Q15[k][i + M] : -kCos4Q15[k][i - M];
                sum += static_cast<int64_t>(c) * static_cast<int64_t>(sb[blk][k]);
            }
            v[i] = clamp_i32(sum >> 15); // Q15
        }

        // Build vector U[40] and window with D[i] = -M * C[i]
        int64_t w[40];
        for (int i = 0; i < 5; ++i) {
            for (int j = 0; j < M; ++j) {
                const int u0_idx = i * 8 + j;
                const int u1_idx = i * 8 + M + j;
                const int32_t u0 = v[i * 16 + j];
                const int32_t u1 = v[i * 16 + 12 + j];
                w[u0_idx] = static_cast<int64_t>(u0) * static_cast<int64_t>(-M * kProto4Q20[u0_idx]);
                w[u1_idx] = static_cast<int64_t>(u1) * static_cast<int64_t>(-M * kProto4Q20[u1_idx]);
            }
        }

        // Sum every M taps -> M PCM samples
        for (int j = 0; j < M; ++j) {
            int64_t acc = 0;
            for (int i = 0; i < 10; ++i) {
                acc += w[i * M + j];
            }
            // Q15 * Q20 = Q35 -> >> 35 (with rounding) yields int16_t PCM
            pcm[(blk * M + j) * stride] = clamp_i16((acc + (1LL << 34)) >> 35);
        }
    }
}

void SbcDecoder::synthesize_8(int ch, const int32_t sb[16][8], int nblk, int16_t* pcm, int stride) {
    constexpr int M = 8;
    int32_t* v = v_[ch];

    for (int blk = 0; blk < nblk; ++blk) {
        // Shift delay line by 2*M = 16
        for (int i = 159; i >= 16; --i) v[i] = v[i - 16];

        // Matrixing: V[i] = sum_k N[i][k] * S[blk][k]
        for (int i = 0; i < 16; ++i) {
            int64_t sum = 0;
            for (int k = 0; k < M; ++k) {
                const int32_t c = (i < M) ? kCos8Q15[k][i + M] : -kCos8Q15[k][i - M];
                sum += static_cast<int64_t>(c) * static_cast<int64_t>(sb[blk][k]);
            }
            v[i] = clamp_i32(sum >> 15); // Q15
        }

        // Build vector U[80] and window with D[i] = -M * C[i]
        int64_t w[80];
        for (int i = 0; i < 5; ++i) {
            for (int j = 0; j < M; ++j) {
                const int u0_idx = i * 16 + j;
                const int u1_idx = i * 16 + M + j;
                const int32_t u0 = v[i * 32 + j];
                const int32_t u1 = v[i * 32 + 24 + j];
                w[u0_idx] = static_cast<int64_t>(u0) * static_cast<int64_t>(-M * kProto8Q20[u0_idx]);
                w[u1_idx] = static_cast<int64_t>(u1) * static_cast<int64_t>(-M * kProto8Q20[u1_idx]);
            }
        }

        // Sum every M taps -> M PCM samples
        for (int j = 0; j < M; ++j) {
            int64_t acc = 0;
            for (int i = 0; i < 10; ++i) {
                acc += w[i * M + j];
            }
            pcm[(blk * M + j) * stride] = clamp_i16((acc + (1LL << 34)) >> 35);
        }
    }
}

size_t SbcDecoder::decode_frame(const uint8_t* frame, size_t frame_len,
                                int16_t* out_pcm, size_t out_sample_cap,
                                size_t* bytes_consumed) {
    if (bytes_consumed) *bytes_consumed = 0u;
    SbcConfig cfg{};
    const size_t expected = parse_header(frame, frame_len, cfg);
    if (expected == 0u || frame_len < expected || !out_pcm) return 0u;

    const int nch  = sbc_channels(cfg);
    const int nblk = cfg.blocks;
    const int nsb  = cfg.subbands;
    const size_t pcm_frames = static_cast<size_t>(nblk) * static_cast<size_t>(nsb);
    if (out_sample_cap < pcm_frames * static_cast<size_t>(nch)) return 0u;

    BitReader br(frame + 4, expected - 4u);
    uint8_t join[8]{};
    uint8_t scale_factor[2][8]{};

    SbcCrc8 crc;
    crc.feed_bits(frame[1], 8);
    crc.feed_bits(frame[2], 8);

    if (cfg.mode == SbcMode::kJointStereo) {
        for (int sb = 0; sb < nsb; ++sb) {
            uint32_t j = 0;
            if (!br.read(1, j)) return 0u;
            join[sb] = static_cast<uint8_t>(j);
            crc.feed_bits(join[sb], 1);
        }
    }

    for (int ch = 0; ch < nch; ++ch) {
        for (int sb = 0; sb < nsb; ++sb) {
            uint32_t sf = 0;
            if (!br.read(4, sf)) return 0u;
            scale_factor[ch][sb] = static_cast<uint8_t>(sf);
            crc.feed_bits(scale_factor[ch][sb], 4);
        }
    }

    if (crc.value() != frame[3]) return 0u;

    // Bit allocation
    const int fidx = freq_to_index(cfg.freq);
    if (fidx < 0) return 0u;
    int bitneed[2][8]{};
    compute_bitneed(cfg, static_cast<uint8_t>(fidx), scale_factor, nch, bitneed);

    uint8_t bits[2][8]{};
    if (cfg.mode == SbcMode::kMono || cfg.mode == SbcMode::kDualChannel) {
        for (int ch = 0; ch < nch; ++ch) {
            allocate_bits_single_channel(bitneed[ch], nsb, cfg.bitpool, bits[ch]);
        }
    } else {
        allocate_bits_stereo(bitneed, nsb, cfg.bitpool, bits);
    }

    // Read & dequantize subband samples (Q15)
    int32_t sb_sample[2][16][8]{};
    for (int blk = 0; blk < nblk; ++blk) {
        for (int ch = 0; ch < nch; ++ch) {
            for (int sb = 0; sb < nsb; ++sb) {
                const uint8_t b = bits[ch][sb];
                if (b == 0u) {
                    sb_sample[ch][blk][sb] = 0;
                    continue;
                }
                uint32_t raw = 0;
                if (!br.read(b, raw)) return 0u;

                const uint8_t sf = scale_factor[ch][sb];
                const int64_t levels = (1LL << b) - 1LL;
                const int64_t sf_q15 = 1LL << (sf + 16); // 2^(sf+1) in Q15
                // s = ((raw * 2 + 1) * 2^(sf+1)) / levels - 2^(sf+1)
                const int64_t deq = (((static_cast<int64_t>(raw) * 2LL + 1LL) * sf_q15) / levels) - sf_q15;
                sb_sample[ch][blk][sb] = clamp_i32(deq);
            }
        }
    }

    // Undo Joint Stereo
    if (cfg.mode == SbcMode::kJointStereo) {
        for (int sb = 0; sb < nsb - 1; ++sb) {
            if (join[sb] != 0u) {
                for (int blk = 0; blk < nblk; ++blk) {
                    const int64_t s = sb_sample[0][blk][sb];
                    const int64_t d = sb_sample[1][blk][sb];
                    sb_sample[0][blk][sb] = clamp_i32(s + d);
                    sb_sample[1][blk][sb] = clamp_i32(s - d);
                }
            }
        }
    }

    // Polyphase synthesis filterbank
    for (int ch = 0; ch < nch; ++ch) {
        if (nsb == 4) {
            synthesize_4(ch, sb_sample[ch], nblk, out_pcm + ch, nch);
        } else {
            synthesize_8(ch, sb_sample[ch], nblk, out_pcm + ch, nch);
        }
    }

    cfg_ = cfg;
    last_frame_len_ = expected;
    if (bytes_consumed) *bytes_consumed = expected;
    return pcm_frames;
}

} // namespace bt
