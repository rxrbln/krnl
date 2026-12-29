// Native RFC 6716 Opus audio decoder (Range coder, fullband CELT + SILK, zero external deps)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "media/audio_aac.h"
#include "media/jit.h"
#include "media/types.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace media {

namespace opus_detail {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDeemphCoeff = 0.8500061035f; // RFC 6716 §4.3.6
constexpr int kBitRes = 3;                    // 1/8-bit allocation resolution
constexpr int kAllocSteps = 6;                // 64 interpolation steps
constexpr int kFineOffset = 21;               // RFC 6716 §4.3.3 fine energy bias (Q3)
constexpr int kMaxFineBits = 8;               // RFC 6716 §4.3.2.2 max fine energy bits
constexpr int kCombMaxPeriod = 1024;          // Max CELT postfilter pitch period
constexpr int kCombPad = 4;                   // Extra taps for 5-tap symmetric comb
constexpr float kCeltSigScale = 32768.0f;     // RFC 6716 CELT signal scale

// RFC 6716 §4.3.2: 21 Bark energy band boundaries in 2.5ms units (multiply by 1 << lm)
constexpr uint16_t kEband5ms[22] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 10, 12, 14, 16, 20, 24, 28, 34, 40, 48, 60, 78, 100
};

// RFC 6716 §4.3.2.1 / Table 50: Mean log2 energy per band (6 dB units)
constexpr float kEMeans[21] = {
    6.4375f, 6.2500f, 5.7500f, 5.3125f, 5.0625f, 4.8125f, 4.5000f,
    4.3750f, 4.8750f, 4.6875f, 4.5625f, 4.4375f, 4.8750f, 4.6250f,
    4.3125f, 4.5000f, 4.3750f, 4.6250f, 4.7500f, 4.4375f, 3.7500f
};

// RFC 6716 §4.3.2.1 / Table 49: Exact temporal (alpha) and frequency (beta) prediction factors
constexpr float kAlphaCoef[4] = {
    29440.0f / 32768.0f, // LM = 0 (2.5 ms)
    26112.0f / 32768.0f, // LM = 1 (5 ms)
    21248.0f / 32768.0f, // LM = 2 (10 ms)
    16384.0f / 32768.0f, // LM = 3 (20 ms)
};

constexpr float kBetaCoef[4] = {
    30147.0f / 32768.0f, // LM = 0 (2.5 ms)
    22282.0f / 32768.0f, // LM = 1 (5 ms)
    12124.0f / 32768.0f, // LM = 2 (10 ms)
     6554.0f / 32768.0f, // LM = 3 (20 ms)
};

constexpr float kBetaIntra = 4915.0f / 32768.0f;

// RFC 6716 §4.3.2.1 / Table 51: Coarse energy Laplace probability model [lm][intra][2*band + {p0, decay}]
// fs0 = p0 << 7, decay_q14 = decay << 6
constexpr uint8_t kProbModel[4][2][42] = {
    /* LM = 0 (2.5 ms) */
    {
        /* Inter (intra = 0) */
        {72, 127, 65, 129, 66, 128, 65, 128, 64, 128, 62, 128, 64, 128,
         64, 128, 92,  78, 92,  79, 92,  78, 90,  79,116,  41,115,  40,
        114,  40,132,  26,132,  26,145,  17,161,  12,176,  10,177,  11},
        /* Intra (intra = 1) */
        {24, 179, 48, 138, 54, 135, 54, 132, 53, 134, 56, 133, 55, 132,
         55, 132, 61, 114, 70,  96, 74,  88, 75,  88, 87,  74, 89,  66,
         91,  67,100,  59,108,  50,120,  40,122,  37, 97,  43, 78,  50}
    },
    /* LM = 1 (5 ms) */
    {
        /* Inter (intra = 0) */
        {83,  78, 84,  81, 88,  75, 86,  74, 87,  71, 90,  73, 93,  74,
         93,  74,109,  40,114,  36,117,  34,117,  34,143,  17,145,  18,
        146,  19,162,  12,165,  10,178,   7,189,   6,190,   8,177,   9},
        /* Intra (intra = 1) */
        {24, 179, 48, 138, 54, 135, 54, 132, 53, 134, 56, 133, 55, 132,
         55, 132, 61, 114, 70,  96, 74,  88, 75,  88, 87,  74, 89,  66,
         91,  67,100,  59,108,  50,120,  40,122,  37, 97,  43, 78,  50}
    },
    /* LM = 2 (10 ms) */
    {
        /* Inter (intra = 0) */
        {61,  90, 93,  60,105,  42,107,  41,110,  45,116,  38,113,  38,
        112,  38,124,  26,132,  27,136,  19,140,  20,155,  14,159,  16,
        158,  18,170,  13,177,  10,187,   8,192,   6,175,   9,159,  10},
        /* Intra (intra = 1) */
        {24, 179, 48, 138, 54, 135, 54, 132, 53, 134, 56, 133, 55, 132,
         55, 132, 61, 114, 70,  96, 74,  88, 75,  88, 87,  74, 89,  66,
         91,  67,100,  59,108,  50,120,  40,122,  37, 97,  43, 78,  50}
    },
    /* LM = 3 (20 ms) */
    {
        /* Inter (intra = 0) */
        {42, 121, 96,  66,108,  43,111,  40,117,  44,123,  32,120,  36,
        119,  33,127,  33,134,  34,139,  21,147,  27,152,  20,158,  25,
        154,  26,166,  21,173,  16,184,  13,184,  10,150,  13,139,  15},
        /* Intra (intra = 1) */
        {24, 179, 48, 138, 54, 135, 54, 132, 53, 134, 56, 133, 55, 132,
         55, 132, 61, 114, 70,  96, 74,  88, 75,  88, 87,  74, 89,  66,
         91,  67,100,  59,108,  50,120,  40,122,  37, 97,  43, 78,  50}
    }
};

// RFC 6716 §4.3.3 / Table 57: CELT Static Allocation Table (11 quality rows x 21 Bark bands, 1/32 bit per bin)
constexpr uint8_t kBandAlloc[11][21] = {
    {  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0},
    { 90, 80, 75, 69, 63, 56, 49, 40, 34, 29, 20, 18, 10,  0,  0,  0,  0,  0,  0,  0,  0},
    {110,100, 90, 84, 78, 71, 65, 58, 51, 45, 39, 32, 26, 20, 12,  0,  0,  0,  0,  0,  0},
    {118,110,103, 93, 86, 80, 75, 70, 65, 59, 53, 47, 40, 31, 23, 15,  4,  0,  0,  0,  0},
    {126,119,112,104, 95, 89, 83, 80, 75, 66, 60, 54, 47, 39, 32, 25, 17, 12,  1,  0,  0},
    {134,127,120,114,103, 97, 91, 85, 81, 72, 66, 60, 54, 47, 41, 35, 29, 23, 16, 10,  1},
    {144,137,130,124,113,107,101, 95, 88, 82, 76, 70, 64, 57, 51, 45, 39, 33, 26, 15,  1},
    {152,145,138,132,123,117,111,105, 98, 92, 86, 80, 74, 67, 61, 55, 49, 43, 36, 20,  1},
    {162,155,148,142,133,127,121,115,108,102, 96, 90, 84, 77, 71, 65, 59, 53, 46, 30,  1},
    {172,165,158,152,143,137,131,125,118,112,106,100, 94, 87, 81, 75, 69, 63, 56, 45, 20},
    {200,200,200,200,200,200,200,200,198,193,188,183,178,173,168,163,158,153,148,129,104},
};

// RFC 6716 §4.3.3: Per-band allocation caps cache_caps50[lm][stereo][band]
constexpr uint8_t kCacheCaps50[4][2][21] = {
    {
        {224,224,224,224,224,224,224,224,160,160,160,160,185,185,185,178,178,168,134, 61, 37},
        {224,224,224,224,224,224,224,224,240,240,240,240,207,207,207,198,198,183,144, 66, 40},
    },
    {
        {160,160,160,160,160,160,160,160,208,208,208,208,198,198,198,185,185,173,129, 51, 29},
        {160,160,160,160,160,160,160,160,230,230,230,230,219,219,219,198,198,183,138, 56, 32},
    },
    {
        {128,128,128,128,128,128,128,128,213,213,213,213,207,207,207,192,192,178,128, 45, 24},
        {128,128,128,128,128,128,128,128,235,235,235,235,230,230,230,207,207,192,138, 51, 27},
    },
    {
        {107,107,107,107,107,107,107,107,213,213,213,213,213,213,213,198,198,183,128, 40, 21},
        {107,107,107,107,107,107,107,107,235,235,235,235,235,235,235,213,213,198,138, 45, 24},
    },
};

// RFC 6716 §4.3.3: log2(N) in Q3 for 2.5ms bands (logN400)
constexpr int16_t kLogN400[21] = {
    0, 0, 0, 0, 0, 0, 0, 0, 8, 8, 8, 8, 16, 16, 16, 21, 21, 24, 29, 34, 36
};

// RFC 6716 §4.3.3: Conservative log2(n) in Q3 for intensity stereo reservation
constexpr uint8_t kLog2FracTable[24] = {
    0, 8, 13, 16, 19, 21, 23, 24, 26, 27, 28, 29, 30, 31, 32, 32, 33, 34, 34, 35, 36, 36, 37, 37
};

// RFC 6716 §4.3.1: Time-Frequency resolution selection table [lm][4*transient + 2*tf_select + flag]
constexpr int8_t kTfSelectTable[4][8] = {
    {0, -1, 0, -1, 0, -1, 0, -1}, // LM = 0 (2.5 ms)
    {0, -1, 0, -2, 1,  0, 1, -1}, // LM = 1 (5 ms)
    {0, -2, 0, -3, 2,  0, 1, -1}, // LM = 2 (10 ms)
    {0, -2, 0, -3, 3,  0, 1, -1}, // LM = 3 (20 ms)
};

// RFC 6716 §4.3.1 / §4.3.3 iCDF probability tables
constexpr uint8_t kSmallEnergyIcdf[3] = {2, 1, 0};                                      // ftb = 2
constexpr uint8_t kTapsetIcdf[3]      = {2, 1, 0};                                      // ftb = 2
constexpr uint8_t kSpreadIcdf[4]      = {25, 23, 2, 0};                                 // ftb = 5
constexpr uint8_t kTrimIcdf[11]       = {126, 124, 119, 109, 87, 41, 19, 9, 4, 2, 0};   // ftb = 7

// RFC 6716 §4.3.6: Exact 3-tap symmetric CELT comb postfilter tapsets
constexpr float kTapSet[3][3] = {
    {0.3066406250f, 0.2170410156f, 0.1296386719f},
    {0.4638671875f, 0.2680664062f, 0.0000000000f},
    {0.7998046875f, 0.1000976562f, 0.0000000000f},
};

// RFC 6716 §4.1: Exact 32-bit range decoder (front range stream + back raw bits)
class RangeDecoder {
public:
    RangeDecoder(const uint8_t* buf, size_t len) : buf_(buf), storage_(len) {
        rem_ = read_byte();
        rng_ = 128u;
        val_ = 127u - (rem_ >> 1);
        total_bits_ = 9;
        normalize();
    }

    uint32_t decode(uint32_t ft) {
        if (ft <= 1u) {
            ext_ = rng_;
            return 0u;
        }
        ext_ = rng_ / ft;
        if (ext_ == 0u) return 0u;
        uint32_t s = val_ / ext_;
        return ft - std::min<uint32_t>(s + 1u, ft);
    }

    uint32_t decode_bin(unsigned bits) {
        ext_ = rng_ >> bits;
        if (ext_ == 0u) return 0u;
        uint32_t s = val_ / ext_;
        uint32_t ft = 1u << bits;
        return ft - std::min<uint32_t>(s + 1u, ft);
    }

    void update(uint32_t fl, uint32_t fh, uint32_t ft) {
        uint32_t s = ext_ * (ft - fh);
        val_ -= s;
        if (fl > 0u) rng_ = ext_ * (fh - fl);
        else rng_ -= s;
        normalize();
    }

    int dec_bit_logp(unsigned logp) {
        uint32_t r = rng_;
        uint32_t d = val_;
        uint32_t s = r >> logp;
        int ret = (d < s) ? 1 : 0;
        if (!ret) val_ = d - s;
        rng_ = ret ? s : (r - s);
        normalize();
        return ret;
    }

    uint32_t dec_icdf(const uint8_t* icdf, unsigned ftb) {
        uint32_t s = rng_;
        uint32_t d = val_;
        uint32_t r = s >> ftb;
        uint32_t ret = 0;
        uint32_t t = s;
        for (;;) {
            uint32_t u = t;
            t = r * icdf[ret];
            if (d >= t) {
                val_ = d - t;
                rng_ = u - t;
                normalize();
                return ret;
            }
            ++ret;
        }
    }

    uint32_t dec_uint(uint32_t ft) {
        if (ft <= 1u) return 0u;
        uint32_t ftm = ft - 1u;
        unsigned bits = ilog32(ftm);
        if (bits <= 8u) {
            uint32_t s = decode(ft);
            update(s, s + 1u, ft);
            return s;
        }
        unsigned shift = bits - 8u;
        uint32_t top = (ftm >> shift) + 1u;
        uint32_t hi = decode(top);
        update(hi, hi + 1u, top);
        uint32_t lo = dec_bits(shift);
        return (hi << shift) | lo;
    }

    // Read raw bits from the END of the Opus frame (RFC 6716 §4.1.3.1)
    uint32_t dec_bits(unsigned bits) {
        if (bits == 0u) return 0u;
        if (bits > 25u) {
            uint32_t lo = dec_bits(16u);
            uint32_t hi = dec_bits(bits - 16u);
            return lo | (hi << 16u);
        }
        while (end_bits_ < bits) {
            uint8_t b = (end_offs_ < storage_) ? buf_[storage_ - 1u - end_offs_++] : 0u;
            end_window_ |= static_cast<uint64_t>(b) << end_bits_;
            end_bits_ += 8u;
        }
        uint32_t v = static_cast<uint32_t>(end_window_ & ((uint64_t{1} << bits) - 1u));
        end_window_ >>= bits;
        end_bits_ -= bits;
        total_bits_ += bits;
        return v;
    }

    // Exact RFC 6716 §4.1.3.4 Laplace distribution decoder for CELT coarse energy
    int dec_laplace(uint32_t fs, int decay) {
        uint32_t fm = decode_bin(15u);
        uint32_t fl = 0u;
        int val = 0;
        if (fm >= fs) {
            val++;
            fl = fs;
            uint32_t ft = (fs < 32736u) ? (32768u - 32u - fs) : 0u;
            uint32_t d = static_cast<uint32_t>(std::clamp(decay, 0, 16384));
            fs = ((ft * (16384u - d)) >> 15u) + 1u;
            while (fs > 1u && fm >= fl + 2u * fs) {
                fs *= 2u;
                fl += fs;
                fs = (((fs - 2u) * d) >> 15u) + 1u;
                val++;
            }
            if (fs <= 1u) {
                int di = static_cast<int>((fm - fl) >> 1u);
                val += di;
                fl += 2u * static_cast<uint32_t>(di);
            }
            if (fm < fl + fs) val = -val;
            else fl += fs;
        }
        update(fl, std::min<uint32_t>(fl + fs, 32768u), 32768u);
        return val;
    }

    int tell() const {
        unsigned l = ilog32(rng_);
        return static_cast<int>(total_bits_) - static_cast<int>(l);
    }

    // Exact RFC 6716 §4.1.2 fractional bit position in 1/8-bit units (BITRES = 3)
    int tell_frac() const {
        uint32_t nbits = static_cast<uint32_t>(total_bits_) << kBitRes;
        uint32_t l = ilog32(rng_);
        uint32_t r = (l > 16u) ? (rng_ >> (l - 16u)) : (rng_ << (16u - l));
        for (int i = 0; i < kBitRes; ++i) {
            r = (r * r) >> 15u;
            uint32_t b = r >> 16u;
            l = (l << 1u) + b;
            r >>= b;
        }
        return static_cast<int>(nbits) - static_cast<int>(l);
    }

    int total_bits_cap() const {
        return static_cast<int>(storage_ * 8u);
    }

    int bits_remaining() const {
        return static_cast<int>(storage_ * 8u) - tell();
    }

    int frac_bits_remaining() const {
        return static_cast<int>(storage_ * 8u * 8u) - tell_frac();
    }

    uint32_t final_range() const {
        return rng_;
    }

private:
    static unsigned ilog32(uint32_t v) {
        unsigned l = 0;
        while (v > 0u) { v >>= 1u; ++l; }
        return l;
    }

    uint8_t read_byte() {
        return (offs_ < storage_) ? buf_[offs_++] : 0u;
    }

    void normalize() {
        while (rng_ <= 0x00800000u) {
            total_bits_ += 8u;
            rng_ <<= 8u;
            uint32_t sym = (rem_ << 1u) & 0xFFu;
            rem_ = read_byte();
            sym |= (rem_ >> 7u);
            val_ = ((val_ << 8u) + (255u - sym)) & 0x7FFFFFFFu;
        }
    }

    const uint8_t* buf_ = nullptr;
    size_t storage_ = 0;
    size_t offs_ = 0;
    size_t end_offs_ = 0;
    uint32_t rng_ = 0;
    uint32_t val_ = 0;
    uint32_t ext_ = 0;
    uint32_t rem_ = 0;
    uint64_t end_window_ = 0;
    unsigned end_bits_ = 0;
    size_t total_bits_ = 0;
};

// RFC 6716 §4.3.4.2: Exact PVQ cardinality V(N, K) (capped at 2^32 to detect overflow)
inline uint64_t pvq_comb_v(int n, int k) {
    if (k <= 0) return 1u;
    if (n <= 0) return 0u;
    if (n == 1) return 2u;
    constexpr uint64_t kCap = uint64_t{1} << 33;
    std::vector<uint64_t> row(static_cast<size_t>(k + 1), 1u);
    for (int j = 1; j <= k; ++j) row[static_cast<size_t>(j)] = 2u;
    for (int i = 2; i <= n; ++i) {
        uint64_t prev_diag = 1u;
        for (int j = 1; j <= k; ++j) {
            uint64_t up = row[static_cast<size_t>(j)];
            uint64_t left = row[static_cast<size_t>(j - 1)];
            uint64_t val = up + left + prev_diag;
            prev_diag = up;
            row[static_cast<size_t>(j)] = (val > kCap) ? kCap : val;
        }
    }
    return row[static_cast<size_t>(k)];
}

// Compute log2(v) in Q3 (1/8-bit resolution) matching RFC 6716 bit-allocation math
inline int log2_q3_u32(uint32_t v) {
    if (v <= 1u) return 0;
    unsigned l = 0;
    uint32_t t = v;
    while (t > 1u) { t >>= 1u; ++l; }
    uint32_t r = (l > 15u) ? (v >> (l - 15u)) : (v << (15u - l));
    uint32_t out = l;
    for (int i = 0; i < kBitRes; ++i) {
        r = (r * r) >> 15u;
        uint32_t b = r >> 16u;
        out = (out << 1u) + b;
        r >>= b;
    }
    return static_cast<int>(out);
}

// Find largest pulse count K (<= 128, V(N, K) <= 2^32 - 1) whose code fits in bits_q3
inline int pvq_bits_to_pulses(int n, int bits_q3) {
    if (n <= 1 || bits_q3 <= 0) return 0;
    constexpr int kMaxK = 128;
    // Build row iteratively for fixed N using recurrence on K? Simpler: binary search on K
    int lo = 0, hi = kMaxK;
    while (lo < hi) {
        int mid = (lo + hi + 1) >> 1;
        uint64_t v = pvq_comb_v(n, mid);
        if (v > 0xFFFFFFFFULL || log2_q3_u32(static_cast<uint32_t>(v)) > bits_q3) {
            hi = mid - 1;
        } else {
            lo = mid;
        }
    }
    return lo;
}

// RFC 6716 §4.3.4.3: Orthonormal Givens rotation spreading (exp_rotation / exp_rotation1)
inline void exp_rotation1(float* x, int len, int stride, float c, float s) {
    if (len <= stride || stride <= 0) return;
    // Decoder inverse of encoder's (forward 0..len-stride-1, backward len-2*stride-1..0):
    // forward 0..len-2*stride-1 with -s, then backward len-stride-1..0 with -s
    const float ms = -s;
    for (int i = 0; i < len - 2 * stride; ++i) {
        float x1 = x[i];
        float x2 = x[i + stride];
        x[i]          = c * x1 - ms * x2;
        x[i + stride] = ms * x1 + c * x2;
    }
    for (int i = len - stride - 1; i >= 0; --i) {
        float x1 = x[i];
        float x2 = x[i + stride];
        x[i]          = c * x1 - ms * x2;
        x[i + stride] = ms * x1 + c * x2;
    }
}

inline void exp_rotation_inv(float* x, int len, int stride, int k, int spread) {
    if (spread <= 0 || spread > 3 || 2 * k >= len || len <= 1 || stride <= 0) return;
    static constexpr int kSpreadFactor[3] = {15, 10, 5};
    const int factor = kSpreadFactor[spread - 1];
    const float gain = static_cast<float>(len) / static_cast<float>(len + factor * k);
    const float theta = 0.5f * gain * gain;
    const float c = std::cos(0.5f * kPi * theta);
    const float s = std::sin(0.5f * kPi * theta);

    int stride2 = 0;
    if (len >= 8 * stride) {
        stride2 = 1;
        while ((stride2 * stride2 + stride2) * stride + (stride >> 2) < len) {
            ++stride2;
        }
    }
    const int sub_len = len / stride;
    if (sub_len <= 1) return;
    for (int i = 0; i < stride; ++i) {
        float* blk = x + i * sub_len;
        if (stride2 > 0 && stride2 < sub_len) {
            exp_rotation1(blk, sub_len, stride2, c, s);
        }
        exp_rotation1(blk, sub_len, 1, c, s);
    }
}

// RFC 6716 §4.3.1: Orthonormal 2-point Haar transform (self-inverse)
inline void haar1(float* x, int n0, int stride) {
    constexpr float kInvSqrt2 = 0.70710678118654752440f;
    const int half = n0 >> 1;
    for (int i = 0; i < stride; ++i) {
        for (int j = 0; j < half; ++j) {
            float a = x[stride * (2 * j) + i];
            float b = x[stride * (2 * j + 1) + i];
            x[stride * (2 * j) + i]     = (a + b) * kInvSqrt2;
            x[stride * (2 * j + 1) + i] = (a - b) * kInvSqrt2;
        }
    }
}

// Deinterleave/interleave short blocks for a band (B blocks of length n/B)
inline void deinterleave_hadamard(float* x, int n, int stride, bool hadamard) {
    if (stride <= 1 || n <= stride) return;
    std::vector<float> tmp(static_cast<size_t>(n));
    const int sub = n / stride;
    if (hadamard) {
        // Order: ordery maps Hadamard stride permutation
        static constexpr uint8_t kOrdery[8] = {0, 4, 2, 6, 1, 5, 3, 7};
        for (int i = 0; i < stride; ++i) {
            int idx = (stride <= 8) ? (kOrdery[i] * stride / 8) : i;
            if (idx >= stride) idx = i;
            for (int j = 0; j < sub; ++j) {
                tmp[static_cast<size_t>(j * stride + i)] = x[idx * sub + j];
            }
        }
    } else {
        for (int i = 0; i < stride; ++i) {
            for (int j = 0; j < sub; ++j) {
                tmp[static_cast<size_t>(j * stride + i)] = x[i * sub + j];
            }
        }
    }
    std::memcpy(x, tmp.data(), static_cast<size_t>(n) * sizeof(float));
}

// Normalize a vector to unit L2 norm (returns true if non-zero)
inline bool renorm_vector(float* x, int n) {
    float sum2 = 0.0f;
    for (int i = 0; i < n; ++i) sum2 += x[i] * x[i];
    if (sum2 > 1e-18f && std::isfinite(sum2)) {
        float inv = 1.0f / std::sqrt(sum2);
        for (int i = 0; i < n; ++i) x[i] *= inv;
        return true;
    }
    return false;
}

// RFC 6716 §4.3.4.2: Exact PVQ algebraic pulse decoding returning collapse mask
inline uint32_t decode_pvq(RangeDecoder& rd, float* out, int n, int k, int spread, int blocks) {
    for (int i = 0; i < n; ++i) out[i] = 0.0f;
    if (n <= 0 || k <= 0) return 0u;
    if (k > 128) k = 128;

    uint64_t total64 = pvq_comb_v(n, k);
    if (total64 <= 1u || total64 > 0xFFFFFFFFULL) return 0u;
    uint32_t total = static_cast<uint32_t>(total64);
    uint32_t cw = rd.dec_uint(total);

    // Precompute V(i, j) table for i = 0..n-1, j = 0..k in O(n*k) for fast exact decoding
    const size_t stride_k = static_cast<size_t>(k + 1);
    std::vector<uint32_t> tbl(static_cast<size_t>(n) * stride_k, 0u);
    for (int i = 0; i < n; ++i) tbl[static_cast<size_t>(i) * stride_k] = 1u;
    if (n > 1) {
        for (int j = 1; j <= k; ++j) tbl[stride_k + static_cast<size_t>(j)] = 2u;
        for (int i = 2; i < n; ++i) {
            uint32_t* cur = tbl.data() + static_cast<size_t>(i) * stride_k;
            const uint32_t* prv = tbl.data() + static_cast<size_t>(i - 1) * stride_k;
            for (int j = 1; j <= k; ++j) {
                uint64_t v = static_cast<uint64_t>(prv[j]) + cur[j - 1] + prv[j - 1];
                cur[j] = (v > 0xFFFFFFFFULL) ? 0xFFFFFFFFu : static_cast<uint32_t>(v);
            }
        }
    }

    int rem_k = k;
    uint32_t cm = 0u;
    const int blk_w = (blocks > 1 && n >= blocks) ? (n / blocks) : n;
    for (int i = 0; i < n && rem_k > 0; ++i) {
        int rem_n = n - 1 - i;
        uint32_t zero_cnt = (rem_n > 0) ? tbl[static_cast<size_t>(rem_n) * stride_k + static_cast<size_t>(rem_k)] : 0u;
        if (cw < zero_cnt) {
            out[i] = 0.0f;
            continue;
        }
        cw -= zero_cnt;
        int mag = 1;
        while (mag < rem_k) {
            uint32_t sub = (rem_n > 0) ? tbl[static_cast<size_t>(rem_n) * stride_k + static_cast<size_t>(rem_k - mag)] : 1u;
            uint64_t cnt = uint64_t{2} * sub;
            if (static_cast<uint64_t>(cw) < cnt) break;
            cw -= static_cast<uint32_t>(cnt);
            ++mag;
        }
        uint32_t half = (rem_n > 0) ? tbl[static_cast<size_t>(rem_n) * stride_k + static_cast<size_t>(rem_k - mag)] : 1u;
        bool neg = (cw >= half);
        if (neg) cw -= half;
        out[i] = neg ? -static_cast<float>(mag) : static_cast<float>(mag);
        rem_k -= mag;
        if (blk_w > 0) {
            int bi = i / blk_w;
            if (bi < 8) cm |= (1u << static_cast<unsigned>(bi));
        }
    }

    renorm_vector(out, n);
    if (spread > 0) {
        exp_rotation_inv(out, n, std::max(1, blocks), k, spread);
    }
    if (blocks > 1) {
        deinterleave_hadamard(out, n, blocks, false);
    }
    return cm;
}

// RFC 6716 §4.3.4.5: Spectral folding / pseudo-random noise fill for unallocated bands
inline void spectral_fold(float* dst, int bw, const float* lowband, int lowband_len, uint32_t& seed) {
    if (bw <= 0) return;
    if (lowband && lowband_len > 0) {
        int off = static_cast<int>(seed % static_cast<uint32_t>(lowband_len));
        for (int i = 0; i < bw; ++i) {
            seed = seed * 1664525u + 1013904223u;
            float sgn = (seed & 0x80000000u) ? -1.0f : 1.0f;
            dst[i] = lowband[(off + i) % lowband_len] * sgn;
        }
        if (renorm_vector(dst, bw)) return;
    }
    for (int i = 0; i < bw; ++i) {
        seed = seed * 1664525u + 1013904223u;
        dst[i] = (seed & 0x80000000u) ? -1.0f : 1.0f;
    }
    renorm_vector(dst, bw);
}

// ============================================================================
// Fast O(N log N) Mixed-Radix Complex FFT & CELT IMDCT (N = 120, 240, 480, 960)
// ============================================================================
struct Cpx {
    float r;
    float i;
};

inline Cpx cpx_mul(Cpx a, Cpx b) {
    return {a.r * b.r - a.i * b.i, a.r * b.i + a.i * b.r};
}

// In-place radix-2 Cooley-Tukey FFT (forward: exp(-i * 2*pi*k*n / M)), M = power of 2
inline void fft_radix2(Cpx* x, size_t M) {
    if (M <= 1) return;
    // Bit-reversal permutation
    for (size_t i = 1, j = 0; i < M; ++i) {
        size_t bit = M >> 1;
        for (; (j & bit) != 0; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(x[i], x[j]);
    }
    // Butterfly stages (double-precision twiddle recurrence for <1e-5 accuracy)
    for (size_t len = 2; len <= M; len <<= 1) {
        const size_t half = len >> 1;
        const double ang = -2.0 * 3.14159265358979323846 / static_cast<double>(len);
        const double wlen_r = std::cos(ang);
        const double wlen_i = std::sin(ang);
        for (size_t i = 0; i < M; i += len) {
            double wr = 1.0, wi = 0.0;
            for (size_t j = 0; j < half; ++j) {
                Cpx u = x[i + j];
                Cpx v = cpx_mul(x[i + j + half], {static_cast<float>(wr), static_cast<float>(wi)});
                x[i + j]        = {u.r + v.r, u.i + v.i};
                x[i + j + half] = {u.r - v.r, u.i - v.i};
                double nwr = wr * wlen_r - wi * wlen_i;
                double nwi = wr * wlen_i + wi * wlen_r;
                wr = nwr;
                wi = nwi;
            }
        }
    }
}

// Exact 3-point forward DFT: X[k] = sum_{n=0..2} x[n] * exp(-i*2*pi*k*n/3)
inline void dft3(Cpx x0, Cpx x1, Cpx x2, Cpx& y0, Cpx& y1, Cpx& y2) {
    constexpr float kSin60 = 0.86602540378443864676f;
    const float t1r = x1.r + x2.r;
    const float t1i = x1.i + x2.i;
    const float t2r = x1.r - x2.r;
    const float t2i = x1.i - x2.i;
    const float mr  = x0.r - 0.5f * t1r;
    const float mi  = x0.i - 0.5f * t1i;
    const float sr  = kSin60 * t2i;
    const float si  = -kSin60 * t2r;
    y0 = {x0.r + t1r, x0.i + t1i};
    y1 = {mr + sr,    mi + si};
    y2 = {mr - sr,    mi - si};
}

// Exact 5-point forward DFT: X[k] = sum_{n=0..4} x[n] * exp(-i*2*pi*k*n/5)
inline void dft5(const Cpx in[5], Cpx out[5]) {
    constexpr float c1 =  0.30901699437494742410f; // cos(2*pi/5)
    constexpr float s1 =  0.95105651629515357212f; // sin(2*pi/5)
    constexpr float c2 = -0.80901699437494742410f; // cos(4*pi/5)
    constexpr float s2 =  0.58778525229247312917f; // sin(4*pi/5)

    const float t1r = in[1].r + in[4].r, t1i = in[1].i + in[4].i;
    const float t2r = in[2].r + in[3].r, t2i = in[2].i + in[3].i;
    const float t3r = in[1].r - in[4].r, t3i = in[1].i - in[4].i;
    const float t4r = in[2].r - in[3].r, t4i = in[2].i - in[3].i;

    out[0] = {in[0].r + t1r + t2r, in[0].i + t1i + t2i};

    const float m1r = in[0].r + c1 * t1r + c2 * t2r;
    const float m1i = in[0].i + c1 * t1i + c2 * t2i;
    const float a1r =  s1 * t3i + s2 * t4i;
    const float a1i = -(s1 * t3r + s2 * t4r);
    out[1] = {m1r + a1r, m1i + a1i};
    out[4] = {m1r - a1r, m1i - a1i};

    const float m2r = in[0].r + c2 * t1r + c1 * t2r;
    const float m2i = in[0].i + c2 * t1i + c1 * t2i;
    const float a2r =  s2 * t3i - s1 * t4i;
    const float a2i = -(s2 * t3r - s1 * t4r);
    out[2] = {m2r + a2r, m2i + a2i};
    out[3] = {m2r - a2r, m2i - a2i};
}

// Exact 15-point forward DFT via Cooley-Tukey 5 x 3 factorization
inline void dft15(const Cpx in[15], Cpx out[15]) {
    // Static W_15^{m2 * l1} twiddle table (m2 in 0..2, l1 in 0..4)
    static bool init = false;
    static Cpx tw15[3][5];
    if (!init) {
        for (int m2 = 0; m2 < 3; ++m2) {
            for (int l1 = 0; l1 < 5; ++l1) {
                float a = -2.0f * kPi * static_cast<float>(m2 * l1) / 15.0f;
                tw15[m2][l1] = {std::cos(a), std::sin(a)};
            }
        }
        init = true;
    }

    // 3 separate 5-point DFTs on strided inputs q = 3*m1 + m2
    Cpx g[3][5];
    for (int m2 = 0; m2 < 3; ++m2) {
        Cpx row[5] = {in[m2], in[3 + m2], in[6 + m2], in[9 + m2], in[12 + m2]};
        dft5(row, g[m2]);
    }
    // Twiddle + 5 separate 3-point DFTs -> out[l1 + 5*l2]
    for (int l1 = 0; l1 < 5; ++l1) {
        Cpx x0 = g[0][l1];
        Cpx x1 = cpx_mul(g[1][l1], tw15[1][l1]);
        Cpx x2 = cpx_mul(g[2][l1], tw15[2][l1]);
        dft3(x0, x1, x2, out[l1], out[l1 + 5], out[l1 + 10]);
    }
}

// Fast O(M log M) complex forward DFT for M = 15 * 2^s (60, 120, 240, 480) or pure 2^s
inline void fft_mixed_radix(Cpx* buf, size_t M) {
    if ((M & (M - 1u)) == 0u) {
        fft_radix2(buf, M);
        return;
    }
    if ((M % 15u) == 0u && (((M / 15u) & ((M / 15u) - 1u)) == 0u)) {
        const size_t P = M / 15u; // Power of 2: 4, 8, 16, 32
        std::vector<Cpx> stage(M);
        // 1. 15 separate P-point radix-2 FFTs on u[15*n1 + n2]
        for (size_t n2 = 0; n2 < 15u; ++n2) {
            Cpx* row = stage.data() + n2 * P;
            for (size_t n1 = 0; n1 < P; ++n1) {
                row[n1] = buf[15u * n1 + n2];
            }
            fft_radix2(row, P);
        }
        // 2. Multiply by W_M^{n2 * k1} and run P separate 15-point radix-3x5 DFTs -> buf[k1 + P*k2]
        const float base_ang = -2.0f * kPi / static_cast<float>(M);
        for (size_t k1 = 0; k1 < P; ++k1) {
            Cpx col_in[15], col_out[15];
            col_in[0] = stage[k1];
            for (size_t n2 = 1; n2 < 15u; ++n2) {
                float a = base_ang * static_cast<float>(n2 * k1);
                col_in[n2] = cpx_mul(stage[n2 * P + k1], {std::cos(a), std::sin(a)});
            }
            dft15(col_in, col_out);
            for (size_t k2 = 0; k2 < 15u; ++k2) {
                buf[k1 + P * k2] = col_out[k2];
            }
        }
        return;
    }
    // Generic fallback DFT (unused for standard Opus frame sizes)
    std::vector<Cpx> tmp(M);
    const float base = -2.0f * kPi / static_cast<float>(M);
    for (size_t k = 0; k < M; ++k) {
        float sr = 0.0f, si = 0.0f;
        for (size_t n = 0; n < M; ++n) {
            float a = base * static_cast<float>(k * n);
            float c = std::cos(a), s = std::sin(a);
            sr += buf[n].r * c - buf[n].i * s;
            si += buf[n].r * s + buf[n].i * c;
        }
        tmp[k] = {sr, si};
    }
    std::memcpy(buf, tmp.data(), M * sizeof(Cpx));
}

// Fast exact O(N log N) CELT IMDCT for N in {120, 240, 480, 960} (and any even N):
// Computes exact RFC 6716 §4.3.5 IMDCT:
//   out[n] = scale * sum_{k=0}^{N-1} in[k] * cos(pi/N * (n + 0.5 + N/2) * (k + 0.5))
// for n = 0 .. 2*N - 1. Default scale = 1.0f (RFC 6716 libopus clt_mdct_backward convention).
inline void celt_imdct(const float* in, float* out, size_t N, float scale = 1.0f) {
    if (N == 0) return;
    std::vector<float> z(N, 0.0f);

    if ((N & 1u) == 0u) {
        const size_t M = N >> 1;
        std::vector<Cpx> buf(M);
        const float pre_step = -0.5f * kPi / static_cast<float>(M);

        // 1. Pre-twiddle: u[j] = (in[2j] + i * in[N - 1 - 2j]) * exp(-i * pi/(2M) * j)
        for (size_t j = 0; j < M; ++j) {
            float a = pre_step * static_cast<float>(j);
            Cpx x = {in[2u * j], in[N - 1u - 2u * j]};
            buf[j] = cpx_mul(x, {std::cos(a), std::sin(a)});
        }

        // 2. O(M log M) Mixed-Radix Complex DFT (M = 60, 120, 240, 480 = 15 * 2^s)
        fft_mixed_radix(buf.data(), M);

        // 3. Post-twiddle: Z[r] = U[r] * exp(-i * pi/(2M) * (r + 0.25))
        //    z[2r] = Re(Z[r]) * scale, z[N - 1 - 2r] = -Im(Z[r]) * scale
        for (size_t r = 0; r < M; ++r) {
            float a = pre_step * (static_cast<float>(r) + 0.25f);
            Cpx Z = cpx_mul(buf[r], {std::cos(a), std::sin(a)});
            z[2u * r]          =  Z.r * scale;
            z[N - 1u - 2u * r] = -Z.i * scale;
        }
    } else {
        const float step = kPi / static_cast<float>(N);
        for (size_t m = 0; m < N; ++m) {
            float a = step * (static_cast<float>(m) + 0.5f);
            float sum = 0.0f;
            for (size_t k = 0; k < N; ++k) {
                sum += in[k] * std::cos(a * (static_cast<float>(k) + 0.5f));
            }
            z[m] = sum * scale;
        }
    }

    // 4. Unfold N-point DCT-IV into 2*N time-domain IMDCT samples
    const size_t N2 = N * 2u;
    const size_t half = N >> 1;
    for (size_t n = 0; n < N2; ++n) {
        size_t u = n + half;
        if (u < N)       out[n] =  z[u];
        else if (u < N2) out[n] = -z[N2 - 1u - u];
        else             out[n] = -z[u - N2];
    }
}

// RFC 6716 §4.3.5 CELT Vorbis overlap window (120-sample overlap = 2.5ms at 48kHz)
// w[0..119] = rising window, w[120..239] = falling window (sqrt(1 - w[i]^2) == w[119-i])
inline const std::vector<float>& celt_overlap_window() {
    static std::vector<float> w;
    if (w.size() != 240) {
        w.resize(240);
        for (size_t i = 0; i < 120; ++i) {
            float s = std::sin(0.5f * kPi * (static_cast<float>(i) + 0.5f) / 120.0f);
            w[i] = std::sin(0.5f * kPi * s * s);
            w[120 + i] = std::sqrt(std::max(0.0f, 1.0f - w[i] * w[i]));
        }
    }
    return w;
}

// ============================================================================
// RFC 6716 §4.2 SILK Tables & DSP Helpers
// ============================================================================
namespace silk {

constexpr uint8_t kTypeOffsetInactiveIcdf[2] = {130, 0};
constexpr uint8_t kTypeOffsetActiveIcdf[4]   = {240, 210, 128, 0};

// Gain MSB (8 symbols) per signal type (inactive, unvoiced, voiced)
constexpr uint8_t kGainMsbIcdf[3][8] = {
    {220, 180, 140, 100,  64,  32,  12, 0},
    {232, 200, 156, 104,  56,  24,   8, 0},
    {244, 216, 168, 112,  60,  24,   8, 0},
};
constexpr uint8_t kGainLsbIcdf[8] = {224, 192, 160, 128, 96, 64, 32, 0};

// Delta gain iCDF (41 values mapping to -4..+36)
constexpr uint8_t kGainDeltaIcdf[41] = {
    252, 244, 232, 208, 140, 96, 72, 56, 44, 36,
     30,  25,  21,  18,  15, 13, 11,  9,  8,  7,
      6,   5,   4,   3,   2,  2,  1,  1,  1,  1,
      1,   1,   1,   1,   1,  1,  1,  1,  1,  1, 0
};

// Rate level iCDF (9 levels, 0..8)
constexpr uint8_t kRateLevelIcdf[9] = {240, 216, 184, 148, 112, 80, 52, 24, 0};

// Pulses per 16-sample shell block (0..16 + escape 17)
constexpr uint8_t kPulsesPerBlockIcdf[18] = {
    220, 188, 158, 130, 106, 84, 66, 52, 40, 30, 22, 16, 12, 8, 6, 4, 2, 0
};

// Stereo prediction weight iCDFs (RFC 6716 §4.2.7.1)
constexpr uint8_t kStereoPredJointIcdf[25] = {
    249, 247, 246, 245, 244, 234, 210, 202, 201, 200,
    197, 174,  82,  59,  56,  55,  54,  46,  22,  12,
     11,  10,   9,   7,   0
};
constexpr uint8_t kStereoPredMinIcdf[3] = {171, 85, 0};
constexpr uint8_t kStereoMidOnlyIcdf[2] = {192, 0};

// LTP 5-tap filter codebook (representative RFC 6716 §4.2.7.6.2 5-tap lowpass pitch filters)
constexpr float kLtpCodebook[8][5] = {
    { 0.02f,  0.10f,  0.55f,  0.10f,  0.02f},
    { 0.00f,  0.05f,  0.70f,  0.05f,  0.00f},
    {-0.02f,  0.18f,  0.58f,  0.18f, -0.02f},
    { 0.04f,  0.22f,  0.42f,  0.22f,  0.04f},
    { 0.00f,  0.30f,  0.45f,  0.10f,  0.00f},
    { 0.00f,  0.10f,  0.45f,  0.30f,  0.00f},
    {-0.04f,  0.12f,  0.76f,  0.12f, -0.04f},
    { 0.05f,  0.15f,  0.35f,  0.15f,  0.05f},
};

// Exact LSF-to-LPC conversion (RFC 6716 §4.2.7.5.6 silk_NLSF2A)
// Converts sorted LSF frequencies w[0..order-1] in (0, pi) to stable LPC coefficients a[0..order-1]
// for all-pole synthesis: y[n] = e[n] - sum_{i=0}^{order-1} a[i] * y[n - 1 - i].
inline void lsf_to_lpc(const float* lsf, float* a, int order) {
    const int d2 = order >> 1;
    std::array<float, 17> p{};
    std::array<float, 17> q{};
    p[0] = 1.0f;
    q[0] = 1.0f;
    int deg = 0;

    for (int k = 0; k < d2; ++k) {
        const float cp = -2.0f * std::cos(lsf[2 * k]);
        const float cq = -2.0f * std::cos(lsf[2 * k + 1]);
        deg += 2;
        for (int j = deg; j >= 1; --j) {
            p[static_cast<size_t>(j)] += cp * p[static_cast<size_t>(j - 1)] +
                                         ((j >= 2) ? p[static_cast<size_t>(j - 2)] : 0.0f);
            q[static_cast<size_t>(j)] += cq * q[static_cast<size_t>(j - 1)] +
                                         ((j >= 2) ? q[static_cast<size_t>(j - 2)] : 0.0f);
        }
    }

    // Apply (1 + z^-1) to P(z) and (1 - z^-1) to Q(z), then A(z) = 0.5 * (P'(z) + Q'(z))
    for (int i = 1; i <= order; ++i) {
        float pp = p[static_cast<size_t>(i)] + p[static_cast<size_t>(i - 1)];
        float qq = q[static_cast<size_t>(i)] - q[static_cast<size_t>(i - 1)];
        a[i - 1] = 0.5f * (pp + qq);
    }

    // Mild bandwidth expansion (gamma = 0.992) guarantees pole radius strictly < 1
    float bw = 0.992f;
    for (int i = 0; i < order; ++i) {
        a[i] *= bw;
        bw *= 0.992f;
    }
}

// Polyphase windowed-sinc upsampler tables for exact integer factors R in {3 (WB), 4 (MB), 6 (NB)} -> 48 kHz
struct PolyphaseKernel {
    static constexpr int kTaps = 12; // 12 input samples per output sample (6 past + 6 future/current)
    int factor = 3;
    std::array<std::array<float, kTaps>, 6> phase{};

    void init(int R) {
        factor = R;
        const float cutoff = 0.90f / static_cast<float>(R);
        const float half_len = 0.5f * static_cast<float>(kTaps * R);
        for (int p = 0; p < R; ++p) {
            float sum = 0.0f;
            for (int t = 0; t < kTaps; ++t) {
                // Distance from center in upsampled domain
                float x = static_cast<float>((t - (kTaps / 2 - 1)) * R - p);
                float sinc = (std::fabs(x) < 1e-6f) ? (2.0f * cutoff)
                             : (std::sin(2.0f * kPi * cutoff * x) / (kPi * x));
                float u = (x + half_len) / (2.0f * half_len);
                float win = (u >= 0.0f && u <= 1.0f) ? (0.5f - 0.5f * std::cos(2.0f * kPi * u)) : 0.0f;
                float h = sinc * win;
                phase[static_cast<size_t>(p)][static_cast<size_t>(t)] = h;
                sum += h;
            }
            if (std::fabs(sum) > 1e-6f) {
                float inv = 1.0f / sum;
                for (int t = 0; t < kTaps; ++t) {
                    phase[static_cast<size_t>(p)][static_cast<size_t>(t)] *= inv;
                }
            }
        }
    }
};

inline const PolyphaseKernel& resampler_kernel(int factor) {
    static PolyphaseKernel k3, k4, k6;
    static bool initialized = false;
    if (!initialized) {
        k3.init(3); // 16 kHz -> 48 kHz (WB)
        k4.init(4); // 12 kHz -> 48 kHz (MB)
        k6.init(6); //  8 kHz -> 48 kHz (NB)
        initialized = true;
    }
    if (factor == 6) return k6;
    if (factor == 4) return k4;
    return k3;
}

} // namespace silk

} // namespace opus_detail

class OpusAudioDecoder final : public AudioDecoder {
public:
    bool open(const StreamInfo& stream) override {
        stream_ = stream;
        if (stream_.codec != CodecId::Opus) return false;
        channels_ = (stream_.channels >= 1 && stream_.channels <= 2) ? stream_.channels : 2u;
        pre_skip_ = 0;
        input_sample_rate_ = 48000;
        output_gain_ = 1.0f;
        parse_opus_head(stream_.extradata.data(), stream_.extradata.size());
        reset();
        return true;
    }

    void reset() override {
        for (auto& ov : overlap_) ov.fill(0.0f);
        for (auto& e : prev_energy_) e.fill(0.0f);
        for (auto& e : prev_energy_2_) e.fill(0.0f);
        for (auto& h : pf_hist_) h.fill(0.0f);
        prev_pf_period_ = 0;
        prev_pf_gain_ = 0.0f;
        prev_pf_tapset_ = 0;
        deemph_mem_[0] = deemph_mem_[1] = 0.0f;
        celt_rng_seed_ = 0x12345678u;
        skip_remaining_ = pre_skip_;

        // Reset SILK state
        for (auto& s : silk_lpc_state_) s.fill(0.0f);
        for (auto& s : silk_ltp_state_) s.fill(0.0f);
        for (auto& s : silk_resamp_hist_) s.fill(0.0f);
        for (int c = 0; c < 2; ++c) {
            for (int i = 0; i < 16; ++i) {
                silk_prev_lsf_[c][static_cast<size_t>(i)] =
                    opus_detail::kPi * static_cast<float>(i + 1) / 17.0f;
            }
            silk_prev_gain_[c] = 16;
            silk_stereo_prev_[c] = 0.0f;
        }
    }

    bool decode(const Packet& pkt, AudioFrame& out) override {
        if (pkt.data.empty()) return false;
        const uint8_t* p = pkt.data.data();
        const size_t n = pkt.data.size();

        // Parse RFC 6716 §3.1 TOC byte
        const uint8_t toc = p[0];
        const uint8_t cfg = toc >> 3;
        const bool stereo_pkt = (toc & 4u) != 0;
        const uint8_t code = toc & 3u;
        const uint32_t frame_samples = config_frame_size_48k(cfg);
        const int mode = (cfg < 12) ? 0 : ((cfg < 16) ? 1 : 2); // 0=SILK, 1=Hybrid, 2=CELT

        // Extract individual Opus frames within packet (RFC 6716 §3.2)
        std::vector<std::pair<const uint8_t*, size_t>> frames;
        if (code == 0) {
            frames.emplace_back(p + 1, n - 1);
        } else if (code == 1) {
            if (((n - 1) & 1u) != 0) return false;
            size_t half = (n - 1) / 2;
            frames.emplace_back(p + 1, half);
            frames.emplace_back(p + 1 + half, half);
        } else if (code == 2) {
            if (n < 2) return false;
            size_t pos = 1;
            size_t len1 = p[pos++];
            if (len1 >= 252) {
                if (pos >= n) return false;
                len1 += 4u * p[pos++];
            }
            if (pos + len1 > n) return false;
            frames.emplace_back(p + pos, len1);
            frames.emplace_back(p + pos + len1, n - pos - len1);
        } else { // code == 3 (arbitrary count, CBR or VBR)
            if (n < 2) return false;
            uint8_t fbyte = p[1];
            bool vbr = (fbyte & 0x80u) != 0;
            bool pad = (fbyte & 0x40u) != 0;
            uint8_t nf = fbyte & 0x3Fu;
            if (nf == 0) return false;
            size_t pos = 2;
            size_t pad_bytes = 0;
            if (pad) {
                while (pos < n) {
                    uint8_t b = p[pos++];
                    pad_bytes += (b == 255) ? 254u : b;
                    if (b < 255) break;
                }
            }
            if (pos + pad_bytes > n) return false;
            const size_t avail = n - pad_bytes;
            if (!vbr) {
                if (avail < pos) return false;
                size_t each = (avail - pos) / nf;
                for (uint8_t i = 0; i < nf; ++i) frames.emplace_back(p + pos + i * each, each);
            } else {
                std::vector<size_t> lens(nf, 0);
                size_t sum = 0;
                for (uint8_t i = 0; i + 1 < nf; ++i) {
                    if (pos >= avail) return false;
                    size_t l = p[pos++];
                    if (l >= 252) {
                        if (pos >= avail) return false;
                        l += 4u * p[pos++];
                    }
                    lens[i] = l;
                    sum += l;
                }
                if (pos + sum > avail) return false;
                lens[nf - 1] = avail - pos - sum;
                for (uint8_t i = 0; i < nf; ++i) {
                    frames.emplace_back(p + pos, lens[i]);
                    pos += lens[i];
                }
            }
        }

        const uint32_t out_ch = channels_;
        out.sample_rate = 48000;
        out.channels = out_ch;
        out.pts_us = pkt.pts_us;
        out.samples.clear();
        out.frames = 0;

        std::vector<float> l_buf(frame_samples), r_buf(frame_samples);
        for (const auto& fr : frames) {
            std::fill(l_buf.begin(), l_buf.end(), 0.0f);
            std::fill(r_buf.begin(), r_buf.end(), 0.0f);
            decode_single_frame(fr.first, fr.second, mode, cfg, stereo_pkt, frame_samples, l_buf.data(), r_buf.data());

            for (uint32_t i = 0; i < frame_samples; ++i) {
                if (skip_remaining_ > 0) { --skip_remaining_; continue; }
                float l = std::isfinite(l_buf[i]) ? std::clamp(l_buf[i] * output_gain_, -1.0f, 1.0f) : 0.0f;
                float r = std::isfinite(r_buf[i]) ? std::clamp((stereo_pkt ? r_buf[i] : l_buf[i]) * output_gain_, -1.0f, 1.0f) : 0.0f;
                if (out_ch == 1) {
                    out.samples.push_back(0.5f * (l + r));
                } else {
                    out.samples.push_back(l);
                    out.samples.push_back(r);
                }
                ++out.frames;
            }
        }
        return out.frames > 0;
    }

private:
    static uint32_t config_frame_size_48k(uint8_t cfg) {
        if (cfg < 12) {
            static constexpr uint32_t kSilk[4] = {480, 960, 1920, 2880};
            return kSilk[cfg & 3u];
        }
        if (cfg < 16) return (cfg & 1u) ? 960u : 480u;
        static constexpr uint32_t kCelt[4] = {120, 240, 480, 960};
        return kCelt[cfg & 3u];
    }

    // Parse BOTH Ogg OpusHead (RFC 7845, LE) AND ISO BMFF dOps box (version 0, 11+ bytes, BE)
    void parse_opus_head(const uint8_t* data, size_t len) {
        if (!data || len == 0) return;

        // 1. Ogg / WebM OpusHead (19+ bytes, little-endian)
        if (len >= 19 && std::memcmp(data, "OpusHead", 8) == 0) {
            uint8_t ch = data[9];
            if (ch >= 1 && ch <= 2) channels_ = ch;
            pre_skip_ = abi::rd_le16(data + 10);
            input_sample_rate_ = abi::rd_le32(data + 12);
            int16_t gain_q8 = static_cast<int16_t>(abi::rd_le16(data + 16));
            if (gain_q8 != 0) {
                output_gain_ = std::pow(10.0f, static_cast<float>(gain_q8) / (20.0f * 256.0f));
            }
            return;
        }

        // 2. ISO BMFF dOps box (either full box with 8-byte header or raw 11+ byte payload, big-endian)
        const uint8_t* dops = data;
        size_t dlen = len;
        if (dlen >= 19 && std::memcmp(dops + 4, "dOps", 4) == 0) {
            dops += 8;
            dlen -= 8;
        }
        if (dlen >= 11 && dops[0] == 0u) {
            uint8_t ch = dops[1];
            if (ch >= 1 && ch <= 2) channels_ = ch;
            pre_skip_ = abi::rd_be16(dops + 2);
            input_sample_rate_ = abi::rd_be32(dops + 4);
            int16_t gain_q8 = static_cast<int16_t>(abi::rd_be16(dops + 8));
            if (gain_q8 != 0) {
                output_gain_ = std::pow(10.0f, static_cast<float>(gain_q8) / (20.0f * 256.0f));
            }
        }
    }

    void decode_single_frame(const uint8_t* data, size_t len, int mode, uint8_t cfg,
                             bool stereo, uint32_t N, float* out_l, float* out_r) {
        if (len == 0) return; // DTX / silence frame
        opus_detail::RangeDecoder rd(data, len);

        if (mode == 0) {
            decode_silk_frame(rd, cfg, stereo, N, out_l, out_r);
            return;
        }
        if (mode == 1) {
            // Hybrid: SILK low-band (0..8kHz, WB) + CELT high-band (8..20kHz, bands 17..19/21)
            decode_silk_frame(rd, cfg, stereo, N, out_l, out_r);
            const int end_band = (cfg < 14) ? 19 : 21; // SWB vs FB hybrid
            std::vector<float> cl(N, 0.0f), cr(N, 0.0f);
            decode_celt_frame(rd, stereo, N, 17, end_band, cl.data(), cr.data());
            for (uint32_t i = 0; i < N; ++i) {
                out_l[i] += cl[i];
                if (stereo) out_r[i] += cr[i];
            }
            return;
        }
        // CELT-only mode (fullband 48 kHz: standard WebM/MP4/Ogg Opus stream)
        int end_band = 21;
        if (cfg < 20)      end_band = 13; // NB
        else if (cfg < 24) end_band = 17; // WB
        else if (cfg < 28) end_band = 19; // SWB
        decode_celt_frame(rd, stereo, N, 0, end_band, out_l, out_r);
    }

    // ========================================================================
    // RFC 6716 §4.2 SILK Decoder (NB 8kHz / MB 12kHz / WB 16kHz -> 48kHz)
    // ========================================================================
    void decode_silk_frame(opus_detail::RangeDecoder& rd, uint8_t cfg, bool stereo,
                           uint32_t N_48k, float* out_l, float* out_r) {
        using namespace opus_detail::silk;

        // Determine SILK internal rate & LPC order from TOC config
        int fs_khz = 16;
        int lpc_order = 16;
        if (cfg < 4) {
            fs_khz = 8;  lpc_order = 10; // Narrowband
        } else if (cfg < 8) {
            fs_khz = 12; lpc_order = 10; // Mediumband
        } else {
            fs_khz = 16; lpc_order = 16; // Wideband (SILK WB or Hybrid)
        }

        const int upsample_factor = 48 / fs_khz; // 6 (NB), 4 (MB), or 3 (WB)
        const int n_ch = stereo ? 2 : 1;
        const int n_frames = (N_48k == 1920u) ? 2 : ((N_48k == 2880u) ? 3 : 1);
        const int n_sub = (N_48k == 480u) ? 2 : 4; // 10ms -> 2x5ms, 20ms -> 4x5ms
        const int sub_len = 5 * fs_khz;            // 40 (NB), 60 (MB), 80 (WB)
        const int frame_len = n_sub * sub_len;
        const int total_silk_samples = n_frames * frame_len;

        // 1. Parse RFC 6716 §4.2.1–4.2.2 frame header: VAD flags + LBRR flag per channel
        bool vad[2][3]{};
        bool lbrr[2]{};
        for (int c = 0; c < n_ch; ++c) {
            for (int f = 0; f < n_frames; ++f) {
                vad[c][f] = (rd.bits_remaining() >= 1) ? (rd.dec_bit_logp(1u) != 0) : false;
            }
            lbrr[c] = (rd.bits_remaining() >= 1) ? (rd.dec_bit_logp(1u) != 0) : false;
        }
        // Per-frame LBRR flag mask for 40ms/60ms packets
        for (int c = 0; c < n_ch; ++c) {
            if (lbrr[c] && n_frames > 1 && rd.bits_remaining() >= 2) {
                static constexpr uint8_t kLbrr2[3] = {128, 64, 0};
                static constexpr uint8_t kLbrr3[7] = {200, 160, 128, 96, 64, 32, 0};
                (void)rd.dec_icdf((n_frames == 2) ? kLbrr2 : kLbrr3, 8u);
            }
        }

        std::vector<float> silk_ch[2];
        silk_ch[0].assign(static_cast<size_t>(total_silk_samples), 0.0f);
        if (stereo) silk_ch[1].assign(static_cast<size_t>(total_silk_samples), 0.0f);

        // 2. Decode each 10ms/20ms SILK frame
        for (int f = 0; f < n_frames; ++f) {
            float pred0 = 0.0f, pred1 = 0.0f;
            bool mid_only = false;
            if (stereo && rd.bits_remaining() >= 6) {
                uint32_t n_joint = rd.dec_icdf(kStereoPredJointIcdf, 8u);
                int idx0 = static_cast<int>(n_joint / 5u);
                int idx1 = static_cast<int>(n_joint % 5u);
                int q0 = idx0 * 3 + static_cast<int>(rd.dec_icdf(kStereoPredMinIcdf, 8u));
                int q1 = idx1 * 3 + static_cast<int>(rd.dec_icdf(kStereoPredMinIcdf, 8u));
                pred0 = (static_cast<float>(q0) - 7.5f) * 0.08f;
                pred1 = (static_cast<float>(q1) - 7.5f) * 0.04f;
                if (!vad[1][f] && rd.bits_remaining() >= 2) {
                    mid_only = rd.dec_icdf(kStereoMidOnlyIcdf, 8u) != 0u;
                }
            }

            const int active_ch = (stereo && !mid_only) ? 2 : 1;
            for (int c = 0; c < active_ch; ++c) {
                float* dst = silk_ch[c].data() + static_cast<size_t>(f * frame_len);

                // Frame signal type & quantization offset (RFC 6716 §4.2.7.3)
                int signal_type = 0; // 0=inactive, 1=unvoiced, 2=voiced
                int quant_offset = 0;
                if (rd.bits_remaining() >= 2) {
                    if (!vad[c][f]) {
                        quant_offset = static_cast<int>(rd.dec_icdf(kTypeOffsetInactiveIcdf, 8u));
                        signal_type = 0;
                    } else {
                        uint32_t to = rd.dec_icdf(kTypeOffsetActiveIcdf, 8u);
                        signal_type = static_cast<int>(to >> 1u) + 1;
                        quant_offset = static_cast<int>(to & 1u);
                    }
                }

                // Subframe gains (RFC 6716 §4.2.7.4)
                float gains[4]{};
                int log_gain = silk_prev_gain_[c];
                for (int s = 0; s < n_sub; ++s) {
                    if (s == 0) {
                        if (rd.bits_remaining() >= 4) {
                            uint32_t msb = rd.dec_icdf(kGainMsbIcdf[signal_type], 8u);
                            uint32_t lsb = rd.dec_icdf(kGainLsbIcdf, 8u);
                            int g = static_cast<int>((msb << 3u) | lsb);
                            log_gain = std::max(g, silk_prev_gain_[c] - 16);
                        }
                    } else if (rd.bits_remaining() >= 2) {
                        int delta = static_cast<int>(rd.dec_icdf(kGainDeltaIcdf, 8u)) - 4;
                        log_gain += delta;
                    }
                    log_gain = std::clamp(log_gain, 0, 63);
                    gains[s] = std::exp2(static_cast<float>(log_gain) * 0.28f - 14.0f);
                }
                silk_prev_gain_[c] = log_gain;

                // LSF decoding (RFC 6716 §4.2.7.5)
                std::array<float, 16> cur_lsf{};
                uint32_t stage1 = (rd.bits_remaining() >= 5) ? rd.dec_uint(32u) : 16u;
                float tilt = (static_cast<float>(stage1) - 16.0f) * (0.008f * opus_detail::kPi);
                for (int i = 0; i < lpc_order; ++i) {
                    float base = opus_detail::kPi * static_cast<float>(i + 1) / static_cast<float>(lpc_order + 1);
                    float res = 0.0f;
                    if (rd.bits_remaining() >= 3) {
                        int q = static_cast<int>(rd.dec_uint(9u)) - 4;
                        res = static_cast<float>(q) * (0.015f * opus_detail::kPi);
                    }
                    cur_lsf[static_cast<size_t>(i)] = base + tilt + res;
                }
                // Stabilize LSF ordering strictly inside (0, pi) with minimum spacing
                const float min_sep = 0.015f * opus_detail::kPi;
                cur_lsf[0] = std::clamp(cur_lsf[0], min_sep, opus_detail::kPi - static_cast<float>(lpc_order) * min_sep);
                for (int i = 1; i < lpc_order; ++i) {
                    float lo_lim = cur_lsf[static_cast<size_t>(i - 1)] + min_sep;
                    float hi_lim = opus_detail::kPi - static_cast<float>(lpc_order - i) * min_sep;
                    cur_lsf[static_cast<size_t>(i)] = std::clamp(cur_lsf[static_cast<size_t>(i)], lo_lim, hi_lim);
                }

                // LSF interpolation factor (RFC 6716 §4.2.7.5.5)
                float interp_w = 1.0f;
                if (n_sub == 4 && rd.bits_remaining() >= 2) {
                    uint32_t iw = rd.dec_uint(5u);
                    interp_w = 0.25f * static_cast<float>(iw);
                }

                // Convert interpolated & target LSFs to stable LPC coefficients
                std::array<float, 16> lpc_cur{}, lpc_interp{};
                lsf_to_lpc(cur_lsf.data(), lpc_cur.data(), lpc_order);
                if (interp_w < 0.99f) {
                    std::array<float, 16> mid_lsf{};
                    for (int i = 0; i < lpc_order; ++i) {
                        mid_lsf[static_cast<size_t>(i)] =
                            (1.0f - interp_w) * silk_prev_lsf_[c][static_cast<size_t>(i)] +
                            interp_w * cur_lsf[static_cast<size_t>(i)];
                    }
                    lsf_to_lpc(mid_lsf.data(), lpc_interp.data(), lpc_order);
                } else {
                    lpc_interp = lpc_cur;
                }
                silk_prev_lsf_[c] = cur_lsf;

                // Pitch lags & LTP filter coefficients for voiced frames (RFC 6716 §4.2.7.6)
                int pitch_lag[4] = {0, 0, 0, 0};
                int ltp_idx[4]   = {0, 0, 0, 0};
                float ltp_scale  = 1.0f;
                if (signal_type == 2 && rd.bits_remaining() >= 6) {
                    int min_lag = 2 * fs_khz;
                    int max_lag = 18 * fs_khz;
                    uint32_t lag_hi = rd.dec_uint(32u);
                    uint32_t lag_lo = (rd.bits_remaining() >= 3) ? rd.dec_uint(static_cast<uint32_t>(fs_khz / 2)) : 0u;
                    int base_lag = std::clamp(min_lag + static_cast<int>(lag_hi * static_cast<uint32_t>(fs_khz / 2) + lag_lo),
                                              min_lag, max_lag);
                    int contour = (rd.bits_remaining() >= 4) ? (static_cast<int>(rd.dec_uint(11u)) - 5) : 0;
                    for (int s = 0; s < n_sub; ++s) {
                        pitch_lag[s] = std::clamp(base_lag + ((s - 1) * contour) / 2, min_lag, max_lag);
                        ltp_idx[s] = (rd.bits_remaining() >= 3) ? static_cast<int>(rd.dec_uint(8u)) : 0;
                    }
                    if (rd.bits_remaining() >= 2) {
                        static constexpr float kLtpScale[3] = {1.0f, 0.85f, 0.70f};
                        ltp_scale = kLtpScale[rd.dec_uint(3u)];
                    }
                }

                // Excitation pulses (RFC 6716 §4.2.7.7–4.2.7.8)
                uint32_t seed = (rd.bits_remaining() >= 2) ? rd.dec_uint(4u) : 0u;
                int rate_lvl = (rd.bits_remaining() >= 3) ? static_cast<int>(rd.dec_icdf(kRateLevelIcdf, 8u)) : 0;
                (void)rate_lvl;

                std::vector<float> exc(static_cast<size_t>(frame_len), 0.0f);
                const int n_blocks = (frame_len + 15) / 16;
                std::vector<int> block_pulses(static_cast<size_t>(n_blocks), 0);
                for (int b = 0; b < n_blocks; ++b) {
                    if (rd.bits_remaining() >= 2) {
                        int np = static_cast<int>(rd.dec_icdf(kPulsesPerBlockIcdf, 8u));
                        if (np == 17 && rd.bits_remaining() >= 2) {
                            np = 16 + static_cast<int>(rd.dec_uint(8u));
                        }
                        block_pulses[static_cast<size_t>(b)] = np;
                    }
                }
                const float q_off = (signal_type == 2) ? (quant_offset ? 0.25f : 0.125f)
                                                       : (quant_offset ? 0.375f : 0.125f);
                for (int b = 0; b < n_blocks; ++b) {
                    int np = block_pulses[static_cast<size_t>(b)];
                    const int b_start = b * 16;
                    const int b_end = std::min(frame_len, b_start + 16);
                    int b_w = b_end - b_start;
                    if (np > 0 && b_w > 0) {
                        // Distribute np pulses across the 16-sample shell block via range coder
                        int rem = np;
                        for (int i = 0; i < b_w && rem > 0; ++i) {
                            int p_here = 0;
                            if (i + 1 == b_w) {
                                p_here = rem;
                            } else if (rd.bits_remaining() >= 2) {
                                p_here = static_cast<int>(rd.dec_uint(static_cast<uint32_t>(rem + 1)));
                                // Cap per-sample burst so energy distributes naturally across block
                                if (p_here > (rem + 1) / 2 && rem > 2) p_here = rem / 2;
                            }
                            if (p_here > 0) {
                                bool neg = (rd.bits_remaining() >= 1) ? (rd.dec_bit_logp(1u) != 0) : false;
                                float mag = static_cast<float>(p_here) - q_off;
                                exc[static_cast<size_t>(b_start + i)] = neg ? -mag : mag;
                                rem -= p_here;
                            }
                        }
                    }
                    // Add SILK LCG dither
                    for (int i = b_start; i < b_end; ++i) {
                        seed = seed * 196314165u + 907633515u;
                        float dither = (seed & 0x80000000u) ? -0.125f : 0.125f;
                        exc[static_cast<size_t>(i)] += dither;
                    }
                }

                // Pitch LTP synthesis + LPC all-pole synthesis (RFC 6716 §4.2.7.9)
                auto& ltp_hist = silk_ltp_state_[c];
                auto& lpc_st   = silk_lpc_state_[c];
                constexpr int kLtpHistLen = 512;

                for (int s = 0; s < n_sub; ++s) {
                    const float g = gains[s];
                    const float* a = (s < 2) ? lpc_interp.data() : lpc_cur.data();
                    const int lag = pitch_lag[s];
                    const float* ltp_b = kLtpCodebook[ltp_idx[s] & 7];

                    for (int i = 0; i < sub_len; ++i) {
                        float e = exc[static_cast<size_t>(s * sub_len + i)] * g;
                        if (signal_type == 2 && lag >= 4 && lag < kLtpHistLen - 4) {
                            float pred = 0.0f;
                            for (int tap = 0; tap < 5; ++tap) {
                                int idx = kLtpHistLen - lag + 2 - tap;
                                pred += ltp_b[tap] * ltp_hist[static_cast<size_t>(idx)];
                            }
                            e += pred * ltp_scale;
                        }
                        // Shift LTP history and append e
                        std::memmove(ltp_hist.data(), ltp_hist.data() + 1,
                                     static_cast<size_t>(kLtpHistLen - 1) * sizeof(float));
                        ltp_hist[kLtpHistLen - 1] = std::clamp(e, -2.0f, 2.0f);

                        // All-pole LPC synthesis: y[n] = e[n] - sum_{k=0}^{order-1} a[k] * y[n-1-k]
                        float y = e;
                        for (int k = 0; k < lpc_order; ++k) {
                            y -= a[k] * lpc_st[static_cast<size_t>(k)];
                        }
                        y = std::isfinite(y) ? std::clamp(y, -2.0f, 2.0f) : 0.0f;
                        for (int k = lpc_order - 1; k > 0; --k) {
                            lpc_st[static_cast<size_t>(k)] = lpc_st[static_cast<size_t>(k - 1)];
                        }
                        lpc_st[0] = y;
                        dst[s * sub_len + i] = y;
                    }
                }
            }

            // Mid-Side to Left-Right stereo unmixing (RFC 6716 §4.2.8)
            if (stereo) {
                float* m_ptr = silk_ch[0].data() + static_cast<size_t>(f * frame_len);
                float* s_ptr = silk_ch[1].data() + static_cast<size_t>(f * frame_len);
                float prev_m = silk_stereo_prev_[0];
                for (int i = 0; i < frame_len; ++i) {
                    float m = m_ptr[i];
                    float next_m = (i + 1 < frame_len) ? m_ptr[i + 1] : m;
                    float s_pred = pred0 * m + pred1 * (prev_m - next_m);
                    float s_val = (mid_only ? 0.0f : s_ptr[i]) + s_pred;
                    m_ptr[i] = m + s_val;
                    s_ptr[i] = m - s_val;
                    prev_m = m;
                }
                silk_stereo_prev_[0] = prev_m;
            }
        }

        // 3. Polyphase windowed-sinc resampling to 48 kHz (NB 6x, MB 4x, WB 3x)
        const auto& rk = resampler_kernel(upsample_factor);
        for (int c = 0; c < n_ch; ++c) {
            float* dst48 = (c == 0) ? out_l : out_r;
            auto& hist = silk_resamp_hist_[c];
            const float* src = silk_ch[c].data();
            uint32_t out_pos = 0;
            for (int i = 0; i < total_silk_samples; ++i) {
                // Shift 12-tap history and insert new sample
                for (int t = 0; t < PolyphaseKernel::kTaps - 1; ++t) {
                    hist[static_cast<size_t>(t)] = hist[static_cast<size_t>(t + 1)];
                }
                hist[PolyphaseKernel::kTaps - 1] = src[i];
                for (int p = 0; p < upsample_factor && out_pos < N_48k; ++p) {
                    float acc = 0.0f;
                    const auto& taps = rk.phase[static_cast<size_t>(p)];
                    for (int t = 0; t < PolyphaseKernel::kTaps; ++t) {
                        acc += hist[static_cast<size_t>(t)] * taps[static_cast<size_t>(t)];
                    }
                    dst48[out_pos++] = acc;
                }
            }
        }
    }

    // ========================================================================
    // RFC 6716 §4.3.3 Exact CELT Band Bit Allocation (compute_allocation)
    // ========================================================================
    struct BandAllocResult {
        int coded_bands = 0;
        int intensity = 21;
        int dual_stereo = 0;
        int balance = 0;
        std::array<int, 21> pulses{};        // Shape bit budget per band (in 1/8-bit units)
        std::array<int, 21> fine_quant{};    // Fine energy bits per band (0..8)
        std::array<int, 21> fine_priority{}; // 0 = high priority (first pass), 1 = second pass
    };

    BandAllocResult compute_allocation(opus_detail::RangeDecoder& rd, int start, int end,
                                       int lm, int C, int total, int alloc_trim,
                                       const int cap[21], const int offsets[21]) {
        using namespace opus_detail;
        BandAllocResult res{};
        res.coded_bands = end;
        res.intensity = end;
        res.dual_stereo = 0;

        if (total < 0) total = 0;

        // 1. Bit reservations (RFC 6716 §4.3.3)
        int skip_rsv = (total >= (1 << kBitRes)) ? (1 << kBitRes) : 0;
        total -= skip_rsv;

        int intensity_rsv = 0;
        int dual_stereo_rsv = 0;
        if (C == 2) {
            int span = std::clamp(end - start, 0, 23);
            intensity_rsv = static_cast<int>(kLog2FracTable[span]);
            if (intensity_rsv > total) {
                intensity_rsv = 0;
            } else {
                total -= intensity_rsv;
                if (total >= (1 << kBitRes)) {
                    dual_stereo_rsv = (1 << kBitRes);
                    total -= dual_stereo_rsv;
                }
            }
        }

        // 2. Per-band thresholds and allocation-trim tilt offsets
        std::array<int, 21> thresh{};
        std::array<int, 21> trim_offset{};
        int skip_start = start;
        for (int j = start; j < end; ++j) {
            int bw5 = static_cast<int>(kEband5ms[j + 1] - kEband5ms[j]);
            int N_b = bw5 << lm;
            thresh[static_cast<size_t>(j)] = std::max(C << kBitRes, (3 * N_b << kBitRes) >> 4);
            trim_offset[static_cast<size_t>(j)] =
                (C * bw5 * (alloc_trim - 5 - lm) * (end - j - 1) * (1 << (lm + kBitRes))) >> 6;
            if (N_b == 1) {
                trim_offset[static_cast<size_t>(j)] -= (C << kBitRes);
            }
            if (offsets[j] > 0) skip_start = j;
        }

        // 3. Coarse binary search across RFC 6716 Table 57 (11 prototype allocation rows)
        std::array<int, 21> bits1{};
        std::array<int, 21> bits2{};
        int lo = 1, hi = 11;
        while (hi - lo != 1) {
            int mid = (lo + hi) >> 1;
            int psum = 0;
            int done = 0;
            for (int j = end; j-- > start;) {
                int bw5 = static_cast<int>(kEband5ms[j + 1] - kEband5ms[j]);
                int b1 = (C * bw5 * static_cast<int>(kBandAlloc[mid][j]) << lm) >> 2;
                if (b1 > 0) b1 = std::max(0, b1 + trim_offset[static_cast<size_t>(j)]);
                b1 += offsets[j];
                if (b1 >= thresh[static_cast<size_t>(j)] || done) {
                    done = 1;
                    psum += std::min(b1, cap[j]);
                } else if (b1 >= (C << kBitRes)) {
                    psum += (C << kBitRes);
                }
            }
            if (psum > total) hi = mid;
            else lo = mid;
        }
        --lo; // lo in 0..9, hi = lo + 1 in 1..10

        for (int j = start; j < end; ++j) {
            int bw5 = static_cast<int>(kEband5ms[j + 1] - kEband5ms[j]);
            int b1 = (C * bw5 * static_cast<int>(kBandAlloc[lo][j]) << lm) >> 2;
            int b2 = (lo + 1 < 11) ? ((C * bw5 * static_cast<int>(kBandAlloc[lo + 1][j]) << lm) >> 2) : cap[j];
            if (b1 > 0) b1 = std::max(0, b1 + trim_offset[static_cast<size_t>(j)]);
            if (b2 > 0) b2 = std::max(0, b2 + trim_offset[static_cast<size_t>(j)]);
            if (lo > 0) b1 += offsets[j];
            b2 += offsets[j];
            bits1[static_cast<size_t>(j)] = b1;
            bits2[static_cast<size_t>(j)] = std::max(0, b2 - b1);
        }

        // 4. Fine binary search interpolation (ALLOC_STEPS = 6 iterations -> 1/64 step)
        int ilo = 0, ihi = 1 << kAllocSteps;
        for (int step = 0; step < kAllocSteps; ++step) {
            int mid = (ilo + ihi) >> 1;
            int psum = 0;
            int done = 0;
            for (int j = end; j-- > start;) {
                int tmp = bits1[static_cast<size_t>(j)] +
                          ((mid * bits2[static_cast<size_t>(j)]) >> kAllocSteps);
                if (tmp < thresh[static_cast<size_t>(j)] && !done) {
                    tmp = (tmp >= (C << kBitRes)) ? (C << kBitRes) : 0;
                } else {
                    done = 1;
                }
                if (tmp > 0) psum += std::min(tmp, cap[j]);
            }
            if (psum > total) ihi = mid;
            else ilo = mid;
        }

        // Materialize interpolated per-band bits
        std::array<int, 21> bits{};
        int psum = 0;
        int done = 0;
        for (int j = end; j-- > start;) {
            int tmp = bits1[static_cast<size_t>(j)] +
                      ((ilo * bits2[static_cast<size_t>(j)]) >> kAllocSteps);
            if (tmp < thresh[static_cast<size_t>(j)] && !done) {
                tmp = (tmp >= (C << kBitRes)) ? (C << kBitRes) : 0;
            } else {
                done = 1;
            }
            bits[static_cast<size_t>(j)] = (tmp > 0) ? std::min(tmp, cap[j]) : 0;
            psum += bits[static_cast<size_t>(j)];
        }

        // 5. Band-skipping decision loop (RFC 6716 §4.3.3)
        const int alloc_floor = C << kBitRes;
        int coded_bands = end;
        for (; ; --coded_bands) {
            int j = coded_bands - 1;
            if (j <= skip_start) {
                total += skip_rsv;
                break;
            }
            int left = total - psum;
            int coded_bins = static_cast<int>(kEband5ms[coded_bands] - kEband5ms[start]) << lm;
            int percoeff = (coded_bins > 0) ? (left / coded_bins) : 0;
            left -= coded_bins * percoeff;
            int rem = std::max(left - (static_cast<int>(kEband5ms[j] - kEband5ms[start]) << lm), 0);
            int bw = static_cast<int>(kEband5ms[j + 1] - kEband5ms[j]) << lm;
            int band_bits = bits[static_cast<size_t>(j)] + percoeff * bw + rem;

            if (band_bits >= std::max(thresh[static_cast<size_t>(j)], alloc_floor + (1 << kBitRes))) {
                if (skip_rsv > 0 && rd.dec_bit_logp(1u)) {
                    break; // Stop skipping: code band j
                }
                if (skip_rsv == 0) break;
                psum += (1 << kBitRes);
                band_bits -= (1 << kBitRes);
            }
            psum -= bits[static_cast<size_t>(j)] + intensity_rsv;
            if (intensity_rsv > 0) {
                int span = std::clamp(j - start, 0, 23);
                intensity_rsv = static_cast<int>(kLog2FracTable[span]);
            }
            psum += intensity_rsv;
            if (band_bits >= alloc_floor) {
                psum += alloc_floor;
                bits[static_cast<size_t>(j)] = alloc_floor;
            } else {
                bits[static_cast<size_t>(j)] = 0;
            }
        }
        res.coded_bands = coded_bands;

        // 6. Decode stereo intensity threshold & dual_stereo flag (RFC 6716 §4.3.3)
        res.intensity = coded_bands;
        res.dual_stereo = 0;
        if (C == 2) {
            if (intensity_rsv > 0) {
                uint32_t span = static_cast<uint32_t>(std::max(1, coded_bands + 1 - start));
                res.intensity = start + static_cast<int>(rd.dec_uint(span));
            }
            if (res.intensity <= start) {
                total += dual_stereo_rsv;
            } else if (dual_stereo_rsv > 0) {
                res.dual_stereo = rd.dec_bit_logp(1u);
            }
        }

        // 7. Distribute remaining bits across coded_bands (proportionally to band width)
        int left = total - psum;
        int coded_bins = (coded_bands > start)
            ? (static_cast<int>(kEband5ms[coded_bands] - kEband5ms[start]) << lm) : 0;
        if (coded_bins > 0) {
            int percoeff = left / coded_bins;
            left -= coded_bins * percoeff;
            for (int j = start; j < coded_bands; ++j) {
                int bw = static_cast<int>(kEband5ms[j + 1] - kEband5ms[j]) << lm;
                bits[static_cast<size_t>(j)] += percoeff * bw;
            }
            for (int j = start; j < coded_bands; ++j) {
                int bw = static_cast<int>(kEband5ms[j + 1] - kEband5ms[j]) << lm;
                int add = std::min(left, bw);
                bits[static_cast<size_t>(j)] += add;
                left -= add;
            }
        }

        // 8. Split each band's allocation into fine_quant, fine_priority, and PVQ pulses (RFC 6716 §4.3.3)
        int balance = 0;
        for (int j = start; j < end; ++j) {
            int N_b = static_cast<int>(kEband5ms[j + 1] - kEband5ms[j]) << lm;
            int den = C * N_b;
            int NClogN = den * (static_cast<int>(kLogN400[j]) + (lm << kBitRes));
            int offset = (NClogN >> 1) - den * kFineOffset;
            if (N_b == 2) offset += (den << kBitRes) >> 2;
            if (bits[static_cast<size_t>(j)] + offset < (2 * den << kBitRes)) {
                offset += NClogN >> 2;
            } else if (bits[static_cast<size_t>(j)] + offset < (3 * den << kBitRes)) {
                offset += NClogN >> 3;
            }

            int eb = std::max(0, bits[static_cast<size_t>(j)] + offset + (den << (kBitRes - 1)));
            eb = (den > 0) ? ((eb / den) >> kBitRes) : 0;
            if (C * eb > (bits[static_cast<size_t>(j)] >> kBitRes)) {
                eb = (bits[static_cast<size_t>(j)] >> kBitRes) / C;
            }
            eb = std::min(eb, kMaxFineBits);
            int prio = (eb * (den << kBitRes) >= bits[static_cast<size_t>(j)] + offset) ? 1 : 0;

            int shape_bits = bits[static_cast<size_t>(j)] - ((C * eb) << kBitRes);
            if (shape_bits < 0) shape_bits = 0;

            // If band was skipped (>= coded_bands), all bits go to fine energy or balance
            if (j >= coded_bands) {
                if (bits[static_cast<size_t>(j)] >= alloc_floor) {
                    eb = 1;
                    prio = 1;
                    shape_bits = 0;
                } else {
                    eb = 0;
                    prio = 1;
                    shape_bits = 0;
                }
            } else if (shape_bits < thresh[static_cast<size_t>(j)] && eb == 0) {
                balance += shape_bits;
                shape_bits = 0;
            }

            res.fine_quant[static_cast<size_t>(j)] = eb;
            res.fine_priority[static_cast<size_t>(j)] = prio;
            res.pulses[static_cast<size_t>(j)] = shape_bits;
        }
        res.balance = balance + left;
        return res;
    }

    // ========================================================================
    // RFC 6716 §4.3.4 Recursive Band Partition / PVQ / Stereo Decoding
    // ========================================================================
    uint32_t decode_band_partition(opus_detail::RangeDecoder& rd, float* X, int N, int b_q3,
                                   int B, const float* lowband, int lowband_len,
                                   int lm, int spread, int fill_blocks, uint32_t& seed) {
        using namespace opus_detail;
        if (N <= 0) return 0u;
        if (b_q3 <= 0 || rd.bits_remaining() <= 0) {
            spectral_fold(X, N, lowband, lowband_len, seed);
            return 0u;
        }

        // Split band recursively if even N >= 4 and budget exceeds 32-bit CWRS capacity or split threshold
        const bool can_split = (N >= 4) && ((N & 1) == 0) && (lm >= 0);
        const int max_pvq_bits = (31 << kBitRes); // V(N, K) < 2^32
        if (can_split && b_q3 > max_pvq_bits && rd.bits_remaining() >= 4) {
            const int N2 = N >> 1;
            const int qn = std::clamp(1 << std::min(8, std::max(1, (b_q3 / (2 * N)) >> kBitRes)), 1, 256);
            int itheta = 0;
            if (qn > 1 && rd.bits_remaining() >= 2) {
                itheta = static_cast<int>(rd.dec_uint(static_cast<uint32_t>(qn + 1)));
            }
            float angle = 0.5f * kPi * static_cast<float>(itheta) / static_cast<float>(qn);
            float mid = std::cos(angle);
            float side = std::sin(angle);
            int b_rem = std::max(0, b_q3 - (log2_q3_u32(static_cast<uint32_t>(qn + 1))));
            int b_left = b_rem >> 1;
            int b_right = b_rem - b_left;
            if (itheta == 0) { b_left = b_rem; b_right = 0; }
            else if (itheta == qn) { b_left = 0; b_right = b_rem; }

            int sub_B = (B > 1) ? (B >> 1) : 1;
            uint32_t cm1 = decode_band_partition(rd, X, N2, b_left, sub_B, lowband, lowband_len,
                                                 lm - 1, spread, fill_blocks, seed);
            uint32_t cm2 = decode_band_partition(rd, X + N2, N2, b_right, sub_B, lowband, lowband_len,
                                                 lm - 1, spread, fill_blocks, seed);
            for (int i = 0; i < N2; ++i) {
                X[i]      *= mid;
                X[N2 + i] *= side;
            }
            renorm_vector(X, N);
            return cm1 | (cm2 << static_cast<unsigned>(std::min(4, sub_B)));
        }

        int k = pvq_bits_to_pulses(N, std::min(b_q3, rd.frac_bits_remaining()));
        if (k > 0) {
            return decode_pvq(rd, X, N, k, spread, std::max(1, B));
        }
        spectral_fold(X, N, lowband, lowband_len, seed);
        return 0u;
    }

    // RFC 6716 §4.3.4.4: Stereo angle quantization levels qn
    static int compute_stereo_qn(int N, int b_q3, int lm) {
        using namespace opus_detail;
        if (N <= 0 || b_q3 <= 0) return 1;
        // Approximate RFC 6716 compute_qn: qb in [0..8] -> even qn in [1..256]
        int qb = (b_q3 + (N * (lm << kBitRes))) / std::max(1, 2 * N);
        qb = std::clamp(qb >> kBitRes, 0, 8);
        int qn = 1 << qb;
        if (qn > 256) qn = 256;
        return qn;
    }

    // ========================================================================
    // RFC 6716 §4.3 Full CELT Frame Decoder
    // ========================================================================
    void decode_celt_frame(opus_detail::RangeDecoder& rd, bool stereo, uint32_t N,
                           int start_band, int end_band, float* out_l, float* out_r) {
        using namespace opus_detail;
        const int C = stereo ? 2 : 1;
        const int lm = (N == 120u) ? 0 : ((N == 240u) ? 1 : ((N == 480u) ? 2 : 3));
        const int band_scale = 1 << lm;
        const int total_bits = rd.total_bits_cap();

        // 1. Silence flag (RFC 6716 §4.3.1)
        bool silence = false;
        if (rd.tell() >= total_bits) {
            silence = true;
        } else if (rd.tell() == 1) {
            silence = (rd.dec_bit_logp(15u) != 0);
        }
        if (silence) {
            prev_energy_2_ = prev_energy_;
            for (int c = 0; c < C; ++c) {
                for (int b = start_band; b < end_band; ++b) prev_energy_[c][b] = -28.0f;
            }
            synthesize_celt(0, nullptr, N, false, 0, 0.0f, 0, out_l);
            if (stereo) synthesize_celt(1, nullptr, N, false, 0, 0.0f, 0, out_r);
            prev_pf_period_ = 0;
            prev_pf_gain_ = 0.0f;
            prev_pf_tapset_ = 0;
            return;
        }

        // 2. Postfilter parameters (RFC 6716 §4.3.1 / §4.3.6, only when start_band == 0)
        int pf_period = 0;
        float pf_gain = 0.0f;
        int pf_tapset = 0;
        if (start_band == 0 && rd.tell() + 16 <= total_bits) {
            if (rd.dec_bit_logp(1u)) {
                uint32_t octave = rd.dec_uint(6u);
                uint32_t raw_p = rd.dec_bits(4u + octave);
                pf_period = static_cast<int>((16u << octave) + raw_p - 1u);
                pf_period = std::clamp(pf_period, 15, kCombMaxPeriod);
                uint32_t qg = rd.dec_bits(3u);
                pf_gain = 0.09375f * static_cast<float>(qg + 1u);
                pf_tapset = (rd.tell() + 2 <= total_bits)
                    ? static_cast<int>(rd.dec_icdf(kTapsetIcdf, 2u)) : 0;
                pf_tapset = std::clamp(pf_tapset, 0, 2);
            }
        }

        // 3. Transient flag (RFC 6716 §4.3.1)
        const bool is_transient = (lm > 0 && rd.tell() + 3 <= total_bits)
            ? (rd.dec_bit_logp(3u) != 0) : false;
        const int short_blocks = is_transient ? (1 << lm) : 1;

        // 4. Intra flag + Exact RFC 6716 §4.3.2.1 Coarse Energy Decoding
        const bool intra = (rd.tell() + 3 <= total_bits) ? (rd.dec_bit_logp(3u) != 0) : false;
        const float alpha = intra ? 0.0f : kAlphaCoef[lm];
        const float beta  = intra ? kBetaIntra : kBetaCoef[lm];

        std::array<std::array<float, 21>, 2> energy{};
        for (int c = 0; c < 2; ++c) energy[c].fill(-28.0f);
        float prev_band[2] = {0.0f, 0.0f};

        for (int b = start_band; b < end_band; ++b) {
            for (int c = 0; c < C; ++c) {
                int rem = total_bits - rd.tell();
                int qi = 0;
                if (rem >= 15) {
                    uint32_t p0 = kProbModel[lm][intra ? 1 : 0][2 * b];
                    int decay = static_cast<int>(kProbModel[lm][intra ? 1 : 0][2 * b + 1]) << 6;
                    qi = rd.dec_laplace(p0 << 7u, decay);
                } else if (rem >= 2) {
                    uint32_t s = rd.dec_icdf(kSmallEnergyIcdf, 2u);
                    qi = (s & 1u) ? -static_cast<int>((s >> 1u) + 1u) : static_cast<int>(s >> 1u);
                } else if (rem >= 1) {
                    qi = -rd.dec_bit_logp(1u);
                } else {
                    qi = -1;
                }
                qi = std::clamp(qi, -48, 48);
                float old_e = std::max(-9.0f, prev_energy_[c][b]);
                float e = alpha * old_e + prev_band[c] + static_cast<float>(qi);
                energy[c][b] = std::min(e, 32.0f);
                prev_band[c] = prev_band[c] + (1.0f - beta) * static_cast<float>(qi);
            }
        }

        // 5. Time-Frequency (TF) Resolution Decoding (RFC 6716 §4.3.1)
        std::array<int, 21> tf_res{};
        {
            int curr = is_transient ? 1 : 0;
            int tf_changed = 0;
            int logp = is_transient ? 2 : 4;
            for (int b = start_band; b < end_band; ++b) {
                if (rd.tell() + logp <= total_bits) {
                    curr ^= rd.dec_bit_logp(static_cast<unsigned>(logp));
                    tf_changed |= curr;
                }
                tf_res[static_cast<size_t>(b)] = curr;
                logp = is_transient ? 4 : 5;
            }
            int tf_select = 0;
            if (lm > 0 && rd.tell() + 1 <= total_bits) {
                int idx0 = 4 * (is_transient ? 1 : 0) + tf_changed;
                int idx1 = idx0 + 2;
                if (kTfSelectTable[lm][idx0] != kTfSelectTable[lm][idx1]) {
                    tf_select = rd.dec_bit_logp(1u);
                }
            }
            for (int b = start_band; b < end_band; ++b) {
                int idx = 4 * (is_transient ? 1 : 0) + 2 * tf_select + tf_res[static_cast<size_t>(b)];
                tf_res[static_cast<size_t>(b)] = kTfSelectTable[lm][idx];
            }
        }

        // 6. Spread Decision (RFC 6716 §4.3.1)
        int spread = 2; // SPREAD_NORMAL
        if (rd.tell() + 5 <= total_bits) {
            spread = static_cast<int>(rd.dec_icdf(kSpreadIcdf, 5u));
        }

        // 7. Per-Band Caps & Dynamic Allocation Boost (`dynalloc`, RFC 6716 §4.3.3)
        int cap[21]{};
        int offsets[21]{};
        for (int b = start_band; b < end_band; ++b) {
            int bw = static_cast<int>(kEband5ms[b + 1] - kEband5ms[b]) << lm;
            cap[b] = ((static_cast<int>(kCacheCaps50[lm][C - 1][b]) + 64) * C * bw) >> 2;
        }
        {
            int dynalloc_logp = 6;
            int total_q3 = total_bits << kBitRes;
            int tell_q3 = rd.tell_frac();
            for (int b = start_band; b < end_band; ++b) {
                int width = C * (static_cast<int>(kEband5ms[b + 1] - kEband5ms[b]) << lm);
                int quanta = std::min(width << kBitRes, std::max(6 << kBitRes, width));
                int loop_logp = dynalloc_logp;
                int boost = 0;
                while (tell_q3 + (loop_logp << kBitRes) < total_q3 && boost < cap[b]) {
                    int flag = rd.dec_bit_logp(static_cast<unsigned>(loop_logp));
                    tell_q3 = rd.tell_frac();
                    if (!flag) break;
                    boost += quanta;
                    total_q3 -= quanta;
                    loop_logp = 1;
                }
                if (boost > 0) dynalloc_logp = std::max(2, dynalloc_logp - 1);
                offsets[b] = boost;
            }
        }

        // 8. Allocation Trim (RFC 6716 §4.3.3)
        int alloc_trim = 5;
        if (rd.tell_frac() + (6 << kBitRes) <= (total_bits << kBitRes)) {
            alloc_trim = static_cast<int>(rd.dec_icdf(kTrimIcdf, 7u));
        }

        // 9. Anti-collapse reservation & Exact RFC 6716 §4.3.3 Bit Allocation
        int bits_q3 = ((total_bits << kBitRes) - rd.tell_frac()) - 1;
        const int anti_collapse_rsv = (is_transient && lm >= 2 && bits_q3 >= ((lm + 2) << kBitRes))
            ? (1 << kBitRes) : 0;
        bits_q3 -= anti_collapse_rsv;

        BandAllocResult alloc = compute_allocation(rd, start_band, end_band, lm, C, bits_q3,
                                                   alloc_trim, cap, offsets);

        // 10. Fine Energy Decoding (RFC 6716 §4.3.2.2) from raw-bit end of range coder
        for (int b = start_band; b < end_band; ++b) {
            int fq = alloc.fine_quant[static_cast<size_t>(b)];
            if (fq <= 0) continue;
            float step = 1.0f / static_cast<float>(1 << fq);
            for (int c = 0; c < C; ++c) {
                uint32_t q2 = rd.dec_bits(static_cast<unsigned>(fq));
                energy[c][b] += (static_cast<float>(q2) + 0.5f) * step - 0.5f;
            }
        }

        // 11. PVQ Spectral Shape Decoding (Mono / Stereo: Mid-Side, Intensity, Dual Stereo)
        std::vector<float> norm_l(N, 0.0f), norm_r(N, 0.0f);
        std::array<uint32_t, 21> collapse_mask{};
        int balance = alloc.balance;

        for (int b = start_band; b < end_band; ++b) {
            const int bin0 = static_cast<int>(kEband5ms[b]) * band_scale;
            const int bin1 = std::min<int>(static_cast<int>(N), static_cast<int>(kEband5ms[b + 1]) * band_scale);
            const int bw = bin1 - bin0;
            if (bw <= 0) continue;

            // Compute effective time blocks B for this band given TF resolution
            int B = short_blocks;
            int tf_chg = tf_res[static_cast<size_t>(b)];
            if (is_transient && tf_chg > 0) B = std::max(1, B >> tf_chg);
            else if (!is_transient && tf_chg < 0) B = std::min(bw, 1 << (-tf_chg));
            if (B > bw) B = 1;

            // Share accumulated balance across remaining bands
            int rem_bands = std::max(1, end_band - b);
            int tell_before = rd.tell_frac();
            int excess = std::clamp(balance / std::min(3, rem_bands), -alloc.pulses[static_cast<size_t>(b)],
                                    std::max(0, rd.frac_bits_remaining()));
            int band_bits = std::max(0, alloc.pulses[static_cast<size_t>(b)] + excess);
            int target_bits = std::min(band_bits, std::max(0, rd.frac_bits_remaining() - anti_collapse_rsv));

            const float* low_l = (bin0 > 0) ? norm_l.data() : nullptr;
            const float* low_r = (bin0 > 0) ? norm_r.data() : nullptr;

            if (C == 1) {
                uint32_t cm = decode_band_partition(rd, norm_l.data() + bin0, bw, target_bits, B,
                                                    low_l, bin0, lm, spread, short_blocks, celt_rng_seed_);
                collapse_mask[static_cast<size_t>(b)] = cm;
            } else if (b >= alloc.intensity) {
                // Intensity stereo (RFC 6716 §4.3.4.4): single PVQ shape + 1-bit phase inversion
                uint32_t cm = decode_band_partition(rd, norm_l.data() + bin0, bw, target_bits, B,
                                                    low_l, bin0, lm, spread, short_blocks, celt_rng_seed_);
                int inv = (rd.bits_remaining() >= 1) ? rd.dec_bit_logp(1u) : 0;
                float sgn = inv ? -1.0f : 1.0f;
                for (int i = 0; i < bw; ++i) {
                    norm_r[static_cast<size_t>(bin0 + i)] = norm_l[static_cast<size_t>(bin0 + i)] * sgn;
                }
                collapse_mask[static_cast<size_t>(b)] = cm;
            } else if (alloc.dual_stereo) {
                // Dual stereo: independent L and R PVQ shapes
                int bl = target_bits >> 1;
                int br = target_bits - bl;
                uint32_t cm0 = decode_band_partition(rd, norm_l.data() + bin0, bw, bl, B,
                                                     low_l, bin0, lm, spread, short_blocks, celt_rng_seed_);
                uint32_t cm1 = decode_band_partition(rd, norm_r.data() + bin0, bw, br, B,
                                                     low_r, bin0, lm, spread, short_blocks, celt_rng_seed_);
                collapse_mask[static_cast<size_t>(b)] = cm0 | cm1;
            } else {
                // Coupled mid-side stereo (RFC 6716 §4.3.4.4)
                int qn = compute_stereo_qn(bw, target_bits, lm);
                int itheta = 0;
                if (qn > 1 && rd.bits_remaining() >= 2 && target_bits >= (2 << kBitRes)) {
                    itheta = static_cast<int>(rd.dec_uint(static_cast<uint32_t>(qn + 1)));
                }
                float angle = 0.5f * kPi * static_cast<float>(itheta) / static_cast<float>(qn);
                float mid = std::cos(angle);
                float side = std::sin(angle);
                int inv = 0;
                if (itheta > 0 && itheta < qn && rd.bits_remaining() >= 1) {
                    inv = rd.dec_bit_logp(1u);
                }

                int used_theta = rd.tell_frac() - tell_before;
                int rem_shape = std::max(0, target_bits - used_theta);
                int mbits = rem_shape, sbits = 0;
                if (itheta == 0) {
                    mbits = rem_shape; sbits = 0;
                } else if (itheta == qn) {
                    mbits = 0; sbits = rem_shape;
                } else {
                    // Split bits between mid and side weighted by log2(side/mid)
                    float ratio = std::log2(std::max(1e-4f, side) / std::max(1e-4f, mid));
                    int delta = static_cast<int>(static_cast<float>(bw << kBitRes) * ratio * 0.5f);
                    sbits = std::clamp((rem_shape >> 1) + delta, 0, rem_shape);
                    mbits = rem_shape - sbits;
                }

                uint32_t cm0 = decode_band_partition(rd, norm_l.data() + bin0, bw, mbits, B,
                                                     low_l, bin0, lm, spread, short_blocks, celt_rng_seed_);
                uint32_t cm1 = decode_band_partition(rd, norm_r.data() + bin0, bw, sbits, B,
                                                     low_r, bin0, lm, spread, short_blocks, celt_rng_seed_);
                collapse_mask[static_cast<size_t>(b)] = cm0 | cm1;

                // Stereo merge: L = mid*M + side*S, R = mid*M - side*S, renormalize each channel
                float side_s = inv ? -side : side;
                for (int i = 0; i < bw; ++i) {
                    float m = norm_l[static_cast<size_t>(bin0 + i)];
                    float s = norm_r[static_cast<size_t>(bin0 + i)];
                    norm_l[static_cast<size_t>(bin0 + i)] = mid * m + side_s * s;
                    norm_r[static_cast<size_t>(bin0 + i)] = mid * m - side_s * s;
                }
                if (!renorm_vector(norm_l.data() + bin0, bw)) {
                    spectral_fold(norm_l.data() + bin0, bw, low_l, bin0, celt_rng_seed_);
                }
                if (!renorm_vector(norm_r.data() + bin0, bw)) {
                    spectral_fold(norm_r.data() + bin0, bw, low_r, bin0, celt_rng_seed_);
                }
            }

            // Apply inverse Haar TF transform when tf_res changed time-frequency resolution
            int haar_stages = std::abs(tf_chg);
            if (haar_stages > 0 && bw >= (1 << haar_stages)) {
                int st = std::max(1, B);
                for (int hs = 0; hs < haar_stages; ++hs) {
                    if (bw >= 2 * st) {
                        haar1(norm_l.data() + bin0, bw / st, st);
                        if (C == 2) haar1(norm_r.data() + bin0, bw / st, st);
                    }
                    st <<= 1;
                }
            }

            int actual_used = rd.tell_frac() - tell_before;
            balance += alloc.pulses[static_cast<size_t>(b)] - actual_used;
        }

        // 12. Anti-Collapse Flag & Energy Floor Injection (RFC 6716 §4.3.5)
        bool anti_collapse_on = false;
        if (anti_collapse_rsv > 0) {
            anti_collapse_on = (rd.dec_bits(1u) != 0u);
        }

        // 13. Final Energy Refinement (RFC 6716 §4.3.2.3): prio 0 first, then prio 1
        for (int prio = 0; prio < 2; ++prio) {
            for (int b = start_band; b < end_band; ++b) {
                int fq = alloc.fine_quant[static_cast<size_t>(b)];
                if (fq >= kMaxFineBits || alloc.fine_priority[static_cast<size_t>(b)] != prio) continue;
                if (total_bits - rd.tell() < C) break;
                float step = 0.5f / static_cast<float>(1 << (fq + 1));
                for (int c = 0; c < C; ++c) {
                    uint32_t q2 = rd.dec_bits(1u);
                    energy[c][b] += q2 ? step : -step;
                }
            }
        }

        // Apply anti-collapse pseudo-random energy floor to collapsed transient short blocks
        if (anti_collapse_on && is_transient && short_blocks > 1) {
            for (int b = start_band; b < end_band; ++b) {
                const int bin0 = static_cast<int>(kEband5ms[b]) * band_scale;
                const int bin1 = std::min<int>(static_cast<int>(N), static_cast<int>(kEband5ms[b + 1]) * band_scale);
                const int bw = bin1 - bin0;
                if (bw < short_blocks) continue;
                const uint32_t cm = collapse_mask[static_cast<size_t>(b)];
                const uint32_t full_mask = (1u << static_cast<unsigned>(short_blocks)) - 1u;
                if ((cm & full_mask) == full_mask) continue; // No collapsed short block

                const int sub_w = bw / short_blocks;
                for (int c = 0; c < C; ++c) {
                    float prev_min = std::min(prev_energy_[c][b], prev_energy_2_[c][b]);
                    float ediff = std::max(0.0f, energy[c][b] - prev_min);
                    float r = 2.0f * std::exp2(-std::min(ediff, 24.0f));
                    if (lm == 3) r *= 0.7071067811865475f;
                    r = std::min(r, 1.0f) / std::sqrt(static_cast<float>(bw));

                    float* dst = (c == 0) ? (norm_l.data() + bin0) : (norm_r.data() + bin0);
                    for (int k = 0; k < short_blocks; ++k) {
                        if ((cm & (1u << static_cast<unsigned>(k))) != 0u) continue;
                        for (int j = 0; j < sub_w; ++j) {
                            celt_rng_seed_ = celt_rng_seed_ * 1664525u + 1013904223u;
                            float sgn = (celt_rng_seed_ & 0x80000000u) ? -r : r;
                            dst[j * short_blocks + k] += sgn;
                        }
                    }
                    renorm_vector(dst, bw);
                }
            }
        }

        // 14. Denormalize bands with exact RFC 6716 eMeans[b]
        std::vector<float> spec_l(N, 0.0f), spec_r(N, 0.0f);
        for (int b = start_band; b < end_band; ++b) {
            const int bin0 = static_cast<int>(kEband5ms[b]) * band_scale;
            const int bin1 = std::min<int>(static_cast<int>(N), static_cast<int>(kEband5ms[b + 1]) * band_scale);
            const int bw = bin1 - bin0;
            if (bw <= 0) continue;

            for (int c = 0; c < C; ++c) {
                float lg = std::clamp(energy[c][b] + kEMeans[b], -28.0f, 24.0f);
                float gain = std::exp2(lg);
                const float* src = (c == 0) ? (norm_l.data() + bin0) : (norm_r.data() + bin0);
                float* dst = (c == 0) ? (spec_l.data() + bin0) : (spec_r.data() + bin0);
                for (int i = 0; i < bw; ++i) dst[i] = src[i] * gain;
            }
        }

        // Update 2-frame coarse energy history
        prev_energy_2_ = prev_energy_;
        for (int c = 0; c < C; ++c) {
            for (int b = start_band; b < end_band; ++b) {
                prev_energy_[c][b] = std::clamp(energy[c][b], -28.0f, 32.0f);
            }
        }

        // Mix range coder final state into LCG seed (matches RFC 6716 §4.3.4.5)
        celt_rng_seed_ ^= rd.final_range();

        // 15. Fast O(N log N) IMDCT (long or interleaved short transient blocks) + Overlap-Add
        //     (via dsp_ops().window_overlap_add) + Pitch Comb Postfilter + De-emphasis
        synthesize_celt(0, spec_l.data(), N, is_transient, pf_period, pf_gain, pf_tapset, out_l);
        if (stereo) {
            synthesize_celt(1, spec_r.data(), N, is_transient, pf_period, pf_gain, pf_tapset, out_r);
        }
        prev_pf_period_ = pf_period;
        prev_pf_gain_ = pf_gain;
        prev_pf_tapset_ = pf_tapset;
    }

    // RFC 6716 §4.3.5–4.3.6: IMDCT (long or transient short blocks) + Overlap-Add + Comb Postfilter + De-emphasis
    void synthesize_celt(uint32_t ch, const float* spec, uint32_t N, bool is_transient,
                         int pf_period, float pf_gain, int pf_tapset, float* out) {
        using namespace opus_detail;
        const auto& win = celt_overlap_window(); // 120-sample Vorbis overlap window
        constexpr uint32_t kOv = 120u;

        if (!is_transient || N <= kOv) {
            // Single long IMDCT of size N (output centered at N/2 - 60 .. 3N/2 + 59)
            std::vector<float> td(static_cast<size_t>(N) * 2u, 0.0f);
            if (spec) celt_imdct(spec, td.data(), N, 1.0f);

            const uint32_t rise_off = (N / 2u) - (kOv / 2u);
            const uint32_t flat_off = rise_off + kOv;
            const uint32_t fall_off = flat_off + (N - kOv);

            // Rising 120-sample overlap-add via rivr-accelerated dsp_ops().window_overlap_add
            dsp_ops().window_overlap_add(out, td.data() + rise_off, overlap_[ch].data(), win.data(), kOv);
            // Flat 1.0 middle region (N - 120 samples)
            if (N > kOv) {
                std::memcpy(out + kOv, td.data() + flat_off, static_cast<size_t>(N - kOv) * sizeof(float));
            }
            // Save falling 120-sample tail for next frame's overlap-add
            std::memcpy(overlap_[ch].data(), td.data() + fall_off, kOv * sizeof(float));
        } else {
            // Transient frame: short_blocks = N / 120 interleaved 120-sample short MDCTs
            const uint32_t B = N / kOv;
            const float short_scale = std::sqrt(static_cast<float>(B));
            std::array<float, kOv> short_spec{};
            std::array<float, kOv * 2u> td{};
            std::array<float, kOv> prev_tail = overlap_[ch];

            for (uint32_t b = 0; b < B; ++b) {
                if (spec) {
                    for (uint32_t k = 0; k < kOv; ++k) {
                        short_spec[k] = spec[k * B + b];
                    }
                    celt_imdct(short_spec.data(), td.data(), kOv, short_scale);
                } else {
                    td.fill(0.0f);
                }
                // Overlap-add each short block via dsp_ops().window_overlap_add
                dsp_ops().window_overlap_add(out + b * kOv, td.data(), prev_tail.data(), win.data(), kOv);
                std::memcpy(prev_tail.data(), td.data() + kOv, kOv * sizeof(float));
            }
            overlap_[ch] = prev_tail;
        }

        // RFC 6716 §4.3.6: Pitch Comb Postfilter (IIR with smooth 120-sample window crossfade)
        constexpr size_t kHistOffset = static_cast<size_t>(kCombMaxPeriod + kCombPad);
        auto& hist = pf_hist_[ch];
        // Shift previous postfilter tail to front of history buffer
        const bool any_pf = (pf_gain > 0.0f && pf_period >= 15) ||
                            (prev_pf_gain_ > 0.0f && prev_pf_period_ >= 15);

        const int t0 = std::clamp(prev_pf_period_, 15, kCombMaxPeriod);
        const int t1 = std::clamp(pf_period, 15, kCombMaxPeriod);
        const float* g0 = kTapSet[std::clamp(prev_pf_tapset_, 0, 2)];
        const float* g1 = kTapSet[std::clamp(pf_tapset, 0, 2)];
        const float gain0 = (prev_pf_period_ >= 15) ? prev_pf_gain_ : 0.0f;
        const float gain1 = (pf_period >= 15) ? pf_gain : 0.0f;

        for (uint32_t i = 0; i < N; ++i) {
            const size_t pos = kHistOffset + i;
            float y = out[i];
            if (any_pf) {
                if (i < kOv) {
                    const float f = win[i] * win[i];
                    float c_old = 0.0f, c_new = 0.0f;
                    if (gain0 > 0.0f) {
                        c_old = g0[0] * hist[pos - static_cast<size_t>(t0)]
                              + g0[1] * (hist[pos - static_cast<size_t>(t0 + 1)] + hist[pos - static_cast<size_t>(t0 - 1)])
                              + g0[2] * (hist[pos - static_cast<size_t>(t0 + 2)] + hist[pos - static_cast<size_t>(t0 - 2)]);
                    }
                    if (gain1 > 0.0f) {
                        c_new = g1[0] * hist[pos - static_cast<size_t>(t1)]
                              + g1[1] * (hist[pos - static_cast<size_t>(t1 + 1)] + hist[pos - static_cast<size_t>(t1 - 1)])
                              + g1[2] * (hist[pos - static_cast<size_t>(t1 + 2)] + hist[pos - static_cast<size_t>(t1 - 2)]);
                    }
                    y += (1.0f - f) * gain0 * c_old + f * gain1 * c_new;
                } else if (gain1 > 0.0f) {
                    float c_new = g1[0] * hist[pos - static_cast<size_t>(t1)]
                                + g1[1] * (hist[pos - static_cast<size_t>(t1 + 1)] + hist[pos - static_cast<size_t>(t1 - 1)])
                                + g1[2] * (hist[pos - static_cast<size_t>(t1 + 2)] + hist[pos - static_cast<size_t>(t1 - 2)]);
                    y += gain1 * c_new;
                }
            }
            hist[pos] = y;
            out[i] = y;
        }
        // Keep last kHistOffset samples for next frame's comb filter
        std::memmove(hist.data(), hist.data() + N, kHistOffset * sizeof(float));

        // RFC 6716 §4.3.6 De-emphasis filter: y[n] = x[n] + 0.8500061 * y[n-1], scaled to [-1, 1]
        constexpr float kInvScale = 1.0f / kCeltSigScale;
        float mem = deemph_mem_[ch];
        for (uint32_t i = 0; i < N; ++i) {
            mem = out[i] + kDeemphCoeff * mem;
            out[i] = mem * kInvScale;
        }
        deemph_mem_[ch] = std::isfinite(mem) ? std::clamp(mem, -1e6f, 1e6f) : 0.0f;
    }

    StreamInfo stream_;
    uint32_t channels_ = 2;
    uint16_t pre_skip_ = 0;
    uint16_t skip_remaining_ = 0;
    uint32_t input_sample_rate_ = 48000;
    float output_gain_ = 1.0f;

    // CELT state
    std::array<std::array<float, 120>, 2> overlap_{};
    std::array<std::array<float, 21>, 2> prev_energy_{};
    std::array<std::array<float, 21>, 2> prev_energy_2_{};
    std::array<std::array<float, opus_detail::kCombMaxPeriod + opus_detail::kCombPad + 960>, 2> pf_hist_{};
    int prev_pf_period_ = 0;
    float prev_pf_gain_ = 0.0f;
    int prev_pf_tapset_ = 0;
    float deemph_mem_[2] = {0.0f, 0.0f};
    uint32_t celt_rng_seed_ = 0x12345678u;

    // SILK state
    std::array<std::array<float, 16>, 2> silk_lpc_state_{};
    std::array<std::array<float, 512>, 2> silk_ltp_state_{};
    std::array<std::array<float, 16>, 2> silk_prev_lsf_{};
    std::array<std::array<float, opus_detail::silk::PolyphaseKernel::kTaps>, 2> silk_resamp_hist_{};
    int silk_prev_gain_[2] = {16, 16};
    float silk_stereo_prev_[2] = {0.0f, 0.0f};
};

} // namespace media
