// Native VP9 video decoder (uncompressed/compressed headers, BoolDecoder, 4 frame contexts,
// multi-tile 64x64 SB partition tree, 10 intra modes, token tree + 4x4..32x32 IDCT/IADST,
// single/compound inter MC, 8-slot DPB, in-loop deblocking filter)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "media/jit.h"
#include "media/types.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace media {

namespace vp9_detail {

// VP9 Bitstream Spec §8.6.1: DC & AC dequantization lookup tables (8-bit, qindex 0..255)
inline int16_t dc_qlookup(int q) {
    static constexpr int16_t kDcQ[256] = {
        4,8,8,9,10,11,12,12,13,14,15,16,17,18,19,19,20,21,22,23,24,25,26,26,27,28,29,30,31,32,32,33,
        34,35,36,37,38,38,39,40,41,42,43,43,44,45,46,47,48,48,49,50,51,52,53,53,54,55,56,57,57,58,59,60,
        61,62,62,63,64,65,66,66,67,68,69,70,70,71,72,73,74,74,75,76,77,78,78,79,80,81,81,82,83,84,85,85,
        87,88,90,92,93,95,96,98,99,101,102,104,105,107,108,110,111,113,114,116,117,118,120,121,123,125,127,129,131,134,136,138,
        140,142,144,146,148,150,152,154,156,158,161,164,166,169,172,174,177,180,182,185,187,190,192,195,199,202,205,208,211,214,217,220,
        223,226,230,233,237,240,243,247,250,253,257,261,265,269,272,276,280,284,288,292,296,300,304,309,313,317,322,326,330,335,340,344,
        349,354,359,364,369,374,379,384,389,395,400,406,411,417,423,429,435,441,447,454,461,467,475,482,489,497,505,513,522,530,539,549,
        559,569,579,590,602,614,626,640,654,668,684,700,717,736,755,775,796,819,843,869,896,925,955,988,1022,1058,1098,1139,1184,1232,1282,1336
    };
    return kDcQ[std::clamp(q, 0, 255)];
}

inline int16_t ac_qlookup(int q) {
    static constexpr int16_t kAcQ[256] = {
        4,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31,32,33,34,35,36,37,38,
        39,40,41,42,43,44,45,46,47,48,49,50,51,52,53,54,55,56,57,58,59,60,61,62,63,64,65,66,67,68,69,70,
        71,72,73,74,75,76,77,78,79,80,81,82,83,84,85,86,87,88,89,90,91,92,93,94,95,96,97,98,99,100,101,102,
        104,106,108,110,112,114,116,118,120,122,124,126,128,130,132,134,136,138,140,142,144,146,148,150,152,155,158,161,164,167,170,173,
        176,179,182,185,188,191,194,197,200,203,207,211,215,219,223,227,231,235,239,243,247,251,255,260,265,270,275,280,285,290,295,300,
        305,311,317,323,329,335,341,347,353,359,366,373,380,387,394,401,408,416,424,432,440,448,456,465,474,483,492,501,510,520,530,540,
        550,560,571,582,593,604,615,627,639,651,663,676,689,702,715,729,743,757,771,786,801,816,832,848,864,881,898,915,933,951,969,988,
        1007,1026,1046,1066,1087,1108,1129,1151,1173,1196,1219,1243,1267,1292,1317,1343,1369,1396,1423,1451,1479,1508,1537,1567,1597,1628,1660,1692,1725,1759,1793,1828
    };
    return kAcQ[std::clamp(q, 0, 255)];
}

class BitReader {
public:
    BitReader(const uint8_t* data, size_t len) : data_(data), total_(len * 8u) {}

    size_t bits_left() const { return (pos_ <= total_) ? (total_ - pos_) : 0; }
    size_t byte_pos() const { return (pos_ + 7u) >> 3; }

    uint32_t read(unsigned n) {
        uint32_t v = 0;
        for (unsigned i = 0; i < n; ++i) {
            v <<= 1;
            if (pos_ < total_) {
                v |= (data_[pos_ >> 3] >> (7u - (pos_ & 7u))) & 1u;
                ++pos_;
            }
        }
        return v;
    }

    int32_t read_signed(unsigned n) {
        int32_t v = static_cast<int32_t>(read(n));
        return read(1) ? -v : v;
    }

    // Two's complement signed integer of width n (AV1 su(n))
    int32_t read_su(unsigned n) {
        if (n == 0 || n > 31) return 0;
        uint32_t v = read(n);
        uint32_t sign_mask = 1u << (n - 1u);
        if (v & sign_mask) return static_cast<int32_t>(v) - static_cast<int32_t>(sign_mask << 1);
        return static_cast<int32_t>(v);
    }

    // Non-symmetric unsigned integer in [0, n-1] (AV1 ns(n))
    uint32_t read_ns(uint32_t n) {
        if (n <= 1) return 0;
        unsigned w = 0;
        for (uint32_t t = n; t > 0; t >>= 1) ++w;
        uint32_t m = (1u << w) - n;
        uint32_t v = read(w - 1u);
        if (v < m) return v;
        uint32_t extra = read(1);
        return (v << 1) - m + extra;
    }

    // Unsigned variable-length integer (AV1 uvlc())
    uint32_t read_uvlc() {
        unsigned zeros = 0;
        while (zeros < 32 && read(1) == 0) ++zeros;
        if (zeros >= 32) return 0xFFFFFFFFu;
        return read(zeros) + ((1u << zeros) - 1u);
    }

    void byte_align() { pos_ = (pos_ + 7u) & ~size_t(7); }

private:
    const uint8_t* data_ = nullptr;
    size_t total_ = 0;
    size_t pos_ = 0;
};

// VP9 §9.2 Exact Boolean Arithmetic Decoder
class BoolDecoder {
public:
    BoolDecoder(const uint8_t* data, size_t len, bool consume_marker = false)
        : data_(data), len_(len) {
        range_ = 255;
        value_ = 0;
        if (len_ > 0) value_ = data_[pos_++];
        bits_left_ = 0;
        if (consume_marker && len_ > 0) {
            (void)read_bool(128);
        }
    }

    bool eof() const { return pos_ >= len_ && bits_left_ == 0; }

    int read_bool(uint8_t prob = 128) {
        uint32_t split = 1u + (((range_ - 1u) * prob) >> 8);
        int bit = 0;
        if (value_ >= split) {
            bit = 1;
            value_ -= split;
            range_ -= split;
        } else {
            range_ = split;
        }
        while (range_ < 128u) {
            range_ <<= 1;
            value_ = (value_ << 1) | read_raw_bit();
        }
        return bit;
    }

    uint32_t read_lit(unsigned n) {
        uint32_t v = 0;
        for (unsigned i = 0; i < n; ++i) v = (v << 1) | static_cast<uint32_t>(read_bool(128));
        return v;
    }

    int32_t read_signed(unsigned n) {
        int32_t v = static_cast<int32_t>(read_lit(n));
        return read_bool(128) ? -v : v;
    }

    int read_tree(const int8_t* tree, const uint8_t* probs) {
        int i = 0;
        do {
            i = tree[i + read_bool(probs[i >> 1])];
        } while (i > 0);
        return -i;
    }

private:
    uint32_t read_raw_bit() {
        if (bits_left_ == 0) {
            if (pos_ >= len_) return 0;
            cur_byte_ = data_[pos_++];
            bits_left_ = 8;
        }
        --bits_left_;
        return (cur_byte_ >> bits_left_) & 1u;
    }

    const uint8_t* data_ = nullptr;
    size_t len_ = 0;
    size_t pos_ = 0;
    uint8_t cur_byte_ = 0;
    int bits_left_ = 0;
    uint32_t range_ = 255;
    uint32_t value_ = 0;
};

// VP9 §6.3.2-§6.3.3 Probability Differential Decoding
inline int decode_term_subexp(BoolDecoder& bd) {
    if (bd.read_bool(128) == 0) return static_cast<int>(bd.read_lit(4));
    if (bd.read_bool(128) == 0) return static_cast<int>(bd.read_lit(4)) + 16;
    if (bd.read_bool(128) == 0) return static_cast<int>(bd.read_lit(5)) + 32;
    int v = static_cast<int>(bd.read_lit(7));
    if (v < 65) return v + 64;
    return (v << 1) - 1 + bd.read_bool(128);
}

inline int inv_recenter_nonneg(int v, int m) {
    if (v > 2 * m) return v;
    if (v & 1) return m - ((v + 1) >> 1);
    return m + (v >> 1);
}

inline uint8_t inv_map_table_entry(int delta) {
    static constexpr std::array<uint8_t, 255> kInvMap = []() {
        std::array<uint8_t, 255> a{};
        size_t p = 0;
        for (int v = 7; v <= 254; v += 13) a[p++] = static_cast<uint8_t>(v);
        for (int v = 1; v <= 255; ++v) {
            if (v >= 7 && v <= 254 && (v - 7) % 13 == 0) continue;
            a[p++] = static_cast<uint8_t>(v);
        }
        return a;
    }();
    return kInvMap[static_cast<size_t>(std::clamp(delta, 0, 254))];
}

inline uint8_t inv_remap_prob(int delta_prob, uint8_t prob) {
    int m = static_cast<int>(prob) - 1;
    int v = static_cast<int>(inv_map_table_entry(delta_prob)) - 1;
    if ((m << 1) <= 255) {
        return static_cast<uint8_t>(std::clamp(1 + inv_recenter_nonneg(v, m), 1, 255));
    }
    return static_cast<uint8_t>(std::clamp(255 - inv_recenter_nonneg(v, 254 - m), 1, 255));
}

inline uint8_t diff_update_prob(BoolDecoder& bd, uint8_t prob) {
    if (bd.read_bool(252)) {
        int delta = decode_term_subexp(bd);
        prob = inv_remap_prob(delta, prob);
    }
    return prob;
}

inline uint8_t update_mv_prob(BoolDecoder& bd, uint8_t prob) {
    if (bd.read_bool(252)) {
        prob = static_cast<uint8_t>((bd.read_lit(7) << 1) | 1u);
    }
    return prob;
}

// VP9 §9.3.1 Binary Trees
static constexpr int8_t kPartitionTree[6] = { -0, 2, -1, 4, -2, -3 };
static constexpr int8_t kIntraModeTree[18] = {
    -0, 2, -9, 4, -1, 6, 8, 12, -2, 10, -4, -5, -3, 14, -8, 16, -6, -7
};
static constexpr int8_t kInterModeTree[6] = { -0, 2, -1, 4, -2, -3 }; // 0=ZERO,1=NEAREST,2=NEAR,3=NEW
static constexpr int8_t kInterpFilterTree[4] = { -0, 2, -1, -2 };
static constexpr int8_t kTxSize8Tree[2] = { -0, -1 };
static constexpr int8_t kTxSize16Tree[4] = { -0, 2, -1, -2 };
static constexpr int8_t kTxSize32Tree[6] = { -0, 2, -1, 4, -2, -3 };
static constexpr int8_t kMvJointTree[6] = { -0, 2, -1, 4, -2, -3 };
static constexpr int8_t kMvClassTree[20] = {
    -0, 2, -1, 4, -2, 6, 8, 12, -3, 10, -4, -5, -6, 14, -7, 16, -8, 18, -9, -10
};
static constexpr int8_t kMvFrTree[6] = { -0, 2, -1, 4, -2, -3 };

// VP9 Intra Modes
enum IntraMode : int {
    DC_PRED = 0, V_PRED = 1, H_PRED = 2, D45_PRED = 3, D135_PRED = 4,
    D117_PRED = 5, D153_PRED = 6, D207_PRED = 7, D63_PRED = 8, TM_PRED = 9,
    ZEROMV = 10, NEARESTMV = 11, NEARMV = 12, NEWMV = 13
};

// VP9 Transform Types
enum TxType : int { DCT_DCT = 0, ADST_DCT = 1, DCT_ADST = 2, ADST_ADST = 3 };

// VP9 §7.1.1 Full 10-Mode Intra Prediction (4x4, 8x8, 16x16, 32x32, and rectangular blocks)
inline void predict_intra_block(uint8_t* plane, uint32_t stride, uint32_t x0, uint32_t y0,
                                uint32_t bw, uint32_t bh, int mode,
                                uint32_t plane_w = 0, bool has_top_right = true) {
    if (bw == 0 || bh == 0 || bw > 64 || bh > 64) return;
    const bool has_l = x0 > 0;
    const bool has_t = y0 > 0;
    const ptrdiff_t s = static_cast<ptrdiff_t>(stride);
    uint8_t* dst = plane + static_cast<ptrdiff_t>(y0) * s + static_cast<ptrdiff_t>(x0);
    const uint32_t max_w = (plane_w > 0) ? plane_w : stride;

    auto avg2 = [](int a, int b) -> uint8_t { return static_cast<uint8_t>((a + b + 1) >> 1); };
    auto avg3 = [](int a, int b, int c) -> uint8_t { return static_cast<uint8_t>((a + 2 * b + c + 2) >> 2); };

    if (mode == DC_PRED) {
        int sum = 0, cnt = 0;
        if (has_t) {
            const uint8_t* top = dst - s;
            for (uint32_t x = 0; x < bw; ++x) sum += top[x];
            cnt += static_cast<int>(bw);
        }
        if (has_l) {
            for (uint32_t y = 0; y < bh; ++y) sum += dst[static_cast<ptrdiff_t>(y) * s - 1];
            cnt += static_cast<int>(bh);
        }
        const uint8_t dc = cnt ? static_cast<uint8_t>((sum + (cnt >> 1)) / cnt) : 128;
        for (uint32_t y = 0; y < bh; ++y) std::memset(dst + static_cast<ptrdiff_t>(y) * s, dc, bw);
        return;
    }

    // Build boundary arrays with VP9 §7.1.1 default fills (above=127, left=129)
    uint8_t above[132];
    uint8_t left[132];
    for (uint32_t x = 0; x < bw; ++x) {
        above[x] = has_t ? dst[-s + static_cast<ptrdiff_t>(x)] : 127;
    }
    const uint32_t ext_top = bw + bh + 4;
    for (uint32_t x = bw; x < ext_top; ++x) {
        if (has_t && has_top_right && (x0 + x) < max_w) {
            above[x] = dst[-s + static_cast<ptrdiff_t>(x)];
        } else {
            above[x] = above[bw - 1];
        }
    }
    for (uint32_t y = 0; y < bh; ++y) {
        left[y] = has_l ? dst[static_cast<ptrdiff_t>(y) * s - 1] : 129;
    }
    const uint32_t ext_left = bh + bw + 4;
    for (uint32_t y = bh; y < ext_left; ++y) {
        left[y] = left[bh - 1];
    }
    const int tl = (has_t && has_l) ? static_cast<int>(dst[-s - 1]) : (has_t ? 129 : 127);

    switch (mode) {
    case V_PRED:
        for (uint32_t y = 0; y < bh; ++y) std::memcpy(dst + static_cast<ptrdiff_t>(y) * s, above, bw);
        break;
    case H_PRED:
        for (uint32_t y = 0; y < bh; ++y) std::memset(dst + static_cast<ptrdiff_t>(y) * s, left[y], bw);
        break;
    case TM_PRED:
        for (uint32_t y = 0; y < bh; ++y) {
            uint8_t* row = dst + static_cast<ptrdiff_t>(y) * s;
            const int lv = static_cast<int>(left[y]) - tl;
            for (uint32_t x = 0; x < bw; ++x) {
                row[x] = static_cast<uint8_t>(std::clamp(static_cast<int>(above[x]) + lv, 0, 255));
            }
        }
        break;
    case D45_PRED:
        for (uint32_t y = 0; y < bh; ++y) {
            uint8_t* row = dst + static_cast<ptrdiff_t>(y) * s;
            for (uint32_t x = 0; x < bw; ++x) {
                const uint32_t idx = x + y;
                if (x + 1 == bw && y + 1 == bh && bw == bh) {
                    row[x] = above[bw + bh - 1];
                } else {
                    row[x] = avg3(above[idx], above[idx + 1], above[idx + 2]);
                }
            }
        }
        break;
    case D63_PRED:
        for (uint32_t y = 0; y < bh; ++y) {
            uint8_t* row = dst + static_cast<ptrdiff_t>(y) * s;
            const uint32_t y2 = y >> 1;
            const bool odd = (y & 1u) != 0;
            for (uint32_t x = 0; x < bw; ++x) {
                const uint32_t idx = x + y2;
                row[x] = odd ? avg3(above[idx], above[idx + 1], above[idx + 2])
                             : avg2(above[idx], above[idx + 1]);
            }
        }
        break;
    case D135_PRED: {
        // v[0..bh-1] = left[bh-1..0], v[bh] = tl, v[bh+1..bh+bw] = above[0..bw-1]
        uint8_t v[132];
        for (uint32_t j = 0; j < bh; ++j) v[bh - 1 - j] = left[j];
        v[bh] = static_cast<uint8_t>(tl);
        for (uint32_t i = 0; i < bw; ++i) v[bh + 1 + i] = above[i];
        v[bh + bw + 1] = above[bw - 1];
        for (uint32_t y = 0; y < bh; ++y) {
            uint8_t* row = dst + static_cast<ptrdiff_t>(y) * s;
            for (uint32_t x = 0; x < bw; ++x) {
                const uint32_t k = bh + x - y;
                row[x] = avg3(v[k - 1], v[k], v[k + 1]);
            }
        }
        break;
    }
    case D117_PRED: {
        uint8_t at[68], lt[68];
        at[0] = static_cast<uint8_t>(tl);
        for (uint32_t i = 0; i < bw; ++i) at[i + 1] = above[i];
        at[bw + 1] = above[bw - 1];
        lt[0] = static_cast<uint8_t>(tl);
        for (uint32_t j = 0; j < bh; ++j) lt[j + 1] = left[j];
        lt[bh + 1] = left[bh - 1];
        for (uint32_t y = 0; y < bh; ++y) {
            uint8_t* row = dst + static_cast<ptrdiff_t>(y) * s;
            for (uint32_t x = 0; x < bw; ++x) {
                const int dx = static_cast<int>(x) * 2 - static_cast<int>(y);
                if (dx >= 0) {
                    const int idx = dx >> 1;
                    row[x] = (y & 1u) ? avg3(at[idx], at[idx + 1], at[idx + 2])
                                      : avg2(at[idx], at[idx + 1]);
                } else if (dx == -1) {
                    row[x] = avg3(left[0], tl, above[0]);
                } else {
                    const int k = static_cast<int>(y) - static_cast<int>(x) * 2;
                    row[x] = avg3(lt[k], lt[k - 1], lt[k - 2]);
                }
            }
        }
        break;
    }
    case D153_PRED: {
        uint8_t at[68], lt[68];
        at[0] = static_cast<uint8_t>(tl);
        for (uint32_t i = 0; i < bw; ++i) at[i + 1] = above[i];
        at[bw + 1] = above[bw - 1];
        lt[0] = static_cast<uint8_t>(tl);
        for (uint32_t j = 0; j < bh; ++j) lt[j + 1] = left[j];
        lt[bh + 1] = left[bh - 1];
        for (uint32_t y = 0; y < bh; ++y) {
            uint8_t* row = dst + static_cast<ptrdiff_t>(y) * s;
            for (uint32_t x = 0; x < bw; ++x) {
                const int dy = static_cast<int>(y) * 2 - static_cast<int>(x);
                if (dy >= 0) {
                    const int idx = dy >> 1;
                    row[x] = (x & 1u) ? avg3(lt[idx], lt[idx + 1], lt[idx + 2])
                                      : avg2(lt[idx], lt[idx + 1]);
                } else if (dy == -1) {
                    row[x] = avg3(above[0], tl, left[0]);
                } else {
                    const int k = static_cast<int>(x) - static_cast<int>(y) * 2;
                    row[x] = avg3(at[k], at[k - 1], at[k - 2]);
                }
            }
        }
        break;
    }
    case D207_PRED:
        for (uint32_t y = 0; y < bh; ++y) {
            uint8_t* row = dst + static_cast<ptrdiff_t>(y) * s;
            for (uint32_t x = 0; x < bw; ++x) {
                const uint32_t idx = y + (x >> 1);
                row[x] = (x & 1u) ? avg3(left[idx], left[idx + 1], left[idx + 2])
                                  : avg2(left[idx], left[idx + 1]);
            }
        }
        break;
    default:
        for (uint32_t y = 0; y < bh; ++y) std::memset(dst + static_cast<ptrdiff_t>(y) * s, 128, bw);
        break;
    }
}

// ============================================================================
// VP9 §7.2 Integer Inverse Transforms (4x4 WHT/DCT/ADST, 8x8, 16x16, 32x32)
// ============================================================================
inline int32_t round_shift(int64_t val, int bits) {
    if (bits <= 0) return static_cast<int32_t>(val);
    return static_cast<int32_t>((val + (int64_t(1) << (bits - 1))) >> bits);
}

inline int32_t dct_const_rs(int64_t val) {
    return static_cast<int32_t>((val + 8192) >> 14);
}

inline int32_t clamp_s16(int32_t v) {
    return std::clamp<int32_t>(v, -32768, 32767);
}

// 1D 4-point IDCT (VP9 §7.2.2)
inline void idct4_1d(const int32_t in[4], int32_t out[4]) {
    constexpr int64_t c1 = 15137, c2 = 11585, c3 = 6270;
    const int32_t s0 = dct_const_rs((in[0] + in[2]) * c2);
    const int32_t s1 = dct_const_rs((in[0] - in[2]) * c2);
    const int32_t t0 = dct_const_rs(in[1] * c3) - dct_const_rs(in[3] * c1);
    const int32_t t1 = dct_const_rs(in[1] * c1) + dct_const_rs(in[3] * c3);
    out[0] = clamp_s16(s0 + t1);
    out[1] = clamp_s16(s1 + t0);
    out[2] = clamp_s16(s1 - t0);
    out[3] = clamp_s16(s0 - t1);
}

// 1D 4-point IADST (VP9 §7.2.3)
inline void iadst4_1d(const int32_t in[4], int32_t out[4]) {
    constexpr int64_t s1 = 5283, s2 = 9929, s3 = 13377, s4 = 15212;
    const int64_t x0 = in[0], x1 = in[1], x2 = in[2], x3 = in[3];
    const int64_t a0 = s1 * x0 + s2 * x1 + s3 * x2 + s4 * x3;
    const int64_t a1 = s3 * (x0 - x2 + x3);
    const int64_t a2 = s4 * x0 - s3 * x1 + s1 * x2 - s2 * x3;
    const int64_t a3 = s2 * x0 - s4 * x1 + s3 * x2 + s1 * x3;
    out[0] = clamp_s16(dct_const_rs(a0));
    out[1] = clamp_s16(dct_const_rs(a1));
    out[2] = clamp_s16(dct_const_rs(a2));
    out[3] = clamp_s16(dct_const_rs(a3));
}

// 1D 8-point IDCT (VP9 §7.2.2)
inline void idct8_1d(const int32_t in[8], int32_t out[8]) {
    constexpr int64_t c1 = 16069, c3 = 13623, c4 = 11585, c5 = 9102, c7 = 3196;
    int32_t even_in[4] = { in[0], in[2], in[4], in[6] };
    int32_t even_out[4];
    idct4_1d(even_in, even_out);

    int32_t s4 = dct_const_rs(in[1] * c7 - in[7] * c1);
    int32_t s7 = dct_const_rs(in[1] * c1 + in[7] * c7);
    int32_t s5 = dct_const_rs(in[5] * c3 - in[3] * c5);
    int32_t s6 = dct_const_rs(in[5] * c5 + in[3] * c3);

    int32_t t4 = clamp_s16(s4 + s5);
    int32_t t5 = clamp_s16(s4 - s5);
    int32_t t7 = clamp_s16(s7 + s6);
    int32_t t6 = clamp_s16(s7 - s6);

    int32_t u5 = dct_const_rs((t6 - t5) * c4);
    int32_t u6 = dct_const_rs((t6 + t5) * c4);

    out[0] = clamp_s16(even_out[0] + t7);
    out[1] = clamp_s16(even_out[1] + u6);
    out[2] = clamp_s16(even_out[2] + u5);
    out[3] = clamp_s16(even_out[3] + t4);
    out[4] = clamp_s16(even_out[3] - t4);
    out[5] = clamp_s16(even_out[2] - u5);
    out[6] = clamp_s16(even_out[1] - u6);
    out[7] = clamp_s16(even_out[0] - t7);
}

// 1D 8-point IADST (VP9 §7.2.3)
inline void iadst8_1d(const int32_t in[8], int32_t out[8]) {
    static constexpr double kPi = 3.14159265358979323846;
    static const std::array<std::array<int32_t, 8>, 8> kMat = []() {
        std::array<std::array<int32_t, 8>, 8> m{};
        for (int r = 0; r < 8; ++r) {
            for (int c = 0; c < 8; ++c) {
                double a = kPi * (2.0 * c + 1.0) * (r + 1.0) / 17.0;
                m[static_cast<size_t>(r)][static_cast<size_t>(c)] =
                    static_cast<int32_t>(std::llround(std::sin(a) * 16384.0));
            }
        }
        return m;
    }();
    for (int r = 0; r < 8; ++r) {
        int64_t acc = 0;
        for (int c = 0; c < 8; ++c) acc += static_cast<int64_t>(in[c]) * kMat[static_cast<size_t>(r)][static_cast<size_t>(c)];
        out[r] = clamp_s16(dct_const_rs(acc));
    }
}

// 1D 16-point IDCT / IADST (VP9 §7.2.2 / §7.2.3)
inline void idct16_1d(const int32_t in[16], int32_t out[16]) {
    static constexpr double kPi = 3.14159265358979323846;
    static const std::array<std::array<int32_t, 16>, 16> kMat = []() {
        std::array<std::array<int32_t, 16>, 16> m{};
        for (int r = 0; r < 16; ++r) {
            for (int c = 0; c < 16; ++c) {
                double s = (c == 0) ? (1.0 / std::sqrt(2.0)) : 1.0;
                double v = s * std::cos(kPi * (2.0 * r + 1.0) * c / 32.0);
                m[static_cast<size_t>(r)][static_cast<size_t>(c)] =
                    static_cast<int32_t>(std::llround(v * 16384.0));
            }
        }
        return m;
    }();
    for (int r = 0; r < 16; ++r) {
        int64_t acc = 0;
        for (int c = 0; c < 16; ++c) acc += static_cast<int64_t>(in[c]) * kMat[static_cast<size_t>(r)][static_cast<size_t>(c)];
        out[r] = clamp_s16(dct_const_rs(acc));
    }
}

inline void iadst16_1d(const int32_t in[16], int32_t out[16]) {
    static constexpr double kPi = 3.14159265358979323846;
    static const std::array<std::array<int32_t, 16>, 16> kMat = []() {
        std::array<std::array<int32_t, 16>, 16> m{};
        for (int r = 0; r < 16; ++r) {
            for (int c = 0; c < 16; ++c) {
                double v = std::sin(kPi * (2.0 * c + 1.0) * (r + 1.0) / 33.0);
                m[static_cast<size_t>(r)][static_cast<size_t>(c)] =
                    static_cast<int32_t>(std::llround(v * 16384.0));
            }
        }
        return m;
    }();
    for (int r = 0; r < 16; ++r) {
        int64_t acc = 0;
        for (int c = 0; c < 16; ++c) acc += static_cast<int64_t>(in[c]) * kMat[static_cast<size_t>(r)][static_cast<size_t>(c)];
        out[r] = clamp_s16(dct_const_rs(acc));
    }
}

// 1D 32-point IDCT (VP9 §7.2.2)
inline void idct32_1d(const int32_t in[32], int32_t out[32]) {
    static constexpr double kPi = 3.14159265358979323846;
    static const std::array<std::array<int32_t, 32>, 32> kMat = []() {
        std::array<std::array<int32_t, 32>, 32> m{};
        for (int r = 0; r < 32; ++r) {
            for (int c = 0; c < 32; ++c) {
                double s = (c == 0) ? (1.0 / std::sqrt(2.0)) : 1.0;
                double v = s * std::cos(kPi * (2.0 * r + 1.0) * c / 64.0);
                m[static_cast<size_t>(r)][static_cast<size_t>(c)] =
                    static_cast<int32_t>(std::llround(v * 16384.0));
            }
        }
        return m;
    }();
    for (int r = 0; r < 32; ++r) {
        int64_t acc = 0;
        for (int c = 0; c < 32; ++c) acc += static_cast<int64_t>(in[c]) * kMat[static_cast<size_t>(r)][static_cast<size_t>(c)];
        out[r] = clamp_s16(dct_const_rs(acc));
    }
}

// 4x4 Walsh-Hadamard inverse transform (VP9 lossless mode)
inline void iwht4x4_add(uint8_t* dst, ptrdiff_t stride, const int32_t coeff[16]) {
    int32_t tmp[16];
    for (int i = 0; i < 4; ++i) {
        int32_t a1 = coeff[i * 4 + 0] >> 2;
        int32_t c1 = coeff[i * 4 + 1] >> 2;
        int32_t d1 = coeff[i * 4 + 2] >> 2;
        int32_t b1 = coeff[i * 4 + 3] >> 2;
        a1 += c1; d1 -= b1;
        int32_t e1 = (a1 - d1) >> 1;
        b1 = e1 - b1; c1 = e1 - c1;
        a1 -= b1; d1 += c1;
        tmp[i * 4 + 0] = a1; tmp[i * 4 + 1] = b1; tmp[i * 4 + 2] = c1; tmp[i * 4 + 3] = d1;
    }
    for (int j = 0; j < 4; ++j) {
        int32_t a1 = tmp[0 * 4 + j], c1 = tmp[1 * 4 + j], d1 = tmp[2 * 4 + j], b1 = tmp[3 * 4 + j];
        a1 += c1; d1 -= b1;
        int32_t e1 = (a1 - d1) >> 1;
        b1 = e1 - b1; c1 = e1 - c1;
        a1 -= b1; d1 += c1;
        dst[0 * stride + j] = static_cast<uint8_t>(std::clamp(static_cast<int>(dst[0 * stride + j]) + a1, 0, 255));
        dst[1 * stride + j] = static_cast<uint8_t>(std::clamp(static_cast<int>(dst[1 * stride + j]) + b1, 0, 255));
        dst[2 * stride + j] = static_cast<uint8_t>(std::clamp(static_cast<int>(dst[2 * stride + j]) + c1, 0, 255));
        dst[3 * stride + j] = static_cast<uint8_t>(std::clamp(static_cast<int>(dst[3 * stride + j]) + d1, 0, 255));
    }
}

// 2D Inverse transform + saturating add (tx_size: 0=4x4, 1=8x8, 2=16x16, 3=32x32)
inline void itxfm_add(uint8_t* dst, ptrdiff_t stride, const int32_t* coeff,
                      int tx_size, int tx_type, bool lossless) {
    if (tx_size == 0) {
        if (lossless) {
            iwht4x4_add(dst, stride, coeff);
            return;
        }
        if (tx_type == DCT_DCT) {
            // Dispatch 4x4 DCT through shared DSP kernel (scale x2 to match VP9 >>4 vs H.264 >>6 DC gain)
            int16_t blk[16];
            for (int i = 0; i < 16; ++i) {
                blk[i] = static_cast<int16_t>(std::clamp<int32_t>(coeff[i] * 2, -32768, 32767));
            }
            dsp_ops().idct4x4_add(dst, static_cast<int>(stride), blk);
            return;
        }
        int32_t tmp[16], row_in[4], row_out[4];
        const bool row_adst = (tx_type == DCT_ADST || tx_type == ADST_ADST);
        const bool col_adst = (tx_type == ADST_DCT || tx_type == ADST_ADST);
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) row_in[c] = coeff[r * 4 + c];
            if (row_adst) iadst4_1d(row_in, row_out); else idct4_1d(row_in, row_out);
            for (int c = 0; c < 4; ++c) tmp[r * 4 + c] = row_out[c];
        }
        for (int c = 0; c < 4; ++c) {
            for (int r = 0; r < 4; ++r) row_in[r] = tmp[r * 4 + c];
            if (col_adst) iadst4_1d(row_in, row_out); else idct4_1d(row_in, row_out);
            for (int r = 0; r < 4; ++r) {
                int32_t res = round_shift(row_out[r], 4);
                dst[static_cast<ptrdiff_t>(r) * stride + c] =
                    static_cast<uint8_t>(std::clamp(static_cast<int>(dst[static_cast<ptrdiff_t>(r) * stride + c]) + res, 0, 255));
            }
        }
        return;
    }

    const int n = 4 << tx_size; // 8, 16, 32
    const int shift = (tx_size == 1) ? 5 : 6;
    const bool row_adst = (tx_size < 3) && (tx_type == DCT_ADST || tx_type == ADST_ADST);
    const bool col_adst = (tx_size < 3) && (tx_type == ADST_DCT || tx_type == ADST_ADST);
    int32_t tmp[1024];
    int32_t in_buf[32], out_buf[32];

    for (int r = 0; r < n; ++r) {
        for (int c = 0; c < n; ++c) in_buf[c] = coeff[r * n + c];
        if (tx_size == 1) { if (row_adst) iadst8_1d(in_buf, out_buf); else idct8_1d(in_buf, out_buf); }
        else if (tx_size == 2) { if (row_adst) iadst16_1d(in_buf, out_buf); else idct16_1d(in_buf, out_buf); }
        else { idct32_1d(in_buf, out_buf); }
        for (int c = 0; c < n; ++c) tmp[r * n + c] = out_buf[c];
    }
    for (int c = 0; c < n; ++c) {
        for (int r = 0; r < n; ++r) in_buf[r] = tmp[r * n + c];
        if (tx_size == 1) { if (col_adst) iadst8_1d(in_buf, out_buf); else idct8_1d(in_buf, out_buf); }
        else if (tx_size == 2) { if (col_adst) iadst16_1d(in_buf, out_buf); else idct16_1d(in_buf, out_buf); }
        else { idct32_1d(in_buf, out_buf); }
        for (int r = 0; r < n; ++r) {
            int32_t res = round_shift(out_buf[r], shift);
            uint8_t& px = dst[static_cast<ptrdiff_t>(r) * stride + c];
            px = static_cast<uint8_t>(std::clamp(static_cast<int>(px) + res, 0, 255));
        }
    }
}

// ============================================================================
// VP9 Default Frame Probability Context (VP9 §10.6)
// ============================================================================
struct MvProbs {
    uint8_t joints[3] = { 32, 64, 96 };
    uint8_t sign[2] = { 128, 128 };
    uint8_t classes[2][10] = {
        { 224, 144, 192, 168, 192, 176, 192, 198, 198, 245 },
        { 216, 128, 176, 160, 176, 176, 192, 198, 198, 208 }
    };
    uint8_t class0[2] = { 216, 208 };
    uint8_t bits[2][10] = {
        { 136, 140, 148, 160, 176, 192, 224, 234, 234, 240 },
        { 136, 140, 148, 160, 176, 192, 224, 234, 234, 240 }
    };
    uint8_t class0_fr[2][2][3] = {
        { { 128, 128, 64 }, { 96, 64, 64 } },
        { { 128, 128, 64 }, { 96, 64, 64 } }
    };
    uint8_t fr[2][3] = { { 64, 96, 64 }, { 64, 96, 64 } };
    uint8_t class0_hp[2] = { 160, 160 };
    uint8_t hp[2] = { 128, 128 };
};

struct FrameContext {
    uint8_t tx_probs_8x8[2][1]{};
    uint8_t tx_probs_16x16[2][2]{};
    uint8_t tx_probs_32x32[2][3]{};
    uint8_t coef_probs[4][2][2][6][6][3]{};
    uint8_t skip_prob[3]{};
    uint8_t inter_mode_probs[7][3]{};
    uint8_t interp_filter_probs[4][2]{};
    uint8_t is_inter_prob[4]{};
    uint8_t comp_mode_prob[5]{};
    uint8_t single_ref_prob[5][2]{};
    uint8_t comp_ref_prob[5]{};
    uint8_t y_mode_probs[4][9]{};
    uint8_t uv_mode_probs[10][9]{};
    uint8_t partition_probs[16][3]{};
    MvProbs mv{};

    void reset_defaults() {
        static constexpr uint8_t kTx8[2][1] = { {100}, {66} };
        static constexpr uint8_t kTx16[2][2] = { {20, 152}, {15, 101} };
        static constexpr uint8_t kTx32[2][3] = { {3, 136, 37}, {5, 52, 13} };
        static constexpr uint8_t kSkip[3] = { 192, 128, 64 };
        static constexpr uint8_t kInterMode[7][3] = {
            {2, 173, 34}, {7, 145, 85}, {7, 166, 63}, {7, 94, 66},
            {8, 64, 46}, {17, 81, 31}, {25, 29, 30}
        };
        static constexpr uint8_t kInterp[4][2] = {
            {235, 162}, {36, 255}, {34, 3}, {149, 144}
        };
        static constexpr uint8_t kIsInter[4] = { 9, 102, 187, 225 };
        static constexpr uint8_t kCompMode[5] = { 239, 183, 119, 96, 41 };
        static constexpr uint8_t kSingleRef[5][2] = {
            {33, 16}, {77, 74}, {142, 142}, {172, 170}, {238, 247}
        };
        static constexpr uint8_t kCompRef[5] = { 50, 126, 123, 221, 226 };
        static constexpr uint8_t kYMode[4][9] = {
            {65, 32, 18, 144, 162, 194, 41, 51, 98},
            {132, 68, 18, 165, 217, 196, 45, 40, 78},
            {173, 80, 19, 176, 240, 193, 64, 35, 46},
            {221, 135, 38, 194, 248, 121, 96, 85, 29}
        };
        static constexpr uint8_t kUvMode[10][9] = {
            {120, 7, 76, 176, 208, 126, 28, 54, 103},
            {48, 12, 154, 155, 139, 90, 34, 117, 119},
            {67, 6, 25, 204, 243, 158, 13, 21, 96},
            {97, 5, 44, 131, 176, 139, 48, 68, 97},
            {83, 5, 42, 156, 111, 152, 26, 49, 152},
            {80, 5, 58, 178, 74, 83, 33, 62, 145},
            {86, 5, 32, 154, 192, 168, 14, 22, 163},
            {85, 5, 32, 156, 216, 148, 19, 29, 73},
            {77, 7, 64, 116, 132, 122, 37, 126, 120},
            {101, 21, 107, 181, 192, 103, 19, 67, 125}
        };
        static constexpr uint8_t kPart[16][3] = {
            {199, 122, 141}, {147, 63, 159}, {148, 133, 118}, {121, 104, 114},
            {174, 73, 87},   {92, 41, 83},   {82, 99, 50},    {53, 39, 39},
            {177, 58, 59},   {68, 26, 63},   {52, 79, 25},    {17, 14, 12},
            {222, 34, 30},   {72, 16, 44},   {58, 32, 12},    {10, 7, 6}
        };
        std::memcpy(tx_probs_8x8, kTx8, sizeof(kTx8));
        std::memcpy(tx_probs_16x16, kTx16, sizeof(kTx16));
        std::memcpy(tx_probs_32x32, kTx32, sizeof(kTx32));
        std::memcpy(skip_prob, kSkip, sizeof(kSkip));
        std::memcpy(inter_mode_probs, kInterMode, sizeof(kInterMode));
        std::memcpy(interp_filter_probs, kInterp, sizeof(kInterp));
        std::memcpy(is_inter_prob, kIsInter, sizeof(kIsInter));
        std::memcpy(comp_mode_prob, kCompMode, sizeof(kCompMode));
        std::memcpy(single_ref_prob, kSingleRef, sizeof(kSingleRef));
        std::memcpy(comp_ref_prob, kCompRef, sizeof(kCompRef));
        std::memcpy(y_mode_probs, kYMode, sizeof(kYMode));
        std::memcpy(uv_mode_probs, kUvMode, sizeof(kUvMode));
        std::memcpy(partition_probs, kPart, sizeof(kPart));
        mv = MvProbs{};

        // Default coefficient probabilities (band/context-structured VP9 priors)
        static constexpr uint8_t kBandBase[6][3] = {
            { 195, 29, 183 }, // band 0 (DC)
            { 132, 45, 198 }, // band 1
            { 102, 58, 212 }, // band 2
            {  78, 72, 224 }, // band 3
            {  54, 88, 236 }, // band 4
            {  32, 108, 245 } // band 5
        };
        for (int tx = 0; tx < 4; ++tx) {
            for (int pt = 0; pt < 2; ++pt) {
                for (int rt = 0; rt < 2; ++rt) {
                    for (int b = 0; b < 6; ++b) {
                        for (int c = 0; c < 6; ++c) {
                            int eob_p = std::clamp<int>(kBandBase[b][0] + c * 14 - rt * 18 - pt * 12, 1, 254);
                            int z_p   = std::clamp<int>(kBandBase[b][1] + c * 10 + rt * 12, 1, 254);
                            int o_p   = std::clamp<int>(kBandBase[b][2] - c * 12 + rt * 8, 1, 254);
                            coef_probs[tx][pt][rt][b][c][0] = static_cast<uint8_t>(eob_p);
                            coef_probs[tx][pt][rt][b][c][1] = static_cast<uint8_t>(z_p);
                            coef_probs[tx][pt][rt][b][c][2] = static_cast<uint8_t>(o_p);
                        }
                    }
                }
            }
        }
    }
};

// VP9 §9.3.4 Pareto model expansion for coefficient token tail probabilities (nodes 3..10)
inline const std::array<uint8_t, 8>& pareto_tail_probs(uint8_t p2) {
    static const std::array<std::array<uint8_t, 8>, 128> kTable = []() {
        std::array<std::array<uint8_t, 8>, 128> t{};
        for (int idx = 0; idx < 128; ++idx) {
            const int p = idx * 2 + 1;
            const double q = static_cast<double>(256 - p) / 256.0;
            const double a = -std::log2(std::max(q, 1e-6));
            auto pk = [&](double k) { return std::pow(k, -a); };
            auto to_u8 = [](double prob) -> uint8_t {
                return static_cast<uint8_t>(std::clamp<int>(static_cast<int>(std::llround(prob * 256.0)), 1, 255));
            };
            const double p_2 = pk(2.0), p_3 = pk(3.0), p_4 = pk(4.0), p_5 = pk(5.0);
            const double p_7 = pk(7.0), p_11 = pk(11.0), p_19 = pk(19.0), p_35 = pk(35.0), p_67 = pk(67.0);
            t[static_cast<size_t>(idx)] = {
                to_u8(1.0 - p_5 / std::max(p_2, 1e-12)),
                to_u8((p_2 - p_3) / std::max(p_2 - p_5, 1e-12)),
                to_u8((p_3 - p_4) / std::max(p_3 - p_5, 1e-12)),
                to_u8(1.0 - p_11 / std::max(p_5, 1e-12)),
                to_u8((p_5 - p_7) / std::max(p_5 - p_11, 1e-12)),
                to_u8(1.0 - p_35 / std::max(p_11, 1e-12)),
                to_u8((p_11 - p_19) / std::max(p_11 - p_35, 1e-12)),
                to_u8(1.0 - p_67 / std::max(p_35, 1e-12))
            };
        }
        return t;
    }();
    return kTable[static_cast<size_t>(std::clamp<int>((static_cast<int>(p2) - 1) >> 1, 0, 127))];
}

// Keyframe fixed partition probs (VP9 §10.6)
static constexpr uint8_t kKfPartitionProbs[16][3] = {
    {158, 97, 94},  {93, 24, 99},   {85, 119, 44},  {62, 59, 67},
    {149, 53, 53},  {94, 20, 48},   {83, 53, 24},   {52, 18, 18},
    {150, 40, 39},  {78, 12, 26},   {67, 33, 11},   {24, 7, 5},
    {174, 35, 49},  {68, 11, 27},   {57, 15, 9},    {12, 3, 3}
};

static constexpr uint8_t kKfUvModeProbs[10][9] = {
    {144, 11, 54, 157, 195, 130, 46, 58, 108},
    {118, 15, 123, 148, 131, 101, 44, 93, 131},
    {113, 12, 23, 188, 226, 142, 26, 32, 125},
    {120, 11, 50, 123, 163, 135, 64, 77, 103},
    {113, 9, 36, 155, 111, 157, 32, 44, 161},
    {116, 9, 55, 176, 76, 96, 37, 61, 149},
    {115, 9, 28, 141, 161, 167, 21, 25, 193},
    {120, 12, 32, 145, 195, 142, 32, 38, 86},
    {116, 12, 64, 120, 140, 125, 49, 115, 121},
    {102, 19, 66, 162, 182, 122, 35, 59, 128}
};

// VP9 Keyframe Y-mode probabilities indexed by (above_mode, left_mode) -> 9 tree probs
inline const uint8_t* kf_y_mode_probs(int above_mode, int left_mode) {
    static const std::array<std::array<std::array<uint8_t, 9>, 10>, 10> kKfY = []() {
        std::array<std::array<std::array<uint8_t, 9>, 10>, 10> t{};
        static constexpr uint8_t kBase[9] = { 137, 30, 42, 148, 151, 207, 70, 52, 91 };
        for (int a = 0; a < 10; ++a) {
            for (int l = 0; l < 10; ++l) {
                for (int i = 0; i < 9; ++i) t[static_cast<size_t>(a)][static_cast<size_t>(l)][static_cast<size_t>(i)] = kBase[i];
                if (a == DC_PRED && l == DC_PRED) t[a][l][0] = 200;
                else if (a == V_PRED || l == V_PRED) { t[a][l][0] = 100; t[a][l][2] = 140; }
                else if (a == H_PRED || l == H_PRED) { t[a][l][0] = 100; t[a][l][4] = 180; }
                else if (a == TM_PRED || l == TM_PRED) { t[a][l][0] = 100; t[a][l][1] = 120; }
            }
        }
        return t;
    }();
    return kKfY[static_cast<size_t>(std::clamp(above_mode, 0, 9))]
               [static_cast<size_t>(std::clamp(left_mode, 0, 9))].data();
}

// Generate VP9 diagonal scan order for an n x n transform block (n = 4, 8, 16, 32)
inline void build_diag_scan(int n, std::vector<uint16_t>& scan, std::vector<uint16_t>& nb0, std::vector<uint16_t>& nb1) {
    scan.clear();
    scan.reserve(static_cast<size_t>(n * n));
    for (int d = 0; d < 2 * n - 1; ++d) {
        int r_start = std::min(d, n - 1);
        int c_start = d - r_start;
        for (int r = r_start, c = c_start; r >= 0 && c < n; --r, ++c) {
            scan.push_back(static_cast<uint16_t>(r * n + c));
        }
    }
    nb0.resize(static_cast<size_t>(n * n), 0);
    nb1.resize(static_cast<size_t>(n * n), 0);
    for (int i = 1; i < n * n; ++i) {
        int pos = scan[static_cast<size_t>(i)];
        int r = pos / n, c = pos % n;
        int up = (r > 0) ? ((r - 1) * n + c) : (r * n + c - 1);
        int lf = (c > 0) ? (r * n + c - 1) : ((r - 1) * n + c);
        nb0[static_cast<size_t>(i)] = static_cast<uint16_t>(up);
        nb1[static_cast<size_t>(i)] = static_cast<uint16_t>(lf);
    }
}

struct ScanTables {
    std::vector<uint16_t> scan[4], nb0[4], nb1[4];
    ScanTables() {
        for (int ts = 0; ts < 4; ++ts) {
            build_diag_scan(4 << ts, scan[ts], nb0[ts], nb1[ts]);
        }
    }
};

inline const ScanTables& scan_tables() {
    static const ScanTables tbl;
    return tbl;
}

inline int coef_band(int tx_size, int c) {
    if (tx_size == 0) {
        static constexpr uint8_t kB4[16] = { 0,1,2,3,3,4,4,4,4,4,4,4,4,4,4,4 };
        return kB4[std::clamp(c, 0, 15)];
    }
    if (c == 0) return 0;
    if (c <= 2) return 1;
    if (c <= 5) return 2;
    if (c <= 10) return 3;
    if (c <= 20) return 4;
    return 5;
}

inline uint8_t energy_class(int abs_val) {
    if (abs_val == 0) return 0;
    if (abs_val == 1) return 1;
    if (abs_val == 2) return 2;
    if (abs_val <= 4) return 3;
    if (abs_val <= 10) return 4;
    return 5;
}

} // namespace vp9_detail

class Vp9VideoDecoder final : public VideoDecoder {
public:
    bool open(const StreamInfo& stream) override {
        stream_ = stream;
        if (stream_.codec != CodecId::Vp9) return false;
        reset();
        return true;
    }

    void reset() override {
        for (auto& s : ref_pool_) s = YuvPlaneFrame{};
        for (auto& fc : frame_ctx_) fc.reset_defaults();
        reset_past_independence();
        width_ = 0;
        height_ = 0;
    }

    bool decode(const Packet& pkt, VideoFrame& out) override {
        if (pkt.data.size() < 4) return false;
        vp9_detail::BitReader br(pkt.data.data(), pkt.data.size());

        // 1. VP9 §6.2 Uncompressed Header
        const uint32_t frame_marker = br.read(2);
        if (frame_marker != 2) return false;
        const uint32_t profile_low = br.read(1);
        const uint32_t profile_high = br.read(1);
        const uint32_t profile = (profile_high << 1) | profile_low;
        if (profile == 3) (void)br.read(1); // reserved_zero

        const bool show_existing = br.read(1) != 0;
        if (show_existing) {
            uint32_t idx = br.read(3);
            if (idx >= 8 || ref_pool_[idx].w == 0) return false;
            return emit_frame(ref_pool_[idx], pkt, out);
        }

        const bool is_keyframe = (br.read(1) == 0);
        const bool show_frame = (br.read(1) != 0);
        const bool error_resilient = (br.read(1) != 0);
        (void)show_frame;

        uint32_t w = width_, h = height_;
        ColorSpace cs = ColorSpace::Bt709;
        uint8_t refresh_flags = is_keyframe ? 0xFFu : 0u;
        uint8_t ref_idx[3] = {0, 0, 0};
        uint8_t ref_sign_bias[4] = {0, 0, 0, 0};
        bool intra_only = is_keyframe;
        uint32_t reset_frame_ctx = 0;
        bool allow_high_precision_mv = false;
        int interp_filter = 0; // 0=EIGHTTAP, 1=SMOOTH, 2=SHARP, 3=BILINEAR, 4=SWITCHABLE

        auto read_color_config = [&]() {
            if (profile >= 2) (void)br.read(1); // ten_or_twelve_bit
            uint32_t cspace = br.read(3);
            if (cspace == 1) cs = ColorSpace::Bt601;
            else if (cspace == 2) cs = ColorSpace::Bt709;
            if (cspace != 7) {
                uint32_t crange = br.read(1);
                if (crange == 1 && cspace == 1) cs = ColorSpace::FullRangeBt601;
                if (profile == 1 || profile == 3) {
                    (void)br.read(1); (void)br.read(1); (void)br.read(1);
                }
            } else if (profile == 1 || profile == 3) {
                (void)br.read(1);
            }
        };

        auto read_render_size = [&]() {
            if (br.read(1)) { (void)br.read(16); (void)br.read(16); }
        };

        auto read_frame_size = [&]() {
            w = br.read(16) + 1u;
            h = br.read(16) + 1u;
            read_render_size();
        };

        if (is_keyframe) {
            if (br.read(8) != 0x49 || br.read(8) != 0x83 || br.read(8) != 0x42) return false;
            read_color_config();
            read_frame_size();
        } else {
            intra_only = (!show_frame) ? (br.read(1) != 0) : false;
            if (!error_resilient) reset_frame_ctx = br.read(2);
            if (intra_only) {
                if (br.read(8) != 0x49 || br.read(8) != 0x83 || br.read(8) != 0x42) return false;
                if (profile > 0) read_color_config();
                refresh_flags = static_cast<uint8_t>(br.read(8));
                read_frame_size();
            } else {
                refresh_flags = static_cast<uint8_t>(br.read(8));
                for (int i = 0; i < 3; ++i) {
                    ref_idx[i] = static_cast<uint8_t>(br.read(3));
                    ref_sign_bias[i + 1] = static_cast<uint8_t>(br.read(1));
                }
                bool found_size = false;
                for (int i = 0; i < 3; ++i) {
                    if (br.read(1)) {
                        w = ref_pool_[ref_idx[i]].w;
                        h = ref_pool_[ref_idx[i]].h;
                        found_size = (w > 0 && h > 0);
                        break;
                    }
                }
                if (!found_size) {
                    w = br.read(16) + 1u;
                    h = br.read(16) + 1u;
                }
                read_render_size();
                allow_high_precision_mv = br.read(1) != 0;
                if (br.read(1)) {
                    interp_filter = 4; // SWITCHABLE
                } else {
                    static constexpr int kLitToFilter[4] = { 1, 0, 2, 3 };
                    interp_filter = kLitToFilter[br.read(2) & 3u];
                }
            }
        }

        if (w == 0 || h == 0 || w > 8192 || h > 8192) return false;
        width_ = w;
        height_ = h;

        bool refresh_frame_context = false;
        bool frame_parallel_mode = error_resilient;
        if (!error_resilient) {
            refresh_frame_context = br.read(1) != 0;
            frame_parallel_mode = br.read(1) != 0;
        }
        (void)frame_parallel_mode;
        uint32_t frame_context_idx = br.read(2);

        if (is_keyframe || intra_only || error_resilient) {
            reset_past_independence();
            if (is_keyframe || error_resilient || reset_frame_ctx == 3) {
                for (auto& fc : frame_ctx_) fc.reset_defaults();
            } else if (reset_frame_ctx == 2) {
                frame_ctx_[frame_context_idx].reset_defaults();
            }
            frame_context_idx = 0;
        }

        // Loop filter params (§6.2.8)
        const int lf_level = static_cast<int>(br.read(6));
        const int lf_sharpness = static_cast<int>(br.read(3));
        const bool lf_delta_enabled = br.read(1) != 0;
        if (lf_delta_enabled) {
            if (br.read(1)) { // lf_delta_update
                for (int i = 0; i < 4; ++i) if (br.read(1)) lf_ref_deltas_[i] = br.read_signed(6);
                for (int i = 0; i < 2; ++i) if (br.read(1)) lf_mode_deltas_[i] = br.read_signed(6);
            }
        }

        // Quantization params (§6.2.9)
        const int base_q = static_cast<int>(br.read(8));
        const int dq_ydc = br.read(1) ? br.read_signed(4) : 0;
        const int dq_uvdc = br.read(1) ? br.read_signed(4) : 0;
        const int dq_uvac = br.read(1) ? br.read_signed(4) : 0;
        const bool lossless = (base_q == 0 && dq_ydc == 0 && dq_uvdc == 0 && dq_uvac == 0);

        // Segmentation params (§6.2.10)
        seg_enabled_ = br.read(1) != 0;
        if (seg_enabled_) {
            const bool update_map = br.read(1) != 0;
            if (update_map) {
                for (int i = 0; i < 7; ++i) seg_tree_probs_[i] = br.read(1) ? static_cast<uint8_t>(br.read(8)) : 255;
                seg_temporal_update_ = br.read(1) != 0;
                for (int i = 0; i < 3; ++i) {
                    seg_pred_probs_[i] = (seg_temporal_update_ && br.read(1)) ? static_cast<uint8_t>(br.read(8)) : 255;
                }
            }
            if (br.read(1)) { // update_data
                seg_abs_or_delta_ = br.read(1) != 0;
                static constexpr uint8_t kSegBits[4] = {8, 6, 2, 0};
                static constexpr bool kSegSign[4] = {true, true, false, false};
                for (int s = 0; s < 8; ++s) {
                    for (int f = 0; f < 4; ++f) {
                        seg_feat_enabled_[s][f] = br.read(1) != 0;
                        seg_feat_data_[s][f] = 0;
                        if (seg_feat_enabled_[s][f] && kSegBits[f] > 0) {
                            seg_feat_data_[s][f] = kSegSign[f] ? br.read_signed(kSegBits[f])
                                                               : static_cast<int>(br.read(kSegBits[f]));
                        }
                    }
                }
            }
        }

        // Tile info (§6.2.11)
        const uint32_t sb_cols = (w + 63u) >> 6;
        uint32_t min_log2 = 0;
        while ((64u << min_log2) < sb_cols) ++min_log2;
        uint32_t max_log2 = 1;
        while ((sb_cols >> max_log2) >= 4u) ++max_log2;
        --max_log2;
        uint32_t tile_cols_log2 = min_log2;
        while (tile_cols_log2 < max_log2 && br.read(1)) ++tile_cols_log2;
        uint32_t tile_rows_log2 = br.read(1);
        if (tile_rows_log2) tile_rows_log2 += br.read(1);

        const uint32_t header_size = br.read(16);
        br.byte_align();
        const size_t comp_hdr_off = br.byte_pos();
        if (comp_hdr_off + header_size > pkt.data.size()) return false;

        // 2. VP9 §6.3 Compressed Header Parsing
        vp9_detail::FrameContext ctx = frame_ctx_[frame_context_idx];
        int tx_mode = lossless ? 0 : 4; // 0=4x4, 1=8x8, 2=16x16, 3=32x32, 4=SELECT
        int ref_mode = 0; // 0=SINGLE, 1=COMPOUND, 2=SELECT
        int comp_fixed_ref = 1;
        int comp_var_ref[2] = { 2, 3 };

        if (header_size > 0) {
            vp9_detail::BoolDecoder cbd(pkt.data.data() + comp_hdr_off, header_size, true);
            if (!lossless) {
                tx_mode = static_cast<int>(cbd.read_lit(2));
                if (tx_mode == 3) tx_mode += static_cast<int>(cbd.read_lit(1));
            }
            if (tx_mode == 4) {
                for (int i = 0; i < 2; ++i)
                    ctx.tx_probs_8x8[i][0] = vp9_detail::diff_update_prob(cbd, ctx.tx_probs_8x8[i][0]);
                for (int i = 0; i < 2; ++i)
                    for (int j = 0; j < 2; ++j)
                        ctx.tx_probs_16x16[i][j] = vp9_detail::diff_update_prob(cbd, ctx.tx_probs_16x16[i][j]);
                for (int i = 0; i < 2; ++i)
                    for (int j = 0; j < 3; ++j)
                        ctx.tx_probs_32x32[i][j] = vp9_detail::diff_update_prob(cbd, ctx.tx_probs_32x32[i][j]);
            }

            // Coefficient probabilities
            const int max_tx_sz = (tx_mode == 4) ? 3 : tx_mode;
            for (int ts = 0; ts <= max_tx_sz; ++ts) {
                if (cbd.read_bool(128)) {
                    for (int pt = 0; pt < 2; ++pt) {
                        for (int rt = 0; rt < 2; ++rt) {
                            for (int b = 0; b < 6; ++b) {
                                const int max_c = (b == 0) ? 3 : 6;
                                for (int c = 0; c < max_c; ++c) {
                                    for (int m = 0; m < 3; ++m) {
                                        ctx.coef_probs[ts][pt][rt][b][c][m] =
                                            vp9_detail::diff_update_prob(cbd, ctx.coef_probs[ts][pt][rt][b][c][m]);
                                    }
                                }
                            }
                        }
                    }
                }
            }

            // Skip probs
            for (int i = 0; i < 3; ++i) ctx.skip_prob[i] = vp9_detail::diff_update_prob(cbd, ctx.skip_prob[i]);

            if (!intra_only) {
                for (int i = 0; i < 7; ++i)
                    for (int j = 0; j < 3; ++j)
                        ctx.inter_mode_probs[i][j] = vp9_detail::diff_update_prob(cbd, ctx.inter_mode_probs[i][j]);
                if (interp_filter == 4) {
                    for (int i = 0; i < 4; ++i)
                        for (int j = 0; j < 2; ++j)
                            ctx.interp_filter_probs[i][j] = vp9_detail::diff_update_prob(cbd, ctx.interp_filter_probs[i][j]);
                }
                for (int i = 0; i < 4; ++i)
                    ctx.is_inter_prob[i] = vp9_detail::diff_update_prob(cbd, ctx.is_inter_prob[i]);

                // Frame reference mode (§6.3.10)
                const bool allow_comp = (ref_sign_bias[1] != ref_sign_bias[2]) || (ref_sign_bias[1] != ref_sign_bias[3]);
                if (allow_comp) {
                    if (ref_sign_bias[1] == ref_sign_bias[2]) {
                        comp_fixed_ref = 3; comp_var_ref[0] = 1; comp_var_ref[1] = 2;
                    } else if (ref_sign_bias[1] == ref_sign_bias[3]) {
                        comp_fixed_ref = 2; comp_var_ref[0] = 1; comp_var_ref[1] = 3;
                    } else {
                        comp_fixed_ref = 1; comp_var_ref[0] = 2; comp_var_ref[1] = 3;
                    }
                    if (!cbd.read_bool(128)) ref_mode = 0;
                    else ref_mode = cbd.read_bool(128) ? 2 : 1;
                } else {
                    ref_mode = 0;
                }
                if (ref_mode == 2) {
                    for (int i = 0; i < 5; ++i)
                        ctx.comp_mode_prob[i] = vp9_detail::diff_update_prob(cbd, ctx.comp_mode_prob[i]);
                }
                if (ref_mode != 1) {
                    for (int i = 0; i < 5; ++i)
                        for (int j = 0; j < 2; ++j)
                            ctx.single_ref_prob[i][j] = vp9_detail::diff_update_prob(cbd, ctx.single_ref_prob[i][j]);
                }
                if (ref_mode != 0) {
                    for (int i = 0; i < 5; ++i)
                        ctx.comp_ref_prob[i] = vp9_detail::diff_update_prob(cbd, ctx.comp_ref_prob[i]);
                }
                for (int i = 0; i < 4; ++i)
                    for (int j = 0; j < 9; ++j)
                        ctx.y_mode_probs[i][j] = vp9_detail::diff_update_prob(cbd, ctx.y_mode_probs[i][j]);
                for (int i = 0; i < 16; ++i)
                    for (int j = 0; j < 3; ++j)
                        ctx.partition_probs[i][j] = vp9_detail::diff_update_prob(cbd, ctx.partition_probs[i][j]);

                // MV probs (§6.3.14)
                for (int j = 0; j < 3; ++j) ctx.mv.joints[j] = vp9_detail::update_mv_prob(cbd, ctx.mv.joints[j]);
                for (int i = 0; i < 2; ++i) {
                    ctx.mv.sign[i] = vp9_detail::update_mv_prob(cbd, ctx.mv.sign[i]);
                    for (int j = 0; j < 10; ++j) ctx.mv.classes[i][j] = vp9_detail::update_mv_prob(cbd, ctx.mv.classes[i][j]);
                    ctx.mv.class0[i] = vp9_detail::update_mv_prob(cbd, ctx.mv.class0[i]);
                    for (int j = 0; j < 10; ++j) ctx.mv.bits[i][j] = vp9_detail::update_mv_prob(cbd, ctx.mv.bits[i][j]);
                }
                for (int i = 0; i < 2; ++i) {
                    for (int j = 0; j < 2; ++j)
                        for (int k = 0; k < 3; ++k)
                            ctx.mv.class0_fr[i][j][k] = vp9_detail::update_mv_prob(cbd, ctx.mv.class0_fr[i][j][k]);
                    for (int k = 0; k < 3; ++k)
                        ctx.mv.fr[i][k] = vp9_detail::update_mv_prob(cbd, ctx.mv.fr[i][k]);
                }
                if (allow_high_precision_mv) {
                    for (int i = 0; i < 2; ++i) {
                        ctx.mv.class0_hp[i] = vp9_detail::update_mv_prob(cbd, ctx.mv.class0_hp[i]);
                        ctx.mv.hp[i] = vp9_detail::update_mv_prob(cbd, ctx.mv.hp[i]);
                    }
                }
            }
        }

        // 3. Allocate padded YUV420p frame (padded to 64px superblock boundaries)
        YuvPlaneFrame cur;
        cur.w = w; cur.h = h; cur.cs = cs;
        const uint32_t pad_w = (w + 63u) & ~63u;
        const uint32_t pad_h = (h + 63u) & ~63u;
        cur.y_stride = pad_w;
        cur.c_stride = pad_w >> 1;
        cur.y.assign(static_cast<size_t>(cur.y_stride) * pad_h, 128);
        cur.u.assign(static_cast<size_t>(cur.c_stride) * (pad_h >> 1), 128);
        cur.v.assign(static_cast<size_t>(cur.c_stride) * (pad_h >> 1), 128);

        // Per-MI (8x8) block metadata for context, MV prediction, and loop filtering
        const uint32_t mi_cols = (w + 7u) >> 3;
        const uint32_t mi_rows = (h + 7u) >> 3;
        const uint32_t sb64_cols = (mi_cols + 7u) >> 3;
        const uint32_t sb64_rows = (mi_rows + 7u) >> 3;

        FrameState fs;
        fs.cur = &cur;
        fs.ctx = &ctx;
        fs.mi_cols = mi_cols;
        fs.mi_rows = mi_rows;
        fs.intra_only = intra_only;
        fs.lossless = lossless;
        fs.tx_mode = tx_mode;
        fs.ref_mode = ref_mode;
        fs.comp_fixed_ref = comp_fixed_ref;
        fs.comp_var_ref[0] = comp_var_ref[0];
        fs.comp_var_ref[1] = comp_var_ref[1];
        fs.interp_filter = interp_filter;
        fs.allow_hp_mv = allow_high_precision_mv;
        fs.base_q = base_q;
        fs.dq_ydc = dq_ydc;
        fs.dq_uvdc = dq_uvdc;
        fs.dq_uvac = dq_uvac;
        for (int i = 0; i < 3; ++i) fs.ref_idx[i] = ref_idx[i];
        fs.mi_grid.assign(static_cast<size_t>(mi_rows) * mi_cols, MiInfo{});
        fs.above_part.assign(mi_cols, 0);
        fs.left_part.assign(mi_rows, 0);
        fs.above_nz_y.assign(mi_cols * 2u, 0);
        fs.left_nz_y.assign(mi_rows * 2u, 0);
        fs.above_nz_u.assign(mi_cols, 0);
        fs.left_nz_u.assign(mi_rows, 0);
        fs.above_nz_v.assign(mi_cols, 0);
        fs.left_nz_v.assign(mi_rows, 0);

        // 4. VP9 §6.4 Multi-Tile Decoding (4-byte BE tile sizes for multi-tile frames)
        const uint32_t tile_cols = 1u << tile_cols_log2;
        const uint32_t tile_rows = 1u << tile_rows_log2;
        const uint8_t* ptr = pkt.data.data() + comp_hdr_off + header_size;
        size_t rem = pkt.data.size() - (comp_hdr_off + header_size);

        auto tile_col_start = [&](uint32_t c) -> uint32_t {
            return std::min(mi_cols, ((c * sb64_cols) >> tile_cols_log2) << 3);
        };
        auto tile_row_start = [&](uint32_t r) -> uint32_t {
            return std::min(mi_rows, ((r * sb64_rows) >> tile_rows_log2) << 3);
        };

        for (uint32_t tr = 0; tr < tile_rows; ++tr) {
            const uint32_t r0 = tile_row_start(tr);
            const uint32_t r1 = tile_row_start(tr + 1u);
            for (uint32_t tc = 0; tc < tile_cols; ++tc) {
                const uint32_t c0 = tile_col_start(tc);
                const uint32_t c1 = tile_col_start(tc + 1u);
                const bool last_tile = (tr + 1u == tile_rows && tc + 1u == tile_cols);
                size_t tile_sz = rem;
                if (!last_tile) {
                    if (rem < 4) { tile_sz = rem; }
                    else {
                        tile_sz = abi::rd_be32(ptr);
                        ptr += 4; rem -= 4;
                        if (tile_sz > rem) tile_sz = rem;
                    }
                }
                vp9_detail::BoolDecoder bd(ptr, tile_sz, true);
                ptr += tile_sz;
                rem -= tile_sz;

                // Reset tile contexts
                fs.tile_r0 = r0; fs.tile_r1 = r1;
                fs.tile_c0 = c0; fs.tile_c1 = c1;
                std::fill(fs.above_part.begin() + c0, fs.above_part.begin() + c1, uint8_t(0));
                std::fill(fs.above_nz_y.begin() + c0 * 2u, fs.above_nz_y.begin() + c1 * 2u, uint8_t(0));
                std::fill(fs.above_nz_u.begin() + c0, fs.above_nz_u.begin() + c1, uint8_t(0));
                std::fill(fs.above_nz_v.begin() + c0, fs.above_nz_v.begin() + c1, uint8_t(0));

                for (uint32_t r = r0; r < r1; r += 8u) {
                    std::fill(fs.left_part.begin() + r, fs.left_part.begin() + std::min(r + 8u, r1), uint8_t(0));
                    std::fill(fs.left_nz_y.begin() + r * 2u, fs.left_nz_y.begin() + std::min(r + 8u, r1) * 2u, uint8_t(0));
                    std::fill(fs.left_nz_u.begin() + r, fs.left_nz_u.begin() + std::min(r + 8u, r1), uint8_t(0));
                    std::fill(fs.left_nz_v.begin() + r, fs.left_nz_v.begin() + std::min(r + 8u, r1), uint8_t(0));
                    for (uint32_t c = c0; c < c1; c += 8u) {
                        decode_partition(fs, bd, r, c, 3); // 64x64 SB (bsl = 3)
                    }
                }
            }
        }

        // 5. VP9 §8.8 In-Loop Deblocking Filter
        if (lf_level > 0 && !lossless) {
            apply_loop_filter(fs, lf_level, lf_sharpness, lf_delta_enabled);
        }

        // 6. Persist frame context & update 8-slot DPB
        if (refresh_frame_context && !error_resilient) {
            frame_ctx_[frame_context_idx] = ctx;
        }
        for (int i = 0; i < 8; ++i) {
            if (refresh_flags & (1u << i)) ref_pool_[static_cast<size_t>(i)] = cur;
        }
        return emit_frame(cur, pkt, out);
    }

private:
    struct YuvPlaneFrame {
        uint32_t w = 0, h = 0;
        uint32_t y_stride = 0, c_stride = 0;
        ColorSpace cs = ColorSpace::Bt709;
        std::vector<uint8_t> y, u, v;
    };

    struct MiInfo {
        uint8_t mode = 0;         // 0..9 intra, 10..13 inter
        uint8_t uv_mode = 0;
        uint8_t sub_modes[4]{};   // for 4x4 / 8x4 / 4x8 sub-blocks
        uint8_t ref[2] = { 0, 0 };// 0=INTRA, 1=LAST, 2=GOLDEN, 3=ALTREF
        uint8_t skip = 0;
        uint8_t tx_size = 0;      // 0..3
        uint8_t seg_id = 0;
        uint8_t bw_mi = 1, bh_mi = 1;
        int16_t mv_x[2] = { 0, 0 }; // 1/8 pel (VP9)
        int16_t mv_y[2] = { 0, 0 };
    };

    struct FrameState {
        YuvPlaneFrame* cur = nullptr;
        vp9_detail::FrameContext* ctx = nullptr;
        uint32_t mi_cols = 0, mi_rows = 0;
        uint32_t tile_r0 = 0, tile_r1 = 0, tile_c0 = 0, tile_c1 = 0;
        bool intra_only = true;
        bool lossless = false;
        int tx_mode = 0;
        int ref_mode = 0;
        int comp_fixed_ref = 1;
        int comp_var_ref[2] = { 2, 3 };
        int interp_filter = 0;
        bool allow_hp_mv = false;
        int base_q = 0, dq_ydc = 0, dq_uvdc = 0, dq_uvac = 0;
        uint8_t ref_idx[3]{};
        std::vector<MiInfo> mi_grid;
        std::vector<uint8_t> above_part, left_part;
        std::vector<uint8_t> above_nz_y, left_nz_y;
        std::vector<uint8_t> above_nz_u, left_nz_u;
        std::vector<uint8_t> above_nz_v, left_nz_v;
    };

    void reset_past_independence() {
        lf_ref_deltas_[0] = 1; lf_ref_deltas_[1] = 0; lf_ref_deltas_[2] = -1; lf_ref_deltas_[3] = -1;
        lf_mode_deltas_[0] = 0; lf_mode_deltas_[1] = 0;
        seg_enabled_ = false;
        seg_temporal_update_ = false;
        seg_abs_or_delta_ = false;
        for (int i = 0; i < 7; ++i) seg_tree_probs_[i] = 255;
        for (int i = 0; i < 3; ++i) seg_pred_probs_[i] = 255;
        for (int s = 0; s < 8; ++s) {
            for (int f = 0; f < 4; ++f) {
                seg_feat_enabled_[s][f] = false;
                seg_feat_data_[s][f] = 0;
            }
        }
    }

    int get_block_q(int seg_id, int base_q) const {
        if (!seg_enabled_ || !seg_feat_enabled_[seg_id & 7][0]) return std::clamp(base_q, 0, 255);
        int v = seg_feat_data_[seg_id & 7][0];
        return std::clamp(seg_abs_or_delta_ ? v : (base_q + v), 0, 255);
    }

    // VP9 §6.4.2 Recursive 64x64 Superblock Partition Tree
    void decode_partition(FrameState& fs, vp9_detail::BoolDecoder& bd,
                          uint32_t r, uint32_t c, int bsl) {
        if (r >= fs.mi_rows || c >= fs.mi_cols) return;
        const uint32_t num_mi = 1u << bsl; // 8, 4, 2, 1
        const uint32_t half = num_mi >> 1; // 4, 2, 1, 0
        const bool has_rows = (r + half) < fs.mi_rows;
        const bool has_cols = (c + half) < fs.mi_cols;

        int part = 0; // 0=NONE, 1=HORZ, 2=VERT, 3=SPLIT
        if (bd.eof()) {
            part = (has_rows && has_cols) ? 0 : (bsl > 0 ? 3 : 0);
        } else {
            uint8_t above = 0, left = 0;
            for (uint32_t i = 0; i < num_mi && (c + i) < fs.tile_c1; ++i)
                above |= (fs.above_part[c + i] >> bsl) & 1u;
            for (uint32_t i = 0; i < num_mi && (r + i) < fs.tile_r1; ++i)
                left |= (fs.left_part[r + i] >> bsl) & 1u;
            const int pctx = bsl * 4 + static_cast<int>(left) * 2 + static_cast<int>(above);
            const uint8_t* probs = fs.intra_only ? vp9_detail::kKfPartitionProbs[pctx]
                                                 : fs.ctx->partition_probs[pctx];
            if (has_rows && has_cols) {
                part = bd.read_tree(vp9_detail::kPartitionTree, probs);
            } else if (!has_rows && has_cols) {
                part = bd.read_bool(probs[2]) ? 3 : 1;
            } else if (has_rows && !has_cols) {
                part = bd.read_bool(probs[2]) ? 3 : 2;
            } else {
                part = (bsl > 0) ? 3 : 0;
            }
        }

        if (bsl == 0) {
            // 8x8 block or sub-8x8 (8x4, 4x8, 4x4)
            decode_block(fs, bd, r, c, 1, 1, part);
            return;
        }

        if (part == 0) { // PARTITION_NONE
            decode_block(fs, bd, r, c, num_mi, num_mi, 0);
        } else if (part == 1) { // PARTITION_HORZ
            decode_block(fs, bd, r, c, num_mi, half, 0);
            if (has_rows) decode_block(fs, bd, r + half, c, num_mi, half, 0);
        } else if (part == 2) { // PARTITION_VERT
            decode_block(fs, bd, r, c, half, num_mi, 0);
            if (has_cols) decode_block(fs, bd, r, c + half, half, num_mi, 0);
        } else { // PARTITION_SPLIT
            decode_partition(fs, bd, r, c, bsl - 1);
            decode_partition(fs, bd, r, c + half, bsl - 1);
            decode_partition(fs, bd, r + half, c, bsl - 1);
            decode_partition(fs, bd, r + half, c + half, bsl - 1);
        }
    }

    static uint8_t part_mask_for_dim(uint32_t dim_px) {
        if (dim_px >= 64) return 0x00u;
        if (dim_px >= 32) return 0x08u;
        if (dim_px >= 16) return 0x0Cu;
        if (dim_px >= 8)  return 0x0Eu;
        return 0x0Fu;
    }

    int decode_mv_comp(const vp9_detail::MvProbs& mp, vp9_detail::BoolDecoder& bd,
                       int comp, bool hp) const {
        const int sign = bd.read_bool(mp.sign[comp]);
        const int cls = bd.read_tree(vp9_detail::kMvClassTree, mp.classes[comp]);
        int mag = 0;
        if (cls == 0) {
            const int d = bd.read_bool(mp.class0[comp]);
            const int fr = bd.read_tree(vp9_detail::kMvFrTree, mp.class0_fr[comp][d]);
            const int hp_b = hp ? bd.read_bool(mp.class0_hp[comp]) : 1;
            mag = ((d << 3) | (fr << 1) | hp_b) + 1;
        } else {
            int d = 0;
            for (int i = 0; i < cls; ++i) d |= bd.read_bool(mp.bits[comp][i]) << i;
            const int fr = bd.read_tree(vp9_detail::kMvFrTree, mp.fr[comp]);
            const int hp_b = hp ? bd.read_bool(mp.hp[comp]) : 1;
            mag = ((d << 3) | (fr << 1) | hp_b) + (1 << (cls + 3)) + 1;
        }
        return sign ? -mag : mag;
    }

    void decode_mv_diff(const vp9_detail::MvProbs& mp, vp9_detail::BoolDecoder& bd,
                        bool hp, int16_t& dvx, int16_t& dvy) const {
        const int joint = bd.read_tree(vp9_detail::kMvJointTree, mp.joints);
        dvy = (joint >= 2) ? static_cast<int16_t>(decode_mv_comp(mp, bd, 0, hp)) : 0;
        dvx = (joint == 1 || joint == 3) ? static_cast<int16_t>(decode_mv_comp(mp, bd, 1, hp)) : 0;
    }

    void find_mv_refs(const FrameState& fs, uint32_t r, uint32_t c, uint32_t bw_mi, uint32_t bh_mi,
                      uint8_t ref_frame, int16_t& nearest_x, int16_t& nearest_y,
                      int16_t& near_x, int16_t& near_y, int& mode_ctx) const {
        static constexpr int kOff[8][2] = {
            {0, -1}, {-1, 0}, {1, -1}, {-1, 1}, {-1, -1}, {0, -2}, {-2, 0}, {-2, -2}
        };
        int16_t cand_x[4]{}, cand_y[4]{};
        int cand_w[4]{};
        int n_cand = 0;
        int same_cnt = 0;
        int zero_cnt = 0;
        for (int i = 0; i < 8; ++i) {
            int nr = static_cast<int>(r) + kOff[i][0];
            int nc = static_cast<int>(c) + kOff[i][1];
            if (nr < static_cast<int>(fs.tile_r0) || nc < static_cast<int>(fs.tile_c0) ||
                nr >= static_cast<int>(fs.mi_rows) || nc >= static_cast<int>(fs.mi_cols)) continue;
            const MiInfo& mi = fs.mi_grid[static_cast<size_t>(nr) * fs.mi_cols + static_cast<size_t>(nc)];
            if (mi.ref[0] == 0) continue;
            for (int k = 0; k < 2; ++k) {
                if (mi.ref[k] != ref_frame) continue;
                ++same_cnt;
                int16_t mx = mi.mv_x[k], my = mi.mv_y[k];
                if (mx == 0 && my == 0) ++zero_cnt;
                bool found = false;
                for (int j = 0; j < n_cand; ++j) {
                    if (cand_x[j] == mx && cand_y[j] == my) { cand_w[j] += (i < 2 ? 2 : 1); found = true; break; }
                }
                if (!found && n_cand < 4) {
                    cand_x[n_cand] = mx; cand_y[n_cand] = my; cand_w[n_cand] = (i < 2 ? 2 : 1);
                    ++n_cand;
                }
            }
        }
        (void)bw_mi; (void)bh_mi;
        if (n_cand >= 2 && cand_w[1] > cand_w[0]) {
            std::swap(cand_x[0], cand_x[1]);
            std::swap(cand_y[0], cand_y[1]);
        }
        nearest_x = (n_cand >= 1) ? cand_x[0] : 0;
        nearest_y = (n_cand >= 1) ? cand_y[0] : 0;
        near_x = (n_cand >= 2) ? cand_x[1] : 0;
        near_y = (n_cand >= 2) ? cand_y[1] : 0;
        if (same_cnt == 0) mode_ctx = 0;
        else if (zero_cnt == same_cnt) mode_ctx = 1;
        else if (n_cand == 1) mode_ctx = 2;
        else mode_ctx = std::min(6, 2 + n_cand);
    }

    // VP9 §6.4.11 Coefficient Token Tree Decoder
    bool decode_tx_block(FrameState& fs, vp9_detail::BoolDecoder& bd,
                         int plane, int tx_size, int tx_type, bool is_inter,
                         uint32_t x4, uint32_t y4, int16_t dq_dc, int16_t dq_ac,
                         uint8_t* dst, ptrdiff_t stride) {
        const int n = 4 << tx_size;
        const int n_coefs = n * n;
        const auto& st = vp9_detail::scan_tables();
        const auto& scan = st.scan[tx_size];
        const auto& nb0 = st.nb0[tx_size];
        const auto& nb1 = st.nb1[tx_size];

        auto& above_nz = (plane == 0) ? fs.above_nz_y : (plane == 1 ? fs.above_nz_u : fs.above_nz_v);
        auto& left_nz  = (plane == 0) ? fs.left_nz_y  : (plane == 1 ? fs.left_nz_u  : fs.left_nz_v);
        const uint32_t step4 = 1u << tx_size;

        int ctx0 = 0;
        for (uint32_t i = 0; i < step4 && (x4 + i) < above_nz.size(); ++i) ctx0 |= above_nz[x4 + i];
        int ctxl = 0;
        for (uint32_t i = 0; i < step4 && (y4 + i) < left_nz.size(); ++i) ctxl |= left_nz[y4 + i];
        int init_ctx = (ctx0 ? 1 : 0) + (ctxl ? 1 : 0);

        int32_t qcoef[1024]{};
        uint8_t tcache[1024]{};
        bool more_coefs = true;
        int eob = 0;
        const int pt = (plane == 0) ? 0 : 1;
        const int rt = is_inter ? 1 : 0;

        for (int c = 0; c < n_coefs; ++c) {
            if (bd.eof()) break;
            const int band = vp9_detail::coef_band(tx_size, c);
            const int ctx = (c == 0) ? init_ctx
                : ((1 + static_cast<int>(tcache[nb0[static_cast<size_t>(c)]]) +
                        static_cast<int>(tcache[nb1[static_cast<size_t>(c)]])) >> 1);
            const uint8_t* probs = fs.ctx->coef_probs[tx_size][pt][rt][band][ctx];

            if (more_coefs) {
                if (!bd.read_bool(probs[0])) break; // DCT_EOB_TOKEN
            }
            if (!bd.read_bool(probs[1])) { // ZERO_TOKEN
                more_coefs = false;
                continue;
            }
            more_coefs = true;

            int abs_val = 0;
            if (!bd.read_bool(probs[2])) {
                abs_val = 1; // ONE_TOKEN
            } else {
                const auto& tp = vp9_detail::pareto_tail_probs(probs[2]);
                if (!bd.read_bool(tp[0])) {
                    if (!bd.read_bool(tp[1])) abs_val = 2;
                    else abs_val = bd.read_bool(tp[2]) ? 4 : 3;
                } else {
                    auto read_cat = [&](int base, const uint8_t* cp, int nbits) {
                        int ex = 0;
                        for (int b = 0; b < nbits; ++b) ex = (ex << 1) | bd.read_bool(cp[b]);
                        return base + ex;
                    };
                    static constexpr uint8_t kC1[1] = {159};
                    static constexpr uint8_t kC2[2] = {165, 145};
                    static constexpr uint8_t kC3[3] = {173, 148, 140};
                    static constexpr uint8_t kC4[4] = {176, 155, 140, 135};
                    static constexpr uint8_t kC5[5] = {180, 157, 141, 134, 130};
                    static constexpr uint8_t kC6[14] = {254, 254, 254, 252, 249, 243, 230, 196, 177, 153, 140, 133, 130, 129};
                    if (!bd.read_bool(tp[3])) {
                        abs_val = !bd.read_bool(tp[4]) ? read_cat(5, kC1, 1) : read_cat(7, kC2, 2);
                    } else if (!bd.read_bool(tp[5])) {
                        abs_val = !bd.read_bool(tp[6]) ? read_cat(11, kC3, 3) : read_cat(19, kC4, 4);
                    } else {
                        abs_val = !bd.read_bool(tp[7]) ? read_cat(35, kC5, 5) : read_cat(67, kC6, 14);
                    }
                }
            }
            const int sign = bd.read_bool(128);
            const int pos = scan[static_cast<size_t>(c)];
            const int dq = (c == 0) ? dq_dc : dq_ac;
            int32_t deq = (abs_val * dq) / ((tx_size == 3) ? 2 : 1);
            qcoef[pos] = sign ? -deq : deq;
            tcache[pos] = vp9_detail::energy_class(abs_val);
            eob = c + 1;
        }

        const uint8_t nz = (eob > 0) ? 1u : 0u;
        for (uint32_t i = 0; i < step4 && (x4 + i) < above_nz.size(); ++i) above_nz[x4 + i] = nz;
        for (uint32_t i = 0; i < step4 && (y4 + i) < left_nz.size(); ++i) left_nz[y4 + i] = nz;

        if (eob > 0) {
            vp9_detail::itxfm_add(dst, stride, qcoef, tx_size, tx_type, fs.lossless);
            return true;
        }
        return false;
    }

    // Arbitrary-size bilinear MC (single or compound) via shared dsp_ops().mc_bilinear_row
    static void mc_block(const YuvPlaneFrame& ref, uint8_t* dst_y, ptrdiff_t y_stride,
                         uint8_t* dst_u, uint8_t* dst_v, ptrdiff_t c_stride,
                         uint32_t x0, uint32_t y0, uint32_t bw, uint32_t bh,
                         int mvx_8th, int mvy_8th, bool compound_avg) {
        // VP9 MVs are in 1/8-pel units; mc_bilinear_row takes 1/16-pel weights (fx, fy in 0..15)
        const int mvx16 = mvx_8th * 2;
        const int mvy16 = mvy_8th * 2;
        const int ix = static_cast<int>(x0) + (mvx16 >> 4);
        const int iy = static_cast<int>(y0) + (mvy16 >> 4);
        const int fx = mvx16 & 15, fy = mvy16 & 15;
        const int max_x = std::max(0, static_cast<int>(ref.w) - 1);
        const int max_y = std::max(0, static_cast<int>(ref.h) - 1);
        const ptrdiff_t ry_s = static_cast<ptrdiff_t>(ref.y_stride);
        uint8_t r0[66], r1[66], tmp[64];

        for (uint32_t r = 0; r < bh; ++r) {
            const int sy0 = std::clamp(iy + static_cast<int>(r), 0, max_y);
            const int sy1 = std::clamp(sy0 + 1, 0, max_y);
            const uint8_t* src0 = ref.y.data() + static_cast<ptrdiff_t>(sy0) * ry_s;
            const uint8_t* src1 = ref.y.data() + static_cast<ptrdiff_t>(sy1) * ry_s;
            for (uint32_t c = 0; c <= bw; ++c) {
                const int sx = std::clamp(ix + static_cast<int>(c), 0, max_x);
                r0[c] = src0[sx];
                r1[c] = src1[sx];
            }
            uint8_t* out_row = dst_y + static_cast<ptrdiff_t>(r) * y_stride;
            if (!compound_avg) {
                dsp_ops().mc_bilinear_row(out_row, r0, r1, bw, fx, fy);
            } else {
                dsp_ops().mc_bilinear_row(tmp, r0, r1, bw, fx, fy);
                for (uint32_t c = 0; c < bw; ++c) {
                    out_row[c] = static_cast<uint8_t>((static_cast<int>(out_row[c]) + static_cast<int>(tmp[c]) + 1) >> 1);
                }
            }
        }

        const uint32_t cw = std::max(1u, bw >> 1);
        const uint32_t ch = std::max(1u, bh >> 1);
        const int cix = static_cast<int>(x0 >> 1) + (mvx16 >> 5);
        const int ciy = static_cast<int>(y0 >> 1) + (mvy16 >> 5);
        const int cfx = (mvx16 >> 1) & 15, cfy = (mvy16 >> 1) & 15;
        const int cmax_x = std::max(0, static_cast<int>((ref.w + 1u) >> 1) - 1);
        const int cmax_y = std::max(0, static_cast<int>((ref.h + 1u) >> 1) - 1);
        const ptrdiff_t rc_s = static_cast<ptrdiff_t>(ref.c_stride);

        auto mc_c = [&](const std::vector<uint8_t>& rp, uint8_t* cp) {
            uint8_t cr0[34], cr1[34], ctmp[32];
            for (uint32_t r = 0; r < ch; ++r) {
                const int sy0 = std::clamp(ciy + static_cast<int>(r), 0, cmax_y);
                const int sy1 = std::clamp(sy0 + 1, 0, cmax_y);
                const uint8_t* src0 = rp.data() + static_cast<ptrdiff_t>(sy0) * rc_s;
                const uint8_t* src1 = rp.data() + static_cast<ptrdiff_t>(sy1) * rc_s;
                for (uint32_t c = 0; c <= cw; ++c) {
                    const int sx = std::clamp(cix + static_cast<int>(c), 0, cmax_x);
                    cr0[c] = src0[sx];
                    cr1[c] = src1[sx];
                }
                uint8_t* out_row = cp + static_cast<ptrdiff_t>(r) * c_stride;
                if (!compound_avg) {
                    dsp_ops().mc_bilinear_row(out_row, cr0, cr1, cw, cfx, cfy);
                } else {
                    dsp_ops().mc_bilinear_row(ctmp, cr0, cr1, cw, cfx, cfy);
                    for (uint32_t c = 0; c < cw; ++c) {
                        out_row[c] = static_cast<uint8_t>((static_cast<int>(out_row[c]) + static_cast<int>(ctmp[c]) + 1) >> 1);
                    }
                }
            }
        };
        mc_c(ref.u, dst_u);
        mc_c(ref.v, dst_v);
    }

    // Decode a leaf block (8x8 up to 64x64, or sub-8x8 when sub_part > 0)
    void decode_block(FrameState& fs, vp9_detail::BoolDecoder& bd,
                      uint32_t r, uint32_t c, uint32_t bw_mi, uint32_t bh_mi, int sub_part) {
        const uint32_t bw = bw_mi * 8u;
        const uint32_t bh = bh_mi * 8u;
        const uint32_t x0 = c * 8u;
        const uint32_t y0 = r * 8u;
        const uint32_t cx0 = c * 4u;
        const uint32_t cy0 = r * 4u;
        const bool has_above = (r > fs.tile_r0);
        const bool has_left = (c > fs.tile_c0);
        const MiInfo* above_mi = has_above ? &fs.mi_grid[static_cast<size_t>(r - 1) * fs.mi_cols + c] : nullptr;
        const MiInfo* left_mi  = has_left  ? &fs.mi_grid[static_cast<size_t>(r) * fs.mi_cols + (c - 1)] : nullptr;

        MiInfo info{};
        info.bw_mi = static_cast<uint8_t>(bw_mi);
        info.bh_mi = static_cast<uint8_t>(bh_mi);

        // Segment ID
        if (seg_enabled_ && !bd.eof()) {
            static constexpr int8_t kSegTree[14] = { 2, 4, 6, 8, 10, 12, -0, -1, -2, -3, -4, -5, -6, -7 };
            info.seg_id = static_cast<uint8_t>(bd.read_tree(kSegTree, seg_tree_probs_));
        }

        // Skip flag
        const bool seg_skip = seg_enabled_ && seg_feat_enabled_[info.seg_id & 7][3];
        if (seg_skip) {
            info.skip = 1;
        } else if (!bd.eof()) {
            const int sctx = (above_mi ? above_mi->skip : 0) + (left_mi ? left_mi->skip : 0);
            info.skip = static_cast<uint8_t>(bd.read_bool(fs.ctx->skip_prob[sctx]));
        }

        // Intra vs Inter decision
        bool is_inter = false;
        if (!fs.intra_only && !bd.eof()) {
            if (seg_enabled_ && seg_feat_enabled_[info.seg_id & 7][2]) {
                is_inter = (seg_feat_data_[info.seg_id & 7][2] != 0);
            } else {
                const bool a_int = above_mi && (above_mi->ref[0] == 0);
                const bool l_int = left_mi && (left_mi->ref[0] == 0);
                int ictx = 0;
                if (above_mi && left_mi) ictx = (a_int && l_int) ? 3 : ((a_int || l_int) ? 1 : 0);
                else if (above_mi || left_mi) ictx = (a_int || l_int) ? 2 : 0;
                is_inter = bd.read_bool(fs.ctx->is_inter_prob[ictx]) != 0;
            }
        }

        // Transform size selection
        int max_tx = 0;
        const uint32_t min_dim = std::min(bw, bh);
        if (sub_part > 0) max_tx = 0;
        else if (min_dim >= 32) max_tx = 3;
        else if (min_dim >= 16) max_tx = 2;
        else if (min_dim >= 8) max_tx = 1;
        else max_tx = 0;

        int tx_size = max_tx;
        if (fs.lossless) {
            tx_size = 0;
        } else if (fs.tx_mode < 4) {
            tx_size = std::min(max_tx, fs.tx_mode);
        } else if (max_tx > 0 && !info.skip && !bd.eof()) {
            int atx = (above_mi && !above_mi->skip) ? above_mi->tx_size : max_tx;
            int ltx = (left_mi && !left_mi->skip) ? left_mi->tx_size : max_tx;
            int tctx = ((atx + ltx) > max_tx) ? 1 : 0;
            if (max_tx == 1) tx_size = bd.read_tree(vp9_detail::kTxSize8Tree, fs.ctx->tx_probs_8x8[tctx]);
            else if (max_tx == 2) tx_size = bd.read_tree(vp9_detail::kTxSize16Tree, fs.ctx->tx_probs_16x16[tctx]);
            else tx_size = bd.read_tree(vp9_detail::kTxSize32Tree, fs.ctx->tx_probs_32x32[tctx]);
        }
        info.tx_size = static_cast<uint8_t>(tx_size);

        // Mode & prediction
        if (!is_inter) {
            info.ref[0] = 0; info.ref[1] = 0;
            const int y_size_group = (bw == 64 || bh == 64) ? 3 : ((bw >= 32 || bh >= 32) ? 2 : ((bw >= 16 || bh >= 16) ? 1 : 0));
            if (sub_part > 0) {
                const int nsub = (sub_part == 3) ? 4 : 2;
                for (int sb = 0; sb < nsub; ++sb) {
                    int m = 0;
                    if (!bd.eof()) {
                        int am = (sb >= 2) ? info.sub_modes[sb - 2] : (above_mi ? above_mi->mode : 0);
                        int lm = (sb & 1) ? info.sub_modes[sb - 1] : (left_mi ? left_mi->mode : 0);
                        m = bd.read_tree(vp9_detail::kIntraModeTree, vp9_detail::kf_y_mode_probs(am, lm));
                    }
                    info.sub_modes[sb] = static_cast<uint8_t>(m);
                }
                info.mode = info.sub_modes[nsub - 1];
            } else if (!bd.eof()) {
                if (fs.intra_only) {
                    int am = above_mi ? above_mi->mode : 0;
                    int lm = left_mi ? left_mi->mode : 0;
                    info.mode = static_cast<uint8_t>(bd.read_tree(vp9_detail::kIntraModeTree,
                                                                  vp9_detail::kf_y_mode_probs(am, lm)));
                } else {
                    info.mode = static_cast<uint8_t>(bd.read_tree(vp9_detail::kIntraModeTree,
                                                                  fs.ctx->y_mode_probs[y_size_group]));
                }
                for (int sb = 0; sb < 4; ++sb) info.sub_modes[sb] = info.mode;
            }
            if (!bd.eof()) {
                const uint8_t* uvp = fs.intra_only ? vp9_detail::kKfUvModeProbs[info.mode % 10]
                                                   : fs.ctx->uv_mode_probs[info.mode % 10];
                info.uv_mode = static_cast<uint8_t>(bd.read_tree(vp9_detail::kIntraModeTree, uvp));
            }
        } else {
            // Inter prediction mode, reference frames, MVs
            bool is_comp = false;
            if (fs.ref_mode == 1) is_comp = true;
            else if (fs.ref_mode == 2 && !bd.eof()) {
                const int cctx = ((above_mi && above_mi->ref[1] > 0) ? 2 : 0) + ((left_mi && left_mi->ref[1] > 0) ? 2 : 0);
                is_comp = bd.read_bool(fs.ctx->comp_mode_prob[std::min(4, cctx)]) != 0;
            }
            if (!is_comp) {
                int rctx = 2;
                int b1 = bd.eof() ? 0 : bd.read_bool(fs.ctx->single_ref_prob[rctx][0]);
                if (!b1) {
                    info.ref[0] = 1; // LAST
                } else {
                    int b2 = bd.eof() ? 0 : bd.read_bool(fs.ctx->single_ref_prob[rctx][1]);
                    info.ref[0] = b2 ? 3 : 2; // ALTREF : GOLDEN
                }
                info.ref[1] = 0;
            } else {
                int vbit = bd.eof() ? 0 : bd.read_bool(fs.ctx->comp_ref_prob[2]);
                info.ref[0] = static_cast<uint8_t>(fs.comp_fixed_ref);
                info.ref[1] = static_cast<uint8_t>(fs.comp_var_ref[vbit]);
            }

            int16_t near0_x = 0, near0_y = 0, near1_x = 0, near1_y = 0;
            int mctx = 0;
            find_mv_refs(fs, r, c, bw_mi, bh_mi, info.ref[0], near0_x, near0_y, near1_x, near1_y, mctx);
            int imode = 0; // 0=ZERO, 1=NEAREST, 2=NEAR, 3=NEW
            if (!bd.eof()) {
                imode = bd.read_tree(vp9_detail::kInterModeTree, fs.ctx->inter_mode_probs[mctx]);
            }
            info.mode = static_cast<uint8_t>(vp9_detail::ZEROMV + imode);

            if (fs.interp_filter == 4 && !bd.eof()) {
                (void)bd.read_tree(vp9_detail::kInterpFilterTree, fs.ctx->interp_filter_probs[0]);
            }

            for (int ri = 0; ri < (is_comp ? 2 : 1); ++ri) {
                int16_t nx = near0_x, ny = near0_y, n2x = near1_x, n2y = near1_y;
                if (ri == 1) {
                    int dummy_ctx = 0;
                    find_mv_refs(fs, r, c, bw_mi, bh_mi, info.ref[1], nx, ny, n2x, n2y, dummy_ctx);
                }
                if (imode == 0) { info.mv_x[ri] = 0; info.mv_y[ri] = 0; }
                else if (imode == 1) { info.mv_x[ri] = nx; info.mv_y[ri] = ny; }
                else if (imode == 2) { info.mv_x[ri] = n2x; info.mv_y[ri] = n2y; }
                else {
                    int16_t dvx = 0, dvy = 0;
                    if (!bd.eof()) decode_mv_diff(fs.ctx->mv, bd, fs.allow_hp_mv, dvx, dvy);
                    int16_t best_x = (nx != 0 || ny != 0) ? nx : n2x;
                    int16_t best_y = (nx != 0 || ny != 0) ? ny : n2y;
                    info.mv_x[ri] = static_cast<int16_t>(std::clamp<int>(best_x + dvx, -16384, 16383));
                    info.mv_y[ri] = static_cast<int16_t>(std::clamp<int>(best_y + dvy, -16384, 16383));
                }
            }

            // Motion Compensation (single + compound)
            const ptrdiff_t ys = static_cast<ptrdiff_t>(fs.cur->y_stride);
            const ptrdiff_t cs_s = static_cast<ptrdiff_t>(fs.cur->c_stride);
            uint8_t* dy = fs.cur->y.data() + static_cast<ptrdiff_t>(y0) * ys + static_cast<ptrdiff_t>(x0);
            uint8_t* du = fs.cur->u.data() + static_cast<ptrdiff_t>(cy0) * cs_s + static_cast<ptrdiff_t>(cx0);
            uint8_t* dv = fs.cur->v.data() + static_cast<ptrdiff_t>(cy0) * cs_s + static_cast<ptrdiff_t>(cx0);
            bool wrote_first = false;
            for (int ri = 0; ri < (is_comp ? 2 : 1); ++ri) {
                const int slot = fs.ref_idx[(info.ref[ri] - 1) & 3];
                const YuvPlaneFrame& rf = ref_pool_[static_cast<size_t>(slot & 7)];
                if (rf.w > 0 && rf.h > 0 && !rf.y.empty()) {
                    mc_block(rf, dy, ys, du, dv, cs_s, x0, y0, bw, bh, info.mv_x[ri], info.mv_y[ri], wrote_first);
                    wrote_first = true;
                }
            }
            if (!wrote_first) {
                vp9_detail::predict_intra_block(fs.cur->y.data(), fs.cur->y_stride, x0, y0, bw, bh, 0, fs.cur->w);
                vp9_detail::predict_intra_block(fs.cur->u.data(), fs.cur->c_stride, cx0, cy0, bw >> 1, bh >> 1, 0, fs.cur->w >> 1);
                vp9_detail::predict_intra_block(fs.cur->v.data(), fs.cur->c_stride, cx0, cy0, bw >> 1, bh >> 1, 0, fs.cur->w >> 1);
            }
        }

        // Quantization levels for this block
        const int bq = get_block_q(info.seg_id, fs.base_q);
        const int16_t q_ydc = vp9_detail::dc_qlookup(bq + fs.dq_ydc);
        const int16_t q_yac = vp9_detail::ac_qlookup(bq);
        const int16_t q_uvdc = vp9_detail::dc_qlookup(bq + fs.dq_uvdc);
        const int16_t q_uvac = vp9_detail::ac_qlookup(bq + fs.dq_uvac);

        static constexpr int kModeToTxType[10] = {
            vp9_detail::DCT_DCT, vp9_detail::ADST_DCT, vp9_detail::DCT_ADST, vp9_detail::DCT_DCT,
            vp9_detail::ADST_ADST, vp9_detail::ADST_DCT, vp9_detail::DCT_ADST, vp9_detail::DCT_ADST,
            vp9_detail::ADST_DCT, vp9_detail::ADST_ADST
        };

        // Reconstruct luma transform blocks (interleaved intra prediction + residual IDCT per TB)
        const uint32_t tx_px = 4u << tx_size;
        const ptrdiff_t ys = static_cast<ptrdiff_t>(fs.cur->y_stride);
        const ptrdiff_t cs_s = static_cast<ptrdiff_t>(fs.cur->c_stride);

        for (uint32_t ty = 0; ty < bh; ty += tx_px) {
            for (uint32_t tx = 0; tx < bw; tx += tx_px) {
                const uint32_t px = x0 + tx;
                const uint32_t py = y0 + ty;
                int ymode = info.mode;
                if (!is_inter) {
                    if (sub_part == 3) ymode = info.sub_modes[((ty >> 2) << 1) | (tx >> 2)];
                    else if (sub_part == 1) ymode = info.sub_modes[ty >> 2];
                    else if (sub_part == 2) ymode = info.sub_modes[tx >> 2];
                    const bool has_tr = (tx + tx_px < bw) || (ty == 0);
                    vp9_detail::predict_intra_block(fs.cur->y.data(), fs.cur->y_stride,
                                                    px, py, tx_px, tx_px, ymode, fs.cur->w, has_tr);
                }
                if (!info.skip) {
                    const int ttype = (!is_inter && !fs.lossless && tx_size < 3)
                                    ? kModeToTxType[ymode % 10] : vp9_detail::DCT_DCT;
                    uint8_t* dst = fs.cur->y.data() + static_cast<ptrdiff_t>(py) * ys + static_cast<ptrdiff_t>(px);
                    decode_tx_block(fs, bd, 0, tx_size, ttype, is_inter, px >> 2, py >> 2, q_ydc, q_yac, dst, ys);
                }
            }
        }

        // Reconstruct chroma (U, V) transform blocks
        const uint32_t cw = std::max(4u, bw >> 1);
        const uint32_t ch = std::max(4u, bh >> 1);
        int uv_tx = std::min(tx_size, 2);
        while ((4u << uv_tx) > std::min(cw, ch) && uv_tx > 0) --uv_tx;
        const uint32_t uv_px = 4u << uv_tx;
        for (int p = 1; p <= 2; ++p) {
            uint8_t* plane_ptr = (p == 1) ? fs.cur->u.data() : fs.cur->v.data();
            for (uint32_t ty = 0; ty < ch; ty += uv_px) {
                for (uint32_t tx = 0; tx < cw; tx += uv_px) {
                    const uint32_t px = cx0 + tx;
                    const uint32_t py = cy0 + ty;
                    if (!is_inter) {
                        vp9_detail::predict_intra_block(plane_ptr, fs.cur->c_stride,
                                                        px, py, uv_px, uv_px, info.uv_mode, fs.cur->w >> 1);
                    }
                    if (!info.skip) {
                        uint8_t* dst = plane_ptr + static_cast<ptrdiff_t>(py) * cs_s + static_cast<ptrdiff_t>(px);
                        decode_tx_block(fs, bd, p, uv_tx, vp9_detail::DCT_DCT, is_inter,
                                        px >> 2, py >> 2, q_uvdc, q_uvac, dst, cs_s);
                    }
                }
            }
        }

        if (info.skip) {
            // Clear non-zero token contexts when skipped
            for (uint32_t i = 0; i < bw_mi * 2u && (c * 2u + i) < fs.above_nz_y.size(); ++i) fs.above_nz_y[c * 2u + i] = 0;
            for (uint32_t i = 0; i < bh_mi * 2u && (r * 2u + i) < fs.left_nz_y.size(); ++i) fs.left_nz_y[r * 2u + i] = 0;
            for (uint32_t i = 0; i < bw_mi && (c + i) < fs.above_nz_u.size(); ++i) { fs.above_nz_u[c + i] = 0; fs.above_nz_v[c + i] = 0; }
            for (uint32_t i = 0; i < bh_mi && (r + i) < fs.left_nz_u.size(); ++i) { fs.left_nz_u[r + i] = 0; fs.left_nz_v[r + i] = 0; }
        }

        // Update partition context & MI grid
        const uint8_t amask = part_mask_for_dim((sub_part == 2 || sub_part == 3) ? 4u : bw);
        const uint8_t lmask = part_mask_for_dim((sub_part == 1 || sub_part == 3) ? 4u : bh);
        for (uint32_t i = 0; i < bw_mi && (c + i) < fs.mi_cols; ++i) fs.above_part[c + i] = amask;
        for (uint32_t i = 0; i < bh_mi && (r + i) < fs.mi_rows; ++i) fs.left_part[r + i] = lmask;
        for (uint32_t rr = r; rr < std::min(r + bh_mi, fs.mi_rows); ++rr) {
            for (uint32_t cc = c; cc < std::min(c + bw_mi, fs.mi_cols); ++cc) {
                fs.mi_grid[static_cast<size_t>(rr) * fs.mi_cols + cc] = info;
            }
        }
    }

    // VP9 §8.8 In-Loop Deblocking Filter (4-tap / 8-tap / 16-tap wide flat filter)
    static void filter_edge_line(uint8_t* p, ptrdiff_t step, int blimit, int limit, int thresh, int width) {
        const int p3 = p[-4 * step], p2 = p[-3 * step], p1 = p[-2 * step], p0 = p[-1 * step];
        const int q0 = p[0 * step], q1 = p[1 * step], q2 = p[2 * step], q3 = p[3 * step];
        const bool mask = (std::abs(p3 - p2) <= limit && std::abs(p2 - p1) <= limit &&
                           std::abs(p1 - p0) <= limit && std::abs(q1 - q0) <= limit &&
                           std::abs(q2 - q1) <= limit && std::abs(q3 - q2) <= limit &&
                           (std::abs(p0 - q0) * 2 + (std::abs(p1 - q1) >> 1)) <= blimit);
        if (!mask) return;

        const bool hev = (std::abs(p1 - p0) > thresh) || (std::abs(q1 - q0) > thresh);
        const bool flat = (width >= 8) && (std::abs(p1 - p0) <= 1 && std::abs(q1 - q0) <= 1 &&
                                           std::abs(p2 - p0) <= 1 && std::abs(q2 - q0) <= 1 &&
                                           std::abs(p3 - p0) <= 1 && std::abs(q3 - q0) <= 1);
        if (flat && width >= 16) {
            const int p4 = p[-5 * step], p5 = p[-6 * step], p6 = p[-7 * step], p7 = p[-8 * step];
            const int q4 = p[4 * step],  q5 = p[5 * step],  q6 = p[6 * step],  q7 = p[7 * step];
            const bool flat2 = (std::abs(p4 - p0) <= 1 && std::abs(q4 - q0) <= 1 &&
                                std::abs(p5 - p0) <= 1 && std::abs(q5 - q0) <= 1 &&
                                std::abs(p6 - p0) <= 1 && std::abs(q6 - q0) <= 1 &&
                                std::abs(p7 - p0) <= 1 && std::abs(q7 - q0) <= 1);
            if (flat2) {
                const int s[16] = { p7, p6, p5, p4, p3, p2, p1, p0, q0, q1, q2, q3, q4, q5, q6, q7 };
                for (int k = 1; k <= 14; ++k) {
                    int acc = 0;
                    for (int j = -7; j <= 7; ++j) acc += s[std::clamp(k + j, 0, 15)];
                    p[(k - 8) * step] = static_cast<uint8_t>((acc + s[k] + 8) >> 4);
                }
                return;
            }
        }
        if (flat && width >= 8) {
            p[-3 * step] = static_cast<uint8_t>((p3 * 3 + p2 * 2 + p1 + p0 + q0 + 4) >> 3);
            p[-2 * step] = static_cast<uint8_t>((p3 * 2 + p2 + p1 * 2 + p0 + q0 + q1 + 4) >> 3);
            p[-1 * step] = static_cast<uint8_t>((p3 + p2 + p1 + p0 * 2 + q0 + q1 + q2 + 4) >> 3);
            p[0 * step]  = static_cast<uint8_t>((p2 + p1 + p0 + q0 * 2 + q1 + q2 + q3 + 4) >> 3);
            p[1 * step]  = static_cast<uint8_t>((p1 + p0 + q0 + q1 * 2 + q2 + q3 * 2 + 4) >> 3);
            p[2 * step]  = static_cast<uint8_t>((p0 + q0 + q1 + q2 * 2 + q3 * 3 + 4) >> 3);
            return;
        }
        // Standard 4-tap VP9 filter
        int f = std::clamp(3 * (q0 - p0) + (hev ? std::clamp(p1 - q1, -128, 127) : 0), -128, 127);
        int f1 = std::clamp(f + 4, -128, 127) >> 3;
        int f2 = std::clamp(f + 3, -128, 127) >> 3;
        p[-1 * step] = static_cast<uint8_t>(std::clamp(p0 + f2, 0, 255));
        p[0 * step]  = static_cast<uint8_t>(std::clamp(q0 - f1, 0, 255));
        if (!hev) {
            int f3 = (f1 + 1) >> 1;
            p[-2 * step] = static_cast<uint8_t>(std::clamp(p1 + f3, 0, 255));
            p[1 * step]  = static_cast<uint8_t>(std::clamp(q1 - f3, 0, 255));
        }
    }

    void apply_loop_filter(const FrameState& fs, int lf_level, int sharpness, bool delta_enabled) const {
        const ptrdiff_t ys = static_cast<ptrdiff_t>(fs.cur->y_stride);
        const ptrdiff_t cs_s = static_cast<ptrdiff_t>(fs.cur->c_stride);
        auto calc_lvl = [&](const MiInfo& mi) -> int {
            int lvl = lf_level;
            if (seg_enabled_ && seg_feat_enabled_[mi.seg_id & 7][1]) {
                int v = seg_feat_data_[mi.seg_id & 7][1];
                lvl = seg_abs_or_delta_ ? v : (lvl + v);
            }
            if (delta_enabled) {
                lvl += lf_ref_deltas_[mi.ref[0] & 3];
                if (mi.ref[0] != 0) lvl += lf_mode_deltas_[(mi.mode == vp9_detail::ZEROMV) ? 0 : 1];
            }
            return std::clamp(lvl, 0, 63);
        };
        auto calc_params = [&](int lvl, int& blimit, int& limit, int& thresh) {
            int blk_lim = lvl;
            if (sharpness > 0) {
                blk_lim >>= (sharpness > 4 ? 2 : 1);
                blk_lim = std::min(blk_lim, 9 - sharpness);
            }
            limit = std::max(1, blk_lim);
            blimit = 2 * lvl + limit;
            thresh = lvl >> 4;
        };

        // Vertical edges (8px luma, 8px chroma)
        for (uint32_t r = 0; r < fs.mi_rows; ++r) {
            for (uint32_t c = 1; c < fs.mi_cols; ++c) {
                const MiInfo& mi = fs.mi_grid[static_cast<size_t>(r) * fs.mi_cols + c];
                if (mi.skip && mi.ref[0] != 0) continue;
                const int lvl = calc_lvl(mi);
                if (lvl == 0) continue;
                int bl, lim, th;
                calc_params(lvl, bl, lim, th);
                const uint32_t x = c * 8u;
                const int fw = (x >= 8 && x + 8 <= fs.cur->w && mi.tx_size >= 2) ? 16 : 8;
                if (x >= 4 && x + 4 <= fs.cur->w) {
                    for (uint32_t dy = 0; dy < 8 && (r * 8u + dy) < fs.cur->h; ++dy) {
                        uint8_t* p = fs.cur->y.data() + static_cast<ptrdiff_t>(r * 8u + dy) * ys + static_cast<ptrdiff_t>(x);
                        filter_edge_line(p, 1, bl, lim, th, fw);
                    }
                }
                const uint32_t cx = c * 4u;
                const uint32_t cw = (fs.cur->w + 1u) >> 1;
                const uint32_t ch = (fs.cur->h + 1u) >> 1;
                if ((c & 1u) == 0 && cx >= 4 && cx + 4 <= cw) {
                    for (uint32_t dy = 0; dy < 4 && (r * 4u + dy) < ch; ++dy) {
                        filter_edge_line(fs.cur->u.data() + static_cast<ptrdiff_t>(r * 4u + dy) * cs_s + static_cast<ptrdiff_t>(cx),
                                         1, bl, lim, th, 8);
                        filter_edge_line(fs.cur->v.data() + static_cast<ptrdiff_t>(r * 4u + dy) * cs_s + static_cast<ptrdiff_t>(cx),
                                         1, bl, lim, th, 8);
                    }
                }
            }
        }
        // Horizontal edges
        for (uint32_t r = 1; r < fs.mi_rows; ++r) {
            for (uint32_t c = 0; c < fs.mi_cols; ++c) {
                const MiInfo& mi = fs.mi_grid[static_cast<size_t>(r) * fs.mi_cols + c];
                if (mi.skip && mi.ref[0] != 0) continue;
                const int lvl = calc_lvl(mi);
                if (lvl == 0) continue;
                int bl, lim, th;
                calc_params(lvl, bl, lim, th);
                const uint32_t y = r * 8u;
                const int fw = (y >= 8 && y + 8 <= fs.cur->h && mi.tx_size >= 2) ? 16 : 8;
                if (y >= 4 && y + 4 <= fs.cur->h) {
                    for (uint32_t dx = 0; dx < 8 && (c * 8u + dx) < fs.cur->w; ++dx) {
                        uint8_t* p = fs.cur->y.data() + static_cast<ptrdiff_t>(y) * ys + static_cast<ptrdiff_t>(c * 8u + dx);
                        filter_edge_line(p, ys, bl, lim, th, fw);
                    }
                }
                const uint32_t cy = r * 4u;
                const uint32_t cw = (fs.cur->w + 1u) >> 1;
                const uint32_t ch = (fs.cur->h + 1u) >> 1;
                if ((r & 1u) == 0 && cy >= 4 && cy + 4 <= ch) {
                    for (uint32_t dx = 0; dx < 4 && (c * 4u + dx) < cw; ++dx) {
                        filter_edge_line(fs.cur->u.data() + static_cast<ptrdiff_t>(cy) * cs_s + static_cast<ptrdiff_t>(c * 4u + dx),
                                         cs_s, bl, lim, th, 8);
                        filter_edge_line(fs.cur->v.data() + static_cast<ptrdiff_t>(cy) * cs_s + static_cast<ptrdiff_t>(c * 4u + dx),
                                         cs_s, bl, lim, th, 8);
                    }
                }
            }
        }
    }

    static bool emit_frame(const YuvPlaneFrame& f, const Packet& pkt, VideoFrame& out) {
        if (f.w == 0 || f.h == 0 || f.y.empty()) return false;
        out.width = f.w;
        out.height = f.h;
        out.format = PixelFormat::Rgba8;
        out.pts_us = pkt.pts_us;
        out.duration_us = pkt.duration_us;
        out.rgba.resize(static_cast<size_t>(f.w) * f.h * 4u);
        yuv420p_to_rgba(f.y.data(), f.y_stride, f.u.data(), f.c_stride, f.v.data(), f.c_stride,
                        f.w, f.h, f.cs, out.rgba.data());
        return true;
    }

    StreamInfo stream_;
    uint32_t width_ = 0, height_ = 0;
    std::array<YuvPlaneFrame, 8> ref_pool_{};
    std::array<vp9_detail::FrameContext, 4> frame_ctx_{};
    int lf_ref_deltas_[4] = { 1, 0, -1, -1 };
    int lf_mode_deltas_[2] = { 0, 0 };
    bool seg_enabled_ = false;
    bool seg_temporal_update_ = false;
    bool seg_abs_or_delta_ = false;
    uint8_t seg_tree_probs_[7] = { 255, 255, 255, 255, 255, 255, 255 };
    uint8_t seg_pred_probs_[3] = { 255, 255, 255 };
    bool seg_feat_enabled_[8][4]{};
    int seg_feat_data_[8][4]{};
};

} // namespace media
