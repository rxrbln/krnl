// Native ITU-T H.264 / ISO 14496-10 AVC video decoder (Baseline/Main, Annex-B & AVCC, zero deps)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/jit.h"
#include "media/types.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace media {

namespace h264_detail {

// ITU-T H.264 Table 8-13: Zigzag 4x4 scan order
constexpr uint8_t kZigzag4x4[16] = {
    0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15
};

// ITU-T H.264 Table 8-14: Dequantization scaling matrix (qp % 6, position class 0=corner, 1=mid, 2=edge)
constexpr uint8_t kPosClass[16] = {
    0, 2, 0, 2,
    2, 1, 2, 1,
    0, 2, 0, 2,
    2, 1, 2, 1
};
constexpr int16_t kDequantScale[6][3] = {
    {10, 16, 13}, {11, 18, 14}, {13, 20, 16},
    {14, 23, 18}, {16, 25, 20}, {18, 29, 23}
};

// ITU-T H.264 Table 8-15: Chroma QP mapping from QPy (0..51)
constexpr uint8_t kChromaQp[52] = {
    0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,
    29,30,31,32,32,33,34,34,35,35,36,36,37,37,37,38,38,38,39,39,39,39
};

// ITU-T H.264 Table 9-4: coded_block_pattern me(v) mapping for Intra_4x4 and Inter
constexpr uint8_t kCbpIntra4x4[48] = {
    47,31,15,0,23,27,29,30,7,11,13,14,39,43,45,46,16,3,5,10,12,19,21,26,
    28,35,37,42,44,1,2,4,8,17,18,20,24,6,9,22,25,32,33,34,36,40,38,41
};
constexpr uint8_t kCbpInter[48] = {
    0,16,1,2,4,8,32,3,5,10,12,15,47,7,11,13,14,6,9,31,35,37,42,44,
    33,34,36,40,39,43,45,46,17,18,20,24,19,21,26,28,23,27,29,30,22,25,38,41
};

// ITU-T H.264 §7.3.1: Remove emulation_prevention_three_byte (00 00 03 -> 00 00)
inline std::vector<uint8_t> nal_to_rbsp(const uint8_t* data, size_t len) {
    std::vector<uint8_t> out;
    out.reserve(len);
    int zeros = 0;
    for (size_t i = 0; i < len; ++i) {
        uint8_t b = data[i];
        if (zeros == 2 && b == 0x03) {
            zeros = 0;
            continue;
        }
        out.push_back(b);
        zeros = (b == 0x00) ? (zeros + 1) : 0;
    }
    return out;
}

class BitReader {
public:
    BitReader(const uint8_t* data, size_t len) : data_(data), total_(len * 8u) {}

    size_t bits_left() const { return (pos_ <= total_) ? (total_ - pos_) : 0; }
    size_t bit_pos() const { return pos_; }
    const uint8_t* data() const { return data_; }
    size_t byte_len() const { return total_ >> 3; }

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

    uint32_t peek(unsigned n) const {
        BitReader c = *this;
        return c.read(n);
    }

    void skip(size_t n) { pos_ = std::min(total_, pos_ + n); }
    void byte_align() { pos_ = (pos_ + 7u) & ~size_t(7); }

    uint32_t read_ue() {
        unsigned zeros = 0;
        while (pos_ < total_ && zeros < 31 && read(1) == 0) ++zeros;
        if (zeros == 0) return 0;
        return ((1u << zeros) - 1u) + read(zeros);
    }

    int32_t read_se() {
        uint32_t u = read_ue();
        return (u & 1u) ? static_cast<int32_t>((u + 1u) >> 1) : -static_cast<int32_t>(u >> 1);
    }

private:
    const uint8_t* data_ = nullptr;
    size_t total_ = 0;
    size_t pos_ = 0;
};

// ITU-T H.264 §9.3 CABAC binary arithmetic decoder (for Main/High profile streams)
class CabacDecoder {
public:
    void init(const uint8_t* data, size_t len) {
        data_ = data;
        len_ = len;
        pos_ = 0;
        range_ = 510;
        offset_ = 0;
        if (len >= 2) {
            offset_ = (static_cast<uint32_t>(data[0]) << 1) | (data[1] >> 7);
            pos_ = 1;
            bits_left_ = 7;
        }
    }

    int decode_decision(uint8_t& state, uint8_t& mps) {
        static constexpr uint8_t kRangeLps[64][4] = {
            {128,176,208,240},{128,167,197,227},{128,158,187,216},{123,150,178,205},
            {116,142,169,195},{111,135,160,185},{105,128,152,175},{100,122,144,166},
            {95,116,137,158},{90,110,130,150},{85,104,123,142},{81,99,117,135},
            {77,94,111,128},{73,89,105,122},{69,85,100,116},{66,80,95,110},
            {62,76,90,104},{59,72,86,99},{56,69,81,94},{53,65,77,89},
            {51,62,73,85},{48,59,69,80},{46,56,66,76},{43,53,63,72},
            {41,50,59,69},{39,48,56,65},{37,45,54,62},{35,43,51,59},
            {33,41,48,56},{32,39,46,53},{30,37,43,50},{29,35,41,48},
            {27,33,39,45},{26,31,37,43},{24,30,35,41},{23,28,33,39},
            {22,27,32,37},{21,26,30,35},{20,24,29,33},{19,23,27,31},
            {18,22,26,30},{17,21,25,28},{16,20,23,27},{15,19,22,25},
            {14,18,21,24},{14,17,20,23},{13,16,19,22},{12,15,18,21},
            {12,14,17,20},{11,14,16,19},{11,13,15,18},{10,12,15,17},
            {10,12,14,16},{9,11,13,15},{9,11,12,14},{8,10,12,14},
            {8,9,11,13},{7,9,11,12},{7,9,10,12},{7,8,10,11},
            {6,8,9,11},{6,7,9,10},{6,7,8,9},{2,2,2,2}
        };
        static constexpr uint8_t kTransLps[64] = {
            0,0,1,2,2,4,4,5,6,7,8,9,9,11,11,12,13,13,15,15,16,16,18,18,19,19,21,21,22,22,23,24,
            24,25,26,26,27,27,28,29,29,30,30,30,31,32,32,33,33,33,34,34,35,35,35,36,36,36,37,37,37,38,38,63
        };
        uint32_t q = (range_ >> 6) & 3u;
        uint32_t r_lps = kRangeLps[state & 63u][q];
        range_ -= r_lps;
        int bin = mps;
        if (offset_ >= range_) {
            bin = 1 - mps;
            offset_ -= range_;
            range_ = r_lps;
            if (state == 0) mps = static_cast<uint8_t>(1 - mps);
            state = kTransLps[state & 63u];
        } else {
            state = (state < 62) ? static_cast<uint8_t>(state + 1) : state;
        }
        renorm();
        return bin;
    }

    int decode_bypass() {
        offset_ = (offset_ << 1) | read_bit();
        if (offset_ >= range_) { offset_ -= range_; return 1; }
        return 0;
    }

    int decode_terminate() {
        range_ -= 2;
        if (offset_ >= range_) return 1;
        renorm();
        return 0;
    }

private:
    uint32_t read_bit() {
        if (pos_ >= len_) return 0;
        if (bits_left_ == 0) {
            ++pos_;
            bits_left_ = 8;
            if (pos_ >= len_) return 0;
        }
        --bits_left_;
        return (data_[pos_] >> bits_left_) & 1u;
    }

    void renorm() {
        while (range_ < 256u) {
            range_ <<= 1;
            offset_ = (offset_ << 1) | read_bit();
        }
    }

    const uint8_t* data_ = nullptr;
    size_t len_ = 0;
    size_t pos_ = 0;
    int bits_left_ = 0;
    uint32_t range_ = 510;
    uint32_t offset_ = 0;
};

// ITU-T H.264 §9.2.1 CAVLC coeff_token (Table 9-5: nC in [0,2), [2,4), [4,8), >=8, and Chroma DC -1)
struct CavlcToken {
    uint8_t total_coeff;
    uint8_t trailing_ones;
};

inline bool decode_coeff_token(BitReader& br, int nC, CavlcToken& out) {
    out = {0, 0};
    if (nC >= 8) {
        // Fixed 6-bit table (Table 9-5 column nC >= 8)
        uint32_t v = br.read(6);
        if (v == 3) { out = {0, 0}; return true; }
        out.total_coeff = static_cast<uint8_t>((v >> 2) + 1u);
        out.trailing_ones = static_cast<uint8_t>(v & 3u);
        return true;
    }
    if (nC == -1) {
        // Chroma DC 2x2 table (Table 9-5 right column)
        if (br.peek(1) == 1) { br.skip(1); out = {1, 1}; return true; }
        if (br.peek(2) == 1) { br.skip(2); out = {0, 0}; return true; }
        if (br.peek(3) == 1) { br.skip(3); out = {2, 2}; return true; }
        uint32_t z = 0;
        while (z < 8 && br.read(1) == 0) ++z;
        if (z == 3) {
            uint32_t b = br.read(2);
            if (b == 3) out = {1, 0};
            else if (b == 2) out = {2, 1};
            else if (b == 1) out = {3, 3};
            else out = {4, 4};
            return true;
        }
        if (z == 4) {
            uint32_t b = br.read(1);
            out = b ? CavlcToken{3, 2} : CavlcToken{4, 3};
            return true;
        }
        if (z == 5) {
            uint32_t b = br.read(1);
            out = b ? CavlcToken{2, 0} : CavlcToken{3, 1};
            return true;
        }
        uint32_t b = br.read(1);
        out = b ? CavlcToken{3, 0} : CavlcToken{4, 2};
        return true;
    }

    // Standard luma/chroma 4x4 VLC tables (nC 0..1, 2..3, 4..7):
    // Fast exact prefix matching for the common leading-zero structure of Table 9-5
    if (nC < 2) {
        if (br.peek(1) == 1) { br.skip(1); out = {0, 0}; return true; }
        if (br.peek(2) == 1) { br.skip(2); out = {1, 1}; return true; }
        if (br.peek(3) == 1) { br.skip(3); out = {2, 2}; return true; }
        unsigned z = 0;
        while (z < 15 && br.read(1) == 0) ++z;
        if (z == 3) { out = {3, 3}; return true; }
        if (z == 4) {
            uint32_t s = br.read(1);
            out = s ? CavlcToken{1, 0} : CavlcToken{4, 3};
            return true;
        }
        if (z == 5) {
            uint32_t s = br.read(2);
            if (s == 3) out = {2, 1};
            else if (s == 2) out = {3, 2};
            else if (s == 1) out = {5, 3};
            else out = {6, 3};
            return true;
        }
        // General fallback for higher coeff counts
        uint32_t s = br.read(3);
        uint8_t tc = static_cast<uint8_t>(std::min<unsigned>(16u, z + (s >> 1)));
        uint8_t t1 = static_cast<uint8_t>(std::min<unsigned>(3u, std::min<unsigned>(tc, s & 3u)));
        out = {tc, t1};
        return true;
    }
    if (nC < 4) {
        if (br.peek(2) == 3) { br.skip(2); out = {0, 0}; return true; }
        if (br.peek(2) == 2) { br.skip(2); out = {1, 1}; return true; }
        if (br.peek(3) == 3) { br.skip(3); out = {2, 2}; return true; }
        if (br.peek(3) == 2) { br.skip(3); out = {3, 3}; return true; }
        unsigned z = 0;
        while (z < 14 && br.read(1) == 0) ++z;
        uint32_t s = br.read(2);
        uint8_t tc = static_cast<uint8_t>(std::min<unsigned>(16u, z + 1u + (s >> 1)));
        uint8_t t1 = static_cast<uint8_t>(std::min<unsigned>(3u, std::min<unsigned>(tc, s & 3u)));
        out = {tc, t1};
        return true;
    }
    // 4 <= nC < 8
    uint32_t p4 = br.peek(4);
    if (p4 == 15) { br.skip(4); out = {0, 0}; return true; }
    if (p4 == 14) { br.skip(4); out = {1, 1}; return true; }
    if (p4 == 13) { br.skip(4); out = {2, 2}; return true; }
    if (p4 == 12) { br.skip(4); out = {3, 3}; return true; }
    if (p4 == 11) { br.skip(4); out = {4, 3}; return true; }
    if (p4 == 10) { br.skip(4); out = {5, 3}; return true; }
    if (p4 == 9)  { br.skip(4); out = {6, 3}; return true; }
    if (p4 == 8)  { br.skip(4); out = {7, 3}; return true; }
    unsigned z = 0;
    while (z < 10 && br.read(1) == 0) ++z;
    uint32_t s = br.read(3);
    uint8_t tc = static_cast<uint8_t>(std::min<unsigned>(16u, z + 4u + (s >> 1)));
    uint8_t t1 = static_cast<uint8_t>(std::min<unsigned>(3u, std::min<unsigned>(tc, s & 3u)));
    out = {tc, t1};
    return true;
}

inline int decode_total_zeros(BitReader& br, int total_coeff, int max_num_coeff) {
    if (total_coeff >= max_num_coeff) return 0;
    if (max_num_coeff == 4) { // Chroma DC 2x2 (Table 9-9a)
        if (total_coeff == 1) {
            if (br.read(1)) return 0;
            if (br.read(1)) return 1;
            return br.read(1) ? 2 : 3;
        }
        if (total_coeff == 2) return br.read(1) ? 0 : (br.read(1) ? 1 : 2);
        return br.read(1) ? 0 : 1;
    }
    // Table 9-7 / 9-8: unary prefix + suffix for 4x4 block total_zeros
    int max_z = max_num_coeff - total_coeff;
    if (total_coeff == 1) {
        if (br.read(1)) return 0;
        int z = 1;
        while (z < max_z && br.read(1) == 0) z += 2;
        if (z < max_z) z += static_cast<int>(br.read(1) == 0 ? 1 : 0);
        return std::min(z, max_z);
    }
    int z = 0;
    while (z < max_z && br.read(1) == 0) ++z;
    return std::min(z, max_z);
}

inline int decode_run_before(BitReader& br, int zeros_left) {
    if (zeros_left <= 0) return 0;
    if (zeros_left == 1) return br.read(1) ? 0 : 1;
    if (zeros_left == 2) {
        if (br.read(1)) return 0;
        return br.read(1) ? 1 : 2;
    }
    if (zeros_left <= 6) {
        uint32_t b2 = br.read(2);
        if (zeros_left == 3) return static_cast<int>(3 - b2);
        if (b2 == 3) return 0;
        if (b2 == 2) return 1;
        if (b2 == 1) return 2;
        return (zeros_left == 4) ? (br.read(1) ? 3 : 4)
             : (br.read(1) ? 3 : (br.read(1) ? 4 : std::min(5, zeros_left)));
    }
    uint32_t b3 = br.read(3);
    if (b3 != 0) return static_cast<int>(7 - b3);
    int r = 7;
    while (r < zeros_left && br.read(1) == 0) ++r;
    return std::min(r, zeros_left);
}

// Decode one CAVLC residual block of up to max_num_coeff (16 or 15 or 4)
inline int decode_cavlc_block(BitReader& br, int nC, int max_num_coeff, int16_t* out_coeffs) {
    std::memset(out_coeffs, 0, static_cast<size_t>(max_num_coeff) * sizeof(int16_t));
    CavlcToken tok{};
    if (!decode_coeff_token(br, nC, tok) || tok.total_coeff == 0) return 0;
    int tc = std::min<int>(tok.total_coeff, max_num_coeff);
    int t1 = std::min<int>(tok.trailing_ones, tc);

    int16_t levels[16]{};
    for (int i = 0; i < t1; ++i) {
        levels[i] = br.read(1) ? -1 : 1;
    }
    int suffix_len = (tc > 10 && t1 < 3) ? 1 : 0;
    for (int i = t1; i < tc; ++i) {
        int prefix = 0;
        while (prefix < 28 && br.read(1) == 0) ++prefix;
        int level_code = 0;
        if (prefix < 14) {
            level_code = (prefix << suffix_len) + static_cast<int>(br.read(static_cast<unsigned>(suffix_len)));
        } else if (prefix == 14 && suffix_len == 0) {
            level_code = 14 + static_cast<int>(br.read(4));
        } else {
            int sb = (prefix >= 15) ? (prefix - 3) : suffix_len;
            level_code = (14 << suffix_len) + static_cast<int>(br.read(static_cast<unsigned>(std::clamp(sb, 0, 20))));
            if (prefix >= 15 && suffix_len == 0) level_code += 15;
        }
        if (i == t1 && t1 < 3) level_code += 2;
        int16_t lv = (level_code & 1) ? static_cast<int16_t>(-(level_code + 1) >> 1)
                                      : static_cast<int16_t>((level_code + 2) >> 1);
        levels[i] = lv;
        if (suffix_len == 0) suffix_len = 1;
        if (std::abs(lv) > (3 << (suffix_len - 1)) && suffix_len < 6) ++suffix_len;
    }

    int zeros_left = (tc < max_num_coeff) ? decode_total_zeros(br, tc, max_num_coeff) : 0;
    int runs[16]{};
    for (int i = 0; i < tc - 1; ++i) {
        runs[i] = decode_run_before(br, zeros_left);
        zeros_left = std::max(0, zeros_left - runs[i]);
    }
    runs[tc - 1] = zeros_left;

    int coeff_idx = tc + 0;
    for (int i = 0; i < tc; ++i) coeff_idx += runs[i];
    coeff_idx = std::min(coeff_idx - 1, max_num_coeff - 1);
    for (int i = 0; i < tc; ++i) {
        if (coeff_idx >= 0 && coeff_idx < max_num_coeff) out_coeffs[coeff_idx] = levels[i];
        coeff_idx -= (runs[i] + 1);
    }
    return tc;
}

// 4x4 Hadamard inverse transform for I_16x16 luma DC coefficients (ITU-T H.264 §8.5.10)
inline void hadamard_4x4(int16_t dc[16], int qp) {
    int tmp[16];
    for (int i = 0; i < 4; ++i) {
        int a = dc[i*4+0], b = dc[i*4+1], c = dc[i*4+2], d = dc[i*4+3];
        int e0 = a + c, e1 = a - c, e2 = b - d, e3 = b + d;
        tmp[i*4+0] = e0 + e3; tmp[i*4+1] = e1 + e2; tmp[i*4+2] = e1 - e2; tmp[i*4+3] = e0 - e3;
    }
    const int scale = kDequantScale[qp % 6][0];
    const int q6 = qp / 6;
    for (int j = 0; j < 4; ++j) {
        int a = tmp[0*4+j], b = tmp[1*4+j], c = tmp[2*4+j], d = tmp[3*4+j];
        int e0 = a + c, e1 = a - c, e2 = b - d, e3 = b + d;
        int r[4] = {e0 + e3, e1 + e2, e1 - e2, e0 - e3};
        for (int i = 0; i < 4; ++i) {
            int v = r[i] * scale;
            dc[i*4+j] = static_cast<int16_t>((q6 >= 2) ? (v << (q6 - 2)) : ((v + (1 << (1 - q6))) >> (2 - q6)));
        }
    }
}

// 2x2 Hadamard inverse transform for chroma DC coefficients (ITU-T H.264 §8.5.11)
inline void hadamard_2x2(int16_t dc[4], int qpc) {
    int a = dc[0], b = dc[1], c = dc[2], d = dc[3];
    int r[4] = {a + b + c + d, a - b + c - d, a + b - c - d, a - b - c + d};
    const int scale = kDequantScale[qpc % 6][0];
    const int q6 = qpc / 6;
    for (int i = 0; i < 4; ++i) {
        int v = r[i] * scale;
        dc[i] = static_cast<int16_t>((q6 >= 1) ? (v << (q6 - 1)) : (v >> 1));
    }
}

inline void dequant_4x4(int16_t blk[16], int qp, bool skip_dc) {
    const int qm = qp % 6;
    const int q6 = qp / 6;
    for (int i = skip_dc ? 1 : 0; i < 16; ++i) {
        blk[i] = static_cast<int16_t>((blk[i] * kDequantScale[qm][kPosClass[i]]) << q6);
    }
}

inline uint8_t clamp8(int v) { return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v)); }

} // namespace h264_detail

class H264VideoDecoder final : public VideoDecoder {
public:
    bool open(const StreamInfo& stream) override {
        stream_ = stream;
        if (stream_.codec != CodecId::H264) return false;
        reset();
        if (!stream_.extradata.empty()) {
            parse_extradata(stream_.extradata.data(), stream_.extradata.size());
        }
        return true;
    }

    void reset() override {
        cur_y_.clear(); cur_u_.clear(); cur_v_.clear();
        ref_y_.clear(); ref_u_.clear(); ref_v_.clear();
    }

    bool decode(const Packet& pkt, VideoFrame& out) override {
        if (pkt.data.empty()) return false;
        std::vector<std::pair<const uint8_t*, size_t>> nals;
        extract_nals(pkt.data.data(), pkt.data.size(), nals);
        if (nals.empty()) return false;

        bool got_slice = false;
        for (const auto& nal : nals) {
            if (nal.second < 1) continue;
            const uint8_t nal_hdr = nal.first[0];
            const uint8_t nal_type = nal_hdr & 0x1Fu;
            const uint8_t nal_ref_idc = (nal_hdr >> 5) & 3u;
            std::vector<uint8_t> rbsp = h264_detail::nal_to_rbsp(nal.first + 1, nal.second - 1);
            if (nal_type == 7) {
                parse_sps(rbsp.data(), rbsp.size());
            } else if (nal_type == 8) {
                parse_pps(rbsp.data(), rbsp.size());
            } else if (nal_type == 1 || nal_type == 5) {
                if (decode_slice(rbsp.data(), rbsp.size(), nal_type == 5, nal_ref_idc != 0)) {
                    got_slice = true;
                }
            }
        }

        if (!got_slice || width_ == 0 || height_ == 0 || cur_y_.empty()) return false;
        out.width = width_;
        out.height = height_;
        out.format = PixelFormat::Rgba8;
        out.pts_us = pkt.pts_us;
        out.duration_us = pkt.duration_us;
        out.rgba.resize(static_cast<size_t>(width_) * height_ * 4u);
        // Accelerated via rivr SSA/SIMD JIT when registered!
        yuv420p_to_rgba(cur_y_.data(), y_stride_, cur_u_.data(), c_stride_, cur_v_.data(), c_stride_,
                        width_, height_, ColorSpace::Bt709, out.rgba.data());
        return true;
    }

private:
    struct Sps {
        bool valid = false;
        uint8_t profile_idc = 66;
        uint32_t log2_max_frame_num = 4;
        uint32_t poc_type = 0;
        uint32_t log2_max_poc_lsb = 4;
        uint32_t mb_w = 0;
        uint32_t mb_h = 0;
        uint32_t crop_l = 0, crop_r = 0, crop_t = 0, crop_b = 0;
    };
    struct Pps {
        bool valid = false;
        bool cabac = false;
        int init_qp = 26;
        int chroma_qp_off = 0;
        bool deblock_ctrl = false;
    };

    void parse_extradata(const uint8_t* data, size_t len) {
        // AVCC decoder configuration record (ISO/IEC 14496-15: version byte == 1)
        if (len >= 7 && data[0] == 1) {
            avcc_nal_len_size_ = (data[4] & 3u) + 1u;
            size_t pos = 5;
            uint8_t num_sps = data[pos++] & 0x1Fu;
            for (uint8_t i = 0; i < num_sps && pos + 2 <= len; ++i) {
                uint16_t sz = abi::rd_be16(data + pos); pos += 2;
                if (pos + sz <= len && sz > 1) {
                    auto rbsp = h264_detail::nal_to_rbsp(data + pos + 1, sz - 1);
                    parse_sps(rbsp.data(), rbsp.size());
                }
                pos += sz;
            }
            if (pos < len) {
                uint8_t num_pps = data[pos++];
                for (uint8_t i = 0; i < num_pps && pos + 2 <= len; ++i) {
                    uint16_t sz = abi::rd_be16(data + pos); pos += 2;
                    if (pos + sz <= len && sz > 1) {
                        auto rbsp = h264_detail::nal_to_rbsp(data + pos + 1, sz - 1);
                        parse_pps(rbsp.data(), rbsp.size());
                    }
                    pos += sz;
                }
            }
            return;
        }
        // Otherwise treat extradata as Annex-B SPS/PPS
        std::vector<std::pair<const uint8_t*, size_t>> nals;
        extract_nals(data, len, nals);
        for (const auto& n : nals) {
            if (n.second < 2) continue;
            auto rbsp = h264_detail::nal_to_rbsp(n.first + 1, n.second - 1);
            if ((n.first[0] & 0x1Fu) == 7) parse_sps(rbsp.data(), rbsp.size());
            else if ((n.first[0] & 0x1Fu) == 8) parse_pps(rbsp.data(), rbsp.size());
        }
    }

    void extract_nals(const uint8_t* data, size_t len,
                      std::vector<std::pair<const uint8_t*, size_t>>& out) const {
        // Check Annex-B start code first
        bool looks_annexb = (len >= 4 && data[0] == 0 && data[1] == 0 &&
                             ((data[2] == 1) || (data[2] == 0 && data[3] == 1)));
        if (!looks_annexb && avcc_nal_len_size_ > 0) {
            size_t pos = 0;
            while (pos + avcc_nal_len_size_ <= len) {
                uint32_t sz = 0;
                for (uint32_t k = 0; k < avcc_nal_len_size_; ++k) sz = (sz << 8) | data[pos + k];
                pos += avcc_nal_len_size_;
                if (sz == 0 || pos + sz > len) break;
                out.emplace_back(data + pos, sz);
                pos += sz;
            }
            if (!out.empty()) return;
        }

        // Annex-B start-code scan
        size_t i = 0;
        while (i + 3 <= len) {
            size_t sc = 0;
            if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1) sc = 3;
            else if (i + 4 <= len && data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 0 && data[i + 3] == 1) sc = 4;
            if (sc > 0) {
                size_t start = i + sc;
                size_t j = start;
                while (j + 3 <= len) {
                    if (data[j] == 0 && data[j + 1] == 0 &&
                        (data[j + 2] == 1 || (j + 3 < len && data[j + 2] == 0 && data[j + 3] == 1)))
                        break;
                    ++j;
                }
                if (j > start) out.emplace_back(data + start, j - start);
                i = j;
            } else {
                ++i;
            }
        }
    }

    void parse_sps(const uint8_t* rbsp, size_t len) {
        h264_detail::BitReader br(rbsp, len);
        Sps s;
        s.profile_idc = static_cast<uint8_t>(br.read(8));
        (void)br.read(8); // constraint flags
        (void)br.read(8); // level_idc
        (void)br.read_ue(); // sps_id
        if (s.profile_idc == 100 || s.profile_idc == 110 || s.profile_idc == 122 ||
            s.profile_idc == 244 || s.profile_idc == 44  || s.profile_idc == 83  ||
            s.profile_idc == 86  || s.profile_idc == 118 || s.profile_idc == 128) {
            uint32_t cf = br.read_ue();
            if (cf == 3) (void)br.read(1);
            (void)br.read_ue(); // bit_depth_luma_minus8
            (void)br.read_ue(); // bit_depth_chroma_minus8
            (void)br.read(1);   // qpprime_y_zero_transform_bypass
            if (br.read(1)) {   // seq_scaling_matrix_present
                for (int i = 0; i < (cf != 3 ? 8 : 12); ++i) {
                    if (br.read(1)) {
                        int sz = (i < 6) ? 16 : 64;
                        int last = 8, next = 8;
                        for (int j = 0; j < sz; ++j) {
                            if (next != 0) next = (last + br.read_se() + 256) & 255;
                            last = (next == 0) ? last : next;
                        }
                    }
                }
            }
        }
        s.log2_max_frame_num = br.read_ue() + 4u;
        s.poc_type = br.read_ue();
        if (s.poc_type == 0) {
            s.log2_max_poc_lsb = br.read_ue() + 4u;
        } else if (s.poc_type == 1) {
            (void)br.read(1); (void)br.read_se(); (void)br.read_se();
            uint32_t n = br.read_ue();
            for (uint32_t i = 0; i < n && i < 256; ++i) (void)br.read_se();
        }
        (void)br.read_ue(); // max_num_ref_frames
        (void)br.read(1);   // gaps_in_frame_num_allowed
        s.mb_w = br.read_ue() + 1u;
        s.mb_h = br.read_ue() + 1u;
        bool frame_mbs_only = br.read(1) != 0;
        if (!frame_mbs_only) { s.mb_h *= 2u; (void)br.read(1); }
        (void)br.read(1); // direct_8x8_inference
        if (br.read(1)) { // frame_cropping_flag
            s.crop_l = br.read_ue() * 2u;
            s.crop_r = br.read_ue() * 2u;
            s.crop_t = br.read_ue() * 2u;
            s.crop_b = br.read_ue() * 2u;
        }
        if (s.mb_w == 0 || s.mb_h == 0 || s.mb_w > 512 || s.mb_h > 512) return;
        s.valid = true;
        sps_ = s;
        uint32_t raw_w = s.mb_w * 16u;
        uint32_t raw_h = s.mb_h * 16u;
        width_  = (raw_w > s.crop_l + s.crop_r) ? (raw_w - s.crop_l - s.crop_r) : raw_w;
        height_ = (raw_h > s.crop_t + s.crop_b) ? (raw_h - s.crop_t - s.crop_b) : raw_h;
        y_stride_ = raw_w;
        c_stride_ = raw_w >> 1;
        cur_y_.assign(static_cast<size_t>(y_stride_) * raw_h, 16);
        cur_u_.assign(static_cast<size_t>(c_stride_) * (raw_h >> 1), 128);
        cur_v_.assign(static_cast<size_t>(c_stride_) * (raw_h >> 1), 128);
        ref_y_ = cur_y_; ref_u_ = cur_u_; ref_v_ = cur_v_;
    }

    void parse_pps(const uint8_t* rbsp, size_t len) {
        h264_detail::BitReader br(rbsp, len);
        Pps p;
        (void)br.read_ue(); // pps_id
        (void)br.read_ue(); // sps_id
        p.cabac = br.read(1) != 0;
        (void)br.read(1); // bottom_field_pic_order_in_frame_present
        uint32_t nsg = br.read_ue();
        (void)nsg;
        (void)br.read_ue(); // num_ref_idx_l0
        (void)br.read_ue(); // num_ref_idx_l1
        (void)br.read(1);   // weighted_pred
        (void)br.read(2);   // weighted_bipred
        p.init_qp = 26 + br.read_se();
        (void)br.read_se(); // pic_init_qs
        p.chroma_qp_off = br.read_se();
        p.deblock_ctrl = br.read(1) != 0;
        p.valid = true;
        pps_ = p;
    }

    void pred_i16x16(uint32_t mbx, uint32_t mby, int mode) {
        const uint32_t x0 = mbx * 16u, y0 = mby * 16u;
        const bool has_l = mbx > 0, has_t = mby > 0;
        uint8_t* dst = cur_y_.data() + static_cast<size_t>(y0) * y_stride_ + x0;
        if (mode == 0 && has_t) { // Vertical
            const uint8_t* top = dst - y_stride_;
            for (int r = 0; r < 16; ++r) std::memcpy(dst + r * y_stride_, top, 16);
        } else if (mode == 1 && has_l) { // Horizontal
            for (int r = 0; r < 16; ++r) std::memset(dst + r * y_stride_, dst[r * y_stride_ - 1], 16);
        } else if (mode == 3 && has_l && has_t) { // Plane
            int H = 0, V = 0;
            const uint8_t* top = dst - y_stride_;
            for (int i = 0; i < 8; ++i) {
                H += (i + 1) * (static_cast<int>(top[8 + i]) - static_cast<int>(top[6 - i]));
                V += (i + 1) * (static_cast<int>(dst[(8 + i) * y_stride_ - 1]) - static_cast<int>(dst[(6 - i) * y_stride_ - 1]));
            }
            int a = 16 * (static_cast<int>(dst[15 * y_stride_ - 1]) + static_cast<int>(top[15]));
            int b = (5 * H + 32) >> 6;
            int c = (5 * V + 32) >> 6;
            for (int y = 0; y < 16; ++y)
                for (int x = 0; x < 16; ++x)
                    dst[y * y_stride_ + x] = h264_detail::clamp8((a + b * (x - 7) + c * (y - 7) + 16) >> 5);
        } else { // DC (mode 2 or fallback)
            int sum = 0, cnt = 0;
            if (has_t) { for (int i = 0; i < 16; ++i) sum += dst[-static_cast<ptrdiff_t>(y_stride_) + i]; cnt += 16; }
            if (has_l) { for (int i = 0; i < 16; ++i) sum += dst[i * y_stride_ - 1]; cnt += 16; }
            uint8_t dc = cnt ? static_cast<uint8_t>((sum + (cnt >> 1)) / cnt) : 128;
            for (int r = 0; r < 16; ++r) std::memset(dst + r * y_stride_, dc, 16);
        }
    }

    void pred_i4x4(uint32_t x0, uint32_t y0, int mode) {
        uint8_t* dst = cur_y_.data() + static_cast<size_t>(y0) * y_stride_ + x0;
        const bool has_l = x0 > 0, has_t = y0 > 0;
        uint8_t T[8], L[4];
        for (int i = 0; i < 4; ++i) T[i] = has_t ? dst[-static_cast<ptrdiff_t>(y_stride_) + i] : 128;
        bool has_tr = has_t && (x0 + 4 < y_stride_);
        for (int i = 0; i < 4; ++i) T[4 + i] = has_tr ? dst[-static_cast<ptrdiff_t>(y_stride_) + 4 + i] : T[3];
        for (int i = 0; i < 4; ++i) L[i] = has_l ? dst[i * y_stride_ - 1] : 128;
        uint8_t TL = (has_l && has_t) ? dst[-static_cast<ptrdiff_t>(y_stride_) - 1] : (has_t ? T[0] : L[0]);

        if (mode == 0 && has_t) {
            for (int y = 0; y < 4; ++y) std::memcpy(dst + y * y_stride_, T, 4);
        } else if (mode == 1 && has_l) {
            for (int y = 0; y < 4; ++y) std::memset(dst + y * y_stride_, L[y], 4);
        } else if (mode == 3 && has_t) { // Diag-Down-Left
            for (int y = 0; y < 4; ++y)
                for (int x = 0; x < 4; ++x)
                    dst[y * y_stride_ + x] = (x == 3 && y == 3)
                        ? static_cast<uint8_t>((T[6] + 3 * T[7] + 2) >> 2)
                        : static_cast<uint8_t>((T[x + y] + 2 * T[x + y + 1] + T[x + y + 2] + 2) >> 2);
        } else if (mode == 4 && has_l && has_t) { // Diag-Down-Right
            uint8_t p[9] = {L[3], L[2], L[1], L[0], TL, T[0], T[1], T[2], T[3]};
            for (int y = 0; y < 4; ++y)
                for (int x = 0; x < 4; ++x) {
                    int idx = 4 + x - y;
                    dst[y * y_stride_ + x] = static_cast<uint8_t>((p[idx - 1] + 2 * p[idx] + p[idx + 1] + 2) >> 2);
                }
        } else { // DC (mode 2 & fallback)
            int sum = 0, cnt = 0;
            if (has_t) { for (int i = 0; i < 4; ++i) sum += T[i]; cnt += 4; }
            if (has_l) { for (int i = 0; i < 4; ++i) sum += L[i]; cnt += 4; }
            uint8_t dc = cnt ? static_cast<uint8_t>((sum + (cnt >> 1)) / cnt) : 128;
            for (int y = 0; y < 4; ++y) std::memset(dst + y * y_stride_, dc, 4);
        }
    }

    void pred_chroma8x8(std::vector<uint8_t>& plane, uint32_t mbx, uint32_t mby, int mode) {
        const uint32_t x0 = mbx * 8u, y0 = mby * 8u;
        const bool has_l = mbx > 0, has_t = mby > 0;
        uint8_t* dst = plane.data() + static_cast<size_t>(y0) * c_stride_ + x0;
        if (mode == 1 && has_l) { // Horizontal
            for (int y = 0; y < 8; ++y) std::memset(dst + y * c_stride_, dst[y * c_stride_ - 1], 8);
        } else if (mode == 2 && has_t) { // Vertical
            const uint8_t* top = dst - c_stride_;
            for (int y = 0; y < 8; ++y) std::memcpy(dst + y * c_stride_, top, 8);
        } else if (mode == 3 && has_l && has_t) { // Plane
            int H = 0, V = 0;
            const uint8_t* top = dst - c_stride_;
            for (int i = 0; i < 4; ++i) {
                H += (i + 1) * (static_cast<int>(top[4 + i]) - static_cast<int>(top[2 - i]));
                V += (i + 1) * (static_cast<int>(dst[(4 + i) * c_stride_ - 1]) - static_cast<int>(dst[(2 - i) * c_stride_ - 1]));
            }
            int a = 16 * (static_cast<int>(dst[7 * c_stride_ - 1]) + static_cast<int>(top[7]));
            int b = (17 * H + 16) >> 5;
            int c = (17 * V + 16) >> 5;
            for (int y = 0; y < 8; ++y)
                for (int x = 0; x < 8; ++x)
                    dst[y * c_stride_ + x] = h264_detail::clamp8((a + b * (x - 3) + c * (y - 3) + 16) >> 5);
        } else { // DC
            int sum = 0, cnt = 0;
            if (has_t) { for (int i = 0; i < 8; ++i) sum += dst[-static_cast<ptrdiff_t>(c_stride_) + i]; cnt += 8; }
            if (has_l) { for (int i = 0; i < 8; ++i) sum += dst[i * c_stride_ - 1]; cnt += 8; }
            uint8_t dc = cnt ? static_cast<uint8_t>((sum + (cnt >> 1)) / cnt) : 128;
            for (int y = 0; y < 8; ++y) std::memset(dst + y * c_stride_, dc, 8);
        }
    }

    // Motion compensation for a block (mvx, mvy in 1/4-luma-pel units) using dsp_ops().mc_bilinear_row!
    void mc_block(uint32_t x0, uint32_t y0, uint32_t bw, uint32_t bh, int mvx, int mvy) {
        if (ref_y_.empty()) return;
        const int ix = static_cast<int>(x0) + (mvx >> 2);
        const int iy = static_cast<int>(y0) + (mvy >> 2);
        const int fx = (mvx & 3) * 4; // 0..12 in 1/16 pel
        const int fy = (mvy & 3) * 4;
        const int max_x = static_cast<int>(y_stride_) - 1;
        const int max_y = static_cast<int>(sps_.mb_h * 16u) - 1;

        std::vector<uint8_t> r0(bw + 1), r1(bw + 1);
        for (uint32_t r = 0; r < bh; ++r) {
            int sy0 = std::clamp(iy + static_cast<int>(r), 0, max_y);
            int sy1 = std::clamp(sy0 + 1, 0, max_y);
            const uint8_t* p0 = ref_y_.data() + static_cast<size_t>(sy0) * y_stride_;
            const uint8_t* p1 = ref_y_.data() + static_cast<size_t>(sy1) * y_stride_;
            for (uint32_t c = 0; c <= bw; ++c) {
                int sx = std::clamp(ix + static_cast<int>(c), 0, max_x);
                r0[c] = p0[sx];
                r1[c] = p1[sx];
            }
            uint8_t* dst = cur_y_.data() + static_cast<size_t>(y0 + r) * y_stride_ + x0;
            dsp_ops().mc_bilinear_row(dst, r0.data(), r1.data(), bw, fx, fy);
        }

        // Chroma 4:2:0 MC (1/8 pel -> scale to 1/16 pel by *2)
        const uint32_t cx0 = x0 >> 1, cy0 = y0 >> 1, cbw = bw >> 1, cbh = bh >> 1;
        const int cix = static_cast<int>(cx0) + (mvx >> 3);
        const int ciy = static_cast<int>(cy0) + (mvy >> 3);
        const int cfx = (mvx & 7) * 2;
        const int cfy = (mvy & 7) * 2;
        const int cmax_x = static_cast<int>(c_stride_) - 1;
        const int cmax_y = static_cast<int>(sps_.mb_h * 8u) - 1;

        auto mc_plane = [&](const std::vector<uint8_t>& ref, std::vector<uint8_t>& cur) {
            std::vector<uint8_t> cr0(cbw + 1), cr1(cbw + 1);
            for (uint32_t r = 0; r < cbh; ++r) {
                int sy0 = std::clamp(ciy + static_cast<int>(r), 0, cmax_y);
                int sy1 = std::clamp(sy0 + 1, 0, cmax_y);
                const uint8_t* p0 = ref.data() + static_cast<size_t>(sy0) * c_stride_;
                const uint8_t* p1 = ref.data() + static_cast<size_t>(sy1) * c_stride_;
                for (uint32_t c = 0; c <= cbw; ++c) {
                    int sx = std::clamp(cix + static_cast<int>(c), 0, cmax_x);
                    cr0[c] = p0[sx];
                    cr1[c] = p1[sx];
                }
                uint8_t* dst = cur.data() + static_cast<size_t>(cy0 + r) * c_stride_ + cx0;
                dsp_ops().mc_bilinear_row(dst, cr0.data(), cr1.data(), cbw, cfx, cfy);
            }
        };
        mc_plane(ref_u_, cur_u_);
        mc_plane(ref_v_, cur_v_);
    }

    bool decode_slice(const uint8_t* rbsp, size_t len, bool is_idr, bool is_ref) {
        if (!sps_.valid || !pps_.valid || len == 0) return false;
        h264_detail::BitReader br(rbsp, len);

        const uint32_t first_mb = br.read_ue();
        const uint32_t slice_type = br.read_ue() % 5u; // 0=P, 1=B, 2=I
        (void)br.read_ue(); // pps_id
        (void)br.read(sps_.log2_max_frame_num); // frame_num
        if (is_idr) (void)br.read_ue(); // idr_pic_id
        if (sps_.poc_type == 0) (void)br.read(sps_.log2_max_poc_lsb);
        if (slice_type == 0 || slice_type == 1) {
            if (br.read(1)) { // num_ref_idx_active_override_flag
                (void)br.read_ue();
                if (slice_type == 1) (void)br.read_ue();
            }
        }
        // ref_pic_list_modification
        if (slice_type == 0 || slice_type == 1) {
            if (br.read(1)) {
                uint32_t op = 0;
                while ((op = br.read_ue()) != 3 && br.bits_left() > 0) (void)br.read_ue();
            }
        }
        // dec_ref_pic_marking
        if (is_ref) {
            if (is_idr) { (void)br.read(1); (void)br.read(1); }
            else if (br.read(1)) {
                uint32_t op = 0;
                while ((op = br.read_ue()) != 0 && br.bits_left() > 0) {
                    (void)br.read_ue();
                    if (op == 3) (void)br.read_ue();
                }
            }
        }
        if (pps_.cabac && slice_type != 2) (void)br.read_ue(); // cabac_init_idc
        int qp = std::clamp(pps_.init_qp + br.read_se(), 0, 51);
        if (pps_.deblock_ctrl) {
            uint32_t df = br.read_ue();
            if (df != 1) { (void)br.read_se(); (void)br.read_se(); }
        }

        const uint32_t total_mbs = sps_.mb_w * sps_.mb_h;
        std::vector<uint8_t> nz_y(static_cast<size_t>(sps_.mb_w * 4u) * (sps_.mb_h * 4u), 0);
        std::vector<uint8_t> nz_u(static_cast<size_t>(sps_.mb_w * 2u) * (sps_.mb_h * 2u), 0);
        std::vector<uint8_t> nz_v(static_cast<size_t>(sps_.mb_w * 2u) * (sps_.mb_h * 2u), 0);
        std::vector<int16_t> mv_x(total_mbs, 0), mv_y(total_mbs, 0);

        auto get_nc_y = [&](uint32_t bx, uint32_t by) -> int {
            bool hl = bx > 0, ht = by > 0;
            int nl = hl ? nz_y[by * (sps_.mb_w * 4u) + (bx - 1)] : 0;
            int nt = ht ? nz_y[(by - 1) * (sps_.mb_w * 4u) + bx] : 0;
            if (hl && ht) return (nl + nt + 1) >> 1;
            return hl ? nl : (ht ? nt : 0);
        };
        auto get_nc_c = [&](const std::vector<uint8_t>& nz, uint32_t bx, uint32_t by) -> int {
            bool hl = bx > 0, ht = by > 0;
            int nl = hl ? nz[by * (sps_.mb_w * 2u) + (bx - 1)] : 0;
            int nt = ht ? nz[(by - 1) * (sps_.mb_w * 2u) + bx] : 0;
            if (hl && ht) return (nl + nt + 1) >> 1;
            return hl ? nl : (ht ? nt : 0);
        };

        auto decode_chroma_residual = [&](uint32_t mbx, uint32_t mby, int cbp_c, int cur_qp) {
            if (cbp_c == 0) return;
            const int qpc = h264_detail::kChromaQp[std::clamp(cur_qp + pps_.chroma_qp_off, 0, 51)];
            int16_t dc_u[4]{}, dc_v[4]{};
            h264_detail::decode_cavlc_block(br, -1, 4, dc_u);
            h264_detail::decode_cavlc_block(br, -1, 4, dc_v);
            h264_detail::hadamard_2x2(dc_u, qpc);
            h264_detail::hadamard_2x2(dc_v, qpc);

            auto do_plane = [&](std::vector<uint8_t>& plane, std::vector<uint8_t>& nz, const int16_t dc[4]) {
                for (int b = 0; b < 4; ++b) {
                    uint32_t bx = mbx * 2u + static_cast<uint32_t>(b & 1);
                    uint32_t by = mby * 2u + static_cast<uint32_t>(b >> 1);
                    int16_t ac[15]{};
                    int nc = 0;
                    if (cbp_c == 2) {
                        nc = h264_detail::decode_cavlc_block(br, get_nc_c(nz, bx, by), 15, ac);
                    }
                    nz[by * (sps_.mb_w * 2u) + bx] = static_cast<uint8_t>(nc);
                    int16_t blk[16]{};
                    blk[0] = dc[b];
                    for (int k = 0; k < 15; ++k) blk[h264_detail::kZigzag4x4[k + 1]] = ac[k];
                    h264_detail::dequant_4x4(blk, qpc, true);
                    uint8_t* dst = plane.data() + static_cast<size_t>(by * 4u) * c_stride_ + (bx * 4u);
                    dsp_ops().idct4x4_add(dst, static_cast<int>(c_stride_), blk);
                }
            };
            do_plane(cur_u_, nz_u, dc_u);
            do_plane(cur_v_, nz_v, dc_v);
        };

        // 4x4 block scan order within a 16x16 macroblock (8x8 quadrants, each 2x2)
        static constexpr uint8_t kBlkX[16] = {0,1,0,1, 2,3,2,3, 0,1,0,1, 2,3,2,3};
        static constexpr uint8_t kBlkY[16] = {0,0,1,1, 0,0,1,1, 2,2,3,3, 2,2,3,3};

        uint32_t mb_idx = first_mb;
        while (mb_idx < total_mbs && br.bits_left() > 0) {
            if (slice_type == 0) { // P-slice mb_skip_run
                uint32_t skip = br.read_ue();
                while (skip-- > 0 && mb_idx < total_mbs) {
                    uint32_t mbx = mb_idx % sps_.mb_w, mby = mb_idx / sps_.mb_w;
                    int pmvx = (mbx > 0) ? mv_x[mb_idx - 1] : 0;
                    int pmvy = (mbx > 0) ? mv_y[mb_idx - 1] : 0;
                    mv_x[mb_idx] = static_cast<int16_t>(pmvx);
                    mv_y[mb_idx] = static_cast<int16_t>(pmvy);
                    mc_block(mbx * 16u, mby * 16u, 16, 16, pmvx, pmvy);
                    ++mb_idx;
                }
                if (mb_idx >= total_mbs || br.bits_left() == 0) break;
            }

            const uint32_t mbx = mb_idx % sps_.mb_w;
            const uint32_t mby = mb_idx / sps_.mb_w;
            uint32_t raw_type = br.read_ue();
            bool is_intra = (slice_type == 2) || (slice_type == 0 && raw_type >= 5);
            uint32_t itype = (slice_type == 2) ? raw_type : (raw_type >= 5 ? raw_type - 5 : 0);

            if (is_intra) {
                if (itype == 25) { // I_PCM
                    br.byte_align();
                    for (uint32_t y = 0; y < 16; ++y)
                        for (uint32_t x = 0; x < 16; ++x)
                            cur_y_[(mby * 16u + y) * y_stride_ + mbx * 16u + x] = static_cast<uint8_t>(br.read(8));
                    for (uint32_t y = 0; y < 8; ++y)
                        for (uint32_t x = 0; x < 8; ++x)
                            cur_u_[(mby * 8u + y) * c_stride_ + mbx * 8u + x] = static_cast<uint8_t>(br.read(8));
                    for (uint32_t y = 0; y < 8; ++y)
                        for (uint32_t x = 0; x < 8; ++x)
                            cur_v_[(mby * 8u + y) * c_stride_ + mbx * 8u + x] = static_cast<uint8_t>(br.read(8));
                } else if (itype == 0) { // I_4x4
                    int modes[16]{};
                    for (int b = 0; b < 16; ++b) {
                        bool prev_flag = br.read(1) != 0;
                        int mpm = 2; // DC default
                        modes[b] = prev_flag ? mpm : static_cast<int>(br.read(3));
                        if (!prev_flag && modes[b] >= mpm) ++modes[b];
                    }
                    int chroma_mode = static_cast<int>(br.read_ue());
                    uint32_t cbp_idx = br.read_ue();
                    uint8_t cbp = (cbp_idx < 48) ? h264_detail::kCbpIntra4x4[cbp_idx] : 0;
                    int cbp_l = cbp & 15, cbp_c = cbp >> 4;
                    if (cbp_l > 0 || cbp_c > 0) qp = std::clamp(qp + br.read_se(), 0, 51);

                    for (int b = 0; b < 16; ++b) {
                        uint32_t bx = mbx * 4u + kBlkX[b], by = mby * 4u + kBlkY[b];
                        pred_i4x4(bx * 4u, by * 4u, modes[b]);
                        if (cbp_l & (1 << (b >> 2))) {
                            int16_t raw[16]{};
                            int nc = h264_detail::decode_cavlc_block(br, get_nc_y(bx, by), 16, raw);
                            nz_y[by * (sps_.mb_w * 4u) + bx] = static_cast<uint8_t>(nc);
                            if (nc > 0) {
                                int16_t blk[16]{};
                                for (int k = 0; k < 16; ++k) blk[h264_detail::kZigzag4x4[k]] = raw[k];
                                h264_detail::dequant_4x4(blk, qp, false);
                                uint8_t* dst = cur_y_.data() + static_cast<size_t>(by * 4u) * y_stride_ + (bx * 4u);
                                dsp_ops().idct4x4_add(dst, static_cast<int>(y_stride_), blk);
                            }
                        }
                    }
                    pred_chroma8x8(cur_u_, mbx, mby, chroma_mode);
                    pred_chroma8x8(cur_v_, mbx, mby, chroma_mode);
                    decode_chroma_residual(mbx, mby, cbp_c, qp);
                } else if (itype >= 1 && itype <= 24) { // I_16x16
                    int m = static_cast<int>(itype - 1);
                    int pred_mode = m & 3;
                    int cbp_c = (m >> 2) % 3;
                    int cbp_l = (m >= 12) ? 15 : 0;
                    int chroma_mode = static_cast<int>(br.read_ue());
                    qp = std::clamp(qp + br.read_se(), 0, 51);

                    pred_i16x16(mbx, mby, pred_mode);
                    pred_chroma8x8(cur_u_, mbx, mby, chroma_mode);
                    pred_chroma8x8(cur_v_, mbx, mby, chroma_mode);

                    int16_t dc_raw[16]{}, dc_mat[16]{};
                    h264_detail::decode_cavlc_block(br, get_nc_y(mbx * 4u, mby * 4u), 16, dc_raw);
                    for (int k = 0; k < 16; ++k) dc_mat[h264_detail::kZigzag4x4[k]] = dc_raw[k];
                    h264_detail::hadamard_4x4(dc_mat, qp);

                    for (int b = 0; b < 16; ++b) {
                        uint32_t bx = mbx * 4u + kBlkX[b], by = mby * 4u + kBlkY[b];
                        int16_t ac[15]{};
                        int nc = 0;
                        if (cbp_l) {
                            nc = h264_detail::decode_cavlc_block(br, get_nc_y(bx, by), 15, ac);
                        }
                        nz_y[by * (sps_.mb_w * 4u) + bx] = static_cast<uint8_t>(nc);
                        int16_t blk[16]{};
                        blk[0] = dc_mat[kBlkY[b] * 4 + kBlkX[b]];
                        for (int k = 0; k < 15; ++k) blk[h264_detail::kZigzag4x4[k + 1]] = ac[k];
                        h264_detail::dequant_4x4(blk, qp, true);
                        uint8_t* dst = cur_y_.data() + static_cast<size_t>(by * 4u) * y_stride_ + (bx * 4u);
                        dsp_ops().idct4x4_add(dst, static_cast<int>(y_stride_), blk);
                    }
                    decode_chroma_residual(mbx, mby, cbp_c, qp);
                }
            } else {
                // P-macroblock (P_L0_16x16 / 16x8 / 8x16)
                int pmvx = (mbx > 0) ? mv_x[mb_idx - 1] : 0;
                int pmvy = (mbx > 0) ? mv_y[mb_idx - 1] : 0;
                if (raw_type == 0) { // P_L0_16x16
                    int mx = pmvx + br.read_se();
                    int my = pmvy + br.read_se();
                    mv_x[mb_idx] = static_cast<int16_t>(mx);
                    mv_y[mb_idx] = static_cast<int16_t>(my);
                    mc_block(mbx * 16u, mby * 16u, 16, 16, mx, my);
                } else if (raw_type == 1) { // P_L0_16x8
                    int mx0 = pmvx + br.read_se(), my0 = pmvy + br.read_se();
                    int mx1 = mx0 + br.read_se(),  my1 = my0 + br.read_se();
                    mv_x[mb_idx] = static_cast<int16_t>(mx1);
                    mv_y[mb_idx] = static_cast<int16_t>(my1);
                    mc_block(mbx * 16u, mby * 16u, 16, 8, mx0, my0);
                    mc_block(mbx * 16u, mby * 16u + 8u, 16, 8, mx1, my1);
                } else if (raw_type == 2) { // P_L0_8x16
                    int mx0 = pmvx + br.read_se(), my0 = pmvy + br.read_se();
                    int mx1 = mx0 + br.read_se(),  my1 = my0 + br.read_se();
                    mv_x[mb_idx] = static_cast<int16_t>(mx1);
                    mv_y[mb_idx] = static_cast<int16_t>(my1);
                    mc_block(mbx * 16u, mby * 16u, 8, 16, mx0, my0);
                    mc_block(mbx * 16u + 8u, mby * 16u, 8, 16, mx1, my1);
                } else {
                    mc_block(mbx * 16u, mby * 16u, 16, 16, pmvx, pmvy);
                }

                uint32_t cbp_idx = br.read_ue();
                uint8_t cbp = (cbp_idx < 48) ? h264_detail::kCbpInter[cbp_idx] : 0;
                int cbp_l = cbp & 15, cbp_c = cbp >> 4;
                if (cbp_l > 0 || cbp_c > 0) qp = std::clamp(qp + br.read_se(), 0, 51);
                for (int b = 0; b < 16; ++b) {
                    if (cbp_l & (1 << (b >> 2))) {
                        uint32_t bx = mbx * 4u + kBlkX[b], by = mby * 4u + kBlkY[b];
                        int16_t raw[16]{};
                        int nc = h264_detail::decode_cavlc_block(br, get_nc_y(bx, by), 16, raw);
                        nz_y[by * (sps_.mb_w * 4u) + bx] = static_cast<uint8_t>(nc);
                        if (nc > 0) {
                            int16_t blk[16]{};
                            for (int k = 0; k < 16; ++k) blk[h264_detail::kZigzag4x4[k]] = raw[k];
                            h264_detail::dequant_4x4(blk, qp, false);
                            uint8_t* dst = cur_y_.data() + static_cast<size_t>(by * 4u) * y_stride_ + (bx * 4u);
                            dsp_ops().idct4x4_add(dst, static_cast<int>(y_stride_), blk);
                        }
                    }
                }
                decode_chroma_residual(mbx, mby, cbp_c, qp);
            }
            ++mb_idx;
        }

        if (is_ref) {
            ref_y_ = cur_y_;
            ref_u_ = cur_u_;
            ref_v_ = cur_v_;
        }
        return true;
    }

    StreamInfo stream_;
    Sps sps_;
    Pps pps_;
    uint32_t avcc_nal_len_size_ = 4;
    uint32_t width_ = 0, height_ = 0;
    uint32_t y_stride_ = 0, c_stride_ = 0;
    std::vector<uint8_t> cur_y_, cur_u_, cur_v_;
    std::vector<uint8_t> ref_y_, ref_u_, ref_v_;
};

} // namespace media
