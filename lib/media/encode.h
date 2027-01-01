// Standards-conformant real-time media encoders (H.264 Baseline, AAC-LC, Opus CELT, MJPEG)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "media/types.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace media {

struct VideoEncoderConfig {
    uint32_t width = 640;
    uint32_t height = 360;
    uint32_t fps = 30;
    uint32_t bitrate_kbps = 1500;
    uint32_t keyframe_interval = 60;
    uint8_t  qp = 26;
};

struct AudioEncoderConfig {
    uint32_t sample_rate = 48000;
    uint32_t channels = 2;
    uint32_t bitrate_kbps = 128;
};

enum class H264Format : uint8_t {
    AnnexB = 0, // 00 00 00 01 start-code delimited NAL units
    Avcc   = 1, // 4-byte big-endian length-prefixed NAL units (MP4 / FLV / RTMP)
};

// ============================================================================
// Shared Encoder Bitstream Writer (MSB-first)
// ============================================================================
namespace enc_detail {

constexpr float kPi = 3.14159265358979323846f;

class BitWriter {
public:
    void clear() {
        buf_.clear();
        cur_ = 0;
        nbits_ = 0;
    }

    void reserve(size_t bytes) { buf_.reserve(bytes); }
    size_t bit_count() const { return buf_.size() * 8u + static_cast<size_t>(nbits_); }

    void write_bits(uint32_t val, unsigned n) {
        if (n == 0) return;
        for (unsigned i = n; i > 0; --i) {
            cur_ = static_cast<uint8_t>((cur_ << 1) | ((val >> (i - 1u)) & 1u));
            if (++nbits_ == 8) {
                buf_.push_back(cur_);
                cur_ = 0;
                nbits_ = 0;
            }
        }
    }

    void write_bit(uint32_t b) { write_bits(b & 1u, 1u); }

    void write_ue(uint32_t val) {
        uint64_t code = static_cast<uint64_t>(val) + 1ULL;
        unsigned bits = 0;
        for (uint64_t t = code; t > 1ULL; t >>= 1) ++bits;
        if (bits > 0) write_bits(0, bits);
        write_bits(static_cast<uint32_t>(code), bits + 1u);
    }

    void write_se(int32_t val) {
        uint32_t u = (val > 0) ? (static_cast<uint32_t>(val) * 2u - 1u)
                               : (static_cast<uint32_t>(-val) * 2u);
        write_ue(u);
    }

    void align_zero() {
        if (nbits_ > 0) {
            buf_.push_back(static_cast<uint8_t>(cur_ << (8 - nbits_)));
            cur_ = 0;
            nbits_ = 0;
        }
    }

    void write_rbsp_trailing_bits() {
        write_bit(1u);
        align_zero();
    }

    void write_byte_aligned(uint8_t b) {
        if (nbits_ == 0) {
            buf_.push_back(b);
        } else {
            write_bits(b, 8u);
        }
    }

    // Write JPEG entropy bits with 0xFF -> 0xFF 0x00 byte stuffing
    void write_jpeg_bits(uint32_t val, unsigned n) {
        for (unsigned i = n; i > 0; --i) {
            cur_ = static_cast<uint8_t>((cur_ << 1) | ((val >> (i - 1u)) & 1u));
            if (++nbits_ == 8) {
                buf_.push_back(cur_);
                if (cur_ == 0xFFu) buf_.push_back(0x00u);
                cur_ = 0;
                nbits_ = 0;
            }
        }
    }

    void flush_jpeg_ones() {
        if (nbits_ > 0) {
            uint8_t pad = static_cast<uint8_t>((1u << (8 - nbits_)) - 1u);
            uint8_t out = static_cast<uint8_t>((cur_ << (8 - nbits_)) | pad);
            buf_.push_back(out);
            if (out == 0xFFu) buf_.push_back(0x00u);
            cur_ = 0;
            nbits_ = 0;
        }
    }

    const std::vector<uint8_t>& bytes() const { return buf_; }
    std::vector<uint8_t>& bytes() { return buf_; }

private:
    std::vector<uint8_t> buf_;
    uint8_t cur_ = 0;
    int nbits_ = 0;
};

struct VlcCode {
    uint16_t code;
    uint8_t  len;
};

// ITU-T H.264 §7.3.1: Wrap RBSP with NAL header + emulation_prevention_three_byte (00 00 03)
inline std::vector<uint8_t> rbsp_to_nal(uint8_t nal_header, const uint8_t* rbsp, size_t len) {
    std::vector<uint8_t> nal;
    nal.reserve(len + 16u);
    nal.push_back(nal_header);
    int zeros = 0;
    for (size_t i = 0; i < len; ++i) {
        uint8_t b = rbsp[i];
        if (zeros == 2 && b <= 0x03u) {
            nal.push_back(0x03u);
            zeros = 0;
        }
        nal.push_back(b);
        zeros = (b == 0x00u) ? (zeros + 1) : 0;
    }
    return nal;
}

inline void append_nal_annexb(std::vector<uint8_t>& dst, const std::vector<uint8_t>& nal) {
    dst.push_back(0x00); dst.push_back(0x00); dst.push_back(0x00); dst.push_back(0x01);
    dst.insert(dst.end(), nal.begin(), nal.end());
}

inline void append_nal_avcc(std::vector<uint8_t>& dst, const std::vector<uint8_t>& nal) {
    uint8_t hdr[4];
    abi::wr_be32(hdr, static_cast<uint32_t>(nal.size()));
    dst.insert(dst.end(), hdr, hdr + 4);
    dst.insert(dst.end(), nal.begin(), nal.end());
}

// ============================================================================
// ITU-T H.264 Baseline Tables & Transform/CAVLC Helpers
// ============================================================================
namespace h264_enc {

constexpr uint8_t kZigzag4x4[16] = {
    0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15
};

constexpr uint8_t kBlkX[16] = {0,1,0,1, 2,3,2,3, 0,1,0,1, 2,3,2,3};
constexpr uint8_t kBlkY[16] = {0,0,1,1, 0,0,1,1, 2,2,3,3, 2,2,3,3};

constexpr uint8_t kPosClass[16] = {
    0, 2, 0, 2,
    2, 1, 2, 1,
    0, 2, 0, 2,
    2, 1, 2, 1
};

// Forward quantization multipliers (qp % 6, pos_class: 0=corner, 1=mid, 2=edge)
constexpr int32_t kQuantMf[6][3] = {
    {13107, 5243, 8066},
    {11916, 4660, 7490},
    {10082, 4194, 6554},
    { 9362, 3647, 5825},
    { 8192, 3355, 5243},
    { 7282, 2893, 4559}
};

// Inverse quantization scaling (ITU-T H.264 Table 8-14)
constexpr int16_t kDequantV[6][3] = {
    {10, 16, 13}, {11, 18, 14}, {13, 20, 16},
    {14, 23, 18}, {16, 25, 20}, {18, 29, 23}
};

// ITU-T H.264 Table 8-15: Chroma QP from Luma QP
constexpr uint8_t kChromaQp[52] = {
    0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,
    29,30,31,32,32,33,34,34,35,35,36,36,37,37,37,38,38,38,39,39,39,39
};

// ITU-T H.264 Table 9-5: coeff_token [table][total_coeff 0..16][trailing_ones 0..3]
// table 0: 0<=nC<2, table 1: 2<=nC<4, table 2: 4<=nC<8
constexpr VlcCode kCoeffToken[3][17][4] = {
    // 0 <= nC < 2
    {
        {{1,1},{0,0},{0,0},{0,0}},
        {{5,6},{1,2},{0,0},{0,0}},
        {{7,8},{4,6},{1,3},{0,0}},
        {{7,9},{6,8},{5,7},{3,5}},
        {{7,10},{6,9},{5,8},{3,6}},
        {{7,11},{6,10},{5,9},{4,7}},
        {{15,13},{6,11},{5,10},{4,8}},
        {{11,13},{14,13},{5,11},{4,9}},
        {{8,13},{10,13},{13,13},{4,10}},
        {{15,14},{14,14},{9,13},{4,11}},
        {{11,14},{10,14},{13,14},{12,13}},
        {{15,15},{14,15},{9,14},{12,14}},
        {{11,15},{10,15},{13,15},{8,14}},
        {{15,16},{1,15},{9,15},{12,15}},
        {{11,16},{14,16},{13,16},{8,15}},
        {{7,16},{10,16},{9,16},{12,16}},
        {{4,16},{6,16},{5,16},{8,16}},
    },
    // 2 <= nC < 4
    {
        {{3,2},{0,0},{0,0},{0,0}},
        {{11,6},{2,2},{0,0},{0,0}},
        {{7,6},{7,5},{3,3},{0,0}},
        {{7,7},{10,6},{9,6},{5,4}},
        {{7,8},{6,6},{5,6},{4,4}},
        {{4,8},{6,7},{5,7},{6,5}},
        {{7,9},{6,8},{5,8},{8,6}},
        {{15,11},{6,9},{5,9},{4,6}},
        {{11,11},{14,11},{13,11},{4,7}},
        {{15,12},{10,11},{9,11},{4,9}},
        {{11,12},{14,12},{13,12},{12,11}},
        {{8,12},{10,12},{9,12},{8,11}},
        {{15,13},{14,13},{13,13},{12,12}},
        {{11,13},{10,13},{9,13},{12,13}},
        {{7,13},{11,14},{6,13},{8,13}},
        {{9,14},{8,14},{10,14},{1,13}},
        {{7,14},{6,14},{5,14},{4,14}},
    },
    // 4 <= nC < 8
    {
        {{15,4},{0,0},{0,0},{0,0}},
        {{15,6},{14,4},{0,0},{0,0}},
        {{11,6},{15,5},{13,4},{0,0}},
        {{8,6},{12,5},{14,5},{12,4}},
        {{15,7},{10,5},{11,5},{11,4}},
        {{11,7},{8,5},{9,5},{10,4}},
        {{9,7},{14,6},{13,6},{9,4}},
        {{8,7},{10,6},{9,6},{8,4}},
        {{15,8},{14,7},{13,7},{13,5}},
        {{11,8},{14,8},{10,7},{12,6}},
        {{15,9},{10,8},{13,8},{12,7}},
        {{11,9},{14,9},{9,8},{12,8}},
        {{8,9},{10,9},{13,9},{8,8}},
        {{13,10},{7,9},{9,9},{12,9}},
        {{9,10},{12,10},{11,10},{10,10}},
        {{5,10},{8,10},{7,10},{6,10}},
        {{1,10},{4,10},{3,10},{2,10}},
    }
};

// ITU-T H.264 Table 9-5: Chroma DC 2x2 coeff_token [total_coeff 0..4][trailing_ones 0..3]
constexpr VlcCode kCoeffTokenChromaDc[5][4] = {
    {{1,2},{0,0},{0,0},{0,0}},
    {{7,6},{1,1},{0,0},{0,0}},
    {{4,6},{6,6},{1,3},{0,0}},
    {{3,6},{3,7},{2,7},{5,6}},
    {{2,6},{3,8},{2,8},{0,7}},
};

// ITU-T H.264 Table 9-7 & 9-8: total_zeros for 4x4 blocks [tc-1 (0..14)][tz (0..15)]
constexpr VlcCode kTotalZeros4x4[15][16] = {
    // tc = 1
    {{1,1},{3,3},{2,3},{3,4},{2,4},{3,5},{2,5},{3,6},{2,6},{3,7},{2,7},{3,8},{2,8},{3,9},{2,9},{1,9}},
    // tc = 2
    {{7,3},{6,3},{5,3},{4,3},{3,3},{5,4},{4,4},{3,4},{2,4},{3,5},{2,5},{3,6},{2,6},{1,6},{0,6},{0,0}},
    // tc = 3
    {{5,4},{7,3},{6,3},{5,3},{4,4},{3,4},{4,3},{3,3},{2,4},{3,5},{2,5},{1,6},{1,5},{0,6},{0,0},{0,0}},
    // tc = 4
    {{3,5},{7,3},{5,4},{4,4},{6,3},{5,3},{4,3},{3,4},{3,3},{2,4},{2,5},{0,5},{1,5},{0,0},{0,0},{0,0}},
    // tc = 5
    {{5,4},{4,4},{3,4},{7,3},{6,3},{5,3},{4,3},{3,3},{2,4},{1,5},{0,5},{1,4},{0,0},{0,0},{0,0},{0,0}},
    // tc = 6
    {{1,6},{1,5},{7,3},{6,3},{5,3},{4,3},{3,3},{2,3},{1,4},{1,3},{0,6},{0,0},{0,0},{0,0},{0,0},{0,0}},
    // tc = 7
    {{1,6},{1,5},{5,3},{4,3},{3,3},{3,2},{2,3},{1,4},{1,3},{0,6},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
    // tc = 8
    {{1,6},{1,4},{1,5},{3,3},{3,2},{2,2},{2,3},{1,3},{0,6},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
    // tc = 9
    {{1,6},{0,6},{1,4},{3,2},{2,2},{1,3},{1,2},{1,5},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
    // tc = 10
    {{1,5},{0,5},{1,3},{3,2},{2,2},{1,2},{1,4},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
    // tc = 11
    {{0,4},{1,4},{1,3},{2,3},{1,1},{3,3},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
    // tc = 12
    {{0,4},{1,4},{1,2},{1,1},{1,3},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
    // tc = 13
    {{0,3},{1,3},{1,1},{1,2},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
    // tc = 14
    {{0,2},{1,2},{1,1},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
    // tc = 15
    {{0,1},{1,1},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0},{0,0}},
};

// ITU-T H.264 Table 9-9a: total_zeros for Chroma DC 2x2 [tc-1 (0..2)][tz (0..3)]
constexpr VlcCode kTotalZeros2x2[3][4] = {
    {{1,1},{1,2},{1,3},{0,3}},
    {{1,1},{1,2},{0,2},{0,0}},
    {{1,1},{0,1},{0,0},{0,0}},
};

// ITU-T H.264 Table 9-10: run_before [min(zeros_left, 7) - 1][run (0..6)]
constexpr VlcCode kRunBefore[7][7] = {
    {{1,1},{0,1},{0,0},{0,0},{0,0},{0,0},{0,0}}, // zl = 1
    {{1,1},{1,2},{0,2},{0,0},{0,0},{0,0},{0,0}}, // zl = 2
    {{3,2},{2,2},{1,2},{0,2},{0,0},{0,0},{0,0}}, // zl = 3
    {{3,2},{2,2},{1,2},{1,3},{0,3},{0,0},{0,0}}, // zl = 4
    {{3,2},{2,2},{3,3},{2,3},{1,3},{0,3},{0,0}}, // zl = 5
    {{3,2},{0,3},{1,3},{3,3},{2,3},{5,3},{4,3}}, // zl = 6
    {{7,3},{6,3},{5,3},{4,3},{3,3},{2,3},{1,3}}, // zl >= 7
};

inline void write_coeff_token(BitWriter& bw, int nC, int tc, int t1) {
    if (nC == -1) {
        auto v = kCoeffTokenChromaDc[tc][t1];
        bw.write_bits(v.code, v.len);
    } else if (nC >= 8) {
        if (tc == 0) bw.write_bits(3u, 6u);
        else bw.write_bits(static_cast<uint32_t>(((tc - 1) << 2) | t1), 6u);
    } else {
        int tbl = (nC < 2) ? 0 : ((nC < 4) ? 1 : 2);
        auto v = kCoeffToken[tbl][tc][t1];
        bw.write_bits(v.code, v.len);
    }
}

inline void write_run_before(BitWriter& bw, int run, int zeros_left) {
    if (zeros_left <= 0) return;
    if (zeros_left <= 6) {
        auto v = kRunBefore[zeros_left - 1][run];
        bw.write_bits(v.code, v.len);
    } else if (run < 7) {
        auto v = kRunBefore[6][run];
        bw.write_bits(v.code, v.len);
    } else {
        // run >= 7: (run - 6) zeros followed by 1 (actually 3 + (run - 7) zeros + 1 = run - 4 zeros + 1? Wait:
        // Table 9-10: run=7 -> 0001 (3 zeros, 1), run=8 -> 00001 (4 zeros, 1), run=k -> (k-4) zeros + 1!
        bw.write_bits(1u, static_cast<unsigned>(run - 3));
    }
}

// Exact ITU-T H.264 §9.2 CAVLC block encoder (scan-ordered coefficients[0..max_num_coeff-1])
inline int encode_cavlc_block(BitWriter& bw, int nC, int max_num_coeff, const int16_t* coeffs) {
    int16_t levels[16]{};
    int runs[16]{};
    int tc = 0;
    int last_nz = -1;
    for (int i = max_num_coeff - 1; i >= 0; --i) {
        if (coeffs[i] != 0) {
            if (last_nz < 0) last_nz = i;
            levels[tc++] = std::clamp<int16_t>(coeffs[i], -2047, 2047);
        }
    }
    if (tc == 0) {
        write_coeff_token(bw, nC, 0, 0);
        return 0;
    }

    int t1 = 0;
    while (t1 < 3 && t1 < tc && (levels[t1] == 1 || levels[t1] == -1)) ++t1;
    write_coeff_token(bw, nC, tc, t1);

    // Trailing ones signs
    for (int i = 0; i < t1; ++i) {
        bw.write_bit(levels[i] < 0 ? 1u : 0u);
    }

    // Remaining levels (ITU-T H.264 §9.2.2)
    int suffix_len = (tc > 10 && t1 < 3) ? 1 : 0;
    for (int i = t1; i < tc; ++i) {
        int lv = levels[i];
        int level_code = (lv > 0) ? (2 * lv - 2) : (-2 * lv - 1);
        if (i == t1 && t1 < 3) level_code -= 2;

        int prefix = level_code >> suffix_len;
        if (prefix < 14) {
            bw.write_bits(1u, static_cast<unsigned>(prefix + 1));
            if (suffix_len > 0) {
                bw.write_bits(static_cast<uint32_t>(level_code & ((1 << suffix_len) - 1)),
                              static_cast<unsigned>(suffix_len));
            }
        } else if (suffix_len == 0 && level_code < 30) {
            bw.write_bits(1u, 15u); // 14 zeros + 1
            bw.write_bits(static_cast<uint32_t>(level_code - 14), 4u);
        } else if (suffix_len > 0 && prefix == 14) {
            bw.write_bits(1u, 15u); // 14 zeros + 1
            bw.write_bits(static_cast<uint32_t>(level_code - (14 << suffix_len)),
                          static_cast<unsigned>(suffix_len));
        } else {
            // Escape prefix = 15 with 12-bit suffix (covers all 8-bit Baseline levels |lv| <= 2047)
            int base = (15 << suffix_len) + (suffix_len == 0 ? 15 : 0);
            int suffix = std::clamp(level_code - base, 0, 4095);
            bw.write_bits(1u, 16u); // 15 zeros + 1
            bw.write_bits(static_cast<uint32_t>(suffix), 12u);
        }

        if (suffix_len == 0) suffix_len = 1;
        if (std::abs(lv) > (3 << (suffix_len - 1)) && suffix_len < 6) ++suffix_len;
    }

    // total_zeros
    int total_zeros = (last_nz + 1) - tc;
    if (tc < max_num_coeff) {
        if (max_num_coeff == 4) {
            auto v = kTotalZeros2x2[tc - 1][total_zeros];
            bw.write_bits(v.code, v.len);
        } else {
            auto v = kTotalZeros4x4[tc - 1][total_zeros];
            bw.write_bits(v.code, v.len);
        }
    }

    // Compute run_before for each non-zero coefficient in reverse scan order
    int idx = 0;
    int pos = last_nz;
    for (int k = 0; k < tc; ++k) {
        int next_pos = pos - 1;
        int r = 0;
        while (next_pos >= 0 && coeffs[next_pos] == 0) { ++r; --next_pos; }
        runs[idx++] = r;
        pos = next_pos;
    }

    int zeros_left = total_zeros;
    for (int i = 0; i < tc - 1 && zeros_left > 0; ++i) {
        write_run_before(bw, runs[i], zeros_left);
        zeros_left -= runs[i];
    }
    return tc;
}

// Forward 4x4 H.264 integer transform (ITU-T H.264)
inline void fdct4x4(const int16_t in[16], int32_t out[16]) {
    int32_t tmp[16];
    for (int i = 0; i < 4; ++i) {
        int32_t x0 = in[i * 4 + 0], x1 = in[i * 4 + 1], x2 = in[i * 4 + 2], x3 = in[i * 4 + 3];
        int32_t s0 = x0 + x3, s3 = x0 - x3;
        int32_t s1 = x1 + x2, s2 = x1 - x2;
        tmp[i * 4 + 0] = s0 + s1;
        tmp[i * 4 + 1] = 2 * s3 + s2;
        tmp[i * 4 + 2] = s0 - s1;
        tmp[i * 4 + 3] = s3 - 2 * s2;
    }
    for (int j = 0; j < 4; ++j) {
        int32_t x0 = tmp[0 * 4 + j], x1 = tmp[1 * 4 + j], x2 = tmp[2 * 4 + j], x3 = tmp[3 * 4 + j];
        int32_t s0 = x0 + x3, s3 = x0 - x3;
        int32_t s1 = x1 + x2, s2 = x1 - x2;
        out[0 * 4 + j] = s0 + s1;
        out[1 * 4 + j] = 2 * s3 + s2;
        out[2 * 4 + j] = s0 - s1;
        out[3 * 4 + j] = s3 - 2 * s2;
    }
}

inline void forward_hadamard_4x4(const int32_t in[16], int32_t out[16]) {
    int32_t tmp[16];
    for (int i = 0; i < 4; ++i) {
        int32_t a = in[i*4+0], b = in[i*4+1], c = in[i*4+2], d = in[i*4+3];
        int32_t e0 = a + c, e1 = a - c, e2 = b - d, e3 = b + d;
        tmp[i*4+0] = e0 + e3; tmp[i*4+1] = e1 + e2; tmp[i*4+2] = e1 - e2; tmp[i*4+3] = e0 - e3;
    }
    for (int j = 0; j < 4; ++j) {
        int32_t a = tmp[0*4+j], b = tmp[1*4+j], c = tmp[2*4+j], d = tmp[3*4+j];
        int32_t e0 = a + c, e1 = a - c, e2 = b - d, e3 = b + d;
        out[0*4+j] = (e0 + e3) / 2;
        out[1*4+j] = (e1 + e2) / 2;
        out[2*4+j] = (e1 - e2) / 2;
        out[3*4+j] = (e0 - e3) / 2;
    }
}

inline void inverse_hadamard_4x4_dequant(int16_t dc[16], int qp) {
    int32_t tmp[16];
    for (int i = 0; i < 4; ++i) {
        int32_t a = dc[i*4+0], b = dc[i*4+1], c = dc[i*4+2], d = dc[i*4+3];
        int32_t e0 = a + c, e1 = a - c, e2 = b - d, e3 = b + d;
        tmp[i*4+0] = e0 + e3; tmp[i*4+1] = e1 + e2; tmp[i*4+2] = e1 - e2; tmp[i*4+3] = e0 - e3;
    }
    const int32_t scale = kDequantV[qp % 6][0];
    const int q6 = qp / 6;
    for (int j = 0; j < 4; ++j) {
        int32_t a = tmp[0*4+j], b = tmp[1*4+j], c = tmp[2*4+j], d = tmp[3*4+j];
        int32_t e0 = a + c, e1 = a - c, e2 = b - d, e3 = b + d;
        int32_t r[4] = {e0 + e3, e1 + e2, e1 - e2, e0 - e3};
        for (int i = 0; i < 4; ++i) {
            int32_t v = r[i] * scale;
            dc[i*4+j] = static_cast<int16_t>((q6 >= 2) ? (v << (q6 - 2)) : ((v + (1 << (1 - q6))) >> (2 - q6)));
        }
    }
}

inline void inverse_hadamard_2x2_dequant(int16_t dc[4], int qpc) {
    int32_t a = dc[0], b = dc[1], c = dc[2], d = dc[3];
    int32_t r[4] = {a + b + c + d, a - b + c - d, a + b - c - d, a - b - c + d};
    const int32_t scale = kDequantV[qpc % 6][0];
    const int q6 = qpc / 6;
    for (int i = 0; i < 4; ++i) {
        int32_t v = r[i] * scale;
        dc[i] = static_cast<int16_t>((q6 >= 1) ? (v << (q6 - 1)) : (v >> 1));
    }
}

inline int16_t quant_val(int32_t c, int32_t mf, int qbits) {
    int32_t f = (1 << qbits) / 3;
    int32_t mag = (std::abs(c) * mf + f) >> qbits;
    if (mag > 2047) mag = 2047;
    return static_cast<int16_t>(c < 0 ? -mag : mag);
}

inline void idct4x4_add_local(uint8_t* dst, int stride, const int16_t c[16]) {
    int tmp[16];
    for (int i = 0; i < 4; ++i) {
        int c0 = c[i*4+0], c1 = c[i*4+1], c2 = c[i*4+2], c3 = c[i*4+3];
        int e0 = c0 + c2, e1 = c0 - c2;
        int e2 = (c1 >> 1) - c3, e3 = c1 + (c3 >> 1);
        tmp[i*4+0] = e0 + e3; tmp[i*4+1] = e1 + e2; tmp[i*4+2] = e1 - e2; tmp[i*4+3] = e0 - e3;
    }
    for (int j = 0; j < 4; ++j) {
        int t0 = tmp[0*4+j], t1 = tmp[1*4+j], t2 = tmp[2*4+j], t3 = tmp[3*4+j];
        int e0 = t0 + t2, e1 = t0 - t2;
        int e2 = (t1 >> 1) - t3, e3 = t1 + (t3 >> 1);
        int r[4] = {(e0 + e3 + 32) >> 6, (e1 + e2 + 32) >> 6, (e1 - e2 + 32) >> 6, (e0 - e3 + 32) >> 6};
        for (int i = 0; i < 4; ++i) {
            int v = static_cast<int>(dst[i * stride + j]) + r[i];
            dst[i * stride + j] = clamp_u8(v);
        }
    }
}

} // namespace h264_enc

// ============================================================================
// Fast Radix-2 FFT + Forward MDCT (shared by AAC-LC encoder)
// ============================================================================
struct ComplexF { float r, i; };

inline void fft_radix2_enc(ComplexF* x, size_t n) {
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) std::swap(x[i], x[j]);
    }
    for (size_t len = 2; len <= n; len <<= 1) {
        const float ang = -2.0f * kPi / static_cast<float>(len);
        const ComplexF wlen{std::cos(ang), std::sin(ang)};
        for (size_t i = 0; i < n; i += len) {
            ComplexF w{1.0f, 0.0f};
            const size_t half = len >> 1;
            for (size_t j = 0; j < half; ++j) {
                ComplexF u = x[i + j];
                ComplexF b = x[i + j + half];
                ComplexF v{b.r * w.r - b.i * w.i, b.r * w.i + b.i * w.r};
                x[i + j] = {u.r + v.r, u.i + v.i};
                x[i + j + half] = {u.r - v.r, u.i - v.i};
                w = {w.r * wlen.r - w.i * wlen.i, w.r * wlen.i + w.i * wlen.r};
            }
        }
    }
}

// O(N log N) forward MDCT: 2*M windowed time samples -> M spectral bins (M power of 2, e.g. 1024)
// Exact inverse of ISO/IEC 14496-3 IMDCT:
// X[k] = 2 * sum_{n=0}^{2M-1} y[n] * cos(pi/M * (n + 0.5 + M/2) * (k + 0.5))
inline void forward_mdct_pow2(const float* y, float* out, size_t M) {
    const size_t M2 = M * 2u;
    const size_t half = M >> 1;
    std::vector<float> z(M, 0.0f);
    for (size_t n = 0; n < M2; ++n) {
        size_t u = n + half;
        if (u < M)        z[u] += y[n];
        else if (u < M2)  z[M2 - 1u - u] -= y[n];
        else              z[u - M2] -= y[n];
    }

    std::vector<ComplexF> p(half);
    const float inv_m = kPi / static_cast<float>(M);
    for (size_t n = 0; n < half; ++n) {
        float ang = -inv_m * static_cast<float>(n);
        float c = std::cos(ang), s = std::sin(ang);
        float zr = z[2u * n], zi = z[M - 1u - 2u * n];
        p[n] = {zr * c - zi * s, zr * s + zi * c};
    }

    fft_radix2_enc(p.data(), half);

    for (size_t r = 0; r < half; ++r) {
        float ang = -inv_m * (static_cast<float>(r) + 0.25f);
        float c = std::cos(ang), s = std::sin(ang);
        float qr = p[r].r * c - p[r].i * s;
        float qi = p[r].r * s + p[r].i * c;
        out[2u * r] = 2.0f * qr;
        out[M - 1u - 2u * r] = -2.0f * qi;
    }
}

// ============================================================================
// ISO/IEC 14496-3 AAC-LC Standard Huffman Tables & Band Tables
// ============================================================================
namespace aac_enc {

constexpr uint32_t kSampleRates[16] = {
    96000, 88200, 64000, 48000, 44100, 32000, 24000, 22050,
    16000, 12000, 11025, 8000, 7350, 0, 0, 0
};

inline uint8_t sample_rate_index(uint32_t sr) {
    uint8_t best = 3; // 48000 default
    uint32_t best_diff = UINT32_MAX;
    for (uint8_t i = 0; i < 13; ++i) {
        uint32_t d = (sr > kSampleRates[i]) ? (sr - kSampleRates[i]) : (kSampleRates[i] - sr);
        if (d < best_diff) { best_diff = d; best = i; }
    }
    return best;
}

struct SfbTable {
    uint8_t num_sfb;
    uint16_t offsets[52];
};

inline SfbTable get_sfb_long(uint32_t sr) {
    static constexpr uint8_t kW96[41] = {
        4,4,4,4,4,4,4,4,4,4,4,4,4,4, 8,8,8,8,8, 12,12,12,12,12, 16,16, 24,28,36,44,
        64,64,64,64,64,64,64,64,64,64,64
    };
    static constexpr uint8_t kW64[47] = {
        4,4,4,4,4,4,4,4,4,4,4,4,4,4, 8,8,8,8, 12,12,12, 16,16,16, 20, 24,24, 28,36,
        40,40,40,40,40,40,40,40,40,40,40,40,40,40,40,40,40,40
    };
    static constexpr uint8_t kW48[49] = {
        4,4,4,4,4,4,4,4,4,4, 8,8,8,8,8,8,8, 12,12,12,12, 16,16, 20,20, 24,24, 28,28,
        32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,96
    };
    static constexpr uint8_t kW32[51] = {
        4,4,4,4,4,4,4,4,4,4, 8,8,8,8,8,8,8, 12,12,12,12, 16,16, 20,20, 24,24, 28,28,
        32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32,32
    };
    static constexpr uint8_t kW24[47] = {
        4,4,4,4,4,4,4,4,4,4,4, 8,8,8,8,8,8,8,8,8,8, 12,12,12,12, 16,16,16, 20,20,
        24,24, 28,28, 32,36,36,40,44,48,52,52, 64,64,64,64,64
    };
    static constexpr uint8_t kW16[43] = {
        8,8,8,8,8,8,8,8,8,8,8, 12,12,12,12,12,12,12,12,12, 16,16,16,16, 20,20,20,
        24,24, 28,28, 32,36,40,40,44,48,52,56,60, 64,64,64
    };
    static constexpr uint8_t kW8[40] = {
        12,12,12,12,12,12,12,12,12,12,12,12,12, 16,16,16,16,16,16,16, 20,20,20,20,
        24,24,24, 28,28, 32,36,36,40,44,48,52,56,60,64,80
    };
    const uint8_t* w = kW48;
    uint8_t n = 49;
    switch (sample_rate_index(sr)) {
    case 0: case 1:          w = kW96; n = 41; break;
    case 2:                  w = kW64; n = 47; break;
    case 3: case 4:          w = kW48; n = 49; break;
    case 5:                  w = kW32; n = 51; break;
    case 6: case 7:          w = kW24; n = 47; break;
    case 8: case 9: case 10: w = kW16; n = 43; break;
    default:                 w = kW8;  n = 40; break;
    }
    SfbTable t{};
    t.num_sfb = n;
    uint16_t acc = 0;
    for (uint8_t i = 0; i < n; ++i) {
        t.offsets[i] = acc;
        acc = static_cast<uint16_t>(std::min<uint32_t>(1024u, acc + w[i]));
    }
    t.offsets[n] = 1024;
    return t;
}

// Exact ISO/IEC 14496-3 Table 4.A.1 Scale Factor Huffman Codebook (121 entries, deltas -60..+60)
struct SfCode { uint32_t code; uint8_t len; };

inline SfCode sf_code(int delta) {
    static constexpr uint8_t kSfLens[121] = {
        18,18,18,18,19,19,19,19,19,19,19,19,19,19,19,19,
        19,19,19,18,19,18,17,17,16,17,16,16,16,16,15,15,
        14,14,14,14,14,14,13,13,12,12,12,11,12,11,10,10,
        10, 9, 9, 8, 8, 8, 7, 6, 6, 5, 4, 3, 1, 4, 4, 5,
         6, 6, 7, 7, 8, 8, 9, 9,10,10,10,11,11,11,11,12,
        12,13,13,13,14,14,16,15,16,15,18,19,19,19,19,19,
        19,19,19,19,19,19,19,19,19,19,19,19,19,19,19,19,
        19,19,19,19,19,19,19,19,19
    };
    static constexpr uint32_t kSfCodes[121] = {
        0x3ffe8,0x3ffe6,0x3ffe7,0x3ffe5,0x7fff5,0x7fff1,0x7ffed,0x7fff6,0x7ffee,0x7ffef,
        0x7fff0,0x7fffc,0x7fffd,0x7ffff,0x7fffe,0x7fff7,0x7fff8,0x7fffb,0x7fff9,0x3ffe4,
        0x7fffa,0x3ffe3,0x1ffef,0x1fff0,0x0fff5,0x1ffee,0x0fff2,0x0fff3,0x0fff4,0x0fff1,
        0x07ff6,0x07ff7,0x03ff9,0x03ff5,0x03ff7,0x03ff3,0x03ff6,0x03ff2,0x01ff7,0x01ff5,
        0x00ff9,0x00ff7,0x00ff6,0x007f9,0x00ff4,0x007f8,0x003f9,0x003f7,0x003f5,0x001f8,
        0x001f7,0x000fa,0x000f8,0x000f6,0x00079,0x0003a,0x00038,0x0001a,0x0000b,0x00004,
        0x00000,0x0000a,0x0000c,0x0001b,0x00039,0x0003b,0x00078,0x0007a,0x000f7,0x000f9,
        0x001f6,0x001f9,0x003f4,0x003f6,0x003f8,0x007f5,0x007f4,0x007f6,0x007f7,0x00ff5,
        0x00ff8,0x01ff4,0x01ff6,0x01ff8,0x03ff8,0x03ff4,0x0fff0,0x07ff4,0x0fff6,0x07ff5,
        0x3ffe2,0x7ffd9,0x7ffda,0x7ffdb,0x7ffdc,0x7ffdd,0x7ffde,0x7ffd8,0x7ffd2,0x7ffd3,
        0x7ffd4,0x7ffd5,0x7ffd6,0x7fff2,0x7ffdf,0x7ffe7,0x7ffe8,0x7ffe9,0x7ffea,0x7ffeb,
        0x7ffe6,0x7ffe0,0x7ffe1,0x7ffe2,0x7ffe3,0x7ffe4,0x7ffe5,0x7ffd7,0x7ffec,0x7fff4,
        0x7fff3
    };
    size_t idx = static_cast<size_t>(std::clamp(delta, -60, 60) + 60);
    return SfCode{kSfCodes[idx], kSfLens[idx]};
}

// Exact ISO/IEC 14496-3 Tables 4.A.2..4.A.12 Spectral Huffman Codebooks 1..11
struct CbView {
    const uint16_t* codes;
    const uint8_t*  lens;
};

inline CbView get_cb_view(uint8_t cb) {
    static constexpr uint8_t kCb1Lens[81] = {
        11, 9,11,10, 7,10,11, 9,11,10, 7,10, 7, 5, 7, 9,
         7,10,11, 9,11, 9, 7, 9,11, 9,11, 9, 7, 9, 7, 5,
         7, 9, 7, 9, 7, 5, 7, 5, 1, 5, 7, 5, 7, 9, 7, 9,
         7, 5, 7, 9, 7, 9,11, 9,11, 9, 7, 9,11, 9,11,10,
         7, 9, 7, 5, 7, 9, 7,10,11, 9,11,10, 7, 9,11, 9,
        11
    };
    static constexpr uint16_t kCb1Codes[81] = {
        0x07f8,0x01f1,0x07fd,0x03f5,0x0068,0x03f0,0x07f7,0x01ec,0x07f5,0x03f1,0x0072,0x03f4,
        0x0074,0x0011,0x0076,0x01eb,0x006c,0x03f6,0x07fc,0x01e1,0x07f1,0x01f0,0x0061,0x01f6,
        0x07f2,0x01ea,0x07fb,0x01f2,0x0069,0x01ed,0x0077,0x0017,0x006f,0x01e6,0x0064,0x01e5,
        0x0067,0x0015,0x0062,0x0012,0x0000,0x0014,0x0065,0x0016,0x006d,0x01e9,0x0063,0x01e4,
        0x006b,0x0013,0x0071,0x01e3,0x0070,0x01f3,0x07fe,0x01e7,0x07f3,0x01ef,0x0060,0x01ee,
        0x07f0,0x01e2,0x07fa,0x03f3,0x006a,0x01e8,0x0075,0x0010,0x0073,0x01f4,0x006e,0x03f7,
        0x07f6,0x01e0,0x07f9,0x03f2,0x0066,0x01f5,0x07ff,0x01f7,0x07f4
    };
    static constexpr uint8_t kCb2Lens[81] = {
         9, 7, 9, 8, 6, 8, 9, 8, 9, 8, 6, 7, 6, 5, 6, 7,
         6, 8, 9, 7, 8, 8, 6, 8, 9, 7, 9, 8, 6, 7, 6, 5,
         6, 7, 6, 8, 6, 5, 6, 5, 3, 5, 6, 5, 6, 8, 6, 7,
         6, 5, 6, 8, 6, 8, 9, 7, 9, 8, 6, 8, 8, 7, 9, 8,
         6, 7, 6, 4, 6, 8, 6, 7, 9, 7, 9, 7, 6, 8, 9, 7,
         9
    };
    static constexpr uint16_t kCb2Codes[81] = {
        0x01f3,0x006f,0x01fd,0x00eb,0x0023,0x00ea,0x01f7,0x00e8,0x01fa,0x00f2,0x002d,0x0070,
        0x0020,0x0006,0x002b,0x006e,0x0028,0x00e9,0x01f9,0x0066,0x00f8,0x00e7,0x001b,0x00f1,
        0x01f4,0x006b,0x01f5,0x00ec,0x002a,0x006c,0x002c,0x000a,0x0027,0x0067,0x001a,0x00f5,
        0x0024,0x0008,0x001f,0x0009,0x0000,0x0007,0x001d,0x000b,0x0030,0x00ef,0x001c,0x0064,
        0x001e,0x000c,0x0029,0x00f3,0x002f,0x00f0,0x01fc,0x0071,0x01f2,0x00f4,0x0021,0x00e6,
        0x00f7,0x0068,0x01f8,0x00ee,0x0022,0x0065,0x0031,0x0002,0x0026,0x00ed,0x0025,0x006a,
        0x01fb,0x0072,0x01fe,0x0069,0x002e,0x00f6,0x01ff,0x006d,0x01f6
    };
    static constexpr uint8_t kCb3Lens[81] = {
         1, 4, 8, 4, 5, 8, 9, 9,10, 4, 6, 9, 6, 6, 9, 9,
         9,10, 9,10,13, 9, 9,11,11,10,12, 4, 6,10, 6, 7,
        10,10,10,12, 5, 7,11, 6, 7,10, 9, 9,11, 9,10,13,
         8, 9,12,10,11,12, 8,10,15, 9,11,15,13,14,16, 8,
        10,14, 9,10,14,12,12,15,11,12,16,10,11,15,12,12,
        15
    };
    static constexpr uint16_t kCb3Codes[81] = {
        0x0000,0x0009,0x00ef,0x000b,0x0019,0x00f0,0x01eb,0x01e6,0x03f2,0x000a,0x0035,0x01ef,
        0x0034,0x0037,0x01e9,0x01ed,0x01e7,0x03f3,0x01ee,0x03ed,0x1ffa,0x01ec,0x01f2,0x07f9,
        0x07f8,0x03f8,0x0ff8,0x0008,0x0038,0x03f6,0x0036,0x0075,0x03f1,0x03eb,0x03ec,0x0ff4,
        0x0018,0x0076,0x07f4,0x0039,0x0074,0x03ef,0x01f3,0x01f4,0x07f6,0x01e8,0x03ea,0x1ffc,
        0x00f2,0x01f1,0x0ffb,0x03f5,0x07f3,0x0ffc,0x00ee,0x03f7,0x7ffe,0x01f0,0x07f5,0x7ffd,
        0x1ffb,0x3ffa,0xffff,0x00f1,0x03f0,0x3ffc,0x01ea,0x03ee,0x3ffb,0x0ff6,0x0ffa,0x7ffc,
        0x07f2,0x0ff5,0xfffe,0x03f4,0x07f7,0x7ffb,0x0ff7,0x0ff9,0x7ffa
    };
    static constexpr uint8_t kCb4Lens[81] = {
         4, 5, 8, 5, 4, 8, 9, 8,11, 5, 5, 8, 5, 4, 8, 8,
         7,10, 9, 8,11, 8, 8,10,11,10,11, 4, 5, 8, 4, 4,
         8, 8, 8,10, 4, 4, 8, 4, 4, 7, 8, 7, 9, 8, 8,10,
         7, 7, 9,10, 9,10, 8, 8,11, 8, 7,10,11,10,12, 8,
         7,10, 7, 7, 9,10, 9,11,11,10,12,10, 9,11,11,10,
        11
    };
    static constexpr uint16_t kCb4Codes[81] = {
        0x0007,0x0016,0x00f6,0x0018,0x0008,0x00ef,0x01ef,0x00f3,0x07f8,0x0019,0x0017,0x00ed,
        0x0015,0x0001,0x00e2,0x00f0,0x0070,0x03f0,0x01ee,0x00f1,0x07fa,0x00ee,0x00e4,0x03f2,
        0x07f6,0x03ef,0x07fd,0x0005,0x0014,0x00f2,0x0009,0x0004,0x00e5,0x00f4,0x00e8,0x03f4,
        0x0006,0x0002,0x00e7,0x0003,0x0000,0x006b,0x00e3,0x0069,0x01f3,0x00eb,0x00e6,0x03f6,
        0x006e,0x006a,0x01f4,0x03ec,0x01f0,0x03f9,0x00f5,0x00ec,0x07fb,0x00ea,0x006f,0x03f7,
        0x07f9,0x03f3,0x0fff,0x00e9,0x006d,0x03f8,0x006c,0x0068,0x01f5,0x03ee,0x01f2,0x07f4,
        0x07f7,0x03f1,0x0ffe,0x03ed,0x01f1,0x07f5,0x07fe,0x03f5,0x07fc
    };
    static constexpr uint8_t kCb5Lens[81] = {
        13,12,11,11,10,11,11,12,13,12,11,10, 9, 8, 9,10,
        11,12,12,10, 9, 8, 7, 8, 9,10,11,11, 9, 8, 5, 4,
         5, 8, 9,11,10, 8, 7, 4, 1, 4, 7, 8,11,11, 9, 8,
         5, 4, 5, 8, 9,11,11,10, 9, 8, 7, 8, 9,10,11,12,
        11,10, 9, 8, 9,10,11,12,13,12,12,11,10,10,11,12,
        13
    };
    static constexpr uint16_t kCb5Codes[81] = {
        0x1fff,0x0ff7,0x07f4,0x07e8,0x03f1,0x07ee,0x07f9,0x0ff8,0x1ffd,0x0ffd,0x07f1,0x03e8,
        0x01e8,0x00f0,0x01ec,0x03ee,0x07f2,0x0ffa,0x0ff4,0x03ef,0x01f2,0x00e8,0x0070,0x00ec,
        0x01f0,0x03ea,0x07f3,0x07eb,0x01eb,0x00ea,0x001a,0x0008,0x0019,0x00ee,0x01ef,0x07ed,
        0x03f0,0x00f2,0x0073,0x000b,0x0000,0x000a,0x0071,0x00f3,0x07e9,0x07ef,0x01ee,0x00ef,
        0x0018,0x0009,0x001b,0x00eb,0x01e9,0x07ec,0x07f6,0x03eb,0x01f3,0x00ed,0x0072,0x00e9,
        0x01f1,0x03ed,0x07f7,0x0ff6,0x07f0,0x03e9,0x01ed,0x00f1,0x01ea,0x03ec,0x07f8,0x0ff9,
        0x1ffc,0x0ffc,0x0ff5,0x07ea,0x03f3,0x03f2,0x07f5,0x0ffb,0x1ffe
    };
    static constexpr uint8_t kCb6Lens[81] = {
        11,10, 9, 9, 9, 9, 9,10,11,10, 9, 8, 7, 7, 7, 8,
         9,10, 9, 8, 6, 6, 6, 6, 6, 8, 9, 9, 7, 6, 4, 4,
         4, 6, 7, 9, 9, 7, 6, 4, 4, 4, 6, 7, 9, 9, 7, 6,
         4, 4, 4, 6, 7, 9, 9, 8, 6, 6, 6, 6, 6, 8, 9,10,
         9, 8, 7, 7, 7, 7, 8,10,11,10, 9, 9, 9, 9, 9,10,
        11
    };
    static constexpr uint16_t kCb6Codes[81] = {
        0x07fe,0x03fd,0x01f1,0x01eb,0x01f4,0x01ea,0x01f0,0x03fc,0x07fd,0x03f6,0x01e5,0x00ea,
        0x006c,0x0071,0x0068,0x00f0,0x01e6,0x03f7,0x01f3,0x00ef,0x0032,0x0027,0x0028,0x0026,
        0x0031,0x00eb,0x01f7,0x01e8,0x006f,0x002e,0x0008,0x0004,0x0006,0x0029,0x006b,0x01ee,
        0x01ef,0x0072,0x002d,0x0002,0x0000,0x0003,0x002f,0x0073,0x01fa,0x01e7,0x006e,0x002b,
        0x0007,0x0001,0x0005,0x002c,0x006d,0x01ec,0x01f9,0x00ee,0x0030,0x0024,0x002a,0x0025,
        0x0033,0x00ec,0x01f2,0x03f8,0x01e4,0x00ed,0x006a,0x0070,0x0069,0x0074,0x00f1,0x03fa,
        0x07ff,0x03f9,0x01f6,0x01ed,0x01f8,0x01e9,0x01f5,0x03fb,0x07fc
    };
    static constexpr uint8_t kCb7Lens[64] = {
         1, 3, 6, 7, 8, 9,10,11, 3, 4, 6, 7, 8, 8, 9, 9,
         6, 6, 7, 8, 8, 9, 9,10, 7, 7, 8, 8, 9, 9,10,10,
         8, 8, 9, 9,10,10,10,11, 9, 8, 9, 9,10,10,11,11,
        10, 9, 9,10,10,11,12,12,11,10,10,10,11,11,12,12
    };
    static constexpr uint16_t kCb7Codes[64] = {
        0x0000,0x0005,0x0037,0x0074,0x00f2,0x01eb,0x03ed,0x07f7,0x0004,0x000c,0x0035,0x0071,
        0x00ec,0x00ee,0x01ee,0x01f5,0x0036,0x0034,0x0072,0x00ea,0x00f1,0x01e9,0x01f3,0x03f5,
        0x0073,0x0070,0x00eb,0x00f0,0x01f1,0x01f0,0x03ec,0x03fa,0x00f3,0x00ed,0x01e8,0x01ef,
        0x03ef,0x03f1,0x03f9,0x07fb,0x01ed,0x00ef,0x01ea,0x01f2,0x03f3,0x03f8,0x07f9,0x07fc,
        0x03ee,0x01ec,0x01f4,0x03f4,0x03f7,0x07f8,0x0ffd,0x0ffe,0x07f6,0x03f0,0x03f2,0x03f6,
        0x07fa,0x07fd,0x0ffc,0x0fff
    };
    static constexpr uint8_t kCb8Lens[64] = {
         5, 4, 5, 6, 7, 8, 9,10, 4, 3, 4, 5, 6, 7, 7, 8,
         5, 4, 4, 5, 6, 7, 7, 8, 6, 5, 5, 6, 6, 7, 8, 8,
         7, 6, 6, 6, 7, 7, 8, 9, 8, 7, 6, 7, 7, 8, 8,10,
         9, 7, 7, 8, 8, 8, 9, 9,10, 8, 8, 8, 9, 9, 9,10
    };
    static constexpr uint16_t kCb8Codes[64] = {
        0x000e,0x0005,0x0010,0x0030,0x006f,0x00f1,0x01fa,0x03fe,0x0003,0x0000,0x0004,0x0012,
        0x002c,0x006a,0x0075,0x00f8,0x000f,0x0002,0x0006,0x0014,0x002e,0x0069,0x0072,0x00f5,
        0x002f,0x0011,0x0013,0x002a,0x0032,0x006c,0x00ec,0x00fa,0x0071,0x002b,0x002d,0x0031,
        0x006d,0x0070,0x00f2,0x01f9,0x00ef,0x0068,0x0033,0x006b,0x006e,0x00ee,0x00f9,0x03fc,
        0x01f8,0x0074,0x0073,0x00ed,0x00f0,0x00f6,0x01f6,0x01fd,0x03fd,0x00f3,0x00f4,0x00f7,
        0x01f7,0x01fb,0x01fc,0x03ff
    };
    static constexpr uint8_t kCb9Lens[169] = {
         1, 3, 6, 8, 9,10,10,11,11,12,12,13,13, 3, 4, 6,
         7, 8, 8, 9,10,10,10,11,12,12, 6, 6, 7, 8, 8, 9,
        10,10,10,11,12,12,12, 8, 7, 8, 9, 9,10,10,11,11,
        11,12,12,13, 9, 8, 9, 9,10,10,11,11,11,12,12,12,
        13,10, 9, 9,10,11,11,11,12,11,12,12,13,13,11, 9,
        10,11,11,11,12,12,12,12,13,13,13,11,10,10,11,11,
        12,12,13,13,13,13,13,13,11,10,10,11,11,11,12,12,
        13,13,14,13,14,11,10,11,11,12,12,12,12,13,13,14,
        14,14,12,11,11,12,12,12,13,13,13,14,14,14,15,12,
        11,12,12,12,13,13,13,13,14,14,15,15,13,12,12,12,
        13,13,13,13,14,14,14,14,15
    };
    static constexpr uint16_t kCb9Codes[169] = {
        0x0000,0x0005,0x0037,0x00e7,0x01de,0x03ce,0x03d9,0x07c8,0x07cd,0x0fc8,0x0fdd,0x1fe4,
        0x1fec,0x0004,0x000c,0x0035,0x0072,0x00ea,0x00ed,0x01e2,0x03d1,0x03d3,0x03e0,0x07d8,
        0x0fcf,0x0fd5,0x0036,0x0034,0x0071,0x00e8,0x00ec,0x01e1,0x03cf,0x03dd,0x03db,0x07d0,
        0x0fc7,0x0fd4,0x0fe4,0x00e6,0x0070,0x00e9,0x01dd,0x01e3,0x03d2,0x03dc,0x07cc,0x07ca,
        0x07de,0x0fd8,0x0fea,0x1fdb,0x01df,0x00eb,0x01dc,0x01e6,0x03d5,0x03de,0x07cb,0x07dd,
        0x07dc,0x0fcd,0x0fe2,0x0fe7,0x1fe1,0x03d0,0x01e0,0x01e4,0x03d6,0x07c5,0x07d1,0x07db,
        0x0fd2,0x07e0,0x0fd9,0x0feb,0x1fe3,0x1fe9,0x07c4,0x01e5,0x03d7,0x07c6,0x07cf,0x07da,
        0x0fcb,0x0fda,0x0fe3,0x0fe9,0x1fe6,0x1ff3,0x1ff7,0x07d3,0x03d8,0x03e1,0x07d4,0x07d9,
        0x0fd3,0x0fde,0x1fdd,0x1fd9,0x1fe2,0x1fea,0x1ff1,0x1ff6,0x07d2,0x03d4,0x03da,0x07c7,
        0x07d7,0x07e2,0x0fce,0x0fdb,0x1fd8,0x1fee,0x3ff0,0x1ff4,0x3ff2,0x07e1,0x03df,0x07c9,
        0x07d6,0x0fca,0x0fd0,0x0fe5,0x0fe6,0x1feb,0x1fef,0x3ff3,0x3ff4,0x3ff5,0x0fe0,0x07ce,
        0x07d5,0x0fc6,0x0fd1,0x0fe1,0x1fe0,0x1fe8,0x1ff0,0x3ff1,0x3ff8,0x3ff6,0x7ffc,0x0fe8,
        0x07df,0x0fc9,0x0fd7,0x0fdc,0x1fdc,0x1fdf,0x1fed,0x1ff5,0x3ff9,0x3ffb,0x7ffd,0x7ffe,
        0x1fe7,0x0fcc,0x0fd6,0x0fdf,0x1fde,0x1fda,0x1fe5,0x1ff2,0x3ffa,0x3ff7,0x3ffc,0x3ffd,
        0x7fff
    };
    static constexpr uint8_t kCb10Lens[169] = {
         6, 5, 6, 6, 7, 8, 9,10,10,10,11,11,12, 5, 4, 4,
         5, 6, 7, 7, 8, 8, 9,10,10,11, 6, 4, 5, 5, 6, 6,
         7, 8, 8, 9, 9,10,10, 6, 5, 5, 5, 6, 7, 7, 8, 8,
         9, 9,10,10, 7, 6, 6, 6, 6, 7, 7, 8, 8, 9, 9,10,
        10, 8, 7, 6, 7, 7, 7, 8, 8, 8, 9,10,10,11, 9, 7,
         7, 7, 7, 8, 8, 9, 9, 9,10,10,11, 9, 8, 8, 8, 8,
         8, 9, 9, 9,10,10,11,11, 9, 8, 8, 8, 8, 8, 9, 9,
        10,10,10,11,11,10, 9, 9, 9, 9, 9, 9,10,10,10,11,
        11,12,10, 9, 9, 9, 9,10,10,10,10,11,11,11,12,11,
        10, 9,10,10,10,10,10,11,11,11,11,12,11,10,10,10,
        10,10,10,11,11,12,12,12,12
    };
    static constexpr uint16_t kCb10Codes[169] = {
        0x0022,0x0008,0x001d,0x0026,0x005f,0x00d3,0x01cf,0x03d0,0x03d7,0x03ed,0x07f0,0x07f6,
        0x0ffd,0x0007,0x0000,0x0001,0x0009,0x0020,0x0054,0x0060,0x00d5,0x00dc,0x01d4,0x03cd,
        0x03de,0x07e7,0x001c,0x0002,0x0006,0x000c,0x001e,0x0028,0x005b,0x00cd,0x00d9,0x01ce,
        0x01dc,0x03d9,0x03f1,0x0025,0x000b,0x000a,0x000d,0x0024,0x0057,0x0061,0x00cc,0x00dd,
        0x01cc,0x01de,0x03d3,0x03e7,0x005d,0x0021,0x001f,0x0023,0x0027,0x0059,0x0064,0x00d8,
        0x00df,0x01d2,0x01e2,0x03dd,0x03ee,0x00d1,0x0055,0x0029,0x0056,0x0058,0x0062,0x00ce,
        0x00e0,0x00e2,0x01da,0x03d4,0x03e3,0x07eb,0x01c9,0x005e,0x005a,0x005c,0x0063,0x00ca,
        0x00da,0x01c7,0x01ca,0x01e0,0x03db,0x03e8,0x07ec,0x01e3,0x00d2,0x00cb,0x00d0,0x00d7,
        0x00db,0x01c6,0x01d5,0x01d8,0x03ca,0x03da,0x07ea,0x07f1,0x01e1,0x00d4,0x00cf,0x00d6,
        0x00de,0x00e1,0x01d0,0x01d6,0x03d1,0x03d5,0x03f2,0x07ee,0x07fb,0x03e9,0x01cd,0x01c8,
        0x01cb,0x01d1,0x01d7,0x01df,0x03cf,0x03e0,0x03ef,0x07e6,0x07f8,0x0ffa,0x03eb,0x01dd,
        0x01d3,0x01d9,0x01db,0x03d2,0x03cc,0x03dc,0x03ea,0x07ed,0x07f3,0x07f9,0x0ff9,0x07f2,
        0x03ce,0x01e4,0x03cb,0x03d8,0x03d6,0x03e2,0x03e5,0x07e8,0x07f4,0x07f5,0x07f7,0x0ffb,
        0x07fa,0x03ec,0x03df,0x03e1,0x03e4,0x03e6,0x03f0,0x07e9,0x07ef,0x0ff8,0x0ffe,0x0ffc,
        0x0fff
    };
    static constexpr uint8_t kCb11Lens[289] = {
         4, 5, 6, 7, 8, 8, 9,10,10,10,11,11,12,11,12,12,
        10, 5, 4, 5, 6, 7, 7, 8, 8, 9, 9, 9,10,10,10,10,
        11, 8, 6, 5, 5, 6, 7, 7, 8, 8, 8, 9, 9, 9,10,10,
        10,10, 8, 7, 6, 6, 6, 7, 7, 8, 8, 8, 9, 9, 9,10,
        10,10,10, 8, 8, 7, 7, 7, 7, 8, 8, 8, 8, 9, 9, 9,
        10,10,10,10, 8, 8, 7, 7, 7, 7, 8, 8, 8, 9, 9, 9,
         9,10,10,10,10, 8, 9, 8, 8, 8, 8, 8, 8, 8, 9, 9,
         9,10,10,10,10,10, 8, 9, 8, 8, 8, 8, 8, 8, 9, 9,
         9,10,10,10,10,10,10, 8,10, 9, 8, 8, 9, 9, 9, 9,
         9,10,10,10,10,10,10,11, 8,10, 9, 9, 9, 9, 9, 9,
         9,10,10,10,10,10,10,11,11, 8,11, 9, 9, 9, 9, 9,
         9,10,10,10,10,10,11,10,11,11, 8,11,10, 9, 9,10,
         9,10,10,10,10,10,11,11,11,11,11, 8,11,10,10,10,
        10,10,10,10,10,10,10,11,11,11,11,11, 9,11,10, 9,
         9,10,10,10,10,10,10,11,11,11,11,11,11, 9,11,10,
        10,10,10,10,10,10,10,10,11,11,11,11,11,11, 9,12,
        10,10,10,10,10,10,10,11,11,11,11,11,11,12,12, 9,
         9, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 8, 9,
         5
    };
    static constexpr uint16_t kCb11Codes[289] = {
        0x0000,0x0006,0x0019,0x003d,0x009c,0x00c6,0x01a7,0x0390,0x03c2,0x03df,0x07e6,0x07f3,
        0x0ffb,0x07ec,0x0ffa,0x0ffe,0x038e,0x0005,0x0001,0x0008,0x0014,0x0037,0x0042,0x0092,
        0x00af,0x0191,0x01a5,0x01b5,0x039e,0x03c0,0x03a2,0x03cd,0x07d6,0x00ae,0x0017,0x0007,
        0x0009,0x0018,0x0039,0x0040,0x008e,0x00a3,0x00b8,0x0199,0x01ac,0x01c1,0x03b1,0x0396,
        0x03be,0x03ca,0x009d,0x003c,0x0015,0x0016,0x001a,0x003b,0x0044,0x0091,0x00a5,0x00be,
        0x0196,0x01ae,0x01b9,0x03a1,0x0391,0x03a5,0x03d5,0x0094,0x009a,0x0036,0x0038,0x003a,
        0x0041,0x008c,0x009b,0x00b0,0x00c3,0x019e,0x01ab,0x01bc,0x039f,0x038f,0x03a9,0x03cf,
        0x0093,0x00bf,0x003e,0x003f,0x0043,0x0045,0x009e,0x00a7,0x00b9,0x0194,0x01a2,0x01ba,
        0x01c3,0x03a6,0x03a7,0x03bb,0x03d4,0x009f,0x01a0,0x008f,0x008d,0x0090,0x0098,0x00a6,
        0x00b6,0x00c4,0x019f,0x01af,0x01bf,0x0399,0x03bf,0x03b4,0x03c9,0x03e7,0x00a8,0x01b6,
        0x00ab,0x00a4,0x00aa,0x00b2,0x00c2,0x00c5,0x0198,0x01a4,0x01b8,0x038c,0x03a4,0x03c4,
        0x03c6,0x03dd,0x03e8,0x00ad,0x03af,0x0192,0x00bd,0x00bc,0x018e,0x0197,0x019a,0x01a3,
        0x01b1,0x038d,0x0398,0x03b7,0x03d3,0x03d1,0x03db,0x07dd,0x00b4,0x03de,0x01a9,0x019b,
        0x019c,0x01a1,0x01aa,0x01ad,0x01b3,0x038b,0x03b2,0x03b8,0x03ce,0x03e1,0x03e0,0x07d2,
        0x07e5,0x00b7,0x07e3,0x01bb,0x01a8,0x01a6,0x01b0,0x01b2,0x01b7,0x039b,0x039a,0x03ba,
        0x03b5,0x03d6,0x07d7,0x03e4,0x07d8,0x07ea,0x00ba,0x07e8,0x03a0,0x01bd,0x01b4,0x038a,
        0x01c4,0x0392,0x03aa,0x03b0,0x03bc,0x03d7,0x07d4,0x07dc,0x07db,0x07d5,0x07f0,0x00c1,
        0x07fb,0x03c8,0x03a3,0x0395,0x039d,0x03ac,0x03ae,0x03c5,0x03d8,0x03e2,0x03e6,0x07e4,
        0x07e7,0x07e0,0x07e9,0x07f7,0x0190,0x07f2,0x0393,0x01be,0x01c0,0x0394,0x0397,0x03ad,
        0x03c3,0x03c1,0x03d2,0x07da,0x07d9,0x07df,0x07eb,0x07f4,0x07fa,0x0195,0x07f8,0x03bd,
        0x039c,0x03ab,0x03a8,0x03b3,0x03b9,0x03d0,0x03e3,0x03e5,0x07e2,0x07de,0x07ed,0x07f1,
        0x07f9,0x07fc,0x0193,0x0ffd,0x03dc,0x03b6,0x03c7,0x03cc,0x03cb,0x03d9,0x03da,0x07d3,
        0x07e1,0x07ee,0x07ef,0x07f5,0x07f6,0x0ffc,0x0fff,0x019d,0x01c2,0x00b5,0x00a1,0x0096,
        0x0097,0x0095,0x0099,0x00a0,0x00a2,0x00ac,0x00a9,0x00b1,0x00b3,0x00bb,0x00c0,0x018f,
        0x0004
    };
    switch (cb) {
    case 1:  return {kCb1Codes,  kCb1Lens};
    case 2:  return {kCb2Codes,  kCb2Lens};
    case 3:  return {kCb3Codes,  kCb3Lens};
    case 4:  return {kCb4Codes,  kCb4Lens};
    case 5:  return {kCb5Codes,  kCb5Lens};
    case 6:  return {kCb6Codes,  kCb6Lens};
    case 7:  return {kCb7Codes,  kCb7Lens};
    case 8:  return {kCb8Codes,  kCb8Lens};
    case 9:  return {kCb9Codes,  kCb9Lens};
    case 10: return {kCb10Codes, kCb10Lens};
    case 11: return {kCb11Codes, kCb11Lens};
    default: return {nullptr, nullptr};
    }
}

inline const std::array<float, 2048>& sine_window_2048() {
    static std::array<float, 2048> w{};
    static bool init = false;
    if (!init) {
        for (size_t i = 0; i < 2048; ++i) {
            w[i] = std::sin(kPi * (static_cast<float>(i) + 0.5f) / 2048.0f);
        }
        init = true;
    }
    return w;
}

} // namespace aac_enc

// ============================================================================
// RFC 6716 §4.1 Opus 32-bit RangeEncoder & CELT Helpers
// ============================================================================
namespace opus_enc {

constexpr float kPreemphCoeff = 0.8500061035f; // RFC 6716 §4.3.6
constexpr int   kBitRes       = 3;             // 1/8-bit allocation resolution
constexpr int   kAllocSteps   = 6;             // 64 interpolation steps
constexpr int   kFineOffset   = 21;            // RFC 6716 §4.3.3 fine energy bias (Q3)
constexpr int   kMaxFineBits  = 8;             // RFC 6716 §4.3.2.2
constexpr float kCeltSigScale = 32768.0f;      // RFC 6716 CELT signal scale

// RFC 6716 §4.3.2: 21 Bark energy band boundaries in 2.5ms units
constexpr uint16_t kEband5ms[22] = {
    0, 1, 2, 3, 4, 5, 6, 7, 8, 10, 12, 14, 16, 20, 24, 28, 34, 40, 48, 60, 78, 100
};

// RFC 6716 §4.3.2.1 / Table 50: Mean log2 energy per band
constexpr float kEMeans[21] = {
    6.4375f, 6.2500f, 5.7500f, 5.3125f, 5.0625f, 4.8125f, 4.5000f,
    4.3750f, 4.8750f, 4.6875f, 4.5625f, 4.4375f, 4.8750f, 4.6250f,
    4.3125f, 4.5000f, 4.3750f, 4.6250f, 4.7500f, 4.4375f, 3.7500f
};

// RFC 6716 §4.3.2.1 / Table 49 for LM=3 (20 ms)
constexpr float kAlphaLm3   = 16384.0f / 32768.0f;
constexpr float kBetaLm3    =  6554.0f / 32768.0f;
constexpr float kBetaIntra  =  4915.0f / 32768.0f;

// RFC 6716 §4.3.2.1 / Table 51 for LM=3 (20 ms): [intra][2*band + {p0, decay}]
constexpr uint8_t kProbModelLm3[2][42] = {
    {42, 121, 96,  66,108,  43,111,  40,117,  44,123,  32,120,  36,
    119,  33,127,  33,134,  34,139,  21,147,  27,152,  20,158,  25,
    154,  26,166,  21,173,  16,184,  13,184,  10,150,  13,139,  15},
    {24, 179, 48, 138, 54, 135, 54, 132, 53, 134, 56, 133, 55, 132,
     55, 132, 61, 114, 70,  96, 74,  88, 75,  88, 87,  74, 89,  66,
     91,  67,100,  59,108,  50,120,  40,122,  37, 97,  43, 78,  50}
};

// RFC 6716 §4.3.3 / Table 57: CELT Static Allocation Table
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

// RFC 6716 §4.3.3: Per-band allocation caps for LM=3 [stereo][band]
constexpr uint8_t kCacheCapsLm3[2][21] = {
    {107,107,107,107,107,107,107,107,213,213,213,213,213,213,213,198,198,183,128, 40, 21},
    {107,107,107,107,107,107,107,107,235,235,235,235,235,235,235,213,213,198,138, 45, 24},
};

constexpr int16_t kLogN400[21] = {
    0, 0, 0, 0, 0, 0, 0, 0, 8, 8, 8, 8, 16, 16, 16, 21, 21, 24, 29, 34, 36
};

constexpr uint8_t kLog2FracTable[24] = {
    0, 8, 13, 16, 19, 21, 23, 24, 26, 27, 28, 29, 30, 31, 32, 32, 33, 34, 34, 35, 36, 36, 37, 37
};

constexpr uint8_t kSmallEnergyIcdf[3] = {2, 1, 0};
constexpr uint8_t kSpreadIcdf[4]      = {25, 23, 2, 0};
constexpr uint8_t kTrimIcdf[11]       = {126, 124, 119, 109, 87, 41, 19, 9, 4, 2, 0};

inline unsigned ilog32(uint32_t v) {
    unsigned l = 0;
    while (v > 0u) { v >>= 1u; ++l; }
    return l;
}

// RFC 6716 §4.1 Exact 32-bit RangeEncoder (front range stream + back raw bits in fixed buffer)
class RangeEncoder {
public:
    explicit RangeEncoder(uint8_t* buf, size_t storage)
        : buf_(buf), storage_(storage) {
        if (buf_ && storage_ > 0) std::memset(buf_, 0, storage_);
    }

    void encode(uint32_t fl, uint32_t fh, uint32_t ft) {
        if (ft <= 1u) return;
        uint32_t r = rng_ / ft;
        if (fl > 0u) {
            low_ += rng_ - r * (ft - fl);
            rng_ = r * (fh - fl);
        } else {
            rng_ -= r * (ft - fh);
        }
        normalize();
    }

    void encode_bin(uint32_t fl, uint32_t fh, unsigned bits) {
        uint32_t r = rng_ >> bits;
        if (fl > 0u) {
            low_ += rng_ - r * ((1u << bits) - fl);
            rng_ = r * (fh - fl);
        } else {
            rng_ -= r * ((1u << bits) - fh);
        }
        normalize();
    }

    void enc_bit_logp(int val, unsigned logp) {
        uint32_t s = rng_ >> logp;
        if (val) {
            low_ += rng_ - s;
            rng_ = s;
        } else {
            rng_ -= s;
        }
        normalize();
    }

    void enc_icdf(int sym, const uint8_t* icdf, unsigned ftb) {
        uint32_t r = rng_ >> ftb;
        if (sym > 0) {
            low_ += rng_ - r * icdf[sym - 1];
            rng_ = r * (icdf[sym - 1] - icdf[sym]);
        } else {
            rng_ -= r * icdf[0];
        }
        normalize();
    }

    void enc_uint(uint32_t fl, uint32_t ft) {
        if (ft <= 1u) return;
        if (fl >= ft) fl = ft - 1u;
        uint32_t ftm = ft - 1u;
        unsigned bits = ilog32(ftm);
        if (bits <= 8u) {
            encode(fl, fl + 1u, ft);
            return;
        }
        unsigned shift = bits - 8u;
        uint32_t top = (ftm >> shift) + 1u;
        uint32_t hi = fl >> shift;
        uint32_t lo = fl & ((1u << shift) - 1u);
        encode(hi, hi + 1u, top);
        enc_bits(lo, shift);
    }

    // Write raw bits at the END of the Opus frame (RFC 6716 §4.1.3.1)
    void enc_bits(uint32_t fl, unsigned bits) {
        if (bits == 0u) return;
        if (bits > 25u) {
            enc_bits(fl & 0xFFFFu, 16u);
            enc_bits(fl >> 16u, bits - 16u);
            return;
        }
        end_window_ |= (static_cast<uint64_t>(fl) & ((uint64_t{1} << bits) - 1u)) << end_bits_;
        end_bits_ += bits;
        total_bits_ += bits;
        while (end_bits_ >= 8u) {
            if (offs_ + end_offs_ < storage_) {
                buf_[storage_ - 1u - end_offs_] = static_cast<uint8_t>(end_window_ & 0xFFu);
            }
            ++end_offs_;
            end_window_ >>= 8u;
            end_bits_ -= 8u;
        }
    }

    // Exact RFC 6716 §4.1.3.4 Laplace encoder (bit-exact inverse of RangeDecoder::dec_laplace)
    int enc_laplace(int val, uint32_t fs, int decay) {
        uint32_t fl = 0u;
        if (val != 0) {
            int s = (val < 0) ? -1 : 0;
            int mag = (val + s) ^ s;
            fl = fs;
            uint32_t ft = (fs < 32736u) ? (32768u - 32u - fs) : 0u;
            uint32_t d = static_cast<uint32_t>(std::clamp(decay, 0, 16384));
            fs = ((ft * (16384u - d)) >> 15u) + 1u;
            int i = 1;
            for (; i < mag && fs > 1u; ++i) {
                fs *= 2u;
                fl += fs;
                fs = (((fs - 2u) * d) >> 15u) + 1u;
            }
            if (fs <= 1u) {
                int max_rem = static_cast<int>((32768u - fl) >> 1u);
                int di = std::min(mag - i, std::max(0, max_rem - 1));
                mag = i + di;
                fl += 2u * static_cast<uint32_t>(di);
            }
            if (s == 0) fl += fs;
            val = (mag ^ s) - s;
        }
        encode_bin(fl, std::min<uint32_t>(fl + fs, 32768u), 15u);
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

    int total_bits_cap() const { return static_cast<int>(storage_ * 8u); }
    int bits_remaining() const { return static_cast<int>(storage_ * 8u) - tell(); }
    int frac_bits_remaining() const { return static_cast<int>(storage_ * 8u * 8u) - tell_frac(); }

    // RFC 6716 §4.1.5 Finalize range coder and merge trailing raw bits
    void done() {
        int l = 32 - static_cast<int>(ilog32(rng_));
        uint32_t msk = (l < 31) ? (0x7FFFFFFFu >> static_cast<unsigned>(l)) : 0u;
        uint32_t end = (low_ + msk) & ~msk;
        if ((end | msk) >= low_ + rng_) {
            ++l;
            msk >>= 1u;
            end = (low_ + msk) & ~msk;
        }
        while (l > 0) {
            carry_out(static_cast<int>(end >> 23u));
            end = (end << 8u) & 0x7FFFFFFFu;
            l -= 8;
        }
        if (rem_ >= 0 || ext_ > 0u) carry_out(0);
        if (end_bits_ > 0u && offs_ + end_offs_ < storage_) {
            buf_[storage_ - 1u - end_offs_] |= static_cast<uint8_t>(end_window_ & 0xFFu);
        }
    }

private:
    void write_byte(uint8_t b) {
        if (offs_ + end_offs_ < storage_) buf_[offs_] = b;
        ++offs_;
    }

    void carry_out(int c) {
        if (c != 0xFF) {
            int carry = c >> 8;
            if (rem_ >= 0) write_byte(static_cast<uint8_t>((rem_ + carry) & 0xFF));
            if (ext_ > 0u) {
                uint8_t sym = carry ? 0x00u : 0xFFu;
                while (ext_-- > 0u) write_byte(sym);
            }
            rem_ = c & 0xFF;
        } else {
            ++ext_;
        }
    }

    void normalize() {
        while (rng_ <= 0x00800000u) {
            carry_out(static_cast<int>(low_ >> 23u));
            low_ = (low_ << 8u) & 0x7FFFFFFFu;
            rng_ <<= 8u;
            total_bits_ += 8u;
        }
    }

    uint8_t* buf_ = nullptr;
    size_t storage_ = 0;
    size_t offs_ = 0;
    size_t end_offs_ = 0;
    uint32_t low_ = 0;
    uint32_t rng_ = 0x80000000u;
    int rem_ = -1;
    uint32_t ext_ = 0;
    uint64_t end_window_ = 0;
    unsigned end_bits_ = 0;
    size_t total_bits_ = 33; // Matches RangeDecoder after initial 3-byte normalize (tell() == 1)
};

// RFC 6716 §4.3.4.2: Exact PVQ cardinality V(N, K) (capped at 2^33 to detect overflow)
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

inline int pvq_bits_to_pulses(int n, int bits_q3) {
    if (n <= 1 || bits_q3 <= 0) return 0;
    int lo = 0, hi = 128;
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

// Quantize a vector x[0..n-1] to K L1 pulses and encode its exact CWRS PVQ index
inline void encode_pvq(RangeEncoder& re, const float* x, int n, int k) {
    if (n <= 0 || k <= 0) return;
    if (k > 128) k = 128;
    uint64_t total64 = pvq_comb_v(n, k);
    if (total64 <= 1u || total64 > 0xFFFFFFFFULL) return;
    uint32_t total = static_cast<uint32_t>(total64);

    // Precompute V(i, j) table for i = 0..n-1, j = 0..k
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

    // Greedy PVQ L1 pulse search maximizing correlation with x
    std::vector<int> pulses(static_cast<size_t>(n), 0);
    float sum_abs = 0.0f;
    for (int i = 0; i < n; ++i) sum_abs += std::fabs(x[i]);

    if (sum_abs > 1e-12f) {
        float scale = static_cast<float>(k) / sum_abs;
        int used = 0;
        for (int i = 0; i < n; ++i) {
            int p = static_cast<int>(std::floor(std::fabs(x[i]) * scale));
            if (used + p > k) p = k - used;
            pulses[static_cast<size_t>(i)] = (x[i] < 0.0f) ? -p : p;
            used += p;
        }
        int rem_k = k - used;
        float xy = 0.0f, yy = 0.0f;
        for (int i = 0; i < n; ++i) {
            xy += x[i] * static_cast<float>(pulses[static_cast<size_t>(i)]);
            yy += static_cast<float>(pulses[static_cast<size_t>(i)] * pulses[static_cast<size_t>(i)]);
        }
        while (rem_k > 0) {
            int best_i = 0;
            float best_score = -1.0f;
            for (int i = 0; i < n; ++i) {
                float nxy = xy + std::fabs(x[i]);
                float nyy = yy + 2.0f * std::fabs(static_cast<float>(pulses[static_cast<size_t>(i)])) + 1.0f;
                float sc = (nxy * nxy) / nyy;
                if (sc > best_score) { best_score = sc; best_i = i; }
            }
            int sgn = (x[best_i] < 0.0f) ? -1 : 1;
            pulses[static_cast<size_t>(best_i)] += sgn;
            xy += std::fabs(x[best_i]);
            yy += 2.0f * std::fabs(static_cast<float>(pulses[static_cast<size_t>(best_i)] - sgn)) + 1.0f;
            --rem_k;
        }
    } else {
        pulses[0] = k;
    }

    uint32_t cw = 0;
    int left_k = k;
    for (int i = 0; i < n && left_k > 0; ++i) {
        int rem_n = n - 1 - i;
        int p = pulses[static_cast<size_t>(i)];
        if (p == 0) continue;
        uint32_t zero_cnt = (rem_n > 0) ? tbl[static_cast<size_t>(rem_n) * stride_k + static_cast<size_t>(left_k)] : 0u;
        cw += zero_cnt;
        int mag = std::abs(p);
        for (int m = 1; m < mag; ++m) {
            uint32_t sub = (rem_n > 0) ? tbl[static_cast<size_t>(rem_n) * stride_k + static_cast<size_t>(left_k - m)] : 1u;
            cw += 2u * sub;
        }
        if (p < 0) {
            cw += (rem_n > 0) ? tbl[static_cast<size_t>(rem_n) * stride_k + static_cast<size_t>(left_k - mag)] : 1u;
        }
        left_k -= mag;
    }
    if (cw >= total) cw = total - 1u;
    re.enc_uint(cw, total);
}

// Recursive band partition encoder (exact mirror of RFC 6716 §4.3.4 decode_band_partition)
inline void encode_band_partition(RangeEncoder& re, const float* X, int N, int b_q3, int lm) {
    if (N <= 0 || b_q3 <= 0 || re.bits_remaining() <= 0) return;

    const bool can_split = (N >= 4) && ((N & 1) == 0) && (lm >= 0);
    const int max_pvq_bits = (31 << kBitRes);
    if (can_split && b_q3 > max_pvq_bits && re.bits_remaining() >= 4) {
        const int N2 = N >> 1;
        const int qn = std::clamp(1 << std::min(8, std::max(1, (b_q3 / (2 * N)) >> kBitRes)), 1, 256);
        float e_l = 0.0f, e_r = 0.0f;
        for (int i = 0; i < N2; ++i) {
            e_l += X[i] * X[i];
            e_r += X[N2 + i] * X[N2 + i];
        }
        float angle = std::atan2(std::sqrt(e_r), std::sqrt(e_l));
        int itheta = std::clamp(static_cast<int>(std::round(angle * static_cast<float>(qn) / (0.5f * kPi))), 0, qn);
        if (qn > 1 && re.bits_remaining() >= 2) {
            re.enc_uint(static_cast<uint32_t>(itheta), static_cast<uint32_t>(qn + 1));
        }
        int b_rem = std::max(0, b_q3 - log2_q3_u32(static_cast<uint32_t>(qn + 1)));
        int b_left = b_rem >> 1;
        int b_right = b_rem - b_left;
        if (itheta == 0) { b_left = b_rem; b_right = 0; }
        else if (itheta == qn) { b_left = 0; b_right = b_rem; }

        encode_band_partition(re, X, N2, b_left, lm - 1);
        encode_band_partition(re, X + N2, N2, b_right, lm - 1);
        return;
    }

    int k = pvq_bits_to_pulses(N, std::min(b_q3, re.frac_bits_remaining()));
    if (k > 0) {
        encode_pvq(re, X, N, k);
    }
}

// RFC 6716 §4.3.5 CELT Vorbis overlap window (120-sample overlap = 2.5ms at 48kHz)
inline const std::array<float, 240>& celt_overlap_window() {
    static std::array<float, 240> w{};
    static bool init = false;
    if (!init) {
        for (size_t i = 0; i < 120; ++i) {
            float s = std::sin(0.5f * kPi * (static_cast<float>(i) + 0.5f) / 120.0f);
            w[i] = std::sin(0.5f * kPi * s * s);
            w[120 + i] = std::sqrt(std::max(0.0f, 1.0f - w[i] * w[i]));
        }
        init = true;
    }
    return w;
}

// Forward MDCT for CELT N=960 (2*N windowed time samples -> N spectral bins)
// Exact inverse of celt_imdct(..., scale = 1.0f):
// X[k] = (2 / 960) * sum_{n=0}^{1919} y[n] * cos(pi/960 * (n + 0.5 + 480) * (k + 0.5))
inline void celt_mdct_960(const float* y, float* out) {
    constexpr size_t N = 960;
    constexpr size_t N2 = 1920;
    constexpr size_t half = 480;
    float z[N]{};
    for (size_t n = 0; n < N2; ++n) {
        size_t u = n + half;
        if (u < N)        z[u] += y[n];
        else if (u < N2)  z[N2 - 1u - u] -= y[n];
        else              z[u - N2] -= y[n];
    }

    constexpr size_t M1 = 15;
    constexpr size_t M2 = 32;
    ComplexF p[half];
    const float inv_n = kPi / static_cast<float>(N);
    for (size_t n = 0; n < half; ++n) {
        float ang = -inv_n * static_cast<float>(n);
        float c = std::cos(ang), s = std::sin(ang);
        float zr = z[2u * n], zi = z[N - 1u - 2u * n];
        p[n] = {zr * c - zi * s, zr * s + zi * c};
    }

    ComplexF stage1[half];
    for (size_t n1 = 0; n1 < M1; ++n1) {
        ComplexF buf[M2];
        for (size_t n2 = 0; n2 < M2; ++n2) buf[n2] = p[n2 * M1 + n1];
        fft_radix2_enc(buf, M2);
        for (size_t k2 = 0; k2 < M2; ++k2) {
            float tw = -2.0f * kPi * static_cast<float>(n1 * k2) / static_cast<float>(half);
            float c = std::cos(tw), s = std::sin(tw);
            stage1[k2 * M1 + n1] = {buf[k2].r * c - buf[k2].i * s,
                                    buf[k2].r * s + buf[k2].i * c};
        }
    }

    static ComplexF dft15[M1][M1];
    static bool dft15_init = false;
    if (!dft15_init) {
        for (size_t k1 = 0; k1 < M1; ++k1) {
            for (size_t n1 = 0; n1 < M1; ++n1) {
                float a = -2.0f * kPi * static_cast<float>(k1 * n1) / static_cast<float>(M1);
                dft15[k1][n1] = {std::cos(a), std::sin(a)};
            }
        }
        dft15_init = true;
    }

    constexpr float kScale = 2.0f / static_cast<float>(N);
    for (size_t k2 = 0; k2 < M2; ++k2) {
        const ComplexF* row = stage1 + k2 * M1;
        for (size_t k1 = 0; k1 < M1; ++k1) {
            float sr = 0.0f, si = 0.0f;
            for (size_t n1 = 0; n1 < M1; ++n1) {
                sr += row[n1].r * dft15[k1][n1].r - row[n1].i * dft15[k1][n1].i;
                si += row[n1].r * dft15[k1][n1].i + row[n1].i * dft15[k1][n1].r;
            }
            size_t r = k1 * M2 + k2;
            float ang = -inv_n * (static_cast<float>(r) + 0.25f);
            float c = std::cos(ang), s = std::sin(ang);
            float qr = sr * c - si * s;
            float qi = sr * s + si * c;
            out[2u * r] = qr * kScale;
            out[N - 1u - 2u * r] = -qi * kScale;
        }
    }
}

} // namespace opus_enc

} // namespace enc_detail

// ============================================================================
// 1. Real-Time ITU-T H.264 Baseline Profile Video Encoder
// ============================================================================
class H264VideoEncoder {
public:
    bool open(const VideoEncoderConfig& cfg) {
        if (cfg.width == 0 || cfg.height == 0 || cfg.width > 4096 || cfg.height > 4096) return false;
        cfg_ = cfg;
        cfg_.width = (cfg_.width + 1u) & ~1u;   // 4:2:0 requires even dimensions
        cfg_.height = (cfg_.height + 1u) & ~1u;
        if (cfg_.fps == 0) cfg_.fps = 30;
        if (cfg_.keyframe_interval == 0) cfg_.keyframe_interval = 60;
        if (cfg_.qp > 51) cfg_.qp = 51;

        mb_w_ = (cfg_.width + 15u) >> 4;
        mb_h_ = (cfg_.height + 15u) >> 4;
        y_stride_ = mb_w_ * 16u;
        c_stride_ = mb_w_ * 8u;
        const size_t y_sz = static_cast<size_t>(y_stride_) * (mb_h_ * 16u);
        const size_t c_sz = static_cast<size_t>(c_stride_) * (mb_h_ * 8u);

        src_y_.assign(y_sz, 16);
        src_u_.assign(c_sz, 128);
        src_v_.assign(c_sz, 128);
        rec_y_.assign(y_sz, 16);
        rec_u_.assign(c_sz, 128);
        rec_v_.assign(c_sz, 128);
        ref_y_.assign(y_sz, 16);
        ref_u_.assign(c_sz, 128);
        ref_v_.assign(c_sz, 128);

        frame_count_ = 0;
        frame_num_ = 0;
        idr_pic_id_ = 0;
        has_ref_ = false;

        build_sps_pps_avcc();
        opened_ = true;
        return true;
    }

    void reset() {
        frame_count_ = 0;
        frame_num_ = 0;
        idr_pic_id_ = 0;
        has_ref_ = false;
    }

    const VideoEncoderConfig& config() const { return cfg_; }
    const std::vector<uint8_t>& extradata() const { return avcc_; } // ISO/IEC 14496-15 avcC
    const std::vector<uint8_t>& sps_nal() const { return sps_nal_; }
    const std::vector<uint8_t>& pps_nal() const { return pps_nal_; }

    // Encode RGBA8 frame (byte-order R, G, B, A)
    bool encode_rgba(const uint8_t* rgba, uint32_t stride_bytes, int64_t pts_us,
                     Packet& out, bool force_keyframe = false,
                     H264Format fmt = H264Format::AnnexB) {
        if (!opened_ || !rgba) return false;
        if (stride_bytes == 0) stride_bytes = cfg_.width * 4u;
        rgba_to_yuv420p(rgba, stride_bytes);
        return encode_internal(pts_us, out, force_keyframe, fmt);
    }

    // Encode planar YUV420p frame
    bool encode_yuv420p(const uint8_t* y, uint32_t ys,
                        const uint8_t* u, uint32_t us,
                        const uint8_t* v, uint32_t vs,
                        int64_t pts_us, Packet& out,
                        bool force_keyframe = false,
                        H264Format fmt = H264Format::AnnexB) {
        if (!opened_ || !y || !u || !v) return false;
        const uint32_t pad_w = mb_w_ * 16u, pad_h = mb_h_ * 16u;
        for (uint32_t r = 0; r < pad_h; ++r) {
            const uint32_t sr = std::min(r, cfg_.height - 1u);
            const uint8_t* src = y + static_cast<size_t>(sr) * ys;
            uint8_t* dst = src_y_.data() + static_cast<size_t>(r) * y_stride_;
            std::memcpy(dst, src, cfg_.width);
            if (pad_w > cfg_.width) std::memset(dst + cfg_.width, src[cfg_.width - 1u], pad_w - cfg_.width);
        }
        const uint32_t cw = cfg_.width >> 1, ch = cfg_.height >> 1;
        const uint32_t pcw = mb_w_ * 8u, pch = mb_h_ * 8u;
        auto copy_c = [&](const uint8_t* src_p, uint32_t ss, std::vector<uint8_t>& dst_v) {
            for (uint32_t r = 0; r < pch; ++r) {
                const uint32_t sr = std::min(r, ch - 1u);
                const uint8_t* src = src_p + static_cast<size_t>(sr) * ss;
                uint8_t* dst = dst_v.data() + static_cast<size_t>(r) * c_stride_;
                std::memcpy(dst, src, cw);
                if (pcw > cw) std::memset(dst + cw, src[cw - 1u], pcw - cw);
            }
        };
        copy_c(u, us, src_u_);
        copy_c(v, vs, src_v_);
        return encode_internal(pts_us, out, force_keyframe, fmt);
    }

private:
    void build_sps_pps_avcc() {
        // Compute Baseline level_idc from macroblock count
        const uint32_t mbs = mb_w_ * mb_h_;
        uint8_t level_idc = 30;
        if (mbs > 8192) level_idc = 51;
        else if (mbs > 3600) level_idc = 40;
        else if (mbs > 1620) level_idc = 31;

        // 1. SPS RBSP (ITU-T H.264 §7.3.2.1.1)
        enc_detail::BitWriter sps_bw;
        sps_bw.write_bits(66u, 8u);        // profile_idc = 66 (Baseline)
        sps_bw.write_bits(0xC0u, 8u);      // constraint_set0=1, constraint_set1=1 (Constrained Baseline)
        sps_bw.write_bits(level_idc, 8u);  // level_idc
        sps_bw.write_ue(0u);               // seq_parameter_set_id
        sps_bw.write_ue(0u);               // log2_max_frame_num_minus4 -> 4-bit frame_num
        sps_bw.write_ue(0u);               // pic_order_cnt_type = 0
        sps_bw.write_ue(0u);               // log2_max_pic_order_cnt_lsb_minus4 -> 4-bit poc_lsb
        sps_bw.write_ue(1u);               // max_num_ref_frames = 1
        sps_bw.write_bit(0u);              // gaps_in_frame_num_value_allowed_flag = 0
        sps_bw.write_ue(mb_w_ - 1u);       // pic_width_in_mbs_minus1
        sps_bw.write_ue(mb_h_ - 1u);       // pic_height_in_map_units_minus1
        sps_bw.write_bit(1u);              // frame_mbs_only_flag = 1
        sps_bw.write_bit(1u);              // direct_8x8_inference_flag = 1
        const uint32_t crop_r = (mb_w_ * 16u - cfg_.width) >> 1;
        const uint32_t crop_b = (mb_h_ * 16u - cfg_.height) >> 1;
        if (crop_r > 0 || crop_b > 0) {
            sps_bw.write_bit(1u);          // frame_cropping_flag = 1
            sps_bw.write_ue(0u);           // frame_crop_left_offset
            sps_bw.write_ue(crop_r);       // frame_crop_right_offset
            sps_bw.write_ue(0u);           // frame_crop_top_offset
            sps_bw.write_ue(crop_b);       // frame_crop_bottom_offset
        } else {
            sps_bw.write_bit(0u);          // frame_cropping_flag = 0
        }
        sps_bw.write_bit(1u);              // vui_parameters_present_flag = 1
        sps_bw.write_bits(0u, 2u);         // no aspect_ratio_info, no overscan_info
        sps_bw.write_bit(1u);              // video_signal_type_present_flag = 1
        sps_bw.write_bits(5u, 3u);         // video_format = unspecified
        sps_bw.write_bit(0u);              // video_full_range_flag = 0
        sps_bw.write_bit(1u);              // colour_description_present_flag = 1
        sps_bw.write_bits(0x010101u, 24u); // primaries, transfer and matrix of BT.709
        sps_bw.write_bits(0u, 6u);         // no chroma_loc, timing, NAL and VCL HRD, pic_struct, bitstream_restriction
        sps_bw.write_rbsp_trailing_bits();
        sps_nal_ = enc_detail::rbsp_to_nal(0x67u, sps_bw.bytes().data(), sps_bw.bytes().size());

        // 2. PPS RBSP (ITU-T H.264 §7.3.2.2)
        const int init_qp = std::clamp<int>(cfg_.qp, 0, 51);
        enc_detail::BitWriter pps_bw;
        pps_bw.write_ue(0u);               // pic_parameter_set_id
        pps_bw.write_ue(0u);               // seq_parameter_set_id
        pps_bw.write_bit(0u);              // entropy_coding_mode_flag = 0 (CAVLC)
        pps_bw.write_bit(0u);              // bottom_field_pic_order_in_frame_present_flag = 0
        pps_bw.write_ue(0u);               // num_slice_groups_minus1 = 0
        pps_bw.write_ue(0u);               // num_ref_idx_l0_default_active_minus1 = 0
        pps_bw.write_ue(0u);               // num_ref_idx_l1_default_active_minus1 = 0
        pps_bw.write_bit(0u);              // weighted_pred_flag = 0
        pps_bw.write_bits(0u, 2u);         // weighted_bipred_idc = 0
        pps_bw.write_se(init_qp - 26);     // pic_init_qp_minus26
        pps_bw.write_se(0);                // pic_init_qs_minus26
        pps_bw.write_se(0);                // chroma_qp_index_offset
        pps_bw.write_bit(1u);              // deblocking_filter_control_present_flag = 1
        pps_bw.write_bit(0u);              // constrained_intra_pred_flag = 0
        pps_bw.write_bit(0u);              // redundant_pic_cnt_present_flag = 0
        pps_bw.write_rbsp_trailing_bits();
        pps_nal_ = enc_detail::rbsp_to_nal(0x68u, pps_bw.bytes().data(), pps_bw.bytes().size());

        // 3. ISO/IEC 14496-15 AVCDecoderConfigurationRecord (avcC)
        avcc_.clear();
        avcc_.push_back(1u);               // configurationVersion
        avcc_.push_back(sps_nal_[1]);      // AVCProfileIndication
        avcc_.push_back(sps_nal_[2]);      // profile_compatibility
        avcc_.push_back(sps_nal_[3]);      // AVCLevelIndication
        avcc_.push_back(0xFFu);            // 6 reserved 1-bits + lengthSizeMinusOne=3 (4-byte lengths)
        avcc_.push_back(0xE1u);            // 3 reserved 1-bits + numOfSequenceParameterSets=1
        uint8_t len_be[2];
        abi::wr_be16(len_be, static_cast<uint16_t>(sps_nal_.size()));
        avcc_.insert(avcc_.end(), len_be, len_be + 2);
        avcc_.insert(avcc_.end(), sps_nal_.begin(), sps_nal_.end());
        avcc_.push_back(1u);               // numOfPictureParameterSets=1
        abi::wr_be16(len_be, static_cast<uint16_t>(pps_nal_.size()));
        avcc_.insert(avcc_.end(), len_be, len_be + 2);
        avcc_.insert(avcc_.end(), pps_nal_.begin(), pps_nal_.end());
    }

    void rgba_to_yuv420p(const uint8_t* rgba, uint32_t stride_bytes) {
        const uint32_t w = cfg_.width, h = cfg_.height;
        const uint32_t pad_w = mb_w_ * 16u, pad_h = mb_h_ * 16u;
        // BT.709 studio range (exact inverse of H264VideoDecoder's ColorSpace::Bt709)
        for (uint32_t y = 0; y < h; ++y) {
            const uint8_t* row = rgba + static_cast<size_t>(y) * stride_bytes;
            uint8_t* yr = src_y_.data() + static_cast<size_t>(y) * y_stride_;
            for (uint32_t x = 0; x < w; ++x) {
                const int r = row[x * 4u + 0];
                const int g = row[x * 4u + 1];
                const int b = row[x * 4u + 2];
                yr[x] = clamp_u8(16 + ((47 * r + 157 * g + 16 * b + 128) >> 8));
            }
            if (pad_w > w) std::memset(yr + w, yr[w - 1u], pad_w - w);
        }
        for (uint32_t y = h; y < pad_h; ++y) {
            std::memcpy(src_y_.data() + static_cast<size_t>(y) * y_stride_,
                        src_y_.data() + static_cast<size_t>(h - 1u) * y_stride_, pad_w);
        }

        const uint32_t cw = w >> 1, ch = h >> 1;
        const uint32_t pcw = mb_w_ * 8u, pch = mb_h_ * 8u;
        for (uint32_t cy = 0; cy < ch; ++cy) {
            const uint8_t* r0 = rgba + static_cast<size_t>(cy * 2u) * stride_bytes;
            const uint8_t* r1 = rgba + static_cast<size_t>(cy * 2u + 1u) * stride_bytes;
            uint8_t* ur = src_u_.data() + static_cast<size_t>(cy) * c_stride_;
            uint8_t* vr = src_v_.data() + static_cast<size_t>(cy) * c_stride_;
            for (uint32_t cx = 0; cx < cw; ++cx) {
                const size_t x0 = static_cast<size_t>(cx * 2u) * 4u;
                const size_t x1 = x0 + 4u;
                const int r = (r0[x0 + 0] + r0[x1 + 0] + r1[x0 + 0] + r1[x1 + 0] + 2) >> 2;
                const int g = (r0[x0 + 1] + r0[x1 + 1] + r1[x0 + 1] + r1[x1 + 1] + 2) >> 2;
                const int b = (r0[x0 + 2] + r0[x1 + 2] + r1[x0 + 2] + r1[x1 + 2] + 2) >> 2;
                ur[cx] = clamp_u8(128 + ((-26 * r - 87 * g + 112 * b + 128) >> 8));
                vr[cx] = clamp_u8(128 + ((112 * r - 102 * g - 10 * b + 128) >> 8));
            }
            if (pcw > cw) {
                std::memset(ur + cw, ur[cw - 1u], pcw - cw);
                std::memset(vr + cw, vr[cw - 1u], pcw - cw);
            }
        }
        for (uint32_t cy = ch; cy < pch; ++cy) {
            std::memcpy(src_u_.data() + static_cast<size_t>(cy) * c_stride_,
                        src_u_.data() + static_cast<size_t>(ch - 1u) * c_stride_, pcw);
            std::memcpy(src_v_.data() + static_cast<size_t>(cy) * c_stride_,
                        src_v_.data() + static_cast<size_t>(ch - 1u) * c_stride_, pcw);
        }
    }

    static void build_i16x16_pred(const uint8_t* rec, uint32_t stride,
                                  uint32_t mbx, uint32_t mby, int mode, uint8_t pred[256]) {
        const bool has_l = mbx > 0, has_t = mby > 0;
        const ptrdiff_t s = static_cast<ptrdiff_t>(stride);
        const uint8_t* cur = rec + static_cast<ptrdiff_t>(mby * 16u) * s + static_cast<ptrdiff_t>(mbx * 16u);
        if (mode == 0 && has_t) {
            for (int r = 0; r < 16; ++r) std::memcpy(pred + r * 16, cur - s, 16);
        } else if (mode == 1 && has_l) {
            for (int r = 0; r < 16; ++r) std::memset(pred + r * 16, cur[r * s - 1], 16);
        } else {
            int sum = 0, cnt = 0;
            if (has_t) { for (int i = 0; i < 16; ++i) sum += cur[-s + i]; cnt += 16; }
            if (has_l) { for (int i = 0; i < 16; ++i) sum += cur[i * s - 1]; cnt += 16; }
            uint8_t dc = cnt ? static_cast<uint8_t>((sum + (cnt >> 1)) / cnt) : 128u;
            std::memset(pred, dc, 256);
        }
    }

    static void build_chroma8x8_pred(const uint8_t* rec, uint32_t stride,
                                     uint32_t mbx, uint32_t mby, int mode, uint8_t pred[64]) {
        const bool has_l = mbx > 0, has_t = mby > 0;
        const ptrdiff_t s = static_cast<ptrdiff_t>(stride);
        const uint8_t* cur = rec + static_cast<ptrdiff_t>(mby * 8u) * s + static_cast<ptrdiff_t>(mbx * 8u);
        if (mode == 1 && has_l) {
            for (int r = 0; r < 8; ++r) std::memset(pred + r * 8, cur[r * s - 1], 8);
        } else if (mode == 2 && has_t) {
            for (int r = 0; r < 8; ++r) std::memcpy(pred + r * 8, cur - s, 8);
        } else {
            // H.264 §8.3.4.1 exact 8x8 chroma DC prediction (sub-block aware when both neighbors exist,
            // or uniform DC matching both standard decoders and simple DC prediction)
            // Note: standard H.264 chroma DC uses 4x4 sub-quadrant DC when has_l && has_t!
            for (int qy = 0; qy < 2; ++qy) {
                for (int qx = 0; qx < 2; ++qx) {
                    int sum = 0, cnt = 0;
                    bool use_t = has_t && !(qx == 0 && qy == 1 && has_l);
                    bool use_l = has_l && !(qx == 1 && qy == 0 && has_t);
                    if (use_t) { for (int i = 0; i < 4; ++i) sum += cur[-s + qx * 4 + i]; cnt += 4; }
                    if (use_l) { for (int i = 0; i < 4; ++i) sum += cur[(qy * 4 + i) * s - 1]; cnt += 4; }
                    uint8_t dc = cnt ? static_cast<uint8_t>((sum + (cnt >> 1)) / cnt) : 128u;
                    for (int r = 0; r < 4; ++r)
                        std::memset(pred + (qy * 4 + r) * 8 + qx * 4, dc, 4);
                }
            }
        }
    }

    uint32_t mb_ref_sad(uint32_t mbx, uint32_t mby, uint32_t& sad_c) const {
        uint32_t sad_y = 0;
        const uint32_t x0 = mbx * 16u, y0 = mby * 16u;
        for (uint32_t r = 0; r < 16u; ++r) {
            const uint8_t* a = src_y_.data() + static_cast<size_t>(y0 + r) * y_stride_ + x0;
            const uint8_t* b = ref_y_.data() + static_cast<size_t>(y0 + r) * y_stride_ + x0;
            for (uint32_t c = 0; c < 16u; ++c) sad_y += static_cast<uint32_t>(std::abs(int(a[c]) - int(b[c])));
        }
        sad_c = 0;
        const uint32_t cx0 = mbx * 8u, cy0 = mby * 8u;
        for (uint32_t r = 0; r < 8u; ++r) {
            const uint8_t* au = src_u_.data() + static_cast<size_t>(cy0 + r) * c_stride_ + cx0;
            const uint8_t* bu = ref_u_.data() + static_cast<size_t>(cy0 + r) * c_stride_ + cx0;
            const uint8_t* av = src_v_.data() + static_cast<size_t>(cy0 + r) * c_stride_ + cx0;
            const uint8_t* bv = ref_v_.data() + static_cast<size_t>(cy0 + r) * c_stride_ + cx0;
            for (uint32_t c = 0; c < 8u; ++c) {
                sad_c += static_cast<uint32_t>(std::abs(int(au[c]) - int(bu[c])));
                sad_c += static_cast<uint32_t>(std::abs(int(av[c]) - int(bv[c])));
            }
        }
        return sad_y;
    }

    bool encode_internal(int64_t pts_us, Packet& out, bool force_keyframe, H264Format fmt) {
        const bool is_idr = force_keyframe || !has_ref_ || (frame_count_ % cfg_.keyframe_interval == 0);
        if (is_idr) {
            frame_num_ = 0;
        }
        const uint32_t cur_frame_num = frame_num_ & 0xFu;
        const uint32_t poc_lsb = (frame_num_ * 2u) & 0xFu;
        const int qp = std::clamp<int>(cfg_.qp, 0, 51);
        const int qpc = enc_detail::h264_enc::kChromaQp[qp];

        enc_detail::BitWriter bw;
        bw.reserve(static_cast<size_t>(mb_w_) * mb_h_ * (qp == 0 ? 400u : 64u));

        // 1. Slice Header (ITU-T H.264 §7.3.3)
        bw.write_ue(0u);                   // first_mb_in_slice = 0
        bw.write_ue(is_idr ? 2u : 0u);     // slice_type: 2=I, 0=P
        bw.write_ue(0u);                   // pic_parameter_set_id = 0
        bw.write_bits(cur_frame_num, 4u);  // frame_num (log2_max_frame_num = 4)
        if (is_idr) {
            bw.write_ue(idr_pic_id_ & 1u); // idr_pic_id
            ++idr_pic_id_;
        }
        bw.write_bits(poc_lsb, 4u);        // pic_order_cnt_lsb (log2_max_poc_lsb = 4)
        if (!is_idr) {
            bw.write_bit(0u);              // num_ref_idx_active_override_flag = 0
            bw.write_bit(0u);              // ref_pic_list_modification_flag_l0 = 0
        }
        // dec_ref_pic_marking (nal_ref_idc != 0)
        if (is_idr) {
            bw.write_bit(0u);              // no_output_of_prior_pics_flag = 0
            bw.write_bit(0u);              // long_term_reference_flag = 0
        } else {
            bw.write_bit(0u);              // adaptive_ref_pic_marking_mode_flag = 0
        }
        bw.write_se(0);                    // slice_qp_delta = 0 (matches PPS init_qp)
        bw.write_ue(1u);                   // disable_deblocking_filter_idc = 1 (bit-exact ref sync)

        // Non-zero coefficient count arrays for CAVLC nC context
        std::vector<uint8_t> nz_y(static_cast<size_t>(mb_w_ * 4u) * (mb_h_ * 4u), 0);
        std::vector<uint8_t> nz_u(static_cast<size_t>(mb_w_ * 2u) * (mb_h_ * 2u), 0);
        std::vector<uint8_t> nz_v(static_cast<size_t>(mb_w_ * 2u) * (mb_h_ * 2u), 0);

        auto get_nc_y = [&](uint32_t bx, uint32_t by) -> int {
            bool hl = bx > 0, ht = by > 0;
            int nl = hl ? nz_y[by * (mb_w_ * 4u) + (bx - 1u)] : 0;
            int nt = ht ? nz_y[(by - 1u) * (mb_w_ * 4u) + bx] : 0;
            if (hl && ht) return (nl + nt + 1) >> 1;
            return hl ? nl : (ht ? nt : 0);
        };
        auto get_nc_c = [&](const std::vector<uint8_t>& nz, uint32_t bx, uint32_t by) -> int {
            bool hl = bx > 0, ht = by > 0;
            int nl = hl ? nz[by * (mb_w_ * 2u) + (bx - 1u)] : 0;
            int nt = ht ? nz[(by - 1u) * (mb_w_ * 2u) + bx] : 0;
            if (hl && ht) return (nl + nt + 1) >> 1;
            return hl ? nl : (ht ? nt : 0);
        };

        auto write_ipcm_mb = [&](uint32_t mbx, uint32_t mby) {
            bw.write_ue(is_idr ? 25u : 30u); // I_PCM
            bw.align_zero();                 // pcm_alignment_zero_bit
            for (uint32_t r = 0; r < 16u; ++r) {
                const uint8_t* src = src_y_.data() + static_cast<size_t>(mby * 16u + r) * y_stride_ + mbx * 16u;
                uint8_t* dst = rec_y_.data() + static_cast<size_t>(mby * 16u + r) * y_stride_ + mbx * 16u;
                for (uint32_t c = 0; c < 16u; ++c) {
                    dst[c] = src[c];
                    bw.write_byte_aligned(src[c]);
                }
            }
            for (uint32_t r = 0; r < 8u; ++r) {
                const uint8_t* src = src_u_.data() + static_cast<size_t>(mby * 8u + r) * c_stride_ + mbx * 8u;
                uint8_t* dst = rec_u_.data() + static_cast<size_t>(mby * 8u + r) * c_stride_ + mbx * 8u;
                for (uint32_t c = 0; c < 8u; ++c) {
                    dst[c] = src[c];
                    bw.write_byte_aligned(src[c]);
                }
            }
            for (uint32_t r = 0; r < 8u; ++r) {
                const uint8_t* src = src_v_.data() + static_cast<size_t>(mby * 8u + r) * c_stride_ + mbx * 8u;
                uint8_t* dst = rec_v_.data() + static_cast<size_t>(mby * 8u + r) * c_stride_ + mbx * 8u;
                for (uint32_t c = 0; c < 8u; ++c) {
                    dst[c] = src[c];
                    bw.write_byte_aligned(src[c]);
                }
            }
            // Per ITU-T H.264 §9.2.1, I_PCM blocks report total_coeff = 16 to neighbors
            for (uint32_t dy = 0; dy < 4u; ++dy)
                for (uint32_t dx = 0; dx < 4u; ++dx)
                    nz_y[(mby * 4u + dy) * (mb_w_ * 4u) + mbx * 4u + dx] = 16;
            for (uint32_t dy = 0; dy < 2u; ++dy)
                for (uint32_t dx = 0; dx < 2u; ++dx) {
                    nz_u[(mby * 2u + dy) * (mb_w_ * 2u) + mbx * 2u + dx] = 16;
                    nz_v[(mby * 2u + dy) * (mb_w_ * 2u) + mbx * 2u + dx] = 16;
                }
        };

        const uint32_t skip_thresh_y = (qp == 0) ? 0u : static_cast<uint32_t>(qp * 16);
        const uint32_t skip_thresh_c = (qp == 0) ? 0u : static_cast<uint32_t>(qp * 8);
        uint32_t skip_run = 0;

        for (uint32_t mby = 0; mby < mb_h_; ++mby) {
            for (uint32_t mbx = 0; mbx < mb_w_; ++mbx) {
                // On P-frames, check P_Skip against reconstructed reference frame
                if (!is_idr) {
                    uint32_t sad_c = 0;
                    uint32_t sad_y = mb_ref_sad(mbx, mby, sad_c);
                    if (sad_y <= skip_thresh_y && sad_c <= skip_thresh_c) {
                        for (uint32_t r = 0; r < 16u; ++r) {
                            std::memcpy(rec_y_.data() + static_cast<size_t>(mby * 16u + r) * y_stride_ + mbx * 16u,
                                        ref_y_.data() + static_cast<size_t>(mby * 16u + r) * y_stride_ + mbx * 16u, 16u);
                        }
                        for (uint32_t r = 0; r < 8u; ++r) {
                            std::memcpy(rec_u_.data() + static_cast<size_t>(mby * 8u + r) * c_stride_ + mbx * 8u,
                                        ref_u_.data() + static_cast<size_t>(mby * 8u + r) * c_stride_ + mbx * 8u, 8u);
                            std::memcpy(rec_v_.data() + static_cast<size_t>(mby * 8u + r) * c_stride_ + mbx * 8u,
                                        ref_v_.data() + static_cast<size_t>(mby * 8u + r) * c_stride_ + mbx * 8u, 8u);
                        }
                        ++skip_run;
                        continue;
                    }
                    bw.write_ue(skip_run);
                    skip_run = 0;
                }

                // Lossless I_PCM when qp == 0
                if (qp == 0) {
                    write_ipcm_mb(mbx, mby);
                    continue;
                }

                // I_16x16 mode selection: DC (2), Vertical (0 if mby>0), Horizontal (1 if mbx>0)
                uint8_t best_y_pred[256];
                int best_y_mode = 2;
                uint32_t best_y_sad = UINT32_MAX;
                const int cand_y[3] = {2, 0, 1};
                for (int ci = 0; ci < 3; ++ci) {
                    int m = cand_y[ci];
                    if (m == 0 && mby == 0) continue;
                    if (m == 1 && mbx == 0) continue;
                    uint8_t pred[256];
                    build_i16x16_pred(rec_y_.data(), y_stride_, mbx, mby, m, pred);
                    uint32_t sad = 0;
                    for (uint32_t r = 0; r < 16u; ++r) {
                        const uint8_t* sp = src_y_.data() + static_cast<size_t>(mby * 16u + r) * y_stride_ + mbx * 16u;
                        for (uint32_t c = 0; c < 16u; ++c)
                            sad += static_cast<uint32_t>(std::abs(int(sp[c]) - int(pred[r * 16u + c])));
                    }
                    if (sad < best_y_sad) {
                        best_y_sad = sad;
                        best_y_mode = m;
                        std::memcpy(best_y_pred, pred, 256);
                    }
                }

                // Chroma 8x8 mode selection: DC (0), Horizontal (1 if mbx>0), Vertical (2 if mby>0)
                uint8_t best_u_pred[64], best_v_pred[64];
                int best_c_mode = 0;
                uint32_t best_c_sad = UINT32_MAX;
                const int cand_c[3] = {0, 1, 2};
                for (int ci = 0; ci < 3; ++ci) {
                    int m = cand_c[ci];
                    if (m == 1 && mbx == 0) continue;
                    if (m == 2 && mby == 0) continue;
                    uint8_t pu[64], pv[64];
                    build_chroma8x8_pred(rec_u_.data(), c_stride_, mbx, mby, m, pu);
                    build_chroma8x8_pred(rec_v_.data(), c_stride_, mbx, mby, m, pv);
                    uint32_t sad = 0;
                    for (uint32_t r = 0; r < 8u; ++r) {
                        const uint8_t* su = src_u_.data() + static_cast<size_t>(mby * 8u + r) * c_stride_ + mbx * 8u;
                        const uint8_t* sv = src_v_.data() + static_cast<size_t>(mby * 8u + r) * c_stride_ + mbx * 8u;
                        for (uint32_t c = 0; c < 8u; ++c) {
                            sad += static_cast<uint32_t>(std::abs(int(su[c]) - int(pu[r * 8u + c])));
                            sad += static_cast<uint32_t>(std::abs(int(sv[c]) - int(pv[r * 8u + c])));
                        }
                    }
                    if (sad < best_c_sad) {
                        best_c_sad = sad;
                        best_c_mode = m;
                        std::memcpy(best_u_pred, pu, 64);
                        std::memcpy(best_v_pred, pv, 64);
                    }
                }

                // Forward 4x4 DCT + quantization on 16 luma blocks
                int32_t y_dc_mat[16]{};
                int16_t y_ac_zz[16][15]{};
                bool has_luma_ac = false;
                const int qm_y = qp % 6, q6_y = qp / 6;
                const int qbits_y = 15 + q6_y;

                for (int b = 0; b < 16; ++b) {
                    const uint32_t bx = enc_detail::h264_enc::kBlkX[b];
                    const uint32_t by = enc_detail::h264_enc::kBlkY[b];
                    int16_t diff[16];
                    for (uint32_t r = 0; r < 4u; ++r) {
                        const uint8_t* sp = src_y_.data() + static_cast<size_t>(mby * 16u + by * 4u + r) * y_stride_ + mbx * 16u + bx * 4u;
                        const uint8_t* pp = best_y_pred + (by * 4u + r) * 16u + bx * 4u;
                        for (uint32_t c = 0; c < 4u; ++c)
                            diff[r * 4u + c] = static_cast<int16_t>(int(sp[c]) - int(pp[c]));
                    }
                    int32_t dct[16];
                    enc_detail::h264_enc::fdct4x4(diff, dct);
                    y_dc_mat[by * 4u + bx] = dct[0];
                    for (int k = 1; k < 16; ++k) {
                        int idx = enc_detail::h264_enc::kZigzag4x4[k];
                        int16_t qv = enc_detail::h264_enc::quant_val(
                            dct[idx], enc_detail::h264_enc::kQuantMf[qm_y][enc_detail::h264_enc::kPosClass[idx]], qbits_y);
                        y_ac_zz[b][k - 1] = qv;
                        if (qv != 0) has_luma_ac = true;
                    }
                }

                // 4x4 Luma DC Hadamard + quantization
                int32_t y_dc_had[16];
                enc_detail::h264_enc::forward_hadamard_4x4(y_dc_mat, y_dc_had);
                int16_t y_dc_zz[16]{};
                int16_t y_dc_qmat[16]{};
                for (int k = 0; k < 16; ++k) {
                    int idx = enc_detail::h264_enc::kZigzag4x4[k];
                    int16_t qv = enc_detail::h264_enc::quant_val(
                        y_dc_had[idx], enc_detail::h264_enc::kQuantMf[qm_y][0], qbits_y + 1);
                    y_dc_zz[k] = qv;
                    y_dc_qmat[idx] = qv;
                }

                // Chroma U & V forward 4x4 DCT + 2x2 Hadamard DC + quantization
                const int qm_c = qpc % 6, q6_c = qpc / 6;
                const int qbits_c = 15 + q6_c;
                int16_t u_dc_q[4]{}, v_dc_q[4]{};
                int16_t u_ac_zz[4][15]{}, v_ac_zz[4][15]{};
                bool has_chroma_dc = false, has_chroma_ac = false;

                auto transform_chroma = [&](const std::vector<uint8_t>& src_p, const uint8_t pred[64],
                                            int16_t dc_q[4], int16_t ac_zz[4][15]) {
                    int32_t dc_raw[4]{};
                    for (int b = 0; b < 4; ++b) {
                        uint32_t bx = static_cast<uint32_t>(b & 1), by = static_cast<uint32_t>(b >> 1);
                        int16_t diff[16];
                        for (uint32_t r = 0; r < 4u; ++r) {
                            const uint8_t* sp = src_p.data() + static_cast<size_t>(mby * 8u + by * 4u + r) * c_stride_ + mbx * 8u + bx * 4u;
                            const uint8_t* pp = pred + (by * 4u + r) * 8u + bx * 4u;
                            for (uint32_t c = 0; c < 4u; ++c)
                                diff[r * 4u + c] = static_cast<int16_t>(int(sp[c]) - int(pp[c]));
                        }
                        int32_t dct[16];
                        enc_detail::h264_enc::fdct4x4(diff, dct);
                        dc_raw[b] = dct[0];
                        for (int k = 1; k < 16; ++k) {
                            int idx = enc_detail::h264_enc::kZigzag4x4[k];
                            int16_t qv = enc_detail::h264_enc::quant_val(
                                dct[idx], enc_detail::h264_enc::kQuantMf[qm_c][enc_detail::h264_enc::kPosClass[idx]], qbits_c);
                            ac_zz[b][k - 1] = qv;
                            if (qv != 0) has_chroma_ac = true;
                        }
                    }
                    int32_t h0 = dc_raw[0] + dc_raw[1] + dc_raw[2] + dc_raw[3];
                    int32_t h1 = dc_raw[0] - dc_raw[1] + dc_raw[2] - dc_raw[3];
                    int32_t h2 = dc_raw[0] + dc_raw[1] - dc_raw[2] - dc_raw[3];
                    int32_t h3 = dc_raw[0] - dc_raw[1] - dc_raw[2] + dc_raw[3];
                    int32_t had[4] = {h0, h1, h2, h3};
                    for (int i = 0; i < 4; ++i) {
                        dc_q[i] = enc_detail::h264_enc::quant_val(
                            had[i], enc_detail::h264_enc::kQuantMf[qm_c][0], qbits_c + 1);
                        if (dc_q[i] != 0) has_chroma_dc = true;
                    }
                };
                transform_chroma(src_u_, best_u_pred, u_dc_q, u_ac_zz);
                transform_chroma(src_v_, best_v_pred, v_dc_q, v_ac_zz);

                const int cbp_c = has_chroma_ac ? 2 : (has_chroma_dc ? 1 : 0);
                const int cbp_l = has_luma_ac ? 15 : 0;

                // Encode I_16x16 into a temporary bit buffer first so we can fallback to I_PCM if > 3072 bits
                enc_detail::BitWriter mb_bw;
                const uint32_t i16_type = static_cast<uint32_t>(1 + best_y_mode + 4 * cbp_c + (cbp_l ? 12 : 0));
                mb_bw.write_ue(is_idr ? i16_type : (i16_type + 5u));
                mb_bw.write_ue(static_cast<uint32_t>(best_c_mode)); // intra_chroma_pred_mode
                mb_bw.write_se(0);                                  // mb_qp_delta

                // Luma DC 4x4 CAVLC
                enc_detail::h264_enc::encode_cavlc_block(mb_bw, get_nc_y(mbx * 4u, mby * 4u), 16, y_dc_zz);

                // Luma AC 16 x 15 CAVLC
                uint8_t local_nz_y[16]{};
                if (cbp_l) {
                    for (int b = 0; b < 16; ++b) {
                        uint32_t bx = mbx * 4u + enc_detail::h264_enc::kBlkX[b];
                        uint32_t by = mby * 4u + enc_detail::h264_enc::kBlkY[b];
                        int nc = enc_detail::h264_enc::encode_cavlc_block(mb_bw, get_nc_y(bx, by), 15, y_ac_zz[b]);
                        nz_y[by * (mb_w_ * 4u) + bx] = static_cast<uint8_t>(nc);
                        local_nz_y[b] = static_cast<uint8_t>(nc);
                    }
                }
                (void)local_nz_y;

                // Chroma DC + AC CAVLC
                if (cbp_c >= 1) {
                    enc_detail::h264_enc::encode_cavlc_block(mb_bw, -1, 4, u_dc_q);
                    enc_detail::h264_enc::encode_cavlc_block(mb_bw, -1, 4, v_dc_q);
                    if (cbp_c == 2) {
                        for (int b = 0; b < 4; ++b) {
                            uint32_t bx = mbx * 2u + static_cast<uint32_t>(b & 1);
                            uint32_t by = mby * 2u + static_cast<uint32_t>(b >> 1);
                            int nc = enc_detail::h264_enc::encode_cavlc_block(mb_bw, get_nc_c(nz_u, bx, by), 15, u_ac_zz[b]);
                            nz_u[by * (mb_w_ * 2u) + bx] = static_cast<uint8_t>(nc);
                        }
                        for (int b = 0; b < 4; ++b) {
                            uint32_t bx = mbx * 2u + static_cast<uint32_t>(b & 1);
                            uint32_t by = mby * 2u + static_cast<uint32_t>(b >> 1);
                            int nc = enc_detail::h264_enc::encode_cavlc_block(mb_bw, get_nc_c(nz_v, bx, by), 15, v_ac_zz[b]);
                            nz_v[by * (mb_w_ * 2u) + bx] = static_cast<uint8_t>(nc);
                        }
                    }
                }

                // Fallback to lossless I_PCM if macroblock residual exceeds uncompressed PCM budget
                if (mb_bw.bit_count() > 3072u) {
                    write_ipcm_mb(mbx, mby);
                    continue;
                }

                // Copy encoded I_16x16 bits into slice bitstream
                const size_t mb_bits = mb_bw.bit_count();
                mb_bw.align_zero();
                const auto& mbytes = mb_bw.bytes();
                const size_t full_bytes = mb_bits >> 3;
                const unsigned rem_bits = static_cast<unsigned>(mb_bits & 7u);
                for (size_t i = 0; i < full_bytes; ++i) bw.write_bits(mbytes[i], 8u);
                if (rem_bits > 0) bw.write_bits(mbytes[full_bytes] >> (8u - rem_bits), rem_bits);

                // Reconstruct luma & chroma macroblock in rec_y_/rec_u_/rec_v_ so subsequent
                // intra predictions and P_Skip comparisons match decoder bit-for-bit!
                for (uint32_t r = 0; r < 16u; ++r) {
                    std::memcpy(rec_y_.data() + static_cast<size_t>(mby * 16u + r) * y_stride_ + mbx * 16u,
                                best_y_pred + r * 16u, 16u);
                }
                enc_detail::h264_enc::inverse_hadamard_4x4_dequant(y_dc_qmat, qp);
                for (int b = 0; b < 16; ++b) {
                    uint32_t bx = enc_detail::h264_enc::kBlkX[b], by = enc_detail::h264_enc::kBlkY[b];
                    int16_t blk[16]{};
                    blk[0] = y_dc_qmat[by * 4u + bx];
                    if (cbp_l) {
                        for (int k = 1; k < 16; ++k) {
                            int idx = enc_detail::h264_enc::kZigzag4x4[k];
                            blk[idx] = static_cast<int16_t>(
                                (y_ac_zz[b][k - 1] * enc_detail::h264_enc::kDequantV[qm_y][enc_detail::h264_enc::kPosClass[idx]]) << q6_y);
                        }
                    }
                    uint8_t* dst = rec_y_.data() + static_cast<size_t>(mby * 16u + by * 4u) * y_stride_ + mbx * 16u + bx * 4u;
                    enc_detail::h264_enc::idct4x4_add_local(dst, static_cast<int>(y_stride_), blk);
                }

                auto recon_chroma = [&](std::vector<uint8_t>& rec_p, const uint8_t pred[64],
                                        int16_t dc_q[4], const int16_t ac_zz[4][15]) {
                    for (uint32_t r = 0; r < 8u; ++r) {
                        std::memcpy(rec_p.data() + static_cast<size_t>(mby * 8u + r) * c_stride_ + mbx * 8u,
                                    pred + r * 8u, 8u);
                    }
                    if (cbp_c == 0) return;
                    enc_detail::h264_enc::inverse_hadamard_2x2_dequant(dc_q, qpc);
                    for (int b = 0; b < 4; ++b) {
                        uint32_t bx = static_cast<uint32_t>(b & 1), by = static_cast<uint32_t>(b >> 1);
                        int16_t blk[16]{};
                        blk[0] = dc_q[b];
                        if (cbp_c == 2) {
                            for (int k = 1; k < 16; ++k) {
                                int idx = enc_detail::h264_enc::kZigzag4x4[k];
                                blk[idx] = static_cast<int16_t>(
                                    (ac_zz[b][k - 1] * enc_detail::h264_enc::kDequantV[qm_c][enc_detail::h264_enc::kPosClass[idx]]) << q6_c);
                            }
                        }
                        uint8_t* dst = rec_p.data() + static_cast<size_t>(mby * 8u + by * 4u) * c_stride_ + mbx * 8u + bx * 4u;
                        enc_detail::h264_enc::idct4x4_add_local(dst, static_cast<int>(c_stride_), blk);
                    }
                };
                recon_chroma(rec_u_, best_u_pred, u_dc_q, u_ac_zz);
                recon_chroma(rec_v_, best_v_pred, v_dc_q, v_ac_zz);
            }
        }

        // Emit trailing P_Skip run if slice ended with skipped macroblocks
        if (!is_idr && skip_run > 0) {
            bw.write_ue(skip_run);
        }
        bw.write_rbsp_trailing_bits();

        // Save reconstructed frame as reference for next P-frame
        ref_y_ = rec_y_;
        ref_u_ = rec_u_;
        ref_v_ = rec_v_;
        has_ref_ = true;
        ++frame_count_;
        ++frame_num_;

        const uint8_t nal_hdr = is_idr ? 0x65u : 0x41u;
        auto slice_nal = enc_detail::rbsp_to_nal(nal_hdr, bw.bytes().data(), bw.bytes().size());

        out.stream_index = 0;
        out.pts_us = pts_us;
        out.dts_us = pts_us;
        out.duration_us = static_cast<int64_t>(1000000LL / cfg_.fps);
        out.keyframe = is_idr;
        out.data.clear();
        if (fmt == H264Format::AnnexB) {
            if (is_idr) {
                enc_detail::append_nal_annexb(out.data, sps_nal_);
                enc_detail::append_nal_annexb(out.data, pps_nal_);
            }
            enc_detail::append_nal_annexb(out.data, slice_nal);
        } else {
            enc_detail::append_nal_avcc(out.data, slice_nal);
        }
        return true;
    }

    VideoEncoderConfig cfg_{};
    bool opened_ = false;
    uint32_t mb_w_ = 0, mb_h_ = 0;
    uint32_t y_stride_ = 0, c_stride_ = 0;
    uint64_t frame_count_ = 0;
    uint32_t frame_num_ = 0;
    uint32_t idr_pic_id_ = 0;
    bool has_ref_ = false;

    std::vector<uint8_t> sps_nal_, pps_nal_, avcc_;
    std::vector<uint8_t> src_y_, src_u_, src_v_;
    std::vector<uint8_t> rec_y_, rec_u_, rec_v_;
    std::vector<uint8_t> ref_y_, ref_u_, ref_v_;
};

// ============================================================================
// 2. Real-Time ISO/IEC 14496-3 AAC-LC Audio Encoder (1024 samples/ch, ADTS/Raw)
// ============================================================================
class AacAudioEncoder {
public:
    static constexpr uint32_t kFrameSamples = 1024;

    bool open(const AudioEncoderConfig& cfg) {
        if (cfg.channels < 1 || cfg.channels > 2 || cfg.sample_rate < 8000) return false;
        cfg_ = cfg;
        sr_idx_ = enc_detail::aac_enc::sample_rate_index(cfg_.sample_rate);
        cfg_.sample_rate = enc_detail::aac_enc::kSampleRates[sr_idx_];
        sfb_ = enc_detail::aac_enc::get_sfb_long(cfg_.sample_rate);

        // Exact 2-byte ISO/IEC 14496-3 AudioSpecificConfig (AOT=2 AAC-LC)
        asc_.resize(2);
        asc_[0] = static_cast<uint8_t>((2u << 3) | ((sr_idx_ >> 1) & 0x07u));
        asc_[1] = static_cast<uint8_t>(((sr_idx_ & 1u) << 7) | ((cfg_.channels & 0x0Fu) << 3));

        reset();
        opened_ = true;
        return true;
    }

    void reset() {
        for (auto& h : hist_) h.fill(0.0f);
    }

    const AudioEncoderConfig& config() const { return cfg_; }
    const std::vector<uint8_t>& extradata() const { return asc_; } // 2-byte AudioSpecificConfig

    // Encode 1024 interleaved float32 [-1.0, 1.0] samples per channel into AAC-LC raw or ADTS packet
    bool encode(const float* interleaved_pcm, uint32_t frames, int64_t pts_us,
                Packet& out, bool with_adts = false) {
        if (!opened_ || !interleaved_pcm || frames == 0) return false;

        std::array<std::array<float, 1024>, 2> spec{};
        const auto& win = enc_detail::aac_enc::sine_window_2048();

        for (uint32_t c = 0; c < cfg_.channels; ++c) {
            std::array<float, 2048> time_in{};
            for (uint32_t i = 0; i < 1024; ++i) {
                time_in[i] = hist_[c][i] * win[i];
            }
            for (uint32_t i = 0; i < 1024; ++i) {
                float s = (i < frames) ? std::clamp(interleaved_pcm[i * cfg_.channels + c], -1.0f, 1.0f) : 0.0f;
                // ISO/IEC 14496-3 MDCT operates on 16-bit PCM amplitude scale (+/- 32768)
                float scaled = s * 32768.0f;
                hist_[c][i] = scaled;
                time_in[1024u + i] = scaled * win[1024u + i];
            }
            // Forward MDCT has 2.0 gain; ISO/IEC 14496-3 IMDCT has 1/1024 gain -> exact unity product!
            enc_detail::forward_mdct_pow2(time_in.data(), spec[c].data(), 1024u);
        }

        // Target bit budget per 1024-sample frame
        const uint32_t target_bits = std::max<uint32_t>(
            256u, static_cast<uint32_t>((static_cast<uint64_t>(cfg_.bitrate_kbps) * 1000ULL * 1024ULL) / cfg_.sample_rate));

        // Quantize each channel with bitrate-adaptive scale factors
        ChannelQuant chq[2];
        int base_bias = 0;
        for (int iter = 0; iter < 10; ++iter) {
            uint32_t total_bits = 32;
            for (uint32_t c = 0; c < cfg_.channels; ++c) {
                quantize_channel(spec[c].data(), base_bias, chq[c]);
                total_bits += chq[c].est_bits;
            }
            if (total_bits <= target_bits + 128u || base_bias >= 60) break;
            base_bias += (total_bits > target_bits * 2u) ? 8 : 4;
        }

        enc_detail::BitWriter bw;
        bw.reserve(target_bits / 8u + 64u);

        const uint8_t max_sfb = (cfg_.channels == 2)
            ? std::max(chq[0].max_sfb, chq[1].max_sfb)
            : chq[0].max_sfb;

        if (cfg_.channels == 1) {
            bw.write_bits(0u, 3u); // ID_SCE
            bw.write_bits(0u, 4u); // element_instance_tag
            write_ics(bw, false, max_sfb, chq[0]);
        } else {
            bw.write_bits(1u, 3u); // ID_CPE
            bw.write_bits(0u, 4u); // element_instance_tag
            bw.write_bit(1u);      // common_window = 1
            write_ics_info(bw, max_sfb);
            bw.write_bits(0u, 2u); // ms_mask_present = 0
            write_ics(bw, true, max_sfb, chq[0]);
            write_ics(bw, true, max_sfb, chq[1]);
        }
        bw.write_bits(7u, 3u); // ID_END
        bw.align_zero();

        out.stream_index = 0;
        out.pts_us = pts_us;
        out.dts_us = pts_us;
        out.duration_us = static_cast<int64_t>((1024ULL * 1000000ULL) / cfg_.sample_rate);
        out.keyframe = true;

        const auto& raw = bw.bytes();
        if (with_adts) {
            const uint32_t flen = static_cast<uint32_t>(7u + raw.size());
            out.data.resize(flen);
            out.data[0] = 0xFFu;
            out.data[1] = 0xF1u; // MPEG-4, layer 0, protection_absent = 1
            out.data[2] = static_cast<uint8_t>((1u << 6) | ((sr_idx_ & 0x0Fu) << 2) | ((cfg_.channels >> 2) & 1u));
            out.data[3] = static_cast<uint8_t>(((cfg_.channels & 3u) << 6) | ((flen >> 11) & 3u));
            out.data[4] = static_cast<uint8_t>((flen >> 3) & 0xFFu);
            out.data[5] = static_cast<uint8_t>(((flen & 7u) << 5) | 0x1Fu);
            out.data[6] = 0xFCu;
            std::memcpy(out.data.data() + 7u, raw.data(), raw.size());
        } else {
            out.data = raw;
        }
        return true;
    }

private:
    struct ChannelQuant {
        uint8_t max_sfb = 0;
        int global_gain = 100;
        std::array<int, 52> sf{};
        std::array<uint8_t, 52> cb{};
        std::array<int16_t, 1024> q{};
        uint32_t est_bits = 0;
    };

    static uint32_t estimate_band_bits(const int16_t* q, uint16_t start, uint16_t end, uint8_t cb) {
        if (cb == 0 || cb > 11) return 0;
        const auto vw = enc_detail::aac_enc::get_cb_view(cb);
        if (!vw.lens) return 0;
        uint32_t bits = 0;
        if (cb == 1 || cb == 2) {
            for (uint16_t k = start; k + 4 <= end; k += 4) {
                int idx = (q[k] + 1) * 27 + (q[k + 1] + 1) * 9 + (q[k + 2] + 1) * 3 + (q[k + 3] + 1);
                bits += vw.lens[idx];
            }
        } else if (cb == 3 || cb == 4) {
            for (uint16_t k = start; k + 4 <= end; k += 4) {
                int a = std::abs(q[k]), b = std::abs(q[k + 1]), c = std::abs(q[k + 2]), d = std::abs(q[k + 3]);
                bits += vw.lens[a * 27 + b * 9 + c * 3 + d];
                bits += (a != 0) + (b != 0) + (c != 0) + (d != 0);
            }
        } else if (cb == 5 || cb == 6) {
            for (uint16_t k = start; k + 2 <= end; k += 2) {
                bits += vw.lens[(q[k] + 4) * 9 + (q[k + 1] + 4)];
            }
        } else if (cb == 7 || cb == 8) {
            for (uint16_t k = start; k + 2 <= end; k += 2) {
                int a = std::abs(q[k]), b = std::abs(q[k + 1]);
                bits += vw.lens[a * 8 + b] + (a != 0) + (b != 0);
            }
        } else if (cb == 9 || cb == 10) {
            for (uint16_t k = start; k + 2 <= end; k += 2) {
                int a = std::abs(q[k]), b = std::abs(q[k + 1]);
                bits += vw.lens[a * 13 + b] + (a != 0) + (b != 0);
            }
        } else { // CB11
            for (uint16_t k = start; k + 2 <= end; k += 2) {
                int a = std::abs(q[k]), b = std::abs(q[k + 1]);
                int ca = std::min(a, 16), cbv = std::min(b, 16);
                bits += vw.lens[ca * 17 + cbv] + (a != 0) + (b != 0);
                if (a >= 16) {
                    unsigned nb = 4;
                    while ((1 << (nb + 1)) <= a && nb < 13) ++nb;
                    bits += (nb - 3u) + nb;
                }
                if (b >= 16) {
                    unsigned nb = 4;
                    while ((1 << (nb + 1)) <= b && nb < 13) ++nb;
                    bits += (nb - 3u) + nb;
                }
            }
        }
        return bits;
    }

    void quantize_channel(const float* spec, int bias, ChannelQuant& cq) const {
        cq.q.fill(0);
        cq.cb.fill(0);
        cq.sf.fill(100);
        cq.max_sfb = 0;
        cq.est_bits = 40;

        const uint8_t limit_sfb = std::min<uint8_t>(sfb_.num_sfb, (cfg_.bitrate_kbps < 96) ? 38u : sfb_.num_sfb);

        float global_peak = 0.0f;
        for (uint16_t k = 0; k < sfb_.offsets[limit_sfb]; ++k) {
            float a = std::fabs(spec[k]);
            if (a > global_peak) global_peak = a;
        }
        if (global_peak < 1e-2f) {
            cq.global_gain = 100;
            cq.max_sfb = 0;
            return;
        }

        float target_sf_f = 100.0f + 4.0f * std::log2(global_peak / 40.0f) + static_cast<float>(bias);
        int base_sf = std::clamp(static_cast<int>(std::round(target_sf_f)), 40, 220);

        int prev_sf = base_sf;
        bool first_nz = true;

        for (uint8_t b = 0; b < limit_sfb; ++b) {
            const uint16_t s0 = sfb_.offsets[b], s1 = sfb_.offsets[b + 1];
            float band_peak = 0.0f;
            for (uint16_t k = s0; k < s1; ++k) {
                float a = std::fabs(spec[k]);
                if (a > band_peak) band_peak = a;
            }
            if (band_peak < global_peak * 1e-4f) continue;

            int desired_sf = static_cast<int>(std::round(100.0f + 4.0f * std::log2(band_peak / 12.0f))) + bias;
            desired_sf = std::clamp(desired_sf, 40, 230);
            int sf_val = first_nz ? desired_sf : std::clamp(desired_sf, prev_sf - 55, prev_sf + 55);

            const float inv_gain = std::pow(2.0f, -0.25f * static_cast<float>(sf_val - 100));
            int max_q = 0;
            for (uint16_t k = s0; k < s1; ++k) {
                float a = std::fabs(spec[k]) * inv_gain;
                int qv = static_cast<int>(std::floor(std::pow(a, 0.75f) + 0.4054f));
                if (qv > 8191) qv = 8191;
                cq.q[k] = static_cast<int16_t>(spec[k] < 0.0f ? -qv : qv);
                if (qv > max_q) max_q = qv;
            }

            if (max_q == 0) {
                cq.cb[b] = 0;
                continue;
            }

            // Pick minimum-bit valid ISO/IEC 14496-3 spectral codebook (CB1..CB11)
            uint8_t cb = 11;
            uint32_t best_bits = UINT32_MAX;
            auto try_pair = [&](uint8_t c0, uint8_t c1) {
                uint32_t b0 = estimate_band_bits(cq.q.data(), s0, s1, c0);
                uint32_t b1 = estimate_band_bits(cq.q.data(), s0, s1, c1);
                if (b0 <= b1) { cb = c0; best_bits = b0; }
                else          { cb = c1; best_bits = b1; }
            };
            if (max_q <= 1)       try_pair(1, 2);
            else if (max_q <= 2)  try_pair(3, 4);
            else if (max_q <= 4)  try_pair(5, 6);
            else if (max_q <= 7)  try_pair(7, 8);
            else if (max_q <= 12) try_pair(9, 10);
            else { cb = 11; best_bits = estimate_band_bits(cq.q.data(), s0, s1, 11); }

            cq.cb[b] = cb;
            cq.sf[b] = sf_val;
            if (first_nz) {
                cq.global_gain = sf_val;
                first_nz = false;
            } else {
                cq.est_bits += enc_detail::aac_enc::sf_code(sf_val - prev_sf).len;
            }
            prev_sf = sf_val;
            cq.max_sfb = static_cast<uint8_t>(b + 1u);
            cq.est_bits += best_bits + 9u;
        }
    }

    static void write_ics_info(enc_detail::BitWriter& bw, uint8_t max_sfb) {
        bw.write_bit(0u);        // ics_reserved_bit = 0
        bw.write_bits(0u, 2u);   // window_sequence = ONLY_LONG_SEQUENCE (0)
        bw.write_bit(0u);        // window_shape = SINE (0)
        bw.write_bits(max_sfb, 6u);
        bw.write_bit(0u);        // predictor_data_present = 0 (AAC-LC)
    }

    void write_ics(enc_detail::BitWriter& bw, bool common_win, uint8_t max_sfb, const ChannelQuant& cq) const {
        bw.write_bits(static_cast<uint32_t>(std::clamp(cq.global_gain, 0, 255)), 8u);
        if (!common_win) write_ics_info(bw, max_sfb);

        // 1. Section data (run-length encoded codebook runs, 5-bit section length for long windows)
        uint8_t b = 0;
        while (b < max_sfb) {
            uint8_t cb = cq.cb[b];
            uint32_t run = 1;
            while (b + run < max_sfb && cq.cb[b + run] == cb) ++run;
            bw.write_bits(cb, 4u);
            uint32_t rem = run;
            while (rem >= 31u) {
                bw.write_bits(31u, 5u);
                rem -= 31u;
            }
            bw.write_bits(rem, 5u);
            b = static_cast<uint8_t>(b + run);
        }

        // 2. Scale factor data (exact ISO/IEC 14496-3 Table 4.A.1)
        int cur_sf = cq.global_gain;
        for (uint8_t sfb = 0; sfb < max_sfb; ++sfb) {
            if (cq.cb[sfb] == 0) continue;
            int delta = std::clamp(cq.sf[sfb] - cur_sf, -60, 60);
            const auto sc = enc_detail::aac_enc::sf_code(delta);
            bw.write_bits(sc.code, sc.len);
            cur_sf += delta;
        }

        // 3. Optional tools: pulse=0, tns=0, gain_control=0
        bw.write_bit(0u); // pulse_data_present
        bw.write_bit(0u); // tns_data_present
        bw.write_bit(0u); // gain_control_data_present

        // 4. Spectral data (exact ISO/IEC 14496-3 Table 4.A.2..4.A.12)
        for (uint8_t sfb = 0; sfb < max_sfb; ++sfb) {
            const uint8_t cb = cq.cb[sfb];
            if (cb == 0) continue;
            const auto vw = enc_detail::aac_enc::get_cb_view(cb);
            const uint16_t s0 = sfb_.offsets[sfb], s1 = sfb_.offsets[sfb + 1];

            if (cb == 1 || cb == 2) {
                for (uint16_t k = s0; k + 4 <= s1; k += 4) {
                    int idx = (cq.q[k] + 1) * 27 + (cq.q[k + 1] + 1) * 9 + (cq.q[k + 2] + 1) * 3 + (cq.q[k + 3] + 1);
                    bw.write_bits(vw.codes[idx], vw.lens[idx]);
                }
            } else if (cb == 3 || cb == 4) {
                for (uint16_t k = s0; k + 4 <= s1; k += 4) {
                    int a = std::abs(cq.q[k]), b1 = std::abs(cq.q[k + 1]),
                        c1 = std::abs(cq.q[k + 2]), d = std::abs(cq.q[k + 3]);
                    int idx = a * 27 + b1 * 9 + c1 * 3 + d;
                    bw.write_bits(vw.codes[idx], vw.lens[idx]);
                    for (int j = 0; j < 4; ++j) {
                        if (cq.q[k + j] != 0) bw.write_bit(cq.q[k + j] < 0 ? 1u : 0u);
                    }
                }
            } else if (cb == 5 || cb == 6) {
                for (uint16_t k = s0; k + 2 <= s1; k += 2) {
                    int idx = (cq.q[k] + 4) * 9 + (cq.q[k + 1] + 4);
                    bw.write_bits(vw.codes[idx], vw.lens[idx]);
                }
            } else if (cb == 7 || cb == 8) {
                for (uint16_t k = s0; k + 2 <= s1; k += 2) {
                    int a = std::abs(cq.q[k]), b1 = std::abs(cq.q[k + 1]);
                    int idx = a * 8 + b1;
                    bw.write_bits(vw.codes[idx], vw.lens[idx]);
                    if (a != 0) bw.write_bit(cq.q[k] < 0 ? 1u : 0u);
                    if (b1 != 0) bw.write_bit(cq.q[k + 1] < 0 ? 1u : 0u);
                }
            } else if (cb == 9 || cb == 10) {
                for (uint16_t k = s0; k + 2 <= s1; k += 2) {
                    int a = std::abs(cq.q[k]), b1 = std::abs(cq.q[k + 1]);
                    int idx = a * 13 + b1;
                    bw.write_bits(vw.codes[idx], vw.lens[idx]);
                    if (a != 0) bw.write_bit(cq.q[k] < 0 ? 1u : 0u);
                    if (b1 != 0) bw.write_bit(cq.q[k + 1] < 0 ? 1u : 0u);
                }
            } else { // CB11 with escape
                for (uint16_t k = s0; k + 2 <= s1; k += 2) {
                    int a = std::abs(cq.q[k]), b1 = std::abs(cq.q[k + 1]);
                    int ca = std::min(a, 16), cbv = std::min(b1, 16);
                    int idx = ca * 17 + cbv;
                    bw.write_bits(vw.codes[idx], vw.lens[idx]);
                    if (a != 0) bw.write_bit(cq.q[k] < 0 ? 1u : 0u);
                    if (b1 != 0) bw.write_bit(cq.q[k + 1] < 0 ? 1u : 0u);
                    auto write_esc = [&](int mag) {
                        if (mag < 16) return;
                        unsigned nbits = 4;
                        while (nbits < 13 && (1 << (nbits + 1)) <= mag) ++nbits;
                        for (unsigned i = 4; i < nbits; ++i) bw.write_bit(1u);
                        bw.write_bit(0u);
                        bw.write_bits(static_cast<uint32_t>(mag - (1 << nbits)), nbits);
                    };
                    write_esc(a);
                    write_esc(b1);
                }
            }
        }
    }

    AudioEncoderConfig cfg_{};
    bool opened_ = false;
    uint8_t sr_idx_ = 3;
    enc_detail::aac_enc::SfbTable sfb_{};
    std::vector<uint8_t> asc_;
    std::array<std::array<float, 1024>, 2> hist_{};
};

// ============================================================================
// 3. Real-Time RFC 6716 Opus CELT Fullband 48 kHz 20 ms Audio Encoder
// ============================================================================
class OpusAudioEncoder {
public:
    static constexpr uint32_t kFrameSamples = 960; // 20 ms at 48 kHz
    static constexpr uint16_t kPreSkip = 312;      // Standard CELT 48 kHz lookahead

    bool open(const AudioEncoderConfig& cfg) {
        if (cfg.channels < 1 || cfg.channels > 2) return false;
        cfg_ = cfg;
        cfg_.sample_rate = 48000;
        if (cfg_.bitrate_kbps < 16) cfg_.bitrate_kbps = 64;
        if (cfg_.bitrate_kbps > 510) cfg_.bitrate_kbps = 510;

        // Build exact 19-byte RFC 7845 OpusHead extradata
        opus_head_.assign(19, 0);
        std::memcpy(opus_head_.data(), "OpusHead", 8);
        opus_head_[8] = 1u;                                         // Version 1
        opus_head_[9] = static_cast<uint8_t>(cfg_.channels);        // Channel count
        abi::wr_le16(opus_head_.data() + 10, kPreSkip);             // Pre-skip (LE16)
        abi::wr_le32(opus_head_.data() + 12, 48000u);               // Input sample rate (LE32)
        abi::wr_le16(opus_head_.data() + 16, 0u);                   // Output gain (LE16)
        opus_head_[18] = 0u;                                        // Channel mapping family 0

        reset();
        opened_ = true;
        return true;
    }

    void reset() {
        for (auto& ov : overlap_) ov.fill(0.0f);
        for (auto& pe : prev_energy_) pe.fill(0.0f);
        preemph_mem_[0] = preemph_mem_[1] = 0.0f;
        frame_idx_ = 0;
    }

    const AudioEncoderConfig& config() const { return cfg_; }
    const std::vector<uint8_t>& extradata() const { return opus_head_; } // 19-byte OpusHead

    // Encode 960 interleaved float32 [-1.0, 1.0] samples per channel (20 ms @ 48 kHz)
    bool encode(const float* interleaved_pcm, uint32_t frames, int64_t pts_us, Packet& out) {
        using namespace enc_detail::opus_enc;
        if (!opened_ || !interleaved_pcm || frames == 0) return false;
        const int C = static_cast<int>(cfg_.channels);
        constexpr int kLm = 3;
        constexpr int kEndBand = 21;
        constexpr int kBandScale = 8;

        // Compute target payload bytes for 20 ms frame (TOC byte + range-coded CELT frame)
        const size_t payload_bytes = std::clamp<size_t>(
            static_cast<size_t>((cfg_.bitrate_kbps * 20u) / 8u), 32u, 640u);

        // 1. Scale to RFC 6716 CELT domain (32768), pre-emphasis, centered 120-sample overlap window, 960-pt MDCT
        std::array<std::array<float, 960>, 2> spec{};
        const auto& win = celt_overlap_window();
        float max_abs = 0.0f;

        for (int c = 0; c < C; ++c) {
            std::array<float, 960> pre{};
            float mem = preemph_mem_[c];
            for (uint32_t i = 0; i < 960; ++i) {
                float x = (i < frames) ? std::clamp(interleaved_pcm[i * cfg_.channels + c], -1.0f, 1.0f) : 0.0f;
                if (std::fabs(x) > max_abs) max_abs = std::fabs(x);
                float xs = x * kCeltSigScale;
                pre[i] = xs - kPreemphCoeff * mem;
                mem = xs;
            }
            preemph_mem_[c] = mem;

            // Centered 2*960 buffer matching RFC 6716 §4.3.5 (rise_off = 420, flat_off = 540, fall_off = 1380)
            std::array<float, 1920> td{};
            for (size_t i = 0; i < 120; ++i) td[420 + i] = overlap_[c][i] * win[i];
            for (size_t i = 0; i < 840; ++i) td[540 + i] = pre[i];
            for (size_t i = 0; i < 120; ++i) td[1380 + i] = pre[840 + i] * win[120 + i];
            for (size_t i = 0; i < 120; ++i) overlap_[c][i] = pre[840 + i];

            celt_mdct_960(td.data(), spec[c].data());
        }

        // Exact RFC 6716 §3.1 TOC byte: cfg=31 (CELT-only FB 20ms), code=0 (1 frame)
        // Stereo = 0xFC, Mono = 0xF8
        const uint8_t toc = (C == 2) ? 0xFCu : 0xF8u;

        out.stream_index = 0;
        out.pts_us = pts_us;
        out.dts_us = pts_us;
        out.duration_us = 20000;
        out.keyframe = true;

        // Silence frame shortcut (RFC 6716 §4.3.1)
        if (max_abs < 1e-6f) {
            out.data.assign(3, 0);
            out.data[0] = toc;
            RangeEncoder re(out.data.data() + 1, 2);
            re.enc_bit_logp(1, 15u); // silence = 1
            re.done();
            for (int c = 0; c < C; ++c) prev_energy_[c].fill(-28.0f);
            ++frame_idx_;
            return true;
        }

        out.data.assign(1u + payload_bytes, 0);
        out.data[0] = toc;
        RangeEncoder re(out.data.data() + 1, payload_bytes);
        const int total_bits = re.total_bits_cap();

        // 1. Silence = 0
        re.enc_bit_logp(0, 15u);
        // 2. Postfilter = 0
        if (re.tell() + 16 <= total_bits) re.enc_bit_logp(0, 1u);
        // 3. Transient = 0
        if (re.tell() + 3 <= total_bits) re.enc_bit_logp(0, 3u);
        // 4. Intra energy flag (true on first frame or periodically every 50 frames)
        const bool intra = (frame_idx_ % 50 == 0);
        if (re.tell() + 3 <= total_bits) re.enc_bit_logp(intra ? 1 : 0, 3u);

        // Compute target log2 band energies relative to RFC 6716 kEMeans[b]
        std::array<std::array<float, 21>, 2> target_e{};
        std::array<std::array<float, 21>, 2> quant_e{};
        for (int c = 0; c < 2; ++c) { target_e[c].fill(-28.0f); quant_e[c].fill(-28.0f); }

        for (int c = 0; c < C; ++c) {
            for (int b = 0; b < kEndBand; ++b) {
                int b0 = kEband5ms[b] * kBandScale;
                int b1 = std::min(960, kEband5ms[b + 1] * kBandScale);
                float e2 = 0.0f;
                for (int k = b0; k < b1; ++k) e2 += spec[c][k] * spec[c][k];
                float log_e = 0.5f * std::log2(std::max(e2, 1e-12f)) - kEMeans[b];
                target_e[c][b] = std::clamp(log_e, -28.0f, 32.0f);
            }
        }

        // 5. Exact RFC 6716 §4.3.2.1 Coarse Energy Encoding (band-outer, channel-inner!)
        const float alpha = intra ? 0.0f : kAlphaLm3;
        const float beta  = intra ? kBetaIntra : kBetaLm3;
        float prev_band[2] = {0.0f, 0.0f};

        for (int b = 0; b < kEndBand; ++b) {
            for (int c = 0; c < C; ++c) {
                float old_e = std::max(-9.0f, prev_energy_[c][b]);
                float pred = alpha * old_e + prev_band[c];
                int qi = std::clamp(static_cast<int>(std::round(target_e[c][b] - pred)), -48, 48);
                int rem = total_bits - re.tell();
                if (rem >= 15) {
                    uint32_t p0 = kProbModelLm3[intra ? 1 : 0][2 * b];
                    int decay = static_cast<int>(kProbModelLm3[intra ? 1 : 0][2 * b + 1]) << 6;
                    qi = re.enc_laplace(qi, p0 << 7u, decay);
                } else if (rem >= 2) {
                    qi = std::clamp(qi, -1, 1);
                    int s = (qi == 0) ? 0 : ((qi < 0) ? 1 : 2);
                    re.enc_icdf(s, kSmallEnergyIcdf, 2u);
                } else if (rem >= 1) {
                    int bit = (qi < 0) ? 1 : 0;
                    re.enc_bit_logp(bit, 1u);
                    qi = -bit;
                } else {
                    qi = -1;
                }
                quant_e[c][b] = std::min(pred + static_cast<float>(qi), 32.0f);
                prev_band[c] = prev_band[c] + (1.0f - beta) * static_cast<float>(qi);
            }
        }

        // 6. Time-Frequency (TF) Resolution: unchanged (all 0s -> tf_res = 0)
        {
            int logp = 4;
            for (int b = 0; b < kEndBand; ++b) {
                if (re.tell() + logp <= total_bits) re.enc_bit_logp(0, static_cast<unsigned>(logp));
                logp = 5;
            }
            // For LM=3, transient=0, tf_changed=0: kTfSelectTable[3][0] == 0 == kTfSelectTable[3][2],
            // so tf_select bit is NOT coded!
        }

        // 7. Spread = 0 (SPREAD_NONE -> no Givens rotation needed)
        if (re.tell() + 5 <= total_bits) re.enc_icdf(0, kSpreadIcdf, 5u);

        // 8. Per-Band Caps & Dynalloc (all 0 boosts)
        int cap[21]{};
        int offsets[21]{};
        for (int b = 0; b < kEndBand; ++b) {
            int bw = static_cast<int>(kEband5ms[b + 1] - kEband5ms[b]) << kLm;
            cap[b] = ((static_cast<int>(kCacheCapsLm3[C - 1][b]) + 64) * C * bw) >> 2;
        }
        {
            int total_q3 = total_bits << kBitRes;
            int tell_q3 = re.tell_frac();
            for (int b = 0; b < kEndBand; ++b) {
                if (tell_q3 + (6 << kBitRes) < total_q3 && 0 < cap[b]) {
                    re.enc_bit_logp(0, 6u);
                    tell_q3 = re.tell_frac();
                }
            }
        }

        // 9. Allocation Trim = 5 (neutral)
        constexpr int kAllocTrim = 5;
        if (re.tell_frac() + (6 << kBitRes) <= (total_bits << kBitRes)) {
            re.enc_icdf(kAllocTrim, kTrimIcdf, 7u);
        }

        // 10. Exact RFC 6716 §4.3.3 Bit Allocation (exact mirror of decoder's compute_allocation)
        int total_q3 = ((total_bits << kBitRes) - re.tell_frac()) - 1;
        if (total_q3 < 0) total_q3 = 0;

        int skip_rsv = (total_q3 >= (1 << kBitRes)) ? (1 << kBitRes) : 0;
        total_q3 -= skip_rsv;

        int intensity_rsv = 0;
        int dual_stereo_rsv = 0;
        if (C == 2) {
            intensity_rsv = static_cast<int>(kLog2FracTable[kEndBand]);
            if (intensity_rsv > total_q3) {
                intensity_rsv = 0;
            } else {
                total_q3 -= intensity_rsv;
                if (total_q3 >= (1 << kBitRes)) {
                    dual_stereo_rsv = (1 << kBitRes);
                    total_q3 -= dual_stereo_rsv;
                }
            }
        }

        std::array<int, 21> thresh{};
        std::array<int, 21> trim_offset{};
        for (int j = 0; j < kEndBand; ++j) {
            int bw5 = static_cast<int>(kEband5ms[j + 1] - kEband5ms[j]);
            int N_b = bw5 << kLm;
            thresh[static_cast<size_t>(j)] = std::max(C << kBitRes, (3 * N_b << kBitRes) >> 4);
            trim_offset[static_cast<size_t>(j)] =
                (C * bw5 * (kAllocTrim - 5 - kLm) * (kEndBand - j - 1) * (1 << (kLm + kBitRes))) >> 6;
            if (N_b == 1) trim_offset[static_cast<size_t>(j)] -= (C << kBitRes);
        }

        std::array<int, 21> bits1{}, bits2{};
        int lo = 1, hi = 11;
        while (hi - lo != 1) {
            int mid = (lo + hi) >> 1;
            int psum = 0, done = 0;
            for (int j = kEndBand; j-- > 0;) {
                int bw5 = static_cast<int>(kEband5ms[j + 1] - kEband5ms[j]);
                int b1 = (C * bw5 * static_cast<int>(kBandAlloc[mid][j]) << kLm) >> 2;
                if (b1 > 0) b1 = std::max(0, b1 + trim_offset[static_cast<size_t>(j)]);
                b1 += offsets[j];
                if (b1 >= thresh[static_cast<size_t>(j)] || done) {
                    done = 1;
                    psum += std::min(b1, cap[j]);
                } else if (b1 >= (C << kBitRes)) {
                    psum += (C << kBitRes);
                }
            }
            if (psum > total_q3) hi = mid; else lo = mid;
        }
        --lo;

        for (int j = 0; j < kEndBand; ++j) {
            int bw5 = static_cast<int>(kEband5ms[j + 1] - kEband5ms[j]);
            int b1 = (C * bw5 * static_cast<int>(kBandAlloc[lo][j]) << kLm) >> 2;
            int b2 = (lo + 1 < 11) ? ((C * bw5 * static_cast<int>(kBandAlloc[lo + 1][j]) << kLm) >> 2) : cap[j];
            if (b1 > 0) b1 = std::max(0, b1 + trim_offset[static_cast<size_t>(j)]);
            if (b2 > 0) b2 = std::max(0, b2 + trim_offset[static_cast<size_t>(j)]);
            bits1[static_cast<size_t>(j)] = b1;
            bits2[static_cast<size_t>(j)] = std::max(0, b2 - b1);
        }

        int ilo = 0, ihi = 1 << kAllocSteps;
        for (int step = 0; step < kAllocSteps; ++step) {
            int mid = (ilo + ihi) >> 1;
            int psum = 0, done = 0;
            for (int j = kEndBand; j-- > 0;) {
                int tmp = bits1[static_cast<size_t>(j)] + ((mid * bits2[static_cast<size_t>(j)]) >> kAllocSteps);
                if (tmp < thresh[static_cast<size_t>(j)] && !done) {
                    tmp = (tmp >= (C << kBitRes)) ? (C << kBitRes) : 0;
                } else {
                    done = 1;
                }
                if (tmp > 0) psum += std::min(tmp, cap[j]);
            }
            if (psum > total_q3) ihi = mid; else ilo = mid;
        }

        std::array<int, 21> bits{};
        int psum = 0, done_flag = 0;
        for (int j = kEndBand; j-- > 0;) {
            int tmp = bits1[static_cast<size_t>(j)] + ((ilo * bits2[static_cast<size_t>(j)]) >> kAllocSteps);
            if (tmp < thresh[static_cast<size_t>(j)] && !done_flag) {
                tmp = (tmp >= (C << kBitRes)) ? (C << kBitRes) : 0;
            } else {
                done_flag = 1;
            }
            bits[static_cast<size_t>(j)] = (tmp > 0) ? std::min(tmp, cap[j]) : 0;
            psum += bits[static_cast<size_t>(j)];
        }

        // Band-skipping decision loop (code all bands that meet threshold)
        const int alloc_floor = C << kBitRes;
        int coded_bands = kEndBand;
        for (; ; --coded_bands) {
            int j = coded_bands - 1;
            if (j <= 0) {
                total_q3 += skip_rsv;
                break;
            }
            int left = total_q3 - psum;
            int coded_bins = static_cast<int>(kEband5ms[coded_bands]) << kLm;
            int percoeff = (coded_bins > 0) ? (left / coded_bins) : 0;
            left -= coded_bins * percoeff;
            int rem = std::max(left - (static_cast<int>(kEband5ms[j]) << kLm), 0);
            int bw = static_cast<int>(kEband5ms[j + 1] - kEband5ms[j]) << kLm;
            int band_bits = bits[static_cast<size_t>(j)] + percoeff * bw + rem;

            if (band_bits >= std::max(thresh[static_cast<size_t>(j)], alloc_floor + (1 << kBitRes))) {
                if (skip_rsv > 0) re.enc_bit_logp(1, 1u); // Stop skipping: code band j
                break;
            }
            psum -= bits[static_cast<size_t>(j)] + intensity_rsv;
            if (intensity_rsv > 0) intensity_rsv = static_cast<int>(kLog2FracTable[j]);
            psum += intensity_rsv;
            bits[static_cast<size_t>(j)] = (band_bits >= alloc_floor) ? alloc_floor : 0;
            if (bits[static_cast<size_t>(j)] > 0) psum += alloc_floor;
        }

        // Stereo intensity = coded_bands (no intensity stereo) + dual_stereo = 1 (independent L & R)
        int dual_stereo = 0;
        if (C == 2) {
            if (intensity_rsv > 0) {
                re.enc_uint(static_cast<uint32_t>(coded_bands), static_cast<uint32_t>(coded_bands + 1));
            }
            if (coded_bands <= 0) {
                total_q3 += dual_stereo_rsv;
            } else if (dual_stereo_rsv > 0) {
                dual_stereo = 1;
                re.enc_bit_logp(1, 1u);
            }
        }

        int left = total_q3 - psum;
        int coded_bins = (coded_bands > 0) ? (static_cast<int>(kEband5ms[coded_bands]) << kLm) : 0;
        if (coded_bins > 0) {
            int percoeff = left / coded_bins;
            left -= coded_bins * percoeff;
            for (int j = 0; j < coded_bands; ++j) {
                int bw = static_cast<int>(kEband5ms[j + 1] - kEband5ms[j]) << kLm;
                bits[static_cast<size_t>(j)] += percoeff * bw;
            }
            for (int j = 0; j < coded_bands; ++j) {
                int bw = static_cast<int>(kEband5ms[j + 1] - kEband5ms[j]) << kLm;
                int add = std::min(left, bw);
                bits[static_cast<size_t>(j)] += add;
                left -= add;
            }
        }

        std::array<int, 21> fine_quant{}, fine_priority{}, pulses{};
        int balance = 0;
        for (int j = 0; j < kEndBand; ++j) {
            int N_b = static_cast<int>(kEband5ms[j + 1] - kEband5ms[j]) << kLm;
            int den = C * N_b;
            int NClogN = den * (static_cast<int>(kLogN400[j]) + (kLm << kBitRes));
            int offset = (NClogN >> 1) - den * kFineOffset;
            if (N_b == 2) offset += (den << kBitRes) >> 2;
            if (bits[static_cast<size_t>(j)] + offset < (2 * den << kBitRes)) offset += NClogN >> 2;
            else if (bits[static_cast<size_t>(j)] + offset < (3 * den << kBitRes)) offset += NClogN >> 3;

            int eb = std::max(0, bits[static_cast<size_t>(j)] + offset + (den << (kBitRes - 1)));
            eb = (den > 0) ? ((eb / den) >> kBitRes) : 0;
            if (C * eb > (bits[static_cast<size_t>(j)] >> kBitRes)) eb = (bits[static_cast<size_t>(j)] >> kBitRes) / C;
            eb = std::min(eb, kMaxFineBits);
            int prio = (eb * (den << kBitRes) >= bits[static_cast<size_t>(j)] + offset) ? 1 : 0;
            int shape_bits = std::max(0, bits[static_cast<size_t>(j)] - ((C * eb) << kBitRes));

            if (j >= coded_bands) {
                eb = (bits[static_cast<size_t>(j)] >= alloc_floor) ? 1 : 0;
                prio = 1;
                shape_bits = 0;
            } else if (shape_bits < thresh[static_cast<size_t>(j)] && eb == 0) {
                balance += shape_bits;
                shape_bits = 0;
            }
            fine_quant[static_cast<size_t>(j)] = eb;
            fine_priority[static_cast<size_t>(j)] = prio;
            pulses[static_cast<size_t>(j)] = shape_bits;
        }
        balance += left;

        // 11. Fine Energy Encoding (RFC 6716 §4.3.2.2) at end of range coder
        for (int b = 0; b < kEndBand; ++b) {
            int fq = fine_quant[static_cast<size_t>(b)];
            if (fq <= 0) continue;
            float step = 1.0f / static_cast<float>(1 << fq);
            int max_q = (1 << fq) - 1;
            for (int c = 0; c < C; ++c) {
                float err = target_e[c][b] - quant_e[c][b];
                int q2 = std::clamp(static_cast<int>(std::floor((err + 0.5f) * static_cast<float>(1 << fq))), 0, max_q);
                re.enc_bits(static_cast<uint32_t>(q2), static_cast<unsigned>(fq));
                quant_e[c][b] += (static_cast<float>(q2) + 0.5f) * step - 0.5f;
            }
        }

        // 12. PVQ Spectral Shape Encoding (exact mirror of decoder's band loop)
        for (int b = 0; b < kEndBand; ++b) {
            int bin0 = static_cast<int>(kEband5ms[b]) * kBandScale;
            int bin1 = std::min(960, static_cast<int>(kEband5ms[b + 1]) * kBandScale);
            int bw = bin1 - bin0;
            if (bw <= 0) continue;

            int rem_bands = std::max(1, kEndBand - b);
            int tell_before = re.tell_frac();
            int excess = std::clamp(balance / std::min(3, rem_bands), -pulses[static_cast<size_t>(b)],
                                    std::max(0, re.frac_bits_remaining()));
            int band_bits = std::max(0, pulses[static_cast<size_t>(b)] + excess);
            int target_bits = std::min(band_bits, std::max(0, re.frac_bits_remaining()));

            if (C == 1) {
                encode_band_partition(re, spec[0].data() + bin0, bw, target_bits, kLm);
            } else if (dual_stereo) {
                int bl = target_bits >> 1;
                int br = target_bits - bl;
                encode_band_partition(re, spec[0].data() + bin0, bw, bl, kLm);
                encode_band_partition(re, spec[1].data() + bin0, bw, br, kLm);
            } else {
                // Fallback when dual_stereo_rsv == 0 (ultra-low bitrate): mid-only itheta = 0
                encode_band_partition(re, spec[0].data() + bin0, bw, target_bits, kLm);
            }
            int actual_used = re.tell_frac() - tell_before;
            balance += pulses[static_cast<size_t>(b)] - actual_used;
        }

        // 13. Final Energy Refinement (RFC 6716 §4.3.2.3): prio 0 first, then prio 1
        for (int prio = 0; prio < 2; ++prio) {
            for (int b = 0; b < kEndBand; ++b) {
                int fq = fine_quant[static_cast<size_t>(b)];
                if (fq >= kMaxFineBits || fine_priority[static_cast<size_t>(b)] != prio) continue;
                if (total_bits - re.tell() < C) break;
                float step = 0.5f / static_cast<float>(1 << (fq + 1));
                for (int c = 0; c < C; ++c) {
                    uint32_t q2 = (target_e[c][b] >= quant_e[c][b]) ? 1u : 0u;
                    re.enc_bits(q2, 1u);
                    quant_e[c][b] += q2 ? step : -step;
                }
            }
        }

        for (int c = 0; c < C; ++c)
            for (int b = 0; b < kEndBand; ++b)
                prev_energy_[c][b] = std::clamp(quant_e[c][b], -28.0f, 32.0f);

        re.done();
        ++frame_idx_;
        return true;
    }

private:
    AudioEncoderConfig cfg_{};
    bool opened_ = false;
    std::vector<uint8_t> opus_head_;
    std::array<std::array<float, 120>, 2> overlap_{};
    std::array<std::array<float, 21>, 2> prev_energy_{};
    float preemph_mem_[2] = {0.0f, 0.0f};
    uint64_t frame_idx_ = 0;
};

// ============================================================================
// 4. Lightweight Real-Time Baseline MJPEG Video Encoder
// ============================================================================
class MjpegVideoEncoder {
public:
    bool open(const VideoEncoderConfig& cfg, uint8_t quality = 75) {
        if (cfg.width == 0 || cfg.height == 0 || cfg.width > 8192 || cfg.height > 8192) return false;
        cfg_ = cfg;
        if (cfg_.fps == 0) cfg_.fps = 30;
        quality_ = std::clamp<uint8_t>(quality, 1, 100);
        build_quant_tables();
        build_huff_tables();
        opened_ = true;
        return true;
    }

    bool encode_rgba(const uint8_t* rgba, uint32_t stride_bytes, int64_t pts_us, Packet& out) const {
        if (!opened_ || !rgba) return false;
        if (stride_bytes == 0) stride_bytes = cfg_.width * 4u;

        std::vector<uint8_t> jpg;
        jpg.reserve(static_cast<size_t>(cfg_.width) * cfg_.height / 2u + 1024u);

        auto put16 = [&](uint16_t v) {
            jpg.push_back(static_cast<uint8_t>(v >> 8));
            jpg.push_back(static_cast<uint8_t>(v & 0xFFu));
        };

        // SOI
        jpg.push_back(0xFF); jpg.push_back(0xD8);
        // APP0 JFIF
        static constexpr uint8_t kApp0[18] = {
            0xFF,0xE0, 0x00,0x10, 'J','F','I','F',0, 1,1, 0, 0,1, 0,1, 0,0
        };
        jpg.insert(jpg.end(), kApp0, kApp0 + 18);

        // DQT (Y table 0, C table 1)
        jpg.push_back(0xFF); jpg.push_back(0xDB); put16(67); jpg.push_back(0x00);
        for (int i = 0; i < 64; ++i) jpg.push_back(qy_[kZigzag8x8[i]]);
        jpg.push_back(0xFF); jpg.push_back(0xDB); put16(67); jpg.push_back(0x01);
        for (int i = 0; i < 64; ++i) jpg.push_back(qc_[kZigzag8x8[i]]);

        // SOF0 (Baseline DCT, 8-bit, YCbCr 4:4:4 for minimal complexity & sharp text/UI)
        jpg.push_back(0xFF); jpg.push_back(0xC0); put16(17);
        jpg.push_back(8);
        put16(static_cast<uint16_t>(cfg_.height));
        put16(static_cast<uint16_t>(cfg_.width));
        jpg.push_back(3);
        jpg.push_back(1); jpg.push_back(0x11); jpg.push_back(0);
        jpg.push_back(2); jpg.push_back(0x11); jpg.push_back(1);
        jpg.push_back(3); jpg.push_back(0x11); jpg.push_back(1);

        // DHT (standard Annex K DC0, AC0, DC1, AC1)
        auto emit_dht = [&](uint8_t tc_th, const uint8_t bits[16], const uint8_t* vals, size_t nv) {
            jpg.push_back(0xFF); jpg.push_back(0xC4);
            put16(static_cast<uint16_t>(19u + nv));
            jpg.push_back(tc_th);
            jpg.insert(jpg.end(), bits, bits + 16);
            jpg.insert(jpg.end(), vals, vals + nv);
        };
        emit_dht(0x00, kDcLumBits, kDcLumVal, sizeof(kDcLumVal));
        emit_dht(0x10, kAcLumBits, kAcLumVal, sizeof(kAcLumVal));
        emit_dht(0x01, kDcChrBits, kDcChrVal, sizeof(kDcChrVal));
        emit_dht(0x11, kAcChrBits, kAcChrVal, sizeof(kAcChrVal));

        // SOS
        static constexpr uint8_t kSos[14] = {
            0xFF,0xDA, 0x00,0x0C, 3, 1,0x00, 2,0x11, 3,0x11, 0,63,0
        };
        jpg.insert(jpg.end(), kSos, kSos + 14);

        enc_detail::BitWriter bw;
        bw.reserve(static_cast<size_t>(cfg_.width) * cfg_.height / 3u + 256u);
        int prev_dc[3] = {0, 0, 0};

        for (uint32_t by = 0; by < cfg_.height; by += 8u) {
            for (uint32_t bx = 0; bx < cfg_.width; bx += 8u) {
                float yb[64], cb[64], crb[64];
                for (uint32_t r = 0; r < 8u; ++r) {
                    const uint32_t sy = std::min(by + r, cfg_.height - 1u);
                    const uint8_t* row = rgba + static_cast<size_t>(sy) * stride_bytes;
                    for (uint32_t c = 0; c < 8u; ++c) {
                        const uint32_t sx = std::min(bx + c, cfg_.width - 1u);
                        const float R = static_cast<float>(row[sx * 4u + 0]);
                        const float G = static_cast<float>(row[sx * 4u + 1]);
                        const float B = static_cast<float>(row[sx * 4u + 2]);
                        yb[r * 8u + c]  =  0.299f * R + 0.587f * G + 0.114f * B - 128.0f;
                        cb[r * 8u + c]  = -0.168736f * R - 0.331264f * G + 0.5f * B;
                        crb[r * 8u + c] =  0.5f * R - 0.418688f * G - 0.081312f * B;
                    }
                }
                encode_8x8(bw, yb,  qy_, dc_lum_, ac_lum_, prev_dc[0]);
                encode_8x8(bw, cb,  qc_, dc_chr_, ac_chr_, prev_dc[1]);
                encode_8x8(bw, crb, qc_, dc_chr_, ac_chr_, prev_dc[2]);
            }
        }
        bw.flush_jpeg_ones();
        jpg.insert(jpg.end(), bw.bytes().begin(), bw.bytes().end());
        // EOI
        jpg.push_back(0xFF); jpg.push_back(0xD9);

        out.stream_index = 0;
        out.pts_us = pts_us;
        out.dts_us = pts_us;
        out.duration_us = static_cast<int64_t>(1000000LL / cfg_.fps);
        out.keyframe = true;
        out.data = std::move(jpg);
        return true;
    }

private:
    static constexpr uint8_t kZigzag8x8[64] = {
         0, 1, 8,16, 9, 2, 3,10, 17,24,32,25,18,11, 4, 5,
        12,19,26,33,40,48,41,34, 27,20,13, 6, 7,14,21,28,
        35,42,49,56,57,50,43,36, 29,22,15,23,30,37,44,51,
        58,59,52,45,38,31,39,46, 53,60,61,54,47,55,62,63
    };
    static constexpr uint8_t kStdLumQ[64] = {
        16,11,10,16,24,40,51,61, 12,12,14,19,26,58,60,55,
        14,13,16,24,40,57,69,56, 14,17,22,29,51,87,80,62,
        18,22,37,56,68,109,103,77, 24,35,55,64,81,104,113,92,
        49,64,78,87,103,121,120,101, 72,92,95,98,112,100,103,99
    };
    static constexpr uint8_t kStdChrQ[64] = {
        17,18,24,47,99,99,99,99, 18,21,26,66,99,99,99,99,
        24,26,56,99,99,99,99,99, 47,66,99,99,99,99,99,99,
        99,99,99,99,99,99,99,99, 99,99,99,99,99,99,99,99,
        99,99,99,99,99,99,99,99, 99,99,99,99,99,99,99,99
    };
    static constexpr uint8_t kDcLumBits[16] = {0,1,5,1,1,1,1,1,1,0,0,0,0,0,0,0};
    static constexpr uint8_t kDcLumVal[12]  = {0,1,2,3,4,5,6,7,8,9,10,11};
    static constexpr uint8_t kDcChrBits[16] = {0,3,1,1,1,1,1,1,1,1,1,0,0,0,0,0};
    static constexpr uint8_t kDcChrVal[12]  = {0,1,2,3,4,5,6,7,8,9,10,11};
    static constexpr uint8_t kAcLumBits[16] = {0,2,1,3,3,2,4,3,5,5,4,4,0,0,1,125};
    static constexpr uint8_t kAcLumVal[162] = {
        0x01,0x02,0x03,0x00,0x04,0x11,0x05,0x12,0x21,0x31,0x41,0x06,0x13,0x51,0x61,0x07,
        0x22,0x71,0x14,0x32,0x81,0x91,0xA1,0x08,0x23,0x42,0xB1,0xC1,0x15,0x52,0xD1,0xF0,
        0x24,0x33,0x62,0x72,0x82,0x09,0x0A,0x16,0x17,0x18,0x19,0x1A,0x25,0x26,0x27,0x28,
        0x29,0x2A,0x34,0x35,0x36,0x37,0x38,0x39,0x3A,0x43,0x44,0x45,0x46,0x47,0x48,0x49,
        0x4A,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5A,0x63,0x64,0x65,0x66,0x67,0x68,0x69,
        0x6A,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7A,0x83,0x84,0x85,0x86,0x87,0x88,0x89,
        0x8A,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9A,0xA2,0xA3,0xA4,0xA5,0xA6,0xA7,
        0xA8,0xA9,0xAA,0xB2,0xB3,0xB4,0xB5,0xB6,0xB7,0xB8,0xB9,0xBA,0xC2,0xC3,0xC4,0xC5,
        0xC6,0xC7,0xC8,0xC9,0xCA,0xD2,0xD3,0xD4,0xD5,0xD6,0xD7,0xD8,0xD9,0xDA,0xE1,0xE2,
        0xE3,0xE4,0xE5,0xE6,0xE7,0xE8,0xE9,0xEA,0xF1,0xF2,0xF3,0xF4,0xF5,0xF6,0xF7,0xF8,
        0xF9,0xFA
    };
    static constexpr uint8_t kAcChrBits[16] = {0,2,1,2,4,4,3,4,7,5,4,4,0,1,2,119};
    static constexpr uint8_t kAcChrVal[162] = {
        0x00,0x01,0x02,0x03,0x11,0x04,0x05,0x21,0x31,0x06,0x12,0x41,0x51,0x07,0x61,0x71,
        0x13,0x22,0x32,0x81,0x08,0x14,0x42,0x91,0xA1,0xB1,0xC1,0x09,0x23,0x33,0x52,0xF0,
        0x15,0x62,0x72,0xD1,0x0A,0x16,0x24,0x34,0xE1,0x25,0xF1,0x17,0x18,0x19,0x1A,0x26,
        0x27,0x28,0x29,0x2A,0x35,0x36,0x37,0x38,0x39,0x3A,0x43,0x44,0x45,0x46,0x47,0x48,
        0x49,0x4A,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5A,0x63,0x64,0x65,0x66,0x67,0x68,
        0x69,0x6A,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7A,0x82,0x83,0x84,0x85,0x86,0x87,
        0x88,0x89,0x8A,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9A,0xA2,0xA3,0xA4,0xA5,
        0xA6,0xA7,0xA8,0xA9,0xAA,0xB2,0xB3,0xB4,0xB5,0xB6,0xB7,0xB8,0xB9,0xBA,0xC2,0xC3,
        0xC4,0xC5,0xC6,0xC7,0xC8,0xC9,0xCA,0xD2,0xD3,0xD4,0xD5,0xD6,0xD7,0xD8,0xD9,0xDA,
        0xE2,0xE3,0xE4,0xE5,0xE6,0xE7,0xE8,0xE9,0xEA,0xF2,0xF3,0xF4,0xF5,0xF6,0xF7,0xF8,
        0xF9,0xFA
    };

    void build_quant_tables() {
        int scale = (quality_ < 50) ? (5000 / quality_) : (200 - 2 * quality_);
        for (int i = 0; i < 64; ++i) {
            int yv = (kStdLumQ[i] * scale + 50) / 100;
            int cv = (kStdChrQ[i] * scale + 50) / 100;
            qy_[i] = static_cast<uint8_t>(std::clamp(yv, 1, 255));
            qc_[i] = static_cast<uint8_t>(std::clamp(cv, 1, 255));
        }
    }

    static void fill_huff(const uint8_t bits[16], const uint8_t* vals, enc_detail::VlcCode out[256]) {
        for (int i = 0; i < 256; ++i) out[i] = {0, 0};
        uint32_t code = 0;
        size_t idx = 0;
        for (uint8_t l = 1; l <= 16; ++l) {
            for (uint8_t k = 0; k < bits[l - 1]; ++k) {
                out[vals[idx++]] = {static_cast<uint16_t>(code), l};
                ++code;
            }
            code <<= 1;
        }
    }

    void build_huff_tables() {
        fill_huff(kDcLumBits, kDcLumVal, dc_lum_);
        fill_huff(kAcLumBits, kAcLumVal, ac_lum_);
        fill_huff(kDcChrBits, kDcChrVal, dc_chr_);
        fill_huff(kAcChrBits, kAcChrVal, ac_chr_);
    }

    static void dct8x8(const float in[64], float out[64]) {
        static float cos_t[8][8];
        static bool init = false;
        if (!init) {
            for (int u = 0; u < 8; ++u) {
                float au = (u == 0) ? (1.0f / std::sqrt(8.0f)) : 0.5f;
                for (int x = 0; x < 8; ++x)
                    cos_t[u][x] = au * std::cos((2.0f * static_cast<float>(x) + 1.0f) * static_cast<float>(u) * enc_detail::kPi / 16.0f);
            }
            init = true;
        }
        float tmp[64];
        for (int r = 0; r < 8; ++r) {
            for (int u = 0; u < 8; ++u) {
                float s = 0.0f;
                for (int x = 0; x < 8; ++x) s += in[r * 8 + x] * cos_t[u][x];
                tmp[r * 8 + u] = s;
            }
        }
        for (int u = 0; u < 8; ++u) {
            for (int v = 0; v < 8; ++v) {
                float s = 0.0f;
                for (int y = 0; y < 8; ++y) s += tmp[y * 8 + u] * cos_t[v][y];
                out[v * 8 + u] = s;
            }
        }
    }

    static unsigned bit_size(int v) {
        int a = std::abs(v);
        unsigned b = 0;
        while (a > 0) { a >>= 1; ++b; }
        return b;
    }

    static void encode_8x8(enc_detail::BitWriter& bw, const float blk[64], const uint8_t q[64],
                           const enc_detail::VlcCode dc_t[256], const enc_detail::VlcCode ac_t[256],
                           int& prev_dc) {
        float dct[64];
        dct8x8(blk, dct);
        int zz[64];
        for (int i = 0; i < 64; ++i) {
            int idx = kZigzag8x8[i];
            zz[i] = static_cast<int>(std::round(dct[idx] / static_cast<float>(q[idx])));
        }
        // DC diff
        int diff = zz[0] - prev_dc;
        prev_dc = zz[0];
        unsigned s = bit_size(diff);
        bw.write_jpeg_bits(dc_t[s].code, dc_t[s].len);
        if (s > 0) {
            uint32_t bits = (diff > 0) ? static_cast<uint32_t>(diff)
                                       : static_cast<uint32_t>(diff + ((1 << s) - 1));
            bw.write_jpeg_bits(bits, s);
        }
        // AC RLE
        int last = 63;
        while (last > 0 && zz[last] == 0) --last;
        int zeros = 0;
        for (int i = 1; i <= last; ++i) {
            if (zz[i] == 0) {
                ++zeros;
            } else {
                while (zeros >= 16) {
                    bw.write_jpeg_bits(ac_t[0xF0].code, ac_t[0xF0].len); // ZRL
                    zeros -= 16;
                }
                unsigned sz = bit_size(zz[i]);
                uint8_t rs = static_cast<uint8_t>((zeros << 4) | sz);
                bw.write_jpeg_bits(ac_t[rs].code, ac_t[rs].len);
                uint32_t bits = (zz[i] > 0) ? static_cast<uint32_t>(zz[i])
                                            : static_cast<uint32_t>(zz[i] + ((1 << sz) - 1));
                bw.write_jpeg_bits(bits, sz);
                zeros = 0;
            }
        }
        if (last < 63) bw.write_jpeg_bits(ac_t[0x00].code, ac_t[0x00].len); // EOB
    }

    VideoEncoderConfig cfg_{};
    uint8_t quality_ = 75;
    bool opened_ = false;
    uint8_t qy_[64]{}, qc_[64]{};
    enc_detail::VlcCode dc_lum_[256]{}, ac_lum_[256]{};
    enc_detail::VlcCode dc_chr_[256]{}, ac_chr_[256]{};
};

} // namespace media
