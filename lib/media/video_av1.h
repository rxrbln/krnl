// Native AOMedia AV1 video decoder (OBU framing, full Sequence/Frame headers, Daala EC,
// persistent CDFs per 8-slot DPB, multi-tile groups, 64x64/128x128 extended partitions,
// 13 intra modes, single/compound inter MC, 4x4..32x32 inverse transforms, CDEF deringing)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "media/jit.h"
#include "media/types.h"
#include "media/video_vp9.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

namespace media {

namespace av1_detail {

// AV1 §4.10.5 LEB128 unsigned integer reader
inline bool read_leb128(const uint8_t* data, size_t len, size_t& pos, uint64_t& out) {
    out = 0;
    for (int i = 0; i < 8; ++i) {
        if (pos >= len) return false;
        uint8_t b = data[pos++];
        out |= static_cast<uint64_t>(b & 0x7Fu) << (i * 7);
        if ((b & 0x80u) == 0) return true;
    }
    return false;
}

inline int floor_log2_u32(uint32_t x) {
    int r = 0;
    while (x > 1u) { x >>= 1; ++r; }
    return r;
}

inline uint32_t tile_log2(uint32_t blk_size, uint32_t target) {
    uint32_t k = 0;
    while ((blk_size << k) < target) ++k;
    return k;
}

// Endian-safe n-byte (1..4) little-endian tile size reader
inline uint32_t read_le_n(const uint8_t* p, uint32_t nbytes) {
    uint32_t v = 0;
    for (uint32_t i = 0; i < nbytes && i < 4u; ++i) {
        v |= static_cast<uint32_t>(p[i]) << (i * 8u);
    }
    return v;
}

// AV1 §8.2 Exact 15-bit Multi-Symbol Arithmetic Range Decoder (Daala EC with ascending CDFs)
class SymbolDecoder {
public:
    SymbolDecoder(const uint8_t* data, size_t len) : data_(data), len_(len) {
        uint32_t buf = 0;
        for (int i = 0; i < 15; ++i) {
            buf = (buf << 1) | read_raw_bit();
        }
        rng_ = 32768u;
        val_ = 32767u ^ buf;
    }

    bool eof() const { return pos_ >= len_ && bits_left_ == 0; }

    // Decodes a symbol in [0, nsyms-1] from ascending AV1 CDF (cdf[nsyms-1] == 32768, cdf[nsyms] == count)
    int read_symbol(uint16_t* cdf, int nsyms, bool update_cdf = true) {
        if (nsyms <= 1) return 0;
        const uint32_t cur = rng_;
        uint32_t prev = cur;
        uint32_t v = cur;
        int sym = -1;
        do {
            ++sym;
            prev = v;
            if (sym + 1 < nsyms) {
                uint32_t f = (cdf[sym] <= 32768u) ? (32768u - static_cast<uint32_t>(cdf[sym])) : 0u;
                v = (((cur >> 8) * (f >> 6)) >> 1) + 4u * static_cast<uint32_t>(nsyms - 1 - sym);
            } else {
                v = 0;
            }
        } while (val_ < v && sym + 1 < nsyms);

        rng_ = (prev > v) ? (prev - v) : 1u;
        val_ = (val_ >= v) ? (val_ - v) : 0u;
        renorm();

        if (update_cdf) {
            uint16_t count = cdf[nsyms];
            int rate = 3 + (count > 15 ? 1 : 0) + (count > 31 ? 1 : 0) +
                       std::min(floor_log2_u32(static_cast<uint32_t>(nsyms)), 2);
            for (int i = 0; i < nsyms - 1; ++i) {
                int c = static_cast<int>(cdf[i]);
                if (i < sym) c -= c >> rate;
                else c += (32768 - c) >> rate;
                cdf[i] = static_cast<uint16_t>(std::clamp(c, 0, 32768));
            }
            if (count < 32) cdf[nsyms] = static_cast<uint16_t>(count + 1);
        }
        return sym;
    }

    // AV1 §8.2.5 equiprobable bit L(1)
    int read_bool() {
        const uint32_t v = ((rng_ >> 8) * (16384u >> 6)) >> 1;
        int bit = 0;
        if (val_ >= v) {
            bit = 0;
            rng_ = (rng_ > v) ? (rng_ - v) : 1u;
            val_ -= v;
        } else {
            bit = 1;
            rng_ = (v > 0) ? v : 1u;
        }
        renorm();
        return bit;
    }

    uint32_t read_lit(unsigned n) {
        uint32_t v = 0;
        for (unsigned i = 0; i < n; ++i) v = (v << 1) | static_cast<uint32_t>(read_bool());
        return v;
    }

    int32_t read_signed(unsigned n) {
        int32_t v = static_cast<int32_t>(read_lit(n));
        return read_bool() ? -v : v;
    }

    uint32_t read_golomb() {
        int x = 1;
        int len = 0;
        while (len < 20) {
            int b = read_bool();
            if (b != 0) break;
            ++len;
        }
        for (int i = 0; i < len; ++i) {
            x = (x << 1) | read_bool();
        }
        return static_cast<uint32_t>(x - 1);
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

    void renorm() {
        if (rng_ == 0) rng_ = 1;
        int bits = 15 - floor_log2_u32(rng_);
        if (bits <= 0) return;
        rng_ <<= bits;
        uint32_t nv = val_;
        for (int i = 0; i < bits; ++i) {
            uint32_t b = read_raw_bit();
            nv = ((nv << 1) | (b ^ 1u)) & 0x7FFFu;
        }
        val_ = nv;
    }

    const uint8_t* data_ = nullptr;
    size_t len_ = 0;
    size_t pos_ = 0;
    uint8_t cur_byte_ = 0;
    int bits_left_ = 0;
    uint32_t rng_ = 32768u;
    uint32_t val_ = 0;
};

// AV1 Intra Prediction Modes (13 modes)
enum Av1IntraMode : int {
    DC_PRED = 0, V_PRED = 1, H_PRED = 2, D45_PRED = 3, D135_PRED = 4,
    D113_PRED = 5, D157_PRED = 6, D203_PRED = 7, D67_PRED = 8,
    SMOOTH_PRED = 9, SMOOTH_V_PRED = 10, SMOOTH_H_PRED = 11, PAETH_PRED = 12
};

// AV1 Partition Types
enum Av1Partition : int {
    PART_NONE = 0, PART_HORZ = 1, PART_VERT = 2, PART_SPLIT = 3,
    PART_HORZ_A = 4, PART_HORZ_B = 5, PART_VERT_A = 6, PART_VERT_B = 7,
    PART_HORZ_4 = 8, PART_VERT_4 = 9
};

// AV1 §7.11.2.4 Directional Derivative Table (angles 3..87 -> tan/cot scaled by 64)
inline int dr_derivative(int angle) {
    static constexpr uint16_t kDr[90] = {
        0, 0, 0, 1023, 0, 0, 547, 0, 0, 372, 0, 0, 0, 0, 273, 0, 0, 215, 0, 0,
        178, 0, 0, 151, 0, 0, 132, 0, 0, 116, 0, 0, 102, 0, 0, 0, 90, 0, 0, 80,
        0, 0, 71, 0, 0, 64, 0, 0, 57, 0, 0, 51, 0, 0, 45, 0, 0, 0, 40, 0,
        0, 35, 0, 0, 31, 0, 0, 27, 0, 0, 23, 0, 0, 19, 0, 0, 15, 0, 0, 0,
        0, 11, 0, 0, 7, 0, 0, 3, 0, 0
    };
    int a = std::clamp(angle, 3, 87);
    if (kDr[a] != 0) return kDr[a];
    // Nearest defined entry for arbitrary angle_delta steps
    for (int d = 1; d < 6; ++d) {
        if (a - d >= 3 && kDr[a - d] != 0) return kDr[a - d];
        if (a + d <= 87 && kDr[a + d] != 0) return kDr[a + d];
    }
    return 64;
}

// AV1 §7.11.2.5 Smooth weight arrays for sizes 4, 8, 16, 32, 64
inline const uint8_t* smooth_weights(uint32_t n) {
    static constexpr uint8_t kW4[4] = { 255, 149, 85, 64 };
    static constexpr uint8_t kW8[8] = { 255, 197, 146, 105, 73, 50, 37, 32 };
    static constexpr uint8_t kW16[16] = {
        255, 225, 196, 170, 145, 123, 102, 84, 68, 54, 43, 33, 26, 20, 17, 16
    };
    static constexpr uint8_t kW32[32] = {
        255, 240, 225, 210, 196, 182, 169, 157, 145, 133, 122, 111, 101, 92, 83, 74,
        66, 59, 52, 45, 39, 34, 29, 25, 21, 17, 14, 12, 10, 9, 8, 8
    };
    static constexpr uint8_t kW64[64] = {
        255, 248, 240, 233, 225, 218, 210, 203, 196, 189, 182, 176, 169, 163, 157, 151,
        145, 139, 133, 127, 122, 116, 111, 106, 101, 96, 92, 87, 83, 78, 74, 70,
        66, 62, 59, 55, 52, 48, 45, 42, 39, 37, 34, 31, 29, 27, 25, 23,
        21, 19, 17, 16, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 4
    };
    if (n <= 4) return kW4;
    if (n <= 8) return kW8;
    if (n <= 16) return kW16;
    if (n <= 32) return kW32;
    return kW64;
}

// AV1 §7.11.2 All 13 Intra Prediction Modes (DC, V, H, D45, D135, D113, D157, D203, D67, SMOOTH*, PAETH)
inline void predict_intra_block(uint8_t* plane, uint32_t stride, uint32_t x0, uint32_t y0,
                                uint32_t bw, uint32_t bh, int mode,
                                uint32_t plane_w = 0, uint32_t plane_h = 0,
                                bool has_tr = true, bool has_bl = false, int angle_delta = 0) {
    if (bw == 0 || bh == 0 || bw > 64 || bh > 64) return;
    const bool has_l = x0 > 0;
    const bool has_t = y0 > 0;
    const ptrdiff_t s = static_cast<ptrdiff_t>(stride);
    uint8_t* dst = plane + static_cast<ptrdiff_t>(y0) * s + static_cast<ptrdiff_t>(x0);
    const uint32_t max_w = (plane_w > 0) ? plane_w : stride;
    const uint32_t max_h = (plane_h > 0) ? plane_h : (y0 + bh);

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

    // Build boundary reference arrays (AV1 §7.11.2.2)
    uint8_t above[140];
    uint8_t left[140];
    for (uint32_t x = 0; x < bw; ++x) {
        above[x] = has_t ? dst[-s + static_cast<ptrdiff_t>(x)] : (has_l ? dst[-1] : 127);
    }
    const uint32_t ext_top = bw + bh + 8;
    for (uint32_t x = bw; x < ext_top; ++x) {
        if (has_t && has_tr && (x0 + x) < max_w) {
            above[x] = dst[-s + static_cast<ptrdiff_t>(x)];
        } else {
            above[x] = above[bw - 1];
        }
    }
    for (uint32_t y = 0; y < bh; ++y) {
        left[y] = has_l ? dst[static_cast<ptrdiff_t>(y) * s - 1] : (has_t ? dst[-s] : 129);
    }
    const uint32_t ext_left = bh + bw + 8;
    for (uint32_t y = bh; y < ext_left; ++y) {
        if (has_l && has_bl && (y0 + y) < max_h) {
            left[y] = dst[static_cast<ptrdiff_t>(y) * s - 1];
        } else {
            left[y] = left[bh - 1];
        }
    }
    const uint8_t tl = (has_t && has_l) ? dst[-s - 1] : (has_t ? above[0] : (has_l ? left[0] : 128));

    if (mode == SMOOTH_PRED || mode == SMOOTH_V_PRED || mode == SMOOTH_H_PRED) {
        const uint8_t* wy = smooth_weights(bh);
        const uint8_t* wx = smooth_weights(bw);
        const int bot_l = static_cast<int>(left[bh - 1]);
        const int top_r = static_cast<int>(above[bw - 1]);
        for (uint32_t y = 0; y < bh; ++y) {
            uint8_t* row = dst + static_cast<ptrdiff_t>(y) * s;
            const int w_y = wy[y];
            const int lv = static_cast<int>(left[y]);
            for (uint32_t x = 0; x < bw; ++x) {
                const int w_x = wx[x];
                const int av = static_cast<int>(above[x]);
                if (mode == SMOOTH_V_PRED) {
                    row[x] = static_cast<uint8_t>((w_y * av + (256 - w_y) * bot_l + 128) >> 8);
                } else if (mode == SMOOTH_H_PRED) {
                    row[x] = static_cast<uint8_t>((w_x * lv + (256 - w_x) * top_r + 128) >> 8);
                } else {
                    int pred = w_y * av + (256 - w_y) * bot_l + w_x * lv + (256 - w_x) * top_r;
                    row[x] = static_cast<uint8_t>((pred + 256) >> 9);
                }
            }
        }
        return;
    }

    if (mode == PAETH_PRED) {
        const int tlv = static_cast<int>(tl);
        for (uint32_t y = 0; y < bh; ++y) {
            uint8_t* row = dst + static_cast<ptrdiff_t>(y) * s;
            const int lv = static_cast<int>(left[y]);
            for (uint32_t x = 0; x < bw; ++x) {
                const int av = static_cast<int>(above[x]);
                const int base = av + lv - tlv;
                const int pl = std::abs(base - lv);
                const int pt = std::abs(base - av);
                const int ptl = std::abs(base - tlv);
                if (pl <= pt && pl <= ptl) row[x] = static_cast<uint8_t>(lv);
                else if (pt <= ptl) row[x] = static_cast<uint8_t>(av);
                else row[x] = tl;
            }
        }
        return;
    }

    // Nominal angles for modes 1..8: V=90, H=180, D45=45, D135=135, D113=113, D157=157, D203=203, D67=67
    static constexpr int kNominalAngle[9] = { 0, 90, 180, 45, 135, 113, 157, 203, 67 };
    const int base_angle = (mode >= 1 && mode <= 8) ? kNominalAngle[mode] : 90;
    const int angle = std::clamp(base_angle + angle_delta * 3, 3, 267);

    if (angle == 90) {
        for (uint32_t y = 0; y < bh; ++y) std::memcpy(dst + static_cast<ptrdiff_t>(y) * s, above, bw);
        return;
    }
    if (angle == 180) {
        for (uint32_t y = 0; y < bh; ++y) std::memset(dst + static_cast<ptrdiff_t>(y) * s, left[y], bw);
        return;
    }

    // Unified AV1 3-Zone Directional Predictor (§7.11.2.4)
    if (angle < 90) {
        const int dx = dr_derivative(angle);
        const int max_base = static_cast<int>(bw + bh - 1);
        for (uint32_t y = 0; y < bh; ++y) {
            uint8_t* row = dst + static_cast<ptrdiff_t>(y) * s;
            const int x_pos = static_cast<int>(y + 1u) * dx;
            const int base_row = x_pos >> 6;
            const int shift = (x_pos >> 1) & 31;
            for (uint32_t x = 0; x < bw; ++x) {
                const int b = base_row + static_cast<int>(x);
                if (b < max_base) {
                    row[x] = static_cast<uint8_t>((above[b] * (32 - shift) + above[b + 1] * shift + 16) >> 5);
                } else {
                    row[x] = above[max_base];
                }
            }
        }
    } else if (angle > 180) {
        const int dy = dr_derivative(270 - angle);
        const int max_base = static_cast<int>(bw + bh - 1);
        for (uint32_t y = 0; y < bh; ++y) {
            uint8_t* row = dst + static_cast<ptrdiff_t>(y) * s;
            for (uint32_t x = 0; x < bw; ++x) {
                const int y_pos = static_cast<int>(x + 1u) * dy;
                const int b = (y_pos >> 6) + static_cast<int>(y);
                const int shift = (y_pos >> 1) & 31;
                if (b < max_base) {
                    row[x] = static_cast<uint8_t>((left[b] * (32 - shift) + left[b + 1] * shift + 16) >> 5);
                } else {
                    row[x] = left[max_base];
                }
            }
        }
    } else { // 90 < angle < 180 (Zone 2: D113, D135, D157)
        const int dx = dr_derivative(180 - angle);
        const int dy = dr_derivative(angle - 90);
        // Combined top buffer with index 0 = tl, 1..bw = above[0..bw-1]
        uint8_t abuf[140], lbuf[140];
        abuf[0] = tl;
        for (uint32_t i = 0; i < bw + bh; ++i) abuf[i + 1] = above[i];
        lbuf[0] = tl;
        for (uint32_t j = 0; j < bh + bw; ++j) lbuf[j + 1] = left[j];

        for (uint32_t y = 0; y < bh; ++y) {
            uint8_t* row = dst + static_cast<ptrdiff_t>(y) * s;
            for (uint32_t x = 0; x < bw; ++x) {
                const int x_pos = (static_cast<int>(x) << 6) - static_cast<int>(y + 1u) * dx;
                if (x_pos >= -64) {
                    const int b = (x_pos >> 6) + 1; // shifted by +1 for tl at index 0
                    const int shift = (x_pos >> 1) & 31;
                    const int bi = std::clamp(b, 0, static_cast<int>(bw + bh));
                    row[x] = static_cast<uint8_t>((abuf[bi] * (32 - shift) + abuf[bi + 1] * shift + 16) >> 5);
                } else {
                    const int y_pos = (static_cast<int>(y) << 6) - static_cast<int>(x + 1u) * dy;
                    const int b = (y_pos >> 6) + 1;
                    const int shift = (y_pos >> 1) & 31;
                    const int bi = std::clamp(b, 0, static_cast<int>(bh + bw));
                    row[x] = static_cast<uint8_t>((lbuf[bi] * (32 - shift) + lbuf[bi + 1] * shift + 16) >> 5);
                }
            }
        }
    }
}

// ============================================================================
// AV1 Persistent CDF Context (Partition, Intra/Inter Mode, Tx, Coeffs, MV)
// ============================================================================
template <size_t N>
inline void init_uniform_cdf(uint16_t (&cdf)[N], int nsyms, int first_bias = 0) {
    // Ascending CDF with cdf[nsyms-1] = 32768 and cdf[nsyms] = 0 (count)
    for (int i = 0; i < nsyms - 1; ++i) {
        int val = ((i + 1) * 32768) / nsyms;
        if (i == 0 && first_bias != 0) val = std::clamp(val + first_bias, 256, 32512);
        cdf[i] = static_cast<uint16_t>(val);
    }
    cdf[nsyms - 1] = 32768;
    if (static_cast<size_t>(nsyms) < N) cdf[nsyms] = 0;
}

struct Av1CdfContext {
    // 5 size levels (8x8, 16x16, 32x32, 64x64, 128x128) x 4 contexts = 20
    uint16_t partition_cdf[20][11]{};
    uint16_t kf_y_mode_cdf[13][13][14]{};
    uint16_t y_mode_cdf[4][14]{};
    uint16_t uv_mode_cdf[2][13][15]{};
    uint16_t angle_delta_cdf[8][8]{};
    uint16_t skip_cdf[3][3]{};
    uint16_t is_inter_cdf[4][3]{};
    uint16_t comp_mode_cdf[5][3]{};
    uint16_t single_ref_cdf[3][3][3]{};
    uint16_t comp_ref_cdf[3][3]{};
    uint16_t newmv_cdf[6][3]{};
    uint16_t zeromv_cdf[2][3]{};
    uint16_t refmv_cdf[6][3]{};
    uint16_t tx_size_8x8_cdf[2][3]{};
    uint16_t tx_size_16x16_cdf[2][4]{};
    uint16_t tx_size_32x32_cdf[2][5]{};
    uint16_t cdef_idx_cdf[9]{};

    // Coefficient CDFs
    uint16_t txb_skip_cdf[5][13][3]{};
    uint16_t eob_pt_16_cdf[2][2][6]{};
    uint16_t eob_pt_32_cdf[2][2][7]{};
    uint16_t eob_pt_64_cdf[2][2][8]{};
    uint16_t eob_pt_128_cdf[2][2][9]{};
    uint16_t eob_pt_256_cdf[2][2][10]{};
    uint16_t eob_pt_512_cdf[2][11]{};
    uint16_t eob_pt_1024_cdf[2][12]{};
    uint16_t eob_extra_cdf[5][2][9][3]{};
    uint16_t coeff_base_eob_cdf[5][2][4][4]{};
    uint16_t coeff_base_cdf[5][2][42][5]{};
    uint16_t coeff_br_cdf[5][2][21][5]{};
    uint16_t dc_sign_cdf[2][3][3]{};

    // MV CDFs
    uint16_t mv_joint_cdf[5]{};
    uint16_t mv_sign_cdf[2][3]{};
    uint16_t mv_class_cdf[2][12]{};
    uint16_t mv_class0_bit_cdf[2][3]{};
    uint16_t mv_bits_cdf[2][10][3]{};
    uint16_t mv_class0_fr_cdf[2][2][5]{};
    uint16_t mv_fr_cdf[2][5]{};
    uint16_t mv_class0_hp_cdf[2][3]{};
    uint16_t mv_hp_cdf[2][3]{};

    void init_non_coeff_cdfs() {
        for (int s = 0; s < 5; ++s) {
            const int nsyms = (s == 0) ? 4 : ((s == 4) ? 8 : 10);
            for (int c = 0; c < 4; ++c) {
                init_uniform_cdf(partition_cdf[s * 4 + c], nsyms, (s == 0) ? 8000 : -1500);
            }
        }
        for (int a = 0; a < 13; ++a)
            for (int l = 0; l < 13; ++l)
                init_uniform_cdf(kf_y_mode_cdf[a][l], 13, 6000);
        for (int g = 0; g < 4; ++g) init_uniform_cdf(y_mode_cdf[g], 13, 5000);
        for (int cfl = 0; cfl < 2; ++cfl)
            for (int ym = 0; ym < 13; ++ym)
                init_uniform_cdf(uv_mode_cdf[cfl][ym], cfl ? 14 : 13, 6000);
        for (int i = 0; i < 8; ++i) init_uniform_cdf(angle_delta_cdf[i], 7, 0);
        for (int i = 0; i < 3; ++i) init_uniform_cdf(skip_cdf[i], 2, (i == 0) ? 10000 : ((i == 2) ? -8000 : 0));
        for (int i = 0; i < 4; ++i) init_uniform_cdf(is_inter_cdf[i], 2, -6000 + i * 3500);
        for (int i = 0; i < 5; ++i) init_uniform_cdf(comp_mode_cdf[i], 2, 10000 - i * 4000);
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) init_uniform_cdf(single_ref_cdf[i][j], 2, 4000);
        for (int i = 0; i < 3; ++i) init_uniform_cdf(comp_ref_cdf[i], 2, 0);
        for (int i = 0; i < 6; ++i) { init_uniform_cdf(newmv_cdf[i], 2, 4000); init_uniform_cdf(refmv_cdf[i], 2, 4000); }
        for (int i = 0; i < 2; ++i) init_uniform_cdf(zeromv_cdf[i], 2, 6000);
        for (int i = 0; i < 2; ++i) {
            init_uniform_cdf(tx_size_8x8_cdf[i], 2, 0);
            init_uniform_cdf(tx_size_16x16_cdf[i], 3, 0);
            init_uniform_cdf(tx_size_32x32_cdf[i], 4, 0);
        }
        init_uniform_cdf(cdef_idx_cdf, 8, 0);

        init_uniform_cdf(mv_joint_cdf, 4, 4000);
        for (int c = 0; c < 2; ++c) {
            init_uniform_cdf(mv_sign_cdf[c], 2, 0);
            init_uniform_cdf(mv_class_cdf[c], 11, 14000);
            init_uniform_cdf(mv_class0_bit_cdf[c], 2, 6000);
            for (int b = 0; b < 10; ++b) init_uniform_cdf(mv_bits_cdf[c][b], 2, 0);
            for (int d = 0; d < 2; ++d) init_uniform_cdf(mv_class0_fr_cdf[c][d], 4, 4000);
            init_uniform_cdf(mv_fr_cdf[c], 4, 0);
            init_uniform_cdf(mv_class0_hp_cdf[c], 2, 2000);
            init_uniform_cdf(mv_hp_cdf[c], 2, 0);
        }
    }

    void init_coeff_cdfs(int qctx) {
        const int skip_bias = (qctx >= 2) ? 6000 : -2000;
        for (int ts = 0; ts < 5; ++ts) {
            for (int c = 0; c < 13; ++c) init_uniform_cdf(txb_skip_cdf[ts][c], 2, skip_bias);
            for (int pt = 0; pt < 2; ++pt) {
                for (int b = 0; b < 9; ++b) init_uniform_cdf(eob_extra_cdf[ts][pt][b], 2, 4000);
                for (int c = 0; c < 4; ++c) init_uniform_cdf(coeff_base_eob_cdf[ts][pt][c], 3, 12000);
                for (int c = 0; c < 42; ++c) init_uniform_cdf(coeff_base_cdf[ts][pt][c], 4, 16000);
                for (int c = 0; c < 21; ++c) init_uniform_cdf(coeff_br_cdf[ts][pt][c], 4, 14000);
            }
        }
        for (int pt = 0; pt < 2; ++pt) {
            for (int ct = 0; ct < 2; ++ct) {
                init_uniform_cdf(eob_pt_16_cdf[pt][ct], 5, 4000);
                init_uniform_cdf(eob_pt_32_cdf[pt][ct], 6, 4000);
                init_uniform_cdf(eob_pt_64_cdf[pt][ct], 7, 4000);
                init_uniform_cdf(eob_pt_128_cdf[pt][ct], 8, 4000);
                init_uniform_cdf(eob_pt_256_cdf[pt][ct], 9, 4000);
            }
            init_uniform_cdf(eob_pt_512_cdf[pt], 10, 4000);
            init_uniform_cdf(eob_pt_1024_cdf[pt], 11, 4000);
            for (int c = 0; c < 3; ++c) init_uniform_cdf(dc_sign_cdf[pt][c], 2, 0);
        }
    }
};

// ============================================================================
// AV1 §7.15 CDEF Directional Deringing Filter
// ============================================================================
inline int cdef_constrain(int diff, int threshold, int damping) {
    if (threshold == 0) return 0;
    const int shift = std::max(0, damping - floor_log2_u32(static_cast<uint32_t>(threshold)));
    const int sign = (diff < 0) ? -1 : 1;
    const int adiff = std::abs(diff);
    const int val = std::max(0, threshold - (adiff >> shift));
    return sign * std::min(adiff, val);
}

inline int cdef_find_dir(const uint8_t* img, ptrdiff_t stride, int& var_out) {
    int partial[8][15]{};
    int cost[8]{};
    for (int i = 0; i < 8; ++i) {
        for (int j = 0; j < 8; ++j) {
            const int x = static_cast<int>(img[static_cast<ptrdiff_t>(i) * stride + j]) - 128;
            partial[0][i + j] += x;
            partial[1][i + (j >> 1)] += x;
            partial[2][i] += x;
            partial[3][3 + i - (j >> 1)] += x;
            partial[4][7 + i - j] += x;
            partial[5][3 - (i >> 1) + j] += x;
            partial[6][j] += x;
            partial[7][(i >> 1) + j] += x;
        }
    }
    for (int i = 0; i < 8; ++i) {
        cost[2] += partial[2][i] * partial[2][i];
        cost[6] += partial[6][i] * partial[6][i];
    }
    cost[2] *= 105;
    cost[6] *= 105;
    static constexpr int kDiv[8] = { 840, 420, 280, 210, 168, 140, 120, 105 };
    for (int i = 0; i < 7; ++i) {
        cost[0] += (partial[0][i] * partial[0][i] + partial[0][14 - i] * partial[0][14 - i]) * kDiv[i];
        cost[4] += (partial[4][i] * partial[4][i] + partial[4][14 - i] * partial[4][14 - i]) * kDiv[i];
    }
    cost[0] += partial[0][7] * partial[0][7] * 105;
    cost[4] += partial[4][7] * partial[4][7] * 105;
    for (int i = 0; i < 12; ++i) {
        int div = (i < 4) ? kDiv[i * 2 + 1] : ((i < 8) ? 105 : kDiv[(11 - i) * 2 + 1]);
        cost[1] += partial[1][i] * partial[1][i] * div;
        cost[3] += partial[3][i] * partial[3][i] * div;
        cost[5] += partial[5][i] * partial[5][i] * div;
        cost[7] += partial[7][i] * partial[7][i] * div;
    }
    int best_dir = 0;
    int best_cost = cost[0];
    for (int d = 1; d < 8; ++d) {
        if (cost[d] > best_cost) { best_cost = cost[d]; best_dir = d; }
    }
    const int orth = cost[(best_dir + 4) & 7];
    var_out = (best_cost - orth) >> 10;
    return best_dir;
}

inline void cdef_filter_block(const uint8_t* src, ptrdiff_t src_stride,
                              uint8_t* dst, ptrdiff_t dst_stride,
                              uint32_t x0, uint32_t y0, uint32_t w, uint32_t h,
                              uint32_t bw, uint32_t bh,
                              int pri_strength, int sec_strength, int dir, int damping) {
    static constexpr int8_t kDir[8][2][2] = {
        { {-1,  1}, {-2,  2} },
        { { 0,  1}, {-1,  2} },
        { { 0,  1}, { 0,  2} },
        { { 0,  1}, { 1,  2} },
        { { 1,  1}, { 2,  2} },
        { { 1,  0}, { 2,  1} },
        { { 1,  0}, { 2,  0} },
        { { 1,  0}, { 2, -1} }
    };
    const int pri_w[2] = { (bw == 4) ? 3 : 4, (bw == 4) ? 3 : 2 };
    const int sec_w[2] = { 2, 1 };
    const int dir_p = dir & 7;
    const int dir_s1 = (dir + 2) & 7;
    const int dir_s2 = (dir + 6) & 7;

    auto sample_or_oob = [&](int x, int y, bool& ok) -> int {
        if (x < 0 || y < 0 || x >= static_cast<int>(w) || y >= static_cast<int>(h)) { ok = false; return 0; }
        ok = true;
        return static_cast<int>(src[static_cast<ptrdiff_t>(y) * src_stride + x]);
    };

    for (uint32_t dy = 0; dy < bh && (y0 + dy) < h; ++dy) {
        const int py = static_cast<int>(y0 + dy);
        for (uint32_t dx = 0; dx < bw && (x0 + dx) < w; ++dx) {
            const int px = static_cast<int>(x0 + dx);
            const int x = static_cast<int>(src[static_cast<ptrdiff_t>(py) * src_stride + px]);
            int sum = 0;
            int max_v = x, min_v = x;
            for (int k = 0; k < 2; ++k) {
                if (pri_strength > 0) {
                    const int oy = kDir[dir_p][k][0], ox = kDir[dir_p][k][1];
                    bool ok0 = false, ok1 = false;
                    int p0 = sample_or_oob(px + ox, py + oy, ok0);
                    int p1 = sample_or_oob(px - ox, py - oy, ok1);
                    if (ok0) { sum += pri_w[k] * cdef_constrain(p0 - x, pri_strength, damping); max_v = std::max(max_v, p0); min_v = std::min(min_v, p0); }
                    if (ok1) { sum += pri_w[k] * cdef_constrain(p1 - x, pri_strength, damping); max_v = std::max(max_v, p1); min_v = std::min(min_v, p1); }
                }
                if (sec_strength > 0) {
                    for (int sd : { dir_s1, dir_s2 }) {
                        const int oy = kDir[sd][k][0], ox = kDir[sd][k][1];
                        bool ok0 = false, ok1 = false;
                        int p0 = sample_or_oob(px + ox, py + oy, ok0);
                        int p1 = sample_or_oob(px - ox, py - oy, ok1);
                        if (ok0) { sum += sec_w[k] * cdef_constrain(p0 - x, sec_strength, damping); max_v = std::max(max_v, p0); min_v = std::min(min_v, p0); }
                        if (ok1) { sum += sec_w[k] * cdef_constrain(p1 - x, sec_strength, damping); max_v = std::max(max_v, p1); min_v = std::min(min_v, p1); }
                    }
                }
            }
            const int round_adj = (sum < 0) ? 7 : 8;
            const int out_px = std::clamp(x + ((sum + round_adj) >> 4), min_v, max_v);
            dst[static_cast<ptrdiff_t>(py) * dst_stride + px] = static_cast<uint8_t>(std::clamp(out_px, 0, 255));
        }
    }
}

} // namespace av1_detail

class Av1VideoDecoder final : public VideoDecoder {
public:
    bool open(const StreamInfo& stream) override {
        stream_ = stream;
        if (stream_.codec != CodecId::Av1) return false;
        reset();
        // Optional av1C extradata (4-byte config header followed by Sequence Header OBU)
        if (stream_.extradata.size() > 4 && (stream_.extradata[0] & 0x7Fu) == 1) {
            parse_obus(stream_.extradata.data() + 4, stream_.extradata.size() - 4, nullptr, nullptr);
        }
        return true;
    }

    void reset() override {
        for (auto& r : ref_pool_) r = YuvFrame{};
        for (auto& c : ref_cdfs_) c.reset();
        ref_order_hint_.fill(0);
        cur_frame_ = YuvFrame{};
        cur_hdr_ = FrameHdr{};
        frame_open_ = false;
    }

    bool decode(const Packet& pkt, VideoFrame& out) override {
        if (pkt.data.empty()) return false;
        bool got = false;
        parse_obus(pkt.data.data(), pkt.data.size(), &pkt, &out, &got);
        return got && out.valid();
    }

private:
    struct SeqHeader {
        bool valid = false;
        uint8_t profile = 0;
        bool still_picture = false;
        bool reduced_still = false;
        bool timing_info_present = false;
        bool decoder_model_info_present = false;
        uint32_t buffer_delay_length = 0;
        bool frame_id_numbers_present = false;
        uint32_t delta_frame_id_len = 0;
        uint32_t id_len = 0;
        uint32_t max_w = 0, max_h = 0;
        uint32_t w_bits = 0, h_bits = 0;
        bool use_128x128 = false;
        bool enable_filter_intra = false;
        bool enable_intra_edge_filter = false;
        bool enable_interintra_compound = false;
        bool enable_masked_compound = false;
        bool enable_warped_motion = false;
        bool enable_dual_filter = false;
        bool enable_order_hint = false;
        bool enable_jnt_comp = false;
        bool enable_ref_frame_mvs = false;
        int seq_force_screen_content_tools = 2;
        int seq_force_integer_mv = 2;
        uint32_t order_hint_bits = 0;
        bool enable_superres = false;
        bool enable_cdef = false;
        bool enable_restoration = false;
        bool mono_chrome = false;
        bool subsampling_x = true, subsampling_y = true;
        bool separate_uv_delta_q = false;
        bool film_grain_present = false;
        ColorSpace cs = ColorSpace::Bt709;
    };

    struct FrameHdr {
        bool valid = false;
        bool show_existing = false;
        uint8_t show_idx = 0;
        uint8_t frame_type = 0; // 0=KEY, 1=INTER, 2=INTRA_ONLY, 3=SWITCH
        bool show_frame = true;
        bool showable_frame = false;
        bool error_resilient = false;
        bool disable_cdf_update = false;
        bool disable_frame_end_update_cdf = false;
        bool allow_screen_content = false;
        bool force_integer_mv = false;
        bool allow_intrabc = false;
        bool allow_hp_mv = false;
        bool reference_select = false;
        bool reduced_tx_set = false;
        bool coded_lossless = false;
        uint8_t primary_ref_frame = 7; // 7 = PRIMARY_REF_NONE
        uint8_t refresh_flags = 0xFF;
        uint8_t ref_idx[7]{};
        uint32_t order_hint = 0;
        uint32_t w = 0, h = 0;
        uint32_t upscaled_w = 0;
        uint32_t mi_cols = 0, mi_rows = 0;

        // Tile info
        uint32_t tile_cols = 1, tile_rows = 1;
        uint32_t tile_cols_log2 = 0, tile_rows_log2 = 0;
        uint32_t tile_col_starts[65]{};
        uint32_t tile_row_starts[65]{};
        uint32_t context_update_tile_id = 0;
        uint32_t tile_size_bytes = 0;

        // Quantization
        int base_q = 0;
        int dq_ydc = 0, dq_udc = 0, dq_uac = 0, dq_vdc = 0, dq_vac = 0;
        bool delta_q_present = false;
        int delta_q_res = 0;
        bool delta_lf_present = false;

        // Segmentation
        bool seg_enabled = false;
        bool seg_feat_enabled[8][8]{};
        int seg_feat_data[8][8]{};

        // Loop filter
        int lf_level[4]{};
        int lf_sharpness = 0;
        bool lf_delta_enabled = false;

        // CDEF
        int cdef_damping = 3;
        int cdef_bits = 0;
        int cdef_y_pri[8]{};
        int cdef_y_sec[8]{};
        int cdef_uv_pri[8]{};
        int cdef_uv_sec[8]{};

        // Loop restoration & TX mode
        int lr_type[3]{};
        int tx_mode = 1; // 0=ONLY_4X4, 1=LARGEST, 2=SELECT
        int interp_filter = 0;
    };

    struct YuvFrame {
        uint32_t w = 0, h = 0;
        uint32_t y_stride = 0, c_stride = 0;
        ColorSpace cs = ColorSpace::Bt709;
        std::vector<uint8_t> y, u, v;
    };

    struct MiInfo {
        uint8_t mode = 0;
        uint8_t uv_mode = 0;
        uint8_t ref[2] = { 0, 0 }; // 0=INTRA, 1..7=LAST..ALTREF
        uint8_t skip = 0;
        uint8_t tx_size = 0;
        int16_t mv_x[2] = { 0, 0 }; // 1/8-pel
        int16_t mv_y[2] = { 0, 0 };
    };

    struct TileState {
        YuvFrame* cur = nullptr;
        av1_detail::Av1CdfContext* cdf = nullptr;
        uint32_t mi_cols = 0, mi_rows = 0;
        uint32_t tr0 = 0, tr1 = 0, tc0 = 0, tc1 = 0;
        std::vector<MiInfo>* mi_grid = nullptr;
        std::vector<int8_t>* cdef_grid = nullptr;
        uint32_t cdef_cols = 0, cdef_rows = 0;
        std::vector<uint8_t> above_part, left_part;
        std::vector<uint8_t> above_nz_y, left_nz_y;
        std::vector<uint8_t> above_nz_u, left_nz_u;
        std::vector<uint8_t> above_nz_v, left_nz_v;
    };

    void parse_obus(const uint8_t* data, size_t len, const Packet* pkt, VideoFrame* out, bool* got_frame = nullptr) {
        size_t pos = 0;
        while (pos < len) {
            const uint8_t hdr = data[pos++];
            if (hdr & 0x80u) break; // forbidden bit must be 0
            const uint8_t obu_type = (hdr >> 3) & 0x0Fu;
            const bool has_ext = (hdr & 0x04u) != 0;
            const bool has_size = (hdr & 0x02u) != 0;
            if (has_ext && pos < len) ++pos;

            uint64_t payload_sz = len - pos;
            if (has_size) {
                if (!av1_detail::read_leb128(data, len, pos, payload_sz)) break;
            }
            if (pos + payload_sz > len) break;
            const uint8_t* p = data + pos;
            const size_t n = static_cast<size_t>(payload_sz);
            pos += n;

            if (obu_type == 1) { // OBU_SEQUENCE_HEADER
                parse_seq_header(p, n);
            } else if (obu_type == 3) { // OBU_FRAME_HEADER
                size_t used = 0;
                if (parse_frame_header(p, n, used) && cur_hdr_.show_existing && pkt && out) {
                    if (cur_hdr_.show_idx < 8 && emit_frame(ref_pool_[cur_hdr_.show_idx], *pkt, *out)) {
                        if (got_frame) *got_frame = true;
                    }
                    cur_hdr_.valid = false;
                    frame_open_ = false;
                }
            } else if (obu_type == 4) { // OBU_TILE_GROUP
                if (cur_hdr_.valid && pkt && out && decode_tile_group(p, n, *pkt, *out)) {
                    if (got_frame) *got_frame = true;
                }
            } else if (obu_type == 6) { // OBU_FRAME (frame_header + tile_group)
                size_t used = 0;
                if (parse_frame_header(p, n, used)) {
                    if (cur_hdr_.show_existing && pkt && out) {
                        if (cur_hdr_.show_idx < 8 && emit_frame(ref_pool_[cur_hdr_.show_idx], *pkt, *out)) {
                            if (got_frame) *got_frame = true;
                        }
                        cur_hdr_.valid = false;
                        frame_open_ = false;
                    } else if (used <= n && pkt && out && decode_tile_group(p + used, n - used, *pkt, *out)) {
                        if (got_frame) *got_frame = true;
                    }
                }
            }
        }
    }

    // AV1 §5.5 Sequence Header OBU
    void parse_seq_header(const uint8_t* data, size_t len) {
        vp9_detail::BitReader br(data, len);
        SeqHeader s;
        s.profile = static_cast<uint8_t>(br.read(3));
        s.still_picture = br.read(1) != 0;
        s.reduced_still = br.read(1) != 0;
        if (s.reduced_still) {
            (void)br.read(5); // seq_level_idx[0]
        } else {
            s.timing_info_present = br.read(1) != 0;
            if (s.timing_info_present) {
                (void)br.read(32); (void)br.read(32); // num_units_in_display_tick, time_scale
                if (br.read(1)) (void)br.read_uvlc(); // equal_picture_interval -> num_ticks_per_picture_minus_1
                s.decoder_model_info_present = br.read(1) != 0;
                if (s.decoder_model_info_present) {
                    s.buffer_delay_length = br.read(5) + 1u;
                    (void)br.read(32); // num_units_in_decoding_tick
                    (void)br.read(5);  // buffer_removal_time_length_minus_1
                    (void)br.read(5);  // frame_presentation_time_length_minus_1
                }
            }
            const bool init_disp = br.read(1) != 0;
            const uint32_t op_cnt = br.read(5);
            for (uint32_t i = 0; i <= op_cnt; ++i) {
                (void)br.read(12); // operating_point_idc
                const uint32_t lvl = br.read(5);
                if (lvl > 7) (void)br.read(1); // seq_tier
                if (s.decoder_model_info_present && br.read(1)) {
                    (void)br.read(s.buffer_delay_length);
                    (void)br.read(s.buffer_delay_length);
                    (void)br.read(1);
                }
                if (init_disp && br.read(1)) (void)br.read(4);
            }
        }
        s.w_bits = br.read(4) + 1u;
        s.h_bits = br.read(4) + 1u;
        s.max_w = br.read(s.w_bits) + 1u;
        s.max_h = br.read(s.h_bits) + 1u;
        if (s.max_w == 0 || s.max_h == 0 || s.max_w > 8192 || s.max_h > 8192) return;
        if (!s.reduced_still) {
            s.frame_id_numbers_present = br.read(1) != 0;
            if (s.frame_id_numbers_present) {
                s.delta_frame_id_len = br.read(4) + 2u;
                const uint32_t add_len = br.read(3) + 1u;
                s.id_len = s.delta_frame_id_len + add_len;
            }
        }
        s.use_128x128 = br.read(1) != 0;
        s.enable_filter_intra = br.read(1) != 0;
        s.enable_intra_edge_filter = br.read(1) != 0;
        if (!s.reduced_still) {
            s.enable_interintra_compound = br.read(1) != 0;
            s.enable_masked_compound = br.read(1) != 0;
            s.enable_warped_motion = br.read(1) != 0;
            s.enable_dual_filter = br.read(1) != 0;
            s.enable_order_hint = br.read(1) != 0;
            if (s.enable_order_hint) {
                s.enable_jnt_comp = br.read(1) != 0;
                s.enable_ref_frame_mvs = br.read(1) != 0;
            }
            if (br.read(1)) s.seq_force_screen_content_tools = 2;
            else s.seq_force_screen_content_tools = static_cast<int>(br.read(1));
            if (s.seq_force_screen_content_tools > 0) {
                if (br.read(1)) s.seq_force_integer_mv = 2;
                else s.seq_force_integer_mv = static_cast<int>(br.read(1));
            } else {
                s.seq_force_integer_mv = 2;
            }
            if (s.enable_order_hint) s.order_hint_bits = br.read(3) + 1u;
        }
        s.enable_superres = br.read(1) != 0;
        s.enable_cdef = br.read(1) != 0;
        s.enable_restoration = br.read(1) != 0;

        // color_config() (§5.5.2)
        const bool high_bd = br.read(1) != 0;
        if (s.profile == 2 && high_bd) (void)br.read(1); // twelve_bit
        s.mono_chrome = (s.profile == 1) ? false : (br.read(1) != 0);
        uint32_t cp = 2, tc = 2, mc = 2;
        if (br.read(1)) { // color_description_present_flag
            cp = br.read(8);
            tc = br.read(8);
            mc = br.read(8);
        }
        if (mc == 1) s.cs = ColorSpace::Bt709;
        else if (mc == 5 || mc == 6) s.cs = ColorSpace::Bt601;

        if (s.mono_chrome) {
            (void)br.read(1); // color_range
            s.subsampling_x = true; s.subsampling_y = true;
            s.separate_uv_delta_q = false;
        } else if (cp == 1 && tc == 13 && mc == 0) {
            s.subsampling_x = false; s.subsampling_y = false;
            s.separate_uv_delta_q = br.read(1) != 0;
        } else {
            const uint32_t crange = br.read(1);
            if (crange == 1 && s.cs == ColorSpace::Bt601) s.cs = ColorSpace::FullRangeBt601;
            if (s.profile == 0) { s.subsampling_x = true; s.subsampling_y = true; }
            else if (s.profile == 1) { s.subsampling_x = false; s.subsampling_y = false; }
            else {
                if (high_bd) {
                    s.subsampling_x = br.read(1) != 0;
                    s.subsampling_y = s.subsampling_x ? (br.read(1) != 0) : false;
                } else {
                    s.subsampling_x = true; s.subsampling_y = false;
                }
            }
            if (s.subsampling_x && s.subsampling_y) (void)br.read(2); // chroma_sample_position
            s.separate_uv_delta_q = br.read(1) != 0;
        }
        s.film_grain_present = br.read(1) != 0;

        s.valid = true;
        seq_ = s;
        frame_open_ = false;
        cur_hdr_.valid = false;
    }

    // AV1 §5.9.2 Uncompressed Frame Header
    bool parse_frame_header(const uint8_t* data, size_t len, size_t& out_bytes_used) {
        if (!seq_.valid) return false;
        vp9_detail::BitReader br(data, len);
        FrameHdr h;
        h.w = seq_.max_w;
        h.h = seq_.max_h;
        h.upscaled_w = h.w;

        auto read_superres = [&]() {
            h.upscaled_w = h.w;
            if (seq_.enable_superres && br.read(1)) {
                const uint32_t denom = br.read(3) + 9u;
                h.w = (h.upscaled_w * 8u + (denom >> 1)) / denom;
            }
        };
        auto read_frame_size = [&](bool override_flag) {
            if (override_flag) {
                h.w = br.read(seq_.w_bits) + 1u;
                h.h = br.read(seq_.h_bits) + 1u;
            } else {
                h.w = seq_.max_w;
                h.h = seq_.max_h;
            }
            read_superres();
        };
        auto read_render_size = [&]() {
            if (br.read(1)) { (void)br.read(16); (void)br.read(16); }
        };

        bool frame_size_override = false;
        if (seq_.reduced_still) {
            h.frame_type = 0;
            h.show_frame = true;
            h.error_resilient = true;
            h.primary_ref_frame = 7;
            h.refresh_flags = 0xFF;
            h.disable_frame_end_update_cdf = true;
            read_superres();
        } else {
            h.show_existing = br.read(1) != 0;
            if (h.show_existing) {
                h.show_idx = static_cast<uint8_t>(br.read(3));
                if (seq_.decoder_model_info_present && !seq_.timing_info_present) { /* no-op */ }
                if (seq_.frame_id_numbers_present) (void)br.read(seq_.id_len);
                h.valid = true;
                cur_hdr_ = h;
                out_bytes_used = std::min(br.byte_pos(), len);
                return true;
            }
            h.frame_type = static_cast<uint8_t>(br.read(2));
            const bool is_intra = (h.frame_type == 0 || h.frame_type == 2);
            h.show_frame = br.read(1) != 0;
            if (h.show_frame) {
                h.showable_frame = (h.frame_type != 0);
            } else {
                h.showable_frame = br.read(1) != 0;
            }
            if (h.frame_type == 3 || (h.frame_type == 0 && h.show_frame)) {
                h.error_resilient = true;
            } else {
                h.error_resilient = br.read(1) != 0;
            }
            h.disable_cdf_update = br.read(1) != 0;
            if (seq_.seq_force_screen_content_tools == 2) {
                h.allow_screen_content = br.read(1) != 0;
            } else {
                h.allow_screen_content = seq_.seq_force_screen_content_tools != 0;
            }
            if (h.allow_screen_content) {
                if (seq_.seq_force_integer_mv == 2) h.force_integer_mv = br.read(1) != 0;
                else h.force_integer_mv = seq_.seq_force_integer_mv != 0;
            } else {
                h.force_integer_mv = false;
            }
            if (is_intra) h.force_integer_mv = true;
            if (seq_.frame_id_numbers_present) (void)br.read(seq_.id_len);
            frame_size_override = (h.frame_type == 3) ? true : (br.read(1) != 0);
            if (seq_.enable_order_hint) h.order_hint = br.read(seq_.order_hint_bits);
            if (is_intra || h.error_resilient) h.primary_ref_frame = 7;
            else h.primary_ref_frame = static_cast<uint8_t>(br.read(3));

            if (h.frame_type == 3 || (h.frame_type == 0 && h.show_frame)) {
                h.refresh_flags = 0xFF;
            } else {
                h.refresh_flags = static_cast<uint8_t>(br.read(8));
            }
            if ((!is_intra || h.refresh_flags != 0xFF) && h.error_resilient && seq_.enable_order_hint) {
                for (int i = 0; i < 8; ++i) (void)br.read(seq_.order_hint_bits);
            }
            if (is_intra) {
                read_frame_size(frame_size_override);
                read_render_size();
                if (h.allow_screen_content && h.upscaled_w == h.w) {
                    h.allow_intrabc = br.read(1) != 0;
                }
            } else {
                bool short_sig = false;
                if (seq_.enable_order_hint) {
                    short_sig = br.read(1) != 0;
                    if (short_sig) {
                        uint8_t last_idx = static_cast<uint8_t>(br.read(3));
                        uint8_t gold_idx = static_cast<uint8_t>(br.read(3));
                        for (int i = 0; i < 7; ++i) h.ref_idx[i] = (i == 3) ? gold_idx : last_idx;
                    }
                }
                for (int i = 0; i < 7; ++i) {
                    if (!short_sig) h.ref_idx[i] = static_cast<uint8_t>(br.read(3));
                    if (seq_.frame_id_numbers_present) (void)br.read(seq_.delta_frame_id_len);
                }
                if (frame_size_override && !h.error_resilient) {
                    bool found = false;
                    for (int i = 0; i < 7; ++i) {
                        if (br.read(1)) {
                            const auto& rf = ref_pool_[h.ref_idx[i] & 7];
                            if (rf.w > 0 && rf.h > 0) { h.w = rf.w; h.h = rf.h; }
                            read_superres();
                            found = true;
                            break;
                        }
                    }
                    if (!found) { read_frame_size(true); read_render_size(); }
                } else {
                    read_frame_size(frame_size_override);
                    read_render_size();
                }
                h.allow_hp_mv = h.force_integer_mv ? false : (br.read(1) != 0);
                h.interp_filter = br.read(1) ? 4 : static_cast<int>(br.read(2));
                (void)br.read(1); // is_motion_mode_switchable
                if (!h.error_resilient && seq_.enable_ref_frame_mvs) (void)br.read(1); // use_ref_frame_mvs
            }
            h.disable_frame_end_update_cdf = h.disable_cdf_update ? true : (br.read(1) != 0);
        }

        if (h.w == 0 || h.h == 0 || h.w > 8192 || h.h > 8192) return false;
        h.mi_cols = 2u * ((h.w + 7u) >> 3);
        h.mi_rows = 2u * ((h.h + 7u) >> 3);

        // tile_info() (§5.9.15)
        const uint32_t sb_shift = seq_.use_128x128 ? 5u : 4u; // MI units (4px) per SB: 32 or 16
        const uint32_t sb_cols = seq_.use_128x128 ? ((h.mi_cols + 31u) >> 5) : ((h.mi_cols + 15u) >> 4);
        const uint32_t sb_rows = seq_.use_128x128 ? ((h.mi_rows + 31u) >> 5) : ((h.mi_rows + 15u) >> 4);
        const uint32_t max_tile_w_sb = 4096u >> (seq_.use_128x128 ? 7u : 6u);
        const uint32_t max_tile_area_sb = (4096u * 2304u) >> (seq_.use_128x128 ? 14u : 12u);
        const uint32_t min_log2_cols = av1_detail::tile_log2(max_tile_w_sb, sb_cols);
        const uint32_t max_log2_cols = av1_detail::tile_log2(1u, std::min(sb_cols, 64u));
        const uint32_t max_log2_rows = av1_detail::tile_log2(1u, std::min(sb_rows, 64u));
        const uint32_t min_log2_tiles = std::max(min_log2_cols, av1_detail::tile_log2(max_tile_area_sb, sb_rows * sb_cols));

        const bool uniform_tiles = br.read(1) != 0;
        if (uniform_tiles) {
            h.tile_cols_log2 = min_log2_cols;
            while (h.tile_cols_log2 < max_log2_cols && br.read(1)) ++h.tile_cols_log2;
            const uint32_t tile_w_sb = (sb_cols + (1u << h.tile_cols_log2) - 1u) >> h.tile_cols_log2;
            uint32_t c = 0;
            for (uint32_t s = 0; s < sb_cols && c < 64; s += tile_w_sb) h.tile_col_starts[c++] = s << sb_shift;
            h.tile_col_starts[c] = h.mi_cols;
            h.tile_cols = std::max(1u, c);

            const uint32_t min_log2_rows = (min_log2_tiles > h.tile_cols_log2) ? (min_log2_tiles - h.tile_cols_log2) : 0u;
            h.tile_rows_log2 = min_log2_rows;
            while (h.tile_rows_log2 < max_log2_rows && br.read(1)) ++h.tile_rows_log2;
            const uint32_t tile_h_sb = (sb_rows + (1u << h.tile_rows_log2) - 1u) >> h.tile_rows_log2;
            uint32_t r = 0;
            for (uint32_t s = 0; s < sb_rows && r < 64; s += tile_h_sb) h.tile_row_starts[r++] = s << sb_shift;
            h.tile_row_starts[r] = h.mi_rows;
            h.tile_rows = std::max(1u, r);
        } else {
            uint32_t widest_sb = 0, s = 0, c = 0;
            while (s < sb_cols && c < 64) {
                h.tile_col_starts[c++] = s << sb_shift;
                const uint32_t max_w = std::min(sb_cols - s, max_tile_w_sb);
                const uint32_t tw = br.read_ns(max_w) + 1u;
                widest_sb = std::max(widest_sb, tw);
                s += tw;
            }
            h.tile_col_starts[c] = h.mi_cols;
            h.tile_cols = std::max(1u, c);
            h.tile_cols_log2 = av1_detail::tile_log2(1u, h.tile_cols);

            const uint32_t max_area = (min_log2_tiles > 0) ? (max_tile_area_sb >> 1) : (sb_rows * sb_cols);
            const uint32_t max_h_sb = std::max(1u, max_area / std::max(1u, widest_sb));
            uint32_t r = 0; s = 0;
            while (s < sb_rows && r < 64) {
                h.tile_row_starts[r++] = s << sb_shift;
                const uint32_t max_h = std::min(sb_rows - s, max_h_sb);
                const uint32_t th = br.read_ns(max_h) + 1u;
                s += th;
            }
            h.tile_row_starts[r] = h.mi_rows;
            h.tile_rows = std::max(1u, r);
            h.tile_rows_log2 = av1_detail::tile_log2(1u, h.tile_rows);
        }
        if (h.tile_cols > 1 || h.tile_rows > 1) {
            h.context_update_tile_id = br.read(h.tile_cols_log2 + h.tile_rows_log2);
            h.tile_size_bytes = br.read(2) + 1u;
        }

        // quantization_params() (§5.9.12)
        auto read_delta_q = [&]() -> int { return br.read(1) ? br.read_su(7) : 0; };
        h.base_q = static_cast<int>(br.read(8));
        h.dq_ydc = read_delta_q();
        if (!seq_.mono_chrome) {
            bool diff_uv = seq_.separate_uv_delta_q ? (br.read(1) != 0) : false;
            h.dq_udc = read_delta_q();
            h.dq_uac = read_delta_q();
            if (diff_uv) { h.dq_vdc = read_delta_q(); h.dq_vac = read_delta_q(); }
            else { h.dq_vdc = h.dq_udc; h.dq_vac = h.dq_uac; }
        }
        if (br.read(1)) { // using_qmatrix
            (void)br.read(4); (void)br.read(4);
            if (seq_.separate_uv_delta_q) (void)br.read(4);
        }

        // segmentation_params() (§5.9.14)
        h.seg_enabled = br.read(1) != 0;
        if (h.seg_enabled) {
            bool update_data = true;
            if (h.primary_ref_frame != 7) {
                bool update_map = br.read(1) != 0;
                if (update_map) (void)br.read(1); // temporal_update
                update_data = br.read(1) != 0;
            }
            if (update_data) {
                static constexpr uint8_t kSegBits[8] = { 8, 6, 6, 6, 6, 3, 0, 0 };
                static constexpr bool kSegSign[8] = { true, true, true, true, true, false, false, false };
                for (int i = 0; i < 8; ++i) {
                    for (int j = 0; j < 8; ++j) {
                        h.seg_feat_enabled[i][j] = br.read(1) != 0;
                        if (h.seg_feat_enabled[i][j] && kSegBits[j] > 0) {
                            h.seg_feat_data[i][j] = kSegSign[j] ? br.read_su(kSegBits[j] + 1u)
                                                                : static_cast<int>(br.read(kSegBits[j]));
                        }
                    }
                }
            }
        }

        // delta_q_params() & delta_lf_params() (§5.9.17-18)
        if (h.base_q > 0) {
            h.delta_q_present = br.read(1) != 0;
            if (h.delta_q_present) h.delta_q_res = static_cast<int>(br.read(2));
        }
        if (h.delta_q_present && !h.allow_intrabc) {
            h.delta_lf_present = br.read(1) != 0;
            if (h.delta_lf_present) { (void)br.read(2); (void)br.read(1); }
        }

        h.coded_lossless = (h.base_q == 0 && h.dq_ydc == 0 && h.dq_udc == 0 && h.dq_uac == 0 &&
                            h.dq_vdc == 0 && h.dq_vac == 0 && !h.seg_enabled);

        // loop_filter_params() (§5.9.11)
        if (!h.coded_lossless && !h.allow_intrabc) {
            h.lf_level[0] = static_cast<int>(br.read(6));
            h.lf_level[1] = static_cast<int>(br.read(6));
            if (!seq_.mono_chrome && (h.lf_level[0] || h.lf_level[1])) {
                h.lf_level[2] = static_cast<int>(br.read(6));
                h.lf_level[3] = static_cast<int>(br.read(6));
            }
            h.lf_sharpness = static_cast<int>(br.read(3));
            h.lf_delta_enabled = br.read(1) != 0;
            if (h.lf_delta_enabled && br.read(1)) { // update
                for (int i = 0; i < 8; ++i) if (br.read(1)) (void)br.read_su(7);
                for (int i = 0; i < 2; ++i) if (br.read(1)) (void)br.read_su(7);
            }
        }

        // cdef_params() (§5.9.19)
        if (seq_.enable_cdef && !h.coded_lossless && !h.allow_intrabc) {
            h.cdef_damping = static_cast<int>(br.read(2)) + 3;
            h.cdef_bits = static_cast<int>(br.read(2));
            const int n_cdef = 1 << h.cdef_bits;
            for (int i = 0; i < n_cdef; ++i) {
                h.cdef_y_pri[i] = static_cast<int>(br.read(4));
                int ys = static_cast<int>(br.read(2));
                h.cdef_y_sec[i] = (ys == 3) ? 4 : ys;
                if (!seq_.mono_chrome) {
                    h.cdef_uv_pri[i] = static_cast<int>(br.read(4));
                    int uvs = static_cast<int>(br.read(2));
                    h.cdef_uv_sec[i] = (uvs == 3) ? 4 : uvs;
                }
            }
        }

        // lr_params() (§5.9.20)
        if (seq_.enable_restoration && !h.coded_lossless && !h.allow_intrabc) {
            bool uses_lr = false, uses_chroma_lr = false;
            const int np = seq_.mono_chrome ? 1 : 3;
            for (int p = 0; p < np; ++p) {
                h.lr_type[p] = static_cast<int>(br.read(2));
                if (h.lr_type[p] != 0) { uses_lr = true; if (p > 0) uses_chroma_lr = true; }
            }
            if (uses_lr) {
                if (seq_.use_128x128) (void)br.read(1);
                else if (br.read(1)) (void)br.read(1);
                if (seq_.subsampling_x && seq_.subsampling_y && uses_chroma_lr) (void)br.read(1);
            }
        }

        // read_tx_mode() (§5.9.21)
        h.tx_mode = h.coded_lossless ? 0 : (br.read(1) ? 2 : 1);

        // frame_reference_mode() & skip_mode_params() & global_motion_params()
        const bool is_intra = (h.frame_type == 0 || h.frame_type == 2);
        if (!is_intra) h.reference_select = br.read(1) != 0;
        if (!is_intra && h.reference_select && seq_.enable_order_hint) {
            // Check whether distinct forward & backward reference frames exist (§5.9.22)
            bool has_fwd = false, has_bwd = false;
            const uint32_t mask = (seq_.order_hint_bits > 0) ? ((1u << seq_.order_hint_bits) - 1u) : 0u;
            const uint32_t half_oh = (seq_.order_hint_bits > 0) ? (1u << (seq_.order_hint_bits - 1u)) : 0u;
            for (int i = 0; i < 7; ++i) {
                const uint32_t roh = ref_order_hint_[h.ref_idx[i] & 7];
                const int32_t diff = static_cast<int32_t>((h.order_hint - roh) & mask);
                const int32_t sdiff = (static_cast<uint32_t>(diff) >= half_oh && half_oh > 0)
                                    ? (diff - static_cast<int32_t>(half_oh * 2u)) : diff;
                if (sdiff > 0) has_fwd = true;
                else if (sdiff < 0) has_bwd = true;
            }
            if (has_fwd && has_bwd) (void)br.read(1); // skip_mode_present
        }
        if (!is_intra && !h.error_resilient && seq_.enable_warped_motion) (void)br.read(1);
        h.reduced_tx_set = br.read(1) != 0;

        if (!is_intra) {
            auto decode_unsigned_subexp_ref = [&](int mx, int r) -> int {
                int i = 0, mk = 0, v = 0;
                while (true) {
                    const int b2 = i ? (3 + i - 1) : 3;
                    const int a = 1 << b2;
                    if (mx <= mk + 3 * a) {
                        v = static_cast<int>(br.read_ns(static_cast<uint32_t>(mx - mk))) + mk;
                        break;
                    }
                    if (br.read(1)) { ++i; mk += a; }
                    else { v = static_cast<int>(br.read(static_cast<unsigned>(b2))) + mk; break; }
                }
                if ((r << 1) <= mx) return vp9_detail::inv_recenter_nonneg(v, r);
                return mx - 1 - vp9_detail::inv_recenter_nonneg(v, mx - 1 - r);
            };
            auto read_gm_param = [&](int type, int idx, int32_t prev_val) -> int32_t {
                const int abs_bits = (idx >= 2) ? 12 : ((type == 1) ? (9 - (!h.allow_hp_mv ? 1 : 0)) : 9);
                const int prec_bits = (idx >= 2) ? 15 : ((type == 1) ? (3 - (!h.allow_hp_mv ? 1 : 0)) : 6);
                const int round_shift = 16 - prec_bits;
                const int sub = (idx >= 2) ? (1 << prec_bits) : 0;
                const int mx = 1 << abs_bits;
                const int r = (prev_val >> round_shift) - sub;
                const int v = decode_unsigned_subexp_ref(2 * mx + 1, std::clamp(r + mx, 0, 2 * mx)) - mx;
                return static_cast<int32_t>(v + sub) * (1 << round_shift);
            };
            for (int ref = 1; ref <= 7; ++ref) {
                int type = 0;
                if (br.read(1)) {
                    if (br.read(1)) type = 2; // ROTZOOM
                    else type = br.read(1) ? 1 : 3; // TRANSLATION : AFFINE
                }
                int32_t prev_p[6] = { 0, 0, 65536, 0, 0, 65536 };
                if (type >= 2) {
                    (void)read_gm_param(type, 2, prev_p[2]);
                    (void)read_gm_param(type, 3, prev_p[3]);
                }
                if (type == 3) {
                    (void)read_gm_param(type, 4, prev_p[4]);
                    (void)read_gm_param(type, 5, prev_p[5]);
                }
                if (type >= 1) {
                    (void)read_gm_param(type, 0, prev_p[0]);
                    (void)read_gm_param(type, 1, prev_p[1]);
                }
            }
        }

        if (seq_.film_grain_present && (h.show_frame || h.showable_frame)) {
            (void)br.read(1); // apply_grain
        }

        br.byte_align();
        h.valid = true;
        cur_hdr_ = h;
        frame_open_ = false;
        out_bytes_used = std::min(br.byte_pos(), len);
        return true;
    }

    static int qindex_to_ctx(int q) {
        if (q <= 20) return 0;
        if (q <= 60) return 1;
        if (q <= 120) return 2;
        return 3;
    }

    void init_frame_buffers() {
        const uint32_t sb_px = seq_.use_128x128 ? 128u : 64u;
        const uint32_t pad_w = (cur_hdr_.w + sb_px - 1u) & ~(sb_px - 1u);
        const uint32_t pad_h = (cur_hdr_.h + sb_px - 1u) & ~(sb_px - 1u);
        cur_frame_ = YuvFrame{};
        cur_frame_.w = cur_hdr_.w;
        cur_frame_.h = cur_hdr_.h;
        cur_frame_.cs = seq_.cs;
        cur_frame_.y_stride = pad_w;
        cur_frame_.c_stride = pad_w >> 1;
        cur_frame_.y.assign(static_cast<size_t>(cur_frame_.y_stride) * pad_h, 128);
        cur_frame_.u.assign(static_cast<size_t>(cur_frame_.c_stride) * (pad_h >> 1), 128);
        cur_frame_.v.assign(static_cast<size_t>(cur_frame_.c_stride) * (pad_h >> 1), 128);

        mi_grid_.assign(static_cast<size_t>(cur_hdr_.mi_rows) * cur_hdr_.mi_cols, MiInfo{});
        const uint32_t cdef_cols = (cur_hdr_.w + 63u) >> 6;
        const uint32_t cdef_rows = (cur_hdr_.h + 63u) >> 6;
        cdef_grid_.assign(static_cast<size_t>(cdef_rows) * cdef_cols, int8_t(-1));

        // Initialize frame CDFs from primary_ref_frame or defaults
        if (!frame_cdf_) frame_cdf_ = std::make_unique<av1_detail::Av1CdfContext>();
        if (!saved_cdf_) saved_cdf_ = std::make_unique<av1_detail::Av1CdfContext>();
        if (cur_hdr_.primary_ref_frame < 7) {
            const uint8_t slot = cur_hdr_.ref_idx[cur_hdr_.primary_ref_frame] & 7u;
            if (ref_cdfs_[slot]) {
                *frame_cdf_ = *ref_cdfs_[slot];
            } else {
                frame_cdf_->init_non_coeff_cdfs();
                frame_cdf_->init_coeff_cdfs(qindex_to_ctx(cur_hdr_.base_q));
            }
        } else {
            frame_cdf_->init_non_coeff_cdfs();
            frame_cdf_->init_coeff_cdfs(qindex_to_ctx(cur_hdr_.base_q));
        }
        *saved_cdf_ = *frame_cdf_;
        frame_open_ = true;
    }

    // AV1 §5.11.1 Multi-Tile Group Decoding
    bool decode_tile_group(const uint8_t* data, size_t len, const Packet& pkt, VideoFrame& out) {
        if (!frame_open_) init_frame_buffers();

        const uint32_t num_tiles = std::max(1u, cur_hdr_.tile_cols * cur_hdr_.tile_rows);
        uint32_t tg_start = 0, tg_end = num_tiles - 1u;
        size_t hdr_bytes = 0;

        if (num_tiles > 1 && len > 0) {
            vp9_detail::BitReader br(data, len);
            const bool start_end_present = br.read(1) != 0;
            if (start_end_present) {
                const unsigned tile_bits = cur_hdr_.tile_cols_log2 + cur_hdr_.tile_rows_log2;
                tg_start = br.read(tile_bits);
                tg_end = br.read(tile_bits);
                if (tg_end >= num_tiles) tg_end = num_tiles - 1u;
                if (tg_start > tg_end) tg_start = tg_end;
            }
            br.byte_align();
            hdr_bytes = std::min(br.byte_pos(), len);
        }

        const uint8_t* ptr = data + hdr_bytes;
        size_t rem = len - hdr_bytes;

        if (!tile_cdf_) tile_cdf_ = std::make_unique<av1_detail::Av1CdfContext>();
        const uint32_t sb_mi = seq_.use_128x128 ? 32u : 16u;
        const int sb_bsl = seq_.use_128x128 ? 4 : 3;

        for (uint32_t tn = tg_start; tn <= tg_end; ++tn) {
            const bool last_tile = (tn == tg_end);
            size_t tile_sz = rem;
            if (!last_tile && cur_hdr_.tile_size_bytes > 0) {
                if (rem >= cur_hdr_.tile_size_bytes) {
                    tile_sz = static_cast<size_t>(av1_detail::read_le_n(ptr, cur_hdr_.tile_size_bytes)) + 1u;
                    ptr += cur_hdr_.tile_size_bytes;
                    rem -= cur_hdr_.tile_size_bytes;
                    if (tile_sz > rem) tile_sz = rem;
                } else {
                    tile_sz = rem;
                }
            }

            const uint32_t tr = tn / cur_hdr_.tile_cols;
            const uint32_t tc = tn % cur_hdr_.tile_cols;
            if (tr < cur_hdr_.tile_rows && tc < cur_hdr_.tile_cols) {
                *tile_cdf_ = *frame_cdf_;
                av1_detail::SymbolDecoder sd(ptr, tile_sz);

                TileState ts;
                ts.cur = &cur_frame_;
                ts.cdf = tile_cdf_.get();
                ts.mi_cols = cur_hdr_.mi_cols;
                ts.mi_rows = cur_hdr_.mi_rows;
                ts.tr0 = cur_hdr_.tile_row_starts[tr];
                ts.tr1 = std::min(cur_hdr_.tile_row_starts[tr + 1], cur_hdr_.mi_rows);
                ts.tc0 = cur_hdr_.tile_col_starts[tc];
                ts.tc1 = std::min(cur_hdr_.tile_col_starts[tc + 1], cur_hdr_.mi_cols);
                ts.mi_grid = &mi_grid_;
                ts.cdef_grid = &cdef_grid_;
                ts.cdef_cols = (cur_hdr_.w + 63u) >> 6;
                ts.cdef_rows = (cur_hdr_.h + 63u) >> 6;
                ts.above_part.assign(cur_hdr_.mi_cols, 0);
                ts.left_part.assign(cur_hdr_.mi_rows, 0);
                ts.above_nz_y.assign(cur_hdr_.mi_cols, 0);
                ts.left_nz_y.assign(cur_hdr_.mi_rows, 0);
                ts.above_nz_u.assign((cur_hdr_.mi_cols + 1u) >> 1, 0);
                ts.left_nz_u.assign((cur_hdr_.mi_rows + 1u) >> 1, 0);
                ts.above_nz_v.assign((cur_hdr_.mi_cols + 1u) >> 1, 0);
                ts.left_nz_v.assign((cur_hdr_.mi_rows + 1u) >> 1, 0);

                for (uint32_t r = ts.tr0; r < ts.tr1; r += sb_mi) {
                    std::fill(ts.left_part.begin() + r, ts.left_part.begin() + std::min(r + sb_mi, ts.tr1), uint8_t(0));
                    std::fill(ts.left_nz_y.begin() + r, ts.left_nz_y.begin() + std::min(r + sb_mi, ts.tr1), uint8_t(0));
                    for (uint32_t c = ts.tc0; c < ts.tc1; c += sb_mi) {
                        decode_partition(ts, sd, r, c, sb_bsl);
                    }
                }

                if (!cur_hdr_.disable_frame_end_update_cdf && tn == cur_hdr_.context_update_tile_id) {
                    *saved_cdf_ = *tile_cdf_;
                }
            }

            ptr += tile_sz;
            rem -= tile_sz;
        }

        if (tg_end + 1u >= num_tiles) {
            // Apply CDEF directional deringing filter (§7.15)
            if (seq_.enable_cdef && !cur_hdr_.coded_lossless && !cur_hdr_.allow_intrabc) {
                apply_cdef();
            }

            // Update 8-slot DPB & persistent CDFs
            for (int i = 0; i < 8; ++i) {
                if (cur_hdr_.refresh_flags & (1u << i)) {
                    ref_pool_[static_cast<size_t>(i)] = cur_frame_;
                    ref_order_hint_[static_cast<size_t>(i)] = cur_hdr_.order_hint;
                    if (!ref_cdfs_[static_cast<size_t>(i)]) {
                        ref_cdfs_[static_cast<size_t>(i)] = std::make_unique<av1_detail::Av1CdfContext>();
                    }
                    *ref_cdfs_[static_cast<size_t>(i)] = *saved_cdf_;
                }
            }
            frame_open_ = false;
            return emit_frame(cur_frame_, pkt, out);
        }
        return false;
    }

    // AV1 §5.11.4 Recursive 64x64 / 128x128 Partition Tree (including extended partitions)
    void decode_partition(TileState& ts, av1_detail::SymbolDecoder& sd,
                          uint32_t r, uint32_t c, int bsl) {
        if (r >= ts.tr1 || c >= ts.tc1) return;
        const uint32_t num_mi = 2u << bsl; // MI=4px: bsl 0->2 (8px), 1->4 (16px), 2->8 (32px), 3->16 (64px), 4->32 (128px)
        const uint32_t half = num_mi >> 1;
        const uint32_t quarter = num_mi >> 2;
        const bool has_rows = (r + half) < ts.tr1;
        const bool has_cols = (c + half) < ts.tc1;

        const bool upd = !cur_hdr_.disable_cdf_update;
        int part = av1_detail::PART_NONE;
        if (sd.eof()) {
            part = (has_rows && has_cols) ? av1_detail::PART_NONE : (bsl > 0 ? av1_detail::PART_SPLIT : av1_detail::PART_NONE);
        } else {
            uint8_t above = 0, left = 0;
            for (uint32_t i = 0; i < num_mi && (c + i) < ts.tc1; ++i) above |= (ts.above_part[c + i] >> bsl) & 1u;
            for (uint32_t i = 0; i < num_mi && (r + i) < ts.tr1; ++i) left |= (ts.left_part[r + i] >> bsl) & 1u;
            const int pctx = bsl * 4 + static_cast<int>(left) * 2 + static_cast<int>(above);
            uint16_t* cdf = ts.cdf->partition_cdf[pctx];
            const int nsyms = (bsl == 0) ? 4 : ((bsl == 4) ? 8 : 10);

            if (has_rows && has_cols) {
                part = sd.read_symbol(cdf, nsyms, upd);
            } else if (!has_rows && has_cols) {
                uint16_t split_cdf[3] = { static_cast<uint16_t>(std::clamp<int>(cdf[1], 1, 32767)), 32768, 0 };
                part = sd.read_symbol(split_cdf, 2, false) ? av1_detail::PART_SPLIT : av1_detail::PART_HORZ;
            } else if (has_rows && !has_cols) {
                uint16_t split_cdf[3] = { static_cast<uint16_t>(std::clamp<int>(cdf[2], 1, 32767)), 32768, 0 };
                part = sd.read_symbol(split_cdf, 2, false) ? av1_detail::PART_SPLIT : av1_detail::PART_VERT;
            } else {
                part = av1_detail::PART_SPLIT;
            }
        }

        switch (part) {
        case av1_detail::PART_NONE:
            decode_block(ts, sd, r, c, num_mi, num_mi);
            break;
        case av1_detail::PART_HORZ:
            decode_block(ts, sd, r, c, num_mi, half);
            if (has_rows) decode_block(ts, sd, r + half, c, num_mi, half);
            break;
        case av1_detail::PART_VERT:
            decode_block(ts, sd, r, c, half, num_mi);
            if (has_cols) decode_block(ts, sd, r, c + half, half, num_mi);
            break;
        case av1_detail::PART_SPLIT:
            if (bsl == 0) {
                decode_block(ts, sd, r, c, 1, 1);
                if (c + 1 < ts.tc1) decode_block(ts, sd, r, c + 1, 1, 1);
                if (r + 1 < ts.tr1) decode_block(ts, sd, r + 1, c, 1, 1);
                if (r + 1 < ts.tr1 && c + 1 < ts.tc1) decode_block(ts, sd, r + 1, c + 1, 1, 1);
            } else {
                decode_partition(ts, sd, r, c, bsl - 1);
                decode_partition(ts, sd, r, c + half, bsl - 1);
                decode_partition(ts, sd, r + half, c, bsl - 1);
                decode_partition(ts, sd, r + half, c + half, bsl - 1);
            }
            break;
        case av1_detail::PART_HORZ_A:
            decode_block(ts, sd, r, c, half, half);
            if (has_cols) decode_block(ts, sd, r, c + half, half, half);
            if (has_rows) decode_block(ts, sd, r + half, c, num_mi, half);
            break;
        case av1_detail::PART_HORZ_B:
            decode_block(ts, sd, r, c, num_mi, half);
            if (has_rows) {
                decode_block(ts, sd, r + half, c, half, half);
                if (has_cols) decode_block(ts, sd, r + half, c + half, half, half);
            }
            break;
        case av1_detail::PART_VERT_A:
            decode_block(ts, sd, r, c, half, half);
            if (has_rows) decode_block(ts, sd, r + half, c, half, half);
            if (has_cols) decode_block(ts, sd, r, c + half, half, num_mi);
            break;
        case av1_detail::PART_VERT_B:
            decode_block(ts, sd, r, c, half, num_mi);
            if (has_cols) {
                decode_block(ts, sd, r, c + half, half, half);
                if (has_rows) decode_block(ts, sd, r + half, c + half, half, half);
            }
            break;
        case av1_detail::PART_HORZ_4:
            for (uint32_t i = 0; i < 4; ++i)
                if (r + i * quarter < ts.tr1) decode_block(ts, sd, r + i * quarter, c, num_mi, quarter);
            break;
        case av1_detail::PART_VERT_4:
            for (uint32_t i = 0; i < 4; ++i)
                if (c + i * quarter < ts.tc1) decode_block(ts, sd, r, c + i * quarter, quarter, num_mi);
            break;
        default:
            decode_block(ts, sd, r, c, num_mi, num_mi);
            break;
        }
    }

    static uint8_t part_mask_for_dim(uint32_t dim_px) {
        if (dim_px >= 128) return 0x00u;
        if (dim_px >= 64)  return 0x10u;
        if (dim_px >= 32)  return 0x18u;
        if (dim_px >= 16)  return 0x1Cu;
        if (dim_px >= 8)   return 0x1Eu;
        return 0x1Fu;
    }

    int decode_mv_comp(av1_detail::Av1CdfContext& cdf, av1_detail::SymbolDecoder& sd,
                       int comp, bool hp, bool upd) const {
        const int sign = sd.read_symbol(cdf.mv_sign_cdf[comp], 2, upd);
        const int cls = sd.read_symbol(cdf.mv_class_cdf[comp], 11, upd);
        int mag = 0;
        if (cls == 0) {
            const int d = sd.read_symbol(cdf.mv_class0_bit_cdf[comp], 2, upd);
            const int fr = cur_hdr_.force_integer_mv ? 3 : sd.read_symbol(cdf.mv_class0_fr_cdf[comp][d], 4, upd);
            const int hpb = (hp && !cur_hdr_.force_integer_mv) ? sd.read_symbol(cdf.mv_class0_hp_cdf[comp], 2, upd) : 1;
            mag = ((d << 3) | (fr << 1) | hpb) + 1;
        } else {
            int d = 0;
            for (int i = 0; i < cls && i < 10; ++i) d |= sd.read_symbol(cdf.mv_bits_cdf[comp][i], 2, upd) << i;
            const int fr = cur_hdr_.force_integer_mv ? 3 : sd.read_symbol(cdf.mv_fr_cdf[comp], 4, upd);
            const int hpb = (hp && !cur_hdr_.force_integer_mv) ? sd.read_symbol(cdf.mv_hp_cdf[comp], 2, upd) : 1;
            mag = ((d << 3) | (fr << 1) | hpb) + (1 << (cls + 3)) + 1;
        }
        return sign ? -mag : mag;
    }

    // AV1 Coefficient Block Decoding (txb_skip, eob_pt, coeff_base_eob, coeff_base, coeff_br, sign, golomb)
    void decode_tx_block(TileState& ts, av1_detail::SymbolDecoder& sd,
                         int plane, int tx_size, int tx_type,
                         uint32_t x4, uint32_t y4, int16_t dq_dc, int16_t dq_ac,
                         uint8_t* dst, ptrdiff_t stride) {
        const bool upd = !cur_hdr_.disable_cdf_update;
        const int n = 4 << tx_size; // 4, 8, 16, 32
        const int n_coefs = n * n;
        const int pt = (plane == 0) ? 0 : 1;
        auto& above_nz = (plane == 0) ? ts.above_nz_y : (plane == 1 ? ts.above_nz_u : ts.above_nz_v);
        auto& left_nz  = (plane == 0) ? ts.left_nz_y  : (plane == 1 ? ts.left_nz_u  : ts.left_nz_v);
        const uint32_t step4 = 1u << tx_size;

        int skip_ctx = 0;
        for (uint32_t i = 0; i < step4 && (x4 + i) < above_nz.size(); ++i) skip_ctx += above_nz[x4 + i];
        for (uint32_t i = 0; i < step4 && (y4 + i) < left_nz.size(); ++i) skip_ctx += left_nz[y4 + i];
        skip_ctx = std::clamp(skip_ctx, 0, 12);

        if (sd.eof() || sd.read_symbol(ts.cdf->txb_skip_cdf[tx_size][skip_ctx], 2, upd) != 0) {
            for (uint32_t i = 0; i < step4 && (x4 + i) < above_nz.size(); ++i) above_nz[x4 + i] = 0;
            for (uint32_t i = 0; i < step4 && (y4 + i) < left_nz.size(); ++i) left_nz[y4 + i] = 0;
            return;
        }

        // Decode EOB via eob_pt + eob_extra + extra bits (§5.11.39)
        int eob_pt = 1;
        if (tx_size == 0) eob_pt = 1 + sd.read_symbol(ts.cdf->eob_pt_16_cdf[pt][0], 5, upd);
        else if (tx_size == 1) eob_pt = 1 + sd.read_symbol(ts.cdf->eob_pt_64_cdf[pt][0], 7, upd);
        else if (tx_size == 2) eob_pt = 1 + sd.read_symbol(ts.cdf->eob_pt_256_cdf[pt][0], 9, upd);
        else eob_pt = 1 + sd.read_symbol(ts.cdf->eob_pt_1024_cdf[pt], 11, upd);

        int eob = 1;
        if (eob_pt <= 2) {
            eob = eob_pt;
        } else {
            const int bits = eob_pt - 2;
            const int eextra = sd.read_symbol(ts.cdf->eob_extra_cdf[tx_size][pt][std::min(bits - 1, 8)], 2, upd);
            eob = (1 << bits) + (eextra << (bits - 1));
            for (int b = bits - 2; b >= 0; --b) eob |= sd.read_bool() << b;
            eob += 1;
        }
        eob = std::clamp(eob, 1, n_coefs);

        const auto& scan = vp9_detail::scan_tables().scan[tx_size];
        int32_t levels[1024]{};

        // Reverse scan for base levels & br levels
        for (int c = eob - 1; c >= 0; --c) {
            if (sd.eof()) break;
            const int pos = scan[static_cast<size_t>(c)];
            const int r = pos / n, col = pos % n;
            int lev = 0;
            if (c == eob - 1) {
                const int ectx = (c == 0) ? 0 : ((c <= n_coefs / 8) ? 1 : ((c <= n_coefs / 4) ? 2 : 3));
                lev = 1 + sd.read_symbol(ts.cdf->coeff_base_eob_cdf[tx_size][pt][ectx], 3, upd);
            } else {
                int nb_sum = 0;
                if (col + 1 < n) nb_sum += std::min<int>(3, levels[r * n + col + 1]);
                if (r + 1 < n) nb_sum += std::min<int>(3, levels[(r + 1) * n + col]);
                if (col + 1 < n && r + 1 < n) nb_sum += std::min<int>(3, levels[(r + 1) * n + col + 1]);
                const int bctx = std::clamp((nb_sum + 1) >> 1, 0, 41);
                lev = sd.read_symbol(ts.cdf->coeff_base_cdf[tx_size][pt][bctx], 4, upd);
            }
            if (lev == 3) {
                const int br_ctx = std::clamp((c == 0) ? 0 : (1 + (c % 20)), 0, 20);
                for (int idx = 0; idx < 4; ++idx) {
                    const int k = sd.read_symbol(ts.cdf->coeff_br_cdf[tx_size][pt][br_ctx], 4, upd);
                    lev += k;
                    if (k < 3) break;
                }
            }
            levels[pos] = lev;
        }

        // Forward scan for signs, Golomb remainder, and dequantization
        int32_t qcoef[1024]{};
        bool any_nz = false;
        for (int c = 0; c < eob; ++c) {
            const int pos = scan[static_cast<size_t>(c)];
            int32_t lev = levels[pos];
            if (lev == 0) continue;
            any_nz = true;
            const int sign = (c == 0) ? sd.read_symbol(ts.cdf->dc_sign_cdf[pt][0], 2, upd) : sd.read_bool();
            if (lev >= 15) {
                lev += static_cast<int32_t>(sd.read_golomb());
            }
            const int dq = (c == 0) ? dq_dc : dq_ac;
            const int32_t deq = static_cast<int32_t>((static_cast<int64_t>(lev) * dq) / ((tx_size == 3) ? 2 : 1));
            qcoef[pos] = sign ? -deq : deq;
        }

        const uint8_t nz = any_nz ? 1u : 0u;
        for (uint32_t i = 0; i < step4 && (x4 + i) < above_nz.size(); ++i) above_nz[x4 + i] = nz;
        for (uint32_t i = 0; i < step4 && (y4 + i) < left_nz.size(); ++i) left_nz[y4 + i] = nz;

        if (any_nz) {
            vp9_detail::itxfm_add(dst, stride, qcoef, tx_size, tx_type, cur_hdr_.coded_lossless);
        }
    }

    // Motion compensation (single + compound) via shared dsp_ops().mc_bilinear_row
    static void mc_block(const YuvFrame& ref, uint8_t* dst_y, ptrdiff_t y_stride,
                         uint8_t* dst_u, uint8_t* dst_v, ptrdiff_t c_stride,
                         uint32_t x0, uint32_t y0, uint32_t bw, uint32_t bh,
                         int mvx_8th, int mvy_8th, bool compound_avg) {
        const int mvx16 = mvx_8th * 2;
        const int mvy16 = mvy_8th * 2;
        const int ix = static_cast<int>(x0) + (mvx16 >> 4);
        const int iy = static_cast<int>(y0) + (mvy16 >> 4);
        const int fx = mvx16 & 15, fy = mvy16 & 15;
        const int max_x = std::max(0, static_cast<int>(ref.w) - 1);
        const int max_y = std::max(0, static_cast<int>(ref.h) - 1);
        const ptrdiff_t ry_s = static_cast<ptrdiff_t>(ref.y_stride);
        uint8_t r0[130], r1[130], tmp[128];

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
            uint8_t cr0[66], cr1[66], ctmp[64];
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

    // Decode a leaf coding block (4x4 up to 128x128 in 4px MI coordinates)
    void decode_block(TileState& ts, av1_detail::SymbolDecoder& sd,
                      uint32_t r, uint32_t c, uint32_t bw_mi, uint32_t bh_mi) {
        if (r >= ts.tr1 || c >= ts.tc1) return;
        const uint32_t bw = bw_mi * 4u;
        const uint32_t bh = bh_mi * 4u;
        const uint32_t x0 = c * 4u;
        const uint32_t y0 = r * 4u;
        const uint32_t cx0 = x0 >> 1;
        const uint32_t cy0 = y0 >> 1;
        const bool upd = !cur_hdr_.disable_cdf_update;
        const bool is_intra_frame = (cur_hdr_.frame_type == 0 || cur_hdr_.frame_type == 2);

        const bool has_above = (r > ts.tr0);
        const bool has_left = (c > ts.tc0);
        const MiInfo* above_mi = has_above ? &(*ts.mi_grid)[static_cast<size_t>(r - 1) * ts.mi_cols + c] : nullptr;
        const MiInfo* left_mi  = has_left  ? &(*ts.mi_grid)[static_cast<size_t>(r) * ts.mi_cols + (c - 1)] : nullptr;

        MiInfo info{};

        // Skip flag
        if (!sd.eof()) {
            const int sctx = (above_mi ? above_mi->skip : 0) + (left_mi ? left_mi->skip : 0);
            info.skip = static_cast<uint8_t>(sd.read_symbol(ts.cdf->skip_cdf[sctx], 2, upd));
        }

        // CDEF index (coded once per 64x64 unit on first non-skip block)
        if (seq_.enable_cdef && !cur_hdr_.coded_lossless && !cur_hdr_.allow_intrabc && !info.skip) {
            const uint32_t cdef_r = y0 >> 6;
            const uint32_t cdef_c = x0 >> 6;
            if (cdef_r < ts.cdef_rows && cdef_c < ts.cdef_cols) {
                int8_t& cidx = (*ts.cdef_grid)[static_cast<size_t>(cdef_r) * ts.cdef_cols + cdef_c];
                if (cidx < 0) {
                    cidx = (!sd.eof() && cur_hdr_.cdef_bits > 0)
                         ? static_cast<int8_t>(sd.read_lit(static_cast<unsigned>(cur_hdr_.cdef_bits)))
                         : 0;
                }
            }
        }

        // Intra vs Inter
        bool is_inter = false;
        if (!is_intra_frame && !sd.eof()) {
            const int ictx = ((above_mi && above_mi->ref[0] == 0) ? 1 : 0) + ((left_mi && left_mi->ref[0] == 0) ? 2 : 0);
            is_inter = sd.read_symbol(ts.cdf->is_inter_cdf[ictx], 2, upd) != 0;
        }

        int angle_delta_y = 0;
        int angle_delta_uv = 0;

        if (!is_inter) {
            info.ref[0] = 0; info.ref[1] = 0;
            if (!sd.eof()) {
                if (is_intra_frame) {
                    const int am = above_mi ? (above_mi->mode % 13) : 0;
                    const int lm = left_mi ? (left_mi->mode % 13) : 0;
                    info.mode = static_cast<uint8_t>(sd.read_symbol(ts.cdf->kf_y_mode_cdf[am][lm], 13, upd));
                } else {
                    const int sg = (bw >= 64 || bh >= 64) ? 3 : ((bw >= 32 || bh >= 32) ? 2 : ((bw >= 16 || bh >= 16) ? 1 : 0));
                    info.mode = static_cast<uint8_t>(sd.read_symbol(ts.cdf->y_mode_cdf[sg], 13, upd));
                }
                if (info.mode >= 1 && info.mode <= 8 && std::min(bw, bh) >= 8 && !sd.eof()) {
                    angle_delta_y = sd.read_symbol(ts.cdf->angle_delta_cdf[info.mode - 1], 7, upd) - 3;
                }
                if (!seq_.mono_chrome && !sd.eof()) {
                    const int uv_sym = sd.read_symbol(ts.cdf->uv_mode_cdf[0][info.mode % 13], 13, upd);
                    info.uv_mode = static_cast<uint8_t>(uv_sym % 13);
                    if (info.uv_mode >= 1 && info.uv_mode <= 8 && std::min(bw, bh) >= 16 && !sd.eof()) {
                        angle_delta_uv = sd.read_symbol(ts.cdf->angle_delta_cdf[info.uv_mode - 1], 7, upd) - 3;
                    }
                }
            }
        } else {
            // Inter reference selection (single / compound) & MV decoding
            bool is_comp = false;
            if (cur_hdr_.reference_select && std::min(bw, bh) >= 8 && !sd.eof()) {
                is_comp = sd.read_symbol(ts.cdf->comp_mode_cdf[2], 2, upd) != 0;
            }
            if (!is_comp) {
                int b0 = sd.eof() ? 0 : sd.read_symbol(ts.cdf->single_ref_cdf[0][0], 2, upd);
                if (!b0) {
                    int b1 = sd.eof() ? 0 : sd.read_symbol(ts.cdf->single_ref_cdf[0][1], 2, upd);
                    info.ref[0] = b1 ? 2 : 1; // LAST2 : LAST
                } else {
                    int b2 = sd.eof() ? 0 : sd.read_symbol(ts.cdf->single_ref_cdf[0][2], 2, upd);
                    info.ref[0] = b2 ? 7 : 4; // ALTREF : GOLDEN
                }
                info.ref[1] = 0;
            } else {
                info.ref[0] = 1; // LAST
                int cb = sd.eof() ? 0 : sd.read_symbol(ts.cdf->comp_ref_cdf[0], 2, upd);
                info.ref[1] = cb ? 7 : 4; // ALTREF : GOLDEN
            }

            // Spatial MV predictor from above/left
            int16_t pred_x = 0, pred_y = 0;
            if (left_mi && left_mi->ref[0] > 0) { pred_x = left_mi->mv_x[0]; pred_y = left_mi->mv_y[0]; }
            else if (above_mi && above_mi->ref[0] > 0) { pred_x = above_mi->mv_x[0]; pred_y = above_mi->mv_y[0]; }

            const bool is_new = !sd.eof() && (sd.read_symbol(ts.cdf->newmv_cdf[0], 2, upd) == 0);
            const bool is_zero = !is_new && !sd.eof() && (sd.read_symbol(ts.cdf->zeromv_cdf[0], 2, upd) == 0);
            for (int ri = 0; ri < (is_comp ? 2 : 1); ++ri) {
                if (is_zero) {
                    info.mv_x[ri] = 0; info.mv_y[ri] = 0;
                } else if (!is_new) {
                    info.mv_x[ri] = pred_x; info.mv_y[ri] = pred_y;
                } else {
                    int dvx = 0, dvy = 0;
                    if (!sd.eof()) {
                        const int joint = sd.read_symbol(ts.cdf->mv_joint_cdf, 4, upd);
                        if (joint >= 2) dvy = decode_mv_comp(*ts.cdf, sd, 0, cur_hdr_.allow_hp_mv, upd);
                        if (joint == 1 || joint == 3) dvx = decode_mv_comp(*ts.cdf, sd, 1, cur_hdr_.allow_hp_mv, upd);
                    }
                    info.mv_x[ri] = static_cast<int16_t>(std::clamp<int>(pred_x + dvx, -16384, 16383));
                    info.mv_y[ri] = static_cast<int16_t>(std::clamp<int>(pred_y + dvy, -16384, 16383));
                }
            }

            // Motion Compensation via dsp_ops().mc_bilinear_row
            const ptrdiff_t ys = static_cast<ptrdiff_t>(ts.cur->y_stride);
            const ptrdiff_t cs_s = static_cast<ptrdiff_t>(ts.cur->c_stride);
            uint8_t* dy = ts.cur->y.data() + static_cast<ptrdiff_t>(y0) * ys + static_cast<ptrdiff_t>(x0);
            uint8_t* du = ts.cur->u.data() + static_cast<ptrdiff_t>(cy0) * cs_s + static_cast<ptrdiff_t>(cx0);
            uint8_t* dv = ts.cur->v.data() + static_cast<ptrdiff_t>(cy0) * cs_s + static_cast<ptrdiff_t>(cx0);
            bool wrote = false;
            for (int ri = 0; ri < (is_comp ? 2 : 1); ++ri) {
                const uint8_t slot = cur_hdr_.ref_idx[(info.ref[ri] - 1) & 7] & 7u;
                const YuvFrame& rf = ref_pool_[slot];
                if (rf.w > 0 && rf.h > 0 && !rf.y.empty()) {
                    mc_block(rf, dy, ys, du, dv, cs_s, x0, y0, bw, bh, info.mv_x[ri], info.mv_y[ri], wrote);
                    wrote = true;
                }
            }
            if (!wrote) {
                av1_detail::predict_intra_block(ts.cur->y.data(), ts.cur->y_stride, x0, y0,
                                                std::min(bw, 64u), std::min(bh, 64u), 0, ts.cur->w, ts.cur->h);
            }
        }

        // Transform size (4x4, 8x8, 16x16, 32x32)
        int max_tx = 0;
        const uint32_t min_dim = std::min(bw, bh);
        if (min_dim >= 32) max_tx = 3;
        else if (min_dim >= 16) max_tx = 2;
        else if (min_dim >= 8) max_tx = 1;
        else max_tx = 0;

        int tx_size = max_tx;
        if (cur_hdr_.tx_mode == 0) {
            tx_size = 0;
        } else if (cur_hdr_.tx_mode == 2 && !info.skip && max_tx > 0 && !sd.eof()) {
            const int tctx = ((above_mi ? above_mi->tx_size : max_tx) + (left_mi ? left_mi->tx_size : max_tx) > max_tx) ? 1 : 0;
            if (max_tx == 1) tx_size = sd.read_symbol(ts.cdf->tx_size_8x8_cdf[tctx], 2, upd);
            else if (max_tx == 2) tx_size = sd.read_symbol(ts.cdf->tx_size_16x16_cdf[tctx], 3, upd);
            else tx_size = sd.read_symbol(ts.cdf->tx_size_32x32_cdf[tctx], 4, upd);
        }
        info.tx_size = static_cast<uint8_t>(tx_size);

        // Quantization
        const int16_t q_ydc = vp9_detail::dc_qlookup(cur_hdr_.base_q + cur_hdr_.dq_ydc);
        const int16_t q_yac = vp9_detail::ac_qlookup(cur_hdr_.base_q);
        const int16_t q_udc = vp9_detail::dc_qlookup(cur_hdr_.base_q + cur_hdr_.dq_udc);
        const int16_t q_uac = vp9_detail::ac_qlookup(cur_hdr_.base_q + cur_hdr_.dq_uac);
        const int16_t q_vdc = vp9_detail::dc_qlookup(cur_hdr_.base_q + cur_hdr_.dq_vdc);
        const int16_t q_vac = vp9_detail::ac_qlookup(cur_hdr_.base_q + cur_hdr_.dq_vac);

        // Reconstruct luma transform blocks (predict + residual inverse transform)
        const uint32_t tx_px = 4u << tx_size;
        const ptrdiff_t ys = static_cast<ptrdiff_t>(ts.cur->y_stride);
        const ptrdiff_t cs_s = static_cast<ptrdiff_t>(ts.cur->c_stride);
        for (uint32_t ty = 0; ty < bh; ty += tx_px) {
            for (uint32_t tx = 0; tx < bw; tx += tx_px) {
                const uint32_t px = x0 + tx;
                const uint32_t py = y0 + ty;
                if (!is_inter) {
                    const bool has_tr = (tx + tx_px < bw) || (ty == 0);
                    av1_detail::predict_intra_block(ts.cur->y.data(), ts.cur->y_stride,
                                                    px, py, tx_px, tx_px, info.mode,
                                                    ts.cur->w, ts.cur->h, has_tr, false, angle_delta_y);
                }
                if (!info.skip) {
                    uint8_t* dst = ts.cur->y.data() + static_cast<ptrdiff_t>(py) * ys + static_cast<ptrdiff_t>(px);
                    decode_tx_block(ts, sd, 0, tx_size, vp9_detail::DCT_DCT, px >> 2, py >> 2, q_ydc, q_yac, dst, ys);
                }
            }
        }

        // Reconstruct chroma (U, V) blocks (4:2:0)
        if (!seq_.mono_chrome && ((bw >= 8 && bh >= 8) || ((x0 & 4u) == 0 && (y0 & 4u) == 0))) {
            const uint32_t cw = std::max(4u, bw >> 1);
            const uint32_t ch = std::max(4u, bh >> 1);
            int uv_tx = std::min(tx_size, 2);
            while ((4u << uv_tx) > std::min(cw, ch) && uv_tx > 0) --uv_tx;
            const uint32_t uv_px = 4u << uv_tx;
            for (int p = 1; p <= 2; ++p) {
                uint8_t* plane_ptr = (p == 1) ? ts.cur->u.data() : ts.cur->v.data();
                const int16_t qdc = (p == 1) ? q_udc : q_vdc;
                const int16_t qac = (p == 1) ? q_uac : q_vac;
                for (uint32_t ty = 0; ty < ch; ty += uv_px) {
                    for (uint32_t tx = 0; tx < cw; tx += uv_px) {
                        const uint32_t px = (cx0 & ~3u) + tx;
                        const uint32_t py = (cy0 & ~3u) + ty;
                        if (px + uv_px > ts.cur->c_stride || py + uv_px > (ts.cur->u.size() / ts.cur->c_stride)) continue;
                        if (!is_inter) {
                            av1_detail::predict_intra_block(plane_ptr, ts.cur->c_stride,
                                                            px, py, uv_px, uv_px, info.uv_mode,
                                                            ts.cur->w >> 1, ts.cur->h >> 1, true, false, angle_delta_uv);
                        }
                        if (!info.skip) {
                            uint8_t* dst = plane_ptr + static_cast<ptrdiff_t>(py) * cs_s + static_cast<ptrdiff_t>(px);
                            decode_tx_block(ts, sd, p, uv_tx, vp9_detail::DCT_DCT, px >> 2, py >> 2, qdc, qac, dst, cs_s);
                        }
                    }
                }
            }
        }

        // Update partition contexts & MI grid
        const uint8_t amask = part_mask_for_dim(bw);
        const uint8_t lmask = part_mask_for_dim(bh);
        for (uint32_t i = 0; i < bw_mi && (c + i) < ts.mi_cols; ++i) ts.above_part[c + i] = amask;
        for (uint32_t i = 0; i < bh_mi && (r + i) < ts.mi_rows; ++i) ts.left_part[r + i] = lmask;
        for (uint32_t rr = r; rr < std::min(r + bh_mi, ts.mi_rows); ++rr) {
            for (uint32_t cc = c; cc < std::min(c + bw_mi, ts.mi_cols); ++cc) {
                (*ts.mi_grid)[static_cast<size_t>(rr) * ts.mi_cols + cc] = info;
            }
        }
    }

    // AV1 §7.15 CDEF Directional Deringing Filter over 64x64 units (8x8 luma, 4x4 chroma)
    void apply_cdef() {
        bool any_active = false;
        const int n_cdef = 1 << cur_hdr_.cdef_bits;
        for (int i = 0; i < n_cdef; ++i) {
            if (cur_hdr_.cdef_y_pri[i] || cur_hdr_.cdef_y_sec[i] ||
                cur_hdr_.cdef_uv_pri[i] || cur_hdr_.cdef_uv_sec[i]) {
                any_active = true;
                break;
            }
        }
        if (!any_active) return;

        const std::vector<uint8_t> src_y = cur_frame_.y;
        const std::vector<uint8_t> src_u = cur_frame_.u;
        const std::vector<uint8_t> src_v = cur_frame_.v;
        const ptrdiff_t ys = static_cast<ptrdiff_t>(cur_frame_.y_stride);
        const ptrdiff_t cs_s = static_cast<ptrdiff_t>(cur_frame_.c_stride);
        const uint32_t cw = (cur_frame_.w + 1u) >> 1;
        const uint32_t ch = (cur_frame_.h + 1u) >> 1;
        const uint32_t cdef_cols = (cur_frame_.w + 63u) >> 6;
        const uint32_t cdef_rows = (cur_frame_.h + 63u) >> 6;

        for (uint32_t br = 0; br < cdef_rows; ++br) {
            for (uint32_t bc = 0; bc < cdef_cols; ++bc) {
                const int8_t idx = cdef_grid_[static_cast<size_t>(br) * cdef_cols + bc];
                if (idx < 0) continue;
                const int ci = static_cast<int>(idx) & 7;
                const int y_pri = cur_hdr_.cdef_y_pri[ci];
                const int y_sec = cur_hdr_.cdef_y_sec[ci];
                const int uv_pri = cur_hdr_.cdef_uv_pri[ci];
                const int uv_sec = cur_hdr_.cdef_uv_sec[ci];
                if (y_pri == 0 && y_sec == 0 && uv_pri == 0 && uv_sec == 0) continue;

                const uint32_t y_base = br * 64u;
                const uint32_t x_base = bc * 64u;
                for (uint32_t y = y_base; y < std::min(y_base + 64u, cur_frame_.h); y += 8u) {
                    for (uint32_t x = x_base; x < std::min(x_base + 64u, cur_frame_.w); x += 8u) {
                        int var = 0;
                        int dir = 2;
                        if (x + 8u <= cur_frame_.w && y + 8u <= cur_frame_.h) {
                            dir = av1_detail::cdef_find_dir(src_y.data() + static_cast<ptrdiff_t>(y) * ys + static_cast<ptrdiff_t>(x),
                                                            ys, var);
                        }
                        const int adj_y_pri = (y_pri > 0)
                            ? ((y_pri * (4 + std::min(var >> 6, 12)) + 8) >> 4) : 0;
                        if (adj_y_pri > 0 || y_sec > 0) {
                            av1_detail::cdef_filter_block(src_y.data(), ys, cur_frame_.y.data(), ys,
                                                          x, y, cur_frame_.w, cur_frame_.h, 8, 8,
                                                          adj_y_pri, y_sec, dir, cur_hdr_.cdef_damping);
                        }
                        if (!seq_.mono_chrome && (uv_pri > 0 || uv_sec > 0)) {
                            av1_detail::cdef_filter_block(src_u.data(), cs_s, cur_frame_.u.data(), cs_s,
                                                          x >> 1, y >> 1, cw, ch, 4, 4,
                                                          uv_pri, uv_sec, dir, std::max(2, cur_hdr_.cdef_damping - 1));
                            av1_detail::cdef_filter_block(src_v.data(), cs_s, cur_frame_.v.data(), cs_s,
                                                          x >> 1, y >> 1, cw, ch, 4, 4,
                                                          uv_pri, uv_sec, dir, std::max(2, cur_hdr_.cdef_damping - 1));
                        }
                    }
                }
            }
        }
    }

    static bool emit_frame(const YuvFrame& f, const Packet& pkt, VideoFrame& out) {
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
    SeqHeader seq_;
    FrameHdr cur_hdr_;
    YuvFrame cur_frame_;
    bool frame_open_ = false;
    std::vector<MiInfo> mi_grid_;
    std::vector<int8_t> cdef_grid_;
    std::unique_ptr<av1_detail::Av1CdfContext> frame_cdf_;
    std::unique_ptr<av1_detail::Av1CdfContext> saved_cdf_;
    std::unique_ptr<av1_detail::Av1CdfContext> tile_cdf_;
    std::array<YuvFrame, 8> ref_pool_{};
    std::array<std::unique_ptr<av1_detail::Av1CdfContext>, 8> ref_cdfs_{};
    std::array<uint32_t, 8> ref_order_hint_{};
};

} // namespace media
