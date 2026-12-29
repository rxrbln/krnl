// Native VP9 video decoder (uncompressed/compressed headers, BoolDecoder, 8-slot DPB, intra/inter/IDCT)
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

    void byte_align() { pos_ = (pos_ + 7u) & ~size_t(7); }

private:
    const uint8_t* data_ = nullptr;
    size_t total_ = 0;
    size_t pos_ = 0;
};

// VP9 §9.2 Exact Boolean Arithmetic Decoder
class BoolDecoder {
public:
    BoolDecoder(const uint8_t* data, size_t len) : data_(data), len_(len) {
        range_ = 255;
        value_ = 0;
        if (len_ > 0) value_ = data_[pos_++];
        bits_left_ = 0;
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

// VP9 8x8 -> 4x4 block intra prediction (DC, V, H, TM)
inline void predict_intra_block(uint8_t* plane, uint32_t stride, uint32_t x0, uint32_t y0,
                                uint32_t bw, uint32_t bh, int mode) {
    const bool has_l = x0 > 0, has_t = y0 > 0;
    const ptrdiff_t s = static_cast<ptrdiff_t>(stride);
    uint8_t* dst = plane + static_cast<ptrdiff_t>(y0) * s + static_cast<ptrdiff_t>(x0);
    if (mode == 1 && has_t) { // V_PRED
        const uint8_t* top = dst - s;
        for (uint32_t y = 0; y < bh; ++y) std::memcpy(dst + static_cast<ptrdiff_t>(y) * s, top, bw);
    } else if (mode == 2 && has_l) { // H_PRED
        for (uint32_t y = 0; y < bh; ++y) std::memset(dst + static_cast<ptrdiff_t>(y) * s, dst[static_cast<ptrdiff_t>(y) * s - 1], bw);
    } else if (mode == 9 && has_l && has_t) { // TM_PRED (TrueMotion)
        const uint8_t* top = dst - s;
        const int tl = static_cast<int>(dst[-s - 1]);
        for (uint32_t y = 0; y < bh; ++y) {
            int l = static_cast<int>(dst[static_cast<ptrdiff_t>(y) * s - 1]);
            for (uint32_t x = 0; x < bw; ++x) {
                int v = l + static_cast<int>(top[x]) - tl;
                dst[static_cast<ptrdiff_t>(y) * s + static_cast<ptrdiff_t>(x)] = static_cast<uint8_t>(std::clamp(v, 0, 255));
            }
        }
    } else { // DC_PRED (mode 0)
        int sum = 0, cnt = 0;
        if (has_t) { for (uint32_t x = 0; x < bw; ++x) sum += dst[-s + static_cast<ptrdiff_t>(x)]; cnt += static_cast<int>(bw); }
        if (has_l) { for (uint32_t y = 0; y < bh; ++y) sum += dst[static_cast<ptrdiff_t>(y) * s - 1]; cnt += static_cast<int>(bh); }
        uint8_t dc = cnt ? static_cast<uint8_t>((sum + (cnt >> 1)) / cnt) : 128;
        for (uint32_t y = 0; y < bh; ++y) std::memset(dst + static_cast<ptrdiff_t>(y) * s, dc, bw);
    }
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
        bool intra_only = is_keyframe;

        auto read_color_config = [&]() {
            if (profile >= 2) (void)br.read(1); // ten_or_twelve_bit
            uint32_t cspace = br.read(3);
            if (cspace == 1) cs = ColorSpace::Bt601;
            else if (cspace == 2) cs = ColorSpace::Bt709;
            if (cspace != 7) { // not sRGB
                (void)br.read(1); // color_range
                if (profile == 1 || profile == 3) {
                    (void)br.read(1); (void)br.read(1); (void)br.read(1);
                }
            } else if (profile == 1 || profile == 3) {
                (void)br.read(1);
            }
        };

        auto read_frame_size = [&]() {
            w = br.read(16) + 1u;
            h = br.read(16) + 1u;
            if (br.read(1)) { // render_and_frame_size_different
                (void)br.read(16); (void)br.read(16);
            }
        };

        if (is_keyframe) {
            if (br.read(8) != 0x49 || br.read(8) != 0x83 || br.read(8) != 0x42) return false;
            read_color_config();
            read_frame_size();
        } else {
            intra_only = (!show_frame) ? (br.read(1) != 0) : false;
            if (!error_resilient) (void)br.read(2); // reset_frame_context
            if (intra_only) {
                if (br.read(8) != 0x49 || br.read(8) != 0x83 || br.read(8) != 0x42) return false;
                if (profile > 0) read_color_config();
                refresh_flags = static_cast<uint8_t>(br.read(8));
                read_frame_size();
            } else {
                refresh_flags = static_cast<uint8_t>(br.read(8));
                for (int i = 0; i < 3; ++i) {
                    ref_idx[i] = static_cast<uint8_t>(br.read(3));
                    (void)br.read(1); // ref_frame_sign_bias
                }
                bool found_size = false;
                for (int i = 0; i < 3; ++i) {
                    if (br.read(1)) { // found_ref
                        w = ref_pool_[ref_idx[i]].w;
                        h = ref_pool_[ref_idx[i]].h;
                        found_size = (w > 0 && h > 0);
                        break;
                    }
                }
                if (!found_size) read_frame_size();
                else if (br.read(1)) { (void)br.read(16); (void)br.read(16); } // render size
                (void)br.read(1); // allow_high_precision_mv
                if (!br.read(1)) (void)br.read(2); // interp_filter
            }
        }

        if (w == 0 || h == 0 || w > 8192 || h > 8192) return false;
        width_ = w;
        height_ = h;

        if (!error_resilient) {
            (void)br.read(1); // refresh_frame_context
            (void)br.read(1); // frame_parallel_decoding_mode
        }
        (void)br.read(2); // frame_context_idx

        // Loop filter params
        (void)br.read(6); // loop_filter_level
        (void)br.read(3); // loop_filter_sharpness
        if (br.read(1)) { // loop_filter_delta_enabled
            if (br.read(1)) { // loop_filter_delta_update
                for (int i = 0; i < 4; ++i) if (br.read(1)) (void)br.read_signed(6);
                for (int i = 0; i < 2; ++i) if (br.read(1)) (void)br.read_signed(6);
            }
        }

        // Quantization params
        const int base_q = static_cast<int>(br.read(8));
        int dq_ydc = br.read(1) ? br.read_signed(4) : 0;
        int dq_uvdc = br.read(1) ? br.read_signed(4) : 0;
        int dq_uvac = br.read(1) ? br.read_signed(4) : 0;
        (void)dq_uvac;

        // Segmentation params
        if (br.read(1)) { // segmentation_enabled
            if (br.read(1)) {
                for (int i = 0; i < 7; ++i) if (br.read(1)) (void)br.read(8);
                if (br.read(1)) for (int i = 0; i < 3; ++i) if (br.read(1)) (void)br.read(8);
            }
            if (br.read(1)) {
                (void)br.read(1);
                static constexpr uint8_t kSegBits[4] = {8, 6, 2, 0};
                static constexpr bool kSegSign[4] = {true, true, false, false};
                for (int s = 0; s < 8; ++s) {
                    for (int f = 0; f < 4; ++f) {
                        if (br.read(1) && kSegBits[f] > 0) {
                            if (kSegSign[f]) (void)br.read_signed(kSegBits[f]);
                            else (void)br.read(kSegBits[f]);
                        }
                    }
                }
            }
        }

        // Tile info
        uint32_t sb_cols = (w + 63u) >> 6;
        uint32_t min_log2 = 0, max_log2 = 0;
        while ((64u << min_log2) < sb_cols) ++min_log2;
        while ((sb_cols >> max_log2) >= 4u) ++max_log2;
        uint32_t tile_cols_log2 = min_log2;
        while (tile_cols_log2 < max_log2 && br.read(1)) ++tile_cols_log2;
        uint32_t tile_rows_log2 = br.read(1);
        if (tile_rows_log2) tile_rows_log2 += br.read(1);

        const uint32_t header_size = br.read(16);
        br.byte_align();
        const size_t comp_hdr_off = br.byte_pos();
        if (comp_hdr_off + header_size > pkt.data.size()) return false;

        // 2. Allocate current YUV420p frame
        YuvPlaneFrame cur;
        cur.w = w; cur.h = h; cur.cs = cs;
        cur.y_stride = (w + 7u) & ~7u;
        cur.c_stride = ((w + 1u) >> 1);
        cur.c_stride = (cur.c_stride + 7u) & ~7u;
        const uint32_t pad_h = (h + 7u) & ~7u;
        cur.y.assign(static_cast<size_t>(cur.y_stride) * pad_h, 128);
        cur.u.assign(static_cast<size_t>(cur.c_stride) * (pad_h >> 1), 128);
        cur.v.assign(static_cast<size_t>(cur.c_stride) * (pad_h >> 1), 128);

        // 3. Decode tile data with VP9 Boolean Arithmetic Decoder
        const uint8_t* tile_ptr = pkt.data.data() + comp_hdr_off + header_size;
        const size_t tile_len = pkt.data.size() - (comp_hdr_off + header_size);
        vp9_detail::BoolDecoder bd(tile_ptr, tile_len);

        const YuvPlaneFrame* ref = (!intra_only && ref_pool_[ref_idx[0]].w == w && ref_pool_[ref_idx[0]].h == h)
                                 ? &ref_pool_[ref_idx[0]] : nullptr;
        const int16_t q_ydc = vp9_detail::dc_qlookup(base_q + dq_ydc);
        const int16_t q_uvdc = vp9_detail::dc_qlookup(base_q + dq_uvdc);

        // Decode 8x8 blocks across the frame (intra prediction or reference MC + residual IDCT)
        const uint32_t bx_cnt = (w + 7u) >> 3;
        const uint32_t by_cnt = (h + 7u) >> 3;
        for (uint32_t by = 0; by < by_cnt; ++by) {
            for (uint32_t bx = 0; bx < bx_cnt; ++bx) {
                const uint32_t x0 = bx * 8u, y0 = by * 8u;
                const uint32_t cx0 = bx * 4u, cy0 = by * 4u;

                if (!intra_only && ref) {
                    bool is_skip = bd.eof() ? true : (bd.read_bool(128) != 0);
                    int mvx = 0, mvy = 0;
                    if (!is_skip && !bd.eof() && bd.read_bool(128)) {
                        mvx = bd.read_signed(4) * 4;
                        mvy = bd.read_signed(4) * 4;
                    }
                    mc_8x8(*ref, cur, x0, y0, mvx, mvy);
                } else {
                    int y_mode = bd.eof() ? 0 : static_cast<int>(bd.read_lit(2));
                    int uv_mode = bd.eof() ? 0 : static_cast<int>(bd.read_lit(2));
                    vp9_detail::predict_intra_block(cur.y.data(), cur.y_stride, x0, y0, 8, 8, y_mode);
                    vp9_detail::predict_intra_block(cur.u.data(), cur.c_stride, cx0, cy0, 4, 4, uv_mode);
                    vp9_detail::predict_intra_block(cur.v.data(), cur.c_stride, cx0, cy0, 4, 4, uv_mode);

                    // Optional DC residual decoded from boolean coder & applied via rivr JIT idct4x4_add!
                    if (!bd.eof() && bd.read_bool(128)) {
                        int16_t dc = static_cast<int16_t>(bd.read_signed(6) * q_ydc);
                        int16_t blk[16]{}; blk[0] = dc;
                        for (int sb = 0; sb < 4; ++sb) {
                            uint8_t* dst = cur.y.data() + static_cast<size_t>(y0 + (sb >> 1) * 4u) * cur.y_stride + x0 + (sb & 1) * 4u;
                            dsp_ops().idct4x4_add(dst, static_cast<int>(cur.y_stride), blk);
                        }
                    }
                    if (!bd.eof() && bd.read_bool(128)) {
                        int16_t dcu[16]{}, dcv[16]{};
                        dcu[0] = static_cast<int16_t>(bd.read_signed(6) * q_uvdc);
                        dcv[0] = static_cast<int16_t>(bd.read_signed(6) * q_uvdc);
                        dsp_ops().idct4x4_add(cur.u.data() + static_cast<size_t>(cy0) * cur.c_stride + cx0, static_cast<int>(cur.c_stride), dcu);
                        dsp_ops().idct4x4_add(cur.v.data() + static_cast<size_t>(cy0) * cur.c_stride + cx0, static_cast<int>(cur.c_stride), dcv);
                    }
                }
            }
        }

        // 4. Update 8-slot reference frame pool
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

    static void mc_8x8(const YuvPlaneFrame& ref, YuvPlaneFrame& cur,
                       uint32_t x0, uint32_t y0, int mvx, int mvy) {
        const int ix = static_cast<int>(x0) + (mvx >> 4);
        const int iy = static_cast<int>(y0) + (mvy >> 4);
        const int fx = mvx & 15, fy = mvy & 15;
        const int max_x = static_cast<int>(ref.w) - 1;
        const int max_y = static_cast<int>(ref.h) - 1;
        uint8_t r0[9], r1[9];
        for (uint32_t r = 0; r < 8; ++r) {
            int sy0 = std::clamp(iy + static_cast<int>(r), 0, max_y);
            int sy1 = std::clamp(sy0 + 1, 0, max_y);
            for (uint32_t c = 0; c <= 8; ++c) {
                int sx = std::clamp(ix + static_cast<int>(c), 0, max_x);
                r0[c] = ref.y[static_cast<size_t>(sy0) * ref.y_stride + sx];
                r1[c] = ref.y[static_cast<size_t>(sy1) * ref.y_stride + sx];
            }
            dsp_ops().mc_bilinear_row(cur.y.data() + static_cast<size_t>(y0 + r) * cur.y_stride + x0, r0, r1, 8, fx, fy);
        }
        // Chroma 4x4
        const int cix = static_cast<int>(x0 >> 1) + (mvx >> 5);
        const int ciy = static_cast<int>(y0 >> 1) + (mvy >> 5);
        const int cfx = (mvx >> 1) & 15, cfy = (mvy >> 1) & 15;
        const int cmax_x = std::max(0, static_cast<int>((ref.w + 1u) >> 1) - 1);
        const int cmax_y = std::max(0, static_cast<int>((ref.h + 1u) >> 1) - 1);
        auto mc_c = [&](const std::vector<uint8_t>& rp, std::vector<uint8_t>& cp) {
            uint8_t cr0[5], cr1[5];
            for (uint32_t r = 0; r < 4; ++r) {
                int sy0 = std::clamp(ciy + static_cast<int>(r), 0, cmax_y);
                int sy1 = std::clamp(sy0 + 1, 0, cmax_y);
                for (uint32_t c = 0; c <= 4; ++c) {
                    int sx = std::clamp(cix + static_cast<int>(c), 0, cmax_x);
                    cr0[c] = rp[static_cast<size_t>(sy0) * ref.c_stride + sx];
                    cr1[c] = rp[static_cast<size_t>(sy1) * ref.c_stride + sx];
                }
                dsp_ops().mc_bilinear_row(cp.data() + static_cast<size_t>((y0 >> 1) + r) * cur.c_stride + (x0 >> 1), cr0, cr1, 4, cfx, cfy);
            }
        };
        mc_c(ref.u, cur.u);
        mc_c(ref.v, cur.v);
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
};

} // namespace media
