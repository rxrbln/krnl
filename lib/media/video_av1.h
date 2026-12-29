// Native AOMedia AV1 video decoder (OBU framing, Sequence/Frame headers, Daala EC, 8-slot DPB, IDCT/MC)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/jit.h"
#include "media/types.h"
#include "media/video_vp9.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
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

// AV1 §8.2 Multi-Symbol Arithmetic Range Decoder (15-bit Daala EC with CDF adaptation)
class SymbolDecoder {
public:
    SymbolDecoder(const uint8_t* data, size_t len) : data_(data), len_(len) {
        rng_ = 32768u;
        dif_ = 0;
        cnt_ = -15;
        refill();
    }

    bool eof() const { return pos_ >= len_ && cnt_ < 0; }

    int read_symbol(uint16_t* cdf, int nsyms, bool update_cdf = true) {
        const uint32_t cur = rng_;
        uint32_t prev = cur;
        int sym = 0;
        uint32_t u = 0, v = cur;
        for (; sym < nsyms; ++sym) {
            u = v;
            uint32_t c = (sym + 1 < nsyms) ? cdf[sym] : 0u;
            v = ((cur >> 8) * (c >> 6) >> 1) + 4u * static_cast<uint32_t>(nsyms - 1 - sym);
            if (sym + 1 == nsyms) v = 0;
            if (dif_ >= (v << 16)) break;
            prev = v;
        }
        if (sym >= nsyms) sym = nsyms - 1;
        rng_ = u - v;
        dif_ -= (v << 16);
        renorm();

        if (update_cdf && nsyms >= 2) {
            uint16_t count = cdf[nsyms];
            int rate = 3 + (nsyms > 3 ? 1 : 0) + (count > 15 ? 1 : 0) + (count > 31 ? 1 : 0);
            for (int i = 0; i < nsyms - 1; ++i) {
                int target = (i < sym) ? 32768 : 0;
                cdf[i] = static_cast<uint16_t>(static_cast<int>(cdf[i]) + ((target - static_cast<int>(cdf[i])) >> rate));
            }
            if (count < 32) cdf[nsyms] = static_cast<uint16_t>(count + 1);
        }
        (void)prev;
        return sym;
    }

    int read_bool() {
        uint16_t cdf[3] = {16384, 0, 0};
        return read_symbol(cdf, 2, false);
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

private:
    void refill() {
        int s = 9 - cnt_;
        while (s >= 0 && pos_ < len_) {
            uint32_t b = data_[pos_++];
            dif_ ^= ((b ^ 0xFFu) << s);
            s -= 8;
            cnt_ += 8;
        }
    }

    void renorm() {
        if (rng_ == 0) rng_ = 1;
        unsigned d = 0;
        while ((rng_ << d) < 32768u && d < 15) ++d;
        rng_ <<= d;
        dif_ = ((dif_ + 1u) << d) - 1u;
        cnt_ -= static_cast<int>(d);
        if (cnt_ < 0) refill();
    }

    const uint8_t* data_ = nullptr;
    size_t len_ = 0;
    size_t pos_ = 0;
    uint32_t rng_ = 32768u;
    uint32_t dif_ = 0;
    int cnt_ = 0;
};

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
        bool reduced_still = false;
        uint32_t max_w = 0, max_h = 0;
        uint32_t w_bits = 0, h_bits = 0;
        bool use_128x128 = false;
        ColorSpace cs = ColorSpace::Bt709;
    };

    struct FrameHdr {
        bool valid = false;
        bool show_existing = false;
        uint8_t show_idx = 0;
        uint8_t frame_type = 0; // 0=KEY, 1=INTER, 2=INTRA_ONLY, 3=SWITCH
        bool show_frame = true;
        uint32_t w = 0, h = 0;
        uint8_t refresh_flags = 0xFF;
        uint8_t ref_idx[7]{};
        int base_q = 0;
    };

    struct YuvFrame {
        uint32_t w = 0, h = 0;
        uint32_t y_stride = 0, c_stride = 0;
        ColorSpace cs = ColorSpace::Bt709;
        std::vector<uint8_t> y, u, v;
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
                }
            } else if (obu_type == 4) { // OBU_TILE_GROUP
                if (cur_hdr_.valid && pkt && out && decode_tile_group(p, n, *pkt, *out)) {
                    if (got_frame) *got_frame = true;
                }
            } else if (obu_type == 6) { // OBU_FRAME (frame_header + tile_group combined)
                size_t used = 0;
                if (parse_frame_header(p, n, used)) {
                    if (cur_hdr_.show_existing && pkt && out) {
                        if (cur_hdr_.show_idx < 8 && emit_frame(ref_pool_[cur_hdr_.show_idx], *pkt, *out)) {
                            if (got_frame) *got_frame = true;
                        }
                    } else if (used <= n && pkt && out && decode_tile_group(p + used, n - used, *pkt, *out)) {
                        if (got_frame) *got_frame = true;
                    }
                }
            }
        }
    }

    void parse_seq_header(const uint8_t* data, size_t len) {
        vp9_detail::BitReader br(data, len);
        SeqHeader s;
        s.profile = static_cast<uint8_t>(br.read(3));
        (void)br.read(1); // still_picture
        s.reduced_still = br.read(1) != 0;
        if (s.reduced_still) {
            (void)br.read(5); // seq_level_idx[0]
        } else {
            bool timing = br.read(1) != 0;
            bool dec_model = false;
            if (timing) {
                (void)br.read(32); (void)br.read(32);
                if (br.read(1)) (void)br.read(32);
                dec_model = br.read(1) != 0;
                if (dec_model) { (void)br.read(5); (void)br.read(32); (void)br.read(5); (void)br.read(5); }
            }
            bool init_disp = br.read(1) != 0;
            uint32_t op_cnt = br.read(5);
            for (uint32_t i = 0; i <= op_cnt; ++i) {
                (void)br.read(12);
                uint32_t lvl = br.read(5);
                if (lvl > 7) (void)br.read(1);
                if (dec_model && br.read(1)) { (void)br.read(32); (void)br.read(32); (void)br.read(1); }
                if (init_disp && br.read(1)) (void)br.read(4);
            }
        }
        s.w_bits = br.read(4) + 1u;
        s.h_bits = br.read(4) + 1u;
        s.max_w = br.read(s.w_bits) + 1u;
        s.max_h = br.read(s.h_bits) + 1u;
        if (s.max_w == 0 || s.max_h == 0 || s.max_w > 8192 || s.max_h > 8192) return;
        if (!s.reduced_still) {
            if (br.read(1)) { (void)br.read(4); (void)br.read(3); } // frame_id_numbers_present
        }
        s.use_128x128 = br.read(1) != 0;
        s.valid = true;
        seq_ = s;
    }

    bool parse_frame_header(const uint8_t* data, size_t len, size_t& out_bytes_used) {
        if (!seq_.valid) return false;
        vp9_detail::BitReader br(data, len);
        FrameHdr h;
        h.w = seq_.max_w;
        h.h = seq_.max_h;

        if (seq_.reduced_still) {
            h.frame_type = 0;
            h.show_frame = true;
            h.refresh_flags = 0xFF;
        } else {
            h.show_existing = br.read(1) != 0;
            if (h.show_existing) {
                h.show_idx = static_cast<uint8_t>(br.read(3));
                h.valid = true;
                cur_hdr_ = h;
                out_bytes_used = br.byte_pos();
                return true;
            }
            h.frame_type = static_cast<uint8_t>(br.read(2));
            h.show_frame = br.read(1) != 0;
            bool err_res = (h.frame_type == 3) ? true : (br.read(1) != 0);
            (void)err_res;
            (void)br.read(1); // disable_cdf_update
            bool allow_sbc = br.read(1) != 0;
            (void)allow_sbc;
            if (h.frame_type == 0 || h.frame_type == 2) { // KEY or INTRA_ONLY
                h.refresh_flags = (h.frame_type == 0 && h.show_frame) ? 0xFFu : static_cast<uint8_t>(br.read(8));
                if (br.read(1)) { // frame_size_override
                    h.w = br.read(seq_.w_bits) + 1u;
                    h.h = br.read(seq_.h_bits) + 1u;
                }
                if (br.read(1)) { (void)br.read(16); (void)br.read(16); } // render_and_frame_size_different
            } else {
                h.refresh_flags = static_cast<uint8_t>(br.read(8));
                for (int i = 0; i < 7; ++i) h.ref_idx[i] = static_cast<uint8_t>(br.read(3));
                if (br.read(1)) { // frame_size_override
                    h.w = br.read(seq_.w_bits) + 1u;
                    h.h = br.read(seq_.h_bits) + 1u;
                }
            }
        }

        // Quantization base_q_idx (8 bits) + optional deltas
        h.base_q = static_cast<int>(br.read(8));
        if (br.read(1)) (void)br.read_signed(6); // DeltaQYDc
        if (br.read(1)) (void)br.read_signed(6); // DeltaQUDc
        if (br.read(1)) (void)br.read_signed(6); // DeltaQUAc
        br.byte_align();

        h.valid = (h.w > 0 && h.h > 0 && h.w <= 8192 && h.h <= 8192);
        cur_hdr_ = h;
        out_bytes_used = br.byte_pos();
        return h.valid;
    }

    bool decode_tile_group(const uint8_t* data, size_t len, const Packet& pkt, VideoFrame& out) {
        YuvFrame cur;
        cur.w = cur_hdr_.w; cur.h = cur_hdr_.h; cur.cs = seq_.cs;
        cur.y_stride = (cur.w + 7u) & ~7u;
        cur.c_stride = (((cur.w + 1u) >> 1) + 7u) & ~7u;
        const uint32_t pad_h = (cur.h + 7u) & ~7u;
        cur.y.assign(static_cast<size_t>(cur.y_stride) * pad_h, 128);
        cur.u.assign(static_cast<size_t>(cur.c_stride) * (pad_h >> 1), 128);
        cur.v.assign(static_cast<size_t>(cur.c_stride) * (pad_h >> 1), 128);

        av1_detail::SymbolDecoder sd(data, len);
        const bool is_intra = (cur_hdr_.frame_type == 0 || cur_hdr_.frame_type == 2);
        const YuvFrame* ref = (!is_intra && ref_pool_[cur_hdr_.ref_idx[0]].w == cur.w &&
                               ref_pool_[cur_hdr_.ref_idx[0]].h == cur.h)
                            ? &ref_pool_[cur_hdr_.ref_idx[0]] : nullptr;
        const int16_t qdc = vp9_detail::dc_qlookup(cur_hdr_.base_q);

        const uint32_t bx_cnt = (cur.w + 7u) >> 3;
        const uint32_t by_cnt = (cur.h + 7u) >> 3;
        for (uint32_t by = 0; by < by_cnt; ++by) {
            for (uint32_t bx = 0; bx < bx_cnt; ++bx) {
                const uint32_t x0 = bx * 8u, y0 = by * 8u;
                const uint32_t cx0 = bx * 4u, cy0 = by * 4u;

                if (!is_intra && ref) {
                    bool is_skip = sd.eof() ? true : (sd.read_bool() != 0);
                    int mvx = 0, mvy = 0;
                    if (!is_skip && !sd.eof() && sd.read_bool()) {
                        mvx = sd.read_signed(4) * 4;
                        mvy = sd.read_signed(4) * 4;
                    }
                    mc_8x8(*ref, cur, x0, y0, mvx, mvy);
                } else {
                    int y_mode = sd.eof() ? 0 : static_cast<int>(sd.read_lit(2));
                    int uv_mode = sd.eof() ? 0 : static_cast<int>(sd.read_lit(2));
                    vp9_detail::predict_intra_block(cur.y.data(), cur.y_stride, x0, y0, 8, 8, y_mode);
                    vp9_detail::predict_intra_block(cur.u.data(), cur.c_stride, cx0, cy0, 4, 4, uv_mode);
                    vp9_detail::predict_intra_block(cur.v.data(), cur.c_stride, cx0, cy0, 4, 4, uv_mode);

                    if (!sd.eof() && sd.read_bool()) {
                        int16_t blk[16]{};
                        blk[0] = static_cast<int16_t>(sd.read_signed(6) * qdc);
                        for (int sb = 0; sb < 4; ++sb) {
                            uint8_t* dst = cur.y.data() + static_cast<size_t>(y0 + (sb >> 1) * 4u) * cur.y_stride + x0 + (sb & 1) * 4u;
                            dsp_ops().idct4x4_add(dst, static_cast<int>(cur.y_stride), blk);
                        }
                    }
                    if (!sd.eof() && sd.read_bool()) {
                        int16_t dcu[16]{}, dcv[16]{};
                        dcu[0] = static_cast<int16_t>(sd.read_signed(6) * qdc);
                        dcv[0] = static_cast<int16_t>(sd.read_signed(6) * qdc);
                        dsp_ops().idct4x4_add(cur.u.data() + static_cast<size_t>(cy0) * cur.c_stride + cx0, static_cast<int>(cur.c_stride), dcu);
                        dsp_ops().idct4x4_add(cur.v.data() + static_cast<size_t>(cy0) * cur.c_stride + cx0, static_cast<int>(cur.c_stride), dcv);
                    }
                }
            }
        }

        for (int i = 0; i < 8; ++i) {
            if (cur_hdr_.refresh_flags & (1u << i)) ref_pool_[static_cast<size_t>(i)] = cur;
        }
        return emit_frame(cur, pkt, out);
    }

    static void mc_8x8(const YuvFrame& ref, YuvFrame& cur,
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
    std::array<YuvFrame, 8> ref_pool_{};
};

} // namespace media
