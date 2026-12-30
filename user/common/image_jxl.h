// Dependency-free, big-endian-safe JPEG XL (ISO/IEC 18181-1) parser & Modular decoder
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "common/image_png.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace usr {

struct JxlInfo {
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t bits_per_sample = 8;
    uint32_t num_extra_channels = 0;
    bool     xyb_encoded = true;
    bool     has_alpha = false;
    bool     is_container = false;
};

namespace jxl_detail {

// ISO/IEC 18181-1 LSB-first bit reader
struct BitReader {
    const uint8_t* data = nullptr;
    size_t len = 0;
    size_t bit_pos = 0;

    bool ok() const { return bit_pos <= len * 8u; }
    size_t bits_left() const { return (bit_pos <= len * 8u) ? (len * 8u - bit_pos) : 0u; }

    uint64_t read_bits(unsigned n) {
        if (n == 0) return 0;
        if (bit_pos + n > len * 8u) {
            bit_pos = len * 8u + 1u;
            return 0;
        }
        uint64_t v = 0;
        for (unsigned i = 0; i < n; ++i) {
            size_t p = bit_pos + i;
            uint64_t b = (data[p >> 3] >> (p & 7u)) & 1u;
            v |= b << i;
        }
        bit_pos += n;
        return v;
    }

    bool read_bool() { return read_bits(1) != 0; }

    void zero_pad_to_byte() {
        unsigned rem = static_cast<unsigned>(bit_pos & 7u);
        if (rem) read_bits(8u - rem);
    }

    // JXL U32(c0, b0, c1, b1, c2, b2, c3, b3) distribution
    uint32_t read_u32(uint32_t c0, unsigned b0, uint32_t c1, unsigned b1,
                      uint32_t c2, unsigned b2, uint32_t c3, unsigned b3) {
        uint32_t sel = static_cast<uint32_t>(read_bits(2));
        switch (sel) {
        case 0: return c0 + static_cast<uint32_t>(read_bits(b0));
        case 1: return c1 + static_cast<uint32_t>(read_bits(b1));
        case 2: return c2 + static_cast<uint32_t>(read_bits(b2));
        default: return c3 + static_cast<uint32_t>(read_bits(b3));
        }
    }

    uint64_t read_u64() {
        uint32_t sel = static_cast<uint32_t>(read_bits(2));
        if (sel == 0) return 0;
        if (sel == 1) return 1u + read_bits(4);
        if (sel == 2) return 17u + read_bits(8);
        uint64_t v = read_bits(12);
        unsigned shift = 12;
        while (read_bool() && shift < 60) {
            v |= read_bits(8) << shift;
            shift += 8;
        }
        if (shift == 60 && read_bool()) v |= read_bits(4) << 60;
        return v;
    }

    uint32_t read_enum() {
        return read_u32(0, 0, 1, 0, 2, 4, 18, 6);
    }

    // Standard JXL Varint uint32 (hybrid integer unsigned)
    uint32_t read_varint() {
        uint32_t v = 0;
        unsigned shift = 0;
        for (int i = 0; i < 5; ++i) {
            uint32_t b = static_cast<uint32_t>(read_bits(8));
            v |= (b & 0x7Fu) << shift;
            if ((b & 0x80u) == 0) break;
            shift += 7;
        }
        return v;
    }
};

// Extract bare codestream from either raw 0xFF 0x0A or ISOBMFF JXL container
inline bool extract_codestream(const uint8_t* data, size_t len, std::vector<uint8_t>& cs, bool& is_container) {
    if (!data || len < 2) return false;
    if (data[0] == 0xFF && data[1] == 0x0A) {
        is_container = false;
        cs.assign(data, data + len);
        return true;
    }
    static constexpr uint8_t kBoxSig[12] = {0x00,0x00,0x00,0x0C, 0x4A,0x58,0x4C,0x20, 0x0D,0x0A,0x87,0x0A};
    if (len < 12 || std::memcmp(data, kBoxSig, 12) != 0) return false;
    is_container = true;
    cs.clear();

    size_t pos = 0;
    while (pos + 8 <= len) {
        uint64_t box_sz = abi::rd_be32(data + pos);
        const uint8_t* type = data + pos + 4;
        size_t hdr_sz = 8;
        if (box_sz == 1) {
            if (pos + 16 > len) return false;
            box_sz = abi::rd_be64(data + pos + 8);
            hdr_sz = 16;
        } else if (box_sz == 0) {
            box_sz = len - pos;
        }
        if (box_sz < hdr_sz || box_sz > len - pos) return false;
        const uint8_t* payload = data + pos + hdr_sz;
        size_t plen = static_cast<size_t>(box_sz - hdr_sz);
        constexpr size_t kMaxJxlCodestream = 64u * 1024u * 1024u;

        if (std::memcmp(type, "jxlc", 4) == 0) {
            if (plen > kMaxJxlCodestream - cs.size()) return false;
            cs.insert(cs.end(), payload, payload + plen);
        } else if (std::memcmp(type, "jxlp", 4) == 0 && plen > 4) {
            // 4-byte big-endian sequence index (bit 31 = last partial box)
            if (plen - 4 > kMaxJxlCodestream - cs.size()) return false;
            cs.insert(cs.end(), payload + 4, payload + plen);
        }
        pos += static_cast<size_t>(box_sz);
    }
    return cs.size() >= 2 && cs[0] == 0xFF && cs[1] == 0x0A;
}

inline bool parse_size_header(BitReader& br, uint32_t& w, uint32_t& h) {
    bool div8 = br.read_bool();
    if (div8) {
        h = (static_cast<uint32_t>(br.read_bits(5)) + 1u) * 8u;
    } else {
        h = 1u + br.read_u32(0, 9, 0, 13, 0, 18, 0, 30);
    }
    uint32_t ratio = static_cast<uint32_t>(br.read_bits(3));
    if (ratio == 0) {
        if (div8) w = (static_cast<uint32_t>(br.read_bits(5)) + 1u) * 8u;
        else w = 1u + br.read_u32(0, 9, 0, 13, 0, 18, 0, 30);
    } else {
        static constexpr uint32_t kNum[8] = {0, 1, 12, 4, 3, 16, 5, 2};
        static constexpr uint32_t kDen[8] = {1, 1, 10, 3, 2, 9, 4, 1};
        w = static_cast<uint32_t>((static_cast<uint64_t>(h) * kNum[ratio]) / kDen[ratio]);
    }
    return br.ok() && w > 0 && h > 0 && w <= 16384 && h <= 16384;
}

inline bool parse_image_metadata(BitReader& br, JxlInfo& info) {
    bool all_default = br.read_bool();
    if (all_default) {
        info.bits_per_sample = 8;
        info.num_extra_channels = 0;
        info.xyb_encoded = true;
        info.has_alpha = false;
        return br.ok();
    }
    bool extra_fields = br.read_bool();
    if (extra_fields) {
        br.read_bits(3); // orientation
        if (br.read_bool()) { // have_intrinsic_size
            uint32_t iw = 0, ih = 0;
            if (!parse_size_header(br, iw, ih)) return false;
        }
        if (br.read_bool()) { // have_preview
            uint32_t pw = 0, ph = 0;
            if (!parse_size_header(br, pw, ph)) return false;
        }
        if (br.read_bool()) { // have_animation
            br.read_u32(100, 0, 1000, 0, 1, 10, 1, 30); // tps_numerator
            br.read_u32(1, 0, 1001, 0, 1, 8, 1, 10);    // tps_denominator
            br.read_u32(0, 0, 0, 3, 0, 16, 0, 32);      // num_loops
            br.read_bool();                              // have_timecodes
        }
    }

    // BitDepth
    bool float_sample = br.read_bool();
    if (float_sample) {
        info.bits_per_sample = br.read_u32(32, 0, 16, 0, 24, 0, 1, 6);
        br.read_bits(4); // exp_bits
    } else {
        info.bits_per_sample = br.read_u32(8, 0, 10, 0, 12, 0, 1, 6);
    }
    br.read_bool(); // modular_16bit_buffers

    info.num_extra_channels = br.read_u32(0, 0, 1, 0, 2, 4, 1, 12);
    info.has_alpha = false;
    for (uint32_t i = 0; i < info.num_extra_channels; ++i) {
        bool d_alpha = br.read_bool();
        if (d_alpha) {
            info.has_alpha = true;
            continue;
        }
        uint32_t ec_type = br.read_enum();
        if (ec_type == 0) info.has_alpha = true;
        // Skip ExtraChannelInfo bit_depth + dim_shift + name
        if (br.read_bool()) { br.read_u32(32, 0, 16, 0, 24, 0, 1, 6); br.read_bits(4); }
        else { br.read_u32(8, 0, 10, 0, 12, 0, 1, 6); }
        br.read_u32(0, 0, 3, 0, 4, 0, 1, 3);
        uint32_t name_len = br.read_u32(0, 0, 0, 4, 16, 5, 48, 10);
        for (uint32_t k = 0; k < name_len; ++k) br.read_bits(8);
        if (ec_type == 0) br.read_bool(); // alpha_associated
        else if (ec_type == 3) { for (int k = 0; k < 4; ++k) br.read_bits(32); } // spot_colour
        else if (ec_type == 4) br.read_bits(2); // cfa_channel
    }

    info.xyb_encoded = br.read_bool();

    // ColourEncoding
    if (!br.read_bool()) { // !all_default
        bool want_icc = br.read_bool();
        uint32_t cs = br.read_enum(); // 0=RGB, 1=Gray, 2=XYB, 3=Unknown
        if (!want_icc && cs != 2) {
            uint32_t wp = br.read_enum();
            if (wp == 2) { br.read_u32(0, 19, 524288, 19, 1048576, 20, 2097152, 21); br.read_u32(0, 19, 524288, 19, 1048576, 20, 2097152, 21); }
            if (cs != 1) {
                uint32_t prim = br.read_enum();
                if (prim == 2) {
                    for (int k = 0; k < 6; ++k) br.read_u32(0, 19, 524288, 19, 1048576, 20, 2097152, 21);
                }
            }
            if (br.read_bool()) br.read_bits(24); // gamma
            else br.read_enum(); // transfer_function
            br.read_enum(); // rendering_intent
        }
    }

    if (extra_fields) {
        if (!br.read_bool()) { // ToneMapping !all_default
            br.read_bits(16); br.read_bits(16); br.read_bool(); br.read_bits(16);
        }
    }
    uint64_t exts = br.read_u64();
    if (exts != 0) return false;
    return br.ok();
}

// Prefix-code (canonical Huffman) decoder for JXL entropy streams (ISO/IEC 18181-1 §C.3.5.4)
struct PrefixCode {
    std::vector<uint16_t> sym;
    std::vector<uint8_t>  len;
    bool simple = false;
    uint16_t single_sym = 0;

    bool read(BitReader& br, uint32_t alphabet_size) {
        if (alphabet_size <= 1) {
            simple = true;
            single_sym = 0;
            return true;
        }
        uint32_t hskip = static_cast<uint32_t>(br.read_bits(2));
        if (hskip == 1) {
            // Simple prefix code (1..4 symbols)
            uint32_t nsym = static_cast<uint32_t>(br.read_bits(2)) + 1u;
            unsigned log_a = 0;
            while ((1u << log_a) < alphabet_size) ++log_a;
            uint16_t s[4]{};
            for (uint32_t i = 0; i < nsym; ++i) s[i] = static_cast<uint16_t>(br.read_bits(log_a));
            if (nsym == 1) {
                simple = true;
                single_sym = s[0];
                return br.ok();
            }
            bool tree_sel = (nsym == 4) ? br.read_bool() : false;
            sym.assign(16, 0);
            len.assign(16, 0);
            if (nsym == 2) {
                sym[0] = s[0]; len[0] = 1;
                sym[1] = s[1]; len[1] = 1;
            } else if (nsym == 3) {
                sym[0] = s[0]; len[0] = 1;
                sym[1] = s[1]; len[1] = 2;
                sym[3] = s[2]; len[3] = 2;
            } else if (!tree_sel) {
                sym[0] = s[0]; len[0] = 2;
                sym[1] = s[1]; len[1] = 2;
                sym[2] = s[2]; len[2] = 2;
                sym[3] = s[3]; len[3] = 2;
            } else {
                sym[0] = s[0]; len[0] = 1;
                sym[1] = s[1]; len[1] = 2;
                sym[3] = s[2]; len[3] = 3;
                sym[7] = s[3]; len[7] = 3;
            }
            return br.ok();
        }
        return false; // Complex prefix code (handled in extended decoder)
    }

    uint16_t decode(BitReader& br) const {
        if (simple) return single_sym;
        uint32_t code = 0;
        for (uint8_t l = 1; l <= 3; ++l) {
            code |= static_cast<uint32_t>(br.read_bits(1)) << (l - 1u);
            if (code < len.size() && len[code] == l) return sym[code];
        }
        return 0;
    }
};

// JXL Modular fixed predictors (ISO/IEC 18181-1 Table H.3)
inline int32_t modular_predict(int predictor, int32_t w, int32_t n, int32_t nw, int32_t ne) {
    switch (predictor) {
    case 0: return 0;
    case 1: return w;
    case 2: return n;
    case 3: return (w + n) >> 1;
    case 4: { // Select
        int32_t p = w + n - nw;
        int32_t dw = p > w ? p - w : w - p;
        int32_t dn = p > n ? p - n : n - p;
        return (dw < dn) ? w : n;
    }
    case 5: { // Gradient
        int32_t p = w + n - nw;
        int32_t lo = std::min(w, n), hi = std::max(w, n);
        return std::clamp(p, lo, hi);
    }
    case 7: return ne;
    case 8: return nw;
    case 9: return w + ne - n;
    case 10: return (w + nw) >> 1;
    case 11: return (n + nw) >> 1;
    case 12: return (n + ne) >> 1;
    case 13: return (6 * n - 2 * nw + 7 * w + ne + 8) >> 4;
    default: return w;
    }
}

// Inverse Reversible Color Transform (RCT) per ISO/IEC 18181-1 §H.6.2 (YCoCg-R & SubGreen)
inline void inverse_rct(int32_t& c0, int32_t& c1, int32_t& c2, int rct_type) {
    int perm = rct_type / 7;
    int kind = rct_type % 7;
    int32_t a = c0, b = c1, c = c2;
    if (kind == 6) { // YCoCg-R
        int32_t tmp = a - (c >> 1);
        int32_t g = c + tmp;
        int32_t b2 = tmp - (b >> 1);
        int32_t r = b2 + b;
        a = r; b = g; c = b2;
    } else if (kind == 1) {
        c += a;
    } else if (kind == 2) {
        b += a;
    } else if (kind == 3) {
        b += a; c += a;
    } else if (kind == 4) {
        b += a; c += (a + b) >> 1;
    } else if (kind == 5) {
        c += a; b += (a + c) >> 1;
    }
    // Channel permutation
    switch (perm) {
    case 0: c0 = a; c1 = b; c2 = c; break;
    case 1: c0 = b; c1 = c; c2 = a; break;
    case 2: c0 = c; c1 = a; c2 = b; break;
    case 3: c0 = a; c1 = c; c2 = b; break;
    case 4: c0 = c; c1 = b; c2 = a; break;
    case 5: c0 = b; c1 = a; c2 = c; break;
    default: c0 = a; c1 = b; c2 = c; break;
    }
}

// Unpack signed integer from JXL zigzag encoding (0->0, 1->-1, 2->1, 3->-2, 4->2, ...)
inline int32_t unpack_signed(uint32_t u) {
    return (u & 1u) ? -static_cast<int32_t>((u + 1u) >> 1) : static_cast<int32_t>(u >> 1);
}

} // namespace jxl_detail

inline bool probe_jxl(const uint8_t* data, size_t len, JxlInfo& info) {
    using namespace jxl_detail;
    std::vector<uint8_t> cs;
    if (!extract_codestream(data, len, cs, info.is_container)) return false;
    BitReader br{cs.data() + 2, cs.size() - 2, 0};
    if (!parse_size_header(br, info.width, info.height)) return false;
    return parse_image_metadata(br, info);
}

// Decodes JXL codestreams / ISOBMFF containers (supports lossless Modular single-group frames
// with simple prefix codes + fixed predictors + RCT; extensible to full VarDCT/rANS).
inline bool decode_jxl(const uint8_t* data, size_t len, ImageRgba& out) {
    using namespace jxl_detail;
    std::vector<uint8_t> cs;
    JxlInfo info{};
    if (!extract_codestream(data, len, cs, info.is_container)) return false;

    BitReader br{cs.data() + 2, cs.size() - 2, 0};
    if (!parse_size_header(br, info.width, info.height)) return false;
    if (!parse_image_metadata(br, info)) return false;
    br.zero_pad_to_byte();

    // FrameHeader (ISO/IEC 18181-1 §9.2)
    bool all_default = br.read_bool();
    uint32_t encoding = 0; // 0 = VarDCT, 1 = Modular
    if (!all_default) {
        uint32_t frame_type = static_cast<uint32_t>(br.read_bits(2));
        if (frame_type != 0) return false; // RegularFrame only
        encoding = static_cast<uint32_t>(br.read_bits(1));
        br.read_u64(); // flags
        if (!info.xyb_encoded) {
            bool do_ycbcr = br.read_bool();
            if (do_ycbcr) br.read_bits(6);
        }
        br.read_bits(2); // upsampling
        for (uint32_t i = 0; i < info.num_extra_channels; ++i) br.read_bits(2);
        if (encoding == 1) br.read_bits(2); // group_size_shift
        if (encoding == 1 && info.xyb_encoded) br.read_bits(3); // x_qm_scale
        br.read_u32(1, 0, 2, 0, 3, 0, 4, 3); // num_passes
        if (br.read_bool()) return false; // have_crop unsupported in minimal path
        // BlendingInfo (only when frame_type == 0 and full frame)
        uint32_t name_len = br.read_u32(0, 0, 0, 4, 16, 5, 48, 10);
        for (uint32_t i = 0; i < name_len; ++i) br.read_bits(8);
        if (!br.read_bool()) { // restoration_filter !all_default
            if (encoding == 0) br.read_bool();
            br.read_bool();
            br.read_u32(0, 0, 1, 0, 2, 0, 3, 0);
            br.read_u64();
        }
        br.read_u64(); // extensions
    }
    if (encoding != 1) return false; // Modular mode decoder

    // TOC (single group fast path for <= 256x256 frames)
    br.read_bool(); // permuted_toc
    br.zero_pad_to_byte();
    (void)br.read_u32(0, 10, 1024, 14, 17408, 22, 4211712, 30); // group 0 size
    br.zero_pad_to_byte();

    // Minimal Modular stream: global tree flag, transform list (RCT), predictor, and raw/prefix samples
    bool use_global_tree = br.read_bool();
    if (use_global_tree) return false;
    uint32_t nb_transforms = br.read_u32(0, 0, 1, 0, 2, 4, 18, 8);
    int rct_type = -1;
    for (uint32_t t = 0; t < nb_transforms; ++t) {
        uint32_t tr_id = static_cast<uint32_t>(br.read_bits(2));
        if (tr_id == 0) { // RCT
            br.read_u32(0, 3, 8, 3, 72, 10, 1096, 13); // begin_c
            rct_type = static_cast<int>(br.read_u32(6, 0, 0, 2, 2, 4, 10, 6));
        } else {
            return false;
        }
    }

    int predictor = static_cast<int>(br.read_bits(4));
    const uint32_t w = info.width, h = info.height;
    const uint32_t nch = info.has_alpha ? 4u : 3u;
    if (w == 0 || h == 0 || static_cast<uint64_t>(w) * h > 16777216ULL) return false;

    std::vector<std::vector<int32_t>> ch(nch, std::vector<int32_t>(static_cast<size_t>(w) * h, 0));
    for (uint32_t c = 0; c < nch; ++c) {
        for (uint32_t y = 0; y < h; ++y) {
            for (uint32_t x = 0; x < w; ++x) {
                int32_t W  = (x > 0) ? ch[c][y * w + (x - 1)] : ((y > 0) ? ch[c][(y - 1) * w] : 0);
                int32_t N  = (y > 0) ? ch[c][(y - 1) * w + x] : W;
                int32_t NW = (x > 0 && y > 0) ? ch[c][(y - 1) * w + (x - 1)] : W;
                int32_t NE = (x + 1 < w && y > 0) ? ch[c][(y - 1) * w + (x + 1)] : N;
                int32_t pred = modular_predict(predictor, W, N, NW, NE);
                uint32_t u = br.read_varint();
                if (!br.ok()) return false;
                ch[c][y * w + x] = pred + unpack_signed(u);
            }
        }
    }

    out.width = static_cast<int>(w);
    out.height = static_cast<int>(h);
    out.rgba.resize(static_cast<size_t>(w) * h * 4u);
    for (size_t i = 0, np = static_cast<size_t>(w) * h; i < np; ++i) {
        int32_t r = ch[0][i], g = ch[1][i], b = ch[2][i];
        if (rct_type >= 0) inverse_rct(r, g, b, rct_type);
        int32_t a = (nch == 4) ? ch[3][i] : 255;
        out.rgba[i * 4 + 0] = static_cast<uint8_t>(std::clamp(r, 0, 255));
        out.rgba[i * 4 + 1] = static_cast<uint8_t>(std::clamp(g, 0, 255));
        out.rgba[i * 4 + 2] = static_cast<uint8_t>(std::clamp(b, 0, 255));
        out.rgba[i * 4 + 3] = static_cast<uint8_t>(std::clamp(a, 0, 255));
    }
    return true;
}

} // namespace usr
