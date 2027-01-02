// Dependency-free, big-endian-safe WebP decoder (RIFF/VP8X + VP8 + VP8L + ALPH)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "common/image_png.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace usr {

namespace webp_detail {

inline uint32_t rd_le24(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16);
}

inline uint8_t clamp_byte(int v) {
    return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
}

inline int clamp_s8(int v) {
    return v < -128 ? -128 : (v > 127 ? 127 : v);
}

// ============================================================================
// VP8L Lossless Decoder
// ============================================================================

struct BitReader {
    const uint8_t* data = nullptr;
    size_t len = 0;
    size_t byte_pos = 0;
    uint64_t buf = 0;
    int cnt = 0;
    bool err = false;

    void fill() {
        while (cnt <= 56 && byte_pos < len) {
            buf |= static_cast<uint64_t>(data[byte_pos++]) << cnt;
            cnt += 8;
        }
    }

    uint32_t read(int n) {
        if (n == 0) return 0;
        if (cnt < n) fill();
        if (cnt < n) { err = true; return 0; }
        uint32_t v = static_cast<uint32_t>(buf & ((1ULL << n) - 1ULL));
        buf >>= n;
        cnt -= n;
        return v;
    }

    uint32_t peek(int n) {
        if (cnt < n) fill();
        return static_cast<uint32_t>(buf & ((1ULL << n) - 1ULL));
    }

    void drop(int n) {
        buf >>= n;
        cnt -= n;
    }
};

struct HuffTree {
    bool single = false;
    uint16_t single_sym = 0;
    std::vector<uint16_t> table_sym;
    std::vector<uint8_t>  table_len;
    int max_bits = 0;

    bool build(const std::vector<int>& code_lens) {
        int count[16]{};
        int nonzero = 0, last_sym = 0;
        max_bits = 0;
        for (size_t i = 0; i < code_lens.size(); ++i) {
            int l = code_lens[i];
            if (l < 0 || l > 15) return false;
            if (l > 0) {
                ++count[l];
                ++nonzero;
                last_sym = static_cast<int>(i);
                if (l > max_bits) max_bits = l;
            }
        }
        if (nonzero == 0) { single = true; single_sym = 0; return true; }
        if (nonzero == 1) { single = true; single_sym = static_cast<uint16_t>(last_sym); return true; }

        single = false;
        int next_code[16]{};
        int code = 0;
        for (int b = 1; b <= 15; ++b) {
            code = (code + count[b - 1]) << 1;
            next_code[b] = code;
        }

        size_t tsize = size_t{1} << max_bits;
        table_sym.assign(tsize, 0);
        table_len.assign(tsize, 0);

        for (size_t sym = 0; sym < code_lens.size(); ++sym) {
            int l = code_lens[sym];
            if (l == 0) continue;
            int c = next_code[l]++;
            if (c >= (1 << l)) return false;
            // Reverse l bits for LSB-first lookup
            uint32_t rev = 0;
            for (int i = 0; i < l; ++i) rev = (rev << 1) | ((c >> i) & 1);
            uint32_t step = 1u << l;
            for (uint32_t idx = rev; idx < tsize; idx += step) {
                table_sym[idx] = static_cast<uint16_t>(sym);
                table_len[idx] = static_cast<uint8_t>(l);
            }
        }
        return true;
    }

    uint16_t decode(BitReader& br) const {
        if (single) return single_sym;
        uint32_t bits = br.peek(max_bits);
        uint8_t l = table_len[bits];
        if (l == 0 || br.cnt < l) { br.err = true; return 0; }
        br.drop(l);
        return table_sym[bits];
    }
};

inline bool read_huff_tree(BitReader& br, int alphabet_size, HuffTree& out) {
    if (br.read(1)) {
        int num_syms = static_cast<int>(br.read(1)) + 1;
        int is_first_8bits = static_cast<int>(br.read(1));
        int sym0 = static_cast<int>(br.read(is_first_8bits ? 8 : 1));
        if (br.err || sym0 >= alphabet_size) return false;
        if (num_syms == 1) {
            out.single = true;
            out.single_sym = static_cast<uint16_t>(sym0);
            return true;
        }
        int sym1 = static_cast<int>(br.read(8));
        if (br.err || sym1 >= alphabet_size) return false;
        // RFC 9649 Section 4.2.1: symbol 0 always maps to code 0 and symbol 1 to code 1,
        // regardless of whether sym0 < sym1 or sym0 > sym1.
        out.single = false;
        out.max_bits = 1;
        out.table_sym = {static_cast<uint16_t>(sym0), static_cast<uint16_t>(sym1)};
        out.table_len = {1, 1};
        return true;
    }

    static constexpr int kOrder[19] = {17, 18, 0, 1, 2, 3, 4, 5, 16, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15};
    int num_cl_codes = static_cast<int>(br.read(4)) + 4;
    if (num_cl_codes > 19) return false;
    std::vector<int> cl_lens(19, 0);
    for (int i = 0; i < num_cl_codes; ++i)
        cl_lens[static_cast<size_t>(kOrder[i])] = static_cast<int>(br.read(3));
    HuffTree cl_tree;
    if (!cl_tree.build(cl_lens)) return false;

    int max_sym = alphabet_size;
    if (br.read(1)) {
        int len_nbits = 2 + 2 * static_cast<int>(br.read(3));
        max_sym = 2 + static_cast<int>(br.read(len_nbits));
        if (max_sym > alphabet_size) return false;
    }

    std::vector<int> lens(static_cast<size_t>(alphabet_size), 0);
    int prev_len = 8;
    for (int sym = 0; sym < alphabet_size && max_sym > 0;) {
        --max_sym;
        uint16_t code = cl_tree.decode(br);
        if (br.err) return false;
        if (code < 16) {
            lens[static_cast<size_t>(sym++)] = code;
            if (code != 0) prev_len = code;
        } else if (code == 16) {
            int rep = 3 + static_cast<int>(br.read(2));
            for (int r = 0; r < rep && sym < alphabet_size; ++r) lens[static_cast<size_t>(sym++)] = prev_len;
        } else if (code == 17) {
            int rep = 3 + static_cast<int>(br.read(3));
            sym += rep;
        } else if (code == 18) {
            int rep = 11 + static_cast<int>(br.read(7));
            sym += rep;
        } else {
            return false;
        }
    }
    return out.build(lens);
}

inline int decode_lz77_prefix(BitReader& br, int prefix_code) {
    if (prefix_code < 4) return prefix_code + 1;
    int extra = (prefix_code - 2) >> 1;
    int offset = (2 + (prefix_code & 1)) << extra;
    return offset + static_cast<int>(br.read(extra)) + 1;
}

inline int dist_from_code(int width, int dist_code) {
    static constexpr int8_t kDistMap[120][2] = {
        {0,1},{1,0},{1,1},{-1,1},{0,2},{2,0},{1,2},{-1,2},{2,1},{-2,1},{2,2},{-2,2},
        {0,3},{3,0},{1,3},{-1,3},{3,1},{-3,1},{2,3},{-2,3},{3,2},{-3,2},{0,4},{4,0},
        {1,4},{-1,4},{4,1},{-4,1},{3,3},{-3,3},{2,4},{-2,4},{4,2},{-4,2},{0,5},{3,4},
        {-3,4},{4,3},{-4,3},{5,0},{1,5},{-1,5},{5,1},{-5,1},{2,5},{-2,5},{5,2},{-5,2},
        {4,4},{-4,4},{3,5},{-3,5},{5,3},{-5,3},{0,6},{6,0},{1,6},{-1,6},{6,1},{-6,1},
        {2,6},{-2,6},{6,2},{-6,2},{4,5},{-4,5},{5,4},{-5,4},{3,6},{-3,6},{6,3},{-6,3},
        {0,7},{7,0},{1,7},{-1,7},{5,5},{-5,5},{7,1},{-7,1},{4,6},{-4,6},{6,4},{-6,4},
        {2,7},{-2,7},{7,2},{-7,2},{3,7},{-3,7},{7,3},{-7,3},{5,6},{-5,6},{6,5},{-6,5},
        {8,0},{4,7},{-4,7},{7,4},{-7,4},{8,1},{8,2},{6,6},{-6,6},{8,3},{5,7},{-5,7},
        {7,5},{-7,5},{8,4},{6,7},{-6,7},{7,6},{-7,6},{8,5},{7,7},{-7,7},{8,6},{8,7}
    };
    if (dist_code > 120) return dist_code - 120;
    int xi = kDistMap[dist_code - 1][0];
    int yi = kDistMap[dist_code - 1][1];
    int d = xi + yi * width;
    return (d < 1) ? 1 : d;
}

struct Transform {
    int type = 0; // 0=Predictor, 1=Color, 2=SubtractGreen, 3=ColorIndexing
    int bits = 0;
    int w = 0, h = 0;
    std::vector<uint32_t> data; // packed ARGB32 (A<<24|R<<16|G<<8|B)
};

inline uint32_t add_pixels(uint32_t a, uint32_t b) {
    uint32_t rb = ((a & 0x00FF00FFu) + (b & 0x00FF00FFu)) & 0x00FF00FFu;
    uint32_t ag = (((a >> 8) & 0x00FF00FFu) + ((b >> 8) & 0x00FF00FFu)) & 0x00FF00FFu;
    return rb | (ag << 8);
}

inline uint32_t avg2(uint32_t a, uint32_t b) {
    return (a & b) + (((a ^ b) & 0xFEFEFEFEu) >> 1);
}

inline uint32_t clamp_add_sub_full(uint32_t a, uint32_t b, uint32_t c) {
    uint32_t out = 0;
    for (int s = 0; s < 32; s += 8) {
        int v = static_cast<int>((a >> s) & 0xFF) + static_cast<int>((b >> s) & 0xFF) - static_cast<int>((c >> s) & 0xFF);
        out |= static_cast<uint32_t>(clamp_byte(v)) << s;
    }
    return out;
}

inline uint32_t clamp_add_sub_half(uint32_t a, uint32_t b) {
    uint32_t out = 0;
    for (int s = 0; s < 32; s += 8) {
        int va = static_cast<int>((a >> s) & 0xFF), vb = static_cast<int>((b >> s) & 0xFF);
        out |= static_cast<uint32_t>(clamp_byte(va + (va - vb) / 2)) << s;
    }
    return out;
}

inline uint32_t select_pred(uint32_t l, uint32_t t, uint32_t tl) {
    int pa = 0, pb = 0;
    for (int s = 0; s < 32; s += 8) {
        int vl = static_cast<int>((l >> s) & 0xFF), vt = static_cast<int>((t >> s) & 0xFF), vtl = static_cast<int>((tl >> s) & 0xFF);
        int p = vl + vt - vtl;
        pa += std::abs(p - vl);
        pb += std::abs(p - vt);
    }
    // RFC 9649 Section 3.2.1: select L strictly when pL < pT, otherwise T.
    return (pa < pb) ? l : t;
}

inline bool decode_vp8l_image(BitReader& br, int width, int height, bool is_top_level, std::vector<uint32_t>& argb);

inline bool decode_vp8l_stream(BitReader& br, int width, int height, bool is_top_level, std::vector<uint32_t>& argb) {
    int cc_bits = 0;
    if (br.read(1)) {
        cc_bits = static_cast<int>(br.read(4));
        if (cc_bits < 1 || cc_bits > 11) return false;
    }
    int cc_size = cc_bits ? (1 << cc_bits) : 0;

    int meta_bits = 0, meta_w = 1, meta_h = 1;
    std::vector<uint32_t> meta_img;
    int num_groups = 1;
    if (is_top_level && br.read(1)) {
        meta_bits = static_cast<int>(br.read(3)) + 2;
        meta_w = (width + (1 << meta_bits) - 1) >> meta_bits;
        meta_h = (height + (1 << meta_bits) - 1) >> meta_bits;
        if (!decode_vp8l_image(br, meta_w, meta_h, false, meta_img)) return false;
        for (uint32_t p : meta_img) {
            int g = static_cast<int>((p >> 8) & 0xFFFFu);
            if (g + 1 > num_groups) num_groups = g + 1;
        }
        if (num_groups > 4096) return false;
    }

    struct Group { HuffTree t[5]; }; // 0=G+len+cc, 1=R, 2=B, 3=A, 4=dist
    std::vector<Group> groups(static_cast<size_t>(num_groups));
    const int alpha_sz[5] = {256 + 24 + cc_size, 256, 256, 256, 40};
    for (int g = 0; g < num_groups; ++g) {
        for (int k = 0; k < 5; ++k) {
            if (!read_huff_tree(br, alpha_sz[k], groups[static_cast<size_t>(g)].t[k])) return false;
        }
    }

    const size_t total = static_cast<size_t>(width) * height;
    argb.assign(total, 0);
    std::vector<uint32_t> cache(static_cast<size_t>(cc_size), 0);
    auto cache_put = [&](uint32_t px) {
        if (cc_bits) cache[(px * 0x1E35A7BDu) >> (32 - cc_bits)] = px;
    };

    for (size_t i = 0; i < total;) {
        int gidx = 0;
        if (!meta_img.empty()) {
            int x = static_cast<int>(i % static_cast<size_t>(width));
            int y = static_cast<int>(i / static_cast<size_t>(width));
            gidx = static_cast<int>((meta_img[static_cast<size_t>(y >> meta_bits) * meta_w + (x >> meta_bits)] >> 8) & 0xFFFFu);
        }
        const Group& grp = groups[static_cast<size_t>(gidx)];
        int s = grp.t[0].decode(br);
        if (br.err) return false;
        if (s < 256) {
            uint32_t r = grp.t[1].decode(br);
            uint32_t b = grp.t[2].decode(br);
            uint32_t a = grp.t[3].decode(br);
            if (br.err) return false;
            uint32_t px = (a << 24) | (r << 16) | (static_cast<uint32_t>(s) << 8) | b;
            argb[i++] = px;
            cache_put(px);
        } else if (s < 256 + 24) {
            int length = decode_lz77_prefix(br, s - 256);
            int dcode = grp.t[4].decode(br);
            if (br.err) return false;
            int dist_sym = decode_lz77_prefix(br, dcode);
            int dist = dist_from_code(width, dist_sym);
            if (static_cast<size_t>(dist) > i) return false;
            for (int k = 0; k < length && i < total; ++k) {
                uint32_t px = argb[i - static_cast<size_t>(dist)];
                argb[i++] = px;
                cache_put(px);
            }
        } else {
            int cidx = s - (256 + 24);
            if (cidx >= cc_size) return false;
            uint32_t px = cache[static_cast<size_t>(cidx)];
            argb[i++] = px;
            cache_put(px);
        }
    }
    return true;
}

inline bool decode_vp8l_image(BitReader& br, int width, int height, bool is_top_level, std::vector<uint32_t>& argb) {
    std::vector<Transform> transforms;
    uint8_t seen_transforms = 0;
    int cur_w = width;

    while (is_top_level && br.read(1)) {
        Transform tr;
        tr.type = static_cast<int>(br.read(2));
        if (seen_transforms & (1u << tr.type)) return false;
        seen_transforms |= static_cast<uint8_t>(1u << tr.type);
        if (tr.type == 0 || tr.type == 1) {
            tr.bits = static_cast<int>(br.read(3)) + 2;
            tr.w = (cur_w + (1 << tr.bits) - 1) >> tr.bits;
            tr.h = (height + (1 << tr.bits) - 1) >> tr.bits;
            if (!decode_vp8l_image(br, tr.w, tr.h, false, tr.data)) return false;
        } else if (tr.type == 3) {
            int tbl_size = static_cast<int>(br.read(8)) + 1;
            tr.w = tbl_size; tr.h = 1;
            if (!decode_vp8l_image(br, tbl_size, 1, false, tr.data)) return false;
            for (int i = 1; i < tbl_size; ++i)
                tr.data[static_cast<size_t>(i)] = add_pixels(tr.data[static_cast<size_t>(i)], tr.data[static_cast<size_t>(i - 1)]);
            tr.bits = (tbl_size <= 2) ? 3 : (tbl_size <= 4 ? 2 : (tbl_size <= 16 ? 1 : 0));
            cur_w = (cur_w + (1 << tr.bits) - 1) >> tr.bits;
        }
        transforms.push_back(std::move(tr));
        if (transforms.size() > 4) return false;
    }

    if (!decode_vp8l_stream(br, cur_w, height, is_top_level, argb)) return false;

    for (size_t ti = transforms.size(); ti-- > 0;) {
        const auto& tr = transforms[ti];
        if (tr.type == 2) { // SubtractGreen
            for (uint32_t& p : argb) {
                uint8_t g = static_cast<uint8_t>((p >> 8) & 0xFF);
                uint8_t r = static_cast<uint8_t>(((p >> 16) + g) & 0xFF);
                uint8_t b = static_cast<uint8_t>((p + g) & 0xFF);
                p = (p & 0xFF00FF00u) | (static_cast<uint32_t>(r) << 16) | b;
            }
        } else if (tr.type == 1) { // Color transform
            for (int y = 0; y < height; ++y) {
                for (int x = 0; x < cur_w; ++x) {
                    uint32_t m = tr.data[static_cast<size_t>(y >> tr.bits) * tr.w + (x >> tr.bits)];
                    int8_t g2r = static_cast<int8_t>(m & 0xFF);
                    int8_t g2b = static_cast<int8_t>((m >> 8) & 0xFF);
                    int8_t r2b = static_cast<int8_t>((m >> 16) & 0xFF);
                    uint32_t& p = argb[static_cast<size_t>(y) * cur_w + x];
                    int8_t g = static_cast<int8_t>((p >> 8) & 0xFF);
                    int r = static_cast<int>((p >> 16) & 0xFF) + ((g2r * g) >> 5);
                    int b = static_cast<int>(p & 0xFF) + ((g2b * g) >> 5) + ((r2b * static_cast<int8_t>(r & 0xFF)) >> 5);
                    p = (p & 0xFF00FF00u) | (static_cast<uint32_t>(r & 0xFF) << 16) | static_cast<uint32_t>(b & 0xFF);
                }
            }
        } else if (tr.type == 0) { // Predictor transform
            for (int y = 0; y < height; ++y) {
                for (int x = 0; x < cur_w; ++x) {
                    uint32_t& p = argb[static_cast<size_t>(y) * cur_w + x];
                    uint32_t pred = 0xFF000000u;
                    if (y == 0 && x == 0) pred = 0xFF000000u;
                    else if (y == 0) pred = argb[static_cast<size_t>(x - 1)];
                    else if (x == 0) pred = argb[static_cast<size_t>(y - 1) * cur_w];
                    else {
                        int mode = static_cast<int>((tr.data[static_cast<size_t>(y >> tr.bits) * tr.w + (x >> tr.bits)] >> 8) & 0x0Fu);
                        uint32_t l = argb[static_cast<size_t>(y) * cur_w + x - 1];
                        uint32_t t = argb[static_cast<size_t>(y - 1) * cur_w + x];
                        uint32_t tl = argb[static_cast<size_t>(y - 1) * cur_w + x - 1];
                        uint32_t trp = (x + 1 < cur_w) ? argb[static_cast<size_t>(y - 1) * cur_w + x + 1] : argb[static_cast<size_t>(y) * cur_w];
                        switch (mode) {
                        case 0:  pred = 0xFF000000u; break;
                        case 1:  pred = l; break;
                        case 2:  pred = t; break;
                        case 3:  pred = trp; break;
                        case 4:  pred = tl; break;
                        case 5:  pred = avg2(avg2(l, trp), t); break;
                        case 6:  pred = avg2(l, tl); break;
                        case 7:  pred = avg2(l, t); break;
                        case 8:  pred = avg2(tl, t); break;
                        case 9:  pred = avg2(t, trp); break;
                        case 10: pred = avg2(avg2(l, tl), avg2(t, trp)); break;
                        case 11: pred = select_pred(l, t, tl); break;
                        case 12: pred = clamp_add_sub_full(l, t, tl); break;
                        case 13: pred = clamp_add_sub_half(avg2(l, t), tl); break;
                        default: pred = 0xFF000000u; break;
                        }
                    }
                    p = add_pixels(p, pred);
                }
            }
        } else if (tr.type == 3) { // ColorIndexing (palette unpack)
            std::vector<uint32_t> expanded(static_cast<size_t>(width) * height, 0);
            int pack_w = cur_w;
            int ppb = 1 << tr.bits;
            int shift = 8 >> tr.bits;
            int mask = (1 << shift) - 1;
            for (int y = 0; y < height; ++y) {
                for (int x = 0; x < width; ++x) {
                    uint32_t packed = argb[static_cast<size_t>(y) * pack_w + (x >> tr.bits)];
                    int g = static_cast<int>((packed >> 8) & 0xFF);
                    int idx = (tr.bits == 0) ? g : ((g >> ((x & (ppb - 1)) * shift)) & mask);
                    expanded[static_cast<size_t>(y) * width + x] = (idx < tr.w) ? tr.data[static_cast<size_t>(idx)] : 0u;
                }
            }
            argb = std::move(expanded);
            cur_w = width;
        }
    }
    return true;
}

inline bool decode_vp8l_chunk(const uint8_t* data, size_t len, ImageRgba& out) {
    if (len < 5 || data[0] != 0x2F) return false;
    BitReader br{data + 1, len - 1, 0, 0, 0, false};
    int w = static_cast<int>(br.read(14)) + 1;
    int h = static_cast<int>(br.read(14)) + 1;
    (void)br.read(1); // alpha_is_used
    if (br.read(3) != 0 || br.err) return false;
    if (w <= 0 || h <= 0 || w > 16384 || h > 16384 || static_cast<uint64_t>(w) * static_cast<uint64_t>(h) > 64ULL * 1024u * 1024u)
        return false;

    std::vector<uint32_t> argb;
    if (!decode_vp8l_image(br, w, h, true, argb)) return false;

    out.width = w;
    out.height = h;
    out.rgba.resize(static_cast<size_t>(w) * h * 4u);
    for (size_t i = 0, n = static_cast<size_t>(w) * h; i < n; ++i) {
        uint32_t p = argb[i];
        out.rgba[i * 4 + 0] = static_cast<uint8_t>((p >> 16) & 0xFF);
        out.rgba[i * 4 + 1] = static_cast<uint8_t>((p >> 8) & 0xFF);
        out.rgba[i * 4 + 2] = static_cast<uint8_t>(p & 0xFF);
        out.rgba[i * 4 + 3] = static_cast<uint8_t>((p >> 24) & 0xFF);
    }
    return true;
}

// ============================================================================
// ALPH Chunk Decoder (raw or VP8L-compressed + H/V/Gradient unfiltering)
// ============================================================================

inline bool decode_and_merge_alph(const uint8_t* data, size_t len, ImageRgba& img) {
    if (!data || len < 1 || img.width <= 0 || img.height <= 0) return false;
    const int w = img.width, h = img.height;
    const size_t total = static_cast<size_t>(w) * h;
    const uint8_t hdr = data[0];
    const int compression = hdr & 0x03;
    const int filter = (hdr >> 2) & 0x03;
    // bits 4..5 = preprocessing (level reduction is encoder-side only)

    std::vector<uint8_t> alpha(total, 255);
    if (compression == 0) {
        if (len - 1 < total) return false;
        std::memcpy(alpha.data(), data + 1, total);
    } else if (compression == 1) {
        BitReader br{data + 1, len - 1, 0, 0, 0, false};
        std::vector<uint32_t> argb;
        if (!decode_vp8l_image(br, w, h, true, argb) || argb.size() < total) return false;
        for (size_t i = 0; i < total; ++i)
            alpha[i] = static_cast<uint8_t>((argb[i] >> 8) & 0xFF);
    } else {
        return false;
    }

    if (filter == 1) { // Horizontal
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                uint8_t pred = 0;
                if (x > 0) pred = alpha[static_cast<size_t>(y) * w + x - 1];
                else if (y > 0) pred = alpha[static_cast<size_t>(y - 1) * w];
                alpha[static_cast<size_t>(y) * w + x] = static_cast<uint8_t>((alpha[static_cast<size_t>(y) * w + x] + pred) & 0xFF);
            }
        }
    } else if (filter == 2) { // Vertical
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                uint8_t pred = 0;
                if (y > 0) pred = alpha[static_cast<size_t>(y - 1) * w + x];
                else if (x > 0) pred = alpha[static_cast<size_t>(x - 1)];
                alpha[static_cast<size_t>(y) * w + x] = static_cast<uint8_t>((alpha[static_cast<size_t>(y) * w + x] + pred) & 0xFF);
            }
        }
    } else if (filter == 3) { // Gradient
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                uint8_t pred = 0;
                if (x == 0 && y == 0) pred = 0;
                else if (y == 0) pred = alpha[static_cast<size_t>(x - 1)];
                else if (x == 0) pred = alpha[static_cast<size_t>(y - 1) * w];
                else {
                    int l = alpha[static_cast<size_t>(y) * w + x - 1];
                    int t = alpha[static_cast<size_t>(y - 1) * w + x];
                    int tl = alpha[static_cast<size_t>(y - 1) * w + x - 1];
                    pred = clamp_byte(l + t - tl);
                }
                alpha[static_cast<size_t>(y) * w + x] = static_cast<uint8_t>((alpha[static_cast<size_t>(y) * w + x] + pred) & 0xFF);
            }
        }
    }

    for (size_t i = 0; i < total; ++i)
        img.rgba[i * 4 + 3] = alpha[i];
    return true;
}

// ============================================================================
// VP8 Lossy Keyframe Decoder (RFC 6386)
// ============================================================================

struct BoolDecoder {
    const uint8_t* ptr = nullptr;
    const uint8_t* end = nullptr;
    uint32_t range = 255;
    uint32_t value = 0;
    int bit_count = 0;

    bool init(const uint8_t* data, size_t len) {
        if (!data || len == 0) return false;
        ptr = data;
        end = data + len;
        range = 255;
        bit_count = 0;
        if (len >= 2) {
            value = (static_cast<uint32_t>(ptr[0]) << 8) | static_cast<uint32_t>(ptr[1]);
            ptr += 2;
        } else {
            value = static_cast<uint32_t>(ptr[0]) << 8;
            ptr += 1;
        }
        return true;
    }

    int read_bool(int prob) {
        uint32_t split = 1u + (((range - 1u) * static_cast<uint32_t>(prob)) >> 8);
        uint32_t bigsplit = split << 8;
        int bit = 0;
        if (value >= bigsplit) {
            range -= split;
            value -= bigsplit;
            bit = 1;
        } else {
            range = split;
        }
        while (range < 128u) {
            range <<= 1;
            value <<= 1;
            if (++bit_count == 8) {
                bit_count = 0;
                if (ptr < end) value |= *ptr++;
            }
        }
        return bit;
    }

    int read_flag() { return read_bool(128); }

    uint32_t read_lit(int n) {
        uint32_t v = 0;
        for (int i = 0; i < n; ++i) v = (v << 1) | static_cast<uint32_t>(read_bool(128));
        return v;
    }

    int read_signed(int n) {
        int v = static_cast<int>(read_lit(n));
        return read_flag() ? -v : v;
    }

    int read_tree(const int8_t* tree, const uint8_t* probs) {
        int i = 0;
        while ((i = tree[i + read_bool(probs[i >> 1])]) > 0) {}
        return -i;
    }
};

enum Vp8YMode {
    VP8_DC_PRED = 0,
    VP8_V_PRED  = 1,
    VP8_H_PRED  = 2,
    VP8_TM_PRED = 3,
    VP8_B_PRED  = 4,
};

enum Vp8BMode {
    VP8_B_DC_PRED = 0,
    VP8_B_TM_PRED = 1,
    VP8_B_VE_PRED = 2,
    VP8_B_HE_PRED = 3,
    VP8_B_LD_PRED = 4,
    VP8_B_RD_PRED = 5,
    VP8_B_VR_PRED = 6,
    VP8_B_VL_PRED = 7,
    VP8_B_HD_PRED = 8,
    VP8_B_HU_PRED = 9,
};

static constexpr uint16_t kDcQlookup[128] = {
    4,5,6,7,8,9,10,10,11,12,13,14,15,16,17,17,
    18,19,20,20,21,21,22,22,23,23,24,25,25,26,27,28,
    29,30,31,32,33,34,35,36,37,37,38,39,40,41,42,43,
    44,45,46,46,47,48,49,50,51,52,53,54,55,56,57,58,
    59,60,61,62,63,64,65,66,67,68,69,70,71,72,73,74,
    75,76,76,77,78,79,80,81,82,83,84,85,86,87,88,89,
    91,93,95,96,98,100,101,102,104,106,108,110,112,114,116,118,
    122,124,126,128,130,132,134,136,138,140,143,145,148,151,154,157,
};

static constexpr uint16_t kAcQlookup[128] = {
    4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,
    20,21,22,23,24,25,26,27,28,29,30,31,32,33,34,35,
    36,37,38,39,40,41,42,43,44,45,46,47,48,49,50,51,
    52,53,54,55,56,57,58,60,62,64,66,68,70,72,74,76,
    78,80,82,84,86,88,90,92,94,96,98,100,102,104,106,108,
    110,112,114,116,119,122,125,128,131,134,137,140,143,146,149,152,
    155,158,161,164,167,170,173,177,181,185,189,193,197,201,205,209,
    213,217,221,225,229,234,239,245,249,254,259,264,269,274,279,284,
};

static constexpr int8_t kMbSegmentTree[6] = {2, 4, -0, -1, -2, -3};

static constexpr int8_t kKfYModeTree[8] = {
    -VP8_B_PRED, 2,
    4, 6,
    -VP8_DC_PRED, -VP8_V_PRED,
    -VP8_H_PRED, -VP8_TM_PRED
};
static constexpr uint8_t kKfYModeProb[4] = {145, 156, 163, 128};

static constexpr int8_t kUvModeTree[6] = {
    -VP8_DC_PRED, 2,
    -VP8_V_PRED, 4,
    -VP8_H_PRED, -VP8_TM_PRED
};
static constexpr uint8_t kKfUvModeProb[3] = {142, 114, 183};

static constexpr int8_t kBModeTree[18] = {
    -VP8_B_DC_PRED, 2,
    -VP8_B_TM_PRED, 4,
    -VP8_B_VE_PRED, 6,
    8, 12,
    -VP8_B_HE_PRED, 10,
    -VP8_B_RD_PRED, -VP8_B_VR_PRED,
    -VP8_B_LD_PRED, 14,
    -VP8_B_VL_PRED, 16,
    -VP8_B_HD_PRED, -VP8_B_HU_PRED
};

static constexpr uint8_t kKfBModeProb[10][10][9] = {
  {
    {231,120,48,89,115,113,120,152,112},
    {152,179,64,126,170,118,46,70,95},
    {175,69,143,80,85,82,72,155,103},
    {56,58,10,171,218,189,17,13,152},
    {144,71,10,38,171,213,144,34,26},
    {114,26,17,163,44,195,21,10,173},
    {121,24,80,195,26,62,44,64,85},
    {170,46,55,19,136,160,33,206,71},
    {63,20,8,114,114,208,12,9,226},
    {81,40,11,96,182,84,29,16,36},
  },
  {
    {134,183,89,137,98,101,106,165,148},
    {72,187,100,130,157,111,32,75,80},
    {66,102,167,99,74,62,40,234,128},
    {41,53,9,178,241,141,26,8,107},
    {104,79,12,27,217,255,87,17,7},
    {74,43,26,146,73,166,49,23,157},
    {65,38,105,160,51,52,31,115,128},
    {87,68,71,44,114,51,15,186,23},
    {47,41,14,110,182,183,21,17,194},
    {66,45,25,102,197,189,23,18,22},
  },
  {
    {88,88,147,150,42,46,45,196,205},
    {43,97,183,117,85,38,35,179,61},
    {39,53,200,87,26,21,43,232,171},
    {56,34,51,104,114,102,29,93,77},
    {107,54,32,26,51,1,81,43,31},
    {39,28,85,171,58,165,90,98,64},
    {34,22,116,206,23,34,43,166,73},
    {68,25,106,22,64,171,36,225,114},
    {34,19,21,102,132,188,16,76,124},
    {62,18,78,95,85,57,50,48,51},
  },
  {
    {193,101,35,159,215,111,89,46,111},
    {60,148,31,172,219,228,21,18,111},
    {112,113,77,85,179,255,38,120,114},
    {40,42,1,196,245,209,10,25,109},
    {100,80,8,43,154,1,51,26,71},
    {88,43,29,140,166,213,37,43,154},
    {61,63,30,155,67,45,68,1,209},
    {142,78,78,16,255,128,34,197,171},
    {41,40,5,102,211,183,4,1,221},
    {51,50,17,168,209,192,23,25,82},
  },
  {
    {125,98,42,88,104,85,117,175,82},
    {95,84,53,89,128,100,113,101,45},
    {75,79,123,47,51,128,81,171,1},
    {57,17,5,71,102,57,53,41,49},
    {115,21,2,10,102,255,166,23,6},
    {38,33,13,121,57,73,26,1,85},
    {41,10,67,138,77,110,90,47,114},
    {101,29,16,10,85,128,101,196,26},
    {57,18,10,102,102,213,34,20,43},
    {117,20,15,36,163,128,68,1,26},
  },
  {
    {138,31,36,171,27,166,38,44,229},
    {67,87,58,169,82,115,26,59,179},
    {63,59,90,180,59,166,93,73,154},
    {40,40,21,116,143,209,34,39,175},
    {57,46,22,24,128,1,54,17,37},
    {47,15,16,183,34,223,49,45,183},
    {46,17,33,183,6,98,15,32,183},
    {65,32,73,115,28,128,23,128,205},
    {40,3,9,115,51,192,18,6,223},
    {87,37,9,115,59,77,64,21,47},
  },
  {
    {104,55,44,218,9,54,53,130,226},
    {64,90,70,205,40,41,23,26,57},
    {54,57,112,184,5,41,38,166,213},
    {30,34,26,133,152,116,10,32,134},
    {75,32,12,51,192,255,160,43,51},
    {39,19,53,221,26,114,32,73,255},
    {31,9,65,234,2,15,1,118,73},
    {88,31,35,67,102,85,55,186,85},
    {56,21,23,111,59,205,45,37,192},
    {55,38,70,124,73,102,1,34,98},
  },
  {
    {102,61,71,37,34,53,31,243,192},
    {69,60,71,38,73,119,28,222,37},
    {68,45,128,34,1,47,11,245,171},
    {62,17,19,70,146,85,55,62,70},
    {75,15,9,9,64,255,184,119,16},
    {37,43,37,154,100,163,85,160,1},
    {63,9,92,136,28,64,32,201,85},
    {86,6,28,5,64,255,25,248,1},
    {56,8,17,132,137,255,55,116,128},
    {58,15,20,82,135,57,26,121,40},
  },
  {
    {164,50,31,137,154,133,25,35,218},
    {51,103,44,131,131,123,31,6,158},
    {86,40,64,135,148,224,45,183,128},
    {22,26,17,131,240,154,14,1,209},
    {83,12,13,54,192,255,68,47,28},
    {45,16,21,91,64,222,7,1,197},
    {56,21,39,155,60,138,23,102,213},
    {85,26,85,85,128,128,32,146,171},
    {18,11,7,63,144,171,4,4,246},
    {35,27,10,146,174,171,12,26,128},
  },
  {
    {190,80,35,99,180,80,126,54,45},
    {85,126,47,87,176,51,41,20,32},
    {101,75,128,139,118,146,116,128,85},
    {56,41,15,176,236,85,37,9,62},
    {146,36,19,30,171,255,97,27,20},
    {71,30,17,119,118,255,17,18,138},
    {101,38,60,138,55,70,43,26,142},
    {138,45,61,62,219,1,81,188,64},
    {32,41,20,117,151,142,20,21,163},
    {112,19,12,61,195,128,48,4,24},
  },
};

static constexpr uint8_t kDefaultCoeffProbs[4][8][3][11] = {
  {
    {
      {128,128,128,128,128,128,128,128,128,128,128},
      {128,128,128,128,128,128,128,128,128,128,128},
      {128,128,128,128,128,128,128,128,128,128,128},
    },
    {
      {253,136,254,255,228,219,128,128,128,128,128},
      {189,129,242,255,227,213,255,219,128,128,128},
      {106,126,227,252,214,209,255,255,128,128,128},
    },
    {
      {1,98,248,255,236,226,255,255,128,128,128},
      {181,133,238,254,221,234,255,154,128,128,128},
      {78,134,202,247,198,180,255,219,128,128,128},
    },
    {
      {1,185,249,255,243,255,128,128,128,128,128},
      {184,150,247,255,236,224,128,128,128,128,128},
      {77,110,216,255,236,230,128,128,128,128,128},
    },
    {
      {1,101,251,255,241,255,128,128,128,128,128},
      {170,139,241,252,236,209,255,255,128,128,128},
      {37,116,196,243,228,255,255,255,128,128,128},
    },
    {
      {1,204,254,255,245,255,128,128,128,128,128},
      {207,160,250,255,238,128,128,128,128,128,128},
      {102,103,231,255,211,171,128,128,128,128,128},
    },
    {
      {1,152,252,255,240,255,128,128,128,128,128},
      {177,135,243,255,234,225,128,128,128,128,128},
      {80,129,211,255,194,224,128,128,128,128,128},
    },
    {
      {1,1,255,128,128,128,128,128,128,128,128},
      {246,1,255,128,128,128,128,128,128,128,128},
      {255,128,128,128,128,128,128,128,128,128,128},
    },
  },
  {
    {
      {198,35,237,223,193,187,162,160,145,155,62},
      {131,45,198,221,172,176,220,157,252,221,1},
      {68,47,146,208,149,167,221,162,255,223,128},
    },
    {
      {1,149,241,255,221,224,255,255,128,128,128},
      {184,141,234,253,222,220,255,199,128,128,128},
      {81,99,181,242,176,190,249,202,255,255,128},
    },
    {
      {1,129,232,253,214,197,242,196,255,255,128},
      {99,121,210,250,201,198,255,202,128,128,128},
      {23,91,163,242,170,187,247,210,255,255,128},
    },
    {
      {1,200,246,255,234,255,128,128,128,128,128},
      {109,178,241,255,231,245,255,255,128,128,128},
      {44,130,201,253,205,192,255,255,128,128,128},
    },
    {
      {1,132,239,251,219,209,255,165,128,128,128},
      {94,136,225,251,218,190,255,255,128,128,128},
      {22,100,174,245,186,161,255,199,128,128,128},
    },
    {
      {1,182,249,255,232,235,128,128,128,128,128},
      {124,143,241,255,227,234,128,128,128,128,128},
      {35,77,181,251,193,211,255,205,128,128,128},
    },
    {
      {1,157,247,255,236,231,255,255,128,128,128},
      {121,141,235,255,225,227,255,255,128,128,128},
      {45,99,188,251,195,217,255,224,128,128,128},
    },
    {
      {1,1,251,255,213,255,128,128,128,128,128},
      {203,1,248,255,255,128,128,128,128,128,128},
      {137,1,177,255,224,255,128,128,128,128,128},
    },
  },
  {
    {
      {253,9,248,251,207,208,255,192,128,128,128},
      {175,13,224,243,193,185,249,198,255,255,128},
      {73,17,171,221,161,179,236,167,255,234,128},
    },
    {
      {1,95,247,253,212,183,255,255,128,128,128},
      {239,90,244,250,211,209,255,255,128,128,128},
      {155,77,195,248,188,195,255,255,128,128,128},
    },
    {
      {1,24,239,251,218,219,255,205,128,128,128},
      {201,51,219,255,196,186,128,128,128,128,128},
      {69,46,190,239,201,218,255,228,128,128,128},
    },
    {
      {1,191,251,255,255,128,128,128,128,128,128},
      {223,165,249,255,213,255,128,128,128,128,128},
      {141,124,248,255,255,128,128,128,128,128,128},
    },
    {
      {1,16,248,255,255,128,128,128,128,128,128},
      {190,36,230,255,236,255,128,128,128,128,128},
      {149,1,255,128,128,128,128,128,128,128,128},
    },
    {
      {1,226,255,128,128,128,128,128,128,128,128},
      {247,192,255,128,128,128,128,128,128,128,128},
      {240,128,255,128,128,128,128,128,128,128,128},
    },
    {
      {1,134,252,255,255,128,128,128,128,128,128},
      {213,62,250,255,255,128,128,128,128,128,128},
      {55,93,255,128,128,128,128,128,128,128,128},
    },
    {
      {128,128,128,128,128,128,128,128,128,128,128},
      {128,128,128,128,128,128,128,128,128,128,128},
      {128,128,128,128,128,128,128,128,128,128,128},
    },
  },
  {
    {
      {202,24,213,235,186,191,220,160,240,175,255},
      {126,38,182,232,169,184,228,174,255,187,128},
      {61,46,138,219,151,178,240,170,255,216,128},
    },
    {
      {1,112,230,250,199,191,247,159,255,255,128},
      {166,109,228,252,211,215,255,174,128,128,128},
      {39,77,162,232,172,180,245,178,255,255,128},
    },
    {
      {1,52,220,246,198,199,249,220,255,255,128},
      {124,74,191,243,183,193,250,221,255,255,128},
      {24,71,130,219,154,170,243,182,255,255,128},
    },
    {
      {1,182,225,249,219,240,255,224,128,128,128},
      {149,150,226,252,216,205,255,171,128,128,128},
      {28,108,170,242,183,194,254,223,255,255,128},
    },
    {
      {1,81,230,252,204,203,255,192,128,128,128},
      {123,102,209,247,188,196,255,233,128,128,128},
      {20,95,153,243,164,173,255,203,128,128,128},
    },
    {
      {1,222,248,255,216,213,128,128,128,128,128},
      {168,175,246,252,235,205,255,255,128,128,128},
      {47,116,215,255,211,212,255,255,128,128,128},
    },
    {
      {1,121,236,253,212,214,255,255,128,128,128},
      {141,84,213,252,201,202,255,219,128,128,128},
      {42,80,160,240,162,185,255,205,128,128,128},
    },
    {
      {1,1,255,128,128,128,128,128,128,128,128},
      {244,1,255,128,128,128,128,128,128,128,128},
      {238,1,255,128,128,128,128,128,128,128,128},
    },
  },
};

static constexpr uint8_t kCoeffUpdateProbs[4][8][3][11] = {
  {
    {
      {255,255,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
    },
    {
      {176,246,255,255,255,255,255,255,255,255,255},
      {223,241,252,255,255,255,255,255,255,255,255},
      {249,253,253,255,255,255,255,255,255,255,255},
    },
    {
      {255,244,252,255,255,255,255,255,255,255,255},
      {234,254,254,255,255,255,255,255,255,255,255},
      {253,255,255,255,255,255,255,255,255,255,255},
    },
    {
      {255,246,254,255,255,255,255,255,255,255,255},
      {239,253,254,255,255,255,255,255,255,255,255},
      {254,255,254,255,255,255,255,255,255,255,255},
    },
    {
      {255,248,254,255,255,255,255,255,255,255,255},
      {251,255,254,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
    },
    {
      {255,253,254,255,255,255,255,255,255,255,255},
      {251,254,254,255,255,255,255,255,255,255,255},
      {254,255,254,255,255,255,255,255,255,255,255},
    },
    {
      {255,254,253,255,254,255,255,255,255,255,255},
      {250,255,254,255,254,255,255,255,255,255,255},
      {254,255,255,255,255,255,255,255,255,255,255},
    },
    {
      {255,255,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
    },
  },
  {
    {
      {217,255,255,255,255,255,255,255,255,255,255},
      {225,252,241,253,255,255,254,255,255,255,255},
      {234,250,241,250,253,255,253,254,255,255,255},
    },
    {
      {255,254,255,255,255,255,255,255,255,255,255},
      {223,254,254,255,255,255,255,255,255,255,255},
      {238,253,254,254,255,255,255,255,255,255,255},
    },
    {
      {255,248,254,255,255,255,255,255,255,255,255},
      {249,254,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
    },
    {
      {255,253,255,255,255,255,255,255,255,255,255},
      {247,254,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
    },
    {
      {255,253,254,255,255,255,255,255,255,255,255},
      {252,255,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
    },
    {
      {255,254,254,255,255,255,255,255,255,255,255},
      {253,255,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
    },
    {
      {255,254,253,255,255,255,255,255,255,255,255},
      {250,255,255,255,255,255,255,255,255,255,255},
      {254,255,255,255,255,255,255,255,255,255,255},
    },
    {
      {255,255,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
    },
  },
  {
    {
      {186,251,250,255,255,255,255,255,255,255,255},
      {234,251,244,254,255,255,255,255,255,255,255},
      {251,251,243,253,254,255,254,255,255,255,255},
    },
    {
      {255,253,254,255,255,255,255,255,255,255,255},
      {236,253,254,255,255,255,255,255,255,255,255},
      {251,253,253,254,254,255,255,255,255,255,255},
    },
    {
      {255,254,254,255,255,255,255,255,255,255,255},
      {254,254,254,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
    },
    {
      {255,254,255,255,255,255,255,255,255,255,255},
      {254,254,255,255,255,255,255,255,255,255,255},
      {254,255,255,255,255,255,255,255,255,255,255},
    },
    {
      {255,255,255,255,255,255,255,255,255,255,255},
      {254,255,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
    },
    {
      {255,255,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
    },
    {
      {255,255,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
    },
    {
      {255,255,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
    },
  },
  {
    {
      {248,255,255,255,255,255,255,255,255,255,255},
      {250,254,252,254,255,255,255,255,255,255,255},
      {248,254,249,253,255,255,255,255,255,255,255},
    },
    {
      {255,253,253,255,255,255,255,255,255,255,255},
      {246,253,253,255,255,255,255,255,255,255,255},
      {252,254,251,254,254,255,255,255,255,255,255},
    },
    {
      {255,254,252,255,255,255,255,255,255,255,255},
      {248,254,253,255,255,255,255,255,255,255,255},
      {253,255,254,254,255,255,255,255,255,255,255},
    },
    {
      {255,251,254,255,255,255,255,255,255,255,255},
      {245,251,254,255,255,255,255,255,255,255,255},
      {253,253,254,255,255,255,255,255,255,255,255},
    },
    {
      {255,251,253,255,255,255,255,255,255,255,255},
      {252,253,254,255,255,255,255,255,255,255,255},
      {255,254,255,255,255,255,255,255,255,255,255},
    },
    {
      {255,252,255,255,255,255,255,255,255,255,255},
      {249,255,254,255,255,255,255,255,255,255,255},
      {255,255,254,255,255,255,255,255,255,255,255},
    },
    {
      {255,255,253,255,255,255,255,255,255,255,255},
      {250,255,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
    },
    {
      {255,255,255,255,255,255,255,255,255,255,255},
      {254,255,255,255,255,255,255,255,255,255,255},
      {255,255,255,255,255,255,255,255,255,255,255},
    },
  },
};

static constexpr int8_t kCoeffTree[22] = {
    -11, 2,
    -0, 4,
    -1, 6,
    8, 12,
    -2, 10,
    -3, -4,
    14, 16,
    -5, -6,
    18, 20,
    -7, -8,
    -9, -10
};

static constexpr uint8_t kCoeffBands[16] = {
    0, 1, 2, 3, 6, 4, 5, 6, 6, 6, 6, 6, 6, 6, 6, 7
};

static constexpr uint8_t kZigzag[16] = {
    0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15
};

inline int vp8_decode_coeffs(BoolDecoder& bd,
                             const uint8_t coeff_probs[4][8][3][11],
                             int plane, int ctx, int dc_q, int ac_q,
                             int16_t coeffs[16]) {
    static constexpr uint8_t kCat1[1]  = {159};
    static constexpr uint8_t kCat2[2]  = {165, 145};
    static constexpr uint8_t kCat3[3]  = {173, 148, 140};
    static constexpr uint8_t kCat4[4]  = {176, 155, 140, 135};
    static constexpr uint8_t kCat5[5]  = {180, 157, 141, 134, 130};
    static constexpr uint8_t kCat6[11] = {254, 254, 243, 230, 196, 177, 153, 140, 133, 130, 129};
    static constexpr const uint8_t* kCatProbs[6] = {kCat1, kCat2, kCat3, kCat4, kCat5, kCat6};
    static constexpr uint8_t kCatLen[6] = {1, 2, 3, 4, 5, 11};
    static constexpr int kCatBase[6] = {5, 7, 11, 19, 35, 67};

    const int first = (plane == 0) ? 1 : 0;
    bool skip_eob = false;
    int has_nz = 0;

    for (int c = first; c < 16; ++c) {
        const uint8_t* probs = coeff_probs[plane][kCoeffBands[c]][ctx];
        int tok;
        if (skip_eob) {
            int i = 2;
            while ((i = kCoeffTree[i + bd.read_bool(probs[i >> 1])]) > 0) {}
            tok = -i;
        } else {
            tok = bd.read_tree(kCoeffTree, probs);
        }
        if (tok == 11) break; // DCT_EOB
        if (tok == 0) {       // DCT_0
            ctx = 0;
            skip_eob = true;
            continue;
        }
        skip_eob = false;
        int v = 0;
        if (tok == 1) {
            v = 1;
            ctx = 1;
        } else if (tok <= 4) {
            v = tok;
            ctx = 2;
        } else {
            int cat = tok - 5;
            int extra = 0;
            for (int b = 0; b < kCatLen[cat]; ++b)
                extra = (extra << 1) | bd.read_bool(kCatProbs[cat][b]);
            v = kCatBase[cat] + extra;
            ctx = 2;
        }
        if (bd.read_flag()) v = -v;
        coeffs[kZigzag[c]] = static_cast<int16_t>(v * ((c == 0) ? dc_q : ac_q));
        has_nz = 1;
    }
    return has_nz;
}

inline void vp8_iwht4x4(const int16_t in[16], int16_t out[16]) {
    int tmp[16];
    for (int i = 0; i < 4; ++i) {
        int a = in[0 + i] + in[12 + i];
        int b = in[4 + i] + in[8 + i];
        int c = in[4 + i] - in[8 + i];
        int d = in[0 + i] - in[12 + i];
        tmp[0 + i]  = a + b;
        tmp[4 + i]  = c + d;
        tmp[8 + i]  = a - b;
        tmp[12 + i] = d - c;
    }
    for (int i = 0; i < 4; ++i) {
        int* r = tmp + i * 4;
        int a = r[0] + r[3];
        int b = r[1] + r[2];
        int c = r[1] - r[2];
        int d = r[0] - r[3];
        out[i * 4 + 0] = static_cast<int16_t>((a + b + 3) >> 3);
        out[i * 4 + 1] = static_cast<int16_t>((c + d + 3) >> 3);
        out[i * 4 + 2] = static_cast<int16_t>((a - b + 3) >> 3);
        out[i * 4 + 3] = static_cast<int16_t>((d - c + 3) >> 3);
    }
}

inline void vp8_idct4x4_add(const int16_t in[16], uint8_t* dst, int stride) {
    static constexpr int kCosPi8Sqrt2Minus1 = 20091;
    static constexpr int kSinPi8Sqrt2 = 35468;
    int tmp[16];
    for (int i = 0; i < 4; ++i) {
        int a1 = in[0 + i] + in[8 + i];
        int b1 = in[0 + i] - in[8 + i];
        int t1 = (in[4 + i] * kSinPi8Sqrt2) >> 16;
        int t2 = in[12 + i] + ((in[12 + i] * kCosPi8Sqrt2Minus1) >> 16);
        int c1 = t1 - t2;
        t1 = in[4 + i] + ((in[4 + i] * kCosPi8Sqrt2Minus1) >> 16);
        t2 = (in[12 + i] * kSinPi8Sqrt2) >> 16;
        int d1 = t1 + t2;
        tmp[0 + i]  = a1 + d1;
        tmp[12 + i] = a1 - d1;
        tmp[4 + i]  = b1 + c1;
        tmp[8 + i]  = b1 - c1;
    }
    for (int i = 0; i < 4; ++i) {
        int* r = tmp + i * 4;
        int a1 = r[0] + r[2];
        int b1 = r[0] - r[2];
        int t1 = (r[1] * kSinPi8Sqrt2) >> 16;
        int t2 = r[3] + ((r[3] * kCosPi8Sqrt2Minus1) >> 16);
        int c1 = t1 - t2;
        t1 = r[1] + ((r[1] * kCosPi8Sqrt2Minus1) >> 16);
        t2 = (r[3] * kSinPi8Sqrt2) >> 16;
        int d1 = t1 + t2;
        uint8_t* row = dst + i * stride;
        row[0] = clamp_byte(row[0] + ((a1 + d1 + 4) >> 3));
        row[1] = clamp_byte(row[1] + ((b1 + c1 + 4) >> 3));
        row[2] = clamp_byte(row[2] + ((b1 - c1 + 4) >> 3));
        row[3] = clamp_byte(row[3] + ((a1 - d1 + 4) >> 3));
    }
}

inline void vp8_idct_dc_add(int16_t dc, uint8_t* dst, int stride) {
    int v = (dc + 4) >> 3;
    if (v == 0) return;
    for (int r = 0; r < 4; ++r) {
        uint8_t* row = dst + r * stride;
        row[0] = clamp_byte(row[0] + v);
        row[1] = clamp_byte(row[1] + v);
        row[2] = clamp_byte(row[2] + v);
        row[3] = clamp_byte(row[3] + v);
    }
}

inline uint8_t vp8_avg2(int a, int b) { return static_cast<uint8_t>((a + b + 1) >> 1); }
inline uint8_t vp8_avg3(int a, int b, int c) { return static_cast<uint8_t>((a + 2 * b + c + 2) >> 2); }

inline void vp8_predict_block(uint8_t* dst, int stride, int size, int mode, bool has_above, bool has_left) {
    const uint8_t* above = dst - stride;
    if (mode == VP8_DC_PRED) {
        int dc = 128;
        if (has_above && has_left) {
            int sum = 0;
            for (int i = 0; i < size; ++i) sum += above[i] + dst[i * stride - 1];
            dc = (sum + size) >> (size == 16 ? 5 : 4);
        } else if (has_above) {
            int sum = 0;
            for (int i = 0; i < size; ++i) sum += above[i];
            dc = (sum + (size >> 1)) >> (size == 16 ? 4 : 3);
        } else if (has_left) {
            int sum = 0;
            for (int i = 0; i < size; ++i) sum += dst[i * stride - 1];
            dc = (sum + (size >> 1)) >> (size == 16 ? 4 : 3);
        }
        for (int r = 0; r < size; ++r) std::memset(dst + r * stride, dc, static_cast<size_t>(size));
    } else if (mode == VP8_V_PRED) {
        for (int r = 0; r < size; ++r) std::memcpy(dst + r * stride, above, static_cast<size_t>(size));
    } else if (mode == VP8_H_PRED) {
        for (int r = 0; r < size; ++r) std::memset(dst + r * stride, dst[r * stride - 1], static_cast<size_t>(size));
    } else { // VP8_TM_PRED
        int tl = above[-1];
        for (int r = 0; r < size; ++r) {
            int l = dst[r * stride - 1] - tl;
            uint8_t* row = dst + r * stride;
            for (int c = 0; c < size; ++c) row[c] = clamp_byte(above[c] + l);
        }
    }
}

inline void vp8_predict_4x4(uint8_t* dst, int stride, int mode, const uint8_t mb_above_right[4], int bx) {
    const uint8_t* ar = dst - stride;
    uint8_t A[8];
    A[0] = ar[0]; A[1] = ar[1]; A[2] = ar[2]; A[3] = ar[3];
    if (bx < 3) {
        A[4] = ar[4]; A[5] = ar[5]; A[6] = ar[6]; A[7] = ar[7];
    } else {
        A[4] = mb_above_right[0]; A[5] = mb_above_right[1];
        A[6] = mb_above_right[2]; A[7] = mb_above_right[3];
    }
    int P = ar[-1];
    int L[4] = {dst[-1], dst[stride - 1], dst[2 * stride - 1], dst[3 * stride - 1]};

    uint8_t* r0 = dst;
    uint8_t* r1 = dst + stride;
    uint8_t* r2 = dst + 2 * stride;
    uint8_t* r3 = dst + 3 * stride;

    switch (mode) {
    case VP8_B_DC_PRED: {
        uint8_t dc = static_cast<uint8_t>((A[0] + A[1] + A[2] + A[3] + L[0] + L[1] + L[2] + L[3] + 4) >> 3);
        for (int r = 0; r < 4; ++r) std::memset(dst + r * stride, dc, 4);
        break;
    }
    case VP8_B_TM_PRED: {
        for (int r = 0; r < 4; ++r) {
            uint8_t* row = dst + r * stride;
            for (int c = 0; c < 4; ++c) row[c] = clamp_byte(L[r] + A[c] - P);
        }
        break;
    }
    case VP8_B_VE_PRED: {
        uint8_t v0 = vp8_avg3(P, A[0], A[1]);
        uint8_t v1 = vp8_avg3(A[0], A[1], A[2]);
        uint8_t v2 = vp8_avg3(A[1], A[2], A[3]);
        uint8_t v3 = vp8_avg3(A[2], A[3], A[4]);
        for (int r = 0; r < 4; ++r) {
            uint8_t* row = dst + r * stride;
            row[0] = v0; row[1] = v1; row[2] = v2; row[3] = v3;
        }
        break;
    }
    case VP8_B_HE_PRED: {
        std::memset(r0, vp8_avg3(P, L[0], L[1]), 4);
        std::memset(r1, vp8_avg3(L[0], L[1], L[2]), 4);
        std::memset(r2, vp8_avg3(L[1], L[2], L[3]), 4);
        std::memset(r3, vp8_avg3(L[2], L[3], L[3]), 4);
        break;
    }
    case VP8_B_LD_PRED: {
        r0[0] = vp8_avg3(A[0], A[1], A[2]);
        r0[1] = r1[0] = vp8_avg3(A[1], A[2], A[3]);
        r0[2] = r1[1] = r2[0] = vp8_avg3(A[2], A[3], A[4]);
        r0[3] = r1[2] = r2[1] = r3[0] = vp8_avg3(A[3], A[4], A[5]);
        r1[3] = r2[2] = r3[1] = vp8_avg3(A[4], A[5], A[6]);
        r2[3] = r3[2] = vp8_avg3(A[5], A[6], A[7]);
        r3[3] = vp8_avg3(A[6], A[7], A[7]);
        break;
    }
    case VP8_B_RD_PRED: {
        r3[0] = vp8_avg3(L[3], L[2], L[1]);
        r2[0] = r3[1] = vp8_avg3(L[2], L[1], L[0]);
        r1[0] = r2[1] = r3[2] = vp8_avg3(L[1], L[0], P);
        r0[0] = r1[1] = r2[2] = r3[3] = vp8_avg3(L[0], P, A[0]);
        r0[1] = r1[2] = r2[3] = vp8_avg3(P, A[0], A[1]);
        r0[2] = r1[3] = vp8_avg3(A[0], A[1], A[2]);
        r0[3] = vp8_avg3(A[1], A[2], A[3]);
        break;
    }
    case VP8_B_VR_PRED: {
        r0[0] = r2[1] = vp8_avg2(P, A[0]);
        r0[1] = r2[2] = vp8_avg2(A[0], A[1]);
        r0[2] = r2[3] = vp8_avg2(A[1], A[2]);
        r0[3] = vp8_avg2(A[2], A[3]);
        r1[0] = r3[1] = vp8_avg3(L[0], P, A[0]);
        r1[1] = r3[2] = vp8_avg3(P, A[0], A[1]);
        r1[2] = r3[3] = vp8_avg3(A[0], A[1], A[2]);
        r1[3] = vp8_avg3(A[1], A[2], A[3]);
        r2[0] = vp8_avg3(L[1], L[0], P);
        r3[0] = vp8_avg3(L[2], L[1], L[0]);
        break;
    }
    case VP8_B_VL_PRED: {
        r0[0] = vp8_avg2(A[0], A[1]);
        r0[1] = r2[0] = vp8_avg2(A[1], A[2]);
        r0[2] = r2[1] = vp8_avg2(A[2], A[3]);
        r0[3] = r2[2] = vp8_avg2(A[3], A[4]);
        r1[0] = vp8_avg3(A[0], A[1], A[2]);
        r1[1] = r3[0] = vp8_avg3(A[1], A[2], A[3]);
        r1[2] = r3[1] = vp8_avg3(A[2], A[3], A[4]);
        r1[3] = r3[2] = vp8_avg3(A[3], A[4], A[5]);
        r2[3] = vp8_avg3(A[4], A[5], A[6]);
        r3[3] = vp8_avg3(A[5], A[6], A[7]);
        break;
    }
    case VP8_B_HD_PRED: {
        r0[0] = r1[2] = vp8_avg2(P, L[0]);
        r0[1] = r1[3] = vp8_avg3(L[0], P, A[0]);
        r0[2] = vp8_avg3(P, A[0], A[1]);
        r0[3] = vp8_avg3(A[0], A[1], A[2]);
        r1[0] = r2[2] = vp8_avg2(L[0], L[1]);
        r1[1] = r2[3] = vp8_avg3(L[1], L[0], P);
        r2[0] = r3[2] = vp8_avg2(L[1], L[2]);
        r2[1] = r3[3] = vp8_avg3(L[2], L[1], L[0]);
        r3[0] = vp8_avg2(L[2], L[3]);
        r3[1] = vp8_avg3(L[3], L[2], L[1]);
        break;
    }
    case VP8_B_HU_PRED: {
        r0[0] = vp8_avg2(L[0], L[1]);
        r0[1] = vp8_avg3(L[0], L[1], L[2]);
        r0[2] = r1[0] = vp8_avg2(L[1], L[2]);
        r0[3] = r1[1] = vp8_avg3(L[1], L[2], L[3]);
        r1[2] = r2[0] = vp8_avg2(L[2], L[3]);
        r1[3] = r2[1] = vp8_avg3(L[2], L[3], L[3]);
        r2[2] = r2[3] = r3[0] = r3[1] = r3[2] = r3[3] = static_cast<uint8_t>(L[3]);
        break;
    }
    default: break;
    }
}

inline void vp8_lf_simple_edge(uint8_t* p, int step, int blim) {
    int p1 = p[-2 * step], p0 = p[-step], q0 = p[0], q1 = p[step];
    if (std::abs(p0 - q0) * 2 + (std::abs(p1 - q1) >> 1) > blim) return;
    int w = clamp_s8(clamp_s8(p1 - q1) + 3 * (q0 - p0));
    int a1 = clamp_s8(w + 4) >> 3;
    int a2 = clamp_s8(w + 3) >> 3;
    p[-step] = clamp_byte(p0 + a2);
    p[0]     = clamp_byte(q0 - a1);
}

inline void vp8_lf_normal_edge(uint8_t* p, int step, int ilim, int blim, int hev_thresh, bool is_mb) {
    int p3 = p[-4 * step], p2 = p[-3 * step], p1 = p[-2 * step], p0 = p[-step];
    int q0 = p[0], q1 = p[step], q2 = p[2 * step], q3 = p[3 * step];
    if (std::abs(p0 - q0) * 2 + (std::abs(p1 - q1) >> 1) > blim) return;
    if (std::abs(p3 - p2) > ilim || std::abs(p2 - p1) > ilim || std::abs(p1 - p0) > ilim ||
        std::abs(q3 - q2) > ilim || std::abs(q2 - q1) > ilim || std::abs(q1 - q0) > ilim)
        return;

    bool hev = (std::abs(p1 - p0) > hev_thresh) || (std::abs(q1 - q0) > hev_thresh);
    if (is_mb && !hev) {
        int w = clamp_s8(clamp_s8(p1 - q1) + 3 * (q0 - p0));
        int a0 = (27 * w + 63) >> 7;
        int a1 = (18 * w + 63) >> 7;
        int a2 = ( 9 * w + 63) >> 7;
        p[-3 * step] = clamp_byte(p2 + a2);
        p[-2 * step] = clamp_byte(p1 + a1);
        p[-step]     = clamp_byte(p0 + a0);
        p[0]         = clamp_byte(q0 - a0);
        p[step]      = clamp_byte(q1 - a1);
        p[2 * step]  = clamp_byte(q2 - a2);
    } else {
        int w = clamp_s8((hev ? clamp_s8(p1 - q1) : 0) + 3 * (q0 - p0));
        int a1 = clamp_s8(w + 4) >> 3;
        int a2 = clamp_s8(w + 3) >> 3;
        p[-step] = clamp_byte(p0 + a2);
        p[0]     = clamp_byte(q0 - a1);
        if (!hev) {
            int a3 = (a1 + 1) >> 1;
            p[-2 * step] = clamp_byte(p1 + a3);
            p[step]      = clamp_byte(q1 - a3);
        }
    }
}

inline bool decode_vp8_chunk(const uint8_t* data, size_t len, ImageRgba& out) {
    if (!data || len < 10) return false;
    uint32_t tag = rd_le24(data);
    if ((tag & 1u) != 0) return false; // keyframe only
    uint32_t first_part_size = tag >> 5;
    if (data[3] != 0x9D || data[4] != 0x01 || data[5] != 0x2A) return false;
    int width  = static_cast<int>(abi::rd_le16(data + 6) & 0x3FFFu);
    int height = static_cast<int>(abi::rd_le16(data + 8) & 0x3FFFu);
    if (width <= 0 || height <= 0 || width > 16384 || height > 16384 ||
        static_cast<uint64_t>(width) * static_cast<uint64_t>(height) > 64ULL * 1024u * 1024u)
        return false;
    if (10u + first_part_size > len) return false;

    BoolDecoder bd0;
    if (!bd0.init(data + 10, first_part_size)) return false;

    (void)bd0.read_flag(); // color_space
    (void)bd0.read_flag(); // clamping_type

    // Segmentation header
    bool seg_enabled = bd0.read_flag() != 0;
    bool seg_update_map = false;
    bool seg_abs = false;
    int seg_q[4]{};
    int seg_lf[4]{};
    uint8_t seg_probs[3] = {255, 255, 255};
    if (seg_enabled) {
        seg_update_map = bd0.read_flag() != 0;
        bool update_data = bd0.read_flag() != 0;
        if (update_data) {
            seg_abs = bd0.read_flag() != 0;
            for (int i = 0; i < 4; ++i) seg_q[i]  = bd0.read_flag() ? bd0.read_signed(7) : 0;
            for (int i = 0; i < 4; ++i) seg_lf[i] = bd0.read_flag() ? bd0.read_signed(6) : 0;
        }
        if (seg_update_map) {
            for (int i = 0; i < 3; ++i) seg_probs[i] = bd0.read_flag() ? static_cast<uint8_t>(bd0.read_lit(8)) : 255;
        }
    }

    // Loop filter header
    bool simple_filter = bd0.read_flag() != 0;
    int lf_level = static_cast<int>(bd0.read_lit(6));
    int sharpness = static_cast<int>(bd0.read_lit(3));
    bool lf_delta_enabled = bd0.read_flag() != 0;
    int ref_lf_deltas[4]{};
    int mode_lf_deltas[4]{};
    if (lf_delta_enabled) {
        if (bd0.read_flag()) {
            for (int i = 0; i < 4; ++i) if (bd0.read_flag()) ref_lf_deltas[i] = bd0.read_signed(6);
            for (int i = 0; i < 4; ++i) if (bd0.read_flag()) mode_lf_deltas[i] = bd0.read_signed(6);
        }
    }

    // Token partitions
    int num_parts = 1 << bd0.read_lit(2);
    size_t tok_off = 10u + first_part_size;
    size_t sz_tbl_bytes = static_cast<size_t>(num_parts - 1) * 3u;
    if (tok_off + sz_tbl_bytes > len) return false;
    BoolDecoder part_bd[8];
    size_t cur = tok_off + sz_tbl_bytes;
    for (int p = 0; p < num_parts - 1; ++p) {
        uint32_t psz = rd_le24(data + tok_off + static_cast<size_t>(p) * 3u);
        if (psz > len - cur) return false;
        if (!part_bd[p].init(data + cur, psz)) return false;
        cur += psz;
    }
    if (!part_bd[num_parts - 1].init(data + cur, len - cur)) return false;

    // Quantization indices
    int y_ac_qi    = static_cast<int>(bd0.read_lit(7));
    int y_dc_d     = bd0.read_flag() ? bd0.read_signed(4) : 0;
    int y2_dc_d    = bd0.read_flag() ? bd0.read_signed(4) : 0;
    int y2_ac_d    = bd0.read_flag() ? bd0.read_signed(4) : 0;
    int uv_dc_d    = bd0.read_flag() ? bd0.read_signed(4) : 0;
    int uv_ac_d    = bd0.read_flag() ? bd0.read_signed(4) : 0;

    struct Quant { int y1_dc, y1_ac, y2_dc, y2_ac, uv_dc, uv_ac; };
    Quant quants[4];
    auto clamp_q = [](int v) { return v < 0 ? 0 : (v > 127 ? 127 : v); };
    for (int s = 0; s < 4; ++s) {
        int q = seg_enabled ? (seg_abs ? seg_q[s] : (y_ac_qi + seg_q[s])) : y_ac_qi;
        quants[s].y1_dc = kDcQlookup[clamp_q(q + y_dc_d)];
        quants[s].y1_ac = kAcQlookup[clamp_q(q)];
        quants[s].y2_dc = kDcQlookup[clamp_q(q + y2_dc_d)] * 2;
        int y2_ac = (kAcQlookup[clamp_q(q + y2_ac_d)] * 155) / 100;
        quants[s].y2_ac = (y2_ac < 8) ? 8 : y2_ac;
        int uv_dc = kDcQlookup[clamp_q(q + uv_dc_d)];
        quants[s].uv_dc = (uv_dc > 132) ? 132 : uv_dc;
        quants[s].uv_ac = kAcQlookup[clamp_q(q + uv_ac_d)];
    }

    (void)bd0.read_flag(); // refresh_entropy_probs

    // Coefficient probabilities
    uint8_t coeff_probs[4][8][3][11];
    std::memcpy(coeff_probs, kDefaultCoeffProbs, sizeof(coeff_probs));
    for (int t = 0; t < 4; ++t)
        for (int b = 0; b < 8; ++b)
            for (int c = 0; c < 3; ++c)
                for (int p = 0; p < 11; ++p)
                    if (bd0.read_bool(kCoeffUpdateProbs[t][b][c][p]))
                        coeff_probs[t][b][c][p] = static_cast<uint8_t>(bd0.read_lit(8));

    bool mb_no_skip = bd0.read_flag() != 0;
    uint8_t prob_skip_false = mb_no_skip ? static_cast<uint8_t>(bd0.read_lit(8)) : 0;

    // Frame YUV420 buffers with 1-px top/left borders (+ 4-px right padding)
    const int mb_cols = (width + 15) >> 4;
    const int mb_rows = (height + 15) >> 4;
    const int y_stride  = mb_cols * 16 + 1 + 4;
    const int uv_stride = mb_cols * 8 + 1 + 4;
    std::vector<uint8_t> y_buf(static_cast<size_t>(mb_rows * 16 + 1) * y_stride, 127);
    std::vector<uint8_t> u_buf(static_cast<size_t>(mb_rows * 8 + 1) * uv_stride, 127);
    std::vector<uint8_t> v_buf(static_cast<size_t>(mb_rows * 8 + 1) * uv_stride, 127);
    for (int y = 1; y <= mb_rows * 16; ++y) y_buf[static_cast<size_t>(y) * y_stride] = 129;
    for (int y = 1; y <= mb_rows * 8;  ++y) {
        u_buf[static_cast<size_t>(y) * uv_stride] = 129;
        v_buf[static_cast<size_t>(y) * uv_stride] = 129;
    }

    std::vector<uint8_t> above_bmode(static_cast<size_t>(mb_cols) * 4, VP8_B_DC_PRED);
    std::vector<uint8_t> above_nz_y(static_cast<size_t>(mb_cols) * 4, 0);
    std::vector<uint8_t> above_nz_u(static_cast<size_t>(mb_cols) * 2, 0);
    std::vector<uint8_t> above_nz_v(static_cast<size_t>(mb_cols) * 2, 0);
    std::vector<uint8_t> above_nz_y2(static_cast<size_t>(mb_cols), 0);

    struct MbLf { uint8_t lvl; uint8_t sub; };
    std::vector<MbLf> mb_lf(static_cast<size_t>(mb_cols) * mb_rows, {0, 0});

    for (int mb_y = 0; mb_y < mb_rows; ++mb_y) {
        BoolDecoder& pbd = part_bd[mb_y & (num_parts - 1)];
        uint8_t left_bmode[4] = {VP8_B_DC_PRED, VP8_B_DC_PRED, VP8_B_DC_PRED, VP8_B_DC_PRED};
        uint8_t left_nz_y[4]{}, left_nz_u[2]{}, left_nz_v[2]{};
        uint8_t left_nz_y2 = 0;

        for (int mb_x = 0; mb_x < mb_cols; ++mb_x) {
            int seg_id = (seg_enabled && seg_update_map) ? bd0.read_tree(kMbSegmentTree, seg_probs) : 0;
            bool skip = mb_no_skip ? (bd0.read_bool(prob_skip_false) != 0) : false;
            int y_mode = bd0.read_tree(kKfYModeTree, kKfYModeProb);

            uint8_t bmodes[4][4];
            if (y_mode == VP8_B_PRED) {
                for (int by = 0; by < 4; ++by) {
                    for (int bx = 0; bx < 4; ++bx) {
                        int a = above_bmode[static_cast<size_t>(mb_x) * 4 + bx];
                        int l = left_bmode[by];
                        uint8_t bm = static_cast<uint8_t>(bd0.read_tree(kBModeTree, kKfBModeProb[a][l]));
                        bmodes[by][bx] = bm;
                        above_bmode[static_cast<size_t>(mb_x) * 4 + bx] = bm;
                        left_bmode[by] = bm;
                    }
                }
            } else {
                uint8_t bm = VP8_B_DC_PRED;
                if (y_mode == VP8_V_PRED) bm = VP8_B_VE_PRED;
                else if (y_mode == VP8_H_PRED) bm = VP8_B_HE_PRED;
                else if (y_mode == VP8_TM_PRED) bm = VP8_B_TM_PRED;
                for (int i = 0; i < 4; ++i) {
                    above_bmode[static_cast<size_t>(mb_x) * 4 + i] = bm;
                    left_bmode[i] = bm;
                }
            }
            int uv_mode = bd0.read_tree(kUvModeTree, kKfUvModeProb);

            // Compute loop filter level for this MB
            int lvl = seg_enabled ? (seg_abs ? seg_lf[seg_id] : (lf_level + seg_lf[seg_id])) : lf_level;
            if (lf_delta_enabled) {
                lvl += ref_lf_deltas[0]; // INTRA_FRAME
                if (y_mode == VP8_B_PRED) lvl += mode_lf_deltas[0];
            }
            lvl = lvl < 0 ? 0 : (lvl > 63 ? 63 : lvl);

            uint8_t* y_dst = y_buf.data() + static_cast<size_t>(mb_y * 16 + 1) * y_stride + (mb_x * 16 + 1);
            uint8_t* u_dst = u_buf.data() + static_cast<size_t>(mb_y * 8 + 1) * uv_stride + (mb_x * 8 + 1);
            uint8_t* v_dst = v_buf.data() + static_cast<size_t>(mb_y * 8 + 1) * uv_stride + (mb_x * 8 + 1);

            const Quant& q = quants[seg_id];
            bool any_nz = false;

            if (y_mode != VP8_B_PRED) {
                vp8_predict_block(y_dst, y_stride, 16, y_mode, mb_y > 0, mb_x > 0);
                int16_t y2_dc[16]{};
                if (!skip) {
                    int16_t y2_in[16]{};
                    int nz2 = vp8_decode_coeffs(pbd, coeff_probs, 1,
                                                above_nz_y2[static_cast<size_t>(mb_x)] + left_nz_y2,
                                                q.y2_dc, q.y2_ac, y2_in);
                    above_nz_y2[static_cast<size_t>(mb_x)] = left_nz_y2 = static_cast<uint8_t>(nz2);
                    if (nz2) {
                        vp8_iwht4x4(y2_in, y2_dc);
                        any_nz = true;
                    }
                    for (int by = 0; by < 4; ++by) {
                        for (int bx = 0; bx < 4; ++bx) {
                            int16_t c[16]{};
                            c[0] = y2_dc[by * 4 + bx];
                            int nz = vp8_decode_coeffs(pbd, coeff_probs, 0,
                                                       above_nz_y[static_cast<size_t>(mb_x) * 4 + bx] + left_nz_y[by],
                                                       q.y1_dc, q.y1_ac, c);
                            above_nz_y[static_cast<size_t>(mb_x) * 4 + bx] = left_nz_y[by] = static_cast<uint8_t>(nz);
                            uint8_t* sub = y_dst + by * 4 * y_stride + bx * 4;
                            if (nz) {
                                vp8_idct4x4_add(c, sub, y_stride);
                                any_nz = true;
                            } else if (c[0] != 0) {
                                vp8_idct_dc_add(c[0], sub, y_stride);
                            }
                        }
                    }
                } else {
                    above_nz_y2[static_cast<size_t>(mb_x)] = left_nz_y2 = 0;
                    for (int i = 0; i < 4; ++i) {
                        above_nz_y[static_cast<size_t>(mb_x) * 4 + i] = 0;
                        left_nz_y[i] = 0;
                    }
                }
            } else {
                uint8_t mb_ar[4];
                const uint8_t* top_row = y_dst - y_stride;
                if (mb_x + 1 < mb_cols) {
                    std::memcpy(mb_ar, top_row + 16, 4);
                } else {
                    uint8_t edge = (mb_y > 0) ? top_row[15] : 127;
                    mb_ar[0] = mb_ar[1] = mb_ar[2] = mb_ar[3] = edge;
                }
                for (int by = 0; by < 4; ++by) {
                    for (int bx = 0; bx < 4; ++bx) {
                        uint8_t* sub = y_dst + by * 4 * y_stride + bx * 4;
                        vp8_predict_4x4(sub, y_stride, bmodes[by][bx], mb_ar, bx);
                        if (!skip) {
                            int16_t c[16]{};
                            int nz = vp8_decode_coeffs(pbd, coeff_probs, 3,
                                                       above_nz_y[static_cast<size_t>(mb_x) * 4 + bx] + left_nz_y[by],
                                                       q.y1_dc, q.y1_ac, c);
                            above_nz_y[static_cast<size_t>(mb_x) * 4 + bx] = left_nz_y[by] = static_cast<uint8_t>(nz);
                            if (nz) {
                                vp8_idct4x4_add(c, sub, y_stride);
                                any_nz = true;
                            }
                        } else {
                            above_nz_y[static_cast<size_t>(mb_x) * 4 + bx] = 0;
                            left_nz_y[by] = 0;
                        }
                    }
                }
            }

            // Chroma U and V (8x8)
            vp8_predict_block(u_dst, uv_stride, 8, uv_mode, mb_y > 0, mb_x > 0);
            vp8_predict_block(v_dst, uv_stride, 8, uv_mode, mb_y > 0, mb_x > 0);
            if (!skip) {
                for (int by = 0; by < 2; ++by) {
                    for (int bx = 0; bx < 2; ++bx) {
                        int16_t c[16]{};
                        int nz = vp8_decode_coeffs(pbd, coeff_probs, 2,
                                                   above_nz_u[static_cast<size_t>(mb_x) * 2 + bx] + left_nz_u[by],
                                                   q.uv_dc, q.uv_ac, c);
                        above_nz_u[static_cast<size_t>(mb_x) * 2 + bx] = left_nz_u[by] = static_cast<uint8_t>(nz);
                        if (nz) {
                            vp8_idct4x4_add(c, u_dst + by * 4 * uv_stride + bx * 4, uv_stride);
                            any_nz = true;
                        }
                    }
                }
                for (int by = 0; by < 2; ++by) {
                    for (int bx = 0; bx < 2; ++bx) {
                        int16_t c[16]{};
                        int nz = vp8_decode_coeffs(pbd, coeff_probs, 2,
                                                   above_nz_v[static_cast<size_t>(mb_x) * 2 + bx] + left_nz_v[by],
                                                   q.uv_dc, q.uv_ac, c);
                        above_nz_v[static_cast<size_t>(mb_x) * 2 + bx] = left_nz_v[by] = static_cast<uint8_t>(nz);
                        if (nz) {
                            vp8_idct4x4_add(c, v_dst + by * 4 * uv_stride + bx * 4, uv_stride);
                            any_nz = true;
                        }
                    }
                }
            } else {
                for (int i = 0; i < 2; ++i) {
                    above_nz_u[static_cast<size_t>(mb_x) * 2 + i] = left_nz_u[i] = 0;
                    above_nz_v[static_cast<size_t>(mb_x) * 2 + i] = left_nz_v[i] = 0;
                }
            }

            mb_lf[static_cast<size_t>(mb_y) * mb_cols + mb_x] = {
                static_cast<uint8_t>(lvl),
                static_cast<uint8_t>((any_nz || y_mode == VP8_B_PRED) ? 1 : 0)
            };
        }
    }

    // In-loop deblocking filter (RFC 6386 Section 15)
    if (lf_level > 0 || seg_enabled) {
        for (int mb_y = 0; mb_y < mb_rows; ++mb_y) {
            for (int mb_x = 0; mb_x < mb_cols; ++mb_x) {
                const MbLf& info = mb_lf[static_cast<size_t>(mb_y) * mb_cols + mb_x];
                int lvl = info.lvl;
                if (lvl == 0) continue;

                int ilim = lvl;
                if (sharpness > 0) {
                    ilim >>= (sharpness > 4) ? 2 : 1;
                    if (ilim > 9 - sharpness) ilim = 9 - sharpness;
                }
                if (ilim < 1) ilim = 1;
                int hev_t = (lvl >= 40) ? 2 : ((lvl >= 15) ? 1 : 0);
                int mblim = 2 * (lvl + 2) + ilim;
                int blim  = 2 * lvl + ilim;

                uint8_t* y_dst = y_buf.data() + static_cast<size_t>(mb_y * 16 + 1) * y_stride + (mb_x * 16 + 1);
                uint8_t* u_dst = u_buf.data() + static_cast<size_t>(mb_y * 8 + 1) * uv_stride + (mb_x * 8 + 1);
                uint8_t* v_dst = v_buf.data() + static_cast<size_t>(mb_y * 8 + 1) * uv_stride + (mb_x * 8 + 1);

                if (simple_filter) {
                    if (mb_x > 0)
                        for (int r = 0; r < 16; ++r) vp8_lf_simple_edge(y_dst + r * y_stride, 1, mblim);
                    if (info.sub)
                        for (int e = 4; e < 16; e += 4)
                            for (int r = 0; r < 16; ++r) vp8_lf_simple_edge(y_dst + r * y_stride + e, 1, blim);
                    if (mb_y > 0)
                        for (int c = 0; c < 16; ++c) vp8_lf_simple_edge(y_dst + c, y_stride, mblim);
                    if (info.sub)
                        for (int e = 4; e < 16; e += 4)
                            for (int c = 0; c < 16; ++c) vp8_lf_simple_edge(y_dst + e * y_stride + c, y_stride, blim);
                } else {
                    if (mb_x > 0) {
                        for (int r = 0; r < 16; ++r) vp8_lf_normal_edge(y_dst + r * y_stride, 1, ilim, mblim, hev_t, true);
                        for (int r = 0; r < 8; ++r) {
                            vp8_lf_normal_edge(u_dst + r * uv_stride, 1, ilim, mblim, hev_t, true);
                            vp8_lf_normal_edge(v_dst + r * uv_stride, 1, ilim, mblim, hev_t, true);
                        }
                    }
                    if (info.sub) {
                        for (int e = 4; e < 16; e += 4)
                            for (int r = 0; r < 16; ++r) vp8_lf_normal_edge(y_dst + r * y_stride + e, 1, ilim, blim, hev_t, false);
                        for (int r = 0; r < 8; ++r) {
                            vp8_lf_normal_edge(u_dst + r * uv_stride + 4, 1, ilim, blim, hev_t, false);
                            vp8_lf_normal_edge(v_dst + r * uv_stride + 4, 1, ilim, blim, hev_t, false);
                        }
                    }
                    if (mb_y > 0) {
                        for (int c = 0; c < 16; ++c) vp8_lf_normal_edge(y_dst + c, y_stride, ilim, mblim, hev_t, true);
                        for (int c = 0; c < 8; ++c) {
                            vp8_lf_normal_edge(u_dst + c, uv_stride, ilim, mblim, hev_t, true);
                            vp8_lf_normal_edge(v_dst + c, uv_stride, ilim, mblim, hev_t, true);
                        }
                    }
                    if (info.sub) {
                        for (int e = 4; e < 16; e += 4)
                            for (int c = 0; c < 16; ++c) vp8_lf_normal_edge(y_dst + e * y_stride + c, y_stride, ilim, blim, hev_t, false);
                        for (int c = 0; c < 8; ++c) {
                            vp8_lf_normal_edge(u_dst + 4 * uv_stride + c, uv_stride, ilim, blim, hev_t, false);
                            vp8_lf_normal_edge(v_dst + 4 * uv_stride + c, uv_stride, ilim, blim, hev_t, false);
                        }
                    }
                }
            }
        }
    }

    // BT.601 YUV420 -> RGBA8 conversion
    out.width = width;
    out.height = height;
    out.rgba.resize(static_cast<size_t>(width) * height * 4u);
    for (int y = 0; y < height; ++y) {
        const uint8_t* yr = y_buf.data() + static_cast<size_t>(y + 1) * y_stride + 1;
        const uint8_t* ur = u_buf.data() + static_cast<size_t>((y >> 1) + 1) * uv_stride + 1;
        const uint8_t* vr = v_buf.data() + static_cast<size_t>((y >> 1) + 1) * uv_stride + 1;
        uint8_t* dst = out.rgba.data() + static_cast<size_t>(y) * width * 4u;
        for (int x = 0; x < width; ++x) {
            int c = static_cast<int>(yr[x]) - 16;
            int d = static_cast<int>(ur[x >> 1]) - 128;
            int e = static_cast<int>(vr[x >> 1]) - 128;
            int y298 = 298 * c;
            dst[x * 4 + 0] = clamp_byte((y298 + 409 * e + 128) >> 8);
            dst[x * 4 + 1] = clamp_byte((y298 - 100 * d - 208 * e + 128) >> 8);
            dst[x * 4 + 2] = clamp_byte((y298 + 516 * d + 128) >> 8);
            dst[x * 4 + 3] = 255;
        }
    }
    return true;
}

inline bool decode_webp_chunks(const uint8_t* data, size_t len, ImageRgba& out, int depth = 0) {
    if (depth > 4) return false;
    const uint8_t* alph_ptr = nullptr;
    size_t alph_len = 0;
    const uint8_t* anmf_ptr = nullptr;
    size_t anmf_len = 0;

    size_t pos = 0;
    while (pos + 8 <= len) {
        const uint8_t* fourcc = data + pos;
        uint32_t csz = abi::rd_le32(data + pos + 4);
        pos += 8;
        if (csz > len - pos) break;

        if (std::memcmp(fourcc, "VP8X", 4) == 0 ||
            std::memcmp(fourcc, "ICCP", 4) == 0 ||
            std::memcmp(fourcc, "EXIF", 4) == 0 ||
            std::memcmp(fourcc, "XMP ", 4) == 0 ||
            std::memcmp(fourcc, "ANIM", 4) == 0) {
            // Extended container metadata chunks; continue to payload
        } else if (std::memcmp(fourcc, "ALPH", 4) == 0) {
            alph_ptr = data + pos;
            alph_len = csz;
        } else if (std::memcmp(fourcc, "VP8L", 4) == 0) {
            if (!decode_vp8l_chunk(data + pos, csz, out)) return false;
            if (alph_ptr && alph_len > 0) (void)decode_and_merge_alph(alph_ptr, alph_len, out);
            return true;
        } else if (std::memcmp(fourcc, "VP8 ", 4) == 0) {
            if (!decode_vp8_chunk(data + pos, csz, out)) return false;
            if (alph_ptr && alph_len > 0) (void)decode_and_merge_alph(alph_ptr, alph_len, out);
            return true;
        } else if (std::memcmp(fourcc, "ANMF", 4) == 0 && !anmf_ptr && csz > 16) {
            anmf_ptr = data + pos + 16;
            anmf_len = csz - 16;
        }

        size_t step = static_cast<size_t>(csz) + (csz & 1u);
        if (step > len - pos) break;
        pos += step;
    }

    if (anmf_ptr && anmf_len >= 8)
        return decode_webp_chunks(anmf_ptr, anmf_len, out, depth + 1);
    return false;
}

} // namespace webp_detail

inline bool decode_webp(const uint8_t* data, size_t len, ImageRgba& out) {
    if (!data || len < 16) return false;
    if (std::memcmp(data, "RIFF", 4) != 0 || std::memcmp(data + 8, "WEBP", 4) != 0) return false;
    return webp_detail::decode_webp_chunks(data + 12, len - 12, out);
}

} // namespace usr
