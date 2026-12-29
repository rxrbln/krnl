// Dependency-free, big-endian-safe WebP decoder (RIFF/VP8X + full VP8L lossless)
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

namespace webp_detail {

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
        if (l == 0) { br.err = true; return 0; }
        br.drop(l);
        return table_sym[bits];
    }
};

inline bool read_huff_tree(BitReader& br, int alphabet_size, HuffTree& out) {
    if (br.read(1)) {
        // Simple code length code
        int num_syms = static_cast<int>(br.read(1)) + 1;
        int is_first_8bits = static_cast<int>(br.read(1));
        int sym0 = static_cast<int>(br.read(is_first_8bits ? 8 : 1));
        if (sym0 >= alphabet_size) return false;
        if (num_syms == 1) {
            out.single = true;
            out.single_sym = static_cast<uint16_t>(sym0);
            return !br.err;
        }
        int sym1 = static_cast<int>(br.read(8));
        if (sym1 >= alphabet_size) return false;
        std::vector<int> lens(static_cast<size_t>(alphabet_size), 0);
        lens[static_cast<size_t>(sym0)] = 1;
        lens[static_cast<size_t>(sym1)] = 1;
        return out.build(lens);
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

inline uint8_t clamp_byte(int v) {
    return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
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
    return (pa <= pb) ? l : t;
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
    int cur_w = width;

    while (is_top_level && br.read(1)) {
        Transform tr;
        tr.type = static_cast<int>(br.read(2));
        if (tr.type == 0 || tr.type == 1) {
            tr.bits = static_cast<int>(br.read(3)) + 2;
            tr.w = (cur_w + (1 << tr.bits) - 1) >> tr.bits;
            tr.h = (height + (1 << tr.bits) - 1) >> tr.bits;
            if (!decode_vp8l_image(br, tr.w, tr.h, false, tr.data)) return false;
        } else if (tr.type == 3) {
            int tbl_size = static_cast<int>(br.read(8)) + 1;
            tr.w = tbl_size; tr.h = 1;
            if (!decode_vp8l_image(br, tbl_size, 1, false, tr.data)) return false;
            for (int i = 1; i < tbl_size; ++i) tr.data[static_cast<size_t>(i)] = add_pixels(tr.data[static_cast<size_t>(i)], tr.data[static_cast<size_t>(i - 1)]);
            tr.bits = (tbl_size <= 2) ? 3 : (tbl_size <= 4 ? 2 : (tbl_size <= 16 ? 1 : 0));
            cur_w = (cur_w + (1 << tr.bits) - 1) >> tr.bits;
        }
        transforms.push_back(std::move(tr));
        if (transforms.size() > 4) return false;
    }

    if (!decode_vp8l_stream(br, cur_w, height, is_top_level, argb)) return false;

    // Apply inverse transforms in reverse order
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
            int ppb = 1 << tr.bits; // pixels per bundled pixel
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
    if (w <= 0 || h <= 0 || w > 16384 || h > 16384) return false;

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

} // namespace webp_detail

inline bool decode_webp(const uint8_t* data, size_t len, ImageRgba& out) {
    if (!data || len < 16) return false;
    if (std::memcmp(data, "RIFF", 4) != 0 || std::memcmp(data + 8, "WEBP", 4) != 0) return false;

    size_t pos = 12;
    while (pos + 8 <= len) {
        const uint8_t* fourcc = data + pos;
        uint32_t csz = abi::rd_le32(data + pos + 4);
        pos += 8;
        if (csz > len - pos) break;
        if (std::memcmp(fourcc, "VP8L", 4) == 0) {
            return webp_detail::decode_vp8l_chunk(data + pos, csz, out);
        }
        pos += csz + (csz & 1u); // RIFF chunks are 2-byte aligned
    }
    return false;
}

} // namespace usr
