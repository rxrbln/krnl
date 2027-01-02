// Dependency-free, big-endian-safe Baseline & Progressive JPEG decoder (ITU-T T.81)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "common/image_png.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace usr {

namespace jpeg_detail {

inline constexpr uint8_t kZigZag[64] = {
     0,  1,  8, 16,  9,  2,  3, 10,
    17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34,
    27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36,
    29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46,
    53, 60, 61, 54, 47, 55, 62, 63,
};

struct HuffTable {
    bool valid = false;
    uint32_t maxcode[17]{};
    int32_t  valptr[17]{};
    uint8_t  counts[17]{};
    uint8_t  symbols[256]{};
    // 8-bit fast lookup table: (sym | (len << 8)), 0 = slow path
    uint16_t fast[256]{};

    bool build(const uint8_t bits[16], const uint8_t* syms, size_t nsyms) {
        std::memset(fast, 0, sizeof(fast));
        size_t total = 0;
        for (int i = 1; i <= 16; ++i) {
            counts[i] = bits[i - 1];
            total += counts[i];
        }
        if (total > 256 || total > nsyms) return false;
        std::memcpy(symbols, syms, total);

        uint32_t code = 0;
        size_t k = 0;
        for (int len = 1; len <= 16; ++len) {
            valptr[len] = static_cast<int32_t>(k) - static_cast<int32_t>(code);
            const uint32_t limit = 1u << len;
            for (int j = 0; j < counts[len]; ++j) {
                if (code >= limit) return false;
                if (len <= 8) {
                    uint32_t pad = 1u << (8 - len);
                    uint32_t base = code << (8 - len);
                    uint16_t entry = static_cast<uint16_t>(symbols[k] | (len << 8));
                    for (uint32_t p = 0; p < pad; ++p) fast[base + p] = entry;
                }
                ++code;
                ++k;
            }
            maxcode[len] = code;
            code <<= 1;
        }
        valid = true;
        return true;
    }
};

struct BitReader {
    const uint8_t* src = nullptr;
    size_t len = 0;
    size_t pos = 0;
    uint32_t buf = 0;
    int cnt = 0;
    uint8_t marker = 0;

    void reset_bits() {
        buf = 0;
        cnt = 0;
        marker = 0;
    }

    void fill() {
        while (cnt <= 24) {
            if (pos >= len) {
                buf <<= 8;
                cnt += 8;
                continue;
            }
            uint8_t b = src[pos++];
            if (b == 0xFF) {
                while (pos < len && src[pos] == 0xFF) ++pos;
                if (pos >= len) {
                    buf <<= 8;
                    cnt += 8;
                    continue;
                }
                uint8_t next = src[pos++];
                if (next != 0x00) {
                    marker = next;
                    pos -= 2; // leave marker unread for caller
                    buf <<= 8;
                    cnt += 8;
                    continue;
                }
            }
            buf = (buf << 8) | b;
            cnt += 8;
        }
    }

    int get_bits(int n) {
        if (n == 0) return 0;
        if (cnt < n) fill();
        cnt -= n;
        return static_cast<int>((buf >> cnt) & ((1u << n) - 1u));
    }

    int decode_huff(const HuffTable& ht) {
        if (cnt < 16) fill();
        uint32_t top8 = (buf >> (cnt - 8)) & 0xFFu;
        uint16_t f = ht.fast[top8];
        if (f) {
            cnt -= (f >> 8);
            return f & 0xFF;
        }
        uint32_t code = 0;
        for (int len = 1; len <= 16; ++len) {
            if (cnt < 1) fill();
            --cnt;
            code = (code << 1) | ((buf >> cnt) & 1u);
            if (code < ht.maxcode[len]) {
                int idx = static_cast<int>(code) + ht.valptr[len];
                if (idx >= 0 && idx < 256) return ht.symbols[idx];
                return -1;
            }
        }
        return -1;
    }

    int receive_extend(int n) {
        if (n == 0) return 0;
        int v = get_bits(n);
        if (v < (1 << (n - 1))) v -= (1 << n) - 1;
        return v;
    }
};

inline uint8_t clamp_u8(int v) {
    return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
}

// Accurate separable 8x8 integer IDCT (Loeffler-like butterfly / cosine matrix in 12-bit fixed point)
inline void idct_8x8(const int16_t coeff[64], const uint16_t quant[64], uint8_t out[64]) {
    // Precomputed C[u][x] = round(alpha(u) * cos((2x+1)*u*pi/16) * 1024), alpha(0)=1/sqrt(2), alpha(u>0)=1
    static constexpr int16_t kCos[8][8] = {
        { 724,  724,  724,  724,  724,  724,  724,  724},
        {1004,  851,  569,  200, -200, -569, -851,-1004},
        { 946,  392, -392, -946, -946, -392,  392,  946},
        { 851, -200,-1004, -569,  569, 1004,  200, -851},
        { 724, -724, -724,  724,  724, -724, -724,  724},
        { 569,-1004,  200,  851, -851, -200, 1004, -569},
        { 392, -946,  946, -392, -392,  946, -946,  392},
        { 200, -569,  851,-1004, 1004, -851,  569, -200},
    };

    int32_t deq[64];
    for (int i = 0; i < 64; ++i) deq[i] = static_cast<int32_t>(coeff[i]) * static_cast<int32_t>(quant[i]);

    // 1D IDCT on rows
    int32_t tmp[64];
    for (int y = 0; y < 8; ++y) {
        const int32_t* row = deq + y * 8;
        // Fast DC-only row check
        if ((row[1] | row[2] | row[3] | row[4] | row[5] | row[6] | row[7]) == 0) {
            int32_t dc = (row[0] * 724) >> 8;
            for (int x = 0; x < 8; ++x) tmp[y * 8 + x] = dc;
            continue;
        }
        for (int x = 0; x < 8; ++x) {
            int32_t s = 0;
            for (int u = 0; u < 8; ++u) s += row[u] * kCos[u][x];
            tmp[y * 8 + x] = s >> 8;
        }
    }

    // 1D IDCT on columns + level shift (+128)
    for (int x = 0; x < 8; ++x) {
        for (int y = 0; y < 8; ++y) {
            int32_t s = 0;
            for (int v = 0; v < 8; ++v) s += tmp[v * 8 + x] * kCos[v][y];
            int val = ((s + (1 << 13)) >> 14) + 128;
            out[y * 8 + x] = clamp_u8(val);
        }
    }
}

struct Component {
    uint8_t id = 0;
    uint8_t h_samp = 1, v_samp = 1;
    uint8_t q_id = 0;
    uint8_t dc_ht = 0, ac_ht = 0;
    int     dc_pred = 0;
    int     blocks_w = 0, blocks_h = 0;
    std::vector<int16_t> coeffs; // blocks_w * blocks_h * 64
    std::vector<uint8_t> plane;  // (blocks_w * 8) * (blocks_h * 8)
};

} // namespace jpeg_detail

inline bool decode_jpeg(const uint8_t* data, size_t len, ImageRgba& out) {
    using namespace jpeg_detail;
    if (!data || len < 4 || data[0] != 0xFF || data[1] != 0xD8) return false;

    uint16_t quant[4][64]{};
    bool quant_ok[4]{};
    HuffTable dc_ht[4], ac_ht[4];

    int width = 0, height = 0, ncomp = 0;
    bool progressive = false;
    int adobe_transform = -1;
    uint16_t restart_interval = 0;
    Component comp[4];
    int max_h = 1, max_v = 1;
    int mcu_w = 0, mcu_h = 0;
    bool saw_sof = false, saw_sos = false;

    size_t pos = 2;
    while (pos + 1 < len) {
        while (pos < len && data[pos] != 0xFF) ++pos;
        while (pos < len && data[pos] == 0xFF) ++pos;
        if (pos >= len) break;
        uint8_t marker = data[pos++];

        if (marker == 0xD9) break; // EOI
        if (marker == 0x00 || (marker >= 0xD0 && marker <= 0xD7) || marker == 0x01) continue;
        if (pos + 2 > len) return false;
        uint16_t seg_len = abi::rd_be16(data + pos);
        if (seg_len < 2 || pos + seg_len > len) return false;
        const uint8_t* p = data + pos + 2;
        size_t n = seg_len - 2;
        pos += seg_len;

        if (marker == 0xDB) { // DQT
            size_t off = 0;
            while (off < n) {
                uint8_t pq_tq = p[off++];
                uint8_t prec = pq_tq >> 4;
                uint8_t tq = pq_tq & 0x0F;
                if (tq > 3 || prec > 1) return false;
                size_t need = prec ? 128 : 64;
                if (off + need > n) return false;
                for (int i = 0; i < 64; ++i) {
                    uint16_t v = prec ? abi::rd_be16(p + off + i * 2) : p[off + i];
                    quant[tq][kZigZag[i]] = v;
                }
                quant_ok[tq] = true;
                off += need;
            }
        } else if (marker == 0xC4) { // DHT
            size_t off = 0;
            while (off < n) {
                if (off + 17 > n) return false;
                uint8_t tc_th = p[off++];
                uint8_t tc = tc_th >> 4;
                uint8_t th = tc_th & 0x0F;
                if (tc > 1 || th > 3) return false;
                const uint8_t* bits = p + off;
                off += 16;
                size_t cnt = 0;
                for (int i = 0; i < 16; ++i) cnt += bits[i];
                if (off + cnt > n) return false;
                HuffTable& ht = tc ? ac_ht[th] : dc_ht[th];
                if (!ht.build(bits, p + off, cnt)) return false;
                off += cnt;
            }
        } else if (marker == 0xDD) { // DRI
            if (n != 2) return false;
            restart_interval = abi::rd_be16(p);
        } else if (marker == 0xEE) { // APP14 Adobe
            if (n >= 12 && std::memcmp(p, "Adobe", 5) == 0) adobe_transform = p[11];
        } else if (marker == 0xC0 || marker == 0xC1 || marker == 0xC2) { // SOF0 / SOF1 / SOF2
            if (n < 6 || p[0] != 8) return false;
            progressive = (marker == 0xC2);
            height = abi::rd_be16(p + 1);
            width = abi::rd_be16(p + 3);
            ncomp = p[5];
            if (width <= 0 || height <= 0 || width > 16384 || height > 16384 ||
                static_cast<uint64_t>(width) * static_cast<uint64_t>(height) > 67108864ULL) return false;
            if ((ncomp != 1 && ncomp != 3) || n < static_cast<size_t>(6 + 3 * ncomp)) return false;
            max_h = max_v = 1;
            for (int i = 0; i < ncomp; ++i) {
                comp[i].id = p[6 + i * 3];
                comp[i].h_samp = p[7 + i * 3] >> 4;
                comp[i].v_samp = p[7 + i * 3] & 0x0F;
                comp[i].q_id = p[8 + i * 3];
                if (comp[i].h_samp < 1 || comp[i].h_samp > 4 || comp[i].v_samp < 1 || comp[i].v_samp > 4 || comp[i].q_id > 3)
                    return false;
                max_h = std::max(max_h, static_cast<int>(comp[i].h_samp));
                max_v = std::max(max_v, static_cast<int>(comp[i].v_samp));
            }
            mcu_w = (width + max_h * 8 - 1) / (max_h * 8);
            mcu_h = (height + max_v * 8 - 1) / (max_v * 8);
            for (int i = 0; i < ncomp; ++i) {
                comp[i].blocks_w = mcu_w * comp[i].h_samp;
                comp[i].blocks_h = mcu_h * comp[i].v_samp;
                comp[i].coeffs.assign(static_cast<size_t>(comp[i].blocks_w) * comp[i].blocks_h * 64u, 0);
            }
            saw_sof = true;
        } else if (marker == 0xDA) { // SOS
            if (!saw_sof || n < 4) return false;
            int ns = p[0];
            if (ns < 1 || ns > ncomp || n < static_cast<size_t>(4 + 2 * ns)) return false;
            int scan_c[4]{};
            for (int i = 0; i < ns; ++i) {
                uint8_t cid = p[1 + i * 2];
                int idx = -1;
                for (int c = 0; c < ncomp; ++c)
                    if (comp[c].id == cid) { idx = c; break; }
                if (idx < 0) return false;
                scan_c[i] = idx;
                comp[idx].dc_ht = p[2 + i * 2] >> 4;
                comp[idx].ac_ht = p[2 + i * 2] & 0x0F;
                if (comp[idx].dc_ht >= 4u || comp[idx].ac_ht >= 4u) return false;
                comp[idx].dc_pred = 0;
            }
            int ss = p[1 + ns * 2];
            int se = p[2 + ns * 2];
            int ah = p[3 + ns * 2] >> 4;
            int al = p[3 + ns * 2] & 0x0F;
            if (ss > se || se > 63) return false;

            BitReader br{data, len, pos, 0, 0, 0};
            int eob_run = 0;
            int mcus_until_rst = restart_interval;

            auto handle_restart = [&]() {
                if (restart_interval == 0) return;
                if (--mcus_until_rst == 0) {
                    mcus_until_rst = restart_interval;
                    for (int c = 0; c < ncomp; ++c) comp[c].dc_pred = 0;
                    eob_run = 0;
                    // Advance past RSTm marker
                    while (br.pos + 1 < br.len && !(br.src[br.pos] == 0xFF && br.src[br.pos + 1] >= 0xD0 && br.src[br.pos + 1] <= 0xD7))
                        ++br.pos;
                    if (br.pos + 2 <= br.len && br.src[br.pos] == 0xFF) br.pos += 2;
                    br.reset_bits();
                }
            };

            auto decode_block = [&](Component& cp, int16_t* blk) -> bool {
                if (!progressive) {
                    if (!dc_ht[cp.dc_ht].valid || !ac_ht[cp.ac_ht].valid) return false;
                    int s = br.decode_huff(dc_ht[cp.dc_ht]);
                    if (s < 0 || s > 11) return false;
                    cp.dc_pred += br.receive_extend(s);
                    blk[0] = static_cast<int16_t>(cp.dc_pred);
                    for (int k = 1; k < 64;) {
                        int rs = br.decode_huff(ac_ht[cp.ac_ht]);
                        if (rs < 0) return false;
                        int r = rs >> 4, sz = rs & 0x0F;
                        if (sz == 0) {
                            if (r == 15) { k += 16; continue; }
                            break;
                        }
                        k += r;
                        if (k >= 64) break;
                        blk[kZigZag[k]] = static_cast<int16_t>(br.receive_extend(sz));
                        ++k;
                    }
                    return true;
                }

                // Progressive scan
                if (ss == 0 && se == 0) {
                    if (ah == 0) {
                        if (!dc_ht[cp.dc_ht].valid) return false;
                        int s = br.decode_huff(dc_ht[cp.dc_ht]);
                        if (s < 0 || s > 11) return false;
                        cp.dc_pred += br.receive_extend(s);
                        blk[0] = static_cast<int16_t>(static_cast<uint32_t>(cp.dc_pred) << al);
                    } else {
                        blk[0] = static_cast<int16_t>(blk[0] | (br.get_bits(1) << al));
                    }
                    return true;
                }

                if (!ac_ht[cp.ac_ht].valid) return false;
                if (ah == 0) {
                    if (eob_run > 0) { --eob_run; return true; }
                    for (int k = ss; k <= se;) {
                        int rs = br.decode_huff(ac_ht[cp.ac_ht]);
                        if (rs < 0) return false;
                        int r = rs >> 4, sz = rs & 0x0F;
                        if (sz == 0) {
                            if (r == 15) { k += 16; continue; }
                            eob_run = (1 << r) + br.get_bits(r) - 1;
                            break;
                        }
                        k += r;
                        if (k > se) break;
                        blk[kZigZag[k]] = static_cast<int16_t>(static_cast<uint32_t>(br.receive_extend(sz)) << al);
                        ++k;
                    }
                } else {
                    int bit = 1 << al;
                    int k = ss;
                    if (eob_run == 0) {
                        for (; k <= se;) {
                            int rs = br.decode_huff(ac_ht[cp.ac_ht]);
                            if (rs < 0) return false;
                            int r = rs >> 4, sz = rs & 0x0F;
                            int val = 0;
                            if (sz == 1) {
                                val = br.get_bits(1) ? bit : -bit;
                            } else if (sz == 0) {
                                if (r < 15) {
                                    eob_run = (1 << r) + br.get_bits(r);
                                    break;
                                }
                            } else {
                                return false;
                            }
                            while (k <= se) {
                                int16_t& c = blk[kZigZag[k]];
                                if (c != 0) {
                                    if (br.get_bits(1)) c = static_cast<int16_t>(c + (c > 0 ? bit : -bit));
                                } else {
                                    if (r == 0) { c = static_cast<int16_t>(val); ++k; break; }
                                    --r;
                                }
                                ++k;
                            }
                        }
                    }
                    if (eob_run > 0) {
                        for (; k <= se; ++k) {
                            int16_t& c = blk[kZigZag[k]];
                            if (c != 0 && br.get_bits(1))
                                c = static_cast<int16_t>(c + (c > 0 ? bit : -bit));
                        }
                        --eob_run;
                    }
                }
                return true;
            };

            if (ns == 1 && (progressive || ncomp > 1)) {
                Component& cp = comp[scan_c[0]];
                int bw = (width * cp.h_samp + max_h * 8 - 1) / (max_h * 8);
                int bh = (height * cp.v_samp + max_v * 8 - 1) / (max_v * 8);
                for (int by = 0; by < bh; ++by) {
                    for (int bx = 0; bx < bw; ++bx) {
                        int16_t* blk = cp.coeffs.data() + (static_cast<size_t>(by) * cp.blocks_w + bx) * 64u;
                        if (!decode_block(cp, blk)) return false;
                        handle_restart();
                    }
                }
            } else {
                for (int my = 0; my < mcu_h; ++my) {
                    for (int mx = 0; mx < mcu_w; ++mx) {
                        for (int i = 0; i < ns; ++i) {
                            Component& cp = comp[scan_c[i]];
                            for (int v = 0; v < cp.v_samp; ++v) {
                                for (int h = 0; h < cp.h_samp; ++h) {
                                    int bx = mx * cp.h_samp + h;
                                    int by = my * cp.v_samp + v;
                                    int16_t* blk = cp.coeffs.data() + (static_cast<size_t>(by) * cp.blocks_w + bx) * 64u;
                                    if (!decode_block(cp, blk)) return false;
                                }
                            }
                        }
                        handle_restart();
                    }
                }
            }

            pos = br.pos;
            saw_sos = true;
            if (!progressive && ns == ncomp) break;
        }
    }

    if (!saw_sof || !saw_sos) return false;

    // Run IDCT for every block in every component
    for (int c = 0; c < ncomp; ++c) {
        Component& cp = comp[c];
        if (!quant_ok[cp.q_id]) return false;
        int pw = cp.blocks_w * 8, ph = cp.blocks_h * 8;
        cp.plane.assign(static_cast<size_t>(pw) * ph, 0);
        uint8_t blk_px[64];
        for (int by = 0; by < cp.blocks_h; ++by) {
            for (int bx = 0; bx < cp.blocks_w; ++bx) {
                const int16_t* cf = cp.coeffs.data() + (static_cast<size_t>(by) * cp.blocks_w + bx) * 64u;
                idct_8x8(cf, quant[cp.q_id], blk_px);
                for (int y = 0; y < 8; ++y)
                    std::memcpy(cp.plane.data() + static_cast<size_t>(by * 8 + y) * pw + bx * 8, blk_px + y * 8, 8);
            }
        }
    }

    out.width = width;
    out.height = height;
    out.rgba.resize(static_cast<size_t>(width) * height * 4u);

    const bool is_rgb = (ncomp == 3 && adobe_transform == 0);
    for (int y = 0; y < height; ++y) {
        uint8_t* dst = out.rgba.data() + static_cast<size_t>(y) * width * 4u;
        for (int x = 0; x < width; ++x) {
            if (ncomp == 1) {
                uint8_t g = comp[0].plane[static_cast<size_t>(y) * (comp[0].blocks_w * 8) + x];
                dst[0] = dst[1] = dst[2] = g;
                dst[3] = 255;
            } else {
                auto sample = [&](int c) -> int {
                    int sx = (x * comp[c].h_samp) / max_h;
                    int sy = (y * comp[c].v_samp) / max_v;
                    return comp[c].plane[static_cast<size_t>(sy) * (comp[c].blocks_w * 8) + sx];
                };
                int c0 = sample(0), c1 = sample(1), c2 = sample(2);
                if (is_rgb) {
                    dst[0] = static_cast<uint8_t>(c0);
                    dst[1] = static_cast<uint8_t>(c1);
                    dst[2] = static_cast<uint8_t>(c2);
                } else {
                    int cb = c1 - 128, cr = c2 - 128;
                    int r = c0 + ((91881 * cr + 32768) >> 16);
                    int g = c0 - ((22554 * cb + 46802 * cr + 32768) >> 16);
                    int b = c0 + ((116130 * cb + 32768) >> 16);
                    dst[0] = clamp_u8(r);
                    dst[1] = clamp_u8(g);
                    dst[2] = clamp_u8(b);
                }
                dst[3] = 255;
            }
            dst += 4;
        }
    }
    return true;
}

} // namespace usr
