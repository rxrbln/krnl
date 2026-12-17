// ETC2 and EAC blocks (OpenGL ES 3.0 appendix C.1): decoder, and an encoder for generated mipmaps
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stdint.h>

namespace gpu::etc2 {

constexpr uint8_t kModifiers[8][2] = {{2, 8}, {5, 17}, {9, 29}, {13, 42}, {18, 60}, {24, 80}, {33, 106}, {47, 183}};
constexpr uint8_t kDistances[8] = {3, 6, 11, 16, 23, 32, 41, 64};
constexpr int8_t kEacModifiers[16][8] = {
    {-3, -6, -9, -15, 2, 5, 8, 14}, {-3, -7, -10, -13, 2, 6, 9, 12}, {-2, -5, -8, -13, 1, 4, 7, 12}, {-2, -4, -6, -13, 1, 3, 5, 12},
    {-3, -6, -8, -12, 2, 5, 7, 11}, {-3, -7, -9, -11, 2, 6, 8, 10},  {-4, -7, -8, -11, 3, 6, 7, 10}, {-3, -5, -8, -11, 2, 4, 7, 10},
    {-2, -6, -8, -10, 1, 5, 7, 9},  {-2, -5, -8, -10, 1, 4, 7, 9},   {-2, -4, -8, -10, 1, 3, 7, 9},  {-2, -5, -7, -10, 1, 4, 6, 9},
    {-3, -4, -7, -10, 2, 3, 6, 9},  {-1, -2, -3, -10, 0, 1, 2, 9},   {-4, -6, -8, -9, 3, 5, 7, 8},   {-3, -5, -7, -9, 2, 4, 6, 8}};

constexpr int32_t clamp(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : v > hi ? hi : v; }
constexpr uint8_t u8(int32_t v) { return static_cast<uint8_t>(clamp(v, 0, 255)); }
constexpr uint32_t be32(const uint8_t* b) { return uint32_t{b[0]} << 24 | uint32_t{b[1]} << 16 | uint32_t{b[2]} << 8 | b[3]; }
constexpr int32_t ext4(uint32_t v) { return static_cast<int32_t>((v & 15u) * 17u); }
constexpr int32_t ext5(uint32_t v) { return static_cast<int32_t>((v & 31u) << 3 | (v & 31u) >> 2); }
constexpr int32_t ext6(uint32_t v) { return static_cast<int32_t>((v & 63u) << 2 | (v & 63u) >> 4); }
constexpr int32_t ext7(uint32_t v) { return static_cast<int32_t>((v & 127u) << 1 | (v & 127u) >> 6); }

// Pixel index of texel (x, y): the blocks store columns
constexpr uint32_t pixel_index(uint32_t lo, uint32_t x, uint32_t y) {
    const uint32_t n = x * 4u + y;
    return (lo >> (16u + n) & 1u) << 1 | (lo >> n & 1u);
}

// RGB of texels [from, to) of the 16 in rows; punch: bit 33 says that none is transparent, and only then alpha is written
inline void decode_rgb(const uint8_t* b, bool punch, uint8_t* rgba, uint32_t from = 0, uint32_t to = 16) {
    const uint32_t hi = be32(b), lo = be32(b + 4);
    const bool bit33 = hi >> 1 & 1u, opaque = !punch || bit33, flip = hi & 1u;
    int32_t c[4][3]; // base colours, or the paint colours of the T and H modes
    const bool diff = punch || bit33;
    bool paint = false;
    if (!diff) {
        for (uint32_t k = 0; k < 3; ++k) c[0][k] = ext4(hi >> (28 - 8 * k)), c[1][k] = ext4(hi >> (24 - 8 * k));
    } else {
        int32_t sum[3];
        for (uint32_t k = 0; k < 3; ++k) {
            const uint32_t v = hi >> (24 - 8 * k) & 0xffu;
            sum[k] = static_cast<int32_t>(v >> 3) + static_cast<int32_t>((v & 7u) ^ 4u) - 4;
            c[0][k] = ext5(v >> 3), c[1][k] = ext5(static_cast<uint32_t>(sum[k]));
        }
        auto out = [&](uint32_t k) { return sum[k] < 0 || sum[k] > 31; };
        if (!out(0) && !out(1) && out(2)) { // planar, always opaque
            const int32_t o[3] = {ext6(hi >> 25), ext7((hi >> 24 & 1u) << 6 | (hi >> 17 & 63u)),
                                  ext6((hi >> 16 & 1u) << 5 | (hi >> 11 & 3u) << 3 | (hi >> 7 & 7u))};
            const int32_t h[3] = {ext6((hi >> 2 & 31u) << 1 | (hi & 1u)), ext7(lo >> 25), ext6(lo >> 19)};
            const int32_t v[3] = {ext6(lo >> 13), ext7(lo >> 6), ext6(lo)};
            for (uint32_t i = from; i < to; ++i, rgba += 4) {
                const int32_t x = i & 3, y = static_cast<int32_t>(i >> 2);
                for (uint32_t k = 0; k < 3; ++k) rgba[k] = u8((x * (h[k] - o[k]) + y * (v[k] - o[k]) + 4 * o[k] + 2) >> 2);
                if (punch) rgba[3] = 255;
            }
            return;
        }
        paint = out(0) || out(1);
        if (paint) {
            uint32_t p[2], d;
            p[1] = hi >> 4 & 0xfffu;
            if (out(0)) {
                p[0] = (hi >> 27 & 3u) << 10 | (hi >> 24 & 3u) << 8 | (hi >> 16 & 0xffu);
                d = (hi >> 2 & 3u) << 1 | (hi & 1u);
            } else {
                p[0] = (hi >> 27 & 15u) << 8 | (hi >> 24 & 7u) << 5 | (hi >> 20 & 1u) << 4 | (hi >> 19 & 1u) << 3 | (hi >> 15 & 7u);
                p[1] = hi >> 3 & 0xfffu;
                d = (hi >> 2 & 1u) << 2 | (hi & 1u) << 1 | (p[0] >= p[1] ? 1u : 0u);
            }
            for (uint32_t k = 0; k < 3; ++k) {
                const int32_t v0 = ext4(p[0] >> (8 - 4 * k)), v1 = ext4(p[1] >> (8 - 4 * k)), dist = kDistances[d];
                if (out(0)) c[0][k] = v0, c[1][k] = u8(v1 + dist), c[2][k] = v1, c[3][k] = u8(v1 - dist);
                else c[0][k] = u8(v0 + dist), c[1][k] = u8(v0 - dist), c[2][k] = u8(v1 + dist), c[3][k] = u8(v1 - dist);
            }
        }
    }
    for (uint32_t i = from; i < to; ++i, rgba += 4) {
        const uint32_t x = i & 3u, y = i >> 2, n = pixel_index(lo, x, y);
        const bool clear = !opaque && n == 2u;
        if (punch) rgba[3] = clear ? 0 : 255;
        const uint32_t sub = (flip ? y : x) >> 1;
        const uint32_t tab = hi >> (sub ? 2 : 5) & 7u;
        int32_t m = paint ? 0 : !opaque && !(n & 1u) ? 0 : kModifiers[tab][n & 1u];
        if (n & 2u) m = -m;
        for (uint32_t k = 0; k < 3; ++k) rgba[k] = clear ? 0 : paint ? static_cast<uint8_t>(c[n][k]) : u8(c[sub][k] + m);
    }
}

constexpr uint32_t eac_index(const uint8_t* b, uint32_t x, uint32_t y) {
    const uint32_t bit = 45u - 3u * (x * 4u + y); // of the 48 bits behind the first two bytes
    const uint32_t at = bit >> 3, w = uint32_t{b[7 - at]} | (at < 5u ? uint32_t{b[6 - at]} << 8 : 0u);
    return w >> (bit & 7u) & 7u;
}
// A value of the table as the format defines it: 8 bits of alpha, or 11 bits from 0 to 2047 or -1023 to 1023
enum class Eac : uint32_t { kAlpha, kR11, kR11Signed };
constexpr int32_t eac_value(Eac f, uint32_t base, uint32_t mult, int32_t mod) {
    const int32_t m = static_cast<int32_t>(mult), b = static_cast<int32_t>(base);
    if (f == Eac::kAlpha) return clamp(b + mod * m, 0, 255);
    const int32_t d = m ? mod * m * 8 : mod;
    if (f == Eac::kR11) return clamp(b * 8 + 4 + d, 0, 2047);
    const int32_t s = b < 128 ? b : b == 128 ? -127 : b - 256;
    return clamp(s * 8 + d, -1023, 1023);
}
constexpr int32_t eac_texel(Eac f, const uint8_t* b, uint32_t i) { return eac_value(f, b[0], b[1] >> 4, kEacModifiers[b[1] & 15u][eac_index(b, i & 3u, i >> 2)]); }
constexpr void decode_eac(Eac f, const uint8_t* b, int32_t out[16]) {
    for (uint32_t i = 0; i < 16; ++i) out[i] = eac_texel(f, b, i);
}

// ---- encoder ----

inline void encode_eac(Eac f, const int32_t in[16], uint8_t* b) {
    const int32_t unit = f == Eac::kAlpha ? 1 : 8, off = f == Eac::kR11 ? 4 : 0;
    int32_t lo = in[0], hi = in[0];
    for (uint32_t i = 1; i < 16; ++i) lo = in[i] < lo ? in[i] : lo, hi = in[i] > hi ? in[i] : hi;
    uint64_t best = ~uint64_t{0}, bits = 0;
    uint8_t head[2] = {};
    for (uint32_t t = 0; t < 16; ++t) {
        const int32_t range = (kEacModifiers[t][7] - kEacModifiers[t][3]) * unit;
        const int32_t m0 = clamp((hi - lo + range - 1) / range, 1, 15);
        for (int32_t m = m0 > 1 ? m0 - 1 : 1; m <= m0; ++m) {
            const int32_t mid = (lo + hi) / 2 - (kEacModifiers[t][7] + kEacModifiers[t][3]) * unit * m / 2 - off;
            const int32_t q = (mid + (mid < 0 ? -unit : unit) / 2) / unit;
            const uint32_t base = static_cast<uint32_t>(f == Eac::kR11Signed ? clamp(q, -127, 127) : clamp(q, 0, 255)) & 0xffu;
            uint64_t err = 0, idx = 0;
            for (uint32_t i = 0; i < 16 && err < best; ++i) {
                uint64_t e = ~uint64_t{0};
                uint32_t n = 0;
                for (uint32_t k = 0; k < 8; ++k) {
                    const int64_t d = eac_value(f, base, static_cast<uint32_t>(m), kEacModifiers[t][k]) - in[i];
                    if (static_cast<uint64_t>(d * d) < e) e = static_cast<uint64_t>(d * d), n = k;
                }
                err += e, idx |= uint64_t{n} << (45u - 3u * ((i & 3u) * 4u + (i >> 2)));
            }
            if (err < best) best = err, bits = idx, head[0] = static_cast<uint8_t>(base), head[1] = static_cast<uint8_t>(m << 4 | static_cast<int32_t>(t));
        }
    }
    b[0] = head[0], b[1] = head[1];
    for (uint32_t i = 0; i < 6; ++i) b[2 + i] = static_cast<uint8_t>(bits >> (40u - 8u * i));
}

// Table and pixel indices of one half for a base colour; the error
inline uint32_t fit(const uint8_t* rgba, bool flip, uint32_t sub, const int32_t base[3], bool opaque, uint32_t& table, uint32_t& bits) {
    uint32_t best = ~0u;
    for (uint32_t t = 0; t < 8; ++t) {
        uint32_t err = 0, idx = 0;
        for (uint32_t i = 0; i < 16; ++i) {
            const uint32_t x = i & 3u, y = i >> 2, at = x * 4u + y;
            if ((flip ? y : x) >> 1 != sub) continue;
            uint32_t e = ~0u, n = 2;
            for (uint32_t k = 0; k < 4 && (opaque || rgba[4 * i + 3] >= 128); ++k) {
                if (!opaque && k == 2) continue;
                const int32_t v = !opaque && !k ? 0 : kModifiers[t][k & 1u], m = k & 2u ? -v : v;
                uint32_t d = 0;
                for (uint32_t c = 0; c < 3; ++c) {
                    const int32_t w = u8(base[c] + m) - rgba[4 * i + c];
                    d += static_cast<uint32_t>(w * w);
                }
                if (d < e) e = d, n = k;
            }
            err += e == ~0u ? 0u : e, idx |= (n >> 1) << (16u + at) | (n & 1u) << at;
        }
        if (err < best) best = err, table = t, bits = idx;
    }
    return best;
}

// Individual and differential blocks of both orientations, whichever comes closest
inline void encode_rgb(const uint8_t* rgba, bool punch, uint8_t* b) {
    bool opaque = true;
    for (uint32_t i = 0; punch && i < 16; ++i) opaque = opaque && rgba[4 * i + 3] >= 128;
    uint32_t best = ~0u, word[2] = {};
    for (uint32_t flip = 0; flip < 2; ++flip) {
        int32_t avg[2][3] = {};
        for (uint32_t s = 0; s < 2; ++s) {
            int32_t n = 0;
            for (uint32_t i = 0; i < 16; ++i) {
                if ((flip ? i >> 2 : i & 3u) >> 1 != s || (!opaque && rgba[4 * i + 3] < 128)) continue;
                for (uint32_t c = 0; c < 3; ++c) avg[s][c] += rgba[4 * i + c];
                ++n;
            }
            for (int32_t& v : avg[s]) v = n ? (v + n / 2) / n : 0;
        }
        for (uint32_t diff = punch ? 1 : 0; diff < 2; ++diff) {
            const int32_t top = diff ? 31 : 15;
            int32_t base[2][3];
            uint32_t hi = flip | ((punch ? opaque : diff != 0) ? 2u : 0u);
            bool fits = true;
            for (uint32_t c = 0; c < 3; ++c) {
                int32_t q0 = (avg[0][c] * top + 127) / 255, q1 = (avg[1][c] * top + 127) / 255;
                if (diff) {
                    fits = fits && q1 - q0 >= -4 && q1 - q0 <= 3;
                    if (punch) q1 = q0 + clamp(q1 - q0, -4, 3); // the only mode with two bases there
                    hi |= (static_cast<uint32_t>(q0) << 3 | (static_cast<uint32_t>(q1 - q0) & 7u)) << (24 - 8 * c);
                    base[0][c] = ext5(static_cast<uint32_t>(q0)), base[1][c] = ext5(static_cast<uint32_t>(q1));
                } else {
                    hi |= static_cast<uint32_t>(q0 << 4 | q1) << (24 - 8 * c);
                    base[0][c] = ext4(static_cast<uint32_t>(q0)), base[1][c] = ext4(static_cast<uint32_t>(q1));
                }
            }
            if (!fits && !punch) continue;
            uint32_t tab[2] = {}, bits[2] = {};
            const uint32_t e0 = fit(rgba, flip, 0, base[0], opaque, tab[0], bits[0]), err = e0 + fit(rgba, flip, 1, base[1], opaque, tab[1], bits[1]);
            if (err < best) best = err, word[0] = hi | tab[0] << 5 | tab[1] << 2, word[1] = bits[0] | bits[1];
        }
    }
    for (uint32_t i = 0; i < 8; ++i) b[i] = static_cast<uint8_t>(word[i >> 2] >> (24 - 8 * (i & 3u)));
}

} // namespace gpu::etc2
