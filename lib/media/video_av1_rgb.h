// Conversion of decoded AV1 pictures to RGBA with 8 bits (matrix coefficients of ITU-T H.273)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/video_av1_dsp.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpsabi" // the vector functions are all inline
#endif

namespace media::av1_detail {

// All samples are brought to 12 bits, where the products with these factors have 17 fractional bits
struct RgbMatrix {
    static constexpr int kShift = 17;
    int offset[3] = {};       // of Y, U and V
    int16_t factor[3][3] = {}; // of them for R, G and B

    RgbMatrix(int primaries, int matrix, bool full_range, int bit_depth, bool mono) {
        const double full = ((1 << bit_depth) - 1) << (12 - bit_depth), one = 255.0 * (1 << kShift);
        const double luma = one / (full_range ? full : 219 * 16), chroma = one / (full_range ? full : 224 * 16);
        const auto fix = [](double v) { return static_cast<int16_t>(v < 0 ? v - 0.5 : v + 0.5); };
        const auto set = [&](int c, double y, double u, double v) {
            factor[c][0] = fix(y);
            factor[c][1] = fix(mono ? 0 : u);
            factor[c][2] = fix(mono ? 0 : v);
        };
        offset[0] = full_range ? 0 : 256;
        offset[1] = offset[2] = 2048;
        if (matrix == 0 && !mono) { // the planes are G, B and R
            offset[1] = offset[2] = offset[0];
            set(0, 0, 0, luma);
            set(1, luma, 0, 0);
            set(2, 0, luma, 0);
            return;
        }
        if (matrix == 8) { // YCgCo, made of RGB that has its range already
            set(0, luma, -luma, luma);
            set(1, luma, luma, 0);
            set(2, luma, -luma, -luma);
            return;
        }
        double kr = 0.299, kb = 0.114;
        if (matrix == 12) { // derived from the primaries
            static constexpr struct { int primaries; double kr, kb; } kPrimaries[] = {
                {1, 0.2126, 0.0722}, {4, 0.2989, 0.1144}, {5, 0.2220, 0.0713}, {6, 0.2124, 0.0866}, {7, 0.2124, 0.0866},
                {9, 0.2627, 0.0593}, {11, 0.2095, 0.0689}, {12, 0.2290, 0.0793},
            };
            for (const auto& p : kPrimaries) {
                if (p.primaries != primaries) continue;
                kr = p.kr;
                kb = p.kb;
            }
        } else if (matrix == 1) {
            kr = 0.2126, kb = 0.0722;
        } else if (matrix == 4) {
            kr = 0.30, kb = 0.11;
        } else if (matrix == 7) {
            kr = 0.212, kb = 0.087;
        } else if (matrix == 9 || matrix == 10) {
            kr = 0.2627, kb = 0.0593;
        }
        const double kg = 1 - kr - kb;
        set(0, luma, 0, 2 * (1 - kr) * chroma);
        set(1, luma, -2 * (1 - kb) * kb / kg * chroma, -2 * (1 - kr) * kr / kg * chroma);
        set(2, luma, 2 * (1 - kb) * chroma, 0);
    }
};

// A row of a subsampled plane at full resolution with 12 bits; the weights are 3/4 and 1/4 in each direction
inline void upsample_row(int16_t* out, const Px* near, const Px* far, int width, int ss_x, int bit_depth, std::vector<int16_t>& tmp) {
    const int cw = (width + ss_x) >> ss_x, down = bit_depth - 8;
    int16_t* t = tmp.data() + 8;
    for (int x = 0; x < cw; x += 8) {
        const I16x8 a = load<I16x8>(near + x);
        store(t + x, a + a + a + load<I16x8>(far + x));
    }
    const I16x8 round = splat(down ? 1 << (down - 1) : 0);
    const auto shift = [&](U16x8 v) __attribute__((always_inline)) {
        return reinterpret_cast<I16x8>((v + reinterpret_cast<U16x8>(round)) >> down);
    };
    if (!ss_x) {
        for (int x = 0; x < width; x += 8) store(out + x, shift(load<U16x8>(t + x) << 2));
        return;
    }
    t[-1] = t[0];
    t[cw] = t[cw - 1];
    for (int x = 0; x < cw; x += 8) {
        const U16x8 v = load<U16x8>(t + x), three = v + v + v;
        const I16x8 even = shift(three + load<U16x8>(t + x - 1)), odd = shift(three + load<U16x8>(t + x + 1));
        store(out + 2 * x, zip_lo(even, odd));
        store(out + 2 * x + 8, zip_hi(even, odd));
    }
}

struct RgbSource {
    const Px* plane[3];
    ptrdiff_t stride[3];
    int width, height, bit_depth, ss_x, ss_y;
    bool mono;
};

// The planes need 8 readable samples behind each row
inline void convert_to_rgba(const RgbSource& s, const RgbMatrix& m, uint8_t* out) {
    const int w = s.width, up = 12 - s.bit_depth;
    const size_t room = static_cast<size_t>(w) + 32;
    std::vector<int16_t> chroma[2], tmp(room);
    for (auto& c : chroma) c.assign(room, 0);
    const auto pair = [](int a, int b) { return I16x8{int16_t(a), int16_t(b), int16_t(a), int16_t(b), int16_t(a), int16_t(b), int16_t(a), int16_t(b)}; };
    I16x8 yu[3], v1[3];
    // The second pair holds the factor of V and half of the rounding
    for (int c = 0; c < 3; ++c) {
        yu[c] = pair(m.factor[c][0], m.factor[c][1]);
        v1[c] = pair(m.factor[c][2], 1 << 14);
    }
    const I16x8 yo = splat(m.offset[0]), uo = splat(m.offset[1]), vo = splat(m.offset[2]), four = splat(4), zero{}, full = splat(255);
    for (int y = 0; y < s.height; ++y, out += static_cast<size_t>(w) * 4) {
        const Px* luma = s.plane[0] + y * s.stride[0];
        if (!s.mono) {
            for (int p = 1; p < 3; ++p) {
                const int ch = (s.height + s.ss_y) >> s.ss_y, near = y >> s.ss_y;
                const int far = s.ss_y ? std::clamp(near + (y & 1 ? 1 : -1), 0, ch - 1) : near;
                upsample_row(chroma[p - 1].data(), s.plane[p] + near * s.stride[p], s.plane[p] + far * s.stride[p], w, s.ss_x, s.bit_depth, tmp);
            }
        }
        for (int x = 0; x < w; x += 8) {
            const I16x8 yy = (load<I16x8>(luma + x) << up) - yo;
            const I16x8 u = load<I16x8>(chroma[0].data() + x) - uo, v = load<I16x8>(chroma[1].data() + x) - vo;
            const I16x8 a_lo = zip_lo(yy, u), a_hi = zip_hi(yy, u), b_lo = zip_lo(v, four), b_hi = zip_hi(v, four);
            I16x8 rgb[3];
            for (int c = 0; c < 3; ++c) {
                const I32x4 lo = madd(a_lo, yu[c]) + madd(b_lo, v1[c]), hi = madd(a_hi, yu[c]) + madd(b_hi, v1[c]);
                rgb[c] = vclip(narrow(lo >> RgbMatrix::kShift, hi >> RgbMatrix::kShift), zero, full);
            }
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
            alignas(16) int16_t r_arr[8], g_arr[8], b_arr[8];
            store(r_arr, rgb[0]);
            store(g_arr, rgb[1]);
            store(b_arr, rgb[2]);
            const int lim = std::min(8, w - x);
            for (int i = 0; i < lim; ++i) {
                uint8_t* dst = out + (x + i) * 4;
                dst[0] = static_cast<uint8_t>(r_arr[i]);
                dst[1] = static_cast<uint8_t>(g_arr[i]);
                dst[2] = static_cast<uint8_t>(b_arr[i]);
                dst[3] = 255u;
            }
#else
            const I16x8 rg = rgb[0] | (rgb[1] << 8), ba = rgb[2] | (full << 8);
            const I16x8 px[2] = {zip_lo(rg, ba), zip_hi(rg, ba)};
            std::memcpy(out + x * 4, px, static_cast<size_t>(std::min(8, w - x)) * 4);
#endif
        }
    }
}

} // namespace media::av1_detail

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic pop
#endif
