// Shared media DSP kernel dispatch table (scalar defaults + optional rivr SSA/SIMD JIT override)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <algorithm>
#include <cstdint>

namespace media {

struct MediaDspOps {
    // Convert one row of YUV420p (BT.601 cs=0, BT.709 cs=1, Full cs=2) to byte-order RGBA8.
    void (*yuv420p_to_rgba_row)(const uint8_t* y, const uint8_t* u, const uint8_t* v,
                                uint8_t* rgba, uint32_t width, int colorspace) = nullptr;

    // 4x4 integer inverse DCT (H.264 / VP9 / AV1) + saturate-add into 8-bit prediction block.
    void (*idct4x4_add)(uint8_t* dst, int stride, const int16_t coeff[16]) = nullptr;

    // 2D bilinear fractional-pel row interpolation: fx, fy in [0..16] (1/16 pel weights).
    void (*mc_bilinear_row)(uint8_t* dst, const uint8_t* src0, const uint8_t* src1,
                            uint32_t width, int fx, int fy) = nullptr;

    // MDCT windowing + overlap-add: out[i] = cur[i] * win[i] + prev[i] * win[n + i] (for i in 0..n-1).
    void (*window_overlap_add)(float* out, const float* cur, const float* prev,
                               const float* win, uint32_t n) = nullptr;
};

namespace detail {

inline uint8_t dsp_clamp_u8(int v) {
    return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
}

inline void scalar_yuv420p_to_rgba_row(const uint8_t* yr, const uint8_t* ur, const uint8_t* vr,
                                       uint8_t* out, uint32_t width, int cs) {
    for (uint32_t x = 0; x < width; ++x) {
        const int y = static_cast<int>(yr[x]);
        const int u = static_cast<int>(ur[x >> 1]) - 128;
        const int v = static_cast<int>(vr[x >> 1]) - 128;
        int r, g, b;
        if (cs == 1) { // BT.709 studio
            int c = y - 16;
            if (c < 0) c = 0;
            r = (298 * c + 459 * v + 128) >> 8;
            g = (298 * c - 55 * u - 136 * v + 128) >> 8;
            b = (298 * c + 541 * u + 128) >> 8;
        } else if (cs == 2) { // Full-range JFIF
            r = y + ((359 * v + 128) >> 8);
            g = y - ((88 * u + 183 * v + 128) >> 8);
            b = y + ((454 * u + 128) >> 8);
        } else { // BT.601 studio
            int c = y - 16;
            if (c < 0) c = 0;
            r = (298 * c + 409 * v + 128) >> 8;
            g = (298 * c - 100 * u - 208 * v + 128) >> 8;
            b = (298 * c + 516 * u + 128) >> 8;
        }
        uint8_t* p = out + static_cast<size_t>(x) * 4u;
        p[0] = dsp_clamp_u8(r);
        p[1] = dsp_clamp_u8(g);
        p[2] = dsp_clamp_u8(b);
        p[3] = 255;
    }
}

// ITU-T H.264 §8.5.12 4x4 integer inverse transform + saturating add to prediction block
inline void scalar_idct4x4_add(uint8_t* dst, int stride, const int16_t c[16]) {
    int tmp[16];
    for (int i = 0; i < 4; ++i) {
        const int c0 = c[i * 4 + 0], c1 = c[i * 4 + 1], c2 = c[i * 4 + 2], c3 = c[i * 4 + 3];
        const int e0 = c0 + c2;
        const int e1 = c0 - c2;
        const int e2 = (c1 >> 1) - c3;
        const int e3 = c1 + (c3 >> 1);
        tmp[i * 4 + 0] = e0 + e3;
        tmp[i * 4 + 1] = e1 + e2;
        tmp[i * 4 + 2] = e1 - e2;
        tmp[i * 4 + 3] = e0 - e3;
    }
    for (int j = 0; j < 4; ++j) {
        const int t0 = tmp[0 * 4 + j], t1 = tmp[1 * 4 + j], t2 = tmp[2 * 4 + j], t3 = tmp[3 * 4 + j];
        const int e0 = t0 + t2;
        const int e1 = t0 - t2;
        const int e2 = (t1 >> 1) - t3;
        const int e3 = t1 + (t3 >> 1);
        const int r0 = (e0 + e3 + 32) >> 6;
        const int r1 = (e1 + e2 + 32) >> 6;
        const int r2 = (e1 - e2 + 32) >> 6;
        const int r3 = (e0 - e3 + 32) >> 6;
        dst[0 * stride + j] = dsp_clamp_u8(static_cast<int>(dst[0 * stride + j]) + r0);
        dst[1 * stride + j] = dsp_clamp_u8(static_cast<int>(dst[1 * stride + j]) + r1);
        dst[2 * stride + j] = dsp_clamp_u8(static_cast<int>(dst[2 * stride + j]) + r2);
        dst[3 * stride + j] = dsp_clamp_u8(static_cast<int>(dst[3 * stride + j]) + r3);
    }
}

inline void scalar_mc_bilinear_row(uint8_t* dst, const uint8_t* s0, const uint8_t* s1,
                                   uint32_t width, int fx, int fy) {
    const int w00 = (16 - fx) * (16 - fy);
    const int w01 = fx * (16 - fy);
    const int w10 = (16 - fx) * fy;
    const int w11 = fx * fy;
    for (uint32_t x = 0; x < width; ++x) {
        int v = w00 * s0[x] + w01 * s0[x + 1] + w10 * s1[x] + w11 * s1[x + 1];
        dst[x] = static_cast<uint8_t>((v + 128) >> 8);
    }
}

inline void scalar_window_overlap_add(float* out, const float* cur, const float* prev,
                                      const float* win, uint32_t n) {
    for (uint32_t i = 0; i < n; ++i) {
        out[i] = cur[i] * win[i] + prev[i] * win[n + i];
    }
}

inline MediaDspOps& global_dsp_ops() {
    static MediaDspOps ops{
        scalar_yuv420p_to_rgba_row,
        scalar_idct4x4_add,
        scalar_mc_bilinear_row,
        scalar_window_overlap_add,
    };
    return ops;
}

} // namespace detail

inline const MediaDspOps& dsp_ops() {
    return detail::global_dsp_ops();
}

inline void set_dsp_ops(const MediaDspOps& ops) {
    auto& g = detail::global_dsp_ops();
    if (ops.yuv420p_to_rgba_row) g.yuv420p_to_rgba_row = ops.yuv420p_to_rgba_row;
    if (ops.idct4x4_add)         g.idct4x4_add = ops.idct4x4_add;
    if (ops.mc_bilinear_row)     g.mc_bilinear_row = ops.mc_bilinear_row;
    if (ops.window_overlap_add)  g.window_overlap_add = ops.window_overlap_add;
}

} // namespace media
