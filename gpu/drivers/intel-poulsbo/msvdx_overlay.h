// Intel Poulsbo hardware NV12 display overlay register block builder.
//
// Ported 1:1 from intel-poulsbo/driver/va/psb_overlay.c and driver/gma500/msvdx.c.
// Freestanding (no libm dependency) and host-testable.
//
// Copyright (c) 2007 Intel Corporation. All Rights Reserved.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only AND MIT

#pragma once

#include "msvdx_reg.h"
#include <stddef.h>
#include <stdint.h>

namespace fb::poulsbo {

struct MsvdxOverlayRegs {
    static constexpr uint32_t kHorizYTaps  = 5u;
    static constexpr uint32_t kVertYTaps   = 3u;
    static constexpr uint32_t kHorizUvTaps = 3u;
    static constexpr uint32_t kVertUvTaps  = 3u;
    static constexpr uint32_t kPhases      = 17u;
    static constexpr uint32_t kMaxTaps     = 5u;

    uint32_t OBUF_0Y, OBUF_1Y, OBUF_0U, OBUF_0V, OBUF_1U, OBUF_1V;
    uint32_t OSTRIDE, YRGB_VPH, UV_VPH, HORZ_PH, INIT_PHS;
    uint32_t DWINPOS, DWINSZ, SWIDTH, SWIDTHSW, SHEIGHT;
    uint32_t YRGBSCALE, UVSCALE, OCLRC0, OCLRC1, DCLRKV, DCLRKM;
    uint32_t SCHRKVH, SCHRKVL, SCHRKEN, OCONFIG, OCMD;
    uint32_t RESERVED1;
    uint32_t OSTART[6], OTILEOFF[6];
    uint32_t FASTHSCALE, UVSCALEV;
    uint32_t RESERVEDC[(0x200u - 0xa8u) / 4u];
    uint16_t Y_VCOEFS[kVertYTaps * kPhases];
    uint16_t RESERVEDD[0x100u / 2u - kVertYTaps * kPhases];
    uint16_t Y_HCOEFS[kHorizYTaps * kPhases];
    uint16_t RESERVEDE[0x200u / 2u - kHorizYTaps * kPhases];
    uint16_t UV_VCOEFS[kVertUvTaps * kPhases];
    uint16_t RESERVEDF[0x100u / 2u - kVertUvTaps * kPhases];
    uint16_t UV_HCOEFS[kHorizUvTaps * kPhases];
    uint16_t RESERVEDG[0x100u / 2u - kHorizUvTaps * kPhases];
};

static_assert(sizeof(MsvdxOverlayRegs) == MSVDX_OVERLAY_REGS_SIZE, "Poulsbo overlay register block must be 0x700 bytes");

namespace detail {

// Freestanding sin/cos accurate to <1e-9 on all angles (avoids libm in gpu-srv).
inline double psb_sin(double x) {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kTwoPi = 2.0 * kPi;
    while (x > kPi) x -= kTwoPi;
    while (x < -kPi) x += kTwoPi;
    if (x > kPi * 0.5) x = kPi - x;
    else if (x < -kPi * 0.5) x = -kPi - x;
    const double x2 = x * x;
    double term = x, sum = x;
    for (int k = 1; k <= 7; ++k) {
        term = -term * x2 / static_cast<double>((2 * k) * (2 * k + 1));
        sum += term;
    }
    return sum;
}

inline double psb_cos(double x) {
    constexpr double kHalfPi = 1.57079632679489661923;
    return psb_sin(x + kHalfPi);
}

inline bool psb_set_coeff(double& coeff, int mant_size, uint16_t& out) {
    const int max_val = 1 << mant_size;
    const int res = 12 - mant_size;
    int sign = 0;
    double c = coeff;
    if (c < 0.0) {
        sign = 1;
        c = -c;
    }
    int icoeff = 0, exponent = 0;
    if ((icoeff = static_cast<int>(c * 4.0 * max_val + 0.5)) < max_val) {
        exponent = 3;
        coeff = static_cast<double>(icoeff) / (4.0 * max_val);
    } else if ((icoeff = static_cast<int>(c * 2.0 * max_val + 0.5)) < max_val) {
        exponent = 2;
        coeff = static_cast<double>(icoeff) / (2.0 * max_val);
    } else if ((icoeff = static_cast<int>(c * max_val + 0.5)) < max_val) {
        exponent = 1;
        coeff = static_cast<double>(icoeff) / max_val;
    } else if ((icoeff = static_cast<int>(c * max_val * 0.5 + 0.5)) < max_val) {
        exponent = 0;
        coeff = static_cast<double>(icoeff) / (max_val / 2);
    } else {
        return false;
    }
    out = static_cast<uint16_t>((sign << 15) | (exponent << 12) | (icoeff << res));
    if (sign) coeff = -coeff;
    return true;
}

inline void psb_update_coeffs(int taps, double cutoff, uint16_t* out) {
    constexpr double kPi = 3.1415926535;
    constexpr int kMant = 7;
    double raw[MsvdxOverlayRegs::kMaxTaps * 32]{};
    double coeffs[MsvdxOverlayRegs::kPhases][MsvdxOverlayRegs::kMaxTaps]{};
    const int num = taps * 16;

    for (int i = 0; i < num * 2; ++i) {
        const double val = (1.0 / cutoff) * taps * kPi * (i - num) / (2 * num);
        const double sinc = (val == 0.0) ? 1.0 : psb_sin(val) / val;
        raw[i] = sinc * (0.5 - 0.5 * psb_cos(i * kPi / num));
    }

    for (int i = 0; i < static_cast<int>(MsvdxOverlayRegs::kPhases); ++i) {
        int adjust[MsvdxOverlayRegs::kMaxTaps]{};
        double sum = 0.0;
        for (int j = 0; j < taps; ++j) sum += raw[i + j * 32];
        for (int j = 0; j < taps; ++j) {
            coeffs[i][j] = raw[i + j * 32] / sum;
            (void)psb_set_coeff(coeffs[i][j], j == (taps - 1) / 2 ? kMant + 2 : kMant, out[j + i * taps]);
        }

        adjust[0] = (taps - 1) / 2;
        for (int j = 1, j1 = 1; j <= adjust[0]; ++j, ++j1) {
            adjust[j1] = adjust[0] - j;
            adjust[++j1] = adjust[0] + j;
        }

        sum = 0.0;
        for (int j = 0; j < taps; ++j) sum += coeffs[i][j];
        if (sum != 1.0) {
            for (int j1 = 0; j1 < taps; ++j1) {
                const int fix = adjust[j1];
                coeffs[i][fix] += 1.0 - sum;
                (void)psb_set_coeff(coeffs[i][fix], fix == (taps - 1) / 2 ? kMant + 2 : kMant,
                                    out[fix + i * taps]);
                sum = 0.0;
                for (int j = 0; j < taps; ++j) sum += coeffs[i][j];
                if (sum == 1.0) break;
            }
        }
    }
}

} // namespace detail

// Number of 64-byte cache blocks a line touches, encoded as the Poulsbo overlay fetcher expects.
inline uint32_t msvdx_overlay_swidthsw(uint32_t addr, uint32_t bytes) {
    return ((((addr + bytes + 0x3fu) >> 6) - (addr >> 6)) * 2u - 1u) << 2;
}

// Build a validated Poulsbo hardware NV12 overlay register block.
// Returns false if any hardware constraint (stride <= 2048, even extents, scale < 3x downscale) is violated.
inline bool msvdx_overlay_build_regs(MsvdxOverlayRegs& r, bool force_coeffs,
                                     uint32_t y_gtt_off, uint32_t uv_gtt_off, uint32_t stride,
                                     uint32_t src_w, uint32_t src_h,
                                     uint32_t dst_x, uint32_t dst_y, uint32_t dst_w, uint32_t dst_h,
                                     bool bt709, bool pipe_b) {
    if (stride > 2048u || src_w < 2u || src_h < 2u || dst_w < 2u || dst_h < 2u) return false;
    if (((src_w | src_h) & 1u) || src_w > stride) return false;
    if (src_w > 3u * dst_w || src_h > 3u * dst_h) return false;

    uint32_t x = 0, y = 0;
    if (src_w == dst_w && src_h == dst_h) {
        x = 1u << 12;
        y = 1u << 12;
    } else {
        x = ((src_w - 1u) << 12) / dst_w;
        y = ((src_h - 1u) << 12) / dst_h;
    }
    const uint32_t xuv = x / 2u;
    const uint32_t yuv = y / 2u;
    x = xuv * 2u;
    y = yuv * 2u;
    const uint32_t xint = x >> 12;
    const uint32_t yint = y >> 12;
    const uint32_t xintuv = xuv >> 12;
    const uint32_t yintuv = yuv >> 12;
    if (xint >= 3u || yint >= 3u || xintuv >= 3u || yintuv >= 3u) return false;

    const uint32_t yrgb = (xint << 16) | ((x & 0xfffu) << 3) | ((y & 0xfffu) << 20);
    const uint32_t uv = (xintuv << 16) | ((xuv & 0xfffu) << 3) | ((yuv & 0xfffu) << 20);
    const uint32_t uvv = (yint << 16) | yintuv;

    const bool recalc = force_coeffs || yrgb != r.YRGBSCALE || uv != r.UVSCALE || uvv != r.UVSCALEV;

    r.OBUF_0Y = y_gtt_off;
    r.OBUF_1Y = y_gtt_off;
    r.OBUF_0U = uv_gtt_off;
    r.OBUF_0V = uv_gtt_off;
    r.OBUF_1U = uv_gtt_off;
    r.OBUF_1V = uv_gtt_off;
    r.OSTRIDE = stride | (stride << 16);
    r.YRGB_VPH = 0u;
    r.UV_VPH = 0u;
    r.HORZ_PH = 0u;
    r.INIT_PHS = 0u;
    r.DWINPOS = (dst_y << 16) | dst_x;
    r.DWINSZ = (dst_h << 16) | dst_w;
    r.SWIDTH = src_w | (((src_w / 2u) & 0x7ffu) << 16);
    r.SWIDTHSW = msvdx_overlay_swidthsw(y_gtt_off, src_w) |
                 (msvdx_overlay_swidthsw(uv_gtt_off, src_w / 2u) << 16);
    r.SHEIGHT = src_h | ((src_h / 2u) << 16);
    r.OCLRC0 = (75u << 18) | (static_cast<uint32_t>(-19) & 0xffu);
    r.OCLRC1 = 146u;
    r.DCLRKV = 0u;
    r.DCLRKM = 0u; // Full-screen hardware video plane without color key
    r.SCHRKVH = 0u;
    r.SCHRKVL = 0u;
    r.SCHRKEN = 0u;
    r.OCONFIG = MSVDX_OV_OCONFIG_CC_OUT_8BIT |
                (bt709 ? MSVDX_OV_OCONFIG_BT709 : 0u) |
                (pipe_b ? MSVDX_OV_OCONFIG_PIPE_B : 0u);
    r.OCMD = MSVDX_OV_OCMD_NV12 | MSVDX_OV_OCMD_ENABLE;
    r.RESERVED1 = 0u;
    for (uint32_t i = 0; i < 6u; ++i) r.OSTART[i] = r.OTILEOFF[i] = 0u;
    r.FASTHSCALE = 0u;
    r.YRGBSCALE = yrgb;
    r.UVSCALE = uv;
    r.UVSCALEV = uvv;

    if (recalc) {
        double cy = static_cast<double>(x) / 4096.0;
        double cuv = static_cast<double>(xuv) / 4096.0;
        if (cy < 1.0) cy = 1.0;
        else if (cy > 3.0) cy = 3.0;
        if (cuv < 1.0) cuv = 1.0;
        else if (cuv > 3.0) cuv = 3.0;
        detail::psb_update_coeffs(MsvdxOverlayRegs::kHorizYTaps, cy, r.Y_HCOEFS);
        detail::psb_update_coeffs(MsvdxOverlayRegs::kHorizUvTaps, cuv, r.UV_HCOEFS);
    }
    return true;
}

} // namespace fb::poulsbo
