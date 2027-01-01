// Row staging and Q10 NV12 conversion for the Pine A64+ boot display.
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "video/decode.h"
#include "video/nv12.h"

#if defined(__aarch64__)
#include <arm_neon.h>
#endif

namespace fb::ve {
struct Rows {
    static constexpr unsigned max_width = 2048;
    alignas(16) uint8_t luma[max_width], uv[max_width];
    alignas(16) uint32_t rgb[max_width];

    static unsigned channel(int x) { return x <= 0 ? 0 : x >= 255 * 1024 ? 255 : unsigned(x) >> 10; }
    static uint32_t pixel(const gpu::video::nv12::Params& p, unsigned y, int u, int v) {
        const int base = (int(y) - int(p.bias)) * int(p.gain) + 512;
        return 0xff000000 | (channel(base + p.rv * v) << 16) |
               (channel(base + p.gu * u + p.gv * v) << 8) | channel(base + p.bu * u);
    }

    // WC mappings are expensive to read a byte at a time. Fetch each
    // coded row once using complete bursts, including the output crop.
    static void stage(uint8_t* dst, const uint8_t* src, unsigned width) {
        unsigned x = 0;
#if defined(__aarch64__)
        for (; x + 64 <= width; x += 64)
            vst1q_u8_x4(dst + x, vld1q_u8_x4(src + x));
#endif
        if (x != width) __builtin_memcpy(dst + x, src + x, width - x);
    }

    void convert(const gpu::video::nv12::Params& p, unsigned width) {
        unsigned x = 0;
#if defined(__aarch64__)
        // Process even and odd pixels separately so both reuse the same
        // eight U,V pairs. Round once at the final narrowing, as in nv12.cc.
        const auto center = vdupq_n_s16(128);
        const auto bias = vdupq_n_s16(p.bias);
        const auto widen = [](uint8x8_t v) { return vreinterpretq_s16_u16(vmovl_u8(v)); };
        for (; x + 16 <= width; x += 16) {
            const auto y = vld2_u8(luma + x), chroma = vld2_u8(uv + x);
            const auto u = vsubq_s16(widen(chroma.val[0]), center);
            const auto v = vsubq_s16(widen(chroma.val[1]), center);
            const auto even = vsubq_s16(widen(y.val[0]), bias);
            const auto odd = vsubq_s16(widen(y.val[1]), bias);
            const auto pair = [&](int16x4_t a, int16x4_t b, int16x4_t cb, int16x4_t cr) {
                const auto blue = vmull_n_s16(cb, p.bu);
                const auto green = vmlal_n_s16(vmull_n_s16(cb, p.gu), cr, p.gv);
                const auto red = vmull_n_s16(cr, p.rv);
                const auto first = vmull_n_s16(a, p.gain), second = vmull_n_s16(b, p.gain);
                const auto component = [&](int32x4_t delta) {
                    const auto lo = vqrshrun_n_s32(vaddq_s32(first, delta), 10);
                    const auto hi = vqrshrun_n_s32(vaddq_s32(second, delta), 10);
                    const auto bytes = vqmovn_u16(vcombine_u16(lo, hi));
                    return vzip1_u8(bytes, vext_u8(bytes, bytes, 4));
                };
                return uint8x8x4_t{{component(blue), component(green), component(red), vdup_n_u8(255)}};
            };
            auto* dst = reinterpret_cast<uint8_t*>(rgb + x);
            vst4_u8(dst, pair(vget_low_s16(even), vget_low_s16(odd), vget_low_s16(u), vget_low_s16(v)));
            vst4_u8(dst + 32, pair(vget_high_s16(even), vget_high_s16(odd), vget_high_s16(u), vget_high_s16(v)));
        }
#endif
        for (; x < width; ++x) rgb[x] = pixel(p, luma[x], uv[x & ~1u] - 128, uv[x | 1u] - 128);
    }

    bool present(uint8_t* dst, const uint8_t* src, gpu::video::Output out, const gpu::video::FrameInfo& h) {
        gpu::video::nv12::Params p{};
        if (h.width > max_width || !gpu::video::nv12::setup(p, out.width, out.height, out.pitch, h.visible_width,
                h.visible_height, h.width, h.width * h.height, h.matrix, h.full_range)) return false;
        unsigned previous = ~0u;
        for (unsigned y = 0; y < out.height; ++y) {
            auto* row = reinterpret_cast<uint32_t*>(dst + y * out.pitch);
            if (y - p.top >= p.h) {
                for (unsigned x = 0; x < out.width; ++x) row[x] = 0xff000000;
                continue;
            }
            const unsigned sy = ((y - p.top) * p.dy + p.dy / 2) >> 20;
            if (sy != previous) {
                stage(luma, src + sy * h.width, h.width);
                if ((sy >> 1) != (previous >> 1)) stage(uv, src + p.uv + (sy / 2) * h.width, h.width);
                convert(p, h.visible_width);
                previous = sy;
            }
            for (unsigned x = 0; x < p.left; ++x) row[x] = 0xff000000;
            if (p.w == h.visible_width) __builtin_memcpy(row + p.left, rgb, p.w * 4);
            else for (unsigned x = 0; x < p.w; ++x) row[p.left + x] = rgb[(x * p.dx + p.dx / 2) >> 20];
            for (unsigned x = p.left + p.w; x < out.width; ++x) row[x] = 0xff000000;
        }
        return true;
    }
};
} // namespace fb::ve
