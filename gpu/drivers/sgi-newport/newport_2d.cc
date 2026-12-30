// SGI Newport (NG1) REX3 2D accelerator: solid fills, S2S copies, 1bpp color-expand spans, host uploads
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/sgi-newport/newport.h"

namespace fb::newport {

namespace {

uint32_t dm1_for_depth(uint32_t depth, bool host_packed) {
    if (depth == 32u) {
        return kDm1RgbPlanes | kDm1Dd24 | kDm1RgbMd | kDm1LoSrc | (host_packed ? (kDm1Hd32 | kDm1RwPckd) : 0u);
    }
    return kDm1RgbPlanes | kDm1Dd8 | kDm1LoSrc | (host_packed ? kDm1Hd8 : 0u);
}

// Convert XRGB8888 (0x00RRGGBB) to REX3 24-bit packed BGR (0x00BBGGRR) or CI8
uint32_t rex_color_for(uint32_t depth, uint32_t rgb) {
    if (depth == 32u) {
        const uint32_t r = (rgb >> 16) & 0xFFu;
        const uint32_t g = (rgb >> 8) & 0xFFu;
        const uint32_t b = rgb & 0xFFu;
        return (b << 16) | (g << 8) | r;
    }
    return rgb & 0xFFu;
}

void set_fg_color(const NewportDev* d, uint32_t depth, uint32_t rgb) {
    if (depth == 32u) {
        const uint32_t r = (rgb >> 16) & 0xFFu;
        const uint32_t g = (rgb >> 8) & 0xFFu;
        const uint32_t b = rgb & 0xFFu;
        rex_set(d, kRegColorRed, r << 11);
        rex_set(d, kRegColorGrn, g << 11);
        rex_set(d, kRegColorBlue, b << 11);
        rex_set(d, kRegColorI, rex_color_for(depth, rgb));
    } else {
        rex_set(d, kRegColorI, rgb & 0xFFu);
    }
}

void shadow_fill(NewportDev* d, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    if (!d->base.pixels) return;
    if (d->base.bpp == 32u) {
        auto* fb = reinterpret_cast<uint32_t*>(const_cast<uint32_t*>(d->base.pixels));
        const uint32_t stride = d->base.pitch / 4u;
        for (uint32_t j = 0; j < h; ++j)
            for (uint32_t i = 0; i < w; ++i) fb[(y + j) * stride + x + i] = rgb;
    } else {
        auto* fb = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(d->base.pixels));
        const uint32_t stride = d->base.pitch;
        const uint8_t px = static_cast<uint8_t>(rgb);
        for (uint32_t j = 0; j < h; ++j)
            for (uint32_t i = 0; i < w; ++i) fb[(y + j) * stride + x + i] = px;
    }
}

void shadow_copy(NewportDev* d, uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    if (!d->base.pixels) return;
    const uint32_t cpp = d->base.bpp / 8u;
    auto* fb = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(d->base.pixels));
    const uint32_t stride = d->base.pitch;
    const bool rev_y = dy > sy;
    for (uint32_t j = 0; j < h; ++j) {
        const uint32_t r = rev_y ? (h - 1u - j) : j;
        __builtin_memmove(fb + (dy + r) * stride + dx * cpp, fb + (sy + r) * stride + sx * cpp, size_t{w} * cpp);
    }
}

} // namespace

void newport_init_2d(NewportDev* d) {
    d->base.hw_2d_accel = true;
    d->base.hw_fill_rect = newport_hw_fill_rect;
    d->base.hw_blit_2d = newport_hw_blit_2d;
    d->base.hw_blit_mono1bpp = newport_hw_blit_mono1bpp;
    d->base.hw_flush = newport_hw_flush;
    d->base.hw_wait_idle = newport_hw_wait_idle;
}

bool newport_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    NewportDev* d = dev_of(self);
    if (dst_vram_off != 0u || pitch_px != self->width) return false;
    if (!w || !h || x + w > self->width || y + h > self->height) return false;

    const uint32_t depth = self->depth();
    if (!rex_wait_idle(d)) return false;
    rex_set(d, kRegDrawMode1, dm1_for_depth(depth, false));
    rex_set(d, kRegWrMask, depth == 32u ? 0x00FFFFFFu : 0x000000FFu);
    rex_set(d, kRegDrawMode0, kDm0Draw | kDm0Block | kDm0DoSetup | kDm0StopX | kDm0StopY);
    set_fg_color(d, depth, rgb);
    rex_set(d, kRegXYStartI, (x << 16) | ((y + d->topscan) & 0x3FFu));
    rex_go(d, kRegXYEndI, ((x + w - 1u) << 16) | ((y + h - 1u + d->topscan) & 0x3FFu));

    shadow_fill(d, x, y, w, h, rgb);
    ++d->fills;
    return true;
}

bool newport_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                        uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    NewportDev* d = dev_of(self);
    if (dst_vram_off != 0u || src_vram_off != 0u || pitch_px != self->width) return false;
    if (!w || !h || dx + w > self->width || dy + h > self->height || sx + w > self->width || sy + h > self->height)
        return false;

    const uint32_t depth = self->depth();
    if (!rex_wait_idle(d)) return false;

    // REX3 S2S takes source box (xystarti..xyendi) and signed 16-bit delta xymove = (dx - sx, dy - sy).
    // Reversing xystarti/xyendi handles overlapping regions safely.
    const bool rev_y = dy > sy;
    const bool rev_x = (dy == sy) && (dx > sx);
    const uint32_t x0 = rev_x ? (sx + w - 1u) : sx;
    const uint32_t x1 = rev_x ? sx : (sx + w - 1u);
    const uint32_t y0 = (rev_y ? (sy + h - 1u) : sy) + d->topscan;
    const uint32_t y1 = (rev_y ? sy : (sy + h - 1u)) + d->topscan;

    const int32_t mx = static_cast<int32_t>(dx) - static_cast<int32_t>(sx);
    const int32_t my = static_cast<int32_t>(dy) - static_cast<int32_t>(sy);
    const uint32_t xymove = (static_cast<uint32_t>(mx & 0xFFFF) << 16) | static_cast<uint32_t>(my & 0xFFFF);

    rex_set(d, kRegDrawMode1, dm1_for_depth(depth, false));
    rex_set(d, kRegWrMask, depth == 32u ? 0x00FFFFFFu : 0x000000FFu);
    rex_set(d, kRegDrawMode0, kDm0S2S | kDm0Block | kDm0DoSetup | kDm0StopX | kDm0StopY);
    rex_set(d, kRegXYMove, xymove);
    rex_set(d, kRegXYStartI, (x0 << 16) | (y0 & 0x3FFu));
    rex_go(d, kRegXYEndI, (x1 << 16) | (y1 & 0x3FFu));

    shadow_copy(d, dx, dy, sx, sy, w, h);
    ++d->copies;
    return true;
}

bool newport_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                              uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                              uint32_t fg_rgb, uint32_t bg_rgb, const uint8_t* bits, size_t bits_len) {
    NewportDev* d = dev_of(self);
    if (dst_vram_off != 0u || pitch_px != self->width || !bits) return false;
    if (!w || !h || x + w > self->width || y + h > self->height) return false;
    const uint32_t row_bytes = (w + 7u) / 8u;
    if (bits_len < size_t{row_bytes} * h) return false;

    const uint32_t depth = self->depth();
    // Color-expand in <=32-pixel vertical strips using REX3 ZPATTERN + ZOPQ (opaque fg/bg)
    for (uint32_t sx = 0; sx < w; sx += 32u) {
        const uint32_t sw = (w - sx < 32u) ? (w - sx) : 32u;
        if (!rex_wait_idle(d)) return false;
        rex_set(d, kRegDrawMode1, dm1_for_depth(depth, false));
        rex_set(d, kRegWrMask, depth == 32u ? 0x00FFFFFFu : 0x000000FFu);
        rex_set(d, kRegDrawMode0, kDm0Draw | kDm0Block | kDm0StopX | kDm0ZpEnab | kDm0L32 | kDm0ZOpaque);
        set_fg_color(d, depth, fg_rgb);
        rex_set(d, kRegColorBack, rex_color_for(depth, bg_rgb));
        rex_set(d, kRegXYStartI, ((x + sx) << 16) | ((y + d->topscan) & 0x3FFu));
        rex_set(d, kRegXYEndI, ((x + sx + sw - 1u) << 16) | ((y + h - 1u + d->topscan) & 0x3FFu));
        if (!rex_wait_idle(d)) return false;

        for (uint32_t row = 0; row < h; ++row) {
            const uint8_t* src = bits + size_t{row} * row_bytes;
            uint32_t pat = 0;
            for (uint32_t b = 0; b < sw; ++b) {
                const uint32_t bit_idx = sx + b;
                if ((src[bit_idx >> 3] >> (7u - (bit_idx & 7u))) & 1u) pat |= (0x80000000u >> b);
            }
            rex_go(d, kRegZPattern, pat);
        }
    }

    // Mirror into shadow buffer if present
    if (d->base.pixels) {
        for (uint32_t row = 0; row < h; ++row) {
            const uint8_t* src = bits + size_t{row} * row_bytes;
            for (uint32_t col = 0; col < w; ++col) {
                const bool fg = ((src[col >> 3] >> (7u - (col & 7u))) & 1u) != 0u;
                const uint32_t px = fg ? fg_rgb : bg_rgb;
                if (d->base.bpp == 32u) {
                    reinterpret_cast<uint32_t*>(const_cast<uint32_t*>(d->base.pixels))[(y + row) * (d->base.pitch / 4u) + x + col] = px;
                } else {
                    reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(d->base.pixels))[(y + row) * d->base.pitch + x + col] =
                        static_cast<uint8_t>(px);
                }
            }
        }
    }

    ++d->monos;
    return true;
}

bool newport_upload_rect(NewportDev* d, uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    if (!d->base.pixels || !w || !h || x + w > d->base.width || y + h > d->base.height) return false;
    const uint32_t depth = d->base.depth();
    if (!rex_wait_idle(d)) return false;

    rex_set(d, kRegDrawMode1, dm1_for_depth(depth, true));
    rex_set(d, kRegWrMask, depth == 32u ? 0x00FFFFFFu : 0x000000FFu);
    rex_set(d, kRegDrawMode0, kDm0Draw | kDm0Block | kDm0CHost | kDm0StopX);
    rex_set(d, kRegXYStartI, (x << 16) | ((y + d->topscan) & 0x3FFu));
    rex_set(d, kRegXYEndI, ((x + w - 1u) << 16) | ((y + h - 1u + d->topscan) & 0x3FFu));
    if (!rex_wait_idle(d)) return false;

    if (depth == 32u) {
        const auto* fb = reinterpret_cast<const uint32_t*>(const_cast<const uint32_t*>(d->base.pixels));
        const uint32_t stride = d->base.pitch / 4u;
        for (uint32_t row = 0; row < h; ++row) {
            for (uint32_t col = 0; col < w; ++col) {
                rex_go(d, kRegHostRw0, rex_color_for(32u, fb[(y + row) * stride + x + col]));
            }
        }
    } else {
        const auto* fb = reinterpret_cast<const uint8_t*>(const_cast<const uint32_t*>(d->base.pixels));
        const uint32_t stride = d->base.pitch;
        for (uint32_t row = 0; row < h; ++row) {
            for (uint32_t col = 0; col < w; ++col) {
                rex_go(d, kRegHostRw0, uint32_t{fb[(y + row) * stride + x + col]} << 24);
            }
        }
    }
    ++d->uploads;
    return true;
}

void newport_hw_flush(FbDev* self) {
    NewportDev* d = dev_of(self);
    (void)newport_upload_rect(d, 0u, 0u, self->width, self->height);
    (void)rex_wait_idle(d);
}

void newport_hw_wait_idle(FbDev* self) {
    (void)rex_wait_idle(dev_of(self));
}

} // namespace fb::newport
