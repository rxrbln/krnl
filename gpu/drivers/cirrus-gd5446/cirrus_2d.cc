// Cirrus Logic CL-GD543x / CL-GD5446 hardware BitBLT 2D engine (GR20-GR33)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/cirrus-gd5446/cirrus.h"

namespace fb::cirrus {

namespace {

bool blt_width_bits(uint32_t cpp, uint8_t& out) {
    switch (cpp) {
    case 1u: out = kBltModeWidth8;  return true;
    case 2u: out = kBltModeWidth16; return true;
    case 3u: out = kBltModeWidth24; return true;
    case 4u: out = kBltModeWidth32; return true;
    default: return false;
    }
}

uint32_t screen_cpp(const FbDev* self) { return depth_bpp(self->depth()) / 8u; }

void write_fg_color(const vga::Io& io, uint32_t cpp, uint32_t color) {
    io.gr(kGrFgColor0, static_cast<uint8_t>(color & 0xFFu));
    if (cpp >= 2u) io.gr(kGrFgColor1, static_cast<uint8_t>((color >> 8) & 0xFFu));
    if (cpp >= 3u) io.gr(kGrFgColor2, static_cast<uint8_t>((color >> 16) & 0xFFu));
    if (cpp >= 4u) io.gr(kGrFgColor3, static_cast<uint8_t>((color >> 24) & 0xFFu));
}

void write_bg_color(const vga::Io& io, uint32_t cpp, uint32_t color) {
    io.gr(kGrBgColor0, static_cast<uint8_t>(color & 0xFFu));
    if (cpp >= 2u) io.gr(kGrBgColor1, static_cast<uint8_t>((color >> 8) & 0xFFu));
    if (cpp >= 3u) io.gr(kGrBgColor2, static_cast<uint8_t>((color >> 16) & 0xFFu));
    if (cpp >= 4u) io.gr(kGrBgColor3, static_cast<uint8_t>((color >> 24) & 0xFFu));
}

void write_dst_addr(const vga::Io& io, uint32_t addr) {
    io.gr(kGrBltDstAddr0, static_cast<uint8_t>(addr & 0xFFu));
    io.gr(kGrBltDstAddr1, static_cast<uint8_t>((addr >> 8) & 0xFFu));
    io.gr(kGrBltDstAddr2, static_cast<uint8_t>((addr >> 16) & 0xFFu));
}

void write_src_addr(const vga::Io& io, uint32_t addr) {
    io.gr(kGrBltSrcAddr0, static_cast<uint8_t>(addr & 0xFFu));
    io.gr(kGrBltSrcAddr1, static_cast<uint8_t>((addr >> 8) & 0xFFu));
    io.gr(kGrBltSrcAddr2, static_cast<uint8_t>((addr >> 16) & 0xFFu));
}

void write_dims(const vga::Io& io, uint32_t width_bytes, uint32_t height) {
    const uint32_t wm1 = width_bytes - 1u;
    const uint32_t hm1 = height - 1u;
    io.gr(kGrBltWidthLo, static_cast<uint8_t>(wm1 & 0xFFu));
    io.gr(kGrBltWidthHi, static_cast<uint8_t>((wm1 >> 8) & 0xFFu));
    io.gr(kGrBltHeightLo, static_cast<uint8_t>(hm1 & 0xFFu));
    io.gr(kGrBltHeightHi, static_cast<uint8_t>((hm1 >> 8) & 0xFFu));
}

void write_pitches(const vga::Io& io, uint32_t dst_pitch, uint32_t src_pitch) {
    io.gr(kGrBltDstPitchLo, static_cast<uint8_t>(dst_pitch & 0xFFu));
    io.gr(kGrBltDstPitchHi, static_cast<uint8_t>((dst_pitch >> 8) & 0xFFu));
    io.gr(kGrBltSrcPitchLo, static_cast<uint8_t>(src_pitch & 0xFFu));
    io.gr(kGrBltSrcPitchHi, static_cast<uint8_t>((src_pitch >> 8) & 0xFFu));
}

bool rect_in_vram(const CirrusDev* d, uint32_t off, uint32_t pitch,
                  uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t cpp,
                  uint32_t& start_out, uint32_t& width_bytes_out) {
    if (!w || !h || !pitch || pitch > 0x1FFFu) return false;
    const uint64_t wb = uint64_t{w} * cpp;
    if (wb == 0u || wb > 0x2000u || h > 0x1000u) return false;
    if ((uint64_t{x} + w) * cpp > pitch) return false;
    const uint64_t start = uint64_t{off} + uint64_t{y} * pitch + uint64_t{x} * cpp;
    const uint64_t end = start + uint64_t{h - 1u} * pitch + wb;
    if (end > d->vram_usable) return false;
    start_out = static_cast<uint32_t>(start);
    width_bytes_out = static_cast<uint32_t>(wb);
    return true;
}

void default_blt_write(void* ctx, uint8_t v) {
    auto* d = static_cast<CirrusDev*>(ctx);
    *reinterpret_cast<volatile uint8_t*>(d->blt_win) = v;
}

bool hw_fill_rect(FbDev* self, uint32_t dst_off, uint32_t pitch_px,
                  uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    const uint32_t cpp = screen_cpp(self);
    return cirrus_blt_fill(dev_of(self), dst_off, pitch_px * cpp, x, y, w, h, cpp, rgb);
}

bool hw_blit_2d(FbDev* self, uint32_t dst_off, uint32_t src_off, uint32_t pitch_px,
                uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    const uint32_t cpp = screen_cpp(self);
    return cirrus_blt_copy(dev_of(self), dst_off, pitch_px * cpp, dx, dy,
                           src_off, pitch_px * cpp, sx, sy, w, h, cpp);
}

bool hw_fill_area(FbDev* self, const Area& dst, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel) {
    if (dst.off > UINT32_MAX) return false;
    return cirrus_blt_fill(dev_of(self), static_cast<uint32_t>(dst.off), dst.pitch,
                           dst.x, dst.y, w, h, bytes, pixel);
}

bool hw_copy_area(FbDev* self, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes) {
    if (dst.off > UINT32_MAX || src.off > UINT32_MAX) return false;
    return cirrus_blt_copy(dev_of(self), static_cast<uint32_t>(dst.off), dst.pitch, dst.x, dst.y,
                           static_cast<uint32_t>(src.off), src.pitch, src.x, src.y, w, h, bytes);
}

bool hw_blit_mono1bpp(FbDev* self, uint32_t dst_off, uint32_t pitch_px,
                      uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                      uint32_t fg_rgb, uint32_t bg_rgb,
                      const uint8_t* bits, size_t bits_len) {
    const uint32_t cpp = screen_cpp(self);
    return cirrus_blt_mono(dev_of(self), dst_off, pitch_px * cpp, x, y, w, h, cpp,
                           fg_rgb, bg_rgb, bits, bits_len);
}

} // namespace

bool cirrus_blt_wait_idle(CirrusDev* d) {
    for (uint32_t i = 0; i < 0x100000u; ++i) {
        const uint8_t st = d->io.gr(kGrBltStatus);
        if ((st & kBltStatusBusy) == 0u) return true;
    }
    return false;
}

bool cirrus_blt_fill(CirrusDev* d, uint32_t dst_off, uint32_t dst_pitch,
                     uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                     uint32_t cpp, uint32_t pixel) {
    uint8_t pbits = 0;
    uint32_t dst_start = 0, width_bytes = 0;
    if (!d->has_solidfill || !blt_width_bits(cpp, pbits)) return false;
    if (!rect_in_vram(d, dst_off, dst_pitch, x, y, w, h, cpp, dst_start, width_bytes))
        return false;
    if (!cirrus_blt_wait_idle(d)) return false;

    write_fg_color(d->io, cpp, pixel);
    write_dims(d->io, width_bytes, h);
    write_pitches(d->io, dst_pitch, 0u);
    write_dst_addr(d->io, dst_start);
    d->io.gr(kGrBltWriteMask, 0x00u);
    d->io.gr(kGrBltMode, static_cast<uint8_t>(pbits | kBltModePatternCopy | kBltModeColorExpand));
    d->io.gr(kGrBltRop, kBltRopSrc);
    d->io.gr(kGrBltModeExt, kBltExtSolidFill);
    d->io.gr(kGrBltStatus, kBltStatusStart);
    ++d->fills;
    return true;
}

bool cirrus_blt_copy(CirrusDev* d, uint32_t dst_off, uint32_t dst_pitch, uint32_t dx, uint32_t dy,
                     uint32_t src_off, uint32_t src_pitch, uint32_t sx, uint32_t sy,
                     uint32_t w, uint32_t h, uint32_t cpp) {
    uint8_t pbits = 0;
    uint32_t dst_start = 0, src_start = 0, width_bytes = 0, src_wb = 0;
    if (!blt_width_bits(cpp, pbits)) return false;
    if (!rect_in_vram(d, dst_off, dst_pitch, dx, dy, w, h, cpp, dst_start, width_bytes) ||
        !rect_in_vram(d, src_off, src_pitch, sx, sy, w, h, cpp, src_start, src_wb))
        return false;

    bool backwards = false;
    const bool same_surf = (dst_off == src_off && dst_pitch == src_pitch);
    if (same_surf) {
        const bool overlap_x = dx < sx + w && sx < dx + w;
        const bool overlap_y = dy < sy + h && sy < dy + h;
        if (overlap_x && overlap_y) {
            if (dy > sy || (dy == sy && dx > sx)) backwards = true;
        }
    } else {
        const uint64_t s_end = uint64_t{src_start} + uint64_t{h - 1u} * src_pitch + width_bytes;
        const uint64_t d_end = uint64_t{dst_start} + uint64_t{h - 1u} * dst_pitch + width_bytes;
        if (src_start < d_end && dst_start < s_end) return false;
    }

    uint32_t dst_addr = dst_start;
    uint32_t src_addr = src_start;
    uint8_t mode = pbits;
    if (backwards) {
        mode |= kBltModeBackwards;
        dst_addr = dst_start + (h - 1u) * dst_pitch + width_bytes - 1u;
        src_addr = src_start + (h - 1u) * src_pitch + width_bytes - 1u;
    }

    if (!cirrus_blt_wait_idle(d)) return false;

    write_dims(d->io, width_bytes, h);
    write_pitches(d->io, dst_pitch, src_pitch);
    write_dst_addr(d->io, dst_addr);
    write_src_addr(d->io, src_addr);
    d->io.gr(kGrBltWriteMask, 0x00u);
    d->io.gr(kGrBltMode, mode);
    d->io.gr(kGrBltRop, kBltRopSrc);
    d->io.gr(kGrBltModeExt, 0x00u);
    d->io.gr(kGrBltStatus, kBltStatusStart);
    ++d->copies;
    return true;
}

bool cirrus_blt_mono(CirrusDev* d, uint32_t dst_off, uint32_t dst_pitch,
                     uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                     uint32_t cpp, uint32_t fg, uint32_t bg,
                     const uint8_t* bits, size_t bits_len) {
    uint8_t pbits = 0;
    uint32_t dst_start = 0, width_bytes = 0;
    if (!bits || !d->blt_write_byte || !blt_width_bits(cpp, pbits)) return false;
    if (!rect_in_vram(d, dst_off, dst_pitch, x, y, w, h, cpp, dst_start, width_bytes))
        return false;

    const uint32_t row_bytes = (w + 7u) >> 3;
    if (uint64_t{row_bytes} * h > bits_len) return false;
    if (!cirrus_blt_wait_idle(d)) return false;

    write_fg_color(d->io, cpp, fg);
    write_bg_color(d->io, cpp, bg);
    write_dims(d->io, width_bytes, h);
    write_pitches(d->io, dst_pitch, 0u);
    write_dst_addr(d->io, dst_start);
    d->io.gr(kGrBltWriteMask, 0x00u);
    d->io.gr(kGrBltMode, static_cast<uint8_t>(pbits | kBltModeColorExpand | kBltModeMemSysSrc));
    d->io.gr(kGrBltRop, kBltRopSrc);
    d->io.gr(kGrBltModeExt, 0x00u);
    d->io.gr(kGrBltStatus, kBltStatusStart);

    // Stream byte-aligned mono scanlines to the CPU-to-video BitBLT aperture
    for (uint32_t row = 0; row < h; ++row) {
        const uint8_t* src = bits + size_t{row} * row_bytes;
        for (uint32_t b = 0; b < row_bytes; ++b) {
            d->blt_write_byte(d->blt_ctx, src[b]);
        }
    }
    (void)cirrus_blt_wait_idle(d);
    ++d->monos;
    return true;
}

void cirrus_hw_wait_idle(FbDev* self) {
    (void)cirrus_blt_wait_idle(dev_of(self));
}

void cirrus_hw_flush(FbDev* self) {
    (void)cirrus_blt_wait_idle(dev_of(self));
}

void cirrus_2d_init(CirrusDev* d) {
    // Reset BitBLT engine cleanly
    d->io.gr(kGrBltStatus, kBltStatusReset);
    d->io.gr(kGrBltStatus, 0x00u);

    if (!d->blt_write_byte && d->blt_win) {
        d->blt_ctx = d;
        d->blt_write_byte = default_blt_write;
    }

    FbDev& b = d->base;
    b.hw_2d_accel = true;
    b.hw_fill_rect = hw_fill_rect;
    b.hw_blit_2d = hw_blit_2d;
    b.hw_fill_area = hw_fill_area;
    b.hw_copy_area = hw_copy_area;
    if (d->blt_write_byte) b.hw_blit_mono1bpp = hw_blit_mono1bpp;
    b.hw_wait_idle = cirrus_hw_wait_idle;
    b.hw_flush = cirrus_hw_flush;
}

} // namespace fb::cirrus
