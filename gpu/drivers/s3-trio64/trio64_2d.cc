// S3 Trio64 / Vision864 / Vision968 enhanced 2D command engine (MMIO 0x82E8..0xBEE8)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/s3-trio64/trio64.h"

namespace fb::trio64 {

namespace {

constexpr uint32_t kSpinLimit = 2000000u;

void write_color(const Trio64Dev* s, uint32_t reg, uint32_t val) {
    if (s->base.bpp >= 24u) w32(s->mmio, reg, val);
    else w16(s->mmio, reg, static_cast<uint16_t>(val));
}

bool surface_y_base(const Trio64Dev* s, uint32_t vram_off, uint32_t pitch_px, uint32_t& y_base) {
    const uint32_t cpp = s->base.bpp / 8u;
    const uint32_t pitch = pitch_px * cpp;
    if (!pitch || pitch != s->base.pitch || (vram_off % pitch) != 0u) return false;
    y_base = vram_off / pitch;
    return true;
}

} // namespace

bool trio64_wait_fifo(const Trio64Dev* s, uint32_t slots) {
    const uint16_t mask = static_cast<uint16_t>(0x0100u >> (slots > 8u ? 8u : slots));
    for (uint32_t i = 0; i < kSpinLimit; ++i)
        if ((r16(s->mmio, kRegGpStat) & mask) == 0u) return true;
    return false;
}

bool trio64_wait_idle(const Trio64Dev* s) {
    for (uint32_t i = 0; i < kSpinLimit; ++i)
        if ((r16(s->mmio, kRegGpStat) & kGpStatBusy) == 0u) return true;
    return false;
}

void trio64_set_scissor(const Trio64Dev* s, uint32_t x0, uint32_t y0, uint32_t x1, uint32_t y1) {
    if (!trio64_wait_fifo(s, 5u)) return;
    w16(s->mmio, kRegMultiFunc, static_cast<uint16_t>(kMfScissorsT | (y0 & 0x0FFFu)));
    w16(s->mmio, kRegMultiFunc, static_cast<uint16_t>(kMfScissorsL | (x0 & 0x0FFFu)));
    w16(s->mmio, kRegMultiFunc, static_cast<uint16_t>(kMfScissorsB | (y1 & 0x0FFFu)));
    w16(s->mmio, kRegMultiFunc, static_cast<uint16_t>(kMfScissorsR | (x1 & 0x0FFFu)));
    w16(s->mmio, kRegMultiFunc, kMfPixCntl | kMixSelFrgdMix);
}

void trio64_init_2d(Trio64Dev* s) {
    s->base.hw_2d_accel = true;
    s->base.hw_fill_rect = trio64_hw_fill_rect;
    s->base.hw_blit_2d = trio64_hw_blit_2d;
    s->base.hw_blit_mono1bpp = trio64_hw_blit_mono1bpp;
    if (trio64_wait_fifo(s, 4u)) {
        write_color(s, kRegWrtMask, 0xFFFFFFFFu);
        write_color(s, kRegRdMask, 0xFFFFFFFFu);
        w16(s->mmio, kRegMultiFunc, kMfPixCntl | kMixSelFrgdMix);
        w16(s->mmio, kRegMultiFunc, kMfMultMisc2);
    }
}

bool trio64_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                         uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    Trio64Dev* s = dev_of(self);
    uint32_t y_base = 0;
    if (!w || !h || !surface_y_base(s, dst_vram_off, pitch_px, y_base)) return false;
    const uint32_t dy = y_base + y;
    if (x + w > kMaxCoord || dy + h > kMaxCoord) return false;
    if (uint64_t{dy + h} * self->pitch > self->vram_bytes) return false;

    if (!trio64_wait_fifo(s, 8u)) return false;
    write_color(s, kRegWrtMask, 0xFFFFFFFFu);
    w16(s->mmio, kRegMultiFunc, kMfPixCntl | kMixSelFrgdMix);
    w16(s->mmio, kRegFrgdMix, kFssFrgdCol | kMixNew);
    write_color(s, kRegFrgdColor, rgb);
    w16(s->mmio, kRegCurX, static_cast<uint16_t>(x));
    w16(s->mmio, kRegCurY, static_cast<uint16_t>(dy));
    w16(s->mmio, kRegMajAxisCnt, static_cast<uint16_t>(w - 1u));
    w16(s->mmio, kRegMultiFunc, static_cast<uint16_t>(kMfMinAxisPcnt | ((h - 1u) & 0x0FFFu)));
    w16(s->mmio, kRegCmd, kCmdRect | kCmdIncX | kCmdIncY | kCmdDraw | kCmdPlanar | kCmdWrtData);

    ++s->fills;
    return true;
}

bool trio64_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                       uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    Trio64Dev* s = dev_of(self);
    uint32_t dy_base = 0, sy_base = 0;
    if (!w || !h || !surface_y_base(s, dst_vram_off, pitch_px, dy_base) ||
        !surface_y_base(s, src_vram_off, pitch_px, sy_base))
        return false;

    const uint32_t abs_dy = dy_base + dy;
    const uint32_t abs_sy = sy_base + sy;
    if (dx + w > kMaxCoord || abs_dy + h > kMaxCoord || sx + w > kMaxCoord || abs_sy + h > kMaxCoord) return false;
    if (uint64_t{abs_dy + h} * self->pitch > self->vram_bytes ||
        uint64_t{abs_sy + h} * self->pitch > self->vram_bytes)
        return false;

    uint16_t cmd = kCmdBitBlt | kCmdDraw | kCmdPlanar | kCmdWrtData;
    uint32_t x0 = sx, y0 = abs_sy, x1 = dx, y1 = abs_dy;

    // Choose scan direction so overlapping rectangles copy cleanly like memmove
    if (abs_dy > abs_sy) {
        y0 += h - 1u;
        y1 += h - 1u;
    } else {
        cmd |= kCmdIncY;
    }
    if (abs_dy == abs_sy && dx > sx) {
        x0 += w - 1u;
        x1 += w - 1u;
    } else {
        cmd |= kCmdIncX;
    }

    if (!trio64_wait_fifo(s, 8u)) return false;
    write_color(s, kRegWrtMask, 0xFFFFFFFFu);
    w16(s->mmio, kRegMultiFunc, kMfPixCntl | kMixSelFrgdMix);
    w16(s->mmio, kRegFrgdMix, kFssBitBlt | kMixNew);
    w16(s->mmio, kRegCurX, static_cast<uint16_t>(x0));
    w16(s->mmio, kRegCurY, static_cast<uint16_t>(y0));
    w16(s->mmio, kRegDestXDiStp, static_cast<uint16_t>(x1));
    w16(s->mmio, kRegDestYAxStp, static_cast<uint16_t>(y1));
    w16(s->mmio, kRegMajAxisCnt, static_cast<uint16_t>(w - 1u));
    w16(s->mmio, kRegMultiFunc, static_cast<uint16_t>(kMfMinAxisPcnt | ((h - 1u) & 0x0FFFu)));
    w16(s->mmio, kRegCmd, cmd);

    ++s->copies;
    return true;
}

bool trio64_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                             uint32_t fg_rgb, uint32_t bg_rgb, const uint8_t* bits, size_t bits_len) {
    Trio64Dev* s = dev_of(self);
    uint32_t y_base = 0;
    if (!w || !h || !bits || !surface_y_base(s, dst_vram_off, pitch_px, y_base)) return false;
    const uint32_t dy = y_base + y;
    const uint32_t row_bytes = (w + 7u) / 8u;
    if (bits_len < size_t{row_bytes} * h) return false;
    if (x + w > kMaxCoord || dy + h > kMaxCoord) return false;

    if (!trio64_wait_fifo(s, 8u)) return false;
    write_color(s, kRegWrtMask, 0xFFFFFFFFu);
    w16(s->mmio, kRegMultiFunc, kMfPixCntl | kMixSelExpPc);
    w16(s->mmio, kRegFrgdMix, kFssFrgdCol | kMixNew);
    w16(s->mmio, kRegBkgdMix, kBssBkgdCol | kMixNew);
    write_color(s, kRegFrgdColor, fg_rgb);
    write_color(s, kRegBkgdColor, bg_rgb);
    w16(s->mmio, kRegCurX, static_cast<uint16_t>(x));
    w16(s->mmio, kRegCurY, static_cast<uint16_t>(dy));
    w16(s->mmio, kRegMajAxisCnt, static_cast<uint16_t>(w - 1u));
    w16(s->mmio, kRegMultiFunc, static_cast<uint16_t>(kMfMinAxisPcnt | ((h - 1u) & 0x0FFFu)));
    w16(s->mmio, kRegCmd,
        kCmdRect | kCmdBytSeq | kCmd16Bit | kCmdPcData | kCmdIncX | kCmdIncY | kCmdDraw | kCmdPlanar | kCmdWrtData);

    const uint32_t words_per_row = (w + 15u) / 16u;
    for (uint32_t row = 0; row < h; ++row) {
        const uint8_t* p = bits + size_t{row} * row_bytes;
        for (uint32_t wi = 0; wi < words_per_row; ++wi) {
            const uint32_t b0 = wi * 2u;
            const uint8_t hi = (b0 < row_bytes) ? p[b0] : 0u;
            const uint8_t lo = (b0 + 1u < row_bytes) ? p[b0 + 1u] : 0u;
            w16(s->mmio, kRegPixTrans, static_cast<uint16_t>((uint16_t{hi} << 8) | lo));
        }
    }

    if (trio64_wait_fifo(s, 1u)) w16(s->mmio, kRegMultiFunc, kMfPixCntl | kMixSelFrgdMix);
    ++s->monos;
    return true;
}

} // namespace fb::trio64
