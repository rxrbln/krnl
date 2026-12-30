// ATI Mach32 (68800AX) 8514/A-compatible 2D accelerator (solid fill, BitBLT, 1bpp color-expand)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/ati-mach32/mach32.h"

namespace fb::mach32 {

namespace {

constexpr uint32_t kSpinLimit = 2000000u;

bool set_ge_surface(const Mach32Dev* m, uint32_t vram_off, uint32_t pitch_px) {
    if ((vram_off & 3u) != 0u || !pitch_px || (pitch_px & 7u) != 0u) return false;
    const uint32_t q = vram_off >> 2;
    if (!mach32_wait_fifo(m, 3u)) return false;
    m->io.w16(kRegGeOffsetLo, static_cast<uint16_t>(q & 0xFFFFu));
    m->io.w16(kRegGeOffsetHi, static_cast<uint16_t>((q >> 16) & 0x000Fu));
    m->io.w16(kRegGePitch, static_cast<uint16_t>(pitch_px / 8u));
    return true;
}

} // namespace

bool mach32_wait_fifo(const Mach32Dev* m, uint32_t slots) {
    const uint16_t mask = static_cast<uint16_t>(0x0100u >> (slots > 8u ? 8u : slots));
    for (uint32_t i = 0; i < kSpinLimit; ++i)
        if ((m->io.r16(kRegGeStat) & mask) == 0u) return true;
    return false;
}

bool mach32_wait_idle(const Mach32Dev* m) {
    for (uint32_t i = 0; i < kSpinLimit; ++i)
        if ((m->io.r16(kRegGeStat) & kGeStatBusy) == 0u) return true;
    return false;
}

void mach32_set_scissor(const Mach32Dev* m, uint32_t x0, uint32_t y0, uint32_t x1, uint32_t y1) {
    if (!mach32_wait_fifo(m, 5u)) return;
    m->io.w16(kRegMultiFunc, static_cast<uint16_t>(kMfScissorsT | (y0 & 0x0FFFu)));
    m->io.w16(kRegMultiFunc, static_cast<uint16_t>(kMfScissorsL | (x0 & 0x0FFFu)));
    m->io.w16(kRegMultiFunc, static_cast<uint16_t>(kMfScissorsB | (y1 & 0x0FFFu)));
    m->io.w16(kRegMultiFunc, static_cast<uint16_t>(kMfScissorsR | (x1 & 0x0FFFu)));
    m->io.w16(kRegMultiFunc, kMfPixCntl | kPixCntlFrgdMix);
}

void mach32_init_2d(Mach32Dev* m) {
    m->base.hw_2d_accel = true;
    m->base.hw_fill_rect = mach32_hw_fill_rect;
    m->base.hw_blit_2d = mach32_hw_blit_2d;
    m->base.hw_blit_mono1bpp = mach32_hw_blit_mono1bpp;
    if (mach32_wait_fifo(m, 3u)) {
        m->io.w16(kRegWrtMask, 0xFFFFu);
        m->io.w16(kRegRdMask, 0xFFFFu);
        m->io.w16(kRegMultiFunc, kMfPixCntl | kPixCntlFrgdMix);
    }
}

bool mach32_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                         uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    Mach32Dev* m = dev_of(self);
    if (!w || !h || x + w > kMaxCoord || y + h > kMaxCoord) return false;
    const uint32_t cpp = self->bpp / 8u;
    if (cpp > 2u) return false; // 8514/A 16-bit color register natively accelerates 8/15/16 bpp
    const uint32_t pitch = pitch_px * cpp;
    if (uint64_t{dst_vram_off} + uint64_t{y + h} * pitch > self->vram_bytes) return false;
    if (!set_ge_surface(m, dst_vram_off, pitch_px)) return false;
    if (!mach32_wait_fifo(m, 8u)) return false;

    m->io.w16(kRegWrtMask, 0xFFFFu);
    m->io.w16(kRegMultiFunc, kMfPixCntl | kPixCntlFrgdMix);
    m->io.w16(kRegFrgdMix, kMixFrgdCol);
    m->io.w16(kRegFrgdColor, static_cast<uint16_t>(rgb));
    m->io.w16(kRegCurX, static_cast<uint16_t>(x));
    m->io.w16(kRegCurY, static_cast<uint16_t>(y));
    m->io.w16(kRegMajAxisPcnt, static_cast<uint16_t>(w - 1u));
    m->io.w16(kRegMultiFunc, static_cast<uint16_t>(kMfMinAxisPcnt | ((h - 1u) & 0x0FFFu)));
    m->io.w16(kRegCmd, kCmdRect | kCmdIncX | kCmdIncY | kCmdDraw | kCmdPlanar | kCmdWrtData);

    ++m->fills;
    return true;
}

bool mach32_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                       uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    Mach32Dev* m = dev_of(self);
    if (!w || !h) return false;
    const uint32_t cpp = self->bpp / 8u;
    if (cpp > 2u) return false;
    const uint32_t pitch = pitch_px * cpp;
    if (!pitch || (pitch_px & 7u) != 0u) return false;

    // Express src/dst relative to a common GE_OFFSET (0 when different surfaces are row-aligned)
    uint32_t base_off = 0, abs_dy = dy, abs_sy = sy;
    if (dst_vram_off == src_vram_off) {
        base_off = dst_vram_off;
    } else if ((dst_vram_off % pitch) == 0u && (src_vram_off % pitch) == 0u) {
        base_off = 0u;
        abs_dy += dst_vram_off / pitch;
        abs_sy += src_vram_off / pitch;
    } else {
        return false;
    }

    if (dx + w > kMaxCoord || abs_dy + h > kMaxCoord || sx + w > kMaxCoord || abs_sy + h > kMaxCoord) return false;
    if (uint64_t{base_off} + uint64_t{abs_dy + h} * pitch > self->vram_bytes ||
        uint64_t{base_off} + uint64_t{abs_sy + h} * pitch > self->vram_bytes)
        return false;
    if (!set_ge_surface(m, base_off, pitch_px)) return false;

    uint16_t cmd = kCmdBitBlt | kCmdDraw | kCmdPlanar | kCmdWrtData;
    uint32_t x0 = sx, y0 = abs_sy, x1 = dx, y1 = abs_dy;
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

    if (!mach32_wait_fifo(m, 8u)) return false;
    m->io.w16(kRegWrtMask, 0xFFFFu);
    m->io.w16(kRegMultiFunc, kMfPixCntl | kPixCntlFrgdMix);
    m->io.w16(kRegFrgdMix, kMixBitBlt);
    m->io.w16(kRegCurX, static_cast<uint16_t>(x0));
    m->io.w16(kRegCurY, static_cast<uint16_t>(y0));
    m->io.w16(kRegDestXDiStp, static_cast<uint16_t>(x1));
    m->io.w16(kRegDestYAxStp, static_cast<uint16_t>(y1));
    m->io.w16(kRegMajAxisPcnt, static_cast<uint16_t>(w - 1u));
    m->io.w16(kRegMultiFunc, static_cast<uint16_t>(kMfMinAxisPcnt | ((h - 1u) & 0x0FFFu)));
    m->io.w16(kRegCmd, cmd);

    ++m->copies;
    return true;
}

bool mach32_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                             uint32_t fg_rgb, uint32_t bg_rgb, const uint8_t* bits, size_t bits_len) {
    Mach32Dev* m = dev_of(self);
    if (!w || !h || !bits) return false;
    const uint32_t cpp = self->bpp / 8u;
    if (cpp > 2u) return false;
    const uint32_t row_bytes = (w + 7u) / 8u;
    if (bits_len < size_t{row_bytes} * h) return false;
    if (x + w > kMaxCoord || y + h > kMaxCoord) return false;
    if (!set_ge_surface(m, dst_vram_off, pitch_px)) return false;
    if (!mach32_wait_fifo(m, 8u)) return false;

    m->io.w16(kRegWrtMask, 0xFFFFu);
    m->io.w16(kRegMultiFunc, kMfPixCntl | kPixCntlExpPc);
    m->io.w16(kRegFrgdMix, kMixFrgdCol);
    m->io.w16(kRegBkgdMix, kMixBkgdCol);
    m->io.w16(kRegFrgdColor, static_cast<uint16_t>(fg_rgb));
    m->io.w16(kRegBkgdColor, static_cast<uint16_t>(bg_rgb));
    m->io.w16(kRegCurX, static_cast<uint16_t>(x));
    m->io.w16(kRegCurY, static_cast<uint16_t>(y));
    m->io.w16(kRegMajAxisPcnt, static_cast<uint16_t>(w - 1u));
    m->io.w16(kRegMultiFunc, static_cast<uint16_t>(kMfMinAxisPcnt | ((h - 1u) & 0x0FFFu)));
    m->io.w16(kRegCmd,
              kCmdRect | kCmdBytSeq | kCmd16Bit | kCmdPcData | kCmdIncX | kCmdIncY | kCmdDraw | kCmdPlanar | kCmdWrtData);

    const uint32_t words_per_row = (w + 15u) / 16u;
    for (uint32_t row = 0; row < h; ++row) {
        const uint8_t* p = bits + size_t{row} * row_bytes;
        for (uint32_t wi = 0; wi < words_per_row; ++wi) {
            const uint32_t b0 = wi * 2u;
            const uint8_t hi = (b0 < row_bytes) ? p[b0] : 0u;
            const uint8_t lo = (b0 + 1u < row_bytes) ? p[b0 + 1u] : 0u;
            m->io.w16(kRegPixTrans, static_cast<uint16_t>((uint16_t{hi} << 8) | lo));
        }
    }

    if (mach32_wait_fifo(m, 1u)) m->io.w16(kRegMultiFunc, kMfPixCntl | kPixCntlFrgdMix);
    ++m->monos;
    return true;
}

} // namespace fb::mach32
