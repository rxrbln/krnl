// SGI Newport (NG1): DCBMUX, VC2 cursor & timing, XMAP9 & CMAP palette/modeset
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/sgi-newport/newport.h"

namespace fb::newport {

bool rex_wait_idle(const NewportDev* d) {
    for (uint32_t i = 0; i < kBusyTimeout; ++i)
        if (!(crex_r(d, kCRegStatus) & kStatGBusy)) return true;
    return false;
}

bool dcb_wait_idle(const NewportDev* d) {
    for (uint32_t i = 0; i < kBusyTimeout; ++i)
        if (!(crex_r(d, kCRegStatus) & kStatBBusy)) return true;
    return false;
}

void vc2_set(const NewportDev* d, uint8_t ireg, uint16_t val) {
    (void)dcb_wait_idle(d);
    dcb_set_mode(d, kDcbVc2 | kVc2RegIndex | kDcbW3 | kDcbEnCrsInc | kVc2Protocol);
    dcb_w32(d, (uint32_t{ireg} << 24) | (uint32_t{val} << 8));
}

uint16_t vc2_get(const NewportDev* d, uint8_t ireg) {
    (void)dcb_wait_idle(d);
    dcb_set_mode(d, kDcbVc2 | kVc2RegIndex | kDcbW1 | kDcbEnCrsInc | kVc2Protocol);
    dcb_w32(d, ireg);
    (void)dcb_wait_idle(d);
    dcb_set_mode(d, kDcbVc2 | kVc2RegIReg | kDcbW2 | kDcbEnCrsInc | kVc2Protocol);
    return static_cast<uint16_t>(dcb_r32(d) & 0xFFFFu);
}

void cmap_set_rgb(const NewportDev* d, uint16_t addr, uint8_t r, uint8_t g, uint8_t b) {
    (void)dcb_wait_idle(d);
    dcb_set_mode(d, kDcbCmapAll | kCmapProtocol | kDcbSEndian | kDcbEnCrsInc | kCmapRegAddr | kDcbW2);
    dcb_w32(d, addr);
    (void)dcb_wait_idle(d);
    dcb_set_mode(d, kDcbCmapAll | kCmapProtocol | kCmapRegPBuf | kDcbW3);
    dcb_w32(d, (uint32_t{r} << 24) | (uint32_t{g} << 16) | (uint32_t{b} << 8));
}

void cmap_load_palette(NewportDev* d, uint32_t depth) {
    for (uint16_t i = 0; i < 256u; ++i) {
        const uint32_t c = depth == 8u ? rgb332_palette(i) : (uint32_t{i} * 0x010101u);
        cmap_set_rgb(d, i, static_cast<uint8_t>(c >> 16), static_cast<uint8_t>(c >> 8), static_cast<uint8_t>(c));
    }
    // Cursor palette entries at 0x1F00..0x1F03 (transparent, black, white, accent)
    cmap_set_rgb(d, kCmapCursBase + 0u, 0x00u, 0x00u, 0x00u);
    cmap_set_rgb(d, kCmapCursBase + 1u, 0x00u, 0x00u, 0x00u);
    cmap_set_rgb(d, kCmapCursBase + 2u, 0xFFu, 0xFFu, 0xFFu);
    cmap_set_rgb(d, kCmapCursBase + 3u, 0xFFu, 0xFFu, 0xFFu);
}

namespace {

void xmap9_fifo_wait(const NewportDev* d) {
    dcb_set_mode(d, kDcbXmap0 | kXm9CrsFifoAvail | kDcbW1 | kXm9RProtocol);
    (void)dcb_wait_idle(d);
    for (uint32_t i = 0; i < kBusyTimeout; ++i) {
        if ((dcb_r32(d) & 3u) == kXm9FifoEmpty) break;
    }
}

uint8_t xmap9_read_reg(const NewportDev* d, uint32_t xmap_addr, uint32_t crs) {
    (void)dcb_wait_idle(d);
    dcb_set_mode(d, xmap_addr | kXm9RProtocol | crs | kDcbW1);
    return static_cast<uint8_t>(dcb_r32(d) & 0xFFu);
}

void xmap9_write_reg(const NewportDev* d, uint32_t xmap_addr, uint32_t crs, uint8_t val) {
    (void)dcb_wait_idle(d);
    dcb_set_mode(d, xmap_addr | kXm9WProtocol | crs | kDcbW1);
    dcb_w32(d, val);
}

} // namespace

void xmap9_set_mode(const NewportDev* d, uint32_t modereg, uint32_t data24) {
    xmap9_fifo_wait(d);
    dcb_set_mode(d, kDcbXmapAll | kXm9CrsModeRegData | kDcbW4 | kXm9WProtocol);
    dcb_w32(d, (modereg << 24) | (data24 & 0xFFFFFFu));
}

void xmap9_configure(NewportDev* d, uint32_t depth) {
    // Disable popup plane on both XMAP9 chips and configure bitplane depth
    uint8_t cfg0 = static_cast<uint8_t>(xmap9_read_reg(d, kDcbXmap0, kXm9CrsConfig) & ~kXm9CfgPupMode);
    uint8_t cfg1 = static_cast<uint8_t>(xmap9_read_reg(d, kDcbXmap1, kXm9CrsConfig) & ~kXm9CfgPupMode);
    if (d->bitplanes == 8u) {
        cfg0 |= kXm9Cfg8BitPlanes;
        cfg1 |= kXm9Cfg8BitPlanes;
    } else {
        cfg0 &= static_cast<uint8_t>(~kXm9Cfg8BitPlanes);
        cfg1 &= static_cast<uint8_t>(~kXm9Cfg8BitPlanes);
    }
    xmap9_write_reg(d, kDcbXmap0, kXm9CrsConfig, cfg0);
    xmap9_write_reg(d, kDcbXmap1, kXm9CrsConfig, cfg1);

    // Point cursor CMAP MSB to kCmapCursBase >> 5
    xmap9_write_reg(d, kDcbXmapAll, kXm9CrsCursCmapMsb, static_cast<uint8_t>(kCmapCursBase >> 5));

    // Program XMAP9 mode register 0 (DID 0 = default framebuffer window)
    const uint32_t mode24 = (depth == 32u && d->bitplanes == 24u) ? kXm9ModeRgb24 : kXm9ModeCi8;
    xmap9_set_mode(d, 0u, mode24);
}

void newport_read_revisions(NewportDev* d) {
    d->rex3_rev = crex_r(d, kCRegStatus) & kStatVersMask;

    (void)dcb_wait_idle(d);
    dcb_set_mode(d, kDcbCmap0 | kCmapProtocol | kCmapRegRReg | kDcbW1);
    const uint8_t c0 = static_cast<uint8_t>(dcb_r32(d) & 0xFFu);
    d->cmap_rev = c0 & 7u;
    d->board_rev = (c0 >> 4) & 7u;
    d->bitplanes = ((d->board_rev > 1u) && (c0 & 0x80u)) ? 8u : 24u;

    (void)dcb_wait_idle(d);
    dcb_set_mode(d, kDcbCmap1 | kCmapProtocol | kCmapRegRReg | kDcbW1);
    const uint8_t c1 = static_cast<uint8_t>(dcb_r32(d) & 0xFFu);
    if ((c1 & 7u) < d->cmap_rev) d->cmap_rev = c1 & 7u;

    d->vc2_rev = (vc2_get(d, kVc2IRegConfig) >> 5) & 7u;
    d->xmap9_rev = xmap9_read_reg(d, kDcbXmap0, kXm9CrsRevision) & 7u;

    (void)dcb_wait_idle(d);
    dcb_set_mode(d, kDcbBt445 | kBt445Protocol | kBt445CrsAddr | kDcbW1);
    dcb_w32(d, kBt445RevReg);
    (void)dcb_wait_idle(d);
    dcb_set_mode(d, kDcbBt445 | kBt445Protocol | kBt445CrsRevision | kDcbW1);
    const uint8_t bt = static_cast<uint8_t>(dcb_r32(d) & 0xFFu);
    d->bt445_rev = (bt >= 0xA0u) ? static_cast<uint32_t>((bt >> 4) - 0x0Au) : 0u;

    d->xcurs_corr = (d->board_rev == 3u) ? 21 : 29;
}

void newport_read_screensize(NewportDev* d) {
    uint16_t linetable[128]{};
    const uint16_t ventry = vc2_get(d, kVc2IRegVEntry);
    vc2_set(d, kVc2IRegRAddr, ventry);
    dcb_set_mode(d, kDcbVc2 | kVc2RegRam | kDcbW2 | kVc2Protocol);
    for (uint32_t i = 0; i < 128u; ++i) {
        (void)dcb_wait_idle(d);
        linetable[i] = static_cast<uint16_t>(dcb_r32(d) & 0xFFFFu);
    }

    uint32_t xsize = 0, ysize = 0;
    for (uint32_t i = 0; i + 1u < 128u && linetable[i + 1u]; i += 2u) {
        uint32_t cols = 0;
        vc2_set(d, kVc2IRegRAddr, linetable[i]);
        dcb_set_mode(d, kDcbVc2 | kVc2RegRam | kDcbW2 | kVc2Protocol);
        uint32_t guard = 0;
        uint16_t treg = 0;
        do {
            (void)dcb_wait_idle(d);
            treg = static_cast<uint16_t>(dcb_r32(d) & 0xFFFFu);
            if ((treg & 1u) == 0u) cols += (treg >> 7) & 0xFEu;
            if ((treg & 0x80u) == 0u) {
                (void)dcb_wait_idle(d);
                treg = static_cast<uint16_t>(dcb_r32(d) & 0xFFFFu);
            }
        } while ((treg & 0x8000u) == 0u && ++guard < 64u);
        if (cols) {
            if (cols > xsize) xsize = cols;
            ysize += linetable[i + 1u];
        }
    }

    if (xsize >= 640u && xsize <= 1600u && ysize >= 480u && ysize <= 1280u) {
        d->nat_width = xsize;
        d->nat_height = ysize;
    } else {
        d->nat_width = 1280u;
        d->nat_height = 1024u;
    }
}

void newport_init_display(NewportDev* d) {
    (void)rex_wait_idle(d);
    const uint16_t ctrl = vc2_get(d, kVc2IRegControl);
    vc2_set(d, kVc2IRegControl, static_cast<uint16_t>((ctrl | kVc2CtrlEVideo | kVc2CtrlEDisp) & ~kVc2CtrlECurs));

    d->topscan = 0;
    crex_set(d, kCRegTopScan, 0x3FFu);
    crex_set(d, kCRegXYWin, (4096u << 16) | 4096u);
    crex_set(d, kCRegClipMode, kClipModeDefault);
}

bool newport_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth) {
    NewportDev* d = dev_of(self);
    if (!(self->depths & depth_bit(depth))) return false;
    if (width != d->nat_width || height != d->nat_height) return false;
    if (depth == 32u && d->bitplanes < 24u) return false;

    const uint32_t cpp = depth_bpp(depth) / 8u;
    const uint32_t pitch = width * cpp;
    if (size_t{pitch} * height > self->vram_bytes) return false;

    (void)rex_wait_idle(d);
    xmap9_configure(d, depth);
    cmap_load_palette(d, depth);

    self->width = width;
    self->height = height;
    self->pitch = pitch;
    self->fb_bytes = size_t{pitch} * height;
    (void)self->set_depth(depth);

    // Clear framebuffer through REX3
    (void)newport_hw_fill_rect(self, 0u, width, 0u, 0u, width, height, 0u);
    return true;
}

bool newport_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    NewportDev* d = dev_of(self);
    if (!argb64x64) return false;
    d->curs_hot_x = static_cast<int32_t>(hot_x < 64u ? hot_x : 0u);
    d->curs_hot_y = static_cast<int32_t>(hot_y < 64u ? hot_y : 0u);

    // VC2 64x64 2-plane cursor glyph in VC2 RAM at CENTRY:
    // Plane 0 (256 u16 words = 64 rows * 4 u16): glyph/color bit (1=white/fg, 0=black/bg)
    // Plane 1 (256 u16 words = 64 rows * 4 u16): mask/enable bit (1=visible, 0=transparent)
    uint16_t plane0[256]{};
    uint16_t plane1[256]{};
    for (uint32_t y = 0; y < 64u; ++y) {
        for (uint32_t w = 0; w < 4u; ++w) {
            uint16_t p0 = 0, p1 = 0;
            for (uint32_t b = 0; b < 16u; ++b) {
                const uint32_t px = argb64x64[y * 64u + w * 16u + b];
                const uint32_t a = (px >> 24) & 0xFFu;
                if (a >= 0x80u) {
                    const uint32_t r = (px >> 16) & 0xFFu;
                    const uint32_t g = (px >> 8) & 0xFFu;
                    const uint32_t bl = px & 0xFFu;
                    const uint32_t luma = (r * 3u + g * 6u + bl) / 10u;
                    p1 |= static_cast<uint16_t>(0x8000u >> b);
                    if (luma >= 0x80u) p0 |= static_cast<uint16_t>(0x8000u >> b);
                }
            }
            plane0[y * 4u + w] = p0;
            plane1[y * 4u + w] = p1;
        }
    }

    const uint16_t centry = vc2_get(d, kVc2IRegCEntry);
    vc2_set(d, kVc2IRegRAddr, centry);
    dcb_set_mode(d, kDcbVc2 | kVc2RegRam | kDcbW2 | kVc2Protocol);
    for (uint32_t i = 0; i < 256u; ++i) {
        (void)dcb_wait_idle(d);
        dcb_w32(d, plane0[i]);
    }
    for (uint32_t i = 0; i < 256u; ++i) {
        (void)dcb_wait_idle(d);
        dcb_w32(d, plane1[i]);
    }

    const uint16_t ctrl = vc2_get(d, kVc2IRegControl);
    vc2_set(d, kVc2IRegControl, static_cast<uint16_t>(ctrl | kVc2CtrlECG64));
    return true;
}

bool newport_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    NewportDev* d = dev_of(self);
    uint16_t ctrl = vc2_get(d, kVc2IRegControl);
    if (!visible) {
        vc2_set(d, kVc2IRegControl, static_cast<uint16_t>(ctrl & ~kVc2CtrlECurs));
        return true;
    }
    const int32_t cx = x - d->curs_hot_x + d->xcurs_corr;
    const int32_t cy = y - d->curs_hot_y + 31;
    vc2_set(d, kVc2IRegCursX, static_cast<uint16_t>(cx < 0 ? 0 : cx));
    vc2_set(d, kVc2IRegCursY, static_cast<uint16_t>(cy < 0 ? 0 : cy));
    vc2_set(d, kVc2IRegControl, static_cast<uint16_t>(ctrl | kVc2CtrlECurs | kVc2CtrlECG64));
    return true;
}

} // namespace fb::newport
