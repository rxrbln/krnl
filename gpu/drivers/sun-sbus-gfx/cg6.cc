// Sun SBus cg6 / GX / GXplus / TurboGX accelerated 2D framebuffer driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/sun-sbus-gfx/sbus_gfx.h"

#include "common/klog.h"

namespace fb::sun_sbus {

Cg6Dev g_cg6;

namespace {

inline Cg6Dev* cg6_of(FbDev* self) { return reinterpret_cast<Cg6Dev*>(self); }

bool fbc_sync(const Cg6Dev* d) {
    for (uint32_t i = 0; i < kSyncLimit; ++i)
        if (!(r32(d->fbc, kFbcStatus) & kFbcStatBusy)) return true;
    return false;
}

void fbc_set_color8_mode(const Cg6Dev* d) {
    (void)fbc_sync(d);
    uint32_t mode = r32(d->fbc, kFbcMode);
    (void)fbc_sync(d);
    mode &= ~(kFbcBlitMask | kFbcModeMask | kFbcDrawMask | kFbcBWrite0Msk |
              kFbcBWrite1Msk | kFbcBReadMask | kFbcBDispMask);
    mode |= (kFbcBlitSrc | kFbcModeColor8 | kFbcDrawRender | kFbcBWrite0En |
             kFbcBWrite1Dis | kFbcBRead0 | kFbcBDisp0);
    w32(d->fbc, kFbcMode, mode);
}

void cg6_chip_init(Cg6Dev* d) {
    // Zero TEC transform/clip registers
    w32(d->tec, kTecMatrix, 0u);
    w32(d->tec, kTecClip, 0u);
    w32(d->tec, kTecVdc, 0u);

    // Initialize FHC (reset & resolution encoding)
    const uint32_t fhc = r32(d->fhc, 0u);
    d->rev = (fhc >> kFhcRevShift) & 0xFu;
    uint32_t conf = (fhc & kFhcResMask) | kFhcCpuSparc;
    if (d->rev < 5u) conf |= kFhcFropDis;
    w32(d->fhc, 0u, conf);

    fbc_set_color8_mode(d);
    w32(d->fbc, kFbcClip, 0u);
    w32(d->fbc, kFbcOffX, 0u);
    w32(d->fbc, kFbcOffY, 0u);
    w32(d->fbc, kFbcClipMinX, 0u);
    w32(d->fbc, kFbcClipMinY, 0u);
    w32(d->fbc, kFbcClipMaxX, d->base.width - 1u);
    w32(d->fbc, kFbcClipMaxY, d->base.height - 1u);

    // Unblank video and hide cursor initially
    const uint32_t misc = r32(d->thc, kThcMisc);
    w32(d->thc, kThcMisc, misc | kThcMiscVideo);
    w32(d->thc, kThcCursXy, kThcCursOff);
}

bool cg6_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                   uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    Cg6Dev* d = cg6_of(self);
    if (dst_vram_off != 0u || pitch_px != self->width) return false;
    if (!w || !h || x + w > self->width || y + h > self->height) return false;
    if (!fbc_sync(d)) return false;

    w32(d->fbc, kFbcFg, rgb & 0xFFu);
    w32(d->fbc, kFbcPixelM, 0xFFFFFFFFu);
    w32(d->fbc, kFbcAlu, kFbcAluFill);
    w32(d->fbc, kFbcStatus, 0u);
    w32(d->fbc, kFbcClip, 0u);
    w32(d->fbc, kFbcPm, 0xFFFFFFFFu);
    w32(d->fbc, kFbcARectY, y);
    w32(d->fbc, kFbcARectX, x);
    w32(d->fbc, kFbcARectY, y + h - 1u);
    w32(d->fbc, kFbcARectX, x + w - 1u);

    for (uint32_t i = 0; i < kSyncLimit; ++i) {
        const uint32_t st = r32(d->fbc, kFbcDraw);
        if (!((st & kFbcStatErr) && (st & kFbcStatFull))) break;
    }
    ++d->fills;
    return true;
}

bool cg6_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                 uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h) {
    Cg6Dev* d = cg6_of(self);
    if (dst_vram_off != 0u || src_vram_off != 0u || pitch_px != self->width) return false;
    if (!w || !h || dx + w > self->width || dy + h > self->height || sx + w > self->width || sy + h > self->height)
        return false;
    if (!fbc_sync(d)) return false;

    w32(d->fbc, kFbcFg, 0xFFu);
    w32(d->fbc, kFbcBg, 0x00u);
    w32(d->fbc, kFbcPixelM, 0xFFFFFFFFu);
    w32(d->fbc, kFbcAlu, kFbcAluCopy);
    w32(d->fbc, kFbcStatus, 0u);
    w32(d->fbc, kFbcClip, 0u);
    w32(d->fbc, kFbcPm, 0xFFFFFFFFu);

    w32(d->fbc, kFbcY0, sy);
    w32(d->fbc, kFbcX0, sx);
    w32(d->fbc, kFbcY1, sy + h - 1u);
    w32(d->fbc, kFbcX1, sx + w - 1u);
    w32(d->fbc, kFbcY2, dy);
    w32(d->fbc, kFbcX2, dx);
    w32(d->fbc, kFbcY3, dy + h - 1u);
    w32(d->fbc, kFbcX3, dx + w - 1u);

    for (uint32_t i = 0; i < kSyncLimit; ++i) {
        const uint32_t st = r32(d->fbc, kFbcBlit);
        if (!((st & kFbcStatErr) && (st & kFbcStatFull))) break;
    }
    ++d->copies;
    return true;
}

bool cg6_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                       uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                       uint32_t fg_rgb, uint32_t bg_rgb, const uint8_t* bits, size_t bits_len) {
    Cg6Dev* d = cg6_of(self);
    if (dst_vram_off != 0u || pitch_px != self->width || !bits) return false;
    if (!w || !h || x + w > self->width || y + h > self->height) return false;
    const uint32_t row_bytes = (w + 7u) / 8u;
    if (bits_len < size_t{row_bytes} * h) return false;
    if (!fbc_sync(d)) return false;

    w32(d->fbc, kFbcFg, fg_rgb & 0xFFu);
    w32(d->fbc, kFbcBg, bg_rgb & 0xFFu);
    w32(d->fbc, kFbcMode, kFbcBlitNoSrc | kFbcModeColor1);
    w32(d->fbc, kFbcAlu, kFbcAluFont);
    w32(d->fbc, kFbcPixelM, 0xFFFFFFFFu);
    w32(d->fbc, kFbcStatus, 0u);
    w32(d->fbc, kFbcClip, 0u);
    w32(d->fbc, kFbcPm, 0xFFu);
    w32(d->fbc, kFbcIncX, 32u);
    w32(d->fbc, kFbcIncY, 0u);

    for (uint32_t row = 0; row < h; ++row) {
        const uint8_t* p = bits + size_t{row} * row_bytes;
        uint32_t cx = x;
        uint32_t rem = w;
        while (rem >= 32u) {
            w32(d->fbc, kFbcY0, y + row);
            w32(d->fbc, kFbcX0, cx);
            w32(d->fbc, kFbcX1, cx + 31u);
            const uint32_t word = (uint32_t{p[0]} << 24) | (uint32_t{p[1]} << 16) |
                                  (uint32_t{p[2]} << 8) | uint32_t{p[3]};
            w32(d->fbc, kFbcFont, word);
            p += 4;
            cx += 32u;
            rem -= 32u;
        }
        if (rem > 0u) {
            w32(d->fbc, kFbcY0, y + row);
            w32(d->fbc, kFbcX0, cx);
            w32(d->fbc, kFbcX1, cx + rem - 1u);
            uint32_t word = uint32_t{p[0]} << 24;
            if (rem > 8u) word |= uint32_t{p[1]} << 16;
            if (rem > 16u) word |= uint32_t{p[2]} << 8;
            if (rem > 24u) word |= uint32_t{p[3]};
            w32(d->fbc, kFbcFont, word);
        }
    }

    fbc_set_color8_mode(d);
    ++d->monos;
    return true;
}

bool cg6_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    Cg6Dev* d = cg6_of(self);
    return thc_cursor_set(d->thc, argb64x64, hot_x, hot_y, d->hot_x, d->hot_y);
}

bool cg6_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    Cg6Dev* d = cg6_of(self);
    return thc_cursor_move(d->thc, x, y, d->hot_x, d->hot_y, visible);
}

void cg6_wait_idle(FbDev* self) { (void)fbc_sync(cg6_of(self)); }
void cg6_flush(FbDev* self) { (void)fbc_sync(cg6_of(self)); }

void cg6_stop(FbDev* self) {
    Cg6Dev* d = cg6_of(self);
    (void)fbc_sync(d);
    w32(d->thc, kThcCursXy, kThcCursOff);
}

void cg6_status(FbDev* self, gpu::Vec<char>& out) {
    const Cg6Dev* d = cg6_of(self);
    auto put = [&](const char* s) { while (*s) (void)out.push(*s++); };
    auto num = [&](uint64_t v) {
        char b[24];
        int n = 0;
        do b[n++] = static_cast<char>('0' + v % 10u), v /= 10u;
        while (v);
        while (n) (void)out.push(b[--n]);
    };
    put(" rev="), num(d->rev);
    put(" fills="), num(d->fills);
    put(" copies="), num(d->copies);
    put(" monos="), num(d->monos);
}

void decode_fhc_resolution(uintptr_t fhc, uint32_t& w, uint32_t& h) {
    switch (r32(fhc, 0u) & kFhcResMask) {
    case kFhcRes1024: w = 1024u; h = 768u; break;
    case kFhcRes1280: w = 1280u; h = 1024u; break;
    case kFhcRes1600: w = 1600u; h = 1280u; break;
    case kFhcRes1152:
    default: w = 1152u; h = 900u; break;
    }
}

} // namespace

FbDev* attach_cg6(abi::IoRing* ring, uintptr_t bt, uintptr_t fhc, uintptr_t thc, uintptr_t fbc, uintptr_t tec,
                  volatile uint32_t* ram, size_t ram_bytes, uint32_t width, uint32_t height) {
    Cg6Dev* d = &g_cg6;
    *d = Cg6Dev{};
    d->ring = ring;
    d->bt = bt;
    d->fhc = fhc;
    d->thc = thc;
    d->fbc = fbc;
    d->tec = tec;

    if (!width || !height) decode_fhc_resolution(fhc, width, height);
    if (size_t{width} * height > ram_bytes) return nullptr;

    FbDev& b = d->base;
    b.name = "sun-cg6";
    b.hw_present = true;
    b.hw_2d_accel = true;
    b.hw_cursor = true;
    b.width = width;
    b.height = height;
    b.pitch = width;
    b.fb_bytes = size_t{width} * height;
    b.vram_bytes = ram_bytes;
    b.depths = kDepth8;
    (void)b.set_depth(8u);
    b.pixels = ram;

    bt458_init(bt);
    bt458_load_palette(bt, true);
    cg6_chip_init(d);

    b.hw_info = (d->rev >= 11u) ? "Sun TurboGX (cg6)" : "Sun GX (cg6)";
    b.hw_fill_rect = cg6_fill_rect;
    b.hw_blit_2d = cg6_blit_2d;
    b.hw_blit_mono1bpp = cg6_blit_mono1bpp;
    b.hw_cursor_set = cg6_cursor_set;
    b.hw_cursor_move = cg6_cursor_move;
    b.hw_wait_idle = cg6_wait_idle;
    b.hw_flush = cg6_flush;
    b.hw_stop = cg6_stop;
    b.hw_status = cg6_status;

    if (ring) {
        usr::KlogLine(*ring).s("[sun-cg6] ").s(b.hw_info).s(" rev ").u(d->rev).s(" ")
            .u(width).s("x").u(height).s("x8");
    }
    return &b;
}

} // namespace fb::sun_sbus

namespace fb {

FbDev* probe_sun_cg6(abi::IoRing& ring, const abi::PlatformDevInfo& dev) {
    using namespace sun_sbus;
    if (dev.kind != abi::kPlatformSunCg6 || !dev.mmio_va || dev.mmio_size < kCg6MinSize) return nullptr;
    const uintptr_t base = static_cast<uintptr_t>(dev.mmio_va);
    const size_t ram_bytes = dev.mmio_size - kCg6RamOff;
    return attach_cg6(&ring, base + kCg6BtOff, base + kCg6FhcOff, base + kCg6ThcOff,
                      base + kCg6FbcOff, base + kCg6TecOff,
                      reinterpret_cast<volatile uint32_t*>(base + kCg6RamOff), ram_bytes, 0u, 0u);
}

} // namespace fb
