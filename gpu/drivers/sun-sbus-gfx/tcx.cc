// Sun SBus TCX (S24) 8-bit + 24-bit CPlane framebuffer driver with Bt458 palette and THC cursor
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/sun-sbus-gfx/sbus_gfx.h"

#include "common/klog.h"

namespace fb::sun_sbus {

TcxDev g_tcx;

namespace {

inline TcxDev* tcx_of(FbDev* self) { return reinterpret_cast<TcxDev*>(self); }

void tcx_set_cplane_mode(const TcxDev* d, uint32_t mode_bits) {
    if (d->lowdepth || !d->cplane) return;
    const size_t count = size_t{d->nat_width} * d->nat_height;
    for (size_t i = 0; i < count; ++i) {
        const uint32_t cur = r32(d->cplane, static_cast<uint32_t>(i * 4u));
        w32(d->cplane, static_cast<uint32_t>(i * 4u), (cur & 0x00FFFFFFu) | mode_bits);
    }
}

bool tcx_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth) {
    TcxDev* d = tcx_of(self);
    if (!(self->depths & depth_bit(depth))) return false;
    if (width != d->nat_width || height != d->nat_height) return false;

    if (depth == 32u) {
        if (d->lowdepth || !d->dfb24 || !d->cplane) return false;
        const size_t need = size_t{width} * height * 4u;
        if (need > d->dfb24_bytes) return false;
        tcx_set_cplane_mode(d, kTcxCPlane24Bit);
        bt458_load_palette(d->bt, false);
        self->width = width;
        self->height = height;
        self->pitch = width * 4u;
        self->fb_bytes = need;
        self->vram_bytes = d->dfb24_bytes;
        self->pixels = reinterpret_cast<volatile uint32_t*>(d->dfb24);
        (void)self->set_format(abi::Fmt2d::kXbgr8888);
        return true;
    }

    if (depth == 8u) {
        const size_t need = size_t{width} * height;
        if (!d->dfb8 || need > d->dfb8_bytes) return false;
        tcx_set_cplane_mode(d, kTcxCPlane8Bit);
        bt458_load_palette(d->bt, true);
        self->width = width;
        self->height = height;
        self->pitch = width;
        self->fb_bytes = need;
        self->vram_bytes = d->dfb8_bytes;
        self->pixels = reinterpret_cast<volatile uint32_t*>(d->dfb8);
        (void)self->set_format(abi::Fmt2d::kRgb332);
        return true;
    }

    return false;
}

bool tcx_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    TcxDev* d = tcx_of(self);
    return thc_cursor_set(d->thc, argb64x64, hot_x, hot_y, d->hot_x, d->hot_y);
}

bool tcx_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    TcxDev* d = tcx_of(self);
    return thc_cursor_move(d->thc, x, y, d->hot_x, d->hot_y, visible);
}

void tcx_stop(FbDev* self) {
    TcxDev* d = tcx_of(self);
    w32(d->thc, kThcCursXy, kThcCursOff);
}

void tcx_status(FbDev* self, gpu::Vec<char>& out) {
    const TcxDev* d = tcx_of(self);
    auto put = [&](const char* s) { while (*s) (void)out.push(*s++); };
    put(d->lowdepth ? " depth=8-bit" : " depth=24-bit");
}

} // namespace

FbDev* attach_tcx(abi::IoRing* ring, uintptr_t bt, uintptr_t thc, uintptr_t tec,
                  uintptr_t dfb8, size_t dfb8_bytes, uintptr_t dfb24, size_t dfb24_bytes,
                  uintptr_t cplane, uint32_t width, uint32_t height, bool lowdepth) {
    if (!bt || !thc || !dfb8) return nullptr;
    if (!width || !height) width = 1024u, height = 768u;

    TcxDev* d = &g_tcx;
    *d = TcxDev{};
    d->ring = ring;
    d->bt = bt;
    d->thc = thc;
    d->tec = tec;
    d->dfb8 = dfb8;
    d->dfb24 = dfb24;
    d->cplane = cplane;
    d->dfb8_bytes = dfb8_bytes;
    d->dfb24_bytes = dfb24_bytes;
    d->nat_width = width;
    d->nat_height = height;
    d->lowdepth = lowdepth || !dfb24 || !cplane;

    // Initialize Bt458 RAMDAC and unblank THC video
    bt458_init(bt);
    if (tec) {
        w32(tec, kTecMatrix, 0u);
        w32(tec, kTecClip, 0u);
        w32(tec, kTecVdc, 0u);
    }
    const uint32_t misc = r32(thc, kThcMisc);
    w32(thc, kThcMisc, (misc & ~(kThcMiscVSyncDis | kThcMiscHSyncDis)) | kThcMiscVideo);
    w32(thc, kThcCursXy, kThcCursOff);

    FbDev& b = d->base;
    b.name = "sun-tcx";
    b.hw_present = true;
    b.hw_cursor = true;
    b.hw_info = d->lowdepth ? "Sun TCX (8-bit)" : "Sun TCX / S24 (24-bit)";
    b.depths = d->lowdepth ? kDepth8 : (kDepth8 | kDepth32);
    b.hw_set_mode = tcx_set_mode;
    b.hw_cursor_set = tcx_cursor_set;
    b.hw_cursor_move = tcx_cursor_move;
    b.hw_stop = tcx_stop;
    b.hw_status = tcx_status;

    const uint32_t init_depth = d->lowdepth ? 8u : 32u;
    if (!tcx_set_mode(&b, width, height, init_depth)) return nullptr;

    if (ring) {
        usr::KlogLine(*ring).s("[sun-tcx] ").s(b.hw_info).s(" ").u(width).s("x").u(height)
            .s(" depth ").u(b.depth());
    }
    return &b;
}

} // namespace fb::sun_sbus

namespace fb {

FbDev* probe_sun_tcx(abi::IoRing& ring, const abi::PlatformDevInfo& dev) {
    using namespace sun_sbus;
    if (dev.kind != abi::kPlatformSunTcx || !dev.mmio_va) return nullptr;
    const uintptr_t base = static_cast<uintptr_t>(dev.mmio_va);
    const size_t size = dev.mmio_size;
    if (size < kTcxDfb8Off + 0x100000u) return nullptr;

    const bool has_24 = size >= kTcxCPlaneOff + 0x400000u;
    const uintptr_t dfb8 = base + kTcxDfb8Off;
    const uintptr_t dfb24 = has_24 ? (base + kTcxDfb24Off) : 0u;
    const uintptr_t cplane = has_24 ? (base + kTcxCPlaneOff) : 0u;

    return attach_tcx(&ring, base + kTcxBtOff, base + kTcxThcOff, base + kTcxTecOff,
                      dfb8, 0x100000u, dfb24, has_24 ? 0x400000u : 0u, cplane,
                      1024u, 768u, !has_24);
}

} // namespace fb
