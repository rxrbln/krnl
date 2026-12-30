// SGI Newport (NG1) Indy / Indigo2 platform probe and attach
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/sgi-newport/newport.h"

#include "common/klog.h"
#include "usr/usr.h"

namespace fb::newport {

NewportDev g_newport;

namespace {

constexpr size_t kShadowBytes = 8u << 20; // 8 MiB host shadow buffer for linear CPU writes

void newport_status(FbDev* self, gpu::Vec<char>& out) {
    const NewportDev* d = dev_of(self);
    auto put = [&](const char* s) { while (*s) (void)out.push(*s++); };
    auto num = [&](uint64_t v) {
        char b[24];
        int n = 0;
        do b[n++] = static_cast<char>('0' + v % 10u), v /= 10u;
        while (v);
        while (n) (void)out.push(b[--n]);
    };
    put(" rev="), num(d->board_rev);
    put(" bitplanes="), num(d->bitplanes);
    put(" rex3="), num(d->rex3_rev);
    put(" vc2="), num(d->vc2_rev);
    put(" xmap9="), num(d->xmap9_rev);
    put(" fills="), num(d->fills);
    put(" copies="), num(d->copies);
    put(" monos="), num(d->monos);
}

void newport_stop(FbDev* self) {
    newport_hw_wait_idle(self);
    if (self->hw_cursor_move) (void)self->hw_cursor_move(self, 0, 0, false);
}

} // namespace

FbDev* attach(abi::IoRing* ring, uintptr_t mmio, volatile uint32_t* shadow_pixels, size_t shadow_bytes) {
    NewportDev* d = &g_newport;
    *d = NewportDev{};
    d->ring = ring;
    d->mmio = mmio;

    // Configure GIO FIFO depth and verify REX3 responds with fixed-point XSTART translation
    crex_set(d, kCRegConfig, kCfgGd0);
    if (!rex_wait_idle(d)) return nullptr;
    rex_set(d, kRegXStartI, kProbeTestVal);
    if (rex_r(d, kRegXStart) != xsti_to_fxstart(kProbeTestVal)) return nullptr;

    newport_read_revisions(d);
    newport_read_screensize(d);
    newport_init_display(d);

    FbDev& b = d->base;
    b.name = "sgi-newport";
    b.hw_present = true;
    b.hw_info = (d->bitplanes == 24u) ? "SGI Newport (NG1 24-bit)" : "SGI Newport (NG1 8-bit)";
    b.hw_cursor = true;
    b.depths = (d->bitplanes == 24u) ? (kDepth8 | kDepth32) : kDepth8;
    b.pixels = shadow_pixels;
    b.vram_bytes = shadow_bytes;
    b.hw_set_mode = newport_hw_set_mode;
    b.hw_cursor_set = newport_hw_cursor_set;
    b.hw_cursor_move = newport_hw_cursor_move;
    b.hw_status = newport_status;
    b.hw_stop = newport_stop;
    newport_init_2d(d);

    const uint32_t init_depth = (d->bitplanes == 24u) ? 32u : 8u;
    if (!newport_hw_set_mode(&b, d->nat_width, d->nat_height, init_depth)) return nullptr;

    if (ring) {
        usr::KlogLine(*ring).s("[sgi-newport] rev ").u(d->board_rev).s(", ").u(d->bitplanes).s("-bit, ")
            .u(b.width).s("x").u(b.height).s(" depth ").u(b.depth())
            .s(" (REX3=").u(d->rex3_rev).s(" VC2=").u(d->vc2_rev).s(" XMAP9=").u(d->xmap9_rev).s(")");
    }
    return &b;
}

} // namespace fb::newport

namespace fb {

FbDev* probe_sgi_newport(abi::IoRing& ring, const abi::PlatformDevInfo& dev) {
    using namespace newport;
    if (dev.kind != abi::kPlatformSgiNewport || !dev.mmio_va || dev.mmio_size < kMmioSize) return nullptr;

    uint64_t va = 0;
    abi::Sqe mp = usr::make_sqe(abi::OpCode::kMap, 0, 0, static_cast<uint32_t>(kShadowBytes),
                                abi::kProtRead | abi::kProtWrite | abi::kMapLazy, 0);
    mp.aux[0] = reinterpret_cast<uintptr_t>(&va);
    if (usr::ring_call(ring, mp) != 0 || !va) return nullptr;

    return attach(&ring, static_cast<uintptr_t>(dev.mmio_va),
                  reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(va)), kShadowBytes);
}

} // namespace fb
