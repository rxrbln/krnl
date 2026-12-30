// Cirrus Logic CL-GD543x / CL-GD5446 PCI probe and driver wiring
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/cirrus-gd5446/cirrus.h"
#include "common/klog.h"

namespace fb::cirrus {

CirrusDev g_cirrus{};

namespace {

void hw_status(FbDev* self, gpu::Vec<char>& out) {
    const CirrusDev* d = dev_of(self);
    auto str = [&](const char* key, const char* val) {
        out.append(" ", 1), out.append(key, __builtin_strlen(key)), out.append("=", 1);
        out.append(val, __builtin_strlen(val));
    };
    auto num = [&](const char* key, uint64_t v) {
        char s[24];
        int n = 0;
        do s[n++] = static_cast<char>('0' + v % 10u), v /= 10u;
        while (v);
        out.append(" ", 1), out.append(key, __builtin_strlen(key)), out.append("=", 1);
        while (n) out.append(&s[--n], 1);
    };
    str("chip", cirrus_chip_name(d->device));
    num("vram_kb", d->vram_total >> 10);
    num("fills", d->fills);
    num("copies", d->copies);
    num("monos", d->monos);
}

} // namespace

} // namespace fb::cirrus

namespace fb {
using namespace cirrus;

FbDev* probe_cirrus_gd5446_pci(abi::IoRing& ring, const abi::PciDevInfo& p) {
    if (p.vendor != abi::kPciVendCirrus || !cirrus_supported_device(p.device)) return nullptr;

    const uintptr_t fb_va = abi::pci_bar_va(p, 0u);
    const uintptr_t mmio_va = abi::pci_bar_va(p, 1u);
    if (!fb_va || p.bar[0].map_size < (512u << 10)) return nullptr;

    vga::Io io{};
    if (mmio_va && p.bar[1].map_size >= 0x20u) {
        io = vga::mmio_io(mmio_va);
    } else {
        io = vga::port_io(vga::kLegacyBase);
    }
    if (!io.ok()) return nullptr;

    CirrusDev& d = g_cirrus;
    d = CirrusDev{};
    d.ring = &ring;
    d.io = io;
    d.vram = fb_va;
    d.blt_win = (p.bar[0].map_size >= kLinearBltOffset + 4096u) ? (fb_va + kLinearBltOffset) : fb_va;
    d.device = p.device;
    d.rev = p.rev;
    // GR33 solid-fill extension is present on 5436, 5446, and 5480; 5430/5434 also emulate or fall back
    d.has_solidfill = (p.device == abi::kPciDevCirrus5436 || p.device == abi::kPciDevCirrus5446 ||
                       p.device == abi::kPciDevCirrus5480);

    if (!cirrus_unlock(&d)) return nullptr;

    d.vram_total = cirrus_detect_vram(&d, p.bar[0].map_size);
    if (d.vram_total < (512u << 10)) return nullptr;

    FbDev& b = d.base;
    b.name = "cirrus-gd5446";
    b.hw_present = true;
    b.pixels = reinterpret_cast<volatile uint32_t*>(fb_va);
    b.depths = kDepth8 | kDepth15 | kDepth16 | kDepth24 | kDepth32;
    b.hw_set_mode = cirrus_hw_set_mode;
    b.hw_get_modes = cirrus_hw_get_modes;
    b.hw_set_scanout = cirrus_hw_set_scanout;
    b.hw_status = hw_status;

    cirrus_2d_init(&d);

    const uint32_t bw = p.fb_boot_off != ~0ull ? p.fb_boot_width : 0u;
    const uint32_t bh = p.fb_boot_off != ~0ull ? p.fb_boot_height : 0u;
    const uint32_t bd = p.fb_boot_off != ~0ull ? p.fb_boot_bpp : 32u;
    if (!cirrus_display_init(&d, bw, bh, bd)) return nullptr;

    usr::KlogLine(ring)
        .s("[cirrus-gd5446] ").s(cirrus_chip_name(d.device)).s(" rev ").x(d.rev, 2)
        .s(" vram=").u(d.vram_total >> 10).s("KB ")
        .u(b.width).s("x").u(b.height).s("x").u(b.bpp);
    return &b;
}

} // namespace fb
