// ASPEED AST2000-AST2600 BMC GPU PCI probe and driver wiring
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/aspeed-ast/ast.h"
#include "common/klog.h"

namespace fb::ast {

AstDev g_ast{};

namespace {

uint8_t mmio_vga_in(void* ctx, uintptr_t addr) {
    auto* d = static_cast<AstDev*>(ctx);
    return r8(d->mmio, addr);
}

void mmio_vga_out(void* ctx, uintptr_t addr, uint8_t v) {
    auto* d = static_cast<AstDev*>(ctx);
    w8(d->mmio, addr, v);
}

void hw_status(FbDev* self, gpu::Vec<char>& out) {
    const AstDev* d = dev_of(self);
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
    str("chip", chip_name(d->chip));
    str("tx", tx_name(d->tx));
    num("vram_mb", d->vram_total >> 20);
    num("fills", d->fills);
    num("copies", d->copies);
}

} // namespace

} // namespace fb::ast

namespace fb {
using namespace ast;

FbDev* probe_aspeed_ast_pci(abi::IoRing& ring, const abi::PciDevInfo& p) {
    if (p.vendor != abi::kPciVendAspeed ||
        (p.device != abi::kPciDevAspeedAst2000 && p.device != abi::kPciDevAspeedAst2100))
        return nullptr;

    const uintptr_t fb_va = abi::pci_bar_va(p, 0u);
    const uintptr_t mmio_va = abi::pci_bar_va(p, 1u);
    if (!fb_va || !mmio_va || p.bar[1].map_size < kMinMmioSize) return nullptr;

    AstDev& d = g_ast;
    d = AstDev{};
    d.ring = &ring;
    d.mmio = mmio_va;
    d.vram = fb_va;
    d.device = p.device;
    d.rev = p.rev;

    d.io.ctx = &d;
    d.io.base = kIoMmVga3c0;
    d.io.in = mmio_vga_in;
    d.io.out = mmio_vga_out;

    ast_unlock(&d);
    ast_detect_chip(&d);
    d.vram_total = ast_detect_vram_size(&d, p.bar[0].map_size);
    if (d.vram_total < (1u << 20)) return nullptr;
    ast_detect_tx_chip(&d);

    FbDev& b = d.base;
    b.name = "aspeed-ast";
    b.hw_present = true;
    b.pixels = reinterpret_cast<volatile uint32_t*>(fb_va);
    b.depths = kDepth8 | kDepth15 | kDepth16 | kDepth32;
    b.hw_set_mode = ast_hw_set_mode;
    b.hw_get_modes = ast_hw_get_modes;
    b.hw_set_scanout = ast_hw_set_scanout;
    b.hw_status = hw_status;

    ast_2d_init(&d);

    const uint32_t bw = p.fb_boot_off != ~0ull ? p.fb_boot_width : 0u;
    const uint32_t bh = p.fb_boot_off != ~0ull ? p.fb_boot_height : 0u;
    const uint32_t bd = p.fb_boot_off != ~0ull ? p.fb_boot_bpp : 32u;
    if (!ast_display_init(&d, bw, bh, bd)) return nullptr;

    usr::KlogLine(ring)
        .s("[aspeed-ast] ").s(chip_name(d.chip)).s(" rev ").x(d.rev, 2)
        .s(" tx=").s(tx_name(d.tx)).s(" vram=").u(d.vram_total >> 20).s("MB ")
        .u(b.width).s("x").u(b.height).s("x").u(b.bpp);
    return &b;
}

} // namespace fb
