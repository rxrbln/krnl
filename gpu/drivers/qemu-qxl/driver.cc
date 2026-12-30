// SPICE QXL PCI probe and status reporting
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/qemu-qxl/qxl.h"
#include "common/klog.h"

namespace fb::qxl {

QxlDev g_qxl{};

namespace {

[[maybe_unused]] void hw_status(FbDev* self, gpu::Vec<char>& out) {
    const QxlDev* d = dev_of(self);
    auto num = [&](const char* key, uint64_t v) {
        char s[24];
        int n = 0;
        do s[n++] = static_cast<char>('0' + v % 10u), v /= 10u;
        while (v);
        out.append(" ", 1), out.append(key, __builtin_strlen(key)), out.append("=", 1);
        while (n) out.append(&s[--n], 1);
    };
    num("fills", d->fills);
    num("copies", d->copies);
    num("updates", d->updates);
    num("cursors", d->cursor_cmds);
}

} // namespace

} // namespace fb::qxl

namespace fb {
using namespace qxl;

FbDev* probe_qemu_qxl_pci(abi::IoRing& ring, const abi::PciDevInfo& p) {
    if (p.vendor != abi::kPciVendQemu || p.device != abi::kPciDevQxl) return nullptr;

#if !defined(__i386__) && !defined(__x86_64__)
    (void)ring;
    return nullptr;
#else
    const uintptr_t ram_va = abi::pci_bar_va(p, kBarRam);
    const uintptr_t vram_va = abi::pci_bar_va(p, kBarVram);
    const uintptr_t rom_va = abi::pci_bar_va(p, kBarRom);
    const uint16_t io_base = abi::pci_bar_port(p, kBarIo);
    if (!ram_va || !rom_va || !io_base) return nullptr;

    QxlDev& d = g_qxl;
    d = QxlDev{};
    d.ring = &ring;
    d.ram_va = ram_va;
    d.ram_phys = p.bar[kBarRam].addr;
    d.ram_size = p.bar[kBarRam].map_size;
    d.vram_va = vram_va;
    d.vram_phys = p.bar[kBarVram].addr;
    d.vram_size = vram_va ? p.bar[kBarVram].map_size : 0u;
    d.rom_va = rom_va;
    d.rom_size = p.bar[kBarRom].map_size;
    d.io_base = io_base;

    const uint32_t bw = p.fb_boot_off != ~0ull ? p.fb_boot_width : 0u;
    const uint32_t bh = p.fb_boot_off != ~0ull ? p.fb_boot_height : 0u;
    const uint32_t bd = p.fb_boot_off != ~0ull ? p.fb_boot_bpp : 32u;
    if (!qxl_init_device(&d, bw, bh, bd)) return nullptr;

    d.base.hw_status = hw_status;

    usr::KlogLine(ring)
        .s("[qemu-qxl] rev ").u(p.rev)
        .s(" ram=").u(d.ram_size >> 20).s("MB surf0=").u(d.primary_max_bytes >> 20).s("MB ")
        .u(d.base.width).s("x").u(d.base.height).s("x").u(d.base.bpp);
    return &d.base;
#endif
}

} // namespace fb
