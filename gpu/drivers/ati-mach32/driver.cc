// ATI Mach32 (68800AX, PCI 1002:4158) probe and lifecycle
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/ati-mach32/mach32.h"

#include "abi/pci.h"
#include "common/klog.h"

namespace fb::mach32 {

Mach32Dev g_mach32;

namespace {

// Decode installed VRAM from MISC_OPTIONS bits [3:2]: 0=512K, 1=1M, 2=2M, 3=4M
uint32_t decode_vram_bytes(const RegIo& io) {
    switch ((io.r16(kRegMiscOptions) >> 2) & 3u) {
    case 0u: return 512u << 10;
    case 1u: return 1u << 20;
    case 2u: return 2u << 20;
    default: return 4u << 20;
    }
}

bool probe_scratch_pad(const RegIo& io) {
    // Classic ATI Mach32 presence test on SCRATCH_PAD_0 (0x52EE)
    const uint16_t saved = io.r16(kRegScratchPad0);
    io.w16(kRegScratchPad0, 0x55AAu);
    const bool ok1 = (io.r16(kRegScratchPad0) == 0x55AAu);
    io.w16(kRegScratchPad0, 0xAA55u);
    const bool ok2 = (io.r16(kRegScratchPad0) == 0xAA55u);
    io.w16(kRegScratchPad0, saved);
    return ok1 && ok2;
}

void mach32_wait_idle_hook(FbDev* self) { (void)mach32_wait_idle(dev_of(self)); }
void mach32_flush_hook(FbDev* self) { (void)mach32_wait_idle(dev_of(self)); }
void mach32_stop_hook(FbDev* self) { (void)mach32_wait_idle(dev_of(self)); }

void mach32_status(FbDev* self, gpu::Vec<char>& out) {
    const Mach32Dev* m = dev_of(self);
    auto put = [&](const char* str) { while (*str) (void)out.push(*str++); };
    auto num = [&](uint64_t v) {
        char b[24];
        int n = 0;
        do b[n++] = static_cast<char>('0' + v % 10u), v /= 10u;
        while (v);
        while (n) (void)out.push(b[--n]);
    };
    put(" vram_kib="), num(m->vram_installed >> 10);
    put(" fills="), num(m->fills);
    put(" copies="), num(m->copies);
    put(" monos="), num(m->monos);
    put(" flips="), num(m->flips);
}

} // namespace

FbDev* attach(abi::IoRing* ring, uintptr_t vram_va, uint64_t bar0_phys, size_t map_size, const RegIo& io) {
    if (!vram_va || !io.ok()) return nullptr;
    if (!probe_scratch_pad(io)) return nullptr;

    Mach32Dev* m = &g_mach32;
    *m = Mach32Dev{};
    m->ring = ring;
    m->io = io;

    uint32_t vram = decode_vram_bytes(io);
    m->vram_installed = vram;
    if (map_size && vram > map_size) vram = static_cast<uint32_t>(map_size);
    if (vram < (512u << 10)) return nullptr;

    mach32_setup_aperture(m, bar0_phys);

    FbDev& b = m->base;
    b.name = "ati-mach32";
    b.hw_info = "ATI Mach32 (68800AX)";
    b.hw_present = true;
    b.pixels = reinterpret_cast<volatile uint32_t*>(vram_va);
    b.vram_bytes = vram;
    b.scanout_align = 4096u;
    b.depths = kDepth8 | kDepth15 | kDepth16 | kDepth24;
    b.hw_set_mode = mach32_hw_set_mode;
    b.hw_set_scanout = mach32_hw_set_scanout;
    b.hw_wait_idle = mach32_wait_idle_hook;
    b.hw_flush = mach32_flush_hook;
    b.hw_stop = mach32_stop_hook;
    b.hw_status = mach32_status;
    mach32_init_2d(m);

    static constexpr uint32_t kModes[][3] = {
        {1024, 768, 16}, {800, 600, 16}, {800, 600, 8}, {640, 480, 16}, {640, 480, 8},
    };
    bool ok = false;
    for (const auto& mt : kModes) {
        if (mach32_hw_set_mode(&b, mt[0], mt[1], mt[2])) {
            ok = true;
            break;
        }
    }
    if (!ok) return nullptr;

    if (ring) {
        usr::KlogLine(*ring).s("[ati-mach32] 68800AX ").u(m->vram_installed >> 10).s(" KiB, ")
            .u(b.width).s("x").u(b.height).s(" depth ").u(b.depth());
    }
    return &b;
}

} // namespace fb::mach32

namespace fb {

FbDev* probe_ati_mach32_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    using namespace mach32;
    if (pinfo.vendor != abi::kPciVendAti || pinfo.device != abi::kPciDevAtiMach32) return nullptr;
    const uintptr_t bar0 = abi::pci_bar_va(pinfo, 0);
    if (!bar0 || pinfo.bar[0].map_size < (512u << 10)) return nullptr;
    const RegIo io = port_io();
    if (!io.ok()) return nullptr;
    return attach(&ring, bar0, pinfo.bar[0].addr, pinfo.bar[0].map_size, io);
}

} // namespace fb
