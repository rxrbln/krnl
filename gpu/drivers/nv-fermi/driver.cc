// NVIDIA Fermi (GF100) driver probe: adopts the VBIOS framebuffer, brings up PFIFO/PGRAPH acceleration and EVO display
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "nvf.h"
#include "drivers/nv-common/disp.h"
#include "drivers/nv-common/pll.h"

namespace fb {
namespace nvf {
namespace {

constinit Device g_dev;

// GF100 hooks of the shared code (nouveau g84_bar_flush, gf100_devinit_pll_set, g94_i2c pads).
constexpr nv::ChipOps kOpsGf100 = {
    .name = "gf100",
    .bar_flush = 0x070000,
    .pll_map = nv::PllMap::kNone,
    .rom_disp_check = true,
    .i2c_pad = true,
    .pll_prog = nv::pll_prog_gf100,
    .init_mmio = nullptr,
};

void init_privring(const Mmio& m) {
    m.mask(0x122310, 0x0003ffff, 0x00000800);
    m.wr(0x12232c, 0x00100064);
    m.wr(0x122330, 0x00100064);
    m.wr(0x122334, 0x00100064);
    m.mask(0x122348, 0x0003ffff, 0x00000100);
}

bool bring_up(Device& d) {
    const Mmio& m = d.mmio;
    nv::timer_init(m);
    m.wr(0x000200, 0xffffffff);
    (void)m.rd(0x000200);
    init_privring(m);
    return vm_init(d) && fifo_init(d) && gr_init(d) && chan_init(d) && gr_ctx_init(d) && chan_start(d) &&
           accel_init(d);
}

constexpr nv::NvdecOps kNvfNvdecOps = {
    .push = [](void* drv, const uint32_t* words, uint32_t count, uint32_t& out_seq) -> bool {
        auto& d = *static_cast<Device*>(drv);
        if (d.chan.lost) return false;
        {
            Pb pb(d, count);
            if (!pb.ok()) return false;
            for (uint32_t i = 0; i < count; ++i) pb.word(words[i]);
        }
        out_seq = fence_emit(d);
        return !d.chan.lost;
    },
    .fence_done = [](void* drv, uint32_t seq) -> bool {
        return nvf::fence_done(*static_cast<Device*>(drv), seq);
    },
    .clock_ns = [](void* drv) -> uint64_t {
        return static_cast<Device*>(drv)->mmio.ns();
    },
};

void nvdec_try_init(Device& d) {
    // MSPDEC/VP5 Falcon MMIO at 0x085000 (active when PMC_ENABLE bit 15 is set and Falcon responds)
    const uint32_t cls = nv::nvdec_class(d.chipset);
    if (!cls) return;
    const uint32_t falcon_ctl = d.mmio.rd(0x085100);
    if (falcon_ctl == 0u || falcon_ctl == 0xffffffffu) return;
    d.nvdec = nv::nvdec_attach(d, cls, 4u, kNvfNvdecOps, &d);
}

} // namespace
} // namespace nvf

FbDev* probe_nv_fermi_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    using namespace nvf;
    // BAR0 = MMIO registers incl. the PRAMIN window at 0x700000, BAR1 = VRAM aperture.
    constexpr uint64_t kRegBytes = 16u * 1024u * 1024u;
    if (pinfo.vendor != abi::kPciVendNvidia || !abi::pci_bar_va(pinfo, 1) || !abi::pci_bar_va(pinfo, 0) ||
        pinfo.bar[0].map_size < kRegBytes)
        return nullptr;
    if (pinfo.fb_boot_off == ~0ull || pinfo.fb_boot_bar != 1 || pinfo.fb_boot_off >= pinfo.bar[1].map_size ||
        pinfo.fb_boot_bpp != 32 || !pinfo.fb_boot_width || !pinfo.fb_boot_height)
        return nullptr;

    Device& d = g_dev;
    d.sys.init(&ring);
    d.cpu_heap.reset();
    d.gpu_heap.reset();
    d.mmio = Mmio(reinterpret_cast<volatile uint32_t*>(abi::pci_bar_va(pinfo, 0)));
    d.pramin = Pramin(d.mmio);
    d.ops = &kOpsGf100;

    const uint32_t boot0 = d.mmio.rd(0x000000);
    d.chipset = (boot0 >> 20) & 0x1ff;
    if (!(boot0 & 0x1f000000) || d.chipset != 0x0c0 || d.mmio.rd(0x000004) != 0) return nullptr;
    if (!(d.mmio.rd(0x02240c) & 2)) return nullptr; // not POSTed by the VBIOS

    d.crystal = nv::crystal_khz(d.mmio);
    d.bar1 = reinterpret_cast<volatile uint8_t*>(abi::pci_bar_va(pinfo, 1));
    d.bar1_size = pinfo.bar[1].map_size;
    d.scanout_vram = pinfo.fb_boot_off;

    FbDev& b = d.base;
    b = FbDev{};
    b.name = "nv-fermi";
    b.hw_present = true;
    b.width = pinfo.fb_boot_width;
    b.height = pinfo.fb_boot_height;
    b.pitch = pinfo.fb_boot_pitch;
    b.bpp = 32;
    b.pixels = reinterpret_cast<volatile uint32_t*>(d.bar1 + d.scanout_vram);
    b.fb_bytes = static_cast<size_t>(b.pitch) * b.height;
    // The driver pool sits at the top of the BAR1 window and must not overlap the scanout.
    if (d.scanout_vram + b.fb_bytes + kCpuPoolSize > d.bar1_size) return nullptr;

    b.vram_bytes = d.bar1_size - kCpuPoolSize - d.scanout_vram;
    // Without acceleration the adopted framebuffer still works unaccelerated.
    if (bring_up(d)) {
        accel_hook(d);
        nvdec_try_init(d);
        d.status = b.hw_info = "ok gf100";
        // Display takeover is optional: on failure the VBIOS framebuffer stays as adopted.
        if (nv::disp_init(d, nv::kDispGf100)) {
            nv::disp_hook(d);
            b.hw_status = [](FbDev* self, gpu::Vec<char>& out) {
                nv::disp_scanout_status(*reinterpret_cast<Device*>(self), out, nullptr);
            };
            b.hw_info = "ok gf100, display";
        } else {
            b.hw_info = nv::disp_status(d);
        }
    } else {
        b.hw_info = d.status;
    }
    return &b;
}

} // namespace fb
