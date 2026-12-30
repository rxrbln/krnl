// NVIDIA Maxwell / Pascal (GM107-GP108) driver probe: VBIOS FB adoption, VM, PFIFO, copy engine, PGRAPH, display
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "max.h"
#include "pipe.h"
#include "core/mem.h"
#include "drivers/nv-common/disp_gf119.h"
#include "drivers/nv-common/pll.h"

namespace fb {
namespace max {
namespace {

constinit Device g_dev;
char g_info[192];

const char* info_line(const char* gr_why, const char* disp_why) {
    size_t p = 0;
    auto add = [&](const char* t) {
        for (; *t && p + 1 < sizeof g_info; ++t) g_info[p++] = *t;
    };
    add("ok");
    add(gr_why ? "; " : ", gr");
    if (gr_why) add(gr_why);
    add(disp_why ? "; " : ", display");
    if (disp_why) add(disp_why);
    g_info[p] = '\0';
    return g_info;
}

// PMC_BOOT_0 chipsets and classes (open-gpu-doc classes/*/README.txt, Linux nouveau nvkm/engine/device/base.c).
constexpr Chip kChips[] = {
    // Maxwell gen1 (SM50)
    {0x117, "gm107", 0xb097, 0xb0c0, kClassI2m, kClassCopyMax,  0x947d, 50, 64 * 1024, 0x000f4240},
    {0x118, "gm108", 0xb097, 0xb0c0, kClassI2m, kClassCopyMax,  0x0000, 50, 64 * 1024, 0x000f4240},
    // Maxwell gen2 (SM52)
    {0x120, "gm200", 0xb197, 0xb1c0, kClassI2m, kClassCopyMax,  0x957d, 52, 96 * 1024, 0x000f4240},
    {0x124, "gm204", 0xb197, 0xb1c0, kClassI2m, kClassCopyMax,  0x957d, 52, 96 * 1024, 0x000f4240},
    {0x126, "gm206", 0xb197, 0xb1c0, kClassI2m, kClassCopyMax,  0x957d, 52, 96 * 1024, 0x000f4240},
    // Pascal (SM60 / SM61)
    {0x130, "gp100", 0xc097, 0xc0c0, kClassI2m, kClassCopyPasA, 0x977d, 60, 48 * 1024, 0x000f4240},
    {0x132, "gp102", 0xc197, 0xc1c0, kClassI2m, kClassCopyPasB, 0x977d, 61, 48 * 1024, 0x000f4240},
    {0x134, "gp104", 0xc197, 0xc1c0, kClassI2m, kClassCopyPasB, 0x977d, 61, 48 * 1024, 0x000f4240},
    {0x136, "gp106", 0xc197, 0xc1c0, kClassI2m, kClassCopyPasB, 0x977d, 61, 48 * 1024, 0x000f4240},
    {0x137, "gp107", 0xc197, 0xc1c0, kClassI2m, kClassCopyPasB, 0x987d, 61, 48 * 1024, 0x000f4240},
    {0x138, "gp108", 0xc197, 0xc1c0, kClassI2m, kClassCopyPasB, 0x987d, 61, 48 * 1024, 0x000f4240},
};

constexpr nv::ChipOps kOpsGm107 = {
    .name = "gm107",
    .bar_flush = 0x070000,
    .pll_map = nv::PllMap::kNone,
    .rom_disp_check = true,
    .i2c_pad = true,
    .pll_prog = nv::pll_prog_gf100,
    .init_mmio = nullptr,
};

// nouveau gk104_privring_init: PRIV ring timeouts
void init_privring(const Mmio& m) {
    m.mask(0x122318, 0x0003ffff, 0x00001000);
    m.mask(0x12231c, 0x0003ffff, 0x00000200);
    m.mask(0x122310, 0x0003ffff, 0x00000800);
    m.mask(0x122348, 0x0003ffff, 0x00000100);
    m.mask(0x1223b0, 0x0003ffff, 0x00000fff);
    m.mask(0x122348, 0x0003ffff, 0x00000200);
    m.mask(0x122358, 0x0003ffff, 0x00002880);
}

const nv::DispGf119Class* disp_class(uint16_t core) {
    switch (core) {
    case 0x947d: return &nv::kDispGm107;
    case 0x957d: return &nv::kDispGm200;
    case 0x977d: return &nv::kDispGp100;
    case 0x987d: return &nv::kDispGp102;
    default: return nullptr;
    }
}

bool bring_up(Device& d) {
    const Mmio& m = d.mmio;
    nv::timer_init(m);
    m.wr(0x000200, 0xffffffff);
    (void)m.rd(0x000200);
    init_privring(m);
    return vm_init(d) && fifo_init(d) && ce_init(d);
}

constexpr nv::NvdecOps kMaxNvdecOps = {
    .push = [](void* drv, const uint32_t* words, uint32_t count, uint32_t& out_seq) -> bool {
        auto& d = *static_cast<Device*>(drv);
        if (d.nvdec_chan < 0 || static_cast<size_t>(d.nvdec_chan) >= d.chans.size()) return false;
        Ring r(d, d.chans[d.nvdec_chan]);
        if (r.chan.lost) return false;
        {
            Pb pb(r, count);
            if (!pb.ok()) return false;
            for (uint32_t i = 0; i < count; ++i) pb.word(words[i]);
        }
        out_seq = fence_emit(r);
        return !r.chan.lost;
    },
    .fence_done = [](void* drv, uint32_t seq) -> bool {
        auto& d = *static_cast<Device*>(drv);
        if (d.nvdec_chan < 0 || static_cast<size_t>(d.nvdec_chan) >= d.chans.size()) return false;
        Ring r(d, d.chans[d.nvdec_chan]);
        return max::fence_done(r, seq);
    },
    .clock_ns = [](void* drv) -> uint64_t {
        return static_cast<Device*>(drv)->mmio.ns();
    },
};

void nvdec_try_init(Device& d) {
    const uint32_t cls = nv::nvdec_class(d.chipset);
    if (!cls) return;
    for (const Engine& e : d.engines) {
        if ((e.type != EngType::kNvdec && e.type != EngType::kMspdec) || e.runlist < 0 || !e.addr)
            continue;
        const uint32_t falcon_ctl = d.mmio.rd(e.addr + 0x100);
        if (falcon_ctl == 0u || falcon_ctl == 0xffffffffu) continue;
        const int32_t ch = chan_new(d, e);
        if (ch < 0) continue;
        d.nvdec_chan = ch;
        d.nvdec = nv::nvdec_attach(d, cls, 0u, kMaxNvdecOps, &d);
        if (d.nvdec) return;
    }
}

} // namespace

const Chip* chip_find(uint32_t chipset) {
    for (const Chip& c : kChips)
        if (c.chipset == chipset) return &c;
    return nullptr;
}

} // namespace max

FbDev* probe_nv_maxwell_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    using namespace max;
    constexpr uint64_t kRegBytes = 16u * 1024u * 1024u;
    if (pinfo.vendor != abi::kPciVendNvidia || !abi::pci_bar_va(pinfo, 1) || !abi::pci_bar_va(pinfo, 0) ||
        pinfo.bar[0].map_size < kRegBytes)
        return nullptr;
    if (pinfo.fb_boot_off == ~0ull || pinfo.fb_boot_bar != 1 || pinfo.fb_boot_off >= pinfo.bar[1].map_size ||
        pinfo.fb_boot_bpp != 32 || !pinfo.fb_boot_width || !pinfo.fb_boot_height)
        return nullptr;

    const Mmio mmio(reinterpret_cast<volatile uint32_t*>(abi::pci_bar_va(pinfo, 0)));
    const uint32_t boot0 = mmio.rd(0x000000);
    const Chip* chip = (boot0 & 0x1f000000) ? chip_find((boot0 >> 20) & 0x1ff) : nullptr;
    // little-endian GPU mode (PMC_BOOT_1) and POSTed by the VBIOS
    if (!chip || mmio.rd(0x000004) != 0 || !(mmio.rd(0x02240c) & 2)) return nullptr;

    Device& d = g_dev;
    d.sys.init(&ring);
    d.cpu_heap.reset();
    d.gpu_heap.reset();
    d.engines.clear();
    if (d.pipe) gpu::destroy(d.pipe), d.pipe = nullptr;
    nv::nvdec_detach(d, d.nvdec);
    d.chans.clear();
    d.synced.clear();
    d.ce_chan = -1;
    d.nvdec_chan = -1;
    d.gr.chan = -1;
    d.mmio = mmio;
    d.pramin = Pramin(d.mmio);
    d.ops = &kOpsGm107;
    d.chip = chip;
    d.chipset = chip->chipset;
    d.crystal = nv::crystal_khz(d.mmio);
    d.bar1 = reinterpret_cast<volatile uint8_t*>(abi::pci_bar_va(pinfo, 1));
    d.bar1_size = pinfo.bar[1].map_size;
    d.scanout_vram = pinfo.fb_boot_off;

    FbDev& b = d.base;
    b = FbDev{};
    b.name = "nv-maxwell";
    b.hw_present = true;
    b.width = pinfo.fb_boot_width;
    b.height = pinfo.fb_boot_height;
    b.pitch = pinfo.fb_boot_pitch;
    b.bpp = 32;
    b.pixels = reinterpret_cast<volatile uint32_t*>(d.bar1 + d.scanout_vram);
    b.fb_bytes = static_cast<size_t>(b.pitch) * b.height;
    if (d.scanout_vram + b.fb_bytes + kCpuPoolSize > d.bar1_size) return nullptr;
    b.vram_bytes = d.bar1_size - kCpuPoolSize - d.scanout_vram;

    if (bring_up(d)) {
        ce_hook(d);
        nvdec_try_init(d);
        d.status = b.hw_info = "ok";
        const bool gr = gr_init_files(d, ring) && pipe_init(d);
        const char* gr_why = d.status;
        const char* disp = nullptr;
        const nv::DispGf119Class* dcls = disp_class(chip->disp_core);
        if (dcls && nv::gf119_disp_init(d, *dcls)) {
            nv::gf119_disp_hook(d);
            b.hw_status = [](FbDev* self, gpu::Vec<char>& out) {
                nv::gf119_disp_scanout_status(*reinterpret_cast<Device*>(self), out, nullptr);
            };
        } else {
            disp = dcls ? nv::gf119_disp_status(d) : "no display";
        }
        d.status = b.hw_info = info_line(gr ? nullptr : gr_why, disp);
    } else {
        b.hw_info = d.status;
    }
    d.log(chip->name);
    d.log(b.hw_info);
    return &b;
}

} // namespace fb
