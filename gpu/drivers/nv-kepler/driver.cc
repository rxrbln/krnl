// NVIDIA Kepler (GK104-GK208) driver probe: adopts the VBIOS framebuffer, brings up the VM, PFIFO and the copy engine
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "kep.h"
#include "pipe.h"
#include "core/mem.h"
#include "drivers/nv-common/disp_gf119.h"
#include "drivers/nv-common/pll.h"

namespace fb {
namespace kep {
namespace {

constinit Device g_dev;
char g_info[192];

// "ok, gr, display", or the reasons of the parts that stay off.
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

// PMC_BOOT_0 chipsets and classes (open-gpu-doc classes/*/README.txt); GK20A (0xea) is a Tegra part.
constexpr Chip kChips[] = {
    {0x0e4, "gk104", 0xa097, 0xa0c0, 0xa040, 0x917d, 30, 0},
    {0x0e6, "gk106", 0xa097, 0xa0c0, 0xa040, 0x917d, 30, 0},
    {0x0e7, "gk107", 0xa097, 0xa0c0, 0xa040, 0x917d, 30, 0},
    {0x0f0, "gk110", 0xa197, 0xa1c0, 0xa140, 0x927d, 35, 0},
    {0x0f1, "gk110b", 0xa197, 0xa1c0, 0xa140, 0x927d, 35, 0},
    {0x106, "gk208b", 0xa197, 0xa1c0, 0xa140, 0x927d, 35, 0x000f4240},
    {0x108, "gk208", 0xa197, 0xa1c0, 0xa140, 0x927d, 35, 0x000f4240},
};

// Shared-code hooks: g84 BAR flush, gf100 VBIOS shadow rules, g94 I2C/AUX pads and gf100 PLLs.
constexpr nv::ChipOps kOpsGk104 = {
    .name = "gk104",
    .bar_flush = 0x070000,
    .pll_map = nv::PllMap::kNone,
    .rom_disp_check = true,
    .i2c_pad = true,
    .pll_prog = nv::pll_prog_gf100,
    .init_mmio = nullptr,
};

// nouveau gk104_privring_init: PRIV ring timeouts.
void init_privring(const Mmio& m) {
    m.mask(0x122318, 0x0003ffff, 0x00001000);
    m.mask(0x12231c, 0x0003ffff, 0x00000200);
    m.mask(0x122310, 0x0003ffff, 0x00000800);
    m.mask(0x122348, 0x0003ffff, 0x00000100);
    m.mask(0x1223b0, 0x0003ffff, 0x00000fff);
    m.mask(0x122348, 0x0003ffff, 0x00000200);
    m.mask(0x122358, 0x0003ffff, 0x00002880);
}

bool bring_up(Device& d) {
    const Mmio& m = d.mmio;
    nv::timer_init(m);
    m.wr(0x000200, 0xffffffff);
    (void)m.rd(0x000200);
    init_privring(m);
    return vm_init(d) && fifo_init(d) && ce_init(d);
}

constexpr nv::NvdecOps kKepNvdecOps = {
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
        return kep::fence_done(r, seq);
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
        d.nvdec = nv::nvdec_attach(d, cls, 0u, kKepNvdecOps, &d);
        if (d.nvdec) return;
    }
}

} // namespace

const Chip* chip_find(uint32_t chipset) {
    for (const Chip& c : kChips)
        if (c.chipset == chipset) return &c;
    return nullptr;
}

} // namespace kep

FbDev* probe_nv_kepler_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    using namespace kep;
    // BAR0 = MMIO registers incl. the PRAMIN window at 0x700000, BAR1 = VRAM aperture.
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
    // little-endian GPU mode (PMC_BOOT_1) and POSTed by the VBIOS (nouveau gf100_devinit_post)
    if (!chip || mmio.rd(0x000004) != 0 || !(mmio.rd(0x02240c) & 2)) return nullptr;

    Device& d = g_dev;
    d.sys.init(&ring);
    d.cpu_heap.reset();
    d.gpu_heap.reset();
    d.engines.clear();
    if (d.pipe) gpu::destroy(d.pipe), d.pipe = nullptr; // a probe before left its context
    nv::nvdec_detach(d, d.nvdec);
    d.chans.clear();
    d.synced.clear();
    d.ce_chan = -1;
    d.nvdec_chan = -1;
    d.gr.chan = -1;
    d.mmio = mmio;
    d.pramin = Pramin(d.mmio);
    d.ops = &kOpsGk104;
    d.chip = chip;
    d.chipset = chip->chipset;
    d.crystal = nv::crystal_khz(d.mmio);
    d.bar1 = reinterpret_cast<volatile uint8_t*>(abi::pci_bar_va(pinfo, 1));
    d.bar1_size = pinfo.bar[1].map_size;
    d.scanout_vram = pinfo.fb_boot_off;

    FbDev& b = d.base;
    b = FbDev{};
    b.name = "nv-kepler";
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
        ce_hook(d);
        nvdec_try_init(d);
        d.status = b.hw_info = "ok";
        // 3D needs the run-time ctxsw microcode and tables; 2D on the copy engine works without them.
        const bool gr = gr_init_files(d, ring) && pipe_init(d);
        const char* gr_why = d.status;
        // Display takeover is optional: on failure the VBIOS framebuffer stays as adopted.
        const char* disp = nullptr;
        if (nv::gf119_disp_init(d, chip->disp_core == 0x927d ? nv::kDispGk110 : nv::kDispGk104)) {
            nv::gf119_disp_hook(d);
            b.hw_status = [](FbDev* self, gpu::Vec<char>& out) {
                nv::gf119_disp_scanout_status(*reinterpret_cast<Device*>(self), out, nullptr);
            };
        } else {
            disp = nv::gf119_disp_status(d);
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
