// NVIDIA Turing / Ampere / Ada (TU102-AD107) driver probe: boot-FB & NVDisplay adoption, GSP-RM/legacy, VM, PFIFO, CE, GR
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "tur.h"
#include "pipe.h"
#include "core/mem.h"
#include "drivers/nv-common/pll.h"

namespace fb {
namespace tur {
namespace {

constinit Device g_dev;
char g_info[224];

const char* info_line(const Device& d, const char* gr_why, const char* disp_why) {
    size_t p = 0;
    auto add = [&](const char* t) {
        for (; *t && p + 1 < sizeof g_info; ++t) g_info[p++] = *t;
    };
    add("ok");
    if (d.gsp.mode == GspMode::kGspActive) add(", gsp");
    else if (d.gsp.mode == GspMode::kGspRequired) add(", gsp-req");
    add(gr_why ? "; " : ", gr");
    if (gr_why) add(gr_why);
    add(disp_why ? "; " : ", nvdisp");
    if (disp_why) add(disp_why);
    g_info[p] = '\0';
    return g_info;
}

// PMC_BOOT_0 / PMC_BOOT_42 chipsets and engine classes (open-gpu-doc classes/*, Linux nouveau device/base.c).
constexpr Chip kChips[] = {
    // Turing (SM75, 3D 0xC597, Compute 0xC5C0, Copy 0xC5B5, Channel 0xC46F, NVDisplay 0xC57D)
    {0x162, "tu102", 0xc597, 0xc5c0, kClassI2m, kClassCopyTur,  kClassChannelTur, kDispNvTuring, 75,  64 * 1024, 0x000f4240, false},
    {0x164, "tu104", 0xc597, 0xc5c0, kClassI2m, kClassCopyTur,  kClassChannelTur, kDispNvTuring, 75,  64 * 1024, 0x000f4240, false},
    {0x166, "tu106", 0xc597, 0xc5c0, kClassI2m, kClassCopyTur,  kClassChannelTur, kDispNvTuring, 75,  64 * 1024, 0x000f4240, false},
    {0x168, "tu116", 0xc597, 0xc5c0, kClassI2m, kClassCopyTur,  kClassChannelTur, kDispNvTuring, 75,  64 * 1024, 0x000f4240, false},
    {0x167, "tu117", 0xc597, 0xc5c0, kClassI2m, kClassCopyTur,  kClassChannelTur, kDispNvTuring, 75,  64 * 1024, 0x000f4240, false},
    // Ampere (SM80 GA100: 3D 0xC697, Compute 0xC6C0; SM86 GA102-GA107: 3D 0xC797, Compute 0xC7C0, NVDisplay 0xC67D)
    {0x170, "ga100", 0xc697, 0xc6c0, kClassI2m, kClassCopyAmpA, kClassChannelAmp, 0x0000,        80, 164 * 1024, 0x000f4240, false},
    {0x172, "ga102", 0xc797, 0xc7c0, kClassI2m, kClassCopyAmpB, kClassChannelAmp, kDispNvAmpere, 86, 100 * 1024, 0x000f4240, false},
    {0x174, "ga104", 0xc797, 0xc7c0, kClassI2m, kClassCopyAmpB, kClassChannelAmp, kDispNvAmpere, 86, 100 * 1024, 0x000f4240, false},
    {0x176, "ga106", 0xc797, 0xc7c0, kClassI2m, kClassCopyAmpB, kClassChannelAmp, kDispNvAmpere, 86, 100 * 1024, 0x000f4240, false},
    {0x177, "ga107", 0xc797, 0xc7c0, kClassI2m, kClassCopyAmpB, kClassChannelAmp, kDispNvAmpere, 86, 100 * 1024, 0x000f4240, false},
    // Ada Lovelace (SM89 AD102-AD107: 3D 0xC997, Compute 0xC9C0, Copy 0xC7B5, NVDisplay 0xC77D, GSP-RM required)
    {0x192, "ad102", 0xc997, 0xc9c0, kClassI2m, kClassCopyAmpB, kClassChannelAmp, kDispNvAda,    89, 100 * 1024, 0x000f4240, true},
    {0x193, "ad103", 0xc997, 0xc9c0, kClassI2m, kClassCopyAmpB, kClassChannelAmp, kDispNvAda,    89, 100 * 1024, 0x000f4240, true},
    {0x194, "ad104", 0xc997, 0xc9c0, kClassI2m, kClassCopyAmpB, kClassChannelAmp, kDispNvAda,    89, 100 * 1024, 0x000f4240, true},
    {0x196, "ad106", 0xc997, 0xc9c0, kClassI2m, kClassCopyAmpB, kClassChannelAmp, kDispNvAda,    89, 100 * 1024, 0x000f4240, true},
    {0x197, "ad107", 0xc997, 0xc9c0, kClassI2m, kClassCopyAmpB, kClassChannelAmp, kDispNvAda,    89, 100 * 1024, 0x000f4240, true},
};

constexpr nv::ChipOps kOpsTu102 = {
    .name = "tu102",
    .bar_flush = 0x070000,
    .pll_map = nv::PllMap::kNone,
    .rom_disp_check = false,
    .i2c_pad = true,
    .pll_prog = nv::pll_prog_gf100,
    .init_mmio = nullptr,
};

// Probe NVDisplay (0xC37D / 0xC57D / 0xC67D / 0xC77D) state at NV_PDISP (0x610000) while preserving boot-FB scanout.
const char* probe_nvdisp(Device& d) {
    if (!d.chip->disp_core) return "headless";
    const uint32_t caps = d.mmio.rd(0x611000); // NV_PDISP_FE_MISC_CONFIGA / head mask
    if (caps == 0xffffffffu || !caps) return "boot-fb";
    d.nvdisp_cls = d.chip->disp_core;
    d.nvdisp_heads = caps & 0xffu;
    return nullptr;
}

void nvdisp_status(FbDev* self, gpu::Vec<char>& out) {
    const Device& d = dev(self);
    auto push_str = [&](const char* s) {
        for (; *s; ++s) (void)out.push(*s);
    };
    auto push_hex16 = [&](uint16_t v) {
        constexpr char kHex[] = "0123456789abcdef";
        push_str("0x");
        for (int shift = 12; shift >= 0; shift -= 4) (void)out.push(kHex[(v >> shift) & 0xfu]);
    };
    push_str("nvdisp ");
    push_hex16(d.nvdisp_cls ? d.nvdisp_cls : d.chip->disp_core);
    push_str(" (boot-fb)");
}

// Read chipset ID from PMC_BOOT_0 (0x000000) or Ampere/Ada PMC_BOOT_42 (0x0000a8)
uint32_t read_chipset(const Mmio& m) {
    const uint32_t boot0 = m.rd(0x000000);
    if (boot0 && (boot0 & 0x1f000000u)) return (boot0 >> 20) & 0x1ffu;
    const uint32_t boot42 = m.rd(0x0000a8);
    if (boot42 && boot42 != 0xffffffffu) return (boot42 >> 20) & 0x1ffu;
    return 0;
}

bool bring_up(Device& d) {
    const Mmio& m = d.mmio;
    nv::timer_init(m);
    (void)gsp_probe(m, d.chip->gsp_required, d.gsp);
    if (d.gsp.mode == GspMode::kGspRequired) return d.fail("gsp: firmware required on Ada (boot-fb active)");
    if (!d.chip->ampere()) {
        m.wr(0x000200, 0xffffffff);
        (void)m.rd(0x000200);
    }
    return vm_init(d) && fifo_init(d) && ce_init(d);
}

} // namespace

const Chip* chip_find(uint32_t chipset) {
    for (const Chip& c : kChips)
        if (c.chipset == chipset) return &c;
    return nullptr;
}

} // namespace tur

FbDev* probe_nv_turing_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    using namespace tur;
    constexpr uint64_t kRegBytes = 16u * 1024u * 1024u;
    if (pinfo.vendor != abi::kPciVendNvidia || !abi::pci_bar_va(pinfo, 1) || !abi::pci_bar_va(pinfo, 0) ||
        pinfo.bar[0].map_size < kRegBytes)
        return nullptr;
    if (pinfo.fb_boot_off == ~0ull || pinfo.fb_boot_bar != 1 || pinfo.fb_boot_off >= pinfo.bar[1].map_size ||
        pinfo.fb_boot_bpp != 32 || !pinfo.fb_boot_width || !pinfo.fb_boot_height)
        return nullptr;

    const Mmio mmio(reinterpret_cast<volatile uint32_t*>(abi::pci_bar_va(pinfo, 0)));
    const Chip* chip = chip_find(read_chipset(mmio));
    if (!chip || mmio.rd(0x000004) != 0) return nullptr;

    Device& d = g_dev;
    d.sys.init(&ring);
    d.cpu_heap.reset();
    d.gpu_heap.reset();
    d.engines.clear();
    if (d.pipe) gpu::destroy(d.pipe), d.pipe = nullptr;
    d.chans.clear();
    d.synced.clear();
    d.ce_chan = -1;
    d.gr.chan = -1;
    d.nvdisp_cls = 0;
    d.nvdisp_heads = 0;
    d.mmio = mmio;
    d.pramin = Pramin(d.mmio);
    d.ops = &kOpsTu102;
    d.chip = chip;
    d.chipset = chip->chipset;
    d.crystal = nv::crystal_khz(d.mmio);
    d.bar1 = reinterpret_cast<volatile uint8_t*>(abi::pci_bar_va(pinfo, 1));
    d.bar1_size = pinfo.bar[1].map_size;
    d.scanout_vram = pinfo.fb_boot_off;

    FbDev& b = d.base;
    b = FbDev{};
    b.name = "nv-turing";
    b.hw_present = true;
    b.width = pinfo.fb_boot_width;
    b.height = pinfo.fb_boot_height;
    b.pitch = pinfo.fb_boot_pitch;
    b.bpp = 32;
    b.pixels = reinterpret_cast<volatile uint32_t*>(d.bar1 + d.scanout_vram);
    b.fb_bytes = static_cast<size_t>(b.pitch) * b.height;
    if (d.scanout_vram + b.fb_bytes + kCpuPoolSize > d.bar1_size) return nullptr;
    b.vram_bytes = d.bar1_size - kCpuPoolSize - d.scanout_vram;

    const char* disp = probe_nvdisp(d);
    b.hw_status = nvdisp_status;

    if (bring_up(d)) {
        ce_hook(d);
        d.status = b.hw_info = "ok";
        const bool gr = gr_init_files(d, ring) && pipe_init(d);
        const char* gr_why = d.status;
        d.status = b.hw_info = info_line(d, gr ? nullptr : gr_why, disp);
    } else {
        b.hw_info = d.status;
    }
    d.log(chip->name);
    d.log(b.hw_info);
    return &b;
}

} // namespace fb
