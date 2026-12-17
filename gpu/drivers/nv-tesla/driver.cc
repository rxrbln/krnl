// NVIDIA Tesla (G80-GT21x, MCP7x/MCP89) driver probe: chipset detection, devinit, VRAM/BAR setup, display
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Subdevice selection per chipset follows nouveau nvkm/engine/device/base.c (nv50_chipset ... nvaf_chipset).

#include "nvt.h"
#include "drivers/nv-common/bios.h"
#include "drivers/nv-common/init.h"
#include "drivers/nv-common/pll.h"
#include "core/mem.h"

namespace fb {
namespace nvt {
namespace {

using nv::PllMap;

// nv50_bar_flush / g84_bar_flush, bios/pll.c register maps, nv50_i2c vs g94_i2c pads, devinit pll_set and mmio.
constexpr nv::ChipOps kOpsNv50 = {
    .name = "g80",
    .bar_flush = 0x00330c,
    .pll_map = PllMap::kNv50,
    .rom_disp_check = false,
    .i2c_pad = false,
    .pll_prog = nv::pll_prog_nv50,
    .init_mmio = nullptr,
};
constexpr nv::ChipOps kOpsG84 = {
    .name = "g84",
    .bar_flush = 0x070000,
    .pll_map = PllMap::kG84,
    .rom_disp_check = false,
    .i2c_pad = false,
    .pll_prog = nv::pll_prog_nv50,
    .init_mmio = nullptr,
};
constexpr nv::ChipOps kOpsG94 = {
    .name = "g94",
    .bar_flush = 0x070000,
    .pll_map = PllMap::kG84,
    .rom_disp_check = false,
    .i2c_pad = true,
    .pll_prog = nv::pll_prog_nv50,
    .init_mmio = nullptr,
};
constexpr nv::ChipOps kOpsGt215 = {
    .name = "gt215",
    .bar_flush = 0x070000,
    .pll_map = PllMap::kNone,
    .rom_disp_check = false,
    .i2c_pad = true,
    .pll_prog = nv::pll_prog_gt215,
    .init_mmio = nv::init_mmio_gt215,
};
constexpr nv::ChipOps kOpsMcp89 = {
    .name = "mcp89",
    .bar_flush = 0x070000,
    .pll_map = PllMap::kNone,
    .rom_disp_check = false,
    .i2c_pad = true,
    .pll_prog = nv::pll_prog_gt215,
    .init_mmio = nullptr,
};

//  chipset name          ops         disp             g84fifo igp    pd      3d class   fb trap
constexpr Chip kChips[] = {
    {0x50, "G80", &kOpsNv50, &nv::kDispNv50, false, false, 0x1400, 0x5097, 0x000707ff},
    {0x84, "G84", &kOpsG84, &nv::kDispG84, true, false, 0x0200, 0x8297, 0x001d07ff},
    {0x86, "G86", &kOpsG84, &nv::kDispG84, true, false, 0x0200, 0x8297, 0x001d07ff},
    {0x92, "G92", &kOpsG84, &nv::kDispG84, true, false, 0x0200, 0x8297, 0x001d07ff},
    {0x94, "G94", &kOpsG94, &nv::kDispG94, true, false, 0x0200, 0x8297, 0x001d07ff},
    {0x96, "G96", &kOpsG94, &nv::kDispG94, true, false, 0x0200, 0x8297, 0x001d07ff},
    {0x98, "G98", &kOpsG94, &nv::kDispG94, true, false, 0x0200, 0x8297, 0x001d07ff},
    {0xa0, "GT200", &kOpsG84, &nv::kDispGt200, true, false, 0x0200, 0x8397, 0x001d07ff},
    {0xa3, "GT215", &kOpsGt215, &nv::kDispGt215, true, false, 0x0200, 0x8597, 0x000d0fff},
    {0xa5, "GT216", &kOpsGt215, &nv::kDispGt215, true, false, 0x0200, 0x8597, 0x000d0fff},
    {0xa8, "GT218", &kOpsGt215, &nv::kDispGt215, true, false, 0x0200, 0x8597, 0x000d0fff},
    {0xaa, "MCP77", &kOpsG94, &nv::kDispMcp77, true, true, 0x0200, 0x8397, 0x001d07ff},
    {0xac, "MCP79", &kOpsG94, &nv::kDispMcp77, true, true, 0x0200, 0x8397, 0x001d07ff},
    {0xaf, "MCP89", &kOpsMcp89, &nv::kDispMcp89, true, true, 0x0200, 0x8697, 0x089d1fff},
};

constinit Device g_dev;

// Temperature and fan duty, registers read only. G84 and later: PTHERM 0x20400 in degrees C (nouveau g84_temp_get,
// envytools TEMP_HIGH); nouveau first checks fuse 0x1a8, whose read needs a write to 0x1084, so out-of-range values
// are dropped instead. The two PWMs at 0xe114 + 8 * i (divisor, duty) are reported when their GPIO line, 4 or 9,
// has PWM mode in 0xe100 (nouveau nv50 pwm_info); whether the fan follows duty or its inverse is in the VBIOS.
void thermal_status(Device& d, gpu::Vec<char>& out) {
    char buf[96];
    size_t n = 0;
    if (d.chipset != 0x50) {
        const uint32_t t = d.mmio.rd(0x20400);
        n = usr::append_str(buf, n, " gpu_temp=");
        n = t > 0 && t < 150 ? usr::append_str(buf, usr::append_uint(buf, n, t), "C") : usr::append_str(buf, n, "none");
    }
    const uint32_t mode = d.mmio.rd(0xe100), lines[2] = {4, 9};
    for (uint32_t i = 0; i < 2; ++i) {
        if (!(mode & 1u << lines[i])) continue;
        const uint32_t div = d.mmio.rd(0xe114 + 8 * i) & 0xffffff, duty = d.mmio.rd(0xe118 + 8 * i) & 0xffffff;
        n = usr::append_str(buf, n, i ? " fan_pwm1=" : " fan_pwm0=");
        n = usr::append_uint(buf, n, duty), n = usr::append_str(buf, n, "/"), n = usr::append_uint(buf, n, div);
    }
    (void)out.append(buf, n);
}

// Fence wait counters, and what the display reads; a colour copy stands for its pitch surface
void status_hook(FbDev* self, gpu::Vec<char>& out) {
    Device& d = *reinterpret_cast<Device*>(self);
    {
        const Chan& c = d.chan;
        char buf[448];
        size_t n = usr::append_str(buf, 0, " fence_waits=");
        n = usr::append_uint(buf, n, c.waits), n = usr::append_str(buf, n, " fence_wait_us=");
        n = usr::append_uint(buf, n, c.wait_ns / 1000), n = usr::append_str(buf, n, " fence_yields=");
        n = usr::append_uint(buf, n, c.yields), n = usr::append_str(buf, n, " fence_slow=");
        n = usr::append_uint(buf, n, c.slow), n = usr::append_str(buf, n, " fence_slow_fetch=");
        n = usr::append_uint(buf, n, c.slow_fetch), n = usr::append_str(buf, n, " fence_slow_gr=");
        n = usr::append_uint(buf, n, c.slow_gr), n = usr::append_str(buf, n, " fence_slow_idle=");
        n = usr::append_uint(buf, n, c.slow_idle), n = usr::append_str(buf, n, " fence_gr_status=");
        n = usr::append_uint(buf, n, c.slow_gr_status), n = usr::append_str(buf, n, " fence_gr_mthd=");
        n = usr::append_uint(buf, n, c.slow_gr_mthd), n = usr::append_str(buf, n, " resolves_colour=");
        n = usr::append_uint(buf, n, c.res_c), n = usr::append_str(buf, n, ":");
        n = usr::append_uint(buf, n, c.res_c_bytes >> 10), n = usr::append_str(buf, n, "kib resolves_depth=");
        n = usr::append_uint(buf, n, c.res_z), n = usr::append_str(buf, n, ":");
        n = usr::append_uint(buf, n, c.res_z_bytes >> 10), n = usr::append_str(buf, n, "kib");
        (void)out.append(buf, n);
    }
    thermal_status(d, out);
    nv::disp_scanout_status(d, out, [](nv::Gpu& g, uint64_t surf, uint64_t& key, uint32_t& pitch) {
        return accel3d_scanout_copy(static_cast<Device&>(g), surf, key, pitch);
    });
}

// PTIMER must advance or every timeout loop below would spin forever.
bool timer_runs(const Mmio& m) {
    const uint64_t t0 = m.ns();
    for (uint32_t i = 0; i < 100000; ++i)
        if (m.ns() != t0) return true;
    return false;
}

// nv50_fb_init trap reporting and mcp77_ram_init NISO poller (VRAM tail minus 1 MiB + 4 KiB).
void fb_init(Device& d) {
    const Mmio& m = d.mmio;
    m.wr(0x100c90, d.chip->fb_trap);
    if (!d.chip->igp) return;
    const uint64_t poller = d.vram_size - ((1u << 20) + 0x1000);
    auto addr = [&](uint32_t off) { return static_cast<uint32_t>(((d.vram_size - (poller + off)) >> 5) - 1); };
    m.wr(0x100c18, addr(0x00));
    m.mask(0x100c14, 0, 0x00000001);
    m.wr(0x100c1c, addr(0x20));
    m.mask(0x100c14, 0, 0x00000002);
    m.wr(0x100c24, addr(0x40));
    m.mask(0x100c14, 0, 0x00010000);
}

// nv50_devinit_preinit + nvbios_post + nv50_devinit_init, from the PCI ROM since no PRAMIN copy exists yet.
bool devinit(Device& d) {
    if (!nv::devinit_needed(d)) return true;
    if (!d.disp) d.disp = gpu::make<nv::Disp>();
    if (!d.disp) return d.fail("devinit: out of memory");
    nv::Disp& s = *d.disp;
    if (!nv::bios_shadow(d, s.bios)) return d.fail("devinit: no VBIOS");
    if (!nv::dcb_parse(s.bios, s.outs)) s.outs.clear();
    if (!nv::devinit_post(d, s.bios, s.outs)) return d.fail("devinit: init script failed");
    d.posted_here = true;
    return true;
}

} // namespace

const Chip* chip_find(uint32_t chipset) {
    for (const Chip& c : kChips)
        if (c.chipset == chipset) return &c;
    return nullptr;
}

// Readback staging: 256 KiB of contiguous DMA memory (the kDmaAlloc limit) at a fixed driver window, its report
// page in an allocation of its own after it
void stage_alloc(Device& d) {
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
    const uintptr_t va = driver_fixed_va(0x0000001000300000ULL);
#elif defined(__i386__)
    const uintptr_t va = driver_fixed_va(0x20200000U);
#else
    const uintptr_t va = driver_fixed_va(0x10300000U);
#endif
    constexpr uint32_t kBytes = Staging::kChunkBytes;
    static_assert(kBytes <= abi::kDmaAllocMaxPages * 4096u);
    uint64_t pa, rpa;
    if (!d.sys.dma_alloc(va, kBytes, pa) || !d.sys.dma_alloc(va + kBytes, Staging::kReportBytes, rpa))
        return d.log("probe: no DMA staging memory, readback through BAR1");
    d.stage.cpu = reinterpret_cast<volatile uint8_t*>(va), d.stage.phys = pa, d.stage.bytes = kBytes;
    d.stage.report = reinterpret_cast<volatile uint32_t*>(va + kBytes), d.stage.report_phys = rpa;
}

} // namespace nvt

FbDev* probe_nv_tesla_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    using namespace nvt;
    // BAR0: 16 MiB registers incl. PRAMIN at 0x700000; BAR1: VRAM aperture. BAR3 (RAMIN) is not used.
    constexpr uint64_t kRegBytes = 16u * 1024u * 1024u;
    if (pinfo.vendor != abi::kPciVendNvidia) return nullptr;
    Device& d = g_dev;
    d.sys.init(&ring);
    d.base.name = "nv-tesla";
    if (!abi::pci_bar_va(pinfo, 1) || !abi::pci_bar_va(pinfo, 0) || pinfo.bar[0].map_size < kRegBytes) {
        d.log("probe: BAR0 mapped bytes ", pinfo.bar[0].map_size, " BAR1 mapped bytes ", pinfo.bar[1].map_size);
        return nullptr;
    }
    d.cpu_heap.reset();
    d.gpu_heap.reset();
    d.mmio = Mmio(reinterpret_cast<volatile uint32_t*>(abi::pci_bar_va(pinfo, 0)));
    d.pramin = Pramin(d.mmio);
    const Mmio& m = d.mmio;

    // PMC_BOOT_1 selects big-endian register access; this driver converts in software (nvkm_device_endianness).
    if (m.rd(0x000004) != 0) m.wr(0x000004, 0);
    if (const uint32_t boot1 = m.rd(0x000004); boot1 != 0) {
        d.log("probe: PMC_BOOT_1 stays big-endian ", boot1);
        return nullptr;
    }
    const uint32_t boot0 = m.rd(0x000000);
    d.chipset = (boot0 >> 20) & 0x1ff;
    d.chip = (boot0 & 0x1f000000) ? chip_find(d.chipset) : nullptr;
    if (!d.chip) {
        d.log("probe: not a Tesla chipset, PMC_BOOT_0 ", boot0);
        return nullptr;
    }
    d.ops = d.chip->ops;
    d.crystal = nv::crystal_khz(m);
    d.bar1 = reinterpret_cast<volatile uint8_t*>(abi::pci_bar_va(pinfo, 1));
    d.bar1_size = pinfo.bar[1].map_size;
    d.bar3_size = pinfo.bar[3].size;

    FbDev& b = d.base;
    b = FbDev{};
    b.name = "nv-tesla";
    b.hw_present = true;
    b.hw_info = d.status = "probe";

    d.log("probe: PMC_BOOT_0 ", boot0, " BAR1 mapped bytes ", d.bar1_size);
    nv::timer_init(m);
    if (!timer_runs(m)) {
        d.fail("probe: PTIMER not running");
        return nullptr;
    }
    if (!devinit(d)) return nullptr;
    if (d.posted_here) d.log("devinit: VBIOS init scripts ran (card was not POSTed)");
    m.wr(0x000200, 0xffffffff); // nv50_mc_init: all engines on
    (void)m.rd(0x000200);

    // Adopt a firmware framebuffer the VBIOS placed in BAR1 or BAR3 at the VRAM address measured behind it;
    // drawing then goes through BAR1. Otherwise the display is brought up from scratch at 1 MiB.
    const uint8_t fw_bar = pinfo.fb_boot_bar;
    const uint64_t fw_bytes = uint64_t{pinfo.fb_boot_pitch} * pinfo.fb_boot_height;
    const bool fw_fb = pinfo.fb_boot_off != ~0ull;
    const bool fb_fits = fw_fb && (fw_bar == 1 || fw_bar == 3) && pinfo.fb_boot_bpp == 32 && pinfo.fb_boot_width &&
                         fw_bytes >= 4 && pinfo.fb_boot_off + fw_bytes <= pinfo.bar[fw_bar].map_size && !d.posted_here;
    uint64_t fw_vram = pinfo.fb_boot_off;
    const bool boot_fb =
        fb_fits && fb_vram_find(d, reinterpret_cast<volatile uint8_t*>(abi::pci_bar_va(pinfo, fw_bar) + pinfo.fb_boot_off),
                                fw_bytes, fw_vram);
    if (!fw_fb) d.log("probe: no firmware framebuffer on this device");
    else if (!fb_fits) d.log("probe: firmware framebuffer not adoptable, BAR ", fw_bar, " bpp ", pinfo.fb_boot_bpp);
    else if (!boot_fb) d.log("probe: no VRAM found behind the firmware framebuffer, BAR offset ", pinfo.fb_boot_off);
    else d.log("probe: firmware framebuffer at BAR offset ", pinfo.fb_boot_off, " is VRAM ", fw_vram);
    if (boot_fb) {
        d.scanout_vram = fw_vram;
        b.width = pinfo.fb_boot_width;
        b.height = pinfo.fb_boot_height;
        b.pitch = pinfo.fb_boot_pitch;
        b.bpp = 32;
        b.fb_bytes = static_cast<size_t>(b.pitch) * b.height;
    } else {
        d.scanout_vram = 1u << 20;
    }
    b.pixels = reinterpret_cast<volatile uint32_t*>(d.bar1 + d.scanout_vram);

    if (!vm_init(d)) return nullptr;
    stage_alloc(d);
    fb_init(d);
    if (boot_fb && b.fb_bytes > b.vram_bytes) {
        d.log("probe: boot framebuffer bytes ", b.fb_bytes, " exceed VRAM ", b.vram_bytes);
        return nullptr;
    }
    d.log(boot_fb ? "vm: up, boot framebuffer adopted at VRAM " : "vm: up, cold scanout at VRAM ", d.scanout_vram,
          " VRAM bytes ", d.vram_size);
    d.gddr5 = !d.chip->igp && (m.rd(0x100714) & 7) == 4;
    const bool accel = fifo_init(d) && gr_init(d) && chan_init(d) && chan_start(d) && accel_init(d);
    const char* accel_why = d.status;
    if (accel) accel_hook(d);
    const bool accel3d = accel && accel3d_init(d);
    if (accel3d) accel3d_hook(d);
    else if (accel && d.chan.lost) accel_lost(d);

    // The firmware framebuffer stays usable without display takeover.
    const bool disp = nv::disp_init(d, *d.chip->disp);
    d.base.hw_status = status_hook;
    if (disp) {
        nv::disp_hook(d);
        if (accel3d) accel3d_hook_scanout(d);
    } else if (!boot_fb) {
        d.log("display: bring-up failed, no boot framebuffer to fall back to: ", ~0ull,
              d.disp && d.disp->why ? d.disp->why : "out of memory");
        return nullptr;
    }
    const char* why = d.disp && d.disp->why ? d.disp->why : "display: out of memory";
    static char info[160];
    const char* parts[] = {"ok ", d.chip->name, boot_fb ? "" : " (cold)", !accel ? ", no accel: " : d.sifc_order ? ", 2d, mono" : ", 2d",
                           accel ? "" : accel_why, accel3d ? ", 3d" : "", disp ? ", display" : ", boot fb: ", disp ? "" : why};
    size_t n = 0;
    for (const char* p : parts)
        for (; *p && n + 1 < sizeof(info); ++p) info[n++] = *p;
    info[n] = 0;
    d.status = b.hw_info = info;
    d.log(info);
    return &b;
}

} // namespace fb
