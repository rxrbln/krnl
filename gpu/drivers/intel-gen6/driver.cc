// Intel Gen6 to Gen7.5 GPU driver: probe
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-common/render.h"
#include "regs.h"
#include "common/lru_cache.h"
#include "core/mem.h"

namespace fb {

namespace gen6 {
namespace {

// include/drm/intel/pciids.h: Sandy Bridge GT2 and INTEL_HSW_IDS without pre-production parts
constexpr Chip kChips[] = {
    {0x0112, 60, 2, "snb gt2"}, {0x0116, 60, 2, "snb mobile gt2"}, {0x0126, 60, 2, "snb mobile gt2"},
    {0x0402, 75, 1, "hsw gt1"}, {0x0406, 75, 1, "hsw gt1"}, {0x040a, 75, 1, "hsw gt1"},
    {0x0412, 75, 2, "hsw gt2"}, {0x0416, 75, 2, "hsw gt2"}, {0x041a, 75, 2, "hsw gt2"}, {0x041e, 75, 2, "hsw gt2"},
    {0x0422, 75, 3, "hsw gt3"}, {0x0426, 75, 3, "hsw gt3"}, {0x042a, 75, 3, "hsw gt3"},
    {0x0a02, 75, 1, "hsw ult gt1"}, {0x0a06, 75, 1, "hsw ult gt1"}, {0x0a0e, 75, 1, "hsw ulx gt1"},
    {0x0a12, 75, 2, "hsw ult gt2"}, {0x0a16, 75, 2, "hsw ult gt2"}, {0x0a1a, 75, 2, "hsw ult gt2"}, {0x0a1e, 75, 2, "hsw ulx gt2"},
    {0x0a22, 75, 3, "hsw ult gt3"}, {0x0a26, 75, 3, "hsw ult gt3"}, {0x0a2a, 75, 3, "hsw ult gt3"}, {0x0a2e, 75, 3, "hsw ult gt3"},
};

const Chip* chip_for(uint16_t device) {
    for (const Chip& c : kChips) if (c.device == device) return &c;
    return nullptr;
}

uint32_t cfg_read(abi::IoRing& ring, const Device& d, uint32_t reg) {
    uint32_t v = 0;
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&v), sizeof(v), 4, 0);
    q.aux[0] = d.bdf;
    q.aux[1] = reg;
    return usr::ring_call(ring, q) == 0 ? v : 0;
}

void add(Device& d, const char* s) {
    if (d.info_len + usr::cstr_len(s) < sizeof(d.info)) d.info_len = usr::append_str(d.info, d.info_len, s);
    d.info[d.info_len] = '\0';
}
void add(Device& d, uint64_t v) {
    if (d.info_len + 20 < sizeof(d.info)) d.info_len = usr::append_uint(d.info, d.info_len, v);
    d.info[d.info_len] = '\0';
}

bool start(abi::IoRing& ring, Device& d, const abi::PciDevInfo& p) {
    const abi::PciBar &regs = p.bar[0], &ap = p.bar[2];
    if (!abi::pci_bar_va(p, 0) || regs.map_size < regs.size || !abi::pci_bar_va(p, 2)) return d.fail("probe: register or aperture BAR not mapped");
    d.mmio = xe::Mmio(reinterpret_cast<volatile uint8_t*>(abi::pci_bar_va(p, 0)));
    d.pte_base = static_cast<uint32_t>(regs.size / 2);
    const uint32_t bytes = p.fb_boot_pitch * p.fb_boot_height;
    d.log("probe: device ", p.device, " aperture mapped ", ap.map_size);
    d.log("probe: firmware framebuffer offset ", p.fb_boot_off, " pitch ", p.fb_boot_pitch);
    if (p.fb_boot_off == ~0ull || p.fb_boot_bar != 2 || p.fb_boot_bpp != 32 || !bytes || p.fb_boot_off & (kPage - 1) ||
        p.fb_boot_off + bytes > ap.map_size) return d.fail("probe: no firmware framebuffer in the aperture");
    d.width = p.fb_boot_width, d.height = p.fb_boot_height, d.pitch = p.fb_boot_pitch, d.bpp = 32;
    d.fb_bytes = bytes;
    const auto fb = static_cast<uint32_t>(p.fb_boot_off);
    // Validate the firmware display before pool_init rewrites any GTT entries.
    if (d.snb()) {
        if (ap.map_size != ap.size || ap.size > (256u << 20)) return d.fail("probe: unsupported Sandy Bridge aperture");
        if (!snb_display_init(d, fb)) return false;
    }
    if (!forcewake_init(d)) return false;
    tiling_log(d); // before engines and fences are reset
    if (!engines_stop(d)) return d.fail("probe: an engine does not stop");
    if (!gtt_init(d, cfg_read(ring, d, reg::kCfgGmch), cfg_read(ring, d, reg::kCfgBdsm)) || !display_take(d, fb)) return false;
    // Neither engines nor planes use memory of an earlier driver now. They ignore the bus master bit.
    const int32_t kept = d.sys.dma_keep(d.bdf, true);
    if (kept == abi::kErrPerm) return d.fail("probe: another driver has the device");
    if (kept < 0) d.log("probe: memory is not kept after a crash, error ", static_cast<uint32_t>(-kept));
    if (!pool_init(d, fb, bytes, ap.map_size, usr::query_system_ram_bytes(ring))) return false;
    d.aperture = reinterpret_cast<volatile uint8_t*>(abi::pci_bar_va(p, 2)) + fb;
    d.pixels = reinterpret_cast<volatile uint32_t*>(d.aperture);
    return d.snb() ? display_make_linear(d, fb) : display_init(d);
}

void render_start(Device& d) {
    if (!rcs_init(d)) {
        add(d, " rcs failed: ");
        return add(d, d.status);
    }
    if (!render_init(d) || !rect_init(d)) {
        add(d, " rcs 3d failed: ");
        return add(d, d.status);
    }
    const auto text = d.hw_blit_mono1bpp; // the blitter needs no change of engines for text
    render_hook(d);
    if (text) d.hw_blit_mono1bpp = text;
    add(d, " rcs 3d");
}

// Shows the firmware's framebuffer, which is not the memory of a process, and gives each engine a second to finish.
void stop_hook(FbDev* self) {
    Device& d = dev(self);
    if (d.hw_cursor_move) (void)d.hw_cursor_move(self, 0, 0, false);
    const bool shown = !d.hw_set_scanout || d.hw_set_scanout(self, 0, true);
    Engine* const engines[] = {d.rcs, d.bcs};
    for (Engine* e : engines) if (e) (void)d.wait_for([&] { return engine_poll(*e, request_seqno(*e)); }, 1000000);
    const bool stopped = engines_stop(d);
    gt_stop(d);
    if (stopped && shown) (void)d.sys.dma_keep(d.bdf, false);
}

} // namespace
} // namespace gen6

FbDev* probe_intel_gen6_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    using namespace gen6;
    const Chip* chip = pinfo.vendor == abi::kPciVendIntel ? chip_for(pinfo.device) : nullptr;
    Device* dp = chip ? gpu::make<Device>() : nullptr;
    if (!dp) return nullptr;
    Device& d = *dp;
    d.sys.init(&ring);
    d.tag = "[intel-gen6] ";
    d.chip = chip;
    d.bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
    if (!start(ring, d, pinfo)) return nullptr; // its memory may be in the GTT already
    d.name = "intel-gen6";
    d.hw_present = true;
    clocks_init(d);
    d.power.clock_saving = true;
    rc6_enable(d, true);
    if (d.snb()) clock_floor(d, true);
    add(d, chip->name);
    add(d, " pool ");
    add(d, d.vram_bytes >> 20);
    add(d, blt_init(d) ? " MiB blt ok" : " MiB blt failed: ");
    if (!d.bcs || !d.bcs->ok) add(d, d.status);
    render_start(d);
    work_hook(d), fence_hook(d), sys_hooks(d), color_hooks(d);
    d.hw_info = d.info;
    power_hook(d);
    d.hw_stop = stop_hook;
    return dp;
}

} // namespace fb
