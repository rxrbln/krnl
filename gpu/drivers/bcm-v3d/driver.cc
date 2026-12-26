// Broadcom V3D render engine attached to the display of the SoC
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/platform.h"
#include "common/klog.h"
#include "common/lru_cache.h"
#include "common/pci_client.h"
#include "drivers/bcm-v3d/draw.h"
#include "drivers/bcm-v3d/pipe.h"
#include "drivers/bcm-v3d/selftest.h"
#include "drivers/fb_drv.h"

namespace fb {

namespace v3d {
Device g_dev;
}

using namespace v3d;

namespace {

bool fail(abi::IoRing& ring, const char* why) {
    usr::KlogLine(ring).s("bcm-v3d: ").s(why);
    return false;
}

bool bring_up(abi::IoRing& ring, FbDev& display, Device& d) {
    abi::PlatformDevInfo gpu{}, pm{}, mbox{};
    if (!usr::find_platform_dev(ring, abi::kPlatformBcmV3d, gpu)) return false;
    d.ring = &ring, d.display = &display;
    d.soc = soc_of(gpu.compat);
    if (!d.soc) return false; // another generation: bcm-vc4
    if (!gpu.mmio_va || gpu.mmio_size < d.soc->window) return fail(ring, "unknown device window");
    if (!usr::find_platform_dev(ring, abi::kPlatformBcmPm, pm) || !pm.mmio_va || pm.mmio_size < d.soc->pm_grafx + 4u)
        return fail(ring, "no power manager");
    if (d.soc->fw_clock && (!usr::find_platform_dev(ring, abi::kPlatformBcmVc4Disp, mbox) || !mbox.mmio_va))
        return fail(ring, "no firmware mailbox");
    d.win = static_cast<uintptr_t>(gpu.mmio_va), d.pm = static_cast<uintptr_t>(pm.mmio_va);
    d.mbox = static_cast<uintptr_t>(mbox.mmio_va), d.irq = gpu.irq;
    if (d.soc->asb && usr::mmio_le_r32(d.win + d.soc->asb + pm::kAsbBridgeId) != pm::kAsbBridgeMagic)
        return fail(ring, "no AXI bridge");
    if (d.soc->fw_clock && !dma_alloc(ring, pte::kPage, 0x40000000u, d.mbox_buf)) return fail(ring, "no mailbox buffer");
    if (!power_up(d)) return fail(ring, "power on failed");
    if (!read_ident(d)) {
        usr::KlogLine(ring).s("bcm-v3d: unexpected ident hub1=").x(d.id.hub[1]).s(" core0=").x(d.id.core[0]);
        return power_down(d, false), false;
    }
    log_ident(d);
    if (!mmu_init(d, usr::query_system_ram_bytes(ring))) return power_down(d, false), fail(ring, "no page table");
    // VA for the display memory first, so that its offsets are those of VRAM; mapped once vram_bus is known
    const uint64_t shown = (display.vram_bytes + pte::kPage - 1) & ~uint64_t{pte::kPage - 1};
    if (kVaBase + shown > d.va_bytes) return power_down(d, false), fail(ring, "display memory beyond the VA space");
    d.display_bytes = shown;
    const uint64_t heap = (kVaBase + d.display_bytes + pte::kSuperPage - 1) & ~uint64_t{pte::kSuperPage - 1};
    if (heap >= d.va_bytes || !d.va.init(heap, d.va_bytes - heap)) return power_down(d, false), fail(ring, "no VA space");
    d.irq_claimed = d.irq && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, d.irq, 0, 0, 0, 0x3d1)) == 0;
    if (!hw_init(d)) return power_down(d, false), fail(ring, "MMU setup failed");
    usr::KlogLine(ring).s("bcm-v3d: VA MiB ").u(static_cast<uint32_t>(d.va_bytes >> 20)).s(" display KiB ")
        .u(static_cast<uint32_t>(d.display_bytes >> 10)).s(d.irq_claimed ? " irq" : " polled");
    return true;
}

} // namespace

void attach_bcm_v3d(abi::IoRing& ring, FbDev& display) {
    g_dev.ready = bring_up(ring, display, g_dev);
    // No 3D for the display unless the binner, renderer, MMU and interrupt path work
    if (g_dev.ready && !selftest(g_dev, g_pipe.queue)) g_dev.ready = false;
    if (!g_dev.ready) return;
    attach_memory(display, g_dev);
    attach_draw(display);
    display.hw_3d_accel = display.hw_stencil = true;
    display.pipe_tex_vram = true;    // server memory is out of the GPU's reach
    display.pipe_native_only = true; // what the driver refuses is not drawn in software
    display.hw_info = "bcm-v3d";
}

} // namespace fb
