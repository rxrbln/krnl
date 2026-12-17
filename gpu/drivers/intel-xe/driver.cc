// Intel Xe-LP discrete (DG1) driver probe: MMIO and pcode checks, LMEM and GGTT setup, display and blitter bring-up
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gt.h"
#include "drivers/intel-common/render.h"
#include "regs.h"
#include "core/mem.h"

namespace fb {

namespace xe {
namespace {

constexpr uint64_t kRegBytes = 16ull << 20;        // BAR0: registers [0, 8 MiB), GSM [8 MiB, 16 MiB)
constexpr uint64_t kDriverLmem = 32ull << 20;      // CPU-visible LMEM kept for driver objects and page tables
constexpr uint64_t kDriverGgtt = 16ull << 20;      // GGTT space kept for driver objects
constexpr uint64_t kPoolAlign = kBigPage;

size_t put_dec(char* out, size_t p, uint64_t v) {
    char t[20];
    size_t n = 0;
    do {
        uint32_t r = 0;
        v = abi::divmod_u64_u32(v, 10, &r);
        t[n++] = static_cast<char>('0' + r);
    } while (v);
    while (n) out[p++] = t[--n];
    return p;
}

void set_info(Device& d, const char* a, uint64_t v = ~0ull, const char* b = nullptr) {
    size_t p = d.info_len;
    if (p + 64 > sizeof(d.info)) return;
    p = usr::append_str(d.info, p, a);
    if (v != ~0ull) p = put_dec(d.info, p, v);
    if (b) p = usr::append_str(d.info, p, b);
    d.info[p] = 0;
    d.info_len = p;
}

// sanity_check_mmio_access(): FORCEWAKE_MT reads all ones while the device is not accessible (intel_uncore.c:2501-2526).
bool mmio_alive(Device& d) {
    return d.wait_for([&] { return d.rd(reg::kForcewakeMt) != ~0u; }, 2000000);
}

// i915 refuses DG1 without LMEM_INIT: firmware trains the memory, the driver cannot (intel_uncore.c:2541-2551).
bool lmem_ready(Device& d) {
    if (d.rd(reg::kGuCntl) & reg::kGuCntlLmemInit) return true;
    d.log("lmem: GU_CNTL LMEM_INIT clear, local memory not initialized by the card firmware");
    d.log("lmem: GSC HECI2 FWSTS1 ", d.rd(reg::kDg1GscHeci2Base + reg::kHeciFwsts1), " FWSTS2 ",
          d.rd(reg::kDg1GscHeci2Base + reg::kHeciFwsts2));
    return d.fail("LMEM not initialized (GU_CNTL LMEM_INIT clear)");
}

// One CPU-visible, linearly GGTT-mapped pool behind FbDev::pixels for scanout and gpu-srv buffers.
bool pool_init(Device& d) {
    const uint64_t cpu = d.lmem_bar - kLmemReserved;
    uint64_t size = d.ggtt_size - 2 * kPage;
    if (cpu < size) size = cpu;
    if (size <= kDriverLmem + kDriverGgtt + kPoolAlign) return d.fail("pool: CPU-visible LMEM too small");
    size -= kDriverLmem + kDriverGgtt;
    size &= ~(kPoolAlign - 1);
    d.scanout = lmem_alloc(d, size, kPoolAlign, true);
    if (!d.scanout || !ggtt_map(d, d.scanout, kPoolAlign)) return d.fail("pool: allocation failed");
    return true;
}

} // namespace
} // namespace xe

FbDev* probe_intel_xe_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    using namespace xe;
    if (pinfo.vendor != abi::kPciVendIntel) return nullptr;
    Device* dp = gpu::make<Device>();
    if (!dp) return nullptr;
    Device& d = *dp;
    d.sys.init(&ring);
    d.devid = pinfo.device;
    d.bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
    if (!abi::pci_bar_va(pinfo, 0) || pinfo.bar[0].map_size < kRegBytes || !abi::pci_bar_va(pinfo, 2)) {
        d.log("probe: BAR0 address ", pinfo.bar[0].addr, " mapped ", pinfo.bar[0].map_size);
        d.log("probe: BAR2 address ", pinfo.bar[2].addr, " mapped ", pinfo.bar[2].map_size);
        d.log("probe: register or LMEM BAR without an address (firmware Above 4G Decoding off?)");
        gpu::destroy(dp);
        return nullptr;
    }
    d.mmio = Mmio(reinterpret_cast<volatile uint8_t*>(abi::pci_bar_va(pinfo, 0)));
    d.lmem_cpu = reinterpret_cast<volatile uint8_t*>(abi::pci_bar_va(pinfo, 2));
    d.lmem_bar = pinfo.bar[2].map_size;
    d.log("probe: DG1 device ", pinfo.device, " BAR2 bytes ", d.lmem_bar);
    if (!(pinfo.bar[2].flags & abi::kPciBarWc)) d.log("probe: BAR2 is not write-combining, uploads are slow");

    // pcode reports uncore init complete; until then MMIO and LMEM accesses are blocked (xe_device.c:790-818).
    if (!mmio_alive(d) || !pcode_wait_init(d, 10000)) {
        d.log("probe: MMIO or pcode uncore init not ready");
        return nullptr;
    }
    if (!lmem_ready(d)) return nullptr;
    fw_init(d);
    if (engines_stop(d)) { // the display only reads LMEM: nothing uses memory of an earlier driver now
        const int32_t kept = d.sys.dma_keep(d.bdf, true);
        if (kept == abi::kErrPerm) return d.fail("probe: another driver has the device"), nullptr;
        if (kept < 0) d.log("probe: memory is not kept after a crash, error ", static_cast<uint32_t>(-kept));
    } else {
        d.log("probe: engines do not stop");
    }
    if (!lmem_init(d) || !ggtt_init(d, kRegBytes - kGsmOffset) || !pool_init(d)) return nullptr;

    FbDev& b = d.base;
    b.name = "intel-xe";
    b.hw_present = true;
    b.bpp = 32;
    b.pixels = reinterpret_cast<volatile uint32_t*>(cpu_ptr(d, d.scanout.lmem));
    b.vram_bytes = d.scanout.size;
    set_info(d, "dg1 lmem ", d.lmem_size >> 20, " MiB");
    set_info(d, " pool ", d.scanout.size >> 20, " MiB");

    if (!display_init(d)) {
        d.log("probe: display bring-up failed: ", ~0ull, d.status);
        return nullptr;
    }
    display_hook(d);
    set_info(d, " display ", b.width, "x");
    set_info(d, "", b.height);
    if (!display_connected(d)) set_info(d, " no monitor");
    if (!gt_init(d)) {
        set_info(d, " gt failed: ");
        set_info(d, d.status);
    } else {
        if (blt_init(d)) {
            blt_hook(d);
            set_info(d, " blt");
        } else {
            set_info(d, " blt failed: ");
            set_info(d, d.status);
        }
        if (rcs_init(d)) {
            set_info(d, " rcs");
            if (render_init(d) && rect_init(d)) {
                render_hook(d);
                sysmem_hook(d);
                color_hooks(d);
                set_info(d, " 3d");
            } else {
                set_info(d, " 3d failed: ");
                set_info(d, d.status);
            }
        } else {
            set_info(d, " rcs failed: ");
            set_info(d, d.status);
        }
    }
    work_hook(d), fence_hook(d);
    d.status = "ok";
    set_info(d, " ok");
    b.hw_info = d.info;
    return &b;
}

} // namespace fb
