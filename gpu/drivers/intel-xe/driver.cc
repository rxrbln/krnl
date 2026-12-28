// Intel Xe driver probe: platform by device ID, MMIO and pcode checks, LMEM or stolen and GGTT setup, display and engines
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gt.h"
#include "drivers/intel-common/render.h"
#include "regs.h"
#include "core/mem.h"
#include "common/cmdline.h"

namespace fb {

namespace xe {
namespace {

constexpr uint64_t kDriverLmem = 32ull << 20;      // CPU-visible LMEM kept for driver objects and page tables
constexpr uint64_t kDriverGgtt = 16ull << 20;      // GGTT space kept for driver objects
constexpr uint64_t kPoolAlign = kBigPage;

// MTL: DSM is all the CPU-visible memory there is. The driver keeps a quarter of it, at least the 3D batch arena (16 MiB)
// with its contexts, rings and shader heap, at most half
uint64_t driver_lmem(const Device& d) {
    if (!d.mtl) return kDriverLmem;
    constexpr uint64_t kMin3d = 24ull << 20;
    const uint64_t dsm = d.lmem_bar - d.lmem_lo, half = dsm / 2 & ~(kBigPage - 1);
    uint64_t q = dsm / 4 & ~(kBigPage - 1);
    if (q < kMin3d) q = kMin3d < half ? kMin3d : half;
    return q < kDriverLmem ? q : kDriverLmem;
}

size_t put_dec(char* out, size_t p, uint64_t v) {
    char t[20];
    size_t n = 0;
    do {
        t[n++] = static_cast<char>('0' + (v % 10));
        v /= 10;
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

// Adopt a UEFI GOP framebuffer placed in BAR2: find the GGTT mapping the firmware display plane scans out
// and keep that address as the start of our pool, so drawing stays visible without programming the Xe2 display engine.
void adopt_gop_fb(Device& d, const abi::PciDevInfo& pinfo) {
    const uint64_t fw_off = pinfo.fb_boot_off, w = pinfo.fb_boot_width, h = pinfo.fb_boot_height;
    const uint64_t pitch = pinfo.fb_boot_pitch, bytes = pitch * h;
    if (fw_off == ~0ull || pinfo.fb_boot_bar != 2 || pinfo.fb_boot_bpp != 32 || !w || !h) return;
    if ((fw_off & (kPage - 1)) || pitch < w * 4 || (pitch & 3) || !bytes || bytes > d.lmem_size || fw_off > d.lmem_size - bytes ||
        fw_off > d.lmem_bar || bytes > d.lmem_bar - fw_off) {
        d.log("probe: firmware framebuffer at BAR2 offset ", fw_off, " is not usable");
        return;
    }
    const uint64_t pages = (bytes + kPage - 1) / kPage;
    constexpr uint64_t kEntryMask = 0x00003ffffffff000ull;
    const uint64_t entries = (kRegBytes - kGsmOffset) / 8, ggtt_bytes = entries * kPage;
    uint64_t gtt = ~0ull;
    for (uint64_t e = 0; e + pages <= entries; ++e) {
        const uint64_t pte = d.mmio.rd64(static_cast<uint32_t>(kGsmOffset + e * 8));
        if ((pte & 3) != 3 || (pte & kEntryMask) != fw_off) continue;
        bool ok = true;
        for (uint64_t i = 1; ok && i < pages; ++i) {
            const uint64_t q = d.mmio.rd64(static_cast<uint32_t>(kGsmOffset + (e + i) * 8));
            ok = (q & 3) == 3 && (q & kEntryMask) == fw_off + i * kPage;
        }
        if (ok) {
            gtt = e * kPage;
            break;
        }
    }
    if (gtt == ~0ull) {
        d.log("probe: firmware framebuffer found, but no GGTT scanout mapping");
        return;
    }
    if (!gtt) { // GGTT 0 stays unused: moving the plane needs the display engine
        d.log("probe: firmware framebuffer at GGTT 0, not adopted");
        return;
    }
    const uint64_t keep = d.mtl ? driver_lmem(d) : 0;
    if (d.lmem_size - fw_off <= keep) return;
    const uint64_t avail = d.lmem_size - fw_off - keep;
    uint64_t pool = avail < (256ull << 20) ? avail : (256ull << 20);
    pool &= ~(kBigPage - 1);
    if (pool < bytes) pool = (bytes + kPage - 1) & ~(kPage - 1);
    if (pool < bytes) return;
    if (gtt + pool > ggtt_bytes) pool = (ggtt_bytes - gtt) & ~(kPage - 1);
    if (pool < bytes) return;
    d.cpu_heap.reserve(fw_off, pool);
    d.scanout.lmem = fw_off, d.scanout.size = pool, d.scanout.gtt = gtt;
    d.gop_fb = true, d.gop_w = static_cast<uint32_t>(w), d.gop_h = static_cast<uint32_t>(h),
    d.gop_pitch = static_cast<uint32_t>(pitch);
    d.log("probe: adopting firmware framebuffer, lmem ", fw_off, " gtt ", gtt);
    d.log("probe: firmware framebuffer pool bytes ", pool);
}

// One CPU-visible, linearly GGTT-mapped pool behind FbDev::pixels for scanout and gpu-srv buffers.
bool pool_init(Device& d) {
    if (d.gop_fb) {
        if (!ggtt_map_at(d, d.scanout)) return d.fail("pool: firmware framebuffer mapping failed");
        d.log("pool: firmware framebuffer at lmem ", d.scanout.lmem, " gtt ", d.scanout.gtt);
        d.log("pool: firmware framebuffer bytes ", d.scanout.size);
        return true;
    }
    const uint64_t cpu = d.igpu ? d.lmem_end - d.region : d.lmem_bar - d.lmem_lo;
    uint64_t size = d.ggtt_size - 2 * kPage;
    if (cpu < size) size = cpu;
    if (d.mtl) { // the GGTT is not the limit: only the driver's LMEM comes off the DSM
        const uint64_t keep = driver_lmem(d), ggtt = d.ggtt_size - 2 * kPage - kDriverGgtt;
        if (cpu <= keep + kPoolAlign) return d.fail("pool: stolen memory too small");
        size = (cpu - keep < ggtt ? cpu - keep : ggtt) & ~(kPoolAlign - 1);
        d.scanout = lmem_alloc(d, size, kPoolAlign, true);
        if (!d.scanout || !ggtt_map(d, d.scanout, kPoolAlign)) return d.fail("pool: allocation failed");
        return true;
    }
    // The pool is GGTT-mapped page by page; keep it modest so boot stays fast (and under the 4 GiB GGTT window).
    if (d.bmg && size > (256ull << 20)) size = 256ull << 20;
    const uint64_t keep = driver_lmem(d) + (d.igpu ? 0 : kDriverGgtt); // integrated: the GGTT heap lies above the region
    if (size <= keep + kPoolAlign) return d.fail("pool: CPU-visible LMEM too small");
    size -= keep;
    size &= ~(kPoolAlign - 1);
    d.scanout = lmem_alloc(d, size, kPoolAlign, true);
    if (!d.scanout || !ggtt_map(d, d.scanout, kPoolAlign)) return d.fail("pool: allocation failed");
    return true;
}

} // namespace
} // namespace xe

FbDev* probe_intel_xe_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    using namespace xe;
    if (pinfo.vendor != abi::kPciVendIntel || !intel_xe_claims(pinfo.device)) return nullptr;
    const PlatformInfo* plat = platform_for(pinfo.device); // none: Meteor Lake, told apart by GMD_ID
    Device* dp = gpu::make<Device>();
    if (!dp) return nullptr;
    Device& d = *dp;
    d.sys.init(&ring);
    d.devid = pinfo.device;
    d.bdf = abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func);
    d.plat = plat;
    d.bmg = plat && plat->id == Platform::kBmg;
    d.igpu = plat && !plat->lmem;
    d.mtl = !plat;
    if (d.bmg) d.gfx = 2000, d.uc_mocs = 3;
    if (d.igpu) d.uc_mocs = 3;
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
    if (d.bmg) {
        const uint32_t vf_cap = d.rd(reg::kVfCap);
        d.vf = vf_cap != ~0u && (vf_cap & reg::kVfCapVf) != 0;
    }
    d.log(d.mtl ? "mtl" : plat->name, ~0ull, ": probe");
    d.log("probe: device ", pinfo.device, " BAR2 bytes ", d.lmem_bar);
    d.log("probe: bar0 flags ", pinfo.bar[0].flags, " bar2 flags ", pinfo.bar[2].flags);
    if (d.bmg && !d.vf) {
        if (d.vf) d.log("probe: Battlemage VF"); // GMD_ID is MBZ on VFs: queried from the GuC below (xe_pci.c read_gmdid)
        else d.log("probe: Battlemage GMD_ID ", d.rd(0x0d8c), " PF");
    }
    if (!(pinfo.bar[2].flags & abi::kPciBarWc)) d.log("probe: BAR2 is not write-combining, uploads are slow");
    if (d.mtl && !mtl_identify(d)) return nullptr;

    if (d.vf) {
        // VFs have no pcode or forcewake: GMD_ID, LMEM size and the GGTT slice come from the PF's GuC (sriov.cc)
        if (!vf_guc_init(d)) return nullptr;
    } else {
        // pcode reports uncore init complete; until then MMIO and LMEM accesses are blocked (xe_device.c:790-818).
        if (!mmio_alive(d)) {
            d.log("probe: MMIO not alive, FORCEWAKE_MT ", d.rd(reg::kForcewakeMt));
            return nullptr;
        }
        if (!d.mtl && !d.igpu && !pcode_wait_init(d, 10000)) {
            d.log("probe: pcode uncore init not ready, mailbox ", d.rd(reg::kPcodeMailbox),
                  " status ", d.rd(reg::kPcodeDg1Status));
            return nullptr;
        }
        if (!d.mtl && !d.igpu && !lmem_ready(d)) return nullptr;
    }
    fw_init(d);
    if (d.mtl && !mtl_topology(d)) return nullptr;
    if (d.vf) {
        // vf_guc_init() already issued VF_RESET; keep DMA memory pinned across crashes like PF.
        const int32_t kept = d.sys.dma_keep(d.bdf, true);
        if (kept == abi::kErrPerm) return d.fail("probe: another driver has the device"), nullptr;
        if (kept < 0) d.log("probe: memory is not kept after a crash, error ", static_cast<uint32_t>(-kept));
    } else if (engines_stop(d)) { // the display only reads LMEM: nothing uses memory of an earlier driver now
        const int32_t kept = d.sys.dma_keep(d.bdf, true);
        if (kept == abi::kErrPerm) return d.fail("probe: another driver has the device"), nullptr;
        if (kept < 0) d.log("probe: memory is not kept after a crash, error ", static_cast<uint32_t>(-kept));
    } else {
        d.log("probe: engines do not stop");
    }
    if (d.mtl ? !mtl_mem_init(d) : d.igpu ? !igpu_mem_init(d, pinfo, d.sys.ram_bytes()) : !lmem_init(d)) return nullptr;
    if (d.mtl && usr::cmdline_has(ring, "intel_xe_gop=1")) adopt_gop_fb(d, pinfo); // keep the firmware plane instead of a modeset
    if (d.bmg && !d.vf) {
        adopt_gop_fb(d, pinfo);
        // Keeping the firmware console takes priority while the Xe2 display engine is not implemented: if the
        // boot framebuffer is on this device but could not be adopted, let gpu-srv keep its boot-fb instead.
        if (!d.gop_fb && pinfo.fb_boot_off != ~0ull && !usr::cmdline_has(ring, "intel_xe_bmg=1")) {
            d.log("probe: keeping the firmware framebuffer (use intel_xe_bmg=1 to force headless)");
            return nullptr;
        }
    }
    if (!ggtt_init(d, d.igpu ? d.ggtt_size / kPage * 8 : kRegBytes - kGsmOffset) || !pool_init(d)) return nullptr;
    if (d.vf && !guc_ctb_init(d)) { // VF submission: CTB channel to the PF's GuC (guc.cc)
        (void)d.sys.dma_keep(d.bdf, false);
        return nullptr;
    }

    FbDev& b = d.base;
    b.name = "intel-xe";
    b.hw_present = true;
    b.bpp = 32;
    b.pixels = reinterpret_cast<volatile uint32_t*>(cpu_ptr(d, d.scanout.lmem));
    b.vram_bytes = d.scanout.size;
    set_info(d, d.mtl ? "mtl" : plat->name);
    set_info(d, d.mtl ? " stolen " : d.igpu ? " region " : " lmem ",
             (d.mtl ? d.lmem_size - d.lmem_lo : d.igpu ? d.lmem_end - d.region : d.lmem_size) >> 20, " MiB");
    set_info(d, " pool ", d.scanout.size >> 20, " MiB");

    if (!display_init(d)) {
        d.log("probe: display bring-up failed: ", ~0ull, d.status);
        return nullptr;
    }
    display_hook(d);
    set_info(d, " display ", b.width, "x");
    set_info(d, "", b.height);
    if (d.gop_fb || d.fw_pipe >= 0) set_info(d, " gop-fb");
    if (!display_connected(d)) set_info(d, " no monitor");
    if (d.vf) set_info(d, " vf");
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
        sysmem_hook(d);
        if (rcs_init(d)) {
            set_info(d, " rcs");
            if (d.bmg) {
                set_info(d, " 3d sw"); // Xe2 3D pipeline state not implemented yet: gpu-srv software fallback
            } else if (render_init(d) && rect_init(d)) {
                render_hook(d);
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
