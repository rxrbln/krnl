// Intel Xe-LP discrete (DG1) driver probe: MMIO and pcode checks, LMEM and GGTT setup, display and blitter bring-up
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gt.h"
#include "drivers/intel-common/render.h"
#include "regs.h"
#include "core/mem.h"
#include "common/read_all.h"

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

bool cmdline_has(abi::IoRing& ring, const char* tag) {
    usr::Vec<char> text;
    if (!usr::read_all(ring, "/proc/cmdline", text)) return false;
    const size_t len = usr::cstr_len(tag);
    for (size_t i = 0; i + len < text.size(); ++i) {
        if (__builtin_memcmp(text.data() + i, tag, len) != 0) continue;
        const char prev = i ? text[i - 1] : ' ', next = text[i + len];
        if ((prev == ' ' || prev == '\n') && (next == ' ' || next == '\n' || next == '\0')) return true;
    }
    return false;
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
    uint64_t gtt = 0;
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
    if (!gtt) {
        d.log("probe: firmware framebuffer found, but no GGTT scanout mapping");
        return;
    }
    uint64_t pool = d.lmem_size - fw_off < (256ull << 20) ? d.lmem_size - fw_off : (256ull << 20);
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
    const uint64_t cpu = d.lmem_bar - kLmemReserved;
    uint64_t size = d.ggtt_size - 2 * kPage;
    if (cpu < size) size = cpu;
    // The pool is GGTT-mapped page by page; keep it modest so boot stays fast (and under the 4 GiB GGTT window).
    if (d.bmg && size > (256ull << 20)) size = 256ull << 20;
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
    d.bmg = pinfo.device == 0xE212u || pinfo.device == 0xE223u;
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
    if (d.bmg) d.vf = (d.rd(reg::kVfCap) & reg::kVfCapVf) != 0;
    d.log("probe: device ", pinfo.device, " BAR2 bytes ", d.lmem_bar);
    d.log("probe: bar0 flags ", pinfo.bar[0].flags, " bar2 flags ", pinfo.bar[2].flags);
    if (d.bmg) d.log("probe: Battlemage GMD_ID ", d.rd(0x0d8c), d.vf ? " VF" : " PF");
    if (!(pinfo.bar[2].flags & abi::kPciBarWc)) d.log("probe: BAR2 is not write-combining, uploads are slow");

    // pcode reports uncore init complete; until then MMIO and LMEM accesses are blocked (xe_device.c:790-818).
    if (!d.vf) {
        if (!mmio_alive(d)) {
            d.log("probe: MMIO not alive, FORCEWAKE_MT ", d.rd(reg::kForcewakeMt));
            return nullptr;
        }
        if (!pcode_wait_init(d, 10000)) {
            d.log("probe: pcode uncore init not ready, mailbox ", d.rd(reg::kPcodeMailbox),
                  " status ", d.rd(reg::kPcodeDg1Status));
            return nullptr;
        }
        if (!lmem_ready(d)) return nullptr;
    }
    fw_init(d);
    if (engines_stop(d)) { // the display only reads LMEM: nothing uses memory of an earlier driver now
        const int32_t kept = d.sys.dma_keep(d.bdf, true);
        if (kept == abi::kErrPerm) return d.fail("probe: another driver has the device"), nullptr;
        if (kept < 0) d.log("probe: memory is not kept after a crash, error ", static_cast<uint32_t>(-kept));
    } else {
        d.log("probe: engines do not stop");
    }
    if (!lmem_init(d)) return nullptr;
    if (d.bmg) {
        adopt_gop_fb(d, pinfo);
        // Keeping the firmware console takes priority while the Xe2 display engine is not implemented: if the
        // boot framebuffer is on this device but could not be adopted, let gpu-srv keep its boot-fb instead.
        if (!d.gop_fb && pinfo.fb_boot_off != ~0ull && !cmdline_has(ring, "intel_xe_bmg=1")) {
            d.log("probe: keeping the firmware framebuffer (use intel_xe_bmg=1 to force headless)");
            return nullptr;
        }
    }
    if (!ggtt_init(d, kRegBytes - kGsmOffset) || !pool_init(d)) return nullptr;

    FbDev& b = d.base;
    b.name = "intel-xe";
    b.hw_present = true;
    b.bpp = 32;
    b.pixels = reinterpret_cast<volatile uint32_t*>(cpu_ptr(d, d.scanout.lmem));
    b.vram_bytes = d.scanout.size;
    set_info(d, d.bmg ? "bmg lmem " : "dg1 lmem ", d.lmem_size >> 20, " MiB");
    set_info(d, " pool ", d.scanout.size >> 20, " MiB");

    if (!display_init(d)) {
        d.log("probe: display bring-up failed: ", ~0ull, d.status);
        return nullptr;
    }
    display_hook(d);
    set_info(d, " display ", b.width, "x");
    set_info(d, "", b.height);
    if (d.gop_fb) set_info(d, " gop-fb");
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
