// Intel Xe memory: DG1 LMEM layout from GSMBASE/DSMBASE, the GGTT region of integrated parts, heaps, GGTT mappings
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "xe.h"
#include "regs.h"

namespace fb::xe {

namespace {

// gen8_ggtt_pte_encode(): LMEM pages carry GEN12_GGTT_PTE_LM (intel_ggtt.c:281-291, intel_gtt.h:97-100).
// From 12.70 on GGTT PTEs select PAT0/PAT1 at bits 52/53 (xe_gtt_defs.h:9-10). Index 2 is XE_CACHE_WB on Xe2 for BOs in
// VRAM, and XE_CACHE_NONE on 12.70 for stolen memory (mtl_ggtt_pte_encode(), xe_pat.c).
constexpr uint64_t kGgttPresent = 1, kGgttLm = 2, kGgttAddrMask = 0x00003ffffffff000ull;
constexpr uint64_t kGgttPat1 = 1ull << 53;

// Integrated parts: address and present only (TGL vol 6 "Global GTT", "Page Table Entry").
uint64_t ggtt_pte(const Device& d, uint64_t lmem) {
    if (d.igpu) return (dev_addr(d, lmem) & kGgttAddrMask) | kGgttPresent;
    return (lmem & kGgttAddrMask) | kGgttLm | kGgttPresent | (d.gmd() ? kGgttPat1 : 0);
}

void set_ggtt(Device& d, uint64_t gtt, uint64_t pte) { d.mmio.wr64(static_cast<uint32_t>(kGsmOffset + (gtt >> 12) * 8), pte); }

void write_ptes(Device& d, uint64_t gtt, uint64_t lmem, uint64_t size) {
    for (uint64_t off = 0; off < size; off += kPage) set_ggtt(d, gtt + off, ggtt_pte(d, lmem + off));
}

bool in_region(const Device& d, const Mem& m) { return d.igpu && m.lmem >= d.region && m.lmem < d.lmem_end; }

// GGC GMS (TGL vol 2c "GMCH Graphics Control")
uint64_t gms_bytes(uint32_t gms) {
    if (gms <= 0x10) return uint64_t{gms} * (32ull << 20);
    if (gms == 0x20 || gms == 0x30 || gms == 0x40) return uint64_t{gms} / 0x10 * (512ull << 20);
    if (gms >= 0xf0 && gms <= 0xfe) return uint64_t{gms - 0xef} * (4ull << 20);
    return 0;
}

constexpr uint64_t kHawBytes = 1ull << 39;      // client host address width (TGL vol 6 "Page Table Entry")
constexpr uint64_t kMinRegion = 64ull << 20;   // pool, rings, contexts and page tables

void cache_flush([[maybe_unused]] const uint8_t* p, [[maybe_unused]] uint64_t n) {
#if defined(__i386__) || defined(__x86_64__)
    for (uint64_t i = 0; i < n; i += 64) asm volatile("clflush %0" : : "m"(p[i]));
    asm volatile("mfence" ::: "memory");
#endif
}

// Large allocations start on a large page, so that the PPGTT can map them with few entries.
uint64_t map_align(uint64_t size, uint64_t align) {
    const uint64_t least = size >= kBigPage ? kBigPage : kPage;
    return align < least ? least : align;
}

} // namespace

// LMEM is [0, GSMBASE) with the stolen DSM at its top; [0, 1 MiB) is legacy low memory
// (intel_region_lmem.c:153-254, i915_gem_stolen.c:930-992).
bool lmem_init(Device& d) {
    if (d.vf) { // the PF provisions the VF's LMEM through GuC: GSMBASE reads 0, no stolen memory (xe_vram.c tile_vram_size)
        d.lmem_size = d.vf_lmem_size;
        if (d.lmem_size <= 2 * kLmemReserved || d.lmem_size > (1ull << 46) || (d.lmem_size & (kPage - 1)))
            return d.fail("lmem: implausible VF LMEM size");
        d.gsm_base = d.lmem_size, d.dsm_base = 0;
        d.lmem_end = d.lmem_size;
        if (d.lmem_bar > d.lmem_end) d.lmem_bar = d.lmem_end;
        if (d.lmem_bar <= kLmemReserved) return d.fail("lmem: BAR2 window too small");
        if (!d.cpu_heap.init(kLmemReserved, d.lmem_bar - kLmemReserved)) return d.fail("lmem: heap init failed");
        if (d.lmem_end > d.lmem_bar && !d.gpu_heap.init(d.lmem_bar, d.lmem_end - d.lmem_bar))
            return d.fail("lmem: heap init failed");
        d.log("lmem: VF size ", d.lmem_size);
        d.log("lmem: CPU-visible bytes ", d.lmem_bar, " usable end ", d.lmem_end);
        return true;
    }
    d.gsm_base = d.mmio.rd64(reg::kGsmBase);
    d.dsm_base = d.mmio.rd64(reg::kDsmBase) & reg::kBdsmMask;
    d.lmem_size = d.gsm_base;
    if (d.lmem_size <= 2 * kLmemReserved || (d.lmem_size & (kPage - 1))) return d.fail("lmem: implausible GSMBASE");
    const uint64_t end = d.dsm_base > kLmemReserved && d.dsm_base < d.gsm_base ? d.dsm_base : d.gsm_base;
    d.lmem_end = end;
    if (d.lmem_bar > end) d.lmem_bar = end;
    if (d.lmem_bar <= kLmemReserved) return d.fail("lmem: BAR2 window too small");
    if (!d.cpu_heap.init(kLmemReserved, d.lmem_bar - kLmemReserved)) return d.fail("lmem: heap init failed");
    if (end > d.lmem_bar && !d.gpu_heap.init(d.lmem_bar, end - d.lmem_bar)) return d.fail("lmem: heap init failed");
    d.log("lmem: size ", d.lmem_size, " DSM ", d.dsm_base);
    d.log("lmem: CPU-visible bytes ", d.lmem_bar, " usable end ", end);
    return true;
}

// System pages behind the GGTT region [at, at + size); the engines and the aperture do not see dirty CPU lines.
bool igpu_region_alloc(Device& d, uint64_t at, uint64_t size) {
    const auto n = static_cast<uint32_t>(size / kPage);
    uint8_t* cpu = n && d.pages.resize(n) ? d.sys.dma_alloc(n, d.pages.data()) : nullptr;
    if (!cpu) return d.fail("stolen: no system memory for the region");
    for (uint64_t pa : d.pages)
        if (pa >= kHawBytes) return d.fail("stolen: system page above the address width");
    cache_flush(cpu, size);
    d.region = at, d.region_cpu = cpu;
    d.lmem_size = d.lmem_end = d.lmem_bar = at + size;
    return d.cpu_heap.init(at, size) || d.fail("stolen: heap init failed");
}

// Integrated parts: stolen memory from GGC/DSMBASE, the firmware framebuffer, and a region of the aperture beside it
// whose GGTT entries point to system pages. The CPU sees the region through the aperture like DG1 sees LMEM.
// Stolen memory beyond the framebuffer stays unused: its reserved parts are not documented (docs/intel-xe.md).
bool igpu_mem_init(Device& d, const abi::PciDevInfo& p, uint64_t ram) {
    const uint32_t ggc = d.rd(reg::kGgc), ggms = ggc >> reg::kGgcGgmsShift & 3;
    const uint64_t gsm = ggms ? (1ull << ggms) << 20 : 0;
    d.dsm_size = gms_bytes(ggc >> reg::kGgcGmsShift & 0xff);
    d.dsm_base = d.mmio.rd64(reg::kDsmBase) & reg::kBdsmMask;
    d.log("stolen: GGC ", ggc, " DSM ", d.dsm_base);
    if (!gsm || p.bar[0].map_size < kGsmOffset + gsm) return d.fail("stolen: no GTT memory (GGC GGMS)");
    d.ggtt_size = gsm / 8 * kPage;
    const uint64_t aperture = (p.bar[2].map_size < d.ggtt_size ? p.bar[2].map_size : d.ggtt_size) & ~(kPage - 1);

    const uint64_t fw = p.fb_boot_off, fw_bytes = (uint64_t{p.fb_boot_pitch} * p.fb_boot_height + kPage - 1) & ~(kPage - 1);
    if (fw != ~0ull && p.fb_boot_bar == 2 && p.fb_boot_bpp == 32 && fw_bytes && !(fw & (kPage - 1)) && fw < aperture &&
        fw_bytes <= aperture - fw) {
        bool present = true;
        for (uint64_t at = fw; present && at < fw + fw_bytes; at += kPage)
            present = d.mmio.rd64(static_cast<uint32_t>(kGsmOffset + (at >> 12) * 8)) & kGgttPresent;
        if (present) d.fw_gtt = fw, d.fw_bytes = fw_bytes;
        else d.log("stolen: firmware framebuffer without GGTT entries at ", fw);
    }
    // The larger part beside the firmware framebuffer; GGTT addresses below 2 MiB stay unused.
    uint64_t lo = kBigPage, hi = aperture & ~(kBigPage - 1);
    if (d.fw_bytes) {
        const uint64_t below = d.fw_gtt & ~(kBigPage - 1), above = (d.fw_gtt + d.fw_bytes + kBigPage - 1) & ~(kBigPage - 1);
        if (below > lo && below - lo >= (hi > above ? hi - above : 0)) hi = below;
        else lo = above;
    }
    uint64_t size = hi > lo ? hi - lo : 0;
    if (ram && size > ram / 8 && ram / 8 >= kMinRegion) size = ram / 8 & ~(kBigPage - 1);
    if (size < kMinRegion) return d.fail("stolen: aperture too small for the region");
    if (!igpu_region_alloc(d, lo, size)) return false;
    d.lmem_cpu = reinterpret_cast<volatile uint8_t*>(abi::pci_bar_va(p, 2)); // the CPU view: GMADR
    d.log("stolen: DSM bytes ", d.dsm_size, " GGTT bytes ", d.ggtt_size);
    d.log("stolen: region at ", lo, " bytes ", size);
    return true;
}

// The firmware framebuffer is no longer shown: its GGTT entries take the scratch page.
void igpu_fw_release(Device& d) {
    for (uint64_t at = d.fw_gtt; at < d.fw_gtt + d.fw_bytes; at += kPage) set_ggtt(d, at, ggtt_pte(d, d.scratch.lmem));
    ggtt_flush(d);
    d.fw_bytes = 0;
}

// The GSM window is the upper half of BAR0 (intel_ggtt.c:1181-1215); every PTE starts at a zeroed scratch page.
// GGTT offset 0 and the last page stay unused (pin_bias, scratch tail; intel_ggtt.c:861-958).
bool ggtt_init(Device& d, uint64_t gsm_bytes) {
    if (d.vf) { // the PF provisions the VF's GGTT slice through GuC: never touch PTEs outside it (vf_get_ggtt_info)
        const uint64_t max = (kRegBytes - kGsmOffset) / 8 * kPage;
        if (!d.vf_ggtt_size || d.vf_ggtt_start < kPage || (d.vf_ggtt_start & (kPage - 1)) ||
            (d.vf_ggtt_size & (kPage - 1)) || d.vf_ggtt_start > max || d.vf_ggtt_size > max - d.vf_ggtt_start)
            return d.fail("ggtt: implausible VF GGTT range");
        d.ggtt_size = d.vf_ggtt_size;
    } else {
        d.ggtt_size = gsm_bytes / 8 * kPage;
    }
    if (d.ggtt_size < 64 * kPage) return d.fail("ggtt: GSM window too small");
    if (d.igpu) write_ptes(d, d.region, d.region, d.lmem_end - d.region); // the aperture shows the region from now on
    d.scratch = lmem_alloc(d, kPage, kPage, true);
    if (!d.scratch) return d.fail("ggtt: no scratch page");
    for (uint64_t i = 0; i < kPage; i += 4) *reinterpret_cast<volatile uint32_t*>(cpu_ptr(d, d.scratch.lmem) + i) = 0;
    const uint64_t pte = ggtt_pte(d, d.scratch.lmem);
    const uint64_t lo = d.vf ? d.vf_ggtt_start : 0, hi = lo + d.ggtt_size;
    for (uint64_t at = lo; at < hi; at += kPage) {
        if (d.igpu && ((at >= d.region && at < d.lmem_end) || (at >= d.fw_gtt && at < d.fw_gtt + d.fw_bytes))) continue;
        set_ggtt(d, at, pte);
    }
    ggtt_flush(d);
    // DGFX WOPCM occupies the first 4 MiB of the GGTT (xe_ggtt_init_early sets ggtt_start = wopcm).
    // Integrated: the region maps itself, mappings of other memory go above it.
    const uint64_t start = d.vf ? lo : d.bmg ? 4ull << 20 : d.igpu ? d.lmem_end : kPage;
    if (!d.ggtt_heap.init(start, hi - start - kPage)) return d.fail("ggtt: heap init failed");
    if (d.gop_fb && !d.igpu) d.ggtt_heap.reserve(d.scanout.gtt, d.scanout.size);
    d.log("ggtt: size ", d.ggtt_size, " start ", start);
    return true;
}

Mem lmem_alloc(Device& d, uint64_t size, uint64_t align, bool cpu_visible) {
    Mem m;
    size = (size + kPage - 1) & ~(kPage - 1);
    align = map_align(size, align);
    uint64_t at = cpu_visible ? 0 : d.gpu_heap.alloc(size, align);
    if (!at) at = d.cpu_heap.alloc(size, align); // GPU-only requests fall back to the CPU-visible window
    if (!at) return m;
    m.lmem = at, m.size = size;
    return m;
}

void lmem_free(Device& d, Mem& m) {
    if (!m) return;
    if (m.sys) {
        d.base.hw_sys_give(&d.base, m.gtt - pool_gtt(d));
        m = Mem{};
        return;
    }
    if (m.pooled) {
        d.base.vram_give(&d.base, m.lmem - d.scanout.lmem, m.size);
        m = Mem{};
        return;
    }
    if (m.gtt) {
        if (!in_region(d, m)) {
            for (uint64_t off = 0; off < m.size; off += kPage) set_ggtt(d, m.gtt + off, ggtt_pte(d, d.scratch.lmem));
            ggtt_flush(d);
            d.ggtt_heap.release(m.gtt, m.size);
        }
        for (size_t i = 0; i < d.maps.size(); ++i)
            if (d.maps[i].gtt == m.gtt) {
                d.maps[i] = d.maps.back();
                d.maps.pop();
                break;
            }
        if (d.on_unmap) d.on_unmap(d, m);
    }
    (m.lmem < d.lmem_bar ? d.cpu_heap : d.gpu_heap).release(m.lmem, m.size);
    m = Mem{};
}

bool ggtt_map_at(Device& d, Mem& m) {
    if (!m || !m.gtt || (in_region(d, m) && m.gtt != m.lmem)) return false;
    if (!in_region(d, m)) write_ptes(d, m.gtt, m.lmem, m.size), ggtt_flush(d);
    if (!d.maps.push(m)) return false;
    return !d.on_map || d.on_map(d, m);
}

bool ggtt_map(Device& d, Mem& m, uint64_t align) {
    if (!m || m.gtt) return static_cast<bool>(m);
    if (in_region(d, m)) {
        m.gtt = m.lmem;
        return d.maps.push(m) && (!d.on_map || d.on_map(d, m));
    }
    const uint64_t at = d.ggtt_heap.alloc(m.size, map_align(m.size, align));
    if (!at) return false;
    m.gtt = at;
    write_ptes(d, m.gtt, m.lmem, m.size);
    ggtt_flush(d);
    if (!d.maps.push(m)) return false;
    return !d.on_map || d.on_map(d, m);
}

// The GSM is mapped uncached, no GFX_FLSH_CNTL write on DG1 (intel_ggtt.c:217-230); a read posts the PTE writes.
// Integrated parts flush the GUNIT TLB (TGL vol 2c "GFX_FLSH_CNT").
// Xe2 uses the GuC TLB invalidation descriptor registers when GuC isn't running (xe_guc_tlb_inval.c:92-97), 12.70
// GUC_TLB_INV_CR of both GTs (guc_ggtt_invalidate(), intel_ggtt.c:241-259).
void ggtt_flush(Device& d) {
    if (d.vf) { // post PTE writes within the VF's own GGTT slice, then invalidate GuC's GGTT TLB once CTB is up
        (void)d.mmio.rd(static_cast<uint32_t>(kGsmOffset + (d.vf_ggtt_start >> 12) * 8));
        if (d.guc_ready) (void)guc_tlb_invalidate(d, reg::kGucTlbInvalGuc);
        return;
    }
    (void)d.mmio.rd(kGsmOffset);
    if (d.igpu) d.wr(reg::kGfxFlshCnt, 1);
    if (d.mtl) {
        constexpr uint32_t kGucTlbInvCr = 0xcee8;
        const FwGuard fw(d, kFwGt | kFwMediaGt);
        d.wr(kGucTlbInvCr, 1);
        if (d.media) d.wr(kMediaGsi + kGucTlbInvCr, 1);
    }
    if (d.bmg) {
        const FwGuard fw(d, kFwGt);
        d.wr(0xcf80, 1u << 6); // PVC_GUC_TLB_INV_DESC1_INVALIDATE
        d.wr(0xcf7c, 1u);      // PVC_GUC_TLB_INV_DESC0_VALID
    }
}

// The driver's share of the CPU-visible window is small and serves the objects that stay.
Mem mem_alloc(Device& d, uint64_t bytes, bool cpu_visible) {
    if (!cpu_visible && bytes >= kBigPage && d.lmem_end <= d.lmem_bar) return Mem{};
    Mem m = lmem_alloc(d, bytes, kPage, cpu_visible);
    if (m && !ggtt_map(d, m)) lmem_free(d, m), m = Mem{};
    return m;
}

} // namespace fb::xe
