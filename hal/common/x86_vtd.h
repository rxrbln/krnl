// Intel VT-d (DMA Remapping & Interrupt Remapping): ACPI DMAR parser, root/context tables,
// 3/4-level second-level page tables, IOTLB invalidation, fault reporting, and IRTE support.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "hal/hal.h"

namespace hal::x86 {

// Calls f(register base) for every DRHD remapping unit of the ACPI DMAR table.
template <class F> void vtd_units(const uint8_t* dmar, uint32_t len, F&& f) {
    for (uint32_t off = 48; dmar && off + 4u <= len;) {
        const uint8_t* e = dmar + off;
        const uint32_t type = e[0] | static_cast<uint32_t>(e[1]) << 8, n = e[2] | static_cast<uint32_t>(e[3]) << 8;
        if (n < 4u || n > len - off) return;
        uint64_t base = 0;
        for (uint32_t i = 0; type == 0u && n >= 16u && i < 8u; ++i) base |= static_cast<uint64_t>(e[8 + i]) << (8u * i);
        if (base) f(base);
        off += n;
    }
}

// Calls f(mmio_base, flags, segment) for every DRHD unit of the ACPI DMAR table.
template <class F> void vtd_drhds(const uint8_t* dmar, uint32_t len, F&& f) {
    for (uint32_t off = 48u; dmar && off + 4u <= len;) {
        const uint8_t* e = dmar + off;
        const uint16_t type = static_cast<uint16_t>(e[0]) | (static_cast<uint16_t>(e[1]) << 8);
        const uint16_t n = static_cast<uint16_t>(e[2]) | (static_cast<uint16_t>(e[3]) << 8);
        if (n < 4u || n > len - off) return;
        if (type == 0u && n >= 16u) {
            const uint8_t flags = e[4];
            const uint16_t seg = static_cast<uint16_t>(e[6]) | (static_cast<uint16_t>(e[7]) << 8);
            uint64_t base = 0;
            for (uint32_t i = 0; i < 8u; ++i) base |= static_cast<uint64_t>(e[8 + i]) << (8u * i);
            if (base != 0) f(base, flags, seg);
        }
        off += n;
    }
}

// Calls f(start_pa, end_pa, segment) for every RMRR unity-mapped region in ACPI DMAR.
template <class F> void vtd_rmrrs(const uint8_t* dmar, uint32_t len, F&& f) {
    for (uint32_t off = 48u; dmar && off + 4u <= len;) {
        const uint8_t* e = dmar + off;
        const uint16_t type = static_cast<uint16_t>(e[0]) | (static_cast<uint16_t>(e[1]) << 8);
        const uint16_t n = static_cast<uint16_t>(e[2]) | (static_cast<uint16_t>(e[3]) << 8);
        if (n < 4u || n > len - off) return;
        if (type == 1u && n >= 24u) {
            const uint16_t seg = static_cast<uint16_t>(e[6]) | (static_cast<uint16_t>(e[7]) << 8);
            uint64_t base = 0, limit = 0;
            for (uint32_t i = 0; i < 8u; ++i) base |= static_cast<uint64_t>(e[8 + i]) << (8u * i);
            for (uint32_t i = 0; i < 8u; ++i) limit |= static_cast<uint64_t>(e[16 + i]) << (8u * i);
            if (limit > base) f(base, limit + 1u, seg);
        }
        off += n;
    }
}

// Drivers hand physical addresses to their devices, which an active unit would reject. True if it was active.
inline bool vtd_disable(uint64_t base) {
    constexpr uint32_t kCommand = 0x18, kStatus = 0x1C, kProtected = 0x64;
    constexpr uint32_t kTranslation = 1u << 31, kInterrupts = 1u << 25, kPersistent = 0x96FFFFFFu;
    auto reg = [&](uint32_t off) -> volatile uint32_t& { return *reinterpret_cast<volatile uint32_t*>(base + off); };
    auto settle = [&](uint32_t off, uint32_t bit) { for (uint32_t i = 0; i < 1000000u && (reg(off) & bit); ++i) {} };
    uint32_t state = reg(kStatus);
    if (state == ~0u) return false;
    bool active = false;
    const uint32_t cap = reg(0x08);
    if ((cap & (3u << 5)) && (reg(kProtected) & 1u)) { // memory regions closed to DMA
        reg(kProtected) = reg(kProtected) & ~(1u << 31);
        settle(kProtected, 1u);
        active = true;
    }
    constexpr uint32_t kBits[] = {kTranslation, kInterrupts};
    for (const uint32_t bit : kBits) {
        if (!(state & bit)) continue;
        reg(kCommand) = state & kPersistent & ~bit;
        settle(kStatus, bit);
        state = reg(kStatus);
        active = true;
    }
    return active;
}

struct IntelVtd {
    static constexpr size_t   kMaxUnits      = 4u;
    static constexpr size_t   kMaxDomains    = 32u;
    static constexpr size_t   kMaxDomainBdfs = 32u;
    static constexpr size_t   kMaxBuses      = 256u;
    static constexpr size_t   kIrteEntries   = 256u; // 256 * 16B = 4 KiB (S=7 -> 2^(7+1)=256)

    // Register offsets
    static constexpr uint32_t kRegVer    = 0x00u;
    static constexpr uint32_t kRegCap    = 0x08u;
    static constexpr uint32_t kRegEcap   = 0x10u;
    static constexpr uint32_t kRegGcmd   = 0x18u;
    static constexpr uint32_t kRegGsts   = 0x1Cu;
    static constexpr uint32_t kRegRtaddr = 0x20u;
    static constexpr uint32_t kRegCcmd   = 0x28u;
    static constexpr uint32_t kRegFsts   = 0x34u;
    static constexpr uint32_t kRegFectl  = 0x38u;
    static constexpr uint32_t kRegPmEn   = 0x64u;
    static constexpr uint32_t kRegIrta   = 0xB8u;

    // GCMD/GSTS bits
    static constexpr uint32_t kGcmdTe    = 1u << 31; // Translation Enable
    static constexpr uint32_t kGcmdSrtp  = 1u << 30; // Set Root Table Pointer
    static constexpr uint32_t kGcmdWbf   = 1u << 27; // Write Buffer Flush
    static constexpr uint32_t kGcmdIre   = 1u << 25; // Interrupt Remapping Enable
    static constexpr uint32_t kGcmdSirtp = 1u << 24; // Set Interrupt Remap Table Pointer
    static constexpr uint32_t kGcmdPersist = 0x96FFFFFFu;

    // Second-level page table entry bits
    static constexpr uint64_t kSlRead  = 1ULL << 0;
    static constexpr uint64_t kSlWrite = 1ULL << 1;
    static constexpr uint64_t kSlAddrMask = 0x000FFFFFFFFFF000ULL;

    struct Unit {
        uint64_t mmio_pa = 0;
        uint64_t cap = 0;
        uint64_t ecap = 0;
        uint32_t iotlb_off = 0;
        uint32_t fro_off = 0;
        uint32_t nfr = 0;
        uint16_t segment = 0;
        uint8_t  flags = 0;
        bool     agaw48 = false;      // true = 4-level (48-bit), false = 3-level (39-bit)
        bool     has_pt = false;      // ECAP.PT pass-through context supported
        bool     has_rwbf = false;    // CAP.RWBF write-buffer flush required
        bool     has_ir = false;      // ECAP.IR interrupt remapping supported
        bool     coherent = false;    // ECAP.C page-walk coherence
        bool     te_enabled = false;
        bool     ir_enabled = false;
        uint64_t root_pa = 0;         // 4 KiB Root Table (256 * 16B)
        uint64_t irte_pa = 0;         // 4 KiB Interrupt Remapping Table (256 * 16B)
        uint64_t ctx_pa[kMaxBuses]{}; // private context tables only, never the shared default
    };

    struct Domain {
        bool     used = false;
        uint16_t did = 0;             // hardware Domain ID (1..kMaxDomains)
        uint64_t root_pa = 0;         // top-level SLPT page PA (PML4 if 4-level, PDPT if 3-level)
        bool     agaw48 = true;
        uint16_t bdfs[kMaxDomainBdfs]{};
        size_t   bdf_count = 0;
    };

    using AllocFn = hal::PhysAddr (*)();
    using FreeFn  = void (*)(hal::PhysAddr);

    Unit     units[kMaxUnits]{};
    size_t   unit_count = 0;
    Domain   domains[kMaxDomains]{};
    AllocFn  alloc_page = nullptr;
    FreeFn   free_page  = nullptr;
    uint64_t direct_base = 0;
    uint32_t faults = 0;
    uint16_t last_fault_bdf = 0;
    uint64_t last_fault_addr = 0;
    uint32_t last_fault_reason = 0;
    bool     ready = false;
    bool     ir_ready = false;

    void* ptr(uint64_t pa) const {
        return reinterpret_cast<void*>(direct_base + pa);
    }

    volatile uint32_t& reg32(const Unit& u, uint32_t off) const {
        return *reinterpret_cast<volatile uint32_t*>(direct_base + u.mmio_pa + off);
    }

    volatile uint64_t& reg64(const Unit& u, uint32_t off) const {
        return *reinterpret_cast<volatile uint64_t*>(direct_base + u.mmio_pa + off);
    }

    static void flush_cache_line(const void* p) {
        asm volatile("clflush (%0)" :: "r"(p) : "memory");
    }

    void flush_if_incoherent(const Unit& u, const void* p, size_t bytes) const {
        if (u.coherent) {
            asm volatile("mfence" ::: "memory");
            return;
        }
        const uintptr_t start = reinterpret_cast<uintptr_t>(p) & ~static_cast<uintptr_t>(63u);
        const uintptr_t end = reinterpret_cast<uintptr_t>(p) + bytes;
        for (uintptr_t a = start; a < end; a += 64u) flush_cache_line(reinterpret_cast<const void*>(a));
        asm volatile("mfence" ::: "memory");
    }

    bool wait_gsts(const Unit& u, uint32_t mask, uint32_t want) const {
        for (uint32_t i = 0; i < 2000000u; ++i) {
            if ((reg32(u, kRegGsts) & mask) == want) return true;
            asm volatile("pause" ::: "memory");
        }
        return false;
    }

    void write_buffer_flush(const Unit& u) const {
        if (!u.has_rwbf) return;
        const uint32_t st = reg32(u, kRegGsts) & kGcmdPersist;
        reg32(u, kRegGcmd) = st | kGcmdWbf;
        (void)wait_gsts(u, kGcmdWbf, 0u);
    }

    void invalidate_context_global(const Unit& u) const {
        write_buffer_flush(u);
        // ICC (bit 63) | CIRG = 01b (Global, bits 62:61)
        reg64(u, kRegCcmd) = (1ULL << 63) | (1ULL << 61);
        for (uint32_t i = 0; i < 2000000u; ++i) {
            if ((reg64(u, kRegCcmd) & (1ULL << 63)) == 0) break;
            asm volatile("pause" ::: "memory");
        }
    }

    void invalidate_iotlb_global(const Unit& u) const {
        if (u.iotlb_off == 0) return;
        write_buffer_flush(u);
        // IVT (bit 63) | IIRG = 01b (Global, bits 61:60) | DR (bit 49) | DW (bit 48)
        reg64(u, u.iotlb_off + 8u) = (1ULL << 63) | (1ULL << 60) | (1ULL << 49) | (1ULL << 48);
        for (uint32_t i = 0; i < 2000000u; ++i) {
            if ((reg64(u, u.iotlb_off + 8u) & (1ULL << 63)) == 0) break;
            asm volatile("pause" ::: "memory");
        }
    }

    void invalidate_iotlb_domain(const Unit& u, uint16_t did) const {
        if (u.iotlb_off == 0) return;
        write_buffer_flush(u);
        // IVT (bit 63) | IIRG = 10b (Domain-selective, bits 61:60) | DR/DW | DID (bits 47:32)
        const uint64_t val = (1ULL << 63) | (2ULL << 60) | (1ULL << 49) | (1ULL << 48) |
                             (static_cast<uint64_t>(did) << 32);
        reg64(u, u.iotlb_off + 8u) = val;
        for (uint32_t i = 0; i < 2000000u; ++i) {
            if ((reg64(u, u.iotlb_off + 8u) & (1ULL << 63)) == 0) break;
            asm volatile("pause" ::: "memory");
        }
    }

    uint64_t alloc_context_table(const Unit& u) {
        const hal::PhysAddr pa = alloc_page();
        if (pa == 0) return 0;
        auto* ctx = static_cast<uint64_t*>(ptr(pa));
        for (size_t i = 0; i < 512u; ++i) ctx[i] = 0;
        if (u.has_pt) {
            // Pre-populate all 256 dev/func entries on this bus as Pass-Through (TT=10b, P=1, AW=agaw)
            // so unclaimed devices on the same bus continue working safely.
            const uint64_t lo = (1ULL << 0) | (2ULL << 2); // Present=1, T=10b (Pass-Through)
            const uint64_t hi = (u.agaw48 ? 2ULL : 1ULL) | (1ULL << 8); // AW + DID=1
            for (size_t df = 0; df < 256u; ++df) {
                ctx[df * 2u] = lo;
                ctx[df * 2u + 1u] = hi;
            }
        }
        flush_if_incoherent(u, ctx, 4096u);
        return pa;
    }

    // Before translation starts, give every bus (including future hotplug buses)
    // the same immutable pass-through table. Strict mode keeps the boot bus
    // default only. Each remapping unit has its own address width and table.
    bool init_root(Unit& u, bool strict) {
        const uint64_t defaults = u.has_pt ? alloc_context_table(u) : 0;
        if (u.has_pt && !defaults) return false;
        auto* root = static_cast<uint64_t*>(ptr(u.root_pa));
        for (size_t bus = 0; bus < kMaxBuses; ++bus) {
            root[2 * bus] = defaults && (!strict || bus == 0) ? (defaults & ~0xFFFULL) | 1ULL : 0;
            root[2 * bus + 1] = 0;
        }
        flush_if_incoherent(u, root, 4096u);
        return true;
    }

    // Only private tables may be changed by attach_device and detach_device.
    bool ensure_bus_ctx(Unit& u, uint8_t bus) {
        if (u.ctx_pa[bus] != 0) return true;
        const uint64_t pa = alloc_context_table(u);
        if (!pa) return false;
        u.ctx_pa[bus] = pa;
        auto* root = static_cast<uint64_t*>(ptr(u.root_pa));
        root[bus * 2u] = (pa & ~0xFFFULL) | 1ULL; // Present=1
        root[bus * 2u + 1u] = 0;
        flush_if_incoherent(u, &root[bus * 2u], 16u);
        return true;
    }

    bool enable_translation(Unit& u) {
        if (u.te_enabled) return true;
        if (u.root_pa == 0) return false;
        // Program Root Table Address
        reg64(u, kRegRtaddr) = u.root_pa & ~0xFFFULL;
        const uint32_t st0 = reg32(u, kRegGsts) & kGcmdPersist;
        reg32(u, kRegGcmd) = st0 | kGcmdSrtp;
        if (!wait_gsts(u, kGcmdSrtp, kGcmdSrtp)) return false;
        invalidate_context_global(u);
        invalidate_iotlb_global(u);
        // Enable DMA translation
        const uint32_t st1 = reg32(u, kRegGsts) & kGcmdPersist;
        reg32(u, kRegGcmd) = st1 | kGcmdTe;
        if (!wait_gsts(u, kGcmdTe, kGcmdTe)) return false;
        u.te_enabled = true;
        return true;
    }

    void setup_interrupt_remapping(Unit& u) {
        if (!u.has_ir) return;
        const hal::PhysAddr pa = alloc_page();
        if (pa == 0) return;
        auto* irte = static_cast<uint64_t*>(ptr(pa));
        for (size_t i = 0; i < 512u; ++i) irte[i] = 0;
        flush_if_incoherent(u, irte, 4096u);
        u.irte_pa = pa;
        // S = 7 -> 2^(7+1) = 256 IRTE entries; EIME = 0 (legacy/xAPIC compatibility until switched)
        reg64(u, kRegIrta) = (pa & ~0xFFFULL) | 7ULL;
        const uint32_t st0 = reg32(u, kRegGsts) & kGcmdPersist;
        reg32(u, kRegGcmd) = st0 | kGcmdSirtp;
        if (!wait_gsts(u, kGcmdSirtp, kGcmdSirtp)) return;
        // Keep IRTE table programmed & ready; individual remapped IRQs can enable IRE via map_irq_remap().
        ir_ready = true;
    }

    // Re-program Intel VT-d root/IRTE pointers and re-enable DMA translation after ACPI S3/S4 resume.
    void resume() {
        if (!ready) return;
        for (size_t i = 0; i < unit_count; ++i) {
            Unit& u = units[i];
            if (u.has_ir && u.irte_pa != 0) {
                reg64(u, kRegIrta) = (u.irte_pa & ~0xFFFULL) | 7ULL;
                const uint32_t st0 = reg32(u, kRegGsts) & kGcmdPersist;
                reg32(u, kRegGcmd) = st0 | kGcmdSirtp;
                (void)wait_gsts(u, kGcmdSirtp, kGcmdSirtp);
            }
            if (u.te_enabled) {
                u.te_enabled = false;
                (void)enable_translation(u);
            }
        }
    }

    bool map_irq_remap(uint16_t slot, uint8_t vector, uint32_t dest_apic_id, uint16_t bdf) {
        if (!ir_ready || slot >= kIrteEntries) return false;
        bool any = false;
        for (size_t i = 0; i < unit_count; ++i) {
            Unit& u = units[i];
            if (!u.has_ir || u.irte_pa == 0) continue;
            auto* irte = static_cast<uint64_t*>(ptr(u.irte_pa));
            // Intel VT-d IRTE (Remapped format):
            // Lo: P(0)=1, FPD(1)=0, DM(2)=0(phys), RH(3)=0, TM(4)=0(edge), DLM(7:5)=000(fixed),
            //     V(23:16)=vector, DST(63:32)=dest_apic_id << 8 (xAPIC mode)
            const uint64_t lo = 1ULL | (static_cast<uint64_t>(vector) << 16) |
                                (static_cast<uint64_t>(dest_apic_id & 0xFFu) << 40);
            // Hi: SID(15:0)=bdf, SQ(17:16)=00 (verify all 16 bits), SVT(19:18)=01b (verify SID)
            const uint64_t hi = static_cast<uint64_t>(bdf) | (1ULL << 18);
            irte[slot * 2u] = lo;
            irte[slot * 2u + 1u] = hi;
            flush_if_incoherent(u, &irte[slot * 2u], 16u);
            any = true;
        }
        return any;
    }

    bool init(const uint8_t* dmar, uint32_t dmar_len, uint64_t identity_limit,
              AllocFn alloc_fn, FreeFn free_fn, uint64_t direct, bool strict) {
        alloc_page = alloc_fn;
        free_page = free_fn;
        direct_base = direct;
        unit_count = 0;
        ready = false;
        ir_ready = false;
        if (!dmar || dmar_len < 48u || !alloc_page || !free_page) return false;

        vtd_drhds(dmar, dmar_len, [&](uint64_t base, uint8_t flags, uint16_t seg) {
            if (unit_count >= kMaxUnits || base == 0 || base + 0x1000u > identity_limit) return;
            Unit& u = units[unit_count];
            u = Unit{};
            u.mmio_pa = base;
            u.flags = flags;
            u.segment = seg;
            const uint32_t ver = reg32(u, kRegVer);
            if (ver == 0u || ver == ~0u) return;
            u.cap = reg64(u, kRegCap);
            u.ecap = reg64(u, kRegEcap);
            const uint32_t sagaw = static_cast<uint32_t>((u.cap >> 8) & 0x1Fu);
            if ((sagaw & (1u << 2)) != 0u) u.agaw48 = true;       // 48-bit 4-level
            else if ((sagaw & (1u << 1)) != 0u) u.agaw48 = false; // 39-bit 3-level
            else return;
            u.has_rwbf = ((u.cap >> 4) & 1u) != 0u;
            u.fro_off = static_cast<uint32_t>(((u.cap >> 24) & 0x3FFu) * 16u);
            u.nfr = static_cast<uint32_t>(((u.cap >> 40) & 0xFFu) + 1u);
            u.coherent = (u.ecap & 1u) != 0u;
            u.has_ir = ((u.ecap >> 3) & 1u) != 0u;
            u.has_pt = ((u.ecap >> 6) & 1u) != 0u;
            u.iotlb_off = static_cast<uint32_t>(((u.ecap >> 8) & 0x3FFu) * 16u);

            // Disable any stale firmware translation/IR before programming fresh tables.
            (void)vtd_disable(direct_base + base);

            u.root_pa = alloc_page();
            if (u.root_pa == 0) return;
            if (!init_root(u, strict)) {
                free_page(u.root_pa);
                return;
            }
            if (u.has_pt) (void)enable_translation(u);
            setup_interrupt_remapping(u);
            ++unit_count;
        });

        ready = (unit_count > 0);
        return ready;
    }

    int32_t create_domain() {
        if (!ready) return -1;
        for (size_t i = 0; i < kMaxDomains; ++i) {
            if (domains[i].used) continue;
            const hal::PhysAddr root = alloc_page();
            if (root == 0) return -1;
            auto* p = static_cast<uint64_t*>(ptr(root));
            for (size_t k = 0; k < 512u; ++k) p[k] = 0;
            for (size_t u = 0; u < unit_count; ++u) flush_if_incoherent(units[u], p, 4096u);
            domains[i] = Domain{};
            domains[i].used = true;
            domains[i].did = static_cast<uint16_t>(i + 2u); // DID=1 reserved for pass-through
            domains[i].root_pa = root;
            bool all_agaw48 = true;
            for (size_t u = 0; u < unit_count; ++u) {
                if (!units[u].agaw48) all_agaw48 = false;
            }
            domains[i].agaw48 = all_agaw48;
            return static_cast<int32_t>(i);
        }
        return -1;
    }

    void free_slpt_level(uint64_t table_pa, int level) {
        if (table_pa == 0) return;
        if (level > 0) {
            const auto* entries = static_cast<const uint64_t*>(ptr(table_pa));
            for (size_t i = 0; i < 512u; ++i) {
                const uint64_t e = entries[i];
                if ((e & (kSlRead | kSlWrite)) == 0) continue;
                free_slpt_level(e & kSlAddrMask, level - 1);
            }
        }
        free_page(table_pa);
    }

    void destroy_domain(int32_t dom_id) {
        if (!ready || dom_id < 0 || static_cast<size_t>(dom_id) >= kMaxDomains) return;
        Domain& d = domains[dom_id];
        if (!d.used) return;
        while (d.bdf_count > 0) detach_device(d.bdfs[d.bdf_count - 1u]);
        free_slpt_level(d.root_pa, d.agaw48 ? 3 : 2);
        d = Domain{};
    }

    bool map_page_no_flush(int32_t dom_id, uint64_t iova, hal::PhysAddr pa, bool readable, bool writable) {
        if (!ready || dom_id < 0 || static_cast<size_t>(dom_id) >= kMaxDomains) return false;
        Domain& d = domains[dom_id];
        if (!d.used || d.root_pa == 0) return false;
        if ((iova & 0xFFFULL) != 0 || (pa & 0xFFFULL) != 0) return false;
        if ((iova >> (d.agaw48 ? 48 : 39)) != 0) return false;
        const int top_level = d.agaw48 ? 3 : 2;
        if (!d.agaw48 && iova >= (1ULL << 39)) return false;
        if (d.agaw48 && iova >= (1ULL << 48)) return false;

        uint64_t cur_pa = d.root_pa;
        for (int lvl = top_level; lvl > 0; --lvl) {
            const size_t idx = static_cast<size_t>((iova >> (12 + lvl * 9)) & 0x1FFu);
            auto* tbl = static_cast<uint64_t*>(ptr(cur_pa));
            if ((tbl[idx] & (kSlRead | kSlWrite)) == 0) {
                const hal::PhysAddr next = alloc_page();
                if (next == 0) return false;
                auto* np = static_cast<uint64_t*>(ptr(next));
                for (size_t k = 0; k < 512u; ++k) np[k] = 0;
                for (size_t u = 0; u < unit_count; ++u) flush_if_incoherent(units[u], np, 4096u);
                tbl[idx] = (next & kSlAddrMask) | kSlRead | kSlWrite;
                for (size_t u = 0; u < unit_count; ++u) flush_if_incoherent(units[u], &tbl[idx], 8u);
            }
            cur_pa = tbl[idx] & kSlAddrMask;
        }
        const size_t pte_idx = static_cast<size_t>((iova >> 12) & 0x1FFu);
        auto* pte = static_cast<uint64_t*>(ptr(cur_pa));
        uint64_t flags = 0;
        if (readable) flags |= kSlRead;
        if (writable) flags |= kSlWrite;
        pte[pte_idx] = (pa & kSlAddrMask) | flags;
        for (size_t u = 0; u < unit_count; ++u) flush_if_incoherent(units[u], &pte[pte_idx], 8u);
        return true;
    }

    bool map_page(int32_t dom_id, uint64_t iova, hal::PhysAddr pa, bool readable, bool writable) {
        if (!map_page_no_flush(dom_id, iova, pa, readable, writable)) return false;
        const uint16_t did = domains[dom_id].did;
        for (size_t u = 0; u < unit_count; ++u) {
            if (units[u].te_enabled) invalidate_iotlb_domain(units[u], did);
        }
        return true;
    }

    bool map_range(int32_t dom_id, uint64_t iova, hal::PhysAddr pa, size_t pages, bool readable, bool writable) {
        if (!ready || dom_id < 0 || static_cast<size_t>(dom_id) >= kMaxDomains) return false;
        Domain& d = domains[dom_id];
        if (!d.used || d.root_pa == 0) return false;
        if (pages == 0) return true;
        if ((iova & 0xFFFULL) != 0 || (pa & 0xFFFULL) != 0) return false;
        const uint64_t max_iova = 1ULL << (d.agaw48 ? 48 : 39);
        if (iova >= max_iova || pages > (max_iova - iova) / 4096ULL || pages > (~uint64_t{0} - pa) / 4096ULL) return false;
        bool ok = true;
        size_t mapped = 0;
        for (; mapped < pages; ++mapped) {
            if (!map_page_no_flush(dom_id, iova + mapped * 4096ULL, pa + mapped * 4096ULL, readable, writable)) {
                ok = false;
                break;
            }
        }
        if (mapped > 0) {
            const uint16_t did = d.did;
            for (size_t u = 0; u < unit_count; ++u) {
                if (units[u].te_enabled) invalidate_iotlb_domain(units[u], did);
            }
        }
        return ok;
    }

    void unmap_page_no_flush(int32_t dom_id, uint64_t iova) {
        if (!ready || dom_id < 0 || static_cast<size_t>(dom_id) >= kMaxDomains) return;
        Domain& d = domains[dom_id];
        if (!d.used || d.root_pa == 0) return;
        if ((iova & 0xFFFULL) != 0 || (iova >> (d.agaw48 ? 48 : 39)) != 0) return;
        const int top_level = d.agaw48 ? 3 : 2;
        uint64_t cur_pa = d.root_pa;
        for (int lvl = top_level; lvl > 0; --lvl) {
            const size_t idx = static_cast<size_t>((iova >> (12 + lvl * 9)) & 0x1FFu);
            const auto* tbl = static_cast<const uint64_t*>(ptr(cur_pa));
            if ((tbl[idx] & (kSlRead | kSlWrite)) == 0) return;
            cur_pa = tbl[idx] & kSlAddrMask;
        }
        const size_t pte_idx = static_cast<size_t>((iova >> 12) & 0x1FFu);
        auto* pte = static_cast<uint64_t*>(ptr(cur_pa));
        pte[pte_idx] = 0;
        for (size_t u = 0; u < unit_count; ++u) flush_if_incoherent(units[u], &pte[pte_idx], 8u);
    }

    void unmap_page(int32_t dom_id, uint64_t iova) {
        if (!ready || dom_id < 0 || static_cast<size_t>(dom_id) >= kMaxDomains) return;
        unmap_page_no_flush(dom_id, iova);
        const uint16_t did = domains[dom_id].did;
        for (size_t u = 0; u < unit_count; ++u) {
            if (units[u].te_enabled) invalidate_iotlb_domain(units[u], did);
        }
    }

    bool unmap_range(int32_t dom_id, uint64_t iova, size_t pages) {
        if (!ready || dom_id < 0 || static_cast<size_t>(dom_id) >= kMaxDomains) return false;
        Domain& d = domains[dom_id];
        if (!d.used || d.root_pa == 0) return false;
        if (pages == 0) return true;
        if ((iova & 0xFFFULL) != 0) return false;
        const uint64_t max_iova = 1ULL << (d.agaw48 ? 48 : 39);
        if (iova >= max_iova || pages > (max_iova - iova) / 4096ULL) return false;
        for (size_t i = 0; i < pages; ++i) unmap_page_no_flush(dom_id, iova + i * 4096ULL);
        const uint16_t did = d.did;
        for (size_t u = 0; u < unit_count; ++u) {
            if (units[u].te_enabled) invalidate_iotlb_domain(units[u], did);
        }
        return true;
    }

    bool is_device_attached(uint16_t bdf) const {
        for (size_t i = 0; i < kMaxDomains; ++i) {
            if (!domains[i].used) continue;
            for (size_t j = 0; j < domains[i].bdf_count; ++j)
                if (domains[i].bdfs[j] == bdf) return true;
        }
        return false;
    }

    bool attach_device(int32_t dom_id, uint16_t bdf) {
        if (!ready || dom_id < 0 || static_cast<size_t>(dom_id) >= kMaxDomains) return false;
        Domain& d = domains[dom_id];
        if (!d.used || d.bdf_count >= kMaxDomainBdfs || is_device_attached(bdf)) return false;
        const uint8_t bus = static_cast<uint8_t>(bdf >> 8);
        const uint8_t df = static_cast<uint8_t>(bdf & 0xFFu);

        for (size_t i = 0; i < unit_count; ++i) {
            Unit& u = units[i];
            if (!ensure_bus_ctx(u, bus)) return false;
        }
        for (size_t i = 0; i < unit_count; ++i) {
            Unit& u = units[i];
            auto* ctx = static_cast<uint64_t*>(ptr(u.ctx_pa[bus]));
            // Write hi (AGAW + DID) before setting Present=1 in lo so hardware never sees a half-written entry.
            const uint64_t lo = (d.root_pa & ~0xFFFULL) | 1ULL;
            const uint64_t hi = (d.agaw48 ? 2ULL : 1ULL) | (static_cast<uint64_t>(d.did) << 8);
            __atomic_store_n(&ctx[df * 2u], 0ULL, __ATOMIC_RELEASE);
            flush_if_incoherent(u, &ctx[df * 2u], 16u);
            if (u.te_enabled) invalidate_context_global(u);
            __atomic_store_n(&ctx[df * 2u + 1u], hi, __ATOMIC_RELEASE);
            __atomic_store_n(&ctx[df * 2u], lo, __ATOMIC_RELEASE);
            flush_if_incoherent(u, &ctx[df * 2u], 16u);
            if (!u.te_enabled && !enable_translation(u)) {
                // Roll back already-written context entries on translation enable failure.
                for (size_t r = 0; r <= i; ++r) {
                    Unit& ru = units[r];
                    auto* rctx = static_cast<uint64_t*>(ptr(ru.ctx_pa[bus]));
                    __atomic_store_n(&rctx[df * 2u], 0ULL, __ATOMIC_RELEASE);
                    __atomic_store_n(&rctx[df * 2u + 1u], 0ULL, __ATOMIC_RELEASE);
                    flush_if_incoherent(ru, &rctx[df * 2u], 16u);
                    if (ru.te_enabled) {
                        invalidate_context_global(ru);
                        invalidate_iotlb_domain(ru, d.did);
                    }
                }
                return false;
            }
            invalidate_context_global(u);
            invalidate_iotlb_domain(u, d.did);
        }
        d.bdfs[d.bdf_count++] = bdf;
        return true;
    }

    void detach_device(uint16_t bdf) {
        if (!ready) return;
        const uint8_t bus = static_cast<uint8_t>(bdf >> 8);
        const uint8_t df = static_cast<uint8_t>(bdf & 0xFFu);
        uint16_t old_did = 0;
        for (size_t i = 0; i < kMaxDomains; ++i) {
            Domain& d = domains[i];
            if (!d.used) continue;
            for (size_t j = 0; j < d.bdf_count; ++j) {
                if (d.bdfs[j] != bdf) continue;
                old_did = d.did;
                d.bdfs[j] = d.bdfs[--d.bdf_count];
                break;
            }
        }
        if (old_did == 0) return;
        for (size_t i = 0; i < unit_count; ++i) {
            Unit& u = units[i];
            if (u.ctx_pa[bus] == 0) continue;
            auto* ctx = static_cast<uint64_t*>(ptr(u.ctx_pa[bus]));
            // Block DMA on detach (Present=0) rather than reverting to unrestricted pass-through.
            __atomic_store_n(&ctx[df * 2u], 0ULL, __ATOMIC_RELEASE);
            __atomic_store_n(&ctx[df * 2u + 1u], 0ULL, __ATOMIC_RELEASE);
            flush_if_incoherent(u, &ctx[df * 2u], 16u);
            invalidate_context_global(u);
            invalidate_iotlb_domain(u, old_did);
        }
    }

    void poll_events() {
        if (!ready) return;
        for (size_t i = 0; i < unit_count; ++i) {
            Unit& u = units[i];
            const uint32_t fsts = reg32(u, kRegFsts);
            if ((fsts & 0x7Fu) == 0u) continue;
            if ((fsts & (1u << 1)) != 0u && u.fro_off != 0) {
                for (uint32_t r = 0; r < u.nfr && r < 16u; ++r) {
                    const uint32_t off = u.fro_off + r * 16u;
                    const uint64_t hi = reg64(u, off + 8u);
                    if ((hi & (1ULL << 63)) == 0) continue; // F bit not set
                    const uint64_t lo = reg64(u, off);
                    ++faults;
                    last_fault_addr = lo & ~0xFFFULL;
                    last_fault_bdf = static_cast<uint16_t>(hi & 0xFFFFu);
                    last_fault_reason = static_cast<uint32_t>((hi >> 32) & 0xFFu);
                    // Write 1 to F bit (bit 63) to clear the fault record.
                    reg64(u, off + 8u) = (1ULL << 63);
                }
            }
            // Clear sticky FSTS error bits (PFO, PPF, AFO, APF, IQE, ICE, ITE).
            reg32(u, kRegFsts) = fsts & 0x7Fu;
        }
    }
};

} // namespace hal::x86
