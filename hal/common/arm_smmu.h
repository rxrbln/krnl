// ARM SMMUv3 (System Memory Management Unit v3) driver: Linear Stream Table,
// Command/Event Queues, and 4-level Stage-2 AArch64 I/O page tables.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "hal/hal.h"

namespace hal::arm {

struct ArmSmmuv3 {
    static constexpr size_t   kMaxDomains    = 32u;
    static constexpr size_t   kMaxDomainSids = 32u;
    static constexpr uint32_t kSidLog2       = 8u;                 // 256 StreamIDs (256 * 64B = 16 KiB)
    static constexpr size_t   kMaxStreamIds  = 1u << kSidLog2;
    static constexpr uint32_t kQueueLog2     = 8u;                 // 256 entries (CMDQ: 4 KiB, EVTQ: 8 KiB)
    static constexpr size_t   kQueueEntries  = 1u << kQueueLog2;

    // SMMUv3 MMIO register offsets
    static constexpr uint32_t kRegIdr0          = 0x000u;
    static constexpr uint32_t kRegIdr1          = 0x004u;
    static constexpr uint32_t kRegCr0           = 0x020u;
    static constexpr uint32_t kRegCr0Ack        = 0x024u;
    static constexpr uint32_t kRegCr1           = 0x028u;
    static constexpr uint32_t kRegCr2           = 0x02Cu;
    static constexpr uint32_t kRegGerror        = 0x060u;
    static constexpr uint32_t kRegGerrorn       = 0x064u;
    static constexpr uint32_t kRegStrtabBase    = 0x080u;
    static constexpr uint32_t kRegStrtabBaseCfg = 0x088u;
    static constexpr uint32_t kRegCmdqBase      = 0x090u;
    static constexpr uint32_t kRegCmdqProd      = 0x098u;
    static constexpr uint32_t kRegCmdqCons      = 0x09Cu;
    static constexpr uint32_t kRegEvtqBase      = 0x0A0u;
    static constexpr uint32_t kRegEvtqProd      = 0x100A8u;
    static constexpr uint32_t kRegEvtqCons      = 0x100ACu;

    static constexpr uint32_t kCr0SmmuEn  = 1u << 0;
    static constexpr uint32_t kCr0EvtqEn  = 1u << 2;
    static constexpr uint32_t kCr0CmdqEn  = 1u << 3;

    // SMMUv3 command opcodes
    static constexpr uint64_t kCmdCfgiSte     = 0x03u;
    static constexpr uint64_t kCmdCfgiAll     = 0x04u;
    static constexpr uint64_t kCmdTlbiNsnhAll = 0x30u;
    static constexpr uint64_t kCmdSync        = 0x46u;

    // AArch64 Stage-2 descriptor bits (4 KiB granule)
    static constexpr uint64_t kS2Valid    = 1ULL << 0;
    static constexpr uint64_t kS2Table    = 1ULL << 1; // L0..L2 table / L3 page
    static constexpr uint64_t kS2AttrNorm = 0xFULL << 2; // Normal Inner/Outer WB
    static constexpr uint64_t kS2ApRead   = 1ULL << 6;
    static constexpr uint64_t kS2ApWrite  = 1ULL << 7;
    static constexpr uint64_t kS2ShInner  = 3ULL << 8;
    static constexpr uint64_t kS2Af       = 1ULL << 10;
    static constexpr uint64_t kS2AddrMask = 0x0000FFFFFFFFF000ULL;

    struct Domain {
        bool     used = false;
        uint16_t vmid = 0;
        uint64_t root_pa = 0;
        uint16_t sids[kMaxDomainSids]{};
        size_t   sid_count = 0;
    };

    using AllocFn = hal::PhysAddr (*)();
    using FreeFn  = void (*)(hal::PhysAddr);

    uint64_t mmio_va = 0;
    uint64_t strtab_pa = 0;
    uint64_t cmdq_pa = 0;
    uint64_t evtq_pa = 0;
    uint32_t cmdq_prod = 0;
    uint32_t evtq_cons = 0;
    uint64_t direct_base = 0;
    AllocFn  alloc_page = nullptr;
    FreeFn   free_page  = nullptr;
    Domain   domains[kMaxDomains]{};
    uint32_t faults = 0;
    uint16_t last_fault_sid = 0;
    uint64_t last_fault_addr = 0;
    uint32_t last_fault_code = 0;
    bool     ready = false;

    void* ptr(uint64_t pa) const { return reinterpret_cast<void*>(direct_base + pa); }

    volatile uint32_t& reg32(uint32_t off) const {
        return *reinterpret_cast<volatile uint32_t*>(mmio_va + off);
    }

    volatile uint64_t& reg64(uint32_t off) const {
        return *reinterpret_cast<volatile uint64_t*>(mmio_va + off);
    }

    static void dsb() {
#ifdef __aarch64__
        asm volatile("dsb ishst" ::: "memory");
#else
        asm volatile("" ::: "memory");
#endif
    }

    bool wait_cr0(uint32_t want) const {
        for (uint32_t i = 0; i < 2000000u; ++i) {
            if (reg32(kRegCr0Ack) == want) return true;
        }
        return false;
    }

    bool push_cmd(uint64_t w0, uint64_t w1) {
        if (!cmdq_pa) return false;
        const uint32_t idx = cmdq_prod & (kQueueEntries - 1u);
        auto* q = static_cast<uint64_t*>(ptr(cmdq_pa));
        q[idx * 2u] = w0;
        q[idx * 2u + 1u] = w1;
        dsb();
        cmdq_prod = (cmdq_prod + 1u) & ((1u << (kQueueLog2 + 1u)) - 1u);
        reg32(kRegCmdqProd) = cmdq_prod;
        for (uint32_t i = 0; i < 2000000u; ++i) {
            if ((reg32(kRegCmdqCons) & ((1u << (kQueueLog2 + 1u)) - 1u)) == cmdq_prod) return true;
        }
        return false;
    }

    void cmd_sync() {
        // CS=0 (SIG_NONE)
        (void)push_cmd(kCmdSync, 0);
    }

    void write_ste_abort(uint32_t sid) {
        auto* ste = static_cast<uint64_t*>(ptr(strtab_pa)) + static_cast<size_t>(sid) * 8u;
        // V=1 (bit 0), Config=0b000 (abort all transactions without fault storm)
        ste[0] = (1ULL << 0);
        dsb();
        for (size_t k = 1; k < 8u; ++k) ste[k] = 0;
        dsb();
    }

    void write_ste_bypass(uint32_t sid) {
        auto* ste = static_cast<uint64_t*>(ptr(strtab_pa)) + static_cast<size_t>(sid) * 8u;
        for (size_t k = 0; k < 8u; ++k) ste[k] = 0;
        // V=1 (bit 0), Config=0b100 (bypass, bits 3:1)
        ste[0] = (1ULL << 0) | (4ULL << 1);
        dsb();
    }

    void write_ste_stage2(uint32_t sid, uint16_t vmid, uint64_t s2ttb_pa) {
        auto* ste = static_cast<uint64_t*>(ptr(strtab_pa)) + static_cast<size_t>(sid) * 8u;
        // Invalidate DW0 before rewriting upper fields so live SMMU never observes partial STE.
        ste[0] = 0;
        dsb();
        for (size_t k = 1; k < 8u; ++k) ste[k] = 0;
        // DW2: S2VMID (bits 15:0), S2T0SZ=16 (48-bit IPA, bits 37:32), S2SL0=2 (start L0, bits 39:38),
        //      S2IR0=1 (WB, bits 41:40), S2OR0=1 (WB, bits 43:42), S2SH0=3 (IS, bits 45:44),
        //      S2TG=0 (4KiB, bits 47:46), S2PS=5 (48-bit PA, bits 50:48), S2AA64=1 (bit 51), S2R=1 (bit 58)
        ste[2] = static_cast<uint64_t>(vmid) |
                 (16ULL << 32) | (2ULL << 38) | (1ULL << 40) | (1ULL << 42) |
                 (3ULL << 44) | (0ULL << 46) | (5ULL << 48) | (1ULL << 51) | (1ULL << 58);
        // DW3: S2TTB (bits 51:4)
        ste[3] = s2ttb_pa & kS2AddrMask;
        dsb();
        // DW0: V=1, Config=0b110 (Stage-2 translate, Stage-1 bypass)
        ste[0] = (1ULL << 0) | (6ULL << 1);
        dsb();
    }

    // strtab_4pages_pa: 16 KiB contiguous (256 STEs), cmdq_pa: 4 KiB, evtq_2pages_pa: 8 KiB contiguous.
    bool init(uint64_t base_va, uint64_t strtab_4pages_pa, uint64_t cmd_pa, uint64_t evt_2pages_pa,
              AllocFn alloc_fn, FreeFn free_fn, uint64_t direct) {
        mmio_va = base_va;
        strtab_pa = strtab_4pages_pa;
        cmdq_pa = cmd_pa;
        evtq_pa = evt_2pages_pa;
        alloc_page = alloc_fn;
        free_page = free_fn;
        direct_base = direct;
        cmdq_prod = 0;
        evtq_cons = 0;
        ready = false;
        if (!mmio_va || !strtab_pa || !cmdq_pa || !evtq_pa || !alloc_page || !free_page) return false;

        // Ensure Stage-2 translation is supported (IDR0.S2P bit 0).
        const uint32_t idr0 = reg32(kRegIdr0);
        if ((idr0 & 1u) == 0u) return false;

        // Disable SMMU before configuring tables/queues.
        reg32(kRegCr0) = 0;
        if (!wait_cr0(0)) return false;

        // Set cacheability attributes (WB, inner-shareable) for tables and queues.
        reg32(kRegCr1) = (1u << 0) | (1u << 2) | (3u << 4) | (1u << 6) | (1u << 8) | (3u << 10);
        reg32(kRegCr2) = (1u << 2); // PTM=1

        // Initialize all StreamIDs to bypass so unattached devices keep operating safely.
        for (uint32_t s = 0; s < kMaxStreamIds; ++s) write_ste_bypass(s);

        // Linear Stream Table (FMT=0, LOG2SIZE=kSidLog2)
        reg64(kRegStrtabBase) = (strtab_pa & ~0x3FULL) | (1ULL << 62); // RA=1
        reg32(kRegStrtabBaseCfg) = kSidLog2;

        // Command Queue
        auto* cq = static_cast<uint64_t*>(ptr(cmdq_pa));
        for (size_t i = 0; i < 512u; ++i) cq[i] = 0;
        reg64(kRegCmdqBase) = (cmdq_pa & ~0x1FULL) | kQueueLog2 | (1ULL << 62);
        reg32(kRegCmdqProd) = 0;
        reg32(kRegCmdqCons) = 0;

        // Event Queue
        auto* eq = static_cast<uint64_t*>(ptr(evtq_pa));
        for (size_t i = 0; i < 1024u; ++i) eq[i] = 0;
        reg64(kRegEvtqBase) = (evtq_pa & ~0x1FULL) | kQueueLog2 | (1ULL << 62);
        reg32(kRegEvtqProd) = 0;
        reg32(kRegEvtqCons) = 0;
        dsb();

        // Enable CMDQ + EVTQ, invalidate all caches, then enable SMMU.
        reg32(kRegCr0) = kCr0CmdqEn | kCr0EvtqEn;
        if (!wait_cr0(kCr0CmdqEn | kCr0EvtqEn)) return false;
        (void)push_cmd(kCmdCfgiAll, 31ULL);
        (void)push_cmd(kCmdTlbiNsnhAll, 0);
        cmd_sync();

        reg32(kRegCr0) = kCr0SmmuEn | kCr0CmdqEn | kCr0EvtqEn;
        if (!wait_cr0(kCr0SmmuEn | kCr0CmdqEn | kCr0EvtqEn)) return false;
        ready = true;
        return true;
    }

    int32_t create_domain() {
        if (!ready) return -1;
        for (size_t i = 0; i < kMaxDomains; ++i) {
            if (domains[i].used) continue;
            const hal::PhysAddr root = alloc_page();
            if (root == 0) return -1;
            auto* p = static_cast<uint64_t*>(ptr(root));
            for (size_t k = 0; k < 512u; ++k) p[k] = 0;
            dsb();
            domains[i] = Domain{};
            domains[i].used = true;
            domains[i].vmid = static_cast<uint16_t>(i + 1u);
            domains[i].root_pa = root;
            return static_cast<int32_t>(i);
        }
        return -1;
    }

    void free_s2_level(uint64_t pa, int level) {
        if (pa == 0) return;
        if (level > 0) {
            const auto* t = static_cast<const uint64_t*>(ptr(pa));
            for (size_t i = 0; i < 512u; ++i) {
                if ((t[i] & (kS2Valid | kS2Table)) == (kS2Valid | kS2Table)) {
                    free_s2_level(t[i] & kS2AddrMask, level - 1);
                }
            }
        }
        free_page(pa);
    }

    void destroy_domain(int32_t dom_id) {
        if (!ready || dom_id < 0 || static_cast<size_t>(dom_id) >= kMaxDomains) return;
        Domain& d = domains[dom_id];
        if (!d.used) return;
        while (d.sid_count > 0) detach_device(d.sids[d.sid_count - 1u]);
        free_s2_level(d.root_pa, 3);
        d = Domain{};
    }

    bool map_page(int32_t dom_id, uint64_t iova, hal::PhysAddr pa, bool writable) {
        if (!ready || dom_id < 0 || static_cast<size_t>(dom_id) >= kMaxDomains) return false;
        Domain& d = domains[dom_id];
        if (!d.used || iova >= (1ULL << 48)) return false;
        uint64_t cur = d.root_pa;
        for (int lvl = 3; lvl > 0; --lvl) {
            const size_t idx = static_cast<size_t>((iova >> (12 + lvl * 9)) & 0x1FFu);
            auto* tbl = static_cast<uint64_t*>(ptr(cur));
            if ((tbl[idx] & kS2Valid) == 0) {
                const hal::PhysAddr next = alloc_page();
                if (next == 0) return false;
                auto* np = static_cast<uint64_t*>(ptr(next));
                for (size_t k = 0; k < 512u; ++k) np[k] = 0;
                dsb();
                tbl[idx] = (next & kS2AddrMask) | kS2Valid | kS2Table;
                dsb();
            }
            cur = tbl[idx] & kS2AddrMask;
        }
        const size_t idx = static_cast<size_t>((iova >> 12) & 0x1FFu);
        auto* pte = static_cast<uint64_t*>(ptr(cur));
        const bool was_valid = (pte[idx] & kS2Valid) != 0;
        pte[idx] = (pa & kS2AddrMask) | kS2Valid | kS2Table | kS2AttrNorm | kS2ShInner | kS2Af |
                   kS2ApRead | (writable ? kS2ApWrite : 0ULL);
        dsb();
        if (was_valid) {
            (void)push_cmd(kCmdTlbiNsnhAll, 0);
            cmd_sync();
        }
        return true;
    }

    void unmap_page(int32_t dom_id, uint64_t iova) {
        if (!ready || dom_id < 0 || static_cast<size_t>(dom_id) >= kMaxDomains) return;
        Domain& d = domains[dom_id];
        if (!d.used || iova >= (1ULL << 48)) return;
        uint64_t cur = d.root_pa;
        for (int lvl = 3; lvl > 0; --lvl) {
            const size_t idx = static_cast<size_t>((iova >> (12 + lvl * 9)) & 0x1FFu);
            const auto* tbl = static_cast<const uint64_t*>(ptr(cur));
            if ((tbl[idx] & kS2Valid) == 0) return;
            cur = tbl[idx] & kS2AddrMask;
        }
        const size_t idx = static_cast<size_t>((iova >> 12) & 0x1FFu);
        auto* pte = static_cast<uint64_t*>(ptr(cur));
        pte[idx] = 0;
        dsb();
        (void)push_cmd(kCmdTlbiNsnhAll, 0);
        cmd_sync();
    }

    bool is_device_attached(uint16_t sid) const {
        for (size_t i = 0; i < kMaxDomains; ++i) {
            if (!domains[i].used) continue;
            for (size_t j = 0; j < domains[i].sid_count; ++j)
                if (domains[i].sids[j] == sid) return true;
        }
        return false;
    }

    bool attach_device(int32_t dom_id, uint16_t sid) {
        if (!ready || dom_id < 0 || static_cast<size_t>(dom_id) >= kMaxDomains || sid >= kMaxStreamIds) return false;
        Domain& d = domains[dom_id];
        if (!d.used || d.sid_count >= kMaxDomainSids || is_device_attached(sid)) return false;
        write_ste_stage2(sid, d.vmid, d.root_pa);
        (void)push_cmd(kCmdCfgiSte | (static_cast<uint64_t>(sid) << 32), 1ULL); // Leaf=1
        (void)push_cmd(kCmdTlbiNsnhAll, 0);
        cmd_sync();
        d.sids[d.sid_count++] = sid;
        return true;
    }

    void detach_device(uint16_t sid) {
        if (!ready || sid >= kMaxStreamIds) return;
        for (size_t i = 0; i < kMaxDomains; ++i) {
            Domain& d = domains[i];
            if (!d.used) continue;
            for (size_t j = 0; j < d.sid_count; ++j) {
                if (d.sids[j] != sid) continue;
                d.sids[j] = d.sids[--d.sid_count];
                break;
            }
        }
        write_ste_abort(sid);
        (void)push_cmd(kCmdCfgiSte | (static_cast<uint64_t>(sid) << 32), 1ULL);
        (void)push_cmd(kCmdTlbiNsnhAll, 0);
        cmd_sync();
    }

    void poll_events() {
        if (!ready || !evtq_pa) return;
        const uint32_t prod = reg32(kRegEvtqProd) & ((1u << (kQueueLog2 + 1u)) - 1u);
        auto* q = static_cast<const uint64_t*>(ptr(evtq_pa));
        while (evtq_cons != prod) {
            const uint32_t idx = evtq_cons & (kQueueEntries - 1u);
            const uint64_t w0 = q[idx * 4u];
            const uint64_t w2 = q[idx * 4u + 2u];
            ++faults;
            last_fault_code = static_cast<uint32_t>(w0 & 0xFFu);
            last_fault_sid = static_cast<uint16_t>((w0 >> 32) & 0xFFFFu);
            last_fault_addr = w2;
            evtq_cons = (evtq_cons + 1u) & ((1u << (kQueueLog2 + 1u)) - 1u);
        }
        reg32(kRegEvtqCons) = evtq_cons;
    }
};

} // namespace hal::arm
