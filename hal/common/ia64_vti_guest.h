// Intel IA-64 VT-i hardware virtualization core (shadow TLB/VHPT, virtual Local SAPIC, privileged insn & MMIO emulation)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/vm.h"
#include "abi/vm_ia64.h"
#include "hal/hal.h"
#include "hw/ia64_vti.h"
#include "ia64_bundle.h"

#include <stddef.h>
#include <stdint.h>

namespace hal::ia64_vti {

using namespace hw::ia64_vti;

// ============================================================================
// World-Switch State Structs Shared with hal/ia64/vpc/vti.S
// ============================================================================
struct alignas(64) VtiHostState {
    uint64_t gp;           // 0x000: r1
    uint64_t r4;           // 0x008
    uint64_t r5;           // 0x010
    uint64_t r6;           // 0x018
    uint64_t r7;           // 0x020
    uint64_t sp;           // 0x028: r12
    uint64_t tp;           // 0x030: r13
    uint64_t b[6];         // 0x038..0x060: b0..b5
    uint64_t pr;           // 0x068
    uint64_t pfs;          // 0x070
    uint64_t unat;         // 0x078
    uint64_t lc;           // 0x080
    uint64_t ec;           // 0x088
    uint64_t fpsr;         // 0x090
    uint64_t rsc;          // 0x098
    uint64_t bsp;          // 0x0A0
    uint64_t bspstore;     // 0x0A8
    uint64_t rnat;         // 0x0B0
    uint64_t iva;          // 0x0B8
    uint64_t rr[8];        // 0x0C0..0x0F8
    uint64_t kr[8];        // 0x100..0x138
    uint64_t pta;          // 0x140: host cr.pta
    uint64_t pad_fpu;      // 0x148: keep host_fpu 16-byte aligned
    alignas(16) uint8_t host_fpu[20 * 16]; // 0x150..0x28F: callee-saved f2..f5, f16..f31
};

static_assert(offsetof(VtiHostState, gp) == 0x000u);
static_assert(offsetof(VtiHostState, sp) == 0x028u);
static_assert(offsetof(VtiHostState, b) == 0x038u);
static_assert(offsetof(VtiHostState, pr) == 0x068u);
static_assert(offsetof(VtiHostState, rsc) == 0x098u);
static_assert(offsetof(VtiHostState, iva) == 0x0B8u);
static_assert(offsetof(VtiHostState, rr) == 0x0C0u);
static_assert(offsetof(VtiHostState, kr) == 0x100u);
static_assert(offsetof(VtiHostState, pta) == 0x140u);
static_assert(offsetof(VtiHostState, host_fpu) == 0x150u);

struct alignas(64) VtiGuestState {
    uint64_t r[32];        // 0x000..0x0F8: r0..r31 (active bank in r[16..31])
    uint64_t b[8];         // 0x100..0x138: b0..b7
    uint64_t pr;           // 0x140
    uint64_t host_ipsr;    // 0x148: real hardware cr.ipsr (PSR.vm=1 | it/dt/rt=1 | ic=1 | i=1)
    uint64_t iip;          // 0x150
    uint64_t ifs;          // 0x158
    uint64_t ifa;          // 0x160
    uint64_t isr;          // 0x168
    uint64_t iim;          // 0x170
    uint64_t itir;         // 0x178
    uint64_t iipa;         // 0x180
    uint64_t iha;          // 0x188
    uint64_t pfs;          // 0x190
    uint64_t unat;         // 0x198
    uint64_t ccv;          // 0x1A0
    uint64_t lc;           // 0x1A8
    uint64_t ec;           // 0x1B0
    uint64_t fpsr;         // 0x1B8
    uint64_t rsc;          // 0x1C0
    uint64_t bsp;          // 0x1C8
    uint64_t bspstore;     // 0x1D0
    uint64_t rnat;         // 0x1D8
    uint64_t ndirty;       // 0x1E0
    uint64_t k_bsp_end;    // 0x1E8
    uint64_t k_rnat;       // 0x1F0
    uint64_t rse_buf_pa;   // 0x1F8
    uint64_t fpu_pa;       // 0x200
    uint64_t shadow_rr[8]; // 0x208..0x240: machine RR0..RR7 loaded for guest execution
    uint64_t kr[8];        // 0x248..0x280: ar.k0..ar.k7
    uint64_t exit_vec;     // 0x288: vector written by vti.S on exit
    uint64_t host_pa;      // 0x290: physical pointer to active VtiHostState
    uint64_t shadow_pta;   // 0x298: hardware shadow VHPT cr.pta (0 if disabled)
};

static_assert(offsetof(VtiGuestState, r) == 0x000u);
static_assert(offsetof(VtiGuestState, b) == 0x100u);
static_assert(offsetof(VtiGuestState, pr) == 0x140u);
static_assert(offsetof(VtiGuestState, host_ipsr) == 0x148u);
static_assert(offsetof(VtiGuestState, iip) == 0x150u);
static_assert(offsetof(VtiGuestState, pfs) == 0x190u);
static_assert(offsetof(VtiGuestState, rsc) == 0x1C0u);
static_assert(offsetof(VtiGuestState, rse_buf_pa) == 0x1F8u);
static_assert(offsetof(VtiGuestState, fpu_pa) == 0x200u);
static_assert(offsetof(VtiGuestState, shadow_rr) == 0x208u);
static_assert(offsetof(VtiGuestState, kr) == 0x248u);
static_assert(offsetof(VtiGuestState, exit_vec) == 0x288u);
static_assert(offsetof(VtiGuestState, host_pa) == 0x290u);
static_assert(offsetof(VtiGuestState, shadow_pta) == 0x298u);

// ============================================================================
// Platform / Hardware Abstraction Hooks (real VT-i HW on ia64, mockable on host)
// ============================================================================
struct HwOps {
    hal::PhysAddr (*alloc_page)() = nullptr;
    void          (*free_page)(hal::PhysAddr pa) = nullptr;
    void*         (*phys_ptr)(hal::PhysAddr pa) = nullptr;
    uint64_t      (*timer_now)() = nullptr;
    void          (*timer_set_next)(uint64_t deadline) = nullptr;
    uint32_t      (*cpu_id)() = nullptr;
    void          (*tlb_insert)(bool is_inst, uint64_t va, uint64_t pte, uint64_t ps_log2, uint64_t rr_val) = nullptr;
    void          (*tlb_purge_page)(uint64_t va, uint64_t ps_log2, uint64_t rr_val) = nullptr;
    void          (*tlb_purge_all)() = nullptr;
    void          (*icache_sync)(hal::PhysAddr pa, size_t len) = nullptr;
    int64_t       (*pal_vp_create)(hal::PhysAddr vpd_pa, uint64_t vmm_iva, uint64_t features) = nullptr;
    int64_t       (*pal_vp_save)(hal::PhysAddr vpd_pa) = nullptr;
    int64_t       (*pal_vp_restore)(hal::PhysAddr vpd_pa) = nullptr;
    uint64_t      (*vti_enter)(VtiGuestState* guest, VtiHostState* host) = nullptr;
    void          (*service_host_irq)() = nullptr;
    void          (*fpu_hi_load)(uint64_t fpu_hi_pa) = nullptr;
    void          (*fpu_hi_save)(uint64_t fpu_hi_pa) = nullptr;
    void          (*vhpt_pin)(uint64_t va, hal::PhysAddr pa, uint64_t rr_val) = nullptr;
    void          (*vhpt_hash)(uint64_t va, uint64_t pta, uint64_t rr_val, uint64_t* out_iha, uint64_t* out_tag) = nullptr;
};

// ============================================================================
// 4-Level Sparse Guest Physical Memory Map (48-bit GPA -> HPA, 4 KiB pages)
// ============================================================================
class GuestPhysMap {
public:
    static constexpr uint64_t kMaxGpa      = 1ULL << 44; // 16 TiB guest physical space
    static constexpr uint64_t kEntryValid  = 1ULL << 0;
    static constexpr uint64_t kEntryWrite  = 1ULL << 1;
    static constexpr uint64_t kEntryPaMask = ~0xFFFULL;

    bool init(const HwOps& ops) {
        ops_ = &ops;
        l0_pa_ = alloc_zero();
        return l0_pa_ != 0;
    }

    void destroy() {
        if (!ops_ || !l0_pa_) return;
        free_level(l0_pa_, 0);
        l0_pa_ = 0;
    }

    bool map(uint64_t gpa, hal::PhysAddr hpa, size_t pages, bool writable) {
        if (!ops_ || !l0_pa_ || (gpa & 0xFFFULL) != 0) return false;
        if (pages == 0) return true;
        if (gpa >= kMaxGpa || pages > (kMaxGpa - gpa) >> 12) return false;
        for (size_t p = 0; p < pages; ++p) {
            const uint64_t g = gpa + (static_cast<uint64_t>(p) << 12);
            const hal::PhysAddr h = hpa ? (hpa + (static_cast<uint64_t>(p) << 12)) : 0;
            if (!map_one(g, h, writable)) return false;
        }
        return true;
    }

    bool lookup(uint64_t gpa, hal::PhysAddr& out_hpa, bool& out_writable) const {
        if (!ops_ || !l0_pa_ || gpa >= kMaxGpa) return false;
        const uint64_t* t = ptr(l0_pa_);
        const uint32_t idx[4] = {
            static_cast<uint32_t>((gpa >> 39) & 0x1FFu),
            static_cast<uint32_t>((gpa >> 30) & 0x1FFu),
            static_cast<uint32_t>((gpa >> 21) & 0x1FFu),
            static_cast<uint32_t>((gpa >> 12) & 0x1FFu),
        };
        for (int lv = 0; lv < 3; ++lv) {
            const uint64_t next = t[idx[lv]];
            if (!next) return false;
            t = ptr(next);
        }
        const uint64_t leaf = t[idx[3]];
        if ((leaf & kEntryValid) == 0) return false;
        out_hpa = (leaf & kEntryPaMask) | (gpa & 0xFFFULL);
        out_writable = (leaf & kEntryWrite) != 0;
        return true;
    }

    // Find the largest valid IA-64 TLB page size (up to max_ps) covering gpa whose backing HPAs
    // are physically contiguous, naturally aligned, and have uniform write permissions.
    bool contiguous_span(uint64_t gpa, uint8_t max_ps, hal::PhysAddr& out_base_hpa,
                         bool& out_writable, uint8_t& out_ps) const {
        hal::PhysAddr hpa4k = 0;
        bool w4k = false;
        if (!lookup(gpa, hpa4k, w4k)) return false;

        static constexpr uint8_t kValidPs[] = {24u, 22u, 20u, 18u, 16u, 14u, 13u, 12u};
        for (uint8_t ps : kValidPs) {
            if (ps > max_ps) continue;
            if (ps == 12u) {
                out_base_hpa = hpa4k & kEntryPaMask;
                out_writable = w4k;
                out_ps = 12u;
                return true;
            }
            const uint64_t sz = 1ULL << ps;
            const uint64_t mask = sz - 1ULL;
            const uint64_t base_gpa = gpa & ~mask;
            hal::PhysAddr base_hpa = 0;
            bool base_w = false;
            if (!lookup(base_gpa, base_hpa, base_w)) continue;
            if ((base_hpa & mask) != 0 || base_w != w4k) continue;

            const uint64_t npages = sz >> 12;
            bool ok = true;
            for (uint64_t p = 0; p < npages;) {
                const uint64_t g = base_gpa + (p << 12);
                const uint64_t* t = leaf_table(g);
                if (!t) { ok = false; break; }
                const uint32_t start_i = static_cast<uint32_t>((g >> 12) & 0x1FFu);
                const uint64_t rem = npages - p;
                const uint32_t chunk = (512u - start_i) < rem ? (512u - start_i) : static_cast<uint32_t>(rem);
                const uint64_t expect_flags = kEntryValid | (base_w ? kEntryWrite : 0ULL);
                for (uint32_t i = 0; i < chunk; ++i) {
                    const uint64_t expect = (base_hpa + ((p + i) << 12)) | expect_flags;
                    if (t[start_i + i] != expect) { ok = false; break; }
                }
                if (!ok) break;
                p += chunk;
            }
            if (ok) {
                out_base_hpa = base_hpa;
                out_writable = base_w;
                out_ps = ps;
                return true;
            }
        }
        return false;
    }

    bool read_phys(uint64_t gpa, void* dst, size_t len) const {
        auto* out = static_cast<uint8_t*>(dst);
        while (len > 0) {
            hal::PhysAddr hpa = 0;
            bool w = false;
            if (!lookup(gpa, hpa, w)) return false;
            const size_t chunk = (0x1000u - static_cast<size_t>(gpa & 0xFFFu)) < len
                                 ? (0x1000u - static_cast<size_t>(gpa & 0xFFFu)) : len;
            memcpy(out, ops_->phys_ptr(hpa), chunk);
            out += chunk;
            gpa += chunk;
            len -= chunk;
        }
        return true;
    }

private:
    uint64_t* ptr(hal::PhysAddr pa) const { return static_cast<uint64_t*>(ops_->phys_ptr(pa)); }

    const uint64_t* leaf_table(uint64_t gpa) const {
        if (!ops_ || !l0_pa_ || gpa >= kMaxGpa) return nullptr;
        const uint64_t* t = ptr(l0_pa_);
        const uint32_t idx[3] = {
            static_cast<uint32_t>((gpa >> 39) & 0x1FFu),
            static_cast<uint32_t>((gpa >> 30) & 0x1FFu),
            static_cast<uint32_t>((gpa >> 21) & 0x1FFu),
        };
        for (int lv = 0; lv < 3; ++lv) {
            const uint64_t next = t[idx[lv]];
            if (!next) return nullptr;
            t = ptr(next);
        }
        return t;
    }

    hal::PhysAddr alloc_zero() const {
        const hal::PhysAddr pa = ops_->alloc_page();
        if (pa) memset(ops_->phys_ptr(pa), 0, 4096u);
        return pa;
    }

    bool map_one(uint64_t gpa, hal::PhysAddr hpa, bool writable) {
        uint64_t* t = ptr(l0_pa_);
        const uint32_t idx[4] = {
            static_cast<uint32_t>((gpa >> 39) & 0x1FFu),
            static_cast<uint32_t>((gpa >> 30) & 0x1FFu),
            static_cast<uint32_t>((gpa >> 21) & 0x1FFu),
            static_cast<uint32_t>((gpa >> 12) & 0x1FFu),
        };
        for (int lv = 0; lv < 3; ++lv) {
            if (!t[idx[lv]]) {
                if (!hpa) return true;
                const hal::PhysAddr np = alloc_zero();
                if (!np) return false;
                t[idx[lv]] = np;
            }
            t = ptr(t[idx[lv]]);
        }
        t[idx[3]] = hpa ? ((hpa & kEntryPaMask) | kEntryValid | (writable ? kEntryWrite : 0ULL)) : 0ULL;
        return true;
    }

    void free_level(hal::PhysAddr pa, int lv) {
        if (lv < 3) {
            const uint64_t* t = ptr(pa);
            for (uint32_t i = 0; i < 512u; ++i) {
                if (t[i]) free_level(t[i], lv + 1);
            }
        }
        ops_->free_page(pa);
    }

    const HwOps*  ops_ = nullptr;
    hal::PhysAddr l0_pa_ = 0;
};

// ============================================================================
// Per-vCPU Virtual TLB (8 ITRs, 8 DTRs, 128-entry TC, Short & Long VHPT Walk)
// ============================================================================
struct VtlbEntry {
    uint64_t vpn = 0;       // aligned VA (bits[60:ps])
    uint64_t pte = 0;       // guest PTE (PPN, P, MA, A, D, PL, AR)
    uint32_t rid = 0;       // 24-bit guest RID
    uint32_t key = 0;       // 24-bit protection key
    uint8_t  ps = 12;       // log2(page size), 12..28
    uint8_t  region = 0;    // VA[63:61]
    uint8_t  valid = 0;
    uint8_t  is_inst = 0;
};

class Vtlb {
public:
    static constexpr uint32_t kNumTr      = 8u;
    static constexpr uint32_t kTcSets     = 64u;  // 64 sets x 4 ways = 256 fast 4 KiB TC entries
    static constexpr uint32_t kTcWays     = 4u;
    static constexpr uint32_t kNumLargeTc = 16u;  // dedicated TC slots for large pages (ps > 12)

    void reset() {
        for (uint32_t i = 0; i < kNumTr; ++i) {
            itr_[i] = VtlbEntry{};
            dtr_[i] = VtlbEntry{};
        }
        purge_all_tc();
    }

    static uint8_t clamp_ps(uint64_t itir) {
        const uint8_t ps = static_cast<uint8_t>((itir >> kItirPsShift) & 0x3Fu);
        return (ps >= 12u && ps <= 28u) ? ps : 12u;
    }

    static uint32_t tc_set_index(uint64_t va, uint32_t rid) {
        return static_cast<uint32_t>(((va >> 12) ^ rid ^ (rid >> 6)) & (kTcSets - 1u));
    }

    static bool match_entry(const VtlbEntry& e, uint64_t va, uint32_t rid) {
        if (!e.valid || e.rid != rid || e.region != static_cast<uint8_t>(va >> 61)) return false;
        const uint64_t mask = (~0ULL << e.ps) & ((1ULL << 61) - 1ULL);
        return (va & mask) == e.vpn;
    }

    void insert_tr(bool is_inst, uint32_t slot, uint64_t va, uint64_t itir, uint64_t pte, uint32_t rid) {
        if (slot >= kNumTr) return;
        VtlbEntry& e = is_inst ? itr_[slot] : dtr_[slot];
        const uint8_t ps = clamp_ps(itir);
        const uint64_t mask = (~0ULL << ps) & ((1ULL << 61) - 1ULL);
        e.vpn = va & mask;
        e.pte = pte;
        e.rid = rid & 0xFFFFFFu;
        e.key = static_cast<uint32_t>((itir >> kItirKeyShift) & 0xFFFFFFu);
        e.ps = ps;
        e.region = static_cast<uint8_t>(va >> 61);
        e.valid = (pte & kPtePresent) != 0 ? 1u : 0u;
        e.is_inst = is_inst ? 1u : 0u;
    }

    void insert_tc(bool is_inst, uint64_t va, uint64_t itir, uint64_t pte, uint32_t rid) {
        const uint8_t ps = clamp_ps(itir);
        const uint64_t mask = (~0ULL << ps) & ((1ULL << 61) - 1ULL);
        const uint64_t vpn = va & mask;
        const uint8_t region = static_cast<uint8_t>(va >> 61);
        const uint32_t r24 = rid & 0xFFFFFFu;
        const uint8_t inst_b = is_inst ? 1u : 0u;

        VtlbEntry* target = nullptr;
        if (ps == 12u) {
            const uint32_t set = tc_set_index(va, r24);
            VtlbEntry* ways = tc_sets_[set];
            int free_w = -1;
            for (uint32_t w = 0; w < kTcWays; ++w) {
                if (ways[w].valid && ways[w].is_inst == inst_b &&
                    ways[w].rid == r24 && ways[w].region == region && ways[w].vpn == vpn) {
                    target = &ways[w];
                    break;
                }
                if (!ways[w].valid && free_w < 0) free_w = static_cast<int>(w);
            }
            if (!target) {
                const uint32_t w = (free_w >= 0) ? static_cast<uint32_t>(free_w) : (tc_way_rr_[set]++ & (kTcWays - 1u));
                target = &ways[w];
            }
        } else {
            int free_i = -1;
            for (uint32_t i = 0; i < kNumLargeTc; ++i) {
                if (large_tc_[i].valid && large_tc_[i].is_inst == inst_b &&
                    large_tc_[i].rid == r24 && large_tc_[i].region == region && large_tc_[i].vpn == vpn) {
                    target = &large_tc_[i];
                    break;
                }
                if (!large_tc_[i].valid && free_i < 0) free_i = static_cast<int>(i);
            }
            if (!target) {
                const uint32_t i = (free_i >= 0) ? static_cast<uint32_t>(free_i) : (large_cursor_++ % kNumLargeTc);
                target = &large_tc_[i];
            }
            const bool was_valid = target->valid != 0;
            const bool now_valid = (pte & kPtePresent) != 0;
            if (!was_valid && now_valid) ++large_valid_count_;
            else if (was_valid && !now_valid && large_valid_count_ > 0) --large_valid_count_;
        }

        target->vpn = vpn;
        target->pte = pte;
        target->rid = r24;
        target->key = static_cast<uint32_t>((itir >> kItirKeyShift) & 0xFFFFFFu);
        target->ps = ps;
        target->region = region;
        target->valid = (pte & kPtePresent) != 0 ? 1u : 0u;
        target->is_inst = inst_b;
    }

    void purge_all_tc() {
        for (uint32_t s = 0; s < kTcSets; ++s) {
            for (uint32_t w = 0; w < kTcWays; ++w) tc_sets_[s][w] = VtlbEntry{};
            tc_way_rr_[s] = 0;
        }
        for (uint32_t i = 0; i < kNumLargeTc; ++i) large_tc_[i] = VtlbEntry{};
        large_cursor_ = 0;
        large_valid_count_ = 0;
    }

    void purge_range(uint64_t va, uint8_t ps, uint32_t rid, bool include_tr, bool inst, bool data) {
        if (ps < 12u) ps = 12u;
        if (ps > 60u) ps = 60u;
        const uint64_t p_lo = va & ((~0ULL << ps) & ((1ULL << 61) - 1ULL));
        const uint64_t p_hi = p_lo + (1ULL << ps) - 1ULL;
        const uint8_t reg = static_cast<uint8_t>(va >> 61);
        const uint32_t r24 = rid & 0xFFFFFFu;
        auto overlaps = [&](const VtlbEntry& e) {
            if (!e.valid || e.rid != r24 || e.region != reg) return false;
            const uint64_t e_hi = e.vpn + (1ULL << e.ps) - 1ULL;
            return !(e_hi < p_lo || e.vpn > p_hi);
        };
        if (ps == 12u) {
            // Fast O(1) 4-way set lookup for single 4 KiB page purge
            const uint32_t set = tc_set_index(va, r24);
            for (uint32_t w = 0; w < kTcWays; ++w) {
                if ((tc_sets_[set][w].is_inst ? inst : data) && overlaps(tc_sets_[set][w])) tc_sets_[set][w].valid = 0;
            }
        } else {
            for (uint32_t s = 0; s < kTcSets; ++s) {
                for (uint32_t w = 0; w < kTcWays; ++w) {
                    if ((tc_sets_[s][w].is_inst ? inst : data) && overlaps(tc_sets_[s][w])) tc_sets_[s][w].valid = 0;
                }
            }
        }
        if (large_valid_count_ > 0) {
            for (uint32_t i = 0; i < kNumLargeTc; ++i) {
                if ((large_tc_[i].is_inst ? inst : data) && overlaps(large_tc_[i])) {
                    large_tc_[i].valid = 0;
                    if (large_valid_count_ > 0) --large_valid_count_;
                }
            }
        }
        if (include_tr) {
            if (inst) for (uint32_t i = 0; i < kNumTr; ++i) if (overlaps(itr_[i])) itr_[i].valid = 0;
            if (data) for (uint32_t i = 0; i < kNumTr; ++i) if (overlaps(dtr_[i])) dtr_[i].valid = 0;
        }
    }

    // IA-64 architected THASH (VHPT entry virtual address) for both short (8B) and long (32B) formats.
    static uint64_t compute_thash(uint64_t va, uint64_t pta, uint64_t rr) {
        const uint8_t rr_ps = static_cast<uint8_t>((rr >> kRrPsShift) & 0x3Fu);
        const uint8_t ps = (rr_ps >= 12u && rr_ps <= 28u) ? rr_ps : 12u;
        const uint8_t pta_sz = static_cast<uint8_t>((pta >> 2) & 0x3Fu);
        const uint8_t sz = (pta_sz >= 15u && pta_sz <= 60u) ? pta_sz : 15u;
        const uint64_t base = pta & (~0ULL << sz);
        if ((pta & kPtaVf) == 0) {
            // Short format: 8-byte entry indexed by VPN bits
            const uint64_t vpn = (va & ((1ULL << 61) - 1ULL)) >> ps;
            const uint64_t mask = (1ULL << (sz - 3u)) - 1ULL;
            return base | ((vpn & mask) << 3);
        }
        // Long format: 32-byte entry indexed by XOR hash of RID and VPN
        const uint64_t rid = (rr >> kRrRidShift) & 0xFFFFFFULL;
        const uint64_t vpn = (va & ((1ULL << 61) - 1ULL)) >> ps;
        const uint64_t idx = (vpn ^ rid ^ (rid >> 12)) & ((1ULL << (sz - 5u)) - 1ULL);
        return base | (idx << 5);
    }

    // IA-64 architected TTAG (Long-format VHPT tag)
    static uint64_t compute_ttag(uint64_t va, uint64_t rr) {
        const uint8_t rr_ps = static_cast<uint8_t>((rr >> kRrPsShift) & 0x3Fu);
        const uint8_t ps = (rr_ps >= 12u && rr_ps <= 28u) ? rr_ps : 12u;
        const uint64_t rid = (rr >> kRrRidShift) & 0xFFFFFFULL;
        const uint64_t vpn = (va & ((1ULL << 61) - 1ULL)) >> ps;
        // Tag bit 63 = 0 (valid); combine region + rid + vpn
        return (((va >> 61) & 7ULL) << 60) | (rid << 36) | (vpn & ((1ULL << 36) - 1ULL));
    }

    bool lookup(uint64_t va, uint64_t rr, uint64_t pta, bool is_inst,
                const GuestPhysMap* phys_map, uint64_t& out_gpa, uint64_t& out_pte, uint8_t& out_ps,
                uint32_t* out_key = nullptr) const {
        const uint32_t rid = static_cast<uint32_t>((rr >> kRrRidShift) & 0xFFFFFFu);
        const VtlbEntry* trs = is_inst ? itr_ : dtr_;
        for (uint32_t i = 0; i < kNumTr; ++i) {
            if (match_entry(trs[i], va, rid)) {
                const uint64_t off_mask = (1ULL << trs[i].ps) - 1ULL;
                out_gpa = ((trs[i].pte & kPtePpnMask) & ~off_mask) | (va & off_mask);
                out_pte = trs[i].pte;
                out_ps = trs[i].ps;
                if (out_key) *out_key = trs[i].key;
                return true;
            }
        }
        // Fast O(1) 4-way set-associative lookup for 4 KiB TC entries
        const uint8_t inst_b = is_inst ? 1u : 0u;
        const VtlbEntry* ways = tc_sets_[tc_set_index(va, rid)];
        for (uint32_t w = 0; w < kTcWays; ++w) {
            if (ways[w].is_inst == inst_b && match_entry(ways[w], va, rid)) {
                const uint64_t off_mask = (1ULL << ways[w].ps) - 1ULL;
                out_gpa = ((ways[w].pte & kPtePpnMask) & ~off_mask) | (va & off_mask);
                out_pte = ways[w].pte;
                out_ps = ways[w].ps;
                if (out_key) *out_key = ways[w].key;
                return true;
            }
        }
        // Large-page TC entries (ps > 12), skipped in 0 cycles when empty
        if (large_valid_count_ > 0) {
            for (uint32_t i = 0; i < kNumLargeTc; ++i) {
                if (large_tc_[i].is_inst == inst_b && match_entry(large_tc_[i], va, rid)) {
                    const uint64_t off_mask = (1ULL << large_tc_[i].ps) - 1ULL;
                    out_gpa = ((large_tc_[i].pte & kPtePpnMask) & ~off_mask) | (va & off_mask);
                    out_pte = large_tc_[i].pte;
                    out_ps = large_tc_[i].ps;
                    if (out_key) *out_key = large_tc_[i].key;
                    return true;
                }
            }
        }
        // Optional guest hardware VHPT walk (when both cr.pta.ve and rr.ve are enabled)
        if (phys_map && (pta & kPtaVe) != 0 && (rr & kRrVe) != 0) {
            const uint64_t iha = compute_thash(va, pta, rr);
            // Translate VHPT address via DTR or Region-7 identity
            uint64_t vhpt_gpa = 0;
            bool ok_va = false;
            for (uint32_t i = 0; i < kNumTr; ++i) {
                if (dtr_[i].valid && dtr_[i].region == static_cast<uint8_t>(iha >> 61)) {
                    const uint64_t m = (~0ULL << dtr_[i].ps) & ((1ULL << 61) - 1ULL);
                    if ((iha & m) == dtr_[i].vpn) {
                        const uint64_t om = (1ULL << dtr_[i].ps) - 1ULL;
                        vhpt_gpa = ((dtr_[i].pte & kPtePpnMask) & ~om) | (iha & om);
                        ok_va = true;
                        break;
                    }
                }
            }
            if (!ok_va && (iha >> 61) >= 6u) {
                vhpt_gpa = iha & kPhysAddrMask;
                ok_va = true;
            }
            if (ok_va) {
                if ((pta & kPtaVf) == 0) {
                    uint64_t pte = 0;
                    if (phys_map->read_phys(vhpt_gpa, &pte, 8) && (pte & kPtePresent) != 0) {
                        const uint8_t rr_ps = static_cast<uint8_t>((rr >> kRrPsShift) & 0x3Fu);
                        out_ps = (rr_ps >= 12u && rr_ps <= 28u) ? rr_ps : 12u;
                        const uint64_t om = (1ULL << out_ps) - 1ULL;
                        out_gpa = ((pte & kPtePpnMask) & ~om) | (va & om);
                        out_pte = pte;
                        if (out_key) *out_key = 0u;
                        return true;
                    }
                } else {
                    uint64_t ent[4]{};
                    if (phys_map->read_phys(vhpt_gpa, ent, 32) && (ent[0] & kPtePresent) != 0 &&
                        (ent[2] & (1ULL << 63)) == 0 && ent[2] == compute_ttag(va, rr)) {
                        out_ps = clamp_ps(ent[1]);
                        const uint64_t om = (1ULL << out_ps) - 1ULL;
                        out_gpa = ((ent[0] & kPtePpnMask) & ~om) | (va & om);
                        out_pte = ent[0];
                        if (out_key) *out_key = static_cast<uint32_t>((ent[1] >> kItirKeyShift) & 0xFFFFFFu);
                        return true;
                    }
                }
            }
        }
        return false;
    }

    const VtlbEntry* itr(uint32_t i) const { return i < kNumTr ? &itr_[i] : nullptr; }
    const VtlbEntry* dtr(uint32_t i) const { return i < kNumTr ? &dtr_[i] : nullptr; }

private:
    VtlbEntry itr_[kNumTr]{};
    VtlbEntry dtr_[kNumTr]{};
    VtlbEntry tc_sets_[kTcSets][kTcWays]{};
    uint8_t   tc_way_rr_[kTcSets]{};
    VtlbEntry large_tc_[kNumLargeTc]{};
    uint32_t  large_cursor_ = 0;
    uint32_t  large_valid_count_ = 0;
};

// ============================================================================
// Virtual Local SAPIC (256-vector IRR/ISR, TPR priority, IVR, EOI, VHPI, ITM)
// ============================================================================
class Vlsapic {
public:
    void reset(Vpd* vpd, uint32_t vcpu_id) {
        memset(visr_, 0, sizeof(visr_));
        itc_offset_ = 0;
        if (!vpd) return;
        vpd->vcr[kCrLid] = static_cast<uint64_t>(vcpu_id & 0xFFu) << 24;
        vpd->vcr[kCrTpr] = 0;
        vpd->vcr[kCrIvr] = kSpuriousVec;
        vpd->vcr[kCrIrr0] = vpd->vcr[kCrIrr1] = vpd->vcr[kCrIrr2] = vpd->vcr[kCrIrr3] = 0;
        vpd->vcr[kCrItv] = 1ULL << 16; // masked
        vpd->vcr[kCrPmv] = 1ULL << 16;
        vpd->vcr[kCrCmcv] = 1ULL << 16;
        vpd->vcr[kCrLrr0] = 1ULL << 16;
        vpd->vcr[kCrLrr1] = 1ULL << 16;
        vpd->vhpi = kSpuriousVec;
    }

    static int highest_bit(const uint64_t bm[4]) {
        for (int w = 3; w >= 0; --w) {
            if (bm[w]) return w * 64 + (63 - __builtin_clzll(bm[w]));
        }
        return -1;
    }

    void set_vector(Vpd& vpd, uint8_t vec) {
        if (vec < 16u && vec != 2u) return; // 0..15 reserved except NMI=2
        vpd.vcr[kCrIrr0 + (vec >> 6)] |= (1ULL << (vec & 63u));
        update_vhpi(vpd);
    }

    void clear_vector(Vpd& vpd, uint8_t vec) {
        vpd.vcr[kCrIrr0 + (vec >> 6)] &= ~(1ULL << (vec & 63u));
        update_vhpi(vpd);
    }

    uint8_t highest_deliverable(const Vpd& vpd) const {
        const uint64_t irr[4] = {vpd.vcr[kCrIrr0], vpd.vcr[kCrIrr1], vpd.vcr[kCrIrr2], vpd.vcr[kCrIrr3]};
        const int pend = highest_bit(irr);
        if (pend < 0) return kSpuriousVec;
        const uint64_t tpr = vpd.vcr[kCrTpr];
        if ((tpr & (1ULL << 16)) != 0) return kSpuriousVec; // TPR.mmi masks all external interrupts
        const int tpr_cls = static_cast<int>((tpr >> 4) & 0xFu);
        const int insvc = highest_bit(visr_);
        const int min_cls = (insvc >= 0 && (insvc >> 4) > tpr_cls) ? (insvc >> 4) : tpr_cls;
        if ((pend >> 4) <= min_cls) return kSpuriousVec;
        return static_cast<uint8_t>(pend);
    }

    void update_vhpi(Vpd& vpd) const {
        const uint8_t vec = highest_deliverable(vpd);
        vpd.vhpi = vec;
        vpd.vcr[kCrIvr] = vec;
    }

    uint64_t read_ivr(Vpd& vpd) {
        const uint8_t vec = highest_deliverable(vpd);
        if (vec == kSpuriousVec) return kSpuriousVec;
        vpd.vcr[kCrIrr0 + (vec >> 6)] &= ~(1ULL << (vec & 63u));
        visr_[vec >> 6] |= (1ULL << (vec & 63u));
        update_vhpi(vpd);
        return vec;
    }

    void write_eoi(Vpd& vpd) {
        const int insvc = highest_bit(visr_);
        if (insvc >= 0) visr_[insvc >> 6] &= ~(1ULL << (insvc & 63u));
        update_vhpi(vpd);
    }

    bool pending_for_guest(const Vpd& vpd) const {
        return (vpd.vpsr & kPsrI) != 0 && highest_deliverable(vpd) != kSpuriousVec;
    }

    bool check_timer(Vpd& vpd, uint64_t host_itc) {
        const uint64_t itv = vpd.vcr[kCrItv];
        if ((itv & (1ULL << 16)) != 0) return false;
        const uint64_t vitc = host_itc + itc_offset_;
        if (static_cast<int64_t>(vitc - vpd.vcr[kCrItm]) >= 0) {
            set_vector(vpd, static_cast<uint8_t>(itv & 0xFFu));
            return true;
        }
        return false;
    }

    uint64_t timer_deadline_host(const Vpd& vpd) const {
        if ((vpd.vcr[kCrItv] & (1ULL << 16)) != 0) return 0;
        return vpd.vcr[kCrItm] - itc_offset_;
    }

    uint64_t visr_[4]{};
    uint64_t itc_offset_ = 0;
};

// ============================================================================
// In-Kernel Virtual IOSAPIC (24 redirection entries + Local SAPIC MMIO IPI)
// ============================================================================
class Viosapic {
public:
    static constexpr uint32_t kMaxPins = 24u;

    void init(uint64_t iosapic_gpa, uint64_t lsapic_gpa, uint32_t pins) {
        enabled_ = true;
        iosapic_base_ = iosapic_gpa ? iosapic_gpa : 0x0000000080110000ULL;
        lsapic_base_ = lsapic_gpa ? lsapic_gpa : 0x00000000FEE00000ULL;
        pins_ = (pins && pins <= kMaxPins) ? pins : kMaxPins;
        regsel_ = 0;
        irq_level_ = 0;
        irr_ = 0;
        for (uint32_t i = 0; i < kMaxPins; ++i) redtbl_[i] = 1ULL << 16; // masked
    }

    bool enabled() const { return enabled_; }
    uint64_t iosapic_base() const { return iosapic_base_; }
    uint64_t lsapic_base() const { return lsapic_base_; }

    bool handles_iosapic(uint64_t gpa) const {
        return enabled_ && gpa >= iosapic_base_ && gpa < iosapic_base_ + 0x1000ULL;
    }
    bool handles_lsapic(uint64_t gpa) const {
        return enabled_ && gpa >= lsapic_base_ && gpa < lsapic_base_ + 0x100000ULL;
    }

    struct Delivery {
        bool     fire = false;
        uint32_t dest_vcpu = 0;
        uint8_t  vector = 0;
    };

    Delivery set_irq(uint32_t pin, bool level) {
        Delivery d{};
        if (!enabled_ || pin >= pins_) return d;
        const uint32_t bit = 1u << pin;
        const bool prev = (irq_level_ & bit) != 0;
        if (level) irq_level_ |= bit;
        else irq_level_ &= ~bit;
        const uint64_t rte = redtbl_[pin];
        if ((rte & (1ULL << 16)) != 0) return d; // masked
        const bool lvl_trig = (rte & (1ULL << 15)) != 0;
        if (lvl_trig) {
            if (level && (irr_ & bit) == 0) {
                irr_ |= bit;
                d.fire = true;
                d.dest_vcpu = static_cast<uint32_t>((rte >> 56) & 0xFFu);
                d.vector = static_cast<uint8_t>(rte & 0xFFu);
            }
        } else if (level && !prev) {
            d.fire = true;
            d.dest_vcpu = static_cast<uint32_t>((rte >> 56) & 0xFFu);
            d.vector = static_cast<uint8_t>(rte & 0xFFu);
        }
        return d;
    }

    uint32_t mmio_read(uint64_t gpa) const {
        const uint64_t off = gpa - iosapic_base_;
        if (off == 0x00u) return regsel_;
        if (off == 0x10u) {
            if (regsel_ == 0x00u) return 0u;
            if (regsel_ == 0x01u) return ((pins_ - 1u) << 16) | 0x20u;
            if (regsel_ >= 0x10u && regsel_ < 0x10u + pins_ * 2u) {
                const uint32_t pin = (regsel_ - 0x10u) >> 1;
                return (regsel_ & 1u) ? static_cast<uint32_t>(redtbl_[pin] >> 32)
                                      : static_cast<uint32_t>(redtbl_[pin]);
            }
        }
        return 0u;
    }

    Delivery mmio_write(uint64_t gpa, uint32_t val) {
        Delivery d{};
        const uint64_t off = gpa - iosapic_base_;
        if (off == 0x00u) {
            regsel_ = val & 0xFFu;
            return d;
        }
        if (off == 0x10u && regsel_ >= 0x10u && regsel_ < 0x10u + pins_ * 2u) {
            const uint32_t pin = (regsel_ - 0x10u) >> 1;
            if (regsel_ & 1u) redtbl_[pin] = (redtbl_[pin] & 0xFFFFFFFFULL) | (static_cast<uint64_t>(val) << 32);
            else redtbl_[pin] = (redtbl_[pin] & ~0xFFFFFFFFULL) | val;
            if ((irq_level_ & (1u << pin)) && (redtbl_[pin] & (1ULL << 16)) == 0 && (irr_ & (1u << pin)) == 0) {
                if (redtbl_[pin] & (1ULL << 15)) irr_ |= (1u << pin);
                d.fire = true;
                d.dest_vcpu = static_cast<uint32_t>((redtbl_[pin] >> 56) & 0xFFu);
                d.vector = static_cast<uint8_t>(redtbl_[pin] & 0xFFu);
            }
            return d;
        }
        if (off == 0x40u) {
            const uint8_t vec = static_cast<uint8_t>(val & 0xFFu);
            for (uint32_t i = 0; i < pins_; ++i) {
                if ((redtbl_[i] & 0xFFu) == vec) {
                    irr_ &= ~(1u << i);
                    if ((irq_level_ & (1u << i)) && (redtbl_[i] & (1ULL << 16)) == 0 && (redtbl_[i] & (1ULL << 15))) {
                        irr_ |= (1u << i);
                        d.fire = true;
                        d.dest_vcpu = static_cast<uint32_t>((redtbl_[i] >> 56) & 0xFFu);
                        d.vector = vec;
                    }
                }
            }
        }
        return d;
    }

private:
    bool     enabled_ = false;
    uint64_t iosapic_base_ = 0x0000000080110000ULL;
    uint64_t lsapic_base_ = 0x00000000FEE00000ULL;
    uint32_t pins_ = kMaxPins;
    uint32_t regsel_ = 0;
    uint32_t irq_level_ = 0;
    uint32_t irr_ = 0;
    uint64_t redtbl_[kMaxPins]{};
};

// ============================================================================
// IA-64 VT-i Hypervisor (VM & vCPU Lifecycle, Shadow TLB, Emulation, Run Loop)
// ============================================================================
class Hypervisor {
public:
    static constexpr uint32_t kMaxVms      = 8u;
    static constexpr uint32_t kMaxVcpus    = 16u;
    static constexpr uint32_t kMaxPcpus    = 16u;
    static constexpr uint32_t kRidGens     = 16u;       // 16 RID generations per VM (avoid ptc.e 15/16 flushes!)
    static constexpr uint32_t kVmRidStep   = 0x100000u; // 1M RIDs per VM (16 gens x 64K RIDs each)

    struct Vm;

    struct Vcpu : hal::Vcpu {
        Vm*            vm = nullptr;
        uint32_t       id = 0;
        bool           in_use = false;
        hal::PhysAddr  vpd_pa = 0; // 64 KiB aligned VPD (16 contiguous pages or static pool)
        Vpd*           vpd = nullptr;
        hal::PhysAddr  vhpt_pa = 0; // 64 KiB aligned per-vCPU hardware long-format shadow VHPT
        uint64_t*      vhpt = nullptr;
        uint64_t       vhpt_pinned_rr7 = 0;
        uint32_t       rid_gen = 0; // 0..15 shadow RID generation (avoids ptc.e on bulk flushes)
        VtiGuestState  guest{};
        Vtlb           vtlb{};
        Vlsapic        lsapic{};
        alignas(512) uint8_t rse_buf[1536]{};
        alignas(64)  uint8_t fpu_buf[2048]{};
        uint64_t       pkr[16]{};

        // Pending MMIO completion state across userspace exit -> kVmRunMmio
        bool           mmio_pending = false;
        DecodedMmio    mmio_op{};
        uint64_t       mmio_gpa = 0;

        // Cross-CPU shadow TLB / vTLB purge request
        volatile uint32_t pending_flush = 0;
        volatile uint32_t pending_vtlb_purge = 0;
        volatile uint32_t wake_flag = 0;
        int32_t        loaded_pcpu = -1;
    };

    struct Vm : hal::Vm {
        bool         in_use = false;
        uint32_t     id = 0;
        uint32_t     rid_base = 0;
        uint32_t     vcpu_count = 0;
        GuestPhysMap phys{};
        Viosapic     iosapic{};
        Vcpu         vcpus[kMaxVcpus]{};
    };

    bool available = false;
    uint32_t vti_revision = 0;
    uint64_t vti_features = 0;
    uint64_t vpd_size = kVpdSize;
    uint64_t vmm_iva = 0;
    uint64_t counter_hz = 1000000000ULL;

    void init(const HwOps& ops, uint64_t vmm_iva_pa, bool hw_vti_present, uint32_t rev, uint64_t feat, uint64_t vpd_sz) {
        ops_ = ops;
        vmm_iva = vmm_iva_pa;
        available = hw_vti_present;
        vti_revision = rev;
        vti_features = feat;
        vpd_size = vpd_sz >= kVpdSize ? vpd_sz : kVpdSize;
        for (uint32_t i = 0; i < kMaxPcpus; ++i) active_vcpu_[i] = nullptr;
    }

    // Reserve a 64 KiB-aligned VPD buffer from a pre-allocated pool (supplied by HAL/host)
    void register_vpd_pool(Vpd* pool, hal::PhysAddr pool_pa, uint32_t count) {
        vpd_pool_ = pool;
        vpd_pool_pa_ = pool_pa;
        vpd_pool_count_ = count;
        vpd_pool_used_ = 0;
    }

    // Reserve a 64 KiB-aligned per-vCPU shadow VHPT pool (2048 long-format 32-byte entries per vCPU)
    void register_vhpt_pool(uint8_t* pool, hal::PhysAddr pool_pa, uint32_t count) {
        vhpt_pool_ = pool;
        vhpt_pool_pa_ = pool_pa;
        vhpt_pool_count_ = count;
    }

    bool query(abi::VmCaps* out) const {
        if (!out) return false;
        *out = abi::VmCaps{};
        if (!available) return true;
        out->backend = abi::kVmBackendIntelVti;
        out->caps = abi::kVmCapNative | abi::kVmCapNestedPaging | abi::kVmCapIrqInject | abi::kVmCapCpuid;
        out->revision = vti_revision;
        out->max_vcpus = kMaxVcpus;
        out->max_gpa = GuestPhysMap::kMaxGpa;
        out->counter_hz = counter_hz;
        return true;
    }

    Vm* create_vm(uint32_t flags = 0) {
        if (!available || flags != 0) return nullptr;
        for (uint32_t i = 0; i < kMaxVms; ++i) {
            if (!vms_[i].in_use) {
                Vm& vm = vms_[i];
                vm.in_use = true;
                vm.id = i + 1u;
                vm.rid_base = 0x100000u + (i * kVmRidStep); // well above host user RIDs
                vm.vcpu_count = 0;
                if (!vm.phys.init(ops_)) {
                    vm.in_use = false;
                    return nullptr;
                }
                vm.iosapic = Viosapic{};
                for (uint32_t c = 0; c < kMaxVcpus; ++c) vm.vcpus[c].in_use = false;
                return &vm;
            }
        }
        return nullptr;
    }

    void destroy_vm(Vm& vm) {
        if (!vm.in_use) return;
        for (uint32_t c = 0; c < kMaxVcpus; ++c) {
            if (!vm.vcpus[c].in_use) continue;
            Vcpu& v = vm.vcpus[c];
            for (uint32_t p = 0; p < kMaxPcpus; ++p) {
                if (active_vcpu_[p] == &v) {
                    if (ops_.pal_vp_save && v.vpd_pa) ops_.pal_vp_save(v.vpd_pa);
                    active_vcpu_[p] = nullptr;
                }
            }
            free_vpd(v);
            v.in_use = false;
        }
        vm.phys.destroy();
        vm.in_use = false;
    }

    bool map(Vm& vm, uint64_t gpa, hal::PhysAddr hpa, size_t pages, bool writable) {
        if (!vm.in_use) return false;
        if (!vm.phys.map(gpa, hpa, pages, writable)) return false;
        // Request shadow TLB purge on vCPUs if unmapping or tightening permissions
        if (hpa == 0 || !writable) {
            for (uint32_t c = 0; c < vm.vcpu_count; ++c) {
                __atomic_store_n(&vm.vcpus[c].pending_flush, 1u, __ATOMIC_RELEASE);
            }
        }
        return true;
    }

    Vcpu* create_vcpu(Vm& vm) {
        if (!vm.in_use || vm.vcpu_count >= kMaxVcpus) return nullptr;
        const uint32_t id = vm.vcpu_count;
        Vcpu& v = vm.vcpus[id];
        if (!alloc_vpd(v)) return nullptr;
        v.vm = &vm;
        v.id = id;
        v.in_use = true;
        v.mmio_pending = false;
        v.pending_flush = 0;
        v.pending_vtlb_purge = 0;
        v.wake_flag = 0;
        v.loaded_pcpu = -1;
        memset(&v.guest, 0, sizeof(v.guest));
        memset(v.rse_buf, 0, sizeof(v.rse_buf));
        memset(v.fpu_buf, 0, sizeof(v.fpu_buf));
        memset(v.pkr, 0, sizeof(v.pkr));
        v.vtlb.reset();

        memset(v.vpd, 0, kVpdSize);
        // Hardware VPD initialization via PAL_VP_CREATE
        if (ops_.pal_vp_create && v.vpd_pa) {
            if (ops_.pal_vp_create(v.vpd_pa, vmm_iva, 0) != 0) {
                free_vpd(v);
                v.in_use = false;
                return nullptr;
            }
        }

        // Configure VT-i VAC/VDC:
        // Hardware-accelerate virtual ext-int delivery (kVacInt -> kVecVirtExtInt 0x6200),
        // mov r=cr.*, mov cr.*=r (non-VDC CRs like cr.ifa/itir/ipsr/iip/ifs/isr/iim/iha/dcr/iva),
        // mov r=psr, mov r=cpuid[], and cover with zero VMM exits!
        // Keep VDC intercepts on side-effect SAPIC/timer/RR/TLB/RFI/SSM/RSM/VMSW and keep kVacBsw OFF so hardware
        // bank-0 stays exclusively free for ia64_vmm_ivt exit stubs.
        v.vpd->vac = kVacInt | kVacFromIntCr | kVacToIntCr | kVacFromPsr | kVacFromCpuid | kVacCover;
        v.vpd->vdc = kVdcVmsw | kVdcExtInt | kVdcItc | kVdcItm | kVdcTpr | kVdcEoi |
                     kVdcIrr | kVdcPta | kVdcLid | kVdcIvr | kVdcRr | kVdcTlb | kVdcRfi | kVdcSsmRsm;

        // Default virtual CPUID (Itanium 2 VT-i Montecito-compatible identification)
        v.vpd->vcpuid[0] = 0x756E6547ULL;           // "Genu"
        v.vpd->vcpuid[1] = 0x6C65746E49656E69ULL;   // "ineIntel"
        v.vpd->vcpuid[2] = 0ULL;
        v.vpd->vcpuid[3] = (0x20ULL << 24) | (0x00ULL << 16) | (0x00ULL << 8) | 0x04ULL; // Family 0x20 (Itanium 2), 4+ cpuid regs
        v.vpd->vcpuid[4] = 0x1ULL;                  // LB (long branch)

        // Default reset architectural state (physical mode, CPL 0, bank 1, IC=0, I=0)
        v.vpd->vpsr = kPsrBn;
        v.vpd->vcr[kCrDcr] = 0x300ULL;
        v.vpd->vcr[kCrPta] = 15ULL << 2;
        for (uint32_t r = 0; r < 8u; ++r) v.vpd->vrr[r] = (12ULL << kRrPsShift);
        v.lsapic.reset(v.vpd, id);

        v.guest.pr = 1ULL;
        v.guest.ifs = 1ULL << 63; // valid CFM=0 so first rfi into guest clears ia64_vti_enter's frame
        v.guest.fpsr = kFpsrDefault;
        v.guest.rsc = 3ULL; // enforced lazy, PL=0
        v.guest.rse_buf_pa = reinterpret_cast<uintptr_t>(v.rse_buf);
        v.guest.fpu_pa = reinterpret_cast<uintptr_t>(v.fpu_buf);
        v.vhpt_pinned_rr7 = 0;
        v.rid_gen = 0;
        if (v.vhpt) {
            shadow_vhpt_invalidate_all(v);
            v.guest.shadow_pta = kShadowVhptVa | (static_cast<uint64_t>(kShadowVhptPs) << 2) | kPtaVf | kPtaVe;
        } else {
            v.guest.shadow_pta = 0;
        }
        sync_shadow_rrs(v);
        sync_host_ipsr(v);

        ++vm.vcpu_count;
        return &v;
    }

    bool get_regs(Vcpu& v, abi::VmRegs* out) const {
        if (!v.in_use || !v.vpd || !out) return false;
        memset(out, 0, sizeof(*out));
        for (int i = 0; i < 32; ++i) out->r[i] = v.guest.r[i];
        for (int i = 0; i < 16; ++i) out->bank0[i] = v.vpd->vbgr[i];
        for (int i = 0; i < 8; ++i) out->b[i] = v.guest.b[i];
        out->pr = v.guest.pr | 1ULL;
        out->iip = v.guest.iip;
        out->vpsr = v.vpd->vpsr;
        out->ifs = v.guest.ifs;
        out->ifa = v.vpd->vcr[kCrIfa];
        out->isr = v.vpd->vcr[kCrIsr];
        out->iim = v.vpd->vcr[kCrIim];
        out->itir = v.vpd->vcr[kCrItir];
        out->iipa = v.vpd->vcr[kCrIipa];
        out->iha = v.vpd->vcr[kCrIha];

        out->dcr = v.vpd->vcr[kCrDcr];
        out->itm = v.vpd->vcr[kCrItm];
        out->iva = v.vpd->vcr[kCrIva];
        out->pta = v.vpd->vcr[kCrPta];
        out->ipsr = v.vpd->vcr[kCrIpsr];
        out->lid = v.vpd->vcr[kCrLid];
        out->tpr = v.vpd->vcr[kCrTpr];
        for (int i = 0; i < 4; ++i) {
            out->irr[i] = v.vpd->vcr[kCrIrr0 + i];
            out->isr_vec[i] = v.lsapic.visr_[i];
        }
        out->itv = v.vpd->vcr[kCrItv];
        out->pmv = v.vpd->vcr[kCrPmv];
        out->cmcv = v.vpd->vcr[kCrCmcv];
        out->lrr[0] = v.vpd->vcr[kCrLrr0];
        out->lrr[1] = v.vpd->vcr[kCrLrr1];

        for (int i = 0; i < 8; ++i) out->rr[i] = v.vpd->vrr[i];
        for (int i = 0; i < 16; ++i) out->pkr[i] = v.pkr[i];
        for (int i = 0; i < 5; ++i) out->cpuid[i] = v.vpd->vcpuid[i];

        out->rsc = v.guest.rsc;
        out->bsp = v.guest.bsp;
        out->bspstore = v.guest.bspstore;
        out->rnat = v.guest.rnat;
        out->unat = v.guest.unat;
        out->ccv = v.guest.ccv;
        out->pfs = v.guest.pfs;
        out->lc = v.guest.lc;
        out->ec = v.guest.ec;
        out->fpsr = v.guest.fpsr;
        out->itc_offset = v.lsapic.itc_offset_;
        out->itc = (ops_.timer_now ? ops_.timer_now() : 0ULL) + v.lsapic.itc_offset_;
        for (int i = 0; i < 8; ++i) out->kr[i] = v.guest.kr[i];

        const uint64_t copy_bytes = v.guest.ndirty <= 768u ? v.guest.ndirty : 768u;
        out->rse_ndirty = copy_bytes;
        if (copy_bytes) {
            const uint64_t base_off = v.guest.bspstore & 0x1F8ULL;
            memcpy(out->rse_dirty, v.rse_buf + base_off, static_cast<size_t>(copy_bytes));
        }
        memcpy(out->f, v.fpu_buf, sizeof(v.fpu_buf));
        return true;
    }

    bool set_regs(Vcpu& v, const abi::VmRegs& in) {
        if (!v.in_use || !v.vpd) return false;
        for (int i = 0; i < 32; ++i) v.guest.r[i] = in.r[i];
        v.guest.r[0] = 0;
        for (int i = 0; i < 16; ++i) v.vpd->vbgr[i] = in.bank0[i];
        for (int i = 0; i < 8; ++i) v.guest.b[i] = in.b[i];
        v.guest.pr = in.pr | 1ULL;
        v.guest.iip = in.iip & ~0xFULL;
        v.vpd->vpsr = in.vpsr & ~kPsrVm;
        // Validate CFM/IFS fields before hardware rfi under PSR.ic=0.
        const uint64_t raw_cfm = in.ifs & 0x3FFFFFFFFFULL;
        const uint32_t sof = static_cast<uint32_t>(raw_cfm & 0x7Fu);
        const uint32_t sol = static_cast<uint32_t>((raw_cfm >> 7) & 0x7Fu);
        const uint32_t sor = static_cast<uint32_t>((raw_cfm >> 14) & 0xFu);
        if (sof > 96u || sol > sof || sor * 8u > sof) return false;
        if ((in.bspstore & 7ULL) != 0ULL) return false;
        v.guest.ifs = raw_cfm | (1ULL << 63); // ensure rfi always loads guest CFM
        v.vpd->vcr[kCrIfa] = in.ifa;
        v.vpd->vcr[kCrIsr] = in.isr;
        v.vpd->vcr[kCrIim] = in.iim;
        v.vpd->vcr[kCrItir] = in.itir;
        v.vpd->vcr[kCrIipa] = in.iipa;
        v.vpd->vcr[kCrIha] = in.iha;

        v.vpd->vcr[kCrDcr] = in.dcr;
        v.vpd->vcr[kCrItm] = in.itm;
        v.vpd->vcr[kCrIva] = in.iva & ~0x7FFFULL;
        v.vpd->vcr[kCrPta] = in.pta;
        v.vpd->vcr[kCrIpsr] = in.ipsr;
        if (in.lid) v.vpd->vcr[kCrLid] = in.lid;
        v.vpd->vcr[kCrTpr] = in.tpr;
        for (int i = 0; i < 4; ++i) {
            v.vpd->vcr[kCrIrr0 + i] = in.irr[i];
            v.lsapic.visr_[i] = in.isr_vec[i];
        }
        v.vpd->vcr[kCrItv] = in.itv;
        v.vpd->vcr[kCrPmv] = in.pmv;
        v.vpd->vcr[kCrCmcv] = in.cmcv;
        v.vpd->vcr[kCrLrr0] = in.lrr[0];
        v.vpd->vcr[kCrLrr1] = in.lrr[1];

        for (int i = 0; i < 8; ++i) v.vpd->vrr[i] = in.rr[i] ? in.rr[i] : (12ULL << kRrPsShift);
        for (int i = 0; i < 16; ++i) v.pkr[i] = in.pkr[i];
        for (int i = 0; i < 5; ++i) if (in.cpuid[i]) v.vpd->vcpuid[i] = in.cpuid[i];

        v.guest.rsc = in.rsc & 0x1FULL; // mask loadrs & reserved bits before PSR.ic=0 load
        v.guest.bsp = in.bsp & ~7ULL;
        v.guest.bspstore = in.bspstore;
        v.guest.rnat = in.rnat;
        v.guest.unat = in.unat;
        v.guest.ccv = in.ccv;
        v.guest.pfs = in.pfs & 0xC000003FFFFFFFFFULL;
        v.guest.lc = in.lc;
        v.guest.ec = in.ec & 0x3FULL;
        v.guest.fpsr = in.fpsr ? (in.fpsr & 0x00003FFFFFFFFFFFULL) : kFpsrDefault;
        v.lsapic.itc_offset_ = in.itc_offset;
        for (int i = 0; i < 8; ++i) v.guest.kr[i] = in.kr[i];

        const uint64_t copy_bytes = in.rse_ndirty <= 768u ? (in.rse_ndirty & ~7ULL) : 768u;
        const uint64_t base_off = v.guest.bspstore & 0x1F8ULL;
        v.guest.ndirty = copy_bytes;
        v.guest.k_bsp_end = v.guest.rse_buf_pa + base_off + copy_bytes;
        v.guest.k_rnat = in.rnat;
        if (copy_bytes) memcpy(v.rse_buf + base_off, in.rse_dirty, static_cast<size_t>(copy_bytes));
        memcpy(v.fpu_buf, in.f, sizeof(v.fpu_buf));

        v.lsapic.update_vhpi(*v.vpd);
        sync_shadow_rrs(v);
        sync_host_ipsr(v);
        v.mmio_pending = false;
        return true;
    }

    // ---- In-kernel Interrupt Controller (IOSAPIC + Local SAPIC) ----
    bool create_irqchip(Vm& vm, uint64_t iosapic_gpa, uint64_t lsapic_gpa, uint64_t pins) {
        if (!vm.in_use) return false;
        vm.iosapic.init(iosapic_gpa, lsapic_gpa, static_cast<uint32_t>(pins));
        return true;
    }

    bool set_irq(Vm& vm, uint32_t /*vcpu*/, uint32_t irq, bool level) {
        if (!vm.in_use || !vm.iosapic.enabled()) return false;
        const auto d = vm.iosapic.set_irq(irq, level);
        if (d.fire && d.dest_vcpu < vm.vcpu_count) {
            Vcpu& target = vm.vcpus[d.dest_vcpu];
            target.lsapic.set_vector(*target.vpd, d.vector);
            __atomic_store_n(&target.wake_flag, 1u, __ATOMIC_RELEASE);
        }
        return true;
    }

    bool inject_msi(Vm& vm, uint64_t addr, uint32_t data) {
        if (!vm.in_use) return false;
        // IA-64 Local SAPIC MSI address: destination ID in bits[19:12], EID in bits[11:4]
        const uint32_t dest = static_cast<uint32_t>((addr >> 12) & 0xFFu);
        const uint8_t vec = static_cast<uint8_t>(data & 0xFFu);
        if (dest >= vm.vcpu_count) return false;
        Vcpu& target = vm.vcpus[dest];
        target.lsapic.set_vector(*target.vpd, vec);
        __atomic_store_n(&target.wake_flag, 1u, __ATOMIC_RELEASE);
        return true;
    }

    bool vcpu_wait(Vcpu& v, uint64_t* until) {
        if (!v.in_use || !v.vpd) return false;
        const uint64_t now = ops_.timer_now ? ops_.timer_now() : 0ULL;
        v.lsapic.check_timer(*v.vpd, now);
        if (v.lsapic.highest_deliverable(*v.vpd) != kSpuriousVec) return false;
        if (until) *until = v.lsapic.timer_deadline_host(*v.vpd);
        return true;
    }

    uint32_t vm_wake(Vm& vm) {
        if (!vm.in_use) return 0u;
        for (uint32_t c = 0; c < vm.vcpu_count; ++c) {
            if (__atomic_exchange_n(&vm.vcpus[c].wake_flag, 0u, __ATOMIC_ACQ_REL) != 0u) {
                return c + 1u;
            }
        }
        return 0u;
    }

    bool mmio_write_info(Vcpu& v, uint64_t* out_val, uint8_t* out_size, bool advance) {
        if (!v.mmio_pending || v.mmio_op.kind != MmioKind::kStore) return false;
        if (out_val) *out_val = read_gr(v, v.mmio_op.val_reg);
        if (out_size) *out_size = v.mmio_op.size;
        if (advance) complete_mmio(v, 0);
        return true;
    }

    // ---- Register Accessors (GR 0..127 including dirty RSE stack) ----
    uint64_t read_gr(const Vcpu& v, uint8_t reg) const {
        if (reg == 0) return 0ULL;
        if (reg < 32u) return v.guest.r[reg];
        const uint32_t sof = static_cast<uint32_t>(v.guest.ifs & 0x7Fu);
        const uint32_t idx = reg - 32u;
        if (idx >= sof) return 0ULL;
        const uint64_t off = rse_slot_offset(v, idx);
        if (off + 8u > sizeof(v.rse_buf)) return 0ULL;
        uint64_t val = 0;
        memcpy(&val, v.rse_buf + off, 8);
        return val;
    }

    void write_gr(Vcpu& v, uint8_t reg, uint64_t val) {
        if (reg == 0) return;
        if (reg < 32u) {
            v.guest.r[reg] = val;
            return;
        }
        const uint32_t sof = static_cast<uint32_t>(v.guest.ifs & 0x7Fu);
        const uint32_t idx = reg - 32u;
        if (idx >= sof) return;
        const uint64_t off = rse_slot_offset(v, idx);
        if (off + 8u <= sizeof(v.rse_buf)) memcpy(v.rse_buf + off, &val, 8);
    }

    // ---- Core Exit Handling (callable directly from run() and host unit tests!) ----
    enum class StepResult : uint8_t {
        kResume = 0, // handled in-kernel; re-enter guest immediately
        kExit,       // exit to userspace with run->exit populated
    };

    // Apply incoming VmRun control flags before guest entry
    void apply_run_inputs(Vcpu& v, const abi::VmRun& run) {
        if (run.flags & abi::kVmRunMmio) {
            complete_mmio(v, run.load);
        }
        if (run.flags & abi::kVmRunGprs) {
            v.guest.r[8]  = run.gr[0];
            v.guest.r[9]  = run.gr[1];
            v.guest.r[10] = run.gr[2];
            v.guest.r[11] = run.gr[3];
            v.guest.r[14] = run.gr[4];
            v.guest.r[15] = run.gr[5];
            v.guest.r[28] = run.gr[6];
            v.guest.r[29] = run.gr[7];
        }
        if (run.flags & abi::kVmRunIp) {
            v.guest.iip = run.iip & ~0xFULL;
            v.vpd->vpsr = run.ipsr & ~kPsrVm;
            sync_shadow_rrs(v);
            sync_host_ipsr(v);
        }
        if (run.flags & abi::kVmRunIrqs) {
            if (run.irq_clear & abi::kVmIrqExt) {
                v.lsapic.clear_vector(*v.vpd, static_cast<uint8_t>(run.irq_vector & 0xFFu));
            }
            if (run.irq_set & abi::kVmIrqExt) {
                v.lsapic.set_vector(*v.vpd, static_cast<uint8_t>(run.irq_vector & 0xFFu));
            }
            if (run.irq_set & abi::kVmIrqTimer) {
                const uint8_t tvec = static_cast<uint8_t>(v.vpd->vcr[kCrItv] & 0xFFu);
                if ((v.vpd->vcr[kCrItv] & (1ULL << 16)) == 0) v.lsapic.set_vector(*v.vpd, tvec);
            }
            if (run.irq_set & abi::kVmIrqNmi) {
                v.lsapic.set_vector(*v.vpd, 2u);
            }
        }
        if (__atomic_exchange_n(&v.pending_vtlb_purge, 0u, __ATOMIC_ACQ_REL) != 0u) {
            v.vtlb.purge_all_tc();
        }
        if ((run.flags & abi::kVmRunFlush) || __atomic_exchange_n(&v.pending_flush, 0u, __ATOMIC_ACQ_REL) != 0u) {
            bump_rid_gen(v);
        }
    }

    // Export common VmRun output fields before returning to userspace
    void fill_run_outputs(const Vcpu& v, abi::VmRun& run) const {
        run.gr[0] = v.guest.r[8];
        run.gr[1] = v.guest.r[9];
        run.gr[2] = v.guest.r[10];
        run.gr[3] = v.guest.r[11];
        run.gr[4] = v.guest.r[14];
        run.gr[5] = v.guest.r[15];
        run.gr[6] = v.guest.r[28];
        run.gr[7] = v.guest.r[29];
        run.pal_args[0] = v.guest.r[28];
        run.pal_args[1] = v.guest.r[29];
        run.pal_args[2] = v.guest.r[30];
        run.pal_args[3] = v.guest.r[31];
        for (uint8_t i = 0; i < 8u; ++i) run.in_args[i] = read_gr(v, static_cast<uint8_t>(32u + i));
        run.iip = v.guest.iip;
        run.ipsr = v.vpd->vpsr;
        run.itm = v.vpd->vcr[kCrItm];
        run.itv = v.vpd->vcr[kCrItv];
    }

    // Deliver a pending virtual external interrupt to guest IVA+0x3000 if unmasked
    bool maybe_inject_pending_irq(Vcpu& v) {
        const uint64_t now = ops_.timer_now ? ops_.timer_now() : 0ULL;
        v.lsapic.check_timer(*v.vpd, now);
        if (!v.lsapic.pending_for_guest(*v.vpd)) return false;
        reflect_interruption(v, kVecExternalInt, 0, 0, 0);
        return true;
    }

    // Reflect an interruption into the guest's vcr.iva + vector (Intel SDM Vol. 2 Part II)
    void reflect_interruption(Vcpu& v, uint64_t vec, uint64_t ifa, uint64_t isr, uint64_t iim) {
        Vpd& vpd = *v.vpd;
        const uint64_t old_vpsr = vpd.vpsr;
        if ((old_vpsr & kPsrIc) != 0 || vec == kVecDataNestedTlb) {
            vpd.vcr[kCrIpsr] = old_vpsr;
            vpd.vcr[kCrIip] = v.guest.iip;
            vpd.vcr[kCrIfs] = v.guest.ifs;
            vpd.vcr[kCrIfa] = ifa;
            vpd.vcr[kCrIsr] = isr;
            vpd.vcr[kCrIim] = iim;
            vpd.vcr[kCrIipa] = v.guest.iip;
            const uint64_t rr = vpd.vrr[(ifa >> 61) & 7u];
            vpd.vcr[kCrItir] = (rr & kRrPsMask);
            vpd.vcr[kCrIha] = Vtlb::compute_thash(ifa, vpd.vcr[kCrPta], rr);
        }
        // Switch guest to bank-0 if currently in bank-1
        if (old_vpsr & kPsrBn) {
            swap_banks(v);
        }
        // New guest PSR: CPL=0, IC=0, I=0, DT=0, RT=0, IT=0, BN=0, RI=0, preserve BE/MFL/MFH/UP/AC/DFL/DFH/SP/PP/DI/SI/MC
        const uint64_t keep = kPsrBe | kPsrUp | kPsrAc | kPsrMfl | kPsrMfh | kPsrDfl | kPsrDfh | kPsrSp | kPsrPp | kPsrDi | kPsrSi | kPsrMc;
        vpd.vpsr = old_vpsr & keep;
        v.guest.iip = (vpd.vcr[kCrIva] & ~0x7FFFULL) + vec;
        v.guest.ifs = 1ULL << 63; // valid CFM=0 on interruption entry
        sync_shadow_rrs(v);
        sync_host_ipsr(v);
    }

    // Read guest 128-bit bundle at guest IIP
    bool read_guest_bundle(const Vcpu& v, uint64_t iip, uint64_t out[2]) const {
        uint64_t gpa = 0;
        if ((v.vpd->vpsr & kPsrIt) == 0) {
            gpa = iip & kPhysAddrMask;
        } else {
            uint64_t pte = 0;
            uint8_t ps = 12;
            const uint64_t rr = v.vpd->vrr[(iip >> 61) & 7u];
            if (!v.vtlb.lookup(iip, rr, v.vpd->vcr[kCrPta], true, &v.vm->phys, gpa, pte, ps)) return false;
        }
        return v.vm->phys.read_phys(gpa & ~0xFULL, out, 16);
    }

    // Handle a VT-i exit vector captured by vti.S
    StepResult handle_exit(Vcpu& v, uint64_t vec, abi::VmRun& run) {
        // Sync current guest RI/CPL/user-mask bits back from hardware host_ipsr
        const uint64_t hw_ri = v.guest.host_ipsr & kPsrRiMask;
        v.vpd->vpsr = (v.vpd->vpsr & ~kPsrRiMask) | hw_ri;

        // 1. Host External Interrupt: service host IRQ and return kVmExitIntr
        if (vec == kVecExternalInt) {
            if (ops_.service_host_irq) ops_.service_host_irq();
            run.exit = abi::VmExit{};
            run.exit.reason = abi::kVmExitIntr;
            run.exit.vector = vec;
            run.exit.iip = v.guest.iip;
            run.exit.ipsr = v.vpd->vpsr;
            return StepResult::kExit;
        }

        // 1b. Hardware VT-i Virtual External Interrupt (0x6200 via kVacInt + VPD::vhpi)
        if (vec == kVecVirtExtInt) {
            (void)maybe_inject_pending_irq(v);
            return StepResult::kResume;
        }

        // 2. Shadow TLB Miss (Metaphysical or Virtual guest translation, including VHPT Translation fault)
        if (vec == kVecVhptTrans || vec == kVecAltItlbMiss || vec == kVecAltDtlbMiss ||
            vec == kVecItlbMiss || vec == kVecDtlbMiss || vec == kVecDataNestedTlb ||
            vec == kVecPageNotPresent || vec == kVecDirtyBit ||
            vec == kVecInstAccessBit || vec == kVecDataAccessBit) {
            if (vec == kVecVhptTrans) {
                v.vhpt_pinned_rr7 = 0;
                ensure_vhpt_pinned(v);
            }
            return handle_tlb_fault(v, vec, run);
        }

        // 3. Break Instruction (PAL/SAL/VMMCALL/Linux syscall hypercall vs guest break reflection)
        if (vec == kVecBreak) {
            const uint64_t imm = v.guest.iim & 0x1FFFFFULL;
            const uint64_t cpl = (v.vpd->vpsr >> kPsrCplShift) & 3ULL;
            const bool is_hypercall = (imm == abi::kIa64BreakPalCall) || (imm == abi::kIa64BreakSalCall) ||
                                      (imm == abi::kIa64BreakVmmCall) ||
                                      (imm == abi::kIa64BreakLinuxSyscall && (v.vpd->vcr[kCrIva] == 0 || cpl == 0));
            if (is_hypercall) {
                advance_slot(v.guest.iip, v.vpd->vpsr);
                sync_host_ipsr(v);
                run.exit = abi::VmExit{};
                run.exit.reason = abi::kVmExitVmmcall;
                run.exit.vector = vec;
                run.exit.iip = v.guest.iip;
                run.exit.ipsr = v.vpd->vpsr;
                run.exit.iim = imm;
                return StepResult::kExit;
            }
            reflect_interruption(v, kVecBreak, 0, v.guest.isr, imm);
            return StepResult::kResume;
        }

        // 4. Intel VT-i Virtualization Fault (0x6100): decode & emulate privileged instruction!
        if (vec == kVecVirtFault) {
            return handle_virt_fault(v, run);
        }

        // 5. All other architectural guest faults: reflect into guest IVT if guest has an IVA, else report Vendor exit
        if (v.vpd->vcr[kCrIva] != 0) {
            reflect_interruption(v, vec, v.guest.ifa, v.guest.isr, v.guest.iim);
            return StepResult::kResume;
        }

        run.exit = abi::VmExit{};
        run.exit.reason = abi::kVmExitVendor;
        run.exit.vector = vec;
        run.exit.iip = v.guest.iip;
        run.exit.ipsr = v.vpd->vpsr;
        run.exit.ifa = v.guest.ifa;
        run.exit.isr = v.guest.isr;
        run.exit.iim = v.guest.iim;
        read_guest_bundle(v, v.guest.iip, run.exit.bundle);
        return StepResult::kExit;
    }

    // Main hardware vCPU run loop (called with host interrupts off)
    bool run(Vcpu& v, abi::VmRun* run) {
        if (!available || !v.in_use || !v.vpd || !run || !ops_.vti_enter) return false;
        apply_run_inputs(v, *run);

        const uint32_t pcpu = ops_.cpu_id ? ops_.cpu_id() : 0u;
        if (pcpu < kMaxPcpus && active_vcpu_[pcpu] != &v) {
            if (active_vcpu_[pcpu] && ops_.pal_vp_save && active_vcpu_[pcpu]->vpd_pa) {
                ops_.pal_vp_save(active_vcpu_[pcpu]->vpd_pa);
                active_vcpu_[pcpu]->loaded_pcpu = -1;
            }
            if (ops_.pal_vp_restore && v.vpd_pa) ops_.pal_vp_restore(v.vpd_pa);
            active_vcpu_[pcpu] = &v;
            v.loaded_pcpu = static_cast<int32_t>(pcpu);
        }

        const uint64_t start_itc = ops_.timer_now ? ops_.timer_now() : 0ULL;
        const uint64_t limit_ticks = (run->limit_us != 0 && counter_hz != 0)
                                     ? (static_cast<uint64_t>(run->limit_us) * (counter_hz / 1000000ULL))
                                     : 0ULL;

        VtiHostState host{};
        v.guest.host_pa = reinterpret_cast<uintptr_t>(&host);

        // Lazy High-FPU (f32..f127): host kernel uses -mfixed-range=f32-f127, so load guest f32..f127
        // ONCE per run() invocation and keep them live in hardware across all in-kernel VT-i exits!
        struct FpuHiGuard {
            const HwOps& ops;
            uint64_t hi_pa;
            FpuHiGuard(const HwOps& o, uint64_t fpu_pa) : ops(o), hi_pa(fpu_pa ? fpu_pa + 30u * 16u : 0ULL) {
                if (hi_pa && ops.fpu_hi_load) ops.fpu_hi_load(hi_pa);
            }
            ~FpuHiGuard() {
                if (hi_pa && ops.fpu_hi_save) ops.fpu_hi_save(hi_pa);
            }
        } fpu_hi_guard(ops_, v.guest.fpu_pa);

        for (uint32_t spins = 0; spins < 4096u; ++spins) {
            maybe_inject_pending_irq(v);
            sync_shadow_rrs(v);
            ensure_vhpt_pinned(v);
            sync_host_ipsr(v);

            // Program host timer for earliest of (limit_us, guest vcr.itm)
            if (ops_.timer_set_next && ops_.timer_now) {
                const uint64_t now = ops_.timer_now();
                uint64_t next = 0;
                if (limit_ticks) next = start_itc + limit_ticks;
                const uint64_t g_dead = v.lsapic.timer_deadline_host(*v.vpd);
                if (g_dead != 0 && (next == 0 || g_dead < next)) next = g_dead;
                if (next != 0) ops_.timer_set_next(next <= now ? now + 1000ULL : next);
            }

            const uint64_t exit_vec = ops_.vti_enter(&v.guest, &host);
            const StepResult res = handle_exit(v, exit_vec, *run);
            if (res == StepResult::kExit) {
                fill_run_outputs(v, *run);
                return true;
            }
            if (limit_ticks && ops_.timer_now && (ops_.timer_now() - start_itc) >= limit_ticks) {
                run->exit = abi::VmExit{};
                run->exit.reason = abi::kVmExitIntr;
                run->exit.iip = v.guest.iip;
                run->exit.ipsr = v.vpd->vpsr;
                fill_run_outputs(v, *run);
                return true;
            }
        }

        run->exit = abi::VmExit{};
        run->exit.reason = abi::kVmExitIntr;
        run->exit.iip = v.guest.iip;
        run->exit.ipsr = v.vpd->vpsr;
        fill_run_outputs(v, *run);
        return true;
    }

private:
    bool alloc_vpd(Vcpu& v) {
        if (!vpd_pool_ || vpd_pool_count_ == 0) return false;
        for (uint32_t i = 0; i < vpd_pool_count_; ++i) {
            const uint32_t bit = 1u << i;
            if ((vpd_pool_used_ & bit) == 0u) {
                vpd_pool_used_ |= bit;
                v.vpd = &vpd_pool_[i];
                v.vpd_pa = vpd_pool_pa_ + static_cast<hal::PhysAddr>(i) * kVpdSize;
                if (vhpt_pool_ && i < vhpt_pool_count_) {
                    v.vhpt = reinterpret_cast<uint64_t*>(vhpt_pool_ + static_cast<size_t>(i) * kShadowVhptSize);
                    v.vhpt_pa = vhpt_pool_pa_ + static_cast<hal::PhysAddr>(i) * kShadowVhptSize;
                } else {
                    v.vhpt = nullptr;
                    v.vhpt_pa = 0;
                }
                return true;
            }
        }
        return false;
    }

    void free_vpd(Vcpu& v) {
        if (!v.vpd || !vpd_pool_) return;
        const ptrdiff_t idx = v.vpd - vpd_pool_;
        if (idx >= 0 && static_cast<uint32_t>(idx) < vpd_pool_count_) {
            vpd_pool_used_ &= ~(1u << static_cast<uint32_t>(idx));
        }
        v.vpd = nullptr;
        v.vpd_pa = 0;
        v.vhpt = nullptr;
        v.vhpt_pa = 0;
        v.vhpt_pinned_rr7 = 0;
    }

    void shadow_vhpt_invalidate_all(Vcpu& v) {
        if (!v.vhpt) return;
        constexpr uint32_t kEntries = kShadowVhptSize / 32u;
        for (uint32_t i = 0; i < kEntries; ++i) {
            v.vhpt[i * 4u + 2u] = 1ULL << 63; // tag.ti = 1 (invalid)
        }
    }

    void shadow_vhpt_compute(const Vcpu& v, uint64_t va, uint64_t shadow_rr, uint64_t& out_off, uint64_t& out_tag) const {
        uint64_t iha = 0, tag = 0;
        if (ops_.vhpt_hash) {
            ops_.vhpt_hash(va, v.guest.shadow_pta, shadow_rr, &iha, &tag);
        } else {
            iha = Vtlb::compute_thash(va, v.guest.shadow_pta, shadow_rr);
            tag = Vtlb::compute_ttag(va, shadow_rr);
        }
        out_off = iha & (kShadowVhptSize - 32u);
        out_tag = tag & ~(1ULL << 63);
    }

    void shadow_vhpt_insert(Vcpu& v, uint64_t va, uint64_t shadow_rr, uint64_t shadow_pte, uint8_t shadow_ps) {
        if (!v.vhpt || !v.guest.shadow_pta) return;
        uint64_t off = 0, tag = 0;
        shadow_vhpt_compute(v, va, shadow_rr, off, tag);
        uint64_t* ent = v.vhpt + (off >> 3);
        // Atomic-safe update: mark invalid -> write PTE/ITIR -> fence -> publish valid tag
        __atomic_store_n(&ent[2], 1ULL << 63, __ATOMIC_RELAXED);
        __atomic_thread_fence(__ATOMIC_RELEASE);
        ent[0] = shadow_pte;
        ent[1] = static_cast<uint64_t>(shadow_ps) << kItirPsShift;
        ent[3] = 0ULL;
        __atomic_store_n(&ent[2], tag, __ATOMIC_RELEASE);
    }

    void shadow_vhpt_invalidate_page(Vcpu& v, uint64_t va, uint64_t shadow_rr) {
        if (!v.vhpt || !v.guest.shadow_pta) return;
        uint64_t off = 0, tag = 0;
        shadow_vhpt_compute(v, va, shadow_rr, off, tag);
        uint64_t* ent = v.vhpt + (off >> 3);
        __atomic_store_n(&ent[2], 1ULL << 63, __ATOMIC_RELEASE);
    }

    void ensure_vhpt_pinned(Vcpu& v) {
        if (!v.vhpt || !v.vhpt_pa || !ops_.vhpt_pin) return;
        const uint64_t rr7 = v.guest.shadow_rr[7];
        if (v.vhpt_pinned_rr7 != rr7) {
            ops_.vhpt_pin(kShadowVhptVa, v.vhpt_pa, rr7);
            v.vhpt_pinned_rr7 = rr7;
        }
    }

    // Offset inside v.rse_buf for stacked register r(32 + idx), skipping 64-slot NaT collection words.
    // The current frame (sof registers) sits immediately below k_bsp_end when flushed by cover+flushrs.
    uint64_t rse_slot_offset(const Vcpu& v, uint32_t idx) const {
        const uint32_t sof = static_cast<uint32_t>(v.guest.ifs & 0x7Fu);
        uint64_t frame_start_slot = (v.guest.bspstore & 0x1F8ULL) >> 3;
        if (v.guest.k_bsp_end > v.guest.rse_buf_pa &&
            (v.guest.k_bsp_end - v.guest.rse_buf_pa) <= sizeof(v.rse_buf) && sof > 0u) {
            uint64_t cur = (v.guest.k_bsp_end - v.guest.rse_buf_pa) >> 3;
            bool ok = true;
            for (uint32_t k = 0; k < sof; ++k) {
                if (cur == 0) { ok = false; break; }
                --cur;
                if ((cur & 63u) == 63u) {
                    if (cur == 0) { ok = false; break; }
                    --cur;
                }
            }
            if (ok) frame_start_slot = cur;
        }
        uint64_t cur = frame_start_slot;
        if ((cur & 63u) == 63u) ++cur;
        for (uint32_t k = 0; k < idx; ++k) {
            ++cur;
            if ((cur & 63u) == 63u) ++cur;
        }
        return cur * 8u;
    }

    void swap_banks(Vcpu& v) {
        for (int i = 0; i < 16; ++i) {
            const uint64_t tmp = v.guest.r[16 + i];
            v.guest.r[16 + i] = v.vpd->vbgr[i];
            v.vpd->vbgr[i] = tmp;
        }
    }

    // Bump shadow RID generation to invalidate all guest shadow TLB entries in O(1);
    // only execute a physical ptc.e when all 16 generations wrap around!
    void bump_rid_gen(Vcpu& v) {
        shadow_vhpt_invalidate_all(v);
        v.rid_gen = (v.rid_gen + 1u) & (kRidGens - 1u);
        sync_shadow_rrs(v);
        if (v.rid_gen == 0u && ops_.tlb_purge_all) ops_.tlb_purge_all();
    }

    // Compute unique machine RID for a VM's region (metaphysical vs virtual),
    // incorporating vCPU rid_gen so bulk flushes avoid ptc.e 15 out of 16 times!
    uint64_t make_shadow_rr(const Vcpu& v, uint32_t reg) const {
        const bool virt = (v.vpd->vpsr & (kPsrDt | kPsrIt)) != 0;
        const uint64_t grr = v.vpd->vrr[reg & 7u];
        // Separate virtual RIDs (0..0x7FFF) from metaphysical RIDs (0xFFF8..0xFFFF).
        const uint32_t guest_rid = virt ? static_cast<uint32_t>((grr >> kRrRidShift) & 0x7FFFu)
                                        : (0xFFF8u + (reg & 7u));
        const uint32_t host_rid = (v.vm->rid_base + (v.rid_gen << 16) + guest_rid) & 0xFFFFFFu;
        const uint8_t ps = static_cast<uint8_t>((grr >> kRrPsShift) & 0x3Fu);
        const uint64_t use_ps = (virt && ps >= 12u && ps <= 28u) ? ps : 12ULL;
        const uint64_t ve = v.vhpt ? kRrVe : 0ULL;
        return (static_cast<uint64_t>(host_rid) << kRrRidShift) | (use_ps << kRrPsShift) | ve;
    }

    void sync_shadow_rrs(Vcpu& v) {
        for (uint32_t r = 0; r < 8u; ++r) v.guest.shadow_rr[r] = make_shadow_rr(v, r);
    }

    // Compute real hardware cr.ipsr for entering VT-i guest mode:
    // Always PSR.vm=1, PSR.bn=1 (bank-0 reserved for VMM IVT), PSR.it/dt/rt=1, PSR.ic=1, PSR.i=1.
    // Demote guest CPL 0..1 to hardware CPL=2 so PL=0 VMM TRs (dtr[7] shadow VHPT) are never guest-writable.
    void sync_host_ipsr(Vcpu& v) {
        const uint64_t vpsr = v.vpd->vpsr;
        const uint64_t pass = kPsrBe | kPsrUp | kPsrAc | kPsrMfl | kPsrMfh | kPsrDfl | kPsrDfh |
                              kPsrRiMask | kPsrSs | kPsrEd | kPsrDa | kPsrIa;
        const uint64_t guest_cpl = (vpsr & kPsrCplMask) >> 32;
        const uint64_t host_cpl = guest_cpl < 2ULL ? 2ULL : guest_cpl;
        v.guest.host_ipsr = (vpsr & pass) | (host_cpl << 32) | kPsrVm | kPsrBn | kPsrIc | kPsrI | kPsrDt | kPsrRt | kPsrIt;
    }

    void complete_mmio(Vcpu& v, uint64_t load_val) {
        if (!v.mmio_pending) return;
        const DecodedMmio op = v.mmio_op;
        v.mmio_pending = false;
        const uint64_t mask = (op.size == 8u) ? ~0ULL : ((1ULL << (op.size * 8u)) - 1ULL);
        if (op.kind == MmioKind::kLoad || op.kind == MmioKind::kXchg || op.kind == MmioKind::kCmpxchg) {
            write_gr(v, op.val_reg, load_val & mask);
        }
        if (op.has_imm_inc && op.base_reg != 0) {
            const uint64_t base = read_gr(v, op.base_reg);
            write_gr(v, op.base_reg, base + static_cast<uint64_t>(static_cast<int64_t>(op.imm_inc)));
        } else if (op.has_reg_inc && op.base_reg != 0) {
            const uint64_t base = read_gr(v, op.base_reg);
            write_gr(v, op.base_reg, base + read_gr(v, op.post_reg));
        }
        advance_slot(v.guest.iip, v.vpd->vpsr);
        sync_host_ipsr(v);
    }

    StepResult handle_tlb_fault(Vcpu& v, uint64_t vec, abi::VmRun& run) {
        const uint64_t ifa = v.guest.ifa;
        const bool is_inst = (vec == kVecItlbMiss || vec == kVecAltItlbMiss || vec == kVecInstAccessBit);
        const bool is_write = (v.guest.isr & kIsrW) != 0 || vec == kVecDirtyBit;
        const bool guest_xlate = is_inst ? ((v.vpd->vpsr & kPsrIt) != 0) : ((v.vpd->vpsr & kPsrDt) != 0);

        uint64_t gpa = 0;
        uint64_t guest_pte = kPtePresent | kPteAccessed | kPteDirty | kPteArRwx;
        uint8_t ps = 12u;
        uint32_t key = 0;
        bool pkr_force_ro = false;

        if (!guest_xlate) {
            // Metaphysical mode: guest physical address directly in IFA (bit 63 = uncacheable)
            gpa = ifa & kPhysAddrMask;
            if (ifa & kPhysUcBit) guest_pte = (guest_pte & ~kPteMaMask) | kPteMaUc;
        } else {
            const uint64_t rr = v.vpd->vrr[(ifa >> 61) & 7u];
            if (!v.vtlb.lookup(ifa, rr, v.vpd->vcr[kCrPta], is_inst, &v.vm->phys, gpa, guest_pte, ps, &key)) {
                // Not in guest vTLB/VHPT -> reflect TLB miss to guest IVT!
                const bool vhpt_on = ((v.vpd->vcr[kCrPta] & kPtaVe) != 0) && ((rr & kRrVe) != 0);
                const uint64_t gvec = is_inst ? (vhpt_on ? kVecItlbMiss : kVecAltItlbMiss)
                                              : (vhpt_on ? kVecDtlbMiss : kVecAltDtlbMiss);
                if (v.vpd->vcr[kCrIva] != 0) {
                    reflect_interruption(v, gvec, ifa, v.guest.isr, 0);
                    return StepResult::kResume;
                }
                run.exit = abi::VmExit{};
                run.exit.reason = abi::kVmExitVendor;
                run.exit.vector = gvec;
                run.exit.iip = v.guest.iip;
                run.exit.ipsr = v.vpd->vpsr;
                run.exit.ifa = ifa;
                run.exit.isr = v.guest.isr;
                return StepResult::kExit;
            }
            // Enforce IA-64 Protection Key Registers (pkr[0..15]) when guest sets PSR.pk=1!
            if ((v.vpd->vpsr & kPsrPk) != 0) {
                bool key_found = false;
                uint64_t matched_pkr = 0;
                for (uint32_t k = 0; k < 16u; ++k) {
                    const uint64_t p = v.pkr[k];
                    if ((p & kPkrValid) != 0 && static_cast<uint32_t>((p >> kPkrKeyShift) & 0xFFFFFFu) == key) {
                        key_found = true;
                        matched_pkr = p;
                        break;
                    }
                }
                if (!key_found) {
                    const uint64_t kvec = is_inst ? kVecInstKeyMiss : kVecDataKeyMiss;
                    if (v.vpd->vcr[kCrIva] != 0) {
                        reflect_interruption(v, kvec, ifa, v.guest.isr, 0);
                        return StepResult::kResume;
                    }
                    run.exit = abi::VmExit{};
                    run.exit.reason = abi::kVmExitVendor;
                    run.exit.vector = kvec;
                    run.exit.iip = v.guest.iip;
                    run.exit.ipsr = v.vpd->vpsr;
                    run.exit.ifa = ifa;
                    run.exit.isr = v.guest.isr;
                    return StepResult::kExit;
                }
                const bool perm_denied = (is_inst && (matched_pkr & kPkrXd)) ||
                                         (!is_inst && !is_write && (matched_pkr & kPkrRd)) ||
                                         (!is_inst && is_write && (matched_pkr & kPkrWd));
                if (perm_denied) {
                    if (v.vpd->vcr[kCrIva] != 0) {
                        reflect_interruption(v, kVecKeyPermission, ifa, v.guest.isr, 0);
                        return StepResult::kResume;
                    }
                    run.exit = abi::VmExit{};
                    run.exit.reason = abi::kVmExitVendor;
                    run.exit.vector = kVecKeyPermission;
                    run.exit.iip = v.guest.iip;
                    run.exit.ipsr = v.vpd->vpsr;
                    run.exit.ifa = ifa;
                    run.exit.isr = v.guest.isr;
                    return StepResult::kExit;
                }
                if ((matched_pkr & kPkrWd) != 0) pkr_force_ro = true;
            }
            // Enforce guest Dirty-Bit / Access-Bit fault reflection when guest IVT is active
            if (v.vpd->vcr[kCrIva] != 0) {
                if ((guest_pte & kPteAccessed) == 0) {
                    reflect_interruption(v, is_inst ? kVecInstAccessBit : kVecDataAccessBit, ifa, v.guest.isr, 0);
                    return StepResult::kResume;
                }
                if (is_write && !is_inst && (guest_pte & kPteDirty) == 0) {
                    reflect_interruption(v, kVecDirtyBit, ifa, v.guest.isr, 0);
                    return StepResult::kResume;
                }
            }
        }

        // Look up GPA -> HPA with automatic large-page promotion when backing HPAs are contiguous!
        hal::PhysAddr base_hpa = 0;
        bool writable = false;
        uint8_t shadow_ps = 12u;
        const uint8_t max_ps = guest_xlate ? ps : 20u; // up to guest page size in virtual mode, up to 1 MiB in metaphysical mode
        if (v.vm->phys.contiguous_span(gpa, max_ps, base_hpa, writable, shadow_ps)) {
            if (is_write && !writable) {
                // Write to ROM / write-protected GPA -> exit as MMIO write or reflect access-rights fault
                return emit_mmio_exit(v, gpa, run);
            }
            const bool eff_writable = writable && !pkr_force_ro;
            // Guard against any shadow page overlapping our reserved VMM shadow VHPT window
            if (ifa >= kShadowVhptVa && ifa < kShadowVhptVa + kShadowVhptSize) {
                return emit_mmio_exit(v, gpa, run);
            }
            uint64_t aligned_va = ifa & ~((1ULL << shadow_ps) - 1ULL);
            if (aligned_va <= kShadowVhptVa + kShadowVhptSize - 1ULL &&
                aligned_va + (1ULL << shadow_ps) - 1ULL >= kShadowVhptVa) {
                shadow_ps = 12u;
                hal::PhysAddr hpa4k = 0;
                v.vm->phys.lookup(gpa, hpa4k, writable);
                base_hpa = hpa4k & ~0xFFFULL;
                aligned_va = ifa & ~0xFFFULL;
            }
            uint64_t ma = guest_pte & kPteMaMask;
            uint64_t ar = guest_pte & kPteArMask;
            if (!eff_writable && (ar == kPteArRw || ar == kPteArRwx)) {
                ar = (ar == kPteArRwx) ? kPteArRx : kPteArR;
            }
            uint64_t pl = guest_xlate ? (guest_pte & kPtePlMask) : (3ULL << kPtePlShift);
            if ((pl >> kPtePlShift) < 2ULL) pl = 2ULL << kPtePlShift; // matches hardware CPL >= 2 demotion
            const uint64_t shadow_pte = base_hpa | kPtePresent | ma | kPteAccessed |
                                        (eff_writable ? kPteDirty : 0ULL) | pl | ar;
            const uint64_t shadow_rr = v.guest.shadow_rr[(ifa >> 61) & 7u];
            if (ops_.tlb_insert) ops_.tlb_insert(is_inst, aligned_va, shadow_pte, shadow_ps, shadow_rr);
            // Populate hardware shadow VHPT when page size matches region's VHPT hash granularity (rr.ps)
            const uint8_t rr_ps = static_cast<uint8_t>((shadow_rr >> kRrPsShift) & 0x3Fu);
            if (v.vhpt && shadow_ps == rr_ps) {
                shadow_vhpt_insert(v, aligned_va, shadow_rr, shadow_pte, shadow_ps);
            }
            return StepResult::kResume;
        }

        // Unmapped GPA -> MMIO! (Instruction fetch from unmapped GPA is fatal/vendor exit)
        if (is_inst) {
            run.exit = abi::VmExit{};
            run.exit.reason = abi::kVmExitMmio;
            run.exit.mmio_gpa = gpa;
            run.exit.mmio_size = 0;
            run.exit.vector = vec;
            run.exit.iip = v.guest.iip;
            run.exit.ipsr = v.vpd->vpsr;
            run.exit.ifa = ifa;
            run.exit.isr = v.guest.isr;
            return StepResult::kExit;
        }
        return emit_mmio_exit(v, gpa, run);
    }

    StepResult emit_mmio_exit(Vcpu& v, uint64_t gpa, abi::VmRun& run) {
        uint64_t bundle[2] = {0, 0};
        const uint8_t slot = static_cast<uint8_t>((v.vpd->vpsr >> kPsrRiShift) & 3u);
        DecodedMmio dec{};
        const bool ok_bundle = read_guest_bundle(v, v.guest.iip, bundle) &&
                               decode_mmio_insn(bundle[0], bundle[1], slot, dec);

        if (ok_bundle) {
            // If qualifying predicate is false, skip cleanly without touching device!
            if ((v.guest.pr & (1ULL << dec.qp)) == 0) {
                advance_slot(v.guest.iip, v.vpd->vpsr);
                sync_host_ipsr(v);
                return StepResult::kResume;
            }

            // Fast in-kernel handling for virtual IOSAPIC & Local SAPIC IPI MMIO when irqchip is enabled!
            if (v.vm->iosapic.handles_iosapic(gpa)) {
                v.mmio_pending = true;
                v.mmio_op = dec;
                v.mmio_gpa = gpa;
                if (dec.kind == MmioKind::kStore) {
                    const uint32_t val = static_cast<uint32_t>(read_gr(v, dec.val_reg));
                    const auto d = v.vm->iosapic.mmio_write(gpa, val);
                    if (d.fire && d.dest_vcpu < v.vm->vcpu_count) {
                        Vcpu& t = v.vm->vcpus[d.dest_vcpu];
                        t.lsapic.set_vector(*t.vpd, d.vector);
                        __atomic_store_n(&t.wake_flag, 1u, __ATOMIC_RELEASE);
                    }
                    complete_mmio(v, 0);
                    return StepResult::kResume;
                }
                const uint32_t rd = v.vm->iosapic.mmio_read(gpa);
                complete_mmio(v, rd);
                return StepResult::kResume;
            }
            if (v.vm->iosapic.handles_lsapic(gpa) && dec.kind == MmioKind::kStore) {
                const uint64_t val = read_gr(v, dec.val_reg);
                inject_msi(*v.vm, gpa, static_cast<uint32_t>(val));
                v.mmio_pending = true;
                v.mmio_op = dec;
                v.mmio_gpa = gpa;
                complete_mmio(v, 0);
                return StepResult::kResume;
            }
        }

        run.exit = abi::VmExit{};
        run.exit.reason = abi::kVmExitMmio;
        run.exit.mmio_gpa = gpa;
        run.exit.vector = v.guest.exit_vec;
        run.exit.iip = v.guest.iip;
        run.exit.ipsr = v.vpd->vpsr;
        run.exit.ifa = v.guest.ifa;
        run.exit.isr = v.guest.isr;
        run.exit.bundle[0] = bundle[0];
        run.exit.bundle[1] = bundle[1];
        run.exit.slot = slot;

        if (ok_bundle) {
            run.exit.mmio_size = dec.size;
            run.exit.mmio_write = (dec.kind == MmioKind::kStore) ? 1u : 0u;
            run.exit.reg = dec.val_reg;
            const uint64_t mask = (dec.size == 8u) ? ~0ULL : ((1ULL << (dec.size * 8u)) - 1ULL);
            if (dec.kind == MmioKind::kStore) {
                run.exit.mmio_data = read_gr(v, dec.val_reg) & mask;
            } else if (dec.kind == MmioKind::kXchg || dec.kind == MmioKind::kCmpxchg) {
                run.exit.mmio_write = 1u;
                run.exit.mmio_data = read_gr(v, dec.xchg_reg) & mask;
            }
            v.mmio_pending = true;
            v.mmio_op = dec;
            v.mmio_gpa = gpa;
        }
        return StepResult::kExit;
    }

    StepResult handle_virt_fault(Vcpu& v, abi::VmRun& run) {
        uint64_t bundle[2] = {0, 0};
        const uint8_t slot = static_cast<uint8_t>((v.vpd->vpsr >> kPsrRiShift) & 3u);
        DecodedPriv dec{};
        if (!read_guest_bundle(v, v.guest.iip, bundle) || !decode_priv_insn(bundle[0], bundle[1], slot, dec)) {
            run.exit = abi::VmExit{};
            run.exit.reason = abi::kVmExitVendor;
            run.exit.vector = kVecVirtFault;
            run.exit.iip = v.guest.iip;
            run.exit.ipsr = v.vpd->vpsr;
            run.exit.ifa = v.guest.ifa;
            run.exit.isr = v.guest.isr;
            run.exit.iim = v.guest.iim;
            run.exit.bundle[0] = bundle[0];
            run.exit.bundle[1] = bundle[1];
            run.exit.slot = slot;
            return StepResult::kExit;
        }

        // Check qualifying predicate
        if ((v.guest.pr & (1ULL << dec.qp)) == 0) {
            advance_slot(v.guest.iip, v.vpd->vpsr);
            sync_host_ipsr(v);
            return StepResult::kResume;
        }

        // Privileged instructions require guest CPL == 0 (except mov r=psr.um, mov psr.um=r, sum, rum, fc, cpuid, ar.itc when !psr.si)
        const uint64_t cpl = (v.vpd->vpsr >> kPsrCplShift) & 3ULL;
        const bool user_ok = (dec.op == PrivOp::kSum || dec.op == PrivOp::kRum ||
                              dec.op == PrivOp::kMovToPsrUm || dec.op == PrivOp::kMovFromPsrUm ||
                              dec.op == PrivOp::kMovFromCpuid || dec.op == PrivOp::kFc ||
                              (dec.op == PrivOp::kMovFromAr && dec.r3 == kArItc && (v.vpd->vpsr & kPsrSi) == 0));
        if (cpl != 0 && !user_ok) {
            reflect_interruption(v, kVecGeneralExc, 0, kGePrivOp, 0);
            return StepResult::kResume;
        }

        Vpd& vpd = *v.vpd;
        switch (dec.op) {
        case PrivOp::kSsm:
            vpd.vpsr |= (static_cast<uint64_t>(dec.imm) & kPsrSmMask);
            sync_shadow_rrs(v);
            break;
        case PrivOp::kRsm:
            vpd.vpsr &= ~(static_cast<uint64_t>(dec.imm) & kPsrSmMask);
            sync_shadow_rrs(v);
            break;
        case PrivOp::kSum:
            vpd.vpsr |= (static_cast<uint64_t>(dec.imm) & kPsrUmMask);
            break;
        case PrivOp::kRum:
            vpd.vpsr &= ~(static_cast<uint64_t>(dec.imm) & kPsrUmMask);
            break;
        case PrivOp::kMovToPsrL:
            vpd.vpsr = (vpd.vpsr & ~0xFFFFFFFFULL) | (read_gr(v, dec.r2) & 0xFFFFFFFFULL);
            sync_shadow_rrs(v);
            break;
        case PrivOp::kMovFromPsr:
            write_gr(v, dec.r1, vpd.vpsr & 0x00000003FFFFFFFFULL); // PSR[36:35,33:32,27:0]
            break;
        case PrivOp::kMovToPsrUm:
            vpd.vpsr = (vpd.vpsr & ~kPsrUmMask) | (read_gr(v, dec.r2) & kPsrUmMask);
            break;
        case PrivOp::kMovFromPsrUm:
            write_gr(v, dec.r1, vpd.vpsr & kPsrUmMask);
            break;
        case PrivOp::kMovToCr: {
            const uint64_t val = read_gr(v, dec.r2);
            if (dec.r3 == kCrEoi) {
                v.lsapic.write_eoi(vpd);
            } else if (dec.r3 == kCrTpr) {
                vpd.vcr[kCrTpr] = val & 0x100FFULL;
                v.lsapic.update_vhpi(vpd);
            } else if (dec.r3 == kCrIva) {
                vpd.vcr[kCrIva] = val & ~0x7FFFULL;
            } else if (dec.r3 == kCrIvr || (dec.r3 >= kCrIrr0 && dec.r3 <= kCrIrr3)) {
                // Read-only CRs
            } else if (dec.r3 < 128u) {
                vpd.vcr[dec.r3] = val;
            }
            break;
        }
        case PrivOp::kMovFromCr: {
            uint64_t val = 0;
            if (dec.r3 == kCrIvr) val = v.lsapic.read_ivr(vpd);
            else if (dec.r3 < 128u) val = vpd.vcr[dec.r3];
            write_gr(v, dec.r1, val);
            break;
        }
        case PrivOp::kMovToRr: {
            const uint32_t reg = static_cast<uint32_t>((read_gr(v, dec.r3) >> 61) & 7u);
            vpd.vrr[reg] = read_gr(v, dec.r2);
            v.guest.shadow_rr[reg] = make_shadow_rr(v, reg);
            break;
        }
        case PrivOp::kMovFromRr: {
            const uint32_t reg = static_cast<uint32_t>((read_gr(v, dec.r3) >> 61) & 7u);
            write_gr(v, dec.r1, vpd.vrr[reg]);
            break;
        }
        case PrivOp::kMovToPkr: {
            const uint32_t idx = static_cast<uint32_t>(read_gr(v, dec.r3) & 0xFu);
            const uint64_t val = read_gr(v, dec.r2);
            if (v.pkr[idx] != val) {
                v.pkr[idx] = val;
                if ((vpd.vpsr & kPsrPk) != 0) bump_rid_gen(v);
            }
            break;
        }
        case PrivOp::kMovFromPkr: {
            const uint32_t idx = static_cast<uint32_t>(read_gr(v, dec.r3) & 0xFu);
            write_gr(v, dec.r1, v.pkr[idx]);
            break;
        }
        case PrivOp::kMovFromCpuid: {
            const uint64_t idx = read_gr(v, dec.r3);
            write_gr(v, dec.r1, idx < 5u ? vpd.vcpuid[idx] : 0ULL);
            break;
        }
        case PrivOp::kMovToAr: {
            const uint64_t val = read_gr(v, dec.r2);
            if (dec.r3 == kArItc) {
                const uint64_t now = ops_.timer_now ? ops_.timer_now() : 0ULL;
                v.lsapic.itc_offset_ = val - now;
            } else if (dec.r3 <= kArK7) {
                v.guest.kr[dec.r3] = val;
            }
            break;
        }
        case PrivOp::kMovFromAr: {
            uint64_t val = 0;
            if (dec.r3 == kArItc) val = (ops_.timer_now ? ops_.timer_now() : 0ULL) + v.lsapic.itc_offset_;
            else if (dec.r3 <= kArK7) val = v.guest.kr[dec.r3];
            write_gr(v, dec.r1, val);
            break;
        }
        case PrivOp::kItcD:
        case PrivOp::kItcI: {
            const bool is_inst = dec.op == PrivOp::kItcI;
            const uint64_t va = vpd.vcr[kCrIfa];
            const uint64_t rr = vpd.vrr[(va >> 61) & 7u];
            const uint32_t rid = static_cast<uint32_t>((rr >> kRrRidShift) & 0xFFFFFFu);
            const uint8_t ps = Vtlb::clamp_ps(vpd.vcr[kCrItir]);
            const uint64_t srr = v.guest.shadow_rr[(va >> 61) & 7u];
            v.vtlb.insert_tc(is_inst, va, vpd.vcr[kCrItir], read_gr(v, dec.r2), rid);
            if (ps <= 12u) {
                shadow_vhpt_invalidate_page(v, va, srr);
                if (ops_.tlb_purge_page) ops_.tlb_purge_page(va & ~0xFFFULL, 12u, srr);
            } else {
                bump_rid_gen(v);
            }
            break;
        }
        case PrivOp::kItrD:
        case PrivOp::kItrI: {
            const bool is_inst = dec.op == PrivOp::kItrI;
            const uint32_t slot = static_cast<uint32_t>(read_gr(v, dec.r3) & 7u);
            const uint64_t va = vpd.vcr[kCrIfa];
            const uint64_t rr = vpd.vrr[(va >> 61) & 7u];
            const uint32_t rid = static_cast<uint32_t>((rr >> kRrRidShift) & 0xFFFFFFu);
            v.vtlb.insert_tr(is_inst, slot, va, vpd.vcr[kCrItir], read_gr(v, dec.r2), rid);
            bump_rid_gen(v);
            break;
        }
        case PrivOp::kPtcE:
            v.vtlb.purge_all_tc();
            bump_rid_gen(v);
            break;
        case PrivOp::kPtcL:
        case PrivOp::kPtcG:
        case PrivOp::kPtcGa:
        case PrivOp::kPtrD:
        case PrivOp::kPtrI: {
            const uint64_t va = read_gr(v, dec.r3);
            const uint8_t ps = static_cast<uint8_t>((read_gr(v, dec.r2) >> 2) & 0x3Fu);
            const uint64_t rr = vpd.vrr[(va >> 61) & 7u];
            const uint32_t rid = static_cast<uint32_t>((rr >> kRrRidShift) & 0xFFFFFFu);
            const uint64_t srr = v.guest.shadow_rr[(va >> 61) & 7u];
            const bool is_tr = (dec.op == PrivOp::kPtrD || dec.op == PrivOp::kPtrI);
            const bool inst = (dec.op != PrivOp::kPtrD);
            const bool data = (dec.op != PrivOp::kPtrI);
            v.vtlb.purge_range(va, ps, rid, is_tr, inst, data);
            if (dec.op == PrivOp::kPtcG || dec.op == PrivOp::kPtcGa) {
                for (uint32_t c = 0; c < v.vm->vcpu_count; ++c) {
                    if (c == v.id) continue;
                    // Signal remote vCPU to purge its own vtlb + bump RID generation safely (no unsynchronized remote write).
                    __atomic_store_n(&v.vm->vcpus[c].pending_vtlb_purge, 1u, __ATOMIC_RELEASE);
                    __atomic_store_n(&v.vm->vcpus[c].pending_flush, 1u, __ATOMIC_RELEASE);
                }
            }
            if (ps <= static_cast<uint8_t>((srr >> kRrPsShift) & 0x3Fu)) {
                shadow_vhpt_invalidate_page(v, va, srr);
                if (ops_.tlb_purge_page) ops_.tlb_purge_page(va & ~((1ULL << ps) - 1ULL), ps, srr);
            } else {
                bump_rid_gen(v);
            }
            break;
        }
        case PrivOp::kThash: {
            const uint64_t va = read_gr(v, dec.r3);
            write_gr(v, dec.r1, Vtlb::compute_thash(va, vpd.vcr[kCrPta], vpd.vrr[(va >> 61) & 7u]));
            break;
        }
        case PrivOp::kTtag: {
            const uint64_t va = read_gr(v, dec.r3);
            write_gr(v, dec.r1, Vtlb::compute_ttag(va, vpd.vrr[(va >> 61) & 7u]));
            break;
        }
        case PrivOp::kTpa: {
            const uint64_t va = read_gr(v, dec.r3);
            uint64_t gpa = 0, pte = 0;
            uint8_t ps = 12u;
            const uint64_t rr = vpd.vrr[(va >> 61) & 7u];
            if ((vpd.vpsr & kPsrDt) == 0) {
                write_gr(v, dec.r1, va & kPhysAddrMask);
            } else if (v.vtlb.lookup(va, rr, vpd.vcr[kCrPta], false, &v.vm->phys, gpa, pte, ps)) {
                write_gr(v, dec.r1, gpa);
            } else {
                reflect_interruption(v, kVecAltDtlbMiss, va, kIsrNa, 0);
                return StepResult::kResume;
            }
            break;
        }
        case PrivOp::kTak: {
            const uint64_t va = read_gr(v, dec.r3);
            uint64_t gpa = 0, pte = 0;
            uint8_t ps = 12u;
            uint32_t key = 0;
            const uint64_t rr = vpd.vrr[(va >> 61) & 7u];
            if ((vpd.vpsr & kPsrDt) != 0 && v.vtlb.lookup(va, rr, vpd.vcr[kCrPta], false, &v.vm->phys, gpa, pte, ps, &key)) {
                write_gr(v, dec.r1, static_cast<uint64_t>(key) << kItirKeyShift);
            } else {
                write_gr(v, dec.r1, 1ULL); // invalid key bit 0
            }
            break;
        }
        case PrivOp::kFc: {
            const uint64_t va = read_gr(v, dec.r3);
            uint64_t gpa = 0, pte = 0;
            uint8_t ps = 12u;
            bool ok = false;
            if ((vpd.vpsr & kPsrDt) == 0) {
                gpa = va & kPhysAddrMask;
                ok = true;
            } else {
                ok = v.vtlb.lookup(va, vpd.vrr[(va >> 61) & 7u], vpd.vcr[kCrPta], false, &v.vm->phys, gpa, pte, ps);
            }
            if (ok && ops_.icache_sync) {
                hal::PhysAddr hpa = 0;
                bool w = false;
                if (v.vm->phys.lookup(gpa, hpa, w)) ops_.icache_sync(hpa & ~31ULL, 32u);
            }
            break;
        }
        case PrivOp::kBsw0:
            if (vpd.vpsr & kPsrBn) {
                swap_banks(v);
                vpd.vpsr &= ~kPsrBn;
            }
            break;
        case PrivOp::kBsw1:
            if ((vpd.vpsr & kPsrBn) == 0) {
                swap_banks(v);
                vpd.vpsr |= kPsrBn;
            }
            break;
        case PrivOp::kCover:
            if ((vpd.vpsr & kPsrIc) == 0) vpd.vcr[kCrIfs] = (1ULL << 63) | (v.guest.ifs & 0x3FFFFFFFFFULL);
            v.guest.ifs = 1ULL << 63; // zero current frame markers while preserving valid bit for rfi
            break;
        case PrivOp::kRfi: {
            const uint64_t old_bn = vpd.vpsr & kPsrBn;
            const uint64_t new_psr = vpd.vcr[kCrIpsr] & ~kPsrVm;
            if ((new_psr & kPsrBn) != old_bn) swap_banks(v);
            vpd.vpsr = new_psr;
            v.guest.iip = vpd.vcr[kCrIip] & ~0xFULL;
            if ((vpd.vcr[kCrIfs] & (1ULL << 63)) != 0) v.guest.ifs = vpd.vcr[kCrIfs];
            sync_shadow_rrs(v);
            sync_host_ipsr(v);
            return StepResult::kResume; // do NOT advance slot after rfi!
        }
        case PrivOp::kVmsw0:
        case PrivOp::kVmsw1:
            break;
        default:
            break;
        }

        advance_slot(v.guest.iip, vpd.vpsr);
        sync_host_ipsr(v);
        return StepResult::kResume;
    }

    HwOps    ops_{};
    Vm       vms_[kMaxVms]{};
    Vcpu*    active_vcpu_[kMaxPcpus]{};
    Vpd*     vpd_pool_ = nullptr;
    hal::PhysAddr vpd_pool_pa_ = 0;
    uint32_t vpd_pool_count_ = 0;
    uint32_t vpd_pool_used_ = 0;
    uint8_t* vhpt_pool_ = nullptr;
    hal::PhysAddr vhpt_pool_pa_ = 0;
    uint32_t vhpt_pool_count_ = 0;
};

} // namespace hal::ia64_vti
