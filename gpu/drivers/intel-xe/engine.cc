// Intel Xe (DG1) execlists engines without GuC: shared PPGTT, LRC images, rings, requests, CSB and breadcrumbs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gt.h"
#include "regs.h"
#include "xe_genxml.h"
#include "xe_tables.h"
#include "core/mem.h"

namespace fb::xe {

// PPGTT directories below the root: 512 entries per 4 KiB table (gen8 format).
// DG1 is 4-level (root = L3, bits 47:39); Battlemage is 5-level (root = L4, bits 56:48, then L3).
struct PpgttPd {
    Mem mem;
    Mem pt[512];
};
struct PpgttPdp {
    Mem mem;
    PpgttPd* pd[512];
};
struct PpgttPml4 {
    Mem mem;
    PpgttPdp* pdp[512];
};

namespace {

namespace T = tables::i915;

// Engine registers relative to the engine base (L/gt/intel_engine_regs.h).
constexpr uint32_t kRingTail = 0x30, kRingHead = 0x34, kRingCtl = 0x3c;
constexpr uint32_t kHwsPga = 0x80, kHwstam = 0x98, kMiMode = 0x9c, kEir = 0xb0, kEmr = 0xb4;
constexpr uint32_t kEsr = 0xb8, kCmdCctl = 0xc4, kExeclistStatusLo = 0x234, kRingMode = 0x29c, kCsbPtr = 0x3a0;
constexpr uint32_t kActhd = 0x74, kElsq = 0x510, kElCtrl = 0x550, kCsbMmio0 = 0x370, kCsbMmio6 = 0x3c0;
constexpr uint32_t kResetCtl = 0xd0, kResetRequest = 1, kResetReady = 2, kResetCatError = 4;
constexpr uint32_t kModeIdle = 1u << 9, kPrefetchDisable = 1u << 10;
constexpr uint32_t kStopRing = 1u << 8, kDisableLegacyMode = 1u << 3, kElCtrlLoad = 1;
// GT-level registers (L/gt/intel_gt_regs.h:365, 961, 1052; L/i915_perf_oa_regs.h:93).
constexpr uint32_t kGdrst = 0x941c, kMsgIdleRcs = 0x8000, kMsgIdleVcs = 0x8004, kMsgIdleBcs = 0x800c, kPwrgtDomainStatus = 0xa2a0;
constexpr uint32_t kPatIndex = 0x4800, kLncfMocs = 0xb020, kOaTlbInv = 0xceec;
constexpr uint32_t kCsbIdle = 0x7ff, kCsbIdleXehp = 0xffff; // ACM vol 2d "Context Status"
using intel::kHangLookUs;
// Engine class in the context descriptor (L/gt/intel_engine_types.h).
constexpr uint32_t kRenderClass = 0, kVideoClass = 1, kCopyClass = 3;

// gen12_pte_encode() with PAT index 3 (uncached), gen8_pde_encode() (L/gt/gen8_ppgtt.c:19-86).
constexpr uint64_t kPteP = 1, kPteRw = 2, kPtePat3 = 1u << 3 | 1u << 4, kPteLm = 1u << 11;
// 12.70: PAT index 2 is uncached, 3 write-back and coherent with the CPU caches (xe_pat.c, XE_CACHE_NONE / WB).
constexpr uint64_t kPtePat2 = 1u << 4;
uint64_t lm_pat(const Device& d) { return d.mtl ? kPtePat2 : kPtePat3; }
uint64_t sys_pat(const Device& d) { return d.mtl ? kPtePat3 : 0; }
constexpr uint64_t kPdePs2M = 1u << 7; // GEN8_PDE_PS_2M
constexpr uint64_t kAddrMask = 0x0000fffffffff000ull;

void wmb() { __atomic_thread_fence(__ATOMIC_SEQ_CST); }
uint32_t ld(const volatile uint32_t* p) { return abi::le32_to_cpu(*p); }
void put(volatile uint32_t* p, uint32_t v) { *p = abi::cpu_to_le32(v); }

void fill_page(Device& d, const Mem& m, uint32_t v) {
    auto* p = reinterpret_cast<volatile uint32_t*>(cpu_ptr(d, m.lmem));
    for (uint64_t i = 0; i < m.size / 4; ++i) put(p + i, v);
}

Mem table_page(Device& d) {
    Mem m = lmem_alloc(d, kPage, kPage, true);
    if (m) fill_page(d, m, 0);
    return m;
}

void wr_entry(Device& d, const Mem& table, uint32_t idx, uint64_t v) {
    auto* p = reinterpret_cast<volatile uint32_t*>(cpu_ptr(d, table.lmem + idx * 8));
    put(p, static_cast<uint32_t>(v));
    put(p + 1, static_cast<uint32_t>(v >> 32));
}

// Walk and populate (L4 ->) L3 -> PDP -> PD -> PT for one 4 KiB page, or down to the PD for a 2 MiB one; pte 0 clears.
bool set_pte(Device& d, uint64_t va, uint64_t pte, bool big) {
    Ppgtt& g = *d.ppgtt;
    const uint32_t i5 = va >> 48 & 511, i4 = va >> 39 & 511, i3 = va >> 30 & 511, i2 = va >> 21 & 511,
                   i1 = va >> 12 & 511;
    // From 12.70 on non-leaf entries carry the PAT index XE_CACHE_NONE in the PDE PAT0/1 bits (xe_vm.c:1409-1445).
    const uint64_t pde_flags = kPteRw | kPteP | (d.gmd() ? lm_pat(d) : 0);
    // Xe2 (Battlemage, vm_max_level = 4) has a fifth top level indexed by VA bits 56:48.
    PpgttPml4* pml4 = nullptr;
    if (d.bmg) {
        PpgttPml4*& parent = g.l3[i5];
        if (!parent) {
            if (!pte) return true;
            if (!(parent = gpu::make<PpgttPml4>()) || !(parent->mem = table_page(d))) return false;
            wr_entry(d, g.root, i5, dev_addr(d, parent->mem.lmem) | pde_flags);
        }
        pml4 = parent;
    }
    PpgttPdp*& pdp = d.bmg ? pml4->pdp[i4] : g.pdp[i4];
    if (!pdp) {
        if (!pte) return true;
        if (!(pdp = gpu::make<PpgttPdp>()) || !(pdp->mem = table_page(d))) return false;
        wr_entry(d, d.bmg ? pml4->mem : g.root, i4, dev_addr(d, pdp->mem.lmem) | pde_flags);
    }
    PpgttPd*& pd = pdp->pd[i3];
    if (!pd) {
        if (!pte) return true;
        if (!(pd = gpu::make<PpgttPd>()) || !(pd->mem = table_page(d))) return false;
        wr_entry(d, pdp->mem, i3, dev_addr(d, pd->mem.lmem) | pde_flags);
    }
    Mem& pt = pd->pt[i2];
    if (big) { // a table from earlier small pages of this range comes back when the large one goes
        wr_entry(d, pd->mem, i2, pte ? pte | kPdePs2M : pt ? dev_addr(d, pt.lmem) | pde_flags : 0);
        return true;
    }
    if (!pt) {
        if (!pte) return true;
        if (!(pt = table_page(d))) return false;
        wr_entry(d, pd->mem, i2, dev_addr(d, pt.lmem) | pde_flags);
    }
    wr_entry(d, pt, i1, pte);
    return true;
}

void tlb_invalidate_all(Device& d) {
    if (d.vf) { // engine TLBs within this VF are invalidated through the GuC (xe_guc_tlb_inval.c)
        if (d.guc_ready) (void)guc_tlb_invalidate(d, reg::kGucTlbInvalFull);
        return;
    }
    if (d.bcs && d.bcs->ok) engine_tlb_invalidate(*d.bcs);
    if (d.rcs && d.rcs->ok) engine_tlb_invalidate(*d.rcs);
}

// Size of the page that maps offset off of m: 2 MiB wherever both addresses and the rest allow it, and on integrated
// parts the system pages behind it are contiguous.
uint64_t page_at(const Device& d, const Mem& m, uint64_t off) {
    if (((m.gtt + off) | (m.lmem + off)) & (kBigPage - 1) || m.size - off < kBigPage) return kPage;
    if (d.igpu) {
        const uint64_t first = dev_addr(d, m.lmem + off);
        if (first & (kBigPage - 1)) return kPage;
        for (uint64_t at = kPage; at < kBigPage; at += kPage)
            if (dev_addr(d, m.lmem + off + at) != first + at) return kPage;
    }
    return kBigPage;
}

bool ppgtt_map(Device& d, const Mem& m) {
    for (uint64_t off = 0, n; off < m.size; off += n) {
        n = page_at(d, m, off);
        const uint64_t pte = (dev_addr(d, m.lmem + off) & kAddrMask) | (d.igpu ? 0 : kPteLm) | lm_pat(d) | kPteRw | kPteP;
        if (!set_pte(d, m.gtt + off, pte, n == kBigPage)) return false;
    }
    tlb_invalidate_all(d);
    return true;
}

void ppgtt_unmap(Device& d, const Mem& m) {
    for (uint64_t off = 0, n; off < m.size; off += n) n = page_at(d, m, off), (void)set_pte(d, m.gtt + off, 0, n == kBigPage);
    tlb_invalidate_all(d);
}

uint32_t rd(Engine& e, uint32_t r) { return e.d->rd(e.base + r); }
void wr(Engine& e, uint32_t r, uint32_t v) { e.d->wr(e.base + r, v); }

// reset_csb_pointers() (L/gt/intel_execlists_submission.c:2804-2843).
void csb_reset(Engine& e) {
    Device& d = *e.d;
    const uint32_t reset = kCsbEntries - 1;
    if (!d.bmg) { // 0x3a0 is not the Xe2 CSB pointer (readback 0xf00f); leave it alone for now
        wr(e, kCsbPtr, 0xffffu << 16 | reset << 8 | reset);
        (void)rd(e, kCsbPtr);
    }
    put(hws(e) + kHwsCsbWrite, reset);
    for (uint32_t i = 0; i < kCsbEntries * 2; ++i) hws(e)[kHwsCsb + i] = ~0u;
    if (!d.bmg) {
        wr(e, kCsbPtr, 0xffffu << 16 | reset << 8 | reset);
        (void)rd(e, kCsbPtr);
    }
    e.csb_head = reset;
}

// process_csb() with the gen12 parse; stale entries come from EXECLISTS_STATUS_BUF{,2} (wa_csb_read).
void csb_process(Engine& e) {
    const uint32_t tail = ld(hws(e) + kHwsCsbWrite) & 0xff;
    if (tail >= kCsbEntries) return;
    while (e.csb_head != tail) {
        e.csb_head = (e.csb_head + 1) % kCsbEntries;
        volatile uint32_t* p = hws(e) + kHwsCsb + 2 * e.csb_head;
        uint32_t lo = ld(p), hi = ld(p + 1);
        if (lo == ~0u && hi == ~0u) {
            (void)e.d->wait_for([&] { return ld(p) != ~0u || ld(p + 1) != ~0u; }, 10);
            lo = ld(p), hi = ld(p + 1);
            if (lo == ~0u && hi == ~0u) {
                const uint32_t r = e.csb_head < 6 ? kCsbMmio0 + 8 * e.csb_head : kCsbMmio6 + 8 * (e.csb_head - 6);
                lo = rd(e, r), hi = rd(e, r + 4);
            }
        }
        p[0] = ~0u;
        p[1] = ~0u;
        if (e.d->mtl || e.d->bmg) { // Xe-HP: SW context IDs in bits 25:10, switch to the new queue in bit 1 of the upper dword
            const bool to_valid = (lo >> 10 & 0xffff) != kCsbIdleXehp, away_valid = (hi >> 10 & 0xffff) != kCsbIdleXehp;
            if (!away_valid || (hi & 2)) e.pending = false;
            e.active = to_valid;
            continue;
        }
        const bool to_valid = (lo >> 15 & 0x7ff) != kCsbIdle, away_valid = (hi >> 15 & 0x7ff) != kCsbIdle;
        if (!away_valid || (lo & 1)) e.pending = false; // promote of the ELSQ contents
        e.active = to_valid;
    }
    (void)rd(e, kCsbPtr); // "magic delay for tgl" posting read
}

bool engine_reset(Engine& e);

// VF progress adapter for HangWatch: avoids PF-only ACTHD/INSTDONE/RCS MMIO reads and reports LRC ring head.
struct VfWatchDev {
    const Device& d;
    Engine& e;
    const Sys& sys;
    uint32_t rd(uint32_t reg) const {
        return reg == e.base + 0x74 ? ld(lrc_regs(e) + kCtxRingHead + 1) : 0;
    }
};

// After a wait of kHangLookUs for request s without result
bool hung(Engine& e, uint32_t s) {
    if (e.d->vf) {
        guc_poll(*e.d);
        if (e.guc_reset_seen) return true;
        const VfWatchDev vd{*e.d, e, e.d->sys};
        return e.watch.look(vd, e.base, false, ld(hws(e) + kHwsSeqno), s);
    }
    return e.watch.look(*e.d, e.base, e.kind == EngineKind::kRender, ld(hws(e) + kHwsSeqno), s);
}

// Requests stay below half the ring; entering a half waits for the last request of its previous lap.
bool ring_enter(Engine& e, uint32_t half) {
    if (half != e.half && e.half_seqno[half] && !engine_wait(e, e.half_seqno[half])) return false;
    e.half = half;
    e.touched |= 1u << half;
    return true;
}

// execlists_submit_ports(): port 1 empty, port 0 our context, then load (L/gt/intel_execlists_submission.c:905-939).
bool submit(Engine& e) {
    Device& d = *e.d;
    if (d.vf) {
        // GuC submission: publish the ring tail in the LRC context image and ask the GuC to schedule the context
        put(lrc_regs(e) + kCtxRingTail + 1, e.tail);
        wmb();
        if (d.bmg) d.wr(reg::kVfCap, 0); // flush WC writes before the GuC reads the context image
        return guc_submit(d, e);
    }
    while (!d.wait_for([&] {
        csb_process(e);
        return !e.pending || d.sys.stopping();
    }, kHangLookUs)) {
        if (!hung(e, e.seqno)) continue; // this request, not yet submitted
        d.log(e.name, ~0ull, ": ELSQ load not promoted");
        engine_dump(e);
        return engine_reset(e); // this request is lost with the others
    }
    if (e.pending) return false;
    put(lrc_regs(e) + kCtxRingTail + 1, e.tail);
    wmb();
    // xe_device_wmb(): on discrete GPUs wmb() alone does not flush WC writes to LMEM, a register write does.
    if (d.bmg) d.wr(reg::kVfCap, 0);
    const uint32_t cls = e.kind == EngineKind::kRender ? kRenderClass : e.kind == EngineKind::kVideo ? kVideoClass : kCopyClass;
    uint64_t desc;
    if (d.bmg) {
        // Xe2: no class/instance in the descriptor, SW context ID at bit 39 (xe_execlist.c:39).
        desc = (e.lrc.gtt & 0xfffff000u) | 0x18 | 0x100 | 1 |
               (static_cast<uint64_t>(e.ctx_id + 1) << 39); // xe_execlist.c: first ctx id is 2
        wr(e, kHwsPga, static_cast<uint32_t>(e.hwsp.gtt));
        (void)rd(e, kHwsPga);
    } else if (d.mtl) { // Xe-HP: SW context ID in bits 54:39, no engine class (ACM vol 8 "Context Descriptor Format")
        desc = (e.lrc.gtt & 0xfffff000u) | 0x18 | 0x100 | 1 | (e.first ? 4u : 0u) | static_cast<uint64_t>(e.ctx_id) << 39;
    } else {
        desc = (e.lrc.gtt & 0xfffff000u) | 0x18 | 0x100 | 1 | (e.first ? 4u : 0u) |
               static_cast<uint64_t>(e.ctx_id << 5 | 0u << 16 | cls << 29) << 32;
    }
    e.first = false;
    wr(e, kElsq + 8, 0);
    wr(e, kElsq + 12, 0);
    wr(e, kElsq, static_cast<uint32_t>(desc));
    wr(e, kElsq + 4, static_cast<uint32_t>(desc >> 32));
    wr(e, kElCtrl, kElCtrlLoad);
    e.pending = true;
    return true;
}

void emit_pipe_control(Engine& e, uint32_t flags0, uint32_t flags1, uint32_t addr, uint32_t data = 0) {
    ring_emit(e, T::GFX_OP_PIPE_CONTROL | flags0);
    ring_emit(e, flags1);
    ring_emit(e, addr);
    ring_emit(e, 0);
    ring_emit(e, data);
    ring_emit(e, 0);
}

void emit_flush_dw(Engine& e, uint32_t flags, uint32_t addr, uint32_t value) {
    ring_emit(e, kMiFlushDw | flags);
    ring_emit(e, addr);
    ring_emit(e, 0);
    ring_emit(e, value);
}

// LRC: PPHWSP page, state page with the LRI layout of e.offsets (L/gt/intel_lrc.c:49-104, 841-922, 1521-1574).
void lrc_init(Engine& e) {
    Device& d = *e.d;
    fill_page(d, e.lrc, 0);
    volatile uint32_t* regs = lrc_regs(e);
    uint32_t i = 0;
    for (const uint8_t* p = e.offsets; *p;) {
        if (*p & 0x80) {
            i += *p++ & 0x7f;
            continue;
        }
        uint32_t count = *p & 0x3f;
        const bool posted = *p++ & 0x40;
        put(regs + i++, 0x11000000 | (2 * count - 1) | (posted ? 1u << 12 : 0) | 1u << 19);
        while (count--) {
            uint32_t off = 0, v;
            do {
                v = *p++;
                off = off << 7 | (v & 0x7f);
            } while (v & 0x80);
            put(regs + i, e.base + (off << 2));
            i += 2;
        }
    }
    put(regs + i, 0x05000001); // MI_BATCH_BUFFER_END | BIT(0) closes the inhibited first image
    put(regs + kCtxContextControl + 1, reg::masked_en(1u << 3 | 1u << 0)); // INHIBIT_SYN_CTX_SWITCH, RESTORE_INHIBIT
    put(regs + kCtxTimestamp + 1, 0);
    put(regs + kCtxRingHead + 1, 0);
    put(regs + kCtxRingTail + 1, 0);
    put(regs + kCtxRingStart + 1, static_cast<uint32_t>(e.ring.gtt));
    put(regs + kCtxRingCtl + 1, static_cast<uint32_t>(e.ring_bytes - kPage) | 1);
    const uint64_t root = dev_addr(d, d.ppgtt->root.lmem);
    put(regs + kCtxPdp0Udw + 1, static_cast<uint32_t>(root >> 32));
    // Xe2 expects a PDE (present|RW|PAT) in CTX_PDP0 (xe_vm_pdp4_descriptor / xelp_pde_encode_bo).
    put(regs + kCtxPdp0Ldw + 1, static_cast<uint32_t>(root) | (d.bmg ? kPteRw | kPteP | kPtePat3 : 0u));
    put(regs + kCtxMiMode + 1, reg::masked_dis(kStopRing));
    // RPCS: one slice, slice power gating only on gen12 (intel_sseu_make_rpcs(), gen12_sseu_info_init()).
    if (e.kind == EngineKind::kRender)
        put(regs + kCtxRPwrClkState + 1, T::GEN8_RPCS_ENABLE | T::GEN8_RPCS_S_CNT_ENABLE | 1u << T::GEN11_RPCS_S_CNT_SHIFT);
}

// execlists engine resume (L/gt/intel_execlists_submission.c:2854-2963) and engine_fake_wa_init CMD_CCTL.
void engine_hw_init(Engine& e) {
    Device& d = *e.d;
    // default MOCS index: the uncached entry
    wr(e, kCmdCctl, reg::masked_field(0x3fff, d.uc_mocs << 1 << 7 | d.uc_mocs << 1));
    if (d.bmg) wr(e, e.base + 0xd4, reg::masked_en(1u << 7)); // CSFE_CHICKEN1 Priority_Mem_Read
    csb_reset(e);
    wr(e, kHwstam, ~0u);
    wr(e, kRingMode, reg::masked_en(kDisableLegacyMode));
    wr(e, kMiMode, reg::masked_dis(kStopRing));
    wr(e, kHwsPga, static_cast<uint32_t>(e.hwsp.gtt));
    (void)rd(e, kHwsPga);
    wr(e, kEmr, ~0u);
    wr(e, kEir, ~0u);
    if (const uint32_t esr = rd(e, kEsr)) d.log(e.name, ~0ull, ": engine error status at init ", esr);
    wr(e, kEmr, ~1u);
}

// MCR multicast access on MTL+: hold the steering semaphore with multicast, instance 0 (xe_gt_mcr.c:700-895).
void mcr_lock(Device& d) {
    (void)d.wait(0xfd0, 1, 1, 100); // STEER_SEMAPHORE
    d.wr(0xfd4, 1u << 31);          // MTL_MCR_SELECTOR: multicast
}
void mcr_unlock(Device& d) { d.wr(0xfd0, 1); }

} // namespace

void mcr_multicast_write(Device& d, uint32_t reg, uint32_t v) {
    mcr_lock(d);
    d.wr(reg, v);
    mcr_unlock(d);
}

uint32_t mcr_multicast_read(Device& d, uint32_t reg) {
    mcr_lock(d);
    const uint32_t v = d.rd(reg);
    mcr_unlock(d);
    return v;
}

namespace {

// LNCFCMOCS, which the render domain reset clears (intel_mocs.c:615-684)
// The MOCS table Intel requires on integrated Gen12 (TGL vol 6 "Required PAT & MOCS Tables", version 1);
// reserved indices take the uncached entry 3.
struct MocsReq {
    uint8_t index, l3cc, lecc, lrum, daom, ersc, scc, sse;
};
constexpr MocsReq kMocsReq[] = {
    {0, 3, 3, 3, 0, 0, 0, 0},  {2, 3, 3, 3, 0, 0, 0, 0},  {3, 1, 1, 0, 0, 0, 0, 0},  {4, 3, 1, 0, 0, 0, 0, 0},
    {5, 1, 3, 3, 0, 0, 0, 0},  {6, 1, 3, 1, 0, 0, 0, 0},  {7, 3, 3, 1, 0, 0, 0, 0},  {8, 1, 3, 2, 0, 0, 0, 0},
    {9, 3, 3, 2, 0, 0, 0, 0},  {10, 1, 3, 3, 1, 0, 0, 0}, {11, 3, 3, 3, 1, 0, 0, 0}, {12, 1, 3, 1, 1, 0, 0, 0},
    {13, 3, 3, 1, 1, 0, 0, 0}, {14, 1, 3, 2, 1, 0, 0, 0}, {15, 3, 3, 2, 1, 0, 0, 0}, {18, 3, 3, 3, 0, 0, 0, 3},
    {19, 3, 3, 3, 0, 0, 7, 0}, {20, 3, 3, 3, 0, 0, 3, 0}, {21, 3, 3, 3, 0, 0, 1, 0}, {22, 3, 3, 3, 0, 1, 3, 0},
    {23, 3, 3, 3, 0, 1, 7, 0}, {48, 3, 3, 3, 0, 0, 0, 0}, {49, 3, 1, 0, 0, 0, 0, 0}, {50, 1, 3, 3, 0, 0, 0, 0},
    {51, 1, 1, 0, 0, 0, 0, 0}, {60, 1, 3, 3, 0, 0, 0, 0}, {61, 3, 1, 0, 0, 0, 0, 0}, {62, 1, 3, 3, 0, 0, 0, 0},
    {63, 1, 3, 3, 0, 0, 0, 0},
};
constexpr uint32_t kGlobMocs = 0x4000, kMocsUcIgpu = 3;

const MocsReq& mocs_req(uint32_t idx) {
    for (const MocsReq& e : kMocsReq)
        if (e.index == idx) return e;
    return mocs_req(kMocsUcIgpu);
}

// GLOB_MOCS_LECC_x with TC 01b (LLC only) and LNCFCMOCSx (TGL vol 6 "GLOB_MOCS_LECC_x", "LNCFCMOCSx")
bool igpu_mocs(Device& d) {
    uint32_t bad = ~0u, got = 0;
    for (uint32_t i = 0; i < 64; ++i) {
        const MocsReq& e = mocs_req(i);
        const uint32_t v = e.lecc | 1u << 2 | uint32_t{e.lrum} << 4 | uint32_t{e.daom} << 6 | uint32_t{e.ersc} << 7 |
                           uint32_t{e.scc} << 8 | uint32_t{e.sse} << 17;
        d.wr(kGlobMocs + 4 * i, v);
        if (const uint32_t r = d.rd(kGlobMocs + 4 * i); r != v && bad == ~0u) bad = i, got = r;
    }
    for (uint32_t i = 0; i < 32; ++i) d.wr(kLncfMocs + 4 * i, uint32_t{mocs_req(2 * i + 1).l3cc} << 20 | uint32_t{mocs_req(2 * i).l3cc} << 4);
    if (bad == ~0u) return true;
    d.log("gt: GLOB_MOCS readback mismatch at ", bad, " read ", got);
    return false;
}

bool l3_mocs(Device& d) {
    if (d.mtl) return mtl_mocs(d);
    if (d.bmg) { // Xe2: GLOB_MOCS (MCR), 16 entries; UC is index 3, unused entries take index 4 (xe_mocs.c)
        static constexpr uint32_t kMocs[] = {0x00C, 0x10C, 0x130, 0x13C, 0x100};
        uint32_t bad = ~0u, got = 0;
        for (uint32_t i = 0; i < 16; ++i) {
            const uint32_t want = i < 5 ? kMocs[i] : kMocs[4];
            mcr_multicast_write(d, 0x4000 + 4 * i, want);
            const uint32_t v = mcr_multicast_read(d, 0x4000 + 4 * i);
            if (v != want && bad == ~0u) bad = i, got = v;
        }
        if (bad == ~0u) return true;
        d.log("gt: GLOBAL_MOCS readback mismatch at ", bad, " read ", got);
        return false;
    }
    if (d.igpu) return igpu_mocs(d);
    auto l3cc = [](uint32_t idx, uint32_t unused) {
        for (const auto& e : tables::kDg1Mocs)
            if (e.index == idx) return e.l3cc;
        return unused;
    };
    const uint32_t unused = l3cc(5, 0); // unused entries take entry 5 (L/gt/intel_mocs.c:474-480)
    for (uint32_t i = 0; i < 32; ++i) d.wr(kLncfMocs + 4 * i, l3cc(2 * i + 1, unused) << 16 | l3cc(2 * i, unused));
    return true;
}

void pause_us(Device& d, uint32_t us) {
    (void)d.wait_for([] { return false; }, us);
}

// Stop, reset request, engine domain reset (i915 gen8_reset_engines, gen6_hw_domain_reset)
bool domain_reset(Device& d, EngineKind kind, uint32_t base, const char* name) {
    const bool render = kind == EngineKind::kRender, video = kind == EngineKind::kVideo;
    d.wr(base + kMiMode, reg::masked_en(kStopRing));
    d.wr(base + kRingMode, reg::masked_en(kPrefetchDisable)); // Wa_22011802037, with the wait for pending force wakes
    (void)d.wait(base + kMiMode, kModeIdle, kModeIdle, 100000);
    const uint32_t idle = d.rd(render ? kMsgIdleRcs : video ? kMsgIdleVcs : kMsgIdleBcs);
    if (const uint32_t fw = (idle & idle >> 16 & 0x3e00) >> 9) {
        pause_us(d, 1);
        (void)d.wait(kPwrgtDomainStatus, fw, fw, 5000);
        pause_us(d, 1);
    }
    const uint32_t ctl = d.rd(base + kResetCtl);
    bool ok = true;
    if (ctl & kResetCatError) {
        d.wr(base + kResetCtl, reg::masked_en(kResetCatError));
        ok = d.wait(base + kResetCtl, kResetCatError, 0, 700);
    } else if (!(ctl & kResetReady)) {
        d.wr(base + kResetCtl, reg::masked_en(kResetRequest));
        ok = d.wait(base + kResetCtl, kResetReady, kResetReady, 700);
    }
    if (!ok) d.log(name, ~0ull, ": not ready for reset, RESET_CTL ", d.rd(base + kResetCtl));
    const uint32_t domain = render ? 1u << 1 : video ? 1u << 5 : 1u << 2;
    ok = true;
    for (uint32_t i = 0; ok && i < 2; ++i) { // the second one orders the register state behind the first
        d.wr(kGdrst, domain);
        ok = d.wait(kGdrst, domain, 0, 2000);
    }
    pause_us(d, 50);
    d.wr(base + kResetCtl, reg::masked_dis(kResetRequest));
    return ok;
}

// xe_lrc_ctx_init(): the ring starts with MI_ARB_ON_OFF | MI_ARB_ENABLE.
void seed_ring(Engine& e) {
    if (!e.d->bmg) return;
    ring_emit(e, kMiArbOnOff | 1);
    ring_emit(e, kMiNoop);
}

// Recovers an engine whose request does not complete: reset, then a new context. Unfinished requests are lost and
// count as complete.
bool engine_reset(Engine& e) {
    Device& d = *e.d;
    if (e.resetting) return e.ok = false;
    e.resetting = true;
    e.watch.restart();
    const uint32_t last = e.seqno + (e.open ? 1u : 0u), hung = ld(hws(e) + kHwsSeqno) + 1, lost = last + 1 - hung, work = e.work;
    bool ok = false;
    if (d.vf) {
        // VF hang recovery: disable/deregister this GuC context (never GDRST, which resets PF and all VFs),
        // rebuild LRC/ring state, and re-register the context under the same GuC context ID.
        ok = guc_context_stop(d, e);
        if (ok) {
            e.seqno = e.done = last;
            put(hws(e) + kHwsSeqno, last);
            e.tail = e.touched = e.half = e.open = e.half_seqno[0] = e.half_seqno[1] = 0;
            e.pending = e.active = false, e.first = true;
            ++e.resets;
            lrc_init(e);
            seed_ring(e);
            ok = guc_context_init(d, e) && guc_tlb_invalidate(d, reg::kGucTlbInvalFull);
            if (ok) {
                e.ok = true;
                ok = e.setup(d);
            }
        }
    } else {
        ok = domain_reset(d, e.kind, e.base, e.name);
        if (ok) {
            e.seqno = e.done = last;
            put(hws(e) + kHwsSeqno, last);
            e.tail = e.touched = e.half = e.open = e.half_seqno[0] = e.half_seqno[1] = 0;
            e.pending = e.active = false, e.first = true;
            ++e.resets;
            if (e.kind == EngineKind::kRender) (void)l3_mocs(d);
            lrc_init(e);
            engine_hw_init(e);
            seed_ring(e);
            engine_tlb_invalidate(e);
            e.ok = true;
            ok = e.setup(d);
        }
    }
    e.ok = ok, e.resetting = false;
    e.work = work, e.reset_log.add(hung);
    d.log(e.name, ~0ull, ok ? ": reset, lost requests " : ": reset failed, lost requests ", lost);
    if (d.base.gpu_reset) d.base.gpu_reset(&d.base, {ok, true, e.kind == EngineKind::kRender ? 0u : 1u, hung, last});
    return ok;
}

// Submits open requests, and finds those that hang or take too long while no client waits
bool rest_hook(FbDev* self) {
    Device& d = dev(self);
    bool rest = true;
    Engine* const engines[] = {d.rcs, d.bcs};
    for (Engine* e : engines)
        if (e && !engine_poll(*e, request_seqno(*e))) rest = false;
    return rest;
}

void stop_hook(FbDev* self) {
    Device& d = dev(self);
    if (self->hw_cursor_move) (void)self->hw_cursor_move(self, 0, 0, false);
    if (self->hw_set_scanout) (void)self->hw_set_scanout(self, 0, true);
    Engine* const engines[] = {d.rcs, d.bcs};
    for (Engine* e : engines)
        if (e) (void)d.wait_for([&] { return engine_poll(*e, request_seqno(*e)); }, 1000000);
    if (d.vf) {
        bool stopped = true;
        for (Engine* e : engines)
            if (e && !guc_context_stop(d, *e)) stopped = false;
        if (!guc_ctb_stop(d)) stopped = false;
        d.log(stopped ? "gt: VF GuC contexts stopped" : "gt: VF GuC teardown incomplete");
        if (stopped) (void)d.sys.dma_keep(d.bdf, false);
        return;
    }
    const bool stopped = engines_stop(d);
    d.log(stopped ? "gt: engines stopped" : "gt: engines do not stop");
    if (stopped) (void)d.sys.dma_keep(d.bdf, false);
}

bool on_map(Device& d, const Mem& m) { return ppgtt_map(d, m); }
void on_unmap(Device& d, const Mem& m) { ppgtt_unmap(d, m); }

} // namespace

volatile uint32_t* hws(Engine& e) { return reinterpret_cast<volatile uint32_t*>(cpu_ptr(*e.d, e.hwsp.lmem)); }
volatile uint32_t* lrc_regs(Engine& e) {
    return reinterpret_cast<volatile uint32_t*>(cpu_ptr(*e.d, e.lrc.lmem + kPage));
}

// GEN12_*_TLB_INV_CR plus Wa_2207587034 OA TLB invalidation (L/gt/intel_tlb.c:49-111).
void engine_tlb_invalidate(Engine& e) {
    Device& d = *e.d;
    wmb();
    d.wr(e.tlb_inv, 1);
    d.wr(kOaTlbInv, 1);
    if (!d.wait(e.tlb_inv, 1, 0, 4000)) d.log(e.name, ~0ull, ": TLB invalidation timeout");
}

// Scattered pages at consecutive PPGTT addresses, snooped (write-back PAT entry without the LMEM bit)
bool sysmem_alloc(Device& d, SysMem& m, uint64_t size, gpu::RangeHeap& space) {
    const uint32_t pages = static_cast<uint32_t>((size + kPage - 1) / kPage);
    gpu::Vec<uint64_t> bus;
    if (!d.ppgtt || !pages || !bus.resize(pages)) return false;
    m = SysMem{};
    m.size = uint64_t{pages} * kPage, m.gtt = space.alloc(m.size, kPage);
    if (m.gtt) m.cpu = d.sys.dma_alloc(pages, bus.data(), &m.handle);
    bool ok = m.cpu != nullptr;
    for (uint32_t i = 0; ok && i < pages; ++i)
        ok = !(bus[i] & ~kAddrMask) && set_pte(d, m.gtt + i * kPage, bus[i] | sys_pat(d) | kPteRw | kPteP, false);
    tlb_invalidate_all(d);
    if (!ok) sysmem_free(d, m, space);
    return ok;
}

// No engine uses it any more
void sysmem_free(Device& d, SysMem& m, gpu::RangeHeap& space) {
    for (uint64_t off = 0; m.cpu && off < m.size; off += kPage) (void)set_pte(d, m.gtt + off, 0, false);
    tlb_invalidate_all(d);
    if (m.cpu) d.sys.dma_free(m.handle);
    if (m.gtt) space.release(m.gtt, m.size);
    m = SysMem{};
}

namespace {

bool sys_take(FbDev* self, uint64_t bytes, uint64_t& off, uint8_t*& cpu) {
    Device& d = dev(self);
    SysMem m;
    if (!bytes || bytes >= 1ull << 32 || d.sys_bytes + bytes > self->sys_limit || !sysmem_alloc(d, m, bytes, d.sys_heap)) return false;
    if (!d.sys_maps.push(m)) return sysmem_free(d, m, d.sys_heap), false;
    d.sys_bytes += m.size;
    off = m.gtt - pool_gtt(d), cpu = m.cpu;
    return true;
}

void sys_give(FbDev* self, uint64_t off) {
    Device& d = dev(self);
    for (size_t i = 0; i < d.sys_maps.size(); ++i) {
        if (d.sys_maps[i].gtt != pool_gtt(d) + off) continue;
        d.sys_bytes -= d.sys_maps[i].size;
        sysmem_free(d, d.sys_maps[i], d.sys_heap);
        d.sys_maps[i] = d.sys_maps.back();
        d.sys_maps.pop();
        return;
    }
}

} // namespace

void sysmem_hook(Device& d) {
    if (!d.sys_heap.init(kSysVa, kSysVaBytes)) return;
    d.base.hw_sys_take = sys_take, d.base.hw_sys_give = sys_give;
}

Mem sys_alloc(Device& d, uint64_t bytes) {
    uint64_t off = 0;
    Mem m;
    if (d.base.hw_sys_take && sys_take(&d.base, bytes, off, m.sys)) m.gtt = pool_gtt(d) + off, m.size = (bytes + kPage - 1) & ~(kPage - 1);
    return m;
}

volatile uint8_t* pool_cpu(const Device& d, uint64_t off) {
    if (off < sys_pool(d)) return cpu_ptr(d, d.scanout.lmem + off);
    for (const SysMem& m : d.sys_maps)
        if (const uint64_t at = pool_gtt(d) + off - m.gtt; at < m.size) return m.cpu + at;
    return nullptr;
}

bool seqno_passed(Engine& e, uint32_t s) {
    if (e.d->vf) guc_poll(*e.d); // drain GuC G2H events while waiting for the request
    if (static_cast<int32_t>(e.done - s) >= 0) return true;
    e.done = ld(hws(e) + kHwsSeqno);
    return static_cast<int32_t>(e.done - s) >= 0;
}

uint32_t seqno_done(Engine& e) {
    if (e.done != e.seqno && !(e.seqno & 31)) e.done = ld(hws(e) + kHwsSeqno);
    return e.done;
}

void engine_dump(Engine& e) {
    Device& d = *e.d;
    if (d.vf) {
        d.log(e.name, ~0ull, e.guc_reset_seen ? ": VF reset_seen, guc_id " : ": VF guc_id ", e.guc_id);
        d.log(e.name, ~0ull, ": LRC head ", ld(lrc_regs(e) + kCtxRingHead + 1));
        d.log(e.name, ~0ull, ": LRC tail ", ld(lrc_regs(e) + kCtxRingTail + 1));
        d.log(e.name, ~0ull, ": seqno ", ld(hws(e) + kHwsSeqno));
        guc_dump(d, e.name);
        return;
    }
    if (d.bmg) {
        d.log(e.name, ~0ull, ": ELSP lo ", rd(e, kElsq));
        d.log(e.name, ~0ull, ": ELSP hi ", rd(e, kElsq + 4));
        d.log(e.name, ~0ull, ": CUR_LRCA ", rd(e, 0x240));
        d.log(e.name, ~0ull, ": HWS_PGA ", rd(e, kHwsPga));
        d.log(e.name, ~0ull, ": ring ctl ", rd(e, kRingCtl));
        d.log(e.name, ~0ull, ": ring tail ", rd(e, kRingTail));
        d.log(e.name, ~0ull, ": ring start ", rd(e, 0x38));
        d.log(e.name, ~0ull, ": hws10 ", (uint64_t{ld(hws(e) + kHwsCsb + 1)} << 32) | ld(hws(e) + kHwsCsb));
        d.log(e.name, ~0ull, ": hwsw ", ld(hws(e) + kHwsCsbWrite));
        d.log(e.name, ~0ull, ": fault ", d.rd(0xcec4));
        d.log(e.name, ~0ull, ": fault d0 ", d.rd(0xceb8));
        d.log(e.name, ~0ull, ": fault d1 ", d.rd(0xcebc));
        d.log(e.name, ~0ull, ": IPEHR ", rd(e, 0x68));
        d.log(e.name, ~0ull, ": DMA_FADD ", rd(e, 0x78));
        d.log(e.name, ~0ull, ": CSPTR ", rd(e, 0x3a0));
    }
    d.log(e.name, ~0ull, ": HEAD ", rd(e, kRingHead));
    d.log(e.name, ~0ull, ": ACTHD ", rd(e, kActhd));
    d.log(e.name, ~0ull, ": EIR ", rd(e, kEir));
    d.log(e.name, ~0ull, ": ESR ", rd(e, kEsr));
    d.log(e.name, ~0ull, ": EXECLIST_STATUS ", rd(e, kExeclistStatusLo));
    d.log(e.name, ~0ull, ": EXECLIST_STATUS_HI ", rd(e, kExeclistStatusLo + 4));
    d.log(e.name, ~0ull, ": seqno ", ld(hws(e) + kHwsSeqno));
}

namespace {
bool lost(Engine& e, uint32_t s) {
    e.d->log(e.name, ~0ull, e.watch.overtime() ? ": request takes too long, seqno " : ": timeout waiting for seqno ", s);
    engine_dump(e);
    return engine_reset(e);
}
} // namespace

bool engine_wait(Engine& e, uint32_t s) {
    if (static_cast<int32_t>(s - e.seqno) > 0 && !request_flush(e)) return false;
    while (!e.d->wait_for([&] { return seqno_passed(e, s) || e.d->sys.stopping(); }, kHangLookUs))
        if (hung(e, s)) return lost(e, s);
    return seqno_passed(e, s);
}

bool engine_poll(Engine& e, uint32_t s) {
    if (!e.ok || seqno_passed(e, s)) return true;
    if (static_cast<int32_t>(s - e.seqno) > 0 && !request_flush(e)) return true;
    bool stalled = false;
    if (e.d->vf) {
        stalled = e.guc_reset_seen;
        if (!stalled) {
            const VfWatchDev vd{*e.d, e, e.d->sys};
            stalled = e.watch.poll(vd, e.base, false, e.done, s);
        }
    } else {
        stalled = e.watch.poll(*e.d, e.base, e.kind == EngineKind::kRender, e.done, s);
    }
    if (!stalled) return false;
    (void)lost(e, s);
    return true;
}

bool engine_idle(Engine& e) { return request_flush(e) && (!e.seqno || engine_wait(e, e.seqno)); }

void ring_emit(Engine& e, uint32_t v) {
    *reinterpret_cast<volatile uint32_t*>(cpu_ptr(*e.d, e.ring.lmem + e.tail)) = abi::cpu_to_le32(v);
    e.tail = (e.tail + 4) % e.ring_bytes;
}

// Room for n dwords; at the ring end the rest is padded with NOOPs. A reset while waiting starts over.
bool ring_begin(Engine& e, uint32_t n) {
    const uint32_t resets = e.resets;
    const uint32_t half = e.ring_bytes / 2;
    const uint32_t bytes = n * 4 + 64;
    if (!e.ok || bytes > half) return false;
    e.touched = 0;
    ++e.work;
    if (!ring_enter(e, e.tail / half)) return false;
    if (e.resets != resets) return ring_begin(e, n);
    if (e.tail + bytes > e.ring_bytes) {
        while (e.tail) ring_emit(e, kMiNoop);
        if (!ring_enter(e, 0)) return false;
        if (e.resets != resets) return ring_begin(e, n);
    }
    if (!ring_enter(e, (e.tail + bytes - 1) / half)) return false;
    return e.resets == resets || ring_begin(e, n);
}

// RCS: gen12_emit_flush_rcs(EMIT_INVALIDATE) plus Wa_18022495364 (gen12_invalidate_state_cache);
// xCS: gen12_emit_flush_xcs(EMIT_INVALIDATE) without the AUX table invalidation (L/gt/gen8_engine_cs.c, intel_lrc.c).
void emit_request_start(Engine& e) {
    ring_emit(e, kMiArbCheck | 1u << 8 | 1); // pre-parser disable
    if (e.kind == EngineKind::kRender) {
        emit_pipe_control(e, 0,
                          T::PIPE_CONTROL_COMMAND_CACHE_INVALIDATE | T::PIPE_CONTROL_TLB_INVALIDATE |
                              T::PIPE_CONTROL_INSTRUCTION_CACHE_INVALIDATE | T::PIPE_CONTROL_TEXTURE_CACHE_INVALIDATE |
                              T::PIPE_CONTROL_VF_CACHE_INVALIDATE | T::PIPE_CONTROL_CONST_CACHE_INVALIDATE |
                              T::PIPE_CONTROL_STATE_CACHE_INVALIDATE | T::PIPE_CONTROL_STORE_DATA_INDEX |
                              T::PIPE_CONTROL_QW_WRITE | T::PIPE_CONTROL_CS_STALL,
                          kPphwspScratch);
    } else {
        emit_flush_dw(e, kFlushStoreIndex | kFlushOpStoreDw | kFlushInvalidateTlb, kPphwspScratch, 0);
    }
    ring_emit(e, kMiArbCheck | 1u << 8 | 0);
    if (e.kind == EngineKind::kRender) {
        ring_emit(e, kMiLri1);
        ring_emit(e, T::GEN12_CS_DEBUG_MODE2);
        ring_emit(e, reg::masked_en(T::INSTRUCTION_STATE_CACHE_INVALIDATE));
        ring_emit(e, kMiNoop);
    }
}

// Stalling flush, seqno store to the HWSP through the GGTT, user interrupt (gen12_emit_fini_breadcrumb_{rcs,xcs}).
bool request_end(Engine& e) {
    const uint32_t hwsp = static_cast<uint32_t>(e.hwsp.gtt) + kHwsSeqno * 4;
    ++e.seqno;
    if (e.kind == EngineKind::kRender) {
        // Wa_1409600907: depth stall on gen12 before 12.55; FLUSH_L3 before 12.70. 12.70: Wa_14016712196 dummy depth flush.
        const bool mtl = e.d->mtl;
        if (mtl) emit_pipe_control(e, 0, T::PIPE_CONTROL_DEPTH_CACHE_FLUSH, 0);
        emit_pipe_control(e, T::PIPE_CONTROL0_HDC_PIPELINE_FLUSH,
                          T::PIPE_CONTROL_CS_STALL | T::PIPE_CONTROL_TLB_INVALIDATE | T::PIPE_CONTROL_TILE_CACHE_FLUSH |
                              T::PIPE_CONTROL_RENDER_TARGET_CACHE_FLUSH | T::PIPE_CONTROL_DEPTH_CACHE_FLUSH |
                              T::PIPE_CONTROL_DC_FLUSH_ENABLE | T::PIPE_CONTROL_FLUSH_ENABLE |
                              (mtl ? 0 : T::PIPE_CONTROL_FLUSH_L3 | T::PIPE_CONTROL_DEPTH_STALL),
                          0);
        emit_pipe_control(e, 0,
                          T::PIPE_CONTROL_FLUSH_ENABLE | T::PIPE_CONTROL_CS_STALL | T::PIPE_CONTROL_GLOBAL_GTT_IVB |
                              T::PIPE_CONTROL_QW_WRITE,
                          hwsp, e.seqno);
    } else {
        emit_flush_dw(e, 0, 0, 0);
        emit_flush_dw(e, kFlushOpStoreDw, hwsp | kFlushUseGtt, e.seqno);
    }
    for (uint32_t h = 0; h < 2; ++h)
        if (e.touched & 1u << h) e.half_seqno[h] = e.seqno;
    ring_emit(e, kMiUserInterrupt);
    ring_emit(e, kMiArbOnOff | 1);
    ring_emit(e, kMiArbCheck);
    if (e.tail & 7) ring_emit(e, kMiNoop);
    return submit(e);
}

bool request_flush(Engine& e) {
    if (!e.open) return true;
    e.open = 0;
    return request_end(e);
}

// The first batch reserves ring space for a full request, so that later ones never wait for their own request.
bool request_batch(Engine& e, uint64_t va) {
    constexpr uint32_t kMaxBatches = 32, kDwords = 4;
    if (!e.open) {
        if (!ring_begin(e, kMaxBatches * kDwords + request_overhead(e))) return false;
        emit_request_start(e);
    }
    gx::MI_BATCH_BUFFER_START bbs;
    bbs.AddressSpaceIndicator = gx::MI_BATCH_BUFFER_START::ASI_PPGTT;
    bbs.BatchBufferStartAddress = va;
    uint32_t w[gx::MI_BATCH_BUFFER_START::kLength];
    static_assert(gx::MI_BATCH_BUFFER_START::kLength < kDwords);
    bbs.pack(w);
    for (uint32_t x : w) ring_emit(e, x);
    ring_emit(e, kMiNoop);
    ++e.work;
    return ++e.open < kMaxBatches || request_flush(e);
}

uint32_t request_overhead(const Engine& e) { return e.kind == EngineKind::kRender ? 6 + 6 + 4 + 18 + 4 : 6 + 4 + 8 + 4; }

// Current clock in MHz (GEN12_RPSTAT1) and what holds it below the request (GT0_PERF_LIMIT_REASONS: 0-1 thermal,
// 5 average thermal limit, 6-7 voltage regulator, 8, 10, 11 power limits).
void gt_status(FbDev* self, gpu::Vec<char>& out) {
    constexpr uint32_t kRpStat1 = 0x1381b4, kPerfLimitReasons = 0x1381a8, kReasonMask = 0xde3;
    Device& d = dev(self);
    char m[96];
    if (d.vf) {
        size_t n = usr::append_str(m, 0, " vf_guc=");
        n = usr::append_uint(m, n, d.guc_ready ? 1u : 0u);
        n = usr::append_str(m, n, " guc_errs=");
        n = usr::append_uint(m, n, d.guc_h2g_errors);
        n = usr::append_str(m, n, " g2h_st=");
        n = usr::append_uint(m, n, d.guc_g2h_status);
        (void)out.append(m, n);
        return;
    }
    size_t n = usr::append_str(m, 0, " gt_mhz=");
    n = usr::append_uint(m, n, (d.rd(kRpStat1) >> 11 & 0x1ff) * 50 / 3);
    n = usr::append_str(m, n, " gt_limits=");
    n = usr::append_uint(m, n, d.rd(kPerfLimitReasons) & kReasonMask);
    (void)out.append(m, n);
}

// Without a request the GT stays at the firmware's boot clock. The limits are in units of 50 MHz, requests and the
// current clock in thirds of it (__gen6_rps_get_freq_caps(), gen6_rps_set(), intel_rps_get_cagf()).
void gt_set_max_clock(Device& d) {
    constexpr uint32_t kRpnSwReq = 0xa008, kRpStat1 = 0x1381b4, kRpStateCap = 0x145998, kUnitsPerCap = 3;
    if (d.mtl) return d.log("gt: MTL clock control not implemented, firmware default"); // RP registers moved on 12.70
    const uint32_t cap = d.rd(kRpStateCap), max = cap & 0xff, min = cap >> 16 & 0xff;
    auto mhz = [](uint32_t units) { return units * 50 / kUnitsPerCap; };
    auto current = [&] { return d.rd(kRpStat1) >> 11 & 0x1ff; };
    const uint32_t before = current();
    if (!max) return d.log("gt: no clock limits reported, keeping MHz ", mhz(before));
    d.wr(kRpnSwReq, max * kUnitsPerCap << 23);
    (void)d.wait_for([&] { return current() >= max * kUnitsPerCap; }, 10000);
    d.log("gt: clock range MHz ", min * 50, " to ", max * 50);
    d.log("gt: clock MHz ", mhz(before), " raised to ", mhz(current()));
}

// An earlier instance of the driver may have left engines running on memory that others use next.
bool engines_stop(Device& d) {
    if (d.vf) return false; // GDRST resets the whole GT: the PF and every VF
    const FwGuard fw(d, kFwGt | kFwRender);
    if (!fw.ok()) return false;
    if (d.bmg) { // xe do_gt_reset(): GRDOM_FULL clears GuC/boot-firmware engine state too
        d.wr(kGdrst, 1);
        if (!d.wait(kGdrst, 1, 0, 5000)) {
            d.log("gt: full reset timeout, GDRST ", d.rd(kGdrst));
            return false;
        }
        return true;
    }
    const bool rcs = domain_reset(d, EngineKind::kRender, T::RENDER_RING_BASE, "rcs0");
    if (d.vcs && d.vcs->ok) (void)domain_reset(d, EngineKind::kVideo, d.vcs->base, "vcs0");
    return domain_reset(d, EngineKind::kCopy, kBcsBase, "bcs0") && rcs;
}

// GT parts every engine depends on: PAT (tgl_setup_private_ppat), LNCFCMOCS/GLOBAL_MOCS and the PPGTT.
bool gt_init(Device& d) {
    if (!fw_get(d, kFwGt | kFwRender)) return d.fail("gt: forcewake failed"); // held while the engines are in use
    bool pat_mocs_ok = true;
    if (d.vf) {
        pat_mocs_ok = false; // the PF's xe/GuC owns the shared PAT/MOCS tables, a VF must not write them
    } else if (d.bmg) {
        // Xe2 PAT entries 0..31 (xe_pat.c xe2_pat_table; MCR registers, entries 16..19 reserved).
        static constexpr uint32_t kPatXe2[] = {
            0x00C, 0x00E, 0x00F, 0x03C, 0x032, 0x03E, 0x41C, 0x033, 0x030, 0x20C, 0x230, 0x61C, 0x23C, 0x000, 0x200, 0x614,
            0x000, 0x000, 0x000, 0x000, 0x04C, 0x24C, 0x04E, 0x04F, 0x08C, 0x28C, 0x08E, 0x08F, 0x0CC, 0x2CC, 0x0CE, 0x0CF};
        uint32_t bad = ~0u, got = 0;
        for (uint32_t i = 0; i < 32; ++i) {
            const uint32_t addr = i < 8 ? 0x4800 + i * 4 : 0x4848 + (i - 8) * 4;
            mcr_multicast_write(d, addr, kPatXe2[i]);
            const uint32_t v = mcr_multicast_read(d, addr);
            if (v != kPatXe2[i] && bad == ~0u) bad = i, got = v;
        }
        // Page-table access and ATS PAT modes (xe_pat.c xe2_pat_pta / xe2_pat_ats)
        mcr_multicast_write(d, 0x4820, 0x00C);
        mcr_multicast_write(d, 0x47fc, 0x00F); // PAT_ATS reads back 0x3 on B70 even after writing 0 or 0xF
        const uint32_t pta = mcr_multicast_read(d, 0x4820);
        if (bad != ~0u) d.log("gt: PAT readback mismatch at ", bad, " read ", got);
        if (pta != 0x00C) d.log("gt: PAT_PTA readback mismatch read ", pta);
        pat_mocs_ok = bad == ~0u && pta == 0x00C;
    } else if (d.mtl) {
        pat_mocs_ok = mtl_pat(d);
    } else {
        static constexpr uint32_t kPat[] = {3, 1, 2, 0, 3, 3, 3, 3}; // WB, WC, WT, UC (L/gt/intel_gtt.c:540-551)
        for (uint32_t i = 0; i < 8; ++i) d.wr(kPatIndex + 4 * i, kPat[i]);
    }
    if (!d.vf && !l3_mocs(d)) pat_mocs_ok = false;
    if (d.gmd() && pat_mocs_ok) d.log("gt: PAT/MOCS readback ok");
    if (!(d.ppgtt = gpu::make<Ppgtt>()) || !(d.ppgtt->root = table_page(d))) return d.fail("gt: PPGTT allocation failed");
    for (const Mem& m : d.maps)
        if (!ppgtt_map(d, m)) return d.fail("gt: PPGTT mapping failed");
    if (!d.vf) gt_set_max_clock(d);
    d.base.hw_status = gt_status, d.base.hw_stop = stop_hook, d.base.hw_rest = rest_hook;
    d.on_map = on_map;
    d.on_unmap = on_unmap;
    return true;
}

bool engine_start(Device& d, Engine& e) {
    e.d = &d;
    e.hwsp = lmem_alloc(d, kPage, kPage, true);
    e.ring = lmem_alloc(d, e.ring_bytes, kPage, true);
    e.lrc = lmem_alloc(d, uint64_t{e.lrc_pages} * kPage, kPage, true);
    if (!e.hwsp || !e.ring || !e.lrc) return d.fail("engine: LMEM allocation failed");
    fill_page(d, e.hwsp, 0);
    if (!ggtt_map(d, e.hwsp) || !ggtt_map(d, e.ring) || !ggtt_map(d, e.lrc)) return d.fail("engine: GGTT mapping failed");
    lrc_init(e);
    if (d.vf) { // no engine MMIO: register the LRC context with the GuC instead (guc.cc)
        seed_ring(e);
        if (!guc_context_init(d, e)) return false;
    } else {
        engine_hw_init(e);
        seed_ring(e);
        engine_tlb_invalidate(e);
    }
    e.ok = true;
    return true;
}

} // namespace fb::xe
