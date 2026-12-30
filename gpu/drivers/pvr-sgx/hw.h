// PowerVR SGX535 / SGX540 hardware programming sequences
// Ported from sgx_init.h, sgx_kick.h, sgx_cookie.h, sgx_heap.h, sgx_scene.h,
// sgx_fire.h, and sgx_state.c of the open-source GMA500 / SGX driver.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "drivers/pvr-sgx/core.h"
#include "drivers/pvr-sgx/regs.h"
#include <stddef.h>
#include <stdint.h>

namespace pvr::sgx {

constexpr uint32_t kCookieDwords       = 16u;
constexpr uint32_t kKickTimeoutUs      = 100000u;
constexpr uint32_t kPollSpinMax        = 4096u;
constexpr uint32_t kEventSpinMax       = 64u;
constexpr uint32_t kBifDrainTries      = 1000u;

// --- Low-Level Register Access & Poll Environment ---
struct HwEnv {
    uintptr_t mmio = 0;
    void*     ctx = nullptr;
    uint64_t (*now_us)(void* ctx) = nullptr;
    void     (*delay_us)(void* ctx, uint32_t us) = nullptr;
    uint32_t  use_ctrl = 0xFFFFu;
    const CoreDesc* core = &kSgx535;
    uint32_t  errata = 0u;

    uint32_t rd(uint32_t off) const {
        return abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(mmio + off));
    }
    void wr(uint32_t off, uint32_t val) const {
        *reinterpret_cast<volatile uint32_t*>(mmio + off) = abi::cpu_to_le32(val);
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
    }
    void wrb(uint32_t off, uint32_t val) const {
        wr(off, val);
        (void)rd(off);
    }
    uint64_t time_us() const {
        return now_us ? now_us(ctx) : 0ULL;
    }
    void sleep_us(uint32_t us) const {
        if (delay_us) {
            delay_us(ctx, us);
        } else {
            for (uint32_t i = 0; i < us * 64u; ++i) asm volatile("" ::: "memory");
        }
    }
};

inline bool poll_reg(const HwEnv& e, uint32_t off, uint32_t mask, uint32_t val,
                     uint32_t timeout_us, uint32_t spin_max = kPollSpinMax) {
    const uint64_t start = e.time_us();
    uint32_t spins = 0u;
    for (;;) {
        if ((e.rd(off) & mask) == val) return true;
        if (e.now_us) {
            if ((spins >= spin_max || (spins & 0xFFu) == 0u) &&
                (e.time_us() - start) >= timeout_us) {
                return false;
            }
        } else if (spins >= timeout_us * 16u) {
            return false;
        }
        ++spins;
        if (spins >= spin_max) {
            // Escalate from short spin-poll to 1 ms kernel yield once wait exceeds 1 ms
            // so single-core CPUs don't starve client threads while waiting on long 3D passes.
            const uint32_t us = (e.now_us && (e.time_us() - start) >= 1000u) ? 1000u : 50u;
            e.sleep_us(us);
        }
    }
}

inline bool kick_wait_clear(const HwEnv& e, bool do_kick,
                            uint32_t kick_off, uint32_t kick_val,
                            uint32_t stat_off, uint32_t mask, uint32_t val,
                            uint32_t clear_off, uint32_t clear_val) {
    if (do_kick) e.wrb(kick_off, kick_val);
    const bool ok = poll_reg(e, stat_off, mask, val, kKickTimeoutUs);
    e.wrb(clear_off, clear_val);
    (void)poll_reg(e, stat_off, mask, 0u, kKickTimeoutUs);
    return ok;
}

// --- BIF Fault Clear, Drain, Invalidate & MMU Directory Arming ---
inline void bif_clear_fault(const HwEnv& e) {
    const uint32_t ctrl = e.rd(kRegBifCtrl);
    e.wr(kRegBifCtrl, ctrl | kBifCtrlClearFault);
    (void)e.rd(kRegBifCtrl);
    e.sleep_us(1000u);
    e.wr(kRegBifCtrl, ctrl & ~kBifCtrlClearFault);
    (void)e.rd(kRegBifCtrl);
}

inline bool bif_drain(const HwEnv& e) {
    for (uint32_t i = 0; i < kBifDrainTries; ++i) {
        if ((e.rd(kRegBifMemReqStat) & kBifMemReqReadsMask) == 0u) return true;
        e.sleep_us(1u);
    }
    return false;
}

inline void mmu_invalidate(const HwEnv& e) {
    const uint32_t ctrl = e.rd(kRegBifCtrl);
    const uint32_t paused = ctrl | kBifCtrlPause;
    e.wrb(kRegBifCtrl, paused);
    (void)bif_drain(e);

    if (e.core->split_bif_inv) {
        constexpr uint32_t kPulses[] = { kBifCtrlInvalDc, kBifCtrlFlush };
        for (const uint32_t bit : kPulses) {
            e.wrb(kRegBifCtrl, paused | bit);
            e.wrb(kRegBifCtrl, paused & ~bit);
        }
    } else {
        const uint32_t bits = kBifCtrlInvalDc | kBifCtrlFlush;
        e.wr(kRegBifCtrl, paused | bits);
        e.wrb(kRegBifCtrl, paused & ~bits);
    }

    e.wrb(kRegBifCtrl, ctrl & ~kBifCtrlPause);
}

inline void mmu_point(const HwEnv& e, uint32_t pd_phys) {
    e.wr(kRegBifDirListBase0, pd_phys);
    if (e.core->banks) e.wr(kRegBifDirListBase1 + 4u, pd_phys);
    (void)e.rd(kRegBifDirListBase0);
    if (e.core->banks) (void)e.rd(kRegBifDirListBase1 + 4u);
    mmu_invalidate(e);
}

inline void mmu_enable_requestors(const HwEnv& e) {
    const uint32_t ctrl = e.rd(kRegBifCtrl);
    e.wrb(kRegBifCtrl, ctrl & ~kBifMmuErMask);
}

// --- Cold Reset & Base Programming (psb_sgx_render.c::sgx_cold_init) ---
inline void cold_init(const HwEnv& e, uint32_t pd_phys) {
    const CoreDesc& c = *e.core;
    if (e.rd(kRegClkGateCtl) != c.clk_gate) e.wrb(kRegClkGateCtl, c.clk_gate);
    if (c.clk_gate2) e.wrb(kRegClkGateCtl2, c.clk_gate2);

    // Reset managed USE code base registers to DM_PIXEL, offset 0.
    for (uint32_t i = 0; i < kUseCodeBaseCount; ++i) {
        e.wr(kRegUseCodeBase0 + i * 4u, kUseDmPixel << c.use_dm_shift);
    }

    // Hold all blocks in soft reset, clear BIF banks & directory bases while BIF is held.
    e.wrb(kRegSoftReset, c.reset_all);
    e.sleep_us(1500u);

    if (c.banks) {
        e.wr(kRegBifBank0, 0u);
        e.wr(kRegBifBank1, 0u);
        e.wr(kRegBifDirListBase0, 0u);
        e.wr(kRegBifDirListBase1 + 4u, 0u);
        (void)e.rd(kRegBifBank1);
    } else {
        e.wrb(kRegBifDirListBase0, pd_phys); // physical 0 is RAM on SoCs
    }

    // Release BIF first so requestor bases latch cleanly.
    e.wrb(kRegSoftReset, c.reset_all & ~kResetBif);
    e.sleep_us(200u);

    if (c.twod) e.wr(kRegBifTwodReqBase, c.layout->twod);
    e.wr(kRegPdsExecBase, c.layout->pds_exec);
    e.wrb(kRegBif3dReqBase, c.layout->rastgeom);

    // Release remaining blocks and clear latched faults/events.
    e.wrb(kRegSoftReset, 0u);
    bif_clear_fault(e);

    e.wrb(kRegIspVistestCtrl, kIspVistestClearAll);
    if (c.slc) {
        e.wrb(kRegSlcCtrl, ((e.errata & kBrn26620) ? 0u : kSlcBypassCc) | ((e.errata & kBrn34028) ? kSlcBypassUsec : 0u));
    }
    e.wr(kRegEventHostEnable, 0u);
    e.wr(kRegEventHostEnable2, 0u);
    e.wr(kRegEventHostClear, e.rd(kRegEventStatus));
    e.wr(kRegEventHostClear2, e.rd(kRegEventStatus2));
    (void)e.rd(kRegEventStatus);
}

// --- Kick Preamble, TA Kick & Render Kick (sgx_kick.h) ---
inline void slc_invalidate(const HwEnv& e) {
    if (!e.core->slc) return;
    e.wrb(kRegSlcInval, 1u);
    (void)poll_reg(e, kRegSlcEventStatus, 1u, 1u, kKickTimeoutUs);
    e.wrb(kRegSlcEventClear, 1u);
}

inline void kick_preamble(const HwEnv& e) {
    const uint32_t inv1 = e.core->pds_inv1;
    (void)kick_wait_clear(e, true, kRegPdsInv1, 1u,
                          kRegEventStatus3, inv1, inv1,
                          kRegEventHostClear3, inv1);
    (void)kick_wait_clear(e, true, kRegPdsInvCsc, 1u,
                          kRegEventStatus3, 1u, 1u,
                          kRegEventHostClear3, 1u);
    (void)kick_wait_clear(e, true, kRegCacheCtrl, e.use_ctrl | 0x10000000u,
                          kRegEventStatus, kEvCacheInval, kEvCacheInval,
                          kRegEventHostClear, kEvCacheInval);
}

inline void kick_ta(const HwEnv& e) {
    e.wr(kRegBifTaReqBase, e.core->layout->rastgeom);
    if (const uint32_t inv0 = e.core->pds_inv0) {
        (void)kick_wait_clear(e, true, kRegPdsInv0, 1u,
                              kRegEventStatus3, inv0, inv0,
                              kRegEventHostClear3, inv0);
    }
    slc_invalidate(e);
    kick_preamble(e);
    e.wr(kRegPdsCtrl, 1u);
    e.wrb(kRegTaKick, 1u);
}

inline void kick_render(const HwEnv& e) {
    slc_invalidate(e);
    kick_preamble(e);
    e.wr(kReg3dCtrl, 1u);
    e.wr(kRegPdsCtrl, 1u);
    e.wrb(kReg3dKick, 1u);
}

// --- Scene Cookie & Parameter Heap Sizing (sgx_cookie.h / sgx_heap.h) ---
inline uint32_t roundup_pow2(uint32_t v) {
    if (!v) return 0u;
    const uint32_t m = v & 0x0FFFFFFFu;
    uint32_t p = 1u;
    while (m > p) p += p;
    return p;
}

inline bool scene_info_ms(uint32_t w, uint32_t h, uint32_t sx, uint32_t sy,
                          uint32_t cookie[kCookieDwords],
                          uint32_t& out_size, uint32_t& out_clear_start, uint32_t& out_clear_pages) {
    if (w == 0u || h == 0u || w > 2048u || h > 2048u) return false;
    if ((sx != 1u && sx != 2u) || (sy != 1u && sy != 2u)) return false;
    const uint32_t tx = (w + 15u) >> 4;
    const uint32_t ty = (h + 15u) >> 4;
    auto align_mt = [](uint32_t v, uint32_t s) { return (s == 1u) ? ((v + 3u) & ~3u) : ((v + 1u) & ~1u); };

    uint32_t mx = align_mt((tx + 1u) >> 1, sx);
    uint32_t my = align_mt((ty + 1u) >> 1, sy);
    uint32_t upt = 2u;

    if (w > 0x7FFu || h > 0x7FFu) {
        cookie[0] = 0x80000000u;
        upt = 4u;
        mx = align_mt((tx + 3u) >> 2, sx);
        my = align_mt((ty + 3u) >> 2, sy);
        cookie[2] = 0x80000000u | (mx << 22) | (mx << 13) | (mx * 3u);
        cookie[3] = (my << 22) | (my << 13) | (my * 3u);
    } else {
        cookie[0] = 0u;
        cookie[2] = (mx << 22) | (mx << 12) | mx;
        cookie[3] = (my << 22) | (my << 12) | my;
    }

    cookie[1] = mx * my;
    cookie[4] = mx * my;
    cookie[5] = ((ty - 1u) << 12) | (tx - 1u);
    cookie[6] = ((h - 1u) << 12) | (w - 1u);
    cookie[8] = 0u;

    // Tail-pointer and region-header arrays hold one entry per sample tile (sx * sy).
    const uint32_t px = upt * mx * sx;
    const uint32_t py = upt * my * sy;
    uint32_t p2 = roundup_pow2(px);
    const uint32_t p2y = roundup_pow2(py);
    if (p2y > p2) p2 = p2y;

    cookie[7]  = ((p2 * p2 * 4u) + 0xFFFu) & ~0xFFFu;
    const uint32_t base = cookie[7] + px * py * 12u;
    cookie[9]  = base;
    cookie[10] = base + 0x50u;
    cookie[11] = base + 0x50u + 0x90u;
    cookie[12] = 0u;
    cookie[13] = 0u;
    cookie[14] = 0u;
    cookie[15] = 0u;

    out_size        = base + 0x50u + 0x90u + 0x40u;
    out_clear_start = cookie[8] >> 12;
    out_clear_pages = ((cookie[7] + 0xFFFu) >> 12) - out_clear_start;
    return true;
}

inline bool scene_info(uint32_t w, uint32_t h, uint32_t cookie[kCookieDwords],
                       uint32_t& out_size, uint32_t& out_clear_start, uint32_t& out_clear_pages) {
    return scene_info_ms(w, h, 1u, 1u, cookie, out_size, out_clear_start, out_clear_pages);
}

inline uint32_t dpm_pt_bytes(const CoreDesc& c, uint32_t mapped_pages) {
    const uint32_t first = (c.layout->param & c.dpm_region_mask) >> 12;
    return (((first + mapped_pages) * c.dpm_pt_entry) + 0xFFFu) & ~0xFFFu;
}

// The free list of a core whose host builds it: each page names the one before and the one after it, the mask ends it
inline void dpm_pt_build(const CoreDesc& c, uint32_t* pt, uint32_t pages) {
    const uint32_t first = (c.layout->param & c.dpm_region_mask) >> 12, end = c.dpm_page_mask;
    for (uint32_t i = 0; i < pages; ++i) {
        pt[first + i] = abi::cpu_to_le32((i ? first + i - 1u : end) << 16 | (i + 1u < pages ? first + i + 1u : end));
    }
}

inline bool ta_mem_info(uint32_t pages, uint32_t cookie[16], uint32_t& out_size) {
    out_size = 0x620000u;
    if (pages <= 0x61Fu) return false;
    const uint32_t avail = pages - 0x600u;
    cookie[2] = pages;
    cookie[3] = avail;
    cookie[4] = avail;
    cookie[5] = avail;
    cookie[6] = (avail >= 0x41u) ? (pages - 0x640u) : 0u;
    for (uint32_t i = 7; i < 13u; ++i) cookie[i] = 0u;
    return true;
}

// --- DPM Parameter Heap Load (sgx_heap.h::sgx_ta_mem_load) ---
inline bool ta_mem_load(const HwEnv& e, uint32_t pt_offset, uint32_t param_offset,
                        uint32_t flags, uint32_t cookie[16]) {
    const CoreDesc& c = *e.core;
    const uint32_t mask = c.dpm_page_mask;
    uint32_t kick = 0u;
    if (c.host_dpm_pt) flags &= ~(kDpmMemFlagHosta | kDpmMemFlagHostd);
    if (flags & (kDpmMemFlagInit | kDpmMemFlagNewPtOffset)) {
        cookie[0] = pt_offset;
    }
    if (flags & kDpmMemFlagInit) {
        const uint32_t a = param_offset & c.dpm_region_mask;
        cookie[1]  = a;
        cookie[10] = a >> 12;
        cookie[11] = cookie[2] + (a >> 12) - 1u;
        cookie[12] = cookie[11] - 1u;
    }
    const uint32_t span = (cookie[11] << 16) | cookie[10];
    const uint32_t tail = cookie[12] << 16;

    if (flags & kDpmMemFlagTa) {
        kick |= 1u;
        e.wr(kRegDpmTaBase, cookie[0]);
        e.wr(kRegDpmTaBase + 4u, span);
        e.wr(kRegDpmTaTail2, tail);
        e.wr(kRegDpmTaGlobal, (cookie[8] | cookie[7]) & mask);
        e.wr(kRegDpmTaLocalA, cookie[4] & mask);
        e.wr(kRegDpmTaLocalB, cookie[5] & mask);
        e.wr(kRegDpmTaLocalC, cookie[3] & mask);
        e.wr(c.reg_dpm_pds_thresh, cookie[6] & mask);
        e.wr(kRegDpmLoadTa, 1u);
    }
    if (flags & kDpmMemFlagRaster) {
        kick |= 2u;
        e.wr(kRegDpmRasterBase, cookie[0]);
        e.wr(kRegDpmRasterBase + 4u, span);
        e.wr(kRegDpmRasterTail, tail);
        e.wr(kRegDpmRasterGlobal, (cookie[8] | cookie[7]) & mask);
        e.wr(kRegDpmLoadRaster, 1u);
    }
    if (flags & kDpmMemFlagHosta) {
        kick |= 4u;
        e.wr(kRegDpmHostaBase, cookie[0]);
        e.wr(kRegDpmHostaBase + 4u, span);
        e.wr(kRegDpmHostaTail, tail);
        e.wr(kRegDpmLoadHosta, 1u);
    }
    if (flags & kDpmMemFlagHostd) {
        kick |= 4u;
        e.wr(kRegDpmHostdBase, cookie[0]);
        e.wr(kRegDpmHostdBase + 4u, span);
        e.wr(kRegDpmHostdTail, tail);
        e.wr(kRegDpmLoadHostd, 1u);
    }

    if (!kick_wait_clear(e, false, 0u, 0u, kRegEventStatus2, kick, kick,
                         kRegEventHostClear2, kick)) {
        return false;
    }
    if (!(flags & kDpmMemFlagInit) || c.host_dpm_pt) return true;

    return kick_wait_clear(e, true, kRegDpmLoadKick, 1u,
                           kRegEventStatus, kEvTaLoad, kEvTaLoad,
                           kRegEventHostClear, kEvTaLoad);
}

// --- USE Code Base Register Allocator (sgx_use.h) ---
struct UseRegs {
    uint32_t base[kUseRegNum]{};
    uint8_t  dm[kUseRegNum]{};
    uint8_t  used[kUseRegNum]{};

    void reset() {
        for (uint32_t i = 0; i < kUseRegNum; ++i) {
            base[i] = 0u;
            dm[i]   = 0u;
            used[i] = 0u;
        }
    }

    bool grab(uint32_t addr, uint32_t size, uint32_t data_master,
              uint32_t& out_reg, uint32_t& out_offset) {
        int free_slot = -1;
        for (uint32_t i = 0; i < kUseRegNum; ++i) {
            if (!used[i]) {
                if (free_slot < 0) free_slot = static_cast<int>(i);
                continue;
            }
            if (dm[i] == data_master && base[i] <= addr &&
                addr - base[i] < kUseOffsetSize &&
                size < kUseOffsetSize - (addr - base[i])) {
                out_reg    = kUseRegFirst + i;
                out_offset = addr - base[i];
                return true;
            }
        }
        if (free_slot < 0) return false;
        const uint32_t idx = static_cast<uint32_t>(free_slot);
        base[idx] = addr & ~kUseOffsetMask;
        if (!(base[idx] <= addr && addr - base[idx] < kUseOffsetSize &&
              size < kUseOffsetSize - (addr - base[idx]))) {
            return false;
        }
        used[idx]  = 1u;
        dm[idx]    = static_cast<uint8_t>(data_master);
        out_reg    = kUseRegFirst + idx;
        out_offset = addr - base[idx];
        return true;
    }

    void arm(const HwEnv& e) const {
        for (uint32_t i = 0; i < kUseRegNum; ++i) {
            if (!used[i]) continue;
            e.wr(kRegUseCodeBase0 + (kUseRegFirst + i) * 4u,
                 (base[i] >> e.core->use_addr_shift) |
                 (static_cast<uint32_t>(dm[i]) << e.core->use_dm_shift));
        }
    }
};

// --- Scene Binding, DPM Phases, OOM Recovery & Fire (sgx_scene.h / sgx_fire.h) ---
struct SceneEnv {
    HwEnv    k{};
    uint32_t alloc_mode = 0u;
    bool     isp_reset = true;
    bool     zls = false;
    uint32_t dms_pix = 0u; // DMS_CTRL pixel partitions of this render, 0: as they are
    uint32_t oom_page_table = 0u;
    volatile uint32_t (*regions)[2] = nullptr;
    // Cache maintenance of `regions`, which the DPM and the CPU both write, where the CPU's view needs it
    void (*sync)(void* ctx, const void* addr, size_t bytes) = nullptr;
    void sync_regions() const { if (sync && regions) sync(k.ctx, const_cast<const uint32_t (*)[2]>(regions), 16u * 8u); }
};

inline void set_alloc_mode(SceneEnv& s, uint32_t v) {
    if (v == s.alloc_mode) return;
    s.alloc_mode = v;
    s.k.wr(kRegDpmAllocMode, v);
}

inline void zls_arm(const SceneEnv& s, const uint32_t* cookie, uint32_t offset) {
    if (!s.zls) return;
    s.k.wr(kRegTaZlsBase, offset + cookie[9]);
    s.k.wr(kRegDpmZlsEnable, 1u);
}

inline uint32_t emit_scene_setup(const HwEnv& e, const uint32_t* cookie, uint32_t offset) {
    e.wr(kRegTaMtileX, cookie[2]);
    e.wr(kRegTaMtileY, cookie[3]);
    e.wr(kRegTaMtileStride, cookie[4]);
    e.wr(kRegTaMtileSize, cookie[5]);
    e.wr(kRegTaPixelExtent, cookie[6]);
    offset += cookie[7];
    e.wr(kRegTaRegionBase, offset);
    return offset;
}

inline bool scene_fire_common(SceneEnv& s, uint32_t* cookie, int is_raster,
                              uint32_t offset, uint32_t flags,
                              const uint32_t* oom_cmds, uint32_t num_oom_cmds,
                              uint32_t& rca) {
    const HwEnv& e = s.k;
    uint32_t wait_ev = 0u;
    uint32_t dpm_state = 0u;
    uint32_t extra = 0u;

    e.wr(kRegDpmZlsEnable, 0u);

    if ((flags & (kSceneFlagDirty | kSceneFlagSetupOnly)) == kSceneFlagDirty) {
        e.wr(kRegDpmPageTable, offset + cookie[10]);
        e.wr(kRegDpmStateTable, offset + cookie[11]);
        e.wr(kRegDpmRequest, 4u);
        e.wr(kRegDpmRequest2, 4u);
        wait_ev = 0x120u;
        if (!(flags & kSceneFlagComplete)) {
            e.wr(kRegTaParamBase, offset + cookie[8]);
            e.wr(kRegTaZlsBase, offset + cookie[9]);
            e.wr(kRegTaCtrl2, 2u);
            e.wrb(kRegTaStart, 0x80000000u);
            wait_ev = 0x200920u;
        }
    }

    if (!(flags & kSceneFlagSetup)) {
        if (!wait_ev) return true;
        return kick_wait_clear(e, false, 0u, 0u, kRegEventStatus, wait_ev, wait_ev,
                               kRegEventHostClear, wait_ev);
    }

    if (is_raster == 0) {
        (void)emit_scene_setup(e, cookie, offset);
        if (!wait_ev) return true;
        return kick_wait_clear(e, false, 0u, 0u, kRegEventStatus, wait_ev, wait_ev,
                               kRegEventHostClear, wait_ev);
    }
    if (is_raster != 1) {
        if (!wait_ev) return true;
        return kick_wait_clear(e, false, 0u, 0u, kRegEventStatus, wait_ev, wait_ev,
                               kRegEventHostClear, wait_ev);
    }

    rca = kActionReturn;
    if (cookie[14] == 0u) {
        e.wr(kRegDpmContext, 3u);
        e.wr(kRegDpmPartial, 0u);
        e.wr(kReg3dParamBase, offset + cookie[7]);
        if (!wait_ev) return true;
        return kick_wait_clear(e, false, 0u, 0u, kRegEventStatus, wait_ev, wait_ev,
                               kRegEventHostClear, wait_ev);
    }

    if (!(cookie[13] & 0x80000000u) && num_oom_cmds != 0u) {
        cookie[13] |= 0x80000000u;
        e.wr(kRegDpmPartial, 0u);
        e.wr(kRegDpmContext, 0u);
        rca = kActionRaster;
        e.wr(kReg3dStatus, 3u);
        e.wr(kReg3dParamBase, offset + cookie[7]);
        if (!wait_ev) return true;
        return kick_wait_clear(e, false, 0u, 0u, kRegEventStatus, wait_ev, wait_ev,
                               kRegEventHostClear, wait_ev);
    }

    cookie[13] |= 0x80000000u;
    dpm_state = e.rd(kRegIspZlsCtl);
    if ((dpm_state & 0x30000u) == 0x30000u) {
        e.wr(kRegBifZlsReqBase, e.core->layout->rastgeom);
    }
    e.wr(kRegIspCtrl, e.rd(kRegIspCtrl) & ~0x100u);

    if (cookie[14] == 2u) {
        if ((cookie[13] & 0xFFFFu) != 0u) {
            dpm_state |= 6u;
            e.wr(kRegIspZlsCtl, dpm_state);
            const uint32_t n = num_oom_cmds >> 1;
            for (uint32_t i = 0; i < n; ++i) {
                e.wr(oom_cmds[2u * i], oom_cmds[2u * i + 1u]);
            }
        }
        cookie[14] = 0u;
        cookie[13] = 0u;
        rca = kActionReturn;
        e.wr(kRegDpmContext, 3u);
        e.wr(kRegDpmPartial, 0u);
        e.wr(kReg3dParamBase, offset + cookie[7]);
        if (!wait_ev) return true;
        return kick_wait_clear(e, false, 0u, 0u, kRegEventStatus, wait_ev, wait_ev,
                               kRegEventHostClear, wait_ev);
    }

    uint32_t ctx_val = (s.alloc_mode & ~3u) | ((s.alloc_mode & 4u) ? 1u : 2u);
    set_alloc_mode(s, ctx_val);
    e.wr(kRegDpmZlsEnable, ((cookie[15] >> 4) ^ 1u) & 1u);
    e.wr(kRegDpmPageTable, offset + cookie[10]);

    e.wr(kRegDpmRequest, 1u);
    if (!kick_wait_clear(e, false, 0u, 0u, kRegEventStatus, kEvDpmA, kEvDpmA,
                         kRegEventHostClear, kEvDpmA)) {
        e.wr(kRegDpmZlsEnable, 0u);
        return false;
    }
    e.wr(kRegDpmRequest, 2u);
    if (!kick_wait_clear(e, false, 0u, 0u, kRegEventStatus, kEvDpmC, kEvDpmC,
                         kRegEventHostClear, kEvDpmC)) {
        e.wr(kRegDpmZlsEnable, 0u);
        return false;
    }

    set_alloc_mode(s, ctx_val ^ 1u);
    e.wr(kRegDpmRequest, 4u);
    if (!kick_wait_clear(e, false, 0u, 0u, kRegEventStatus, kEvDpmB, kEvDpmB,
                         kRegEventHostClear, kEvDpmB)) {
        e.wr(kRegDpmZlsEnable, 0u);
        return false;
    }
    e.wr(kRegDpmZlsEnable, 0u);

    rca = kActionTa;
    cookie[14] = 2u;
    uint32_t mask = 0u;
    if (cookie[15] & 0x10u) {
        dpm_state |= 6u;
        mask = 0xFFFFu;
        extra = 0u;
        ctx_val = 3u;
    } else {
        const uint32_t slot = cookie[15] & 0xFu;
        mask = 1u << slot;
        extra = slot * cookie[1] * 12u;
        ctx_val = 2u;
    }
    if (cookie[13] & mask) {
        const uint32_t n = num_oom_cmds >> 1;
        for (uint32_t i = 0; i < n; ++i) {
            e.wr(oom_cmds[2u * i], oom_cmds[2u * i + 1u]);
        }
        dpm_state |= 6u;
    } else {
        cookie[13] |= mask;
    }
    dpm_state |= 0x90u;
    e.wr(kRegIspZlsCtl, dpm_state);
    e.wr(kRegDpmContext, ctx_val);
    e.wr(kRegDpmPartial, 1u);
    e.wr(kReg3dParamBase, offset + cookie[7] + extra);
    if (!wait_ev) return true;
    return kick_wait_clear(e, false, 0u, 0u, kRegEventStatus, wait_ev, wait_ev,
                           kRegEventHostClear, wait_ev);
}

inline void oom_abort(SceneEnv& s, uint32_t* cookie, uint32_t& bca, uint32_t& rca, uint32_t& oflags) {
    const HwEnv& e = s.k;
    const uint32_t status = e.rd(kRegDpmStatus);
    cookie[15] = status;
    if (cookie[13] & 0x40000000u) {
        if (!(status & 0x10u)) cookie[15] = 0x10u;
        e.wrb(kRegDpmMode, 4u);
    } else {
        e.wrb(kRegDpmMode, (status & 0x10u) ? 4u : 2u);
    }
    bca = kActionRasterBlock;
    rca = kActionTa;
    oflags = kFireFlagXhwOom;
    cookie[14] = 1u;
}

inline void oom_partial(SceneEnv& s, uint32_t* cookie) {
    const HwEnv& e = s.k;
    uint32_t save[16]{};
    const bool save_all = (cookie[15] & 0x10u) != 0u;

    e.wr(kRegDpmZlsEnable, ((cookie[15] >> 4) ^ 1u) & 1u);
    set_alloc_mode(s, (s.alloc_mode & ~1u) | ((s.alloc_mode >> 1) & 1u));
    e.wr(kRegDpmPageTable, s.oom_page_table);
    e.wr(kRegDpmRequest, 1u);
    if (!kick_wait_clear(e, false, 0u, 0u, kRegEventStatus, kEvDpmA, kEvDpmA,
                         kRegEventHostClear, kEvDpmA)) {
        e.wr(kRegDpmZlsEnable, 0u);
        return;
    }

    const uint32_t slot = cookie[15] & 0xFu;
    const uint32_t n = save_all ? ((cookie[0] == 0u) ? 4u : 16u) : 0u;
    s.sync_regions();
    if (s.regions) {
        if (save_all) {
            for (uint32_t i = 0; i < n; ++i) save[i] = abi::le32_to_cpu(s.regions[i][1]) & 0xFFFF0000u;
        } else {
            save[slot] = abi::le32_to_cpu(s.regions[slot][1]) & 0xFFFF0000u;
        }
    }

    set_alloc_mode(s, (s.alloc_mode & ~1u) | ((s.alloc_mode >> 2) & 1u));
    e.wr(kRegDpmRequest, 1u);
    if (!kick_wait_clear(e, false, 0u, 0u, kRegEventStatus, kEvDpmA, kEvDpmA,
                         kRegEventHostClear, kEvDpmA)) {
        e.wr(kRegDpmZlsEnable, 0u);
        return;
    }

    s.sync_regions();
    if (s.regions) {
        if (save_all) {
            for (uint32_t i = 0; i < n; ++i) {
                const uint32_t cur = abi::le32_to_cpu(s.regions[i][1]);
                s.regions[i][1] = abi::cpu_to_le32((cur & 0xFFFFu) | save[i]);
            }
        } else {
            const uint32_t cur = abi::le32_to_cpu(s.regions[slot][1]);
            s.regions[slot][1] = abi::cpu_to_le32((cur & 0xFFFFu) | save[slot]);
        }
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        s.sync_regions();
    }

    e.wr(kRegDpmRequest, 4u);
    if (!kick_wait_clear(e, false, 0u, 0u, kRegEventStatus, kEvDpmB, kEvDpmB,
                         kRegEventHostClear, kEvDpmB)) {
        e.wr(kRegDpmZlsEnable, 0u);
        return;
    }
    e.wr(kRegDpmRequest2, 2u);
    if (!kick_wait_clear(e, false, 0u, 0u, kRegEventStatus, kEvDpmD, kEvDpmD,
                         kRegEventHostClear, kEvDpmD)) {
        e.wr(kRegDpmZlsEnable, 0u);
        return;
    }

    e.wr(kRegDpmZlsEnable, 0u);
    if (((e.rd(kRegDpmTaLocalB) & e.core->dpm_page_mask) - (e.rd(kRegDpmFree) >> 16)) <= 0x1Fu) {
        cookie[13] |= 0x40000000u;
    } else {
        cookie[13] &= ~0x40000000u;
    }
    e.wrb(kRegDpmMode, 1u);
}

inline void scene_switch_fire(SceneEnv& s, uint32_t fire_flags, uint32_t hw_context,
                              uint32_t* cookie, uint32_t offset, uint32_t engine,
                              uint32_t flags, const uint32_t* oom_cmds,
                              uint32_t num_oom_cmds, uint32_t& rca) {
    const HwEnv& e = s.k;
    const uint32_t ctx_bit = (hw_context == 1u) ? 1u : 0u;
    const uint32_t base = (s.alloc_mode & ~1u) | ctx_bit;

    if (engine == kSceneEngineRaster) {
        set_alloc_mode(s, (base & ~2u) | (ctx_bit << 1));
        if ((flags & (kSceneFlagDirty | kSceneFlagComplete)) !=
            (kSceneFlagDirty | kSceneFlagComplete)) {
            return;
        }
        if (!scene_fire_common(s, cookie, 1, offset, flags, oom_cmds, num_oom_cmds, rca)) {
            return;
        }
        zls_arm(s, cookie, offset);
        kick_render(e);
        return;
    }
    if (engine != kSceneEngineTa) return;

    set_alloc_mode(s, (base & ~4u) | (ctx_bit << 2));

    if (fire_flags & kFireFlagXhwOom) {
        oom_partial(s, cookie);
        return;
    }

    if (flags & kSceneFlagDirty) {
        (void)scene_fire_common(s, cookie, 0, offset, flags, nullptr, 0u, rca);
        zls_arm(s, cookie, offset);
        kick_ta(e);
        return;
    }

    e.wr(kRegTaParamBase, offset + cookie[8]);
    e.wr(kRegDpmZlsEnable, 0u);
    zls_arm(s, cookie, offset);
    e.wr(kRegDpmRequest, 2u);
    e.wr(kRegDpmRequest2, 2u);
    e.wr(kRegTaCtrl2, 1u);
    e.wrb(kRegTaStart, 0x80000000u);
    if (flags & kSceneFlagSetup) {
        (void)emit_scene_setup(e, cookie, offset);
        e.wr(kRegTaState, 0u);
    }
    (void)kick_wait_clear(e, false, 0u, 0u, kRegEventStatus, kEvTaSetup, kEvTaSetup,
                          kRegEventHostClear, kEvTaSetup);
    kick_ta(e);
}

inline void apply_stream(const HwEnv& e, const uint32_t* s, uint32_t dwords) {
    for (uint32_t i = 0; i + 1u < dwords; i += 2u) {
        e.wr(s[i], s[i + 1u]);
    }
}

inline void fire_ta(SceneEnv& sc, uint32_t hw_context,
                    const uint32_t* ta, uint32_t ta_dwords,
                    uint32_t* cookie, uint32_t offset,
                    const uint32_t* oom, uint32_t oom_dwords,
                    uint32_t fire_flags, uint32_t& rca) {
    apply_stream(sc.k, ta, ta_dwords);
    scene_switch_fire(sc, fire_flags, hw_context, cookie, offset,
                      kSceneEngineTa, kSceneFlagSetup, oom, oom_dwords, rca);
}

inline void fire_raster(SceneEnv& sc, uint32_t hw_context,
                        const uint32_t* ras, uint32_t ras_dwords,
                        uint32_t* cookie, uint32_t offset,
                        const uint32_t* oom, uint32_t oom_dwords,
                        uint32_t fire_flags, uint32_t& rca) {
    if (sc.isp_reset) {
        sc.k.wr(kRegSoftReset, kResetIsp);
        sc.k.wr(kRegSoftReset, 0u);
    }
    apply_stream(sc.k, ras, ras_dwords);
    if (sc.dms_pix) {
        sc.k.wr(kRegDmsCtrl, (sc.k.rd(kRegDmsCtrl) & ~kDmsPixMask) | (sc.dms_pix << kDmsPixShift));
    }
    rca = kActionReturn;
    scene_switch_fire(sc, fire_flags, hw_context, cookie, offset,
                      kSceneEngineRaster,
                      kSceneFlagSetup | kSceneFlagSetupOnly | kSceneFlagDirty | kSceneFlagComplete,
                      oom, oom_dwords, rca);
}

// Returns: 0 = event arrived, 1 = hard DPM OOM, -1 = timeout.
inline int wait_event_oom(const HwEnv& e, uint32_t ev, uint32_t timeout_us) {
    const uint64_t start = e.time_us();
    uint32_t spins = 0u;
    for (;;) {
        const uint32_t st = e.rd(kRegEventStatus);
        if ((st & ev) == ev) {
            e.wr(kRegEventHostClear, ev | (st & kEvOomMask));
            return 0;
        }
        if (st & kEvOomHard) {
            e.wr(kRegEventHostClear, st & kEvOomMask);
            return 1;
        }
        if (st & kEvDpmMemThresh) {
            e.wr(kRegEventHostClear, kEvDpmMemThresh);
        }
        if (e.now_us) {
            if ((spins >= kEventSpinMax || (spins & 0xFFu) == 0u) &&
                (e.time_us() - start) >= timeout_us) {
                return -1;
            }
        } else if (spins >= timeout_us * 16u) {
            return -1;
        }
        ++spins;
        if (spins >= kEventSpinMax) {
            const uint32_t us = (e.now_us && (e.time_us() - start) >= 1000u) ? 1000u : 50u;
            e.sleep_us(us);
        }
    }
}

inline bool wait_event_no_oom(const HwEnv& e, uint32_t ev, uint32_t timeout_us) {
    for (uint32_t tries = 0; tries < 16u; ++tries) {
        const int r = wait_event_oom(e, ev, timeout_us);
        if (r == 0) return true;
        if (r < 0) return false;
    }
    return false;
}

inline bool wait_event(const HwEnv& e, uint32_t ev, uint32_t timeout_us) {
    if (!poll_reg(e, kRegEventStatus, ev, ev, timeout_us, kEventSpinMax)) return false;
    const uint32_t st = e.rd(kRegEventStatus);
    e.wr(kRegEventHostClear, ev | (st & kEvOomMask));
    return true;
}

inline void isp_reset_after(const HwEnv& e) {
    if (!(e.errata & kBrn31938)) return;
    e.wr(kRegSoftReset, kResetIsp);
    e.wr(kRegSoftReset, 0u);
}

// After END_RENDER and the 3D side's free of a whole scene. A partial render has the ISP reset only: its pages are free
// already and a forced free would not answer. False if the forced free did not arrive.
inline bool render_done(const HwEnv& e) {
    bool ok = true;
    if ((e.errata & kBrn31076) && e.rd(kRegDpmContext) != 0u) {
        e.wr(kRegDpm3dTimeout, 1u);
        ok = wait_event(e, kEvDpm3dMemFree, kKickTimeoutUs);
    }
    isp_reset_after(e);
    return ok;
}

// --- 2D Blitter Helpers (sgx_twod.h) ---
inline uint32_t twod_format_for_bpp(uint32_t bpp_bytes) {
    switch (bpp_bytes) {
        case 1u: return k2dFmt332Rgb;
        case 2u: return k2dFmt565Rgb;
        case 4u: return k2dFmt8888Argb;
        default: return 0u;
    }
}

inline void twod_build_trailer(uint32_t out[8], uint32_t fence_page_off, uint32_t seq) {
    out[0] = twod_surf_word(k2dDstSurfBh, k2dFmt8888Argb, 4u);
    out[1] = fence_page_off & k2dAddrMask;
    out[2] = k2dBlitBh | k2dRotNone | k2dCopyOrderTl2Br | k2dUseFill | twod_rop3(k2dRopPatCopy);
    out[3] = seq;
    out[4] = twod_xy(0u, 0u);
    out[5] = twod_xy(1u, 1u);
    out[6] = k2dFenceBh;
    out[7] = k2dFlushBh;
}

// --- ISP & Rasterizer State Word Encoding (sgx_state.c) ---
inline uint32_t isp_depth_word(bool depth_enabled, uint32_t depth_func, bool depth_write) {
    uint32_t w = (depth_enabled ? (depth_func & 7u) : 7u) << 22;
    if (!depth_write || !depth_enabled) w |= 1u << 20;
    return w;
}

inline uint32_t raster_word(uint32_t cull_face, bool front_ccw, bool y_flipped, bool flatshade) {
    uint32_t w = 0u;
    if (cull_face != 0u) {
        const uint32_t back = (cull_face == 2u) ? 1u : 0u;
        const uint32_t v = 1u + (((front_ccw ? 1u : 0u) ^ back ^ (y_flipped ? 1u : 0u)) & 1u);
        w |= v & 3u;
    }
    if (flatshade) w |= 3u << 17;
    return w;
}

} // namespace pvr::sgx
