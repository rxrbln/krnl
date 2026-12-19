// matrox-mga: probe and core glue
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "mga_internal.h"

namespace fb::mga {

uintptr_t mga_dma_va_base() {
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
    return driver_fixed_va(0x00000010001C0000ULL);
#elif defined(__i386__)
    return driver_fixed_va(0x20000000U);
#else
    return driver_fixed_va(0x101C0000U);
#endif
}

MgaDev g_mga{};

void mga_invalidate_cache(MgaDev* m) {
    m->last_tdual0      = 0xFFFFFFFFu;
    m->last_tdual1      = 0xFFFFFFFFu;
    for (uint32_t& b : m->last_bump_mat) b = 0xFFFFFFFFu;
    m->last_bump_scale  = 0xFFFFFFFFu;
    m->last_bump_offset = 0xFFFFFFFFu;
    m->last_fogcol      = 0xFFFFFFFFu;
    m->last_stencil     = 0xFFFFFFFFu;
    m->last_stencilctl  = 0xFFFFFFFFu;
    m->tex_stages       = 0u;
    m->warp_active_pipe = 0xFFu;
    m->tex_valid_mask = 0u;
    m->tex_trans_set = false;
    m->vtx_open = false;
    m->vtx_open_bytes = 0u;
    m->last_maccess     = 0xFFFFFFFFu;
    m->last_pitch       = 0xFFFFFFFFu;
    m->last_dst_off     = 0xFFFFFFFFu;
    m->last_src_off     = 0xFFFFFFFFu;
    m->last_z_off       = 0xFFFFFFFFu;
    m->last_fcol        = 0xFFFFFFFFu;
    m->last_alpha_start = 0xFFFFFFFFu;
    m->last_alphactrl   = 0xFFFFFFFFu;
    m->last_dwgctl      = 0xFFFFFFFFu;
    m->last_cxbndry     = 0xFFFFFFFFu;
    m->last_ytop        = 0xFFFFFFFFu;
    m->last_ybot        = 0xFFFFFFFFu;
    m->alpha_inc_zeroed = false;
}

bool mga_dma_at_end(MgaDev* m) {
    const uint32_t st = r32(m->mmio, kMgaStatus);
    return (st & (kMgaStatusEndPrDma | kMgaStatusDwgBusy)) == kMgaStatusEndPrDma && (r32(m->mmio, kMgaPrimAddress) & ~3u) == m->dma_end_pa;
}

// Looks which submissions completed; true if all did
bool mga_dma_poll(MgaDev* m) {
    if (m->done == m->seq) return true;
    if (m->sync_reg) {
        // The number passes with the DMA while the last list may still draw
        uint64_t behind = (static_cast<uint32_t>(m->seq) - (r32(m->mmio, kMgaDwgSync) >> 2)) & kMgaSyncMask;
        if (!behind && !mga_dma_at_end(m)) behind = 1u;
        if (behind < m->seq - m->done) m->done = m->seq - behind;
    } else if (mga_dma_at_end(m)) {
        m->done = m->seq;
    }
    if (m->done == m->seq) {
        m->busy_prim_lo = m->busy_prim_hi = 0u;
        m->busy_vtx_lo = m->busy_vtx_hi = 0u;
        return true;
    }
    return false;
}

void mga_dma_rewind(MgaDev* m) {
    m->prim_start = m->prim_tail = 0u;
    m->vtx_start = m->vtx_tail = 0u;
    m->busy_prim_lo = m->busy_prim_hi = 0u;
    m->busy_vtx_lo = m->busy_vtx_hi = 0u;
}

bool mga_vram_answers(MgaDev* m) {
    volatile uint32_t* p = m->base.pixels + m->base.vram_bytes / 4u - 2u;
    const uint32_t a = p[0], b = p[1];
    p[0] = 0xA55A5678u;
    p[1] = 0x55AA1234u;
    mga_mb();
    const bool ok = p[0] == 0xA55A5678u && p[1] == 0x55AA1234u;
    p[0] = a;
    p[1] = b;
    return ok;
}

// The card stopped. Its memory may not survive a reset in the middle of an access: then it is given up.
void mga_engine_reset(MgaDev* m) {
    const uintptr_t mmio = m->mmio;
    if (m->ring) {
        usr::KlogLine(*m->ring).s("[mga] stopped: primary ").x(r32(mmio, kMgaPrimAddress)).s(" of ").x(m->dma_end_pa).s(", secondary ")
            .x(r32(mmio, kMgaSecAddress)).s(" of ").x(r32(mmio, kMgaSecEnd)).s(", sync ").x(r32(mmio, kMgaDwgSync)).s(" of ")
            .x(static_cast<uint32_t>(m->seq) << 2).s(", status ").x(r32(mmio, kMgaStatus)).s(", fifo ").x(r32(mmio, kMgaFifoStatus));
    }
    const uint32_t hung = static_cast<uint32_t>(m->done) + 1u;
    w32(mmio, kMgaIEn, 0u);
    w32(mmio, kMgaRst, kMgaSoftReset);
    for (uint32_t i = 0; i < 200u; ++i) (void)r32(mmio, kMgaStatus);
    w32(mmio, kMgaRst, 0u);
    for (uint32_t i = 0; i < 200u; ++i) (void)r32(mmio, kMgaStatus);
    w32(mmio, kMgaIClear, 0xFFFFFFFFu);
    m->pend_cnt = 0u;
    m->done = m->seq;
    mga_dma_rewind(m);
    if (m->irq_claimed) w32(mmio, kMgaIEn, kMgaSoftTrapBit);
    mga_init_2d(m);
    bool ok = mga_vram_answers(m) && (!m->warp_enabled || mga_warp_hw_init(m));
    if (ok) {
        mga_emit(m, kMgaDmaPad, 0u);
        mga_dma_kick(m);
        for (uint32_t i = 0; i < 100000u && !mga_dma_poll(m); ++i) {}
        ok = m->done == m->seq;
    }
    if (m->ring) usr::KlogLine(*m->ring).s(ok ? "[mga] reset, it works again" : "[mga] the reset did not help, no more GPU work");
    if (m->base.gpu_reset) m->base.gpu_reset(&m->base, {ok, true, 0u, hung, static_cast<uint32_t>(m->seq)});
    if (ok) return;
    m->done = m->seq;
    m->base.hw_lost = true;
    m->dma_enabled = m->warp_enabled = false;
}

// Returns once submission `seq` completed; false: the card was reset
bool mga_dma_wait_seq(MgaDev* m, uint64_t seq) {
    for (uint32_t spin = 0; spin < 32u; ++spin) {
        if (mga_dma_poll(m) || m->done >= seq) return true;
    }
    if (!m->ring) {
        for (uint32_t i = 0; i < kMgaBlindPolls; ++i) {
            if (mga_dma_poll(m) || m->done >= seq) return true;
        }
        return mga_engine_reset(m), false;
    }
    if (m->irq_claimed && (r32(m->mmio, kMgaStatus) & (kMgaStatusEndPrDma | kMgaSoftTrapBit)) == 0u) {
        (void)usr::ring_call(*m->ring, usr::make_sqe(abi::OpCode::kIrqWait, m->irq, 0, 0, 50u, 134));
        w32(m->mmio, kMgaIClear, kMgaSoftTrapBit);
        if (mga_dma_poll(m) || m->done >= seq) return true;
    }
    for (uint32_t spin = 0; spin < 256u; ++spin) {
        if (mga_dma_poll(m) || m->done >= seq) return true;
    }
    uint32_t seen[3] = {};
    const uint64_t start = usr::clock_us(*m->ring);
    uint64_t t = start;
    uint32_t iter = 0;
    for (uint64_t since = start;;) {
        if (mga_dma_poll(m) || m->done >= seq) return true;
        const bool read = (r32(m->mmio, kMgaStatus) & (kMgaStatusEndPrDma | kMgaSoftTrapBit)) != 0u;
        if (m->irq_claimed && !read) {
            (void)usr::ring_call(*m->ring, usr::make_sqe(abi::OpCode::kIrqWait, m->irq, 0, 0, 50u, 134));
            w32(m->mmio, kMgaIClear, kMgaSoftTrapBit);
            if (mga_dma_poll(m) || m->done >= seq) return true;
            iter = 0u;
        }
        if ((iter++ & 255u) == 0u) {
            const uint32_t now[3] = {r32(m->mmio, kMgaPrimAddress), r32(m->mmio, kMgaSecAddress), r32(m->mmio, kMgaDwgSync)};
            t = usr::clock_us(*m->ring);
            if (now[0] != seen[0] || now[1] != seen[1] || now[2] != seen[2]) {
                since = t;
                for (uint32_t i = 0; i < 3u; ++i) seen[i] = now[i];
            } else if (t - since > kMgaStallUs) {
                return mga_engine_reset(m), false;
            }
            if (t - start > kMgaSpinUs) usr::sleep_ms(*m->ring, 1u);
        }
    }
}

bool mga_dma_wait(MgaDev* m) {
    return mga_dma_wait_seq(m, m->seq);
}

void mga_dma_pack_block(MgaDev* m) {
    auto* dst = reinterpret_cast<uint32_t*>(m->dma_va + m->prim_tail);
    const uint32_t hdr =
        static_cast<uint32_t>(mga_dmareg(m->pend_reg[0])) |
        (static_cast<uint32_t>(mga_dmareg(m->pend_reg[1])) << 8) |
        (static_cast<uint32_t>(mga_dmareg(m->pend_reg[2])) << 16) |
        (static_cast<uint32_t>(mga_dmareg(m->pend_reg[3])) << 24);
    dst[0] = abi::cpu_to_le32(hdr);
    dst[1] = abi::cpu_to_le32(m->pend_val[0]);
    dst[2] = abi::cpu_to_le32(m->pend_val[1]);
    dst[3] = abi::cpu_to_le32(m->pend_val[2]);
    dst[4] = abi::cpu_to_le32(m->pend_val[3]);
    m->prim_tail += 20u;
    m->pend_cnt = 0u;
}

// Forgets the last vertical sync, the status has the next one
void mga_vsync_arm(MgaDev* m, bool irq) {
    const uint8_t v = static_cast<uint8_t>((r_crtc(m->mmio, 0x11) & ~0x30u) | (irq ? 0u : 0x20u));
    w_crtc(m->mmio, 0x11, v);
    w_crtc(m->mmio, 0x11, v | 0x10u);
}

// The display takes a new buffer with the vertical sync, only then the old one may be drawn to
void mga_flip_wait(MgaDev* m) {
    if (!m->flip_pending) return;
    m->flip_pending = false;
    auto shown = [m] { return (r32(m->mmio, kMgaStatus) & kMgaStatusVsyncPen) != 0u; };
    if (!m->ring) {
        for (uint32_t i = 0; i < kMgaBlindPolls && !shown(); ++i) {}
        return;
    }
    if (shown()) return;
    const uint64_t start = usr::clock_us(*m->ring);
    const uint8_t v = r_crtc(m->mmio, 0x11);
    if (m->irq_claimed) w_crtc(m->mmio, 0x11, v & ~0x20u); // a sync since then interrupts at once
    while (!shown() && usr::clock_us(*m->ring) - start < kMgaFrameUs) {
        if (m->irq_claimed) (void)usr::ring_call(*m->ring, usr::make_sqe(abi::OpCode::kIrqWait, m->irq, 0, 0, 20u, 134));
        else usr::sleep_ms(*m->ring, 1u);
        if (m->irq_claimed) w32(m->mmio, kMgaIClear, kMgaSoftTrapBit);
    }
    mga_vsync_arm(m, false);
}

// Sends what was emitted as one submission, after the one before
void mga_dma_kick(MgaDev* m) {
    if (!m->dma_enabled) return;
    if (m->vtx_open) mga_vtx_close(m, false);
    if (m->pend_cnt > 0u) {
        for (; m->pend_cnt < 4u; ++m->pend_cnt) {
            m->pend_reg[m->pend_cnt] = kMgaDmaPad;
            m->pend_val[m->pend_cnt] = 0u;
        }
        mga_dma_pack_block(m);
    }
    if (m->prim_tail == m->prim_start || !mga_dma_wait(m)) return;
    mga_flip_wait(m);
    ++m->seq;
    const bool sync = !mga_is_storm(m);
    m->pend_reg[0] = m->pend_reg[1] = kMgaDmaPad;
    m->pend_val[0] = m->pend_val[1] = m->pend_val[3] = 0u;
    m->pend_reg[2] = sync ? kMgaDwgSync : kMgaDmaPad;
    m->pend_val[2] = sync ? static_cast<uint32_t>(m->seq) << 2 : 0u;
    m->pend_reg[3] = m->irq_claimed ? kMgaSoftTrap : kMgaDmaPad;
    mga_dma_pack_block(m);
    // The card reads up to 32 bytes past the end, so the next commands start behind them
    const uint32_t pad4 = abi::cpu_to_le32(static_cast<uint32_t>(mga_dmareg(kMgaDmaPad)) * 0x01010101u);
    auto* pad = reinterpret_cast<uint32_t*>(m->dma_va + m->prim_tail);
    for (uint32_t i = 0; i < 10u; ++i) pad[i] = i % 5u ? 0u : pad4;
    mga_mb();
    const uintptr_t mmio = m->mmio;
    if (m->irq_claimed) w32(mmio, kMgaIClear, kMgaSoftTrapBit);
    w32(mmio, kMgaPrimAddress, m->dma_pa + m->prim_start); // MGA_DMA_GENERAL = 0
    m->dma_end_pa = m->dma_pa + m->prim_tail;
    w32(mmio, kMgaPrimEnd, m->dma_end_pa);
    m->busy_prim_lo = m->prim_start;
    m->busy_prim_hi = m->prim_tail + 40u;
    m->busy_vtx_lo = m->vtx_start;
    m->busy_vtx_hi = m->vtx_tail;
    m->prim_start = m->prim_tail += 40u;
    m->vtx_start = m->vtx_tail;
}

// Space for so many bytes of registers and vertices, without a submission in between.
// Tracks the in-flight DMA ranges so wrapping to offset 0 can overlap CPU fill with GPU execution.
bool mga_dma_room(MgaDev* m, uint32_t prim, uint32_t vtx) {
    auto overlaps = [](uint32_t lo, uint32_t hi, uint32_t blo, uint32_t bhi) {
        return blo < bhi && lo < bhi && hi > blo;
    };
    const uint32_t pneed = prim + kMgaDmaSpare, vneed = vtx + kMgaVtxAlign;
    const bool sent = m->pend_cnt == 0u && m->prim_tail == m->prim_start;
    if (sent && (m->prim_tail > m->prim_bytes / 4u || m->vtx_tail > m->vtx_bytes / 4u) && mga_dma_poll(m)) mga_dma_rewind(m);
    if (m->prim_tail + pneed <= m->prim_bytes && m->vtx_tail + vneed <= m->vtx_bytes &&
        !overlaps(m->prim_tail, m->prim_tail + pneed, m->busy_prim_lo, m->busy_prim_hi) &&
        !overlaps(m->vtx_tail, m->vtx_tail + vneed, m->busy_vtx_lo, m->busy_vtx_hi)) {
        return true;
    }
    mga_dma_kick(m);
    if (mga_dma_poll(m)) {
        mga_dma_rewind(m);
        return m->dma_enabled;
    }
    if (pneed <= m->prim_bytes && vneed <= m->vtx_bytes &&
        !overlaps(0u, pneed, m->busy_prim_lo, m->busy_prim_hi) &&
        !overlaps(0u, vneed, m->busy_vtx_lo, m->busy_vtx_hi)) {
        m->prim_start = m->prim_tail = 0u;
        m->vtx_start = m->vtx_tail = 0u;
        return m->dma_enabled;
    }
    if (mga_dma_wait(m)) mga_dma_rewind(m);
    return m->dma_enabled;
}

void mga_wait_idle_mmio(uintptr_t mmio) {
    (void)r32(mmio, kMgaStatus);
    for (uint32_t spin = 0; spin < 1000000u; ++spin) {
        const uint32_t st = r32(mmio, kMgaStatus);
        const uint32_t fs = r32(mmio, kMgaFifoStatus);
        if ((st & kMgaStatusDwgBusy) == 0u && (fs & 0x200u) != 0u) return;
    }
}

void mga_wait_idle(FbDev* self) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    mga_dma_kick(m);
    mga_dma_wait(m);
    mga_flip_wait(m); // the CPU draws next
    mga_wait_idle_mmio(m->mmio);
    w8(m->mmio, 0x1FFFu, 0u); // MGAREG_CACHEFLUSH: flush G400 3D pixel write cache to VRAM
    mga_wait_idle_mmio(m->mmio);
    // Flush MGA host-read cache (MGA-1064SG 5.1.6) so CPU VRAM reads never return stale pixels.
    w8(m->mmio, kMgaCrtcIndex, r8(m->mmio, kMgaCrtcIndex));
}

void mga_init_2d(MgaDev* m) {
    const uintptr_t mmio = m->mmio;
    const uint32_t max_x = (m->base.width > 0) ? (m->base.width - 1u) : 0x0FFFu;
    const uint32_t max_y = (m->base.height > 0 && m->cur_pitch_px > 0)
        ? ((m->base.height - 1u) * m->cur_pitch_px) : 0x01FFFFFFu;
    mga_wait_idle(&m->base);
    mga_fifo(mmio, 16);
    w32(mmio, kMgaPitch, m->cur_pitch_px);
    w32(mmio, kMgaYDstOrg, 0u);
    w32(mmio, kMgaZOrg, 0u);
    w32(mmio, kMgaPlnWt, 0xFFFFFFFFu);
    w32(mmio, kMgaSrcOrg, 0u);
    w32(mmio, kMgaDstOrg, 0u);
    w32(mmio, kMgaOpMode, m->dma_enabled ? 0x00000000u : 0x00000004u); // DMAMOD=GENERAL when primary DMA active
    w32(mmio, kMgaCxBndry, (max_x << 16) | 0u);
    w32(mmio, kMgaYTop, 0u);
    w32(mmio, kMgaYBot, max_y);
    w32(mmio, kMgaMAccess, 0x00000002u); // 32-bpp (PW32)
    w32(mmio, kMgaFogCol, 0u);
    w32(mmio, kMgaWFlag, 0u);
    if (mga_is_g400(m)) {
        // Suspend WARP engine first (MGA_WIADDR2 = MGA_WMODE_SUSPEND) so no stale WARP
        // microcode can fetch over PCI/AGP on cold boot, zero TMU state, and toggle
        // TEXCTL2 with LEN|EXEC=0 (no 1-pixel trap draw) to reset the G400 TMU pipe.
        w32(mmio, kMgaWiAddr2, 0u);
        w32(mmio, kMgaWFlag1, 0u);
        w32(mmio, kMgaStencil, 0u);
        w32(mmio, kMgaStencilCtl, 0u);
        mga_fifo(mmio, 16);
        w32(mmio, kMgaTexOrg, 0u);
        w32(mmio, kMgaTexOrg1, 0u);
        w32(mmio, kMgaTexOrg2, 0u);
        w32(mmio, kMgaTexOrg3, 0u);
        w32(mmio, kMgaTexOrg4, 0u);
        w32(mmio, kMgaTexCtl, 0x00000006u);
        w32(mmio, kMgaTexCtl2, 0x00008000u);
        w32(mmio, kMgaTexWidth, 0u);
        w32(mmio, kMgaTexHeight, 0u);
        w32(mmio, kMgaTexFilter, 0x01E00000u);
        w32(mmio, kMgaTDualStage0, 0u);
        w32(mmio, kMgaTDualStage1, 0u);
        w32(mmio, kMgaAlphaCtrl, 0x00000001u);
        mga_fifo(mmio, 12);
        w32(mmio, kMgaTmr0, 0u);
        w32(mmio, kMgaTmr1, 0u);
        w32(mmio, kMgaTmr2, 0u);
        w32(mmio, kMgaTmr3, 0u);
        w32(mmio, kMgaTmr4, 0u);
        w32(mmio, kMgaTmr5, 0u);
        w32(mmio, kMgaTmr6, 0u);
        w32(mmio, kMgaTmr7, 0u);
        w32(mmio, kMgaTmr8, 0x01000000u);
        mga_fifo(mmio, 8);
        w32(mmio, kMgaTexCtl2, 0x00008000u);
        w32(mmio, kMgaLen | kMgaExec, 0u);
        w32(mmio, kMgaTexCtl2, 0x00008080u);
        w32(mmio, kMgaLen | kMgaExec, 0u);
        w32(mmio, kMgaTexCtl2, 0x00008000u);
        mga_wait_idle_mmio(mmio);
    }
    mga_invalidate_cache(m);
}

// --- I2C Bit-Banged DDC2B / VESA EDID Probing (MGA1064 XGENIOCTRL/XGENIODATA) ---
void mga_ddc_set(void* ctx, bool sda_hi, bool scl_hi) {
    const uintptr_t mmio = reinterpret_cast<uintptr_t>(ctx);
    // Open-drain I2C: keep XGENIODATA DDC bits 0; XGENIOCTRL=1 drives low, 0 releases high.
    const uint8_t data = static_cast<uint8_t>(r_dac(mmio, kDacXGenIoData) & ~kMgaDdcMask);
    w_dac(mmio, kDacXGenIoData, data);
    uint8_t ctrl = static_cast<uint8_t>(r_dac(mmio, kDacXGenIoCtrl) & ~kMgaDdcMask);
    if (!sda_hi) ctrl |= kMgaDdcSdaBit;
    if (!scl_hi) ctrl |= kMgaDdcSclBit;
    w_dac(mmio, kDacXGenIoCtrl, ctrl);
}

const i2c::BitBangOps kMgaDdcOps = {mga_ddc_set, mga_ddc_get_sda, mga_ddc_get_scl};

MgaDraw g_prep_draw;

const MgaDraw* g_direct_draw = nullptr;

// Finds out what DWGSYNC does here, with the engine idle
void mga_dma_begin(MgaDev* m) {
    if (mga_is_storm(m)) return;
    w32(m->mmio, kMgaDwgSync, 0x275F4200u);
    mga_wait_idle_mmio(m->mmio);
    const bool first = r32(m->mmio, kMgaDwgSync) == 0x275F4200u;
    w32(m->mmio, kMgaDwgSync, static_cast<uint32_t>(m->seq) << 2);
    mga_wait_idle_mmio(m->mmio);
    m->sync_reg = first && r32(m->mmio, kMgaDwgSync) == static_cast<uint32_t>(m->seq) << 2;
}

int32_t mga_dma_keep(MgaDev* m, bool keep) {
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, 0, 0, abi::kDevMapPciDmaKeep, 0);
    q.aux[0] = m->bdf;
    q.aux[1] = keep;
    return usr::ring_call(*m->ring, q);
}

// An earlier driver may have left the card in the middle of its lists, whose memory is kept until mga_dma_keep
void mga_take_over(MgaDev* m) {
    const uintptr_t mmio = m->mmio;
    auto idle = [&] { return (r32(mmio, kMgaStatus) & (kMgaStatusEndPrDma | kMgaStatusDwgBusy)) == kMgaStatusEndPrDma; };
    for (const uint64_t end = usr::clock_us(*m->ring) + kMgaStallUs; !idle() && usr::clock_us(*m->ring) < end;) usr::sleep_ms(*m->ring, 1u);
    if (!idle()) {
        usr::KlogLine(*m->ring).s("[mga] busy before the start, reset: status ").x(r32(mmio, kMgaStatus));
        w32(mmio, kMgaRst, kMgaSoftReset);
        for (uint32_t i = 0; i < 200u; ++i) (void)r32(mmio, kMgaStatus);
        w32(mmio, kMgaRst, 0u);
        for (uint32_t i = 0; i < 200u; ++i) (void)r32(mmio, kMgaStatus);
    }
    if (const int32_t r = mga_dma_keep(m, true); r < 0) usr::KlogLine(*m->ring).s("[mga] memory is not kept after a crash, error ").u(static_cast<uint32_t>(-r));
}

void mga_hw_status(FbDev* self, gpu::Vec<char>& out) {
    const auto* m = reinterpret_cast<const MgaDev*>(self);
    auto append = [&](const char* s) {
        while (*s) (void)out.push(*s++);
    };
    auto append_u = [&](uint32_t v) {
        char buf[12];
        uint32_t n = 0;
        do { buf[n++] = static_cast<char>('0' + (v % 10u)); v /= 10u; } while (v);
        while (n) (void)out.push(buf[--n]);
    };
    if (mga_is_g400(m)) {
        append(" crtc2=");
        if (m->crtc2_enabled) {
            append_u(m->crtc2_width);
            (void)out.push('x');
            append_u(m->crtc2_height);
            append(m->crtc2_clone ? "(clone)" : "(indep)");
        } else {
            append("off");
        }
    }
    append(" agp=");
    if (m->agp_enabled) {
        append_u(m->agp_rate);
        append(m->agp_sba ? "x+sba" : "x");
    } else if (m->agp_bridge.present) {
        append(m->agp_capable ? "ready(" : "pci(");
        append(m->agp_bridge.name ? m->agp_bridge.name : "gart");
        append("/");
        append_u(static_cast<uint32_t>(m->agp_bridge.aper_size >> 20));
        append("M)");
    } else if (m->agp_capable) {
        append("ready(pci)");
    } else {
        append("pci");
    }
}

bool mga_hw_set(FbDev* self, const char* key, size_t len, uint32_t value) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    auto eq = [&](const char* k) {
        size_t i = 0;
        while (k[i] && i < len && key[i] == k[i]) ++i;
        return !k[i] && i == len;
    };
    if (eq("crtc2")) {
        if (!mga_is_g400(m)) return false;
        if (value == 0u) {
            mga_crtc2_disable(m);
            return true;
        }
        return mga_crtc2_set_mode(m, m->base.width, m->base.height, m->scanout_vram_off, value == 1u);
    }
    if (eq("crtc2_off")) {
        return mga_crtc2_set_scanout(m, value);
    }
    return false;
}

// Probe AGP capability from PCI device ID / G400 AGP PLL register and detect chipset AGP GART bridge.
void mga_agp_probe(MgaDev* m, const abi::PciDevInfo& pinfo) {
    m->agp_bridge = {};
    m->agp_capable = false;
    m->agp_enabled = false;
    m->agp_rate = 0u;
    m->agp_sba = false;
    m->agp_aper_pa = 0u;
    m->agp_aper_size = 0u;
    m->agp_dma_flag = 0u;
    if (m->ring && agp::probe(*m->ring, &m->agp_bridge)) {
        m->agp_aper_pa = static_cast<uint32_t>(m->agp_bridge.aper_pa);
        m->agp_aper_size = static_cast<uint32_t>(m->agp_bridge.aper_size);
    }
    if (mga_is_storm(m)) {
        m->agp_capable = (pinfo.device == abi::kPciDevMatrox2164W_AGP);
        return;
    }
    // G200 AGP (0x0521) and G400/G450/G550 AGP boards have AGP capability; G200 PCI (0x0520) is PCI-only.
    // On G400/G450/G550, PCI boards keep MGA_AGP_PLL bit 0 clear until AGP is negotiated with a chipset GART.
    if (pinfo.device == abi::kPciDevMatroxG200_PCI) return;
    if (pinfo.device == abi::kPciDevMatroxG200 || mga_is_g400(m)) {
        const uint32_t agp_pll = mga_is_g400(m) ? r32(m->mmio, kMgaAgpPll) : 0u;
        m->agp_capable = (pinfo.device == abi::kPciDevMatroxG200) || (pinfo.bus > 0u) || ((agp_pll & 1u) != 0u);
    }
}

// Configure AGP rate (1x/2x/4x) and GART aperture once a chipset AGP bridge provides aper_pa/aper_size.
[[maybe_unused]] bool mga_agp_configure(MgaDev* m, uint32_t aper_pa, uint32_t aper_size, uint8_t rate, bool sba) {
    if (!m->agp_capable || !m->ring || aper_pa == 0u || aper_size < 4u * 1024u * 1024u) return false;
    uint32_t rate_bit = kMgaAgpRate1x;
    if (rate >= 4u && mga_is_g400(m)) rate_bit = kMgaAgpRate4x, rate = 4u;
    else if (rate >= 2u) rate_bit = kMgaAgpRate2x, rate = 2u;
    else rate = 1u;
    const uint32_t cmd = rate_bit | kMgaAgpEnable | (sba ? kMgaAgpSba : 0u);
    abi::PciCfgWrite w{cmd, kMgaAgpRate1x | kMgaAgpRate2x | kMgaAgpRate4x | kMgaAgpEnable | kMgaAgpSba};
    abi::Sqe sqe = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&w), sizeof(w), abi::kDevMapPciCfgWrite, 137);
    sqe.aux[0] = m->bdf;
    sqe.aux[1] = kMgaAgpCmdOff;
    if (usr::ring_call(*m->ring, sqe) != 0) return false;
    if (mga_is_g400(m)) w32(m->mmio, kMgaAgpPll, rate >= 2u ? 1u : 0u);
    m->agp_enabled = true;
    m->agp_rate = rate;
    m->agp_sba = sba;
    m->agp_aper_pa = aper_pa;
    m->agp_aper_size = aper_size;
    m->agp_dma_flag = kMgaDmaAgp;
    return true;
}

void mga_stop(FbDev* self) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (!m->base.hw_lost) {
        mga_crtc2_disable(m);
        mga_warp_suspend(m), mga_wait_idle(self);
    }
    w32(m->mmio, kMgaIEn, 0u);
    if (!m->base.hw_lost) (void)mga_dma_keep(m, false);
}

void mga_hw_flush(FbDev* self) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    if (m->vtx_open) mga_vtx_close(m, false);
    if (m->dma_enabled && m->prim_tail != m->prim_start && mga_dma_poll(m)) mga_dma_kick(m);
}

uint64_t mga_hw_fence(FbDev* self) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    mga_dma_kick(m);
    return m->seq;
}

bool mga_hw_fence_passed(FbDev* self, uint64_t token) {
    auto* m = reinterpret_cast<MgaDev*>(self);
    return m->done >= token || mga_dma_poll(m) || m->done >= token;
}

} // namespace fb::mga

namespace fb {
using namespace mga;

FbDev* probe_matrox_mga_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    // BAR0 = framebuffer aperture, BAR1 = 16 KiB control registers (1064SG/2164W/G-series).
    if (abi::pci_bar_va(pinfo, 0) == 0 || abi::pci_bar_va(pinfo, 1) == 0) return nullptr;

    MgaDev& m = g_mga;
    m = MgaDev{};
    m.mmio      = abi::pci_bar_va(pinfo, 1);
    m.ring      = &ring;
    m.device_id = pinfo.device;
    m.pci_rev   = pinfo.rev;
    m.irq       = pinfo.irq;
    m.bdf       = static_cast<uint32_t>(pinfo.bus) << 8 | static_cast<uint32_t>(pinfo.slot) << 3 | pinfo.func;
    switch (pinfo.device) {
        case abi::kPciDevMatrox1064SG:
        case abi::kPciDevMatrox1064SG_2:
            m.chipset = MgaChipset::kStorm1064; m.base.name = "matrox-1064sg"; break;
        case abi::kPciDevMatrox2164W:
        case abi::kPciDevMatrox2164W_AGP:
            m.chipset = MgaChipset::kStorm2164; m.base.name = "matrox-2164w"; break;
        case abi::kPciDevMatroxG200_PCI:
        case abi::kPciDevMatroxG200:
            m.chipset = MgaChipset::kG200; m.base.name = "matrox-g200"; break;
        case abi::kPciDevMatroxG550:
            m.chipset = MgaChipset::kG550; m.base.name = "matrox-g550"; break;
        default:
            m.chipset = MgaChipset::kG400;
            m.base.name = (pinfo.rev >= 0x80u) ? "matrox-g450" : "matrox-g400";
            break;
    }
    m.is_g450_dac = (m.chipset == MgaChipset::kG550) ||
                    (m.device_id == abi::kPciDevMatroxG400 && m.pci_rev >= 0x80u);

    mga_take_over(&m);
    mga_agp_probe(&m, pinfo);

    // Claim PCI IRQ for MGA_SOFTRAP DMA fence completion (falls back gracefully to MMIO polling).
    if (pinfo.irq != 0u) {
        w32(m.mmio, kMgaIEn, 0u);
        w32(m.mmio, kMgaIClear, 0xFFFFFFFFu);
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, pinfo.irq, 0, 0, 0, 133)) == 0) {
            m.irq_claimed = true;
            w32(m.mmio, kMgaIEn, kMgaSoftTrapBit);
        }
    }

    const size_t chip_max_vram = mga_is_storm(&m) ? (8u * 1024u * 1024u)
                               : (m.chipset == MgaChipset::kG200) ? (16u * 1024u * 1024u)
                               : (32u * 1024u * 1024u);
    const size_t bar_vram = (pinfo.bar[0].map_size < chip_max_vram)
        ? static_cast<size_t>(pinfo.bar[0].map_size) : chip_max_vram;
    auto* fb_ptr = reinterpret_cast<volatile uint32_t*>(abi::pci_bar_va(pinfo, 0));
    mga_wait_idle_mmio(m.mmio);
    const size_t mapped_vram = mga_probe_vram_bytes(ring, fb_ptr, bar_vram);
    usr::KlogLine(ring).s("[mga] ").s(m.base.name).s(", video memory ").u(mapped_vram >> 10).s(" KiB");

    m.base.hw_present         = true;
    m.base.hw_2d_accel        = true;
    m.base.hw_3d_accel        = true;
    m.base.hw_stencil         = mga_is_g400(&m);
    m.base.hw_cursor          = true;
    m.base.pixels             = fb_ptr;
    m.base.vram_bytes         = mapped_vram;
    m.base.hw_fill_rect       = mga_hw_fill_rect;
    m.base.hw_blit_2d         = mga_hw_blit_2d;
    m.base.hw_blit_mono1bpp   = mga_hw_blit_mono1bpp;
    m.base.hw_vram_clear      = mga_hw_vram_clear;
    m.base.hw_set_mode        = mga_hw_set_mode;
    m.base.hw_set_scanout     = mga_hw_set_scanout;
    m.base.hw_wait_idle       = mga_wait_idle;
    m.base.hw_read_rect       = mga_hw_read_rect;
    m.base.hw_flush           = mga_hw_flush;
    m.base.hw_fence           = mga_hw_fence;
    m.base.hw_fence_passed    = mga_hw_fence_passed;
    m.base.hw_stop            = mga_stop;
    m.base.hw_status          = mga_hw_status;
    m.base.hw_set             = mga_hw_set;
    m.base.hw_cursor_set       = mga_hw_cursor_set;
    m.base.hw_cursor_move      = mga_hw_cursor_move;

    // Contiguous DMA memory below 4 GiB: registers, 8 KiB of microcode and the vertices
    const bool want_warp = !mga_is_storm(&m);
    auto try_dma = [&](uint32_t total, uint32_t prim, uint32_t ucode) -> bool {
        uint64_t dma_pa = 0;
        abi::Sqe dma_sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, mga_dma_va_base(), total, 0, 131);
        dma_sqe.aux[0] = reinterpret_cast<uintptr_t>(&dma_pa);
        if (usr::ring_call(ring, dma_sqe) == 0 && dma_pa != 0 &&
            dma_pa + total <= 0xFFFFFFFFULL && (dma_pa & 0x3Fu) == 0u) {
            m.dma_va              = mga_dma_va_base();
            m.dma_pa              = static_cast<uint32_t>(dma_pa);
            m.prim_bytes     = prim;
            m.warp_ucode_off = prim;
            m.vtx_off        = prim + ucode;
            m.vtx_bytes      = total - prim - ucode;
            m.dma_enabled    = true;
            mga_dma_begin(&m);
            return true;
        }
        return false;
    };
    bool dma_ok = false;
    if (want_warp) {
        dma_ok = try_dma(1048576u, 262144u, 8192u) || try_dma(262144u, 65536u, 8192u) || try_dma(65536u, 16384u, 8192u);
    } else {
        dma_ok = try_dma(65536u, 65536u, 0u) || try_dma(16384u, 16384u, 0u);
    }
    if (dma_ok) {
        if (want_warp) m.base.hw_warp1 = mga_load_warp_fw(ring, &m);
    } else {
        m.base.hw_warp_info = 1u;
    }

    mga_init_pipe(m.base);

    // Check if the bootloader already initialized a 32-bpp VBE mode so we adopt it seamlessly.
    abi::FbBootInfo binfo{};
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0,
                                           reinterpret_cast<uintptr_t>(&binfo),
                                           sizeof(binfo), 6, 111)) == 0 &&
        binfo.present && binfo.width > 0 && binfo.height > 0 && binfo.bpp == 32u) {
        m.base.width    = binfo.width;
        m.base.height   = binfo.height;
        m.base.pitch    = binfo.pitch;
        m.base.bpp      = binfo.bpp;
        m.base.fb_bytes = static_cast<size_t>(binfo.pitch) * binfo.height;
        m.cur_pitch_px  = binfo.pitch / 4u;
        mga_init_2d(&m);
        return &m.base;
    }

    // No VBE/GOP mode active: probe monitor EDID over DDC2B (G200/G400/G450/G550) and natively modeset.
    uint32_t pref_w = 1024u, pref_h = 768u;
    if (!mga_is_storm(&m)) {
        i2c::BitBang ddc;
        edid_ddc_init(ddc, &kMgaDdcOps, reinterpret_cast<void*>(m.mmio), "mga DDC");
        static EdidModeInfo s_mga_edid{};
        s_mga_edid = EdidModeInfo{};
        if (edid_read(ddc.ad, &s_mga_edid)) {
            m.base.edid_data = s_mga_edid.raw;
            m.base.edid_len  = sizeof(s_mga_edid.raw);
            edid_pick_supported_mode(s_mga_edid, &pref_w, &pref_h);
        }
    }
    if (!mga_hw_set_mode(&m.base, pref_w, pref_h, 32u)) return nullptr;
    return &m.base;
}

} // namespace fb
