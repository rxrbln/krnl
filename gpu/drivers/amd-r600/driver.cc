// amd-r600: probe and core glue
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "r600_internal.h"

namespace fb::r600 {


uintptr_t r600_dma_va_base() {
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
    return driver_fixed_va(0x0000001000280000ULL);
#elif defined(__i386__)
    return driver_fixed_va(0x200C0000U);
#else
    return driver_fixed_va(0x10280000U);
#endif
}

R600Dev g_r600{};

void r600_invalidate_cache(R600Dev* d) {
    d->state_dirty    = true;
    d->last_ps_key    = 0xFFFFFFFFu;
    d->last_dst_off   = 0xFFFFFFFFu;
    d->last_z_off     = 0xFFFFFFFFu;
    d->last_pitch     = 0xFFFFFFFFu;
    d->last_tex_count = 0xFFFFFFFFu;
    d->last_tex0_off  = 0xFFFFFFFFu;
    d->last_tex1_off  = 0xFFFFFFFFu;
    d->last_fog_rgb   = 0xFFFFFFFFu;
}

bool r600_ring_init(R600Dev* d) {
    if (!d->cp_ucode_loaded || d->ring_va == 0 || d->wb_va == 0) {
        d->ring_ready = false;
        return false;
    }

    // Halt ME and perform GRBM soft reset
    w32(d, kRegCpMeCntl, 1u << 28);
    w32(d, kRegGrbmSoftReset, kSoftResetAll);
    (void)r32(d, kRegGrbmSoftReset);
    spin_delay(5000u);
    w32(d, kRegGrbmSoftReset, 0u);
    (void)r32(d, kRegGrbmSoftReset);
    spin_delay(5000u);

    auto* ring_mem = reinterpret_cast<volatile uint32_t*>(d->ring_va);
    for (uint32_t i = 0; i < kRingDwords; ++i) ring_mem[i] = abi::cpu_to_le32(pm4_type2());

    auto* wb = reinterpret_cast<volatile uint32_t*>(d->wb_va);
    for (uint32_t i = 0; i < 64u; ++i) wb[i] = 0u;

    const uint64_t ring_mc = d->vram_mc_base + d->ring_vram_off;
    const uint64_t rptr_mc = d->wb_mc + (kWbRptrIdx * 4u);

    // CP_RB_CNTL: RB_BUFSZ = log2(8192/2)=12, RB_BLKSZ = log2(8192/8)=10
    w32(d, kRegCpRbCntl, (12u << 0) | (10u << 8) | (1u << 31)); // RB_RPTR_WR_ENA
    w32(d, kRegCpRbRptrWr, 0u);
    w32(d, kRegCpRbWptr, 0u);
    w32(d, kRegCpRbRptrAddr, static_cast<uint32_t>(rptr_mc & 0xFFFFFFFCu));
    w32(d, kRegCpRbRptrAddrHi, static_cast<uint32_t>(rptr_mc >> 32));
    w32(d, kRegCpRbBase, static_cast<uint32_t>(ring_mc >> 8));
    w32(d, kRegCpRbCntl, (12u << 0) | (10u << 8));
    w32(d, kRegCpQueueThresholds, (0x16u << 0) | (0x08u << 8));
    w32(d, kRegCpIntCntl, kCpIntTimeStamp);
    w32(d, kRegCpMeCntl, 0u); // Unhalt ME
    (void)r32(d, kRegGrbmStatus);

    d->ring_wptr = 0u;
    d->fence_seq = 0u;
    d->ring_ready = true;
    d->pipeline_inited = false;
    r600_invalidate_cache(d);
    return true;
}

void r600_ring_reset(R600Dev* d) {
    ++d->reset_count;
    if (d->reset_count > 3u || !d->cp_ucode_loaded) {
        d->ring_ready = false;
        return;
    }
    (void)r600_ring_init(d);
}

bool r600_ring_wait_space(R600Dev* d, uint32_t dwords) {
    if (!d->ring_ready) return false;
    const uint32_t need = dwords + 16u;
    auto* wb = reinterpret_cast<volatile uint32_t*>(d->wb_va);
    for (uint32_t spin = 0; spin < 2000000u; ++spin) {
        const uint32_t rptr = abi::le32_to_cpu(wb[kWbRptrIdx]) & kRingMaskDw;
        const uint32_t free_dw = (rptr - d->ring_wptr - 1u) & kRingMaskDw;
        if (free_dw >= need) return true;
        if (spin == 4096u) {
            // Also check MMIO RPTR in case WB is disabled on some boards
            const uint32_t mmio_rptr = r32(d, kRegCpRbRptr) & kRingMaskDw;
            if (((mmio_rptr - d->ring_wptr - 1u) & kRingMaskDw) >= need) return true;
        }
        asm volatile("" ::: "memory");
    }
    r600_ring_reset(d);
    return d->ring_ready;
}

void r600_wait_idle(FbDev* self) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (!d->ring_ready) return;

    const uint32_t seq = ++d->fence_seq;
    const uint64_t fence_mc = d->wb_mc + (kWbFenceIdx * 4u);
    if (!r600_ring_wait_space(d, 16u)) return;

    auto emit = [d](uint32_t dw) { r600_ring_emit(d, dw); };
    pm4_surface_sync(emit, kCoherAll, 0xFFFFFFFFu, 0u);
    pm4_event_write_eop(emit, kEventCacheFlushAndInv, kEventIdxEop,
                        fence_mc, 1u, 2u, seq, 0u);
    r600_ring_commit(d);

    auto* wb = reinterpret_cast<volatile uint32_t*>(d->wb_va);
    for (uint32_t spin = 0; spin < 2000000u; ++spin) {
        if (abi::le32_to_cpu(wb[kWbFenceIdx]) >= seq) {
            w32(d, kRegCpIntStatus, kCpIntTimeStamp);
            return;
        }
        if (d->irq_claimed && spin == 4096u && d->ring) {
            (void)usr::ring_call(*d->ring, usr::make_sqe(abi::OpCode::kIrqWait, d->irq, 0, 0, 2, 151));
        }
        asm volatile("" ::: "memory");
    }
    r600_ring_reset(d);
}

// --- AVIVO KMS Modesetting & HW Cursor ---
bool r600_set_pll(R600Dev* d, uint32_t dotclk_khz) {
    // Reference clock = 27000 kHz; VCO = 27000 * fb_div / ref_div, dotclk = VCO / post_div
    uint32_t best_err = 0xFFFFFFFFu;
    uint32_t best_ref = 3u, best_fb = 80u, best_post = 10u;
    for (uint32_t ref = 2u; ref <= 12u; ++ref) {
        for (uint32_t post = 2u; post <= 32u; ++post) {
            const uint32_t vco = dotclk_khz * post;
            if (vco < 600000u || vco > 1200000u) continue;
            const uint32_t fb = (vco * ref + 13500u) / 27000u;
            if (fb < 16u || fb > 255u) continue;
            const uint32_t clk = (27000u * fb) / (ref * post);
            const uint32_t err = (clk > dotclk_khz) ? (clk - dotclk_khz) : (dotclk_khz - clk);
            if (err < best_err) {
                best_err = err;
                best_ref = ref;
                best_fb = fb;
                best_post = post;
            }
        }
    }
    if (best_err == 0xFFFFFFFFu) return false;

    w32(d, kRegP1PllRefDiv, best_ref);
    w32(d, kRegP1PllFbDiv, best_fb << 16);
    w32(d, kRegP1PllPostDiv, best_post);
    w32(d, kRegP1PllCntl, r32(d, kRegP1PllCntl) | 1u);
    spin_delay(10000u);
    return true;
}

} // namespace fb::r600

namespace fb {
using namespace r600;

FbDev* probe_amd_r600_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    // BAR0 = VRAM aperture, BAR2 = MMIO registers.
    if (abi::pci_bar_va(pinfo, 0) == 0 || abi::pci_bar_va(pinfo, 2) == 0) return nullptr;

    R600Dev& d = g_r600;
    d = R600Dev{};
    d.mmio = abi::pci_bar_va(pinfo, 2);
    d.ring = &ring;
    d.device_id = pinfo.device;
    d.irq = pinfo.irq;

    const char* name = r600_chip_name(pinfo.device, &d.gen);

    // Determine GPU MC VRAM base address from MC_VM_FB_LOCATION (fallback to BAR0)
    const uint32_t fb_loc = r32(&d, (d.gen == R600Gen::kR700)
                                        ? kRegR700McVmFbLocation
                                        : kRegR600McVmFbLocation);
    if (fb_loc != 0u && fb_loc != 0xFFFFFFFFu) {
        d.vram_mc_base = static_cast<uint64_t>(fb_loc & 0xFFFFu) << 24;
    } else {
        d.vram_mc_base = pinfo.bar[0].addr;
    }

    constexpr size_t kMappedVramBytes = 32u * 1024u * 1024u;
    const size_t avail_vram = (pinfo.bar[0].map_size < kMappedVramBytes)
                                  ? static_cast<size_t>(pinfo.bar[0].map_size)
                                  : kMappedVramBytes;
    if (avail_vram <= kTailReserveBytes) return nullptr;

    const uint32_t tail_base = static_cast<uint32_t>(avail_vram - kTailReserveBytes);
    const uintptr_t vram_va = abi::pci_bar_va(pinfo, 0);

    d.base.name        = name;
    d.base.hw_present  = true;
    d.base.hw_2d_accel = true;
    d.base.hw_3d_accel = true;
    d.base.hw_warp1    = true;
    d.base.hw_dual_tex = true;
    d.base.hw_tex16    = true;
    d.base.hw_stencil  = true;
    d.base.hw_cursor   = true;
    d.base.pixels      = reinterpret_cast<volatile uint32_t*>(vram_va);
    d.base.vram_bytes  = tail_base;

    d.vb_vram_off     = tail_base + kVbPoolOffRel;
    d.vb_va           = vram_va + d.vb_vram_off;
    d.shader_vram_off = tail_base + kShaderPoolOffRel;
    d.shader_va       = vram_va + d.shader_vram_off;
    d.mono_vram_off   = tail_base + kMonoScratchRel;
    d.mono_va         = vram_va + d.mono_vram_off;
    d.ring_vram_off   = tail_base + kRingOffRel;
    d.ring_va         = vram_va + d.ring_vram_off;
    d.cursor_vram_off = tail_base + kCursorOffRel;
    d.cursor_va       = vram_va + d.cursor_vram_off;

    d.base.hw_fill_rect            = r600_hw_fill_rect;
    d.base.hw_blit_2d              = r600_hw_blit_2d;
    d.base.hw_blit_mono1bpp        = r600_hw_blit_mono1bpp;
    d.base.hw_set_mode             = r600_hw_set_mode;
    d.base.hw_set_scanout          = r600_hw_set_scanout;
    d.base.hw_wait_idle            = r600_wait_idle;
    d.base.hw_clear_z16            = r600_hw_clear_z16;
    d.base.hw_clear_z24s8          = r600_hw_clear_z24s8;
    d.base.hw_draw_gouraud_tri     = r600_hw_draw_gouraud_tri;
    d.base.hw_draw_tex_tri         = r600_hw_draw_tex_tri;
    d.base.hw_draw_tex_tris        = r600_hw_draw_tex_tris;
    d.base.hw_draw_dual_tex_tris   = r600_hw_draw_dual_tex_tris;
    d.base.hw_draw_tex_tris_f      = r600_hw_draw_tex_tris_f;
    d.base.hw_draw_dual_tex_tris_f = r600_hw_draw_dual_tex_tris_f;
    d.base.hw_upload_tex           = r600_hw_upload_tex;
    d.base.hw_set_3d_state         = r600_hw_set_3d_state;
    d.base.hw_set_alpha_func       = r600_hw_set_alpha_func;
    d.base.hw_set_fog              = r600_hw_set_fog;
    d.base.hw_set_stencil          = r600_hw_set_stencil;
    d.base.hw_set_z_format         = r600_hw_set_z_format;
    d.base.hw_set_tex_meta         = r600_hw_set_tex_meta;
    d.base.hw_create_shader        = r600_hw_create_shader;
    d.base.hw_bind_shader          = r600_hw_bind_shader;
    d.base.hw_cursor_set           = r600_hw_cursor_set;
    d.base.hw_cursor_move          = r600_hw_cursor_move;

    if (pinfo.irq != 0u) {
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, pinfo.irq, 0, 0, 0, 152)) == 0) {
            d.irq_claimed = true;
        }
    }

    // Allocate DMA page for CP writeback & EOP fence (fallback to VRAM tail scratch)
    uint64_t dma_pa = 0;
    abi::Sqe dma_sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, r600_dma_va_base(), kDmaWbBytes, 0, 153);
    dma_sqe.aux[0] = reinterpret_cast<uintptr_t>(&dma_pa);
    if (usr::ring_call(ring, dma_sqe) == 0 && dma_pa != 0 && dma_pa + kDmaWbBytes <= 0x100000000ULL) {
        d.wb_va = r600_dma_va_base();
        d.wb_mc = dma_pa;
    } else {
        d.wb_va = vram_va + tail_base + kWbFallbackRel;
        d.wb_mc = d.vram_mc_base + tail_base + kWbFallbackRel;
    }

    (void)r600_ring_init(&d);
    d.base.hw_2d_accel = d.ring_ready;
    d.base.hw_3d_accel = d.ring_ready;

    // Adopt active BIOS VBE / UEFI GOP 32bpp mode if already configured
    abi::FbBootInfo binfo{};
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0,
                                           reinterpret_cast<uintptr_t>(&binfo),
                                           sizeof(binfo), 6, 111)) == 0 &&
        binfo.present && binfo.width > 0 && binfo.height > 0 && binfo.bpp == 32u) {
        d.base.width    = binfo.width;
        d.base.height   = binfo.height;
        d.base.pitch    = binfo.pitch;
        d.base.bpp      = binfo.bpp;
        d.base.fb_bytes = static_cast<size_t>(binfo.pitch) * binfo.height;
        return &d.base;
    }

    if (!r600_hw_set_mode(&d.base, 1024u, 768u, 32u)) return nullptr;
    return &d.base;
}

} // namespace fb
