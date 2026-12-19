// amd-r300: probe and core glue
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "r300_internal.h"

namespace fb::r300 {


uintptr_t r300_dma_va_base() {
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
    return driver_fixed_va(0x0000001000240000ULL);
#elif defined(__i386__)
    return driver_fixed_va(0x20080000U);
#else
    return driver_fixed_va(0x10240000U);
#endif
}

R300Dev g_r300{};

void r300_invalidate_cache(R300Dev* d) {
    d->state_dirty     = true;
    d->last_dst_off    = 0xFFFFFFFFu;
    d->last_dst_pitch  = 0xFFFFFFFFu;
    d->last_z_off      = 0xFFFFFFFFu;
    d->last_z_pitch    = 0xFFFFFFFFu;
    d->last_z_fmt      = 0xFFFFFFFFu;
    d->last_zb_cntl    = 0xFFFFFFFFu;
    d->last_zstencil   = 0xFFFFFFFFu;
    d->last_stencilref = 0xFFFFFFFFu;
    d->last_blend      = 0xFFFFFFFFu;
    d->last_ablend     = 0xFFFFFFFFu;
    d->last_sc0        = 0xFFFFFFFFu;
    d->last_sc1        = 0xFFFFFFFFu;
    d->last_alpha      = 0xFFFFFFFFu;
    d->last_fog_blend  = 0xFFFFFFFFu;
    d->last_fog_rgb    = 0xFFFFFFFFu;
    d->last_tx_enable  = 0xFFFFFFFFu;
    d->last_shader_key = 0xFFFFFFFFu;
    d->last_vtx_key    = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < 2u; ++i) {
        d->last_tx_filter0[i] = 0xFFFFFFFFu;
        d->last_tx_format0[i] = 0xFFFFFFFFu;
        d->last_tx_format1[i] = 0xFFFFFFFFu;
        d->last_tx_format2[i] = 0xFFFFFFFFu;
        d->last_tx_offset[i]  = 0xFFFFFFFFu;
    }
}

// --- Chipset Classification ---
const char* r300_classify(uint16_t dev_id, R300Gen* out_gen) {
    switch (dev_id) {
        // R300 (Radeon 9500 / 9700)
        case 0x4144u: case 0x4145u: case 0x4146u: case 0x4147u:
        case 0x4E44u: case 0x4E45u: case 0x4E46u: case 0x4E47u:
            *out_gen = R300Gen::kR300; return "amd-r300";
        // R350 / R360 (Radeon 9800 / 9800 Pro / 9800 XT)
        case 0x4148u: case 0x4E48u: case 0x4E49u: case 0x4E4Au: case 0x4E4Bu:
            *out_gen = R300Gen::kR300; return "amd-r350";
        // RV350 / RV360 (Radeon 9550 / 9600 / Mobility 9600/9700)
        case 0x4150u: case 0x4151u: case 0x4152u: case 0x4153u:
        case 0x4E50u: case 0x4E54u:
            *out_gen = R300Gen::kR300; return "amd-rv350";
        // RV370 / RV380 (Radeon X300 / X550 / X600)
        case 0x3E50u: case 0x5460u: case 0x5B60u: case 0x5B62u: case 0x5B63u:
            *out_gen = R300Gen::kR300; return "amd-rv370";

        // R420 / R423 / R430 / R480 (Radeon X800 / X850)
        case 0x4A48u: case 0x4A49u: case 0x4A4Au: case 0x4A4Bu: case 0x4A4Cu: case 0x4A50u:
        case 0x5548u: case 0x5549u: case 0x554Au: case 0x554Bu: case 0x554Du: case 0x554Fu:
        case 0x5D4Du: case 0x5D4Fu: case 0x5D52u:
            *out_gen = R300Gen::kR400; return "amd-r420";
        // RV410 (Radeon X700)
        case 0x5653u: case 0x5E4Bu: case 0x5E4Cu: case 0x5E4Du:
            *out_gen = R300Gen::kR400; return "amd-rv410";
        // RS480 / RS482 (Radeon Xpress 200)
        case 0x5954u: case 0x5974u:
            *out_gen = R300Gen::kR400; return "amd-rs480";

        // RV515 / RV516 (Radeon X1300 / X1550)
        case 0x7142u: case 0x7146u: case 0x7147u: case 0x7149u: case 0x7183u:
            *out_gen = R300Gen::kR500; return "amd-rv515";
        // R520 (Radeon X1800)
        case 0x7100u: case 0x7109u: case 0x710Au:
            *out_gen = R300Gen::kR500; return "amd-r520";
        // RV530 (Radeon X1600 / X1650)
        case 0x71C0u: case 0x71C2u: case 0x71C5u: case 0x71C6u:
            *out_gen = R300Gen::kR500; return "amd-rv530";
        // RV560 / RV570 (Radeon X1650 XT / X1950 Pro / GT)
        case 0x7280u: case 0x7288u: case 0x7291u:
            *out_gen = R300Gen::kR500; return "amd-rv570";
        // R580 (Radeon X1900 / X1950 XT / XTX)
        case 0x7240u: case 0x7244u: case 0x7249u: case 0x724Bu:
            *out_gen = R300Gen::kR500; return "amd-r580";

        default:
            *out_gen = R300Gen::kR300; return "amd-r300";
    }
}

// --- DDC2B I2C Bit-Bang Callbacks for EDID Probing ---
void r300_ddc_set_lines(void* ctx, bool sda_hi, bool scl_hi) {
    auto* d = static_cast<R300Dev*>(ctx);
    if (d->is_r500) {
        // AVIVO DC_GPIO_DDC1: bit 0 = SCL, bit 8 = SDA (active-low open-drain via EN)
        w32(d, kRegDcGpioDdc1Mask, (1u << 0) | (1u << 8));
        w32(d, kRegDcGpioDdc1A, 0u);
        uint32_t en = 0u;
        if (!scl_hi) en |= (1u << 0);
        if (!sda_hi) en |= (1u << 8);
        w32(d, kRegDcGpioDdc1En, en);
    } else {
        // Legacy GPIO_VGA_DDC (0x0060): mask 24/25, EN 16(SDA)/17(SCL)
        uint32_t v = (1u << 24) | (1u << 25);
        if (!sda_hi) v |= (1u << 16);
        if (!scl_hi) v |= (1u << 17);
        w32(d, kRegGpioVgaDdc, v);
    }
}

const i2c::BitBangOps kR300DdcOps = {r300_ddc_set_lines, r300_ddc_get_sda, r300_ddc_get_scl};

// --- FIFO, Cache Flush, CP PM4 Ring & IRQ Fence ---
void r300_wait_fifo(R300Dev* d, uint32_t entries) {
    for (uint32_t spin = 0; spin < 200000u; ++spin) {
        if ((r32(d, kRegRbbmStatus) & kRbbmFifoMask) >= entries) return;
    }
}

void r300_flush_caches_mmio(R300Dev* d) {
    w32(d, kRegRb2dDstCacheCtl, kDstCacheFlushAll);
    for (uint32_t spin = 0; spin < 10000u; ++spin) {
        if ((r32(d, kRegRb2dDstCacheCtl) & kDstCacheBusy) == 0u) break;
    }
    w32(d, kRegRb3dDstCacheCtl, kDstCacheFlushAll);
    for (uint32_t spin = 0; spin < 10000u; ++spin) {
        if ((r32(d, kRegRb3dDstCacheCtl) & kDstCacheBusy) == 0u) break;
    }
    w32(d, kRegZbZCacheCtl, kZCacheFlushAll);
}

bool r300_cp_flush(R300Dev* d) {
    if (!d->cp_enabled || d->cp_pending == 0u) return true;
    const bool use_irq = (d->irq_claimed && d->ring != nullptr);

    if (use_irq) {
        r300_cp_push(d, pm4_type0(kRegGenIntStatus, 1u));
        r300_cp_push(d, kGenIntSwFire);
    }

    r300_mb();
    w32(d, kRegCpRbWptr, d->cp_wptr);

    auto* rptr_wb = reinterpret_cast<volatile uint32_t*>(d->wb_va);
    const uint32_t fast_spins = use_irq ? 64u : 200000u;
    for (uint32_t spin = 0; spin < fast_spins; ++spin) {
        r300_mb();
        const uint32_t wb_cur = abi::le32_to_cpu(*rptr_wb) & kRingMaskDw;
        if (wb_cur == d->cp_wptr || (r32(d, kRegCpRbRptr) & kRingMaskDw) == d->cp_wptr) {
            if (use_irq && (r32(d, kRegGenIntStatus) & kGenIntSwTest) != 0u) {
                w32(d, kRegGenIntStatus, kGenIntSwTest);
            }
            d->cp_pending = 0u;
            return true;
        }
    }

    if (use_irq) {
        for (uint32_t tries = 0; tries < 20u; ++tries) {
            (void)usr::ring_call(*d->ring, usr::make_sqe(abi::OpCode::kIrqWait, d->irq, 0, 0, 50u, 144));
            if ((r32(d, kRegGenIntStatus) & kGenIntSwTest) != 0u) {
                w32(d, kRegGenIntStatus, kGenIntSwTest);
            }
            r300_mb();
            const uint32_t wb_cur = abi::le32_to_cpu(*rptr_wb) & kRingMaskDw;
            if (wb_cur == d->cp_wptr || (r32(d, kRegCpRbRptr) & kRingMaskDw) == d->cp_wptr) {
                d->cp_pending = 0u;
                return true;
            }
        }
    }

    r300_engine_reset(d);
    return false;
}

void r300_cp_reserve(R300Dev* d, uint32_t dwords) {
    if (!d->cp_enabled) return;
    if (d->cp_pending + dwords + 32u >= kRingDwords) {
        (void)r300_cp_flush(d);
    }
}

void r300_emit_reg(R300Dev* d, uintptr_t reg, uint32_t val) {
    if (!d->cp_enabled) {
        r300_wait_fifo(d, 1u);
        w32(d, reg, val);
        return;
    }
    r300_cp_reserve(d, 2u);
    if (!d->cp_enabled) {
        r300_wait_fifo(d, 1u);
        w32(d, reg, val);
        return;
    }
    r300_cp_push(d, pm4_type0(static_cast<uint32_t>(reg), 1u));
    r300_cp_push(d, val);
}

void r300_emit_reg_seq(R300Dev* d, uintptr_t reg, const uint32_t* vals, uint32_t count) {
    if (count == 0u) return;
    if (!d->cp_enabled) {
        for (uint32_t i = 0; i < count; ++i) {
            r300_wait_fifo(d, 1u);
            w32(d, reg + i * 4u, vals[i]);
        }
        return;
    }
    r300_cp_reserve(d, count + 1u);
    if (!d->cp_enabled) {
        for (uint32_t i = 0; i < count; ++i) {
            r300_wait_fifo(d, 1u);
            w32(d, reg + i * 4u, vals[i]);
        }
        return;
    }
    r300_cp_push(d, pm4_type0(static_cast<uint32_t>(reg), count));
    for (uint32_t i = 0; i < count; ++i) r300_cp_push(d, vals[i]);
}

void r300_cp_init(R300Dev* d) {
    if (!d->cp_ucode_loaded || d->ring_va == 0 || d->wb_va == 0) {
        d->cp_enabled = false;
        return;
    }
    auto* rb = reinterpret_cast<volatile uint32_t*>(d->ring_va);
    for (uint32_t i = 0; i < kRingDwords; ++i) rb[i] = abi::cpu_to_le32(pm4_type2());
    *reinterpret_cast<volatile uint32_t*>(d->wb_va) = 0u;
    r300_mb();

    d->cp_wptr = 0u;
    d->cp_pending = 0u;

    const uint32_t rb_mc = d->mc_fb_base + d->ring_vram_off;
    w32(d, kRegCpRbBase, rb_mc);
    // CP_RB_CNTL: RB_BUFSZ = log2(8192 dwords) - 1 = 12 (32 KiB)
    w32(d, kRegCpRbCntl, 12u);
    w32(d, kRegCpRbRptrAddr, d->wb_mc);
    w32(d, kRegCpRbWptr, 0u);

    const uint32_t csq = r32(d, kRegCpCsqCntl);
    if (csq != 0u && csq != 0xFFFFFFFFu) {
        d->cp_csq_cntl = csq;
    } else {
        d->cp_csq_cntl = (1u << 28); // CSQ_PRIBM_INDBM
        w32(d, kRegCpCsqCntl, d->cp_csq_cntl);
    }

    if (d->irq_claimed) {
        w32(d, kRegGenIntStatus, kGenIntSwTest);
        w32(d, kRegGenIntCntl, kGenIntSwEn);
    }
    d->cp_enabled = true;
}

void r300_engine_reset(R300Dev* d) {
    w32(d, kRegGenIntCntl, 0u);
    r300_flush_caches_mmio(d);

    const uint32_t orig = r32(d, kRegRbbmSoftReset);
    w32(d, kRegRbbmSoftReset, orig | kSoftResetEngineMask);
    (void)r32(d, kRegRbbmSoftReset);
    spin_delay(2000u);
    w32(d, kRegRbbmSoftReset, orig & ~kSoftResetEngineMask);
    (void)r32(d, kRegRbbmSoftReset);
    spin_delay(2000u);

    w32(d, kRegGenIntStatus, 0xFFFFFFFFu);

    d->cp_wptr = 0u;
    d->cp_pending = 0u;
    d->cp_3d_dirty = false;
    d->cp_2d_dirty = false;
    d->static_inited = false;
    r300_invalidate_cache(d);

    ++d->cp_reset_count;
    if (d->cp_reset_count > 3u || !d->cp_ucode_loaded) {
        d->cp_enabled = false;
    } else if (d->cp_enabled) {
        r300_cp_init(d);
    }
    r300_init_2d(d);
}

void r300_wait_idle_mmio(R300Dev* d) {
    r300_wait_fifo(d, 64u);
    bool idle = false;
    for (uint32_t spin = 0; spin < 400000u; ++spin) {
        if ((r32(d, kRegRbbmStatus) & kRbbmGuiActive) == 0u) {
            idle = true;
            break;
        }
    }
    if (!idle) {
        r300_engine_reset(d);
        return;
    }
    r300_flush_caches_mmio(d);
}

void r300_sync_3d_to_2d(R300Dev* d) {
    if (d->cp_3d_dirty) {
        d->cp_3d_dirty = false;
        r300_emit_reg(d, kRegWaitUntil, 1u << 17); // WAIT_3D_IDLECLEAN
        r300_emit_reg(d, kRegRb3dDstCacheCtl, kDstCacheFlushAll);
        r300_emit_reg(d, kRegZbZCacheCtl, kZCacheFlushAll);
    }
}

void r300_sync_2d_to_3d(R300Dev* d) {
    if (d->cp_2d_dirty) {
        d->cp_2d_dirty = false;
        r300_emit_reg(d, kRegWaitUntil, 1u << 16); // WAIT_2D_IDLECLEAN
        r300_emit_reg(d, kRegRb2dDstCacheCtl, kDstCacheFlushAll);
    }
}

void r300_hw_wait_idle(FbDev* self) {
    auto* d = reinterpret_cast<R300Dev*>(self);
    r300_sync_3d_to_2d(d);
    if (d->cp_enabled && d->cp_pending > 0u) {
        (void)r300_cp_flush(d);
    }
    r300_wait_idle_mmio(d);
}

} // namespace fb::r300

namespace fb {
using namespace r300;

FbDev* probe_amd_r300_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    // BAR0 = VRAM aperture, BAR2 = MMIO registers.
    if (abi::pci_bar_va(pinfo, 0) == 0 || abi::pci_bar_va(pinfo, 2) == 0) return nullptr;

    R300Dev& d = g_r300;
    d = R300Dev{};
    d.mmio      = abi::pci_bar_va(pinfo, 2);
    d.ring      = &ring;
    d.device_id = pinfo.device;
    d.irq       = pinfo.irq;

    const char* name = r300_classify(pinfo.device, &d.gen);
    d.is_r500 = (d.gen == R300Gen::kR500);

    // Read GPU MC VRAM base address (fallback to BAR0)
    uint32_t fb_loc = 0u;
    if (d.is_r500) {
        w32(&d, kRegMcIndIndex, 0x04u); // R520/RV515 MC_FB_LOCATION
        fb_loc = r32(&d, kRegMcIndData);
    } else {
        fb_loc = r32(&d, kRegMcFbLocation);
    }
    if (fb_loc != 0u && fb_loc != 0xFFFFFFFFu) {
        d.mc_fb_base = (fb_loc & 0xFFFFu) << 16;
    } else {
        d.mc_fb_base = static_cast<uint32_t>(pinfo.bar[0].addr);
    }

    constexpr size_t kMappedVramBytes = 32u * 1024u * 1024u;
    const size_t avail_vram = (pinfo.bar[0].map_size < kMappedVramBytes)
                                  ? static_cast<size_t>(pinfo.bar[0].map_size)
                                  : kMappedVramBytes;
    if (avail_vram <= kTailReserveBytes) return nullptr;

    const uint32_t tail_base = static_cast<uint32_t>(avail_vram - kTailReserveBytes);
    const uintptr_t vram_va  = abi::pci_bar_va(pinfo, 0);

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

    d.ring_vram_off   = tail_base + kRingOffRel;
    d.ring_va         = vram_va + d.ring_vram_off;
    d.cursor_vram_off = tail_base + kCursorOffRel;
    d.cursor_va       = vram_va + d.cursor_vram_off;

    // Wire all FbDev hooks
    d.base.hw_fill_rect            = r300_hw_fill_rect;
    d.base.hw_blit_2d              = r300_hw_blit_2d;
    d.base.hw_blit_mono1bpp        = r300_hw_blit_mono1bpp;
    d.base.hw_set_mode             = r300_hw_set_mode;
    d.base.hw_set_scanout          = r300_hw_set_scanout;
    d.base.hw_wait_idle            = r300_hw_wait_idle;
    d.base.hw_clear_z16            = r300_hw_clear_z16;
    d.base.hw_clear_z24s8          = r300_hw_clear_z24s8;
    d.base.hw_draw_gouraud_tri     = r300_hw_draw_gouraud_tri;
    d.base.hw_draw_tex_tri         = r300_hw_draw_tex_tri;
    d.base.hw_draw_tex_tris        = r300_hw_draw_tex_tris;
    d.base.hw_draw_dual_tex_tris   = r300_hw_draw_dual_tex_tris;
    d.base.hw_draw_tex_tris_f      = r300_hw_draw_tex_tris_f;
    d.base.hw_draw_dual_tex_tris_f = r300_hw_draw_dual_tex_tris_f;
    d.base.hw_upload_tex           = r300_hw_upload_tex;
    d.base.hw_set_3d_state         = r300_hw_set_3d_state;
    d.base.hw_set_alpha_func       = r300_hw_set_alpha_func;
    d.base.hw_set_fog              = r300_hw_set_fog;
    d.base.hw_set_stencil          = r300_hw_set_stencil;
    d.base.hw_set_z_format         = r300_hw_set_z_format;
    d.base.hw_set_tex_meta         = r300_hw_set_tex_meta;
    d.base.hw_create_shader        = r300_hw_create_shader;
    d.base.hw_bind_shader          = r300_hw_bind_shader;
    d.base.hw_cursor_set           = r300_hw_cursor_set;
    d.base.hw_cursor_move          = r300_hw_cursor_move;

    if (pinfo.irq != 0u) {
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, pinfo.irq, 0, 0, 0, 142)) == 0) {
            d.irq_claimed = true;
        }
    }

    // Allocate DMA page for CP RPTR writeback (fallback to VRAM tail scratch)
    uint64_t dma_pa = 0;
    abi::Sqe dma_sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, r300_dma_va_base(), kDmaWbBytes, 0, 143);
    dma_sqe.aux[0] = reinterpret_cast<uintptr_t>(&dma_pa);
    if (usr::ring_call(ring, dma_sqe) == 0 && dma_pa != 0 && dma_pa + kDmaWbBytes <= 0x100000000ULL) {
        d.wb_va = r300_dma_va_base();
        d.wb_mc = static_cast<uint32_t>(dma_pa);
    } else {
        d.wb_va = vram_va + tail_base + kWbFallbackRel;
        d.wb_mc = d.mc_fb_base + tail_base + kWbFallbackRel;
    }

    r300_init_2d(&d);
    r300_cp_init(&d);
    (void)r300_probe_edid(&d);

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

    uint32_t mode_w = 1024u, mode_h = 768u;
    if (d.edid.valid) {
        d.base.edid_data = d.edid.raw;
        d.base.edid_len  = sizeof(d.edid.raw);
        edid_pick_supported_mode(d.edid, &mode_w, &mode_h);
    }
    if (!r300_hw_set_mode(&d.base, mode_w, mode_h, 32u)) return nullptr;
    return &d.base;
}

} // namespace fb
