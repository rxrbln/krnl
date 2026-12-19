// intel-i915: probe and core glue
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "i915_internal.h"

namespace fb::i915 {


uintptr_t i915_dma_va_base() {
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
    return driver_fixed_va(0x0000001000200000ULL);
#elif defined(__i386__)
    return driver_fixed_va(0x20040000U);
#else
    return driver_fixed_va(0x10200000U);
#endif
}

I915Dev g_i915{};

void i915_invalidate_cache(I915Dev* d) {
    d->cache_valid    = false;
    d->pipe_valid     = false;
    d->last_ps_key    = 0xFFFFFFFFu;
    d->last_dst_off   = 0xFFFFFFFFu;
    d->last_pitch     = 0xFFFFFFFFu;
    d->last_z_off     = 0xFFFFFFFFu;
    d->last_fog_rgb   = 0xFFFFFFFFu;
    d->last_sc_xy     = 0xFFFFFFFFu;
    d->last_sc_wh     = 0xFFFFFFFFu;
    d->last_tex0_off  = 0xFFFFFFFFu;
    d->last_tex0_w    = 0u;
    d->last_tex0_h    = 0u;
    d->last_tex1_off  = 0xFFFFFFFFu;
    d->last_tex1_w    = 0u;
    d->last_tex1_h    = 0u;
    d->last_tex_flags = 0xFFFFFFFFu;
}

bool i915_probe_edid_gpio(uintptr_t mmio, uintptr_t gpio_reg, EdidModeInfo* out) {
    return intel_disp::probe_edid_gpio(mmio, gpio_reg, out);
}

// --- Dynamic GTT PTE Inspection & Mapping Helpers ---
[[maybe_unused]] bool i915_gtt_map_page(I915Dev* d, uint32_t page_idx, uint64_t phys_addr, bool valid) {
    if (!d || d->gtt_va == 0 || page_idx >= d->gtt_max_entries) return false;
    uint32_t pte = static_cast<uint32_t>(phys_addr & 0xFFFFF000ULL);
    if (is_g33_or_pnv(d->gen)) {
        pte |= static_cast<uint32_t>((phys_addr >> 28) & 0xFF0ULL);
    }
    if (valid) pte |= kGttPteValid;
    mmio_w32(d->gtt_va, static_cast<uintptr_t>(page_idx) * 4u, pte);
    (void)mmio_r32(d->gtt_va, static_cast<uintptr_t>(page_idx) * 4u);
    i915_mb();
    return true;
}

uint32_t i915_gtt_count_valid_pages(const I915Dev* d, uint32_t max_pages) {
    if (!d || !d->gtt_enabled) return 0u;
    return intel_disp::count_valid_gtt_pages(d->gtt_va, d->gtt_max_entries, max_pages);
}

// --- Primary Ring Buffer (PRB0) Management ---
void i915_ring_reset(I915Dev* d) {
    if (!d->dma_va || !d->ring_va) return;
    const uintptr_t mmio = d->mmio;
    ++d->ring_reset_count;

    // Request ring stop via masked MI_MODE write
    w32(mmio, kRegMiMode, kMiModeMaskStopRing | kMiModeStopRing);
    for (uint32_t i = 0; i < 100000u; ++i) {
        if ((r32(mmio, kRegMiMode) & kMiModeIdle) != 0u) break;
    }

    // Disable PRB0, zero ring memory, reprogram HEAD/TAIL/START/CTL, and resume
    w32(mmio, kRegPrb0Ctl, 0u);
    w32(mmio, kRegPrb0Head, 0u);
    w32(mmio, kRegPrb0Tail, 0u);
    auto* rb = reinterpret_cast<volatile uint32_t*>(d->ring_va);
    for (uint32_t i = 0; i < kRingDwords; ++i) rb[i] = 0u;
    i915_mb();

    w32(mmio, kRegHwsPga, d->hws_addr);
    w32(mmio, kRegPrb0Start, d->ring_gtt_off & ~0xFFFu);
    w32(mmio, kRegPrb0Head, 0u);
    w32(mmio, kRegPrb0Tail, 0u);
    // PRB0_CTL: bits 20:12 = (ring_pages - 1) << 12 = (8 - 1) << 12 = 0x7000, bit 0 = RING_VALID
    w32(mmio, kRegPrb0Ctl, ((kRingBytes - 4096u) & 0x001FF000u) | kPrb0CtlValid);
    w32(mmio, kRegMiMode, kMiModeMaskStopRing); // Clear STOP_RING

    d->ring_tail = 0u;
    d->last_engine = 0u;
    i915_invalidate_cache(d);
    if (d->irq_claimed) {
        w32(mmio, kRegIir, kIrqUserInterrupt);
        w32(mmio, kRegHwstam, ~kIrqUserInterrupt);
        w32(mmio, kRegImr, ~kIrqUserInterrupt);
        w32(mmio, kRegIer, kIrqUserInterrupt);
    }
}

// The page at gtt_off of the aperture is for the chips that want the status page there
void i915_place_status_page(I915Dev* d, uintptr_t aperture_va, uint32_t gtt_off) {
    const bool gtt = is_g33_or_pnv(d->gen);
    d->hws_va = gtt ? aperture_va + gtt_off : d->dma_va + kHwsOffset;
    d->hws_addr = (gtt ? gtt_off : d->dma_pa + kHwsOffset) & ~0xFFFu;
}

bool i915_ring_init(I915Dev* d) {
    if (!d->dma_va || !d->dma_pa || !d->ring_va || !d->hws_va) return false;
    auto* z = reinterpret_cast<uint8_t*>(d->dma_va);
    for (uint32_t i = 0; i < kDmaTotalBytes; ++i) z[i] = 0u;
    auto* rb = reinterpret_cast<volatile uint32_t*>(d->ring_va);
    for (uint32_t i = 0; i < kRingDwords; ++i) rb[i] = 0u;
    auto* hws = reinterpret_cast<volatile uint32_t*>(d->hws_va);
    for (uint32_t i = 0; i < kHwsBytes / 4u; ++i) hws[i] = 0u;
    i915_mb();

    const uintptr_t mmio = d->mmio;
    w32(mmio, kRegPrb0Ctl, 0u);
    w32(mmio, kRegPrb0Head, 0u);
    w32(mmio, kRegPrb0Tail, 0u);
    w32(mmio, kRegHwsPga, d->hws_addr);
    w32(mmio, kRegPrb0Start, d->ring_gtt_off & ~0xFFFu);
    w32(mmio, kRegPrb0Ctl, ((kRingBytes - 4096u) & 0x001FF000u) | kPrb0CtlValid);
    w32(mmio, kRegMiMode, kMiModeMaskStopRing); // Ensure ring is running

    if (d->irq_claimed) {
        w32(mmio, kRegIir, 0xFFFFFFFFu);
        w32(mmio, kRegHwstam, ~kIrqUserInterrupt);
        w32(mmio, kRegImr, ~kIrqUserInterrupt);
        w32(mmio, kRegIer, kIrqUserInterrupt);
    } else {
        w32(mmio, kRegImr, 0xFFFFFFFFu);
        w32(mmio, kRegIer, 0u);
    }

    d->ring_tail = 0u;
    d->fence_seq = 0u;
    d->last_engine = 0u;
    i915_invalidate_cache(d);
    d->ring_ready = true;
    return true;
}

bool i915_ring_wait_space(I915Dev* d, uint32_t need_dwords) {
    if (!d->ring_ready) return false;
    const uint32_t need_bytes = (need_dwords << 2) + 64u;
    if (need_bytes >= kRingBytes) return false;

    const uintptr_t mmio = d->mmio;
    for (uint32_t spin = 0; spin < 400000u; ++spin) {
        const uint32_t head = r32(mmio, kRegPrb0Head) & kRingMask;
        const uint32_t free_bytes = (head > d->ring_tail)
            ? (head - d->ring_tail)
            : (kRingBytes - d->ring_tail + head);
        if (free_bytes >= need_bytes) return true;
    }
    // Ring stalled: soft-reset to recover cleanly instead of wedging.
    i915_ring_reset(d);
    return true;
}

void i915_ring_commit(I915Dev* d) {
    if (!d->ring_ready) return;
    // PRB0_TAIL must be QWORD (8-byte) aligned.
    if ((d->ring_tail & 7u) != 0u) {
        i915_ring_emit(d, kMiNoop);
    }
    i915_mb();
    w32(d->mmio, kRegPrb0Tail, d->ring_tail & kRingMask);
}

void i915_wait_idle(FbDev* self) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (!d->ring_ready) return;

    const uint32_t target_seq = ++d->fence_seq;
    if (target_seq == 0u) d->fence_seq = 1u;
    const uint32_t seq = d->fence_seq;

    if (!i915_ring_wait_space(d, 8u)) return;
    i915_ring_emit(d, kMiFlush);
    i915_ring_emit(d, kMiStoreDataIndex);
    i915_ring_emit(d, kHwsFenceIdx << 2);
    i915_ring_emit(d, seq);
    if (d->irq_claimed) {
        i915_ring_emit(d, kMiUserInterrupt);
    }
    i915_ring_commit(d);
    d->last_engine = 0u;

    auto* hws = reinterpret_cast<volatile uint32_t*>(d->hws_va);
    const uintptr_t mmio = d->mmio;

    // Fast micro-poll first (wait for HWS fence retirement, not just ring fetch)
    const uint32_t fast_spins = (d->irq_claimed && d->ring) ? 256u : 400000u;
    for (uint32_t spin = 0; spin < fast_spins; ++spin) {
        i915_mb();
        const uint32_t hws_seq = abi::le32_to_cpu(hws[kHwsFenceIdx]);
        if (static_cast<int32_t>(hws_seq - seq) >= 0) {
            if (d->irq_claimed) {
                const uint32_t iir = r32(mmio, kRegIir);
                if (iir & kIrqUserInterrupt) w32(mmio, kRegIir, kIrqUserInterrupt);
            }
            return;
        }
    }

    // IRQ-assisted wait
    if (d->irq_claimed && d->ring) {
        for (uint32_t tries = 0; tries < 20u; ++tries) {
            (void)usr::ring_call(*d->ring, usr::make_sqe(abi::OpCode::kIrqWait, d->irq, 0, 0, 50u, 134));
            const uint32_t iir = r32(mmio, kRegIir);
            if (iir & kIrqUserInterrupt) w32(mmio, kRegIir, kIrqUserInterrupt);
            i915_mb();
            const uint32_t hws_seq = abi::le32_to_cpu(hws[kHwsFenceIdx]);
            if (static_cast<int32_t>(hws_seq - seq) >= 0) return;
        }
    }

    // Fallback poll before soft reset
    for (uint32_t spin = 0; spin < 200000u; ++spin) {
        i915_mb();
        const uint32_t hws_seq = abi::le32_to_cpu(hws[kHwsFenceIdx]);
        if (static_cast<int32_t>(hws_seq - seq) >= 0) return;
    }

    i915_ring_reset(d);
}

// --- KMS Display Modesetting, Page Flip & VBLANK ---
bool i915_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    auto* d = reinterpret_cast<I915Dev*>(self);
    if (d->ring_ready && d->last_engine != 0u && i915_ring_wait_space(d, 4u)) {
        i915_ring_emit(d, kMiFlush);
        i915_ring_commit(d);
        d->last_engine = 0u;
    }
    d->scanout_vram_off = intel_disp::set_plane_scanout(d->mmio, Pipe::kA, vram_off, vsync, is_g33_or_pnv(d->gen));
    return true;
}

} // namespace fb::i915

namespace fb {
using namespace i915;

FbDev* probe_intel_i915_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    // BAR0 = MMADR (MMIO, plus the GTT on G33/Pineview), BAR2 = GMADR graphics aperture.
    if (abi::pci_bar_va(pinfo, 0) == 0 || abi::pci_bar_va(pinfo, 2) == 0) return nullptr;

    I915Dev& d = g_i915;
    d = I915Dev{};
    d.mmio = abi::pci_bar_va(pinfo, 0);
    d.ring = &ring;
    d.device_id = pinfo.device;
    d.irq = pinfo.irq;

    const char* name = i915_chip_name(pinfo.device, &d.gen);

    // Mapped linear GMADR graphics aperture (up to 32 MiB mapped by kernel).
    // Reserve top 52 KiB: 16 KiB HW cursor at the end, 32 KiB PRB0 ring and 4 KiB status page (G33, Pineview) below it.
    constexpr size_t kDefaultVramBytes = 32u * 1024u * 1024u;
    constexpr size_t kCursorReserveBytes = 16384u;
    constexpr size_t kTailReserveBytes = kHwsBytes + kRingBytes + kCursorReserveBytes;

    // Verify GTT enable status via PGETBL_CTL and clamp usable VRAM if readable GTT has <32 MiB valid.
    d.gtt_enabled = (r32(d.mmio, kRegPgetblCtl) & kPgetblEnabled) != 0u;
    if (is_g33_or_pnv(d.gen)) {
        const uintptr_t mapped_bar0 = static_cast<uintptr_t>(pinfo.bar[0].map_size);
        if (mapped_bar0 > kGttMmioOffG33) {
            d.gtt_va = d.mmio + kGttMmioOffG33;
            d.gtt_max_entries = static_cast<uint32_t>((mapped_bar0 - kGttMmioOffG33) / 4u);
        }
    }
    size_t total_vram_bytes = kDefaultVramBytes;
    if (pinfo.bar[2].map_size < total_vram_bytes) total_vram_bytes = static_cast<size_t>(pinfo.bar[2].map_size);
    if (total_vram_bytes <= kTailReserveBytes) return nullptr;
    if (d.gtt_enabled && d.gtt_va != 0) {
        const uint32_t max_pages = static_cast<uint32_t>(kDefaultVramBytes / 4096u);
        d.gtt_valid_pages = i915_gtt_count_valid_pages(&d, max_pages);
        if (d.gtt_valid_pages > 0u) {
            const size_t gtt_bytes = static_cast<size_t>(d.gtt_valid_pages) * 4096u;
            if (gtt_bytes < total_vram_bytes && gtt_bytes > kTailReserveBytes) {
                total_vram_bytes = gtt_bytes;
            }
        }
    }

    // Record BIOS-active LVDS / SDVO / HDMI outputs.
    d.lvds_active  = (r32(d.mmio, kRegLvds) & kLvdsPortEn) != 0u;
    d.sdvob_active = (r32(d.mmio, kRegSdvob) & (kSdvoEnable | kSdvoDetected)) != 0u;
    d.sdvoc_active = (r32(d.mmio, kRegSdvoc) & (kSdvoEnable | kSdvoDetected)) != 0u;

    d.base.name        = name;
    d.base.hw_present  = true;
    d.base.hw_2d_accel = true;
    d.base.hw_3d_accel = true;
    d.base.hw_warp1    = true;
    d.base.hw_dual_tex = true;
    d.base.hw_tex16    = true;
    d.base.hw_stencil  = true;
    d.base.hw_cursor   = true;
    d.base.pixels      = reinterpret_cast<volatile uint32_t*>(abi::pci_bar_va(pinfo, 2));
    d.cursor_vram_off  = static_cast<uint32_t>(total_vram_bytes - kCursorReserveBytes);
    d.ring_gtt_off     = static_cast<uint32_t>(total_vram_bytes - kCursorReserveBytes - kRingBytes);
    d.ring_va          = abi::pci_bar_va(pinfo, 2) + d.ring_gtt_off;
    d.base.vram_bytes  = total_vram_bytes - kTailReserveBytes;

    d.base.hw_fill_rect            = i915_hw_fill_rect;
    d.base.hw_blit_2d              = i915_hw_blit_2d;
    d.base.hw_blit_mono1bpp        = i915_hw_blit_mono1bpp;
    d.base.hw_set_mode             = i915_hw_set_mode;
    d.base.hw_set_scanout          = i915_hw_set_scanout;
    d.base.hw_wait_idle            = i915_wait_idle;
    d.base.hw_clear_z16            = i915_hw_clear_z16;
    d.base.hw_clear_z24s8          = i915_hw_clear_z24s8;
    d.base.hw_draw_gouraud_tri     = i915_hw_draw_gouraud_tri;
    d.base.hw_draw_tex_tri         = i915_hw_draw_tex_tri;
    d.base.hw_draw_tex_tris        = i915_hw_draw_tex_tris;
    d.base.hw_draw_dual_tex_tris   = i915_hw_draw_dual_tex_tris;
    d.base.hw_draw_tex_tris_f      = i915_hw_draw_tex_tris_f;
    d.base.hw_draw_dual_tex_tris_f = i915_hw_draw_dual_tex_tris_f;
    d.base.hw_upload_tex           = i915_hw_upload_tex;
    d.base.hw_set_3d_state         = i915_hw_set_3d_state;
    d.base.hw_set_alpha_func       = i915_hw_set_alpha_func;
    d.base.hw_set_fog              = i915_hw_set_fog;
    d.base.hw_set_stencil          = i915_hw_set_stencil;
    d.base.hw_set_z_format         = i915_hw_set_z_format;
    d.base.hw_set_tex_meta         = i915_hw_set_tex_meta;
    d.base.hw_create_shader        = i915_hw_create_shader;
    d.base.hw_bind_shader          = i915_hw_bind_shader;
    d.base.hw_cursor_set           = i915_hw_cursor_set;
    d.base.hw_cursor_move          = i915_hw_cursor_move;
    i915_init_pipe(d.base);

    // Claim PCI IRQ line for MI_USER_INTERRUPT fence wakeups (safe poll fallback if unavailable).
    if (pinfo.irq != 0u) {
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, pinfo.irq, 0, 0, 0, 133)) == 0) {
            d.irq_claimed = true;
        }
    }

    // Allocate 64 KiB contiguous <4 GiB DMA memory (32 KiB PRB0 ring + 4 KiB HWS + scratch + 16 KiB cursor).
    uint64_t dma_pa = 0;
    abi::Sqe dma_sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, i915_dma_va_base(), kDmaTotalBytes, 0, 132);
    dma_sqe.aux[0] = reinterpret_cast<uintptr_t>(&dma_pa);
    if (usr::ring_call(ring, dma_sqe) == 0 && dma_pa != 0 && dma_pa + kDmaTotalBytes <= 0x100000000ULL) {
        d.dma_va = i915_dma_va_base();
        d.dma_pa = static_cast<uint32_t>(dma_pa);
        i915_place_status_page(&d, abi::pci_bar_va(pinfo, 2), static_cast<uint32_t>(d.base.vram_bytes));
        (void)i915_ring_init(&d);
    }

    // Adopt firmware/bootloader 32bpp VBE/GOP mode if already active; otherwise natively modeset 1024x768x32.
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

    // Probe monitor EDID over I2C DDC (GPIOA CRT / GPIOB LVDS/DVI) and pick initial mode.
    static EdidModeInfo s_i915_edid{};
    s_i915_edid = EdidModeInfo{};
    const bool got_edid = d.lvds_active
        ? (i915_probe_edid_gpio(d.mmio, kRegGpioB, &s_i915_edid) || i915_probe_edid_gpio(d.mmio, kRegGpioA, &s_i915_edid))
        : (i915_probe_edid_gpio(d.mmio, kRegGpioA, &s_i915_edid) || i915_probe_edid_gpio(d.mmio, kRegGpioB, &s_i915_edid));
    uint32_t init_w = 1024u, init_h = 768u;
    if (got_edid) {
        d.base.edid_data = s_i915_edid.raw;
        d.base.edid_len  = sizeof(s_i915_edid.raw);
        edid_pick_supported_mode(s_i915_edid, &init_w, &init_h);
    }
    if (!i915_hw_set_mode(&d.base, init_w, init_h, 32u)) {
        if ((init_w != 1024u || init_h != 768u) &&
            i915_hw_set_mode(&d.base, 1024u, 768u, 32u)) {
            return &d.base;
        }
        return nullptr;
    }
    return &d.base;
}

} // namespace fb
