// intel-poulsbo: probe and core glue
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "poulsbo_internal.h"

namespace fb::poulsbo {


PoulsboDev g_psb{};

// --- Platform Callbacks for Reusable pvr::sgx::Device ---
uint64_t psb_sgx_now_us(void* ctx) {
    auto* d = reinterpret_cast<PoulsboDev*>(ctx);
    return (d && d->ring) ? usr::clock_us(*d->ring) : 0ULL;
}

void psb_sgx_delay_us(void* ctx, uint32_t us) {
    auto* d = reinterpret_cast<PoulsboDev*>(ctx);
    if (d && d->ring && us >= 1000u) {
        usr::sleep_ms(*d->ring, us / 1000u);
        return;
    }
    spin_delay(us * 64u);
}

bool psb_sgx_dma_alloc_page(void* ctx, uint32_t& out_pa, uintptr_t& out_va) {
    auto* d = reinterpret_cast<PoulsboDev*>(ctx);
    if (!d || !d->ring) return false;
    uint64_t pa = 0;
    uint64_t va = 0;
    abi::Sqe sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, pvr::sgx::kMmuPageBytes, 0, 141);
    sqe.aux[0] = reinterpret_cast<uintptr_t>(&pa);
    sqe.aux[1] = reinterpret_cast<uintptr_t>(&va);
    sqe.aux[2] = uint64_t{1} << 32; // < 4 GiB physical address for 32-bit SGX MMU
    if (usr::ring_call(*d->ring, sqe) != 0 || pa == 0 || va == 0 ||
        pa + pvr::sgx::kMmuPageBytes > 0x100000000ULL) {
        return false;
    }
    out_pa = static_cast<uint32_t>(pa);
    out_va = static_cast<uintptr_t>(va);
    return true;
}

void psb_sgx_dma_free_page(void* ctx, uintptr_t va) {
    auto* d = reinterpret_cast<PoulsboDev*>(ctx);
    if (!d || !d->ring || va == 0) return;
    (void)usr::ring_call(*d->ring, usr::make_sqe(abi::OpCode::kUnmap, 0, va, pvr::sgx::kMmuPageBytes, 0, 142));
}

bool psb_sgx_dma_alloc_buf(void* ctx, uint32_t pages, uint32_t* out_pas,
                           uintptr_t& out_va, uint32_t& out_handle, bool want_wc) {
    auto* d = reinterpret_cast<PoulsboDev*>(ctx);
    if (!d || !d->ring || pages == 0u || !out_pas) return false;
    abi::IoRing& ring = *d->ring;
    const uint64_t bytes = uint64_t{pages} * pvr::sgx::kMmuPageBytes;
    if (bytes > 0xFFFFFFFFULL) return false;

    abi::Sqe create = usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, static_cast<uint32_t>(bytes), abi::kShmDmaPages, 143);
    create.aux[2] = uint64_t{1} << 32; // every page < 4 GiB for 32-bit SGX MMU
    const int32_t id = usr::ring_call(ring, create);
    if (id <= 0) return false;

    const uint32_t map_flags = want_wc ? abi::kMapWc : 0u;
    const uintptr_t va = usr::shm_map(ring, static_cast<uint32_t>(id), static_cast<uint32_t>(bytes), map_flags);
    if (va == 0) {
        usr::shm_unmap(ring, static_cast<uint32_t>(id));
        return false;
    }

    uint64_t pas[abi::kDmaAllocMaxPages]{};
    uint32_t done = 0u;
    while (done < pages) {
        uint32_t batch = pages - done;
        if (batch > abi::kDmaAllocMaxPages) batch = abi::kDmaAllocMaxPages;
        abi::Sqe pin = usr::make_sqe(abi::OpCode::kDmaAlloc, static_cast<uint32_t>(id), 0,
                                     batch * pvr::sgx::kMmuPageBytes, abi::kDmaShmPages, 144);
        pin.offset = uint64_t{done} * pvr::sgx::kMmuPageBytes;
        pin.aux[0] = reinterpret_cast<uintptr_t>(pas);
        pin.aux[2] = uint64_t{1} << 32;
        if (usr::ring_call(ring, pin) != 0) {
            usr::shm_unmap(ring, static_cast<uint32_t>(id));
            return false;
        }
        for (uint32_t i = 0; i < batch; ++i) {
            if (pas[i] == 0 || pas[i] + pvr::sgx::kMmuPageBytes > 0x100000000ULL) {
                usr::shm_unmap(ring, static_cast<uint32_t>(id));
                return false;
            }
            out_pas[done + i] = static_cast<uint32_t>(pas[i]);
        }
        done += batch;
    }

    out_va = va;
    out_handle = static_cast<uint32_t>(id);
    return true;
}

void psb_sgx_dma_free_buf(void* ctx, uint32_t handle, uintptr_t /*va*/, uint32_t /*pages*/) {
    auto* d = reinterpret_cast<PoulsboDev*>(ctx);
    if (!d || !d->ring || handle == 0) return;
    usr::shm_unmap(*d->ring, handle);
}

void psb_sgx_cache_flush(void*, const void* addr, size_t bytes) {
    if (!addr || bytes == 0u) return;
#if defined(__i386__) || defined(__x86_64__)
    const uintptr_t start = reinterpret_cast<uintptr_t>(addr) & ~static_cast<uintptr_t>(63u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(addr) + bytes;
    for (uintptr_t p = start; p < end; p += 64u) {
        asm volatile("clflush (%0)" :: "r"(p) : "memory");
    }
    asm volatile("mfence" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}

// --- Display / KMS Hooks ---
void psb_wait_idle(FbDev* self) {
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    (void)d->sgx_pipe.wait_idle();
    if (d->sgx.twod_ready()) {
        (void)d->sgx.twod_wait_idle();
    }
}

} // namespace fb::poulsbo

namespace fb {
using namespace poulsbo;

FbDev* probe_intel_poulsbo_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo) {
    // BAR0 = 512 KiB MMIO (VDC + SGX at +0x40000), BAR2 = 256 MiB GTT aperture, BAR3 = 256 KiB GTT PTE table.
    const uintptr_t mmio_va = abi::pci_bar_va(pinfo, 0);
    const uintptr_t aper_va = abi::pci_bar_va(pinfo, 2);
    if (mmio_va == 0 || aper_va == 0) return nullptr;

    PoulsboDev& d = g_psb;
    d = PoulsboDev{};
    d.mmio      = mmio_va;
    d.mmio_size = static_cast<size_t>(pinfo.bar[0].map_size);
    d.ring      = &ring;
    d.device_id = pinfo.device;

    // Inspect GTT PTE table via BAR3.
    d.gtt_enabled = (disp_r32(d.mmio, kRegPgetblCtl) & kPgetblEnabled) != 0u;
    const uintptr_t gtt_va = abi::pci_bar_va(pinfo, 3);
    if (gtt_va != 0 && pinfo.bar[3].map_size >= 4096u) {
        d.gtt_va          = gtt_va;
        d.gtt_max_entries = static_cast<uint32_t>(pinfo.bar[3].map_size / 4u);
    }

    size_t vram_bytes = static_cast<size_t>(pinfo.bar[2].map_size);
    if (vram_bytes > kPsbMaxVramBytes) vram_bytes = kPsbMaxVramBytes;
    if (d.gtt_enabled && d.gtt_va != 0) {
        const uint32_t max_pages = static_cast<uint32_t>(vram_bytes >> 12);
        d.gtt_valid_pages  = intel_disp::count_valid_gtt_pages(d.gtt_va, d.gtt_max_entries, max_pages);
        d.gtt_stolen_pages = d.gtt_valid_pages;

        // Expand GTT VRAM up to min(BAR2, 32 MiB) so fullscreen double/triple-buffered BOs fit in VRAM
        // for zero-copy CRTC page flips (and 1:1 SGX MMU direct-to-VRAM rendering).
        uint32_t target_pages = kPsbTargetVramBytes >> 12;
        if (target_pages > max_pages) target_pages = max_pages;
        if (target_pages > d.gtt_max_entries) target_pages = d.gtt_max_entries;
        uint32_t pas[kPsbGttChunkPages]{};
        uint32_t chunk_max = kPsbGttChunkPages;
        while (d.gtt_valid_pages < target_pages && d.gtt_extra_count < kPsbMaxGttChunks && chunk_max >= 16u) {
            uint32_t want = target_pages - d.gtt_valid_pages;
            if (want > chunk_max) want = chunk_max;
            uintptr_t va = 0u;
            uint32_t handle = 0u;
            if (!psb_sgx_dma_alloc_buf(&d, want, pas, va, handle, true)) {
                chunk_max >>= 1;
                continue;
            }
            for (uint32_t i = 0u; i < want; ++i) {
                mmio_w32(d.gtt_va, static_cast<uintptr_t>(d.gtt_valid_pages) * 4u,
                         (pas[i] & 0xFFFFF000u) | kGttPteValid);
                ++d.gtt_valid_pages;
            }
            d.gtt_extra_handles[d.gtt_extra_count++] = handle;
        }
        if (d.gtt_valid_pages > d.gtt_stolen_pages) {
            (void)mmio_r32(d.gtt_va, static_cast<uintptr_t>(d.gtt_valid_pages - 1u) * 4u);
            usr::KlogLine(ring)
                .s("[poulsbo] expanded GTT VRAM: stolen=").u(d.gtt_stolen_pages)
                .s(" total=").u(d.gtt_valid_pages)
                .s(" pages (").u((d.gtt_valid_pages * 4u) >> 10).s(" MiB)");
        }
        if (d.gtt_valid_pages > 0u) {
            const size_t gtt_bytes = static_cast<size_t>(d.gtt_valid_pages) * 4096u;
            if (gtt_bytes < vram_bytes) vram_bytes = gtt_bytes;
        }
    }
    if (vram_bytes < 64u * 1024u) return nullptr;

    // Detect active outputs and active pipe (Sony VAIO P uses Pipe B for 1600x768 LVDS).
    const uint32_t lvds  = disp_r32(d.mmio, kRegLvds);
    const uint32_t sdvob = disp_r32(d.mmio, kRegSdvob);
    d.lvds_active  = (lvds & kLvdsPortEn) != 0u;
    d.sdvob_active = (sdvob & (kSdvoEnable | kSdvoDetected)) != 0u;

    const ActivePipeInfo pipe_b = intel_disp::read_active_pipe(d.mmio, Pipe::kB);
    const ActivePipeInfo pipe_a = intel_disp::read_active_pipe(d.mmio, Pipe::kA);
    if (d.lvds_active && (lvds & kLvdsPipeBSel) != 0u && pipe_b.enabled) {
        d.active_pipe = Pipe::kB;
    } else if (pipe_b.enabled && pipe_b.plane_enabled) {
        d.active_pipe = Pipe::kB;
    } else if (pipe_a.enabled && pipe_a.plane_enabled) {
        d.active_pipe = Pipe::kA;
    } else {
        d.active_pipe = d.lvds_active ? Pipe::kB : Pipe::kA;
    }

    d.base.name           = "intel-poulsbo";
    d.base.hw_present     = true;
    d.base.hw_info        = "poulsbo-disp";
    d.base.pixels         = reinterpret_cast<volatile uint32_t*>(aper_va);
    d.base.vram_bytes     = vram_bytes;
    d.base.hw_set_mode    = psb_hw_set_mode;
    d.base.hw_set_scanout = psb_hw_set_scanout;
    d.base.hw_wait_idle   = psb_wait_idle;
    d.base.hw_flush       = psb_flush;
    d.base.hw_stop        = psb_stop;
    d.base.hw_status      = psb_hw_status;

    // Allocate 16 KiB physically contiguous <4 GiB DMA memory for 64x64 ARGB8888 hardware cursor.
    {
        uint64_t cur_pa = 0;
        uint64_t cur_va = 0;
        abi::Sqe sqe = usr::make_sqe(abi::OpCode::kDmaAlloc, 0, 0, kPsbCursorBytes, 0, 140);
        sqe.aux[0] = reinterpret_cast<uintptr_t>(&cur_pa);
        sqe.aux[1] = reinterpret_cast<uintptr_t>(&cur_va);
        sqe.aux[2] = uint64_t{1} << 32;
        if (usr::ring_call(ring, sqe) == 0 && cur_pa != 0 && cur_va != 0 &&
            cur_pa + kPsbCursorBytes <= 0x100000000ULL) {
            d.cursor_va           = static_cast<uintptr_t>(cur_va);
            d.cursor_pa           = static_cast<uint32_t>(cur_pa);
            d.base.hw_cursor      = true;
            d.base.hw_cursor_set  = psb_hw_cursor_set;
            d.base.hw_cursor_move = psb_hw_cursor_move;
        }
    }

    // Bring up PowerVR SGX535 core (safe fallback to display-only if init fails).
    psb_init_sgx(d);

    // 1. Adopt firmware/bootloader 32bpp VBE/GOP mode if provided.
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
        d.native_w      = binfo.width;
        d.native_h      = binfo.height;
        d.native_pitch  = binfo.pitch;
        usr::KlogLine(ring)
            .s("[poulsbo] adopted boot FB ")
            .u(binfo.width).s("x").u(binfo.height)
            .s(" pitch=").u(binfo.pitch)
            .s(" pipe=").s(d.active_pipe == Pipe::kB ? "B" : "A");
        return &d.base;
    }

    // 2. Adopt live BIOS hardware pipe mode (e.g., 1600x768 LVDS on Pipe B on Sony VAIO P).
    // Even when booting in VGA text mode, BIOS has already programmed the exact LVDS DPLL and
    // panel timings in HTOTAL/VTOTAL — preserve them instead of clobbering DPLL with CRT timings.
    const ActivePipeInfo& active = (d.active_pipe == Pipe::kB) ? pipe_b : pipe_a;
    if (active.enabled) {
        if (active.plane_enabled &&
            active.width > 0u && active.height > 0u && active.stride >= active.width * 4u &&
            active.bpp == 32u) {
            const size_t fb_bytes = static_cast<size_t>(active.stride) * active.height;
            if (active.surf_off + fb_bytes <= d.base.vram_bytes) {
                d.base.width        = active.width;
                d.base.height       = active.height;
                d.base.pitch        = active.stride;
                d.base.bpp          = 32u;
                d.base.fb_bytes     = fb_bytes;
                d.native_w          = active.width;
                d.native_h          = active.height;
                d.native_pitch      = active.stride;
                d.scanout_vram_off  = active.surf_off;
                usr::KlogLine(ring)
                    .s("[poulsbo] adopted live pipe ")
                    .s(d.active_pipe == Pipe::kB ? "B" : "A")
                    .s(" mode ").u(active.width).s("x").u(active.height)
                    .s(" stride=").u(active.stride);
                return &d.base;
            }
        } else if (d.lvds_active) {
            const Pipe pipe = d.active_pipe;
            const uint32_t htotal = disp_r32(d.mmio, htotal_reg(pipe));
            const uint32_t vtotal = disp_r32(d.mmio, vtotal_reg(pipe));
            const uint32_t dpll   = disp_r32(d.mmio, dpll_reg(pipe));
            const uint32_t fp0    = disp_r32(d.mmio, fp0_reg(pipe));
            const uint32_t pfit   = disp_r32(d.mmio, kRegPfitCtrl);
            const uint32_t ppst   = disp_r32(d.mmio, kRegPpStatus);
            const uint32_t panel_w = (htotal & 0xFFFu) + 1u;
            const uint32_t panel_h = (vtotal & 0xFFFu) + 1u;
            const uint32_t pitch_bytes = ((panel_w + 15u) & ~15u) * 4u;
            const size_t fb_bytes = static_cast<size_t>(pitch_bytes) * panel_h;
            usr::KlogLine(ring)
                .s("[poulsbo] bios pipe=").s(pipe == Pipe::kB ? "B" : "A")
                .s(" dpll=0x").x(dpll, 8).s(" fp0=0x").x(fp0, 8)
                .s(" lvds=0x").x(lvds, 8).s(" pfit=0x").x(pfit, 8)
                .s(" pp=0x").x(ppst, 8)
                .s(" htot=0x").x(htotal, 8).s(" vtot=0x").x(vtotal, 8);
            if (panel_w >= 320u && panel_w <= 4096u && panel_h >= 200u && panel_h <= 2160u &&
                fb_bytes <= d.base.vram_bytes) {
                // Transition cleanly from BIOS VGA text mode to native LVDS Pipe B scanout:
                // stop VGA + plane + pipe, clear panel fitter, set DPLL_VGA_MODE_DIS, re-enable pipe + plane.
                disp_w32(d.mmio, kRegVgaCntrl, kVgaDispDisable);
                disp_w32(d.mmio, dsp_cntr_reg(pipe), 0u);
                disp_w32(d.mmio, dsp_addr_reg(pipe), 0u);
                intel_disp::wait_vblank(d.mmio, pipe);
                disp_w32(d.mmio, pipe_conf_reg(pipe), 0u);
                for (uint32_t i = 0; i < 50000u; ++i) {
                    if ((disp_r32(d.mmio, pipe_conf_reg(pipe)) & kPipeConfState) == 0u) break;
                }
                if (pipe == Pipe::kB) disp_w32(d.mmio, kRegPfitCtrl, 0u);
                if ((dpll & kDpllVgaModeDis) == 0u) {
                    const uint32_t new_dpll = dpll | kDpllVgaModeDis | kDpllVcoEnable;
                    disp_w32(d.mmio, fp0_reg(pipe), fp0);
                    disp_w32(d.mmio, dpll_reg(pipe), new_dpll);
                    (void)disp_r32(d.mmio, dpll_reg(pipe));
                    spin_delay(40000u);
                    disp_w32(d.mmio, dpll_reg(pipe), new_dpll);
                    (void)disp_r32(d.mmio, dpll_reg(pipe));
                    spin_delay(20000u);
                }
                disp_w32(d.mmio, pipe_src_reg(pipe), ((panel_w - 1u) << 16) | (panel_h - 1u));
                disp_w32(d.mmio, dsp_size_reg(pipe), ((panel_h - 1u) << 16) | (panel_w - 1u));
                disp_w32(d.mmio, dsp_pos_reg(pipe), 0u);
                disp_w32(d.mmio, dsp_stride_reg(pipe), pitch_bytes);
                disp_w32(d.mmio, pipe_conf_reg(pipe), kPipeConfEnable);
                (void)disp_r32(d.mmio, pipe_conf_reg(pipe));
                intel_disp::program_linear_palette(d.mmio, pipe);
                intel_disp::wait_vblank(d.mmio, pipe);
                uint32_t dspcntr = kDspPlaneEnable | kDspPlaneGammaEn | kDspPlaneBgrx888;
                if (pipe == Pipe::kB) dspcntr |= kDspPlanePipeBSel;
                disp_w32(d.mmio, dsp_cntr_reg(pipe), dspcntr);
                disp_w32(d.mmio, dsp_addr_reg(pipe), 0u);
                (void)disp_r32(d.mmio, dsp_addr_reg(pipe));
                intel_disp::wait_vblank(d.mmio, pipe);

                d.base.width        = panel_w;
                d.base.height       = panel_h;
                d.base.pitch        = pitch_bytes;
                d.base.bpp          = 32u;
                d.base.fb_bytes     = fb_bytes;
                d.native_w          = panel_w;
                d.native_h          = panel_h;
                d.native_pitch      = pitch_bytes;
                d.scanout_vram_off  = 0u;
                usr::KlogLine(ring)
                    .s("[poulsbo] adopted BIOS LVDS pipe ")
                    .s(pipe == Pipe::kB ? "B" : "A")
                    .s(" panel ").u(panel_w).s("x").u(panel_h)
                    .s(" stride=").u(pitch_bytes);
                return &d.base;
            }
        }
    }

    // 3. Otherwise probe EDID over GPIO DDC and modeset via shared Intel display helpers.
    static EdidModeInfo s_psb_edid{};
    s_psb_edid = EdidModeInfo{};
    const bool got_edid = d.lvds_active
        ? (intel_disp::probe_edid_gpio(d.mmio, kRegGpioB, &s_psb_edid) ||
           intel_disp::probe_edid_gpio(d.mmio, kRegGpioA, &s_psb_edid))
        : (intel_disp::probe_edid_gpio(d.mmio, kRegGpioA, &s_psb_edid) ||
           intel_disp::probe_edid_gpio(d.mmio, kRegGpioB, &s_psb_edid));
    uint32_t init_w = 1024u, init_h = 768u;
    if (got_edid) {
        d.base.edid_data = s_psb_edid.raw;
        d.base.edid_len  = sizeof(s_psb_edid.raw);
        edid_pick_supported_mode(s_psb_edid, &init_w, &init_h);
    }
    if (!psb_hw_set_mode(&d.base, init_w, init_h, 32u)) {
        if ((init_w != 1024u || init_h != 768u) &&
            psb_hw_set_mode(&d.base, 1024u, 768u, 32u)) {
            return &d.base;
        }
        return nullptr;
    }
    return &d.base;
}

} // namespace fb
