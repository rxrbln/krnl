// intel-poulsbo: probe and core glue
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "poulsbo_internal.h"

namespace fb::poulsbo {


PoulsboDev g_psb{};

// Short delays stay a spin: the polls of the core repeat them until its events come
void psb_sgx_delay_us(void* ctx, uint32_t us) {
    if (us >= 1000u) return usr::sleep_ms(*static_cast<abi::IoRing*>(ctx), us / 1000u);
    spin_delay(us * 64u);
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
    // BAR0 = 512 KiB MMIO (VDC + SGX at +0x40000), BAR2 = 256 MiB GTT aperture (unused, see psb_alloc_vram), BAR3 = 256 KiB GTT PTE table.
    const uintptr_t mmio_va = abi::pci_bar_va(pinfo, 0);
    if (mmio_va == 0) return nullptr;

    PoulsboDev& d = g_psb;
    d = PoulsboDev{};
    d.mmio      = mmio_va;
    d.mmio_size = static_cast<size_t>(pinfo.bar[0].map_size);
    d.ring      = &ring;
    d.device_id = pinfo.device;
    d.rev_id    = pinfo.rev;

    // Inspect GTT PTE table via BAR3.
    d.gtt_enabled = (disp_r32(d.mmio, kRegPgetblCtl) & kPgetblEnabled) != 0u;
    const uintptr_t gtt_va = abi::pci_bar_va(pinfo, 3);
    if (gtt_va != 0 && pinfo.bar[3].map_size >= 4096u) {
        d.gtt_va          = gtt_va;
        d.gtt_max_entries = static_cast<uint32_t>(pinfo.bar[3].map_size / 4u);
    }

    const uint32_t stolen = psb_map_stolen(d, abi::pci_encode_bdf(pinfo.bus, pinfo.slot, pinfo.func));

    if (!stolen && !d.gtt_enabled) return nullptr;
    if (!psb_alloc_vram(d)) {
        usr::KlogLine(ring).s("[poulsbo] no memory for the screen");
        return nullptr;
    }
    const size_t vram_bytes = d.vram_pas.size() * size_t{4096};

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
    d.base.pixels         = reinterpret_cast<volatile uint32_t*>(d.vram_va);
    d.base.vram_bytes     = vram_bytes;
    d.base.hw_set_mode         = psb_hw_set_mode;
    d.base.hw_set_scanout      = psb_hw_set_scanout;
    d.base.hw_crtc_count       = psb_crtc_count;
    d.base.hw_crtc_info        = psb_crtc_info;
    d.base.hw_crtc_get_modes   = psb_crtc_get_modes;
    d.base.hw_crtc_get_edid    = psb_crtc_get_edid;
    d.base.hw_crtc_set_mode    = psb_crtc_set_mode;
    d.base.hw_crtc_set_scanout = psb_crtc_set_scanout;
    d.base.hw_crtc_detect      = psb_crtc_detect;
    d.base.hw_wait_idle        = psb_wait_idle;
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

    if (d.lvds_active) {
        psb_find_panel(d);
        d.base.hw_get_modes = psb_get_modes;
    }
    psb_init_sdvo(d);

    // Bring up PowerVR SGX535 core (safe fallback to display-only if init fails).
    psb_init_sgx(d);

    // Bring up MSVDX/VXD H.264 hardware video decoder & NV12 overlay (non-fatal if msvdx_fw.bin is absent).
    psb_init_msvdx(d);

    // 1. Adopt firmware/bootloader 32bpp VBE/GOP mode if provided.
    PsbIo io{d.mmio, d.ring};
    abi::FbBootInfo binfo{};
    if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0,
                                           reinterpret_cast<uintptr_t>(&binfo),
                                           sizeof(binfo), 6, 111)) == 0 &&
        binfo.present && binfo.width > 0 && binfo.height > 0 && binfo.bpp == 32u &&
        (!d.panel.hdisplay || (binfo.width == d.panel.hdisplay && binfo.height == d.panel.vdisplay && pipe_b.plane_enabled &&
                               pipe_b.surf_off == 0 && pipe_b.stride == binfo.pitch && panel_running(io, d.panel)))) {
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
        if (d.panel.hdisplay) set_watermarks(io, d.panel.clock), light_panel(io);
        psb_log_display(d, "running");
        return &d.base;
    }

    if (d.panel.hdisplay && psb_hw_set_mode(&d.base, d.panel.hdisplay, d.panel.vdisplay, 32u)) {
        d.native_w = d.base.width, d.native_h = d.base.height, d.native_pitch = d.base.pitch;
        usr::KlogLine(ring).s("[poulsbo] panel set to ").u(d.base.width).s("x").u(d.base.height);
        psb_log_display(d, "running");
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
