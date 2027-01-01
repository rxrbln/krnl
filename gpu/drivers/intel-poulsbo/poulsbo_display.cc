// intel-poulsbo: poulsbo_display
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "poulsbo_internal.h"

namespace fb::poulsbo {


void psb_flush(FbDev* self) {
    // hw_flush kicks queued hardware rings without waiting; SGX 2D/3D submit directly.
    // Waiting here would defeat 1-frame async 3D/2D overlap on every ~HwFlushGuard()!
    (void)self;
}

void psb_stop(FbDev* self) {
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    psb_stop_msvdx(*d);
    if (d->sdvo.present && d->sdvo.enabled) {
        PsbIo io{d->mmio, d->ring};
        GpioI2cCtx sdvo_ctx{d->mmio, d->sdvo.i2c_gpio};
        i2c::BitBang sdvo_bb;
        edid_ddc_init(sdvo_bb, &kGpioI2cOps, &sdvo_ctx, "poulsbo SDVO");
        sdvo_pipe_a_disable(io, sdvo_bb.ad, d->sdvo);
    }
    d->sgx.stop();
    for (uint32_t i = 0; i < d->gtt_saved.size(); ++i) mmio_w32(d->gtt_va, uintptr_t{i} * 4u, d->gtt_saved[i]);
    if (d->gtt_saved.size()) (void)mmio_r32(d->gtt_va, (d->gtt_saved.size() - 1u) * 4u);
    d->gtt_saved.clear();
    if (d->vram_handle) usr::shm_unmap(*d->ring, d->vram_handle);
    d->vram_handle = 0, d->vram_va = 0;
}

// The CPU gets the pages themselves like in Linux (psb_gem_fault, gma500/gem.c): reading through the aperture (BAR2)
// locked up a Nokia Booklet 3G.
bool psb_alloc_vram(PoulsboDev& d) {
    pvr::sgx::PlatformOps ops{};
    pvr::sgx::ring_host_ops(ops, *d.ring, true);
    for (uint32_t bytes = kPsbVramBytes; bytes >= kPsbMinVramBytes; bytes >>= 1) {
        const uint32_t pages = bytes >> 12;
        if (pages > d.gtt_max_entries || !d.vram_pas.resize(pages) || !d.gtt_saved.resize(pages)) continue;
        if (!ops.dma_alloc_buf(ops.ctx, pages, d.vram_pas.data(), d.vram_va, d.vram_handle, true)) continue;
        ops.cache_clean(ops.ctx, reinterpret_cast<const void*>(d.vram_va), bytes); // lines of the kernel's clearing
        for (uint32_t i = 0; i < pages; ++i) {
            d.gtt_saved[i] = mmio_r32(d.gtt_va, uintptr_t{i} * 4u);
            mmio_w32(d.gtt_va, uintptr_t{i} * 4u, (d.vram_pas[i] & 0xFFFFF000u) | kGttPteValid);
        }
        (void)mmio_r32(d.gtt_va, uintptr_t{pages - 1u} * 4u);
        usr::KlogLine(*d.ring).s("[poulsbo] screen memory: ").u(bytes >> 20).s(" MiB of RAM");
        return true;
    }
    d.gtt_saved.clear();
    return false;
}

bool psb_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync) {
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    psb_msvdx_overlay_off_if_other(*d, vram_off);
    (void)d->sgx_pipe.flush_for_flip(vram_off);
    if (d->sgx.twod_ready()) {
        (void)d->sgx.twod_wait_idle();
    }
    // On Poulsbo (IS_PSB), DSP*BASE / DSP*ADDR (0x70184 / 0x71184) is the scanout base register.
    d->scanout_vram_off = intel_disp::set_plane_scanout(d->mmio, d->active_pipe, vram_off, vsync, false);
    return true;
}

// Stolen memory at the start of the table, whatever the BIOS left there. Pages, 0: its place is unknown
uint32_t psb_map_stolen(PoulsboDev& d, uint32_t bdf) {
    uint32_t base = 0;
    const uint32_t ctl = disp_r32(d.mmio, kRegPgetblCtl);
    const bool known = usr::pci_cfg_read32(*d.ring, bdf, kPciStolenBase, &base);
    uint32_t pages = known && d.gtt_va ? stolen_pages(base, ctl) : 0u, fixed = 0;
    if (pages > d.gtt_max_entries) pages = d.gtt_max_entries;
    if (pages) {
        fixed = map_stolen([&](uint32_t i) { return mmio_r32(d.gtt_va, uintptr_t{i} * 4u); },
                           [&](uint32_t i, uint32_t v) { mmio_w32(d.gtt_va, uintptr_t{i} * 4u, v); }, base, pages);
        (void)mmio_r32(d.gtt_va, uintptr_t{pages - 1u} * 4u);
        (void)usr::pci_cfg_write_masked(*d.ring, bdf, kPciGmchCtrl, kGmchEnabled, kGmchEnabled);
        disp_w32(d.mmio, kRegPgetblCtl, ctl | kPgetblEnabled); // also drops cached entries
        (void)disp_r32(d.mmio, kRegPgetblCtl);
        d.gtt_enabled = true;
    }
    usr::KlogLine(*d.ring).s("[poulsbo] stolen memory 0x").x(base, 8).s(" table 0x").x(ctl, 8).s(": ").u(pages).s(" pages, ")
        .u(fixed).s(" entries of the BIOS corrected");
    return pages;
}

void psb_log_display(PoulsboDev& d, const char* when) {
    PsbIo io{d.mmio, d.ring};
    usr::KlogLine(*d.ring).s("[poulsbo] ").s(when).s(": pipeconf=0x").x(io.rd(kRegPipeBConf), 8).s(" stat=0x").x(io.rd(pipe_stat_reg(Pipe::kB)), 8)
        .s(" src=0x").x(io.rd(kRegPipeBSrc), 8).s(" plane=0x").x(io.rd(kRegDspBCntr), 8).s(" base=0x").x(io.rd(kRegDspBAddr), 8)
        .s(" stride=").u(io.rd(kRegDspBStride)).s(" vga=0x").x(io.rd(kRegVgaCntrl), 8);
    usr::KlogLine(*d.ring).s("[poulsbo] ").s(when).s(": dpll=0x").x(io.rd(kRegDpllB), 8).s(" fp=0x").x(io.rd(kRegFpb0), 8)
        .s(" lvds=0x").x(io.rd(kRegLvds), 8).s(" pfit=0x").x(io.rd(kRegPfitCtrl), 8).s(" pp=0x").x(io.rd(kRegPpStatus), 8);
    usr::KlogLine(*d.ring).s("[poulsbo] ").s(when).s(": h=0x").x(io.rd(kRegHTotalB), 8).s(",0x").x(io.rd(kRegHSyncB), 8)
        .s(" v=0x").x(io.rd(kRegVTotalB), 8).s(",0x").x(io.rd(kRegVSyncB), 8);
    usr::KlogLine(*d.ring).s("[poulsbo] ").s(when).s(": arb=0x").x(io.rd(kRegDspArb), 8).s(" fw=0x").x(io.rd(kRegFwBlc1), 8).s(",0x")
        .x(io.rd(kRegFwBlcSelf), 8).s(",0x").x(io.rd(kRegFwBlc3), 8).s(" pwm=0x").x(io.rd(kRegBlcPwm), 8);
}

// The panel tells its timing (EDID) or the video BIOS knows it; what the pipe runs at is the last resort.
void psb_find_panel(PoulsboDev& d) {
    PsbIo io{d.mmio, d.ring};
    d.panel = {};
    d.panel_dither = false;
    const char* source = "live registers";

    gpu::Vec<uint8_t> rom;
    uint64_t va = 0;
    abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&va), sizeof(va), abi::kDevMapPhys, 112);
    q.aux[0] = kVideoBios, q.aux[1] = kVideoBiosBytes;
    VbtPanel vbt;
    if (usr::ring_call(*d.ring, q) == 0 && va && rom.resize(kVideoBiosBytes)) {
        for (uint32_t i = 0; i < kVideoBiosBytes; i += 4u) {
            const uint32_t v = *reinterpret_cast<const volatile uint32_t*>(static_cast<uintptr_t>(va) + i);
            __builtin_memcpy(rom.data() + i, &v, 4);
        }
        if (vbt_panel(rom.data(), rom.size(), vbt)) d.panel = vbt.mode, d.panel_dither = vbt.dither, source = "video BIOS";
        (void)vbt_sdvo(rom.data(), rom.size(), d.vbt_sdvo_info);
    }

    GpioI2cCtx ctx{d.mmio, kRegGpioC};
    i2c::BitBang ddc;
    edid_ddc_init(ddc, &kGpioI2cOps, &ctx, "poulsbo LVDS DDC");
    modes::EdidInfo info;
    if (edid_read_all(ddc.ad, d.edid) && modes::edid_parse(d.edid.data(), d.edid.size(), info) && info.valid &&
        info.modes.size() && info.modes[0].clock && panel_mode_ok(info.modes[0])) {
        d.panel = info.modes[0];
        d.base.edid_data = d.edid.data(), d.base.edid_len = d.edid.size();
        source = "EDID";
    }
    if (!d.panel.hdisplay) {
        const ModeTiming live = live_timing(io, Pipe::kB);
        if (panel_mode_ok(live) && panel_running(io, live)) d.panel = live;
    }

    psb_log_display(d, "firmware");
    const ModeTiming& m = d.panel;
    if (!m.hdisplay) {
        usr::KlogLine(*d.ring).s("[poulsbo] no timing for the panel");
        return;
    }
    usr::KlogLine(*d.ring).s("[poulsbo] panel ").u(m.hdisplay).s("x").u(m.vdisplay).s(" from ").s(source).s(": ").u(m.clock).s(" kHz ")
        .u(m.hsync_start).s(" ").u(m.hsync_end).s(" ").u(m.htotal).s(" ").u(m.vsync_start).s(" ").u(m.vsync_end).s(" ").u(m.vtotal)
        .s(panel_running(io, m) ? ", firmware timing kept" : ", needs a mode set");
}

void psb_init_sdvo(PoulsboDev& d) {
    PsbIo io{d.mmio, d.ring};
    if (!d.vbt_sdvo_info.found) {
        gpu::Vec<uint8_t> rom;
        uint64_t va = 0;
        abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&va), sizeof(va), abi::kDevMapPhys, 112);
        q.aux[0] = kVideoBios, q.aux[1] = kVideoBiosBytes;
        if (usr::ring_call(*d.ring, q) == 0 && va && rom.resize(kVideoBiosBytes)) {
            for (uint32_t i = 0; i < kVideoBiosBytes; i += 4u) {
                const uint32_t v = *reinterpret_cast<const volatile uint32_t*>(static_cast<uintptr_t>(va) + i);
                __builtin_memcpy(rom.data() + i, &v, 4);
            }
            (void)vbt_sdvo(rom.data(), rom.size(), d.vbt_sdvo_info);
        }
    }

    d.sdvo = {};
    const uintptr_t gpio = gmbus_pin_gpio(d.vbt_sdvo_info.i2c_pin);
    d.sdvo.i2c_gpio = gpio ? gpio : kRegGpioE;
    const uintptr_t crt_gpio = gmbus_pin_gpio(d.vbt_sdvo_info.crt_ddc_pin);
    d.sdvo.crt_ddc_gpio = crt_gpio ? crt_gpio : kRegGpioA;
    d.sdvo.ddc_bus = d.vbt_sdvo_info.ddc_bus ? d.vbt_sdvo_info.ddc_bus : 2u;
    d.sdvo.target_addr = static_cast<uint8_t>(d.vbt_sdvo_info.target_addr >> 1);

    GpioI2cCtx sdvo_ctx{d.mmio, d.sdvo.i2c_gpio};
    i2c::BitBang sdvo_bb;
    edid_ddc_init(sdvo_bb, &kGpioI2cOps, &sdvo_ctx, "poulsbo SDVO");

    bool found = sdvo_probe(io, sdvo_bb.ad, d.sdvo);
    if (!found && !d.vbt_sdvo_info.found) {
        d.sdvo.target_addr = 0x72u >> 1;
        found = sdvo_probe(io, sdvo_bb.ad, d.sdvo);
    }
    if (!found) {
        usr::KlogLine(*d.ring).s("[poulsbo] no SDVO-B transmitter found");
        return;
    }

    GpioI2cCtx crt_ctx{d.mmio, d.sdvo.crt_ddc_gpio};
    i2c::BitBang crt_bb;
    edid_ddc_init(crt_bb, &kGpioI2cOps, &crt_ctx, "poulsbo CRT DDC");
    (void)sdvo_detect(io, sdvo_bb.ad, &crt_bb.ad, d.sdvo);

    // Adopt Pipe A state if firmware already enabled SDVO-B on Pipe A.
    const uint32_t sdvob = io.rd(kRegSdvob);
    const ActivePipeInfo pipe_a = intel_disp::read_active_pipe(d.mmio, Pipe::kA);
    if ((sdvob & kSdvoEnable) && !(sdvob & kSdvoPipeSelMask) && pipe_a.enabled && pipe_a.plane_enabled &&
        pipe_a.width > 0u && pipe_a.height > 0u) {
        d.sdvo.enabled = true;
        d.sdvo.width = pipe_a.width;
        d.sdvo.height = pipe_a.height;
        d.sdvo.pitch = pipe_a.stride;
        d.sdvo.scanout_off = pipe_a.surf_off;
        d.sdvo.active_mode = live_timing(io, Pipe::kA);
    }

    usr::KlogLine(*d.ring)
        .s("[poulsbo] sdvo ").s(d.sdvo.name)
        .s(" addr=0x").x(d.sdvo.target_addr, 2)
        .s(" id=0x").x(d.sdvo.caps.vendor_id, 2).s(":0x").x(d.sdvo.caps.device_id, 2)
        .s(" out=0x").x(d.sdvo.output_flag, 4)
        .s(" conn=").u(d.sdvo.connected ? 1u : 0u)
        .s(" hdmi=").u(d.sdvo.has_hdmi_monitor ? 1u : 0u)
        .s(" edid=").u(static_cast<uint32_t>(d.sdvo.edid.size()));
}

uint32_t psb_crtc_count(FbDev* self) {
    const auto* d = reinterpret_cast<const PoulsboDev*>(self);
    return (d->lvds_active && d->sdvo.present) ? 2u : 1u;
}

bool psb_crtc_info(FbDev* self, uint32_t crtc, CrtcState& out) {
    const auto* d = reinterpret_cast<const PoulsboDev*>(self);
    out = {};
    if (crtc == 0u) {
        out.id = 0u;
        out.flags = abi::kCrtcFlagConnected | (self->width && self->height ? abi::kCrtcFlagEnabled : 0u) |
                    abi::kCrtcFlagPrimary | abi::kCrtcFlagModeset;
        out.width = self->width, out.height = self->height, out.pitch = self->pitch, out.bpp = self->bpp;
        out.refresh_hz = d->panel.clock ? modes::mode_refresh(d->panel) : 60u;
        out.preferred_w = d->panel.hdisplay ? d->panel.hdisplay : d->native_w;
        out.preferred_h = d->panel.vdisplay ? d->panel.vdisplay : d->native_h;
        out.scanout_off = d->scanout_vram_off;
        out.connector = d->lvds_active ? abi::ConnectorKind::kLvds
                      : (d->sdvo.present ? d->sdvo.connector : abi::ConnectorKind::kUnknown);
        const char* nm = d->lvds_active ? "LVDS-1" : (d->sdvo.present ? d->sdvo.name : "DISP-0");
        for (size_t i = 0; i + 1 < sizeof(out.name) && nm[i]; ++i) out.name[i] = nm[i];
        return true;
    }
    if (crtc == 1u && d->lvds_active && d->sdvo.present) {
        out.id = 1u;
        out.flags = (d->sdvo.connected ? abi::kCrtcFlagConnected : 0u) |
                    (d->sdvo.enabled ? abi::kCrtcFlagEnabled : 0u) | abi::kCrtcFlagModeset;
        out.width = d->sdvo.width, out.height = d->sdvo.height, out.pitch = d->sdvo.pitch, out.bpp = 32u;
        out.refresh_hz = d->sdvo.active_mode.clock ? modes::mode_refresh(d->sdvo.active_mode) : (d->sdvo.enabled ? 60u : 0u);
        ModeTiming pref{};
        if (d->sdvo.edid_info.valid && modes::mode_preferred(d->sdvo.edid_info, d->sdvo.clock_max_khz, pref)) {
            out.preferred_w = pref.hdisplay;
            out.preferred_h = pref.vdisplay;
        }
        out.scanout_off = d->sdvo.scanout_off;
        out.connector = d->sdvo.connector;
        __builtin_memcpy(out.name, d->sdvo.name, sizeof(out.name));
        return true;
    }
    return false;
}

void psb_crtc_get_modes(FbDev* self, uint32_t crtc, gpu::Vec<abi::DrmModeInfo>& out) {
    const auto* d = reinterpret_cast<const PoulsboDev*>(self);
    if (crtc == 0u) return psb_get_modes(self, out);
    if (crtc != 1u || !d->lvds_active || !d->sdvo.present) return;

    auto push_unique = [&](const ModeTiming& t) {
        if (!t.clock || t.clock < d->sdvo.clock_min_khz || t.clock > d->sdvo.clock_max_khz) return;
        const uint32_t stride = ((t.hdisplay + 15u) & ~15u) * 4u;
        if (uint64_t{stride} * t.vdisplay > self->vram_bytes) return;
        SdvoPll pll{};
        if (!sdvo_pll(t.clock, pll)) return;
        const uint32_t hz = modes::mode_refresh(t);
        for (const abi::DrmModeInfo& e : out) {
            if (e.width == t.hdisplay && e.height == t.vdisplay && e.refresh_hz == hz) return;
        }
        abi::DrmModeInfo m{};
        m.width = t.hdisplay, m.height = t.vdisplay, m.refresh_hz = hz, m.clock_khz = t.clock;
        m.hsync_start = t.hsync_start, m.hsync_end = t.hsync_end, m.htotal = t.htotal;
        m.vsync_start = t.vsync_start, m.vsync_end = t.vsync_end, m.vtotal = t.vtotal;
        if (t.preferred) m.flags |= abi::kDrmModeFlagPreferred;
        if (t.flags & modes::kModePHSync) m.flags |= abi::kDrmModeFlagPHSync;
        if (t.flags & modes::kModeNHSync) m.flags |= abi::kDrmModeFlagNHSync;
        if (t.flags & modes::kModePVSync) m.flags |= abi::kDrmModeFlagPVSync;
        if (t.flags & modes::kModeNVSync) m.flags |= abi::kDrmModeFlagNVSync;
        (void)out.push(m);
    };
    if (d->sdvo.edid_info.valid) {
        for (const ModeTiming& t : d->sdvo.edid_info.modes) push_unique(t);
    }
    static constexpr uint16_t kStd[][2] = {
        {1920, 1080}, {1600, 1200}, {1280, 1024}, {1280, 800}, {1280, 720}, {1024, 768}, {800, 600}, {640, 480},
    };
    for (const auto& wh : kStd) {
        ModeTiming t{};
        if ((modes::mode_dmt(wh[0], wh[1], 60u, false, t) || modes::mode_cvt(wh[0], wh[1], 60u, false, t)) &&
            (!d->sdvo.edid_info.valid || modes::mode_in_range(d->sdvo.edid_info, t))) {
            push_unique(t);
        }
    }
}

bool psb_crtc_get_edid(FbDev* self, uint32_t crtc, const uint8_t*& data, size_t& len) {
    const auto* d = reinterpret_cast<const PoulsboDev*>(self);
    data = nullptr, len = 0u;
    if (crtc == 0u) {
        if (d->edid.size()) data = d->edid.data(), len = d->edid.size();
        return true;
    }
    if (crtc == 1u && d->lvds_active && d->sdvo.present) {
        if (d->sdvo.edid.size()) data = d->sdvo.edid.data(), len = d->sdvo.edid.size();
        return true;
    }
    return false;
}

bool psb_crtc_set_mode(FbDev* self, uint32_t crtc, uint32_t width, uint32_t height,
                       uint32_t depth, uint32_t pitch, uint32_t vram_off) {
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    if (crtc == 0u) return psb_hw_set_mode(self, width, height, depth);
    if (crtc != 1u || !d->lvds_active || !d->sdvo.present) return false;

    PsbIo io{d->mmio, d->ring};
    GpioI2cCtx sdvo_ctx{d->mmio, d->sdvo.i2c_gpio};
    i2c::BitBang sdvo_bb;
    edid_ddc_init(sdvo_bb, &kGpioI2cOps, &sdvo_ctx, "poulsbo SDVO");

    if (width == 0u && height == 0u) {
        sdvo_pipe_a_disable(io, sdvo_bb.ad, d->sdvo);
        usr::KlogLine(*d->ring).s("[poulsbo] crtc1 ").s(d->sdvo.name).s(" disabled");
        return true;
    }
    if (depth != 32u) return false;

    ModeTiming m{};
    const modes::EdidInfo* ei = d->sdvo.edid_info.valid ? &d->sdvo.edid_info : nullptr;
    if (!modes::mode_pick(ei, width, height, d->sdvo.clock_max_khz, m)) {
        if (!modes::mode_dmt(width, height, 60u, false, m) && !modes::mode_cvt(width, height, 60u, false, m)) return false;
    }
    if (m.clock < d->sdvo.clock_min_khz || m.clock > d->sdvo.clock_max_khz) return false;

    const uint32_t stride = pitch ? ((pitch + 63u) & ~63u) : (((width + 15u) & ~15u) * 4u);
    if (uint64_t{vram_off} + uint64_t{stride} * height > self->vram_bytes) return false;

    psb_wait_idle(self);
    if (!sdvo_pipe_a_set(io, sdvo_bb.ad, d->sdvo, m, stride, vram_off)) return false;
    usr::KlogLine(*d->ring)
        .s("[poulsbo] crtc1 ").s(d->sdvo.name).s(" ")
        .u(width).s("x").u(height).s("@").u(modes::mode_refresh(m))
        .s(" (").u(m.clock).s(" kHz) pitch=").u(d->sdvo.pitch)
        .s(" off=0x").x(vram_off, 8);
    return true;
}

bool psb_crtc_set_scanout(FbDev* self, uint32_t crtc, uint32_t vram_off, uint32_t pitch, bool vsync) {
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    if (crtc == 0u) return psb_hw_set_scanout(self, vram_off, vsync);
    if (crtc != 1u || !d->lvds_active || !d->sdvo.present || !d->sdvo.enabled) return false;
    const uint32_t stride = pitch ? ((pitch + 63u) & ~63u) : d->sdvo.pitch;
    if (uint64_t{vram_off} + uint64_t{stride} * d->sdvo.height > self->vram_bytes) return false;

    (void)d->sgx_pipe.flush_for_flip(vram_off);
    if (d->sgx.twod_ready()) (void)d->sgx.twod_wait_idle();
    if (stride != d->sdvo.pitch) {
        disp_w32(d->mmio, kRegDspAStride, stride);
        d->sdvo.pitch = stride;
    }
    d->sdvo.scanout_off = intel_disp::set_plane_scanout(d->mmio, Pipe::kA, vram_off, vsync, false);
    return true;
}

bool psb_crtc_detect(FbDev* self, uint32_t crtc) {
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    if (crtc == 0u) return true;
    if (crtc != 1u || !d->lvds_active || !d->sdvo.present) return false;

    PsbIo io{d->mmio, d->ring};
    GpioI2cCtx sdvo_ctx{d->mmio, d->sdvo.i2c_gpio};
    GpioI2cCtx crt_ctx{d->mmio, d->sdvo.crt_ddc_gpio};
    i2c::BitBang sdvo_bb, crt_bb;
    edid_ddc_init(sdvo_bb, &kGpioI2cOps, &sdvo_ctx, "poulsbo SDVO");
    edid_ddc_init(crt_bb, &kGpioI2cOps, &crt_ctx, "poulsbo CRT DDC");
    (void)sdvo_detect(io, sdvo_bb.ad, &crt_bb.ad, d->sdvo);
    usr::KlogLine(*d->ring)
        .s("[poulsbo] detect ").s(d->sdvo.name)
        .s(" conn=").u(d->sdvo.connected ? 1u : 0u)
        .s(" hdmi=").u(d->sdvo.has_hdmi_monitor ? 1u : 0u)
        .s(" edid=").u(static_cast<uint32_t>(d->sdvo.edid.size()));
    return true;
}

void psb_get_modes(FbDev* self, gpu::Vec<abi::DrmModeInfo>& out) {
    const auto* d = reinterpret_cast<const PoulsboDev*>(self);
    const ModeTiming& p = d->panel;
    static constexpr uint16_t kScaled[][2] = {{1280, 720}, {1024, 768}, {1024, 600}, {800, 600}, {640, 480}};
    auto add = [&](uint32_t w, uint32_t h, uint32_t flags) {
        abi::DrmModeInfo o{};
        o.width = w, o.height = h, o.refresh_hz = p.clock ? modes::mode_refresh(p) : 60u;
        o.clock_khz = p.clock;
        o.hsync_start = p.hsync_start, o.hsync_end = p.hsync_end, o.htotal = p.htotal;
        o.vsync_start = p.vsync_start, o.vsync_end = p.vsync_end, o.vtotal = p.vtotal;
        o.flags = flags;
        (void)out.push(o);
    };
    if (!p.hdisplay) return add(self->width, self->height, abi::kDrmModeFlagPreferred);
    add(p.hdisplay, p.vdisplay, abi::kDrmModeFlagPreferred);
    for (const auto& s : kScaled)
        if (s[0] <= p.hdisplay && s[1] <= p.vdisplay && (s[0] != p.hdisplay || s[1] != p.vdisplay)) add(s[0], s[1], 0);
}

bool psb_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp) {
    if (bpp != 32u) return false;
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    psb_msvdx_overlay_off(*d);

    if (d->lvds_active) {
        const uint32_t pitch = ((width + 15u) & ~15u) * 4u;
        const size_t fb_bytes = static_cast<size_t>(pitch) * height;
        if (!d->panel.hdisplay || fb_bytes > d->base.vram_bytes) return false;
        PsbIo io{d->mmio, d->ring};
        if (!panel_set(io, d->panel, d->panel_dither, width, height, pitch)) return false;
        d->base.width = width, d->base.height = height, d->base.pitch = pitch;
        d->base.bpp = 32u;
        d->base.fb_bytes = fb_bytes;
        d->scanout_vram_off = 0u;
        return true;
    }

    const intel_disp::ModeTiming* m = intel_disp::find_mode(width, height);
    if (!m) return false;

    const uint32_t pitch_px = (width + 15u) & ~15u;
    const uint32_t pitch_bytes = pitch_px * 4u;
    const size_t fb_bytes = static_cast<size_t>(pitch_bytes) * height;
    if (fb_bytes > d->base.vram_bytes) return false;

    const uintptr_t mmio = d->mmio;
    const Pipe pipe = d->active_pipe;
    const uint32_t orig_sdvob = disp_r32(mmio, kRegSdvob);
    const bool sdvob_on = d->sdvob_active || ((orig_sdvob & (kSdvoEnable | kSdvoDetected)) != 0u);

    // 1. Disable VGA, active plane, and active pipe cleanly.
    disp_w32(mmio, kRegVgaCntrl, kVgaDispDisable);
    disp_w32(mmio, dsp_cntr_reg(pipe), 0u);
    disp_w32(mmio, dsp_addr_reg(pipe), 0u);
    disp_w32(mmio, pipe_conf_reg(pipe), 0u);
    for (uint32_t i = 0; i < 50000u; ++i) {
        if ((disp_r32(mmio, pipe_conf_reg(pipe)) & kPipeConfState) == 0u) break;
    }

    if (pipe == Pipe::kB && (disp_r32(mmio, kRegPfitCtrl) & kPfitEnable) != 0u) {
        disp_w32(mmio, kRegPfitCtrl, 0u);
    }

    // 2. Program DPLL for target VESA dot clock (96 MHz DREFCLK, P2 = /10).
    const uint32_t fp = ((m->n & 0x3Fu) << 16) | ((m->m1 & 0x3Fu) << 8) | (m->m2 & 0x3Fu);
    const uint32_t p1_bits = (1u << ((m->p1 - 1u) & 7u)) << 16;
    const uint32_t dpll = kDpllVcoEnable | kDpllVgaModeDis | kDpllModeDacSerial | p1_bits;

    disp_w32(mmio, fp0_reg(pipe), fp);
    disp_w32(mmio, fp1_reg(pipe), fp);
    disp_w32(mmio, dpll_reg(pipe), dpll & ~kDpllVcoEnable);
    (void)disp_r32(mmio, dpll_reg(pipe));
    spin_delay(20000u);

    disp_w32(mmio, dpll_reg(pipe), dpll);
    (void)disp_r32(mmio, dpll_reg(pipe));
    spin_delay(40000u);
    disp_w32(mmio, dpll_reg(pipe), dpll);
    (void)disp_r32(mmio, dpll_reg(pipe));
    spin_delay(20000u);

    // 3. Program Pipe timings, size, and position.
    intel_disp::program_pipe_timings(mmio, pipe, *m, true);

    // 4. Enable Pipe, linear palette, outputs, and primary plane.
    disp_w32(mmio, pipe_conf_reg(pipe), kPipeConfEnable);
    intel_disp::program_linear_palette(mmio, pipe);

    if (sdvob_on && pipe == Pipe::kA) {
        uint32_t sdvob = (orig_sdvob & ~(kSdvoPipeSelMask | kSdvoHsyncHigh | kSdvoVsyncHigh)) | kSdvoEnable;
        if (m->hsync_pos) sdvob |= kSdvoHsyncHigh;
        if (m->vsync_pos) sdvob |= kSdvoVsyncHigh;
        disp_w32(mmio, kRegSdvob, sdvob);
    }

    disp_w32(mmio, kRegDspArb, 0x3F3Eu);
    disp_w32(mmio, dsp_stride_reg(pipe), pitch_bytes);
    uint32_t dspcntr = kDspPlaneEnable | kDspPlaneGammaEn | kDspPlaneBgrx888;
    if (pipe == Pipe::kB) dspcntr |= kDspPlanePipeBSel;
    disp_w32(mmio, dsp_cntr_reg(pipe), dspcntr);
    disp_w32(mmio, dsp_addr_reg(pipe), 0u);
    (void)disp_r32(mmio, dsp_addr_reg(pipe));

    d->base.width       = width;
    d->base.height      = height;
    d->base.pitch       = pitch_bytes;
    d->base.bpp         = 32u;
    d->base.fb_bytes    = fb_bytes;
    d->scanout_vram_off = 0u;
    return true;
}

// --- Hardware 64x64 ARGB8888 Cursor Hooks ---
bool psb_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y) {
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    if (!argb64x64 || !d->cursor_va || !d->cursor_pa) return false;

    auto* dst = reinterpret_cast<volatile uint32_t*>(d->cursor_va);
    for (uint32_t i = 0; i < 64u * 64u; ++i) {
        dst[i] = abi::cpu_to_le32(argb64x64[i]);
    }
    pvr::sgx::cpu_cache_flush(d->ring, reinterpret_cast<const void*>(d->cursor_va), kPsbCursorBytes);

    d->cursor_hot_x = hot_x < 64u ? hot_x : 0u;
    d->cursor_hot_y = hot_y < 64u ? hot_y : 0u;
    d->cursor_ready = true;

    if (d->cursor_visible) {
        disp_w32(d->mmio, cur_cntr_reg(d->active_pipe), cursor_cntr_val(d->active_pipe, true));
        disp_w32(d->mmio, cur_base_reg(d->active_pipe), d->cursor_pa);
    }
    return true;
}

bool psb_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible) {
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    if (!d->cursor_ready || !d->cursor_pa) return false;
    const uint32_t pos = intel_disp::encode_cursor_pos(x, y, d->cursor_hot_x, d->cursor_hot_y);
    intel_disp::set_cursor_hw(d->mmio, d->active_pipe, visible, d->cursor_pa, pos);
    d->cursor_visible = visible;
    return true;
}

// --- Hardware 2D Acceleration via PowerVR SGX 2D Block ---
bool psb_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                      uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    auto* d = reinterpret_cast<PoulsboDev*>(self);
    if (!d->sgx_vram_mapped || !d->sgx.twod_ready() || pitch_px == 0u) return false;
    const uint32_t pitch_bytes = pitch_px * 4u;
    if (static_cast<uint64_t>(dst_vram_off) + static_cast<uint64_t>(y + h) * pitch_bytes > d->sgx_mapped_bytes) {
        return false;
    }
    return d->sgx.twod_fill(dst_vram_off, pitch_bytes, x, y, w, h, 4u, rgb);
}

} // namespace fb::poulsbo
