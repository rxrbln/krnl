// Intel GMA 500 (Poulsbo US15W, PCI 8086:8108 / 8086:8109) display, GTT, HW cursor & PowerVR SGX535 driver
// Combines shared Intel i915-family display/CRTC helpers with the reusable pvr-sgx core.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/acpi.h"
#include "abi/drm.h"
#include "common/klog.h"
#include "common/pci_client.h"
#include "common/shm_map.h"
#include "drivers/common/edid.h"
#include "drivers/common/gpu_util.h"
#include "drivers/fb_drv.h"
#include "drivers/intel-common/display_i915.h"
#include "drivers/pvr-sgx/ring_host.h"
#include "gtt.h"
#include "panel.h"
#include "sdvo.h"


#pragma once

namespace fb::poulsbo {


using namespace intel_disp;

// Poulsbo BAR0 layout: 0x00000..0x3FFFF display/VDC, 0x40000..0x4FFFF PowerVR SGX535
constexpr uintptr_t kPsbSgxOffset       = 0x40000u;
constexpr size_t    kPsbSgxMaxSize      = 0x10000u;
constexpr uint32_t  kPsbCursorBytes     = 16384u; // 64x64 ARGB8888 (physically contiguous <4 GiB)
constexpr uint32_t  kPsbVramBytes       = 32u * 1024u * 1024u; // several full screens for zero-copy page flips
constexpr uint32_t  kPsbMinVramBytes    = 4u * 1024u * 1024u;

struct PoulsboDev {
    FbDev           base{};
    uintptr_t       mmio = 0;
    size_t          mmio_size = 0;
    abi::IoRing*    ring = nullptr;
    uint16_t        device_id = 0;
    uint8_t         rev_id = 0;

    // GTT (BAR3) state
    bool            gtt_enabled = false;
    uintptr_t       gtt_va = 0;
    uint32_t        gtt_max_entries = 0;
    gpu::Vec<uint32_t> gtt_saved;     // entries of the BIOS that psb_stop puts back

    // Screen memory: RAM pages from entry 0 of the table on
    gpu::Vec<uint32_t> vram_pas;
    uintptr_t       vram_va = 0;
    uint32_t        vram_handle = 0;

    // Display & active pipe state (Pipe B for LVDS on Sony VAIO P, Pipe A for SDVO/CRT)
    Pipe            active_pipe = Pipe::kB;
    bool            lvds_active = false;
    bool            sdvob_active = false;
    uint32_t        native_w = 0;
    uint32_t        native_h = 0;
    uint32_t        native_pitch = 0;
    ModeTiming      panel{};          // fixed timing of the LVDS panel, hdisplay 0: unknown
    bool            panel_dither = false;
    gpu::Vec<uint8_t> edid;
    uint32_t        scanout_vram_off = 0;

    // External SDVO-B output on Pipe A (VGA on Sony VAIO P, HDMI on Nokia Booklet 3G)
    VbtSdvo         vbt_sdvo_info{};
    SdvoState       sdvo{};

    // Hardware 64x64 ARGB8888 cursor (Poulsbo requires physical address in CUR*BASE)
    uintptr_t       cursor_va = 0;
    uint32_t        cursor_pa = 0;
    uint32_t        cursor_hot_x = 0;
    uint32_t        cursor_hot_y = 0;
    bool            cursor_ready = false;
    bool            cursor_visible = false;

    // Reusable PowerVR SGX535 core & 3D raster pipe
    pvr::sgx::Device sgx{};
    pvr::sgx::Pipe  sgx_pipe{};
    bool            sgx_vram_mapped = false;
    uint32_t        sgx_mapped_bytes = 0;
};

extern PoulsboDev g_psb;

struct PsbIo {
    uintptr_t mmio;
    abi::IoRing* ring;
    uint32_t rd(uintptr_t reg) { return disp_r32(mmio, reg); }
    void wr(uintptr_t reg, uint32_t v) { disp_w32(mmio, reg, v); }
    void delay_us(uint32_t us) { usr::sleep_ms(*ring, (us + 999u) / 1000u); }
};

void psb_sgx_delay_us(void* ctx, uint32_t us);
void psb_wait_idle(FbDev* self);
void psb_flush(FbDev* self);
void psb_stop(FbDev* self);
bool psb_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
uint32_t psb_map_stolen(PoulsboDev& d, uint32_t bdf);
bool psb_alloc_vram(PoulsboDev& d);
void psb_log_display(PoulsboDev& d, const char* when);
void psb_find_panel(PoulsboDev& d);
void psb_init_sdvo(PoulsboDev& d);
void psb_get_modes(FbDev* self, gpu::Vec<abi::DrmModeInfo>& out);
bool psb_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp);
uint32_t psb_crtc_count(FbDev* self);
bool psb_crtc_info(FbDev* self, uint32_t crtc, CrtcState& out);
void psb_crtc_get_modes(FbDev* self, uint32_t crtc, gpu::Vec<abi::DrmModeInfo>& out);
bool psb_crtc_get_edid(FbDev* self, uint32_t crtc, const uint8_t*& data, size_t& len);
bool psb_crtc_set_mode(FbDev* self, uint32_t crtc, uint32_t width, uint32_t height,
                       uint32_t depth, uint32_t pitch, uint32_t vram_off);
bool psb_crtc_set_scanout(FbDev* self, uint32_t crtc, uint32_t vram_off, uint32_t pitch, bool vsync);
bool psb_crtc_detect(FbDev* self, uint32_t crtc);
bool psb_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y);
bool psb_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);
bool psb_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                      uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb);
bool psb_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                    uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
bool psb_hw_fill_area(FbDev* self, const Area& dst, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel);
bool psb_hw_copy_area(FbDev* self, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes);
void psb_hw_status(FbDev* self, gpu::Vec<char>& out);
void psb_init_sgx(PoulsboDev& d);
void psb_init_msvdx(PoulsboDev& d);
void psb_stop_msvdx(PoulsboDev& d);
void psb_msvdx_overlay_off(PoulsboDev& d);
void psb_msvdx_overlay_off_if_other(PoulsboDev& d, uint32_t vram_off);
void psb_msvdx_status(const PoulsboDev& d, gpu::Vec<char>& out);


} // namespace fb::poulsbo
