// Intel GMA 500 (Poulsbo US15W, PCI 8086:8108 / 8086:8109) display, GTT, HW cursor & PowerVR SGX535 driver
// Combines shared Intel i915-family display/CRTC helpers with the reusable pvr-sgx core.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/drm.h"
#include "common/klog.h"
#include "common/shm_map.h"
#include "drivers/common/edid.h"
#include "drivers/common/gpu_util.h"
#include "drivers/fb_drv.h"
#include "drivers/intel-common/display_i915.h"
#include "drivers/pvr-sgx/pipe.h"
#include "drivers/pvr-sgx/sgx.h"


#pragma once

namespace fb::poulsbo {


using namespace intel_disp;

// Poulsbo BAR0 layout: 0x00000..0x3FFFF display/VDC, 0x40000..0x4FFFF PowerVR SGX535
constexpr uintptr_t kPsbSgxOffset       = 0x40000u;
constexpr size_t    kPsbSgxMaxSize      = 0x10000u;
constexpr uint32_t  kPsbCursorBytes     = 16384u; // 64x64 ARGB8888 (physically contiguous <4 GiB)
constexpr size_t    kPsbMaxVramBytes    = 64u * 1024u * 1024u;
constexpr uint32_t  kPsbTargetVramBytes = 32u * 1024u * 1024u; // Expand GTT VRAM to 32 MiB for zero-copy page flips
constexpr uint32_t  kPsbMaxGttChunks    = 16u;
constexpr uint32_t  kPsbGttChunkPages   = 512u; // 2 MiB per chunk

struct PoulsboDev {
    FbDev           base{};
    uintptr_t       mmio = 0;
    size_t          mmio_size = 0;
    abi::IoRing*    ring = nullptr;
    uint16_t        device_id = 0;

    // GTT (BAR3) state
    bool            gtt_enabled = false;
    uintptr_t       gtt_va = 0;
    uint32_t        gtt_max_entries = 0;
    uint32_t        gtt_stolen_pages = 0;
    uint32_t        gtt_valid_pages = 0;
    uint32_t        gtt_extra_handles[kPsbMaxGttChunks]{};
    uint32_t        gtt_extra_count = 0;

    // Display & active pipe state (Pipe B for LVDS on Sony VAIO P, Pipe A for SDVO/CRT)
    Pipe            active_pipe = Pipe::kB;
    bool            lvds_active = false;
    bool            sdvob_active = false;
    uint32_t        native_w = 0;
    uint32_t        native_h = 0;
    uint32_t        native_pitch = 0;
    uint32_t        scanout_vram_off = 0;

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

uint64_t psb_sgx_now_us(void* ctx);
void psb_sgx_delay_us(void* ctx, uint32_t us);
bool psb_sgx_dma_alloc_page(void* ctx, uint32_t& out_pa, uintptr_t& out_va);
void psb_sgx_dma_free_page(void* ctx, uintptr_t va);
bool psb_sgx_dma_alloc_buf(void* ctx, uint32_t pages, uint32_t* out_pas,
                           uintptr_t& out_va, uint32_t& out_handle, bool want_wc);
void psb_sgx_dma_free_buf(void* ctx, uint32_t handle, uintptr_t /*va*/, uint32_t /*pages*/);
void psb_sgx_cache_flush(void*, const void* addr, size_t bytes);
void psb_wait_idle(FbDev* self);
void psb_flush(FbDev* self);
void psb_stop(FbDev* self);
bool psb_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
bool psb_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t bpp);
bool psb_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y);
bool psb_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);
bool psb_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                      uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb);
bool psb_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                    uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
bool psb_hw_fill_area(FbDev* self, const Area& dst, uint32_t w, uint32_t h, uint32_t bytes, uint32_t pixel);
bool psb_hw_copy_area(FbDev* self, const Area& dst, const Area& src, uint32_t w, uint32_t h, uint32_t bytes);
void append_str(gpu::Vec<char>& out, const char* s);
void append_u32(gpu::Vec<char>& out, uint32_t v);
void append_hex32(gpu::Vec<char>& out, uint32_t v);
void psb_hw_status(FbDev* self, gpu::Vec<char>& out);
void psb_init_sgx(PoulsboDev& d);


} // namespace fb::poulsbo
