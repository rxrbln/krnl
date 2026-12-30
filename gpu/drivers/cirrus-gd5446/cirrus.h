// Cirrus Logic CL-GD543x / CL-GD5446 internal driver state and declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/cirrus-gd5446/cirrus_regs.h"
#include "drivers/common/mode.h"
#include "drivers/common/vga_io.h"
#include "drivers/fb_drv.h"

namespace fb::cirrus {

struct Vclk {
    uint8_t num = 0;  // SR0E[6:0] (1..127)
    uint8_t den = 1;  // SR1E[5:1] (1..31)
    uint8_t post = 0; // SR1E[0] (0=div1, 1=div2)
    uint32_t khz = 0;
};

struct CirrusDev {
    FbDev base{};
    abi::IoRing* ring = nullptr;
    vga::Io io{};
    uintptr_t vram = 0;
    uintptr_t blt_win = 0; // CPU-to-video BitBLT write window
    void* blt_ctx = nullptr;
    void (*blt_write_byte)(void* ctx, uint8_t v) = nullptr;

    uint16_t device = 0;
    uint8_t rev = 0;
    uint32_t vram_total = 0;
    uint32_t vram_usable = 0;
    uint32_t cursor_off = 0;
    bool has_solidfill = true; // 5436/5446/5480 support GR33 SOLIDFILL
    bool cursor_ready = false;
    bool cursor_visible = false;
    uint32_t cursor_hot_x = 0;
    uint32_t cursor_hot_y = 0;
    int32_t cursor_x = 0;
    int32_t cursor_y = 0;

    uint64_t fills = 0;
    uint64_t copies = 0;
    uint64_t monos = 0;
};

inline CirrusDev* dev_of(FbDev* f) { return reinterpret_cast<CirrusDev*>(f); }
inline const CirrusDev* dev_of(const FbDev* f) { return reinterpret_cast<const CirrusDev*>(f); }

// Display & cursor (cirrus_display.cc)
bool cirrus_supported_device(uint16_t device);
const char* cirrus_chip_name(uint16_t device);
bool cirrus_unlock(CirrusDev* d);
uint32_t cirrus_detect_vram(CirrusDev* d, uint64_t bar0_map_size);
bool cirrus_vclk_compute(uint32_t target_khz, Vclk& out);
void cirrus_write_hdr(const vga::Io& io, uint8_t val);
void cirrus_set_start_addr(const vga::Io& io, uint32_t vram_off);

bool cirrus_display_init(CirrusDev* d, uint32_t init_w, uint32_t init_h, uint32_t init_depth);
bool cirrus_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth);
void cirrus_hw_get_modes(FbDev* self, gpu::Vec<abi::DrmModeInfo>& out);
bool cirrus_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
bool cirrus_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y);
bool cirrus_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);

// 2D BitBLT engine (cirrus_2d.cc)
void cirrus_2d_init(CirrusDev* d);
bool cirrus_blt_wait_idle(CirrusDev* d);
bool cirrus_blt_fill(CirrusDev* d, uint32_t dst_off, uint32_t dst_pitch,
                     uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                     uint32_t cpp, uint32_t pixel);
bool cirrus_blt_copy(CirrusDev* d, uint32_t dst_off, uint32_t dst_pitch, uint32_t dx, uint32_t dy,
                     uint32_t src_off, uint32_t src_pitch, uint32_t sx, uint32_t sy,
                     uint32_t w, uint32_t h, uint32_t cpp);
bool cirrus_blt_mono(CirrusDev* d, uint32_t dst_off, uint32_t dst_pitch,
                     uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                     uint32_t cpp, uint32_t fg, uint32_t bg,
                     const uint8_t* bits, size_t bits_len);
void cirrus_hw_wait_idle(FbDev* self);
void cirrus_hw_flush(FbDev* self);

extern CirrusDev g_cirrus;

} // namespace fb::cirrus
