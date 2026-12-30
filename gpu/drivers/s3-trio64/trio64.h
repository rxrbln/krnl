// S3 Trio64 / Vision864 / Vision968 internal driver state and entry points
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/common/fixed_util.h"
#include "drivers/common/mode.h"
#include "drivers/fb_drv.h"
#include "drivers/s3-common/s3_crtc.h"
#include "drivers/s3-common/s3_pll.h"
#include "drivers/s3-trio64/mmio.h"
#include "drivers/s3-trio64/regs.h"

namespace fb::trio64 {

enum class Chip : uint8_t {
    kTrio64,
    kAurora64Vp,
    kTrio64Uvp,
    kVision864,
    kVision968,
};

struct Trio64Dev {
    FbDev base{};
    abi::IoRing* ring = nullptr;
    uintptr_t mmio = 0;
    vga::Io io{};
    Chip chip = Chip::kTrio64;
    uint16_t device = 0;
    uint64_t vram_installed = 0;
    uint32_t cursor_off = 0;
    int32_t curs_hot_x = 0;
    int32_t curs_hot_y = 0;
    uint32_t scan_off = 0;
    uint64_t fills = 0;
    uint64_t copies = 0;
    uint64_t monos = 0;
    uint64_t flips = 0;
};

extern Trio64Dev g_trio64;

inline Trio64Dev* dev_of(FbDev* self) { return reinterpret_cast<Trio64Dev*>(self); }

// Display / modeset / cursor (trio64_display.cc)
void trio64_linear_setup(Trio64Dev* s, uint64_t bar0_phys);
bool trio64_hw_set_mode(FbDev* self, uint32_t w, uint32_t h, uint32_t depth);
bool trio64_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
bool trio64_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y);
bool trio64_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);

// 2D engine (trio64_2d.cc)
bool trio64_wait_fifo(const Trio64Dev* s, uint32_t slots);
bool trio64_wait_idle(const Trio64Dev* s);
void trio64_set_scissor(const Trio64Dev* s, uint32_t x0, uint32_t y0, uint32_t x1, uint32_t y1);
void trio64_init_2d(Trio64Dev* s);
bool trio64_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                         uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb);
bool trio64_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                       uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
bool trio64_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                             uint32_t fg_rgb, uint32_t bg_rgb, const uint8_t* bits, size_t bits_len);

FbDev* attach(abi::IoRing* ring, uint16_t device, uintptr_t vram_va, uint64_t bar0_phys, size_t map_size,
              uintptr_t mmio, const vga::Io& io);

} // namespace fb::trio64
