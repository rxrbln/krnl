// ATI Mach32 (68800AX) internal driver state and module entry points
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/ati-mach32/mmio.h"
#include "drivers/ati-mach32/regs.h"
#include "drivers/common/fixed_util.h"
#include "drivers/common/mode.h"
#include "drivers/fb_drv.h"

namespace fb::mach32 {

struct Mach32Dev {
    FbDev base{};
    abi::IoRing* ring = nullptr;
    RegIo io{};
    uint64_t bar0_phys = 0;
    uint32_t vram_installed = 0;
    uint32_t scan_off = 0;
    uint16_t ext_ge_cfg = kExtGeDepth8;
    uint64_t fills = 0;
    uint64_t copies = 0;
    uint64_t monos = 0;
    uint64_t flips = 0;
};

extern Mach32Dev g_mach32;

inline Mach32Dev* dev_of(FbDev* self) { return reinterpret_cast<Mach32Dev*>(self); }

// Display / linear aperture modeset (mach32_display.cc)
void mach32_setup_aperture(Mach32Dev* m, uint64_t bar0_phys);
bool mach32_hw_set_mode(FbDev* self, uint32_t w, uint32_t h, uint32_t depth);
bool mach32_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);

// 8514/A-compatible 2D accelerator (mach32_2d.cc)
bool mach32_wait_fifo(const Mach32Dev* m, uint32_t slots);
bool mach32_wait_idle(const Mach32Dev* m);
void mach32_set_scissor(const Mach32Dev* m, uint32_t x0, uint32_t y0, uint32_t x1, uint32_t y1);
void mach32_init_2d(Mach32Dev* m);
bool mach32_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                         uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb);
bool mach32_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                       uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
bool mach32_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                             uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                             uint32_t fg_rgb, uint32_t bg_rgb, const uint8_t* bits, size_t bits_len);

FbDev* attach(abi::IoRing* ring, uintptr_t vram_va, uint64_t bar0_phys, size_t map_size, const RegIo& io);

} // namespace fb::mach32
