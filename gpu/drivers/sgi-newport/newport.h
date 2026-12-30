// SGI Newport (NG1) internal driver state and module entry points
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/fb_drv.h"
#include "drivers/sgi-newport/mmio.h"
#include "drivers/sgi-newport/regs.h"

namespace fb::newport {

inline constexpr uint32_t kBusyTimeout = 200000u;

struct NewportDev {
    FbDev base{};
    abi::IoRing* ring = nullptr;
    uintptr_t mmio = 0;

    uint32_t board_rev = 0;
    uint32_t rex3_rev = 0;
    uint32_t vc2_rev = 0;
    uint32_t xmap9_rev = 0;
    uint32_t cmap_rev = 0;
    uint32_t bt445_rev = 0;
    uint32_t bitplanes = 8; // 8 or 24
    uint32_t topscan = 0;
    int32_t xcurs_corr = 29;
    int32_t curs_hot_x = 0;
    int32_t curs_hot_y = 0;
    uint32_t nat_width = 1280;
    uint32_t nat_height = 1024;
    uint64_t fills = 0;
    uint64_t copies = 0;
    uint64_t monos = 0;
    uint64_t uploads = 0;
};

extern NewportDev g_newport;

inline NewportDev* dev_of(FbDev* self) { return reinterpret_cast<NewportDev*>(self); }

// REX3 register helpers
inline uint32_t rex_r(const NewportDev* d, uint32_t off) { return r32(d->mmio, kRexSet + off); }
inline void rex_set(const NewportDev* d, uint32_t off, uint32_t v) { w32(d->mmio, kRexSet + off, v); }
inline void rex_go(const NewportDev* d, uint32_t off, uint32_t v) { w32(d->mmio, kRexGo + off, v); }
inline uint32_t crex_r(const NewportDev* d, uint32_t off) { return r32(d->mmio, kRexCSet + off); }
inline void crex_set(const NewportDev* d, uint32_t off, uint32_t v) { w32(d->mmio, kRexCSet + off, v); }

// DCB data lane accessors: big-endian hardware places 1-byte / 2-byte transfers in the low lane of dcbdata0 word.
// Access via 32-bit dcbdata0 shifts so host little-endian tests and big-endian MIPS behave identically!
inline void dcb_set_mode(const NewportDev* d, uint32_t mode) { rex_set(d, kRegDcbMode, mode); }
inline uint32_t dcb_r32(const NewportDev* d) { return rex_r(d, kRegDcbData0); }
inline void dcb_w32(const NewportDev* d, uint32_t v) { rex_set(d, kRegDcbData0, v); }

// Synchronization
bool rex_wait_idle(const NewportDev* d);
bool dcb_wait_idle(const NewportDev* d);

// Display / VC2 / XMAP9 / CMAP (newport_display.cc)
void vc2_set(const NewportDev* d, uint8_t ireg, uint16_t val);
uint16_t vc2_get(const NewportDev* d, uint8_t ireg);
void cmap_set_rgb(const NewportDev* d, uint16_t addr, uint8_t r, uint8_t g, uint8_t b);
void cmap_load_palette(NewportDev* d, uint32_t depth);
void xmap9_set_mode(const NewportDev* d, uint32_t modereg, uint32_t data24);
void xmap9_configure(NewportDev* d, uint32_t depth);
void newport_read_revisions(NewportDev* d);
void newport_read_screensize(NewportDev* d);
void newport_init_display(NewportDev* d);
bool newport_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth);
bool newport_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y);
bool newport_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);

// REX3 2D engine (newport_2d.cc)
void newport_init_2d(NewportDev* d);
bool newport_hw_fill_rect(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                          uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb);
bool newport_hw_blit_2d(FbDev* self, uint32_t dst_vram_off, uint32_t src_vram_off, uint32_t pitch_px,
                        uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy, uint32_t w, uint32_t h);
bool newport_hw_blit_mono1bpp(FbDev* self, uint32_t dst_vram_off, uint32_t pitch_px,
                              uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                              uint32_t fg_rgb, uint32_t bg_rgb, const uint8_t* bits, size_t bits_len);
bool newport_upload_rect(NewportDev* d, uint32_t x, uint32_t y, uint32_t w, uint32_t h);
void newport_hw_flush(FbDev* self);
void newport_hw_wait_idle(FbDev* self);

// Shared attach helper (callable from probe_sgi_newport and host tests)
FbDev* attach(abi::IoRing* ring, uintptr_t mmio, volatile uint32_t* shadow_pixels, size_t shadow_bytes);

} // namespace fb::newport
