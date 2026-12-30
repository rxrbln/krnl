// SPICE QXL driver state, memslot addressing, and ring/command pool interface
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/fb_drv.h"
#include "drivers/qemu-qxl/qxl_io.h"
#include "drivers/qemu-qxl/qxl_regs.h"

namespace fb::qxl {

struct QxlSlot {
    uint8_t  id = 0;
    uint8_t  gen = 0;
    uint64_t phys_start = 0;
    uint64_t size = 0;
    uint64_t high_bits = 0;
};

struct QxlDev {
    FbDev base{};
    abi::IoRing* ring = nullptr;

    uintptr_t ram_va = 0;
    uint64_t  ram_phys = 0;
    uint64_t  ram_size = 0;

    uintptr_t vram_va = 0;
    uint64_t  vram_phys = 0;
    uint64_t  vram_size = 0;

    uintptr_t rom_va = 0;
    uint64_t  rom_size = 0;

    uint16_t  io_base = 0;

    volatile QxlRom*       rom = nullptr;
    volatile QxlRamHeader* ram_hdr = nullptr;

    QxlSlot main_slot{};
    QxlSlot vram_slot{};

    // Command pool inside BAR0 [pool_start, pool_end)
    uint32_t pool_start = 0;
    uint32_t pool_end = 0;
    uint32_t pool_cursor = 0;
    uint32_t cursor_shape_off = 0; // Dedicated 64x64 cursor shape slot at end of pool
    bool     cursor_shape_valid = false;
    bool     cursor_visible = false;
    int32_t  cursor_x = 0;
    int32_t  cursor_y = 0;
    uint32_t cursor_hot_x = 0;
    uint32_t cursor_hot_y = 0;
    uint64_t cursor_unique = 1u;

    uint32_t primary_off = 0;
    uint32_t primary_max_bytes = 0;
    uint32_t primary_stride = 0;
    uint32_t primary_fmt = 0;
    bool     primary_created = false;
    bool     dirty = false;

    uint64_t next_release_id = 1u;
    uint64_t next_image_id = 1u;

    uint64_t fills = 0;
    uint64_t copies = 0;
    uint64_t updates = 0;
    uint64_t cursor_cmds = 0;
};

inline QxlDev* dev_of(FbDev* f) { return reinterpret_cast<QxlDev*>(f); }
inline const QxlDev* dev_of(const FbDev* f) { return reinterpret_cast<const QxlDev*>(f); }

inline QxlPhysical slot_phys(const QxlSlot& s, uint64_t off) {
    return s.high_bits | off;
}

inline void qxl_out8(const QxlDev* d, uint16_t reg, uint8_t val = 0u) {
    io_mb();
    io_out8(static_cast<uint16_t>(d->io_base + reg), val);
}

// Ring / command pool / 2D helpers (qxl_2d.cc)
void qxl_setup_memslots(QxlDev* d);
uint32_t qxl_pool_alloc(QxlDev* d, uint32_t bytes, uint32_t align = 16u);
void qxl_drain_releases(QxlDev* d);
bool qxl_cmd_ring_push(QxlDev* d, const QxlCommand& cmd);
bool qxl_cursor_ring_push(QxlDev* d, const QxlCommand& cmd);
void qxl_update_area(QxlDev* d, int32_t left, int32_t top, int32_t right, int32_t bottom);
bool qxl_wait_cmd_ring_idle(QxlDev* d);
void qxl_2d_init(QxlDev* d);
void qxl_hw_wait_idle(FbDev* self);
void qxl_hw_flush(FbDev* self);

// Display & cursor (qxl_display.cc)
bool qxl_init_device(QxlDev* d, uint32_t init_w, uint32_t init_h, uint32_t init_depth);
bool qxl_hw_set_mode(FbDev* self, uint32_t width, uint32_t height, uint32_t depth);
void qxl_hw_get_modes(FbDev* self, gpu::Vec<abi::DrmModeInfo>& out);
bool qxl_hw_set_scanout(FbDev* self, uint32_t vram_off, bool vsync);
bool qxl_hw_cursor_set(FbDev* self, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y);
bool qxl_hw_cursor_move(FbDev* self, int32_t x, int32_t y, bool visible);

extern QxlDev g_qxl;

} // namespace fb::qxl
