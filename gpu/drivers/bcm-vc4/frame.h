// VideoCore IV frame: tile memory and the rendering control list
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/bcm-vc4/cl.h"

// Order of packets after Linux drivers/gpu/drm/vc4/vc4_render_cl.c, tile memory after vc4_validate.c and vc4_v3d.c
namespace fb::vc4 {

constexpr uint32_t kTile = 64, kMaxSize = 2048;
constexpr uint32_t kListBytes = 32, kStateBytes = 48; // per tile: first block of its list, binner state

struct TileMemory {
    uint32_t state = 0, lists = 0; // offsets
    uint32_t list_bytes = 0, bytes = 0;
};
// The lists continue in the pool behind the first blocks, which the binner takes in pages
constexpr TileMemory tile_memory(uint32_t tiles, uint32_t pool) {
    constexpr uint32_t kPg = 4095;
    TileMemory m;
    m.lists = (tiles * kStateBytes + kPg) & ~kPg;
    m.list_bytes = ((tiles * kListBytes + kPg) & ~kPg) + 4096 + pool;
    m.bytes = m.lists + m.list_bytes;
    return m;
}

struct Attachment {
    uint32_t addr = 0; // 0: none
    cl::MemFormat mem = cl::kRaster;
    cl::PixelFormat px = cl::kRgba8888;
    bool load = false, store = false;
    uint32_t load_addr = 0; // 0: from addr
    cl::MemFormat load_mem = cl::kRaster;
};

struct Frame {
    uint32_t width = 0, height = 0; // of the rendering configuration, which gives the strides
    uint32_t x0 = 0, y0 = 0, x1 = 0, y1 = 0; // tiles to render, [x0, x1)
    Attachment color, zs;
    bool clear = false;
    uint32_t clear_color = 0, clear_z = 0xffffff, clear_stencil = 0;
    uint32_t lists = 0, tiles_x = 0; // tile lists of the binner, 0: nothing binned
};

inline void rcl(cl::List& l, const Frame& f) {
    using namespace cl;
    if (f.clear) {
        // The store of a tile clears for the next: one of nothing gives the first tile the values
        clear_colors(l, f.clear_color, f.clear_z, f.clear_stencil);
        tile_coordinates(l, 0, 0);
        store_general(l, kNone, kRaster, kRgba8888, 0, 0, false);
    }
    rendering_config(l, f.color.addr, f.width, f.height, f.color.px == k565, f.color.mem);
    auto load = [&](Buffer b, const Attachment& a) {
        load_general(l, b, a.load_addr ? a.load_mem : a.mem, a.px, a.load_addr ? a.load_addr : a.addr);
    };
    const bool color = f.color.addr && f.color.store, zs = f.zs.addr && f.zs.store;
    for (uint32_t y = f.y0; y < f.y1; ++y)
        for (uint32_t x = f.x0; x < f.x1; ++x) {
            const bool last = x + 1 == f.x1 && y + 1 == f.y1;
            // tile coordinates run the load before them, one at a time
            if (f.color.load) load(kColor, f.color);
            if (f.zs.load) {
                if (f.color.load) {
                    tile_coordinates(l, x, y);
                    store_general(l, kNone, kRaster, kRgba8888, 0, kNoClearColor | kNoClearZs | kNoClearVg, false);
                }
                load(kZs, f.zs);
            }
            tile_coordinates(l, x, y);
            if (f.lists) {
                if (x == f.x0 && y == f.y0) simple(l, kWaitSemaphore);
                branch_sub_list(l, f.lists + (y * f.tiles_x + x) * kListBytes);
            }
            if (zs) {
                store_general(l, kZs, f.zs.mem, kRgba8888, f.zs.addr, color ? kNoClearColor : 0u, last && !color);
                if (color) tile_coordinates(l, x, y);
            }
            if (color) simple(l, last ? kStoreMsEof : kStoreMs);
            else if (!zs) store_general(l, kNone, kRaster, kRgba8888, 0, 0, last);
        }
}

} // namespace fb::vc4
