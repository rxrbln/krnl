// Sun SBus cg6 (TurboGX) and TCX shared Bt458 RAMDAC, THC cursor, and device state
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/fb_drv.h"
#include "drivers/sun-sbus-gfx/mmio.h"
#include "drivers/sun-sbus-gfx/regs.h"

namespace fb::sun_sbus {

inline constexpr uint32_t kSyncLimit = 200000u;

// Brooktree Bt458 RAMDAC programming (shared by cg6 and TCX)
inline void bt458_init(uintptr_t bt) {
    w32(bt, kBtAddr, 0x04u << 24); // read mask: all 8 planes
    w32(bt, kBtControl, 0xFFu << 24);
    w32(bt, kBtAddr, 0x05u << 24); // blink mask: none
    w32(bt, kBtControl, 0x00u << 24);
    w32(bt, kBtAddr, 0x06u << 24); // command: overlay enabled, 4:1 mux
    w32(bt, kBtControl, 0x73u << 24);
    w32(bt, kBtAddr, 0x07u << 24); // test register: 0
    w32(bt, kBtControl, 0x00u << 24);

    // Cursor / overlay palette: index 1 = black, index 2/3 = white
    w32(bt, kBtAddr, 0x01u << 24);
    w32(bt, kBtCursor, 0x00u << 24);
    w32(bt, kBtCursor, 0x00u << 24);
    w32(bt, kBtCursor, 0x00u << 24);
    w32(bt, kBtAddr, 0x02u << 24);
    w32(bt, kBtCursor, 0xFFu << 24);
    w32(bt, kBtCursor, 0xFFu << 24);
    w32(bt, kBtCursor, 0xFFu << 24);
    w32(bt, kBtAddr, 0x03u << 24);
    w32(bt, kBtCursor, 0xFFu << 24);
    w32(bt, kBtCursor, 0xFFu << 24);
    w32(bt, kBtCursor, 0xFFu << 24);
}

inline void bt458_load_palette(uintptr_t bt, bool rgb332) {
    for (uint32_t i = 0; i < 256u; ++i) {
        const uint32_t c = rgb332 ? rgb332_palette(i) : (i * 0x010101u);
        w32(bt, kBtAddr, i << 24);
        w32(bt, kBtColorMap, ((c >> 16) & 0xFFu) << 24);
        w32(bt, kBtColorMap, ((c >> 8) & 0xFFu) << 24);
        w32(bt, kBtColorMap, (c & 0xFFu) << 24);
    }
}

// THC 32x32 2-bit hardware cursor (shared by cg6 and TCX; top-left 32x32 of 64x64 ARGB input)
inline bool thc_cursor_set(uintptr_t thc, const uint32_t* argb64x64, uint32_t hot_x, uint32_t hot_y,
                           int32_t& out_hot_x, int32_t& out_hot_y) {
    if (!argb64x64) return false;
    out_hot_x = static_cast<int32_t>(hot_x < 32u ? hot_x : 0u);
    out_hot_y = static_cast<int32_t>(hot_y < 32u ? hot_y : 0u);

    for (uint32_t y = 0; y < 32u; ++y) {
        uint32_t mask = 0, bits = 0;
        for (uint32_t x = 0; x < 32u; ++x) {
            const uint32_t px = argb64x64[y * 64u + x];
            const uint32_t a = (px >> 24) & 0xFFu;
            if (a >= 0x80u) {
                const uint32_t r = (px >> 16) & 0xFFu;
                const uint32_t g = (px >> 8) & 0xFFu;
                const uint32_t b = px & 0xFFu;
                const uint32_t luma = (r * 3u + g * 6u + b) / 10u;
                mask |= (0x80000000u >> x);
                if (luma >= 0x80u) bits |= (0x80000000u >> x);
            }
        }
        w32(thc, kThcCursMask + y * 4u, mask);
        w32(thc, kThcCursBits + y * 4u, bits);
    }
    return true;
}

inline bool thc_cursor_move(uintptr_t thc, int32_t x, int32_t y, int32_t hot_x, int32_t hot_y, bool visible) {
    if (!visible) {
        w32(thc, kThcCursXy, kThcCursOff);
        return true;
    }
    const uint32_t cx = static_cast<uint32_t>(x - hot_x) & 0xFFFFu;
    const uint32_t cy = static_cast<uint32_t>(y - hot_y) & 0xFFFFu;
    w32(thc, kThcCursXy, (cx << 16) | cy);
    return true;
}

struct Cg6Dev {
    FbDev base{};
    abi::IoRing* ring = nullptr;
    uintptr_t bt = 0;
    uintptr_t fhc = 0;
    uintptr_t thc = 0;
    uintptr_t fbc = 0;
    uintptr_t tec = 0;
    uint32_t rev = 0;
    int32_t hot_x = 0;
    int32_t hot_y = 0;
    uint64_t fills = 0;
    uint64_t copies = 0;
    uint64_t monos = 0;
};

struct TcxDev {
    FbDev base{};
    abi::IoRing* ring = nullptr;
    uintptr_t bt = 0;
    uintptr_t thc = 0;
    uintptr_t tec = 0;
    uintptr_t dfb8 = 0;
    uintptr_t dfb24 = 0;
    uintptr_t cplane = 0;
    size_t dfb8_bytes = 0;
    size_t dfb24_bytes = 0;
    uint32_t nat_width = 1024;
    uint32_t nat_height = 768;
    bool lowdepth = false;
    int32_t hot_x = 0;
    int32_t hot_y = 0;
};

extern Cg6Dev g_cg6;
extern TcxDev g_tcx;

FbDev* attach_cg6(abi::IoRing* ring, uintptr_t bt, uintptr_t fhc, uintptr_t thc, uintptr_t fbc, uintptr_t tec,
                  volatile uint32_t* ram, size_t ram_bytes, uint32_t width, uint32_t height);

FbDev* attach_tcx(abi::IoRing* ring, uintptr_t bt, uintptr_t thc, uintptr_t tec,
                  uintptr_t dfb8, size_t dfb8_bytes, uintptr_t dfb24, size_t dfb24_bytes,
                  uintptr_t cplane, uint32_t width, uint32_t height, bool lowdepth);

} // namespace fb::sun_sbus
