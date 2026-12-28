// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include <stdint.h>

namespace fb::rdna::renoir_layout {
// GC 9.3, four pipes, two RBs, single sample, no XOR or mip chain.
// The clear/expand path uses an oversized triangle up to 8192 pixels.
constexpr bool supported(uint32_t w, uint32_t h) {
    return w && h && w <= 8192 && h <= 8192;
}
constexpr uint32_t align(uint32_t n, uint32_t a) { return (n + a - 1) & ~(a - 1); }
constexpr uint32_t kAlign = 65536;

// Z-only HTILE has a dword per 8x8 region. Pad the 512x256 block
// array for the non-XOR RB mask. The base is over-aligned to 64 KiB.
constexpr uint32_t htile_bytes(uint32_t w, uint32_t h) {
    if (!supported(w, h)) return 0;
    return align(((w + 511) / 512) * ((h + 255) / 256) * 8192, 32768);
}

struct Color {
    uint32_t pitch, pixels, dcc;
    constexpr uint32_t bytes() const { return pixels + dcc; }
};
// SW_64KB_S BGRA8 has 128x128 data tiles. DCC stores a byte for
// each 8x8 region in independent 512x512 metadata blocks.
constexpr Color color(uint32_t w, uint32_t h) {
    if (!supported(w, h)) return {};
    const uint32_t pitch = align(w, 128) * 4;
    const uint32_t blocks = ((w + 511) / 512) * ((h + 511) / 512);
    return {pitch, pitch * align(h, 128), align(blocks * 4096, kAlign)};
}
constexpr bool display(uint32_t w, uint32_t h, uint32_t pitch) {
    return supported(w, h) && pitch >= w * 4 && pitch <= 65536 && !(pitch & 255);
}
}
