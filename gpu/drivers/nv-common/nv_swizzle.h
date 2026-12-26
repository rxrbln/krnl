// NVIDIA NV04-NV4x: the swizzled texture layout of the 3D engines
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace fb::nv {

// Address of texel (x, y, z) in a swizzled image of w x h x d (powers of two): the coordinates' bits interleaved
// x, y, z from bit 0 while each dimension has bits left (nv30_transfer.c swizzle3d_ptr)
inline uint32_t swizzle_index(uint32_t x, uint32_t y, uint32_t z, uint32_t w, uint32_t h, uint32_t d) {
    uint32_t v = 0, i = 0;
    for (w >>= 1, h >>= 1, d >>= 1; w | h | d;) {
        if (w) v |= (x & 1u) << i++, x >>= 1, w >>= 1;
        if (h) v |= (y & 1u) << i++, y >>= 1, h >>= 1;
        if (d) v |= (z & 1u) << i++, z >>= 1, d >>= 1;
    }
    return v;
}

} // namespace fb::nv
