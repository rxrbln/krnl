// NVIDIA RIVA TNT to GeForce4 (NV04-NV2x): swizzled texture levels and the places of surfaces the 3D engines draw to
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/nv-riva/riva_internal.h"

#include "core/shader/fmath.h"
#include "drivers/common/fixed_util.h"
#include "drivers/nv-common/nv_swizzle.h"

namespace fb::riva {

inline bool is_depth(PipeFmt f) { return f == PipeFmt::kZ16Unorm || f == PipeFmt::kZ24UnormS8Uint; }
inline uint32_t tile_zeta(PipeFmt f) { return f == PipeFmt::kZ16Unorm ? kZetaZ16 : f == PipeFmt::kZ24UnormS8Uint ? kZetaZ24s8 : 0u; }

// Levels as the 3D engines find them from the base: one after the other, those above 16 bytes 64 byte aligned; a 3D
// level is one swizzled box of its w x h x d (nouveau nv30_miptree.c for NV3x, UNVERIFIED on NV2x)
struct Layout {
    uint32_t cpp = 0, levels = 0, bytes = 0;
    uint32_t off[kMaxLevels + 1] = {};
    bool init(PipeFmt fmt, uint32_t w, uint32_t h, uint32_t n, uint32_t d = 1) {
        cpp = pipe::fmt_info(fmt).bytes, levels = n;
        if (!fixed::pow2(w) || !fixed::pow2(h) || !fixed::pow2(d) || !n || n > kMaxLevels || (cpp != 2 && cpp != 4)) return false;
        uint32_t at = 0;
        for (uint32_t l = 0; l < n; ++l) {
            const uint32_t size = gpu::fmath::max(w >> l, 1u) * gpu::fmath::max(h >> l, 1u) * gpu::fmath::max(d >> l, 1u) * cpp;
            if (size > 16) at = fixed::align_to(at, 64);
            off[l] = at, at += size;
        }
        off[n] = at, bytes = fixed::align_to(at, 64);
        return true;
    }
    // NV2x cube maps: the faces +X -X +Y -Y +Z -Z one after the other, each with its levels, 128 byte aligned (xemu
    // NV2A_CUBEMAP_FACE_ALIGNMENT, UNVERIFIED)
    uint32_t face() const { return fixed::align_to(off[levels], 128); }
};

// Texel index of x, y in a swizzled image
inline uint32_t swizzle(uint32_t w, uint32_t h, uint32_t x, uint32_t y) { return nv::swizzle_index(x, y, 0, w, h, 1); }

// Where a surface is: linear rows, or a level of a swizzled texture
struct Place {
    uint32_t off = 0, pitch = 0, log2w = 0, log2h = 0;
    bool swz = false;
};
// Buffers of color_layout and the driver's depth layout take a tile region on their first use; touch false: a query
// that leaves the regions alone
inline bool place_of(RivaDev* d, const pipe::Surface& s, Place& p, bool touch = true) {
    const uint32_t cpp = pipe::fmt_info(s.fmt).bytes;
    const bool cube = s.target == abi::PipeTexTarget::kCube;
    if (s.target == abi::PipeTexTarget::k3D && s.depth > 1) return false; // a slice of a swizzled box is no swizzled image
    if ((s.tiling && s.tiling != kTilingRegion) || s.samples > 1 || s.layer >= (cube ? 6u : 1u) || s.mem.vram > UINT32_MAX || !s.width || !s.height) return false;
    if (s.pitch) {
        if (s.layer) return false;
        p.off = static_cast<uint32_t>(s.mem.vram), p.pitch = s.driver_zs ? tile_pitch(d, s.width * cpp) : s.pitch;
        if ((p.off & 63u) || (p.pitch & 63u) || p.pitch < s.width * cpp || p.pitch >= 65536) return false;
        if (touch && (s.tiling || s.driver_zs)) tile_touch(d, s.mem.vram, s.mem.size, p.pitch, s.driver_zs ? tile_zeta(s.fmt) : 0u);
        return true;
    }
    if (s.target == abi::PipeTexTarget::kRect || (is_depth(s.fmt) && (!fixed::pow2(s.tex_width) || !fixed::pow2(s.tex_height)))) { // linear depth and rectangles
        p.off = static_cast<uint32_t>(s.mem.vram), p.pitch = fixed::align_to(s.tex_width * cpp, 64);
        return !(p.off & 63u) && !s.level;
    }
    Layout l;
    if (!l.init(s.fmt, s.tex_width, s.tex_height, s.levels) || s.level >= s.levels) return false;
    p.off = static_cast<uint32_t>(s.mem.vram) + s.layer * (cube ? l.face() : 0u) + l.off[s.level], p.swz = true;
    p.log2w = fixed::log2_floor(s.width), p.log2h = fixed::log2_floor(s.height), p.pitch = s.width * cpp;
    return !(p.off & 63u);
}

} // namespace fb::riva
