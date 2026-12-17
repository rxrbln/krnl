// Intel Xe (DG1) surface layouts: Gfx9 2D and 1D mip levels, array slices and the layers of tiled targets
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// isl.c isl_calc_phys_slice0_extent_sa_gfx4_2d, get_image_offset_sa_gfx4_2d with HALIGN_4 / VALIGN_4 in elements
// (isl_gfx9_choose_image_alignment_el, aux disabled, linear); 3D textures are arrays of their slices.

#include "drivers/intel-common/render.h"

namespace fb::xe {

namespace {

namespace P = gpu::pipe;

uint32_t align(uint32_t v, uint32_t a) { return (v + a - 1) / a * a; }
uint32_t block(const P::Texture& t) { return P::fmt_info(t.fmt).compressed ? 4 : 1; }
uint32_t aw(const P::Texture& t, uint32_t l, uint32_t a = 4) { return align(minify(t.width, l), a * block(t)); }
uint32_t ah(const P::Texture& t, uint32_t l, uint32_t a = 4) { return align(minify(t.height, l), a * block(t)); }

// Level 1 is below level 0, the others are in a column on its right
void slice_size(const P::Texture& t, uint32_t ha, uint32_t va, uint32_t& sw, uint32_t& sh) {
    sw = t.width, sh = t.height;
    if (t.levels < 2) return;
    const uint32_t bottom = aw(t, 1, ha) + (t.levels > 2 ? aw(t, 2, ha) : 0);
    uint32_t right = ah(t, 0, va);
    for (uint32_t l = 2; l < t.levels; ++l) right += ah(t, l, va);
    const uint32_t left = ah(t, 0, va) + ah(t, 1, va);
    sw = aw(t, 0, ha) > bottom ? aw(t, 0, ha) : bottom;
    sh = left > right ? left : right;
}
uint32_t slices(const P::Texture& t) { return t.target == abi::PipeTexTarget::k3D ? t.depth : layer_count(t); }

} // namespace

TexLayout tex_layout(const Device&, const P::Texture& t) {
    TexLayout y;
    const uint32_t bw = block(t), bytes = P::fmt_info(t.fmt).bytes;
    if (is_1d(t)) { // GFX9_1D: levels side by side, aligned to 64 elements, QPitch in elements (isl_get_qpitch)
        for (uint32_t l = 0; l < t.levels; ++l) y.qpitch += align(minify(t.width, l), 64);
        y.pitch = y.qpitch * bytes, y.bytes = uint64_t{y.pitch} * layer_count(t);
        return y;
    }
    uint32_t sw, sh;
    slice_size(t, 4, 4, sw, sh);
    y.qpitch = align(sh, 4 * bw) / bw;
    y.pitch = align((sw + bw - 1) / bw * bytes, 64);
    y.bytes = uint64_t{y.pitch} * y.qpitch * slices(t);
    return y;
}

TexImage tex_image(const Device&, const P::Texture& t, const TexLayout& y, uint32_t level, uint32_t slice) {
    const uint32_t bw = block(t), bytes = P::fmt_info(t.fmt).bytes;
    uint32_t x = 0, row = 0;
    if (is_1d(t)) {
        for (uint32_t k = 0; k < level; ++k) x += align(minify(t.width, k), 64);
        return {uint64_t{slice} * y.pitch + uint64_t{x} * bytes, align(minify(t.width, level) * bytes, 64)};
    }
    for (uint32_t k = 0; k < level; ++k) {
        if (k == 1) x += aw(t, 1);
        else row += ah(t, k);
    }
    return {(uint64_t{slice} * y.qpitch + row / bw) * y.pitch + uint64_t{x / bw} * bytes, y.pitch};
}

// Y tiles have 128 bytes x 32 rows. 1D colour stays linear, 1D depth is laid out as 2D (isl_surf_choose_dim_layout); the
// alignments are those of isl_gfx12_choose_image_alignment_el.
TexLayout native_layout(const Device& d, const P::Texture& t, ShadowKind kind, uint32_t bytes) {
    constexpr uint32_t kTileBytes = 128, kTileRows = 32;
    if (kind == ShadowKind::kColor && is_1d(t)) return tex_layout(d, t);
    TexLayout y;
    y.tiled = true;
    if (kind == ShadowKind::kColor && bytes == 4) y.halign = 8; // GEN_BUG_1406667188: subspan combining with levels
    if (kind == ShadowKind::kDepth) y.halign = 8, y.valign = bytes == 2 ? 8 : 4;
    if (kind == ShadowKind::kStencil) y.halign = 16, y.valign = 8;
    const uint32_t bw = block(t);
    uint32_t sw, sh;
    slice_size(t, y.halign, y.valign, sw, sh);
    y.qpitch = align(sh, y.valign * bw) / bw;
    if (t.target == abi::PipeTexTarget::k3D) y.qpitch = align(y.qpitch, kTileRows); // Surface QPitch of tiled volumes
    y.pitch = align((sw + bw - 1) / bw * bytes, kTileBytes);
    const uint64_t rows = (uint64_t{y.qpitch} * slices(t) + kTileRows - 1) / kTileRows * kTileRows;
    if (y.pitch <= hw_caps(d).max_pitch) y.bytes = y.pitch * rows;
    return y;
}

TexPos native_pos(const Device&, const P::Texture& t, const TexLayout& y, uint32_t level, uint32_t slice) {
    TexPos p;
    if (!y.tiled) { // 1D: QPitch counts elements
        for (uint32_t k = 0; k < level; ++k) p.x += align(minify(t.width, k), 64);
        p.y = slice;
        return p;
    }
    const uint32_t bw = block(t);
    for (uint32_t k = 0; k < level; ++k) {
        if (k == 1) p.x += aw(t, 1, y.halign);
        else p.y += ah(t, k, y.valign);
    }
    p.x /= bw, p.y = p.y / bw + slice * y.qpitch;
    return p;
}

uint32_t target_rows(const Device&, ShadowKind, uint32_t height) { return align(height, 32); }

const HwCaps& hw_caps(const Device&) {
    static constexpr HwCaps kCaps = {.samples = 1 | 2 | 4 | 8 | 16, .system_copies = true, .storage_range = 0xfffffffcu, .gfx_stores = true,
                                     .sample_shading = true, .bptc = true, .etc2 = true, .multi_viewport = true, .cull_distance = true,
                                     .stencil_views = true, .empty_samples = true, .tessellation = true, .vertex_streams = gpu::shader::kMaxVertexStreams,
                                     .native_layout = true};
    return kCaps;
}

HwSurf layer_of(HwSurf s, uint32_t layer) {
    if (s.native) return s.layer += layer, s.depth = 1, s;
    s.addr += uint64_t{layer} * s.pitch * s.qpitch * (s.interleaved || s.samples == 1 ? 1 : s.samples);
    s.bytes /= s.depth, s.depth = 1;
    return s;
}

} // namespace fb::xe
