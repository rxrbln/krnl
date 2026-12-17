// Intel Gen6 to Gen7.5 surface layouts: 2D mip levels, array slices, 3D textures and the layers of tiled targets
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// isl.c ISL_DIM_LAYOUT_GFX4_2D and GFX4_3D with HALIGN_4 / VALIGN_4, which count pixels, also for block formats.
// The hardware derives the distance of array slices itself: ARYSPC_LOD0 without further levels, ARYSPC_FULL otherwise.
// Sandy Bridge aligns textures of other formats to 2 rows and always has ARYSPC_FULL, with less padding.

#include "drivers/intel-common/render.h"

namespace fb::gen6 {

namespace {

namespace P = gpu::pipe;

constexpr uint32_t kAlign = 4, kStencilAlign = 8, kHizAlign = 8;

uint32_t align(uint32_t v, uint32_t a) { return (v + a - 1) / a * a; }
uint32_t block(const P::Texture& t) { return P::fmt_info(t.fmt).compressed ? 4 : 1; }
uint32_t aw(const P::Texture& t, uint32_t l, uint32_t a = kAlign) { return align(minify(t.width, l), a); }
uint32_t ah(const P::Texture& t, uint32_t l, uint32_t v) { return align(minify(t.height, l), v); }
uint32_t valign(const Device& d, const P::Texture& t) { return d.snb() && !P::fmt_info(t.fmt).compressed ? 2 : kAlign; }
bool is_3d(const P::Texture& t) { return t.target == abi::PipeTexTarget::k3D; }

// Array pitch with room for two levels and padding (ISL_ARRAY_PITCH_SPAN_FULL)
uint32_t full_rows(const Device& d, uint32_t height, uint32_t a) {
    return align(height, a) + align(minify(height, 1), a) + (d.snb() ? 11 : 12) * a;
}

// Size of a level in samples, which depth buffers interleave
struct SampleSize {
    uint32_t w, h;
    SampleSize(const P::Texture& t, uint32_t level) : w(minify(t.width, level)), h(minify(t.height, level)) {
        const auto n = static_cast<uint32_t>(__builtin_ctz(t.samples));
        if (n) w = align(w, 2) << ((n + 1) / 2), h = align(h, 2) << (n / 2);
    }
};

uint32_t hiz_pitch(const P::Texture& t) { return align(SampleSize(t, 0).w, 128); }

// Level l of a 3D texture has 2^l slices beside each other
uint32_t slice_rows(const P::Texture& t, uint32_t l) { return (minify(t.depth, l) + (1u << l) - 1) >> l; }

// Pixels of one slice, or of the whole 3D texture
void slice_size(const P::Texture& t, uint32_t ha, uint32_t va, uint32_t& w, uint32_t& h) {
    w = aw(t, 0, ha), h = ah(t, 0, va);
    if (is_3d(t)) {
        h = 0;
        for (uint32_t l = 0; l < t.levels; ++l) {
            const uint32_t n = minify(t.depth, l), across = n < 1u << l ? n : 1u << l;
            w = aw(t, l, ha) * across > w ? aw(t, l, ha) * across : w;
            h += ah(t, l, va) * slice_rows(t, l);
        }
    } else if (t.levels > 1) {
        const uint32_t below = aw(t, 1, ha) + (t.levels > 2 ? aw(t, 2, ha) : 0);
        uint32_t right = 0;
        for (uint32_t l = 2; l < t.levels; ++l) right += ah(t, l, va);
        w = below > w ? below : w;
        h += right > ah(t, 1, va) ? right : ah(t, 1, va);
    }
}

// First element of a level in its array slice, or of a slice of a 3D texture
TexPos level_pos(const P::Texture& t, const TexLayout& y, uint32_t level, uint32_t slice) {
    TexPos p;
    const uint32_t bw = block(t);
    if (is_3d(t)) {
        for (uint32_t l = 0; l < level; ++l) p.y += ah(t, l, y.valign) * slice_rows(t, l);
        p.x = (slice & ((1u << level) - 1)) * aw(t, level, y.halign), p.y += (slice >> level) * ah(t, level, y.valign);
    }
    for (uint32_t l = 0; l < level && !is_3d(t); ++l) {
        if (l == 1) p.x += aw(t, 1, y.halign);
        else p.y += ah(t, l, y.valign);
    }
    p.x /= bw, p.y /= bw;
    return p;
}

} // namespace

TexLayout tex_layout(const Device& d, const P::Texture& t) {
    TexLayout y;
    const uint32_t v = valign(d, t);
    const uint32_t bw = block(t), bytes = P::fmt_info(t.fmt).bytes;
    uint32_t w, h;
    slice_size(t, kAlign, v, w, h);
    y.mip_rows = !is_3d(t) && (t.levels > 1 || d.snb());
    y.qpitch = (y.mip_rows ? full_rows(d, t.height, v) : ah(t, 0, v)) / bw;
    y.valign = static_cast<uint8_t>(v);
    y.pitch = align(w / bw * bytes, 64);
    y.bytes = uint64_t{y.pitch} * (uint64_t{y.qpitch} * (layer_count(t) - 1) + h / bw);
    return y;
}

TexImage tex_image(const Device& d, const P::Texture& t, const TexLayout& y, uint32_t level, uint32_t slice) {
    const TexPos p = native_pos(d, t, y, level, slice);
    return {uint64_t{p.y} * y.pitch + uint64_t{p.x} * P::fmt_info(t.fmt).bytes, y.pitch};
}

// Y tiles have 128 bytes x 32 rows, the W tiles of stencil 64 bytes x 64 rows. 1D colour stays linear. The alignments are
// those of "Alignment Unit Size" in the Ivy Bridge PRM; depth and stencil always have room for a second level between layers.
TexLayout native_layout(const Device& d, const P::Texture& t, ShadowKind kind, uint32_t bytes) {
    if (d.snb()) return {};
    const bool color = kind == ShadowKind::kColor;
    if (color && is_1d(t)) return tex_layout(d, t);
    TexLayout y;
    y.tiled = true, y.w_tiled = kind == ShadowKind::kStencil, y.volume = is_3d(t);
    if (y.w_tiled) y.halign = y.valign = kStencilAlign;
    if (kind == ShadowKind::kDepth && bytes == 2) y.halign = 8;
    uint32_t w, h;
    slice_size(t, y.halign, y.valign, w, h);
    const uint32_t bw = block(t);
    uint64_t rows = h / bw;
    if (y.volume) {
        y.qpitch = ah(t, 0, y.valign) / bw;
    } else {
        y.mip_rows = !color || t.levels > 1;
        y.qpitch = (y.mip_rows ? full_rows(d, t.height, y.valign) : h) / bw;
        rows += uint64_t{y.qpitch} * (layer_count(t) - 1);
    }
    y.pitch = y.w_tiled ? align(w, 64) * 2 : align(w / bw * bytes, 128);
    if (y.pitch <= hw_caps(d).max_pitch) y.bytes = y.w_tiled ? (rows + 63) / 64 * 32 * y.pitch : (rows + 31) / 32 * 32 * y.pitch;
    return y;
}

TexPos native_pos(const Device&, const P::Texture& t, const TexLayout& y, uint32_t level, uint32_t slice) {
    TexPos p = level_pos(t, y, level, slice);
    if (!is_3d(t)) p.y += slice * y.qpitch;
    return p;
}

// Hierarchical depth of Haswell: 16 bytes for 8 x 4 samples in Y tiles. The hardware derives everything from the depth buffer.
// Haswell PRM, "Hierarchical Depth Buffer": the distance of layers is that of depth with an alignment of 8, halved.
uint64_t hiz_size(const Device& d, const P::Texture& t) {
    if (d.snb() || is_3d(t)) return 0;
    const uint64_t rows = align(full_rows(d, SampleSize(t, 0).h, kHizAlign) * layer_count(t) / 2, kHizAlign);
    return (rows + 31) / 32 * 32 * hiz_pitch(t);
}

// Operations cover whole blocks of 8 x 4 samples. For level 0 the depth buffer is enlarged to them, which must not move its
// layers; smaller levels have to consist of such blocks (crocus has the same rule).
bool hiz_place(const Device& d, const P::Texture& t, uint32_t level, HizSurf& out) {
    const auto [w, h] = SampleSize(t, level);
    const uint32_t tall = align(h, 4);
    if (level ? w % 8 || h % 4 : layer_count(t) > 1 && (full_rows(d, tall, kAlign) != full_rows(d, h, kAlign) ||
                                                       full_rows(d, tall, kHizAlign) != full_rows(d, h, kHizAlign)))
        return false;
    out.pitch = hiz_pitch(t), out.qpitch = full_rows(d, SampleSize(t, 0).h, kHizAlign);
    return true;
}

// Depth and stencil buffers with several layers always have room for a second level.
uint32_t target_rows(const Device& d, ShadowKind kind, uint32_t height) {
    return kind == ShadowKind::kColor && !d.snb() ? align(height, kAlign) : full_rows(d, height, kind == ShadowKind::kStencil ? kStencilAlign : kAlign);
}

// Layers do not start at tile rows, so the surface state selects one.
HwSurf layer_of(HwSurf s, uint32_t layer) {
    s.layer += layer, s.depth = 1;
    return s;
}

} // namespace fb::gen6
