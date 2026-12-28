// Renoir GFX9 linear 2D textures and their image and sampler descriptors.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/amd-gcn/gcn_pipe_internal.h"

namespace fb::rdna {
namespace renoir_tex {
namespace P = gpu::pipe;

inline bool supported(const P::Texture& t) {
    if (t.target != abi::PipeTexTarget::k2D || P::stored_target(t) != t.target || t.depth != 1 ||
        t.first_layer || t.layers > 1 || t.samples != 1 || t.tiling || t.driver_zs || t.stencil ||
        !t.width || !t.height || t.width > 16384 || t.height > 16384 || !t.levels || t.levels > 15 ||
        (t.storage_fmt != P::PipeFmt::kNone && t.storage_fmt != t.fmt)) return false;
    const auto& f = P::fmt_info(t.fmt);
    const auto tf = gcn::pipe_priv::map_tex_fmt(t.fmt);
    return !f.compressed && f.kind != P::kDepth && f.bytes && !(f.bytes & (f.bytes - 1)) &&
           tf.valid && !tf.internal && tf.bpp == f.bytes;
}

// GFX9 AddrLib ComputeSurfaceLinearInfo: one 256-byte aligned pitch across
// the whole chain, levels directly below one another. Keep non-power-of-two
// chains in the pipe layout to avoid disagreement over mip height rounding.
inline uint32_t dim(uint32_t n, uint32_t level) { return n >> level ? n >> level : 1; }

inline uint32_t rows(const P::Texture& t, uint32_t levels) {
    uint32_t n = 0;
    for (uint32_t i = 0; i < levels; ++i) n += dim(t.height, i);
    return n;
}

inline uint32_t stride(const P::Texture& t) {
    return (t.width * P::fmt_info(t.fmt).bytes + 255u) & ~255u;
}

inline uint64_t size(FbDev*, const P::Texture& t) {
    if (t.levels < 2 || !supported(t) || (t.use & ~abi::kTexUseSampled) ||
        (t.width & (t.width - 1)) || (t.height & (t.height - 1)) ||
        !((t.width | t.height) >> (t.levels - 1))) return 0;
    return uint64_t(stride(t)) * rows(t, t.levels);
}

inline bool view(FbDev* b, const P::Texture& t, uint32_t level, P::TexelView& v) {
    const uint64_t bytes = size(b, t);
    if (!t.driver_layout || !bytes || level >= t.levels || t.mem.size < bytes ||
        !b->pixels || t.mem.vram >= b->vram_bytes || t.mem.size > b->vram_bytes - t.mem.vram ||
        (t.mem.vram < b->vram_heap_start && t.mem.vram + t.mem.size > b->vram_low_end)) return false;
    v = {};
    v.pitch = stride(t);
    v.off = t.mem.vram + uint64_t(v.pitch) * rows(t, level);
    v.width = dim(t.width, level);
    v.height = dim(t.height, level);
    v.slice = uint64_t(v.pitch) * v.height;
    v.fmt = t.fmt;
    return true;
}

inline bool transfer(FbDev* b, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y,
                     uint32_t w, uint32_t h, const void* src, void* dst) {
    P::TexelView v;
    if (layer || (!src && !dst) || !view(b, t, level, v) || x > v.width || w > v.width - x ||
        y > v.height || h > v.height - y) return false;
    if (!w || !h) return true;
    if (b->hw_wait_idle) b->hw_wait_idle(b);
    const uint32_t cpp = P::fmt_info(t.fmt).bytes;
    auto* base = reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(b->pixels)) + v.off + uint64_t(y) * v.pitch + x * cpp;
    const size_t bytes = w * cpp;
    for (uint32_t i = 0; i < h; ++i) {
        auto* row = base + size_t(i) * v.pitch;
        if (src) __builtin_memcpy(row, static_cast<const uint8_t*>(src) + i * bytes, bytes);
        else __builtin_memcpy(static_cast<uint8_t*>(dst) + i * bytes, row, bytes);
    }
    return true;
}
} // namespace renoir_tex

template <decltype(FbDev::pipe_tex_read) ReadZS = nullptr, decltype(FbDev::pipe_tex_write) WriteZS = nullptr>
inline void renoir_texture_attach(FbDev& b) {
    b.pipe_tex_linear = true;
    b.pipe_tex_row_align = 256;
    b.pipe_tex_size = renoir_tex::size;
    b.cpu_tex_view = renoir_tex::view;
    b.pipe_tex_read = [](FbDev* self, const gpu::pipe::Texture& t, uint32_t l, uint32_t z, uint32_t x,
                         uint32_t y, uint32_t w, uint32_t h, void* data) {
        if constexpr (ReadZS != nullptr) if (t.driver_zs) return ReadZS(self, t, l, z, x, y, w, h, data);
        return renoir_tex::transfer(self, t, l, z, x, y, w, h, nullptr, data);
    };
    b.pipe_tex_write = [](FbDev* self, const gpu::pipe::Texture& t, uint32_t l, uint32_t z, uint32_t x,
                          uint32_t y, uint32_t w, uint32_t h, const void* data) {
        if constexpr (WriteZS != nullptr) if (t.driver_zs) return WriteZS(self, t, l, z, x, y, w, h, data);
        return renoir_tex::transfer(self, t, l, z, x, y, w, h, data, nullptr);
    };
}

// T# followed by S#. A null destination performs the same checks before a draw.
inline bool renoir_texture(const gpu::pipe::TexBinding& tb, uint64_t mc, volatile uint32_t* desc) {
    namespace P = gpu::pipe;
    const auto& t = tb.tex;
    const auto& s = tb.samp;
    if (!renoir_tex::supported(t) || t.base_level || (mc & 255) || (mc >> 48) ||
        s.unnormalized || s.cube_faces || s.compare != abi::kPipeNone || s.max_aniso > 1 ||
        s.mip > abi::PipeMipFilter::kLinear || s.min > abi::PipeFilter::kLinear ||
        s.mag > abi::PipeFilter::kLinear) return false;
    const auto tf = gcn::pipe_priv::map_tex_fmt(t.fmt);
    const uint32_t pitch = t.driver_layout ? renoir_tex::stride(t) : P::linear_pitch(t, 0);
    if ((pitch & 255) || pitch < t.width * tf.bpp || pitch / tf.bpp > 65536) return false;
    const uint32_t last = s.mip == abi::PipeMipFilter::kNone ? 0 : t.max_level < t.levels ? t.max_level : t.levels - 1;
    if (last && !t.driver_layout) return false;
    const uint64_t bytes = t.driver_layout ? renoir_tex::size(nullptr, t) :
                           uint64_t(t.height - 1) * pitch + t.width * tf.bpp;
    if (!bytes || bytes > t.mem.size || bytes > (1ull << 48) - mc) return false;
    uint32_t sel = 0, wrap = 0;
    for (unsigned i = 0; i < 4; ++i) {
        if (t.swizzle[i] > abi::kPipeSwz1) return false;
        sel |= uint32_t(gcn::pipe_priv::compose_swz(tf.swz, t.swizzle[i])) << (3 * i);
    }
    for (unsigned i = 0; i < 3; ++i) {
        if (s.wrap[i] > abi::PipeWrap::kClamp) return false;
        if (s.wrap[i] == abi::PipeWrap::kClamp || s.wrap[i] == abi::PipeWrap::kClampToBorder)
            for (float c : s.border) if (c != 0) return false;
        wrap |= gcn::pipe_priv::map_wrap(s.wrap[i]) << (3 * i);
    }
    if (!desc) return true;
    // Linear single-level EPITCH counts texels. For mip chains it counts rows.
    const uint32_t extent = last ? renoir_tex::rows(t, t.levels) : pitch / tf.bpp;
    desc[0] = abi::cpu_to_le32(uint32_t(mc >> 8));
    desc[1] = abi::cpu_to_le32(uint32_t(mc >> 40) | (tf.data_fmt << 20) | (tf.num_fmt << 26));
    desc[2] = abi::cpu_to_le32((t.width - 1) | ((t.height - 1) << 14) | (4u << 28));
    desc[3] = abi::cpu_to_le32(sel | (last << 16) | (gcn::kGcnImgType2D << 28));
    desc[4] = abi::cpu_to_le32((extent - 1) << 13);
    desc[5] = abi::cpu_to_le32(last ? (t.levels - 1) << 28 : 0);
    desc[6] = 0;
    desc[7] = 0;

    auto lod = [](float x) { return !(x > 0) ? 0u : x < 15 ? uint32_t(x * 256) : 15u << 8; };
    const float bias = !(s.lod_bias > -16) ? (s.lod_bias == s.lod_bias ? -16 : 0) :
                       s.lod_bias > 16 ? 16 : s.lod_bias;
    const uint32_t mag = s.mag == abi::PipeFilter::kLinear, min = s.min == abi::PipeFilter::kLinear;
    const uint32_t mip = !last ? 0 : s.mip == abi::PipeMipFilter::kNearest ? 1 : 2;
    desc[8] = abi::cpu_to_le32(wrap | (1u << 31)); // COMPAT_MODE
    desc[9] = abi::cpu_to_le32(last ? lod(s.min_lod) | (lod(s.max_lod) << 12) : 0);
    desc[10] = abi::cpu_to_le32((uint32_t(int32_t(bias * 256)) & 0x3fff) | (mag << 20) | (min << 22) |
                                (mip << 26) | (3u << 30)); // FILTER_PREC_FIX, ANISO_OVERRIDE
    desc[11] = 0;
    return true;
}
} // namespace fb::rdna
