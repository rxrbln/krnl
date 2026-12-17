// Programmable pipeline format table and linear texture layout
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/pipe.h"

namespace gpu::pipe {
namespace {

// Indexed by PipeFmt; bytes, comps, kind, compressed, bgra
constexpr FmtInfo kFmt[] = {
    {0, 0, kUnorm, false, false},                                                              // kNone
    {4, 4, kUnorm, false, true},  {4, 4, kUnorm, false, false}, {2, 3, kUnorm, false, false}, // B8G8R8A8, R8G8B8A8, B5G6R5
    {2, 4, kUnorm, false, false}, {2, 4, kUnorm, false, false}, {1, 1, kUnorm, false, false}, // B4G4R4A4, B5G5R5A1, R8
    {2, 2, kUnorm, false, false}, {8, 4, kFloat, false, false}, {16, 4, kFloat, false, false}, // R8G8, RGBA16F, RGBA32F
    {4, 1, kFloat, false, false}, {2, 1, kFloat, false, false}, {4, 4, kUnorm, false, false},  // R32F, R16F, R10G10B10A2
    {2, 1, kDepth, false, false}, {4, 2, kDepth, false, false}, {4, 1, kDepth, false, false},  // Z16, Z24S8, Z32F
    {8, 4, kUnorm, true, false},  {16, 4, kUnorm, true, false}, {16, 4, kUnorm, true, false},  // BC1, BC2, BC3
    {8, 2, kFloat, false, false}, {12, 3, kFloat, false, false}, {4, 2, kFloat, false, false}, // RG32F, RGB32F, RG16F
    {4, 4, kSnorm, false, false}, {4, 4, kUint, false, false},  {4, 4, kSint, false, false},   // RGBA8 snorm/uint/sint
    {4, 2, kUnorm, false, false}, {4, 2, kSnorm, false, false}, {8, 4, kUnorm, false, false},  // RG16 unorm/snorm, RGBA16
    {8, 4, kSnorm, false, false}, {4, 2, kSint, false, false},  {8, 4, kSint, false, false},   // RGBA16 snorm, RG16i, RGBA16i
    {4, 1, kUint, false, false},  {8, 2, kUint, false, false},  {12, 3, kUint, false, false},  // R32u .. RGB32u
    {16, 4, kUint, false, false}, {4, 1, kSint, false, false},  {8, 2, kSint, false, false},   // RGBA32u, R32i, RG32i
    {12, 3, kSint, false, false}, {16, 4, kSint, false, false}, {4, 4, kUscaled, false, false}, // RGB32i, RGBA32i, RGBA8us
    {4, 2, kSscaled, false, false}, {8, 4, kSscaled, false, false},                              // RG16ss, RGBA16ss
    {1, 1, kSnorm, false, false}, {2, 2, kSnorm, false, false}, {1, 1, kUint, false, false},   // R8 snorm, RG8 snorm, R8u
    {1, 1, kSint, false, false},  {2, 2, kUint, false, false},  {2, 2, kSint, false, false},   // R8i, RG8u, RG8i
    {2, 1, kUint, false, false},  {2, 1, kSint, false, false},  {4, 2, kUint, false, false},   // R16u, R16i, RG16u
    {8, 4, kUint, false, false},  {4, 4, kUnorm, false, false, true},                         // RGBA16u, RGBA8 sRGB
    {4, 4, kUnorm, false, true, true},  {8, 2, kDepth, false, false},                          // BGRA8 sRGB, Z32F S8X24
    {8, 4, kUnorm, true, false, true}, {16, 4, kUnorm, true, false, true}, {16, 4, kUnorm, true, false, true}, // BC1-3 sRGB
    {4, 3, kFloat, false, false}, {4, 3, kFloat, false, false},                                // R11G11B10F, R9G9B9E5
    {4, 4, kUint, false, false},                                                               // RGB10A2u
    {8, 1, kUnorm, true, false},  {8, 1, kSnorm, true, false},                                 // BC4
    {16, 2, kUnorm, true, false}, {16, 2, kSnorm, true, false},                                // BC5
    {2, 1, kUnorm, false, false}, {2, 1, kSnorm, false, false},                                // R16 unorm/snorm
    {16, 3, kFloat, true, false}, {16, 3, kFloat, true, false},                                // BC6H
    {16, 4, kUnorm, true, false}, {16, 4, kUnorm, true, false, true},                          // BC7, BC7 sRGB
    {1, 1, kUint, false, false},                                                               // S8 (stencil views)
    {8, 3, kUnorm, true, false},  {8, 3, kUnorm, true, false, true},                           // ETC2 RGB8, sRGB
    {8, 4, kUnorm, true, false},  {8, 4, kUnorm, true, false, true},                           // ETC2 RGB8 A1, sRGB
    {16, 4, kUnorm, true, false}, {16, 4, kUnorm, true, false, true},                          // ETC2 RGBA8, sRGB
    {8, 1, kUnorm, true, false},  {8, 1, kSnorm, true, false},                                 // EAC R11
    {16, 2, kUnorm, true, false}, {16, 2, kSnorm, true, false},                                // EAC RG11
};
static_assert(sizeof(kFmt) / sizeof(kFmt[0]) == static_cast<size_t>(PipeFmt::kCount));

uint32_t mip(uint32_t v, uint32_t l) { return (v >> l) ? (v >> l) : 1; }

// Texture formats packing components below byte granularity
bool packed32(PipeFmt f) { return f == PipeFmt::kR10G10B10A2Uint || f == PipeFmt::kR11G11B10Float || f == PipeFmt::kR9G9B9E5Float; }

} // namespace

const FmtInfo& fmt_info(PipeFmt f) { return kFmt[f < PipeFmt::kCount ? static_cast<uint32_t>(f) : 0]; }

bool fmt_is_texture(PipeFmt f) {
    if (f > PipeFmt::kNone && f <= PipeFmt::kBc3Unorm) return true;
    if (f >= PipeFmt::kCount || f == PipeFmt::kS8Uint) return false; // kS8Uint only views a depth/stencil texture
    if (packed32(f)) return true;
    // vertex-only: three whole components and scaled formats
    const FmtInfo& i = fmt_info(f);
    return (i.comps != 3 || i.bytes == 4 || i.compressed) && i.kind != kUscaled && i.kind != kSscaled;
}

bool fmt_view_ok(PipeFmt image, PipeFmt view) {
    const FmtInfo &i = fmt_info(image), &v = fmt_info(view);
    return image == view || (i.bytes && i.bytes == v.bytes && i.compressed == v.compressed && i.kind != kDepth && v.kind != kDepth &&
                             fmt_is_texture(view));
}

bool fmt_has_stencil(PipeFmt f) { return f == PipeFmt::kZ24UnormS8Uint || f == PipeFmt::kZ32FloatS8X24Uint; }

bool fmt_is_integer(PipeFmt f) { return fmt_info(f).kind == kUint || fmt_info(f).kind == kSint; }

bool fmt_is_texel(PipeFmt f) {
    return fmt_is_texture(f) || f == PipeFmt::kR32G32B32Float || f == PipeFmt::kR32G32B32Uint || f == PipeFmt::kR32G32B32Sint;
}

bool fmt_is_vertex(PipeFmt f) {
    if (f == PipeFmt::kNone || f >= PipeFmt::kCount || f == PipeFmt::kS8Uint) return false;
    const FmtInfo& i = fmt_info(f);
    return !i.compressed && i.kind != kDepth && f != PipeFmt::kB5G6R5Unorm && f != PipeFmt::kB4G4R4A4Unorm &&
           f != PipeFmt::kB5G5R5A1Unorm && (!packed32(f) || f == PipeFmt::kR11G11B10Float);
}

uint64_t level_bytes(PipeFmt f, uint32_t width, uint32_t height, uint32_t l) {
    const FmtInfo& i = fmt_info(f);
    const uint64_t w = mip(width, l), h = mip(height, l);
    if (i.compressed) return ((w + 3) / 4) * ((h + 3) / 4) * i.bytes;
    return w * h * i.bytes;
}

uint64_t linear_offset(const Texture& t, uint32_t level, uint32_t layer) {
    const bool is3d = t.target == abi::PipeTexTarget::k3D;
    uint64_t off = 0;
    for (uint32_t l = 0; l < level; ++l) off += level_bytes(t.fmt, t.width, t.height, l) * (is3d ? mip(t.depth, l) : t.depth);
    return (off + level_bytes(t.fmt, t.width, t.height, level) * layer) * t.samples;
}

uint64_t linear_size(PipeFmt f, abi::PipeTexTarget target, uint32_t w, uint32_t h, uint32_t depth, uint32_t levels,
                     uint32_t samples) {
    Texture t;
    t.fmt = f, t.target = target, t.samples = samples, t.width = w, t.height = h, t.depth = depth ? depth : 1;
    return linear_offset(t, levels, 0);
}

const float (*sample_positions(uint32_t samples))[2] {
    static constexpr float k1[][2] = {{0.5f, 0.5f}};
    static constexpr float k2[][2] = {{0.75f, 0.75f}, {0.25f, 0.25f}};
    static constexpr float k4[][2] = {{0.375f, 0.125f}, {0.875f, 0.375f}, {0.125f, 0.625f}, {0.625f, 0.875f}};
    static constexpr float k8[][2] = {{0.5625f, 0.3125f}, {0.4375f, 0.6875f}, {0.8125f, 0.5625f}, {0.3125f, 0.1875f},
                                      {0.1875f, 0.8125f}, {0.0625f, 0.4375f}, {0.6875f, 0.9375f}, {0.9375f, 0.0625f}};
    static constexpr float k16[][2] = {
        {0.5625f, 0.5625f}, {0.4375f, 0.3125f}, {0.3125f, 0.6250f}, {0.7500f, 0.4375f},
        {0.1875f, 0.3750f}, {0.6250f, 0.8125f}, {0.8125f, 0.6875f}, {0.6875f, 0.1875f},
        {0.3750f, 0.8750f}, {0.5000f, 0.0625f}, {0.2500f, 0.1250f}, {0.1250f, 0.7500f},
        {0.0000f, 0.5000f}, {0.9375f, 0.2500f}, {0.8750f, 0.9375f}, {0.0625f, 0.0000f}};
    return samples == 2 ? k2 : samples == 4 ? k4 : samples == 8 ? k8 : samples == 16 ? k16 : k1;
}

namespace {
const uint8_t* device_pattern(const abi::PipeCaps& c, uint32_t samples) {
    const uint32_t k = samples == 2 ? 0 : samples == 4 ? 1 : samples == 8 ? 2 : samples == 16 ? 3 : 4;
    if (k > 3) return nullptr;
    for (uint32_t i = 0; i < samples; ++i)
        if (c.sample_pos[k][i]) return c.sample_pos[k];
    return nullptr;
}
} // namespace

void sample_position(const abi::PipeCaps& c, uint32_t samples, uint32_t i, float xy[2]) {
    if (const uint8_t* p = device_pattern(c, samples)) {
        xy[0] = static_cast<float>(p[i] & 0xf) / 16.0f, xy[1] = static_cast<float>(p[i] >> 4) / 16.0f;
        return;
    }
    xy[0] = sample_positions(samples)[i][0], xy[1] = sample_positions(samples)[i][1];
}

BlitSpan blit_span(const Blit& b, uint32_t axis, uint32_t dst_size, uint32_t src_size) {
    const int64_t d0 = b.dst[axis], d1 = b.dst[axis + 2], s0 = b.src[axis], s1 = b.src[axis + 2];
    if (d0 == d1 || s0 == s1) return {};
    const uint32_t clip = axis ? b.clip.y : b.clip.x;
    const int64_t end = int64_t{clip} + (axis ? b.clip.h : b.clip.w);
    int64_t p0 = d0 < d1 ? d0 : d1, p1 = d0 < d1 ? d1 : d0;
    p0 = p0 < clip ? clip : p0, p1 = p1 > end ? end : p1;
    if (p1 > dst_size) p1 = dst_size;
    const double scale = static_cast<double>(s1 - s0) / static_cast<double>(d1 - d0); // edges up to INT_MAX stay exact
    const auto at = [&](double p) { return static_cast<double>(s0) + (p - static_cast<double>(d0)) * scale; };
    const auto in = [&](int64_t p) { const double s = at(static_cast<double>(p) + 0.5); return s >= 0.0 && s < src_size; };
    while (p0 < p1 && !in(p0)) ++p0;
    while (p0 < p1 && !in(p1 - 1)) --p1;
    if (p0 >= p1) return {};
    return {static_cast<uint32_t>(p0), static_cast<uint32_t>(p1), static_cast<float>(at(static_cast<double>(p0))),
            static_cast<float>(at(static_cast<double>(p1)))};
}

BlitSteps blit_steps(const Blit& b, uint32_t axis, uint32_t p0, uint32_t p1, uint32_t src_size) {
    int64_t d0 = b.dst[axis], d1 = b.dst[axis + 2], s0 = b.src[axis], s1 = b.src[axis + 2];
    if (d0 > d1) d0 = b.dst[axis + 2], d1 = b.dst[axis], s0 = b.src[axis + 2], s1 = b.src[axis];
    const bool down = s0 > s1; // counted from the end that reads the lowest texel
    const uint64_t div = 2 * static_cast<uint64_t>(d1 - d0), len = static_cast<uint64_t>(down ? s0 - s1 : s1 - s0);
    const int64_t origin = down ? int64_t{p1} - 1 : p0;
    const uint64_t half = 2 * static_cast<uint64_t>(down ? d1 - 1 - origin : origin - d0) + 1;
    // half * len / div without 128 bit products
    uint64_t quot = 0, rest = 0;
    for (uint32_t i = 64; i--;) {
        quot *= 2, rest *= 2;
        if (half >> i & 1) quot += len / div, rest += len % div;
        for (; rest >= div; rest -= div) ++quot;
    }
    uint32_t shift = 0;
    while ((div >> shift) * (uint64_t{src_size} + 1) > 0xffffffffu) ++shift;
    return {static_cast<int32_t>(origin), static_cast<int32_t>((down ? s1 : s0) + static_cast<int64_t>(quot)),
            static_cast<uint32_t>(2 * len >> shift), static_cast<uint32_t>(rest >> shift), static_cast<uint32_t>(div >> shift)};
}

} // namespace gpu::pipe
