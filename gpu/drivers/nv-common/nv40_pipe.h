// NVIDIA NV30 (Rankine) and NV40 (Curie) pipe layer over nv40_3d.h, shared by nv-curie and the PS3 RSX: caps and
// formats, shaders and fragment program variants, texture and depth layouts, draws and clears of gpu::pipe states
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// The device D is the one of nv40_3d.h with two members more: `FbDev base` as its first member (the FbDev the hooks
// get) and `nv40::PipeCtx p3d`. One hook more, found by argument-dependent lookup:
//   void fp_arena(const D*, uint32_t& off, uint32_t& bytes): video memory the fragment programs of draws cycle
//   through, 64-byte aligned; its parts are reused behind base.hw_fence / hw_fence_passed.
// Render targets are linear rows (pitch and offset multiples of 64 bytes); textures are swizzled when every size is a
// power of two, else linear rows of one pitch for all levels (nv30_miptree.c); depth buffers are linear rows of the
// hardware's words (Z24S8: depth << 8 | stencil).

#pragma once

#include "core/mem.h"
#include "core/pipe.h"
#include "core/util/prim_aa.h"
#include "core/util/sw_fmt.h"
#include "drivers/fb_drv.h"
#include "drivers/nv-common/fp/fp.h"
#include "drivers/nv-common/fp/isa.h"
#include "drivers/nv-common/nv40_3d.h"
#include "drivers/nv-common/vp/isa.h"
#include "drivers/nv-common/vp/vp.h"

namespace fb::nv40 {

namespace P = gpu::pipe;
namespace S = gpu::shader;
using abi::PipeFmt;
namespace fp = nv::fp;
namespace vp = nv::vp;

// ---- formats ----

// Colour targets of nv30_format.c nv30_format_table; float ones NV4x only (mesa ce9770d28d1, rsx-3d-features.md)
inline uint32_t rt_color(PipeFmt f, bool r8_as_b8, bool curie) {
    switch (f) {
    case PipeFmt::kB8G8R8A8Unorm: return kRtA8R8G8B8;
    case PipeFmt::kB5G6R5Unorm: return kRtR5G6B5;
    case PipeFmt::kR8Unorm: return r8_as_b8 ? kRtB8 : 0u;
    case PipeFmt::kR8G8Unorm: return r8_as_b8 ? kRtG8B8 : 0u;
    case PipeFmt::kR16G16B16A16Float: return curie ? kRtA16B16G16R16F : 0u;
    case PipeFmt::kR32G32B32A32Float: return curie ? kRtA32B32G32R32F : 0u;
    case PipeFmt::kR32Float: return curie ? kRtR32F : 0u;
    default: return 0;
    }
}
constexpr bool rt_float(uint32_t code) { return code == kRtA16B16G16R16F || code == kRtA32B32G32R32F || code == kRtR32F; }
constexpr bool rt_fp32(uint32_t code) { return code == kRtA32B32G32R32F || code == kRtR32F; }
inline uint32_t rt_zeta(PipeFmt f) { return f == PipeFmt::kZ16Unorm ? kRtZ16 : f == PipeFmt::kZ24UnormS8Uint ? kRtZ24S8 : 0u; }
// Multisampled targets: the 8-bit and 16-bit colours the resolve reads, depth (float and B8 / G8B8 ones not offered)
inline bool ms_format(PipeFmt f) { return f == PipeFmt::kB8G8R8A8Unorm || f == PipeFmt::kB5G6R5Unorm || rt_zeta(f); }

// A texture format: hardware code, bytes per texel and per element of the GPU's byte order, the hardware component
// (0 = the lowest bits of a texel) of each of R, G, B, A, or kComp0 / kComp1 for the constants
constexpr uint8_t kComp0 = 4, kComp1 = 5;
struct TexFmt {
    uint32_t code = 0, bpp = 0, elem = 0;
    uint8_t comp[4] = {};
    bool filter = true;
    bool srgb = false;  // TEX_WRAP kTexWrapSrgb
    bool block = false; // DXT: bpp per 4x4 block, its bytes in memory order on every GPU (rpcs3 copies them unchanged)
    bool sign = false;  // TEX_FILTER SIGNED_BLUE / GREEN / RED / ALPHA (bits 28-31): two's complement components
};
inline bool tex_format(PipeFmt f, bool curie, TexFmt& t) {
    auto set = [&](uint32_t code, uint32_t bpp, uint32_t elem, uint8_t r, uint8_t g, uint8_t b, uint8_t a, bool filter = true) {
        t.code = code, t.bpp = bpp, t.elem = elem, t.comp[0] = r, t.comp[1] = g, t.comp[2] = b, t.comp[3] = a, t.filter = filter;
        return true;
    };
    switch (f) {
    case PipeFmt::kB8G8R8A8Unorm: return set(kTexA8R8G8B8, 4, 4, 2, 1, 0, 3);
    case PipeFmt::kR8G8B8A8Unorm: return set(kTexA8R8G8B8, 4, 4, 0, 1, 2, 3);
    case PipeFmt::kB8G8R8A8Srgb: return t.srgb = true, set(kTexA8R8G8B8, 4, 4, 2, 1, 0, 3);
    case PipeFmt::kR8G8B8A8Srgb: return t.srgb = true, set(kTexA8R8G8B8, 4, 4, 0, 1, 2, 3);
    case PipeFmt::kB5G6R5Unorm: return set(kTexR5G6B5, 2, 2, 2, 1, 0, kComp1);
    case PipeFmt::kB4G4R4A4Unorm: return set(kTexA4R4G4B4, 2, 2, 2, 1, 0, 3);
    case PipeFmt::kB5G5R5A1Unorm: return set(kTexA1R5G5B5, 2, 2, 2, 1, 0, 3);
    case PipeFmt::kR8Unorm: return set(kTexL8, 1, 1, 0, kComp0, kComp0, kComp1);
    case PipeFmt::kR8G8Unorm: return set(kTexA8L8, 2, 2, 0, 3, kComp0, kComp1);
    // NV4x filters half floats, not 32-bit floats (nv30_texture.c "can't filter 32-bit float formats")
    // r, g, b, a in memory are components 2, 1, 0, 3 as in A8R8G8B8 (nv30_format.c:257,259)
    case PipeFmt::kR16G16B16A16Float: return curie && set(kTexRgba16F, 8, 2, 2, 1, 0, 3);
    case PipeFmt::kR32G32B32A32Float: return curie && set(kTexRgba32F, 16, 4, 2, 1, 0, 3, false);
    case PipeFmt::kR32Float: return curie && set(kTexR32F, 4, 4, 2, kComp0, kComp0, kComp1, false);
    // the first half in component 1, the second in 2 (RSX: "red in g and green in r", ps3 Mesa 4cd93387a13; NV40-wide
    // 007f388e13a); the G70's remap unit applies it, the RSX's program (identity remap)
    case PipeFmt::kR16G16Float: return curie && set(kTexRg16F, 4, 2, 1, 2, kComp0, kComp1);
    // signed: all four SIGNED bits as Mesa's SSSS (nv30_format.c:196, 215-245)
    case PipeFmt::kR8G8B8A8Snorm: return t.sign = true, set(kTexA8R8G8B8, 4, 4, 0, 1, 2, 3);
    case PipeFmt::kR8G8Snorm: return t.sign = true, set(kTexA8L8, 2, 2, 0, 3, kComp0, kComp1);
    case PipeFmt::kR8Snorm: return t.sign = true, set(kTexL8, 1, 1, 0, kComp0, kComp0, kComp1);
    // X16: the value in component 1 (nv30_format.c:250-253 R16_*: source 1; ps3 Mesa 39a822a2a93 "in g and a")
    case PipeFmt::kR16Unorm: return set(kTexA16, 2, 2, 1, kComp0, kComp0, kComp1);
    case PipeFmt::kR16Snorm: return t.sign = true, set(kTexA16, 2, 2, 1, kComp0, kComp0, kComp1);
    // DXT1/3/5 as A8R8G8B8 (nv30_format.c:233-240)
    case PipeFmt::kBc1Unorm: return t.block = true, set(kTexDxt1, 8, 1, 2, 1, 0, 3);
    case PipeFmt::kBc2Unorm: return t.block = true, set(kTexDxt3, 16, 1, 2, 1, 0, 3);
    case PipeFmt::kBc3Unorm: return t.block = true, set(kTexDxt5, 16, 1, 2, 1, 0, 3);
    case PipeFmt::kBc1Srgb: return t.block = t.srgb = true, set(kTexDxt1, 8, 1, 2, 1, 0, 3);
    case PipeFmt::kBc2Srgb: return t.block = t.srgb = true, set(kTexDxt3, 16, 1, 2, 1, 0, 3);
    case PipeFmt::kBc3Srgb: return t.block = t.srgb = true, set(kTexDxt5, 16, 1, 2, 1, 0, 3);
    default: return false;
    }
}

// NV3x TEX_FORMAT codes (bits 8-15) of the swizzled and the rectangle (linear) layout (rnndb, nv30_format.c)
inline uint32_t nv30_tex_code(PipeFmt f, bool rect) {
    switch (f) {
    case PipeFmt::kB8G8R8A8Unorm: case PipeFmt::kR8G8B8A8Unorm: case PipeFmt::kB8G8R8A8Srgb: case PipeFmt::kR8G8B8A8Srgb:
    case PipeFmt::kR8G8B8A8Snorm:
        return rect ? 0x12 : 0x06;
    case PipeFmt::kB5G6R5Unorm: return rect ? 0x11 : 0x05;
    case PipeFmt::kB4G4R4A4Unorm: return rect ? 0x1d : 0x04;
    case PipeFmt::kB5G5R5A1Unorm: return rect ? 0x10 : 0x02;
    case PipeFmt::kR8Unorm: case PipeFmt::kR8Snorm: return rect ? 0x13 : 0x00;
    case PipeFmt::kR8G8Unorm: case PipeFmt::kR8G8Snorm: return rect ? 0x20 : 0x1a;
    case PipeFmt::kZ24UnormS8Uint: return rect ? 0x2b : 0x2a;
    case PipeFmt::kZ16Unorm: return rect ? 0x2d : 0x2c;
    case PipeFmt::kR16Unorm: case PipeFmt::kR16Snorm: return rect ? 0x35 : 0x32; // A16 (rnndb nv_3ddefs.xml:210-211)
    case PipeFmt::kBc1Unorm: case PipeFmt::kBc1Srgb: return rect ? ~0u : 0x0c;
    case PipeFmt::kBc2Unorm: case PipeFmt::kBc2Srgb: return rect ? ~0u : 0x0e;
    case PipeFmt::kBc3Unorm: case PipeFmt::kBc3Srgb: return rect ? ~0u : 0x0f;
    default: return ~0u;
    }
}

// VTXFMT type, components and bytes per element of the GPU's byte order (nv30_format.c nv30_vtxfmt_table, rnndb)
// fix: vp::kFix* when the program normalizes what the fetch reads as integers
inline bool vtx_format(PipeFmt f, uint32_t& type, uint32_t& size, uint32_t& elem, uint32_t& fix) {
    auto set = [&](uint32_t ty, uint32_t sz, uint32_t el) { return type = ty, size = sz, elem = el, true; };
    fix = vp::kFixNone;
    switch (f) {
    case PipeFmt::kR8G8B8A8Snorm: return fix = vp::kFixSnorm8x4, set(kVtxU8, 4, 1);
    case PipeFmt::kR16G16Unorm: return fix = vp::kFixUnorm16x2, set(kVtxS16, 2, 2);
    case PipeFmt::kR16G16B16A16Unorm: return fix = vp::kFixUnorm16x4, set(kVtxS16, 4, 2);
    case PipeFmt::kR32Float: return set(kVtxF32, 1, 4);
    case PipeFmt::kR32G32Float: return set(kVtxF32, 2, 4);
    case PipeFmt::kR32G32B32Float: return set(kVtxF32, 3, 4);
    case PipeFmt::kR32G32B32A32Float: return set(kVtxF32, 4, 4);
    case PipeFmt::kR16Float: return set(kVtxF16, 1, 2);
    case PipeFmt::kR16G16Float: return set(kVtxF16, 2, 2);
    case PipeFmt::kR16G16B16A16Float: return set(kVtxF16, 4, 2);
    case PipeFmt::kR8Unorm: return set(kVtxU8Norm, 1, 1);
    case PipeFmt::kR8G8Unorm: return set(kVtxU8Norm, 2, 1);
    case PipeFmt::kR8G8B8A8Unorm: return set(kVtxU8Norm, 4, 1);
    case PipeFmt::kB8G8R8A8Unorm: return set(kVtxU8x4Bgra, 4, 1);
    case PipeFmt::kR16G16Snorm: return set(kVtxS16Norm, 2, 2);
    case PipeFmt::kR16G16B16A16Snorm: return set(kVtxS16Norm, 4, 2);
    case PipeFmt::kR16G16Sscaled: return set(kVtxS16, 2, 2);
    case PipeFmt::kR16G16B16A16Sscaled: return set(kVtxS16, 4, 2);
    case PipeFmt::kR8G8B8A8Uscaled: return set(kVtxU8, 4, 1);
    default: return false;
    }
}

// ---- texture layout (nv30_miptree.c) ----

constexpr uint32_t kMaxTexSize = 4096, kMaxTex3dSize = 512; // nv30_screen.c: 13 2D levels, 10 3D levels
constexpr float kMaxPointSize = 64.0f, kMaxLineWidth = 10.0f; // nv30_screen.c nv30_screen_get_paramf

struct TexLayout {
    bool swizzled = false;
    uint32_t pitch = 0; // linear: bytes per row of every level
    uint64_t layer = 0; // bytes from one cube face to the next
    uint64_t level_off[13] = {};
    uint64_t bytes = 0;
};
inline bool pot(uint32_t v) { return v && !(v & (v - 1)); }
inline uint32_t tex_depth(const P::Texture& t) { return P::stored_target(t) == abi::PipeTexTarget::k3D ? t.depth : 1u; }
inline uint32_t tex_layers(const P::Texture& t) { return P::stored_target(t) == abi::PipeTexTarget::kCube ? 6u : 1u; }
inline uint32_t mip(uint32_t v, uint32_t l) { return v >> l ? v >> l : 1u; }
// Levels a layer of the layout spans: NV3x cube maps with mipmaps take a full chain apart (the mipmap bit), the levels
// beyond the texture's own unused
inline uint32_t chain_levels(const P::Texture& t, bool curie) {
    if (curie || t.target != abi::PipeTexTarget::kCube || t.levels < 2) return t.levels;
    const uint32_t m = t.width > t.height ? t.width : t.height;
    return 32u - static_cast<uint32_t>(__builtin_clz(m ? m : 1u));
}

inline bool tex_layout(const P::Texture& t, bool curie, TexLayout& l) {
    TexFmt f;
    const PipeFmt fmt = t.storage_fmt != PipeFmt::kNone ? t.storage_fmt : t.fmt;
    const abi::PipeTexTarget tg = P::stored_target(t);
    if (t.samples > 1) {
        // multisampled: 2D, one level, linear rows of 2 x 1 (2x) or 2 x 2 (4x) texels per pixel (Mesa nv30_miptree.c)
        if (t.driver_zs || !ms_format(fmt) || (t.samples != 2 && t.samples != 4) || tg != abi::PipeTexTarget::k2D || t.levels != 1 ||
            t.depth != 1 || !t.width || !t.height || t.width > kMaxTexSize || t.height > kMaxTexSize)
            return false;
        const uint32_t bpp = fmt == PipeFmt::kB5G6R5Unorm || fmt == PipeFmt::kZ16Unorm ? 2u : 4u;
        l = TexLayout{};
        l.pitch = (2 * t.width * bpp + 63) & ~63u;
        l.bytes = l.layer = uint64_t{l.pitch} * (t.samples == 4 ? 2 * t.height : t.height);
        return true;
    }
    if (t.driver_zs || !tex_format(fmt, curie, f) || t.samples > 1 || !t.width || !t.height || !t.levels || t.levels > 13) return false;
    if (tg != abi::PipeTexTarget::k1D && tg != abi::PipeTexTarget::k2D && tg != abi::PipeTexTarget::k3D &&
        tg != abi::PipeTexTarget::kCube && tg != abi::PipeTexTarget::kRect)
        return false;
    const uint32_t d = tex_depth(t);
    if (t.width > kMaxTexSize || t.height > kMaxTexSize || d > kMaxTex3dSize) return false;
    l = TexLayout{};
    if (f.block) {
        // DXT (nv30_miptree.c): rows of 4x4 blocks packed per level, power of two sizes without LINEAR (the levels are
        // not uniformly sized), others NV4x linear rows of the base level's pitch; 3D ones are NVIDIA's VTC layout
        // (ps3 Mesa bbf434b42cb), not done; UNVERIFIED but for the RSX's 2D textures (rpcs3 copy_unmodified_block)
        const bool p2 = tg != abi::PipeTexTarget::kRect && pot(t.width) && pot(t.height);
        if ((tg != abi::PipeTexTarget::k2D && tg != abi::PipeTexTarget::kCube && tg != abi::PipeTexTarget::kRect) ||
            (!p2 && (!curie || tg == abi::PipeTexTarget::kCube)))
            return false;
        l.swizzled = p2;
        l.pitch = p2 ? 0 : ((t.width + 3) / 4 * f.bpp + 63) & ~63u;
        if (!p2 && t.pitch) {
            if (t.levels != 1 || t.pitch < l.pitch || (t.pitch & 63)) return false;
            l.pitch = t.pitch;
        }
        uint64_t at = 0;
        for (uint32_t lv = 0; lv < chain_levels(t, curie); ++lv) {
            if (lv < t.levels) l.level_off[lv] = at;
            at += uint64_t{p2 ? (mip(t.width, lv) + 3) / 4 * f.bpp : l.pitch} * ((mip(t.height, lv) + 3) / 4);
        }
        l.layer = tg == abi::PipeTexTarget::kCube ? (at + 127) & ~uint64_t{127} : at;
        l.bytes = l.layer * tex_layers(t);
        return true;
    }
    // NV4x 2D textures made as colour targets: linear, as depth buffers start (RT_FORMAT has one type for both);
    // float ones too: their swizzled layout is not known as target (ps3 Mesa nv30_miptree.c keeps them linear)
    const bool target_hint = curie && tg == abi::PipeTexTarget::k2D && ((t.use & abi::kTexUseTarget) || f.bpp > 4);
    l.swizzled = tg != abi::PipeTexTarget::kRect && pot(t.width) && pot(t.height) && pot(d) && !target_hint;
    // linear layouts: NV4x 1D, 2D and rectangles, NV3x rectangles
    if (!l.swizzled && (tg == abi::PipeTexTarget::kCube || tg == abi::PipeTexTarget::k3D || (!curie && tg != abi::PipeTexTarget::kRect)))
        return false;
    l.pitch = l.swizzled ? 0 : (t.width * f.bpp + 63) & ~63u;
    // a single level of given row pitch (views of linear levels, gpu-srv's linear textures)
    if (!l.swizzled && t.pitch) {
        if (t.levels != 1 || t.pitch < l.pitch || (t.pitch & 63) || d != 1) return false;
        l.pitch = t.pitch;
    }
    uint64_t at = 0;
    for (uint32_t lv = 0; lv < chain_levels(t, curie); ++lv) {
        if (lv < t.levels) l.level_off[lv] = at;
        at += uint64_t{l.swizzled ? mip(t.width, lv) * f.bpp : l.pitch} * mip(t.height, lv) * mip(d, lv);
    }
    l.layer = tg == abi::PipeTexTarget::kCube ? (at + 127) & ~uint64_t{127} : at;
    l.bytes = l.layer * tex_layers(t);
    return true;
}

// Offset of texel (x, y, z) from the start of a w x h x d level
inline uint64_t texel_off(const TexLayout& l, const TexFmt& f, uint32_t x, uint32_t y, uint32_t z, uint32_t w, uint32_t h, uint32_t d) {
    if (l.swizzled) return uint64_t{swizzle_index(x, y, z, w, h, d)} * f.bpp;
    return (uint64_t{z} * h + y) * l.pitch + uint64_t{x} * f.bpp;
}

// Depth buffers: rows of 64-byte multiples
inline uint32_t zs_pitch(PipeFmt f, uint32_t w) { return (w * (f == PipeFmt::kZ16Unorm ? 2u : 4u) + 63) & ~63u; }

// The layout of a depth buffer: a record after its linear rows (zs_size reserves it), magic, version, offset, size and
// format bound by a check word. gpu-srv clears new depth BOs (drm_ctl.cc vram_zero), so a buffer without one is linear
constexpr uint32_t kZsMagic = 0x4c5a564e, kZsVersion = 1, kZsWords = 8, kZsRecordBytes = 64;
inline uint64_t zs_record_at(PipeFmt f, uint32_t w, uint32_t h) { return uint64_t{zs_pitch(f, w)} * h; }
inline bool zs_record_fits(const P::Mem& m, PipeFmt f, uint32_t w, uint32_t h) {
    const uint64_t at = zs_record_at(f, w, h);
    return m.size >= at + kZsRecordBytes && m.vram + at + kZsRecordBytes <= 0x100000000ull;
}
inline void zs_record(const P::Mem& m, PipeFmt f, uint32_t w, uint32_t h, bool swizzled, uint32_t r[kZsWords]) {
    r[0] = kZsMagic, r[1] = kZsVersion, r[2] = static_cast<uint32_t>(m.vram), r[3] = static_cast<uint32_t>(m.vram >> 32);
    r[4] = w | h << 16, r[5] = static_cast<uint32_t>(f), r[6] = swizzled ? 1u : 0u;
    uint32_t c = 0x811c9dc5u; // FNV-1a over the words before it
    for (uint32_t k = 0; k < kZsWords - 1; ++k) c = (c ^ r[k]) * 0x01000193u;
    r[7] = c ? c : 1u;
}

// ---- shaders ----

struct FpVariant {
    fp::Key key;
    fp::Program prog;
    bool ok = false;
    const char* why = nullptr;
};
// A vertex program with other clip distances in the six hardware slots than the first six
struct VpVariant {
    uint8_t keep = 0;
    uint32_t fixes = 0; // vp::kFix* per attribute
    bool no_psize = false; // NV3x: the point size writes stripped
    uint8_t grid = 0;      // point_grid(): 1 the driver's size, 2 the program's
    uint32_t id = 0;
    vp::Program vp;
    bool ok = false;
    const char* why = nullptr;
};
struct ShaderObj {
    S::Stage stage = S::Stage::kVertex;
    uint32_t id = 0;
    bool ok = false;
    const char* why = nullptr;
    vp::Program vp; // clip distances 0-5 in their slots
    gpu::Vec<FpVariant*> variants;
    gpu::Vec<VpVariant*> vps;
    S::Module* stipple_ir = nullptr; // the program discarding by the polygon stipple texture at stipple_unit
    uint8_t stipple_unit = 0;
    bool stipple_tried = false;
    S::Module* point_ir = nullptr; // the program weighting alpha by the smooth point's circle
    bool point_tried = false;
    S::Module* point_ms_ir = nullptr; // the program killing samples outside a multisampled point's circle
    bool point_ms_tried = false;
};
// A polygon stipple pattern as a 32 x 32 R8 texture (prim_aa.h stipple_texels) in video memory, reused by LRU
struct StippleTex {
    uint32_t pattern[32] = {};
    P::TexBinding tb;
    uint64_t used = 0;
};
constexpr uint32_t kStippleTextures = 8;
inline ShaderObj* obj(P::Shader* s) { return reinterpret_cast<ShaderObj*>(s); }
// The driver's own draws (blits): their state, a vertex program passing position and texture coordinate, fragment
// programs per key (meta_fs_module)
struct MetaFs {
    uint32_t key = 0;
    S::Module ir;
    ShaderObj* obj = nullptr;
};
struct Meta {
    P::State st;
    S::Module vs_ir;
    ShaderObj* vs = nullptr;
    gpu::Vec<MetaFs*> fs;
};

inline bool same_key(const fp::Key& a, const fp::Key& b) {
    if (a.targets != b.targets || a.pcoord_flip != b.pcoord_flip || a.fp32_out != b.fp32_out || a.unnorm != b.unnorm ||
        a.ddy_neg != b.ddy_neg || a.stipple != b.stipple || a.point_aa != b.point_aa ||
        a.point_ms != b.point_ms)
        return false;
    for (int i = 0; i < 4; ++i)
        if (a.remap[i] != b.remap[i]) return false;
    for (int i = 0; i < 16; ++i)
        if (!(a.zread[i] == b.zread[i]) || !(a.tswz[i] == b.tswz[i]) || !(a.f32[i] == b.f32[i])) return false;
    return true;
}

// ---- per-device state ----

// An occlusion query: the reports of its ended intervals not read yet, and the sum of those read
struct QueryObj {
    gpu::Vec<uint32_t> slots; // 16-byte report slots of the query area
    uint64_t sum = 0;
    bool lost = false;
};

struct PipeCtx {
    static constexpr uint32_t kParts = 4; // of the fragment program arena: each part's fence guards its reuse
    uint32_t next_id = 0;
    bool started = false;
    uint32_t fp_at = 0;   // next free byte of the arena
    uint32_t fp_part = 0; // the part fp_at is in
    uint64_t part_fence[kParts] = {};
    uint32_t vp_id = 0;                   // vertex program in the instruction memory, 0: none
    gpu::Vec<uint32_t> vp_consts;         // constant words as last uploaded, of the first vp_known slots
    uint32_t vp_known = 0;
    gpu::Vec<uint32_t> fp_words, fp_last; // the patched program, and the one at fp_last_off
    const FpVariant* fp_last_var = nullptr;
    uint32_t fp_last_off = 0;
    uint32_t tex_on = 0; // units enabled
    gpu::Vec<MethodValue> state;
    gpu::Vec<uint32_t> floats;
    bool busy = false; // GPU work since the last idle wait
    uint64_t wr_lo = ~0ull, wr_hi = 0; // the VRAM range draws and clears wrote since the last idle wait
    gpu::Vec<QueryObj*> queries;         // live ones, for slots taken back when the area is full
    gpu::Vec<uint8_t> slot_used;         // per report slot of the query area
    QueryObj* query_open = nullptr;
    bool counting = false;               // QUERY_ENABLE as last sent
    uint32_t zs_swizzled_made = 0;       // depth buffers given the swizzled layout; none: no record to read
    uint64_t zs_relayouts = 0;           // depth buffers copied into another layout
    Targets rt_last;                     // the render targets as last sent
    uint32_t rt_put = 0;                 // PUT after the last draw or clear: unchanged, it has not been submitted
    bool rt_drawn = false;
    uint64_t rt_kicks = 0;               // submissions before a target change
    uint64_t tall_copies = 0;            // draws and clears into swizzled levels 1 pixel wide
    uint64_t tall_mem = 0, tall_bytes = 0; // their scratch copies (vram_take), grown as needed, kept
    Meta* meta = nullptr;                // made on the first blit, kept
    uint64_t blit_draws = 0, clear_draws = 0; // meta draws: blits, masked clears
    gpu::Vec<StippleTex*> stipples;
    uint64_t stipple_clock = 0;
    bool stipple_hw = false; // set polystipple_hw: POLYGON_STIPPLE_PATTERN rather than the program's discard
    uint64_t stipple_fp_draws = 0, stipple_hw_draws = 0;
    uint64_t fp32_filter_draws = 0; // 32-bit float textures filtered in the program (fp::FiltF32)
    uint64_t ms_point_passes = 0;   // passes of multisampled round points, one per sample (point_ms_fs)
    float point_sample[2] = {};     // fp::kPointSampleBuf of the pass
};

inline bool same_targets(const Targets& a, const Targets& b) {
    auto same = [](const Surf& x, const Surf& y) { return x.off == y.off && x.pitch == y.pitch && x.fmt == y.fmt; };
    if (a.colors != b.colors || a.has_zeta != b.has_zeta || a.swizzled != b.swizzled || a.broadcast != b.broadcast ||
        a.width != b.width || a.height != b.height || a.samples != b.samples || (a.has_zeta && !same(a.zeta, b.zeta)))
        return false;
    for (uint32_t i = 0; i < a.colors; ++i)
        if (!same(a.color[i], b.color[i])) return false;
    return true;
}
// Desktop NV4x write colour still pending at a target change into the new targets, only a submission orders it
// (g70-validation.md GPU hang, ps3 Mesa 84522ddf467; the RSX passes): kick when a draw since went unsubmitted
template <typename D> void change_targets(D* d, const Targets& t) {
    PipeCtx& c = d->p3d;
    if (c.rt_drawn && d->put == c.rt_put && curie(d) && !trait_gpu_big_endian(d) && !same_targets(c.rt_last, t))
        nv04::push_kick(d), ++c.rt_kicks;
    c.rt_last = t;
    set_targets(d, t);
}
template <typename D> void drew(D* d) {
    PipeCtx& c = d->p3d;
    c.busy = c.rt_drawn = true, c.rt_put = d->put;
}

// ---- the draw plan: everything checked and translated before anything is sent ----

// Colour targets that are swizzled levels 1 pixel wide: drawn into linear scratch copies, copied back after
constexpr uint32_t kTallPitch = 64; // linear rows of one 32-bit or 16-bit texel
struct TallRt {
    uint32_t mask = 0, h = 0;
    uint32_t level_off[4] = {};
};

struct UnitPlan {
    uint32_t unit = 0;
    TexUnit t;
};
struct DrawPlan {
    Targets t;
    uint32_t rt_w = 0, rt_h = 0;
    const ShaderObj* vs = nullptr;
    const vp::Program* vp = nullptr; // the vertex program variant, and its id
    uint32_t vp_id = 0;
    uint8_t grid = 0; // points without sprite rules: VpVariant::grid
    uint32_t ms_round = 0; // multisampled round points: one pass per sample of these (point_ms_fs)
    bool ms_round_up = false; // PointCoord's t against the rows (pcoord_flip)
    uint32_t clip_planes = 0; // VP_CLIP_PLANES_ENABLE
    FpVariant* fv = nullptr;
    uint32_t prim = 0;
    uint32_t color_mask = 0, mrt_mask = 0;
    uint32_t logic_op = 0; // COLOR_LOGIC_OP_OP (GL enum), 0: off
    uint32_t shade = kGlSmooth;
    uint32_t point_sprite = 0; // POINT_SPRITE: enable, the texcoord the point coordinate replaces
    bool points = false;       // points, or polygons in mode point
    bool stencil = false, empty = false;
    bool blend = false; // blending on some target
    UnitPlan units[16];
    uint32_t nunits = 0, units_mask = 0;
    VtxArray arrays[16];
    uint32_t array_mask = 0, const_attrs = 0;
    uint32_t idx_fmt = 0, idx_off = 0;
    uint32_t idx_bytes = 0;
    bool idx_cpu = false; // the driver reads the indices: 8-bit ones inline, restart on NV3x by splitting
    bool fp_stipple = false, hw_stipple = false; // polygon stipple: the program's discard, POLYGON_STIPPLE_PATTERN
    bool fp32_filter = false;                    // a 32-bit float texture filtered in the program
    bool line_smooth = false;                    // LINE_SMOOTH_ENABLE
    bool zs_convert = false;    // the depth buffer goes into the layout of t.swizzled first
    uint32_t zs_swz = 0;        // units sampling a swizzled depth buffer
    uint32_t zs_linearize = 0;  // units whose swizzled depth buffer goes linear first (NV3x rectangle reads)
    uint32_t ms_ctrl = 0xffff0000u; // MULTISAMPLE_CONTROL
    TallRt tall;
};

template <typename D> D* dev3d(FbDev* b) { return reinterpret_cast<D*>(b); }

// A depth buffer's layout from its record: magic, version and check word read, the check binds the other fields
template <typename D> bool zs_swizzled(const D* d, const P::Mem& m, PipeFmt f, uint32_t w, uint32_t h) {
    if (!d->p3d.zs_swizzled_made || !zs_record_fits(m, f, w, h)) return false;
    uint32_t r[kZsWords];
    zs_record(m, f, w, h, true, r);
    const volatile uint32_t* p = reinterpret_cast<const volatile uint32_t*>(vram_cpu(const_cast<D*>(d), static_cast<uint32_t>(m.vram + zs_record_at(f, w, h))));
    return p[0] == r[0] && p[1] == r[1] && p[kZsWords - 1] == r[kZsWords - 1];
}
template <typename D> void zs_mark(D* d, const P::Mem& m, PipeFmt f, uint32_t w, uint32_t h, bool swizzled) {
    if (!zs_record_fits(m, f, w, h)) return;
    uint32_t r[kZsWords];
    zs_record(m, f, w, h, swizzled, r);
    volatile uint32_t* p = reinterpret_cast<volatile uint32_t*>(vram_cpu(d, static_cast<uint32_t>(m.vram + zs_record_at(f, w, h))));
    for (uint32_t k = 0; k < kZsWords; ++k) p[k] = r[k];
    if (swizzled) ++d->p3d.zs_swizzled_made;
}

// COLOR_MASK: A << 24 | R << 16 | G << 8 | B; MRT_COLOR_MASK nibble i: A, R, G, B from bit 0
inline uint32_t mask_bits(uint8_t m) { return (m & 1 ? 0x00010000u : 0) | (m & 2 ? 0x00000100u : 0) | (m & 4 ? 1u : 0) | (m & 8 ? 0x01000000u : 0); }
inline uint32_t mrt_bits(uint8_t m, uint32_t i) { return ((m & 8 ? 1u : 0) | (m & 1 ? 2u : 0) | (m & 2 ? 4u : 0) | (m & 4 ? 8u : 0)) << (4 * i); }
inline uint32_t gl_blend(abi::PipeBlendFactor f) {
    static constexpr uint32_t kGl[] = {0x0000, 0x0001, 0x0300, 0x0301, 0x0306, 0x0307, 0x0302, 0x0303,
                                       0x0304, 0x0305, 0x8001, 0x8002, 0x8003, 0x8004, 0x0308};
    const uint32_t i = static_cast<uint32_t>(f);
    return i < sizeof(kGl) / sizeof(kGl[0]) ? kGl[i] : ~0u;
}
inline uint32_t gl_eq(abi::PipeBlendEq e) {
    static constexpr uint32_t kGl[] = {0x8006, 0x800a, 0x800b, 0x8007, 0x8008};
    return kGl[static_cast<uint32_t>(e)];
}
inline uint32_t gl_stencil_op(abi::PipeStencilOp o) {
    static constexpr uint32_t kGl[] = {0x1e00, 0x0000, 0x1e01, 0x1e02, 0x1e03, 0x150a, 0x8507, 0x8508};
    return kGl[static_cast<uint32_t>(o)];
}
inline uint32_t gl_compare(abi::PipeCompare c) { return kGlNever + static_cast<uint32_t>(c); }
// TEX_WRAP (rnndb nv_3ddefs.xml nv4_tex_wrap): 1 repeat, 2 mirrored repeat, 3 clamp to edge, 4 clamp to border,
// 5 GL_CLAMP (NV10 on), 6 mirror clamp to edge (NV40 on)
inline uint32_t hw_wrap(abi::PipeWrap w, bool c40) {
    switch (w) {
    case abi::PipeWrap::kRepeat: return 1;
    case abi::PipeWrap::kMirroredRepeat: return 2;
    case abi::PipeWrap::kClampToEdge: return 3;
    case abi::PipeWrap::kClampToBorder: return 4;
    case abi::PipeWrap::kClamp: return 5;
    case abi::PipeWrap::kMirrorClampToEdge: return c40 ? 6 : 0;
    default: return 0;
    }
}
inline uint32_t unorm8(float v) { return v > 0.0f ? v < 1.0f ? static_cast<uint32_t>(v * 255.0f + 0.5f) : 255u : 0u; }
inline uint32_t lod88(float v, float hi) { return static_cast<uint32_t>((v > 0.0f ? v < hi ? v : hi : 0.0f) * 256.0f); }
inline bool refuse(const char*& why, const char* w) { return why = w, false; }

// A colour target: linear rows, or a level and layer of a texture in the driver layout (gpu-srv gives the whole BO
// and the texture's description), swizzled or linear; its size in w, h
// tall: a swizzled level 1 pixel wide drawn into a linear scratch copy (TallRt; o.off then is the level's, any
// alignment): NV4x ones taller (DATA_ERROR RT_FORMAT on the RSX and the G70, g70-validation.md, ps3 Mesa
// f787071cc6c), and those whose offset is no multiple of 64 bytes
template <typename D> bool colour_target(const D* d, const P::Surface& s, Surf& o, bool& swizzled, uint32_t& w, uint32_t& h, bool& tall,
                                         const char*& why) {
    const bool c40 = curie(d);
    tall = false;
    const uint32_t code = rt_color(s.fmt, trait_rt_r8_as_b8(d), c40);
    if (!code || s.tiling || (s.samples > 1 && !s.tex_width) || s.layers > 1) return refuse(why, "colour target");
    uint64_t off = s.mem.vram;
    uint32_t pitch = s.pitch;
    swizzled = false, w = s.width, h = s.height;
    if (s.tex_width) {
        P::Texture t;
        t.fmt = s.storage_fmt != PipeFmt::kNone ? s.storage_fmt : s.fmt, t.target = s.target, t.width = s.tex_width;
        t.height = s.tex_height, t.depth = s.depth, t.levels = s.levels, t.use = s.use, t.samples = s.samples;
        TexLayout l;
        if (!tex_layout(t, c40, l) || s.level >= s.levels || s.layer >= tex_layers(t)) return refuse(why, "colour target in the texture layout");
        // a slice of a swizzled 3D texture is no 2D surface, and linear 3D textures are no layout here (ps3 Mesa
        // nv30_miptree.c)
        if (P::stored_target(t) == abi::PipeTexTarget::k3D) return refuse(why, "colour target in a 3D texture");
        off += l.layer * s.layer + l.level_off[s.level];
        w = mip(t.width, s.level), h = mip(t.height, s.level), swizzled = l.swizzled, pitch = l.pitch;
        // swizzled float, B8 and G8B8 targets STATE_INVALID (RSX), float ones kept linear on all NV40 class
        if (swizzled && rt_float(code)) return refuse(why, "swizzled float colour target");
        if (swizzled && trait_gpu_big_endian(d) && (code == kRtB8 || code == kRtG8B8)) return refuse(why, "swizzled B8 or G8B8 colour target (RSX)");
        if (swizzled && w == 1 && ((c40 && h > 1) || (off & 63))) {
            if (code != kRtA8R8G8B8 && code != kRtR5G6B5) return refuse(why, "swizzled colour target 1 pixel wide");
            tall = true, swizzled = false, pitch = kTallPitch;
        }
    }
    if ((pitch & 63) || (!tall && (off & 63)) || trait_in_gart(d, off) || off > 0xffffffffu) return refuse(why, "colour target alignment");
    o = {static_cast<uint32_t>(off), pitch, code};
    return true;
}

// NV3x: a linear depth texture takes a rectangle code, sampled with normalized coordinates the program scales
inline bool nv30_scaled(bool curie, const P::TexBinding& b, bool zswz) {
    return !curie && b.tex.driver_zs && !zswz && b.samp.compare != abi::kPipeNone && b.tex.target != abi::PipeTexTarget::kRect &&
           !b.samp.unnormalized;
}

// RSX: 16-bit and float formats remap only with identity inputs, the components 2, 1, 0, 3 (STATE_INVALID otherwise,
// ps3 Mesa 39a822a2a93); constant outputs are fine
constexpr uint8_t kIdentityComp[4] = {2, 1, 0, 3};
inline bool identity_remap_code(uint32_t code) {
    return code == kTexA16 || code == kTexA16L16 || code == kTexRgba16F || code == kTexRgba32F || code == kTexR32F || code == kTexRg16F;
}
// A 32-bit float texture the program filters (fp::FiltF32): the unit takes nearest texels of the nearest level
inline bool fp32_filtered(const P::TexBinding& b, bool curie) {
    TexFmt f;
    if (!curie || b.tex.driver_zs || !tex_format(b.tex.fmt, true, f) || f.filter) return false;
    const P::Sampler& s = b.samp;
    return s.min == abi::PipeFilter::kLinear || s.mag == abi::PipeFilter::kLinear || s.mip == abi::PipeMipFilter::kLinear;
}
// The view swizzle of a colour texture the program applies (true) where the unit's identity remap cannot
template <typename D> bool fp_remap(const D* d, const P::TexBinding& b, fp::TexSwz& ts) {
    TexFmt f;
    if (!trait_identity_remap(d) || b.tex.driver_zs || !tex_format(b.tex.fmt, curie(d), f) || !identity_remap_code(f.code)) return false;
    bool need = false;
    for (int c = 0; c < 4; ++c) {
        const uint8_t sel = b.tex.swizzle[c];
        const uint8_t fc = sel < 4 ? f.comp[sel] : sel == abi::kPipeSwz0 ? kComp0 : kComp1;
        ts.s[c] = fc == kComp0 ? 4 : fc == kComp1 ? 5 : kIdentityComp[fc]; // the identity puts component k in result kIdentityComp[k]
        need = need || (fc < 4 && fc != kIdentityComp[c]);
    }
    return need;
}

// A texture unit from its binding (nv30_texture.c, nv40_texture.c); zswz: a depth buffer in the swizzled layout
template <typename D> bool plan_texture(const D* d, const P::TexBinding& b, bool zswz, TexUnit& u, const char*& why) {
    const P::Texture& t = b.tex;
    const P::Sampler& s = b.samp;
    TexLayout l;
    TexFmt f;
    const bool shadow = s.compare != abi::kPipeNone;
    if (t.stencil || (!t.driver_layout && !t.driver_zs)) return refuse(why, "draw: texture layout");
    if (t.samples > 1) return refuse(why, "draw: multisampled texture"); // no sampler reads samples
    if (t.target != P::stored_target(t) || t.first_layer || (t.layers && t.layers != tex_layers(t)))
        return refuse(why, "draw: texture view");
    if (t.storage_fmt != PipeFmt::kNone && t.storage_fmt != t.fmt) return refuse(why, "draw: texture view format");
    const bool zread = t.driver_zs && !shadow;
    PipeFmt code_fmt = t.fmt; // the format of the NV3x code
    if (t.driver_zs) {
        // the depth buffer's rows or swizzled texels; native depth formats sample only with a comparison (RSX: 0 without one,
        // hw-test-plan.md "Depth values without comparison"), else the bytes (fp::ZRead): Z24S8 as A8R8G8B8, Z16 as A8L8
        if (!rt_zeta(t.fmt) || t.target == abi::PipeTexTarget::k3D || t.target == abi::PipeTexTarget::kCube)
            return refuse(why, "draw: depth texture format");
        const bool z16 = t.fmt == PipeFmt::kZ16Unorm;
        f.bpp = f.elem = z16 ? 2 : 4;
        if (shadow) {
            f.code = z16 ? kTexZ16 : kTexZ24;
            f.comp[0] = 0, f.comp[1] = f.comp[2] = kComp0, f.comp[3] = kComp1; // the result as (r, 0, 0, 1)
        } else if (z16 && curie(d) && trait_z16_reads_x16(d)) {
            f.code = kTexA16; // the identity remap: the R16 one faults on the RSX (ps3 Mesa nv30_texture.c)
            f.comp[0] = 2, f.comp[1] = 1, f.comp[2] = 0, f.comp[3] = 3;
        } else if (z16) {
            f.code = kTexA8L8, code_fmt = PipeFmt::kR8G8Unorm;
            f.comp[0] = f.comp[1] = f.comp[2] = 0, f.comp[3] = 3; // low byte in r, high in a
        } else {
            f.code = kTexA8R8G8B8, code_fmt = PipeFmt::kB8G8R8A8Unorm;
            f.comp[0] = 2, f.comp[1] = 1, f.comp[2] = 0, f.comp[3] = 3; // r, g depth 15:8, 7:0, b stencil, a depth 23:16
        }
        l.swizzled = zswz, l.pitch = zswz ? 0u : zs_pitch(t.fmt, t.width), l.bytes = uint64_t{zs_pitch(t.fmt, t.width)} * t.height;
    } else if (shadow) {
        return refuse(why, "draw: shadow sampler of a colour texture");
    } else if (!tex_layout(t, curie(d), l) || !tex_format(t.fmt, curie(d), f)) {
        return refuse(why, "draw: texture format");
    }
    // reachable with GL 3.1 snorm: convert in the program then (fetch unsigned, v >= 0.5 to v - 1, rescale)
    if (f.sign && f.code == kTexA16 && trait_x16_unsigned(d)) return refuse(why, "draw: signed X16 texture");
    const bool cube = t.target == abi::PipeTexTarget::kCube;
    bool rect = t.target == abi::PipeTexTarget::kRect || s.unnormalized;
    if (zread && s.unnormalized && t.target != abi::PipeTexTarget::kRect) return refuse(why, "draw: unnormalized depth texture read");
    // depth bytes filter in the program: the unit takes the nearest texel; X16 filters in the unit
    const bool unit_filters = !zread || f.code == kTexA16;
    const bool f32 = fp32_filtered(b, curie(d)); // the program filters: nearest in the unit, its whole LOD range
    const bool lin_min = unit_filters && !f32 && s.min == abi::PipeFilter::kLinear;
    const bool lin_mag = unit_filters && !f32 && s.mag == abi::PipeFilter::kLinear;
    if (cube && !s.cube_faces && (lin_min || lin_mag)) return refuse(why, "draw: seamless cube map");
    if (f32 && cube && !s.cube_faces) return refuse(why, "draw: seamless cube map");
    const uint32_t top = t.levels - 1, last = t.max_level < top ? t.max_level : top;
    if (t.base_level > last) return refuse(why, "draw: texture base level");
    if (t.base_level && cube) return refuse(why, "draw: cube base level");
    // the base level starts the chain: the levels after it are laid out as those of a texture of its size
    const uint32_t base = t.base_level, levels = s.mip == abi::PipeMipFilter::kNone || rect ? 1 : last - base + 1;
    // GL_CLAMP reads the border only where texels are filtered (program filtered depth reads included)
    const bool filtered = s.min == abi::PipeFilter::kLinear || s.mag == abi::PipeFilter::kLinear;
    uint32_t wrap[3];
    for (int k = 0; k < 3; ++k) {
        if (!(wrap[k] = hw_wrap(s.wrap[k], curie(d)))) return refuse(why, "draw: wrap mode");
        if (wrap[k] == 5 && !filtered) wrap[k] = 3;
        if (wrap[k] == 5 && f32) wrap[k] = 4; // the program clamps the coordinate, taps beyond read the border
        if (f32 && cube) wrap[k] = 3;          // the program wraps, taps inside their face
    }
    auto border = [&](int k) { return (wrap[k] == 4 || wrap[k] == 5) && (k == 0 || t.target != abi::PipeTexTarget::k1D) && (k < 2 || t.target == abi::PipeTexTarget::k3D); };
    // the border of a depth texture: what the hardware compares against is unknown (RSX piglit texwrap bordercolor)
    if (t.driver_zs && (border(0) || border(1))) return refuse(why, "draw: border of a depth texture");
    // the border of an sRGB texture: whether the hardware decodes it is unknown
    if (f.srgb && (border(0) || border(1) || border(2))) return refuse(why, "draw: border of an sRGB texture");
    // the border of a signed texture: whether the hardware takes its bytes as signed is unknown
    if (f.sign && (border(0) || border(1) || border(2))) return refuse(why, "draw: border of a signed texture");
    // how the border maps into R32F / RG16F components is unknown (the RGBA float codes exchange red and blue)
    if ((f.code == kTexR32F || f.code == kTexRg16F) && (border(0) || border(1) || border(2)))
        return refuse(why, "draw: border of an R32F / RG16F texture");
    if (t.target == abi::PipeTexTarget::k1D) wrap[1] = 1; // nv30_texture.c: t ignored for 1D (piglit tex1d-2dborder)
    const uint32_t dims = t.target == abi::PipeTexTarget::k1D ? kTex1D : t.target == abi::PipeTexTarget::k3D ? kTex3D : kTex2D;
    uint32_t tex_dma = kTexDma0, tex_off = 0;
    const uint64_t tex_base = t.mem.vram + l.level_off[base];
    const uint64_t tex_span = l.bytes > l.level_off[base] ? l.bytes - l.level_off[base] : 0;
    if (trait_gart_addr(d, tex_base, tex_span, tex_off)) {
        tex_dma = kTexDma1;
    } else {
        if (trait_in_gart(d, t.mem.vram) || tex_base > 0xffffffffu) return refuse(why, "draw: texture offset");
        tex_off = static_cast<uint32_t>(tex_base);
    }
    const uint32_t w = mip(t.width, base), h = mip(t.height, base), dd = mip(tex_depth(t), base);
    u.offset = tex_off;
    const bool c40 = curie(d);
    // cube faces lie apart by all stored levels, which the unit derives from the count (NV3x the mipmap bit: a full
    // chain, chain_levels); the min filter and LOD clamp keep sampling within the levels in use (nv30_texture.c
    // last_level + 1)
    const uint32_t fmt_levels = cube ? t.levels : levels;
    if (c40) {
        u.format = tex_dma | (cube ? kTexCubic : 0u) | kTexNoBorder | dims | f.code << 8 | fmt_levels << 16 | (l.swizzled ? 0u : kTexLinear) |
                   (rect ? kTexRect : 0u) | kTexNv40Bit15;
    } else {
        // NV3x: the rectangle codes take unnormalized coordinates; log2 sizes and the mipmap bit in place of a count
        const bool scaled = nv30_scaled(false, b, zswz) || (zread && !zswz); // linear depth reads: texel coordinates
        if (scaled && (wrap[0] != 3 || (t.target != abi::PipeTexTarget::k1D && wrap[1] != 3)))
            return refuse(why, "draw: wrap of a linear texture (NV30)"); // repeats of rectangle codes: UNVERIFIED
        if (scaled) rect = true;
        if (rect != !l.swizzled) return refuse(why, "draw: unnormalized coordinates (NV30)");
        if (nv30_tex_code(code_fmt, rect) == ~0u) return refuse(why, "draw: texture format of the rectangle codes (NV30)");
        u.format = tex_dma | (cube ? kTexCubic : 0u) | kTexNoBorder | dims | nv30_tex_code(code_fmt, rect) << 8 | 0x10000u |
                   (fmt_levels > 1 ? 0x80000u : 0u) | ilog2(w) << 20 | ilog2(h) << 24 | ilog2(dd) << 28;
    }
    u.wrap = wrap[0] | wrap[1] << 8 | wrap[2] << 16 | (f.srgb ? kTexWrapSrgb : 0u);
    // TEX_WRAP RCOMP (nv30_texture.c compare_mode); never / always as remap constants: RCOMP 0 is no comparison on
    // the RSX (rsx-3d-features.md)
    const uint32_t cmp = shadow ? gl_compare(static_cast<abi::PipeCompare>(s.compare)) - kGlNever : 0u;
    static constexpr uint8_t kRcomp[8] = {0, 4, 2, 6, 1, 5, 3, 7};
    if (shadow && cmp != 0 && cmp != 7) u.wrap |= uint32_t{kRcomp[cmp]} << 28;
    // min: 1 nearest, 2 linear, 3 / 4 nearest / linear in the nearest level, 5 / 6 in two levels; mag: 1, 2
    uint32_t minf = lin_min ? 2 : 1;
    if (levels > 1) minf = (lin_min ? 4 : 3) + (s.mip == abi::PipeMipFilter::kLinear && !f32 ? 2 : 0);
    const float hi = static_cast<float>(levels - 1);
    const float min_lod = f32 ? 0.0f : s.min_lod, max_lod = f32 ? hi : s.max_lod;
    u.enable = c40 ? kTexEnable40 | lod88(min_lod, hi) << 19 | lod88(max_lod, hi) << 7
                   : kTexEnable30 | lod88(min_lod, hi) << 18 | lod88(max_lod, hi) << 6; // nv30_fragtex.c
    const float bias = f32 ? 0.0f : s.lod_bias < -15.0f ? -15.0f : s.lod_bias > 15.0f ? 15.0f : s.lod_bias;
    u.filter = minf << 16 | (lin_mag ? 2u : 1u) << 24 | 0x2000u | (static_cast<uint32_t>(static_cast<int32_t>(bias * 256.0f)) & 0x1fffu) |
               (f.sign ? 0xf0000000u : 0u);
    uint8_t src[4], comp[4];
    for (int c = 0; c < 4; ++c) {
        const uint8_t sel = zread ? static_cast<uint8_t>(c) : t.swizzle[c]; // depth reads: the view swizzle in the program
        uint8_t fc = sel < 4 ? f.comp[sel] : sel == abi::kPipeSwz0 ? kComp0 : kComp1;
        if (shadow && fc < 4 && (cmp == 0 || cmp == 7)) fc = cmp ? kComp1 : kComp0;
        src[c] = fc == kComp0 ? kSwzZero : fc == kComp1 ? kSwzOne : kSwzTexel, comp[c] = fc < 4 ? fc : 0;
    }
    if (trait_identity_remap(d) && identity_remap_code(f.code)) {
        fp::TexSwz ts;
        const bool prog = fp_remap(d, b, ts);
        for (int c = 0; c < 4; ++c) comp[c] = kIdentityComp[c], src[c] = prog ? static_cast<uint8_t>(kSwzTexel) : src[c];
    }
    u.swizzle = tex_swizzle(src, comp) | (c40 ? 0u : l.pitch << 16); // NV3x: TEX_SWIZZLE RECT_PITCH
    u.npot = w << 16 | h;
    u.border = unorm8(s.border[3]) << 24 | unorm8(s.border[0]) << 16 | unorm8(s.border[1]) << 8 | unorm8(s.border[2]);
    if (c40 && !t.driver_zs) {
        // NV4x remaps the border as texels: each channel into the component it is read from, float formats with
        // red and blue exchanged (ps3 Mesa c138003aa75 nv30_fragtex_border, NV40-wide 007f388e13a)
        uint32_t bw = 0, set = 0;
        for (int ch = 0; ch < 4; ++ch) {
            const uint32_t k = f.comp[ch];
            if (k < 4 && !(set >> k & 1)) set |= 1u << k, bw |= unorm8(s.border[ch]) << 8 * k;
        }
        if (f.code == kTexRgba16F || f.code == kTexRgba32F) bw = (bw & 0xff00ff00u) | (bw >> 16 & 0xffu) | (bw & 0xffu) << 16;
        u.border = bw;
    }
    u.size1 = dd << 20 | l.pitch;
    return true;
}

// The fragment program variant of a key, compiled on first use
template <typename D> FpVariant* fp_variant(const D* d, ShaderObj* o, const S::Module& ir, const fp::Key& k, const char*& why) {
    for (size_t i = 0; i < o->variants.size(); ++i)
        if (same_key(o->variants[i]->key, k)) return o->variants[i]->ok ? o->variants[i] : (why = o->variants[i]->why, nullptr);
    FpVariant* v = usr::make<FpVariant>();
    if (!v) return refuse(why, "draw: out of memory"), nullptr;
    v->key = k;
    v->ok = fp::compile(ir, curie(d) ? fp::kNv40 : fp::kNv30, k, v->prog, &v->why);
    if (!v->ok && !v->why) v->why = "fragment program";
    if (!o->variants.push(v)) return usr::destroy(v), refuse(why, "draw: out of memory"), nullptr;
    return v->ok ? v : (why = v->why, nullptr);
}

// The vertex program with the clip distances of keep in the hardware slots and the attribute conversions of fixes,
// compiled on first use; its id from the shader's and the variant's number (shader ids stay below 2^24)
// The vertex module without its point size writes, which go to a temp: NV3x has no VP_RESULT_EN and takes POINT_SIZE
// only from programs writing none (UNVERIFIED: Mesa NV30 writes PSZ with no enable)
inline bool strip_psize(const S::Module& in, S::Module& out) {
    out = S::Module{};
    if (!out.copy_header(in)) return false;
    const uint32_t t = out.temp();
    for (S::Inst i : in.code) {
        if (i.dst.file == S::File::kOutput && i.dst.index < in.outputs.size() && in.outputs[i.dst.index].sem == S::Sem::kPointSize) {
            if (i.dst.rel != S::kNoRel) return false;
            i.dst.file = S::File::kTemp, i.dst.index = t;
        }
        if (!out.code.push(i)) return false;
    }
    return !out.failed();
}

// Driver constants of point_grid(): vec4 0 {scale x, y, translate x, y} of the viewport, 1 {1 / scale x, y, the row sign,
// the rounded fixed size}
constexpr uint16_t kPointGridBuf = 0xfff0;
inline float round_even(float v) {
    const float f = __builtin_floorf(v), r = v - f;
    return r > 0.5f || (r == 0.5f && __builtin_fmodf(f, 2.0f) != 0.0f) ? f + 1.0f : f;
}
inline float grid_size(float s) { return round_even(s < 1.0f ? 1.0f : s > kMaxPointSize ? kMaxPointSize : s); }
// Points without sprite rules (GL 2.1 section 3.4.1), which the hardware draws as squares of any size around the exact
// centre: the size rounded half to even within [1, max], the centre on GL's pixel grid in window coordinates (odd sizes
// floor(u) + 1/2, even ones floor(u + 1/2); rows against GL's y by the sign) and back to clip space, before each return.
// Outside the view volume in x or y the position stays for the clipper. grid 1: the program's size writes go to a temp
inline bool point_grid(const S::Module& in, uint8_t grid, S::Module& out) {
    out = S::Module{};
    if (!out.copy_header(in)) return false;
    uint32_t pos = ~0u, psz = ~0u;
    for (uint32_t o = 0; o < in.outputs.size(); ++o) {
        if (in.outputs[o].sem == S::Sem::kPosition) pos = o;
        if (in.outputs[o].sem == S::Sem::kPointSize) psz = o;
    }
    if (pos == ~0u || (grid == 2 && psz == ~0u)) return false;
    const uint32_t tp = out.temp(), ts = out.temp(), k = out.temp(), u = out.temp(), c = out.temp();
    const uint32_t im = out.imm_f(0.5f, 1.0f, kMaxPointSize, 0.0f);
    const S::Src g0 = S::csrc(kPointGridBuf, 0), g1 = S::csrc(kPointGridBuf, 1);
    const S::Src half = S::msrc(im, S::swz_rep(0)), tz = S::swizzled(g0, S::swz(2, 3, 2, 3)), sign = S::swizzled(g1, S::swz_rep(2));
    auto rx = [](uint32_t r, uint8_t cc) { return S::rsrc(r, S::swz_rep(cc)); };
    auto e = [&](S::Op op, S::Dst d, S::Src a, S::Src b = {}, S::Src cc = {}) { out.emit(op, d, a, b, cc); };
    auto snap = [&] {
        S::Src size = S::swizzled(g1, S::swz_rep(3));
        if (grid == 2) {
            e(S::Op::kMax, S::rdst(ts, 1), rx(ts, 0), S::msrc(im, S::swz_rep(1)));
            e(S::Op::kMin, S::rdst(ts, 1), rx(ts, 0), S::msrc(im, S::swz_rep(2)));
            e(S::Op::kRound, S::rdst(ts, 1), rx(ts, 0));
            e(S::Op::kMov, S::odst(psz, 1), rx(ts, 0));
            size = rx(ts, 0);
        }
        e(S::Op::kMul, S::rdst(k, 1), size, half); // k.x 1/2 after the floor for odd sizes, k.y before it for even ones
        e(S::Op::kFract, S::rdst(k, 1), rx(k, 0));
        e(S::Op::kAdd, S::rdst(k, 2), half, S::neg(rx(k, 0)));
        e(S::Op::kRcp, S::rdst(k, 4), rx(tp, 3));
        e(S::Op::kAdd, S::rdst(c, 1), rx(tp, 3), S::neg(S::abs(rx(tp, 0))));
        e(S::Op::kAdd, S::rdst(c, 2), rx(tp, 3), S::neg(S::abs(rx(tp, 1))));
        e(S::Op::kMin, S::rdst(c, 1), rx(c, 0), rx(c, 1));
        e(S::Op::kSge, S::rdst(c, 1), rx(c, 0), S::msrc(im, S::swz_rep(3)));
        e(S::Op::kMul, S::rdst(u, 3), S::rsrc(tp), rx(k, 2)); // window = clip / w * scale + translate
        e(S::Op::kMul, S::rdst(u, 3), S::rsrc(u), g0);
        e(S::Op::kAdd, S::rdst(u, 3), S::rsrc(u), tz);
        e(S::Op::kMul, S::rdst(u, 2), S::rsrc(u), sign);
        e(S::Op::kAdd, S::rdst(u, 3), S::rsrc(u), rx(k, 1));
        e(S::Op::kFloor, S::rdst(u, 3), S::rsrc(u));
        e(S::Op::kAdd, S::rdst(u, 3), S::rsrc(u), rx(k, 0));
        e(S::Op::kMul, S::rdst(u, 2), S::rsrc(u), sign);
        e(S::Op::kAdd, S::rdst(u, 3), S::rsrc(u), S::neg(tz));
        e(S::Op::kMul, S::rdst(u, 3), S::rsrc(u), g1);
        e(S::Op::kMul, S::rdst(u, 3), S::rsrc(u), rx(tp, 3));
        e(S::Op::kSel, S::odst(pos, 3), rx(c, 0), S::rsrc(u), S::rsrc(tp));
        e(S::Op::kMov, S::odst(pos, 0xc), S::rsrc(tp));
    };
    e(S::Op::kMov, S::rdst(tp), S::msrc(im, S::swz_rep(3)));
    e(S::Op::kMov, S::rdst(ts), S::msrc(im, S::swz_rep(1)));
    auto moved = [&](S::File f, uint32_t idx) { return f == S::File::kOutput && (idx == pos || idx == psz); };
    for (S::Inst i : in.code) {
        if (i.op == S::Op::kRet) snap();
        if (moved(i.dst.file, i.dst.index)) {
            if (i.dst.rel != S::kNoRel) return false;
            i.dst.file = S::File::kTemp, i.dst.index = i.dst.index == pos ? tp : ts;
        }
        for (S::Src& s : i.src)
            if (moved(s.file, s.index)) {
                if (s.rel != S::kNoRel) return false;
                s.file = S::File::kTemp, s.index = s.index == pos ? tp : ts, s.buf = 0;
            }
        if (!out.code.push(i)) return false;
    }
    snap();
    return !out.failed();
}

template <typename D> VpVariant* vp_variant(const D* d, ShaderObj* o, const S::Module& ir, uint8_t keep, uint32_t fixes, bool no_psize,
                                            uint8_t grid, const char*& why) {
    for (size_t i = 0; i < o->vps.size(); ++i)
        if (o->vps[i]->keep == keep && o->vps[i]->fixes == fixes && o->vps[i]->no_psize == no_psize && o->vps[i]->grid == grid)
            return o->vps[i]->ok ? o->vps[i] : (why = o->vps[i]->why, nullptr);
    if (o->vps.size() >= 255) return refuse(why, "draw: vertex program variants"), nullptr;
    VpVariant* v = usr::make<VpVariant>();
    if (!v) return refuse(why, "draw: out of memory"), nullptr;
    v->keep = keep, v->fixes = fixes, v->no_psize = no_psize, v->grid = grid, v->id = static_cast<uint32_t>(o->vps.size() + 1) << 24 | o->id;
    S::Module* sm = no_psize || grid ? usr::make<S::Module>() : nullptr;
    if (grid && (!sm || !point_grid(ir, grid, *sm))) v->why = "vertex program of points on the pixel grid";
    else if (!grid && no_psize && (!sm || !strip_psize(ir, *sm))) v->why = "vertex program without point size";
    else v->ok = vp::compile(sm ? *sm : ir, curie(d) ? vp::kNv40 : vp::kNv30, v->vp, &v->why, keep, fixes);
    usr::destroy(sm);
    if (!v->ok && !v->why) v->why = "vertex program";
    if (!o->vps.push(v)) return usr::destroy(v), refuse(why, "draw: out of memory"), nullptr;
    return v->ok ? v : (why = v->why, nullptr);
}

// The layout of the depth buffer z for targets of layout swizzled (colours bound), w x h: RT_FORMAT has one type and
// size for colour and zeta, so z follows the colours, converted first; alone it keeps its layout
template <typename D> bool zs_layout(const D* d, const P::Surface& z, bool colours, bool& swizzled, uint32_t w, uint32_t h,
                                     bool& convert, const char*& why) {
    const bool now = zs_swizzled(d, z.mem, z.fmt, z.width, z.height);
    if (!colours) swizzled = now;
    convert = swizzled != now;
    if (colours && swizzled && (z.width != w || z.height != h)) return refuse(why, "swizzled colour target with a depth buffer of another size");
    if (convert && !zs_record_fits(z.mem, z.fmt, z.width, z.height)) return refuse(why, "depth buffer without a layout record");
    return true;
}

// A multisampled depth texture as zeta: linear rows of its samples, no layout record (never swizzled)
inline bool ms_zeta(const P::Surface& z, uint32_t samples, Surf& o, const char*& why) {
    P::Texture t;
    t.fmt = z.fmt, t.width = z.tex_width, t.height = z.tex_height, t.levels = z.levels, t.samples = z.samples;
    TexLayout l;
    if (z.samples != samples || z.driver_zs || !z.tex_width || z.width != z.tex_width || z.height != z.tex_height || !tex_layout(t, true, l) ||
        (z.mem.vram & 63) || z.mem.vram > 0xffffffffu)
        return refuse(why, "multisampled depth target");
    o = {static_cast<uint32_t>(z.mem.vram), l.pitch, rt_zeta(z.fmt)};
    return true;
}
// MULTISAMPLE_CONTROL: the sample mask in each pixel's nibble of a 2 x 2 quad (g70-validation.md), sample s bit s
// (UNVERIFIED for 2x), alpha to coverage bit 4 and to one bit 8 (Mesa nv30-40_3d.xml.h, RPCS3 rsx_decode.h:4010-4027),
// enable with multisample rasterization; all samples and off otherwise, as GL ignores them then (nv30_state_validate.c)
// Sample positions x | y << 4 in 1/16 pixel: 2x diagonal (UNVERIFIED which one), 4x the square grid (g70-validation.md)
constexpr uint8_t kSamplePos2[2] = {0x44, 0xcc}, kSamplePos4[4] = {0x44, 0x4c, 0xc4, 0xcc};
inline uint32_t ms_control(const P::State& st, uint32_t samples) {
    if (samples < 2 || !(st.rs.flags & abi::kPipeRsMultisample)) return 0xffff0000u;
    const uint32_t m = st.ms.mask & ((1u << samples) - 1u);
    return m * 0x1111u << 16 | (st.ms.alpha_to_one ? 0x100u : 0u) | (st.ms.alpha_to_coverage ? 0x10u : 0u) | 1u;
}

// The polygon stipple variant of fragment shader o (prim_aa.h poly_stipple_fs): false without a free unit
inline bool stipple_program(ShaderObj* o, const S::Module& ir) {
    if (!o->stipple_tried) {
        o->stipple_tried = true;
        S::Module* m = usr::make<S::Module>();
        if (m && gpu::core::util::poly_stipple_fs(ir, *m, 16, &o->stipple_unit)) o->stipple_ir = m;
        else usr::destroy(m);
    }
    return o->stipple_ir != nullptr;
}

// The smooth point variant of fragment shader o (prim_aa.h point_aa_fs)
inline bool point_program(ShaderObj* o, const S::Module& ir) {
    if (!o->point_tried) {
        o->point_tried = true;
        S::Module* m = usr::make<S::Module>();
        if (m && gpu::core::util::point_aa_fs(ir, *m)) o->point_ir = m;
        else usr::destroy(m);
    }
    return o->point_ir != nullptr;
}

// Multisampled points, smooth or without sprite rules, cover the samples in the circle of their size (GL 2.1 section
// 3.3.3), alpha unchanged. Drawn once per sample with that sample alone in MULTISAMPLE_CONTROL's mask: the copy of
// fragment module in kills where the sample, at the offset kPointSampleBuf (pixels, PointCoord's axes) from the pixel
// centre, lies outside; the size from the PointCoord derivative as point_aa_fs. False with forced early tests
inline bool point_ms_fs(const S::Module& in, S::Module& out) {
    using S::Op;
    out = S::Module{};
    if (in.stage != S::Stage::kFragment || !out.copy_header(in)) return false;
    bool late = false;
    for (const S::Inst& i : in.code) late |= i.op == Op::kKill;
    for (const S::Io& o : in.outputs) late |= o.sem == S::Sem::kDepth || o.sem == S::Sem::kSampleMask;
    if (in.early_depth && late) return false;
    out.early_depth = false;
    const uint32_t pc = out.input(S::Sem::kPointCoord, 0, S::Interp::kSmooth, 0x3), t = out.temp();
    const uint32_t im = out.imm_f(-0.5f, 0.25f, 0.0f, 0.0f);
    auto rx = [](uint32_t r, uint8_t c) { return S::rsrc(r, S::swz_rep(c)); };
    // t.x = size = 1 / |d PointCoord.x / dx|; t.yz = (PointCoord - 1/2) size + offset; kill where |t.yz|^2 > size^2 / 4
    out.emit(Op::kDdx, S::rdst(t, 0x1), S::isrc(pc, S::swz_rep(0)));
    out.emit(Op::kRcp, S::rdst(t, 0x1), S::abs(rx(t, 0)));
    out.emit(Op::kAdd, S::rdst(t, 0x6), S::isrc(pc, S::swz(0, 0, 1, 0)), S::msrc(im, S::swz_rep(0)));
    out.emit(Op::kMul, S::rdst(t, 0x6), S::rsrc(t), rx(t, 0));
    out.emit(Op::kAdd, S::rdst(t, 0x6), S::rsrc(t), S::csrc(fp::kPointSampleBuf, 0, S::swz(0, 0, 1, 0)));
    out.emit(Op::kDp2, S::rdst(t, 0x8), S::rsrc(t, S::swz(1, 2, 1, 2)), S::rsrc(t, S::swz(1, 2, 1, 2)));
    out.emit(Op::kMul, S::rdst(t, 0x1), rx(t, 0), rx(t, 0));
    out.emit(Op::kMul, S::rdst(t, 0x1), rx(t, 0), S::msrc(im, S::swz_rep(1)));
    out.emit(Op::kSgt, S::rdst(t, 0x1), rx(t, 3), rx(t, 0));
    out.emit(Op::kKill, {}, rx(t, 0));
    for (const S::Inst& i : in.code) out.code.push(i);
    return !out.failed();
}
inline bool point_ms_program(ShaderObj* o, const S::Module& ir) {
    if (!o->point_ms_tried) {
        o->point_ms_tried = true;
        S::Module* m = usr::make<S::Module>();
        if (m && point_ms_fs(ir, *m)) o->point_ms_ir = m;
        else usr::destroy(m);
    }
    return o->point_ms_ir != nullptr;
}

// stb: the stipple texture of st's pattern, when the program's discard may draw it
template <typename D> bool plan_draw(const D* d, const P::State& st, const P::Draw& dr, DrawPlan& p, const char*& why,
                                     const P::TexBinding* stb = nullptr) {
    const bool c40 = curie(d);
    const DrawPlan empty_plan{};
    p = empty_plan;
    if (!st.vs || !st.fs || !st.fs_ir) return refuse(why, "draw: shaders");
    if (st.gs || st.tcs || st.tes || st.ff) return refuse(why, "draw: geometry or tessellation");
    if (st.so.nbuf || (st.rs.flags & abi::kPipeRsDiscard)) return refuse(why, "draw: stream output");
    uint32_t qdma, qoff, qbytes;
    if (st.count_prims || st.count_stats || (st.count_samples && !trait_query(d, qdma, qoff, qbytes))) return refuse(why, "draw: queries");
    if (st.gfx_stores) return refuse(why, "draw: storage");
    if (st.views > 1) return refuse(why, "draw: viewports");
    const uint32_t ns = P::target_samples(st);
    if (dr.instances != 1 || dr.base_instance) return refuse(why, "draw: instances");
    if (dr.prim > abi::PipePrim::kPolygon) return refuse(why, "draw: primitive");
    p.prim = static_cast<uint32_t>(dr.prim) + 1; // BEGIN_END: GL order from 1
    const P::Raster& rs = st.rs;
    if (rs.flags & abi::kPipeRsClipHalfZ) return refuse(why, "draw: raster mode");
    const bool polys = dr.prim >= abi::PipePrim::kTriangles;
    const bool front_pts = polys && rs.poly_front == abi::PipePolyMode::kPoint, back_pts = polys && rs.poly_back == abi::PipePolyMode::kPoint;
    p.points = dr.prim == abi::PipePrim::kPoints || front_pts || back_pts;
    if (rs.clip_mask >> 8) return refuse(why, "draw: clip distances");
    if (rs.poly_front > abi::PipePolyMode::kPoint || rs.poly_back > abi::PipePolyMode::kPoint) return refuse(why, "draw: polygon mode");
    // where the stipple counter of polygon edges restarts on the hardware is not known
    if ((rs.flags & abi::kPipeRsLineStipple) && polys && (rs.poly_front == abi::PipePolyMode::kLine || rs.poly_back == abi::PipePolyMode::kLine))
        return refuse(why, "draw: stipple of polygon edges");
    if (rs.offset_clamp != 0.0f && (rs.flags & (abi::kPipeRsOffsetFill | abi::kPipeRsOffsetLine | abi::kPipeRsOffsetPoint)))
        return refuse(why, "draw: polygon offset clamp");
    // targets: one colour format, the smallest size of them all
    Targets& t = p.t;
    const bool r8b8 = trait_rt_r8_as_b8(d);
    if (st.ncolor > (c40 ? 4u : 2u)) return refuse(why, "draw: render targets");
    p.rt_w = p.rt_h = kMaxTexSize;
    for (uint32_t i = 0; i < st.ncolor; ++i) {
        const P::Surface& s = st.color[i];
        if (!s.valid()) return refuse(why, "draw: unbound colour target");
        bool swz, tall;
        uint32_t w, h;
        if (!colour_target(d, s, t.color[i], swz, w, h, tall, why)) return false;
        if (tall && p.tall.mask && p.tall.h != h) return refuse(why, "draw: swizzled targets 1 pixel wide of different heights");
        if (tall) p.tall.mask |= 1u << i, p.tall.level_off[i] = t.color[i].off, p.tall.h = h;
        if (i && t.color[i].fmt != t.color[0].fmt) return refuse(why, "draw: colour targets of different formats");
        if (s.samples != ns) return refuse(why, "draw: colour targets of different sample counts");
        // swizzled: one size for all (RT_FORMAT log2 sizes)
        if (i && (swz != t.swizzled || (swz && (w != p.rt_w || h != p.rt_h)))) return refuse(why, "draw: colour targets of different layouts");
        t.swizzled = swz;
        p.rt_w = w < p.rt_w ? w : p.rt_w, p.rt_h = h < p.rt_h ? h : p.rt_h;
    }
    t.colors = st.ncolor;
    if (st.zs.valid() && (st.zs.samples > 1 || ns > 1)) {
        const P::Surface& z = st.zs;
        if (trait_in_gart(d, z.mem.vram) || !ms_zeta(z, ns, t.zeta, why)) return refuse(why, why ? why : "multisampled depth target");
        t.has_zeta = true;
        p.rt_w = z.width < p.rt_w ? z.width : p.rt_w, p.rt_h = z.height < p.rt_h ? z.height : p.rt_h;
        p.stencil = st.ds.stencil && t.zeta.fmt == kRtZ24S8;
    } else if (st.zs.valid()) {
        const P::Surface& z = st.zs;
        const uint32_t code = rt_zeta(z.fmt);
        if (!code || !z.driver_zs || (z.mem.vram & 63) || trait_in_gart(d, z.mem.vram) || z.mem.vram > 0xffffffffu) return refuse(why, "draw: depth target");
        if (trait_gpu_big_endian(d) && code == kRtZ16 && st.ncolor && t.color[0].fmt != kRtR5G6B5)
            return refuse(why, "draw: Z16 with a colour target of another size"); // RSX: equal bytes per pixel
        if (!zs_layout(d, z, st.ncolor != 0, t.swizzled, p.rt_w, p.rt_h, p.zs_convert, why)) return false;
        t.has_zeta = true, t.zeta = {static_cast<uint32_t>(z.mem.vram), t.swizzled ? 0u : zs_pitch(z.fmt, z.width), code};
        p.rt_w = z.width < p.rt_w ? z.width : p.rt_w, p.rt_h = z.height < p.rt_h ? z.height : p.rt_h;
        p.stencil = st.ds.stencil && code == kRtZ24S8;
    }
    if (!st.ncolor && !t.has_zeta) return refuse(why, "draw: no target");
    if (st.ds.bounds && t.has_zeta && !trait_depth_bounds(d)) return refuse(why, "draw: depth bounds test");
    if (ns > 1 && trait_gpu_big_endian(d) && t.has_zeta && t.zeta.fmt == kRtZ16 && st.ncolor && t.color[0].fmt != kRtR5G6B5)
        return refuse(why, "draw: Z16 with a colour target of another size"); // RSX: equal bytes per pixel
    t.width = p.rt_w, t.height = p.rt_h, t.samples = ns;
    p.ms_ctrl = ms_control(st, ns);
    if (st.scissor_en && (!st.scissor.w || !st.scissor.h || st.scissor.x >= p.rt_w || st.scissor.y >= p.rt_h)) p.empty = true;
    const bool lower_left = rs.flags & abi::kPipeRsFragCoordLowerLeft;
    const uint32_t at = rs.coord_row != abi::kPipeNone ? rs.coord_row : lower_left ? p.rt_h : 0u;
    if (lower_left ? at > 0xfff : at != 0) return refuse(why, "draw: FragCoord origin");
    // programs
    const ShaderObj* vs = reinterpret_cast<const ShaderObj*>(st.vs);
    ShaderObj* fs = obj(st.fs);
    if (!vs->ok || vs->stage != S::Stage::kVertex || !fs->ok || fs->stage != S::Stage::kFragment) return refuse(why, "draw: shaders");
    if (vs->vp.int_attribs) return refuse(why, "draw: integer attributes");
    p.vs = vs, p.vp = &vs->vp, p.vp_id = vs->id;
    // clip distances: six hardware slots (VP_CLIP_PLANES_ENABLE), the enabled ones packed in when beyond 0-5
    const uint8_t cm = static_cast<uint8_t>(rs.clip_mask);
    if (cm & ~vs->vp.clip_src) return refuse(why, "draw: clip distance the shader does not write");
    if (__builtin_popcount(cm) > 6) return refuse(why, "draw: more than 6 clip distances");
    // attribute formats the program normalizes
    uint32_t fixes = 0, seen = 0;
    for (uint32_t i = 0; i < st.nattrib; ++i) {
        const P::Attrib& a = st.attrib[i];
        uint32_t type, size, elem, fix;
        if (a.location >= 16 || (seen >> a.location & 1)) continue; // the first of a location is fetched
        seen |= 1u << a.location;
        if ((vs->vp.attribs >> a.location & 1) && vtx_format(a.fmt, type, size, elem, fix)) fixes |= fix << (2 * a.location);
    }
    uint8_t keep = vs->vp.clip_keep;
    // NV3x: POINT_SIZE unless the program's size is asked for, its writes stripped then (strip_psize)
    const bool no_psize = !c40 && vs->vp.writes_psize && !(rs.flags & abi::kPipeRsProgPointSize);
    // multisampled smooth points and those without sprite rules are round (point_ms_fs); other points without sprite
    // rules on GL's grid (point_grid), but not the vertices of polygon mode POINT, which stay sprites (facing and offset
    // come from the unsnapped triangle)
    const bool round = p.points && ns > 1 && (rs.flags & abi::kPipeRsMultisample) &&
                       (rs.flags & (abi::kPipeRsPointSmooth | abi::kPipeRsPointSprite)) != abi::kPipeRsPointSprite;
    if (round) {
        if (polys && !(front_pts && back_pts)) return refuse(why, "draw: multisampled round points with faces not drawn as points");
        p.ms_round = ns;
    } else if (dr.prim == abi::PipePrim::kPoints && !(rs.flags & (abi::kPipeRsPointSprite | abi::kPipeRsPointSmooth))) {
        p.grid = vs->vp.writes_psize && (rs.flags & abi::kPipeRsProgPointSize) ? 2 : 1;
    }
    if ((cm & ~keep) || fixes || no_psize || p.grid) {
        const VpVariant* v = vp_variant(d, obj(st.vs), *st.vs_ir, cm & ~keep ? cm : keep, fixes, no_psize, p.grid, why);
        if (!v) return false;
        p.vp = &v->vp, p.vp_id = v->id, keep = v->keep;
    }
    for (uint32_t i = 0; i < 8; ++i)
        if (cm >> i & 1) p.clip_planes |= 2u << (4 * __builtin_popcount(keep & ((1u << i) - 1))); // Mesa nv30_state_validate.c
    fp::Key key;
    bool pcoord = false;
    for (size_t i = 0; i < st.fs_ir->inputs.size(); ++i) pcoord = pcoord || st.fs_ir->inputs[i].sem == S::Sem::kPointCoord;
    key.pcoord_flip = pcoord && (rs.flags & abi::kPipeRsPointSpriteLowerLeft);
    key.ddy_neg = c40 && lower_left; // RSX, G70: g70-validation.md, ps3 Mesa 7ae5fa905b4
    key.fp32_out = st.ncolor && rt_fp32(t.color[0].fmt); // FP16 exports truncate (g70-validation.md, mesa 6a4762ba93c)
    // depth buffers sampled in the layout they have; NV3x reads rectangles of linear ones only
    for (size_t i = 0; i < st.fs_ir->samplers.size(); ++i) {
        const uint32_t u = st.fs_ir->samplers[i].unit;
        if (u >= 16) continue;
        const P::TexBinding& tb = st.tex[1][u];
        if (!tb.bound() || !tb.tex.driver_zs || !zs_swizzled(d, tb.tex.mem, tb.tex.fmt, tb.tex.width, tb.tex.height)) continue;
        if (!c40 && (tb.tex.target == abi::PipeTexTarget::kRect || tb.samp.unnormalized)) p.zs_linearize |= 1u << u;
        else p.zs_swz |= 1u << u;
    }
    for (size_t i = 0; i < st.fs_ir->samplers.size(); ++i) {
        const uint32_t u = st.fs_ir->samplers[i].unit;
        if (u < 16 && nv30_scaled(c40, st.tex[1][u], p.zs_swz >> u & 1)) key.unnorm = static_cast<uint16_t>(key.unnorm | 1u << u);
        const P::TexBinding& tb = st.tex[1][u];
        if (u >= 16 || !tb.tex.driver_zs || tb.samp.compare != abi::kPipeNone) continue;
        fp::ZRead& z = key.zread[u];
        const bool z16 = tb.tex.fmt == PipeFmt::kZ16Unorm;
        z.kind = !z16 ? fp::ZKind::kZ24 : c40 && trait_z16_reads_x16(d) ? fp::ZKind::kZ16X16 : fp::ZKind::kZ16;
        if (z.kind != fp::ZKind::kZ16X16 && tb.samp.min != tb.samp.mag)
            return refuse(why, "draw: depth texture read with different min and mag filters");
        z.linear = z.kind != fp::ZKind::kZ16X16 && tb.samp.mag == abi::PipeFilter::kLinear;
        z.texels = (!c40 && !(p.zs_swz >> u & 1)) || tb.tex.target == abi::PipeTexTarget::kRect;
        for (int k = 0; k < 4; ++k) z.swz[k] = tb.tex.swizzle[k];
    }
    for (size_t i = 0; i < st.fs_ir->samplers.size(); ++i) {
        const uint32_t u = st.fs_ir->samplers[i].unit;
        fp::TexSwz ts;
        if (u < 16 && st.tex[1][u].bound() && fp_remap(d, st.tex[1][u], ts)) key.tswz[u] = ts;
        if (u >= 16 || !st.tex[1][u].bound() || !fp32_filtered(st.tex[1][u], c40)) continue;
        const P::Texture& t = st.tex[1][u].tex;
        const P::Sampler& s = st.tex[1][u].samp;
        fp::FiltF32& f = key.f32[u];
        f.on = p.fp32_filter = true;
        f.dims = t.target == abi::PipeTexTarget::k1D ? 1 : t.target == abi::PipeTexTarget::k3D ? 3 : 2;
        f.texels = t.target == abi::PipeTexTarget::kRect || s.unnormalized;
        f.cube = t.target == abi::PipeTexTarget::kCube;
        f.min_lin = s.min == abi::PipeFilter::kLinear, f.mag_lin = s.mag == abi::PipeFilter::kLinear;
        f.mip = s.mip == abi::PipeMipFilter::kNone ? 0 : s.mip == abi::PipeMipFilter::kNearest ? 1 : 2;
        static constexpr fp::Wrap kWrap[6] = {fp::Wrap::kRepeat, fp::Wrap::kMirror, fp::Wrap::kEdge, fp::Wrap::kBorder,
                                              fp::Wrap::kMirrorEdge, fp::Wrap::kBorder}; // by PipeWrap, GL_CLAMP last
        for (int k = 0; k < 2; ++k) f.wrap[k] = static_cast<uint32_t>(s.wrap[k]) < 6 ? kWrap[static_cast<uint32_t>(s.wrap[k])] : fp::Wrap::kEdge;
        for (int k = 0; k < 2; ++k) // GL_CLAMP of nearest filters: to the edge
            if (s.wrap[k] == abi::PipeWrap::kClamp && !f.min_lin && !f.mag_lin) f.wrap[k] = fp::Wrap::kEdge;
        for (int k = 0; k < 3; ++k) // GL_CLAMP reads the border where texels are filtered (plan_texture)
            if (s.wrap[k] == abi::PipeWrap::kClamp && (f.min_lin || f.mag_lin)) f.clamp = static_cast<uint8_t>(f.clamp | 1u << k);
    }
    const bool all = st.fs_ir->color0_all && st.ncolor > 1;
    if (all && trait_no_rt_broadcast(d)) key.targets = static_cast<uint8_t>(st.ncolor);
    for (uint32_t i = 0; i < st.ncolor && r8b8; ++i)
        key.remap[i] = st.color[i].fmt == PipeFmt::kR8Unorm ? fp::Remap::kRtoB : st.color[i].fmt == PipeFmt::kR8G8Unorm ? fp::Remap::kRGtoGB : fp::Remap::kNone;
    // polygon stipple of filled faces (GL 2.1 section 3.5.6): the program discards by the pattern texture at a free
    // unit; POLYGON_STIPPLE_PATTERN without one or with set polystipple_hw
    const bool fill_f = rs.poly_front == abi::PipePolyMode::kFill, fill_b = rs.poly_back == abi::PipePolyMode::kFill;
    if ((rs.flags & abi::kPipeRsPolyStipple) && polys && (fill_f || fill_b)) {
        if (!fill_f || !fill_b) return refuse(why, "draw: polygon stipple with line or point faces");
        if (stb && !d->p3d.stipple_hw && stipple_program(fs, *st.fs_ir)) {
            key.stipple = p.fp_stipple = true;
            fp::TexSwz ts;
            if (fp_remap(d, *stb, ts)) key.tswz[fs->stipple_unit] = ts;
        } else {
            p.hw_stipple = true;
        }
    }
    // smooth points (GL 2.1 section 3.3.2): squares of their size, the program weighting alpha by the circle; multisample
    // rasterization makes them round without changing alpha (3.3.3: p.ms_round); LINE_SMOOTH off then (GL 4.6 14.5.4)
    const bool ms_rast = ns > 1 && (rs.flags & abi::kPipeRsMultisample);
    if (p.ms_round) {
        if (key.stipple) return refuse(why, "draw: polygon stipple with round points");
        if (!point_ms_program(fs, *st.fs_ir)) return refuse(why, "draw: multisampled point fragment program");
        key.point_ms = true;
    } else if ((rs.flags & abi::kPipeRsPointSmooth) && p.points) {
        if (polys && !(front_pts && back_pts)) return refuse(why, "draw: smooth points with faces not drawn as points");
        if (!point_program(fs, *st.fs_ir)) return refuse(why, "draw: smooth point fragment program");
        key.point_aa = true;
    }
    p.line_smooth = (rs.flags & abi::kPipeRsLineSmooth) && !ms_rast;
    p.ms_round_up = key.pcoord_flip;
    const S::Module& fir = key.stipple ? *fs->stipple_ir : key.point_aa ? *fs->point_ir : key.point_ms ? *fs->point_ms_ir : *st.fs_ir;
    if (!(p.fv = fp_variant(d, fs, fir, key, why))) return false;
    const fp::Program& fpr = p.fv->prog;
    t.broadcast = all && key.targets == 1;
    // sprites: the point coordinate replaces its texcoord across each point (nv30_state_validate.c point coord)
    if (p.points && fpr.pcoord != fp::kNoTexcoord) {
        // POINT_SPRITE applies to every primitive: polygons as points only when filled faces cannot appear (UNVERIFIED)
        const bool filled = dr.prim >= abi::PipePrim::kTriangles &&
                            (rs.poly_front != abi::PipePolyMode::kPoint || rs.poly_back != abi::PipePolyMode::kPoint);
        if (filled) return refuse(why, "draw: point coordinate with mixed polygon modes");
        p.point_sprite = kPointSpriteEnable | 1u << (8 + fpr.pcoord);
    }
    // targets the program writes no colour to keep their pixels
    const uint32_t written = t.broadcast ? (1u << st.ncolor) - 1u : fpr.colors;
    if (!c40 && st.ncolor > 1 && (written & 3) != 3) return refuse(why, "draw: target without a colour (NV30)");
    // SHADE_MODEL applies to both colours
    bool flat = rs.flags & abi::kPipeRsFlatShade, smooth = false;
    for (size_t i = 0; i < st.fs_ir->inputs.size(); ++i) {
        const S::Io& io = st.fs_ir->inputs[i];
        if (io.sem != S::Sem::kColor) continue;
        if (io.interp == S::Interp::kFlat) flat = true;
        else smooth = true;
    }
    if (flat && smooth && !(rs.flags & abi::kPipeRsFlatShade)) return refuse(why, "draw: flat and smooth colours");
    p.shade = flat ? kGlFlat : kGlSmooth;
    // one set of blend factors and equations; enables and masks per target on NV40. A logic op replaces blending, on
    // float targets it has no effect (GL 2.1 section 4.1.10, GL 4.6 section 17.3.9)
    const bool logic = st.ncolor && st.blend[0].logic && !rt_float(t.color[0].fmt);
    if (logic) p.logic_op = 0x1500u + static_cast<uint32_t>(st.blend[0].logic_op);
    const P::Blend* b0 = nullptr;
    for (uint32_t i = 0; i < st.ncolor; ++i) {
        const P::Blend& b = st.blend[i];
        const uint8_t m = written >> i & 1 ? b.color_mask : 0;
        const bool on = b.enable && !st.blend[0].logic;
        if (i == 0) p.color_mask = mask_bits(m);
        else if (c40) p.mrt_mask |= mrt_bits(m, i);
        else if (m != (st.blend[0].color_mask & 0xf) || on != (st.blend[0].enable && !st.blend[0].logic))
            return refuse(why, "draw: per-target masks (NV30)");
        if (!on) continue;
        if (b.dual_source()) return refuse(why, "draw: dual-source blending");
        if (rt_fp32(t.color[0].fmt)) return refuse(why, "draw: blending into FP32"); // nv30_format.c: FP32 targets without B
        if (gl_blend(b.src_rgb) == ~0u || gl_blend(b.dst_rgb) == ~0u || gl_blend(b.src_a) == ~0u || gl_blend(b.dst_a) == ~0u)
            return refuse(why, "draw: blend factor");
        if (!c40 && b.eq_a != b.eq_rgb) return refuse(why, "draw: separate alpha equation (NV30)");
        if (b0 && (b.src_rgb != b0->src_rgb || b.dst_rgb != b0->dst_rgb || b.src_a != b0->src_a || b.dst_a != b0->dst_a ||
                   b.eq_rgb != b0->eq_rgb || b.eq_a != b0->eq_a))
            return refuse(why, "draw: per-target blend functions");
        b0 = &b;
    }
    if (b0 && !st.blend[0].enable && !c40) return refuse(why, "draw: blending without target 0 (NV30)");
    p.blend = b0 != nullptr;
    // textures the fragment program samples
    for (uint32_t u = 0; u < 16; ++u) {
        if (!(fpr.units >> u & 1)) continue;
        const P::TexBinding& tb = p.fp_stipple && u == fs->stipple_unit ? *stb : st.tex[1][u];
        if (!tb.bound()) return refuse(why, "draw: unbound texture");
        UnitPlan& up = p.units[p.nunits++];
        up.unit = u;
        if (!plan_texture(d, tb, p.zs_swz >> u & 1, up.t, why)) return false;
        p.units_mask |= 1u << u;
    }
    // vertex attributes the program reads: from arrays, else the constant of the state
    const int64_t bias = dr.indexed ? dr.base_vertex : 0;
    for (uint32_t i = 0; i < st.nattrib; ++i) {
        const P::Attrib& a = st.attrib[i];
        if (a.location >= 16 || !(vs->vp.attribs >> a.location & 1) || (p.array_mask >> a.location & 1)) continue;
        const P::VertexBuffer& vb = st.vb[a.slot];
        uint32_t type, size, elem, fix;
        if (!vtx_format(a.fmt, type, size, elem, fix)) return refuse(why, "draw: attribute format");
        if (vb.divisor) return refuse(why, "draw: instanced attribute");
        if (vb.stride > 255) return refuse(why, "draw: attribute stride");
        uint32_t gart_io = 0;
        if (trait_gart_addr(d, vb.mem.vram, 0, gart_io)) {
            const int64_t off = static_cast<int64_t>(gart_io) + a.offset + bias * vb.stride;
            if (off < 0 || off > 0x0fffffff) return refuse(why, "draw: attribute offset");
            p.arrays[a.location] = {static_cast<uint32_t>(off) | kVtxBufDma1, type | size << 4 | vb.stride << 8};
        } else {
            if (trait_in_gart(d, vb.mem.vram)) return refuse(why, "draw: attribute offset");
            const int64_t off = static_cast<int64_t>(vb.mem.vram) + a.offset + bias * vb.stride;
            if (off < 0 || off > 0x0fffffff) return refuse(why, "draw: attribute offset");
            p.arrays[a.location] = {static_cast<uint32_t>(off), type | size << 4 | vb.stride << 8};
        }
        p.array_mask |= 1u << a.location;
    }
    p.const_attrs = vs->vp.attribs & ~p.array_mask & 0xffffu;
    if (dr.indexed) {
        const uint32_t ib = st.ib.index_bytes;
        if (ib != 1 && ib != 2 && ib != 4) return refuse(why, "draw: index size");
        // NV4x restarts in hardware (nv30_vbo.c); no 8-bit index format: those go inline as VB_ELEMENT_U16. A restart
        // index wider than the indices never matches (GL 4.6 section 10.3.6): no restart
        p.idx_bytes = ib, p.idx_cpu = ib == 1 || (st.ib.restart_fits() && !c40);
        const uint64_t need = (uint64_t{dr.first} + dr.count) * ib;
        if ((st.ib.mem.size && need > st.ib.mem.size) || (st.ib.mem.vram & (ib - 1))) return refuse(why, "draw: index buffer");
        uint32_t gart_io = 0;
        if (trait_gart_addr(d, st.ib.mem.vram, need, gart_io)) {
            p.idx_off = gart_io, p.idx_fmt = (ib == 4 ? kIdxU32 : kIdxU16) | kIdxDma1;
        } else {
            if (trait_in_gart(d, st.ib.mem.vram) || st.ib.mem.vram + need > 0xffffffffu) return refuse(why, "draw: index buffer");
            p.idx_off = static_cast<uint32_t>(st.ib.mem.vram), p.idx_fmt = ib == 4 ? kIdxU32 : kIdxU16;
        }
    }
    if (dr.first + uint64_t{dr.count} > 0xffffff) return refuse(why, "draw: vertex range");
    return true;
}

// ---- sending ----

template <typename D> void wait_fence(D* d, uint64_t token) {
    FbDev& b = d->base;
    if (!token || !b.hw_fence_passed) return;
    const uint64_t t0 = now_us(d);
    while (!b.hw_fence_passed(&b, token)) {
        nv04::push_kick(d);
        if (d->dead) return;
        if (now_us(d) - t0 > 2000000) return lockup(d, "fragment program fence");
        sleep_ms(d, 1);
    }
}

// Room for a program in the arena: a part is taken again once the fence after its last draw passed
template <typename D> bool fp_place(D* d, uint32_t bytes, uint32_t& off) {
    PipeCtx& c = d->p3d;
    uint32_t base, size;
    fp_arena(d, base, size);
    const uint32_t part = (size / PipeCtx::kParts) & ~63u;
    if (!part || bytes > part) return false;
    uint32_t at = (c.fp_at + 63) & ~63u;
    if (at + bytes > (c.fp_part + 1) * part) {
        if (d->base.hw_fence) c.part_fence[c.fp_part] = d->base.hw_fence(&d->base);
        c.fp_part = (c.fp_part + 1) % PipeCtx::kParts, at = c.fp_part * part;
        wait_fence(d, c.part_fence[c.fp_part]);
        c.part_fence[c.fp_part] = 0;
        if (c.fp_last_off - base >= at && c.fp_last_off - base < at + part) c.fp_last_var = nullptr;
    }
    off = base + at;
    c.fp_at = at + bytes;
    return !d->dead;
}

template <typename D> void idle(D* d) {
    if (!d->p3d.busy) return;
    if (d->base.hw_wait_idle) d->base.hw_wait_idle(&d->base);
    d->p3d.busy = false, d->p3d.wr_lo = ~0ull, d->p3d.wr_hi = 0;
}
// Targets the engine writes: the only engine writes of this pipe (buffer copies are CPU copies after an idle wait)
inline void note_writes(PipeCtx& c, const P::State& st) {
    auto add = [&](const P::Surface& s) {
        const uint64_t n = s.mem.size ? s.mem.size : uint64_t{s.pitch} * s.height;
        if (s.mem.vram < c.wr_lo) c.wr_lo = s.mem.vram;
        if (s.mem.vram + n > c.wr_hi) c.wr_hi = s.mem.vram + n;
    };
    for (uint32_t i = 0; i < st.ncolor; ++i) add(st.color[i]);
    if (st.zs.valid()) add(st.zs);
}

// One index as the vertex fetch reads it
template <typename D> uint32_t index_at(D* d, uint64_t at, uint32_t bytes) {
    const volatile uint8_t* m = vram_cpu(d, static_cast<uint32_t>(at));
    const bool be = trait_vertex_fetch_be(d);
    uint32_t v = 0;
    for (uint32_t k = 0; k < bytes; ++k) v |= uint32_t{m[be ? bytes - 1 - k : k]} << (8 * k);
    return v;
}

// Indices the driver reads: runs between restart indices as primitives of their own, 8-bit ones inline as
// VB_ELEMENT_U16 pairs after one VB_ELEMENT_U32 for an odd count (nv30_vbo.c), the others from the index buffer
template <typename D> void draw_split(D* d, const P::State& st, const DrawPlan& p, const P::Draw& dr) {
    const uint64_t base = st.ib.mem.vram;
    const uint32_t ib = p.idx_bytes, end = dr.first + dr.count;
    // indices a queued draw or clear may still write: an index buffer that was also a target
    if (base + uint64_t{dr.first} * ib < d->p3d.wr_hi && base + uint64_t{end} * ib > d->p3d.wr_lo) idle(d);
    if (ib != 1) m1(d, kIdxBufOffset, p.idx_off), m1(d, kIdxBufFormat, p.idx_fmt);
    for (uint32_t s = dr.first; s < end && !d->dead;) {
        uint32_t e = s;
        while (e < end && !(st.ib.restart_fits() && index_at(d, base + uint64_t{e} * ib, ib) == st.ib.restart_index)) ++e;
        if (e > s) {
            m1(d, kBeginEnd, p.prim);
            if (ib != 1) batches(d, kVbIndexBatch, s, e - s);
            else {
                uint32_t i = s;
                if ((e - s) & 1) m1(d, kVbElementU32, index_at(d, base + i++, 1));
                while (i < e && !d->dead) {
                    const uint32_t words = (e - i) / 2 < 2047 ? (e - i) / 2 : 2047;
                    nv04::push_wait(d, words + 1);
                    if (d->dead) return;
                    ring_word(d, kNi | nv04::push_hdr(kSc3d, kVbElementU16, words));
                    for (uint32_t w = 0; w < words; ++w, i += 2) ring_word(d, index_at(d, base + i + 1, 1) << 16 | index_at(d, base + i, 1));
                    d->free -= words + 1;
                }
            }
            m1(d, kBeginEnd, kPrimStop);
        }
        s = e + 1;
    }
}

template <typename D> uint32_t cbuf_word(D* d, const P::CBuf& cb, uint32_t word) {
    if (uint64_t{word} * 4 + 4 > cb.bytes) return 0;
    if (cb.cpu) {
        uint32_t v;
        __builtin_memcpy(&v, cb.cpu + 4ull * word, 4);
        return v;
    }
    const volatile uint32_t* p = reinterpret_cast<const volatile uint32_t*>(vram_cpu(d, static_cast<uint32_t>(cb.mem.vram + 4ull * word)));
    return trait_gpu_big_endian(d) ? abi::be32_to_cpu(*p) : abi::le32_to_cpu(*p);
}

// Word w of the kPointGridBuf constants: the viewport transform as sent (send_draw), the row sign, the fixed size
inline float point_grid_const(const P::State& st, uint32_t w) {
    const P::Viewport& vp = st.vp;
    const float sx = vp.w * 0.5f, sy = vp.h * 0.5f;
    const float v[8] = {sx, sy, vp.x + sx, vp.y + sy, 1.0f / sx, 1.0f / sy,
                        st.rs.flags & abi::kPipeRsWindowLowerLeft ? -1.0f : 1.0f, grid_size(st.rs.point_size)};
    return w < 8 ? v[w] : 0.0f;
}
template <typename D> bool send_vp(D* d, const P::State& st, const vp::Program& v, uint32_t id, uint32_t fp_texcoords) {
    PipeCtx& c = d->p3d;
    if (c.vp_id != id) {
        load_vp(d, v.words.data(), v.insns(), 0);
        c.vp_id = id;
    }
    const uint32_t n = static_cast<uint32_t>(v.consts.size());
    if ((c.vp_consts.size() < 4ull * n && !c.vp_consts.resize(4ull * n)) || !c.floats.resize(4ull * n)) return false;
    for (uint32_t i = 0; i < n; ++i) {
        const vp::Const& k = v.consts[i];
        for (uint32_t cc = 0; cc < 4; ++cc) {
            uint32_t bits = k.value[cc];
            if (k.kind == vp::ConstKind::kUniform && k.buf == kPointGridBuf) {
                bits = fbits(point_grid_const(st, k.index * 4 + cc));
            } else if (k.kind == vp::ConstKind::kUniform) {
                bits = k.buf < P::kMaxCbufs ? cbuf_word(d, st.cb[0][k.buf], k.index * 4 + cc) : 0u;
                if (k.to_float >> cc & 1) {
                    const float f = static_cast<float>(static_cast<int32_t>(bits));
                    __builtin_memcpy(&bits, &f, 4);
                }
            } else if (k.kind == vp::ConstKind::kInstanceId) {
                bits = 0;
            }
            c.floats[4 * i + cc] = bits;
        }
    }
    // runs of 8 slots that changed since the last upload
    for (uint32_t i = 0; i < n; i += 8) {
        const uint32_t k = n - i < 8 ? n - i : 8;
        if (i + k <= c.vp_known && !__builtin_memcmp(&c.vp_consts[4 * i], &c.floats[4 * i], 16ull * k)) continue;
        vp_consts(d, i, reinterpret_cast<const float*>(&c.floats[4 * i]), k);
        __builtin_memcpy(&c.vp_consts[4 * i], &c.floats[4 * i], 16ull * k);
        if (i <= c.vp_known && i + k > c.vp_known) c.vp_known = i + k;
    }
    // and the texcoords the fragment program reads (nv30_vertprog.c vp_or)
    uint32_t results = v.result_en;
    if (!(st.rs.flags & abi::kPipeRsProgPointSize)) results &= ~kResultEnPointSize; // POINT_SIZE instead
    for (uint32_t i = 0; i < 10; ++i)
        if (fp_texcoords >> i & 1) results |= vp::result_en_texcoord(static_cast<uint8_t>(i));
    start_vp(d, 0, v.attribs, results);
    return true;
}

template <typename D> bool send_fp(D* d, const P::State& st, const FpVariant* fv, uint32_t height, uint32_t point_sprite) {
    PipeCtx& c = d->p3d;
    const fp::Program& f = fv->prog;
    const uint32_t n = static_cast<uint32_t>(f.words.size());
    if (!c.fp_words.resize(n)) return false;
    __builtin_memcpy(c.fp_words.data(), f.words.data(), 4ull * n);
    for (size_t i = 0; i < f.patches.size(); ++i) {
        const fp::Patch& pt = f.patches[i];
        uint32_t raw = pt.buf < P::kMaxCbufs ? cbuf_word(d, st.cb[1][pt.buf], pt.index * 4 + pt.comp) : 0u;
        if (pt.buf == fp::kTexSizeBuf && pt.index < 16) {
            const float sz = float(pt.comp & 1 ? st.tex[1][pt.index].tex.height : st.tex[1][pt.index].tex.width);
            raw = fbits(pt.comp & 2 ? 1.0f / sz : sz);
        }
        if (pt.buf == fp::kTexBorderBuf && pt.index < 16) raw = fbits(st.tex[1][pt.index].samp.border[pt.comp & 3]);
        if (pt.buf == fp::kPointSampleBuf) raw = fbits(pt.comp < 2 ? c.point_sample[pt.comp] : 0.0f);
        if ((pt.buf == fp::kTexLevelBuf || pt.buf == fp::kTexLodBuf) && pt.index < 16) {
            const P::Texture& t = st.tex[1][pt.index].tex;
            const P::Sampler& s = st.tex[1][pt.index].samp;
            const uint32_t top = t.levels - 1, last = t.max_level < top ? t.max_level : top, b = t.base_level;
            const float lv[4] = {float(mip(t.width, b)), float(mip(t.height, b)), float(mip(tex_depth(t), b)), float(last - b)};
            const float ld[4] = {s.lod_bias, s.min_lod, s.max_lod, s.max_lod_bias};
            raw = fbits(pt.buf == fp::kTexLevelBuf ? lv[pt.comp & 3] : ld[pt.comp & 3]);
        }
        c.fp_words[pt.word] = fp::patch_value(pt, raw);
    }
    uint32_t off = c.fp_last_off;
    if (c.fp_last_var != fv || c.fp_last.size() != n || __builtin_memcmp(c.fp_last.data(), c.fp_words.data(), 4ull * n)) {
        if (!fp_place(d, 4 * n, off)) return false;
        write_fp(d, off, c.fp_words.data(), n);
        c.fp_last.swap(c.fp_words);
        c.fp_last_var = fv, c.fp_last_off = off;
    }
    bind_fp(d, off, f.control, f.texcoords);
    const P::Raster& rs = st.rs;
    const bool lower_left = rs.flags & abi::kPipeRsFragCoordLowerLeft;
    const uint32_t at = rs.coord_row != abi::kPipeNone ? rs.coord_row : height;
    set_coords(d, lower_left ? at : 0u, lower_left ? 0x1000u : 0u, point_sprite); // COORD_CONVENTIONS ORIGIN_INVERTED
    return true;
}

template <typename D> void add(D* d, uint32_t m, uint32_t v) {
    if (!d->p3d.state.push({m, v})) lockup(d, "out of memory");
}

// POLYGON_STIPPLE_PATTERN word w (UNVERIFIED): target rows y % 32 == w from the top on the G70, 31 - w on the RSX,
// pixels of a byte from its high bit on the G70, its low bit on the RSX (ps3 Mesa nv30_state_validate.c, 1e79082611d
// and 35bad155e5a, measured in lower left windows of heights 32 n: row[31 - w], row[w]); NV3x unmeasured, as the G70
inline uint32_t stipple_word(const P::Raster& rs, uint32_t w, uint32_t height, bool rsx) {
    const uint32_t y = rsx ? 31 - w : w, lower = rs.flags & abi::kPipeRsFragCoordLowerLeft;
    const uint32_t row = rs.poly_stipple[(lower ? height - 1 - y : y) & 31];
    uint32_t v = 0;
    for (uint32_t x = 0; x < 32; ++x)
        if (row >> (31 - x) & 1) v |= 1u << (rsx ? 8 * (3 - x / 8) + x % 8 : 8 * (x / 8) + 7 - x % 8);
    return v;
}

template <typename D> void send_raster(D* d, const P::State& st, const DrawPlan& p) {
    PipeCtx& c = d->p3d;
    const bool c40 = curie(d);
    c.state.clear();
    add(d, kColorMask, p.color_mask);
    if (c40) add(d, kMrtColorMask, p.mrt_mask);
    add(d, kDitherEnable, 0);
    add(d, kAlphaFuncEnable, 0);
    const P::Blend* b = nullptr;
    uint32_t mrt_blend = 0;
    for (uint32_t i = 0; p.blend && i < st.ncolor; ++i)
        if (st.blend[i].enable) b = b ? b : &st.blend[i], mrt_blend |= i ? 1u << i : 0u;
    add(d, kBlendFuncEnable, b && st.blend[0].enable ? 1u : 0u);
    add(d, kLogicOpEnable, p.logic_op ? 1u : 0u);
    if (p.logic_op) add(d, kLogicOpOp, p.logic_op);
    if (b) {
        add(d, kBlendFuncSrc, gl_blend(b->src_a) << 16 | gl_blend(b->src_rgb));
        add(d, kBlendFuncDst, gl_blend(b->dst_a) << 16 | gl_blend(b->dst_rgb));
        const float* k = st.blend_color;
        if (st.ncolor && rt_float(p.t.color[0].fmt)) { // halves on float targets (nv30_state_validate.c:180-190)
            add(d, kBlendColor, uint32_t{gpu::sw::f2h(k[1])} << 16 | gpu::sw::f2h(k[0]));
            add(d, kBlendColorFloat, uint32_t{gpu::sw::f2h(k[3])} << 16 | gpu::sw::f2h(k[2]));
        } else {
            add(d, kBlendColor, unorm8(k[3]) << 24 | unorm8(k[0]) << 16 | unorm8(k[1]) << 8 | unorm8(k[2]));
        }
        add(d, kBlendEquation, c40 ? gl_eq(b->eq_a) << 16 | gl_eq(b->eq_rgb) : gl_eq(b->eq_rgb));
    }
    add(d, kShadeModel, p.shade);
    add(d, kMultisampleControl, p.ms_ctrl);
    if (c40) add(d, kMrtBlendEnable, mrt_blend);
    // the stencil of both faces: front, then back with its own enable (two-sided)
    const P::DepthStencil& ds = st.ds;
    for (uint32_t face = 0; face < 2; ++face) {
        const P::Stencil& s = face ? ds.back : ds.front;
        const uint32_t m = kStencil + 0x20 * face;
        add(d, m, p.stencil ? 1u : 0u);
        if (!p.stencil) continue;
        add(d, m + 4, s.writemask), add(d, m + 8, gl_compare(s.func)), add(d, m + 12, s.ref), add(d, m + 16, s.mask);
        add(d, m + 20, gl_stencil_op(s.fail)), add(d, m + 24, gl_stencil_op(s.zfail)), add(d, m + 28, gl_stencil_op(s.zpass));
    }
    const bool z = p.t.has_zeta;
    const P::Raster& rs = st.rs;
    // polygon offset: Mesa nv30_state.c sends twice the GL units
    add(d, kPolygonOffsetPointEnable, (rs.flags & abi::kPipeRsOffsetPoint) != 0);
    add(d, kPolygonOffsetLineEnable, (rs.flags & abi::kPipeRsOffsetLine) != 0);
    add(d, kPolygonOffsetFillEnable, (rs.flags & abi::kPipeRsOffsetFill) != 0);
    add(d, kPolygonOffsetFactor, fbits(rs.offset_factor)), add(d, kPolygonOffsetUnits, fbits(rs.offset_units * 2.0f));
    // depth writes or bounds without the test: a test that always passes (UNVERIFIED whether the bounds read the
    // depth buffer with the test off)
    const bool zb = z && ds.bounds && trait_depth_bounds(d);
    add(d, kDepthFunc, z && !ds.depth_test ? kGlNever + 7 : gl_compare(ds.depth_func));
    add(d, kDepthWriteEnable, z && ds.depth_write ? 1u : 0u);
    add(d, kDepthTestEnable, z && (ds.depth_test || ds.depth_write || zb) ? 1u : 0u);
    if (trait_depth_bounds(d)) { // the stored depth in [zmin, zmax]; without a depth buffer every sample passes
        add(d, kDepthBoundsTestEnable, zb ? 1u : 0u);
        add(d, kDepthBoundsZmin, fbits(ds.zmin)), add(d, kDepthBoundsZmax, fbits(ds.zmax));
    }
    add(d, kVpClipPlanesEnable, p.clip_planes);
    add(d, kPolygonModeFront, kGlFill - static_cast<uint32_t>(rs.poly_front)), add(d, kPolygonModeBack, kGlFill - static_cast<uint32_t>(rs.poly_back));
    add(d, kCullFace, rs.cull == abi::PipeCull::kFront ? kGlFront : rs.cull == abi::PipeCull::kBack ? kGlBack : kGlFrontAndBack);
    add(d, kFrontFace, rs.flags & abi::kPipeRsFrontCcw ? kGlCcw : kGlCw);
    add(d, kCullFaceEnable, rs.cull != abi::PipeCull::kNone ? 1u : 0u);
    add(d, kFlatshadeFirst, rs.flags & abi::kPipeRsFlatFirst ? 1u : 0u);
    // VERTEX_TWO_SIDE_ENABLE, on NV3x too as Mesa sends it (nv30_state.c:181, UNVERIFIED there)
    add(d, kVertexTwoSideEnable, rs.flags & abi::kPipeRsTwoSide ? 1u : 0u);
    // near/far clipping, or the depth clamped to the range without it (nv30_state.c:191, rpcs3 rsx_decode.h:634)
    add(d, kDepthControl, rs.flags & abi::kPipeRsDepthClamp ? 0x10u : 1u);
    // aliased points and lines: sizes in the hardware's limits (nv30_screen.c), the width in 1/8 pixel (nv30_state.c)
    // points on GL's grid: the size rounded (point_grid)
    const float ps = p.grid ? grid_size(rs.point_size) : rs.point_size < 1.0f ? 1.0f : rs.point_size > kMaxPointSize ? kMaxPointSize : rs.point_size;
    const float lw = rs.line_width < 1.0f ? 1.0f : rs.line_width > kMaxLineWidth ? kMaxLineWidth : rs.line_width;
    add(d, kPointSize, fbits(ps));
    // the RSX takes the program's point size only with POINT_PARAMETERS_ENABLE (mesa 545f6881ea8, ps3 rsx tree)
    if (trait_vp_psize_params(d)) add(d, kPointParametersEnable, (rs.flags & abi::kPipeRsProgPointSize) != 0);
    add(d, kLineWidth, static_cast<uint32_t>(lw * 8.0f)), add(d, kLineSmoothEnable, p.line_smooth);
    // pattern 31:16 from bit 0, factor 15:0, the counter GL's (Mesa nv30_state.c, UNVERIFIED)
    const bool ls = rs.flags & abi::kPipeRsLineStipple;
    add(d, kLineStippleEnable, ls);
    if (ls) add(d, kLineStipplePattern, uint32_t{rs.line_pattern} << 16 | (rs.line_factor ? rs.line_factor : 1u));
    add(d, kPolygonStippleEnable, p.hw_stipple);
    for (uint32_t w = 0; w < 32 && p.hw_stipple; ++w) add(d, kPolygonStipplePattern + 4 * w, stipple_word(rs, w, p.rt_h, trait_stipple_rsx(d)));
    nv40::send_state(d, c.state.data(), static_cast<uint32_t>(c.state.size()));
}

template <typename D> void send_scissor(D* d, const P::State& st, uint32_t w, uint32_t h) {
    if (!st.scissor_en) return set_scissor(d, 0, 0, 0, 0);
    const uint32_t x = st.scissor.x, y = st.scissor.y;
    set_scissor(d, x, y, st.scissor.w < w - x ? st.scissor.w : w - x, st.scissor.h < h - y ? st.scissor.h : h - y);
}

// QUERY_ENABLE: the draws that count (State::count_samples) between QUERY_RESET and QUERY_GET; a pause keeps the
// count (UNVERIFIED: Mesa only enables at begin and disables at end)
template <typename D> void count_samples(D* d, bool on) {
    if (d->p3d.counting == on) return;
    m1(d, kQueryEnable, on ? 1u : 0u);
    d->p3d.counting = on;
}

// ---- copies of an image into another layout: depth buffers as colour texels ----

// An image of the copy: its offset, the pitch of linear rows, or swizzled
struct CopyImg {
    uint32_t off = 0, pitch = 0;
    bool swizzled = false;
};
constexpr uint32_t kCopyFpWords = 64;
// The texel coordinates of a copy between a level 1 x h and its bytes seen as linear rows of k texels at
// a 64-byte boundary, the level from texel x0 of row 0: from (to the level's scratch) or into the rows
struct CopyMap {
    uint32_t k = 0, x0 = 0;
    bool into = false;
};
// The copy's fragment program: the texel at the fragment's position (WPOS, half-integer centres), its channels as
// integers (FLR of t * max + 0.5) and back at a quarter LSB above: truncating and rounding ROPs both store the
// same bits, also from an FP16 texel and an FP16 export. b16: R5G6B5 fields, else A8R8G8B8 bytes. normalize: NV3x
// swizzled sources take normalized coordinates. Texel components in hardware order (identity remap), x the lowest
// bits, so the program reads them as zyxw.
inline uint32_t copy_fp(bool nv40, bool b16, bool normalize, uint32_t w, uint32_t h, uint32_t words[kCopyFpWords],
                        const CopyMap* map = nullptr) {
    namespace I = fp::isa;
    uint32_t n = 0;
    auto put = [&](const I::Insn& in, const float* c) {
        I::encode(in, nv40, &words[n]);
        n += 4;
        if (c)
            for (uint32_t k = 0; k < 4; ++k) words[n++] = fbits(c[k]);
    };
    I::Insn in;
    if (normalize) {
        in.op = I::kMul, in.dst = 1, in.mask = 0x3, in.input = I::kWpos, in.s[1].type = I::kConst;
        const float c[4] = {1.0f / float(w), 1.0f / float(h), 0, 0};
        put(in, c);
    }
    if (map) {
        const float k = float(map->k), x0 = float(map->x0);
        in = I::Insn{};
        in.op = I::kFlr, in.dst = 1, in.mask = 0x3, in.input = I::kWpos;
        put(in, nullptr);
        auto temp = [](I::Insn& i, uint32_t n, uint8_t swz) { i.s[n].type = I::kTemp, i.s[n].reg = 1, i.s[n].swz = swz; };
        if (map->into) {
            in = I::Insn{}; // R1.y = y k + x
            in.op = I::kMad, in.dst = 1, in.mask = 0x2;
            temp(in, 0, 0x55), in.s[1].type = I::kConst, temp(in, 2, 0x00);
            const float kk[4] = {k, k, k, k};
            put(in, kk);
            in = I::Insn{}; // (0.5, y k + x - x0 + 0.5)
            in.op = I::kMad, in.dst = 1, in.mask = 0x3;
            temp(in, 0, 0x55), in.s[1].type = I::kConst, in.s[1].swz = 0x54, in.s[2].type = I::kConst, in.s[2].swz = 0xfe;
            const float c[4] = {0, 1, 0.5f, 0.5f - x0};
            put(in, c);
        } else {
            in = I::Insn{}; // R1.z = floor(y / k)
            in.op = I::kMul, in.dst = 1, in.mask = 0x4;
            temp(in, 0, 0x55), in.s[1].type = I::kConst;
            const float rk[4] = {1 / k, 1 / k, 1 / k, 1 / k};
            put(in, rk);
            in = I::Insn{};
            in.op = I::kFlr, in.dst = 1, in.mask = 0x4;
            temp(in, 0, 0xaa);
            put(in, nullptr);
            in = I::Insn{}; // R1.x = y - k floor(y / k)
            in.op = I::kMad, in.dst = 1, in.mask = 0x1;
            temp(in, 0, 0xaa), in.s[1].type = I::kConst, in.s[1].neg = true, temp(in, 2, 0x55);
            const float kk[4] = {k, k, k, k};
            put(in, kk);
            in = I::Insn{}; // (x0 + x + 0.5, floor(y / k) + 0.5)
            in.op = I::kMad, in.dst = 1, in.mask = 0x3;
            temp(in, 0, 0xa8), in.s[1].type = I::kConst, in.s[1].swz = 0x55, in.s[2].type = I::kConst, in.s[2].swz = 0xfe;
            const float c[4] = {0, 1, x0 + 0.5f, 0.5f};
            put(in, c);
        }
    }
    in = I::Insn{};
    in.op = I::kTex, in.dst = 1, in.mask = 0xf, in.unit = 0, in.input = I::kWpos;
    if (normalize || map) in.s[0].type = I::kTemp, in.s[0].reg = 1;
    put(in, nullptr);
    in = I::Insn{};
    in.op = I::kMad, in.dst = 1, in.mask = 0xf;
    in.s[0].type = I::kTemp, in.s[0].reg = 1, in.s[0].swz = 0xc6;   // zyxw
    in.s[1].type = I::kConst, in.s[1].swz = 0xa4;                     // xyzz
    in.s[2].type = I::kConst, in.s[2].swz = 0xff;                     // wwww
    const float scale[4] = {b16 ? 31.0f : 255.0f, b16 ? 63.0f : 255.0f, b16 ? 31.0f : 255.0f, 0.5f};
    put(in, scale);
    in = I::Insn{};
    in.op = I::kFlr, in.dst = 1, in.mask = 0xf, in.s[0].type = I::kTemp, in.s[0].reg = 1;
    put(in, nullptr);
    in = I::Insn{};
    in.op = I::kMad, in.dst = 0, in.half = true, in.mask = 0xf, in.end = true; // H0: colour 0
    in.s[0].type = I::kTemp, in.s[0].reg = 1;
    in.s[1].type = I::kConst, in.s[1].swz = b16 ? 0x04 : 0x00;        // xyxx : xxxx
    in.s[2].type = I::kConst, in.s[2].swz = b16 ? 0xae : 0x55;        // zwzz : yyyy
    const float back16[4] = {1.0f / 31, 1.0f / 63, 0.25f / 31, 0.25f / 63}, back8[4] = {1.0f / 255, 0.25f / 255, 0, 0};
    put(in, b16 ? back16 : back8);
    return n;
}
inline uint32_t copy_fp_control(bool nv40) { return nv40 ? 2u << 24 : 0u; } // R0-R1

// A rectangle over the target t (scissored to x, y, w, h) with nothing else enabled: the fragment program fw[0..n) with
// control, the source in unit 0 (Mesa nv30_transfer.c nv30_transfer_rect_blit)
template <typename D> bool rect_draw(D* d, const uint32_t* fw, uint32_t n, uint32_t control, const Targets& t, uint32_t x, uint32_t y,
                                     uint32_t w, uint32_t h, const TexUnit& u) {
    PipeCtx& c = d->p3d;
    const bool c40 = curie(d);
    uint32_t off;
    if (!fp_place(d, 4 * n + 64, off)) return false;
    write_fp(d, off, fw, n);
    c.fp_last_var = nullptr;
    count_samples(d, false);
    const uint32_t voff = off + 4 * n;
    volatile uint32_t* v = reinterpret_cast<volatile uint32_t*>(vram_cpu(d, voff));
    const float pos[16] = {-1, -1, 0, 1, 1, -1, 0, 1, 1, 1, 0, 1, -1, 1, 0, 1};
    for (uint32_t i = 0; i < 16; ++i) v[i] = trait_vertex_fetch_be(d) ? abi::cpu_to_be32(fbits(pos[i])) : abi::cpu_to_le32(fbits(pos[i]));
    vp::isa::Insn mv; // MOV o[HPOS], v[0]
    mv.vop = vp::isa::kVMov, mv.vmask = 0xf, mv.exp = vp::kPositionExport, mv.exp_vec = true, mv.end = true;
    uint32_t vw[4];
    if (c40) vp::isa::encode(mv, 0, vw);
    else vp::isa::encode_nv30(mv, vw);
    load_vp(d, vw, 1, 0);
    c.vp_id = 0;
    start_vp(d, 0, 1, 0);
    change_targets(d, t);
    const float sc[3] = {t.width * 0.5f, t.height * 0.5f, 0.5f};
    set_viewport(d, sc, sc, 0.0f, 1.0f, 0, 0, t.width, t.height);
    set_scissor(d, x, y, w, h);
    c.state.clear();
    add(d, kColorMask, mask_bits(0xf));
    if (c40) add(d, kMrtColorMask, 0), add(d, kMrtBlendEnable, 0);
    add(d, kDitherEnable, 0), add(d, kAlphaFuncEnable, 0), add(d, kBlendFuncEnable, 0), add(d, kLogicOpEnable, 0);
    add(d, kStencil, 0), add(d, kStencil + 0x20, 0), add(d, kDepthTestEnable, 0), add(d, kVpClipPlanesEnable, 0);
    add(d, kPolygonOffsetPointEnable, 0), add(d, kPolygonOffsetLineEnable, 0), add(d, kPolygonOffsetFillEnable, 0);
    add(d, kPolygonModeFront, kGlFill), add(d, kPolygonModeBack, kGlFill), add(d, kCullFaceEnable, 0);
    add(d, kDepthControl, 1), add(d, kMultisampleControl, 0xffff0000u);
    nv40::send_state(d, c.state.data(), static_cast<uint32_t>(c.state.size()));
    bind_fp(d, off, control, 0);
    set_coords(d, 0, 0, 0);
    set_texture(d, 0, u);
    for (uint32_t k = 1; k < 16; ++k)
        if (c.tex_on >> k & 1) disable_texture(d, k);
    c.tex_on = 1;
    VtxArray a[16];
    for (uint32_t i = 0; i < 16; ++i) a[i].fmt = kVtxF32; // size 0: no fetch
    a[0] = {voff, kVtxF32 | 4u << 4 | 16u << 8};
    set_arrays(d, a, 16); // NV4x: also TEX_CACHE_CTL, for the second copy reading the first one's output
    if (c40) m1(d, kPrimitiveRestartEnable, 0);
    draw_arrays(d, kPrimQuads, 0, 4);
    drew(d);
    return !d->dead;
}

// The source of a copy or resolve in unit 0: w x h texels of 32-bit (A8R8G8B8) or 16-bit (R5G6B5) in hardware order
// (identity remap), nearest, clamped, one level; NV4x unnormalized in both layouts (RECT), NV3x rectangle codes for
// linear sources, normalized swizzled ones
template <typename D> TexUnit copy_source(D* d, bool b16, uint32_t w, uint32_t h, const CopyImg& src) {
    const bool c40 = curie(d);
    const PipeFmt fmt = b16 ? PipeFmt::kB5G6R5Unorm : PipeFmt::kB8G8R8A8Unorm;
    TexFmt f;
    tex_format(fmt, c40, f);
    TexUnit u;
    u.offset = src.off;
    if (c40) {
        u.format = kTexDma0 | kTexNoBorder | kTex2D | f.code << 8 | 1u << 16 | (src.swizzled ? 0u : kTexLinear) | kTexRect | kTexNv40Bit15;
    } else {
        u.format = kTexDma0 | kTexNoBorder | kTex2D | nv30_tex_code(fmt, !src.swizzled) << 8 | 0x10000u | ilog2(w) << 20 | ilog2(h) << 24;
    }
    u.wrap = 3 | 3 << 8 | 3 << 16;
    u.enable = c40 ? kTexEnable40 : kTexEnable30;
    const uint8_t sel[4] = {kSwzTexel, kSwzTexel, kSwzTexel, kSwzTexel}, comp[4] = {0, 1, 2, 3};
    const uint32_t pitch = src.swizzled ? 0u : src.pitch;
    u.swizzle = tex_swizzle(sel, comp) | (c40 ? 0u : pitch << 16);
    u.filter = 1u << 16 | 1u << 24 | 0x2000u;
    u.npot = w << 16 | h;
    u.size1 = 1u << 20 | pitch;
    return u;
}

// Copies a w x h image of 32-bit (A8R8G8B8) or 16-bit (R5G6B5) texels from src into dst, any layouts
template <typename D> bool copy_draw(D* d, bool b16, uint32_t w, uint32_t h, const CopyImg& src, const CopyImg& dst) {
    const bool c40 = curie(d);
    uint32_t fw[kCopyFpWords];
    const uint32_t n = copy_fp(c40, b16, !c40 && src.swizzled, w, h, fw);
    Targets t;
    t.color[0] = {dst.off, dst.swizzled ? 0u : dst.pitch, b16 ? kRtR5G6B5 : kRtA8R8G8B8};
    t.colors = 1, t.swizzled = dst.swizzled, t.width = w, t.height = h;
    return rect_draw(d, fw, n, copy_fp_control(c40), t, 0, 0, w, h, copy_source(d, b16, w, h, src));
}

// A level 1 x h of a swizzled texture holds texel y at y bytes: linear rows of pitch 64 at its 64-byte boundary, k
// texels each, the level from texel x0 of row 0 (levels under 64 bytes lie within one row, larger ones are aligned)
struct TallView {
    uint32_t base, k, x0, rows, cols;
};
inline TallView tall_view(uint32_t off, uint32_t h, uint32_t bpp) {
    const uint32_t k = 64 / bpp;
    return {off & ~63u, k, (off & 63) / bpp, (h + k - 1) / k, h < k ? h : k};
}
// The levels' texels copied into the scratch, t's colours pointed at it
template <typename D> bool tall_begin(D* d, const TallRt& r, Targets& t) {
    if (!r.mask) return true;
    PipeCtx& c = d->p3d;
    FbDev* b = &d->base;
    const uint64_t one = uint64_t{kTallPitch} * r.h, bytes = one * static_cast<uint32_t>(__builtin_popcount(r.mask));
    if (bytes > c.tall_bytes) {
        if (!b->vram_take || !b->vram_give) return false;
        idle(d); // the old scratch may still be read
        if (c.tall_bytes) b->vram_give(b, c.tall_mem, c.tall_bytes);
        c.tall_bytes = 0;
        uint64_t at = 0;
        if (!b->vram_take(b, bytes, 4096, at)) return false;
        if (at + bytes > 0x100000000ull) return b->vram_give(b, at, bytes), false;
        c.tall_mem = at, c.tall_bytes = bytes;
    }
    const bool c40 = curie(d), b16 = t.color[0].fmt == kRtR5G6B5;
    uint64_t at = c.tall_mem;
    for (uint32_t i = 0; i < t.colors; ++i) {
        if (!(r.mask >> i & 1)) continue;
        const TallView v = tall_view(r.level_off[i], r.h, b16 ? 2 : 4);
        const CopyMap map{v.k, v.x0, false};
        uint32_t fw[kCopyFpWords];
        const uint32_t n = copy_fp(c40, b16, false, v.k, v.rows, fw, &map);
        Targets o;
        o.color[0] = {static_cast<uint32_t>(at), kTallPitch, t.color[0].fmt};
        o.colors = 1, o.width = 1, o.height = r.h;
        if (!rect_draw(d, fw, n, copy_fp_control(c40), o, 0, 0, 1, r.h, copy_source(d, b16, v.k, v.rows, {v.base, 64, false}))) return false;
        t.color[i].off = static_cast<uint32_t>(at), at += one;
    }
    return true;
}
// The scratch copies back into their levels: rows over the level's bytes, scissored to them
template <typename D> bool tall_end(D* d, const TallRt& r, const Targets& t) {
    if (!r.mask) return true;
    const bool c40 = curie(d), b16 = t.color[0].fmt == kRtR5G6B5;
    for (uint32_t i = 0; i < t.colors; ++i) {
        if (!(r.mask >> i & 1)) continue;
        const TallView v = tall_view(r.level_off[i], r.h, b16 ? 2 : 4);
        const CopyMap map{v.k, v.x0, true};
        uint32_t fw[kCopyFpWords];
        const uint32_t n = copy_fp(c40, b16, false, 1, r.h, fw, &map);
        Targets o;
        o.color[0] = {v.base, 64, t.color[0].fmt};
        o.colors = 1, o.width = v.k, o.height = v.rows;
        if (!rect_draw(d, fw, n, copy_fp_control(c40), o, v.x0, 0, v.cols, v.rows, copy_source(d, b16, 1, r.h, {t.color[i].off, kTallPitch, false})))
            return false;
    }
    ++d->p3d.tall_copies;
    return true;
}

// The resolve's fragment program: the samples' texels from co.xy * WPOS + co.zw on (2x: one, 4x: two rows of two),
// each as integers (FLR of t * max + 0.5, see copy_fp), their mean rounded half up, stored at a quarter LSB above:
// a box filter whose bits do not depend on the ROP's rounding
constexpr uint32_t kResolveFpWords = 4 * (5 * 4 + 2) + 4 * (2 * 4 + 2); // 4x: 5n + 2 instructions, 2n + 2 constants
inline uint32_t resolve_fp(bool nv40, bool b16, uint32_t samples, const float co[4], uint32_t words[kResolveFpWords]) {
    namespace I = fp::isa;
    uint32_t n = 0;
    auto put = [&](const I::Insn& in, const float* c) {
        I::encode(in, nv40, &words[n]);
        n += 4;
        if (c)
            for (uint32_t k = 0; k < 4; ++k) words[n++] = fbits(c[k]);
    };
    auto temp = [](I::Src& s, uint8_t r, uint8_t swz = I::kSwzId) { s.type = I::kTemp, s.reg = r, s.swz = swz; };
    I::Insn in;
    in.op = I::kMad, in.dst = 1, in.mask = 0x3, in.input = I::kWpos; // R1.xy: the first sample's texel centre
    in.s[1].type = I::kConst, in.s[1].swz = 0x04, in.s[2].type = I::kConst, in.s[2].swz = 0xae; // xyxx, zwzz
    put(in, co);
    const float scale[4] = {b16 ? 31.0f : 255.0f, b16 ? 63.0f : 255.0f, b16 ? 31.0f : 255.0f, 0.5f};
    const float step[3][4] = {{1, 0, 0, 0}, {-1, 1, 0, 0}, {1, 0, 0, 0}}; // to (1, 0), (0, 1), (1, 1)
    for (uint32_t i = 0; i < samples; ++i) {
        if (i) {
            in = I::Insn{};
            in.op = I::kAdd, in.dst = 1, in.mask = 0x3, temp(in.s[0], 1), in.s[1].type = I::kConst;
            put(in, step[i - 1]);
        }
        const uint8_t r = i ? 3 : 2;
        in = I::Insn{};
        in.op = I::kTex, in.dst = r, in.mask = 0xf, in.unit = 0, temp(in.s[0], 1);
        put(in, nullptr);
        in = I::Insn{};
        in.op = I::kMad, in.dst = r, in.mask = 0xf, temp(in.s[0], r, 0xc6); // zyxw
        in.s[1].type = I::kConst, in.s[1].swz = 0xa4, in.s[2].type = I::kConst, in.s[2].swz = 0xff; // xyzz, wwww
        put(in, scale);
        in = I::Insn{};
        in.op = I::kFlr, in.dst = r, in.mask = 0xf, temp(in.s[0], r);
        put(in, nullptr);
        if (i) {
            in = I::Insn{};
            in.op = I::kAdd, in.dst = 2, in.mask = 0xf, temp(in.s[0], 2), temp(in.s[1], 3);
            put(in, nullptr);
        }
    }
    in = I::Insn{};
    in.op = I::kMad, in.dst = 2, in.mask = 0xf, temp(in.s[0], 2);
    in.s[1].type = I::kConst, in.s[1].swz = 0x00, in.s[2].type = I::kConst, in.s[2].swz = 0x55; // xxxx, yyyy
    const float mean[4] = {1.0f / float(samples), 0.5f, 0, 0};
    put(in, mean);
    in = I::Insn{};
    in.op = I::kFlr, in.dst = 2, in.mask = 0xf, temp(in.s[0], 2);
    put(in, nullptr);
    in = I::Insn{};
    in.op = I::kMad, in.dst = 0, in.half = true, in.mask = 0xf, in.end = true, temp(in.s[0], 2); // H0: colour 0
    in.s[1].type = I::kConst, in.s[1].swz = b16 ? 0x04 : 0x00, in.s[2].type = I::kConst, in.s[2].swz = b16 ? 0xae : 0x55;
    const float back16[4] = {1.0f / 31, 1.0f / 63, 0.25f / 31, 0.25f / 63}, back8[4] = {1.0f / 255, 0.25f / 255, 0, 0};
    put(in, b16 ? back16 : back8);
    return n;
}
inline uint32_t resolve_fp_control(bool nv40) { return nv40 ? 4u << 24 : 1u; } // R0-R3 (NV3x: (r - 1) / 2, compile.cc)

// Destination pixel centre WPOS reads the source pixel centre k * WPOS + o, k +-1 per axis (mirrored blits)
struct ResolveMap {
    float kx = 1, ky = 1, ox = 0, oy = 0;
};
// Resolves the samples of src (2x or 4x of sw x sh pixels, linear rows at src_pitch) into the rectangle r of the target t
template <typename D> bool resolve_draw(D* d, bool b16, uint32_t samples, uint32_t sw, uint32_t sh, uint32_t src_off, uint32_t src_pitch,
                                        const Targets& t, const P::Rect& r, const ResolveMap& m) {
    const bool c40 = curie(d);
    const bool four = samples == 4;
    // texel centre of sample 0: 2 (centre - 0.5) + 0.5 across, rows likewise with 4x, else the centre
    const float co[4] = {2 * m.kx, four ? 2 * m.ky : m.ky, 2 * m.ox - 0.5f, four ? 2 * m.oy - 0.5f : m.oy};
    uint32_t fw[kResolveFpWords];
    const uint32_t n = resolve_fp(c40, b16, samples, co, fw);
    const CopyImg src{src_off, src_pitch, false};
    return rect_draw(d, fw, n, resolve_fp_control(c40), t, r.x, r.y, r.w, r.h, copy_source(d, b16, 2 * sw, four ? 2 * sh : sh, src));
}

// A multisample resolve (gpu-srv kPipeBlitRegion): colour of one format, unscaled, mirrored or not, into a single
// sampled target of any layout. Depth/stencil resolves, multisampled destinations and the rest are declined.
template <typename D> bool resolve(D* d, const P::Surface& ds, const P::Surface& ss, const P::Blit& b, const char*& why) {
    if (ss.samples < 2 || ds.samples != 1) return refuse(why, "blit: not a multisample resolve");
    if (b.mask != abi::kPipeBlitColor || !ms_format(ss.fmt) || rt_zeta(ss.fmt) || ds.fmt != ss.fmt) return refuse(why, "blit: resolve format");
    P::Texture st;
    st.fmt = ss.fmt, st.width = ss.tex_width, st.height = ss.tex_height, st.levels = ss.levels, st.samples = ss.samples;
    TexLayout sl;
    if (!ss.tex_width || ss.width != ss.tex_width || ss.height != ss.tex_height || !tex_layout(st, curie(d), sl) || (ss.mem.vram & 63) ||
        trait_in_gart(d, ss.mem.vram) || ss.mem.vram > 0xffffffffu)
        return refuse(why, "blit: resolve source");
    Targets t;
    bool swz, tall;
    uint32_t w, h;
    if (!colour_target(d, ds, t.color[0], swz, w, h, tall, why)) return false;
    if (tall) return refuse(why, "blit: swizzled destination 1 pixel wide");
    t.colors = 1, t.swizzled = swz, t.width = w, t.height = h;
    const P::BlitSpan x = P::blit_span(b, 0, w, ss.width), y = P::blit_span(b, 1, h, ss.height);
    if (x.empty() || y.empty()) return true;
    if (d->dead) return refuse(why, "blit: engine lost");
    ResolveMap m;
    m.kx = (b.dst[2] < b.dst[0]) != (b.src[2] < b.src[0]) ? -1.0f : 1.0f, m.ky = (b.dst[3] < b.dst[1]) != (b.src[3] < b.src[1]) ? -1.0f : 1.0f;
    m.ox = static_cast<float>(b.src[0]) - m.kx * static_cast<float>(b.dst[0]), m.oy = static_cast<float>(b.src[1]) - m.ky * static_cast<float>(b.dst[1]);
    const P::Rect r{x.p0, y.p0, x.p1 - x.p0, y.p1 - y.p0};
    const bool b16 = ss.fmt == PipeFmt::kB5G6R5Unorm;
    if (!resolve_draw(d, b16, ss.samples, ss.width, ss.height, static_cast<uint32_t>(ss.mem.vram), sl.pitch, t, r, m)) return refuse(why, "blit: program memory");
    return !d->dead || refuse(why, "blit: engine lost");
}

// The depth buffer at m (format f, w x h) into the swizzled or the linear layout: copied out to scratch video memory
// in the new layout and back, as colour texels (Z24S8 as A8R8G8B8, Z16 as R5G6B5); its record says the new layout
template <typename D> bool zs_relayout(D* d, const P::Mem& m, PipeFmt f, uint32_t w, uint32_t h, bool swizzled) {
    if (zs_swizzled(d, m, f, w, h) == swizzled) return true;
    if (!zs_record_fits(m, f, w, h) || (swizzled && (!pot(w) || !pot(h)))) return false;
    FbDev* b = &d->base;
    const uint32_t pitch = zs_pitch(f, w);
    const uint64_t bytes = uint64_t{pitch} * h;
    uint64_t at = 0;
    if (!b->vram_take || !b->vram_give || !b->vram_take(b, bytes, 4096, at)) return false;
    bool ok = at + bytes <= 0x100000000ull;
    const bool b16 = f == PipeFmt::kZ16Unorm;
    const CopyImg zeta{static_cast<uint32_t>(m.vram), pitch, !swizzled}, tmp{static_cast<uint32_t>(at), pitch, swizzled};
    const CopyImg out{static_cast<uint32_t>(m.vram), pitch, swizzled};
    ok = ok && copy_draw(d, b16, w, h, zeta, tmp) && copy_draw(d, b16, w, h, tmp, out);
    idle(d); // the scratch goes back to gpu-srv only after the copies
    b->vram_give(b, at, bytes);
    if (!ok) return false;
    zs_mark(d, m, f, w, h, swizzled);
    ++d->p3d.zs_relayouts;
    return true;
}

template <typename D> const P::TexBinding* stipple_texture(D* d, const uint32_t (&pattern)[32]);
template <typename D> bool draw(D* d, const P::State& st, const P::Draw& dr, const char*& why) {
    DrawPlan p;
    const bool stip = (st.rs.flags & abi::kPipeRsPolyStipple) && !d->p3d.stipple_hw && dr.prim >= abi::PipePrim::kTriangles;
    if (!plan_draw(d, st, dr, p, why, stip ? stipple_texture(d, st.rs.poly_stipple) : nullptr)) return false;
    if (d->dead) return refuse(why, "draw: engine lost");
    if (p.empty || !dr.count) return true;
    for (uint32_t u = 0; u < 16; ++u) {
        const P::Texture& zt = st.tex[1][u].tex;
        if (p.zs_linearize >> u & 1 && !zs_relayout(d, zt.mem, zt.fmt, zt.width, zt.height, false)) return refuse(why, "draw: depth texture layout");
    }
    if (p.zs_convert && !zs_relayout(d, st.zs.mem, st.zs.fmt, st.zs.width, st.zs.height, p.t.swizzled)) return refuse(why, "draw: depth buffer layout");
    if (!tall_begin(d, p.tall, p.t)) return refuse(why, "draw: scratch memory");
    PipeCtx& c = d->p3d;
    const bool c40 = curie(d);
    const P::Viewport& vp = st.vp;
    change_targets(d, p.t);
    // the transform of the pipe's viewport; the rectangle is the whole target as in nv30_state_validate.c
    const float sc[3] = {vp.w * 0.5f, vp.h * 0.5f, (vp.zfar - vp.znear) * 0.5f};
    const float tr[3] = {vp.x + vp.w * 0.5f, vp.y + vp.h * 0.5f, (vp.zfar + vp.znear) * 0.5f};
    set_viewport(d, sc, tr, vp.znear, vp.zfar, 0, 0, p.rt_w, p.rt_h);
    send_scissor(d, st, p.rt_w, p.rt_h);
    send_raster(d, st, p);
    if (!send_vp(d, st, *p.vp, p.vp_id, p.fv->prog.texcoords)) return refuse(why, "draw: program memory");
    for (uint32_t i = 0; i < p.nunits; ++i) set_texture(d, p.units[i].unit, p.units[i].t);
    for (uint32_t u = 0; u < 16; ++u)
        if ((c.tex_on & ~p.units_mask) >> u & 1) disable_texture(d, u);
    c.tex_on = p.units_mask;
    // locations without an array read nothing (VTXFMT size 0) and take VTX_ATTR_4F, sent after VTXFMT (nv30_vbo.c)
    set_arrays(d, p.arrays, 16);
    for (uint32_t i = 0; i < 16; ++i)
        if (p.const_attrs >> i & 1) mn(d, 0x1c00 + 16 * i, st.attrib_value[i], 4);
    if (c40) m1(d, kPrimitiveRestartEnable, dr.indexed && st.ib.restart_fits() && !p.idx_cpu ? 1u : 0u);
    count_samples(d, c.query_open && st.count_samples);
    // round points: sample s alone in the mask (ANDed with the state's, alpha to coverage after it), its offset in the
    // program (the sample positions of the caps, g70-validation.md)
    for (uint32_t s = 0; s < (p.ms_round ? p.ms_round : 1u); ++s) {
        if (p.ms_round) {
            const uint32_t bit = p.ms_ctrl >> 16 & 1u << s;
            if (!bit) continue;
            const uint8_t sp = p.ms_round == 2 ? kSamplePos2[s & 1] : kSamplePos4[s & 3];
            c.point_sample[0] = float(sp & 15) / 16.0f - 0.5f, c.point_sample[1] = float(sp >> 4) / 16.0f - 0.5f;
            if (p.ms_round_up) c.point_sample[1] = -c.point_sample[1];
            m1(d, kMultisampleControl, (p.ms_ctrl & 0xffffu) | bit * 0x1111u << 16);
            ++c.ms_point_passes;
        }
        if (!send_fp(d, st, p.fv, p.rt_h, p.point_sprite)) return refuse(why, "draw: program memory");
        if (!dr.indexed) draw_arrays(d, p.prim, dr.first, dr.count);
        else if (!p.idx_cpu) {
            if (c40 && st.ib.restart_fits()) m1(d, kPrimitiveRestartIndex, st.ib.restart_index);
            draw_indexed(d, p.prim, p.idx_off, p.idx_fmt, dr.first, dr.count);
        } else draw_split(d, st, p, dr);
    }
    drew(d);
    c.stipple_fp_draws += p.fp_stipple, c.stipple_hw_draws += p.hw_stipple, c.fp32_filter_draws += p.fp32_filter;
    if (!tall_end(d, p.tall, p.t)) return refuse(why, "draw: engine lost");
    note_writes(c, st);
    return !d->dead || refuse(why, "draw: engine lost");
}

// ---- clears: CLEAR_BUFFERS of the bound targets within the scissor ----

// Float colours have no CLEAR_SURFACE value (RSX STATE_INVALID, the G70 writes 0 or garbage: mesa ce9770d28d1,
// ~/src/ps3/rsx/docs/g70-validation.md): a rectangle over the bound targets (set, scissored) whose program writes the
// colour, with the channel mask m and nothing else enabled
template <typename D> bool clear_draw(D* d, const Targets& t, const float* rgba, uint8_t m) {
    PipeCtx& c = d->p3d;
    const bool fp32 = rt_fp32(t.color[0].fmt);
    // one MOV of the colour per target, each followed by its constant
    const uint32_t n = 8 * t.colors;
    if (!c.fp_words.resize(n)) return false;
    for (uint32_t i = 0; i < t.colors; ++i) {
        fp::isa::Insn mv;
        mv.op = fp::isa::kMov, mv.mask = 0xf, mv.end = i + 1 == t.colors;
        mv.dst = static_cast<uint8_t>(i ? i + 1 : 0), mv.half = !fp32; // R0, R2-R4, or H0, H4-H8
        if (!fp32) mv.dst = static_cast<uint8_t>(mv.dst * 2);
        mv.s[0].type = fp::isa::kConst;
        fp::isa::encode(mv, true, &c.fp_words[8 * i]);
        for (uint32_t k = 0; k < 4; ++k) c.fp_words[8 * i + 4 + k] = fbits(rgba[k]);
    }
    uint32_t off;
    if (!fp_place(d, 4 * n + 64, off)) return false;
    write_fp(d, off, c.fp_words.data(), n);
    c.fp_last_var = nullptr;
    count_samples(d, false); // clears do not count
    // the four corners in clip space after the program, as the vertex fetch reads them
    const uint32_t voff = off + 4 * n;
    volatile uint32_t* v = reinterpret_cast<volatile uint32_t*>(vram_cpu(d, voff));
    const float pos[16] = {-1, -1, 0, 1, 1, -1, 0, 1, 1, 1, 0, 1, -1, 1, 0, 1};
    for (uint32_t i = 0; i < 16; ++i) v[i] = trait_vertex_fetch_be(d) ? abi::cpu_to_be32(fbits(pos[i])) : abi::cpu_to_le32(fbits(pos[i]));
    // MOV o[HPOS], v[0]
    vp::isa::Insn mv;
    mv.vop = vp::isa::kVMov, mv.vmask = 0xf, mv.exp = vp::kPositionExport, mv.exp_vec = true, mv.end = true;
    uint32_t vw[4];
    vp::isa::encode(mv, 0, vw);
    load_vp(d, vw, 1, 0);
    c.vp_id = 0;
    start_vp(d, 0, 1, 0);
    const float sc[3] = {t.width * 0.5f, t.height * 0.5f, 0.5f};
    set_viewport(d, sc, sc, 0.0f, 1.0f, 0, 0, t.width, t.height);
    c.state.clear();
    add(d, kColorMask, mask_bits(m));
    uint32_t mrt = 0;
    for (uint32_t i = 1; i < t.colors; ++i) mrt |= mrt_bits(m, i);
    add(d, kMrtColorMask, mrt);
    add(d, kDitherEnable, 0), add(d, kAlphaFuncEnable, 0), add(d, kBlendFuncEnable, 0), add(d, kMrtBlendEnable, 0);
    add(d, kLogicOpEnable, 0);
    add(d, kStencil, 0), add(d, kStencil + 0x20, 0);
    add(d, kPolygonOffsetPointEnable, 0), add(d, kPolygonOffsetLineEnable, 0), add(d, kPolygonOffsetFillEnable, 0);
    add(d, kDepthWriteEnable, 0), add(d, kDepthTestEnable, 0), add(d, kVpClipPlanesEnable, 0);
    add(d, kPolygonModeFront, kGlFill), add(d, kPolygonModeBack, kGlFill), add(d, kCullFaceEnable, 0);
    add(d, kDepthControl, 1);
    nv40::send_state(d, c.state.data(), static_cast<uint32_t>(c.state.size()));
    bind_fp(d, off, (fp32 ? 0x40u : 0u) | 5u << 24, 0); // 5 registers: R0-R4
    set_coords(d, 0, 0, 0);
    for (uint32_t u = 0; u < 16; ++u)
        if (c.tex_on >> u & 1) disable_texture(d, u);
    c.tex_on = 0;
    VtxArray a[16];
    for (uint32_t i = 0; i < 16; ++i) a[i].fmt = kVtxF32; // size 0: no fetch
    a[0] = {voff, kVtxF32 | 4u << 4 | 16u << 8};
    set_arrays(d, a, 16);
    m1(d, kPrimitiveRestartEnable, 0);
    draw_arrays(d, kPrimQuads, 0, 4);
    return !d->dead;
}

template <typename D> bool clear_meta(D* d, const P::State& st, const P::Clear& cl, bool colour, uint8_t smask, const char*& why);
template <typename D> bool clear(D* d, const P::State& st, const P::Clear& cl, const char*& why) {
    const bool nomask = cl.mask & abi::kPipeClearNoMasks;
    // per-target colour masks: drawn (NV4x MRT_COLOR_MASK)
    bool per = false;
    for (uint32_t i = 1; (cl.mask & abi::kPipeClearColor) && !nomask && i < st.ncolor; ++i)
        per |= (st.blend[i].color_mask & 0xf) != (st.blend[0].color_mask & 0xf);
    if (per && !curie(d)) return refuse(why, "clear: per-target masks (NV3x)");
    Targets t;
    uint32_t w = kMaxTexSize, h = kMaxTexSize, buffers = 0, color = 0, zs = 0;
    uint8_t drawn = 0, smask = 0; // float colour channels drawn; a partial stencil write mask
    bool zs_convert = false, zs_whole = false;
    TallRt tr;
    const bool zs_cleared = cl.mask & (abi::kPipeClearDepth | abi::kPipeClearStencil);
    const uint32_t ns = (cl.mask & abi::kPipeClearColor) && st.ncolor ? st.color[0].samples : zs_cleared && st.zs.valid() ? st.zs.samples : 1u;
    if (cl.mask & abi::kPipeClearColor) {
        if (st.ncolor > (curie(d) ? 4u : 2u)) return refuse(why, "clear: render targets");
        uint8_t m = 0xf;
        for (uint32_t i = 0; i < st.ncolor; ++i) {
            const P::Surface& s = st.color[i];
            if (!s.valid()) return refuse(why, "clear: unbound colour target");
            bool swz, tall;
            uint32_t sw, sh;
            if (!colour_target(d, s, t.color[i], swz, sw, sh, tall, why)) return false;
            if (tall && tr.mask && tr.h != sh) return refuse(why, "clear: swizzled targets 1 pixel wide of different heights");
            if (tall) tr.mask |= 1u << i, tr.level_off[i] = t.color[i].off, tr.h = sh;
            if (s.samples != ns) return refuse(why, "clear: colour targets of different sample counts");
            const uint32_t code = t.color[i].fmt;
            if (i && code != t.color[0].fmt) return refuse(why, "clear: colour targets of different formats");
            if (i && (swz != t.swizzled || (swz && (sw != w || sh != h)))) return refuse(why, "clear: colour targets of different layouts");
            t.swizzled = swz;
            m = nomask ? 0xf : st.blend[i].color_mask & 0xf;
            w = sw < w ? sw : w, h = sh < h ? sh : h;
        }
        t.colors = st.ncolor;
        // the colour as the target's bits (nv30_clear.c); B8 / G8B8 keep red / green where the program writes them
        const float* v = cl.color;
        const uint32_t r = unorm8(v[0]), g = unorm8(v[1]), bl = unorm8(v[2]), a = unorm8(v[3]);
        uint32_t chan = (m & 1 ? kClearR : 0u) | (m & 2 ? kClearG : 0u) | (m & 4 ? kClearB : 0u) | (m & 8 ? kClearA : 0u);
        switch (t.colors ? t.color[0].fmt : 0u) {
        case kRtR5G6B5: {
            auto q = [](float x, float mx) { return static_cast<uint32_t>((x > 0 ? x < 1 ? x : 1.0f : 0.0f) * mx + 0.5f); };
            color = q(v[0], 31) << 11 | q(v[1], 63) << 5 | q(v[2], 31);
            break;
        }
        case kRtB8: color = r, chan = m & 1 ? kClearB : 0u; break;
        case kRtG8B8: color = g << 8 | r, chan = (m & 1 ? kClearB : 0u) | (m & 2 ? kClearG : 0u); break;
        default: color = a << 24 | r << 16 | g << 8 | bl; break;
        }
        if (per) {
        } else if (t.colors && rt_float(t.color[0].fmt)) drawn = m;
        else if (t.colors) buffers |= chan;
    }
    if (zs_cleared) {
        const P::Surface& z = st.zs;
        const uint32_t code = z.valid() ? rt_zeta(z.fmt) : 0u;
        const bool ms = z.valid() && (z.samples > 1 || ns > 1);
        if (ms && (trait_in_gart(d, z.mem.vram) || !ms_zeta(z, ns, t.zeta, why))) return refuse(why, why ? why : "multisampled depth target");
        if (!code || (!ms && !z.driver_zs) || (z.mem.vram & 63) || trait_in_gart(d, z.mem.vram) || z.mem.vram > 0xffffffffu)
            return refuse(why, "clear: depth target");
        if (!ms && !zs_layout(d, z, t.colors != 0, t.swizzled, w, h, zs_convert, why)) return false;
        // a partial stencil write mask is drawn (UNVERIFIED whether CLEAR_SURFACE follows STENCIL_MASK)
        const bool cd = (cl.mask & abi::kPipeClearDepth) && (nomask || st.ds.depth_write);
        const uint8_t sm = (cl.mask & abi::kPipeClearStencil) && code == kRtZ24S8 ? nomask ? 0xff : st.ds.front.writemask : 0;
        const bool cs = sm == 0xff;
        smask = sm == 0xff ? 0 : sm;
        const double dv = cl.depth > 0 ? cl.depth < 1 ? cl.depth : 1.0 : 0.0;
        zs = code == kRtZ16 ? static_cast<uint32_t>(dv * 65535.0 + 0.5) : static_cast<uint32_t>(dv * 16777215.0 + 0.5) << 8 | cl.stencil;
        buffers |= (cd ? kClearDepth : 0u) | (cs ? kClearStencil : 0u);
        if (!ms) t.zeta = {static_cast<uint32_t>(z.mem.vram), t.swizzled ? 0u : zs_pitch(z.fmt, z.width), code};
        t.has_zeta = true;
        w = z.width < w ? z.width : w, h = z.height < h ? z.height : h;
        // all of it cleared: nothing to keep, only the record changes
        zs_whole = !ms && cd && (cs || code == kRtZ16) && w == z.width && h == z.height &&
                   (!st.scissor_en || (!st.scissor.x && !st.scissor.y && st.scissor.w >= w && st.scissor.h >= h));
    }
    if (!buffers && !drawn && !per && !smask) return true;
    if (d->dead) return refuse(why, "clear: engine lost");
    if (st.scissor_en && (!st.scissor.w || !st.scissor.h || st.scissor.x >= w || st.scissor.y >= h)) return true;
    if (!buffers && !drawn) return clear_meta(d, st, cl, per, smask, why);
    if (zs_convert && zs_whole) zs_mark(d, st.zs.mem, st.zs.fmt, st.zs.width, st.zs.height, t.swizzled);
    else if (zs_convert && !zs_relayout(d, st.zs.mem, st.zs.fmt, st.zs.width, st.zs.height, t.swizzled)) return refuse(why, "clear: depth buffer layout");
    t.width = w, t.height = h, t.samples = ns;
    if (!tall_begin(d, tr, t)) return refuse(why, "clear: scratch memory");
    change_targets(d, t);
    send_scissor(d, st, w, h);
    if (ns > 1) m1(d, kMultisampleControl, 0xffff0000u); // every sample (UNVERIFIED whether clears follow the mask)
    if (buffers) nv40::clear(d, buffers, color, zs);
    if (drawn && !clear_draw(d, t, cl.color, drawn)) return refuse(why, "clear: program memory");
    drew(d);
    if (!tall_end(d, tr, t)) return refuse(why, "clear: engine lost");
    note_writes(d->p3d, st);
    if (d->dead) return refuse(why, "clear: engine lost");
    return (!per && !smask) || clear_meta(d, st, cl, per, smask, why);
}

// ---- occlusion queries (nv30_query.c): QUERY_RESET at begin, a report per interval at end ----

constexpr uint32_t kQueryPending = 0x01000000; // report status word until the GET lands (nv30_query.c)
template <typename D> volatile uint32_t* query_report(D* d, uint32_t slot) {
    uint32_t dma, off, bytes;
    trait_query(d, dma, off, bytes);
    if constexpr (requires { query_cpu(d, off + 16 * slot); })
        return reinterpret_cast<volatile uint32_t*>(query_cpu(d, off + 16 * slot));
    else
        return reinterpret_cast<volatile uint32_t*>(vram_cpu(d, off + 16 * slot));
}
template <typename D> uint32_t query_word(D* d, uint32_t slot, uint32_t k) {
    const uint32_t v = query_report(d, slot)[k];
    return trait_gpu_big_endian(d) ? abi::be32_to_cpu(v) : abi::le32_to_cpu(v);
}
// The reports of q that landed go to its sum; true when none is left
template <typename D> bool query_collect(D* d, QueryObj* q) {
    PipeCtx& c = d->p3d;
    uint32_t keep = 0;
    for (uint32_t i = 0; i < q->slots.size(); ++i) {
        const uint32_t s = q->slots[i];
        if (query_word(d, s, 3) & 0xff000000u) {
            q->slots[keep++] = s;
            continue;
        }
        q->sum += query_word(d, s, 2), c.slot_used[s] = 0;
    }
    q->slots.resize(keep);
    return !keep;
}
template <typename D> bool query_slot(D* d, uint32_t& slot) {
    PipeCtx& c = d->p3d;
    for (int pass = 0; pass < 2; ++pass) {
        for (uint32_t s = 0; s < c.slot_used.size(); ++s)
            if (!c.slot_used[s]) return c.slot_used[s] = 1, slot = s, true;
        // full: wait for the engine and read every query's reports
        nv04::push_kick(d);
        idle(d);
        for (uint32_t i = 0; i < c.queries.size(); ++i) query_collect(d, c.queries[i]);
    }
    return false;
}

// ---- CPU access to textures and depth buffers ----

// A texel between host order and the GPU's, element by element
inline void texel_store(volatile uint8_t* dst, const uint8_t* src, uint32_t bpp, uint32_t elem, bool be) {
    for (uint32_t i = 0; i < bpp; i += elem)
        for (uint32_t k = 0; k < elem; ++k) dst[i + k] = src[i + (be ? elem - 1 - k : k)];
}
inline void texel_load(uint8_t* dst, const volatile uint8_t* src, uint32_t bpp, uint32_t elem, bool be) {
    for (uint32_t i = 0; i < bpp; i += elem)
        for (uint32_t k = 0; k < elem; ++k) dst[i + (be ? elem - 1 - k : k)] = src[i + k];
}

template <typename D> bool tex_access(D* d, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y,
                                      uint32_t w, uint32_t h, uint8_t* rows, bool write) {
    TexLayout l;
    TexFmt f;
    const PipeFmt fmt = t.storage_fmt != PipeFmt::kNone ? t.storage_fmt : t.fmt;
    if (t.samples > 1 || !tex_layout(t, curie(d), l) || !tex_format(fmt, curie(d), f) || level >= t.levels) return false;
    const uint32_t lw = mip(t.width, level), lh = mip(t.height, level), ld = mip(tex_depth(t), level);
    const bool vol = P::stored_target(t) == abi::PipeTexTarget::k3D;
    const uint32_t z = vol ? layer : 0, face = vol ? 0 : layer;
    if (x + w > lw || y + h > lh || z >= ld || face >= tex_layers(t)) return false;
    // DXT: whole blocks (gpu-srv tex_write), rows of blocks in rows
    if (f.block && ((x | y) & 3 || ((w & 3) && x + w != lw) || ((h & 3) && y + h != lh))) return false;
    idle(d);
    const bool be = trait_gpu_big_endian(d);
    const uint64_t base = t.mem.vram + face * l.layer + l.level_off[level];
    if (f.block) {
        const uint32_t bw = (w + 3) / 4, bh = (h + 3) / 4, row = l.swizzled ? (lw + 3) / 4 * f.bpp : l.pitch;
        for (uint32_t r = 0; r < bh; ++r)
            for (uint32_t c = 0; c < bw; ++c) {
                volatile uint8_t* p = vram_cpu(d, static_cast<uint32_t>(base + uint64_t{y / 4 + r} * row + uint64_t{x / 4 + c} * f.bpp));
                uint8_t* q = rows + (uint64_t{r} * bw + c) * f.bpp;
                if (write) texel_store(p, q, f.bpp, 1, false);
                else texel_load(q, p, f.bpp, 1, false);
            }
        return true;
    }
    for (uint32_t r = 0; r < h; ++r)
        for (uint32_t c = 0; c < w; ++c) {
            volatile uint8_t* p = vram_cpu(d, static_cast<uint32_t>(base + texel_off(l, f, x + c, y + r, z, lw, lh, ld)));
            uint8_t* q = rows + (uint64_t{r} * w + c) * f.bpp;
            if (write) texel_store(p, q, f.bpp, f.elem, be);
            else texel_load(q, p, f.bpp, f.elem, be);
        }
    return true;
}

// Depth words: the pipe's (Z24S8: depth | stencil << 24) to the hardware's (depth << 8 | stencil) and back
template <typename D> bool zs_access(D* d, const P::Texture& t, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint8_t* rows, bool write) {
    const uint32_t code = rt_zeta(t.fmt);
    if (!code || x + w > t.width || y + h > t.height) return false;
    idle(d);
    const bool be = trait_gpu_big_endian(d);
    const uint32_t pitch = zs_pitch(t.fmt, t.width), bpp = code == kRtZ16 ? 2 : 4;
    const bool swz = zs_swizzled(d, t.mem, t.fmt, t.width, t.height);
    for (uint32_t r = 0; r < h; ++r)
        for (uint32_t c = 0; c < w; ++c) {
            const uint64_t at = swz ? uint64_t{swizzle_index(x + c, y + r, 0, t.width, t.height, 1)} * bpp : uint64_t{y + r} * pitch + uint64_t{x + c} * bpp;
            volatile uint8_t* p = vram_cpu(d, static_cast<uint32_t>(t.mem.vram + at));
            uint8_t* q = rows + (uint64_t{r} * w + c) * bpp;
            if (bpp == 2) {
                if (write) texel_store(p, q, 2, 2, be);
                else texel_load(q, p, 2, 2, be);
                continue;
            }
            uint32_t v;
            uint8_t b[4];
            if (write) {
                __builtin_memcpy(&v, q, 4);
                v = (v & 0xffffffu) << 8 | v >> 24;
                __builtin_memcpy(b, &v, 4);
                texel_store(p, b, 4, 4, be);
            } else {
                texel_load(b, p, 4, 4, be);
                __builtin_memcpy(&v, b, 4);
                v = v >> 8 | (v & 0xffu) << 24;
                __builtin_memcpy(q, &v, 4);
            }
        }
    return true;
}

// The texture of a polygon stipple pattern: made on first use, the least recently used one rewritten beyond
// kStippleTextures (tex_access idles the engine first)
template <typename D> const P::TexBinding* stipple_texture(D* d, const uint32_t (&pattern)[32]) {
    PipeCtx& c = d->p3d;
    StippleTex* s = nullptr;
    for (size_t i = 0; i < c.stipples.size(); ++i) {
        StippleTex* e = c.stipples[i];
        if (!__builtin_memcmp(e->pattern, pattern, sizeof(e->pattern))) return e->used = ++c.stipple_clock, &e->tb;
        if (!s || e->used < s->used) s = e;
    }
    if (c.stipples.size() < kStippleTextures) {
        FbDev* b = &d->base;
        P::Texture t;
        t.fmt = PipeFmt::kR8Unorm, t.target = abi::PipeTexTarget::k2D, t.width = t.height = 32, t.levels = 1, t.driver_layout = true;
        TexLayout l;
        uint64_t at = 0;
        if (!tex_layout(t, curie(d), l) || !b->vram_take || !b->vram_take(b, l.bytes, 4096, at)) return nullptr;
        if (at + l.bytes > 0x100000000ull || !(s = usr::make<StippleTex>()) || !c.stipples.push(s)) {
            usr::destroy(s);
            b->vram_give(b, at, l.bytes);
            return nullptr;
        }
        t.mem = {at, l.bytes};
        s->tb.tex = t;
        s->tb.samp.min = s->tb.samp.mag = abi::PipeFilter::kNearest, s->tb.samp.mip = abi::PipeMipFilter::kNone;
        for (auto& w : s->tb.samp.wrap) w = abi::PipeWrap::kRepeat;
    }
    uint8_t texels[32 * 32];
    gpu::core::util::stipple_texels(pattern, texels);
    __builtin_memset(s->pattern, 0, sizeof(s->pattern)); // no match while the texels change
    if (!tex_access(d, s->tb.tex, 0, 0, 0, 0, 32, 32, texels, true)) return nullptr;
    __builtin_memcpy(s->pattern, pattern, sizeof(s->pattern));
    s->used = ++c.stipple_clock;
    return &s->tb;
}

// ---- blits as draws (Mesa util_blitter) ----

// A shader object of ir, as pipe_shader_create makes it; ok false with why when it does not compile
template <typename D> ShaderObj* make_shader(D* d, const S::Module& ir) {
    ShaderObj* o = usr::make<ShaderObj>();
    if (!o) return nullptr;
    o->stage = ir.stage, o->id = ++d->p3d.next_id;
    if (ir.stage == S::Stage::kVertex) o->ok = vp::compile(ir, curie(d) ? vp::kNv40 : vp::kNv30, o->vp, &o->why);
    else o->ok = fp_variant(d, o, ir, fp::Key{}, o->why) != nullptr; // the default state's variant tells what runs
    if (!o->ok && !o->why) o->why = "shader";
    return o;
}

inline void meta_vs_module(S::Module& m) {
    m.stage = S::Stage::kVertex;
    const uint32_t p = m.input(S::Sem::kGeneric, 0), t = m.input(S::Sem::kGeneric, 1);
    m.emit(S::Op::kMov, S::odst(m.output(S::Sem::kPosition)), S::isrc(p));
    m.emit(S::Op::kMov, S::odst(m.output(S::Sem::kGeneric, 0)), S::isrc(t));
}

// Fragment programs of the blits: key bit 0 a 3D source; bits 4-5 the destination's unorm fields the texel is rounded
// to (1: 8 bits, 2: R5G6B5), stored a quarter LSB above as copy_fp does, so truncating and rounding ROPs agree
enum : uint32_t { kMeta3d = 1, kMetaQ8 = 1u << 4, kMetaQ565 = 2u << 4, kMetaClear = 1u << 8 };
// clears (kMetaClear): the colour of constant 0 into targets 0 .. key >> 9
inline void meta_fs_module(S::Module& m, uint32_t key) {
    m.stage = S::Stage::kFragment;
    if (key & kMetaClear) {
        m.cbuf(0, 1);
        for (uint8_t i = 0; i < (key >> 9 & 7); ++i) m.emit(S::Op::kMov, S::odst(m.output(S::Sem::kColor, i)), S::csrc(0, 0));
        return;
    }
    const S::TexTarget tg = key & kMeta3d ? S::TexTarget::k3D : S::TexTarget::k2D;
    const uint32_t tc = m.input(S::Sem::kGeneric, 0), o = m.output(S::Sem::kColor), t = m.temp();
    m.sampler(0, tg);
    S::Inst& f = m.emit(S::Op::kTex, S::rdst(t), S::isrc(tc));
    f.unit = 0, f.target = tg;
    const uint32_t q = key >> 4 & 3;
    if (!q) return void(m.emit(S::Op::kMov, S::odst(o), S::rsrc(t)));
    const float mx[4] = {q == 2 ? 31.0f : 255.0f, q == 2 ? 63.0f : 255.0f, q == 2 ? 31.0f : 255.0f, 255.0f};
    m.emit(S::Op::kMad, S::rdst(t), S::rsrc(t), S::msrc(m.imm_f(mx[0], mx[1], mx[2], mx[3])), S::msrc(m.imm_f(0.5f, 0.5f, 0.5f, 0.5f)));
    m.emit(S::Op::kFloor, S::rdst(t), S::rsrc(t));
    m.emit(S::Op::kMad, S::odst(o), S::rsrc(t), S::msrc(m.imm_f(1 / mx[0], 1 / mx[1], 1 / mx[2], 1 / mx[3])),
           S::msrc(m.imm_f(0.25f / mx[0], 0.25f / mx[1], 0.25f / mx[2], 0.25f / mx[3])));
}

// The meta state reset, with the shaders of fragment key
template <typename D> P::State* meta_state(D* d, uint32_t key, const char*& why) {
    PipeCtx& c = d->p3d;
    if (!c.meta) {
        if (!(c.meta = usr::make<Meta>())) return refuse(why, "blit: out of memory"), nullptr;
        meta_vs_module(c.meta->vs_ir);
        if (!(c.meta->vs = make_shader(d, c.meta->vs_ir))) return refuse(why, "blit: out of memory"), nullptr;
    }
    Meta& m = *c.meta;
    if (!m.vs->ok) return refuse(why, m.vs->why), nullptr;
    MetaFs* fs = nullptr;
    for (size_t i = 0; i < m.fs.size() && !fs; ++i)
        if (m.fs[i]->key == key) fs = m.fs[i];
    if (!fs) {
        if (!(fs = usr::make<MetaFs>())) return refuse(why, "blit: out of memory"), nullptr;
        fs->key = key;
        meta_fs_module(fs->ir, key);
        if (!m.fs.push(fs) || !(fs->obj = make_shader(d, fs->ir))) return refuse(why, "blit: out of memory"), nullptr;
    }
    if (!fs->obj->ok) return refuse(why, fs->obj->why), nullptr;
    P::State* st = new (&m.st) P::State();
    st->vs = reinterpret_cast<P::Shader*>(m.vs), st->fs = reinterpret_cast<P::Shader*>(fs->obj);
    st->vs_ir = &m.vs_ir, st->fs_ir = &fs->ir;
    return st;
}

// Depth and stencil blits as colour blits of the same words in the buffers' layouts (zs_relayout's views: Z24S8 as
// A8R8G8B8, depth 23:0 in a, r, g and stencil in b; Z16 as R5G6B5), nearest; mask the colour channels written
template <typename D> bool zs_view(const D* d, P::Surface& ds, P::Surface& ss, const P::Blit& b, uint8_t& mask, const char*& why) {
    const uint32_t code = rt_zeta(ds.fmt);
    if ((b.mask & abi::kPipeBlitColor) || !code || ss.fmt != ds.fmt) return refuse(why, "blit: depth formats");
    if (b.filter != abi::PipeFilter::kNearest) return refuse(why, "blit: filtered depth");
    const bool z16 = code == kRtZ16;
    mask = static_cast<uint8_t>((b.mask & abi::kPipeBlitDepth ? z16 ? 0xfu : 0xbu : 0u) | (!z16 && (b.mask & abi::kPipeBlitStencil) ? 4u : 0u));
    P::Surface* const both[2] = {&ds, &ss};
    for (P::Surface* s : both) {
        if (!s->driver_zs || s->tiling || s->layers > 1 || s->level || s->layer || s->levels > 1) return refuse(why, "blit: depth buffer");
        P::Surface v;
        v.fmt = z16 ? PipeFmt::kB5G6R5Unorm : PipeFmt::kB8G8R8A8Unorm, v.width = s->width, v.height = s->height, v.mem = s->mem;
        if (zs_swizzled(d, s->mem, s->fmt, s->width, s->height)) v.tex_width = v.width, v.tex_height = v.height;
        else v.pitch = zs_pitch(s->fmt, s->width);
        *s = v;
    }
    return true;
}

// A colour blit of single sampled surfaces as a draw: the source a texture of one level (a slice of a 3D one) in unit
// 0, nearest or linear, clamped to its edges; the destination's pixels whose centres map into the source rectangle
// (blit_span), any target the draws take
template <typename D> bool blit_draw(D* d, const P::Surface& ds0, const P::Surface& ss0, const P::Blit& b, const char*& why) {
    const bool c40 = curie(d);
    if (ss0.samples != 1 || ds0.samples != 1) return refuse(why, "blit: multisampled");
    P::Surface ds = ds0, ss = ss0;
    uint8_t cmask = 0xf;
    if (b.mask != abi::kPipeBlitColor && !zs_view(d, ds, ss, b, cmask, why)) return false;
    if (!cmask) return true;
    TexFmt f;
    if (ss.driver_zs || ss.tiling || !tex_format(ss.fmt, c40, f)) return refuse(why, "blit: source format");
    const uint32_t code = rt_color(ds.fmt, trait_rt_r8_as_b8(d), c40);
    if (!code) return refuse(why, "blit: destination format");
    P::TexBinding tb;
    P::Texture& t = tb.tex;
    t.fmt = ss.fmt, t.driver_layout = true, t.levels = 1;
    uint32_t w = ss.width, h = ss.height;
    float r = 0.0f;
    bool norm = false, is3d = false;
    if (ss.tex_width) {
        P::Texture all;
        all.fmt = ss.storage_fmt != PipeFmt::kNone ? ss.storage_fmt : ss.fmt, all.target = ss.target, all.width = ss.tex_width;
        all.height = ss.tex_height, all.depth = ss.depth, all.levels = ss.levels, all.use = ss.use, all.mem = ss.mem;
        all.driver_layout = true;
        TexLayout l;
        if (all.fmt != ss.fmt || !tex_layout(all, c40, l) || ss.level >= ss.levels || ss.layer >= tex_layers(all) * tex_depth(all))
            return refuse(why, "blit: source in the texture layout");
        w = mip(all.width, ss.level), h = mip(all.height, ss.level);
        if (P::stored_target(all) == abi::PipeTexTarget::k3D) {
            // the slice's texel centre in r, the level sampled alone
            const uint32_t dd = mip(all.depth, ss.level);
            if (ss.layer >= dd) return refuse(why, "blit: source slice");
            t = all, t.base_level = t.max_level = ss.level, t.target = abi::PipeTexTarget::k3D;
            r = (static_cast<float>(ss.layer) + 0.5f) / static_cast<float>(dd), norm = is3d = true;
        } else {
            t.mem.vram = ss.mem.vram + l.layer * ss.layer + l.level_off[ss.level], t.width = w, t.height = h;
            t.target = l.swizzled ? abi::PipeTexTarget::k2D : abi::PipeTexTarget::kRect, t.pitch = l.swizzled ? 0u : l.pitch;
            norm = !c40 && l.swizzled; // NV3x samples swizzled textures with normalized coordinates
            TexLayout v;
            if (!tex_layout(t, c40, v) || v.swizzled != l.swizzled) return refuse(why, "blit: source level layout"); // NV4x swizzled float faces
        }
    } else {
        t.mem.vram = ss.mem.vram, t.width = w, t.height = h, t.target = abi::PipeTexTarget::kRect, t.pitch = ss.pitch;
    }
    if (!is3d && (t.mem.vram & 63)) return refuse(why, "blit: source alignment");
    P::Sampler& sm = tb.samp;
    sm.min = sm.mag = b.filter, sm.mip = abi::PipeMipFilter::kNone, sm.unnormalized = !norm;
    for (auto& wr : sm.wrap) wr = abi::PipeWrap::kClampToEdge;
    const uint32_t q = rt_float(code) ? 0u : code == kRtR5G6B5 ? kMetaQ565 : kMetaQ8;
    P::State* st = meta_state(d, (is3d ? kMeta3d : 0u) | q, why);
    if (!st) return false;
    const uint32_t dw = ds.tex_width ? mip(ds.tex_width, ds.level) : ds.width, dh = ds.tex_width ? mip(ds.tex_height, ds.level) : ds.height;
    const P::BlitSpan x = P::blit_span(b, 0, dw, w), y = P::blit_span(b, 1, dh, h);
    if (x.empty() || y.empty()) return true;
    st->color[0] = ds, st->ncolor = 1, st->blend[0].color_mask = cmask;
    st->tex[1][0] = tb;
    st->vp = {0.0f, 0.0f, static_cast<float>(dw), static_cast<float>(dh), 0.0f, 1.0f};
    st->scissor_en = true, st->scissor = {x.p0, y.p0, x.p1 - x.p0, y.p1 - y.p0};
    st->rs.cull = abi::PipeCull::kNone;
    // the destination rectangle's corners in NDC and the source's there, in texels or normalized
    const float sx = norm ? 1.0f / static_cast<float>(w) : 1.0f, sy = norm ? 1.0f / static_cast<float>(h) : 1.0f;
    auto ndc = [](int32_t v, uint32_t n) { return 2.0f * static_cast<float>(v) / static_cast<float>(n) - 1.0f; };
    const float vx[2] = {ndc(b.dst[0], dw), ndc(b.dst[2], dw)}, vy[2] = {ndc(b.dst[1], dh), ndc(b.dst[3], dh)};
    const float tx[2] = {static_cast<float>(b.src[0]) * sx, static_cast<float>(b.src[2]) * sx};
    const float ty[2] = {static_cast<float>(b.src[1]) * sy, static_cast<float>(b.src[3]) * sy};
    uint32_t off;
    if (!fp_place(d, 4 * 32, off)) return refuse(why, "blit: program memory");
    volatile uint32_t* v = reinterpret_cast<volatile uint32_t*>(vram_cpu(d, off));
    static constexpr uint8_t kCorner[4][2] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
    for (uint32_t k = 0; k < 4; ++k) {
        const uint32_t i = kCorner[k][0], j = kCorner[k][1];
        const float vtx[8] = {vx[i], vy[j], 0.0f, 1.0f, tx[i], ty[j], r, 1.0f};
        for (uint32_t e = 0; e < 8; ++e)
            v[8 * k + e] = trait_vertex_fetch_be(d) ? abi::cpu_to_be32(fbits(vtx[e])) : abi::cpu_to_le32(fbits(vtx[e]));
    }
    st->vb[0].mem = {off, 4 * 32}, st->vb[0].stride = 32;
    st->attrib[0] = {0, 0, PipeFmt::kR32G32B32A32Float, 0}, st->attrib[1] = {1, 0, PipeFmt::kR32G32B32A32Float, 16};
    st->nattrib = 2;
    P::Draw dr;
    dr.prim = abi::PipePrim::kQuads, dr.count = 4;
    if (!draw(d, *st, dr, why)) return false;
    ++d->p3d.blit_draws;
    return true;
}

// A pipe_blit as a blit of the whole rectangles
inline P::Blit blit_of(const P::Rect& dr, const P::Rect& sr, abi::PipeFilter filter, bool mirror_x, bool mirror_y) {
    P::Blit b;
    b.dst[0] = static_cast<int32_t>(dr.x), b.dst[1] = static_cast<int32_t>(dr.y);
    b.dst[2] = static_cast<int32_t>(dr.x + dr.w), b.dst[3] = static_cast<int32_t>(dr.y + dr.h);
    b.src[0] = static_cast<int32_t>(mirror_x ? sr.x + sr.w : sr.x), b.src[2] = static_cast<int32_t>(mirror_x ? sr.x : sr.x + sr.w);
    b.src[1] = static_cast<int32_t>(mirror_y ? sr.y + sr.h : sr.y), b.src[3] = static_cast<int32_t>(mirror_y ? sr.y : sr.y + sr.h);
    b.clip = dr, b.filter = filter;
    return b;
}

// Clears the CLEAR_SURFACE can't take (per-target colour masks, a partial stencil write mask) as a quad over the
// targets through the draw path: the colour from a constant, unorm fields a quarter LSB above as the blits round;
// the stencil value REPLACEd under its write mask
template <typename D> bool clear_meta(D* d, const P::State& st, const P::Clear& cl, bool colour, uint8_t smask, const char*& why) {
    const uint32_t n = colour ? st.ncolor : 0u;
    P::State* m = meta_state(d, kMetaClear | (n ? n : 1u) << 9, why);
    if (!m) return false;
    uint32_t w = kMaxTexSize, h = kMaxTexSize;
    for (uint32_t i = 0; i < n; ++i) {
        const P::Surface& c = st.color[i];
        m->color[i] = c, m->blend[i].color_mask = (cl.mask & abi::kPipeClearNoMasks) ? 0xfu : st.blend[i].color_mask & 0xfu;
        const uint32_t cw = c.tex_width ? mip(c.tex_width, c.level) : c.width, ch = c.tex_width ? mip(c.tex_height, c.level) : c.height;
        w = cw < w ? cw : w, h = ch < h ? ch : h;
    }
    m->ncolor = n;
    float k[4];
    const uint32_t code = n ? rt_color(st.color[0].fmt, trait_rt_r8_as_b8(d), curie(d)) : 0u;
    for (uint32_t i = 0; i < 4; ++i) {
        const float v = cl.color[i], mx = code == kRtR5G6B5 ? (i == 1 ? 63.0f : i == 3 ? 1.0f : 31.0f) : 255.0f;
        const float q = __builtin_floorf((v > 0 ? v < 1 ? v : 1.0f : 0.0f) * mx + 0.5f);
        k[i] = !code || rt_float(code) ? v : (q + 0.25f) / mx;
    }
    m->cb[1][0].cpu = reinterpret_cast<const uint8_t*>(k), m->cb[1][0].bytes = sizeof(k);
    if (smask) {
        m->zs = st.zs, m->ds.stencil = true;
        P::Stencil s;
        s.func = abi::PipeCompare::kAlways, s.ref = cl.stencil, s.writemask = smask;
        s.fail = s.zfail = s.zpass = abi::PipeStencilOp::kReplace;
        m->ds.front = m->ds.back = s;
        w = st.zs.width < w ? st.zs.width : w, h = st.zs.height < h ? st.zs.height : h;
    }
    m->vp = {0.0f, 0.0f, static_cast<float>(w), static_cast<float>(h), 0.0f, 1.0f};
    m->scissor_en = st.scissor_en, m->scissor = st.scissor;
    m->rs.cull = abi::PipeCull::kNone;
    uint32_t off;
    if (!fp_place(d, 4 * 32, off)) return refuse(why, "clear: program memory");
    volatile uint32_t* v = reinterpret_cast<volatile uint32_t*>(vram_cpu(d, off));
    static constexpr float kQuad[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
    for (uint32_t c = 0; c < 4; ++c) {
        const float vtx[8] = {kQuad[c][0], kQuad[c][1], 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f};
        for (uint32_t e = 0; e < 8; ++e)
            v[8 * c + e] = trait_vertex_fetch_be(d) ? abi::cpu_to_be32(fbits(vtx[e])) : abi::cpu_to_le32(fbits(vtx[e]));
    }
    m->vb[0].mem = {off, 4 * 32}, m->vb[0].stride = 32;
    m->attrib[0] = {0, 0, PipeFmt::kR32G32B32A32Float, 0}, m->attrib[1] = {1, 0, PipeFmt::kR32G32B32A32Float, 16};
    m->nattrib = 2;
    P::Draw dr;
    dr.prim = abi::PipePrim::kQuads, dr.count = 4;
    if (!draw(d, *m, dr, why)) return false;
    ++d->p3d.clear_draws;
    return true;
}

// ---- the FbDev hooks ----

template <typename D> struct PipeHooks {
    static void caps(FbDev* b, abi::PipeCaps& c) {
        const bool c40 = curie(dev3d<D>(b));
        c.level = c.hw_level = static_cast<uint32_t>(c40 ? abi::PipeLevel::kSm3 : abi::PipeLevel::kSm2);
        c.features = abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatTexCube | abi::kPipeFeatTex3d | abi::kPipeFeatCubeFaces | abi::kPipeFeatDepthClamp |
                     abi::kPipeFeatSrgb |  // decoded when sampled (TEX_WRAP), no sRGB targets
                     abi::kPipeFeatShadow |  // TEX_WRAP RCOMP (pipe case_shadow)
                     abi::kPipeFeatTexCompressed; // DXT1/3/5 2D and cube (no 3D: libGL makes none)
        if (c40) c.features |= abi::kPipeFeatNpot | abi::kPipeFeatFlowControl | abi::kPipeFeatIndepEnable | abi::kPipeFeatTexFloat |
                              abi::kPipeFeatRtFloat; // FP16 targets blend; fmt_caps leaves FP32 without kFmtCapBlend
        c.max_tex_size = c.max_cube_size = kMaxTexSize, c.max_tex3d_size = kMaxTex3dSize, c.max_layers = 1;
        c.max_fs_units = 16, c.max_vs_units = 0;
        c.max_targets = c40 ? 4 : 2;
        c.max_attribs = vp::kAttribs;
        c.max_varyings = c40 ? fp::kNv40.texcoords : fp::kNv30.texcoords;
        c.max_cbuf_vec4s = (c40 ? vp::kNv40.consts : vp::kNv30.consts) - 6; // nv30_screen.c: 6 for the driver
        c.max_vs_insts = c40 ? vp::kNv40.insns : vp::kNv30.insns;
        c.max_fs_insts = (c40 ? fp::kNv40.slots : fp::kNv30.slots) / 2; // an inline constant takes a slot
        c.max_temps = c40 ? vp::kNv40.temps : vp::kNv30.temps;
        c.max_point_size = fbits(kMaxPointSize), c.max_line_width = fbits(kMaxLineWidth);
        c.max_clip_distances = 6; // VP_CLIP_PLANES_ENABLE slots
        if (c40) c.features2 |= abi::kPipeFeat2MirrorClamp; // TEX_WRAP 6
        if (trait_depth_bounds(dev3d<D>(b))) c.features2 |= abi::kPipeFeat2DepthBounds;
        // 2x and 4x (nv30_screen.c), resolved by drawing: 2x diagonal (UNVERIFIED which one), 4x the square grid
        // measured in g70-validation.md; x | y << 4 in 1/16 pixel, sample s at the s-th texel of its pixel's block
        c.sample_counts = 1 | 2 | 4;
        __builtin_memcpy(c.sample_pos[0], kSamplePos2, sizeof kSamplePos2), __builtin_memcpy(c.sample_pos[1], kSamplePos4, sizeof kSamplePos4);
        uint32_t qdma, qoff, qbytes;
        if (trait_query(dev3d<D>(b), qdma, qoff, qbytes)) c.samples_bits = 32; // the report's 32-bit count
    }
    static uint32_t fmt_caps(FbDev* b, PipeFmt f) {
        const D* d = dev3d<D>(b);
        uint32_t caps = 0, type, size, elem, fix;
        if (const uint32_t rt = rt_color(f, trait_rt_r8_as_b8(d), curie(d))) caps |= abi::kFmtCapRender | (rt_fp32(rt) ? 0u : abi::kFmtCapBlend);
        if (rt_zeta(f)) caps |= abi::kFmtCapRender;
        if (ms_format(f)) caps |= abi::kFmtCapMultisample;
        TexFmt tf;
        // 32-bit floats: filtered in the program (fp32_filtered)
        if (tex_format(f, curie(d), tf) && !(tf.sign && tf.code == kTexA16 && trait_x16_unsigned(d))) caps |= abi::kFmtCapFilter;
        if (vtx_format(f, type, size, elem, fix)) caps |= abi::kFmtCapVertex;
        return caps;
    }
    static void destroy_obj(ShaderObj* o) {
        for (size_t i = 0; i < o->variants.size(); ++i) usr::destroy(o->variants[i]);
        for (size_t i = 0; i < o->vps.size(); ++i) usr::destroy(o->vps[i]);
        usr::destroy(o->stipple_ir);
        usr::destroy(o->point_ir);
        usr::destroy(o->point_ms_ir);
        usr::destroy(o);
    }
    static P::Shader* shader_create(FbDev* b, const S::Module& ir) {
        D* d = dev3d<D>(b);
        if (ir.stage != S::Stage::kVertex && ir.stage != S::Stage::kFragment) return pipe_decline(*b, "shader stage"), nullptr;
        ShaderObj* o = make_shader(d, ir);
        if (!o) return nullptr;
        if (!o->ok) {
            pipe_decline(*b, o->why ? o->why : "shader");
            destroy_obj(o);
            return nullptr;
        }
        return reinterpret_cast<P::Shader*>(o);
    }
    static void shader_destroy(FbDev* b, P::Shader* s) {
        D* d = dev3d<D>(b);
        ShaderObj* o = obj(s);
        if (!o) return;
        for (size_t i = 0; i < o->variants.size(); ++i)
            if (d->p3d.fp_last_var == o->variants[i]) d->p3d.fp_last_var = nullptr;
        destroy_obj(o);
    }
    static bool start(D* d) {
        if (!d->p3d.started) init_3d(d), d->p3d.started = true;
        return !d->dead;
    }
    static bool draw_supported(FbDev* b, const P::State& st, const P::Draw& dr) {
        DrawPlan p;
        const char* why = nullptr;
        return plan_draw(dev3d<D>(b), st, dr, p, why) || pipe_decline(*b, why ? why : "draw");
    }
    static bool draw_hook(FbDev* b, P::State& st, const P::Draw& dr) {
        D* d = dev3d<D>(b);
        const char* why = nullptr;
        if (!start(d)) return pipe_decline(*b, "3D engine");
        return draw(d, st, dr, why) || pipe_decline(*b, why ? why : "draw");
    }
    static bool clear_hook(FbDev* b, P::State& st, const P::Clear& cl) {
        D* d = dev3d<D>(b);
        const char* why = nullptr;
        if (!start(d)) return pipe_decline(*b, "3D engine");
        return clear(d, st, cl, why) || pipe_decline(*b, why ? why : "clear");
    }
    static bool blit_region(FbDev* b, const P::Surface& dst, const P::Surface& src, const P::Blit& bl) {
        D* d = dev3d<D>(b);
        const char* why = nullptr;
        if (!start(d)) return pipe_decline(*b, "3D engine");
        if (src.samples > 1) return resolve(d, dst, src, bl, why) || pipe_decline(*b, why ? why : "blit");
        return blit_draw(d, dst, src, bl, why) || pipe_decline(*b, why ? why : "blit");
    }
    static bool blit_hook(FbDev* b, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr, abi::PipeFilter filter,
                          bool mirror_x, bool mirror_y) {
        D* d = dev3d<D>(b);
        const char* why = nullptr;
        if (!start(d)) return pipe_decline(*b, "3D engine");
        P::Blit bl = blit_of(dr, sr, filter, mirror_x, mirror_y);
        if (rt_zeta(dst.fmt)) bl.mask = abi::kPipeBlitDepth | abi::kPipeBlitStencil; // depth texels as a whole
        return blit_draw(d, dst, src, bl, why) || pipe_decline(*b, why ? why : "blit");
    }
    static uint64_t tex_size(FbDev* b, const P::Texture& t) {
        TexLayout l;
        return tex_layout(t, curie(dev3d<D>(b)), l) ? l.bytes : 0;
    }
    static uint64_t tex_align(FbDev*, const P::Texture&) { return 128; }
    static bool tex_write(FbDev* b, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                          const void* data) {
        uint8_t* rows = static_cast<uint8_t*>(const_cast<void*>(data));
        if (t.driver_zs) return level == 0 && layer == 0 && zs_access(dev3d<D>(b), t, x, y, w, h, rows, true);
        return tex_access(dev3d<D>(b), t, level, layer, x, y, w, h, rows, true);
    }
    static bool tex_read(FbDev* b, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                         void* data) {
        uint8_t* rows = static_cast<uint8_t*>(data);
        if (t.driver_zs) return level == 0 && layer == 0 && zs_access(dev3d<D>(b), t, x, y, w, h, rows, false);
        return tex_access(dev3d<D>(b), t, level, layer, x, y, w, h, rows, false);
    }
    static uint64_t zs_size(FbDev*, PipeFmt f, uint32_t w, uint32_t h, uint32_t) { return rt_zeta(f) ? zs_record_at(f, w, h) + kZsRecordBytes : 0; }
    static uint64_t zs_align(FbDev*, PipeFmt, uint32_t, uint32_t, uint32_t) { return 64; }

    static P::Query* query_create(FbDev* b, abi::PipeQueryType type, uint32_t stream) {
        D* d = dev3d<D>(b);
        PipeCtx& c = d->p3d;
        uint32_t dma, off, bytes;
        if (type != abi::PipeQueryType::kSamplesPassed || stream || !trait_query(d, dma, off, bytes)) return nullptr;
        if (c.slot_used.empty() && !c.slot_used.resize(bytes / 16)) return nullptr;
        QueryObj* q = usr::make<QueryObj>();
        if (!q) return nullptr;
        if (!c.queries.push(q)) return usr::destroy(q), nullptr;
        return reinterpret_cast<P::Query*>(q);
    }
    static bool query_begin(FbDev* b, P::Query* pq) {
        D* d = dev3d<D>(b);
        PipeCtx& c = d->p3d;
        if (c.query_open || !start(d)) return false;
        m1(d, kQueryReset, 1);
        c.query_open = reinterpret_cast<QueryObj*>(pq);
        return !d->dead;
    }
    static bool query_end(FbDev* b, P::Query* pq) {
        D* d = dev3d<D>(b);
        PipeCtx& c = d->p3d;
        QueryObj* q = reinterpret_cast<QueryObj*>(pq);
        if (c.query_open != q) return false;
        c.query_open = nullptr;
        uint32_t slot = ~0u;
        if (!query_slot(d, slot) || !q->slots.push(slot)) {
            if (slot < c.slot_used.size()) c.slot_used[slot] = 0;
            count_samples(d, false);
            return q->lost = true, false;
        }
        query_report(d, slot)[3] = trait_gpu_big_endian(d) ? abi::cpu_to_be32(kQueryPending) : abi::cpu_to_le32(kQueryPending);
        m1(d, kQueryGet, 1u << 24 | 16 * slot);
        count_samples(d, false);
        c.busy = true;
        nv04::push_kick(d);
        return !d->dead;
    }
    static QueryState query_result(FbDev* b, P::Query* pq, bool wait, uint64_t& value) {
        D* d = dev3d<D>(b);
        QueryObj* q = reinterpret_cast<QueryObj*>(pq);
        if (!query_collect(d, q)) {
            if (!wait && !d->dead) return QueryState::kPending;
            nv04::push_kick(d);
            idle(d);
            if (!query_collect(d, q)) q->lost = true;
        }
        if (q->lost || d->dead) return QueryState::kLost;
        value = q->sum;
        return QueryState::kReady;
    }
    static void query_destroy(FbDev* b, P::Query* pq) {
        D* d = dev3d<D>(b);
        PipeCtx& c = d->p3d;
        QueryObj* q = reinterpret_cast<QueryObj*>(pq);
        if (c.query_open == q) query_end(b, pq);
        if (!query_collect(d, q)) {
            nv04::push_kick(d);
            idle(d);
            query_collect(d, q);
        }
        for (uint32_t i = 0; i < q->slots.size(); ++i) c.slot_used[q->slots[i]] = 0; // engine idle or lost
        for (uint32_t i = 0; i < c.queries.size(); ++i)
            if (c.queries[i] == q) c.queries[i] = c.queries[c.queries.size() - 1], c.queries.resize(c.queries.size() - 1);
        usr::destroy(q);
    }

    static void attach(FbDev& b) {
        b.pipe_caps = caps, b.pipe_fmt_caps = fmt_caps;
        b.pipe_query_create = query_create, b.pipe_query_destroy = query_destroy, b.pipe_query_begin = query_begin;
        b.pipe_query_end = query_end, b.pipe_query_result = query_result;
        b.pipe_shader_create = shader_create, b.pipe_shader_destroy = shader_destroy;
        b.pipe_draw_supported = draw_supported, b.pipe_draw = draw_hook, b.pipe_clear = clear_hook;
        b.pipe_tex_size = tex_size, b.pipe_tex_align = tex_align, b.pipe_tex_write = tex_write, b.pipe_tex_read = tex_read;
        b.pipe_zs_size = zs_size, b.pipe_zs_align = zs_align;
        b.pipe_blit_region = blit_region, b.pipe_blit = blit_hook;
        if (!b.hw_set) b.hw_set = set_hook;
    }
    // set polystipple_hw 1: polygon stipple through POLYGON_STIPPLE_PATTERN, for comparing it with the program's
    static bool set_hook(FbDev* b, const char* key, size_t len, uint32_t value) {
        if (len != 14 || __builtin_memcmp(key, "polystipple_hw", 14)) return false;
        dev3d<D>(b)->p3d.stipple_hw = value != 0;
        return true;
    }
};

} // namespace fb::nv40
