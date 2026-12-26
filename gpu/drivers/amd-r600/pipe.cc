// AMD R600/R700: PipeLevel::kFixed hooks: triangles of the shared T&L layer, clears, blits and textures in tiles
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/common/fixed_util.h"
#include "r600_internal.h"

// Textures and depth buffers are tiled (2D_TILED_THIN1, 1D for small levels); the CPU never addresses them: uploads
// and readbacks go through one linear staging copy in VRAM that the 3D engine converts. Windows are linear.
namespace fb::r600 {

using namespace reg;
namespace P = gpu::pipe;
using abi::PipeFmt;
using fixed::note;

namespace {
constexpr uint32_t kUnits = abi::kPipeFixedUnits;
} // namespace

// Component 0 is in the lowest bits of a packed format and the first byte of the others (UNVERIFIED in AMD documents;
// Mesa r600_texture.c:1590 r600_translate_colorswap gives the same)
bool fmt_desc(PipeFmt f, FmtDesc& o) {
    constexpr uint32_t kStd = 0, kAlt = 1, kStdRev = 2, kNo = ~0u;
    switch (f) {
    case PipeFmt::kB8G8R8A8Unorm: o = {kFmt8_8_8_8, kNumUnorm, kAlt, {kSelZ, kSelY, kSelX, kSelW}, 4, 1}; return true;
    case PipeFmt::kR8G8B8A8Unorm: o = {kFmt8_8_8_8, kNumUnorm, kStd, {kSelX, kSelY, kSelZ, kSelW}, 4, 1}; return true;
    case PipeFmt::kB5G6R5Unorm: o = {kFmt5_6_5, kNumUnorm, kStdRev, {kSelZ, kSelY, kSelX, kSel1}, 2, 1}; return true;
    case PipeFmt::kB5G5R5A1Unorm: o = {kFmt1_5_5_5, kNumUnorm, kAlt, {kSelZ, kSelY, kSelX, kSelW}, 2, 1}; return true;
    case PipeFmt::kB4G4R4A4Unorm: o = {kFmt4_4_4_4, kNumUnorm, kAlt, {kSelZ, kSelY, kSelX, kSelW}, 2, 1}; return true;
    // COMP_SWAP STD of one and two components: red, red and green (R6xx_3D_Registers CB_COLOR0_INFO)
    case PipeFmt::kR8Unorm: o = {kFmt8, kNumUnorm, kStd, {kSelX, kSel0, kSel0, kSel1}, 1, 1}; return true;
    case PipeFmt::kR8G8Unorm: o = {kFmt8_8, kNumUnorm, kStd, {kSelX, kSelY, kSel0, kSel1}, 2, 1}; return true;
    case PipeFmt::kBc1Unorm: o = {kFmtBc1, kNumUnorm, kNo, {kSelX, kSelY, kSelZ, kSelW}, 8, 4}; return true;
    case PipeFmt::kBc2Unorm: o = {kFmtBc2, kNumUnorm, kNo, {kSelX, kSelY, kSelZ, kSelW}, 16, 4}; return true;
    case PipeFmt::kBc3Unorm: o = {kFmtBc3, kNumUnorm, kNo, {kSelX, kSelY, kSelZ, kSelW}, 16, 4}; return true;
    default: return prog_fmt_desc(f, o);
    }
}

// Formats of the programmable pipe only (prog.cc); the fixed level keeps the ones above
bool prog_fmt_desc(PipeFmt f, FmtDesc& o) {
    constexpr uint32_t kStd = 0, kNo = ~0u;
    constexpr uint8_t X = kSelX, Y = kSelY, Z = kSelZ, W = kSelW, O = kSel0, I = kSel1;
    switch (f) {
    case PipeFmt::kR16G16B16A16Float: o = {kFmt16_16_16_16Float, kNumFloat, kStd, {X, Y, Z, W}, 8, 1, true}; return true;
    case PipeFmt::kR32G32B32A32Float: o = {kFmt32_32_32_32Float, kNumFloat, kStd, {X, Y, Z, W}, 16, 1, true}; return true;
    case PipeFmt::kR32G32Float: o = {kFmt32_32Float, kNumFloat, kStd, {X, Y, O, I}, 8, 1, true}; return true;
    case PipeFmt::kR16G16Float: o = {kFmt16_16Float, kNumFloat, kStd, {X, Y, O, I}, 4, 1, true}; return true;
    case PipeFmt::kR32Float: o = {kFmt32Float, kNumFloat, kStd, {X, O, O, I}, 4, 1, true}; return true;
    case PipeFmt::kR16Float: o = {kFmt16Float, kNumFloat, kStd, {X, O, O, I}, 2, 1, true}; return true;
    case PipeFmt::kR8G8B8A8Snorm: o = {kFmt8_8_8_8, kNumSnorm, kStd, {X, Y, Z, W}, 4, 1, true}; return true;
    case PipeFmt::kR8G8Snorm: o = {kFmt8_8, kNumSnorm, kStd, {X, Y, O, I}, 2, 1, true}; return true;
    case PipeFmt::kR8Snorm: o = {kFmt8, kNumSnorm, kStd, {X, O, O, I}, 1, 1, true}; return true;
    case PipeFmt::kR16G16B16A16Unorm: o = {kFmt16_16_16_16, kNumUnorm, kStd, {X, Y, Z, W}, 8, 1, true}; return true;
    case PipeFmt::kR16G16B16A16Snorm: o = {kFmt16_16_16_16, kNumSnorm, kStd, {X, Y, Z, W}, 8, 1, true}; return true;
    case PipeFmt::kR16G16Unorm: o = {kFmt16_16, kNumUnorm, kStd, {X, Y, O, I}, 4, 1, true}; return true;
    case PipeFmt::kR16G16Snorm: o = {kFmt16_16, kNumSnorm, kStd, {X, Y, O, I}, 4, 1, true}; return true;
    case PipeFmt::kR16Unorm: o = {kFmt16, kNumUnorm, kStd, {X, O, O, I}, 2, 1, true}; return true;
    case PipeFmt::kR16Snorm: o = {kFmt16, kNumSnorm, kStd, {X, O, O, I}, 2, 1, true}; return true;
    case PipeFmt::kR8G8B8A8Uint: o = {kFmt8_8_8_8, kNumUint, kStd, {X, Y, Z, W}, 4, 1, true}; return true;
    case PipeFmt::kR8G8B8A8Sint: o = {kFmt8_8_8_8, kNumSint, kStd, {X, Y, Z, W}, 4, 1, true}; return true;
    case PipeFmt::kR8G8Uint: o = {kFmt8_8, kNumUint, kStd, {X, Y, O, I}, 2, 1, true}; return true;
    case PipeFmt::kR8G8Sint: o = {kFmt8_8, kNumSint, kStd, {X, Y, O, I}, 2, 1, true}; return true;
    case PipeFmt::kR8Uint: o = {kFmt8, kNumUint, kStd, {X, O, O, I}, 1, 1, true}; return true;
    case PipeFmt::kR8Sint: o = {kFmt8, kNumSint, kStd, {X, O, O, I}, 1, 1, true}; return true;
    case PipeFmt::kR16G16B16A16Uint: o = {kFmt16_16_16_16, kNumUint, kStd, {X, Y, Z, W}, 8, 1, true}; return true;
    case PipeFmt::kR16G16B16A16Sint: o = {kFmt16_16_16_16, kNumSint, kStd, {X, Y, Z, W}, 8, 1, true}; return true;
    case PipeFmt::kR16G16Uint: o = {kFmt16_16, kNumUint, kStd, {X, Y, O, I}, 4, 1, true}; return true;
    case PipeFmt::kR16G16Sint: o = {kFmt16_16, kNumSint, kStd, {X, Y, O, I}, 4, 1, true}; return true;
    case PipeFmt::kR16Uint: o = {kFmt16, kNumUint, kStd, {X, O, O, I}, 2, 1, true}; return true;
    case PipeFmt::kR16Sint: o = {kFmt16, kNumSint, kStd, {X, O, O, I}, 2, 1, true}; return true;
    case PipeFmt::kR32G32B32A32Uint: o = {kFmt32_32_32_32, kNumUint, kStd, {X, Y, Z, W}, 16, 1, true}; return true;
    case PipeFmt::kR32G32B32A32Sint: o = {kFmt32_32_32_32, kNumSint, kStd, {X, Y, Z, W}, 16, 1, true}; return true;
    case PipeFmt::kR32G32Uint: o = {kFmt32_32, kNumUint, kStd, {X, Y, O, I}, 8, 1, true}; return true;
    case PipeFmt::kR32G32Sint: o = {kFmt32_32, kNumSint, kStd, {X, Y, O, I}, 8, 1, true}; return true;
    case PipeFmt::kR32Uint: o = {kFmt32, kNumUint, kStd, {X, O, O, I}, 4, 1, true}; return true;
    case PipeFmt::kR32Sint: o = {kFmt32, kNumSint, kStd, {X, O, O, I}, 4, 1, true}; return true;
    // NUMBER_SRGB "only supported for 8-bit components", COLOR_8_8_8_8 "srgb allowed" (R6xx_3D_Registers CB_COLOR0_INFO)
    case PipeFmt::kR8G8B8A8Srgb: o = {kFmt8_8_8_8, kNumSrgb, kStd, {X, Y, Z, W}, 4, 1, true}; return true;
    case PipeFmt::kB8G8R8A8Srgb: o = {kFmt8_8_8_8, kNumSrgb, 1, {Z, Y, X, W}, 4, 1, true}; return true;
    case PipeFmt::kBc1Srgb: o = {kFmtBc1, kNumSrgb, kNo, {X, Y, Z, W}, 8, 4, true}; return true;
    case PipeFmt::kBc2Srgb: o = {kFmtBc2, kNumSrgb, kNo, {X, Y, Z, W}, 16, 4, true}; return true;
    case PipeFmt::kBc3Srgb: o = {kFmtBc3, kNumSrgb, kNo, {X, Y, Z, W}, 16, 4, true}; return true;
    case PipeFmt::kR10G10B10A2Unorm: o = {kFmt2_10_10_10, kNumUnorm, kStd, {X, Y, Z, W}, 4, 1, true}; return true;
    case PipeFmt::kR10G10B10A2Uint: o = {kFmt2_10_10_10, kNumUint, kStd, {X, Y, Z, W}, 4, 1, true}; return true;
    case PipeFmt::kR11G11B10Float: o = {kFmt10_11_11Float, kNumFloat, kStd, {X, Y, Z, I}, 4, 1, true}; return true;
    case PipeFmt::kR9G9B9E5Float: o = {kFmt5_9_9_9SharedExp, kNumFloat, kNo, {X, Y, Z, I}, 4, 1, true}; return true;
    case PipeFmt::kBc4Unorm: o = {kFmtBc4, kNumUnorm, kNo, {X, O, O, I}, 8, 4, true}; return true;
    case PipeFmt::kBc4Snorm: o = {kFmtBc4, kNumSnorm, kNo, {X, O, O, I}, 8, 4, true}; return true;
    case PipeFmt::kBc5Unorm: o = {kFmtBc5, kNumUnorm, kNo, {X, Y, O, I}, 16, 4, true}; return true;
    case PipeFmt::kBc5Snorm: o = {kFmtBc5, kNumSnorm, kNo, {X, Y, O, I}, 16, 4, true}; return true;
    default: return false;
    }
}

bool depth_fmt(PipeFmt f, uint32_t& db, uint32_t& bpe) {
    if (f == PipeFmt::kZ16Unorm) return db = kDepth16, bpe = 2, true;
    if (f == PipeFmt::kZ24UnormS8Uint) return db = kDepth8_24, bpe = 4, true;
    if (f == PipeFmt::kZ32Float) return db = kDepth32Float, bpe = 4, true;
    if (f == PipeFmt::kZ32FloatS8X24Uint) return db = kDepthX24_8_32Float, bpe = 8, true;
    return false;
}

// Raw element formats of 1 to 16 bytes, as the 3D engine copies them
uint32_t raw_element(uint32_t bpe) {
    switch (bpe) {
    case 1: return kFmt8;
    case 2: return kFmt16;
    case 4: return kFmt32;
    case 8: return kFmt32_32;
    default: return kFmt32_32_32_32;
    }
}
void make_raw(Image& img) {
    img.format = raw_element(img.bpe), img.number = kNumUint, img.swap = 0;
    const uint8_t sel[4] = {kSelX, img.bpe >= 8 ? uint8_t{kSelY} : uint8_t{kSel0}, img.bpe == 16 ? uint8_t{kSelZ} : uint8_t{kSel0},
                            img.bpe == 16 ? uint8_t{kSelW} : uint8_t{kSel1}};
    __builtin_memcpy(img.sel, sel, 4);
}

// Layout of a texture in tiles (surface.h)
bool tex_surf(const R600Dev* d, const P::Texture& t, Surf& s) {
    FmtDesc f;
    uint32_t db, bpe;
    const bool depth = depth_fmt(t.fmt, db, bpe);
    if (!depth && !fmt_desc(t.fmt, f)) return false;
    s.bpe = depth ? bpe : f.bpe, s.block = depth ? 1 : f.block;
    s.levels = t.levels, s.layers = t.depth, s.samples = t.samples ? t.samples : 1;
    return surf_layout(s, t.width, t.height, k2dTiledThin1, d->tiling, t.target == abi::PipeTexTarget::k3D) &&
           (depth || ms_meta(s, s.level[0].pitch, s.level[0].height, d->tiling));
}

// Level (and layer) of a texture as an image in elements, in its format or raw
bool tex_image(const R600Dev* d, const P::Texture& t, uint32_t level, uint32_t layer, bool raw, Image& img) {
    Surf s;
    if (!t.driver_layout && !t.driver_zs) return false;
    if (!tex_surf(d, t, s) || level >= s.levels || layer >= s.layers) return false;
    const SurfLevel& l = s.level[level];
    img.off = t.mem.vram + l.offset + uint64_t{layer} * l.slice_bytes;
    img.pitch = l.pitch, img.rows = l.height, img.mode = l.mode, img.bpe = s.bpe, img.samples = s.samples;
    if (s.cmask_bytes) {
        img.fmask = t.mem.vram + s.fmask_off + uint64_t{layer} * s.fmask_slice;
        img.cmask = t.mem.vram + s.cmask_off + uint64_t{layer} * s.cmask_bytes, img.cmask_bytes = s.cmask_bytes;
        img.mask_word = s.cmask_block_max | s.fmask_tile_max << 12;
        if (s.bytes > t.mem.size) return false;
    }
    img.width = ((t.width >> level ? t.width >> level : 1) + s.block - 1) / s.block;
    img.height = ((t.height >> level ? t.height >> level : 1) + s.block - 1) / s.block;
    uint32_t db, bpe;
    img.tile_type = depth_fmt(t.fmt, db, bpe) ? 1 : 0;
    if (img.off + uint64_t{l.slice_bytes} > t.mem.vram + t.mem.size) return false;
    FmtDesc f;
    if (raw || img.tile_type) {
        make_raw(img);
    } else {
        fmt_desc(t.fmt, f);
        img.format = f.format, img.number = f.number, img.swap = f.swap == ~0u ? 0 : f.swap;
        __builtin_memcpy(img.sel, f.sel, 4);
    }
    return true;
}

// Depth buffers of one level in tiles; driver_zs surfaces and textures alike
bool zs_texture(const P::Surface& s, P::Texture& t) {
    t.fmt = s.fmt, t.target = abi::PipeTexTarget::k2D, t.mem = s.mem, t.levels = s.driver_zs ? 1 : s.levels;
    t.width = s.driver_zs ? s.width : s.tex_width, t.height = s.driver_zs ? s.height : s.tex_height;
    t.depth = s.driver_zs ? 1 : s.depth, t.driver_zs = s.driver_zs, t.driver_layout = !s.driver_zs, t.samples = s.samples;
    return true;
}

// A render target: linear rows of a window or a level of a texture in tiles
bool target_image(const R600Dev* d, const P::Surface& s, Image& img) {
    FmtDesc f;
    if (!fmt_desc(s.fmt, f) || f.swap == ~0u || f.block != 1) return false;
    if (s.pitch) {
        if (s.mem.vram & 255 || s.pitch % f.bpe || s.pitch / f.bpe % 8 || s.tiling) return false;
        img.off = s.mem.vram, img.pitch = s.pitch / f.bpe, img.bpe = f.bpe;
        img.width = s.width, img.height = s.height, img.rows = (s.height + 7) & ~7u;
        const bool aligned = img.pitch % 64 == 0 && s.pitch % d->tiling.group_bytes == 0;
        img.mode = aligned ? kLinearAligned : kLinearGeneral;
        if (img.off + uint64_t{s.pitch} * s.height > d->base.vram_bytes) return false;
    } else {
        P::Texture t;
        t.fmt = s.fmt, t.target = s.target, t.width = s.tex_width, t.height = s.tex_height, t.depth = s.depth;
        t.levels = s.levels, t.mem = s.mem, t.driver_layout = true, t.samples = s.samples;
        if (!tex_image(d, t, s.level, s.layer, false, img)) return false;
    }
    img.format = f.format, img.number = f.number, img.swap = f.swap;
    return img.width <= kMaxDim && img.height <= kMaxDim;
}

bool depth_image(const R600Dev* d, const P::Surface& s, Depth& z) {
    uint32_t bpe;
    if (!depth_fmt(s.fmt, z.format, bpe) || (!s.driver_zs && s.pitch)) return false;
    P::Texture t;
    zs_texture(s, t);
    if (!tex_image(d, t, s.driver_zs ? 0 : s.level, s.driver_zs ? 0 : s.layer, true, z.img)) return false;
    z.stencil = z.format == kDepth8_24 || z.format == kDepthX24_8_32Float;
    return true;
}

// The CB's 8 bits of ROP3 for a GL logic operation: f(S = 0xcc, D = 0xaa) bitwise
uint32_t rop3(abi::PipeLogicOp op) {
    const uint32_t table = fixed::logic_rop(op);
    uint32_t r = 0;
    for (uint32_t i = 0; i < 8; ++i) r |= (table >> ((0xccu >> i & 1) * 2 + (0xaau >> i & 1)) & 1u) << i;
    return r;
}

uint32_t blend_factor(abi::PipeBlendFactor f) {
    using F = abi::PipeBlendFactor;
    switch (f) {
    case F::kZero: return 0;
    case F::kOne: return 1;
    case F::kSrcColor: return 2;
    case F::kOneMinusSrcColor: return 3;
    case F::kSrcAlpha: return 4;
    case F::kOneMinusSrcAlpha: return 5;
    case F::kDstAlpha: return 6;
    case F::kOneMinusDstAlpha: return 7;
    case F::kDstColor: return 8;
    case F::kOneMinusDstColor: return 9;
    case F::kSrcAlphaSaturate: return 10;
    case F::kConstColor: return 13;
    case F::kOneMinusConstColor: return 14;
    case F::kConstAlpha: return 19;
    case F::kOneMinusConstAlpha: return 20;
    case F::kSrc1Color: return 15;
    case F::kOneMinusSrc1Color: return 16;
    case F::kSrc1Alpha: return 17;
    case F::kOneMinusSrc1Alpha: return 18;
    default: return ~0u;
    }
}

// CB_BLEND_CONTROL COMB_FCN; MIN and MAX of GL take no factors
uint32_t blend_half(abi::PipeBlendFactor src, abi::PipeBlendFactor dst, abi::PipeBlendEq eq) {
    static constexpr uint32_t kFcn[5] = {0, 1, 4, 2, 3};
    const uint32_t fcn = kFcn[static_cast<uint32_t>(eq) % 5];
    if (fcn == 2 || fcn == 3) return 1u | fcn << 5 | 1u << 8;
    return blend_factor(src) | fcn << 5 | blend_factor(dst) << 8;
}

uint32_t stencil_op(abi::PipeStencilOp op) {
    static constexpr uint8_t kOp[8] = {0, 1, 2, 3, 4, 5, 6, 7}; // KEEP ZERO REPLACE INCR DECR INVERT INCR_WRAP DECR_WRAP
    return kOp[static_cast<uint32_t>(op) & 7];
}

uint32_t sampler_wrap(abi::PipeWrap w) {
    switch (w) {
    case abi::PipeWrap::kRepeat: return 0;
    case abi::PipeWrap::kMirroredRepeat: return 1;
    case abi::PipeWrap::kClampToEdge: return 2;
    case abi::PipeWrap::kMirrorClampToEdge: return 3;
    case abi::PipeWrap::kClamp: return 4;
    default: return 6;
    }
}

// Fixed point of the sampler's level of detail fields (Mesa r600_state.c S_FIXED(.., 6); UNVERIFIED in AMD documents)
uint32_t lod_fixed(float v, float lo, float hi, uint32_t bits) {
    v = v < lo ? lo : v > hi ? hi : v;
    return static_cast<uint32_t>(static_cast<int32_t>(v * 64.0f)) & ((1u << bits) - 1);
}

void sampler_words(const P::Sampler& s, uint32_t levels, uint32_t* w) {
    const bool mips = levels > 1 && s.mip != abi::PipeMipFilter::kNone;
    const uint32_t mag = s.mag == abi::PipeFilter::kLinear, min = tnl::min_filter(s) == abi::PipeFilter::kLinear;
    const uint32_t mip = !mips ? 0 : s.mip == abi::PipeMipFilter::kLinear ? 2 : 1;
    w[0] = sampler_wrap(s.wrap[0]) | sampler_wrap(s.wrap[1]) << 3 | sampler_wrap(s.wrap[2]) << 6 | mag << 9 | min << 12 |
           mip << 17 | 3u << 22;
    if (s.compare != abi::kPipeNone) w[0] |= (s.compare & 7) << 26; // DEPTH_COMPARE_FUNCTION in PipeCompare's order
    // Without mipmaps the clamped LOD still selects the min or mag filter (GL 2.1 3.8.8): no clamp to 0
    const float top = mips ? static_cast<float>(levels - 1) : 15.0f;
    w[1] = lod_fixed(s.min_lod, 0, top, 10) | lod_fixed(s.max_lod, 0, top, 10) << 10 |
           lod_fixed(s.lod_bias, -16, 16, 12) << 20;
    w[2] = 0;
}

void wait_3d_idle(Commands& c) { c.set(kWaitUntil, kWait3dIdle); }

// --- draws ---

namespace {

struct Draw {
    Image color;
    bool has_color = false;
    Depth z;
    bool has_z = false;
    P::Rect clip;
};

bool prepare_targets(R600Dev* d, const P::State& st, Draw& dr) {
    const P::Surface none{}, &color = st.ncolor ? st.color[0] : none;
    if (!color.valid() && !st.zs.valid()) return pipe_decline(d->base, "draw: no target");
    uint32_t w = kMaxDim, h = kMaxDim;
    if (color.samples > 1 || st.zs.samples > 1) return pipe_decline(d->base, "draw: multisampled targets");
    if (color.valid()) {
        if (!target_image(d, color, dr.color)) return pipe_decline(d->base, "draw: colour buffer", color.width);
        dr.has_color = true, w = dr.color.width, h = dr.color.height;
    }
    if (st.zs.valid()) {
        if (!depth_image(d, st.zs, dr.z)) return pipe_decline(d->base, "draw: depth buffer", st.zs.width);
        dr.has_z = true;
        w = w < dr.z.img.width ? w : dr.z.img.width, h = h < dr.z.img.height ? h : dr.z.img.height;
    }
    return fixed::clip_rect(st, w, h, dr.clip) || true;
}

void emit_depth(Commands& c, const Draw& dr) {
    if (!dr.has_z) {
        c.set(kDbDepthInfo, 0u);
        return;
    }
    const Image& z = dr.z.img;
    zs_written(&c.d, z.off, z.bytes());
    c.set(kDbDepthBase, static_cast<uint32_t>(mc(&c.d, z.off) >> 8));
    c.set(kDbDepthSize, (z.pitch / 8 - 1) | (z.pitch * z.rows / 64 - 1) << 10);
    c.set(kDbDepthView, 0u);
    c.set(kDbDepthInfo, db_format(dr.z.format) | db_array_mode(z.mode));
    c.base_update(1u);
}

void emit_colour_state(Commands& c, const P::State& st, const Draw& dr) {
    const P::Blend& b = st.blend[0];
    uint32_t control = 0xccu << 16;
    if (b.logic) control = rop3(b.logic_op) << 16;
    else if (b.enable) control |= 1u << 8;
    c.set(kCbColorControl, control);
    c.set(kCbBlendControl, blend_half(b.src_rgb, b.dst_rgb, b.eq_rgb) |
                               blend_half(b.src_a, b.dst_a, b.eq_a) << 16 | 1u << 29);
    const uint32_t bc[4] = {f2u(st.blend_color[0]), f2u(st.blend_color[1]), f2u(st.blend_color[2]),
                            f2u(st.blend_color[3])};
    c.set(kCbBlendRed, bc, 4);
    c.set(kCbTargetMask, dr.has_color ? b.color_mask & 15u : 0u);
}

// Late Z when the alpha test may drop pixels (the DB cannot know of the SX test)
// Points and lines have no back face: BACKFACE_ENABLE only for polygons (GL 4.6 17.3.3); those of unfilled back
// faces take the back state as the front one (GL 2.1 4.1.5, tnl::Batch::back)
void emit_ds_state(Commands& c, const P::State& st, const Draw& dr, bool late, bool fill, bool back) {
    uint32_t control = 0;
    if (dr.has_z && st.ds.depth_test) {
        control |= 1u << 1 | static_cast<uint32_t>(st.ds.depth_func) << 4;
        if (st.ds.depth_write) control |= 1u << 2;
    }
    if (dr.has_z && dr.z.stencil && st.ds.stencil) {
        const P::Stencil &f = !fill && back ? st.ds.back : st.ds.front, &k = fill || back ? st.ds.back : st.ds.front;
        control |= 1u | (fill ? 1u << 7 : 0u);
        control |= static_cast<uint32_t>(f.func) << 8 | stencil_op(f.fail) << 11 | stencil_op(f.zpass) << 14 |
                   stencil_op(f.zfail) << 17;
        control |= static_cast<uint32_t>(k.func) << 20 | stencil_op(k.fail) << 23 | stencil_op(k.zpass) << 26 |
                   stencil_op(k.zfail) << 29;
        c.set(kDbStencilRefMask, uint32_t{f.ref} | uint32_t{f.mask} << 8 | uint32_t{f.writemask} << 16);
        c.set(kDbStencilRefMaskBf, uint32_t{k.ref} | uint32_t{k.mask} << 8 | uint32_t{k.writemask} << 16);
    }
    c.set(kDbDepthControl, control);
    c.set(kDbShaderControl, (late ? 0u : 1u) << 4); // Z_ORDER LATE_Z or EARLY_Z_THEN_LATE_Z
    c.set(kDbRenderControl, kDbZpassIncrementDisable);
}

// Front faces as the T&L layer counts them (tnl.cc: counter-clockwise with y down for kPipeRsFrontCcw)
void emit_raster(Commands& c, const P::State& st, const Draw& dr) {
    c.set(kPaSuScModeCntl, (st.rs.flags & abi::kPipeRsFrontCcw) ? 0u : 1u << 2);
    emit_scissor(c, dr.clip.x, dr.clip.y, dr.clip.x + dr.clip.w, dr.clip.y + dr.clip.h);
}

void emit_targets(Commands& c, const Draw& dr) {
    if (dr.has_color) emit_target(c, dr.color);
    else c.set(kCbColor0Info, 0u);
    emit_depth(c, dr);
}

void flush_targets(Commands& c, const Draw& dr) {
    if (dr.has_color)
        c.sync(kCoherCbAction | kCoherCb0DestBase, dr.color.off, dr.color.bytes());
    if (dr.has_z)
        c.sync(kCoherDbAction | kCoherDbDestBase, dr.z.img.off, dr.z.img.bytes());
}

uint64_t copy_vertices(R600Dev* d, const float* data, uint32_t floats) {
    volatile uint8_t* cpu;
    const uint64_t at = vertices(d, floats * 4, cpu);
    if (!at) return 0;
    auto* v = reinterpret_cast<volatile uint32_t*>(cpu);
    for (uint32_t i = 0; i < floats; ++i) {
        uint32_t u;
        __builtin_memcpy(&u, data + i, 4);
        v[i] = abi::cpu_to_le32(u);
    }
    return at;
}

} // namespace

// What the programs of fixed.cc depend on, for the texture units in units
FixedKey fixed_key(const P::State& st, uint32_t units) {
    FixedKey key;
    const P::Fixed& f = *st.ff;
    for (uint32_t u = 0; u < kUnits; ++u) {
        if (!(units >> u & 1)) continue;
        const P::TexBinding& tb = st.tex[1][u];
        const abi::PipeTexTarget t = tb.tex.target;
        key.coord[u] = t == abi::PipeTexTarget::kRect ? kCoordRect : t == abi::PipeTexTarget::k1D ? kCoord1d : kCoord2d;
        if (tb.samp.unnormalized) key.unnormalized |= 1u << u;
        key.env[u] = f.unit[u].env;
        for (float& v : key.env[u].constant) v = 0;
    }
    key.units = static_cast<uint8_t>(units);
    key.sum = P::color_sum(f);
    key.fog = f.fog != abi::PipeFog::kOff;
    return key;
}

bool pipe_draw_tris(FbDev* self, const P::State& st, const tnl::Batch& b) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (!d->ready || !st.ff) return false;
    if (!b.verts) return true;
    Draw dr;
    if (!prepare_targets(d, st, dr)) return false;
    if (!dr.clip.w || !dr.clip.h) return true;
    const P::Fixed& f = *st.ff;
    uint32_t units = tnl::tex_units(st) & ((1u << kUnits) - 1), border = 0;
    Image tex[kUnits];
    uint32_t samp[kUnits][3];
    for (uint32_t u = 0; u < kUnits; ++u) {
        if (!(units >> u & 1)) continue;
        const P::TexBinding& tb = st.tex[1][u];
        const bool rect = tb.tex.target == abi::PipeTexTarget::kRect;
        const bool flat = tb.tex.target == abi::PipeTexTarget::k2D || tb.tex.target == abi::PipeTexTarget::k1D || rect;
        if (!flat || tb.tex.depth != 1 || !tex_image(d, tb.tex, 0, 0, false, tex[u])) {
            note(self, "texture of this target or format"), units &= ~(1u << u);
            continue;
        }
        Surf s;
        tex_surf(d, tb.tex, s);
        Image& t = tex[u];
        const uint32_t block = s.block;
        t.width = tb.tex.width, t.height = tb.tex.height, t.pitch *= block; // texels
        t.dim = tb.tex.target == abi::PipeTexTarget::k1D ? 0 : 1;
        const uint32_t top = tb.tex.levels - 1;
        const uint32_t base = tb.tex.base_level < top ? tb.tex.base_level : top;
        const uint32_t last = tb.tex.max_level < top ? tb.tex.max_level : top;
        t.base_level = static_cast<uint8_t>(base), t.last_level = static_cast<uint8_t>(last > base ? last : base);
        t.mip_off = tb.tex.mem.vram + (s.levels > 1 ? s.level[1].offset : 0);
        sampler_words(tb.samp, tb.tex.levels, samp[u]);
        border |= 1u << u;
    }
    const FixedKey key = fixed_key(st, units);
    if (b.fill && (st.rs.flags & abi::kPipeRsPolyStipple)) note(self, "polygon stipple");

    uint32_t vs = 0, ps = 0;
    uint8_t vs_gprs = 0, ps_gprs = 0;
    for (uint32_t tries = 0;; ++tries) {
        const uint32_t epoch = d->code_epoch;
        if (!fixed_ps(d, key, ps, ps_gprs) || !fixed_vs(d, units, vs, vs_gprs)) return pipe_decline(*self, "draw: shader");
        if (epoch == d->code_epoch) break;
        if (tries) return pipe_decline(*self, "draw: shader room");
    }
    const uint64_t vb = copy_vertices(d, b.data, b.verts * b.stride);
    if (!vb) return pipe_decline(*self, "draw: vertex room");
    // Kcache bank 0: the constant colours of the units, then the fog colour
    uint32_t consts[9][4] = {};
    for (uint32_t u = 0; u < kUnits; ++u)
        for (uint32_t i = 0; i < 4; ++i) consts[u][i] = abi::cpu_to_le32(f2u(f.unit[u].env.constant[i]));
    for (uint32_t i = 0; i < 3; ++i) consts[8][i] = abi::cpu_to_le32(f2u(f.fog_color[i]));
    const uint64_t cb = stage_consts(d, consts, sizeof(consts), 9);
    if (!cb) return pipe_decline(*self, "draw: constant room");

    hdp_flush(d);
    Commands c(*d);
    c.sync(kCoherTcAction | kCoherVcAction | kCoherShAction);
    d->new_code = false;
    emit_targets(c, dr);
    emit_colour_state(c, st, dr);
    const bool alpha_test = f.alpha_func != abi::PipeCompare::kAlways;
    emit_ds_state(c, st, dr, alpha_test, b.fill, b.back);
    emit_raster(c, st, dr);
    const uint32_t n = static_cast<uint32_t>(__builtin_popcount(units));
    emit_shaders(c, vs, vs_gprs, ps, ps_gprs, 2 + n, 3u);
    // Alpha test in the SX (R6xx_3D_Registers SX_ALPHA_TEST_CONTROL); comparison functions in GL order
    if (alpha_test) {
        c.set(kSxAlphaTestControl, static_cast<uint32_t>(f.alpha_func) | 1u << 3);
        c.set(kSxAlphaRef, f2u(f.alpha_ref));
    } else {
        c.set(kSxAlphaTestControl, 0u);
    }
    c.const_buffer(true, 0, cb, 9);
    if (border) wait_3d_idle(c);
    for (uint32_t u = 0; u < kUnits; ++u) {
        if (!(units >> u & 1)) continue;
        emit_texture(c, u, tex[u]);
        c.sampler(kSampPs + u, samp[u]);
        float bc[4];
        P::fmt_border(st.tex[1][u].tex.fmt, st.tex[1][u].samp.border, bc);
        const uint32_t words[4] = {f2u(bc[0]), f2u(bc[1]), f2u(bc[2]), f2u(bc[3])};
        c.set(kTdPsSamplerBorderRed + u * 16, words, 4);
    }
    const uint32_t res[7] = {static_cast<uint32_t>(vb), b.verts * b.stride * 4 - 1,
                             static_cast<uint32_t>(vb >> 32 & 0xff) | (b.stride * 4) << 8, 0, 0, 0, 3u << 30};
    c.resource(kResVs, res);
    c.set(kVgtPrimitiveType, kPrimTriList);
    c.packet(kPm4IndexType, 1);
    c.emit(0);
    c.packet(kPm4NumInstances, 1);
    c.emit(1);
    c.packet(kPm4DrawIndexAuto, 2);
    c.emit(b.verts);
    c.emit(2);
    flush_targets(c, dr);
    return c.post() || pipe_decline(*self, "draw: ring");
}

// Colour by a rectangle of the fill shader, depth and stencil by one at the clear depth with the stencil replaced
bool pipe_clear(FbDev* self, P::State& st, const P::Clear& clr) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (!d->ready) return false;
    const bool all = clr.mask & abi::kPipeClearNoMasks;
    Draw dr;
    const P::Surface& col = st.ncolor ? st.color[0] : P::Surface{};
    const bool color = (clr.mask & abi::kPipeClearColor) && col.valid();
    const bool depth = (clr.mask & abi::kPipeClearDepth) && st.zs.valid() && (all || st.ds.depth_write);
    bool stencil = (clr.mask & abi::kPipeClearStencil) && st.zs.valid();
    uint32_t w = kMaxDim, h = kMaxDim;
    if ((color && col.samples > 1) || (st.zs.valid() && st.zs.samples > 1)) return pipe_decline(*self, "clear: multisampled targets");
    if (color) {
        if (!target_image(d, col, dr.color)) return pipe_decline(*self, "clear: colour buffer", col.width);
        dr.has_color = true, w = dr.color.width, h = dr.color.height;
    }
    if (depth || stencil) {
        if (!depth_image(d, st.zs, dr.z)) return pipe_decline(*self, "clear: depth buffer", st.zs.width);
        dr.has_z = true;
        stencil = stencil && dr.z.stencil;
        if (!color) w = dr.z.img.width, h = dr.z.img.height;
    }
    const uint32_t planes = stencil ? (all ? 255u : st.ds.front.writemask) : 0u;
    if (!color && !depth && !planes) return true;
    if (!fixed::clip_rect(st, w, h, dr.clip)) return true;

    volatile uint8_t* cpu;
    const uint64_t vb = vertices(d, 512, cpu); // the six corners, the colour as kcache line at 256
    if (!vb) return false;
    for (uint32_t w = 0; w < 64; ++w) reinterpret_cast<volatile uint32_t*>(cpu + 256)[w] = abi::cpu_to_le32(w < 4 ? f2u(clr.color[w]) : 0u);
    const float x0 = static_cast<float>(dr.clip.x), y0 = static_cast<float>(dr.clip.y);
    const float x1 = x0 + static_cast<float>(dr.clip.w), y1 = y0 + static_cast<float>(dr.clip.h);
    const float z = clr.depth < 0 ? 0 : clr.depth > 1 ? 1 : clr.depth;
    const float corner[6][2] = {{x0, y0}, {x1, y0}, {x0, y1}, {x1, y0}, {x1, y1}, {x0, y1}};
    auto* v = reinterpret_cast<volatile uint32_t*>(cpu);
    for (const auto& k : corner) {
        v[0] = abi::cpu_to_le32(f2u(k[0]));
        v[1] = abi::cpu_to_le32(f2u(k[1]));
        v[2] = abi::cpu_to_le32(f2u(z));
        v[3] = abi::cpu_to_le32(f2u(1.0f));
        v += 4;
    }
    hdp_flush(d);
    Commands c(*d);
    c.sync(kCoherVcAction | kCoherShAction); // the colour through the shader cache
    emit_targets(c, dr);
    c.set(kCbColorControl, 0xccu << 16);
    c.set(kCbBlendControl, 1u | 1u << 16);
    c.set(kCbTargetMask, color ? (all ? 15u : st.blend[0].color_mask & 15u) : 0u);
    uint32_t control = 0;
    if (depth) control |= 1u << 1 | 1u << 2 | 7u << 4;
    if (planes) {
        control |= 1u | 7u << 8 | 2u << 14 | 2u << 11 | 2u << 17;
        c.set(kDbStencilRefMask, uint32_t{clr.stencil} | 255u << 8 | planes << 16);
    }
    c.set(kDbDepthControl, control);
    c.set(kDbShaderControl, 1u << 4);
    c.set(kDbRenderControl, kDbZpassIncrementDisable);
    c.set(kSxAlphaTestControl, 0u);
    c.set(kPaSuScModeCntl, 0u);
    emit_scissor(c, dr.clip.x, dr.clip.y, dr.clip.x + dr.clip.w, dr.clip.y + dr.clip.h);
    emit_shaders(c, d->vs_clear, d->vs_clear_gprs, d->ps_fill, d->ps_fill_gprs, 1, 0);
    c.const_buffer(true, 0, vb + 256, 1);
    const uint32_t res[7] = {static_cast<uint32_t>(vb), 6 * 16 - 1, static_cast<uint32_t>(vb >> 32 & 0xff) | 16u << 8,
                             0, 0, 0, 3u << 30};
    c.resource(kResVs, res);
    c.set(kVgtPrimitiveType, kPrimTriList);
    c.packet(kPm4IndexType, 1);
    c.emit(0);
    c.packet(kPm4NumInstances, 1);
    c.emit(1);
    c.packet(kPm4DrawIndexAuto, 2);
    c.emit(6);
    c.emit(2);
    flush_targets(c, dr);
    return c.post();
}

// --- textures ---

uint64_t pipe_tex_size(FbDev* self, const P::Texture& t) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    const bool flat = t.target == abi::PipeTexTarget::k2D || t.target == abi::PipeTexTarget::k1D ||
                      t.target == abi::PipeTexTarget::kRect;
    if (!flat || t.depth != 1 || t.samples > 1 || t.width > kMaxDim || t.height > kMaxDim) return 0;
    Surf s;
    return tex_surf(d, t, s) ? s.bytes : 0;
}

uint64_t pipe_tex_align(FbDev* self, const P::Texture& t) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    Surf s;
    if (!tex_surf(d, t, s)) return 0;
    uint64_t a = 4096;
    while (a < s.align) a <<= 1;
    return a;
}

uint64_t pipe_zs_size(FbDev* self, PipeFmt fmt, uint32_t w, uint32_t h, uint32_t) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    P::Texture t;
    t.fmt = fmt, t.width = w, t.height = h, t.driver_zs = true;
    Surf s;
    return w <= kMaxDim && h <= kMaxDim && tex_surf(d, t, s) ? s.bytes : 0;
}

uint64_t pipe_zs_align(FbDev* self, PipeFmt fmt, uint32_t w, uint32_t h, uint32_t pitch) {
    P::Texture t;
    t.fmt = fmt, t.width = w, t.height = h, t.driver_zs = true;
    (void)pitch;
    return pipe_tex_align(self, t);
}

namespace {

// Rows of a region of a texture level to or from linear rows in VRAM at off (pitch elements), raw elements
bool region_copy(R600Dev* d, const P::Texture& t, uint32_t level, uint32_t layer, const P::Rect& r, uint64_t off,
                 uint32_t pitch, bool to_mem) {
    Image tex;
    if (t.samples > 1 || !tex_image(d, t, level, layer, true, tex)) return false; // samples: only resolves read them
    Surf s;
    tex_surf(d, t, s);
    const uint32_t x = r.x / s.block, y = r.y / s.block;
    const uint32_t w = (r.w + s.block - 1) / s.block, h = (r.h + s.block - 1) / s.block;
    if (!w || !h) return true;
    if (x + w > tex.width || y + h > tex.height || off & 255 || pitch % 8) return false;
    Image mem;
    mem.off = off, mem.pitch = pitch, mem.bpe = tex.bpe, mem.width = w, mem.height = h, mem.rows = (h + 7) & ~7u;
    mem.mode = pitch % 64 == 0 && pitch * tex.bpe % d->tiling.group_bytes == 0 ? kLinearAligned : kLinearGeneral;
    make_raw(mem);
    if (tex.tile_type && !to_mem) return false; // depth: only the DB writes it
    RectShader ps;
    ps.off = d->ps_copy_int, ps.gprs = d->ps_copy_int_gprs;
    if (to_mem) {
        ps.tex = &tex;
        const uint32_t rect[6] = {0, 0, w, h, x, y};
        return draw_rects(d, mem, ps, rect, 1);
    }
    ps.tex = &mem;
    const uint32_t rect[6] = {x, y, w, h, 0, 0};
    return draw_rects(d, tex, ps, rect, 1);
}

// Linear staging rows in the vertex area: elements of a pitch the CB and TEX take as LINEAR_ALIGNED
uint32_t staging_pitch(uint32_t w, uint32_t bpe) {
    const uint32_t a = 256 / bpe > 64 ? 256 / bpe : 64;
    return (w + a - 1) / a * a;
}

bool tex_rows(R600Dev* d, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
              uint32_t h, uint8_t* data, bool write) {
    Surf s;
    if (!tex_surf(d, t, s) || level >= s.levels) return false;
    const uint32_t block = s.block, bpe = s.bpe;
    const uint32_t bw = (w + block - 1) / block, bh = (h + block - 1) / block, row = bw * bpe;
    const uint32_t pitch = staging_pitch(bw, bpe);
    const uint32_t band = kVertexBytes / 2 / (pitch * bpe);
    if (!band) return false;
    for (uint32_t done = 0; done < bh;) {
        const uint32_t n = bh - done < band ? bh - done : band;
        volatile uint8_t* cpu;
        const uint64_t at = vertices(d, pitch * bpe * n, cpu);
        if (!at) return false;
        const P::Rect r{x, y + done * block, w, n * block < h - done * block ? n * block : h - done * block};
        if (write) {
            for (uint32_t j = 0; j < n; ++j)
                for (uint32_t i = 0; i < row; ++i) cpu[size_t{j} * pitch * bpe + i] = data[size_t{done + j} * row + i];
            hdp_flush(d);
        }
        if (!region_copy(d, t, level, layer, r, at - d->vram_mc_base, pitch, !write)) return false;
        if (!write) {
            Commands c(*d);
            if (!fence_wait(d, c.fence())) return false;
            for (uint32_t j = 0; j < n; ++j)
                for (uint32_t i = 0; i < row; ++i) data[size_t{done + j} * row + i] = cpu[size_t{j} * pitch * bpe + i];
        }
        done += n;
    }
    return true;
}

} // namespace

bool pipe_tex_write(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y,
                    uint32_t w, uint32_t h, const void* data) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    return d->ready && tex_rows(d, t, level, layer, x, y, w, h, static_cast<uint8_t*>(const_cast<void*>(data)), true);
}

bool pipe_tex_read(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y,
                   uint32_t w, uint32_t h, void* data) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    return d->ready && tex_rows(d, t, level, layer, x, y, w, h, static_cast<uint8_t*>(data), false);
}

bool pipe_tex_copy(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, const P::Rect& r,
                   uint32_t aspect, uint64_t vram_off, uint32_t pitch, bool to_mem) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    Surf s;
    if (!d->ready || aspect || !tex_surf(d, t, s) || pitch % s.bpe) return false;
    return region_copy(d, t, level, layer, r, vram_off, pitch / s.bpe, to_mem);
}

// Copies of one format and size between linear rows and levels in tiles; gpu-srv does the others
bool pipe_blit(FbDev* self, const P::Surface& ds, const P::Rect& dr, const P::Surface& ss, const P::Rect& sr,
               abi::PipeFilter, bool mirror_x, bool mirror_y) {
    auto* d = reinterpret_cast<R600Dev*>(self);
    if (!d->ready) return false;
    if (mirror_x || mirror_y || ds.fmt != ss.fmt || dr.w != sr.w || dr.h != sr.h)
        return pipe_decline(*self, "blit: scaled, mirrored or converting");
    if (ds.driver_zs || ss.driver_zs) return pipe_decline(*self, "blit: depth in tiles");
    if (ds.samples > 1 || ss.samples > 1) return pipe_decline(*self, "blit: multisampled");
    Image dst, src;
    if (!target_image(d, ds, dst) || !target_image(d, ss, src)) return pipe_decline(*self, "blit: layout");
    make_raw(dst), make_raw(src);
    if (ds.pitch && ss.pitch) {
        const Area da{ds.mem.vram, ds.pitch, dr.x, dr.y}, sa{ss.mem.vram, ss.pitch, sr.x, sr.y};
        return hw_copy_area(self, da, sa, dr.w, dr.h, dst.bpe);
    }
    RectShader ps;
    ps.off = d->ps_copy_int, ps.gprs = d->ps_copy_int_gprs, ps.tex = &src;
    const uint32_t rect[6] = {dr.x, dr.y, dr.w, dr.h, sr.x, sr.y};
    return draw_rects(d, dst, ps, rect, 1);
}

void pipe_caps(FbDev*, abi::PipeCaps& c) {
    c.level = static_cast<uint32_t>(abi::PipeLevel::kFixed);
    c.features = abi::kPipeFeatHw | abi::kPipeFeatNpot | abi::kPipeFeatTexCompressed;
    c.max_tex_size = kMaxDim, c.max_fs_units = kUnits, c.max_targets = 1, c.max_attribs = P::kMaxAttribs;
    c.max_point_size = c.max_line_width = gpu::fmath::bits(64.0f), c.max_aniso = 1;
    c.env_ops = 0xff; // all but kBump
    c.blend_src = c.blend_dst = 0x7fff;
    c.blend_eqs = 0x1f;
    c.stencil_ops = 0xff;
    c.tex_wraps = 0x3f;
    c.fixed_flags = abi::kPipeFixedCrossbar | abi::kPipeFixedSepAlpha | abi::kPipeFixedLogicOp |
                    abi::kPipeFixedColorMask | abi::kPipeFixedTwoStencil | abi::kPipeFixedRect;
}

uint32_t pipe_fmt_caps(FbDev*, PipeFmt f) {
    uint32_t c = P::fmt_is_vertex(f) ? abi::kFmtCapVertex : 0u; // the T&L layer reads vertices
    FmtDesc fd;
    if (fmt_desc(f, fd) && !fd.prog) {
        c |= abi::kFmtCapFilter | (P::fmt_texture_by_caps(f) ? abi::kFmtCapTexture : 0u);
        if (fd.swap != ~0u) c |= abi::kFmtCapRender | abi::kFmtCapBlend;
    }
    uint32_t db, bpe;
    return depth_fmt(f, db, bpe) && f != PipeFmt::kZ32Float && f != PipeFmt::kZ32FloatS8X24Uint ? c | abi::kFmtCapRender : c;
}

void init_pipe(R600Dev* d) {
    FbDev& b = d->base;
    b.hw_3d_accel = true;
    b.hw_stencil = true;
    b.pipe_caps = pipe_caps, b.pipe_fmt_caps = pipe_fmt_caps;
    b.pipe_tex_size = pipe_tex_size, b.pipe_tex_align = pipe_tex_align;
    b.pipe_tex_write = pipe_tex_write, b.pipe_tex_read = pipe_tex_read, b.pipe_tex_copy = pipe_tex_copy;
    b.pipe_zs_size = pipe_zs_size, b.pipe_zs_align = pipe_zs_align;
    b.pipe_clear = pipe_clear, b.pipe_blit = pipe_blit, b.draw_tris = pipe_draw_tris;
    b.hw_vram_free = [](FbDev* self, uint64_t off, uint64_t bytes) {
        zs_forget(reinterpret_cast<R600Dev*>(self), off, bytes);
        ms_forget(reinterpret_cast<R600Dev*>(self), off, bytes);
    };
    // PA_SU_VTX_CNTL QUANT_MODE 1/256: positions of 16.8 fixed point (UNVERIFIED range, kept within +-8192)
    b.tnl_coord_min = -8192.0f, b.tnl_coord_max = 8192.0f;
}

} // namespace fb::r600
