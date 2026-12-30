// PowerVR Rogue BXE-4-32 gpu-srv hardware pipe backend: draws, TQ_3D clears and host-addressed BOs; state the
// hardware path does not take is refused with a reason (pipe_native_only), never drawn in software.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/pvr-rogue/pipe.h"
#include "abi/endian.h"
#include "core/util/prim_aa.h"
#include "core/util/sw_pipe.h"
#include "core/shader/fmath.h"
#include "drivers/fb_drv.h"
#include "drivers/pvr-rogue/boot.h"
#include "drivers/pvr-rogue/cdm.h"
#include "drivers/pvr-rogue/rt.h"
#include "drivers/pvr-rogue/raster.h"
#include "drivers/pvr-rogue/target.h"

namespace {

namespace P = gpu::pipe;
constexpr bool kEnableGpuClear = true;
constexpr uint32_t kSubpixelBits = 4u;
constexpr bool kEnableGpuPresent = true;
using Result = fb::FbDev::RasterResult;

// Colour formats the PBE packs from the program's output (target.h rt_format)
bool rt_fmt_of(abi::PipeFmt f, pvr::rogue::RtFmt& out) {
    using R = pvr::rogue::RtFmt;
    switch (f) {
    case abi::PipeFmt::kR8G8B8A8Unorm: out = R::kRgba8; return true;
    case abi::PipeFmt::kB8G8R8A8Unorm: out = R::kBgra8; return true;
    case abi::PipeFmt::kB5G6R5Unorm: out = R::kB5G6R5; return true;
    case abi::PipeFmt::kB4G4R4A4Unorm: out = R::kB4G4R4A4; return true;
    case abi::PipeFmt::kB5G5R5A1Unorm: out = R::kB5G5R5A1; return true;
    case abi::PipeFmt::kR8Unorm: out = R::kR8; return true;
    case abi::PipeFmt::kR8G8Unorm: out = R::kR8G8; return true;
    case abi::PipeFmt::kR10G10B10A2Unorm: out = R::kRgb10A2; return true;
    case abi::PipeFmt::kR16Float: out = R::kR16F; return true;
    case abi::PipeFmt::kR16G16Float: out = R::kRg16F; return true;
    case abi::PipeFmt::kR16G16B16A16Float: out = R::kRgba16F; return true;
    case abi::PipeFmt::kR8G8B8A8Srgb: out = R::kSrgba8; return true;
    case abi::PipeFmt::kB8G8R8A8Srgb: out = R::kSbgra8; return true;
    case abi::PipeFmt::kR32Float: out = R::kR32F; return true;
    case abi::PipeFmt::kR8Uint: out = R::kR8UI; return true;
    case abi::PipeFmt::kR8Sint: out = R::kR8I; return true;
    case abi::PipeFmt::kR8G8Uint: out = R::kRg8UI; return true;
    case abi::PipeFmt::kR8G8Sint: out = R::kRg8I; return true;
    case abi::PipeFmt::kR8G8B8A8Uint: out = R::kRgba8UI; return true;
    case abi::PipeFmt::kR8G8B8A8Sint: out = R::kRgba8I; return true;
    case abi::PipeFmt::kR16Uint: out = R::kR16UI; return true;
    case abi::PipeFmt::kR16Sint: out = R::kR16I; return true;
    case abi::PipeFmt::kR16G16Uint: out = R::kRg16UI; return true;
    case abi::PipeFmt::kR16G16Sint: out = R::kRg16I; return true;
    case abi::PipeFmt::kR16G16B16A16Uint: out = R::kRgba16UI; return true;
    case abi::PipeFmt::kR16G16B16A16Sint: out = R::kRgba16I; return true;
    case abi::PipeFmt::kR32Uint: out = R::kR32UI; return true;
    case abi::PipeFmt::kR32Sint: out = R::kR32I; return true;
    case abi::PipeFmt::kR32G32Uint: out = R::kRg32UI; return true;
    case abi::PipeFmt::kR32G32Sint: out = R::kRg32I; return true;
    case abi::PipeFmt::kR32G32B32A32Uint: out = R::kRgba32UI; return true;
    case abi::PipeFmt::kR32G32B32A32Sint: out = R::kRgba32I; return true;
    case abi::PipeFmt::kR10G10B10A2Uint: out = R::kRgb10A2UI; return true;
    default: return false;
    }
}
bool rt_u8(pvr::rogue::RtFmt f) { return pvr::rogue::rt_format(f).src == pvr::rogue::RtSrc::kU8; }

// Linear surfaces of gpu-srv start at their level and layer (pitch 0: the twiddled driver layout)
bool clear_surface_supported(const P::State& st, const P::Surface& s) {
    pvr::rogue::RtFmt fmt{};
    if (!s.valid() || s.samples != 1 || s.tiling || s.driver_zs || s.layers != 1 || !rt_fmt_of(s.fmt, fmt)) return false;
    if (s.width == 0 || s.height == 0 || s.width > 8192u || s.height > 8192u) return false;
    if (s.width % 16u != 0u || s.height % 16u != 0u) return false;
    if (!pvr::rogue::target_layout_ok(fmt, s.width, s.pitch, 0u)) return false;
    if (st.scissor_en &&
        (st.scissor.x != 0u || st.scissor.y != 0u || st.scissor.w < s.width || st.scissor.h < s.height))
        return false;
    return true;
}

bool draw_target_va(const P::Surface& s, uint64_t& gva, pvr::rogue::RtFmt& fmt) {
    if (!s.valid() || s.samples != 1u || s.tiling || s.driver_zs || s.layers != 1u || !rt_fmt_of(s.fmt, fmt)) return false;
    if (s.width == 0u || s.height == 0u || s.width > 4096u || s.height > 4096u) return false;
    if (!pvr::rogue::target_layout_ok(fmt, s.width, s.pitch, 0u)) return false;
    const uint64_t bytes = uint64_t{s.pitch} * s.height;
    if (s.mem.vram == 0u || s.mem.size < bytes) return false;
    return pvr::rogue::rt::host_to_gpu(s.mem.vram, bytes, gva) && pvr::rogue::target_layout_ok(fmt, s.width, s.pitch, gva);
}

// No border colour table yet (CR_TPU_BORDER_COLOUR_TABLE_PDM): no border reads. GL_CLAMP with nearest filtering is
// clamp to edge (GL 4.6 section 8.14.2), with linear filtering it reads the border.
bool map_tex_wrap(abi::PipeWrap w, bool linear, uint32_t& hw) {
    switch (w) {
    case abi::PipeWrap::kRepeat: hw = pvr::rogue::kTexWrapRepeat; return true;
    case abi::PipeWrap::kMirroredRepeat: hw = pvr::rogue::kTexWrapFlip; return true;
    case abi::PipeWrap::kClampToEdge: hw = pvr::rogue::kTexWrapClampToEdge; return true;
    case abi::PipeWrap::kClamp: hw = pvr::rogue::kTexWrapClampToEdge; return !linear;
    default: return false;
    }
}

bool map_tex_swizzle(uint8_t sel, const uint32_t phys[4], uint32_t& hw) {
    if (sel <= abi::kPipeSwzA) {
        // Logical channels R,G,B,A map through the format's memory field
        // order / channel permutation.
        hw = phys[sel];
        return true;
    }
    if (sel == abi::kPipeSwz0) {
        hw = pvr::rogue::kTexSwizZero;
        return true;
    }
    if (sel == abi::kPipeSwz1) {
        hw = pvr::rogue::kTexSwizOne;
        return true;
    }
    return false;
}

uint32_t tex_fixed6(float v) {
    if (!(v > 0.0f)) return 0u;
    if (v > 14.98f) v = 14.98f;
    const uint32_t r = static_cast<uint32_t>(v * 64.0f + 0.5f);
    return r > 959u ? 959u : r;
}

uint32_t tex_dadjust(float bias) {
    if (!(bias == bias)) return pvr::rogue::kTexSamplerZeroBias;
    if (bias < -15.99f) bias = -15.99f;
    if (bias > 15.99f) bias = 15.99f;
    const int32_t delta = static_cast<int32_t>(bias * 256.0f + (bias < 0.0f ? -0.5f : 0.5f));
    const int32_t adj = static_cast<int32_t>(pvr::rogue::kTexSamplerZeroBias) + delta;
    return static_cast<uint32_t>(adj < 0 ? 0 : adj > 8191 ? 8191 : adj);
}

// Twiddled (Morton Z-order) driver layout of 3D, cube and array textures, compressed ones in 4x4 blocks, and of 1D
// textures with mipmaps, whose chain the linear layout cannot express; t describes the storage (depth: its layers)
bool tex_uses_twiddled_layout(const P::Texture& t) {
    if (t.samples != 1u || t.tiling != 0u || t.driver_zs) return false;
    const auto& fi = gpu::pipe::fmt_info(t.fmt);
    if (fi.bytes == 0u) return false;
    switch (t.target) {
    case abi::PipeTexTarget::k3D:
    case abi::PipeTexTarget::kCube:
    case abi::PipeTexTarget::k2DArray: return true;
    case abi::PipeTexTarget::k1D:
    case abi::PipeTexTarget::k1DArray: return !fi.compressed && t.levels > 1u;
    default: return false;
    }
}

uint32_t tw_blk(const P::Texture& t) { return gpu::pipe::fmt_info(t.fmt).compressed ? 4u : 1u; }

// Extent of level l in elements: the power of two level 0 in elements, minified (Mesa pvr_image.c:76-90, 146-170)
uint32_t tw_ext(uint32_t v, uint32_t blk, uint32_t l) {
    const uint32_t e = ((pvr::rogue::next_pow2(v) + blk - 1u) / blk) >> l;
    return e ? e : 1u;
}

struct TwLevel {
    uint32_t w = 1, h = 1, d = 1; // elements; 3D levels aligned to 4 in each axis (pvr_image.c:146-148)
    uint64_t bytes = 0;
};

TwLevel tw_level(const P::Texture& t, uint32_t l) {
    const uint32_t blk = tw_blk(t);
    TwLevel v;
    v.w = tw_ext(t.width, blk, l), v.h = tw_ext(t.height, blk, l);
    if (t.target == abi::PipeTexTarget::k3D) {
        v.d = tw_ext(t.depth, 1u, l);
        v.w = (v.w + 3u) & ~3u, v.h = (v.h + 3u) & ~3u, v.d = (v.d + 3u) & ~3u;
    }
    v.bytes = uint64_t{v.w} * v.h * v.d * gpu::pipe::fmt_info(t.fmt).bytes;
    return v;
}

uint64_t tw_level_offset(const P::Texture& t, uint32_t level) {
    uint64_t off = 0u;
    for (uint32_t l = 0; l < level; ++l) off += tw_level(t, l).bytes;
    return off;
}

// Layers and cube faces each hold a mip chain, full down to 1x1 elements once there are mipmaps, 4 KiB aligned between
// layers: the layer stride the TPU derives (pvr_image.c:172-196)
uint64_t tw_layer_stride(const P::Texture& t) {
    const uint32_t blk = tw_blk(t);
    const bool is3d = t.target == abi::PipeTexTarget::k3D;
    uint32_t chain = t.levels;
    if (t.levels > 1u)
        while (tw_ext(t.width, blk, chain - 1u) > 1u || tw_ext(t.height, blk, chain - 1u) > 1u ||
               (is3d && tw_ext(t.depth, 1u, chain - 1u) > 1u))
            ++chain;
    const uint64_t bytes = tw_level_offset(t, chain);
    return !is3d && t.depth > 1u ? (bytes + 4095u) & ~uint64_t{4095u} : bytes;
}

uint64_t twiddled_size(const P::Texture& t) {
    return tw_layer_stride(t) * (t.target == abi::PipeTexTarget::k3D ? 1u : t.depth);
}

// Copy between packed rows (pipe_tex_write data: rows of texels or 4x4 blocks) and layer or 3D slice z of a level
bool tw_copy(const P::Texture& t, uint32_t level, uint32_t z, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
             uint8_t* rows, bool to_tex) {
    const uint32_t blk = tw_blk(t), bpp = gpu::pipe::fmt_info(t.fmt).bytes;
    const bool is3d = t.target == abi::PipeTexTarget::k3D;
    if (level >= t.levels || x % blk || y % blk) return false;
    const TwLevel lv = tw_level(t, level);
    const uint32_t ex = x / blk, ey = y / blk, ew = (w + blk - 1u) / blk, eh = (h + blk - 1u) / blk;
    if (ex + ew > lv.w || ey + eh > lv.h || z >= (is3d ? lv.d : t.depth)) return false;
    const uint64_t base = tw_level_offset(t, level) + (is3d ? 0u : tw_layer_stride(t) * z);
    if (base + lv.bytes > t.mem.size) return false;
    uint8_t* const mem = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(t.mem.vram)) + base;
    for (uint32_t row = 0; row < eh; ++row)
        for (uint32_t col = 0; col < ew; ++col) {
            const uint32_t i = is3d ? pvr::rogue::morton_3d(ex + col, ey + row, z, lv.w, lv.h, lv.d)
                                    : pvr::rogue::morton_2d(ex + col, ey + row, lv.w, lv.h);
            uint8_t* const r = rows + (uint64_t{row} * ew + col) * bpp;
            if (to_tex) __builtin_memcpy(mem + uint64_t{i} * bpp, r, bpp);
            else __builtin_memcpy(r, mem + uint64_t{i} * bpp, bpp);
        }
    if (to_tex) {
        uint64_t gva = 0u;
        if (pvr::rogue::rt::host_to_gpu(t.mem.vram + base, lv.bytes, gva)) (void)pvr::rogue::rt::flush_gpu_range(gva, lv.bytes);
    }
    return true;
}

bool make_texture_state(const P::TexBinding& tb, pvr::rogue::raster::TextureState& ts,
                        const char*& why) {
    if (!tb.bound()) {
        why = "unbound fragment texture";
        return false;
    }
    const P::Texture& t = tb.tex;
    const P::Sampler& smp = tb.samp;
    const bool rect = t.target == abi::PipeTexTarget::kRect;
    // BXE-4-32 has no TPU array indexing: the shader adds the layer's offset to the image address (Mesa pco)
    const bool array = t.target == abi::PipeTexTarget::k1DArray || t.target == abi::PipeTexTarget::k2DArray;
    const bool is_1d = t.target == abi::PipeTexTarget::k1D || t.target == abi::PipeTexTarget::k1DArray;
    const bool is_3d = t.target == abi::PipeTexTarget::k3D;
    const bool is_cube = t.target == abi::PipeTexTarget::kCube;
    const bool is_2d = t.target == abi::PipeTexTarget::k2D || t.target == abi::PipeTexTarget::k2DArray || rect;
    const bool twiddled = t.driver_layout;
    const uint32_t layers = gpu::pipe::view_layers(t);
    if ((!is_2d && !is_1d && !is_3d && !is_cube) ||
        t.samples == 0u || t.samples > 4u ||
        t.levels == 0u || t.levels > 15u || t.tiling != 0u || t.driver_zs) {
        why = "texture layout or format";
        return false;
    }
    if ((is_2d || is_1d) && !array && layers != 1u) {
        why = "texture layout or format";
        return false;
    }
    if (layers == 0u || t.first_layer + layers > t.depth || layers > 2048u) {
        why = "texture layout or format";
        return false;
    }
    // Typed 2D, cube and 3D image state reads the twiddled layout; linear 1D is the same as twiddled
    if (twiddled ? (rect || (is_3d && t.first_layer)) : (is_cube || is_3d)) {
        why = "texture layout or format";
        return false;
    }
    if (smp.unnormalized && !rect) {
        why = "unsupported sampler state";
        return false;
    }
    if (rect && (t.levels != 1u || smp.mip != abi::PipeMipFilter::kNone)) {
        why = "unsupported sampler state";
        return false;
    }
    uint32_t hw_fmt = 0;
    uint32_t gamma = pvr::rogue::kTexGammaNone;
    bool alpha_msb = false;
    bool integer = false;
    // Logical R,G,B,A -> hardware source channel (low memory field first),
    // or constant zero/one for absent channels.
    uint32_t phys[4] = {0u, 1u, 2u, 3u};
    switch (t.fmt) {
    case abi::PipeFmt::kB8G8R8A8Unorm:
        hw_fmt = pvr::rogue::kTexFmtU8U8U8U8;
        alpha_msb = true;
        phys[0] = 2u; phys[2] = 0u; // B,G,R,A memory bytes
        break;
    case abi::PipeFmt::kR8G8B8A8Unorm:
        hw_fmt = pvr::rogue::kTexFmtU8U8U8U8;
        alpha_msb = true;
        break;
    case abi::PipeFmt::kX8B8G8R8Unorm: // X, B, G, R memory bytes; alpha one
        hw_fmt = pvr::rogue::kTexFmtU8U8U8U8;
        alpha_msb = true;
        phys[0] = 3u; phys[1] = 2u; phys[2] = 1u; phys[3] = pvr::rogue::kTexSwizOne;
        break;
    case abi::PipeFmt::kB8G8R8A8Srgb:
        hw_fmt = pvr::rogue::kTexFmtU8U8U8U8;
        gamma = pvr::rogue::kTexGammaSrgb;
        alpha_msb = true;
        phys[0] = 2u; phys[2] = 0u;
        break;
    case abi::PipeFmt::kR8G8B8A8Srgb:
        hw_fmt = pvr::rogue::kTexFmtU8U8U8U8;
        gamma = pvr::rogue::kTexGammaSrgb;
        alpha_msb = true;
        break;
    case abi::PipeFmt::kB5G6R5Unorm:
        hw_fmt = pvr::rogue::kTexFmtR5G6B5;
        phys[0] = 2u; phys[2] = 0u; phys[3] = pvr::rogue::kTexSwizOne;
        break;
    case abi::PipeFmt::kB4G4R4A4Unorm:
        hw_fmt = pvr::rogue::kTexFmtA4R4G4B4;
        alpha_msb = true;
        phys[0] = 2u; phys[2] = 0u;
        break;
    case abi::PipeFmt::kB5G5R5A1Unorm:
        hw_fmt = pvr::rogue::kTexFmtA1R5G5B5;
        alpha_msb = true;
        phys[0] = 2u; phys[2] = 0u;
        break;
    case abi::PipeFmt::kR8Unorm:
        hw_fmt = pvr::rogue::kTexFmtU8;
        phys[1] = pvr::rogue::kTexSwizZero; phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        break;
    case abi::PipeFmt::kR8G8Unorm:
        hw_fmt = pvr::rogue::kTexFmtU8U8;
        phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        break;
    case abi::PipeFmt::kR16Unorm:
        hw_fmt = pvr::rogue::kTexFmtU16;
        phys[1] = pvr::rogue::kTexSwizZero; phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        break;
    case abi::PipeFmt::kR16Float:
        hw_fmt = pvr::rogue::kTexFmtF16;
        phys[1] = pvr::rogue::kTexSwizZero; phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        break;
    case abi::PipeFmt::kR16G16Unorm:
        hw_fmt = pvr::rogue::kTexFmtU16U16;
        phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        break;
    case abi::PipeFmt::kR16G16Float:
        hw_fmt = pvr::rogue::kTexFmtF16F16;
        phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        break;
    case abi::PipeFmt::kR32Float:
        hw_fmt = pvr::rogue::kTexFmtF32;
        phys[1] = pvr::rogue::kTexSwizZero; phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        break;
    case abi::PipeFmt::kR32G32Float:
        hw_fmt = pvr::rogue::kTexFmtF32F32;
        phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        break;
    case abi::PipeFmt::kR9G9B9E5Float:
        hw_fmt = pvr::rogue::kTexFmtSE9995;
        phys[3] = pvr::rogue::kTexSwizOne;
        break;
    case abi::PipeFmt::kR11G11B10Float:
        hw_fmt = pvr::rogue::kTexFmtF11F11F10;
        phys[3] = pvr::rogue::kTexSwizOne;
        break;
    case abi::PipeFmt::kR16G16B16A16Float:
        hw_fmt = pvr::rogue::kTexFmtF16F16F16F16;
        alpha_msb = true;
        break;
    case abi::PipeFmt::kR16G16B16A16Unorm:
        hw_fmt = pvr::rogue::kTexFmtU16U16U16U16;
        alpha_msb = true;
        break;
    case abi::PipeFmt::kR10G10B10A2Unorm:
        hw_fmt = pvr::rogue::kTexFmtA2R10G10B10;
        alpha_msb = true;
        break;
    case abi::PipeFmt::kR32G32B32A32Float:
        hw_fmt = pvr::rogue::kTexFmtF32F32F32F32;
        alpha_msb = true;
        break;
    // integer formats: raw values (smp fcnorm clear), the constant one of absent channels an integer 1 as Mesa's
    // SRC_ONE (UNVERIFIED); nearest texel of the nearest level
    case abi::PipeFmt::kR8Uint:
        hw_fmt = pvr::rogue::kTexFmtU8;
        phys[1] = pvr::rogue::kTexSwizZero; phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        integer = true;
        break;
    case abi::PipeFmt::kR8Sint:
        hw_fmt = pvr::rogue::kTexFmtS8;
        phys[1] = pvr::rogue::kTexSwizZero; phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        integer = true;
        break;
    case abi::PipeFmt::kR8G8Uint:
        hw_fmt = pvr::rogue::kTexFmtU8U8;
        phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        integer = true;
        break;
    case abi::PipeFmt::kR8G8Sint:
        hw_fmt = pvr::rogue::kTexFmtS8S8;
        phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        integer = true;
        break;
    case abi::PipeFmt::kR8G8B8A8Uint:
        hw_fmt = pvr::rogue::kTexFmtU8U8U8U8;
        alpha_msb = true;
        integer = true;
        break;
    case abi::PipeFmt::kR8G8B8A8Sint:
        hw_fmt = pvr::rogue::kTexFmtS8S8S8S8;
        alpha_msb = true;
        integer = true;
        break;
    case abi::PipeFmt::kR16Uint:
        hw_fmt = pvr::rogue::kTexFmtU16;
        phys[1] = pvr::rogue::kTexSwizZero; phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        integer = true;
        break;
    case abi::PipeFmt::kR16Sint:
        hw_fmt = pvr::rogue::kTexFmtS16;
        phys[1] = pvr::rogue::kTexSwizZero; phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        integer = true;
        break;
    case abi::PipeFmt::kR16G16Uint:
        hw_fmt = pvr::rogue::kTexFmtU16U16;
        phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        integer = true;
        break;
    case abi::PipeFmt::kR16G16Sint:
        hw_fmt = pvr::rogue::kTexFmtS16S16;
        phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        integer = true;
        break;
    case abi::PipeFmt::kR16G16B16A16Uint:
        hw_fmt = pvr::rogue::kTexFmtU16U16U16U16;
        alpha_msb = true;
        integer = true;
        break;
    case abi::PipeFmt::kR16G16B16A16Sint:
        hw_fmt = pvr::rogue::kTexFmtS16S16S16S16;
        alpha_msb = true;
        integer = true;
        break;
    case abi::PipeFmt::kR32Uint:
        hw_fmt = pvr::rogue::kTexFmtU32;
        phys[1] = pvr::rogue::kTexSwizZero; phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        integer = true;
        break;
    case abi::PipeFmt::kR32Sint:
        hw_fmt = pvr::rogue::kTexFmtS32;
        phys[1] = pvr::rogue::kTexSwizZero; phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        integer = true;
        break;
    case abi::PipeFmt::kR32G32Uint:
        hw_fmt = pvr::rogue::kTexFmtU32U32;
        phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        integer = true;
        break;
    case abi::PipeFmt::kR32G32Sint:
        hw_fmt = pvr::rogue::kTexFmtS32S32;
        phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne;
        integer = true;
        break;
    case abi::PipeFmt::kR32G32B32A32Uint:
        hw_fmt = pvr::rogue::kTexFmtU32U32U32U32;
        alpha_msb = true;
        integer = true;
        break;
    case abi::PipeFmt::kR32G32B32A32Sint:
        hw_fmt = pvr::rogue::kTexFmtS32S32S32S32;
        alpha_msb = true;
        integer = true;
        break;
    case abi::PipeFmt::kR10G10B10A2Uint:
        hw_fmt = pvr::rogue::kTexFmtA2R10G10B10;
        alpha_msb = true;
        integer = true;
        break;
    // Block-compressed formats (BC1-7, ETC2/EAC).
    case abi::PipeFmt::kBc1Unorm:  hw_fmt = pvr::rogue::kTexFmtBc1; alpha_msb = true; break;
    case abi::PipeFmt::kBc1Srgb:   hw_fmt = pvr::rogue::kTexFmtBc1; gamma = pvr::rogue::kTexGammaSrgb; alpha_msb = true; break;
    case abi::PipeFmt::kBc2Unorm:  hw_fmt = pvr::rogue::kTexFmtBc2; alpha_msb = true; break;
    case abi::PipeFmt::kBc2Srgb:   hw_fmt = pvr::rogue::kTexFmtBc2; gamma = pvr::rogue::kTexGammaSrgb; alpha_msb = true; break;
    case abi::PipeFmt::kBc3Unorm:  hw_fmt = pvr::rogue::kTexFmtBc3; alpha_msb = true; break;
    case abi::PipeFmt::kBc3Srgb:   hw_fmt = pvr::rogue::kTexFmtBc3; gamma = pvr::rogue::kTexGammaSrgb; alpha_msb = true; break;
    case abi::PipeFmt::kBc4Unorm:  hw_fmt = pvr::rogue::kTexFmtBc4U; phys[1] = phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne; break;
    case abi::PipeFmt::kBc4Snorm:  hw_fmt = pvr::rogue::kTexFmtBc4S; phys[1] = phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne; break;
    case abi::PipeFmt::kBc5Unorm:  hw_fmt = pvr::rogue::kTexFmtBc5U; phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne; break;
    case abi::PipeFmt::kBc5Snorm:  hw_fmt = pvr::rogue::kTexFmtBc5S; phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne; break;
    case abi::PipeFmt::kBc6hUfloat: hw_fmt = pvr::rogue::kTexFmtBc6hU; phys[3] = pvr::rogue::kTexSwizOne; break;
    case abi::PipeFmt::kBc6hSfloat: hw_fmt = pvr::rogue::kTexFmtBc6hS; phys[3] = pvr::rogue::kTexSwizOne; break;
    case abi::PipeFmt::kBc7Unorm:  hw_fmt = pvr::rogue::kTexFmtBc7; alpha_msb = true; break;
    case abi::PipeFmt::kBc7Srgb:   hw_fmt = pvr::rogue::kTexFmtBc7; gamma = pvr::rogue::kTexGammaSrgb; alpha_msb = true; break;
    case abi::PipeFmt::kEtc2Rgb8Unorm:  hw_fmt = pvr::rogue::kTexFmtEtc2Rgb; phys[3] = pvr::rogue::kTexSwizOne; break;
    case abi::PipeFmt::kEtc2Rgb8Srgb:   hw_fmt = pvr::rogue::kTexFmtEtc2Rgb; gamma = pvr::rogue::kTexGammaSrgb; phys[3] = pvr::rogue::kTexSwizOne; break;
    case abi::PipeFmt::kEtc2Rgb8A1Unorm: hw_fmt = pvr::rogue::kTexFmtEtc2PunchthroughA; alpha_msb = true; break;
    case abi::PipeFmt::kEtc2Rgb8A1Srgb:  hw_fmt = pvr::rogue::kTexFmtEtc2PunchthroughA; gamma = pvr::rogue::kTexGammaSrgb; alpha_msb = true; break;
    case abi::PipeFmt::kEtc2Rgba8Unorm: hw_fmt = pvr::rogue::kTexFmtEtc2Rgba; alpha_msb = true; break;
    case abi::PipeFmt::kEtc2Rgba8Srgb:  hw_fmt = pvr::rogue::kTexFmtEtc2Rgba; gamma = pvr::rogue::kTexGammaSrgb; alpha_msb = true; break;
    case abi::PipeFmt::kEacR11Unorm:    hw_fmt = pvr::rogue::kTexFmtEacR11U; phys[1] = phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne; break;
    case abi::PipeFmt::kEacR11Snorm:    hw_fmt = pvr::rogue::kTexFmtEacR11S; phys[1] = phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne; break;
    case abi::PipeFmt::kEacRg11Unorm:   hw_fmt = pvr::rogue::kTexFmtEacRg11U; phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne; break;
    case abi::PipeFmt::kEacRg11Snorm:   hw_fmt = pvr::rogue::kTexFmtEacRg11S; phys[2] = pvr::rogue::kTexSwizZero; phys[3] = pvr::rogue::kTexSwizOne; break;
    default:
        why = "texture layout or format";
        return false;
    }
    if (t.width == 0u || t.height == 0u || t.width > 4096u || t.height > 4096u) {
        why = "texture layout or format";
        return false;
    }
    const uint32_t bpp = gpu::pipe::fmt_info(t.fmt).bytes;
    const uint32_t base = t.base_level < t.levels ? t.base_level : t.levels - 1u;
    const uint32_t last = t.max_level < base ? base
                       : (t.max_level < t.levels ? t.max_level : t.levels - 1u);
    const uint32_t mip_levels = last - base + 1u;
    const uint32_t base_w = (t.width >> base) ? (t.width >> base) : 1u;
    const uint32_t base_h = (t.height >> base) ? (t.height >> base) : 1u;
    uint64_t addr_off = 0u, bytes = 0u, layer_stride = 0u;
    uint32_t stride_px = 0u;
    if (twiddled) {
        // First layer of the view at level 0: the TPU steps to the level, the shader to the array layer
        layer_stride = is_3d ? 0u : tw_layer_stride(t);
        addr_off = layer_stride * t.first_layer;
        bytes = twiddled_size(t);
    } else {
        const uint32_t pitch = gpu::pipe::linear_pitch(t, base);
        if (bpp == 0u || pitch == 0u || pitch % bpp != 0u || pitch < base_w * bpp || pitch / bpp > 0x8000u) {
            why = "texture layout or format";
            return false;
        }
        stride_px = pitch / bpp;
        // gpu-srv's linear layout keeps the layers of a level together: one layer has no chain of levels
        if (t.depth > 1u && mip_levels > 1u) {
            why = "mipmapped linear array layers";
            return false;
        }
        addr_off = gpu::pipe::linear_offset(t, base, t.first_layer);
        layer_stride = gpu::pipe::linear_offset(t, base, t.first_layer + 1u) - addr_off;
        bytes = gpu::pipe::linear_offset(t, t.levels, 0u);
        if (t.levels > 1u) {
            // The hardware walks a standard tight chain; reject padded/multi-level
            // layouts it cannot address through one stride.
            for (uint32_t l = 0; l < t.levels; ++l) {
                const uint32_t w = (t.width >> l) ? (t.width >> l) : 1u;
                const uint32_t h = (t.height >> l) ? (t.height >> l) : 1u;
                if (gpu::pipe::linear_pitch(t, l) != w * bpp ||
                    gpu::pipe::linear_level_bytes(t, l) != uint64_t{w * bpp} * h) {
                    why = "texture layout or format";
                    return false;
                }
            }
        }
    }
    if (bpp == 0u || t.mem.vram == 0u || t.mem.size < bytes || layer_stride > UINT32_MAX) {
        why = "texture mapping";
        return false;
    }
    uint64_t gva = 0;
    if (!pvr::rogue::rt::host_to_gpu(t.mem.vram, bytes, gva) ||
        ((gva + addr_off) & 3u) != 0u || ((gva + addr_off) >> 40) != 0u) {
        why = "texture mapping";
        return false;
    }
    const uint64_t base_gva = gva + addr_off;
    uint32_t swiz[4];
    for (uint32_t k = 0; k < 4u; ++k)
        if (!map_tex_swizzle(t.swizzle[k], phys, swiz[k])) {
            why = "texture swizzle";
            return false;
        }
    if (smp.cube_faces || smp.lod_bias != smp.lod_bias) {
        why = "unsupported sampler state";
        return false;
    }
    uint32_t anisoctl = pvr::rogue::kTexAnisoDisabled;
    const uint32_t aniso = integer ? 0u : smp.max_aniso;
    if (aniso >= 16u) anisoctl = pvr::rogue::kTexAniso16x;
    else if (aniso >= 8u) anisoctl = pvr::rogue::kTexAniso8x;
    else if (aniso >= 4u) anisoctl = pvr::rogue::kTexAniso4x;
    else if (aniso >= 2u) anisoctl = pvr::rogue::kTexAniso2x;
    const uint32_t cmp_func = smp.compare != abi::kPipeNone ? (smp.compare & 7u) : 0u;
    uint32_t wrap_u = 0, wrap_v = 0, wrap_w = pvr::rogue::kTexWrapClampToEdge;
    // integer textures are not filtered (GL 4.6 section 8.17): point sampling, the nearest level
    const bool mag_lin = !integer && smp.mag == abi::PipeFilter::kLinear, min_lin = !integer && smp.min == abi::PipeFilter::kLinear;
    const bool linear = mag_lin || min_lin;
    // wrap modes a target does not use (t of 1D, r of 2D, all of cube maps) clamp to the edge
    const auto wrap_of = [&](abi::PipeWrap w, bool used, uint32_t& hw) {
        return map_tex_wrap(w, linear, hw) || (!used && (hw = pvr::rogue::kTexWrapClampToEdge, true));
    };
    if (!wrap_of(smp.wrap[0], !is_cube, wrap_u) || !wrap_of(smp.wrap[1], !is_cube && !is_1d, wrap_v) ||
        !wrap_of(smp.wrap[2], is_3d, wrap_w)) {
        why = "border colour";
        return false;
    }
    const uint32_t mag = mag_lin ? pvr::rogue::kTexFilterLinear : pvr::rogue::kTexFilterPoint;
    const uint32_t min = min_lin ? pvr::rogue::kTexFilterLinear : pvr::rogue::kTexFilterPoint;
    const bool mipmap = t.levels > 1u && smp.mip != abi::PipeMipFilter::kNone && last > base;
    uint32_t maxlod = 0u, minlod = 0u, mipfilter = 0u;
    if (mipmap) {
        const uint32_t top_lod = last - base;
        maxlod = tex_fixed6(smp.max_lod < static_cast<float>(top_lod)
                                ? smp.max_lod : static_cast<float>(top_lod));
        minlod = tex_fixed6(smp.min_lod > 0.0f ? smp.min_lod : 0.0f);
        if (minlod > maxlod) minlod = maxlod;
        mipfilter = !integer && smp.mip == abi::PipeMipFilter::kLinear ? 1u : 0u;
    } else {
        // The TPU picks the minification filter by the clamped LOD: keep its sign, the nearest level stays the base
        const float top = smp.max_lod < 0.25f ? smp.max_lod : 0.25f;
        maxlod = tex_fixed6(top > 0.0f ? top : 0.0f);
        minlod = tex_fixed6(smp.min_lod > 0.0f ? smp.min_lod : 0.0f);
        if (minlod > maxlod) minlod = maxlod;
    }
    ts = {};
    ts.enabled = true;
    const uint32_t hw_samples = pvr::rogue::isp_aa_mode(t.samples);
    if (twiddled || is_1d) {
        const uint32_t ttype = is_1d ? pvr::rogue::kTexType1D
                             : is_3d ? pvr::rogue::kTexType3D
                             : is_cube ? pvr::rogue::kTexTypeCube
                             : pvr::rogue::kTexType2D;
        const uint32_t depth_or_layers = is_3d ? t.depth : layers;
        // Twiddled: level 0 extent and address, BASELEVEL selects the level; linear 1D starts at the level
        ts.image_word0 = pvr::rogue::tex_image_word0_typed(
            ttype, twiddled ? t.width : base_w, twiddled ? t.height : base_h, hw_fmt,
            swiz[0], swiz[1], swiz[2], swiz[3], 0u, hw_samples, gamma);
        ts.image_word1 = pvr::rogue::tex_image_word1_layered(
            base_gva, depth_or_layers, mip_levels, twiddled ? base : 0u, alpha_msb, t.levels > 1u);
    } else {
        ts.image_word0 = pvr::rogue::tex_image_word0(base_w, base_h, hw_fmt,
                                                     swiz[0], swiz[1], swiz[2], swiz[3],
                                                     0u, hw_samples, gamma);
        ts.image_word1 = pvr::rogue::tex_image_word1(stride_px, base_gva, alpha_msb,
                                                     mip_levels, t.levels > 1u);
    }
    ts.sampler_word0 = pvr::rogue::tex_sampler_word0(
        tex_dadjust(smp.lod_bias), minlod, maxlod, mag, min, mipfilter, wrap_u, wrap_v,
        wrap_w, 0u, cmp_func, false, false, rect, anisoctl);
    ts.sampler_word1 = 0u;
    // Shader data: array layer addressing, sizes for textureSize, a point sampler with all levels for texelFetch
    namespace U = pvr::rogue::usc;
    auto fbits = [](float f) {
        uint32_t v;
        __builtin_memcpy(&v, &f, 4u);
        return v;
    };
    ts.meta[U::kMetaLayerMax] = fbits(static_cast<float>(layers - 1u));
    ts.meta[U::kMetaLayerStride] = static_cast<uint32_t>(layer_stride);
    ts.meta[U::kMetaBaseLo] = static_cast<uint32_t>(base_gva);
    ts.meta[U::kMetaBaseHi] = static_cast<uint32_t>(base_gva >> 32u);
    ts.meta[U::kMetaWidth] = fbits(static_cast<float>(base_w) + 0.5f);
    ts.meta[U::kMetaHeight] = fbits(static_cast<float>(base_h) + 0.5f);
    ts.meta[U::kMetaLayers] = fbits(is_3d ? static_cast<float>((t.depth >> base) ? (t.depth >> base) : 1u) + 0.5f
                                          : static_cast<float>(layers));
    ts.meta[U::kMetaLevels] = fbits(static_cast<float>(mip_levels));
    const uint64_t fetch = pvr::rogue::tex_sampler_word0(
        pvr::rogue::kTexSamplerZeroBias, 0u, tex_fixed6(static_cast<float>(mip_levels - 1u)),
        pvr::rogue::kTexFilterPoint, pvr::rogue::kTexFilterPoint, 0u, pvr::rogue::kTexWrapClampToEdge,
        pvr::rogue::kTexWrapClampToEdge, pvr::rogue::kTexWrapClampToEdge, 0u, 0u, false, false, false, 0u);
    ts.meta[U::kMetaFetchSampler] = static_cast<uint32_t>(fetch);
    ts.meta[U::kMetaFetchSampler + 1u] = static_cast<uint32_t>(fetch >> 32u);
    ts.meta[U::kMetaFetchSampler + 2u] = ts.meta[U::kMetaFetchSampler + 3u] = 0u;
    return true;
}

bool depth_surface_va(const P::Surface& z, uint64_t& gva, uint64_t& bytes,
                      pvr::rogue::raster::DepthFormat& fmt) {
    if (!z.valid() || z.samples != 1u || z.tiling || z.driver_zs || z.layers != 1u) return false;
    uint32_t bpp = 0;
    if (z.fmt == abi::PipeFmt::kZ24UnormS8Uint) {
        fmt = pvr::rogue::raster::DepthFormat::kZ24Unorm;
        bpp = 4u;
    } else if (z.fmt == abi::PipeFmt::kZ32Float) {
        fmt = pvr::rogue::raster::DepthFormat::kZ32Float;
        bpp = 4u;
    } else if (z.fmt == abi::PipeFmt::kZ16Unorm) {
        fmt = pvr::rogue::raster::DepthFormat::kZ16Unorm;
        bpp = 2u;
    } else {
        return false;
    }
    if (z.width == 0u || z.height == 0u || z.width > 4096u || z.height > 4096u) return false;
    if ((z.width & 15u) != 0u || (z.height & 15u) != 0u) return false;
    if (z.pitch != z.width * bpp) return false;
    bytes = uint64_t{z.pitch} * z.height;
    if (z.mem.vram == 0u || z.mem.size < bytes) return false;
    if (!pvr::rogue::rt::host_to_gpu(z.mem.vram, bytes, gva)) return false;
    if ((gva & 15u) != 0u || (gva >> 40) != 0u) return false;
    return true;
}

bool close_f(float a, float b) {
    float d = a - b;
    if (d < 0.0f) d = -d;
    float m = a < 0.0f ? -a : a;
    const float mb = b < 0.0f ? -b : b;
    if (mb > m) m = mb;
    return d <= 1e-5f * (m > 1.0f ? m : 1.0f);
}

struct ScreenCopy {
    bool ready = false;
    uint64_t gpu_va = 0;
    uint32_t width = 0, height = 0, pitch = 0;
};
ScreenCopy g_screen{};

struct RogueQuery {
    bool used = false;
    bool active = false;
    abi::PipeQueryType type = abi::PipeQueryType::kSamplesPassed;
    uint16_t slot = 0;
    uint64_t accum = 0;
};

RogueQuery g_queries[pvr::rogue::raster::kMaxOcQuerySlots]{};
RogueQuery* g_active_ocq = nullptr;

P::Query* hook_query_create(fb::FbDev*, abi::PipeQueryType type, uint32_t) {
    if (type != abi::PipeQueryType::kSamplesPassed && type != abi::PipeQueryType::kFence)
        return nullptr;
    for (uint16_t i = 0; i < pvr::rogue::raster::kMaxOcQuerySlots; ++i) {
        if (!g_queries[i].used) {
            g_queries[i] = {};
            g_queries[i].used = true;
            g_queries[i].type = type;
            g_queries[i].slot = i;
            return reinterpret_cast<P::Query*>(&g_queries[i]);
        }
    }
    return nullptr;
}

void hook_query_destroy(fb::FbDev*, P::Query* pq) {
    if (!pq) return;
    auto* q = reinterpret_cast<RogueQuery*>(pq);
    if (g_active_ocq == q) g_active_ocq = nullptr;
    q->used = false;
    q->active = false;
}

bool hook_query_begin(fb::FbDev*, P::Query* pq) {
    if (!pq) return false;
    auto* q = reinterpret_cast<RogueQuery*>(pq);
    q->active = true;
    if (q->type == abi::PipeQueryType::kSamplesPassed) {
        pvr::rogue::raster::reset_ocquery(q->slot);
        g_active_ocq = q;
    }
    return true;
}

bool hook_query_end(fb::FbDev*, P::Query* pq) {
    if (!pq) return false;
    auto* q = reinterpret_cast<RogueQuery*>(pq);
    if (q->type == abi::PipeQueryType::kSamplesPassed) {
        if (g_active_ocq == q) g_active_ocq = nullptr;
        q->accum += pvr::rogue::raster::read_ocquery(q->slot);
    } else if (q->type == abi::PipeQueryType::kFence) {
        q->accum = 1u;
    }
    q->active = false;
    return true;
}

fb::QueryState hook_query_result(fb::FbDev*, P::Query* pq, bool, uint64_t& value) {
    if (!pq) return fb::QueryState::kLost;
    auto* q = reinterpret_cast<RogueQuery*>(pq);
    if (pvr::rogue::rt::lost()) return fb::QueryState::kLost;
    value = q->accum;
    return fb::QueryState::kReady;
}

bool build_copy_program(pvr::rogue::usc::FragProgram& out) {
    gpu::shader::Module tm;
    tm.stage = gpu::shader::Stage::kFragment;
    const uint32_t uv = tm.input(gpu::shader::Sem::kTexCoord, 0);
    const uint32_t tout = tm.output(gpu::shader::Sem::kColor, 0);
    tm.sampler(0, gpu::shader::TexTarget::k2D, gpu::shader::TexRet::kFloat);
    const uint32_t ts = tm.temp();
    auto& texop = tm.emit(gpu::shader::Op::kTex, gpu::shader::rdst(ts),
                          gpu::shader::isrc(uv));
    texop.unit = 0;
    texop.target = gpu::shader::TexTarget::k2D;
    const uint32_t one = tm.imm_f(1.0f, 1.0f, 1.0f, 1.0f);
    const uint32_t tm2 = tm.temp();
    tm.emit(gpu::shader::Op::kMul, gpu::shader::rdst(tm2),
            gpu::shader::rsrc(ts), gpu::shader::msrc(one));
    tm.emit(gpu::shader::Op::kMov, gpu::shader::odst(tout),
            gpu::shader::rsrc(tm2));
    out = {};
    return !tm.failed() && pvr::rogue::usc::compile_fragment(tm, out, false) &&
           out.uses_texture && out.texture_unit == 0u && out.input_count == 1u;
}

// integer targets take the colour words as immediates, the others the interpolated colour
bool build_clear_program(uint8_t color_mask, const pvr::rogue::usc::FragOut& fo, const uint32_t (&bits)[4],
                         pvr::rogue::usc::FragProgram& out) {
    gpu::shader::Module m;
    m.stage = gpu::shader::Stage::kFragment;
    const bool ints = fo.fmt == pvr::rogue::usc::OutFmt::kInt;
    const uint32_t in = ints ? 0u : m.input(gpu::shader::Sem::kColor, 0);
    const uint32_t o = m.output(gpu::shader::Sem::kColor, 0);
    m.emit(gpu::shader::Op::kMov, gpu::shader::odst(o),
           ints ? gpu::shader::msrc(m.imm_u(bits[0], bits[1], bits[2], bits[3])) : gpu::shader::isrc(in));
    pvr::rogue::usc::FragBlend blend{};
    blend.color_mask = color_mask & 0xfu;
    blend.out = fo;
    out = {};
    return !m.failed() && pvr::rogue::usc::compile_fragment(m, out, false, blend) && out.input_count == (ints ? 0u : 1u);
}

// Integer clear values saturated to the fields of the target (as sw_pack_clear)
struct ClearBits { uint32_t v[4]; };
ClearBits int_clear_bits(abi::PipeFmt f, pvr::rogue::RtFmt rf, const uint32_t (&in)[4]) {
    ClearBits o{{in[0], in[1], in[2], in[3]}};
    const uint32_t fb = pvr::rogue::rt_format(rf).bits;
    for (uint32_t k = 0; k < 4u && fb; ++k) {
        const uint32_t bits = fb == 10u && k == 3u ? 2u : fb;
        if (bits >= 32u) continue;
        if (P::fmt_info(f).kind == P::kUint) {
            o.v[k] = in[k] < (1u << bits) - 1u ? in[k] : (1u << bits) - 1u;
        } else {
            const int32_t v = static_cast<int32_t>(in[k]), hi = (1 << (bits - 1u)) - 1;
            o.v[k] = static_cast<uint32_t>(v > hi ? hi : v < -hi - 1 ? -hi - 1 : v);
        }
    }
    return o;
}

// Clear programs by colour mask and output, least recently used replaced
struct ClearProg {
    pvr::rogue::usc::FragOut out{};
    uint32_t bits[4] = {};
    uint8_t mask = 0;
    bool valid = false;
    uint32_t stamp = 0;
    pvr::rogue::usc::FragProgram prog;
};
ClearProg g_clear_progs[16];
uint32_t g_clear_clock = 0;
const pvr::rogue::usc::FragProgram* clear_program(uint8_t mask, const pvr::rogue::usc::FragOut& fo, const uint32_t (&color_bits)[4]) {
    uint32_t bits[4] = {};
    if (fo.fmt == pvr::rogue::usc::OutFmt::kInt) __builtin_memcpy(bits, color_bits, sizeof(bits));
    ClearProg* slot = &g_clear_progs[0];
    for (ClearProg& c : g_clear_progs) {
        if (c.valid && c.mask == mask && c.out == fo && !__builtin_memcmp(c.bits, bits, sizeof(bits)))
            return c.stamp = ++g_clear_clock, &c.prog;
        if (!c.valid || (slot->valid && c.stamp < slot->stamp)) slot = &c;
    }
    slot->valid = build_clear_program(mask, fo, bits, slot->prog);
    __builtin_memcpy(slot->bits, bits, sizeof(bits));
    slot->out = fo, slot->mask = mask, slot->stamp = ++g_clear_clock;
    return slot->valid ? &slot->prog : nullptr;
}

Result hook_present(fb::FbDev* self, uintptr_t start, uint32_t pitch, const P::Rect& r) {
    if (!g_screen.ready || !self || !pvr::rogue::raster::ready()) return Result::kDeclined;
    if (r.x != 0u || r.y != 0u || r.w != g_screen.width || r.h != g_screen.height ||
        pitch != g_screen.pitch) return Result::kDeclined;
    const uint64_t bytes = uint64_t{pitch} * g_screen.height;
    uint64_t src_gva = 0;
    if (!pvr::rogue::rt::host_to_gpu(start, bytes, src_gva)) return Result::kDeclined;
    if ((src_gva & 3u) != 0u || (src_gva >> 40) != 0u) return Result::kDeclined;
    static pvr::rogue::usc::FragProgram copy_frag{};
    static bool copy_compiled = false;
    if (!copy_compiled) copy_compiled = build_copy_program(copy_frag);
    if (!copy_compiled) return Result::kDeclined;
    gpu::sw::RasterVertex qv[6]{};
    const float qp[6][2] = {{0.0f, 0.0f}, {float(g_screen.width), 0.0f},
                            {float(g_screen.width), float(g_screen.height)},
                            {float(g_screen.width), float(g_screen.height)},
                            {0.0f, float(g_screen.height)}, {0.0f, 0.0f}};
    for (uint32_t i = 0; i < 6u; ++i) {
        qv[i].x = qp[i][0];
        qv[i].y = qp[i][1];
        qv[i].z = 0.5f;
        qv[i].inv_w = 1.0f;
        qv[i].value[0] = qp[i][0] / float(g_screen.width);
        qv[i].value[1] = qp[i][1] / float(g_screen.height);
        qv[i].value[2] = 0.0f;
        qv[i].value[3] = 1.0f;
    }
    pvr::rogue::raster::TextureState ts{};
    ts.enabled = true;
    ts.image_word0 = pvr::rogue::tex_image_word0(
        g_screen.width, g_screen.height, pvr::rogue::kTexFmtU8U8U8U8,
        pvr::rogue::kTexSwizSrc0, pvr::rogue::kTexSwizSrc1,
        pvr::rogue::kTexSwizSrc2, pvr::rogue::kTexSwizSrc3);
    ts.image_word1 = pvr::rogue::tex_image_word1(g_screen.pitch / 4u, src_gva, true, 1u);
    ts.sampler_word0 = pvr::rogue::tex_sampler_word0(
        pvr::rogue::kTexSamplerZeroBias, 0u, 0u,
        pvr::rogue::kTexFilterPoint, pvr::rogue::kTexFilterPoint,
        0u, pvr::rogue::kTexWrapClampToEdge, pvr::rogue::kTexWrapClampToEdge);
    pvr::rogue::raster::Target dst{g_screen.gpu_va, g_screen.width, g_screen.height,
                                   g_screen.pitch, pvr::rogue::RtFmt::kRgba8};
    dst.tex[0] = ts;
    if (!pvr::rogue::raster::submit(dst, copy_frag, qv, 6u)) return Result::kFailed;
    return Result::kSubmitted;
}

bool draw_vertices_supported(const gpu::sw::RasterVertex* v, uint32_t n,
                             const float* extra, uint32_t nin) {
    if (nin > 1u) {
        if (!extra) return false;
        const uint64_t count = uint64_t{n} * (nin - 1u) * 4u;
        for (uint64_t i = 0; i < count; ++i)
            if (!__builtin_isfinite(extra[i])) return false;
    }
    for (uint32_t i = 0; i + 2u < n; i += 3u) {
        const auto& a = v[i];
        const auto& b = v[i + 1u];
        const auto& c = v[i + 2u];
        const gpu::sw::RasterVertex* tri[3] = {&a, &b, &c};
        for (const gpu::sw::RasterVertex* p : tri) {
            if (!__builtin_isfinite(p->x) || !__builtin_isfinite(p->y) || !__builtin_isfinite(p->z) ||
                !__builtin_isfinite(p->inv_w) || !(p->inv_w > 0.0f))
                return false;
            if (p->x < -16384.0f || p->x > 16384.0f || p->y < -16384.0f || p->y > 16384.0f)
                return false;
            for (uint32_t k = 0; k < 4u; ++k)
                if (!__builtin_isfinite(p->value[k])) return false;
        }
    }
    return true;
}

// Compiled USC shader LRU caches to avoid recompiling identical shaders on every draw/dispatch.
struct FragCacheEntry {
    bool valid = false;
    uint32_t stamp = 0;
    const gpu::shader::Module* ir = nullptr;
    uint32_t ir_insts = 0;
    bool perspective = false;
    uint32_t np_mask = 0;
    pvr::rogue::usc::FragBlend blend[pvr::rogue::usc::kMaxColorTargets]{};
    uint64_t const_hash = 0;
    pvr::rogue::usc::FragProgram prog{};
};
constexpr uint32_t kFragCacheSize = 32u;
FragCacheEntry g_frag_cache[kFragCacheSize]{};
uint32_t g_frag_cache_clock = 0u;

uint64_t hash_frag_consts(const pvr::rogue::usc::FragConsts& c) {
    uint64_t h = 0xcbf29ce484222325ULL;
    for (uint32_t b = 0; b < pvr::rogue::usc::FragConsts::kMaxBufs; ++b) {
        if (!c.data[b] || !c.bytes[b]) continue;
        h ^= (uint64_t{b} << 32u) | c.bytes[b];
        h *= 0x100000001b3ULL;
        const uint32_t n = c.bytes[b] < 256u ? c.bytes[b] : 256u;
        for (uint32_t i = 0; i < n; ++i) {
            h ^= c.data[b][i];
            h *= 0x100000001b3ULL;
        }
    }
    return h;
}

using FragBlends = pvr::rogue::usc::FragBlend[pvr::rogue::usc::kMaxColorTargets];

bool blend_eq(const pvr::rogue::usc::FragBlend& a, const pvr::rogue::usc::FragBlend& b) {
    if (a.enable != b.enable || a.color_mask != b.color_mask || a.logic != b.logic || a.logic_op != b.logic_op || !(a.out == b.out))
        return false;
    if (!a.enable) return true;
    return a.src_rgb == b.src_rgb && a.dst_rgb == b.dst_rgb && a.eq_rgb == b.eq_rgb &&
           a.src_a == b.src_a && a.dst_a == b.dst_a && a.eq_a == b.eq_a &&
           __builtin_memcmp(a.color, b.color, sizeof(a.color)) == 0;
}

const pvr::rogue::usc::FragProgram* get_or_compile_frag(
    const gpu::shader::Module& ir, bool perspective, uint32_t np_mask,
    const FragBlends& fb, const pvr::rogue::usc::FragConsts& consts,
    const char*& why) {
    const uint64_t chash = hash_frag_consts(consts);
    const uint32_t ninst = static_cast<uint32_t>(ir.code.size());
    uint32_t lru_i = 0u, lru_stamp = ~0u;
    for (uint32_t i = 0; i < kFragCacheSize; ++i) {
        auto& e = g_frag_cache[i];
        if (e.valid && e.ir == &ir && e.ir_insts == ninst &&
            e.perspective == perspective && e.np_mask == np_mask && e.const_hash == chash &&
            blend_eq(e.blend[0], fb[0]) && blend_eq(e.blend[1], fb[1]) && blend_eq(e.blend[2], fb[2]) &&
            blend_eq(e.blend[3], fb[3])) {
            e.stamp = ++g_frag_cache_clock;
            return &e.prog;
        }
        if (!e.valid) {
            lru_i = i;
            lru_stamp = 0u;
        } else if (e.stamp < lru_stamp) {
            lru_stamp = e.stamp;
            lru_i = i;
        }
    }
    auto& slot = g_frag_cache[lru_i];
    slot.valid = false;
    if (!pvr::rogue::usc::compile_fragment(ir, slot.prog, perspective, fb, &consts, np_mask)) {
        why = slot.prog.why ? slot.prog.why : "fragment shader";
        return nullptr;
    }
    slot.ir = &ir;
    slot.ir_insts = ninst;
    slot.perspective = perspective;
    slot.np_mask = np_mask;
    for (uint32_t t = 0; t < pvr::rogue::usc::kMaxColorTargets; ++t) slot.blend[t] = fb[t];
    slot.const_hash = chash;
    slot.stamp = ++g_frag_cache_clock;
    slot.valid = true;
    return &slot.prog;
}

struct CompCacheEntry {
    bool valid = false;
    uint32_t stamp = 0;
    const gpu::shader::Module* ir = nullptr;
    uint32_t ir_insts = 0;
    pvr::rogue::usc::ComputeProgram prog{};
};
constexpr uint32_t kCompCacheSize = 16u;
CompCacheEntry g_comp_cache[kCompCacheSize]{};
uint32_t g_comp_cache_clock = 0u;

const pvr::rogue::usc::ComputeProgram* get_or_compile_compute(
    const gpu::shader::Module& ir, const char*& why) {
    const uint32_t ninst = static_cast<uint32_t>(ir.code.size());
    uint32_t lru_i = 0u, lru_stamp = ~0u;
    for (uint32_t i = 0; i < kCompCacheSize; ++i) {
        auto& e = g_comp_cache[i];
        if (e.valid && e.ir == &ir && e.ir_insts == ninst) {
            e.stamp = ++g_comp_cache_clock;
            return &e.prog;
        }
        if (!e.valid) {
            lru_i = i;
            lru_stamp = 0u;
        } else if (e.stamp < lru_stamp) {
            lru_stamp = e.stamp;
            lru_i = i;
        }
    }
    auto& slot = g_comp_cache[lru_i];
    slot.valid = false;
    if (!pvr::rogue::usc::compile_compute(ir, slot.prog)) {
        why = slot.prog.why ? slot.prog.why : "compute shader compile";
        return nullptr;
    }
    slot.ir = &ir;
    slot.ir_insts = ninst;
    slot.stamp = ++g_comp_cache_clock;
    slot.valid = true;
    return &slot.prog;
}

uint64_t hook_tex_size(fb::FbDev*, const P::Texture& t) {
    return tex_uses_twiddled_layout(t) ? twiddled_size(t) : 0u;
}

bool hook_tex_write(fb::FbDev*, const P::Texture& t, uint32_t level, uint32_t layer,
                    uint32_t x, uint32_t y, uint32_t w, uint32_t h, const void* data) {
    if (!tex_uses_twiddled_layout(t) || !data || !t.mem.vram) return false;
    return tw_copy(t, level, layer, x, y, w, h, const_cast<uint8_t*>(static_cast<const uint8_t*>(data)), true);
}

bool hook_tex_read(fb::FbDev*, const P::Texture& t, uint32_t level, uint32_t layer,
                   uint32_t x, uint32_t y, uint32_t w, uint32_t h, void* data) {
    if (!tex_uses_twiddled_layout(t) || !data || !t.mem.vram) return false;
    pvr::rogue::rt::wait_idle();
    return tw_copy(t, level, layer, x, y, w, h, static_cast<uint8_t*>(data), false);
}

// Fragment program variants of converted primitives (prim_aa.h): coverage of smooth lines and points, the polygon
// stipple. The software program of a variant links its extra inputs in the batch.
enum class FsKind : uint8_t { kLineAa, kPointAa, kStipple };
struct FsVariant {
    const gpu::shader::Module* src = nullptr;
    uint32_t src_insts = 0, stamp = 0;
    FsKind kind{};
    uint16_t cb = 0;  // binding of the line constants
    uint8_t unit = 0; // sampler unit of the stipple texture
    gpu::shader::Module ir;
    P::Shader* sw = nullptr;
};
constexpr uint32_t kFsVariants = 8u;
FsVariant g_fs_var[kFsVariants];
uint32_t g_fs_var_clock = 0u;

const FsVariant* fs_variant(const gpu::shader::Module& src, FsKind kind) {
    const uint32_t ninst = static_cast<uint32_t>(src.code.size());
    FsVariant* lru = &g_fs_var[0];
    for (FsVariant& v : g_fs_var) {
        if (v.sw && v.src == &src && v.src_insts == ninst && v.kind == kind) return v.stamp = ++g_fs_var_clock, &v;
        if (!v.sw || v.stamp < lru->stamp) lru = &v;
        if (!v.sw) break;
    }
    if (lru->sw) gpu::sw::sw_shader_destroy(lru->sw), lru->sw = nullptr;
    for (FragCacheEntry& e : g_frag_cache)
        if (e.ir == &lru->ir) e.valid = false;
    const uint32_t units = pvr::rogue::usc::kMaxTextureUnits < P::kMaxUnits ? pvr::rogue::usc::kMaxTextureUnits : P::kMaxUnits;
    const bool ok = kind == FsKind::kLineAa  ? gpu::core::util::line_aa_fs(src, lru->ir, &lru->cb)
                    : kind == FsKind::kPointAa ? gpu::core::util::point_aa_fs(src, lru->ir)
                                               : gpu::core::util::poly_stipple_fs(src, lru->ir, units, &lru->unit);
    if (!ok || !(lru->sw = gpu::sw::sw_shader_create(lru->ir))) return nullptr;
    lru->src = &src, lru->src_insts = ninst, lru->kind = kind, lru->stamp = ++g_fs_var_clock;
    return lru;
}

// Polygon stipple textures (prim_aa.h stipple_texels), R8 twiddled in a system BO, one per pattern for the driver's life
struct StippleTex {
    uint32_t pattern[32];
    P::TexBinding tb;
};
gpu::Vec<StippleTex> g_stipple;

const P::TexBinding* stipple_texture(const uint32_t (&pattern)[32]) {
    for (const StippleTex& s : g_stipple)
        if (!__builtin_memcmp(s.pattern, pattern, sizeof(pattern))) return &s.tb;
    StippleTex s{};
    __builtin_memcpy(s.pattern, pattern, sizeof(pattern));
    P::Texture& t = s.tb.tex;
    t.fmt = abi::PipeFmt::kR8Unorm, t.target = abi::PipeTexTarget::k2D, t.driver_layout = true;
    t.width = t.height = 32u, t.depth = 1u, t.levels = 1u, t.layers = 1u;
    s.tb.samp.min = s.tb.samp.mag = abi::PipeFilter::kNearest;
    s.tb.samp.mip = abi::PipeMipFilter::kNone;
    s.tb.samp.wrap[0] = s.tb.samp.wrap[1] = abi::PipeWrap::kRepeat;
    uint64_t off = 0;
    uint8_t* cpu = nullptr;
    if (!pvr::rogue::rt::sys_take(twiddled_size(t), off, cpu)) return nullptr;
    t.mem.vram = reinterpret_cast<uintptr_t>(cpu), t.mem.size = twiddled_size(t);
    uint8_t texels[32 * 32];
    gpu::core::util::stipple_texels(pattern, texels);
    if (!tw_copy(t, 0u, 0u, 0u, 0u, 32u, 32u, texels, true) || !g_stipple.push(s)) {
        pvr::rogue::rt::sys_give(off);
        return nullptr;
    }
    return &g_stipple[g_stipple.size() - 1].tb;
}

// Blending, colour mask and logic op of colour target t in format fmt; the reason when the program cannot do them
const char* frag_blend(const P::State& st, uint32_t t, pvr::rogue::RtFmt fmt, pvr::rogue::usc::FragBlend& fb) {
    const P::Blend& b = st.blend[t];
    const pvr::rogue::RtFormat rf = pvr::rogue::rt_format(fmt);
    // GL 4.6 17.3.9: no logic op on float and sRGB targets, blending stays disabled
    const bool no_logic = rf.is_float || rf.gamma;
    // the logic op works on the program's U8 output, exact for 8-bit channels only, or on the packed integer words
    if (b.logic && !no_logic && !rf.logic_ok) return "logic op on a target with channels other than 8 bits";
    fb = {};
    fb.color_mask = b.color_mask & 0xfu;
    if (b.logic) {
        if (!no_logic) fb.logic = true, fb.logic_op = static_cast<uint8_t>(b.logic_op);
    } else if (b.enable && rf.src != pvr::rogue::RtSrc::kInt) { // no blending of integer targets (GL 4.6 17.3.6)
        const auto factor_ok = [](abi::PipeBlendFactor f) {
            return static_cast<uint32_t>(f) <= static_cast<uint32_t>(abi::PipeBlendFactor::kOneMinusSrc1Alpha);
        };
        // the second colour blends into target 0 alone (one dual-source draw buffer)
        if ((b.dual_source() && (t != 0u || st.ncolor != 1u)) || !factor_ok(b.src_rgb) || !factor_ok(b.dst_rgb) ||
            !factor_ok(b.src_a) || !factor_ok(b.dst_a) ||
            static_cast<uint32_t>(b.eq_rgb) > static_cast<uint32_t>(abi::PipeBlendEq::kMax) ||
            static_cast<uint32_t>(b.eq_a) > static_cast<uint32_t>(abi::PipeBlendEq::kMax))
            return "blending or colour mask";
        fb.enable = true;
        fb.src_rgb = static_cast<uint8_t>(b.src_rgb), fb.dst_rgb = static_cast<uint8_t>(b.dst_rgb);
        fb.eq_rgb = static_cast<uint8_t>(b.eq_rgb);
        fb.src_a = static_cast<uint8_t>(b.src_a), fb.dst_a = static_cast<uint8_t>(b.dst_a), fb.eq_a = static_cast<uint8_t>(b.eq_a);
        // fixed point targets take the constant colour clamped to [0, 1] (GL 4.6 section 17.3.6.1)
        for (uint32_t k = 0; k < 4u; ++k)
            fb.color[k] = !rf.norm ? st.blend_color[k] : st.blend_color[k] > 0.0f ? (st.blend_color[k] < 1.0f ? st.blend_color[k] : 1.0f) : 0.0f;
    }
    return nullptr;
}

Result hook_raster(fb::FbDev* self, const P::State& st_in, const P::Draw& d) {
    auto decline = [&](const char* why) {
        self->pipe_reason = why;
        return Result::kDeclined;
    };
    if (!pvr::rogue::raster::ready()) return decline("raster runtime not ready");
    if (!st_in.fs_ir || !st_in.vs || !st_in.fs) return decline("no shader stages");
    // Points, lines and polygon modes become triangles; smooth ones weight the alpha by their coverage
    const uint8_t kinds = gpu::sw::batch_kinds(st_in, d);
    const bool line_aa = (kinds & gpu::sw::kBatchLines) && (st_in.rs.flags & abi::kPipeRsLineSmooth);
    const bool point_aa = (kinds & gpu::sw::kBatchPoints) && (st_in.rs.flags & abi::kPipeRsPointSmooth);
    if (line_aa && point_aa) return decline("smooth lines and points in one draw");
    // GL stipples filled polygons only: with line or point modes they would need draws of their own
    const bool stipple = (kinds & gpu::sw::kBatchTris) && (st_in.rs.flags & abi::kPipeRsPolyStipple);
    if (stipple && kinds != gpu::sw::kBatchTris) return decline("polygon stipple with line or point polygon modes");
    const FsVariant* var = nullptr;
    if (line_aa || point_aa || stipple) {
        var = fs_variant(*st_in.fs_ir, line_aa ? FsKind::kLineAa : point_aa ? FsKind::kPointAa : FsKind::kStipple);
        if (!var) return decline(stipple ? "polygon stipple fragment shader" : "smooth primitive fragment shader");
    }
    static P::State st_var;
    if (var) st_var = st_in, st_var.fs = var->sw, st_var.fs_ir = &var->ir;
    if (stipple) {
        const P::TexBinding* tb = stipple_texture(st_in.rs.poly_stipple);
        if (!tb) return decline("polygon stipple texture");
        st_var.tex[1][var->unit] = *tb;
    }
    const P::State& st = var ? st_var : st_in;
    if (st.ncolor == 0u || st.ncolor > pvr::rogue::usc::kMaxColorTargets)
        return decline("multiple render targets");
    const P::Surface& s = st.color[0];
    uint64_t gva = 0;
    pvr::rogue::RtFmt fmt{};
    if (!draw_target_va(s, gva, fmt)) return decline("target layout or format");
    uint64_t extra_gvas[pvr::rogue::usc::kMaxColorTargets - 1u]{};
    pvr::rogue::RtFmt extra_fmts[pvr::rogue::usc::kMaxColorTargets - 1u]{};
    for (uint32_t t = 1u; t < st.ncolor; ++t) {
        const P::Surface& es = st.color[t];
        if (es.width != s.width || es.height != s.height)
            return decline("MRT target size mismatch");
        if (!draw_target_va(es, extra_gvas[t - 1u], extra_fmts[t - 1u])) return decline("MRT target layout or format");
    }
    FragBlends fb{};
    for (uint32_t t = 0; t < st.ncolor; ++t)
        if (const char* why = frag_blend(st, t, t ? extra_fmts[t - 1u] : fmt, fb[t])) return decline(why);
    if (st.ds.bounds) return decline("depth bounds");
    if (st.stencil.valid()) return decline("separate stencil target");
    pvr::rogue::raster::Target tgt{gva, s.width, s.height, s.pitch, fmt};
    tgt.num_targets = st.ncolor;
    for (uint32_t t = 1u; t < st.ncolor; ++t) {
        tgt.extra_targets[t - 1u].gpu_va = extra_gvas[t - 1u];
        tgt.extra_targets[t - 1u].pitch = st.color[t].pitch;
        tgt.extra_targets[t - 1u].fmt = extra_fmts[t - 1u];
    }
    {
        pvr::rogue::usc::FragOut outs[pvr::rogue::usc::kMaxColorTargets];
        if (!pvr::rogue::raster::target_outputs(tgt, outs)) return decline("colour targets beyond the output registers");
        for (uint32_t t = 0; t < st.ncolor; ++t) fb[t].out = outs[t];
    }
    if ((st.rs.flags & abi::kPipeRsOffsetFill) && !(kinds & (gpu::sw::kBatchLines | gpu::sw::kBatchPoints)) &&
        (st.rs.offset_factor != 0.0f || st.rs.offset_units != 0.0f)) {
        tgt.depth_bias_en = true;
        tgt.depth_bias_factor = st.rs.offset_factor;
        tgt.depth_bias_units = st.rs.offset_units;
        tgt.depth_bias_clamp = st.rs.offset_clamp;
    }
    if (st.count_samples && g_active_ocq) {
        tgt.vis_test = true;
        tgt.vis_bool = false;
        tgt.vis_reg = g_active_ocq->slot;
    }
    if (st.ds.depth_test || st.ds.stencil) {
        uint64_t zgva = 0, zbytes = 0;
        pvr::rogue::raster::DepthFormat zfmt = pvr::rogue::raster::DepthFormat::kNone;
        if (!depth_surface_va(st.zs, zgva, zbytes, zfmt)) return decline("depth target layout or format");
        if (st.zs.width != s.width || st.zs.height != s.height) return decline("depth target size");
        if (st.ds.stencil && st.zs.fmt != abi::PipeFmt::kZ24UnormS8Uint)
            return decline("stencil target format");
        tgt.depth_va = zgva;
        tgt.depth_width = st.zs.width;
        tgt.depth_height = st.zs.height;
        tgt.depth_pitch = st.zs.pitch;
        tgt.depth_fmt = zfmt;
        tgt.depth_test = st.ds.depth_test;
        tgt.depth_write = st.ds.depth_write;
        tgt.depth_func = static_cast<uint8_t>(st.ds.depth_func);
        if (st.ds.stencil) {
            const auto& f = st.ds.front;
            const auto& bk = st.ds.back;
            tgt.stencil_test = true;
            tgt.stencil_func = static_cast<uint8_t>(f.func);
            tgt.stencil_fail = static_cast<uint8_t>(f.fail);
            tgt.stencil_zfail = static_cast<uint8_t>(f.zfail);
            tgt.stencil_zpass = static_cast<uint8_t>(f.zpass);
            tgt.stencil_ref = f.ref;
            tgt.stencil_mask = f.mask;
            tgt.stencil_wmask = f.writemask;
            if (f.func != bk.func || f.fail != bk.fail || f.zfail != bk.zfail ||
                f.zpass != bk.zpass || f.mask != bk.mask || f.writemask != bk.writemask ||
                f.ref != bk.ref) {
                tgt.two_sided_stencil = true;
                tgt.back_stencil_func = static_cast<uint8_t>(bk.func);
                tgt.back_stencil_fail = static_cast<uint8_t>(bk.fail);
                tgt.back_stencil_zfail = static_cast<uint8_t>(bk.zfail);
                tgt.back_stencil_zpass = static_cast<uint8_t>(bk.zpass);
                tgt.back_stencil_ref = bk.ref;
                tgt.back_stencil_mask = bk.mask;
                tgt.back_stencil_wmask = bk.writemask;
            }
        }
    }
    if (st.ms.min_shading > 0.0f) return decline("multisampling or min shading");
    const uint32_t nin = static_cast<uint32_t>(st.fs_ir->inputs.size());
    if (nin > gpu::sw::kMaxRasterInputs) return decline("fragment shader inputs");
    for (const auto& io : st.fs_ir->inputs) {
        if (io.sem != gpu::shader::Sem::kGeneric && io.sem != gpu::shader::Sem::kColor &&
            io.sem != gpu::shader::Sem::kTexCoord && io.sem != gpu::shader::Sem::kFog &&
            io.sem != gpu::shader::Sem::kFragCoord && io.sem != gpu::shader::Sem::kPointCoord &&
            io.sem != gpu::shader::Sem::kFrontFace)
            return decline("fragment shader inputs");
    }
    pvr::rogue::raster::TextureState tstates[pvr::rogue::usc::kMaxTextureUnits]{};
    if (st.fs_ir->samplers.size() > pvr::rogue::usc::kMaxTextureUnits)
        return decline("multiple fragment samplers");
    for (const auto& smp : st.fs_ir->samplers) {
        if ((smp.target != gpu::shader::TexTarget::k1D && smp.target != gpu::shader::TexTarget::k2D &&
             smp.target != gpu::shader::TexTarget::kRect && smp.target != gpu::shader::TexTarget::k1DArray &&
             smp.target != gpu::shader::TexTarget::k2DArray && smp.target != gpu::shader::TexTarget::k3D &&
             smp.target != gpu::shader::TexTarget::kCube) ||
            smp.ret != gpu::shader::TexRet::kFloat)
            return decline("fragment sampler target or return type");
        if (smp.unit >= pvr::rogue::usc::kMaxTextureUnits || smp.unit >= P::kMaxUnits)
            return decline("fragment sampler unit");
        const char* why = nullptr;
        if (!make_texture_state(st.tex[1][smp.unit], tstates[smp.unit], why))
            return decline(why);
    }
    static gpu::sw::RasterBatch batch{};
    batch.input = 0u;
    batch.ninputs = nin;
    batch.limit = pvr::rogue::raster::kMaxVertices;
    batch.prims = true;
    // the card's grid: 4 subpixel bits with simple_internal_parameter_format (Mesa pvr_physical_device.c:628-629,
    // bxe-4-32.h:42)
    batch.subpixel_bits = kSubpixelBits;
    if (!gpu::sw::prepare_triangles(st, d, batch, true)) return decline("vertex or primitive setup");
    if (batch.vertices.empty()) return Result::kSubmitted;
    if (batch.clip.w == 0u || batch.clip.h == 0u ||
        batch.clip.x > s.width || batch.clip.w > s.width - batch.clip.x ||
        batch.clip.y > s.height || batch.clip.h > s.height - batch.clip.y)
        return decline("scissor or clipping");
    // Rogue's sampling registers are zeroed (pixel-center at integer coords),
    // so shift OpenGL pixel-corner window coords by (-0.5, -0.5) locally here.
    for (auto& v : batch.vertices) {
        v.x -= 0.5f;
        v.y -= 0.5f;
    }
    // Rasterize only the tile range any generated vertex can touch; the
    // per-pixel shader still preserves uncovered pixels in that range.
    float min_x = batch.vertices[0].x, max_x = min_x;
    float min_y = batch.vertices[0].y, max_y = min_y;
    for (const auto& v : batch.vertices) {
        if (v.x < min_x) min_x = v.x;
        if (v.x > max_x) max_x = v.x;
        if (v.y < min_y) min_y = v.y;
        if (v.y > max_y) max_y = v.y;
    }
    const int32_t clip_x0 = static_cast<int32_t>(batch.clip.x);
    const int32_t clip_y0 = static_cast<int32_t>(batch.clip.y);
    const int32_t clip_x1 = clip_x0 + static_cast<int32_t>(batch.clip.w);
    const int32_t clip_y1 = clip_y0 + static_cast<int32_t>(batch.clip.h);
    const float lim_x0 = static_cast<float>(clip_x0 - 2);
    const float lim_x1 = static_cast<float>(clip_x1 + 2);
    const float lim_y0 = static_cast<float>(clip_y0 - 2);
    const float lim_y1 = static_cast<float>(clip_y1 + 2);
    min_x = min_x < lim_x0 ? lim_x0 : (min_x > lim_x1 ? lim_x1 : min_x);
    max_x = max_x < lim_x0 ? lim_x0 : (max_x > lim_x1 ? lim_x1 : max_x);
    min_y = min_y < lim_y0 ? lim_y0 : (min_y > lim_y1 ? lim_y1 : min_y);
    max_y = max_y < lim_y0 ? lim_y0 : (max_y > lim_y1 ? lim_y1 : max_y);
    int32_t bx0 = gpu::fmath::ifloor(min_x) - 2;
    int32_t bx1 = gpu::fmath::ifloor(max_x) + 4;
    int32_t by0 = gpu::fmath::ifloor(min_y) - 2;
    int32_t by1 = gpu::fmath::ifloor(max_y) + 4;
    if (bx0 < clip_x0) bx0 = clip_x0;
    if (bx1 > clip_x1) bx1 = clip_x1;
    if (by0 < clip_y0) by0 = clip_y0;
    if (by1 > clip_y1) by1 = clip_y1;
    if (bx0 >= bx1 || by0 >= by1) return Result::kSubmitted;
    tgt.clip_x = static_cast<uint32_t>(bx0);
    tgt.clip_y = static_cast<uint32_t>(by0);
    tgt.clip_w = static_cast<uint32_t>(bx1 - bx0);
    tgt.clip_h = static_cast<uint32_t>(by1 - by0);
    const uint32_t nverts = static_cast<uint32_t>(batch.vertices.size());
    if ((nverts % 3u) != 0u) return decline("vertex batch size");
    const float* extra = nin > 1u ? batch.extra.data() : nullptr;
    if (nin > 1u && (!extra || batch.extra.size() != size_t(nverts) * (nin - 1u) * 4u))
        return decline("varying or vertex range");
    if (!draw_vertices_supported(batch.vertices.data(), nverts, extra, nin)) return decline("varying or vertex range");
    pvr::rogue::usc::FragConsts consts{};
    for (uint32_t b = 0; b < pvr::rogue::usc::FragConsts::kMaxBufs && b < P::kMaxCbufs; ++b) {
        const P::CBuf& cb = st.cb[1][b];
        if (cb.cpu && cb.bytes) {
            consts.data[b] = cb.cpu;
            consts.bytes[b] = cb.bytes;
        }
    }
    static uint32_t line_consts[gpu::core::util::kLineAaVec4s * 4u];
    if (line_aa) {
        if (var->cb >= pvr::rogue::usc::FragConsts::kMaxBufs) return decline("smooth line constants");
        gpu::core::util::line_aa_params(st.vp.w, st.vp.h, st.rs.line_width, st.rs.flags & abi::kPipeRsLineStipple,
                                        st.rs.line_factor, st.rs.line_pattern, line_consts);
        consts.data[var->cb] = reinterpret_cast<const uint8_t*>(line_consts);
        consts.bytes[var->cb] = sizeof(line_consts);
    }
    uint32_t np_mask = 0;
    for (uint32_t i = 0; i < batch.ninputs && i < gpu::sw::kMaxRasterInputs; ++i)
        if (batch.inputs[i].np) np_mask |= 1u << i;
    const char* frag_why = nullptr;
    const pvr::rogue::usc::FragProgram* const frag =
        get_or_compile_frag(*st.fs_ir, batch.perspective, np_mask, fb, consts, frag_why);
    if (!frag) return decline(frag_why ? frag_why : "fragment shader");
    if (frag->input_count != nin) return decline("fragment shader inputs");
    for (uint32_t i = 0; i < pvr::rogue::usc::kMaxTextureUnits; ++i)
        tgt.tex[i] = tstates[i];
    // Batches above the geometry buffer run as consecutive passes of whole triangles
    constexpr uint32_t kChunk = pvr::rogue::raster::kMaxVertices - pvr::rogue::raster::kMaxVertices % 3u;
    const size_t stride = nin > 1u ? size_t(nin - 1u) * 4u : 0u;
    for (uint32_t first = 0; first < nverts; first += kChunk) {
        const uint32_t n = nverts - first < kChunk ? nverts - first : kChunk;
        if (!pvr::rogue::raster::submit(tgt, *frag, batch.vertices.data() + first, n,
                                        extra ? extra + size_t(first) * stride : nullptr)) {
            self->pipe_reason = "raster submit failed";
            return Result::kFailed;
        }
    }
    return Result::kSubmitted;
}

Result hook_clear(fb::FbDev* self, const P::State& st, const P::Clear& c) {
    auto decline = [&](const char* why) {
        self->pipe_reason = why;
        return Result::kDeclined;
    };
    const uint32_t bits = c.mask & ~abi::kPipeClearNoMasks;
    if (!(bits & (abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil)))
        return decline("non-colour clear");
    if (bits & ~(abi::kPipeClearColor | abi::kPipeClearDepth | abi::kPipeClearStencil))
        return decline("depth/stencil clear bits");
    const bool nomask = (c.mask & abi::kPipeClearNoMasks) != 0u;
    if (bits & abi::kPipeClearColor) {
        if (!pvr::rogue::rt::ready()) return decline("runtime not ready");
        if (st.ncolor != 1u) return decline("multiple render targets");
        if (!clear_surface_supported(st, st.color[0])) return decline("clear target layout or format");
    }
    // Validate a depth/stencil clear before any side effects.
    pvr::rogue::raster::DepthFormat zfmt = pvr::rogue::raster::DepthFormat::kNone;
    const P::Surface* zs = nullptr;
    uint64_t zgva = 0;
    uint32_t clipx = 0, clipy = 0, clipw = 0, cliph = 0;
    const bool cd = (bits & abi::kPipeClearDepth) && (nomask || st.ds.depth_write);
    const uint8_t smask = (bits & abi::kPipeClearStencil)
                              ? (nomask ? 0xff : st.ds.front.writemask)
                              : 0;
    if ((bits & abi::kPipeClearDepth) || smask) {
        if (st.stencil.valid()) return decline("separate stencil target");
        const P::Surface& z = st.zs;
        if (!z.valid() || z.samples != 1u || z.tiling || z.driver_zs) return decline("depth clear target");
        if (z.layers != 1u) return decline("depth clear target");
        uint32_t bpp = 0;
        if (z.fmt == abi::PipeFmt::kZ24UnormS8Uint) zfmt = pvr::rogue::raster::DepthFormat::kZ24Unorm, bpp = 4u;
        else if (z.fmt == abi::PipeFmt::kZ32Float) zfmt = pvr::rogue::raster::DepthFormat::kZ32Float, bpp = 4u;
        else if (z.fmt == abi::PipeFmt::kZ16Unorm) zfmt = pvr::rogue::raster::DepthFormat::kZ16Unorm, bpp = 2u;
        else return decline("depth clear format");
        if (smask != 0 && z.fmt != abi::PipeFmt::kZ24UnormS8Uint) return decline("stencil clear format");
        if (z.width == 0u || z.height == 0u || z.pitch < z.width * bpp || (z.pitch % bpp) != 0u)
            return decline("depth clear layout");
        const uint64_t bytes = uint64_t{z.pitch} * z.height;
        if (z.mem.vram == 0u || z.mem.size < bytes || !pvr::rogue::rt::host_to_gpu(z.mem.vram, bytes, zgva))
            return decline("depth clear mapping");
        uint32_t x0 = 0, y0 = 0, x1 = z.width, y1 = z.height;
        if (st.scissor_en) {
            const uint32_t sx0 = st.scissor.x, sy0 = st.scissor.y;
            const uint32_t sx1 = sx0 + st.scissor.w, sy1 = sy0 + st.scissor.h;
            if (sx0 > x0) x0 = sx0;
            if (sy0 > y0) y0 = sy0;
            if (sx1 < x1) x1 = sx1;
            if (sy1 < y1) y1 = sy1;
        }
        if (x0 >= x1 || y0 >= y1) {
            zs = nullptr; // nothing to clear; handled
        } else {
            clipx = x0; clipy = y0; clipw = x1 - x0; cliph = y1 - y0;
            zs = &z;
        }
    }
    const bool want_color = (bits & abi::kPipeClearColor) != 0u;
    const bool want_depth = cd && zs != nullptr;
    if (!want_color && !want_depth && smask == 0u) return Result::kSubmitted;

    // Prefer one full-screen hardware raster draw for the colour and depth
    // clear (the TQ_3D colour clear stays as a fallback).
    const P::Surface& cs = st.color[0];
    bool gpu_clear = kEnableGpuClear && pvr::rogue::raster::ready() && st.ncolor == 1u &&
                     smask == 0u && clear_surface_supported(st, cs) &&
                     cs.width <= 4096u && cs.height <= 4096u;
    if (want_depth && smask == 0u) {
        const P::Surface& z = *zs;
        const uint32_t dbpp = zfmt == pvr::rogue::raster::DepthFormat::kZ16Unorm ? 2u : 4u;
        if (z.width != cs.width || z.height != cs.height ||
            (z.width & 15u) != 0u || (z.height & 15u) != 0u ||
            z.pitch != z.width * dbpp || (zgva & 15u) != 0u || (zgva >> 40) != 0u)
            gpu_clear = false;
    }
    if (gpu_clear) {
        uint64_t cgva = 0;
        const uint64_t cbytes = uint64_t{cs.pitch} * cs.height;
        if (!pvr::rogue::rt::host_to_gpu(cs.mem.vram, cbytes, cgva)) return decline("clear target mapping");
        pvr::rogue::RtFmt cfmt{};
        if (!rt_fmt_of(cs.fmt, cfmt) || !pvr::rogue::target_layout_ok(cfmt, cs.width, cs.pitch, cgva))
            return decline("clear target layout or format");
        pvr::rogue::raster::Target tgt{cgva, cs.width, cs.height, cs.pitch, cfmt};
        // one program per colour mask and output format; depth and stencil alone write no colour
        const uint8_t cmask = !want_color ? 0u : nomask ? 0xfu : static_cast<uint8_t>(st.blend[0].color_mask & 0xfu);
        const pvr::rogue::usc::FragProgram* cp = clear_program(cmask, pvr::rogue::raster::target_output(tgt, 0u, 0u), int_clear_bits(cs.fmt, cfmt, c.color_bits).v);
        if (!cp) return decline("clear shader");
        const pvr::rogue::usc::FragProgram& frag = *cp;
        if (want_depth) {
            const P::Surface& z = *zs;
            const float d = close_f(c.depth, c.depth)
                ? (c.depth < 0.0f ? 0.0f : c.depth > 1.0f ? 1.0f : c.depth) : 0.0f;
            tgt.depth_va = zgva;
            tgt.depth_width = z.width;
            tgt.depth_height = z.height;
            tgt.depth_pitch = z.pitch;
            tgt.depth_fmt = zfmt;
            tgt.depth_test = true;
            tgt.depth_write = true;
            tgt.depth_func = 7u; // ALWAYS: overwrite depth, preserving packed stencil
            tgt.clip_x = clipx;
            tgt.clip_y = clipy;
            tgt.clip_w = clipw;
            tgt.clip_h = cliph;
            gpu::sw::RasterVertex qv[6]{};
            const float qp[6][2] = {{0.0f, 0.0f}, {float(tgt.width), 0.0f},
                                    {float(tgt.width), float(tgt.height)},
                                    {float(tgt.width), float(tgt.height)},
                                    {0.0f, float(tgt.height)}, {0.0f, 0.0f}};
            const float col[4] = {want_color ? c.color[0] : 0.0f,
                                  want_color ? c.color[1] : 0.0f,
                                  want_color ? c.color[2] : 0.0f,
                                  want_color ? c.color[3] : 1.0f};
            for (uint32_t i = 0; i < 6u; ++i) {
                qv[i].x = qp[i][0];
                qv[i].y = qp[i][1];
                qv[i].z = d;
                qv[i].inv_w = 1.0f;
                for (uint32_t k = 0; k < 4u; ++k) qv[i].value[k] = col[k];
            }
            if (!pvr::rogue::raster::submit(tgt, frag, qv, 6u)) {
                self->pipe_reason = "raster clear failed";
                return Result::kFailed;
            }
            return Result::kSubmitted;
        }
        gpu::sw::RasterVertex qv[6]{};
        const float qp[6][2] = {{0.0f, 0.0f}, {float(tgt.width), 0.0f},
                                {float(tgt.width), float(tgt.height)},
                                {float(tgt.width), float(tgt.height)},
                                {0.0f, float(tgt.height)}, {0.0f, 0.0f}};
        for (uint32_t i = 0; i < 6u; ++i) {
            qv[i].x = qp[i][0];
            qv[i].y = qp[i][1];
            qv[i].z = 0.5f;
            qv[i].inv_w = 1.0f;
            for (uint32_t k = 0; k < 4u; ++k) qv[i].value[k] = c.color[k];
        }
        if (!pvr::rogue::raster::submit(tgt, frag, qv, 6u)) {
            self->pipe_reason = "raster clear failed";
            return Result::kFailed;
        }
        return Result::kSubmitted;
    }

    if (want_color) {
        uint8_t px[16]{};
        if (cs.fmt != abi::PipeFmt::kB8G8R8A8Unorm && cs.fmt != abi::PipeFmt::kR8G8B8A8Unorm)
            return decline("clear target layout or format");
        if (!gpu::sw::sw_pack_clear(cs.fmt, c, px)) return decline("clear format pack");
        uint32_t word = 0;
        __builtin_memcpy(&word, px, sizeof(word));
        const uint64_t bytes = uint64_t{cs.pitch} * cs.height;
        uint64_t gva = 0;
        if (!pvr::rogue::rt::host_to_gpu(cs.mem.vram, bytes, gva)) return decline("clear target mapping");
        if (!pvr::rogue::rt::submit_clear_rgba8(gva, cs.width, cs.height, cs.pitch, word)) {
            self->pipe_reason = "TQ_3D clear failed";
            return Result::kFailed;
        }
    }
    if (zs && (want_depth || smask)) {
        const P::Surface& z = *zs;
        const float d = close_f(c.depth, c.depth) ? (c.depth < 0.0f ? 0.0f : c.depth > 1.0f ? 1.0f : c.depth) : 0.0f;
        uint8_t* const base = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(z.mem.vram));
        const uint32_t bpp = zfmt == pvr::rogue::raster::DepthFormat::kZ16Unorm ? 2u : 4u;
        uint32_t bits24 = 0;
        if (zfmt == pvr::rogue::raster::DepthFormat::kZ24Unorm || zfmt == pvr::rogue::raster::DepthFormat::kZ32Float) {
            const float dc = d <= 0.0f ? 0.0f : d >= 1.0f ? 1.0f : d;
            if (zfmt == pvr::rogue::raster::DepthFormat::kZ24Unorm)
                bits24 = static_cast<uint32_t>(static_cast<double>(dc) * 16777215.0 + 0.5) & 0xffffffu;
            else {
                volatile float fd = dc;
                (void)fd;
                __builtin_memcpy(&bits24, &dc, 4u);
            }
        }
        uint16_t bits16 = 0;
        if (zfmt == pvr::rogue::raster::DepthFormat::kZ16Unorm) {
            const float dc = d <= 0.0f ? 0.0f : d >= 1.0f ? 1.0f : d;
            bits16 = static_cast<uint16_t>(static_cast<uint32_t>(dc * 65535.0f + 0.5f));
        }
        for (uint32_t y = clipy; y < clipy + cliph; ++y) {
            uint8_t* row = base + uint64_t{y} * z.pitch + uint64_t{clipx} * bpp;
            if (zfmt == pvr::rogue::raster::DepthFormat::kZ16Unorm) {
                for (uint32_t x = 0; x < clipw; ++x)
                    __builtin_memcpy(row + x * 2u, &bits16, 2u);
            } else if (zfmt == pvr::rogue::raster::DepthFormat::kZ24Unorm) {
                for (uint32_t x = 0; x < clipw; ++x) {
                    uint32_t w = 0;
                    __builtin_memcpy(&w, row + x * 4u, 4u);
                    w = pvr::rogue::z24s8_clear_word(w, cd, bits24, c.stencil, smask);
                    __builtin_memcpy(row + x * 4u, &w, 4u);
                }
            } else {
                for (uint32_t x = 0; x < clipw; ++x)
                    __builtin_memcpy(row + x * 4u, &bits24, 4u);
            }
        }
        uint32_t wfirst = 0;
        if (clipw && cliph && zfmt == pvr::rogue::raster::DepthFormat::kZ24Unorm)
            __builtin_memcpy(&wfirst, base + uint64_t{clipy} * z.pitch + uint64_t{clipx} * 4u, 4u);
        const uint64_t bytes = uint64_t{z.pitch} * z.height;
        uint64_t gva = 0;
        if (!pvr::rogue::rt::host_to_gpu(z.mem.vram, bytes, gva) ||
            !pvr::rogue::rt::flush_gpu_range(gva, bytes)) {
            self->pipe_reason = "depth clear flush failed";
            return Result::kFailed;
        }
    }
    return Result::kSubmitted;
}

// Blit source: the level and layer of src as a single-level 2D texture. Linear surfaces start at that image, the
// twiddled layout (pitch 0) is the whole texture, viewed at the level and layer.
bool blit_source(const P::Surface& src, abi::PipeFilter filter, P::TexBinding& tb) {
    tb = {};
    P::Texture& t = tb.tex;
    t.mem = src.mem, t.fmt = src.fmt, t.samples = src.samples, t.tiling = src.tiling, t.driver_zs = src.driver_zs;
    if (src.pitch || src.tiling || src.driver_zs) {
        t.width = src.width, t.height = src.height, t.pitch = src.pitch;
    } else {
        if (src.target == abi::PipeTexTarget::k3D || src.layers != 1u) return false;
        t.width = src.tex_width, t.height = src.tex_height, t.depth = src.depth, t.levels = src.levels;
        t.driver_layout = true, t.first_layer = src.layer, t.layers = 1u, t.base_level = t.max_level = src.level;
    }
    tb.samp.min = tb.samp.mag = filter;
    tb.samp.mip = abi::PipeMipFilter::kNone;
    tb.samp.wrap[0] = tb.samp.wrap[1] = abi::PipeWrap::kClampToEdge;
    return true;
}

bool hook_blit(fb::FbDev*, const P::Surface& dst, const P::Rect& dr,
               const P::Surface& src, const P::Rect& sr, abi::PipeFilter filter,
               bool mirror_x, bool mirror_y) {
    if (!pvr::rogue::raster::ready()) return false;
    if (dr.w == 0u || dr.h == 0u || sr.w == 0u || sr.h == 0u) return true;
    // Decline potentially overlapping in-place blits (fall back to CPU).
    if (dst.mem.vram == src.mem.vram) return false;
    uint64_t dst_gva = 0u;
    pvr::rogue::RtFmt dfmt{};
    // the copy program writes the U8 output
    if (!draw_target_va(dst, dst_gva, dfmt) || !rt_u8(dfmt)) return false;

    P::TexBinding tb{};
    if (!blit_source(src, filter, tb)) return false;

    pvr::rogue::raster::TextureState ts{};
    const char* why = nullptr;
    if (!make_texture_state(tb, ts, why)) return false;

    static pvr::rogue::usc::FragProgram blit_frag{};
    static bool blit_compiled = false;
    if (!blit_compiled) blit_compiled = build_copy_program(blit_frag);
    if (!blit_compiled) return false;

    const float dx0 = static_cast<float>(dr.x) - 0.5f;
    const float dy0 = static_cast<float>(dr.y) - 0.5f;
    const float dx1 = static_cast<float>(dr.x + dr.w) - 0.5f;
    const float dy1 = static_cast<float>(dr.y + dr.h) - 0.5f;
    const float inv_sw = 1.0f / static_cast<float>(src.width);
    const float inv_sh = 1.0f / static_cast<float>(src.height);
    float u0 = static_cast<float>(sr.x) * inv_sw;
    float u1 = static_cast<float>(sr.x + sr.w) * inv_sw;
    float v0 = static_cast<float>(sr.y) * inv_sh;
    float v1 = static_cast<float>(sr.y + sr.h) * inv_sh;
    if (mirror_x) { const float t = u0; u0 = u1; u1 = t; }
    if (mirror_y) { const float t = v0; v0 = v1; v1 = t; }

    gpu::sw::RasterVertex qv[6]{};
    const float pos[6][2] = {{dx0, dy0}, {dx1, dy0}, {dx1, dy1},
                             {dx1, dy1}, {dx0, dy1}, {dx0, dy0}};
    const float uv[6][2]  = {{u0, v0}, {u1, v0}, {u1, v1},
                             {u1, v1}, {u0, v1}, {u0, v0}};
    for (uint32_t i = 0; i < 6u; ++i) {
        qv[i].x = pos[i][0];
        qv[i].y = pos[i][1];
        qv[i].z = 0.5f;
        qv[i].inv_w = 1.0f;
        qv[i].value[0] = uv[i][0];
        qv[i].value[1] = uv[i][1];
        qv[i].value[2] = 0.0f;
        qv[i].value[3] = 1.0f;
    }

    pvr::rogue::raster::Target tgt{dst_gva, dst.width, dst.height, dst.pitch, dfmt};
    tgt.clip_x = dr.x;
    tgt.clip_y = dr.y;
    tgt.clip_w = dr.w;
    tgt.clip_h = dr.h;
    tgt.tex[0] = ts;
    return pvr::rogue::raster::submit(tgt, blit_frag, qv, 6u);
}

bool hook_flush(fb::FbDev*, bool) {
    pvr::rogue::rt::wait_idle();
    return true;
}

bool hook_resolve(fb::FbDev*, uintptr_t start, uint64_t bytes) {
    pvr::rogue::rt::wait_idle();
    uint64_t gva = 0;
    if (bytes && pvr::rogue::rt::host_to_gpu(start, bytes, gva))
        (void)pvr::rogue::rt::flush_gpu_range(gva, bytes);
    return true;
}

void hook_discard(fb::FbDev*, uintptr_t start, uint64_t bytes) {
    uint64_t gva = 0;
    if (bytes && pvr::rogue::rt::host_to_gpu(start, bytes, gva))
        (void)pvr::rogue::rt::flush_gpu_range(gva, bytes);
}

void hook_wait_idle(fb::FbDev*) { pvr::rogue::rt::wait_idle(); }
void hook_stop(fb::FbDev*) { pvr::rogue::rt::wait_idle(); }

void hook_caps(fb::FbDev*, abi::PipeCaps& c) {
    const pvr::rogue::RogueDevice* const dev = pvr::rogue::rogue_device();
    const bool has_8k = dev && dev->dev_info && dev->dev_info->has_screen_size8k;
    c.level          = static_cast<uint32_t>(abi::PipeLevel::kSm3);
    c.hw_level       = c.level;
    // no stream output, multisampling or compute until the hardware paths exist (docs/pvr-rogue.md)
    c.features       = abi::kPipeFeatHw |
                       abi::kPipeFeatFlowControl | abi::kPipeFeatInteger | abi::kPipeFeatDualSrc |
                       abi::kPipeFeatNpot | abi::kPipeFeatTex3d |
                       abi::kPipeFeatTexCube | abi::kPipeFeatTexArray |
                       abi::kPipeFeatTexFloat | abi::kPipeFeatTexCompressed |
                       abi::kPipeFeatTexRgtc | abi::kPipeFeatDepthFloat |
                       abi::kPipeFeatSrgb | abi::kPipeFeatShadow | abi::kPipeFeatTexOffset | abi::kPipeFeatIndepBlend;
    c.features2      = abi::kPipeFeat2TexBptc | abi::kPipeFeat2TexEtc2 | abi::kPipeFeat2SrgbRender;
    c.features2 |= abi::kPipeFeat2Tex3dTarget;
    c.max_tex_size   = has_8k ? 8192u : 4096u;
    c.max_tex3d_size = 2048u;
    c.max_cube_size  = has_8k ? 8192u : 4096u;
    c.max_layers     = 2048u;
    c.max_fs_units   = pvr::rogue::usc::kMaxTextureUnits;
    c.max_vs_units   = 0u;
    c.max_targets    = pvr::rogue::usc::kMaxColorTargets;
    c.max_attribs    = 16u;
    c.max_varyings   = 16u;
    c.max_cbuf_vec4s = 256u;
    c.max_temps      = 32u;
    c.max_aniso      = 16u;
    c.max_point_size = 0x42800000u; // 64.0f
    c.max_line_width = 0x41800000u; // 16.0f
    // the frontend clips against all eight; the hardware has eight user planes too (PPP OUTPUT_SEL
    // cullplane0..7, Mesa PVR_MAX_USER_PLANES)
    c.max_clip_distances = 8u;
    c.samples_bits   = 32u;
    c.sample_counts  = 1u;
}

uint32_t hook_fmt_caps(fb::FbDev*, abi::PipeFmt fmt) {
    switch (fmt) {
    case abi::PipeFmt::kX8B8G8R8Unorm: // sampled only (make_texture_state)
        return abi::kFmtCapFilter | abi::kFmtCapTexture;
    case abi::PipeFmt::kB8G8R8A8Unorm:
    case abi::PipeFmt::kR8G8B8A8Unorm:
    case abi::PipeFmt::kB5G6R5Unorm: // rt_fmt_of: PBE packed from the U8 output
    case abi::PipeFmt::kB4G4R4A4Unorm:
    case abi::PipeFmt::kB5G5R5A1Unorm:
    case abi::PipeFmt::kR8Unorm:
    case abi::PipeFmt::kR8G8Unorm:
    case abi::PipeFmt::kB8G8R8A8Srgb: // F16 output, PBE gamma
    case abi::PipeFmt::kR8G8B8A8Srgb:
    case abi::PipeFmt::kR16Float:
    case abi::PipeFmt::kR16G16Float:
    case abi::PipeFmt::kR16G16B16A16Float:
    case abi::PipeFmt::kR10G10B10A2Unorm:
    case abi::PipeFmt::kR32Float: // raw F32 output
        return abi::kFmtCapRender | abi::kFmtCapBlend | abi::kFmtCapFilter | abi::kFmtCapTexture;
    case abi::PipeFmt::kR16Unorm:
    case abi::PipeFmt::kR16G16Unorm:
    case abi::PipeFmt::kR32G32Float:
    case abi::PipeFmt::kR9G9B9E5Float:
    case abi::PipeFmt::kR11G11B10Float:
    case abi::PipeFmt::kR16G16B16A16Unorm:
    case abi::PipeFmt::kR32G32B32A32Float:
    case abi::PipeFmt::kBc1Unorm:
    case abi::PipeFmt::kBc1Srgb:
    case abi::PipeFmt::kBc2Unorm:
    case abi::PipeFmt::kBc2Srgb:
    case abi::PipeFmt::kBc3Unorm:
    case abi::PipeFmt::kBc3Srgb:
    case abi::PipeFmt::kBc4Unorm:
    case abi::PipeFmt::kBc4Snorm:
    case abi::PipeFmt::kBc5Unorm:
    case abi::PipeFmt::kBc5Snorm:
    case abi::PipeFmt::kBc6hUfloat:
    case abi::PipeFmt::kBc6hSfloat:
    case abi::PipeFmt::kBc7Unorm:
    case abi::PipeFmt::kBc7Srgb:
    case abi::PipeFmt::kEtc2Rgb8Unorm:
    case abi::PipeFmt::kEtc2Rgb8Srgb:
    case abi::PipeFmt::kEtc2Rgb8A1Unorm:
    case abi::PipeFmt::kEtc2Rgb8A1Srgb:
    case abi::PipeFmt::kEtc2Rgba8Unorm:
    case abi::PipeFmt::kEtc2Rgba8Srgb:
    case abi::PipeFmt::kEacR11Unorm:
    case abi::PipeFmt::kEacR11Snorm:
    case abi::PipeFmt::kEacRg11Unorm:
    case abi::PipeFmt::kEacRg11Snorm:
        return abi::kFmtCapFilter | abi::kFmtCapTexture;
    case abi::PipeFmt::kR8Uint: // integer: make_texture_state, not filtered; targets packed by the program
    case abi::PipeFmt::kR8Sint:
    case abi::PipeFmt::kR8G8Uint:
    case abi::PipeFmt::kR8G8Sint:
    case abi::PipeFmt::kR8G8B8A8Uint:
    case abi::PipeFmt::kR8G8B8A8Sint:
    case abi::PipeFmt::kR16Uint:
    case abi::PipeFmt::kR16Sint:
    case abi::PipeFmt::kR16G16Uint:
    case abi::PipeFmt::kR16G16Sint:
    case abi::PipeFmt::kR16G16B16A16Uint:
    case abi::PipeFmt::kR16G16B16A16Sint:
    case abi::PipeFmt::kR32Uint:
    case abi::PipeFmt::kR32Sint:
    case abi::PipeFmt::kR32G32Uint:
    case abi::PipeFmt::kR32G32Sint:
    case abi::PipeFmt::kR32G32B32A32Uint:
    case abi::PipeFmt::kR32G32B32A32Sint:
    case abi::PipeFmt::kR10G10B10A2Uint:
        return abi::kFmtCapRender | abi::kFmtCapTexture;
    case abi::PipeFmt::kZ24UnormS8Uint:
    case abi::PipeFmt::kZ32Float:
    case abi::PipeFmt::kZ16Unorm:
        return abi::kFmtCapRender;
    default:
        return 0u;
    }
}

bool prepare_compute_binding(const P::State& st, const P::Dispatch& d,
                             pvr::rogue::cdm::Binding& bind, uint64_t& indirect_gva,
                             const char*& why) {
    bind = {};
    indirect_gva = 0u;
    if (!pvr::rogue::cdm::ready()) { why = "CDM compute runtime not ready"; return false; }
    if (!st.cs_ir) { why = "no compute shader IR"; return false; }
    for (uint32_t i = 0; i < 8u && i < P::kMaxStorageBufs; ++i) {
        if (st.sbuf[i].size == 0u) continue;
        uint64_t gva = 0u;
        if (!pvr::rogue::rt::host_to_gpu(st.sbuf[i].vram, st.sbuf[i].size, gva)) {
            why = "compute storage buffer mapping";
            return false;
        }
        bind.sbuf_va[i] = gva;
        bind.sbuf_mask |= (1u << i);
    }
    if (d.indirect.size >= 12u) {
        if (!pvr::rogue::rt::host_to_gpu(d.indirect.vram, d.indirect.size, indirect_gva)) {
            why = "compute indirect buffer mapping";
            return false;
        }
    }
    return true;
}

bool hook_dispatch_supported(fb::FbDev* self, const P::State& st, const P::Dispatch& d) {
    pvr::rogue::cdm::Binding bind{};
    uint64_t ind_va = 0u;
    const char* why = nullptr;
    if (!prepare_compute_binding(st, d, bind, ind_va, why)) {
        self->pipe_reason = why;
        return false;
    }
    if (!get_or_compile_compute(*st.cs_ir, why)) {
        self->pipe_reason = why ? why : "compute shader compile";
        return false;
    }
    return true;
}

bool hook_dispatch(fb::FbDev* self, P::State& st, const P::Dispatch& d) {
    pvr::rogue::cdm::Binding bind{};
    uint64_t ind_va = 0u;
    const char* why = nullptr;
    if (!prepare_compute_binding(st, d, bind, ind_va, why)) {
        self->pipe_reason = why;
        return false;
    }
    const pvr::rogue::usc::ComputeProgram* const prog = get_or_compile_compute(*st.cs_ir, why);
    if (!prog) {
        self->pipe_reason = why ? why : "compute shader compile";
        return false;
    }
    if (!pvr::rogue::cdm::dispatch(*prog, bind, d.groups[0], d.groups[1], d.groups[2], ind_va)) {
        self->pipe_reason = "CDM dispatch failed";
        return false;
    }
    return true;
}

bool hook_sys_take(fb::FbDev* self, uint64_t bytes, uint64_t& off, uint8_t*& cpu) {
    if (!self || !self->sys_limit || bytes == 0 || self->sys_used > self->sys_limit) return false;
    if (bytes > self->sys_limit - self->sys_used) return false;
    if (!pvr::rogue::rt::sys_take(bytes, off, cpu)) return false;
    const uint64_t size = pvr::rogue::rt::sys_size_for(off);
    if (!size || size > self->sys_limit - self->sys_used) {
        pvr::rogue::rt::sys_give(off);
        off = 0;
        cpu = nullptr;
        return false;
    }
    self->sys_used += size;
    return true;
}

void hook_sys_give(fb::FbDev* self, uint64_t off) {
    const uint64_t size = pvr::rogue::rt::sys_size_for(off);
    pvr::rogue::rt::sys_give(off);
    if (self && size && self->sys_used >= size) self->sys_used -= size;
}

bool hook_sys_map(fb::FbDev*, const uint64_t* bus, uint32_t count, uint32_t page, uint8_t* cpu, uint64_t& off) {
    return pvr::rogue::rt::sys_map(bus, count, page, cpu, off);
}

void hook_sys_unmap(fb::FbDev*, uint64_t off) { pvr::rogue::rt::sys_unmap(off); }

} // namespace

namespace pvr::rogue {

void pipe_attach(fb::FbDev& display) {
    if (!rt::ready()) return;
    display.pipe_caps          = hook_caps;
    display.pipe_fmt_caps      = hook_fmt_caps;
    display.pipe_raster        = hook_raster;
    display.pipe_raster_clear  = hook_clear;
    display.pipe_raster_flush  = hook_flush;
    display.pipe_blit          = hook_blit;
    display.pipe_resolve_host  = hook_resolve;
    display.pipe_discard_host  = hook_discard;
    display.pipe_compute_host  = true;
    display.pipe_dispatch_supported = hook_dispatch_supported;
    display.pipe_dispatch      = hook_dispatch;
    display.pipe_query_create  = hook_query_create;
    display.pipe_query_destroy = hook_query_destroy;
    display.pipe_query_begin   = hook_query_begin;
    display.pipe_query_end     = hook_query_end;
    display.pipe_query_result  = hook_query_result;
    display.pipe_tex_size      = hook_tex_size;
    display.pipe_tex_write     = hook_tex_write;
    display.pipe_tex_read      = hook_tex_read;
    display.hw_sys_take        = hook_sys_take;
    display.hw_sys_give        = hook_sys_give;
    display.hw_sys_map         = hook_sys_map;
    display.hw_sys_unmap       = hook_sys_unmap;
    display.hw_wait_idle       = hook_wait_idle;
    display.hw_stop            = hook_stop;
    g_screen = {};
    if (display.fb_dma && display.pixels && display.bpp == 32u &&
        display.width && display.height && display.width <= 4096u && display.height <= 4096u &&
        display.pitch >= display.width * 4u && (display.pitch & 7u) == 0u) {
        const uint64_t bytes = uint64_t{display.pitch} * display.height;
        uint64_t off = 0, gva = 0;
        if (bytes <= display.fb_bytes &&
            rt::sys_map_phys(display.fb_dma, bytes,
                             reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(display.pixels)), off, gva)) {
            (void)rt::mmu_sync_cache();
            g_screen.ready = true;
            g_screen.gpu_va = gva;
            g_screen.width = display.width;
            g_screen.height = display.height;
            g_screen.pitch = display.pitch;
        }
    }
    display.pipe_raster_present = kEnableGpuPresent && g_screen.ready ? hook_present : nullptr;
    display.sys_used           = 0;
    display.sys_max_addr       = uint64_t{1} << 40;
    display.sys_reach          = rt::sys_va_size();
    display.hw_3d_accel        = true;
    display.hw_stencil         = true;
    display.hw_depth24         = true;
    display.pipe_tex_sys       = true;
    display.pipe_tex_views     = true;
    display.pipe_2d_pitch      = 16u;
    display.pipe_tex_linear    = true;
    display.hw_info            = "pvr-rogue-raster";
    display.pipe_native_only   = true;
}

} // namespace pvr::rogue
