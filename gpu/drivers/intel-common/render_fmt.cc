// Intel gpu::pipe format mapping: SURFACE_FORMAT codes for textures, render targets and vertex fetch
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "render.h"

#include "core/util/sw_fmt.h"

namespace fb::INTEL_NS {

namespace {

using gpu::pipe::PipeFmt;

// ISL_FORMAT_* (Mesa src/intel/isl/isl.h) values are the hardware SURFACE_FORMAT encodings.
enum : uint16_t {
    kR32G32B32A32Float = 0, kR32G32B32A32Sint = 1, kR32G32B32A32Uint = 2, kR32G32B32Float = 64, kR32G32B32Sint = 65,
    kR32G32B32Uint = 66, kR16G16B16A16Unorm = 128, kR16G16B16A16Snorm = 129, kR16G16B16A16Sint = 130,
    kR16G16B16A16Uint = 131, kR16G16B16A16Float = 132, kR32G32Float = 133, kR32G32Sint = 134, kR32G32Uint = 135, kR16G16B16A16Sscaled = 147,
    kR32G32FloatLd = 151,
    kB8G8R8A8Unorm = 192, kB8G8R8A8Srgb = 193, kR10G10B10A2Unorm = 194, kR10G10B10A2Uint = 196, kR8G8B8A8Unorm = 199, kR8G8B8A8Srgb = 200,
    kR8G8B8A8Snorm = 201, kR8G8B8A8Sint = 202,
    kR8G8B8A8Uint = 203, kR16G16Unorm = 204, kR16G16Snorm = 205, kR16G16Sint = 206, kR16G16Uint = 207,
    kR16G16Float = 208, kR32Sint = 214, kR32Uint = 215, kR11G11B10Float = 211, kR9G9B9E5Float = 237,
    kR32Float = 216, kR24UnormX8Typeless = 217, kR32FloatX8X24Typeless = 136,
    kR8G8B8A8Uscaled = 245, kR16G16Sscaled = 246, kB5G6R5Unorm = 256, kB5G5R5A1Unorm = 258, kB4G4R4A4Unorm = 260,
    kR8G8Unorm = 262, kR8G8Snorm = 263, kR8G8Sint = 264, kR8G8Uint = 265, kR16Unorm = 266, kR16Snorm = 267, kR16Sint = 268,
    kR16Uint = 269, kR16Float = 270, kR8Unorm = 320, kR8Snorm = 321, kR8Sint = 322, kR8Uint = 323,
    kBc1Unorm = 390, kBc2Unorm = 391, kBc3Unorm = 392, kBc1Srgb = 395, kBc2Srgb = 396, kBc3Srgb = 397,
    kBc4Unorm = 393, kBc4Snorm = 409, kBc5Unorm = 394, kBc5Snorm = 410, kBc6hSfloat = 417, kBc7Unorm = 418, kBc7Srgb = 419, kBc6hUfloat = 420,
    kEtc2Rgb8 = 426, kEacR11 = 427, kEacRg11 = 428, kEacSignedR11 = 429, kEacSignedRg11 = 430, kEtc2Srgb8 = 431, kEtc2Rgb8A1 = 448, kEtc2Srgb8A1 = 449,
    kEtc2Rgba8 = 450, kEtc2Srgb8A8 = 451,
    kNoFmt = 0xffff,
};

// Per PipeFmt: sampled / render format, vertex fetch format; render and filter support from Mesa isl_format.c
// (gfx12 columns of the surface format table).
struct FmtMap {
    uint16_t tex, vtx;
    bool render, filter;
};

constexpr FmtMap kMap[] = {
    {kNoFmt, kNoFmt, false, false},                         // kNone
    {kB8G8R8A8Unorm, kB8G8R8A8Unorm, true, true},           // kB8G8R8A8Unorm
    {kR8G8B8A8Unorm, kR8G8B8A8Unorm, true, true},           // kR8G8B8A8Unorm
    {kB5G6R5Unorm, kNoFmt, true, true},                     // kB5G6R5Unorm
    {kB4G4R4A4Unorm, kNoFmt, true, true},                   // kB4G4R4A4Unorm
    {kB5G5R5A1Unorm, kNoFmt, true, true},                   // kB5G5R5A1Unorm
    {kR8Unorm, kR8Unorm, true, true},                       // kR8Unorm
    {kR8G8Unorm, kR8G8Unorm, true, true},                   // kR8G8Unorm
    {kR16G16B16A16Float, kR16G16B16A16Float, true, true},   // kR16G16B16A16Float
    {kR32G32B32A32Float, kR32G32B32A32Float, true, true},   // kR32G32B32A32Float
    {kR32Float, kR32Float, true, true},                     // kR32Float
    {kR16Float, kR16Float, true, true},                     // kR16Float
    {kR10G10B10A2Unorm, kR10G10B10A2Unorm, true, true},     // kR10G10B10A2Unorm
    {kR16Unorm, kNoFmt, false, true},                       // kZ16Unorm (sampled as R16_UNORM)
    {kR24UnormX8Typeless, kNoFmt, false, true},             // kZ24UnormS8Uint (sampled depth bits)
    {kR32Float, kNoFmt, false, true},                       // kZ32Float
    {kBc1Unorm, kNoFmt, false, true},                       // kBc1Unorm
    {kBc2Unorm, kNoFmt, false, true},                       // kBc2Unorm
    {kBc3Unorm, kNoFmt, false, true},                       // kBc3Unorm
    {kR32G32Float, kR32G32Float, true, true},               // kR32G32Float
    {kR32G32B32Float, kR32G32B32Float, false, false},       // kR32G32B32Float (sampled from buffers)
    {kR16G16Float, kR16G16Float, true, true},               // kR16G16Float
    {kR8G8B8A8Snorm, kR8G8B8A8Snorm, true, true},           // kR8G8B8A8Snorm
    {kR8G8B8A8Uint, kR8G8B8A8Uint, true, false},            // kR8G8B8A8Uint
    {kR8G8B8A8Sint, kR8G8B8A8Sint, true, false},            // kR8G8B8A8Sint
    {kR16G16Unorm, kR16G16Unorm, true, true},               // kR16G16Unorm
    {kR16G16Snorm, kR16G16Snorm, true, true},               // kR16G16Snorm
    {kR16G16B16A16Unorm, kR16G16B16A16Unorm, true, true},   // kR16G16B16A16Unorm
    {kR16G16B16A16Snorm, kR16G16B16A16Snorm, true, true},   // kR16G16B16A16Snorm
    {kR16G16Sint, kR16G16Sint, true, false},                // kR16G16Sint
    {kR16G16B16A16Sint, kR16G16B16A16Sint, true, false},    // kR16G16B16A16Sint
    {kR32Uint, kR32Uint, true, false},                      // kR32Uint
    {kR32G32Uint, kR32G32Uint, true, false},                // kR32G32Uint
    {kR32G32B32Uint, kR32G32B32Uint, false, false},         // kR32G32B32Uint
    {kR32G32B32A32Uint, kR32G32B32A32Uint, true, false},    // kR32G32B32A32Uint
    {kR32Sint, kR32Sint, true, false},                      // kR32Sint
    {kR32G32Sint, kR32G32Sint, true, false},                // kR32G32Sint
    {kR32G32B32Sint, kR32G32B32Sint, false, false},         // kR32G32B32Sint
    {kR32G32B32A32Sint, kR32G32B32A32Sint, true, false},    // kR32G32B32A32Sint
    {kNoFmt, kR8G8B8A8Uscaled, false, false},               // kR8G8B8A8Uscaled
    {kNoFmt, kR16G16Sscaled, false, false},                 // kR16G16Sscaled
    {kNoFmt, kR16G16B16A16Sscaled, false, false},           // kR16G16B16A16Sscaled
    {kR8Snorm, kR8Snorm, true, true},                       // kR8Snorm
    {kR8G8Snorm, kR8G8Snorm, true, true},                   // kR8G8Snorm
    {kR8Uint, kR8Uint, true, false},                        // kR8Uint
    {kR8Sint, kR8Sint, true, false},                        // kR8Sint
    {kR8G8Uint, kR8G8Uint, true, false},                    // kR8G8Uint
    {kR8G8Sint, kR8G8Sint, true, false},                    // kR8G8Sint
    {kR16Uint, kR16Uint, true, false},                      // kR16Uint
    {kR16Sint, kR16Sint, true, false},                      // kR16Sint
    {kR16G16Uint, kR16G16Uint, true, false},                // kR16G16Uint
    {kR16G16B16A16Uint, kR16G16B16A16Uint, true, false},    // kR16G16B16A16Uint
    {kR8G8B8A8Srgb, kNoFmt, true, true},                    // kR8G8B8A8Srgb
    {kB8G8R8A8Srgb, kNoFmt, true, true},                    // kB8G8R8A8Srgb
    {kR32FloatX8X24Typeless, kNoFmt, false, true},          // kZ32FloatS8X24Uint (sampled depth)
    {kBc1Srgb, kNoFmt, false, true},                        // kBc1Srgb
    {kBc2Srgb, kNoFmt, false, true},                        // kBc2Srgb
    {kBc3Srgb, kNoFmt, false, true},                        // kBc3Srgb
    {kR11G11B10Float, kR11G11B10Float, true, true},         // kR11G11B10Float
    {kR9G9B9E5Float, kNoFmt, false, true},                  // kR9G9B9E5Float
    {kR10G10B10A2Uint, kR10G10B10A2Uint, true, false},      // kR10G10B10A2Uint
    {kBc4Unorm, kNoFmt, false, true},                       // kBc4Unorm
    {kBc4Snorm, kNoFmt, false, true},                       // kBc4Snorm
    {kBc5Unorm, kNoFmt, false, true},                       // kBc5Unorm
    {kBc5Snorm, kNoFmt, false, true},                       // kBc5Snorm
    {kR16Unorm, kR16Unorm, true, true},                     // kR16Unorm
    {kR16Snorm, kR16Snorm, true, true},                     // kR16Snorm
    {kBc6hUfloat, kNoFmt, false, true},                     // kBc6hUfloat
    {kBc6hSfloat, kNoFmt, false, true},                     // kBc6hSfloat
    {kBc7Unorm, kNoFmt, false, true},                       // kBc7Unorm
    {kBc7Srgb, kNoFmt, false, true},                        // kBc7Srgb
    {kNoFmt, kNoFmt, false, false},                         // kS8Uint (stencil_view)
    {kEtc2Rgb8, kNoFmt, false, true},                       // kEtc2Rgb8Unorm
    {kEtc2Srgb8, kNoFmt, false, true},                      // kEtc2Rgb8Srgb
    {kEtc2Rgb8A1, kNoFmt, false, true},                     // kEtc2Rgb8A1Unorm
    {kEtc2Srgb8A1, kNoFmt, false, true},                    // kEtc2Rgb8A1Srgb
    {kEtc2Rgba8, kNoFmt, false, true},                      // kEtc2Rgba8Unorm
    {kEtc2Srgb8A8, kNoFmt, false, true},                    // kEtc2Rgba8Srgb
    {kEacR11, kNoFmt, false, true},                         // kEacR11Unorm
    {kEacSignedR11, kNoFmt, false, true},                   // kEacR11Snorm
    {kEacRg11, kNoFmt, false, true},                        // kEacRg11Unorm
    {kEacSignedRg11, kNoFmt, false, true},                  // kEacRg11Snorm
};
static_assert(sizeof(kMap) / sizeof(kMap[0]) == static_cast<size_t>(PipeFmt::kCount));

const FmtMap& map(PipeFmt f) { return kMap[f < PipeFmt::kCount ? static_cast<uint32_t>(f) : 0]; }

} // namespace

uint32_t fmt_tex(PipeFmt f) { return map(f).tex; }

// gather4 of 32 bit RG formats cannot select green: the format for ld messages has it in blue (crocus_state.c), and in alpha.
// Its ones are floats.
bool gather_surface(HwSurf& s) {
    if (s.format != kR32G32Float && s.format != kR32G32Sint && s.format != kR32G32Uint) return false;
    s.format = kR32G32FloatLd;
    for (uint8_t& c : s.swizzle) c = c == 5 ? 6 : c == 6 ? 0 : c == 7 ? 1 : c;
    return true;
}
uint32_t fmt_vtx(PipeFmt f) { return map(f).vtx; }
bool fmt_render(PipeFmt f) { return map(f).render; }
bool fmt_filter(PipeFmt f) { return map(f).filter; }

// Access of compute shaders to images of format f, and the format of their surfaces: what isl_format.c lists with typed reads
// and writes on 12.0, the rest as R16_UINT or R32_UINT texels the shader converts. raw: it converts the bytes of all formats.
bool fmt_image(PipeFmt f, bool raw, eu::ImageAccess& a, uint32_t& surface) {
    const gpu::pipe::FmtInfo& i = gpu::pipe::fmt_info(f);
    gpu::sw::ChanLayout l;
    if (!gpu::pipe::fmt_is_texture(f) || !gpu::sw::chan_layout(f, l)) return false;
    a = eu::ImageAccess{};
    a.srgb = i.srgb, a.integer = i.kind == gpu::pipe::kUint || i.kind == gpu::pipe::kSint;
    a.atomic = f == PipeFmt::kR32Uint || f == PipeFmt::kR32Sint || f == PipeFmt::kR32Float;
    // Atomics need an integer surface (PRM, Typed Atomic Integer Operation); 32 bit texels are the same bits in both
    a.channels = i.comps, surface = f == PipeFmt::kR32Float ? fmt_uint_alias(4) : fmt_tex(f);
    switch (f) {
    case PipeFmt::kR11G11B10Float: a.pack = eu::ImageAccess::Pack::kUfloat; break;
    case PipeFmt::kR10G10B10A2Uint: a.pack = eu::ImageAccess::Pack::kUint; break;
    case PipeFmt::kB8G8R8A8Unorm: case PipeFmt::kB5G6R5Unorm: case PipeFmt::kB4G4R4A4Unorm: case PipeFmt::kB5G5R5A1Unorm:
    case PipeFmt::kR10G10B10A2Unorm: case PipeFmt::kR8G8B8A8Srgb: case PipeFmt::kB8G8R8A8Srgb: a.pack = eu::ImageAccess::Pack::kUnorm; break;
    default:
        if (!raw) return surface != kNoFmt;
        switch (i.kind) {
        case gpu::pipe::kUnorm: a.pack = eu::ImageAccess::Pack::kUnorm; break;
        case gpu::pipe::kSnorm: a.pack = eu::ImageAccess::Pack::kSnorm; break;
        case gpu::pipe::kUint: a.pack = eu::ImageAccess::Pack::kUint; break;
        case gpu::pipe::kSint: a.pack = eu::ImageAccess::Pack::kSint; break;
        case gpu::pipe::kFloat: a.pack = eu::ImageAccess::Pack::kFloat; break;
        default: return false;
        }
    }
    if (raw) a.bytes = static_cast<uint8_t>(i.bytes);
    for (uint32_t c = 0; c < 4; ++c) a.off[c] = l.off[c], a.bits[c] = l.bits[c];
    surface = raw ? 0 : fmt_uint_alias(i.bytes);
    return true;
}

bool image_level(const Device& d, const gpu::pipe::Image& im, ImageLevel& l) {
    const gpu::pipe::Texture& t = im.tex;
    const uint32_t bytes = gpu::pipe::fmt_info(t.fmt).bytes;
    const bool native = im.bound() && is_native(t); // only 1D is in rows
    if (!im.bound() || (native && !is_1d(t)) || t.samples > 1 || im.level >= t.levels || !bytes) return false;
    auto mip = [&](uint32_t v) { return v >> im.level ? v >> im.level : 1u; };
    const bool is3d = t.target == abi::PipeTexTarget::k3D;
    l.width = mip(t.width), l.height = mip(t.height), l.depth = !is3d ? gpu::pipe::view_layers(t) : im.slice ? 1 : mip(t.depth ? t.depth : 1);
    const uint32_t first = is3d && !im.slice ? 0 : t.first_layer;
    uint32_t pitch = l.width * bytes;
    if (native) {
        const TexLayout y = native_layout(d, t, ShadowKind::kColor, bytes);
        const TexPos p = native_pos(d, t, y, im.level, first);
        l.offset = uint64_t{p.y} * y.pitch + uint64_t{p.x} * bytes, pitch = (native_pos(d, t, y, im.level, first + 1).y - p.y) * y.pitch;
    } else {
        l.offset = gpu::pipe::linear_offset(t, im.level, first);
    }
    if (!native && t.pitch >= pitch && t.levels <= 1 && t.target == abi::PipeTexTarget::k2D) pitch = t.pitch;
    if (pitch % bytes || !l.depth) return false;
    l.row = pitch / bytes;
    l.texels = (uint64_t{l.height} * l.depth - 1) * l.row + l.width;
    return l.offset <= t.mem.size && l.texels * bytes <= t.mem.size - l.offset;
}

// Same-size unsigned integer format for bit-exact copies (block formats copy whole blocks).
uint32_t fmt_uint_alias(uint32_t bytes) {
    switch (bytes) {
    case 1: return kR8Uint;
    case 2: return kR16Uint;
    case 4: return kR32Uint;
    case 8: return kR32G32Uint;
    case 16: return kR32G32B32A32Uint;
    default: return kNoFmt;
    }
}

} // namespace fb::INTEL_NS
