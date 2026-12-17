// libvk formats: Vulkan formats backed by gpu::pipe storage formats and their supported features
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "vk/vk_int.h"

namespace vki {

namespace {

using abi::PipeFmt;

enum : uint16_t { kTex = 1, kRt = 2, kVtx = 4, kFlt = 8, kBlend = 16, kFloatFmt = 32, kSoft = 64, kSrgb = 128, kVtxExt = 256 };

FormatInfo mk(PipeFmt p, uint8_t bytes, uint16_t flags, uint8_t aspects = kAspColor, uint8_t block = 1) {
    FormatInfo f;
    f.pipe = p, f.bytes = bytes, f.block = block, f.aspects = aspects;
    f.texture = flags & kTex, f.render = flags & kRt, f.vertex = flags & (kVtx | kVtxExt), f.filter = flags & kFlt;
    f.vertex_ext = flags & kVtxExt;
    f.blend = flags & kBlend, f.soft = flags & (kSoft | kSrgb), f.srgb = flags & kSrgb;
    return f;
}

constexpr uint16_t kColor = kTex | kRt | kVtx | kFlt | kBlend;
// normalized and float formats with blending, integer formats unfiltered without blending
constexpr uint16_t kSoftNorm = kTex | kRt | kFlt | kBlend | kSoft, kSoftInt = kTex | kRt | kSoft;

} // namespace

const FormatInfo& format_info(VkFormat f) {
    static FormatInfo none;
    static FormatInfo t[VK_FORMAT_ASTC_12x12_SRGB_BLOCK + 1];
    static uint32_t init = 0; // 0 empty, 1 being filled, 2 filled
    if (__atomic_load_n(&init, __ATOMIC_ACQUIRE) != 2) {
        uint32_t e = 0;
        if (!__atomic_compare_exchange_n(&init, &e, 1u, false, __ATOMIC_ACQUIRE, __ATOMIC_ACQUIRE)) {
            while (__atomic_load_n(&init, __ATOMIC_ACQUIRE) != 2) {
            }
            const auto i = static_cast<uint32_t>(f);
            return i < sizeof(t) / sizeof(t[0]) ? t[i] : none;
        }
        t[VK_FORMAT_R8_UNORM] = mk(PipeFmt::kR8Unorm, 1, kColor);
        t[VK_FORMAT_R8G8_UNORM] = mk(PipeFmt::kR8G8Unorm, 2, kColor);
        t[VK_FORMAT_R8G8B8A8_UNORM] = mk(PipeFmt::kR8G8B8A8Unorm, 4, kColor);
        t[VK_FORMAT_B8G8R8A8_UNORM] = mk(PipeFmt::kB8G8R8A8Unorm, 4, kColor);
        t[VK_FORMAT_R5G6B5_UNORM_PACK16] = mk(PipeFmt::kB5G6R5Unorm, 2, kTex | kRt | kFlt | kBlend);
        t[VK_FORMAT_A1R5G5B5_UNORM_PACK16] = mk(PipeFmt::kB5G5R5A1Unorm, 2, kTex | kRt | kFlt | kBlend);
        t[VK_FORMAT_A2B10G10R10_UNORM_PACK32] = mk(PipeFmt::kR10G10B10A2Unorm, 4, kColor);
        t[VK_FORMAT_R16_SFLOAT] = mk(PipeFmt::kR16Float, 2, kColor | kFloatFmt);
        t[VK_FORMAT_R16G16B16A16_SFLOAT] = mk(PipeFmt::kR16G16B16A16Float, 8, kColor | kFloatFmt);
        t[VK_FORMAT_R32_SFLOAT] = mk(PipeFmt::kR32Float, 4, kColor | kFloatFmt);
        t[VK_FORMAT_R32G32B32A32_SFLOAT] = mk(PipeFmt::kR32G32B32A32Float, 16, kColor | kFloatFmt);
        t[VK_FORMAT_D16_UNORM] = mk(PipeFmt::kZ16Unorm, 2, kTex | kRt, kAspDepth);
        t[VK_FORMAT_X8_D24_UNORM_PACK32] = mk(PipeFmt::kZ24UnormS8Uint, 4, kTex | kRt, kAspDepth);
        t[VK_FORMAT_D32_SFLOAT] = mk(PipeFmt::kZ32Float, 4, kTex | kRt, kAspDepth);
        t[VK_FORMAT_D24_UNORM_S8_UINT] = mk(PipeFmt::kZ24UnormS8Uint, 4, kTex | kRt, kAspDepth | kAspStencil);
        t[VK_FORMAT_BC1_RGB_UNORM_BLOCK] = mk(PipeFmt::kBc1Unorm, 8, kTex | kFlt, kAspColor, 4);
        t[VK_FORMAT_BC1_RGB_UNORM_BLOCK].swz[3] = abi::kPipeSwz1;
        t[VK_FORMAT_BC1_RGBA_UNORM_BLOCK] = mk(PipeFmt::kBc1Unorm, 8, kTex | kFlt, kAspColor, 4);
        t[VK_FORMAT_BC2_UNORM_BLOCK] = mk(PipeFmt::kBc2Unorm, 16, kTex | kFlt, kAspColor, 4);
        t[VK_FORMAT_BC3_UNORM_BLOCK] = mk(PipeFmt::kBc3Unorm, 16, kTex | kFlt, kAspColor, 4);
        t[VK_FORMAT_BC4_UNORM_BLOCK] = mk(PipeFmt::kBc4Unorm, 8, kTex | kFlt, kAspColor, 4);
        t[VK_FORMAT_BC4_SNORM_BLOCK] = mk(PipeFmt::kBc4Snorm, 8, kTex | kFlt, kAspColor, 4);
        t[VK_FORMAT_BC5_UNORM_BLOCK] = mk(PipeFmt::kBc5Unorm, 16, kTex | kFlt, kAspColor, 4);
        t[VK_FORMAT_BC5_SNORM_BLOCK] = mk(PipeFmt::kBc5Snorm, 16, kTex | kFlt, kAspColor, 4);
        t[VK_FORMAT_R32G32_SFLOAT] = mk(PipeFmt::kR32G32Float, 8, kVtx | kSoftNorm);
        t[VK_FORMAT_R16G16_SFLOAT] = mk(PipeFmt::kR16G16Float, 4, kVtx | kSoftNorm);
        t[VK_FORMAT_R8_SNORM] = mk(PipeFmt::kR8Snorm, 1, kVtxExt | kSoftNorm);
        t[VK_FORMAT_R8G8_SNORM] = mk(PipeFmt::kR8G8Snorm, 2, kVtxExt | kSoftNorm);
        t[VK_FORMAT_R8G8B8A8_SNORM] = mk(PipeFmt::kR8G8B8A8Snorm, 4, kVtx | kSoftNorm);
        t[VK_FORMAT_R16_UNORM] = mk(PipeFmt::kR16Unorm, 2, kVtxExt | kSoftNorm);
        t[VK_FORMAT_BC6H_UFLOAT_BLOCK] = mk(PipeFmt::kBc6hUfloat, 16, kTex | kFlt, kAspColor, 4);
        t[VK_FORMAT_BC6H_SFLOAT_BLOCK] = mk(PipeFmt::kBc6hSfloat, 16, kTex | kFlt, kAspColor, 4);
        t[VK_FORMAT_BC7_UNORM_BLOCK] = mk(PipeFmt::kBc7Unorm, 16, kTex | kFlt, kAspColor, 4);
        t[VK_FORMAT_BC7_SRGB_BLOCK] = mk(PipeFmt::kBc7Srgb, 16, kTex | kFlt | kSrgb, kAspColor, 4);
        t[VK_FORMAT_R16_SNORM] = mk(PipeFmt::kR16Snorm, 2, kVtxExt | kSoftNorm);
        t[VK_FORMAT_R16G16_UNORM] = mk(PipeFmt::kR16G16Unorm, 4, kVtx | kSoftNorm);
        t[VK_FORMAT_R16G16_SNORM] = mk(PipeFmt::kR16G16Snorm, 4, kVtx | kSoftNorm);
        t[VK_FORMAT_R16G16B16A16_UNORM] = mk(PipeFmt::kR16G16B16A16Unorm, 8, kVtx | kSoftNorm);
        t[VK_FORMAT_R16G16B16A16_SNORM] = mk(PipeFmt::kR16G16B16A16Snorm, 8, kVtx | kSoftNorm);
        t[VK_FORMAT_BC1_RGB_SRGB_BLOCK] = mk(PipeFmt::kBc1Srgb, 8, kTex | kFlt | kSrgb, kAspColor, 4);
        t[VK_FORMAT_BC1_RGB_SRGB_BLOCK].swz[3] = abi::kPipeSwz1;
        t[VK_FORMAT_BC1_RGBA_SRGB_BLOCK] = mk(PipeFmt::kBc1Srgb, 8, kTex | kFlt | kSrgb, kAspColor, 4);
        t[VK_FORMAT_BC2_SRGB_BLOCK] = mk(PipeFmt::kBc2Srgb, 16, kTex | kFlt | kSrgb, kAspColor, 4);
        t[VK_FORMAT_BC3_SRGB_BLOCK] = mk(PipeFmt::kBc3Srgb, 16, kTex | kFlt | kSrgb, kAspColor, 4);
        t[VK_FORMAT_R8G8B8A8_SRGB] = mk(PipeFmt::kR8G8B8A8Srgb, 4, kSoftNorm | kSrgb);
        t[VK_FORMAT_B8G8R8A8_SRGB] = mk(PipeFmt::kB8G8R8A8Srgb, 4, kSoftNorm | kSrgb);
        t[VK_FORMAT_B10G11R11_UFLOAT_PACK32] = mk(PipeFmt::kR11G11B10Float, 4, kSoftNorm);
        t[VK_FORMAT_E5B9G9R9_UFLOAT_PACK32] = mk(PipeFmt::kR9G9B9E5Float, 4, kTex | kFlt | kSoft);
        t[VK_FORMAT_R8_UINT] = mk(PipeFmt::kR8Uint, 1, kVtxExt | kSoftInt);
        t[VK_FORMAT_R8_SINT] = mk(PipeFmt::kR8Sint, 1, kVtxExt | kSoftInt);
        t[VK_FORMAT_R8G8_UINT] = mk(PipeFmt::kR8G8Uint, 2, kVtxExt | kSoftInt);
        t[VK_FORMAT_R8G8_SINT] = mk(PipeFmt::kR8G8Sint, 2, kVtxExt | kSoftInt);
        t[VK_FORMAT_R8G8B8A8_UINT] = mk(PipeFmt::kR8G8B8A8Uint, 4, kVtx | kSoftInt);
        t[VK_FORMAT_R8G8B8A8_SINT] = mk(PipeFmt::kR8G8B8A8Sint, 4, kVtx | kSoftInt);
        t[VK_FORMAT_R16_UINT] = mk(PipeFmt::kR16Uint, 2, kVtxExt | kSoftInt);
        t[VK_FORMAT_R16_SINT] = mk(PipeFmt::kR16Sint, 2, kVtxExt | kSoftInt);
        t[VK_FORMAT_R16G16_UINT] = mk(PipeFmt::kR16G16Uint, 4, kVtxExt | kSoftInt);
        t[VK_FORMAT_R16G16_SINT] = mk(PipeFmt::kR16G16Sint, 4, kVtx | kSoftInt);
        t[VK_FORMAT_R16G16B16A16_UINT] = mk(PipeFmt::kR16G16B16A16Uint, 8, kVtxExt | kSoftInt);
        t[VK_FORMAT_R16G16B16A16_SINT] = mk(PipeFmt::kR16G16B16A16Sint, 8, kVtx | kSoftInt);
        t[VK_FORMAT_R32_UINT] = mk(PipeFmt::kR32Uint, 4, kVtx | kSoftInt);
        t[VK_FORMAT_R32G32_UINT] = mk(PipeFmt::kR32G32Uint, 8, kVtx | kSoftInt);
        t[VK_FORMAT_R32G32B32A32_UINT] = mk(PipeFmt::kR32G32B32A32Uint, 16, kVtx | kSoftInt);
        t[VK_FORMAT_R32_SINT] = mk(PipeFmt::kR32Sint, 4, kVtx | kSoftInt);
        t[VK_FORMAT_R32G32_SINT] = mk(PipeFmt::kR32G32Sint, 8, kVtx | kSoftInt);
        t[VK_FORMAT_R32G32B32A32_SINT] = mk(PipeFmt::kR32G32B32A32Sint, 16, kVtx | kSoftInt);
        t[VK_FORMAT_A2B10G10R10_UINT_PACK32] = mk(PipeFmt::kR10G10B10A2Uint, 4, kSoftInt);
        t[VK_FORMAT_B10G11R11_UFLOAT_PACK32] = mk(PipeFmt::kR11G11B10Float, 4, kSoftNorm);
        t[VK_FORMAT_E5B9G9R9_UFLOAT_PACK32] = mk(PipeFmt::kR9G9B9E5Float, 4, kTex | kFlt | kSoft);
        // packed 32-bit ABGR formats: the same bytes as the R8G8B8A8 formats on little-endian
        t[VK_FORMAT_A8B8G8R8_UNORM_PACK32] = t[VK_FORMAT_R8G8B8A8_UNORM];
        t[VK_FORMAT_A8B8G8R8_SNORM_PACK32] = t[VK_FORMAT_R8G8B8A8_SNORM];
        t[VK_FORMAT_A8B8G8R8_UINT_PACK32] = t[VK_FORMAT_R8G8B8A8_UINT];
        t[VK_FORMAT_A8B8G8R8_SINT_PACK32] = t[VK_FORMAT_R8G8B8A8_SINT];
        t[VK_FORMAT_A8B8G8R8_SRGB_PACK32] = t[VK_FORMAT_R8G8B8A8_SRGB];
        // vertex attribute formats only
        t[VK_FORMAT_R32G32B32_SFLOAT] = mk(PipeFmt::kR32G32B32Float, 12, kVtx);
        t[VK_FORMAT_R8G8B8A8_USCALED] = mk(PipeFmt::kR8G8B8A8Uscaled, 4, kVtx);
        t[VK_FORMAT_R16G16_SSCALED] = mk(PipeFmt::kR16G16Sscaled, 4, kVtx);
        t[VK_FORMAT_R16G16B16A16_SSCALED] = mk(PipeFmt::kR16G16B16A16Sscaled, 8, kVtx);
        t[VK_FORMAT_R32G32B32_UINT] = mk(PipeFmt::kR32G32B32Uint, 12, kVtx);
        t[VK_FORMAT_R32G32B32_SINT] = mk(PipeFmt::kR32G32B32Sint, 12, kVtx);
        t[VK_FORMAT_A8B8G8R8_USCALED_PACK32] = t[VK_FORMAT_R8G8B8A8_USCALED];
        __atomic_store_n(&init, 2u, __ATOMIC_RELEASE);
    }
    const uint32_t i = static_cast<uint32_t>(f);
    return i < sizeof(t) / sizeof(t[0]) ? t[i] : none;
}

VkSampleCountFlags sample_counts(const Conn& c, bool sampled) {
    constexpr uint32_t kAll = VK_SAMPLE_COUNT_1_BIT | VK_SAMPLE_COUNT_2_BIT | VK_SAMPLE_COUNT_4_BIT | VK_SAMPLE_COUNT_8_BIT |
                              VK_SAMPLE_COUNT_16_BIT; // counts with standard sample locations in the pipe
    if (sampled && !(c.pipe.features & abi::kPipeFeatTexMs)) return VK_SAMPLE_COUNT_1_BIT;
    return (c.pipe.sample_counts & kAll) | VK_SAMPLE_COUNT_1_BIT;
}

// Whether the driver has a capability (abi::kFmtCap*) for a format; true when it reports none or falls back to software
bool fmt_cap(const Conn& c, abi::PipeFmt f, uint32_t cap) {
    return !(c.pipe.features & abi::kPipeFeatHw) || (c.pipe.features & abi::kPipeFeatFallback) || !c.has_fmt_caps ||
           (c.fmt_caps[static_cast<uint32_t>(f)] & cap);
}

// Whether views of the stencil aspect can be sampled; gpu-srv refuses them without the report
bool stencil_views(const Conn& c) { return c.fmt_caps[static_cast<uint32_t>(abi::PipeFmt::kS8Uint)] & abi::kFmtCapTexture; }

VkFormatProperties format_props(const Conn& c, VkFormat f) {
    VkFormatProperties p{};
    const FormatInfo& fi = format_info(f);
    if (fi.pipe == abi::PipeFmt::kNone) return p;
    const uint32_t feat = c.pipe.features;
    const bool hw = feat & abi::kPipeFeatHw;
    const bool fl = static_cast<uint32_t>(fi.pipe) >= static_cast<uint32_t>(abi::PipeFmt::kR16G16B16A16Float) &&
                    static_cast<uint32_t>(fi.pipe) <= static_cast<uint32_t>(abi::PipeFmt::kR16Float);
    const bool bptc = fi.pipe >= abi::PipeFmt::kBc6hUfloat && fi.pipe <= abi::PipeFmt::kBc7Srgb;
    const uint32_t comp = fi.block <= 1 ? 0u : fi.pipe >= abi::PipeFmt::kBc4Unorm ? abi::kPipeFeatTexRgtc : abi::kPipeFeatTexCompressed;
    bool tex = fi.texture && (!fl || (feat & abi::kPipeFeatTexFloat)) && (feat & comp) == comp &&
               (!bptc || (c.pipe.features2 & abi::kPipeFeat2TexBptc));
    bool rt = fi.render && (!fl || (feat & abi::kPipeFeatRtFloat));
    // a software pipe implements every listed format; hardware tiers report float and compressed support, and the
    // remaining formats need draws to fall back to software
    const bool wide = feat & (abi::kPipeFeatFallback | (fi.srgb ? abi::kPipeFeatSrgb : abi::kPipeFeatFmtWide));
    if (fi.soft && !wide) tex = rt = false;
    // vertex formats as the pipe reports them; without a report the newer ones need wide formats or a fallback
    bool vtx = fi.vertex && (!fi.vertex_ext || wide);
    if (c.has_fmt_caps) vtx = fi.vertex && (c.fmt_caps[static_cast<uint32_t>(fi.pipe)] & abi::kFmtCapVertex);
    if (!hw) tex = fi.texture, rt = fi.render, vtx = fi.vertex;
    rt = rt && fmt_cap(c, fi.pipe, abi::kFmtCapRender);
    if (tex) {
        p.optimalTilingFeatures |= VK_FORMAT_FEATURE_BLIT_SRC_BIT | VK_FORMAT_FEATURE_TRANSFER_SRC_BIT | VK_FORMAT_FEATURE_TRANSFER_DST_BIT;
        // a view of a combined format may select either aspect
        if (!(fi.aspects & kAspStencil) || stencil_views(c)) p.optimalTilingFeatures |= VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT;
        if (fi.filter && fmt_cap(c, fi.pipe, abi::kFmtCapFilter)) p.optimalTilingFeatures |= VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT;
    }
    if (tex && rt) {
        if (fi.aspects & kAspColor) {
            p.optimalTilingFeatures |= VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BIT | VK_FORMAT_FEATURE_BLIT_DST_BIT;
            if (fi.blend && fmt_cap(c, fi.pipe, abi::kFmtCapBlend)) p.optimalTilingFeatures |= VK_FORMAT_FEATURE_COLOR_ATTACHMENT_BLEND_BIT;
        } else {
            p.optimalTilingFeatures |= VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT;
        }
    }
    // read-only storage images and texel buffers are texel fetches from (1D) textures
    if (tex && !comp && (fi.aspects & kAspColor)) {
        if (!c.pipe.max_texel_buffer || fmt_cap(c, fi.pipe, abi::kFmtCapTexBuffer)) p.bufferFeatures |= VK_FORMAT_FEATURE_UNIFORM_TEXEL_BUFFER_BIT;
        // storage access needs a SPIR-V image format; shared-exponent RGB has none
        if (fi.pipe != abi::PipeFmt::kR9G9B9E5Float) {
            p.optimalTilingFeatures |= VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT;
            p.bufferFeatures |= VK_FORMAT_FEATURE_STORAGE_TEXEL_BUFFER_BIT;
            if (c.pipe.max_cs_threads && (fi.pipe == abi::PipeFmt::kR32Uint || fi.pipe == abi::PipeFmt::kR32Sint))
                p.optimalTilingFeatures |= VK_FORMAT_FEATURE_STORAGE_IMAGE_ATOMIC_BIT,
                p.bufferFeatures |= VK_FORMAT_FEATURE_STORAGE_TEXEL_BUFFER_ATOMIC_BIT;
        }
    }
    // linear images live in buffer memory: transfers only, colour clears through a texture of the slice
    if (tex && rt && !comp && (fi.aspects & kAspColor))
        p.linearTilingFeatures = VK_FORMAT_FEATURE_TRANSFER_SRC_BIT | VK_FORMAT_FEATURE_TRANSFER_DST_BIT;
    if (vtx) p.bufferFeatures |= VK_FORMAT_FEATURE_VERTEX_BUFFER_BIT;
    return p;
}

} // namespace vki
