// Fixed-function state of the pipe commands as R300 to R500 register values: texture layout, draw registers, texture
// units, fragments and targets
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/fmath.h"
#include "core/util/sw_fmt.h"
#include "drivers/common/fixed_util.h"
#include "drivers/common/tnl.h"
#include "drivers/fb_drv.h"
#include "drivers/amd-r300/r300_fs.h"
#include "drivers/amd-r300/r300_regs.h"
#include "drivers/amd-r300/r300_us.h"

namespace fb::r300 {

namespace pipe = gpu::pipe;
namespace fm = gpu::fmath;
using abi::PipeFmt;
using abi::PipeTexTarget;
using namespace fb::fixed;

constexpr uint32_t kUnits = 8, kRsSlots = 8;
constexpr uint32_t kTexUnits = 16, kTargets = 4; // of the programmable draws
// ColorSurf::tiling and Texture::tiling of buffers in macro tiles, of micro tiles for 16 and 32 bits (Layout::micro)
constexpr uint32_t kTilingMacroMicro = 1;

// --- Texture and target layout (r5xx 2 and 4, Mesa r300_texture_desc.c:25-300) ---

// TX_FORMAT1.TXFORMAT, 0xff: not sampled. Depth: Z16 as X16; Z24S8 as 16_16 on the R3xx/R4xx, which have no 24-bit
// format, the depth's upper 16 bits in Y; R5xx as TX_FMT_24_8 (Mesa r300_texture.c:249-256)
inline uint32_t tx_format(PipeFmt f, bool r500 = false) {
    switch (f) {
    case PipeFmt::kZ16Unorm: return kTx16;
    case PipeFmt::kZ24UnormS8Uint: return r500 ? kTx24_8 : kTx16_16;
    case PipeFmt::kB8G8R8A8Unorm: case PipeFmt::kR8G8B8A8Unorm: case PipeFmt::kB8G8R8A8Srgb: case PipeFmt::kR8G8B8A8Srgb: return kTx8888;
    case PipeFmt::kB5G6R5Unorm: return kTx565;
    case PipeFmt::kB4G4R4A4Unorm: return kTx4444;
    case PipeFmt::kB5G5R5A1Unorm: return kTx1555;
    case PipeFmt::kR8Unorm: return kTxI8;
    case PipeFmt::kR8G8Unorm: return 3u;
    case PipeFmt::kBc1Unorm: case PipeFmt::kBc1Srgb: return kTxDxt1;
    case PipeFmt::kBc2Unorm: case PipeFmt::kBc2Srgb: return kTxDxt3;
    case PipeFmt::kBc3Unorm: case PipeFmt::kBc3Srgb: return kTxDxt5;
    case PipeFmt::kBc4Unorm: return r500 ? kTxAti1n : 0xffu;
    case PipeFmt::kBc4Snorm: return r500 ? kTxAti1n | kTxSignedComp0 : 0xffu;
    case PipeFmt::kBc5Unorm: return r500 ? kTxAti2n : 0xffu;
    case PipeFmt::kBc5Snorm: return r500 ? kTxAti2n | kTxSignedComp0 | kTxSignedComp0 << 1 : 0xffu;
    // floats only where the targets blend them, the R5xx (r5xx 10.1.17); never filtered by the TX (r5xx 1.2)
    case PipeFmt::kR16Float: return r500 ? kTx16f : 0xffu;
    case PipeFmt::kR16G16Float: return r500 ? kTx16f2 : 0xffu;
    case PipeFmt::kR16G16B16A16Float: return r500 ? kTx16f4 : 0xffu;
    case PipeFmt::kR32Float: return r500 ? kTx32f : 0xffu;
    case PipeFmt::kR32G32Float: return r500 ? kTx32f2 : 0xffu;
    case PipeFmt::kR32G32B32A32Float: return r500 ? kTx32f4 : 0xffu;
    default: return 0xffu;
    }
}
inline bool sampled_fmt(PipeFmt f, bool r500) { return tx_format(f, r500) != 0xffu; }
inline bool float_fmt(PipeFmt f) {
    return f == PipeFmt::kR16Float || f == PipeFmt::kR16G16Float || f == PipeFmt::kR16G16B16A16Float || f == PipeFmt::kR32Float ||
           f == PipeFmt::kR32G32Float || f == PipeFmt::kR32G32B32A32Float;
}
inline bool rgtc_fmt(PipeFmt f) { return f == PipeFmt::kBc4Unorm || f == PipeFmt::kBc4Snorm || f == PipeFmt::kBc5Unorm || f == PipeFmt::kBc5Snorm; }
inline uint32_t tx_format_msb(PipeFmt f, bool r500) {
    return r500 && (f == PipeFmt::kZ24UnormS8Uint || f == PipeFmt::kBc4Unorm || f == PipeFmt::kBc4Snorm) ? kTxFormatMsb : 0u;
}
// The component of a depth format that holds the depth: X, Y of the R3xx/R4xx Z24S8 (Mesa r300_state_derived.c:872-884)
inline uint32_t tx_depth_comp(PipeFmt f, bool r500) { return f == PipeFmt::kZ24UnormS8Uint && !r500 ? 1u : 0u; }
// RB3D_COLORPITCH.COLORFORMAT, 0: not a target
inline uint32_t cb_format(PipeFmt f) {
    switch (f) {
    case PipeFmt::kB8G8R8A8Unorm: return kCb8888;
    case PipeFmt::kB5G6R5Unorm: return kCb565;
    case PipeFmt::kB5G5R5A1Unorm: return kCb1555;
    case PipeFmt::kB4G4R4A4Unorm: return kCb4444;
    case PipeFmt::kR16G16B16A16Float: return kCb16161616;
    case PipeFmt::kR32G32B32A32Float: return kCb32323232;
    default: return 0;
    }
}
// The float targets: the R5xx's, FP16 with blending, FP32 without ("Only a 4 component (ARGB16161616) format is
// supported" for blending, r5xx 10.1.17)
inline bool float_target(PipeFmt f) { return f == PipeFmt::kR16G16B16A16Float || f == PipeFmt::kR32G32B32A32Float; }
inline bool target_fmt(PipeFmt f, bool r500) { return cb_format(f) && (r500 || !float_target(f)); }
inline bool depth_fmt(PipeFmt f) { return f == PipeFmt::kZ16Unorm || f == PipeFmt::kZ24UnormS8Uint; }

// Bytes of a row of the zs layout for rows of pitch bytes: whole tiles of 128 bytes
inline uint32_t zs_row(uint32_t pitch) { return align_to(pitch, 128u); }

// The words of Z24S8: "24-bit Integer Z, 8 bit Stencil (LSBs)" (r3xx and r5xx ZB_FORMAT), the depth rounded to nearest
inline uint32_t z24_enc(float z) { return static_cast<uint32_t>(fm::iround(fm::clamp(z, 0.0f, 1.0f) * 16777215.0f)) << 8; }
inline float z24_dec(uint32_t w) { return static_cast<float>(w >> 8) / 16777215.0f; }
inline const pipe::DepthCodec kZ24S8Codec{z24_enc, z24_dec, 0xffffff00u, 0u, 8u, true};
// A Z24S8 word of the card from PipeFmt::kZ24UnormS8Uint (depth in bits 23:0, stencil in 31:24) and back
inline uint32_t z24s8_to_card(uint32_t v) { return v << 8 | v >> 24; }
inline uint32_t z24s8_from_card(uint32_t v) { return v >> 8 | v << 24; }

struct Layout {
    PipeFmt fmt;
    uint32_t width, height, levels, faces, depth; // depth: layers of a volume, else 1
    uint32_t cpp, block; // bytes of a texel or 4x4 block, texels a block is wide
    bool micro;          // micro tiles in macro tiled levels: single-level buffers of 16 and 32 bits
    bool rv350;          // the macro switch of the RV350 and later (TX_FILTER1.MACRO_SWITCH)
    bool stride;         // TXPITCH_EN addressing: rows of an even number of macro tiles (Mesa r300_texture_desc.c:137-143)
    bool padded;         // levels in memory as those of the next powers of two (TX_FORMAT0.TXWIDTH with mipmaps)
    uint32_t zs_pitch;   // driver_zs: the pitch of the window

    // the layout of the target the texture was created with, also for views of another target
    Layout(const pipe::Texture& t, bool rv350_mode)
        : fmt(t.fmt), width(t.width), height(t.height), levels(t.levels ? t.levels : 1u),
          faces(pipe::stored_target(t) == PipeTexTarget::kCube ? 6u : 1u),
          depth(pipe::stored_target(t) == PipeTexTarget::k3D && t.depth ? t.depth : 1u),
          cpp(pipe::fmt_info(t.fmt).bytes), block(pipe::fmt_info(t.fmt).compressed ? 4u : 1u), rv350(rv350_mode),
          stride(pipe::stored_target(t) == PipeTexTarget::kRect || (levels == 1u && faces == 1u && depth == 1u && !pow2(width))),
          padded(levels > 1u || faces > 1u || depth > 1u), zs_pitch(t.driver_zs ? zs_row(t.pitch) : 0u) {
        micro = levels == 1u && block == 1u && depth == 1u && (cpp == 2u || cpp == 4u);
    }

    static uint32_t dim(uint32_t d, uint32_t l) { return d >> l ? d >> l : 1u; }
    // the size level l takes in memory (UNVERIFIED for NPOT mipmaps: the next power of two of floor(d >> l))
    uint32_t span(uint32_t d, uint32_t l) const { return padded ? 1u << log2_floor(dim(d, l) * 2u - 1u) : dim(d, l); }
    // A macro tile in texels: 2 KiB, micro tiles of 32 bytes in 8 x 8
    uint32_t tile_w() const { return (micro ? 128u : 256u) / cpp; }
    uint32_t tile_h() const { return micro ? 16u : 8u; }
    bool macro(uint32_t l) const {
        if (block != 1u) return false;
        if (zs_pitch) return true;
        const uint32_t w = dim(width, l), h = dim(height, l);
        return rv350 ? w >= tile_w() && h >= tile_h() : w > tile_w() && h > tile_h();
    }
    bool tiled_micro(uint32_t l) const { return micro && macro(l); }
    uint32_t pitch(uint32_t l) const {
        if (zs_pitch) return zs_pitch;
        const uint32_t w = (span(width, l) + block - 1u) / block;
        return macro(l) ? align_to(w, tile_w() * (stride ? 2u : 1u)) * cpp : align_to(w * cpp, 32u);
    }
    uint32_t rows(uint32_t l) const {
        const uint32_t h = (span(height, l) + block - 1u) / block;
        return macro(l) ? align_to(h, tile_h()) : h;
    }
    uint32_t face_size(uint32_t l) const { return pitch(l) * rows(l); }
    // the faces of a cube map, the layers of a volume in level l one after the other (r5xx 4.7)
    uint32_t layers(uint32_t l) const { return depth > 1u ? dim(depth, l) : faces; }
    uint32_t offset(uint32_t l) const {
        uint32_t o = 0;
        for (uint32_t i = 0; i < l; ++i) o += face_size(i) * layers(i);
        return o;
    }
    uint32_t size() const { return offset(levels); }
};

// Subsample buffers (r5xx 10.8.1, layout proprietary): pitch bytes of a row of single pixels, so that the rows of all
// samples fill whole macro tiles, and their bytes in rows of 16 (UNVERIFIED: Mesa r300_texture_desc.c:254)
inline uint32_t ms_pitch(uint32_t pitch, uint32_t samples) { return align_to(pitch, 256u / samples); }
inline uint64_t ms_bytes(uint32_t pitch, uint32_t h, uint32_t samples) {
    return samples > 1u ? uint64_t{pitch} * samples * align_to(h, 16u) : uint64_t{pitch} * h;
}

// Bytes the zs layout takes for a window of h rows of pitch bytes, 0: rows of other sizes stay linear
inline uint64_t zs_bytes(PipeFmt f, uint32_t h, uint32_t pitch) {
    if (!depth_fmt(f) || !pitch) return 0;
    return uint64_t{zs_row(pitch)} * align_to(h, 16u);
}

// --- Draw registers ---

enum RegId : uint32_t {
    // targets, unpipelined: they change with idle caches
    kColorOffset, kColorPitch = kColorOffset + kTargets, kDepthOffset = kColorPitch + kTargets, kDepthPitch, kZbFormat, kZbBwCntl, kZPeqConfig, kZmaskPitch, kHizPitch,
    kGbAaConfig, kAaResolveOffset, kAaResolvePitch, kAaResolveCtl, kTargetRegs,
    kScissor0 = kTargetRegs, kScissor1, kScEdgeRule, kMsPos0, kMsPos1, kScScreenDoor,
    kVapCntl, kVapStatus, kVteCntl, kClipCntl, kCullMode, kVport0, // VAP mode, viewport scale and offset of x, y, z
    kGaPointS0 = kVport0 + 6, kGaPointSize = kGaPointS0 + 4, kGaPointMinmax, kGaLineCntl, kGaLineStipple, kGaColorCntl, kGaColorPs3, kTexToColor, kGaPolyMode,
    kSuOffsetEnable, kSuOffset0, kGbEnable = kSuOffset0 + 4, // points, lines, shading, polygon mode, offset, coordinate stuffing
    kVtxSize, kVtxStateCntl, kVsmVtxAssm, kOutVtxFmt0, kOutVtxFmt1, kPsc0, kPscExt0 = kPsc0 + 8, kRsCount = kPscExt0 + 8, kRsInstCount,
    kRsIp0, kRsInst0 = kRsIp0 + kRsSlots, kTxEnable = kRsInst0 + kRsSlots,
    kUsConfig, kUsPixsize, kUsCodeOffset, kUsCodeAddr0, kR500CodeAddr = kUsCodeAddr0 + 4, kR500CodeRange, kR500CodeOffset, kR500FcCtrl,
    kUsOutFmt0, kUsWFmt = kUsOutFmt0 + 4,
    kFgAlphaFunc, kBlendCntl, kAblendCntl, kChannelMask, kRopCntl, kConstColor, kConstAr, kConstGb,
    kZbCntl, kZsCntl, kStencilRef, kStencilRefBf, kScHyperz, kZbClearValue, kFgDepthSrc, kUnit0,
};
enum UnitRegId : uint32_t { kTxFilter0, kTxFilter1, kTxFormat0, kTxFormat1, kTxFormat2, kTxOffsetReg, kTxBorder, kUsFormat, kUnitRegs };
constexpr uint32_t kStateRegs = kUnit0 + kTexUnits * kUnitRegs;

// Address of a register, 0: none on this generation
inline uint32_t reg_addr(uint32_t i, bool r500, bool us_format) {
    if (i >= kUnit0) {
        const uint32_t u = (i - kUnit0) / kUnitRegs, r = (i - kUnit0) % kUnitRegs;
        constexpr uint16_t kTx[kUsFormat] = {0x4400, 0x4440, 0x4480, 0x44c0, 0x4500, 0x4540, 0x45c0};
        return r == kUsFormat ? (us_format ? kRegR500UsFormat0 + u * 4u : 0u) : kTx[r] + u * 4u;
    }
    if (i >= kVport0 && i < kGaPointS0) return kRegVapVport0 + (i - kVport0) * 4u;
    if (i >= kGaPointS0 && i < kGaPointSize) return kRegGaPointS0 + (i - kGaPointS0) * 4u;
    if (i >= kSuOffset0 && i < kGbEnable) return kRegSuPolyOffsetFrontScale + (i - kSuOffset0) * 4u;
    if (i >= kPsc0 && i < kPscExt0) return kRegVapProgStreamCntl0 + (i - kPsc0) * 4u;
    if (i >= kPscExt0 && i < kRsCount) return kRegVapProgStreamCntlExt0 + (i - kPscExt0) * 4u;
    if (i >= kRsIp0 && i < kRsInst0) return (r500 ? kRegR500RsIp0 : kRegR300RsIp0) + (i - kRsIp0) * 4u;
    if (i >= kRsInst0 && i < kTxEnable) return (r500 ? kRegR500RsInst0 : kRegR300RsInst0) + (i - kRsInst0) * 4u;
    if (i >= kUsCodeAddr0 && i < kR500CodeAddr) return r500 ? 0u : kRegR300UsCodeAddr0 + (i - kUsCodeAddr0) * 4u;
    if (i >= kUsOutFmt0 && i < kUsWFmt) return kRegUsOutFmt0 + (i - kUsOutFmt0) * 4u;
    if (i >= kColorOffset && i < kColorPitch) return kRegRb3dColorOffset0 + (i - kColorOffset) * 4u;
    if (i >= kColorPitch && i < kDepthOffset) return kRegRb3dColorPitch0 + (i - kColorPitch) * 4u;
    switch (i) {
    case kDepthOffset: return kRegZbDepthOffset;
    case kDepthPitch: return kRegZbDepthPitch;
    case kZbFormat: return kRegZbFormat;
    case kZbBwCntl: return kRegZbBwCntl;
    case kZPeqConfig: return kRegGbZPeqConfig;
    case kZmaskPitch: return kRegZbZmaskPitch;
    case kHizPitch: return kRegZbHizPitch;
    case kScissor0: return kRegScScissor0;
    case kScissor1: return kRegScScissor1;
    case kScEdgeRule: return kRegScEdgeRule;
    case kGbAaConfig: return kRegGbAaConfig;
    case kAaResolveOffset: return kRegRb3dAaresolveOffset;
    case kAaResolvePitch: return kRegRb3dAaresolvePitch;
    case kAaResolveCtl: return kRegRb3dAaresolveCtl;
    case kMsPos0: return kRegGbMsPos0;
    case kMsPos1: return kRegGbMsPos1;
    case kScScreenDoor: return kRegScScreenDoor;
    case kVapCntl: return kRegVapCntl;
    case kVapStatus: return kRegVapCntlStatus;
    case kVteCntl: return kRegVapVteCntl;
    case kClipCntl: return kRegVapClipCntl;
    case kCullMode: return kRegSuCullMode;
    case kGaPointSize: return kRegGaPointSize;
    case kGaPointMinmax: return kRegGaPointMinmax;
    case kGaLineCntl: return kRegGaLineCntl;
    case kGaLineStipple: return kRegGaLineStippleConfig;
    case kGaColorCntl: return kRegGaColorControl;
    case kGaColorPs3: return r500 ? kRegGaColorControlPs3 : 0u;
    case kTexToColor: return r500 ? kRegVapTexToColorCntl : 0u;
    case kGaPolyMode: return kRegGaPolyMode;
    case kSuOffsetEnable: return kRegSuPolyOffsetEnable;
    case kGbEnable: return kRegGbEnable;
    case kVtxSize: return kRegVapVtxSize;
    case kVtxStateCntl: return kRegVapVtxStateCntl;
    case kVsmVtxAssm: return kRegVapVtxStateCntl + 4u;
    case kOutVtxFmt0: return kRegVapOutVtxFmt0;
    case kOutVtxFmt1: return kRegVapOutVtxFmt1;
    case kRsCount: return kRegRsCount;
    case kRsInstCount: return kRegRsInstCount;
    case kTxEnable: return kRegTxEnable;
    case kUsConfig: return kRegUsConfig;
    case kUsPixsize: return kRegUsPixsize;
    case kUsCodeOffset: return r500 ? 0u : kRegR300UsCodeOffset;
    case kR500CodeAddr: return r500 ? kRegR500UsCodeAddr : 0u;
    case kR500CodeRange: return r500 ? kRegR500UsCodeRange : 0u;
    case kR500CodeOffset: return r500 ? kRegR500UsCodeOffset : 0u;
    case kR500FcCtrl: return r500 ? kRegR500UsFcCtrl : 0u;
    case kUsWFmt: return kRegUsWFmt;
    case kFgAlphaFunc: return kRegFgAlphaFunc;
    case kBlendCntl: return kRegRb3dBlendCntl;
    case kAblendCntl: return kRegRb3dAblendCntl;
    case kChannelMask: return kRegRb3dColorChannelMask;
    case kRopCntl: return kRegRb3dRopCntl;
    case kConstColor: return kRegRb3dConstantColor; // R520 takes AR and GB (r5xx RB3D_CONSTANT_COLOR)
    case kConstAr: return r500 ? kRegRb3dConstantColorAr : 0u;
    case kConstGb: return r500 ? kRegRb3dConstantColorGb : 0u;
    case kZbCntl: return kRegZbCntl;
    case kZsCntl: return kRegZbZStencilCntl;
    case kStencilRef: return kRegZbStencilRefMask;
    case kStencilRefBf: return r500 ? kRegZbStencilRefMaskBf : 0u;
    case kScHyperz: return kRegScHyperzEn;
    case kZbClearValue: return kRegZbDepthClearValue;
    case kFgDepthSrc: return kRegFgDepthSrc;
    default: return 0u;
    }
}

// The width of a point: sprites as given, others rounded (GL 2.1 3.4.1)
inline float point_width(uint32_t flags, float s) { return fm::clamp(flags & abi::kPipeRsPointSprite ? s : fm::round_even(s), 1.0f, kMaxPointSize); }

struct Regs {
    uint32_t v[kStateRegs] = {};
    uint32_t& operator[](uint32_t i) { return v[i]; }
    uint32_t operator[](uint32_t i) const { return v[i]; }
    uint32_t& unit(uint32_t u, uint32_t r) { return v[kUnit0 + u * kUnitRegs + r]; }
};

// --- Texture units (r5xx 11.9 TX_FILTER0/1, TX_FORMAT0/1/2, TX_OFFSET) ---

// Component selects of TX_FORMAT1, red to alpha; components count from the low bits (r5xx TX_FORMAT1.SEL_*)
// Depth as (d, 0, 0, 1)
inline uint32_t tx_selects(PipeFmt f, bool dxt_swizzle, bool r500 = false) {
    auto sel = [](uint32_t r, uint32_t g, uint32_t b, uint32_t a) { return a << 9 | r << 12 | g << 15 | b << 18; };
    switch (f) {
    case PipeFmt::kZ16Unorm: case PipeFmt::kZ24UnormS8Uint: return sel(tx_depth_comp(f, r500), kTxSelZero, kTxSelZero, kTxSelOne);
    case PipeFmt::kR8G8B8A8Unorm: case PipeFmt::kR8G8B8A8Srgb: return sel(0, 1, 2, 3);
    case PipeFmt::kB5G6R5Unorm: return sel(2, 1, 0, kTxSelOne);
    case PipeFmt::kR8Unorm: case PipeFmt::kR16Float: case PipeFmt::kR32Float: return sel(0, kTxSelZero, kTxSelZero, kTxSelOne);
    case PipeFmt::kR8G8Unorm: case PipeFmt::kBc5Unorm: case PipeFmt::kBc5Snorm: case PipeFmt::kR16G16Float: case PipeFmt::kR32G32Float:
        return sel(0, 1, kTxSelZero, kTxSelOne);
    case PipeFmt::kR16G16B16A16Float: case PipeFmt::kR32G32B32A32Float: return sel(0, 1, 2, 3);
    case PipeFmt::kBc4Unorm: case PipeFmt::kBc4Snorm: return sel(0, kTxSelZero, kTxSelZero, kTxSelOne);
    case PipeFmt::kBc1Unorm: case PipeFmt::kBc2Unorm: case PipeFmt::kBc3Unorm: case PipeFmt::kBc1Srgb: case PipeFmt::kBc2Srgb: case PipeFmt::kBc3Srgb:
        return dxt_swizzle ? sel(2, 1, 0, 3) : sel(0, 1, 2, 3); // UNVERIFIED: Mesa r300_texture.c:161-176
    default: return sel(2, 1, 0, 3);
    }
}

// The selects of a texture view: swizzle (abi::kPipeSwz*) of the format's components; the border colour is a texel
// of the format, which the selects take as well (UNVERIFIED)
inline uint32_t tx_swizzle(uint32_t selects, const uint8_t* swizzle) {
    constexpr uint8_t kShift[4] = {12, 15, 18, 9}; // red, green, blue, alpha
    uint32_t r = selects & ~(0xfffu << 9);
    for (uint32_t k = 0; k < 4; ++k) {
        const uint8_t s = swizzle[k];
        const uint32_t v = s < 4 ? selects >> kShift[s] & 7u : s == abi::kPipeSwz0 ? kTxSelZero : kTxSelOne;
        r |= v << kShift[k];
    }
    return r;
}

// TX_BORDER_COLOR in the texture's format (r5xx 11.9), as GL 4.6 8.14.2 (GL 2.1 3.8.8) asks: "the values of
// TEXTURE_BORDER_COLOR are interpreted as an RGBA color to match the texture's internal format"; DXT in the order
// of its decoded components, RGBA without the swizzle of the R400 (UNVERIFIED); sRGB encoded, as GAMMA decodes the
// border colour with the texels (UNVERIFIED)
inline uint32_t tx_border(PipeFmt f, const float* rgba, bool dxt_swizzle, bool r500 = false) {
    float c[4];
    pipe::fmt_border(f, rgba, c);
    if (pipe::fmt_info(f).srgb)
        for (uint32_t k = 0; k < 3; ++k) c[k] = ::gpu::sw::srgb_encode(fm::clamp(c[k], 0.0f, 1.0f));
    auto q = [&c](uint32_t i, uint32_t bits) { return static_cast<uint32_t>(fm::iround(fm::clamp(c[i], 0.0f, 1.0f) * float((1u << bits) - 1u))); };
    switch (f) {
    case PipeFmt::kZ16Unorm: return q(0, 16);
    case PipeFmt::kZ24UnormS8Uint: return r500 ? q(0, 24) << 8 : q(0, 16) << 16;
    case PipeFmt::kR8G8B8A8Unorm: case PipeFmt::kR8G8B8A8Srgb: return q(0, 8) | q(1, 8) << 8 | q(2, 8) << 16 | q(3, 8) << 24;
    case PipeFmt::kB5G6R5Unorm: return q(2, 5) | q(1, 6) << 5 | q(0, 5) << 11;
    case PipeFmt::kB5G5R5A1Unorm: return q(2, 5) | q(1, 5) << 5 | q(0, 5) << 10 | q(3, 1) << 15;
    case PipeFmt::kB4G4R4A4Unorm: return q(2, 4) | q(1, 4) << 4 | q(0, 4) << 8 | q(3, 4) << 12;
    case PipeFmt::kR8Unorm: return q(0, 8);
    case PipeFmt::kR8G8Unorm: return q(0, 8) | q(1, 8) << 8;
    // ATI1N: 4 bits in Y of a 4_4_4_4 word, signed as v / 2 (+ 1 below 0); ATI2N: 8_8_8_8 (UNVERIFIED: Mesa
    // r300_state_derived.c:678-700)
    case PipeFmt::kBc4Unorm: case PipeFmt::kBc4Snorm: {
        const float v = f == PipeFmt::kBc4Snorm ? (c[0] < 0.0f ? c[0] * 0.5f + 1.0f : c[0] * 0.5f) : c[0];
        return static_cast<uint32_t>(fm::clamp(v + 1.0f / 32.0f, 0.0f, 1.0f) * 15.0f) << 4;
    }
    case PipeFmt::kBc5Unorm: return q(0, 8) | q(1, 8) << 8;
    case PipeFmt::kBc5Snorm: {
        auto s8 = [&c](uint32_t i) { return static_cast<uint32_t>(fm::iround(fm::clamp(c[i], -1.0f, 1.0f) * 127.0f)) & 255u; };
        return s8(0) | s8(1) << 8;
    }
    // floats: the program substitutes the border (fs::Key::femu)
    case PipeFmt::kR16Float: case PipeFmt::kR16G16Float: case PipeFmt::kR16G16B16A16Float: case PipeFmt::kR32Float: case PipeFmt::kR32G32Float:
    case PipeFmt::kR32G32B32A32Float: return 0u;
    case PipeFmt::kBc1Unorm: case PipeFmt::kBc2Unorm: case PipeFmt::kBc3Unorm: case PipeFmt::kBc1Srgb: case PipeFmt::kBc2Srgb: case PipeFmt::kBc3Srgb:
        if (!dxt_swizzle) return q(0, 8) | q(1, 8) << 8 | q(2, 8) << 16 | q(3, 8) << 24;
        [[fallthrough]];
    default: return q(2, 8) | q(1, 8) << 8 | q(0, 8) << 16 | q(3, 8) << 24;
    }
}

// Wrap mode of axis i; a 1D texture is one row the second axis never leaves
inline uint32_t tx_wrap(const pipe::TexBinding& b, uint32_t i, bool nearest) {
    constexpr uint8_t kMode[6] = {0, 1, 2, 6, 3, 4}; // repeat, mirror, edge, border, mirror once to the edge, GL_CLAMP
    const pipe::Sampler& s = b.samp;
    if (i && b.tex.target == PipeTexTarget::k1D) return kMode[static_cast<uint32_t>(abi::PipeWrap::kClampToEdge)];
    abi::PipeWrap w = s.wrap[i];
    if (nearest && w == abi::PipeWrap::kClamp) w = abi::PipeWrap::kClampToEdge; // the same with point sampling (Mesa r300_state.c:1758)
    return kMode[static_cast<uint32_t>(w) % 6u];
}

// Levels a binding samples: the first, as level 0 of the hardware, and the last; no LOD clamps but these
inline void tx_levels(const pipe::TexBinding& b, uint32_t& first, uint32_t& last) {
    const pipe::Texture& t = b.tex;
    const pipe::Sampler& s = b.samp;
    const uint32_t top = t.levels - 1u;
    first = t.base_level < top ? t.base_level : top, last = first;
    if (s.mip == abi::PipeMipFilter::kNone || t.levels < 2u) return;
    const uint32_t end = t.max_level < top ? t.max_level : top;
    if (s.min_lod > 0.0f) first += static_cast<uint32_t>(fm::ifloor(fm::min(s.min_lod, 16.0f)));
    first = first < end ? first : end;
    last = t.base_level + static_cast<uint32_t>(fm::ifloor(fm::clamp(s.max_lod, 0.0f, 16.0f) + 0.5f));
    last = last < end ? last : end, last = last > first ? last : first;
}

// Levels of a binding the program filters itself (fs::Key::femu): from the base to the last, the LOD clamps in the program
inline void tx_levels_emu(const pipe::TexBinding& b, uint32_t& first, uint32_t& last) {
    const pipe::Texture& t = b.tex;
    const uint32_t top = t.levels - 1u;
    first = t.base_level < top ? t.base_level : top, last = first;
    if (b.samp.mip != abi::PipeMipFilter::kNone && t.target != PipeTexTarget::kRect) last = t.max_level < top ? t.max_level : top;
    last = last > first ? last : first;
}

// fs::Key::femu of a binding: floats with a linear filter or taps of the border; 0 where the TX point samples alone
inline uint16_t float_emu(const pipe::TexBinding& b) {
    if (!float_fmt(b.tex.fmt)) return 0;
    const pipe::Sampler& s = b.samp;
    uint32_t first, last;
    tx_levels_emu(b, first, last);
    const uint32_t mip = first != last ? static_cast<uint32_t>(s.mip) : 0u;
    const bool lin = s.mag == abi::PipeFilter::kLinear || s.min == abi::PipeFilter::kLinear || mip == 2u;
    const uint32_t axes = b.tex.target == PipeTexTarget::k1D ? 1u : b.tex.target == PipeTexTarget::k3D ? 3u : 2u;
    uint32_t border = 0, clamp = 0;
    for (uint32_t k = 0; k < axes; ++k) {
        border |= (s.wrap[k] == abi::PipeWrap::kClampToBorder ? 1u : 0u) << k;
        clamp |= (s.wrap[k] == abi::PipeWrap::kClamp ? 1u : 0u) << k;
    }
    if (!lin && !border) return 0;
    uint32_t wraps = 0;
    for (uint32_t k = 0; k < 2 && b.tex.target == PipeTexTarget::kCube; ++k)
        wraps |= (s.wrap[k] == abi::PipeWrap::kRepeat ? fs::kFeRepeat : s.wrap[k] == abi::PipeWrap::kMirroredRepeat ? fs::kFeMirror
                  : s.wrap[k] == abi::PipeWrap::kMirrorClampToEdge ? fs::kFeMirrorEdge : fs::kFeEdge) << (fs::kFeWrapShift + 2 * k);
    return static_cast<uint16_t>(wraps | fs::kFeOn | (s.mag == abi::PipeFilter::kLinear ? fs::kFeMagLin : 0u) |
                                 (s.min == abi::PipeFilter::kLinear ? fs::kFeMinLin : 0u) | mip << fs::kFeMipShift |
                                 border << fs::kFeBorderShift | clamp << fs::kFeClampShift);
}

// npot_mips: NPOT textures with levels (`set npotmip`)
inline bool texture_ok(const pipe::TexBinding& b, uint32_t max_dim, bool npot_mips, bool r500) {
    const pipe::Texture& t = b.tex;
    const bool rect = t.target == PipeTexTarget::kRect, volume = t.target == PipeTexTarget::k3D, cube = t.target == PipeTexTarget::kCube;
    if (t.stencil || t.samples > 1 || (depth_fmt(t.fmt) && (volume || cube))) return false; // subsample buffers are no textures
    if (!sampled_fmt(t.fmt, r500) || t.width > max_dim || t.height > max_dim || (volume && (t.depth > max_dim || !pow2(t.depth)))) return false;
    if (t.tiling) return t.tiling == kTilingMacroMicro && !volume;
    if (!t.driver_layout) return false;
    if (rect || (pow2(t.width) && pow2(t.height))) return true;
    // "When wrapping or mirroring, must be a power of 2" (TX_FORMAT0.TXWIDTH, TXHEIGHT); cube maps and volumes always
    if (cube || volume || pipe::fmt_info(t.fmt).compressed || (t.levels > 1u && !npot_mips)) return false;
    auto clamped = [](abi::PipeWrap w) { return w == abi::PipeWrap::kClamp || w == abi::PipeWrap::kClampToEdge || w == abi::PipeWrap::kClampToBorder; };
    return (pow2(t.width) || clamped(b.samp.wrap[0])) && (pow2(t.height) || clamped(b.samp.wrap[1]));
}

struct TexRegs {
    uint32_t filter0, filter1, format0, format1, format2, offset, border, us_format;
};

// The registers of a binding; base: the GPU address of video memory; raw: a depth format's depth in all components,
// without the swizzle, for a program's depth compare; emu: the program filters (fs::Key::femu), the unit point samples
// the texels it asks for: edges for borders, levels by explicit LOD without bias
inline TexRegs texture_regs(const pipe::TexBinding& b, uint32_t unit, uint32_t base, bool rv350, bool r400_up, bool r500, bool raw = false,
                            bool emu = false) {
    const pipe::Texture& t = b.tex;
    pipe::TexBinding eb;
    if (emu) {
        eb = b;
        for (abi::PipeWrap& w : eb.samp.wrap)
            if (w == abi::PipeWrap::kClampToBorder || w == abi::PipeWrap::kClamp) w = abi::PipeWrap::kClampToEdge;
        eb.samp.min = eb.samp.mag = abi::PipeFilter::kNearest, eb.samp.lod_bias = 0.0f;
        if (eb.samp.mip == abi::PipeMipFilter::kLinear) eb.samp.mip = abi::PipeMipFilter::kNearest;
    }
    const pipe::Sampler& s = emu ? eb.samp : b.samp;
    const bool cube = t.target == PipeTexTarget::kCube, volume = t.target == PipeTexTarget::k3D;
    uint32_t first, last;
    if (emu) tx_levels_emu(b, first, last);
    else tx_levels(b, first, last);
    pipe::Texture lt = t;
    if (t.tiling) lt.levels = 1;
    const Layout layout(lt, rv350);
    const uint32_t w = Layout::dim(t.width, first), h = Layout::dim(t.height, first);
    const bool nearest = s.min == abi::PipeFilter::kNearest || s.mag == abi::PipeFilter::kNearest;
    const bool mip = first != last;
    const uint32_t mipf = !mip ? 0u : s.mip == abi::PipeMipFilter::kLinear ? 2u : 1u;
    auto filt = [](abi::PipeFilter f) { return f == abi::PipeFilter::kLinear ? 2u : 1u; };
    TexRegs r{};
    const pipe::TexBinding& wb = emu ? eb : b;
    r.filter0 = tx_wrap(wb, 0, nearest) | tx_wrap(wb, 1, nearest) << 3 | tx_wrap(wb, 2, nearest) << 6 | filt(s.mag) << 9 |
                filt(tnl::min_filter(s)) << 11 | mipf << 13 | unit << 28;
    const int32_t bias = fm::iround(fm::clamp(s.lod_bias, -16.0f, 15.96875f) * 32.0f);
    r.filter1 = (static_cast<uint32_t>(bias) & 0x3ffu) << 3;
    if (r400_up && pipe::fmt_info(t.fmt).compressed) r.filter1 |= 1u << 21; // DXTC_SWIZZLE_ENABLE, UNVERIFIED: Mesa r300_reg.h:1497
    const uint32_t pitch_texels = t.tiling ? t.pitch / layout.cpp : layout.pitch(first) / layout.cpp * layout.block;
    // a single NPOT level of padded levels: the TU's own pitch of it would not be padded
    const bool pitched = layout.stride || t.tiling || (layout.padded && !mip && !pow2(w));
    const uint32_t txdepth = volume ? log2_floor(Layout::dim(layout.depth, first)) << 22 : 0u; // TX_FORMAT0.TXDEPTH
    r.format0 = ((w - 1u) & 0x7ffu) | ((h - 1u) & 0x7ffu) << 11 | txdepth | (last - first) << 26 | (pitched ? kTxPitchEn : 0u);
    const uint32_t dc = tx_depth_comp(t.fmt, r500);
    const uint32_t sel = raw && depth_fmt(t.fmt) ? dc << 9 | dc << 12 | dc << 15 | dc << 18 : tx_swizzle(tx_selects(t.fmt, r400_up, r500), t.swizzle);
    r.format1 = tx_format(t.fmt, r500) | sel | (cube ? kTxCube : volume ? kTx3d : 0u) | (pipe::fmt_info(t.fmt).srgb ? kTxGamma : 0u);
    r.format2 = (pitched ? (pitch_texels - 1u) & 0x3fffu : 0u) | ((w - 1u) >> 11 & 1u) << 15 | ((h - 1u) >> 11 & 1u) << 16 | tx_format_msb(t.fmt, r500);
    const uint32_t at = base + static_cast<uint32_t>(t.mem.vram) + layout.offset(first);
    r.offset = at | (layout.macro(first) ? kTxOffsetMacro : 0u) | (layout.tiled_micro(first) ? kTxOffsetMicro : 0u);
    r.border = tx_border(t.fmt, s.border, r400_up, r500);
    r.us_format = ((w - 1u) & 0x7ffu) | ((h - 1u) & 0x7ffu) << 11 | txdepth; // UNVERIFIED depth: Mesa r300_texture.c:1056
    return r;
}

// --- Fragments and targets ---

inline uint32_t compare_zs(abi::PipeCompare f) {
    constexpr uint8_t kFunc[8] = {0, 1, 3, 2, 5, 6, 4, 7}; // never, less, lequal, equal, gequal, greater, notequal, always
    return kFunc[static_cast<uint32_t>(f) & 7u];
}

// A blend factor of RB3D_BLENDCNTL: GL_ZERO is 32 and the others follow in GL order; a target without alpha has 1
inline uint32_t blend_factor(abi::PipeBlendFactor f, bool dst_alpha) {
    using F = abi::PipeBlendFactor;
    if (!dst_alpha) {
        if (f == F::kDstAlpha) f = F::kOne;
        else if (f == F::kOneMinusDstAlpha || f == F::kSrcAlphaSaturate) f = F::kZero;
    }
    const auto i = static_cast<uint32_t>(f);
    if (f == F::kSrcAlphaSaturate) return 42u;
    return i <= static_cast<uint32_t>(F::kOneMinusDstAlpha) ? 32u + i : 33u + i; // constants at 43 to 46
}
// float targets: the functions without clamp (r5xx RB3D_BLENDCNTL.COMB_FCN)
inline uint32_t blend_fcn(abi::PipeBlendEq e, bool unclamped = false) {
    constexpr uint8_t kFcn[2][5] = {{0, 2, 6, 4, 5}, {1, 3, 7, 4, 5}}; // add, src - dst, dst - src, min, max
    return kFcn[unclamped][static_cast<uint32_t>(e) % 5u];
}
inline uint32_t blend_word(abi::PipeBlendFactor src, abi::PipeBlendFactor dst, abi::PipeBlendEq eq, bool dst_alpha, bool unclamped = false) {
    return blend_fcn(eq, unclamped) << 12 | blend_factor(src, dst_alpha) << 16 | blend_factor(dst, dst_alpha) << 24;
}

// RB3D_COLOR_CHANNEL_MASK of GL's mask (red bit 0): BLUE_MASK to ALPHA_MASK are C0 to C3 in memory, R, G, B, A of
// the float targets (UNVERIFIED: the r5xx manual names the bits by colour only)
inline uint32_t channel_mask(uint32_t m, PipeFmt f) { return float_target(f) ? m & 15u : (m & 1u) << 2 | (m & 2u) | (m & 4u) >> 2 | (m & 8u); }
// US_OUT_FMT of a target: C4_8, C4_16_FP or C4_32_FP with the components in memory order
inline uint32_t us_out_fmt(PipeFmt f) {
    return f == PipeFmt::kR16G16B16A16Float ? kUsOutRgba16f : f == PipeFmt::kR32G32B32A32Float ? kUsOutRgba32f : kUsOutBgra8;
}

} // namespace fb::r300
