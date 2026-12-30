// ARM Mali-G31 (Bifrost JM v7) hardware registers and v7.xml descriptor layouts
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"
#include "drivers/mali-common/regs.h"

namespace fb::bifrost {

using namespace mali_common;

// GPU_COMMAND of the job manager generation
constexpr uint32_t kJsPresent            = 0x001Cu;
constexpr uint32_t kGpuCmdSoftReset      = 0x01u;
constexpr uint32_t kGpuCmdHardReset      = 0x02u;
constexpr uint32_t kGpuCmdCleanInvCaches = 0x08u;

// Job slots (offset 0x1800)
constexpr uint32_t kJsBase               = 0x1800u;
constexpr uint32_t kJsStride             = 0x0080u;
constexpr uint32_t kJsHeadLo             = 0x0000u;
constexpr uint32_t kJsHeadHi             = 0x0004u;
constexpr uint32_t kJsStatus             = 0x0024u;
constexpr uint32_t kJsHeadNextLo         = 0x0040u;
constexpr uint32_t kJsHeadNextHi         = 0x0044u;
constexpr uint32_t kJsAffinityNextLo     = 0x0050u;
constexpr uint32_t kJsAffinityNextHi     = 0x0054u;
constexpr uint32_t kJsConfigNext         = 0x0058u;
constexpr uint32_t kJsCommandNext        = 0x0060u;

constexpr uint32_t kJsCmdStart              = 0x01u;
constexpr uint32_t kJsCfgStartFlushCleanInv = 3u << 8;
constexpr uint32_t kJsCfgEndFlushCleanInv   = 3u << 12;
constexpr uint32_t kJsCfgThreadPri(uint32_t p) { return (p & 0xFu) << 16; }

// Proper AArch64 MAIR AS_MEMATTR & AS_TRANSCFG encodings (matching Panfrost/Panthor & mali-common):
// Slot 0: Write-Back, Read+Write Allocate, Midgard Inner Shareable (0x8F) — NEVER 0xFF (AArch64 FAULT).
// Slot 1: Non-Cacheable, Midgard Inner Shareable (0x4C).
constexpr uint64_t make_as_memattr() {
    return uint64_t(kMemattrWriteBack | memattr_alloc(true, true) | kMemattrShMidgardInner) |
           (uint64_t(kMemattrNonCached | memattr_alloc(false, false) | kMemattrShMidgardInner) << 8);
}

// AArch64 4 KiB page tables with PTW WB + RA + INA_BITS(55 - va_bits).
constexpr uint64_t make_as_transcfg(uint32_t va_bits) {
    const uint32_t bits = (va_bits >= 32u && va_bits <= 48u) ? va_bits : 48u;
    return kTranscfgAarch64_4k | kTranscfgPtwMemattrWb | kTranscfgPtwReadAlloc |
           transcfg_ina_bits(55u - bits);
}

// Bifrost JM v7 Job Types (Panfrost genxml/v7.xml enum "Job Type")
constexpr uint8_t kJobTypeNotStarted    = 0u;
constexpr uint8_t kJobTypeNull          = 1u;
constexpr uint8_t kJobTypeWriteValue    = 2u;
constexpr uint8_t kJobTypeCacheFlush    = 3u;
constexpr uint8_t kJobTypeCompute       = 4u;
constexpr uint8_t kJobTypeVertex        = 5u;
constexpr uint8_t kJobTypeGeometry      = 6u;
constexpr uint8_t kJobTypeTiler         = 7u;
constexpr uint8_t kJobTypeFused         = 8u;
constexpr uint8_t kJobTypeFragment      = 9u;
constexpr uint8_t kJobTypeIndexedVertex = 10u;

// Write Value Job Types
constexpr uint32_t kWriteValueCycleCounter = 1u;
constexpr uint32_t kWriteValueTimestamp    = 2u;
constexpr uint32_t kWriteValueZero         = 3u;
constexpr uint32_t kWriteValueImmediate8   = 4u;
constexpr uint32_t kWriteValueImmediate16  = 5u;
constexpr uint32_t kWriteValueImmediate32  = 6u;
constexpr uint32_t kWriteValueImmediate64  = 7u;

// Draw Modes (v7.xml enum "Draw Mode")
constexpr uint8_t kDrawModeNone          = 0u;
constexpr uint8_t kDrawModePoints        = 1u;
constexpr uint8_t kDrawModeLines         = 2u;
constexpr uint8_t kDrawModeLineStrip     = 4u;
constexpr uint8_t kDrawModeLineLoop      = 6u;
constexpr uint8_t kDrawModeTriangles     = 8u;
constexpr uint8_t kDrawModeTriangleStrip = 10u;
constexpr uint8_t kDrawModeTriangleFan   = 12u;

// Index Types (v7.xml enum "Index Type")
constexpr uint8_t kIndexTypeNone   = 0u;
constexpr uint8_t kIndexTypeUint8  = 1u;
constexpr uint8_t kIndexTypeUint16 = 2u;
constexpr uint8_t kIndexTypeUint32 = 3u;

// Compare Functions (v7.xml enum "Func" — identical to abi::PipeCompare)
constexpr uint8_t kFuncNever    = 0u;
constexpr uint8_t kFuncLess     = 1u;
constexpr uint8_t kFuncEqual    = 2u;
constexpr uint8_t kFuncLequal   = 3u;
constexpr uint8_t kFuncGreater  = 4u;
constexpr uint8_t kFuncNotEqual = 5u;
constexpr uint8_t kFuncGequal   = 6u;
constexpr uint8_t kFuncAlways   = 7u;

// Channel / Component Swizzle (v7.xml enum "Channel")
constexpr uint8_t kChanR = 0u;
constexpr uint8_t kChanG = 1u;
constexpr uint8_t kChanB = 2u;
constexpr uint8_t kChanA = 3u;
constexpr uint8_t kChan0 = 4u;
constexpr uint8_t kChan1 = 5u;

constexpr uint32_t pack_swizzle(uint8_t c0, uint8_t c1, uint8_t c2, uint8_t c3) {
    return uint32_t(c0 & 7u) | (uint32_t(c1 & 7u) << 3) |
           (uint32_t(c2 & 7u) << 6) | (uint32_t(c3 & 7u) << 9);
}
constexpr uint32_t kSwizzleRgba = pack_swizzle(kChanR, kChanG, kChanB, kChanA);
constexpr uint32_t kSwizzleBgra = pack_swizzle(kChanB, kChanG, kChanR, kChanA);
constexpr uint32_t kSwizzleRgb1 = pack_swizzle(kChanR, kChanG, kChanB, kChan1);

// RGB Component Order (v7.xml enum "RGB Component Order", bits [11:0] of Pixel Format)
constexpr uint32_t kCompOrderRgba = 0u;
constexpr uint32_t kCompOrderBgra = 4u;
constexpr uint32_t kCompOrderRgb1 = 16u;
constexpr uint32_t kCompOrderBgr1 = 20u;
constexpr uint32_t kCompOrderRrr1 = 227u;

// Format (v7.xml enum "Format", bits [19:12] of Pixel Format)
constexpr uint32_t kFmtRgb565     = 64u;
constexpr uint32_t kFmtRgb5A1     = 65u;
constexpr uint32_t kFmtSnap4      = 94u;
constexpr uint32_t kFmtR8Unorm    = 163u;
constexpr uint32_t kFmtR32f       = 167u;
constexpr uint32_t kFmtRg8Unorm   = 171u;
constexpr uint32_t kFmtRg32f      = 175u;
constexpr uint32_t kFmtRgb8Unorm  = 179u;
constexpr uint32_t kFmtRgb32f     = 183u;
constexpr uint32_t kFmtRgba4Unorm = 186u;
constexpr uint32_t kFmtRgba8Unorm = 187u;
constexpr uint32_t kFmtRgba32f    = 191u;
constexpr uint32_t kFmtRgba8Tb    = 237u;

constexpr uint32_t pack_pixel_format(uint32_t fmt, uint32_t comp_order = kCompOrderRgba, bool srgb = false) {
    return (comp_order & 0xFFFu) | ((fmt & 0xFFu) << 12) | (srgb ? (1u << 20) : 0u);
}

// Block Format (v7.xml enum "Block Format")
constexpr uint8_t kBlockFormatNoWrite     = 0u;
constexpr uint8_t kBlockFormatInterleaved = 1u;
constexpr uint8_t kBlockFormatLinear      = 2u;
constexpr uint8_t kBlockFormatAfbc        = 12u;

// Color Buffer Internal Format (v7.xml)
constexpr uint8_t kInternalFmtRaw      = 0u;
constexpr uint8_t kInternalFmtR8G8B8A8 = 1u;

// Color Format (writeback, v7.xml)
constexpr uint8_t kColorFmtR8G8B8A8 = 19u;
constexpr uint8_t kColorFmtR5G6B5   = 21u;

// ZS Format / Z Internal Format (v7.xml)
constexpr uint8_t kZsFmtD16   = 1u;
constexpr uint8_t kZsFmtD24   = 2u;
constexpr uint8_t kZsFmtD24X8 = 4u;
constexpr uint8_t kZsFmtD24S8 = 5u;
constexpr uint8_t kZInternalD16 = 0u;
constexpr uint8_t kZInternalD24 = 1u;
constexpr uint8_t kZInternalD32 = 2u;

// Pixel Kill / Depth Source / Shader Register Allocation (v7.xml)
constexpr uint8_t kPixelKillForceEarly  = 0u;
constexpr uint8_t kPixelKillStrongEarly = 1u;
constexpr uint8_t kPixelKillWeakEarly   = 2u;
constexpr uint8_t kPixelKillForceLate   = 3u;

constexpr uint8_t kDepthSourceMin           = 0u;
constexpr uint8_t kDepthSourceMax           = 1u;
constexpr uint8_t kDepthSourceFixedFunction = 2u;
constexpr uint8_t kDepthSourceShader        = 3u;

constexpr uint8_t kRegAlloc64 = 0u;
constexpr uint8_t kRegAlloc32 = 2u;

// Blend Enums (v7.xml)
constexpr uint8_t kBlendModeShader        = 0u;
constexpr uint8_t kBlendModeOpaque        = 1u;
constexpr uint8_t kBlendModeFixedFunction = 2u;
constexpr uint8_t kBlendModeOff           = 3u;

constexpr uint8_t kBlendOpAZero = 1u;
constexpr uint8_t kBlendOpASrc  = 2u;
constexpr uint8_t kBlendOpADest = 3u;

constexpr uint8_t kBlendOpBSrcMinusDest = 0u;
constexpr uint8_t kBlendOpBSrcPlusDest  = 1u;
constexpr uint8_t kBlendOpBSrc          = 2u;
constexpr uint8_t kBlendOpBDest         = 3u;

constexpr uint8_t kBlendOpCZero      = 1u;
constexpr uint8_t kBlendOpCSrc       = 2u;
constexpr uint8_t kBlendOpCDest      = 3u;
constexpr uint8_t kBlendOpCSrcX2     = 4u;
constexpr uint8_t kBlendOpCSrcAlpha  = 5u;
constexpr uint8_t kBlendOpCDestAlpha = 6u;
constexpr uint8_t kBlendOpCConstant  = 7u;

constexpr uint8_t kRegFileFmtF16 = 0u;
constexpr uint8_t kRegFileFmtF32 = 1u;

// Texture / Sampler Enums (v7.xml)
constexpr uint8_t kTexDimCube = 0u;
constexpr uint8_t kTexDim1D   = 1u;
constexpr uint8_t kTexDim2D   = 2u;
constexpr uint8_t kTexDim3D   = 3u;

constexpr uint8_t kTexLayoutTiled  = 1u;
constexpr uint8_t kTexLayoutLinear = 2u;

constexpr uint8_t kWrapRepeat         = 8u;
constexpr uint8_t kWrapClampToEdge    = 9u;
constexpr uint8_t kWrapClampToBorder  = 11u;
constexpr uint8_t kWrapMirroredRepeat = 12u;

constexpr uint8_t kMipmapNearest = 0u;
constexpr uint8_t kMipmapNone    = 1u;
constexpr uint8_t kMipmapLinear  = 3u;

// Attribute Type (v7.xml)
constexpr uint8_t kAttrType1D = 1u;

// Little-endian helpers for descriptor words
inline uint32_t f32_bits(float f) { return __builtin_bit_cast(uint32_t, f); }

inline void wr_w32(uint32_t* words, size_t idx, uint32_t val) {
    words[idx] = abi::cpu_to_le32(val);
}

inline void wr_w64(uint32_t* words, size_t idx, uint64_t val) {
    words[idx]     = abi::cpu_to_le32(static_cast<uint32_t>(val & 0xFFFFFFFFULL));
    words[idx + 1] = abi::cpu_to_le32(static_cast<uint32_t>(val >> 32));
}

inline uint32_t rd_w32(const uint32_t* words, size_t idx) {
    return abi::le32_to_cpu(words[idx]);
}

inline uint64_t rd_w64(const uint32_t* words, size_t idx) {
    return uint64_t(abi::le32_to_cpu(words[idx])) |
           (uint64_t(abi::le32_to_cpu(words[idx + 1])) << 32);
}

// ============================================================================
// Bifrost JM v7 Descriptors (Panfrost genxml/v7.xml exact bit layouts)
// ============================================================================

// Job Header (32 bytes = 8 words, v7.xml "Job Header")
struct JobHeader {
    uint32_t words[8];
};
static_assert(sizeof(JobHeader) == 32);

inline void pack_job_header(JobHeader& h, uint8_t job_type, uint16_t index,
                            uint16_t dep1 = 0u, uint16_t dep2 = 0u,
                            uint64_t next = 0u, bool barrier = false,
                            bool inv_cache = false, bool tex_mapper = false) {
    h = {};
    uint32_t w4 = 1u // Is 64b = true
                | (uint32_t(job_type & 0x7Fu) << 1)
                | (barrier ? (1u << 8) : 0u)
                | (inv_cache ? (1u << 9) : 0u)
                | (tex_mapper ? (1u << 12) : 0u)
                | (uint32_t(index) << 16);
    uint32_t w5 = uint32_t(dep1) | (uint32_t(dep2) << 16);
    wr_w32(h.words, 4, w4);
    wr_w32(h.words, 5, w5);
    wr_w64(h.words, 6, next);
}

// WRITE_VALUE Job (64 bytes: 32B Header + 24B Payload + 8B pad)
struct alignas(64) WriteValueJob {
    JobHeader header;
    uint32_t  payload[8]; // words 0..1: Address, word 2: Type, words 4..5: Immediate Value
};
static_assert(sizeof(WriteValueJob) == 64);

inline void pack_write_value_job(WriteValueJob& j, uint16_t index, uint64_t address,
                                 uint32_t value_type, uint64_t imm = 0u, uint64_t next = 0u) {
    j = {};
    pack_job_header(j.header, kJobTypeWriteValue, index, 0u, 0u, next);
    wr_w64(j.payload, 0, address);
    wr_w32(j.payload, 2, value_type);
    wr_w64(j.payload, 4, imm);
}

// Framebuffer Pointer (64-bit, v7.xml "Framebuffer pointer")
// bit 0: Type (1 = MFBD), bit 1: ZS CRC Extension present, bits [5:2]: rt_count - 1, bits [63:6]: Pointer >> 6
constexpr uint64_t pack_fbd_pointer(uint64_t mfbd_va, uint32_t rt_count = 1u, bool has_zs_crc = false) {
    const uint32_t rts = rt_count ? (rt_count - 1u) : 0u;
    return (mfbd_va & ~0x3FULL) | 1ULL | (has_zs_crc ? 2ULL : 0ULL) | ((uint64_t(rts) & 0xFULL) << 2);
}

// Multi-Framebuffer Descriptor Parameters + Padding (128 bytes = 32 words, v7.xml aggregate "Framebuffer")
struct alignas(64) MfbdDescriptor {
    uint32_t words[16];   // Framebuffer Parameters (offset 0..63)
    uint32_t padding[16]; // Framebuffer Padding (offset 64..127)
};
static_assert(sizeof(MfbdDescriptor) == 128);

struct MfbdConfig {
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t bound_min_x = 0;
    uint32_t bound_min_y = 0;
    uint32_t bound_max_x = 0; // inclusive pixel max (width - 1)
    uint32_t bound_max_y = 0; // inclusive pixel max (height - 1)
    uint32_t rt_count = 1;
    uint32_t tile_size_px = 256;     // 16x16 = 256 pixels
    uint32_t color_buf_alloc = 1024; // bytes in tile buffer (16*16*4 = 1024)
    uint64_t sample_locations_va = 0;
    uint64_t frame_shader_dcds_va = 0;
    uint64_t tiler_va = 0;
    bool     has_zs_crc = false;
    bool     z_write_en = false;
    bool     z_preload_en = false;
    bool     z_unload_en = false;
    uint8_t  z_internal_fmt = kZInternalD24;
    float    z_clear = 1.0f;
    bool     s_write_en = false;
    uint8_t  s_clear = 0u;
    uint8_t  pre_frame0 = 0u;
};

inline uint32_t log2_u32(uint32_t v) {
    uint32_t r = 0u;
    while (v > 1u) { v >>= 1; ++r; }
    return r;
}

inline void pack_mfbd(MfbdDescriptor& fb, const MfbdConfig& c) {
    fb = {};
    wr_w32(fb.words, 0, uint32_t(c.pre_frame0 & 7u));
    wr_w64(fb.words, 4, c.sample_locations_va);
    wr_w64(fb.words, 6, c.frame_shader_dcds_va);
    const uint32_t w_m1 = c.width ? (c.width - 1u) : 0u;
    const uint32_t h_m1 = c.height ? (c.height - 1u) : 0u;
    wr_w32(fb.words, 8, (w_m1 & 0xFFFFu) | ((h_m1 & 0xFFFFu) << 16));
    wr_w32(fb.words, 9, (c.bound_min_x & 0xFFFFu) | ((c.bound_min_y & 0xFFFFu) << 16));
    const uint32_t max_x = c.bound_max_x ? c.bound_max_x : w_m1;
    const uint32_t max_y = c.bound_max_y ? c.bound_max_y : h_m1;
    wr_w32(fb.words, 10, (max_x & 0xFFFFu) | ((max_y & 0xFFFFu) << 16));
    const uint32_t eff_tile_log2 = log2_u32(c.tile_size_px ? c.tile_size_px : 256u);
    const uint32_t rt_m1 = c.rt_count ? (c.rt_count - 1u) : 0u;
    const uint32_t cbuf_kb = (c.color_buf_alloc >> 10) & 0xFFu;
    const uint32_t w11 = ((eff_tile_log2 & 0xFu) << 9)
                       | ((rt_m1 & 0xFu) << 19)
                       | (cbuf_kb << 24);
    wr_w32(fb.words, 11, w11);
    const uint32_t w12 = uint32_t(c.s_clear)
                       | (c.s_write_en ? (1u << 8) : 0u)
                       | (uint32_t(c.z_internal_fmt & 3u) << 16)
                       | (c.z_write_en ? (1u << 18) : 0u)
                       | (c.z_preload_en ? (1u << 19) : 0u)
                       | (c.z_unload_en ? (1u << 20) : 0u)
                       | (c.has_zs_crc ? (1u << 21) : 0u);
    wr_w32(fb.words, 12, w12);
    wr_w32(fb.words, 13, f32_bits(c.z_clear));
    wr_w64(fb.words, 14, c.tiler_va);
}

// ZS CRC Extension Descriptor (64 bytes = 16 words, v7.xml "ZS CRC Extension" / "ZS Target")
struct alignas(64) ZsCrcExtensionDesc {
    uint32_t words[16];
};
static_assert(sizeof(ZsCrcExtensionDesc) == 64);

inline void pack_zs_target(ZsCrcExtensionDesc& z, uint64_t base_va, uint32_t row_stride,
                           uint8_t write_fmt = kZsFmtD24S8, bool clean_tile_write = true) {
    z = {};
    const uint32_t w3 = uint32_t(write_fmt & 0xFu)
                      | (uint32_t(kBlockFormatLinear & 0xFu) << 4)
                      | (clean_tile_write ? (1u << 10) : 0u);
    wr_w32(z.words, 3, w3);
    wr_w64(z.words, 4, base_va);
    wr_w32(z.words, 6, row_stride);
    wr_w32(z.words, 7, 0u);
}

// Render Target Descriptor (64 bytes = 16 words, v7.xml "RGB Render Target")
struct alignas(64) RenderTargetDescriptor {
    uint32_t words[16];
};
static_assert(sizeof(RenderTargetDescriptor) == 64);

struct RtConfig {
    uint64_t base_va = 0;
    uint32_t row_stride = 0;
    uint32_t swizzle = kSwizzleRgba;
    uint32_t clear_rgba = 0;
    uint8_t  internal_fmt = kInternalFmtR8G8B8A8;
    uint8_t  writeback_fmt = kColorFmtR8G8B8A8;
    uint8_t  block_fmt = kBlockFormatLinear;
    uint16_t internal_buf_off = 0; // bytes (multiple of 16)
    bool     write_enable = true;
    bool     clean_tile_write = true;
    bool     srgb = false;
    bool     dither = false;
};

inline void pack_render_target(RenderTargetDescriptor& rt, const RtConfig& c) {
    rt = {};
    const uint32_t w0 = (((uint32_t(c.internal_buf_off) >> 4) & 0xFFFu) << 4)
                      | (uint32_t(c.internal_fmt & 0x3Fu) << 26);
    const uint32_t w1 = (c.write_enable ? 1u : 0u)
                      | (uint32_t(c.writeback_fmt & 0x1Fu) << 3)
                      | (uint32_t(c.block_fmt & 0xFu) << 8)
                      | (c.srgb ? (1u << 14) : 0u)
                      | (c.dither ? (1u << 15) : 0u)
                      | ((c.swizzle & 0xFFFu) << 16)
                      | (c.clean_tile_write ? (1u << 31) : 0u);
    wr_w32(rt.words, 0, w0);
    wr_w32(rt.words, 1, w1);
    wr_w64(rt.words, 8, c.base_va);
    wr_w32(rt.words, 10, c.row_stride);
    wr_w32(rt.words, 11, 0u);
    wr_w32(rt.words, 12, c.clear_rgba);
    wr_w32(rt.words, 13, 0u);
    wr_w32(rt.words, 14, 0u);
    wr_w32(rt.words, 15, 0u);
}

// Fragment Job Descriptor (64 bytes = 16 words, v7.xml aggregate "Fragment Job")
struct alignas(64) FragmentJob {
    JobHeader header;
    uint32_t  payload[8]; // word 0: bound_min, word 1: bound_max, words 2..3: fbd_pointer
};
static_assert(sizeof(FragmentJob) == 64);

inline void pack_fragment_job(FragmentJob& f, uint16_t index,
                              uint32_t min_tx, uint32_t min_ty,
                              uint32_t max_tx, uint32_t max_ty,
                              uint64_t fbd_pointer,
                              uint16_t dep1 = 0u, uint16_t dep2 = 0u,
                              uint64_t next = 0u) {
    f = {};
    pack_job_header(f.header, kJobTypeFragment, index, dep1, dep2, next);
    wr_w32(f.payload, 0, (min_tx & 0xFFFu) | ((min_ty & 0xFFFu) << 16));
    wr_w32(f.payload, 1, (max_tx & 0xFFFu) | ((max_ty & 0xFFFu) << 16));
    wr_w64(f.payload, 2, fbd_pointer);
}

// Tiler Heap Descriptor (32 bytes = 8 words, v7.xml "Tiler Heap")
struct alignas(64) TilerHeapDesc {
    uint32_t words[8];
};
static_assert(sizeof(TilerHeapDesc) == 64);

inline void pack_tiler_heap(TilerHeapDesc& h, uint64_t base_va, uint32_t size_bytes) {
    h = {};
    const uint32_t aligned_sz = size_bytes & ~4095u;
    wr_w32(h.words, 1, aligned_sz);
    wr_w64(h.words, 2, base_va);
    wr_w64(h.words, 4, base_va);
    wr_w64(h.words, 6, base_va + aligned_sz);
}

// Tiler Context Descriptor (192 bytes = 48 words, 64-byte aligned, v7.xml "Tiler Context")
struct alignas(64) TilerContextDesc {
    uint32_t words[48];
};
static_assert(sizeof(TilerContextDesc) == 192);

inline void pack_tiler_context(TilerContextDesc& tc, uint64_t polygon_list_va,
                               uint64_t heap_va, uint32_t fb_width, uint32_t fb_height,
                               uint16_t hierarchy_mask = 0x28u) {
    tc = {};
    wr_w64(tc.words, 0, polygon_list_va);
    wr_w32(tc.words, 2, uint32_t(hierarchy_mask & 0x1FFFu));
    const uint32_t w_m1 = fb_width ? (fb_width - 1u) : 0u;
    const uint32_t h_m1 = fb_height ? (fb_height - 1u) : 0u;
    wr_w32(tc.words, 3, (w_m1 & 0xFFFFu) | ((h_m1 & 0xFFFFu) << 16));
    wr_w64(tc.words, 6, heap_va);
}

// Viewport Descriptor (32 bytes = 8 words, v7.xml "Viewport")
struct alignas(32) ViewportDesc {
    uint32_t words[8];
};
static_assert(sizeof(ViewportDesc) == 32);

inline void pack_viewport(ViewportDesc& vp,
                          float min_x, float min_y, float max_x, float max_y,
                          float min_z, float max_z,
                          uint16_t sc_min_x, uint16_t sc_min_y,
                          uint16_t sc_max_x, uint16_t sc_max_y) {
    vp = {};
    wr_w32(vp.words, 0, f32_bits(min_x));
    wr_w32(vp.words, 1, f32_bits(min_y));
    wr_w32(vp.words, 2, f32_bits(max_x));
    wr_w32(vp.words, 3, f32_bits(max_y));
    wr_w32(vp.words, 4, f32_bits(min_z));
    wr_w32(vp.words, 5, f32_bits(max_z));
    wr_w32(vp.words, 6, uint32_t(sc_min_x) | (uint32_t(sc_min_y) << 16));
    wr_w32(vp.words, 7, uint32_t(sc_max_x) | (uint32_t(sc_max_y) << 16));
}

// Attribute Buffer Descriptor (16 bytes = 4 words, v7.xml "Attribute Buffer")
struct alignas(16) AttributeBufferDesc {
    uint32_t words[4];
};
static_assert(sizeof(AttributeBufferDesc) == 16);

inline void pack_attribute_buffer(AttributeBufferDesc& ab, uint64_t ptr_va,
                                  uint32_t stride, uint32_t size_bytes,
                                  uint8_t type = kAttrType1D) {
    ab = {};
    const uint64_t w01 = uint64_t(type & 0x3Fu) | ((ptr_va >> 6) << 6);
    wr_w64(ab.words, 0, w01);
    wr_w32(ab.words, 2, stride);
    wr_w32(ab.words, 3, size_bytes);
}

// Attribute Descriptor (8 bytes = 2 words, v7.xml "Attribute")
struct alignas(8) AttributeDesc {
    uint32_t words[2];
};
static_assert(sizeof(AttributeDesc) == 8);

inline void pack_attribute(AttributeDesc& a, uint16_t buf_index, uint32_t pixel_format,
                           int32_t offset = 0, bool offset_enable = true) {
    a = {};
    const uint32_t w0 = uint32_t(buf_index & 0x1FFu)
                      | (offset_enable ? (1u << 9) : 0u)
                      | ((pixel_format & 0x3FFFFFu) << 10);
    wr_w32(a.words, 0, w0);
    wr_w32(a.words, 1, static_cast<uint32_t>(offset));
}

// Uniform Buffer Descriptor (8 bytes = 2 words, v7.xml "Uniform Buffer")
struct alignas(8) UniformBufferDesc {
    uint32_t words[2];
};
static_assert(sizeof(UniformBufferDesc) == 8);

inline void pack_uniform_buffer(UniformBufferDesc& ub, uint64_t ptr_va, uint32_t entries_16b) {
    ub = {};
    const uint32_t cnt = entries_16b ? (entries_16b - 1u) : 0u;
    const uint64_t v = uint64_t(cnt & 0xFFFu) | ((ptr_va >> 4) << 12);
    wr_w64(ub.words, 0, v);
}

// Surface With Stride (16 bytes = 4 words, v7.xml "Surface With Stride")
struct alignas(16) SurfaceWithStrideDesc {
    uint32_t words[4];
};
static_assert(sizeof(SurfaceWithStrideDesc) == 16);

inline void pack_surface_with_stride(SurfaceWithStrideDesc& s, uint64_t ptr_va,
                                     int32_t row_stride, int32_t surface_stride = 0) {
    s = {};
    wr_w64(s.words, 0, ptr_va);
    wr_w32(s.words, 2, static_cast<uint32_t>(row_stride));
    wr_w32(s.words, 3, static_cast<uint32_t>(surface_stride));
}

// Texture Descriptor (32 bytes = 8 words, v7.xml "Texture")
struct alignas(32) TextureDesc {
    uint32_t words[8];
};
static_assert(sizeof(TextureDesc) == 32);

inline void pack_texture(TextureDesc& t, uint32_t width, uint32_t height,
                         uint32_t pixel_format, uint32_t swizzle,
                         uint64_t surfaces_va, uint8_t layout = kTexLayoutLinear,
                         uint8_t levels = 1u, bool normalize_coords = false) {
    t = {};
    const uint32_t w0 = 2u // Type = 2 (Texture)
                      | (uint32_t(kTexDim2D & 3u) << 4)
                      | (normalize_coords ? (1u << 9) : 0u)
                      | ((pixel_format & 0x3FFFFFu) << 10);
    const uint32_t w_m1 = width ? (width - 1u) : 0u;
    const uint32_t h_m1 = height ? (height - 1u) : 0u;
    const uint32_t w1 = (w_m1 & 0xFFFFu) | ((h_m1 & 0xFFFFu) << 16);
    const uint32_t lvl_m1 = levels ? (levels - 1u) : 0u;
    const uint32_t w2 = (swizzle & 0xFFFu)
                      | (uint32_t(layout & 0xFu) << 12)
                      | ((lvl_m1 & 0x1Fu) << 16);
    wr_w32(t.words, 0, w0);
    wr_w32(t.words, 1, w1);
    wr_w32(t.words, 2, w2);
    wr_w32(t.words, 3, 0u); // min_lod=0, sample_count=1 (log2=0), max_lod=0
    wr_w64(t.words, 4, surfaces_va);
    wr_w32(t.words, 6, 0u); // array_size = 1 (minus 1 = 0)
    wr_w32(t.words, 7, 0u); // depth = 1 (minus 1 = 0)
}

// Sampler Descriptor (32 bytes = 8 words, v7.xml "Sampler")
struct alignas(32) SamplerDesc {
    uint32_t words[8];
};
static_assert(sizeof(SamplerDesc) == 32);

inline void pack_sampler(SamplerDesc& s, uint8_t wrap_s, uint8_t wrap_t,
                         bool min_nearest, bool mag_nearest,
                         uint8_t mipmap_mode = kMipmapNone,
                         bool normalized_coords = true) {
    s = {};
    const uint32_t w0 = 1u // Type = 1 (Sampler)
                      | (uint32_t(kWrapClampToEdge & 0xFu) << 8)
                      | (uint32_t(wrap_t & 0xFu) << 12)
                      | (uint32_t(wrap_s & 0xFu) << 16)
                      | (1u << 21) // Round to nearest even
                      | (1u << 23) // Seamless Cube Map
                      | (normalized_coords ? (1u << 25) : 0u)
                      | (1u << 26) // Clamp integer array indices
                      | (min_nearest ? (1u << 27) : 0u)
                      | (mag_nearest ? (1u << 28) : 0u)
                      | (uint32_t(mipmap_mode & 3u) << 30);
    wr_w32(s.words, 0, w0);
}

// Blend Function (12 bits, v7.xml "Blend Function")
constexpr uint32_t pack_blend_func(uint8_t a, bool neg_a, uint8_t b, bool neg_b,
                                   uint8_t c, bool inv_c) {
    return uint32_t(a & 3u)
         | (neg_a ? (1u << 3) : 0u)
         | (uint32_t(b & 3u) << 4)
         | (neg_b ? (1u << 7) : 0u)
         | (uint32_t(c & 7u) << 8)
         | (inv_c ? (1u << 11) : 0u);
}

// Blend Descriptor (16 bytes = 4 words, v7.xml "Blend")
struct alignas(16) BlendDesc {
    uint32_t words[4];
};
static_assert(sizeof(BlendDesc) == 16);

struct BlendConfig {
    bool     enable = true;
    bool     load_dest = false;
    bool     srgb = false;
    bool     round_to_fb = true;
    uint16_t constant_u16 = 0u;
    uint32_t rgb_func = pack_blend_func(kBlendOpASrc, false, kBlendOpBDest, false, kBlendOpCZero, false);
    uint32_t alpha_func = pack_blend_func(kBlendOpASrc, false, kBlendOpBDest, false, kBlendOpCZero, false);
    uint8_t  color_mask = 0xFu;
    uint8_t  mode = kBlendModeOpaque;
    uint8_t  num_comps = 4u;
    uint8_t  rt_index = 0u;
    uint32_t internal_mem_fmt = pack_pixel_format(kFmtRgba8Tb, kCompOrderRgba, false);
    uint8_t  reg_fmt = kRegFileFmtF32;
};

inline void pack_blend(BlendDesc& b, const BlendConfig& c) {
    b = {};
    const uint32_t w0 = (c.load_dest ? 1u : 0u)
                      | (c.enable ? (1u << 9) : 0u)
                      | (c.srgb ? (1u << 10) : 0u)
                      | (c.round_to_fb ? (1u << 11) : 0u)
                      | (uint32_t(c.constant_u16) << 16);
    const uint32_t w1 = (c.rgb_func & 0xFFFu)
                      | ((c.alpha_func & 0xFFFu) << 12)
                      | (uint32_t(c.color_mask & 0xFu) << 28);
    const uint32_t comps_m1 = c.num_comps ? (c.num_comps - 1u) : 0u;
    const uint32_t w2 = uint32_t(c.mode & 3u)
                      | ((comps_m1 & 3u) << 3)
                      | (uint32_t(c.rt_index & 0xFu) << 16);
    const uint32_t w3 = (c.internal_mem_fmt & 0x3FFFFFu)
                      | (uint32_t(c.reg_fmt & 7u) << 24);
    wr_w32(b.words, 0, w0);
    wr_w32(b.words, 1, w1);
    wr_w32(b.words, 2, w2);
    wr_w32(b.words, 3, w3);
}

// Renderer State Descriptor (64 bytes = 16 words, v7.xml "Renderer State")
struct alignas(64) RendererStateDesc {
    uint32_t words[16];
};
static_assert(sizeof(RendererStateDesc) == 64);

struct RsdConfig {
    uint64_t shader_va = 0;
    uint16_t sampler_count = 0;
    uint16_t texture_count = 0;
    uint16_t attribute_count = 0;
    uint16_t varying_count = 0;
    uint8_t  ubo_count = 0;
    uint8_t  depth_source = kDepthSourceFixedFunction;
    uint8_t  reg_alloc = kRegAlloc32;
    uint8_t  pixel_kill = kPixelKillForceEarly;
    uint8_t  zs_update = kPixelKillForceEarly;
    bool     allow_fpk = true;
    bool     allow_fpk_killed = true;
    bool     wait_dep6 = false;
    bool     wait_dep7 = false;
    uint8_t  depth_func = kFuncAlways;
    bool     depth_write = false;
    uint16_t sample_mask = 0xFFFFu;
    bool     is_fragment = true;
    bool     is_compute = false;
    bool     preload_coverage = true;
    bool     preload_sample_id = true;
    bool     preload_frag_pos = false;
    bool     preload_vertex_id = false;
    bool     preload_instance_id = false;
    bool     preload_pos_ptr = false;
    bool     preload_local_id = false;
    bool     preload_wg_id = false;
    bool     preload_global_id = false;
};

inline void pack_rsd(RendererStateDesc& rsd, const RsdConfig& c) {
    rsd = {};
    // Words 0..3: Shader
    wr_w64(rsd.words, 0, c.shader_va);
    wr_w32(rsd.words, 2, uint32_t(c.sampler_count) | (uint32_t(c.texture_count) << 16));
    wr_w32(rsd.words, 3, uint32_t(c.attribute_count) | (uint32_t(c.varying_count) << 16));
    // Word 4: Renderer Properties
    const uint32_t w4 = uint32_t(c.ubo_count)
                      | (uint32_t(c.depth_source & 3u) << 8)
                      | (uint32_t(c.reg_alloc & 3u) << 12)
                      | (c.allow_fpk ? (1u << 19) : 0u)
                      | (c.allow_fpk_killed ? (1u << 20) : 0u)
                      | (uint32_t(c.pixel_kill & 3u) << 21)
                      | (uint32_t(c.zs_update & 3u) << 23)
                      | (c.wait_dep6 ? (1u << 30) : 0u)
                      | (c.wait_dep7 ? (1u << 31) : 0u);
    wr_w32(rsd.words, 4, w4);
    // Word 8: Multisample, Misc
    const uint32_t w8 = uint32_t(c.sample_mask)
                      | (1u << 19) // Fixed-function depth range fixed
                      | (uint32_t(c.depth_func & 7u) << 24)
                      | (c.depth_write ? (1u << 27) : 0u);
    wr_w32(rsd.words, 8, w8);
    // Word 9: Stencil Mask, Misc (alpha test = ALWAYS)
    const uint32_t w9 = uint32_t(kFuncAlways) << 21;
    wr_w32(rsd.words, 9, w9);
    // Word 10..11: Stencil front/back = ALWAYS
    wr_w32(rsd.words, 10, uint32_t(kFuncAlways) << 16);
    wr_w32(rsd.words, 11, uint32_t(kFuncAlways) << 16);
    // Word 12: Preload
    uint32_t w12 = 0u;
    if (c.is_fragment) {
        if (c.preload_coverage)  w12 |= (1u << 7);
        if (c.preload_frag_pos)  w12 |= (1u << 11);
        if (c.preload_sample_id) w12 |= (1u << 13);
    } else if (c.is_compute) {
        if (c.preload_local_id)  w12 |= (1u << 10);
        if (c.preload_wg_id)     w12 |= (1u << 13) | (1u << 14) | (1u << 15);
        if (c.preload_global_id) w12 |= (1u << 16) | (1u << 17) | (1u << 18);
    } else {
        if (c.preload_pos_ptr)     w12 |= (1u << 10) | (1u << 11);
        if (c.preload_vertex_id)   w12 |= (1u << 13);
        if (c.preload_instance_id) w12 |= (1u << 14);
    }
    wr_w32(rsd.words, 12, w12);
}

// Draw Call Descriptor (128 bytes = 32 words, v7.xml "Draw")
struct alignas(64) DrawDesc {
    uint32_t words[32];
};
static_assert(sizeof(DrawDesc) == 128);

struct DrawConfig {
    bool     four_comps_per_vertex = true;
    bool     front_face_ccw = false;
    bool     cull_front = false;
    bool     cull_back = false;
    uint8_t  flat_shading_vertex = 0u;
    bool     clean_fragment_write = false;
    int32_t  offset_start = 0;
    uint64_t position_va = 0;
    uint64_t ubos_va = 0;
    uint64_t textures_va = 0;
    uint64_t samplers_va = 0;
    uint64_t push_uniforms_va = 0;
    uint64_t state_va = 0; // RSD (+ BlendDesc immediately after for fragment)
    uint64_t attr_bufs_va = 0;
    uint64_t attrs_va = 0;
    uint64_t varying_bufs_va = 0;
    uint64_t varyings_va = 0;
    uint64_t viewport_va = 0;
    uint64_t thread_storage_va = 0;
};

inline void pack_draw(DrawDesc& d, const DrawConfig& c) {
    d = {};
    // Instance Size / Instance Primitive Size = padded 1 (encoded as 0x00 in v7 padded: 1 << 0 * (2*0+1) = 1 -> byte 0)
    const uint32_t w0 = (c.four_comps_per_vertex ? 1u : 0u)
                      | (1u << 1) // Draw Descriptor Is 64b = true
                      | (c.front_face_ccw ? (1u << 5) : 0u)
                      | (c.cull_front ? (1u << 6) : 0u)
                      | (c.cull_back ? (1u << 7) : 0u)
                      | (uint32_t(c.flat_shading_vertex & 1u) << 8)
                      | (c.clean_fragment_write ? (1u << 11) : 0u);
    wr_w32(d.words, 0, w0);
    wr_w32(d.words, 1, static_cast<uint32_t>(c.offset_start));
    wr_w64(d.words, 4, c.position_va);
    wr_w64(d.words, 6, c.ubos_va);
    wr_w64(d.words, 8, c.textures_va);
    wr_w64(d.words, 10, c.samplers_va);
    wr_w64(d.words, 12, c.push_uniforms_va);
    wr_w64(d.words, 14, c.state_va);
    wr_w64(d.words, 16, c.attr_bufs_va);
    wr_w64(d.words, 18, c.attrs_va);
    wr_w64(d.words, 20, c.varying_bufs_va);
    wr_w64(d.words, 22, c.varyings_va);
    wr_w64(d.words, 24, c.viewport_va);
    wr_w64(d.words, 28, c.thread_storage_va);
}

// Invocation (8 bytes = 2 words, v7.xml "Invocation")
inline void pack_invocation(uint32_t* words, uint32_t vertex_count) {
    const uint32_t inv_m1 = vertex_count ? (vertex_count - 1u) : 0u;
    uint32_t shift = 0u;
    uint32_t v = inv_m1;
    while (v) { v >>= 1; ++shift; }
    if (shift < 1u) shift = 1u;
    wr_w32(words, 0, inv_m1);
    // Workgroups X/Y/Z shifts = shift, Thread group split = 2 (Panfrost default)
    const uint32_t w1 = ((shift & 0x3Fu) << 10)
                      | ((shift & 0x3Fu) << 16)
                      | ((shift & 0x3Fu) << 22)
                      | (2u << 28);
    wr_w32(words, 1, w1);
}

// Tiler Job Descriptor (256 bytes = 64 words, v7.xml aggregate "Tiler Job")
//   0..31:   Job Header
//  32..39:   Invocation
//  40..63:   Primitive (6 words)
//  64..71:   Primitive Size (2 words)
//  72..79:   Tiler Pointer (2 words)
//  80..127:  Padding (12 words)
// 128..255:  Draw (32 words)
struct alignas(64) TilerJob {
    JobHeader header;
    uint32_t  invocation[2];
    uint32_t  primitive[6];
    uint32_t  prim_size[2];
    uint32_t  tiler[2];
    uint32_t  padding[12];
    DrawDesc  draw;
};
static_assert(sizeof(TilerJob) == 256);

struct TilerJobConfig {
    uint16_t index = 1u;
    uint16_t dep1 = 0u;
    uint16_t dep2 = 0u;
    uint64_t next = 0u;
    uint8_t  draw_mode = kDrawModeTriangles;
    uint8_t  index_type = kIndexTypeNone;
    uint32_t index_count = 0u;
    int32_t  base_vertex = 0;
    uint64_t indices_va = 0u;
    float    point_size = 1.0f;
    uint64_t tiler_ctx_va = 0u;
    bool     first_provoking = true;
    bool     low_depth_cull = true;
    bool     high_depth_cull = true;
    DrawConfig draw{};
};

inline void pack_tiler_job(TilerJob& tj, const TilerJobConfig& c) {
    tj = {};
    pack_job_header(tj.header, kJobTypeTiler, c.index, c.dep1, c.dep2, c.next,
                    false, false, c.draw.textures_va != 0u);
    pack_invocation(tj.invocation, c.index_count);
    const uint32_t pw0 = uint32_t(c.draw_mode)
                       | (uint32_t(c.index_type & 7u) << 8)
                       | (c.first_provoking ? (1u << 15) : 0u)
                       | (c.low_depth_cull ? (1u << 16) : 0u)
                       | (c.high_depth_cull ? (1u << 17) : 0u)
                       | (5u << 26); // Job Task Split = 5
    wr_w32(tj.primitive, 0, pw0);
    wr_w32(tj.primitive, 1, static_cast<uint32_t>(c.base_vertex));
    wr_w32(tj.primitive, 2, 0u);
    wr_w32(tj.primitive, 3, c.index_count ? (c.index_count - 1u) : 0u);
    wr_w64(tj.primitive, 4, c.indices_va);
    wr_w32(tj.prim_size, 0, f32_bits(c.point_size));
    wr_w64(tj.tiler, 0, c.tiler_ctx_va);
    pack_draw(tj.draw, c.draw);
}

// Compute / Vertex Job Descriptor (192 bytes = 48 words, v7.xml aggregate "Compute Job")
struct alignas(64) ComputeJob {
    JobHeader header;
    uint32_t  invocation[2];
    uint32_t  params[6];
    DrawDesc  draw;
};
static_assert(sizeof(ComputeJob) == 192);

inline void pack_vertex_job(ComputeJob& vj, uint16_t index, uint32_t vertex_count,
                            const DrawConfig& draw, uint16_t dep1 = 0u, uint64_t next = 0u) {
    vj = {};
    pack_job_header(vj.header, kJobTypeVertex, index, dep1, 0u, next,
                    false, false, draw.textures_va != 0u);
    pack_invocation(vj.invocation, vertex_count);
    wr_w32(vj.params, 0, 5u << 26); // Job Task Split = 5
    pack_draw(vj.draw, draw);
}

// 3D Compute Invocation packing (Panfrost panfrost_pack_work_groups_compute, v7.xml "Invocation")
inline void pack_compute_invocation(uint32_t* words,
                                    uint32_t num_x, uint32_t num_y, uint32_t num_z,
                                    uint32_t size_x, uint32_t size_y, uint32_t size_z) {
    auto bits_needed = [](uint32_t n) -> uint32_t {
        if (n <= 1u) return 0u;
        uint32_t v = n - 1u, b = 0u;
        while (v) { v >>= 1; ++b; }
        return b;
    };
    const uint32_t sx = size_x ? size_x : 1u, sy = size_y ? size_y : 1u, sz = size_z ? size_z : 1u;
    const uint32_t gx = num_x ? num_x : 1u, gy = num_y ? num_y : 1u, gz = num_z ? num_z : 1u;
    const uint32_t b_sx = bits_needed(sx), b_sy = bits_needed(sy), b_sz = bits_needed(sz);
    const uint32_t b_gx = bits_needed(gx), b_gy = bits_needed(gy);
    const uint32_t sh_sy = b_sx;
    const uint32_t sh_sz = sh_sy + b_sy;
    const uint32_t sh_gx = sh_sz + b_sz;
    const uint32_t sh_gy = sh_gx + b_gx;
    const uint32_t sh_gz = sh_gy + b_gy;
    const uint32_t split = (sh_gx < 32u) ? sh_gx : 31u;
    const uint32_t w0 = ((sx - 1u) & 0xFFFFFFFFu)
                      | (((sy - 1u) << sh_sy) & 0xFFFFFFFFu)
                      | (((sz - 1u) << sh_sz) & 0xFFFFFFFFu)
                      | (((gx - 1u) << sh_gx) & 0xFFFFFFFFu)
                      | (((gy - 1u) << sh_gy) & 0xFFFFFFFFu)
                      | (((gz - 1u) << sh_gz) & 0xFFFFFFFFu);
    const uint32_t w1 = (sh_sy & 0x1Fu)
                      | ((sh_sz & 0x1Fu) << 5)
                      | ((sh_gx & 0x3Fu) << 10)
                      | ((sh_gy & 0x3Fu) << 16)
                      | ((sh_gz & 0x3Fu) << 22)
                      | ((split & 0xFu) << 28);
    wr_w32(words, 0, w0);
    wr_w32(words, 1, w1);
}

inline void pack_compute_job(ComputeJob& cj, uint16_t index,
                             uint32_t num_x, uint32_t num_y, uint32_t num_z,
                             uint32_t size_x, uint32_t size_y, uint32_t size_z,
                             const DrawConfig& draw, uint16_t dep1 = 0u, uint64_t next = 0u) {
    cj = {};
    pack_job_header(cj.header, kJobTypeCompute, index, dep1, 0u, next,
                    false, false, draw.textures_va != 0u);
    pack_compute_invocation(cj.invocation, num_x, num_y, num_z, size_x, size_y, size_z);
    wr_w32(cj.params, 0, 5u << 26); // Job Task Split = 5
    pack_draw(cj.draw, draw);
}

} // namespace fb::bifrost
