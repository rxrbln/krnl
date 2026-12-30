// Arm Mali Valhall (v10) hardware descriptors and CSF staging register definitions (after Mesa genxml/v10.xml)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>
#include "abi/endian.h"

namespace fb::valhall::desc {

// --- CSF Staging Register indices (v10.xml enums COMPUTE SR, IDVS SR, FRAGMENT SR) ---

namespace sr::compute {
constexpr uint32_t kSrt0 = 0, kSrt1 = 2, kSrt2 = 4, kSrt3 = 6;
constexpr uint32_t kFau0 = 8, kFau1 = 10, kFau2 = 12, kFau3 = 14;
constexpr uint32_t kSpd0 = 16, kSpd1 = 18, kSpd2 = 20, kSpd3 = 22;
constexpr uint32_t kTsd0 = 24, kTsd1 = 26, kTsd2 = 28, kTsd3 = 30;
constexpr uint32_t kGlobalAttrOffset = 32;
constexpr uint32_t kWgSize = 33;
constexpr uint32_t kJobOffsetX = 34, kJobOffsetY = 35, kJobOffsetZ = 36;
constexpr uint32_t kJobSizeX = 37, kJobSizeY = 38, kJobSizeZ = 39;
} // namespace sr::compute

namespace sr::idvs {
constexpr uint32_t kSrt0 = 0, kSrt1 = 2, kSrt2 = 4, kSrt3 = 6;
constexpr uint32_t kFau0 = 8, kFau1 = 10, kFau2 = 12, kFau3 = 14;
constexpr uint32_t kSpd0 = 16, kSpd1 = 18, kSpd2 = 20, kSpd3 = 22;
constexpr uint32_t kTsd0 = 24, kTsd1 = 26, kTsd2 = 28, kTsd3 = 30;
constexpr uint32_t kGlobalAttrOffset = 32;
constexpr uint32_t kIndexCount = 33, kInstanceCount = 34;
constexpr uint32_t kIndexOffset = 35, kVertexOffset = 36, kInstanceOffset = 37;
constexpr uint32_t kDcd2 = 38, kIndexBufSize = 39;
constexpr uint32_t kTilerCtx = 40, kScissorBox = 42;
constexpr uint32_t kLowDepthClamp = 44, kHighDepthClamp = 45;
constexpr uint32_t kOq = 46, kVarySize = 48, kBlendDesc = 50, kZsd = 52;
constexpr uint32_t kIndexBuf = 54, kTilerFlags = 56, kDcd0 = 57, kDcd1 = 58, kPrimSize = 60;
} // namespace sr::idvs

namespace sr::fragment {
constexpr uint32_t kFbdPtr = 40;
constexpr uint32_t kBboxMin = 42, kBboxMax = 43;
constexpr uint32_t kTemPtr = 44, kTemRowStride = 46;
} // namespace sr::fragment

// --- Hardware descriptor enums (v10.xml) ---

enum class DescType : uint8_t {
    kNull = 0, kSampler = 1, kTexture = 2, kAttribute = 5, kDepthStencil = 7, kShader = 8, kBuffer = 9, kPlane = 10,
};

enum class BufType : uint8_t { kSimple = 1, kTilerHeap = 2, kStructure = 3, kVertexPacket = 4 };
enum class Stage : uint8_t { kCompute = 1, kFragment = 2, kVertex = 3 };
enum class RegAlloc : uint8_t { k64PerThread = 0, k32PerThread = 2 };
enum class BlockFmt : uint8_t { kNoWrite = 0, kUInterleaved = 1, kLinear = 2, kAfbc = 12 };
enum class MsaaMode : uint8_t { kSingle = 0, kAverage = 1, kMultiple = 2, kLayered = 3 };
enum class SamplePattern : uint8_t { kSingle = 0, kOrdered4x = 1, kRotated4x = 2 };
enum class TieBreak : uint8_t { k0In180Out = 0, k90In270Out = 4 };
enum class PixelKill : uint8_t { kForceEarly = 0, kWeakEarly = 2, kForceLate = 3 };
enum class DepthSource : uint8_t { kMin = 0, kMax = 1, kFixedFunction = 2, kShader = 3 };
enum class DepthClamp : uint8_t { k01 = 1, kBounds = 2 };
enum class Func : uint8_t { kNever = 0, kLess = 1, kEqual = 2, kLequal = 3, kGreater = 4, kNotEqual = 5, kGequal = 6, kAlways = 7 };
enum class StencilOp : uint8_t { kKeep = 0, kReplace = 1, kZero = 2, kInvert = 3, kIncrWrap = 4, kDecrWrap = 5, kIncrSat = 6, kDecrSat = 7 };
enum class BlendMode : uint8_t { kShader = 0, kOpaque = 1, kFixedFunction = 2, kOff = 3 };
enum class BlendOpA : uint8_t { kZero = 1, kSrc = 2, kDst = 3 };
enum class BlendOpB : uint8_t { kSrcMinusDst = 0, kSrcPlusDst = 1, kSrc = 2, kDst = 3 };
enum class BlendOpC : uint8_t { kZero = 1, kSrc = 2, kDst = 3, kSrcX2 = 4, kSrcAlpha = 5, kDstAlpha = 6, kConst = 7 };
enum class DrawMode : uint8_t {
    kNone = 0, kPoints = 1, kLines = 2, kLineStrip = 4, kLineLoop = 6,
    kTriangles = 8, kTriangleStrip = 10, kTriangleFan = 12, kQuads = 14,
};
enum class IndexType : uint8_t { kNone = 0, kU8 = 1, kU16 = 2, kU32 = 3 };
enum class WrapMode : uint8_t {
    kRepeat = 8, kClampToEdge = 9, kClampToBorder = 11, kMirroredRepeat = 12, kMirroredClampToEdge = 13,
};
enum class MipMode : uint8_t { kNearest = 0, kNone = 1, kPerfTrilinear = 2, kTrilinear = 3 };
enum class TexDim : uint8_t { kCube = 0, k1D = 1, k2D = 2, k3D = 3 };
enum class ClumpOrder : uint8_t { kUInterleaved = 1, kLinear = 2 };
enum class ClumpFmt : uint8_t { kRaw8 = 0, kRaw16 = 1, kRaw32 = 2, kRaw64 = 3, kRaw128 = 4 };
enum class ColorInternalFmt : uint8_t {
    kRawValue = 0, kR8G8B8A8 = 1, kR10G10B10A2 = 2, kR4G4B4A4 = 4, kR5G6B5A0 = 5, kR5G5B5A1 = 6,
    kR16F = 16, kRG16F = 17, kRGBA16F = 18, kRaw8 = 32, kRaw16 = 33, kRaw32 = 34, kRaw64 = 35, kRaw128 = 36,
};
enum class ColorWriteFmt : uint8_t {
    kRaw8 = 0, kRaw16 = 1, kRaw24 = 2, kRaw32 = 3, kRaw48 = 4, kRaw64 = 5, kRaw128 = 7,
    kR8 = 16, kR8G8 = 17, kR8G8B8 = 18, kR8G8B8A8 = 19, kR4G4B4A4 = 20, kR5G6B5 = 21,
    kR10G10B10A2 = 24, kR5G5B5A1 = 28, kNative = 31,
};
enum class ZsFmt : uint8_t { kD16 = 1, kD24 = 2, kD24X8 = 4, kD24S8 = 5, kD32 = 14 };
enum class ZInternalFmt : uint8_t { kD16 = 0, kD24 = 1, kD32 = 2 };

// Valhall RGB Component Order (v10.xml)
constexpr uint32_t kOrderRgba = 0, kOrderBgra = 4, kOrderArgb = 8, kOrderAbgr = 12, kOrderRgb1 = 16, kOrderBgr1 = 20;

// Valhall Format codes (v10.xml enum "Format")
constexpr uint32_t kFmtRgb565     = 64;
constexpr uint32_t kFmtRgb5A1     = 65;
constexpr uint32_t kFmtRgb10A2    = 67;
constexpr uint32_t kFmtR8Unorm    = 163;
constexpr uint32_t kFmtR16Unorm   = 164;
constexpr uint32_t kFmtR32F       = 167;
constexpr uint32_t kFmtRg8Unorm   = 171;
constexpr uint32_t kFmtRg32F      = 175;
constexpr uint32_t kFmtRgb32F     = 183;
constexpr uint32_t kFmtRgba4Unorm = 186;
constexpr uint32_t kFmtRgba8Unorm = 187;
constexpr uint32_t kFmtRgba16Unorm= 188;
constexpr uint32_t kFmtRgba32F    = 191;
constexpr uint32_t kFmtR16F       = 199;
constexpr uint32_t kFmtRg16F      = 207;
constexpr uint32_t kFmtRgba16F    = 223;
constexpr uint32_t kFmtR32Ui      = 133;
constexpr uint32_t kFmtRgba8Ui    = 155;
constexpr uint32_t kFmtRgba32Ui   = 157;
constexpr uint32_t kFmtR32I       = 197;
constexpr uint32_t kFmtRgba32I    = 221;

constexpr uint32_t pack_pixel_fmt(uint32_t order, uint32_t fmt, bool srgb = false) {
    return (order & 0xFFFu) | ((fmt & 0xFFu) << 12) | (srgb ? (1u << 20) : 0u);
}

// 12-bit component swizzle: 0=R, 1=G, 2=B, 3=A, 4=0, 5=1
constexpr uint32_t pack_swizzle(uint32_t r, uint32_t g, uint32_t b, uint32_t a) {
    return (r & 7u) | ((g & 7u) << 3) | ((b & 7u) << 6) | ((a & 7u) << 9);
}
constexpr uint32_t kSwzRgba = pack_swizzle(0, 1, 2, 3);
constexpr uint32_t kSwzBgra = pack_swizzle(2, 1, 0, 3);

constexpr uint32_t log2_u32(uint32_t v) {
    uint32_t r = 0;
    while (v > 1u) v >>= 1, ++r;
    return r;
}

inline uint32_t f32_bits(float f) { return __builtin_bit_cast(uint32_t, f); }

inline void write_words(void* dst, const uint32_t* w, uint32_t n) {
    auto* p = static_cast<uint32_t*>(dst);
    for (uint32_t i = 0; i < n; ++i) p[i] = abi::cpu_to_le32(w[i]);
}

// --- Shader Program Descriptor (SPD, 8 words / 32 bytes) ---

struct SpdCfg {
    Stage stage = Stage::kCompute;
    bool requires_helper_threads = false;
    bool suppress_nan = false;
    bool suppress_inf = false;
    uint32_t flush_to_zero = 0;
    RegAlloc reg_alloc = RegAlloc::k32PerThread;
    uint16_t preload = 0; // R48..R63 bitmask
    uint64_t binary = 0;
};

inline void pack_spd(const SpdCfg& c, uint32_t out[8]) {
    for (uint32_t i = 0; i < 8; ++i) out[i] = 0;
    out[0] = uint32_t(DescType::kShader) | (uint32_t(c.stage) << 4) |
             (c.suppress_nan ? (1u << 16) : 0u) | ((c.flush_to_zero & 3u) << 17) |
             (c.suppress_inf ? (1u << 19) : 0u) | (c.requires_helper_threads ? (1u << 28) : 0u) |
             (uint32_t(c.reg_alloc) << 30);
    out[1] = c.preload;
    out[2] = uint32_t(c.binary);
    out[3] = uint32_t(c.binary >> 32);
}

// --- Local Storage / Thread Storage Descriptor (TSD, 8 words / 32 bytes) ---

struct TsdCfg {
    uint32_t tls_size = 0;       // log2 or 0
    uint32_t wls_instances = 0;  // power of 2 count, 0 = none (0x1F)
    uint32_t wls_size_base = 0;
    uint32_t wls_size_scale = 0;
    uint64_t tls_base = 0;
    uint32_t tls_addr_mode = 0;
    uint64_t wls_base = 0;
};

inline void pack_tsd(const TsdCfg& c, uint32_t out[8]) {
    for (uint32_t i = 0; i < 8; ++i) out[i] = 0;
    out[0] = c.tls_size & 0x1Fu;
    const uint32_t wls_inst_enc = c.wls_instances ? (log2_u32(c.wls_instances) & 0x1Fu) : 0x1Fu;
    out[1] = wls_inst_enc | ((c.wls_size_base & 3u) << 5) | ((c.wls_size_scale & 0x1Fu) << 8);
    out[2] = uint32_t(c.tls_base);
    out[3] = (uint32_t(c.tls_base >> 32) & 0xFFFFu) | ((c.tls_addr_mode & 0xFu) << 28);
    out[4] = uint32_t(c.wls_base);
    out[5] = uint32_t(c.wls_base >> 32);
}

// --- Resource Table entry (4 words / 16 bytes) ---

struct ResourceCfg {
    uint64_t address = 0;
    bool contains_descriptors = true;
    uint64_t size = 0; // bytes
};

inline void pack_resource(const ResourceCfg& c, uint32_t out[4]) {
    out[0] = uint32_t(c.address);
    out[1] = (uint32_t(c.address >> 32) & 0x00FFFFFFu) | (c.contains_descriptors ? (1u << 24) : 0u);
    out[2] = uint32_t(c.size);
    out[3] = uint32_t(c.size >> 32);
}

// --- Buffer Descriptor (8 words / 32 bytes) ---

struct BufferCfg {
    BufType buf_type = BufType::kSimple;
    uint32_t size = 0;
    uint64_t address = 0;
    uint32_t stride = 0;
    uint32_t conversion = 0; // Internal Conversion (22-bit Pixel Format | raw<<22)
};

inline void pack_buffer(const BufferCfg& c, uint32_t out[8]) {
    for (uint32_t i = 0; i < 8; ++i) out[i] = 0;
    out[0] = uint32_t(DescType::kBuffer) | (uint32_t(c.buf_type) << 4);
    out[1] = c.size;
    out[2] = uint32_t(c.address);
    out[3] = uint32_t(c.address >> 32);
    out[4] = c.stride;
    out[7] = c.conversion;
}

// --- Tiler Heap Descriptor (8 words / 32 bytes) ---

struct TilerHeapCfg {
    uint32_t size = 0; // chunk size, aligned to 4096
    uint64_t base = 0;
    uint64_t bottom = 0;
    uint64_t top = 0;
};

inline void pack_tiler_heap(const TilerHeapCfg& c, uint32_t out[8]) {
    for (uint32_t i = 0; i < 8; ++i) out[i] = 0;
    out[0] = uint32_t(DescType::kBuffer) | (uint32_t(BufType::kTilerHeap) << 4);
    out[1] = (c.size + 4095u) & ~4095u;
    out[2] = uint32_t(c.base);
    out[3] = uint32_t(c.base >> 32);
    out[4] = uint32_t(c.bottom);
    out[5] = uint32_t(c.bottom >> 32);
    out[6] = uint32_t(c.top);
    out[7] = uint32_t(c.top >> 32);
}

// --- Tiler Context Descriptor (32 words / 128 bytes) ---

struct TilerCtxCfg {
    uint64_t polygon_list = 0;
    uint32_t hierarchy_mask = 0x28u; // levels 3 & 5
    SamplePattern sample_pattern = SamplePattern::kSingle;
    bool first_provoking_vertex = false;
    uint32_t fb_width = 1, fb_height = 1;
    uint32_t layer_count = 1;
    int32_t layer_offset = 0;
    uint64_t heap = 0;
    uint64_t geom_buf = 0;
    uint32_t geom_buf_size = 65536u;
};

inline void pack_tiler_ctx(const TilerCtxCfg& c, uint32_t out[32]) {
    for (uint32_t i = 0; i < 32; ++i) out[i] = 0;
    out[0] = uint32_t(c.polygon_list);
    out[1] = uint32_t(c.polygon_list >> 32);
    out[2] = (c.hierarchy_mask & 0x1FFFu) | (uint32_t(c.sample_pattern) << 13) |
             (c.first_provoking_vertex ? (1u << 18) : 0u);
    out[3] = ((c.fb_width - 1u) & 0xFFFFu) | (((c.fb_height - 1u) & 0xFFFFu) << 16);
    out[4] = ((c.layer_count - 1u) & 0xFFu) | ((uint32_t(c.layer_offset) & 0x1FFu) << 8);
    out[6] = uint32_t(c.heap);
    out[7] = uint32_t(c.heap >> 32);
    const uint64_t gb = (c.geom_buf & ~4095ull) | ((c.geom_buf_size >> 12) & 0xFFFu);
    out[8] = uint32_t(gb);
    out[9] = uint32_t(gb >> 32);
}

// --- Framebuffer Parameters (16 words / 64 bytes) ---

struct FbdCfg {
    uint32_t width = 1, height = 1;
    uint32_t bound_min_x = 0, bound_min_y = 0, bound_max_x = 0, bound_max_y = 0;
    uint32_t sample_count = 1;
    SamplePattern sample_pattern = SamplePattern::kSingle;
    TieBreak tie_break = TieBreak::k0In180Out;
    uint32_t tile_size = 16u;
    bool first_provoking_vertex = false;
    bool point_sprite_origin_max_y = true;
    uint32_t rt_count = 1;
    uint32_t color_buf_alloc = 4096u; // bytes per tile
    uint8_t s_clear = 0;
    bool s_write_en = false, s_preload_en = false, s_unload_en = false;
    ZInternalFmt z_internal_fmt = ZInternalFmt::kD24;
    bool z_write_en = false, z_preload_en = false, z_unload_en = false;
    bool has_zs_crc_ext = false;
    float z_clear = 1.0f;
    uint64_t tiler = 0;
    uint64_t sample_locations = 0;
};

inline void pack_fbd(const FbdCfg& c, uint32_t out[16]) {
    for (uint32_t i = 0; i < 16; ++i) out[i] = 0;
    out[4] = uint32_t(c.sample_locations);
    out[5] = uint32_t(c.sample_locations >> 32);
    out[8] = ((c.width - 1u) & 0xFFFFu) | (((c.height - 1u) & 0xFFFFu) << 16);
    out[9] = (c.bound_min_x & 0xFFFFu) | ((c.bound_min_y & 0xFFFFu) << 16);
    out[10] = (c.bound_max_x & 0xFFFFu) | ((c.bound_max_y & 0xFFFFu) << 16);
    out[11] = (log2_u32(c.sample_count ? c.sample_count : 1u) & 7u) |
              (uint32_t(c.sample_pattern) << 3) | (uint32_t(c.tie_break) << 6) |
              ((log2_u32(c.tile_size ? c.tile_size : 16u) & 0xFu) << 9) |
              (c.first_provoking_vertex ? (1u << 14) : 0u) |
              (c.point_sprite_origin_max_y ? (1u << 15) : 0u) |
              (((c.rt_count ? c.rt_count - 1u : 0u) & 0xFu) << 19) |
              (((c.color_buf_alloc >> 10) & 0xFFu) << 24);
    out[12] = uint32_t(c.s_clear) |
              (c.s_write_en ? (1u << 8) : 0u) | (c.s_preload_en ? (1u << 9) : 0u) | (c.s_unload_en ? (1u << 10) : 0u) |
              (uint32_t(c.z_internal_fmt) << 16) |
              (c.z_write_en ? (1u << 18) : 0u) | (c.z_preload_en ? (1u << 19) : 0u) | (c.z_unload_en ? (1u << 20) : 0u) |
              (c.has_zs_crc_ext ? (1u << 21) : 0u);
    out[13] = f32_bits(c.z_clear);
    out[14] = uint32_t(c.tiler);
    out[15] = uint32_t(c.tiler >> 32);
}

// Framebuffer Pointer (64-bit tagged VA for FRAGMENT SR::FBD_POINTER)
constexpr uint64_t pack_fbd_ptr(uint64_t fbd_va, uint32_t rt_count, bool has_zs_ext) {
    return (fbd_va & ~63ull) | 1ull | (has_zs_ext ? 2ull : 0ull) | (uint64_t((rt_count ? rt_count - 1u : 0u) & 0xFu) << 2);
}

// --- ZS CRC Extension (16 words / 64 bytes) ---

struct ZsExtCfg {
    ZsFmt write_fmt = ZsFmt::kD24S8;
    BlockFmt block_fmt = BlockFmt::kLinear;
    MsaaMode msaa = MsaaMode::kSingle;
    bool clean_tile_write = true;
    uint64_t base = 0;
    uint32_t row_stride = 0;
    uint32_t surface_stride = 0;
};

inline void pack_zs_ext(const ZsExtCfg& c, uint32_t out[16]) {
    for (uint32_t i = 0; i < 16; ++i) out[i] = 0;
    out[0] = uint32_t(c.write_fmt) | (uint32_t(c.block_fmt) << 4) | (uint32_t(c.msaa) << 8) |
             (c.clean_tile_write ? (1u << 31) : 0u);
    out[8] = uint32_t(c.base);
    out[9] = uint32_t(c.base >> 32);
    out[10] = c.row_stride;
    out[11] = c.surface_stride;
}

// --- RGB Render Target Descriptor (RTD, 16 words / 64 bytes) ---

struct RtdCfg {
    uint32_t internal_buf_offset = 0; // bytes, 16-byte aligned
    ColorInternalFmt internal_fmt = ColorInternalFmt::kR8G8B8A8;
    bool write_enable = true;
    ColorWriteFmt writeback_fmt = ColorWriteFmt::kR8G8B8A8;
    BlockFmt block_fmt = BlockFmt::kLinear;
    MsaaMode msaa = MsaaMode::kSingle;
    bool srgb = false;
    uint32_t swizzle = kSwzRgba;
    bool clean_tile_write = false;
    uint64_t base = 0;
    uint32_t row_stride = 0;
    uint32_t surface_stride = 0;
    uint32_t clear[4]{};
};

inline void pack_rtd(const RtdCfg& c, uint32_t out[16]) {
    for (uint32_t i = 0; i < 16; ++i) out[i] = 0;
    out[0] = (((c.internal_buf_offset >> 4) & 0xFFFu) << 4) | (uint32_t(c.internal_fmt) << 26);
    out[1] = (c.write_enable ? 1u : 0u) | (uint32_t(c.writeback_fmt) << 3) | (uint32_t(c.block_fmt) << 8) |
             (uint32_t(c.msaa) << 12) | (c.srgb ? (1u << 14) : 0u) | ((c.swizzle & 0xFFFu) << 16) |
             (c.clean_tile_write ? (1u << 31) : 0u);
    out[8] = uint32_t(c.base);
    out[9] = uint32_t(c.base >> 32);
    out[10] = c.row_stride;
    out[11] = c.surface_stride;
    for (uint32_t i = 0; i < 4; ++i) out[12 + i] = c.clear[i];
}

// --- Blend Descriptor (4 words / 16 bytes) ---

constexpr uint32_t pack_blend_fn(BlendOpA a, bool neg_a, BlendOpB b, bool neg_b, BlendOpC c, bool inv_c) {
    return (uint32_t(a) & 3u) | (neg_a ? (1u << 3) : 0u) | ((uint32_t(b) & 3u) << 4) | (neg_b ? (1u << 7) : 0u) |
           ((uint32_t(c) & 7u) << 8) | (inv_c ? (1u << 11) : 0u);
}

struct BlendCfg {
    bool load_dst = false;
    bool alpha_to_one = false;
    bool enable = true;
    bool srgb = false;
    bool round_to_fb = true;
    uint16_t constant = 0;
    uint32_t rgb_fn = pack_blend_fn(BlendOpA::kZero, false, BlendOpB::kSrc, false, BlendOpC::kZero, true);   // Src * 1
    uint32_t alpha_fn = pack_blend_fn(BlendOpA::kZero, false, BlendOpB::kSrc, false, BlendOpC::kZero, true); // SrcA * 1
    uint8_t color_mask = 0xFu;
    BlendMode mode = BlendMode::kFixedFunction;
    uint32_t num_comps = 4; // 1..4
    uint32_t rt = 0;
    uint32_t conversion = pack_pixel_fmt(kOrderRgba, kFmtRgba8Unorm);
};

inline void pack_blend(const BlendCfg& c, uint32_t out[4]) {
    out[0] = (c.load_dst ? 1u : 0u) | (c.alpha_to_one ? (1u << 8) : 0u) | (c.enable ? (1u << 9) : 0u) |
             (c.srgb ? (1u << 10) : 0u) | (c.round_to_fb ? (1u << 11) : 0u) | (uint32_t(c.constant) << 16);
    out[1] = (c.rgb_fn & 0xFFFu) | ((c.alpha_fn & 0xFFFu) << 12) | (uint32_t(c.color_mask & 0xFu) << 28);
    out[2] = uint32_t(c.mode) | (((c.num_comps ? c.num_comps - 1u : 0u) & 3u) << 3) | ((c.rt & 0xFu) << 16);
    out[3] = c.conversion;
}

// --- Depth/Stencil Descriptor (8 words / 32 bytes) ---

struct DsCfg {
    Func front_cmp = Func::kAlways, back_cmp = Func::kAlways;
    StencilOp front_sfail = StencilOp::kKeep, front_zfail = StencilOp::kKeep, front_zpass = StencilOp::kKeep;
    StencilOp back_sfail = StencilOp::kKeep, back_zfail = StencilOp::kKeep, back_zpass = StencilOp::kKeep;
    bool stencil_from_shader = false, stencil_enable = false;
    uint8_t front_wmask = 0xFFu, back_wmask = 0xFFu;
    uint8_t front_vmask = 0xFFu, back_vmask = 0xFFu;
    uint8_t front_ref = 0, back_ref = 0;
    bool depth_cull_en = true;
    DepthClamp depth_clamp = DepthClamp::k01;
    DepthSource depth_source = DepthSource::kFixedFunction;
    bool depth_write_en = false;
    bool depth_bias_en = false;
    Func depth_func = Func::kAlways;
    float depth_units = 0.0f, depth_factor = 0.0f, depth_bias_clamp = 0.0f;
};

inline void pack_depth_stencil(const DsCfg& c, uint32_t out[8]) {
    for (uint32_t i = 0; i < 8; ++i) out[i] = 0;
    out[0] = uint32_t(DescType::kDepthStencil) |
             (uint32_t(c.front_cmp) << 4) | (uint32_t(c.front_sfail) << 7) |
             (uint32_t(c.front_zfail) << 10) | (uint32_t(c.front_zpass) << 13) |
             (uint32_t(c.back_cmp) << 16) | (uint32_t(c.back_sfail) << 19) |
             (uint32_t(c.back_zfail) << 22) | (uint32_t(c.back_zpass) << 25) |
             (c.stencil_from_shader ? (1u << 30) : 0u) | (c.stencil_enable ? (1u << 31) : 0u);
    out[1] = uint32_t(c.front_wmask) | (uint32_t(c.back_wmask) << 8) |
             (uint32_t(c.front_vmask) << 16) | (uint32_t(c.back_vmask) << 24);
    out[2] = uint32_t(c.front_ref) | (uint32_t(c.back_ref) << 8);
    out[4] = (c.depth_cull_en ? (1u << 22) : 0u) | (uint32_t(c.depth_clamp) << 23) |
             (uint32_t(c.depth_source) << 25) | (c.depth_write_en ? (1u << 27) : 0u) |
             (c.depth_bias_en ? (1u << 28) : 0u) | (uint32_t(c.depth_func) << 29);
    out[5] = f32_bits(c.depth_units);
    out[6] = f32_bits(c.depth_factor);
    out[7] = f32_bits(c.depth_bias_clamp);
}

// --- DCD Flags & Draw Call Descriptor (32 words / 128 bytes) ---

struct DcdFlags0 {
    bool allow_fpk = true, allow_fpk_killed = true;
    PixelKill pixel_kill = PixelKill::kForceEarly;
    PixelKill zs_update = PixelKill::kForceEarly;
    bool clean_fragment_write = true;
    bool front_ccw = true, cull_front = false, cull_back = false;
    bool msaa_en = false, mod_coverage = false, alpha_to_cov = false;
    bool scissor_to_bbox = false;
};

constexpr uint32_t pack_dcd_flags0(const DcdFlags0& f) {
    return (f.allow_fpk ? (1u << 0) : 0u) | (f.allow_fpk_killed ? (1u << 1) : 0u) |
           (uint32_t(f.pixel_kill) << 2) | (uint32_t(f.zs_update) << 4) |
           (f.clean_fragment_write ? (1u << 9) : 0u) |
           (f.front_ccw ? (1u << 16) : 0u) | (f.cull_front ? (1u << 17) : 0u) | (f.cull_back ? (1u << 18) : 0u) |
           (f.msaa_en ? (1u << 19) : 0u) | (f.mod_coverage ? (1u << 20) : 0u) |
           (f.alpha_to_cov ? (1u << 22) : 0u) | (f.scissor_to_bbox ? (1u << 23) : 0u);
}

constexpr uint32_t pack_dcd_flags1(uint16_t sample_mask, uint8_t rt_mask) {
    return uint32_t(sample_mask) | (uint32_t(rt_mask) << 16);
}

struct DcdCfg {
    DcdFlags0 flags0;
    uint16_t sample_mask = 0xFFFFu;
    uint8_t rt_mask = 0x1u;
    uint32_t flags2 = 0;
    uint64_t vertex_ptr = 0;
    uint16_t vertex_packet_stride = 0, vertex_attrib_stride = 0;
    float min_z = 0.0f, max_z = 1.0f;
    uint64_t depth_stencil = 0;
    uint32_t blend_count = 1;
    uint64_t blend = 0;
    uint64_t occlusion = 0;
    // Embedded Shader Environment (words 16..31)
    uint32_t attr_offset = 0, fau_count = 0;
    uint64_t resources = 0, shader = 0, tsd = 0, fau = 0;
};

inline void pack_dcd(const DcdCfg& c, uint32_t out[32]) {
    for (uint32_t i = 0; i < 32; ++i) out[i] = 0;
    out[0] = pack_dcd_flags0(c.flags0);
    out[1] = pack_dcd_flags1(c.sample_mask, c.rt_mask);
    const uint64_t va = c.vertex_ptr & ~63ull;
    out[2] = uint32_t(va);
    out[3] = uint32_t(va >> 32);
    out[4] = uint32_t(c.vertex_packet_stride) | (uint32_t(c.vertex_attrib_stride) << 16);
    out[5] = c.flags2;
    out[6] = f32_bits(c.min_z);
    out[7] = f32_bits(c.max_z);
    out[10] = uint32_t(c.depth_stencil);
    out[11] = uint32_t(c.depth_stencil >> 32);
    const uint64_t bl = (c.blend & ~15ull) | (c.blend_count & 0xFu);
    out[12] = uint32_t(bl);
    out[13] = uint32_t(bl >> 32);
    out[14] = uint32_t(c.occlusion);
    out[15] = uint32_t(c.occlusion >> 32);
    // Shader Environment at word 16..31
    out[16] = c.attr_offset;
    out[17] = c.fau_count & 0xFFu;
    out[24] = uint32_t(c.resources);
    out[25] = uint32_t(c.resources >> 32);
    out[26] = uint32_t(c.shader);
    out[27] = uint32_t(c.shader >> 32);
    out[28] = uint32_t(c.tsd);
    out[29] = uint32_t(c.tsd >> 32);
    out[30] = uint32_t(c.fau);
    out[31] = uint32_t(c.fau >> 32);
}

// --- Texture, Generic Plane, Sampler Descriptors (8 words / 32 bytes each) ---

struct TexCfg {
    TexDim dim = TexDim::k2D;
    uint32_t format = pack_pixel_fmt(kOrderRgba, kFmtRgba8Unorm);
    uint32_t width = 1, height = 1, depth = 1, levels = 1, array_size = 1, samples = 1;
    uint32_t swizzle = kSwzRgba;
    uint64_t surfaces = 0; // VA of Plane descriptor array
};

inline void pack_texture(const TexCfg& c, uint32_t out[8]) {
    for (uint32_t i = 0; i < 8; ++i) out[i] = 0;
    out[0] = uint32_t(DescType::kTexture) | (uint32_t(c.dim) << 4) | ((c.format & 0x3FFFFFu) << 10);
    out[1] = ((c.width - 1u) & 0xFFFFu) | (((c.height - 1u) & 0xFFFFu) << 16);
    out[2] = (c.swizzle & 0xFFFu) | (((c.levels - 1u) & 0x1Fu) << 16);
    out[3] = (log2_u32(c.samples ? c.samples : 1u) & 7u) << 13;
    out[4] = uint32_t(c.surfaces);
    out[5] = uint32_t(c.surfaces >> 32);
    out[6] = (c.array_size - 1u) & 0xFFFFu;
    out[7] = (c.depth - 1u) & 0xFFFFu;
}

struct PlaneCfg {
    ClumpOrder order = ClumpOrder::kLinear;
    ClumpFmt clump_fmt = ClumpFmt::kRaw32;
    uint32_t size = 0;
    uint64_t pointer = 0;
    uint32_t row_stride = 0;
    uint32_t slice_stride = 0;
    uint32_t width = 1, height = 1;
};

inline void pack_generic_plane(const PlaneCfg& c, uint32_t out[8]) {
    for (uint32_t i = 0; i < 8; ++i) out[i] = 0;
    out[0] = uint32_t(DescType::kPlane) | (1u << 4) | (uint32_t(c.order) << 8) | (uint32_t(c.clump_fmt) << 24);
    out[1] = c.size;
    out[2] = uint32_t(c.pointer);
    out[3] = uint32_t(c.pointer >> 32);
    out[4] = c.row_stride;
    out[6] = c.slice_stride;
    out[7] = ((c.width - 1u) & 0xFFFFu) | (((c.height - 1u) & 0xFFFFu) << 16);
}

struct SamplerCfg {
    WrapMode wrap_s = WrapMode::kRepeat, wrap_t = WrapMode::kRepeat, wrap_r = WrapMode::kRepeat;
    bool normalized = true;
    bool min_nearest = false, mag_nearest = false;
    MipMode mip_mode = MipMode::kNearest;
    Func compare = Func::kNever;
    uint32_t max_aniso = 1;
    uint32_t border[4]{};
};

inline void pack_sampler(const SamplerCfg& c, uint32_t out[8]) {
    for (uint32_t i = 0; i < 8; ++i) out[i] = 0;
    out[0] = uint32_t(DescType::kSampler) |
             (uint32_t(c.wrap_r) << 8) | (uint32_t(c.wrap_t) << 12) | (uint32_t(c.wrap_s) << 16) |
             (1u << 21) | (1u << 23) | (c.normalized ? (1u << 25) : 0u) | (1u << 26) |
             (c.min_nearest ? (1u << 27) : 0u) | (c.mag_nearest ? (1u << 28) : 0u) |
             (uint32_t(c.mip_mode) << 30);
    out[1] = (uint32_t(c.compare) << 13) | (0x0D00u << 16); // max_lod = 13.0 (8.8 fixed)
    out[2] = ((c.max_aniso ? c.max_aniso - 1u : 0u) & 0x1Fu) << 16;
    for (uint32_t i = 0; i < 4; ++i) out[4 + i] = c.border[i];
}

// --- Miscellaneous packed scalars ---

constexpr uint64_t pack_scissor(uint16_t min_x, uint16_t min_y, uint16_t max_x, uint16_t max_y) {
    return uint64_t(min_x) | (uint64_t(min_y) << 16) | (uint64_t(max_x) << 32) | (uint64_t(max_y) << 48);
}

constexpr uint32_t pack_primitive_flags(DrawMode mode, IndexType idx_type = IndexType::kNone,
                                        bool secondary_shader = false, bool prim_restart = false,
                                        bool low_z_cull = true, bool high_z_cull = true) {
    return (uint32_t(mode) & 0xFu) | ((uint32_t(idx_type) & 7u) << 8) |
           (low_z_cull ? (1u << 16) : 0u) | (high_z_cull ? (1u << 17) : 0u) |
           (secondary_shader ? (1u << 18) : 0u) | (prim_restart ? (1u << 19) : 0u);
}

constexpr uint32_t pack_compute_wg_size(uint32_t x, uint32_t y, uint32_t z, bool allow_merge = false) {
    return ((x ? x - 1u : 0u) & 0x3FFu) | (((y ? y - 1u : 0u) & 0x3FFu) << 10) |
           (((z ? z - 1u : 0u) & 0x3FFu) << 20) | (allow_merge ? (1u << 31) : 0u);
}

} // namespace fb::valhall::desc
