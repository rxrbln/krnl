// ARM Mali Midgard JM v4 (SFBD) and v5 (MFBD) hardware descriptors
// Cross-checked against Mesa Panfrost genxml/v4.xml and genxml/v5.xml
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"

namespace fb::midgard::desc {

inline uint32_t f32_bits(float f) {
    uint32_t u = 0;
    __builtin_memcpy(&u, &f, sizeof(u));
    return u;
}

inline uint32_t log2_u32(uint32_t v) {
    return v ? (31u - static_cast<uint32_t>(__builtin_clz(v))) : 0u;
}

inline uint32_t log2_ceil_u32(uint32_t v) {
    return (v <= 1u) ? 0u : (32u - static_cast<uint32_t>(__builtin_clz(v - 1u)));
}

// Midgard padded integer encoding (v4.xml/v5.xml type="padded": (2*m + 1) << e, 8-bit: e in [4:0], m in [7:5])
inline uint8_t encode_padded(uint32_t v) {
    if (v <= 1u) return 0u;
    uint32_t e = static_cast<uint32_t>(__builtin_ctz(v));
    uint32_t odd = v >> e;
    if (odd > 15u) {
        // Round up to next representable value (next power of two)
        e = log2_ceil_u32(v);
        odd = 1u;
    }
    const uint32_t m = (odd - 1u) >> 1;
    return static_cast<uint8_t>((e & 0x1Fu) | ((m & 0x7u) << 5));
}

inline uint32_t padded_vertex_count(uint32_t n) {
    if (n < 10u) return n ? n : 1u;
    if (n < 20u) return (n + 1u) & ~1u;
    const uint32_t highest = 32u - static_cast<uint32_t>(__builtin_clz(n));
    const uint32_t shift = highest - 4u;
    const uint32_t nibble = (n >> shift) & 0xFu;
    switch ((nibble >> 1) & 3u) {
    case 0u: return (nibble & 1u) ? ((1u << (shift + 1u)) * 5u) : ((1u << shift) * 9u);
    case 1u: return (1u << (shift + 2u)) * 3u;
    case 2u: return (1u << (shift + 1u)) * 7u;
    default: return (1u << (shift + 4u));
    }
}

// ---- Hardware Enums (v4.xml / v5.xml) ----

enum class JobType : uint8_t {
    kNotStarted = 0,
    kNull       = 1,
    kWriteValue = 2,
    kCacheFlush = 3,
    kCompute    = 4,
    kVertex     = 5,
    kGeometry   = 6,
    kTiler      = 7,
    kFused      = 8,
    kFragment   = 9,
};

enum class WriteValueType : uint32_t {
    kCycleCounter    = 1,
    kSystemTimestamp = 2,
    kZero            = 3,
};

enum class DrawMode : uint8_t {
    kPoints             = 1,
    kLines              = 2,
    kLinesAdj           = 3,
    kLineStrip          = 4,
    kLineStripAdj       = 5,
    kLineLoop           = 6,
    kTriangles          = 8,
    kTrianglesAdj       = 9,
    kTriangleStrip      = 10,
    kTriangleStripAdj   = 11,
    kTriangleFan        = 12,
    kPolygon            = 13,
    kQuads              = 14,
    kQuadStrip          = 15,
    kParallelogram      = 16,
};

enum class IndexType : uint8_t {
    kNone   = 0,
    kUint8  = 1,
    kUint16 = 2,
    kUint32 = 3,
};

enum class Func : uint8_t {
    kNever    = 0,
    kLess     = 1,
    kEqual    = 2,
    kLequal   = 3,
    kGreater  = 4,
    kNotEqual = 5,
    kGequal   = 6,
    kAlways   = 7,
};

enum class StencilOp : uint8_t {
    kKeep     = 0,
    kReplace  = 1,
    kZero     = 2,
    kInvert   = 3,
    kIncrWrap = 4,
    kDecrWrap = 5,
    kIncrSat  = 6,
    kDecrSat  = 7,
};

enum class DepthSource : uint8_t {
    kMinimum       = 0,
    kMaximum       = 1,
    kFixedFunction = 2,
    kShader        = 3,
};

enum class FpMode : uint8_t {
    kGlInfNanAllowed    = 0,
    kGlInfNanSuppressed = 1,
    kCl                 = 2,
    kD3d11              = 3,
};

// Channel swizzle (3 bits/channel, 12 bits total)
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

constexpr uint32_t kSwzRgba = pack_swizzle(kChanR, kChanG, kChanB, kChanA);
constexpr uint32_t kSwzBgra = pack_swizzle(kChanB, kChanG, kChanR, kChanA);
constexpr uint32_t kSwzRgb1 = pack_swizzle(kChanR, kChanG, kChanB, kChan1);
constexpr uint32_t kSwzBgr1 = pack_swizzle(kChanB, kChanG, kChanR, kChan1);
constexpr uint32_t kSwzRg01 = pack_swizzle(kChanR, kChanG, kChan0, kChan1);
constexpr uint32_t kSwzR001 = pack_swizzle(kChanR, kChan0, kChan0, kChan1);
constexpr uint32_t kSwzRrr1 = pack_swizzle(kChanR, kChanR, kChanR, kChan1);

// Midgard Pixel Format (22 bits: swizzle[11:0] | format[19:12] | srgb[20])
constexpr uint32_t kFmtRgb565      = 64u;
constexpr uint32_t kFmtRgb5A1      = 65u;
constexpr uint32_t kFmtRgb10A2     = 67u;
constexpr uint32_t kFmtZ24X8Unorm  = 77u;
constexpr uint32_t kFmtSnap4       = 94u;
constexpr uint32_t kFmtConstant    = 95u;
constexpr uint32_t kFmtR8Snorm     = 99u;
constexpr uint32_t kFmtRgba8Snorm  = 123u;
constexpr uint32_t kFmtR8Ui        = 131u;
constexpr uint32_t kFmtR32Ui       = 133u;
constexpr uint32_t kFmtRg32Ui      = 141u;
constexpr uint32_t kFmtRgba8Ui     = 155u;
constexpr uint32_t kFmtRgba32Ui    = 157u;
constexpr uint32_t kFmtR8Unorm     = 163u;
constexpr uint32_t kFmtR16Unorm    = 164u;
constexpr uint32_t kFmtR32F        = 167u;
constexpr uint32_t kFmtRg8Unorm    = 171u;
constexpr uint32_t kFmtRg32F       = 175u;
constexpr uint32_t kFmtRgb8Unorm   = 179u;
constexpr uint32_t kFmtRgb32F      = 183u;
constexpr uint32_t kFmtRgba4Unorm  = 186u;
constexpr uint32_t kFmtRgba8Unorm  = 187u;
constexpr uint32_t kFmtRgba32F     = 191u;
constexpr uint32_t kFmtR32I        = 197u;
constexpr uint32_t kFmtR16F        = 199u;
constexpr uint32_t kFmtRg16F       = 207u;
constexpr uint32_t kFmtRgba32I     = 221u;
constexpr uint32_t kFmtRgba16F     = 223u;

constexpr uint32_t pack_pixel_fmt(uint32_t swizzle, uint32_t mali_fmt, bool srgb = false) {
    return (swizzle & 0xFFFu) | ((mali_fmt & 0xFFu) << 12) | (srgb ? (1u << 20) : 0u);
}

enum class AttrType : uint8_t {
    k1D            = 1,
    k1DPotDivisor  = 2,
    k1DModulus     = 3,
    k1DNpotDivisor = 4,
    k3DLinear      = 5,
    k3DInterleaved = 6,
    kContinuation  = 32,
};

enum class AttrSpecial : uint8_t {
    kPointCoordMinY = 33,
    kVertexId       = 34,
    kInstanceId     = 36,
    kFragCoord      = 37,
    kFrontFacing    = 38,
    kPointCoordMaxY = 97,
};

enum class BlockFmt : uint8_t {
    kTiledUInterleaved = 0,
    kTiledLinear       = 1,
    kLinear            = 2,
    kAfbc              = 3, // v5+
};

enum class ColorInternalFmt : uint8_t {
    kRawValue   = 0,
    kR8G8B8A8   = 1,
    kR10G10B10A2 = 2,
    kR8G8B8A2   = 3,
    kR4G4B4A4   = 4,
    kR5G6B5A0   = 5,
    kR5G5B5A1   = 6,
    kRaw8       = 32,
    kRaw16      = 33,
    kRaw32      = 34,
    kRaw64      = 35,
    kRaw128     = 36,
};

// v5 Color Format (writeback) — note R8..A1B5G5R5 match v4 as well; RAW* differs from v4's 4_32B_CHANNELS
enum class ColorWriteFmt : uint8_t {
    kRaw8       = 0,
    kRaw16      = 1,
    kRaw24      = 2,
    kRaw32      = 3,
    kRaw48      = 4,
    kRaw64      = 5,
    kRaw96      = 6,
    kRaw128     = 7,
    kR8         = 16,
    kR8G8       = 17,
    kR8G8B8     = 18,
    kR8G8B8A8   = 19,
    kR4G4B4A4   = 20,
    kR5G6B5     = 21,
    kR10G10B10A2 = 24,
    kR5G5B5A1   = 28,
    kNative     = 31,
};

// v4 SFBD Color Format raw channel widths (0..7)
constexpr uint8_t kV4ColorFmt4x32 = 0u;
constexpr uint8_t kV4ColorFmt1x32 = 3u;
constexpr uint8_t kV4ColorFmt4x16 = 4u;
constexpr uint8_t kV4ColorFmt2x16 = 6u;
constexpr uint8_t kV4ColorFmt1x16 = 7u;

enum class ZsFmt : uint8_t {
    kD16       = 1,
    kD24       = 2,
    kD24X8     = 4,
    kD24S8     = 5,
    kX8D24     = 6,
    kS8D24     = 7,
    kD32       = 14,
    kD32S8X24  = 15,
};

enum class ZInternalFmt : uint8_t {
    kD16 = 0,
    kD24 = 1,
    kD32 = 2,
};

enum class TexDim : uint8_t {
    kCube = 0,
    k1D   = 1,
    k2D   = 2,
    k3D   = 3,
};

enum class TexLayout : uint8_t {
    kTiled  = 1,
    kLinear = 2,
    kAfbc   = 12,
};

enum class SurfaceType : uint8_t {
    k32             = 0,
    k64             = 1,
    k32WithRowStride = 2,
    k64WithStrides  = 3,
};

enum class MipmapMode : uint8_t {
    kNearest             = 0,
    kPerformanceTrilinear = 2,
    kTrilinear           = 3,
};

enum class WrapMode : uint8_t {
    kRepeat               = 8,
    kClampToEdge          = 9,
    kClamp                = 10,
    kClampToBorder        = 11,
    kMirroredRepeat       = 12,
    kMirroredClampToEdge  = 13,
    kMirroredClamp        = 14,
    kMirroredClampToBorder = 15,
};

// Blend Function: A + (B * C)
enum class BlendOpA : uint8_t { kZero = 1, kSrc = 2, kDst = 3 };
enum class BlendOpB : uint8_t { kSrcMinusDst = 0, kSrcPlusDst = 1, kSrc = 2, kDst = 3 };
enum class BlendOpC : uint8_t { kZero = 1, kSrc = 2, kDst = 3, kSrcX2 = 4, kSrcAlpha = 5, kDstAlpha = 6, kConstant = 7 };

constexpr uint32_t pack_blend_fn(BlendOpA a, bool neg_a, BlendOpB b, bool neg_b, BlendOpC c, bool inv_c) {
    return (uint32_t(a) & 3u) | (neg_a ? (1u << 3) : 0u) |
           ((uint32_t(b) & 3u) << 4) | (neg_b ? (1u << 7) : 0u) |
           ((uint32_t(c) & 7u) << 8) | (inv_c ? (1u << 11) : 0u);
}

constexpr uint32_t pack_blend_eq(uint32_t rgb_fn, uint32_t alpha_fn, uint8_t color_mask) {
    return (rgb_fn & 0xFFFu) | ((alpha_fn & 0xFFFu) << 12) | ((uint32_t(color_mask) & 0xFu) << 28);
}

constexpr uint32_t kBlendFnReplace = pack_blend_fn(BlendOpA::kZero, false, BlendOpB::kSrc, false, BlendOpC::kZero, true);
constexpr uint32_t kBlendEqReplace = pack_blend_eq(kBlendFnReplace, kBlendFnReplace, 0xFu);

// ---- Descriptor Raw Word Structures & Packers ----

inline void wr_le32(uint32_t* dst, uint32_t idx, uint32_t v) { dst[idx] = abi::cpu_to_le32(v); }
inline void wr_le64(uint32_t* dst, uint32_t idx, uint64_t v) {
    dst[idx]     = abi::cpu_to_le32(static_cast<uint32_t>(v));
    dst[idx + 1] = abi::cpu_to_le32(static_cast<uint32_t>(v >> 32));
}

// 1. Job Header (32 bytes, align 64)
struct alignas(64) JobHeader {
    uint32_t w[8]{};
};
static_assert(sizeof(JobHeader) == 64 || sizeof(JobHeader) == 32); // alignas(64) pads standalone struct

struct JobHeaderRaw {
    uint32_t w[8]{};
};
static_assert(sizeof(JobHeaderRaw) == 32);

struct JobHeaderCfg {
    JobType  type = JobType::kNull;
    bool     is_64b = true;
    bool     barrier = false;
    bool     invalidate_cache = false;
    bool     suppress_prefetch = false;
    bool     enable_tex_mapper = false;
    bool     relax_dep1 = false;
    bool     relax_dep2 = false;
    uint16_t index = 1;
    uint16_t dep1 = 0;
    uint16_t dep2 = 0;
    uint64_t next = 0;
};

inline void pack_job_header(uint32_t w[8], const JobHeaderCfg& c) {
    for (uint32_t i = 0; i < 8u; ++i) w[i] = 0u;
    const uint32_t w4 = (c.is_64b ? 1u : 0u) |
                        ((uint32_t(c.type) & 0x7Fu) << 1) |
                        (c.barrier ? (1u << 8) : 0u) |
                        (c.invalidate_cache ? (1u << 9) : 0u) |
                        (c.suppress_prefetch ? (1u << 11) : 0u) |
                        (c.enable_tex_mapper ? (1u << 12) : 0u) |
                        (c.relax_dep1 ? (1u << 14) : 0u) |
                        (c.relax_dep2 ? (1u << 15) : 0u) |
                        (uint32_t(c.index) << 16);
    const uint32_t w5 = uint32_t(c.dep1) | (uint32_t(c.dep2) << 16);
    wr_le32(w, 4u, w4);
    wr_le32(w, 5u, w5);
    wr_le64(w, 6u, c.next);
}

// 2. Write Value Job (48 bytes payload+header, 64B aligned)
struct alignas(64) WriteValueJob {
    uint32_t w[16]{};
};
static_assert(sizeof(WriteValueJob) == 64);

inline void pack_write_value_job(WriteValueJob& out, uint16_t index, uint64_t addr,
                                 WriteValueType vtype = WriteValueType::kZero, uint64_t next = 0) {
    for (uint32_t& x : out.w) x = 0u;
    JobHeaderCfg hdr{};
    hdr.type = JobType::kWriteValue;
    hdr.index = index;
    hdr.next = next;
    pack_job_header(out.w, hdr);
    wr_le64(out.w, 8u, addr);
    wr_le32(out.w, 10u, uint32_t(vtype));
}

// 3. Invocation (8 bytes, dynamic workgroup/thread bitfield)
struct InvocationRaw {
    uint32_t w[2]{};
};
static_assert(sizeof(InvocationRaw) == 8);

inline void pack_invocation(uint32_t w[2], uint32_t num_x, uint32_t num_y, uint32_t num_z,
                            uint32_t size_x, uint32_t size_y, uint32_t size_z,
                            uint32_t split = 2u) {
    const uint32_t vals[6] = {
        size_x ? size_x : 1u, size_y ? size_y : 1u, size_z ? size_z : 1u,
        num_x  ? num_x  : 1u, num_y  ? num_y  : 1u, num_z  ? num_z  : 1u,
    };
    uint32_t shifts[7]{};
    uint32_t packed = 0u;
    for (uint32_t i = 0; i < 6u; ++i) {
        packed |= (vals[i] - 1u) << shifts[i];
        shifts[i + 1u] = shifts[i] + log2_ceil_u32(vals[i]);
    }
    const uint32_t w1 = (shifts[1] & 0x1Fu) |
                        ((shifts[2] & 0x1Fu) << 5) |
                        ((shifts[3] & 0x3Fu) << 10) |
                        ((shifts[4] & 0x3Fu) << 16) |
                        ((shifts[5] & 0x3Fu) << 22) |
                        ((split & 0xFu) << 28);
    wr_le32(w, 0u, packed);
    wr_le32(w, 1u, w1);
}

// 4. Draw Descriptor (DCD, 120 bytes = 30 words)
struct DrawCfg {
    bool     four_components_per_vertex = true;
    bool     dcd_64b = true;
    bool     tex_64b = true;
    uint8_t  occlusion_mode = 0;
    bool     front_face_ccw = true;
    bool     cull_front = false;
    bool     cull_back = false;
    uint8_t  flat_shading_vertex = 0;
    bool     primitive_barrier = false;
    bool     clean_fragment_write = false;
    uint32_t instance_size = 1;
    uint32_t instance_prim_size = 1;
    int32_t  offset_start = 0;
    int32_t  prim_index_base = 0;
    uint64_t position = 0;
    uint64_t uniform_buffers = 0;
    uint64_t textures = 0;
    uint64_t samplers = 0;
    uint64_t push_uniforms = 0;
    uint64_t state = 0;
    uint64_t attribute_buffers = 0;
    uint64_t attributes = 0;
    uint64_t varying_buffers = 0;
    uint64_t varyings = 0;
    uint64_t viewport = 0;
    uint64_t occlusion = 0;
    uint64_t thread_storage_or_fbd = 0;
};

inline void pack_draw(uint32_t w[30], const DrawCfg& c) {
    for (uint32_t i = 0; i < 30u; ++i) w[i] = 0u;
    const uint32_t w0 = (c.four_components_per_vertex ? (1u << 0) : 0u) |
                        (c.dcd_64b ? (1u << 1) : 0u) |
                        (c.tex_64b ? (1u << 2) : 0u) |
                        ((uint32_t(c.occlusion_mode) & 3u) << 3) |
                        (c.front_face_ccw ? (1u << 5) : 0u) |
                        (c.cull_front ? (1u << 6) : 0u) |
                        (c.cull_back ? (1u << 7) : 0u) |
                        ((uint32_t(c.flat_shading_vertex) & 1u) << 8) |
                        (c.primitive_barrier ? (1u << 10) : 0u) |
                        (c.clean_fragment_write ? (1u << 11) : 0u) |
                        (uint32_t(encode_padded(c.instance_size)) << 16) |
                        (uint32_t(encode_padded(c.instance_prim_size)) << 24);
    wr_le32(w, 0u, w0);
    wr_le32(w, 1u, static_cast<uint32_t>(c.offset_start));
    wr_le32(w, 2u, static_cast<uint32_t>(c.prim_index_base));
    wr_le64(w, 4u, c.position);
    wr_le64(w, 6u, c.uniform_buffers);
    wr_le64(w, 8u, c.textures);
    wr_le64(w, 10u, c.samplers);
    wr_le64(w, 12u, c.push_uniforms);
    wr_le64(w, 14u, c.state);
    wr_le64(w, 16u, c.attribute_buffers);
    wr_le64(w, 18u, c.attributes);
    wr_le64(w, 20u, c.varying_buffers);
    wr_le64(w, 22u, c.varyings);
    wr_le64(w, 24u, c.viewport);
    wr_le64(w, 26u, c.occlusion);
    wr_le64(w, 28u, c.thread_storage_or_fbd);
}

// 5. Compute Job & Vertex Job (192 bytes, align 64)
struct alignas(64) ComputeJob {
    uint32_t w[48]{}; // Header[0..7], Invocation[8..9], Params[10..15], Draw[16..45], Pad[46..47]
};
static_assert(sizeof(ComputeJob) == 192);

struct ComputeJobCfg {
    JobHeaderCfg hdr;
    uint32_t num_x = 1, num_y = 1, num_z = 1;
    uint32_t size_x = 1, size_y = 1, size_z = 1;
    uint32_t thread_group_split = 2u;
    uint32_t job_task_split = 2u;
    DrawCfg  draw;
};

inline void pack_compute_job(ComputeJob& out, const ComputeJobCfg& c, bool is_vertex = false) {
    for (uint32_t& x : out.w) x = 0u;
    JobHeaderCfg h = c.hdr;
    h.type = is_vertex ? JobType::kVertex : JobType::kCompute;
    pack_job_header(out.w + 0u, h);
    pack_invocation(out.w + 8u, c.num_x, c.num_y, c.num_z, c.size_x, c.size_y, c.size_z, c.thread_group_split);
    wr_le32(out.w, 10u, (c.job_task_split & 0xFu) << 26);
    pack_draw(out.w + 16u, c.draw);
}

inline void pack_vertex_job(ComputeJob& out, const ComputeJobCfg& c) {
    pack_compute_job(out, c, true);
}

// 6. Primitive (24 bytes = 6 words) & Tiler Job (192 bytes, align 64)
struct PrimitiveCfg {
    DrawMode  draw_mode = DrawMode::kTriangles;
    IndexType index_type = IndexType::kNone;
    uint8_t   point_size_array_fmt = 0;
    bool      prim_index_en = false;
    bool      prim_index_wb = false;
    bool      first_provoking_vertex = true;
    bool      low_depth_cull = true;
    bool      high_depth_cull = true;
    uint8_t   prim_restart = 0;
    uint8_t   job_task_split = 6u;
    int32_t   base_vertex_offset = 0;
    uint32_t  prim_restart_index = 0xFFFFFFFFu;
    uint32_t  index_count = 3u;
    uint64_t  indices = 0;
};

inline void pack_primitive(uint32_t w[6], const PrimitiveCfg& c) {
    for (uint32_t i = 0; i < 6u; ++i) w[i] = 0u;
    const uint32_t w0 = (uint32_t(c.draw_mode) & 0xFFu) |
                        ((uint32_t(c.index_type) & 7u) << 8) |
                        ((uint32_t(c.point_size_array_fmt) & 3u) << 11) |
                        (c.prim_index_en ? (1u << 13) : 0u) |
                        (c.prim_index_wb ? (1u << 14) : 0u) |
                        (c.first_provoking_vertex ? (1u << 15) : 0u) |
                        (c.low_depth_cull ? (1u << 16) : 0u) |
                        (c.high_depth_cull ? (1u << 17) : 0u) |
                        ((uint32_t(c.prim_restart) & 3u) << 19) |
                        ((uint32_t(c.job_task_split) & 0x3Fu) << 26);
    wr_le32(w, 0u, w0);
    wr_le32(w, 1u, static_cast<uint32_t>(c.base_vertex_offset));
    wr_le32(w, 2u, c.prim_restart_index);
    wr_le32(w, 3u, c.index_count ? (c.index_count - 1u) : 0u);
    wr_le64(w, 4u, c.indices);
}

struct alignas(64) TilerJob {
    uint32_t w[48]{}; // Header[0..7], Invocation[8..9], Primitive[10..15], Draw[16..45], PrimSize[46..47]
};
static_assert(sizeof(TilerJob) == 192);

struct TilerJobCfg {
    JobHeaderCfg hdr;
    uint32_t num_x = 1, num_y = 1, num_z = 1;
    uint32_t size_x = 1, size_y = 1, size_z = 1;
    uint32_t thread_group_split = 2u;
    PrimitiveCfg prim;
    DrawCfg      draw;
    float        fixed_prim_size = 1.0f;
};

inline void pack_tiler_job(TilerJob& out, const TilerJobCfg& c) {
    for (uint32_t& x : out.w) x = 0u;
    JobHeaderCfg h = c.hdr;
    h.type = JobType::kTiler;
    pack_job_header(out.w + 0u, h);
    pack_invocation(out.w + 8u, c.num_x, c.num_y, c.num_z, c.size_x, c.size_y, c.size_z, c.thread_group_split);
    pack_primitive(out.w + 10u, c.prim);
    pack_draw(out.w + 16u, c.draw);
    wr_le32(out.w, 46u, f32_bits(c.fixed_prim_size));
}

// 7. Fragment Job (64 bytes, align 64) & FBD Pointer Helpers
struct alignas(64) FragmentJob {
    uint32_t w[16]{}; // Header[0..7], Payload[8..15]
};
static_assert(sizeof(FragmentJob) == 64);

// v4 SFBD pointer: Type=0 (bit 0 = 0), 64-byte aligned address
constexpr uint64_t pack_fbd_ptr_v4(uint64_t sfbd_va) {
    return sfbd_va & ~0x3Full;
}

// v5 MFBD pointer (v5.xml Framebuffer pointer): Type=1 (bit 0), ZS CRC ext (bit 1), RT count-1 (bits 5:2), Ptr (63:6)
constexpr uint64_t pack_fbd_ptr_v5(uint64_t mfbd_va, uint32_t rt_count, bool has_zs_crc) {
    const uint32_t rts = rt_count ? (rt_count - 1u) : 0u;
    return (mfbd_va & ~0x3Full) | 1ull | (has_zs_crc ? 2ull : 0ull) | (uint64_t(rts & 0xFu) << 2);
}

inline void pack_fragment_job(FragmentJob& out, uint16_t index, uint32_t min_tile_x, uint32_t min_tile_y,
                              uint32_t max_tile_x, uint32_t max_tile_y, uint64_t fbd_ptr, uint64_t next = 0) {
    for (uint32_t& x : out.w) x = 0u;
    JobHeaderCfg h{};
    h.type = JobType::kFragment;
    h.index = index;
    h.next = next;
    pack_job_header(out.w, h);
    wr_le32(out.w, 8u, (min_tile_x & 0xFFFu) | ((min_tile_y & 0xFFFu) << 16));
    wr_le32(out.w, 9u, (max_tile_x & 0xFFFu) | ((max_tile_y & 0xFFFu) << 16));
    wr_le64(out.w, 10u, fbd_ptr);
}

// 8. Local Storage (TLS/WLS, 32 bytes = 8 words, align 64 when standalone)
constexpr uint32_t kWlsNoWorkgroupMem = 0x80000000u; // log2(0x80000000) == 31

struct alignas(64) LocalStorageDesc {
    uint32_t w[8]{};
};

struct LocalStorageCfg {
    uint32_t tls_size = 0; // log2 shift
    uint32_t tls_sp_offset = 0;
    uint32_t wls_instances = kWlsNoWorkgroupMem;
    uint32_t wls_size_base = 0;
    uint32_t wls_size_scale = 0;
    uint64_t tls_base = 0;
    uint64_t wls_base = 0;
};

inline void pack_local_storage(uint32_t w[8], const LocalStorageCfg& c) {
    for (uint32_t i = 0; i < 8u; ++i) w[i] = 0u;
    const uint32_t w0 = (c.tls_size & 0x1Fu) | ((c.tls_sp_offset & 0x7FFFFFFu) << 5);
    const uint32_t wls_inst_log2 = c.wls_instances ? log2_u32(c.wls_instances) : 31u;
    const uint32_t w1 = (wls_inst_log2 & 0x1Fu) |
                        ((c.wls_size_base & 0x3u) << 5) |
                        ((c.wls_size_scale & 0x1Fu) << 8);
    wr_le32(w, 0u, w0);
    wr_le32(w, 1u, w1);
    wr_le64(w, 2u, c.tls_base);
    wr_le64(w, 4u, c.wls_base);
}

// 9. Midgard Tiler Context (40 bytes = 10 words) & Tiler Weights (32 bytes = 8 words)
constexpr uint32_t kMidgardTilerMinHeaderSize = 512u;
constexpr uint16_t kMidgardTilerDisabled      = 4096u;
constexpr uint16_t kMidgardTilerUser          = 4095u;
constexpr uint16_t kMidgardTilerHierarchyMask = 511u;

struct TilerContextCfg {
    uint32_t polygon_list_size = kMidgardTilerMinHeaderSize;
    uint16_t hierarchy_mask = kMidgardTilerDisabled;
    uint64_t polygon_list = 0;
    uint64_t polygon_list_body = 0;
    uint64_t heap_start = 0;
    uint64_t heap_end = 0;
};

inline void pack_tiler_context(uint32_t w[10], const TilerContextCfg& c) {
    for (uint32_t i = 0; i < 10u; ++i) w[i] = 0u;
    wr_le32(w, 0u, c.polygon_list_size);
    wr_le32(w, 1u, uint32_t(c.hierarchy_mask));
    wr_le64(w, 2u, c.polygon_list);
    wr_le64(w, 4u, c.polygon_list_body);
    wr_le64(w, 6u, c.heap_start);
    wr_le64(w, 8u, c.heap_end);
}

inline void pack_tiler_weights(uint32_t w[8], bool active = true) {
    for (uint32_t i = 0; i < 8u; ++i) wr_le32(w, i, active ? 1u : 0u);
}

inline uint32_t tiler_header_size(uint32_t width, uint32_t height, uint16_t mask, bool hierarchy) {
    if (!hierarchy) return kMidgardTilerMinHeaderSize;
    const uint32_t tw = (width + 15u) / 16u;
    const uint32_t th = (height + 15u) / 16u;
    uint32_t size = 0u;
    for (uint32_t lvl = 0; lvl < 8u; ++lvl) {
        if ((mask & (1u << lvl)) == 0u) continue;
        const uint32_t lw = (tw + (1u << lvl) - 1u) >> lvl;
        const uint32_t lh = (th + (1u << lvl) - 1u) >> lvl;
        size += ((lw * lh + 1u) / 2u) * 8u;
    }
    size = (size + 511u) & ~511u;
    return size < kMidgardTilerMinHeaderSize ? kMidgardTilerMinHeaderSize : size;
}

// 10. v4 Single-Target Framebuffer Descriptor (SFBD, 320 bytes = 80 words, align 64, v4.xml)
struct alignas(64) SfbdDescriptor {
    uint32_t w[80]{}; // LocalStorage[0..7], Params[8..47], Tiler[48..57], Pad1[58..63], Weights[64..71], Pad2[72..79]
};
static_assert(sizeof(SfbdDescriptor) == 320);

struct SfbdCfg {
    LocalStorageCfg  tls;
    ColorInternalFmt internal_fmt = ColorInternalFmt::kR8G8B8A8;
    uint32_t         sample_count = 1u;
    uint32_t         swizzle = kSwzRgba;
    uint8_t          color_wb_fmt = uint8_t(ColorWriteFmt::kR8G8B8A8);
    bool             srgb = false;
    BlockFmt         color_block_fmt = BlockFmt::kLinear;
    bool             dither = false;
    bool             clean_pixel_write = false;
    bool             color_preload = false;
    bool             color_write_en = true;
    bool             zs_write_en = false;
    bool             zs_preload = false;
    ZsFmt            zs_fmt = ZsFmt::kD24S8;
    BlockFmt         zs_block_fmt = BlockFmt::kLinear;
    bool             s_write_en = false;
    uint16_t         bound_min_x = 0, bound_min_y = 0;
    uint16_t         bound_max_x = 0, bound_max_y = 0;
    uint64_t         color_base = 0;
    uint32_t         color_row_stride = 0;
    uint32_t         color_surface_stride = 0;
    uint64_t         zs_base = 0;
    uint32_t         zs_row_stride = 0;
    uint32_t         zs_surface_stride = 0;
    uint32_t         clear_color[4]{};
    float            z_clear = 1.0f;
    uint8_t          s_clear = 0;
    TilerContextCfg  tiler;
    bool             tiler_active = true;
};

inline void pack_sfbd(SfbdDescriptor& out, const SfbdCfg& c) {
    for (uint32_t& x : out.w) x = 0u;
    pack_local_storage(out.w + 0u, c.tls);

    uint32_t* p = out.w + 8u; // Framebuffer Parameters at byte offset 32
    const uint32_t p0 = (uint32_t(c.internal_fmt) & 7u) |
                        ((log2_u32(c.sample_count ? c.sample_count : 1u) & 7u) << 3) |
                        ((c.swizzle & 0xFFFu) << 6) |
                        ((uint32_t(c.color_wb_fmt) & 0x1Fu) << 18) |
                        (c.srgb ? (1u << 25) : 0u) |
                        ((uint32_t(c.color_block_fmt) & 3u) << 26) |
                        (c.dither ? (1u << 28) : 0u) |
                        (c.clean_pixel_write ? (1u << 29) : 0u) |
                        (c.color_preload ? (1u << 30) : 0u) |
                        (c.color_write_en ? (1u << 31) : 0u);
    const uint32_t p1 = ((uint32_t(c.zs_block_fmt) & 3u) << 16) |
                        ((uint32_t(c.zs_fmt) & 0xFu) << 18) |
                        (c.zs_preload ? (1u << 22) : 0u) |
                        (c.zs_write_en ? (1u << 23) : 0u) |
                        (c.s_write_en ? (1u << 31) : 0u);
    wr_le32(p, 0u, p0);
    wr_le32(p, 1u, p1);
    wr_le32(p, 2u, uint32_t(c.bound_min_x) | (uint32_t(c.bound_min_y) << 16));
    wr_le32(p, 3u, uint32_t(c.bound_max_x) | (uint32_t(c.bound_max_y) << 16));

    // Color Writeback RT Buffer at p[12..15]
    wr_le64(p, 12u, c.color_base);
    wr_le32(p, 14u, c.color_row_stride);
    wr_le32(p, 15u, c.color_surface_stride);
    // ZS Writeback RT Buffer at p[16..19]
    wr_le64(p, 16u, c.zs_base);
    wr_le32(p, 18u, c.zs_row_stride);
    wr_le32(p, 19u, c.zs_surface_stride);
    // Clear Color / Color Load at p[24..27]
    if (c.color_preload) {
        wr_le64(p, 24u, c.color_base);
        wr_le32(p, 26u, c.color_row_stride);
        wr_le32(p, 27u, c.color_surface_stride);
    } else {
        for (uint32_t i = 0; i < 4u; ++i) wr_le32(p, 24u + i, c.clear_color[i]);
    }
    // Z Clear / ZS Load at p[28..31]
    if (c.zs_preload) {
        wr_le64(p, 28u, c.zs_base);
        wr_le32(p, 30u, c.zs_row_stride);
        wr_le32(p, 31u, c.zs_surface_stride);
    } else {
        wr_le32(p, 28u, f32_bits(c.z_clear));
    }
    wr_le32(p, 32u, uint32_t(c.s_clear));

    pack_tiler_context(out.w + 48u, c.tiler);
    pack_tiler_weights(out.w + 64u, c.tiler_active);
}

// 11. v5 Multi-Target Framebuffer Descriptor (MFBD, 128 bytes = 32 words, align 64, v5.xml)
struct alignas(64) MfbdDescriptor {
    uint32_t w[32]{}; // LocalStorage[0..7], Params[8..13], Tiler[14..23], Weights[24..31]
};
static_assert(sizeof(MfbdDescriptor) == 128);

struct MfbdCfg {
    LocalStorageCfg tls;
    uint32_t        width = 1, height = 1;
    uint16_t        bound_min_x = 0, bound_min_y = 0;
    uint16_t        bound_max_x = 0, bound_max_y = 0;
    uint32_t        sample_count = 1u;
    uint32_t        tile_size_px = 256u; // 16x16 = 256 px -> log2 = 8
    uint32_t        rt_count = 1u;
    uint32_t        color_buf_alloc = 1024u; // bytes, shr(10)
    uint8_t         s_clear = 0;
    bool            s_write_en = false;
    bool            s_preload_en = false;
    bool            s_unload_en = false;
    ZInternalFmt    z_internal_fmt = ZInternalFmt::kD24;
    bool            z_write_en = false;
    bool            z_preload_en = false;
    bool            z_unload_en = false;
    bool            has_zs_crc_ext = false;
    float           z_clear = 1.0f;
    TilerContextCfg tiler;
    bool            tiler_active = true;
};

inline void pack_mfbd(MfbdDescriptor& out, const MfbdCfg& c) {
    for (uint32_t& x : out.w) x = 0u;
    pack_local_storage(out.w + 0u, c.tls);

    uint32_t* p = out.w + 8u; // Framebuffer Parameters at byte offset 32
    wr_le32(p, 0u, ((c.width ? (c.width - 1u) : 0u) & 0xFFFFu) |
                   (((c.height ? (c.height - 1u) : 0u) & 0xFFFFu) << 16));
    wr_le32(p, 1u, uint32_t(c.bound_min_x) | (uint32_t(c.bound_min_y) << 16));
    wr_le32(p, 2u, uint32_t(c.bound_max_x) | (uint32_t(c.bound_max_y) << 16));
    const uint32_t rts = c.rt_count ? (c.rt_count - 1u) : 0u;
    const uint32_t p3 = (log2_u32(c.sample_count ? c.sample_count : 1u) & 7u) |
                        ((log2_u32(c.tile_size_px ? c.tile_size_px : 256u) & 0xFu) << 9) |
                        ((rts & 0xFu) << 19) |
                        (((c.color_buf_alloc >> 10) & 0xFFu) << 24);
    const uint32_t p4 = uint32_t(c.s_clear) |
                        (c.s_write_en ? (1u << 8) : 0u) |
                        (c.s_preload_en ? (1u << 9) : 0u) |
                        (c.s_unload_en ? (1u << 10) : 0u) |
                        ((uint32_t(c.z_internal_fmt) & 3u) << 16) |
                        (c.z_write_en ? (1u << 18) : 0u) |
                        (c.z_preload_en ? (1u << 19) : 0u) |
                        (c.z_unload_en ? (1u << 20) : 0u) |
                        (c.has_zs_crc_ext ? (1u << 21) : 0u);
    wr_le32(p, 3u, p3);
    wr_le32(p, 4u, p4);
    wr_le32(p, 5u, f32_bits(c.z_clear));

    pack_tiler_context(out.w + 14u, c.tiler);
    pack_tiler_weights(out.w + 24u, c.tiler_active);
}

// 12. v5 ZS CRC Extension (64 bytes = 16 words, align 64)
struct alignas(64) ZsCrcExtension {
    uint32_t w[16]{};
};
static_assert(sizeof(ZsCrcExtension) == 64);

struct ZsExtCfg {
    ZsFmt    write_fmt = ZsFmt::kD24S8;
    BlockFmt block_fmt = BlockFmt::kLinear;
    bool     clean_pixel_write = false;
    uint64_t base = 0;
    uint32_t row_stride = 0;
    uint32_t surface_stride = 0;
};

inline void pack_zs_crc_ext(ZsCrcExtension& out, const ZsExtCfg& c) {
    for (uint32_t& x : out.w) x = 0u;
    const uint32_t w3 = (uint32_t(c.write_fmt) & 0xFu) |
                        ((uint32_t(c.block_fmt) & 3u) << 4) |
                        (c.clean_pixel_write ? (1u << 10) : 0u);
    wr_le32(out.w, 3u, w3);
    wr_le64(out.w, 4u, c.base);
    wr_le32(out.w, 6u, c.row_stride);
    wr_le32(out.w, 7u, c.surface_stride);
}

// 13. v5 RGB Render Target Descriptor (64 bytes = 16 words, align 64)
struct alignas(64) RenderTargetDesc {
    uint32_t w[16]{};
};
static_assert(sizeof(RenderTargetDesc) == 64);

struct RtCfg {
    uint32_t         internal_buf_offset = 0; // bytes, shr(4)
    ColorInternalFmt internal_fmt = ColorInternalFmt::kR8G8B8A8;
    bool             write_enable = true;
    ColorWriteFmt    writeback_fmt = ColorWriteFmt::kR8G8B8A8;
    BlockFmt         block_fmt = BlockFmt::kLinear;
    bool             srgb = false;
    bool             dither = false;
    uint32_t         swizzle = kSwzRgba;
    bool             clean_pixel_write = false;
    bool             preload_enable = false;
    bool             unload_enable = false;
    uint64_t         base = 0;
    uint32_t         row_stride = 0;
    uint32_t         surface_stride = 0;
    uint32_t         clear[4]{};
};

inline void pack_render_target(RenderTargetDesc& out, const RtCfg& c) {
    for (uint32_t& x : out.w) x = 0u;
    const uint32_t w0 = (((c.internal_buf_offset >> 4) & 0xFFFu) << 4) |
                        ((uint32_t(c.internal_fmt) & 0x3Fu) << 26);
    const uint32_t w1 = (c.write_enable ? 1u : 0u) |
                        ((uint32_t(c.writeback_fmt) & 0x1Fu) << 3) |
                        ((uint32_t(c.block_fmt) & 3u) << 10) |
                        (c.srgb ? (1u << 14) : 0u) |
                        (c.dither ? (1u << 15) : 0u) |
                        ((c.swizzle & 0xFFFu) << 16) |
                        (c.clean_pixel_write ? (1u << 31) : 0u);
    const uint32_t w2 = (c.preload_enable ? 1u : 0u) |
                        (c.unload_enable ? (1u << 1) : 0u) |
                        (c.preload_enable ? ((uint32_t(c.writeback_fmt) & 0x1Fu) << 3) : 0u) |
                        (c.preload_enable ? ((uint32_t(c.block_fmt) & 3u) << 10) : 0u);
    wr_le32(out.w, 0u, w0);
    wr_le32(out.w, 1u, w1);
    wr_le32(out.w, 2u, w2);
    // Writeback buffer at words 8..11
    wr_le64(out.w, 8u, c.base);
    wr_le32(out.w, 10u, c.row_stride);
    wr_le32(out.w, 11u, c.surface_stride);
    // Preload buffer or Clear at words 12..15
    if (c.preload_enable) {
        wr_le64(out.w, 12u, c.base);
        wr_le32(out.w, 14u, c.row_stride);
        wr_le32(out.w, 15u, c.surface_stride);
    } else {
        for (uint32_t i = 0; i < 4u; ++i) wr_le32(out.w, 12u + i, c.clear[i]);
    }
}

// 14. Renderer State Descriptor (RSD, 64 bytes = 16 words, align 64) & v5 Blend Descriptor (16 bytes, align 16)
struct StencilCfg {
    uint8_t   ref = 0;
    uint8_t   mask = 0xFFu;
    Func      func = Func::kAlways;
    StencilOp sfail = StencilOp::kKeep;
    StencilOp zfail = StencilOp::kKeep;
    StencilOp zpass = StencilOp::kKeep;
};

constexpr uint32_t pack_stencil(const StencilCfg& s) {
    return uint32_t(s.ref) | (uint32_t(s.mask) << 8) |
           ((uint32_t(s.func) & 7u) << 16) |
           ((uint32_t(s.sfail) & 7u) << 19) |
           ((uint32_t(s.zfail) & 7u) << 22) |
           ((uint32_t(s.zpass) & 7u) << 25);
}

struct alignas(64) RendererStateDesc {
    uint32_t w[16]{};
};
static_assert(sizeof(RendererStateDesc) == 64);

struct RsdCfg {
    uint64_t    shader_pc = 0; // shader_va | first_tag
    uint16_t    sampler_count = 0;
    uint16_t    texture_count = 0;
    uint16_t    attribute_count = 0;
    uint16_t    varying_count = 0;
    uint8_t     ubo_count = 0;
    DepthSource depth_source = DepthSource::kFixedFunction;
    bool        force_early_z = false;
    bool        contains_barrier = false;
    bool        contains_discard = false;
    bool        has_side_effects = false;
    bool        reads_tilebuffer = false;
    bool        forward_pixel_kill = false;
    uint8_t     work_reg_count = 4;
    uint8_t     uniform_count = 0;
    bool        stencil_from_shader = false;
    FpMode      fp_mode = FpMode::kGlInfNanAllowed;
    float       depth_units = 0.0f;
    float       depth_factor = 0.0f;
    float       depth_bias_clamp = 0.0f;
    uint16_t    sample_mask = 0xFFFFu;
    bool        msaa_en = false;
    bool        ff_depth_range_fixed = true;
    Func        depth_func = Func::kAlways;
    bool        depth_write_mask = false;
    bool        ff_near_discard = true;
    bool        ff_far_discard = true;
    uint8_t     stencil_wmask_front = 0xFFu;
    uint8_t     stencil_wmask_back = 0xFFu;
    bool        stencil_en = false;
    bool        alpha_to_coverage = false;
    Func        alpha_test_func = Func::kAlways;
    bool        seamless_cubemaps = true;
    bool        front_depth_bias = false;
    bool        back_depth_bias = false;
    StencilCfg  stencil_front;
    StencilCfg  stencil_back;
    float       alpha_ref = 0.0f;
    uint16_t    thread_balancing = 0;
    // v4 inline blend fields (ignored when v5 = true)
    bool        v4_load_dst = false;
    bool        v4_write_en = true;
    bool        v4_srgb = false;
    bool        v4_dither_disable = false;
    uint32_t    v4_blend_eq = kBlendEqReplace;
    float       v4_blend_const = 0.0f;
};

inline void pack_rsd(RendererStateDesc& out, const RsdCfg& c, bool is_v5) {
    for (uint32_t& x : out.w) x = 0u;
    // Shader (words 0..3)
    wr_le64(out.w, 0u, c.shader_pc);
    wr_le32(out.w, 2u, uint32_t(c.sampler_count) | (uint32_t(c.texture_count) << 16));
    wr_le32(out.w, 3u, uint32_t(c.attribute_count) | (uint32_t(c.varying_count) << 16));
    // Renderer Properties (word 4)
    const uint32_t props = uint32_t(c.ubo_count) |
                           ((uint32_t(c.depth_source) & 3u) << 8) |
                           (c.force_early_z ? (1u << 10) : 0u) |
                           (c.contains_barrier ? (1u << 11) : 0u) |
                           (c.contains_discard ? (1u << 12) : 0u) |
                           (c.has_side_effects ? (1u << 13) : 0u) |
                           (c.reads_tilebuffer ? (1u << 14) : 0u) |
                           (c.forward_pixel_kill ? (1u << 15) : 0u) |
                           ((uint32_t(c.work_reg_count) & 0x1Fu) << 16) |
                           ((uint32_t(c.uniform_count) & 0x1Fu) << 21) |
                           (c.stencil_from_shader ? (1u << 28) : 0u) |
                           ((uint32_t(c.fp_mode) & 7u) << 29);
    wr_le32(out.w, 4u, props);
    wr_le32(out.w, 5u, f32_bits(c.depth_units));
    wr_le32(out.w, 6u, f32_bits(c.depth_factor));
    wr_le32(out.w, 7u, f32_bits(c.depth_bias_clamp));
    // Multisample, Misc (word 8)
    uint32_t ms = uint32_t(c.sample_mask) |
                  (c.msaa_en ? (1u << 16) : 0u) |
                  (c.ff_depth_range_fixed ? (1u << 19) : 0u) |
                  ((uint32_t(c.depth_func) & 7u) << 24) |
                  (c.depth_write_mask ? (1u << 27) : 0u) |
                  (c.ff_near_discard ? (1u << 28) : 0u) |
                  (c.ff_far_discard ? (1u << 29) : 0u);
    if (!is_v5 && c.v4_load_dst) ms |= (1u << 21);
    wr_le32(out.w, 8u, ms);
    // Stencil Mask, Misc (word 9)
    uint32_t sm = uint32_t(c.stencil_wmask_front) |
                  (uint32_t(c.stencil_wmask_back) << 8) |
                  (c.stencil_en ? (1u << 16) : 0u) |
                  (c.alpha_to_coverage ? (1u << 17) : 0u) |
                  ((uint32_t(c.alpha_test_func) & 7u) << 21) |
                  (c.seamless_cubemaps ? (1u << 26) : 0u) |
                  (c.front_depth_bias ? (1u << 28) : 0u) |
                  (c.back_depth_bias ? (1u << 29) : 0u);
    if (!is_v5) {
        if (c.v4_write_en) sm |= (1u << 20);
        if (c.v4_srgb) sm |= (1u << 24);
        if (c.v4_dither_disable) sm |= (1u << 25);
    }
    wr_le32(out.w, 9u, sm);
    wr_le32(out.w, 10u, pack_stencil(c.stencil_front));
    wr_le32(out.w, 11u, pack_stencil(c.stencil_back));
    wr_le32(out.w, 12u, f32_bits(c.alpha_ref));
    wr_le32(out.w, 13u, uint32_t(c.thread_balancing));
    if (!is_v5) {
        wr_le32(out.w, 14u, c.v4_blend_eq);
        wr_le32(out.w, 15u, f32_bits(c.v4_blend_const));
    }
}

struct alignas(16) BlendDesc {
    uint32_t w[4]{};
};
static_assert(sizeof(BlendDesc) == 16);

struct BlendCfg {
    bool     load_dst = false;
    bool     blend_shader = false;
    bool     blend_shader_discard = false;
    bool     alpha_to_one = false;
    bool     enable = true;
    bool     srgb = false;
    bool     round_to_fb_precision = true;
    uint32_t equation = kBlendEqReplace;
    float    constant = 0.0f;
};

inline void pack_blend_v5(BlendDesc& out, const BlendCfg& c) {
    for (uint32_t& x : out.w) x = 0u;
    const uint32_t w0 = (c.load_dst ? (1u << 0) : 0u) |
                        (c.blend_shader ? (1u << 1) : 0u) |
                        (c.blend_shader_discard ? (1u << 2) : 0u) |
                        (c.alpha_to_one ? (1u << 8) : 0u) |
                        (c.enable ? (1u << 9) : 0u) |
                        (c.srgb ? (1u << 10) : 0u) |
                        (c.round_to_fb_precision ? (1u << 11) : 0u);
    wr_le32(out.w, 0u, w0);
    wr_le32(out.w, 2u, c.equation);
    wr_le32(out.w, 3u, f32_bits(c.constant));
}

// 15. Viewport (32 bytes = 8 words, align 32)
struct alignas(32) ViewportDesc {
    uint32_t w[8]{};
};
static_assert(sizeof(ViewportDesc) == 32);

inline void pack_viewport(ViewportDesc& out, float min_x, float min_y, float max_x, float max_y,
                          float min_z, float max_z,
                          uint16_t sc_min_x, uint16_t sc_min_y, uint16_t sc_max_x, uint16_t sc_max_y) {
    wr_le32(out.w, 0u, f32_bits(min_x));
    wr_le32(out.w, 1u, f32_bits(min_y));
    wr_le32(out.w, 2u, f32_bits(max_x));
    wr_le32(out.w, 3u, f32_bits(max_y));
    wr_le32(out.w, 4u, f32_bits(min_z));
    wr_le32(out.w, 5u, f32_bits(max_z));
    wr_le32(out.w, 6u, uint32_t(sc_min_x) | (uint32_t(sc_min_y) << 16));
    wr_le32(out.w, 7u, uint32_t(sc_max_x) | (uint32_t(sc_max_y) << 16));
}

// 16. Attribute Buffer (16 bytes = 4 words) & Attribute (8 bytes = 2 words)
struct alignas(16) AttributeBufferDesc {
    uint32_t w[4]{};
};
static_assert(sizeof(AttributeBufferDesc) == 16);

inline void pack_attribute_buffer(AttributeBufferDesc& out, uint64_t ptr, uint32_t stride, uint32_t size,
                                  AttrType type = AttrType::k1D, uint32_t divisor = 1u) {
    const uint64_t lo64 = (uint64_t(type) & 0x3Full) |
                          (((ptr >> 6) & ((1ull << 50) - 1ull)) << 6) |
                          (uint64_t(encode_padded(divisor)) << 56);
    wr_le64(out.w, 0u, lo64);
    wr_le32(out.w, 2u, stride);
    wr_le32(out.w, 3u, size);
}

inline void pack_attribute_vertex_id(AttributeBufferDesc& out, uint32_t padded_count, int32_t offset, bool instanced) {
    for (uint32_t& x : out.w) x = 0u;
    const uint32_t div_r = instanced ? static_cast<uint32_t>(__builtin_ctz(padded_count ? padded_count : 1u)) : 0x1Fu;
    const uint32_t div_p = instanced ? ((padded_count >> (div_r + 1u)) & 7u) : 4u;
    const uint64_t lo64 = uint64_t(AttrSpecial::kVertexId) |
                          (uint64_t(div_r & 0x1Fu) << 56) |
                          (uint64_t(div_p & 0x7u) << 61);
    wr_le64(out.w, 0u, lo64);
    wr_le32(out.w, 3u, static_cast<uint32_t>(offset));
}

inline void pack_attribute_instance_id(AttributeBufferDesc& out, uint32_t padded_count, int32_t offset, bool instanced) {
    for (uint32_t& x : out.w) x = 0u;
    const uint32_t div_r = instanced ? log2_u32(padded_count ? padded_count : 1u) : 0x1Fu;
    const uint64_t lo64 = uint64_t(AttrSpecial::kInstanceId) | (uint64_t(div_r & 0x1Fu) << 56);
    wr_le64(out.w, 0u, lo64);
    wr_le32(out.w, 2u, instanced ? 1u : 0u);
    wr_le32(out.w, 3u, static_cast<uint32_t>(offset));
}

struct alignas(8) AttributeDesc {
    uint32_t w[2]{};
};
static_assert(sizeof(AttributeDesc) == 8);

inline void pack_attribute(AttributeDesc& out, uint16_t buf_idx, uint32_t pixel_fmt, int32_t offset = 0,
                           bool offset_en = true) {
    const uint32_t w0 = (uint32_t(buf_idx) & 0x1FFu) |
                        (offset_en ? (1u << 9) : 0u) |
                        ((pixel_fmt & 0x3FFFFFu) << 10);
    wr_le32(out.w, 0u, w0);
    wr_le32(out.w, 1u, static_cast<uint32_t>(offset));
}

// 17. Uniform Buffer (8 bytes = 2 words, align 8)
struct alignas(8) UniformBufferDesc {
    uint32_t w[2]{};
};
static_assert(sizeof(UniformBufferDesc) == 8);

inline void pack_uniform_buffer(UniformBufferDesc& out, uint64_t ptr, uint32_t entries_vec4) {
    const uint32_t ents = entries_vec4 ? (entries_vec4 - 1u) : 0u;
    const uint64_t v = (uint64_t(ents) & 0xFFFull) | (((ptr >> 4) & ((1ull << 52) - 1ull)) << 12);
    wr_le64(out.w, 0u, v);
}

// 18. Texture (32 bytes = 8 words, align 64), SurfaceWithStride (16 bytes), Sampler (32 bytes, align 32)
struct alignas(64) TextureDesc {
    uint32_t w[8]{};
};
static_assert(sizeof(TextureDesc) == 32 || sizeof(TextureDesc) == 64);

struct TextureDescRaw {
    uint32_t w[8]{};
};
static_assert(sizeof(TextureDescRaw) == 32);

struct TextureCfg {
    uint16_t    width = 1, height = 1, depth = 1, array_size = 1;
    uint32_t    pixel_fmt = pack_pixel_fmt(kSwzRgba, kFmtRgba8Unorm);
    TexDim      dim = TexDim::k2D;
    TexLayout   layout = TexLayout::kLinear;
    SurfaceType surface_type = SurfaceType::k64WithStrides;
    uint8_t     levels = 1;
    uint32_t    swizzle = kSwzRgba;
};

inline void pack_texture(uint32_t w[8], const TextureCfg& c) {
    for (uint32_t i = 0; i < 8u; ++i) w[i] = 0u;
    wr_le32(w, 0u, ((c.width ? (c.width - 1u) : 0u) & 0xFFFFu) |
                   (((c.height ? (c.height - 1u) : 0u) & 0xFFFFu) << 16));
    wr_le32(w, 1u, ((c.depth ? (c.depth - 1u) : 0u) & 0xFFFFu) |
                   (((c.array_size ? (c.array_size - 1u) : 0u) & 0xFFFFu) << 16));
    const uint32_t w2 = (c.pixel_fmt & 0x3FFFFFu) |
                        ((uint32_t(c.dim) & 3u) << 22) |
                        ((uint32_t(c.layout) & 0xFu) << 24) |
                        ((uint32_t(c.surface_type) & 3u) << 28);
    wr_le32(w, 2u, w2);
    wr_le32(w, 3u, ((c.levels ? (c.levels - 1u) : 0u) & 0xFFu) << 24);
    wr_le32(w, 4u, c.swizzle & 0xFFFu);
}

struct alignas(8) SurfaceWithStrideDesc {
    uint32_t w[4]{};
};
static_assert(sizeof(SurfaceWithStrideDesc) == 16);

inline void pack_surface_with_stride(SurfaceWithStrideDesc& out, uint64_t ptr, int32_t row_stride, int32_t surf_stride) {
    wr_le64(out.w, 0u, ptr);
    wr_le32(out.w, 2u, static_cast<uint32_t>(row_stride));
    wr_le32(out.w, 3u, static_cast<uint32_t>(surf_stride));
}

struct alignas(32) SamplerDesc {
    uint32_t w[8]{};
};
static_assert(sizeof(SamplerDesc) == 32);

struct SamplerCfg {
    bool       mag_nearest = false;
    bool       min_nearest = false;
    MipmapMode mipmap = MipmapMode::kNearest;
    bool       normalized_coords = true;
    bool       isotropic_lod = false;
    int16_t    lod_bias_8_8 = 0;
    uint16_t   min_lod_8_8 = 0;
    uint16_t   max_lod_8_8 = 0;
    WrapMode   wrap_s = WrapMode::kClampToEdge;
    WrapMode   wrap_t = WrapMode::kClampToEdge;
    WrapMode   wrap_r = WrapMode::kClampToEdge;
    Func       compare_func = Func::kNever;
    bool       seamless_cube = true;
    uint32_t   border[4]{};
};

inline void pack_sampler(SamplerDesc& out, const SamplerCfg& c) {
    for (uint32_t& x : out.w) x = 0u;
    const uint32_t w0 = (c.mag_nearest ? (1u << 0) : 0u) |
                        (c.min_nearest ? (1u << 1) : 0u) |
                        ((uint32_t(c.mipmap) & 3u) << 3) |
                        (c.normalized_coords ? (1u << 5) : 0u) |
                        (c.isotropic_lod ? (1u << 6) : 0u) |
                        (uint32_t(static_cast<uint16_t>(c.lod_bias_8_8)) << 16);
    const uint32_t w1 = uint32_t(c.min_lod_8_8) | (uint32_t(c.max_lod_8_8) << 16);
    const uint32_t w2 = (uint32_t(c.wrap_s) & 0xFu) |
                        ((uint32_t(c.wrap_t) & 0xFu) << 4) |
                        ((uint32_t(c.wrap_r) & 0xFu) << 8) |
                        ((uint32_t(c.compare_func) & 7u) << 12) |
                        (c.seamless_cube ? (1u << 15) : 0u);
    wr_le32(out.w, 0u, w0);
    wr_le32(out.w, 1u, w1);
    wr_le32(out.w, 2u, w2);
    for (uint32_t i = 0; i < 4u; ++i) wr_le32(out.w, 4u + i, c.border[i]);
}

} // namespace fb::midgard::desc
