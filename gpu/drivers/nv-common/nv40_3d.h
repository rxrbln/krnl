// NVIDIA NV30 (Rankine) and NV40 (Curie) 3D engine over the push buffer of nv04_chan.h, shared by nv-curie and the
// PS3 RSX: object and initial state, render targets, viewport, vertex and fragment programs, textures, vertex arrays,
// draws, clears, back-end semaphore releases
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Methods from envytools rnndb graph/nv30-40_3d.xml (Mesa nv30-40_3d.xml.h); state sequences as Mesa nv30
// (nv30_screen.c:627-689, nv30_state_validate.c, nv30_vertprog.c:190-217, nv30_fragprog.c:110-129, nv30_vbo.c).
//
// The templates take the device D of nv04_chan.h (push buffer and its hooks) and, found by argument-dependent lookup:
//   bool curie(const D*): the NV40 class (0x4097 / 0x4497), else NV30 (0x0397 / 0x0497 / 0x0697);
//   uint32_t obj_3d(const D*): the handle of the 3D object; uint32_t dma_vram(const D*), dma_gart(const D*): the DMA
//   objects of video memory and of the GART, offsets from 0; uint32_t dma_sem(const D*): the DMA object of the
//   semaphores of sem_release; volatile uint8_t* vram_cpu(D*, uint32_t off): the CPU's view of video memory at off
//   through the FbDev mapping, for fragment programs.
// Optional property traits (false if the driver has none):
//   bool vertex_fetch_be(const D*): vertex attributes and indices are read big-endian (RSX)
//   bool rt_r8_as_b8(const D*): R8 / RG8 targets are B8 / G8B8 surfaces (RSX); the fragment program writes blue,
//   green and blue (fp::Remap)
//   bool no_rt_broadcast(const D*): colour 0 is not broadcast to several targets without the MRT bit (RSX libgcm
//   modes); the fragment program copies it (fp::Key::targets)
//   bool vp_psize_params(const D*): the vertex program's point size needs POINT_PARAMETERS_ENABLE (RSX)
//   bool gpu_big_endian(const D*): the GPU reads memory as big-endian words (RSX; nouveau's mode on big-endian
//   hosts). nv-curie leaves the GPU little-endian on every host (PMC BOOT_1 = 0)
//   bool z16_reads_x16(const D*): Z16 depth buffers read without comparison through X16, filtered by the unit; the
//   A8L8 alias raises STATE_INVALID (RSX, rsx-3d-features.md:22)
//   bool stipple_rsx(const D*): POLYGON_STIPPLE_PATTERN in the RSX order (ps3 Mesa 35bad155e5a), else the G70's
//   bool query_area(const D*, uint32_t& dma, uint32_t& off, uint32_t& bytes): the DMA object of occlusion query
//   reports and the memory it covers; without it no occlusion queries. Optional volatile uint8_t* query_cpu(D*,
//   uint32_t off): CPU view of the query area when it is not in video memory (RSX reports area)
//   bool in_gart(const D*, uint64_t off) / bool gart_addr(const D*, uint64_t off, uint64_t bytes, uint32_t& io):
//   system-memory BOs addressed through dma_gart (DMA1) at GPU offset io (RSX XDR pool)

#pragma once

#include "drivers/nv-common/nv04_chan.h"
#include "drivers/nv-common/nv_swizzle.h"

namespace fb::nv40 {

using nv04::kSc3d;

// Methods (rnndb nv30-40_3d.xml)
enum : uint32_t {
    kDmaNotify = 0x0180, // 13 objects up to 0x01b0: notify, texture 0/1, colour 1, -, colour 0, zeta, vertex 0/1, fence, query
    kDmaQuery = 0x01a8,
    kDmaColor2 = 0x01b4, kDmaColor3 = 0x01b8,
    kRtHoriz = 0x0200, kRtVert = 0x0204, kRtFormat = 0x0208, kColor0Pitch = 0x020c, kColor0Offset = 0x0210,
    kZetaOffset = 0x0214, kColor1Offset = 0x0218, kColor1Pitch = 0x021c, kRtEnable = 0x0220, kZetaPitch = 0x022c,
    kTexUnitsEnable = 0x023c, kColor2Pitch = 0x0280, kColor3Pitch = 0x0284, kColor2Offset = 0x0288,
    kColor3Offset = 0x028c, kViewportTxOrigin = 0x02b8, kViewportClipMode = 0x02bc, kViewportClipHoriz = 0x02c0,
    kViewportClipVert = 0x02c4,
    kDitherEnable = 0x0300, kAlphaFuncEnable = 0x0304, kAlphaFuncFunc = 0x0308, kAlphaFuncRef = 0x030c,
    kBlendFuncEnable = 0x0310, kBlendFuncSrc = 0x0314, kBlendFuncDst = 0x0318, kBlendColor = 0x031c,
    kBlendEquation = 0x0320, kColorMask = 0x0324,
    kStencil = 0x0328, // per face, 0x20 apart: enable, mask, func, ref, func mask, op fail, zfail, zpass
    kShadeModel = 0x0368, kMrtBlendEnable = 0x036c, kMrtColorMask = 0x0370, kLogicOpEnable = 0x0374,
    kLogicOpOp = 0x0378, kBlendColorFloat = 0x037c, kDepthRangeNear = 0x0394, kDepthRangeFar = 0x0398, kMipmapRounding = 0x03b0,
    kLineWidth = 0x03b8, kLineSmoothEnable = 0x03bc, kLineStippleEnable = 0x1db4, kLineStipplePattern = 0x1db8,
    kScissorHoriz = 0x08c0, kScissorVert = 0x08c4, kFpActiveProgram = 0x08e4, kRcEnable = 0x08fc,
    kViewportHoriz = 0x0a00, kViewportVert = 0x0a04, kViewportTranslate = 0x0a20, kViewportScale = 0x0a30,
    kPolygonOffsetPointEnable = 0x0a60, kPolygonOffsetLineEnable = 0x0a64, kPolygonOffsetFillEnable = 0x0a68,
    kDepthBoundsTestEnable = 0x0380, kDepthBoundsZmin = 0x0384, kDepthBoundsZmax = 0x0388, // NV35, NV40 (rnndb)
    kDepthFunc = 0x0a6c, kDepthWriteEnable = 0x0a70, kDepthTestEnable = 0x0a74, kPolygonOffsetFactor = 0x0a78,
    kPolygonOffsetUnits = 0x0a7c, kUnk0b40 = 0x0b40, kVpUploadInst = 0x0b80,
    kVertexTwoSideEnable = 0x142c, kFpRegControl = 0x1450, kFlatshadeFirst = 0x1454, kVpClipPlanesEnable = 0x1478, kPolygonStippleEnable = 0x147c, kPolygonStipplePattern = 0x1480,
    kVtxBuf = 0x1680, kVtxCacheInvalidate1710 = 0x1710, kVtxCacheInvalidate = 0x1714, kR1718 = 0x1718,
    kVbElementBase = 0x173c, kVtxFmt = 0x1740, kQueryReset = 0x17c8, kQueryEnable = 0x17cc, kQueryGet = 0x1800,
    kBeginEnd = 0x1808, kVbElementU16 = 0x180c, kVbElementU32 = 0x1810, kVbVertexBatch = 0x1814,
    kIdxBufOffset = 0x181c, kIdxBufFormat = 0x1820, kVbIndexBatch = 0x1824, kPolygonModeFront = 0x1828,
    kPolygonModeBack = 0x182c, kCullFace = 0x1830, kFrontFace = 0x1834, kPolygonSmoothEnable = 0x1838,
    kCullFaceEnable = 0x183c, kTexSize1 = 0x1840,
    kTexOffset = 0x1a00, // per unit, 0x20 apart: offset, format, wrap, enable, swizzle, filter, npot size, border
    kFpControl = 0x1d60, kSemOffset = 0x1d6c, kSemRelease = 0x1d70, kDepthControl = 0x1d78,
    kMultisampleControl = 0x1d7c, kCoordConventions = 0x1d88, kClearDepthValue = 0x1d8c, kClearColorValue = 0x1d90,
    kClearBuffers = 0x1d94, kPrimitiveRestartEnable = 0x1dac, kPrimitiveRestartIndex = 0x1db0,
    kEngine = 0x1e94, kVpUploadFromId = 0x1e9c, kVpStartFromId = 0x1ea0, kPointParametersEnable = 0x1ee4, kPointSize = 0x1ee0,
    kPointSprite = 0x1ee8, kVpUploadConstId = 0x1efc, kTexCacheCtl = 0x1fd8, kVpAttribEn = 0x1ff0, kVpResultEn = 0x1ff4,
};

constexpr uint32_t kNi = 0x40000000; // header bit: the words go to one method
constexpr uint32_t kPointSpriteEnable = 1;     // POINT_SPRITE; bits 8-15: texcoords the point coordinate replaces
constexpr uint32_t kResultEnPointSize = 1u << 5; // VP_RESULT_EN: point size of the vertex program (nv30_draw.c PSIZE)

// RT_FORMAT
enum : uint32_t {
    kRtR5G6B5 = 0x03, kRtX8R8G8B8 = 0x05, kRtA8R8G8B8 = 0x08, kRtB8 = 0x09, kRtG8B8 = 0x0a, kRtA16B16G16R16F = 0x0b,
    kRtA32B32G32R32F = 0x0c, kRtR32F = 0x0d, kRtX8B8G8R8 = 0x0f, kRtA8B8G8R8 = 0x10,
    kRtZ16 = 0x20, kRtZ24S8 = 0x40, kRtLinear = 0x100, kRtSwizzled = 0x200,
};
constexpr uint32_t kRtEnableMrt = 0x10;
// RT_FORMAT colour code 0x0a (G8B8) is known from the RSX only (libgcm CELL_GCM_SURFACE_G8B8, rpcs3)

// Primitives of BEGIN_END
enum : uint32_t {
    kPrimStop, kPrimPoints, kPrimLines, kPrimLineLoop, kPrimLineStrip, kPrimTriangles, kPrimTriangleStrip,
    kPrimTriangleFan, kPrimQuads, kPrimQuadStrip, kPrimPolygon,
};

// VTXFMT type
enum : uint32_t { kVtxU8x4Bgra = 0, kVtxS16Norm = 1, kVtxF32 = 2, kVtxF16 = 3, kVtxU8Norm = 4, kVtxS16 = 5, kVtxU8 = 7 };
constexpr uint32_t kVtxBufDma1 = 0x80000000, kIdxDma1 = 1, kIdxU32 = 0x00, kIdxU16 = 0x10;

// CLEAR_BUFFERS
enum : uint32_t { kClearDepth = 1, kClearStencil = 2, kClearR = 0x10, kClearG = 0x20, kClearB = 0x40, kClearA = 0x80 };
constexpr uint32_t kClearRgba = 0xf0;

// GL enum values of the state methods (compare, blend, stencil, faces)
constexpr uint32_t kGlNever = 0x200; // + PipeCompare order: never, less, equal, lequal, greater, notequal, gequal, always
constexpr uint32_t kGlFront = 0x404, kGlBack = 0x405, kGlFrontAndBack = 0x408, kGlCw = 0x900, kGlCcw = 0x901;
constexpr uint32_t kGlPoint = 0x1b00, kGlLine = 0x1b01, kGlFill = 0x1b02; // POLYGON_MODE
constexpr uint32_t kGlFlat = 0x1d00, kGlSmooth = 0x1d01;

// TEX_FORMAT (NV40)
enum : uint32_t {
    kTexDma0 = 0x1, kTexDma1 = 0x2, kTexCubic = 0x4, kTexNoBorder = 0x8, kTex1D = 0x10, kTex2D = 0x20, kTex3D = 0x30,
    kTexLinear = 0x2000, kTexRect = 0x4000, kTexNv40Bit15 = 0x8000, // Mesa sets 0x8000 on NV40 (nv30_texture.c)
};
// TEX_WRAP GAMMA_DECREASE_FILTER of red, green and blue: sRGB decoding (rnndb, nv30_format.c SRGB, also on NV3x)
constexpr uint32_t kTexWrapSrgb = 0x00700000;
enum : uint32_t {
    kTexL8 = 0x01, kTexA1R5G5B5 = 0x02, kTexA4R4G4B4 = 0x03, kTexR5G6B5 = 0x04, kTexA8R8G8B8 = 0x05, kTexDxt1 = 0x06,
    kTexDxt3 = 0x07, kTexDxt5 = 0x08, kTexA8L8 = 0x0b, kTexZ24 = 0x10, kTexZ16 = 0x12, kTexA16 = 0x14,
    kTexA16L16 = 0x15, kTexHilo8 = 0x18, kTexRgba16F = 0x1a, kTexRgba32F = 0x1b,
    kTexR32F = 0x1c, kTexRg16F = 0x1f, // nv30_format.c:46-47 (not in rnndb)
};
constexpr uint32_t kTexEnable40 = 0x80000000, kTexEnable30 = 0x40000000;

// TEX_SWIZZLE: per result r, g, b, a the bit pair at 2, 4, 6, 0 picks the texel component (3 = bits 0-7 of a word,
// 0 = the highest) and the pair 8 above takes 0, 1 or that component (nv30_texture.c swizzle(), nv30_format.c)
enum : uint32_t { kSwzZero = 0, kSwzOne = 1, kSwzTexel = 2 };
constexpr uint32_t kSwzShift[4] = {2, 4, 6, 0};
constexpr uint32_t tex_swizzle(const uint8_t src[4], const uint8_t comp[4]) {
    uint32_t v = 0;
    for (uint32_t c = 0; c < 4; ++c) v |= (src[c] & 3u) << (8 + kSwzShift[c]) | (3u - (comp[c] & 3u)) << kSwzShift[c];
    return v;
}

using nv::swizzle_index;

constexpr uint32_t ilog2(uint32_t v) { return v ? 31u - static_cast<uint32_t>(__builtin_clz(v)) : 0u; }
inline uint32_t fbits(float f) {
    uint32_t u;
    __builtin_memcpy(&u, &f, 4);
    return u;
}

template <typename D> bool trait_vertex_fetch_be(const D* d) {
    if constexpr (requires { vertex_fetch_be(d); }) return vertex_fetch_be(d);
    else return false;
}
template <typename D> bool trait_gpu_big_endian(const D* d) {
    if constexpr (requires { gpu_big_endian(d); }) return gpu_big_endian(d);
    else return false;
}
template <typename D> bool trait_rt_r8_as_b8(const D* d) {
    if constexpr (requires { rt_r8_as_b8(d); }) return rt_r8_as_b8(d);
    else return false;
}
template <typename D> bool trait_z16_reads_x16(const D* d) {
    if constexpr (requires { z16_reads_x16(d); }) return z16_reads_x16(d);
    else return false;
}
template <typename D> bool trait_identity_remap(const D* d) {
    if constexpr (requires { identity_remap(d); }) return identity_remap(d);
    else return false;
}
// X16 ignores the TEX_FILTER SIGNED bits (RSX, rpcs3 Common/TextureUtils.cpp:1309)
template <typename D> bool trait_x16_unsigned(const D* d) {
    if constexpr (requires { x16_unsigned(d); }) return x16_unsigned(d);
    else return false;
}
// DEPTH_BOUNDS_TEST_* (NV35 and NV4x classes, rnndb nv30-40_3d.xml:266-268, nv30_screen.c PIPE_CAP_DEPTH_BOUNDS_TEST)
template <typename D> bool trait_depth_bounds(const D* d) {
    if constexpr (requires { depth_bounds(d); }) return depth_bounds(d);
    else return curie(d);
}
template <typename D> bool trait_no_rt_broadcast(const D* d) {
    if constexpr (requires { no_rt_broadcast(d); }) return no_rt_broadcast(d);
    else return false;
}
template <typename D> bool trait_stipple_rsx(const D* d) {
    if constexpr (requires { stipple_rsx(d); }) return stipple_rsx(d);
    else return false;
}
template <typename D> bool trait_vp_psize_params(const D* d) {
    if constexpr (requires { vp_psize_params(d); }) return vp_psize_params(d);
    else return false;
}

// Optional: the DMA object of occlusion query reports and the video memory it covers (Mesa nv30_screen.c DMA_QUERY)
template <typename D> bool trait_query(const D* d, uint32_t& dma, uint32_t& off, uint32_t& bytes) {
    if constexpr (requires { query_area(d, dma, off, bytes); }) return query_area(d, dma, off, bytes);
    else return false;
}
template <typename D> bool trait_in_gart(const D* d, uint64_t off) {
    if constexpr (requires { in_gart(d, off); }) return in_gart(d, off);
    else return false;
}
template <typename D> bool trait_gart_addr(const D* d, uint64_t off, uint64_t bytes, uint32_t& io) {
    if constexpr (requires { gart_addr(d, off, bytes, io); }) return gart_addr(d, off, bytes, io);
    else return false;
}

template <typename D> void m1(D* d, uint32_t mthd, uint32_t v) { nv04::push1(d, kSc3d, mthd, v); }
template <typename D> void mn(D* d, uint32_t mthd, const uint32_t* v, uint32_t n) { nv04::push(d, kSc3d, mthd, v, n); }

// The 3D object on its subchannel, its DMA objects and the state Mesa gives each new context
template <typename D> void init_3d(D* d) {
    m1(d, nv04::kMthdObject, obj_3d(d));
    const uint32_t vram = dma_vram(d), gart = dma_gart(d), sem = dma_sem(d);
    uint32_t qdma = 0, qoff, qbytes;
    if (!trait_query(d, qdma, qoff, qbytes)) qdma = 0;
    const uint32_t dma[13] = {0, vram, gart, vram, 0, vram, vram, vram, gart, sem, qdma, 0, 0};
    mn(d, kDmaNotify, dma, 13);
    if (!curie(d)) {
        m1(d, kMipmapRounding, 0x00100000); // 0x03b0 on NV30
        m1(d, 0x1d80, 3);
        m1(d, 0x1e98, 0);
        const uint32_t v17e0[3] = {fbits(0.0f), fbits(0.0f), fbits(1.0f)};
        mn(d, 0x17e0, v17e0, 3);
        uint32_t v1f80[16] = {};
        v1f80[8] = 0x0000ffff;
        mn(d, 0x1f80, v1f80, 16);
        m1(d, kRcEnable, 0);
    } else {
        const uint32_t c23[2] = {vram, vram};
        mn(d, kDmaColor2, c23, 2);
        m1(d, kFpRegControl, 4);
        const uint32_t zcull[3] = {0x00000010, 0x01000100, 0xff800006};
        mn(d, 0x1ea4, zcull, 3);
        m1(d, 0x1fc4, 0x06144321);
        const uint32_t v1fc8[2] = {0xedcba987, 0x0000006f};
        mn(d, 0x1fc8, v1fc8, 2);
        m1(d, 0x1fd0, 0x00171615);
        m1(d, 0x1fd4, 0x001b1a19);
        m1(d, 0x1ef8, 0x0020ffff);
        // SET_INDEXED_CONSTANT_READ_LIMITS max << 16 | min: Mesa's 0x01d300d4 zeroes indexed reads below slot 212 on the
        // RSX and the G70 (g70-validation.md, ps3 Mesa 3ad791e96b0); constants start at slot 0 here
        m1(d, 0x1d64, 0x01d30000);
        m1(d, kMipmapRounding, 0x00100000); // MODE_DOWN
    }
    m1(d, kDepthControl, 1); // near/far clipping (Mesa's rasterizer state, nv30_state.c:191)
}

// Back-end semaphore release: value lands at offset of the dma_sem object once the draws before it are written
template <typename D> void sem_release(D* d, uint32_t offset, uint32_t value) {
    m1(d, kSemOffset, offset);
    m1(d, kSemRelease, value);
}

// Render targets in video memory. Offsets are rounded down to 64 bytes by the hardware (nv30_state_validate.c)
struct Surf {
    uint32_t off = 0, pitch = 0; // bytes; swizzled: pitch 0 (the hardware takes the width)
    uint32_t fmt = 0;            // kRt* colour code, or kRtZ16 / kRtZ24S8 for the zeta buffer
};
struct Targets {
    Surf color[4];
    uint32_t colors = 0; // bound colour targets, from 0
    Surf zeta;
    bool has_zeta = false;
    bool swizzled = false; // power of two width and height, all targets
    bool broadcast = false; // colour 0 to every target: the RT_ENABLE without the MRT bit
    uint32_t width = 0, height = 0;
    uint32_t samples = 1; // 2: two texels per pixel side by side, 4: 2 x 2 texels; linear targets only
};
// RT_FORMAT bits 12-15 (Mesa nv30_miptree.c ms_mode): the gcm surface antialias modes DIAGONAL_CENTERED_2 (3) and
// SQUARE_CENTERED_4 (4) of RPCS3 gcm_enums.h:932; SQUARE_ROTATED_4 (5) unused, its positions unknown
inline uint32_t rt_ms_mode(uint32_t samples) { return samples == 4 ? 4u << 12 : samples == 2 ? 3u << 12 : 0u; }

template <typename D> void set_targets(D* d, const Targets& t) {
    uint32_t fmt = t.swizzled ? kRtSwizzled | ilog2(t.width) << 16 | ilog2(t.height) << 24 : kRtLinear | rt_ms_mode(t.samples);
    // a format each without a buffer, as Mesa picks it
    fmt |= t.colors ? t.color[0].fmt : t.has_zeta && t.zeta.fmt == kRtZ24S8 ? kRtA8R8G8B8 : kRtR5G6B5;
    fmt |= t.has_zeta ? t.zeta.fmt : t.colors && t.color[0].fmt != kRtR5G6B5 ? kRtZ24S8 : kRtZ16;
    uint32_t enable = (1u << t.colors) - 1u;
    if (t.colors > 1 && !t.broadcast) enable |= kRtEnableMrt;
    m1(d, 0x1da4, 0);
    const uint32_t rt[3] = {t.width << 16, t.height << 16, fmt};
    mn(d, kRtHoriz, rt, 3);
    const uint32_t vp[4] = {0, 0, (t.width - 1) << 16, (t.height - 1) << 16};
    mn(d, kViewportTxOrigin, vp, 4);
    const Surf& c0 = t.colors ? t.color[0] : t.zeta;
    const Surf& z = t.has_zeta ? t.zeta : t.color[0];
    if (curie(d)) {
        m1(d, kZetaPitch, z.pitch ? z.pitch : 64);
        const uint32_t v[3] = {c0.pitch ? c0.pitch : 64, c0.off & ~63u, z.off & ~63u};
        mn(d, kColor0Pitch, v, 3);
    } else {
        const uint32_t v[3] = {(z.pitch ? z.pitch : 64) << 16 | (c0.pitch ? c0.pitch : 64), c0.off & ~63u, z.off & ~63u};
        mn(d, kColor0Pitch, v, 3);
    }
    if (t.colors > 1) {
        const uint32_t v[2] = {t.color[1].off & ~63u, t.color[1].pitch ? t.color[1].pitch : 64};
        mn(d, kColor1Offset, v, 2);
    }
    for (uint32_t i = 2; i < t.colors && curie(d); ++i) {
        m1(d, i == 2 ? kColor2Offset : kColor3Offset, t.color[i].off & ~63u);
        m1(d, i == 2 ? kColor2Pitch : kColor3Pitch, t.color[i].pitch ? t.color[i].pitch : 64);
    }
    m1(d, kRtEnable, enable);
}

// Viewport transform (window = ndc * scale + translate) and its pixel rectangle; depth range
template <typename D> void set_viewport(D* d, const float scale[3], const float translate[3], float znear, float zfar,
                                        uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    const uint32_t v[8] = {fbits(translate[0]), fbits(translate[1]), fbits(translate[2]), 0,
                           fbits(scale[0]),     fbits(scale[1]),     fbits(scale[2]),     0};
    mn(d, kViewportTranslate, v, 8);
    const uint32_t r[2] = {fbits(znear), fbits(zfar)};
    mn(d, kDepthRangeNear, r, 2);
    const uint32_t hv[2] = {w << 16 | x, h << 16 | y};
    mn(d, kViewportHoriz, hv, 2);
}

// Scissor rectangle; w == 0: off (Mesa's 0x10000000 pair)
template <typename D> void set_scissor(D* d, uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    const uint32_t v[2] = {w ? w << 16 | x : 0x10000000u, w ? h << 16 | y : 0x10000000u};
    mn(d, kScissorHoriz, v, 2);
}

// State as method / value pairs (blend, depth, stencil, rasterizer), sent in runs of consecutive methods
struct MethodValue {
    uint32_t mthd, value;
};
template <typename D> void send_state(D* d, const MethodValue* s, uint32_t n) {
    for (uint32_t i = 0; i < n;) {
        uint32_t k = 1;
        while (i + k < n && k < 2047 && s[i + k].mthd == s[i].mthd + 4 * k) ++k;
        nv04::push_wait(d, k + 1);
        if (d->dead) return;
        ring_word(d, nv04::push_hdr(kSc3d, s[i].mthd, k));
        for (uint32_t j = 0; j < k; ++j) ring_word(d, s[i + j].value);
        d->free -= k + 1;
        i += k;
    }
}

// Vertex program: instructions from slot start (absolute branch targets and constant indices of the program count
// from 0, so start is 0 unless the program was built for it), attribute inputs and result registers
template <typename D> void load_vp(D* d, const uint32_t* words, uint32_t insns, uint32_t start) {
    m1(d, kVpUploadFromId, start);
    for (uint32_t i = 0; i < insns; i += 8) {
        const uint32_t k = insns - i < 8 ? insns - i : 8; // VP_UPLOAD_INST takes 32 words, the slot advances per 4
        mn(d, kVpUploadInst, words + 4 * i, 4 * k);
    }
}
template <typename D> void vp_consts(D* d, uint32_t first, const float* v, uint32_t slots) {
    for (uint32_t i = 0; i < slots; i += 8) {
        const uint32_t k = slots - i < 8 ? slots - i : 8;
        nv04::push_wait(d, 2 + 4 * k);
        if (d->dead) return;
        ring_word(d, nv04::push_hdr(kSc3d, kVpUploadConstId, 1 + 4 * k));
        ring_word(d, first + i);
        for (uint32_t j = 0; j < 4 * k; ++j) ring_word(d, fbits(v[4 * i + j]));
        d->free -= 2 + 4 * k;
    }
}
template <typename D> void start_vp(D* d, uint32_t start, uint32_t attribs, uint32_t results) {
    m1(d, kVpStartFromId, start);
    if (curie(d)) {
        const uint32_t v[2] = {attribs, results};
        mn(d, kVpAttribEn, v, 2);
        m1(d, kEngine, 0x11);
    } else {
        m1(d, kEngine, 0x13);
    }
}

// Fragment program words (constants patched in) to video memory at off as the GPU reads them: a big-endian GPU
// fetches the program in 16-bit halves, each word goes halfword swapped (nouveau nv30_fragprog.c, mesa-nv30-rsx.patch
// nv30_fragprog_word()); a little-endian one takes the words as they are
template <typename D> void write_fp(D* d, uint32_t off, const uint32_t* words, uint32_t n) {
    volatile uint32_t* p = reinterpret_cast<volatile uint32_t*>(vram_cpu(d, off));
    const bool be = trait_gpu_big_endian(d);
    for (uint32_t i = 0; i < n; ++i) {
        const uint32_t w = words[i];
        p[i] = be ? abi::cpu_to_be32(w << 16 | w >> 16) : abi::cpu_to_le32(w);
    }
}
// The program at off (64-byte aligned) in video memory; texcoords: NV30 TEX_UNITS_ENABLE
template <typename D> void bind_fp(D* d, uint32_t off, uint32_t control, uint32_t texcoords) {
    m1(d, kFpActiveProgram, off | 1u); // DMA0: video memory
    m1(d, kFpControl, control);
    if (!curie(d)) {
        m1(d, kFpRegControl, 0x00010004);
        m1(d, kTexUnitsEnable, texcoords);
    } else {
        m1(d, kUnk0b40, 0);
    }
}
// COORD_CONVENTIONS: the target height and the origin and centre bits; POINT_SPRITE
template <typename D> void set_coords(D* d, uint32_t height, uint32_t conventions, uint32_t point_sprite) {
    m1(d, kCoordConventions, conventions | height);
    m1(d, kPointSprite, point_sprite);
}

// One texture unit as its method words
struct TexUnit {
    uint32_t offset = 0, format = 0, wrap = 0, enable = 0, swizzle = 0, filter = 0, npot = 0, border = 0;
    uint32_t size1 = 0; // NV40: depth << 20 | pitch of a linear texture
};
template <typename D> void set_texture(D* d, uint32_t unit, const TexUnit& t) {
    if (curie(d)) m1(d, kTexSize1 + 4 * unit, t.size1);
    const uint32_t v[8] = {t.offset, t.format, t.wrap, t.enable, t.swizzle, t.filter, t.npot, t.border};
    mn(d, kTexOffset + 0x20 * unit, v, 8);
}
template <typename D> void disable_texture(D* d, uint32_t unit) { m1(d, kTexOffset + 0x20 * unit + 12, 0); }

// Vertex arrays: per attribute its offset (kVtxBufDma1 for the GART) and VTXFMT; unused ones float with size 0
struct VtxArray {
    uint32_t offset = 0;
    uint32_t fmt = kVtxF32; // type | size << 4 | stride << 8
};
template <typename D> void set_arrays(D* d, const VtxArray* a, uint32_t n) {
    uint32_t off[16], fmt[16];
    for (uint32_t i = 0; i < 16; ++i) off[i] = i < n ? a[i].offset : 0, fmt[i] = i < n ? a[i].fmt : kVtxF32;
    mn(d, kVtxFmt, fmt, 16);
    mn(d, kVtxBuf, off, 16);
    m1(d, kVtxCacheInvalidate1710, 0);
    if (curie(d)) {
        m1(d, kVtxCacheInvalidate, 0);
        m1(d, kTexCacheCtl, 2), m1(d, kTexCacheCtl, 1);
        m1(d, kR1718, 0), m1(d, kR1718, 0), m1(d, kR1718, 0);
    }
}

// Batches of up to 256 vertices or indices from first, as (count - 1) << 24 | first words of one method
template <typename D> void batches(D* d, uint32_t mthd, uint32_t first, uint32_t count) {
    while (count) {
        const uint32_t words = (count + 255) / 256 < 2047 ? (count + 255) / 256 : 2047;
        nv04::push_wait(d, words + 1);
        if (d->dead) return;
        ring_word(d, kNi | nv04::push_hdr(kSc3d, mthd, words));
        for (uint32_t i = 0; i < words; ++i) {
            const uint32_t k = count < 256 ? count : 256;
            ring_word(d, (k - 1) << 24 | first);
            first += k, count -= k;
        }
        d->free -= words + 1;
    }
}
template <typename D> void draw_arrays(D* d, uint32_t prim, uint32_t first, uint32_t count) {
    if (!count) return;
    m1(d, kBeginEnd, prim);
    batches(d, kVbVertexBatch, first, count);
    m1(d, kBeginEnd, kPrimStop);
}
// Indices from an index buffer at offset (kIdxDma1 in fmt for the GART), kIdxU16 or kIdxU32
template <typename D> void draw_indexed(D* d, uint32_t prim, uint32_t offset, uint32_t fmt, uint32_t first, uint32_t count) {
    if (!count) return;
    m1(d, kIdxBufOffset, offset);
    m1(d, kIdxBufFormat, fmt);
    m1(d, kBeginEnd, prim);
    batches(d, kVbIndexBatch, first, count);
    m1(d, kBeginEnd, kPrimStop);
}

// Clear of the bound targets within the scissor: colour as the target's packed bits, depth / stencil as the zeta
// buffer's word (Z24S8: depth << 8 | stencil)
template <typename D> void clear(D* d, uint32_t buffers, uint32_t color, uint32_t zs) {
    if (buffers & (kClearDepth | kClearStencil)) m1(d, kClearDepthValue, zs);
    if (buffers & kClearRgba) m1(d, kClearColorValue, color);
    m1(d, kClearBuffers, buffers);
}

} // namespace fb::nv40
