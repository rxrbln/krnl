// Vendor-neutral programmable pipeline state handed from gpu-srv to drivers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/drm.h"
#include "core/fixed.h"
#include "core/shader/ir.h"
#include <stddef.h>
#include <stdint.h>

// gpu-srv decodes the client command stream, resolves GEM handles to VRAM ranges, validates every
// size and offset against the backing objects, and passes a complete state snapshot per draw.
// Drivers diff it against what they emitted last; `dirty` is a hint, not a contract.
namespace gpu::pipe {

using abi::PipeFmt;

struct FmtInfo {
    uint8_t bytes;     // per pixel, or per 4x4 block when compressed
    uint8_t comps;     // 1..4
    uint8_t kind;      // kUnorm, kSnorm, kUint, kSint, kFloat, kUscaled, kSscaled, kDepth
    bool compressed;
    bool bgra;         // vertex color data stored B, G, R, A
    bool srgb = false; // colour components sRGB encoded (alpha linear)
};
enum : uint8_t { kUnorm, kSnorm, kUint, kSint, kFloat, kUscaled, kSscaled, kDepth };
const FmtInfo& fmt_info(PipeFmt f);
// The border colour as a texel of the format: components it lacks read 0, alpha 1 (GL 2.1 3.8.8); in may be out
inline void fmt_border(PipeFmt f, const float in[4], float out[4]) {
    const FmtInfo& fi = fmt_info(f);
    const uint32_t n = fi.kind == kDepth ? 1u : fi.comps;
    for (uint32_t c = 0; c < 4; ++c) out[c] = c < n ? in[c] : c == 3 ? 1.0f : 0.0f;
}
bool fmt_is_texture(PipeFmt f); // usable as texture / render target
bool fmt_texture_by_caps(PipeFmt f); // sampled and bound as image only where the pipe reports abi::kFmtCapTexture
bool fmt_view_ok(PipeFmt image, PipeFmt view); // texels of image can be accessed as those of view
bool fmt_has_stencil(abi::PipeFmt f);
bool fmt_is_integer(PipeFmt f); // unnormalized integer components
bool fmt_is_vertex(PipeFmt f);  // usable as vertex attribute
bool fmt_is_texel(PipeFmt f);   // texel buffers: textures and three whole 32-bit components, those by kFmtCapTexBuffer

constexpr uint32_t kMaxTargets = 8, kMaxVertexBuffers = 16, kMaxAttribs = 16, kMaxCbufs = 16, kMaxUnits = 32;
constexpr uint32_t kStages = 6, kGfxStages = 2; // vertex, fragment, compute, geometry, control, evaluation
constexpr uint32_t kStageFs = 1, kStageCs = 2, kStageGs = 3, kStageTcs = 4, kStageTes = 5;
constexpr uint32_t kMaxStorageBufs = 32, kMaxImages = 32;
constexpr uint32_t kMaxGfxStorageBufs = 16, kMaxGfxImages = 16; // per graphics stage (PipeCaps::max_gfx_storage_bufs, max_gfx_images)
// Slots of one graphics stage
inline uint32_t gfx_storage_bufs(const abi::PipeCaps& c, bool fragment) {
    return fragment || !(c.features2 & abi::kPipeFeat2FragmentStorage) ? c.max_gfx_storage_bufs : 0;
}
inline uint32_t gfx_images(const abi::PipeCaps& c, bool fragment) {
    return fragment || !(c.features2 & abi::kPipeFeat2FragmentStorage) ? c.max_gfx_images : 0;
}
constexpr uint32_t kMaxSamples = 16;
constexpr float kMaxLodBias = 16.0f; // highest LOD bias limit of a sampler (kPipeSetSampler)
// x, y of each sample in the pixel for 1, 2, 4, 8 or 16 samples: the standard locations of Vulkan and Direct3D
const float (*sample_positions(uint32_t samples))[2];
// Location of sample i of a samples-count pattern on the device (PipeCaps::sample_pos, else the standard one)
void sample_position(const abi::PipeCaps& c, uint32_t samples, uint32_t i, float xy[2]);
inline bool standard_sample_positions(const abi::PipeCaps& c) { // every count uses the standard locations
    for (const auto& n : c.sample_pos)
        for (uint8_t p : n)
            if (p) return false;
    return true;
}

// Memory range a driver may access; size is the validated extent from vram.
struct Mem {
    uint64_t vram = 0;
    uint64_t size = 0;
};

// Linear surfaces: mem starts at the level/layer, pitch in bytes. A texture in a driver layout
// (FbDev::pipe_tex_size) has pitch 0: mem is the whole texture and the other fields locate the level.
// Depth words in a driver's own encoding, which the software pipe tests and writes in place (FbDev::cpu_tex_view of a
// driver_zs target): floating depth with a short mantissa, packed stencil
struct DepthCodec {
    uint32_t (*enc)(float z) = nullptr;    // the depth bits of a window depth in [0, 1], rounded as the hardware does
    float (*dec)(uint32_t bits) = nullptr; // the window depth of stored depth bits
    uint32_t mask = 0;                     // the depth bits of a 32-bit word
    uint32_t s_shift = 0, s_bits = 0;      // the stencil bits of the word, none for 0
    bool ordered = true;                   // depth bits compare as unsigned integers, else as dec() values
};

struct Surface {
    Mem mem;
    uint32_t width = 0, height = 0, pitch = 0;
    PipeFmt fmt = PipeFmt::kNone;
    uint32_t tiling = 0; // a colour BO in the driver's layout (fb::ColorSurf): mem is the whole BO, pitch over all tiles
    uint32_t level = 0, layer = 0;
    abi::PipeTexTarget target = abi::PipeTexTarget::k2D;
    uint32_t tex_width = 0, tex_height = 0, depth = 1, levels = 1; // driver layout only
    uint32_t use = 0; // driver layout only: Texture::use, from which the driver may have chosen the layout
    bool driver_zs = false; // depth/stencil in the driver's layout (FbDev::pipe_zs_size): mem is the whole BO
    uint32_t samples = 1;
    uint64_t sample_stride = 0; // linear: bytes from one sample's plane to the next
    uint32_t layers = 1;        // render targets: above 1, the geometry shader selects one from layer on
    uint64_t layer_stride = 0;  // linear: bytes from one of these to the next
    const DepthCodec* codec = nullptr; // software pipe: linear depth words of a driver's encoding
    PipeFmt storage_fmt = PipeFmt::kNone; // fmt views the texture in another format: the format it was created with
    // software pipe: the CPU's view of one tile of the target, pitch maybe below a row; the scissor keeps all accesses in it
    bool tile_view = false;
    bool valid() const { return fmt != PipeFmt::kNone; }
};
// One sample of a linear surface as a surface of its own
inline Surface sample_plane(Surface s, uint32_t i) {
    if (s.samples > 1) s.mem = {s.mem.vram + i * s.sample_stride, s.layer_stride * (s.layers - 1) + s.sample_stride}, s.samples = 1;
    return s;
}

// Texture::storage_target of textures sampled as the target they were created with
constexpr abi::PipeTexTarget kSameTarget = static_cast<abi::PipeTexTarget>(~0u);

// Texture as allocated by gpu-srv: levels laid out by the driver's tex_layout() (or linear tightly packed).
struct Texture {
    Mem mem;
    PipeFmt fmt = PipeFmt::kNone;
    abi::PipeTexTarget target = abi::PipeTexTarget::k2D;
    uint32_t width = 0, height = 0, depth = 1, levels = 1, samples = 1;
    uint8_t swizzle[4] = {abi::kPipeSwzR, abi::kPipeSwzG, abi::kPipeSwzB, abi::kPipeSwzA};
    uint32_t base_level = 0, max_level = 1000;
    uint32_t serial = 0; // changes when the texture object is re-created
    bool driver_layout = false; // placed by the driver (FbDev::pipe_tex_size), not in the linear layout
    bool driver_zs = false;     // single-level depth in the driver's depth/stencil layout (FbDev::pipe_zs_size)
    bool stencil = false;       // kS8Uint view: the stencil of fmt (a packed depth/stencil format) as uint in R
    uint32_t pitch = 0;  // row pitch of a single-level linear k2D texture, 0 = tight (FbDev::pipe_tex_linear)
    uint32_t row_align = 0; // linear layout: rows of every level padded to a multiple of this (FbDev::pipe_tex_row_align)
    uint32_t tiling = 0; // as Surface::tiling
    // View: target above is the sampled one; layers [first_layer, first_layer + layers) of the depth stored ones
    // (0 = all), never for 3D.
    uint32_t first_layer = 0, layers = 0;
    uint32_t use = 0; // abi::kTexUse* of the storage as the client foresaw it: a layout hint (0: not known)
    PipeFmt storage_fmt = PipeFmt::kNone; // fmt views the texture in another format: the format it was created with
    abi::PipeTexTarget storage_target = kSameTarget; // a view of another target: the target it was created with
    uint64_t content_version = 0; // private, read-only host texture. Zero requires checking the source bytes.
};

// The target a texture was created with, whose layout its levels have (target is the sampled one of a view)
inline abi::PipeTexTarget stored_target(const Texture& t) { return t.storage_target == kSameTarget ? t.target : t.storage_target; }

inline uint32_t view_layers(const Texture& t) {
    return t.target == abi::PipeTexTarget::k3D ? t.depth : t.layers ? t.layers : t.depth - t.first_layer;
}

struct Sampler {
    abi::PipeWrap wrap[3] = {abi::PipeWrap::kRepeat, abi::PipeWrap::kRepeat, abi::PipeWrap::kRepeat};
    abi::PipeFilter min = abi::PipeFilter::kNearest, mag = abi::PipeFilter::kLinear;
    abi::PipeMipFilter mip = abi::PipeMipFilter::kLinear;
    float lod_bias = 0.0f, min_lod = -1000.0f, max_lod = 1000.0f;
    float max_lod_bias = kMaxLodBias; // the sampler's and the shader's bias together are clamped to +-this
    uint32_t max_aniso = 1;
    uint32_t compare = abi::kPipeNone; // PipeCompare for shadow samplers
    float border[4] = {}; // the bits of integers for integer formats and stencil, so any value
    bool unnormalized = false; // abi::kPipeSamplerUnnormalized
    bool cube_faces = false;   // abi::kPipeSamplerCubeFaces
};

// A level of a texture in a driver layout as the CPU reads it in place, the texels the hardware samples
// (FbDev::cpu_tex_view). Offsets are in the addressing of the texture's Mem.
struct TexelView {
    uint64_t off = 0;   // texel (0, 0) of layer or slice 0
    uint64_t slice = 0; // bytes between layers or 3D slices
    uint32_t pitch = 0; // bytes between rows of texels, 0: texels come from texel()
    uint32_t width = 0, height = 0; // of the level
    PipeFmt fmt = PipeFmt::kNone;   // as stored, the same for all levels
    // Texel (x, y) of layer or slice z as RGBA floats, for layouts without rows; ctx is the driver's
    void (*texel)(const TexelView& v, uint32_t x, uint32_t y, uint32_t z, float out[4]) = nullptr;
    const void* ctx = nullptr;
    const DepthCodec* codec = nullptr; // a depth target: rows of 32-bit words in this encoding
    uint32_t depth = 1;                // of the level, for texel() of layouts that interleave its slices
};

struct TexBinding {
    Texture tex;
    Sampler samp;
    const TexelView* views = nullptr; // software pipe: one per level of a driver-layout texture
    bool bound() const { return tex.fmt != PipeFmt::kNone; }
};

// Sampler of the gather unit shader::lower_gather_lodq() samples the footprint texels of s with
inline Sampler gather_sampler(const Sampler& s) {
    Sampler g = s;
    g.min = g.mag = abi::PipeFilter::kNearest, g.mip = abi::PipeMipFilter::kNone, g.max_aniso = 1;
    return g;
}

// Seamless cube unit of shader::lower_gather_lodq(): the faces of the cube map as 2D array layers, fetched by
// texel; shadow cube maps give the depth without the swizzle, which lodq_params() carries
inline Texture seam_texture(const Texture& t, bool shadow) {
    Texture g = t;
    g.target = abi::PipeTexTarget::k2DArray, g.layers = 6;
    for (uint8_t k = 0; shadow && k < 4; ++k) g.swizzle[k] = k;
    return g;
}
inline Sampler seam_sampler(const Sampler& s) {
    Sampler g = s;
    g.min = g.mag = abi::PipeFilter::kNearest, g.mip = abi::PipeMipFilter::kNearest, g.max_aniso = 1;
    g.compare = abi::kPipeNone, g.cube_faces = true;
    return g;
}

inline bool compare_fn(uint32_t func, int ord) { // ord: ref < texel -1, == 0, > 1
    switch (static_cast<abi::PipeCompare>(func)) {
    case abi::PipeCompare::kNever: return false;
    case abi::PipeCompare::kLess: return ord < 0;
    case abi::PipeCompare::kEqual: return ord == 0;
    case abi::PipeCompare::kLessEqual: return ord <= 0;
    case abi::PipeCompare::kGreater: return ord > 0;
    case abi::PipeCompare::kNotEqual: return ord != 0;
    case abi::PipeCompare::kGreaterEqual: return ord >= 0;
    default: return true;
    }
}

// Parameters of a binding for shader::lower_gather_lodq() (20 floats, shader::kLodqVec4sPerUnit vec4s):
// (mipmap mode, bias, min lod, max lod), (last level relative to the base, seamless, magnification linear,
// minification linear), the shadow compare (ref < texel, ref == texel, ref > texel, ref clamp) and the swizzle
// of (r, 0, 0, 1) as r A + B. Rectangles and unnormalized samplers have no mipmaps. emulate_seamless: the
// shader filters cube maps seamlessly unless the sampler keeps faces apart (backends without the filtering).
inline void lodq_params(const TexBinding& b, float* v, bool emulate_seamless = false) {
    const Texture& t = b.tex;
    const bool flat = t.target == abi::PipeTexTarget::kRect || b.samp.unnormalized;
    const uint32_t top = t.levels ? t.levels - 1 : 0, last = t.max_level < top ? t.max_level : top;
    const FmtInfo& fi = fmt_info(t.fmt);
    const bool lmag = b.samp.mag == abi::PipeFilter::kLinear, lmin = b.samp.min == abi::PipeFilter::kLinear;
    v[0] = flat ? 0.0f : static_cast<float>(static_cast<uint32_t>(b.samp.mip));
    v[1] = b.samp.lod_bias, v[2] = b.samp.min_lod, v[3] = b.samp.max_lod;
    v[4] = last > t.base_level ? static_cast<float>(last - t.base_level) : 0.0f;
    v[5] = emulate_seamless && t.target == abi::PipeTexTarget::kCube && !b.samp.cube_faces && (lmag || lmin) &&
                   fi.kind != kUint && fi.kind != kSint ? 1.0f : 0.0f;
    v[6] = lmag ? 1.0f : 0.0f, v[7] = lmin ? 1.0f : 0.0f;
    for (int k = 0; k < 3; ++k) v[8 + k] = compare_fn(b.samp.compare, k - 1) ? 1.0f : 0.0f;
    v[11] = fi.kind == kDepth && t.fmt != PipeFmt::kZ32Float && t.fmt != PipeFmt::kZ32FloatS8X24Uint ? 1.0f : 0.0f;
    for (int k = 0; k < 4; ++k) {
        const uint8_t sel = t.swizzle[k];
        v[12 + k] = sel == abi::kPipeSwzR ? 1.0f : 0.0f;
        v[16 + k] = sel == abi::kPipeSwzA || sel == abi::kPipeSwz1 ? 1.0f : 0.0f;
    }
}

// Storage image (kPipeSetImage): tex.fmt is the access format, layers [first_layer, first_layer + layers) of level
struct Image {
    Texture tex;
    uint32_t level = 0;
    bool slice = false; // slice tex.first_layer of a 3D texture as a 2D image
    bool bound() const { return tex.fmt != PipeFmt::kNone; }
};

// Constant data: inline CPU bytes (GL uniforms, push constants) or a GPU buffer range (UBO).
struct CBuf {
    const uint8_t* cpu = nullptr;
    Mem mem;
    uint32_t bytes = 0;
};

struct Blend {
    bool enable = false;
    abi::PipeBlendFactor src_rgb = abi::PipeBlendFactor::kOne, dst_rgb = abi::PipeBlendFactor::kZero;
    abi::PipeBlendEq eq_rgb = abi::PipeBlendEq::kAdd;
    abi::PipeBlendFactor src_a = abi::PipeBlendFactor::kOne, dst_a = abi::PipeBlendFactor::kZero;
    abi::PipeBlendEq eq_a = abi::PipeBlendEq::kAdd;
    uint8_t color_mask = 0xf;
    bool logic = false; // kPipeSetLogicOp, the same for every target
    abi::PipeLogicOp logic_op = abi::PipeLogicOp::kCopy;
    bool dual_source() const { // reads the second fragment colour
        constexpr auto kFirst = abi::PipeBlendFactor::kSrc1Color;
        return enable && (src_rgb >= kFirst || dst_rgb >= kFirst || src_a >= kFirst || dst_a >= kFirst);
    }
};

struct Stencil {
    abi::PipeCompare func = abi::PipeCompare::kAlways;
    abi::PipeStencilOp fail = abi::PipeStencilOp::kKeep, zfail = abi::PipeStencilOp::kKeep,
                       zpass = abi::PipeStencilOp::kKeep;
    uint8_t ref = 0, mask = 0xff, writemask = 0xff;
};

struct DepthStencil {
    bool depth_test = false, depth_write = false, stencil = false, bounds = false;
    abi::PipeCompare depth_func = abi::PipeCompare::kLess;
    float zmin = 0.0f, zmax = 1.0f; // kPipeDsDepthBounds
    Stencil front, back;
};

struct Raster {
    uint32_t flags = abi::kPipeRsFrontCcw; // kPipeRs*
    abi::PipeCull cull = abi::PipeCull::kNone;
    abi::PipePolyMode poly_front = abi::PipePolyMode::kFill, poly_back = abi::PipePolyMode::kFill;
    float offset_factor = 0.0f, offset_units = 0.0f, offset_clamp = 0.0f;
    float point_size = 1.0f, line_width = 1.0f;
    uint32_t clip_mask = 0; // enabled clip distances
    uint32_t coord_row = abi::kPipeNone; // target row FragCoord.y counts from, kPipeNone: the edge
    uint16_t line_factor = 1, line_pattern = 0xffff; // kPipeSetStipple
    uint32_t subpixel_bits = 0; // software pipe: polygon, line and point vertices on a card's grid of 2^-bits pixel (1 - 7), 0: 1/256
    // software pipe, 1: vertices truncated (toward -inf) onto that grid instead of rounded to the nearest point, a
    // card's convention; a rig-only knob, libGL, libvk and gpu-srv never set it (docs/sw-pipe.md)
    uint32_t snap_floor = 0;
    // software pipe, 1: aliased line inputs and depth by the major axis coordinate, a card's convention instead of
    // GL 4.6 equation 14.5; a rig-only knob, libGL, libvk and gpu-srv never set it (docs/sw-pipe.md)
    uint32_t line_major = 0;
    // software pipe, 1: aliased lines with both ends 1/256 pixel back along the major axis and the top-left rule on
    // every edge, the convention of drivers drawing them as triangles of a top-left rasterizer; a rig-only knob
    uint32_t line_back = 0;
    uint32_t poly_stipple[32] = {};
};

// FragCoord.y = scale * row + offset on a target of h rows
struct CoordRows {
    float scale, offset;
};
inline CoordRows coord_rows(uint32_t flags, uint32_t coord_row, uint32_t h) {
    const bool up = flags & abi::kPipeRsFragCoordLowerLeft;
    const float at = static_cast<float>(coord_row != abi::kPipeNone ? coord_row : up ? h : 0u);
    return up ? CoordRows{-1.0f, at} : CoordRows{1.0f, -at};
}

// kPipeSetSamples
struct Multisample {
    uint32_t mask = ~0u;
    bool alpha_to_coverage = false, alpha_to_one = false;
    float min_shading = 0; // samples of a pixel shaded by invocations of their own, a fraction
    bool per_sample(uint32_t samples) const { return min_shading * static_cast<float>(samples) > 1.0f; }
};

// Framebuffer coordinates: origin top-left, y down. xw = x + (xn + 1) w / 2, yw = y + (yn + 1) h / 2
// (negative h flips), zw = znear + zn (zfar - znear) with half-z clip, else (zn + 1) / 2 scaled.
struct Viewport {
    float x = 0, y = 0, w = 0, h = 0, znear = 0, zfar = 1;
};

struct Rect {
    uint32_t x = 0, y = 0, w = 0, h = 0;
};

// Viewport and scissor of one viewport index
struct View {
    Viewport vp;
    bool scissor_en = false;
    Rect scissor;
};

// glBlitFramebuffer in surface coordinates: [x0, x1) x [y0, y1) edges, a reversed pair mirrors that axis.
// Destination pixels inside clip (within the destination surface) whose nearest source texel lies outside
// the source surface are not written. Depth and stencil copy the selected aspects with nearest filtering.
struct Blit {
    int32_t dst[4] = {}, src[4] = {}; // x0, y0, x1, y1
    Rect clip;
    Rect cut; // software, w 0: all of clip; else only the pixels of clip within cut are written, sampled as for all of it
    uint32_t mask = abi::kPipeBlitColor;
    abi::PipeFilter filter = abi::PipeFilter::kNearest;
    // Linear filter between 3D slices: the colour of slice src1, the one after the source, weighted zw in (0, 1); drivers
    // that do not filter in z are given the nearer slice instead
    const Surface* src1 = nullptr;
    float zw = 0;
};
inline bool unscaled(const Blit& b) {
    const int64_t w = int64_t{b.dst[2]} - b.dst[0], h = int64_t{b.dst[3]} - b.dst[1];
    const int64_t sw = int64_t{b.src[2]} - b.src[0], sh = int64_t{b.src[3]} - b.src[1];
    return (w == sw || w == -sw) && (h == sh || h == -sh);
}
// One axis of a blit (0: x, 1: y): the pixels [p0, p1) inside the clip whose centres lie in the source, and the source
// coordinates at both ends of them
struct BlitSpan {
    uint32_t p0 = 0, p1 = 0;
    float s0 = 0, s1 = 0;
    bool empty() const { return p0 >= p1; }
};
BlitSpan blit_span(const Blit& b, uint32_t axis, uint32_t dst_size, uint32_t src_size);

// Unfiltered samples of one axis in integers, so that no clip changes a texel: pixel p of a span that blit_span() gives
// reads texel first + (|p - origin| * step + rest) / div, in 32 bits; exact for destinations up to 64K pixels
struct BlitSteps {
    int32_t origin = 0, first = 0;
    uint32_t step = 0, rest = 0, div = 1;
};
BlitSteps blit_steps(const Blit& b, uint32_t axis, uint32_t p0, uint32_t p1, uint32_t src_size);

struct VertexBuffer {
    Mem mem; // starts at the bound offset
    uint32_t stride = 0, divisor = 0;
    uint64_t version = 0; // private BO contents, zero when an external writer is possible
};

struct Attrib {
    uint8_t location = 0, slot = 0;
    PipeFmt fmt = PipeFmt::kNone;
    uint32_t offset = 0;
};

// Polygon edge flags (kPipeSetEdgeFlags): byte at mem + vertex id * stride
struct EdgeFlags {
    Mem mem;
    uint32_t stride = 0;
    bool on = false;
};

// Stream output (kPipeSetStreamOut): draws write from the start of every mem while whole primitives fit in all
struct StreamBuffer {
    Mem mem;
    uint32_t stride = 0;
    uint32_t stream = 0; // the vertex stream written to it
};
struct StreamDecl {
    shader::Sem sem;
    uint8_t index, first, count, buffer;
    uint16_t offset; // bytes in the vertex of the buffer
    uint8_t stream = 0;
};
struct StreamOut {
    StreamBuffer buf[abi::kPipeMaxStreamBuffers];
    uint32_t nbuf = 0, ndecl = 0; // nbuf 0: off
    const StreamDecl* decl = nullptr;
    bool append = false;   // continue where the previous draw ended: drivers keep the position,
    uint32_t vertices[shader::kMaxVertexStreams] = {}; // the software pipe starts after these
};

struct IndexBuffer {
    Mem mem;
    uint32_t index_bytes = 0; // 0 = unbound
    bool restart = false;
    uint32_t restart_index = 0xffffffffu; // equal to the fetched index, not reduced to index_bytes: one larger never restarts
    uint64_t version = 0; // as for VertexBuffer
    // Restart on and an index of index_bytes can equal restart_index: hardware comparing in the index width is off otherwise
    bool restart_fits() const { return restart && (index_bytes >= 4 || restart_index >> (8 * index_bytes) == 0); }
};

// Driver-compiled shader, created by FbDev::pipe_shader_create from a validated module.
struct Shader;
// Driver query object (FbDev::pipe_query_create).
struct Query;

constexpr uint32_t kDirtyTargets = 1u << 0, kDirtyViewport = 1u << 1, kDirtyBlend = 1u << 2, kDirtyDs = 1u << 3,
                   kDirtyRaster = 1u << 4, kDirtyShaders = 1u << 5, kDirtyVertex = 1u << 6, kDirtyCbufs = 1u << 7,
                   kDirtyTextures = 1u << 8, kDirtyCompute = 1u << 9, kDirtyFixed = 1u << 10, kDirtyMatrix = 1u << 11,
                   kDirtyAll = 0xfff;

struct State {
    uint32_t dirty = kDirtyAll;
    uint32_t gen_synced = 0;
    uint32_t gen_fixed = 0, gen_matrix = 0, gen_vertex = 0, gen_vp = 0, gen_render = 0;
    void sync_gens() {
        const uint32_t d = dirty & ~gen_synced;
        if (!d) return;
        auto bump = [](uint32_t& g) { if (!++g) ++g; };
        if (d & (kDirtyFixed | kDirtyRaster | kDirtyTextures)) bump(gen_fixed);
        if (d & (kDirtyMatrix | kDirtyFixed)) bump(gen_matrix);
        if (d & (kDirtyVertex | kDirtyFixed | kDirtyTextures)) bump(gen_vertex);
        if (d & (kDirtyViewport | kDirtyTargets | kDirtyRaster | kDirtyFixed)) bump(gen_vp);
        if (d & (kDirtyTargets | kDirtyViewport | kDirtyBlend | kDirtyDs | kDirtyRaster | kDirtyTextures | kDirtyFixed)) bump(gen_render);
        gen_synced |= d;
    }
    void clear_dirty() { dirty = 0, gen_synced = 0; }
    Surface color[kMaxTargets];
    uint32_t ncolor = 0;
    Surface zs;
    Surface stencil; // only if not in zs, see stencil_target()
    uint32_t empty_samples = 1; // samples of draws without any valid target
    Viewport vp; // viewport index 0
    bool scissor_en = false;
    Rect scissor;
    uint32_t views = 1; // viewport indices in use, those from 1 on in more_views
    View more_views[abi::kPipeMaxViewports - 1];
    Blend blend[kMaxTargets];
    float blend_color[4] = {};
    DepthStencil ds;
    Raster rs;
    Multisample ms;
    Shader* vs = nullptr;
    Shader* fs = nullptr;
    const shader::Module* vs_ir = nullptr; // for drivers or the fallback that need the IR at draw time
    const shader::Module* fs_ir = nullptr;
    // Optional driver program alongside the software fragment shader.
    // Only the raster hook consumes it. Fallback still sees fs unchanged.
    Shader* raster_fs = nullptr;
    Shader* gs = nullptr; // optional; constants and textures are stage kStageGs of cb / tex
    const shader::Module* gs_ir = nullptr;
    // Both or none: gpu-srv makes the control shader of draws without one (shader::passthrough_control)
    Shader *tcs = nullptr, *tes = nullptr;
    const shader::Module *tcs_ir = nullptr, *tes_ir = nullptr;
    uint32_t patch_vertices = 3; // of PipePrim::kPatches
    float tess_levels[8] = {1, 1, 1, 1, 1, 1}; // defaults, outer and inner: constant buffer 0 of that control shader
    const Fixed* ff = nullptr; // PipeLevel::kFixed: takes the place of the shaders
    EdgeFlags edge;
    VertexBuffer vb[kMaxVertexBuffers];
    Attrib attrib[kMaxAttribs];
    uint32_t nattrib = 0;
    uint32_t attrib_value[kMaxAttribs][4] = {}; // locations without a bound attribute read these
    IndexBuffer ib;
    CBuf cb[kStages][kMaxCbufs];
    TexBinding tex[kStages][kMaxUnits];
    StreamOut so;
    bool count_samples = false; // the draw adds its passing samples to the open kSamplesPassed query
    bool count_prims = false;   // a primitive query is open
    bool count_stats = false;   // a statistics query of draws is open
    // Compute: the shader and its storage bindings; constants and textures are stage 2 of cb / tex
    Shader* cs = nullptr;
    const shader::Module* cs_ir = nullptr;
    Mem sbuf[kMaxStorageBufs]; // size 0 = unbound
    Image img[kMaxImages];
    // Graphics stages (the compute row is unused): storage buffers by IR binding and images by unit, those the
    // bound shaders declare; size 0 = unbound
    Mem gfx_sbuf[kStages][kMaxGfxStorageBufs];
    Image gfx_img[kStages][kMaxGfxImages];
    bool gfx_stores = false; // a bound shader declares one of them for writing
};

// Workgroup counts, or (indirect.size >= 12) three u32 counts in memory written by earlier commands; counts above
// kMaxGroups (Vulkan maxComputeWorkGroupCount) are undefined behaviour of the client, but must not hang the GPU
constexpr uint32_t kMaxGroups = 65535;
struct Dispatch {
    uint32_t groups[3] = {1, 1, 1};
    Mem indirect;
};

inline View view(const State& st, uint32_t i) { return i ? st.more_views[i - 1] : View{st.vp, st.scissor_en, st.scissor}; }

// Samples per pixel of the bound targets
inline const Surface& stencil_target(const State& st) { return st.stencil.valid() ? st.stencil : st.zs; }
inline uint32_t target_samples(const State& st) {
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (st.color[i].valid()) return st.color[i].samples;
    return st.zs.valid() ? st.zs.samples : st.empty_samples;
}

struct Draw {
    abi::PipePrim prim = abi::PipePrim::kTriangles;
    bool indexed = false;
    uint32_t first = 0, count = 0, instances = 1, base_instance = 0;
    int32_t base_vertex = 0;
    uint32_t min_index = 0, max_index = 0xffffffffu; // indexed: index values used, as glDrawRangeElements
    bool supported = false; // FbDev::pipe_draw_supported accepted this draw with the same, unchanged state just before
};

// Primitives after the last vertex stage, and those written to the stream buffers, of every vertex stream
struct PrimCount {
    struct {
        uint64_t generated = 0, written = 0;
        uint32_t vertices = 0; // written
    } stream[shader::kMaxVertexStreams];
    uint64_t stats[abi::kPipeQueryStats] = {}; // by PipeQueryType from kPipeQueryStatFirst
    uint64_t& stat(abi::PipeQueryType t) { return stats[static_cast<uint32_t>(t) - abi::kPipeQueryStatFirst]; }
};

struct Clear {
    uint32_t mask = 0; // abi::kPipeClear*
    float color[4] = {};
    uint32_t color_bits[4] = {}; // the colour words as sent: values of integer targets
    float depth = 1.0f;
    uint8_t stencil = 0;
};

// Validated linear storage image view. The offset is relative to tex.mem.
struct LinearImage {
    PipeFmt fmt = PipeFmt::kNone;
    uint32_t w = 0, h = 0, d = 0, pitch = 0;
    uint64_t offset = 0, slice = 0;
    bool operator==(const LinearImage&) const = default;
};
bool linear_image(const Image& im, LinearImage& view);

// Byte size of mip level `l` for a width x height texture of format f (one layer).
uint64_t level_bytes(PipeFmt f, uint32_t width, uint32_t height, uint32_t l);
// Linear layout of t with Texture::row_align: one layer of level l, and the bytes from a row (of blocks) to the next,
// Texture::pitch included
uint64_t linear_level_bytes(const Texture& t, uint32_t l);
uint32_t linear_pitch(const Texture& t, uint32_t l);
// Texture::pitch applies: a single-level k2D texture, whose level then spans pitch * (rows - 1) + row bytes
inline bool custom_pitch(const Texture& t) { return t.pitch && t.levels <= 1 && t.target == abi::PipeTexTarget::k2D; }
// Linear layout, rows padded to Texture::row_align (linear_size: tight): offset of (level, layer) and total size;
// depth = layers or 3D depth. Every sample of a layer has a plane of its own.
uint64_t linear_offset(const Texture& t, uint32_t level, uint32_t layer);
uint64_t linear_size(PipeFmt f, abi::PipeTexTarget target, uint32_t w, uint32_t h, uint32_t depth, uint32_t levels,
                     uint32_t samples = 1);

} // namespace gpu::pipe
