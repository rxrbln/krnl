// Apple AGX draw encoder: pipe state to programs, descriptors, USC, PPP and VDM words in GPU memory
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/apple-agx/encode.h"

#include "common/mem.h"
#include "core/shader/fmath.h"
#include "core/util/line_vs.h"
#include "core/util/prim_aa.h"
#include "core/util/sw_fmt.h"
#include "drivers/apple-agx/format.h"
#include "drivers/apple-agx/isa.h"

namespace fb::apple_agx::enc {

namespace sh = gpu::shader;
namespace pp = gpu::pipe;
using abi::PipeFmt;

struct Variant {
    Variant* next = nullptr;
    Key key;
    bool compiled = false; // compile() ran; prog.error set when it failed
    Program prog;
    uint64_t code = 0;     // GPU address of the uploaded code
};

namespace {

constexpr uint32_t kCodeAlign = 0x80; // agx_compile.c:33
constexpr uint32_t kUscAlign = 64;    // pipeline words (agx_state.c:2888)
constexpr uint32_t kDescAlign = 64;   // texture and sampler descriptors (agx_state.c:3138, 3187)
constexpr uint32_t kPbeAlign = 256;   // agx_state.c:3143
constexpr uint32_t kCfAlign = 16;     // agx_state.c:3450
constexpr uint32_t kDataAlign = 64;   // PPP updates, uniforms, control stream
constexpr uint32_t kStageVs = 0;
constexpr uint32_t kUserSlotBase = 2;   // CF binding slots: 0 W, 1 Z, then the user varyings (agx_nir_lower_uvs.c:320)
constexpr uint32_t kVsUserFirst = 4;    // vertex output slots: position 0..3, then the user varyings
constexpr uint32_t kEotOffsetReg = 1;   // 32-bit register with the tile buffer offset in the end-of-tile program
constexpr uint32_t kEotLayerReg = 2;    // its layer coordinate halves in layered passes

bool fail(const char** why, const char* msg) {
    if (why) *why = msg;
    return false;
}
uint64_t align_up(uint64_t v, uint64_t a) { return (v + a - 1) & ~(a - 1); }
uint32_t rd32(const uint8_t* p) { return p[0] | p[1] << 8 | p[2] << 16 | static_cast<uint32_t>(p[3]) << 24; }
uint32_t rd16(const uint8_t* p) { return p[0] | p[1] << 8; }
void wr32(uint8_t* p, uint32_t v) {
    for (int i = 0; i < 4; ++i) p[i] = static_cast<uint8_t>(v >> (8 * i));
}

bool upload(const Gpu& g, const void* data, size_t bytes, uint32_t align, bool usc, uint64_t& va) {
    uint8_t* cpu = nullptr;
    if (!g.alloc(g.ctx, bytes ? bytes : 4, align, usc, va, cpu)) return false;
    if (bytes) __builtin_memcpy(cpu, data, bytes);
    return true;
}

bool user_varying(sh::Sem s) {
    return s == sh::Sem::kGeneric || s == sh::Sem::kColor || s == sh::Sem::kBackColor || s == sh::Sem::kTexCoord ||
           s == sh::Sem::kFog || s == sh::Sem::kCullDist;
}
bool colour_sem(sh::Sem s) { return s == sh::Sem::kColor || s == sh::Sem::kBackColor; }

bool same_attrib(const VertexAttrib& a, const VertexAttrib& b) {
    return a.used == b.used && a.fmt == b.fmt && a.comps == b.comps && a.conv == b.conv && a.alpha_int == b.alpha_int &&
           a.stride == b.stride && a.divisor == b.divisor;
}
bool same_blend(const pp::Blend& a, const pp::Blend& b) {
    return a.enable == b.enable && a.src_rgb == b.src_rgb && a.dst_rgb == b.dst_rgb && a.eq_rgb == b.eq_rgb &&
           a.src_a == b.src_a && a.dst_a == b.dst_a && a.eq_a == b.eq_a && a.color_mask == b.color_mask &&
           a.logic == b.logic && a.logic_op == b.logic_op;
}
bool same_rt(const RenderTarget& a, const RenderTarget& b) {
    return a.used == b.used && a.fmt == b.fmt && a.offset == b.offset && a.comps == b.comps && a.kind == b.kind &&
           __builtin_memcmp(a.bits, b.bits, sizeof(a.bits)) == 0 && same_blend(a.blend, b.blend);
}
bool same_so(const SoKey& v, const SoKey& k) {
    if (v.vpp != k.vpp || v.prim != k.prim || v.flat_first != k.flat_first || v.index_bytes != k.index_bytes ||
        v.run_steps != k.run_steps || v.nbuf != k.nbuf || v.decls.size() != k.decls.size())
        return false;
    for (size_t i = 0; i < k.decls.size(); ++i) {
        const SoDecl &a = v.decls[i], &b = k.decls[i];
        if (a.sem != b.sem || a.index != b.index || a.first != b.first || a.count != b.count || a.buffer != b.buffer ||
            a.offset != b.offset)
            return false;
    }
    return true;
}
bool same_key(const Key& v, const Key& k) {
    if (v.clip_z_minus_one != k.clip_z_minus_one || v.flat_colors != k.flat_colors || v.points != k.points ||
        v.layered != k.layered ||
        v.lod_bias != k.lod_bias || v.clip_planes != k.clip_planes || v.cull_mask != k.cull_mask ||
        v.alpha_to_coverage != k.alpha_to_coverage || v.alpha_to_one != k.alpha_to_one || v.samples != k.samples ||
        v.sample_mask != k.sample_mask || v.depth_never != k.depth_never || v.img_slice != k.img_slice ||
        v.two_side != k.two_side || v.clamp_color != k.clamp_color || v.poly_stipple != k.poly_stipple ||
        v.point_smooth != k.point_smooth || v.line_vs != k.line_vs || v.line_flags != k.line_flags ||
        v.line_fs != k.line_fs || v.line_flat != k.line_flat || v.link.size() != k.link.size() || !same_so(v.so, k.so))
        return false;
    for (uint32_t i = 0; i < kMaxAttribs; ++i)
        if (!same_attrib(v.attribs[i], k.attribs[i])) return false;
    for (uint32_t i = 0; i < kMaxRenderTargets; ++i)
        if (!same_rt(v.rts[i], k.rts[i])) return false;
    for (size_t i = 0; i < k.link.size(); ++i)
        if (v.link[i].sem != k.link[i].sem || v.link[i].index != k.link[i].index || v.link[i].interp != k.link[i].interp)
            return false;
    return true;
}
bool copy_key(Key& d, const Key& k) {
    d = Key{};
    for (uint32_t i = 0; i < kMaxAttribs; ++i) d.attribs[i] = k.attribs[i];
    for (uint32_t i = 0; i < kMaxRenderTargets; ++i) d.rts[i] = k.rts[i];
    d.clip_z_minus_one = k.clip_z_minus_one, d.flat_colors = k.flat_colors, d.points = k.points, d.lod_bias = k.lod_bias;
    d.layered = k.layered;
    d.clip_planes = k.clip_planes, d.cull_mask = k.cull_mask, d.samples = k.samples, d.sample_mask = k.sample_mask;
    d.img_slice = k.img_slice, d.alpha_to_coverage = k.alpha_to_coverage, d.alpha_to_one = k.alpha_to_one;
    d.depth_never = k.depth_never, d.two_side = k.two_side, d.clamp_color = k.clamp_color;
    d.poly_stipple = k.poly_stipple, d.point_smooth = k.point_smooth;
    d.line_vs = k.line_vs, d.line_flags = k.line_flags, d.line_fs = k.line_fs, d.line_flat = k.line_flat;
    d.so.vpp = k.so.vpp, d.so.prim = k.so.prim, d.so.flat_first = k.so.flat_first, d.so.index_bytes = k.so.index_bytes;
    d.so.nbuf = k.so.nbuf, d.so.run_steps = k.so.run_steps;
    bool ok = true;
    for (const sh::Io& io : k.link) ok &= d.link.push(io);
    for (const SoDecl& sd : k.so.decls) ok &= d.so.decls.push(sd);
    return ok;
}

// The first constant buffer binding a module leaves free
uint16_t free_binding(const sh::Module& m) {
    uint16_t b = 0;
    for (const sh::ConstBuf& cb : m.cbufs)
        if (cb.binding >= b) b = static_cast<uint16_t>(cb.binding + 1);
    return b;
}
// Window positions of line_vs() on the grid of 1/256 pixel (UNVERIFIED: the rasterizer's subpixel bits)
constexpr uint32_t kLineSubpixelBits = 8;

// Compiled once per key; compile errors stay cached so that later draws decline at once
Variant* variant(const Gpu& g, Shader& s, const sh::Module& m, const Key& k, const char** why) {
    Variant* v = s.variants;
    while (v && !same_key(v->key, k)) v = v->next;
    if (!v) {
        v = usr::make<Variant>();
        if (!v) return fail(why, "out of memory"), nullptr;
        if (!copy_key(v->key, k)) {
            usr::destroy(v);
            return fail(why, "out of memory"), nullptr;
        }
        v->next = s.variants, s.variants = v;
    }
    if (!v->compiled) {
        v->compiled = true;
        sh::Module pm;
        const sh::Module* src = &m;
        if (k.point_smooth) {
            if (!gpu::core::util::point_aa_fs(m, pm)) v->prog.error = "smooth point fragment shader";
            src = &pm;
        }
        if (k.line_vs) {
            gpu::core::util::LineVs o;
            o.quad = k.line_vs == 6, o.halfz = k.line_flags & kLineHalfZ, o.zclip = k.line_flags & kLineZClip;
            o.first = k.line_flags & kLineFirst, o.flat = k.line_flat;
            o.subpixel_bits = kLineSubpixelBits, o.binding = free_binding(m);
            if (!gpu::core::util::line_vs(m, o, pm)) v->prog.error = "smooth or stippled line vertex shader";
            src = &pm;
        }
        if (k.line_fs) {
            uint16_t b = 0;
            if (!gpu::core::util::line_fs(m, k.line_fs & 1, k.line_fs & 2, pm, &b)) v->prog.error = "smooth or stippled line fragment shader";
            src = &pm;
        }
        if (!v->prog.error && !compile(*src, k, v->prog) && !v->prog.error) v->prog.error = "shader compile";
    }
    if (v->prog.error) return fail(why, v->prog.error), nullptr;
    if (!v->code) {
        uint8_t* cpu = nullptr;
        const uint64_t bytes = align_up(v->prog.code.size(), kCodeAlign);
        if (!g.code_alloc(g.ctx, bytes, v->code, cpu)) return v->code = 0, fail(why, "no shader memory"), nullptr;
        __builtin_memcpy(cpu, v->prog.code.data(), v->prog.code.size());
        __builtin_memset(cpu + v->prog.code.size(), 0, bytes - v->prog.code.size());
    }
    return v;
}

// Vertex fetch format: whole components of 1, 2 or 4 bytes, or the packed 10:10:10:2 format
bool attrib_fmt(PipeFmt f, VertexAttrib& a) {
    const pp::FmtInfo& fi = pp::fmt_info(f);
    if (fi.compressed || fi.bgra || fi.kind == pp::kDepth || !fi.comps) return false;
    a.used = true, a.comps = fi.comps, a.conv = AttribConv::kNone, a.alpha_int = false;
    if (f == PipeFmt::kR10G10B10A2Unorm) return a.fmt = isa::MemFmt::kRgb10a2, true;
    if (fi.bytes % fi.comps) return false;
    const uint32_t cb = fi.bytes / fi.comps;
    switch (fi.kind) {
    case pp::kFloat:
        if (cb != 2 && cb != 4) return false;
        a.fmt = cb == 2 ? isa::MemFmt::kF16 : isa::MemFmt::kI32;
        return true;
    case pp::kUnorm:
    case pp::kSnorm:
        if (cb != 1 && cb != 2) return false;
        a.fmt = fi.kind == pp::kUnorm ? (cb == 1 ? isa::MemFmt::kU8Norm : isa::MemFmt::kU16Norm)
                                      : (cb == 1 ? isa::MemFmt::kS8Norm : isa::MemFmt::kS16Norm);
        return true;
    case pp::kUint:
    case pp::kSint:
    case pp::kUscaled:
    case pp::kSscaled:
        if (cb != 1 && cb != 2 && cb != 4) return false;
        a.fmt = cb == 1 ? isa::MemFmt::kI8 : cb == 2 ? isa::MemFmt::kI16 : isa::MemFmt::kI32;
        a.conv = fi.kind == pp::kUint ? AttribConv::kNone : fi.kind == pp::kSint ? AttribConv::kSext
               : fi.kind == pp::kUscaled ? AttribConv::kU2F : AttribConv::kI2F;
        a.alpha_int = fi.kind == pp::kUint || fi.kind == pp::kSint;
        return true;
    default: return false;
    }
}

const pp::Attrib* find_attrib(const pp::State& st, uint32_t location) {
    for (uint32_t i = 0; i < st.nattrib && i < pp::kMaxAttribs; ++i)
        if (st.attrib[i].location == location && st.attrib[i].fmt != PipeFmt::kNone) return &st.attrib[i];
    return nullptr;
}

bool vs_key(const pp::State& st, const sh::Module& vs, Key& k, const char** why) {
    for (const sh::Io& io : vs.inputs) {
        if (io.sem != sh::Sem::kGeneric) continue;
        if (io.index >= kMaxAttribs) return fail(why, "attribute location");
        VertexAttrib& a = k.attribs[io.index];
        const pp::Attrib* at = find_attrib(st, io.index);
        if (!at) {
            a.used = true, a.fmt = isa::MemFmt::kI32, a.comps = 4, a.stride = 0, a.divisor = 0; // State::attrib_value
            continue;
        }
        if (at->slot >= pp::kMaxVertexBuffers || !attrib_fmt(at->fmt, a)) return fail(why, "vertex format");
        const pp::VertexBuffer& vb = st.vb[at->slot];
        const uint32_t item = isa::mem_fmt_item(a.fmt);
        if (vb.stride % item || (vb.mem.vram + at->offset) % item) return fail(why, "misaligned vertex attribute");
        a.stride = vb.stride, a.divisor = vb.divisor;
    }
    k.clip_z_minus_one = !(st.rs.flags & abi::kPipeRsClipHalfZ);
    return true;
}

// Varyings in vertex output order: smooth, flat, then linear ones, as the varying counts group them
// (agx_nir_lower_uvs.c:258-278)
// cull_mask: the cull flags (Key::cull_mask) follow the linear inputs
// two_side: kBackColor i follows kColor i (bit i)
bool fs_link(const sh::Module& fs, bool flat_colors, uint8_t cull_mask, uint8_t two_side, gpu::Vec<sh::Io>& link) {
    for (uint32_t cls = 0; cls < 3; ++cls) {
        for (const sh::Io& io : fs.inputs) {
            if (!user_varying(io.sem)) continue;
            const sh::Interp in = flat_colors && colour_sem(io.sem) ? sh::Interp::kFlat : io.interp;
            if (static_cast<uint32_t>(in) != cls) continue;
            sh::Io l;
            l.sem = io.sem, l.index = io.index, l.interp = in;
            if (!link.push(l)) return false;
            if (io.sem == sh::Sem::kColor && io.index < 8 && (two_side >> io.index & 1)) {
                l.sem = sh::Sem::kBackColor;
                if (!link.push(l)) return false;
            }
        }
        for (uint32_t gi = 0; cls == static_cast<uint32_t>(sh::Interp::kNoPerspective) && gi < 2; ++gi) {
            if (!(cull_mask >> (4 * gi) & 0xfu)) continue;
            sh::Io l;
            l.sem = sh::Sem::kCullDist, l.index = static_cast<uint8_t>(2 + gi), l.interp = sh::Interp::kNoPerspective;
            if (!link.push(l)) return false;
        }
    }
    return true;
}

uint8_t cull_mask(const sh::Module& vs) {
    uint8_t m = 0;
    for (const sh::Io& io : vs.outputs)
        if (io.sem == sh::Sem::kCullDist && io.index < 2) m |= static_cast<uint8_t>((io.mask & 0xfu) << (4 * io.index));
    return m;
}
uint32_t link_count(const gpu::Vec<sh::Io>& link, sh::Interp cls) {
    uint32_t n = 0;
    for (const sh::Io& l : link) n += l.interp == cls ? 4u : 0u;
    return n;
}

desc::SamplerStates sampler_states(uint32_t n, bool extended = false) {
    if (n && extended) return n <= 8 ? desc::SamplerStates::k8Extended : desc::SamplerStates::k16Extended;
    return !n ? desc::SamplerStates::kNone : n <= 4 ? desc::SamplerStates::k4Compact
         : n <= 8 ? desc::SamplerStates::k8Compact : n <= 12 ? desc::SamplerStates::k12Compact
                  : desc::SamplerStates::k16Compact;
}

bool tex_dim(abi::PipeTexTarget t, desc::TexDim& d) {
    using T = abi::PipeTexTarget;
    switch (t) {
    case T::k1D: d = desc::TexDim::k1D; return true;
    case T::k2D: case T::kRect: d = desc::TexDim::k2D; return true;
    case T::k3D: d = desc::TexDim::k3D; return true;
    case T::kCube: d = desc::TexDim::kCube; return true;
    case T::k1DArray: d = desc::TexDim::k1DArray; return true;
    case T::k2DArray: d = desc::TexDim::k2DArray; return true;
    case T::kCubeArray: d = desc::TexDim::kCubeArray; return true;
    case T::k2DMS: d = desc::TexDim::k2DMs; return true;
    case T::k2DMSArray: d = desc::TexDim::k2DArrayMs; return true;
    default: return false;
    }
}

uint32_t view_last_level(const pp::Texture& t) {
    const uint32_t top = t.levels ? t.levels - 1 : 0;
    return t.max_level < top ? t.max_level : top;
}

// Surfaces of textures in the driver layout carry no pitch (gpu::pipe::Surface), colour BOs set tiling
bool gpu_layout(const pp::Surface& s) { return s.tiling || (!s.pitch && s.tex_width); }

// Multisampled depth/stencil textures come in the driver layout of pipe_tex_size, not pipe_zs_size
bool zs_fmt(PipeFmt f) { return pp::fmt_info(f).kind == pp::kDepth || f == PipeFmt::kS8Uint; }
bool zs_driver_texture(const pp::Texture& t) { return t.driver_layout && zs_fmt(t.fmt); }
// Depth/stencil BOs, or layers of a level of a depth/stencil texture in the driver layout
bool zs_target(const pp::Surface& s) { return s.driver_zs || (gpu_layout(s) && zs_fmt(s.fmt)); }
bool zs_surface_layout(const pp::Surface& s, ZsLayout& l) {
    if (s.driver_zs) return zs_layout(s.fmt, s.width, s.height, l);
    return s.level < s.levels && s.layer < s.depth && zs_layout(s.fmt, s.tex_width, s.tex_height, l, s.samples, s.depth, s.levels);
}

// Layers of a layered framebuffer (GL 3.2 4.4.7): the fewest of its attachments, 1 if not layered
uint32_t target_layers(const pp::State& st) {
    uint32_t n = 0;
    auto at = [&](const pp::Surface& s) {
        if (s.valid()) n = !n || s.layers < n ? s.layers : n;
    };
    for (uint32_t i = 0; i < st.ncolor && i < kMaxRenderTargets; ++i) at(st.color[i]);
    at(st.zs), at(st.stencil);
    return n ? n : 1;
}

// Standard sample positions of the PPP multisample control, x | y << 4 per byte in 1/16 pixel (agx_state.c:3258)
uint32_t sample_positions_word(uint32_t samples) { return samples == 4 ? 0xeaa26e26u : samples == 2 ? 0x44ccu : 0x88u; }

// Format a view samples: the stencil of a depth/stencil format reads as S8 uint in R
abi::PipeFmt sampled_fmt(const pp::Texture& t) { return t.stencil ? abi::PipeFmt::kS8Uint : t.fmt; }

// Depth or stencil plane in the driver layout (zs_layout): R16 unorm, R32 float or R8 uint with the format's R001
// swizzle (formats.c ZS rows), GPU tiled as the render target uses it; BOs of pipe_zs_size hold one 2D level
bool zs_texture_desc(const Gpu& g, const pp::Texture& t, uint8_t out[desc::kTextureBytes], const char** why) {
    ZsLayout l;
    fmt::Info fi;
    const uint32_t ns = t.samples ? t.samples : 1;
    if (!(t.driver_zs ? zs_layout(t.fmt, t.width, t.height, l) : zs_tex_layout(t, l)) || !fmt::info(sampled_fmt(t), fi))
        return fail(why, "depth/stencil texture");
    if (t.stencil ? !l.stencil : !l.depth) return fail(why, "depth/stencil texture plane");
    const layout::Layout& pl = t.stencil ? l.s : l.z;
    desc::Texture d;
    using T = abi::PipeTexTarget;
    const bool ms = t.target == T::k2DMS || t.target == T::k2DMSArray;
    if (ms != (ns > 1) || t.target == T::k3D || !tex_dim(t.target, d.dim)) return fail(why, "depth/stencil texture target");
    const bool cube = t.target == T::kCube || t.target == T::kCubeArray;
    const uint32_t layers = pp::view_layers(t);
    if (uint64_t{t.first_layer} + layers > pl.d.depth || (cube && layers % 6)) return fail(why, "depth/stencil texture layers");
    if ((t.target == T::k2D || t.target == T::kRect || t.target == T::k2DMS) && layers != 1)
        return fail(why, "depth/stencil texture layers");
    d.layout = desc::Layout::kGpu, d.samples = ns;
    d.channels = fi.channels, d.type = fi.type;
    fmt::compose(fi, t.swizzle, d.swz);
    d.width = t.width, d.height = t.height;
    d.first_level = t.driver_zs ? 0 : t.base_level, d.last_level = t.driver_zs ? 0 : view_last_level(t);
    if (d.first_level > d.last_level) return fail(why, "texture levels");
    d.mipmapped = pl.levels > 1, d.depth = layers / (cube ? 6u : 1u);
    d.address = g.va(g.ctx, t.mem.vram) + (t.stencil ? l.s_offset : 0) + zs_plane_offset(pl, t.first_layer, 0);
    d.page_aligned_layers = pl.page_aligned_layers;
    if (!desc::pack_texture(d, out)) return fail(why, "texture descriptor");
    return true;
}

// Buffer texture: a linear 2D texture kTexBufWidth texels wide at the 16-byte aligned address below the first
// element; the shader adds the elements in between (kTexBuf) and keeps indices inside (agx_state.c:687-697, 749-750,
// hk_buffer_view.c:89-123)
uint32_t tex_buffer_tail(const Gpu& g, const pp::Texture& t) {
    return static_cast<uint32_t>(g.va(g.ctx, t.mem.vram) & 15) / pp::fmt_info(t.fmt).bytes;
}
bool buffer_texture_desc(const Gpu& g, const pp::Texture& t, const fmt::Info& fi, uint8_t out[desc::kTextureBytes], const char** why) {
    const uint32_t bytes = pp::fmt_info(t.fmt).bytes;
    const uint64_t va = g.va(g.ctx, t.mem.vram);
    if (fi.block_w != 1 || !bytes || (va & 15) % bytes || !t.width || t.width > kTexBufMax) return fail(why, "buffer texture");
    desc::Texture d;
    d.dim = desc::TexDim::k2D, d.layout = desc::Layout::kLinear;
    d.channels = fi.channels, d.type = fi.type, d.srgb = fi.srgb;
    d.srgb_2ch = fi.srgb && pp::fmt_info(t.fmt).comps == 2;
    fmt::compose(fi, t.swizzle, d.swz);
    const uint32_t n = tex_buffer_tail(g, t) + t.width;
    d.width = kTexBufWidth, d.height = (n + kTexBufWidth - 1) / kTexBufWidth;
    d.linear_stride = kTexBufWidth * bytes;
    d.address = va & ~uint64_t{15};
    if (!desc::pack_texture(d, out)) return fail(why, "texture descriptor");
    return true;
}

bool texture_desc(const Gpu& g, const pp::Texture& t, uint8_t out[desc::kTextureBytes], const char** why) {
    if (t.driver_zs || zs_driver_texture(t)) return zs_texture_desc(g, t, out, why);
    fmt::Info fi;
    if (t.stencil || !fmt::info(t.fmt, fi) || fi.depth || fi.stencil) return fail(why, "texture format");
    desc::Texture d;
    if (t.target == abi::PipeTexTarget::kBuffer) return buffer_texture_desc(g, t, fi, out, why);
    if (!tex_dim(t.target, d.dim)) return fail(why, "texture target");
    d.channels = fi.channels, d.type = fi.type, d.srgb = fi.srgb;
    d.srgb_2ch = fi.srgb && pp::fmt_info(t.fmt).comps == 2;
    fmt::compose(fi, t.swizzle, d.swz);
    d.width = t.width, d.height = t.height, d.samples = t.samples;
    const uint64_t base = g.va(g.ctx, t.mem.vram);
    if (t.driver_layout) {
        layout::Layout l;
        if (!tex_layout(t, l)) return fail(why, "texture layout");
        d.layout = desc::Layout::kGpu;
        d.first_level = t.base_level, d.last_level = view_last_level(t);
        if (d.first_level > d.last_level) return fail(why, "texture levels");
        d.mipmapped = l.levels > 1, d.page_aligned_layers = l.page_aligned_layers;
        d.address = base + uint64_t{t.first_layer} * l.layer_stride;
        const bool cube = t.target == abi::PipeTexTarget::kCube || t.target == abi::PipeTexTarget::kCubeArray;
        d.depth = t.target == abi::PipeTexTarget::k3D ? t.depth : pp::view_layers(t) / (cube ? 6u : 1u);
    } else {
        // Linear: one level of one layer (agx_state.c:731-745 keeps linear arrays for later)
        if (t.levels > 1 || pp::view_layers(t) > 1 || d.dim != desc::TexDim::k2D) return fail(why, "linear texture");
        d.layout = desc::Layout::kLinear;
        d.linear_stride = pp::linear_pitch(t, 0);
        d.address = base + pp::linear_offset(t, 0, t.first_layer);
    }
    if (!desc::pack_texture(d, out)) return fail(why, "texture descriptor");
    return true;
}

desc::Wrap wrap(abi::PipeWrap w) {
    switch (w) {
    case abi::PipeWrap::kRepeat: return desc::Wrap::kRepeat;
    case abi::PipeWrap::kMirroredRepeat: return desc::Wrap::kMirroredRepeat;
    case abi::PipeWrap::kClampToEdge: return desc::Wrap::kClampToEdge;
    case abi::PipeWrap::kClampToBorder: return desc::Wrap::kClampToBorder;
    case abi::PipeWrap::kMirrorClampToEdge: return desc::Wrap::kMirroredClampToEdge;
    case abi::PipeWrap::kClamp: return desc::Wrap::kClampGl;
    }
    return desc::Wrap::kRepeat;
}

// PipeCompare order is that of the ZS functions; the sampler compare functions differ (cmdbuf.xml:13-22, 184)
desc::CompareFunc compare_func(uint32_t c) {
    static constexpr desc::CompareFunc kMap[8] = {desc::CompareFunc::kNever,   desc::CompareFunc::kLess,
                                                  desc::CompareFunc::kEqual,   desc::CompareFunc::kLequal,
                                                  desc::CompareFunc::kGreater, desc::CompareFunc::kNotEqual,
                                                  desc::CompareFunc::kGequal,  desc::CompareFunc::kAlways};
    return kMap[c & 7u];
}

bool border_colour(const pp::Sampler& s, desc::BorderColour& b) {
    const float* c = s.border;
    if (c[0] == 0.0f && c[1] == 0.0f && c[2] == 0.0f) {
        if (c[3] == 0.0f) return b = desc::BorderColour::kTransparentBlack, true;
        if (c[3] == 1.0f) return b = desc::BorderColour::kOpaqueBlack, true;
    }
    if (c[0] == 1.0f && c[1] == 1.0f && c[2] == 1.0f && c[3] == 1.0f) return b = desc::BorderColour::kOpaqueWhite, true;
    return false;
}

namespace fm = gpu::fmath;

// Border channel bits where they are not the format's (agx_border.c:33-84, 114): sRGB colour channels 12,
// compressed formats their decoded precision
uint32_t border_bits(const fmt::Info& fi, int comp, uint32_t n) {
    namespace ch = desc::channels;
    if (fi.srgb && comp < 3) return 12;
    switch (fi.channels) {
    case ch::kEacR11: case ch::kEacRg11: return 11;
    case ch::kBc4: case ch::kBc5: return 14;
    case ch::kBc6h: case ch::kBc6hUfloat: return 16;
    default: return fi.block_compressed ? 8 : n;
    }
}

// Custom border in the memory channels of the texture format, each in its own type (agx_border.c:115-175)
bool custom_border(const pp::Sampler& s, abi::PipeFmt f, uint32_t out[4]) {
    fmt::Info fi;
    if (!fmt::info(f, fi)) return false;
    uint8_t mem[4] = {};
    for (uint32_t c = 0; c < 4; ++c)
        if (static_cast<uint32_t>(fi.swz[c]) < 4) mem[static_cast<uint32_t>(fi.swz[c])] = fi.bits[c];
    for (int m = 3; m >= 0; --m) {
        out[m] = 0;
        int comp = -1; // the first component the format's swizzle reads from channel m
        for (int c = 3; c >= 0; --c)
            if (static_cast<int>(fi.swz[c]) == m) comp = c;
        if (comp < 0) continue;
        const uint32_t n = border_bits(fi, comp, mem[m]);
        if (!n) continue;
        uint32_t raw;
        __builtin_memcpy(&raw, &s.border[comp], 4);
        // Z24 is kept as Z32F, which is not clamped (agx_state.c:481-494)
        const float v = fi.z_as_z32f ? fm::clamp(s.border[comp], 0.0f, 1.0f) : s.border[comp];
        if (fi.z_as_z32f) __builtin_memcpy(&raw, &v, 4);
        const uint32_t max = n >= 32 ? ~0u : (1u << n) - 1u;
        switch (fi.type) {
        case desc::TexType::kUnorm:
            out[m] = static_cast<uint32_t>(fm::round_even_d(double{fm::clamp(v, 0.0f, 1.0f)} * max));
            break;
        case desc::TexType::kSnorm: {
            const double r = fm::round_even_d(double{fm::clamp(v, -1.0f, 1.0f)} * (max >> 1));
            out[m] = static_cast<uint32_t>(static_cast<int32_t>(r)) & max;
            break;
        }
        case desc::TexType::kUint: out[m] = raw < max ? raw : max; break;
        case desc::TexType::kSint: {
            const int32_t hi = static_cast<int32_t>(max >> 1), lo = -hi - 1, x = static_cast<int32_t>(raw);
            out[m] = static_cast<uint32_t>(x < lo ? lo : x > hi ? hi : x) & max;
            break;
        }
        case desc::TexType::kFloat: // F11/F10/F9 channels as halves too (u_format.yaml:829-840, agx_border.c:139-141)
            out[m] = n == 32 ? raw : gpu::sw::f2h(v);
            break;
        }
    }
    return true;
}

bool uses_border(const pp::Sampler& s) {
    for (abi::PipeWrap w : s.wrap)
        if (w == abi::PipeWrap::kClampToBorder || w == abi::PipeWrap::kClamp) return true;
    return false;
}

// Sampler, followed by its border colour words when out_border is given (extended sampler states)
bool sampler_desc(const pp::Sampler& s, abi::PipeFmt f, uint8_t out[desc::kSamplerBytes], uint8_t* out_border,
                  const char** why) {
    desc::Sampler d;
    if (uses_border(s) && !border_colour(s, d.border)) {
        uint32_t rgba[4];
        if (!out_border || !custom_border(s, f, rgba)) return fail(why, "custom border colour");
        d.border = desc::BorderColour::kCustom;
        desc::pack_border(rgba, out_border);
    }
    d.min_lod = s.min_lod < 0.0f ? 0.0f : s.min_lod;
    d.max_lod = s.max_lod < d.min_lod ? d.min_lod : s.max_lod;
    uint32_t aniso = 1;
    while (aniso * 2 <= s.max_aniso && aniso < 16) aniso *= 2;
    d.max_aniso = aniso;
    d.mag = s.mag == abi::PipeFilter::kLinear ? desc::Filter::kLinear : desc::Filter::kNearest;
    d.min = s.min == abi::PipeFilter::kLinear ? desc::Filter::kLinear : desc::Filter::kNearest;
    d.mip = s.mip == abi::PipeMipFilter::kNone ? desc::MipFilter::kNone
          : s.mip == abi::PipeMipFilter::kNearest ? desc::MipFilter::kNearest : desc::MipFilter::kLinear;
    for (uint32_t i = 0; i < 3; ++i) d.wrap[i] = wrap(s.wrap[i]);
    d.pixel_coords = s.unnormalized, d.seamful_cube = s.cube_faces;
    if (s.compare != abi::kPipeNone) d.compare = true, d.compare_func = compare_func(s.compare);
    if (!desc::pack_sampler(d, out)) return fail(why, "sampler descriptor");
    return true;
}

bool needs_custom_border(const pp::Sampler& s) {
    desc::BorderColour b;
    return uses_border(s) && !border_colour(s, b);
}

// Texture and sampler state registers of a stage, units 0 .. n - 1; samplers carry their border colour
// (extended states) when one of them has a custom one (agx_state.c:2797-2838)
struct Bindings {
    uint64_t tex = 0, samp = 0;
    uint32_t n = 0, ns = 0; // texture and sampler state registers
    bool extended = false;
};

// Storage image as a texture of its level: cube faces as a 2D array, a 3D slice as the whole 3D level (the shader
// adds the slice as z), no swizzle
pp::Texture image_view(const pp::Image& im) {
    pp::Texture t = im.tex;
    t.base_level = t.max_level = im.level;
    static constexpr uint8_t kIdentity[4] = {abi::kPipeSwzR, abi::kPipeSwzG, abi::kPipeSwzB, abi::kPipeSwzA};
    __builtin_memcpy(t.swizzle, kIdentity, sizeof(kIdentity));
    if (t.target == abi::PipeTexTarget::kCube || t.target == abi::PipeTexTarget::kCubeArray) t.target = abi::PipeTexTarget::k2DArray;
    if (t.target == abi::PipeTexTarget::k3D) t.first_layer = 0, t.layers = 0;
    return t;
}

// PBE descriptor of a storage image's level for image_write (agx_state.c:1150-1240)
bool image_pbe(const Gpu& g, const pp::Texture& t, uint8_t out[desc::kPbeBytes], const char** why) {
    fmt::Info fi;
    if (!fmt::info(t.fmt, fi) || !fi.renderable || fi.depth || fi.stencil || t.samples > 1) return fail(why, "image format");
    desc::Pbe p;
    if (!tex_dim(t.target, p.dim) || p.dim == desc::TexDim::kCube || p.dim == desc::TexDim::kCubeArray)
        return fail(why, "image target");
    p.channels = fi.channels, p.type = fi.type, p.srgb = fi.srgb;
    for (uint32_t c = 0; c < 4; ++c) p.swz[c] = fi.pbe_swz[c];
    p.width = t.width, p.height = t.height;
    const uint64_t base = g.va(g.ctx, t.mem.vram);
    if (t.driver_layout) {
        layout::Layout l;
        if (!tex_layout(t, l)) return fail(why, "image layout");
        const bool d3 = t.target == abi::PipeTexTarget::k3D;
        p.layout = desc::Layout::kGpu;
        p.level = t.base_level, p.levels = l.levels, p.mipmapped = l.levels > 1;
        p.page_aligned_layers = l.page_aligned_layers;
        p.layers = d3 ? t.depth : pp::view_layers(t);
        p.buffer = base + (d3 ? 0 : uint64_t{t.first_layer} * l.layer_stride);
    } else {
        if (t.levels > 1 || pp::view_layers(t) > 1 || p.dim != desc::TexDim::k2D) return fail(why, "linear image");
        p.layout = desc::Layout::kLinear;
        p.linear_stride = pp::linear_pitch(t, 0);
        p.buffer = base + pp::linear_offset(t, 0, t.first_layer);
    }
    if (!desc::pack_pbe(p, out)) return fail(why, "PBE descriptor");
    return true;
}

// Image size words of kImgSize: level width, height, layers or depth, the slice of a 3D slice, the w outside
uint32_t image_size(const pp::Image& im, uint32_t which) {
    const pp::Texture& t = im.tex;
    if (!im.bound()) return 0;
    auto lv = [&](uint32_t v) { return im.level < 32 && (v >> im.level) ? v >> im.level : 1u; };
    const bool d1 = t.target == abi::PipeTexTarget::k1D || t.target == abi::PipeTexTarget::k1DArray;
    const bool d3 = t.target == abi::PipeTexTarget::k3D;
    switch (which) {
    case 0: return lv(t.width);
    case 1: return d1 ? 1u : lv(t.height);
    case 2: return d3 ? (im.slice ? 1u : lv(t.depth)) : pp::view_layers(t);
    case 3: return d3 && im.slice ? t.first_layer : 0u;
    default: {
        fmt::Info fi;
        if (pp::fmt_info(t.fmt).comps >= 4 || !fmt::info(t.fmt, fi)) return 0;
        return fi.type == desc::TexType::kUint || fi.type == desc::TexType::kSint ? 1u : 0x3f800000u;
    }
    }
}

// Texel addressing of image atomics in 4-byte elements (layout.cc offset()): kImgAddr and kImgAtom words
bool image_atomics(const Gpu& g, const pp::Image& im, uint64_t& va, uint32_t w[6]) {
    const pp::Texture& t = im.tex;
    for (uint32_t k = 0; k < 6; ++k) w[k] = 0;
    va = 0;
    if (!im.bound()) return false;
    w[5] = t.fmt == abi::PipeFmt::kR32Uint || t.fmt == abi::PipeFmt::kR32Sint ? 1u : t.fmt == abi::PipeFmt::kR32Float ? 2u : 0u;
    const uint64_t base = g.va(g.ctx, t.mem.vram);
    const bool d3 = t.target == abi::PipeTexTarget::k3D;
    const uint32_t first = d3 ? (im.slice ? t.first_layer : 0u) : t.first_layer;
    if (!t.driver_layout) {
        w[3] = pp::linear_pitch(t, 0) / 4, w[4] = 1;
        va = base;
        return true;
    }
    layout::Layout l;
    if (!tex_layout(t, l) || im.level >= l.levels) return false;
    const uint32_t L = im.level, tw = l.tile_w[L], th = l.tile_h[L];
    w[0] = static_cast<uint32_t>(l.layer_stride / 4);
    w[1] = static_cast<uint32_t>(__builtin_ctz(tw)), w[2] = static_cast<uint32_t>(__builtin_ctz(th));
    w[3] = (l.stride_el[L] + tw - 1) / tw * tw * th, w[4] = tw * th;
    va = base + l.level_offset[L] + uint64_t{first} * l.layer_stride;
    return true;
}

// Storage buffers and images of a stage: the compute row of State, or the graphics stage's
struct StageMem {
    const pp::Mem* sbuf;
    uint32_t nsbuf;
    const pp::Image* img;
    uint32_t nimg;
};
StageMem stage_mem(const pp::State& st, uint32_t stage) {
    if (stage == pp::kStageCs) return {st.sbuf, pp::kMaxStorageBufs, st.img, pp::kMaxImages};
    return {st.gfx_sbuf[stage], pp::kMaxGfxStorageBufs, st.gfx_img[stage], pp::kMaxGfxImages};
}

bool bind_textures(const Gpu& g, const pp::State& st, uint32_t stage, uint32_t n, uint32_t images, Bindings& b,
                   const char** why) {
    const StageMem sm = stage_mem(st, stage);
    b.n = n + 2 * images, b.ns = n ? n : images ? 1 : 0, b.extended = false;
    if (!b.n) return true;
    if (n > pp::kMaxUnits || images > sm.nimg || b.n > 127) return fail(why, "texture units");
    for (uint32_t u = 0; u < n; ++u) b.extended |= st.tex[stage][u].bound() && needs_custom_border(st.tex[stage][u].samp);
    if (b.extended && n > 16) return fail(why, "custom border colours past 16 samplers");
    const uint32_t stride = desc::kSamplerBytes + (b.extended ? desc::kBorderBytes : 0);
    uint8_t *tc = nullptr, *sc = nullptr;
    if (!g.alloc(g.ctx, uint64_t{b.n} * desc::kTextureBytes, kDescAlign, false, b.tex, tc) ||
        !g.alloc(g.ctx, uint64_t{b.ns} * stride, kDescAlign, false, b.samp, sc))
        return fail(why, "out of pass memory");
    __builtin_memset(sc, 0, uint64_t{b.ns} * stride);
    __builtin_memset(tc, 0, uint64_t{b.n} * desc::kTextureBytes);
    // Images after the units: their level as a texture for loads, the PBE for stores (agx_nir_lower_bindings.c:62-83)
    for (uint32_t u = 0; u < images; ++u) {
        const pp::Image& im = sm.img[u];
        if (!im.bound()) continue; // the shader keeps every access away
        const pp::Texture t = image_view(im);
        uint8_t* d = tc + uint64_t{n + 2 * u} * desc::kTextureBytes;
        if (!texture_desc(g, t, d, why) || !image_pbe(g, t, d + desc::kTextureBytes, why)) return false;
    }
    for (uint32_t u = 0; u < n; ++u) {
        const pp::TexBinding& tb = st.tex[stage][u];
        if (!tb.bound()) continue; // unbound units read zeros
        uint8_t* sd = sc + u * stride;
        if (!texture_desc(g, tb.tex, tc + u * desc::kTextureBytes, why) ||
            !sampler_desc(tb.samp, sampled_fmt(tb.tex), sd, b.extended ? sd + desc::kSamplerBytes : nullptr, why))
            return false;
    }
    return true;
}

uint32_t tex_size(const pp::Texture& t, uint32_t which) {
    auto lv = [&](uint32_t v) { return t.base_level < 32 && (v >> t.base_level) ? v >> t.base_level : 1u; };
    switch (which) {
    case 0: return lv(t.width);
    case 1: return lv(t.height);
    case 2: {
        if (t.target == abi::PipeTexTarget::k3D) return lv(t.depth);
        const uint32_t l = pp::view_layers(t);
        return t.target == abi::PipeTexTarget::kCubeArray ? l / 6 : l;
    }
    default: return view_last_level(t) >= t.base_level ? view_last_level(t) - t.base_level + 1 : 0;
    }
}

// Uniform registers of a program, uploaded; halves bound in groups of 64 (agx_usc_uniform)
struct Uniforms {
    uint64_t va = 0;
    uint32_t halves = 0;
};
// Stream output launch: buffer start addresses, primitives per instance and written
struct SoArgs {
    uint64_t addr[abi::kPipeMaxStreamBuffers] = {};
    uint32_t prims = 0, written = 0;
    uint64_t runs_va = 0; // restart: the run table
    uint32_t runs = 0;
};
// Draw of adjacency primitives without a geometry shader: a list of their lines or triangles whose vertex shader
// variant maps its vertex index through the stream output pattern of the source draw (SoKey with nbuf 0)
struct Remap {
    const pp::Draw* src = nullptr;
    SoArgs so;
    uint8_t run_steps = 0;
    uint8_t line = 0, line_fs = 0; // line_draw(): Key::line_vs and Key::line_fs
};
// grid: compute, the address of the dispatch's three u32 workgroup counts
bool upload_uniforms(const Gpu& g, const pp::State& st, uint32_t stage, const pp::Draw& d, const Program& p,
                     Uniforms& out, const char** why, uint64_t grid = 0, uint32_t fb_height = 0,
                     const SoArgs* so = nullptr) {
    const StageMem sm = stage_mem(st, stage);
    const uint32_t n = static_cast<uint32_t>(p.uniforms.size());
    out.halves = 2 * n;
    if (!n) return true;
    if (out.halves > 512) return fail(why, "uniform registers");
    uint8_t* cpu = nullptr;
    if (!g.alloc(g.ctx, uint64_t{n} * 4, kDataAlign, false, out.va, cpu)) return fail(why, "out of pass memory");
    uint64_t cbuf_va[pp::kMaxCbufs] = {};
    uint64_t attr_va[kMaxAttribs] = {};
    uint64_t null_va = 0, stipple_va = 0;
    auto null_buf = [&]() {
        uint8_t* cpu0 = nullptr;
        return null_va || g.alloc(g.ctx, 16, 16, false, null_va, cpu0);
    };
    for (uint32_t k = 0; k < n; ++k) {
        const Uniform& u = p.uniforms[k];
        uint32_t v = 0;
        switch (u.kind) {
        case UniformKind::kConstant: v = u.value; break;
        case UniformKind::kCbufWord: {
            if (u.a >= pp::kMaxCbufs) return fail(why, "constant buffer");
            const pp::CBuf& c = st.cb[stage][u.a];
            const uint8_t* src = c.cpu ? c.cpu : c.mem.size ? g.cpu(g.ctx, c.mem.vram) : nullptr;
            v = src && u.b + 4 <= c.bytes ? rd32(src + u.b) : 0;
            break;
        }
        case UniformKind::kCbufAddrLo:
        case UniformKind::kCbufAddrHi: {
            if (u.a >= pp::kMaxCbufs) return fail(why, "constant buffer");
            const pp::CBuf& c = st.cb[stage][u.a];
            uint64_t& va = cbuf_va[u.a];
            if (!va) {
                if (c.cpu) {
                    if (!upload(g, c.cpu, c.bytes, kDataAlign, false, va)) return fail(why, "out of pass memory");
                } else {
                    va = g.va(g.ctx, c.mem.vram);
                }
            }
            v = static_cast<uint32_t>(u.kind == UniformKind::kCbufAddrLo ? va : va >> 32);
            break;
        }
        case UniformKind::kAttribAddrLo:
        case UniformKind::kAttribAddrHi: {
            if (u.a >= kMaxAttribs) return fail(why, "attribute location");
            uint64_t& va = attr_va[u.a];
            if (!va) {
                if (const pp::Attrib* at = find_attrib(st, u.a)) {
                    va = g.va(g.ctx, st.vb[at->slot].mem.vram + at->offset);
                } else {
                    uint8_t words[16];
                    for (uint32_t c = 0; c < 4; ++c) wr32(words + 4 * c, st.attrib_value[u.a][c]);
                    if (!upload(g, words, sizeof(words), 16, false, va)) return fail(why, "out of pass memory");
                }
            }
            v = static_cast<uint32_t>(u.kind == UniformKind::kAttribAddrLo ? va : va >> 32);
            break;
        }
        case UniformKind::kTexSize:
            if (u.a >= pp::kMaxUnits) return fail(why, "texture unit");
            v = tex_size(st.tex[stage][u.a].tex, u.b);
            break;
        case UniformKind::kTexBuf: {
            if (u.a >= pp::kMaxUnits) return fail(why, "texture unit");
            const pp::Texture& t = st.tex[stage][u.a].tex;
            if (!st.tex[stage][u.a].bound() || t.target != abi::PipeTexTarget::kBuffer) break; // unbound: zeros
            if (!u.b) {
                v = tex_buffer_tail(g, t);
            } else if (u.b <= 4 && t.swizzle[u.b - 1] == abi::kPipeSwz1) {
                const uint8_t k = pp::fmt_info(t.fmt).kind;
                v = k == pp::kUint || k == pp::kSint ? 1u : 0x3f800000u;
            }
            break;
        }
        case UniformKind::kLodBias: {
            if (u.a >= pp::kMaxUnits) return fail(why, "texture unit");
            const float b = st.tex[stage][u.a].samp.lod_bias; // agx_state.c:511 clamps to +-16
            v = __builtin_bit_cast(uint32_t, b < -16.0f ? -16.0f : b > 16.0f ? 16.0f : b);
            break;
        }
        case UniformKind::kBaseInstance: v = d.base_instance; break;
        case UniformKind::kSoAddrLo:
        case UniformKind::kSoAddrHi:
        case UniformKind::kSoStride:
            if (!so || u.a >= st.so.nbuf) return fail(why, "stream output buffer");
            v = u.kind == UniformKind::kSoStride ? st.so.buf[u.a].stride
                                                 : static_cast<uint32_t>(u.kind == UniformKind::kSoAddrLo ? so->addr[u.a] : so->addr[u.a] >> 32);
            break;
        case UniformKind::kSoPrims:
        case UniformKind::kSoWritten:
            if (!so) return fail(why, "stream output");
            v = u.kind == UniformKind::kSoPrims ? so->prims : so->written;
            break;
        case UniformKind::kSoCount: v = d.count; break;
        case UniformKind::kSoRunsAddrLo:
        case UniformKind::kSoRunsAddrHi:
        case UniformKind::kSoRuns:
            if (!so || !so->runs_va) return fail(why, "restart runs");
            v = u.kind == UniformKind::kSoRuns ? so->runs : static_cast<uint32_t>(u.kind == UniformKind::kSoRunsAddrLo ? so->runs_va : so->runs_va >> 32);
            break;
        case UniformKind::kSoFirst: v = d.first; break;
        case UniformKind::kSoBaseVertex: v = static_cast<uint32_t>(d.base_vertex); break;
        case UniformKind::kIndexAddrLo:
        case UniformKind::kIndexAddrHi: {
            const uint64_t va = g.va(g.ctx, st.ib.mem.vram);
            v = static_cast<uint32_t>(u.kind == UniformKind::kIndexAddrLo ? va : va >> 32);
            break;
        }
        case UniformKind::kBlendColor:
            if (u.a >= 4) return fail(why, "blend constant");
            v = blend_color_word(st, u);
            break;
        case UniformKind::kSbufAddrLo:
        case UniformKind::kSbufAddrHi:
        case UniformKind::kNullAddrLo:
        case UniformKind::kNullAddrHi: {
            const bool sb = u.kind == UniformKind::kSbufAddrLo || u.kind == UniformKind::kSbufAddrHi;
            if (sb && u.a >= sm.nsbuf) return fail(why, "storage buffer binding");
            const pp::Mem& mb = sb ? sm.sbuf[u.a] : pp::Mem{};
            uint64_t va = 0;
            if (mb.size) va = g.va(g.ctx, mb.vram);
            else if (!null_buf()) return fail(why, "out of pass memory");
            else va = null_va;
            v = static_cast<uint32_t>(u.kind == UniformKind::kSbufAddrLo || u.kind == UniformKind::kNullAddrLo ? va : va >> 32);
            break;
        }
        case UniformKind::kSbufLimit: {
            if (u.a >= sm.nsbuf) return fail(why, "storage buffer binding");
            const uint64_t n = sm.sbuf[u.a].size;
            v = n >= 4 ? static_cast<uint32_t>((n > 0xffffffffull ? 0xffffffffull : n) - 3) : 0;
            break;
        }
        case UniformKind::kImgSize:
            if (u.a >= sm.nimg) return fail(why, "image unit");
            v = image_size(sm.img[u.a], u.b);
            break;
        case UniformKind::kImgAddrLo:
        case UniformKind::kImgAddrHi:
        case UniformKind::kImgAtom: {
            if (u.a >= sm.nimg) return fail(why, "image unit");
            uint64_t va = 0;
            uint32_t w[6];
            const bool ok = image_atomics(g, sm.img[u.a], va, w);
            if (!ok) {
                if (!null_buf()) return fail(why, "out of pass memory");
                va = null_va;
            }
            v = u.kind == UniformKind::kImgAddrLo ? static_cast<uint32_t>(va)
              : u.kind == UniformKind::kImgAddrHi ? static_cast<uint32_t>(va >> 32) : u.b < 6 ? w[u.b] : 0u;
            break;
        }
        case UniformKind::kGridAddrLo:
        case UniformKind::kGridAddrHi:
            if (!grid) return fail(why, "workgroup counts outside compute");
            v = static_cast<uint32_t>(u.kind == UniformKind::kGridAddrLo ? grid : grid >> 32);
            break;
        case UniformKind::kStippleAddrLo:
        case UniformKind::kStippleAddrHi:
            // Row y of the target: pattern row y, or h - 1 - y counted from the bottom (sw_pipe_rast.cc)
            if (!stipple_va) {
                uint32_t rows[32];
                const bool lower = st.rs.flags & abi::kPipeRsFragCoordLowerLeft;
                for (uint32_t y = 0; y < 32; ++y) rows[y] = st.rs.poly_stipple[lower ? (fb_height - 1 - y) & 31u : y];
                if (!upload(g, rows, sizeof(rows), 16, false, stipple_va)) return fail(why, "out of pass memory");
            }
            v = static_cast<uint32_t>(u.kind == UniformKind::kStippleAddrLo ? stipple_va : stipple_va >> 32);
            break;
        case UniformKind::kPointSize: {
            // agx_state.c:5075; GL clamps to the supported range (caps: 1 to 511.95)
            float ps = st.rs.point_size < 1.0f ? 1.0f : st.rs.point_size > 511.95f ? 511.95f : st.rs.point_size;
            if (!u.b && (st.rs.flags & abi::kPipeRsProgPointSize)) ps = 0.0f;
            v = __builtin_bit_cast(uint32_t, ps);
            break;
        }
        }
        wr32(cpu + 4 * k, v);
    }
    return true;
}

void bind_uniforms(desc::Usc& u, const Uniforms& un) {
    for (uint32_t h = 0; h < un.halves; h += 64) u.uniform(h, un.halves - h < 64 ? un.halves - h : 64, un.va + 2 * h);
}

desc::Counts counts(const Program& p, const Uniforms& un, const Bindings& b, uint32_t cf_bindings) {
    desc::Counts c;
    c.uniforms = un.halves, c.textures = b.n, c.samplers = sampler_states(b.ns, b.extended);
    (void)p;
    c.cf_bindings = cf_bindings;
    return c;
}

bool usc_offset(const Gpu& g, uint64_t va, uint64_t& off) {
    off = va - g.usc_base;
    return va >= g.usc_base && off >> 32 == 0;
}

desc::Shared tib_shared(const layout::Tib& t) {
    desc::Shared s;
    s.used = true, s.samples = t.samples, s.sample_stride8 = t.sample_bytes / 8, s.bytes_per_group = t.total();
    s.layout = t.tile_px == 32 * 32 ? desc::SharedLayout::k32x32
             : t.tile_px == 32 * 16 ? desc::SharedLayout::k32x16 : desc::SharedLayout::k16x16;
    return s;
}

bool finish_usc(const Gpu& g, desc::Usc& u, const gpu::Vec<uint8_t>& words, uint64_t& off, const char** why) {
    uint64_t va = 0;
    if (!u.ok()) return fail(why, "USC words");
    if (!upload(g, words.data(), words.size(), kUscAlign, true, va) || !usc_offset(g, va, off))
        return fail(why, "out of pass memory");
    return true;
}

bool vs_usc(const Gpu& g, const Variant& v, const Uniforms& un, const Bindings& b, uint64_t& off, const char** why) {
    gpu::Vec<uint8_t> words;
    desc::Usc u(words);
    uint64_t code = 0;
    if (!usc_offset(g, v.code, code)) return fail(why, "shader outside the USC window");
    if (b.n) u.texture(0, b.n, b.tex), u.sampler(0, b.ns, b.samp);
    bind_uniforms(u, un);
    desc::Shared none; // agx_usc_shared_none
    u.shared(none);
    u.shader(code, false, desc::UscStage::kVertex);
    u.registers(2 * v.prog.gprs, false, true, v.prog.scratch_dwords);
    u.no_preshader();
    return finish_usc(g, u, words, off, why);
}

bool fs_usc(const Gpu& g, const Variant& v, const Uniforms& un, const Bindings& b, const layout::Tib& tib, uint64_t& off,
            const char** why) {
    gpu::Vec<uint8_t> words;
    desc::Usc u(words);
    uint64_t code = 0;
    if (!usc_offset(g, v.code, code)) return fail(why, "shader outside the USC window");
    if (b.n) u.texture(0, b.n, b.tex), u.sampler(0, b.ns, b.samp);
    bind_uniforms(u, un);
    u.shared(tib_shared(tib));
    u.shader(code, true, desc::UscStage::kFragment);
    u.registers(2 * v.prog.gprs, true, true, v.prog.scratch_dwords);
    desc::FragmentProps fp;
    fp.early_z = !v.prog.kills && !v.prog.writes_depth; // agx_linker.c:201
    u.fragment_props(fp);
    u.no_preshader();
    return finish_usc(g, u, words, off, why);
}

desc::ShadeModel flat_model(const pp::State& st) {
    return st.rs.flags & abi::kPipeRsFlatFirst ? desc::ShadeModel::kFlat0 : desc::ShadeModel::kFlat2;
}

// W and Z, then the fragment shader's inputs (agx_nir_lower_uvs.c:308-381)
bool cf_bindings(const Gpu& g, const pp::State& st, const Program& vs, const Program& fs, const gpu::Vec<sh::Io>& link,
                 uint64_t& off, uint32_t& count, const char** why) {
    gpu::Vec<desc::CfBinding> b;
    desc::CfBinding w;
    w.comps = 1, w.shade = desc::ShadeModel::kLinear, w.base_slot = 0, w.base_cf = kFsCfW;
    desc::CfBinding z = w;
    z.source = desc::CfSource::kFragCoordZ, z.base_slot = 1, z.base_cf = kFsCfZ;
    bool ok = b.push(w) && b.push(z);
    uint32_t cf_regs = kFsCfFirst;
    for (const Varying& v : fs.varyings) {
        desc::CfBinding c;
        c.base_cf = v.slot;
        if (v.sem == sh::Sem::kPointCoord) {
            c.comps = 2, c.shade = desc::ShadeModel::kLinear, c.source = desc::CfSource::kPointCoord;
        } else {
            uint32_t vslot = 0;
            for (const Varying& o : vs.varyings)
                if (o.sem == v.sem && o.index == v.index && o.slot >= kVsUserFirst) vslot = o.slot;
            if (!vslot) return fail(why, "unlinked fragment input");
            c.base_slot = kUserSlotBase + (vslot - kVsUserFirst);
            c.shade = v.interp == sh::Interp::kFlat ? flat_model(st)
                    : v.interp == sh::Interp::kNoPerspective ? desc::ShadeModel::kLinear : desc::ShadeModel::kPerspective;
        }
        if (v.slot + 4 > cf_regs) cf_regs = v.slot + 4;
        ok &= b.push(c);
    }
    gpu::Vec<uint8_t> words;
    if (!ok || !desc::pack_cf_bindings(kUserSlotBase + 4 * static_cast<uint32_t>(link.size()), cf_regs, b, words))
        return fail(why, "CF bindings");
    uint64_t va = 0;
    if (!upload(g, words.data(), words.size(), kCfAlign, true, va) || !usc_offset(g, va, off))
        return fail(why, "out of pass memory");
    count = static_cast<uint32_t>(b.size());
    return true;
}

bool primitive(abi::PipePrim p, desc::Primitive& out) {
    using P = abi::PipePrim;
    switch (p) {
    case P::kPoints: out = desc::Primitive::kPoints; return true;
    case P::kLines: out = desc::Primitive::kLines; return true;
    case P::kLineStrip: out = desc::Primitive::kLineStrip; return true;
    case P::kLineLoop: out = desc::Primitive::kLineLoop; return true;
    case P::kTriangles: out = desc::Primitive::kTriangles; return true;
    case P::kTriangleStrip: out = desc::Primitive::kTriangleStrip; return true;
    case P::kTriangleFan: out = desc::Primitive::kTriangleFan; return true;
    case P::kQuads: out = desc::Primitive::kQuads; return true;
    case P::kQuadStrip: out = desc::Primitive::kQuadStrip; return true;
    default: return false;
    }
}
bool is_points(abi::PipePrim p) { return p == abi::PipePrim::kPoints; }
bool is_lines(abi::PipePrim p) {
    return p == abi::PipePrim::kLines || p == abi::PipePrim::kLineStrip || p == abi::PipePrim::kLineLoop;
}

desc::PolygonMode poly_mode(abi::PipePolyMode m) {
    return m == abi::PipePolyMode::kLine ? desc::PolygonMode::kLine
         : m == abi::PipePolyMode::kPoint ? desc::PolygonMode::kPoint : desc::PolygonMode::kFill;
}

void stencil_face(const pp::Stencil& s, desc::FragmentStencil& f) {
    f.write_mask = s.writemask, f.read_mask = s.mask;
    f.pass = static_cast<desc::StencilOp>(s.zpass), f.depth_fail = static_cast<desc::StencilOp>(s.zfail);
    f.fail = static_cast<desc::StencilOp>(s.fail), f.compare = static_cast<desc::ZsFunc>(s.func);
}

uint32_t line_width(float w) { // agx_helpers.h:204-211
    const float f = w * 16.0f;
    const uint32_t v = f >= 1.0f ? static_cast<uint32_t>(f) - 1u : 0u;
    return v < 0xff ? v : 0xff;
}

int32_t clampi(float v, int32_t lo, int32_t hi) {
    if (!(v > static_cast<float>(lo))) return lo;
    return v < static_cast<float>(hi) ? static_cast<int32_t>(v) : hi;
}

bool depth_bias_on(const pp::State& st, abi::PipePrim prim) {
    const uint32_t f = st.rs.flags;
    if (is_points(prim)) return f & abi::kPipeRsOffsetPoint;
    if (is_lines(prim)) return f & abi::kPipeRsOffsetLine;
    return f & abi::kPipeRsOffsetFill; // polygon modes other than fill: UNVERIFIED which flag the hardware takes
}

// Viewports, scissors and region clips of every viewport index in use (agx_state.c:911-1027)
bool views(const pp::State& st, const Pass& p, desc::Ppp& ppp, gpu::Vec<uint8_t>& scissors) {
    const uint32_t n = st.views ? st.views : 1u;
    for (uint32_t i = 0; i < n; ++i) {
        const pp::View v = pp::view(st, i);
        desc::Viewport vp;
        vp.sx = v.vp.w * 0.5f, vp.tx = v.vp.x + vp.sx;
        vp.sy = v.vp.h * 0.5f, vp.ty = v.vp.y + vp.sy;
        vp.tz = v.vp.znear, vp.sz = v.vp.zfar - v.vp.znear; // clip z is [0, w]: GL is converted in the vertex shader
        const float ax = vp.sx < 0 ? -vp.sx : vp.sx, ay = vp.sy < 0 ? -vp.sy : vp.sy;
        uint32_t x0 = clampi(vp.tx - ax, 0, p.width), y0 = clampi(vp.ty - ay, 0, p.height);
        uint32_t x1 = clampi(vp.tx + ax, 0, p.width), y1 = clampi(vp.ty + ay, 0, p.height);
        if (v.scissor_en) {
            const uint64_t sx1 = uint64_t{v.scissor.x} + v.scissor.w, sy1 = uint64_t{v.scissor.y} + v.scissor.h;
            x0 = x0 > v.scissor.x ? x0 : v.scissor.x, y0 = y0 > v.scissor.y ? y0 : v.scissor.y;
            x1 = x1 < sx1 ? x1 : static_cast<uint32_t>(sx1), y1 = y1 < sy1 ? y1 : static_cast<uint32_t>(sy1);
        }
        if (x1 < x0) x1 = x0;
        if (y1 < y0) y1 = y0;
        desc::Scissor s;
        s.min_x = x0, s.max_x = x1, s.min_y = y0, s.max_y = y1;
        s.min_z = v.vp.znear < v.vp.zfar ? v.vp.znear : v.vp.zfar;
        s.max_z = v.vp.znear < v.vp.zfar ? v.vp.zfar : v.vp.znear;
        const size_t at = scissors.size();
        if (!scissors.resize(at + desc::kScissorBytes) || !desc::pack_scissor(s, scissors.data() + at)) return false;
        desc::RegionClip rc;
        rc.enable = true, rc.min_x = x0 / 32, rc.min_y = y0 / 32;
        rc.max_x = ((x1 ? x1 : 1u) + 31) / 32, rc.max_y = ((y1 ? y1 : 1u) + 31) / 32;
        if (!ppp.viewports.push(vp) || !ppp.region_clips.push(rc)) return false;
    }
    return true;
}

// Programs and register bindings of a draw
struct Prepared {
    Variant* vs = nullptr;
    Variant* fs = nullptr;
    gpu::Vec<sh::Io> link;
    layout::Tib tib;
};

bool tib_of(const pp::State& st, layout::Tib& tib, const char** why) {
    PipeFmt fmts[kMaxRenderTargets] = {};
    const uint32_t n = st.ncolor < kMaxRenderTargets ? st.ncolor : kMaxRenderTargets;
    for (uint32_t i = 0; i < n; ++i) fmts[i] = st.color[i].valid() ? st.color[i].fmt : PipeFmt::kNone;
    if (!layout::tilebuffer(fmts, n, pp::target_samples(st), tib)) return fail(why, "tile buffer");
    for (uint32_t i = 0; i < n; ++i)
        if (st.color[i].valid() && tib.spilled[i]) return fail(why, "render targets spill the tile buffer");
    return true;
}

bool ms_raster(const pp::State& st) { return (st.rs.flags & abi::kPipeRsMultisample) && pp::target_samples(st) > 1; }
// Triangles drawn as lines on a face
bool poly_lines(const pp::State& st, abi::PipePrim p) {
    return !is_points(p) && !is_lines(p) &&
           (st.rs.poly_front == abi::PipePolyMode::kLine || st.rs.poly_back == abi::PipePolyMode::kLine);
}

// Colour inputs whose back colour the vertex shader writes
uint8_t two_side_colors(const sh::Module& vs, const sh::Module& fs) {
    uint8_t m = 0;
    for (const sh::Io& in : fs.inputs) {
        if (in.sem != sh::Sem::kColor || in.index >= 8) continue;
        for (const sh::Io& o : vs.outputs)
            if (o.sem == sh::Sem::kBackColor && o.index == in.index) m |= static_cast<uint8_t>(1u << in.index);
    }
    return m;
}

bool state_ok(const pp::State& st, const pp::Draw& d, const char** why) {
    desc::Primitive prim;
    if (!primitive(d.prim, prim)) return fail(why, "primitive type");
    if (!st.vs || !st.fs || !st.vs_ir || !st.fs_ir) return fail(why, "needs vertex and fragment shaders");
    if (st.gs || st.tcs || st.tes || st.ff) return fail(why, "geometry, tessellation or fixed function stage");
    // stream output and primitive counts come from the hooks (stream_out, draw_prims)
    if (st.count_stats) return fail(why, "statistics queries");
    if (st.rs.clip_mask >> 8) return fail(why, "clip distances past 8");
    if (st.ds.bounds) return fail(why, "depth bounds");
    if (st.zs.valid() && !zs_target(st.zs)) return fail(why, "depth/stencil target not in the driver layout");
    // Lines draw these through line_draw(); smooth lines on multisampled rasterization are the rasterizer's
    if (poly_lines(st, d.prim) && (st.rs.flags & (abi::kPipeRsLineSmooth | abi::kPipeRsLineStipple)))
        return fail(why, "smooth or stippled polygon edges");
    if (is_lines(d.prim) && (st.rs.flags & abi::kPipeRsLineStipple)) return fail(why, "line stipple");
    if (is_lines(d.prim) && (st.rs.flags & abi::kPipeRsLineSmooth) && !ms_raster(st)) return fail(why, "smooth lines");
    const uint32_t ns = pp::target_samples(st);
    if (ns != 1 && ns != 2 && ns != 4) return fail(why, "sample count");
    // Round points on multisample rasterization cover the samples inside their circle (GL 2.1 section 3.3.3)
    const bool points = is_points(d.prim) || (!is_lines(d.prim) && (st.rs.poly_front == abi::PipePolyMode::kPoint ||
                                                                     st.rs.poly_back == abi::PipePolyMode::kPoint));
    if ((st.rs.flags & abi::kPipeRsPointSmooth) && points && ms_raster(st)) return fail(why, "round points on multisample rasterization");
    if (st.ms.per_sample(ns)) return fail(why, "sample shading");
    if (d.indexed && st.ib.index_bytes != 1 && st.ib.index_bytes != 2 && st.ib.index_bytes != 4)
        return fail(why, "index size");
    return true;
}

bool borders_ok(const pp::State& st, uint32_t stage, uint32_t n, const char** why) {
    uint32_t rgba[4];
    for (uint32_t u = 0; u < n && u < pp::kMaxUnits; ++u) {
        const pp::TexBinding& tb = st.tex[stage][u];
        if (tb.bound() && needs_custom_border(tb.samp) && !custom_border(tb.samp, sampled_fmt(tb.tex), rgba))
            return fail(why, "custom border colour of this format");
    }
    return true;
}

uint32_t lod_bias_units(const pp::State& st, uint32_t stage, uint32_t sampled) {
    uint32_t m = 0;
    for (uint32_t u = 0; u < pp::kMaxUnits && u < 32; ++u)
        if ((sampled >> u & 1) && st.tex[stage][u].bound() && st.tex[stage][u].samp.lod_bias != 0.0f) m |= 1u << u;
    return m;
}

uint32_t slice_images(const pp::State& st, uint32_t stage) {
    const StageMem sm = stage_mem(st, stage);
    uint32_t m = 0;
    for (uint32_t u = 0; u < sm.nimg && u < 32; ++u)
        if (sm.img[u].slice && sm.img[u].tex.target == abi::PipeTexTarget::k3D) m |= 1u << u;
    return m;
}

bool writes_memory(const sh::Module& m) {
    for (const sh::Inst& in : m.code)
        if (in.op == sh::Op::kStG || in.op == sh::Op::kAtomG || in.op == sh::Op::kStImg || in.op == sh::Op::kAtomImg) return true;
    return false;
}

// line_fs() of a fragment shader by Key::line_fs, kept with it
const sh::Module* line_fs_module(Shader& s, const sh::Module& m, uint8_t lf) {
    sh::Module*& c = s.line_fs[lf - 1];
    if (!c) {
        c = usr::make<sh::Module>();
        uint16_t b = 0;
        if (c && !gpu::core::util::line_fs(m, lf & 1, lf & 2, *c, &b)) usr::destroy(c), c = nullptr;
    }
    return c;
}

// Outputs the fragment shader takes flat: line_vs() gives every corner the provoking end's
bool line_flat(const sh::Module& vs, const gpu::Vec<sh::Io>& link, uint64_t& flat) {
    flat = 0;
    for (uint32_t k = 0; k < vs.outputs.size(); ++k)
        for (const sh::Io& l : link) {
            if (l.interp != sh::Interp::kFlat || l.sem != vs.outputs[k].sem || l.index != vs.outputs[k].index) continue;
            if (k >= 64) return false;
            flat |= uint64_t{1} << k;
        }
    return true;
}

bool prepare(const Gpu& g, const pp::State& st, const pp::Draw& d, Prepared& pr, const char** why, const Remap* rm = nullptr) {
    if (!state_ok(st, d, why) || !tib_of(st, pr.tib, why)) return false;
    Shader& vs = *reinterpret_cast<Shader*>(st.vs);
    Shader& fs = *reinterpret_cast<Shader*>(st.fs);
    if (vs.stage != sh::Stage::kVertex || fs.stage != sh::Stage::kFragment) return fail(why, "shader stages");
    const bool flat_colors = st.rs.flags & abi::kPipeRsFlatShade;
    const uint8_t cm = cull_mask(*st.vs_ir);
    const uint8_t two = st.rs.flags & abi::kPipeRsTwoSide ? two_side_colors(*st.vs_ir, *st.fs_ir) : 0;
    const uint8_t lf = rm ? rm->line_fs : 0;
    const sh::Module* fsm = lf ? line_fs_module(fs, *st.fs_ir, lf) : st.fs_ir;
    if (!fsm) return fail(why, "smooth or stippled line fragment shader");
    if (!fs_link(*fsm, flat_colors, cm, two, pr.link)) return fail(why, "out of memory");
    Key vk;
    if (!vs_key(st, *st.vs_ir, vk, why)) return false;
    // Points, also of polygons in point mode
    vk.points = is_points(d.prim) || (!is_lines(d.prim) && (st.rs.poly_front == abi::PipePolyMode::kPoint ||
                                                            st.rs.poly_back == abi::PipePolyMode::kPoint));
    vk.clip_planes = static_cast<uint8_t>(st.rs.clip_mask);
    vk.layered = target_layers(st) > 1;
    vk.img_slice = slice_images(st, 0);
    vk.cull_mask = cm;
    if (rm) {
        vk.so.vpp = static_cast<uint8_t>(so_vpp(rm->src->prim)), vk.so.prim = rm->src->prim;
        vk.so.flat_first = st.rs.flags & abi::kPipeRsFlatFirst, vk.so.run_steps = rm->run_steps;
        vk.so.index_bytes = static_cast<uint8_t>(rm->src->indexed ? st.ib.index_bytes : 0);
        vk.line_vs = rm->line;
    }
    if (vk.line_vs) {
        const uint32_t f = st.rs.flags;
        vk.line_flags = static_cast<uint8_t>((f & abi::kPipeRsClipHalfZ ? kLineHalfZ : 0) | (f & abi::kPipeRsDepthClamp ? 0 : kLineZClip) |
                                             (f & abi::kPipeRsFlatFirst ? kLineFirst : 0));
        if (!line_flat(*st.vs_ir, pr.link, vk.line_flat)) return fail(why, "line outputs");
    }
    bool ok = true;
    for (const sh::Io& l : pr.link) ok &= vk.link.push(l);
    Key fk;
    fk.flat_colors = flat_colors;
    fk.alpha_to_coverage = st.ms.alpha_to_coverage, fk.alpha_to_one = st.ms.alpha_to_one;
    fk.samples = static_cast<uint8_t>(pp::target_samples(st));
    fk.sample_mask = static_cast<uint8_t>(st.ms.mask & ((1u << fk.samples) - 1u));
    fk.img_slice = slice_images(st, pp::kStageFs);
    fk.cull_mask = cm;
    fk.two_side = two;
    fk.clamp_color = st.rs.flags & abi::kPipeRsClampFragColor;
    fk.line_fs = lf;
    if ((st.rs.flags & abi::kPipeRsPolyStipple) && !is_points(d.prim) && !is_lines(d.prim))
        fk.poly_stipple = static_cast<uint8_t>((st.rs.poly_front == abi::PipePolyMode::kFill ? 1 : 0) |
                                               (st.rs.poly_back == abi::PipePolyMode::kFill ? 2 : 0));
    // Smooth points (GL 2.1 section 3.3.2) on single-sampled rasterization: the squares weighted by their circle
    fk.point_smooth = (st.rs.flags & abi::kPipeRsPointSmooth) && vk.points && !ms_raster(st) &&
                      (is_points(d.prim) || (st.rs.poly_front == abi::PipePolyMode::kPoint && st.rs.poly_back == abi::PipePolyMode::kPoint));
    if ((st.rs.flags & abi::kPipeRsPointSmooth) && vk.points && !ms_raster(st) && !fk.point_smooth)
        return fail(why, "smooth points on one polygon face");
    // hk_cmd_draw.c:2684-2686: memory writes run under ALWAYS with a NaN depth instead of the skipping NEVER
    fk.depth_never = st.zs.valid() && st.ds.depth_test && st.ds.depth_func == abi::PipeCompare::kNever && writes_memory(*st.fs_ir);
    vk.lod_bias = lod_bias_units(st, 0, vs.sampled), fk.lod_bias = lod_bias_units(st, pp::kStageFs, fs.sampled);
    for (const sh::Io& l : pr.link) ok &= fk.link.push(l);
    if (!ok) return fail(why, "out of memory");
    for (uint32_t i = 0; i < st.ncolor && i < kMaxRenderTargets; ++i) {
        if (!st.color[i].valid()) continue;
        if (!target_key(st, i, pr.tib.offset[i], fk.rts[i])) return fail(why, "render target format");
    }
    pr.vs = variant(g, vs, *st.vs_ir, vk, why);
    if (!pr.vs) return false;
    pr.fs = variant(g, fs, *st.fs_ir, fk, why);
    if (!pr.fs) return false;
    return borders_ok(st, 0, pr.vs->prog.tex_units, why) && borders_ok(st, pp::kStageFs, pr.fs->prog.tex_units, why);
}

// Layered passes: a 2D array of the pass's layers from the surface's (agx_state.c:1146-1235)
bool pbe_desc(const Gpu& g, const pp::Surface& s, uint32_t samples, uint32_t layers, uint8_t out[desc::kPbeBytes],
              const char** why) {
    fmt::Info fi;
    if (!fmt::info(s.fmt, fi) || !fi.renderable) return fail(why, "render target format");
    desc::Pbe p;
    p.dim = layers > 1 ? (samples > 1 ? desc::TexDim::k2DArrayMs : desc::TexDim::k2DArray)
                       : samples > 1 ? desc::TexDim::k2DMs : desc::TexDim::k2D;
    p.layers = layers;
    p.channels = fi.channels, p.type = fi.type, p.srgb = fi.srgb, p.samples = samples;
    for (uint32_t c = 0; c < 4; ++c) p.swz[c] = fi.pbe_swz[c];
    p.width = s.width, p.height = s.height;
    const uint64_t base = g.va(g.ctx, s.mem.vram);
    if (gpu_layout(s)) {
        layout::Layout l;
        if (!tex_layout(s.fmt, s.target, s.tex_width, s.tex_height, s.depth, s.levels, samples, l))
            return fail(why, "render target layout");
        p.layout = desc::Layout::kGpu;
        p.width = s.tex_width, p.height = s.tex_height;
        p.level = s.level, p.levels = l.levels, p.mipmapped = l.levels > 1;
        p.page_aligned_layers = l.page_aligned_layers;
        p.buffer = base + uint64_t{s.layer} * l.layer_stride;
    } else {
        if (samples > 1 || layers > 1) return fail(why, "linear multisampled or layered target");
        p.layout = desc::Layout::kLinear;
        p.linear_stride = s.pitch;
        p.buffer = base;
    }
    if (!desc::pack_pbe(p, out)) return fail(why, "PBE descriptor");
    return true;
}

uint64_t align_code(gpu::Vec<uint8_t>& code) {
    const size_t n = code.size();
    return code.resize(align_up(n, kCodeAlign)) ? code.size() : 0;
}

// Texture descriptor of a render target for the background program's loads: the surface's level and layer, a 2D
// array of layers from there in layered passes
bool surface_texture(const Gpu& g, const pp::Surface& s, uint32_t layers, uint8_t out[desc::kTextureBytes],
                     const char** why) {
    fmt::Info fi;
    if (!fmt::info(s.fmt, fi) || !fi.renderable) return fail(why, "render target format");
    desc::Texture d;
    const uint32_t ns = s.samples ? s.samples : 1;
    d.dim = layers > 1 ? (ns > 1 ? desc::TexDim::k2DArrayMs : desc::TexDim::k2DArray)
                       : ns > 1 ? desc::TexDim::k2DMs : desc::TexDim::k2D;
    d.samples = ns, d.depth = layers;
    d.channels = fi.channels, d.type = fi.type, d.srgb = fi.srgb;
    d.srgb_2ch = fi.srgb && pp::fmt_info(s.fmt).comps == 2;
    static constexpr uint8_t kIdentity[4] = {abi::kPipeSwzR, abi::kPipeSwzG, abi::kPipeSwzB, abi::kPipeSwzA};
    fmt::compose(fi, kIdentity, d.swz);
    d.width = s.width, d.height = s.height;
    const uint64_t base = g.va(g.ctx, s.mem.vram);
    if (gpu_layout(s)) {
        layout::Layout l;
        if (!tex_layout(s.fmt, s.target, s.tex_width, s.tex_height, s.depth, s.levels, ns, l) || s.level >= l.levels)
            return fail(why, "render target layout");
        d.layout = desc::Layout::kGpu;
        d.width = s.tex_width, d.height = s.tex_height;
        d.first_level = d.last_level = s.level;
        d.mipmapped = l.levels > 1, d.page_aligned_layers = l.page_aligned_layers;
        d.address = base + uint64_t{s.layer} * l.layer_stride;
    } else {
        if (ns > 1 || layers > 1) return fail(why, "linear multisampled or layered target");
        d.layout = desc::Layout::kLinear;
        d.linear_stride = s.pitch;
        d.address = base;
    }
    if (!desc::pack_texture(d, out)) return fail(why, "render target texture descriptor");
    return true;
}

// Background program (agx_bg_eot.c:65-130): targets in clear get the clear value, those in load their previous
// contents by texture_load at the pixel position, both written as fragment shaders write (agx_compile.c
// agx_emit_fragment_out). Multisampled targets load and store each sample. UNVERIFIED on hardware.
bool background(const Gpu& g, const Pass& p, uint32_t load, uint32_t clear, uint64_t& usc, uint32_t& counts,
                const char** why) {
    usc = counts = 0;
    if (!load && !clear) return true;
    gpu::Vec<uint8_t> code;
    isa::Emitter e(code);
    // r1-r2 position, r3 sample index and layer (halves after the coordinates), r4-r7 texel, r8-r11 colour, r12l LOD
    constexpr uint32_t kPos = 1, kSample = 3, kTexel = 4, kColour = 8, kLodHalf = 24;
    const uint32_t ns = p.samples > 1 ? p.samples : 1;
    const bool layered = p.layers > 1;
    if (load) {
        e.get_sr(isa::d32(kPos), isa::Sr::kThreadPosInGridX);
        e.get_sr(isa::d32(kPos + 1), isa::Sr::kThreadPosInGridY);
        if (ns == 1) e.mov_imm(isa::d16(kLodHalf), 0);
        if (layered) e.get_sr(isa::d16(2 * kSample + (ns > 1 ? 1 : 0)), isa::Sr::kLayerId); // agx_bg_eot.c:67-80
    }
    if (clear)
        for (uint32_t k = 0; k < 4; ++k) e.mov_imm(isa::d32(kColour + k), p.clear_bits[k]);
    uint32_t ntex = 0;
    for (uint32_t i = 0; i < p.ncolor; ++i)
        if (load >> i & 1) ntex = i + 1;
    uint64_t tex_va = 0, samp_va = 0;
    uint8_t *tex_cpu = nullptr, *samp_cpu = nullptr;
    if (ntex && (!g.alloc(g.ctx, uint64_t{ntex} * desc::kTextureBytes, kDescAlign, false, tex_va, tex_cpu) ||
                 !g.alloc(g.ctx, desc::kSamplerBytes, kDescAlign, false, samp_va, samp_cpu)))
        return fail(why, "out of pass memory");
    bool first = true;
    auto store = [&](isa::MemFmt f, uint32_t mask, uint32_t reg, uint32_t off, uint32_t samples) {
        if (first) e.wait_pix(0x200, 3), e.wait_pix(0xc, 0);
        else e.wait_pix(0x4, 0);
        first = false;
        e.st_tile(f, mask, isa::r32(reg), off, isa::imm8(samples));
    };
    for (uint32_t i = 0; i < p.ncolor; ++i) {
        if (!(load >> i & 1) && !(clear >> i & 1)) continue;
        fmt::Info fi;
        if (!fmt::info(p.color[i].fmt, fi)) return fail(why, "render target format");
        const uint32_t comps = pp::fmt_info(p.color[i].fmt).comps, mask = (1u << (comps ? comps : 4u)) - 1u;
        if (!(load >> i & 1)) {
            store(fi.tib, mask, kColour, p.tib.offset[i], 0xff);
            continue;
        }
        if (!surface_texture(g, p.color[i], p.layers, tex_cpu + i * desc::kTextureBytes, why)) return false;
        for (uint32_t smp = 0; smp < ns; ++smp) {
            isa::Emitter::Tex t;
            t.load = true, t.d = isa::d32(kTexel), t.mask = mask, t.coords = isa::r32(kPos), t.texture = i, t.sampler = 0;
            if (ns > 1) {
                if (layered) e.mov_imm(isa::d16(2 * kSample), smp);
                else e.mov_imm(isa::d32(kSample), smp);
                // single level: LOD mode auto (agx_compile.c:1168-1172)
                t.dim = layered ? isa::TexDim::k2DMsArray : isa::TexDim::k2DMs;
            } else {
                t.dim = layered ? isa::TexDim::k2DArray : isa::TexDim::k2D;
                t.lod = isa::LodMode::kLodReg, t.lod_reg = isa::r16(kLodHalf);
            }
            e.texture(t);
            e.wait(0);
            store(fi.tib, mask, kTexel, p.tib.offset[i], ns > 1 ? 1u << smp : 0xffu);
        }
    }
    e.stop();
    if (ntex) {
        // One sampler for all, as Mesa's (agx_state.c:3176-3190); texture_load does not filter
        desc::Sampler sd;
        sd.min_lod = 0.0f, sd.max_lod = 14.0f, sd.mag = desc::Filter::kLinear, sd.min = desc::Filter::kNearest;
        for (desc::Wrap& w : sd.wrap) w = desc::Wrap::kClampToEdge;
        sd.pixel_coords = true;
        if (!desc::pack_sampler(sd, samp_cpu)) return fail(why, "sampler descriptor");
    }
    uint64_t va = 0, off = 0;
    if (code.failed() || !align_code(code)) return fail(why, "out of memory");
    if (!upload(g, code.data(), code.size(), kCodeAlign, true, va) || !usc_offset(g, va, off))
        return fail(why, "out of pass memory");
    gpu::Vec<uint8_t> words;
    desc::Usc u(words);
    if (ntex) u.texture(0, ntex, tex_va), u.sampler(0, 1, samp_va);
    u.shared(tib_shared(p.tib));
    u.shader(off, false, desc::UscStage::kBackgroundEot);
    u.registers(2 * (load && ns == 1 ? kLodHalf / 2 + 1 : clear ? kColour + 4 : kTexel + 4), false, false);
    u.no_preshader();
    if (!finish_usc(g, u, words, usc, why)) return false;
    desc::Counts c;
    c.textures = ntex, c.samplers = sampler_states(ntex ? 1 : 0), c.background = true;
    desc::Pack err{nullptr, 0};
    counts = desc::counts_word(c, &err);
    return err.ok ? true : fail(why, "background counts");
}

// Background program of pass_blit: per destination sample the source texels (their average when resolving) inside
// the rectangle, the previous contents outside. UNVERIFIED on hardware.
bool blit_background(const Gpu& g, const Pass& p, uint64_t& usc, uint32_t& counts, const char** why) {
    const Pass::Blit& k = p.blit;
    const pp::Surface& ds = p.color[0];
    gpu::Vec<uint8_t> code;
    isa::Emitter e(code);
    // r1-r3 position and sample word, r4-r7 previous texel, r8-r11 result, r12-r15 source texel, r16-r18 source
    // coordinates and sample word, r19-r20 rectangle tests, r21 constants, r22l LOD 0
    constexpr uint32_t kPos = 1, kPrev = 4, kRes = 8, kSrc = 12, kSPos = 16, kIn = 19, kK = 21, kLodHalf = 44;
    const uint32_t dn = p.samples > 1 ? p.samples : 1, sn = k.src.samples > 1 ? k.src.samples : 1;
    const uint32_t comps = pp::fmt_info(ds.fmt).comps ? pp::fmt_info(ds.fmt).comps : 4, mask = (1u << comps) - 1u;
    const bool integer = pp::fmt_is_integer(k.src.fmt);
    const uint32_t navg = dn == 1 && sn > 1 && !integer ? sn : 1;
    const bool whole = k.x0 == 0 && k.y0 == 0 && k.w >= p.width && k.h >= p.height;
    fmt::Info fi;
    if (!fmt::info(ds.fmt, fi)) return fail(why, "blit format");
    uint64_t tex_va = 0, samp_va = 0;
    uint8_t *tex_cpu = nullptr, *samp_cpu = nullptr;
    if (!g.alloc(g.ctx, 2 * desc::kTextureBytes, kDescAlign, false, tex_va, tex_cpu) ||
        !g.alloc(g.ctx, desc::kSamplerBytes, kDescAlign, false, samp_va, samp_cpu))
        return fail(why, "out of pass memory");
    if (!surface_texture(g, k.src, 1, tex_cpu, why) || !surface_texture(g, ds, 1, tex_cpu + desc::kTextureBytes, why))
        return false;
    desc::Sampler sd;
    sd.min_lod = 0.0f, sd.max_lod = 14.0f, sd.mag = desc::Filter::kNearest, sd.min = desc::Filter::kNearest;
    for (desc::Wrap& w : sd.wrap) w = desc::Wrap::kClampToEdge;
    sd.pixel_coords = true;
    if (!desc::pack_sampler(sd, samp_cpu)) return fail(why, "sampler descriptor");

    e.get_sr(isa::d32(kPos), isa::Sr::kThreadPosInGridX);
    e.get_sr(isa::d32(kPos + 1), isa::Sr::kThreadPosInGridY);
    e.mov_imm(isa::d16(kLodHalf), 0);
    // Inside: (x - x0) <u w and (y - y0) <u h; outside lanes read the source at its first texel of the rectangle
    e.mov_imm(isa::d32(kK), k.x0);
    e.iadd(isa::d32(kIn), isa::r32(kPos), isa::r32(kK), true);
    e.mov_imm(isa::d32(kK), k.y0);
    e.iadd(isa::d32(kIn + 1), isa::r32(kPos + 1), isa::r32(kK), true);
    e.mov_imm(isa::d32(kK), k.w);
    e.mov_imm(isa::d32(kSPos), ~0u);
    e.icmpsel(isa::ICond::kUlt, isa::d32(kIn), isa::r32(kIn), isa::r32(kK), isa::r32(kIn + 1), isa::r32(kSPos));
    e.mov_imm(isa::d32(kK), k.h);
    e.icmpsel(isa::ICond::kUlt, isa::d32(kIn), isa::r32(kIn), isa::r32(kK), isa::r32(kPos), isa::r32(kSPos));
    // kIn: x inside, else ~0; source coordinates of x and y, of x0 and y0 outside
    auto coord = [&](uint32_t d, uint32_t pos, int32_t a, bool mirror, uint32_t first) {
        e.mov_imm(isa::d32(kK), static_cast<uint32_t>(a));
        e.iadd(isa::d32(d), isa::r32(kK), isa::r32(pos), mirror);
        e.mov_imm(isa::d32(kK), static_cast<uint32_t>(mirror ? a - static_cast<int32_t>(first) : a + static_cast<int32_t>(first)));
        e.icmpsel(isa::ICond::kUeq, isa::d32(d), isa::r32(kIn), isa::r32(kSPos + 2), isa::r32(kK), isa::r32(d));
    };
    e.mov_imm(isa::d32(kSPos + 2), ~0u);
    coord(kSPos, kPos, k.ax, k.mirror_x, k.x0);
    coord(kSPos + 1, kPos + 1, k.ay, k.mirror_y, k.y0);
    auto load = [&](uint32_t d, uint32_t coords, uint32_t tex, uint32_t samples) {
        isa::Emitter::Tex t;
        t.load = true, t.d = isa::d32(d), t.mask = mask, t.coords = isa::r32(coords), t.texture = tex, t.sampler = 0;
        if (samples > 1) t.dim = isa::TexDim::k2DMs; // single level: LOD mode auto (agx_compile.c:1168-1172)
        else t.dim = isa::TexDim::k2D, t.lod = isa::LodMode::kLodReg, t.lod_reg = isa::r16(kLodHalf);
        e.texture(t);
        e.wait(0);
    };
    bool first = true;
    for (uint32_t smp = 0; smp < dn; ++smp) {
        if (!whole) {
            e.mov_imm(isa::d32(kPos + 2), smp);
            load(kPrev, kPos, 1, dn);
        }
        for (uint32_t i = 0; i < navg; ++i) {
            e.mov_imm(isa::d32(kSPos + 2), sn > 1 ? (navg > 1 ? i : smp) : 0u);
            load(i ? kSrc : kRes, kSPos, 0, sn);
            for (uint32_t c = 0; i && c < comps; ++c) e.fadd(isa::d32(kRes + c), isa::r32(kRes + c), isa::r32(kSrc + c));
        }
        // sw_pipe_blit.cc: the sum, divided by the count (a power of two: the same as the product with 0.5 or 0.25)
        if (navg > 1) e.mov_imm(isa::d32(kK), navg == 4 ? 0x3e800000u : 0x3f000000u);
        for (uint32_t c = 0; navg > 1 && c < comps; ++c) e.fmul(isa::d32(kRes + c), isa::r32(kRes + c), isa::r32(kK));
        if (!whole) {
            e.mov_imm(isa::d32(kSPos + 2), ~0u);
            for (uint32_t c = 0; c < comps; ++c)
                e.icmpsel(isa::ICond::kUeq, isa::d32(kRes + c), isa::r32(kIn), isa::r32(kSPos + 2), isa::r32(kPrev + c),
                          isa::r32(kRes + c));
        }
        if (first) e.wait_pix(0x200, 3), e.wait_pix(0xc, 0);
        else e.wait_pix(0x4, 0);
        first = false;
        e.st_tile(fi.tib, mask, isa::r32(kRes), p.tib.offset[0], isa::imm8(dn > 1 ? 1u << smp : 0xffu));
    }
    e.stop();
    uint64_t va = 0, off = 0;
    if (code.failed() || !align_code(code)) return fail(why, "out of memory");
    if (!upload(g, code.data(), code.size(), kCodeAlign, true, va) || !usc_offset(g, va, off))
        return fail(why, "out of pass memory");
    gpu::Vec<uint8_t> words;
    desc::Usc u(words);
    u.texture(0, 2, tex_va), u.sampler(0, 1, samp_va);
    u.shared(tib_shared(p.tib));
    u.shader(off, false, desc::UscStage::kBackgroundEot);
    u.registers(2 * (kLodHalf / 2 + 1), false, false);
    u.no_preshader();
    if (!finish_usc(g, u, words, usc, why)) return false;
    desc::Counts c;
    c.textures = 2, c.samplers = sampler_states(1), c.background = true;
    desc::Pack err{nullptr, 0};
    counts = desc::counts_word(c, &err);
    return err.ok ? true : fail(why, "background counts");
}

// Layer stride field of the depth and stencil buffers (agx_pipe.c:1289); one layer here
uint32_t zls_stride(const layout::Layout& l) {
    const uint64_t pages = l.layer_stride / layout::kPage;
    return static_cast<uint32_t>((pages ? pages - 1 : 0) << 14) | 1u;
}

bool zls(const Gpu& g, const Pass& p, Zls& z, const char** why) {
    z = Zls{};
    z.bg_vals = 0x300; // agx_pipe.c:1256
    if (!p.zs.valid() && !p.stencil.valid()) return true;
    ZsLayout l, sl;
    if (p.zs.valid() && (!zs_target(p.zs) || !zs_surface_layout(p.zs, l))) return fail(why, "depth/stencil layout");
    if (p.stencil.valid() && (!zs_target(p.stencil) || !zs_surface_layout(p.stencil, sl) || !sl.stencil))
        return fail(why, "stencil layout");
    // A layer and level of textures: the plane address there, the layer stride as for the whole (agx_pipe.c:1270-1330)
    auto at = [&](const pp::Surface& t, const layout::Layout& pl, uint64_t plane) {
        return g.va(g.ctx, t.mem.vram) + plane + (t.driver_zs ? 0 : zs_plane_offset(pl, t.layer, t.level));
    };
    const uint64_t base = p.zs.valid() && l.depth ? at(p.zs, l.z, 0) : 0;
    uint64_t s_base = p.zs.valid() && l.stencil ? at(p.zs, l.s, l.s_offset) : 0;
    if (p.stencil.valid()) {
        l.stencil = true, l.s = sl.s, s_base = at(p.stencil, sl.s, sl.s_offset);
    }
    // The firmware steps layers in pages (agx_pipe.c:1281-1284): layouts of more than one layer are page aligned
    desc::ZlsControl c;
    if (l.depth) {
        c.z_store = true, c.z_load = !(p.clear & abi::kPipeClearDepth);
        c.z_format = l.z16 ? desc::ZlsFormat::k16 : desc::ZlsFormat::k32F;
        z.z_base = base, z.z_stride = zls_stride(l.z);
        const float d = p.clear_depth < 0.0f ? 0.0f : p.clear_depth > 1.0f ? 1.0f : p.clear_depth;
        if (l.z16) z.bg_depth = static_cast<uint32_t>(d * 65535.0f + 0.5f), z.depth_int = true;
        else __builtin_memcpy(&z.bg_depth, &p.clear_depth, 4);
    }
    if (l.stencil) {
        c.s_store = true, c.s_load = !(p.clear & abi::kPipeClearStencil);
        z.s_base = s_base, z.s_stride = zls_stride(l.s);
        z.bg_vals |= p.clear_stencil;
    }
    z.control = desc::zls_control(c);
    desc::Pack err{nullptr, 0};
    z.pixels = desc::zls_pixels(p.width, p.height, &err);
    return err.ok ? true : fail(why, "depth/stencil size");
}

} // namespace

bool tex_layout(PipeFmt f, abi::PipeTexTarget target, uint32_t w, uint32_t h, uint32_t depth, uint32_t levels,
                uint32_t samples, layout::Layout& l) {
    fmt::Info fi;
    if (!fmt::info(f, fi) || fi.depth || fi.stencil || target == abi::PipeTexTarget::kBuffer) return false;
    layout::Desc d;
    d.tiling = layout::Tiling::kGpu;
    d.width = w ? w : 1, d.height = h ? h : 1, d.depth = depth ? depth : 1;
    d.levels = levels ? levels : 1;
    d.bytes = fi.bytes, d.block_w = fi.block_w, d.block_h = fi.block_h;
    d.samples = samples ? samples : 1;
    d.renderable = fi.renderable;
    d.mipmapped_z = target == abi::PipeTexTarget::k3D;
    return layout::make(d, l);
}

bool tex_layout(const pp::Texture& t, layout::Layout& l) {
    return tex_layout(t.fmt, t.target, t.width, t.height, t.depth, t.levels, t.samples, l);
}

bool zs_tex_layout(const pp::Texture& t, ZsLayout& l) {
    using T = abi::PipeTexTarget;
    const uint32_t ns = t.samples ? t.samples : 1;
    if (t.target == T::k1D || t.target == T::k1DArray || t.target == T::k3D || t.target == T::kBuffer) return false;
    if (ns > 1 && (t.levels != 1 || t.depth != 1)) return false;
    return zs_layout(t.fmt, t.width, t.height, l, ns, t.depth, t.levels);
}

uint64_t zs_tex_size(const pp::Texture& t) {
    ZsLayout l;
    const bool zs_bo = (t.samples ? t.samples : 1) == 1 && t.levels <= 1 && t.depth <= 1 &&
                       (t.target == abi::PipeTexTarget::k2D || t.target == abi::PipeTexTarget::kRect);
    return !zs_bo && zs_tex_layout(t, l) ? l.size : 0;
}

bool zs_layout(PipeFmt f, uint32_t width, uint32_t height, ZsLayout& l, uint32_t samples, uint32_t layers, uint32_t levels) {
    l = ZsLayout{};
    fmt::Info fi;
    if (!fmt::info(f, fi) || (!fi.depth && !fi.stencil)) return false;
    l.depth = fi.depth, l.stencil = fi.stencil, l.z16 = f == PipeFmt::kZ16Unorm;
    layout::Desc d;
    d.tiling = layout::Tiling::kGpu;
    d.width = width ? width : 1, d.height = height ? height : 1, d.samples = samples ? samples : 1;
    d.depth = layers ? layers : 1, d.levels = levels ? levels : 1;
    d.zs = d.renderable = true;
    if (l.depth) {
        d.bytes = l.z16 ? 2 : 4;
        if (!layout::make(d, l.z)) return false;
        l.size = l.z.size;
    }
    if (l.stencil) {
        d.bytes = 1;
        if (!layout::make(d, l.s)) return false;
        l.s_offset = align_up(l.size, layout::kPage);
        l.size = l.s_offset + l.s.size;
    }
    return true;
}

bool zs_copy(const ZsLayout& l, PipeFmt fmt, uint8_t* image, uint32_t layer, uint32_t level, uint32_t x, uint32_t y,
             uint32_t w, uint32_t h, const uint8_t* src, uint8_t* dst) {
    const uint32_t bytes = pp::fmt_info(fmt).bytes;
    const layout::Layout& pl = l.depth ? l.z : l.s;
    if (level >= pl.levels || layer >= pl.d.depth) return false;
    const uint32_t zw = layout::el_w(pl, level), zh = layout::el_h(pl, level);
    if (!bytes || uint64_t{x} + w > zw || uint64_t{y} + h > zh) return false;
    for (uint32_t j = 0; j < h; ++j)
        for (uint32_t i = 0; i < w; ++i) {
            const size_t at = (size_t{j} * w + i) * bytes;
            uint8_t* z = l.depth ? image + layout::offset(l.z, layer, level, x + i, y + j) : nullptr;
            uint8_t* st = l.stencil ? image + l.s_offset + layout::offset(l.s, layer, level, x + i, y + j) : nullptr;
            switch (fmt) {
            case PipeFmt::kZ16Unorm:
            case PipeFmt::kZ32Float:
                if (src) __builtin_memcpy(z, src + at, bytes);
                else __builtin_memcpy(dst + at, z, bytes);
                break;
            case PipeFmt::kZ24UnormS8Uint: { // Z32F plane: z24 / (2^24 - 1)
                if (src) {
                    const uint32_t v = rd32(src + at);
                    const float d = static_cast<float>(v & 0xffffffu) / 16777215.0f;
                    __builtin_memcpy(z, &d, 4);
                    *st = static_cast<uint8_t>(v >> 24);
                } else {
                    float d;
                    __builtin_memcpy(&d, z, 4);
                    d = d > 0.0f ? (d < 1.0f ? d : 1.0f) : 0.0f;
                    // in double: float rounds the products near 2^24 to even
                    wr32(dst + at, static_cast<uint32_t>(static_cast<double>(d) * 16777215.0 + 0.5) | static_cast<uint32_t>(*st) << 24);
                }
                break;
            }
            case PipeFmt::kZ32FloatS8X24Uint:
                if (src) __builtin_memcpy(z, src + at, 4), *st = src[at + 4];
                else __builtin_memcpy(dst + at, z, 4), dst[at + 4] = *st, dst[at + 5] = dst[at + 6] = dst[at + 7] = 0;
                break;
            case PipeFmt::kS8Uint:
                if (src) *st = src[at];
                else dst[at] = *st;
                break;
            default: return false;
            }
        }
    return true;
}

Shader* shader_create(const sh::Module& m) {
    if (m.stage != sh::Stage::kVertex && m.stage != sh::Stage::kFragment && m.stage != sh::Stage::kCompute) return nullptr;
    Shader* s = usr::make<Shader>();
    if (!s) return nullptr;
    s->stage = m.stage;
    for (const sh::Inst& in : m.code)
        if ((in.op == sh::Op::kTex || in.op == sh::Op::kTxb || in.op == sh::Op::kTxl || in.op == sh::Op::kTxp) &&
            in.unit < 32)
            s->sampled |= 1u << in.unit;
    return s;
}

void shader_destroy(const Gpu& g, Shader* s) {
    if (!s) return;
    while (Variant* v = s->variants) {
        s->variants = v->next;
        if (v->code && g.code_free) g.code_free(g.ctx, v->code);
        usr::destroy(v);
    }
    for (sh::Module* m : s->line_fs) usr::destroy(m);
    usr::destroy(s);
}

bool pass_begin(const pp::State& st, Pass& p, const char** why) {
    p.ncolor = st.ncolor < kMaxRenderTargets ? st.ncolor : kMaxRenderTargets;
    p.samples = pp::target_samples(st);
    p.width = p.height = 0;
    for (uint32_t i = 0; i < p.ncolor; ++i) {
        p.color[i] = st.color[i];
        if (!st.color[i].valid()) continue;
        if (!p.width || st.color[i].width < p.width) p.width = st.color[i].width;
        if (!p.height || st.color[i].height < p.height) p.height = st.color[i].height;
    }
    p.zs = st.zs, p.stencil = st.stencil;
    ZsLayout zl;
    if (st.zs.valid() && (!zs_target(st.zs) || !zs_surface_layout(st.zs, zl)))
        return fail(why, "depth/stencil target not in the driver layout");
    // A stencil target of its own (kPipeFeat2StencilTarget): its S8 plane replaces the depth target's
    if (st.stencil.valid() && (!zs_target(st.stencil) || !zs_surface_layout(st.stencil, zl) || !zl.stencil ||
                               (st.stencil.samples ? st.stencil.samples : 1) != p.samples))
        return fail(why, "stencil target not in the driver layout");
    if (p.samples != 1 && p.samples != 2 && p.samples != 4) return fail(why, "sample count");
    const pp::Surface* zs[2] = {&st.zs, &st.stencil};
    for (const pp::Surface* z : zs) {
        if (!z->valid()) continue;
        if (!p.width || z->width < p.width) p.width = z->width;
        if (!p.height || z->height < p.height) p.height = z->height;
    }
    if (!p.width || !p.height) return fail(why, "no render target");
    // agx_pipe.c:2098: 2048 layers
    p.layers = target_layers(st);
    if (p.layers > kMaxLayers) return fail(why, "render target layers");
    p.vdm.clear(), p.scissors.clear(), p.depth_bias.clear(), p.draws = 0, p.scratch_vs = p.scratch_fs = 0;
    p.oq_slots = 0, p.oq_run = false;
    p.clear = 0, p.clear_depth = 1.0f, p.clear_stencil = 0;
    p.blit = Pass::Blit{};
    return tib_of(st, p.tib, why);
}

// One axis of an unscaled blit (sw_pipe_blit.cc BlitAxis): source s = a + x, or a - x mirrored, for the destination
// pixels in the clip whose source lies in [0, src_size)
bool blit_axis(int32_t d0, int32_t d1, int32_t s0, int32_t s1, uint32_t clip0, uint32_t clip_n, uint32_t dst_size,
               uint32_t src_size, int32_t& a, bool& mirror, uint32_t& p0, uint32_t& n) {
    mirror = (d1 < d0) != (s1 < s0);
    // floor(s0 + (x + 0.5 - d0) * scale) with scale +-1
    const int64_t av = mirror ? int64_t{s0} + d0 - 1 : int64_t{s0} - d0;
    int64_t lo = d0 < d1 ? d0 : d1, hi = d0 < d1 ? d1 : d0;
    lo = lo > clip0 ? lo : clip0, hi = hi < int64_t{clip0} + clip_n ? hi : int64_t{clip0} + clip_n;
    lo = lo > 0 ? lo : 0, hi = hi < dst_size ? hi : dst_size;
    const int64_t slo = mirror ? av - src_size + 1 : -av, shi = mirror ? av + 1 : src_size - av;
    lo = lo > slo ? lo : slo, hi = hi < shi ? hi : shi;
    if (av < INT32_MIN || av > INT32_MAX) return false;
    a = static_cast<int32_t>(av), p0 = lo < hi ? static_cast<uint32_t>(lo) : 0, n = lo < hi ? static_cast<uint32_t>(hi - lo) : 0;
    return true;
}

bool pass_blit(const pp::Surface& ds, const pp::Surface& ss, const pp::Blit& b, Pass& p, bool& empty, const char** why) {
    empty = false;
    fmt::Info di, si;
    if (b.mask != abi::kPipeBlitColor) return fail(why, "depth/stencil blit");
    if (!pp::unscaled(b)) return fail(why, "scaled blit");
    if (!fmt::info(ds.fmt, di) || !fmt::info(ss.fmt, si) || !di.renderable || !si.renderable) return fail(why, "blit format");
    if (pp::fmt_is_integer(ds.fmt) != pp::fmt_is_integer(ss.fmt)) return fail(why, "blit between integer and other formats");
    const uint32_t dn = ds.samples ? ds.samples : 1, sn = ss.samples ? ss.samples : 1;
    if ((dn > 1 && sn > 1 && dn != sn) || ds.layers != 1 || ss.layers != 1) return fail(why, "blit samples or layers");
    if (ds.mem.vram < ss.mem.vram + ss.mem.size && ss.mem.vram < ds.mem.vram + ds.mem.size) return fail(why, "overlapping blit");
    Pass::Blit k;
    k.on = true, k.src = ss;
    if (!blit_axis(b.dst[0], b.dst[2], b.src[0], b.src[2], b.clip.x, b.clip.w, ds.width, ss.width, k.ax, k.mirror_x, k.x0, k.w) ||
        !blit_axis(b.dst[1], b.dst[3], b.src[1], b.src[3], b.clip.y, b.clip.h, ds.height, ss.height, k.ay, k.mirror_y, k.y0, k.h))
        return fail(why, "blit coordinates");
    if (!k.w || !k.h || b.dst[0] == b.dst[2] || b.dst[1] == b.dst[3]) return empty = true;
    pp::State* st = usr::make<pp::State>();
    if (!st) return fail(why, "out of memory");
    st->ncolor = 1, st->color[0] = ds;
    const bool ok = pass_begin(*st, p, why);
    usr::destroy(st);
    if (!ok) return false;
    p.blit = k;
    return true;
}

bool pass_matches(const Pass& p, const pp::State& st) {
    auto same = [](const pp::Surface& a, const pp::Surface& b) {
        return a.fmt == b.fmt && a.mem.vram == b.mem.vram && a.level == b.level && a.layer == b.layer &&
               a.layers == b.layers && a.width == b.width && a.height == b.height && a.pitch == b.pitch &&
               a.samples == b.samples;
    };
    const uint32_t n = st.ncolor < kMaxRenderTargets ? st.ncolor : kMaxRenderTargets;
    if (n != p.ncolor || !same(p.zs, st.zs) || !same(p.stencil, st.stencil)) return false;
    for (uint32_t i = 0; i < n; ++i)
        if (!same(p.color[i], st.color[i])) return false;
    return true;
}

uint32_t pass_query_boundary(Pass& p) {
    p.oq_run = false;
    return p.oq_slots;
}

bool pass_clear(Pass& p, const pp::State& st, const pp::Clear& c) {
    if (p.draws || st.scissor_en) return false;
    p.clear |= c.mask;
    if (c.mask & abi::kPipeClearColor) {
        bool integer = false;
        for (uint32_t i = 0; i < p.ncolor; ++i) integer |= p.color[i].valid() && pp::fmt_is_integer(p.color[i].fmt);
        for (uint32_t k = 0; k < 4; ++k) {
            uint32_t bits;
            __builtin_memcpy(&bits, &c.color[k], 4);
            p.clear_bits[k] = integer ? c.color_bits[k] : bits;
        }
    }
    if (c.mask & abi::kPipeClearDepth) p.clear_depth = c.depth;
    if (c.mask & abi::kPipeClearStencil) p.clear_stencil = c.stencil;
    return true;
}

bool vertex_format(PipeFmt f) {
    VertexAttrib a;
    return attrib_fmt(f, a);
}

bool target_key(const pp::State& st, uint32_t i, uint32_t offset, RenderTarget& rt) {
    fmt::Info fi;
    if (i >= kMaxRenderTargets || !fmt::info(st.color[i].fmt, fi) || !fi.renderable) return false;
    const pp::FmtInfo& pf = pp::fmt_info(st.color[i].fmt);
    rt = RenderTarget{};
    rt.used = true, rt.fmt = fi.tib, rt.offset = offset, rt.comps = pf.comps;
    rt.kind = pf.kind == pp::kUnorm ? RtKind::kUnorm : pf.kind == pp::kSnorm ? RtKind::kSnorm
            : pp::fmt_is_integer(st.color[i].fmt) ? RtKind::kInt : RtKind::kFloat;
    for (uint32_t c = 0; c < 4; ++c) rt.bits[c] = fi.bits[c];
    // Fields without effect stay at their defaults: no extra variants. A logic op disables blending (GL 4.6 17.3.9).
    const pp::Blend& b = st.blend[i];
    if (b.logic) rt.blend.logic = true, rt.blend.logic_op = b.logic_op;
    else if (b.enable) rt.blend = b;
    rt.blend.color_mask = b.color_mask & 0xf;
    return true;
}

uint32_t blend_color_word(const pp::State& st, const Uniform& u) {
    float c = u.a < 4 ? st.blend_color[u.a] : 0.0f;
    const RtKind k = static_cast<RtKind>(u.b);
    if (k == RtKind::kUnorm || k == RtKind::kSnorm) {
        const float lo = k == RtKind::kSnorm ? -1.0f : 0.0f;
        c = c < lo ? lo : c > 1.0f ? 1.0f : c;
    }
    return __builtin_bit_cast(uint32_t, c);
}

namespace {

// The list draw of an adjacency draw's primitives (so_pattern), run table uploaded for restart
bool remap_of(const Gpu& g, const pp::State& st, const pp::Draw& d, pp::Draw& list, Remap& rm, bool upload_runs, const char** why) {
    const uint32_t vpp = so_vpp(d.prim);
    uint32_t prims = so_prims(d.prim, d.count);
    rm = Remap{};
    rm.src = &d;
    if (d.indexed && st.ib.restart) {
        gpu::Vec<SoRun> runs;
        if (upload_runs && !restart_runs(g, st, d, runs, prims)) return fail(why, "restart runs");
        uint32_t s = 0;
        while (s < 32 && (1u << s) < runs.size()) ++s;
        rm.run_steps = static_cast<uint8_t>(1 + s);
        rm.so.runs = static_cast<uint32_t>(runs.size());
        if (upload_runs && !runs.empty() && !upload(g, runs.data(), runs.size() * sizeof(SoRun), 16, false, rm.so.runs_va))
            return fail(why, "out of pass memory");
    }
    if (uint64_t{prims} * vpp >> 32) return fail(why, "draw size");
    rm.so.prims = prims;
    list = pp::Draw{};
    list.prim = vpp == 2 ? abi::PipePrim::kLines : abi::PipePrim::kTriangles;
    list.count = prims * vpp, list.instances = d.instances, list.base_instance = d.base_instance;
    return true;
}

bool draw_list(const Gpu& g, Pass& p, const pp::State& st, const pp::Draw& d, const char** why, const Remap* rm);

// Smooth lines on single-sampled rasterization (GL 2.1 section 3.4.2) as two triangles of their quad, stippled ones
// as the rasterizer's lines whose fragments line_fs() kills: Key::line_vs vertices per segment
uint8_t line_corners(const pp::State& st, const pp::Draw& d) {
    if (!is_lines(d.prim)) return 0;
    if ((st.rs.flags & abi::kPipeRsLineSmooth) && !ms_raster(st)) return 6;
    return st.rs.flags & abi::kPipeRsLineStipple ? 2 : 0;
}

// The segments of a line draw as a list through the stream output pattern of its topology (Remap), the vertex
// shader from line_vs() with the ends of each, the fragment shader from line_fs(); p null: supported() only
bool line_draw(const Gpu& g, Pass* p, const pp::State& st, const pp::Draw& d, uint8_t corners, const char** why) {
    const bool stipple = st.rs.flags & abi::kPipeRsLineStipple, quad = corners == 6;
    // line_fs() restarts the stipple counter at each segment, which GL does only for separate lines
    if (stipple && d.prim != abi::PipePrim::kLines) return fail(why, "stippled line strips");
    pp::Draw list;
    Remap rm;
    if (!remap_of(g, st, d, list, rm, p != nullptr, why)) return false;
    if (uint64_t{rm.so.prims} * corners >> 32) return fail(why, "draw size");
    list.prim = quad ? abi::PipePrim::kTriangles : abi::PipePrim::kLines, list.count = rm.so.prims * corners;
    rm.line = corners, rm.line_fs = static_cast<uint8_t>((quad ? 1 : 0) | (stipple ? 2 : 0));
    const uint16_t vb = free_binding(*st.vs_ir), fb = free_binding(*st.fs_ir);
    if (vb >= pp::kMaxCbufs || fb >= pp::kMaxCbufs) return fail(why, "constant buffer for line parameters");
    pp::State* xs = usr::make<pp::State>();
    if (!xs) return fail(why, "out of memory");
    *xs = st;
    uint32_t& f = xs->rs.flags;
    // Lines face the front: no culling, back face state or two-sided colours (GL 4.6 section 14.6.1)
    f &= ~(abi::kPipeRsLineSmooth | abi::kPipeRsLineStipple | abi::kPipeRsTwoSide | abi::kPipeRsPolyStipple);
    if (quad) {
        xs->rs.cull = abi::PipeCull::kNone;
        xs->rs.poly_front = xs->rs.poly_back = abi::PipePolyMode::kFill;
        f = depth_bias_on(st, d.prim) ? f | abi::kPipeRsOffsetFill : f & ~abi::kPipeRsOffsetFill;
        xs->ds.back = xs->ds.front;
    }
    uint32_t vw[4 * gpu::core::util::kLineVsVec4s], fw[4 * gpu::core::util::kLineFsVec4s];
    gpu::core::util::line_vs_params(st.vp, st.rs.line_width, vw);
    gpu::core::util::line_fs_params(st.rs.line_factor, st.rs.line_pattern, st.rs.line_width, fw);
    xs->cb[kStageVs][vb] = {reinterpret_cast<const uint8_t*>(vw), {}, sizeof(vw)};
    xs->cb[pp::kStageFs][fb] = {reinterpret_cast<const uint8_t*>(fw), {}, sizeof(fw)};
    bool ok;
    if (p) {
        ok = !rm.so.prims || draw_list(g, *p, *xs, list, why, &rm);
    } else {
        Prepared pr;
        ok = prepare(g, *xs, list, pr, why, &rm);
    }
    usr::destroy(xs);
    return ok;
}

} // namespace

bool line_remap(const pp::State& st, const pp::Draw& d) { return line_corners(st, d) != 0; }

// Adjacency primitives without a geometry shader draw their lines and triangles (GL 3.2 2.6.1); the variant only
// depends on the run count's power of two, so supported() takes no indices
bool supported(const Gpu& g, const pp::State& st, const pp::Draw& d, const char** why) {
    Prepared pr;
    if (const uint8_t c = line_corners(st, d)) return line_draw(g, nullptr, st, d, c, why);
    if (!is_adj(d.prim)) return prepare(g, st, d, pr, why);
    pp::Draw list;
    Remap rm;
    return remap_of(g, st, d, list, rm, false, why) && prepare(g, st, list, pr, why, &rm);
}

bool draw(const Gpu& g, Pass& p, const pp::State& st, const pp::Draw& d, const char** why) {
    if (const uint8_t c = line_corners(st, d)) return line_draw(g, &p, st, d, c, why);
    if (!is_adj(d.prim)) return draw_list(g, p, st, d, why, nullptr);
    pp::Draw list;
    Remap rm;
    if (!remap_of(g, st, d, list, rm, true, why)) return false;
    return !rm.so.prims || draw_list(g, p, st, list, why, &rm);
}

namespace {

bool draw_list(const Gpu& g, Pass& p, const pp::State& st, const pp::Draw& d, const char** why, const Remap* rm) {
    Prepared pr;
    if (!prepare(g, st, d, pr, why, rm)) return false;
    if (!d.count || !d.instances) return true;
    const Program& vp = pr.vs->prog;
    const Program& fp = pr.fs->prog;

    // Vertex stage; adjacency lists take the source draw's uniforms
    Uniforms vu, fu;
    Bindings vb, fb;
    uint64_t vs_off = 0, fs_off = 0, cf_off = 0;
    uint32_t ncf = 0;
    if (!upload_uniforms(g, st, kStageVs, rm ? *rm->src : d, vp, vu, why, 0, 0, rm ? &rm->so : nullptr) || !bind_textures(g, st, kStageVs, vp.tex_units, vp.images, vb, why) ||
        !vs_usc(g, *pr.vs, vu, vb, vs_off, why))
        return false;
    if (!upload_uniforms(g, st, pp::kStageFs, d, fp, fu, why, 0, p.height) ||
        !bind_textures(g, st, pp::kStageFs, fp.tex_units, fp.images, fb, why) || !fs_usc(g, *pr.fs, fu, fb, p.tib, fs_off, why) ||
        !cf_bindings(g, st, vp, fp, pr.link, cf_off, ncf, why))
        return false;

    // PPP state, every block each draw
    desc::Ppp ppp;
    const bool points = is_points(d.prim), lines = is_lines(d.prim);
    const bool bias = depth_bias_on(st, d.prim);
    const uint32_t scissor_index = static_cast<uint32_t>(p.scissors.size() / desc::kScissorBytes);
    if (!views(st, p, ppp, p.scissors)) return fail(why, "out of memory");
    uint32_t bias_index = 0;
    if (bias) {
        bias_index = static_cast<uint32_t>(p.depth_bias.size() / desc::kDepthBiasBytes);
        const size_t at = p.depth_bias.size();
        if (!p.depth_bias.resize(at + desc::kDepthBiasBytes)) return fail(why, "out of memory");
        desc::pack_depth_bias(st.rs.offset_units, st.rs.offset_factor, st.rs.offset_clamp, p.depth_bias.data() + at);
    }
    ppp.has_fragment_control = ppp.has_front_face = ppp.has_front_face2 = ppp.has_front_stencil = true;
    ppp.has_back_face = ppp.has_back_face2 = ppp.has_back_stencil = ppp.has_depth_bias_scissor = true;
    ppp.has_region_clip = ppp.has_viewport = ppp.has_output_select = true;
    ppp.has_varying_counts32 = ppp.has_varying_counts16 = ppp.has_cull = ppp.has_cull2 = true;
    ppp.has_fragment_shader = ppp.has_output_size = true;
    desc::FragmentControl& fc = ppp.fragment_control;
    fc.scissor = true, fc.depth_bias = bias;
    fc.stencil = fc.two_sided_stencil = st.ds.stencil;
    fc.tag_write_disable = st.rs.flags & abi::kPipeRsDiscard;
    fc.disable_tri_merging = points || lines || fp.stores; // agx_compile.c:3806-3810
    // agx_state.c:3565-3700: counting visibility into the pass slot of the open query
    ppp.has_occlusion_query = true;
    if (st.count_samples) {
        if (!p.oq_run) {
            if (p.oq_slots >= 1u << 15) return fail(why, "occlusion query slots");
            p.oq_run = true, ++p.oq_slots;
        }
        fc.visibility = desc::VisibilityMode::kCounting, ppp.occlusion_index = p.oq_slots - 1;
    } else {
        p.oq_run = false;
    }
    // agx_linker.c:219-226
    fc.pass = fp.reads_tib ? (fp.kills ? desc::PassType::kTranslucentPunchThrough : desc::PassType::kTranslucent)
                           : (fp.kills ? desc::PassType::kPunchThrough : desc::PassType::kOpaque);
    ppp.scissor_index = scissor_index, ppp.depth_bias_index = bias_index;
    for (uint32_t f = 0; f < 2; ++f) {
        desc::FragmentFace& face = f ? ppp.back_face : ppp.front_face;
        desc::FragmentFace2& face2 = f ? ppp.back_face2 : ppp.front_face2;
        desc::FragmentStencil& sten = f ? ppp.back_stencil : ppp.front_stencil;
        const pp::Stencil& s = f ? st.ds.back : st.ds.front;
        face.stencil_ref = s.ref, face.line_width = line_width(st.rs.line_width);
        face.polygon = poly_mode(f ? st.rs.poly_back : st.rs.poly_front);
        face.disable_depth_write = !st.ds.depth_test || !st.ds.depth_write;
        face.depth_func = st.ds.depth_test && !pr.fs->key.depth_never ? static_cast<desc::ZsFunc>(st.ds.depth_func) : desc::ZsFunc::kAlways;
        // agx_helpers.h:175-191: disables ANDed with the face words
        face2.disable_depth_write = true, face2.depth_func = desc::ZsFunc::kAlways;
        face2.conservative = fp.writes_depth ? desc::ConservativeDepth::kAny : desc::ConservativeDepth::kUnchanged;
        face2.object = lines ? desc::ObjectType::kLine
                     : points ? (st.rs.flags & abi::kPipeRsPointSpriteLowerLeft ? desc::ObjectType::kPointSpriteUv01
                                                                                 : desc::ObjectType::kPointSpriteUv10)
                              : desc::ObjectType::kTriangle;
        if (st.ds.stencil) stencil_face(s, sten);
    }
    bool psize = false;
    for (const Varying& v : vp.varyings) psize |= v.sem == sh::Sem::kPointSize;
    ppp.output_select.varyings = true, ppp.output_select.frag_coord_z = true, ppp.output_select.point_size = psize;
    for (const Varying& v : vp.varyings) { // agx_nir_lower_uvs.c:205-217
        if (v.sem == sh::Sem::kClipDist) ppp.output_select.clip_planes = (1u << v.comps) - 1u;
        if (v.sem == sh::Sem::kLayer) ppp.output_select.viewport_target = ppp.output_select.render_target = true;
    }
    ppp.vary32[0] = link_count(pr.link, sh::Interp::kSmooth);
    ppp.vary32[1] = link_count(pr.link, sh::Interp::kFlat);
    ppp.vary32[2] = link_count(pr.link, sh::Interp::kNoPerspective);
    desc::Cull& cull = ppp.cull;
    cull.front = st.rs.cull == abi::PipeCull::kFront || st.rs.cull == abi::PipeCull::kFrontAndBack;
    cull.back = st.rs.cull == abi::PipeCull::kBack || st.rs.cull == abi::PipeCull::kFrontAndBack;
    cull.depth_clamp = st.rs.flags & abi::kPipeRsDepthClamp, cull.depth_clip = !cull.depth_clamp;
    cull.msaa = st.rs.flags & abi::kPipeRsMultisample;
    cull.ccw = st.rs.flags & abi::kPipeRsFrontCcw; // as Mesa: the framebuffer's y points down
    cull.rast_discard = st.rs.flags & abi::kPipeRsDiscard;
    cull.flat_vertex = st.rs.flags & abi::kPipeRsFlatFirst ? 0u : 2u;
    ppp.cull2.clamp_w = true; // agx_state.c:3662
    ppp.fs.counts = counts(fp, fu, fb, ncf);
    ppp.fs.pipeline = fs_off, ppp.fs.cf_bindings = cf_off;
    ppp.fs.unknown3 = fp.tex_units >= 4; // agx_state.c:3689
    ppp.output_size = vp.vs_slots;
    gpu::Vec<uint8_t> ppp_words;
    uint64_t ppp_va = 0;
    if (!desc::pack_ppp(ppp, ppp_words)) return fail(why, "PPP state");
    if (!upload(g, ppp_words.data(), ppp_words.size(), kDataAlign, false, ppp_va)) return fail(why, "out of pass memory");

    // VDM: vertex shader state, the PPP update and the draw
    desc::VdmState vs;
    vs.has_vs = vs.has_outputs = vs.has_vertex_unknown = true;
    // an index too large for the type never restarts (GL 4.6 section 10.3.6, as sw_pipe_geom.cc)
    const uint32_t imax = st.ib.index_bytes >= 4 ? ~0u : (1u << (8 * st.ib.index_bytes)) - 1u;
    vs.has_restart = d.indexed && st.ib.restart && st.ib.restart_index <= imax;
    vs.restart_index = st.ib.restart_index;
    vs.vs_counts = counts(vp, vu, vb, 0);
    vs.vs_pipeline = vs_off;
    vs.outputs1 = vs.outputs2 = vp.vs_slots;
    vs.flat_vertex = cull.flat_vertex;
    desc::Draw dr;
    if (!primitive(d.prim, dr.prim)) return fail(why, "primitive type");
    dr.count = d.count, dr.instances = d.instances;
    if (d.indexed) {
        const uint32_t ib = st.ib.index_bytes;
        const uint64_t skip = uint64_t{d.first} * ib;
        if (skip >= st.ib.mem.size) return fail(why, "index buffer range");
        dr.indexed = true, dr.restart = st.ib.restart;
        dr.index_size = ib == 1 ? desc::IndexSize::kU8 : ib == 2 ? desc::IndexSize::kU16 : desc::IndexSize::kU32;
        dr.index_buffer = g.va(g.ctx, st.ib.mem.vram) + skip;
        dr.index_buffer_bytes = static_cast<uint32_t>(align_up(st.ib.mem.size - skip, 4));
        dr.start = static_cast<uint32_t>(d.base_vertex);
    } else {
        dr.start = d.first;
    }
    if (!desc::vdm_state(vs, p.vdm) || !desc::vdm_ppp_update(ppp_va, static_cast<uint32_t>(ppp_words.size()), p.vdm) ||
        !desc::vdm_draw(dr, p.vdm))
        return fail(why, "VDM words");
    ++p.draws;
    if (vp.scratch_dwords > p.scratch_vs) p.scratch_vs = vp.scratch_dwords;
    if (fp.scratch_dwords > p.scratch_fs) p.scratch_fs = fp.scratch_dwords;
    return true;
}

} // namespace

bool pass_end(const Gpu& g, Pass& p, PassWords& w, const char** why) {
    if (!desc::vdm_terminate(p.vdm)) return fail(why, "out of memory");
    if (!upload(g, p.vdm.data(), p.vdm.size(), kDataAlign, false, w.vdm) ||
        !upload(g, p.scissors.data(), p.scissors.size(), kDataAlign, false, w.scissors) ||
        !upload(g, p.depth_bias.data(), p.depth_bias.size(), kDataAlign, false, w.depth_bias))
        return fail(why, "out of pass memory");

    // End-of-tile program: every target from the tile buffer through its PBE descriptor (agx_bg_eot.c:142-183)
    gpu::Vec<uint8_t> code;
    isa::Emitter e(code);
    uint32_t pbe_n = 0;
    for (uint32_t i = 0; i < p.ncolor; ++i)
        if (p.color[i].valid()) pbe_n = i + 1;
    uint64_t pbe_va = 0;
    uint8_t* pbe_cpu = nullptr;
    if (pbe_n && !g.alloc(g.ctx, uint64_t{pbe_n} * desc::kPbeBytes, kPbeAlign, false, pbe_va, pbe_cpu))
        return fail(why, "out of pass memory");
    // Layered: the layer as 16-bit coordinate, after a 0 when multisampled (agx_bg_eot.c:161-171, agx_compile.c:898-911)
    const bool layered = p.layers > 1, ms = p.samples > 1;
    const isa::TexDim dim = layered ? (ms ? isa::TexDim::k2DMsArray : isa::TexDim::k2DArray) : ms ? isa::TexDim::k2DMs : isa::TexDim::k2D;
    const uint32_t coord = layered ? 2 * kEotLayerReg : 0;
    if (layered && ms) e.mov_imm(isa::d16(coord), 0);
    if (layered) e.get_sr(isa::d16(coord + (ms ? 1 : 0)), isa::Sr::kLayerId);
    for (uint32_t i = 0; i < pbe_n; ++i) {
        if (!p.color[i].valid()) continue;
        fmt::Info fi;
        if (!fmt::info(p.color[i].fmt, fi)) return fail(why, "render target format");
        if (!pbe_desc(g, p.color[i], p.samples, p.layers, pbe_cpu + i * desc::kPbeBytes, why)) return false;
        e.mov_imm(isa::d32(kEotOffsetReg), p.tib.offset[i]);
        e.block_image_store(fi.tib, i, kEotOffsetReg, dim, coord);
    }
    e.stop();
    uint64_t code_va = 0, code_off = 0;
    if (code.failed()) return fail(why, "out of memory");
    if (!align_code(code)) return fail(why, "out of memory");
    if (!upload(g, code.data(), code.size(), kCodeAlign, true, code_va) || !usc_offset(g, code_va, code_off))
        return fail(why, "out of pass memory");
    gpu::Vec<uint8_t> words;
    desc::Usc u(words);
    if (pbe_n) u.texture(0, pbe_n, pbe_va);
    u.shared(tib_shared(p.tib));
    u.shader(code_off, false, desc::UscStage::kBackgroundEot);
    u.registers(2 * ((layered ? kEotLayerReg : kEotOffsetReg) + 1), false, false);
    u.no_preshader();
    if (!finish_usc(g, u, words, w.eot_usc, why)) return false;
    desc::Counts c;
    c.textures = pbe_n;
    desc::Pack err{nullptr, 0};
    w.eot_counts = desc::counts_word(c, &err);
    if (!err.ok) return fail(why, "end-of-tile counts");
    uint32_t targets = 0;
    for (uint32_t i = 0; i < p.ncolor; ++i)
        if (p.color[i].valid()) targets |= 1u << i;
    const uint32_t clear = p.clear & abi::kPipeClearColor ? targets : 0u;
    w.scratch_vs = p.scratch_vs, w.scratch_fs = p.scratch_fs, w.oq_slots = p.oq_slots;
    w.samples = p.samples, w.sample_bytes = p.tib.sample_bytes, w.sample_ctl = sample_positions_word(p.samples);
    w.process_empty_tiles = p.clear != 0 || p.blit.on; // agx_pipe.c:1404: a clear that is stored, every target is
    if (p.blit.on && !blit_background(g, p, w.bg_usc, w.bg_counts, why)) return false;
    return (p.blit.on || background(g, p, targets & ~clear, clear, w.bg_usc, w.bg_counts, why)) &&
           background(g, p, targets, 0, w.partial_bg_usc, w.partial_bg_counts, why) && zls(g, p, w.zls, why);
}

namespace {

bool cs_variant(const Gpu& g, const pp::State& st, Variant*& v, const char** why) {
    if (!st.cs || !st.cs_ir) return fail(why, "no compute shader");
    const sh::Module& m = *st.cs_ir;
    if (m.stage != sh::Stage::kCompute) return fail(why, "not a compute shader");
    const uint64_t threads = uint64_t{m.local_size[0]} * m.local_size[1] * m.local_size[2];
    if (!threads || threads > kMaxCsThreads || m.local_size[0] > kMaxCsThreads || m.local_size[1] > kMaxCsThreads ||
        m.local_size[2] > kMaxCsThreads)
        return fail(why, "workgroup size");
    if (m.shared_bytes > kMaxCsShared) return fail(why, "shared memory");
    Key k;
    k.img_slice = slice_images(st, pp::kStageCs);
    v = variant(g, *reinterpret_cast<Shader*>(st.cs), m, k, why);
    return v != nullptr;
}

// USC words of a compute launch (agx_state.c:2873-2995): threadgroup memory of the shader, stage 3
bool cs_usc(const Gpu& g, const Variant& v, const Uniforms& un, const Bindings& b, uint64_t& off, const char** why) {
    gpu::Vec<uint8_t> words;
    desc::Usc u(words);
    uint64_t code = 0;
    if (!usc_offset(g, v.code, code)) return fail(why, "shader outside the USC window");
    if (b.n) u.texture(0, b.n, b.tex), u.sampler(0, b.ns, b.samp);
    bind_uniforms(u, un);
    desc::Shared sh; // agx_usc.h:31-66
    sh.used = v.prog.local_bytes != 0;
    if (sh.used) sh.bytes_per_group = v.prog.local_bytes;
    u.shared(sh);
    u.shader(code, false, desc::UscStage::kCompute);
    u.registers(2 * v.prog.gprs, false, false, v.prog.scratch_dwords); // gallium's compute path: unk4 0
    u.no_preshader();
    return finish_usc(g, u, words, off, why);
}


// The vertex shader's stream output variant (SoKey) for this draw: stream 0, whole primitives; restart searches
// runs (1 + the steps for that many runs in run_steps)
bool so_variant(const Gpu& g, const pp::State& st, const pp::Draw& d, Variant*& v, const char** why, uint32_t runs = 1,
                bool adj = false) {
    const pp::StreamOut& so = st.so;
    if (!st.vs || !st.vs_ir) return fail(why, "no vertex shader");
    if (!so.nbuf || so.nbuf > abi::kPipeMaxStreamBuffers || so.ndecl > abi::kPipeMaxStreamDecls || (so.ndecl && !so.decl))
        return fail(why, "stream output state");
    if (d.indexed && st.ib.index_bytes != 1 && st.ib.index_bytes != 2 && st.ib.index_bytes != 4) return fail(why, "index size");
    Key k;
    if (!vs_key(st, *st.vs_ir, k, why)) return false;
    k.img_slice = slice_images(st, kStageVs);
    k.so.vpp = static_cast<uint8_t>(so_vpp(d.prim, adj));
    if (!k.so.vpp) return fail(why, "stream output of this topology");
    k.so.prim = d.prim, k.so.flat_first = st.rs.flags & abi::kPipeRsFlatFirst;
    k.so.index_bytes = static_cast<uint8_t>(d.indexed ? st.ib.index_bytes : 0), k.so.nbuf = static_cast<uint8_t>(so.nbuf);
    if (d.indexed && st.ib.restart) {
        uint32_t s = 0;
        while (s < 32 && (1u << s) < runs) ++s;
        k.so.run_steps = static_cast<uint8_t>(1 + s);
    }
    for (uint32_t b = 0; b < so.nbuf; ++b)
        if (so.buf[b].stream || !so.buf[b].stride || so.buf[b].stride % 4 || so.buf[b].mem.vram % 4)
            return fail(why, "stream output buffer");
    for (uint32_t i = 0; i < so.ndecl; ++i) {
        const pp::StreamDecl& sd = so.decl[i];
        if (sd.stream) return fail(why, "vertex streams");
        SoDecl o;
        o.sem = sd.sem, o.index = sd.index, o.first = sd.first, o.count = sd.count, o.buffer = sd.buffer, o.offset = sd.offset;
        if (!k.so.decls.push(o)) return fail(why, "out of memory");
    }
    v = variant(g, *reinterpret_cast<Shader*>(st.vs), *st.vs_ir, k, why);
    return v != nullptr;
}

// The first launch starts with the stream barrier; every launch ends with a full barrier and the terminate
bool cdm_append(const Gpu& g, ComputePass& p, const desc::CdmLaunch& l, const Program& cp, const char** why) {
    uint8_t blk[desc::kCdmBarrierBytes + desc::kCdmLaunchBytes + desc::kCdmBarrierBytes + desc::kCdmEndBytes];
    uint32_t n = 0;
    if (!p.tail) desc::pack_cdm_barrier(desc::kCdmBarrierStart, blk), n += desc::kCdmBarrierBytes;
    const uint32_t lb = desc::pack_cdm_launch(l, blk + n);
    if (!lb) return fail(why, "CDM launch");
    n += lb;
    desc::pack_cdm_barrier(desc::kCdmBarrierAll, blk + n), n += desc::kCdmBarrierBytes;
    desc::pack_cdm_terminate(blk + n);
    const uint32_t end = n;
    n += desc::kCdmEndBytes;
    uint64_t va = 0;
    uint8_t* cpu = nullptr;
    if (!g.alloc(g.ctx, n, kDataAlign, false, va, cpu)) return fail(why, "out of pass memory");
    __builtin_memcpy(cpu, blk, n);
    if (p.tail && !desc::pack_cdm_link(va, p.tail)) return fail(why, "CDM link");
    if (!p.tail) p.cdm = va;
    p.tail = cpu + end, ++p.dispatches;
    if (cp.scratch_dwords > p.scratch) p.scratch = cp.scratch_dwords;
    return true;
}

} // namespace

bool dispatch_supported(const Gpu& g, const pp::State& st, const pp::Dispatch& d, const char** why) {
    Variant* v = nullptr;
    (void)d;
    return cs_variant(g, st, v, why);
}

bool dispatch(const Gpu& g, ComputePass& p, const pp::State& st, const pp::Dispatch& d, const char** why) {
    Variant* v = nullptr;
    if (!cs_variant(g, st, v, why)) return false;
    const bool ind = d.indirect.size >= 12;
    if (!ind && (!d.groups[0] || !d.groups[1] || !d.groups[2])) return true;
    const Program& cp = v->prog;
    const sh::Module& m = *st.cs_ir;
    uint64_t grid = 0;
    if (ind) {
        grid = g.va(g.ctx, d.indirect.vram);
    } else {
        uint8_t words[12];
        for (uint32_t c = 0; c < 3; ++c) wr32(words + 4 * c, d.groups[c]);
        if (!upload(g, words, sizeof(words), 16, false, grid)) return fail(why, "out of pass memory");
    }
    Uniforms un;
    Bindings b;
    uint64_t off = 0;
    if (!upload_uniforms(g, st, pp::kStageCs, pp::Draw{}, cp, un, why, grid) ||
        !bind_textures(g, st, pp::kStageCs, cp.tex_units, cp.images, b, why) || !cs_usc(g, *v, un, b, off, why))
        return false;
    desc::CdmLaunch l;
    l.counts = counts(cp, un, b, 0), l.pipeline = off, l.indirect = ind ? grid : 0;
    for (uint32_t c = 0; c < 3; ++c) {
        l.local[c] = m.local_size[c];
        const uint64_t t = uint64_t{d.groups[c]} * m.local_size[c];
        if (!ind && t >> 32) return fail(why, "dispatch size");
        l.global[c] = static_cast<uint32_t>(t);
    }
    return cdm_append(g, p, l, cp, why);
}

bool restart_runs(const Gpu& g, const pp::State& st, const pp::Draw& d, gpu::Vec<SoRun>& runs, uint32_t& prims) {
    runs.clear(), prims = 0;
    const uint32_t ib = st.ib.index_bytes;
    if (ib != 1 && ib != 2 && ib != 4) return false;
    const uint8_t* src = g.cpu(g.ctx, st.ib.mem.vram);
    if (!src) return false;
    const uint32_t restart = st.ib.restart_index; // as fetched, not reduced to the type's bits
    uint64_t total = 0;
    uint32_t s = 0;
    for (uint32_t k = 0; k <= d.count; ++k) {
        bool end = k == d.count;
        if (!end) {
            // positions past the buffer read 0 (sw_pipe_geom.cc)
            const uint64_t off = (uint64_t{d.first} + k) * ib;
            uint32_t v = 0;
            if (off + ib <= st.ib.mem.size) v = ib == 1 ? src[off] : ib == 2 ? rd16(src + off) : rd32(src + off);
            end = v == restart;
        }
        if (!end) continue;
        if (const uint32_t n = so_prims(d.prim, k - s)) {
            if (!runs.push(SoRun{static_cast<uint32_t>(total), s, k - s, 0})) return false;
            total += n;
        }
        s = k + 1;
    }
    if (total >> 32) return false;
    prims = static_cast<uint32_t>(total);
    return true;
}

bool draw_prims(const Gpu& g, const pp::State& st, const pp::Draw& d, uint64_t& prims) {
    uint32_t n = so_prims(d.prim, d.count);
    if (d.indexed && st.ib.restart) {
        gpu::Vec<SoRun> runs;
        if (!restart_runs(g, st, d, runs, n)) return false;
    }
    prims = uint64_t{n} * d.instances;
    return true;
}

bool stream_out_supported(const Gpu& g, const pp::State& st, const pp::Draw& d, const char** why, bool adj) {
    Variant* v = nullptr;
    return so_variant(g, st, d, v, why, 1, adj);
}

// Whole primitives in instance order while they fit in every buffer after the vertices written (sw_pipe_geom.cc
// capture()), one launch of P vpp x instances threads
bool stream_out(const Gpu& g, ComputePass& p, const pp::State& st, const pp::Draw& d, SoResult& r, const char** why, bool adj) {
    r = SoResult{};
    Variant* v = nullptr;
    const bool restart = d.indexed && st.ib.restart;
    gpu::Vec<SoRun> runs;
    uint32_t prims = so_prims(d.prim, d.count);
    if (restart && !restart_runs(g, st, d, runs, prims)) return fail(why, "restart runs");
    if (!so_variant(g, st, d, v, why, static_cast<uint32_t>(runs.size()), adj)) return false;
    const Program& vp = v->prog;
    const uint32_t vpp = so_vpp(d.prim, adj);
    const uint64_t total = uint64_t{prims} * d.instances;
    const uint64_t done = st.so.vertices[0];
    uint64_t room = total;
    for (uint32_t b = 0; b < st.so.nbuf; ++b) {
        const uint64_t cap = st.so.buf[b].mem.size / st.so.buf[b].stride;
        const uint64_t fit = cap > done ? (cap - done) / vpp : 0;
        if (fit < room) room = fit;
    }
    r.generated = total, r.written = room, r.vertices = static_cast<uint32_t>(room * vpp);
    if (!room) return true;
    const uint64_t threads = (uint64_t{prims} * vpp + kSoGroup - 1) / kSoGroup * kSoGroup;
    if (threads >> 32 || room * vpp + done > 0xffffffffu) return fail(why, "stream output size");
    SoArgs a;
    a.prims = prims, a.written = static_cast<uint32_t>(room);
    if (restart) {
        a.runs = static_cast<uint32_t>(runs.size());
        if (!upload(g, runs.data(), runs.size() * sizeof(SoRun), 16, false, a.runs_va)) return fail(why, "out of pass memory");
    }
    for (uint32_t b = 0; b < st.so.nbuf; ++b) a.addr[b] = g.va(g.ctx, st.so.buf[b].mem.vram) + done * st.so.buf[b].stride;
    Uniforms un;
    Bindings bd;
    uint64_t off = 0;
    if (!upload_uniforms(g, st, kStageVs, d, vp, un, why, 0, 0, &a) ||
        !bind_textures(g, st, kStageVs, vp.tex_units, vp.images, bd, why) || !cs_usc(g, *v, un, bd, off, why))
        return false;
    desc::CdmLaunch l;
    l.counts = counts(vp, un, bd, 0), l.pipeline = off;
    l.local[0] = kSoGroup, l.local[1] = l.local[2] = 1;
    l.global[0] = static_cast<uint32_t>(threads), l.global[1] = d.instances, l.global[2] = 1;
    return cdm_append(g, p, l, vp, why);
}

// Blits through draws (Mesa util/u_blitter.c): a triangle over the destination from the vertex index and fragment
// programs that fetch the source texels: scaled colour (nearest, or bilinear as sw_pipe_blit.cc), depth (nearest,
// bilinear when converting), stencil one bit per draw by kill and REPLACE under a write mask
// (util_blitter_stencil_fallback), after a draw that zeroes the bits
namespace {

enum BlitFs : uint32_t { kBlitFloat, kBlitSint, kBlitUint, kBlitLinear, kBlitDepth, kBlitDepthLinear, kBlitBit, kBlitZero, kBlitFsCount };

} // namespace

struct BlitProgs {
    sh::Module vs, fs[kBlitFsCount];
    Shader* vsh = nullptr;
    Shader* fsh[kBlitFsCount] = {};
};

namespace {

// Constant buffer 0 of the fragment programs, nearest: c0 = (origin x, y, first x, y), c1 = (step x, y, rest x, y),
// c2 = (div x, y, stencil bit, 0) of pipe::blit_steps; bilinear: c0 = (a x, y, scale x, y) with source = a + scale
// FragCoord, c1 = (last texel x, y)
void blit_vs(sh::Module& m) {
    using sh::Op;
    m.stage = sh::Stage::kVertex;
    const uint32_t vid = m.input(sh::Sem::kVertexId, 0, sh::Interp::kSmooth, 0x1), pos = m.output(sh::Sem::kPosition);
    const uint32_t t = m.temp();
    // vertices 0, 1, 2 at (-1, -1), (3, -1), (-1, 3)
    m.emit(Op::kAnd, sh::rdst(t, 0x1), sh::isrc(vid, sh::swz_rep(0)), sh::msrc(m.imm_u(1, 1, 1, 1)));
    m.emit(Op::kUShr, sh::rdst(t, 0x2), sh::isrc(vid, sh::swz_rep(0)), sh::msrc(m.imm_u(1, 1, 1, 1)));
    m.emit(Op::kI2F, sh::rdst(t, 0x3), sh::rsrc(t));
    m.emit(Op::kMad, sh::odst(pos, 0x3), sh::rsrc(t), sh::msrc(m.imm_f(4, 4, 4, 4)), sh::msrc(m.imm_f(-1, -1, -1, -1)));
    m.emit(Op::kMov, sh::odst(pos, 0xc), sh::msrc(m.imm_f(0, 0, 0, 1)));
}

void blit_fs(sh::Module& m, BlitFs k) {
    using sh::Op;
    using sh::TexRet;
    m.stage = sh::Stage::kFragment;
    if (k == kBlitZero) return;
    const bool linear = k == kBlitLinear || k == kBlitDepthLinear;
    const TexRet ret = k == kBlitSint ? TexRet::kInt : k == kBlitUint || k == kBlitBit ? TexRet::kUint : TexRet::kFloat;
    m.cbuf(0, 3);
    m.sampler(0, sh::TexTarget::k2D, ret);
    const uint32_t fc = m.input(sh::Sem::kFragCoord, 0, sh::Interp::kNoPerspective, 0x3);
    const uint32_t o = k == kBlitBit ? ~0u : m.output(k == kBlitDepth || k == kBlitDepthLinear ? sh::Sem::kDepth : sh::Sem::kColor);
    const uint32_t zero = m.imm_u(0, 0, 0, 0);
    const sh::Src c0 = sh::csrc(0, 0), c1 = sh::csrc(0, 1), c2 = sh::csrc(0, 2);
    auto txf = [&](uint32_t dst, uint32_t coords) {
        sh::Inst& i = m.emit(Op::kTxf, sh::rdst(dst), sh::rsrc(coords), sh::msrc(zero));
        i.unit = 0, i.target = sh::TexTarget::k2D;
    };
    if (!linear) {
        const uint32_t t = m.temp(), v = m.temp();
        m.emit(Op::kF2I, sh::rdst(t, 0x3), sh::isrc(fc));
        m.emit(Op::kISub, sh::rdst(t, 0x3), sh::rsrc(t), c0);
        m.emit(Op::kIAbs, sh::rdst(t, 0x3), sh::rsrc(t));
        m.emit(Op::kIMul, sh::rdst(t, 0x3), sh::rsrc(t), c1);
        m.emit(Op::kIAdd, sh::rdst(t, 0x3), sh::rsrc(t), sh::swizzled(c1, sh::swz(2, 3, 2, 3)));
        m.emit(Op::kUDiv, sh::rdst(t, 0x3), sh::rsrc(t), c2);
        m.emit(Op::kIAdd, sh::rdst(t, 0x3), sh::rsrc(t), sh::swizzled(c0, sh::swz(2, 3, 2, 3)));
        m.emit(Op::kMov, sh::rdst(t, 0xc), sh::msrc(zero));
        txf(v, t);
        if (k == kBlitBit) {
            m.emit(Op::kUShr, sh::rdst(v, 0x1), sh::rsrc(v, sh::swz_rep(0)), sh::swizzled(c2, sh::swz_rep(2)));
            m.emit(Op::kAnd, sh::rdst(v, 0x1), sh::rsrc(v, sh::swz_rep(0)), sh::msrc(m.imm_u(1, 1, 1, 1)));
            m.emit(Op::kIEq, sh::rdst(v, 0x1), sh::rsrc(v, sh::swz_rep(0)), sh::msrc(zero));
            m.emit(Op::kKill, sh::Dst{}, sh::rsrc(v, sh::swz_rep(0)));
        } else {
            m.emit(Op::kMov, sh::odst(o, k == kBlitDepth ? 0x1 : sh::kMaskAll), sh::rsrc(v));
        }
        return;
    }
    // sw_pipe_blit.cc: u = source - 0.5, texels floor(u) and + 1 clamped to the edge, weights u - floor(u)
    const uint32_t u = m.temp(), lo = m.temp(), w = m.temp(), i0 = m.temp(), i1 = m.temp(), q = m.temp();
    const uint32_t t00 = m.temp(), t10 = m.temp(), t01 = m.temp(), t11 = m.temp(), top = m.temp(), bot = m.temp();
    sh::Inst& mul = m.emit(Op::kMul, sh::rdst(u, 0x3), sh::isrc(fc), sh::swizzled(c0, sh::swz(2, 3, 2, 3)));
    mul.exact = true;
    sh::Inst& add = m.emit(Op::kAdd, sh::rdst(u, 0x3), sh::rsrc(u), c0);
    add.exact = true;
    m.emit(Op::kAdd, sh::rdst(u, 0x3), sh::rsrc(u), sh::msrc(m.imm_f(-0.5f, -0.5f, -0.5f, -0.5f)));
    m.emit(Op::kFloor, sh::rdst(lo, 0x3), sh::rsrc(u));
    m.emit(Op::kAdd, sh::rdst(w, 0x3), sh::rsrc(u), sh::neg(sh::rsrc(lo)));
    m.emit(Op::kF2I, sh::rdst(i0, 0x3), sh::rsrc(lo));
    m.emit(Op::kIAdd, sh::rdst(i1, 0x3), sh::rsrc(i0), sh::msrc(m.imm_u(1, 1, 1, 1)));
    const uint32_t ends[2] = {i0, i1};
    for (uint32_t r : ends) {
        m.emit(Op::kIMax, sh::rdst(r, 0x3), sh::rsrc(r), sh::msrc(zero));
        m.emit(Op::kIMin, sh::rdst(r, 0x3), sh::rsrc(r), c1);
        m.emit(Op::kMov, sh::rdst(r, 0xc), sh::msrc(zero));
    }
    auto at = [&](uint32_t dst, uint32_t xs, uint32_t ys) {
        m.emit(Op::kMov, sh::rdst(q, 0x1), sh::rsrc(xs, sh::swz_rep(0)));
        m.emit(Op::kMov, sh::rdst(q, 0x2), sh::rsrc(ys, sh::swz_rep(1)));
        m.emit(Op::kMov, sh::rdst(q, 0xc), sh::msrc(zero));
        txf(dst, q);
    };
    at(t00, i0, i0), at(t10, i1, i0), at(t01, i0, i1), at(t11, i1, i1);
    // top = t00 + (t10 - t00) wx, bot alike, top + (bot - top) wy, unfused as sw_pipe computes them
    const uint32_t diff = m.temp(), res = m.temp();
    auto lerp = [&](uint32_t d, uint32_t a, uint32_t b, uint8_t c) {
        m.emit(Op::kAdd, sh::rdst(diff), sh::rsrc(b), sh::neg(sh::rsrc(a))).exact = true;
        m.emit(Op::kMul, sh::rdst(diff), sh::rsrc(diff), sh::rsrc(w, sh::swz_rep(c))).exact = true;
        m.emit(Op::kAdd, sh::rdst(d), sh::rsrc(diff), sh::rsrc(a)).exact = true;
    };
    lerp(top, t00, t10, 0), lerp(bot, t01, t11, 0), lerp(res, top, bot, 1);
    m.emit(Op::kMov, sh::odst(o, k == kBlitDepthLinear ? 0x1 : sh::kMaskAll), sh::rsrc(res));
}

BlitProgs* blit_progs_make() {
    BlitProgs* b = usr::make<BlitProgs>();
    if (!b) return nullptr;
    blit_vs(b->vs);
    bool ok = !b->vs.failed() && sh::validate(b->vs, nullptr) && (b->vsh = shader_create(b->vs));
    for (uint32_t k = 0; ok && k < kBlitFsCount; ++k) {
        blit_fs(b->fs[k], static_cast<BlitFs>(k));
        ok = !b->fs[k].failed() && sh::validate(b->fs[k], nullptr) && (b->fsh[k] = shader_create(b->fs[k]));
    }
    if (ok) return b;
    // shaders hold no code before their first draw
    if (b->vsh) usr::destroy(b->vsh);
    for (Shader* s : b->fsh)
        if (s) usr::destroy(s);
    usr::destroy(b);
    return nullptr;
}

// A surface as a texture of its single level and layer (the source of the blit draws)
bool surface_tex(const pp::Surface& s, pp::Texture& t) {
    t = pp::Texture{};
    t.mem = s.mem, t.fmt = s.fmt;
    if ((s.samples ? s.samples : 1) > 1 || s.target == abi::PipeTexTarget::k3D) return false;
    if (s.driver_zs) {
        t.driver_zs = true, t.width = s.width, t.height = s.height, t.pitch = s.pitch;
    } else if (gpu_layout(s)) {
        t.driver_layout = true, t.width = s.tex_width, t.height = s.tex_height, t.depth = s.depth, t.levels = s.levels;
        t.base_level = t.max_level = s.level, t.first_layer = s.layer, t.layers = 1;
    } else {
        t.width = s.width, t.height = s.height, t.pitch = s.pitch;
    }
    return true;
}

} // namespace

void blit_progs_destroy(const Gpu& g, BlitProgs* b) {
    if (!b) return;
    shader_destroy(g, b->vsh);
    for (Shader* s : b->fsh) shader_destroy(g, s);
    usr::destroy(b);
}

bool blit_needs_draws(const pp::Blit& b) { return b.mask != abi::kPipeBlitColor || !pp::unscaled(b); }

bool pass_blit_draws(const Gpu& g, BlitProgs*& progs, const pp::Surface& ds, const pp::Surface& ss, const pp::Blit& b,
                     Pass& p, bool& empty, const char** why) {
    empty = false;
    const bool color = b.mask == abi::kPipeBlitColor, depth = b.mask & abi::kPipeBlitDepth, stencil = b.mask & abi::kPipeBlitStencil;
    if (color == (depth || stencil) || (b.mask & ~(abi::kPipeBlitColor | abi::kPipeBlitDepth | abi::kPipeBlitStencil)))
        return fail(why, "blit mask");
    const uint32_t dn = ds.samples ? ds.samples : 1, sn = ss.samples ? ss.samples : 1;
    if (dn > 1 || sn > 1 || ds.layers != 1 || ss.layers != 1) return fail(why, "blit draw samples or layers");
    if (ds.mem.vram < ss.mem.vram + ss.mem.size && ss.mem.vram < ds.mem.vram + ds.mem.size) return fail(why, "overlapping blit");
    const bool linear = b.filter == abi::PipeFilter::kLinear && !pp::unscaled(b);
    BlitFs fsk = kBlitFloat;
    if (color) {
        fmt::Info di, si;
        if (!fmt::info(ds.fmt, di) || !fmt::info(ss.fmt, si) || !di.renderable) return fail(why, "blit format");
        const bool di_int = pp::fmt_is_integer(ds.fmt), si_int = pp::fmt_is_integer(ss.fmt);
        if (di_int != si_int) return fail(why, "blit between integer and other formats");
        fsk = si_int ? (si.type == desc::TexType::kSint ? kBlitSint : kBlitUint) : linear ? kBlitLinear : kBlitFloat;
    } else {
        // sw_pipe_blit.cc: depth converts and filters, stencil only between formats with stencil and nearest
        if (!zs_fmt(ds.fmt) || !zs_fmt(ss.fmt)) return fail(why, "blit format");
        auto has_depth = [](PipeFmt f) { return pp::fmt_info(f).kind == pp::kDepth && f != PipeFmt::kS8Uint; };
        if (depth && (!has_depth(ds.fmt) || !has_depth(ss.fmt))) return fail(why, "depth blit format");
        const bool zconv = depth && (ds.fmt != ss.fmt || b.filter == abi::PipeFilter::kLinear);
        auto has_stencil = [](PipeFmt f) { return pp::fmt_has_stencil(f) || f == PipeFmt::kS8Uint; };
        if (stencil && (!has_stencil(ds.fmt) || !has_stencil(ss.fmt) || (zconv && linear)))
            return fail(why, "stencil blit format");
        fsk = linear && zconv ? kBlitDepthLinear : kBlitDepth;
    }
    const pp::BlitSpan bx = pp::blit_span(b, 0, ds.width, ss.width), by = pp::blit_span(b, 1, ds.height, ss.height);
    if (bx.empty() || by.empty()) return empty = true;
    if (!progs && !(progs = blit_progs_make())) return fail(why, "blit programs");
    const BlitProgs& bp = *progs;
    pp::State* st = usr::make<pp::State>();
    if (!st) return fail(why, "out of memory");
    // Constants: integer steps of nearest blits, the source coordinate of bilinear ones (sw_pipe_blit.cc BlitAxis)
    uint32_t cw[12] = {};
    if (fsk == kBlitLinear || fsk == kBlitDepthLinear) {
        for (uint32_t a = 0; a < 2; ++a) {
            const double d0 = b.dst[a], d1 = b.dst[a + 2], s0 = b.src[a], s1 = b.src[a + 2], scale = (s1 - s0) / (d1 - d0);
            const float fa = static_cast<float>(s0 - d0 * scale), fs = static_cast<float>(scale);
            __builtin_memcpy(&cw[a], &fa, 4), __builtin_memcpy(&cw[2 + a], &fs, 4);
            cw[4 + a] = (a ? ss.height : ss.width) - 1;
        }
    } else {
        const pp::BlitSteps sx = pp::blit_steps(b, 0, bx.p0, bx.p1, ss.width), sy = pp::blit_steps(b, 1, by.p0, by.p1, ss.height);
        cw[0] = static_cast<uint32_t>(sx.origin), cw[1] = static_cast<uint32_t>(sy.origin);
        cw[2] = static_cast<uint32_t>(sx.first), cw[3] = static_cast<uint32_t>(sy.first);
        cw[4] = sx.step, cw[5] = sy.step, cw[6] = sx.rest, cw[7] = sy.rest, cw[8] = sx.div, cw[9] = sy.div;
    }
    pp::State& s = *st;
    s.vs = reinterpret_cast<pp::Shader*>(bp.vsh), s.vs_ir = &bp.vs;
    s.vp = {0, 0, static_cast<float>(ds.width), static_cast<float>(ds.height), 0.0f, 1.0f};
    s.scissor_en = true, s.scissor = {bx.p0, by.p0, bx.p1 - bx.p0, by.p1 - by.p0};
    s.rs.flags |= abi::kPipeRsDepthClamp;
    pp::Draw d;
    d.count = 3;
    pp::TexBinding& tb = s.tex[pp::kStageFs][0];
    bool ok = surface_tex(ss, tb.tex);
    s.cb[pp::kStageFs][0].cpu = reinterpret_cast<const uint8_t*>(cw), s.cb[pp::kStageFs][0].bytes = sizeof(cw);
    auto draw_fs = [&](BlitFs k) {
        s.fs = reinterpret_cast<pp::Shader*>(bp.fsh[k]), s.fs_ir = &bp.fs[k];
        return draw(g, p, s, d, why);
    };
    if (!ok) {
        fail(why, "blit source");
    } else if (color) {
        s.ncolor = 1, s.color[0] = ds;
        ok = pass_begin(s, p, why) && draw_fs(fsk);
    } else {
        s.zs = ds;
        ok = pass_begin(s, p, why);
        if (ok && depth) {
            s.ds.depth_test = s.ds.depth_write = true, s.ds.depth_func = abi::PipeCompare::kAlways;
            ok = draw_fs(fsk);
            s.ds.depth_test = s.ds.depth_write = false;
        }
        if (ok && stencil) {
            tb.tex.stencil = true;
            s.ds.stencil = true;
            pp::Stencil z;
            z.func = abi::PipeCompare::kAlways, z.zpass = abi::PipeStencilOp::kReplace, z.ref = 0, z.writemask = 0xff;
            s.ds.front = s.ds.back = z;
            ok = draw_fs(kBlitZero);
            z.ref = 0xff;
            for (uint32_t bit = 0; ok && bit < 8; ++bit) {
                z.writemask = static_cast<uint8_t>(1u << bit), cw[10] = bit;
                s.ds.front = s.ds.back = z;
                ok = draw_fs(kBlitBit);
            }
        }
    }
    usr::destroy(st);
    return ok;
}

} // namespace fb::apple_agx::enc
