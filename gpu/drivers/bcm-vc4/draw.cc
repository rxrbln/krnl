// VideoCore IV draws: shader variants, uniform streams, vertex records and primitives
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/mem.h"
#include "core/util/fallback_geom.h"
#include "core/util/prim_convert.h"
#include "drivers/bcm-vc4/pipe.h"
#include "drivers/bcm-vc4/qpu.h"
#include "drivers/bcm-vc4/state.h"
#include "drivers/bcm-vc4/texture.h"

namespace fb::vc4 {

namespace P = gpu::pipe;
namespace S = gpu::shader;
using abi::PipePrim;

namespace {

constexpr uint32_t kStageVs = 0, kStageFs = 1;
constexpr uint32_t kMaxVertices = 65535;  // the binner counts in 16 bits, also without indices (GFXH-515)
constexpr uint32_t kMaxStride = 255;
constexpr uint32_t kCodeSlack = 64;       // behind the last instruction, a line of the instruction cache
constexpr uint32_t kMaxFlat = 32;

uint32_t fbits(float f) { return __builtin_bit_cast(uint32_t, f); }

struct Variant {
    bool coord = false;
    FsKey fs;                       // fragment shaders
    gpu::Vec<VaryingSlot> varyings; // vertex shaders
    bool point_size = false, clip_half_z = false;
    abi::PipeFmt attr[kMaxAttribs] = {};
    Program prog;
    Bo code;
};

struct ShaderObj {
    S::Stage stage = S::Stage::kVertex;
    gpu::Vec<Variant*> variants;
    // draws the CPU has to prepare: the program for it and the one that passes the vertices on
    S::interp::Program* cpu = nullptr;
    S::Module pass_ir;
    ShaderObj* pass = nullptr;
};
ShaderObj* obj(P::Shader* s) { return reinterpret_cast<ShaderObj*>(s); }

bool no(const char* why, uint32_t val = FbDev::kPipeNoReasonVal) { return pipe_decline(*g_pipe.fb, why, val); }

bool upload(Variant& v) {
    const uint32_t n = static_cast<uint32_t>(v.prog.code.size());
    if (!n || !bo_alloc(*g_pipe.dev, n * 8 + kCodeSlack, v.code)) return false;
    uint64_t* dst = reinterpret_cast<uint64_t*>(v.code.cpu);
    for (uint32_t i = 0; i < n; ++i) qpu::store(dst + i, v.prog.code[i]);
    __builtin_memset(v.code.cpu + n * 8, 0, kCodeSlack);
    return true;
}

void free_variant(Variant* v) {
    if (!v) return;
    bo_free(*g_pipe.dev, v->code);
    gpu::destroy(v);
}

Variant* built(ShaderObj& o, Variant* v, bool ok, const char* why) {
    if (ok && upload(*v) && o.variants.push(v)) return v;
    free_variant(v);
    no(why ? why : "no memory for a shader");
    return nullptr;
}

Variant* fs_variant(ShaderObj& o, const S::Module& ir, const FsKey& k) {
    for (Variant* v : o.variants)
        if (!__builtin_memcmp(&v->fs, &k, sizeof k)) return v;
    Variant* v = gpu::make<Variant>();
    if (!v) return nullptr;
    __builtin_memcpy(static_cast<void*>(&v->fs), &k, sizeof k);
    const char* why = nullptr;
    const bool ok = compile_fs(ir, k, v->prog, &why);
    return built(o, v, ok, why);
}

Variant* vs_variant(ShaderObj& o, const S::Module& ir, const VsKey& k, bool coord) {
    for (Variant* v : o.variants) {
        if (v->coord != coord || v->point_size != k.point_size || v->clip_half_z != k.clip_half_z || v->varyings.size() != k.num_varyings) continue;
        if (__builtin_memcmp(v->attr, k.attr, sizeof k.attr)) continue;
        bool same = true;
        for (uint32_t i = 0; same && i < k.num_varyings; ++i) {
            const VaryingSlot &a = v->varyings[i], &b = k.varyings[i];
            same = a.sem == b.sem && a.index == b.index && a.comp == b.comp;
        }
        if (same) return v;
    }
    Variant* v = gpu::make<Variant>();
    if (!v) return nullptr;
    v->coord = coord, v->point_size = k.point_size, v->clip_half_z = k.clip_half_z;
    __builtin_memcpy(v->attr, k.attr, sizeof k.attr);
    const char* why = nullptr;
    const bool ok = v->varyings.append(k.varyings, k.num_varyings) && compile_vs(ir, k, coord, v->prog, &why);
    return built(o, v, ok, why);
}

// ---- textures and uniforms

struct Unit {
    bool set = false;
    TexWords w;
    View view;
    uint32_t width = 0, height = 0;
};

struct Ctx {
    const P::State& st;
    Unit unit[kMaxUnits];
    uint32_t cbuf[2][P::kMaxCbufs] = {}; // addresses of constants copied to job memory
    uint32_t stipple = 0;
};

// The declared units: their words for the uniforms and what the shader has to know
bool textures(Ctx& c, const S::Module& ir, FsKey& k) {
    for (const S::Sampler& s : ir.samplers) {
        if (s.unit >= kMaxUnits) return no("texture unit", s.unit);
        const P::TexBinding& b = c.st.tex[kStageFs][s.unit];
        Unit& u = c.unit[s.unit];
        TexKey& tk = k.tex[s.unit];
        Layout l;
        u.set = true;
        if (!b.bound()) { // reads (0, 0, 0, 1)
            uint8_t* cpu = nullptr;
            uint32_t gpu = 0;
            if (!g_pipe.arena.alloc(*g_pipe.dev, 64, kPage, cpu, gpu)) return no("job memory");
            u.w.p0 = gpu, u.w.p1 = 1u << 20 | 1u << 8, u.w.p2 = 1u << 30;
            u.width = u.height = 1;
            tk.swizzle[0] = tk.swizzle[1] = tk.swizzle[2] = 4, tk.swizzle[3] = 5;
            continue;
        }
        const Format f = format(b.tex.fmt);
        const bool native = b.tex.driver_layout || b.tex.driver_zs || b.tex.tiling;
        if (!native || b.tex.stencil || !tex_layout(b.tex, l)) return no("texture", pipe_ev(b.tex.fmt));
        const uint32_t gpu = gpu_addr(b.tex.mem.vram, l.bytes);
        if (!gpu || (gpu & (b.tex.tiling == kRasterTexels ? 3u : kPage - 1)) || b.tex.mem.size < l.bytes) return no("texture memory");
        batch_uses(b.tex.mem.vram, l.bytes, false);
        u.view = tex_view(l, b);
        u.w = tex_words(l, f, b, u.view, gpu);
        u.width = b.tex.width, u.height = b.tex.height;
        tex_key(f, b, u.view, tk);
    }
    return true;
}

const uint8_t* cbuf_cpu(const P::CBuf& cb, uint32_t& bytes) {
    bytes = cb.cpu ? cb.bytes : static_cast<uint32_t>(cb.mem.size);
    return cb.cpu || !cb.mem.size ? cb.cpu : cpu_addr(cb.mem.vram, cb.mem.size);
}

bool cbuf_addr(Ctx& c, uint32_t stage, uint32_t i, uint32_t& out) {
    if (i >= P::kMaxCbufs) return false;
    if (!c.cbuf[stage][i]) {
        const P::CBuf& cb = c.st.cb[stage][i];
        const uint32_t need = 16;
        uint32_t bytes = 0;
        const uint8_t* src = cbuf_cpu(cb, bytes);
        const uint32_t size = ((bytes > need ? bytes : need) + 15u) & ~15u;
        uint8_t* cpu = nullptr;
        if (!g_pipe.arena.alloc(*g_pipe.dev, size, 16, cpu, c.cbuf[stage][i])) return no("job memory");
        if (src) __builtin_memcpy(cpu, src, bytes);
        else bytes = 0;
        __builtin_memset(cpu + bytes, 0, size - bytes);
    }
    out = c.cbuf[stage][i];
    return true;
}

uint32_t blend_byte(float v) { return v >= 1.0f ? 255u : v > 0.0f ? static_cast<uint32_t>(v * 255.0f + 0.5f) : 0u; }

// n words for the stream of a program at addr
bool uniforms(Ctx& c, const Program& p, uint32_t stage, const StencilWords& stencil, uint32_t& addr) {
    const uint32_t n = static_cast<uint32_t>(p.uniforms.size());
    uint8_t* cpu = nullptr;
    if (!g_pipe.arena.alloc(*g_pipe.dev, (n ? n : 1) * 4, 16, cpu, addr)) return no("job memory");
    const P::State& st = c.st;
    uint32_t cached = ~0u, cbytes = 0;
    const uint8_t* cdata = nullptr;
    const uint32_t red = format(g_pipe.batch.drawn.fmt).red_byte;
    for (uint32_t i = 0; i < n; ++i) {
        const Uniform& un = p.uniforms[i];
        uint32_t v = un.value;
        using K = UniformKind;
        const Unit& t = c.unit[un.a < kMaxUnits ? un.a : 0];
        const P::Sampler& smp = st.tex[kStageFs][un.a < kMaxUnits ? un.a : 0].samp;
        switch (un.kind) {
        case K::kConstant: break;
        case K::kStreamAddr: v = addr; break;
        case K::kCbufWord:
            if (un.a >= P::kMaxCbufs) return false;
            if (cached != un.a) cached = un.a, cdata = cbuf_cpu(st.cb[stage][un.a], cbytes);
            if (cdata && uint64_t{un.b} + 4 <= cbytes) { // words of the client in CPU order, those of a buffer little endian
                __builtin_memcpy(&v, cdata + un.b, 4);
                if (!st.cb[stage][un.a].cpu) v = abi::le32_to_cpu(v);
            } else {
                v = 0;
            }
            break;
        case K::kCbufAddr:
            if (!cbuf_addr(c, stage, un.a, v)) return false;
            v += un.b;
            break;
        case K::kTexP0: v = t.w.p0; break;
        case K::kTexP1: v = t.w.p1; break;
        case K::kTexP2: v = t.w.p2 | un.value; break;
        case K::kTexBorder: v = t.w.border; break;
        case K::kTexScaleX: v = fbits(1.0f / static_cast<float>(t.width ? t.width : 1)); break;
        case K::kTexScaleY: v = fbits(1.0f / static_cast<float>(t.height ? t.height : 1)); break;
        case K::kTexLodBias: v = fbits(smp.lod_bias); break;
        case K::kTexLevel: v = fbits(static_cast<float>(t.view.rebased ? 0 : t.view.base)); break;
        // without a base level the LOD counts from level 0, whose size this is
        case K::kTexSizeX: v = fbits(static_cast<float>(t.view.rebased ? t.width >> t.view.base : t.width)); break;
        case K::kTexSizeY: v = fbits(static_cast<float>(t.view.rebased ? t.height >> t.view.base : t.height)); break;
        case K::kTexLodLow: {
            const float base = static_cast<float>(t.view.rebased ? 0 : t.view.base);
            // below level 0 the magnification filter takes over
            v = fbits(smp.min_lod > 0.0f ? base + smp.min_lod : base > 0.0f ? base : -32.0f);
            break;
        }
        case K::kTexLodHigh: {
            const float base = static_cast<float>(t.view.rebased ? 0 : t.view.base), last = static_cast<float>(t.view.last - t.view.base);
            const float most = smp.max_lod < smp.min_lod ? smp.min_lod : smp.max_lod;
            v = fbits(base + (most < last ? (most > 0.0f ? most : 0.0f) : last));
            break;
        }
        case K::kViewportXScale: v = fbits(st.vp.w * 0.5f * 16.0f); break;
        case K::kViewportYScale: v = fbits(st.vp.h * 0.5f * 16.0f); break;
        case K::kViewportZScale: { float o; v = fbits(viewport_z(st, o)); break; }
        case K::kViewportZOffset: { float o; viewport_z(st, o), v = fbits(o); break; }
        case K::kFragCoordYScale: case K::kFragCoordYOffset: {
            const P::CoordRows r = P::coord_rows(st.rs.flags, st.rs.coord_row, g_pipe.batch.frame.height);
            v = fbits(un.kind == K::kFragCoordYScale ? r.scale : r.offset);
            break;
        }
        case K::kBlendColor:
            v = blend_byte(st.blend_color[0]) << 8 * red | blend_byte(st.blend_color[1]) << 8 | blend_byte(st.blend_color[2]) << 8 * (2 - red) |
                blend_byte(st.blend_color[3]) << 24;
            break;
        case K::kBlendAlpha: v = blend_byte(st.blend_color[3]) * 0x01010101u; break;
        case K::kStippleAddr: v = c.stipple; break;
        case K::kStencil: v = stencil.word[un.a < 3 ? un.a : 0]; break;
        }
        abi::wr_le32(cpu + size_t{i} * 4, v);
    }
    return true;
}

// ---- vertices

struct Source {
    uint32_t addr = 0, stride = 0, bytes = 0;
    uint64_t size = 0; // from addr on
    const uint8_t* cpu = nullptr; // set for strides the records cannot hold
};

// Per location: where its vertices are
struct Vertices {
    Source src[kMaxAttribs];
    uint8_t used = 0; // locations with a record
    uint32_t max_index = 0;
};

bool attributes(const P::State& st, VsKey& k, Vertices& v) {
    uint8_t* consts = nullptr;
    uint32_t gpu = 0;
    if (!g_pipe.arena.alloc(*g_pipe.dev, kMaxAttribs * 16, 16, consts, gpu)) return no("job memory");
    for (uint32_t l = 0; l < kMaxAttribs; ++l) {
        for (uint32_t w = 0; w < 4; ++w) abi::wr_le32(consts + l * 16 + w * 4, st.attrib_value[l][w]);
        v.src[l] = {gpu + l * 16, 0, 16, 16, nullptr};
        k.attr[l] = abi::PipeFmt::kNone;
    }
    for (uint32_t i = 0; i < st.nattrib; ++i) {
        const P::Attrib& a = st.attrib[i];
        const P::VertexBuffer& vb = st.vb[a.slot];
        Source& s = v.src[a.location];
        const uint32_t bytes = P::fmt_info(a.fmt).bytes;
        k.attr[a.location] = a.fmt;
        if (vb.mem.size < uint64_t{a.offset} + bytes) { // nothing to read: zeros
            __builtin_memset(consts + a.location * 16, 0, 16);
            k.attr[a.location] = abi::PipeFmt::kNone;
            continue;
        }
        s.size = vb.mem.size - a.offset, s.stride = vb.stride, s.bytes = bytes;
        s.addr = gpu_addr(vb.mem.vram + a.offset, s.size);
        if (!s.addr) return no("vertex buffer");
        const SysBo* b = batch_uses(vb.mem.vram, vb.mem.size, false);
        if (b && b->write_seq > g_pipe.batch.bin_after) g_pipe.batch.bin_after = b->write_seq;
        if (s.stride > kMaxStride && !(s.cpu = cpu_addr(vb.mem.vram + a.offset, s.size))) return no("vertex stride", s.stride);
    }
    return true;
}

struct DrawShaders {
    Variant *fs = nullptr, *vs = nullptr, *cs = nullptr;
    uint32_t fs_u = 0, vs_u = 0, cs_u = 0;
};

// Shader state for vertices from `bias` on, of which the draw uses the first n
bool shader_state(const DrawShaders& s, Vertices& v, int64_t bias, uint32_t n, uint32_t& max_index) {
    cl::List l;
    cl::ShaderRecord r;
    const Program &fp = s.fs->prog, &vp = s.vs->prog, &cp = s.cs->prog;
    r.single_threaded = !fp.threaded, r.point_size = vp.point_size, r.varyings = static_cast<uint32_t>(fp.fs_inputs.size());
    r.fs = {s.fs->code.gpu, s.fs_u}, r.vs = {s.vs->code.gpu, s.vs_u}, r.cs = {s.cs->code.gpu, s.cs_u};
    cl::Attrib rec[kMaxAttribs];
    uint32_t count = 0;
    max_index = kMaxVertices;
    for (uint32_t a = 0; a < kMaxAttribs; ++a) {
        const uint32_t vw = vp.attr_words[a], cw = cp.attr_words[a];
        if (!vw && !cw) continue;
        const Source& src = v.src[a];
        cl::Attrib& at = rec[count];
        at.bytes = (vw > cw ? vw : cw) * 4;
        at.addr = src.addr, at.stride = src.stride;
        if (src.stride) {
            const int64_t skip = bias * src.stride;
            // offsets before the buffer happen with a base vertex: only the vertices drawn have to lie inside
            if (skip >= 0 ? static_cast<uint64_t>(skip) + src.bytes > src.size : false) return no("vertices outside the buffer");
            const uint64_t last = static_cast<uint64_t>(static_cast<int64_t>(src.size) - src.bytes - skip) / src.stride;
            if (src.cpu) { // packed for this draw
                const uint32_t words = (src.bytes + 3) / 4 * 4;
                uint8_t* cpu = nullptr;
                if (!g_pipe.arena.alloc(*g_pipe.dev, n * words, 16, cpu, at.addr)) return no("job memory");
                for (uint32_t i = 0; i < n; ++i) {
                    const int64_t from = skip + int64_t{i} * src.stride;
                    if (from >= 0 && i <= last) __builtin_memcpy(cpu + size_t{i} * words, src.cpu + from, src.bytes);
                    else __builtin_memset(cpu + size_t{i} * words, 0, words);
                }
                at.stride = words;
            } else {
                at.addr = static_cast<uint32_t>(src.addr + skip);
            }
            if (last < max_index) max_index = static_cast<uint32_t>(last);
        }
        at.vs_offset = r.vs.attrib_bytes, at.cs_offset = r.cs.attrib_bytes;
        if (vw) r.vs.attribs |= 1u << count, r.vs.attrib_bytes += at.bytes;
        if (cw) r.cs.attribs |= 1u << count, r.cs.attrib_bytes += at.bytes;
        ++count;
    }
    cl::shader_record(l, r);
    for (uint32_t i = 0; i < count; ++i) cl::attrib(l, rec[i]);
    uint8_t* cpu = nullptr;
    uint32_t gpu = 0;
    if (!l.ok() || !count || !g_pipe.arena.alloc(*g_pipe.dev, l.size(), cl::kRecordAlign, cpu, gpu)) return no("job memory");
    __builtin_memcpy(cpu, l.data(), l.size());
    cl::gl_shader_state(g_pipe.batch.bcl, gpu, count);
    return true;
}

bool hw_prim(PipePrim p) { return p <= PipePrim::kTriangleFan; } // the packets have the numbers of GL

uint32_t least_vertices(PipePrim p) {
    switch (p) {
    case PipePrim::kPoints: return 1;
    case PipePrim::kLines: case PipePrim::kLineLoop: case PipePrim::kLineStrip: return 2;
    case PipePrim::kQuads: case PipePrim::kQuadStrip: return 4;
    default: return 3;
    }
}

struct Emit {
    const DrawShaders& s;
    Vertices& v;
};

// One more primitive packet; batch_use() left room for those of a draw as long as it has no more than that
bool counted() { return ++g_pipe.batch.draws <= kDrawLimit || no("primitive lists of a draw"); }

// Vertices [first, first + count) of a primitive the hardware has; false in *split: they need indices
bool emit_arrays(Emit& e, PipePrim prim, uint32_t first, uint32_t count, bool& split) {
    cl::List& bcl = g_pipe.batch.bcl;
    split = true;
    // vertices a piece shares with the one before, and the multiple its length has to be
    uint32_t shared = 0, unit = 1;
    if (count > kMaxVertices) {
        switch (prim) {
        case PipePrim::kPoints: break;
        case PipePrim::kLines: unit = 2; break;
        case PipePrim::kTriangles: unit = 3; break;
        case PipePrim::kLineStrip: shared = 1; break;
        case PipePrim::kTriangleStrip: shared = 2, unit = 2; break;
        default: return split = false, true;
        }
    }
    while (count) {
        const uint32_t n = count > kMaxVertices ? (kMaxVertices - shared) / unit * unit + shared : count;
        uint32_t max = 0;
        if (!shader_state(e.s, e.v, first, n, max)) return false;
        if (!counted()) return false;
        cl::vertex_array(bcl, static_cast<cl::Prim>(prim), n, 0);
        if (n == count) break;
        first += n - shared, count -= n - shared;
    }
    return true;
}

// Lists of points, lines or triangles by 32-bit indices, in pieces of 16-bit ones
bool emit_list(Emit& e, PipePrim prim, const uint32_t* idx, uint32_t count, int32_t bias) {
    const uint32_t step = prim == PipePrim::kPoints ? 1 : prim == PipePrim::kLines ? 2 : 3;
    count -= count % step;
    for (uint32_t at = 0; at < count;) {
        uint32_t lo = ~0u, hi = 0, n = 0;
        for (; at + n < count; n += step) {
            uint32_t l = lo, h = hi;
            for (uint32_t k = 0; k < step; ++k) {
                const uint32_t v = idx[at + n + k];
                l = v < l ? v : l, h = v > h ? v : h;
            }
            if (h - l > kMaxVertices) break;
            lo = l, hi = h;
        }
        if (!n) return no("primitive over more than 65535 vertices");
        uint8_t* cpu = nullptr;
        uint32_t gpu = 0, max = 0;
        if (!g_pipe.arena.alloc(*g_pipe.dev, n * 2, 16, cpu, gpu)) return no("job memory");
        for (uint32_t i = 0; i < n; ++i) abi::wr_le16(cpu + size_t{i} * 2, static_cast<uint16_t>(idx[at + i] - lo));
        if (!shader_state(e.s, e.v, int64_t{lo} + bias, hi - lo + 1, max)) return false;
        if (!counted()) return false;
        cl::indexed_prims(g_pipe.batch.bcl, static_cast<cl::Prim>(prim), true, n, gpu, max);
        at += n;
    }
    return true;
}

// ---- draws

bool lines_or_points(PipePrim p) { return p <= PipePrim::kLineStrip; }

bool supported(const P::State& st, const P::Draw& dr) {
    if (!st.vs || !st.fs || !st.vs_ir || !st.fs_ir) return no("no shaders");
    if (st.gs || st.tcs || st.ff || dr.prim > PipePrim::kPolygon) return no("shader stages");
    if (dr.instances > 1 || dr.base_instance) return no("instances", dr.instances);
    if (st.views > 1 || st.ds.bounds || st.so.nbuf || st.count_prims || st.count_stats || st.count_samples || st.gfx_stores)
        return no("draw state");
    if (st.rs.flags & abi::kPipeRsDepthClamp) return no("depth clamp"); // the clipper has no switch per plane
    if (st.ncolor && st.blend[0].dual_source()) return no("dual source blending");
    if (P::target_samples(st) != 1) return no("samples", P::target_samples(st));
    if (dr.indexed && st.ib.index_bytes != 1 && st.ib.index_bytes != 2 && st.ib.index_bytes != 4) return no("index size");
    for (uint32_t i = 0; i < st.nattrib; ++i) {
        const P::Attrib& a = st.attrib[i];
        if (a.location >= kMaxAttribs || a.slot >= P::kMaxVertexBuffers) return no("vertex attribute", a.location);
        if (!attr_words(a.fmt)) return no("vertex format", pipe_ev(a.fmt));
        if (st.vb[a.slot].divisor) return no("instances");
    }
    const float half = 2047.0f, cx = st.vp.x + st.vp.w * 0.5f, cy = st.vp.y + st.vp.h * 0.5f;
    if (!(cx > -half && cx < half && cy > -half && cy < half)) return no("viewport");
    return true;
}

// Fill mode both faces are drawn in, -1: none for both, or something only the CPU converts
int fill_mode(const P::State& st, PipePrim prim) {
    constexpr int kFill = static_cast<int>(abi::PipePolyMode::kFill), kLine = static_cast<int>(abi::PipePolyMode::kLine);
    const uint32_t f = st.rs.flags;
    if (lines_or_points(prim)) return prim != PipePrim::kPoints && (f & abi::kPipeRsLineStipple) ? -1 : kFill;
    const int m = prim::unfilled_mode(st.rs);
    if (m == kFill) return m;
    // outlines have no faces, no offset and no provoking vertex of the polygon
    if (st.rs.cull != abi::PipeCull::kNone || (f & (abi::kPipeRsTwoSide | abi::kPipeRsFlatShade | abi::kPipeRsOffsetLine | abi::kPipeRsOffsetPoint)))
        return -1;
    return m == kLine && (f & abi::kPipeRsLineStipple) ? -1 : m;
}

void copy_blend(P::Blend& to, const P::Blend& b, uint8_t channels) {
    to.color_mask = b.color_mask & channels;
    to.logic = b.logic && b.logic_op != abi::PipeLogicOp::kCopy;
    to.logic_op = to.logic ? b.logic_op : abi::PipeLogicOp::kCopy;
    to.enable = b.enable && !b.logic;
    using F = abi::PipeBlendFactor;
    to.src_rgb = to.src_a = F::kOne, to.dst_rgb = to.dst_a = F::kZero, to.eq_rgb = to.eq_a = abi::PipeBlendEq::kAdd;
    if (!to.enable) return;
    to.src_rgb = b.src_rgb, to.dst_rgb = b.dst_rgb, to.eq_rgb = b.eq_rgb;
    to.src_a = b.src_a, to.dst_a = b.dst_a, to.eq_a = b.eq_a;
}

bool writes_stencil(const P::Stencil& s) {
    constexpr auto kKeep = abi::PipeStencilOp::kKeep;
    return s.writemask && (s.fail != kKeep || s.zfail != kKeep || s.zpass != kKeep);
}

// Only counts in the stencil buffer: the result does not depend on the order of the primitives
bool counts_only(const P::State& st) {
    if ((st.ncolor && st.blend[0].color_mask) || (st.ds.depth_test && st.ds.depth_write)) return false;
    auto counts = [](const P::Stencil& s) {
        using O = abi::PipeStencilOp;
        auto free = [](O o) { return o == O::kKeep || o == O::kIncrWrap || o == O::kDecrWrap; };
        return s.func == abi::PipeCompare::kAlways && s.writemask == 0xff && free(s.fail) && free(s.zfail) && free(s.zpass);
    };
    return counts(st.ds.front) && counts(st.ds.back);
}

bool gpu_draw(P::State& st, const P::Draw& dr, int fill) {
    if (!batch_use(st)) return false;
    Batch& b = g_pipe.batch;
    const Window clip = clip_of(st, b.drawn.addr && b.drawn.w < b.frame.width ? b.drawn.w : b.zs.addr && b.zs.w < b.frame.width ? b.zs.w : b.frame.width,
                                b.frame.height);
    if (clip.empty()) return true; // an empty window locks the binner up
    const bool polygons = !lines_or_points(dr.prim) && fill == static_cast<int>(abi::PipePolyMode::kFill);
    if (!lines_or_points(dr.prim) && st.rs.cull == abi::PipeCull::kFrontAndBack) return true;
    const PipePrim shown = lines_or_points(dr.prim) || polygons ? dr.prim
                           : fill == static_cast<int>(abi::PipePolyMode::kLine) ? PipePrim::kLines : PipePrim::kPoints;

    const Format cf = format(b.drawn.fmt);
    FsKey fk;
    __builtin_memset(static_cast<void*>(&fk), 0, sizeof fk); // compared as memory
    copy_blend(fk.blend, st.blend[0], cf.alpha ? 0xf : 0x7);
    // every fragment writes a colour (Mesa does the same): one with nothing to change writes what is there
    const bool color_written = b.drawn.addr && fk.blend.color_mask;
    fk.color = b.drawn.addr != 0;
    if (!color_written) copy_blend(fk.blend, P::Blend{}, 0);
    fk.red_byte = fk.color ? cf.red_byte : 0, fk.dst_alpha = !fk.color || cf.alpha;
    fk.zs = b.zs.addr && (st.ds.depth_test || st.ds.stencil);
    const StencilWords stencil = fk.zs ? stencil_words(st.ds) : StencilWords{};
    const bool z_written = fk.zs && ((st.ds.depth_test && st.ds.depth_write) ||
                                     (st.ds.stencil && (writes_stencil(st.ds.front) || writes_stencil(st.ds.back))));
    if (!color_written && !z_written) return true;
    fk.stencil = static_cast<uint8_t>(stencil.faces), fk.stencil_masks = stencil.masks;
    fk.is_points = shown == PipePrim::kPoints, fk.is_lines = !fk.is_points && lines_or_points(shown);
    fk.point_coord_upper_left = !(st.rs.flags & abi::kPipeRsPointSpriteLowerLeft);
    fk.two_side = polygons && (st.rs.flags & abi::kPipeRsTwoSide);
    fk.flat_colors = st.rs.flags & abi::kPipeRsFlatShade;
    fk.clip_mask = static_cast<uint8_t>(st.rs.clip_mask);
    fk.poly_stipple = polygons && (st.rs.flags & abi::kPipeRsPolyStipple);
    for (TexKey& t : fk.tex) t = TexKey{};

    static Ctx* ctx = nullptr; // too large for the stack
    if (!ctx && !(ctx = static_cast<Ctx*>(usr::malloc(sizeof(Ctx))))) return no("no memory");
    Ctx& c = *new (ctx) Ctx{st, {}, {}, 0};
    if (!textures(c, *st.fs_ir, fk)) return false;
    if (fk.poly_stipple) {
        uint8_t* cpu = nullptr;
        if (!g_pipe.arena.alloc(*g_pipe.dev, 128, 16, cpu, c.stipple)) return no("job memory");
        for (uint32_t i = 0; i < 32; ++i) abi::wr_le32(cpu + i * 4, st.rs.poly_stipple[i]);
    }
    DrawShaders s;
    if (!(s.fs = fs_variant(*obj(st.fs), *st.fs_ir, fk))) return false;

    VsKey vk;
    Vertices v;
    if (!attributes(st, vk, v)) return false;
    vk.point_size = fk.is_points && (st.rs.flags & abi::kPipeRsProgPointSize);
    vk.clip_half_z = st.rs.flags & abi::kPipeRsClipHalfZ;
    if (!(s.cs = vs_variant(*obj(st.vs), *st.vs_ir, vk, true))) return false;
    vk.varyings = s.fs->prog.fs_inputs.data(), vk.num_varyings = static_cast<uint32_t>(s.fs->prog.fs_inputs.size());
    if (!(s.vs = vs_variant(*obj(st.vs), *st.vs_ir, vk, false))) return false;
    if (!uniforms(c, s.fs->prog, kStageFs, stencil, s.fs_u) || !uniforms(c, s.vs->prog, kStageVs, stencil, s.vs_u) ||
        !uniforms(c, s.cs->prog, kStageVs, stencil, s.cs_u))
        return false;

    uint32_t flat = 0;
    for (uint32_t i = 0; i < s.fs->prog.fs_inputs.size() && i < kMaxFlat; ++i)
        if (s.fs->prog.fs_inputs[i].flat) flat |= 1u << i;
    cl::List packets;
    state_packets(packets, st, clip, b.zs.addr != 0, polygons, s.fs->prog.discards || s.fs->prog.writes_z, flat);
    if (!packets.ok()) return no("no memory");
    if (b.state.size() != packets.size() || __builtin_memcmp(b.state.data(), packets.data(), packets.size())) {
        for (uint32_t i = 0; i < packets.size(); ++i) b.bcl.u8(packets.data()[i]);
        b.state.clear();
        if (!b.state.append(packets.data(), packets.size())) return no("no memory");
    }

    // The hardware takes a flat value from the last vertex
    const bool first_provokes = (st.rs.flags & abi::kPipeRsFlatFirst) && flat;
    const bool native = hw_prim(dr.prim) && shown == dr.prim && !(first_provokes && dr.prim != PipePrim::kPoints) &&
                        !(dr.prim == PipePrim::kLineLoop && dr.count == 2); // drawn as one line (Mesa vc4_draw_workaround_line_loop_2)
    Emit e{s, v};
    bool done = false, ok = true;
    if (native && !dr.indexed) {
        ok = emit_arrays(e, dr.prim, dr.first, dr.count, done);
    } else if (native && st.ib.index_bytes < 4 && !st.ib.restart_fits()) {
        const uint32_t size = st.ib.index_bytes;
        const uint64_t at = uint64_t{dr.first} * size, bytes = uint64_t{dr.count} * size;
        const bool copies = [&] {
            for (const Source& src : v.src)
                if (src.cpu) return true; // these need to know the vertices
            return false;
        }();
        const uint32_t addr = at + bytes <= st.ib.mem.size ? gpu_addr(st.ib.mem.vram + at, bytes) : 0;
        if (addr && !copies && !(addr % size)) {
            if (const SysBo* ib = batch_uses(st.ib.mem.vram, st.ib.mem.size, false); ib && ib->write_seq > b.bin_after) b.bin_after = ib->write_seq;
            uint32_t max = 0;
            ok = done = shader_state(s, v, dr.base_vertex, 0, max) && counted();
            if (ok) cl::indexed_prims(b.bcl, static_cast<cl::Prim>(dr.prim), size == 2, dr.count, addr, max);
        }
    }
    if (ok && !done) {
        prim::Source src;
        gpu::Vec<uint8_t> indices;
        src.first = dr.first;
        if (dr.indexed) {
            const uint32_t size = st.ib.index_bytes;
            const uint64_t at = uint64_t{dr.first} * size, bytes = uint64_t{dr.count} * size;
            const uint8_t* cpu = at + bytes <= st.ib.mem.size ? cpu_addr(st.ib.mem.vram + at, bytes) : nullptr;
            // single reads of write-combining memory are slow
            if (!cpu || !cpu_ready(st.ib.mem.vram + at, bytes, false) || !indices.resize(bytes)) return no("index buffer");
            __builtin_memcpy(indices.data(), cpu, bytes);
            src = {indices.data(), size, 0, st.ib.restart, st.ib.restart_index};
        }
        const uint8_t* edge = nullptr;
        if (st.edge.on && !polygons && st.edge.mem.size) edge = cpu_addr(st.edge.mem.vram, st.edge.mem.size);
        prim::Converted out;
        if (!prim::convert(src, dr.prim, dr.count, !first_provokes, fill, edge, st.edge.stride, out, first_provokes)) return no("no memory");
        ok = emit_list(e, out.prim, out.idx.data(), static_cast<uint32_t>(out.idx.size()), dr.indexed ? dr.base_vertex : 0);
    }
    if (!b.bcl.ok()) return no("no memory");
    if (color_written) b.color_written = true, batch_uses(st.color[0].mem.vram, st.color[0].mem.size, true);
    if (fk.zs) b.zs_used = true, b.zs_written |= z_written, batch_uses(st.zs.mem.vram, st.zs.mem.size, z_written);
    b.x0 = clip.x0 < b.x0 ? clip.x0 : b.x0, b.y0 = clip.y0 < b.y0 ? clip.y0 : b.y0;
    b.x1 = clip.x1 > b.x1 ? clip.x1 : b.x1, b.y1 = clip.y1 > b.y1 ? clip.y1 : b.y1;
    return ok;
}

// ---- draws whose primitives the CPU prepares: stippled lines, faces filled in different ways

const uint8_t* mem_cpu(const P::Mem& m) { return m.size && cpu_ready(m.vram, m.size, false) ? cpu_addr(m.vram, m.size) : nullptr; }

ShaderObj* pass_shader(ShaderObj& vs, const S::Module& ir, const gpu::Vec<uint32_t>& outs) {
    if (vs.pass) return vs.pass;
    using S::Op;
    S::Module& m = vs.pass_ir;
    m.stage = S::Stage::kVertex;
    m.emit(Op::kMov, S::odst(m.output(S::Sem::kPosition, 0)), S::isrc(m.input(S::Sem::kGeneric, 0)));
    for (uint32_t i = 0; i < outs.size(); ++i) {
        const S::Io& io = ir.outputs[outs[i]];
        m.emit(Op::kMov, S::odst(m.output(io.sem, io.index, io.mask), io.mask), S::isrc(m.input(S::Sem::kGeneric, static_cast<uint8_t>(i + 1))));
    }
    if (m.failed() || !S::validate(m) || outs.size() + 1 > kMaxAttribs) return no("outputs of the vertex shader", static_cast<uint32_t>(outs.size())), nullptr;
    return vs.pass = obj(shader_new(m));
}

bool draw_run(P::State& ps, const P::State& st, const fallback::Run& r, uint32_t base) {
    const bool tris = r.kind == fallback::Kind::kTriangles;
    constexpr uint32_t kFaces = abi::kPipeRsTwoSide | abi::kPipeRsFlatShade;
    ps.rs.flags = (ps.rs.flags & ~kFaces) | (tris ? st.rs.flags & kFaces : 0u);
    ps.ds.front = ps.ds.back = st.ds.front;
    if (tris) ps.ds.back = st.ds.back;
    else if (r.back) ps.ds.front = ps.ds.back = st.ds.back;
    P::Draw d;
    d.prim = tris ? PipePrim::kTriangles : r.kind == fallback::Kind::kLines ? PipePrim::kLines : PipePrim::kPoints;
    d.first = r.first - base, d.count = r.count;
    return gpu_draw(ps, d, static_cast<int>(abi::PipePolyMode::kFill));
}

bool cpu_draw(P::State& st, const P::Draw& dr) {
    ShaderObj& vs = *obj(st.vs);
    if (!vs.cpu && !(vs.cpu = S::interp::create(*st.vs_ir))) return no("no memory");
    fallback::Params p;
    p.mem = mem_cpu, p.cbuf = cbuf_cpu;
    p.zres = 2.0f / 16777215.0f;
    static fallback::Output out;
    if (!fallback::run(st, dr, vs.cpu, p, out)) return no("vertices on the CPU");
    if (out.runs.empty()) return true;
    ShaderObj* pass = pass_shader(vs, *st.vs_ir, out.outputs);
    if (!pass) return false;
    static P::State* ps = nullptr;
    if (!ps && !(ps = gpu::make<P::State>())) return no("no memory");
    *ps = st;
    ps->vs = reinterpret_cast<P::Shader*>(pass), ps->vs_ir = &vs.pass_ir;
    ps->nattrib = static_cast<uint32_t>(out.outputs.size()) + 1;
    for (uint32_t i = 0; i < ps->nattrib; ++i) ps->attrib[i] = {static_cast<uint8_t>(i), 0, abi::PipeFmt::kR32G32B32A32Float, 16 * i};
    ps->edge.on = false, ps->rs.clip_mask = 0, ps->rs.cull = abi::PipeCull::kNone;
    ps->rs.poly_front = ps->rs.poly_back = abi::PipePolyMode::kFill;
    ps->rs.flags &= ~(abi::kPipeRsLineStipple | abi::kPipeRsOffsetFill | abi::kPipeRsOffsetLine | abi::kPipeRsOffsetPoint | abi::kPipeRsProgPointSize);
    constexpr uint32_t kGroup = 1024; // of runs in one batch with their vertices
    for (uint32_t r = 0; r < out.runs.size(); r += kGroup) {
        const uint32_t end = r + kGroup < out.runs.size() ? r + kGroup : static_cast<uint32_t>(out.runs.size());
        if (!batch_use(*ps, end - r)) return false; // before the vertices, which a flush would hand to the job before
        const uint32_t base = out.runs[r].first, count = out.runs[end - 1].first + out.runs[end - 1].count - base;
        const uint32_t bytes = count * out.stride * 4;
        uint8_t* cpu = nullptr;
        uint32_t gpu = 0;
        if (!g_pipe.arena.alloc(*g_pipe.dev, bytes, 16, cpu, gpu)) return no("job memory");
        const uint32_t* words = out.words.data() + size_t{base} * out.stride;
        for (uint32_t i = 0; i < bytes / 4; ++i) abi::wr_le32(cpu + size_t{i} * 4, words[i]);
        ps->vb[0] = {}, ps->vb[0].mem = {kSysBase + (gpu & (kRamEnd - 1)), bytes}, ps->vb[0].stride = out.stride * 4;
        for (uint32_t i = r; i < end; ++i)
            if (!draw_run(*ps, st, out.runs[i], base)) return false;
    }
    return true;
}

bool targets_ok(const P::State& st) {
    TargetKey c, z;
    return batch_targets(st, c, z);
}

bool draw_hook(FbDev*, P::State& st, const P::Draw& dr) {
    display_sync();
    return draw_state(st, dr);
}

bool draw_supported(FbDev*, const P::State& st, const P::Draw& dr) {
    display_sync();
    return supported(st, dr) && targets_ok(st);
}

P::Shader* shader_create(FbDev*, const S::Module& ir) { return shader_new(ir); }
void shader_destroy(FbDev*, P::Shader* sh) { shader_free(sh); }

void caps(FbDev*, abi::PipeCaps& c) {
    c.level = c.hw_level = static_cast<uint32_t>(abi::PipeLevel::kSm2);
    c.features = abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatFlowControl | abi::kPipeFeatNpot | abi::kPipeFeatTexCube |
                 abi::kPipeFeatShadow | abi::kPipeFeatSrgb;
    c.max_tex_size = c.max_cube_size = kMaxSize; // reference guide page 41
    c.features2 = abi::kPipeFeat2MirrorClamp;
    c.max_tex3d_size = 0, c.max_layers = 1;
    c.max_fs_units = kMaxUnits, c.max_vs_units = 0, c.max_targets = 1, c.max_attribs = kMaxAttribs;
    c.max_varyings = kMaxVaryings / 4, c.max_cbuf_vec4s = 4096;
    c.max_vs_insts = c.max_fs_insts = c.max_temps = 0;
    c.max_point_size = fbits(512.0f), c.max_line_width = fbits(32.0f); // Mesa vc4_screen.c
    c.sample_counts = 1;
    c.samples_bits = 0;
}

} // namespace

bool draw_state(P::State& st, const P::Draw& in) {
    if (!supported(st, in)) return false;
    P::Draw dr = in;
    if (dr.count < least_vertices(dr.prim) || !dr.instances || (st.rs.flags & abi::kPipeRsDiscard)) return true;
    // the binner takes whole primitives only (Mesa vc4_draw.c u_trim_pipe_prim)
    if (!(dr.indexed && st.ib.restart)) {
        if (dr.prim == PipePrim::kLines || dr.prim == PipePrim::kQuadStrip) dr.count &= ~1u;
        else if (dr.prim == PipePrim::kTriangles) dr.count -= dr.count % 3;
        else if (dr.prim == PipePrim::kQuads) dr.count &= ~3u;
    }
    const int fill = fill_mode(st, dr.prim);
    // HW-2924: 16 fragments share one stencil configuration, those of front and back faces alike (reference guide page
    // 109). Shadow volumes draw their faces one after the other
    if (st.ds.stencil && !lines_or_points(dr.prim) && !same_face(st.ds.front, st.ds.back)) {
        using C = abi::PipeCull;
        const P::Stencil sides[2] = {st.ds.front, st.ds.back};
        const C cull = st.rs.cull;
        if (cull == C::kBack || cull == C::kFront || (cull == C::kNone && counts_only(st))) {
            bool ok = true;
            for (uint32_t back = 0; back < 2; ++back) {
                if (cull == (back ? C::kBack : C::kFront)) continue;
                st.ds.front = st.ds.back = sides[back], st.rs.cull = back ? C::kFront : C::kBack;
                ok = ok && (fill < 0 ? cpu_draw(st, dr) : gpu_draw(st, dr, fill));
            }
            st.ds.front = sides[0], st.ds.back = sides[1], st.rs.cull = cull;
            return ok;
        }
    }
    return fill < 0 ? cpu_draw(st, dr) : gpu_draw(st, dr, fill);
}

P::Shader* shader_new(const S::Module& ir) {
    if (ir.stage != S::Stage::kVertex && ir.stage != S::Stage::kFragment) return no("shader stage"), nullptr;
    ShaderObj* o = gpu::make<ShaderObj>();
    if (!o) return nullptr;
    o->stage = ir.stage;
    // what the compiler refuses is refused here, not at the first draw
    Program p;
    const char* why = nullptr;
    bool ok = false;
    if (ir.stage == S::Stage::kVertex) {
        ok = compile_vs(ir, VsKey{}, true, p, &why);
    } else {
        FsKey* k = gpu::make<FsKey>();
        if (k) k->color = true;
        for (const S::Sampler& s : ir.samplers)
            if (k && s.unit < kMaxUnits && s.target >= S::TexTarget::kShadow1D && s.target <= S::TexTarget::kShadowRect) k->tex[s.unit].depth = true;
        ok = k && compile_fs(ir, *k, p, &why);
        gpu::destroy(k);
    }
    if (ok) return reinterpret_cast<P::Shader*>(o);
    no(why ? why : "shader");
    gpu::destroy(o);
    return nullptr;
}

void shader_free(P::Shader* sh) {
    ShaderObj* o = obj(sh);
    if (!o) return;
    for (Variant* v : o->variants) free_variant(v);
    if (o->cpu) S::interp::destroy(o->cpu);
    shader_free(reinterpret_cast<P::Shader*>(o->pass));
    gpu::destroy(o);
}

void attach_draw(FbDev& fb) {
    fb.pipe_caps = caps;
    fb.pipe_fmt_caps = [](FbDev*, abi::PipeFmt f) { return fmt_caps(f); };
    fb.pipe_shader_create = shader_create, fb.pipe_shader_destroy = shader_destroy;
    fb.pipe_draw = draw_hook, fb.pipe_draw_supported = draw_supported;
}

} // namespace fb::vc4
