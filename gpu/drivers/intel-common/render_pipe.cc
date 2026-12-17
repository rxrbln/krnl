// Intel gpu::pipe hooks: capabilities, shaders, draws, clears, blits and ordered memory access
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "render.h"
#include "core/mem.h"

namespace fb::INTEL_NS {

namespace {

namespace P = gpu::pipe;
namespace S = gpu::shader;

// What a program depends on besides its module
struct VarKey {
    uint64_t clamp = 0;             // coordinates of GL_CLAMP samplers, 3 bits per unit
    uint32_t targets = 1;           // a broadcast colour goes to
    bool flat = false, a0 = false;  // shade model, source 0 alpha
    uint32_t pull = 0;              // constant buffers in GPU memory the hardware cannot copy
    uint16_t swizzle[eu::kMaxTexUnits] = {}; // channel selects the surfaces do not have (CgOptions::tex_swizzle)
    // Geometry programs with HwCaps::gs_streams
    uint8_t pass = 0;               // 1 + GsPrim: eu::stream_pass() of a vertex shader
    bool pass_id = false;           // with the primitive ids
    bool polygon = false, pv_first = false, strip = false; // CgOptions::gs_*
    uint8_t id_shift = 0;           // CgOptions::prim_id_shift
    uint8_t samples = 0;            // CgOptions::samples of programs that depend on them
    bool per_sample = false;
    bool operator==(const VarKey& k) const {
        for (uint32_t u = 0; u < eu::kMaxTexUnits; ++u)
            if (swizzle[u] != k.swizzle[u]) return false;
        return clamp == k.clamp && targets == k.targets && flat == k.flat && a0 == k.a0 && pull == k.pull && pass == k.pass &&
               pass_id == k.pass_id && polygon == k.polygon && pv_first == k.pv_first && strip == k.strip && id_shift == k.id_shift &&
               samples == k.samples && per_sample == k.per_sample;
    }
    // As the program was first compiled, but for targets and flat
    bool plain() const {
        for (uint16_t s : swizzle)
            if (s) return false;
        return !clamp && !a0 && !pull && !id_shift && !samples;
    }
};

struct Variant {
    VarKey key;
    gpu::Vec<eu::VueSlot> prev; // outputs of the stage before
    gpu::Vec<uint32_t> images;  // Images::key
    gpu::Vec<eu::StreamOut> streams;
    HwShader* sh = nullptr;
};

// Image units of a compute shader as bound: how its program accesses them
struct Images {
    eu::ImageAccess access[eu::kMaxImageUnits];
    gpu::Vec<uint32_t> key; // per declared image: format and surface count
};

bool same_key(const gpu::Vec<uint32_t>& a, const gpu::Vec<uint32_t>& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i)
        if (a[i] != b[i]) return false;
    return true;
}

// pipe::Shader handle: programs by flat colour inputs and render target count of a broadcast colour, and
// variants, also by the outputs of the stage before where the program depends on them (linked).
struct PipeShader : ShaderCache::Node {
    HwShader* var[2][P::kMaxTargets] = {};
    gpu::Vec<Variant*> variants;
    bool color0_all = false, color_in = false, linked = false;
};

PipeShader* ps(P::Shader* s) { return reinterpret_cast<PipeShader*>(s); }

// What a program reads is the same in all variants
const eu::Program& any_program(const PipeShader* p) { return (p->linked ? p->variants[0]->sh : p->var[0][0])->prog; }

uint32_t fbits(float f) {
    uint32_t u;
    __builtin_memcpy(&u, &f, 4);
    return u;
}

uint64_t pool_va(const Device& d, const P::Mem& m) { return pool_gtt(d) + m.vram; }

void caps_hook(FbDev* self, abi::PipeCaps& c) {
    const HwCaps& hw = hw_caps(dev(self));
    c.level = static_cast<uint32_t>(abi::PipeLevel::kSm4);
    c.features = abi::kPipeFeatVertexHw | abi::kPipeFeatFlowControl | abi::kPipeFeatVsTexture | abi::kPipeFeatInteger |
                 abi::kPipeFeatNpot | abi::kPipeFeatTex3d | abi::kPipeFeatTexCube | abi::kPipeFeatTexArray |
                 abi::kPipeFeatTexFloat | abi::kPipeFeatRtFloat | abi::kPipeFeatTexCompressed |
                 abi::kPipeFeatInstancing | abi::kPipeFeatIndepBlend | abi::kPipeFeatDepthClamp | abi::kPipeFeatShadow |
                 abi::kPipeFeatDepthFloat | abi::kPipeFeatSrgb | abi::kPipeFeatFmtWide |
                 abi::kPipeFeatTexRgtc | abi::kPipeFeatCubeFaces | abi::kPipeFeatTexOffset | abi::kPipeFeatDualSrc;
    if (hw.samples > 1) c.features |= abi::kPipeFeatTexMs;
    if (hw.sample_shading) c.features2 |= abi::kPipeFeat2SampleShading;
    if (hw.bptc) c.features2 |= abi::kPipeFeat2TexBptc;
    if (hw.multi_viewport) c.features2 |= abi::kPipeFeat2MultiViewport | abi::kPipeFeat2VertexLayer;
    if (hw.cull_distance) c.features2 |= abi::kPipeFeat2CullDistance;
    if (hw.empty_samples) c.features2 |= abi::kPipeFeat2EmptySamples;
    if (hw.geometry) c.features |= abi::kPipeFeatGeometry;
    if (hw.storage_range) c.max_gfx_storage_bufs = P::kMaxGfxStorageBufs, c.max_storage_range = hw.storage_range;
    if (hw.stream_out) c.features |= abi::kPipeFeatStreamOut;
    if (hw.cube_arrays) c.features |= abi::kPipeFeatTexCubeArray;
    if (kCompute && hw.compute) {
        c.features |= abi::kPipeFeatCompute;
        // threads of 16 channels; shared memory of a subslice a workgroup gets at most (INTERFACE_DESCRIPTOR_DATA)
        c.max_cs_threads = c.max_cs_size_x = c.max_cs_size_y = c.max_cs_size_z = hw.cs_threads * 16;
        c.max_cs_shared = 65536, c.max_cs_storage_bufs = eu::kMaxBufs, c.max_cs_images = eu::kMaxImageUnits;
    }
    c.max_gs_vertices = 256, c.max_gs_vec4s = 256, c.max_gs_inputs = c.max_gs_outputs = eu::kMaxAttrs;
    c.max_tex_size = c.max_cube_size = hw.max_dim, c.max_tex3d_size = 2048, c.max_layers = hw.max_layers;
    c.max_fs_units = c.max_vs_units = c.max_tex_bindings = hw.max_units, c.max_targets = P::kMaxTargets;
    c.max_attribs = P::kMaxAttribs, c.max_varyings = eu::kMaxAttrs, c.max_cbuf_vec4s = 4096;
    c.max_texel_buffer = kMaxTexelBuffer;
    c.max_vs_insts = c.max_fs_insts = c.max_temps = 0; // registers spill to scratch memory
    c.max_point_size = fbits(kMaxPointSize), c.max_line_width = fbits(kMaxLineWidth);
    c.point_size_gran = fbits(0.125f), c.line_width_gran = fbits(1.0f / 128.0f); // SF U8.3 / U3.7 fields
    c.max_gather_comps = 4, c.max_aniso = 16;
    c.samples_bits = c.timer_bits = 64, c.sample_counts = hw.samples;
}

uint32_t fmt_caps_hook(FbDev* self, abi::PipeFmt f) {
    if (f == abi::PipeFmt::kS8Uint) return hw_caps(dev(self)).stencil_views ? abi::kFmtCapTexture : 0u;
    uint32_t c = fmt_vtx(f) != kNoSurfaceFormat ? abi::kFmtCapVertex : 0u;
    if (f == abi::PipeFmt::kNone || f >= abi::PipeFmt::kCount) return c;
    const P::FmtInfo& i = P::fmt_info(f);
    const bool bptc = f >= abi::PipeFmt::kBc6hUfloat && f <= abi::PipeFmt::kBc7Srgb;
    const bool tex = fmt_tex(f) != kNoSurfaceFormat && (!bptc || hw_caps(dev(self)).bptc);
    const bool zs = i.kind == P::kDepth, integer = P::fmt_is_integer(f);
    if (tex && fmt_filter(f)) c |= abi::kFmtCapFilter;
    if (tex && !i.compressed && !zs) c |= abi::kFmtCapTexBuffer;
    if (!zs && !fmt_render(f)) return c;
    const HwCaps& hw = hw_caps(dev(self));
    c |= abi::kFmtCapRender | (hw.samples > 1 && (!hw.ms_blocks || i.bytes <= 8) ? abi::kFmtCapMultisample : 0u);
    return c | (zs || integer ? 0u : abi::kFmtCapBlend);
}

// Program for a key, the bound images or streams and, when linked, outputs of the stage before in this order; compiled on
// first use
HwShader* variant(Device& d, PipeShader* p, const S::Module& ir, const VarKey& key, const gpu::Vec<eu::VueSlot>& prev,
                  const Images* images = nullptr, const gpu::Vec<eu::StreamOut>* streams = nullptr) {
    const bool linked = p->linked || key.pass;
    const size_t ns = streams ? streams->size() : 0;
    for (const Variant* v : p->variants) {
        bool same = v->key == key && (!linked || v->prev.size() == prev.size()) && (!images || same_key(v->images, images->key)) &&
                    v->streams.size() == ns;
        for (size_t i = 0; same && linked && i < prev.size(); ++i)
            same = v->prev[i].sem == prev[i].sem && v->prev[i].index == prev[i].index;
        for (size_t i = 0; same && i < ns; ++i)
            same = v->streams[i].sem == (*streams)[i].sem && v->streams[i].index == (*streams)[i].index &&
                   v->streams[i].first == (*streams)[i].first;
        if (same) return v->sh;
    }
    auto* v = gpu::make<Variant>();
    if (!v) return nullptr;
    v->key = key;
    bool ok = p->variants.reserve(p->variants.size() + 1);
    for (const eu::VueSlot& s : prev) ok = ok && (!linked || v->prev.push(s));
    for (size_t i = 0; images && i < images->key.size(); ++i) ok = ok && v->images.push(images->key[i]);
    for (size_t i = 0; i < ns; ++i) ok = ok && v->streams.push((*streams)[i]);
    S::Module m;
    if (ok && key.clamp) {
        uint8_t units[eu::kMaxTexUnits];
        for (uint32_t u = 0; u < eu::kMaxTexUnits; ++u) units[u] = static_cast<uint8_t>(key.clamp >> (u * 3) & 7);
        ok = S::clamp_tex_coords(ir, units, eu::kMaxTexUnits, m);
    }
    if (ok && key.pass) ok = eu::stream_pass(ir, static_cast<S::GsPrim>(key.pass - 1), key.pass_id, m);
    eu::CgOptions o;
    o.rt_count = static_cast<uint8_t>(key.targets), o.flatshade = key.flat, o.src0_alpha = key.a0;
    o.pull_bufs = key.pull, o.prim_id_shift = key.id_shift;
    if (key.samples) o.samples = key.samples, o.sample_pos = P::sample_positions(key.samples), o.per_sample = key.per_sample;
    for (uint32_t u = 0; u < eu::kMaxTexUnits; ++u) o.tex_swizzle[u] = key.swizzle[u];
    if (linked) o.prev_vue = &v->prev;
    if (ns) o.streams = &v->streams, o.gs_pass = key.pass, o.gs_polygon = key.polygon;
    o.pv_first = key.pv_first, o.gs_strip = key.strip;
    if (images) o.images = images->access;
    if (!ok || !(v->sh = shader_create(d, key.clamp || key.pass ? m : ir, o))) return gpu::destroy(v), nullptr;
    (void)p->variants.push(v);
    return v->sh;
}

// Inputs the stage before writes
bool linked_inputs(const S::Module& ir, gpu::Vec<eu::VueSlot>& out) {
    for (const S::Io& io : ir.inputs) {
        const bool own = io.sem == S::Sem::kPosition || io.sem == S::Sem::kPointSize || io.sem == S::Sem::kPrimitiveId ||
                         io.sem == S::Sem::kFragCoord || io.sem == S::Sem::kFrontFace || io.sem == S::Sem::kPointCoord ||
                         io.sem >= S::Sem::kInvocationId || io.sem == S::Sem::kLayer;
        if (!own && !out.push({io.sem, io.index})) return false;
    }
    return true;
}

P::Shader* shader_create_hook(FbDev* self, const S::Module& ir) {
    Device& d = dev(self);
    gpu::Vec<uint8_t> wire;
    uint64_t hash = 0;
    if (ShaderCache::Node* n = d.r3d->shaders.find(ir, wire, hash)) return reinterpret_cast<P::Shader*>(static_cast<PipeShader*>(n));
    auto* p = gpu::make<PipeShader>();
    if (!p) return no(d, "out of memory"), nullptr;
    p->color0_all = ir.stage == S::Stage::kFragment && ir.color0_all;
    for (const S::Io& io : ir.inputs) p->color_in |= ir.stage == S::Stage::kFragment && io.sem == S::Sem::kColor;
    gpu::Vec<eu::VueSlot> in;
    bool ok = true;
    p->linked = ir.stage == S::Stage::kGeometry || (ir.stage == S::Stage::kFragment && ir.inputs.size() > eu::kSwizAttrs);
    // Outputs that are exactly the inputs show whether it can run at all
    if (p->linked) ok = linked_inputs(ir, in) && variant(d, p, ir, {}, in);
    else ok = (p->var[0][0] = shader_create(d, ir, eu::CgOptions{})) != nullptr;
    if (!ok) {
        gpu::destroy(p);
        return nullptr;
    }
    d.r3d->shaders.add(p, static_cast<gpu::Vec<uint8_t>&&>(wire), hash);
    return reinterpret_cast<P::Shader*>(p);
}

void pipe_shader_free(PipeShader* p) {
    for (auto& group : p->var)
        for (HwShader* v : group) shader_destroy(v);
    for (Variant* v : p->variants) shader_destroy(v->sh), gpu::destroy(v);
    gpu::destroy(p);
}

void shader_destroy_hook(FbDev* self, P::Shader* s) {
    constexpr size_t kUnusedBytes = 8u << 20; // kept for later programs
    if (!s) return;
    Device& d = dev(self);
    size_t bytes = sizeof(PipeShader);
    const auto add = [&bytes](const HwShader& v) { bytes += sizeof(v) + 2 * v.size; }; // and the copy in Program::code
    for (auto& group : ps(s)->var)
        for (const HwShader* v : group)
            if (v) add(*v);
    for (const Variant* v : ps(s)->variants) add(*v->sh);
    if (d.r3d->shaders.release(ps(s), bytes)) return pipe_shader_free(ps(s));
    if (d.r3d->shaders.unused() > kUnusedBytes) (void)shaders_trim(d, kUnusedBytes / 2);
}

// Units of a stage whose GL_CLAMP coordinates the shader clamps: linear filtering samples the border (wrap_mode).
uint64_t clamp_mask(const P::State& st, uint32_t stage) {
    uint64_t m = 0;
    for (uint32_t u = 0; u < eu::kMaxTexUnits && u < P::kMaxUnits; ++u) {
        const P::TexBinding& tb = st.tex[stage][u];
        if (!tb.bound() || (tb.samp.min != abi::PipeFilter::kLinear && tb.samp.mag != abi::PipeFilter::kLinear)) continue;
        for (uint32_t k = 0; k < 3; ++k)
            if (tb.samp.wrap[k] == abi::PipeWrap::kClamp) m |= uint64_t{1} << (u * 3 + k);
    }
    return m;
}

// Gathers of integer textures whose constant one gather_surface() makes a float
void gather_ones(const P::State& st, uint32_t stage, const eu::Program& prog, VarKey& k) {
    for (uint32_t u = 0; u < eu::kMaxTexUnits; ++u) {
        const P::TexBinding& tb = st.tex[stage][u];
        if (!(prog.gather_mask >> u & 1) || !tb.bound()) continue;
        if (tb.tex.fmt != abi::PipeFmt::kR32G32Uint && tb.tex.fmt != abi::PipeFmt::kR32G32Sint) continue;
        for (uint32_t c = 0; c < 4; ++c) {
            const uint8_t sel = channel_select(tb.tex.swizzle[c]);
            if (sel == 1 || sel == 7) k.swizzle[u] |= static_cast<uint16_t>(0x1000u << c);
        }
    }
}

// What the program of a stage has to know about the bound textures and constant buffers
VarKey stage_key(const Device& d, const P::State& st, uint32_t stage, P::Shader* s) {
    VarKey k;
    k.clamp = clamp_mask(st, stage);
    const PipeShader* p = ps(s);
    const HwShader& sh = *(p->linked ? p->variants[0]->sh : p->var[0][0]); // reads the same in all variants
    const eu::Program& any = sh.prog;
    uint32_t units = 0;
    for (uint32_t u = 0; u < eu::kMaxTexUnits; ++u)
        if (any.tex_mask >> u & 1) units |= 1u << sh.source(u);
    for (uint32_t u = 0; !hw_caps(d).surface_swizzle && u < eu::kMaxTexUnits; ++u) {
        constexpr uint16_t kIdentity = 4 | 5 << 3 | 6 << 6 | 7 << 9;
        const P::TexBinding& tb = st.tex[stage][u];
        if (!(units >> u & 1) || !tb.bound()) continue;
        uint32_t v = 0;
        for (uint32_t c = 0; c < 4; ++c) v |= uint32_t{channel_select(d, tb.tex, c)} << (3 * c);
        k.swizzle[u] = v == kIdentity ? 0 : static_cast<uint16_t>(v | eu::CgOptions::kTexSwizzle);
    }
    gather_ones(st, stage, any, k);
    if (hw_caps(d).copy_consts) return k;
    const auto in_gpu = [&](uint32_t b) { return b < P::kMaxCbufs && !st.cb[stage][b].cpu && st.cb[stage][b].mem.size; };
    for (const eu::PushRef& r : any.push)
        if (in_gpu(r.binding)) k.pull |= 1u << r.binding;
    for (uint16_t b : any.pull) // would be pushed into the space that gets free
        if (k.pull && in_gpu(b)) k.pull |= 1u << b;
    return k;
}

// Program for the key, the bound render target count and the shade model, compiled on first use.
const HwShader* fs_variant(Device& d, P::Shader* s, const S::Module* ir, VarKey key, uint32_t ncolor, bool flat, bool a0,
                           const gpu::Vec<eu::VueSlot>& prev) {
    PipeShader* p = ps(s);
    const uint32_t n = p->color0_all && ncolor > 1 ? ncolor : 1;
    key.targets = n, key.flat = flat && p->color_in, key.a0 = a0 && !p->color0_all && ncolor > 1;
    if (!key.plain() || p->linked) return ir ? variant(d, p, *ir, key, prev) : nullptr;
    HwShader*& v = p->var[flat && p->color_in][n - 1];
    if (!v && ir) {
        eu::CgOptions o;
        o.rt_count = static_cast<uint8_t>(n), o.flatshade = flat;
        v = shader_create(d, *ir, o);
    }
    return v;
}

bool attrib_ok(const Device& d, const P::State& st) {
    for (uint32_t i = 0; i < st.nattrib; ++i)
        if (fmt_vtx(st.attrib[i].fmt) == kNoSurfaceFormat) return no(d, "vertex attribute format", pipe_ev(st.attrib[i].fmt));
    return true;
}

// Does the index fetch know the restart index, with this primitive?
bool restart_ok(const Device& d, const P::State& st, const P::Draw& dr) {
    if (hw_caps(d).any_restart || !dr.indexed || !st.ib.restart) return true;
    const uint32_t ones = st.ib.index_bytes < 4 ? (1u << (8 * st.ib.index_bytes)) - 1 : ~0u;
    if (st.ib.restart_index != ones) return no(d, "primitive restart index", st.ib.restart_index);
    switch (dr.prim) {
    case abi::PipePrim::kTriangleStripAdj: // the parity of a triangle in its strip is not known
        if (!st.gs || !hw_caps(d).gs_streams) return true;
        [[fallthrough]];
    case abi::PipePrim::kLineLoop:
    case abi::PipePrim::kTriangleFan:
    case abi::PipePrim::kQuads:
    case abi::PipePrim::kQuadStrip:
    case abi::PipePrim::kPolygon: return no(d, "primitive restart with topology", pipe_ev(dr.prim));
    default: return true;
    }
}

bool supported_hook(FbDev* self, const P::State& st, const P::Draw& dr) {
    Device& d = dev(self);
    if (!attrib_ok(d, st) || !restart_ok(d, st, dr)) return false;
    if (st.gs && !hw_caps(d).geometry) return no(d, "geometry shader");
    if (st.so.nbuf && !hw_caps(d).stream_out) return no(d, "stream output");
    if (st.so.nbuf && hw_caps(d).gs_streams && !st.gs) { // the geometry program in between has no such input
        if (dr.prim >= abi::PipePrim::kLinesAdj) return no(d, "stream output with topology", pipe_ev(dr.prim));
        if (st.edge.on && (st.rs.poly_front != abi::PipePolyMode::kFill || st.rs.poly_back != abi::PipePolyMode::kFill))
            return no(d, "stream output with edge flags");
    }
    for (uint32_t i = 0; i < st.ncolor; ++i) {
        if (!st.color[i].valid()) continue;
        if (!fmt_render(st.color[i].fmt)) return no(d, "colour target format", pipe_ev(st.color[i].fmt));
        const uint32_t kind = P::fmt_info(st.color[i].fmt).kind;
        if (st.blend[i].logic && !hw_caps(d).logic_int && kind != P::kUnorm && kind != P::kFloat)
            return no(d, "logic operation with target format", pipe_ev(st.color[i].fmt));
    }
    if (st.zs.valid() && (st.ds.depth_test || st.ds.depth_write || st.ds.stencil) && !depth_supported(d, st.zs))
        return false;
    for (uint32_t s = 0; s < P::kStages; ++s)
        for (uint32_t u = 0; (s < P::kGfxStages || (s == P::kStageGs && st.gs)) && u < P::kMaxUnits; ++u)
            if (st.tex[s][u].bound() && !tex_supported(d, st.tex[s][u].tex)) return false;
    return true;
}

// Storage buffer of whole dwords, below the 4 GiB of the address space
bool storage_buffer(Device& d, const P::Mem& m, bool writes, HwCbuf& out) {
    if (!m.size) return true;
    if (!(writes ? before_gpu_write(d, m) : before_gpu_read(d, m))) return no(d, "storage buffer sync");
    out.addr = pool_va(d, m), out.bytes = m.size > 0xfffffffcu ? 0xfffffffcu : uint32_t(m.size) & ~3u;
    return true;
}

// Textures, constants and, for graphics stages, the storage buffers of a pipe stage that its program reads
bool setup_stage(Device& d, const P::State& st, uint32_t stage, const HwShader& sh, StageBind& out) {
    const eu::Program& prog = sh.prog;
    for (uint32_t u = 0; u < eu::kMaxTexUnits; ++u) {
        if (!(prog.tex_mask >> u & 1)) continue;
        const P::TexBinding& tb = st.tex[stage][sh.source(u)];
        if (!tb.bound()) {
            out.tex[u] = HwSurf{}; // null surface: reads return 0
            out.tex[u].type = kSurftypeNull;
            continue;
        }
        if (!tex_surface(d, tb.tex, out.tex[u])) return no_else(d, "texture shadow");
        out.samp[u] = sh.gather_mask >> u & 1 ? P::gather_sampler(tb.samp) : tb.samp;
        out.samp[u].unnormalized |= prog.rect_mask >> u & 1;
        // the surface moves the stencil to red, also that of the border
        if (tb.tex.stencil)
            for (float& c : out.samp[u].border) c = tb.samp.border[0];
    }
    for (uint32_t b = 0; b < P::kMaxCbufs; ++b) {
        const P::CBuf& c = st.cb[stage][b];
        out.cb[b].cpu = c.cpu, out.cb[b].bytes = c.cpu || c.mem.size ? c.bytes : 0;
        out.cb[b].addr = c.cpu || !c.mem.size ? 0 : pool_va(d, c.mem);
    }
    for (uint32_t b = 0; stage != P::kStageCs && b < P::kMaxGfxStorageBufs; ++b)
        if (prog.sbuf_mask >> b & 1 && !storage_buffer(d, st.gfx_sbuf[stage][b], false, out.buf[b])) return false;
    return true;
}

void stream_forget(Render& r, size_t k) {
    (void)r.qfree.push(r.stream_pos[k].pos); // recorded over
    r.stream_pos[k] = r.stream_pos.back(), r.stream_pos.pop();
}

// Where the hardware keeps the write position of each stream buffer for draws that append
bool setup_stream_pos(Device& d, DrawSetup& s) {
    Render& r = *d.r3d;
    for (uint32_t i = 0; i < s.so.nbuf; ++i) {
        const uint64_t start = s.so_addr[i], end = start + s.so.buf[i].mem.size;
        if (start == end) continue;
        for (size_t k = r.stream_pos.size(); k-- > 0;) {
            const Render::StreamPos& p = r.stream_pos[k];
            if (s.so.append ? p.start == start : p.start < end && start < p.end) {
                if (s.so.append) {
                    s.so_offset[i] = p.pos.gtt;
                    break;
                }
                stream_forget(r, k);
            }
        }
        if (s.so_offset[i]) continue;
        if (s.so.append) return no(d, "stream output appended to nothing");
        Render::StreamPos p{start, end, {}, 0};
        if (!r.stream_pos.reserve(r.stream_pos.size() + 1) || !slot_alloc(d, p.pos)) return no(d, "stream output position");
        (void)r.stream_pos.push(p);
        s.so_offset[i] = p.pos.gtt;
    }
    return true;
}

// The same where geometry programs write the streams: one position in vertices for all buffers, kept for the first one. The
// hardware only counts primitives, so a draw that appends waits for the count of the last one.
bool setup_stream_index(Device& d, DrawSetup& s, uint32_t vertices) {
    Render& r = *d.r3d;
    const uint64_t start = s.so_addr[0], end = start + s.so.buf[0].mem.size;
    if (s.so.append) {
        for (Render::StreamPos& p : r.stream_pos) {
            if (p.start != start) continue;
            if (!draws_submit(d) || !engine_wait(*d.rcs, request_seqno(*d.rcs))) return no(d, "stream output position");
            p.first += (abi::le32_to_cpu(p.pos.cpu[2]) - abi::le32_to_cpu(p.pos.cpu[0])) * vertices;
            p.pos.cpu[0] = 0;
            p.pos.cpu[2] = 0;
            s.so_count = p.pos.gtt, s.so_first = p.first;
            return true;
        }
        return no(d, "stream output appended to nothing");
    }
    for (size_t k = r.stream_pos.size(); k-- > 0;)
        if (r.stream_pos[k].start == start || (r.stream_pos[k].start < end && start < r.stream_pos[k].end)) stream_forget(r, k);
    Render::StreamPos p{start, end, {}, 0};
    if (!r.stream_pos.reserve(r.stream_pos.size() + 1) || !slot_alloc(d, p.pos)) return no(d, "stream output position");
    (void)r.stream_pos.push(p);
    s.so_count = p.pos.gtt;
    return true;
}

// Key of the geometry shader for a draw
VarKey gs_key(const Device& d, const P::State& st, const P::Draw& dr) {
    VarKey k = stage_key(d, st, P::kStageGs, st.gs);
    k.strip = hw_caps(d).gs_streams && (dr.prim == abi::PipePrim::kTriangleStrip || dr.prim == abi::PipePrim::kTriangleStripAdj);
    k.pv_first = k.strip && st.rs.flags & abi::kPipeRsFlatFirst;
    return k;
}

// Geometry program of a draw that writes streams, with or without a geometry shader
HwShader* stream_program(Device& d, const P::State& st, const P::Draw& dr, DrawSetup& s) {
    gpu::Vec<eu::StreamOut> out;
    for (uint32_t i = 0; i < st.so.ndecl; ++i)
        if (!out.push({st.so.decl[i].sem, st.so.decl[i].index, st.so.decl[i].first})) return nullptr;
    VarKey key = st.gs ? gs_key(d, st, dr) : VarKey{};
    key.pv_first = st.rs.flags & abi::kPipeRsFlatFirst;
    if (st.gs) return st.gs_ir ? variant(d, ps(st.gs), *st.gs_ir, key, s.vs->prog.vue, nullptr, &out) : nullptr;
    const bool points = dr.prim == abi::PipePrim::kPoints;
    const bool lines = dr.prim == abi::PipePrim::kLines || dr.prim == abi::PipePrim::kLineStrip || dr.prim == abi::PipePrim::kLineLoop;
    s.gs_in = s.gs_out = points ? S::GsPrim::kPoints : lines ? S::GsPrim::kLines : S::GsPrim::kTriangles;
    key.pass = static_cast<uint8_t>(1 + static_cast<uint32_t>(s.gs_in));
    key.pass_id = st.fs && any_program(ps(st.fs)).prim_id;
    key.polygon = dr.prim == abi::PipePrim::kQuads || dr.prim == abi::PipePrim::kQuadStrip || dr.prim == abi::PipePrim::kPolygon;
    return st.vs_ir ? variant(d, ps(st.vs), *st.vs_ir, key, s.vs->prog.vue, nullptr, &out) : nullptr;
}

bool setup_draw(Device& d, P::State& st, const P::Draw& dr, DrawSetup& s, StageBind* gs_stage) {
    const VarKey vkey = stage_key(d, st, 0, st.vs);
    s.vs = vkey.plain() ? ps(st.vs)->var[0][0] : st.vs_ir ? variant(d, ps(st.vs), *st.vs_ir, vkey, {}) : nullptr;
    if (!s.vs) return no(d, "vertex program variant");
    const bool streams = st.so.nbuf && hw_caps(d).gs_streams;
    if (st.gs && st.gs_ir) s.gs_in = st.gs_ir->gs_in, s.gs_out = st.gs_ir->gs_out;
    if (streams) s.gs = stream_program(d, st, dr, s);
    else if (st.gs && st.gs_ir) s.gs = variant(d, ps(st.gs), *st.gs_ir, gs_key(d, st, dr), s.vs->prog.vue);
    if ((st.gs || streams) && !s.gs) return no(d, "geometry program variant");
    if (s.gs) s.gs_stage = gs_stage;
    if (st.gs && !setup_stage(d, st, P::kStageGs, *s.gs, *gs_stage)) return false;
    VarKey fkey = st.fs ? stage_key(d, st, 1, st.fs) : VarKey{};
    if (st.fs && !hw_caps(d).polygon_ids && any_program(ps(st.fs)).prim_id) { // two triangles per quad, one polygon per draw
        const bool quads = dr.prim == abi::PipePrim::kQuads || dr.prim == abi::PipePrim::kQuadStrip;
        fkey.id_shift = quads ? 1 : dr.prim == abi::PipePrim::kPolygon ? 31 : 0;
    }
    s.samples = P::target_samples(st), s.ms = st.ms;
    if (st.fs && st.fs_ir && hw_caps(d).sample_shading && s.samples > 1 && (st.rs.flags & abi::kPipeRsMultisample)) {
        fkey.per_sample = st.ms.per_sample(s.samples) || S::per_sample(*st.fs_ir);
        if (fkey.per_sample || any_program(ps(st.fs)).sample_table) fkey.samples = static_cast<uint8_t>(s.samples);
    }
    s.fs = st.fs ? fs_variant(d, st.fs, st.fs_ir, fkey, st.ncolor, st.rs.flags & abi::kPipeRsFlatShade,
                              st.ms.alpha_to_coverage, (s.gs ? s.gs : s.vs)->prog.vue)
                 : d.r3d->empty_fs;
    if (!s.fs) return no(d, "fragment program variant");
    s.nrt = st.ncolor;
    bool sized = false;
    for (uint32_t i = 0; i < st.ncolor; ++i) {
        s.blend[i] = st.blend[i];
        // Factors of a second colour the program does not deliver: undefined in the APIs, not allowed by the hardware
        if (s.blend[i].dual_source() && (i || !s.fs->prog.dual_source)) s.blend[i].enable = false;
        // Unbound target: null surface (address 0), writes disabled
        if (!st.color[i].valid()) {
            s.rt[i] = HwSurf{}, s.blend[i].color_mask = 0, s.blend[i].enable = s.blend[i].logic = false;
            continue;
        }
        if (!color_target(d, st.color[i], false, s.rt[i])) return no(d, "colour target shadow");
        s.rt_alpha_one[i] = P::fmt_info(st.color[i].fmt).comps < 4;
        s.blend[i].logic &= P::fmt_info(st.color[i].fmt).kind != P::kFloat;
        s.fb_width = sized && s.fb_width < st.color[i].width ? s.fb_width : st.color[i].width;
        s.fb_height = sized && s.fb_height < st.color[i].height ? s.fb_height : st.color[i].height;
        s.layers = s.layers > st.color[i].layers ? s.layers : st.color[i].layers;
        sized = true;
    }
    for (uint32_t k = 0; k < 4; ++k) s.blend_color[k] = st.blend_color[k];
    if (st.zs.valid()) {
        const P::DepthStencil& ds = st.ds;
        s.has_depth = ds.depth_test || ds.depth_write;
        s.has_stencil = ds.stencil && has_stencil(st.zs);
        const bool writes = ds.front.writemask || ds.back.writemask, one = hw_caps(d).zs_combined && s.has_stencil;
        if (one) s.has_depth = true, s.has_stencil = false; // in the same buffer
        if (s.has_depth && !zs_target(d, st.zs, ShadowKind::kDepth, ds.depth_write || (one && writes), false, s.depth))
            return no(d, "depth target shadow");
        if (s.has_stencil && !zs_target(d, st.zs, ShadowKind::kStencil, writes, false, s.stencil))
            return no(d, "stencil target shadow");
        s.fb_width = sized && s.fb_width < st.zs.width ? s.fb_width : st.zs.width;
        s.fb_height = sized && s.fb_height < st.zs.height ? s.fb_height : st.zs.height;
        s.layers = s.layers > st.zs.layers ? s.layers : st.zs.layers;
    } else if (!sized) { // no target: the viewport and the scissor alone limit the draw
        s.fb_width = s.fb_height = hw_caps(d).max_dim, s.layers = hw_caps(d).max_layers;
    }
    s.ds = st.ds, s.rs = st.rs, s.views = st.views;
    for (uint32_t i = 0; i < s.views; ++i) s.view[i] = P::view(st, i);
    if (!setup_stage(d, st, 0, *s.vs, s.stage[0]) || !setup_stage(d, st, 1, *s.fs, s.stage[1])) return false;
    for (uint32_t i = 0; i < P::kMaxVertexBuffers; ++i) {
        const P::VertexBuffer& v = st.vb[i];
        if (!v.mem.size) continue;
        s.vb[i].addr = pool_va(d, v.mem), s.vb[i].size = v.mem.size > 0xffffffffu ? 0xffffffffu : uint32_t(v.mem.size);
        s.vb[i].stride = v.stride, s.vb[i].divisor = v.divisor;
    }
    if (st.edge.on && !st.gs) { // the edges of geometry shader output all are boundaries
        const uint64_t n = st.edge.mem.size;
        s.edge.addr = pool_va(d, st.edge.mem), s.edge.size = n > 0xffffffffu ? 0xffffffffu : uint32_t(n);
        s.edge.stride = st.edge.stride, s.edge_flags = true;
    }
    for (uint32_t i = 0; i < st.nattrib; ++i) {
        const P::Attrib& a = st.attrib[i];
        if (a.location >= P::kMaxAttribs) continue;
        HwElem& e = s.elem[a.location];
        const P::FmtInfo& fi = P::fmt_info(a.fmt);
        e.vb = a.slot, e.offset = a.offset, e.format = fmt_vtx(a.fmt), e.comps = fi.comps, e.bytes = fi.bytes;
        e.integer = fi.kind == P::kUint || fi.kind == P::kSint, e.bgra = fi.bgra;
        s.elem_valid[a.location] = true;
    }
    for (uint32_t l = 0; l < P::kMaxAttribs; ++l)
        for (uint32_t k = 0; k < 4; ++k) s.elem_const[l][k] = st.attrib_value[l][k];
    s.so = st.so;
    for (uint32_t i = 0; i < s.so.nbuf; ++i) s.so_addr[i] = pool_va(d, s.so.buf[i].mem);
    if (streams) {
        const uint32_t vertices = s.gs_out == S::GsPrim::kPoints ? 1 : s.gs_out == S::GsPrim::kLines ? 2 : 3;
        if (!setup_stream_index(d, s, vertices)) return false;
    } else if (!setup_stream_pos(d, s)) {
        return false;
    }
    if (dr.indexed) {
        s.ib_addr = pool_va(d, st.ib.mem), s.ib_bytes = st.ib.index_bytes;
        s.ib_size = st.ib.mem.size > 0xffffffffu ? 0xffffffffu : uint32_t(st.ib.mem.size);
        s.ib_restart = st.ib.restart, s.restart_index = st.ib.restart_index;
    }
    s.draw = dr;
    return true;
}

// Open draws share a batch until its state reaches this size (binding tables stay below 64 KB).
constexpr uint32_t kOpenBatchState = 32 * 1024;

using Range = OpenDraws::Range;

// Textures with several levels only exist as shadows, which draws do not write.
Range range_of(const HwSurf& s) {
    if (s.bytes) return {s.addr, s.addr + s.bytes};
    const uint32_t rows = s.qpitch > s.height ? s.qpitch : s.height;
    const uint64_t all = uint64_t{rows} * (s.depth ? s.depth : 1) + uint64_t{s.layer} * s.qpitch;
    return {s.addr, s.addr + s.pitch * (s.tiled_y ? (all + 31) & ~uint64_t{31} : all)};
}
bool meet(const Range& a, const Range& b) { return a.start < b.end && b.start < a.end; }
bool same_surf(const HwSurf& a, const HwSurf& b) {
    return a.addr == b.addr && a.format == b.format && a.pitch == b.pitch && a.width == b.width && a.height == b.height &&
           a.tiled_y == b.tiled_y && a.depth == b.depth;
}

// Undoes a partly written addition to a batch
struct BatchMark {
    size_t cmd, state, relocs;
    explicit BatchMark(const Batch& b) : cmd(b.cmd.size()), state(b.state.size()), relocs(b.relocs.size()) {}
    void rewind(Batch& b) const { b.oom = !(b.cmd.resize(cmd) && b.state.resize(state) && b.relocs.resize(relocs)); }
};

// A draw without depth or stencil tests leaves the buffers of the draws before it bound, if they cover its targets.
void keep_zs(const OpenDraws& o, DrawSetup& s, bool combined) {
    if (!o.open || o.samples != s.samples) return;
    auto covers = [&](const HwSurf& z) { return z.width >= s.fb_width && z.height >= s.fb_height && z.depth >= s.layers; };
    if (!s.has_depth && o.has_depth && covers(o.depth)) {
        s.has_depth = true, s.depth = o.depth, s.ds.depth_test = s.ds.depth_write = false;
        if (combined) s.ds.stencil = false;
    }
    if (!s.has_stencil && o.has_stencil && covers(o.stencil)) s.has_stencil = true, s.stencil = o.stencil, s.ds.stencil = false;
}

bool same_targets(const OpenDraws& o, const DrawSetup& s) {
    if (o.fb_width != s.fb_width || o.fb_height != s.fb_height) return false; // the drawing rectangle of the batch
    if (o.nrt != s.nrt || o.samples != s.samples || o.has_depth != s.has_depth || o.has_stencil != s.has_stencil) return false;
    for (uint32_t i = 0; i < s.nrt; ++i)
        if (!same_surf(o.rt[i], s.rt[i])) return false;
    return (!s.has_depth || same_surf(o.depth, s.depth)) && (!s.has_stencil || same_surf(o.stencil, s.stencil));
}

// The open draws write into r
bool draws_write(const OpenDraws& o, const Range& r) {
    for (uint32_t i = 0; i < o.nrt; ++i)
        if (o.rt[i].bound() && meet(range_of(o.rt[i]), r)) return true;
    for (const Range& x : o.streams)
        if (meet(x, r)) return true;
    return (o.has_depth && meet(range_of(o.depth), r)) || (o.has_stencil && meet(range_of(o.stencil), r));
}

bool draws_read(const OpenDraws& o, const Range& r) {
    for (const Range& x : o.reads)
        if (meet(x, r)) return true;
    return false;
}

// Bytes of a vertex buffer the draw fetches
Range vertex_range(const DrawSetup& s, uint32_t vb) {
    const HwVb& v = s.vb[vb];
    const Range all{v.addr, v.addr + v.size};
    uint64_t first, last, tail = 0;
    if (v.divisor) {
        first = s.draw.base_instance, last = first + (s.draw.instances ? s.draw.instances - 1 : 0) / v.divisor;
    } else if (!s.draw.indexed) {
        first = s.draw.first, last = first + (s.draw.count ? s.draw.count - 1 : 0);
    } else {
        const int64_t lo = int64_t{s.draw.min_index} + s.draw.base_vertex, hi = int64_t{s.draw.max_index} + s.draw.base_vertex;
        if (s.draw.max_index == 0xffffffffu || lo < 0) return all;
        first = static_cast<uint64_t>(lo), last = static_cast<uint64_t>(hi);
    }
    for (uint32_t l = 0; l < P::kMaxAttribs; ++l)
        if (const HwElem& e = s.elem[l]; s.elem_valid[l] && e.vb == vb && e.offset + e.bytes > tail) tail = e.offset + e.bytes;
    const uint64_t a = v.addr + first * v.stride, b = v.addr + last * v.stride + tail;
    return {a < all.end ? a : all.end, b < all.end ? b : all.end};
}

// Memory the draw reads, appended to out
bool read_ranges(const DrawSetup& s, gpu::Vec<Range>& out) {
    bool ok = true;
    auto add = [&](const Range& r) {
        if (r.start == r.end) return;
        if (!out.empty() && out.back().start <= r.start && r.start <= out.back().end) { // streamed data
            if (r.end > out.back().end) out.back().end = r.end;
            return;
        }
        ok = out.push(r) && ok;
    };
    for (uint32_t i = 0; i < P::kMaxVertexBuffers; ++i)
        if (s.vb[i].size && !s.vb[i].local) add(vertex_range(s, i));
    if (s.edge_flags) add({s.edge.addr, s.edge.addr + s.edge.size});
    if (s.draw.indexed) {
        const uint64_t a = s.ib_addr + uint64_t{s.draw.first} * s.ib_bytes, e = s.ib_addr + s.ib_size;
        const uint64_t b = a + uint64_t{s.draw.count} * s.ib_bytes;
        add({a < e ? a : e, b < e ? b : e});
    }
    auto stage = [&](const StageBind& x) {
        for (const HwCbuf& c : x.cb)
            if (!c.cpu && c.bytes) add({c.addr, c.addr + c.bytes});
        for (const HwCbuf& c : x.buf)
            if (c.bytes) add({c.addr, c.addr + c.bytes});
        for (const HwSurf& t : x.tex)
            if (t.bound() && !t.local) add(range_of(t));
    };
    stage(s.stage[0]), stage(s.stage[1]);
    if (s.gs) stage(*s.gs_stage);
    return ok;
}

// Adds the draw to the open batch, or to a new one where it cannot follow the draws in there.
bool append_draw(Device& d, const DrawSetup& s) {
    OpenDraws& o = d.r3d->od;
    gpu::Vec<Range> reads;
    if (!read_ranges(s, reads)) return false;
    bool next = o.open && same_targets(o, s) && o.draws.state.size() * 4 < kOpenBatchState;
    for (const Range& r : reads) next = next && !draws_write(o, r);
    for (uint32_t i = 0; i < s.so.nbuf; ++i) {
        const Range r{s.so_addr[i], s.so_addr[i] + s.so.buf[i].mem.size};
        next = next && !draws_write(o, r) && !draws_read(o, r);
    }
    UrbRows rows;
    if (const uint32_t n = (s.vs->prog.vue_slots + 3) / 4; n > rows.vs) rows.vs = n;
    if (s.gs) rows.gs = s.gs->prog.gs_entry_rows;
    next = next && o.urb.holds(rows);
    if (o.open && !next && !draws_submit(d)) return false;
    if (!next) o.urb = rows;
    const BatchMark at(o.draws);
    if (!emit_draw(d, o.draws, s, next, o.urb)) { // the draws before it stay complete
        at.rewind(o.draws);
        if (!next) d.r3d->d16 = -1;
        return false;
    }
    o.open = true;
    o.fb_width = s.fb_width, o.fb_height = s.fb_height;
    o.nrt = s.nrt, o.samples = s.samples, o.depth = s.depth, o.stencil = s.stencil, o.has_depth = s.has_depth, o.has_stencil = s.has_stencil;
    for (uint32_t i = 0; i < s.nrt; ++i) o.rt[i] = s.rt[i];
    for (uint32_t i = 0; i < s.so.nbuf; ++i)
        if (!o.streams.push({s.so_addr[i], s.so_addr[i] + s.so.buf[i].mem.size})) return draws_submit(d);
    for (const Range& r : reads)
        if (o.reads.empty() || r.start < o.reads.back().start || r.end > o.reads.back().end)
            if (!o.reads.push(r)) return draws_submit(d);
    return true;
}

bool draw_hook(FbDev* self, P::State& st, const P::Draw& dr) {
    Device& d = dev(self);
    if (!d.r3d || !d.r3d->ok) return no(d, "no render engine");
    if (!st.vs) return no(d, "no vertex shader");
    // shadows are refreshed by their own submissions before the draw batch is built
    DrawSetup* s = gpu::make<DrawSetup>();
    const bool gs = st.gs || (st.so.nbuf && hw_caps(d).gs_streams);
    StageBind* gs_stage = gs ? gpu::make<StageBind>() : nullptr;
    if (!s || (gs && !gs_stage)) return gpu::destroy(s), gpu::destroy(gs_stage), no(d, "out of memory");
    ++d.r3d->serial;
    bool ok = setup_draw(d, st, dr, *s, gs_stage), counts = false;
    HwQuery* q[kCountKinds];
    for (uint32_t k = 0; k < kCountKinds; ++k) {
        q[k] = (k == kCountSamples ? st.count_samples : st.count_prims) ? d.r3d->query[k] : nullptr;
        if (!q[k]) continue;
        s->count[k] = {q[k]->counted ? 0 : q[k]->open.gtt, q[k]->open.gtt + 8}, counts = true;
    }
    s->statistics = s->count[kCountSamples].end || !d.r3d->query[kCountSamples]; // no draw counts in somebody else's query
    if (ok) keep_zs(d.r3d->od, *s, hw_caps(d).zs_combined);
    if (ok && !scratch_ready(d, *s)) ok = no(d, "scratch space");
    ok = ok && (append_draw(d, *s) || no(d, "draw batch")) && (!counts || draws_submit(d) || no(d, "query submission"));
    for (HwQuery* x : q)
        if (ok && x) x->counted = true;
    for (size_t k = d.r3d->stream_pos.size(); !ok && s->so_count && k-- > 0;) // nothing to append to
        if (d.r3d->stream_pos[k].pos.gtt == s->so_count) stream_forget(*d.r3d, k);
    if (ok)
        for (uint32_t i = 0; i < st.ncolor; ++i)
            if (st.color[i].valid()) shadows_gpu_wrote(d, st.color[i].mem);
    gpu::destroy(s), gpu::destroy(gs_stage);
    return ok;
}

P::Mem written(const P::Image& im, const ImageLevel& l) {
    return {im.tex.mem.vram + l.offset, l.texels * P::fmt_info(im.tex.fmt).bytes};
}

// Images as buffers of texels, split where they exceed the size of such a surface
bool setup_images(Device& d, const P::State& st, ComputeSetup& s, Images& out) {
    uint32_t bti = eu::kBtImage;
    const uint32_t raw = hw_caps(d).raw_images;
    for (const S::Image& i : st.cs_ir->images) {
        const P::Image& im = st.img[i.unit];
        eu::ImageAccess& a = out.access[i.unit];
        uint32_t surface = 0;
        uint64_t texels = 0;
        ImageLevel l;
        if (im.bound()) {
            if (!fmt_image(im.tex.fmt, raw, a, surface) || !image_level(im, l)) return no(d, "image format or layout", pipe_ev(im.tex.fmt));
            texels = l.texels;
            if (!before_gpu_write(d, written(im, l))) return no(d, "image sync");
            const uint32_t dims[4] = {l.width, l.height, l.depth, l.row};
            __builtin_memcpy(s.driver[1 + i.unit], dims, sizeof(dims));
        } else if (raw) {
            a.pack = eu::ImageAccess::Pack::kUint, a.bytes = 4, a.atomic = false;
        }
        const uint32_t n = texels && !raw ? static_cast<uint32_t>((texels - 1) >> eu::kImageTexelBits) + 1 : 1; // unbound: a null surface
        if (n > eu::kBtEnd - bti) return no(d, "images too large");
        a.bti = static_cast<uint8_t>(bti), a.surfaces = static_cast<uint8_t>(n);
        const uint32_t bytes = P::fmt_info(im.tex.fmt).bytes;
        if (raw && texels) { // a surface of whole dwords
            const uint64_t at = pool_va(d, im.tex.mem) + l.offset;
            a.skew = at & (raw - 1);
            const uint64_t size = (a.skew + texels * bytes + 3) & ~uint64_t{3};
            if (size > 0x7fffffffu) return no(d, "image too large");
            HwSurf h;
            h.type = kSurftypeBuffer, h.pitch = 1, h.width = static_cast<uint32_t>(size), h.addr = at - a.skew;
            if (!s.images.push({bti, h})) return no(d, "out of memory");
            texels = 0;
        }
        if (!out.key.push(static_cast<uint32_t>(im.bound() ? im.tex.fmt : P::PipeFmt::kNone) | n << 16 | uint32_t{a.skew} << 24))
            return no(d, "out of memory");
        for (uint32_t k = 0; texels; ++k) {
            const uint64_t part = texels < kMaxTexelBuffer ? texels : kMaxTexelBuffer;
            HwSurf h;
            h.type = kSurftypeBuffer, h.format = surface, h.width = static_cast<uint32_t>(part), h.pitch = bytes;
            h.addr = pool_va(d, im.tex.mem) + l.offset + (uint64_t{k} << eu::kImageTexelBits) * bytes;
            if (!s.images.push({bti + k, h})) return no(d, "out of memory");
            texels -= part;
        }
        bti += n;
    }
    s.image_end = st.cs_ir->images.empty() ? 0 : bti;
    return true;
}

bool setup_dispatch(Device& d, P::State& st, const P::Dispatch& x, ComputeSetup& s) {
    const S::Module& ir = *st.cs_ir;
    Images images;
    if (!setup_images(d, st, s, images)) return false;
    for (const S::StorageBuf& sb : ir.sbufs)
        if (!storage_buffer(d, st.sbuf[sb.binding], sb.writes, s.stage.buf[sb.binding])) return false;
        else s.driver[eu::kCsSizes + sb.binding / 4][sb.binding % 4] = s.stage.buf[sb.binding].bytes / 4;
    if (x.indirect.size) {
        if (!before_gpu_read(d, x.indirect)) return no(d, "indirect buffer sync");
        s.indirect = pool_va(d, x.indirect);
    }
    for (uint32_t k = 0; k < 3; ++k) s.groups[k] = s.driver[0][k] = x.groups[k], s.local_size[k] = ir.local_size[k];
    s.shared_bytes = ir.shared_bytes;
    const VarKey key = stage_key(d, st, P::kStageCs, st.cs);
    s.cs = !key.plain() || !ir.images.empty() ? variant(d, ps(st.cs), ir, key, {}, &images) : ps(st.cs)->var[0][0];
    if (!s.cs) return no_else(d, "compute program variant");
    return setup_stage(d, st, P::kStageCs, *s.cs, s.stage) && (scratch_grow(d, kScratchCs, s.cs->prog.scratch) || no(d, "scratch space"));
}

// Counts for hardware that cannot read them itself: waits for the work that may write them
bool read_counts(Device& d, P::Dispatch& x) {
    if (!before_cpu_access(d, x.indirect, false) || !gpu_idle(d)) return false;
    const auto* p = reinterpret_cast<const volatile uint32_t*>(pool_cpu(d, x.indirect.vram));
    for (uint32_t k = 0; k < 3; ++k) x.groups[k] = abi::le32_to_cpu(p[k]);
    x.indirect = {};
    return true;
}

[[maybe_unused]] bool dispatch_hook(FbDev* self, P::State& st, const P::Dispatch& call) {
    Device& d = dev(self);
    if (!d.r3d || !d.r3d->ok) return no(d, "no render engine");
    if (!st.cs || !st.cs_ir) return no(d, "no compute shader");
    P::Dispatch x = call;
    if (x.indirect.size && x.indirect.size < 12) return no(d, "indirect buffer");
    if (x.indirect.size && !hw_caps(d).cs_indirect && !read_counts(d, x)) return no_else(d, "indirect buffer sync");
    for (uint32_t k = 0; k < 3 && !x.indirect.size; ++k)
        if (!x.groups[k] || x.groups[k] > P::kMaxGroups) return true;
    auto* s = gpu::make<ComputeSetup>();
    if (!s) return no(d, "out of memory");
    ++d.r3d->serial;
    Batch b;
    bool ok = setup_dispatch(d, st, x, *s);
    ok = ok && ((emit_compute(d, b, *s) && render_submit(d, b)) || no_else(d, "dispatch batch"));
    gpu::destroy(s);
    if (!ok) return false;
    for (const S::StorageBuf& sb : st.cs_ir->sbufs)
        if (sb.writes && st.sbuf[sb.binding].size) shadows_gpu_wrote(d, st.sbuf[sb.binding]);
    for (const S::Image& i : st.cs_ir->images)
        if (ImageLevel l; i.writes && image_level(st.img[i.unit], l)) shadows_gpu_wrote(d, written(st.img[i.unit], l));
    return true;
}

P::Rect clear_rect(const P::State& st, uint32_t w, uint32_t h) {
    P::Rect r{0, 0, w, h};
    if (st.scissor_en) {
        const uint64_t x1 = uint64_t{st.scissor.x} + st.scissor.w, y1 = uint64_t{st.scissor.y} + st.scissor.h;
        r.x = st.scissor.x < w ? st.scissor.x : w, r.y = st.scissor.y < h ? st.scissor.y : h;
        r.w = static_cast<uint32_t>((x1 < w ? x1 : w) - r.x), r.h = static_cast<uint32_t>((y1 < h ? y1 : h) - r.y);
    }
    return r;
}

// Clears honour the scissor and, without kPipeClearNoMasks, the colour / depth / stencil write masks.
bool clear_hook(FbDev* self, P::State& st, const P::Clear& c) {
    Device& d = dev(self);
    if (!d.r3d || !d.r3d->ok) return no(d, "no render engine");
    const bool nomask = c.mask & abi::kPipeClearNoMasks;
    if (c.mask & abi::kPipeClearColor)
        for (uint32_t i = 0; i < st.ncolor; ++i) {
            const P::Surface& s = st.color[i];
            const uint8_t m = nomask ? 0xf : st.blend[i].color_mask & 0xf;
            if (!s.valid() || !m) continue;
            const P::Rect r = clear_rect(st, s.width, s.height);
            if (!r.w || !r.h) continue;
            uint32_t bits[4];
            if (P::fmt_is_integer(s.fmt)) __builtin_memcpy(bits, c.color_bits, sizeof(bits));
            else __builtin_memcpy(bits, c.color, sizeof(bits));
            const bool full = m == 0xf && !r.x && !r.y && r.w == s.width && r.h == s.height;
            HwSurf t;
            ++d.r3d->serial;
            if (s.samples > 1) {
                if (!ms_clear_color(d, s, r, bits, m)) return no(d, "multisampled colour clear", pipe_ev(s.fmt));
                continue;
            }
            if (!color_target(d, s, full, t)) return no(d, "colour target shadow");
            for (uint32_t l = 0; l < s.layers; ++l)
                if (!rect_clear_color(d, layer_of(t, l), r, bits, m)) return no(d, "colour clear", pipe_ev(s.fmt));
            shadows_gpu_wrote(d, s.mem);
        }
    const P::Surface& z = st.zs;
    if (!z.valid() || !(c.mask & (abi::kPipeClearDepth | abi::kPipeClearStencil))) return true;
    const bool cd = (c.mask & abi::kPipeClearDepth) && (nomask || st.ds.depth_write);
    const uint8_t sm = (c.mask & abi::kPipeClearStencil) && has_stencil(z)
                           ? (nomask ? 0xff : st.ds.front.writemask)
                           : 0;
    const P::Rect r = clear_rect(st, z.width, z.height);
    if (!r.w || !r.h || (!cd && !sm)) return true;
    return depth_clear(d, z, r, cd, c.depth, sm, c.stencil) || no_else(d, "depth clear");
}

// May the copy read what it writes? Different views of the same memory count as overlapping.
bool rects_overlap(const P::Surface& a, const P::Rect& ar, const P::Surface& b, const P::Rect& br) {
    if (a.mem.vram >= b.mem.vram + b.mem.size || b.mem.vram >= a.mem.vram + a.mem.size) return false;
    if (a.mem.vram != b.mem.vram || a.pitch != b.pitch || P::fmt_info(a.fmt).bytes != P::fmt_info(b.fmt).bytes) return true;
    return ar.x < br.x + br.w && br.x < ar.x + ar.w && ar.y < br.y + br.h && br.y < ar.y + ar.h;
}

// Integer format with texels of that size, kNone without one
abi::PipeFmt uint_fmt(uint32_t bytes) {
    using F = abi::PipeFmt;
    return bytes == 1 ? F::kR8Uint : bytes == 2 ? F::kR16Uint : bytes == 4 ? F::kR32Uint : bytes == 8 ? F::kR32G32Uint
         : bytes == 16 ? F::kR32G32B32A32Uint : F::kNone;
}

// Format whose blits copy the texels of a depth format unchanged, other formats as they are
abi::PipeFmt blit_fmt(abi::PipeFmt f) { return P::fmt_info(f).kind == P::kDepth ? uint_fmt(P::fmt_info(f).bytes) : f; }

// Blit of sr, or of the pixels dr of the blit part, which read texels of sr
bool blit_rect(Device& d, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
               abi::PipeFilter f, bool mirror_x, bool mirror_y, const P::Blit* part = nullptr) {
    P::Surface ds = dst, ss = src;
    if (ds.fmt != ss.fmt && (blit_fmt(ds.fmt) != ds.fmt || blit_fmt(ss.fmt) != ss.fmt))
        return no(d, "depth blit between formats dst<<8|src", pipe_ev(ds.fmt) << 8 | pipe_ev(ss.fmt));
    ds.fmt = blit_fmt(ds.fmt), ss.fmt = blit_fmt(ss.fmt);
    // Unfiltered blits within a format copy its texels as integers: float formats would change the bits of NaN
    if (ds.fmt == ss.fmt && !P::fmt_info(ds.fmt).compressed && ds.samples <= 1 && ss.samples <= 1 &&
        (f == abi::PipeFilter::kNearest || (!part && dr.w == sr.w && dr.h == sr.h)))
        if (const abi::PipeFmt bits = uint_fmt(P::fmt_info(ds.fmt).bytes); bits != abi::PipeFmt::kNone && fmt_render(bits))
            ds.fmt = ss.fmt = bits;
    if (!d.r3d || !d.r3d->ok) return no(d, "no render engine");
    if (!fmt_render(ds.fmt) || fmt_tex(ss.fmt) == kNoSurfaceFormat)
        return no(d, "blit formats dst<<8|src", pipe_ev(ds.fmt) << 8 | pipe_ev(ss.fmt));
    const P::FmtInfo &di = P::fmt_info(ds.fmt), &si = P::fmt_info(ss.fmt);
    const bool dint = di.kind == P::kUint || di.kind == P::kSint, sint = si.kind == P::kUint || si.kind == P::kSint;
    if (dint != sint) return no(d, "blit between integer and float formats"); // not defined for blits
    HwSurf from, to;
    ++d.r3d->serial;
    if (rects_overlap(ds, dr, ss, sr)) { // the linear paths copy in bands
        if (!before_gpu_write(d, ds.mem) || !before_gpu_read(d, ss.mem)) return no(d, "blit surface sync");
        to = rt_surf(d, ds), from = rt_surf(d, ss);
    } else if (!color_target(d, ds, false, to) || !color_source(d, ss, from)) {
        return no(d, "blit surface shadow");
    }
    const bool copy = !part && !mirror_x && !mirror_y && ds.fmt == ss.fmt && dr.w == sr.w && dr.h == sr.h;
    const bool done = !copy ? false
                      : from.tiled_y || to.tiled_y
                          ? d.blt_tiled && blt_copy(d, di.bytes, {to.addr, to.pitch, to.tiled_y}, dr.x, dr.y,
                                                    {from.addr, from.pitch, from.tiled_y}, sr.x, sr.y, dr.w, dr.h)
                          : blt_blit(d, ds, dr, ss, sr);
    if (sint) f = abi::PipeFilter::kNearest;
    if (!done && !(part ? rect_blit(d, to, dr, from, *part, f, sint) : rect_blit(d, to, dr, from, sr, f, sint, mirror_x, mirror_y)))
        return no(d, "blit draw");
    shadows_gpu_wrote(d, ds.mem);
    return true;
}

bool blit_hook(FbDev* self, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
               abi::PipeFilter f, bool mirror_x, bool mirror_y) {
    return blit_rect(dev(self), dst, dr, src, sr, f, mirror_x, mirror_y);
}

// Scaled colour blits with a clip, or a source rectangle that reaches beyond the surface
bool blit_scaled(Device& d, const P::Surface& dst, const P::Surface& src, const P::Blit& b) {
    const P::BlitSpan x = P::blit_span(b, 0, dst.width, src.width), y = P::blit_span(b, 1, dst.height, src.height);
    if (x.empty() || y.empty()) return true;
    const P::Rect dr{x.p0, y.p0, x.p1 - x.p0, y.p1 - y.p0};
    // the texels that are read, with the neighbours of filtering
    const auto lo = [](float a, float z) { const float v = (a < z ? a : z) - 1.0f; return v > 0.0f ? static_cast<uint32_t>(v) : 0u; };
    const auto hi = [](float a, float z, uint32_t n) { const float v = (a < z ? z : a) + 2.0f; return v < static_cast<float>(n) ? static_cast<uint32_t>(v) : n; };
    P::Rect sr{lo(x.s0, x.s1), lo(y.s0, y.s1), hi(x.s0, x.s1, src.width), hi(y.s0, y.s1, src.height)};
    sr.w -= sr.x, sr.h -= sr.y;
    return blit_rect(d, dst, dr, src, sr, b.filter, false, false, &b);
}

uint64_t tex_size_hook(FbDev* self, const P::Texture& t) { return ms_tex_size(dev(self), t); }

bool blit_region_hook(FbDev* self, const P::Surface& dst, const P::Surface& src, const P::Blit& b) {
    Device& d = dev(self);
    if (!d.r3d || !d.r3d->ok) return false;
    ++d.r3d->serial;
    if (blit_region(d, dst, src, b)) return true;
    return b.mask == abi::kPipeBlitColor && dst.samples == 1 && src.samples == 1 && !P::unscaled(b) && blit_scaled(d, dst, src, b);
}

bool mono_hook(FbDev* self, uint32_t dst_off, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
               uint32_t fg, uint32_t bg, const uint8_t* bits, size_t len) {
    Device& d = dev(self);
    const uint32_t max = hw_caps(d).max_dim;
    if (!d.r3d || !d.r3d->ok || !bits || !w || !h || !pitch_px || pitch_px > max || (dst_off & 3)) return false;
    if (x > pitch_px || w > pitch_px - x || y > max || h > max - y || (uint64_t{w} + 7) / 8 * h > len) return false;
    const uint32_t pitch = pitch_px * 4;
    const uint64_t first = dst_off + uint64_t{y} * pitch, bytes = uint64_t{h} * pitch;
    if (!pool_has(d, first, bytes)) return false;
    const P::Mem m{first, bytes};
    HwSurf s;
    s.addr = pool_gtt(d) + first, s.format = fmt_uint_alias(4), s.integer = true;
    s.width = pitch_px, s.height = h, s.pitch = pitch;
    if (!before_gpu_write(d, m) || !rect_mono(d, s, P::Rect{x, 0, w, h}, fg & 0xffffff, bg & 0xffffff, bits)) return false;
    shadows_gpu_wrote(d, m);
    return true;
}

// Writes in order with the draws, without waiting for them: the data travels in the batch.
bool write_rows_hook(FbDev* self, uint64_t dst, uint64_t pitch, const void* data, uint32_t row, uint32_t rows) {
    constexpr uint64_t kMaxStore = 16 * 1024; // the command streamer stores slower than a draw copies
    constexpr uint64_t kMaxOpenWrites = 256 * 1024;
    Device& d = dev(self);
    if (!row || !rows) return true;
    if (pitch < row && rows > 1) return false;
    const uint64_t span = pitch * (rows - 1) + row;
    if (!pool_has(d, dst, span)) return false;
    const P::Mem m{dst, span};
    const auto* s = static_cast<const uint8_t*>(data);
    if (!d.r3d || !d.r3d->ok || !d.rcs->ok) {
        if (!before_cpu_access(d, m, true) || !gpu_idle(d)) return false;
        for (uint32_t r = 0; r < rows; ++r) cpu_write(pool_cpu(d, dst) + r * pitch, s + size_t{r} * row, row);
        return true;
    }
    if (!before_gpu_write(d, m)) return false;
    const uint64_t va = pool_gtt(d) + dst;
    if (!((dst | pitch | row) & 3) && uint64_t{row} * rows <= kMaxStore) {
        OpenDraws& o = d.r3d->od;
        const Range r{va, va + span};
        if ((o.open && (draws_read(o, r) || draws_write(o, r))) || o.writes.cmd.size() * 4 > kMaxOpenWrites)
            if (!draws_submit(d)) return false;
        const BatchMark at(o.writes);
        if (!emit_store(d, o.writes, va, pitch, s, row, rows, !o.writes.cmd.size())) return at.rewind(o.writes), false;
    } else if (!rect_upload(d, va, pitch, s, row, rows)) {
        return false;
    }
    shadows_gpu_wrote(d, m);
    return true;
}

bool write_hook(FbDev* self, uint64_t dst, const void* data, uint32_t bytes) {
    return write_rows_hook(self, dst, bytes, data, bytes, 1);
}

bool copy_hook(FbDev* self, uint64_t dst, uint64_t src, uint64_t bytes) {
    Device& d = dev(self);
    if (!before_gpu_read(d, P::Mem{src, bytes}) || !before_gpu_write(d, P::Mem{dst, bytes})) return false;
    if (!blt_copy_linear(d, dst, src, bytes)) return false;
    shadows_gpu_wrote(d, P::Mem{dst, bytes});
    return true;
}

bool sync_read_hook(FbDev* self, uint64_t vram_off, uint32_t, uint32_t, uint32_t, uint32_t) {
    Device& d = dev(self);
    return before_cpu_access(d, P::Mem{vram_off, 1}, false) && gpu_idle(d);
}

void flush_hook(FbDev* self) {
    Device& d = dev(self);
    if (d.rcs && d.rcs->ok && (!d.r3d || draws_submit(d))) (void)request_flush(*d.rcs);
}

void wait_idle_hook(FbDev* self) {
    Device& d = dev(self);
    (void)shadows_to_linear(d); // the CPU may read or write any surface next
    (void)gpu_idle(d);
}

bool vram_reclaim_hook(FbDev* self) { return vram_reclaim(dev(self)); }

void vram_free_hook(FbDev* self, uint64_t vram_off, uint64_t bytes) { shadows_free(dev(self), {vram_off, bytes}); }

} // namespace

bool shaders_trim(Device& d, size_t bytes) {
    ShaderCache& c = d.r3d->shaders;
    if (c.unused() <= bytes) return false;
    while (c.unused() > bytes) pipe_shader_free(static_cast<PipeShader*>(c.evict()));
    return true;
}

void render_hook(Device& d) {
    if (!d.r3d || !d.r3d->ok) return;
    FbDev& b = fbdev(d);
    b.pipe_caps = caps_hook;
    b.pipe_fmt_caps = fmt_caps_hook;
    b.hw_stencil = true;
    b.pipe_shader_create = shader_create_hook;
    b.pipe_shader_destroy = shader_destroy_hook;
    b.pipe_draw = draw_hook;
    if constexpr (kCompute)
        if (hw_caps(d).compute) b.pipe_dispatch = dispatch_hook;
    b.pipe_draw_supported = supported_hook;
    b.pipe_clear = clear_hook;
    b.pipe_blit = blit_hook, b.pipe_blit_region = blit_region_hook, b.pipe_tex_size = tex_size_hook;
    b.pipe_write = write_hook, b.pipe_write_rows = write_rows_hook;
    b.pipe_copy = copy_hook;
    // linear surfaces take any multiple of the element size; every batch invalidates the read caches
    b.pipe_2d_pitch = 1, b.pipe_tex_linear = true, b.pipe_cpu_upload = true, b.pipe_tex_views = true;
    b.hw_blit_mono1bpp = mono_hook;
    query_hook(d);
    b.hw_flush = flush_hook;
    b.hw_wait_idle = wait_idle_hook;
    b.hw_sync_read = sync_read_hook;
    b.hw_vram_free = vram_free_hook;
    b.hw_vram_reclaim = vram_reclaim_hook, b.pipe_tex_vram = true;
}

} // namespace fb::INTEL_NS
