// Intel gpu::pipe hooks: capabilities, shaders, draws, clears, blits and ordered memory access
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "render.h"
#include "core/mem.h"
#include "core/shader/fragtest.h"
#include "core/util/prim_aa.h"

namespace fb::INTEL_NS {

namespace {

namespace P = gpu::pipe;
namespace S = gpu::shader;

// What a program depends on besides its module
struct VarKey {
    uint64_t clamp = 0;             // coordinates of GL_CLAMP samplers, 3 bits per unit
    uint32_t borders = 0;           // units with a border without HwCaps::int_borders
    S::TexBorder border[eu::kMaxTexUnits];
    uint32_t targets = 1;           // a broadcast colour goes to
    bool flat = false, a0 = false;  // shade model, CgOptions::alpha_to_coverage
    uint32_t pull = 0;              // constant buffers in GPU memory the hardware cannot copy
    uint16_t swizzle[eu::kMaxTexUnits] = {}; // channel selects the surfaces do not have (CgOptions::tex_swizzle)
    // Geometry programs with HwCaps::gs_streams
    uint8_t pass = 0;               // 1 + GsPrim: eu::stream_pass() of a vertex shader
    bool pass_id = false;           // with the primitive ids
    bool polygon = false, pv_first = false, strip = false; // CgOptions::gs_*
    uint8_t id_shift = 0;           // CgOptions::prim_id_shift
    uint8_t samples = 0;            // CgOptions::samples of programs that depend on them
    bool per_sample = false;
    bool own_depth = false;         // S::write_own_depth()
    S::FragmentTests tests;         // S::test_fragments()
    // Control programs: CgOptions::patch_vertices, domain and spacing, only isolines without HwCaps::tess_domain. Evaluation
    // programs: vertices of the patch and how many of the outputs before are values of the patch
    uint8_t patch_vertices = 0, patch_slots = 0;
    S::Domain domain = S::Domain::kTriangles;
    S::Spacing spacing = S::Spacing::kEqual;
    bool operator==(const VarKey& k) const {
        for (uint32_t u = 0; u < eu::kMaxTexUnits; ++u)
            if (swizzle[u] != k.swizzle[u] || ((borders | k.borders) >> u & 1 && !(border[u] == k.border[u]))) return false;
        return clamp == k.clamp && targets == k.targets && flat == k.flat && a0 == k.a0 && pull == k.pull && pass == k.pass &&
               pass_id == k.pass_id && polygon == k.polygon && pv_first == k.pv_first && strip == k.strip && id_shift == k.id_shift &&
               samples == k.samples && per_sample == k.per_sample && own_depth == k.own_depth && tests == k.tests &&
               patch_vertices == k.patch_vertices && patch_slots == k.patch_slots && domain == k.domain && spacing == k.spacing;
    }
    // As the program was first compiled, but for targets and flat
    bool plain() const {
        for (uint16_t s : swizzle)
            if (s) return false;
        return !clamp && !borders && !a0 && !pull && !id_shift && !samples && !own_depth && !tests.on;
    }
};

struct Variant {
    VarKey key;
    gpu::Vec<eu::VueSlot> prev; // outputs of the stage before
    gpu::Vec<uint32_t> images;  // Images::key
    gpu::Vec<eu::StreamOut> streams;
    HwShader* sh = nullptr;
};

// Image units of a shader as bound: how its program accesses them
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
struct LineProgram;
struct PipeShader : ShaderCache::Node {
    HwShader* var[2][P::kMaxTargets] = {};
    gpu::Vec<Variant*> variants;
    gpu::Vec<LineProgram*> lines; // what replaces it, or goes behind it, for smooth lines
    bool color0_all = false, color_in = false, linked = false;
};
struct LineProgram {
    uint64_t key = 0;
    PipeShader* sh = nullptr; // nullptr: cannot be built
    S::Module ir;
    uint16_t cb = 0; // constants of util::line_aa_params()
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
    c.features2 |= abi::kPipeFeat2Tex3dTarget;
    if (hw.samples > 1) c.features |= abi::kPipeFeatTexMs;
    c.features2 |= abi::kPipeFeat2SrgbRender | abi::kPipeFeat2MirrorClamp | abi::kPipeFeat2GroupVote | abi::kPipeFeat2FineDerivatives | abi::kPipeFeat2TargetReads |
                   abi::kPipeFeat2HelperInput | abi::kPipeFeat2FloatExchange;
    if (hw.sample_shading) c.features2 |= abi::kPipeFeat2SampleShading;
    if (hw.double_fma) c.features2 |= abi::kPipeFeat2DoubleFma;
    if (hw.bptc) c.features2 |= abi::kPipeFeat2TexBptc;
    if (hw.etc2) c.features2 |= abi::kPipeFeat2TexEtc2;
    if (hw.multi_viewport) c.features2 |= abi::kPipeFeat2MultiViewport | abi::kPipeFeat2VertexLayer;
    if (hw.cull_distance) c.features2 |= abi::kPipeFeat2CullDistance;
    if (hw.statistics) c.features2 |= abi::kPipeFeat2PipelineStats;
    if (hw.doubles) c.features2 |= abi::kPipeFeat2Doubles;
    if (hw.stencil_target) c.features2 |= abi::kPipeFeat2StencilTarget;
    if (hw.empty_samples) c.features2 |= abi::kPipeFeat2EmptySamples;
    if (hw.geometry) c.features |= abi::kPipeFeatGeometry, c.max_vertex_streams = hw.vertex_streams;
    if (hw.tessellation) {
        c.features2 |= abi::kPipeFeat2Tessellation;
        // one URB entry of 32 KB holds the outputs of a patch and the levels
        c.max_patch_vertices = S::kMaxPatchVertices, c.max_tess_level = S::kMaxTessLevel;
        c.max_tess_vec4s = eu::kMaxAttrs, c.max_patch_vec4s = 32, c.max_tess_total_vec4s = 1024;
    }
    if (hw.storage_range) c.max_gfx_storage_bufs = P::kMaxGfxStorageBufs, c.max_storage_range = hw.storage_range;
    if (hw.gfx_stores) c.features2 |= abi::kPipeFeat2FragmentStores, c.max_gfx_images = P::kMaxGfxImages;
    if (hw.gfx_stores) c.features2 |= hw.vertex_storage ? abi::kPipeFeat2VertexStores : abi::kPipeFeat2FragmentStorage;
    if (hw.stream_out) c.features |= abi::kPipeFeatStreamOut;
    if (hw.cube_arrays) c.features |= abi::kPipeFeatTexCubeArray;
    if (kCompute && hw.compute) {
        c.features |= abi::kPipeFeatCompute;
        // shared memory of a subslice a workgroup gets at most (INTERFACE_DESCRIPTOR_DATA)
        c.max_cs_threads = c.max_cs_size_x = c.max_cs_size_y = c.max_cs_size_z = eu::kMaxCsItems;
        c.max_cs_shared = 65536, c.max_cs_storage_bufs = eu::kMaxBufs, c.max_cs_images = eu::kMaxImageUnits;
    }
    c.max_gs_vertices = 256, c.max_gs_vec4s = 256, c.max_gs_inputs = c.max_gs_outputs = eu::kMaxAttrs;
    c.max_tex_size = c.max_cube_size = hw.max_dim, c.max_tex3d_size = kMaxSlices, c.max_layers = hw.max_layers;
    c.max_fs_units = c.max_vs_units = c.max_tex_bindings = hw.max_units, c.max_targets = P::kMaxTargets;
    c.max_attribs = P::kMaxAttribs, c.max_varyings = eu::kMaxAttrs, c.max_cbuf_vec4s = 4096;
    c.max_texel_buffer = kMaxTexelBuffer;
    c.max_vs_insts = c.max_fs_insts = c.max_temps = 0; // registers spill to scratch memory
    c.max_point_size = fbits(kMaxPointSize), c.max_line_width = fbits(kMaxLineWidth);
    c.point_size_gran = fbits(0.125f), c.line_width_gran = fbits(1.0f / 128.0f); // SF U8.3 / U3.7 fields
    c.max_gather_comps = 4, c.max_aniso = 16;
    c.samples_bits = c.timer_bits = 64, c.sample_counts = hw.samples;
}

uint32_t fmt_caps_hook(FbDev* self, abi::PipeFmt f) { return fmt_caps(hw_caps(dev(self)), f); }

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
    S::Module clamped, bordered, m;
    const S::Module* from = &ir;
    if (ok && key.clamp) {
        uint8_t units[eu::kMaxTexUnits];
        for (uint32_t u = 0; u < eu::kMaxTexUnits; ++u) units[u] = static_cast<uint8_t>(key.clamp >> (u * 3) & 7);
        ok = S::clamp_tex_coords(ir, units, eu::kMaxTexUnits, clamped), from = &clamped;
    }
    if (ok && key.borders) ok = S::int_tex_borders(*from, key.border, eu::kMaxTexUnits, bordered), from = &bordered;
    if (ok && key.pass) ok = eu::stream_pass(*from, static_cast<S::GsPrim>(key.pass - 1), key.pass_id, m), from = &m;
    if (ok && key.own_depth) ok = S::write_own_depth(*from, m), from = &m;
    if (ok && key.tests.on) {
        ok = S::test_fragments(*from, key.tests, m), from = &m;
        if (hw_caps(d).late_sample_count && key.tests.count) m.early_depth = true;
    }
    eu::CgOptions o;
    o.rt_count = static_cast<uint8_t>(key.targets), o.flatshade = key.flat, o.alpha_to_coverage = key.a0;
    o.pull_bufs = key.pull, o.prim_id_shift = key.id_shift;
    if (key.samples) o.samples = key.samples, o.sample_pos = P::sample_positions(key.samples), o.per_sample = key.per_sample;
    for (uint32_t u = 0; u < eu::kMaxTexUnits; ++u) o.tex_swizzle[u] = key.swizzle[u];
    o.patch_vertices = key.patch_vertices, o.domain = key.domain, o.spacing = key.spacing;
    eu::PatchLayout patch;
    if (ir.stage == S::Stage::kTessEval) {
        for (size_t i = 0; i < v->prev.size(); ++i) ok = ok && (i < key.patch_slots ? patch.patch : patch.vertex).push(v->prev[i]);
        patch.vertices = key.patch_vertices, o.prev_patch = &patch;
    } else if (linked) {
        o.prev_vue = &v->prev;
    }
    if (ns) o.streams = &v->streams, o.gs_pass = key.pass, o.gs_polygon = key.polygon;
    o.pv_first = key.pv_first, o.gs_strip = key.strip;
    if (images) o.images = images->access;
    if (!ok || !(v->sh = shader_create(d, *from, o))) return gpu::destroy(v), nullptr;
    (void)p->variants.push(v);
    return v->sh;
}

// Outputs of a control program as an evaluation program is linked to them
bool patch_outputs(const eu::PatchLayout& l, VarKey& key, gpu::Vec<eu::VueSlot>& out) {
    key.patch_vertices = static_cast<uint8_t>(l.vertices), key.patch_slots = static_cast<uint8_t>(l.patch.size());
    for (const eu::VueSlot& s : l.patch) (void)out.push(s);
    for (const eu::VueSlot& s : l.vertex) (void)out.push(s);
    return !out.failed();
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

void pipe_shader_free(PipeShader* p) {
    for (auto& group : p->var)
        for (HwShader* v : group) shader_destroy(v);
    for (Variant* v : p->variants) shader_destroy(v->sh), gpu::destroy(v);
    for (LineProgram* l : p->lines) {
        if (l->sh) pipe_shader_free(l->sh);
        gpu::destroy(l);
    }
    gpu::destroy(p);
}

PipeShader* pipe_shader_make(Device& d, const S::Module& ir) {
    auto* p = gpu::make<PipeShader>();
    if (!p) return no(d, "out of memory"), nullptr;
    p->color0_all = ir.stage == S::Stage::kFragment && ir.color0_all;
    for (const S::Io& io : ir.inputs) p->color_in |= ir.stage == S::Stage::kFragment && io.sem == S::Sem::kColor;
    gpu::Vec<eu::VueSlot> in;
    VarKey key;
    bool ok = true;
    p->linked = S::vertex_arrays(ir.stage) || (ir.stage == S::Stage::kFragment && ir.inputs.size() > eu::kSwizAttrs);
    // Outputs that are exactly the inputs show whether it can run at all
    if (ir.stage == S::Stage::kTessCtrl) key.patch_vertices = S::kMaxPatchVertices;
    if (ir.stage == S::Stage::kTessEval) {
        eu::PatchLayout l;
        l.vertices = S::kMaxPatchVertices;
        for (const S::Io& io : ir.inputs)
            if (io.sem == S::Sem::kPatch || !S::prim_input(io.sem)) ok = (io.sem == S::Sem::kPatch ? l.patch : l.vertex).push({io.sem, io.index}) && ok;
        ok = ok && patch_outputs(l, key, in) && variant(d, p, ir, key, in);
    } else if (p->linked) ok = linked_inputs(ir, in) && variant(d, p, ir, key, in);
    else ok = (p->var[0][0] = shader_create(d, ir, eu::CgOptions{})) != nullptr;
    if (!ok) gpu::destroy(p), p = nullptr;
    return p;
}

P::Shader* shader_create_hook(FbDev* self, const S::Module& ir) {
    Device& d = dev(self);
    gpu::Vec<uint8_t> wire;
    uint64_t hash = 0;
    if (ShaderCache::Node* n = d.r3d->shaders.find(ir, wire, hash)) return reinterpret_cast<P::Shader*>(static_cast<PipeShader*>(n));
    PipeShader* p = pipe_shader_make(d, ir);
    if (p) d.r3d->shaders.add(p, static_cast<gpu::Vec<uint8_t>&&>(wire), hash);
    return reinterpret_cast<P::Shader*>(p);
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

// Gathers of integer textures whose constant one gather_surface() makes a float. Ivy Bridge programs select the channels:
// alpha and one become an integer one there, and gathers of green ask for blue (crocus_program.c, gather4 for RG32).
void gather_ones(const Device& d, const P::State& st, uint32_t stage, const eu::Program& prog, VarKey& k) {
    constexpr uint16_t kIdentity = 4 | 5 << 3 | 6 << 6 | 7 << 9;
    const bool ivb = gfx_ip(d) == 700;
    for (uint32_t u = 0; u < eu::kMaxTexUnits; ++u) {
        const P::TexBinding& tb = st.tex[stage][u];
        if (!(prog.gather_mask >> u & 1) || !tb.bound()) continue;
        const bool integer = tb.tex.fmt == abi::PipeFmt::kR32G32Uint || tb.tex.fmt == abi::PipeFmt::kR32G32Sint;
        if (!integer && !(ivb && tb.tex.fmt == abi::PipeFmt::kR32G32Float)) continue;
        uint16_t v = ivb && k.swizzle[u] ? k.swizzle[u] & 0xfff : kIdentity;
        for (uint32_t c = 0; c < 4; ++c) {
            const uint8_t sel = ivb ? v >> 3 * c & 7 : channel_select(tb.tex.swizzle[c]);
            if (!integer || (sel != 1 && sel != 7)) continue;
            if (ivb) v = static_cast<uint16_t>((v & ~(7u << 3 * c)) | 1u << 3 * c);
            else k.swizzle[u] |= static_cast<uint16_t>(0x1000u << c);
        }
        if (ivb) k.swizzle[u] = (v == kIdentity ? 0 : v | eu::CgOptions::kTexSwizzle) | eu::CgOptions::kGatherBlue;
    }
}

// The border of an integer texture as its program sees it
bool int_border(const P::TexBinding& tb, S::TexBorder& b) {
    if (!tb.tex.stencil && !P::fmt_is_integer(tb.tex.fmt)) return false;
    for (uint32_t k = 0; k < 3; ++k)
        if (tb.samp.wrap[k] == abi::PipeWrap::kClampToBorder) b.wrap |= static_cast<uint8_t>(1u << k);
    const uint32_t comps = tb.tex.stencil ? 1 : P::fmt_info(tb.tex.fmt).comps;
    for (uint32_t c = 0; c < 4; ++c) {
        const uint32_t s = tb.tex.swizzle[c];
        b.color[c] = s < comps ? fbits(tb.samp.border[s]) : s == abi::kPipeSwzA || s == abi::kPipeSwz1;
    }
    return b.wrap;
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
    for (uint32_t u = 0; !hw_caps(d).int_borders && u < eu::kMaxTexUnits; ++u)
        if (units >> u & 1 && st.tex[stage][u].bound() && int_border(st.tex[stage][u], k.border[u])) k.borders |= 1u << u;
    gather_ones(d, st, stage, any, k);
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
                           const gpu::Vec<eu::VueSlot>& prev, const Images* images) {
    PipeShader* p = ps(s);
    const uint32_t n = p->color0_all && ncolor > 1 ? ncolor : 1;
    key.targets = n, key.flat = flat && p->color_in, key.a0 = a0 && ((!p->color0_all && ncolor > 1) || any_program(p).sample_mask);
    if (!key.plain() || p->linked || images) return ir ? variant(d, p, *ir, key, prev, images) : nullptr;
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

bool supported_hook(FbDev* self, const P::State& st, const P::Draw& dr) {
    Device& d = dev(self);
    if (!attrib_ok(d, st)) return false;
    if (st.gs && !hw_caps(d).geometry) return no(d, "geometry shader");
    if ((st.tes || dr.prim == abi::PipePrim::kPatches) && !hw_caps(d).tessellation) return no(d, "tessellation");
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
        for (uint32_t u = 0; (s < P::kGfxStages || (s == P::kStageGs && st.gs) || (s >= P::kStageTcs && st.tes)) && u < P::kMaxUnits; ++u)
            if (st.tex[s][u].bound() && !tex_supported(d, st.tex[s][u].tex)) return false;
    return true;
}

// Storage buffer k of whole dwords, below the 4 GiB of the address space
bool storage_buffer(Device& d, const P::Mem& m, bool writes, uint32_t k, StageBind& s) {
    if (!m.size) return true;
    if (!(writes ? before_gpu_write(d, m) : before_gpu_read(d, m))) return no(d, "storage buffer sync");
    s.buf[k].addr = pool_va(d, m), s.buf[k].bytes = m.size > 0xfffffffcu ? 0xfffffffcu : uint32_t(m.size) & ~3u;
    s.driver[eu::kCsSizes + k / 4][k % 4] = s.buf[k].bytes / 4;
    return true;
}

P::Mem written(const P::Image& im, const ImageLevel& l) {
    return {im.tex.mem.vram + l.offset, l.texels * P::fmt_info(im.tex.fmt).bytes};
}

constexpr uint32_t kTiledImage = 0xffu << 16; // in the place of the number of surfaces

// A native texture as a raw buffer, and where the program finds the level and layers (eu::kImagePlace)
bool raw_image(const Device& d, const P::Image& im, uint32_t place[4], HwSurf& h, ShadowKind kind = ShadowKind::kColor) {
    const P::Texture& t = im.tex;
    const TexLayout y = native_layout(d, t, kind, P::fmt_info(t.fmt).bytes);
    const bool volume = t.target == abi::PipeTexTarget::k3D && !im.slice;
    const uint32_t l = im.level;
    const TexPos at = native_pos(d, t, y, l, volume ? 0 : t.first_layer);
    place[0] = at.x, place[1] = at.y, place[2] = y.qpitch, place[3] = 0;
    if (volume) place[2] = native_pos(d, t, y, l, 1u << l).y - at.y, place[3] = (l ? native_pos(d, t, y, l, 1).x : 0) | l << 16;
    h = HwSurf{};
    h.type = kSurftypeBuffer, h.pitch = 1, h.width = static_cast<uint32_t>(y.bytes), h.addr = pool_va(d, t.mem);
    return y.bytes <= hw_caps(d).raw_range;
}

// Images as surfaces of their texture, or as buffers of texels, split where they exceed the size of such a surface
bool setup_images(Device& d, const S::Module& ir, const P::Image* img, StageBind& s, Images& out) {
    uint32_t bti = eu::kBtImage;
    const uint32_t raw = hw_caps(d).raw_images;
    for (const S::Image& i : ir.images) {
        const P::Image& im = img[i.unit];
        eu::ImageAccess& a = out.access[i.unit];
        uint32_t surface = 0;
        uint64_t texels = 0;
        ImageLevel l;
        if (im.bound()) {
            if (!fmt_image(im.tex.fmt, raw, a, surface)) return no(d, "image format", pipe_ev(im.tex.fmt));
            if ((is_native(im.tex) && !is_1d(im.tex)) || im.tex.tiling) { // the hardware finds the texels
                HwSurf h;
                if (raw && im.tex.tiling) return no(d, "image of a tiled colour buffer");
                if (bti >= eu::kBtEnd || !native_image(d, im, h)) return no(d, "image level or layers");
                if (im.tex.tiling && !before_gpu_write(d, im.tex.mem)) return no(d, "image sync");
                const uint32_t dims[4] = {minify(im.tex.width, im.level), minify(im.tex.height, im.level), h.depth, h.pitch * (h.tiled_x ? 8 : 32)};
                __builtin_memcpy(s.driver[1 + i.unit], dims, sizeof(dims));
                if (raw && !raw_image(d, im, s.driver[eu::kImagePlace + i.unit], h)) return no(d, "image too large");
                h.format = surface, a.tiled = true, a.bti = static_cast<uint8_t>(bti);
                if (!s.images.push({bti++, h, i.writes}) || !out.key.push(static_cast<uint32_t>(im.tex.fmt) | kTiledImage)) return no(d, "out of memory");
                continue;
            }
            if (!image_level(d, im, l)) return no(d, "image layout", pipe_ev(im.tex.fmt));
            texels = l.texels;
            if (!before_gpu_write(d, written(im, l))) return no(d, "image sync");
            const uint32_t dims[4] = {l.width, l.height, l.depth, l.row};
            __builtin_memcpy(s.driver[1 + i.unit], dims, sizeof(dims));
        } else if (raw) {
            a.pack = eu::ImageAccess::Pack::kUint, a.bytes = 4, a.atomic = false;
            for (uint8_t& n : a.bits) n = 32; // all of them 0
        }
        const uint32_t n = texels && !raw ? static_cast<uint32_t>((texels - 1) >> eu::kImageTexelBits) + 1 : 1; // unbound: a null surface
        if (n > eu::kBtEnd - bti) return no(d, "images too large");
        a.bti = static_cast<uint8_t>(bti), a.surfaces = static_cast<uint8_t>(n);
        const uint32_t bytes = P::fmt_info(im.tex.fmt).bytes;
        if (raw && texels) { // a surface of whole dwords
            const uint64_t at = pool_va(d, im.tex.mem) + l.offset;
            a.skew = at & (raw - 1);
            const uint64_t size = (a.skew + texels * bytes + 3) & ~uint64_t{3};
            if (size > hw_caps(d).raw_range) return no(d, "image too large");
            HwSurf h;
            h.type = kSurftypeBuffer, h.pitch = 1, h.width = static_cast<uint32_t>(size), h.addr = at - a.skew;
            if (!s.images.push({bti, h, i.writes})) return no(d, "out of memory");
            texels = 0;
        }
        if (!out.key.push(static_cast<uint32_t>(im.bound() ? im.tex.fmt : P::PipeFmt::kNone) | n << 16 | uint32_t{a.skew} << 24))
            return no(d, "out of memory");
        for (uint32_t k = 0; texels; ++k) {
            const uint64_t part = texels < kMaxTexelBuffer ? texels : kMaxTexelBuffer;
            HwSurf h;
            h.type = kSurftypeBuffer, h.format = surface, h.width = static_cast<uint32_t>(part), h.pitch = bytes;
            h.addr = pool_va(d, im.tex.mem) + l.offset + (uint64_t{k} << eu::kImageTexelBits) * bytes;
            if (!s.images.push({bti + k, h, i.writes})) return no(d, "out of memory");
            texels -= part;
        }
        bti += n;
    }
    s.image_end = ir.images.empty() ? 0 : bti;
    return true;
}

// Textures have to be copied again after the shader wrote their memory
void shader_wrote(Device& d, const S::Module* ir, const P::Mem* sbuf, const P::Image* img) {
    if (!ir) return;
    for (const S::StorageBuf& sb : ir->sbufs)
        if (sb.writes && sbuf[sb.binding].size) shadows_gpu_wrote(d, sbuf[sb.binding]);
    for (const S::Image& i : ir->images)
        if (ImageLevel l; i.writes && image_level(d, img[i.unit], l)) shadows_gpu_wrote(d, written(img[i.unit], l));
}

// Textures, constants and, for graphics stages with their module, the storage buffers of a pipe stage
bool setup_stage(Device& d, const P::State& st, uint32_t stage, const HwShader& sh, const S::Module* ir, StageBind& out) {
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
        if (tb.tex.tiling && out.tex[u].addr != pool_va(d, tb.tex.mem)) return no(d, "view of a tiled colour buffer");
        if (tb.tex.tiling) out.tex[u].set_tiling(tb.tex.tiling);
        out.samp[u] = sh.gather_mask >> u & 1 ? P::gather_sampler(tb.samp) : tb.samp;
        out.samp[u].unnormalized |= prog.rect_mask >> u & 1;
        if (!hw_caps(d).int_borders && out.tex[u].integer) // the program has the border
            for (abi::PipeWrap& w : out.samp[u].wrap) w = w == abi::PipeWrap::kClampToBorder ? abi::PipeWrap::kClampToEdge : w;
        // the surface moves the stencil to red, also that of the border
        if (tb.tex.stencil)
            for (float& c : out.samp[u].border) c = tb.samp.border[0];
    }
    for (uint32_t b = 0; b < P::kMaxCbufs; ++b) {
        const P::CBuf& c = st.cb[stage][b];
        out.cb[b].cpu = c.cpu, out.cb[b].bytes = c.cpu || c.mem.size ? c.bytes : 0;
        out.cb[b].addr = c.cpu || !c.mem.size ? 0 : pool_va(d, c.mem);
    }
    for (size_t i = 0; ir && i < ir->sbufs.size(); ++i) {
        const S::StorageBuf& b = ir->sbufs[i];
        if (!storage_buffer(d, st.gfx_sbuf[stage][b.binding], b.writes, b.binding, out)) return false;
        out.buf_writes |= uint32_t{b.writes} << b.binding;
    }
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

// Programs and state of both tessellation stages with their images
bool setup_tess(Device& d, const P::State& st, DrawSetup& s, TessBind& bind, const Images* tcs_img, const Images* tes_img) {
    if (!st.tcs || !st.tcs_ir || !st.tes_ir) return no(d, "no control shader");
    const S::Module& ir = *st.tes_ir;
    VarKey hkey = stage_key(d, st, P::kStageTcs, st.tcs), dkey = stage_key(d, st, P::kStageTes, st.tes);
    hkey.patch_vertices = static_cast<uint8_t>(st.patch_vertices);
    if (hw_caps(d).tess_domain) hkey.domain = ir.domain, hkey.spacing = ir.spacing;
    else if (ir.domain == S::Domain::kIsolines) hkey.domain = ir.domain;
    s.tcs = variant(d, ps(st.tcs), *st.tcs_ir, hkey, s.vs->prog.vue, tcs_img);
    if (!s.tcs) return no(d, "control program variant");
    gpu::Vec<eu::VueSlot> out;
    s.tes = patch_outputs(s.tcs->prog.patch, dkey, out) ? variant(d, ps(st.tes), ir, dkey, out, tes_img) : nullptr;
    if (!s.tes) return no(d, "evaluation program variant");
    s.domain = ir.domain, s.spacing = ir.spacing, s.ccw = ir.ccw, s.point_mode = ir.point_mode;
    s.patch_vertices = st.patch_vertices, s.tess_stage = &bind;
    return setup_stage(d, st, P::kStageTcs, *s.tcs, st.tcs_ir, bind.tcs) && setup_stage(d, st, P::kStageTes, *s.tes, &ir, bind.tes);
}

bool draws_lines(const P::State& st, const P::Draw& dr, const DrawSetup& s) {
    if (s.gs ? s.gs_out == S::GsPrim::kLines : s.tes && !s.point_mode && s.domain == S::Domain::kIsolines) return true;
    if (st.rs.poly_front == abi::PipePolyMode::kLine || st.rs.poly_back == abi::PipePolyMode::kLine) return true;
    using Prim = abi::PipePrim;
    return !s.gs && !s.tes && (dr.prim == Prim::kLines || dr.prim == Prim::kLineStrip || dr.prim == Prim::kLineLoop ||
                               dr.prim == Prim::kLinesAdj || dr.prim == Prim::kLineStripAdj);
}

TargetSize tex_size(const P::Surface& s) {
    return is_native(s) ? TargetSize{s.tex_width, s.tex_height, s.layers} : TargetSize{s.width, s.height, s.layers};
}
bool is_2d(const P::Surface& s) { // depth of 1D textures is, their colour is not
    return is_native(s) && s.target != abi::PipeTexTarget::k3D && (P::fmt_info(s.fmt).kind == P::kDepth || !is_1d(native_texture(s)));
}
bool same_size(const TargetSize& a, const TargetSize& b) { return a.w == b.w && a.h == b.h && a.layers == b.layers; }

// Are both the same level of textures of the same kind and size?
bool alike(const P::Surface& a, const P::Surface& b) {
    const bool volume = a.target == abi::PipeTexTarget::k3D;
    return is_native(a) == is_native(b) && a.samples == b.samples && a.level == b.level && same_size(tex_size(a), tex_size(b)) &&
           is_2d(a) == is_2d(b) && volume == (b.target == abi::PipeTexTarget::k3D) && (!volume || a.depth == b.depth);
}

// One command has the level and the layers of both
bool zs_fit(const HwSurf& z, const HwSurf& s) {
    return z.lod == s.lod && z.layer == s.layer && z.depth == s.depth && ((!z.lod && !z.layer && z.depth == 1) || (z.width == s.width && z.height == s.height));
}

// Without HwCaps::level_targets the size, level and layers of all targets have to agree, unless they are single surfaces.
// Colour of such draws is bound as it is or as a copy in s.loan, for depth size says what the copy has to be like.
bool fit_targets(Device& d, const P::State& st, DrawSetup& s, TargetSize& size) {
    const auto target = [&](uint32_t i) { return i < st.ncolor ? &st.color[i] : &st.zs; };
    const uint32_t n = st.ncolor + s.has_depth;
    const P::Surface *first = nullptr, *plain = nullptr; // the first one, and the first that others can be copied for
    bool same = true, flat = true, layered = false, copies = true;
    for (uint32_t i = 0; i < n; ++i) {
        const P::Surface& t = *target(i);
        if (!t.valid()) continue;
        if (!first) first = &t, size = {t.width, t.height, t.layers};
        if (!plain && is_2d(t) && !t.level) plain = &t;
        same = same && alike(*first, t), flat = flat && is_2d(t), layered = layered || t.layers > 1, copies = copies && is_native(t);
        size.w = t.width < size.w ? t.width : size.w, size.h = t.height < size.h ? t.height : size.h;
    }
    if (!layered) {
        if (!s.has_depth || !st.zs.level) return true;
        if (!same || !flat) return size = {st.zs.width, st.zs.height, 1}, s.loan = kLoanZs, true;
        for (uint32_t i = 0; i < st.ncolor; ++i)
            if (st.color[i].valid() && !native_surface(d, st.color[i], ShadowKind::kColor, s.rt[i], false)) return false;
        return true;
    }
    if (same) return true;
    if (!copies) return no(d, "sizes of layered targets");
    if (plain) size = tex_size(*plain);
    for (uint32_t i = 0; i < n; ++i) {
        const P::Surface& t = *target(i);
        if (!t.valid() || (is_2d(t) && !t.level && same_size(tex_size(t), size))) continue;
        s.loan |= i < st.ncolor ? 1u << i : kLoanZs;
        if (i < st.ncolor && !borrow(d, t, size, i, s.rt[i])) return no(d, "copy of a layered target");
    }
    return true;
}

// Copies of targets that the draw wrote
bool return_loans(Device& d, const P::State& st, const DrawSetup& s) {
    uint32_t written = s.ds.depth_write || s.ds.stencil ? s.loan & kLoanZs : 0;
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (s.blend[i].color_mask) written |= s.loan & 1u << i;
    if (!written) return true;
    bool ok = draws_submit(d);
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (written >> i & 1) ok = ok && give_back(d, st.color[i], s.rt[i]);
    return ok && (!(written & kLoanZs) || give_back(d, st.zs, s.depth));
}

constexpr uint8_t kTestUnit = eu::kMaxImageUnits - 1;
static_assert(P::kMaxGfxImages <= kTestUnit && P::kMaxGfxStorageBufs <= kTestUnit);
static_assert(S::test_state_vec4s(abi::kPipeMaxViewports) == eu::kTestVec4s);

// The tests that the fragment program has to do where the hardware rejects pixels before a program that stores for them, or
// after one that discards, against the order of the API
S::FragmentTests shader_tests(const Device& d, const P::State& st, const eu::Program& fs) {
    S::FragmentTests t;
    // Haswell applies depth and stencil early but its counter sees the shader's discard.
    // Count the surviving inputs before the shader instead, retaining fixed-function tests.
    if (hw_caps(d).late_sample_count && fs.early_tests && fs.kills && st.count_samples && d.r3d->query[kCountSamples]) {
        t.on = t.early = t.count = true;
        t.unit = kTestUnit, t.state = eu::kDriverCb, t.first = eu::kTestState;
        t.samples = static_cast<uint8_t>(P::target_samples(st));
        return t;
    }
    if (!hw_caps(d).early_rejects || !(fs.stores || fs.early_tests)) return t;
    constexpr abi::PipeCompare kAlways = abi::PipeCompare::kAlways;
    const P::DepthStencil& ds = st.ds;
    const bool a2c = st.ms.alpha_to_coverage;
    t.stencil = st.zs.valid() && ds.stencil && has_stencil(st.zs), t.depth = st.zs.valid() && ds.depth_test;
    t.early = fs.early_tests;
    t.count = t.early && st.count_samples && d.r3d->query[kCountSamples];
    const bool needs = t.count || t.stencil || (t.depth && (fs.stores || ds.depth_write));
    t.on = t.early ? needs && (fs.kills || fs.sample_mask || a2c)
                   : t.stencil && (ds.front.func != kAlways || ds.back.func != kAlways);
    if (!t.on) return {};
    if (t.depth) t.func = ds.depth_func, t.depth_write = ds.depth_write;
    for (uint32_t k = 0; t.stencil && k < 2; ++k) {
        const P::Stencil& f = k ? ds.back : ds.front;
        t.face[k] = {f.func, f.fail, f.zfail, f.zpass};
    }
    const uint32_t bytes = P::fmt_info(st.zs.fmt).bytes;
    t.depth_bits = bytes == 2 ? 16 : st.zs.fmt == P::PipeFmt::kZ32Float || bytes == 8 ? 32 : 24;
    t.samples = static_cast<uint8_t>(P::target_samples(st)), t.layered = st.zs.valid() && st.zs.layers > 1;
    t.coverage = a2c && !t.early, t.unit = kTestUnit, t.state = eu::kDriverCb, t.first = eu::kTestState;
    if (t.depth && st.rs.flags & abi::kPipeRsDepthClamp) t.ranges = static_cast<uint8_t>(st.views);
    return t;
}

// What such a program needs: its constants, the place of the count and the buffer, which the hardware then leaves alone
bool bind_tests(Device& d, const P::State& st, const S::FragmentTests& t, DrawSetup& s) {
    StageBind& b = s.stage[1];
    uint32_t(*v)[4] = &b.driver[eu::kTestState];
    for (uint32_t k = 0; k < 2; ++k) {
        const P::Stencil& f = k ? st.ds.back : st.ds.front;
        v[0][k] = f.ref | uint32_t{f.mask} << 8 | uint32_t{f.writemask} << 16;
    }
    const P::CoordRows rows = P::coord_rows(st.rs.flags, st.rs.coord_row, s.fb_height);
    v[0][2] = st.ms.mask, v[1][0] = fbits(rows.scale), v[1][1] = fbits(rows.offset);
    for (uint32_t k = 0; k < t.ranges; ++k) {
        const P::Viewport& p = s.view[k].vp;
        const bool up = p.znear < p.zfar;
        v[2 + k / 2][k % 2 * 2] = fbits(up ? p.znear : p.zfar), v[2 + k / 2][k % 2 * 2 + 1] = fbits(up ? p.zfar : p.znear);
    }
    ++d.r3d->shader_tests;
    if (t.count) {
        if (!slot_alloc(d, s.passed)) return no(d, "query memory");
        b.buf[kTestUnit].addr = s.passed.gtt, b.buf[kTestUnit].bytes = 16, b.buf_writes |= 1u << kTestUnit;
        b.driver[eu::kCsSizes + kTestUnit / 4][kTestUnit % 4] = 4;
    }
    if (!t.depth && !t.stencil) return true;
    const HwSurf& z = s.depth;
    const uint32_t dims[4] = {st.zs.width, st.zs.height, st.zs.layers, z.pitch * 32};
    uint32_t* place = b.driver[eu::kImagePlace + kTestUnit];
    __builtin_memcpy(b.driver[1 + kTestUnit], dims, sizeof(dims));
    HwSurf h;
    if (is_native(st.zs) && !(s.loan & kLoanZs)) {
        P::Image im;
        im.tex = native_texture(st.zs), im.tex.first_layer = st.zs.layer, im.level = st.zs.level;
        if (!raw_image(d, im, place, h, ShadowKind::kDepth)) return no(d, "depth too large");
    } else {
        const uint32_t rows = z.qpitch ? z.qpitch * (z.layer + z.depth) : z.height * (z.interleaved ? 2 : 1);
        place[1] = z.layer * z.qpitch, place[2] = z.qpitch;
        h.type = kSurftypeBuffer, h.pitch = 1, h.addr = z.addr, h.width = (rows + 31) / 32 * 32 * z.pitch;
        if (h.width > hw_caps(d).raw_range) return no(d, "depth too large");
    }
    const uint32_t bti = b.image_end ? b.image_end : eu::kBtImage;
    b.image_end = bti + 1, s.shader_zs = true, s.has_depth = false;
    return b.images.push({bti, h, true}) || no(d, "out of memory");
}

bool setup_draw(Device& d, P::State& st, const P::Draw& dr, DrawSetup& s, StageBind* gs_stage, TessBind* tess, const IndexList* list) {
    Images images[P::kStages];
    const Images* bound[P::kStages] = {};
    const S::Module* const ir[P::kStages] = {st.vs_ir, st.fs_ir, nullptr, st.gs_ir, tess ? st.tcs_ir : nullptr, tess ? st.tes_ir : nullptr};
    for (uint32_t k = 0; k < P::kStages; ++k) {
        if (!ir[k] || ir[k]->images.empty()) continue;
        StageBind& bind = k == P::kStageGs ? *gs_stage : k == P::kStageTcs ? tess->tcs : k == P::kStageTes ? tess->tes : s.stage[k];
        if (!setup_images(d, *ir[k], st.gfx_img[k], bind, images[k])) return false;
        bound[k] = &images[k];
    }
    const VarKey vkey = stage_key(d, st, 0, st.vs);
    s.vs = vkey.plain() && !bound[0] ? ps(st.vs)->var[0][0] : st.vs_ir ? variant(d, ps(st.vs), *st.vs_ir, vkey, {}, bound[0]) : nullptr;
    if (!s.vs) return no(d, "vertex program variant");
    if (tess && !setup_tess(d, st, s, *tess, bound[P::kStageTcs], bound[P::kStageTes])) return false;
    const bool streams = st.so.nbuf && hw_caps(d).gs_streams;
    if (st.gs && st.gs_ir) s.gs_in = st.gs_ir->gs_in, s.gs_out = st.gs_ir->gs_out;
    if (streams) s.gs = stream_program(d, st, dr, s);
    else if (st.gs && st.gs_ir) s.gs = variant(d, ps(st.gs), *st.gs_ir, gs_key(d, st, dr), s.last()->prog.vue, bound[P::kStageGs]);
    if ((st.gs || streams) && !s.gs) return no(d, "geometry program variant");
    if (s.gs) s.gs_stage = gs_stage;
    if (st.gs && !setup_stage(d, st, P::kStageGs, *s.gs, st.gs_ir, *gs_stage)) return false;
    VarKey fkey = st.fs ? stage_key(d, st, 1, st.fs) : VarKey{};
    if (st.fs && !hw_caps(d).polygon_ids && any_program(ps(st.fs)).prim_id) { // two triangles per quad, one polygon per draw
        const bool quads = dr.prim == abi::PipePrim::kQuads || dr.prim == abi::PipePrim::kQuadStrip;
        fkey.id_shift = quads ? 1 : dr.prim == abi::PipePrim::kPolygon ? 31 : 0;
    }
    s.samples = P::target_samples(st), s.ms = st.ms;
    const bool tests = st.zs.valid() && st.ds.depth_test && st.ds.depth_func != abi::PipeCompare::kAlways;
    if (st.fs && tests && hw_caps(d).early_rejects) {
        const eu::Program& fs = any_program(ps(st.fs)); // what it stores does not depend on the test
        fkey.own_depth = fs.stores && !fs.early_tests && !fs.writes_depth;
    }
    if (st.fs && st.fs_ir) fkey.tests = shader_tests(d, st, any_program(ps(st.fs)));
    const S::FragmentTests& in_shader = fkey.tests;
    if (in_shader.on && !hw_caps(d).late_sample_count) {
        const uint32_t end = s.stage[1].image_end;
        eu::ImageAccess& a = images[1].access[kTestUnit];
        const bool apart = in_shader.depth_bits == 32 && has_stencil(st.zs);
        a.pack = eu::ImageAccess::Pack::kUint, a.integer = a.tiled = true, a.bti = static_cast<uint8_t>(end ? end : eu::kBtImage);
        a.bytes = apart ? 8 : in_shader.depth_bits == 16 ? 2 : 4, a.bits[0] = in_shader.depth_bits == 16 ? 16 : 32;
        if (apart) a.off[1] = 32, a.bits[1] = 32;
        fkey.own_depth = false, bound[1] = &images[1];
        if (in_shader.coverage) s.ms.alpha_to_coverage = false;
    }
    if (st.fs && st.fs_ir && hw_caps(d).sample_shading && s.samples > 1 && (st.rs.flags & abi::kPipeRsMultisample)) {
        fkey.per_sample = st.ms.per_sample(s.samples) || S::per_sample(*st.fs_ir) || fkey.own_depth; // each has its depth
        if (fkey.per_sample || any_program(ps(st.fs)).sample_table) fkey.samples = static_cast<uint8_t>(s.samples);
    }
    if (in_shader.on && s.samples > 1) fkey.per_sample = true, fkey.samples = in_shader.samples;
    s.fs = st.fs ? fs_variant(d, st.fs, st.fs_ir, fkey, st.ncolor, st.rs.flags & abi::kPipeRsFlatShade,
                              s.ms.alpha_to_coverage, s.last()->prog.vue, bound[1])
                 : d.r3d->empty_fs;
    if (!s.fs) return no(d, "fragment program variant");
    s.nrt = st.ncolor;
    bool sized = false, has_int = false;
    for (uint32_t i = 0; i < st.ncolor; ++i) {
        s.blend[i] = st.blend[i];
        // Factors of a second colour the program does not deliver: undefined in the APIs, not allowed by the hardware
        if (s.blend[i].dual_source() && (i || !s.fs->prog.dual_source)) s.blend[i].enable = false;
        // Unbound target: null surface (address 0), writes disabled
        if (!st.color[i].valid()) {
            s.rt[i] = HwSurf{}, s.blend[i].color_mask = 0, s.blend[i].enable = s.blend[i].logic = false;
            continue;
        }
        if (!draw_target(d, st.color[i], false, s.rt[i])) return no(d, "colour target shadow");
        s.rt_alpha_one[i] = P::fmt_info(st.color[i].fmt).comps < 4;
        s.blend[i].logic &= P::fmt_info(st.color[i].fmt).kind != P::kFloat;
        has_int |= P::fmt_is_integer(st.color[i].fmt);
        s.fb_width = sized && s.fb_width < st.color[i].width ? s.fb_width : st.color[i].width;
        s.fb_height = sized && s.fb_height < st.color[i].height ? s.fb_height : st.color[i].height;
        s.layers = s.layers > st.color[i].layers ? s.layers : st.color[i].layers;
        sized = true;
    }
    for (uint32_t k = 0; k < 4; ++k) s.blend_color[k] = st.blend_color[k];
    s.rs = st.rs;
    if (has_int || (!hw_caps(d).any_hiz && !draws_lines(st, dr, s))) // not allowed by the hardware, costs hierarchical depth
        s.rs.flags &= ~abi::kPipeRsLineSmooth;
    const P::DepthStencil& ds = st.ds;
    const P::Surface& sten = P::stencil_target(st);
    s.has_stencil = sten.valid() && ds.stencil && has_stencil(sten);
    const eu::Program& fs = s.fs->prog;
    const bool raw = in_shader.depth || in_shader.stencil, smooth = !hw_caps(d).any_hiz && s.rs.flags & abi::kPipeRsLineSmooth;
    const bool late = !hw_caps(d).any_hiz && (fs.kills || fs.writes_depth || fs.sample_mask || s.ms.alpha_to_coverage);
    const bool move = (raw || (s.has_stencil && (smooth || late))) && zs_tied(d, st.zs);
    if (move && !zs_combine(d, st.zs)) return no(d, "stencil into the depth buffer");
    const bool one = s.has_stencil && zs_combined(d, st.zs), tied = s.has_stencil && zs_tied(d, st.zs);
    s.has_depth = st.zs.valid() && (ds.depth_test || ds.depth_write || one || tied);
    TargetSize size;
    if (!hw_caps(d).level_targets && !fit_targets(d, st, s, size)) return false;
    if (st.zs.valid()) {
        const bool writes = ds.front.writemask || ds.back.writemask;
        const bool lent = s.loan & kLoanZs;
        if (lent && !borrow(d, st.zs, size, P::kMaxTargets, s.depth)) return no(d, "copy of depth");
        if (one || lent) s.has_stencil = false; // in the same buffer
        const bool own = is_native(st.zs) || st.zs.samples > 1;
        if (s.has_depth && !lent && !(own ? hiz_draw(d, st.zs, s.depth, !smooth && !raw)
                                            : zs_target(d, st.zs, ShadowKind::kDepth, ds.depth_write || (one && writes), false, s.depth)))
            return no(d, "depth target shadow");
        if (tied && !lent && !s.depth.hiz.bound()) return no(d, "stencil without hierarchical depth");
        if (s.has_stencil && !zs_target(d, sten, ShadowKind::kStencil, writes, false, s.stencil))
            return no(d, "stencil target shadow");
        if (st.stencil.valid() && s.has_depth && s.has_stencil && !zs_fit(s.depth, s.stencil)) return no(d, "depth and stencil of different shape");
        s.fb_width = sized && s.fb_width < st.zs.width ? s.fb_width : st.zs.width;
        s.fb_height = sized && s.fb_height < st.zs.height ? s.fb_height : st.zs.height;
        s.layers = s.layers > st.zs.layers ? s.layers : st.zs.layers;
    } else if (!sized) { // no target: the viewport and the scissor alone limit the draw
        s.fb_width = s.fb_height = hw_caps(d).max_dim, s.layers = hw_caps(d).max_layers;
    }
    if (s.loan) s.layers = size.layers;
    s.ds = st.ds, s.views = st.views;
    for (uint32_t i = 0; i < s.views; ++i) s.view[i] = P::view(st, i);
    if (in_shader.on && !bind_tests(d, st, in_shader, s)) return false;
    if (!setup_stage(d, st, 0, *s.vs, st.vs_ir, s.stage[0]) || !setup_stage(d, st, 1, *s.fs, st.fs_ir, s.stage[1])) return false;
    for (uint32_t i = 0; i < P::kMaxVertexBuffers; ++i) {
        const P::VertexBuffer& v = st.vb[i];
        if (!v.mem.size) continue;
        s.vb[i].addr = pool_va(d, v.mem), s.vb[i].size = v.mem.size > 0xffffffffu ? 0xffffffffu : uint32_t(v.mem.size);
        s.vb[i].stride = v.stride, s.vb[i].divisor = v.divisor;
    }
    if (st.edge.on && !st.gs && !st.tes) { // the edges of geometry and evaluation shader output all are boundaries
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
    if (list) {
        s.ib_addr = list->addr, s.ib_size = dr.count * 4, s.ib_bytes = 4;
        s.ib_restart = list->cut, s.restart_index = ~0u;
    } else if (dr.indexed) {
        s.ib_addr = pool_va(d, st.ib.mem), s.ib_bytes = st.ib.index_bytes;
        s.ib_size = st.ib.mem.size > 0xffffffffu ? 0xffffffffu : uint32_t(st.ib.mem.size);
        s.ib_restart = st.ib.restart, s.restart_index = st.ib.restart_index;
    }
    s.draw = dr;
    return true;
}

// Open draws share a batch until its state reaches this size (binding tables stay below 64 KB).
constexpr uint32_t kOpenBatchState = 32 * 1024;
constexpr size_t kOpenBatchCommands = 1024 * 1024; // or its commands this one

using Range = OpenDraws::Range;

// Of native textures all levels and layers
Range range_of(const HwSurf& s) {
    if (s.bytes) return {s.addr, s.addr + s.bytes};
    const uint32_t end = s.y_off + s.height, rows = s.qpitch > end ? s.qpitch : end;
    const uint64_t all = uint64_t{rows} * (s.depth ? s.depth : 1) + uint64_t{s.layer} * s.qpitch;
    return {s.addr, s.addr + s.pitch * (s.tiled_y ? (all + 31) & ~uint64_t{31} : s.tiled_x ? (all + 7) & ~uint64_t{7} : all)};
}
bool meet(const Range& a, const Range& b) { return a.start < b.end && b.start < a.end; }
bool same_surf(const HwSurf& a, const HwSurf& b) {
    return a.addr == b.addr && a.format == b.format && a.pitch == b.pitch && a.width == b.width && a.height == b.height &&
           a.tiled_y == b.tiled_y && a.tiled_x == b.tiled_x && a.depth == b.depth && a.lod == b.lod && a.layer == b.layer &&
           a.x_off == b.x_off && a.y_off == b.y_off &&
           a.hiz.addr == b.hiz.addr && a.hiz.clear == b.hiz.clear;
}

// Undoes a partly written addition to a batch
struct BatchMark {
    size_t cmd, state, relocs;
    explicit BatchMark(const Batch& b) : cmd(b.cmd.size()), state(b.state.size()), relocs(b.relocs.size()) {}
    void rewind(Batch& b) const { b.oom = !(b.cmd.resize(cmd) && b.state.resize(state) && b.relocs.resize(relocs)); }
};

// A draw without depth or stencil tests leaves the buffers of the draws before it bound, if they cover its targets.
void keep_zs(const OpenDraws& o, DrawSetup& s, const HwCaps& hw) {
    if (!o.open || o.samples != s.samples || (o.has_depth && (o.depth.lod || o.depth.depth > 1) && !hw.level_targets)) return;
    if (o.has_depth && o.depth.hiz.bound() && !hw.any_hiz && s.rs.flags & abi::kPipeRsLineSmooth) return;
    auto covers = [&](const HwSurf& z) { return z.level_w() >= s.fb_width && z.level_h() >= s.fb_height && z.depth >= s.layers; };
    if (!s.has_depth && o.has_depth && covers(o.depth) && (!s.has_stencil || zs_fit(o.depth, s.stencil))) {
        s.has_depth = true, s.depth = o.depth, s.ds.depth_test = s.ds.depth_write = false;
        if (!s.has_stencil) s.ds.stencil = false;
    }
    const bool fits = hw.zs_apart ? s.has_depth && same_surf(s.depth, o.depth) : !s.has_depth || zs_fit(s.depth, o.stencil);
    if (!s.has_stencil && o.has_stencil && fits && covers(o.stencil)) s.has_stencil = true, s.stencil = o.stencil, s.ds.stencil = false;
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
    for (const Range& x : o.stores)
        if (meet(x, r)) return true;
    return (o.depth_written && meet(range_of(o.depth), r)) || (o.stencil_written && meet(range_of(o.stencil), r));
}

bool draws_read(const OpenDraws& o, const Range& r) {
    for (const Range& x : o.reads)
        if (meet(x, r)) return true;
    return (o.has_depth && meet(range_of(o.depth), r)) || (o.has_stencil && meet(range_of(o.stencil), r));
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

Range texels_of(const HwSurf& s) { return {s.addr, s.addr + (s.native ? s.bytes : uint64_t{s.width} * s.pitch)}; }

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
        for (const ImageSurf& i : x.images) add(texels_of(i.surf));
    };
    stage(s.stage[0]), stage(s.stage[1]);
    if (s.gs) stage(*s.gs_stage);
    if (s.tes) stage(s.tess_stage->tcs), stage(s.tess_stage->tes);
    return ok;
}

// And the memory it writes other than its targets
bool store_ranges(const DrawSetup& s, gpu::Vec<Range>& out) {
    bool ok = true;
    for (uint32_t i = 0; i < s.so.nbuf; ++i) ok = out.push({s.so_addr[i], s.so_addr[i] + s.so.buf[i].mem.size}) && ok;
    auto stage = [&](const StageBind& x) {
        for (uint32_t m = x.buf_writes; m; m &= m - 1)
            if (const HwCbuf& c = x.buf[__builtin_ctz(m)]; c.bytes) ok = out.push({c.addr, c.addr + c.bytes}) && ok;
        for (const ImageSurf& i : x.images)
            if (i.writes) ok = out.push(texels_of(i.surf)) && ok;
    };
    stage(s.stage[0]), stage(s.stage[1]);
    if (s.gs) stage(*s.gs_stage);
    if (s.tes) stage(s.tess_stage->tcs), stage(s.tess_stage->tes);
    return ok;
}

bool draws_stencil(const DrawSetup& s) { return s.ds.stencil && (s.ds.front.writemask || s.ds.back.writemask); }
bool writes_stencil(const DrawSetup& s) { return s.has_stencil && draws_stencil(s); }
// One buffer for both is the depth buffer, a draw with stencil apart has both
bool writes_depth(const Device& d, const DrawSetup& s) {
    return s.has_depth && ((s.ds.depth_test && s.ds.depth_write) || (hw_caps(d).zs_combined && !s.has_stencil && draws_stencil(s)));
}

// Adds the draw to the open batch, or to a new one where it cannot follow the draws in there.
bool append_draw(Device& d, const DrawSetup& s) {
    OpenDraws& o = d.r3d->od;
    gpu::Vec<Range> reads, stores;
    if (!read_ranges(s, reads) || !store_ranges(s, stores)) return false;
    bool next = o.open && same_targets(o, s) && o.draws.state.size() * 4 < kOpenBatchState &&
                o.draws.cmd.size() * 4 < kOpenBatchCommands;
    for (const Range& r : reads) next = next && !draws_write(o, r);
    for (const Range& r : stores) next = next && !draws_write(o, r) && !draws_read(o, r);
    const bool depth_written = writes_depth(d, s), stencil_written = writes_stencil(s);
    if (next && ((depth_written && !o.depth_written) || (stencil_written && !o.stencil_written)))
        for (const Range& r : o.reads) // sampled by the draws before
            next = next && !(depth_written && meet(range_of(s.depth), r)) && !(stencil_written && meet(range_of(s.stencil), r));
    UrbRows rows;
    if (const uint32_t n = (s.vs->prog.vue_slots + 3) / 4; n > rows.vs) rows.vs = n;
    if (s.tes) {
        const uint32_t n = (s.tes->prog.vue_slots + 3) / 4;
        rows.hs = s.tcs->prog.gs_entry_rows, rows.ds = n > rows.vs ? n : rows.vs;
    }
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
    o.depth_written = (next && o.depth_written) || depth_written, o.stencil_written = (next && o.stencil_written) || stencil_written;
    for (uint32_t i = 0; i < s.nrt; ++i) o.rt[i] = s.rt[i];
    for (const Range& r : stores)
        if (!o.stores.push(r)) return draws_submit(d);
    for (const Range& r : reads)
        if (o.reads.empty() || r.start < o.reads.back().start || r.end > o.reads.back().end)
            if (!o.reads.push(r)) return draws_submit(d);
    return true;
}

// Whether the draw counts in queries of a kind: a geometry program of the driver does not, nor what is discarded before the clipper
bool counts_in(const P::State& st, uint32_t kind) {
    using T = abi::PipeQueryType;
    if (kind == kCountSamples) return st.count_samples;
    if (kind < kCountStats) return st.count_prims;
    if (kind == stat_kind(T::kGsInvocations) || kind == stat_kind(T::kGsPrims)) return st.count_stats && st.gs;
    const bool raster = kind >= stat_kind(T::kClipInvocations) && kind <= stat_kind(T::kFsInvocations);
    return st.count_stats && !(raster && (st.rs.flags & abi::kPipeRsDiscard));
}

bool draw_one(Device& d, P::State& st, const P::Draw& dr, const IndexList* list = nullptr, const DrawPart* part = nullptr, uint32_t parts = 0) {
    if (!d.r3d || !d.r3d->ok) return no(d, "no render engine");
    if (!st.vs) return no(d, "no vertex shader");
    // shadows are refreshed by their own submissions before the draw batch is built
    DrawSetup* s = gpu::make<DrawSetup>();
    const bool gs = st.gs || (st.so.nbuf && hw_caps(d).gs_streams);
    StageBind* gs_stage = gs ? gpu::make<StageBind>() : nullptr;
    TessBind* tess = st.tes ? gpu::make<TessBind>() : nullptr;
    if (!s || (gs && !gs_stage) || (st.tes && !tess))
        return gpu::destroy(s), gpu::destroy(gs_stage), gpu::destroy(tess), no(d, "out of memory");
    ++d.r3d->serial;
    bool ok = setup_draw(d, st, dr, *s, gs_stage, tess, list), counts = false;
    s->part = part, s->parts = parts;
    HwQuery* q[kCountKinds];
    bool open = false;
    for (uint32_t k = 0; k < kCountKinds; ++k) {
        HwQuery* h = d.r3d->query[k];
        q[k] = h && counts_in(st, k) && !(k == kCountSamples && s->passed.gtt) ? h : nullptr;
        if (!h) continue;
        open = true;
        const uint32_t weight = q[k] && hw_caps(d).gs_loops && k == stat_kind(abi::PipeQueryType::kGsInvocations) ? st.gs_ir->gs_invocations : 1;
        if ((!q[k] || h->open.weight != weight) && !query_cut(d, *h)) ok = ok && no(d, "query memory");
        if (!q[k]) continue;
        if (!h->counted) h->open.weight = weight;
        s->count[k] = {h->counted ? 0 : h->open.gtt, h->open.gtt + 8}, counts = true;
    }
    s->statistics = !open || st.count_samples || st.count_prims || st.count_stats; // no draw counts in somebody else's query
    gpu::Vec<QuerySlot>* const slots = s->passed.gtt ? &d.r3d->query[kCountSamples]->pend : nullptr;
    if (slots) counts = true, ok = slots->reserve(slots->size() + 2) && ok;
    if (ok && !s->shader_zs) keep_zs(d.r3d->od, *s, hw_caps(d));
    if (ok && !scratch_ready(d, *s)) ok = no(d, "scratch space");
    ok = ok && (append_draw(d, *s) || no(d, "draw batch")) && (!counts || draws_submit(d) || no(d, "query submission"));
    if (ok && s->loan) ok = return_loans(d, st, *s) || no(d, "copies of targets");
    for (HwQuery* x : q)
        if (ok && x) x->counted = true;
    if (slots) (void)(ok ? *slots : d.r3d->qfree).push(s->passed);
    if (ok && s->has_depth && s->depth.hiz.bound() && s->ds.depth_test && s->ds.depth_write) hiz_wrote(d, st.zs);
    if (ok && s->has_stencil && s->ds.stencil && (s->ds.front.writemask || s->ds.back.writemask) && (is_native(P::stencil_target(st)) || st.zs.samples > 1))
        stencil_wrote(d, P::stencil_target(st).mem);
    for (size_t k = d.r3d->stream_pos.size(); !ok && s->so_count && k-- > 0;) // nothing to append to
        if (d.r3d->stream_pos[k].pos.gtt == s->so_count) stream_forget(*d.r3d, k);
    if (ok)
        for (uint32_t i = 0; i < st.ncolor; ++i)
            if (st.color[i].valid()) shadows_gpu_wrote(d, st.color[i].mem), shadow_drawn(d, s->rt[i]);
    if (ok && (writes_depth(d, *s) || s->shader_zs)) shadow_drawn(d, s->depth);
    if (ok && writes_stencil(*s)) shadow_drawn(d, s->stencil);
    if (ok) {
        shader_wrote(d, st.vs_ir, st.gfx_sbuf[0], st.gfx_img[0]);
        shader_wrote(d, st.fs_ir, st.gfx_sbuf[1], st.gfx_img[1]);
        if (st.gs) shader_wrote(d, st.gs_ir, st.gfx_sbuf[P::kStageGs], st.gfx_img[P::kStageGs]);
        if (st.tes) {
            shader_wrote(d, st.tcs_ir, st.gfx_sbuf[P::kStageTcs], st.gfx_img[P::kStageTcs]);
            shader_wrote(d, st.tes_ir, st.gfx_sbuf[P::kStageTes], st.gfx_img[P::kStageTes]);
        }
    }
    gpu::destroy(s), gpu::destroy(gs_stage), gpu::destroy(tess);
    return ok;
}

// `build` makes the module and returns whether it could; a failure is remembered, as every draw asks
template <class Build> const LineProgram* line_program(Device& d, P::Shader* of, uint64_t key, Build&& build) {
    for (const LineProgram* l : ps(of)->lines)
        if (l->key == key) return l->sh ? l : nullptr;
    auto* l = gpu::make<LineProgram>();
    if (!l) return nullptr;
    l->key = key;
    if (!ps(of)->lines.push(l)) return gpu::destroy(l), nullptr;
    if (build(*l) && l->cb < P::kMaxCbufs) l->sh = pipe_shader_make(d, l->ir);
    return l->sh ? l : nullptr;
}

// Smooth lines as quads with the coverage GL asks for; the antialiasing of the hardware gives short segments full pixels.
// False: the hardware draws them, as it does when queries count primitives or statistics.
bool line_quads(Device& d, const P::State& st, P::State& quads, uint32_t* consts) {
    namespace U = gpu::core::util;
    if (!st.vs_ir || !st.fs_ir || st.vs_ir->outputs.size() > 63) return false;
    const bool first = st.rs.flags & abi::kPipeRsFlatFirst;
    const uint64_t flat = U::line_aa_flat(st.vs_ir->outputs, st.fs_ir->inputs, st.rs.flags);
    const LineProgram* gs = line_program(d, st.vs, flat | uint64_t{first} << 63, [&](LineProgram& l) { return U::line_aa_gs(st.vs_ir->outputs, flat, first, l.ir); });
    const LineProgram* fs = gs ? line_program(d, st.fs, 0, [&](LineProgram& l) { return U::line_aa_fs(*st.fs_ir, l.ir, &l.cb); }) : nullptr;
    if (!fs) return false;
    U::line_aa_params(st.vp.w, st.vp.h, st.rs.line_width, st.rs.flags & abi::kPipeRsLineStipple, st.rs.line_factor, st.rs.line_pattern, consts);
    quads = st, U::line_aa_raster(quads.rs);
    quads.gs = reinterpret_cast<P::Shader*>(gs->sh), quads.gs_ir = &gs->ir, quads.fs = reinterpret_cast<P::Shader*>(fs->sh), quads.fs_ir = &fs->ir;
    P::CBuf cb;
    cb.cpu = reinterpret_cast<const uint8_t*>(consts), cb.bytes = 16 * U::kLineAaVec4s;
    quads.cb[P::kStageGs][0] = cb, quads.cb[1][fs->cb] = cb;
    return true;
}

bool draw_hook(FbDev* self, P::State& st, const P::Draw& dr) {
    Device& d = dev(self);
    if (d.r3d && d.r3d->line_quads && gpu::core::util::line_aa_draw(st, dr) && !st.count_prims && !st.count_stats) {
        uint32_t consts[4 * gpu::core::util::kLineAaVec4s];
        P::State* quads = gpu::make<P::State>();
        const bool can = quads && line_quads(d, st, *quads, consts), ok = can && draw_hook(self, *quads, dr);
        gpu::destroy(quads);
        if (can) return ok;
    }
    if (indices_native(d, st, dr)) return draw_one(d, st, dr);
    if (!d.r3d || !d.r3d->ok) return no(d, "no render engine");
    IndexList list;
    if (!indices_rewrite(d, st, dr, list)) return false;
    constexpr size_t kParts = 32768; // of a batch
    for (size_t i = 0, n = list.draws.size(); i < n; i += kParts)
        if (!draw_one(d, st, list.draw, &list, &list.draws[i], static_cast<uint32_t>(n - i < kParts ? n - i : kParts))) return false;
    return true;
}

bool setup_dispatch(Device& d, P::State& st, const P::Dispatch& x, ComputeSetup& s) {
    const S::Module& ir = *st.cs_ir;
    Images images;
    if (!setup_images(d, ir, st.img, s.stage, images)) return false;
    for (const S::StorageBuf& sb : ir.sbufs)
        if (!storage_buffer(d, st.sbuf[sb.binding], sb.writes, sb.binding, s.stage)) return false;
    if (x.indirect.size) {
        if (!before_gpu_read(d, x.indirect)) return no(d, "indirect buffer sync");
        s.indirect = pool_va(d, x.indirect);
    }
    for (uint32_t k = 0; k < 3; ++k) s.groups[k] = s.stage.driver[0][k] = x.groups[k], s.local_size[k] = ir.local_size[k];
    s.shared_bytes = ir.shared_bytes;
    const VarKey key = stage_key(d, st, P::kStageCs, st.cs);
    s.cs = !key.plain() || !ir.images.empty() ? variant(d, ps(st.cs), ir, key, {}, &images) : ps(st.cs)->var[0][0];
    if (!s.cs) return no_else(d, "compute program variant");
    return setup_stage(d, st, P::kStageCs, *s.cs, nullptr, s.stage) && (scratch_grow(d, kScratchCs, s.cs->prog.scratch) || no(d, "scratch space"));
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
    HwQuery* h = d.r3d->query[kCountDispatched];
    if (h && !query_cut(d, *h)) return no(d, "query memory");
    auto* s = gpu::make<ComputeSetup>();
    if (!s) return no(d, "out of memory");
    ++d.r3d->serial;
    Batch b;
    bool ok = setup_dispatch(d, st, x, *s);
    if (h && x.indirect.size) s->count = h->open.gtt; // counts known here need no counter
    ok = ok && ((emit_compute(d, b, *s) && render_submit(d, b)) || no_else(d, "dispatch batch"));
    gpu::destroy(s);
    if (!ok) return false;
    const uint32_t* size = st.cs_ir->local_size;
    if (h && x.indirect.size) h->counted = true;
    else if (h) h->total += uint64_t{size[0]} * size[1] * size[2] * x.groups[0] * x.groups[1] * x.groups[2];
    shader_wrote(d, st.cs_ir, st.sbuf, st.img);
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
            if (!draw_target(d, s, full, t)) return no(d, "colour target shadow");
            for (uint32_t l = 0; l < s.layers; ++l)
                if (!rect_clear_color(d, layer_of(t, l), r, bits, m)) return no(d, "colour clear", pipe_ev(s.fmt));
            shadows_gpu_wrote(d, s.mem);
        }
    const P::Surface& z = st.zs;
    if (!z.valid() || !(c.mask & (abi::kPipeClearDepth | abi::kPipeClearStencil))) return true;
    const bool cd = (c.mask & abi::kPipeClearDepth) && (nomask || st.ds.depth_write);
    const P::Surface& sten = P::stencil_target(st);
    const uint8_t sm = (c.mask & abi::kPipeClearStencil) && has_stencil(sten)
                           ? (nomask ? 0xff : st.ds.front.writemask)
                           : 0;
    const P::Rect r = clear_rect(st, z.width, z.height);
    if (!r.w || !r.h || (!cd && !sm)) return true;
    const bool apart = st.stencil.valid(), zs = cd || !apart;
    const bool ok = (!zs || depth_clear(d, z, r, cd, c.depth, apart ? 0 : sm, c.stencil)) && (!apart || !sm || depth_clear(d, sten, r, false, 0, sm, c.stencil));
    return ok || no_else(d, "depth clear");
}

// May the copy read what it writes? Different views of the same memory count as overlapping.
bool rects_overlap(const P::Surface& a, const P::Rect& ar, const P::Surface& b, const P::Rect& br) {
    if (a.mem.vram >= b.mem.vram + b.mem.size || b.mem.vram >= a.mem.vram + a.mem.size) return false;
    if (is_native(a) && is_native(b) && a.mem.vram == b.mem.vram && !same_image(a, b)) return false;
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
    if (P::fmt_info(dst.fmt).kind == P::kDepth && P::fmt_info(src.fmt).kind == P::kDepth && (is_native(dst) || is_native(src))) {
        const auto i = [](uint32_t v) { return static_cast<int32_t>(v); };
        P::Blit b;
        b.mask = abi::kPipeBlitDepth | (P::fmt_has_stencil(dst.fmt) && P::fmt_has_stencil(src.fmt) ? abi::kPipeBlitStencil : 0u), b.clip = dr;
        b.dst[0] = i(dr.x), b.dst[1] = i(dr.y), b.dst[2] = i(dr.x + dr.w), b.dst[3] = i(dr.y + dr.h);
        b.src[mirror_x ? 2 : 0] = i(sr.x), b.src[mirror_x ? 0 : 2] = i(sr.x + sr.w);
        b.src[mirror_y ? 3 : 1] = i(sr.y), b.src[mirror_y ? 1 : 3] = i(sr.y + sr.h);
        return d.r3d && d.r3d->ok && (++d.r3d->serial, blit_region(d, dst, src, b)) ? true : no(d, "depth blit within a texture");
    }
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
    if (!fmt_render(ds.fmt) || fmt_tex(ss.fmt) == kNoSurfaceFormat || !P::fmt_is_texture(ss.fmt))
        return no(d, "blit formats dst<<8|src", pipe_ev(ds.fmt) << 8 | pipe_ev(ss.fmt));
    const P::FmtInfo &di = P::fmt_info(ds.fmt), &si = P::fmt_info(ss.fmt);
    const bool dint = di.kind == P::kUint || di.kind == P::kSint, sint = si.kind == P::kUint || si.kind == P::kSint;
    if (dint != sint) return no(d, "blit between integer and float formats"); // not defined for blits
    HwSurf from, to;
    ++d.r3d->serial;
    const bool copy = !part && !mirror_x && !mirror_y && ds.fmt == ss.fmt && dr.w == sr.w && dr.h == sr.h;
    if (rects_overlap(ds, dr, ss, sr)) { // the linear paths copy in bands
        if (is_native(ds) || is_native(ss))
            return (copy && is_native(ds) && is_native(ss) && native_move(d, ds, dr, ss, sr, 0)) || no(d, "blit within a texture");
        if (!before_gpu_write(d, ds.mem) || !before_gpu_read(d, ss.mem)) return no(d, "blit surface sync");
        to = rt_surf(d, ds), from = rt_surf(d, ss);
        to.set_tiling(ds.tiling), from.set_tiling(ss.tiling);
    } else if (!draw_target(d, ds, false, to) || !read_source(d, ss, from)) {
        return no(d, "blit surface shadow");
    }
    const bool done = !copy || is_native(ds) || is_native(ss) ? false
                      : from.tiled_y || to.tiled_y
                          ? d.blt_tiled && blt_copy(d, di.bytes, {to.addr, to.pitch, to.tiled_y}, dr.x, dr.y,
                                                    {from.addr, from.pitch, from.tiled_y}, sr.x, sr.y, dr.w, dr.h)
                          : blt_blit(d, ds, dr, ss, sr);
    if (!done && copy && (d.blt_tiled || to.tiled_y) && rects_overlap(ds, dr, ss, sr)) { // within the same rows
        const uint32_t row = (dr.w * di.bytes + 63) & ~63u;
        if (!staging(d, uint64_t{row} * dr.h)) return false;
        if (!d.blt_tiled) {
            CopyRect out, in;
            from.format = to.format = fmt_uint_alias(di.bytes), from.integer = to.integer = true;
            out.dst = from, out.dst.addr = d.r3d->staging.gtt, out.dst.pitch = row, out.dst.tiled_y = false;
            out.dst.width = dr.w, out.dst.height = dr.h;
            out.src = from, out.sx = sr.x, out.sy = sr.y, in.src = out.dst, in.dst = to, in.dx = dr.x, in.dy = dr.y;
            out.w = in.w = dr.w, out.h = in.h = dr.h;
            if (!rect_copies(d, &out, 1) || !rect_copies(d, &in, 1)) return no(d, "blit within rows");
            return shadows_gpu_wrote(d, ds.mem), true;
        }
        const BltSurf mid{d.r3d->staging.gtt, row};
        if (!blt_copy(d, di.bytes, mid, 0, 0, {from.addr, from.pitch, from.tiled_y}, sr.x, sr.y, dr.w, dr.h) ||
            !blt_copy(d, di.bytes, {to.addr, to.pitch, to.tiled_y}, dr.x, dr.y, mid, 0, 0, dr.w, dr.h))
            return no(d, "blit within rows");
        return shadows_gpu_wrote(d, ds.mem), true;
    }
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

uint64_t tex_size_hook(FbDev* self, const P::Texture& t) {
    return t.samples > 1 ? ms_tex_size(dev(self), t) : native_size(dev(self), t);
}

uint64_t zs_size_hook(FbDev* self, abi::PipeFmt fmt, uint32_t width, uint32_t height, uint32_t) {
    P::Texture t;
    t.fmt = fmt, t.width = width, t.height = height;
    return native_size(dev(self), t);
}

bool tex_write_hook(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                    const void* data) {
    Device& d = dev(self);
    if (!d.r3d || !d.r3d->ok || !is_native(t)) return no(d, "texture write");
    ++d.r3d->serial;
    return native_write(d, t, level, layer, {x, y, w, h}, data);
}

bool tex_read_hook(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
                   void* data) {
    Device& d = dev(self);
    if (!d.r3d || !d.r3d->ok || !is_native(t)) return no(d, "texture read");
    ++d.r3d->serial;
    return native_read(d, t, level, layer, {x, y, w, h}, data);
}

bool tex_copy_hook(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, const P::Rect& r, uint32_t aspect, uint64_t vram_off,
                   uint32_t pitch, bool to_mem) {
    Device& d = dev(self);
    if (!d.r3d || !d.r3d->ok || !is_native(t)) return false;
    ++d.r3d->serial;
    return native_copy(d, t, level, layer, r, aspect, vram_off, pitch, to_mem);
}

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
    if (!open_store(d, va, pitch, s, row, rows) && !rect_upload(d, va, pitch, s, row, rows)) return false;
    shadows_gpu_wrote(d, m);
    return true;
}

bool write_hook(FbDev* self, uint64_t dst, const void* data, uint32_t bytes) {
    return write_rows_hook(self, dst, bytes, data, bytes, 1);
}

// As texels of the largest size that the alignment allows
bool copy_rows_hook(FbDev* self, uint64_t dst, uint64_t dst_pitch, uint64_t src, uint64_t src_pitch, uint32_t row, uint32_t rows) {
    Device& d = dev(self);
    const uint32_t max = hw_caps(d).max_dim, max_pitch = hw_caps(d).max_pitch;
    if (!row || !rows) return true;
    if (!d.r3d || !d.r3d->ok) return no(d, "no render engine");
    if (rows > 1 && (dst_pitch < row || src_pitch < row || dst_pitch > max_pitch || src_pitch > max_pitch)) return no(d, "copy row pitch");
    const P::Mem to{dst, dst_pitch * (rows - 1) + row}, from{src, src_pitch * (rows - 1) + row};
    if (!pool_has(d, dst, to.size) || !pool_has(d, src, from.size) || (dst < src + from.size && src < dst + to.size))
        return no(d, "copy ranges");
    uint32_t bytes = 16;
    while ((dst | src | row | (rows > 1 ? dst_pitch | src_pitch : 0)) & (bytes - 1)) bytes /= 2;
    ++d.r3d->serial;
    if (!before_gpu_read(d, from) || !before_gpu_write(d, to)) return no(d, "copy surface sync");
    for (uint32_t y = 0, h; y < rows; y += h) {
        h = rows - y < max ? rows - y : max;
        for (uint32_t x = 0, w; x < row; x += w) {
            w = row - x < max * bytes ? row - x : max * bytes;
            const auto part = [&](uint64_t at, uint64_t pitch) {
                P::Surface s;
                s.fmt = uint_fmt(bytes), s.width = w / bytes, s.height = h;
                s.pitch = rows > 1 ? static_cast<uint32_t>(pitch) : (w + 63) & ~63u;
                s.mem = {at + y * pitch + x, (h - 1) * pitch + w};
                return s;
            };
            const P::Surface ds = part(dst, dst_pitch), ss = part(src, src_pitch);
            const P::Rect r{0, 0, ds.width, h};
            if (!blt_blit(d, ds, r, ss, r) &&
                !rect_blit(d, rt_surf(d, ds), r, rt_surf(d, ss), r, abi::PipeFilter::kNearest, true, false, false))
                return no(d, "copy draw");
        }
    }
    shadows_gpu_wrote(d, to);
    return true;
}

bool copy_hook(FbDev* self, uint64_t dst, uint64_t src, uint64_t bytes) {
    Device& d = dev(self);
    constexpr uint32_t kRow = 1u << 16;
    if ((dst | src) & 63 || bytes & 3) { // not for the linear copies of the blitter
        const auto rows = static_cast<uint32_t>(bytes / kRow), rest = static_cast<uint32_t>(bytes % kRow);
        const uint64_t at = bytes - rest;
        if (copy_rows_hook(self, dst, kRow, src, kRow, kRow, rows) && copy_rows_hook(self, dst + at, kRow, src + at, kRow, rest, 1))
            return true;
    }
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

bool open_store(Device& d, uint64_t va, uint64_t pitch, const void* data, uint32_t row, uint32_t rows) {
    constexpr uint64_t kMaxOpenWrites = 256 * 1024;
    if ((va | pitch | row) & 3 || uint64_t{row} * rows > hw_caps(d).max_store) return false;
    OpenDraws& o = d.r3d->od;
    const Range r{va, va + pitch * (rows - 1) + row};
    if ((o.open && (draws_read(o, r) || draws_write(o, r))) || o.writes.cmd.size() * 4 > kMaxOpenWrites)
        if (!draws_submit(d)) return false;
    const BatchMark at(o.writes);
    if (emit_store(d, o.writes, va, pitch, data, row, rows, !o.writes.cmd.size())) return true;
    at.rewind(o.writes);
    return false;
}

bool draw_target(Device& d, const P::Surface& s, bool discard, HwSurf& out) {
    if (!s.tiling) return color_target(d, s, discard, out);
    out = rt_surf(d, s), out.set_tiling(s.tiling);
    return before_gpu_write(d, s.mem);
}

bool read_source(Device& d, const P::Surface& s, HwSurf& out) {
    if (!s.tiling) return color_source(d, s, out);
    out = rt_surf(d, s), out.set_tiling(s.tiling);
    return before_gpu_read(d, s.mem);
}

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
    if (hw_caps(d).native_layout)
        b.linear_tex = true, b.pipe_zs_size = zs_size_hook, b.pipe_tex_write = tex_write_hook, b.pipe_tex_read = tex_read_hook, b.pipe_tex_copy = tex_copy_hook;
    b.pipe_write = write_hook, b.pipe_write_rows = write_rows_hook;
    b.pipe_copy = copy_hook, b.pipe_copy_rows = copy_rows_hook;
    // linear surfaces take any multiple of the element size; every batch invalidates the read caches
    b.pipe_2d_pitch = 1, b.pipe_tex_linear = true, b.pipe_cpu_upload = true, b.pipe_tex_views = true;
    b.hw_blit_mono1bpp = mono_hook;
    query_hook(d);
    if (!b.hw_set) b.hw_set = [](FbDev* self, const char* key, size_t len, uint32_t value) { return render_set(dev(self), key, len, value); };
    b.hw_flush = flush_hook;
    b.hw_wait_idle = wait_idle_hook;
    b.hw_sync_read = sync_read_hook;
    b.hw_vram_free = vram_free_hook;
    b.hw_vram_reclaim = vram_reclaim_hook, b.pipe_tex_vram = true;
}

} // namespace fb::INTEL_NS
