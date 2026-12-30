// AMD R600/R700: the programmable pipe: IR shaders compiled per vertex layout and fragment state, draws of every GL
// primitive type with indices, instancing, constants, textures, 8 render targets, depth/stencil, clipping and
// geometry shaders
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/mem.h"
#include "compile.h"
#include "drivers/common/fixed_util.h"
#include "r600_internal.h"
#include "core/util/line_vs.h"
#include "core/util/prim_aa.h"

namespace fb::r600 {

using namespace reg;
namespace P = gpu::pipe;
namespace S = gpu::shader;
using abi::PipeFmt;

namespace {

// VS resources: vertex buffers 0-15, the values of unbound attributes, then the textures; 16 sampler units per stage
constexpr uint32_t kResDefaults = 16, kVsTexBase = 17, kProgUnits = 16;
// Buffer resources of relatively read constants, one per kcache bank: PS after its textures, VS after its textures
constexpr uint32_t kPsCbufBase = kProgUnits, kVsCbufBase = kVsTexBase + kProgUnits;
constexpr uint32_t kTdVsSamplerBorderRed = 0xa600;
// GS resources: its textures, the ESGS ring, the buffers of relatively read constants; the copy shader's GSVS ring
// after those of the VS, whose resources the ES takes
constexpr uint32_t kGsRing = kProgUnits, kGsCbufBase = kProgUnits + 1, kVsGsvsRing = kVsCbufBase + isa::kKcacheBanks;
constexpr uint32_t kVsPointRows = kVsGsvsRing + 1; // PointRow of points without sprites
constexpr uint32_t kVsLayerPass = kVsGsvsRing + 2; // {pass, layers} of multisampled layered targets
constexpr uint32_t kVsInstanceBase = kVsGsvsRing + 3; // {first instance} of draws a packet per instance
constexpr uint32_t kVsEdgeFlags = kVsGsvsRing + 4;    // the edge flag bytes (pipe::EdgeFlags)
constexpr uint32_t kPm4DrawIndex = 0x2b, kFmt32_32_32 = 47;
constexpr uint32_t kRegPaSuPolyOffsetFrontScale = 0x28e00;
constexpr uint32_t kFsTwoSide = 1, kFsAlphaOne = 2, kFsAlphaCoverage = 4, kFsLine = 8, kFsLineQuad = 16, kFsPointAa = 32,
                   kFsPolyStipple = 64;

// One compiled variant of a shader in VRAM (FbDev::vram_take)
struct Program {
    uint64_t off = 0, bytes = 0;
    uint8_t gprs = 1, stack = 1;
    ShaderInfo info;
    VsAttr attrs[P::kMaxAttribs]; // VS key, with the stream outputs and the ring slots of an ES
    gpu::Vec<StreamOut> so;
    gpu::Vec<RingSlot> ring;
    bool es = false;
    bool prim_id = false;         // VS key: the primitive id for the fragment shader (scenario A)
    bool layer_pass = false;      // copy shader key: culls the vertices of other layers
    bool inst_base = false;       // VS key: CompileOptions::instance_base
    bool edges = false;           // VS key: CompileOptions::edge_resource
    uint32_t key = 0;             // FS key
    uint8_t stipple_unit = 0;     // kFsPolyStipple: the sampler unit of the stipple texture
    uint8_t grid = 0;             // VS and copy shader key: CompileOptions::point_grid
};

// A geometry shader keeps its program as variant 0, the copy shaders per stream output in copies
struct Shader {
    S::Stage stage = S::Stage::kVertex;
    gpu::Vec<Program*> variants;
    gpu::Vec<Program*> copies;
    gpu::Vec<RingSlot> ring; // GS: the ESGS ring slots of its inputs
    S::Module copy;          // GS: its copy shader
    gpu::Vec<Shader*> lines; // VS and GS: line_gs() variants (line_draw), by line_key and line_flat
    bool line = false;       // such a variant, with its module in ir
    uint8_t line_key = 0;    // bit 0 half z, bit 1 z clip, bit 2 quads, bit 3 the first end provokes, bit 4 adjacency
    uint64_t line_flat = 0;
    uint16_t line_binding = 0; // its constants of line_vs_params()
    uint32_t cs_local[3] = {1, 1, 1}; // CS workgroup dimensions
    S::Module ir;
};

R600Dev* dev_of(FbDev* self) { return reinterpret_cast<R600Dev*>(self); }

// --- vertex formats (SQ_VTX_WORD1 DATA_FORMAT, NUM_FORMAT_ALL 0 norm 1 int 2 scaled, FORMAT_COMP_ALL) ---

bool vtx_fmt(PipeFmt f, VsAttr& a) {
    constexpr uint8_t X = kSelX, Y = kSelY, Z = kSelZ, W = kSelW, O = kSel0, I = kSel1;
    enum : uint8_t { kNorm, kInt, kScaled };
    struct V {
        uint8_t format, num;
        bool sign;
        uint8_t sel[4];
    } v;
    switch (f) {
    // float data as the engine's shaders fetch it: scaled and signed (UNVERIFIED that it matters)
    case PipeFmt::kR32Float: v = {kFmt32Float, kScaled, true, {X, O, O, I}}; break;
    case PipeFmt::kR32G32Float: v = {kFmt32_32Float, kScaled, true, {X, Y, O, I}}; break;
    case PipeFmt::kR32G32B32Float: v = {kFmt32_32_32Float, kScaled, true, {X, Y, Z, I}}; break;
    case PipeFmt::kR32G32B32A32Float: v = {kFmt32_32_32_32Float, kScaled, true, {X, Y, Z, W}}; break;
    case PipeFmt::kR16Float: v = {kFmt16Float, kScaled, true, {X, O, O, I}}; break;
    case PipeFmt::kR16G16Float: v = {kFmt16_16Float, kScaled, true, {X, Y, O, I}}; break;
    case PipeFmt::kR16G16B16A16Float: v = {kFmt16_16_16_16Float, kScaled, true, {X, Y, Z, W}}; break;
    case PipeFmt::kR8Unorm: v = {kFmt8, kNorm, false, {X, O, O, I}}; break;
    case PipeFmt::kR8G8Unorm: v = {kFmt8_8, kNorm, false, {X, Y, O, I}}; break;
    case PipeFmt::kR8G8B8A8Unorm: v = {kFmt8_8_8_8, kNorm, false, {X, Y, Z, W}}; break;
    case PipeFmt::kB8G8R8A8Unorm: v = {kFmt8_8_8_8, kNorm, false, {Z, Y, X, W}}; break;
    case PipeFmt::kR8Snorm: v = {kFmt8, kNorm, true, {X, O, O, I}}; break;
    case PipeFmt::kR8G8Snorm: v = {kFmt8_8, kNorm, true, {X, Y, O, I}}; break;
    case PipeFmt::kR8G8B8A8Snorm: v = {kFmt8_8_8_8, kNorm, true, {X, Y, Z, W}}; break;
    case PipeFmt::kR8Uint: v = {kFmt8, kInt, false, {X, O, O, I}}; break;
    case PipeFmt::kR8G8Uint: v = {kFmt8_8, kInt, false, {X, Y, O, I}}; break;
    case PipeFmt::kR8G8B8A8Uint: v = {kFmt8_8_8_8, kInt, false, {X, Y, Z, W}}; break;
    case PipeFmt::kR8Sint: v = {kFmt8, kInt, true, {X, O, O, I}}; break;
    case PipeFmt::kR8G8Sint: v = {kFmt8_8, kInt, true, {X, Y, O, I}}; break;
    case PipeFmt::kR8G8B8A8Sint: v = {kFmt8_8_8_8, kInt, true, {X, Y, Z, W}}; break;
    case PipeFmt::kR8G8B8A8Uscaled: v = {kFmt8_8_8_8, kScaled, false, {X, Y, Z, W}}; break;
    case PipeFmt::kR16Unorm: v = {kFmt16, kNorm, false, {X, O, O, I}}; break;
    case PipeFmt::kR16G16Unorm: v = {kFmt16_16, kNorm, false, {X, Y, O, I}}; break;
    case PipeFmt::kR16G16B16A16Unorm: v = {kFmt16_16_16_16, kNorm, false, {X, Y, Z, W}}; break;
    case PipeFmt::kR16Snorm: v = {kFmt16, kNorm, true, {X, O, O, I}}; break;
    case PipeFmt::kR16G16Snorm: v = {kFmt16_16, kNorm, true, {X, Y, O, I}}; break;
    case PipeFmt::kR16G16B16A16Snorm: v = {kFmt16_16_16_16, kNorm, true, {X, Y, Z, W}}; break;
    case PipeFmt::kR16Uint: v = {kFmt16, kInt, false, {X, O, O, I}}; break;
    case PipeFmt::kR16G16Uint: v = {kFmt16_16, kInt, false, {X, Y, O, I}}; break;
    case PipeFmt::kR16G16B16A16Uint: v = {kFmt16_16_16_16, kInt, false, {X, Y, Z, W}}; break;
    case PipeFmt::kR16Sint: v = {kFmt16, kInt, true, {X, O, O, I}}; break;
    case PipeFmt::kR16G16Sint: v = {kFmt16_16, kInt, true, {X, Y, O, I}}; break;
    case PipeFmt::kR16G16B16A16Sint: v = {kFmt16_16_16_16, kInt, true, {X, Y, Z, W}}; break;
    case PipeFmt::kR16G16Sscaled: v = {kFmt16_16, kScaled, true, {X, Y, O, I}}; break;
    case PipeFmt::kR16G16B16A16Sscaled: v = {kFmt16_16_16_16, kScaled, true, {X, Y, Z, W}}; break;
    case PipeFmt::kR32Uint: v = {kFmt32, kInt, false, {X, O, O, I}}; break;
    case PipeFmt::kR32G32Uint: v = {kFmt32_32, kInt, false, {X, Y, O, I}}; break;
    case PipeFmt::kR32G32B32Uint: v = {kFmt32_32_32, kInt, false, {X, Y, Z, I}}; break;
    case PipeFmt::kR32G32B32A32Uint: v = {kFmt32_32_32_32, kInt, false, {X, Y, Z, W}}; break;
    case PipeFmt::kR32Sint: v = {kFmt32, kInt, true, {X, O, O, I}}; break;
    case PipeFmt::kR32G32Sint: v = {kFmt32_32, kInt, true, {X, Y, O, I}}; break;
    case PipeFmt::kR32G32B32Sint: v = {kFmt32_32_32, kInt, true, {X, Y, Z, I}}; break;
    case PipeFmt::kR32G32B32A32Sint: v = {kFmt32_32_32_32, kInt, true, {X, Y, Z, W}}; break;
    default: return false;
    }
    a.format = v.format, a.num_format = v.num, a.signed_comp = v.sign;
    // GL 4.2 signed normalization max(c / (2^(b-1) - 1), -1): SRF_MODE_ZERO_CLAMP_MINUS_ONE (R600_ISA VTX SRF_MODE_ALL 0)
    a.srf_mode = false;
    for (uint32_t c = 0; c < 4; ++c) a.dst_sel[c] = v.sel[c];
    return true;
}

// --- caps ---

void prog_caps(FbDev* self, abi::PipeCaps& c) {
    const R600Dev* d = dev_of(self);
    c.level = static_cast<uint32_t>(abi::PipeLevel::kSm4);
    c.features = abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatFlowControl | abi::kPipeFeatVsTexture |
                 abi::kPipeFeatInteger | abi::kPipeFeatNpot | abi::kPipeFeatTex3d | abi::kPipeFeatTexCube |
                 abi::kPipeFeatTexArray | abi::kPipeFeatTexCompressed | abi::kPipeFeatInstancing |
                 abi::kPipeFeatIndepEnable | abi::kPipeFeatTexOffset | abi::kPipeFeatCubeFaces |
                 abi::kPipeFeatFmtWide | abi::kPipeFeatTexFloat | abi::kPipeFeatRtFloat | abi::kPipeFeatTexRgtc |
                 abi::kPipeFeatSrgb | abi::kPipeFeatShadow | abi::kPipeFeatDepthFloat | abi::kPipeFeatStreamOut |
                 abi::kPipeFeatDepthClamp | abi::kPipeFeatTexMs | abi::kPipeFeatGeometry |
                 abi::kPipeFeatDualSrc | abi::kPipeFeatCompute;
    c.features2 |= abi::kPipeFeat2Tex3dTarget;
    c.features2 |= abi::kPipeFeat2SrgbRender;
    // CB_BLEND0-7_CONTROL with PER_MRT_BLEND; UNVERIFIED that the R600 itself lacks them (Mesa r600_state.c:331)
    if (d->family != Family::kR600) c.features |= abi::kPipeFeatIndepBlend;
    c.max_tex_size = kMaxDim, c.max_cube_size = kMaxDim, c.max_layers = kMaxDim;
    c.max_tex3d_size = 2048; // UNVERIFIED: Mesa r600_pipe.c 12 levels of 3D textures
    c.max_fs_units = c.max_vs_units = kProgUnits, c.max_tex_bindings = kProgUnits;
    c.max_targets = P::kMaxTargets, c.max_attribs = P::kMaxAttribs;
    c.max_varyings = 24;    // of the 32 SPI inputs: room for position, face and back colours
    c.max_cbuf_vec4s = isa::kKcacheConsts; // a kcache buffer: KCACHE_ADDR reaches 256 lines of 16
    c.max_point_size = gpu::fmath::bits(4095.0f), c.max_line_width = gpu::fmath::bits(4095.0f); // 12.4 radii
    c.max_aniso = 1;
    c.sample_counts = 1 | 2 | 4 | 8; // PA_SC_AA_CONFIG MSAA_NUM_SAMPLES
    c.samples_bits = 64;
    c.max_xfb_components = 64; // UNVERIFIED limit of VGT_STRMOUT_VTX_STRIDE; GL's least
    c.max_texel_buffer = 1u << 27; // 16-byte texels within SQ_VTX_CONSTANT_WORD1 SIZE (32 bits)
    // GSVS items of 16384 dwords, within SQ_GSVS_RING_ITEMSIZE (15 bits); 32 parameters of the copy shader
    // (SPI_VS_OUT_CONFIG VS_EXPORT_COUNT); 16 input vec4s, GL 3.2's least, fetched from the ring where read
    c.max_gs_vertices = S::kMaxGsVertices, c.max_gs_vec4s = 4096, c.max_gs_inputs = 16, c.max_gs_outputs = 32;
    c.max_cs_threads = 1024, c.max_cs_size_x = 1024, c.max_cs_size_y = 1024, c.max_cs_size_z = 64;
    c.max_cs_shared = 0, c.max_cs_storage_bufs = kMaxComputeSbufs;
}

uint32_t prog_fmt_caps(FbDev* self, PipeFmt f) {
    uint32_t c = 0;
    VsAttr a;
    if (vtx_fmt(f, a)) c |= abi::kFmtCapVertex | (P::fmt_is_texel(f) ? abi::kFmtCapTexBuffer : 0u);
    FmtDesc fd;
    if (fmt_desc(f, fd)) {
        // UNVERIFIED: float32 filtering (no restriction in R6xx_3D_Registers or the R700 ISA; Mesa r600 filters them)
        const bool plain = !integer_number(fd.number);
        c |= abi::kFmtCapTexture | (plain ? abi::kFmtCapFilter : 0u);
        if (fd.swap != ~0u) c |= abi::kFmtCapRender | (plain ? abi::kFmtCapBlend : 0u);
        if (!fd.prog) c |= pipe_fmt_caps(self, f) & (abi::kFmtCapFilter | abi::kFmtCapBlend);
    }
    uint32_t db, bpe;
    if (depth_fmt(f, db, bpe)) c |= abi::kFmtCapRender | abi::kFmtCapTexture | abi::kFmtCapFilter | abi::kFmtCapMultisample;
    // integers resolve by sample 0 (copy_samples), not SPECIAL_RESOLVE_BOX
    else if (c & abi::kFmtCapRender) c |= abi::kFmtCapMultisample;
    return c;
}

// Every target but buffers in tiles; 3D levels halve their slices; multisampled 2D textures and arrays of one level
uint64_t prog_tex_size(FbDev* self, const P::Texture& t) {
    using T = abi::PipeTexTarget;
    const bool ms_target = t.target == T::k2D || t.target == T::k2DArray || t.target == T::k2DMS || t.target == T::k2DMSArray;
    if (t.samples > 1 && (!ms_target || t.levels != 1 || !(prog_fmt_caps(self, t.fmt) & abi::kFmtCapMultisample)))
        return 0;
    if (t.target == T::kBuffer || t.target == T::kCubeArray || t.width > kMaxDim ||
        t.height > kMaxDim || t.depth > kMaxDim || (t.target == T::kCube && t.depth != 6))
        return 0;
    Surf s;
    return tex_surf(dev_of(self), t, s) ? s.bytes : 0;
}

// --- shaders ---

void free_program(R600Dev* d, Program* p) {
    if (p->bytes) retire_later(d, p->off, p->bytes);
    usr::destroy(p);
}

// p into VRAM of its own
bool place(R600Dev* d, isa::Program& code, Program& p) {
    FbDev& b = d->base;
    p.bytes = (uint64_t{code.size()} * 4 + 255) & ~uint64_t{255};
    if (!b.vram_take || !b.vram_take(&b, p.bytes, 256, p.off)) return p.bytes = 0, false;
    auto* dst = reinterpret_cast<volatile uint32_t*>(d->vram + p.off);
    for (uint32_t i = 0; i < code.size(); ++i) dst[i] = abi::cpu_to_le32(code.data()[i]);
    d->new_code = true;
    return true;
}

Program* build(R600Dev* d, const S::Module& m, CompileOptions& o, const char*& why) {
    Program* p = usr::make<Program>();
    if (!p) return why = "out of memory", nullptr;
    isa::Program code(chip(d));
    o.chip = chip(d);
    why = compile(m, o, code, p->info);
    if (why || !place(d, code, *p)) {
        if (!why) why = "no video memory for the program";
        usr::destroy(p);
        return nullptr;
    }
    p->gprs = static_cast<uint8_t>(p->info.gprs ? p->info.gprs : 1);
    // 4 subentries per entry fit every thread group width (ISA 3.6.5 table 3.5)
    const uint32_t stack = p->info.stack_entries(4);
    if (stack > 255) return why = "stack too deep", free_program(d, p), nullptr;
    p->stack = static_cast<uint8_t>(stack);
    return p;
}

bool same_so(const gpu::Vec<StreamOut>& a, const gpu::Vec<StreamOut>& b);
void prog_shader_destroy(FbDev* self, P::Shader* s);

void gs_options(CompileOptions& o) {
    o.tex_resource_base = 0, o.sampler_base = 0, o.cbuf_resource_base = kGsCbufBase, o.ring_resource = kGsRing;
}

// The copy shader reads GS output k from GSVS ring vec4 k of the vertex
bool copy_layout(gpu::Vec<VsAttr>& a, uint32_t n) {
    if (!a.resize(n)) return false;
    for (uint32_t k = 0; k < n; ++k) {
        a[k] = VsAttr{};
        a[k].used = true, a[k].resource = kVsGsvsRing, a[k].offset = static_cast<uint16_t>(16 * k);
        a[k].format = kFmt32_32_32_32, a[k].num_format = 1, a[k].raw_index = true; // the raw words
    }
    return true;
}

Program* copy_program(R600Dev* d, Shader* gs, const gpu::Vec<StreamOut>& so, uint8_t grid, bool layer_pass, const char*& why) {
    for (Program* p : gs->copies)
        if (p->grid == grid && p->layer_pass == layer_pass && same_so(p->so, so)) return p;
    gpu::Vec<VsAttr> layout; // one per GS output, beyond the vertex attributes
    if (!copy_layout(layout, static_cast<uint32_t>(gs->copy.inputs.size()))) return why = "out of memory", nullptr;
    CompileOptions o;
    o.attrs = layout.data(), o.nattrs = static_cast<uint32_t>(layout.size()), o.copy_shader = true;
    o.so = so.data(), o.nso = static_cast<uint32_t>(so.size()), o.point_grid = grid, o.point_resource = kVsPointRows;
    o.layer_pass = layer_pass ? static_cast<uint8_t>(kVsLayerPass) : 0;
    Program* p = build(d, gs->copy, o, why);
    if (!p) return nullptr;
    p->grid = grid, p->layer_pass = layer_pass;
    if (!p->so.copy_from(so) || !gs->copies.push(p)) return why = "out of memory", free_program(d, p), nullptr;
    return p;
}

void fs_options(CompileOptions& o, uint32_t key) {
    o.two_side = key & kFsTwoSide;
    o.alpha_one = key & kFsAlphaOne, o.alpha_coverage = key & kFsAlphaCoverage;
    o.frag_rows = true, o.cbuf_resource_base = kPsCbufBase;
    o.tex_resource_base = 0, o.sampler_base = 0;
}

// A generic layout for the first compile: every attribute as four floats of buffer 0
void probe_layout(VsAttr* a) {
    for (uint32_t i = 0; i < P::kMaxAttribs; ++i) {
        a[i] = VsAttr{};
        a[i].used = true;
        vtx_fmt(PipeFmt::kR32G32B32A32Float, a[i]);
    }
}

// Compiles once to decline what the compiler cannot do; the fragment shader keeps the result as its first variant
// GSVS ring dwords of a vertex and of a GS thread (SQ_GS_VERT_ITEMSIZE, SQ_GSVS_RING_ITEMSIZE "format is [16:2]");
// R6xx before the RS780 take whole cache lines (UNVERIFIED: Mesa r600_state.c:2722)
uint32_t gs_item_dwords(const R600Dev* d, const ShaderInfo& gs) {
    const uint32_t a = d->family == Family::kRv610 ? 32u : d->family < Family::kRs780 ? 16u : 1u;
    return (gs.gs_max_vertices * gs.gs_vert_vec4s * 4 + a - 1) / a * a;
}

const char* gs_supported(const R600Dev* d, const ShaderInfo& gs) {
    if (!gs.gs_max_vertices || gs.gs_max_vertices > S::kMaxGsVertices) return "geometry shader: vertex count";
    if (gs_item_dwords(d, gs) > 0x7fff) return "geometry shader: output beyond SQ_GSVS_RING_ITEMSIZE";
    return nullptr;
}

// Compiles once to decline what the compiler cannot do; the fragment and geometry shaders keep the result as their
// first variant
P::Shader* prog_shader_create(FbDev* self, const S::Module& m) {
    R600Dev* d = dev_of(self);
    const bool gs = m.stage == S::Stage::kGeometry, cs = m.stage == S::Stage::kCompute;
    if (m.stage != S::Stage::kVertex && m.stage != S::Stage::kFragment && !gs && !cs)
        return pipe_decline(*self, "shader: stage"), nullptr;
    Shader* sh = usr::make<Shader>();
    if (!sh) return nullptr;
    sh->stage = m.stage;
    CompileOptions o;
    VsAttr layout[P::kMaxAttribs];
    if (m.stage == S::Stage::kVertex) {
        probe_layout(layout);
        o.attrs = layout, o.nattrs = P::kMaxAttribs, o.tex_resource_base = kVsTexBase, o.sampler_base = 0;
        o.cbuf_resource_base = kVsCbufBase;
    } else if (cs) {
        for (uint32_t i = 0; i < 3; ++i) sh->cs_local[i] = m.local_size[i] ? m.local_size[i] : 1u;
        o.sbuf_resource_base = 0, o.tex_resource_base = kVsTexBase, o.sampler_base = 0;
        o.cbuf_resource_base = kVsCbufBase;
    } else if (gs) {
        gs_options(o);
    } else {
        fs_options(o, 0);
    }
    const char* why = nullptr;
    Program* p = build(d, m, o, why);
    const bool keep = m.stage != S::Stage::kVertex;
    if (p && gs && (why = gs_supported(d, p->info))) free_program(d, p), p = nullptr;
    if (p && gs && (!gs_ring_inputs(m, sh->ring) || !copy_module(m, sh->copy))) why = "out of memory", free_program(d, p), p = nullptr;
    if (!p || (keep && !sh->variants.push(p)) || (gs && !copy_program(d, sh, {}, 0, false, why))) {
        if (p && !(keep && sh->variants.size())) free_program(d, p);
        prog_shader_destroy(self, reinterpret_cast<P::Shader*>(sh));
        return pipe_decline(*self, why ? why : "out of memory"), nullptr;
    }
    if (!keep) free_program(d, p);
    return reinterpret_cast<P::Shader*>(sh);
}

void prog_shader_destroy(FbDev* self, P::Shader* s) {
    R600Dev* d = dev_of(self);
    Shader* sh = reinterpret_cast<Shader*>(s);
    if (!sh) return;
    for (Program* p : sh->variants) free_program(d, p);
    for (Program* p : sh->copies) free_program(d, p);
    for (Shader* l : sh->lines) prog_shader_destroy(self, reinterpret_cast<P::Shader*>(l));
    usr::destroy(sh);
}

bool same_layout(const VsAttr* a, const VsAttr* b) {
    for (uint32_t i = 0; i < P::kMaxAttribs; ++i) {
        const VsAttr &x = a[i], &y = b[i];
        if (x.used != y.used || x.resource != y.resource || x.format != y.format || x.num_format != y.num_format ||
            x.signed_comp != y.signed_comp || x.srf_mode != y.srf_mode || x.offset != y.offset || x.mega != y.mega ||
            x.divisor != y.divisor || __builtin_memcmp(x.dst_sel, y.dst_sel, 4))
            return false;
    }
    return true;
}

bool same_so(const gpu::Vec<StreamOut>& a, const gpu::Vec<StreamOut>& b) {
    if (a.size() != b.size()) return false;
    for (uint32_t i = 0; i < a.size(); ++i)
        if (a[i].sem != b[i].sem || a[i].index != b[i].index || a[i].first != b[i].first || a[i].count != b[i].count ||
            a[i].buffer != b[i].buffer || a[i].dword != b[i].dword)
            return false;
    return true;
}

bool same_ring(const gpu::Vec<RingSlot>& a, const gpu::Vec<RingSlot>& b) {
    if (a.size() != b.size()) return false;
    for (uint32_t i = 0; i < a.size(); ++i)
        if (a[i].sem != b[i].sem || a[i].index != b[i].index) return false;
    return true;
}

// The vertex shader as ES of a geometry shader reading the ring slots `ring`
Program* es_program(R600Dev* d, Shader* sh, const S::Module& m, const VsAttr* layout, const gpu::Vec<RingSlot>& ring,
                    const char*& why) {
    for (Program* p : sh->variants)
        if (p->es && same_layout(p->attrs, layout) && same_ring(p->ring, ring)) return p;
    CompileOptions o;
    o.attrs = layout, o.nattrs = P::kMaxAttribs, o.tex_resource_base = kVsTexBase, o.sampler_base = 0;
    o.cbuf_resource_base = kVsCbufBase, o.es = true, o.es_ring = ring.data(), o.nes_ring = static_cast<uint32_t>(ring.size());
    Program* p = build(d, m, o, why);
    if (!p) return nullptr;
    __builtin_memcpy(p->attrs, layout, sizeof(p->attrs));
    p->es = true;
    if (!p->ring.copy_from(ring) || !sh->variants.push(p)) return why = "out of memory", free_program(d, p), nullptr;
    return p;
}

Program* vs_program(R600Dev* d, Shader* sh, const S::Module& m, const VsAttr* layout, const gpu::Vec<StreamOut>& so,
                    bool prim_id, uint8_t grid, bool inst_base, bool edges, const char*& why) {
    for (Program* p : sh->variants)
        if (!p->es && p->prim_id == prim_id && p->grid == grid && p->inst_base == inst_base && p->edges == edges &&
            same_layout(p->attrs, layout) && same_so(p->so, so))
            return p;
    CompileOptions o;
    o.prim_id = prim_id, o.instance_base = inst_base ? static_cast<uint8_t>(kVsInstanceBase) : 0;
    o.edge_resource = edges ? static_cast<uint8_t>(kVsEdgeFlags) : 0;
    o.attrs = layout, o.nattrs = P::kMaxAttribs, o.tex_resource_base = kVsTexBase, o.sampler_base = 0;
    o.cbuf_resource_base = kVsCbufBase, o.so = so.data(), o.nso = static_cast<uint32_t>(so.size());
    o.point_grid = grid, o.point_resource = kVsPointRows;
    Program* p = build(d, m, o, why);
    if (!p) return nullptr;
    __builtin_memcpy(p->attrs, layout, sizeof(p->attrs));
    p->grid = grid, p->inst_base = inst_base, p->edges = edges;
    if (!p->so.copy_from(so)) return why = "out of memory", free_program(d, p), nullptr;
    p->prim_id = prim_id;
    if (!sh->variants.push(p)) return why = "out of memory", free_program(d, p), nullptr;
    return p;
}

bool reads_prim_id(const S::Module& fs) {
    for (const S::Io& io : fs.inputs)
        if (io.sem == S::Sem::kPrimitiveId) return true;
    return false;
}

Program* fs_program(R600Dev* d, Shader* sh, const S::Module& m, uint32_t key, const char*& why) {
    for (Program* p : sh->variants)
        if (p->key == key) return p;
    CompileOptions o;
    fs_options(o, key);
    // the segments of line_gs(): stippled, the counter from kLineCountVarying, quads covered; smooth points covered;
    // polygons stippled
    namespace U = gpu::core::util;
    S::Module vm;
    uint16_t lb = 0;
    uint8_t unit = 0;
    if ((key & kFsLine) && !U::line_fs(m, key & kFsLineQuad, true, vm, &lb, true)) return why = "line fragment shader", nullptr;
    if ((key & kFsPointAa) && !U::point_aa_fs(m, vm)) return why = "smooth point fragment shader", nullptr;
    if ((key & kFsPolyStipple) && !U::poly_stipple_fs(m, vm, kProgUnits, &unit)) return why = "polygon stipple fragment shader", nullptr;
    Program* p = build(d, key & (kFsLine | kFsPointAa | kFsPolyStipple) ? vm : m, o, why);
    if (!p) return nullptr;
    p->key = key, p->stipple_unit = unit;
    if (!sh->variants.push(p)) return why = "out of memory", free_program(d, p), nullptr;
    return p;
}

// --- draw state ---

struct Target {
    Image img;
    bool on = false;
};

struct Frame {
    Target color[P::kMaxTargets];
    Depth z;
    bool has_z = false;
    uint32_t samples = 1;
    uint32_t passes = 1; // multisampled layered targets: a pass per layer
    P::Rect clip;
};

// Layer pass of a multisampled layered target as a single layer (layered_image declines them); passes the
// fewest layers of such targets. One layered view of FMASK/CMASK slices is UNVERIFIED, so it is not used
P::Surface pass_layer(const P::Surface& s, uint32_t pass, uint32_t& passes) {
    if (s.layers <= 1 || s.samples <= 1) return s;
    passes = passes && passes < s.layers ? passes : s.layers;
    P::Surface o = s;
    o.layer = s.layer + pass, o.layers = 1;
    return o;
}

// Layered targets: slice 0 of the level with CB/DB_*_VIEW SLICE_START the first layer ("added to the
// RenderTargetArrayIndex") and SLICE_MAX the last; the layout's slices must be those of PITCH_TILE_MAX x SLICE_TILE_MAX
template <class F> bool layered_image(const P::Surface& s, Image& img, F image) {
    if (s.layers <= 1) return image(s, img);
    if (s.pitch || s.samples > 1 || s.layer + uint64_t{s.layers} > 2048) return false;
    P::Surface s0 = s, s1 = s;
    s0.layer = 0, s1.layer = 1;
    Image second;
    if (!image(s0, img) || !image(s1, second) || second.off - img.off != uint64_t{img.pitch} * img.rows * img.bpe) return false;
    if (img.mode == kLinearGeneral) return false; // SLICE_START is an address there
    img.view = s.layer | (s.layer + s.layers - 1) << 13, img.slices = s.layer + s.layers;
    return true;
}

bool color_target(const R600Dev* d, const P::Surface& s, Image& img) {
    return layered_image(s, img, [d](const P::Surface& x, Image& m) { return target_image(d, x, m); });
}

bool depth_target(const R600Dev* d, const P::Surface& s, Depth& z) {
    return layered_image(s, z.img, [d, &z](const P::Surface& x, Image& m) {
        Depth t;
        if (!depth_image(d, x, t)) return false;
        z.format = t.format, z.stencil = t.stencil, m = t.img;
        return true;
    });
}

bool prepare_frame(R600Dev* d, const P::State& st, Frame& f, uint32_t pass = 0) {
    uint32_t w = kMaxDim, h = kMaxDim, passes = 0;
    bool any = false;
    for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) {
        const P::Surface s = pass_layer(st.color[i], pass, passes);
        if (!s.valid()) continue;
        if (!color_target(d, s, f.color[i].img)) return pipe_decline(d->base, "draw: colour target", i);
        f.samples = s.samples;
        const Image& m = f.color[i].img;
        if (m.number == kNumFloat && (st.rs.flags & abi::kPipeRsClampFragColor))
            return pipe_decline(d->base, "draw: clamped float target", i);
        // ROP3 "must be 0xcc (source) if BLEND_FLOAT32 is set for any enabled render target"
        if (st.blend[0].logic && blend_float32(m)) return pipe_decline(d->base, "draw: logic operation on wide target", i);
        f.color[i].on = any = true;
        w = w < f.color[i].img.width ? w : f.color[i].img.width;
        h = h < f.color[i].img.height ? h : f.color[i].img.height;
    }
    if (st.stencil.valid()) return pipe_decline(d->base, "draw: separate stencil");
    if (st.zs.valid()) {
        if (!depth_target(d, pass_layer(st.zs, pass, passes), f.z)) return pipe_decline(d->base, "draw: depth buffer");
        f.samples = st.zs.samples;
        f.has_z = any = true;
        w = w < f.z.img.width ? w : f.z.img.width, h = h < f.z.img.height ? h : f.z.img.height;
    }
    if (!any) return pipe_decline(d->base, "draw: no target");
    f.passes = passes ? passes : 1;
    if (!fixed::clip_rect(st, w, h, f.clip)) f.clip.w = f.clip.h = 0; // an empty scissor
    return true;
}

uint32_t vgt_prim(abi::PipePrim p) {
    using Pr = abi::PipePrim;
    switch (p) { // R6xx_3D_Registers VGT_PRIMITIVE_TYPE
    case Pr::kPoints: return 1;
    case Pr::kLines: return 2;
    case Pr::kLineStrip: return 3;
    case Pr::kTriangles: return 4;
    case Pr::kTriangleFan: return 5;
    case Pr::kTriangleStrip: return 6;
    case Pr::kLineLoop: return 18;
    case Pr::kQuads: return 19;
    case Pr::kQuadStrip: return 20;
    case Pr::kPolygon: return 21;
    case Pr::kLinesAdj: return 10; // the adjacency types only with a GS (scenario G), strips with adjacency as lists
    case Pr::kLineStripAdj: return 11;
    case Pr::kTrianglesAdj: return 12;
    case Pr::kTriangleStripAdj: return 13;
    default: return 0;
    }
}

bool filled(abi::PipePrim p) { return p >= abi::PipePrim::kTriangles && p <= abi::PipePrim::kPolygon; }

// An index restarts where it equals the restart index as is (GL 4.6 section 10.3.6): none of a type too narrow for it
bool restarts(const P::State& st, const P::Draw& draw) {
    return draw.indexed && st.ib.restart && (st.ib.index_bytes >= 4 || st.ib.restart_index >> 8 * st.ib.index_bytes == 0);
}

// What the rasterizer gets of a draw of p: the output strips of a geometry shader
abi::PipePrim raster_prim(const P::State& st, abi::PipePrim p) {
    using Pr = abi::PipePrim;
    if (p == Pr::kLinesAdj || p == Pr::kLineStripAdj) p = Pr::kLines;
    if (p == Pr::kTrianglesAdj || p == Pr::kTriangleStripAdj) p = Pr::kTriangles;
    if (!st.gs || !st.gs_ir) return p;
    const S::GsPrim o = st.gs_ir->gs_out;
    return o == S::GsPrim::kPoints ? abi::PipePrim::kPoints : o == S::GsPrim::kLines ? abi::PipePrim::kLineStrip
                                                                                    : abi::PipePrim::kTriangleStrip;
}

bool both_faces(const P::State& st, abi::PipePolyMode m) { return st.rs.poly_front == m && st.rs.poly_back == m; }

// Smooth points (GL 2.1 section 3.4.2), points of polygons too: the PA's sprite squares, whose PointCoord gives
// point_aa_fs() the coverage; multisampled ones stay round points of the shader
bool smooth_points(const P::State& st, const P::Draw& draw) {
    const abi::PipePrim rp = raster_prim(st, draw.prim);
    if (!(st.rs.flags & abi::kPipeRsPointSmooth) || (st.rs.flags & abi::kPipeRsDiscard) ||
        (rp != abi::PipePrim::kPoints && !(filled(rp) && both_faces(st, abi::PipePolyMode::kPoint))))
        return false;
    return !(st.rs.flags & abi::kPipeRsMultisample) || P::target_samples(st) <= 1;
}

// Polygon stipple (GL 2.1 section 3.5.6) of filled polygons by poly_stipple_fs() and a texture of the pattern
bool poly_stipple(const P::State& st, const P::Draw& draw) {
    return (st.rs.flags & abi::kPipeRsPolyStipple) && !(st.rs.flags & abi::kPipeRsDiscard) && filled(raster_prim(st, draw.prim)) &&
           both_faces(st, abi::PipePolyMode::kFill);
}

// Points without sprite rules (GL 2.1 3.4.1) by the shader before the PA, which draws squares of any size and centre;
// multisampled ones are round in GL 2.1 3.3.3, which the PA cannot draw (docs/R600.md); m: the VS or GS
uint8_t point_grid(const P::State& st, const P::Draw& draw, const S::Module& m) {
    const uint32_t fl = st.rs.flags;
    if (raster_prim(st, draw.prim) != abi::PipePrim::kPoints || (fl & abi::kPipeRsPointSprite) || smooth_points(st, draw)) return 0;
    if ((fl & abi::kPipeRsMultisample) && P::target_samples(st) > 1) return 0;
    if (fl & abi::kPipeRsProgPointSize)
        for (const S::Io& io : m.outputs)
            if (io.sem == S::Sem::kPointSize) return 2;
    return 1;
}

} // namespace

void zs_written(R600Dev* d, uint64_t off, uint64_t bytes) {
    for (ZsCopy& z : d->zs_copies)
        if (off < z.tex + z.tex_bytes && z.tex < off + bytes) z.dirty = true;
}

void zs_forget(R600Dev* d, uint64_t off, uint64_t bytes) {
    for (uint32_t i = 0; i < d->zs_copies.size();) {
        const ZsCopy z = d->zs_copies[i];
        if (z.tex >= off && z.tex < off + bytes) {
            retire_later(d, z.off, z.tex_bytes);
            d->zs_copies[i] = d->zs_copies.back();
            d->zs_copies.pop();
        } else {
            ++i;
        }
    }
}

namespace {

// The colour copy of a Z24S8 or Z32F_S8X24 texture at off: DEPTH_COPY of each level and layer the DB wrote since
// the last one, in COLOR_8_24 or COLOR_X24_8_32_FLOAT
bool zs_copy(R600Dev* d, const P::Texture& t, const Surf& s, uint32_t db, uint64_t& off) {
    ZsCopy* z = nullptr;
    for (ZsCopy& e : d->zs_copies)
        if (e.tex == t.mem.vram) z = &e;
    if (z && (z->width != t.width || z->height != t.height || z->depth != t.depth || z->levels != t.levels)) {
        zs_forget(d, t.mem.vram, 1);
        z = nullptr;
    }
    if (!z) {
        ZsCopy n;
        n.tex = t.mem.vram, n.tex_bytes = s.bytes, n.width = t.width, n.height = t.height, n.depth = t.depth;
        n.levels = t.levels;
        if (!d->base.vram_take || !d->base.vram_take(&d->base, s.bytes, pipe_tex_align(&d->base, t), n.off)) return false;
        if (!d->zs_copies.push(n)) return d->base.vram_give(&d->base, n.off, s.bytes), false;
        z = &d->zs_copies.back();
    }
    if (z->dirty) {
        const float black[4] = {};
        for (uint32_t level = 0; level < s.levels; ++level)
            for (uint32_t layer = 0; layer < s.layers; ++layer) {
                Image src, dst;
                if (!tex_image(d, t, level, layer, true, src)) return false;
                dst = src;
                dst.off = z->off + (src.off - t.mem.vram), dst.tile_type = 0;
                const bool flt = db == kDepthX24_8_32Float;
                dst.format = flt ? kFmtX24_8_32Float : kFmt8_24, dst.number = flt ? kNumFloat : kNumUnorm, dst.swap = 0;
                RectShader ps;
                ps.off = d->ps_fill, ps.gprs = d->ps_fill_gprs, ps.consts = black, ps.nconst = 1;
                ps.zs = &src, ps.zs_format = db;
                const uint32_t rect[6] = {0, 0, src.width, src.height, 0, 0};
                if (!draw_rects(d, dst, ps, rect, 1)) return false;
            }
        z->dirty = false;
    }
    off = z->off;
    return true;
}

// Texture of a sampler unit: the whole chain from its base level, with the format's DST_SEL after the view swizzle.
// Depth reads as R: Z16 and Z32F in the DB's tiles (TILE_TYPE 1, UNVERIFIED in AMD documents: Mesa
// r600_texture.c:974), Z24S8 and Z32F_S8X24 from their colour copies
bool bind_image(R600Dev* d, const P::Texture& t, Image& img) {
    using T = abi::PipeTexTarget;
    const bool ms = t.target == T::k2DMS || t.target == T::k2DMSArray;
    if (t.stencil || ms != (t.samples > 1) || t.first_layer || (t.layers && t.layers != t.depth) || (!t.driver_layout && !t.driver_zs))
        return false;
    FmtDesc f;
    Surf s;
    uint32_t db, bpe;
    const bool depth = depth_fmt(t.fmt, db, bpe);
    if (depth) {
        const PipeFmt as = db == kDepth16 ? PipeFmt::kR16Unorm : db == kDepth32Float ? PipeFmt::kR32Float : PipeFmt::kNone;
        if (as != PipeFmt::kNone) fmt_desc(as, f);
        else if (db == kDepth8_24) f = {kFmt8_24, kNumUnorm, ~0u, {kSelX, kSel0, kSel0, kSel1}, 4, 1, true};
        else f = {kFmtX24_8_32Float, kNumFloat, ~0u, {kSelX, kSel0, kSel0, kSel1}, 8, 1, true};
    }
    if ((!depth && !fmt_desc(t.fmt, f)) || !tex_surf(d, t, s)) return false;
    uint64_t at = t.mem.vram;
    // multisampled depth in place: no HTILE, so nothing the DB compressed (as resolve_zs reads it)
    const bool copy = depth && (db == kDepth8_24 || db == kDepthX24_8_32Float) && !d->zs_direct && !ms;
    if (copy && !zs_copy(d, t, s, db, at)) return false;
    const SurfLevel& l = s.level[0];
    img.off = at, img.mode = l.mode, img.bpe = s.bpe, img.rows = l.height;
    img.pitch = l.pitch * s.block, img.width = t.width;
    img.height = t.target == T::k1D || t.target == T::k1DArray ? 1 : t.height;
    img.format = f.format, img.number = f.number, img.swap = 0, img.tile_type = depth && !copy ? 1 : 0;
    for (uint32_t c = 0; c < 4; ++c) {
        const uint8_t sw = t.swizzle[c];
        img.sel[c] = sw <= abi::kPipeSwzA ? f.sel[sw] : sw == abi::kPipeSwz0 ? uint8_t{kSel0} : uint8_t{kSel1};
    }
    switch (t.target) {
    case T::k1D: img.dim = 0, img.depth = 1; break;
    case T::k2D: case T::kRect: img.dim = 1, img.depth = 1; break;
    case T::k3D: img.dim = 2, img.depth = t.depth; break;
    case T::kCube: img.dim = 3, img.depth = 1; break; // one cube of 6 faces
    case T::k1DArray: img.dim = 4, img.depth = t.depth; break;
    case T::k2DArray: img.dim = 5, img.depth = t.depth; break;
    // DIM 2D_MSAA, 2D_ARRAY_MSAA; UNVERIFIED: LAST_LEVEL log2 samples (Mesa r600_state.c:803)
    case T::k2DMS: case T::k2DMSArray: {
        img.dim = t.target == T::k2DMS ? 6 : 7, img.depth = t.target == T::k2DMS ? 1 : t.depth;
        uint8_t log2 = 0;
        while ((1u << log2) < t.samples) ++log2;
        img.base_level = 0, img.last_level = log2, img.mip_off = at, img.samples = t.samples;
        return img.off + s.bytes <= t.mem.vram + t.mem.size;
    }
    default: return false;
    }
    const uint32_t top = t.levels - 1;
    const uint32_t base = t.base_level < top ? t.base_level : top, last = t.max_level < top ? t.max_level : top;
    img.base_level = static_cast<uint8_t>(base), img.last_level = static_cast<uint8_t>(last > base ? last : base);
    img.mip_off = at + (s.levels > 1 ? s.level[1].offset : 0);
    return copy || img.off + s.bytes <= t.mem.vram + t.mem.size || s.bytes <= t.mem.size;
}

struct Unit {
    Image img;
    bool seamless = false; // a cube map filtered across faces
    uint32_t samp[3];
    uint32_t border[4];
    VsAttr buf; // a buffer texture: the format of its resource (SQ_VTX_CONSTANT_WORD2)
    uint64_t buf_at = 0, buf_bytes = 0;
    bool buffer = false;
};

// A buffer texture in place, its masks and size in the driver constants drv (rows of kBufferRows, BufferRow)
bool buffer_unit(R600Dev* d, const P::Texture& t, Unit& u, uint32_t* drv) {
    VsAttr& a = u.buf;
    if (!P::fmt_is_texel(t.fmt) || !vtx_fmt(t.fmt, a)) return false;
    const uint32_t bpe = P::fmt_info(t.fmt).bytes;
    const uint64_t n = t.width < t.mem.size / bpe ? t.width : t.mem.size / bpe;
    if (!n || t.mem.vram + n * bpe > d->base.vram_bytes) return false;
    u.buffer = true, u.buf_at = mc(d, t.mem.vram), u.buf_bytes = n * bpe;
    const uint32_t one = a.num_format == 1 ? 1u : f2u(1.0f);
    for (uint32_t c = 0; c < 4; ++c) {
        const uint8_t s = t.swizzle[c];
        const uint32_t k = s <= abi::kPipeSwzA ? uint32_t{a.dst_sel[s]} : s == abi::kPipeSwz1 ? uint32_t{kSel1} : uint32_t{kSel0};
        if (k < 4) drv[(kBufMaskX + k) * 4 + c] = abi::cpu_to_le32(~0u);
        else if (k == kSel1) drv[kBufOr * 4 + c] = abi::cpu_to_le32(one);
    }
    drv[kBufSize * 4] = abi::cpu_to_le32(static_cast<uint32_t>(n));
    return true;
}

// cube: bit 0 cube maps filtered per face, bit 1 across faces (linear filters only, TA_CNTL_AUX of the draw);
// drv: the stage's driver constants, sized by info
bool prepare_units(R600Dev* d, const P::TexBinding* tex, const ShaderInfo& info, Unit* u, uint32_t& cube, uint32_t* drv) {
    for (uint32_t i = 0; i < kProgUnits; ++i) {
        if (!(info.samplers >> i & 1)) continue;
        const P::TexBinding& tb = tex[i];
        const bool buffer = info.tex_buffers >> i & 1;
        if (!tb.bound() || buffer != (tb.tex.target == abi::PipeTexTarget::kBuffer))
            return pipe_decline(d->base, "draw: texture", i);
        if (buffer) {
            if (!buffer_unit(d, tb.tex, u[i], drv + (info.buffer_row + i * kBufferRows) * 4))
                return pipe_decline(d->base, "draw: buffer texture", i);
            continue;
        }
        if (!bind_image(d, tb.tex, u[i].img)) return pipe_decline(d->base, "draw: texture", i);
        if (tb.tex.samples > 1 && !u[i].img.tile_type) // colour drawn with compressed samples
            for (uint32_t l = 0; l < u[i].img.depth; ++l) {
                P::Texture t = tb.tex;
                Image li;
                t.target = abi::PipeTexTarget::k2DArray;
                if (!tex_image(d, t, 0, l, false, li) || !ms_expand(d, li)) return pipe_decline(d->base, "draw: multisample texture", i);
            }
        if (tb.samp.unnormalized) return pipe_decline(d->base, "draw: sampler", i);
        sampler_words(tb.samp, tb.tex.levels, u[i].samp);
        if (tb.tex.target == abi::PipeTexTarget::kCube) {
            const bool lin = tb.samp.min == abi::PipeFilter::kLinear || tb.samp.mag == abi::PipeFilter::kLinear;
            if (tb.samp.cube_faces) cube |= 1u;
            else if (lin) cube |= 2u, u[i].seamless = true, u[i].samp[0] &= ~0x1ffu; // CLAMP_X/Y/Z wrap, as the TA forces (Mesa r600_state.c:1865)
        }
        if (tb.tex.target == abi::PipeTexTarget::k3D) { // Z_FILTER of the slices
            const bool lin = tb.samp.min == abi::PipeFilter::kLinear || tb.samp.mag == abi::PipeFilter::kLinear;
            u[i].samp[0] |= (lin ? 2u : 1u) << 15;
        }
        // The border colour skips DST_SEL: the view swizzle applied here (UNVERIFIED in AMD documents; Mesa
        // PIPE_QUIRK_TEXTURE_BORDER_COLOR_SWIZZLE_R600, st_atom_sampler.c)
        float bc[4];
        P::fmt_border(tb.tex.fmt, tb.samp.border, bc);
        for (uint32_t c = 0; c < 4; ++c) {
            const uint8_t sw = tb.tex.swizzle[c];
            u[i].border[c] = sw <= abi::kPipeSwzA ? f2u(bc[sw]) : f2u(sw == abi::kPipeSwz0 ? 0.0f : 1.0f);
        }
    }
    return true;
}

// Attribute layout of the bound vertex state; unbound locations read the defaults buffer
bool vertex_layout(R600Dev* d, const P::State& st, const S::Module& vs, VsAttr* a) {
    for (uint32_t i = 0; i < P::kMaxAttribs; ++i) a[i] = VsAttr{};
    for (const S::Io& io : vs.inputs) {
        if (io.sem != S::Sem::kGeneric || io.index >= P::kMaxAttribs) continue;
        VsAttr& v = a[io.index];
        v.used = true;
        const P::Attrib* at = nullptr;
        for (uint32_t k = 0; k < st.nattrib; ++k)
            if (st.attrib[k].location == io.index) at = &st.attrib[k];
        if (!at || at->fmt == PipeFmt::kNone) {
            v.resource = kResDefaults, v.offset = static_cast<uint16_t>(io.index * 16u);
            v.format = kFmt32_32_32_32, v.num_format = 1; // the raw words
            for (uint32_t c = 0; c < 4; ++c) v.dst_sel[c] = static_cast<uint8_t>(c);
            continue;
        }
        if (at->slot >= P::kMaxVertexBuffers || at->offset > 0xffff || !vtx_fmt(at->fmt, v))
            return pipe_decline(d->base, "draw: vertex attribute", io.index);
        v.resource = at->slot, v.offset = static_cast<uint16_t>(at->offset);
        v.divisor = st.vb[at->slot].divisor;
    }
    return true;
}

// fmt: DATA_FORMAT, NUM_FORMAT_ALL and FORMAT_COMP_ALL of fetches with USE_CONST_FIELDS (SQ_VTX_CONSTANT_WORD2)
void emit_buffer_resource(Commands& c, uint32_t slot, uint64_t at, uint64_t bytes, uint32_t stride, const VsAttr* fmt = nullptr) {
    const uint32_t f = fmt ? uint32_t{fmt->format} << 20 | uint32_t{fmt->num_format} << 26 | uint32_t{fmt->signed_comp} << 28 : 0u;
    const uint32_t res[7] = {static_cast<uint32_t>(at), static_cast<uint32_t>(bytes ? bytes - 1 : 0),
                             static_cast<uint32_t>(at >> 32 & 0xff) | stride << 8 | f, 0, 0, 0, 3u << 30};
    c.resource(slot, res);
}
void emit_vtx_resource(Commands& c, uint32_t slot, uint64_t at, uint64_t bytes, uint32_t stride) {
    emit_buffer_resource(c, kResVs + slot, at, bytes, stride);
}

// The kcache buffers of a stage for one draw (GPU addresses): UBOs in place, inline data and driver constants staged
struct Cbufs {
    uint64_t off[isa::kKcacheBanks] = {};
    uint32_t vec4s[isa::kKcacheBanks] = {};
};

bool place_consts(R600Dev* d, const P::State& st, uint32_t stage, const ShaderInfo& info, const uint32_t* driver,
                  Cbufs& cb) {
    for (const ConstPlace& cp : info.consts) {
        if (!cp.vec4s) continue;
        const P::CBuf& b = st.cb[stage][cp.binding];
        const uint64_t bytes = uint64_t{cp.vec4s} * 16;
        cb.vec4s[cp.bank] = cp.vec4s;
        if (!b.cpu && b.bytes && b.mem.size) { // a UBO: the kcache reads it in place, whole lines from 256 bytes
            if (b.mem.vram & 255 || b.mem.vram + ((bytes + 255) & ~uint64_t{255}) > d->base.vram_bytes)
                return pipe_decline(d->base, "draw: constant buffer", cp.binding);
            cb.off[cp.bank] = mc(d, b.mem.vram);
            continue;
        }
        const uint32_t have = b.cpu ? static_cast<uint32_t>(b.bytes < bytes ? b.bytes : bytes) : 0u;
        if (!(cb.off[cp.bank] = stage_consts(d, b.cpu, have, cp.vec4s))) return pipe_decline(d->base, "draw: constant room");
    }
    if (info.driver_vec4s) {
        cb.vec4s[info.driver_bank] = info.driver_vec4s;
        cb.off[info.driver_bank] = stage_consts(d, driver, info.driver_vec4s * 16, info.driver_vec4s);
        if (!cb.off[info.driver_bank]) return pipe_decline(d->base, "draw: constant room");
    }
    return true;
}

// Relatively read buffers also as VTX buffer resources of 16-byte elements; set 0 PS, 1 VS, 2 GS
void emit_consts(Commands& c, uint32_t set, const ShaderInfo& info, const Cbufs& cb) {
    static constexpr uint32_t kBase[3] = {kResPs + kPsCbufBase, kResVs + kVsCbufBase, kResGs + kGsCbufBase};
    for (uint32_t k = 0; k < isa::kKcacheBanks; ++k)
        if (cb.vec4s[k]) c.const_buffer(set == 0, k, cb.off[k], cb.vec4s[k], set == 2);
    for (const ConstPlace& cp : info.consts)
        if (cp.rel && cp.vec4s) emit_buffer_resource(c, kBase[set] + cp.bank, cb.off[cp.bank], uint64_t{cp.vec4s} * 16, 16);
}

// BLEND_CLAMP "must be zero for uscaled, sscaled and float number types", BLEND_BYPASS set for uint and sint
uint32_t cb_info(const Image& img) {
    uint32_t info = cb_format(img.format) | cb_array_mode(img.mode) | cb_number_type(img.number) | cb_comp_swap(img.swap);
    if (integer_number(img.number)) info |= kCbBlendBypass;
    else if (img.number != kNumFloat) info |= kCbBlendClamp;
    if (blend_float32(img)) info |= 1u << 23;
    return info;
}

void emit_target_prog(Commands& c, const Image& img, uint32_t slot) {
    const uint64_t at = mc(&c.d, img.off);
    const uint32_t r = slot * 4, tiles = img.pitch / 8 * (img.rows / 8);
    c.set(kCbColor0Base + r, static_cast<uint32_t>(at >> 8));
    c.set(kCbColor0Size + r, (img.pitch / 8 - 1) | (tiles - 1) << 10);
    c.set(kCbColor0View + r, img.view);
    emit_cb_info(c, img, slot, cb_info(img));
}

// Dual source blending: colour export 1 is the second source of target 0, CB_COLOR1_INFO that of target 0 and
// CB_TARGET_MASK without target 1 (UNVERIFIED: Mesa r600_state.c:1355, r600_state_common.c:801)
void emit_dual_source(Commands& c, const Image& img) {
    c.set(kCbColor0Info + 4, cb_info(img) | (img.cmask_bytes ? kCbTileFragEnable : 0u));
}

void emit_depth_prog(Commands& c, const Frame& f) {
    if (!f.has_z) return c.set(kDbDepthInfo, 0u);
    const Image& z = f.z.img;
    zs_written(&c.d, z.off, z.bytes());
    c.set(kDbDepthBase, static_cast<uint32_t>(mc(&c.d, z.off) >> 8));
    c.set(kDbDepthSize, (z.pitch / 8 - 1) | (z.pitch * z.rows / 64 - 1) << 10);
    c.set(kDbDepthView, z.view);
    c.set(kDbDepthInfo, db_format(f.z.format) | db_array_mode(z.mode));
    c.base_update(1u);
}

void emit_blend(Commands& c, const P::State& st, const Frame& f, bool multiwrite, bool per_mrt) {
    uint32_t control = (st.blend[0].logic ? rop3(st.blend[0].logic_op) : 0xccu) << 16;
    uint32_t mask = 0;
    for (uint32_t i = 0; i < P::kMaxTargets; ++i) {
        if (!f.color[i].on) continue;
        const P::Blend& b = st.blend[i];
        if (b.enable && !st.blend[0].logic) control |= 1u << (8 + i);
        mask |= (b.color_mask & 15u) << (4 * i);
    }
    if (multiwrite) control |= 2u;
    auto bc = [](const P::Blend& b) {
        return blend_half(b.src_rgb, b.dst_rgb, b.eq_rgb) | blend_half(b.src_a, b.dst_a, b.eq_a) << 16 | 1u << 29;
    };
    if (per_mrt) {
        control |= 1u << 7;
        uint32_t w[8];
        for (uint32_t i = 0; i < 8; ++i) w[i] = bc(st.blend[i]);
        c.set(kCbBlend0Control, w, 8);
    }
    c.set(kCbColorControl, control);
    c.set(kCbBlendControl, bc(st.blend[0]));
    const uint32_t k[4] = {f2u(st.blend_color[0]), f2u(st.blend_color[1]), f2u(st.blend_color[2]), f2u(st.blend_color[3])};
    c.set(kCbBlendRed, k, 4);
    c.set(kCbTargetMask, mask);
}

void emit_ds(Commands& c, const P::State& st, const Frame& f, bool fill, bool r700) {
    uint32_t control = 0;
    if (f.has_z && st.ds.depth_test) {
        control |= 1u << 1 | static_cast<uint32_t>(st.ds.depth_func) << 4;
        if (st.ds.depth_write) control |= 1u << 2;
    }
    if (f.has_z && f.z.stencil && st.ds.stencil) {
        const P::Stencil &a = st.ds.front, &k = fill ? st.ds.back : st.ds.front;
        control |= 1u | (fill ? 1u << 7 : 0u);
        control |= static_cast<uint32_t>(a.func) << 8 | stencil_op(a.fail) << 11 | stencil_op(a.zpass) << 14 |
                   stencil_op(a.zfail) << 17;
        control |= static_cast<uint32_t>(k.func) << 20 | stencil_op(k.fail) << 23 | stencil_op(k.zpass) << 26 |
                   stencil_op(k.zfail) << 29;
        c.set(kDbStencilRefMask, uint32_t{a.ref} | uint32_t{a.mask} << 8 | uint32_t{a.writemask} << 16);
        c.set(kDbStencilRefMaskBf, uint32_t{k.ref} | uint32_t{k.mask} << 8 | uint32_t{k.writemask} << 16);
    }
    c.set(kDbDepthControl, control);
    // occlusion counts: no culling of quads that write nothing (DB_RENDER_OVERRIDE NOOP_CULL_DISABLE)
    c.set(kDbRenderControl, !st.count_samples ? kDbZpassIncrementDisable : r700 ? kDbR700PerfectZpassCounts : 0u);
    c.set(kDbRenderOverride, 2u | 2u << 2 | 2u << 4 | (st.count_samples ? kDbNoopCullDisable : 0u));
}

// Clip space to window: PA_CL_VPORT_*, PA_CL_VTE_CNTL with W itself (VTX_W0_FMT), the guard band within the
// rasterizer's range (UNVERIFIED: 16384 of Mesa r600_viewport.c:194)
// lines: GL clips them to the view volume (GL 4.6 section 13.7), the guard band would rasterise the unclipped
// segment whose snapped ends differ from those of the clipped one
void emit_viewport(Commands& c, const P::State& st, bool view_clip) {
    const P::Viewport& v = st.vp;
    const bool half_z = st.rs.flags & abi::kPipeRsClipHalfZ;
    const float sx = v.w * 0.5f, ox = v.x + sx, sy = v.h * 0.5f, oy = v.y + sy;
    const float sz = half_z ? v.zfar - v.znear : (v.zfar - v.znear) * 0.5f;
    const float oz = half_z ? v.znear : (v.zfar + v.znear) * 0.5f;
    const uint32_t vp[6] = {f2u(sx), f2u(ox), f2u(sy), f2u(oy), f2u(sz), f2u(oz)};
    c.set(kPaClVportXscale0, vp, 6);
    c.set(kPaClVteCntl, 0x3fu | 1u << 10);
    auto band = [](float scale, float offset) {
        constexpr float kRange = 16383.0f;
        const float s = scale < 0 ? -scale : scale, o = offset < 0 ? -offset : offset;
        const float g = s > 0 ? (kRange - o) / s : 1.0f;
        return g > 1.0f ? g : 1.0f;
    };
    const float gv = view_clip ? 1.0f : band(sy, oy), gh = view_clip ? 1.0f : band(sx, ox);
    const uint32_t gb[4] = {f2u(gv), f2u(1.0f), f2u(gh), f2u(1.0f)}; // VERT CLIP/DISC, HORZ
    c.set(kPaClGbVertClipAdj, gb, 4);
    const float zmin = v.znear < v.zfar ? v.znear : v.zfar, zmax = v.znear < v.zfar ? v.zfar : v.znear;
    c.set(kPaScVportZmin0, f2u(zmin));
    c.set(kPaScVportZmax0, f2u(zmax));
}

// What the engine's rectangles and the fixed level take for granted (emit_defaults)
void restore_engine(Commands& c) {
    c.set(kVgtGsMode, 0u);
    c.set(kVgtPrimitiveIdEn, 0u);
    c.set(kVgtReuseOff, 0u);
    c.set(kVgtVtxCntEn, 0u);
    c.set(kPaClVteCntl, 1u << 8 | 1u << 9);
    c.set(kPaClClipCntl, 1u << 16);
    c.set(kPaClVsOutCntl, 0u);
    const uint32_t gb[4] = {f2u(1.0f), f2u(1.0f), f2u(1.0f), f2u(1.0f)};
    c.set(kPaClGbVertClipAdj, gb, 4);
    c.set(kPaScVportZmin0, f2u(0.0f));
    c.set(kPaScVportZmax0, f2u(1.0f));
    c.set(kSpiInterpControl0, 0u);
    c.set(kVgtIndxOffset, 0u);
    c.set(kVgtMaxVtxIndx, 0xffffffu);
    c.set(kVgtMinVtxIndx, 0u);
    c.set(kVgtMultiPrimIbResetEn, 0u);
    c.set(kPaSuPolyOffsetDbFmtCntl, 0u);
    c.set(kPaSuPolyOffsetClamp, 0u);
    c.set(kPaSuLineCntl, 8u);
    c.set(kCbShaderMask, 0xfu);
    for (uint32_t i = 1; i < P::kMaxTargets; ++i) c.set(kCbColor0Info + i * 4, 0u);
    c.set(kCbColorControl, 0xccu << 16);
}

uint32_t pack_12_4(float v) {
    const float f = v * 16.0f;
    return f <= 0 ? 0u : f >= 65535.0f ? 0xffffu : static_cast<uint32_t>(f + 0.5f);
}

// The size of points without sprite rules: an integer of at least 1 (GL 2.1 3.4.1)
float grid_size(float s) { return gpu::fmath::round_even(s < 1.0f ? 1.0f : s > 4095.0f ? 4095.0f : s); }

void emit_raster(Commands& c, const P::State& st, const P::Draw& draw, const Frame& f, const Program& vs, uint8_t grid) {
    const P::Raster& rs = st.rs;
    const abi::PipePrim prim = raster_prim(st, draw.prim);
    const bool tri = filled(prim);
    uint32_t mode = (rs.flags & abi::kPipeRsFrontCcw) ? 0u : 1u << 2;
    if (rs.cull == abi::PipeCull::kFront || rs.cull == abi::PipeCull::kFrontAndBack) mode |= 1u;
    if (rs.cull == abi::PipeCull::kBack || rs.cull == abi::PipeCull::kFrontAndBack) mode |= 2u;
    auto ptype = [](abi::PipePolyMode m) { return m == abi::PipePolyMode::kPoint ? 0u : m == abi::PipePolyMode::kLine ? 1u : 2u; };
    if (tri && (rs.poly_front != abi::PipePolyMode::kFill || rs.poly_back != abi::PipePolyMode::kFill))
        mode |= 1u << 3 | ptype(rs.poly_front) << 5 | ptype(rs.poly_back) << 8;
    auto offset_on = [&](abi::PipePolyMode m) {
        return (m == abi::PipePolyMode::kFill && rs.flags & abi::kPipeRsOffsetFill) ||
               (m == abi::PipePolyMode::kLine && rs.flags & abi::kPipeRsOffsetLine) ||
               (m == abi::PipePolyMode::kPoint && rs.flags & abi::kPipeRsOffsetPoint);
    };
    if (tri) mode |= (offset_on(rs.poly_front) ? 1u << 11 : 0u) | (offset_on(rs.poly_back) ? 1u << 12 : 0u);
    else if (rs.flags & (prim == abi::PipePrim::kPoints ? abi::kPipeRsOffsetPoint : abi::kPipeRsOffsetLine))
        mode |= 1u << 13;
    if (!(rs.flags & abi::kPipeRsFlatFirst)) mode |= 1u << 19; // PROVOKING_VTX_LAST
    if (restarts(st, draw)) mode |= 1u << 21;                 // MULTI_PRIM_IB_ENA
    c.set(kPaSuScModeCntl, mode);
    // Polygon offset of the depth format (UNVERIFIED units: Mesa r600_state.c:253 r600_emit_polygon_offset)
    float units = rs.offset_units;
    uint32_t fmt = 0;
    if (f.has_z && f.z.format == kDepth16) fmt = 0xf0u, units *= 4.0f;            // -16 bits
    else if (f.has_z && (f.z.format == kDepth32Float || f.z.format == kDepthX24_8_32Float)) fmt = 0xe9u | 1u << 8; // -23, float
    else fmt = 0xe8u, units *= 2.0f;                                              // -24 bits
    c.set(kPaSuPolyOffsetDbFmtCntl, fmt);
    c.set(kPaSuPolyOffsetClamp, f2u(rs.offset_clamp));
    const uint32_t po[4] = {f2u(rs.offset_factor * 16.0f), f2u(units), f2u(rs.offset_factor * 16.0f), f2u(units)};
    c.set(kRegPaSuPolyOffsetFrontScale, po, 4);
    // Points: radius in 12.4 (R6xx_3D_Registers PA_SU_POINT_SIZE, MINMAX); lines: half width in 1/16 pixel
    const uint32_t ps = pack_12_4((grid ? grid_size(rs.point_size) : rs.point_size) * 0.5f);
    c.set(kPaSuPointSize, ps | ps << 16);
    c.set(kPaSuPointMinmax, (rs.flags & abi::kPipeRsProgPointSize) ? 0xffffu << 16 : ps | ps << 16);
    c.set(kPaSuLineCntl, pack_12_4(rs.line_width * 0.5f));
    // Clipping against the view volume and the enabled clip distances; depth clamp leaves z unclipped
    uint32_t clip = (rs.flags & abi::kPipeRsClipHalfZ) ? 1u << 19 : 0u;
    if (rs.flags & abi::kPipeRsDepthClamp) clip |= 1u << 26 | 1u << 27;
    c.set(kPaClClipCntl, clip);
    const uint32_t have = (vs.info.clip_vecs >= 1 ? 0xfu : 0u) | (vs.info.clip_vecs >= 2 ? 0xf0u : 0u);
    uint32_t out = rs.clip_mask & have;
    if (vs.info.clip_vecs >= 1) out |= 1u << 22;
    if (vs.info.clip_vecs >= 2) out |= 1u << 23;
    if (vs.info.point_size || vs.info.layer || vs.info.edge_flag) out |= 1u << 21; // the vector is exported either way
    if (vs.info.edge_flag) out |= 1u << 17; // USE_VTX_EDGE_FLAG
    if (vs.info.layer) out |= 1u << 18;                       // USE_VTX_RENDER_TARGET_INDX
    if (vs.info.point_size && (rs.flags & abi::kPipeRsProgPointSize)) out |= 1u << 16;
    c.set(kPaClVsOutCntl, out);
    // Lines and triangles stay within the viewport's pixels as in the software pipe (pixel centres inside)
    int64_t x0 = f.clip.x, y0 = f.clip.y, x1 = int64_t{f.clip.x} + f.clip.w, y1 = int64_t{f.clip.y} + f.clip.h;
    if (prim != abi::PipePrim::kPoints) {
        const P::Viewport& v = st.vp;
        const float ylo = v.h < 0 ? v.y + v.h : v.y, yhi = v.h < 0 ? v.y : v.y + v.h;
        auto edge = [](float e) { return static_cast<int64_t>(__builtin_ceilf(e - 0.5f)); };
        x0 = x0 > edge(v.x) ? x0 : edge(v.x), x1 = x1 < edge(v.x + v.w) ? x1 : edge(v.x + v.w);
        y0 = y0 > edge(ylo) ? y0 : edge(ylo), y1 = y1 < edge(yhi) ? y1 : edge(yhi);
        if (x1 < x0) x1 = x0;
        if (y1 < y0) y1 = y0;
    }
    emit_scissor(c, static_cast<uint32_t>(x0), static_cast<uint32_t>(y0), static_cast<uint32_t>(x1), static_cast<uint32_t>(y1));
}

// SPI: the VS parameters by semantic, the FS inputs in their GPR order
void emit_link(Commands& c, const P::State& st, const Program& vs, const Program& fs) {
    const ShaderInfo &v = vs.info, &p = fs.info;
    const uint32_t nparam = static_cast<uint32_t>(v.params.size());
    c.set(kSpiVsOutConfig, (nparam ? nparam - 1 : 0) << 1);
    uint32_t ids[10] = {};
    for (uint32_t i = 0; i < nparam && i < 40; ++i) ids[i / 4] |= uint32_t{v.params[i]} << (i % 4 * 8);
    c.set(kSpiVsOutId0, ids, 10);
    const bool flat_colors = st.rs.flags & abi::kPipeRsFlatShade;
    bool persp = false, linear = false, flat = false, sprite = false;
    const uint32_t n = static_cast<uint32_t>(p.inputs.size());
    for (uint32_t i = 0; i < n && i < 32; ++i) {
        const PsInput& in = p.inputs[i];
        const bool is_color = in.semantic >= 0x40 && in.semantic < 0x44;
        const bool f = in.flat || (is_color && flat_colors);
        uint32_t w = in.semantic | (in.sprite ? 1u : 0u) << 8; // DEFAULT_VAL 0 0 0 1 for no match
        if (f) w |= 1u << 10, flat = true;
        else if (in.kind == PsSlot::kParam && in.semantic) (in.linear ? linear : persp) = true;
        if (in.linear) w |= 1u << 12;
        if (in.sprite) w |= 1u << 17, sprite = true;
        c.set(kSpiPsInputCntl0 + i * 4, w);
    }
    uint32_t c0 = (n ? n : 1u) | (persp || !linear ? 1u << 28 : 0u) | (linear ? 1u << 29 : 0u);
    if (p.position_gpr >= 0) c0 |= 1u << 8 | static_cast<uint32_t>(p.position_gpr) << 10;
    c.set(kSpiPsInControl0, c0);
    uint32_t c1 = 0;
    if (p.face_gpr >= 0) c1 |= 1u << 8 | 1u << 11 | static_cast<uint32_t>(p.face_gpr) << 12; // channel X, all bits
    c.set(kSpiPsInControl1, c1);
    uint32_t interp = flat ? 1u : 0u;
    if (sprite) { // S, T, 0, 1; T is 1 at the bottom unless the origin is the lower left (SPI_INTERP_CONTROL_0)
        interp |= 1u << 1 | 2u << 2 | 3u << 5 | 0u << 8 | 1u << 11;
        if (st.rs.flags & abi::kPipeRsPointSpriteLowerLeft) interp |= 1u << 14;
    }
    c.set(kSpiInterpControl0, interp);
    // PROVIDE_Z_TO_SPI with POSITION_ENA (UNVERIFIED: Mesa r600_state.c:2607)
    c.set(kSpiInputZ, p.position_gpr >= 0 ? 1u : 0u);
}

void emit_programs(Commands& c, const R600Dev* d, const Program& vs, const Program& fs, uint32_t targets) {
    const uint32_t first = d->family == Family::kR600 ? 1u << 28 : 0u; // UNCACHED_FIRST_INST of the R600
    const uint32_t clamp = 1u << 21;                                     // DX10_CLAMP: NaN clamps to 0
    c.set(kSqPgmStartVs, static_cast<uint32_t>(mc(d, vs.off) >> 8));
    c.set(kSqPgmResourcesVs, vs.gprs | uint32_t{vs.stack} << 8 | clamp | first);
    c.set(kSqPgmStartPs, static_cast<uint32_t>(mc(d, fs.off) >> 8));
    c.set(kSqPgmResourcesPs, fs.gprs | uint32_t{fs.stack} << 8 | clamp | first);
    // EXPORT_MODE "illegal to program this to all zeros": the compiler's masked export then
    const bool zexp = fs.info.depth || fs.info.coverage;
    const uint32_t colors = fs.info.color_exports || zexp ? fs.info.color_exports : 1u;
    c.set(kSqPgmExportsPs, colors << 1 | (zexp ? 1u : 0u));
    uint32_t smask = 0;
    for (uint32_t i = 0; i < P::kMaxTargets; ++i)
        if (targets >> i & 1) smask |= 0xfu << (4 * i);
    c.set(kCbShaderMask, smask);
    // Z_EXPORT_ENABLE, KILL_ENABLE; late Z when the shader decides about depth or coverage
    const bool late = fs.info.depth || fs.info.kills;
    c.set(kDbShaderControl, (fs.info.depth ? 1u : 0u) | (late ? 0u : 1u << 4) | (fs.info.kills ? 1u << 6 : 0u) |
                                (fs.info.coverage ? 1u << 7 : 0u));
}

// The rings for items of these dwords: ESGS for 256 ES items, at least Mesa's 0x1C000 bytes; GSVS for 8 waves of 64
// GS threads, at least 1 MiB (UNVERIFIED sizes: no AMD document; Mesa r600_state_common.c:1948 takes 0x1C000 bytes
// and 64 MiB whatever the items). They grow when an item needs more; the CP gets them with the next GS draw
bool gs_rings(R600Dev* d, uint32_t es_dwords, uint32_t gs_dwords) {
    auto grow = [d](uint64_t& off, uint64_t& bytes, uint64_t need, uint64_t least) {
        need = need < least ? least : (need + 255) & ~uint64_t{255};
        if (bytes >= need) return true;
        uint64_t at;
        if (!d->base.vram_take || !d->base.vram_take(&d->base, need, 256, at)) return false;
        if (bytes) retire_later(d, off, bytes);
        off = at, bytes = need, d->rings_set = false;
        return true;
    };
    return grow(d->esgs_ring, d->esgs_bytes, uint64_t{es_dwords} * 4 * 256, 0x1c000) &&
           grow(d->gsvs_ring, d->gsvs_bytes, uint64_t{gs_dwords} * 4 * 64 * 8, 1u << 20);
}

// "Used when GS ring buffer sizes are changed" (R6xx registers VGT_EVENT_INITIATOR VGT_FLUSH): before and after the
// ring registers, each after the work so far (UNVERIFIED: Mesa r600_state.c:2003)
void emit_rings(Commands& c, const R600Dev* d) {
    auto flush = [&c] {
        wait_3d_idle(c);
        c.packet(kPm4EventWrite, 1);
        c.emit(kEventVgtFlush);
    };
    flush();
    c.set(kSqEsgsRingBase, static_cast<uint32_t>(mc(d, d->esgs_ring) >> 8));
    c.set(kSqEsgsRingSize, static_cast<uint32_t>(d->esgs_bytes >> 8));
    c.set(kSqGsvsRingBase, static_cast<uint32_t>(mc(d, d->gsvs_ring) >> 8));
    c.set(kSqGsvsRingSize, static_cast<uint32_t>(d->gsvs_bytes >> 8));
    flush();
}

// Scenario G: the VS as ES writes the ESGS ring, the GS reads it and writes the GSVS ring, which the copy shader as
// VS reads (R6xx registers VGT_GS_MODE, VGT_GS_OUT_PRIM_TYPE, SQ_*_ITEMSIZE in dwords)
void emit_geometry(Commands& c, const R600Dev* d, const Program& es, const Program& gs, S::GsPrim out, uint32_t es_dwords,
                   uint32_t gs_dwords) {
    if (!d->rings_set) emit_rings(c, d);
    const uint32_t first = d->family == Family::kR600 ? 1u << 28 : 0u, clamp = 1u << 21;
    c.set(kSqPgmStartEs, static_cast<uint32_t>(mc(d, es.off) >> 8));
    c.set(kSqPgmResourcesEs, es.gprs | uint32_t{es.stack} << 8 | clamp | first);
    c.set(kSqPgmStartGs, static_cast<uint32_t>(mc(d, gs.off) >> 8));
    c.set(kSqPgmResourcesGs, gs.gprs | uint32_t{gs.stack} << 8 | clamp | first);
    const uint32_t n = gs.info.gs_max_vertices, cut = n <= 128 ? 3u : n <= 256 ? 2u : n <= 512 ? 1u : 0u;
    c.set(kVgtGsMode, 3u | cut << 3); // GS_SCENARIO_G, CUT_MODE of 128 to 1024 vertices
    c.set(kVgtGsOutPrimType, out == S::GsPrim::kPoints ? 0u : out == S::GsPrim::kLines ? 1u : 2u);
    if (is_r700(d->family)) c.set(kVgtGsMaxVertOut, n);
    c.set(kVgtVtxCntEn, 1u); // UNVERIFIED: Mesa r600_state.c:2742
    c.set(kVgtPrimitiveIdEn, gs.info.gs_prim_id ? 1u : 0u);
    c.set(kSqEsgsRingItemsize, es_dwords);
    c.set(kSqGsvsRingItemsize, gs_dwords);
    c.set(kSqGsVertItemsize, 4 * gs.info.gs_vert_vec4s);
    // ring resources of stride 4, R0 holding dword offsets (UNVERIFIED: Mesa r600_state.c:1755)
    emit_buffer_resource(c, kResGs + kGsRing, mc(d, d->esgs_ring), d->esgs_bytes, 4);
    emit_buffer_resource(c, kResVs + kVsGsvsRing, mc(d, d->gsvs_ring), d->gsvs_bytes, 4);
}

// VGT stream out of the draw, also without buffers for the primitive count (UNVERIFIED registers and packets: linux
// r600d.h:545-566, 1607, 1710; Mesa r600_streamout.c:160); the positions continue from or start at their slots
void emit_so_begin(Commands& c, const P::State& st, const uint64_t* slot) {
    const R600Dev& d = c.d;
    if (st.so.nbuf) emit_so_flush(c);
    c.set(kVgtStrmoutEn, 1u);
    c.set(kVgtStrmoutBufferEn, (1u << st.so.nbuf) - 1u);
    uint32_t bases = 0;
    for (uint32_t b = 0; b < st.so.nbuf; ++b) {
        const P::StreamBuffer& sb = st.so.buf[b];
        const uint64_t at = mc(&d, sb.mem.vram), pos = mc(&d, slot[b]);
        const uint32_t lead = static_cast<uint32_t>(at & 255) / 4; // dwords from the 256-byte aligned base
        const uint32_t r[3] = {lead + static_cast<uint32_t>(sb.mem.size / 4), sb.stride / 4, static_cast<uint32_t>(at >> 8)};
        c.set(kVgtStrmoutBufferSize0 + b * 16, r, 3);
        if (d.family >= Family::kRs780) { // Mesa: RS780 to RV740 lock up without it
            c.packet(kPm4StrmoutBaseUpdate, 2);
            c.emit(b);
            c.emit(r[2]);
        }
        bases |= 1u << (9 + b); // SURFACE_BASE_UPDATE STRMOUT_BASE0-3
        c.packet(kPm4StrmoutBufferUpdate, 5);
        if (st.so.append) { // OFFSET_FROM_MEM
            c.emit(b << 8 | 2u << 1);
            c.emit(0u), c.emit(0u);
            c.emit(static_cast<uint32_t>(pos)), c.emit(static_cast<uint32_t>(pos >> 32) & 0xff);
        } else { // OFFSET_FROM_PACKET in dwords
            c.emit(b << 8);
            c.emit(0u), c.emit(0u);
            c.emit(lead), c.emit(0u);
        }
    }
    if (bases) c.base_update(bases);
}

// The filled sizes to the slots, the written vertices out of the SMX
void emit_so_end(Commands& c, const P::State& st, const uint64_t* slot) {
    if (st.so.nbuf) emit_so_flush(c);
    for (uint32_t b = 0; b < st.so.nbuf; ++b) {
        const uint64_t pos = mc(&c.d, slot[b]);
        c.packet(kPm4StrmoutBufferUpdate, 5);
        c.emit(b << 8 | 3u << 1 | 1u); // OFFSET_NONE, STORE_BUFFER_FILLED_SIZE
        c.emit(static_cast<uint32_t>(pos)), c.emit(static_cast<uint32_t>(pos >> 32) & 0xff);
        c.emit(0u), c.emit(0u);
        c.set(kVgtStrmoutBufferSize0 + b * 16, 0u);
    }
    c.set(kVgtStrmoutBufferEn, 0u);
    c.set(kVgtStrmoutEn, 0u);
    // UNVERIFIED: SMX_ACTION with the stream-out bases (Mesa r600_hw_context.c:201; R6xx there CACHE_FLUSH_AND_INV)
    for (uint32_t b = 0; b < st.so.nbuf; ++b)
        c.sync(kCoherSmxAction | kCoherSo0DestBase << b, st.so.buf[b].mem.vram, st.so.buf[b].mem.size);
}

// 8-bit indices are not a VGT_INDEX_TYPE: widened into the vertex area
uint64_t widen_indices(R600Dev* d, const P::State& st, const P::Draw& draw) {
    const uint64_t src = st.ib.mem.vram + draw.first;
    if (src + draw.count > d->base.vram_bytes || draw.first + uint64_t{draw.count} > st.ib.mem.size) return 0;
    volatile uint8_t* cpu;
    const uint64_t at = vertices(d, draw.count * 2u, cpu);
    if (!at) return 0;
    auto* dst = reinterpret_cast<volatile uint16_t*>(cpu);
    const bool cuts = restarts(st, draw);
    for (uint32_t i = 0; i < draw.count; ++i) {
        uint32_t v = d->vram[src + i];
        if (cuts && v == st.ib.restart_index) v = 0xffff;
        dst[i] = abi::cpu_to_le16(static_cast<uint16_t>(v));
    }
    return at;
}

// Draws converted to index lists (list: their primitive type). With a GS: line loops, strips and fans with the first
// vertex provoking, and triangle strips with adjacency, whose order the VGT has undocumented (Mesa rotates odd
// triangles of the latter and gives up with restarts, r600_state_common.c:2925). Without a GS: adjacency primitives
// as their main vertices, since the VGT takes them only with a GS (scenario G)
bool listed(const P::State& st, const P::Draw& draw, abi::PipePrim& list) {
    using Pr = abi::PipePrim;
    if (!st.gs) {
        if (draw.prim == Pr::kLinesAdj || draw.prim == Pr::kLineStripAdj) return list = Pr::kLines, true;
        if (draw.prim == Pr::kTrianglesAdj || draw.prim == Pr::kTriangleStripAdj) return list = Pr::kTriangles, true;
        return false;
    }
    if (draw.prim == Pr::kLineLoop) return list = Pr::kLines, true;
    if (draw.prim == Pr::kTriangleStripAdj) return list = Pr::kTrianglesAdj, true;
    if ((st.rs.flags & abi::kPipeRsFlatFirst) && (draw.prim == Pr::kTriangleStrip || draw.prim == Pr::kTriangleFan))
        return list = Pr::kTriangles, true;
    return false;
}

// Indices [first, first + count) of a draw packet
struct Run {
    uint32_t first = 0, count = 0;
};

struct IndexList {
    volatile uint8_t* at = nullptr; // null: only counted
    uint32_t n = 0;
    gpu::Vec<Run>* runs = nullptr; // with at: the list's runs between restarts
    bool oom = false;
    void put(uint32_t v) {
        if (at) reinterpret_cast<volatile uint32_t*>(at)[n] = abi::cpu_to_le32(v);
        ++n;
    }
};

// The primitives of a listed() draw as a 32-bit index list, in the order the software pipe gives its GS or
// rasterizer; restarts end primitives, and primitive ids count on as the VGT counts them across restarts
void make_list(const R600Dev* d, const P::State& st, const P::Draw& draw, IndexList& o) {
    using Pr = abi::PipePrim;
    const uint32_t ib = draw.indexed ? st.ib.index_bytes : 0u;
    const bool cuts = restarts(st, draw), gs = st.gs, first = st.rs.flags & abi::kPipeRsFlatFirst;
    auto src = [&](uint32_t i) {
        if (!ib) return i;
        const uint64_t at = st.ib.mem.vram + uint64_t{draw.first + i} * ib;
        uint32_t v = 0;
        for (uint32_t k = ib; k--;) v = v << 8 | d->vram[at + k];
        return v;
    };
    // one run of n vertices from r0, between restarts
    auto run = [&](uint32_t r0, uint32_t n) {
        auto v = [&](uint32_t k) { return src(r0 + k); };
        switch (draw.prim) {
        case Pr::kLineLoop:
            for (uint32_t k = 1; k < n; ++k) o.put(v(k - 1)), o.put(v(k));
            if (n >= 2) o.put(v(n - 1)), o.put(v(0));
            break;
        case Pr::kTriangleStrip:
            for (uint32_t t = 0; t + 2 < n; ++t) o.put(v(t)), o.put(v(t + 1 + (t & 1))), o.put(v(t + 2 - (t & 1)));
            break;
        case Pr::kTriangleFan:
            for (uint32_t t = 1; t + 1 < n; ++t) o.put(v(t)), o.put(v(t + 1)), o.put(v(0));
            break;
        case Pr::kLinesAdj:
            for (uint32_t k = 0; k + 4 <= n; k += 4) o.put(v(k + 1)), o.put(v(k + 2));
            break;
        case Pr::kLineStripAdj:
            for (uint32_t k = 1; k + 2 < n; ++k) o.put(v(k)), o.put(v(k + 1));
            break;
        case Pr::kTrianglesAdj:
            for (uint32_t k = 0; k + 6 <= n; k += 6) o.put(v(k)), o.put(v(k + 2)), o.put(v(k + 4));
            break;
        case Pr::kTriangleStripAdj: {
            // triangle t of GL 3.2 table 2.4, counted from 0 (vertices from 0: the table's minus 1)
            const uint32_t tris = n >= 6 ? n / 2 - 2 : 0;
            for (uint32_t t = 0; t < tris; ++t) {
                const uint32_t b = 2 * t, before = t ? b - 2 : 1, after = t + 1 == tris ? b + 5 : b + 6;
                uint32_t s[6] = {b, before, b + 2, after, b + 4, b + 3};
                if (t & 1) s[0] = b + 2, s[2] = b, s[3] = b + 3, s[5] = after;
                if (gs) {
                    for (uint32_t k : s) o.put(v(k));
                } else {
                    const bool rot = (t & 1) && first;
                    o.put(v(s[rot ? 2 : 0])), o.put(v(s[rot ? 4 : 2])), o.put(v(s[rot ? 0 : 4]));
                }
            }
            break;
        }
        default: break;
        }
    };
    auto one = [&](uint32_t r0, uint32_t n) {
        const uint32_t at = o.n;
        run(r0, n);
        if (o.runs && o.at && !o.runs->push({at, o.n - at})) o.oom = true;
    };
    uint32_t r0 = 0;
    for (uint32_t i = 0; i < draw.count; ++i)
        if (cuts && src(i) == st.ib.restart_index) one(r0, i - r0), r0 = i + 1;
    one(r0, draw.count - r0);
}

// The runs of an indexed draw between its restart indices, a packet each (CPU reads of the indices, as make_list)
bool restart_runs(const R600Dev* d, const P::State& st, const P::Draw& draw, gpu::Vec<Run>& runs) {
    const uint32_t ib = st.ib.index_bytes;
    uint32_t r0 = 0;
    for (uint32_t i = 0; i < draw.count; ++i) {
        const uint64_t at = st.ib.mem.vram + uint64_t{draw.first + i} * ib;
        uint32_t v = 0;
        for (uint32_t k = ib; k--;) v = v << 8 | d->vram[at + k];
        if (v != st.ib.restart_index) continue;
        if (!runs.push({r0, i - r0})) return false;
        r0 = i + 1;
    }
    return runs.push({r0, draw.count - r0});
}

// Edge flags mark the boundary edges of separate triangles, quads and polygons drawn as lines or points (GL 4.6
// compatibility 10.1.17); strips and fans ignore them, as do geometry shader outputs
bool edge_flags(const P::State& st, const P::Draw& draw) {
    using Pr = abi::PipePrim;
    const bool unfilled = st.rs.poly_front != abi::PipePolyMode::kFill || st.rs.poly_back != abi::PipePolyMode::kFill;
    return st.edge.on && unfilled && (draw.prim == Pr::kTriangles || draw.prim == Pr::kQuads || draw.prim == Pr::kPolygon);
}

// Line stipple restarts with each primitive (GL 4.6 compatibility 14.5.2.1); PA_SC_LINE_STIPPLE resets per line or
// per packet, so restarted strips and instances get packets of their own
bool stipple_lines(const P::State& st, const P::Draw& draw) {
    const abi::PipePrim rp = raster_prim(st, draw.prim);
    return (st.rs.flags & abi::kPipeRsLineStipple) && !filled(rp) && rp != abi::PipePrim::kPoints;
}

// The line_gs() variant of geometry module m (a user's or line_pass_gs()) that owner keeps
// adj: line_pass_gs() of lines with adjacency
Shader* line_strips(R600Dev* d, Shader* owner, const S::Module& m, const P::State& st, bool quad, uint64_t flat, bool adj,
                    const char*& why) {
    const uint8_t key = static_cast<uint8_t>((st.rs.flags & abi::kPipeRsClipHalfZ ? 1u : 0u) | (st.rs.flags & abi::kPipeRsDepthClamp ? 0u : 2u) |
                                             (quad ? 4u : 0u) | (quad && (st.rs.flags & abi::kPipeRsFlatFirst) ? 8u : 0u) |
                                             (adj ? 16u : 0u));
    for (Shader* l : owner->lines)
        if (l->line_key == key && l->line_flat == flat) return l;
    gpu::core::util::LineGs o;
    o.halfz = key & 1, o.zclip = key & 2, o.subpixel_bits = 8; // QUANT_MODE 1/256
    o.quad = quad, o.zclamped = quad, o.flat = flat, o.first = key & 8; // quads are drawn with depth clamp
    for (const S::ConstBuf& cb : m.cbufs)
        if (cb.binding >= o.binding) o.binding = static_cast<uint16_t>(cb.binding + 1);
    Shader* l = usr::make<Shader>();
    if (!l) return why = "out of memory", nullptr;
    l->stage = S::Stage::kGeometry, l->line = true, l->line_key = key, l->line_flat = flat, l->line_binding = o.binding;
    Program* p = nullptr;
    if (o.binding >= P::kMaxCbufs || !gpu::core::util::line_gs(m, o, l->ir)) {
        why = "line geometry shader";
    } else {
        CompileOptions co;
        gs_options(co);
        p = build(d, l->ir, co, why);
    }
    if (p && (why = gs_supported(d, p->info))) free_program(d, p), p = nullptr;
    if (p && (!gs_ring_inputs(l->ir, l->ring) || !copy_module(l->ir, l->copy) || !l->variants.push(p)))
        why = "out of memory", free_program(d, p), p = nullptr;
    if (!p || !owner->lines.push(l)) {
        for (Program* q : l->variants) free_program(d, q);
        usr::destroy(l);
        return why = why ? why : "out of memory", nullptr;
    }
    return l;
}

// Smooth lines as GL draws them (GL 2.1 section 3.4.2): not with multisampling (GL 4.6 section 14.5.4) nor on
// integer targets, as line_aa_draw()
bool smooth_lines(const P::State& st, const P::Draw& draw) {
    const abi::PipePrim rp = raster_prim(st, draw.prim);
    if (!(st.rs.flags & abi::kPipeRsLineSmooth) || (st.rs.flags & abi::kPipeRsDiscard) || filled(rp) || rp == abi::PipePrim::kPoints)
        return false;
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (st.color[i].valid() && P::fmt_is_integer(st.color[i].fmt)) return false;
    return !(st.rs.flags & abi::kPipeRsMultisample) || P::target_samples(st) <= 1;
}

// Lines the PA does not draw as GL asks become line_gs() segments (line_draw): 2 smooth lines, 1 stippled
// geometry shader strips, whose counter PA_SC_LINE_STIPPLE AUTO_RESET_CNTL cannot restart per strip
uint32_t line_route(const P::State& st, const P::Draw& draw) {
    if (smooth_lines(st, draw)) return 2;
    return st.gs && stipple_lines(st, draw) && !(st.rs.flags & abi::kPipeRsDiscard) ? 1 : 0;
}

bool state_supported(const FbDev* self, const P::State& st, const P::Draw& draw) {
    using Pr = abi::PipePrim;
    if (smooth_lines(st, draw)) {
        // the VGT hands a geometry shader one segment at a time: the count across a strip needs line_vs pulls
        if (!st.gs && (st.rs.flags & abi::kPipeRsLineStipple) && draw.prim != Pr::kLines && draw.prim != Pr::kLinesAdj)
            return pipe_decline(*self, "draw: stippled smooth line strips need line_vs pulls");
    }
    if ((st.rs.flags & abi::kPipeRsLineSmooth) && filled(raster_prim(st, draw.prim)) &&
        (st.rs.poly_front == abi::PipePolyMode::kLine || st.rs.poly_back == abi::PipePolyMode::kLine))
        return pipe_decline(*self, "draw: smooth polygon edges");
    if (!vgt_prim(draw.prim)) return pipe_decline(*self, "draw: primitive type", static_cast<uint32_t>(draw.prim));
    if (!st.vs || !st.fs || !st.vs_ir || !st.fs_ir) return pipe_decline(*self, "draw: shaders");
    if (st.tcs || st.tes) return pipe_decline(*self, "draw: tessellation");
    // which primitives the VGT counts and writes of quads and polygons is undocumented
    if (st.gs) {
        if (!st.gs_ir) return pipe_decline(*self, "draw: shaders");
        const S::GsPrim in = st.gs_ir->gs_in;
        const bool ok = draw.prim == Pr::kPoints ? in == S::GsPrim::kPoints
                        : draw.prim == Pr::kLines || draw.prim == Pr::kLineStrip || draw.prim == Pr::kLineLoop ? in == S::GsPrim::kLines
                        : draw.prim == Pr::kTriangles || draw.prim == Pr::kTriangleStrip || draw.prim == Pr::kTriangleFan
                            ? in == S::GsPrim::kTriangles
                        : draw.prim == Pr::kLinesAdj || draw.prim == Pr::kLineStripAdj ? in == S::GsPrim::kLinesAdj
                        : draw.prim == Pr::kTrianglesAdj || draw.prim == Pr::kTriangleStripAdj ? in == S::GsPrim::kTrianglesAdj
                                                                                                 : false;
        if (!ok) return pipe_decline(*self, "draw: primitive type with a geometry shader", static_cast<uint32_t>(draw.prim));
    }
    if ((st.so.nbuf || st.count_prims) && (draw.prim == Pr::kQuads || draw.prim == Pr::kQuadStrip || draw.prim == Pr::kPolygon))
        return pipe_decline(*self, "draw: stream output or primitive count of quads or polygons");
    for (uint32_t i = 0; i < st.so.ndecl; ++i)
        if (st.so.decl[i].stream || st.so.decl[i].buffer >= st.so.nbuf) return pipe_decline(*self, "draw: vertex stream");
    if (st.views > 1) return pipe_decline(*self, "draw: viewport arrays");
    const abi::PipePrim rp = raster_prim(st, draw.prim);
    if ((st.rs.flags & abi::kPipeRsPointSmooth) && filled(rp) && !both_faces(st, abi::PipePolyMode::kPoint) &&
        (st.rs.poly_front == abi::PipePolyMode::kPoint || st.rs.poly_back == abi::PipePolyMode::kPoint))
        return pipe_decline(*self, "draw: smooth points of polygons with other faces");
    if ((st.rs.flags & abi::kPipeRsPolyStipple) && filled(rp) && !both_faces(st, abi::PipePolyMode::kFill) &&
        (st.rs.poly_front == abi::PipePolyMode::kFill || st.rs.poly_back == abi::PipePolyMode::kFill))
        return pipe_decline(*self, "draw: polygon stipple with line or point faces");
    if (st.ds.bounds) return pipe_decline(*self, "draw: depth bounds");
    // one target with dual source factors (MAX_DUAL_SOURCE_DRAW_BUFFERS), libGL refuses others
    for (uint32_t i = 1; i < P::kMaxTargets; ++i)
        if ((st.blend[0].dual_source() && i < st.ncolor && st.color[i].valid()) || (i < st.ncolor && st.blend[i].dual_source()))
            return pipe_decline(*self, "draw: dual source blending with more than one target");
    if (draw.indexed && st.ib.index_bytes != 1 && st.ib.index_bytes != 2 && st.ib.index_bytes != 4)
        return pipe_decline(*self, "draw: index size");
    return true;
}

bool prog_draw_supported(FbDev* self, const P::State& st, const P::Draw& draw) {
    if (!state_supported(self, st, draw)) return false;
    Frame f;
    return prepare_frame(dev_of(self), st, f);
}

// The 32 x 32 R8 texture of a stipple pattern, nearest and repeated, written once
bool stipple_binding(R600Dev* d, const uint32_t (&pattern)[32], P::TexBinding& b) {
    b = P::TexBinding{};
    P::Texture& t = b.tex;
    t.fmt = PipeFmt::kR8Unorm, t.target = abi::PipeTexTarget::k2D, t.width = t.height = 32, t.driver_layout = true;
    b.samp.min = b.samp.mag = abi::PipeFilter::kNearest, b.samp.mip = abi::PipeMipFilter::kNone;
    b.samp.wrap[0] = b.samp.wrap[1] = abi::PipeWrap::kRepeat;
    t.mem.size = prog_tex_size(&d->base, t);
    for (const R600Dev::StippleTex& s : d->stipple_tex)
        if (!__builtin_memcmp(s.rows, pattern, sizeof(s.rows))) return t.mem.vram = s.off, true;
    R600Dev::StippleTex s;
    __builtin_memcpy(s.rows, pattern, sizeof(s.rows));
    const uint64_t align = d->base.pipe_tex_align ? d->base.pipe_tex_align(&d->base, t) : 4096;
    if (!t.mem.size || !d->base.vram_take || !d->base.vram_take(&d->base, t.mem.size, align ? align : 4096, s.off)) return false;
    t.mem.vram = s.off;
    uint8_t texels[32 * 32];
    gpu::core::util::stipple_texels(pattern, texels);
    if (!d->base.pipe_tex_write(&d->base, t, 0, 0, 0, 0, 32, 32, texels) || !d->stipple_tex.push(s)) {
        retire_later(d, s.off, t.mem.size);
        return false;
    }
    return true;
}

// The row transform of kFragCoord: the height of the first target, else of the depth buffer
P::CoordRows frag_rows(const P::State& st, const Frame& f) {
    uint32_t h = f.clip.y + f.clip.h;
    bool target = false;
    for (uint32_t i = 0; i < P::kMaxTargets; ++i)
        if (f.color[i].on) h = f.color[i].img.height, target = true;
    if (!target && f.has_z) h = f.z.img.height;
    return P::coord_rows(st.rs.flags, st.rs.coord_row, h);
}

bool prog_draw(FbDev* self, P::State& st, const P::Draw& draw);

// The draw of line_route() lines: the geometry shader's line_gs() variant (or that of line_pass_gs() for the vertex
// shader alone) makes each segment a strip or quad of its own, line_fs() stipples and covers it
bool line_draw(FbDev* self, const P::State& st, const P::Draw& draw, bool quad) {
    namespace U = gpu::core::util;
    R600Dev* d = dev_of(self);
    const char* why = nullptr;
    S::Module pass;
    const bool adj = !st.gs && (draw.prim == abi::PipePrim::kLinesAdj || draw.prim == abi::PipePrim::kLineStripAdj);
    if (!st.gs && !U::line_pass_gs(st.vs_ir->outputs, reads_prim_id(*st.fs_ir), pass, adj))
        return pipe_decline(*self, "draw: line geometry shader");
    const S::Module& m = st.gs ? *st.gs_ir : pass;
    const uint64_t flat = quad ? U::line_aa_flat(m.outputs, st.fs_ir->inputs, st.rs.flags) : 0;
    Shader* l = line_strips(d, reinterpret_cast<Shader*>(st.gs ? st.gs : st.vs), m, st, quad, flat, adj, why);
    if (!l) return pipe_decline(*self, why);
    uint16_t fb = 0; // line_fs()'s binding, the first free one
    for (const S::ConstBuf& cb : st.fs_ir->cbufs)
        if (cb.binding >= fb) fb = static_cast<uint16_t>(cb.binding + 1);
    if (fb >= P::kMaxCbufs) return pipe_decline(*self, "draw: line fragment shader constants");
    Frame f;
    if (!prepare_frame(d, st, f)) return false;
    // window positions as FragCoord gives them; without stipple all pattern bits
    const P::CoordRows rows = frag_rows(st, f);
    const bool stipple = st.rs.flags & abi::kPipeRsLineStipple;
    const float width = st.rs.line_width < 1.0f ? 1.0f : st.rs.line_width;
    uint32_t lvs[4 * U::kLineVsVec4s], lfs[4 * U::kLineFsVec4s];
    U::line_vs_params(st.vp, width, lvs);
    U::line_fs_params(stipple ? st.rs.line_factor : 1u, stipple ? st.rs.line_pattern : 0xffffu, width, lfs);
    const float sy = __builtin_bit_cast(float, lvs[1]), cy = __builtin_bit_cast(float, lvs[3]);
    lvs[1] = f2u(rows.scale * sy), lvs[3] = f2u(rows.scale * cy + rows.offset), lvs[5] = f2u(1.0f / (rows.scale * sy));
    P::State as = st;
    as.gs = reinterpret_cast<P::Shader*>(l), as.gs_ir = &l->ir;
    as.cb[P::kStageGs][l->line_binding] = {reinterpret_cast<const uint8_t*>(lvs), {}, sizeof(lvs)};
    as.cb[P::kStageFs][fb] = {reinterpret_cast<const uint8_t*>(lfs), {}, sizeof(lfs)};
    if (quad) U::line_aa_raster(as.rs), as.rs.flags |= abi::kPipeRsDepthClamp;
    else as.rs.flags &= ~abi::kPipeRsLineStipple;
    return prog_draw(self, as, draw);
}

bool prog_draw(FbDev* self, P::State& st, const P::Draw& draw) {
    R600Dev* d = dev_of(self);
    if (!d->ready) return false;
    if (!draw.supported && !state_supported(self, st, draw)) return false;
    if (const uint32_t route = line_route(st, draw)) {
        if (!st.so.nbuf && !st.count_prims) return line_draw(self, st, draw, route == 2);
        // stream output and primitive counts of the draw as it is, rasterizer discard on; then the lines without them
        P::State as = st;
        as.rs.flags |= abi::kPipeRsDiscard;
        if (!prog_draw(self, as, draw)) return false;
        as.rs.flags = st.rs.flags, as.so.nbuf = 0, as.count_prims = false;
        return line_draw(self, as, draw, route == 2);
    }
    retire(d);
    struct Mark { // the vertex area keeps what this draw stages
        R600Dev* d;
        ~Mark() { d->vertex_mark = ~0u; }
    } mark{d};
    d->vertex_mark = d->vertex_at;
    Frame f;
    if (!prepare_frame(d, st, f)) return false;
    const bool so = st.so.nbuf != 0, prims = so || st.count_prims;
    // primitives are counted and written before the scissor: an empty one kills them in the SX
    const bool kill = (st.rs.flags & abi::kPipeRsDiscard) || !f.clip.w || !f.clip.h;
    if ((kill && !prims) || !draw.count || !draw.instances) return true;
    Shader *vsh = reinterpret_cast<Shader*>(st.vs), *fsh = reinterpret_cast<Shader*>(st.fs);
    VsAttr layout[P::kMaxAttribs];
    if (!vertex_layout(d, st, *st.vs_ir, layout)) return false;
    gpu::Vec<StreamOut> decls;
    uint64_t so_slot[abi::kPipeMaxStreamBuffers] = {};
    if (so) {
        if (!decls.resize(st.so.ndecl)) return false;
        for (uint32_t i = 0; i < st.so.ndecl; ++i) {
            const P::StreamDecl& sd = st.so.decl[i];
            decls[i] = {sd.sem, sd.index, sd.first, sd.count, sd.buffer, static_cast<uint16_t>(sd.offset / 4)};
        }
        for (uint32_t b = 0; b < st.so.nbuf; ++b) {
            const P::StreamBuffer& sb = st.so.buf[b];
            if (!sb.mem.size || sb.mem.vram + sb.mem.size > d->base.vram_bytes || (sb.mem.vram | sb.mem.size | sb.stride) & 3 ||
                !sb.stride || sb.stride > 2047 * 4)
                return pipe_decline(*self, "draw: stream buffer", b);
        }
    }
    const char* why = nullptr;
    const uint32_t ns = P::target_samples(st);
    // vs on the VS sets (the VS, or as ES before the GS gp), out the VS of the PA (the VS, or the GS's copy shader)
    Shader* gsh = reinterpret_cast<Shader*>(st.gs);
    if (gsh && !st.gs_ir) return pipe_decline(*self, "draw: geometry shader without its module");
    const uint32_t lk = gsh && gsh->line ? kFsLine | (gsh->line_key & 4 ? kFsLineQuad : 0u) : 0u;
    const uint32_t key = ((st.rs.flags & abi::kPipeRsTwoSide) ? kFsTwoSide : 0u) | (ns > 1 && st.ms.alpha_to_one ? kFsAlphaOne : 0u) |
                         (ns > 1 && st.ms.alpha_to_one && st.ms.alpha_to_coverage ? kFsAlphaCoverage : 0u) | lk |
                         (smooth_points(st, draw) ? kFsPointAa : 0u) | (poly_stipple(st, draw) ? kFsPolyStipple : 0u);
    const uint8_t grid = point_grid(st, draw, gsh ? *st.gs_ir : *st.vs_ir);
    const bool per_instance = !gsh && draw.instances > 1 && stipple_lines(st, draw);
    const bool edges = !gsh && edge_flags(st, draw);
    if (edges && (st.edge.mem.vram + st.edge.mem.size > d->base.vram_bytes || st.edge.stride > 0x7ff || !st.edge.mem.size))
        return pipe_decline(*self, "draw: edge flag buffer");
    Program *vs = nullptr, *gp = nullptr, *out = nullptr;
    if (gsh) {
        vs = es_program(d, vsh, *st.vs_ir, layout, gsh->ring, why);
        gp = gsh->variants[0];
        bool layered = false; // without gl_Layer every primitive goes to the first layer
        for (const S::Io& io : st.gs_ir->outputs) layered |= io.sem == S::Sem::kLayer;
        if (!layered) f.passes = 1;
        out = vs ? copy_program(d, gsh, decls, grid, f.passes > 1, why) : nullptr;
    } else {
        f.passes = 1;
        vs = out = vs_program(d, vsh, *st.vs_ir, layout, decls, reads_prim_id(*st.fs_ir), grid, per_instance, edges, why);
    }
    Program* fs = out ? fs_program(d, fsh, *st.fs_ir, key, why) : nullptr;
    if (!out || !fs) return pipe_decline(*self, why ? why : "draw: shader");
    const uint32_t need_gprs[4] = {fs->gprs, out->gprs, gp ? gp->gprs : 0u, gp ? vs->gprs : 0u};
    const uint32_t need_stack[4] = {fs->stack, out->stack, gp ? gp->stack : 0u, gp ? vs->stack : 0u};
    SqSplit split;
    if (!sq_split(d, need_gprs, need_stack, split)) return pipe_decline(*self, "draw: registers or stack of the programs");
    Unit vu[kProgUnits], fu[kProgUnits], gu[kProgUnits];
    uint32_t cube = 0;
    gpu::Vec<uint32_t> vdrv, fdrv, gdrv; // little-endian words of the driver constants
    if (!vdrv.resize(vs->info.driver_vec4s * 4) || !fdrv.resize(fs->info.driver_vec4s * 4) ||
        !gdrv.resize(gp ? gp->info.driver_vec4s * 4 : 0))
        return pipe_decline(*self, "draw: memory");
    // the stipple texture at the unit poly_stipple_fs() chose
    P::TexBinding ftex[kProgUnits];
    const P::TexBinding* ft = st.tex[1];
    if (fs->key & kFsPolyStipple) {
        for (uint32_t i = 0; i < kProgUnits; ++i) ftex[i] = st.tex[1][i];
        if (!stipple_binding(d, st.rs.poly_stipple, ftex[fs->stipple_unit])) return pipe_decline(*self, "draw: polygon stipple texture");
        ft = ftex;
    }
    if (!prepare_units(d, st.tex[0], vs->info, vu, cube, vdrv.data()) || !prepare_units(d, ft, fs->info, fu, cube, fdrv.data()) ||
        (gp && !prepare_units(d, st.tex[P::kStageGs], gp->info, gu, cube, gdrv.data())))
        return false;
    if (cube == 3) { // one TA_CNTL_AUX for the draw: the cube maps asking for seamless filtering are filtered per face
        Unit* const stages[] = {vu, fu, gu};
        for (Unit* u : stages)
            for (uint32_t i = 0; i < kProgUnits; ++i)
                if (u[i].seamless) u[i].samp[0] |= 2u | 2u << 3 | 2u << 6; // CLAMP_LAST_TEXEL: GL's CLAMP_TO_EDGE
        cube = 1;
    }

    // Vertex buffers in place, moved by the base instance for per-instance data
    struct Vb {
        uint64_t at = 0, bytes = 0;
        uint32_t stride = 0;
        bool on = false;
    } vb[P::kMaxVertexBuffers];
    bool defaults = false;
    for (uint32_t i = 0; i < P::kMaxAttribs; ++i) {
        const VsAttr& a = layout[i];
        if (!a.used) continue;
        if (a.resource == kResDefaults) {
            defaults = true;
            continue;
        }
        const P::VertexBuffer& b = st.vb[a.resource];
        Vb& v = vb[a.resource];
        if (v.on) continue;
        uint64_t skip = b.divisor ? uint64_t{draw.base_instance} * b.stride : 0;
        if (!b.mem.size || b.mem.vram + b.mem.size > d->base.vram_bytes || skip >= b.mem.size || b.stride > 0x7ff)
            return pipe_decline(*self, "draw: vertex buffer", a.resource);
        v = {mc(d, b.mem.vram + skip), b.mem.size - skip, b.stride, true};
    }
    uint64_t points_at = 0;
    if (grid) { // the viewport as emit_viewport has it (PointRow)
        volatile uint8_t* cpu;
        points_at = vertices(d, kPointRows * 16, cpu);
        if (!points_at) return pipe_decline(*self, "draw: vertex room");
        const P::Viewport& v = st.vp;
        const float sx = v.w * 0.5f, sy = v.h * 0.5f;
        const float row[kPointRows * 4] = {sx, sy, v.x + sx, v.y + sy, sx ? 1.0f / sx : 0.0f, sy ? 1.0f / sy : 0.0f,
                                           (st.rs.flags & abi::kPipeRsWindowLowerLeft) ? -1.0f : 1.0f,
                                           grid_size(st.rs.point_size)};
        auto* w = reinterpret_cast<volatile uint32_t*>(cpu);
        for (uint32_t i = 0; i < kPointRows * 4; ++i) w[i] = abi::cpu_to_le32(f2u(row[i]));
    }
    uint64_t defaults_at = 0;
    if (defaults) {
        volatile uint8_t* cpu;
        defaults_at = vertices(d, P::kMaxAttribs * 16, cpu);
        if (!defaults_at) return pipe_decline(*self, "draw: vertex room");
        auto* w = reinterpret_cast<volatile uint32_t*>(cpu);
        for (uint32_t i = 0; i < P::kMaxAttribs; ++i)
            for (uint32_t c = 0; c < 4; ++c) w[i * 4 + c] = abi::cpu_to_le32(st.attrib_value[i][c]);
    }
    // a list in VRAM of its own goes when the draw is done or declined, after the commands (declared later)
    struct Own {
        R600Dev* d;
        uint64_t off = 0, bytes = 0;
        ~Own() { if (bytes) retire_later(d, off, bytes); }
    } own{d};
    uint64_t ib = 0;
    uint32_t index_bytes = 0, count = draw.count;
    abi::PipePrim prim = draw.prim;
    const bool listed_ = listed(st, draw, prim);
    const bool per_run = stipple_lines(st, draw) && restarts(st, draw) && draw.prim != abi::PipePrim::kLines &&
                       draw.prim != abi::PipePrim::kLinesAdj;
    gpu::Vec<Run> runs;
    if (listed_) {
        if (draw.indexed && (uint64_t{draw.first} + draw.count) * st.ib.index_bytes > st.ib.mem.size)
            return pipe_decline(*self, "draw: index buffer");
        IndexList l;
        make_list(d, st, draw, l);
        if (!l.n) return true;
        // short lists in the vertex area, long ones in VRAM of their own until the draw is done
        const uint64_t bytes = uint64_t{l.n} * 4;
        if (bytes <= kVertexBytes / 4) {
            ib = vertices(d, static_cast<uint32_t>(bytes), l.at);
        } else if (d->base.vram_take && d->base.vram_take(&d->base, (bytes + 4095) & ~uint64_t{4095}, 256, own.off)) {
            own.bytes = (bytes + 4095) & ~uint64_t{4095}, ib = mc(d, own.off), l.at = d->vram + own.off;
        }
        if (!ib) return pipe_decline(*self, "draw: index list room");
        count = l.n, l.n = 0, index_bytes = 4;
        l.runs = per_run ? &runs : nullptr;
        make_list(d, st, draw, l);
        if (l.oom) return pipe_decline(*self, "draw: memory");
    } else if (draw.indexed) {
        index_bytes = st.ib.index_bytes;
        if (index_bytes == 1) {
            ib = widen_indices(d, st, draw), index_bytes = 2;
            if (!ib) return pipe_decline(*self, "draw: indices");
        } else {
            const uint64_t off = st.ib.mem.vram + uint64_t{draw.first} * index_bytes;
            if (off & 1 || uint64_t{draw.first + draw.count} * index_bytes > st.ib.mem.size ||
                st.ib.mem.vram + st.ib.mem.size > d->base.vram_bytes)
                return pipe_decline(*self, "draw: index buffer");
            ib = mc(d, off);
        }
    }

    if (per_run && !listed_ && !restart_runs(d, st, draw, runs)) return pipe_decline(*self, "draw: memory");
    if (!per_run && !runs.push({0, count})) return pipe_decline(*self, "draw: memory");
    uint64_t inst_rows = 0; // {i} for instance i
    Own rows_own{d};
    if (per_instance) {
        const uint64_t bytes = uint64_t{draw.instances} * 16;
        volatile uint8_t* cpu = nullptr;
        if (bytes <= kVertexBytes / 4) {
            inst_rows = vertices(d, static_cast<uint32_t>(bytes), cpu);
        } else if (d->base.vram_take && d->base.vram_take(&d->base, (bytes + 4095) & ~uint64_t{4095}, 256, rows_own.off)) {
            rows_own.bytes = (bytes + 4095) & ~uint64_t{4095}, inst_rows = mc(d, rows_own.off), cpu = d->vram + rows_own.off;
        }
        if (!inst_rows) return pipe_decline(*self, "draw: instance rows room");
        auto* w = reinterpret_cast<volatile uint32_t*>(cpu);
        for (uint32_t i = 0; i < draw.instances; ++i)
            for (uint32_t k = 0; k < 4; ++k) w[4 * i + k] = abi::cpu_to_le32(k ? 0u : i);
    }

    if (fs->info.buffer_row) {
        const P::CoordRows r = frag_rows(st, f);
        fdrv[0] = abi::cpu_to_le32(f2u(r.scale)), fdrv[1] = abi::cpu_to_le32(f2u(r.offset));
    }
    Cbufs vcb, fcb, gcb;
    if (!place_consts(d, st, 0, vs->info, vdrv.data(), vcb) || !place_consts(d, st, 1, fs->info, fdrv.data(), fcb) ||
        (gp && !place_consts(d, st, P::kStageGs, gp->info, gdrv.data(), gcb)))
        return false;
    const uint32_t es_dwords = gp ? 4u * (gsh->ring.size() ? static_cast<uint32_t>(gsh->ring.size()) : 1u) : 0u;
    const uint32_t gs_dwords = gp ? gs_item_dwords(d, gp->info) : 0u;
    if (gp && !gs_rings(d, es_dwords, gs_dwords)) return pipe_decline(*self, "draw: geometry shader rings");

    // the positions last, when nothing declines the draw any more
    for (uint32_t b = 0; b < st.so.nbuf; ++b) {
        const P::Mem& m = st.so.buf[b].mem;
        if (!so_position(d, m.vram, m.vram + m.size, st.so.append, so_slot[b])) return false;
    }
    // the later layer passes: their targets and {pass, layers} rows
    gpu::Vec<Frame> frames;
    gpu::Vec<uint64_t> rows;
    if (!frames.resize(f.passes) || !rows.resize(f.passes)) return pipe_decline(*self, "draw: memory");
    frames[0] = f;
    for (uint32_t p = 0; p < f.passes && f.passes > 1; ++p) {
        if (p && !prepare_frame(d, st, frames[p], p)) return false;
        volatile uint8_t* cpu;
        if (!(rows[p] = vertices(d, 16, cpu))) return pipe_decline(*self, "draw: vertex room");
        const uint32_t row[4] = {p, f.passes, 0, 0};
        for (uint32_t k = 0; k < 4; ++k) reinterpret_cast<volatile uint32_t*>(cpu)[k] = abi::cpu_to_le32(row[k]);
    }
    for (const Frame& fr : frames)
        for (uint32_t i = 0; i < P::kMaxTargets; ++i)
            if (fr.color[i].on && !ms_prepare(d, fr.color[i].img)) return pipe_decline(*self, "draw: multisample state");
    hdp_flush(d);
    Commands c(*d);
    if (split.change) emit_sq_split(c, split);
    // Kcache reads go through the shader cache, relative ones through the vertex cache (UNVERIFIED in AMD documents;
    // Mesa r600_hw_context.c:150)
    const bool consts = !vs->info.consts.empty() || !fs->info.consts.empty() || vs->info.driver_vec4s || fs->info.driver_vec4s ||
                        (gp && (!gp->info.consts.empty() || gp->info.driver_vec4s));
    c.sync(kCoherTcAction | kCoherVcAction | (d->new_code || consts ? kCoherShAction : 0u));
    d->new_code = false;
    uint32_t targets = 0;
    for (uint32_t i = 0; i < P::kMaxTargets; ++i) {
        if (f.color[i].on) {
            emit_target_prog(c, f.color[i].img, i);
            targets |= 1u << i;
        } else {
            c.set(kCbColor0Info + i * 4, 0u);
        }
    }
    emit_depth_prog(c, f);
    const bool multiwrite = st.fs_ir->color0_all && fs->info.color_exports == 1;
    const bool dual = f.color[0].on && st.blend[0].dual_source() && !st.blend[0].logic;
    uint32_t written = multiwrite ? targets : targets & ((1u << fs->info.color_exports) - 1u);
    if (dual) emit_dual_source(c, f.color[0].img);
    if (dual && fs->info.color_exports >= 2) written |= 2u; // without colour 1 the second source is undefined
    emit_blend(c, st, f, multiwrite, d->family != Family::kR600);
    emit_ds(c, st, f, filled(raster_prim(st, draw.prim)), is_r700(d->family));
    const abi::PipePrim rp = raster_prim(st, draw.prim);
    emit_viewport(c, st, !filled(rp) && rp != abi::PipePrim::kPoints);
    emit_raster(c, st, draw, f, *out, grid);
    // polygon edges in line mode: AUTO_RESET_CNTL per primitive, GL's reset per polygon for triangles (UNVERIFIED that
    // the PA counts a triangle's edges on; quads and polygons are decomposed: docs/R600.md checklist)
    const bool line_poly = st.rs.poly_front == abi::PipePolyMode::kLine || st.rs.poly_back == abi::PipePolyMode::kLine;
    const bool stip_edges = (st.rs.flags & abi::kPipeRsLineStipple) && filled(rp) && line_poly;
    const bool stipple = stip_edges || stipple_lines(st, draw);
    const bool per_line = stip_edges || draw.prim == abi::PipePrim::kLines || draw.prim == abi::PipePrim::kLinesAdj;
    if (stipple) // LINE_PATTERN bit 0 first, REPEAT_COUNT minus 1; AUTO_RESET_CNTL at each line of lists, else per packet
        c.set(kPaScLineStipple, uint32_t{st.rs.line_pattern} | uint32_t{st.rs.line_factor - 1u} << 16 | (per_line ? 1u : 2u) << 29);
    emit_msaa(c, f.samples, st.rs.flags & abi::kPipeRsMultisample, st.ms.mask, st.ms.alpha_to_coverage, stipple);
    emit_programs(c, d, *out, *fs, written);
    if (gp) emit_geometry(c, d, *vs, *gp, st.gs_ir->gs_out, es_dwords, gs_dwords);
    if (vs->prim_id) { // GS_SCENARIO_A, VS invocations of one primitive each (UNVERIFIED: Mesa r600_state.c:1944, 2376)
        c.set(kVgtGsMode, 1u);
        c.set(kVgtPrimitiveIdEn, 1u);
        c.set(kVgtReuseOff, 1u);
    }
    emit_link(c, st, *out, *fs);
    c.set(kSxAlphaTestControl, 0u);
    emit_consts(c, 0, fs->info, fcb);
    emit_consts(c, 1, vs->info, vcb);
    if (gp) emit_consts(c, 2, gp->info, gcb);
    if (vs->info.samplers || fs->info.samplers || (gp && gp->info.samplers)) wait_3d_idle(c);
    for (uint32_t s = 0; s < 3; ++s) { // PS, VS, GS sets
        static constexpr uint32_t kStage[3] = {1, 0, P::kStageGs}, kRes[3] = {kResPs, kResVs + kVsTexBase, kResGs},
                                  kSamp[3] = {kSampPs, kSampVs, kSampGs},
                                  kBorder[3] = {kTdPsSamplerBorderRed, kTdVsSamplerBorderRed, kTdGsSamplerBorderRed};
        const Program* p = s == 0 ? fs : s == 1 ? vs : gp;
        if (!p) continue;
        const Unit* u = s == 0 ? fu : s == 1 ? vu : gu;
        for (uint32_t i = 0; i < kProgUnits; ++i) {
            if (!(p->info.samplers >> i & 1)) continue;
            const uint32_t slot = kRes[s] + i;
            if (u[i].buffer) {
                emit_buffer_resource(c, slot, u[i].buf_at, u[i].buf_bytes, P::fmt_info(st.tex[kStage[s]][i].tex.fmt).bytes, &u[i].buf);
                continue;
            }
            emit_texture(c, slot, u[i].img);
            c.sampler(kSamp[s] + i, u[i].samp);
            c.set(kBorder[s] + i * 16, u[i].border, 4);
        }
    }
    // After the samplers, else the change does not take effect (UNVERIFIED; Mesa r600_state.c:3124)
    if (cube) c.set(kTaCntlAux, d->ta_cntl_aux | (cube == 1 ? kTaDisableCubeWrap : 0u));
    for (uint32_t i = 0; i < P::kMaxVertexBuffers; ++i)
        if (vb[i].on) emit_vtx_resource(c, i, vb[i].at, vb[i].bytes, vb[i].stride);
    if (defaults) emit_vtx_resource(c, kResDefaults, defaults_at, P::kMaxAttribs * 16, 0);
    if (grid) emit_vtx_resource(c, kVsPointRows, points_at, kPointRows * 16, 0);
    if (edges) emit_vtx_resource(c, kVsEdgeFlags, mc(d, st.edge.mem.vram), st.edge.mem.size, st.edge.stride);

    // VGT: R0.x is the index plus VGT_INDX_OFFSET (base vertex, or the first vertex of an array draw)
    c.set(kVgtPrimitiveType, vgt_prim(prim));
    c.set(kVgtIndxOffset, static_cast<uint32_t>(draw.indexed ? draw.base_vertex : static_cast<int32_t>(draw.first)));
    c.set(kVgtMinVtxIndx, 0u);
    c.set(kVgtMaxVtxIndx, 0xffffffu);
    const bool restart = restarts(st, draw) && !listed_ && !per_run;
    c.set(kVgtMultiPrimIbResetEn, restart ? 1u : 0u);
    if (restart)
        c.set(kVgtMultiPrimIbResetIndx, st.ib.index_bytes == 1 ? 0xffffu : st.ib.restart_index);
    if (kill) c.set(kSxMisc, 1u); // MULTIPASS: kill all primitives
    // multisampled layered targets a layer per pass; only the first streams out and counts primitives
    for (uint32_t p = 0; p < f.passes; ++p) {
        const Frame& fr = frames[p];
        if (p) {
            for (uint32_t i = 0; i < P::kMaxTargets; ++i)
                if (fr.color[i].on) emit_target_prog(c, fr.color[i].img, i);
            emit_depth_prog(c, fr);
        }
        if (f.passes > 1) emit_vtx_resource(c, kVsLayerPass, rows[p], 16, 0);
        if (prims && !p) emit_so_begin(c, st, so_slot);
        c.packet(kPm4IndexType, 1);
        c.emit(index_bytes == 4 ? 1u : 0u);
        for (uint32_t i = 0; i < (per_instance ? draw.instances : 1u); ++i) {
            if (per_instance) emit_vtx_resource(c, kVsInstanceBase, inst_rows + uint64_t{i} * 16, 16, 0);
            c.packet(kPm4NumInstances, 1);
            c.emit(per_instance ? 1u : draw.instances);
            for (const Run& r : runs) {
                if (!r.count) continue;
                if (draw.indexed || listed_) {
                    const uint64_t at = ib + uint64_t{r.first} * index_bytes;
                    c.packet(kPm4DrawIndex, 4);
                    c.emit(static_cast<uint32_t>(at));
                    c.emit(static_cast<uint32_t>(at >> 32 & 0xff));
                    c.emit(r.count);
                    c.emit(0u); // DI_SRC_SEL_DMA
                } else {
                    c.packet(kPm4DrawIndexAuto, 2);
                    c.emit(r.count);
                    c.emit(2u); // DI_SRC_SEL_AUTO_INDEX
                }
            }
        }
        if (prims && !p) emit_so_end(c, st, so_slot);
        for (uint32_t i = 0; i < P::kMaxTargets; ++i)
            if (fr.color[i].on) {
                const Image& m = fr.color[i].img;
                c.sync(kCoherCbAction | (kCoherCb0DestBase << i), m.off, m.bytes());
            }
        if (fr.has_z) c.sync(kCoherDbAction | kCoherDbDestBase, fr.z.img.off, fr.z.img.bytes());
    }
    if (kill) c.set(kSxMisc, 0u);
    emit_msaa(c, 1, false, ~0u, false);
    restore_engine(c);
    if (!c.post()) return pipe_decline(*self, "draw: ring");
    if (split.change) sq_split_done(d, split);
    if (gp) d->rings_set = true;
    return true;
}

// One pass per colour target with the engine's fill shader, depth and stencil with the first; integer targets take
// the colour words themselves ("int in shader", R6xx_3D_Registers CB_COLOR0_INFO NUMBER_TYPE)
bool prog_clear(FbDev* self, P::State& st, const P::Clear& clr) {
    R600Dev* d = dev_of(self);
    if (!d->ready) return false;
    // multisampled layered targets: each layer as a single-layer target, as gpu-srv clears layers
    uint32_t layers = 1;
    bool ms_layered = st.zs.valid() && st.zs.samples > 1 && st.zs.layers > 1;
    for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i)
        ms_layered |= st.color[i].valid() && st.color[i].samples > 1 && st.color[i].layers > 1;
    for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets && ms_layered; ++i)
        if (st.color[i].valid() && st.color[i].layers > layers) layers = st.color[i].layers;
    if (ms_layered && st.zs.valid() && st.zs.layers > layers) layers = st.zs.layers;
    for (uint32_t l = 0; l < layers && ms_layered; ++l) {
        P::State one = st;
        auto at = [l](P::Surface& s) {
            if (!s.valid() || s.layers <= 1) return;
            if (l >= s.layers) s = P::Surface{};
            else s.layer += l, s.layers = 1;
        };
        for (uint32_t i = 0; i < one.ncolor && i < P::kMaxTargets; ++i) at(one.color[i]);
        at(one.zs);
        if (!prog_clear(self, one, clr)) return false;
    }
    if (ms_layered) return true;
    const bool all = clr.mask & abi::kPipeClearNoMasks;
    Image color[P::kMaxTargets];
    uint32_t targets = 0, w = kMaxDim, h = kMaxDim, samples = 1;
    if (clr.mask & abi::kPipeClearColor)
        for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) {
            const P::Surface& s = st.color[i];
            if (!s.valid() || (!all && !(st.blend[i].color_mask & 15u))) continue;
            if (!color_target(d, s, color[i]) || !ms_prepare(d, color[i])) return pipe_decline(*self, "clear: colour buffer", i);
            samples = s.samples;
            targets |= 1u << i;
            w = w < color[i].width ? w : color[i].width, h = h < color[i].height ? h : color[i].height;
        }
    Depth z;
    const bool depth = (clr.mask & abi::kPipeClearDepth) && st.zs.valid() && (all || st.ds.depth_write);
    bool stencil = (clr.mask & abi::kPipeClearStencil) && st.zs.valid();
    if (depth || stencil) {
        if (!depth_target(d, st.zs, z)) return pipe_decline(*self, "clear: depth buffer");
        stencil = stencil && z.stencil;
        samples = st.zs.samples;
        w = w < z.img.width ? w : z.img.width, h = h < z.img.height ? h : z.img.height;
    }
    const uint32_t planes = stencil ? (all ? 255u : st.ds.front.writemask) : 0u;
    if (!targets && !depth && !planes) return true;
    P::Rect clip;
    if (!fixed::clip_rect(st, w, h, clip)) return true;
    retire(d);
    bool zs = depth || planes;
    // first slice and count of a target's layers (one unless layered)
    auto first = [](const Image& m) { return m.view & 0x7ffu; };
    auto count = [](const Image& m) { return (m.view >> 13 & 0x7ffu) - (m.view & 0x7ffu) + 1; };
    // with the first colour target the depth buffer of the same layers, else alone after them (i == kMaxTargets)
    for (uint32_t i = 0; i <= P::kMaxTargets && (targets || zs); ++i) {
        const bool col = i < P::kMaxTargets && (targets >> i & 1);
        if (!col && i < P::kMaxTargets) continue;
        const bool zs_now = zs && (!col || (first(color[i]) == first(z.img) && count(color[i]) == count(z.img)));
        const Image& lay = col ? color[i] : z.img;
        volatile uint8_t* cpu;
        const uint64_t vb = vertices(d, 512, cpu); // the six corners, the colour as kcache line at 256
        if (!vb) return false;
        uint32_t k[64] = {};
        __builtin_memcpy(k, col && integer_number(color[i].number) ? static_cast<const void*>(clr.color_bits) : clr.color, 16);
        for (uint32_t w = 0; w < 64; ++w) reinterpret_cast<volatile uint32_t*>(cpu + 256)[w] = abi::cpu_to_le32(k[w]);
        const float x0 = static_cast<float>(clip.x), y0 = static_cast<float>(clip.y);
        const float x1 = x0 + static_cast<float>(clip.w), y1 = y0 + static_cast<float>(clip.h);
        const float zv = clr.depth < 0 ? 0 : clr.depth > 1 ? 1 : clr.depth;
        const float corner[6][2] = {{x0, y0}, {x1, y0}, {x0, y1}, {x1, y0}, {x1, y1}, {x0, y1}};
        auto* v = reinterpret_cast<volatile uint32_t*>(cpu);
        for (const auto& k : corner) {
            v[0] = abi::cpu_to_le32(f2u(k[0]));
            v[1] = abi::cpu_to_le32(f2u(k[1]));
            v[2] = abi::cpu_to_le32(f2u(zv));
            v[3] = abi::cpu_to_le32(f2u(1.0f));
            v += 4;
        }
        hdp_flush(d);
        Commands c(*d);
        c.sync(kCoherVcAction | kCoherShAction); // the colour through the shader cache
        if (col) emit_target_prog(c, color[i], 0);
        else c.set(kCbColor0Info, 0u);
        Frame f;
        f.has_z = zs_now, f.z = z;
        emit_depth_prog(c, f);
        c.set(kCbColorControl, 0xccu << 16);
        c.set(kCbBlendControl, 1u | 1u << 16);
        c.set(kCbTargetMask, col ? (all ? 15u : st.blend[i].color_mask & 15u) : 0u);
        uint32_t control = 0;
        if (zs_now && depth) control |= 1u << 1 | 1u << 2 | 7u << 4;
        if (zs_now && planes) {
            control |= 1u | 7u << 8 | 2u << 14 | 2u << 11 | 2u << 17;
            c.set(kDbStencilRefMask, uint32_t{clr.stencil} | 255u << 8 | planes << 16);
        }
        c.set(kDbDepthControl, control);
        c.set(kDbShaderControl, 1u << 4);
        c.set(kDbRenderControl, kDbZpassIncrementDisable);
        c.set(kSxAlphaTestControl, 0u);
        c.set(kPaSuScModeCntl, 0u);
        emit_msaa(c, samples, false, ~0u, false); // every sample from the pixel centre (PA_SC_MODE_CNTL MSAA_ENABLE)
        emit_scissor(c, clip.x, clip.y, clip.x + clip.w, clip.y + clip.h);
        emit_shaders(c, d->vs_clear, d->vs_clear_gprs, d->ps_fill, d->ps_fill_gprs, 1, 0);
        c.const_buffer(true, 0, vb + 256, 1);
        const uint32_t res[7] = {static_cast<uint32_t>(vb), 6 * 16 - 1, static_cast<uint32_t>(vb >> 32 & 0xff) | 16u << 8,
                                 0, 0, 0, 3u << 30};
        c.resource(kResVs, res);
        c.set(kVgtPrimitiveType, 4u);
        c.packet(kPm4IndexType, 1);
        c.emit(0);
        c.packet(kPm4NumInstances, 1);
        c.emit(1);
        for (uint32_t s = first(lay), e = s + count(lay); s < e; ++s) { // each layer by its own SLICE_START
            if (lay.view && col) c.set(kCbColor0View, s | s << 13);
            if (lay.view && zs_now) c.set(kDbDepthView, s | s << 13);
            c.packet(kPm4DrawIndexAuto, 2);
            c.emit(6);
            c.emit(2);
        }
        if (col) c.sync(kCoherCbAction | kCoherCb0DestBase, color[i].off, color[i].bytes());
        if (zs_now) c.sync(kCoherDbAction | kCoherDbDestBase, z.img.off, z.img.bytes());
        emit_msaa(c, 1, false, ~0u, false);
        if (!c.post()) return pipe_decline(*self, "clear: ring");
        if (zs_now) zs = false;
        if (col) targets &= ~(1u << i);
    }
    return true;
}

// Compute dispatch via VS-stage scatter: total_invocations points with SX_MISC MULTIPASS (rasterization killed),
// storage buffer reads via VS VTX resources 0..3 (stride 4), writes via MEM_STREAM0..3 EXPORT_WRITE_IND (stride 0)
bool prog_dispatch(FbDev* self, P::State& st, const P::Dispatch& disp) {
    R600Dev* d = dev_of(self);
    if (!d->ready) return false;
    auto* sh = reinterpret_cast<Shader*>(st.cs);
    if (!sh || sh->stage != S::Stage::kCompute || sh->variants.empty())
        return pipe_decline(*self, "dispatch: shader");
    const Program* cs = sh->variants[0];
    uint32_t groups[3] = {disp.groups[0], disp.groups[1], disp.groups[2]};
    if (disp.indirect.size >= 12) {
        if (disp.indirect.vram + 12 > d->base.vram_bytes) return pipe_decline(*self, "dispatch: indirect bounds");
        wait_idle(self);
        auto* p = reinterpret_cast<const volatile uint32_t*>(d->vram + disp.indirect.vram);
        for (uint32_t i = 0; i < 3; ++i) groups[i] = abi::le32_to_cpu(p[i]);
    }
    if (!groups[0] || !groups[1] || !groups[2]) return true;
    const uint32_t lx = sh->cs_local[0], ly = sh->cs_local[1], lz = sh->cs_local[2];
    const uint64_t lsize = uint64_t{lx} * ly * lz;
    const uint64_t ng = uint64_t{groups[0]} * groups[1];
    if (ng > 0x7fffffffu || ng * groups[2] > 0x7fffffffu) return pipe_decline(*self, "dispatch: workgroup count");
    const uint64_t total = ng * groups[2] * lsize;
    if (!total) return true;
    if (total > 0x7fffffffu) return pipe_decline(*self, "dispatch: invocation count");

    const uint32_t used_sbufs = cs->info.sbuf_reads | cs->info.sbuf_writes;
    for (uint32_t b = 0; b < kMaxComputeSbufs; ++b) {
        if (!(used_sbufs >> b & 1)) continue;
        const P::Mem& m = st.sbuf[b];
        if (m.size < 4 || m.vram + m.size > d->base.vram_bytes)
            return pipe_decline(*self, "dispatch: storage buffer", b);
        if ((cs->info.sbuf_writes >> b & 1) && (m.vram & 3))
            return pipe_decline(*self, "dispatch: storage buffer alignment", b);
    }

    retire(d);
    const uint32_t gprs[4] = {d->ps_fill_gprs ? uint32_t{d->ps_fill_gprs} : 1u, cs->gprs, 0, 0};
    const uint32_t stack[4] = {1, cs->stack, 0, 0};
    SqSplit split;
    if (!sq_split(d, gprs, stack, split)) return pipe_decline(*self, "dispatch: shader resources");

    gpu::Vec<uint32_t> cdrv;
    if (cs->info.driver_vec4s && !cdrv.resize(cs->info.driver_vec4s * 4))
        return pipe_decline(*self, "dispatch: memory");
    for (uint32_t& w : cdrv) w = 0;
    if (cs->info.cs_has_ids) {
        const uint32_t base = cs->info.cs_row * 4;
        cdrv[base + 0] = abi::cpu_to_le32(groups[0]);
        cdrv[base + 1] = abi::cpu_to_le32(groups[1]);
        cdrv[base + 2] = abi::cpu_to_le32(groups[2]);
        cdrv[base + 3] = abi::cpu_to_le32(lx);
        cdrv[base + 4] = abi::cpu_to_le32(ly);
        cdrv[base + 5] = abi::cpu_to_le32(lz);
        cdrv[base + 6] = abi::cpu_to_le32(lx * ly);
        cdrv[base + 7] = abi::cpu_to_le32(static_cast<uint32_t>(lsize));
    }

    Unit cu[kProgUnits];
    uint32_t cube = 0;
    if (cs->info.samplers && !prepare_units(d, st.tex[P::kStageCs], cs->info, cu, cube, cdrv.data())) return false;
    Cbufs ccb;
    if (!place_consts(d, st, P::kStageCs, cs->info, cdrv.data(), ccb)) return false;

    hdp_flush(d);
    Commands c(*d);
    if (split.change) emit_sq_split(c, split);
    c.sync(kCoherTcAction | kCoherVcAction | kCoherShAction | kCoherSmxAction);
    d->new_code = false;

    for (uint32_t i = 0; i < P::kMaxTargets; ++i) c.set(kCbColor0Info + i * 4, 0u);
    c.set(kCbTargetMask, 0u);
    c.set(kCbShaderMask, 0u);
    c.set(kDbDepthInfo, 0u);
    c.set(kDbDepthControl, 0u);
    c.set(kDbRenderControl, kDbZpassIncrementDisable);
    c.set(kDbShaderControl, 1u << 4);
    c.set(kSxAlphaTestControl, 0u);

    const uint32_t first = d->family == Family::kR600 ? 1u << 28 : 0u;
    const uint32_t clamp = 1u << 21;
    c.set(kSqPgmStartVs, static_cast<uint32_t>(mc(d, cs->off) >> 8));
    c.set(kSqPgmResourcesVs, cs->gprs | uint32_t{cs->stack} << 8 | clamp | first);
    c.set(kSqPgmStartPs, static_cast<uint32_t>(mc(d, d->ps_fill) >> 8));
    c.set(kSqPgmResourcesPs, (d->ps_fill_gprs ? uint32_t{d->ps_fill_gprs} : 1u) | 1u << 8 | clamp | first);
    c.set(kSqPgmExportsPs, 2u);
    c.set(kSpiVsOutConfig, 0u);
    const uint32_t zero_ids[10] = {};
    c.set(kSpiVsOutId0, zero_ids, 10);
    c.set(kSpiPsInControl0, 1u | 1u << 28);
    c.set(kSpiPsInControl1, 0u);
    c.set(kSpiInterpControl0, 0u);
    c.set(kSpiInputZ, 0u);
    c.set(kVgtGsMode, 0u);
    c.set(kVgtPrimitiveIdEn, 0u);
    c.set(kVgtReuseOff, 0u);
    c.set(kVgtVtxCntEn, 0u);
    c.set(kPaClClipCntl, 1u << 16);
    c.set(kPaClVsOutCntl, 0u);

    emit_consts(c, 1, cs->info, ccb);
    if (cs->info.samplers) {
        wait_3d_idle(c);
        for (uint32_t i = 0; i < kProgUnits; ++i) {
            if (!(cs->info.samplers >> i & 1)) continue;
            const uint32_t slot = kResVs + kVsTexBase + i;
            if (cu[i].buffer) {
                emit_buffer_resource(c, slot, cu[i].buf_at, cu[i].buf_bytes,
                                     P::fmt_info(st.tex[P::kStageCs][i].tex.fmt).bytes, &cu[i].buf);
                continue;
            }
            emit_texture(c, slot, cu[i].img);
            c.sampler(kSampVs + i, cu[i].samp);
            c.set(kTdVsSamplerBorderRed + i * 16, cu[i].border, 4);
        }
        if (cube) c.set(kTaCntlAux, d->ta_cntl_aux | (cube == 1 ? kTaDisableCubeWrap : 0u));
    }
    for (uint32_t b = 0; b < kMaxComputeSbufs; ++b)
        if (cs->info.sbuf_reads >> b & 1)
            emit_vtx_resource(c, b, mc(d, st.sbuf[b].vram), st.sbuf[b].size, 4);

    if (cs->info.sbuf_writes) {
        emit_so_flush(c);
        c.set(kVgtStrmoutEn, 1u);
        c.set(kVgtStrmoutBufferEn, cs->info.sbuf_writes & 0xfu);
        uint32_t bases = 0;
        for (uint32_t b = 0; b < kMaxComputeSbufs; ++b) {
            if (!(cs->info.sbuf_writes >> b & 1)) continue;
            const P::Mem& m = st.sbuf[b];
            const uint64_t at = mc(d, m.vram);
            const uint32_t lead = static_cast<uint32_t>(at & 255) / 4;
            // VTX_STRIDE = 0: every invocation starts at `lead`, indexing directly via MEM_STREAM EXPORT_WRITE_IND
            const uint32_t r[3] = {lead + static_cast<uint32_t>(m.size / 4), 0u, static_cast<uint32_t>(at >> 8)};
            c.set(kVgtStrmoutBufferSize0 + b * 16, r, 3);
            if (d->family >= Family::kRs780) {
                c.packet(kPm4StrmoutBaseUpdate, 2);
                c.emit(b);
                c.emit(r[2]);
            }
            bases |= 1u << (9 + b);
            c.packet(kPm4StrmoutBufferUpdate, 5);
            c.emit(b << 8); // OFFSET_FROM_PACKET
            c.emit(0u), c.emit(0u);
            c.emit(lead), c.emit(0u);
        }
        if (bases) c.base_update(bases);
    }

    c.set(kVgtPrimitiveType, 1u); // POINTLIST
    c.set(kVgtIndxOffset, 0u);
    c.set(kVgtMinVtxIndx, 0u);
    c.set(kVgtMaxVtxIndx, static_cast<uint32_t>(total - 1));
    c.set(kVgtMultiPrimIbResetEn, 0u);
    c.set(kSxMisc, 1u); // MULTIPASS: kill all primitives before rasterization
    c.packet(kPm4IndexType, 1);
    c.emit(1u); // 32-bit index
    c.packet(kPm4NumInstances, 1);
    c.emit(1u);
    c.packet(kPm4DrawIndexAuto, 2);
    c.emit(static_cast<uint32_t>(total));
    c.emit(2u); // DI_SRC_SEL_AUTO_INDEX

    if (cs->info.sbuf_writes) {
        emit_so_flush(c);
        for (uint32_t b = 0; b < kMaxComputeSbufs; ++b)
            if (cs->info.sbuf_writes >> b & 1) c.set(kVgtStrmoutBufferSize0 + b * 16, 0u);
        c.set(kVgtStrmoutBufferEn, 0u);
        c.set(kVgtStrmoutEn, 0u);
        for (uint32_t b = 0; b < kMaxComputeSbufs; ++b)
            if (cs->info.sbuf_writes >> b & 1)
                c.sync(kCoherSmxAction | (kCoherSo0DestBase << b) | kCoherVcAction | kCoherTcAction,
                       st.sbuf[b].vram, st.sbuf[b].size);
    }
    c.set(kSxMisc, 0u);
    restore_engine(c);
    if (!c.post()) return pipe_decline(*self, "dispatch: ring");
    if (split.change) sq_split_done(d, split);
    return true;
}

} // namespace

// The programmable level replaces the fixed one: gpu-srv then runs fixed-function GL through generated shaders
void init_prog(R600Dev* d) {
    FbDev& b = d->base;
    b.pipe_caps = prog_caps, b.pipe_fmt_caps = prog_fmt_caps;
    b.pipe_tex_size = prog_tex_size;
    b.pipe_shader_create = prog_shader_create, b.pipe_shader_destroy = prog_shader_destroy;
    b.pipe_draw = prog_draw, b.pipe_draw_supported = prog_draw_supported, b.pipe_clear = prog_clear;
    b.pipe_dispatch = prog_dispatch;
    b.pipe_blit_region = prog_blit_region;
    b.draw_tris = nullptr;
    init_query(d);
}

} // namespace fb::r600
