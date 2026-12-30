// Vivante GC draws: shaders from the compiler, vertex fetch, PA/SE/RA/PE state
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/vivante-gc/draw.h"
#include "drivers/vivante-gc/tex.h"
#include "core/mem.h"
#include "core/util/line_vs.h"
#include "drivers/fb_drv.h"

namespace fb::viv {

namespace P = gpu::pipe;
namespace S = gpu::shader;
namespace U = gpu::core::util;

namespace {

// 3D states, M state.xml / state_3d.xml (rnndb)
namespace r3 {
constexpr uint32_t kVertexElement = 0x0600, kIndexBase = 0x0644, kIndexControl = 0x0648, kRestartIndex = 0x0674;
constexpr uint32_t kStreamBase = 0x064c, kStreamControl = 0x0650, kStreamBases = 0x0680, kStreamControls = 0x06a0;
constexpr uint32_t kNfeStreamBase = 0x14600, kNfeStreamControl = 0x14640, kNfeStreamDivisor = 0x14680;
constexpr uint32_t kVsEnd = 0x0800, kVsOutputCount = 0x0804, kVsInputCount = 0x0808, kVsTemps = 0x080c;
constexpr uint32_t kVsOutput = 0x0810, kVsInput = 0x0820, kVsStart = 0x0838, kVsRange = 0x085c, kVsUniformBase = 0x0864;
constexpr uint32_t kViewport = 0x0a00, kPaSystemMode = 0x0a28, kWClipLimit = 0x0a2c, kAttribCount = 0x0a30;
constexpr uint32_t kPaConfig = 0x0a34, kShaderAttrib = 0x0a40;
constexpr uint32_t kLineWidth = 0x0a18, kPointSize = 0x0a1c, kWideLineWidth = 0x0a38; // two of the last
constexpr uint32_t kPointSizeEnable = 0x04, kPointSpriteEnable = 0x10, kWideLine = 0x400000; // PA_CONFIG
constexpr uint32_t kScissor = 0x0c00, kDepthScale = 0x0c10, kDepthBias = 0x0c14, kClipRight = 0x0c20, kClipBottom = 0x0c24;
constexpr uint32_t kRaControl = 0x0e00, kRaMsUnk04 = 0x0e04, kRaMsPos = 0x0e10, kRaCentroid = 0x0e40, kMultiSample = 0x3818;
constexpr uint32_t kPsEnd = 0x1000, kPsOutput = 0x1004, kPsInputCount = 0x1008, kPsTemps = 0x100c, kPsControl = 0x1010;
constexpr uint32_t kPsStart = 0x1018, kPsRange = 0x101c, kPsUniformBase = 0x1024, kPsOutput2 = 0x102c, kPsControlExt = 0x1030;
// Colour targets past the first, rt - 1: PIPE addresses 0x20 apart and RT_CONFIG on cores of 4 or of 8 targets
constexpr uint32_t kRtAddr4 = 0x1500, kRtConfig4 = 0x1580, kRtAddr8 = 0x14800, kRtConfig8 = 0x14900;
constexpr uint32_t kDepthConfig = 0x1400, kDepthNormalize = 0x140c, kDepthAddr = 0x1410, kDepthStride = 0x1414;
constexpr uint32_t kStencilOp = 0x1418, kStencilConfig = 0x141c, kAlphaOp = 0x1420, kBlendColor = 0x1424;
constexpr uint32_t kAlphaConfig = 0x1428, kColorFormat = 0x142c, kColorAddr = 0x1430, kColorStride = 0x1434;
constexpr uint32_t kPipeColorAddr = 0x1460, kPipeDepthAddr = 0x1480, kStencilConfigExt = 0x14a0, kLogicOp = 0x14a4;
constexpr uint32_t kDither = 0x14a8, kStencilConfigExt2 = 0x14b8;
constexpr uint32_t kVaryingTotal = 0x381c, kVaryingNum = 0x3820, kVaryingUse = 0x3828, kVaryingNum2 = 0x3834;
constexpr uint32_t kVaryingUse2 = 0x3838, kVaryingUse3 = 0x3854;
constexpr uint32_t kVsCode = 0x4000, kVsUniforms = 0x5000, kPsCode = 0x6000, kPsUniforms = 0x7000;
constexpr uint32_t kUnifiedCode = 0xc000, kUnifiedUniforms = 0x30000;
constexpr uint32_t kPrimPoints = 1, kPrimLines = 2, kPrimLineStrip = 3, kPrimTriangles = 4, kPrimStrip = 5, kPrimFan = 6;
constexpr uint32_t kPrimLineLoop = 7;
// DRAW_PRIMITIVES and DRAW_INDEXED_PRIMITIVES count primitives (Mesa etnaviv_context.c:404 and 652,
// u_decomposed_prims_for_vertices)
constexpr uint32_t prims_of(uint32_t prim, uint32_t n) {
    switch (prim) {
    case kPrimPoints: return n;
    case kPrimLines: return n / 2;
    case kPrimLineStrip: return n >= 2 ? n - 1 : 0;
    case kPrimLineLoop: return n >= 2 ? n : 0;
    case kPrimTriangles: return n / 3;
    default: return n >= 3 ? n - 2 : 0;
    }
}
} // namespace r3

constexpr uint32_t kMaxVaryings = 16;
constexpr float kMaxPointSize = 8192.0f; // Mesa etnaviv_screen.c max_point_size; also the widest line

uint32_t fbits(float f) {
    uint32_t u;
    __builtin_memcpy(&u, &f, 4);
    return u;
}
uint32_t fixp(float v) { return static_cast<uint32_t>(static_cast<int32_t>(v * 65536.0f)); }

struct Variant {
    CgOptions opt;
    Shader sh;
    const char* why = nullptr;
};

struct LineShader;
struct ShaderObj {
    S::Stage stage = S::Stage::kVertex;
    gpu::Vec<Variant*> variants;
    gpu::Vec<LineShader*> lines; // the modules of expanded lines made from this one
};
ShaderObj* obj(P::Shader* s) { return reinterpret_cast<ShaderObj*>(s); }

// A module of expanded lines: U::line_vs() of a vertex module by its options, U::line_fs() of a fragment one
struct LineShader {
    U::LineVs vs;
    bool quad = false, stipple = false;
    uint16_t binding = 0; // of the fragment constants
    bool ok = false;
    S::Module ir;
    ShaderObj obj;
};

void free_obj(ShaderObj& o) {
    for (Variant* v : o.variants) gpu::destroy(v);
    for (LineShader* l : o.lines) free_obj(l->obj), gpu::destroy(l);
    o.variants.clear(), o.lines.clear();
}

ShaderLimits g_lim;
Bo g_dummy; // the PE's colour target of draws without one, the stream of draws without vertex inputs
// The vertex id: a stream of the vertex indices as floats, which the FE fetches like an attribute
Bo g_ident;
uint32_t g_ident_n = 0;
constexpr uint32_t kMaxIdent = 1u << 24; // exact in float

Variant* variant(ShaderObj& o, const S::Module& ir, const CgOptions& opt) {
    for (Variant* v : o.variants)
        if (v->opt == opt) return v;
    Variant* v = gpu::make<Variant>();
    if (!v) return nullptr;
    v->opt = opt, v->why = cg_compile(g_lim, ir, v->sh, opt);
    if (!o.variants.push(v)) return gpu::destroy(v), nullptr;
    return v;
}

// Vertex element of an attribute format: FE data type, components, normalized (Mesa etnaviv_translate.h)
struct VFmt {
    uint32_t type = 0, num = 0, size = 0;
    bool norm = false;
};
bool vertex_format(abi::PipeFmt f, VFmt& v) {
    using F = abi::PipeFmt;
    constexpr uint32_t kByte = 0, kUbyte = 1, kShort = 2, kUshort = 3, kFloat = 8, kHalf = 9;
    switch (f) {
    case F::kR32Float: v = {kFloat, 1, 4, false}; return true;
    case F::kR32G32Float: v = {kFloat, 2, 4, false}; return true;
    case F::kR32G32B32Float: v = {kFloat, 3, 4, false}; return true;
    case F::kR32G32B32A32Float: v = {kFloat, 4, 4, false}; return true;
    case F::kR16Float: v = {kHalf, 1, 2, false}; return true;
    case F::kR16G16Float: v = {kHalf, 2, 2, false}; return true;
    case F::kR16G16B16A16Float: v = {kHalf, 4, 2, false}; return true;
    case F::kR8Unorm: v = {kUbyte, 1, 1, true}; return true;
    case F::kR8G8Unorm: v = {kUbyte, 2, 1, true}; return true;
    case F::kR8G8B8A8Unorm: v = {kUbyte, 4, 1, true}; return true;
    case F::kR8G8B8A8Uscaled: v = {kUbyte, 4, 1, false}; return true;
    case F::kR8Snorm: v = {kByte, 1, 1, true}; return true;
    case F::kR8G8Snorm: v = {kByte, 2, 1, true}; return true;
    case F::kR8G8B8A8Snorm: v = {kByte, 4, 1, true}; return true;
    case F::kR16Unorm: v = {kUshort, 1, 2, true}; return true;
    case F::kR16G16Unorm: v = {kUshort, 2, 2, true}; return true;
    case F::kR16G16B16A16Unorm: v = {kUshort, 4, 2, true}; return true;
    case F::kR16Snorm: v = {kShort, 1, 2, true}; return true;
    case F::kR16G16Snorm: v = {kShort, 2, 2, true}; return true;
    case F::kR16G16B16A16Snorm: v = {kShort, 4, 2, true}; return true;
    case F::kR16G16Sscaled: v = {kShort, 2, 2, false}; return true;
    case F::kR16G16B16A16Sscaled: v = {kShort, 4, 2, false}; return true;
    default: return false;
    }
}

struct Stream {
    uint64_t off = 0;   // like vram_off
    uint32_t stride = 0;
    uint64_t bytes = 0; // reached by the draw
    uint32_t gpu = 0;   // a buffer of the driver instead (the dummy)
    bool ident = false; // the driver's buffer of the floats 0, 1, 2, … (vertex and instance id)
    uint32_t ident_off = 0; // bytes into it
    // Per instance: element inst_base + instance / divisor, inst_stride apart; one DRAW_INSTANCED with the divisor
    // (HALTI2), else stride 0 and the base moved before the draw of each instance
    uint32_t divisor = 0, inst_stride = 0, inst_base = 0;
};

// A sampler unit the draw uses; colour targets bound as textures resolve their cleared tiles first
struct TexUse {
    uint32_t hw = 0; // TE unit
    TexState s;
    uint64_t off = 0, bytes = 0;
    bool target = false;
    Target tgt;
    bool copy = false; // tgt: a copy of the split target src in one piece, for this draw
    Target src;
};

// Everything a draw needs, worked out without emitting anything
struct Plan {
    Variant *vs = nullptr, *fs = nullptr;
    // Render target slots: the valid colour targets in order, their colour output index and FS output register
    Target color[P::kMaxTargets], zs;
    uint32_t ncolor = 0;
    uint8_t color_idx[P::kMaxTargets] = {};
    int32_t color_out[P::kMaxTargets] = {};
    bool has_color = false, has_zs = false;
    uint32_t width = 0, height = 0; // of the targets
    uint32_t nelem = 0, nstream = 0;
    uint32_t elem[P::kMaxAttribs] = {};
    uint8_t in_reg[P::kMaxAttribs] = {};
    Stream streams[P::kMaxAttribs];
    uint32_t nvar = 0;
    uint8_t var_out[kMaxVaryings] = {}; // VS output register of each varying
    bool var_flat[kMaxVaryings] = {};
    bool var_pcoord[kMaxVaryings] = {}; // point sprite coordinate, from the PA
    int32_t psize_reg = -1;             // VS output register of the point size, -1: PA_POINT_SIZE
    bool sprite = false, wide = false;
    float line_width = 1.0f, point_size = 1.0f;
    bool tris = true, smooth = false; // triangles; smooth points
    bool line = false, quads = false;  // segments of U::line_vs(), drawn as quads (smooth) or lines
    uint8_t pos_reg = 0;
    uint32_t prim = 0;
    bool nothing = false;   // culled or scissored away
    uint32_t ntex = 0;
    TexUse tex[te::kNUnits];
    // Images the PE does not write (levels of textures where it writes the split layout): color[k] or zs is a
    // split copy for this draw of img[k] or img[kMaxTargets], bit k or kMaxTargets of detours
    Target img[P::kMaxTargets + 1];
    uint32_t detours = 0;
    uint32_t ident = 0; // floats the id buffer has to hold, 0: none
    bool instanced_cmd = false, native = false; // DRAW_INSTANCED (HALTI2); with all instances in one
    uint32_t samples = 1;                       // of every target
    bool ms_raster = false;                     // samples at their own positions, else all at the pixel centre
};

bool decline(FbDev* self, const char* why, uint32_t val = FbDev::kPipeNoReasonVal) { return pipe_decline(*self, why, val); }

bool reads_frag_coord(const S::Module& fs) {
    for (const S::Io& io : fs.inputs)
        if (io.sem == S::Sem::kFragCoord) return true;
    return false;
}

bool corner(const Plan& p, const S::Io& io) { return p.line && io.sem == S::Sem::kGeneric && io.index == U::kLineCornerLoc; }
// The vertex ids of the segments' ends: the first segment's, the step from one segment to the next
struct LineVid {
    uint32_t first[2] = {}, step = 1;
} g_line_vid;
bool line_vid(const Plan& p, const S::Io& io) {
    return p.line && io.sem == S::Sem::kGeneric && (io.index & ~U::kLineEndLoc) == U::kLineVidLoc;
}

bool plan_vertex(FbDev* self, const Device& d, const P::State& st, const P::Draw& dr, const S::Module& vs_ir, Plan& p) {
    const uint32_t max_stride = d.id.has(Feat::kHalti2) ? 0xfffu : 0xffu;
    const uint32_t max_elem = d.id.has(Feat::kHalti0) ? 16 : 10;
    const uint32_t nin = static_cast<uint32_t>(vs_ir.inputs.size());
    if (nin > max_elem) return decline(self, "vertex inputs", nin);
    // DRAW_INSTANCED counts 24 bits of vertices and of instances (L cmdstream.xml.h:258-269)
    p.instanced_cmd = d.id.has(Feat::kHalti2);
    if (p.instanced_cmd && dr.count > 0xffffffu) return decline(self, "vertex count", dr.count);
    p.native = p.instanced_cmd && dr.instances <= 0xffffffu;
    // Per vertex buffer: the span of its attributes; within 255 bytes they share one stream
    uint32_t lo[P::kMaxVertexBuffers], hi[P::kMaxVertexBuffers];
    for (uint32_t i = 0; i < P::kMaxVertexBuffers; ++i) lo[i] = ~0u, hi[i] = 0;
    const P::Attrib* attr[P::kMaxAttribs] = {};
    for (uint32_t i = 0; i < nin; ++i) {
        const S::Io& io = vs_ir.inputs[i];
        if (io.sem == S::Sem::kVertexId || io.sem == S::Sem::kInstanceId || corner(p, io) || line_vid(p, io)) continue;
        if (io.sem != S::Sem::kGeneric) return decline(self, "vertex shader system value");
        for (uint32_t a = 0; a < st.nattrib && a < P::kMaxAttribs; ++a)
            if (st.attrib[a].location == io.index) attr[i] = &st.attrib[a];
        if (!attr[i]) continue;
        VFmt f;
        if (!vertex_format(attr[i]->fmt, f)) return decline(self, "vertex format", static_cast<uint32_t>(attr[i]->fmt));
        if (f.type == 9 && !d.id.has(Feat::kHalfFloat)) return decline(self, "half float vertices");
        const uint32_t s = attr[i]->slot;
        if (s >= P::kMaxVertexBuffers) return decline(self, "vertex buffer", s);
        if (st.vb[s].stride > max_stride && !st.vb[s].divisor) return decline(self, "vertex stride", st.vb[s].stride);
        if (st.vb[s].stride > max_stride) p.native = false;
        const uint32_t end = attr[i]->offset + f.num * f.size;
        lo[s] = attr[i]->offset < lo[s] ? attr[i]->offset : lo[s], hi[s] = end > hi[s] ? end : hi[s];
    }
    // Vertices the draw reaches, for the ranges the GPU reads
    const uint32_t last = dr.indexed ? (dr.max_index != 0xffffffffu ? dr.max_index + static_cast<uint32_t>(dr.base_vertex) : 0xffffffffu)
                                     : dr.first + dr.count - 1;
    int32_t shared[P::kMaxVertexBuffers];
    for (int32_t& v : shared) v = -1;
    p.nstream = 0;
    for (uint32_t i = 0; i < nin; ++i) {
        uint32_t stream = 0, start = 0, cfg = 0;
        // the corner of a segment is its vertex id
        if (vs_ir.inputs[i].sem == S::Sem::kVertexId || corner(p, vs_ir.inputs[i])) {
            if (last == 0xffffffffu || last >= kMaxIdent) return decline(self, "vertex id beyond the indices of the draw", last);
            if (p.nstream >= d.id.stream_count) return decline(self, "vertex streams", p.nstream + 1);
            p.ident = last + 1 > p.ident ? last + 1 : p.ident;
            stream = p.nstream++;
            p.streams[stream] = Stream{};
            p.streams[stream].stride = 4, p.streams[stream].ident = true;
            cfg = 8u | 1u << 12 | 4u << 24; // one float
        } else if (line_vid(p, vs_ir.inputs[i])) {
            // per segment from the id buffer at its start or end
            const uint32_t first = g_line_vid.first[(vs_ir.inputs[i].index & U::kLineEndLoc) ? 1 : 0];
            const uint64_t hi = first + uint64_t{g_line_vid.step} * (dr.instances ? dr.instances - 1 : 0) + 1;
            if (hi > kMaxIdent) return decline(self, "vertex id beyond the id buffer", static_cast<uint32_t>(hi));
            if (p.nstream >= d.id.stream_count) return decline(self, "vertex streams", p.nstream + 1);
            p.ident = hi > p.ident ? static_cast<uint32_t>(hi) : p.ident;
            stream = p.nstream++;
            Stream& t = p.streams[stream];
            t = Stream{};
            t.ident = true, t.ident_off = 4 * first, t.divisor = 1, t.inst_stride = 4 * g_line_vid.step;
            t.stride = p.native ? t.inst_stride : 0;
            cfg = 8u | 1u << 12 | 4u << 24;
        } else if (vs_ir.inputs[i].sem == S::Sem::kInstanceId) {
            // per instance from the id buffer, without the base instance
            if (dr.instances > kMaxIdent) return decline(self, "instance id beyond the id buffer", dr.instances);
            if (p.nstream >= d.id.stream_count) return decline(self, "vertex streams", p.nstream + 1);
            p.ident = dr.instances > p.ident ? dr.instances : p.ident;
            stream = p.nstream++;
            Stream& t = p.streams[stream];
            t = Stream{};
            t.ident = true, t.divisor = 1, t.inst_stride = 4, t.stride = p.native ? 4 : 0;
            cfg = 8u | 1u << 12 | 4u << 24;
        } else if (attr[i]) {
            VFmt f;
            vertex_format(attr[i]->fmt, f);
            const uint32_t s = attr[i]->slot;
            const bool share = hi[s] - lo[s] <= 255;
            if (share && shared[s] >= 0) {
                stream = static_cast<uint32_t>(shared[s]);
            } else {
                if (p.nstream >= d.id.stream_count) return decline(self, "vertex streams", p.nstream + 1);
                stream = p.nstream++;
                Stream& t = p.streams[stream];
                const uint32_t rel = share ? lo[s] : attr[i]->offset;
                const P::VertexBuffer& vb = st.vb[s];
                t.off = vb.mem.vram + rel, t.stride = vb.divisor && !p.native ? 0 : vb.stride;
                t.bytes = vb.mem.size > rel ? vb.mem.size - rel : 0;
                const uint32_t span = share ? hi[s] - lo[s] : f.num * f.size;
                if (vb.divisor) {
                    const uint64_t need = (dr.base_instance + uint64_t{dr.instances ? dr.instances - 1 : 0} / vb.divisor) * vb.stride + span;
                    t.bytes = need < t.bytes ? need : t.bytes;
                    t.divisor = vb.divisor, t.inst_stride = vb.stride, t.inst_base = dr.base_instance;
                } else if (last != 0xffffffffu && vb.stride) {
                    const uint64_t need = uint64_t{last} * vb.stride + span;
                    t.bytes = need < t.bytes ? need : t.bytes;
                }
                if (share) shared[s] = static_cast<int32_t>(stream);
            }
            start = share ? attr[i]->offset - lo[s] : 0;
            cfg = f.type | (f.num & 3u) << 12 | (f.norm ? 2u : 0u) << 14;
            cfg |= (f.num * f.size) << 24;
        } else {
            continue; // a location without an attribute is a uniform of the shader variant
        }
        // Each element is a stretch of its own (NONCONSECUTIVE, END = its size)
        p.elem[p.nelem] = cfg | 0x80u | stream << 8 | start << 16;
        p.in_reg[p.nelem++] = p.vs->sh.in_reg[i];
    }
    // The FE fetches at least one element (Mesa etnaviv_state.c): a float of the dummy buffer, stride 0, into t0,
    // which the shader holds no input in and writes before it reads
    if (!p.nelem) {
        if (p.nstream >= d.id.stream_count) return decline(self, "vertex streams", p.nstream + 1);
        Stream& t = p.streams[p.nstream];
        t = Stream{};
        t.gpu = g_dummy.gpu;
        p.elem[p.nelem] = 8u | 1u << 12 | 0x80u | p.nstream << 8 | 4u << 24;
        p.in_reg[p.nelem++] = 0;
        ++p.nstream;
    }
    return true;
}

// The inputs of a vertex shader without a bound attribute, which read their current value from uniforms
uint32_t constant_inputs(const P::State& st, const S::Module& vs_ir, const Plan& p) {
    uint32_t m = 0;
    for (uint32_t i = 0; i < vs_ir.inputs.size() && i < 32; ++i) {
        bool bound = corner(p, vs_ir.inputs[i]) || line_vid(p, vs_ir.inputs[i]);
        for (uint32_t a = 0; a < st.nattrib && a < P::kMaxAttribs; ++a) bound |= st.attrib[a].location == vs_ir.inputs[i].index;
        m |= bound ? 0u : 1u << i;
    }
    return m;
}

bool reads(const S::Module& m, S::Sem sem) {
    for (const S::Io& in : m.inputs)
        if (in.sem == sem) return true;
    return false;
}

// FS inputs in order are the varyings; each takes the VS output with the same semantic. Two-sided colour appends
// the back colours of the colour inputs (the front ones where the VS writes none).
bool plan_varyings(FbDev* self, const P::State& st, const S::Module& vs_ir, const S::Module& fs_ir, Plan& p) {
    int32_t pos = -1;
    for (uint32_t o = 0; o < vs_ir.outputs.size(); ++o)
        if (vs_ir.outputs[o].sem == S::Sem::kPosition) pos = static_cast<int32_t>(o);
    if (pos < 0) return decline(self, "vertex shader without position");
    p.pos_reg = p.vs->sh.out_reg[static_cast<uint32_t>(pos)];
    p.nvar = 0;
    const bool flat_color = st.rs.flags & abi::kPipeRsFlatShade;
    auto find = [&](S::Sem sem, uint8_t index) {
        int32_t out = -1;
        for (uint32_t o = 0; o < vs_ir.outputs.size(); ++o)
            if (vs_ir.outputs[o].sem == sem && vs_ir.outputs[o].index == index) out = static_cast<int32_t>(o);
        return out;
    };
    for (uint32_t pass = 0; pass < (p.fs->opt.two_side ? 2u : 1u); ++pass)
        for (const S::Io& in : fs_ir.inputs) {
            if (in.sem == S::Sem::kFragCoord || in.sem == S::Sem::kFrontFace || (pass && in.sem != S::Sem::kColor)) continue;
            if (p.nvar >= kMaxVaryings || p.nvar >= g_lim.varyings) return decline(self, "varyings", p.nvar + 1);
            p.var_pcoord[p.nvar] = in.sem == S::Sem::kPointCoord;
            if (p.var_pcoord[p.nvar]) {
                if (p.prim != r3::kPrimPoints) return decline(self, "point coordinate outside points");
                p.sprite = true, p.var_out[p.nvar] = p.pos_reg, p.var_flat[p.nvar] = false, ++p.nvar;
                continue;
            }
            int32_t out = pass ? find(S::Sem::kBackColor, in.index) : -1;
            if (out < 0) out = find(in.sem, in.index);
            if (out < 0) return decline(self, "fragment input the vertex shader does not write");
            p.var_out[p.nvar] = p.vs->sh.out_reg[static_cast<uint32_t>(out)];
            p.var_flat[p.nvar] = in.interp == S::Interp::kFlat || (flat_color && in.sem == S::Sem::kColor);
            ++p.nvar;
        }
    // Clip z and w of depth clamp follow, then the point coordinate of smooth points
    if (p.fs->opt.depth_clamp) {
        if (p.nvar >= kMaxVaryings || p.nvar >= g_lim.varyings) return decline(self, "varyings", p.nvar + 1);
        p.var_out[p.nvar] = p.vs->sh.zw_reg, p.var_flat[p.nvar] = false, ++p.nvar;
    }
    if (p.fs->opt.point_smooth) {
        if (p.nvar >= kMaxVaryings || p.nvar >= g_lim.varyings) return decline(self, "varyings", p.nvar + 1);
        p.var_pcoord[p.nvar] = true, p.sprite = true, p.var_out[p.nvar] = p.pos_reg, p.var_flat[p.nvar] = false, ++p.nvar;
    }
    // then the clip distances the FS kills by
    for (uint8_t n = 0; n < 2; ++n) {
        if (!(p.fs->sh.clip_extra >> n & 1)) continue;
        if (p.nvar >= kMaxVaryings || p.nvar >= g_lim.varyings) return decline(self, "varyings", p.nvar + 1);
        const int32_t out = find(S::Sem::kClipDist, n);
        if (out < 0) return decline(self, "clip distances the vertex shader does not write");
        p.var_out[p.nvar] = p.vs->sh.out_reg[static_cast<uint32_t>(out)], p.var_flat[p.nvar] = false, p.var_pcoord[p.nvar] = false, ++p.nvar;
    }
    // Each slot takes the FS output of its index; none at all leaves the components unwritten
    uint32_t outs = 0;
    for (uint32_t k = 0; k < p.ncolor; ++k) {
        p.color_out[k] = -1;
        for (uint32_t o = 0; o < fs_ir.outputs.size(); ++o)
            if (fs_ir.outputs[o].sem == S::Sem::kColor && fs_ir.outputs[o].index == p.color_idx[k])
                p.color_out[k] = p.fs->sh.out_reg[o];
        outs += p.color_out[k] >= 0;
    }
    if (outs && outs != p.ncolor) return decline(self, "render target without a fragment shader output");
    // The VS point size is one more output after the varyings
    p.psize_reg = -1;
    for (uint32_t o = 0; p.prim == r3::kPrimPoints && (st.rs.flags & abi::kPipeRsProgPointSize) && o < vs_ir.outputs.size(); ++o)
        if (vs_ir.outputs[o].sem == S::Sem::kPointSize) p.psize_reg = p.vs->sh.out_reg[o];
    if (p.nvar + 1 + (p.psize_reg >= 0) > 16) return decline(self, "VS outputs", p.nvar + 2);
    return true;
}

abi::PipeTexTarget tex_target(S::TexTarget t) {
    using T = abi::PipeTexTarget;
    switch (t) {
    case S::TexTarget::k1D: case S::TexTarget::kShadow1D: return T::k1D;
    case S::TexTarget::k3D: return T::k3D;
    case S::TexTarget::kCube: case S::TexTarget::kShadowCube: return T::kCube;
    case S::TexTarget::k1DArray: case S::TexTarget::kShadow1DArray: return T::k1DArray;
    case S::TexTarget::k2DArray: case S::TexTarget::kShadow2DArray: return T::k2DArray;
    case S::TexTarget::kRect: case S::TexTarget::kShadowRect: return T::kRect;
    default: return T::k2D;
    }
}

bool shadow(S::TexTarget t) {
    using TT = S::TexTarget;
    return t == TT::kShadow1D || t == TT::kShadow2D || t == TT::kShadowCube || t == TT::kShadow2DArray ||
           t == TT::kShadow1DArray || t == TT::kShadowRect || t == TT::kShadowCubeArray;
}

// Polygon stipple textures by their rows: row y & 31 of the window has bit 31 - (x & 31) of pattern row y, or of row
// h - 1 - y counted from the bottom (GL 2.1 section 3.5.6); kept for the driver's life, one per pattern and placement
struct StippleTex {
    uint32_t rows[32];
    Bo bo;
};
gpu::Vec<StippleTex> g_stipple;

P::Texture stipple_texture() {
    P::Texture t;
    t.fmt = abi::PipeFmt::kB8G8R8A8Unorm, t.target = abi::PipeTexTarget::k2D, t.driver_layout = true;
    t.width = t.height = 32, t.levels = 1;
    return t;
}

const Bo* stipple_tex(const Device& d, const P::State& st, uint32_t height) {
    const bool lower = st.rs.flags & abi::kPipeRsFragCoordLowerLeft;
    uint32_t rows[32];
    for (uint32_t y = 0; y < 32; ++y) rows[y] = st.rs.poly_stipple[lower ? (height - 1 - y) & 31u : y];
    for (const StippleTex& s : g_stipple)
        if (!__builtin_memcmp(s.rows, rows, sizeof(rows))) return &s.bo;
    StippleTex s;
    __builtin_memcpy(s.rows, rows, sizeof(rows));
    TexLayout l;
    if (!tex_layout(d.id, stipple_texture(), l) || !bo_alloc(*g_pipe.dev, static_cast<uint32_t>(l.size), s.bo)) return nullptr;
    for (uint32_t y = 0; y < 32; ++y)
        for (uint32_t x = 0; x < 32; ++x) {
            const uint32_t v = rows[y] >> (31 - x) & 1u ? 0xffffffffu : 0u;
            __builtin_memcpy(s.bo.cpu + l.off[0] + pixel_offset(l.lv[0], x, y), &v, 4);
        }
    if (!g_stipple.push(s)) return bo_free(*g_pipe.dev, s.bo), nullptr;
    return &g_stipple[g_stipple.size() - 1].bo;
}

// What the shaders do for the TE on the bound textures
void tex_fixes(const Device& d, const P::State& st, const S::Module& m, uint32_t stage, CgOptions& o) {
    for (const S::Sampler& smp : m.samplers)
        if (smp.unit < P::kMaxUnits && st.tex[stage][smp.unit].bound()) o.tex[smp.unit] = tex_fix(d.id, st.tex[stage][smp.unit]);
}

// A copy in one piece of split target t that the TE reads: the RS fills its padded rows, the TE samples
// the target's size; supertiled where t and the TE are, else tiled
bool sample_copy(const Device& d, abi::PipeFmt fmt, const Target& t, Target& c, TexLayout& l) {
    for (uint32_t i = super(t.s.tiling) ? 0 : 1; i < 2; ++i) {
        const Tiling k = i ? Tiling::kTiled : Tiling::kSuperTiled;
        c = Target{};
        if (!surf_init(c.s, k, t.s.cpp, t.s.width, t.s.padded_h, 1, true) || c.s.padded_w > t.s.padded_w) continue;
        c.fmt = t.fmt, c.depth = t.depth, c.d24 = t.d24, c.meta = false, c.bytes = c.s.size;
        if (target_tex_layout(d.id, fmt, c.s, l)) return true;
    }
    return false;
}

// The split copy of image img the PE writes in its place; the RS copies both ways over the image's padded size,
// whole rows of the split layout's tiles
bool detour(const Device& d, const Target& img, Target& t) {
    const uint32_t pipes = d.id.pixel_pipes;
    if (img.s.padded_w % rs::kWidthAlign || img.s.padded_h % (4 * pipes)) return false;
    const Tiling k = super(img.s.tiling) && img.s.padded_h % (64 * pipes) == 0 ? Tiling::kMultiSuperTiled : Tiling::kMultiTiled;
    t = Target{};
    if (!surf_init(t.s, k, img.s.cpp, img.s.padded_w, img.s.padded_h, pipes, true) || t.s.padded_h != img.s.padded_h) return false;
    t.s.width = img.s.width, t.s.height = img.s.height;
    t.fmt = img.fmt, t.pe_fmt = img.pe_fmt, t.swap_rb = img.swap_rb, t.depth = img.depth, t.d24 = img.d24;
    t.meta = false, t.bytes = t.s.size;
    return true;
}

// Samplers of both stages: textures in the driver's layout, or colour targets and depth targets in a layout the TE reads
// (split targets through a copy); the spare units of TXF with the texture of their sampler unit
bool plan_textures(FbDev* self, const Device& d, const P::State& st, Plan& p) {
    p.ntex = 0;
    auto add = [&](uint32_t hw, const P::TexBinding& b, uint32_t fix) {
        if (p.ntex >= te::kNUnits) return decline(self, "texture unit", hw);
        if (b.tex.samples > 1) return decline(self, "multisampled texture");
        if (b.tex.stencil) return decline(self, "stencil view");
        TexUse& u = p.tex[p.ntex];
        u = TexUse{};
        TexLayout l;
        if (b.tex.driver_layout) {
            if (!tex_layout(d.id, b.tex, l) || b.tex.mem.size < l.size) return decline(self, "texture layout");
            u.bytes = l.size;
        } else if ((b.tex.driver_zs || (b.tex.tiling & ~0xffu) == kTilingTag) && b.tex.levels == 1 &&
                   (b.tex.target == abi::PipeTexTarget::k2D || b.tex.target == abi::PipeTexTarget::kRect)) {
            P::Surface s;
            s.mem = b.tex.mem, s.fmt = b.tex.fmt, s.width = b.tex.width, s.height = b.tex.height, s.tiling = b.tex.tiling;
            s.driver_zs = b.tex.driver_zs;
            if (!target_of(s, b.tex.driver_zs, u.tgt)) return decline(self, "render target in a layout the TE cannot read");
            if (multi(u.tgt.s.tiling)) {
                u.src = u.tgt, u.copy = true;
                if (!reachable(u.src.off, u.src.bytes)) return decline(self, "display memory not mapped");
                if (!sample_copy(d, b.tex.fmt, u.src, u.tgt, l)) return decline(self, "split render target without a copy the TE reads");
            } else if (!target_tex_layout(d.id, b.tex.fmt, u.tgt.s, l)) {
                return decline(self, "render target in a layout the TE cannot read");
            }
            u.target = true, u.bytes = u.tgt.bytes;
        } else {
            return decline(self, "linear texture");
        }
        const uint32_t gpu = u.target ? u.tgt.gpu : gpu_addr(b.tex.mem.vram);
        if (const char* why = tex_state(d.id, b, l, gpu, fix, u.s)) return decline(self, why);
        u.hw = hw, u.off = u.target ? u.tgt.off : b.tex.mem.vram;
        if (!u.copy && !reachable(u.off, u.bytes)) return decline(self, "display memory not mapped");
        ++p.ntex;
        return true;
    };
    for (uint32_t pass = 0; pass < 2; ++pass) {
        const uint32_t stage = pass ? P::kStageFs : 0u, base = pass ? 0 : g_lim.vs_sampler_base;
        const S::Module& m = pass ? *st.fs_ir : *st.vs_ir;
        const Variant& v = *(pass ? p.fs : p.vs);
        for (const S::Sampler& smp : m.samplers) {
            const uint32_t hw = smp.unit + base;
            bool seen = false;
            for (uint32_t i = 0; i < p.ntex; ++i) seen |= p.tex[i].hw == hw;
            if (seen) continue;
            if (smp.unit >= P::kMaxUnits) return decline(self, "texture unit", smp.unit);
            const P::TexBinding& b = st.tex[stage][smp.unit];
            if (!b.bound()) return decline(self, "texture unit without a texture", smp.unit);
            if (b.tex.target != tex_target(smp.target)) return decline(self, "texture target", static_cast<uint32_t>(b.tex.target));
            if (b.samp.compare != abi::kPipeNone && !shadow(smp.target)) return decline(self, "comparison without a shadow sampler");
            if (!add(hw, b, v.opt.tex[smp.unit])) return false;
        }
        // The polygon stipple: a 32 x 32 texture of the pattern rows, repeated, nearest
        if (pass && v.sh.stipple_unit != Shader::kNoReg) {
            if (p.ntex >= te::kNUnits) return decline(self, "texture unit", v.sh.stipple_unit);
            const Bo* bo = stipple_tex(d, st, p.height);
            if (!bo) return decline(self, "out of memory for the polygon stipple");
            TexUse& u = p.tex[p.ntex];
            u = TexUse{};
            P::TexBinding b;
            b.tex = stipple_texture();
            b.samp.min = b.samp.mag = abi::PipeFilter::kNearest, b.samp.mip = abi::PipeMipFilter::kNone;
            b.samp.wrap[0] = b.samp.wrap[1] = abi::PipeWrap::kRepeat;
            TexLayout l;
            if (!tex_layout(d.id, b.tex, l)) return decline(self, "texture layout");
            if (const char* why = tex_state(d.id, b, l, bo->gpu, 0, u.s)) return decline(self, why);
            u.hw = v.sh.stipple_unit, ++p.ntex;
        }
        // TXF: nearest texels and levels, no bias, the whole LOD range
        for (const Shader::Fetch& f : v.sh.fetch) {
            P::TexBinding b = st.tex[stage][f.unit];
            b.samp = P::Sampler{};
            b.samp.min = b.samp.mag = abi::PipeFilter::kNearest, b.samp.mip = abi::PipeMipFilter::kNearest;
            b.samp.wrap[0] = b.samp.wrap[1] = b.samp.wrap[2] = abi::PipeWrap::kClampToEdge;
            b.samp.min_lod = 0.0f, b.samp.cube_faces = true;
            // the shader applies the swizzle where it does for the unit
            if (!add(f.tex_id, b, v.opt.tex[f.unit] & (kTexSwizzle | 0xfffu))) return false;
        }
    }
    return true;
}

// The component mask as the PE stores it: R and B change places for R/B ordered targets
uint32_t pe_mask(uint32_t m, bool swap) { return swap ? (m & 0xau) | (m & 1u) << 2 | (m & 4u) >> 2 : m; }

const P::Blend& blend_of(const P::State& st, const Plan& p) { return st.blend[p.has_color ? p.color_idx[0] : 0]; }

// Before HALTI5 the targets share the first one's blending, component mask and logic op (Mesa etnaviv_blend.c:131-232
// writes per-target states only through the HALTI5 PE_HALTI5_RT_* states) and its 8-bit constant colour
bool shared_blend(FbDev* self, const P::State& st, const Plan& p) {
    using B = abi::PipeBlendFactor;
    const P::Blend& a = blend_of(st, p);
    auto konst = [](B f) { return f == B::kConstColor || f == B::kOneMinusConstColor; };
    const bool kc = a.enable && !a.logic && (konst(a.src_rgb) || konst(a.dst_rgb)) && st.blend_color[0] != st.blend_color[2];
    for (uint32_t k = 1; k < p.ncolor; ++k) {
        const P::Blend& b = st.blend[p.color_idx[k]];
        bool same = a.enable == b.enable && a.logic == b.logic && (!a.logic || a.logic_op == b.logic_op);
        same &= pe_mask(a.color_mask & 0xfu, p.color[0].swap_rb) == pe_mask(b.color_mask & 0xfu, p.color[k].swap_rb);
        if (a.enable && !a.logic)
            same &= a.src_rgb == b.src_rgb && a.dst_rgb == b.dst_rgb && a.eq_rgb == b.eq_rgb && a.src_a == b.src_a &&
                    a.dst_a == b.dst_a && a.eq_a == b.eq_a;
        if (!same) return decline(self, "render targets with different blend states or masks");
        if (kc && p.color[k].swap_rb != p.color[0].swap_rb) return decline(self, "constant colour for R/B and B/R ordered targets");
    }
    return true;
}

bool plan(FbDev* self, const P::State& st, const P::Draw& dr, Plan& p, bool line = false) {
    const Device& d = *g_pipe.dev;
    if (d.id.has(Feat::kBltEngine)) return decline(self, "BLT engine cores are not implemented");
    if (d.id.has(Feat::kInstructionCache)) return decline(self, "instruction cache cores are not implemented");
    if (!st.vs || !st.fs || !st.vs_ir || !st.fs_ir || st.gs || st.tcs || st.tes || st.ff) return decline(self, "shader stages");
    switch (dr.prim) {
    case abi::PipePrim::kPoints: p.prim = r3::kPrimPoints; break;
    case abi::PipePrim::kLines: p.prim = r3::kPrimLines; break;
    case abi::PipePrim::kLineStrip: p.prim = r3::kPrimLineStrip; break;
    case abi::PipePrim::kLineLoop:
        if (!d.id.has(Feat::kLineLoop)) return decline(self, "line loop without LINE_LOOP");
        p.prim = r3::kPrimLineLoop;
        break;
    case abi::PipePrim::kTriangles: p.prim = r3::kPrimTriangles; break;
    case abi::PipePrim::kTriangleStrip: p.prim = r3::kPrimStrip; break;
    case abi::PipePrim::kTriangleFan: p.prim = r3::kPrimFan; break;
    default: return decline(self, "primitive type", static_cast<uint32_t>(dr.prim));
    }
    // the quads of smooth lines are lines to everything but the PA: no culling, offset or back faces
    p.line = line, p.quads = line && p.prim == r3::kPrimStrip;
    const bool tris = p.prim >= r3::kPrimTriangles && p.prim <= r3::kPrimFan && !p.quads, points = p.prim == r3::kPrimPoints;
    // The FE takes the indices of whole primitives (UNVERIFIED): restarts may shift the last partial one into a whole;
    // DRAW_INSTANCED (HALTI2) counts the indices
    const uint32_t per = p.prim == r3::kPrimLines ? 2 : p.prim == r3::kPrimTriangles ? 3 : 1;
    if (dr.indexed && st.ib.restart_fits() && dr.count % per && !d.id.has(Feat::kHalti2))
        return decline(self, "restarted list ending in a partial primitive", dr.count);
    if (tris && (st.rs.poly_front != abi::PipePolyMode::kFill || st.rs.poly_back != abi::PipePolyMode::kFill))
        return decline(self, "polygon mode");
    // Points and lines are front facing (the shaders' front face, the stencil state); smooth points cover by the
    // shader, smooth and stippled lines are segments of U::line_vs() (draw())
    p.tris = tris, p.smooth = points && (st.rs.flags & abi::kPipeRsPointSmooth);
    // GL rounds aliased line widths; wide lines need WIDE_LINE without the blob's triangle emulation
    p.line_width = __builtin_rintf(st.rs.line_width) > 1.0f ? __builtin_rintf(st.rs.line_width) : 1.0f;
    p.line_width = p.line_width < kMaxPointSize ? p.line_width : kMaxPointSize;
    p.wide = d.id.has(Feat::kWideLine) && !d.id.has(Feat::kWidelineTriangleEmu);
    if (!tris && !points && !p.quads && p.line_width != 1.0f && !p.wide) return decline(self, "wide lines");
    p.point_size = st.rs.point_size < 1.0f ? 1.0f : st.rs.point_size < kMaxPointSize ? st.rs.point_size : kMaxPointSize;
    if (p.smooth) p.point_size += 2.0f;
    if (st.so.nbuf || st.count_prims || st.count_stats || st.count_samples || st.gfx_stores)
        return decline(self, "queries, stream output or stores");
    if (P::target_samples(st) != 1 && !d.id.has(Feat::kMsaa)) return decline(self, "multisampling");
    if (st.ms.alpha_to_coverage || st.ms.alpha_to_one || st.ms.per_sample(P::target_samples(st)))
        return decline(self, "alpha to coverage, alpha to one or sample shading");
    if (st.views > 1) return decline(self, "viewports");
    if (st.ncolor > g_lim.rts) return decline(self, "render targets", st.ncolor);
    constexpr uint32_t kRsOff = abi::kPipeRsDiscard;
    if (st.rs.flags & kRsOff) return decline(self, "raster state", st.rs.flags & kRsOff);
    if (st.rs.offset_clamp != 0.0f) return decline(self, "polygon offset clamp");
    if (st.ds.bounds) return decline(self, "depth bounds");
    if (st.blend[0].dual_source()) return decline(self, "dual source blending");
    if (st.stencil.valid()) return decline(self, "separate stencil target");
    if (reads_frag_coord(*st.fs_ir) && ((st.rs.flags & abi::kPipeRsFragCoordLowerLeft) || st.rs.coord_row != abi::kPipeNone))
        return decline(self, "FragCoord counted from the bottom");
    if (dr.indexed) {
        const uint32_t ib = st.ib.index_bytes;
        if (ib != 1 && ib != 2 && ib != 4) return decline(self, "index size", ib);
        if (ib == 4 && !d.id.has(Feat::kIndices32)) return decline(self, "32-bit indices");
        if (st.ib.restart_fits() && !d.id.has(Feat::kHalti0)) return decline(self, "primitive restart");
    }
    p.width = p.height = ~0u;
    const bool split = multi(target_tiling(d));
    p.ncolor = 0;
    for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) {
        if (!st.color[i].valid()) continue;
        Target& t = p.color[p.ncolor];
        if (!target_of(st.color[i], false, t)) return decline(self, "colour target not in the driver's layout");
        if (split && !multi(t.s.tiling)) {
            p.img[p.ncolor] = t, p.detours |= 1u << p.ncolor;
            if (!detour(d, p.img[p.ncolor], t)) return decline(self, "texture level the RS cannot copy to the split layout");
        }
        if (p.ncolor && t.s.stride > 0xffffu) return decline(self, "render target stride", t.s.stride);
        if (p.ncolor && t.samples != p.samples) return decline(self, "targets of other sample counts");
        p.samples = t.samples;
        p.color_idx[p.ncolor++] = static_cast<uint8_t>(i);
        const uint32_t w = t.s.width / ms_x(t.samples), h = t.s.height / ms_y(t.samples);
        p.width = w < p.width ? w : p.width, p.height = h < p.height ? h : p.height;
    }
    p.has_color = p.ncolor != 0;
    if (!shared_blend(self, st, p)) return false;
    if (st.zs.valid()) {
        if (!target_of(st.zs, true, p.zs)) return decline(self, "depth target not in the driver's layout");
        if (split && !multi(p.zs.s.tiling)) {
            p.img[P::kMaxTargets] = p.zs, p.detours |= 1u << P::kMaxTargets;
            if (!detour(d, p.img[P::kMaxTargets], p.zs)) return decline(self, "texture level the RS cannot copy to the split layout");
        }
        if (p.ncolor && p.zs.samples != p.samples) return decline(self, "targets of other sample counts");
        p.has_zs = true, p.samples = p.zs.samples;
        const uint32_t w = p.zs.s.width / ms_x(p.samples), h = p.zs.s.height / ms_y(p.samples);
        p.width = w < p.width ? w : p.width, p.height = h < p.height ? h : p.height;
    }
    if (!p.has_color && !p.has_zs) return decline(self, "no render target");
    // GL rasterizes multisampled lines and points as rectangles and circles over the samples (GL 4.6 sections 14.4.3,
    // 14.5.4); with multisample rasterization off every sample takes the coverage at the pixel centre (14.3.1)
    p.ms_raster = p.samples > 1 && (st.rs.flags & abi::kPipeRsMultisample);
    if (p.samples == 2 && d.id.has(Feat::kSmallMsaa)) return decline(self, "2x multisampling on SMALL_MSAA");
    if (p.ms_raster && !p.tris) return decline(self, "lines and points on multisampled targets");
    CgOptions vo, fo;
    vo.clip_halfz = !(st.rs.flags & abi::kPipeRsClipHalfZ);
    for (uint32_t k = 0; k < p.ncolor; ++k) fo.swap_rb |= static_cast<uint8_t>(p.color[k].swap_rb ? 1u << p.color_idx[k] : 0u);
    vo.uniform_inputs = constant_inputs(st, *st.vs_ir, p);
    fo.two_side = p.tris && (st.rs.flags & abi::kPipeRsTwoSide) && reads(*st.fs_ir, S::Sem::kColor);
    if (p.prim == r3::kPrimPoints && (st.rs.flags & abi::kPipeRsProgPointSize)) vo.psize_max = kMaxPointSize;
    if (p.smooth) vo.psize_add = 2.0f, fo.point_smooth = true;
    vo.depth_clamp = fo.depth_clamp = st.rs.flags & abi::kPipeRsDepthClamp;
    fo.clip = static_cast<uint8_t>(st.rs.clip_mask);
    fo.depth_offset = fo.depth_clamp && p.tris && (st.rs.flags & abi::kPipeRsOffsetFill);
    fo.stipple = p.tris && (st.rs.flags & abi::kPipeRsPolyStipple);
    fo.face_front = !p.tris && reads(*st.fs_ir, S::Sem::kFrontFace);
    fo.pcoord_flip = p.prim == r3::kPrimPoints && (st.rs.flags & abi::kPipeRsPointSpriteLowerLeft) && reads(*st.fs_ir, S::Sem::kPointCoord);
    fo.front_ccw = (fo.two_side || (p.tris && reads(*st.fs_ir, S::Sem::kFrontFace))) && (st.rs.flags & abi::kPipeRsFrontCcw);
    tex_fixes(d, st, *st.vs_ir, 0, vo), tex_fixes(d, st, *st.fs_ir, P::kStageFs, fo);
    p.vs = variant(*obj(st.vs), *st.vs_ir, vo);
    p.fs = p.vs ? variant(*obj(st.fs), *st.fs_ir, fo) : nullptr;
    if (!p.vs || !p.fs) return decline(self, "out of memory");
    if (p.vs->why) return decline(self, p.vs->why);
    if (p.fs->why) return decline(self, p.fs->why);
    const uint32_t vn = p.vs->sh.instructions(), pn = p.fs->sh.instructions();
    if (d.id.instruction_count > 256 ? vn + pn > d.id.instruction_count : vn > 256 || pn > 256)
        return decline(self, "shader instructions", vn + pn);
    if (!plan_vertex(self, d, st, dr, *st.vs_ir, p) || !plan_varyings(self, st, *st.vs_ir, *st.fs_ir, p)) return false;
    if (!plan_textures(self, d, st, p)) return false;
    // Everything the GPU reads or writes has to be mapped
    for (uint32_t i = 0; i < p.nstream; ++i)
        if (!p.streams[i].gpu && !p.streams[i].ident && !reachable(p.streams[i].off, p.streams[i].bytes))
            return decline(self, "display memory not mapped");
    if (dr.indexed && !reachable(st.ib.mem.vram, st.ib.mem.size)) return decline(self, "display memory not mapped");
    // storage buffers the shaders load from (LOAD has no bounds, UNVERIFIED)
    for (uint32_t g = 0; g < 2; ++g) {
        const Shader& sh = g ? p.fs->sh : p.vs->sh;
        for (uint32_t i = 0; i < sh.drv.size(); ++i) {
            if (sh.drv[i].kind != Shader::kDrvSbufAddr) continue;
            const P::Mem& m = st.gfx_sbuf[g][sh.drv[i].unit];
            if (!m.size) return decline(self, "storage buffer unbound", sh.drv[i].unit);
            if (!reachable(m.vram, m.size)) return decline(self, "display memory not mapped");
        }
    }
    for (uint32_t k = 0; k < p.ncolor; ++k) {
        const Target& x = (p.detours >> k & 1) ? p.img[k] : p.color[k];
        if (!reachable(x.off, x.bytes)) return decline(self, "display memory not mapped");
    }
    const Target& zimg = (p.detours >> P::kMaxTargets & 1) ? p.img[P::kMaxTargets] : p.zs;
    if (p.has_zs && !reachable(zimg.off, zimg.bytes)) return decline(self, "display memory not mapped");
    const abi::PipeCull cull = st.rs.cull;
    p.nothing = !r3::prims_of(p.prim, dr.count) || (tris && cull == abi::PipeCull::kFrontAndBack) ||
                (st.scissor_en && (!st.scissor.w || !st.scissor.h || st.scissor.x >= p.width || st.scissor.y >= p.height));
    return true;
}

uint32_t blend_factor(abi::PipeBlendFactor f) {
    using B = abi::PipeBlendFactor;
    switch (f) {
    case B::kZero: return 0;
    case B::kOne: return 1;
    case B::kSrcColor: return 2;
    case B::kOneMinusSrcColor: return 3;
    case B::kSrcAlpha: return 4;
    case B::kOneMinusSrcAlpha: return 5;
    case B::kDstAlpha: return 6;
    case B::kOneMinusDstAlpha: return 7;
    case B::kDstColor: return 8;
    case B::kOneMinusDstColor: return 9;
    case B::kSrcAlphaSaturate: return 10;
    case B::kConstAlpha: return 11;
    case B::kOneMinusConstAlpha: return 12;
    case B::kConstColor: return 13;
    default: return 14; // kOneMinusConstColor
    }
}

// GL order to the PE's ROP2 order (M state_3d.xml LOGIC_OP)
constexpr uint8_t kLogicOps[16] = {0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15};

uint32_t stencil_ops(const P::Stencil& s) {
    return static_cast<uint32_t>(s.func) | static_cast<uint32_t>(s.zpass) << 4 | static_cast<uint32_t>(s.fail) << 8 |
           static_cast<uint32_t>(s.zfail) << 12;
}

// Uniforms of one stage: its constant buffers, then the compiler's immediates
bool uniforms(const P::State& st, const S::Module& ir, const Shader& sh, uint32_t stage, gpu::Vec<uint32_t>& u,
              const uint32_t* cs_groups = nullptr) {
    if (!u.resize(uint64_t{sh.uniforms} * 4)) return false;
    for (uint32_t& w : u) w = 0;
    for (uint32_t i = 0; i < ir.cbufs.size() && i < sh.cbuf_base.size(); ++i) {
        const uint32_t binding = ir.cbufs[i].binding;
        if (binding >= P::kMaxCbufs) return false;
        const P::CBuf& cb = st.cb[stage][binding];
        uint64_t bytes = cb.cpu ? cb.bytes : cb.mem.size;
        const uint64_t room = (uint64_t{sh.uniforms} - sh.cbuf_base[i]) * 16, decl = uint64_t{ir.cbufs[i].vec4s} * 16;
        bytes = bytes < decl ? bytes : decl;
        bytes = bytes < room ? bytes : room;
        const uint8_t* src = cb.cpu ? cb.cpu : (bytes ? cpu_of(cb.mem.vram, bytes) : nullptr);
        if (bytes && !src) return false;
        if (bytes) __builtin_memcpy(&u[uint64_t{sh.cbuf_base[i]} * 4], src, bytes);
    }
    uint32_t k = sh.in_uniform_base;
    for (uint32_t i = 0; i < ir.inputs.size() && i < sh.in_reg.size(); ++i) {
        if (sh.in_reg[i] != Shader::kNoReg) continue;
        // the inputs of a segment's end read the current values of the start's
        const uint32_t loc = ir.inputs[i].index & ~uint32_t{U::kLineEndLoc};
        if (loc >= P::kMaxAttribs || uint64_t{k} * 4 + 4 > u.size()) return false;
        for (uint32_t c = 0; c < 4; ++c) u[uint64_t{k} * 4 + c] = st.attrib_value[loc][c];
        ++k;
    }
    for (uint32_t i = 0; i < sh.imm.size() && uint64_t{sh.imm_base} * 4 + i < u.size(); ++i) u[uint64_t{sh.imm_base} * 4 + i] = sh.imm[i];
    // The texture of each driver uniform's unit: the TXS sizes at the base level, or the scale of unnormalized coordinates
    for (uint32_t i = 0; i < sh.drv.size(); ++i) {
        uint32_t* w = &u[(uint64_t{sh.drv_base} + i) * 4];
        if (sh.drv[i].kind == Shader::kDrvSbufAddr) {
            const P::Mem& m = stage == P::kStageCs ? st.sbuf[sh.drv[i].unit] : st.gfx_sbuf[stage][sh.drv[i].unit];
            w[0] = gpu_addr(m.vram);
            continue;
        }
        if (sh.drv[i].kind == Shader::kDrvNumGroups) {
            if (cs_groups) w[0] = cs_groups[0], w[1] = cs_groups[1], w[2] = cs_groups[2];
            continue;
        }
        if (sh.drv[i].kind == Shader::kDrvLocalSize) {
            w[0] = sh.local_size[0], w[1] = sh.local_size[1], w[2] = sh.local_size[2];
            w[3] = sh.local_size[0] * sh.local_size[1];
            continue;
        }
        const P::TexBinding& b = st.tex[stage][sh.drv[i].unit];
        const P::Texture& t = b.tex;
        using T = abi::PipeTexTarget;
        const uint32_t base = t.base_level < t.levels ? t.base_level : t.levels - 1;
        const uint32_t last = t.max_level < t.levels - 1 ? t.max_level : t.levels - 1;
        const uint32_t tw = t.width >> base ? t.width >> base : 1, th = t.height >> base ? t.height >> base : 1;
        const uint32_t td = t.depth >> base ? t.depth >> base : 1;
        if (sh.drv[i].kind == Shader::kDrvTexScale) {
            w[0] = fbits(1.0f / static_cast<float>(tw)), w[1] = fbits(1.0f / static_cast<float>(th));
            continue;
        }
        if (sh.drv[i].kind == Shader::kDrvDepth) {
            // the viewport's depth transform of the clip range and its range
            const float n = st.vp.znear, f = st.vp.zfar, half = (st.rs.flags & abi::kPipeRsClipHalfZ) ? 1.0f : 0.5f;
            w[0] = fbits((f - n) * half), w[1] = fbits(half == 1.0f ? n : (n + f) * 0.5f);
            w[2] = fbits(n < f ? n : f), w[3] = fbits(n < f ? f : n);
            continue;
        }
        if (sh.drv[i].kind == Shader::kDrvDepthOffset) {
            const bool d16 = st.zs.valid() && st.zs.fmt == abi::PipeFmt::kZ16Unorm;
            w[0] = fbits(st.rs.offset_factor), w[1] = fbits(st.rs.offset_units * (d16 ? 2.0f / 65536.0f : 2.0f / 16777216.0f));
            continue;
        }
        if (sh.drv[i].kind == Shader::kDrvTexDims) {
            w[0] = fbits(static_cast<float>(tw)), w[1] = fbits(static_cast<float>(th)), w[2] = fbits(static_cast<float>(td));
            w[3] = fbits(b.samp.mip != abi::PipeMipFilter::kNone && last > base ? static_cast<float>(last - base) : 0.0f);
            continue;
        }
        if (sh.drv[i].kind == Shader::kDrvTexLod) {
            w[0] = fbits(b.samp.lod_bias), w[1] = fbits(b.samp.min_lod), w[2] = fbits(b.samp.max_lod);
            continue;
        }
        if (sh.drv[i].kind == Shader::kDrvBorder) {
            // the texture's swizzle applied to the colour as a texel of the format
            float bc[4];
            P::fmt_border(t.fmt, b.samp.border, bc);
            for (uint32_t c = 0; c < 4; ++c) {
                const uint8_t sel = t.swizzle[c];
                w[c] = fbits(sel <= abi::kPipeSwzA ? bc[sel] : sel == abi::kPipeSwz0 ? 0.0f : 1.0f);
            }
            continue;
        }
        w[0] = tw, w[3] = (last > base ? last : base) - base + 1;
        w[1] = t.target == T::k1DArray ? P::view_layers(t) : t.target == T::k1D ? 0 : th;
        w[2] = t.target == T::k3D ? td : t.target == T::k2DArray ? P::view_layers(t) : 0;
    }
    return true;
}

void emit_shaders(Cmds& c, const Device& d, const Plan& p, const gpu::Vec<uint32_t>& vu, const gpu::Vec<uint32_t>& pu) {
    const Shader &vs = p.vs->sh, &ps = p.fs->sh;
    const uint32_t vn = vs.instructions(), pn = ps.instructions();
    if (d.id.instruction_count > 256) {
        // One instruction memory: the VS from 0, the PS behind it; PCs count from the start of each range
        c.states(r3::kUnifiedCode, vs.code.data(), vn * 4);
        c.states(r3::kUnifiedCode + vn * 16, ps.code.data(), pn * 4);
        c.state(r3::kVsRange, (vn - 1) << 16);
        c.state(r3::kPsRange, (vn + pn - 1) << 16 | vn);
    } else {
        c.states(r3::kVsCode, vs.code.data(), vn * 4);
        c.states(r3::kPsCode, ps.code.data(), pn * 4);
    }
    if (d.id.has(Feat::kHalti1)) {
        c.state(r3::kVsUniformBase, 0), c.state(r3::kPsUniformBase, g_lim.uniforms);
        if (!vu.empty()) c.states(r3::kUnifiedUniforms, vu.data(), static_cast<uint32_t>(vu.size()));
        if (!pu.empty()) c.states(r3::kUnifiedUniforms + g_lim.uniforms * 16, pu.data(), static_cast<uint32_t>(pu.size()));
    } else {
        if (!vu.empty()) c.states(r3::kVsUniforms, vu.data(), static_cast<uint32_t>(vu.size()));
        if (!pu.empty()) c.states(r3::kPsUniforms, pu.data(), static_cast<uint32_t>(pu.size()));
    }
    c.state(r3::kVsEnd, vn), c.state(r3::kVsStart, 0), c.state(r3::kPsEnd, pn), c.state(r3::kPsStart, 0);
    c.state(r3::kVsTemps, vs.temps);
    // Multisampling adds a PS input and a temp (Mesa etnaviv_shader.c:309-316)
    const uint32_t ms = p.samples > 1 ? 1 : 0, ntemps = ps.temps + ms > p.nvar + 1 + ms ? ps.temps + ms : p.nvar + 1 + ms;
    c.state(r3::kPsTemps, ntemps);
    uint32_t in[4] = {}, out[4] = {};
    for (uint32_t i = 0; i < p.nelem; ++i) in[i / 4] |= uint32_t{p.in_reg[i]} << (8 * (i % 4));
    out[0] = p.pos_reg;
    for (uint32_t i = 0; i < p.nvar; ++i) out[(i + 1) / 4] |= uint32_t{p.var_out[i]} << (8 * ((i + 1) % 4));
    const uint32_t nout = p.nvar + 1 + (p.psize_reg >= 0);
    if (p.psize_reg >= 0) out[(p.nvar + 1) / 4] |= static_cast<uint32_t>(p.psize_reg) << (8 * ((p.nvar + 1) % 4));
    c.states(r3::kVsInput, in, 4);
    c.states(r3::kVsOutput, out, 4);
    c.state(r3::kVsInputCount, p.nelem | 1u << 8);
    c.state(r3::kVsOutputCount, nout);
    c.state(r3::kPsInputCount, (p.nvar + 1 + (p.samples > 1 ? 1 : 0)) | 31u << 8);
    // Output registers of the slots, SATURATE_RTn (unorm targets) and RT_COUNT; NORMAL output modes
    uint32_t outr[2] = {}, ctl = 2;
    for (uint32_t k = 0; k < p.ncolor; ++k) {
        const uint32_t r = p.color_out[k] >= 0 ? static_cast<uint32_t>(p.color_out[k]) : 0u;
        outr[k / 4] |= r << (8 * (k % 4));
        if (k < 4) ctl |= 2u << k;
        else outr[1] |= 0x80u << (8 * (k - 4));
    }
    ctl |= (p.ncolor ? p.ncolor - 1 : 0) << 8;
    c.state(r3::kPsOutput, outr[0]);
    if (g_lim.rts == 8) c.state(r3::kPsOutput2, outr[1]);
    c.state(r3::kPsControl, ctl);
    if (g_lim.rts > 1) c.state(r3::kPsControlExt, 0);
}

uint32_t stream_base_reg(const Device& d, uint32_t i) {
    return d.id.has(Feat::kHalti2) ? r3::kNfeStreamBase + 4 * i : d.id.stream_count > 1 ? r3::kStreamBases + 4 * i : r3::kStreamBase;
}

void emit_vertex(Cmds& c, const Device& d, const P::State& st, const P::Draw& dr, const Plan& p, const uint32_t* base) {
    c.states(r3::kVertexElement, p.elem, p.nelem);
    for (uint32_t i = 0; i < p.nstream; ++i) {
        const uint32_t stride = p.streams[i].stride;
        c.state(stream_base_reg(d, i), base[i]);
        if (d.id.has(Feat::kHalti2)) {
            c.state(r3::kNfeStreamControl + 4 * i, stride);
            c.state(r3::kNfeStreamDivisor + 4 * i, p.native ? p.streams[i].divisor : 0u);
        } else {
            c.state(d.id.stream_count > 1 ? r3::kStreamControls + 4 * i : r3::kStreamControl, stride);
        }
    }
    if (dr.indexed) {
        const uint32_t type = st.ib.index_bytes == 1 ? 0u : st.ib.index_bytes == 2 ? 1u : 2u;
        // DRAW_INSTANCED starts at the first index of the buffer (Mesa etnaviv_context.c:501)
        c.state(r3::kIndexBase, gpu_addr(st.ib.mem.vram) + (p.instanced_cmd ? dr.first * st.ib.index_bytes : 0u));
        // a restart index past the index type's range matches no index (GL 4.6 section 10.3.6): restart off, whatever
        // width FE_PRIMITIVE_RESTART_INDEX compares in
        c.state(r3::kIndexControl, type | (st.ib.restart_fits() ? 0x100u : 0u));
        if (st.ib.restart_fits()) c.state(r3::kRestartIndex, st.ib.restart_index);
    }
}

void emit_raster(Cmds& c, const P::State& st, const Plan& p) {
    const P::Viewport& vp = st.vp;
    const uint32_t viewport[6] = {fixp(vp.w * 0.5f), fixp(vp.h * 0.5f), fbits(vp.zfar - vp.znear),
                                  fixp(vp.x + vp.w * 0.5f), fixp(vp.y + vp.h * 0.5f), fbits(vp.znear)};
    c.states(r3::kViewport, viewport, 6);
    c.state(r3::kPaSystemMode, 0x10u | (st.rs.flags & abi::kPipeRsFlatFirst ? 0u : 1u));
    c.state(r3::kWClipLimit, 0x34000001);
    // The PA culls CW (1) or CCW (2) triangles, with y down; the pipe's front faces are CCW with kPipeRsFrontCcw
    const bool ccw_front = st.rs.flags & abi::kPipeRsFrontCcw;
    uint32_t cull = 0;
    if (st.rs.cull == abi::PipeCull::kBack) cull = ccw_front ? 1 : 2;
    else if (st.rs.cull == abi::PipeCull::kFront) cull = ccw_front ? 2 : 1;
    bool flat = false;
    for (uint32_t i = 0; i < p.nvar; ++i) flat |= p.var_flat[i];
    const bool tris = p.tris;
    c.state(r3::kPaConfig, (tris ? cull << 8 : 0u) | 2u << 12 | (flat ? 0u : 1u) << 16 |
                               (p.psize_reg >= 0 ? r3::kPointSizeEnable : 0u) | (p.sprite ? r3::kPointSpriteEnable : 0u) |
                               (p.wide ? r3::kWideLine : 0u));
    // Half the width and size (Mesa etnaviv_rasterizer.c)
    c.state(r3::kLineWidth, fbits(p.line_width * 0.5f)), c.state(r3::kPointSize, fbits(p.point_size * 0.5f));
    if (p.wide) c.state(r3::kWideLineWidth, fbits(p.line_width * 0.5f)), c.state(r3::kWideLineWidth + 4, fbits(p.line_width * 0.5f));
    c.state(r3::kAttribCount, p.nvar << 8);
    for (uint32_t i = 0; i < p.nvar; ++i) c.state(r3::kShaderAttrib + 4 * i, p.var_flat[i] ? 0x200u : 0x2f1u);
    // Scissor in 16.16 with Mesa's margins on the exclusive right and bottom edges
    uint32_t x0 = 0, y0 = 0, x1 = p.width, y1 = p.height;
    if (st.scissor_en) {
        const P::Rect& s = st.scissor;
        x0 = s.x, y0 = s.y;
        x1 = s.w < p.width - s.x ? s.x + s.w : p.width, y1 = s.h < p.height - s.y ? s.y + s.h : p.height;
    }
    const uint32_t sc[4] = {x0 << 16, y0 << 16, x1 << 16 | 0x1119u, y1 << 16 | 0x1111u};
    c.states(r3::kScissor, sc, 4);
    c.state(r3::kClipRight, p.width << 16 | 0xffffu), c.state(r3::kClipBottom, p.height << 16 | 0xffffu);
    const bool offset = tris && (st.rs.flags & abi::kPipeRsOffsetFill);
    const float res = p.has_zs ? (p.zs.d24 ? 2.0f / 16777216.0f : 2.0f / 65536.0f) : 2.0f / 16777216.0f;
    c.state(r3::kDepthScale, fbits(offset ? st.rs.offset_factor : 0.0f));
    c.state(r3::kDepthBias, fbits(offset ? st.rs.offset_units * res : 0.0f));
    c.state(r3::kRaControl, 1);
    // Sample positions and centroid tables of Mesa etnaviv_state.c:540-566, all at the pixel centre without multisample
    // rasterization (RA_MULTISAMPLE_UNK00E10 read as x | y << 4 in 1/16 pixel per sample: UNVERIFIED)
    if (p.samples > 1 && !p.ms_raster) {
        static constexpr uint32_t kCentre[12] = {0x88888888, 0x88888888, 0x88888888, 0x88888888, 0x88888888, 0x88888888,
                                                 0x88888888, 0x88888888, 0x88888888, 0x88888888, 0x88888888, 0x88888888};
        c.state(r3::kRaMsUnk04, 0), c.states(r3::kRaMsPos, kCentre, p.samples == 4 ? 3 : 1);
        c.states(r3::kRaCentroid, kCentre, p.samples == 4 ? 12 : 4);
    } else if (p.samples == 2) {
        static constexpr uint32_t kCentroid2[4] = {0x66aa2288, 0x88558800, 0x88881100, 0x33888800};
        c.state(r3::kRaMsUnk04, 0), c.state(r3::kRaMsPos, 0x0000aa22u), c.states(r3::kRaCentroid, kCentroid2, 4);
    } else if (p.samples == 4) {
        static constexpr uint32_t kPos4[3] = {0xeaa26e26, 0xe6ae622a, 0xaaa22a22};
        static constexpr uint32_t kCentroid4[12] = {0x4a6e2688, 0x888888a2, 0x888888ea, 0x888888c6, 0x46622a88, 0x888888ae,
                                                    0x888888e6, 0x888888ca, 0x262a2288, 0x886688a2, 0x888866aa, 0x668888a6};
        c.state(r3::kRaMsUnk04, 0), c.states(r3::kRaMsPos, kPos4, 3), c.states(r3::kRaCentroid, kCentroid4, 12);
    }
    // Varyings of four components each
    uint32_t num[2] = {}, use[4] = {};
    for (uint32_t i = 0; i < p.nvar; ++i) num[i / 8] |= 4u << (4 * (i % 8));
    // USED, or POINTCOORD_X / _Y on the first two components of the point coordinate
    for (uint32_t i = 0; i < p.nvar * 4; ++i) {
        const uint32_t u = p.var_pcoord[i / 4] && i % 4 < 2 ? 2 + i % 4 : 1u;
        use[i / 16] |= u << (2 * (i % 16));
    }
    c.state(r3::kVaryingTotal, p.nvar * 4);
    c.state(r3::kVaryingNum, num[0]), c.state(r3::kVaryingNum2, num[1]);
    c.states(r3::kVaryingUse, use, 2), c.state(r3::kVaryingUse2, use[2]), c.state(r3::kVaryingUse3, use[3]);
}

void emit_pe(Cmds& c, const Device& d, const P::State& st, const Plan& p) {
    const bool pipe_regs = d.id.pixel_pipes > 1;
    // Depth and stencil; the PE's front stencil state is for CW triangles
    uint32_t dcfg = 0, scfg = 0, sop = 0, ext = 0, ext2 = 0;
    if (p.has_zs) {
        const Target& z = p.zs;
        const bool stencil = st.ds.stencil && z.d24;
        if (st.ds.depth_test || stencil) {
            const uint32_t func = st.ds.depth_test ? static_cast<uint32_t>(st.ds.depth_func) : 7u;
            dcfg = 1u | (z.d24 ? 0x10u : 0u) | func << 8 | (st.ds.depth_test && st.ds.depth_write ? 0x1000u : 0u) |
                   (super(z.s.tiling) ? 0x04000000u : 0u);
        }
        if (stencil) {
            // points and lines take the front state on both
            const bool ccw_front = st.rs.flags & abi::kPipeRsFrontCcw;
            const P::Stencil& f = ccw_front && p.tris ? st.ds.back : st.ds.front;
            const P::Stencil& b = ccw_front || !p.tris ? st.ds.front : st.ds.back;
            sop = stencil_ops(f) | stencil_ops(b) << 16;
            scfg = 2u | uint32_t{f.ref} << 8 | uint32_t{f.mask} << 16 | uint32_t{f.writemask} << 24;
            ext = b.ref, ext2 = b.mask | uint32_t{b.writemask} << 8;
        }
        c.state(r3::kDepthNormalize, fbits(z.d24 ? 16777215.0f : 65535.0f));
        c.state(r3::kDepthStride, z.s.stride);
        if (pipe_regs) c.state(r3::kPipeDepthAddr, z.gpu), c.state(r3::kPipeDepthAddr + 4, z.gpu1);
        else c.state(r3::kDepthAddr, z.gpu);
    }
    c.state(r3::kDepthConfig, dcfg);
    c.state(r3::kStencilOp, sop), c.state(r3::kStencilConfig, scfg);
    c.state(r3::kStencilConfigExt, ext), c.state(r3::kStencilConfigExt2, ext2);
    c.state(r3::kAlphaOp, 0);
    // Colour: blending, logic op, component mask; R/B ordered targets swap red and blue here as the shader does
    const P::Blend& b = blend_of(st, p);
    const bool swap = p.has_color && p.color[0].swap_rb;
    const uint32_t mask = p.has_color && p.color_out[0] >= 0 ? pe_mask(b.color_mask & 0xfu, swap) : 0u;
    const bool logic = b.logic && b.logic_op != abi::PipeLogicOp::kCopy;
    const bool blend = b.enable && !b.logic;
    uint32_t acfg = 0;
    if (blend)
        acfg = 1u | blend_factor(b.src_rgb) << 4 | blend_factor(b.dst_rgb) << 8 | static_cast<uint32_t>(b.eq_rgb) << 12 |
               0x10000u | blend_factor(b.src_a) << 20 | blend_factor(b.dst_a) << 24 | static_cast<uint32_t>(b.eq_a) << 28;
    c.state(r3::kAlphaConfig, acfg);
    auto u8 = [](float v) { return static_cast<uint32_t>((v < 0.0f ? 0.0f : v > 1.0f ? 1.0f : v) * 255.0f + 0.5f); };
    const float* k = st.blend_color;
    const uint32_t kr = u8(swap ? k[2] : k[0]), kb = u8(swap ? k[0] : k[2]);
    c.state(r3::kBlendColor, u8(k[3]) << 24 | kr << 16 | u8(k[1]) << 8 | kb);
    const bool overwrite = !blend && !logic && mask == 0xf;
    const Target* t = p.has_color ? &p.color[0] : nullptr;
    c.state(r3::kColorFormat, (t ? t->pe_fmt : rs::kFmtA8r8g8b8) | mask << 8 | (overwrite ? 0x10000u : 0u) |
                                  (t && super(t->s.tiling) ? 0x00100000u : 0u));
    c.state(r3::kColorStride, t ? t->s.stride : 0u);
    const uint32_t ca = t ? t->gpu : g_dummy.gpu, ca1 = t ? t->gpu1 : g_dummy.gpu;
    if (pipe_regs) c.state(r3::kPipeColorAddr, ca), c.state(r3::kPipeColorAddr + 4, ca1);
    else c.state(r3::kColorAddr, ca);
    c.state(r3::kLogicOp, logic ? kLogicOps[static_cast<uint32_t>(b.logic_op) & 15u] : 12u);
    // The other targets: both pipe halves, then stride, format and supertiling (Mesa etnaviv_state.c:367-371)
    const uint32_t rt_addr = g_lim.rts == 8 ? r3::kRtAddr8 : r3::kRtAddr4, rt_cfg = g_lim.rts == 8 ? r3::kRtConfig8 : r3::kRtConfig4;
    for (uint32_t k = 1; k < p.ncolor; ++k) {
        const Target& x = p.color[k];
        c.state(rt_addr + 0x20 * (k - 1), x.gpu), c.state(rt_addr + 0x20 * (k - 1) + 4, x.gpu1);
        c.state(rt_cfg + 4 * (k - 1), x.s.stride | x.pe_fmt << 20 | (super(x.s.tiling) ? 0x10000000u : 0u));
    }
    const uint32_t dither[2] = {~0u, ~0u};
    c.states(r3::kDither, dither, 2);
    // Tile status of targets with cleared tiles; the PE marks the tiles it writes
    uint32_t mem = 0;
    c.state(ts::kFlushCache, ts::kFlush);
    if (t && t->ts && ts_meta(*t)->dirty) {
        const TsMeta& m = *ts_meta(*t);
        mem |= ts::kColorFastClear;
        c.state(ts::kColorStatusBase, t->ts), c.state(ts::kColorSurfaceBase, t->gpu);
        c.state(ts::kColorClearValue, m.clear_lo), c.state(ts::kColorClearValueExt, m.clear_hi);
    }
    if (p.has_zs && p.zs.ts && ts_meta(p.zs)->dirty) {
        mem |= ts::kDepthFastClear | (p.zs.d24 ? 0u : ts::kDepth16bpp);
        c.state(ts::kDepthStatusBase, p.zs.ts), c.state(ts::kDepthSurfaceBase, p.zs.gpu);
        c.state(ts::kDepthClearValue, ts_meta(p.zs)->clear_lo);
    }
    c.state(ts::kMemConfig, mem);
}

// Sampler states; units the draw does not use are switched off (CONFIG0 0)
void emit_textures(Cmds& c, const Device& d, const Plan& p) {
    const bool nte = d.id.halti() >= 1;
    const uint32_t units = nte ? te::kNUnits : te::kUnits;
    uint32_t cfg0[te::kNUnits] = {};
    for (uint32_t i = 0; i < p.ntex; ++i) cfg0[p.tex[i].hw] = p.tex[i].s.config0;
    c.states(nte ? te::kNConfig0 : te::kConfig0, cfg0, units);
    for (uint32_t i = 0; i < p.ntex; ++i) {
        const TexState& s = p.tex[i].s;
        const uint32_t u = 4 * p.tex[i].hw;
        if (nte) {
            c.state(te::kNSize + u, s.size), c.state(te::kNLogSize + u, s.log_size), c.state(te::kNLodConfig + u, s.lod);
            c.state(te::kNConfig3d + u, s.config3d), c.state(te::kNConfig1 + u, s.config1), c.state(te::kNBaseLod + u, s.baselod);
            c.state(te::kNLinearStride + u, 0);
            c.states(te::kNAddr + 16 * u, s.addr, s.nlod);
        } else {
            c.state(te::kSize + u, s.size), c.state(te::kLogSize + u, s.log_size), c.state(te::kLodConfig + u, s.lod);
            c.state(te::kConfig3d + u, s.config3d), c.state(te::kConfig1 + u, s.config1);
            c.state(te::kLinearStride + u, 0);
            for (uint32_t l = 0; l < s.nlod; ++l) c.state(te::kLodAddr + u + 0x40 * l, s.addr[l]);
        }
    }
}

// Smooth and stippled lines: each segment an instance of U::line_vs(), its vertex inputs from two per-instance streams
// of the user's buffers (start, end) and the corner from the id buffer. Smooth ones are quads covered by the FS (GL 2.1
// section 3.4.2), stippled aliased ones the PA's lines, the counter in the FS restarting at each segment
constexpr uint32_t kSubpixelBits = 4; // the PA's grid (UNVERIFIED, the model's)
struct LineDraw {
    P::State st;
    P::Draw dr;
    uint32_t nseg = 0, seg = 1; // instances; vertices from one segment's start to the next's
    bool loop = false;          // one more segment from the last vertex to the first
    uint32_t vp[(U::kLineVsVec4s + 1 + P::kMaxAttribs) * 4] = {}, fp[U::kLineFsVec4s * 4] = {};
    // Buffers of the segments: a user buffer read at the start or the end of each, or per instance at stride 0
    enum : uint8_t { kStart, kEnd, kInstance };
    struct Buf {
        uint8_t user, kind;
    };
    Buf bufs[P::kMaxVertexBuffers] = {};
    uint32_t nbuf = 0;
};
LineDraw* g_line = nullptr;

bool expands(const P::State& st, const P::Draw& dr) {
    const bool lines = dr.prim == abi::PipePrim::kLines || dr.prim == abi::PipePrim::kLineStrip || dr.prim == abi::PipePrim::kLineLoop;
    return lines && (st.rs.flags & (abi::kPipeRsLineSmooth | abi::kPipeRsLineStipple));
}

bool same(const U::LineVs& a, const U::LineVs& b) {
    const U::LinePull &p = a.pull, &q = b.pull;
    if (p.index_bytes != q.index_bytes || p.index_unit != q.index_unit || p.restart != q.restart || p.attribs != q.attribs)
        return false;
    for (uint32_t l = 0; l < P::kMaxAttribs; ++l)
        if ((p.attribs >> l & 1) && (p.fmt[l] != q.fmt[l] || p.unit[l] != q.unit[l])) return false;
    return a.quad == b.quad && a.halfz == b.halfz && a.zclip == b.zclip && a.zclamped == b.zclamped &&
           a.subpixel_bits == b.subpixel_bits && a.flat == b.flat && a.first == b.first && a.binding == b.binding &&
           a.same == b.same;
}

LineShader* line_shader(ShaderObj& o, const S::Module& ir, const U::LineVs* vs, bool quad, bool stipple) {
    for (LineShader* l : o.lines)
        if (vs ? same(l->vs, *vs) : l->quad == quad && l->stipple == stipple) return l;
    LineShader* l = gpu::make<LineShader>();
    if (!l) return nullptr;
    if (vs) l->vs = *vs;
    l->quad = quad, l->stipple = stipple, l->obj.stage = ir.stage;
    l->ok = vs ? U::line_vs(ir, *vs, l->ir) : U::line_fs(ir, quad, stipple, l->ir, &l->binding);
    if (!o.lines.push(l)) return free_obj(l->obj), gpu::destroy(l), nullptr;
    return l;
}

// The buffers of the segments from vertex a (the first of them) and b (the end of the first) of user instance inst
void line_bind(LineDraw& L, const P::State& st, const P::Draw& dr, uint32_t a, uint32_t b, uint32_t inst) {
    for (uint32_t k = 0; k < L.nbuf; ++k) {
        const P::VertexBuffer& vb = st.vb[L.bufs[k].user];
        P::VertexBuffer& x = L.st.vb[k];
        const uint8_t kind = L.bufs[k].kind;
        const uint64_t off = kind == LineDraw::kInstance ? (dr.base_instance + uint64_t{inst} / vb.divisor) * vb.stride
                                                         : uint64_t{kind == LineDraw::kEnd ? b : a} * vb.stride;
        x = vb;
        x.mem.vram = vb.mem.vram + off, x.mem.size = vb.mem.size > off ? vb.mem.size - off : 0;
        x.stride = kind == LineDraw::kInstance ? 0 : L.seg * vb.stride, x.divisor = 1;
    }
    g_line_vid = {{a, b}, L.seg};
    L.vp[7] = inst;
}

bool line_setup(FbDev* self, const P::State& st, const P::Draw& dr, LineDraw& L) {
    const bool smooth = st.rs.flags & abi::kPipeRsLineSmooth, stipple = st.rs.flags & abi::kPipeRsLineStipple;
    if (!st.vs || !st.fs || !st.vs_ir || !st.fs_ir || st.gs || st.tcs || st.tes || st.ff) return decline(self, "shader stages");
    // no CPU pass over the indices: the VS reads them and the per-vertex attributes with LOAD (HALTI2); restarts
    // re-pair the vertices of lists and close the loops of each part
    if (dr.indexed && !g_lim.ints()) return decline(self, "indexed smooth or stippled lines before HALTI2 (LOAD)");
    if (dr.indexed && st.ib.restart_fits() && dr.prim != abi::PipePrim::kLineStrip) return decline(self, "restarted line lists and loops");
    const uint32_t ib_bytes = st.ib.index_bytes;
    if (dr.indexed && ib_bytes != 1 && ib_bytes != 2 && ib_bytes != 4) return decline(self, "index size", ib_bytes);
    if (dr.indexed && (uint64_t{dr.first} + dr.count) * ib_bytes > st.ib.mem.size) return decline(self, "indices beyond the index buffer");
    // the counter of strips and loops runs on over the window lengths of the segments before
    if (stipple && dr.prim != abi::PipePrim::kLines) return decline(self, "stippled line strips and loops");
    const S::Module &vs = *st.vs_ir, &fs = *st.fs_ir;
    // the ids are integers (F2I of the vertex id, the instance as a uniform)
    if (!g_lim.ints() && (reads(vs, S::Sem::kVertexId) || reads(vs, S::Sem::kInstanceId)))
        return decline(self, "vertex and instance id of smooth or stippled lines need HALTI2");
    U::LineVs o;
    o.quad = smooth, o.halfz = st.rs.flags & abi::kPipeRsClipHalfZ, o.zclip = !(st.rs.flags & abi::kPipeRsDepthClamp);
    o.subpixel_bits = kSubpixelBits, o.first = st.rs.flags & abi::kPipeRsFlatFirst;
    const bool flat_color = st.rs.flags & abi::kPipeRsFlatShade;
    for (const S::Io& in : fs.inputs) {
        if (in.interp != S::Interp::kFlat && !(flat_color && in.sem == S::Sem::kColor)) continue;
        for (uint32_t k = 0; k < vs.outputs.size() && k < 64; ++k)
            if (vs.outputs[k].sem == in.sem && vs.outputs[k].index == in.index) o.flat |= uint64_t{1} << k;
    }
    uint32_t used = 0;
    for (const S::ConstBuf& cb : vs.cbufs) used |= cb.binding < 32 ? 1u << cb.binding : 0u;
    while (o.binding < P::kMaxCbufs && (used >> o.binding & 1)) ++o.binding;
    if (o.binding >= P::kMaxCbufs) return decline(self, "constant buffers of the line vertex shader");
    // per-instance attributes are the same at both ends
    const P::Attrib* attr_of[S::kMaxIo] = {};
    for (uint32_t i = 0; i < vs.inputs.size() && i < S::kMaxIo; ++i)
        for (uint32_t a = 0; a < st.nattrib && a < P::kMaxAttribs; ++a)
            if (vs.inputs[i].sem == S::Sem::kGeneric && vs.inputs[i].index == st.attrib[a].location) attr_of[i] = &st.attrib[a];
    for (uint32_t i = 0; i < vs.inputs.size() && i < S::kMaxIo; ++i) {
        if (!attr_of[i]) continue;
        if (attr_of[i]->slot >= P::kMaxVertexBuffers) return decline(self, "vertex buffer", attr_of[i]->slot);
        if (st.vb[attr_of[i]->slot].divisor) o.same |= uint64_t{1} << i;
    }
    // Indexed: storage buffer 0 the indices, then one per vertex buffer of the per-vertex inputs, in whole dwords;
    // (offset, stride, last vertex) of each pulled location
    uint32_t pull_off[P::kMaxAttribs] = {}, pull_stride[P::kMaxAttribs] = {}, pull_last[P::kMaxAttribs] = {};
    uint8_t unit_of[P::kMaxVertexBuffers];
    uint32_t nunit = 1;
    for (uint8_t& u : unit_of) u = 0xff;
    auto words = [](const P::Mem& m) { return P::Mem{m.vram & ~uint64_t{3}, (m.size + (m.vram & 3) + 3) & ~uint64_t{3}}; };
    for (uint32_t i = 0; dr.indexed && i < vs.inputs.size() && i < S::kMaxIo; ++i) {
        if (!attr_of[i] || (o.same >> i & 1)) continue;
        const P::Attrib& at = *attr_of[i];
        const P::VertexBuffer& vb = st.vb[at.slot];
        const uint32_t loc = at.location, bytes = P::fmt_info(at.fmt).bytes;
        if (loc >= P::kMaxAttribs) return decline(self, "vertex input location", loc);
        if (!U::line_pull_format(at.fmt)) return decline(self, "vertex format of indexed smooth or stippled lines", static_cast<uint32_t>(at.fmt));
        const uint64_t off = (vb.mem.vram & 3) + at.offset;
        if (off % 4 || vb.stride % 4) return decline(self, "unaligned vertex data of indexed smooth or stippled lines");
        if (uint64_t{at.offset} + bytes > vb.mem.size) return decline(self, "vertex buffer size");
        if (unit_of[at.slot] == 0xff) {
            if (nunit >= P::kMaxGfxStorageBufs) return decline(self, "vertex buffers of indexed smooth or stippled lines");
            unit_of[at.slot] = static_cast<uint8_t>(nunit++);
        }
        const uint64_t last = vb.stride ? (vb.mem.size - at.offset - bytes) / vb.stride : 0;
        o.pull.attribs |= 1u << loc, o.pull.fmt[loc] = at.fmt, o.pull.unit[loc] = unit_of[at.slot];
        pull_off[loc] = static_cast<uint32_t>(off), pull_stride[loc] = vb.stride;
        pull_last[loc] = last < 0xffffffffu ? static_cast<uint32_t>(last) : 0xffffffffu;
    }
    if (dr.indexed) o.pull.index_bytes = static_cast<uint8_t>(ib_bytes), o.pull.index_unit = 0, o.pull.restart = st.ib.restart_fits();
    LineShader* lv = line_shader(*obj(st.vs), vs, &o, false, false);
    LineShader* lf = lv ? line_shader(*obj(st.fs), fs, nullptr, smooth, stipple) : nullptr;
    if (!lv || !lf) return decline(self, "out of memory");
    if (!lv->ok || !lf->ok) return decline(self, "shaders of smooth or stippled lines");
    // Buffers of the segments for the user's buffers the vertex inputs read: a start and an end buffer, or one per
    // instance
    L.nbuf = 0;
    uint32_t nattr = 0;
    P::Attrib attr[P::kMaxAttribs];
    auto buf = [&](uint8_t user, uint8_t kind, uint8_t& slot) {
        uint32_t k = 0;
        while (k < L.nbuf && !(L.bufs[k].user == user && L.bufs[k].kind == kind)) ++k;
        if (k == L.nbuf) {
            if (L.nbuf >= P::kMaxVertexBuffers) return false;
            L.bufs[L.nbuf++] = {user, kind};
        }
        slot = static_cast<uint8_t>(k);
        return true;
    };
    for (uint32_t i = 0; i < vs.inputs.size() && i < S::kMaxIo; ++i) {
        if (!attr_of[i] || (attr_of[i]->location < P::kMaxAttribs && (o.pull.attribs >> attr_of[i]->location & 1))) continue;
        const uint8_t s = attr_of[i]->slot;
        const bool inst = o.same >> i & 1;
        if (nattr + (inst ? 1 : 2) > P::kMaxAttribs) return decline(self, "vertex inputs of smooth or stippled lines", nattr + 1);
        attr[nattr] = *attr_of[i];
        if (!buf(s, inst ? LineDraw::kInstance : LineDraw::kStart, attr[nattr++].slot)) return decline(self, "vertex buffers of smooth or stippled lines");
        if (inst) continue;
        attr[nattr] = *attr_of[i], attr[nattr].location = static_cast<uint8_t>(attr_of[i]->location | U::kLineEndLoc);
        if (!buf(s, LineDraw::kEnd, attr[nattr++].slot)) return decline(self, "vertex buffers of smooth or stippled lines");
    }
    P::State& x = L.st;
    x = st;
    x.vs = reinterpret_cast<P::Shader*>(&lv->obj), x.fs = reinterpret_cast<P::Shader*>(&lf->obj);
    x.vs_ir = &lv->ir, x.fs_ir = &lf->ir;
    x.rs.flags &= ~(abi::kPipeRsLineSmooth | abi::kPipeRsLineStipple | abi::kPipeRsTwoSide | abi::kPipeRsPolyStipple | abi::kPipeRsOffsetFill);
    x.rs.cull = abi::PipeCull::kNone, x.rs.poly_front = x.rs.poly_back = abi::PipePolyMode::kFill;
    // the FS's own FragCoord counts from the top
    if (!reads_frag_coord(fs)) x.rs.flags &= ~abi::kPipeRsFragCoordLowerLeft, x.rs.coord_row = abi::kPipeNone;
    const float width = st.rs.line_width < kMaxPointSize ? st.rs.line_width : kMaxPointSize;
    U::line_vs_params(st.vp, width, L.vp), U::line_fs_params(st.rs.line_factor, st.rs.line_pattern, width, L.fp);
    if (dr.indexed) {
        uint32_t* w = L.vp + U::kLineVsVec4s * 4;
        w[0] = static_cast<uint32_t>(st.ib.mem.vram & 3), w[1] = static_cast<uint32_t>(dr.base_vertex), w[2] = st.ib.restart_index;
        x.gfx_sbuf[0][0] = words(st.ib.mem);
        for (uint32_t k = 0; k < P::kMaxVertexBuffers; ++k)
            if (unit_of[k] != 0xff) x.gfx_sbuf[0][unit_of[k]] = words(st.vb[k].mem);
        for (uint32_t l = 0, j = 0; l < P::kMaxAttribs; ++l)
            if (o.pull.attribs >> l & 1) w[4 + 4 * j] = pull_off[l], w[5 + 4 * j] = pull_stride[l], w[6 + 4 * j] = pull_last[l], ++j;
    }
    x.cb[0][o.binding] = P::CBuf{}, x.cb[0][o.binding].cpu = reinterpret_cast<const uint8_t*>(L.vp);
    x.cb[0][o.binding].bytes = U::line_vs_vec4s(o) * 16;
    x.cb[P::kStageFs][lf->binding] = P::CBuf{}, x.cb[P::kStageFs][lf->binding].cpu = reinterpret_cast<const uint8_t*>(L.fp);
    x.cb[P::kStageFs][lf->binding].bytes = sizeof(L.fp);
    for (uint32_t a = 0; a < nattr; ++a) x.attrib[a] = attr[a];
    x.nattrib = nattr;
    L.seg = dr.prim == abi::PipePrim::kLines ? 2 : 1, L.loop = dr.prim == abi::PipePrim::kLineLoop && dr.count >= 2;
    L.nseg = dr.prim == abi::PipePrim::kLines ? dr.count / 2 : dr.count >= 2 ? dr.count - 1 : 0;
    line_bind(L, st, dr, dr.first, dr.first + 1, 0);
    L.dr = P::Draw{};
    L.dr.prim = smooth ? abi::PipePrim::kTriangleStrip : abi::PipePrim::kLines, L.dr.count = smooth ? 4 : 2;
    L.dr.instances = L.nseg ? L.nseg : 1;
    return true;
}

bool draw_one(FbDev* self, P::State& st, const P::Draw& dr, bool line);

bool draw_supported(FbDev* self, const P::State& st, const P::Draw& dr) {
    display_sync(self);
    Plan p;
    if (expands(st, dr)) return line_setup(self, st, dr, *g_line) && plan(self, g_line->st, g_line->dr, p, true);
    return plan(self, st, dr, p);
}

bool draw(FbDev* self, P::State& st, const P::Draw& dr) {
    if (!expands(st, dr)) return draw_one(self, st, dr, false);
    LineDraw& L = *g_line;
    if (!line_setup(self, st, dr, L)) return false;
    // draws of no segment decline as pipe_draw_supported does
    if ((!L.nseg && !L.loop) || !dr.instances) {
        Plan p;
        display_sync(self);
        return plan(self, L.st, L.dr, p, true);
    }
    // a draw of the segments for each instance, its id a uniform and its attributes at stride 0
    for (uint32_t i = 0; i < dr.instances; ++i) {
        line_bind(L, st, dr, dr.first, dr.first + 1, i);
        L.dr.instances = L.nseg;
        if (L.nseg && !draw_one(self, L.st, L.dr, true)) return false;
        if (!L.loop) continue;
        line_bind(L, st, dr, dr.first + dr.count - 1, dr.first, i);
        L.dr.instances = 1;
        if (!draw_one(self, L.st, L.dr, true)) return false;
    }
    return true;
}

bool draw_one(FbDev* self, P::State& st, const P::Draw& dr, bool line) {
    Device& d = *g_pipe.dev;
    display_sync(self);
    Plan p;
    if (!plan(self, st, dr, p, line)) return false;
    if (!dr.count || !dr.instances || p.nothing) return true;
    gpu::Vec<uint32_t> vu, pu;
    if (!uniforms(st, *st.vs_ir, p.vs->sh, 0, vu) || !uniforms(st, *st.fs_ir, p.fs->sh, P::kStageFs, pu))
        return decline(self, "constant buffer out of reach");
    // Colour targets sampled hold every pixel first, as do the targets past the first, which the PE writes without tile status;
    // split ones are sampled from a copy, levels of textures drawn in a split copy
    for (uint32_t i = 0; i < p.ntex; ++i) {
        TexUse& u = p.tex[i];
        if (u.copy) {
            if (!scratch_place(u.tgt)) return decline(self, "out of memory for a copy of a render target", u.tgt.bytes);
            if (!rs_copy(u.src, u.tgt, u.tgt.s.padded_w, u.src.s.padded_h)) return decline(self, "copy does not fit a command batch");
            u.s.addr[0] += u.tgt.gpu, u.off = u.tgt.off;
        } else if (u.target && !ts_flush(u.tgt)) {
            return decline(self, "texture resolve does not fit a command batch");
        }
    }
    for (uint32_t k = 0; k <= P::kMaxTargets; ++k) {
        if (!(p.detours >> k & 1)) continue;
        Target& t = k < P::kMaxTargets ? p.color[k] : p.zs;
        if (!scratch_place(t)) return decline(self, "out of memory for a copy of a texture level", t.bytes);
        if (!rs_copy(p.img[k], t, p.img[k].s.padded_w, p.img[k].s.padded_h)) return decline(self, "copy does not fit a command batch");
    }
    for (uint32_t k = 1; k < p.ncolor; ++k)
        if (!ts_flush(p.color[k])) return decline(self, "target resolve does not fit a command batch");
    const uint32_t vn = p.vs->sh.instructions(), pn = p.fs->sh.instructions();
    // Instances are draws of their own: as many as fit after the states of a batch, the instance's states before each
    const uint32_t per = 20 + 2 * p.nstream;
    const uint32_t words = 512 + 4 * (vn + pn) + static_cast<uint32_t>(vu.size() + pu.size()) + 64 + 64 * p.ntex + per;
    // The vertex id stream grows to the indices of the draw; the old one is freed once the GPU is done with it
    if (p.ident > g_ident_n) {
        Device& d = *g_pipe.dev;
        uint32_t n = g_ident_n ? g_ident_n : 1024;
        while (n < p.ident) n = n < kMaxIdent / 2 ? n * 2 : kMaxIdent;
        Bo nb;
        if (!bo_alloc(d, n * 4, nb)) return decline(self, "out of memory for the vertex id stream", n);
        float* f = reinterpret_cast<float*>(nb.cpu);
        for (uint32_t i = 0; i < n; ++i) f[i] = static_cast<float>(i);
        if (g_ident_n) wait_idle(), bo_free(d, g_ident);
        g_ident = nb, g_ident_n = n;
    }
    uint32_t base[P::kMaxAttribs] = {};
    for (uint32_t i = 0; i < p.nstream; ++i) {
        const Stream& s = p.streams[i];
        base[i] = s.ident ? g_ident.gpu + s.ident_off : s.gpu ? s.gpu : gpu_addr(s.off);
        if (p.native) base[i] += s.inst_base * s.inst_stride;
    }
    for (uint32_t inst = 0; inst < dr.instances;) {
        Cmds* c = cmds(words);
        if (!c) return decline(self, "draw does not fit a command batch", words);
        for (uint32_t i = 0; i < p.nstream; ++i)
            if (!p.streams[i].gpu) batch_uses(p.streams[i].off, p.streams[i].bytes);
        if (dr.indexed) batch_uses(st.ib.mem.vram, st.ib.mem.size);
        for (uint32_t g = 0; g < 2; ++g) {
            const Shader& sh = g ? p.fs->sh : p.vs->sh;
            for (uint32_t i = 0; i < sh.drv.size(); ++i)
                if (sh.drv[i].kind == Shader::kDrvSbufAddr) batch_uses(st.gfx_sbuf[g][sh.drv[i].unit].vram, st.gfx_sbuf[g][sh.drv[i].unit].size);
        }
        for (uint32_t k = 0; k < p.ncolor; ++k) batch_uses(p.color[k].off, p.color[k].bytes);
        if (p.has_zs) batch_uses(p.zs.off, p.zs.bytes);
        for (uint32_t i = 0; i < p.ntex; ++i) batch_uses(p.tex[i].off, p.tex[i].bytes);
        // After resolves in this batch the PE starts on what the RS wrote; texture caches drop what writes since changed,
        // after an FE to PE stall before HALTI5 (Mesa etnaviv_emit.c:268-290)
        if (p.ntex) c->stall(sync::kFe, sync::kPe);
        c->state(gl::kFlushCache, gl::kFlushColor | gl::kFlushDepth | (p.ntex ? gl::kFlushTexture : 0u));
        if (p.ntex) c->state(gl::kFlushCache, gl::kFlushTextureVs);
        c->stall(sync::kRa, sync::kPe);
        // The sample count first: it clobbers PS_INPUT_COUNT and PS_TEMP_REGISTER_CONTROL (Mesa etnaviv_emit.c:356-359)
        const uint32_t enables = p.samples > 1 ? st.ms.mask & ((1u << p.samples) - 1u) : 0xfu;
        c->state(r3::kMultiSample, (p.samples == 4 ? 2u : p.samples == 2 ? 1u : 0u) | enables << 4);
        emit_shaders(*c, d, p, vu, pu);
        emit_vertex(*c, d, st, dr, p, base);
        emit_raster(*c, st, p);
        emit_pe(*c, d, st, p);
        emit_textures(*c, d, p);
        if (p.native) {
            c->draw_instanced(p.prim, dr.indexed, dr.instances, dr.count, dr.indexed ? static_cast<uint32_t>(dr.base_vertex) : dr.first);
            inst = dr.instances;
        }
        while (inst < dr.instances) {
            for (uint32_t i = 0; i < p.nstream; ++i) {
                const Stream& s = p.streams[i];
                if (s.divisor) c->state(stream_base_reg(d, i), base[i] + (s.inst_base + inst / s.divisor) * s.inst_stride);
            }
            // the model asks for a texture cache flush ahead of every draw that samples (UNVERIFIED)
            if (p.ntex && inst) c->state(gl::kFlushCache, gl::kFlushTexture), c->state(gl::kFlushCache, gl::kFlushTextureVs);
            const uint32_t prims = r3::prims_of(p.prim, dr.count);
            if (p.instanced_cmd) c->draw_instanced(p.prim, dr.indexed, 1, dr.count, dr.indexed ? static_cast<uint32_t>(dr.base_vertex) : dr.first);
            else if (dr.indexed) c->draw_indexed(p.prim, dr.first, prims, static_cast<uint32_t>(dr.base_vertex));
            else c->draw(p.prim, dr.first, prims);
            if (++inst >= dr.instances || c->room() < per) break;
        }
        if (c->full()) return false;
    }
    for (uint32_t k = 0; k <= P::kMaxTargets; ++k)
        if ((p.detours >> k & 1) && !rs_copy(k < P::kMaxTargets ? p.color[k] : p.zs, p.img[k], p.img[k].s.padded_w, p.img[k].s.padded_h))
            return false;
    return true;
}

struct CsPlan {
    Variant* cs = nullptr;
    TexUse tex[te::kNUnits];
    uint32_t ntex = 0;
    uint32_t groups[3] = {};
};

bool plan_dispatch(FbDev* self, const Device& d, const P::State& st, const P::Dispatch& dr, CsPlan& p, bool resolve_indirect) {
    if (!g_lim.ints()) return decline(self, "compute before HALTI2");
    if (!st.cs || !st.cs_ir || obj(st.cs)->stage != S::Stage::kCompute) return decline(self, "compute shader");
    if (!st.cs_ir->images.empty()) return decline(self, "compute images");
    CgOptions co;
    tex_fixes(d, st, *st.cs_ir, P::kStageCs, co);
    p.cs = variant(*obj(st.cs), *st.cs_ir, co);
    if (!p.cs) return decline(self, "out of memory");
    if (p.cs->why) return decline(self, p.cs->why);
    const Shader& sh = p.cs->sh;
    if (sh.instructions() > d.id.instruction_count) return decline(self, "shader instructions", sh.instructions());
    const uint32_t lx = sh.local_size[0], ly = sh.local_size[1], lz = sh.local_size[2];
    const uint32_t max_threads = d.id.thread_count && d.id.thread_count < 1024 ? d.id.thread_count : 1024;
    if (!lx || !ly || !lz || lx > 1024 || ly > 1024 || lz > 64 || uint64_t{lx} * ly * lz > max_threads)
        return decline(self, "compute workgroup size");
    if (dr.indirect.size) {
        if (dr.indirect.size < 12) return decline(self, "dispatch indirect buffer");
        if (!cpu_of(dr.indirect.vram, 12)) return decline(self, "dispatch indirect memory");
        if (resolve_indirect) {
            if (self->hw_wait_idle) self->hw_wait_idle(self);
            const uint8_t* ptr = cpu_of(dr.indirect.vram, 12);
            if (!ptr) return decline(self, "dispatch indirect memory");
            for (uint32_t i = 0; i < 3; ++i) {
                uint32_t v = 0;
                __builtin_memcpy(&v, ptr + i * 4, 4);
                p.groups[i] = abi::le32_to_cpu(v);
            }
        }
    } else {
        for (uint32_t i = 0; i < 3; ++i) p.groups[i] = dr.groups[i];
    }
    if (!dr.indirect.size || resolve_indirect) {
        if (p.groups[0] > 65535 || p.groups[1] > 65535 || p.groups[2] > 65535)
            return decline(self, "compute workgroup count");
    }
    for (uint32_t i = 0; i < sh.drv.size(); ++i) {
        if (sh.drv[i].kind != Shader::kDrvSbufAddr) continue;
        const uint32_t u = sh.drv[i].unit;
        if (u >= P::kMaxStorageBufs) return decline(self, "storage buffer unit", u);
        const P::Mem& m = st.sbuf[u];
        if (!m.size) return decline(self, "storage buffer unbound", u);
        if (m.vram & 3) return decline(self, "storage buffer alignment", u);
        if (!reachable(m.vram, m.size)) return decline(self, "display memory not mapped");
    }
    auto add_tex = [&](uint32_t hw, const P::TexBinding& b, uint32_t fix) -> bool {
        if (p.ntex >= te::kNUnits) return decline(self, "too many textures");
        if (b.tex.samples > 1 || b.tex.stencil) return decline(self, "compute texture");
        TexUse& u = p.tex[p.ntex];
        u = TexUse{};
        TexLayout l;
        if (!b.tex.driver_layout || !tex_layout(d.id, b.tex, l) || b.tex.mem.size < l.size)
            return decline(self, "texture layout");
        if (const char* why = tex_state(d.id, b, l, gpu_addr(b.tex.mem.vram), fix, u.s)) return decline(self, why);
        u.hw = hw, u.off = b.tex.mem.vram, u.bytes = l.size;
        if (!reachable(u.off, u.bytes)) return decline(self, "display memory not mapped");
        ++p.ntex;
        return true;
    };
    for (const S::Sampler& s : st.cs_ir->samplers) {
        if (s.unit >= g_lim.vs_units || s.unit >= P::kMaxUnits) return decline(self, "texture unit", s.unit);
        const P::TexBinding& b = st.tex[P::kStageCs][s.unit];
        if (!b.bound()) return decline(self, "texture unit without a texture", s.unit);
        if (!add_tex(g_lim.vs_sampler_base + s.unit, b, p.cs->opt.tex[s.unit])) return false;
    }
    for (const Shader::Fetch& f : sh.fetch) {
        P::TexBinding b = st.tex[P::kStageCs][f.unit];
        b.samp = P::Sampler{};
        b.samp.min = b.samp.mag = abi::PipeFilter::kNearest, b.samp.mip = abi::PipeMipFilter::kNone;
        b.samp.max_lod = 1000.0f;
        if (!add_tex(f.tex_id, b, 0)) return false;
    }
    for (uint32_t i = 0; i < st.cs_ir->cbufs.size(); ++i) {
        const uint32_t b = st.cs_ir->cbufs[i].binding;
        if (b >= P::kMaxCbufs) return decline(self, "cbuf binding", b);
        const P::CBuf& cb = st.cb[P::kStageCs][b];
        if (!cb.cpu && cb.mem.size && !cpu_of(cb.mem.vram, cb.mem.size)) return decline(self, "cbuf memory");
    }
    return true;
}

bool dispatch_supported(FbDev* self, const P::State& st, const P::Dispatch& dr) {
    CsPlan p;
    return plan_dispatch(self, *g_pipe.dev, st, dr, p, false);
}

bool dispatch(FbDev* self, P::State& st, const P::Dispatch& dr) {
    Device& d = *g_pipe.dev;
    CsPlan p;
    if (!plan_dispatch(self, d, st, dr, p, true)) return false;
    if (!p.groups[0] || !p.groups[1] || !p.groups[2]) return true;
    const Shader& sh = p.cs->sh;
    gpu::Vec<uint32_t> cu;
    if (!uniforms(st, *st.cs_ir, sh, P::kStageCs, cu, p.groups)) return decline(self, "compute uniforms");
    const uint32_t cn = sh.instructions();
    const uint32_t words = 128 + cn * 4 + static_cast<uint32_t>(cu.size()) + p.ntex * 64;
    Cmds* c = cmds(words);
    if (!c) return decline(self, "dispatch does not fit a command batch", words);
    for (uint32_t i = 0; i < sh.drv.size(); ++i)
        if (sh.drv[i].kind == Shader::kDrvSbufAddr)
            batch_uses(st.sbuf[sh.drv[i].unit].vram, st.sbuf[sh.drv[i].unit].size);
    for (uint32_t i = 0; i < p.ntex; ++i) batch_uses(p.tex[i].off, p.tex[i].bytes);

    // Pre-dispatch flush & sync
    c->state(gl::kPipeSelect, 0);
    c->state(gl::kFlushCache, gl::kFlushColor | gl::kFlushDepth | gl::kFlushTexture | gl::kFlushTextureVs |
                              gl::kFlushShaderL1 | gl::kFlushShaderL2);
    c->stall(sync::kFe, sync::kPe);

    // Load CS program onto unified VS/SH shader pipe
    if (d.id.instruction_count > 256) {
        c->states(r3::kUnifiedCode, sh.code.data(), cn * 4);
        c->state(r3::kVsRange, (cn - 1) << 16);
    } else {
        c->states(r3::kVsCode, sh.code.data(), cn * 4);
    }
    if (d.id.has(Feat::kHalti1)) {
        c->state(r3::kVsUniformBase, 0);
        if (!cu.empty()) c->states(r3::kUnifiedUniforms, cu.data(), static_cast<uint32_t>(cu.size()));
    } else if (!cu.empty()) {
        c->states(r3::kVsUniforms, cu.data(), static_cast<uint32_t>(cu.size()));
    }
    c->state(r3::kVsStart, 0);
    c->state(r3::kVsEnd, cn);
    c->state(r3::kVsTemps, sh.temps);
    c->state(r3::kVsInputCount, 2u | (1u << 8));
    c->state(r3::kVsOutputCount, 0);
    const uint32_t vin[4] = {0x00000100u, 0, 0, 0}; // t0 = local ID, t1 = workgroup ID
    c->states(r3::kVsInput, vin, 4);

    if (p.ntex) {
        Plan tp;
        tp.ntex = p.ntex;
        for (uint32_t i = 0; i < p.ntex; ++i) tp.tex[i] = p.tex[i];
        emit_textures(*c, d, tp);
    }

    // Program Vivante CL compute engine registers and kick dispatch
    const uint32_t gx = p.groups[0], gy = p.groups[1], gz = p.groups[2];
    const uint32_t lx = sh.local_size[0], ly = sh.local_size[1], lz = sh.local_size[2];
    const uint32_t dims = gz > 1 || lz > 1 ? 2u : (gy > 1 || ly > 1 ? 1u : 0u);
    const uint32_t glob_x = gx * lx, glob_y = gy * ly, glob_z = gz * lz;
    c->state(cl::kConfig, (dims & cl::kConfigDimMask) | (3u << cl::kConfigValueOrderShift));
    c->state(cl::kGlobalX, glob_x & 0xffffu);
    c->state(cl::kGlobalY, glob_y & 0xffffu);
    c->state(cl::kGlobalZ, glob_z & 0xffffu);
    c->state(cl::kWorkgroupX, cl::workgroup(lx, gx));
    c->state(cl::kWorkgroupY, cl::workgroup(ly, gy));
    c->state(cl::kWorkgroupZ, cl::workgroup(lz, gz));
    c->state(cl::kThreadAllocation, 1u);
    c->state(cl::kGlobalWorkOffsetX, 0);
    c->state(cl::kGlobalWorkOffsetY, 0);
    c->state(cl::kGlobalWorkOffsetZ, 0);
    c->state(cl::kWorkgroupCountX, gx - 1u);
    c->state(cl::kWorkgroupCountY, gy - 1u);
    c->state(cl::kWorkgroupCountZ, gz - 1u);
    c->state(cl::kWorkgroupSizeX, lx - 1u);
    c->state(cl::kWorkgroupSizeY, ly - 1u);
    c->state(cl::kWorkgroupSizeZ, lz - 1u);
    c->state(cl::kGlobalScaleX, 1u);
    c->state(cl::kGlobalScaleY, 1u);
    c->state(cl::kGlobalScaleZ, 1u);
    c->state(cl::kKicker, cl::kKick);

    // Post-dispatch cache flush & STALL sync
    c->state(gl::kFlushCache, gl::kFlushShaderL1 | gl::kFlushShaderL2 | gl::kFlushTexture | gl::kFlushTextureVs);
    c->stall(sync::kFe, sync::kPe);
    return !c->full();
}

P::Shader* shader_create(FbDev* self, const S::Module& ir) {
    if (ir.stage != S::Stage::kVertex && ir.stage != S::Stage::kFragment && ir.stage != S::Stage::kCompute)
        return decline(self, "shader stage"), nullptr;
    ShaderObj* o = gpu::make<ShaderObj>();
    if (!o) return nullptr;
    o->stage = ir.stage;
    // The variant GL draws use most: GL's clip range, B/G/R/A targets
    CgOptions opt;
    opt.clip_halfz = ir.stage == S::Stage::kVertex;
    Variant* v = variant(*o, ir, opt);
    if (!v || v->why) {
        decline(self, v ? v->why : "out of memory");
        free_obj(*o);
        gpu::destroy(o);
        return nullptr;
    }
    return reinterpret_cast<P::Shader*>(o);
}

void shader_destroy(FbDev*, P::Shader* sh) {
    ShaderObj* o = obj(sh);
    if (!o) return;
    free_obj(*o);
    gpu::destroy(o);
}

void caps(FbDev*, abi::PipeCaps& c) {
    const Device& d = *g_pipe.dev;
    c.level = c.hw_level = static_cast<uint32_t>(abi::PipeLevel::kSm3);
    c.features = abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatFlowControl |
                 (g_lim.ints() ? abi::kPipeFeatInteger | abi::kPipeFeatCompute : 0u) |
                 (d.id.has(Feat::kNonPowerOfTwo) ? abi::kPipeFeatNpot : 0u) |
                 abi::kPipeFeatTexCube | abi::kPipeFeatCubeFaces | abi::kPipeFeatShadow |
                 (d.id.halti() >= 0 ? abi::kPipeFeatTex3d | abi::kPipeFeatTexArray : 0u);
    if (g_lim.ints()) {
        c.max_cs_threads = d.id.thread_count && d.id.thread_count < 1024 ? d.id.thread_count : 1024;
        c.max_cs_size_x = 1024, c.max_cs_size_y = 1024, c.max_cs_size_z = 64;
        c.max_cs_shared = 16384;
        c.max_cs_storage_bufs = P::kMaxStorageBufs;
    }
    if (c.features & abi::kPipeFeatTex3d) c.features2 |= abi::kPipeFeat2Tex3dTarget;
    // 3D and array textures from HALTI0 (Mesa etnaviv_screen.c:319-324, 423-428), no cube map arrays
    c.max_tex_size = c.max_cube_size = d.id.has(Feat::kTexture8k) ? 8192 : 2048;
    c.max_tex3d_size = d.id.halti() >= 0 ? c.max_tex_size : 0, c.max_layers = d.id.halti() >= 0 ? c.max_tex_size : 1;
    c.max_fs_units = g_lim.fs_units < P::kMaxUnits ? g_lim.fs_units : P::kMaxUnits;
    c.max_vs_units = g_lim.vs_units < P::kMaxUnits ? g_lim.vs_units : P::kMaxUnits;
    c.max_targets = g_lim.rts;
    c.max_attribs = d.id.has(Feat::kHalti0) ? 16 : 10, c.max_varyings = g_lim.varyings < kMaxVaryings ? g_lim.varyings : kMaxVaryings;
    c.max_cbuf_vec4s = g_lim.uniforms;
    c.max_vs_insts = c.max_fs_insts = d.id.instruction_count > 256 ? d.id.instruction_count / 2 : 256;
    c.max_temps = g_lim.temps;
    // no core clips by distances: the FS kills by them (CgOptions::clip), two varyings at most
    c.max_clip_distances = 8;
    c.max_point_size = fbits(kMaxPointSize);
    c.max_line_width = fbits(d.id.has(Feat::kWideLine) && !d.id.has(Feat::kWidelineTriangleEmu) ? kMaxPointSize : 1.0f);
    // 2x and 4x on MSAA cores, no 2x on SMALL_MSAA ones (Mesa etnaviv_screen.c gpu_supports_msaa); 2x samples at
    // (2, 2) and (10, 10), 4x at the standard locations (Mesa etnaviv_state.c:544, 554)
    const bool msaa = d.id.has(Feat::kMsaa);
    c.sample_counts = 1u | (msaa && !d.id.has(Feat::kSmallMsaa) ? 2u : 0u) | (msaa ? 4u : 0u);
    if (c.sample_counts & 2u) c.sample_pos[0][0] = 0x22, c.sample_pos[0][1] = 0xaa;
    c.samples_bits = 0;
}

uint32_t fmt_caps(FbDev*, abi::PipeFmt f) {
    uint32_t pe = 0, cpp = 0, c = 0;
    bool swap = false;
    VFmt v;
    if (vertex_format(f, v) && (v.type != 9 || g_pipe.dev->id.has(Feat::kHalfFloat))) c |= abi::kFmtCapVertex;
    const uint32_t ms = g_pipe.dev->id.has(Feat::kMsaa) ? abi::kFmtCapMultisample : 0u;
    if (color_format(f, pe, cpp, swap)) c |= abi::kFmtCapRender | abi::kFmtCapBlend | ms;
    if (f == abi::PipeFmt::kZ16Unorm || f == abi::PipeFmt::kZ24UnormS8Uint) c |= abi::kFmtCapRender | ms;
    TexFmt t;
    if (tex_format(g_pipe.dev->id, f, t)) c |= abi::kFmtCapTexture | abi::kFmtCapFilter;
    return c;
}

// Clears as a quad over the targets: the clear colour from a fragment uniform, depth from a vertex uniform with the
// D3D clip range, stencil replaced with the clear value, under the scissor and the write masks; fs[n - 1] writes
// colour outputs 0 to n - 1
struct ClearQuad {
    S::Module vs, fs[P::kMaxTargets];
    P::Shader *dvs = nullptr, *dfs[P::kMaxTargets] = {};
    uint64_t vb = 0; // four corners, two floats each, in a sys BO
};
ClearQuad* g_clear = nullptr;

bool clear_quad(FbDev* self, P::State& st, const P::Clear& c) {
    const ClearQuad& q = *g_clear;
    const bool masks = !(c.mask & abi::kPipeClearNoMasks);
    P::State s;
    s.ncolor = st.ncolor;
    const uint32_t n = st.ncolor ? st.ncolor : 1;
    for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) {
        s.color[i] = st.color[i];
        s.blend[i].color_mask = c.mask & abi::kPipeClearColor ? (masks ? st.blend[i].color_mask & 0xfu : 0xfu) : 0u;
    }
    s.zs = st.zs, s.stencil = st.stencil, s.views = st.views;
    s.scissor_en = st.scissor_en, s.scissor = st.scissor;
    const P::Surface* first = &st.zs;
    for (uint32_t i = st.ncolor < P::kMaxTargets ? st.ncolor : P::kMaxTargets; i-- > 0;)
        if (st.color[i].valid()) first = &st.color[i];
    const P::Surface& t = *first;
    s.vp = {0, 0, static_cast<float>(t.width), static_cast<float>(t.height), 0.0f, 1.0f};
    s.rs.flags = abi::kPipeRsClipHalfZ;
    if (st.zs.valid()) {
        s.ds.depth_test = s.ds.depth_write = (c.mask & abi::kPipeClearDepth) && (!masks || st.ds.depth_write);
        s.ds.depth_func = abi::PipeCompare::kAlways;
        if (c.mask & abi::kPipeClearStencil) {
            s.ds.stencil = true;
            P::Stencil* both[2] = {&s.ds.front, &s.ds.back};
            for (P::Stencil* x : both) {
                x->func = abi::PipeCompare::kAlways, x->ref = c.stencil, x->mask = 0xff;
                x->fail = x->zfail = x->zpass = abi::PipeStencilOp::kReplace;
                x->writemask = masks ? st.ds.front.writemask : 0xff;
            }
        }
    }
    const float depth[4] = {c.depth < 0.0f ? 0.0f : c.depth > 1.0f ? 1.0f : c.depth, 0.0f, 0.0f, 1.0f};
    s.cb[0][0].cpu = reinterpret_cast<const uint8_t*>(depth), s.cb[0][0].bytes = sizeof(depth);
    s.cb[P::kStageFs][0].cpu = reinterpret_cast<const uint8_t*>(c.color), s.cb[P::kStageFs][0].bytes = sizeof(c.color);
    if (n > g_lim.rts || !q.dfs[n - 1]) return decline(self, "render targets", n);
    s.vs = q.dvs, s.fs = q.dfs[n - 1], s.vs_ir = &q.vs, s.fs_ir = &q.fs[n - 1];
    s.vb[0].mem = {q.vb, 32}, s.vb[0].stride = 8;
    s.attrib[0] = {0, 0, abi::PipeFmt::kR32G32Float, 0}, s.nattrib = 1;
    P::Draw dr;
    dr.prim = abi::PipePrim::kTriangleStrip, dr.count = 4;
    return draw(self, s, dr);
}

bool attach_clear(FbDev& fb) {
    if (!g_clear && !(g_clear = gpu::make<ClearQuad>())) return false;
    ClearQuad& q = *g_clear;
    if (q.dvs) shader_destroy(&fb, q.dvs);
    for (P::Shader* s : q.dfs)
        if (s) shader_destroy(&fb, s);
    q = ClearQuad{};
    q.vs.stage = S::Stage::kVertex;
    S::ConstBuf cb;
    cb.binding = 0, cb.vec4s = 1;
    q.vs.cbufs.push(cb);
    const uint32_t in = q.vs.input(S::Sem::kGeneric, 0), pos = q.vs.output(S::Sem::kPosition);
    q.vs.emit(S::Op::kMov, S::odst(pos, 0x3), S::isrc(in));
    q.vs.emit(S::Op::kMov, S::odst(pos, 0xc), S::csrc(0, 0, S::swz(0, 0, 0, 3)));
    q.dvs = shader_create(&fb, q.vs);
    if (!q.dvs) return false;
    for (uint32_t n = 1; n <= g_lim.rts && n <= P::kMaxTargets; ++n) {
        S::Module& fs = q.fs[n - 1];
        fs.stage = S::Stage::kFragment, fs.cbufs.push(cb);
        for (uint32_t i = 0; i < n; ++i) fs.emit(S::Op::kMov, S::odst(fs.output(S::Sem::kColor, static_cast<uint8_t>(i))), S::csrc(0, 0));
        if (!(q.dfs[n - 1] = shader_create(&fb, fs))) return false;
    }
    uint8_t* cpu = nullptr;
    if (!fb.hw_sys_take(&fb, kPage, q.vb, cpu)) return false;
    const float corners[8] = {-1, -1, 1, -1, -1, 1, 1, 1};
    __builtin_memcpy(cpu, corners, sizeof(corners));
    g_pipe.clear_quad = clear_quad;
    return true;
}

} // namespace

bool attach_draw(FbDev& fb, Device& d) {
    g_lim = shader_limits(d.id);
    g_ident = {}, g_ident_n = 0;
    g_stipple.clear();
    if (!g_line && !(g_line = gpu::make<LineDraw>())) return false;
    if (!bo_alloc(d, kPage, g_dummy)) return false;
    fb.pipe_caps = caps, fb.pipe_fmt_caps = fmt_caps;
    fb.pipe_shader_create = shader_create, fb.pipe_shader_destroy = shader_destroy;
    fb.pipe_draw = draw, fb.pipe_draw_supported = draw_supported;
    if (g_lim.ints()) fb.pipe_dispatch = dispatch, fb.pipe_dispatch_supported = dispatch_supported;
    return attach_clear(fb);
}

} // namespace fb::viv
