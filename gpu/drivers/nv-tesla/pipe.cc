// NVIDIA Tesla programmable pipeline: gpu::pipe draws and clears on the 3D class with G80 programs from cg/
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Methods follow Mesa src/gallium/drivers/nouveau/nv50 (nv50_state.c, nv50_state_validate.c, nv50_shader_state.c,
// nv50_vbo.c, nv50_tex.c, nv50_transfer.c) as summarized in docs/nv-tesla-3d.md. Surfaces and textures keep the
// gpu-srv linear layouts: depth draws render into the block-linear colour and zeta copies of accel3d.cc and
// textures are single-level pitch TICs. Other state runs in software per draw (pipe_draw_supported).

#include "accel.h"
#include "cg/line_aa.h"
#include "../nv-common/g80_state.h"
#include "../nv-common/units.h"
#include "core/mem.h"

namespace fb::nvt {

namespace P = gpu::pipe;
namespace S = gpu::shader;
using abi::PipeFmt;

namespace {
using nv::kHwUnits;
constexpr uint32_t kTexelBufferMax = 1u << 27; // Mesa nv50_screen max_texel_buffer_elements (TIC 4 WIDTH: 30 bits)
constexpr uint32_t kTexPipe = kTexEntries - kTexAccel;
constexpr uint32_t kTicUnits = kG80FetchTic + kG80FetchUnits; // TIC cache entries per stage, by TIC slot
// Program stages of a draw: vertex, fragment and geometry (pipe stage kStageGs)
constexpr uint32_t kDrvStages = 3;
constexpr uint32_t kDrvCp = kDrvStages; // compute sampler units, pipe stage 2
constexpr uint32_t kPipeStage[kDrvStages + 1] = {0, 1, P::kStageGs, 2};
constexpr uint32_t kHwStage[kDrvStages] = {kStageVp, kStageFp, kStageGp};
constexpr uint32_t kHwProg[kDrvStages] = {kProgVp, kProgFp, kProgGp};
} // namespace

struct QSlot {
    uint64_t vram;
    uint32_t seq;
    bool fence = false; // seq is the fence sequence of a report without a sequence word
};
namespace {
struct HwQuery;
// Query types the 3D counters report, per draw
constexpr abi::PipeQueryType kCounterType[] = {
    abi::PipeQueryType::kPrimsGenerated, abi::PipeQueryType::kPrimsWritten, abi::PipeQueryType::kIaVertices,
    abi::PipeQueryType::kIaPrims, abi::PipeQueryType::kVsInvocations, abi::PipeQueryType::kGsInvocations,
    abi::PipeQueryType::kGsPrims, abi::PipeQueryType::kClipInvocations, abi::PipeQueryType::kClipPrims,
    abi::PipeQueryType::kFsInvocations};
constexpr uint32_t kCounters = sizeof(kCounterType) / sizeof(kCounterType[0]);
}

constexpr uint32_t target_words(uint32_t n) { return 2 + 9 * (n ? n : 1) + 2 + kZetaWords + 2 + 3 + 3; }

constexpr uint32_t kMsWords = 2 + 5 + 2;

// Short word arrays compare inline: memcmp calls cost more than these compares
inline bool same_words(const uint32_t* a, const uint32_t* b, uint32_t n) {
    uint32_t diff = 0;
    for (uint32_t i = 0; i < n; ++i) diff |= a[i] ^ b[i];
    return !diff;
}

// Method words collected before they go to a Pb (Pb::mthd layout): state the draws compare with what they emitted
template <uint32_t N> struct Words {
    uint32_t w[N];
    uint32_t n = 0;
    void word(uint32_t v) { w[n++] = v; }
    template <class... V> void mthd(uint32_t subc, uint32_t m, V... v) {
        word(sizeof...(v) << 18 | subc << 13 | (m & 0x1ffc));
        (word(static_cast<uint32_t>(v)), ...);
    }
    bool operator==(const Words& o) const { return n == o.n && same_words(w, o.w, n); }
};

struct PipeCtx {
    struct TexCache {
        uint32_t words[16]{};
        uint32_t idx = 0;
        bool valid = false;
    };
    struct Access {
        uint64_t vram, bytes;
        uint32_t seq;
        bool write;
    };
    gpu::Vec<uint32_t> cb_shadow[kDrvStages][kCbSlots]; // words last uploaded to c[slot] of the stage
    gpu::Vec<uint32_t> scratch;
    bool cb_bound[kDrvStages][kCbSlots]{};
    uint64_t cb_obj[kDrvStages][kCbSlots]{};   // buffer object VA bound in place of the driver buffer, 0: none
    uint32_t cb_obj_bytes[kDrvStages][kCbSlots]{};
    TexCache tex[kDrvStages + 1][kTicUnits]; // the draw stages, then compute (kDrvCp); by TIC slot
    uint32_t tex_seq[kTexPipe]{};
    uint16_t tex_owner[kTexPipe]{};
    uint32_t tex_next = 0;
    gpu::Vec<Access> busy; // buffer ranges pipe draws read and SIFC writes, until their fence passes
    Mem stage;              // 2D-aligned staging for blit surfaces outside the 2D pitch rules
    Mem shadow[P::kMaxTargets]; // RGBA32F blend shadows of targets the hardware does not blend (draw_shadowed)
    uint32_t shadow_use[P::kMaxTargets]{};
    P::State shadow_st; // the draw on the shadows
    P::State aa_st;     // antialiased lines drawn as quads
    uint32_t fp_clamp = 0; // fragment program variant of the draws in progress: clamped targets (draw_shadowed)
    bool fp_aa = false;    // and line coverage (draw_aa_lines)
    uint32_t stage_use = 0;
    uint32_t busy_read = 0; // chan.seq when busy_prune last read the fence counter
    // State of the last draw that the next one compares with: a copy of all of P::State costs more than the draw
    struct Last {
        P::Viewport vp;
        bool scissor_en = false;
        P::Rect scissor;
        uint32_t views = 1, ncolor = 0, blend_targets = 0;
        P::View more_views[abi::kPipeMaxViewports - 1];
        P::Blend blend[P::kMaxTargets];
        float blend_color[4] = {};
        P::DepthStencil ds;
        bool zs_valid = false;
        P::Raster rs;
    } last;
    const Prog* last_vp = nullptr;
    const Prog* last_fp = nullptr;
    const Prog* last_gp = nullptr;
    uint32_t code_epoch = 0; // Accel::code_epoch last_vp/last_fp/last_gp were emitted at
    bool valid = false;     // `last` and the shadows match the hardware
    bool mem_dirty = true;  // buffer contents changed since the last draw
    bool busy3d = false;    // 3D work since the last 3D SERIALIZE
    bool busy2d = false;    // SIFC writes since the last 2D SERIALIZE
    bool cp_written = false; // dispatches since the last draw: its fetches wait for their writes
    uint32_t fetch_mask = 0xffff, inst_mask = 0xffff;
    uint32_t index_bias = 0, instance_base = 0, restart = 0, restart_index = 0;
    uint32_t fb_w = 0, fb_h = 0; // render area the viewport state was emitted for
    Words<target_words(P::kMaxTargets)> targets; // the target binding emitted last, current while valid
    Words<kMsWords> ms;                           // and the multisample state
    // Bindings and vertex inputs as emitted, current while valid (Mesa nv50 emits changed ones only); 0: unknown
    uint32_t tsc_bound[kDrvStages][kHwUnits]{}, tic_bound[kDrvStages][kTicUnits]{};
    uint32_t vtx[P::kMaxAttribs][7]{}; // VERTEX_ATTRIB_FORMAT, then VERTEX_ARRAY_FETCH and LIMIT or the constant
    uint32_t vtx_known = 0;            // locations whose vtx words are in the hardware
    // Texels written since the last texture cache invalidate (Mesa nv50: GPU_WRITING resources, barriers)
    struct Range {
        uint64_t vram, bytes;
    };
    gpu::Vec<Range> texel_writes; // ranges draws, clears, uploads and copies wrote
    uint32_t texel_eng = 0;       // EngTrace::count then: 2D and M2MF operations since write texels too
    bool texel_any = true;        // writes anywhere (compute, fixed-function draws, the CPU)
    Prog* null_fs = nullptr; // bound when the state has no fragment shader (depth-only passes)
    Prog* clear_vp = nullptr; // position from attribute 0 (stencil clears with a partial write mask)
    Prog* blit_vp = nullptr;  // conversion blits (blit_3d)
    Prog* blit_fp = nullptr;
    Prog* zs_fp[8] = {};   // depth blits per destination (zs_fp) without and with stencil
    // Occlusion reports: 16-byte slots {sequence, count, timestamp} in CPU-visible VRAM pages
    gpu::Vec<Mem> qpages;
    gpu::Vec<uint64_t> qfree;
    gpu::Vec<QSlot> qorphans; // slots of destroyed queries the GPU may still write
    uint32_t qseq = 0;
    HwQuery* prims[kCounters]{}; // open counter intervals (kPrimsGenerated, kPrimsWritten, statistics), counted per draw
    HwQuery* cs_query = nullptr; // open kCsInvocations interval
    bool samplecnt = false; // SAMPLECNT_ENABLE as last emitted
    bool so_on = false;      // STRMOUT_ENABLE as last emitted
    bool so_written = false; // stream output since the last SERIALIZE: later fetches wait for it
    gpu::Vec<P::StreamDecl> so_decl; // captured outputs STRMOUT_MAP was emitted for
    uint32_t so_nbuf = 0;
};

bool hw_blend(PipeFmt f);

namespace {
using nv::g80::blend_eq;
using nv::g80::blend_fac;
using nv::g80::color_mask;
using nv::g80::tex_fmt;

PipeCtx& ctx(Device& d) { return *d.accel->pipe; }

// Draws count samples only with count_samples (FbDev::pipe_query_*); clears and internal passes never.
void samplecnt(Pb& pb, PipeCtx& c, bool on) {
    if (c.samplecnt == on) return;
    pb.mthd(k3d, mSampleCntEnable, on ? 1u : 0u);
    c.samplecnt = on;
}
Prog* prog(P::Shader* s) { return reinterpret_cast<Prog*>(s); }
P::Shader* handle(Prog* p) { return reinterpret_cast<P::Shader*>(p); }
uint32_t mip(uint32_t v, uint32_t l) { return (v >> l) ? v >> l : 1; }
uint64_t va_of(const Device& d, uint64_t vram) { return kVmBase + d.scanout_vram + vram; }
bool overlaps(uint64_t a, uint64_t an, uint64_t b, uint64_t bn) { return a < b + bn && b < a + an; }

using nv::ev;
using nv::no;
// gpu-srv offsets are relative to the scanout base; the driver pools above them are off limits.
bool in_fb(const Device& d, uint64_t off, uint64_t bytes) {
    if (bytes && off <= d.base.vram_bytes && bytes <= d.base.vram_bytes - off) return true;
    // the blend shadows lie in driver VRAM beyond the FbDev range
    const PipeCtx* c = d.accel ? d.accel->pipe : nullptr;
    if (c && bytes)
        for (const Mem& m : c->shadow)
            if (m.size && off >= m.vram - d.scanout_vram && off - (m.vram - d.scanout_vram) <= m.size &&
                bytes <= m.size - (off - (m.vram - d.scanout_vram)))
                return true;
    return false;
}
uint32_t attr_used(const Prog& vp, uint32_t loc) { return vp.p.attr_en[loc / 8] >> (loc % 8 * 4) & 0xf; }

// ---- programs ----

// G80 has no gather or LOD query instruction: TG4 samples its footprint texels on a free unit bound to the
// same texture with a nearest filtering sampler, LODQ evaluates the LOD with the sampler state in c[].
// Pre-NVA0 has no seamless cube filtering (Mesa nv50_state.c: TEX_MISC_SEAMLESS_CUBE_MAP is NVA0+): the
// program filters cube maps from the nearest texels of the footprint on a free unit while c[] says seamless.
bool lower_tex(const S::Module& m, Prog& pr, S::Module& out, const char*& err) {
    uint32_t used = 0, gather = 0, cube = 0, shadow = 0;
    bool lodq = false;
    for (const S::Sampler& sp : m.samplers) used |= sp.unit < 32 ? 1u << sp.unit : 0u;
    for (const S::Inst& i : m.code) {
        if (i.op == S::Op::kTg4) gather |= i.unit < 32 ? 1u << i.unit : 0u;
        lodq = lodq || i.op == S::Op::kLodq;
        if (i.target == S::TexTarget::kCube || i.target == S::TexTarget::kShadowCube)
            cube |= i.unit < 32 ? 1u << i.unit : 0u, shadow |= i.target == S::TexTarget::kShadowCube && i.unit < 32 ? 1u << i.unit : 0u;
    }
    const bool seam = S::has_cube_filtering(m);
    auto take = [&](uint32_t& f) {
        f = 0;
        while (f < kHwUnits && (used >> f & 1)) ++f;
        return f < kHwUnits ? (used |= 1u << f, true) : false;
    };
    uint8_t gunit[32] = {}, sunit[32] = {};
    for (uint32_t u = 0, f; u < 32; ++u) {
        if (gather >> u & 1) {
            if (!take(f)) return err = "texture gather needs a free sampler unit", false;
            gunit[u] = static_cast<uint8_t>(f), pr.gather_mask |= 1u << f, pr.gather_src[f] = static_cast<uint8_t>(u);
        }
        if (seam && (cube >> u & 1)) {
            if (!take(f)) return err = "seamless cube map filtering needs a free sampler unit", false;
            sunit[u] = static_cast<uint8_t>(f), pr.seam_mask |= 1u << f, pr.seam_src[f] = static_cast<uint8_t>(u);
            pr.seam_shadow |= (shadow >> u & 1) << f;
        }
    }
    uint32_t b = 0;
    for (const S::ConstBuf& cb : m.cbufs)
        if (cb.binding >= b) b = cb.binding + 1u;
    if ((lodq || seam) && b + 1 >= kCbSlots) return err = "texture LOD query or cube filtering needs a free constant buffer", false;
    if (!S::lower_gather_lodq(m, gunit, static_cast<uint16_t>(b), out, seam ? sunit : nullptr)) return err = "out of memory", false;
    for (const S::ConstBuf& cb : out.cbufs)
        if (cb.binding == b) pr.lodq_cb = b + 1, pr.lodq_units = cb.vec4s / S::kLodqVec4sPerUnit;
    return true;
}

// Storage image texel layout of a format, bits[0] 0 when the shader cannot convert it
G80ImgFmt img_fmt(PipeFmt f) {
    G80ImgFmt r;
    switch (f) {
    case PipeFmt::kR11G11B10Float: r.bits[0] = r.bits[1] = 11, r.bits[2] = 10, r.kind = kImgFloat; return r;
    case PipeFmt::kR10G10B10A2Unorm: r.bits[0] = r.bits[1] = r.bits[2] = 10, r.bits[3] = 2; return r;
    case PipeFmt::kR10G10B10A2Uint: r.bits[0] = r.bits[1] = r.bits[2] = 10, r.bits[3] = 2, r.kind = kImgUint; return r;
    case PipeFmt::kB5G6R5Unorm: r.bits[0] = r.bits[2] = 5, r.bits[1] = 6, r.bgra = true; return r;
    case PipeFmt::kB5G5R5A1Unorm: r.bits[0] = r.bits[1] = r.bits[2] = 5, r.bits[3] = 1, r.bgra = true; return r;
    case PipeFmt::kB4G4R4A4Unorm: r.bits[0] = r.bits[1] = r.bits[2] = r.bits[3] = 4, r.bgra = true; return r;
    case PipeFmt::kB8G8R8A8Unorm: r.bits[0] = r.bits[1] = r.bits[2] = r.bits[3] = 8, r.bgra = true; return r;
    case PipeFmt::kB8G8R8A8Srgb: r.bits[0] = r.bits[1] = r.bits[2] = r.bits[3] = 8, r.bgra = r.srgb = true; return r;
    case PipeFmt::kR8G8B8A8Srgb: r.bits[0] = r.bits[1] = r.bits[2] = r.bits[3] = 8, r.srgb = true; return r;
    case PipeFmt::kNone: case PipeFmt::kCount: case PipeFmt::kR9G9B9E5Float: return r;
    default: break;
    }
    const P::FmtInfo& fi = P::fmt_info(f);
    const uint32_t b = fi.comps ? fi.bytes * 8u / fi.comps : 0;
    if (fi.compressed || fi.srgb || fi.bgra || fi.bytes % fi.comps || (b != 8 && b != 16 && b != 32)) return r;
    static constexpr uint8_t kKind[] = {kImgUnorm, kImgSnorm, kImgUint, kImgSint, kImgFloat};
    if (fi.kind > P::kFloat || (fi.kind == P::kFloat && b == 8) || ((fi.kind == P::kUnorm || fi.kind == P::kSnorm) && b == 32))
        return r;
    r.kind = kKind[fi.kind];
    for (uint32_t i = 0; i < fi.comps; ++i) r.bits[i] = static_cast<uint8_t>(b);
    return r;
}

Prog* prog_create(Device& d, const S::Module& in, uint32_t targets = 1, const G80ImgFmt* img = nullptr, uint32_t clamp = 0) {
    const bool cs = in.stage == S::Stage::kCompute;
    if (cs && !d.accel->cp_ok) return no(d, "compute init"), nullptr;
    Prog* pr = gpu::make<Prog>();
    if (!pr) return no(d, "out of memory"), nullptr;
    if (cs && !in.images.empty() && !img) { // formats come with the bindings: pipe_cp_variant
        pr->stage = in.stage, pr->img_shell = true;
        return pr;
    }
    const char* err = nullptr;
    S::Module low;
    const bool lower = S::has_gather_lodq(in) || S::has_cube_filtering(in);
    bool ok = !lower || lower_tex(in, *pr, low, err);
    const S::Module& m = lower ? low : in;
    G80Options o;
    o.max_local_bytes = kG80LocalMax;
    o.color0_broadcast = pr->color0_all = m.stage == S::Stage::kFragment && m.color0_all;
    o.targets = targets;
    o.clamp_unorm = static_cast<uint8_t>(clamp), o.clamp_snorm = static_cast<uint8_t>(clamp >> 8);
    if (cs) {
        // Striped $r: a register of a warp takes half a 64-word group (envytools mp.xml LOC0), two warps share
        // one, so a block needs ceil(warps / 2) * REG_ALLOC_TEMP groups of 128 (8192 registers, 256 from GT200)
        const uint32_t pairs = (in.local_size[0] * in.local_size[1] * in.local_size[2] + 63) / 64;
        const uint32_t lim = (d.chip->chipset >= 0xa0 ? 256 : 128) / pairs;
        o.max_gprs = lim < o.max_gprs ? lim : o.max_gprs;
    }
    uint8_t map[32];
    bool remap = false;
    if (ok && !nv::map_units(m, map, pr->unit_src, remap)) ok = false, err = "more than 16 sampler units or 32 texture units in a stage";
    o.unit_map = remap ? map : nullptr;
    o.image_fmt = img;
    ok = ok && g80_compile(m, o, pr->p, &err);
    pr->stage = m.stage;
    for (const S::Io& io : m.stage == S::Stage::kFragment ? m.inputs : m.outputs)
        if (ok && !pr->io.push(io)) ok = false, err = "out of memory";
    for (const S::Io& io : m.inputs)
        if (ok && m.stage == S::Stage::kGeometry && !pr->gp_in.push(io)) ok = false, err = "out of memory";
    pr->gs_in_prim = m.gs_in;
    pr->evictable = true;
    if (ok && !tls_reserve(d, pr->p.local_bytes)) {
        (void)no(d, "no VRAM for the program's local memory", pr->p.local_bytes);
        gpu::destroy(pr);
        return nullptr;
    }
    if (ok && !code_upload(d, *pr)) {
        (void)no(d, "program larger than its code window", static_cast<uint32_t>(pr->p.code.size() * 4));
        gpu::destroy(pr);
        return nullptr;
    }
    if (!ok) {
        if (err) d.log(err);
        (void)no(d, err ? err : "code generator");
        gpu::destroy(pr);
        return nullptr;
    }
    return pr;
}

constexpr uint32_t kLinkageFlags = abi::kPipeRsTwoSide | abi::kPipeRsProgPointSize | abi::kPipeRsPointSprite;

// Interpolant slots the linkage needs: HPOS, clip distances, back colours, FP input components and the point size.
bool linkage_fits(const Prog& vp, const Prog& fp, bool two_side) {
    uint32_t n = 4 + (vp.p.clip_mask || vp.p.cull_mask ? 8 : 0) + (vp.p.point_size ? 1 : 0);
    bool colors = two_side;
    for (size_t i = 0; i < fp.p.inputs.size(); ++i) {
        const G80Io& in = fp.p.inputs[i];
        const uint32_t k = __builtin_popcount(in.mask);
        colors = colors && in.ir_index < fp.io.size() && fp.io[in.ir_index].sem == S::Sem::kColor;
        n += colors ? 2 * k : k;
    }
    return n <= kLinkSlots;
}

Prog* null_fs(Device& d) {
    PipeCtx& c = ctx(d);
    if (!c.null_fs) {
        S::Module m;
        m.stage = S::Stage::kFragment;
        m.emit(S::Op::kRet);
        if (!m.failed()) c.null_fs = prog_create(d, m);
    }
    return c.null_fs;
}

Prog* clear_vp(Device& d) {
    PipeCtx& c = ctx(d);
    if (!c.clear_vp) {
        S::Module m;
        m.stage = S::Stage::kVertex;
        const uint32_t pos = m.input(S::Sem::kGeneric, 0, S::Interp::kSmooth, 0x3);
        const uint32_t out = m.output(S::Sem::kPosition);
        const uint32_t k = m.imm_f(0.0f, 1.0f, 0.0f, 0.0f);
        m.emit(S::Op::kMov, S::odst(out, 0x3), S::isrc(pos));
        m.emit(S::Op::kMov, S::odst(out, 0xc), S::msrc(k, S::swz(0, 0, 0, 1)));
        if (!m.failed()) c.clear_vp = prog_create(d, m);
    }
    return c.clear_vp;
}

// Conversion blits: one triangle over the viewport from the vertex id, (-1,-1) (3,-1) (-1,3)
Prog* blit_vp(Device& d) {
    PipeCtx& c = ctx(d);
    if (!c.blit_vp) {
        S::Module m;
        m.stage = S::Stage::kVertex;
        const uint32_t id = m.input(S::Sem::kVertexId, 0, S::Interp::kFlat, 0x1);
        const uint32_t out = m.output(S::Sem::kPosition);
        const uint32_t k = m.imm_u(1, 2, 1, 0), f = m.imm_f(4.0f, -1.0f, 0.0f, 1.0f), r = m.temp();
        m.emit(S::Op::kAnd, S::rdst(r, 0x3), S::isrc(id, S::swz_rep(0)), S::msrc(k)); // id & 1, id & 2
        m.emit(S::Op::kShl, S::rdst(r, 0x2), S::rsrc(r), S::msrc(k, S::swz_rep(2)));  // (id & 2) << 1 = 4 or 0
        m.emit(S::Op::kShl, S::rdst(r, 0x1), S::rsrc(r), S::msrc(k, S::swz_rep(1)));  // (id & 1) << 2
        m.emit(S::Op::kI2F, S::rdst(r, 0x3), S::rsrc(r));
        m.emit(S::Op::kAdd, S::odst(out, 0x3), S::rsrc(r), S::msrc(f, S::swz_rep(1)));
        m.emit(S::Op::kMov, S::odst(out, 0xc), S::msrc(f, S::swz(0, 0, 2, 3)));
        if (!m.failed()) c.blit_vp = prog_create(d, m);
    }
    return c.blit_vp;
}

// Samples unit 0 with unnormalized coordinates: source = window position * c0.xy + c0.zw
Prog* blit_fp(Device& d) {
    PipeCtx& c = ctx(d);
    if (!c.blit_fp) {
        S::Module m;
        m.stage = S::Stage::kFragment;
        const uint32_t pos = m.input(S::Sem::kFragCoord, 0, S::Interp::kNoPerspective, 0x3);
        const uint32_t out = m.output(S::Sem::kColor, 0);
        m.cbuf(0, 1);
        m.sampler(0, S::TexTarget::k2D);
        const uint32_t r = m.temp();
        m.emit(S::Op::kMad, S::rdst(r, 0x3), S::isrc(pos), S::csrc(0, 0), S::csrc(0, 0, S::swz(2, 3, 2, 3)));
        S::Inst& in = m.emit(S::Op::kTex, S::odst(out), S::rsrc(r, S::swz(0, 1, 1, 1)));
        in.unit = 0, in.target = S::TexTarget::k2D;
        if (!m.failed()) c.blit_fp = prog_create(d, m);
    }
    return c.blit_fp;
}

// Depth blits (Mesa nv50_blitter_make_fp Z24S8 / ZS modes): depth from unit 0 in the source's zeta format, stencil
// from unit 1 through a kSwzStencil view, packed into the colour view of the destination format f (zs_view)
Prog* zs_fp(Device& d, PipeFmt f, bool stencil) {
    const uint32_t k = f == PipeFmt::kZ24UnormS8Uint ? 0u : f == PipeFmt::kZ32Float ? 1u : f == PipeFmt::kZ16Unorm ? 3u : 2u;
    const bool st = stencil && (k == 0 || k == 2);
    PipeCtx& c = ctx(d);
    Prog*& p = c.zs_fp[k * 2 + st];
    if (!p) {
        S::Module m;
        m.stage = S::Stage::kFragment;
        const uint32_t pos = m.input(S::Sem::kFragCoord, 0, S::Interp::kNoPerspective, 0x3);
        const uint32_t out = m.output(S::Sem::kColor, 0);
        m.cbuf(0, 1);
        m.sampler(0, S::TexTarget::k2D);
        if (st) m.sampler(1, S::TexTarget::k2D);
        const uint32_t r = m.temp(), t = m.temp(), w = m.temp();
        m.emit(S::Op::kMad, S::rdst(r, 0x3), S::isrc(pos), S::csrc(0, 0), S::csrc(0, 0, S::swz(2, 3, 2, 3)));
        S::Inst& tz = m.emit(S::Op::kTex, S::rdst(t, 0x1), S::rsrc(r, S::swz(0, 1, 1, 1)));
        tz.unit = 0, tz.target = S::TexTarget::k2D;
        if (st) {
            S::Inst& ts = m.emit(S::Op::kTex, S::rdst(t, 0x2), S::rsrc(r, S::swz(0, 1, 1, 1)));
            ts.unit = 1, ts.target = S::TexTarget::k2D;
        } else {
            m.emit(S::Op::kMov, S::rdst(t, 0x2), S::msrc(m.imm_u(0, 0, 0, 0)));
        }
        if (k == 2) {
            m.emit(S::Op::kMov, S::odst(out, 0x3), S::rsrc(t));
        } else {
            const uint32_t sh = m.imm_u(0, 8, 16, 24), ff = m.imm_u(0xff, 0, 0, 0);
            const uint32_t kf = m.imm_f(16777215.0f, 65535.0f, 1.0f / 255.0f, 0.0f);
            if (k != 1) { // unorm24 / unorm16 depth rounded to nearest (z * max + 0.5 would round 1.0 up past max)
                m.emit(S::Op::kMul, S::rdst(w, 0x1), S::rsrc(t, S::swz_rep(0)), S::msrc(kf, S::swz_rep(k == 3 ? 1 : 0)));
                m.emit(S::Op::kRound, S::rdst(w, 0x1), S::rsrc(w, S::swz_rep(0)));
                m.emit(S::Op::kF2U, S::rdst(w, 0x1), S::rsrc(w, S::swz_rep(0)));
            } else {
                m.emit(S::Op::kMov, S::rdst(w, 0x1), S::rsrc(t, S::swz_rep(0)));
            }
            if (k == 0) { // stencil in the top byte
                m.emit(S::Op::kShl, S::rdst(t, 0x2), S::rsrc(t, S::swz_rep(1)), S::msrc(sh, S::swz_rep(3)));
                m.emit(S::Op::kOr, S::rdst(w, 0x1), S::rsrc(w, S::swz_rep(0)), S::rsrc(t, S::swz_rep(1)));
            }
            m.emit(S::Op::kUShr, S::rdst(w), S::rsrc(w, S::swz_rep(0)), S::msrc(sh));
            m.emit(S::Op::kAnd, S::rdst(w), S::rsrc(w), S::msrc(ff, S::swz_rep(0)));
            m.emit(S::Op::kU2F, S::rdst(w), S::rsrc(w));
            m.emit(S::Op::kMul, S::odst(out), S::rsrc(w), S::msrc(kf, S::swz_rep(2)));
        }
        if (!m.failed()) p = prog_create(d, m);
    }
    return p;
}

uint32_t src_unit(const Prog& p, uint32_t u) {
    return p.gather_mask >> u & 1 ? p.gather_src[u] : p.seam_mask >> u & 1 ? p.seam_src[u] : p.unit_src[u];
}

// Binding hardware unit u of stage s samples: a gather unit has its source unit's texture with the nearest
// filtering sampler.
const P::TexBinding& unit_binding(const P::State& st, const Prog& p, uint32_t s, uint32_t u, P::TexBinding& tmp) {
    if (p.seam_mask >> u & 1) {
        const P::TexBinding& src = st.tex[kPipeStage[s]][p.seam_src[u]];
        const bool sh = p.seam_shadow >> u & 1;
        tmp.tex = P::seam_texture(src.tex, sh), tmp.samp = P::seam_sampler(src.samp);
        return tmp;
    }
    if (!(p.gather_mask >> u & 1)) return st.tex[kPipeStage[s]][p.unit_src[u]];
    const P::TexBinding& src = st.tex[kPipeStage[s]][p.gather_src[u]];
    tmp.tex = src.tex, tmp.samp = P::gather_sampler(src.samp);
    return tmp;
}

// The fragment program of a draw: gl_FragColor programs are compiled per render target count.
// Uploads a program evicted from its code window again; START_ID is emitted anew after any eviction.
bool resident(Device& d, const Prog* p) {
    if (!p) return false;
    Prog& pr = *const_cast<Prog*>(p);
    if (!pr.bytes && !code_upload(d, pr)) return false;
    PipeCtx& c = ctx(d);
    if (c.code_epoch != d.accel->code_epoch) c.code_epoch = d.accel->code_epoch, c.last_vp = c.last_fp = c.last_gp = nullptr;
    return true;
}

// The draw's fragment program with the colour results of the targets in clamp clamped and with antialiased line
// coverage for aa (variant_key), built on first use
Prog* fp_variant(Device& d, const P::State& st, uint32_t clamp, bool aa) {
    Prog* fp = st.fs ? prog(st.fs) : nullptr;
    if (!fp || !st.fs_ir) return nullptr;
    const uint32_t targets = fp->color0_all && st.ncolor > 1 ? st.ncolor : 1;
    const uint32_t key = clamp | targets << 16 | (aa ? kVariantLineAa : 0u);
    for (Prog* v : fp->variants)
        if (v->variant_key == key) return v;
    S::Module lm;
    uint16_t b = 0;
    if (aa && !line_aa_fs(*st.fs_ir, lm, &b)) return no(d, "line coverage program"), nullptr;
    Prog* v = prog_create(d, aa ? lm : *st.fs_ir, targets, nullptr, clamp);
    if (!v) return nullptr;
    v->variant_key = key, v->color0_all = false, v->line_cb = aa ? b + 1u : 0u;
    if (!fp->variants.push(v)) {
        code_free(d, *v);
        gpu::destroy(v);
        return nullptr;
    }
    return v;
}

const Prog* fp_for(Device& d, const P::State& st) {
    if (!st.fs) return null_fs(d);
    Prog* fp = prog(st.fs);
    const PipeCtx& c = ctx(d);
    if (c.fp_clamp || c.fp_aa) return fp_variant(d, st, c.fp_clamp, c.fp_aa);
    if (!fp->color0_all || st.ncolor < 2 || st.ncolor > P::kMaxTargets) return fp;
    Prog*& v = fp->bcast[st.ncolor - 1];
    if (!v && st.fs_ir) v = prog_create(d, *st.fs_ir, st.ncolor);
    return v;
}

// ---- support checks: everything else runs in software ----

// Colour copies count 4-byte texels: the pitch holds whole pixels and whole 4-byte texels.
bool pitch_surf_ok(const Device& d, const P::Surface& s) {
    const uint32_t b = P::fmt_info(s.fmt).bytes;
    return in_fb(d, s.mem.vram, s.mem.size) && b && s.pitch && !(s.pitch & 3) && !(s.pitch % b) && s.pitch / b >= s.width &&
           s.width && s.height && s.width <= 8192 && s.pitch / 4 <= 8192 && s.height <= 8192 && uint64_t{s.pitch} * s.height <= s.mem.size;
}

// Linear render targets and their 2D copies need 64-byte pitches and 256-byte bases (DATA_ERROR otherwise).
bool pitch_aligned(const Device& d, const P::Surface& s) { return !(s.pitch & 63) && !((d.scanout_vram + s.mem.vram) & 0xff); }
uint64_t native_slice_va(const Device& d, const P::Surface& s);
uint64_t ms_vram(const Device& d, const P::Surface& s);

// Zeta format of a depth format, kZetaFmtNone for others
uint8_t zeta_fmt(PipeFmt f) {
    return f == PipeFmt::kZ24UnormS8Uint ? kZetaFmtZ24S8 : f == PipeFmt::kZ32Float ? kZetaFmtZ32 :
           f == PipeFmt::kZ32FloatS8X24Uint ? kZetaFmtZ32S8 : kZetaFmtNone;
}

// Colour view of the texels of a depth format, for copies within that format (as Mesa
// nv50_blit_zeta_to_colour_format); bytes copy exactly through UNORM8 channels, the depth and stencil words of
// Z32_FLOAT_S8X24 as integers. kNone without one.
PipeFmt zs_view(PipeFmt f) {
    if (f == PipeFmt::kZ24UnormS8Uint || f == PipeFmt::kZ32Float) return PipeFmt::kR8G8B8A8Unorm;
    if (f == PipeFmt::kZ32FloatS8X24Uint) return PipeFmt::kR32G32Uint;
    return f == PipeFmt::kZ16Unorm ? PipeFmt::kR8G8Unorm : PipeFmt::kNone;
}
// Format a colour target draws in: depth formats bound as colour targets by the depth blits (in place in their zeta
// storage type, as Mesa nv50_blit_set_dst) take their colour view
// Colour BOs in the driver layout (ColorSurf::tiling): kTiled | tile mode, one block-linear level
constexpr uint32_t kTiled = 0x100;
inline bool placed(const P::Surface& s) { return !s.pitch || s.tiling || s.driver_zs; }
inline bool placed(const P::Texture& t) { return t.driver_layout || t.tiling || t.driver_zs; }
// Window of the storage type of a driver-layout format: zeta kinds for depth (the 3D and texture units trap on others)
inline uint64_t bl_base(PipeFmt f) {
    const uint8_t z = zeta_fmt(f);
    return z != kZetaFmtNone ? zeta_view(z) : native_base(P::fmt_info(f).bytes);
}

PipeFmt rt_view(PipeFmt f) { return P::fmt_info(f).kind == P::kDepth ? zs_view(f) : f; }

// Pitch targets may draw through the colour copies, which hold raw bytes in 4-byte texels (unaligned pitches, depth),
// 16-byte texels in BLOCKLINEAR_128 storage. Driver-layout slices are drawn in place, 16-byte ones through the
// BLOCKLINEAR_128 window (native_base).
bool colour_ok(const Device& d, const P::Surface& s) {
    const uint32_t bytes = P::fmt_info(s.fmt).bytes;
    if (!nv::g80::rt_fmt(rt_view(s.fmt)) || (rt_view(s.fmt) != s.fmt && s.samples < 2 && !placed(s)))
        return no(d, "colour target format", ev(s.fmt));
    if (s.samples > 1) return ms_vram(d, s) != ~0ull || no(d, "multisampled colour target");
    if (placed(s)) return native_slice_va(d, s) || no(d, "colour target in a driver layout");
    if (bytes == 4) return pitch_surf_ok(d, s) || no(d, "colour target pitch");
    return (in_fb(d, s.mem.vram, s.mem.size) && s.width && s.height && s.width <= 8192 && s.height <= 8192 &&
            !(s.pitch % bytes) && s.pitch / bytes >= s.width && uint64_t{s.pitch} * s.height <= s.mem.size) ||
           no(d, "colour target pitch");
}

// ---- driver layout (pipe_tex_size): block-linear levels in the texture's own storage, laid out as Mesa
// nv50_miptree_init_layout_tiled with GOB depth 1: 3D slices lie one slice size apart within their level.

struct BlDims {
    uint32_t w = 0, h = 0, depth = 1, levels = 1, bpp = 0;
    bool d3 = false;       // depth counts the slices of a 3D texture, else layers each holding a chain
    uint32_t tile0 = ~0u;  // tile mode of level 0 if not the usual one (colour BOs, color_layout)
};

struct BlLevel {
    uint64_t off = 0, slice = 0; // from the start of a layer; bytes of one 2D slice
    uint32_t pitch = 0, rows = 0, tile = 0;
};

BlDims bl_dims(const P::Texture& t) {
    if (t.driver_zs) return {t.width, t.height, 1, 1, P::fmt_info(t.fmt).bytes, false};
    if (t.tiling) return {t.width, t.height, 1, 1, P::fmt_info(t.fmt).bytes, false, t.tiling & 0xff};
    return {t.width, t.height, t.depth, t.levels, P::fmt_info(t.fmt).bytes, t.target == abi::PipeTexTarget::k3D};
}
BlDims bl_dims(const P::Surface& s) {
    if (s.driver_zs) return {s.width, s.height, 1, 1, P::fmt_info(s.fmt).bytes, false};
    if (s.tiling) return {s.width, s.height, 1, 1, P::fmt_info(s.fmt).bytes, false, s.tiling & 0xff};
    return {s.tex_width, s.tex_height, s.depth, s.levels, P::fmt_info(s.fmt).bytes, s.target == abi::PipeTexTarget::k3D};
}

// GOB height of a level of ny rows (nv50_tex_choose_tile_dims): the hardware halves it while half covers the level
uint32_t bl_tile(uint32_t ny) {
    ny *= 2;
    return ny > 64 ? 0x40u : ny > 32 ? 0x30u : ny > 16 ? 0x20u : ny > 8 ? 0x10u : 0u;
}
inline uint32_t bl_tile_rows(uint32_t tile) { return 4u << (tile >> 4 & 0xf); }
inline uint32_t bl_align(uint32_t v, uint32_t a) { return (v + a - 1) & ~(a - 1); }

BlLevel bl_level(const BlDims& b, uint32_t level) {
    BlLevel o;
    for (uint32_t l = 0;; ++l) {
        o.tile = l || b.tile0 == ~0u ? bl_tile(mip(b.h, l)) : b.tile0, o.pitch = bl_align(mip(b.w, l) * b.bpp, 64);
        o.rows = bl_align(mip(b.h, l), bl_tile_rows(o.tile)), o.slice = uint64_t{o.pitch} * o.rows;
        if (l == level) return o;
        o.off += o.slice * (b.d3 ? mip(b.depth, l) : 1);
    }
}

// Layers hold whole chains, aligned to the block size of level 0
uint64_t bl_layer_stride(const BlDims& b) {
    const uint64_t chain = bl_level(b, b.levels).off, a = 64u * bl_tile_rows(bl_tile(b.h));
    return b.d3 || b.depth <= 1 ? chain : (chain + a - 1) / a * a;
}
uint64_t bl_size(const BlDims& b) { return bl_layer_stride(b) * (b.d3 ? 1 : b.depth); }

// Start of slice or layer z of a level
uint64_t bl_offset(const BlDims& b, uint32_t level, uint32_t z, BlLevel& lv) {
    lv = bl_level(b, level);
    return b.d3 ? lv.off + z * lv.slice : z * bl_layer_stride(b) + lv.off;
}

bool layered_target(abi::PipeTexTarget t) {
    using T = abi::PipeTexTarget;
    return t == T::k1DArray || t == T::k2DArray || t == T::kCube || t == T::kCubeArray;
}

// Uncompressed colour textures of a raw 2D copy format, depth formats with a zeta storage type
bool native_fmt(const P::Texture& t) {
    const P::FmtInfo& fi = P::fmt_info(t.fmt);
    return t.samples == 1 && !fi.compressed && (fi.kind != P::kDepth || zeta_fmt(t.fmt) != kZetaFmtNone) && tex_fmt(t.fmt).size && raw_2d_fmt(fi.bytes) &&
           t.width && t.width <= 8192 && t.height <= 8192 && t.depth && t.depth <= 2048 && t.levels <= abi::kMaxTexLevels;
}

// New textures in the driver layout: 3D ones always, the others with tiling on. Storage images stay pitch, the compute
// programs address them so. TICs of the G80 class cannot start at a level of a layered chain.
bool native_ok(const Device& d, const P::Texture& t) {
    using T = abi::PipeTexTarget;
    if (!native_fmt(t) || (t.use & abi::kTexUseStorage)) return false;
    return t.target == T::k3D || (d.tiling && (t.target == T::k1D || t.target == T::k2D || t.target == T::kRect ||
                                               (layered_target(t.target) && d.chip->cls_3d > 0x5097)));
}

// Block-linear 2D view of a level and slice of a driver-layout surface (pitch 0)
struct BlSlice {
    uint64_t va = 0;     // 0: does not fit its storage
    uint64_t off = 0;    // from the start of the storage
    uint64_t stride = 0; // to the next slice or layer
    uint32_t pitch = 0, rows = 0, tile = 0;
};

BlSlice native_slice(const Device& d, const P::Surface& s) {
    BlSlice o;
    const BlDims b = bl_dims(s);
    const uint32_t slices = b.d3 ? mip(b.depth, s.level) : b.depth;
    if (!placed(s) || !in_fb(d, s.mem.vram, s.mem.size) || ((d.scanout_vram + s.mem.vram) & 0xff) || !s.width || !s.height ||
        s.width > 8192 || s.height > 8192 || !b.w || b.w > 8192 || b.h > 8192 || s.level >= b.levels ||
        b.levels > abi::kMaxTexLevels || s.layer >= slices || bl_size(b) > s.mem.size)
        return o;
    BlLevel lv;
    o.off = bl_offset(b, s.level, s.layer, lv);
    o.stride = b.d3 ? lv.slice : bl_layer_stride(b), o.pitch = lv.pitch, o.rows = lv.rows, o.tile = lv.tile;
    o.va = bl_base(s.fmt) + d.scanout_vram + s.mem.vram + o.off;
    return o;
}
uint64_t native_slice_va(const Device& d, const P::Surface& s) { return native_slice(d, s).va; }

// ---- multisampled surfaces (pipe_tex_size): a block-linear image of (w << sx) x (h << sy) samples per layer;
// sample i of pixel (x, y) is ((x << sx) + i % (1 << sx), (y << sy) + i >> sx) (envytools g80-surface MS2/4/8)

struct MsShape {
    uint32_t sx, sy, mode; // MULTISAMPLE_MODE
};
bool ms_shape(uint32_t samples, MsShape& m) {
    m = samples == 2 ? MsShape{1, 0, 1} : samples == 4 ? MsShape{1, 1, 2} : samples == 8 ? MsShape{2, 1, 3} : MsShape{0, 0, 0};
    return m.mode != 0;
}

// Storage type (Mesa nv50_mt_choose_storage_type, uncompressed): zeta kinds per sample count; colour MS4/MS8 types
// for 32 and 64-bit texels, BLOCKLINEAR_128 for 16-byte ones up to MS4, BLOCKLINEAR otherwise. 0: not here.
uint32_t ms_kind(PipeFmt f, uint32_t samples) {
    const uint32_t ms = static_cast<uint32_t>(__builtin_ctz(samples));
    if (f == PipeFmt::kZ24UnormS8Uint) return kKindZ24S8 + ms;
    if (f == PipeFmt::kZ32Float) return kKindZ32 + ms;
    if (f == PipeFmt::kZ32FloatS8X24Uint) return kKindZ32S8 + ms;
    const uint32_t bytes = P::fmt_info(f).bytes;
    if (P::fmt_info(f).kind == P::kDepth || !nv::g80::rt_fmt(f)) return 0;
    if (bytes == 16) return ms < 3 ? kKindBlockLinear128 : 0;
    if (ms < 2 || bytes < 4) return kKindBlockLinear;
    return (bytes == 4 ? 0x78u : 0x7cu) + (ms - 2);
}

uint64_t ms_layer_bytes(PipeFmt f, uint32_t w, uint32_t h, const MsShape& m) {
    return mip_level_bytes(w << m.sx, h << m.sy, P::fmt_info(f).bytes, 0);
}

bool ms_tex_ok(uint32_t w, uint32_t h, PipeFmt f, uint32_t samples) {
    MsShape m;
    return ms_shape(samples, m) && ms_kind(f, samples) && w && h && (w << m.sx) <= 8192 && (h << m.sy) <= 8192;
}

uint64_t ms_size_of(const P::Texture& t) {
    MsShape m;
    (void)ms_shape(t.samples, m);
    return ms_layer_bytes(t.fmt, t.width, t.height, m) * t.depth;
}

// VRAM of layer s.layer of a multisampled driver-layout surface, ~0 if it does not fit
uint64_t ms_vram(const Device& d, const P::Surface& s) {
    MsShape m;
    if (s.pitch || !ms_shape(s.samples, m) || !ms_kind(s.fmt, s.samples) || s.width != s.tex_width ||
        s.height != s.tex_height || s.layer >= s.depth || !in_fb(d, s.mem.vram, s.mem.size) ||
        ((d.scanout_vram + s.mem.vram) & 0xff))
        return ~0ull;
    const uint64_t lb = ms_layer_bytes(s.fmt, s.width, s.height, m);
    if (lb * (s.layer + 1) > s.mem.size) return ~0ull;
    return d.scanout_vram + s.mem.vram + lb * s.layer;
}

// Bytes between the layers of a layered target drawn in place (multisampled or in the driver layout), 0 if they do
// not all fit its storage
uint64_t inplace_stride(const Device& d, const P::Surface& s) {
    MsShape m;
    if (s.layers <= 1) return 0;
    if (ms_shape(s.samples, m)) {
        const uint64_t lb = ms_layer_bytes(s.fmt, s.width, s.height, m);
        return uint64_t{s.layer} + s.layers <= s.depth && lb * (s.layer + s.layers) <= s.mem.size ? lb : 0;
    }
    const BlSlice o = native_slice(d, s);
    const BlDims b = bl_dims(s);
    const uint32_t slices = b.d3 ? mip(b.depth, s.level) : b.depth;
    return o.va && uint64_t{s.layer} + s.layers <= slices ? o.stride : 0;
}

// Layers of a target fit its memory: pitch targets layer_stride apart (one block-linear copy of them all)
bool layers_ok(const Device& d, const P::Surface& s) {
    if (s.layers <= 1) return true;
    if (placed(s)) return inplace_stride(d, s) != 0;
    return s.layer_stride >= uint64_t{s.pitch} * s.height && !(s.layer_stride & 3) &&
           s.layer_stride * (s.layers - 1) + uint64_t{s.pitch} * s.height <= s.mem.size && in_fb(d, s.mem.vram, s.mem.size);
}

// Channel VM address of VRAM 0 in the view of a storage type, 0 if unmapped
uint64_t kind_base(Device& d, uint32_t kind) {
    return kind == kKindBlockLinear ? kVmColorBase : kind == kKindBlockLinear128 ? kVmColor128Base : vm_view(d, kind);
}

// Channel VM address of the layer in the view of its storage type, 0 if unmapped
uint64_t ms_va(Device& d, const P::Surface& s) {
    const uint64_t v = ms_vram(d, s);
    if (v == ~0ull) return 0;
    const uint64_t base = kind_base(d, ms_kind(s.fmt, s.samples));
    return base ? base + v : 0;
}

bool zs_ok(const Device& d, const P::Surface& s) {
    if (s.fmt != PipeFmt::kZ24UnormS8Uint && s.fmt != PipeFmt::kZ32Float && s.fmt != PipeFmt::kZ32FloatS8X24Uint)
        return no(d, "depth target format", ev(s.fmt));
    if (s.samples > 1) return ms_vram(d, s) != ~0ull || no(d, "multisampled depth target");
    if (placed(s)) return native_slice_va(d, s) || no(d, "depth target in a driver layout");
    return pitch_surf_ok(d, s) || no(d, "depth target pitch or size");
}

// Unbound (kPipeNone) colour targets become null render targets; bound ones may not share memory.
bool targets_ok(const Device& d, const P::State& st) {
    if (st.ncolor > P::kMaxTargets) return no(d, "colour targets", st.ncolor);
    for (uint32_t i = 0; i < st.ncolor; ++i) {
        const P::Surface& s = st.color[i];
        if (!s.valid()) continue;
        if (!colour_ok(d, s)) return false;
        for (uint32_t j = 0; j < i; ++j) {
            const P::Surface& o = st.color[j];
            if (!o.valid()) continue;
            // slices of one native 3D texture share its memory but not their texels
            if (placed(s) && placed(o) && s.mem.vram == o.mem.vram ? (s.samples > 1 ? ms_vram(d, s) == ms_vram(d, o)
                                                                                  : native_slice_va(d, s) == native_slice_va(d, o))
                                                                  : overlaps(s.mem.vram, s.mem.size, o.mem.vram, o.mem.size))
                return no(d, "overlapping colour targets");
        }
    }
    return !st.zs.valid() || zs_ok(d, st.zs);
}

uint32_t valid_targets(const P::State& st) {
    uint32_t m = 0;
    for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) m |= st.color[i].valid() ? 1u << i : 0u;
    return m;
}
// Bound targets, then integer ones from bit 16: those change the blend enables
uint32_t blend_targets(const P::State& st) {
    uint32_t m = valid_targets(st);
    for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) m |= P::fmt_is_integer(rt_view(st.color[i].fmt)) ? 1u << (16 + i) : 0u;
    return m;
}

// Factors of a second colour the program does not deliver are undefined in the APIs: no blending
bool dual_missing(const P::State& st, uint32_t i) {
    return st.blend[i].dual_source() && (i || !st.fs || !prog(st.fs)->p.dual_source);
}
// Integer targets do not blend (GL 4.6 section 17.3.6)
bool blends(const P::State& st, uint32_t i) {
    return st.color[i].valid() && st.blend[i].enable && !P::fmt_is_integer(rt_view(st.color[i].fmt)) && !dual_missing(st, i);
}

// Colour target format without alpha over the same texels (G80_SURFACE_FORMAT_*X*, Mesa nv50_formats.c): blending
// reads destination alpha as 1. 0 without one.
uint32_t x_fmt(uint32_t rt) {
    switch (rt) {
    case 0xcf: return 0xe6; // BGRX8_UNORM
    case 0xd5: return 0xf9; // RGBX8_UNORM
    case 0xd0: return 0xe7; // BGRX8_SRGB
    case 0xd6: return 0xfa; // RGBX8_SRGB
    case 0xca: return 0xce; // RGBX16_FLOAT
    case 0xc0: return 0xc3; // RGBX32_FLOAT
    default: return 0;
    }
}

// Destination alpha factors as a target without alpha reads them (as the GL layer folds them for such formats)
abi::PipeBlendFactor fold_dst_alpha(abi::PipeBlendFactor f) {
    using F = abi::PipeBlendFactor;
    return f == F::kDstAlpha ? F::kOne : f == F::kOneMinusDstAlpha || f == F::kSrcAlphaSaturate ? F::kZero : f;
}

bool same_fn(const P::Blend& a, const P::Blend& b, bool fold) {
    auto f = [fold](abi::PipeBlendFactor v) { return fold ? fold_dst_alpha(v) : v; };
    return a.eq_rgb == b.eq_rgb && a.eq_a == b.eq_a && b.src_rgb == f(a.src_rgb) && b.dst_rgb == f(a.dst_rgb) &&
           b.src_a == f(a.src_a) && b.dst_a == f(a.dst_a);
}

// G80 blends with one function (BLEND_INDEPENDENT is NVA3+, Mesa nv50_state.c) but enables per target: bound
// targets that blend must agree on the function. Targets whose alpha writes are masked may instead carry it with
// destination alpha folded to 1 (alpha-less formats): xmask marks them for their X format. Returns the function,
// else nullptr; target 0's state without blending targets.
const P::Blend* common_blend(const P::State& st, uint32_t* xmask = nullptr) {
    for (uint32_t j = 0; j < st.ncolor; ++j) {
        if (!blends(st, j)) continue;
        const P::Blend& f = st.blend[j];
        uint32_t xm = 0;
        bool ok = true;
        for (uint32_t i = 0; ok && i < st.ncolor; ++i) {
            if (!blends(st, i) || same_fn(f, st.blend[i], false)) continue;
            ok = !(st.blend[i].color_mask & 8) && x_fmt(nv::g80::rt_fmt(rt_view(st.color[i].fmt))) && same_fn(f, st.blend[i], true);
            xm |= 1u << i;
        }
        if (!ok) continue;
        if (xmask) *xmask = xm;
        return &f;
    }
    if (xmask) *xmask = 0;
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (blends(st, i)) return nullptr;
    return &st.blend[0];
}

uint32_t tex_slices(const P::Texture& t, uint32_t l) { return t.target == abi::PipeTexTarget::k3D ? mip(t.depth, l) : 1; }
bool tex_array(const P::Texture& t) {
    return t.target == abi::PipeTexTarget::k1DArray || t.target == abi::PipeTexTarget::k2DArray;
}
// Images per level in the linear copy: the six faces of a cube map or the array layers of the view, else the 3D slices
uint32_t tex_layers(const P::Texture& t) {
    return t.target == abi::PipeTexTarget::kCube || tex_array(t) ? P::view_layers(t) : 1;
}
// Offset of level l of the view's first layer
uint64_t tex_off(const P::Texture& t, uint32_t l) {
    return P::linear_offset(t, l, t.target == abi::PipeTexTarget::k3D ? 0 : t.first_layer);
}

// Level sampled: the base level, unless the sampler would reach smaller levels.
// copy: the draw samples a block-linear copy of levels [level, level + levels) (mip_chain), for mip chains,
// 1D, 3D, cube and array textures (pitch TICs are TWO_D_NO_MIPMAP only, Mesa nv50_create_texture_view), depth
// textures and for levels a linear TIC cannot address (pitch not a multiple of 64 bytes, base not 256-byte aligned).
// all_levels: texel fetches and size queries address levels by number, whatever the sampler's mipmap filter.
bool tex_ok(const Device& d, const P::TexBinding& tb, uint32_t& level, uint32_t& levels, bool& copy, bool all_levels = false) {
    const P::Texture& t = tb.tex;
    const P::FmtInfo& fi = P::fmt_info(t.fmt);
    const bool depth = fi.kind == P::kDepth;
    if (!tex_fmt(t.fmt).size) return no(d, "texture format", ev(t.fmt));
    if (tb.samp.compare != abi::kPipeNone && !depth) return no(d, "depth compare on a colour texture", ev(t.fmt));
    if (t.samples > 1) { // the image of its samples: a rectangle (resolves, ms_blit) or fetched by sample (k2DMS)
        using T = abi::PipeTexTarget;
        level = 0, levels = 1, copy = true;
        const uint32_t n = t.target == T::k2DMSArray ? P::view_layers(t) : 1;
        return (t.driver_layout && (t.target == T::kRect || t.target == T::k2DMS || t.target == T::k2DMSArray) &&
                ms_tex_ok(t.width, t.height, t.fmt, t.samples) && n && n <= 512 && t.first_layer + n <= t.depth &&
                ms_size_of(t) <= t.mem.size && in_fb(d, t.mem.vram, t.mem.size) && !((d.scanout_vram + t.mem.vram) & 0xff)) ||
               no(d, "multisampled texture");
    }
    if (t.target == abi::PipeTexTarget::kBuffer) { // ONE_D_BUFFER TIC in place (Mesa nv50_create_texture_view)
        level = 0, levels = 1, copy = false;
        return (!depth && t.width && t.width <= kTexelBufferMax && in_fb(d, t.mem.vram, t.mem.size) &&
                uint64_t{t.width} * fi.bytes <= t.mem.size && !((d.scanout_vram + t.mem.vram) & 15)) ||
               no(d, "buffer texture size, format or alignment");
    }
    const bool d1 = t.target == abi::PipeTexTarget::k1D, d3 = t.target == abi::PipeTexTarget::k3D;
    const bool cube = t.target == abi::PipeTexTarget::kCube, array = tex_array(t);
    if (!d1 && !d3 && !cube && !array && t.target != abi::PipeTexTarget::k2D && t.target != abi::PipeTexTarget::kRect)
        return no(d, "texture target", ev(t.target));
    if (cube && P::view_layers(t) != 6) return no(d, "cube map view layers", P::view_layers(t));
    // layers in TIC 5 DEPTH; nv50_screen reports 512 and the shaders clamp the layer to 511
    if (array && (!P::view_layers(t) || P::view_layers(t) > 512 || t.first_layer + P::view_layers(t) > t.depth))
        return no(d, "array texture view layers", P::view_layers(t));
    level = t.base_level, levels = 1;
    const uint32_t last = t.levels - 1 < t.max_level ? t.levels - 1 : t.max_level;
    if (level >= t.levels || !in_fb(d, t.mem.vram, t.mem.size)) return no(d, "texture base level or memory");
    if ((all_levels || tb.samp.mip != abi::PipeMipFilter::kNone) && last > level) levels = last - level + 1;
    if (placed(t)) { // sampled in place
        copy = true;
        return (native_fmt(t) && bl_size(bl_dims(t)) <= t.mem.size && !((d.scanout_vram + t.mem.vram) & 0xff)) ||
               no(d, "texture in a driver layout");
    }
    const uint64_t off = tex_off(t, level);
    const uint32_t lw = mip(t.width, level), lh = mip(t.height, level), pitch = t.pitch ? t.pitch : lw * fi.bytes;
    const uint32_t ll = level + levels - 1;
    const uint64_t end = tex_off(t, ll) + P::level_bytes(t.fmt, t.width, t.height, ll) * tex_slices(t, ll) * tex_layers(t);
    // TIC 5 holds 16-bit height and depth
    if (end > t.mem.size || lw > 8192 || lh > 8192 || tex_slices(t, level) > 2048) return no(d, "texture size");
    // Mesa nv50_miptree_init_layout_linear aligns sampled pitch to 64 bytes; BC formats sample block-linear only
    copy = levels > 1 || d1 || d3 || cube || array || depth || fi.compressed || (pitch & 63) ||
           ((d.scanout_vram + t.mem.vram + off) & 0xff);
    return !copy || !(fi.bytes & (fi.bytes - 1) || fi.bytes > 16) || no(d, "texel size of a block-linear copy", fi.bytes);
}

bool vertex_ok(const Device& d, const P::State& st, const Prog& vp, const P::Draw& dr) {
    for (uint32_t i = 0; i < st.nattrib; ++i) {
        const P::Attrib& at = st.attrib[i];
        if (at.location >= P::kMaxAttribs || at.slot >= P::kMaxVertexBuffers) return no(d, "vertex attribute slot");
        if (!attr_used(vp, at.location) || !st.vb[at.slot].mem.size) continue;
        uint32_t size, type;
        bool bgra;
        if (!nv::g80::vtx_code(at.fmt, size, type, bgra)) return no(d, "vertex attribute format", ev(at.fmt));
        if (st.vb[at.slot].stride > 0xfff) return no(d, "vertex buffer stride", st.vb[at.slot].stride);
        if (at.offset >= st.vb[at.slot].mem.size || !in_fb(d, st.vb[at.slot].mem.vram, st.vb[at.slot].mem.size))
            return no(d, "vertex buffer range");
    }
    if (!dr.indexed) return true;
    const uint32_t ib = st.ib.index_bytes;
    if (ib != 1 && ib != 2 && ib != 4) return no(d, "index size", ib);
    return (in_fb(d, st.ib.mem.vram, st.ib.mem.size) && (uint64_t{dr.first} + dr.count) * ib <= st.ib.mem.size &&
            uint64_t{dr.count} * ib / 4 + 2 <= kNiMaxWords) ||
           no(d, "index buffer range or count");
}

// Vertices of one primitive the draw writes to stream buffers (decomposed strips, fans and loops)
uint32_t so_prim_verts(abi::PipePrim p) {
    return p == abi::PipePrim::kPoints ? 1u : p <= abi::PipePrim::kLineStrip ? 2u : 3u;
}

// Vertices of one primitive of the last vertex stage: the GP's output strips are decomposed too
uint32_t so_verts(const P::State& st, abi::PipePrim p) {
    return st.gs ? prog(st.gs)->p.gp_prim : so_prim_verts(p); // GP_OUTPUT_PRIMITIVE_TYPE counts them (Mesa prim_size)
}

bool so_ok(Device& d, const P::State& st, const Prog& vp, const Prog& fp, const P::Draw& dr, const Prog* gp) {
    SoLayout l;
    if (!gp && dr.prim >= abi::PipePrim::kQuads) return no(d, "stream output primitive", ev(dr.prim));
    if (!so_layout(st.so, l)) return no(d, "stream output layout");
    for (uint32_t b = 0; b < st.so.nbuf; ++b) {
        const P::Mem& m = st.so.buf[b].mem;
        if (!m.size || !in_fb(d, m.vram, m.size) || ((d.scanout_vram + m.vram) & 3)) return no(d, "stream output buffer", b);
    }
    if (!emit_linkage(nullptr, vp, fp, st.rs.flags & kLinkageFlags, st.rs.clip_mask, &st.so, gp))
        return no(d, "stream output result slots");
    return true;
}

// Edge flags matter for polygons only (points and lines have no boundary edges), and not with a geometry shader,
// whose output strips carry none
bool edges(const P::State& st, const P::Draw& dr) {
    return st.edge.on && !st.gs && (dr.prim == abi::PipePrim::kTriangles || dr.prim == abi::PipePrim::kQuads ||
                          dr.prim == abi::PipePrim::kPolygon);
}

// The GP takes the draw's primitives (GL 3.2 section 2.12.1), its inputs fit VP_RESULT_MAP and its output stays
// within the 1024 components PipeCaps reports (Mesa nv50 max_geometry_total_output_components)
bool gp_ok(Device& d, const Prog& vp, const Prog& gp, const P::Draw& dr) {
    using P = abi::PipePrim;
    if (gp.stage != S::Stage::kGeometry) return no(d, "geometry program");
    S::GsPrim want;
    switch (dr.prim) {
    case P::kPoints: want = S::GsPrim::kPoints; break;
    case P::kLines: case P::kLineLoop: case P::kLineStrip: want = S::GsPrim::kLines; break;
    case P::kTriangles: case P::kTriangleStrip: case P::kTriangleFan: want = S::GsPrim::kTriangles; break;
    case P::kLinesAdj: case P::kLineStripAdj: want = S::GsPrim::kLinesAdj; break;
    case P::kTrianglesAdj: case P::kTriangleStripAdj: want = S::GsPrim::kTrianglesAdj; break;
    default: return no(d, "primitive for a geometry shader", ev(dr.prim));
    }
    if (want != gp.gs_in_prim) return no(d, "primitive differs from the geometry shader input", ev(dr.prim));
    if (!gp_linkage_ok(vp, gp)) return no(d, "geometry inputs beyond VP_RESULT_MAP");
    // VP_REG_ALLOC_RESULT above 64 traps on a G86; GP_REG_ALLOC_RESULT is held to it as well
    if (gp.p.result_count > kLinkSlots || gp.p.result_count * gp.p.gp_vertices > kGpOutputComponents)
        return no(d, "geometry output components", gp.p.result_count * gp.p.gp_vertices);
    return true;
}

// Storage buffer b of draw stage s as its R32UI buffer TIC (kG80SbufTic + b); false when unbound
bool sbuf_tex(const P::State& st, uint32_t s, uint32_t b, P::TexBinding& tb) {
    const P::Mem& m = st.gfx_sbuf[kPipeStage[s]][b];
    tb = {};
    if (!m.size) return false;
    const uint64_t n = m.size / 4;
    tb.tex.target = abi::PipeTexTarget::kBuffer, tb.tex.fmt = PipeFmt::kR32Uint, tb.tex.mem = m;
    tb.tex.width = static_cast<uint32_t>(n < kTexelBufferMax ? n : kTexelBufferMax);
    tb.tex.height = tb.tex.depth = tb.tex.levels = tb.tex.layers = 1;
    return true;
}

bool draw_ok(Device& d, const P::State& st, const P::Draw& dr) {
    const Prog* vp = st.vs ? prog(st.vs) : nullptr;
    const Prog* fp = fp_for(d, st);
    if (!vp || !fp || vp->stage != S::Stage::kVertex || fp->stage != S::Stage::kFragment) return no(d, "program pair");
    const Prog* gp = st.gs ? prog(st.gs) : nullptr;
    if (gp && !gp_ok(d, *vp, *gp, dr)) return false;
    // Layered targets: RT_ARRAY_MODE over the layers (Mesa nv50_validate_fb), at most 512 (PipeCaps max_layers)
    for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) {
        const P::Surface& s = st.color[i];
        if (s.valid() && (s.layers > 512 || !layers_ok(d, s))) return no(d, "layered colour target", s.layers);
    }
    if (st.zs.valid() && (st.zs.layers > 512 || !layers_ok(d, st.zs))) return no(d, "layered depth target", st.zs.layers);
    const Prog& last = gp ? *gp : *vp;
    if (!dr.count) return no(d, "empty draw");
    if (!targets_ok(d, st)) return false;
    // without targets: RT_CONTROL 0 and an 8192 window (Mesa nv50_validate_fb)
    if (!common_blend(st)) return no(d, "per-target blend function");
    if (edges(st, dr) && !in_fb(d, st.edge.mem.vram, st.edge.mem.size)) return no(d, "edge flag buffer range");
    if (!linkage_fits(last, *fp, st.rs.flags & abi::kPipeRsTwoSide)) return no(d, "varying slots");
    const uint32_t clips = st.rs.clip_mask & last.p.clip_mask, clip_nr = clips ? 32u - __builtin_clz(clips) : 0u;
    if (clip_nr + __builtin_popcount(last.p.cull_mask) > 8) return no(d, "more than 8 clip and cull distances");
    // VP_RESULT_MAP names VP results 0x00-0x3f, 0x40 / 0x41 are the constants 0 and 1 (Mesa nv50 16 VP outputs)
    if (!gp && vp->p.result_count > 0x40) return no(d, "vertex results beyond VP_RESULT_MAP", vp->p.result_count);
    if (st.so.nbuf && !so_ok(d, st, *vp, *fp, dr, gp)) return false;
    if (!vertex_ok(d, st, *vp, dr)) return false;
    const Prog* progs[kDrvStages] = {vp, fp, gp};
    for (uint32_t s = 0; s < kDrvStages; ++s) {
        if (!progs[s]) continue;
        const G80Program& p = progs[s]->p;
        for (uint32_t m = p.tex_mask; m; m &= m - 1) {
            const auto u = static_cast<uint32_t>(__builtin_ctz(m));
            uint32_t level, levels;
            bool copy;
            P::TexBinding g;
            const P::TexBinding& tb = unit_binding(st, *progs[s], s, u, g);
            if (!tb.bound()) return no(d, "unbound texture unit", u);
            if (!tex_ok(d, tb, level, levels, copy, p.level_mask >> u & 1)) return false;
        }
        for (uint32_t m = p.gmem_mask & ((1u << kG80GfxSbufs) - 1); m; m &= m - 1) {
            const auto b = static_cast<uint32_t>(__builtin_ctz(m));
            uint32_t level, levels;
            bool copy;
            P::TexBinding tb;
            if (!sbuf_tex(st, s, b, tb)) return no(d, "unbound storage buffer", b);
            if (!tex_ok(d, tb, level, levels, copy)) return false;
        }
        for (uint32_t m = p.cbuf_mask & ~1u; m; m &= m - 1) {
            const auto b = static_cast<uint32_t>(__builtin_ctz(m));
            if (b == progs[s]->lodq_cb || b == progs[s]->line_cb) continue;
            if (b >= kCbSlots || b - 1 >= P::kMaxCbufs) return no(d, "constant buffer slot", b);
            const P::CBuf& cb = st.cb[kPipeStage[s]][b - 1];
            if (cb.mem.size) { // a buffer object is bound in place (Mesa nv50_constbufs_validate), 256-byte aligned
                if (!cb.bytes || cb.bytes > kCbObjectMax || cb.bytes > cb.mem.size || !in_fb(d, cb.mem.vram, cb.mem.size) ||
                    ((d.scanout_vram + cb.mem.vram) & 0xff))
                    return no(d, "constant buffer object size or alignment", cb.bytes);
            } else if (!cb.cpu || !cb.bytes || cb.bytes > cb_bytes(b)) {
                return no(d, "constant buffer source or size", cb.bytes);
            }
        }
    }
    return true;
}

// ---- render targets: the colour and zeta copies of accel3d.cc, or the pitch surface ----

struct Rt {
    CSurf* cs = nullptr;
    uint64_t col = 0;   // pitch colour target (VRAM), valid with has_col: VRAM 0 is the boot scanout
    bool has_col = false;
    uint64_t blk = 0;   // block-linear colour target VA drawn in place (pitch holds its width)
    uint32_t tile = 0;  // its tile mode
    uint32_t pitch = 0; // bytes
    uint32_t rt_fmt = 0, h = 0;
    uint32_t bytes = 4; // per texel; copies count 4-byte units
    uint32_t layers = 1;
    uint64_t layer_stride = 0; // pitch target: between its layers in the BO; drawn in place: in the storage
    uint64_t store = 0, store_bytes = 0; // storage drawn in place, busy until the draw passes
};

struct Targets {
    Rt rt[P::kMaxTargets];
    uint32_t n = 0;     // RT_CONTROL count
    bool block = false; // every bound target is a block-linear copy
    ZSurf* z = nullptr;
    ZSurf inplace;         // depth bound in place: multisampled or in the driver layout
    uint64_t zvram = 0, zbytes = 0; // its storage
    uint32_t w = 0, h = 0; // render area
    uint32_t ms_mode = 0;  // MULTISAMPLE_MODE
    uint32_t layers = 1;   // RT_ARRAY_MODE: the fewest layers of the targets
};

// fill: bit i means the caller overwrites colour target i completely; count: the draw counts samples.
bool acquire(Device& d, const P::State& st, Targets& t, uint32_t fill, bool fill_z, bool count = false) {
    Accel& a = *d.accel;
    t.w = t.h = 8192;
    // without targets: the viewports cut by their scissors, not the whole 8192 window
    if (!valid_targets(st) && !st.zs.valid()) {
        uint32_t w = 1, h = 1;
        for (uint32_t i = 0; i < st.views; ++i) {
            const P::View v = P::view(st, i);
            const float x1 = v.vp.x + (v.vp.w > 0 ? v.vp.w : 0.0f), y1 = v.vp.y + (v.vp.h > 0 ? v.vp.h : 0.0f);
            uint32_t vw = x1 <= 1.0f ? 1u : x1 >= 8192.0f ? 8192u : static_cast<uint32_t>(x1 + 0.999f);
            uint32_t vh = y1 <= 1.0f ? 1u : y1 >= 8192.0f ? 8192u : static_cast<uint32_t>(y1 + 0.999f);
            if (v.scissor_en) {
                const uint64_t sw = uint64_t{v.scissor.x} + v.scissor.w, sh = uint64_t{v.scissor.y} + v.scissor.h;
                vw = sw < vw ? static_cast<uint32_t>(sw ? sw : 1) : vw, vh = sh < vh ? static_cast<uint32_t>(sh ? sh : 1) : vh;
            }
            w = vw > w ? vw : w, h = vh > h ? vh : h;
        }
        t.w = w, t.h = h;
    }
    MsShape ms{0, 0, 0};
    (void)ms_shape(P::target_samples(st), ms);
    t.ms_mode = ms.mode;
    if (st.zs.valid() && ms.mode) {
        const P::Surface& zs = st.zs;
        ZSurf& z = t.inplace;
        z.fmt = zeta_fmt(zs.fmt);
        z.vram = ms_vram(d, zs);
        z.va = ms_va(d, zs);
        if (!z.va) return no(d, "multisampled depth view");
        z.width_al = (((zs.width << ms.sx) * zeta_bpp(z) + 63) & ~63u) / zeta_bpp(z); // GOB: 64 bytes x 4 rows
        z.height_al = ((zs.height << ms.sy) + 3) & ~3u;
        z.pitch_px = zs.width << ms.sx, z.height = zs.height << ms.sy;
        z.layers = zs.layers, z.layer_bytes = inplace_stride(d, zs);
        t.z = &z, t.w = zs.width, t.h = zs.height;
        t.zvram = d.scanout_vram + zs.mem.vram, t.zbytes = zs.mem.size;
    } else if (st.zs.valid() && placed(st.zs)) {
        const P::Surface& zs = st.zs;
        const BlSlice o = native_slice(d, zs);
        ZSurf& z = t.inplace;
        if (!o.va) return no(d, "depth target in a driver layout");
        z.fmt = zeta_fmt(zs.fmt), z.va = o.va, z.tile = o.tile;
        z.pitch_px = z.width_al = zs.width, z.height = z.height_al = zs.height;
        z.layers = zs.layers, z.layer_bytes = inplace_stride(d, zs);
        t.z = &z, t.w = zs.width, t.h = zs.height;
        t.zvram = d.scanout_vram + zs.mem.vram, t.zbytes = zs.mem.size;
    } else if (st.zs.valid()) {
        const P::Surface& zs = st.zs;
        const uint8_t zf = zeta_fmt(zs.fmt);
        if (!(t.z = zeta_acquire(d, d.scanout_vram + zs.mem.vram, zs.pitch / P::fmt_info(zs.fmt).bytes, zs.height, fill_z, zf,
                                 zs.layers, zs.layer_stride)))
            return false;
        t.w = zs.width, t.h = zs.height;
    }
    t.layers = st.zs.valid() ? st.zs.layers : ~0u;
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (st.color[i].valid() && st.color[i].layers < t.layers) t.layers = st.color[i].layers;
    if (t.layers == ~0u || !t.layers) t.layers = 1;
    t.n = st.ncolor;
    // Zeta needs block-linear colour targets; without depth current copies stay the targets (as draw_hw), and
    // then all targets take copies (one RT_ARRAY_MODE).
    t.block = t.z;
    for (uint32_t i = 0; i < t.n; ++i) {
        const P::Surface& s = st.color[i];
        if (!s.valid()) continue;
        Rt& r = t.rt[i];
        t.w = t.w < s.width ? t.w : s.width, t.h = t.h < s.height ? t.h : s.height;
        r.rt_fmt = nv::g80::rt_fmt(rt_view(s.fmt)), r.h = s.height, r.layers = s.layers > 1 ? s.layers : 1;
        if (ms.mode || placed(s)) r.store = d.scanout_vram + s.mem.vram, r.store_bytes = s.mem.size;
        if (ms.mode) { // multisampled, drawn in place: RT_HORIZ counts samples
            r.blk = ms_va(d, s), r.pitch = s.width << ms.sx, r.h = s.height << ms.sy, t.block = true;
            r.layer_stride = inplace_stride(d, s);
            if (!r.blk) return no(d, "multisampled colour view");
            continue;
        }
        if (placed(s)) { // driver layout, drawn in place
            const BlSlice o = native_slice(d, s);
            r.blk = o.va, r.tile = o.tile, r.pitch = s.width, t.block = true;
            r.layer_stride = inplace_stride(d, s);
            if (!r.blk) return false;
            continue;
        }
        // layered pitch targets need one block-linear copy of all layers
        r.col = d.scanout_vram + s.mem.vram, r.pitch = s.pitch, r.has_col = true;
        r.layer_stride = r.layers > 1 ? s.layer_stride : 0;
        t.block |= r.layers > 1;
        r.bytes = P::fmt_info(s.fmt).bytes;
        const CSurf* cs = csurf_find(a, r.col, s.pitch);
        t.block |= (cs && (cs->active || cs->clean)) || !pitch_aligned(d, s);
    }
    // samples are counted with a zeta surface bound only, so a counted draw without depth gets one
    if (count && !t.z && ms.mode) { // sample-sized, bound through the view of the multisampled Z24S8 storage type
        const uint64_t base = kind_base(d, kKindZ24S8 + ms.sx + ms.sy);
        if (!base) return no(d, "multisampled counting zeta view");
        if (!(t.z = zeta_count(d, t.w << ms.sx, t.h << ms.sy, t.layers))) return false;
        t.z->va = base + t.z->vram;
        t.block = true;
    }
    for (uint32_t i = 0; count && !t.z && i < t.n; ++i) {
        const Rt& r = t.rt[i];
        if (!r.col && !r.blk) continue;
        // RT_HORIZ of the copy: its 4-byte row units in texels
        if (!(t.z = zeta_count(d, r.col ? (r.pitch + 3) / 4 * 4 / r.bytes : r.pitch, r.h, t.layers))) return false;
        t.z->va = 0;
        t.block = true;
    }
    if (!t.block) { // drawn in the pitch surface: copies of other ranges over it (layered ones) go back first
        for (uint32_t i = 0; i < t.n; ++i)
            if (t.rt[i].has_col) {
                resolve(d, t.rt[i].col, uint64_t{t.rt[i].pitch} * t.rt[i].h);
                csurf_dirty(d, t.rt[i].col, uint64_t{t.rt[i].pitch} * t.rt[i].h);
            }
        return true;
    }
    for (uint32_t i = 0; i < t.n; ++i) {
        const Rt& r = t.rt[i];
        if (!r.has_col) continue;
        const uint32_t px = (r.pitch + 3) / 4; // 4-byte units of a copy row
        const bool b128 = r.bytes == 16;
        const CSurf* cs = csurf_find(a, r.col, r.pitch);
        if (cs && ((!cs->active && !cs->clean) || cs->b128 != b128)) cs = nullptr;
        const uint32_t w = cs && !t.z ? cs->w : px, h = cs && !t.z ? cs->h : r.h;
        if (!csurf_acquire(d, r.col, r.pitch, w, h, (fill >> i & 1) && w == px && h == r.h && r.layers == 1, b128, r.layers,
                           r.layer_stride))
            return no(d, "colour copy", r.bytes);
    }
    // Acquiring may move or evict the copies of earlier targets
    for (uint32_t i = 0; i < t.n; ++i) {
        Rt& r = t.rt[i];
        if (!r.has_col) continue;
        if (!(r.cs = csurf_find(a, r.col, r.pitch)) || !r.cs->active) return false;
        const uint32_t w = r.cs->w * 4 / r.bytes;
        t.w = t.w < w ? t.w : w, t.h = t.h < r.cs->h ? t.h : r.cs->h;
    }
    return true;
}

// RT_CONTROL, then RT_ADDRESS and RT_HORIZ per target with null targets for unbound ones (nv50_validate_fb,
// nv50_fb_set_null_rt); one target emits as before multiple targets.
template <class W> void emit_targets(W& pb, const Targets& t) {
    bool any = false;
    for (uint32_t i = 0; i < t.n; ++i) any |= t.rt[i].has_col || t.rt[i].blk;
    if (any) {
        pb.mthd(k3d, mRtControl, (kRtControl1 & ~0xfu) | t.n);
        for (uint32_t i = 0; i < t.n; ++i) {
            const Rt& r = t.rt[i];
            const uint32_t m = mRtAddress + 0x20 * i, mh = mRtHoriz + 8 * i;
            if (r.blk) {
                pb.mthd(k3d, m, hi(r.blk), lo(r.blk), r.rt_fmt, r.tile, static_cast<uint32_t>(r.layer_stride >> 2));
                pb.mthd(k3d, mh, r.pitch, r.h);
            } else if (!r.has_col) {
                pb.mthd(k3d, m, 0, 0, 0, 0, 0);
                pb.mthd(k3d, mh, 64, 0);
            } else if (r.cs) {
                const uint64_t va = csurf_va(*r.cs);
                pb.mthd(k3d, m, hi(va), lo(va), r.rt_fmt, 0, static_cast<uint32_t>(r.cs->layer_bytes >> 2));
                pb.mthd(k3d, mh, r.cs->w * 4 / r.bytes, r.cs->h);
            } else {
                const uint64_t va = kVmBase + r.col;
                pb.mthd(k3d, m, hi(va), lo(va), r.rt_fmt, 0, 0);
                pb.mthd(k3d, mh, 0x80000000u | r.pitch, t.h); // LINEAR
            }
        }
        pb.mthd(k3d, mRtArrayMode, t.block ? t.layers : 0);
    } else if (t.z) {
        pb.mthd(k3d, mRtControl, 0x0fac6880u); // no colour target: RT_HORIZ without LINEAR (docs §3.5)
        pb.mthd(k3d, mRtHoriz, t.z->width_al, t.z->height_al);
        pb.mthd(k3d, mRtArrayMode, t.layers); // layers of a depth-only layered target
    } else { // no target at all: the window alone (Mesa nv50_validate_fb with no attachments)
        pb.mthd(k3d, mRtControl, 0x0fac6880u);
        pb.mthd(k3d, mRtArrayMode, 0);
    }
    zeta_bind(pb, t.z);
    pb.mthd(k3d, mMsMode, t.ms_mode);
    pb.mthd(k3d, mScreenScissor, t.w << 16, t.h << 16);
    pb.mthd(k3d, mVpHoriz, t.w << 16, t.h << 16); // clear rectangle and viewport clip (nv50_validate_fb)
}

// Per-sample coverage of multisampled targets (Mesa nv50_validate_derived_rs / nv50_set_sample_mask / blend ctrl)
template <class W> void emit_ms(W& pb, const P::State& st, uint32_t ms_mode) {
    const uint32_t m = st.ms.mask & 0xffffu;
    // alpha to coverage and alpha to one also apply to single-sampled targets (Vulkan, pipe contract)
    const bool alpha = st.ms.alpha_to_coverage || st.ms.alpha_to_one;
    pb.mthd(k3d, mMsEnable, (ms_mode && (st.rs.flags & abi::kPipeRsMultisample)) || (!ms_mode && alpha) ? 1 : 0);
    pb.mthd(k3d, mMsaaMask, m, m, m, m);
    pb.mthd(k3d, mMsCtrl, (st.ms.alpha_to_coverage ? 1u : 0u) | (st.ms.alpha_to_one ? 0x10u : 0u));
}
void busy_add(Device& d, uint64_t vram, uint64_t bytes, bool write);

void mark_used(Device& d, const Targets& t) {
    if (t.z) t.z->last_use = next_seq(d);
    if (t.zbytes) busy_add(d, t.zvram, t.zbytes, true);
    for (uint32_t i = 0; i < t.n; ++i) {
        const Rt& r = t.rt[i];
        if (r.cs) {
            r.cs->last_use = next_seq(d);
        } else if (r.store_bytes) {
            busy_add(d, r.store, r.store_bytes, true);
        } else if (r.has_col) { // pitch target drawn directly
            busy_add(d, r.col, uint64_t{r.pitch} * t.h, true);
            pad_dirty(d, r.col, uint64_t{r.pitch} * t.h);
        }
    }
}

void so_off(Pb& pb, PipeCtx& c) {
    if (!c.so_on) return;
    pb.mthd(k3d, mStrmoutEnable, 0);
    pb.mthd(k3d, mStrmoutPrimLimit, 0);
    pb.mthd(k3d, mStrmoutParamsLatch, 1);
    c.so_on = false;
}
constexpr uint32_t kSoOffWords = 6;

// 2D (SIFC) writes since the last draw are ordered before 3D work (as copy2d).
void order_after_2d(Pb& pb, PipeCtx& c) {
    if (!c.busy2d) return;
    pb.mthd(k2d, mSerialize, 0);
    pb.mthd(k3d, mSerialize, 0);
    c.busy2d = false;
}
constexpr uint32_t kOrderWords = 4;

// ---- fixed-function state ----

float fabs_(float f) { return f < 0 ? -f : f; }
int32_t to_px(float f) { return static_cast<int32_t>(f < -1.0f ? -1.0f : f > 8193.0f ? 8193.0f : f); }
int32_t clampi(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : v > hi ? hi : v; }

// Window of viewport index i: the scissor (or the target) intersected with the viewport, within the 8192 limit of
// the scissor (nv50_validate_scissor, nv50_validate_viewport); no fragment lands outside it
P::Rect view_window(const P::View& w, uint32_t fb_w, uint32_t fb_h) {
    const P::Viewport& v = w.vp;
    const float sx = v.w * 0.5f, sy = v.h * 0.5f, tx = v.x + sx, ty = v.y + sy;
    int32_t x0 = 0, y0 = 0, x1 = static_cast<int32_t>(fb_w), y1 = static_cast<int32_t>(fb_h);
    if (w.scissor_en) {
        const P::Rect& r = w.scissor;
        x0 = static_cast<int32_t>(r.x < 8192 ? r.x : 8192), y0 = static_cast<int32_t>(r.y < 8192 ? r.y : 8192);
        x1 = static_cast<int32_t>(r.x + uint64_t{r.w} < 8192 ? r.x + r.w : 8192);
        y1 = static_cast<int32_t>(r.y + uint64_t{r.h} < 8192 ? r.y + r.h : 8192);
    }
    const int32_t vx0 = to_px(tx - fabs_(sx)), vx1 = to_px(tx + fabs_(sx));
    const int32_t vy0 = to_px(ty - fabs_(sy)), vy1 = to_px(ty + fabs_(sy));
    x0 = clampi(x0 > vx0 ? x0 : vx0, 0, 8192), y0 = clampi(y0 > vy0 ? y0 : vy0, 0, 8192);
    x1 = clampi(x1 < vx1 ? x1 : vx1, x0, 8192), y1 = clampi(y1 < vy1 ? y1 : vy1, y0, 8192);
    return {static_cast<uint32_t>(x0), static_cast<uint32_t>(y0), static_cast<uint32_t>(x1 - x0), static_cast<uint32_t>(y1 - y0)};
}

// Per viewport index (arrays of 16): VIEWPORT_HORIZ is the target size, SCISSOR the window
void emit_viewport(Pb& pb, const P::State& st, uint32_t fb_w, uint32_t fb_h) {
    const bool halfz = st.rs.flags & abi::kPipeRsClipHalfZ;
    for (uint32_t i = 0; i < st.views; ++i) {
        const P::View w = P::view(st, i);
        const P::Viewport& v = w.vp;
        const float sx = v.w * 0.5f, sy = v.h * 0.5f, tx = v.x + sx, ty = v.y + sy;
        const float sz = halfz ? v.zfar - v.znear : (v.zfar - v.znear) * 0.5f;
        const float tz = halfz ? v.znear : (v.zfar + v.znear) * 0.5f;
        pb.mthd(k3d, mVpScale + 32 * i, fu(sx), fu(sy), fu(sz), fu(tx), fu(ty), fu(tz));
        const float zmin = v.znear < v.zfar ? v.znear : v.zfar, zmax = v.znear < v.zfar ? v.zfar : v.znear;
        if (i) pb.mthd(k3d, mVpHoriz + 16 * i, fb_w << 16, fb_h << 16);
        pb.mthd(k3d, mDepthRange + 16 * i, fu(zmin), fu(zmax));
        const P::Rect r = view_window(w, fb_w, fb_h);
        pb.mthd(k3d, mScissorEnable + 16 * i, 1, (r.x + r.w) << 16 | r.x, (r.y + r.h) << 16 | r.y);
    }
}
constexpr uint32_t kViewportWords = (7 + 3 + 3 + 4) * abi::kPipeMaxViewports;

// nv50_rasterizer_state_create
void emit_raster(Pb& pb, const P::Raster& rs, uint8_t vp_clip, uint8_t vp_cull, uint32_t fb_h) {
    const uint32_t f = rs.flags;
    pb.mthd(k3d, mShadeModel, (f & abi::kPipeRsFlatShade) ? 0x1d00 : 0x1d01); // GL_FLAT / GL_SMOOTH
    pb.mthd(k3d, mProvokingLast, (f & abi::kPipeRsFlatFirst) ? 0 : 1);
    pb.mthd(k3d, mTwoSide, (f & abi::kPipeRsTwoSide) ? 1 : 0);
    pb.mthd(k3d, mMsEnable, 0);
    pb.mthd(k3d, mLineWidth, fu(rs.line_width));
    pb.mthd(k3d, mLineSmooth, (f & abi::kPipeRsLineSmooth) ? 1 : 0);
    // LINE_STIPPLE: FACTOR_M1 | PATTERN << 8 (rnndb g80_3d.xml)
    pb.mthd(k3d, mLineStipple, (f & abi::kPipeRsLineStipple) ? 1 : 0);
    pb.mthd(k3d, mLineStippleData, uint32_t{rs.line_pattern} << 8 | (rs.line_factor - 1u));
    pb.mthd(k3d, mPointSize, fu(rs.point_size));
    // Sprite coordinates from the upper left; the FP flips t for kPipeRsPointSpriteLowerLeft (aux_words)
    // Smooth points rasterize without sprite coordinates, as nv50 gets them from Mesa (never both enabled)
    const bool smooth = f & abi::kPipeRsPointSmooth;
    pb.mthd(k3d, mPointSprite, (f & abi::kPipeRsPointSprite) && !smooth ? 1 : 0);
    pb.mthd(k3d, mPointSpriteCtrl, 0x10);
    pb.mthd(k3d, mPointSmooth, smooth ? 1 : 0);
    auto poly = [](abi::PipePolyMode m) {
        return m == abi::PipePolyMode::kPoint ? 0x1b00u : m == abi::PipePolyMode::kLine ? 0x1b01u : 0x1b02u;
    };
    pb.mthd(k3d, mPolyModeFront, poly(rs.poly_front), poly(rs.poly_back), 0);
    constexpr uint32_t kCull[] = {0x0405, 0x0404, 0x0405, 0x0408};
    const uint32_t cull = static_cast<uint32_t>(rs.cull);
    pb.mthd(k3d, mCullEnable, cull ? 1 : 0, (f & abi::kPipeRsFrontCcw) ? 0x0901 : 0x0900, kCull[cull < 4 ? cull : 0]);
    pb.mthd(k3d, mPolyStipple, (f & abi::kPipeRsPolyStipple) ? 1 : 0);
    if (f & abi::kPipeRsPolyStipple) {
        // Rows by hardware y (top-down): GL row (fb_h - 1 - y) % 32; leftmost pixel in the low byte (Mesa nv50)
        pb.hdr(k3d, mPolyStipplePattern, 32);
        for (uint32_t k = 0; k < 32; ++k) pb.word(__builtin_bswap32(rs.poly_stipple[(fb_h - 1u - k) & 31u]));
    }
    pb.mthd(k3d, mPolyOffsetPoint, (f & abi::kPipeRsOffsetPoint) ? 1 : 0, (f & abi::kPipeRsOffsetLine) ? 1 : 0,
            (f & abi::kPipeRsOffsetFill) ? 1 : 0);
    pb.mthd(k3d, mPolyOffsetFactor, fu(rs.offset_factor));
    pb.mthd(k3d, mPolyOffsetUnits, fu(rs.offset_units * 2.0f));
    pb.mthd(k3d, mPolyOffsetClamp, fu(rs.offset_clamp));
    // UNK7 | UNK12_UNK1 as at init; depth clamp adds DEPTH_CLAMP_NEAR | FAR (nv50_state.c)
    pb.mthd(k3d, mViewVolumeClip, (f & abi::kPipeRsDepthClamp) ? 0x1098u : 0x1080u);
    pb.mthd(k3d, mDepthClipNegZ, (f & abi::kPipeRsClipHalfZ) ? 1 : 0);
    pb.mthd(k3d, mPixelCenterInteger, 0);
    // enabled clip distances, then the cull distances in the hardware distances after them (emit_linkage)
    const uint32_t clips = rs.clip_mask & vp_clip, clip_nr = clips ? 32u - __builtin_clz(clips) : 0u;
    const uint32_t ncull = static_cast<uint32_t>(__builtin_popcount(vp_cull));
    uint32_t mode = 0;
    for (uint32_t k = 0; k < ncull && clip_nr + k < 8; ++k) mode |= 1u << (4 * (clip_nr + k));
    pb.mthd(k3d, mClipDistanceEnable, clips | (((1u << ncull) - 1) << clip_nr & 0xffu));
    pb.mthd(k3d, mClipDistanceMode, mode);
    pb.mthd(k3d, mRasterizeEnable, (f & abi::kPipeRsDiscard) ? 0 : 1);
    pb.mthd(k3d, mFragColorClamp, (f & abi::kPipeRsClampFragColor) ? 0x11111111u : 0u); // nv50_rasterizer_state_create
}
constexpr uint32_t kRasterWords = 2 * 12 + 4 + 4 + 2 + 33 + 4 + 2 * 3 + 2 * 7;

// One blend function (common_blend); independent blend (BLEND_INDEPENDENT) traps on G86. Several targets take
// per-target enables and colour masks: BLEND_ENABLE_COMMON (0x135c) and COLOR_MASK_COMMON 0, as Mesa's
// nv50_blend_state_create writes them for independent_blend_enable; every other draw sets both to 1 again.
void emit_blend(Device& d, Pb& pb, const P::State& st) {
    const P::Blend& b = *common_blend(st);
    const uint32_t valid = valid_targets(st);
    // LOGIC_OP_ENABLE, LOGIC_OP (GL enum)
    const bool logic = st.blend[0].logic && valid;
    pb.mthd(k3d, mLogicOp, logic ? 1 : 0, 0x1500u + static_cast<uint32_t>(st.blend[0].logic_op));
    if (d.chip->cls_3d >= 0x8597) pb.mthd(k3d, mBlendIndependent, 0);
    bool blend = false;
    for (uint32_t i = 0; i < st.ncolor; ++i) blend |= blends(st, i);
    if (st.ncolor > 1) {
        pb.mthd(k3d, mBlendEnableCommon, 0);
        pb.hdr(k3d, mBlendEnable, P::kMaxTargets);
        for (uint32_t i = 0; i < P::kMaxTargets; ++i) pb.word(i < st.ncolor && blends(st, i) ? 1 : 0);
    } else {
        pb.mthd(k3d, mBlendEnableCommon, 1);
        pb.mthd(k3d, mBlendEnable, blend ? 1 : 0);
    }
    if (blend) {
        pb.mthd(k3d, mBlendEquationRgb, blend_eq(b.eq_rgb), blend_fac(b.src_rgb, false), blend_fac(b.dst_rgb, false),
                blend_eq(b.eq_a), blend_fac(b.src_a, true));
        pb.mthd(k3d, mBlendFuncDstAlpha, blend_fac(b.dst_a, true));
    }
    if (st.ncolor > 1) {
        pb.mthd(k3d, mColorMaskCommon, 0);
        pb.hdr(k3d, mColorMask, P::kMaxTargets);
        for (uint32_t i = 0; i < P::kMaxTargets; ++i) pb.word(valid >> i & 1 ? color_mask(st.blend[i].color_mask) : 0);
    } else {
        pb.mthd(k3d, mColorMaskCommon, 1);
        pb.mthd(k3d, mColorMask, valid ? color_mask(b.color_mask) : 0);
    }
    pb.mthd(k3d, mBlendColor, fu(st.blend_color[0]), fu(st.blend_color[1]), fu(st.blend_color[2]),
            fu(st.blend_color[3]));
    pb.mthd(k3d, mAlphaTest, 0);
}
uint32_t blend_words(uint32_t n) {
    return n > 1 ? 3 + 2 + 2 + 1 + P::kMaxTargets + 6 + 2 + 2 + 1 + P::kMaxTargets + 5 + 2 : 3 + 2 + 2 + 2 + 6 + 2 + 2 + 2 + 5 + 2;
}

// GL and Vulkan: without a depth (stencil) buffer the test passes and nothing is written.
void emit_ds(Pb& pb, const P::State& st) {
    const P::DepthStencil& ds = st.ds;
    const bool has_z = st.zs.valid(), zt = has_z && ds.depth_test;
    pb.mthd(k3d, mDepthTest, zt ? 1 : 0);
    pb.mthd(k3d, mDepthWrite, zt && ds.depth_write ? 1 : 0);
    pb.mthd(k3d, mDepthFunc, nv_cmp(static_cast<uint32_t>(ds.depth_func)));
    // DEPTH_BOUNDS_EN and the range as f32 (Mesa nv50_zsa_state_create)
    pb.mthd(k3d, mDepthBounds, has_z && ds.bounds ? 1 : 0);
    pb.mthd(k3d, mDepthBoundsRange, fu(ds.zmin), fu(ds.zmax));
    if (has_z && ds.stencil && P::fmt_has_stencil(st.zs.fmt)) {
        const P::Stencil &f = ds.front, &b = ds.back;
        auto op = [](abi::PipeStencilOp o) { return nv_stencil_op(static_cast<uint32_t>(o)); };
        pb.mthd(k3d, mStencilEnable, 1, op(f.fail), op(f.zfail), op(f.zpass), nv_cmp(static_cast<uint32_t>(f.func)));
        pb.mthd(k3d, mStencilFrontRef, f.ref, f.writemask, f.mask);
        pb.mthd(k3d, mStencilTwoSide, 1, op(b.fail), op(b.zfail), op(b.zpass), nv_cmp(static_cast<uint32_t>(b.func)));
        pb.mthd(k3d, mStencilBackRef, b.ref, b.writemask, b.mask);
    } else {
        pb.mthd(k3d, mStencilEnable, 0);
        pb.mthd(k3d, mStencilTwoSide, 0);
    }
}
constexpr uint32_t kDsWords = 11 + 6 + 4 + 6 + 4;

// ---- constants: CB_ADDR / CB_DATA into the buffers of accel3d.cc (ordered with draws, nv50_cb_push) ----

bool cb_upload(Device& d, uint32_t buf, uint32_t first, const uint32_t* w, uint32_t n) {
    while (n) {
        const uint32_t k = n < 2000 ? n : 2000;
        Pb pb(d, 3 + k);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mCbAddr, first << 8 | buf);
        pb.hdr(k3d, mCbData, k, true);
        for (uint32_t i = 0; i < k; ++i) pb.word(w[i]);
        w += k, first += k, n -= k;
    }
    return true;
}

// Uploads the words of c[slot] that changed since the last upload.
bool cb_update(Device& d, uint32_t s, uint32_t slot, const uint32_t* w, uint32_t words) {
    PipeCtx& c = ctx(d);
    gpu::Vec<uint32_t>& sh = c.cb_shadow[s][slot];
    const bool fresh = !c.valid || sh.size() != words;
    if (fresh && !sh.resize(words)) return false;
    uint32_t first = words, last = 0;
    for (uint32_t i = 0; i < words; ++i) {
        if (fresh || sh[i] != w[i]) {
            if (first == words) first = i;
            last = i;
            sh[i] = w[i];
        }
    }
    if (first < words && !cb_upload(d, cb_index(kHwStage[s], slot), first, sh.data() + first, last - first + 1))
        return false;
    if (!c.cb_bound[s][slot]) {
        Pb pb(d, 2);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mSetProgramCb, cb_index(kHwStage[s], slot) << 12 | slot << 8 | kHwProg[s] | 1);
        c.cb_bound[s][slot] = true;
    }
    return true;
}

void writes_wait(Device& d, uint64_t vram, uint64_t bytes);

// CB_DEF of buffer cb_index(stage, slot): a buffer object range (SIZE 0 is 64 KiB), or the driver buffer for va 0.
void cb_define(Device& d, Pb& pb, uint32_t s, uint32_t slot, uint64_t va, uint32_t bytes) {
    PipeCtx& c = ctx(d);
    const uint32_t idx = cb_index(kHwStage[s], slot);
    c.cb_obj[s][slot] = va, c.cb_obj_bytes[s][slot] = bytes;
    if (!va) va = d.accel->cb.va() + cb_offset(kHwStage[s], slot), bytes = cb_bytes(slot);
    else bytes = (bytes + 0xff) & ~0xffu; // the size is in 256-byte units, else a DATA_ERROR (Mesa nv50_set_constant_buffer)
    pb.mthd(k3d, mCbDefAddress, hi(va), lo(va), idx << 16 | (bytes & 0xffff));
}

void m2mf_rect(Pb& pb, uint64_t dst, uint32_t dpitch, uint64_t src, uint32_t spitch, uint32_t line_bytes, uint32_t lines);

// The range goes into the driver's buffer of the slot, followed by zeros up to the next 256 bytes.
bool cb_copy_padded(Device& d, uint32_t s, uint32_t slot, uint64_t src, uint32_t bytes) {
    PipeCtx& c = ctx(d);
    const uint32_t idx = cb_index(kHwStage[s], slot), first = (bytes + 3) / 4, end = ((bytes + 0xff) & ~0xffu) / 4;
    const uint64_t va = d.accel->cb.va() + cb_offset(kHwStage[s], slot);
    Pb pb(d, 2 + 19 + 2 + 4 + 2 + 2 + 1 + (end - first) + 2);
    if (!pb.ok()) return false;
    pb.mthd(k3d, mSerialize, 0); // draws reading the previous copy finish first
    m2mf_rect(pb, va, bytes, src, bytes, bytes, 1);
    pb.mthd(k3d, mSerialize, 0);
    pb.mthd(k3d, mCbDefAddress, hi(va), lo(va), idx << 16 | (end * 4 & 0xffff));
    pb.mthd(k3d, mSetProgramCb, idx << 12 | slot << 8 | kHwProg[s] | 1);
    pb.mthd(k3d, mCbAddr, first << 8 | idx);
    pb.hdr(k3d, mCbData, end - first, true);
    for (uint32_t i = first; i < end; ++i) pb.word(0);
    pb.mthd(k3d, mCodeCbFlush, 0);
    // the slot no longer holds inline constants; a later object or inline binding defines it again
    c.cb_obj[s][slot] = va, c.cb_obj_bytes[s][slot] = 0, c.cb_bound[s][slot] = true;
    c.cb_shadow[s][slot].clear();
    return true;
}

bool emit_cbufs(Device& d, const P::State& st, const Targets& t, const Prog* const* progs) {
    PipeCtx& c = ctx(d);
    bool objects = false;
    for (uint32_t s = 0; s < kDrvStages; ++s) {
        if (!progs[s]) continue;
        const G80Program& p = progs[s]->p;
        if (p.cbuf_mask & 1) {
            // then the sample shape of multisampled units at 0x20 + 16 * u (g80_cg.h)
            uint32_t aux[8 + 4 * kG80UnitBinds] = {};
            nv::g80::aux_words(st.rs.flags, st.rs.coord_row, t.w, t.h, aux);
            uint32_t words = 8;
            for (uint32_t u = 0; u < kG80UnitBinds; ++u) {
                MsShape ms{0, 0, 0};
                if (!(p.ms_units >> u & 1)) continue;
                (void)ms_shape(st.tex[kPipeStage[s]][src_unit(*progs[s], u)].tex.samples, ms);
                uint32_t* q = aux + 8 + 4 * u;
                q[0] = ms.sx, q[1] = ms.sy, q[2] = (1u << ms.sx) - 1, q[3] = (1u << ms.sy) - 1;
                words = 12 + 4 * u;
            }
            if (!cb_update(d, s, kCbDriver, aux, words)) return false;
        }
        if (progs[s]->lodq_cb && (p.cbuf_mask >> progs[s]->lodq_cb & 1)) {
            const uint32_t words = progs[s]->lodq_units * S::kLodqVec4sPerUnit * 4;
            if (!c.scratch.resize(words)) return false;
            for (uint32_t u = 0; u < progs[s]->lodq_units; ++u) {
                float v[S::kLodqVec4sPerUnit * 4];
                P::lodq_params(st.tex[kPipeStage[s]][u], v, true);
                __builtin_memcpy(c.scratch.data() + u * S::kLodqVec4sPerUnit * 4, v, sizeof v);
            }
            if (!cb_update(d, s, progs[s]->lodq_cb, c.scratch.data(), words)) return false;
        }
        if (progs[s]->line_cb && (p.cbuf_mask >> progs[s]->line_cb & 1)) {
            uint32_t lw[4 * kLineAaVec4s];
            line_aa_params(st.vp.w, st.vp.h, st.rs.line_width, st.rs.flags & abi::kPipeRsLineStipple, st.rs.line_factor,
                           st.rs.line_pattern, lw);
            if (!cb_update(d, s, progs[s]->line_cb, lw, 4 * kLineAaVec4s)) return false;
        }
        for (uint32_t b = 1; b < kCbSlots; ++b) {
            if (!(p.cbuf_mask >> b & 1) || b == progs[s]->lodq_cb || b == progs[s]->line_cb) continue;
            const P::CBuf& cb = st.cb[kPipeStage[s]][b - 1];
            if (cb.mem.size && (cb.bytes & 0xff) && cb.bytes <= cb_bytes(b)) {
                // CB_DEF counts 256-byte units: a range ending inside one reads from a zero-padded copy
                writes_wait(d, d.scanout_vram + cb.mem.vram, cb.mem.size);
                if (!cb_copy_padded(d, s, b, va_of(d, cb.mem.vram), cb.bytes)) return false;
                objects = true;
                continue;
            }
            if (cb.mem.size) {
                const uint64_t va = va_of(d, cb.mem.vram);
                writes_wait(d, d.scanout_vram + cb.mem.vram, cb.mem.size);
                if (c.cb_obj[s][b] != va || c.cb_obj_bytes[s][b] != cb.bytes || !c.cb_bound[s][b]) {
                    Pb pb(d, 6);
                    if (!pb.ok()) return false;
                    cb_define(d, pb, s, b, va, cb.bytes);
                    pb.mthd(k3d, mSetProgramCb, cb_index(kHwStage[s], b) << 12 | b << 8 | kHwProg[s] | 1);
                    c.cb_bound[s][b] = true;
                    c.mem_dirty = true; // the constant cache flush below
                }
                objects = true;
                continue;
            }
            if (c.cb_obj[s][b]) {
                Pb pb(d, 4);
                if (!pb.ok()) return false;
                cb_define(d, pb, s, b, 0, 0);
            }
            const uint32_t words = (cb.bytes + 3) / 4;
            if (!c.scratch.resize(words)) return false;
            for (uint32_t i = 0; i < words; ++i) {
                uint8_t v[4] = {};
                for (uint32_t k = 0; k < 4 && i * 4 + k < cb.bytes; ++k) v[k] = cb.cpu[i * 4 + k];
                c.scratch[i] = abi::rd_le32(v);
            }
            if (!cb_update(d, s, b, c.scratch.data(), words)) return false;
        }
    }
    // buffer objects are read through the constant cache (Mesa nv50 cb_dirty)
    if (objects && c.mem_dirty) {
        Pb pb(d, 2);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mCodeCbFlush, 0);
    }
    return true;
}

// ---- textures: pitch TICs (Mesa nv50_create_texture_view linear branch) and the shared TSC layout ----

void make_tic(const Device& d, const P::Texture& t, uint32_t level, uint32_t* w) {
    if (t.target == abi::PipeTexTarget::kBuffer) {
        const uint64_t va = va_of(d, t.mem.vram);
        w[0] = nv::g80::tic_format(t);
        w[1] = lo(va);
        // 0x1000 | BORDER_SOURCE_COLOR | LAYOUT_PITCH | ONE_D_BUFFER, unnormalized; TIC 4 holds the texel count
        w[2] = 0x40059000u | hi(va) | nv::g80::tic2_srgb(t.fmt);
        w[3] = 0, w[4] = t.width;
        w[5] = w[6] = w[7] = 0;
        return;
    }
    const uint64_t va = va_of(d, t.mem.vram + tex_off(t, level));
    const uint32_t lw = mip(t.width, level), lh = mip(t.height, level);
    w[0] = nv::g80::tic_format(t);
    w[1] = lo(va);
    // 0x1000 | BORDER_SOURCE_COLOR | NORMALIZED_COORDS (not for RECT) | LAYOUT_PITCH | TWO_D_NO_MIPMAP
    w[2] = 0x4005d000u | (t.target == abi::PipeTexTarget::kRect ? 0u : 0x80000000u) | hi(va) | nv::g80::tic2_srgb(t.fmt);
    w[3] = t.pitch ? t.pitch : lw * P::fmt_info(t.fmt).bytes;
    w[4] = lw;
    w[5] = 0x00010000u | lh;
    w[6] = w[7] = 0;
}

// TIC of a block-linear mip chain: ONE_D, TWO_D, THREE_D, CUBEMAP, ONE_D_ARRAY or TWO_D_ARRAY, the tile mode of
// level 0, header v2 with the sampled level range (Mesa nv50_tex.c). RECT is TWO_D_NO_MIPMAP sampled with
// unnormalized coordinates; the depth field counts cubes (array size / 6) or array layers, which are the copy's layers.
void make_tic_chain(const Device& d, const P::Texture& t, const TexMip& m, uint32_t* w) {
    const uint64_t va = tex_mip_va(m);
    const uint32_t last = m.levels - 1, view_last = m.count ? m.first + m.count - 1 : last;
    // G80_TIC_2_TEXTURE_TYPE_ONE_D 0, TWO_D 0x4000, THREE_D 0x8000, CUBEMAP 0xc000, ONE_D_ARRAY 0x10000,
    // TWO_D_ARRAY 0x14000, TWO_D_NO_MIPMAP 0x1c000 (g80_texture.xml.h)
    using T = abi::PipeTexTarget;
    // multisampled views as Mesa nv50_create_texture_view: TWO_D_NO_MIPMAP / TWO_D_ARRAY of the sample image
    const bool msv = t.target == T::k2DMS || t.target == T::k2DMSArray;
    const uint32_t type = t.target == T::k1D ? 0u : t.target == T::k3D ? 0x8000u : t.target == T::kCube ? 0xc000u
                        : t.target == T::k1DArray ? 0x10000u : t.target == T::k2DArray || t.target == T::k2DMSArray ? 0x14000u
                        : t.target == T::kRect || t.target == T::k2DMS ? 0x1c000u : 0x4000u;
    const uint32_t depth = t.target == T::kCube ? m.layers / 6 : tex_array(t) || t.target == T::k2DMSArray ? m.layers : m.d;
    w[0] = nv::g80::tic_format(t);
    w[1] = lo(va);
    w[2] = 0x40001000u | type | (t.target == abi::PipeTexTarget::kRect ? 0u : 0x80000000u) | hi(va) | nv::g80::tic2_srgb(t.fmt) |
           (m.tile & 0x0f0u) << 18 | (m.tile & 0xf00u) << 17;
    w[3] = 0x00300000u;
    w[4] = 0x80000000u | m.w;
    w[5] = last << 28 | depth << 16 | m.h;
    w[6] = msv && t.samples == 8 ? 0x88000000u : 0x03000000u; // sampling points (ms_x > 1)
    w[7] = d.chip->cls_3d > 0x5097 ? view_last << 4 | m.first : 0u;
}

// Pipe-owned TIC/TSC pair for (stage, unit); rewritten only when its contents change. May wait.
// levels != 0 samples the block-linear copy of that many levels (tex_ok copy).
bool tex_entry(Device& d, uint32_t s, uint32_t u, const P::TexBinding& tb, uint32_t level, uint32_t levels, bool& written,
               uint32_t& idx) {
    PipeCtx& c = ctx(d);
    Accel& a = *d.accel;
    uint32_t w[16];
    if (tb.tex.samples > 1) {
        const P::Texture& t = tb.tex;
        MsShape ms;
        (void)ms_shape(t.samples, ms);
        const uint32_t kind = ms_kind(t.fmt, t.samples);
        const uint64_t vram = d.scanout_vram + t.mem.vram + ms_layer_bytes(t.fmt, t.width, t.height, ms) * t.first_layer;
        const uint64_t base = kind_base(d, kind);
        if (!base) return no(d, "multisampled texture view");
        TexMip m;
        m.mem.vram = vram, m.va = base + vram, m.w = t.width << ms.sx, m.h = t.height << ms.sy, m.levels = 1;
        m.layers = t.target == abi::PipeTexTarget::k2DMSArray ? P::view_layers(t) : 1;
        make_tic_chain(d, t, m, w);
    } else if (levels && placed(tb.tex)) {
        // the whole chain from the view's first layer; the G80 class starts at the level instead (no layered chains)
        const P::Texture& t = tb.tex;
        const BlDims b = bl_dims(t);
        const bool rebase = d.chip->cls_3d <= 0x5097 && level;
        BlLevel lv;
        TexMip m;
        m.mem.vram = d.scanout_vram + t.mem.vram + (rebase ? bl_offset(b, level, 0, lv) : bl_offset(b, 0, b.d3 ? 0 : t.first_layer, lv));
        m.tile = lv.tile, m.b128 = b.bpp == 16, m.zeta = zeta_fmt(t.fmt);
        m.w = mip(t.width, rebase ? level : 0), m.h = mip(t.height, rebase ? level : 0);
        m.d = b.d3 ? mip(t.depth, rebase ? level : 0) : 1, m.layers = tex_layers(t);
        m.levels = rebase ? levels : b.levels, m.first = rebase ? 0 : level, m.count = levels;
        make_tic_chain(d, t, m, w);
    } else if (levels) {
        const P::Texture& t = tb.tex;
        const uint32_t bytes = P::fmt_info(t.fmt).bytes;
        uint64_t lvl[abi::kMaxTexLevels];
        if (levels > abi::kMaxTexLevels) return false;
        for (uint32_t l = 0; l < levels; ++l) lvl[l] = d.scanout_vram + t.mem.vram + tex_off(t, level + l);
        const uint32_t last = level + levels - 1;
        const uint64_t span = lvl[levels - 1] - lvl[0] + P::level_bytes(t.fmt, t.width, t.height, last) *
                                                             tex_slices(t, last) * tex_layers(t);
        const TexMip* m =
            mip_chain(d, lvl, levels, mip(t.width, level), mip(t.height, level), tex_slices(t, level), bytes, span,
                      zeta_fmt(t.fmt), tex_layers(t), P::fmt_info(t.fmt).compressed ? 4u : 1u);
        if (!m) return false;
        make_tic_chain(d, t, *m, w);
    } else {
        make_tic(d, tb.tex, level, w);
    }
    if (tb.samp.unnormalized) w[2] &= ~0x80000000u; // NORMALIZED_COORDS
    nv::g80::make_tsc(tb.samp, tb.tex, w + 8);
    PipeCtx::TexCache& tc = c.tex[s][u];
    const uint16_t owner = static_cast<uint16_t>(s * kTicUnits + u + 1);
    if (!(tc.valid && c.tex_owner[tc.idx] == owner && __builtin_memcmp(tc.words, w, sizeof(w)) == 0)) {
        const uint32_t i = c.tex_next;
        c.tex_next = (c.tex_next + 1) % kTexPipe;
        wait_seq(d, c.tex_seq[i]);
        const uint64_t at = uint64_t{kTexAccel + i} * 32;
        for (uint32_t k = 0; k < 8; ++k) {
            d.vwr32(a.txc.vram + at + k * 4, w[k]);
            d.vwr32(a.txc.vram + 0x10000 + at + k * 4, w[8 + k]);
        }
        __builtin_memcpy(tc.words, w, sizeof(w));
        tc.idx = i, tc.valid = true;
        c.tex_owner[i] = owner;
        written = true;
    }
    idx = kTexAccel + tc.idx;
    return true;
}

// ---- vertex input (nv50_vertex_arrays_validate): array L feeds attribute L ----

// TSC slot u / TIC slot i of a stage bound to an entry: a changed entry content takes a TSC or TIC flush instead
void bind_tsc(Pb& pb, PipeCtx& c, uint32_t s, uint32_t u, uint32_t w) {
    if (c.tsc_bound[s][u] != w) pb.mthd(k3d, mBindTsc + kHwStage[s] * 8, w), c.tsc_bound[s][u] = w;
}
void bind_tic(Pb& pb, PipeCtx& c, uint32_t s, uint32_t i, uint32_t w) {
    if (c.tic_bound[s][i] != w) pb.mthd(k3d, mBindTic + kHwStage[s] * 8, w), c.tic_bound[s][i] = w;
}

bool emit_vertex(Device& d, Pb& pb, const P::State& st, const Prog& vp) {
    PipeCtx& c = ctx(d);
    uint32_t fetch = 0, inst = 0;
    // The VP runs with attribute 0 enabled when it reads none (emit_program): give it a constant.
    const bool none = !vp.p.attr_en[0] && !vp.p.attr_en[1] && !vp.p.builtin_en;
    for (uint32_t loc = 0; loc < P::kMaxAttribs; ++loc) {
        if (!attr_used(vp, loc) && !(none && !loc)) continue;
        const P::Attrib* at = nullptr;
        for (uint32_t i = 0; i < st.nattrib; ++i)
            if (st.attrib[i].location == loc) at = &st.attrib[i];
        uint32_t* const known = c.vtx[loc];
        const bool same = c.vtx_known >> loc & 1;
        if (!at || !st.vb[at->slot].mem.size || none) {
            const uint32_t w[7] = {kAttrConst, st.attrib_value[loc][0], st.attrib_value[loc][1], st.attrib_value[loc][2],
                                   st.attrib_value[loc][3], 0, 0};
            if (same && same_words(known, w, 7)) continue;
            pb.mthd(k3d, mVtxAttrib + loc * 4, w[0]);
            pb.mthd(k3d, mVtxAttr4f + loc * 16, w[1], w[2], w[3], w[4]);
            __builtin_memcpy(known, w, sizeof(w)), c.vtx_known |= 1u << loc;
            continue;
        }
        const P::VertexBuffer& vb = st.vb[at->slot];
        uint32_t size, type;
        bool bgra;
        if (!nv::g80::vtx_code(at->fmt, size, type, bgra)) return false;
        const uint64_t va = va_of(d, vb.mem.vram) + at->offset, end = va_of(d, vb.mem.vram) + vb.mem.size - 1;
        const uint32_t w[7] = {size << 19 | (type | type << 3) << 25 | (bgra ? 0x80000000u : 0u) | loc,
                               0x20000000u | vb.stride, hi(va), lo(va), vb.divisor, hi(end), lo(end)};
        fetch |= 1u << loc;
        if (vb.divisor) inst |= 1u << loc;
        if (same && same_words(known, w, 7)) continue;
        pb.mthd(k3d, mVtxAttrib + loc * 4, w[0]);
        pb.mthd(k3d, mVtxFetch + loc * 16, w[1], w[2], w[3], w[4]);
        pb.mthd(k3d, mVtxLimit + loc * 8, w[5], w[6]);
        __builtin_memcpy(known, w, sizeof(w)), c.vtx_known |= 1u << loc;
    }
    for (uint32_t loc = 0; loc < P::kMaxAttribs; ++loc) {
        if ((c.fetch_mask & ~fetch) >> loc & 1) pb.mthd(k3d, mVtxFetch + loc * 16, 0), c.vtx_known &= ~(1u << loc);
        if ((c.inst_mask ^ inst) >> loc & 1) pb.mthd(k3d, mVtxPerInstance + loc * 4, inst >> loc & 1);
    }
    c.fetch_mask = fetch, c.inst_mask = inst;
    d.accel->fetch_mask = fetch;
    return true;
}
constexpr uint32_t kVertexWords = P::kMaxAttribs * (2 + 5 + 3) + P::kMaxAttribs * 4;

// ---- buffer ranges the GPU may still access ----

void texel_write(Device& d, uint64_t vram, uint64_t bytes) {
    PipeCtx& c = ctx(d);
    if (c.texel_any || !bytes) return;
    for (PipeCtx::Range& r : c.texel_writes)
        if (vram <= r.vram + r.bytes && r.vram <= vram + bytes) {
            const uint64_t end = vram + bytes > r.vram + r.bytes ? vram + bytes : r.vram + r.bytes;
            r.vram = vram < r.vram ? vram : r.vram, r.bytes = end - r.vram;
            return;
        }
    if (!c.texel_writes.push({vram, bytes})) c.texel_any = true;
}

// Ranges a draw samples: the texture cache is invalidated when one may hold texels written since the last time
bool texels_stale(Device& d, uint64_t vram, uint64_t bytes) {
    const PipeCtx& c = ctx(d);
    if (c.texel_any || c.texel_eng != d.trace.count) return true;
    for (const PipeCtx::Range& r : c.texel_writes)
        if (overlaps(r.vram, r.bytes, vram, bytes)) return true;
    return false;
}
void texels_fresh(Device& d) {
    PipeCtx& c = ctx(d);
    c.texel_writes.clear(), c.texel_eng = d.trace.count, c.texel_any = false;
}

// Entries done by the cached fence go; the counter is read once per fence written, or now when `fresh`
void busy_prune(Device& d, bool fresh = false) {
    PipeCtx& c = ctx(d);
    gpu::Vec<PipeCtx::Access>& b = c.busy;
    if (b.size() && (fresh || c.busy_read != d.chan.seq) && static_cast<int32_t>(d.chan.seq_done - d.chan.seq) < 0)
        (void)fence_done(d, d.chan.seq), c.busy_read = d.chan.seq;
    for (size_t i = 0; i < b.size();) {
        if (static_cast<int32_t>(d.chan.seq_done - b[i].seq) >= 0) {
            b[i] = b[b.size() - 1];
            b.pop();
        } else {
            ++i;
        }
    }
}

// Ranges that overlap or touch one of the same kind join it, so repeated and streaming draws keep the list short.
// A full list waits for the GPU instead of tracking more ranges.
void busy_add(Device& d, uint64_t vram, uint64_t bytes, bool write) {
    const uint32_t seq = next_seq(d);
    for (PipeCtx::Access& a : ctx(d).busy)
        if (a.write == write && vram <= a.vram + a.bytes && a.vram <= vram + bytes) {
            const uint64_t end = vram + bytes > a.vram + a.bytes ? vram + bytes : a.vram + a.bytes;
            a.vram = vram < a.vram ? vram : a.vram, a.bytes = end - a.vram, a.seq = seq;
            if (write) texel_write(d, vram, bytes);
            return;
        }
    if (write) texel_write(d, vram, bytes);
    if (!ctx(d).busy.push({vram, bytes, seq, write})) wait_seq(d, seq);
}

void texel_targets(Device& d, const P::State& st) {
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (st.color[i].valid()) texel_write(d, d.scanout_vram + st.color[i].mem.vram, st.color[i].mem.size);
    if (st.zs.valid()) texel_write(d, d.scanout_vram + st.zs.mem.vram, st.zs.mem.size);
}

bool busy_hit(Device& d, uint64_t vram, uint64_t bytes, bool writes_only) {
    for (const PipeCtx::Access& a : ctx(d).busy)
        if ((a.write || !writes_only) && overlaps(a.vram, a.bytes, vram, bytes)) return true;
    return false;
}

// Bytes of vertex buffer slot the draw fetches: the vertex range (instance range for per-instance data)
// times the stride plus the attribute extent; an indexed draw without an index range covers the binding.
void vb_fetch_range(const P::State& st, const Prog& vp, const P::Draw& dr, uint32_t slot, uint64_t& off, uint64_t& bytes) {
    const P::VertexBuffer& vb = st.vb[slot];
    uint32_t extent = 0;
    for (uint32_t i = 0; i < st.nattrib; ++i) {
        const P::Attrib& at = st.attrib[i];
        if (at.slot != slot || !attr_used(vp, at.location)) continue;
        const uint32_t end = at.offset + P::fmt_info(at.fmt).bytes;
        extent = end > extent ? end : extent;
    }
    off = 0, bytes = vb.mem.size;
    if (!extent) return;
    int64_t lo, hi;
    if (vb.divisor) {
        lo = dr.base_instance, hi = int64_t{dr.base_instance} + (dr.instances ? dr.instances - 1 : 0) / vb.divisor;
    } else if (!dr.indexed) {
        lo = dr.first, hi = int64_t{dr.first} + (dr.count ? dr.count - 1 : 0);
    } else if (dr.max_index != 0xffffffffu) {
        lo = int64_t{dr.min_index} + dr.base_vertex, hi = int64_t{dr.max_index} + dr.base_vertex;
    } else {
        return;
    }
    lo = lo < 0 ? 0 : lo;
    const uint64_t start = vb.stride ? uint64_t(lo) * vb.stride : 0;
    const uint64_t end = (vb.stride ? uint64_t(hi < lo ? lo : hi) * vb.stride : 0) + extent;
    off = start < vb.mem.size ? start : vb.mem.size;
    bytes = (end < vb.mem.size ? end : vb.mem.size) - off;
}

// PFIFO fetches buffer-resident index data on its own: SIFC writes into it must be complete (nv50_draw_elements).
void writes_wait(Device& d, uint64_t vram, uint64_t bytes) {
    busy_prune(d);
    for (const PipeCtx::Access& a : ctx(d).busy)
        if (a.write && overlaps(a.vram, a.bytes, vram, bytes)) wait_seq(d, a.seq);
}

// Index data straight from the buffer (nouveau_pushbuf_data): a long non-incrementing header, then IB entries.
bool draw_indexed(Device& d, const P::State& st, uint32_t prim, uint32_t first, uint32_t count) {
    const uint32_t ib = st.ib.index_bytes;
    const uint64_t at = d.scanout_vram + st.ib.mem.vram;
    const uint64_t base = at & ~uint64_t{3};
    const uint32_t start = first + static_cast<uint32_t>((at & 3) / ib);
    uint32_t off, words, setup = 0, mthd;
    if (ib == 4) {
        off = start * 4, words = count, mthd = mVbElementU32;
    } else if (ib == 2) {
        off = (start & ~1u) * 2, words = (((start + count + 1) & ~1u) * 2 - off) / 4;
        setup = (start & 1) << 31 | count, mthd = mVbElementU16; // OFFSET: bytes into the first word
    } else {
        off = start & ~3u, words = (((start + count + 3) & ~3u) - off) / 4;
        setup = (start & 3) << 30 | count, mthd = mVbElementU8;
    }
    const uint32_t setup_mthd = ib == 2 ? mVbElementU16Setup : mVbElementU8Setup;
    {
        Pb pb(d, 8);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mVertexBegin, prim);
        if (ib != 4) pb.mthd(k3d, setup_mthd, setup);
        pb.word(0x00030000u | k3d << 13 | mthd); // NV50_FIFO_PKHDR_L: the count follows
        pb.word(words);
    }
    // the long header's count spans IB entries (envytools dma-pusher: dma_state.mcnt carries over)
    for (uint32_t done = 0; done < words;) {
        const uint32_t n = words - done < kIbMaxWords - 1 ? words - done : kIbMaxWords - 1;
        if (!push_data(d, kVmBase + base + off + uint64_t{done} * 4, n)) return false;
        done += n;
    }
    Pb pb(d, 4);
    if (!pb.ok()) return false;
    if (ib != 4) pb.mthd(k3d, setup_mthd, 0);
    pb.mthd(k3d, mVertexEnd, 0);
    return true;
}

bool so_same(const PipeCtx& c, const P::StreamOut& so) {
    if (c.so_nbuf != so.nbuf || (so.nbuf && c.so_decl.size() != so.ndecl)) return false;
    return !so.nbuf || !__builtin_memcmp(c.so_decl.data(), so.decl, so.ndecl * sizeof(P::StreamDecl));
}

bool so_keep(PipeCtx& c, const P::StreamOut& so) {
    c.so_nbuf = so.nbuf;
    if (!c.so_decl.resize(so.nbuf ? so.ndecl : 0)) return false;
    if (so.nbuf && so.ndecl) __builtin_memcpy(c.so_decl.data(), so.decl, so.ndecl * sizeof(P::StreamDecl));
    return true;
}

// Pre-NVA0 stream output (Mesa nv50_stream_output_validate): every draw writes from the start of its ranges, and
// PRIMITIVE_LIMIT stops it at the first primitive that does not fit in all of them.
void emit_so(Device& d, Pb& pb, PipeCtx& c, const P::State& st, const P::Draw& dr) {
    if (!st.so.nbuf) return so_off(pb, c);
    pb.mthd(k3d, mStrmoutEnable, 0);
    SoLayout l;
    (void)so_layout(st.so, l); // draw_ok
    pb.mthd(k3d, mSerialize, 0); // the previous draw's stream output completes
    pb.mthd(k3d, mStrmoutBuffersCtrl, l.ctrl);
    const uint32_t vpp = so_verts(st, dr.prim);
    uint32_t prims = ~0u;
    for (uint32_t b = 0; b < st.so.nbuf; ++b) {
        const P::StreamBuffer& sb = st.so.buf[b];
        const uint64_t va = va_of(d, sb.mem.vram);
        const uint32_t stride = st.so.nbuf == 1 ? sb.stride : l.num[b] * 4;
        const uint32_t size = sb.mem.size < 0xffffffffu ? static_cast<uint32_t>(sb.mem.size) : 0xffffffffu;
        const uint32_t fit = stride ? size / (stride * vpp) : 0; // stride < 0x800
        if (fit < prims) prims = fit;
        pb.mthd(k3d, mStrmoutAddress + b * 0x10, hi(va), lo(va), l.num[b]);
    }
    pb.mthd(k3d, mStrmoutPrimLimit, prims);
    pb.mthd(k3d, mStrmoutParamsLatch, 1);
    pb.mthd(k3d, mStrmoutEnable, 1);
    c.so_on = c.so_written = true;
}
constexpr uint32_t kSoWords = 2 + 2 + 2 + 4 * abi::kPipeMaxStreamBuffers + 2 + 2 + 2;

// Per-vertex edge flags (nvc0_vbo_translate.c disp_vertices_*): runs of vertices with one flag, as vertex ranges or
// inline indices, with EDGEFLAG between them. The CPU reads flags and indices once GPU writes to them are done.
bool draw_edges(FbDev* self, const P::State& st, const P::Draw& dr, uint32_t prim) {
    Device& d = dev(self);
    const volatile uint8_t* vram = reinterpret_cast<const volatile uint8_t*>(self->pixels);
    const P::EdgeFlags& ef = st.edge;
    const uint32_t ib = dr.indexed ? st.ib.index_bytes : 0;
    writes_wait(d, d.scanout_vram + ef.mem.vram, ef.mem.size);
    if (ib) writes_wait(d, d.scanout_vram + st.ib.mem.vram, st.ib.mem.size);
    auto index = [&](uint32_t i) {
        const volatile uint8_t* p = vram + st.ib.mem.vram + uint64_t{dr.first + i} * ib;
        uint32_t v = 0;
        for (uint32_t k = ib; k--;) v = v << 8 | p[k];
        return v;
    };
    // flag of vertex i; a restart index keeps the current one
    auto flag = [&](uint32_t i, uint32_t cur) -> uint32_t {
        uint32_t id = dr.first + i;
        if (ib) {
            const uint32_t v = index(i);
            if (st.ib.restart && v == st.ib.restart_index) return cur;
            id = v + static_cast<uint32_t>(dr.base_vertex);
        }
        const uint64_t off = uint64_t{id} * ef.stride;
        return off < ef.mem.size ? vram[ef.mem.vram + off] != 0 : 1u;
    };
    uint32_t cur = flag(0, 1);
    {
        Pb pb(d, 4);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mVertexBegin, prim);
        pb.mthd(k3d, mEdgeFlag, cur);
    }
    constexpr uint32_t kChunk = 2047; // short header count
    for (uint32_t pos = 0; pos < dr.count;) {
        uint32_t nr = 1;
        while (pos + nr < dr.count && flag(pos + nr, cur) == cur) ++nr;
        if (!ib) {
            Pb pb(d, 3);
            if (!pb.ok()) return false;
            pb.mthd(k3d, mVbFirst, dr.first + pos, nr);
        }
        for (uint32_t done = 0; ib && done < nr;) {
            const uint32_t k = nr - done < kChunk ? nr - done : kChunk;
            Pb pb(d, k + 1);
            if (!pb.ok()) return false;
            pb.hdr(k3d, mVbElementU32, k, true);
            for (uint32_t j = 0; j < k; ++j) pb.word(index(pos + done + j));
            done += k;
        }
        pos += nr;
        if (pos < dr.count) {
            cur ^= 1;
            Pb pb(d, 2);
            if (!pb.ok()) return false;
            pb.mthd(k3d, mEdgeFlag, cur);
        }
    }
    Pb pb(d, 4);
    if (!pb.ok()) return false;
    pb.mthd(k3d, mVertexEnd, 0);
    pb.mthd(k3d, mEdgeFlag, 1); // the default for later draws
    return true;
}

// A triangle strip with adjacency ignores the last vertex of an odd count (GL 4.6 section 10.1.13); the G80
// takes it as the last adjacent vertex instead. With restarts, each strip's indices go inline without it.
bool draw_strip_adj(FbDev* self, const P::State& st, const P::Draw& dr, uint32_t prim) {
    Device& d = dev(self);
    const volatile uint8_t* vram = reinterpret_cast<const volatile uint8_t*>(self->pixels);
    const uint32_t ib = st.ib.index_bytes;
    writes_wait(d, d.scanout_vram + st.ib.mem.vram, st.ib.mem.size);
    gpu::Vec<uint32_t>& out = ctx(d).scratch;
    out.clear();
    uint32_t run = 0;
    for (uint32_t i = 0; i <= dr.count; ++i) {
        uint32_t v = st.ib.restart_index;
        if (i < dr.count) {
            const volatile uint8_t* q = vram + st.ib.mem.vram + uint64_t{dr.first + i} * ib;
            v = 0;
            for (uint32_t k = ib; k--;) v = v << 8 | q[k];
        }
        if (v != st.ib.restart_index) {
            if (!out.push(v)) return no(d, "out of memory");
            ++run;
            continue;
        }
        if (run & 1) out.pop();
        run = 0;
        if (i < dr.count && !out.push(v)) return no(d, "out of memory");
    }
    if (out.empty()) return true;
    {
        Pb pb(d, 2);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mVertexBegin, prim);
    }
    constexpr uint32_t kChunk = 2047; // short header count
    for (uint32_t done = 0; done < out.size();) {
        const uint32_t k = static_cast<uint32_t>(out.size() - done < kChunk ? out.size() - done : kChunk);
        Pb pb(d, k + 1);
        if (!pb.ok()) return false;
        pb.hdr(k3d, mVbElementU32, k, true);
        for (uint32_t j = 0; j < k; ++j) pb.word(out[done + j]);
        done += k;
    }
    Pb pb(d, 2);
    if (!pb.ok()) return false;
    pb.mthd(k3d, mVertexEnd, 0);
    return true;
}

bool prims_report(Device& d, PipeCtx& c, const P::State& st, QSlot (&pq)[kCounters][2], uint32_t e);

bool pipe_draw(FbDev* self, P::State& st, const P::Draw& dr);

// Antialiased lines the GPU draws as quads (line_aa.h): independent segments, strips and loops without a geometry
// shader; stippled strips and loops carry the stipple counter across their segments, so the hardware draws those
// (with LINE_SMOOTH), as lines with a geometry shader, transform feedback or several viewports. Multisampling
// replaces line smoothing (GL 4.6 section 14.5.4).
bool aa_lines(Device& d, const P::State& st, const P::Draw& dr) {
    using PP = abi::PipePrim;
    const uint32_t f = st.rs.flags;
    if (!(f & abi::kPipeRsLineSmooth) || ctx(d).fp_aa || st.gs || !st.vs || !st.fs || !st.fs_ir) return false;
    if (dr.prim != PP::kLines && dr.prim != PP::kLineStrip && dr.prim != PP::kLineLoop) return false;
    if (((f & abi::kPipeRsLineStipple) && dr.prim != PP::kLines) || st.so.nbuf || (f & abi::kPipeRsDiscard) || st.views > 1)
        return false;
    bool ms = st.zs.valid() && st.zs.samples > 1;
    for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i) ms = ms || (st.color[i].valid() && st.color[i].samples > 1);
    return !(ms && (f & abi::kPipeRsMultisample));
}

// The vertex program's line geometry program for the flat inputs of the fragment program and the provoking vertex
Prog* line_gs(Device& d, const P::State& st) {
    Prog& vp = *prog(st.vs);
    const Prog& fs = *prog(st.fs);
    uint64_t flat = 0;
    for (uint32_t i = 0; i < vp.io.size() && i < 63; ++i) {
        const S::Io& o = vp.io[i];
        bool f = (o.sem == S::Sem::kColor || o.sem == S::Sem::kBackColor) && (st.rs.flags & abi::kPipeRsFlatShade);
        for (const S::Io& in : fs.io) f = f || (in.sem == o.sem && in.index == o.index && in.interp == S::Interp::kFlat);
        flat |= uint64_t{f} << i;
    }
    const bool first = st.rs.flags & abi::kPipeRsFlatFirst;
    const uint64_t key = flat | uint64_t{first} << 63;
    for (const Prog::LineGs& g : vp.line_gs)
        if (g.key == key) return g.gs;
    S::Module m;
    if (vp.io.size() > 63 || !line_aa_gs(vp.io, flat, first, m)) return no(d, "line geometry program"), nullptr;
    Prog* g = prog_create(d, m);
    if (!g) return nullptr;
    g->line_cb = 1;
    if (!vp.line_gs.push({key, g})) {
        code_free(d, *g);
        gpu::destroy(g);
        return nullptr;
    }
    return g;
}

// Draws through the line geometry program and the coverage fragment variant: -1 when they do not apply.
// The quads are neither culled, offset nor two-sided; flat values are the same at all their vertices.
int draw_aa_lines(FbDev* self, const P::State& st, const P::Draw& dr) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    Prog* gs = line_gs(d, st);
    if (!gs) return -1;
    P::State& as = c.aa_st;
    as = st;
    as.gs = reinterpret_cast<P::Shader*>(gs);
    as.rs.flags &= ~(abi::kPipeRsLineSmooth | abi::kPipeRsTwoSide | abi::kPipeRsFlatShade | abi::kPipeRsPolyStipple |
                     abi::kPipeRsOffsetFill | abi::kPipeRsOffsetLine | abi::kPipeRsOffsetPoint);
    as.rs.cull = abi::PipeCull::kNone, as.rs.poly_front = as.rs.poly_back = abi::PipePolyMode::kFill;
    c.fp_aa = true;
    const int r = !draw_ok(d, as, dr) ? -1 : pipe_draw(self, as, dr) ? 1 : 0;
    c.fp_aa = false;
    return r;
}

bool pipe_draw_supported(FbDev* self, const P::State& st, const P::Draw& dr) { return draw_ok(dev(self), st, dr); }
uint32_t shadow_mask(const P::State& st);
bool draw_shadowed(FbDev* self, const P::State& st, const P::Draw& dr, uint32_t mask);

bool pipe_draw(FbDev* self, P::State& st, const P::Draw& dr) {
    Device& d = dev(self);
    Accel& a = *d.accel;
    PipeCtx& c = ctx(d);
    if (!draw_ok(d, st, dr)) return false;
    if (const uint32_t m = shadow_mask(st)) return draw_shadowed(self, st, dr, m);
    if (aa_lines(d, st, dr))
        if (const int r = draw_aa_lines(self, st, dr); r >= 0) return r;
    batch_flush(d);
    const Prog* progs[kDrvStages] = {prog(st.vs), fp_for(d, st), st.gs ? prog(st.gs) : nullptr};
    const Prog* last = progs[2] ? progs[2] : progs[0];
    if (!a.pipe_state) c.valid = false, c.fetch_mask |= a.fetch_mask;
    if (!c.valid) {
        __builtin_memset(c.tsc_bound, 0, sizeof(c.tsc_bound)), __builtin_memset(c.tic_bound, 0, sizeof(c.tic_bound));
        c.vtx_known = 0;
    }
    if (!resident(d, progs[0]) || !resident(d, progs[1]) || (progs[2] && !resident(d, progs[2])))
        return no(d, "program larger than its code window");

    // Copies of sampled surfaces go back to their BOs; texture entries may wait on fences.
    // The loops over units and slots visit the set bits of their masks only
    for (uint32_t s = 0; s < kDrvStages; ++s)
        for (uint32_t m = progs[s] ? progs[s]->p.tex_mask : 0u; m; m &= m - 1) {
            const P::Texture& t = st.tex[kPipeStage[s]][src_unit(*progs[s], static_cast<uint32_t>(__builtin_ctz(m)))].tex;
            resolve(d, d.scanout_vram + t.mem.vram, t.mem.size);
        }
    uint32_t tic[kDrvStages][kG80UnitBinds], tex_mask[kDrvStages]{};
    bool tex_written = false, tex_stale = false;
    for (uint32_t s = 0; s < kDrvStages; ++s)
        for (uint32_t m = progs[s] ? progs[s]->p.tex_mask : 0u; m; m &= m - 1) {
            const auto u = static_cast<uint32_t>(__builtin_ctz(m));
            uint32_t level, levels;
            bool copy;
            P::TexBinding g;
            const P::TexBinding& tb = unit_binding(st, *progs[s], s, u, g);
            if (!tex_ok(d, tb, level, levels, copy, progs[s]->p.level_mask >> u & 1)) continue;
            if (!tex_entry(d, s, g80_unit_tic(u), tb, level, copy ? levels : 0, tex_written, tic[s][u])) return false;
            tex_mask[s] |= 1u << u;
            tex_stale = tex_stale || texels_stale(d, d.scanout_vram + tb.tex.mem.vram, tb.tex.mem.size);
        }
    uint32_t sbtic[kDrvStages][kG80GfxSbufs], sb_mask[kDrvStages]{};
    for (uint32_t s = 0; s < kDrvStages; ++s)
        for (uint32_t m = progs[s] ? progs[s]->p.gmem_mask & ((1u << kG80GfxSbufs) - 1) : 0u; m; m &= m - 1) {
            const auto b = static_cast<uint32_t>(__builtin_ctz(m));
            P::TexBinding tb;
            if (!sbuf_tex(st, s, b, tb)) continue;
            if (!tex_entry(d, s, kG80SbufTic + b, tb, 0, 0, tex_written, sbtic[s][b])) return false;
            sb_mask[s] |= 1u << b;
            tex_stale = tex_stale || texels_stale(d, d.scanout_vram + tb.tex.mem.vram, tb.tex.mem.size);
        }
    if (dr.indexed) writes_wait(d, d.scanout_vram + st.ib.mem.vram, st.ib.mem.size);
    Targets t;
    if (!acquire(d, st, t, 0, false, st.count_samples)) return false;
    uint32_t xmask = 0;
    (void)common_blend(st, &xmask);
    for (uint32_t i = 0; i < t.n; ++i)
        if (xmask >> i & 1) t.rt[i].rt_fmt = x_fmt(t.rt[i].rt_fmt);

    {
        Pb pb(d, 8 + kOrderWords + target_words(t.n) + kViewportWords + kRasterWords + blend_words(st.ncolor) + kDsWords +
                     3 * kProgramWords + kLinkageWords + kSoWords + kMsWords);
        if (!pb.ok()) return false;
        order_after_2d(pb, c);
        if (c.cp_written) { // constant, vertex and texture fetches of storage buffers and images wait for compute
            pb.mthd(kCp, mSerialize, 0);
            pb.mthd(k3d, mSerialize, 0);
            c.cp_written = false, c.mem_dirty = true;
        }
        if (c.so_written) { // vertex, constant and texture fetches of stream output wait for it
            pb.mthd(k3d, mSerialize, 0);
            c.so_written = false, c.mem_dirty = true;
        }
        if (a.code_dirty) {
            pb.mthd(k3d, mCodeCbFlush, 0);
            a.code_dirty = false;
        }
        samplecnt(pb, c, st.count_samples);
        // an unchanged target binding is not emitted again (Mesa nv50 validates the framebuffer on change only)
        Words<target_words(P::kMaxTargets)> tw;
        emit_targets(tw, t);
        if (!c.valid || !(tw == c.targets)) pb.words(tw.w, tw.n), c.targets = tw;
        const PipeCtx::Last& l = c.last;
        bool views_same = l.views == st.views;
        for (uint32_t i = 1; i < st.views && views_same; ++i) {
            const P::View& a = l.more_views[i - 1];
            const P::View b = P::view(st, i);
            views_same = !__builtin_memcmp(&a.vp, &b.vp, sizeof(a.vp)) && a.scissor_en == b.scissor_en &&
                         !__builtin_memcmp(&a.scissor, &b.scissor, sizeof(a.scissor));
        }
        if (!c.valid || t.w != c.fb_w || t.h != c.fb_h || __builtin_memcmp(&l.vp, &st.vp, sizeof(st.vp)) ||
            l.scissor_en != st.scissor_en || !views_same ||
            __builtin_memcmp(&l.scissor, &st.scissor, sizeof(st.scissor)) ||
            ((l.rs.flags ^ st.rs.flags) & abi::kPipeRsClipHalfZ))
            emit_viewport(pb, st, t.w, t.h);
        bool ms_valid = c.valid;
        if (!c.valid || __builtin_memcmp(&l.rs, &st.rs, sizeof(st.rs)) || c.last_vp != progs[0] || c.last_gp != progs[2] ||
            ((st.rs.flags & abi::kPipeRsPolyStipple) && t.h != c.fb_h))
            emit_raster(pb, st.rs, last->p.clip_mask, last->p.cull_mask, t.h), ms_valid = false; // it clears MS_ENABLE
        if (!c.valid || l.ncolor != st.ncolor || l.blend_targets != blend_targets(st) ||
            __builtin_memcmp(l.blend, st.blend, st.ncolor ? st.ncolor * sizeof(P::Blend) : sizeof(P::Blend)) ||
            __builtin_memcmp(l.blend_color, st.blend_color, sizeof(st.blend_color)) ||
            (st.blend[0].dual_source() && c.last_fp != progs[1]))
            emit_blend(d, pb, st);
        if (!c.valid || __builtin_memcmp(&l.ds, &st.ds, sizeof(st.ds)) || l.zs_valid != st.zs.valid())
            emit_ds(pb, st);
        if (!c.valid || c.last_vp != progs[0] || c.last_fp != progs[1] || c.last_gp != progs[2] ||
            ((l.rs.flags ^ st.rs.flags) & kLinkageFlags) || l.rs.clip_mask != st.rs.clip_mask || !so_same(c, st.so)) {
            emit_program(pb, *progs[0]);
            emit_program(pb, *progs[1]);
            if (progs[2]) emit_program(pb, *progs[2]);
            emit_linkage(&pb, *progs[0], *progs[1], st.rs.flags & kLinkageFlags, st.rs.clip_mask, &st.so, progs[2]);
            if (!so_keep(c, st.so)) return false;
        }
        if (c.so_on || st.so.nbuf) emit_so(d, pb, c, st, dr);
        Words<kMsWords> mw;
        emit_ms(mw, st, t.ms_mode);
        if (!ms_valid || !(mw == c.ms)) pb.words(mw.w, mw.n), c.ms = mw;
    }
    a.pipe_state = true;
    if (!emit_cbufs(d, st, t, progs)) return false;
    {
        Pb pb(d, 6 + kDrvStages * (4 * kHwUnits + 2 * kG80FetchUnits + 2 * kG80GfxSbufs + 2) + kVertexWords + 12);
        if (!pb.ok()) return false;
        if (tex_mask[0] | tex_mask[1] | tex_mask[2] | sb_mask[0] | sb_mask[1] | sb_mask[2]) {
            if (tex_written) {
                pb.mthd(k3d, mTicFlush, 0);
                pb.mthd(k3d, mTscFlush, 0);
            }
            if (tex_stale) pb.mthd(k3d, mTexCacheCtl, 0x20), texels_fresh(d);
        }
        for (uint32_t s = 0; s < kDrvStages; ++s)
            for (uint32_t m = tex_mask[s]; m; m &= m - 1) {
                const auto u = static_cast<uint32_t>(__builtin_ctz(m));
                if (u < kHwUnits) bind_tsc(pb, c, s, u, tic[s][u] << 12 | u << 4 | 1);
                bind_tic(pb, c, s, g80_unit_tic(u), tic[s][u] << 9 | g80_unit_tic(u) << 1 | 1);
            }
        for (uint32_t s = 0; s < kDrvStages; ++s) {
            const uint32_t fetch = tex_mask[s] >> kHwUnits;
            // fetch bindings and storage buffers name TSC 0: bound to one of their entries when unit 0 is unused
            if ((fetch || sb_mask[s]) && !(tex_mask[s] & 1))
                bind_tsc(pb, c, s, 0, (fetch ? tic[s][kHwUnits + __builtin_ctz(fetch)] : sbtic[s][__builtin_ctz(sb_mask[s])]) << 12 | 1);
            for (uint32_t m = sb_mask[s]; m; m &= m - 1) {
                const auto b = static_cast<uint32_t>(__builtin_ctz(m));
                bind_tic(pb, c, s, kG80SbufTic + b, sbtic[s][b] << 9 | (kG80SbufTic + b) << 1 | 1);
            }
        }
        if (!emit_vertex(d, pb, st, *progs[0])) return false;
        if (c.mem_dirty) pb.mthd(k3d, mVtxArrayFlush, 0);
        const uint32_t bias = dr.indexed ? static_cast<uint32_t>(dr.base_vertex) : 0;
        if (!c.valid || bias != c.index_bias) {
            pb.mthd(k3d, mVbElementBase, bias);
            pb.mthd(k3d, mVertexIdBase, bias); // NV84+, G86 is class 0x8297
            c.index_bias = bias;
        }
        if (!c.valid || dr.base_instance != c.instance_base) {
            pb.mthd(k3d, mVbInstanceBase, dr.base_instance);
            c.instance_base = dr.base_instance;
        }
        const uint32_t restart = dr.indexed && st.ib.restart ? 1u : 0u;
        if (!c.valid || restart != c.restart || (restart && st.ib.restart_index != c.restart_index)) {
            pb.mthd(k3d, mPrimRestart, restart, st.ib.restart_index);
            c.restart = restart, c.restart_index = st.ib.restart_index;
        }
    }
    c.mem_dirty = false;

    QSlot pq[kCounters][2]{};
    if (!prims_report(d, c, st, pq, 0)) return false;
    const uint32_t prim = static_cast<uint32_t>(dr.prim);
    const bool strip_adj = dr.prim == abi::PipePrim::kTriangleStripAdj;
    const uint32_t count = strip_adj ? dr.count & ~1u : dr.count;
    for (uint32_t i = 0; i < dr.instances; ++i) {
        const uint32_t p = prim | (i ? 0x10000000u : 0u); // VERTEX_BEGIN_GL_INSTANCE_NEXT
        if (edges(st, dr)) {
            if (!draw_edges(self, st, dr, p)) return false;
            continue;
        }
        if (strip_adj && dr.indexed && st.ib.restart) {
            if (!draw_strip_adj(self, st, dr, p)) return false;
            continue;
        }
        if (!count) continue;
        if (dr.indexed) {
            if (!draw_indexed(d, st, p, dr.first, count)) return false;
            continue;
        }
        Pb pb(d, 7);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mVertexBegin, p);
        pb.mthd(k3d, mVbFirst, dr.first, count);
        pb.mthd(k3d, mVertexEnd, 0);
    }

    if (!prims_report(d, c, st, pq, 1)) return false;
    const uint32_t seq = next_seq(d);
    for (const Prog* pr : progs)
        if (pr) const_cast<Prog*>(pr)->last_use = seq;
    for (uint32_t s = 0; s < kDrvStages; ++s)
        for (uint32_t m = tex_mask[s]; m; m &= m - 1) c.tex_seq[tic[s][__builtin_ctz(m)] - kTexAccel] = seq;
    mark_used(d, t);
    busy_prune(d);
    for (uint32_t s = 0; s < kDrvStages; ++s)
        for (uint32_t m = tex_mask[s]; m; m &= m - 1) {
            const P::Texture& t = st.tex[kPipeStage[s]][src_unit(*progs[s], static_cast<uint32_t>(__builtin_ctz(m)))].tex;
            busy_add(d, d.scanout_vram + t.mem.vram, t.mem.size, false);
        }
    // Only the fetched bytes stay busy, so later writes behind them in a streaming buffer take the BAR1 path.
    uint32_t slots = 0;
    for (uint32_t i = 0; i < st.nattrib; ++i)
        if (attr_used(*progs[0], st.attrib[i].location) && st.vb[st.attrib[i].slot].mem.size) slots |= 1u << st.attrib[i].slot;
    for (uint32_t slot = 0; slots >> slot; ++slot) {
        if (!(slots >> slot & 1)) continue;
        uint64_t off, bytes;
        vb_fetch_range(st, *progs[0], dr, slot, off, bytes);
        if (bytes) busy_add(d, d.scanout_vram + st.vb[slot].mem.vram + off, bytes, false);
    }
    for (uint32_t s = 0; s < kDrvStages; ++s)
        for (uint32_t m = progs[s] ? progs[s]->p.cbuf_mask & ((1u << kCbSlots) - 2) : 0u; m; m &= m - 1) {
            const auto b = static_cast<uint32_t>(__builtin_ctz(m));
            const P::CBuf& cb = st.cb[kPipeStage[s]][b - 1];
            if (b != progs[s]->lodq_cb && b != progs[s]->line_cb && cb.mem.size) busy_add(d, d.scanout_vram + cb.mem.vram, cb.mem.size, false);
        }
    for (uint32_t s = 0; s < kDrvStages; ++s)
        for (uint32_t m = progs[s] ? progs[s]->p.gmem_mask & ((1u << kG80GfxSbufs) - 1) : 0u; m; m &= m - 1) {
            const P::Mem& sb = st.gfx_sbuf[kPipeStage[s]][__builtin_ctz(m)];
            if (sb.size) busy_add(d, d.scanout_vram + sb.vram, sb.size, false);
        }
    for (uint32_t b = 0; b < st.so.nbuf; ++b) busy_add(d, d.scanout_vram + st.so.buf[b].mem.vram, st.so.buf[b].mem.size, true);
    if (dr.indexed) {
        const uint64_t ib = st.ib.index_bytes, start = uint64_t{dr.first} * ib, end = start + uint64_t{dr.count} * ib;
        const uint64_t size = st.ib.mem.size, s0 = start < size ? start : size, e0 = end < size ? end : size;
        if (e0 > s0) busy_add(d, d.scanout_vram + st.ib.mem.vram + s0, e0 - s0, false);
    }
    PipeCtx::Last& l = c.last;
    // memcpy keeps the padding the comparisons above see
    __builtin_memcpy(&l.vp, &st.vp, sizeof(l.vp));
    __builtin_memcpy(&l.scissor, &st.scissor, sizeof(l.scissor));
    if (st.views > 1) __builtin_memcpy(l.more_views, st.more_views, (st.views - 1) * sizeof(P::View));
    __builtin_memcpy(l.blend, st.blend, sizeof(l.blend));
    __builtin_memcpy(l.blend_color, st.blend_color, sizeof(l.blend_color));
    __builtin_memcpy(&l.ds, &st.ds, sizeof(l.ds));
    __builtin_memcpy(&l.rs, &st.rs, sizeof(l.rs));
    l.scissor_en = st.scissor_en, l.views = st.views, l.ncolor = st.ncolor, l.blend_targets = blend_targets(st);
    l.zs_valid = st.zs.valid();
    c.last_vp = progs[0], c.last_fp = progs[1], c.last_gp = progs[2];
    c.fb_w = t.w, c.fb_h = t.h;
    texel_targets(d, st);
    c.valid = c.busy3d = true;
    return true;
}

// CLEAR_BUFFERS over the viewport rectangle (CLEAR_FLAGS 0x10 at init), which serves as the clear rectangle.
// It ignores STENCIL_FRONT_MASK (G86), so a partial stencil write mask draws a scissored triangle covering the
// target with stencil ALWAYS / REPLACE instead (Mesa st_cb_clear clear_with_quad).
bool pipe_clear(FbDev* self, P::State& st, const P::Clear& cl) {
    Device& d = dev(self);
    Accel& a = *d.accel;
    PipeCtx& c = ctx(d);
    if (!targets_ok(d, st)) return false;
    const bool masks = !(cl.mask & abi::kPipeClearNoMasks);
    const uint8_t wm = masks ? st.ds.front.writemask : 0xff;
    uint32_t zs_mode = 0;
    if (st.zs.valid()) {
        if ((cl.mask & abi::kPipeClearDepth) && (!masks || st.ds.depth_write)) zs_mode |= 1;
        if ((cl.mask & abi::kPipeClearStencil) && wm && P::fmt_has_stencil(st.zs.fmt)) zs_mode |= 2;
    }
    // Colour components per target (CLEAR_BUFFERS R..A); several targets clear one by one (nv50_clear)
    uint32_t cmask[P::kMaxTargets] = {}, cany = 0;
    for (uint32_t i = 0; i < st.ncolor && (cl.mask & abi::kPipeClearColor); ++i)
        if (st.color[i].valid()) cany |= cmask[i] = masks ? st.blend[i].color_mask & 0xfu : 0xfu;
    if (!zs_mode && !cany) return true;
    batch_flush(d);
    uint32_t x0 = 0, y0 = 0, x1 = 8192, y1 = 8192;
    if (st.scissor_en) {
        x0 = st.scissor.x, y0 = st.scissor.y;
        x1 = st.scissor.x + uint64_t{st.scissor.w} < 8192 ? st.scissor.x + st.scissor.w : 8192;
        y1 = st.scissor.y + uint64_t{st.scissor.h} < 8192 ? st.scissor.y + st.scissor.h : 8192;
    }
    if (!a.pipe_state) c.fetch_mask |= a.fetch_mask;
    Targets t;
    uint32_t fill_c = 0;
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (!x0 && !y0 && x1 >= st.color[i].width && y1 >= st.color[i].height && cmask[i] == 0xf) fill_c |= 1u << i;
    const bool fill_z = st.zs.valid() && !x0 && !y0 && x1 >= st.zs.width && y1 >= st.zs.height &&
                        zs_mode == (P::fmt_has_stencil(st.zs.fmt) ? 3u : 1u) && wm == 0xff;
    if (!acquire(d, st, t, fill_c, fill_z)) return no(d, "render target copies");
    x1 = x1 < t.w ? x1 : t.w, y1 = y1 < t.h ? y1 : t.h;
    if (x1 <= x0 || y1 <= y0) return true;
    const bool quad = (zs_mode & 2) && wm != 0xff;
    const Prog* qvp = quad ? clear_vp(d) : nullptr;
    const Prog* qfp = quad ? null_fs(d) : nullptr;
    uint64_t vb = 0;
    if (quad) {
        if (!resident(d, qvp) || !resident(d, qfp) || !a.vtx.alloc(d, 6 * 4, 256, vb)) return no(d, "stencil clear quad");
        const float v[6] = {-1.0f, -1.0f, 3.0f, -1.0f, -1.0f, 3.0f};
        volatile uint32_t* out = d.cpu32(vb);
        for (uint32_t i = 0; i < 6; ++i) out[i] = abi::cpu_to_le32(fu(v[i]));
        zs_mode &= ~2u;
    }
    Pb pb(d, 42 + 2 + kSoOffWords + 7 * (st.ncolor ? st.ncolor - 1 : 0) + kOrderWords + target_words(t.n) + (quad ? 80 + 2 * kProgramWords + kLinkageWords + 2 * P::kMaxAttribs : 0));
    if (!pb.ok()) return no(d, "push buffer");
    order_after_2d(pb, c);
    samplecnt(pb, c, false);
    pb.mthd(k3d, mRasterizeEnable, 1); // discarding draws drop clears too
    so_off(pb, c);
    emit_targets(pb, t);
    a.pipe_state = true;
    c.valid = false; // viewport, colour mask and depth state change outside the draw diff
    pb.mthd(k3d, mVpHoriz, (x1 - x0) << 16 | x0, (y1 - y0) << 16 | y0);
    pb.mthd(k3d, mScissorEnable, 1, 8192u << 16, 8192u << 16);
    if (zs_mode & 1) {
        pb.mthd(k3d, mDepthWrite, 1); // required for depth clears (docs §3.5)
        pb.mthd(k3d, mClearDepth, fu(cl.depth < 0.0f ? 0.0f : cl.depth > 1.0f ? 1.0f : cl.depth));
    }
    if (zs_mode & 2) {
        pb.mthd(k3d, mStencilFrontRef + 4, 0xff);
        pb.mthd(k3d, mClearStencil, cl.stencil);
    }
    // CLEAR_COLOR holds the colour bits: integer targets take the integer values (Mesa nv50_clear, a union)
    int cint = -1;
    auto clear_color = [&](uint32_t i) {
        const int in = P::fmt_is_integer(rt_view(st.color[i].fmt));
        if (in == cint) return;
        cint = in;
        pb.mthd(k3d, mClearColor, in ? cl.color_bits[0] : fu(cl.color[0]), in ? cl.color_bits[1] : fu(cl.color[1]),
                in ? cl.color_bits[2] : fu(cl.color[2]), in ? cl.color_bits[3] : fu(cl.color[3]));
    };
    if (cany) {
        pb.mthd(k3d, mColorMaskCommon, 1);
        pb.mthd(k3d, mColorMask, 0x1111);
        if (cmask[0]) clear_color(0);
    }
    if (zs_mode || cmask[0]) pb.mthd(k3d, mClearBuffers, cmask[0] << 2 | zs_mode);
    for (uint32_t i = 1; i < st.ncolor; ++i)
        if (cmask[i]) clear_color(i), pb.mthd(k3d, mClearBuffers, i << 6 | cmask[i] << 2);
    if (quad) {
        if (a.code_dirty) {
            pb.mthd(k3d, mCodeCbFlush, 0);
            a.code_dirty = false;
        }
        pb.mthd(k3d, mVpHoriz, t.w << 16, t.h << 16);
        pb.mthd(k3d, mScissorEnable, 1, x1 << 16 | x0, y1 << 16 | y0);
        pb.mthd(k3d, mVpScale, fu(t.w * 0.5f), fu(t.h * 0.5f), fu(0.5f), fu(t.w * 0.5f), fu(t.h * 0.5f), fu(0.5f));
        pb.mthd(k3d, mCullEnable, 0);
        pb.mthd(k3d, mPolyModeFront, 0x1b02, 0x1b02, 0);
        pb.mthd(k3d, mPolyStipple, 0);
        pb.mthd(k3d, mPolyOffsetPoint, 0, 0, 0);
        pb.mthd(k3d, mMsEnable, 0);
        pb.mthd(k3d, mBlendEnable, 0);
        pb.mthd(k3d, mColorMaskCommon, 1);
        pb.mthd(k3d, mColorMask, 0);
        pb.mthd(k3d, mAlphaTest, 0);
        pb.mthd(k3d, mDepthTest, 0);
        pb.mthd(k3d, mDepthWrite, 0);
        pb.mthd(k3d, mDepthBounds, 0);
        const uint32_t rep = nv_stencil_op(static_cast<uint32_t>(abi::PipeStencilOp::kReplace));
        pb.mthd(k3d, mStencilEnable, 1, rep, rep, rep, nv_cmp(static_cast<uint32_t>(abi::PipeCompare::kAlways)));
        pb.mthd(k3d, mStencilFrontRef, cl.stencil & 0xffu, wm, 0xff);
        pb.mthd(k3d, mStencilTwoSide, 0);
        emit_program(pb, *qvp);
        emit_program(pb, *qfp);
        emit_linkage(&pb, *qvp, *qfp);
        for (uint32_t loc = 1; loc < P::kMaxAttribs; ++loc)
            if (c.fetch_mask >> loc & 1) pb.mthd(k3d, mVtxFetch + loc * 16, 0);
        if (c.inst_mask & 1) pb.mthd(k3d, mVtxPerInstance, 0);
        c.fetch_mask = a.fetch_mask = 1, c.inst_mask &= ~1u;
        const uint64_t va = kVmBase + vb, end = va + 6 * 4 - 1;
        pb.mthd(k3d, mVtxAttrib, kAttrFloat2);
        pb.mthd(k3d, mVtxFetch, 0x20000000u | 8, hi(va), lo(va), 0);
        pb.mthd(k3d, mVtxLimit, hi(end), lo(end));
        pb.mthd(k3d, mVtxArrayFlush, 0);
        pb.mthd(k3d, mVertexBegin, 4); // TRIANGLES
        pb.mthd(k3d, mVbFirst, 0, 3);
        pb.mthd(k3d, mVertexEnd, 0);
        const uint32_t seq = next_seq(d);
        const_cast<Prog*>(qvp)->last_use = const_cast<Prog*>(qfp)->last_use = seq;
        a.vtx.used(d, vb, 6 * 4);
    }
    mark_used(d, t);
    texel_targets(d, st);
    c.busy3d = true;
    return true;
}

bool copy_active(const Device& d, uint64_t vram, uint64_t bytes) {
    const Accel& a = *d.accel;
    for (const CSurf& cs : a.cs)
        if (cs.active && overlaps(cs.key, csurf_span(cs), vram, bytes)) return true;
    for (const ZSurf& z : a.zs)
        if (z.active && overlaps(z.key, zeta_span(z), vram, bytes)) return true;
    return false;
}

constexpr uint32_t kM2mfLines = 2047;
constexpr uint32_t m2mf_words(uint32_t lines) { return 8 + 11 * ((lines + kM2mfLines - 1) / kM2mfLines); }

// Writes the GPU may still access go through the DMA staging and M2MF from this size instead of SIFC data; idle
// ranges take CPU stores into BAR1 below kBar1Max, which need no copy, fence or ordering against 3D
constexpr uint32_t kStageMin = 4096, kBar1Max = 64u << 10;

// Byte runs of the staging slots copied by M2MF behind the queued work (one line each, at most 128 KiB as Mesa
// nv50_m2mf_copy_linear); 3D waits for them as for blits (order_after_2d).
bool staged_write(Device& d, uint64_t vram, const uint8_t* src, uint32_t bytes) {
    constexpr uint32_t run = Staging::kSlotBytes;
    for (uint32_t done = 0; done < bytes;) {
        const uint32_t n = bytes - done < run ? bytes - done : run;
        uint32_t off;
        uint8_t* cpu;
        if (!stage_slot(d, off, cpu)) return false;
        __builtin_memcpy(cpu, src + done, n);
        {
            Pb pb(d, m2mf_words(1));
            if (!pb.ok()) return false;
            m2mf_rect(pb, kVmBase + vram + done, n, kVmSysBase + off, n, n, 1);
        }
        if (!stage_used(d, n)) return false;
        done += n;
    }
    return true;
}

// Writes of bytes nothing on the GPU still accesses go through BAR1 up to kBar1Max, others through the DMA
// staging; without staging or below kStageMin they follow the queued work through SIFC R8 into a pitch view,
// 32 KiB per transfer (Mesa nv50_sifc_linear_u8).
bool pipe_write(FbDev* self, uint64_t dst, const void* data, uint32_t bytes) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    if (!bytes) return true;
    if (!in_fb(d, dst, bytes)) return false;
    const uint64_t vram = d.scanout_vram + dst;
    const auto* src = static_cast<const uint8_t*>(data);
    busy_prune(d, true);
    Staging::Stats& stats = d.stage.stats;
    ++stats.writes;
    const bool idle = d.cpu_visible(vram, bytes) && !copy_active(d, vram, bytes) && !busy_hit(d, vram, bytes, false);
    const bool staged = bytes >= kStageMin && (!idle || bytes >= kBar1Max) && stage_map(d);
    if (!staged && idle) {
        ++stats.bar1;
        csurf_dirty(d, vram, bytes);
        volatile uint8_t* p = d.bar1 + vram;
        uint32_t i = 0;
        for (; i < bytes && ((vram + i) & 3); ++i) p[i] = src[i];
        for (; i + 4 <= bytes; i += 4) {
            uint32_t w;
            __builtin_memcpy(&w, src + i, 4);
            *reinterpret_cast<volatile uint32_t*>(p + i) = w;
        }
        for (; i < bytes; ++i) p[i] = src[i];
        c.mem_dirty = true;
        return true;
    }
    batch_flush(d);
    resolve(d, vram, bytes);     // active copies of the range land first
    csurf_dirty(d, vram, bytes); // clean copies of it are stale afterwards
    if (c.busy3d) {
        Pb pb(d, 2);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mSerialize, 0); // draws reading the old bytes finish first
        c.busy3d = false;
    }
    if (staged) {
        if (!staged_write(d, vram, src, bytes)) return false;
        ++stats.staged, stats.staged_bytes += bytes;
        busy_add(d, vram, bytes, true);
        c.mem_dirty = true;
        c.busy2d = true; // draws after the M2MF copies
        return true;
    }
    constexpr uint32_t kChunk = 0x8000, kFmtR8 = 0xf3;
    for (uint32_t done = 0; done < bytes;) {
        const uint32_t n = bytes - done < kChunk ? bytes - done : kChunk;
        const uint64_t at = vram + done, va = kVmBase + (at & ~uint64_t{0xff});
        {
            Pb pb(d, 23);
            if (!pb.ok()) return false;
            pb.mthd(k2d, k2dDstFormat, kFmtR8, 1);
            pb.mthd(k2d, k2dDstFormat + 0x14, 262144, 65536, 1, hi(va), lo(va));
            pb.mthd(k2d, k2dSifcBitmap, 0, kFmtR8);
            pb.mthd(k2d, k2dSifcWidth, n, 1, 0, 1, 0, 1, 0, static_cast<uint32_t>(at & 0xff), 0, 0);
        }
        const uint32_t words = (n + 3) / 4;
        for (uint32_t w = 0; w < words;) {
            const uint32_t k = words - w < kSifcChunk ? words - w : kSifcChunk;
            Pb pb(d, k + 1);
            if (!pb.ok()) return false;
            pb.hdr(k2d, k2dSifcData, k, true);
            for (uint32_t i = 0; i < k; ++i) {
                uint8_t v[4] = {};
                const uint32_t o = (w + i) * 4;
                for (uint32_t b = 0; b < 4 && o + b < n; ++b) v[b] = src[done + o + b];
                pb.word(abi::rd_le32(v));
            }
            w += k;
        }
        done += n;
    }
    busy_add(d, vram, bytes, true);
    c.mem_dirty = c.busy2d = true;
    return true;
}

// New BO ranges clear with 2D fills of 4 KiB rows; the range stays busy for BAR1 writes until they pass, a 2D
// SERIALIZE orders later M2MF copies and draws order after 2D work (busy2d)
bool hw_vram_clear(FbDev* self, uint64_t off, uint64_t bytes) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    constexpr uint32_t kRow = 4096, kRows = 8192;
    const uint64_t vram = d.scanout_vram + off;
    if (!bytes || bytes % kRow || vram & 0xff || !in_fb(d, off, bytes)) return false;
    batch_flush(d);
    csurf_dirty(d, vram, bytes);
    for (uint64_t done = 0; done < bytes;) {
        const auto rows = static_cast<uint32_t>((bytes - done) / kRow < kRows ? (bytes - done) / kRow : kRows);
        Pb pb(d, 24);
        if (!pb.ok()) return false;
        surf2d(pb, k2dDstFormat, {kVmBase + vram + done, kRow, kRow / 4, rows, false});
        pb.mthd(k2d, 0x0580, 4, kFmtBgra8, 0);         // DRAW_SHAPE rects, DRAW_COLOR_FORMAT, DRAW_COLOR
        pb.mthd(k2d, 0x0600, 0, 0, kRow / 4, rows);     // DRAW_POINT32_X/Y(0), (1)
        pb.mthd(k2d, mSerialize, 0);
        done += uint64_t{rows} * kRow;
    }
    busy_add(d, vram, bytes, true);
    c.mem_dirty = c.busy2d = true;
    return true;
}

// ---- blits: the 2D engine (Mesa nv50_blit_eng2d), on current colour copies in place ----

constexpr uint32_t kMaxDim = 8192; // 2D surface and blit size limit

enum class View { kFail, kDirect, kStaged };

// 2D view of a blit surface: an active colour copy holds the newest pixels and is used when it covers the rect,
// otherwise it is resolved first. Pitch views need 64-byte pitches and 256-byte aligned bases; a valid surface
// that misses only those is staged.
View blit_view(Device& d, const P::Surface& s, const P::Rect& r, uint32_t fmt, Surf2d& v, CSurf*& cs) {
    if (placed(s)) { // driver layout
        cs = nullptr;
        const BlSlice o = native_slice(d, s);
        v = {o.va, 0, s.width, s.height, true, fmt, o.tile};
        return o.va ? View::kDirect : View::kFail;
    }
    const uint64_t key = d.scanout_vram + s.mem.vram;
    cs = csurf_find(*d.accel, key, s.pitch);
    if (cs && !cs->active) cs = nullptr;
    if (!csurf_unwide(d, cs)) return View::kFail;
    const uint32_t bytes = P::fmt_info(s.fmt).bytes;
    // the copy rows hold cs->w * 4 bytes: texels of the view format
    const uint32_t cw = cs && bytes ? cs->w * 4 / bytes : 0;
    if (cs && r.x + r.w <= cw && r.y + r.h <= cs->h) {
        v = {kVmColorBase + cs->mem.vram, 0, cw, cs->h, true, fmt};
        return View::kDirect;
    }
    if (!in_fb(d, s.mem.vram, s.mem.size) || !bytes || !s.pitch || s.pitch / bytes < s.width || s.width > kMaxDim ||
        s.height > kMaxDim || uint64_t{s.pitch} * s.height > s.mem.size)
        return View::kFail;
    // also a layered copy that holds this layer past its base
    resolve(d, key, uint64_t{s.pitch} * s.height), cs = nullptr;
    v = {kVmBase + key, s.pitch, s.width, s.height, false, fmt};
    return (s.pitch & 63) || (key & 0xff) ? View::kStaged : View::kDirect;
}

// Staging of at least bytes, grown geometrically once the GPU is done with the old one.
bool stage_reserve(Device& d, PipeCtx& c, uint64_t bytes) {
    if (c.stage.size >= bytes) return true;
    uint64_t size = c.stage.size ? c.stage.size : 0x10000;
    while (size < bytes) size *= 2;
    wait_seq(d, c.stage_use);
    if (c.stage.size) d.gpu_heap.release(c.stage.vram, c.stage.size);
    c.stage = d.alloc(d.gpu_heap, size, 0x100);
    return c.stage.size != 0;
}

// Linear byte rectangle copy on M2MF (Mesa nv50_m2mf_transfer_rect, linear in and out), 2047 lines per pass.
void m2mf_rect(Pb& pb, uint64_t dst, uint32_t dpitch, uint64_t src, uint32_t spitch, uint32_t line_bytes, uint32_t lines) {
    pb.mthd(kM2mf, 0x0200, 1);       // LINEAR_IN
    pb.mthd(kM2mf, 0x0314, spitch);  // PITCH_IN
    pb.mthd(kM2mf, 0x021c, 1);       // LINEAR_OUT
    pb.mthd(kM2mf, 0x0318, dpitch);  // PITCH_OUT
    for (uint32_t done = 0; done < lines;) {
        const uint32_t n = lines - done < kM2mfLines ? lines - done : kM2mfLines;
        const uint64_t si = src + uint64_t{done} * spitch, di = dst + uint64_t{done} * dpitch;
        pb.mthd(kM2mf, 0x0238, hi(si), hi(di));                   // OFFSET_IN_HIGH, OFFSET_OUT_HIGH
        pb.mthd(kM2mf, 0x030c, lo(si), lo(di));                   // OFFSET_IN, OFFSET_OUT
        pb.mthd(kM2mf, 0x031c, line_bytes, n, (1 << 8) | 1, 0);   // LINE_LENGTH_IN, LINE_COUNT, FORMAT, BUFFER_NOTIFY
        done += n;
    }
}

// One side of a raw M2MF copy: a driver-layout slice (block-linear) or a pitch range
struct RawSide {
    bool tiled = false;
    uint64_t va = 0, key = 0, bytes = 0;
    uint32_t pitch = 0, wb = 0, h = 0, tile = 0;
};
constexpr uint32_t kM2mfTiledRow = 65536; // M2MF breaks at the 64 KiB boundary of tiled rows (Mesa nv50_transfer.c)

bool raw_side(Device& d, const P::Surface& s, const P::Rect& r, RawSide& o) {
    const uint32_t bpp = P::fmt_info(s.fmt).bytes;
    if (uint64_t{r.x} + r.w > s.width || uint64_t{r.y} + r.h > s.height) return false;
    o.key = d.scanout_vram + s.mem.vram;
    if (placed(s)) {
        const BlSlice b = native_slice(d, s);
        o.tiled = true, o.va = b.va, o.bytes = s.mem.size, o.wb = b.pitch, o.h = b.rows, o.tile = b.tile;
        return o.va && o.wb <= kM2mfTiledRow;
    }
    if (!in_fb(d, s.mem.vram, s.mem.size) || s.pitch / bpp < s.width || uint64_t{s.pitch} * s.height > s.mem.size)
        return false;
    o.va = kVmBase + o.key + uint64_t{r.y} * s.pitch + uint64_t{r.x} * bpp, o.pitch = s.pitch;
    o.key += uint64_t{r.y} * s.pitch, o.bytes = uint64_t{r.h} * s.pitch;
    return true;
}

// Unscaled copies of 16-byte texels to or from native 3D slices: M2MF moves the bytes (Mesa
// nv50_resource_copy_region). The 2D engine has no 16-byte integer format, and RGBA32_FLOAT copies are not known
// to keep NaN payloads. Tiled to tiled goes through the linear staging buffer.
bool raw_copy_ok(Device& d, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr) {
    RawSide a, b;
    return raw_side(d, dst, dr, a) && raw_side(d, src, sr, b);
}

bool raw_copy(Device& d, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr) {
    PipeCtx& c = ctx(d);
    RawSide ds, ss;
    if (!raw_side(d, dst, dr, ds) || !raw_side(d, src, sr, ss)) return no(d, "raw copy surface");
    const uint32_t bpp = P::fmt_info(src.fmt).bytes, line = dr.w * bpp, lines = dr.h;
    const uint32_t spitch = (line + 63) & ~63u;
    batch_flush(d);
    // pitch sides: newer pixels in a colour copy come back first, a written range drops its copies
    if (!ss.tiled) resolve(d, ss.key, ss.bytes);
    if (!ds.tiled) resolve(d, ds.key, ds.bytes), csurf_dirty(d, ds.key, ds.bytes);
    const bool staged = ss.tiled && ds.tiled;
    if (staged && !stage_reserve(d, c, uint64_t{spitch} * lines)) return no(d, "blit staging memory");
    const uint64_t stage_va = kVmBase + c.stage.vram;
    Pb pb(d, 4 + 2 * m2mf_tiled_words(lines));
    if (!pb.ok()) return no(d, "push buffer");
    pb.mthd(k3d, mSerialize, 0); // draws writing the source or reading the destination finish first
    if (staged) {
        m2mf_tiled(pb, ss.va, ss.wb, ss.h, sr.x * bpp, sr.y, stage_va, spitch, line, lines, true, ss.tile);
        m2mf_tiled(pb, ds.va, ds.wb, ds.h, dr.x * bpp, dr.y, stage_va, spitch, line, lines, false, ds.tile);
        c.stage_use = next_seq(d);
    } else if (ss.tiled) {
        m2mf_tiled(pb, ss.va, ss.wb, ss.h, sr.x * bpp, sr.y, ds.va, ds.pitch, line, lines, true, ss.tile);
    } else {
        m2mf_tiled(pb, ds.va, ds.wb, ds.h, dr.x * bpp, dr.y, ss.va, ss.pitch, line, lines, false, ds.tile);
    }
    pb.mthd(k3d, mSerialize, 0); // later draws see the result
    busy_add(d, ss.key, ss.bytes, false);
    busy_add(d, ds.key, ds.bytes, true);
    c.mem_dirty = true;
    return true;
}

// Conversions the 2D engine performs faithfully: none between differing formats except 8-bit RGBA orderings.
// raw: equal formats copy as raw texels of their size (texels wider than 4 bytes as 4-byte ones, mip_chain).
bool blit_formats(PipeFmt df, PipeFmt sf, bool raw, uint32_t& dfmt, uint32_t& sfmt) {
    const P::FmtInfo& fi = P::fmt_info(sf);
    if (raw && df == sf && !fi.compressed && fi.kind != P::kDepth && raw_2d_fmt(fi.bytes)) {
        dfmt = sfmt = raw_2d_fmt(fi.bytes > 4 ? 4 : fi.bytes);
        return true;
    }
    // the 2D engine neither decodes nor encodes sRGB (unfiltered copies within one sRGB format come as unorm)
    if (P::fmt_info(df).srgb || fi.srgb) return false;
    dfmt = tex_fmt(df).rt, sfmt = tex_fmt(sf).rt;
    if (!nv::g80::surf_2d(dfmt) || !nv::g80::surf_2d(sfmt)) return false;
    if (dfmt == sfmt) return true;
    auto rgba8 = [](PipeFmt f) {
        const P::FmtInfo& fi = P::fmt_info(f);
        return fi.comps == 4 && fi.bytes == 4 && fi.kind == P::kUnorm && !fi.compressed;
    };
    return rgba8(df) && rgba8(sf) && !nv::g80::noconv_2d(dfmt) && !nv::g80::noconv_2d(sfmt);
}

// Zeta memory drawn as a colour target and back: the GPU finishes the draws in the other mode first (Mesa nv50_blit_3d)
bool zs_serialize(Device& d) {
    batch_flush(d);
    Pb pb(d, 2);
    if (!pb.ok()) return no(d, "push buffer");
    pb.mthd(k3d, mSerialize, 0);
    return true;
}

bool zs_convert(FbDev* self, const P::Surface& dst, const P::Rect& area, const P::Surface& src, const float c0[4],
                uint8_t cmask);

// Draws the source as a texture into area of the destination (Mesa nv50_blit_3d): unnormalized coordinates
// c0.xy * pixel centre + c0.zw, mirrored by negative scales; depth texels as their colour view, cmask per channel.
// Multisampled depth destinations take the value in every sample, drawn in place (rt_view).
bool blit_draw(FbDev* self, const P::Surface& dst, const P::Rect& area, const P::Surface& src, const float c0[4],
               abi::PipeFilter filter, uint8_t cmask) {
    Device& d = dev(self);
    P::Surface dv = dst, sv = src;
    const bool zs = P::fmt_info(dst.fmt).kind == P::kDepth || P::fmt_info(src.fmt).kind == P::kDepth;
    const bool zms = zs && dst.samples > 1;
    if (zs) {
        if (dst.fmt != src.fmt || src.samples > 1 || (sv.fmt = zs_view(dst.fmt)) == PipeFmt::kNone ||
            filter != abi::PipeFilter::kNearest)
            return no(d, "blit formats dst<<8|src", ev(dst.fmt) << 8 | ev(src.fmt));
        // zeta storage is sampled in its depth format
        if (placed(src) || placed(dst)) return zs_convert(self, dst, area, src, c0, cmask);
        if (!zms) dv.fmt = sv.fmt;
        // the newest texels may be in zeta or colour copies; the result lands in the pitch surfaces
        resolve(d, d.scanout_vram + src.mem.vram, src.mem.size);
        if (!zms) resolve(d, d.scanout_vram + dst.mem.vram, dst.mem.size);
        else if (!zs_serialize(d)) return false;
    }
    const P::FmtInfo &df = P::fmt_info(rt_view(dv.fmt)), &sf = P::fmt_info(sv.fmt);
    // sRGB sources decode in the TIC and sRGB targets encode, so filtering is linear (sw_pipe_blit_region)
    // a driver-layout slice is laid out as a single-level texture of its size
    const BlSlice so = !placed(src) ? BlSlice{} : native_slice(d, src);
    if (placed(src) && (!so.va || src.samples > 1)) return no(d, "blit source in a driver layout");
    if (df.kind == P::kDepth || sf.kind == P::kDepth || P::fmt_is_integer(dv.fmt) != P::fmt_is_integer(sv.fmt))
        return no(d, "blit formats dst<<8|src", ev(dst.fmt) << 8 | ev(src.fmt));
    Prog *vp = blit_vp(d), *fp = blit_fp(d);
    if (!vp || !fp) return no(d, "blit programs");
    P::State st;
    st.ncolor = 1, st.color[0] = dv;
    st.blend[0].color_mask = cmask;
    st.vp = {static_cast<float>(area.x), static_cast<float>(area.y), static_cast<float>(area.w), static_cast<float>(area.h), 0, 1};
    st.scissor_en = true, st.scissor = area;
    st.vs = reinterpret_cast<P::Shader*>(vp), st.fs = reinterpret_cast<P::Shader*>(fp);
    P::TexBinding& tb = st.tex[1][0];
    tb.tex.mem = sv.mem, tb.tex.fmt = sv.fmt, tb.tex.width = sv.width, tb.tex.height = sv.height, tb.tex.pitch = sv.pitch;
    if (placed(src)) {
        tb.tex.mem = {sv.mem.vram + so.off, sv.mem.size - so.off}, tb.tex.target = abi::PipeTexTarget::kRect, tb.tex.driver_layout = true;
        tb.tex.tiling = src.tiling, tb.tex.pitch = 0;
    }
    tb.samp.wrap[0] = tb.samp.wrap[1] = tb.samp.wrap[2] = abi::PipeWrap::kClampToEdge;
    tb.samp.min = tb.samp.mag = filter, tb.samp.mip = abi::PipeMipFilter::kNone, tb.samp.unnormalized = true;
    st.cb[1][0].cpu = reinterpret_cast<const uint8_t*>(c0), st.cb[1][0].bytes = 16;
    P::Draw draw;
    draw.count = 3;
    if (!pipe_draw(self, st, draw)) return false;
    if (zms) return zs_serialize(d);
    if (zs) resolve_colour(d, d.scanout_vram + dst.mem.vram, dst.mem.size);
    return true;
}

// Format conversions the 2D engine lacks, and copies within a depth format, draw (blit_draw).
bool blit_3d(FbDev* self, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
             abi::PipeFilter filter, bool mirror_x, bool mirror_y, uint8_t cmask = 0xf) {
    const float kx = static_cast<float>(sr.w) / static_cast<float>(dr.w), ky = static_cast<float>(sr.h) / static_cast<float>(dr.h);
    const float c0[4] = {mirror_x ? -kx : kx, mirror_y ? -ky : ky,
                         mirror_x ? static_cast<float>(sr.x + sr.w) + static_cast<float>(dr.x) * kx : static_cast<float>(sr.x) - static_cast<float>(dr.x) * kx,
                         mirror_y ? static_cast<float>(sr.y + sr.h) + static_cast<float>(dr.y) * ky : static_cast<float>(sr.y) - static_cast<float>(dr.y) * ky};
    const bool near = filter == abi::PipeFilter::kNearest; // edge ties on the upper texel, as pipe_blit_region
    const float biased[4] = {c0[0], c0[1], c0[2] + (near ? 0.25f / static_cast<float>(dr.w) : 0.0f),
                             c0[3] + (near ? 0.25f / static_cast<float>(dr.h) : 0.0f)};
    return blit_draw(self, dst, dr, src, biased, filter, cmask);
}

// Destination span of one axis of a region blit: the edge pair clipped to [lo, lo + n) and the surface, then to the
// pixels whose source position (centre mapped as sw_pipe_blit_region does) falls inside the source.
bool region_span(int32_t d0, int32_t d1, int32_t s0, int32_t s1, uint32_t lo, uint32_t n, uint32_t dim, uint32_t sdim,
                 uint32_t& p0, uint32_t& p1, float& scale, float& off) {
    int64_t x0 = d0 < d1 ? d0 : d1, x1 = d0 < d1 ? d1 : d0;
    if (x0 < lo) x0 = lo;
    if (x1 > int64_t{lo} + n) x1 = int64_t{lo} + n;
    if (x1 > dim) x1 = dim;
    if (x0 < 0) x0 = 0;
    const double k = double(int64_t{s1} - s0) / double(int64_t{d1} - d0);
    auto in = [&](int64_t p) {
        const double s = s0 + (double(p) + 0.5 - d0) * k;
        return s >= 0.0 && s < double(sdim);
    };
    while (x0 < x1 && !in(x0)) ++x0;
    while (x1 > x0 && !in(x1 - 1)) --x1;
    p0 = static_cast<uint32_t>(x0), p1 = static_cast<uint32_t>(x1);
    scale = static_cast<float>(k), off = static_cast<float>(s0 - d0 * k);
    return x0 < x1;
}

bool ms_blit_region(FbDev* self, const P::Surface& dst, const P::Surface& src, const P::Blit& b);

// Depth blits between depth formats (Mesa nv50_blit_3d ZS modes): the source sampled as depth (and stencil through a
// kSwzStencil view), packed by zs_fp into the colour view of the destination; nearest c0 mapping as blit_draw.
// Destinations in a driver layout or multisampled are drawn in place in their zeta storage type (rt_view).
bool zs_convert(FbDev* self, const P::Surface& dst, const P::Rect& area, const P::Surface& src, const float c0[4],
                uint8_t cmask) {
    Device& d = dev(self);
    P::Surface dv = dst;
    const bool stencil = P::fmt_has_stencil(dst.fmt) && P::fmt_has_stencil(src.fmt);
    const bool inplace = placed(dst) || dst.samples > 1;
    const BlSlice so = placed(src) ? native_slice(d, src) : BlSlice{};
    if (zs_view(dst.fmt) == PipeFmt::kNone || (placed(src) && !so.va) || src.samples > 1)
        return no(d, "depth conversion formats dst<<8|src", ev(dst.fmt) << 8 | ev(src.fmt));
    Prog *vp = blit_vp(d), *fp = zs_fp(d, dst.fmt, stencil);
    if (!vp || !fp) return no(d, "blit programs");
    resolve(d, d.scanout_vram + src.mem.vram, src.mem.size);
    if (!inplace) dv.fmt = zs_view(dst.fmt), resolve(d, d.scanout_vram + dst.mem.vram, dst.mem.size);
    else if (!zs_serialize(d)) return false;
    P::State st;
    st.ncolor = 1, st.color[0] = dv;
    st.blend[0].color_mask = cmask;
    st.vp = {static_cast<float>(area.x), static_cast<float>(area.y), static_cast<float>(area.w), static_cast<float>(area.h), 0, 1};
    st.scissor_en = true, st.scissor = area;
    st.vs = reinterpret_cast<P::Shader*>(vp), st.fs = reinterpret_cast<P::Shader*>(fp);
    for (uint32_t u = 0; u < (stencil ? 2u : 1u); ++u) {
        P::TexBinding& tb = st.tex[1][u];
        tb.tex.mem = src.mem, tb.tex.fmt = src.fmt, tb.tex.width = src.width, tb.tex.height = src.height;
        tb.tex.pitch = src.pitch;
        if (placed(src)) // the slice as a single-level texture of its size (blit_draw)
            tb.tex.mem = {src.mem.vram + so.off, src.mem.size - so.off}, tb.tex.target = abi::PipeTexTarget::kRect,
            tb.tex.driver_layout = true, tb.tex.pitch = 0;
        if (u) tb.tex.swizzle[0] = nv::g80::kSwzStencil;
        tb.samp.wrap[0] = tb.samp.wrap[1] = tb.samp.wrap[2] = abi::PipeWrap::kClampToEdge;
        tb.samp.min = tb.samp.mag = abi::PipeFilter::kNearest;
        tb.samp.mip = abi::PipeMipFilter::kNone, tb.samp.unnormalized = true;
    }
    st.cb[1][0].cpu = reinterpret_cast<const uint8_t*>(c0), st.cb[1][0].bytes = 16;
    P::Draw draw;
    draw.count = 3;
    if (!pipe_draw(self, st, draw)) return false;
    if (inplace) return zs_serialize(d);
    resolve_colour(d, d.scanout_vram + dst.mem.vram, dst.mem.size);
    return true;
}

// Region blits the 2D engine path cannot do (gpu-srv driver_region_blit): single depth/stencil aspects and depth
// copies through colour views with channel masks, and clipped scaled colour blits, drawn with a scissor.
bool pipe_blit_region(FbDev* self, const P::Surface& dst, const P::Surface& src, const P::Blit& b) {
    const bool zs = b.mask & (abi::kPipeBlitDepth | abi::kPipeBlitStencil);
    if (dst.samples > 1 || src.samples > 1) return ms_blit_region(self, dst, src, b);
    uint8_t cmask = 0xf;
    if (zs) {
        // scaled linear depth blits filter depth values (sw_pipe_blit_region)
        // between depth formats the depth converts and the stencil copies (both formats need stencil for it)
        if (zs_view(dst.fmt) == PipeFmt::kNone || zs_view(src.fmt) == PipeFmt::kNone ||
            (dst.fmt != src.fmt && (b.mask & abi::kPipeBlitStencil) &&
             (!P::fmt_has_stencil(dst.fmt) || !P::fmt_has_stencil(src.fmt))) ||
            (b.filter == abi::PipeFilter::kLinear && !P::unscaled(b)))
            return false;
        if (dst.fmt == PipeFmt::kZ24UnormS8Uint) // depth in bytes 0-2, stencil in byte 3
            cmask = (b.mask & abi::kPipeBlitDepth ? 7 : 0) | (b.mask & abi::kPipeBlitStencil ? 8 : 0);
        else if (dst.fmt == PipeFmt::kZ32FloatS8X24Uint) // depth in word 0, stencil in word 1
            cmask = (b.mask & abi::kPipeBlitDepth ? 1 : 0) | (b.mask & abi::kPipeBlitStencil ? 2 : 0);
        else if (!(b.mask & abi::kPipeBlitDepth))
            return true;
    } else {
        // unscaled or unclipped blits go through pipe_blit and the 2D engine
        auto inside = [](int32_t a, int32_t z, uint32_t lo, uint32_t n, uint32_t dim) {
            const int32_t l = a < z ? a : z, h = a < z ? z : a;
            return l >= 0 && int64_t{l} >= lo && int64_t{h} <= int64_t{lo} + n && uint32_t(h) <= dim;
        };
        if (P::unscaled(b) || (inside(b.dst[0], b.dst[2], b.clip.x, b.clip.w, dst.width) &&
                               inside(b.dst[1], b.dst[3], b.clip.y, b.clip.h, dst.height) &&
                               inside(b.src[0], b.src[2], 0, src.width, src.width) &&
                               inside(b.src[1], b.src[3], 0, src.height, src.height)))
            return false;
    }
    if (b.dst[0] == b.dst[2] || b.dst[1] == b.dst[3] || b.src[0] == b.src[2] || b.src[1] == b.src[3]) return true;
    uint32_t x0, x1, y0, y1;
    float c0[4];
    if (!region_span(b.dst[0], b.dst[2], b.src[0], b.src[2], b.clip.x, b.clip.w, dst.width, src.width, x0, x1, c0[0], c0[2]) ||
        !region_span(b.dst[1], b.dst[3], b.src[1], b.src[3], b.clip.y, b.clip.h, dst.height, src.height, y0, y1, c0[1], c0[3]))
        return true;
    if (x1 - x0 > kMaxDim || y1 - y0 > kMaxDim) return false;
    const bool scaled = !P::unscaled(b);
    const abi::PipeFilter filter = zs || !scaled ? abi::PipeFilter::kNearest : b.filter;
    // GL source positions are multiples of 1 / (2 * extent): a quarter of that keeps edge ties on the upper texel
    // (floor) against float rounding, and moves no other sample across an edge
    if (filter == abi::PipeFilter::kNearest) {
        c0[2] += 0.25f / static_cast<float>(b.dst[2] > b.dst[0] ? b.dst[2] - b.dst[0] : b.dst[0] - b.dst[2]);
        c0[3] += 0.25f / static_cast<float>(b.dst[3] > b.dst[1] ? b.dst[3] - b.dst[1] : b.dst[1] - b.dst[3]);
    }
    if (zs && dst.fmt != src.fmt) return zs_convert(self, dst, {x0, y0, x1 - x0, y1 - y0}, src, c0, cmask);
    return blit_draw(self, dst, {x0, y0, x1 - x0, y1 - y0}, src, c0, filter, cmask);
}

// ---- blending of formats the hardware does not blend: beyond Mesa nv50, which leaves them unblended ----
// 16-bit normalized and 8-bit snorm targets render without blending (hw_blend). A blended draw renders into an
// RGBA32F shadow of each such target, copied in before and converted back after it: values clamp between draws.
// Only the viewport windows are copied, on the GPU. Hardware blending of these formats would make it unnecessary;
// RGBA16F storage would not, it cannot hold every 16-bit unorm value.

uint32_t shadow_mask(const P::State& st) {
    uint32_t m = 0;
    if (st.blend[0].logic) return 0;
    for (uint32_t i = 0; i < st.ncolor && i < P::kMaxTargets; ++i)
        if (blends(st, i) && !hw_blend(st.color[i].fmt)) m |= 1u << i;
    return m;
}

// RGBA32F pitch surface of target i's size, grown once the GPU is done with the old one
bool shadow_surface(Device& d, uint32_t i, const P::Surface& t, P::Surface& sh) {
    PipeCtx& c = ctx(d);
    const uint32_t pitch = (t.width * 16 + 63) & ~63u;
    const uint64_t bytes = uint64_t{pitch} * t.height;
    Mem& m = c.shadow[i];
    if (m.size < bytes) {
        if (m.size) {
            resolve(d, m.vram, m.size); // colour copies of the old shadow land before the memory goes
            wait_seq(d, c.shadow_use[i]);
            d.gpu_heap.release(m.vram, m.size);
        }
        m = d.alloc(d.gpu_heap, bytes, 0x100);
        if (m.size && m.vram < d.scanout_vram) d.gpu_heap.release(m.vram, m.size), m = {};
        if (!m.size) return false;
    }
    sh = {};
    sh.fmt = PipeFmt::kR32G32B32A32Float, sh.width = t.width, sh.height = t.height, sh.pitch = pitch;
    sh.mem = {m.vram - d.scanout_vram, bytes};
    return true;
}

bool shadow_copy(FbDev* self, const P::Surface& dst, const P::Rect& r, const P::Surface& src) {
    const float c0[4] = {1, 1, 0, 0};
    return blit_draw(self, dst, r, src, c0, abi::PipeFilter::kNearest, 0xf);
}

bool draw_shadowed(FbDev* self, const P::State& st, const P::Draw& dr, uint32_t mask) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    P::State& ss = c.shadow_st;
    ss = st;
    bool snorm_only = true, all_unorm = true;
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (st.color[i].valid()) all_unorm = all_unorm && P::fmt_info(st.color[i].fmt).kind == P::kUnorm;
    // Only the union of the viewport windows can change
    uint32_t x0 = 8192, y0 = 8192, x1 = 0, y1 = 0;
    for (uint32_t i = 0; i < st.views; ++i) {
        const P::Rect r = view_window(P::view(st, i), 8192, 8192);
        if (!r.w || !r.h) continue;
        x0 = r.x < x0 ? r.x : x0, y0 = r.y < y0 ? r.y : y0;
        x1 = r.x + r.w > x1 ? r.x + r.w : x1, y1 = r.y + r.h > y1 ? r.y + r.h : y1;
    }
    P::Rect win[P::kMaxTargets];
    for (uint32_t m = mask; m; m &= m - 1) {
        const auto i = static_cast<uint32_t>(__builtin_ctz(m));
        const P::Surface& t = st.color[i];
        P::Surface sh;
        if (t.samples > 1 || t.layers > 1 || (placed(t) && !native_slice_va(d, t)))
            return no(d, "blend shadow of a multisampled or layered target", i);
        if (!shadow_surface(d, i, t, sh)) return no(d, "blend shadow memory", i);
        const uint32_t w1 = x1 < t.width ? x1 : t.width, h1 = y1 < t.height ? y1 : t.height;
        win[i] = {x0, y0, w1 > x0 ? w1 - x0 : 0, h1 > y0 ? h1 - y0 : 0};
        if (win[i].w && win[i].h && !shadow_copy(self, sh, win[i], t)) return false;
        const P::FmtInfo& fi = P::fmt_info(t.fmt);
        ss.color[i] = sh;
        ss.blend[i].color_mask &= static_cast<uint8_t>((1u << fi.comps) - 1); // missing components stay 0, 0, 1
        snorm_only = snorm_only && fi.kind == P::kSnorm;
    }
    // fixed-point targets clamp the constant and the source colour before blending (GL 4.6 section 17.3.6.1):
    // FRAG_COLOR_CLAMP to [0, 1] for unorm targets only, else the program clamps per target
    const float lo = snorm_only ? -1.0f : 0.0f;
    for (float& v : ss.blend_color) v = v < lo ? lo : v > 1.0f ? 1.0f : v;
    if (all_unorm) {
        ss.rs.flags |= abi::kPipeRsClampFragColor;
    } else if (st.fs) {
        for (uint32_t m = mask; m; m &= m - 1) {
            const auto i = static_cast<uint32_t>(__builtin_ctz(m));
            c.fp_clamp |= (P::fmt_info(st.color[i].fmt).kind == P::kSnorm ? 0x100u : 1u) << i;
        }
    }
    const bool drawn = pipe_draw(self, ss, dr);
    c.fp_clamp = 0;
    if (!drawn) return false;
    for (uint32_t m = mask; m; m &= m - 1) {
        const auto i = static_cast<uint32_t>(__builtin_ctz(m));
        if (win[i].w && win[i].h && !shadow_copy(self, st.color[i], win[i], ss.color[i])) return false;
        c.shadow_use[i] = next_seq(d);
    }
    return true;
}

// Resolve (Mesa nv50_blit_3d with a multisampled source): the samples are a rectangle (w << sx) x (h << sy), so the
// bilinear filter at the corner shared by the 2 or 4 samples of a pixel averages them. Integer formats and
// multisampled destinations take sample 0 (as Mesa without per-sample shading).
bool ms_resolve(FbDev* self, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
                bool mirror_x, bool mirror_y) {
    Device& d = dev(self);
    const P::FmtInfo &df = P::fmt_info(dst.fmt), &sf = P::fmt_info(src.fmt);
    const bool integer = P::fmt_is_integer(src.fmt), nearest = integer || dst.samples > 1;
    MsShape ms;
    if (!ms_shape(src.samples, ms) || ms.sx > 1 || ms.sy > 1 || df.kind == P::kDepth || sf.kind == P::kDepth ||
        integer != P::fmt_is_integer(dst.fmt) || ms_vram(d, src) == ~0ull)
        return no(d, "resolve formats dst<<8|src", ev(dst.fmt) << 8 | ev(src.fmt));
    Prog *vp = blit_vp(d), *fp = blit_fp(d);
    if (!vp || !fp) return no(d, "blit programs");
    P::State st;
    st.ncolor = 1, st.color[0] = dst;
    st.vp = {static_cast<float>(dr.x), static_cast<float>(dr.y), static_cast<float>(dr.w), static_cast<float>(dr.h), 0, 1};
    st.scissor_en = true, st.scissor = dr;
    st.vs = reinterpret_cast<P::Shader*>(vp), st.fs = reinterpret_cast<P::Shader*>(fp);
    P::TexBinding& tb = st.tex[1][0];
    tb.tex.mem = src.mem, tb.tex.fmt = src.fmt, tb.tex.target = abi::PipeTexTarget::kRect;
    tb.tex.width = src.width, tb.tex.height = src.height, tb.tex.depth = src.depth, tb.tex.samples = src.samples;
    tb.tex.first_layer = src.layer, tb.tex.driver_layout = true;
    tb.samp.wrap[0] = tb.samp.wrap[1] = tb.samp.wrap[2] = abi::PipeWrap::kClampToEdge;
    tb.samp.min = tb.samp.mag = nearest ? abi::PipeFilter::kNearest : abi::PipeFilter::kLinear;
    tb.samp.mip = abi::PipeMipFilter::kNone, tb.samp.unnormalized = true;
    // sample space = (source pixel centre) << s; nearest sampling moves half a sample back onto sample 0
    const float kx = static_cast<float>(1u << ms.sx), ky = static_cast<float>(1u << ms.sy);
    const float ax = nearest ? 0.5f : 0.0f, ay = nearest && ms.sy ? 0.5f : 0.0f;
    const float fx = static_cast<float>(dr.x), fy = static_cast<float>(dr.y);
    const float c0[4] = {mirror_x ? -kx : kx, mirror_y ? -ky : ky,
                         (mirror_x ? static_cast<float>(sr.x + sr.w) + fx : static_cast<float>(sr.x) - fx) * kx - ax,
                         (mirror_y ? static_cast<float>(sr.y + sr.h) + fy : static_cast<float>(sr.y) - fy) * ky - ay};
    st.cb[1][0].cpu = reinterpret_cast<const uint8_t*>(c0), st.cb[1][0].bytes = sizeof(c0);
    P::Draw draw;
    draw.count = 3;
    return pipe_draw(self, st, draw);
}

// Depth resolve to sample 0 (aspects in cmask of the colour view, as pipe_blit_region): the samples are read in their
// zeta format and packed by zs_fp into the colour view of the depth destination, drawn in place in a driver layout.
// Multisampled destinations of the same sample count take one draw per sample, limited to it by the sample mask and
// drawn in place (rt_view).
bool zs_resolve(FbDev* self, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
                bool mirror_x, bool mirror_y, uint8_t cmask) {
    Device& d = dev(self);
    MsShape ms;
    P::Surface dv = dst;
    const bool zms = dst.samples > 1, inplace = zms || placed(dst);
    if (dst.fmt != src.fmt || (zms ? dst.samples != src.samples || ms_vram(d, dst) == ~0ull : placed(dst) && !native_slice_va(d, dst)) ||
        zs_view(dst.fmt) == PipeFmt::kNone || !ms_shape(src.samples, ms) || ms.sx > 1 || ms.sy > 1 ||
        ms_vram(d, src) == ~0ull)
        return no(d, "depth resolve formats dst<<8|src", ev(dst.fmt) << 8 | ev(src.fmt));
    Prog *vp = blit_vp(d), *fp = zs_fp(d, src.fmt, P::fmt_has_stencil(src.fmt));
    if (!vp || !fp) return no(d, "blit programs");
    if (!inplace) dv.fmt = zs_view(dst.fmt), resolve(d, d.scanout_vram + dst.mem.vram, dst.mem.size);
    else if (!zs_serialize(d)) return false;
    P::State st;
    st.ncolor = 1, st.color[0] = dv;
    st.blend[0].color_mask = cmask;
    st.vp = {static_cast<float>(dr.x), static_cast<float>(dr.y), static_cast<float>(dr.w), static_cast<float>(dr.h), 0, 1};
    st.scissor_en = true, st.scissor = dr;
    st.vs = reinterpret_cast<P::Shader*>(vp), st.fs = reinterpret_cast<P::Shader*>(fp);
    if (zms) st.rs.flags |= abi::kPipeRsMultisample;
    for (uint32_t u = 0; u < (P::fmt_has_stencil(src.fmt) ? 2u : 1u); ++u) {
        P::TexBinding& tb = st.tex[1][u];
        tb.tex.mem = src.mem, tb.tex.fmt = src.fmt, tb.tex.target = abi::PipeTexTarget::kRect;
        tb.tex.width = src.width, tb.tex.height = src.height, tb.tex.depth = src.depth, tb.tex.samples = src.samples;
        tb.tex.first_layer = src.layer, tb.tex.driver_layout = true;
        if (u) tb.tex.swizzle[0] = nv::g80::kSwzStencil;
        tb.samp.wrap[0] = tb.samp.wrap[1] = tb.samp.wrap[2] = abi::PipeWrap::kClampToEdge;
        tb.samp.min = tb.samp.mag = abi::PipeFilter::kNearest;
        tb.samp.mip = abi::PipeMipFilter::kNone, tb.samp.unnormalized = true;
    }
    // sample i of the source pixel at its centre in the sample rectangle (ms_shape), from the destination pixel centre
    const float kx = static_cast<float>(1u << ms.sx), ky = static_cast<float>(1u << ms.sy);
    const float fx = static_cast<float>(dr.x), fy = static_cast<float>(dr.y);
    const float bx = (mirror_x ? static_cast<float>(sr.x + sr.w) + fx : static_cast<float>(sr.x) - fx) * kx - 0.5f * kx + 0.5f;
    const float by = (mirror_y ? static_cast<float>(sr.y + sr.h) + fy : static_cast<float>(sr.y) - fy) * ky - 0.5f * ky + 0.5f;
    const uint32_t n = zms ? dst.samples : 1;
    for (uint32_t i = 0; i < n; ++i) {
        const float c0[4] = {mirror_x ? -kx : kx, mirror_y ? -ky : ky, bx + static_cast<float>(i & ((1u << ms.sx) - 1)),
                             by + static_cast<float>(i >> ms.sx)};
        st.ms.mask = zms ? 1u << i : ~0u;
        st.cb[1][0].cpu = reinterpret_cast<const uint8_t*>(c0), st.cb[1][0].bytes = sizeof(c0);
        P::Draw draw;
        draw.count = 3;
        if (!pipe_draw(self, st, draw)) return false;
    }
    if (inplace) return zs_serialize(d);
    resolve_colour(d, d.scanout_vram + dst.mem.vram, dst.mem.size);
    return true;
}

// One axis of an unscaled region blit clipped to [lo, hi) of the destination: start of the destination and source
// spans, their length, and whether the source runs backwards.
bool ms_span(int32_t d0, int32_t d1, int32_t s0, int32_t s1, int64_t lo, int64_t hi, uint32_t src_size, uint32_t& dst,
             uint32_t& src, uint32_t& n, bool& mirror) {
    const int64_t dl = d0 < d1 ? d0 : d1, dh = d0 < d1 ? d1 : d0, sl = s0 < s1 ? s0 : s1, sh = s0 < s1 ? s1 : s0;
    if (dh - dl != sh - sl) return false;
    mirror = (d0 > d1) != (s0 > s1);
    const int64_t a = dl > lo ? dl : lo, b = dh < hi ? dh : hi;
    if (a >= b) return n = 0, true;
    const int64_t first = mirror ? sl + (dh - b) : sl + (a - dl);
    if (first < 0 || first + (b - a) > src_size) return false;
    dst = static_cast<uint32_t>(a), src = static_cast<uint32_t>(first), n = static_cast<uint32_t>(b - a);
    return true;
}

// Multisampled depth copies within one format: M2MF moves the sample rectangle out to the linear staging buffer and
// back (Mesa nv50_resource_copy_region; the 2D engine traps in ZF32_X24S8 pages)
bool ms_zs_copy(Device& d, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
                const MsShape& ms) {
    PipeCtx& c = ctx(d);
    const uint32_t bpp = P::fmt_info(src.fmt).bytes, line = (dr.w << ms.sx) * bpp, lines = dr.h << ms.sy;
    const uint32_t pitch = (line + 63) & ~63u;
    const uint64_t dva = ms_va(d, dst), sva = ms_va(d, src);
    if (!dva || !sva) return no(d, "multisampled view");
    batch_flush(d);
    if (!stage_reserve(d, c, uint64_t{pitch} * lines)) return no(d, "blit staging memory");
    const uint64_t stage_va = kVmBase + c.stage.vram;
    auto wb = [&](const P::Surface& s) { return (((s.width << ms.sx) * bpp) + 63) & ~63u; };
    auto hb = [&](const P::Surface& s) { return ((s.height << ms.sy) + 3) & ~3u; };
    Pb pb(d, 4 + 2 * m2mf_tiled_words(lines));
    if (!pb.ok()) return no(d, "push buffer");
    pb.mthd(k3d, mSerialize, 0);
    m2mf_tiled(pb, sva, wb(src), hb(src), (sr.x << ms.sx) * bpp, sr.y << ms.sy, stage_va, pitch, line, lines, true);
    m2mf_tiled(pb, dva, wb(dst), hb(dst), (dr.x << ms.sx) * bpp, dr.y << ms.sy, stage_va, pitch, line, lines, false);
    pb.mthd(k3d, mSerialize, 0);
    c.stage_use = next_seq(d);
    busy_add(d, ms_vram(d, src), ms_layer_bytes(src.fmt, src.width, src.height, ms), false);
    busy_add(d, ms_vram(d, dst), ms_layer_bytes(dst.fmt, dst.width, dst.height, ms), true);
    c.mem_dirty = true;
    return true;
}

// Multisampled to multisampled copy of one sample count and texel size: the 2D engine copies the sample rectangles
// (Mesa nv50_resource_copy_region shifts the coordinates by ms_x / ms_y). Conversions and mirrors draw.
bool ms_copy(FbDev* self, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr, bool mx,
             bool my) {
    Device& d = dev(self);
    MsShape ms;
    const P::FmtInfo &df = P::fmt_info(dst.fmt), &sf = P::fmt_info(src.fmt);
    const uint32_t fmt = sf.bytes <= 8 ? raw_2d_fmt(sf.bytes) : 0;
    const uint64_t dv = ms_vram(d, dst), sv = ms_vram(d, src);
    const bool zs = df.kind == P::kDepth || sf.kind == P::kDepth;
    if (dst.samples != src.samples || !ms_shape(src.samples, ms) || dv == ~0ull || sv == ~0ull ||
        (zs && (dst.fmt != src.fmt || mx || my)))
        return no(d, "multisampled to multisampled blit dst<<8|src", ev(dst.fmt) << 8 | ev(src.fmt));
    if (zs) return ms_zs_copy(d, dst, dr, src, sr, ms);
    if (dst.fmt != src.fmt || !fmt || mx || my) return ms_resolve(self, dst, dr, src, sr, mx, my);
    const uint64_t dva = ms_va(d, dst), sva = ms_va(d, src);
    if (!dva || !sva) return no(d, "multisampled view");
    batch_flush(d);
    const Surf2d ds{dva, 0, dst.width << ms.sx, dst.height << ms.sy, true, fmt};
    const Surf2d ss{sva, 0, src.width << ms.sx, src.height << ms.sy, true, fmt};
    Pb pb(d, kCopyWords);
    if (!pb.ok()) return no(d, "push buffer");
    copy_rect(pb, ds, ss, dr.x << ms.sx, dr.y << ms.sy, sr.x << ms.sx, sr.y << ms.sy, dr.w << ms.sx, dr.h << ms.sy);
    busy_add(d, sv, ms_layer_bytes(src.fmt, src.width, src.height, ms), false);
    busy_add(d, dv, ms_layer_bytes(dst.fmt, dst.width, dst.height, ms), true);
    ctx(d).mem_dirty = true;
    return true;
}

// Region blits with multisampled surfaces: resolves, copies between multisampled surfaces and single-sampled sources
// drawn into every sample (depth into its zeta storage type in place, rt_view)
bool ms_blit_region(FbDev* self, const P::Surface& dst, const P::Surface& src, const P::Blit& b) {
    Device& d = dev(self);
    const bool zs = b.mask != abi::kPipeBlitColor;
    // whole depth texels copy, single aspects resolve through channel masks of the colour view
    uint8_t cmask = 0xf;
    if (zs && dst.fmt == PipeFmt::kZ24UnormS8Uint)
        cmask = (b.mask & abi::kPipeBlitDepth ? 7 : 0) | (b.mask & abi::kPipeBlitStencil ? 8 : 0);
    else if (zs && dst.fmt == PipeFmt::kZ32FloatS8X24Uint)
        cmask = (b.mask & abi::kPipeBlitDepth ? 1 : 0) | (b.mask & abi::kPipeBlitStencil ? 2 : 0);
    else if (zs && !(b.mask & abi::kPipeBlitDepth))
        return true;
    P::Rect dr, sr;
    bool mx, my;
    const int64_t cx1 = int64_t{b.clip.x} + b.clip.w < dst.width ? int64_t{b.clip.x} + b.clip.w : dst.width;
    const int64_t cy1 = int64_t{b.clip.y} + b.clip.h < dst.height ? int64_t{b.clip.y} + b.clip.h : dst.height;
    if (!ms_span(b.dst[0], b.dst[2], b.src[0], b.src[2], b.clip.x, cx1, src.width, dr.x, sr.x, dr.w, mx) ||
        !ms_span(b.dst[1], b.dst[3], b.src[1], b.src[3], b.clip.y, cy1, src.height, dr.y, sr.y, dr.h, my))
        return no(d, "multisampled blit rectangles");
    if (!dr.w || !dr.h) return true;
    sr.w = dr.w, sr.h = dr.h;
    // whole unmirrored texels between samples copy (M2MF), aspects and mirrors draw per sample
    if (zs && src.samples > 1 && (dst.samples < 2 || cmask != 0xf || mx || my))
        return zs_resolve(self, dst, dr, src, sr, mx, my, cmask);
    if (dst.samples > 1 && src.samples > 1) return ms_copy(self, dst, dr, src, sr, mx, my);
    if (zs) return blit_3d(self, dst, dr, src, sr, abi::PipeFilter::kNearest, mx, my, cmask);
    if (src.samples > 1) return ms_resolve(self, dst, dr, src, sr, mx, my);
    return blit_3d(self, dst, dr, src, sr, abi::PipeFilter::kNearest, mx, my);
}

bool pipe_blit(FbDev* self, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
               abi::PipeFilter filter, bool mirror_x, bool mirror_y) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    uint32_t dfmt, sfmt;
    if (!dr.w || !dr.h || !sr.w || !sr.h) return true;
    if (dr.w > kMaxDim || dr.h > kMaxDim) return no(d, "blit size");
    const uint32_t sb = P::fmt_info(src.fmt).bytes, db = P::fmt_info(dst.fmt).bytes;
    // Equal formats copy raw: texels of 8 bytes as two 4-byte texels, 16-byte texels between pitch surfaces as four
    // (mip_chain), to or from the BLOCKLINEAR_128 window of a native 3D slice as RGBA32_FLOAT; scaled or mirrored
    // ones draw (blit_3d)
    const bool plain = dr.w == sr.w && dr.h == sr.h && !mirror_x && !mirror_y;
    const bool raw = (plain || (filter == abi::PipeFilter::kNearest && sb <= 4)) && sb <= 8;
    const uint32_t k = sb == 16 && !placed(src) && !placed(dst) ? 4u : raw && sb == 8 && src.fmt == dst.fmt ? 2u : 1u;
    // sRGB texels copy raw as their linear format unless they are filtered (decoded first, as sw_pipe_blit_region)
    PipeFmt cf = dst.fmt;
    if (dst.fmt == src.fmt && P::fmt_info(cf).srgb &&
        (filter == abi::PipeFilter::kNearest || (dr.w == sr.w && dr.h == sr.h)))
        cf = cf == PipeFmt::kB8G8R8A8Srgb ? PipeFmt::kB8G8R8A8Unorm : cf == PipeFmt::kR8G8B8A8Srgb ? PipeFmt::kR8G8B8A8Unorm : cf;
    // depth in a driver layout as well: its zeta storage types take no 2D copies (zeta_m2mf), others draw (blit_3d)
    if ((sb == 16 || zeta_fmt(dst.fmt) != kZetaFmtNone) && plain && dst.fmt == src.fmt && (placed(src) || placed(dst))) {
        if (raw_copy_ok(d, dst, dr, src, sr)) return raw_copy(d, dst, dr, src, sr);
        // rows past the M2MF limit: RGBA32_FLOAT on the 2D engine for every 16-byte format, as Mesa nv50_2d_format
        if (sb == 16) cf = PipeFmt::kR32G32B32A32Float;
    }
    if (!blit_formats(cf, cf == dst.fmt ? src.fmt : cf, raw, dfmt, sfmt) ||
        (sb == 16 && (dr.w != sr.w || dr.h != sr.h || mirror_x || mirror_y || dr.w * k > kMaxDim)) ||
        (k == 2 && (!plain || dr.w * k > kMaxDim)))
        return blit_3d(self, dst, dr, src, sr, filter, mirror_x, mirror_y);
    if (k > 1) dfmt = sfmt = kFmtBgra8;
    batch_flush(d);
    const uint32_t spitch = (sr.w * sb + 63) & ~63u, dpitch = (dr.w * db + 63) & ~63u;
    const uint64_t soff = 0, doff = (uint64_t{spitch} * sr.h + 0xff) & ~uint64_t{0xff};
    Surf2d dv, sv;
    CSurf *dcs, *scs;
    const View svk = blit_view(d, src, sr, sfmt, sv, scs), dvk = blit_view(d, dst, dr, dfmt, dv, dcs);
    if (svk == View::kFail || dvk == View::kFail) return no(d, "blit surface view");
    if ((svk == View::kStaged || dvk == View::kStaged) && !stage_reserve(d, c, doff + uint64_t{dpitch} * dr.h))
        return no(d, "blit staging memory");
    if (k > 1 && ((sv.w *= k) > kMaxDim || (dv.w *= k) > kMaxDim)) return no(d, "blit size");
    const uint64_t dkey = d.scanout_vram + dst.mem.vram, skey = d.scanout_vram + src.mem.vram;
    const uint64_t stage_va = kVmBase + c.stage.vram;
    P::Rect s2 = sr, d2 = dr;
    if (svk == View::kStaged) sv = {stage_va + soff, spitch, sr.w * k, sr.h, false, sfmt}, s2.x = s2.y = 0;
    if (dvk == View::kStaged) dv = {stage_va + doff, dpitch, dr.w * k, dr.h, false, dfmt}, d2.x = d2.y = 0;
    s2.x *= k, s2.w *= k, d2.x *= k, d2.w *= k;
    // A pitch destination changes behind its clean copies and the padded and mip copies of textures
    if (!dcs && !placed(dst)) csurf_dirty(d, dkey + uint64_t{dr.y} * dst.pitch, uint64_t{dr.h} * dst.pitch);
    nv::g80::BlitSpan xs[2], ys[2];
    const bool scaled = dr.w != sr.w || dr.h != sr.h, near = filter == abi::PipeFilter::kNearest;
    const uint32_t nx = nv::g80::blit_axis(d2.x, d2.w, s2.x, s2.w, mirror_x, near, xs),
                   ny = nv::g80::blit_axis(d2.y, dr.h, s2.y, sr.h, mirror_y, near, ys);
    Pb pb(d, 2 * kSurf2dWords + 6 * 2 + 2 + 4 * 13 + m2mf_words(sr.h) + m2mf_words(dr.h));
    if (!pb.ok()) return no(d, "push buffer");
    pb.mthd(k3d, mSerialize, 0); // draws writing the source or reading the destination finish first
    if (svk == View::kStaged) {
        m2mf_rect(pb, stage_va + soff, spitch, kVmBase + skey + uint64_t{sr.y} * src.pitch + uint64_t{sr.x} * sb,
                  src.pitch, sr.w * sb, sr.h);
        pb.mthd(k3d, mSerialize, 0);
    }
    surf2d(pb, k2dDstFormat, dv);
    surf2d(pb, k2dDstFormat + 0x30, sv);
    pb.mthd(k2d, mSerialize, 0);
    pb.mthd(k2d, 0x088c, scaled && filter == abi::PipeFilter::kLinear ? 0x10 : 0); // BLIT_CONTROL, centre origin
    for (uint32_t j = 0; j < ny; ++j)
        for (uint32_t i = 0; i < nx; ++i) {
            const nv::g80::BlitSpan &x = xs[i], &y = ys[j];
            const auto lo = [](int64_t v) { return static_cast<uint32_t>(v); };
            const auto hi = [](int64_t v) { return static_cast<uint32_t>(static_cast<uint64_t>(v) >> 32); };
            pb.mthd(k2d, 0x08b0, x.d0, y.d0, x.n, y.n, lo(x.step), hi(x.step), lo(y.step), hi(y.step), lo(x.o), hi(x.o),
                    lo(y.o), hi(y.o));
        }
    pb.mthd(k2d, mSerialize, 0);
    if (dvk == View::kStaged) {
        pb.mthd(k3d, mSerialize, 0);
        m2mf_rect(pb, kVmBase + dkey + uint64_t{dr.y} * dst.pitch + uint64_t{dr.x} * db, dst.pitch, stage_va + doff,
                  dpitch, dr.w * db, dr.h);
    }
    pb.mthd(k3d, mSerialize, 0); // later draws see the result
    if (svk == View::kStaged || dvk == View::kStaged) c.stage_use = next_seq(d);
    if (scs) scs->last_use = next_seq(d);
    else busy_add(d, skey + uint64_t{sr.y} * src.pitch, uint64_t{sr.h} * src.pitch, false);
    if (dcs) dcs->last_use = next_seq(d);
    else busy_add(d, dkey + uint64_t{dr.y} * dst.pitch, uint64_t{dr.h} * dst.pitch, true);
    c.mem_dirty = true;
    return true;
}

// G80 limits as Mesa's nv50_screen reports them. State beyond what draw_ok accepts runs in
// software per draw, so the software feature set stays available.
void pipe_caps(FbDev* self, abi::PipeCaps& c) {
    const Device& d = dev(self);
    c.level = static_cast<uint32_t>(abi::PipeLevel::kSm4);
    c.features = abi::kPipeFeatVertexHw | abi::kPipeFeatFlowControl | abi::kPipeFeatVsTexture | abi::kPipeFeatInteger |
                 abi::kPipeFeatNpot | abi::kPipeFeatTex3d | abi::kPipeFeatTexCube | abi::kPipeFeatTexArray |
                 abi::kPipeFeatTexFloat | abi::kPipeFeatRtFloat | abi::kPipeFeatTexCompressed |
                 abi::kPipeFeatInstancing | abi::kPipeFeatIndepEnable | abi::kPipeFeatDepthClamp | abi::kPipeFeatShadow |
                 abi::kPipeFeatFmtWide | abi::kPipeFeatTexRgtc | abi::kPipeFeatDepthFloat | abi::kPipeFeatSrgb |
                 abi::kPipeFeatStreamOut | abi::kPipeFeatTexOffset | abi::kPipeFeatGeometry | abi::kPipeFeatTexMs |
                 abi::kPipeFeatCubeFaces | abi::kPipeFeatDualSrc;
    c.max_tex_size = c.max_cube_size = 8192, c.max_tex3d_size = 2048, c.max_layers = 512;
    c.max_fs_units = c.max_vs_units = kHwUnits, c.max_targets = P::kMaxTargets, c.max_attribs = P::kMaxAttribs;
    c.max_tex_bindings = kG80UnitBinds;
    // MULTISAMPLE_MODE from target_samples without surfaces (UNVERIFIED); 16 viewports selected by the GP;
    // cull distances through CLIP_DISTANCE_MODE (Mesa nv50 cull_distance)
    c.features2 |= abi::kPipeFeat2EmptySamples | abi::kPipeFeat2MultiViewport | abi::kPipeFeat2CullDistance;
    c.features2 |= abi::kPipeFeat2DepthBounds | abi::kPipeFeat2PipelineStats; // Mesa nv50: depth_bounds_test, PIPELINE_STATISTICS
    c.features2 |= abi::kPipeFeat2MirrorClamp; // TSC MIRROR_ONCE_CLAMP_TO_EDGE (make_tsc)
    c.features2 |= abi::kPipeFeat2FineDerivatives | abi::kPipeFeat2TargetReads;
    // r32f image exchange (images in compute only); no vote before G200 (envydis F_SM12) and no helper lane
    // source in G80 fragment programs (Mesa nv50 reads gl_HelperInvocation as false)
    c.features2 |= abi::kPipeFeat2FloatExchange;
    c.max_varyings = kVaryingSlots / 4, c.max_cbuf_vec4s = kCbUniformBytes / 16;
    c.sample_counts = 1 | 2 | 4;
    // Fixed G80 sample locations (Mesa nv50_context_get_sample_position); 4 samples match the standard ones
    static constexpr uint8_t kMs2[] = {0x44, 0xcc}, kMs4[] = {0x26, 0x6e, 0xa2, 0xea};
    __builtin_memcpy(c.sample_pos[0], kMs2, sizeof kMs2), __builtin_memcpy(c.sample_pos[1], kMs4, sizeof kMs4);
    // Mesa nv50: 1024 output vertices and components in all, 15 input and 16 output vec4s per vertex
    c.max_gs_vertices = S::kMaxGsVertices, c.max_gs_vec4s = kGpOutputComponents / 4;
    c.max_gs_inputs = 15, c.max_gs_outputs = 16;
    c.max_aniso = 16; // TSC MAX_ANISOTROPY up to 16 (make_tsc, Mesa nv50 PIPE_CAPF_MAX_TEXTURE_ANISOTROPY)
    c.max_xfb_components = 64; // STRMOUT_ADDRESS NUM_ATTRIBS (Mesa nv50 MAX_STREAM_OUTPUT_INTERLEAVED_COMPONENTS)
    c.max_vs_insts = c.max_fs_insts = c.max_temps = 0;     // registers spill to local memory
    c.max_point_size = fu(64.0f), c.max_line_width = fu(10.0f);
    c.point_size_gran = c.line_width_gran = fu(0.1f);
    c.samples_bits = 32; // per report; intervals sum in 64 bits
    c.max_texel_buffer = kTexelBufferMax;
    c.timer_bits = 64;
    // shared memory beyond s[] lives in VRAM (cg isel), so the conformant 16 KiB minimum holds
    if (d.accel->cp_ok) c.features |= abi::kPipeFeatCompute;
    c.max_cs_threads = 512, c.max_cs_size_x = 512, c.max_cs_size_y = 512, c.max_cs_size_z = 64;
    // storage buffers (dense from g[0]) and images share the kG80CsBufs g[] slots: any use within both limits fits
    c.max_cs_shared = 16384, c.max_cs_storage_bufs = 7, c.max_cs_images = kG80CsBufs - 7;
    static_assert(kG80CsBufs - 7 <= kG80MaxImages);
    // graphics stages read storage buffers through R32UI buffer TICs: their texel count limit, within g[] LIMIT too
    c.max_gfx_storage_bufs = kG80GfxSbufs;
    c.max_storage_range = kTexelBufferMax * 4;
}

// ---- occlusion and timer queries (Mesa nv50_query_hw.c) ----
// Occlusion interval: COUNTER_RESET at begin, a SAMPLECNT report (QUERY_GET 0x0100f002) at end, which the CPU
// sees complete once the slot's first word holds the sequence. gpu-srv keeps one interval open at a time.
// Timer interval: a long report {sequence, 0, 64-bit PTIMER nanoseconds} (QUERY_GET 0x00005002) at begin and at
// end, the result is their difference (PIPE_QUERY_TIME_ELAPSED). Timestamp: one such report at end, its time
// (PIPE_QUERY_TIMESTAMP); pipe_timestamp reads the same PTIMER clock (Mesa nouveau_screen get_timestamp).

// Primitive intervals: every draw while one is open gets a pair of long reports {u64 count, u64 time} around it
// (QUERY_GET 0x06805002 generated, 0x05805002 written into stream buffers, Mesa nv50_hw_query_begin), which have
// no sequence word: a fence completes them. Internal draws (blits, clear quads) stay outside the pairs.
struct HwQuery {
    gpu::Vec<QSlot> pend; // ended intervals whose reports are outstanding; timer, primitives: begin and end pairs
    QSlot open{};         // occlusion: the end report's slot; timer: the begin report's slot
    bool active = false;
    bool timer = false, stamp = false;
    int8_t prims = -1;    // counter: index into kQueryGetCounter
    bool cpu = false;     // counted by the driver: compute invocations, stages G80 does not have
    bool cs = false;      // kCsInvocations: dispatches add to total
    uint64_t total = 0;
};

// QUERY_GET of the counters by kCounterType: TYPE_COUNTER long reports (Mesa nv50_hw_query_begin, nv50_3d.xml.h)
constexpr uint32_t kQueryGetCounter[kCounters] = {
    0x06805002u, 0x05805002u, // GENERATED_PRIMITIVES, TRANSFORM_FEEDBACK (STRMOUT)
    0x00801002u, 0x01801002u, // VFETCH vertices, primitives
    0x02802002u,              // VP launches
    0x03806002u, 0x04806002u, // GP launches, primitives out
    0x07804002u, 0x08804002u, // RAST primitives before and after clipping
    0x0980a002u,              // FP pixels (Mesa's ps_invocations; whether it counts invocations exactly is unverified)
};

int counter_index(abi::PipeQueryType t) {
    for (uint32_t k = 0; k < kCounters; ++k)
        if (kCounterType[k] == t) return static_cast<int>(k);
    return -1;
}

constexpr uint32_t kQueryGetSamples = 0x0100f002u; // WRITE_UNK2 | UNIT_CROP | SAMPLECNT
constexpr uint32_t kQueryGetTime    = 0x00005002u; // long report with the timestamp

uint64_t report_time(Device& d, const QSlot& s) {
    volatile uint32_t* p = d.cpu32(s.vram);
    return abi::le32_to_cpu(p[2]) | uint64_t{abi::le32_to_cpu(p[3])} << 32;
}

bool query_get(Device& d, const QSlot& s, uint32_t get) {
    Pb pb(d, 5);
    if (!pb.ok()) return false;
    const uint64_t va = kVmBase + s.vram;
    pb.mthd(k3d, mQueryAddress, hi(va), lo(va), s.seq, get);
    return true;
}

// STRMOUT writes the time once the vertices before passed; SERIALIZE first waits for their pixels too
bool time_get(Device& d, const QSlot& s) {
    Pb pb(d, 9);
    if (!pb.ok()) return false;
    const uint64_t va = kVmBase + s.vram;
    pb.mthd(k2d, mSerialize, 0), pb.mthd(k3d, mSerialize, 0);
    pb.mthd(k3d, mQueryAddress, hi(va), lo(va), s.seq, kQueryGetTime);
    return true;
}

HwQuery* hwq(P::Query* q) { return reinterpret_cast<HwQuery*>(q); }

bool report_done(Device& d, const QSlot& s, uint32_t& count) {
    if (s.fence) return count = 0, fence_done(d, s.seq);
    volatile uint32_t* p = d.cpu32(s.vram);
    if (abi::le32_to_cpu(p[0]) != s.seq) return false;
    count = abi::le32_to_cpu(p[1]);
    return true;
}

uint64_t report_count(Device& d, const QSlot& s) {
    volatile uint32_t* p = d.cpu32(s.vram);
    return abi::le32_to_cpu(p[0]) | uint64_t{abi::le32_to_cpu(p[1])} << 32;
}

bool slot_alloc(Device& d, PipeCtx& c, QSlot& s) {
    uint32_t n;
    for (size_t i = 0; i < c.qorphans.size();) {
        if (!report_done(d, c.qorphans[i], n)) {
            ++i;
            continue;
        }
        if (!c.qfree.push(c.qorphans[i].vram)) return false;
        c.qorphans[i] = c.qorphans.back();
        c.qorphans.pop();
    }
    if (c.qfree.empty()) {
        constexpr uint64_t kPage = 0x1000;
        const Mem m = d.alloc(d.cpu_heap, kPage, kPage);
        if (!m) return false;
        if (!c.qpages.push(m)) return d.cpu_heap.release(m.vram, m.size), false;
        for (uint64_t off = kPage; off; off -= 16)
            if (!c.qfree.push(m.vram + off - 16)) return false;
    }
    s.vram = c.qfree.back();
    c.qfree.pop();
    if (!++c.qseq) ++c.qseq;
    s.seq = c.qseq;
    *d.cpu32(s.vram) = abi::cpu_to_le32(~s.seq); // not complete until the report lands
    return true;
}

// Report e (0 before, 1 after the draw) of each open primitive interval; the pair joins it with the draw's fence
bool prims_report(Device& d, PipeCtx& c, const P::State& st, QSlot (&pq)[kCounters][2], uint32_t e) {
    for (uint32_t k = 0; k < kCounters; ++k) {
        HwQuery* h = c.prims[k];
        if (k < 2 ? !st.count_prims : !st.count_stats) continue;
        if (!h || (e && !pq[k][0].vram)) continue;
        if ((!e && !h->pend.reserve(h->pend.size() + 2)) || !slot_alloc(d, c, pq[k][e])) return no(d, "query report slot");
        if (!query_get(d, pq[k][e], kQueryGetCounter[k])) return no(d, "push buffer");
        if (!e) continue;
        pq[k][0].seq = pq[k][1].seq = next_seq(d), pq[k][0].fence = pq[k][1].fence = true;
        (void)h->pend.push(pq[k][0]), (void)h->pend.push(pq[k][1]); // reserved before the draw
    }
    return true;
}

P::Query* query_create(FbDev*, abi::PipeQueryType type, uint32_t stream) {
    if (stream) return nullptr;
    const int counter = counter_index(type);
    // a fence is a timestamp report after 2D and 3D serialize, its value unused
    const bool stamp = type == abi::PipeQueryType::kTimestamp || type == abi::PipeQueryType::kFence;
    // no tessellation stages: their counters stay 0
    const bool cpu = type == abi::PipeQueryType::kCsInvocations || type == abi::PipeQueryType::kTcsPatches ||
                     type == abi::PipeQueryType::kTesInvocations;
    if (type != abi::PipeQueryType::kSamplesPassed && type != abi::PipeQueryType::kTimeElapsed && counter < 0 && !stamp && !cpu)
        return nullptr;
    HwQuery* h = gpu::make<HwQuery>();
    if (h) h->timer = type == abi::PipeQueryType::kTimeElapsed, h->stamp = stamp, h->cpu = cpu;
    if (h && counter >= 0) h->prims = static_cast<int8_t>(counter);
    if (h) h->cs = type == abi::PipeQueryType::kCsInvocations;
    return reinterpret_cast<P::Query*>(h);
}

void query_destroy(FbDev* self, P::Query* q) {
    Device& d = dev(self);
    HwQuery* h = hwq(q);
    if (!h) return;
    if (!d.chan.lost && d.accel && d.accel->pipe) {
        PipeCtx& c = ctx(d);
        for (const QSlot& s : h->pend) (void)c.qorphans.push(s);
        if (h->prims >= 0 && c.prims[h->prims] == h) c.prims[h->prims] = nullptr;
        if (h->prims >= 0) h->active = false;
        if (h->cs && c.cs_query == h) c.cs_query = nullptr;
        if (h->cpu) h->active = false;
        if (h->active && h->timer) (void)c.qorphans.push(h->open);
        else if (h->active && !h->stamp) (void)c.qfree.push(h->open.vram); // no report was requested
    }
    gpu::destroy(h);
}

bool query_begin(FbDev* self, P::Query* q) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    HwQuery* h = hwq(q);
    if (h->cpu) {
        if (h->active || (h->cs && c.cs_query)) return no(d, "compute query open");
        if (h->cs) c.cs_query = h;
        h->active = true;
        return true;
    }
    if (h->prims >= 0) {
        if (h->active || c.prims[h->prims]) return no(d, "primitive query open");
        c.prims[h->prims] = h, h->active = true;
        return true;
    }
    if (h->stamp) {
        if (h->active || !h->pend.reserve(h->pend.size() + 1)) return no(d, "query report slot");
        h->active = true;
        return true;
    }
    if (h->active || !h->pend.reserve(h->pend.size() + 2) || !slot_alloc(d, c, h->open)) return no(d, "query report slot");
    batch_flush(d);
    if (h->timer) {
        if (!time_get(d, h->open)) return (void)c.qfree.push(h->open.vram), no(d, "push buffer");
        h->active = true;
        return true;
    }
    Pb pb(d, 2);
    if (!pb.ok()) return (void)c.qfree.push(h->open.vram), no(d, "push buffer");
    pb.mthd(k3d, mCounterReset, 1); // COUNTER_RESET_SAMPLECNT
    h->active = true;
    return true;
}

bool query_end(FbDev* self, P::Query* q) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    HwQuery* h = hwq(q);
    if (!h->active) return false;
    if (h->cpu) {
        if (h->cs) c.cs_query = nullptr;
        h->active = false;
        return true;
    }
    if (h->prims >= 0) {
        c.prims[h->prims] = nullptr, h->active = false;
        return true;
    }
    batch_flush(d);
    if (h->stamp) {
        QSlot at{};
        if (!slot_alloc(d, c, at)) return false;
        if (!time_get(d, at)) return (void)c.qfree.push(at.vram), false;
        h->active = false;
        for (const QSlot& o : h->pend) (void)c.qorphans.push(o); // only the last timestamp counts
        h->pend.clear(), (void)h->pend.push(at);                   // reserved at begin
        return true;
    }
    if (h->timer) {
        QSlot end{};
        if (!slot_alloc(d, c, end)) return false;
        if (!time_get(d, end)) return (void)c.qfree.push(end.vram), false;
        h->active = false;
        (void)h->pend.push(h->open), (void)h->pend.push(end); // reserved at begin
        return true;
    }
    Pb pb(d, 7);
    if (!pb.ok()) return false;
    const uint64_t va = kVmBase + h->open.vram;
    pb.mthd(k3d, mQueryAddress, hi(va), lo(va), h->open.seq, kQueryGetSamples);
    samplecnt(pb, c, false);
    h->active = false;
    (void)h->pend.push(h->open); // reserved at begin
    return true;
}

QueryState query_result(FbDev* self, P::Query* q, bool wait, uint64_t& value) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    HwQuery* h = hwq(q);
    if (h->cpu) return value = h->total, QueryState::kReady;
    auto collect = [&] {
        uint32_t n, m;
        const bool pairs = h->timer || h->prims >= 0;
        for (size_t i = 0; pairs && i + 1 < h->pend.size();) {
            if (!report_done(d, h->pend[i], n) || !report_done(d, h->pend[i + 1], m)) {
                i += 2;
                continue;
            }
            if (h->timer) h->total += report_time(d, h->pend[i + 1]) - report_time(d, h->pend[i]);
            else h->total += report_count(d, h->pend[i + 1]) - report_count(d, h->pend[i]);
            (void)c.qfree.push(h->pend[i].vram), (void)c.qfree.push(h->pend[i + 1].vram);
            // the last pair moves into the gap, keeping begin and end adjacent
            const size_t last = h->pend.size() - 2;
            h->pend[i] = h->pend[last], h->pend[i + 1] = h->pend[last + 1];
            h->pend.pop(), h->pend.pop();
        }
        for (size_t i = 0; !pairs && i < h->pend.size();) {
            if (!report_done(d, h->pend[i], n)) {
                ++i;
                continue;
            }
            if (h->stamp) h->total = report_time(d, h->pend[i]);
            else h->total += n;
            (void)c.qfree.push(h->pend[i].vram);
            h->pend[i] = h->pend.back();
            h->pend.pop();
        }
        return h->pend.empty();
    };
    if (!collect()) {
        if (d.chan.lost) return QueryState::kLost; // the reports will not come
        if (!wait && h->prims >= 0 && !h->pend.empty() && !fence_done(d, h->pend.back().seq) &&
            d.chan.seq < h->pend.back().seq)
            (void)fence_emit(d); // the reports' fence
        if (!wait) return push_kick(d), QueryState::kPending;
        if (!fence_wait(d, fence_emit(d))) return QueryState::kLost;
        if (!d.mmio.wait(2000 * kMsec, collect)) return d.fail("pipe: query report timeout"), QueryState::kLost;
    }
    value = h->total;
    return QueryState::kReady;
}

void shader_destroy(FbDev* self, P::Shader* sh) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    Prog* p = prog(sh);
    if (!p) return;
    for (Prog* v : p->img_variants) {
        code_free(d, *v);
        gpu::destroy(v);
    }
    for (const Prog::LineGs& g : p->line_gs) {
        if (c.last_gp == g.gs) c.valid = false, c.last_vp = c.last_fp = c.last_gp = nullptr;
        code_free(d, *g.gs);
        gpu::destroy(g.gs);
    }
    for (Prog* v : p->variants) {
        if (c.last_fp == v) c.valid = false, c.last_vp = c.last_fp = c.last_gp = nullptr;
        code_free(d, *v);
        gpu::destroy(v);
    }
    for (Prog* v : p->bcast) {
        if (!v) continue;
        if (c.last_fp == v) c.valid = false, c.last_vp = c.last_fp = c.last_gp = nullptr;
        code_free(d, *v);
        gpu::destroy(v);
    }
    // A new program may reuse the code range, so a pointer match must not skip START_ID.
    if (c.last_vp == p || c.last_fp == p || c.last_gp == p) c.valid = false, c.last_vp = c.last_fp = c.last_gp = nullptr;
    code_free(d, *p);
    gpu::destroy(p);
}

} // namespace

void pipe_cs_invocations(Device& d, uint64_t n) {
    if (d.accel && d.accel->pipe && ctx(d).cs_query) ctx(d).cs_query->total += n;
}

bool pipe_init(Device& d) {
    auto* c = gpu::make<PipeCtx>();
    if (!c) return d.fail("pipe: no memory");
    d.accel->pipe = c;
    return true;
}

uint64_t pipe_tex_size(FbDev* self, const P::Texture& t) {
    if (t.samples > 1)
        return ms_tex_ok(t.width, t.height, t.fmt, t.samples) && t.levels == 1 &&
                       (t.target == abi::PipeTexTarget::k2D || t.target == abi::PipeTexTarget::k2DArray)
                   ? ms_size_of(t)
                   : 0;
    return native_ok(dev(self), t) ? bl_size(bl_dims(t)) : 0;
}

// Depth BOs without a typed texture (windows, renderbuffers): one block-linear level in their zeta storage type
uint64_t pipe_zs_size(FbDev* self, PipeFmt fmt, uint32_t width, uint32_t height, uint32_t) {
    if (!dev(self).tiling || zeta_fmt(fmt) == kZetaFmtNone || !width || !height || width > 8192 || height > 8192) return 0;
    return bl_size({width, height, 1, 1, P::fmt_info(fmt).bytes, false});
}

// Block-linear slice of a driver-layout texture holding the region, false if it is outside
bool tex_slice(const Device& d, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
               uint32_t h, BlSlice& o) {
    const BlDims b = bl_dims(t);
    if (!native_fmt(t) || level >= t.levels || layer >= (b.d3 ? mip(t.depth, level) : t.depth) || !w || !h ||
        uint64_t{x} + w > mip(t.width, level) || uint64_t{y} + h > mip(t.height, level) || bl_size(b) > t.mem.size ||
        !in_fb(d, t.mem.vram, t.mem.size) || ((d.scanout_vram + t.mem.vram) & 0xff))
        return false;
    BlLevel lv;
    o.off = bl_offset(b, level, layer, lv), o.pitch = lv.pitch, o.rows = lv.rows, o.tile = lv.tile;
    o.va = bl_base(t.fmt) + d.scanout_vram + t.mem.vram + o.off;
    return true;
}

// Byte offset of (xb bytes, y) in a block-linear slice: GOBs of 64 bytes x 4 rows, stacked 1 << ty high per block
inline uint64_t bl_byte(uint32_t xb, uint32_t y, uint32_t pitch, uint32_t tile) {
    const uint32_t ty = tile >> 4 & 0xf, bh = 4u << ty;
    return (uint64_t{y / bh} * (pitch / 64) + xb / 64) * (256u << ty) + (y % bh) / 4 * 256 + (y % 4) * 64 + xb % 64;
}

// Small writes to a level nothing on the GPU still accesses: CPU stores in GOB order through BAR1 (as pipe_write)
bool tex_write_bar1(Device& d, const BlSlice& o, uint64_t vram, uint32_t xb, uint32_t y, uint32_t row, uint32_t h,
                    const uint8_t* src) {
    volatile uint8_t* base = d.bar1 + vram + o.off;
    for (uint32_t r = 0; r < h; ++r, src += row)
        for (uint32_t i = 0; i < row;) {
            const uint32_t x = xb + i, n = 64 - x % 64 < row - i ? 64 - x % 64 : row - i;
            volatile uint8_t* p = base + bl_byte(x, y + r, o.pitch, o.tile);
            uint32_t k = 0;
            for (; k + 4 <= n && !(x & 3); k += 4) {
                uint32_t w;
                __builtin_memcpy(&w, src + i + k, 4);
                *reinterpret_cast<volatile uint32_t*>(p + k) = w;
            }
            for (; k < n; ++k) p[k] = src[i + k];
            i += n;
        }
    ++d.stage.stats.tex_bar1;
    ctx(d).mem_dirty = true;
    return true;
}

// Rows staged in the streaming ring, then copied by the 2D engine into the block-linear slice (as mip_chain).
bool pipe_tex_write(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y,
                    uint32_t w, uint32_t h, const void* data) {
    Device& d = dev(self);
    Accel& a = *d.accel;
    // 8-byte texels as 4-byte texels of their bytes (mip_chain); 16-byte ones as RGBA32_FLOAT into the
    // BLOCKLINEAR_128 window, which takes only 16-byte formats (envytools g80-surface)
    const uint32_t bpp = P::fmt_info(t.fmt).bytes, cb = bpp > 4 && bpp < 16 ? 4u : bpp, k = bpp / cb, fmt = raw_2d_fmt(cb);
    BlSlice o;
    if (!tex_slice(d, t, level, layer, x, y, w, h, o)) return false;
    const Surf2d dst{o.va, 0, mip(t.width, level) * k, mip(t.height, level), true, fmt, o.tile};
    const uint32_t row = w * bpp, pitch = (row + 63) & ~63u;
    const auto* src = static_cast<const uint8_t*>(data);
    // depth goes on M2MF, the 2D engine traps in ZF32_X24S8 pages (zeta_m2mf)
    const bool zeta = zeta_fmt(t.fmt) != kZetaFmtNone;
    const uint64_t vram = d.scanout_vram + t.mem.vram;
    if (d.tex_bar1 && !zeta && uint64_t{row} * h < kBar1Max) {
        busy_prune(d, true);
        if (d.cpu_visible(vram, t.mem.size) && !busy_hit(d, vram, t.mem.size, false))
            return tex_write_bar1(d, o, vram, x * bpp, y, row, h, src);
    }
    auto rows_in = [&](uint64_t from, uint32_t done, uint32_t n) {
        Pb pb(d, zeta ? 4 + m2mf_tiled_words(n) : kCopyWords);
        if (!pb.ok()) return false;
        if (zeta) { // as raw_copy: draws reading the level finish first, later ones see the rows
            pb.mthd(k3d, mSerialize, 0);
            m2mf_tiled(pb, o.va, o.pitch, o.rows, x * bpp, y + done, from, pitch, row, n, false, o.tile);
            pb.mthd(k3d, mSerialize, 0);
        } else {
            copy_rect(pb, dst, {from, pitch, w * k, n, false, fmt}, x * k, y + done, 0, 0, w * k, n);
        }
        return true;
    };
    // Rows fill staging slots with wide stores; the 2D engine copies each slot into the block-linear level
    if (stage_map(d) && pitch <= Staging::kSlotBytes) {
        batch_flush(d);
        const uint32_t per = Staging::kSlotBytes / pitch;
        for (uint32_t done = 0; done < h;) {
            const uint32_t n = h - done < per ? h - done : per;
            uint32_t off;
            uint8_t* cpu;
            if (!stage_slot(d, off, cpu)) return false;
            for (uint32_t r = 0; r < n; ++r) __builtin_memcpy(cpu + r * pitch, src + uint64_t{done + r} * row, row);
            if (!rows_in(kVmSysBase + off, done, n)) return false;
            if (!stage_used(d, n * pitch)) return false;
            done += n;
        }
        ++d.stage.stats.tex;
        return true;
    }
    const uint32_t per = static_cast<uint32_t>(a.vtx.seg_bytes()) / pitch;
    if (!per) return false;
    batch_flush(d);
    for (uint32_t done = 0; done < h;) {
        const uint32_t n = h - done < per ? h - done : per;
        uint64_t stage;
        if (!a.vtx.alloc(d, uint64_t{pitch} * n, 256, stage)) return false;
        for (uint32_t r = 0; r < n; ++r) {
            volatile uint8_t* p = d.bar1 + stage + uint64_t{r} * pitch;
            const uint8_t* q = src + uint64_t{done + r} * row;
            uint32_t i = 0;
            for (; i + 4 <= row; i += 4) {
                uint32_t v;
                __builtin_memcpy(&v, q + i, 4);
                *reinterpret_cast<volatile uint32_t*>(p + i) = v;
            }
            for (; i < row; ++i) p[i] = q[i];
        }
        if (!rows_in(kVmBase + stage, done, n)) return false;
        a.vtx.used(d, stage, uint64_t{pitch} * n);
        done += n;
    }
    return true;
}

// Ordered after submitted work: the rows come back through the readback buffer as exact bytes
bool pipe_tex_read(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
                   uint32_t h, void* data) {
    Device& d = dev(self);
    const uint32_t bpp = P::fmt_info(t.fmt).bytes, cb = bpp > 4 && bpp < 16 ? 4u : bpp;
    BlSlice o;
    if (!tex_slice(d, t, level, layer, x, y, w, h, o)) return false;
    return stage_read_tiled(d, o.va, o.pitch, o.rows, o.tile, x * bpp, y, w * bpp, h, raw_2d_fmt(cb), cb,
                            static_cast<uint8_t*>(data));
}

// Region of a driver-layout level to or from rows in VRAM on M2MF, in order with the queued work. Single aspects of
// packed depth/stencil stay with gpu-srv (pipe_tex_read / pipe_tex_write).
bool pipe_tex_copy(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, const P::Rect& r, uint32_t aspect,
                   uint64_t vram_off, uint32_t pitch, bool to_mem) {
    Device& d = dev(self);
    PipeCtx& c = ctx(d);
    const uint32_t bpp = P::fmt_info(t.fmt).bytes, row = r.w * bpp;
    BlSlice o;
    if (aspect || !tex_slice(d, t, level, layer, r.x, r.y, r.w, r.h, o) || o.pitch > kM2mfTiledRow || pitch < row ||
        !in_fb(d, vram_off, uint64_t{pitch} * (r.h - 1) + row))
        return false;
    const uint64_t mem = d.scanout_vram + vram_off, bytes = uint64_t{pitch} * (r.h - 1) + row;
    batch_flush(d);
    resolve(d, mem, bytes);
    if (to_mem) csurf_dirty(d, mem, bytes);
    Pb pb(d, 4 + m2mf_tiled_words(r.h));
    if (!pb.ok()) return false;
    pb.mthd(k3d, mSerialize, 0); // draws writing the level or reading the rows finish first
    m2mf_tiled(pb, o.va, o.pitch, o.rows, r.x * bpp, r.y, kVmBase + mem, pitch, row, r.h, to_mem, o.tile);
    pb.mthd(k3d, mSerialize, 0); // later draws see the result
    busy_add(d, d.scanout_vram + t.mem.vram, t.mem.size, !to_mem);
    busy_add(d, mem, bytes, to_mem);
    c.mem_dirty = true;
    return true;
}

// ---- compute.cc ----

// The compute program for the bound image formats, compiled on first use; nullptr: software dispatch
const Prog* pipe_cp_variant(Device& d, Prog& base, const P::State& st) {
    if (!base.img_shell) return &base;
    G80ImgFmt key[32] = {};
    for (const S::Image& im : st.cs_ir->images)
        if (im.unit < 32 && im.unit < P::kMaxImages && st.img[im.unit].bound()) key[im.unit] = img_fmt(st.img[im.unit].tex.fmt);
    for (Prog* v : base.img_variants) {
        bool same = true;
        for (uint32_t u = 0; u < 32 && same; ++u) same = v->img_key[u] == key[u];
        if (same) return v->img_failed ? nullptr : v;
    }
    Prog* v = prog_create(d, *st.cs_ir, 1, key);
    if (!v) { // remembered: the next dispatch with these formats goes to software without compiling again
        v = gpu::make<Prog>();
        if (!v) return nullptr;
        v->stage = S::Stage::kCompute, v->img_failed = true;
    }
    for (uint32_t u = 0; u < 32; ++u) v->img_key[u] = key[u];
    if (!base.img_variants.push(v)) {
        code_free(d, *v);
        gpu::destroy(v);
        return nullptr;
    }
    return v->img_failed ? nullptr : v;
}

bool pipe_resident(Device& d, const Prog* p) { return resident(d, p); }
void pipe_busy(Device& d, uint64_t vram, uint64_t bytes, bool write) { busy_add(d, vram, bytes, write); }
void pipe_texels(Device& d, uint64_t vram, uint64_t bytes) {
    if (!d.accel->pipe) return;
    if (bytes) texel_write(d, vram, bytes);
    else ctx(d).texel_any = true;
}
void pipe_writes_wait(Device& d, uint64_t vram, uint64_t bytes) { writes_wait(d, vram, bytes); }

// The compute engine runs after earlier 2D and 3D work
void pipe_order(Device& d, Pb& pb) {
    PipeCtx& c = ctx(d);
    if (!c.busy2d && !c.busy3d) return;
    if (c.busy2d) pb.mthd(k2d, mSerialize, 0);
    if (c.busy3d) pb.mthd(k3d, mSerialize, 0);
    pb.mthd(kCp, mSerialize, 0);
    c.busy2d = c.busy3d = false;
}

// Compute sampler units (pipe stage 2): sampled copies back to their BOs, then the TIC/TSC pairs. May wait.
bool pipe_cp_textures(Device& d, const P::State& st, const Prog& pr, uint32_t* tic, uint32_t& mask, bool& written) {
    constexpr uint32_t s = kDrvCp;
    mask = 0, written = false;
    for (uint32_t u = 0; u < kG80UnitBinds; ++u) {
        if (!(pr.p.tex_mask >> u & 1)) continue;
        const P::Texture& t = st.tex[kPipeStage[s]][src_unit(pr, u)].tex;
        resolve(d, d.scanout_vram + t.mem.vram, t.mem.size);
    }
    for (uint32_t u = 0; u < kG80UnitBinds; ++u) {
        if (!(pr.p.tex_mask >> u & 1)) continue;
        uint32_t level, levels;
        bool copy;
        P::TexBinding g;
        const P::TexBinding& tb = unit_binding(st, pr, s, u, g);
        if (!tb.bound()) return no(d, "unbound texture unit", u);
        if (!tex_ok(d, tb, level, levels, copy, pr.p.level_mask >> u & 1) ||
            !tex_entry(d, s, g80_unit_tic(u), tb, level, copy ? levels : 0, written, tic[u]))
            return false;
        mask |= 1u << u;
    }
    return true;
}

// Compute program constant buffer bindings alias the 3D ones and its program the FP state (Mesa
// nv50_compute_invalidate_constbufs, NV50_NEW_3D_FRAGPROG): bind and emit them again.
void pipe_after_cp(Device& d, Pb& pb) {
    PipeCtx& c = ctx(d);
    c.cp_written = true, c.texel_any = true; // dispatches may write any texels
    c.valid = false, c.last_vp = c.last_fp = c.last_gp = nullptr;
    for (auto& s : c.cb_bound)
        for (bool& b : s) b = false;
    pb.hdr(k3d, mSetProgramCb, 4, true);
    pb.word(cb_index(kStageVp, 0) << 12 | 0 << 8 | kProgVp | 1);
    pb.word(cb_index(kStageVp, 1) << 12 | 1 << 8 | kProgVp | 1);
    pb.word(cb_index(kStageFp, 0) << 12 | 0 << 8 | kProgFp | 1);
    pb.word(cb_index(kStageFp, 1) << 12 | 1 << 8 | kProgFp | 1);
}

// 16-bit normalized and 8-bit snorm colour targets are "C" formats that render but do not blend on G80 (Mesa
// nv50_formats.c): their blended draws go through draw_shadowed
bool hw_blend(PipeFmt f) {
    const P::FmtInfo& fi = P::fmt_info(f);
    const bool norm16 = fi.bytes / fi.comps == 2 && (fi.kind == P::kUnorm || fi.kind == P::kSnorm);
    const bool snorm8 = fi.bytes / fi.comps == 1 && fi.kind == P::kSnorm;
    return !norm16 && !snorm8;
}

// Formats as draws, textures and vertex fetch accept them (Mesa nv50_formats.c)
uint32_t pipe_fmt_caps(FbDev*, PipeFmt f) {
    uint32_t size, type, c = 0;
    bool bgra;
    if (f == PipeFmt::kS8Uint) return abi::kFmtCapTexture; // the stencil TIC (Mesa X24S8_UINT / X32_S8X24_UINT)
    if (nv::g80::vtx_code(f, size, type, bgra)) c |= abi::kFmtCapVertex;
    if (f == PipeFmt::kNone || f >= PipeFmt::kCount) return c;
    const P::FmtInfo& fi = P::fmt_info(f);
    const bool tex = nv::g80::tex_fmt(f).size != 0, integer = P::fmt_is_integer(f);
    if (tex && !integer) c |= abi::kFmtCapFilter;
    if (tex && !fi.compressed && fi.kind != P::kDepth) c |= abi::kFmtCapTexBuffer;
    const bool zs = zeta_fmt(f) != kZetaFmtNone, colour = !fi.compressed && fi.kind != P::kDepth && nv::g80::rt_fmt(f);
    if (!zs && !colour) return c;
    c |= abi::kFmtCapRender | (ms_kind(f, 2) ? abi::kFmtCapMultisample : 0u);
    if (colour && !integer) c |= abi::kFmtCapBlend;
    return c;
}

// ---- colour BOs in the driver layout (FbDev::color_layout): one block-linear level as a single-level 2D texture.
// Shown ones get one GOB per block, the display's block-linear scanout (disp_flip); others Mesa's tile mode.

bool color_layout(FbDev* self, fb::ColorSurf& s) {
    constexpr uint32_t kShown = abi::kTexUseTarget | abi::kTexUseScanout;
    const Device& d = dev(self);
    const bool bgra = s.fmt == PipeFmt::kB8G8R8A8Unorm || s.fmt == PipeFmt::kB8G8R8A8Srgb;
    if (!d.tiling || !(s.use & abi::kTexUseTarget) || !s.width || !s.height || s.width > 8192 || s.height > 8192 ||
        (!bgra && s.fmt != PipeFmt::kR8G8B8A8Unorm && s.fmt != PipeFmt::kR8G8B8A8Srgb))
        return false;
    const bool shown = (s.use & kShown) == kShown && bgra && d.disp && d.disp->cls && d.disp->cls->m827d;
    const uint32_t tile = shown ? 0 : bl_tile(s.height);
    s.tiling = kTiled | tile, s.pitch = bl_align(s.width * 4, 64), s.align = 4096, s.shows = shown;
    s.bytes = uint64_t{s.pitch} * bl_align(s.height, bl_tile_rows(tile));
    return s.pitch / 64 <= 0x3ff || !shown;
}

bool color_show(FbDev* self, const fb::ColorSurf& s, bool vsync) {
    Device& d = dev(self);
    if (s.tiling != kTiled || !s.shows || !in_fb(d, s.vram_off, s.bytes)) return false;
    batch_flush(d);
    (void)fence_wait(d, fence_emit(d)); // the display reads it once the queued rendering is done
    return nv::disp_flip(d, d.scanout_vram + s.vram_off, s.pitch / 64, vsync);
}

// No CPU view: gpu-srv copies through a linear BO with the pipe's blit.
bool color_cpu_begin(FbDev*, const fb::ColorSurf&, const P::Rect&, bool, fb::CpuRows&) { return false; }
void color_cpu_end(FbDev*, const fb::ColorSurf&, const P::Rect&, bool) {}

void pipe_hook(Device& d) {
    if (!d.accel || !d.accel->pipe) return;
    FbDev& b = d.base;
    b.pipe_caps = pipe_caps;
    b.pipe_fmt_caps = pipe_fmt_caps;
    b.pipe_shader_create = [](FbDev* self, const S::Module& ir) { return handle(prog_create(dev(self), ir)); };
    b.pipe_shader_destroy = shader_destroy;
    b.pipe_draw = pipe_draw;
    b.pipe_draw_supported = pipe_draw_supported;
    b.pipe_dispatch = cp_dispatch;
    b.pipe_clear = pipe_clear;
    b.pipe_write = pipe_write;
    b.hw_vram_clear = hw_vram_clear;
    b.pipe_blit = pipe_blit;
    b.pipe_blit_region = pipe_blit_region;
    b.pipe_2d_pitch = 64, b.pipe_tex_linear = true;
    b.pipe_tex_size = pipe_tex_size, b.pipe_zs_size = pipe_zs_size;
    b.pipe_tex_write = pipe_tex_write;
    b.pipe_tex_read = pipe_tex_read, b.pipe_tex_copy = pipe_tex_copy;
    // "set tiling 0" keeps new textures other than 3D ones pitch, for comparisons
    b.hw_set = [](FbDev* self, const char* key, size_t len, uint32_t value) {
        if (len == 6 && !__builtin_memcmp(key, "tiling", 6)) return dev(self).tiling = value != 0, true;
        if (len == 8 && !__builtin_memcmp(key, "tex_bar1", 8)) return dev(self).tex_bar1 = value != 0, true;
        return false;
    };
    b.pipe_query_create = query_create;
    b.pipe_query_destroy = query_destroy;
    b.pipe_query_begin = query_begin;
    b.pipe_query_end = query_end;
    b.pipe_query_result = query_result;
    b.pipe_timestamp = [](FbDev* self) { return dev(self).mmio.ns(); };
    b.pipe_tex_views = true;
    b.color_layout = color_layout, b.color_show = color_show;
    b.color_cpu_begin = color_cpu_begin, b.color_cpu_end = color_cpu_end;
    b.tile_scanout = true; // flips to block-linear buffers, verified on the G86
}

// Restores what the fixed-function draws expect after the pipe path programmed the 3D object.
void pipe_leave(Device& d, Pb& pb) {
    Accel& a = *d.accel;
    emit_fixed_defaults(pb);
    pb.mthd(k3d, mDepthRange, fu(0.0f), fu(1.0f));
    pb.mthd(k3d, mViewVolumeClip, 0x1080);
    pb.mthd(k3d, mVbElementBase, 0);
    pb.mthd(k3d, mVertexIdBase, 0);
    pb.mthd(k3d, mVbInstanceBase, 0);
    a.fetch_mask = 0;
    a.pipe_state = false;
    if (a.pipe) a.pipe->texel_any = true; // fixed-function draws render to targets the pipe does not see
    pb.mthd(k3d, mRasterizeEnable, 1);
    pb.mthd(k3d, mFragColorClamp, 0x11111111);
    pb.mthd(k3d, mMsMode, 0);
    pb.mthd(k3d, mMsEnable, 0);
    if (PipeCtx* c = a.pipe) {
        samplecnt(pb, *c, false), c->valid = false, c->fetch_mask = 0, c->inst_mask = 0;
        so_off(pb, *c);
        c->so_nbuf = 0, c->so_decl.clear();
        // fixed-function constants go to the driver buffers
        for (uint32_t s = 0; s < kDrvStages; ++s)
            for (uint32_t b = 0; b < kCbSlots; ++b)
                if (c->cb_obj[s][b]) cb_define(d, pb, s, b, 0, 0);
    }
}

} // namespace fb::nvt
