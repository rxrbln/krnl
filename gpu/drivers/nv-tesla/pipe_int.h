// NVIDIA Tesla programmable pipeline: internal state and helpers shared by pipe.cc, pipe_state.cc and pipe_blit.cc
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "accel.h"
#include "../nv-common/g80_state.h"
#include "../nv-common/pipe_query.h"
#include "../nv-common/units.h"
#include "core/mem.h"
#include "core/util/prim_aa.h"

namespace fb::nvt {

namespace P = gpu::pipe;
namespace S = gpu::shader;
using abi::PipeFmt;
using gpu::core::util::kLineAaVec4s;
using gpu::core::util::line_aa_fs;
using gpu::core::util::line_aa_gs;
using gpu::core::util::line_aa_params;
using nv::HwQuery;
using nv::QSlot;
using nv::kHwUnits;

inline constexpr uint32_t kTexelBufferMax = 1u << 27; // Mesa nv50_screen max_texel_buffer_elements (TIC 4 WIDTH: 30 bits)
inline constexpr uint32_t kTexPipe = kTexEntries - kTexAccel;
inline constexpr uint32_t kTicUnits = kG80FetchTic + kG80FetchUnits; // TIC cache entries per stage, by TIC slot
// Program stages of a draw: vertex, fragment and geometry (pipe stage kStageGs)
inline constexpr uint32_t kDrvStages = 3;
inline constexpr uint32_t kDrvCp = kDrvStages; // compute sampler units, pipe stage 2
inline constexpr uint32_t kPipeStage[kDrvStages + 1] = {0, 1, P::kStageGs, 2};
inline constexpr uint32_t kHwStage[kDrvStages] = {kStageVp, kStageFp, kStageGp};
inline constexpr uint32_t kHwProg[kDrvStages] = {kProgVp, kProgFp, kProgGp};

// Query types the 3D counters report, per draw
inline constexpr abi::PipeQueryType kCounterType[] = {
    abi::PipeQueryType::kPrimsGenerated, abi::PipeQueryType::kPrimsWritten, abi::PipeQueryType::kIaVertices,
    abi::PipeQueryType::kIaPrims, abi::PipeQueryType::kVsInvocations, abi::PipeQueryType::kGsInvocations,
    abi::PipeQueryType::kGsPrims, abi::PipeQueryType::kClipInvocations, abi::PipeQueryType::kClipPrims,
    abi::PipeQueryType::kFsInvocations};
inline constexpr uint32_t kCounters = sizeof(kCounterType) / sizeof(kCounterType[0]);

constexpr uint32_t target_words(uint32_t n) { return 2 + 9 * (n ? n : 1) + 2 + kZetaWords + 2 + 3 + 3; }

inline constexpr uint32_t kMsWords = 2 + 5 + 2;
inline constexpr uint32_t kTiled = 0x100;
inline constexpr uint32_t kViewportWords = (7 + 3 + 3 + 4) * abi::kPipeMaxViewports;
inline constexpr uint32_t kVertexWords = P::kMaxAttribs * (2 + 5 + 3) + P::kMaxAttribs * 4;
inline constexpr uint32_t kM2mfLines = 2047;
constexpr uint32_t m2mf_words(uint32_t lines) { return 8 + 11 * ((lines + kM2mfLines - 1) / kM2mfLines); }
inline constexpr uint32_t kM2mfTiledRow = 65536; // M2MF breaks at the 64 KiB boundary of tiled rows (Mesa nv50_transfer_rect_m2mf)
inline constexpr uint32_t kLinkageFlags = abi::kPipeRsTwoSide | abi::kPipeRsProgPointSize | abi::kPipeRsPointSprite;
inline constexpr uint32_t kSoOffWords = 6;
inline constexpr uint32_t kOrderWords = 4;
inline constexpr uint32_t kRasterWords = 2 * 12 + 4 + 4 + 2 + 33 + 4 + 2 * 3 + 2 * 7;
inline constexpr uint32_t kDsWords = 11 + 6 + 4 + 6 + 4;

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
    using TexCache = nv::TexCache;
    struct Access {
        uint64_t vram, bytes;
        uint32_t seq;
        bool write;
    };
    gpu::Vec<uint32_t> cb_shadow[kDrvStages][kCbSlots]; // words last uploaded to c[slot] of the stage
    gpu::Vec<uint32_t> scratch;
    gpu::Vec<uint8_t> cpu_rows; // the rectangle of a colour BO open for the CPU (color_cpu_begin)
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
    uint32_t busy_done = 0; // chan.seq_done of the last pruning pass: entries since carry later sequences
    bool busy_pruned = false;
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
    bool texel_any = true;        // writes anywhere (compute, the CPU)
    Prog* null_fs = nullptr; // bound when the state has no fragment shader (depth-only passes)
    Prog* clear_vp = nullptr; // position from attribute 0 (stencil clears with a partial write mask)
    Prog* blit_vp = nullptr;  // conversion blits (blit_3d)
    Prog* blit_fp = nullptr;
    Prog* zs_fp[10] = {};  // depth blits per destination (zs_fp) without and with stencil
    // Occlusion reports: 16-byte slots {sequence, count, timestamp} in CPU-visible VRAM pages
    gpu::Vec<Mem> qpages;
    gpu::Vec<uint64_t> qfree;
    gpu::Vec<QSlot> qorphans; // slots of destroyed queries the GPU may still write
    uint32_t qseq = 0;
    HwQuery* prims[kCounters]{}; // open counter intervals (kPrimsGenerated, kPrimsWritten, statistics), counted per draw
    HwQuery* cs_query = nullptr; // open kCsInvocations interval
    bool samplecnt = false; // SAMPLECNT_ENABLE as last emitted
    QSlot so_count[2]{}; // STRMOUT primitive counters before and after a capture without a client query
    bool so_on = false;      // STRMOUT_ENABLE as last emitted
    bool so_written = false; // stream output since the last SERIALIZE: later fetches wait for it
    gpu::Vec<P::StreamDecl> so_decl; // captured outputs STRMOUT_MAP was emitted for
    uint32_t so_nbuf = 0;
};


namespace pipe_int {

using nv::ev;
using nv::no;
using nv::g80::blend_eq;
using nv::g80::blend_fac;
using nv::g80::color_mask;
using nv::g80::tex_fmt;

inline PipeCtx& ctx(Device& d) { return *d.accel->pipe; }

// Draws count samples only with count_samples (FbDev::pipe_query_*); clears and internal passes never.
inline void samplecnt(Pb& pb, PipeCtx& c, bool on) {
    if (c.samplecnt == on) return;
    pb.mthd(k3d, mSampleCntEnable, on ? 1u : 0u);
    c.samplecnt = on;
}
inline Prog* prog(P::Shader* s) { return reinterpret_cast<Prog*>(s); }
inline P::Shader* handle(Prog* p) { return reinterpret_cast<P::Shader*>(p); }
inline uint32_t mip(uint32_t v, uint32_t l) { return (v >> l) ? v >> l : 1; }
inline uint64_t va_of(const Device& d, uint64_t vram) { return kVmBase + d.scanout_vram + vram; }
inline bool overlaps(uint64_t a, uint64_t an, uint64_t b, uint64_t bn) { return a < b + bn && b < a + an; }

// gpu-srv offsets are relative to the scanout base; the driver pools above them are off limits.
inline bool in_fb(const Device& d, uint64_t off, uint64_t bytes) {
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
inline uint32_t attr_used(const Prog& vp, uint32_t loc) { return vp.p.attr_en[loc / 8] >> (loc % 8 * 4) & 0xf; }

uint8_t zeta_fmt(PipeFmt f);

inline bool placed(const P::Surface& s) { return !s.pitch || s.tiling || s.driver_zs; }
inline bool placed(const P::Texture& t) { return t.driver_layout || t.tiling || t.driver_zs; }
// Window of the storage type of a driver-layout format: zeta kinds for depth (the 3D and texture units trap on others)
inline uint64_t bl_base(PipeFmt f) {
    const uint8_t z = zeta_fmt(f);
    return z != kZetaFmtNone ? zeta_view(z) : native_base(P::fmt_info(f).bytes);
}
inline uint32_t bl_tile_rows(uint32_t tile) { return 4u << (tile >> 4 & 0xf); }
inline uint32_t bl_align(uint32_t v, uint32_t a) { return (v + a - 1) & ~(a - 1); }

struct BlDims {
    uint32_t w = 0, h = 0, depth = 1, levels = 1, bpp = 0;
    bool d3 = false;       // depth counts the slices of a 3D texture, else layers each holding a chain
    uint32_t tile0 = ~0u;  // tile mode of level 0 if not the usual one (colour BOs, color_layout)
};

struct BlLevel {
    uint64_t off = 0, slice = 0; // from the start of a layer; bytes of one 2D slice
    uint32_t pitch = 0, rows = 0, tile = 0;
};

// Block-linear 2D view of a level and slice of a driver-layout surface (pitch 0)
struct BlSlice {
    uint64_t va = 0;     // 0: does not fit its storage
    uint64_t off = 0;    // from the start of the storage
    uint64_t stride = 0; // to the next slice or layer
    uint32_t pitch = 0, rows = 0, tile = 0;
};

struct MsShape {
    uint32_t sx, sy, mode; // MULTISAMPLE_MODE
};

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

// pipe_state.cc
Prog* prog_create(Device& d, const S::Module& in, uint32_t targets = 1, const nv::ImgFmt* img = nullptr,
                  uint32_t clamp = 0, bool flat = false);
Prog* null_fs(Device& d);
Prog* clear_vp(Device& d);
Prog* blit_vp(Device& d);
Prog* blit_fp(Device& d);
Prog* zs_fp(Device& d, PipeFmt f, bool stencil, bool inplace);
uint32_t src_unit(const Prog& p, uint32_t u);
const P::TexBinding& unit_binding(const P::State& st, const Prog& p, uint32_t s, uint32_t u, P::TexBinding& tmp);
bool resident(Device& d, const Prog* p);
const Prog* fp_for(Device& d, const P::State& st);
PipeFmt zs_view(PipeFmt f);
PipeFmt rt_view(PipeFmt f);
BlDims bl_dims(const P::Texture& t);
BlDims bl_dims(const P::Surface& s);
uint32_t bl_tile(uint32_t ny);
uint64_t bl_size(const BlDims& b);
uint64_t bl_offset(const BlDims& b, uint32_t level, uint32_t z, BlLevel& lv);
bool native_fmt(const P::Texture& t);
bool native_ok(const Device& d, const P::Texture& t);
BlSlice native_slice(const Device& d, const P::Surface& s);
uint64_t native_slice_va(const Device& d, const P::Surface& s);
bool ms_shape(uint32_t samples, MsShape& m);
uint32_t ms_kind(PipeFmt f, uint32_t samples);
uint64_t ms_layer_bytes(PipeFmt f, uint32_t w, uint32_t h, const MsShape& m);
bool ms_tex_ok(uint32_t w, uint32_t h, PipeFmt f, uint32_t samples);
uint64_t ms_size_of(const P::Texture& t);
uint64_t ms_vram(const Device& d, const P::Surface& s);
uint64_t ms_va(Device& d, const P::Surface& s);
bool targets_ok(const Device& d, const P::State& st);
uint32_t blend_targets(const P::State& st);
bool blends(const P::State& st, uint32_t i);
uint32_t x_fmt(uint32_t rt);
const P::Blend* common_blend(const P::State& st, uint32_t* xmask = nullptr);
bool tex_ok(const Device& d, const P::TexBinding& tb, uint32_t& level, uint32_t& levels, bool& copy,
            bool all_levels = false);
uint32_t so_verts(const P::State& st, abi::PipePrim p);
bool edges(const P::State& st, const P::Draw& dr);
bool sbuf_tex(const P::State& st, uint32_t s, uint32_t b, P::TexBinding& tb);
bool draw_ok(Device& d, const P::State& st, const P::Draw& dr);
bool acquire(Device& d, const P::State& st, Targets& t, uint32_t fill, bool fill_z, bool count = false);
void mark_used(Device& d, const Targets& t);
void so_off(Pb& pb, PipeCtx& c);
void order_after_2d(Pb& pb, PipeCtx& c);
P::Rect view_window(const P::View& w, uint32_t fb_w, uint32_t fb_h);
void emit_viewport(Pb& pb, const P::State& st, uint32_t fb_w, uint32_t fb_h);
void emit_raster(Pb& pb, const P::Raster& rs, uint8_t vp_clip, uint8_t vp_cull, uint32_t fb_h);
void emit_blend(Device& d, Pb& pb, const P::State& st);
uint32_t blend_words(uint32_t n);
void emit_ds(Pb& pb, const P::State& st);
void cb_define(Device& d, Pb& pb, uint32_t s, uint32_t slot, uint64_t va, uint32_t bytes);
bool emit_cbufs(Device& d, const P::State& st, const Targets& t, const Prog* const* progs);
bool tex_entry(Device& d, uint32_t s, uint32_t u, const P::TexBinding& tb, uint32_t level, uint32_t levels,
               bool& written, uint32_t& idx);
void bind_tsc(Pb& pb, PipeCtx& c, uint32_t s, uint32_t u, uint32_t w);
void bind_tic(Pb& pb, PipeCtx& c, uint32_t s, uint32_t i, uint32_t w);
bool emit_vertex(Device& d, Pb& pb, const P::State& st, const Prog& vp);

// pipe.cc
void busy_prune(Device& d, bool fresh = false);
void busy_add(Device& d, uint64_t vram, uint64_t bytes, bool write);
bool busy_hit(Device& d, uint64_t vram, uint64_t bytes, bool writes_only);
void writes_wait(Device& d, uint64_t vram, uint64_t bytes);
bool pipe_draw(FbDev* self, P::State& st, const P::Draw& dr);
bool draw_checked(FbDev* self, P::State& st, const P::Draw& dr);
bool hw_blend(PipeFmt f);

// pipe_blit.cc
bool pipe_write(FbDev* self, uint64_t dst, const void* data, uint32_t bytes);
bool hw_vram_clear(FbDev* self, uint64_t off, uint64_t bytes);
void m2mf_rect(Pb& pb, uint64_t dst, uint32_t dpitch, uint64_t src, uint32_t spitch, uint32_t line_bytes,
               uint32_t lines);
bool pipe_blit_region(FbDev* self, const P::Surface& dst, const P::Surface& src, const P::Blit& b);
uint32_t shadow_mask(const P::State& st);
bool draw_shadowed(FbDev* self, P::State& st, const P::Draw& dr, uint32_t mask);
bool pipe_blit(FbDev* self, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr,
               abi::PipeFilter filter, bool mirror_x, bool mirror_y);
uint64_t pipe_tex_size(FbDev* self, const P::Texture& t);
uint64_t pipe_zs_size(FbDev* self, PipeFmt fmt, uint32_t width, uint32_t height, uint32_t);
bool pipe_tex_write(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y,
                    uint32_t w, uint32_t h, const void* data);
bool pipe_tex_read(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
                   uint32_t h, void* data);
bool pipe_tex_copy(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, const P::Rect& r, uint32_t aspect,
                   uint64_t vram_off, uint32_t pitch, bool to_mem);
bool color_layout(FbDev* self, fb::ColorSurf& s);
bool color_queue(FbDev* self, const fb::ColorSurf& s);
bool color_show(FbDev* self, const fb::ColorSurf& s, bool vsync);
bool color_cpu_begin(FbDev* self, const fb::ColorSurf& s, const P::Rect& r, bool keep, fb::CpuRows& out);
void color_cpu_end(FbDev* self, const fb::ColorSurf& s, const P::Rect& r, bool written);

} // namespace pipe_int
} // namespace fb::nvt
