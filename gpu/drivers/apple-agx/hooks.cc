// Apple AGX pipe hooks: gpu-srv's programmable pipeline on the draw encoder
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/apple-agx/hooks.h"

#include "common/mem.h"
#include "core/util/range_heap.h"
#include "drivers/apple-agx/format.h"
#include "drivers/apple-agx/gs.h"

namespace fb::apple_agx {

namespace {

namespace pp = gpu::pipe;
namespace sh = gpu::shader;

// Occlusion queries: the encoder numbers visibility slots per pass (pass_query_boundary); each submitted pass gets
// its zeroed slots in query memory, summed into the queries that counted there once the pass passed. Mesa keeps one
// slot per query that the hardware adds to across passes instead (agx_query.c).
// Interval of a kTimeElapsed query: earliest start and latest end stamp of the submissions in it
struct Span {
    uint64_t lo = ~0ull, hi = 0;
    uint32_t refs = 0; // submissions not collected yet
    bool open = true;
};
struct QueryObj {
    abi::PipeQueryType type;
    gpu::Vec<Span> spans;
    uint64_t total = 0;
    bool open = false, failed = false, fence_flush = false, timer = false;
    bool gpu_counts = false; // kPrimsGenerated: geometry counts read from memory (Give::q)
    uint32_t start = 0;  // first slot of the open pass still to count
    uint32_t refs = 0;   // slot ranges not summed yet
    uint64_t losses = 0; // Backend::losses when the oldest unsummed range began
    uint64_t fence = 0;
};
struct Seg {
    QueryObj* q;
    uint32_t first, last;
};
struct OqChunk {
    uint64_t off = 0, va = 0, bytes = 0;
    uint8_t* cpu = nullptr;
    gpu::RangeHeap free;
    bool fw = false; // firmware memory (Backend::stamp_take)
};
// Stamps of a submission for a span of q, or with kEndStamp its end for a kTimestamp query
struct TimeSeg {
    QueryObj* q;
    uint32_t span;
};
constexpr uint32_t kEndStamp = ~0u;
// Query memory of a submission: occlusion slots, and firmware stamps (four, two for compute: enc ts_base)
struct PassRec {
    uint64_t seq = 0, va = 0, bytes = 0;
    uint8_t* cpu = nullptr;
    OqChunk* chunk = nullptr;
    gpu::Vec<Seg> segs;
    uint64_t ts_va = 0;
    uint8_t* ts = nullptr;
    OqChunk* ts_chunk = nullptr;
    bool compute = false;
    gpu::Vec<TimeSeg> times;
};

// GPU writes not known to have passed, for CPU reads of buffers the GPU may write (restart indices); seq 0: in the
// open render or compute pass (only one is open at a time)
struct Write {
    uint64_t lo, hi, seq;
};

// Capture step of a geometry shader for the stream output declarations of a draw (gs::lower_capture)
struct GsCapture {
    gpu::Vec<pp::StreamDecl> decls;
    uint32_t nbuf = 0;
    sh::Module m;
    enc::Shader* e = nullptr;
};
// Geometry shader: its compute step and the vertex shader of the draw (gs.h), stream output declarations of the
// vertex step
struct GsShader {
    sh::Module cs, vs;
    gs::Layout l;
    enc::Shader* ecs = nullptr;
    enc::Shader* evs = nullptr;
    gpu::Vec<pp::StreamDecl> decls;
    gpu::Vec<GsCapture*> caps;
};
// Memory of a draw's geometry steps, given back once the submission of its draw passed (seq 0: not submitted; compute:
// no draw, the compute submission); q: a kPrimsGenerated query adds the n count words at cnt then
struct Give {
    uint64_t off = 0, seq = 0;
    bool compute = false;
    QueryObj* q = nullptr;
    const uint8_t* cnt = nullptr;
    uint32_t n = 0;
};

struct PipeState {
    Backend b;
    enc::Pass pass;
    bool open = false;
    enc::ComputePass cpass; // dispatches since the last render pass
    uint64_t seq = 0; // fence of the last submitted pass
    QueryObj* active = nullptr; // the open kSamplesPassed query
    QueryObj* prims[2] = {};    // the open kPrimsGenerated and kPrimsWritten queries
    gpu::Vec<Seg> open_segs;    // its ranges in the open pass, from queries ended there
    QueryObj* timer = nullptr;  // the open kTimeElapsed query
    uint32_t timers = 0;        // timer queries: submissions carry stamps while there are any
    gpu::Vec<PassRec*> recs;
    gpu::Vec<OqChunk*> chunks;
    enc::BlitProgs* blit_progs = nullptr; // programs of the blits drawn (enc::pass_blit_draws), for the backend's life
    gpu::Vec<Write> writes;
    bool writes_lost = false; // a write not recorded: CPU reads wait for everything
    gpu::Vec<GsShader*> gss;
    gpu::Vec<Give> gives;
    struct GsStates {
        pp::State v, c, k;
    }* gs_st = nullptr; // scratch states of the geometry steps
};
PipeState* g_pipe = nullptr; // pointer: no global destructor

uint32_t fbits(float f) {
    uint32_t u;
    __builtin_memcpy(&u, &f, 4);
    return u;
}

enum class Sub : uint8_t { kCompute, kRender, kAll }; // what a submission held, kAll: everything queued
void reclaim(uint64_t seq, Sub sub) {
    PipeState& p = *g_pipe;
    uint32_t keep = 0;
    for (Give& gv : p.gives) {
        if (gv.seq && p.b.passed(p.b.gpu.ctx, gv.seq)) {
            if (gv.q) {
                const volatile uint32_t* c = reinterpret_cast<const volatile uint32_t*>(gv.cnt);
                for (uint32_t i = 0; i < gv.n; ++i) gv.q->total += c[i];
                --gv.q->refs;
            }
            p.b.mem_give(p.b.gpu.ctx, gv.off);
            continue;
        }
        if (!gv.seq && seq && (sub == Sub::kAll || gv.compute == (sub == Sub::kCompute))) gv.seq = seq;
        p.gives[keep++] = gv;
    }
    p.gives.resize(keep);
}

// Records of passed submissions are dropped here and in settle()
void writes_submitted(uint64_t seq, Sub sub) {
    PipeState& p = *g_pipe;
    uint32_t keep = 0;
    for (Write& w : p.writes) {
        if (w.seq && p.b.passed(p.b.gpu.ctx, w.seq)) continue;
        if (!w.seq) w.seq = seq;
        p.writes[keep++] = w;
    }
    p.writes.resize(keep);
    reclaim(seq, sub);
}

void note_write(uint64_t lo, uint64_t bytes) {
    PipeState& p = *g_pipe;
    if (!bytes) return;
    for (const Write& w : p.writes)
        if (!w.seq && w.lo <= lo && lo + bytes <= w.hi) return;
    if (!p.writes.push(Write{lo, lo + bytes, 0})) p.writes_lost = true;
}

// Memory the shaders of a stage write: storage buffers and images declared written
void note_stage_writes(const pp::State& st, const sh::Module* m, uint32_t stage) {
    if (!m) return;
    const bool cs = stage == pp::kStageCs;
    for (const sh::StorageBuf& b : m->sbufs) {
        if (!b.writes || b.binding >= (cs ? pp::kMaxStorageBufs : pp::kMaxGfxStorageBufs)) continue;
        const pp::Mem& mb = cs ? st.sbuf[b.binding] : st.gfx_sbuf[stage][b.binding];
        note_write(mb.vram, mb.size);
    }
    for (const sh::Image& i : m->images) {
        if (!i.writes || i.unit >= (cs ? pp::kMaxImages : pp::kMaxGfxImages)) continue;
        const pp::Image& im = cs ? st.img[i.unit] : st.gfx_img[stage][i.unit];
        if (im.bound()) note_write(im.tex.mem.vram, im.tex.mem.size);
    }
}

bool timer_type(abi::PipeQueryType t) { return t == abi::PipeQueryType::kTimeElapsed || t == abi::PipeQueryType::kTimestamp; }
bool timers_ok() { return g_pipe->b.now && g_pipe->b.stamp_take && g_pipe->b.stamp_give; }
uint64_t losses() { return g_pipe->b.losses ? g_pipe->b.losses(g_pipe->b.gpu.ctx) : 0; }

// 256-byte granules of chunks taken as needed: gpu-srv memory, or with fw firmware memory for stamps
bool chunk_take(bool fw, uint64_t bytes, uint64_t& va, uint8_t*& cpu, OqChunk*& chunk) {
    PipeState& p = *g_pipe;
    for (OqChunk* c : p.chunks)
        if (c->fw == fw && (va = c->free.alloc(bytes, 256))) {
            chunk = c, cpu = c->cpu + (va - c->va);
            return true;
        }
    auto* c = usr::make<OqChunk>();
    if (!c) return false;
    c->fw = fw;
    c->bytes = bytes > 0x10000 ? (bytes + 0x3fff) & ~uint64_t{0x3fff} : fw ? 0x4000 : 0x10000;
    const bool ok = fw ? p.b.stamp_take(p.b.gpu.ctx, c->bytes, c->va, c->cpu)
                       : p.b.mem_take(p.b.gpu.ctx, c->bytes, c->off, c->cpu) && (c->va = p.b.gpu.va(p.b.gpu.ctx, c->off));
    if (!ok || !c->free.init(c->va, c->bytes) || !p.chunks.push(c)) {
        if (c->cpu && fw) p.b.stamp_give(p.b.gpu.ctx, c->va, c->bytes);
        else if (c->cpu) p.b.mem_give(p.b.gpu.ctx, c->off);
        c->free.reset();
        usr::destroy(c);
        return false;
    }
    va = c->free.alloc(bytes, 256);
    chunk = c, cpu = c->cpu + (va - c->va);
    return va != 0;
}

void rec_free(PassRec* r) {
    if (r->chunk) r->chunk->free.release(r->va, r->bytes);
    if (r->ts_chunk) r->ts_chunk->free.release(r->ts_va, 256);
    r->segs.reset();
    r->times.reset();
    usr::destroy(r);
}

// Zeroed query memory for slots and, with stamps, the firmware stamps; nullptr when out of memory
PassRec* rec_make(uint32_t slots, bool stamps, bool compute) {
    PassRec* r = usr::make<PassRec>();
    if (!r) return nullptr;
    r->bytes = (uint64_t{slots} * 8 + 255) & ~uint64_t{255};
    if ((slots && !chunk_take(false, r->bytes, r->va, r->cpu, r->chunk)) ||
        (stamps && !chunk_take(true, 256, r->ts_va, r->ts, r->ts_chunk))) {
        rec_free(r);
        return nullptr;
    }
    if (slots) __builtin_memset(r->cpu, 0, slots * 8u);
    if (stamps) __builtin_memset(r->ts, 0, 32), r->compute = compute;
    return r;
}

// The open kTimeElapsed query spans the submission of r
void time_seg(PassRec& r) {
    QueryObj* t = g_pipe->timer;
    if (!t) return;
    if (!r.times.push(TimeSeg{t, static_cast<uint32_t>(t->spans.size() - 1)})) t->failed = true;
    else ++t->spans[t->spans.size() - 1].refs;
}

// The queries of a record never collected
void drop_times(PassRec& r) {
    for (const TimeSeg& t : r.times) {
        if (!t.q) continue;
        if (t.span == kEndStamp) --t.q->refs;
        else --t.q->spans[t.span].refs;
        t.q->failed = true;
    }
    r.times.clear();
}

// Earliest start and latest end of r into its spans; without both stamps r adds nothing
void collect_times(const PassRec& r) {
    if (!r.ts) return;
    const volatile uint64_t* ts = reinterpret_cast<const volatile uint64_t*>(r.ts);
    const uint64_t start = ts[0], end = r.compute ? ts[1] : ts[3];
    for (const TimeSeg& t : r.times) {
        if (!t.q) continue;
        if (t.span == kEndStamp) {
            --t.q->refs, t.q->total = end;
            if (!end) t.q->failed = true;
            continue;
        }
        Span& s = t.q->spans[t.span];
        --s.refs;
        if (!start || !end) continue;
        if (start < s.lo) s.lo = start;
        if (end > s.hi) s.hi = end;
    }
}

// Sums the slots of passed passes into their queries
void oq_collect() {
    PipeState& p = *g_pipe;
    uint32_t keep = 0;
    for (uint32_t i = 0; i < p.recs.size(); ++i) {
        PassRec* r = p.recs[i];
        if (!p.b.passed(p.b.gpu.ctx, r->seq)) {
            p.recs[keep++] = r;
            continue;
        }
        const volatile uint64_t* slot = reinterpret_cast<const volatile uint64_t*>(r->cpu);
        for (const Seg& s : r->segs) {
            if (!s.q) continue;
            for (uint32_t k = s.first; k < s.last; ++k) s.q->total += slot[k];
            --s.q->refs;
        }
        collect_times(*r);
        rec_free(r);
    }
    p.recs.resize(keep);
}

// Ends and submits a pass; the open query's slots and those of queries ended in it get their memory
bool submit_pass(enc::Pass& pass, bool counted) {
    PipeState& p = *g_pipe;
    enc::PassWords w;
    const char* why = nullptr;
    uint64_t seq = 0;
    if (!enc::pass_end(p.b.gpu, pass, w, &why)) return false;
    QueryObj* a = counted ? p.active : nullptr;
    if (a && w.oq_slots > a->start) {
        if (!a->refs) a->losses = losses();
        if (p.open_segs.push(Seg{a, a->start, w.oq_slots})) ++a->refs;
        else a->failed = true;
    }
    if (a) a->start = 0;
    PassRec* r = nullptr;
    const bool stamps = p.timers != 0;
    const uint32_t slots = p.b.mem_take ? w.oq_slots : 0;
    if (slots || stamps) {
        r = rec_make(slots, stamps, false);
        if (!r && slots) {
            for (const Seg& s : p.open_segs)
                if (s.q) --s.q->refs, s.q->failed = true;
            p.open_segs.clear();
            return false;
        }
        if (!r && p.timer) p.timer->failed = true;
        if (r && slots) w.oq_base = r->va;
        if (r && stamps) w.ts_base = r->ts_va;
    }
    const bool ok = p.b.submit(p.b.gpu.ctx, pass, w, seq);
    if (ok) p.seq = seq, writes_submitted(seq, Sub::kRender);
    if (r) {
        r->seq = seq;
        for (const Seg& s : p.open_segs)
            if (s.q && !r->segs.push(s)) --s.q->refs, s.q->failed = true;
        time_seg(*r);
        if (!ok || !p.recs.push(r)) {
            for (const Seg& s : r->segs) --s.q->refs, s.q->failed = true;
            drop_times(*r);
            rec_free(r);
        }
    }
    p.open_segs.clear();
    return ok;
}

bool flush_compute() {
    PipeState& p = *g_pipe;
    if (!p.cpass.dispatches) return true;
    PassRec* r = p.timers ? rec_make(0, true, true) : nullptr;
    if (p.timers && !r && p.timer) p.timer->failed = true;
    if (r) p.cpass.ts_base = r->ts_va;
    uint64_t seq = 0;
    const bool ok = p.b.submit_compute(p.b.gpu.ctx, p.cpass, seq);
    p.cpass = enc::ComputePass{};
    if (ok) p.seq = seq, writes_submitted(seq, Sub::kCompute);
    if (r) {
        r->seq = seq;
        time_seg(*r);
        if (!ok || !p.recs.push(r)) drop_times(*r), rec_free(r);
    }
    return ok;
}

bool flush_render() {
    PipeState& p = *g_pipe;
    if (!p.open) return true;
    p.open = false;
    if (!p.pass.draws && !p.pass.clear) {
        if (p.active) p.active->start = 0;
        return true;
    }
    return submit_pass(p.pass, true);
}

// At most one kind of work is open: draws flush the dispatches before them and dispatches the open render pass
bool flush() { return flush_render() && flush_compute(); }

// Waits until the GPU no longer writes [lo, hi), flushing the writes still queued
bool settle(uint64_t lo, uint64_t hi) {
    PipeState& p = *g_pipe;
    uint32_t keep = 0;
    bool queued = p.writes_lost;
    uint64_t last = 0;
    for (const Write& w : p.writes) {
        if (w.seq && p.b.passed(p.b.gpu.ctx, w.seq)) continue;
        p.writes[keep++] = w;
        if (w.lo < hi && lo < w.hi) {
            if (!w.seq) queued = true;
            else if (w.seq > last) last = w.seq;
        }
    }
    p.writes.resize(keep);
    if (queued) {
        if (!flush()) return false;
        last = p.seq;
    }
    if (last) p.b.wait(p.b.gpu.ctx, last);
    p.writes_lost = false;
    return true;
}

// The indices of a draw with primitive restart as the CPU reads them for the primitive counts
bool settle_indices(const pp::State& st, const pp::Draw& d) {
    const uint64_t at = uint64_t{d.first} * st.ib.index_bytes, n = uint64_t{d.count} * st.ib.index_bytes;
    const uint64_t lo = st.ib.mem.vram + (at < st.ib.mem.size ? at : st.ib.mem.size);
    return settle(lo, lo + n);
}

bool open_pass(const pp::State& st) {
    PipeState& p = *g_pipe;
    if (p.open && enc::pass_matches(p.pass, st)) return true;
    if (!flush()) return false;
    const char* why = nullptr;
    if (!enc::pass_begin(st, p.pass, &why)) return false;
    p.open = true;
    return true;
}

void caps(FbDev*, abi::PipeCaps& c) {
    c.level = c.hw_level = static_cast<uint32_t>(abi::PipeLevel::kSm3);
    c.features = abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatFlowControl | abi::kPipeFeatVsTexture |
                 abi::kPipeFeatNpot | abi::kPipeFeatInstancing | abi::kPipeFeatIndepBlend | abi::kPipeFeatIndepEnable |
                 abi::kPipeFeatDualSrc | abi::kPipeFeatRtFloat | abi::kPipeFeatTexMs | abi::kPipeFeatSrgb | abi::kPipeFeatTexOffset |
                 abi::kPipeFeatTex3d | abi::kPipeFeatTexCube | abi::kPipeFeatTexArray | abi::kPipeFeatTexCubeArray |
                 abi::kPipeFeatCubeFaces | abi::kPipeFeatShadow | abi::kPipeFeatDepthClamp;
    // GL 3.0 formats and GLSL 1.30: integer textures and targets, snorm, 16-bit, packed float, float filtering
    // (agx_pipe.c:2054-2055), Z32F with S8, BC4/BC5 (encode_test t_integer, t_gl30_formats)
    c.features |= abi::kPipeFeatInteger | abi::kPipeFeatFmtWide | abi::kPipeFeatTexFloat | abi::kPipeFeatDepthFloat |
                  abi::kPipeFeatTexRgtc;
    // BC1-3, BPTC, ETC2 and EAC sampled as Mesa claims them (formats.c:204-275; encode_test t_compressed)
    c.features |= abi::kPipeFeatTexCompressed;
    c.max_gather_comps = 4; // Tg4 on every target with offsets, Lodq (agx_pipe.c:2141)
    c.max_texel_buffer = kTexBufMax; // linear 2D views (agx_nir_texture.h:15-18; encode_test t_tex_buffer)
    // Mesa agx_pipe.c: 16384 2D and cube, 2048 layers and 3D
    c.max_tex_size = c.max_cube_size = 16384, c.max_tex3d_size = 2048, c.max_layers = enc::kMaxLayers;
    c.max_fs_units = c.max_vs_units = kMaxTexUnits, c.max_targets = kMaxRenderTargets, c.max_attribs = kMaxAttribs;
    c.max_varyings = 16, c.max_cbuf_vec4s = 4096;
    c.max_vs_insts = c.max_fs_insts = c.max_temps = 0;
    c.max_point_size = fbits(511.95f), c.max_line_width = fbits(16.0f); // agx_pipe.c, 4:4 line width
    // The encoder resolves and places samples for 2 and 4 at the standard positions (agx_state.c:3258)
    c.sample_counts = g_pipe->b.sample_counts & (1u | 2u | 4u);
    c.samples_bits = g_pipe->b.mem_take ? 64 : 0; // 64-bit slots (mesa/main/queryobj.c:1333)
    c.timer_bits = g_pipe->b.mem_take && timers_ok() ? 64 : 0;
    c.max_aniso = 16;
    // Storage buffers and images in both graphics stages through device loads, stores and atomics, texture_load
    // and image_write
    c.features2 = abi::kPipeFeat2SrgbRender | abi::kPipeFeat2FragmentStores | abi::kPipeFeat2VertexStores | abi::kPipeFeat2FloatExchange |
                  abi::kPipeFeat2CullDistance | // cull distances by discard (agx_nir_lower_cull_distance.c)
                  abi::kPipeFeat2StencilTarget | // ZLS loads and stores the S8 plane from its own address
                  abi::kPipeFeat2TexBptc | abi::kPipeFeat2TexEtc2;
    c.features2 |= abi::kPipeFeat2Tex3dTarget;
    c.max_gfx_storage_bufs = pp::kMaxGfxStorageBufs, c.max_gfx_images = pp::kMaxGfxImages;
    if (g_pipe->b.submit_compute) {
        c.features |= abi::kPipeFeatCompute;
        c.max_cs_threads = c.max_cs_size_x = c.max_cs_size_y = c.max_cs_size_z = enc::kMaxCsThreads;
        c.max_cs_shared = enc::kMaxCsShared;
        c.max_cs_storage_bufs = pp::kMaxStorageBufs, c.max_cs_images = pp::kMaxImages;
        // Stream output through compute launches (encode stream_out), components as agx_pipe.c:2092-2093
        c.features |= abi::kPipeFeatStreamOut;
        c.max_xfb_components = abi::kPipeMaxStreamDecls;
    }
    // Geometry shaders on the compute path with adjacency, layered targets and primitive queries (GL 3.2); limits
    // as agx_pipe.c:1914-1922, 2105-2106; vertex stream 0 only (GL 4.0 adds the others)
    const Backend& b = g_pipe->b;
    if (b.submit_compute && b.mem_take && b.mem_give && b.losses) {
        c.features |= abi::kPipeFeatGeometry;
        c.max_gs_vertices = 256, c.max_gs_vec4s = 256, c.max_gs_inputs = c.max_gs_outputs = 32;
    }
}

uint32_t fmt_caps(FbDev*, abi::PipeFmt f) {
    uint32_t caps = enc::vertex_format(f) ? abi::kFmtCapVertex : 0u;
    fmt::Info fi;
    if (f == abi::PipeFmt::kS8Uint) return abi::kFmtCapTexture; // stencil views of driver-layout BOs
    if (!fmt::info(f, fi)) return caps;
    // Driver layout (pipe_zs_size, multisampled pipe_tex_size)
    if (fi.depth) return caps | abi::kFmtCapRender | abi::kFmtCapFilter | abi::kFmtCapMultisample;
    // RGB9E5 is not rendered, as Mesa (agx_pipe.c:2265-2267); GL needs it as a texture only
    if (fi.renderable && f != abi::PipeFmt::kR9G9B9E5Float) caps |= abi::kFmtCapRender | abi::kFmtCapMultisample;
    if (fi.type != desc::TexType::kUint && fi.type != desc::TexType::kSint) caps |= abi::kFmtCapFilter;
    return caps;
}

void gs_destroy(GsShader* gsh) {
    enc::shader_destroy(g_pipe->b.gpu, gsh->ecs), enc::shader_destroy(g_pipe->b.gpu, gsh->evs);
    for (GsCapture* c : gsh->caps) enc::shader_destroy(g_pipe->b.gpu, c->e), usr::destroy(c);
    gsh->caps.reset();
    usr::destroy(gsh);
}

// Geometry shaders that the lowering declines fail here
pp::Shader* shader_create(FbDev*, const sh::Module& m) {
    if (m.stage != sh::Stage::kGeometry) return reinterpret_cast<pp::Shader*>(enc::shader_create(m));
    GsShader* gsh = usr::make<GsShader>();
    if (!gsh) return nullptr;
    bool ok = !gs::lower(m, gsh->cs, gsh->vs, gsh->l) && g_pipe->gss.push(gsh);
    for (uint32_t k = 0; ok && k < gsh->l.nin; ++k) {
        const sh::Io& io = gsh->l.in[k];
        ok = gsh->decls.push(pp::StreamDecl{io.sem, io.index, 0, 4, 0, static_cast<uint16_t>(k * 16)});
    }
    gsh->ecs = ok ? enc::shader_create(gsh->cs) : nullptr;
    gsh->evs = ok ? enc::shader_create(gsh->vs) : nullptr;
    if (gsh->ecs && gsh->evs) return reinterpret_cast<pp::Shader*>(gsh);
    for (uint32_t i = 0; i < g_pipe->gss.size(); ++i)
        if (g_pipe->gss[i] == gsh) g_pipe->gss[i] = g_pipe->gss.back(), g_pipe->gss.pop();
    gs_destroy(gsh);
    return nullptr;
}

void shader_destroy(FbDev*, pp::Shader* s) {
    PipeState& p = *g_pipe;
    for (uint32_t i = 0; i < p.gss.size(); ++i)
        if (reinterpret_cast<pp::Shader*>(p.gss[i]) == s) {
            gs_destroy(p.gss[i]);
            p.gss[i] = p.gss.back(), p.gss.pop();
            return;
        }
    enc::shader_destroy(p.b.gpu, reinterpret_cast<enc::Shader*>(s));
}

// Stream output with rasterizer discard draws nothing after the capture
bool so_only(const pp::State& st) { return st.so.nbuf && (st.rs.flags & abi::kPipeRsDiscard); }

// The three steps of a draw with a geometry shader (gs.h) on memory at off: the vertex step's stream output, the
// compute step and the strip draw, in the scratch states; with stream output the capture step after the compute step
struct GsDraw {
    GsShader* gsh = nullptr;
    GsCapture* cap = nullptr;
    pp::State* vst = nullptr; // vertex step; the draw's state is the same with the vertex shader replaced
    pp::State* cst = nullptr;
    pp::State* kst = nullptr; // capture step
    pp::Draw draw;
    pp::Dispatch dispatch, capture;
    uint32_t prims = 0, threads = 0, total = 0;
    uint64_t in_off = 0, vtx_off = 0, idx_off = 0, cnt_off = 0, bytes = 0;
    uint64_t room = 0; // primitives the stream buffers take
};

GsShader* gs_of(const pp::State& st) {
    for (GsShader* gsh : g_pipe->gss)
        if (reinterpret_cast<pp::Shader*>(gsh) == st.gs) return gsh;
    return nullptr;
}

// The capture step for the declarations of so, made once per set
GsCapture* gs_capture(GsShader& gsh, const pp::StreamOut& so) {
    for (GsCapture* c : gsh.caps) {
        bool same = c->nbuf == so.nbuf && c->decls.size() == so.ndecl;
        for (uint32_t i = 0; same && i < so.ndecl; ++i) {
            const pp::StreamDecl &x = c->decls[i], &y = so.decl[i];
            same = x.sem == y.sem && x.index == y.index && x.first == y.first && x.count == y.count && x.buffer == y.buffer &&
                   x.offset == y.offset && x.stream == y.stream;
        }
        if (same) return c->e ? c : nullptr;
    }
    GsCapture* c = usr::make<GsCapture>();
    if (!c || !gsh.caps.push(c)) return usr::destroy(c), nullptr;
    c->nbuf = so.nbuf;
    bool ok = true;
    for (uint32_t i = 0; i < so.ndecl; ++i) ok &= c->decls.push(so.decl[i]);
    if (ok && !gs::lower_capture(gsh.l, so.decl, so.ndecl, so.nbuf, c->m)) c->e = enc::shader_create(c->m);
    return c->e ? c : nullptr;
}

// Primitives each stream buffer takes after its vertices written, as enc::stream_out
uint64_t so_room(const pp::StreamOut& so, uint32_t vpp) {
    uint64_t room = ~0ull;
    for (uint32_t b = 0; b < so.nbuf; ++b) {
        const uint64_t cap = so.buf[b].stride ? so.buf[b].mem.size / so.buf[b].stride : 0;
        const uint64_t fit = cap > so.vertices[0] ? (cap - so.vertices[0]) / vpp : 0;
        if (fit < room) room = fit;
    }
    return room;
}

// Declined: tessellation, vertex streams other than 0
bool gs_plan(const pp::State& st, const pp::Draw& d, uint64_t prims_total, uint64_t off, GsDraw& gd) {
    PipeState& p = *g_pipe;
    gd.gsh = gs_of(st);
    if (!gd.gsh || st.tcs || d.prim == abi::PipePrim::kPatches) return false;
    const gs::Layout& l = gd.gsh->l;
    if (!p.b.submit_compute || !p.b.mem_take || so_vpp(d.prim, l.adj) != l.vpp || l.adj != is_adj(d.prim) || !d.instances)
        return false;
    if (st.so.nbuf && !(gd.cap = gs_capture(*gd.gsh, st.so))) return false;
    if (!p.gs_st && !(p.gs_st = usr::make<PipeState::GsStates>())) return false;
    gd.vst = &p.gs_st->v, gd.cst = &p.gs_st->c, gd.kst = &p.gs_st->k;
    gd.prims = static_cast<uint32_t>(prims_total / d.instances);
    const uint64_t threads = uint64_t{gd.prims} * l.inv, total = threads * d.instances;
    gd.in_off = gs::kParamWords * 4;
    gd.vtx_off = gd.in_off + uint64_t{gd.prims} * d.instances * l.vpp * l.nin * 16;
    gd.idx_off = gd.vtx_off + total * l.maxv * l.nout * 16;
    gd.cnt_off = gd.idx_off + total * gs::index_slots(l) * 4;
    gd.bytes = gd.cnt_off + total * 4;
    if (gd.bytes >> 32 || threads > 0xffffffffu - gs::kGroup || total > 0xffffffffu - gs::kGroup || total * gs::index_slots(l) >> 32)
        return false;
    gd.threads = static_cast<uint32_t>(threads), gd.total = static_cast<uint32_t>(total);
    const pp::Mem buf{off, gd.bytes};
    // vertex step: every varying the geometry shader reads, vertex (i P + p) vpp + j
    pp::State& vs = *gd.vst;
    vs = st;
    vs.gs = nullptr, vs.gs_ir = nullptr;
    vs.so = pp::StreamOut{};
    vs.so.nbuf = 1, vs.so.ndecl = l.nin, vs.so.decl = gd.gsh->decls.data();
    vs.so.buf[0].mem = {off + gd.in_off, gd.vtx_off - gd.in_off}, vs.so.buf[0].stride = l.nin * 16;
    // compute step: the geometry stage's constants, textures, storage buffers and images
    pp::State& cs = *gd.cst;
    cs = pp::State{};
    cs.cs = reinterpret_cast<pp::Shader*>(gd.gsh->ecs), cs.cs_ir = &gd.gsh->cs;
    for (uint32_t i = 0; i < pp::kMaxCbufs; ++i) cs.cb[pp::kStageCs][i] = st.cb[pp::kStageGs][i];
    for (uint32_t i = 0; i < pp::kMaxUnits; ++i) cs.tex[pp::kStageCs][i] = st.tex[pp::kStageGs][i];
    for (uint32_t i = 0; i < pp::kMaxGfxStorageBufs; ++i) cs.sbuf[i] = st.gfx_sbuf[pp::kStageGs][i];
    for (uint32_t i = 0; i < pp::kMaxGfxImages; ++i) cs.img[i] = st.gfx_img[pp::kStageGs][i];
    cs.sbuf[gs::kBinding] = buf;
    gd.dispatch.groups[0] = (gd.threads + gs::kGroup - 1) / gs::kGroup, gd.dispatch.groups[1] = d.instances;
    gd.dispatch.groups[2] = 1;
    // capture step: the stream buffers from their next vertex
    if (gd.cap) {
        pp::State& ks = *gd.kst;
        ks = pp::State{};
        ks.cs = reinterpret_cast<pp::Shader*>(gd.cap->e), ks.cs_ir = &gd.cap->m;
        ks.sbuf[gs::kBinding] = buf;
        for (uint32_t b = 0; b < st.so.nbuf; ++b) {
            const pp::StreamBuffer& sb = st.so.buf[b];
            const uint64_t at = uint64_t{st.so.vertices[0]} * sb.stride;
            ks.sbuf[gs::kCapBinding + b] = at < sb.mem.size ? pp::Mem{sb.mem.vram + at, sb.mem.size - at} : pp::Mem{sb.mem.vram, 0};
        }
        gd.capture.groups[0] = (gd.total + gs::kGroup - 1) / gs::kGroup, gd.capture.groups[1] = gd.capture.groups[2] = 1;
        gd.room = so_room(st.so, gs::out_vpp(l));
    }
    // the strip draw of all index regions
    gd.draw = pp::Draw{};
    gd.draw.prim = l.out == sh::GsPrim::kPoints  ? abi::PipePrim::kPoints
                   : l.out == sh::GsPrim::kLines ? abi::PipePrim::kLineStrip
                                                  : abi::PipePrim::kTriangleStrip;
    gd.draw.indexed = true, gd.draw.count = static_cast<uint32_t>(total * gs::index_slots(l)), gd.draw.instances = 1;
    return true;
}

// The draw's state from the vertex step's: the geometry steps' vertex shader and index regions
void gs_draw_state(const GsDraw& gd, uint64_t off) {
    pp::State& ds = *gd.vst;
    ds.so = pp::StreamOut{};
    ds.vs = reinterpret_cast<pp::Shader*>(gd.gsh->evs), ds.vs_ir = &gd.gsh->vs;
    for (uint32_t i = 0; i < pp::kMaxGfxStorageBufs; ++i) ds.gfx_sbuf[0][i] = {};
    for (uint32_t i = 0; i < pp::kMaxGfxImages; ++i) ds.gfx_img[0][i] = {};
    ds.gfx_sbuf[0][0] = {off, gd.bytes};
    ds.ib = pp::IndexBuffer{};
    ds.ib.mem = {off + gd.idx_off, gd.bytes - gd.idx_off}, ds.ib.index_bytes = 4, ds.ib.restart = true, ds.ib.restart_index = 0;
}

bool gs_supported(const pp::State& st, const pp::Draw& d) {
    const enc::Gpu& g = g_pipe->b.gpu;
    const char* why = nullptr;
    GsDraw gd;
    if (!gs_plan(st, d, uint64_t{so_prims(d.prim, d.count)} * d.instances, 0, gd)) return false;
    if (!enc::stream_out_supported(g, *gd.vst, d, &why, gd.gsh->l.adj) || !enc::dispatch_supported(g, *gd.cst, gd.dispatch, &why))
        return false;
    if (gd.cap && !enc::dispatch_supported(g, *gd.kst, gd.capture, &why)) return false;
    gs_draw_state(gd, 0);
    return (gd.vst->rs.flags & abi::kPipeRsDiscard) || enc::supported(g, *gd.vst, gd.draw, &why);
}

// Primitives the geometry steps emit: from the shader when it fixes them, else from the count words, which with stream
// output the CPU reads at once (a wait) and turns into the capture step's prefix sums; a primitive query alone adds
// them once the draw passed
bool gs_draw(pp::State& st, const pp::Draw& d) {
    PipeState& p = *g_pipe;
    const char* why = nullptr;
    if (d.indexed && st.ib.restart && !settle_indices(st, d)) return false;
    uint64_t prims = 0;
    GsDraw gd;
    if (!enc::draw_prims(p.b.gpu, st, d, prims) || !gs_plan(st, d, prims, 0, gd) || !flush_render()) return false;
    if (!prims) return true;
    uint64_t off = 0;
    uint8_t* cpu = nullptr;
    if (!p.b.mem_take(p.b.gpu.ctx, gd.bytes, off, cpu)) return false;
    if (!p.gives.push(Give{off, 0})) {
        p.b.mem_give(p.b.gpu.ctx, off);
        return false;
    }
    if (!gs_plan(st, d, prims, off, gd)) return false;
    const gs::Layout& l = gd.gsh->l;
    const bool discard = gd.vst->rs.flags & abi::kPipeRsDiscard;
    uint32_t prm[gs::kParamWords] = {gd.prims, gd.threads, static_cast<uint32_t>(gd.in_off), static_cast<uint32_t>(gd.vtx_off),
                                     static_cast<uint32_t>(gd.idx_off), static_cast<uint32_t>(gd.cnt_off), gd.total};
    prm[gs::kFlatFirst] = st.rs.flags & abi::kPipeRsFlatFirst ? 1 : 0;
    for (uint32_t b = 0; b < st.so.nbuf; ++b) prm[gs::kStride0 + b] = st.so.buf[b].stride;
    enc::SoResult r;
    if (!enc::stream_out(p.b.gpu, p.cpass, *gd.vst, d, r, &why, l.adj) || !enc::dispatch(p.b.gpu, p.cpass, *gd.cst, gd.dispatch, &why))
        return false;
    note_stage_writes(st, st.gs_ir, pp::kStageGs);
    const bool fixed = l.prims != gs::kDynamic;
    uint64_t generated = uint64_t{gd.total} * (fixed ? l.prims : 0), written = 0;
    if (gd.cap) {
        if (!fixed) {
            __builtin_memcpy(cpu, prm, sizeof(prm));
            if (!flush_compute()) return false;
            p.b.wait(p.b.gpu.ctx, p.seq);
            uint32_t* c = reinterpret_cast<uint32_t*>(cpu + gd.cnt_off);
            for (uint32_t i = 0; i < gd.total; ++i) {
                const uint32_t n = c[i];
                c[i] = static_cast<uint32_t>(generated), generated += n;
            }
        }
        written = generated < gd.room ? generated : gd.room;
        const uint32_t vpp = gs::out_vpp(l);
        if (written * vpp + st.so.vertices[0] > 0xffffffffu) return false;
        prm[gs::kWritten] = static_cast<uint32_t>(written);
        if (written && !enc::dispatch(p.b.gpu, p.cpass, *gd.kst, gd.capture, &why)) return false;
        for (uint32_t b = 0; b < st.so.nbuf; ++b) note_write(gd.kst->sbuf[gs::kCapBinding + b].vram, written * vpp * st.so.buf[b].stride);
        st.so.vertices[0] += static_cast<uint32_t>(written * vpp);
    }
    __builtin_memcpy(cpu, prm, sizeof(prm));
    // the give record once every step is queued: a submission in between would date it too early
    Give* gv = nullptr;
    for (Give& x : p.gives)
        if (x.off == off) gv = &x;
    if (!gv) return false;
    gv->compute = discard;
    if (QueryObj* q = p.prims[0]) {
        if (fixed || gd.cap) {
            q->total += generated;
        } else {
            if (!q->gpu_counts) q->losses = losses(), q->gpu_counts = true;
            gv->q = q, gv->cnt = cpu + gd.cnt_off, gv->n = gd.total, ++q->refs;
        }
    }
    if (p.prims[1]) p.prims[1]->total += written;
    if (discard) return true;
    gs_draw_state(gd, off);
    if (!(open_pass(*gd.vst) && enc::draw(p.b.gpu, p.pass, *gd.vst, gd.draw, &why))) return false;
    note_stage_writes(st, st.fs_ir, pp::kStageFs);
    return true;
}

bool draw_supported(FbDev*, const pp::State& st, const pp::Draw& d) {
    const char* why = nullptr;
    const enc::Gpu& g = g_pipe->b.gpu;
    if (st.gs) return gs_supported(st, d);
    if (st.so.nbuf && (!g_pipe->b.submit_compute || !enc::stream_out_supported(g, st, d, &why))) return false;
    return so_only(st) || enc::supported(g, st, d, &why);
}

// Stream output first as a compute launch after the open pass, which may read the buffers; primitives counted on
// the CPU, the counts depending on the draw and buffer sizes, with restart also on the indices
bool draw(FbDev*, pp::State& st, const pp::Draw& d) {
    PipeState& p = *g_pipe;
    const char* why = nullptr;
    if (st.gs) return gs_draw(st, d);
    const bool counted = st.count_prims || p.prims[0] || p.prims[1];
    if ((st.so.nbuf || counted || is_adj(d.prim) || enc::line_remap(st, d)) && d.indexed && st.ib.restart && !settle_indices(st, d))
        return false;
    enc::SoResult r;
    if (st.so.nbuf) {
        if (!p.b.submit_compute || !flush_render() || !enc::stream_out(p.b.gpu, p.cpass, st, d, r, &why)) return false;
        st.so.vertices[0] += r.vertices;
        for (uint32_t b = 0; b < st.so.nbuf; ++b) {
            const uint64_t s = st.so.buf[b].stride;
            note_write(st.so.buf[b].mem.vram + (st.so.vertices[0] - r.vertices) * s, uint64_t{r.vertices} * s);
        }
    } else if (counted && !enc::draw_prims(p.b.gpu, st, d, r.generated)) {
        return false;
    }
    if (!so_only(st) && !(open_pass(st) && enc::draw(p.b.gpu, p.pass, st, d, &why))) return false;
    if (!so_only(st)) note_stage_writes(st, st.vs_ir, 0), note_stage_writes(st, st.fs_ir, pp::kStageFs);
    if (p.prims[0]) p.prims[0]->total += r.generated;
    if (p.prims[1]) p.prims[1]->total += r.written;
    return true;
}

bool clear(FbDev*, pp::State& st, const pp::Clear& c) {
    PipeState& p = *g_pipe;
    if (p.open && enc::pass_matches(p.pass, st) && enc::pass_clear(p.pass, st, c)) return true;
    if (!flush() || !open_pass(st)) return false;
    return enc::pass_clear(p.pass, st, c);
}

// Resolves and unscaled colour copies as a pass without draws (enc::pass_blit), scaled, depth and stencil blits as
// draws (enc::pass_blit_draws), in order with the queued passes
bool blit_region(FbDev*, const pp::Surface& ds, const pp::Surface& ss, const pp::Blit& b) {
    PipeState& p = *g_pipe;
    const char* why = nullptr;
    bool empty = false;
    const bool drawn = enc::blit_needs_draws(b);
    if (!flush() || !(drawn ? enc::pass_blit_draws(p.b.gpu, p.blit_progs, ds, ss, b, p.pass, empty, &why)
                            : enc::pass_blit(ds, ss, b, p.pass, empty, &why)))
        return false;
    return empty || submit_pass(p.pass, false);
}

bool dispatch_supported(FbDev*, const pp::State& st, const pp::Dispatch& d) {
    const char* why = nullptr;
    return enc::dispatch_supported(g_pipe->b.gpu, st, d, &why);
}

bool dispatch(FbDev*, pp::State& st, const pp::Dispatch& d) {
    const char* why = nullptr;
    if (!flush_render() || !enc::dispatch(g_pipe->b.gpu, g_pipe->cpass, st, d, &why)) return false;
    note_stage_writes(st, st.cs_ir, pp::kStageCs);
    return true;
}

void wait_idle(FbDev*) {
    PipeState& p = *g_pipe;
    if (flush() && p.seq) p.b.wait(p.b.gpu.ctx, p.seq), reclaim(p.seq, Sub::kAll);
}

uint64_t fence(FbDev*) { return flush() ? g_pipe->seq : 0; }
bool fence_passed(FbDev*, uint64_t token) { return !token || g_pipe->b.passed(g_pipe->b.gpu.ctx, token); }
void hw_flush(FbDev*) { (void)flush(); }

bool pipe_write(FbDev* self, uint64_t dst, const void* data, uint32_t bytes) {
    if (!bytes) return true;
    uint8_t* p = g_pipe->b.cpu(g_pipe->b.gpu.ctx, dst);
    if (!p) return false;
    wait_idle(self);
    __builtin_memcpy(p, data, bytes);
    return true;
}

uint64_t tex_size(FbDev*, const pp::Texture& t) {
    if (const uint64_t z = enc::zs_tex_size(t)) return z;
    layout::Layout l;
    return enc::tex_layout(t, l) ? l.size : 0;
}
uint64_t tex_align(FbDev*, const pp::Texture&) { return layout::kPage; }

uint64_t zs_size(FbDev*, abi::PipeFmt f, uint32_t w, uint32_t h, uint32_t) {
    enc::ZsLayout l;
    return enc::zs_layout(f, w, h, l) ? l.size : 0;
}
uint64_t zs_align(FbDev*, abi::PipeFmt, uint32_t, uint32_t, uint32_t) { return layout::kPage; }

// CPU copies between packed rows and the depth/stencil planes, after the queued GPU work
bool zs_copy(FbDev* self, const pp::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
             uint32_t h, const uint8_t* src, uint8_t* dst) {
    enc::ZsLayout l;
    if (!(t.driver_zs ? enc::zs_layout(t.fmt, t.width, t.height, l) : enc::zs_tex_layout(t, l))) return false;
    uint8_t* image = g_pipe->b.cpu(g_pipe->b.gpu.ctx, t.mem.vram);
    if (!image) return false;
    wait_idle(self);
    return enc::zs_copy(l, t.fmt, image, layer, level, x, y, w, h, src, dst);
}

// CPU copies between packed rows and the twiddled layout, after the queued GPU work
bool tex_copy(FbDev* self, const pp::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
              uint32_t h, const uint8_t* src, uint8_t* dst) {
    fmt::Info zi;
    if (t.driver_zs || (fmt::info(t.fmt, zi) && (zi.depth || zi.stencil))) return zs_copy(self, t, level, layer, x, y, w, h, src, dst);
    layout::Layout l;
    fmt::Info fi;
    if (!enc::tex_layout(t, l) || !fmt::info(t.fmt, fi) || level >= l.levels) return false;
    uint8_t* image = g_pipe->b.cpu(g_pipe->b.gpu.ctx, t.mem.vram);
    if (!image) return false;
    wait_idle(self);
    const uint32_t bw = fi.block_w, bh = fi.block_h;
    const uint32_t xe = x / bw, ye = y / bh, we = (w + bw - 1) / bw, he = (h + bh - 1) / bh;
    if (src) layout::tile(l, image, layer, level, src, we * fi.bytes, xe, ye, we, he);
    else layout::detile(l, image, layer, level, dst, we * fi.bytes, xe, ye, we, he);
    return true;
}

QueryObj* qobj(pp::Query* q) { return reinterpret_cast<QueryObj*>(q); }
QueryObj** prims_slot(const QueryObj& o) {
    using QT = abi::PipeQueryType;
    return o.type == QT::kPrimsGenerated ? &g_pipe->prims[0] : o.type == QT::kPrimsWritten ? &g_pipe->prims[1] : nullptr;
}

uint64_t now() { return g_pipe->b.now(g_pipe->b.gpu.ctx); }

pp::Query* query_create(FbDev*, abi::PipeQueryType type, uint32_t stream) {
    using QT = abi::PipeQueryType;
    const bool timer = timer_type(type) && timers_ok();
    if (stream || (type != QT::kSamplesPassed && type != QT::kFence && type != QT::kPrimsGenerated &&
                   type != QT::kPrimsWritten && !timer))
        return nullptr;
    QueryObj* o = usr::make<QueryObj>();
    if (!o) return nullptr;
    o->type = type;
    if (timer) ++g_pipe->timers, o->timer = true;
    return reinterpret_cast<pp::Query*>(o);
}

bool query_begin(FbDev*, pp::Query* q) {
    PipeState& p = *g_pipe;
    QueryObj& o = *qobj(q);
    if (o.open || (o.type == abi::PipeQueryType::kSamplesPassed && p.active)) return false;
    if (QueryObj** pq = prims_slot(o)) {
        if (*pq) return false;
        o.open = true, *pq = &o;
        return true;
    }
    if (o.type == abi::PipeQueryType::kTimeElapsed) {
        // work before the begin is not timed
        if (p.timer || !flush() || !o.spans.push(Span{})) return false;
        if (o.spans.size() == 1 && !o.refs) o.losses = losses();
        o.open = true, p.timer = &o;
        return true;
    }
    o.open = true;
    if (o.type == abi::PipeQueryType::kSamplesPassed) {
        o.start = p.open ? enc::pass_query_boundary(p.pass) : 0;
        p.active = &o;
    }
    return true;
}

bool query_end(FbDev*, pp::Query* q) {
    PipeState& p = *g_pipe;
    QueryObj& o = *qobj(q);
    if (!o.open) return false;
    o.open = false;
    if (QueryObj** pq = prims_slot(o)) {
        *pq = nullptr;
        return true;
    }
    if (o.type == abi::PipeQueryType::kFence) {
        o.fence_flush = (p.open && (p.pass.draws || p.pass.clear)) || p.cpass.dispatches;
        o.fence = p.seq, o.losses = losses();
        return true;
    }
    if (o.type == abi::PipeQueryType::kTimeElapsed) {
        if (!flush()) o.failed = true;
        p.timer = nullptr, o.spans[o.spans.size() - 1].open = false;
        return true;
    }
    if (o.type == abi::PipeQueryType::kTimestamp) {
        // the end stamp of the last submission, the clock when it passed or there is none
        if (!flush()) return o.failed = true, false;
        if (!o.refs) o.losses = losses();
        o.fence = 0;
        for (PassRec* r : p.recs)
            if (r->seq == p.seq && r->ts) {
                if (!r->times.push(TimeSeg{&o, kEndStamp})) return o.failed = true, false;
                ++o.refs;
                return true;
            }
        if (p.seq && !p.b.passed(p.b.gpu.ctx, p.seq)) o.fence = p.seq;
        else o.total = now();
        return true;
    }
    p.active = nullptr;
    const uint32_t e = p.open ? enc::pass_query_boundary(p.pass) : 0;
    if (e > o.start) {
        if (!o.refs) o.losses = losses();
        if (!p.open_segs.push(Seg{&o, o.start, e})) return o.failed = true, false;
        ++o.refs;
    }
    return true;
}

void query_destroy(FbDev* self, pp::Query* q) {
    PipeState& p = *g_pipe;
    QueryObj* o = qobj(q);
    if (!o) return;
    if (o->open) query_end(self, q);
    for (Seg& s : p.open_segs)
        if (s.q == o) s.q = nullptr;
    for (PassRec* r : p.recs) {
        for (Seg& s : r->segs)
            if (s.q == o) s.q = nullptr;
        for (TimeSeg& t : r->times)
            if (t.q == o) t.q = nullptr;
    }
    for (Give& gv : p.gives)
        if (gv.q == o) gv.q = nullptr;
    if (o->timer) --p.timers;
    o->spans.reset();
    usr::destroy(o);
}

// The last pass with slots of o; 0 when none is left
uint64_t last_seq(const QueryObj& o) {
    uint64_t seq = 0;
    for (const PassRec* r : g_pipe->recs) {
        for (const Seg& s : r->segs)
            if (s.q == &o && r->seq > seq) seq = r->seq;
        for (const TimeSeg& t : r->times)
            if (t.q == &o && r->seq > seq) seq = r->seq;
    }
    return seq;
}

// Submissions of o not collected yet
uint32_t pending(const QueryObj& o) {
    uint32_t n = o.refs;
    for (const Span& s : o.spans) n += s.refs;
    return n;
}

QueryState query_result(FbDev*, pp::Query* q, bool wait, uint64_t& value) {
    PipeState& p = *g_pipe;
    QueryObj& o = *qobj(q);
    if (prims_slot(o)) {
        // geometry counts added once their draws passed (reclaim)
        if (o.refs) {
            if (!flush()) return QueryState::kLost;
            reclaim(0, Sub::kAll);
        }
        if (o.refs) {
            if (!wait) return QueryState::kPending;
            uint64_t seq = 0;
            for (const Give& gv : p.gives)
                if (gv.q == &o && gv.seq > seq) seq = gv.seq;
            if (seq) p.b.wait(p.b.gpu.ctx, seq);
            reclaim(0, Sub::kAll);
            if (o.refs) return QueryState::kLost;
        }
        if (o.failed || (o.gpu_counts && losses() != o.losses)) return QueryState::kLost;
        value = o.total;
        return QueryState::kReady;
    }
    if (o.type == abi::PipeQueryType::kFence) {
        if (o.fence_flush) {
            if (!flush()) return QueryState::kLost;
            o.fence = p.seq, o.fence_flush = false;
        }
        if (o.fence && !p.b.passed(p.b.gpu.ctx, o.fence)) {
            if (!wait) return QueryState::kPending;
            p.b.wait(p.b.gpu.ctx, o.fence);
        }
        if (losses() != o.losses) return QueryState::kLost;
        value = 1;
        return QueryState::kReady;
    }
    for (const Seg& s : p.open_segs)
        if (s.q == &o) {
            if (!flush_render()) return QueryState::kLost;
            break;
        }
    oq_collect();
    if (pending(o)) {
        if (!wait) return QueryState::kPending;
        if (const uint64_t seq = last_seq(o)) p.b.wait(p.b.gpu.ctx, seq);
        oq_collect();
        if (pending(o)) return QueryState::kLost;
    }
    if (o.type == abi::PipeQueryType::kTimestamp && o.fence) {
        if (!p.b.passed(p.b.gpu.ctx, o.fence)) {
            if (!wait) return QueryState::kPending;
            p.b.wait(p.b.gpu.ctx, o.fence);
        }
        o.fence = 0, o.total = now();
    }
    if (o.failed || losses() != o.losses) return QueryState::kLost;
    // closed intervals add, an open one is left for later
    uint64_t closed = 0;
    bool open = false;
    for (const Span& s : o.spans) {
        if (s.open) open = true;
        else if (s.hi > s.lo) closed += s.hi - s.lo;
    }
    if (!open) o.total += closed, o.spans.clear(), closed = 0;
    value = o.total + closed;
    return QueryState::kReady;
}

// Another backend: the memory of the previous one is gone, and the queries counting there are lost
void drop_backend_memory() {
    PipeState& p = *g_pipe;
    for (PassRec* r : p.recs) {
        for (const Seg& s : r->segs)
            if (s.q) --s.q->refs, s.q->failed = true;
        drop_times(*r);
        r->chunk = r->ts_chunk = nullptr;
        rec_free(r);
    }
    p.recs.clear();
    for (OqChunk* c : p.chunks) c->free.reset(), usr::destroy(c);
    p.chunks.clear();
    for (const Give& gv : p.gives)
        if (gv.q) --gv.q->refs, gv.q->failed = true;
    p.gives.clear();
}

} // namespace

bool attach_pipe(FbDev& dev, const Backend& b) {
    if (!b.gpu.alloc || !b.gpu.code_alloc || !b.gpu.va || !b.gpu.cpu || !b.submit || !b.passed || !b.wait || !b.cpu)
        return false;
    if (!g_pipe) {
        g_pipe = usr::make<PipeState>();
        if (!g_pipe) return false;
    }
    // the blit programs live in the previous backend's code memory
    if (g_pipe->blit_progs && g_pipe->b.gpu.ctx != b.gpu.ctx)
        enc::blit_progs_destroy(g_pipe->b.gpu, g_pipe->blit_progs), g_pipe->blit_progs = nullptr;
    if (g_pipe->b.gpu.ctx != b.gpu.ctx || g_pipe->b.mem_take != b.mem_take) drop_backend_memory();
    g_pipe->b = b;
    dev.pipe_caps = caps, dev.pipe_fmt_caps = fmt_caps;
    dev.pipe_shader_create = shader_create, dev.pipe_shader_destroy = shader_destroy;
    dev.pipe_draw = draw, dev.pipe_draw_supported = draw_supported, dev.pipe_clear = clear;
    dev.pipe_blit_region = blit_region;
    if (b.submit_compute) dev.pipe_dispatch = dispatch, dev.pipe_dispatch_supported = dispatch_supported;
    dev.hw_fence = fence, dev.hw_fence_passed = fence_passed, dev.hw_wait_idle = wait_idle, dev.hw_flush = hw_flush;
    dev.pipe_write = pipe_write, dev.pipe_2d_pitch = 16, dev.pipe_tex_linear = true;
    dev.pipe_tex_size = tex_size, dev.pipe_tex_align = tex_align, dev.pipe_tex_views = true;
    dev.pipe_zs_size = zs_size, dev.pipe_zs_align = zs_align;
    dev.pipe_tex_write = [](FbDev* self, const pp::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y,
                            uint32_t w, uint32_t h, const void* data) {
        return tex_copy(self, t, level, layer, x, y, w, h, static_cast<const uint8_t*>(data), nullptr);
    };
    dev.pipe_tex_read = [](FbDev* self, const pp::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y,
                           uint32_t w, uint32_t h, void* data) {
        return tex_copy(self, t, level, layer, x, y, w, h, nullptr, static_cast<uint8_t*>(data));
    };
    if (b.mem_take && b.mem_give && b.losses) {
        dev.pipe_query_create = query_create, dev.pipe_query_destroy = query_destroy;
        dev.pipe_query_begin = query_begin, dev.pipe_query_end = query_end, dev.pipe_query_result = query_result;
        dev.pipe_timestamp = nullptr;
        if (timers_ok()) dev.pipe_timestamp = [](FbDev*) { return now(); };
    }
    dev.pipe_native_only = true; // twiddled textures cannot be drawn in software
    return true;
}

} // namespace fb::apple_agx
