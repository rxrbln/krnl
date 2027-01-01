// gpu-srv programmable pipeline command decoding, validation and dispatch
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pnv_profile.h"
#include "gpu-srv/pipe_srv.h"
#include "gpu-srv/color_view.h"
#include "core/mem.h"
#include "core/util/sw_2d.h"
#include "core/util/sw_pipe_fixed.h"
#include "drivers/common/tnl.h"
#include "drivers/common/host_bindings.h"
#include "drivers/common/x86_simd.h"

namespace gpusrv {

uint64_t g_pipe_hw_draws = 0, g_pipe_sw_draws = 0, g_pipe_hw_dispatches = 0, g_pipe_sw_dispatches = 0;
bool g_fixed_exact_sw = false;
static uint64_t g_bo_gen = 1;

void pipe_bo_invalidated() { ++g_bo_gen; }

namespace {
bool g_wire_noticed = false;

// Software stand-ins of a hardware driver, and operations it failed, one entry per kind, operation, reason and value
struct SwReason {
    bool failed;
    const char* op;
    const char* why;
    uint32_t val;
    uint64_t count;
};
gpu::Vec<SwReason> g_sw_reasons;
constexpr char kOpShader[] = "shader", kOpDraw[] = "draw", kOpClear[] = "clear", kOpBlit[] = "blit",
               kOpQuery[] = "query", kOpDispatch[] = "dispatch", kOpMode[] = "mode", kOpCopy[] = "copy", kOpKept[] = "kept";

// Pending notices, each NUL-terminated; taken from g_notice_at on
gpu::Vec<char> g_notices;
size_t g_notice_at = 0;

bool str_eq(const char* a, const char* b) {
    while (*a && *a == *b) ++a, ++b;
    return *a == *b;
}

void app(gpu::Vec<char>& v, const char* t, bool underscores = false) {
    for (; t && *t; ++t) (void)v.push(underscores && *t == ' ' ? '_' : *t);
}

void app_u(gpu::Vec<char>& v, uint64_t n) {
    char d[20];
    uint32_t k = 0;
    do d[k++] = static_cast<char>('0' + n % 10), n /= 10;
    while (n);
    while (k) (void)v.push(d[--k]);
}

// Starts a pending notice; end_notice() terminates it.
gpu::Vec<char>& begin_notice() {
    if (g_notice_at == g_notices.size()) g_notices.clear(), g_notice_at = 0;
    return g_notices;
}
void end_notice() { (void)g_notices.push('\0'); }

// Counts a software stand-in (or a failed driver operation); the first of each reason goes to the console.
void note(const fb::FbDev* dev, bool failed, const char* op, const char* why, uint32_t val) {
    for (SwReason& r : g_sw_reasons)
        if (r.failed == failed && r.op == op && r.val == val && str_eq(r.why, why)) return (void)++r.count;
    if (!g_sw_reasons.push({failed, op, why, val, 1})) return;
    gpu::Vec<char>& n = begin_notice();
    if (op == kOpMode) app(n, "pipe: closest mode for what is missing");
    else if (op == kOpKept) app(n, "pipe: closest mode kept in hardware, software cannot draw it");
    else app(n, failed ? "pipe: failed " : "pipe: software "), app(n, op);
    app(n, " on "), app(n, dev->name ? dev->name : "driver"), app(n, ": "), app(n, why);
    if (val != fb::FbDev::kPipeNoReasonVal) (void)n.push(' '), app_u(n, val);
    end_notice();
}

void sw_used(const fb::FbDev* dev, const char* op, const char* why, uint32_t val = fb::FbDev::kPipeNoReasonVal) {
    note(dev, false, op, why, val);
}

// The reason the driver gave for its last refusal (FbDev::pipe_reason)
const char* driver_why(const fb::FbDev* dev) { return dev->pipe_reason ? dev->pipe_reason : "declined, no reason given"; }
void sw_used_driver(const fb::FbDev* dev, const char* op) { note(dev, false, op, driver_why(dev), dev->pipe_reason_val); }
void hw_failed(const fb::FbDev* dev, const char* op) { note(dev, true, op, driver_why(dev), dev->pipe_reason_val); }
// An operation that only the driver could do and has refused, or does not have
int32_t refused(const fb::FbDev* dev, const char* op, bool has) {
    if (has) return hw_failed(dev, op), abi::kErrInval;
    return note(dev, true, op, "the driver has none", fb::FbDev::kPipeNoReasonVal), abi::kErrNotImpl;
}

void reason_clear(const fb::FbDev* dev) {
    dev->pipe_reason = nullptr, dev->pipe_reason_val = fb::FbDev::kPipeNoReasonVal, dev->pipe_reason_sw = false;
}

// A driver operation that succeeded on the CPU inside the driver counts as a software stand-in as well
bool driver_ok(const fb::FbDev* dev, const char* op) {
    if (dev->pipe_reason_sw) sw_used_driver(dev, op);
    return true;
}
} // namespace

void mode_missing(const fb::FbDev* dev, const char* mode) { note(dev, false, kOpMode, mode, fb::FbDev::kPipeNoReasonVal); }

const char* pipe_take_notice() {
    if (g_notice_at >= g_notices.size()) return nullptr;
    const char* n = &g_notices[g_notice_at];
    while (g_notices[g_notice_at]) ++g_notice_at;
    ++g_notice_at;
    return n;
}

void pipe_sw_stats(gpu::Vec<char>& out) {
    for (const SwReason& r : g_sw_reasons) {
        app(out, r.failed ? " pipe_fail[" : " pipe_sw["), app(out, r.op), (void)out.push(':'), app(out, r.why, true);
        if (r.val != fb::FbDev::kPipeNoReasonVal) (void)out.push(':'), app_u(out, r.val);
        app(out, "]="), app_u(out, r.count);
    }
}

using namespace gpu;
using abi::GpuCmdOp;
using abi::kPipeNone;
using abi::PipeFmt;

namespace {

constexpr uint32_t kMaxInlineCbuf = 65536; // bytes per inline constant binding
constexpr uint32_t kMaxInstances = 1u << 24;
constexpr uint32_t kMaxShaderWireBytes = 1u << 20; // cap transient wire buffer copy in kPipeShaderCreateBo

struct ShaderObj {
    uint32_t id = 0;
    shader::Module* ir = nullptr;
    pipe::Shader* hw = nullptr;
    void* sw = nullptr;
};

// Control shader made for draws without one, for an evaluation shader and a patch size
struct PassControl {
    uint32_t tes_id = 0, vertices = 0;
    ShaderObj obj;
};

struct VbBind {
    uint32_t handle = kPipeNone, offset = 0, stride = 0, divisor = 0;
};
struct IbBind {
    uint32_t handle = kPipeNone, offset = 0, bytes = 0, restart = 0, restart_index = 0xffffffffu;
};
struct EdgeBind {
    uint32_t handle = kPipeNone, offset = 0, stride = 0;
};
struct StreamBind {
    uint32_t handle = kPipeNone, offset = 0, size = 0, stride = 0, stream = 0;
};
struct CbBind {
    uint32_t handle = kPipeNone, offset = 0, size = 0;
};
struct SbufBind {
    uint32_t handle = kPipeNone, offset = 0, size = 0;
};
struct ImgBind {
    uint32_t handle = kPipeNone, level = 0, first_layer = 0, layers = 0;
    PipeFmt fmt = PipeFmt::kNone; // access format, kNone: the image's
    bool buffer = false;          // buffer range: first_layer = byte offset, layers = texels
};

struct TexBind {
    uint32_t handle = kPipeNone, target = 0, base = 0, max = 1000, first_layer = 0, layers = 0;
    PipeFmt fmt = PipeFmt::kNone; // view format, kNone: the image's; kBuffer: the texel format
    uint32_t offset = 0, elements = 0; // kBuffer: texels of the buffer range
    uint8_t swizzle[4] = {abi::kPipeSwzR, abi::kPipeSwzG, abi::kPipeSwzB, abi::kPipeSwzA};
};

// Result = driver intervals (hw) + draws run in software or CPU-clock intervals (sw).
struct QueryObj {
    uint32_t id = 0;
    abi::PipeQueryType type = abi::PipeQueryType::kSamplesPassed;
    pipe::Query* hw = nullptr;
    uint64_t sw = 0;
    uint64_t t0 = 0; // kTimeElapsed without a driver timer: CPU clock at begin
    bool active = false;
    bool now = false; // kPipeQueryNow
    bool lost = false; // work without a driver query went with a reset
    uint32_t losses = 0; // of the client when the query began
    uint32_t stream = 0; // vertex stream of a primitive query
};

// Active query slot: one per type, behind them those of the vertex streams from 1 on
constexpr uint32_t kStreamQueries = 2, kQuerySlots = abi::kPipeQueryTypes + kStreamQueries * (shader::kMaxVertexStreams - 1);
constexpr uint32_t active_slot(abi::PipeQueryType t, uint32_t stream) {
    return stream ? abi::kPipeQueryTypes + (stream - 1) * kStreamQueries + (t == abi::PipeQueryType::kPrimsWritten) : static_cast<uint32_t>(t);
}

// Queries counting draws, whose driver intervals may be open: draws of other clients must not reach them.
using QT = abi::PipeQueryType;
constexpr bool prims_query(QT t) { return t == QT::kPrimsGenerated || t == QT::kPrimsWritten; }
constexpr bool stat_query(QT t) { return static_cast<uint32_t>(t) >= abi::kPipeQueryStatFirst; }
constexpr bool dispatch_query(QT t) { return t == QT::kCsInvocations; }
constexpr bool draw_query(QT t) { return t == QT::kSamplesPassed || prims_query(t) || (stat_query(t) && !dispatch_query(t)); }
QueryObj* g_open[kQuerySlots] = {};

float f32(uint32_t u) {
    float f;
    __builtin_memcpy(&f, &u, 4);
    return f;
}

bool finite(float f) { return f == f && f - f == 0.0f; }

float clampf(float v, float lo, float hi) { return !(v >= lo) ? lo : (v > hi ? hi : v); }

} // namespace

// kPipeCopyTexBuffer and where it goes on
struct TexCopy {
    uint8_t cmd[14 * 4];
    uint32_t layer = 0, row = 0;
    bool more = false;
};

struct PipeClient {
    pipe::State st;
    Losses* losses = nullptr;
    shader::Module* fixed_fs = nullptr;
    float fixed_env[6][4]{};
    uint32_t fixed_count = 0;
    bool fixed = false; // drives PipeLevel::kFixed
    pipe::Fixed ff;
    pipe::Draw draw;    // the fixed-function draw that is not finished
    fb::tnl::Cursor at; // where it goes on
    TexCopy copy;
    bool sw_draw = false; // resolved draw runs in software on mapped VRAM (shader beyond the hardware)
    const char* sw_why = nullptr; // why, for a hardware driver
    bool tex_views = false; // resolved textures use views or unnormalized samplers
    uint32_t cb_set[pipe::kStages] = {};  // st.cb entries resolve_stage may have filled
    uint64_t tex_set[pipe::kStages] = {}; // st.tex entries it may have filled
    static_assert(pipe::kMaxUnits < 64 && pipe::kMaxCbufs <= 32, "the masks of cb_set, tex_set and resolve_stage");
    Vec<ShaderObj> shaders;
    uint32_t shader_cache[64] = {}; // direct-mapped id -> index cache into shaders
    Vec<PassControl> pass;
    uint32_t vs_id = 0, fs_id = 0, gs_id = 0, tcs_id = 0, tes_id = 0;
    uint32_t color_h[pipe::kMaxTargets] = {}, color_level[pipe::kMaxTargets] = {}, color_layer[pipe::kMaxTargets] = {};
    PipeFmt color_fmt[pipe::kMaxTargets] = {}; // kNone: the image's
    uint32_t zs_h = kPipeNone, zs_level = 0, zs_layer = 0;
    uint32_t stencil_h = kPipeNone, stencil_level = 0, stencil_layer = 0; // kPipeNone: that of zs_h
    uint32_t empty_samples = 0; // kPipeSetTargets samples of draws without targets, 0 = unset
    VbBind vb[pipe::kMaxVertexBuffers];
    IbBind ib;
    EdgeBind edge;
    StreamBind so[abi::kPipeMaxStreamBuffers];
    uint32_t nso = 0;
    bool so_append = false;
    uint32_t so_vertices[shader::kMaxVertexStreams] = {}; // shared capture position across hardware and software draws
    Vec<pipe::StreamDecl> so_decls;
    CbBind cb[pipe::kStages][pipe::kMaxCbufs];
    Vec<uint8_t> cb_data[pipe::kStages][pipe::kMaxCbufs];
    TexBind tex[pipe::kStages][pipe::kMaxUnits];
    uint32_t cs_id = 0;
    bool sw_dispatch = false; // resolved dispatch runs in software
    SbufBind sbuf[pipe::kMaxStorageBufs];
    ImgBind img[pipe::kMaxImages];
    SbufBind gfx_sbuf[pipe::kStages][pipe::kMaxGfxStorageBufs]; // graphics stages, never the compute slots
    ImgBind gfx_img[pipe::kStages][pipe::kMaxGfxImages];
    Vec<QueryObj*> queries;
    QueryObj* active_q[kQuerySlots] = {};
    QueryObj* active(abi::PipeQueryType t, uint32_t stream = 0) const { return active_q[active_slot(t, stream)]; }
    QueryObj* samples_q() const { return active(abi::PipeQueryType::kSamplesPassed); }
    uint64_t resolved_bo_gen = 0;
    bool resolved_draw = false, resolved_indexed = false, resolved_force_sw = false, resolved_hw = false, resolved_samples_q = false;
    // FbDev::fixed_exact of the render state of gen_render and fixed_fs: false with exact_sw for a software draw
    uint32_t exact_gen = 0;
    const shader::Module* exact_fs = nullptr;
    bool exact_valid = false, exact_sw = false, batch_sw = false; // batch_sw: FbDev::fixed_batch_exact decides for each batch
    const char* exact_why = nullptr;
};

PipeClient* pipe_client_create(Losses* losses) {
    auto* pc = make<PipeClient>();
    if (pc) pc->losses = losses;
    return pc;
}

namespace {

void shader_free(fb::FbDev* dev, ShaderObj& s) {
    if (s.hw && dev->pipe_shader_destroy) dev->pipe_shader_destroy(dev, s.hw);
    if (s.sw && g_sw_backend.shader_destroy) g_sw_backend.shader_destroy(s.sw);
    destroy(s.ir);
    s = {};
}

// Shaders that queued GPU work may still execute, in the order of their tokens
struct Retired {
    uint64_t token;
    ShaderObj shader;
};
Vec<Retired> g_retired;
Vec<pipe::Query*> g_held_queries; // freed while the driver has no ring: the GPU may still write their results

// Passes with the work queued so far; 0: it was waited for
uint64_t release_token(fb::FbDev* dev) {
    if (dev->hw_lost) return kHeldToken;
    if (const uint64_t token = dev->hw_fence && dev->hw_fence_passed ? dev->hw_fence(dev) : 0) return token;
    gpu_wait_idle(dev);
    return 0;
}

void shader_retire(fb::FbDev* dev, ShaderObj& s, uint64_t token) {
    if (token && g_retired.push({token, s})) return void(s = {});
    if (token == kHeldToken) return void(s = {}); // no memory to hold it: the GPU may still read it
    if (token) gpu_wait_idle(dev);
    shader_free(dev, s);
}

ShaderObj* find_shader(PipeClient& pc, uint32_t id) {
    if (!id) return nullptr;
    const uint32_t h = id & 63u;
    const uint32_t idx = pc.shader_cache[h];
    if (idx < pc.shaders.size() && pc.shaders[idx].id == id) return &pc.shaders[idx];
    for (size_t i = 0; i < pc.shaders.size(); ++i) {
        if (pc.shaders[i].id == id) {
            pc.shader_cache[h] = static_cast<uint32_t>(i);
            return &pc.shaders[i];
        }
    }
    return nullptr;
}

// The running command is of a client that drives the fixed-function level (kPipeCapsFixed)
bool g_fixed = false;
struct FixedScope {
    bool was = g_fixed;
    explicit FixedScope(bool f) { g_fixed = f; }
    ~FixedScope() { g_fixed = was; }
};

// The driver executes the pipe commands
bool hw_mode(const fb::FbDev* dev) { return dev->pipe_draw || g_fixed; }

bool hw_compute(fb::FbDev* dev) {
    if (!dev->pipe_dispatch || !dev->pipe_caps || (!hw_mode(dev) && !dev->pipe_compute_host)) return false;
    abi::PipeCaps c{};
    dev->pipe_caps(dev, c);
    return (c.features & abi::kPipeFeatCompute) && c.max_cs_threads;
}

// Software can stand in for the GPU per operation; sw_linear() tells whether it can address the operation's memory.
bool sw_fallback(const fb::FbDev* dev) {
    return !dev->pipe_native_only && dev->pipe_draw && dev->pixels && g_sw_backend.shader_create && g_sw_backend.draw;
}

// Software reaches the driver's memory: its layouts are linear rows, or the CPU views of a vintage card (sw_layouts).
// Software stand-ins the caps promise (fallback shaders, samples queries, compute) need it.
bool sw_reaches(const fb::FbDev* dev) { return dev->sw_layouts || (!dev->color_layout && !dev->pipe_zs_size && !dev->pipe_tex_size); }

// Surfaces of textures in a driver layout (pitch 0), depth in its depth/stencil layout and tiled colour are only for the driver.
bool sw_visible(const fb::FbDev* dev, const pipe::Mem& m) {
    return !hw_mode(dev) || (m.vram <= dev->vram_bytes && m.size <= dev->vram_bytes - m.vram);
}
bool sw_binding(const fb::FbDev* dev, const pipe::Mem& m) {
    return sw_visible(dev, m) || (dev->hw_sys_cpu && dev->hw_sys_cpu(dev, m.vram, m.size));
}
bool sw_linear(const fb::FbDev* dev, const pipe::Surface& s) {
    return !s.valid() || (s.pitch && !s.driver_zs && !s.tiling && sw_visible(dev, s.mem));
}
bool sw_targets_linear(const fb::FbDev* dev, const pipe::State& st) {
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (!sw_linear(dev, st.color[i])) return false;
    return sw_linear(dev, st.zs) && sw_linear(dev, st.stencil);
}
bool sw_linear(const fb::FbDev* dev, const pipe::Texture& t) {
    return !t.driver_layout && !t.driver_zs && !t.tiling && sw_binding(dev, t.mem);
}
// Targets, and textures and images of every stage the draw runs
bool sw_linear(const fb::FbDev* dev, const pipe::State& st) {
    if (!sw_targets_linear(dev, st)) return false;
    for (uint32_t s = 0; s < pipe::kStages; ++s) {
        if (!fb::active_graphics_stage(st, s)) continue;
        for (const pipe::TexBinding& b : st.tex[s])
            if (!sw_linear(dev, b.tex)) return false;
        for (const pipe::Image& im : st.gfx_img[s])
            if (im.tex.driver_layout || !sw_binding(dev, im.tex.mem)) return false;
    }
    return true;
}

// Memory base and extent of Mem ranges as the software backend addresses them.
uint8_t* sw_base(const fb::FbDev* dev) {
    return hw_mode(dev) ? reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(dev->pixels)) : nullptr;
}
uint64_t sw_extent(const fb::FbDev* dev) { return hw_mode(dev) ? dev->vram_bytes : ~uint64_t{0}; }

bool raster_queries(const fb::FbDev* dev) {
    return !hw_mode(dev) && dev->pipe_raster && dev->pipe_query_create && dev->pipe_query_destroy &&
           dev->pipe_query_begin && dev->pipe_query_end && dev->pipe_query_result;
}

bool hw_queries(const fb::FbDev* dev) {
    return hw_mode(dev) && dev->pipe_query_create && dev->pipe_query_destroy && dev->pipe_query_begin &&
           dev->pipe_query_end && dev->pipe_query_result;
}

bool query_open(const QueryObj* q) { return q && g_open[active_slot(q->type, q->stream)] == q; }

void query_close(fb::FbDev* dev, QueryObj*& q) {
    if (q && (hw_queries(dev) || raster_queries(dev)) && !dev->hw_lost) dev->pipe_query_end(dev, q->hw);
    q = nullptr;
}

// The driver's query behind q, made when it is first needed
bool query_hw(fb::FbDev* dev, QueryObj& q) { return q.hw || (q.hw = dev->pipe_query_create(dev, q.type, q.stream)); }

// Drops the driver result; software counts restart too.
void query_reset(fb::FbDev* dev, QueryObj& q) {
    if (query_open(&q)) query_close(dev, g_open[active_slot(q.type, q.stream)]);
    if (q.hw && dev->hw_lost && g_held_queries.push(q.hw)) q.hw = nullptr;
    if (q.hw && dev->pipe_query_destroy) dev->pipe_query_destroy(dev, q.hw);
    q.hw = nullptr, q.sw = 0, q.lost = false;
}

QueryObj* find_query(PipeClient& pc, uint32_t id) {
    for (QueryObj* q : pc.queries)
        if (q->id == id) return q;
    return nullptr;
}

// Opens the driver intervals of the client's draw (dispatch) queries for hardware work; other intervals close first.
void query_for(fb::FbDev* dev, PipeClient& pc, bool (*kind)(QT), bool sw) {
    for (uint32_t i = 0; i < kQuerySlots; ++i) {
        QueryObj* q = pc.active_q[i];
        QueryObj*& open = g_open[i];
        if (open && open != q) query_close(dev, open);
        if (!q || !kind(q->type) || sw || open == q || !(hw_queries(dev) || raster_queries(dev))) continue;
        reason_clear(dev);
        if (query_hw(dev, *q) && dev->pipe_query_begin(dev, q->hw)) open = q;
        else sw_used_driver(dev, kOpQuery); // this work is not counted
    }
}

void query_for_draw(fb::FbDev* dev, PipeClient& pc) {
    query_for(dev, pc, draw_query, pc.sw_draw);
    pc.st.count_samples = query_open(pc.samples_q());
    pc.st.count_prims = pc.st.count_stats = false;
    for (const QueryObj* q : g_open) {
        pc.st.count_prims |= q && prims_query(q->type);
        pc.st.count_stats |= q && stat_query(q->type) && draw_query(q->type);
    }
}

// Software addressing of surfaces resolved now, for the whole command.
struct SwMem {
    uint8_t* base;
    uint64_t extent;
    explicit SwMem(const fb::FbDev* dev) : base(sw_base(dev)), extent(sw_extent(dev)) {}
};

// Memory range of a BO in the addressing the executing backend uses; geometry may be staged on the CPU.
// Tiled BOs have no such range.
bool bo_mem(const fb::FbDev* dev, const BoView& v, uint64_t off, uint64_t size, pipe::Mem& m, bool buffer = false) {
    if (off > v.size || size > v.size - off || v.tiled() || (buffer && !v.cpu)) return false;
    if (v.keyed && (off || size != v.size || buffer || !hw_mode(dev))) return false; // the whole texture, to the driver
    // A hardware backend staging geometry from system memory must never
    // mistake a VRAM offset for a host address (or vice versa).
    if (buffer && dev->pipe_draw && dev->pipe_buf_sys && v.in_vram) return false;
    if (hw_mode(dev) && !(buffer && (g_fixed || dev->pipe_buf_sys))) {
        if (!v.in_vram) return false;
        m = {v.vram + off, size};
    } else {
        if (!v.cpu) return false;
        m = {reinterpret_cast<uintptr_t>(v.cpu) + off, size};
    }
    return true;
}

PipeFmt legacy_fmt(const BoView& v) {
    if (v.flags & abi::kGemFlagDepth24S8) return PipeFmt::kZ24UnormS8Uint;
    if (v.flags & abi::kGemFlagDepth) return PipeFmt::kZ16Unorm;
    if (gpu::fmt2d_color(v.fmt) != PipeFmt::kNone) return gpu::fmt2d_color(v.fmt);
    if (v.bpp == 16)
        return v.tex_fmt == 2 ? PipeFmt::kB4G4R4A4Unorm : v.tex_fmt == 3 ? PipeFmt::kB5G5R5A1Unorm : PipeFmt::kB5G6R5Unorm;
    return v.bpp == 32 ? PipeFmt::kB8G8R8A8Unorm : PipeFmt::kNone;
}

// First layer and number of layers of a kPipeSetTargets layer word
uint32_t layer_range(uint32_t& layer, uint32_t slices) {
    const uint32_t n = layer == abi::kPipeAllLayers ? slices : layer >> 16 ? layer >> 16 : 1;
    layer = layer == abi::kPipeAllLayers ? 0 : layer & 0xffff;
    return n;
}

// Render or blit surface of one level and layer (array layer, cube face or 3D slice), seen as view unless kNone.
bool surface(const fb::FbDev* dev, FileId file, uint32_t handle, bool depth, uint32_t level, uint32_t layer,
             pipe::Surface& s, PipeFmt view, BoUse use) {
    BoView v;
    if (!bo_view(const_cast<fb::FbDev*>(dev), handle, file, v, use, true)) return false;
    s = {};
    if (v.tex.fmt != PipeFmt::kNone) {
        const pipe::Texture& t = v.tex;
        const pipe::FmtInfo& fi = pipe::fmt_info(t.fmt);
        const bool is3d = t.target == abi::PipeTexTarget::k3D;
        const uint32_t w = t.width >> level ? t.width >> level : 1, h = t.height >> level ? t.height >> level : 1;
        const uint32_t slices = is3d ? (t.depth >> level ? t.depth >> level : 1) : t.depth;
        const uint32_t n = layer_range(layer, slices);
        if (fi.compressed || level >= t.levels || layer >= slices || n > slices - layer) return false;
        s.layers = n;
        s.fmt = t.fmt, s.width = w, s.height = h, s.target = t.target, s.level = level, s.layer = layer;
        s.samples = t.samples;
        if (hw_mode(dev) && t.driver_layout) {
            s.tex_width = t.width, s.tex_height = t.height, s.depth = t.depth, s.levels = t.levels, s.use = t.use;
            if (!bo_mem(dev, v, 0, v.size, s.mem)) return false;
        } else if (hw_mode(dev) && t.driver_zs) {
            s.pitch = w * fi.bytes, s.driver_zs = true;
            if (!bo_mem(dev, v, 0, v.size, s.mem)) return false;
        } else {
            s.pitch = pipe::linear_pitch(t, level);
            s.sample_stride = uint64_t{s.pitch} * h;
            const uint64_t at = pipe::linear_offset(t, level, layer);
            if (slices > 1) s.layer_stride = pipe::linear_offset(t, level, 1) - pipe::linear_offset(t, level, 0);
            if (!bo_mem(dev, v, at, s.layer_stride * (s.layers - 1u) + s.sample_stride * s.samples, s.mem)) return false;
        }
    } else {
        if (level || layer_range(layer, 1) != 1 || layer) return false;
        s.fmt = legacy_fmt(v), s.width = v.width, s.height = v.height, s.pitch = v.pitch;
        s.driver_zs = bo_driver_zs(dev, v);
        if (v.tiled()) {
            if (!hw_mode(dev)) return false; // pipe_draw, or draw_tris of a fixed-function client
            s = color_surface(v.color);
        } else {
            uint64_t bytes = uint64_t{s.pitch} * s.height;
            if (s.fmt == PipeFmt::kNone || !s.pitch || bytes > v.size) return false;
            if (s.driver_zs) bytes = v.size;
            else if (!depth && dev->target_row_align > 1 && !(v.flags & abi::kGemFlagMipmap)) {
                // Keep the complete last tile row when gem_create reserved it.
                const uint64_t mask = dev->target_row_align - 1u;
                if (v.size == s.pitch * ((s.height + mask) & ~mask)) bytes = v.size;
            }
            if (!bo_mem(dev, v, 0, bytes, s.mem)) return false;
        }
    }
    if (view != PipeFmt::kNone) {
        if (!pipe::fmt_view_ok(s.fmt, view)) return false;
        if (view != s.fmt) s.storage_fmt = s.fmt;
        s.fmt = view;
    }
    return (pipe::fmt_info(s.fmt).kind == pipe::kDepth) == depth;
}

bool surface(const fb::FbDev* dev, FileId file, uint32_t handle, bool depth, uint32_t level, uint32_t layer,
             pipe::Surface& s, PipeFmt view = PipeFmt::kNone, bool attachment = false, bool linear = false) {
    const auto use = linear ? BoUse::kLinear : attachment ? BoUse::kRasterAttachment : BoUse::kGeneral;
    return surface(dev, file, handle, depth, level, layer, s, view, use);
}

// A synchronous host blit keeps neither surface bound after the call.
// Revoke the old token just like a texture upload, including when generating
// a mip level from the same object. Existing writable aliases stay untracked.
bool blit_surface(const fb::FbDev* dev, FileId file, uint32_t handle, bool depth, uint32_t level, uint32_t layer,
                  pipe::Surface& s, PipeFmt view = PipeFmt::kNone) {
    return surface(dev, file, handle, depth, level, layer, s, view, hw_mode(dev) || g_fixed ? BoUse::kGeneral : BoUse::kUpload);
}

// View target vt over n layers of a texture stored as st: same dimensionality, cubes of 6 layers.
bool view_ok(abi::PipeTexTarget st, abi::PipeTexTarget vt, uint32_t n) {
    using T = abi::PipeTexTarget;
    if (vt == T::k2DMS || vt == T::k2DMSArray) vt = vt == T::k2DMS ? T::k2D : T::k2DArray;
    if (st == T::k3D || st == T::kRect || vt == T::k3D || vt == T::kRect) return vt == st;
    if ((st == T::k1D || st == T::k1DArray) != (vt == T::k1D || vt == T::k1DArray)) return false;
    if (vt == T::k1D || vt == T::k2D) return n == 1;
    if (vt == T::kCube) return n == 6;
    return vt != T::kCubeArray || n % 6 == 0;
}

} // namespace

uint64_t zs_layout_bytes(const fb::FbDev* dev, PipeFmt fmt, uint32_t w, uint32_t h, uint32_t pitch, const PipeClient* pc) {
    if (!(hw_mode(dev) || pipe_is_fixed(pc)) || !dev->pipe_zs_size || pipe::fmt_info(fmt).kind != pipe::kDepth) return 0;
    return dev->pipe_zs_size(const_cast<fb::FbDev*>(dev), fmt, w, h, pitch);
}

uint64_t layout_align(const fb::FbDev* dev, const pipe::Texture& t) {
    auto* d = const_cast<fb::FbDev*>(dev);
    uint64_t a = 0;
    if (t.driver_layout && dev->pipe_tex_align) a = dev->pipe_tex_align(d, t);
    else if (t.driver_zs && dev->pipe_zs_align) a = dev->pipe_zs_align(d, t.fmt, t.width, t.height, t.width * pipe::fmt_info(t.fmt).bytes);
    return a & (a - 1u) ? 0u : a > 4096u ? a : 4096u;
}

uint64_t zs_layout_align(const fb::FbDev* dev, PipeFmt fmt, uint32_t w, uint32_t h, uint32_t pitch) {
    const uint64_t a = dev->pipe_zs_align ? dev->pipe_zs_align(const_cast<fb::FbDev*>(dev), fmt, w, h, pitch) : 0u;
    return a & (a - 1u) ? 0u : a > 4096u ? a : 4096u;
}

bool bo_driver_zs(const fb::FbDev* dev, const BoView& v, const PipeClient* pc) {
    if (!hw_mode(dev) && !pipe_is_fixed(pc)) return false;
    if (v.tex.fmt != PipeFmt::kNone) return v.tex.driver_zs;
    const uint64_t zb = zs_layout_bytes(dev, legacy_fmt(v), v.width, v.height, v.pitch, pc);
    return zb && zb <= v.size;
}

bool bo_driver_layout(const fb::FbDev* dev, const BoView& v, const PipeClient* pc) {
    return bo_driver_zs(dev, v, pc) || (v.tex.driver_layout && (hw_mode(dev) || pipe_is_fixed(pc)));
}

// A BO in the driver's layout as the texture hooks take it, also a depth buffer without a typed texture
static pipe::Texture driver_texture(const BoView& v) {
    pipe::Texture t = v.tex;
    if (t.fmt == PipeFmt::kNone) t.fmt = legacy_fmt(v), t.width = v.width, t.height = v.height, t.pitch = v.pitch, t.driver_zs = true;
    t.mem = {v.vram, v.size};
    return t;
}

bool bo_read_zs(fb::FbDev* dev, const BoView& v, const pipe::Rect& r, uint32_t* out, uint32_t level) {
    if (!dev->pipe_tex_read || !v.in_vram) return false;
    const pipe::Texture t = driver_texture(v);
    const uint32_t cpp = pipe::fmt_info(t.fmt).bytes;
    if ((cpp != 2 && cpp % 4) || t.samples > 1 || level >= t.levels || !dev->pipe_tex_read(dev, t, level, 0, r.x, r.y, r.w, r.h, out))
        return false;
    const auto* b = reinterpret_cast<const uint8_t*>(out);
    for (size_t i = size_t{r.w} * r.h * (cpp > 4 ? cpp / 4 : 1); i-- > 0;) // in place, from the end as 16 bits grow
        out[i] = cpp == 2 ? uint32_t{b[i * 2]} | uint32_t{b[i * 2 + 1]} << 8 : abi::rd_le32(b + i * 4);
    return true;
}

namespace {

// Formats of pipe::fmt_texture_by_caps sample and bind as images only where the pipe reports kFmtCapTexture
bool caps_texture(fb::FbDev* dev, PipeFmt f, const PipeClient* pc) {
    uint32_t c = 0;
    return !pipe::fmt_texture_by_caps(f) || (pipe_fmt_caps(dev, f, c, pc) && (c & abi::kFmtCapTexture));
}

// Images the shader declares, from the n slots bound
int32_t resolve_images(fb::FbDev* dev, FileId file, const shader::Module& m, const ImgBind* bind, pipe::Image* out, uint32_t n_slots) {
    for (uint32_t i = 0; i < n_slots; ++i) out[i] = {};
    for (const shader::Image& si : m.images) {
        if (si.unit >= n_slots) return abi::kErrInval;
        const ImgBind& b = bind[si.unit];
        if (b.handle == kPipeNone) continue;
        BoView v;
        pipe::Image& im = out[si.unit];
        if (b.buffer != (si.target == shader::TexTarget::kBuffer)) return abi::kErrInval;
        if (b.buffer) {
            if (!bo_view(dev, b.handle, file, v) || v.tex.fmt != PipeFmt::kNone ||
                !bo_mem(dev, v, b.first_layer, uint64_t{b.layers} * pipe::fmt_info(b.fmt).bytes, im.tex.mem))
                return abi::kErrInval;
            if (!caps_texture(dev, b.fmt, nullptr)) return abi::kErrNotImpl;
            im.tex.fmt = b.fmt, im.tex.target = abi::PipeTexTarget::kBuffer;
            im.tex.width = b.layers, im.tex.height = im.tex.depth = im.tex.levels = im.tex.layers = 1;
            continue;
        }
        if (!bo_view(dev, b.handle, file, v, BoUse::kGeneral, true) || v.tex.fmt == PipeFmt::kNone || v.tex.samples > 1 || b.level >= v.tex.levels ||
            !bo_mem(dev, v, 0, v.size, im.tex.mem))
            return abi::kErrInval;
        const bool is3d = v.tex.target == abi::PipeTexTarget::k3D;
        const bool slice = is3d && si.target != shader::TexTarget::k3D;
        const uint32_t depth = slice ? (v.tex.depth >> b.level ? v.tex.depth >> b.level : 1) : is3d ? 1 : v.tex.depth, first = b.first_layer;
        const uint32_t n = b.layers ? b.layers : (first < depth ? depth - first : 0);
        if (first >= depth || !n || n > depth - first) return abi::kErrInval;
        const PipeFmt f = b.fmt != PipeFmt::kNone ? b.fmt : v.tex.fmt;
        if (!pipe::fmt_view_ok(v.tex.fmt, f) || pipe::fmt_info(f).compressed || pipe::fmt_info(f).kind == pipe::kDepth)
            return abi::kErrInval;
        if (!caps_texture(dev, f, nullptr)) return abi::kErrNotImpl;
        const pipe::Mem mem = im.tex.mem;
        im.tex = v.tex;
        im.tex.mem = mem, im.tex.fmt = f, im.level = b.level;
        if (f != v.tex.fmt) im.tex.storage_fmt = v.tex.fmt;
        im.slice = slice;
        if (!is3d || slice) im.tex.first_layer = first, im.tex.layers = n;
    }
    return 0;
}

// Constant buffers and textures of stage s that module mod declares, and textures tex_used
int32_t resolve_stage(fb::FbDev* dev, PipeClient& pc, FileId file, uint32_t s, const shader::Module* mod, uint64_t tex_used = 0) {
    pipe::State& st = pc.st;
    // Only bindings the shaders declare are resolved; stale handles on unused slots are not errors.
    uint32_t cb_used = 0;
    if (mod) {
        for (const shader::ConstBuf& c : mod->cbufs)
            if (c.binding < pipe::kMaxCbufs) cb_used |= 1u << c.binding;
        for (const shader::Sampler& sm : mod->samplers)
            if (sm.unit < pipe::kMaxUnits) tex_used |= uint64_t{1} << sm.unit;
    }
    // Entries resolved before are cleared, the used ones filled: the others are still empty
    const uint32_t cb_visit = pc.cb_set[s] | cb_used;
    pc.cb_set[s] = cb_visit;
    for (uint32_t left = cb_visit; left; left &= left - 1) {
        const auto b = static_cast<uint32_t>(__builtin_ctz(left));
        pipe::CBuf& c = st.cb[s][b];
        c = {};
        const CbBind& cb = pc.cb[s][b];
        if (!(cb_used >> b & 1u)) continue;
        if (cb.handle != kPipeNone) {
            BoView v;
            if (!bo_view(dev, cb.handle, file, v) || v.high ||
                !bo_mem(dev, v, cb.offset, cb.size, c.mem, dev->pipe_buf_sys)) return abi::kErrInval;
            if (!hw_mode(dev) || dev->pipe_buf_sys) c.cpu = v.cpu + cb.offset;
            c.bytes = cb.size;
        } else if (!pc.cb_data[s][b].empty()) {
            c.cpu = pc.cb_data[s][b].data(), c.bytes = static_cast<uint32_t>(pc.cb_data[s][b].size());
        }
    }
    pc.cb_set[s] = cb_used;
    tex_used &= (uint64_t{1} << pipe::kMaxUnits) - 1;
    const uint64_t tex_visit = pc.tex_set[s] | tex_used;
    pc.tex_set[s] = tex_visit;
    for (uint64_t left = tex_visit; left; left &= left - 1) {
        const auto u = static_cast<uint32_t>(__builtin_ctzll(left));
        pipe::TexBinding& tb = st.tex[s][u];
        const TexBind& b = pc.tex[s][u];
        tb.tex = {};
        if (b.handle == kPipeNone || !(tex_used >> u & 1u)) continue;
        BoView v;
        if (b.target == static_cast<uint32_t>(abi::PipeTexTarget::kBuffer)) {
            const PipeFmt fmt = b.fmt;
            if (!bo_view(dev, b.handle, file, v) || v.tex.fmt != PipeFmt::kNone ||
                !bo_mem(dev, v, b.offset, uint64_t{b.elements} * pipe::fmt_info(fmt).bytes, tb.tex.mem))
                return abi::kErrInval;
            if (!caps_texture(dev, fmt, &pc)) return abi::kErrNotImpl;
            tb.tex.fmt = fmt, tb.tex.target = abi::PipeTexTarget::kBuffer;
            tb.tex.width = b.elements, tb.tex.height = tb.tex.depth = tb.tex.levels = tb.tex.layers = 1;
            for (uint32_t k = 0; k < 4; ++k) tb.tex.swizzle[k] = b.swizzle[k];
            continue;
        }
        const bool sw = s == pipe::kStageCs ? pc.sw_dispatch : pc.sw_draw;
        const auto use = !hw_mode(dev) && dev->pipe_raster ? BoUse::kSampler :
                         sw ? BoUse::kLinear : BoUse::kGeneral;
        if (!bo_view(dev, b.handle, file, v, use, true) || v.tex.fmt == PipeFmt::kNone ||
            !bo_mem(dev, v, 0, v.size, tb.tex.mem))
            return abi::kErrInval;
        const auto vt = static_cast<abi::PipeTexTarget>(b.target);
        const bool ms = vt == abi::PipeTexTarget::k2DMS || vt == abi::PipeTexTarget::k2DMSArray;
        const bool flat = v.tex.target == abi::PipeTexTarget::k2D || v.tex.target == abi::PipeTexTarget::k2DArray;
        if (ms ? !flat || v.tex.levels != 1 : v.tex.samples > 1) return abi::kErrInval; // one sample has both views
        const uint32_t depth = v.tex.depth, first = b.first_layer;
        const bool is3d = v.tex.target == abi::PipeTexTarget::k3D;
        const uint32_t n = is3d ? depth : (b.layers ? b.layers : (first < depth ? depth - first : 0));
        if ((is3d && (first || (b.layers && b.layers != depth))) || first >= depth || n > depth - first ||
            !view_ok(v.tex.target, vt, n))
            return abi::kErrInval;
        const pipe::Mem m = tb.tex.mem;
        pc.tex_views |= (!ms && vt != v.tex.target) || first || n != depth || st.tex[s][u].samp.unnormalized;
        const bool stencil = b.fmt == PipeFmt::kS8Uint;
        if (stencil && !pipe::fmt_has_stencil(v.tex.fmt)) return abi::kErrInval;
        if (b.fmt != PipeFmt::kNone && !stencil && !pipe::fmt_view_ok(v.tex.fmt, b.fmt)) return abi::kErrInval;
        if (!caps_texture(dev, stencil ? PipeFmt::kS8Uint : b.fmt != PipeFmt::kNone ? b.fmt : v.tex.fmt, &pc)) return abi::kErrNotImpl;
        tb.tex = v.tex;
        tb.tex.mem = m;
        if (b.fmt != PipeFmt::kNone && !stencil && b.fmt != v.tex.fmt) tb.tex.storage_fmt = v.tex.fmt, tb.tex.fmt = b.fmt;
        tb.tex.stencil = stencil;
        if (vt != v.tex.target) tb.tex.storage_target = v.tex.target;
        tb.tex.target = vt, tb.tex.first_layer = first, tb.tex.layers = n;
        for (uint32_t k = 0; k < 4; ++k) tb.tex.swizzle[k] = b.swizzle[k];
        tb.tex.base_level = b.base < v.tex.levels ? b.base : v.tex.levels - 1;
        tb.tex.max_level = b.max < v.tex.levels - 1 ? b.max : v.tex.levels - 1;
    }
    pc.tex_set[s] = tex_used;
    if (s == pipe::kStageCs) return 0;
    for (pipe::Mem& m : st.gfx_sbuf[s]) m = {};
    if (mod)
        for (const shader::StorageBuf& sb : mod->sbufs) {
            if (sb.binding >= pipe::kMaxGfxStorageBufs) return abi::kErrInval;
            const SbufBind& b = pc.gfx_sbuf[s][sb.binding];
            BoView v;
            if (b.handle == kPipeNone) continue; // reads return 0
            if (!b.size || !bo_view(dev, b.handle, file, v) || v.high || !bo_mem(dev, v, b.offset, b.size, st.gfx_sbuf[s][sb.binding]))
                return abi::kErrInval;
            st.gfx_stores |= sb.writes;
        }
    if (mod)
        for (const shader::Image& im : mod->images) st.gfx_stores |= im.writes;
    return mod ? resolve_images(dev, file, *mod, pc.gfx_img[s], st.gfx_img[s], pipe::kMaxGfxImages) : 0;
}

// Driver program of a module, or the software one; 0 or an error, after which the object is freed
int32_t shader_compile(fb::FbDev* dev, ShaderObj& obj) {
    const bool compute = obj.ir->stage == shader::Stage::kCompute;
    const bool offer = !compute || hw_compute(dev);
    if (hw_mode(dev) || (compute && offer)) {
        reason_clear(dev);
        if (!offer) dev->pipe_reason = "compute stage"; // the driver has no compute dispatch
        pipe_reap(dev, false);
        obj.hw = dev->pipe_shader_create && offer ? dev->pipe_shader_create(dev, *obj.ir) : nullptr;
        if (!obj.hw && offer && !g_retired.empty()) { // they may hold the memory it needs
            pipe_reap(dev, true);
            reason_clear(dev);
            obj.hw = dev->pipe_shader_create ? dev->pipe_shader_create(dev, *obj.ir) : nullptr;
        }
        if (!obj.hw && (!hw_mode(dev) || sw_fallback(dev)) && g_sw_backend.shader_create &&
            (obj.sw = g_sw_backend.shader_create(*obj.ir)))
            dev->pipe_shader_create ? sw_used_driver(dev, kOpShader) : sw_used(dev, kOpShader, "no driver shaders");
        if (!obj.hw && !obj.sw) return shader_free(dev, obj), abi::kErrNotImpl;
    } else if (g_sw_backend.shader_create) {
        obj.sw = g_sw_backend.shader_create(*obj.ir);
        if (!obj.sw) return shader_free(dev, obj), abi::kErrNoMem;
        if (obj.ir->stage == shader::Stage::kFragment && dev->pipe_raster && dev->pipe_shader_create &&
            dev->pipe_shader_destroy)
            obj.hw = dev->pipe_shader_create(dev, *obj.ir);
    }
    return 0;
}

// The control shader of a draw that has only an evaluation shader; nullptr: it cannot be compiled
ShaderObj* pass_control(fb::FbDev* dev, PipeClient& pc, const ShaderObj& tes) {
    for (PassControl& p : pc.pass)
        if (p.tes_id == tes.id && p.vertices == pc.st.patch_vertices) return &p.obj;
    PassControl p{tes.id, pc.st.patch_vertices, {}};
    p.obj.ir = make<shader::Module>();
    if (!p.obj.ir) return nullptr;
    if (shader::passthrough_control(*tes.ir, p.vertices, *p.obj.ir)) return shader_free(dev, p.obj), nullptr;
    if (shader_compile(dev, p.obj)) return nullptr;
    if (!pc.pass.push(p)) return shader_free(dev, p.obj), nullptr;
    return &pc.pass.back().obj;
}

// The evaluation shader goes away, and the control shaders made for it
void pass_retire(fb::FbDev* dev, PipeClient& pc, uint32_t tes_id, uint64_t token) {
    for (size_t i = pc.pass.size(); i-- > 0;) {
        if (pc.pass[i].tes_id != tes_id) continue;
        shader_retire(dev, pc.pass[i].obj, token);
        pc.pass[i] = pc.pass.back();
        pc.pass.pop();
    }
}

// Shaders of a draw; force_sw: the software programs
int32_t resolve_shaders(fb::FbDev* dev, PipeClient& pc, bool force_sw) {
    pipe::State& st = pc.st;
    ShaderObj* vs = pc.vs_id ? find_shader(pc, pc.vs_id) : nullptr;
    ShaderObj* fs = pc.fs_id ? find_shader(pc, pc.fs_id) : nullptr;
    ShaderObj* gs = pc.gs_id ? find_shader(pc, pc.gs_id) : nullptr;
    ShaderObj* tes = pc.tes_id ? find_shader(pc, pc.tes_id) : nullptr;
    ShaderObj* tcs = pc.tcs_id ? find_shader(pc, pc.tcs_id) : nullptr;
    if (!vs || (pc.fs_id && !fs) || (pc.gs_id && !gs) || (pc.tes_id && !tes) || (pc.tcs_id && (!tcs || !tes))) return abi::kErrInval;
    if (tes && !tcs && !(tcs = pass_control(dev, pc, *tes))) return abi::kErrNotImpl;
    // Without driver queries, draws of an active samples query are counted in software.
    const bool sw_query = pc.samples_q() && hw_mode(dev) && !hw_queries(dev) && sw_fallback(dev) && sw_reaches(dev);
    // Driver programs when every bound shader has one, otherwise the software programs.
    pc.sw_draw = force_sw || sw_query || !hw_mode(dev) || !vs->hw || (fs && !fs->hw) || (gs && !gs->hw) ||
                 (tes && (!tes->hw || !tcs->hw));
    // raster hooks take the software vertex programs by design
    if (dev->pipe_native_only && hw_mode(dev) && pc.sw_draw) return abi::kErrNotImpl;
    if (!force_sw)
        pc.sw_why = sw_query ? "samples query without driver queries" : !vs->hw ? "vertex shader in software"
                    : gs && !gs->hw ? "geometry shader in software" : tes && (!tes->hw || !tcs->hw) ? "tessellation in software"
                                                                                                    : "fragment shader in software";
    // software programs of shaders the driver compiled are created when a draw first needs them
    ShaderObj* const objs[5] = {vs, fs, gs, tcs, tes};
    for (ShaderObj* s : objs)
        if (pc.sw_draw && s && !s->sw && (!g_sw_backend.shader_create || !(s->sw = g_sw_backend.shader_create(*s->ir))))
            return abi::kErrNotImpl;
    auto handle = [&](ShaderObj* s) { return s ? (pc.sw_draw ? static_cast<pipe::Shader*>(s->sw) : s->hw) : nullptr; };
    st.vs = handle(vs), st.vs_ir = vs->ir;
    st.fs = handle(fs), st.fs_ir = fs ? fs->ir : nullptr;
    st.raster_fs = fs && !hw_mode(dev) ? fs->hw : nullptr;
    st.gs = handle(gs), st.gs_ir = gs ? gs->ir : nullptr;
    st.tcs = handle(tcs), st.tcs_ir = tcs ? tcs->ir : nullptr;
    st.tes = handle(tes), st.tes_ir = tes ? tes->ir : nullptr;
    return 0;
}

// Re-resolves bound handles for the dirty groups; `full` re-resolves everything.
int32_t resolve_uncached(fb::FbDev* dev, PipeClient& pc, FileId file, bool draw, bool indexed, bool force_sw, uint32_t dirty, bool full) {
    pipe::State& st = pc.st;
    const bool batch = draw && dev->pipe_raster_flush && !hw_mode(dev);
    if (full || (dirty & pipe::kDirtyTargets)) {
        for (uint32_t i = 0; i < st.ncolor; ++i) {
            st.color[i] = {};
            if (pc.color_h[i] != kPipeNone &&
                !surface(dev, file, pc.color_h[i], false, pc.color_level[i], pc.color_layer[i], st.color[i],
                         pc.color_fmt[i], batch || (!hw_mode(dev) && dev->pipe_raster_present), force_sw))
                return abi::kErrInval;
        }
        st.zs = {};
        if (pc.zs_h != kPipeNone && !surface(dev, file, pc.zs_h, true, pc.zs_level, pc.zs_layer, st.zs, PipeFmt::kNone,
                                              hw_mode(dev) ? dev->pipe_resolve_host != nullptr :
                                              batch || (dev->pipe_raster && dev->pipe_raster_clear), force_sw))
            return abi::kErrInval;
        st.stencil = {};
        if (pc.stencil_h != kPipeNone) {
            const pipe::Surface &z = st.zs, &s = st.stencil;
            if (!z.valid() || !surface(dev, file, pc.stencil_h, true, pc.stencil_level, pc.stencil_layer, st.stencil,
                                       PipeFmt::kNone, hw_mode(dev) && dev->pipe_resolve_host, force_sw) ||
                !pipe::fmt_has_stencil(s.fmt) ||
                s.width != z.width || s.height != z.height || s.samples != z.samples || s.layers != z.layers)
                return abi::kErrInval;
        }
        const uint32_t samples = pipe::target_samples(st);
        bool bound = st.zs.valid();
        for (uint32_t i = 0; i < st.ncolor; ++i) {
            if (st.color[i].valid() && st.color[i].samples != samples) return abi::kErrInval;
            bound |= st.color[i].valid();
        }
        if (st.zs.valid() && st.zs.samples != samples) return abi::kErrInval;
        if (bound && pc.empty_samples && pc.empty_samples != samples) return abi::kErrInval;
    }
    if (!draw) return 0;

    if (full || (dirty & (pipe::kDirtyShaders | pipe::kDirtyFixed))) {
        st.ff = pc.fixed ? &pc.ff : nullptr;
        if (pc.fixed)
            pc.sw_draw = false, st.vs = st.fs = st.raster_fs = st.gs = st.tcs = st.tes = nullptr,
            st.vs_ir = st.fs_ir = st.gs_ir = st.tcs_ir = st.tes_ir = nullptr;
        else if (const int32_t r = resolve_shaders(dev, pc, force_sw)) return r;
    }

    if (full || (dirty & pipe::kDirtyVertex) || pc.resolved_indexed != indexed || pc.nso != 0) {
        uint32_t vb_used = 0;
        for (uint32_t i = 0; i < st.nattrib; ++i) vb_used |= 1u << st.attrib[i].slot;
        for (uint32_t i = 0; i < pipe::kMaxVertexBuffers; ++i) {
            const VbBind& b = pc.vb[i];
            st.vb[i] = {};
            if (b.handle == kPipeNone || !(vb_used >> i & 1u)) continue;
            BoView v;
            if (!bo_view(dev, b.handle, file, v, BoUse::kGeometry) || b.offset > v.size ||
                !bo_mem(dev, v, b.offset, v.size - b.offset, st.vb[i].mem, true))
                return abi::kErrInval;
            st.vb[i].version = v.geometry_version;
            st.vb[i].stride = b.stride, st.vb[i].divisor = b.divisor;
        }
        st.ib = {};
        if (indexed) {
            BoView v;
            if (!bo_view(dev, pc.ib.handle, file, v, BoUse::kGeometry) || pc.ib.offset > v.size ||
                !bo_mem(dev, v, pc.ib.offset, v.size - pc.ib.offset, st.ib.mem, true))
                return abi::kErrInval;
            st.ib.version = v.geometry_version;
            st.ib.index_bytes = pc.ib.bytes, st.ib.restart = pc.ib.restart != 0, st.ib.restart_index = pc.ib.restart_index;
        }
        st.edge = {};
        if (pc.edge.handle != kPipeNone) {
            BoView v;
            if (!bo_view(dev, pc.edge.handle, file, v) || pc.edge.offset > v.size ||
                !bo_mem(dev, v, pc.edge.offset, v.size - pc.edge.offset, st.edge.mem, true))
                return abi::kErrInval;
            st.edge.stride = pc.edge.stride, st.edge.on = true;
        }
        st.so.append = pc.so_append;
        for (uint32_t i = 0; i < shader::kMaxVertexStreams; ++i) st.so.vertices[i] = pc.so_append ? pc.so_vertices[i] : 0;
        st.so.nbuf = pc.nso, st.so.ndecl = static_cast<uint32_t>(pc.so_decls.size()), st.so.decl = pc.so_decls.data();
        for (uint32_t i = 0; i < pc.nso; ++i) {
            BoView v;
            if (!bo_view(dev, pc.so[i].handle, file, v) || v.high || !bo_mem(dev, v, pc.so[i].offset, pc.so[i].size, st.so.buf[i].mem))
                return abi::kErrInval;
            st.so.buf[i].stride = pc.so[i].stride, st.so.buf[i].stream = pc.so[i].stream;
        }
    }

    if (full || (dirty & (pipe::kDirtyShaders | pipe::kDirtyCbufs | pipe::kDirtyTextures | pipe::kDirtyFixed))) {
        pc.tex_views = false;
        if (pc.fixed) {
            uint64_t used = 0;
            for (uint32_t u = 0; u < abi::kPipeFixedUnits; ++u)
                if (pc.ff.unit[u].flags & abi::kPipeEnvEnable) used |= uint64_t{1} << u;
            if (const int32_t r = resolve_stage(dev, pc, file, 1, nullptr, used)) return r;
            for (uint64_t m = used; m; m &= m - 1) {
                const auto u = static_cast<uint32_t>(__builtin_ctzll(m));
                const TexBind& b = pc.tex[1][u];
                if (b.handle == kPipeNone) continue;
                if (b.fmt != PipeFmt::kNone && b.fmt != st.tex[1][u].tex.fmt) return abi::kErrNotImpl;
                for (uint32_t k = 0; k < 4; ++k)
                    if (b.swizzle[k] != k) mode_missing(dev, "texture swizzle");
            }
            return pc.tex_views || st.ncolor > 1 ? abi::kErrNotImpl : 0;
        }
        st.gfx_stores = false;
        for (uint32_t s = 0; s < pipe::kGfxStages; ++s)
            if (const int32_t r = resolve_stage(dev, pc, file, s, s ? st.fs_ir : st.vs_ir)) return r;
        if (st.tes_ir) {
            if (const int32_t r = resolve_stage(dev, pc, file, pipe::kStageTcs, st.tcs_ir)) return r;
            if (const int32_t r = resolve_stage(dev, pc, file, pipe::kStageTes, st.tes_ir)) return r;
            if (!pc.tcs_id) {
                st.cb[pipe::kStageTcs][0] = {};
                st.cb[pipe::kStageTcs][0].cpu = reinterpret_cast<const uint8_t*>(st.tess_levels);
                st.cb[pipe::kStageTcs][0].bytes = sizeof(st.tess_levels);
            }
        }
        if (st.gs_ir) return resolve_stage(dev, pc, file, pipe::kStageGs, st.gs_ir);
    }
    return 0;
}

int32_t resolve(fb::FbDev* dev, PipeClient& pc, FileId file, bool draw, bool indexed = false, bool force_sw = false) {
    constexpr uint32_t kResolveDirty = pipe::kDirtyTargets | pipe::kDirtyShaders | pipe::kDirtyVertex |
                                       pipe::kDirtyCbufs | pipe::kDirtyTextures | pipe::kDirtyFixed;
    const bool sq = pc.samples_q() != nullptr;
    const uint32_t dirty = pc.st.dirty & kResolveDirty;
    const bool base_ok = draw && pc.resolved_draw && pc.resolved_force_sw == force_sw &&
                         pc.resolved_hw == hw_mode(dev) && pc.resolved_samples_q == sq &&
                         pc.resolved_bo_gen == g_bo_gen;
    if (base_ok && pc.resolved_indexed == indexed && dirty == 0 && !pc.nso) {
        return 0;
    }
    const bool full = !base_ok;
    pc.resolved_draw = false;
    // A storage binding can alias and invalidate vertex data during resolution.
    const uint64_t before = g_bo_gen;
    const int32_t r = resolve_uncached(dev, pc, file, draw, indexed, force_sw, dirty, full);
    if (r == 0 && draw) {
        pc.resolved_draw = true;
        pc.resolved_indexed = indexed;
        pc.resolved_force_sw = force_sw;
        pc.resolved_hw = hw_mode(dev);
        pc.resolved_samples_q = sq;
        pc.resolved_bo_gen = before;
    }
    return r;
}

// Built-in values and operations that take a feature of the driver
bool sems_ok(fb::FbDev* dev, const shader::Module& m) {
    if (m.stage == shader::Stage::kTessCtrl || m.stage == shader::Stage::kTessEval) {
        abi::PipeCaps c;
        pipe_caps(dev, c);
        if (!(c.features2 & abi::kPipeFeat2Tessellation) || m.patch_vertices > c.max_patch_vertices) return false;
    }
    if (const uint32_t n = m.stage == shader::Stage::kGeometry ? shader::vertex_streams(m) : 1; n > 1) {
        abi::PipeCaps c;
        pipe_caps(dev, c);
        if (n > c.max_vertex_streams) return false;
    }
    for (const shader::Inst& i : m.code) {
        if (i.op != shader::Op::kVoteAny) continue;
        abi::PipeCaps c;
        pipe_caps(dev, c);
        if (!(c.features2 & abi::kPipeFeat2GroupVote)) return false;
        break;
    }
    if (const uint32_t ops = shader::double_ops(m)) {
        abi::PipeCaps c;
        pipe_caps(dev, c);
        if (!(c.features2 & abi::kPipeFeat2Doubles)) return false;
        if (ops & shader::double_bit(shader::Op::kDFma) && !(c.features2 & abi::kPipeFeat2DoubleFma)) return false;
    }
    bool view = false, vertex = false, cull = false;
    uint32_t clip_n = 0, cull_n = 0;
    for (const shader::Io& i : m.inputs) view |= i.sem == shader::Sem::kViewport, cull |= i.sem == shader::Sem::kCullDist;
    for (const shader::Io& i : m.outputs) {
        view |= i.sem == shader::Sem::kViewport;
        vertex |= (m.stage == shader::Stage::kVertex || m.stage == shader::Stage::kTessEval) && (i.sem == shader::Sem::kViewport || i.sem == shader::Sem::kLayer);
        const uint32_t n = static_cast<uint32_t>(__builtin_popcount(i.mask & 0xfu));
        if (i.sem == shader::Sem::kClipDist) clip_n += n;
        if (i.sem == shader::Sem::kCullDist) cull = true, cull_n += n;
    }
    if (!view && !vertex && !cull) return true;
    abi::PipeCaps c;
    pipe_caps(dev, c);
    // cull distances share the 8 distances of the hardware with the clip distances
    if (cull && (!(c.features2 & abi::kPipeFeat2CullDistance) || clip_n + cull_n > 8)) return false;
    return (!view || c.features2 & abi::kPipeFeat2MultiViewport) && (!vertex || c.features2 & abi::kPipeFeat2VertexLayer);
}

// Whether kPipeSetImage slots of a stage exist; those of the compute stage are checked by its shaders
int32_t gfx_image_slot(fb::FbDev* dev, uint32_t stage, uint32_t slot) {
    if (stage == pipe::kStageCs) return 0;
    abi::PipeCaps caps;
    pipe_caps(dev, caps);
    const uint32_t n = pipe::gfx_images(caps, stage == pipe::kStageFs);
    if (!n) return abi::kErrNotImpl;
    return slot >= n || slot >= pipe::kMaxGfxImages ? abi::kErrInval : 0;
}

// Storage buffers and images of a graphics stage: below the slots of the caps, written where the stage may
bool gfx_storage_ok(fb::FbDev* dev, const shader::Module& m) {
    if (m.sbufs.empty() && m.images.empty()) return true;
    abi::PipeCaps caps;
    pipe_caps(dev, caps);
    const bool fs = m.stage == shader::Stage::kFragment;
    const bool stores = caps.features2 & (fs ? abi::kPipeFeat2FragmentStores : abi::kPipeFeat2VertexStores);
    const uint32_t bufs = pipe::gfx_storage_bufs(caps, fs), images = pipe::gfx_images(caps, fs);
    for (const shader::StorageBuf& b : m.sbufs)
        if ((b.writes && !stores) || b.binding >= bufs || b.binding >= pipe::kMaxGfxStorageBufs) return false;
    for (const shader::Image& i : m.images)
        if ((i.writes && !stores) || i.unit >= images || i.unit >= pipe::kMaxGfxImages) return false;
    return true;
}

void unbind_shader(PipeClient& pc, uint32_t id, const shader::Module* old_ir, const shader::Stage* new_stage = nullptr) {
    auto clear_slot = [&](uint32_t& slot_id, pipe::Shader*& hw, const shader::Module*& ir, shader::Stage stage) {
        if (slot_id == id) {
            if (!new_stage || *new_stage != stage) slot_id = 0;
            hw = nullptr;
            ir = nullptr;
        } else if (old_ir && ir == old_ir) {
            hw = nullptr;
            ir = nullptr;
        }
    };
    const bool was_tes = (pc.tes_id == id) || (old_ir && pc.st.tes_ir == old_ir);
    clear_slot(pc.vs_id, pc.st.vs, pc.st.vs_ir, shader::Stage::kVertex);
    clear_slot(pc.fs_id, pc.st.fs, pc.st.fs_ir, shader::Stage::kFragment);
    if (!pc.st.fs_ir) pc.st.raster_fs = nullptr;
    clear_slot(pc.gs_id, pc.st.gs, pc.st.gs_ir, shader::Stage::kGeometry);
    clear_slot(pc.tcs_id, pc.st.tcs, pc.st.tcs_ir, shader::Stage::kTessCtrl);
    clear_slot(pc.tes_id, pc.st.tes, pc.st.tes_ir, shader::Stage::kTessEval);
    if (was_tes && !pc.tcs_id) pc.st.tcs = nullptr, pc.st.tcs_ir = nullptr;
    clear_slot(pc.cs_id, pc.st.cs, pc.st.cs_ir, shader::Stage::kCompute);
    pc.resolved_draw = false;
    pc.st.dirty |= pipe::kDirtyShaders | pipe::kDirtyCompute;
}

int32_t shader_create(fb::FbDev* dev, PipeClient& pc, uint32_t id, const uint8_t* wire, uint32_t nbytes) {
    if (!id) return abi::kErrInval;
    ShaderObj obj;
    obj.id = id;
    obj.ir = make<shader::Module>();
    if (!obj.ir) return abi::kErrNoMem;
    const char* err = nullptr;
    if (!shader::deserialize(wire, nbytes, *obj.ir, &err)) {
        // a client built against other IR definitions: report it once, never interpret its modules
        uint32_t ver = shader::kWireVersion;
        if (nbytes >= 8) __builtin_memcpy(&ver, wire + 4, 4); // native-endian header (magic, version)
        if (ver != shader::kWireVersion && !g_wire_noticed) {
            g_wire_noticed = true;
            if (err) app(begin_notice(), err), end_notice();
        }
        shader_free(dev, obj);
        return abi::kErrInval;
    }
    if (!sems_ok(dev, *obj.ir)) return shader_free(dev, obj), abi::kErrNotImpl;
    if (obj.ir->stage == shader::Stage::kCompute) {
        abi::PipeCaps caps{};
        pipe_caps(dev, caps);
        const auto& m = *obj.ir;
        const uint64_t threads = uint64_t{m.local_size[0]} * m.local_size[1] * m.local_size[2];
        if (!caps.max_cs_threads || threads > caps.max_cs_threads ||
            m.local_size[0] > caps.max_cs_size_x || m.local_size[1] > caps.max_cs_size_y || m.local_size[2] > caps.max_cs_size_z ||
            m.shared_bytes > caps.max_cs_shared || m.sbufs.size() > caps.max_cs_storage_bufs || m.images.size() > caps.max_cs_images)
            return shader_free(dev, obj), abi::kErrNotImpl;
    } else if (!gfx_storage_ok(dev, *obj.ir)) {
        return shader_free(dev, obj), abi::kErrNotImpl;
    }
    if (const int32_t r = shader_compile(dev, obj)) return r;
    if (ShaderObj* old = find_shader(pc, id)) {
        const shader::Module* const old_ir = old->ir;
        const shader::Stage new_stage = obj.ir->stage;
        const uint64_t token = release_token(dev);
        pass_retire(dev, pc, id, token);
        shader_retire(dev, *old, token);
        *old = obj;
        unbind_shader(pc, id, old_ir, &new_stage);
        return 0;
    }
    constexpr size_t kMaxClientShaders = 4096u;
    if (pc.shaders.size() >= kMaxClientShaders || !pc.shaders.push(obj)) return shader_free(dev, obj), abi::kErrNoMem;
    return 0;
}

int32_t shader_destroy(fb::FbDev* dev, PipeClient& pc, uint32_t id) {
    for (size_t i = 0; i < pc.shaders.size(); ++i) {
        if (pc.shaders[i].id != id) continue;
        const shader::Module* const old_ir = pc.shaders[i].ir;
        const uint64_t token = release_token(dev);
        pass_retire(dev, pc, id, token);
        shader_retire(dev, pc.shaders[i], token);
        pc.shaders[i] = pc.shaders.back();
        pc.shaders.pop();
        unbind_shader(pc, id, old_ir);
        return 0;
    }
    return abi::kErrNoEnt;
}

// Between ranges that do not overlap, in the widest accesses that both addresses allow: every one to VRAM costs the same
void copy_bytes(volatile uint8_t* d, const volatile uint8_t* s, uint64_t n) {
    const uintptr_t differ = reinterpret_cast<uintptr_t>(d) ^ reinterpret_cast<uintptr_t>(s);
    auto run = [&]<typename T>(T) {
        using Unit [[gnu::may_alias]] = T;
        for (; n && (reinterpret_cast<uintptr_t>(d) & (sizeof(T) - 1)); --n) *d++ = *s++;
        for (; n >= sizeof(T); n -= sizeof(T), d += sizeof(T), s += sizeof(T))
            *reinterpret_cast<volatile Unit*>(d) = *reinterpret_cast<const volatile Unit*>(s);
    };
    if (!(differ & (sizeof(uintptr_t) - 1))) run(uintptr_t{});
    else if (!(differ & 3)) run(uint32_t{});
    for (; n; --n) *d++ = *s++;
}

// Ordered CPU-side write into a BO: driver queue when available, else after the GPU is idle.
bool bo_write(fb::FbDev* dev, const BoView& v, uint64_t off, const uint8_t* src, uint32_t n) {
    if (v.high) return dev->high_write && dev->high_write(dev, v.vram + off, src, n);
    if (!v.cpu) return false;
    if (hw_mode(dev) && v.in_vram && dev->pipe_write) return dev->pipe_write(dev, v.vram + off, src, n);
    if (v.in_vram) {
        if (hw_mode(dev) || !dev->pipe_raster_present || v.vram < dev->fb_bytes) {
            gpu_wait_idle(dev); // the GPU only reaches VRAM BOs
            if (dev->hw_lost) return false;
        }
        // Flush/retire any batched or in-flight GPU pass referencing this BO before CPU overwrites it.
        if (dev->pipe_discard_host) {
            dev->pipe_discard_host(dev, reinterpret_cast<uintptr_t>(v.cpu + off), n);
        }
        copy_bytes(v.cpu + off, src, n);
    } else {
        if (dev->pipe_discard_host) {
            dev->pipe_discard_host(dev, reinterpret_cast<uintptr_t>(v.cpu + off), n);
        }
        fb::simd::memcpy_fast(const_cast<uint8_t*>(v.cpu + off), src, n);
    }
    return true;
}

// The same for rows of packed bytes at destinations pitch bytes apart.
bool bo_write_rows(fb::FbDev* dev, const BoView& v, uint64_t off, uint64_t pitch, const uint8_t* src, uint32_t row, uint32_t rows) {
    if (row == pitch && uint64_t{row} * rows <= 0xffffffffu) row *= rows, rows = 1;
    if (rows > 1 && !v.high && hw_mode(dev) && v.in_vram && dev->pipe_write_rows)
        return dev->pipe_write_rows(dev, v.vram + off, pitch, src, row, rows);
    for (uint32_t r = 0; r < rows; ++r)
        if (!bo_write(dev, v, off + r * pitch, src + size_t{r} * row, row)) return false;
    return true;
}

bool color_rows(fb::FbDev* dev, const fb::ColorSurf& c, const pipe::Rect& r, uint8_t* rows, uint32_t pitch, bool write);

// Packed rows of a 2D surface; 1 bpp rows start at byte boundaries.
int32_t surface_write(fb::FbDev* dev, const BoView& v, const uint8_t* cmd, uint32_t words, const uint8_t* src) {
    auto arg = [&](uint32_t i) { return abi::rd_le32(cmd + i * 4); };
    const uint32_t x = arg(4), y = arg(5), w = arg(6), h = arg(7);
    const Fmt2dInfo& f = fmt2d(v.fmt);
    if (arg(2) || arg(3) || !w || !h || uint64_t{x} + w > v.width || uint64_t{y} + h > v.height ||
        (f.bpp < 8 && (x & 7 || (w & 7 && x + w != v.width))))
        return abi::kErrInval;
    const auto row = static_cast<uint32_t>(f.row_bytes(w)), first = static_cast<uint32_t>(uint64_t{x} * f.bpp / 8);
    if (uint64_t{row} * h > uint64_t{words - 8u} * 4u) return abi::kErrInval;
    int32_t rc;
    if (host_write_2d(dev, v, x, y, w, h, src, row, rc) && (!v.tiled() || rc != abi::kErrNotImpl)) return rc;
    if (v.tiled()) return color_rows(dev, v.color, {x, y, w, h}, const_cast<uint8_t*>(src), row, true) ? 0 : abi::kErrIo;
    if (hw_mode(dev) && v.in_vram && dev->pipe_write)
        return bo_write_rows(dev, v, uint64_t{y} * v.pitch + first, v.pitch, src, row, h) ? 0 : abi::kErrInval;
    if (!v.cpu) return abi::kErrNotImpl;
    if (v.in_vram && (hw_mode(dev) || !dev->pipe_raster_present || v.vram < dev->fb_bytes)) {
        gpu_wait_idle(dev);
        if (dev->hw_lost) return abi::kErrReset;
    }
    sw2d::copy({v.cpu, v.pitch, v.height, v.pitch, abi::Fmt2d::kA8}, first, y,
               {const_cast<uint8_t*>(src), row, h, row, abi::Fmt2d::kA8}, 0, 0, row, h);
    return 0;
}

int32_t tex_write(fb::FbDev* dev, FileId file, const uint8_t* cmd, uint32_t words, const uint8_t* src,
                  uint32_t shm_id = 0u, uint64_t shm_off = 0u) {
    auto arg = [&](uint32_t i) { return abi::rd_le32(cmd + i * 4); };
    BoView v;
    if (!bo_view(dev, arg(1), file, v, BoUse::kUpload, true)) return abi::kErrInval;
    if (v.keyed && !(hw_mode(dev) && v.tex.driver_layout)) return abi::kErrInval;
    if (v.fmt != abi::Fmt2d::kNative) return surface_write(dev, v, cmd, words, src);
    if (v.tex.fmt == PipeFmt::kNone) return abi::kErrInval;
    const pipe::Texture& t = v.tex;
    const uint32_t level = arg(2), layer = arg(3), x = arg(4), y = arg(5), w = arg(6), h = arg(7);
    if (level >= t.levels || t.samples > 1) return abi::kErrInval;
    const uint32_t lw = (t.width >> level) ? t.width >> level : 1, lh = (t.height >> level) ? t.height >> level : 1;
    const uint32_t ld = t.target == abi::PipeTexTarget::k3D ? ((t.depth >> level) ? t.depth >> level : 1) : t.depth;
    const pipe::FmtInfo& fi = pipe::fmt_info(t.fmt);
    if (layer >= ld || !w || !h || uint64_t{x} + w > lw || uint64_t{y} + h > lh) return abi::kErrInval;
    // Compressed uploads cover whole 4x4 blocks
    const uint32_t bw = fi.compressed ? 4 : 1;
    if (fi.compressed && ((x | y) & 3 || ((w & 3) && x + w != lw) || ((h & 3) && y + h != lh))) return abi::kErrInval;
    const uint64_t row = uint64_t{(w + bw - 1) / bw} * fi.bytes, rows = (h + bw - 1) / bw;
    if (row * rows > uint64_t{words - 8u} * 4u) return abi::kErrInval;
    if (hw_mode(dev) && (t.driver_layout || t.driver_zs)) { // only the driver can place texels
        if (!dev->pipe_tex_write) return abi::kErrNotImpl;
        if (!v.in_vram) return abi::kErrInval;
        pipe::Texture tt = t;
        tt.mem = {v.vram, v.size};
        reason_clear(dev);
        if (shm_id && dev->pipe_tex_write_shm &&
            dev->pipe_tex_write_shm(dev, tt, level, layer, x, y, w, h, shm_id, shm_off))
            return 0;
        return dev->pipe_tex_write(dev, tt, level, layer, x, y, w, h, src) ? 0 : refused(dev, kOpCopy, true);
    }
    const uint64_t base = pipe::linear_offset(t, level, layer);
    const uint64_t pitch = pipe::linear_pitch(t, level);
    const uint64_t off = base + uint64_t{y / bw} * pitch + uint64_t{x / bw} * fi.bytes;
    return off + (rows - 1) * pitch + row <= v.size && bo_write_rows(dev, v, off, pitch, src, static_cast<uint32_t>(row),
                                                                   static_cast<uint32_t>(rows))
               ? 0
               : abi::kErrInval;
}

int32_t buf_copy(fb::FbDev* dev, FileId file, uint32_t dh, uint32_t doff, uint32_t sh, uint32_t soff, uint32_t n) {
    BoView d, s;
    if (!bo_view(dev, dh, file, d) || !bo_view(dev, sh, file, s) || doff > d.size || n > d.size - doff ||
        soff > s.size || n > s.size - soff || d.tiled() || s.tiled())
        return abi::kErrInval;
    if (hw_mode(dev) && d.in_vram && s.in_vram && dev->pipe_copy) {
        reason_clear(dev);
        return dev->pipe_copy(dev, d.vram + doff, s.vram + soff, n) ? 0 : refused(dev, kOpCopy, true);
    }
    if (hw_mode(dev) && d.in_vram && s.in_vram && dev->pipe_copy_rows && n > 0 &&
        (d.vram + doff + n <= s.vram + soff || s.vram + soff + n <= d.vram + doff) &&
        dev->pipe_copy_rows(dev, d.vram + doff, n, s.vram + soff, n, n, 1)) return 0;
    if (dev->hw_lost) return abi::kErrReset;
    if (!d.cpu || !s.cpu) return abi::kErrNotImpl;
    if (d.in_vram || s.in_vram) gpu_wait_idle(dev);
    if (dev->hw_lost) return abi::kErrReset;
    volatile uint8_t* dp = d.cpu + doff;
    const volatile uint8_t* sp = s.cpu + soff;
    if (dp + n <= sp || sp + n <= dp) {
        copy_bytes(dp, sp, n);
    } else if (dp < sp) {
        for (uint32_t i = 0; i < n; ++i) dp[i] = sp[i];
    } else {
        for (uint32_t i = n; i-- > 0;) dp[i] = sp[i];
    }
    return 0;
}

// One row between texels of tb bytes and buffer bytes; an aspect of Z24S8 moves 3 depth bytes (fourth zeroed) or the
// stencil byte, of Z32F S8X24 the depth word or the stencil byte.
void tex_row_copy(volatile uint8_t* tp, volatile uint8_t* bp, uint64_t row, uint32_t w, uint32_t aspect, bool zs,
                  uint32_t tb, bool to_buf) {
    const uint32_t zbytes = tb == 8 ? 4 : 3, sbyte = tb == 8 ? 4 : 3;
    if (!aspect || !zs) {
        return to_buf ? copy_bytes(bp, tp, row) : copy_bytes(tp, bp, row);
    }
    for (uint32_t i = 0; i < w; ++i) {
        volatile uint8_t* t = tp + i * tb;
        if (aspect == abi::kPipeCopyStencil) {
            if (to_buf) bp[i] = t[sbyte];
            else t[sbyte] = bp[i];
        } else {
            for (uint32_t k = 0; k < zbytes; ++k) {
                if (to_buf) bp[i * 4u + k] = t[k];
                else t[k] = bp[i * 4u + k];
            }
            if (to_buf && zbytes == 3) bp[i * 4u + 3] = 0;
        }
    }
}

// Rows between ranges in VRAM by the GPU, in order with its other work; false: left to the CPU
bool gpu_copy_rows(fb::FbDev* dev, uint64_t dst, uint64_t dst_pitch, uint64_t src, uint64_t src_pitch, uint32_t row, uint32_t rows) {
    if (dst < src + (rows - 1) * src_pitch + row && src < dst + (rows - 1) * dst_pitch + row) return false;
    if (dev->pipe_copy && (rows == 1 || (row == dst_pitch && row == src_pitch)))
        return dev->pipe_copy(dev, dst, src, uint64_t{row} * rows);
    return dev->pipe_copy_rows && dev->pipe_copy_rows(dev, dst, dst_pitch, src, src_pitch, row, rows);
}

// tex_copy_buffer() for a colour BO in the driver's layout: the 2D engine, a blit, or the CPU through a view
int32_t color_copy_buffer(fb::FbDev* dev, const BoView& t, const BoView& b, TexCopy& c, uint32_t& budget, const pipe::Rect& r,
                          uint32_t boff, uint32_t row_bytes, bool to_buf) {
    if (!hw_mode(dev)) return abi::kErrInval;
    const uint32_t bytes = pipe::fmt_info(t.color.fmt).bytes, row = r.w * bytes;
    if (!c.row && b.in_vram) {
        fb::ColorSurf rows;
        rows.vram_off = b.vram + boff, rows.fmt = t.color.fmt, rows.width = r.w, rows.height = r.h, rows.pitch = row_bytes;
        rows.bytes = uint64_t{row_bytes} * (r.h - 1) + row;
        fb::ColorOp op;
        op.kind = fb::ColorOpKind::kCopy, op.bytes = bytes, op.w = r.w, op.h = r.h;
        op.dst = to_buf ? &rows : &t.color, op.src = to_buf ? &t.color : &rows;
        (to_buf ? op.sx : op.x) = r.x, (to_buf ? op.sy : op.y) = r.y;
        if (dev->color_2d && dev->color_2d(dev, op)) return 0;
        if (dev->hw_lost) return abi::kErrReset;
        constexpr uint32_t kAlign = 256; // of what every driver draws to and samples
        const bool fits = !(rows.vram_off % kAlign) && !(row_bytes % kAlign) && dev->pipe_2d_pitch && !(row_bytes % dev->pipe_2d_pitch);
        const pipe::Surface ts = color_surface(t.color), bs = color_surface(rows);
        const pipe::Rect all{0, 0, r.w, r.h};
        if (fits && dev->pipe_blit && (to_buf ? dev->pipe_blit(dev, bs, all, ts, r, abi::PipeFilter::kNearest, false, false)
                                              : dev->pipe_blit(dev, ts, r, bs, all, abi::PipeFilter::kNearest, false, false)))
            return 0;
    }
    const uint32_t cost = (row + 63) / 64;
    while (c.row < r.h) {
        if (!budget) return kPipeMore;
        const uint32_t most = budget / cost ? budget / cost : 1, n = most < r.h - c.row ? most : r.h - c.row;
        budget -= budget / cost ? n * cost : budget;
        if (b.in_vram) gpu_wait_idle(dev);
        if (dev->hw_lost) return abi::kErrReset;
        if (!color_rows(dev, t.color, {r.x, r.y + c.row, r.w, n}, b.cpu + boff + uint64_t{c.row} * row_bytes, row_bytes, !to_buf))
            return abi::kErrIo;
        c.row += n;
    }
    c.row = 0;
    return 0;
}

// Raw texel copy between a texture region and a buffer (kPipeCopyTexBuffer), from c.layer and c.row on. What the CPU
// copies is taken off budget.
int32_t tex_copy_buffer(fb::FbDev* dev, FileId file, TexCopy& c, uint32_t& budget) {
    auto arg = [&](uint32_t i) { return abi::rd_le32(c.cmd + 4 * i); };
    const uint32_t flags = arg(1), level = arg(3), layer = arg(4), x = arg(5), y = arg(6), w = arg(7), h = arg(8);
    const uint32_t layers = arg(9), boff = arg(11), row_bytes = arg(12), layer_bytes = arg(13);
    const bool to_buf = flags & abi::kPipeCopyToBuffer;
    const uint32_t aspect = flags & (abi::kPipeCopyDepth | abi::kPipeCopyStencil);
    BoView tv, bv;
    if ((flags & ~7u) || aspect == (abi::kPipeCopyDepth | abi::kPipeCopyStencil) || !w || !h || !layers ||
        !bo_view(dev, arg(2), file, tv, BoUse::kUpload, true) || !bo_view(dev, arg(10), file, bv))
        return abi::kErrInval;
    if (tv.keyed && !(hw_mode(dev) && bo_driver_layout(dev, tv))) return abi::kErrInval; // only through the driver
    const bool typed = tv.tex.fmt != PipeFmt::kNone;
    const PipeFmt fmt = typed ? tv.tex.fmt : legacy_fmt(tv);
    if (fmt == PipeFmt::kNone) return abi::kErrInval;
    const pipe::FmtInfo& fi = pipe::fmt_info(fmt);
    uint32_t lw = tv.width, lh = tv.height, slices = 1;
    if (typed) {
        const pipe::Texture& t = tv.tex;
        if (level >= t.levels || t.samples > 1) return abi::kErrInval;
        lw = t.width >> level ? t.width >> level : 1, lh = t.height >> level ? t.height >> level : 1;
        slices = t.target == abi::PipeTexTarget::k3D ? (t.depth >> level ? t.depth >> level : 1) : t.depth;
    } else if (level) {
        return abi::kErrInval;
    }
    const bool zs = pipe::fmt_has_stencil(fmt);
    if ((aspect && fi.kind != pipe::kDepth) || (aspect == abi::kPipeCopyStencil && !zs)) return abi::kErrInval;
    const uint32_t bw = fi.compressed ? 4 : 1;
    if (uint64_t{x} + w > lw || uint64_t{y} + h > lh || uint64_t{layer} + layers > slices || x % bw || y % bw ||
        (w % bw && x + w != lw) || (h % bw && y + h != lh))
        return abi::kErrInval;
    const uint32_t tb = aspect == abi::kPipeCopyStencil ? 1u : aspect == abi::kPipeCopyDepth && zs ? 4u : fi.bytes;
    const uint32_t row = (w + bw - 1) / bw * tb, trow = (w + bw - 1) / bw * fi.bytes, rows = (h + bw - 1) / bw;
    if (row_bytes < row || (layers > 1 && layer_bytes < uint64_t{row_bytes} * rows)) return abi::kErrInval;
    const uint64_t span = uint64_t{layers - 1} * layer_bytes + uint64_t{rows - 1} * row_bytes + row;
    if (boff > bv.size || span > bv.size - boff || bv.tiled()) return abi::kErrInval;
    if (!bv.cpu) return abi::kErrInval;
    if (tv.tiled()) return color_copy_buffer(dev, tv, bv, c, budget, {x, y, w, h}, boff, row_bytes, to_buf);
    const uint64_t pitch = typed ? pipe::linear_pitch(tv.tex, level) : tv.pitch;
    const bool own = hw_mode(dev) && bo_driver_layout(dev, tv);
    const bool read = to_buf || aspect; // aspect writes keep the other bits
    const pipe::Texture tt = own ? driver_texture(tv) : pipe::Texture{};
    if (own && !tv.in_vram) return abi::kErrNotImpl;
    auto buf_at = [&](uint32_t l, uint32_t r) { return boff + uint64_t{l} * layer_bytes + uint64_t{r} * row_bytes; };
    auto tex_at = [&](uint32_t l, uint32_t r) {
        return (typed ? pipe::linear_offset(tv.tex, level, layer + l) : 0) + (uint64_t{y / bw} + r) * pitch + uint64_t{x / bw} * fi.bytes;
    };
    if (!own && tex_at(layers - 1, rows - 1) + trow > tv.size) return abi::kErrInval;
    if (!own && hw_mode(dev) && tv.in_vram && bv.in_vram && !(aspect && zs) && !c.row) {
        for (; c.layer < layers; ++c.layer) {
            const uint64_t t = tv.vram + tex_at(c.layer, 0), b = bv.vram + buf_at(c.layer, 0);
            if (!(to_buf ? gpu_copy_rows(dev, b, row_bytes, t, pitch, row, rows) : gpu_copy_rows(dev, t, pitch, b, row_bytes, row, rows)))
                break;
        }
    }
    if (own && bv.in_vram && dev->pipe_tex_copy && !c.row)
        while (c.layer < layers && dev->pipe_tex_copy(dev, tt, level, layer + c.layer, {x, y, w, h}, aspect, bv.vram + buf_at(c.layer, 0), row_bytes, to_buf))
            ++c.layer;
    if (dev->hw_lost) return abi::kErrReset;
    if (c.layer == layers) return 0;
    if (own && ((!to_buf && !dev->pipe_tex_write) || (read && !dev->pipe_tex_read))) return abi::kErrNotImpl;
    const bool high = !own && tv.high;
    if (high && ((read && !dev->high_read) || (!to_buf && !dev->high_write))) return abi::kErrNotImpl;
    if (tv.in_vram || bv.in_vram) gpu_wait_idle(dev);
    if (dev->hw_lost) return abi::kErrReset;
    constexpr uint32_t kUnit = 64; // bytes that count as one vertex
    const uint32_t cost = (trow + kUnit - 1) / kUnit;
    Vec<uint8_t> packed; // Driver layouts and unmapped linear textures need staging.
    while (c.layer < layers) {
        if (!budget) return kPipeMore;
        const uint32_t most = budget / cost ? budget / cost : 1, l = c.layer, r0 = c.row;
        const uint32_t n = most < rows - r0 ? most : rows - r0, ty = y + r0 * bw, th = n * bw < h - r0 * bw ? n * bw : h - r0 * bw;
        budget -= budget / cost ? n * cost : budget;
        if ((own || high) && !packed.resize(size_t{trow} * n)) return abi::kErrNoMem;
        if (own) reason_clear(dev);
        if (own && read && !dev->pipe_tex_read(dev, tt, level, layer + l, x, ty, w, th, packed.data())) return refused(dev, kOpCopy, true);
        if (high && read) {
            const bool tight = pitch == trow && uint64_t{trow} * n <= 0xffffffffu;
            for (uint32_t r = 0; r < n; r += tight ? n : 1)
                if (!dev->high_read(dev, tv.vram + tex_at(l, r0 + r), packed.data() + size_t{r} * trow, tight ? trow * n : trow))
                    return abi::kErrIo;
        }
        for (uint32_t r = 0; r < n; ++r)
            tex_row_copy(own || high ? packed.data() + size_t{r} * trow : tv.cpu + tex_at(l, r0 + r),
                         bv.cpu + buf_at(l, r0 + r), row, w, aspect, zs, fi.bytes, to_buf);
        if (high && !to_buf && !bo_write_rows(dev, tv, tex_at(l, r0), pitch, packed.data(), trow, n)) return abi::kErrIo;
        if (own && !to_buf && !dev->pipe_tex_write(dev, tt, level, layer + l, x, ty, w, th, packed.data())) return refused(dev, kOpCopy, true);
        c.row += n;
        if (c.row == rows) c.row = 0, ++c.layer;
    }
    return 0;
}

int32_t tex_copy_turn(fb::FbDev* dev, PipeClient& pc, FileId file, uint32_t& budget) {
    const int32_t r = tex_copy_buffer(dev, file, pc.copy, budget);
    pc.copy.more = r == kPipeMore;
    return r;
}

// Rect inside the surface, computed without wrap.
bool rect_in(const pipe::Rect& r, const pipe::Surface& s) {
    return r.w && r.h && uint64_t{r.x} + r.w <= s.width && uint64_t{r.y} + r.h <= s.height;
}

// Rows of rectangle r of a tiled colour buffer from or to the CPU, pitch apart
bool color_rows(fb::FbDev* dev, const fb::ColorSurf& c, const pipe::Rect& r, uint8_t* rows, uint32_t pitch, bool write) {
    const uint32_t bpp = pipe::fmt_info(c.fmt).bytes;
    return color_pieces(dev, c, r, [&](const pipe::Rect& p) {
        ColorView v;
        if (!v.open(dev, c, p, !write)) return false;
        const uint32_t row = p.w * bpp;
        uint8_t* at = rows + size_t{p.y - r.y} * pitch + size_t{p.x - r.x} * bpp;
        for (uint32_t i = 0; i < p.h; ++i)
            write ? copy_bytes(v.at() + size_t{i} * v.pitch(), at + size_t{i} * pitch, row) : copy_bytes(at + size_t{i} * pitch, v.at() + size_t{i} * v.pitch(), row);
        return v.close(write);
    });
}

// The driver's layout of a tiled colour BO for the CPU; tiling 0 for other BOs
fb::ColorSurf bo_color(fb::FbDev* dev, FileId file, uint32_t handle) {
    BoView v;
    return bo_view(dev, handle, file, v) && v.tiled() ? v.color : fb::ColorSurf{};
}

// Blits of fixed-function cards the driver declined, by the CPU: format conversion, scaling and mirroring. Parts of
// surfaces in the driver's layout, dc and sc for tiled colour, are copied from and to it.
pipe::Texture target_texture(const pipe::Surface& s);
int32_t sw_layout_blit(fb::FbDev* dev, const pipe::Surface& ds, const fb::ColorSurf& dc, const pipe::Rect& box, const pipe::Surface& src,
                       const pipe::Blit& b);

int32_t cpu_blit(fb::FbDev* dev, const pipe::Surface& ds, const pipe::Surface& ss, const pipe::Blit& b, const fb::ColorSurf& dc,
                 const fb::ColorSurf& sc) {
    if (dev->draw_fixed) return refused(dev, kOpBlit, dev->pipe_blit);
    struct Stage {
        pipe::Surface s;
        pipe::Texture tex;
        pipe::Rect box;
        Vec<uint8_t> rows;
    } d, r;
    auto stage = [&](Stage& t, const pipe::Surface& s, const fb::ColorSurf& c, int64_t x0, int64_t y0, int64_t x1, int64_t y1) {
        t.s = s, t.box = {};
        if (s.samples > 1) return static_cast<int>(abi::kErrNotImpl);
        if (s.pitch && !s.tiling && !s.driver_zs) {
            if (!sw_visible(dev, s.mem)) return static_cast<int>(abi::kErrNotImpl);
            t.s.mem.vram += reinterpret_cast<uintptr_t>(dev->pixels);
            return 0;
        }
        if (s.tiling ? !c.tiling : (!dev->pipe_tex_read || !dev->pipe_tex_write)) return static_cast<int>(abi::kErrNotImpl);
        x0 = x0 < 0 ? 0 : x0, y0 = y0 < 0 ? 0 : y0;
        x1 = x1 > s.width ? s.width : x1, y1 = y1 > s.height ? s.height : y1;
        if (x0 >= x1 || y0 >= y1) return 1; // nothing to read or write
        t.box = {static_cast<uint32_t>(x0), static_cast<uint32_t>(y0), static_cast<uint32_t>(x1 - x0), static_cast<uint32_t>(y1 - y0)};
        t.tex = target_texture(s);
        t.s.width = t.box.w, t.s.height = t.box.h, t.s.pitch = t.box.w * pipe::fmt_info(s.fmt).bytes, t.s.tiling = 0, t.s.driver_zs = false;
        if (!t.rows.resize(size_t{t.s.pitch} * t.box.h)) return static_cast<int>(abi::kErrNoMem);
        t.s.mem = {reinterpret_cast<uintptr_t>(t.rows.data()), t.rows.size()}, t.s.sample_stride = t.rows.size();
        if (s.tiling) return color_rows(dev, c, t.box, t.rows.data(), t.s.pitch, false) ? 0 : static_cast<int>(abi::kErrIo);
        return dev->pipe_tex_read(dev, t.tex, s.level, s.layer, t.box.x, t.box.y, t.box.w, t.box.h, t.rows.data()) ? 0
                                                                                                                   : static_cast<int>(abi::kErrInval);
    };
    if (!g_sw_backend.blit_region || !dev->pixels) return abi::kErrNotImpl;
    gpu_wait_idle(dev);
    if (dev->hw_lost) return abi::kErrReset;
    auto lo = [](int32_t x, int32_t y) { return int64_t{x < y ? x : y}; };
    auto hi = [](int32_t x, int32_t y) { return int64_t{x < y ? y : x}; };
    if (b.dst[0] == b.dst[2] || b.dst[1] == b.dst[3] || b.src[0] == b.src[2] || b.src[1] == b.src[3]) return 0;
    auto staged = [&](int32_t e) {
        if (e == abi::kErrNotImpl) note(dev, true, kOpBlit, "surface out of the CPU's reach", fb::FbDev::kPipeNoReasonVal);
        return e < 0 ? e : 0;
    };
    // tiled colour in place through the access layer of the software draws, other destinations staged
    pipe::Rect box{};
    if (ds.tiling) {
        if (ds.samples > 1 || !dc.tiling) return staged(abi::kErrNotImpl);
        const int64_t x0 = b.clip.x, y0 = b.clip.y, x1 = int64_t{b.clip.x} + b.clip.w, y1 = int64_t{b.clip.y} + b.clip.h;
        if (x0 >= ds.width || y0 >= ds.height || !b.clip.w || !b.clip.h) return 0; // nothing to write
        box = {uint32_t(x0), uint32_t(y0), uint32_t((x1 < ds.width ? x1 : ds.width) - x0), uint32_t((y1 < ds.height ? y1 : ds.height) - y0)};
    } else if (const int32_t e = stage(d, ds, dc, b.clip.x, b.clip.y, int64_t{b.clip.x} + b.clip.w, int64_t{b.clip.y} + b.clip.h)) {
        return staged(e);
    }
    // one texel more than the rectangle: neighbours of linear filters
    if (const int32_t e = stage(r, ss, sc, lo(b.src[0], b.src[2]) - 1, lo(b.src[1], b.src[3]) - 1, hi(b.src[0], b.src[2]) + 1,
                                hi(b.src[1], b.src[3]) + 1))
        return staged(e);
    pipe::Blit m = b;
    m.clip.x -= d.box.x, m.clip.y -= d.box.y;
    for (uint32_t i = 0; i < 4; ++i) {
        m.dst[i] -= static_cast<int32_t>(i & 1 ? d.box.y : d.box.x);
        m.src[i] -= static_cast<int32_t>(i & 1 ? r.box.y : r.box.x);
    }
    if (ds.tiling) {
        if (const int32_t e = sw_layout_blit(dev, ds, dc, box, r.s, m)) return e;
        return dev->pipe_reason ? sw_used_driver(dev, kOpBlit) : sw_used(dev, kOpBlit, "conversion, scaling or mirroring"), 0;
    }
    if (!g_sw_backend.blit_region(nullptr, ~uint64_t{0}, d.s, r.s, m)) return abi::kErrInval;
    dev->pipe_reason ? sw_used_driver(dev, kOpBlit) : sw_used(dev, kOpBlit, "conversion, scaling or mirroring");
    return (ds.pitch && !ds.driver_zs) || dev->pipe_tex_write(dev, d.tex, ds.level, ds.layer, d.box.x, d.box.y, d.box.w, d.box.h, d.rows.data())
               ? 0
               : abi::kErrInval;
}

int32_t blit(fb::FbDev* dev, FileId file, const uint8_t* cmd) {
    auto arg = [&](uint32_t i) { return abi::rd_le32(cmd + 4 * i); };
    pipe::Surface ds, ss;
    const pipe::Rect dr{arg(4), arg(5), arg(6), arg(7)}, sr{arg(11), arg(12), arg(13), arg(14)};
    const uint32_t filter = arg(15);
    if (!blit_surface(dev, file, arg(1), false, arg(2), arg(3), ds) || !blit_surface(dev, file, arg(8), false, arg(9), arg(10), ss) ||
        ds.samples > 1 || ss.samples > 1 || !rect_in(dr, ds) || !rect_in(sr, ss) || filter > static_cast<uint32_t>(abi::PipeFilter::kLinear))
        return abi::kErrInval;
    const SwMem sm(dev);
    reason_clear(dev);
    if (hw_mode(dev) && dev->pipe_blit && dev->pipe_blit(dev, ds, dr, ss, sr, static_cast<abi::PipeFilter>(filter), false, false))
        return driver_ok(dev, kOpBlit), 0;
    // fixed-function clients, and vintage cards whose layouts the CPU reaches
    if (g_fixed || (dev->sw_layouts && hw_mode(dev) && (!sw_linear(dev, ds) || !sw_linear(dev, ss)))) {
        pipe::Blit b;
        b.dst[0] = static_cast<int32_t>(dr.x), b.dst[1] = static_cast<int32_t>(dr.y);
        b.dst[2] = static_cast<int32_t>(dr.x + dr.w), b.dst[3] = static_cast<int32_t>(dr.y + dr.h);
        b.src[0] = static_cast<int32_t>(sr.x), b.src[1] = static_cast<int32_t>(sr.y);
        b.src[2] = static_cast<int32_t>(sr.x + sr.w), b.src[3] = static_cast<int32_t>(sr.y + sr.h);
        b.clip = dr, b.filter = static_cast<abi::PipeFilter>(filter);
        return cpu_blit(dev, ds, ss, b, bo_color(dev, file, arg(1)), bo_color(dev, file, arg(8)));
    }
    if (hw_mode(dev) && (!sw_fallback(dev) || !sw_linear(dev, ds) || !sw_linear(dev, ss)))
        return refused(dev, kOpBlit, dev->pipe_blit);
    if (!g_sw_backend.blit) return abi::kErrNotImpl;
    if (hw_mode(dev)) dev->pipe_blit ? sw_used_driver(dev, kOpBlit) : sw_used(dev, kOpBlit, "no driver blits");
    gpu_wait_idle(dev);
    if (dev->hw_lost) return abi::kErrReset;
    return g_sw_backend.blit(sm.base, sm.extent, ds, dr, ss, sr, static_cast<abi::PipeFilter>(filter))
               ? 0
               : abi::kErrInval;
}

// Span of an unscaled axis, clipped to the destination and to pixels with a source texel; false when scaled.
bool unscaled_span(int32_t d0, int32_t d1, int32_t s0, int32_t s1, uint32_t clip0, uint32_t clipn, uint32_t dlim,
                   uint32_t slim, int64_t& p0, int64_t& p1, bool& mirror) {
    const int64_t dd = int64_t{d1} - d0, sd = int64_t{s1} - s0;
    if (dd != sd && dd != -sd) return false;
    mirror = dd != sd;
    p0 = d0 < d1 ? d0 : d1, p1 = d0 < d1 ? d1 : d0;
    if (p0 < clip0) p0 = clip0;
    if (p1 > int64_t{clip0} + clipn) p1 = int64_t{clip0} + clipn;
    if (p1 > dlim) p1 = dlim;
    // source texel of destination p: p + s0 - d0 unmirrored, s0 + d0 - 1 - p mirrored; pixels without one keep their value
    const int64_t l = mirror ? int64_t{s0} + d0 - slim : int64_t{d0} - s0;
    if (p0 < l) p0 = l;
    if (p1 > l + slim) p1 = l + slim;
    return true;
}

// Colour region blits through the driver's blit: unscaled spans clipped exactly with mirrored axes as flags (one
// call per row when the driver declines a vertical mirror), scaled ones when the clip keeps the whole destination.
bool driver_region_blit(fb::FbDev* dev, const pipe::Surface& ds, const pipe::Surface& ss, const pipe::Blit& b) {
    int64_t x0, x1, y0, y1;
    bool mx, my;
    if (unscaled_span(b.dst[0], b.dst[2], b.src[0], b.src[2], b.clip.x, b.clip.w, ds.width, ss.width, x0, x1, mx) &&
        unscaled_span(b.dst[1], b.dst[3], b.src[1], b.src[3], b.clip.y, b.clip.h, ds.height, ss.height, y0, y1, my)) {
        if (x0 >= x1 || y0 >= y1) return true;
        // lowest source column and row of the span; a mirrored span ends there
        const int64_t sx = mx ? b.src[0] - (x1 - b.dst[0]) : b.src[0] + (x0 - b.dst[0]);
        const int64_t sy = my ? b.src[1] - (y1 - b.dst[1]) : b.src[1] + (y0 - b.dst[1]);
        const auto w = static_cast<uint32_t>(x1 - x0), h = static_cast<uint32_t>(y1 - y0);
        const pipe::Rect dr{static_cast<uint32_t>(x0), static_cast<uint32_t>(y0), w, h};
        const pipe::Rect sr{static_cast<uint32_t>(sx), static_cast<uint32_t>(sy), w, h};
        if (dev->pipe_blit(dev, ds, dr, ss, sr, b.filter, mx, my)) return true;
        if (mx || !my) return false;
        for (uint32_t r = 0; r < h; ++r) {
            const pipe::Rect drr{dr.x, dr.y + r, w, 1}, srr{sr.x, sr.y + h - 1 - r, w, 1};
            if (!dev->pipe_blit(dev, ds, drr, ss, srr, b.filter, false, false)) return false;
        }
        return true;
    }
    auto lo_hi = [](int32_t a, int32_t z, int64_t& l, int64_t& h) { l = a < z ? a : z, h = a < z ? z : a; };
    int64_t dx0, dx1, dy0, dy1, sx0, sx1, sy0, sy1;
    lo_hi(b.dst[0], b.dst[2], dx0, dx1), lo_hi(b.dst[1], b.dst[3], dy0, dy1);
    lo_hi(b.src[0], b.src[2], sx0, sx1), lo_hi(b.src[1], b.src[3], sy0, sy1);
    if (dx0 >= dx1 || dy0 >= dy1 || sx0 >= sx1 || sy0 >= sy1 || dx0 < b.clip.x || dy0 < b.clip.y ||
        dx1 > int64_t{b.clip.x} + b.clip.w || dy1 > int64_t{b.clip.y} + b.clip.h || dx1 > ds.width || dy1 > ds.height ||
        sx0 < 0 || sy0 < 0 || sx1 > ss.width || sy1 > ss.height)
        return false;
    const pipe::Rect dr{static_cast<uint32_t>(dx0), static_cast<uint32_t>(dy0), static_cast<uint32_t>(dx1 - dx0),
                        static_cast<uint32_t>(dy1 - dy0)};
    const pipe::Rect sr{static_cast<uint32_t>(sx0), static_cast<uint32_t>(sy0), static_cast<uint32_t>(sx1 - sx0),
                        static_cast<uint32_t>(sy1 - sy0)};
    return dev->pipe_blit(dev, ds, dr, ss, sr, b.filter, (b.dst[2] < b.dst[0]) != (b.src[2] < b.src[0]),
                          (b.dst[3] < b.dst[1]) != (b.src[3] < b.src[1]));
}

int32_t blit_region(fb::FbDev* dev, FileId file, const uint8_t* cmd) {
    auto arg = [&](uint32_t i) { return abi::rd_le32(cmd + 4 * i); };
    pipe::Blit b;
    for (uint32_t i = 0; i < 4; ++i)
        b.dst[i] = static_cast<int32_t>(arg(7 + i)), b.src[i] = static_cast<int32_t>(arg(11 + i));
    b.clip = {arg(15), arg(16), arg(17), arg(18)};
    b.mask = arg(19);
    const uint32_t filter = arg(20);
    const bool zs = b.mask & (abi::kPipeBlitDepth | abi::kPipeBlitStencil);
    if (!b.mask || (b.mask & ~7u) || (zs && (b.mask & abi::kPipeBlitColor)) ||
        filter > static_cast<uint32_t>(abi::PipeFilter::kLinear))
        return abi::kErrInval;
    b.filter = static_cast<abi::PipeFilter>(filter);
    pipe::Surface ds, ss;
    const bool views = abi::gpu_cmd_words(arg(0)) >= 23;
    if (!blit_surface(dev, file, arg(1), zs, arg(2), arg(3), ds, views ? static_cast<PipeFmt>(arg(21)) : PipeFmt::kNone) ||
        !blit_surface(dev, file, arg(4), zs, arg(5), arg(6), ss, views ? static_cast<PipeFmt>(arg(22)) : PipeFmt::kNone) ||
        !rect_in(b.clip, ds) || ds.layers != 1 || ss.layers != 1)
        return abi::kErrInval;
    if ((ds.samples > 1 || ss.samples > 1) && (!pipe::unscaled(b) || (ds.samples > 1 && ss.samples > 1 && ds.samples != ss.samples)))
        return abi::kErrInval;
    // the second slice of a linear filter in z: only the software blit below reads both, all other paths the nearer one
    pipe::Surface ss1;
    float zw = 0;
    if (abi::gpu_cmd_words(arg(0)) >= 25) {
        const uint32_t wb = arg(24);
        __builtin_memcpy(&zw, &wb, 4);
        if (zs || b.filter != abi::PipeFilter::kLinear || !(zw > 0.0f && zw < 1.0f) ||
            !blit_surface(dev, file, arg(4), zs, arg(5), arg(23), ss1, views ? static_cast<PipeFmt>(arg(22)) : PipeFmt::kNone) ||
            ss1.layers != 1 || ss1.width != ss.width || ss1.height != ss.height || ss1.fmt != ss.fmt || ss1.samples != 1)
            return abi::kErrInval;
    }
    const pipe::Surface s0 = ss;
    if (zw >= 0.5f) ss = ss1;
    const SwMem sm(dev);
    reason_clear(dev);
    if (hw_mode(dev) && dev->pipe_blit_region && dev->pipe_blit_region(dev, ds, ss, b)) return driver_ok(dev, kOpBlit), 0;
    // Drivers copy the texels of one depth format as a whole
    const uint32_t aspects = abi::kPipeBlitDepth | (pipe::fmt_has_stencil(ds.fmt) ? abi::kPipeBlitStencil : 0u);
    const bool texels = ds.samples == 1 && ss.samples == 1 && (!zs || (ds.fmt == ss.fmt && (b.mask & aspects) == aspects));
    if (texels && hw_mode(dev) && dev->pipe_blit && driver_region_blit(dev, ds, ss, b)) return driver_ok(dev, kOpBlit), 0;
    if (g_fixed || (dev->sw_layouts && hw_mode(dev) && (!sw_linear(dev, ds) || !sw_linear(dev, ss))))
        return cpu_blit(dev, ds, ss, b, bo_color(dev, file, arg(1)), bo_color(dev, file, arg(4)));
    if (dev->pipe_ms_linearize && (ds.samples > 1 || ss.samples > 1) && (!sw_linear(dev, ds) || !sw_linear(dev, ss))) {
        if (!surface(dev, file, arg(1), zs, arg(2), arg(3), ds, ds.fmt, false, true) ||
            !surface(dev, file, arg(4), zs, arg(5), arg(6), ss, ss.fmt, false, true)) return abi::kErrInval;
    }
    if (hw_mode(dev) && (!sw_fallback(dev) || !sw_linear(dev, ds) || !sw_linear(dev, ss)))
        return refused(dev, kOpBlit, dev->pipe_blit);
    if (!g_sw_backend.blit_region) return abi::kErrNotImpl;
    if (hw_mode(dev)) {
        if (!dev->pipe_blit) sw_used(dev, kOpBlit, "no driver blits");
        else if (!texels) sw_used(dev, kOpBlit, "depth/stencil aspects of a blit");
        else if (dev->pipe_reason) sw_used_driver(dev, kOpBlit);
        else sw_used(dev, kOpBlit, "blit region clip or mirror"); // driver_region_blit itself declined
    }
    gpu_wait_idle(dev);
    if (dev->hw_lost) return abi::kErrReset;
    if (zw > 0.0f) ss = s0, b.src1 = &ss1, b.zw = zw;
    return g_sw_backend.blit_region(sm.base, sm.extent, ds, ss, b) ? 0 : abi::kErrInval;
}

// prim if a geometry shader with this input type takes it, another type otherwise
abi::PipePrim gs_draw_prim(shader::GsPrim in, abi::PipePrim prim) {
    using D = abi::PipePrim;
    using G = shader::GsPrim;
    const bool ok = in == G::kPoints ? prim == D::kPoints
                  : in == G::kLines ? prim == D::kLines || prim == D::kLineStrip || prim == D::kLineLoop
                  : in == G::kLinesAdj ? prim == D::kLinesAdj || prim == D::kLineStripAdj
                  : in == G::kTriangles ? prim == D::kTriangles || prim == D::kTriangleStrip || prim == D::kTriangleFan
                                        : prim == D::kTrianglesAdj || prim == D::kTriangleStripAdj;
    return ok ? prim : prim == D::kPoints ? D::kLines : D::kPoints;
}

// --- Software draws on vintage cards in the driver's layouts (fixed_exact, sw_layouts; docs/gpu-3d-interface.md) ---

// A target in the driver's layout as the texture hooks take it
pipe::Texture target_texture(const pipe::Surface& s) {
    pipe::Texture t;
    t.fmt = s.fmt, t.target = s.target, t.mem = s.mem, t.use = s.use;
    t.width = s.tex_width ? s.tex_width : s.width, t.height = s.tex_height ? s.tex_height : s.height;
    t.depth = s.tex_width ? s.depth : 1, t.levels = s.tex_width ? s.levels : 1;
    s.driver_zs ? (void)(t.driver_zs = true, t.pitch = s.pitch) : (void)(t.driver_layout = true);
    return t;
}

// Rows of a driver-layout target the CPU writes in place: the level's view, offsets from pixels; depth of the driver's
// layout in its own encoding (TexelView::codec), or in the words of s.fmt when a view of driver_zs depth has none
bool target_view(fb::FbDev* dev, const pipe::Surface& s, pipe::TexelView& v) {
    if ((s.pitch && !s.driver_zs) || !dev->cpu_tex_view || !dev->cpu_tex_view(dev, target_texture(s), s.level, v)) return false;
    const uint32_t bpp = v.codec ? 4u : pipe::fmt_info(s.fmt).bytes;
    const uint64_t end = v.off + v.slice * s.layer + uint64_t{v.pitch} * (s.height - 1) + uint64_t{s.width} * bpp;
    return !v.texel && v.pitch && (v.codec || v.fmt == s.fmt) && end <= dev->vram_bytes;
}

void end_views(fb::FbDev* dev) {
    if (dev->cpu_views_end) dev->cpu_views_end(dev);
}

// Why software cannot reach a target, nullptr when it can: linear surfaces and driver layouts with a view in place, tiled
// colour through the driver's view, other layouts through pipe_tex_read and pipe_tex_write
const char* sw_target_why(fb::FbDev* dev, const pipe::Surface& s, const fb::ColorSurf& c) {
    if (!s.valid()) return nullptr;
    const uint32_t need = abi::kFmtCapRender;
    if (s.samples > 1) return "multisampled target in a driver layout";
    if (s.layers > 1) return "layered target in a driver layout";
    if (!g_sw_backend.fmt_caps || (g_sw_backend.fmt_caps(s.fmt) & need) != need) return "target format without software";
    if (s.tiling) return c.tiling && dev->color_cpu_begin ? nullptr : "tiled colour without CPU view";
    pipe::TexelView v;
    if (s.driver_zs || !s.pitch)
        return target_view(dev, s, v) || (s.driver_zs && dev->pipe_zs_words) || (dev->pipe_tex_read && dev->pipe_tex_write)
                   ? nullptr
                   : "target layout without CPU access";
    return sw_visible(dev, s.mem) ? nullptr : "target without CPU mapping";
}

// Why software cannot sample a texture, nullptr when it can: in place in the driver's layout (cpu_tex_view, a view per
// level to views, all with rows or all decoding texels) or linear in mapped memory
const char* sw_texture_why(fb::FbDev* dev, const pipe::Texture& t, Vec<pipe::TexelView>* views) {
    if (!t.driver_layout)
        return t.driver_zs ? "texture in the driver's depth layout" : t.tiling ? "tiled texture" : sw_binding(dev, t.mem) ? nullptr : "texture without CPU mapping";
    if (!dev->cpu_tex_view) return "texture layout without CPU view";
    bool decode = false;
    for (uint32_t l = 0; l < t.levels; ++l) {
        pipe::TexelView v;
        if (!dev->cpu_tex_view(dev, t, l, v)) return "texture level without CPU view";
        if (l && (v.texel != nullptr) != decode) return "texture levels of rows and of decoded texels";
        decode = v.texel != nullptr;
        if (v.codec) return "texture in a depth encoding of the driver";
        if (!v.texel && (!v.pitch || !g_sw_backend.fmt_caps || !(g_sw_backend.fmt_caps(v.fmt) & abi::kFmtCapFilter))) return "texture format without software";
        if (views && !views->push(v)) return "out of memory";
    }
    return nullptr;
}

bool zs_writes(const pipe::State& st) { return st.ds.depth_write || (st.ds.stencil && (st.ds.front.writemask || st.ds.back.writemask)); }
// A draw reads or writes depth and stencil only with one of their tests (GL 2.1 4.1.6: no depth writes without the test)
bool zs_used(const pipe::State& st) { return st.ds.depth_test || st.ds.stencil || st.ds.bounds; }

// A CPU address of memory the GPU addresses
uintptr_t cpu_at(fb::FbDev* dev, const pipe::Mem& m) {
    if (sw_visible(dev, m)) return reinterpret_cast<uintptr_t>(dev->pixels) + m.vram;
    return dev->hw_sys_cpu ? reinterpret_cast<uintptr_t>(dev->hw_sys_cpu(dev, m.vram, m.size)) : 0;
}

// A scissor within box
pipe::Rect scissor_in(bool en, const pipe::Rect& s, const pipe::Rect& box) {
    if (!en) return box;
    const uint64_t x0 = s.x > box.x ? s.x : box.x, y0 = s.y > box.y ? s.y : box.y;
    const uint64_t sx1 = uint64_t{s.x} + s.w, sy1 = uint64_t{s.y} + s.h, bx1 = uint64_t{box.x} + box.w, by1 = uint64_t{box.y} + box.h;
    const uint64_t x1 = sx1 < bx1 ? sx1 : bx1, y1 = sy1 < by1 ? sy1 : by1;
    return x0 < x1 && y0 < y1 ? pipe::Rect{uint32_t(x0), uint32_t(y0), uint32_t(x1 - x0), uint32_t(y1 - y0)} : pipe::Rect{};
}

// The memory of one software draw: the targets within box as the CPU reaches them (in place, the driver's view of tiled
// colour, or staged in rows for this draw), the textures in place. Nothing is kept after the draw.
struct SwLayouts {
    static constexpr uint32_t kTargets = pipe::kMaxTargets + 2; // colours, depth, separate stencil
    enum Kind : uint8_t { kNone, kLinear, kView, kHeld, kStaged, kWords }; // kWords: depth staged in the driver's words
    ColorView cv; // of the held target, open during the draw
    int32_t held = -1;
    Kind kind[kTargets] = {};
    pipe::TexelView tv[kTargets];
    Vec<uint8_t> rows[kTargets];
    Vec<pipe::TexelView> views;
    bool asked = false; // cpu_tex_view was asked, cpu_views_end follows
    const pipe::DepthCodec* zc = nullptr; // of kWords
    pipe::State* keep = nullptr; // run(): the caller's state for the pieces after the first
    const pipe::Rect* whole = nullptr; // run() cutting: staged rows hold all of this box, read once and written once
    bool staged_once = false;          // they were read by the first piece, with the views of targets and textures
    Kind once[kTargets] = {};          // the kinds of its targets
    bool zs_use = true;                // run(): the ops reach depth and stencil, else those not in place are left out
    uint32_t view_at[pipe::kStages][pipe::kMaxUnits] = {}; // of each unit's levels in views

    static const pipe::Surface& target(const pipe::State& st, uint32_t i) {
        static const pipe::Surface none{};
        return i < pipe::kMaxTargets ? (i < st.ncolor ? st.color[i] : none) : i == pipe::kMaxTargets ? st.zs : st.stencil;
    }
    static pipe::Surface& target(pipe::State& st, uint32_t i) {
        return i < pipe::kMaxTargets ? st.color[i] : i == pipe::kMaxTargets ? st.zs : st.stencil;
    }

    // Staged rows reach from x 0 to the end of box: the software pipe takes no more of a target than its pitch holds
    static uint32_t stage_pitch(const pipe::Surface& t, const pipe::Rect& box) { return (box.x + box.w) * pipe::fmt_info(t.fmt).bytes; }

    // Box of a tiled colour target and rows of pitch bytes, box.x in them
    static bool tiled_rows(fb::FbDev* dev, const fb::ColorSurf& c, const pipe::Rect& box, uint8_t* r, uint32_t pitch, bool back) {
        return color_rows(dev, c, box, r + box.x * pipe::fmt_info(c.fmt).bytes, pitch, back);
    }
    static void rows_copy(uint8_t* a, uint32_t ap, uint8_t* b, uint32_t bp, size_t row, uint32_t h, bool to_a) {
        for (uint32_t y = 0; y < h; ++y) to_a ? __builtin_memcpy(a + size_t{y} * ap, b + size_t{y} * bp, row) : __builtin_memcpy(b + size_t{y} * bp, a + size_t{y} * ap, row);
    }
    // Tight rows of the driver's copy hooks to rows of pitch bytes from box.x on, in place, and back
    static void rows_spread(uint8_t* r, uint32_t pitch, const pipe::Rect& box, uint32_t bpp, bool spread) {
        const size_t row = size_t{box.w} * bpp;
        for (uint32_t i = 0; i < box.h; ++i) {
            const uint32_t y = spread ? box.h - 1 - i : i;
            uint8_t *tight = r + y * row, *wide = r + size_t{y} * pitch + size_t{box.x} * bpp;
            spread ? __builtin_memmove(wide, tight, row) : __builtin_memmove(tight, wide, row);
        }
    }

    // s, a copy of st: its targets and the textures of units (per stage) where the CPU addresses them, nullptr; else why
    // not, and release() follows. colors: the ColorSurf of tiled colour targets. piece: box lies in one tile of the
    // driver's views, the held target stays in place in rows of any pitch.
    const char* open(fb::FbDev* dev, const pipe::State& st, pipe::State& s, const pipe::Rect& box, const fb::ColorSurf* colors,
                     const uint64_t* units, bool targets = true, bool piece = false) {
        const uintptr_t vram = reinterpret_cast<uintptr_t>(dev->pixels);
        const bool empty = !box.w || !box.h, again = staged_once; // again: a later piece, the first one's views and rows
        held = -1;
        for (Kind& k : kind) k = kNone;
        // staged first: the driver's single view stays free for the held target
        for (uint32_t i = 0; targets && i < kTargets; ++i) {
            const pipe::Surface& t = target(st, i);
            if (!t.valid() || ((empty || (i >= pipe::kMaxTargets && !zs_use)) && (t.tiling || t.driver_zs || !t.pitch))) continue;
            if (t.tiling && held < 0) {
                held = static_cast<int32_t>(i), kind[i] = kHeld;
                continue;
            }
            if (!t.tiling && !t.driver_zs && t.pitch) {
                kind[i] = kLinear;
                continue;
            }
            if (again) {
                kind[i] = once[i];
                continue;
            }
            asked |= !t.tiling;
            if (!t.tiling && target_view(dev, t, tv[i])) {
                kind[i] = kView;
                continue;
            }
            if (const char* why = stage(dev, t, whole ? *whole : box, colors, i)) return why;
        }
        if (whole && !staged_once) staged_once = true, __builtin_memcpy(once, kind, sizeof(once));
        if (held >= 0 && !cv.open(dev, colors[held], box, true)) return held = -1, "no CPU view of tiled colour";
        // a copy in video memory of rows too short: staged instead
        if (held >= 0 && !piece && cv.pitch() < stage_pitch(target(st, held), box)) {
            const uint32_t i = held, bpp = pipe::fmt_info(colors[i].fmt).bytes;
            held = -1;
            if (!rows[i].resize(size_t{stage_pitch(target(st, i), box)} * (box.h + 1) + 2 * bpp)) return "out of memory";
            rows_copy(cv.at(), cv.pitch(), rows[i].data() + box.x * bpp, stage_pitch(target(st, i), box), size_t{box.w} * bpp, box.h, false);
            (void)cv.close(false);
            kind[i] = kStaged;
        }
        // pixel (0, 0) of a target at its place; outside box only for staged and held targets, which scissor keeps
        for (uint32_t i = 0; targets && i < kTargets; ++i) {
            const pipe::Surface& t = target(st, i);
            if (!t.valid()) continue;
            pipe::Surface& to = target(s, i);
            to = t;
            const uint32_t bpp = pipe::fmt_info(t.fmt).bytes;
            const pipe::Rect& sb = whole ? *whole : box; // of staged rows
            uintptr_t at = 0;
            uint32_t pitch = t.pitch;
            switch (kind[i]) {
            case kNone: at = vram + t.mem.vram; break; // no pixel in box: never accessed
            case kLinear: at = cpu_at(dev, t.mem); break;
            case kView: at = vram + tv[i].off + tv[i].slice * t.layer, pitch = tv[i].pitch, to.codec = tv[i].codec; break;
            case kHeld: at = reinterpret_cast<uintptr_t>(cv.origin()), pitch = cv.pitch(), to.tile_view = piece; break;
            case kStaged:
                pitch = stage_pitch(t, sb);
                at = reinterpret_cast<uintptr_t>(rows[i].data()) - uint64_t{sb.y} * pitch;
                break;
            case kWords:
                pitch = (sb.x + sb.w) * 4u, to.codec = zc;
                at = reinterpret_cast<uintptr_t>(rows[i].data()) - uint64_t{sb.y} * pitch;
                break;
            }
            if (!at) return "target without CPU mapping";
            if (kind[i] == kLinear) {
                to.mem.vram = at;
                continue;
            }
            to.mem = {at, uint64_t{pitch} * (t.height - 1) + uint64_t{t.width} * (to.codec ? 4u : bpp)};
            to.pitch = pitch, to.tiling = 0, to.driver_zs = false, to.sample_stride = to.mem.size;
        }
        // views for every level first, then pointers into them; asked once while run() cuts
        if (!again) views.clear();
        for (uint32_t g = 0; g < pipe::kStages; ++g)
            for (uint64_t left = units[g]; left; left &= left - 1) {
                const auto u = static_cast<uint32_t>(__builtin_ctzll(left));
                const pipe::Texture& t = st.tex[g][u].tex;
                pipe::Texture& to = s.tex[g][u].tex;
                if (!again) {
                    view_at[g][u] = static_cast<uint32_t>(views.size());
                    asked |= t.driver_layout;
                    if (const char* why = sw_texture_why(dev, t, &views)) return why;
                }
                to = t;
                if (t.driver_layout) to.mem = {vram, dev->vram_bytes}, to.driver_layout = false;
                else if (!(to.mem.vram = cpu_at(dev, t.mem))) return "texture without CPU mapping";
            }
        for (uint32_t g = 0; g < pipe::kStages; ++g)
            for (uint64_t left = units[g]; left; left &= left - 1) {
                const auto u = static_cast<uint32_t>(__builtin_ctzll(left));
                s.tex[g][u].views = st.tex[g][u].tex.driver_layout ? views.data() + view_at[g][u] : nullptr;
            }
        return nullptr;
    }

    // Box of target i to rows, a row and two pixels more for quads at an odd edge of the target
    const char* stage(fb::FbDev* dev, const pipe::Surface& t, const pipe::Rect& box, const fb::ColorSurf* colors, uint32_t i) {
        if (i == pipe::kMaxTargets && t.driver_zs && dev->pipe_zs_words) {
            const uint32_t wp = (box.x + box.w) * 4u;
            if (!rows[i].resize(size_t{wp} * (box.h + 1) + 8)) return "out of memory";
            if (!(zc = dev->pipe_zs_words(dev, target_texture(t), box.x, box.y, box.w, box.h, reinterpret_cast<uint32_t*>(rows[i].data()), false)))
                return "reading depth words of the driver";
            rows_spread(rows[i].data(), wp, box, 4, true);
            kind[i] = kWords;
            return nullptr;
        }
        const uint32_t bpp = pipe::fmt_info(t.fmt).bytes, pitch = stage_pitch(t, box);
        if (!rows[i].resize(size_t{pitch} * (box.h + 1) + 2 * bpp)) return "out of memory";
        if (t.tiling) {
            if (!tiled_rows(dev, colors[i], box, rows[i].data(), pitch, false)) return "reading tiled colour";
        } else {
            if (!dev->pipe_tex_read(dev, target_texture(t), t.level, t.layer, box.x, box.y, box.w, box.h, rows[i].data()))
                return "reading a target in the driver's layout";
            rows_spread(rows[i].data(), pitch, box, bpp, true);
        }
        kind[i] = kStaged;
        return nullptr;
    }

    // After a refused open: the views closed, nothing written
    void release(fb::FbDev* dev) {
        if (asked) end_views(dev);
        asked = false;
        if (held >= 0) (void)cv.close(false);
        held = -1;
    }

    // What the draw wrote back into the driver's layouts; false: some of it did not get there
    bool close(fb::FbDev* dev, const pipe::State& st, const pipe::Rect& box, const fb::ColorSurf* colors, bool zs) {
        if (asked && !whole) end_views(dev), asked = false; // run() ends the views of all pieces
        bool ok = held < 0 || cv.close(true);
        held = -1;
        return (whole || put(dev, st, box, colors, zs, kind)) && ok; // run() puts all pieces at once
    }

    // Staged rows of targets of kinds k back to the driver's layouts, the CPU's writes noted
    bool put(fb::FbDev* dev, const pipe::State& st, const pipe::Rect& box, const fb::ColorSurf* colors, bool zs, const Kind* k) {
        bool ok = true;
        for (uint32_t i = 0; i < kTargets; ++i) {
            const pipe::Surface& t = target(st, i);
            if (!t.valid() || (i >= pipe::kMaxTargets && !zs)) continue;
            if (k[i] == kStaged && t.tiling) {
                ok &= tiled_rows(dev, colors[i], box, rows[i].data(), stage_pitch(t, box), true);
            } else if (k[i] == kStaged) {
                rows_spread(rows[i].data(), stage_pitch(t, box), box, pipe::fmt_info(t.fmt).bytes, false);
                ok &= dev->pipe_tex_write(dev, target_texture(t), t.level, t.layer, box.x, box.y, box.w, box.h, rows[i].data());
            } else if (k[i] == kWords) {
                rows_spread(rows[i].data(), (box.x + box.w) * 4u, box, 4, false);
                ok &= dev->pipe_zs_words(dev, target_texture(t), box.x, box.y, box.w, box.h, reinterpret_cast<uint32_t*>(rows[i].data()), true) != nullptr;
            }
            else if ((k[i] == kLinear || k[i] == kView) && dev->pipe_cpu_wrote)
                dev->pipe_cpu_wrote(dev, t.mem.vram, t.mem.size);
        }
        return ok;
    }

    // Tile widths in pixels at which run() cuts box: one per tiled colour target, none when one of them has no whole,
    // even tile
    static uint32_t cut_widths(const fb::FbDev* dev, const pipe::State& st, const pipe::Rect& box, uint32_t* w) {
        uint32_t n = 0;
        if (!box.w || !box.h) return 0;
        for (uint32_t i = 0; i < st.ncolor; ++i) {
            const pipe::Surface& t = st.color[i];
            if (!t.valid() || !t.tiling) continue;
            if (!(w[n] = view_tile_px(dev, pipe::fmt_info(t.fmt).bytes))) return 0;
            ++n;
        }
        return n;
    }

    // box of a tiled colour target is not within one tile of the driver's in-place views
    static bool across_tiles(const fb::FbDev* dev, const pipe::State& st, const pipe::Rect& box) {
        if (!dev->view_tile_w || !dev->view_tile_h || !box.w || !box.h) return false;
        for (uint32_t i = 0; i < st.ncolor; ++i) {
            const pipe::Surface& t = st.color[i];
            const uint64_t b = pipe::fmt_info(t.fmt).bytes;
            if (t.valid() && t.tiling && (box.x * b / dev->view_tile_w != ((box.x + box.w) * b - 1) / dev->view_tile_w ||
                                          box.y / dev->view_tile_h != (box.y + box.h - 1) / dev->view_tile_h))
                return true;
        }
        return false;
    }

    // op(s, first) over box, piece by piece inside one tile of the driver's in-place views (FbDev::view_tile_w) when
    // tiled colour is drawn, else at once: s is the caller's state with the targets of the piece and its scissors cut
    // to the piece; op may change s. Returns why the first piece was refused (nothing written), else nullptr; ok: of
    // the ops, back: what they wrote got into the driver's layouts. use: the ops read or write depth or stencil, else
    // those in the driver's layouts are neither read nor written; zs: the ops write them.
    template <class Op>
    const char* run(fb::FbDev* dev, const pipe::State& st, pipe::State& s, const pipe::Rect& box, const fb::ColorSurf* colors,
                    const uint64_t* units, bool use, bool zs, Op op, bool& ok, bool& back) {
        // effects beyond the pixels would repeat per piece
        if ((st.gfx_stores || st.so.nbuf) && across_tiles(dev, st, box)) return "shader stores or stream output across tiles of the CPU's views";
        uint32_t w[pipe::kMaxTargets], pieces = 0;
        const uint32_t n = cut_widths(dev, st, box, w);
        if (n) view_pieces(dev, box, w, n, [&](const pipe::Rect&) { return ++pieces, true; });
        if (pieces > 1 && !keep && !(keep = make<pipe::State>())) return "out of memory";
        if (pieces > 1) *keep = s, whole = &box, staged_once = false;
        zs_use = use;
        ok = back = true;
        const char* why = nullptr;
        bool first = true;
        view_pieces(dev, box, w, n, [&](const pipe::Rect& p) {
            if (!first) s = *keep;
            if (const char* no = open(dev, st, s, p, colors, units, true, n != 0)) {
                release(dev);
                first ? (void)(why = no) : (void)(back = false);
                return false;
            }
            if (n) { // scissors of the caller within the piece
                const pipe::State& was = pieces > 1 ? *keep : s;
                s.scissor = scissor_in(was.scissor_en, was.scissor, p), s.scissor_en = true;
                for (uint32_t i = 1; i < s.views; ++i) {
                    const pipe::View& v = was.more_views[i - 1];
                    s.more_views[i - 1].scissor = scissor_in(v.scissor_en, v.scissor, p), s.more_views[i - 1].scissor_en = true;
                }
            }
            ok &= op(s, first);
            back &= close(dev, st, p, colors, zs);
            first = false;
            return true;
        });
        // views asked once, staged rows read once and written once: what the pieces drew, also when a later piece was refused
        if (asked) end_views(dev), asked = false;
        if (whole && !first) back &= put(dev, st, box, colors, zs, once);
        whole = nullptr, staged_once = false, zs_use = true;
        return why;
    }
};

// Where the triangles of a software draw go, for fixed_sw_tris
struct FixedSwDraw {
    fb::ColorSurf color; // of a tiled colour target
    uint32_t units = 0;
    const char* why = nullptr;
    pipe::State st; // scratch
    SwLayouts mem;
};
FixedSwDraw* g_fixed_sw = nullptr;

// Why software cannot draw st, nullptr when it reaches every target and texture
const char* fixed_sw_why(fb::FbDev* dev, const pipe::State& st, const fb::ColorSurf& color) {
    const uint32_t units = fb::tnl::tex_units(st);
    // software has the texture environments, not fragment programs of the client
    if (st.fs_ir) return "fragment program of the client";
    if (st.ncolor > 1) return "more than one colour target";
    if (st.stencil.valid()) return "separate stencil buffer";
    if (!gpu::sw::sw_pipe_fixed_ok(st, units)) return "fixed-function state without software";
    const char* why = st.ncolor ? sw_target_why(dev, st.color[0], color) : nullptr;
    if (!why) why = sw_target_why(dev, st.zs, {});
    for (uint32_t u = 0; !why && u < abi::kPipeFixedUnits; ++u)
        if (units >> u & 1) why = sw_texture_why(dev, st.tex[1][u].tex, nullptr);
    end_views(dev);
    return why ? why : g_fixed_sw || (g_fixed_sw = make<FixedSwDraw>()) ? nullptr : "out of memory";
}

// Where a draw of st goes: kSw the software pipe (the driver draws it in a closest mode and software reaches all
// memory), kBatch the software pipe for the batches FbDev::fixed_batch_exact refuses, kHw draw_tris
enum class FixedRoute { kHw, kSw, kBatch };
// kept: why software cannot draw a state the driver approximates (or checks per batch), which stays in hardware
FixedRoute fixed_sw_check(fb::FbDev* dev, const pipe::State& st, const fb::ColorSurf& color, const char*& why, const char*& kept) {
    kept = nullptr;
    // batches are in host order, the software pipe reads little-endian
    if (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__ || !g_fixed_exact_sw || !dev->fixed_exact || !dev->pixels || !g_sw_backend.draw)
        return FixedRoute::kHw;
    reason_clear(dev);
    dev->fixed_batch_check = false;
    if (dev->fixed_exact(dev, st)) {
        if (!dev->fixed_batch_exact || !dev->fixed_batch_check) return FixedRoute::kHw;
        kept = fixed_sw_why(dev, st, color);
        return kept ? FixedRoute::kHw : FixedRoute::kBatch;
    }
    why = driver_why(dev);
    kept = fixed_sw_why(dev, st, color);
    return kept ? FixedRoute::kHw : FixedRoute::kSw;
}

// fixed_sw_check for pc's draw, kept per render state
bool fixed_sw(fb::FbDev* dev, PipeClient& pc, FileId file) {
    pipe::State& st = pc.st;
    if (!dev->fixed_exact || !g_fixed_exact_sw) return pc.exact_valid = pc.batch_sw = false;
    if (pc.exact_valid && pc.exact_gen == st.gen_render && pc.exact_fs == st.fs_ir) return pc.exact_sw;
    pc.exact_valid = true, pc.exact_gen = st.gen_render, pc.exact_fs = st.fs_ir;
    const fb::ColorSurf color = st.ncolor ? bo_color(dev, file, pc.color_h[0]) : fb::ColorSurf{};
    const char* kept;
    const FixedRoute r = fixed_sw_check(dev, st, color, pc.exact_why, kept);
    if (kept) note(dev, false, kOpKept, kept, fb::FbDev::kPipeNoReasonVal); // once per render state
    pc.batch_sw = r == FixedRoute::kBatch;
    return pc.exact_sw = r == FixedRoute::kSw;
}

// A box in whole quads: the software pipe reads the 2x2 pixels of a quad at once
pipe::Rect quad_box(int64_t x0, int64_t y0, int64_t x1, int64_t y1, uint32_t w, uint32_t h) {
    if (x0 >= x1 || y0 >= y1) return {};
    x0 &= ~int64_t{1}, y0 &= ~int64_t{1}, x1 = (x1 + 1) & ~int64_t{1}, y1 = (y1 + 1) & ~int64_t{1};
    x1 = x1 < w ? x1 : w, y1 = y1 < h ? y1 : h;
    return {uint32_t(x0), uint32_t(y0), uint32_t(x1 - x0), uint32_t(y1 - y0)};
}

// draw_tris of the software draws: the batch with the state of the draw, the box it covers staged for the CPU
bool fixed_sw_tris(fb::FbDev* dev, const pipe::State& st, const fb::tnl::Batch& b) {
    FixedSwDraw& f = *g_fixed_sw;
    ++g_pipe_sw_draws;
    const pipe::Surface none{}, &color = st.ncolor ? st.color[0] : none, &zs = st.zs;
    uint32_t w = color.valid() ? color.width : ~0u, h = color.valid() ? color.height : ~0u;
    if (zs.valid()) w = w < zs.width ? w : zs.width, h = h < zs.height ? h : zs.height;
    if (!b.verts || w == ~0u) return true;
    // the pixels the triangles can reach, one more for rounding
    float lo[2] = {1e30f, 1e30f}, hi[2] = {-1e30f, -1e30f};
    for (uint32_t i = 0; i < b.verts; ++i) {
        const fb::tnl::Vertex& v = b.vertex(i);
        lo[0] = v.x < lo[0] ? v.x : lo[0], hi[0] = v.x > hi[0] ? v.x : hi[0];
        lo[1] = v.y < lo[1] ? v.y : lo[1], hi[1] = v.y > hi[1] ? v.y : hi[1];
    }
    int64_t x0 = static_cast<int64_t>(clampf(lo[0] - 1.0f, 0.0f, float(w))), y0 = static_cast<int64_t>(clampf(lo[1] - 1.0f, 0.0f, float(h)));
    int64_t x1 = static_cast<int64_t>(clampf(hi[0] + 2.0f, 0.0f, float(w))), y1 = static_cast<int64_t>(clampf(hi[1] + 2.0f, 0.0f, float(h)));
    if (st.scissor_en) {
        x0 = x0 > st.scissor.x ? x0 : st.scissor.x, y0 = y0 > st.scissor.y ? y0 : st.scissor.y;
        x1 = x1 < int64_t{st.scissor.x} + st.scissor.w ? x1 : int64_t{st.scissor.x} + st.scissor.w;
        y1 = y1 < int64_t{st.scissor.y} + st.scissor.h ? y1 : int64_t{st.scissor.y} + st.scissor.h;
    }
    if (x0 >= x1 || y0 >= y1) return true;
    const pipe::Rect cut{uint32_t(x0), uint32_t(y0), uint32_t(x1 - x0), uint32_t(y1 - y0)}, box = quad_box(x0, y0, x1, y1, w, h);
    gpu_wait_idle(dev);
    if (dev->hw_lost) return false;
    pipe::State& s = f.st;
    s = st;
    // the targets in their own coordinates on the 2x2 quads of the window, a scissor keeps the draw within the box
    s.scissor_en = true, s.scissor = cut;
    uint64_t units[pipe::kStages] = {};
    units[pipe::kStageFs] = f.units;
    // the stipple's rows count from the colour target's height
    const gpu::sw::FixedTris tris{b.data, b.stride, b.verts, b.units, b.fill, b.back, 0, 0, color.valid() ? color.height : zs.height};
    bool ok, back;
    if (f.mem.run(dev, st, s, box, &f.color, units, zs_used(st), zs_writes(st), [&](pipe::State& p, bool) { return gpu::sw::sw_pipe_fixed_draw(p, f.units, tris); },
                  ok, back))
        return false;
    sw_used(dev, kOpDraw, f.why);
    return back && ok;
}

// The pixels a draw of st can write within w x h: per viewport the scissor and, unless points may be drawn (wide ones
// reach beyond it), the viewport with a margin for wide lines; in whole quads
pipe::Rect draw_box(const pipe::State& st, abi::PipePrim prim, uint32_t w, uint32_t h) {
    using P = abi::PipePrim;
    using M = abi::PipePolyMode;
    bool points = prim == P::kPoints;
    bool lines = prim == P::kLines || prim == P::kLineLoop || prim == P::kLineStrip || prim == P::kLinesAdj || prim == P::kLineStripAdj;
    if (st.tes_ir) points = st.tes_ir->point_mode, lines = !points && st.tes_ir->domain == shader::Domain::kIsolines;
    if (st.gs_ir) points = st.gs_ir->gs_out == shader::GsPrim::kPoints, lines = st.gs_ir->gs_out == shader::GsPrim::kLines;
    if (!points && !lines)
        points = st.rs.poly_front == M::kPoint || st.rs.poly_back == M::kPoint, lines = st.rs.poly_front == M::kLine || st.rs.poly_back == M::kLine;
    const float grow = lines ? __builtin_ceilf(clampf(st.rs.line_width, 1.0f, 4096.0f) * 0.5f) + 3.0f : 2.0f, lim = 1e9f;
    int64_t x0 = w, y0 = h, x1 = 0, y1 = 0;
    for (uint32_t i = 0; i < st.views; ++i) {
        const pipe::View v = pipe::view(st, i);
        int64_t a0 = 0, b0 = 0, a1 = w, b1 = h;
        auto cut = [&](int64_t c0, int64_t d0, int64_t c1, int64_t d1) {
            a0 = a0 > c0 ? a0 : c0, b0 = b0 > d0 ? b0 : d0, a1 = a1 < c1 ? a1 : c1, b1 = b1 < d1 ? b1 : d1;
        };
        if (v.scissor_en) cut(v.scissor.x, v.scissor.y, int64_t{v.scissor.x} + v.scissor.w, int64_t{v.scissor.y} + v.scissor.h);
        const float vx = v.vp.x, vw = v.vp.w, vy = v.vp.h < 0.0f ? v.vp.y + v.vp.h : v.vp.y, vh = v.vp.h < 0.0f ? -v.vp.h : v.vp.h;
        if (!points && vx == vx && vw == vw && vy == vy && vh == vh)
            cut(int64_t(__builtin_floorf(clampf(vx - grow, -lim, lim))), int64_t(__builtin_floorf(clampf(vy - grow, -lim, lim))),
                int64_t(__builtin_ceilf(clampf(vx + vw + grow, -lim, lim))), int64_t(__builtin_ceilf(clampf(vy + vh + grow, -lim, lim))));
        if (a0 >= a1 || b0 >= b1) continue;
        x0 = x0 < a0 ? x0 : a0, y0 = y0 < b0 ? y0 : b0, x1 = x1 > a1 ? x1 : a1, y1 = y1 > b1 ? y1 : b1;
    }
    return quad_box(x0, y0, x1, y1, w, h);
}

struct SwLayoutDraw {
    pipe::State st; // scratch
    pipe::State in; // of blits: their target only
    SwLayouts mem;
};
SwLayoutDraw* g_sw_layout = nullptr;

// cpu_blit into tiled colour ds (dc its layout) within box, in place through the access layer; src as the CPU reaches it
int32_t sw_layout_blit(fb::FbDev* dev, const pipe::Surface& ds, const fb::ColorSurf& dc, const pipe::Rect& box, const pipe::Surface& src,
                       const pipe::Blit& b) {
    if (!g_sw_layout && !(g_sw_layout = make<SwLayoutDraw>())) return abi::kErrNoMem;
    SwLayoutDraw& g = *g_sw_layout;
    g.in.ncolor = 1, g.in.color[0] = ds;
    g.st.views = 1, g.st.scissor_en = true, g.st.scissor = box;
    const uint64_t units[pipe::kStages] = {};
    auto op = [&](pipe::State& p, bool) {
        pipe::Blit m = b;
        m.cut = p.scissor;
        return g_sw_backend.blit_region(nullptr, ~uint64_t{0}, p.color[0], src, m);
    };
    bool ok, back;
    if (g.mem.run(dev, g.in, g.st, box, &dc, units, false, false, op, ok, back)) return abi::kErrIo;
    return !ok ? abi::kErrInval : back ? 0 : abi::kErrIo;
}

// Targets the CPU reaches for a software draw or clear on a vintage card: why not, else w x h of them all
const char* sw_layout_targets(fb::FbDev* dev, const pipe::State& st, const fb::ColorSurf* colors, uint32_t& w, uint32_t& h) {
    w = h = ~0u;
    const char* why = nullptr;
    for (uint32_t i = 0; i < SwLayouts::kTargets && !why; ++i) {
        const pipe::Surface& t = SwLayouts::target(st, i);
        if (!t.valid()) continue;
        if (!sw_linear(dev, t)) why = sw_target_why(dev, t, i < pipe::kMaxTargets ? colors[i] : fb::ColorSurf{});
        w = w < t.width ? w : t.width, h = h < t.height ? h : t.height;
    }
    end_views(dev);
    return why;
}

// A software clear of targets in the driver's layouts (FbDev::sw_layouts): their scissor box as the CPU reaches it
int32_t sw_layout_clear(fb::FbDev* dev, const pipe::State& st, const pipe::Clear& c, const fb::ColorSurf* colors, const char*& why) {
    why = "out of memory";
    if (!g_sw_layout && !(g_sw_layout = make<SwLayoutDraw>())) return abi::kErrNoMem;
    SwLayoutDraw& g = *g_sw_layout;
    uint32_t w, h;
    if ((why = sw_layout_targets(dev, st, colors, w, h))) return abi::kErrNotImpl;
    if (w == ~0u) return 0;
    const pipe::Rect all{0, 0, w, h}, cut = scissor_in(st.scissor_en, st.scissor, all);
    const pipe::Rect box = quad_box(cut.x, cut.y, int64_t{cut.x} + cut.w, int64_t{cut.y} + cut.h, w, h);
    if (!box.w) return 0;
    gpu_wait_idle(dev);
    if (dev->hw_lost) return why = "device lost", abi::kErrReset;
    g.st = st;
    g.st.scissor_en = true, g.st.scissor = cut;
    const uint64_t units[pipe::kStages] = {};
    bool ok, back;
    const bool zs = c.mask & (abi::kPipeClearDepth | abi::kPipeClearStencil);
    if ((why = g.mem.run(dev, st, g.st, box, colors, units, zs, zs,
                         [&](pipe::State& p, bool) { return g_sw_backend.clear(nullptr, ~uint64_t{0}, p, c); }, ok, back)))
        return abi::kErrNotImpl;
    why = !ok ? "software clear failed" : "writing back to the driver's layouts";
    return ok && back ? 0 : abi::kErrInval;
}

// A software draw of programs on a vintage card (FbDev::sw_layouts) with targets or textures in the driver's layouts:
// the box of the targets and the textures as the CPU reaches them, for this draw only. colors: of tiled targets.
int32_t sw_layout_draw(fb::FbDev* dev, const pipe::State& st, const pipe::Draw& d, const fb::ColorSurf* colors, uint64_t* samples,
                       pipe::PrimCount* prims, const char*& why) {
    why = "out of memory";
    if (!g_sw_layout && !(g_sw_layout = make<SwLayoutDraw>())) return abi::kErrNoMem;
    SwLayoutDraw& g = *g_sw_layout;
    uint32_t w, h;
    if ((why = sw_layout_targets(dev, st, colors, w, h))) return abi::kErrNotImpl;
    uint64_t units[pipe::kStages] = {};
    for (uint32_t s = 0; s < pipe::kStages; ++s) {
        if (!fb::active_graphics_stage(st, s)) continue;
        for (uint32_t u = 0; u < pipe::kMaxUnits; ++u) units[s] |= uint64_t{st.tex[s][u].bound()} << u;
        for (const pipe::Image& im : st.gfx_img[s])
            if (im.tex.driver_layout) return why = "image in a driver layout", abi::kErrNotImpl;
    }
    if (!fb::HostBindings::resolve_into(*dev, st, g.st)) return why = "memory without CPU mapping", abi::kErrNotImpl;
    const pipe::Rect box = w == ~0u ? pipe::Rect{} : draw_box(st, d.prim, w, h);
    gpu_wait_idle(dev);
    if (dev->hw_lost) return why = "device lost", abi::kErrReset;
    // only box is in place for staged and held targets
    g.st.scissor = scissor_in(st.scissor_en, st.scissor, box), g.st.scissor_en = true;
    for (uint32_t i = 1; i < st.views; ++i) {
        pipe::View& v = g.st.more_views[i - 1];
        v.scissor = scissor_in(v.scissor_en, v.scissor, box), v.scissor_en = true;
    }
    // pieces after the first: the vertex stages counted already, fragments are their own
    auto draw = [&](pipe::State& p, bool first) {
        if (first || !prims) return g_sw_backend.draw(nullptr, ~uint64_t{0}, p, d, samples, prims);
        pipe::PrimCount more;
        const bool r = g_sw_backend.draw(nullptr, ~uint64_t{0}, p, d, samples, &more);
        prims->stat(abi::PipeQueryType::kFsInvocations) += more.stat(abi::PipeQueryType::kFsInvocations);
        return r;
    };
    bool ok, back;
    if ((why = g.mem.run(dev, st, g.st, box, colors, units, zs_used(st), zs_writes(st), draw, ok, back))) return abi::kErrNotImpl;
    why = !ok ? "software draw failed" : "writing back to the driver's layouts";
    if (!ok || !back) return abi::kErrInval;
    return ++g_pipe_sw_draws, 0;
}

// draw_tris of states whose batches the driver checks: software for those it would draw in a closest mode
bool fixed_batch_tris(fb::FbDev* dev, const pipe::State& st, const fb::tnl::Batch& b) {
    reason_clear(dev);
    if (dev->fixed_batch_exact(dev, st, b)) return dev->draw_tris(dev, st, b);
    g_fixed_sw->why = driver_why(dev);
    return fixed_sw_tris(dev, st, b);
}

// A software dispatch on a vintage card (FbDev::sw_layouts) sampling textures in the driver's layouts, in place
int32_t sw_layout_dispatch(fb::FbDev* dev, const pipe::State& st, pipe::Dispatch& d, const char*& why) {
    why = "out of memory";
    if (!g_sw_layout && !(g_sw_layout = make<SwLayoutDraw>())) return abi::kErrNoMem;
    SwLayoutDraw& g = *g_sw_layout;
    for (const pipe::Image& im : st.img)
        if (im.tex.driver_layout) return why = "image in a driver layout", abi::kErrNotImpl;
    uint64_t units[pipe::kStages] = {};
    for (uint32_t u = 0; u < pipe::kMaxUnits; ++u) units[pipe::kStageCs] |= uint64_t{st.tex[pipe::kStageCs][u].bound()} << u;
    if (!fb::HostBindings::resolve_into(*dev, st, g.st, &d)) return why = "memory without CPU mapping", abi::kErrNotImpl;
    gpu_wait_idle(dev);
    if (dev->hw_lost) return why = "device lost", abi::kErrReset;
    if ((why = g.mem.open(dev, st, g.st, {}, nullptr, units, false))) return g.mem.release(dev), abi::kErrNotImpl;
    const bool ok = g_sw_backend.dispatch(nullptr, ~uint64_t{0}, g.st, d);
    g.mem.release(dev);
    why = "software dispatch failed";
    return ok ? 0 : abi::kErrInval;
}

// Runs up to budget vertices of pc.draw from pc.at on
int32_t fixed_draw(fb::FbDev* dev, PipeClient& pc, FileId file, uint32_t& budget) {
    pnvtime::Scope timing(pnvtime::Fixed);
    if (const int32_t r = resolve(dev, pc, file, true, pc.draw.indexed)) return r;
    pc.st.fs_ir = pc.fixed_fs;
    if (dev->fixed_fragment_ok) {
        auto& cb = pc.st.cb[1][0];
        cb.cpu = pc.fixed_fs ? reinterpret_cast<const uint8_t*>(pc.fixed_env) : nullptr;
        cb.bytes = pc.fixed_count * 16;
    }
    pc.st.sync_gens();
    reason_clear(dev);
    if (dev->draw_fixed) {
        if (!dev->draw_fixed(dev, pc.st, pc.draw)) return hw_failed(dev, kOpDraw), abi::kErrInval;
        budget = pc.draw.count < budget ? budget - pc.draw.count : 0;
        return driver_ok(dev, kOpDraw), ++g_pipe_hw_draws, pc.st.clear_dirty(), 0;
    }
    fb::tnl::Tris tris = nullptr;
    if (fixed_sw(dev, pc, file) || pc.batch_sw) {
        g_fixed_sw->color = pc.st.ncolor ? bo_color(dev, file, pc.color_h[0]) : fb::ColorSurf{};
        g_fixed_sw->units = fb::tnl::tex_units(pc.st), g_fixed_sw->why = pc.exact_why;
        tris = pc.exact_sw ? fixed_sw_tris : fixed_batch_tris;
    }
    const fb::tnl::Result r = fb::tnl::draw(dev, pc.st, pc.draw, pc.at, budget, tris);
    if (r == fb::tnl::Result::kMore) return kPipeMore;
    if (r == fb::tnl::Result::kFailed) return hw_failed(dev, kOpDraw), abi::kErrInval;
    return ++g_pipe_hw_draws, pc.st.clear_dirty(), 0;
}

// Primitives the tessellator makes of a patch, as draws of them
abi::PipePrim tess_prim(const shader::Module& tes) {
    return tes.point_mode ? abi::PipePrim::kPoints : tes.domain == shader::Domain::kIsolines ? abi::PipePrim::kLines : abi::PipePrim::kTriangles;
}

// Stencil does a read/modify/write per covered sample. Scalar reads from
// a write-combined aperture can stall a software draw for seconds. Read
// the packed plane in bulk and write it back before the next command.
// Only host-addressed, single-plane attachments with no other writers.
struct HostStencil {
    pipe::Surface& z;
    pipe::Mem saved;
    Vec<uint32_t> words;

    HostStencil(fb::FbDev* dev, pipe::State& st) : z(st.zs), saved(z.mem) {
        if (hw_mode(dev) || !dev->hw_read_rect || !st.ds.stencil || st.gfx_stores || st.so.nbuf ||
            z.fmt != PipeFmt::kZ24UnormS8Uint || z.layers != 1 || z.samples != 1 || !sw_linear(dev, z) ||
            !z.width || !z.height || z.pitch != 4ull * z.width) return;
        const uintptr_t base = reinterpret_cast<uintptr_t>(dev->pixels);
        const uint64_t size = uint64_t{z.pitch} * z.height;
        if (saved.vram < base || saved.vram - base >= dev->vram_bytes ||
            size > dev->vram_bytes - (saved.vram - base) || size > saved.size || size > SIZE_MAX) return;
        for (uint32_t i = 0; i < st.ncolor; ++i) {
            const auto& m = st.color[i].mem;
            if (m.size && m.vram < saved.vram + size && saved.vram < m.vram + m.size) return;
        }
        if (words.resize(size / 4) &&
            dev->hw_read_rect(dev, saved.vram - base, 0, z.pitch, 0, 0, z.width, z.height, words.data()))
            z.mem = {reinterpret_cast<uintptr_t>(words.data()), size};
    }
    ~HostStencil() {
        if (z.mem.vram == saved.vram) return;
        __builtin_memcpy(reinterpret_cast<void*>(uintptr_t(saved.vram)), words.data(), z.mem.size);
        z.mem = saved;
    }
};

// Attachment bindings alone do not require a linear copy. A software
// operation consuming them must see all preceding hardware writes.
bool resolve_host_targets(fb::FbDev* dev, const pipe::State& st) {
    if (!dev->pipe_resolve_host) return true;
    if (dev->pipe_raster_present) {
        for (uint32_t i = 0; i < st.ncolor; ++i) {
            const auto& c = st.color[i];
            if (c.valid() && !dev->pipe_resolve_host(dev, c.mem.vram, c.mem.size)) return false;
        }
    }
    if (st.zs.valid() && !dev->pipe_resolve_host(dev, st.zs.mem.vram, st.zs.mem.size)) return false;
    return !st.stencil.valid() || dev->pipe_resolve_host(dev, st.stencil.mem.vram, st.stencil.mem.size);
}

// Host (software) writes to the targets must be published to a host raster driver.
void discard_host_targets(fb::FbDev* dev, const pipe::State& st) {
    if (!dev->pipe_discard_host) return;
    for (uint32_t i = 0; i < st.ncolor; ++i) {
        const auto& c = st.color[i];
        if (c.valid()) dev->pipe_discard_host(dev, c.mem.vram, c.mem.size);
    }
    if (st.zs.valid()) dev->pipe_discard_host(dev, st.zs.mem.vram, st.zs.mem.size);
    if (st.stencil.valid()) dev->pipe_discard_host(dev, st.stencil.mem.vram, st.stencil.mem.size);
}

int32_t run_draw(fb::FbDev* dev, PipeClient& pc, FileId file, pipe::Draw d, uint32_t& budget) {
    if (d.prim > abi::PipePrim::kPatches || !d.count || !d.instances || d.instances > kMaxInstances)
        return abi::kErrInval;
    if (d.indexed && (pc.ib.handle == kPipeNone)) return abi::kErrInval;
    if (pc.fixed) {
        if (d.prim > abi::PipePrim::kPolygon) return abi::kErrInval;
        pc.draw = d, pc.at = {};
        return fixed_draw(dev, pc, file, budget);
    }
    if (const int32_t r = resolve(dev, pc, file, true, d.indexed)) return r;
    if ((d.prim == abi::PipePrim::kPatches) != (pc.st.tes_ir != nullptr)) return abi::kErrInval;
    const abi::PipePrim prim = pc.st.tes_ir ? tess_prim(*pc.st.tes_ir) : d.prim;
    if (pc.st.gs_ir && prim != gs_draw_prim(pc.st.gs_ir->gs_in, prim)) return abi::kErrInval;
    const SwMem sm(dev);
    // state the driver cannot execute runs in software for this draw only
    reason_clear(dev);
    const bool views = pc.tex_views && !dev->pipe_tex_views;
    pipe::Draw dd = d;
    if (!pc.sw_draw && !views && dev->pipe_draw_supported) dd.supported = dev->pipe_draw_supported(dev, pc.st, d);
    if (!pc.sw_draw && (views || (dev->pipe_draw_supported && !dd.supported))) {
        // refused with no software stand-in: the driver's reason as a failure, never silently
        if (!sw_fallback(dev) || (!dev->pipe_ms_linearize && !dev->sw_layouts && !sw_linear(dev, pc.st))) {
            if (views) note(dev, true, kOpDraw, "texture views without driver support", fb::FbDev::kPipeNoReasonVal);
            else hw_failed(dev, kOpDraw);
            return abi::kErrNotImpl;
        }
        if (const int32_t r = resolve(dev, pc, file, true, d.indexed, true)) return r;
        views ? sw_used(dev, kOpDraw, "texture views without driver support") : sw_used_driver(dev, kOpDraw);
    } else if (pc.sw_draw && hw_mode(dev)) {
        if (dev->pipe_ms_linearize && !sw_targets_linear(dev, pc.st))
            if (const int32_t r = resolve(dev, pc, file, true, d.indexed, true)) return r;
        if (!g_sw_backend.draw || (!dev->sw_layouts && !sw_linear(dev, pc.st)))
            return note(dev, true, kOpDraw, pc.sw_why ? pc.sw_why : "shader in software", fb::FbDev::kPipeNoReasonVal),
                   abi::kErrNotImpl;
        sw_used(dev, kOpDraw, pc.sw_why ? pc.sw_why : "shader in software");
    }
    const bool counts[] = {pc.st.count_samples, pc.st.count_prims, pc.st.count_stats};
    query_for_draw(dev, pc);
    // the mark holds for the state pipe_draw_supported saw
    dd.supported &= counts[0] == pc.st.count_samples && counts[1] == pc.st.count_prims && counts[2] == pc.st.count_stats;
    if (!pc.sw_draw) {
        reason_clear(dev);
        if (dev->pipe_draw && dev->pipe_draw(dev, pc.st, dd)) {
            if (pc.st.so.nbuf)
                for (uint32_t i = 0; i < shader::kMaxVertexStreams; ++i)
                    pc.so_vertices[i] = pc.st.so.vertices[i];
            return driver_ok(dev, kOpDraw), ++g_pipe_hw_draws, pc.st.clear_dirty(), 0;
        }
        return hw_failed(dev, kOpDraw), abi::kErrInval;
    }
    // vintage cards reach their layouts from the CPU, modern drivers convert in the driver
    const bool layouts = hw_mode(dev) && !sw_linear(dev, pc.st);
    if (!g_sw_backend.draw || (layouts && !dev->sw_layouts)) {
        if (hw_mode(dev)) note(dev, true, kOpDraw, "software draw into driver layouts", fb::FbDev::kPipeNoReasonVal);
        return abi::kErrNotImpl;
    }
    uint64_t* samples = pc.samples_q() ? &pc.samples_q()->sw : nullptr;
    pipe::PrimCount prims;
    bool count = pc.st.so.nbuf != 0;
    for (uint32_t i = 0; i < shader::kMaxVertexStreams; ++i)
        count |= pc.active(abi::PipeQueryType::kPrimsGenerated, i) || pc.active(abi::PipeQueryType::kPrimsWritten, i);
    for (uint32_t i = 0; i < abi::kPipeQueryStats; ++i) count |= pc.active_q[abi::kPipeQueryStatFirst + i] != nullptr;
    const bool use_raster_q = raster_queries(dev);
    if (!hw_mode(dev) && dev->pipe_raster && (!samples || use_raster_q) && !count) {
        if (samples && use_raster_q) {
            query_for(dev, pc, draw_query, false);
            pc.st.count_samples = query_open(pc.samples_q());
        }
        // A flat attribute can vary between independent triangles. Keep
        // submission order and fall back on exactly the unconsumed suffix.
        // Bound the number of extra attempts on alternating attributes.
        using Result = fb::FbDev::RasterResult;
        Result result;
        pipe::Draw part = d;
        unsigned retries = 0;
        for (;;) {
            reason_clear(dev);
            dev->pipe_raster_prefix = 0;
            result = dev->pipe_raster(dev, pc.st, part);
            if (result == Result::kDeclined) {
                const unsigned n = dev->pipe_raster_prefix;
                if (!n || n >= part.count || n % 3 || part.prim != abi::PipePrim::kTriangles ||
                    part.instances != 1 || samples || part.first > UINT32_MAX - part.count || retries++ == 64) break;
                part.count = n;
                continue;
            }
            if (result == Result::kFailed) break;
            if (result == Result::kSubmitted) ++g_pipe_hw_draws;
            if (part.count == d.count) return pc.st.clear_dirty(), 0;
            d.first += part.count;
            d.count -= part.count;
            part = d;
        }
        if (samples && use_raster_q && query_open(pc.samples_q())) {
            query_close(dev, g_open[active_slot(pc.samples_q()->type, pc.samples_q()->stream)]);
            pc.st.count_samples = false;
        }
        if (result == fb::FbDev::RasterResult::kFailed) return hw_failed(dev, kOpDraw), abi::kErrInval;
        if (dev->pipe_native_only) return hw_failed(dev, kOpDraw), abi::kErrNotImpl;
        if (result == fb::FbDev::RasterResult::kDeclined && dev->pipe_reason) sw_used_driver(dev, kOpDraw);
    }
    // what the raster hook does not take is refused when there are no software stand-ins
    if (!hw_mode(dev) && dev->pipe_raster && dev->pipe_native_only) {
        note(dev, true, kOpDraw, count ? "primitive or statistics queries" : "samples query without driver queries",
             fb::FbDev::kPipeNoReasonVal);
        return abi::kErrNotImpl;
    }
    gpu_wait_idle(dev); // surfaces may be written by the GPU
    if (dev->hw_lost) return abi::kErrReset;
    if (dev->hw_sync_front && pc.st.ncolor > 0) {
        BoView cv;
        if (bo_view(dev, pc.color_h[0], file, cv) && cv.in_vram && !cv.high && cv.vram <= 0xffffffffu &&
            cv.width == dev->width && cv.height == dev->height) {
            dev->hw_sync_front(dev, static_cast<uint32_t>(cv.vram), 0u, 0u, dev->width, dev->height);
        }
    }
    if (dev->pipe_raster_flush && !dev->pipe_raster_flush(dev, false)) return abi::kErrInval;
    if (!resolve_host_targets(dev, pc.st)) return abi::kErrInval;
    HostStencil stencil(dev, pc.st);
    if (layouts) {
        fb::ColorSurf colors[pipe::kMaxTargets];
        for (uint32_t i = 0; i < pc.st.ncolor; ++i)
            if (pc.st.color[i].tiling) colors[i] = bo_color(dev, file, pc.color_h[i]);
        const char* why = nullptr;
        if (const int32_t r = sw_layout_draw(dev, pc.st, d, colors, samples, count ? &prims : nullptr, why))
            return note(dev, true, kOpDraw, why, fb::FbDev::kPipeNoReasonVal), r;
    } else {
        ++g_pipe_sw_draws;
        fb::HostBindings host;
        if ((sm.base && !host.resolve(*dev, pc.st)) ||
            !g_sw_backend.draw(host.copy ? nullptr : sm.base, host.copy ? UINT64_MAX : sm.extent,
                               host.copy ? *host.copy : pc.st, d, samples, count ? &prims : nullptr)) return abi::kErrInval;
    }
    discard_host_targets(dev, pc.st);
    for (uint32_t i = 0; i < shader::kMaxVertexStreams; ++i) {
        if (QueryObj* q = pc.active(abi::PipeQueryType::kPrimsGenerated, i)) q->sw += prims.stream[i].generated;
        if (QueryObj* q = pc.active(abi::PipeQueryType::kPrimsWritten, i)) q->sw += prims.stream[i].written;
        pc.so_vertices[i] += prims.stream[i].vertices;
        if (pc.st.so.nbuf) pc.st.so.vertices[i] = pc.so_vertices[i];
    }
    for (uint32_t i = 0; i < abi::kPipeQueryStats; ++i)
        if (QueryObj* q = pc.active_q[abi::kPipeQueryStatFirst + i]) q->sw += prims.stats[i];
    pc.st.clear_dirty();
    return 0;
}

int32_t run_clear(fb::FbDev* dev, PipeClient& pc, FileId file, const pipe::Clear& c) {
    pipe::State& st = pc.st;
    const SwMem sm(dev);
    // targets the driver cannot clear are cleared in software when its layouts are linear
    reason_clear(dev);
    if (!hw_mode(dev) && dev->pipe_raster_clear) {
        const auto result = dev->pipe_raster_clear(dev, st, c);
        if (result == fb::FbDev::RasterResult::kSubmitted) return 0;
        if (result == fb::FbDev::RasterResult::kFailed) return hw_failed(dev, kOpClear), abi::kErrInval;
        if (dev->pipe_native_only) return hw_failed(dev, kOpClear), abi::kErrNotImpl;
        if (result == fb::FbDev::RasterResult::kDeclined && dev->pipe_reason) sw_used_driver(dev, kOpClear);
    }
    // Let a native full clear replace resident depth tiles without a writeback.
    if (hw_mode(dev) && dev->pipe_clear && dev->pipe_clear(dev, st, c)) return driver_ok(dev, kOpClear), 0;
    if (dev->pipe_batch_clear && dev->pipe_raster_flush && !dev->pipe_raster_flush(dev, false)) return abi::kErrInval;
    if (!resolve_host_targets(dev, st)) return abi::kErrInval;
    // A previous fallback may have converted only part of this framebuffer.
    // For layered clears rebind just the slice selected by the caller.
    if (dev->pipe_ms_linearize && sw_fallback(dev) && !sw_targets_linear(dev, st)) {
        auto linear = [&](pipe::Surface& s, uint32_t handle, bool depth) {
            return sw_linear(dev, s) || (s.samples > 1 &&
                surface(dev, file, handle, depth, s.level, s.layer, s, s.fmt, false, true));
        };
        for (uint32_t i = 0; i < st.ncolor; ++i)
            if (!linear(st.color[i], pc.color_h[i], false)) return abi::kErrInval;
        if (!linear(st.zs, pc.zs_h, true) || !linear(st.stencil, pc.stencil_h, true)) return abi::kErrInval;
    }
    // vintage cards: targets in their layouts as the CPU reaches them
    if (hw_mode(dev) && sw_fallback(dev) && dev->sw_layouts && !sw_targets_linear(dev, st) && g_sw_backend.clear) {
        dev->pipe_clear ? sw_used_driver(dev, kOpClear) : sw_used(dev, kOpClear, "no driver clears");
        fb::ColorSurf colors[pipe::kMaxTargets];
        for (uint32_t i = 0; i < st.ncolor; ++i)
            if (st.color[i].tiling) colors[i] = bo_color(dev, file, pc.color_h[i]);
        const char* why = nullptr;
        if (const int32_t r = sw_layout_clear(dev, st, c, colors, why)) return note(dev, true, kOpClear, why, fb::FbDev::kPipeNoReasonVal), r;
        return 0;
    }
    // A clear never reads shader bindings left over from an earlier draw.
    if ((hw_mode(dev) && (!sw_fallback(dev) || !sw_targets_linear(dev, st))) || !g_sw_backend.clear)
        return hw_mode(dev) ? refused(dev, kOpClear, dev->pipe_clear) : abi::kErrNotImpl;
    if (hw_mode(dev)) dev->pipe_clear ? sw_used_driver(dev, kOpClear) : sw_used(dev, kOpClear, "no driver clears");
    gpu_wait_idle(dev);
    if (dev->hw_lost) return abi::kErrReset;
    if (dev->hw_sync_front && st.ncolor > 0 && st.color[0].valid() && st.color[0].mem.vram <= 0xffffffffu &&
        st.color[0].width == dev->width && st.color[0].height == dev->height)
        dev->hw_sync_front(dev, static_cast<uint32_t>(st.color[0].mem.vram), 0u, 0u, dev->width, dev->height);
    if (!g_sw_backend.clear(sm.base, sm.extent, st, c)) return abi::kErrInval;
    discard_host_targets(dev, st);
    return 0;
}

// Compute shader, stage 2 constants and textures, storage buffers and images the shader declares.
int32_t resolve_compute(fb::FbDev* dev, PipeClient& pc, FileId file, bool force_sw) {
    pipe::State& st = pc.st;
    ShaderObj* cs = pc.cs_id ? find_shader(pc, pc.cs_id) : nullptr;
    if (!cs) return abi::kErrInval;
    pc.sw_dispatch = force_sw || !cs->hw || !dev->pipe_dispatch || (!hw_mode(dev) && !dev->pipe_compute_host);
    if (pc.sw_dispatch && !cs->sw && (!g_sw_backend.shader_create || !(cs->sw = g_sw_backend.shader_create(*cs->ir))))
        return abi::kErrNotImpl;
    st.cs = pc.sw_dispatch ? static_cast<pipe::Shader*>(cs->sw) : cs->hw, st.cs_ir = cs->ir;
    pc.tex_views = false;
    if (const int32_t r = resolve_stage(dev, pc, file, 2, cs->ir)) return r;
    for (pipe::Mem& m : st.sbuf) m = {};
    for (const shader::StorageBuf& sb : cs->ir->sbufs) {
        if (sb.binding >= pipe::kMaxStorageBufs) return abi::kErrInval;
        const SbufBind& b = pc.sbuf[sb.binding];
        BoView v;
        if (b.handle == kPipeNone) continue; // accesses read 0 and are dropped
        if (!b.size || !bo_view(dev, b.handle, file, v) || v.high || !bo_mem(dev, v, b.offset, b.size, st.sbuf[sb.binding]))
            return abi::kErrInval;
    }
    return resolve_images(dev, file, *cs->ir, pc.img, st.img, pipe::kMaxImages);
}

bool sw_linear_compute(const fb::FbDev* dev, const pipe::State& st) {
    for (const pipe::TexBinding& b : st.tex[pipe::kStageCs])
        if (!sw_linear(dev, b.tex)) return false;
    for (const pipe::Image& im : st.img)
        if (im.tex.driver_layout || !sw_binding(dev, im.tex.mem)) return false;
    return true;
}

// Commands run in order: software dispatches wait for the GPU, which then sees their writes in memory.
// Read the validated CPU view before the dispatch can overwrite its arguments.
uint64_t cs_invocations(const pipe::State& st, const pipe::Dispatch& d, const uint8_t* args) {
    uint64_t n = uint64_t{st.cs_ir->local_size[0]} * st.cs_ir->local_size[1] * st.cs_ir->local_size[2];
    for (uint32_t i = 0; i < 3; ++i) {
        const uint32_t groups = args ? abi::rd_le32(args + i * 4) : d.groups[i];
        if (!groups || groups > pipe::kMaxGroups) return 0; // backend skips the dispatch
        n *= groups;
    }
    return n;
}

int32_t run_dispatch(fb::FbDev* dev, PipeClient& pc, FileId file, const pipe::Dispatch& d, const uint8_t* args = nullptr) {
    if (const int32_t r = resolve_compute(dev, pc, file, false)) return r;
    const SwMem sm(dev);
    // texture views the driver does not honour run in software, as in draws
    if (!pc.sw_dispatch && pc.tex_views && !dev->pipe_tex_views) {
        if (hw_mode(dev) && !sw_fallback(dev)) {
            note(dev, true, kOpDispatch, "texture views without driver support", fb::FbDev::kPipeNoReasonVal);
            return abi::kErrNotImpl;
        }
        if (const int32_t r = resolve_compute(dev, pc, file, true)) return r;
    }
    if (!pc.sw_dispatch && dev->pipe_dispatch_supported && !dev->pipe_dispatch_supported(dev, pc.st, d)) {
        if (const int32_t r = resolve_compute(dev, pc, file, true)) return r;
    }
    query_for(dev, pc, dispatch_query, pc.sw_dispatch);
    if (!pc.sw_dispatch) {
        reason_clear(dev);
        // A driver without hardware query hooks counts compute invocations on the CPU.
        QueryObj* q = hw_queries(dev) ? nullptr : pc.active(abi::PipeQueryType::kCsInvocations);
        if (q && args) {
            gpu_wait_idle(dev);
            if (dev->hw_lost) return abi::kErrReset;
        }
        const uint64_t invocations = q ? cs_invocations(pc.st, d, args) : 0;
        if (dev->pipe_dispatch(dev, pc.st, d)) {
            if (q) q->sw += invocations;
            return driver_ok(dev, kOpDispatch), ++g_pipe_hw_dispatches, 0;
        }
        return hw_failed(dev, kOpDispatch), abi::kErrInval;
    }
    // vintage cards sample their layouts in place, modern drivers convert in the driver
    const bool layouts = hw_mode(dev) && !sw_linear_compute(dev, pc.st);
    if (!g_sw_backend.dispatch || dev->pipe_native_only || (hw_mode(dev) && (!sw_fallback(dev) || (layouts && !dev->sw_layouts)))) {
        const char* why = layouts ? "software dispatch on driver layouts"
                          : !hw_mode(dev) && dev->pipe_reason ? dev->pipe_reason : "compute shader in software";
        if (hw_mode(dev) || dev->pipe_native_only) note(dev, true, kOpDispatch, why, fb::FbDev::kPipeNoReasonVal);
        return abi::kErrNotImpl;
    }
    if (hw_mode(dev)) sw_used(dev, kOpDispatch, dev->pipe_dispatch ? "compute shader in software" : "no driver compute");
    if (layouts) {
        auto dp = d;
        QueryObj* q = pc.active(abi::PipeQueryType::kCsInvocations);
        const uint64_t invocations = q ? cs_invocations(pc.st, d, args) : 0;
        const char* why = nullptr;
        if (const int32_t r = sw_layout_dispatch(dev, pc.st, dp, why)) return note(dev, true, kOpDispatch, why, fb::FbDev::kPipeNoReasonVal), r;
        if (q) q->sw += invocations;
        return ++g_pipe_sw_dispatches, 0;
    }
    ++g_pipe_sw_dispatches;
    gpu_wait_idle(dev);
    if (dev->hw_lost) return abi::kErrReset;
    fb::HostBindings host;
    auto dp = d;
    SwMem cpu = sm;
    if (sm.base && !host.resolve(*dev, pc.st, &dp)) return abi::kErrInval;
    if (host.copy) cpu.base = nullptr, cpu.extent = UINT64_MAX;
    QueryObj* q = pc.active(abi::PipeQueryType::kCsInvocations);
    const uint64_t invocations = q ? cs_invocations(pc.st, d, args) : 0;
    if (!g_sw_backend.dispatch(cpu.base, cpu.extent, host.copy ? *host.copy : pc.st, dp)) return abi::kErrInval;
    if (q) q->sw += invocations;
    return 0;
}

// Time queries: a driver timer brackets the GPU work, otherwise the CPU clock after the GPU idles.
bool timer_begin(fb::FbDev* dev, QueryObj& q) {
    if (hw_mode(dev) && hw_queries(dev) && query_hw(dev, q))
        return dev->pipe_query_begin(dev, q.hw);
    if (hw_mode(dev)) gpu_wait_idle(dev);
    q.t0 = host_now_ns();
    return true;
}

void timer_end(fb::FbDev* dev, QueryObj& q) {
    if (q.hw) {
        if (hw_queries(dev)) dev->pipe_query_end(dev, q.hw);
        return;
    }
    if (hw_mode(dev)) gpu_wait_idle(dev);
    q.sw += host_now_ns() - q.t0;
}

// Fences need the driver's only when ended; others idle the GPU there
void fence_end(fb::FbDev* dev, QueryObj& q) {
    if (!hw_mode(dev)) return;
    if (hw_queries(dev) && query_hw(dev, q) && dev->pipe_query_begin(dev, q.hw) &&
        dev->pipe_query_end(dev, q.hw))
        return;
    if (q.hw) query_reset(dev, q);
    gpu_wait_idle(dev);
}

// The driver's clock after the GPU, otherwise the same clock or the CPU's read once the GPU idles
void timestamp_end(fb::FbDev* dev, QueryObj& q) {
    const bool clock = hw_mode(dev) && dev->pipe_timestamp;
    if (hw_mode(dev) && !q.now) {
        if (clock && hw_queries(dev) && (q.hw = dev->pipe_query_create(dev, q.type, 0)) && dev->pipe_query_begin(dev, q.hw) &&
            dev->pipe_query_end(dev, q.hw))
            return;
        query_reset(dev, q);
        gpu_wait_idle(dev);
    }
    q.sw = clock ? dev->pipe_timestamp(dev) : host_now_ns();
}

// Vertex streams the driver or the software pipe provides
uint32_t max_streams(fb::FbDev* dev) {
    abi::PipeCaps c;
    pipe_caps(dev, c);
    return c.max_vertex_streams ? c.max_vertex_streams : 1;
}

int32_t query_begin(fb::FbDev* dev, PipeClient& pc, uint32_t id, uint32_t what, uint32_t flags) {
    const uint32_t type = what & 0xffu, stream = what >> 8;
    if (!id || type >= abi::kPipeQueryTypes || stream >= shader::kMaxVertexStreams) return abi::kErrInval;
    const auto t = static_cast<abi::PipeQueryType>(type);
    if (stream && !prims_query(t)) return abi::kErrInval;
    if (stream && stream >= max_streams(dev)) return abi::kErrNotImpl;
    if (pc.active(t, stream)) return abi::kErrInval;
    QueryObj* q = find_query(pc, id);
    if (q && q->active) return abi::kErrInval;
    if (!q) {
        constexpr size_t kMaxClientQueries = 4096u;
        if (pc.queries.size() >= kMaxClientQueries) return abi::kErrNoMem;
        if (!(q = make<QueryObj>())) return abi::kErrNoMem;
        if (!pc.queries.push(q)) return destroy(q), abi::kErrNoMem;
        q->id = id;
    }
    if (g_fixed && draw_query(t)) return abi::kErrNotImpl; // nothing counts samples or primitives
    // samples counted in software (samples_bits of pipe_caps) need the driver's layouts in reach
    if (t == abi::PipeQueryType::kSamplesPassed && hw_mode(dev) && !hw_queries(dev) && !(sw_fallback(dev) && sw_reaches(dev)))
        return abi::kErrNotImpl;
    if (stat_query(t)) {
        abi::PipeCaps caps;
        pipe_caps(dev, caps);
        if (!(caps.features2 & abi::kPipeFeat2PipelineStats)) return abi::kErrNotImpl;
    }
    if (!(flags & abi::kPipeQueryResume) || q->type != t || q->stream != stream) {
        query_reset(dev, *q);
        q->losses = pc.losses ? pc.losses->total() : 0;
    }
    q->type = t, q->stream = stream, q->now = (flags & abi::kPipeQueryNow) != 0u;
    if (t == abi::PipeQueryType::kTimeElapsed && !timer_begin(dev, *q)) return abi::kErrNotImpl;
    q->active = true;
    pc.active_q[active_slot(t, stream)] = q;
    return 0;
}

int32_t query_end(fb::FbDev* dev, PipeClient& pc, uint32_t id) {
    QueryObj* q = find_query(pc, id);
    if (!q || !q->active) return abi::kErrInval;
    if (q->type == abi::PipeQueryType::kTimeElapsed) {
        timer_end(dev, *q);
    } else if (q->type == abi::PipeQueryType::kFence) {
        fence_end(dev, *q);
    } else if (q->type == abi::PipeQueryType::kTimestamp) {
        timestamp_end(dev, *q);
    } else {
        // A query without draws still completes after the work before it
        if (!q->hw && hw_queries(dev)) dispatch_query(q->type) ? query_for(dev, pc, dispatch_query, false) : query_for_draw(dev, pc);
        if (query_open(q)) query_close(dev, g_open[active_slot(q->type, q->stream)]);
    }
    q->active = false;
    pc.active_q[active_slot(q->type, q->stream)] = nullptr;
    if (!q->hw && hw_mode(dev) && pc.losses) q->lost |= pc.losses->since(q->losses);
    return 0;
}

void query_free(fb::FbDev* dev, PipeClient& pc, QueryObj* q) {
    if (q->active) pc.active_q[active_slot(q->type, q->stream)] = nullptr;
    query_reset(dev, *q);
    destroy(q);
}

int32_t query_destroy(fb::FbDev* dev, PipeClient& pc, uint32_t id) {
    for (size_t i = 0; i < pc.queries.size(); ++i) {
        if (pc.queries[i]->id != id) continue;
        query_free(dev, pc, pc.queries[i]);
        pc.queries[i] = pc.queries.back();
        pc.queries.pop();
        return 0;
    }
    return abi::kErrNoEnt;
}

pipe::Stencil stencil(const uint8_t* p) {
    auto a = [&](uint32_t i) { return abi::rd_le32(p + i * 4); };
    pipe::Stencil s;
    s.func = static_cast<abi::PipeCompare>(a(0) & 7);
    s.fail = static_cast<abi::PipeStencilOp>(a(1) & 7);
    s.zfail = static_cast<abi::PipeStencilOp>(a(2) & 7);
    s.zpass = static_cast<abi::PipeStencilOp>(a(3) & 7);
    s.ref = static_cast<uint8_t>(a(4)), s.mask = static_cast<uint8_t>(a(5)), s.writemask = static_cast<uint8_t>(a(6));
    return s;
}

} // namespace

// While the driver has no ring nothing goes: the GPU may still use it until the driver has a new one.
void pipe_reap(fb::FbDev* dev, bool all) {
    if (all && !g_retired.empty()) gpu_wait_idle(dev);
    size_t n = 0;
    while (n < g_retired.size() && token_passed(dev, g_retired[n].token, all))
        shader_free(dev, g_retired[n++].shader);
    if (!dev->hw_lost) {
        for (pipe::Query* q : g_held_queries)
            if (dev->pipe_query_destroy) dev->pipe_query_destroy(dev, q);
        g_held_queries.clear();
    }
    if (!n) return;
    for (size_t i = n; i < g_retired.size(); ++i) g_retired[i - n] = g_retired[i];
    while (n--) g_retired.pop();
}

void pipe_client_destroy(fb::FbDev* dev, PipeClient* pc) {
    if (!pc) return;
    fb::tnl::forget(pc->st);
    const uint64_t token = pc->shaders.empty() ? 0 : release_token(dev);
    for (ShaderObj& s : pc->shaders) shader_retire(dev, s, token);
    for (PassControl& p : pc->pass) shader_retire(dev, p.obj, token);
    for (QueryObj* q : pc->queries) query_free(dev, *pc, q);
    destroy(pc->fixed_fs);
    destroy(pc);
}

static bool fixed_card(const fb::FbDev* dev) { return !dev->pipe_draw && (dev->draw_fixed || dev->draw_tris) && dev->pipe_caps; }
bool pipe_set_fixed(const fb::FbDev* dev, PipeClient& pc) {
    if (fixed_card(dev)) pc.fixed = true;
    return pc.fixed;
}
bool pipe_is_fixed(const PipeClient* pc) { return pc && pc->fixed; }
// Shaders are not run in software for a card without them
static bool no_shaders(const fb::FbDev* dev, const PipeClient* pc) { return fixed_card(dev) && !g_fixed && !pipe_is_fixed(pc); }

void pipe_caps(fb::FbDev* dev, abi::PipeCaps& c, const PipeClient* pc) {
    c = {};
    if (no_shaders(dev, pc)) {
        c.hw_level = static_cast<uint32_t>(abi::PipeLevel::kFixed), c.size = sizeof(c);
        return;
    }
    const FixedScope scope(g_fixed || pipe_is_fixed(pc));
    if (hw_mode(dev) && dev->pipe_caps) {
        dev->pipe_caps(dev, c);
        // software stand-ins only where software reaches the driver's layouts
        const bool sw = sw_fallback(dev) && sw_reaches(dev);
        c.features |= abi::kPipeFeatHw | (sw ? abi::kPipeFeatFallback : 0u);
        c.features = (c.features & ~abi::kPipeFeatTexView) | (dev->pipe_tex_views ? abi::kPipeFeatTexView : 0u);
        c.hw_level = c.level;
        if (!hw_queries(dev)) c.samples_bits = sw ? 64 : 0;
        if (!hw_queries(dev) || !c.timer_bits) c.timer_bits = 64; // the CPU clock without a driver timer
        if (!sw && !(c.features & abi::kPipeFeatCompute)) c.max_cs_threads = 0;
        if (!(c.features & abi::kPipeFeatCompute) && sw && g_sw_backend.caps && g_sw_backend.dispatch) {
            // compute in software on mapped VRAM
            abi::PipeCaps s{};
            g_sw_backend.caps(s);
            c.features |= s.features & abi::kPipeFeatCompute;
            c.max_cs_threads = s.max_cs_threads, c.max_cs_size_x = s.max_cs_size_x, c.max_cs_size_y = s.max_cs_size_y;
            c.max_cs_size_z = s.max_cs_size_z, c.max_cs_shared = s.max_cs_shared;
            c.max_cs_storage_bufs = s.max_cs_storage_bufs, c.max_cs_images = s.max_cs_images;
        }
    } else if (dev->pipe_raster && dev->pipe_caps) {
        dev->pipe_caps(dev, c);
        c.features |= abi::kPipeFeatHw;
        c.features = (c.features & ~abi::kPipeFeatTexView) | (dev->pipe_tex_views ? abi::kPipeFeatTexView : 0u);
        c.hw_level = c.level;
    } else {
        if (g_sw_backend.caps) g_sw_backend.caps(c);
        c.features &= ~(abi::kPipeFeatHw | abi::kPipeFeatFallback);
        if (dev->pipe_raster) c.features |= abi::kPipeFeatHw | abi::kPipeFeatFallback;
        // the software pipe samples views (sw_tex.cc)
        if (!dev->pipe_raster || dev->pipe_tex_views) c.features |= abi::kPipeFeatTexView;
        c.hw_level = static_cast<uint32_t>(dev->hw_3d_accel ? abi::PipeLevel::kFixed : abi::PipeLevel::kNone);
        c.samples_bits = g_sw_backend.draw ? 64 : 0;
        c.timer_bits = 64; // the CPU clock
    }
    c.size = sizeof(c);
}

bool pipe_fmt_caps(fb::FbDev* dev, PipeFmt fmt, uint32_t& caps, const PipeClient* pc) {
    caps = 0;
    if (no_shaders(dev, pc)) return false;
    const FixedScope scope(pipe_is_fixed(pc));
    if (hw_mode(dev)) return dev->pipe_fmt_caps && (caps = dev->pipe_fmt_caps(dev, fmt), true);
    if (dev->pipe_raster && dev->pipe_fmt_caps) return caps = dev->pipe_fmt_caps(dev, fmt), true;
    if (g_sw_backend.fmt_caps) caps = g_sw_backend.fmt_caps(fmt);
    return g_sw_backend.fmt_caps != nullptr;
}

namespace {

// Fixed-function state; every number is checked, also those of disabled lights and units
int32_t fixed_state(fb::FbDev* dev, PipeClient& pc, GpuCmdOp op, const uint8_t* cmd, uint32_t words) {
    // read once: the client may change its memory meanwhile
    uint32_t w[7 + 2 * sizeof(abi::PipeMaterial) / 4]{};
    for (uint32_t i = 0; i < words && i < sizeof(w) / 4; ++i) w[i] = abi::rd_le32(cmd + i * 4);
    auto arg = [&](uint32_t i) { return w[i]; };
    auto floats = [&](uint32_t at, uint32_t n, float* o) {
        for (uint32_t i = 0; i < n; ++i)
            if (!finite(o[i] = f32(arg(at + i)))) return false;
        return true;
    };
    pipe::Fixed& ff = pc.ff;
    const uint32_t which = words > 1 ? arg(1) : 0;
    auto unit_ok = [&] {
        abi::PipeCaps caps;
        pipe_caps(dev, caps, &pc);
        return which < caps.max_fs_units && which < abi::kPipeFixedUnits;
    };
    switch (op) {
    case GpuCmdOp::kPipeSetMatrix: {
        constexpr auto kTex = static_cast<uint32_t>(abi::PipeMatrix::kTexture0);
        pipe::Mat4 m;
        if (words < 18 || which >= kTex + abi::kPipeFixedUnits || !floats(2, 16, m.m)) return abi::kErrInval;
        (which >= kTex ? ff.unit[which - kTex].matrix : which ? ff.projection : ff.modelview) = m;
        pc.st.dirty |= which >= kTex ? (pipe::kDirtyMatrix | pipe::kDirtyFixed) : pipe::kDirtyMatrix;
        return 0;
    }
    case GpuCmdOp::kPipeSetClipPlane: {
        float p[4];
        if (words < 6 || which >= abi::kPipeFixedClipPlanes || !floats(2, 4, p)) return abi::kErrInval;
        __builtin_memcpy(ff.clip[which], p, sizeof(p));
        pc.st.dirty |= pipe::kDirtyFixed;
        return 0;
    }
    case GpuCmdOp::kPipeSetLighting: {
        constexpr uint32_t kMat = sizeof(abi::PipeMaterial) / 4;
        float ambient[4];
        abi::PipeMaterial mat[2];
        if (words < 7 + 2 * kMat || which > 2 * abi::kPipeLtRescaleNormal - 1 || arg(2) >= abi::kPipeMatVertex << abi::kPipeMatSlots || !floats(3, 4, ambient) ||
            !floats(7, kMat, mat[0].ambient) || !floats(7 + kMat, kMat, mat[1].ambient))
            return abi::kErrInval;
        for (const abi::PipeMaterial& m : mat)
            if (m.shininess < 0.0f || m.shininess > 128.0f) return abi::kErrInval;
        ff.light_flags = which, ff.track = arg(2);
        __builtin_memcpy(ff.ambient, ambient, sizeof(ambient)), __builtin_memcpy(ff.mat, mat, sizeof(mat));
        pc.st.dirty |= pipe::kDirtyFixed;
        return 0;
    }
    case GpuCmdOp::kPipeSetLight: {
        abi::PipeLight l;
        if (words < 3 + sizeof(l) / 4 || which >= abi::kPipeFixedLights || arg(2) > 1 || !floats(3, sizeof(l) / 4, l.ambient) ||
            l.spot_exponent < 0.0f || l.spot_exponent > 128.0f || l.spot_cos < -1.0f || l.spot_cos > 1.0f ||
            l.attenuation[0] < 0.0f || l.attenuation[1] < 0.0f || l.attenuation[2] < 0.0f)
            return abi::kErrInval;
        ff.light[which] = l;
        ff.lights = (ff.lights & ~(1u << which)) | arg(2) << which;
        pc.st.dirty |= pipe::kDirtyFixed;
        return 0;
    }
    case GpuCmdOp::kPipeSetTexEnv: {
        constexpr uint32_t kWords = sizeof(abi::PipeTexEnv) / 4, kEnum = kWords - 4;
        if (words < 3 + kWords || !unit_ok() || (arg(2) & ~(abi::kPipeEnvEnable | abi::kPipeEnvCoordReplace))) return abi::kErrInval;
        abi::PipeTexEnv e;
        __builtin_memcpy(&e, w + 3, kEnum * 4);
        constexpr auto kOpMax = static_cast<uint32_t>(abi::PipeEnvOp::kBump), kAlphaMax = static_cast<uint32_t>(abi::PipeEnvOp::kSubtract);
        constexpr auto kPrev = static_cast<uint32_t>(abi::PipeEnvSrc::kPrevious), kTex0 = static_cast<uint32_t>(abi::PipeEnvSrc::kTexture0);
        constexpr auto kAlpha = static_cast<uint32_t>(abi::PipeEnvOperand::kAlpha);
        auto src_ok = [&](uint32_t v) { return v <= kPrev || (v >= kTex0 && v < kTex0 + abi::kPipeFixedUnits); };
        bool ok = e.op_rgb <= kOpMax && e.op_a <= kAlphaMax && e.shift_rgb <= 2 && e.shift_a <= 2 && floats(3 + kEnum, 4, e.constant);
        for (uint32_t i = 0; i < 3; ++i)
            ok = ok && src_ok(e.src_rgb[i]) && src_ok(e.src_a[i]) && e.operand_rgb[i] <= kAlpha + 1 && e.operand_a[i] >= kAlpha &&
                 e.operand_a[i] <= kAlpha + 1;
        if (!ok) return abi::kErrInval;
        ff.unit[which].flags = arg(2), ff.unit[which].env = e;
        pc.st.dirty |= pipe::kDirtyFixed | pipe::kDirtyTextures;
        return 0;
    }
    case GpuCmdOp::kPipeSetTexGen: {
        float plane[4][4];
        if (words < 19 || !unit_ok() || !floats(3, 16, plane[0])) return abi::kErrInval;
        for (uint32_t k = 0; k < 4; ++k) {
            const auto m = static_cast<abi::PipeTexGen>(arg(2) >> (8 * k) & 0xff);
            // sphere maps have two coordinates, normals and reflections three
            if (m > (k < 2 ? abi::PipeTexGen::kNormal : abi::PipeTexGen::kObjectLinear) &&
                !(k == 2 && (m == abi::PipeTexGen::kReflection || m == abi::PipeTexGen::kNormal)))
                return abi::kErrInval;
        }
        for (uint32_t k = 0; k < 4; ++k) ff.unit[which].gen[k] = static_cast<abi::PipeTexGen>(arg(2) >> (8 * k) & 0xff);
        __builtin_memcpy(ff.unit[which].plane, plane, sizeof(plane));
        pc.st.dirty |= pipe::kDirtyFixed;
        return 0;
    }
    case GpuCmdOp::kPipeSetFragment: {
        float v[6], ref;
        if (words < 11 || (which & ~(abi::kPipeFragFogCoord | abi::kPipeFragColorSum)) ||
            arg(2) > static_cast<uint32_t>(abi::PipeFog::kExp2) || !floats(3, 6, v) || v[3] < 0.0f || arg(9) > 7 || !floats(10, 1, &ref))
            return abi::kErrInval;
        ff.frag_flags = which, ff.fog = static_cast<abi::PipeFog>(arg(2));
        for (uint32_t i = 0; i < 3; ++i) ff.fog_color[i] = clampf(v[i], 0.0f, 1.0f);
        ff.fog_density = v[3], ff.fog_start = v[4], ff.fog_end = v[5];
        ff.alpha_func = static_cast<abi::PipeCompare>(arg(9)), ff.alpha_ref = clampf(ref, 0.0f, 1.0f);
        pc.st.dirty |= pipe::kDirtyFixed;
        return 0;
    }
    default: {
        float v[5];
        if (words < 6 || !floats(1, 5, v)) return abi::kErrInval;
        for (float f : v)
            if (f < 0.0f) return abi::kErrInval;
        ff.point_max = clampf(v[1], 0.0f, pipe::kMaxPointSize), ff.point_min = clampf(v[0], 0.0f, ff.point_max); // the maximum wins
        for (uint32_t i = 0; i < 3; ++i) ff.point_atten[i] = v[2 + i];
        pc.st.dirty |= pipe::kDirtyFixed;
        return 0;
    }
    }
}

// Commands of the programmable levels
bool needs_shaders(GpuCmdOp op) {
    return op <= GpuCmdOp::kPipeBindShaders || op == GpuCmdOp::kPipeShaderCreateBo || op == GpuCmdOp::kPipeSetConstants ||
           op == GpuCmdOp::kPipeBindConstBuffer || op == GpuCmdOp::kPipeSetTexBuffer || op == GpuCmdOp::kPipeSetStreamOut ||
           op >= GpuCmdOp::kPipeSetStorageBuffer;
}

} // namespace

void pipe_invalidate_draw(PipeClient& pc) { pc.resolved_draw = false; }

int32_t pipe_resume(fb::FbDev* dev, PipeClient& pc, FileId file, uint32_t& budget) {
    const FixedScope scope(pc.fixed);
    return pc.copy.more ? tex_copy_turn(dev, pc, file, budget) : fixed_draw(dev, pc, file, budget);
}

uint32_t upload_head(GpuCmdOp op) { return op == GpuCmdOp::kBufWrite ? 4 : op == GpuCmdOp::kTexWrite ? 8 : 0; }

int32_t pipe_exec_lost(fb::FbDev* dev, PipeClient& pc, FileId file, const uint8_t* cmd, uint32_t words, const uint8_t* payload) {
    auto arg = [&](uint32_t i) { return i < words ? abi::rd_le32(cmd + i * 4) : 0u; };
    switch (abi::gpu_cmd_op(abi::rd_le32(cmd))) {
    case GpuCmdOp::kTexWrite: {
        // Text still needs its glyph atlas when the channel was lost during probe.
        // Only linear system-memory 2D surfaces can be written without the GPU.
        BoView v;
        if (words < 8 || !bo_view(dev, arg(1), file, v) || !(v.flags & abi::kGemFlag2d) ||
            v.fmt == abi::Fmt2d::kNative || !v.cpu || v.in_vram || v.tiled() || v.high || v.keyed)
            return abi::kErrReset;
        return surface_write(dev, v, cmd, words, payload ? payload : cmd + 32);
    }
    case GpuCmdOp::kPipeShaderDestroy: return words >= 2 ? shader_destroy(dev, pc, arg(1)) : abi::kErrInval;
    case GpuCmdOp::kPipeQueryDestroy: return words >= 2 ? query_destroy(dev, pc, arg(1)) : abi::kErrInval;
    case GpuCmdOp::kPipeQueryBegin: {
        const uint32_t type = arg(2) & 0xffu, stream = arg(2) >> 8;
        if (words < 4 || !arg(1) || type >= abi::kPipeQueryTypes || stream >= shader::kMaxVertexStreams) return abi::kErrInval;
        const auto t = static_cast<abi::PipeQueryType>(type);
        QueryObj* q = find_query(pc, arg(1));
        if (pc.active(t, stream) || (q && q->active)) return abi::kErrInval;
        if (!q) {
            if (pc.queries.size() >= 256u) return abi::kErrNoMem;
            if (!(q = make<QueryObj>())) return abi::kErrNoMem;
            if (!pc.queries.push(q)) return destroy(q), abi::kErrNoMem;
            q->id = arg(1);
        }
        query_reset(dev, *q);
        q->type = t, q->stream = stream, q->active = true, q->lost = true;
        pc.active_q[active_slot(t, stream)] = q;
        return 0;
    }
    case GpuCmdOp::kPipeQueryEnd: {
        QueryObj* q = find_query(pc, arg(1));
        if (words < 2 || !q || !q->active) return abi::kErrInval;
        q->active = false, q->lost = true;
        pc.active_q[active_slot(q->type, q->stream)] = nullptr;
        return 0;
    }
    default: return abi::kErrReset;
    }
}

int32_t pipe_exec(fb::FbDev* dev, PipeClient& pc, FileId file, const uint8_t* cmd, uint32_t words, uint32_t* slice,
                  const uint8_t* payload, uint32_t payload_shm_id, uint64_t payload_shm_off) {
    const auto op = abi::gpu_cmd_op(abi::rd_le32(cmd));
    if (no_shaders(dev, &pc) && op != GpuCmdOp::kTexWrite && op != GpuCmdOp::kBufWrite) return abi::kErrNotImpl;
    // Native batches may span state updates and draws. Drain before
    // changing attachments, modifying storage, queries or other operations.
    // exec_drm_cs also drains on every exit, including errors and yields.
    if (dev->pipe_raster_flush && dev->pipe_draw && op != GpuCmdOp::kBufWrite &&
        !(op >= GpuCmdOp::kPipeSetViewport && op <= GpuCmdOp::kPipeDrawIndexed) &&
        !(op == GpuCmdOp::kPipeClear && dev->pipe_batch_clear && dev->pipe_native_only && hw_mode(dev)) &&
        op != GpuCmdOp::kPipeBindShaders && !dev->pipe_raster_flush(dev, false)) return abi::kErrInval;
    const FixedScope scope(pc.fixed);
    uint32_t whole = ~0u;
    uint32_t& budget = slice ? *slice : whole;
    auto arg = [&](uint32_t i) { return i < words ? abi::rd_le32(cmd + i * 4) : 0u; };
    auto argf = [&](uint32_t i) { return f32(arg(i)); };
    auto need = [&](uint32_t n) { return words >= n; };
    auto viewport_at = [&](uint32_t i, pipe::Viewport& v) {
        for (uint32_t k = 0; k < 6; ++k)
            if (!finite(argf(i + k))) return false;
        constexpr float kLim = 32768.0f;
        v = {clampf(argf(i), -kLim, kLim), clampf(argf(i + 1), -kLim, kLim), clampf(argf(i + 2), -kLim, kLim),
             clampf(argf(i + 3), -kLim, kLim), clampf(argf(i + 4), 0.0f, 1.0f), clampf(argf(i + 5), 0.0f, 1.0f)};
        return true;
    };
    auto scissor_at = [&](uint32_t i, bool& on, pipe::Rect& r) {
        auto lim = [&](uint32_t k) { return arg(k) < 16384 ? arg(k) : 16384u; };
        on = arg(i) != 0, r = {lim(i + 1), lim(i + 2), lim(i + 3), lim(i + 4)};
    };
    pipe::State& st = pc.st;
    if (op >= GpuCmdOp::kPipeShaderCreate && pc.fixed && needs_shaders(op)) return abi::kErrNotImpl;
    switch (op) {
    case GpuCmdOp::kPipeFixedFragment: {
        if (!pc.fixed || !dev->fixed_fragment_ok) return abi::kErrNotImpl;
        const uint32_t n = arg(1), slots = arg(2);
        if (n > 16384 || slots > 6 || (!n && slots) || words != 3 + slots * 4 + (n + 3) / 4)
            return abi::kErrInval;
        float env[6][4]{};
        for (uint32_t i = 0; i < slots * 4; ++i)
            if (!finite(env[i / 4][i % 4] = argf(3 + i))) return abi::kErrInval;
        shader::Module* m = nullptr;
        if (n) {
            if (!(m = make<shader::Module>())) return abi::kErrNoMem;
            if (!shader::deserialize(cmd + 12 + slots * 16, n, *m) ||
                !m->arrays.empty() || !m->images.empty() || !m->sbufs.empty() ||
                m->cbufs.size() > 1 || (!m->cbufs.empty() && (m->cbufs[0].binding || m->cbufs[0].vec4s > slots)) ||
                !dev->fixed_fragment_ok(*m, env, slots)) return destroy(m), abi::kErrInval;
        }
        st.fs_ir = nullptr;
        destroy(pc.fixed_fs);
        pc.fixed_fs = m;
        pc.fixed_count = slots;
        __builtin_memcpy(pc.fixed_env, env, sizeof(env));
        st.dirty |= pipe::kDirtyShaders | pipe::kDirtyCbufs;
        pc.resolved_draw = false;
        return 0;
    }
    case GpuCmdOp::kPipeSetMatrix:
    case GpuCmdOp::kPipeSetClipPlane:
    case GpuCmdOp::kPipeSetLighting:
    case GpuCmdOp::kPipeSetLight:
    case GpuCmdOp::kPipeSetTexEnv:
    case GpuCmdOp::kPipeSetTexGen:
    case GpuCmdOp::kPipeSetFragment:
    case GpuCmdOp::kPipeSetPoint: return pc.fixed ? fixed_state(dev, pc, op, cmd, words) : abi::kErrNotImpl;
    case GpuCmdOp::kPipeShaderCreate:
        return need(3) && arg(2) <= (words - 3u) * 4u ? shader_create(dev, pc, arg(1), cmd + 12, arg(2)) : abi::kErrInval;
    case GpuCmdOp::kPipeShaderCreateBo: {
        BoView v;
        const uint32_t off = arg(3), n = arg(4);
        if (!need(5) || n == 0 || n > kMaxShaderWireBytes || !bo_view(dev, arg(2), file, v) || !v.cpu ||
            off > v.size || n > v.size - off)
            return abi::kErrInval;
        if (hw_mode(dev) && v.in_vram) gpu_wait_idle(dev); // written through the GPU
        if (dev->hw_lost) return abi::kErrReset;
        gpu::Vec<uint8_t> wire; // the client may have the BO mapped
        if (!wire.append(v.cpu + off, n)) return abi::kErrNoMem;
        return shader_create(dev, pc, arg(1), wire.data(), n);
    }
    case GpuCmdOp::kPipeShaderDestroy: return need(2) ? shader_destroy(dev, pc, arg(1)) : abi::kErrInval;
    case GpuCmdOp::kPipeBindShaders: {
        if (!need(3)) return abi::kErrInval;
        const ShaderObj* vs = arg(1) ? find_shader(pc, arg(1)) : nullptr;
        const ShaderObj* fs = arg(2) ? find_shader(pc, arg(2)) : nullptr;
        if ((arg(1) && (!vs || vs->ir->stage != shader::Stage::kVertex)) ||
            (arg(2) && (!fs || fs->ir->stage != shader::Stage::kFragment)))
            return abi::kErrInval;
        const uint32_t gid = need(4) ? arg(3) : 0;
        const ShaderObj* gs = gid ? find_shader(pc, gid) : nullptr;
        if (gid && (!gs || gs->ir->stage != shader::Stage::kGeometry)) return abi::kErrInval;
        const uint32_t tc = need(6) ? arg(4) : 0, te = need(6) ? arg(5) : 0;
        const ShaderObj *tcs = tc ? find_shader(pc, tc) : nullptr, *tes = te ? find_shader(pc, te) : nullptr;
        if ((tc && (!te || !tcs || tcs->ir->stage != shader::Stage::kTessCtrl)) || (te && (!tes || tes->ir->stage != shader::Stage::kTessEval)))
            return abi::kErrInval;
        pc.vs_id = arg(1), pc.fs_id = arg(2), pc.gs_id = gid, pc.tcs_id = tc, pc.tes_id = te, st.dirty |= pipe::kDirtyShaders;
        return 0;
    }
    case GpuCmdOp::kPipeSetTessellation: {
        abi::PipeCaps caps;
        pipe_caps(dev, caps);
        if (!(caps.features2 & abi::kPipeFeat2Tessellation)) return abi::kErrNotImpl;
        if (!need(8) || !arg(1) || arg(1) > caps.max_patch_vertices || arg(1) > shader::kMaxPatchVertices) return abi::kErrInval;
        st.patch_vertices = arg(1);
        for (uint32_t i = 0; i < 6; ++i) st.tess_levels[i] = argf(2 + i);
        st.dirty |= pipe::kDirtyShaders | pipe::kDirtyCbufs;
        return 0;
    }
    case GpuCmdOp::kPipeSetTargets: {
        const uint32_t n = arg(1);
        if (!need(5) || n > pipe::kMaxTargets || !need(5 + 3 * n)) return abi::kErrInval;
        st.ncolor = n, pc.zs_h = arg(2), pc.zs_level = arg(3), pc.zs_layer = arg(4);
        for (uint32_t i = 0; i < n; ++i)
            pc.color_h[i] = arg(5 + 3 * i), pc.color_level[i] = arg(6 + 3 * i), pc.color_layer[i] = arg(7 + 3 * i);
        const bool views = need(5 + 4 * n);
        for (uint32_t i = 0; i < n; ++i) pc.color_fmt[i] = views ? static_cast<PipeFmt>(arg(5 + 3 * n + i)) : PipeFmt::kNone;
        const uint32_t es = need(6 + 4 * n) ? arg(5 + 4 * n) : 0;
        if (es) {
            abi::PipeCaps caps;
            pipe_caps(dev, caps);
            if ((es & (es - 1)) || es > 16 || (es > 1 && !(caps.sample_counts & es))) return abi::kErrInval;
            if (es > 1 && !(caps.features2 & abi::kPipeFeat2EmptySamples)) return abi::kErrNotImpl;
        }
        const bool stencil = need(9 + 4 * n) && arg(6 + 4 * n) != kPipeNone;
        if (stencil) {
            abi::PipeCaps caps;
            pipe_caps(dev, caps);
            if (!(caps.features2 & abi::kPipeFeat2StencilTarget)) return abi::kErrNotImpl;
        }
        pc.stencil_h = stencil ? arg(6 + 4 * n) : kPipeNone, pc.stencil_level = stencil ? arg(7 + 4 * n) : 0, pc.stencil_layer = stencil ? arg(8 + 4 * n) : 0;
        pc.empty_samples = es, st.empty_samples = es ? es : 1;
        st.dirty |= pipe::kDirtyTargets;
        return resolve(dev, pc, file, false);
    }
    case GpuCmdOp::kPipeSetViewport:
        if (!need(7) || !viewport_at(1, st.vp)) return abi::kErrInval;
        st.views = 1, st.dirty |= pipe::kDirtyViewport;
        return 0;
    case GpuCmdOp::kPipeSetScissor:
        if (!need(6)) return abi::kErrInval;
        scissor_at(1, st.scissor_en, st.scissor);
        st.views = 1, st.dirty |= pipe::kDirtyViewport;
        return 0;
    case GpuCmdOp::kPipeSetViewports: {
        const uint32_t n = arg(1);
        if (!n || n > abi::kPipeMaxViewports || !need(2 + n * abi::kPipeViewportWords)) return abi::kErrInval;
        pipe::View v[abi::kPipeMaxViewports];
        for (uint32_t i = 0; i < n; ++i) {
            if (!viewport_at(2 + i * abi::kPipeViewportWords, v[i].vp)) return abi::kErrInval;
            scissor_at(8 + i * abi::kPipeViewportWords, v[i].scissor_en, v[i].scissor);
        }
        if (n > 1) {
            abi::PipeCaps caps;
            pipe_caps(dev, caps);
            if (!(caps.features2 & abi::kPipeFeat2MultiViewport)) return abi::kErrNotImpl;
        }
        st.vp = v[0].vp, st.scissor_en = v[0].scissor_en, st.scissor = v[0].scissor;
        for (uint32_t i = 1; i < n; ++i) st.more_views[i - 1] = v[i];
        st.views = n, st.dirty |= pipe::kDirtyViewport;
        return 0;
    }
    case GpuCmdOp::kPipeSetBlend: {
        if (!need(10) || arg(1) >= pipe::kMaxTargets) return abi::kErrInval;
        constexpr uint32_t kFactors = static_cast<uint32_t>(abi::PipeBlendFactor::kOneMinusSrc1Alpha);
        constexpr uint32_t kEqs = static_cast<uint32_t>(abi::PipeBlendEq::kMax);
        if (arg(3) > kFactors || arg(4) > kFactors || arg(6) > kFactors || arg(7) > kFactors || arg(5) > kEqs ||
            arg(8) > kEqs)
            return abi::kErrInval;
        constexpr uint32_t kSrc1 = static_cast<uint32_t>(abi::PipeBlendFactor::kSrc1Color);
        if (arg(3) >= kSrc1 || arg(4) >= kSrc1 || arg(6) >= kSrc1 || arg(7) >= kSrc1) {
            abi::PipeCaps caps;
            pipe_caps(dev, caps);
            if (!(caps.features & abi::kPipeFeatDualSrc)) return abi::kErrInval;
        }
        pipe::Blend& b = st.blend[arg(1)];
        b.enable = arg(2) != 0;
        b.src_rgb = static_cast<abi::PipeBlendFactor>(arg(3)), b.dst_rgb = static_cast<abi::PipeBlendFactor>(arg(4));
        b.eq_rgb = static_cast<abi::PipeBlendEq>(arg(5));
        b.src_a = static_cast<abi::PipeBlendFactor>(arg(6)), b.dst_a = static_cast<abi::PipeBlendFactor>(arg(7));
        b.eq_a = static_cast<abi::PipeBlendEq>(arg(8));
        b.color_mask = static_cast<uint8_t>(arg(9) & 0xf);
        st.dirty |= pipe::kDirtyBlend;
        return 0;
    }
    case GpuCmdOp::kPipeSetLogicOp:
        if (!need(3) || arg(2) > static_cast<uint32_t>(abi::PipeLogicOp::kSet)) return abi::kErrInval;
        for (pipe::Blend& b : st.blend) b.logic = arg(1) != 0, b.logic_op = static_cast<abi::PipeLogicOp>(arg(2));
        st.dirty |= pipe::kDirtyBlend;
        return 0;
    case GpuCmdOp::kPipeSetStipple:
        if (!need(35) || arg(1) < 1 || arg(1) > 256) return abi::kErrInval;
        st.rs.line_factor = static_cast<uint16_t>(arg(1)), st.rs.line_pattern = static_cast<uint16_t>(arg(2));
        for (uint32_t i = 0; i < 32; ++i) st.rs.poly_stipple[i] = arg(3 + i);
        st.dirty |= pipe::kDirtyRaster;
        return 0;
    case GpuCmdOp::kPipeSetSamples:
        if (!need(3) || (arg(2) & ~(abi::kPipeMsAlphaToCoverage | abi::kPipeMsAlphaToOne))) return abi::kErrInval;
        st.ms.mask = arg(1);
        st.ms.min_shading = need(4) && argf(3) > 0.0f ? (argf(3) < 1.0f ? argf(3) : 1.0f) : 0.0f;
        st.ms.alpha_to_coverage = arg(2) & abi::kPipeMsAlphaToCoverage, st.ms.alpha_to_one = arg(2) & abi::kPipeMsAlphaToOne;
        st.dirty |= pipe::kDirtyRaster;
        return 0;
    case GpuCmdOp::kPipeSetBlendColor:
        if (!need(5)) return abi::kErrInval;
        for (uint32_t i = 0; i < 4; ++i) st.blend_color[i] = finite(argf(1 + i)) ? argf(1 + i) : 0.0f;
        st.dirty |= pipe::kDirtyBlend;
        return 0;
    case GpuCmdOp::kPipeSetDepthStencil:
        if (!need(17)) return abi::kErrInval;
        st.ds.depth_test = arg(1) & abi::kPipeDsDepthTest, st.ds.depth_write = arg(1) & abi::kPipeDsDepthWrite;
        st.ds.stencil = arg(1) & abi::kPipeDsStencil;
        st.ds.depth_func = static_cast<abi::PipeCompare>(arg(2) & 7);
        st.ds.front = stencil(cmd + 12), st.ds.back = stencil(cmd + 40);
        st.ds.bounds = arg(1) & abi::kPipeDsDepthBounds;
        if (st.ds.bounds) {
            abi::PipeCaps caps;
            pipe_caps(dev, caps);
            if (!need(19) || !(caps.features2 & abi::kPipeFeat2DepthBounds)) return abi::kErrInval;
            st.ds.zmin = argf(17), st.ds.zmax = argf(18);
        }
        st.dirty |= pipe::kDirtyDs;
        return 0;
    case GpuCmdOp::kPipeSetRaster: {
        if (!need(11) || arg(2) > 3 || arg(3) > 2 || arg(4) > 2) return abi::kErrInval;
        pipe::Raster& r = st.rs;
        r.flags = arg(1), r.cull = static_cast<abi::PipeCull>(arg(2));
        r.poly_front = static_cast<abi::PipePolyMode>(arg(3)), r.poly_back = static_cast<abi::PipePolyMode>(arg(4));
        r.offset_factor = finite(argf(5)) ? argf(5) : 0.0f, r.offset_units = finite(argf(6)) ? argf(6) : 0.0f;
        r.offset_clamp = finite(argf(7)) ? argf(7) : 0.0f;
        r.point_size = clampf(argf(8), 0.125f, pipe::kMaxPointSize), r.line_width = clampf(argf(9), 0.125f, pipe::kMaxLineWidth);
        r.clip_mask = arg(10) & 0xff;
        r.coord_row = need(12) && arg(11) <= 1u << 16 ? arg(11) : abi::kPipeNone;
        st.dirty |= pipe::kDirtyRaster;
        return 0;
    }
    case GpuCmdOp::kPipeSetVertexBuffer:
        if (!need(6) || arg(1) >= pipe::kMaxVertexBuffers || arg(4) > 2048) return abi::kErrInval;
        pc.vb[arg(1)] = {arg(2), arg(3), arg(4), arg(5)};
        st.dirty |= pipe::kDirtyVertex;
        return 0;
    case GpuCmdOp::kPipeSetVertexAttribs: {
        const uint32_t n = arg(1);
        if (!need(2) || n > pipe::kMaxAttribs || !need(2 + 4 * n)) return abi::kErrInval;
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t loc = arg(2 + 4 * i), slot = arg(3 + 4 * i), fmt = arg(4 + 4 * i), off = arg(5 + 4 * i);
            if (loc >= pipe::kMaxAttribs || slot >= pipe::kMaxVertexBuffers || off > 2047 ||
                !pipe::fmt_is_vertex(static_cast<PipeFmt>(fmt)))
                return abi::kErrInval;
            st.attrib[i] = {static_cast<uint8_t>(loc), static_cast<uint8_t>(slot), static_cast<PipeFmt>(fmt), off};
        }
        st.nattrib = n, st.dirty |= pipe::kDirtyVertex;
        return 0;
    }
    case GpuCmdOp::kPipeSetAttribValue:
        if (!need(6) || arg(1) >= pipe::kMaxAttribs) return abi::kErrInval;
        for (uint32_t i = 0; i < 4; ++i) st.attrib_value[arg(1)][i] = arg(2 + i);
        st.dirty |= pipe::kDirtyVertex;
        return 0;
    case GpuCmdOp::kPipeSetIndexBuffer:
        if (!need(6) || (arg(3) != 1 && arg(3) != 2 && arg(3) != 4)) return abi::kErrInval;
        pc.ib = {arg(1), arg(2), arg(3), arg(4), arg(5)};
        st.dirty |= pipe::kDirtyVertex;
        return 0;
    case GpuCmdOp::kPipeSetEdgeFlags:
        if (!need(4)) return abi::kErrInval;
        pc.edge = {arg(1), arg(2), arg(3)};
        st.dirty |= pipe::kDirtyVertex;
        return 0;
    case GpuCmdOp::kPipeSetStreamOut: {
        const uint32_t nb = arg(1) & ~abi::kPipeStreamAppend, nd = arg(2), at = 3 + 4 * nb;
        if (!need(3) || nb > abi::kPipeMaxStreamBuffers || nd > abi::kPipeMaxStreamDecls || !need(at + 3 * nd)) return abi::kErrInval;
        pc.nso = 0;
        if (!pc.so_decls.resize(nd)) return abi::kErrNoMem;
        uint32_t end[abi::kPipeMaxStreamBuffers] = {}, xfb_max = 0, streams = 1;
        for (uint32_t i = 0; i < nb; ++i) {
            const StreamBind b{arg(3 + 4 * i), arg(4 + 4 * i), arg(5 + 4 * i), arg(6 + 4 * i)};
            if (((b.offset | b.size | b.stride) & 3u) || b.stride > 2048u) return abi::kErrInval;
            pc.so[i] = b;
        }
        for (uint32_t i = 0; i < nd; ++i) {
            const uint32_t out = arg(at + 3 * i), c = arg(at + 1 + 3 * i), off = arg(at + 2 + 3 * i);
            const uint32_t first = c & 0xffu, n = c >> 8 & 0xffu, buf = c >> 16 & 0xffu, stream = c >> 24;
            if (buf >= nb || (end[buf] && stream != pc.so[buf].stream) || !n || first + n > 4u || (off & 3u) || off < end[buf] || off > pc.so[buf].stride ||
                n * 4u > pc.so[buf].stride - off)
                return abi::kErrInval;
            end[buf] = off + n * 4u, pc.so[buf].stream = stream;
            if (!xfb_max) {
                abi::PipeCaps caps;
                pipe_caps(dev, caps);
                xfb_max = caps.max_xfb_components ? caps.max_xfb_components : ~0u;
                if (caps.max_vertex_streams) streams = caps.max_vertex_streams;
            }
            if (end[buf] / 4u > xfb_max || stream >= shader::kMaxVertexStreams) return abi::kErrInval;
            if (stream >= streams) return abi::kErrNotImpl;
            pc.so_decls[i] = {static_cast<shader::Sem>(out & 0xffu), static_cast<uint8_t>(out >> 8), static_cast<uint8_t>(first),
                              static_cast<uint8_t>(n), static_cast<uint8_t>(buf), static_cast<uint16_t>(off), static_cast<uint8_t>(stream)};
        }
        pc.nso = nb, pc.so_append = arg(1) & abi::kPipeStreamAppend, st.dirty |= pipe::kDirtyVertex;
        for (uint32_t& v : pc.so_vertices)
            if (nb && !pc.so_append) v = 0;
        return 0;
    }
    case GpuCmdOp::kPipeSetConstants: {
        const uint32_t stage = arg(1), binding = arg(2), n = arg(3);
        if (!need(4) || stage >= pipe::kStages || binding >= pipe::kMaxCbufs || n > kMaxInlineCbuf ||
            n > (words - 4u) * 4u)
            return abi::kErrInval;
        Vec<uint8_t>& d = pc.cb_data[stage][binding];
        d.clear();
        if (!d.append(cmd + 16, n) || !d.resize((n + 15) & ~15u)) return abi::kErrNoMem;
        pc.cb[stage][binding] = {};
        st.dirty |= pipe::kDirtyCbufs;
        return 0;
    }
    case GpuCmdOp::kPipeBindConstBuffer: {
        const uint32_t stage = arg(1), binding = arg(2);
        if (!need(6) || stage >= pipe::kStages || binding >= pipe::kMaxCbufs || arg(5) > kMaxInlineCbuf)
            return abi::kErrInval;
        pc.cb[stage][binding] = {arg(3), arg(4), arg(5)};
        pc.cb_data[stage][binding].reset();
        st.dirty |= pipe::kDirtyCbufs;
        return 0;
    }
    case GpuCmdOp::kPipeSetTexture: {
        const uint32_t stage = arg(1), unit = arg(2);
        if (!need(8) || stage >= pipe::kStages || unit >= pipe::kMaxUnits ||
            arg(4) > static_cast<uint32_t>(abi::PipeTexTarget::k2DMSArray) || arg(4) == static_cast<uint32_t>(abi::PipeTexTarget::kBuffer))
            return abi::kErrInval;
        TexBind& b = pc.tex[stage][unit];
        b = {};
        b.handle = arg(3), b.target = arg(4), b.base = arg(6), b.max = arg(7);
        b.first_layer = need(10) ? arg(8) : 0, b.layers = need(10) ? arg(9) : 0;
        b.fmt = need(11) ? static_cast<PipeFmt>(arg(10)) : PipeFmt::kNone;
        for (uint32_t k = 0; k < 4; ++k) {
            const uint8_t s = static_cast<uint8_t>(arg(5) >> (8 * k));
            b.swizzle[k] = s <= abi::kPipeSwz1 ? s : abi::kPipeSwz0;
        }
        st.dirty |= pipe::kDirtyTextures;
        return 0;
    }
    case GpuCmdOp::kPipeSetTexBuffer: {
        const uint32_t stage = arg(1), unit = arg(2), fmt = arg(4);
        if (!need(7) || stage >= pipe::kStages || unit >= pipe::kMaxUnits || fmt >= static_cast<uint32_t>(PipeFmt::kCount) ||
            !pipe::fmt_is_texel(static_cast<PipeFmt>(fmt)) || pipe::fmt_info(static_cast<PipeFmt>(fmt)).compressed)
            return abi::kErrInval;
        abi::PipeCaps caps;
        pipe_caps(dev, caps);
        uint32_t can = 0;
        if (!caps.max_texel_buffer || (!pipe::fmt_is_texture(static_cast<PipeFmt>(fmt)) &&
                                       (!pipe_fmt_caps(dev, static_cast<PipeFmt>(fmt), can) || !(can & abi::kFmtCapTexBuffer))) ||
            !caps_texture(dev, static_cast<PipeFmt>(fmt), &pc))
            return abi::kErrNotImpl;
        if (!arg(6) || arg(6) > caps.max_texel_buffer) return abi::kErrInval;
        TexBind& b = pc.tex[stage][unit];
        b = {};
        b.handle = arg(3), b.target = static_cast<uint32_t>(abi::PipeTexTarget::kBuffer);
        b.fmt = static_cast<PipeFmt>(fmt), b.offset = arg(5), b.elements = arg(6);
        for (uint32_t k = 0; need(8) && k < 4; ++k) {
            const uint8_t s = static_cast<uint8_t>(arg(7) >> (8 * k));
            b.swizzle[k] = s <= abi::kPipeSwz1 ? s : abi::kPipeSwz0;
        }
        st.dirty |= pipe::kDirtyTextures;
        return 0;
    }
    case GpuCmdOp::kPipeSetSampler: {
        const uint32_t stage = arg(1), unit = arg(2);
        if (!need(18) || stage >= pipe::kStages || unit >= pipe::kMaxUnits) return abi::kErrInval;
        constexpr uint32_t kWrap = static_cast<uint32_t>(abi::PipeWrap::kClamp);
        if (arg(3) > kWrap || arg(4) > kWrap || arg(5) > kWrap || arg(6) > 1 || arg(7) > 1 || arg(8) > 2 ||
            (arg(13) != kPipeNone && arg(13) > 7))
            return abi::kErrInval;
        constexpr uint32_t kMirrorClamp = static_cast<uint32_t>(abi::PipeWrap::kMirrorClampToEdge);
        if (arg(3) == kMirrorClamp || arg(4) == kMirrorClamp || arg(5) == kMirrorClamp) {
            abi::PipeCaps caps;
            pipe_caps(dev, caps);
            if (!(caps.features2 & abi::kPipeFeat2MirrorClamp)) return abi::kErrNotImpl;
        }
        pipe::Sampler& s = st.tex[stage][unit].samp;
        for (uint32_t k = 0; k < 3; ++k) s.wrap[k] = static_cast<abi::PipeWrap>(arg(3 + k));
        s.min = static_cast<abi::PipeFilter>(arg(6)), s.mag = static_cast<abi::PipeFilter>(arg(7));
        s.mip = static_cast<abi::PipeMipFilter>(arg(8));
        s.lod_bias = clampf(argf(9), -pipe::kMaxLodBias, pipe::kMaxLodBias), s.min_lod = clampf(argf(10), -1000.0f, 1000.0f);
        s.max_lod = clampf(argf(11), -1000.0f, 1000.0f);
        s.max_aniso = arg(12) < 1 ? 1 : (arg(12) > 16 ? 16 : arg(12));
        s.compare = arg(13);
        const uint32_t border[4] = {arg(14), arg(15), arg(16), arg(17)};
        __builtin_memcpy(s.border, border, sizeof(border));
        if (need(19) && (arg(18) & ~(abi::kPipeSamplerUnnormalized | abi::kPipeSamplerCubeFaces))) return abi::kErrInval;
        s.cube_faces = need(19) && (arg(18) & abi::kPipeSamplerCubeFaces);
        s.unnormalized = need(19) && (arg(18) & abi::kPipeSamplerUnnormalized);
        s.max_lod_bias = need(20) ? clampf(argf(19), 0.0f, pipe::kMaxLodBias) : pipe::kMaxLodBias;
        st.dirty |= pipe::kDirtyTextures;
        return 0;
    }
    case GpuCmdOp::kPipeBindCompute: {
        if (!need(2)) return abi::kErrInval;
        const uint32_t id = arg(1) == kPipeNone ? 0 : arg(1);
        const ShaderObj* cs = id ? find_shader(pc, id) : nullptr;
        if (id && (!cs || cs->ir->stage != shader::Stage::kCompute)) return abi::kErrInval;
        pc.cs_id = id, st.dirty |= pipe::kDirtyCompute;
        return 0;
    }
    case GpuCmdOp::kPipeSetStorageBuffer: {
        const uint32_t stage = arg(1), slot = arg(2);
        if (!need(6) || stage >= pipe::kStages || slot >= pipe::kMaxStorageBufs) return abi::kErrInval;
        if (stage != pipe::kStageCs) {
            abi::PipeCaps caps;
            pipe_caps(dev, caps);
            const uint32_t n = pipe::gfx_storage_bufs(caps, stage == pipe::kStageFs);
            if (!n) return abi::kErrNotImpl;
            if (slot >= n || slot >= pipe::kMaxGfxStorageBufs) return abi::kErrInval;
            pc.gfx_sbuf[stage][slot] = {arg(3), arg(4), arg(5)};
            st.dirty |= pipe::kDirtyCbufs;
            return 0;
        }
        pc.sbuf[slot] = {arg(3), arg(4), arg(5)};
        st.dirty |= pipe::kDirtyCompute;
        return 0;
    }
    case GpuCmdOp::kPipeSetImage: {
        const uint32_t stage = arg(1), slot = arg(2), fmt = arg(4);
        if (!need(8) || stage >= pipe::kStages || slot >= pipe::kMaxImages ||
            (fmt != kPipeNone && fmt >= static_cast<uint32_t>(PipeFmt::kCount)))
            return abi::kErrInval;
        if (const int32_t r = gfx_image_slot(dev, stage, slot)) return r;
        if (fmt != kPipeNone && !caps_texture(dev, static_cast<PipeFmt>(fmt), &pc)) return abi::kErrNotImpl;
        ImgBind& b = stage == pipe::kStageCs ? pc.img[slot] : pc.gfx_img[stage][slot];
        b = {};
        b.handle = arg(3), b.fmt = fmt == kPipeNone ? PipeFmt::kNone : static_cast<PipeFmt>(fmt);
        b.level = arg(5), b.first_layer = arg(6), b.layers = arg(7);
        st.dirty |= stage == pipe::kStageCs ? pipe::kDirtyCompute : pipe::kDirtyCbufs;
        return 0;
    }
    case GpuCmdOp::kPipeSetStorageTexelBuffer: {
        const uint32_t stage = arg(1), slot = arg(2), h = arg(3), fmt = arg(4);
        if (!need(7) || stage >= pipe::kStages || slot >= pipe::kMaxImages) return abi::kErrInval;
        if (const int32_t r = gfx_image_slot(dev, stage, slot)) return r;
        ImgBind& b = stage == pipe::kStageCs ? pc.img[slot] : pc.gfx_img[stage][slot];
        b = {};
        st.dirty |= stage == pipe::kStageCs ? pipe::kDirtyCompute : pipe::kDirtyCbufs;
        if (h == kPipeNone) return 0;
        if (fmt >= static_cast<uint32_t>(PipeFmt::kCount) || !pipe::fmt_is_texture(static_cast<PipeFmt>(fmt)) ||
            pipe::fmt_info(static_cast<PipeFmt>(fmt)).compressed || pipe::fmt_info(static_cast<PipeFmt>(fmt)).kind == pipe::kDepth)
            return abi::kErrInval;
        if (!caps_texture(dev, static_cast<PipeFmt>(fmt), &pc)) return abi::kErrNotImpl;
        abi::PipeCaps caps;
        pipe_caps(dev, caps);
        if (!arg(6) || arg(6) > caps.max_texel_buffer) return abi::kErrInval;
        b.handle = h, b.fmt = static_cast<PipeFmt>(fmt), b.buffer = true, b.first_layer = arg(5), b.layers = arg(6);
        return 0;
    }
    case GpuCmdOp::kPipeDispatch: {
        if (!need(4) || arg(1) > pipe::kMaxGroups || arg(2) > pipe::kMaxGroups || arg(3) > pipe::kMaxGroups) return abi::kErrInval;
        if (!arg(1) || !arg(2) || !arg(3)) return 0;
        pipe::Dispatch d;
        d.groups[0] = arg(1), d.groups[1] = arg(2), d.groups[2] = arg(3);
        return run_dispatch(dev, pc, file, d);
    }
    case GpuCmdOp::kPipeDispatchIndirect: {
        BoView v;
        pipe::Dispatch d;
        if (!need(3) || (arg(2) & 3) || !bo_view(dev, arg(1), file, v) || v.high || !v.cpu ||
            !bo_mem(dev, v, arg(2), 12, d.indirect))
            return abi::kErrInval;
        return run_dispatch(dev, pc, file, d, v.cpu + arg(2));
    }
    case GpuCmdOp::kPipeDraw: {
        if (!need(6)) return abi::kErrInval;
        pipe::Draw d;
        d.prim = static_cast<abi::PipePrim>(arg(1)), d.first = arg(2), d.count = arg(3);
        d.instances = arg(4), d.base_instance = arg(5);
        return run_draw(dev, pc, file, d, budget);
    }
    case GpuCmdOp::kPipeDrawIndexed: {
        if (!need(7)) return abi::kErrInval;
        pipe::Draw d;
        d.indexed = true, d.prim = static_cast<abi::PipePrim>(arg(1)), d.first = arg(2), d.count = arg(3);
        d.base_vertex = static_cast<int32_t>(arg(4)), d.instances = arg(5), d.base_instance = arg(6);
        if (need(9) && arg(7) <= arg(8)) d.min_index = arg(7), d.max_index = arg(8);
        return run_draw(dev, pc, file, d, budget);
    }
    case GpuCmdOp::kPipeClear: {
        if (!need(8)) return abi::kErrInval;
        pipe::Clear c;
        c.mask = arg(1);
        // non-finite words stay out of float registers: x87 loads quiet signalling NaN patterns of integer clears
        for (uint32_t i = 0; i < 4; ++i) {
            const uint32_t u = arg(2 + i);
            c.color_bits[i] = u;
            c.color[i] = (u & 0x7f800000u) != 0x7f800000u ? f32(u) : 0.0f;
        }
        c.depth = argf(6), c.stencil = static_cast<uint8_t>(arg(7));
        if (const int32_t r = resolve(dev, pc, file, false)) return r;
        // only floating-point depth buffers keep values outside [0, 1] (GL 4.6 section 17.4.3)
        if (st.zs.fmt != abi::PipeFmt::kZ32Float && st.zs.fmt != abi::PipeFmt::kZ32FloatS8X24Uint) c.depth = clampf(c.depth, 0.0f, 1.0f);
        uint32_t layers = st.zs.layers;
        for (uint32_t i = 0; i < st.ncolor; ++i) layers = st.color[i].layers > layers ? st.color[i].layers : layers;
        if (layers == 1) return run_clear(dev, pc, file, c);
        uint32_t count[pipe::kMaxTargets], zs_first = pc.zs_layer, stencil_first = pc.stencil_layer;
        for (uint32_t i = 0; i < st.ncolor; ++i) count[i] = st.color[i].layers;
        const uint32_t zs_count = st.zs.layers;
        (void)layer_range(zs_first, 1), (void)layer_range(stencil_first, 1);
        for (uint32_t l = 0; l < layers; ++l) {
            st.zs = st.stencil = {}, st.dirty |= pipe::kDirtyTargets;
            for (uint32_t i = 0; i < st.ncolor; ++i) {
                uint32_t first = pc.color_layer[i];
                (void)layer_range(first, 1);
                st.color[i] = {};
                if (pc.color_h[i] != kPipeNone && l < count[i])
                    (void)surface(dev, file, pc.color_h[i], false, pc.color_level[i], first + l, st.color[i], pc.color_fmt[i]);
            }
            if (pc.zs_h != kPipeNone && l < zs_count) (void)surface(dev, file, pc.zs_h, true, pc.zs_level, zs_first + l, st.zs);
            if (pc.stencil_h != kPipeNone && l < zs_count) (void)surface(dev, file, pc.stencil_h, true, pc.stencil_level, stencil_first + l, st.stencil);
            if (const int32_t r = run_clear(dev, pc, file, c)) return r;
        }
        return 0;
    }
    case GpuCmdOp::kBufWrite: {
        BoView v;
        const uint32_t off = arg(2), n = arg(3);
        if (!need(4) || n > (words - 4u) * 4u || !bo_view(dev, arg(1), file, v) || off > v.size || n > v.size - off || v.tiled())
            return abi::kErrInval;
        // Host inputs are already captured in private uploads. VRAM writes
        // can overwrite a queued sampler or target and must remain ordered.
        if (dev->pipe_draw && dev->pipe_raster_flush && (v.in_vram || v.high || !dev->pipe_buf_sys) &&
            !dev->pipe_raster_flush(dev, false)) return abi::kErrInval;
        return bo_write(dev, v, off, payload ? payload : cmd + 16, n) ? 0 : abi::kErrInval;
    }
    case GpuCmdOp::kTexWrite:
        return need(8) ? tex_write(dev, file, cmd, words, payload ? payload : cmd + 32,
                                   payload ? payload_shm_id : 0u, payload ? payload_shm_off : 0u)
                       : abi::kErrInval;
    case GpuCmdOp::kPipeCopyBuffer:
        return need(6) ? buf_copy(dev, file, arg(1), arg(2), arg(3), arg(4), arg(5)) : abi::kErrInval;
    case GpuCmdOp::kPipeBlit: return need(16) ? blit(dev, file, cmd) : abi::kErrInval;
    case GpuCmdOp::kPipeBlitRegion: return need(21) ? blit_region(dev, file, cmd) : abi::kErrInval;
    case GpuCmdOp::kPipeQueryBegin: return need(4) ? query_begin(dev, pc, arg(1), arg(2), arg(3)) : abi::kErrInval;
    case GpuCmdOp::kPipeQueryEnd: return need(2) ? query_end(dev, pc, arg(1)) : abi::kErrInval;
    case GpuCmdOp::kPipeQueryDestroy: return need(2) ? query_destroy(dev, pc, arg(1)) : abi::kErrInval;
    case GpuCmdOp::kPipeCopyTexBuffer:
        if (!need(14)) return abi::kErrInval;
        pc.copy = {};
        __builtin_memcpy(pc.copy.cmd, cmd, sizeof(pc.copy.cmd));
        return tex_copy_turn(dev, pc, file, budget);
    default: return abi::kErrInval;
    }
}

int32_t pipe_query_result(fb::FbDev* dev, PipeClient& pc, uint32_t id, bool wait, abi::PipeQueryResult& out, bool gone) {
    out = {};
    out.size = sizeof(out);
    const QueryObj* q = find_query(pc, id);
    if (!q || q->active) return abi::kErrInval;
    uint64_t hw = 0;
    gone |= dev->hw_lost;
    fb::QueryState s = !q->hw                 ? fb::QueryState::kReady
                       : dev->pipe_query_result ? dev->pipe_query_result(dev, q->hw, wait && !gone, hw)
                                                : fb::QueryState::kLost;
    if (gone && s == fb::QueryState::kPending) s = fb::QueryState::kLost;
    if (s == fb::QueryState::kPending) return wait ? abi::kErrIo : 0;
    bool lost = q->lost || s == fb::QueryState::kLost;
    if (s == fb::QueryState::kLost && pc.losses) {
        // Requests carry work of several clients: it is lost for those the reset took something from
        if (!dev->hw_work && !pc.losses->since(q->losses)) ++pc.losses->unknown;
        lost = pc.losses->since(q->losses);
    }
    out.available = lost ? abi::kPipeQueryLost : abi::kPipeQueryReady;
    if (!lost) out.value = hw + q->sw;
    return 0;
}

// FbDev::draw_tris of a batch, or the software pipe when the driver would draw st in a closest mode (driver tests)
bool pipe_fixed_tris(fb::FbDev* dev, const gpu::pipe::State& st, const fb::tnl::Batch& b, const fb::ColorSurf& color) {
    const char *why = nullptr, *kept;
    const FixedRoute r = fixed_sw_check(dev, st, color, why, kept);
    if (r == FixedRoute::kHw) return dev->draw_tris(dev, st, b);
    g_fixed_sw->color = color, g_fixed_sw->units = fb::tnl::tex_units(st), g_fixed_sw->why = why;
    return r == FixedRoute::kSw ? fixed_sw_tris(dev, st, b) : fixed_batch_tris(dev, st, b);
}

int32_t pipe_sw_layout_draw(fb::FbDev* dev, const gpu::pipe::State& st, const gpu::pipe::Draw& d, const fb::ColorSurf* colors, const char*& why) {
    return sw_layout_draw(dev, st, d, colors, nullptr, nullptr, why);
}

int32_t pipe_sw_layout_clear(fb::FbDev* dev, const gpu::pipe::State& st, const gpu::pipe::Clear& c, const fb::ColorSurf* colors, const char*& why) {
    return sw_layout_clear(dev, st, c, colors, why);
}

} // namespace gpusrv
