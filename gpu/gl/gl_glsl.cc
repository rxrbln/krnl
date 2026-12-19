// OpenGL 2.1 GLSL programs, uniforms, generic attributes and draws on the programmable pipeline
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/util/bc.h"
#include "core/util/sw_fmt.h"
#include "gl/gl_pipe.h"
#include "gl/gl_spans.h"
#include "core/mem.h"
#include "core/shader/fmath.h"
#include "core/shader/glsl.h"
#include "core/shader/interp.h"
#include "core/shader/spirv.h"
#include "core/vec.h"
#include "common/session.h"
#ifdef GL_STATE_VERIFY
#include <cstdio>
#include <cstdlib>
#endif

namespace glint {

namespace {

namespace sl = gpu::shader::glsl;
using abi::GpuCmdOp;
using gpu::Vec;

constexpr GLenum kGlClampToBorder = 0x812Du;
constexpr uint32_t kMaxAttribs = gpu::pipe::kMaxAttribs;
constexpr uint32_t kMaxUnits = gpu::pipe::kMaxUnits;

inline uint32_t fbits(float f) { return __builtin_bit_cast(uint32_t, f); }
// Bits of a float that may hold an integer or half of a double
inline uint32_t bits_at(const float* p) {
    uint32_t v;
    __builtin_memcpy(&v, p, 4);
    return v;
}

struct ShaderObj {
    GLenum type = 0;
    bool del = false, compiled = false;
    uint32_t refs = 0;
    Vec<char> src;
    Vec<uint32_t> module; // SPIR-V of glShaderBinary, kept until it is specialized
    bool spirv = false, specialized = false;
    sl::Shader sh;
};

struct BuiltinRef {
    uint32_t uniform;
    uint16_t kind, index;
};

// Fragment shader with lowered state: alpha function code and replaced texture coordinate sets
struct FsVariant {
    // clamp: colour outputs to [0, 1]; flat: the unqualified one of two colours; up: dFdy for bottom-up targets;
    // unmask: gl_SampleMask has no effect, of gl_SampleMaskIn only bit 0 is left
    uint32_t af, coords, faces, clamp, flat, up, unmask, id;
};

constexpr uint32_t kFragIndex1 = 1u << 31;
static_assert(sl::kLinkStages == kGlStages);
struct ProgObj {
    bool del = false, linked = false, validated = false;
    bool exec = false; // executables of the last successful link (kept in use across a failed relink)
    Vec<GLuint> attached;
    Vec<char> bind_names;
    Vec<uint32_t> bind_off, bind_loc;
    Vec<uint32_t> frag_off, frag_loc; // glBindFragDataLocation, names in bind_names; kFragIndex1 for index 1
    Vec<char> cap_names;              // glTransformFeedbackVaryings, used by the next link
    Vec<uint32_t> cap_off;
    bool cap_separate = false;
    sl::Program prg;
    Vec<char> log;
    uint32_t vs_id = 0, fs_id = 0, gs_id = 0, tc_id = 0, te_id = 0, cs_id = 0;
    int8_t fs_ddy = -1; // the fragment shader has y derivatives, -1 before the first draw
    int8_t views = -1;   // the last vertex stage selects a viewport
    int8_t fs_mask = -1; // the same for gl_SampleMask and gl_SampleMaskIn
    Vec<uint32_t> cb[sl::kLinkStages]; // uniform storage per stage, 4 words per vec4 slot
    Vec<uint8_t> units;  // GL texture unit per sampler index
    int8_t clash = 0;    // samplers of different types share a unit, -1 when units changed
    Vec<uint32_t> block_bind;          // uniform buffer binding point per block
    Vec<uint32_t> storage_bind;        // shader storage buffer binding point per storage block
    Vec<uint8_t> image_unit;           // GL image unit per image index
    const ProgObj* blk_src = nullptr;  // program whose blocks this derived one reads
    Vec<BuiltinRef> builtins;
    uint32_t cb_gen[sl::kLinkStages] = {1, 1, 1, 1, 1}, cb_h[sl::kLinkStages] = {}, cb_h_bytes[sl::kLinkStages] = {};
    Vec<FsVariant> fs_variants;
    // Variants of the last stage before rasterization, created on demand
    uint32_t vs_clip_id[2] = {}; // clipping gl_Position against user planes, raw and colour clamped
    uint32_t vs_raw_id = 0;      // without the colour clamp
    bool user_fs = false;  // the fragment stage is an application program (alpha test lowered into it)
    const ArbProg* arb[2] = {}; // ARB programs of the stages, parameters at slot arb_base[stage] of their buffer
    uint32_t arb_base[2] = {};
    Vec<gpu::shader::arb::State> arb_extra; // state the colour-material lowering reads, from slot arb_extra_base
    uint32_t arb_extra_base = 0;
    gpu::shader::interp::Program* vs_cpu = nullptr; // vertex stage on the CPU (raster position)
    bool own_vs = false, own_fs = false;             // GLSL: shaders of the stage attached at link
    const ProgObj* mix_src = nullptr;                // GLSL program whose missing stage an ARB program fills
    uint32_t mix_gen[2] = {};                        // mix_src constants copied as of its cb_gen per stage
    uint64_t sg_seen[kSgCount] = {}; // state generations the built-in uniforms and ARB parameters were updated for
    uint32_t sg_stale = kSgAll;      // groups to update regardless of sg_seen (constants replaced)
    uint32_t pvm = 0;                // fixed-function hardware: per-vertex materials among the attributes
    bool separable = false, retrievable = false; // glProgramParameteri, used by the next link
    bool linked_retrievable = false;             // GL_PROGRAM_BINARY_RETRIEVABLE_HINT as of the last link
    uint32_t draw_param[3][2] = {};          // uniforms of each DrawParam + 1, 0 if unused: the ARB name and the one of GLSL 4.60
    uint32_t num_samples = 0;                // the same of gl_NumSamples
    uint32_t pipe_refs = 0;                  // stages of pipeline objects using the program
    ProgObj* join_src[sl::kLinkStages] = {}; // programs this one joins
    uint32_t join_gen[sl::kLinkStages] = {}; // their cb_gen the constants were copied at
};

enum : uint8_t { kObjFree, kObjShader, kObjProgram };
struct Obj {
    uint8_t kind;
    ShaderObj* s;
    ProgObj* p;
};

struct MirrorRing {
    uint32_t handles[95], count, next;
    uint32_t frame, replacements;
};

struct Mirror {
    MirrorRing* spares;
    uint32_t handle, bytes;
    bool dirty;   // the CPU copy is newer
    Spans parts;  // unless dirty: what is newer in it
    bool gpu;     // the GPU copy is newer
    uint32_t gen; // data generation (GlslState::buf_seq at the last change), 0 before any data
};

// Index range [lo, hi] of count indices of ib bytes at byte off of buffer buf with data generation gen; buf 0: free slot
struct IdxRange {
    uint32_t buf, off, count, gen, lo, hi;
    uint8_t ib;
    RestartCut cut; // without the indices equal to it
};

// Recorded quads and polygons with outlined or point faces need two passes: triangles to record, then the outlines
// kProbe captures for libGL itself and leaves the feedback state of the application alone
enum class CapPass : uint8_t { kBoth, kRecord, kDraw, kProbe };

// Stage number of binding stage s in pipe commands
constexpr uint32_t pipe_stage(uint32_t s) {
    constexpr uint32_t kStage[kBindStages] = {0, 1, gpu::pipe::kStageGs, gpu::pipe::kStageTcs, gpu::pipe::kStageTes, gpu::pipe::kStageCs};
    return kStage[s];
}
// Pipe shader of link stage s, 0 without one
uint32_t& stage_id(ProgObj& p, uint32_t s) {
    uint32_t* const ids[sl::kLinkStages] = {&p.vs_id, &p.fs_id, &p.gs_id, &p.tc_id, &p.te_id};
    return *ids[s];
}
// Binding stage of link stage s; a compute program has one stage
uint32_t bind_stage(const ProgObj& p, uint32_t s) { return p.prg.compute ? sl::kLinkStages : s; }

} // namespace

// Sampler unit of the window-space image of pixel draws, bound by pix_rect
constexpr uint8_t kPixImageUnit = 0xffu;

// Texture environment of a unit; all zero when the unit is off (GL 2.1 section 3.8.13)
struct FfUnitKey {
    GLenum mode, base, target, comb_rgb, comb_a, src_rgb[3], src_a[3], op_rgb[3], op_a[3];
    float  rgb_scale, a_scale;
    uint32_t shadow; // depth texture with GL_COMPARE_R_TO_TEXTURE: samples by comparison (ARB_shadow)
};
// Vertex outputs of a fixed-function vertex stage feeding a fragment program: texture coordinate sets (bits
// 0-7), the secondary colour and the fog coordinate (the positive eye distance or GL_FOG_COORD)
constexpr uint32_t kFfIoSecondary = 1u << 8, kFfIoFog = 1u << 9;
// Fixed-function program key: state bits, texgen mode codes per coordinate set (3 bits per coordinate)
struct FfKey {
    uint64_t  state = 0;
    uint16_t  gen[kMaxTexCoords]{};
    uint32_t  pvm = 0; // per-vertex material slots (kPvmSlots) read from attributes
    uint32_t  io = 0;  // vertex outputs a fragment program reads: kFfIo*
    FfUnitKey unit[kFfPipeUnits]{};
    bool operator==(const FfKey& o) const {
        return state == o.state && pvm == o.pvm && io == o.io && __builtin_memcmp(gen, o.gen, sizeof(gen)) == 0 &&
               __builtin_memcmp(unit, o.unit, sizeof(unit)) == 0;
    }
};

// Per-vertex materials of a Begin/End primitive (glMaterial between the vertices, GL 2.1 section 2.14.3):
// slots 0-7 are ambient, diffuse, specular and emission of the front then back face, slot 8 the
// front (x) and back (y) shininess, each in a generic attribute the fixed-function built-ins leave free
constexpr uint32_t kPvmSlots = abi::kPipeMatSlots, kPvmFloats = 34;
constexpr auto& kPvmLocs = abi::kFixedMaterial;
constexpr const char* kPvmNames[kPvmSlots] = {"ff_mat0", "ff_mat1", "ff_mat2", "ff_mat3", "ff_mat4",
                                              "ff_mat5", "ff_mat6", "ff_mat7", "ff_mat8"};

struct FfEntry {
    FfKey key;
    ProgObj* prog = nullptr;
    uint32_t alpha_off = sl::kNoSlot;
};

// Mip image whose size does not fit its texture's pipe copy (yet), stored on its own like Mesa's per-image
// storage until a matching level 0 takes it into the mip chain
struct TexImage {
    uint32_t serial, level, handle, w, h, d;
    abi::PipeFmt fmt;
    uint32_t face; // cube map face the image belongs to
};

// Storage of an immutable texture and its views
struct SharedImages {
    uint32_t handle, users;
    abi::DrmReq req; // that created it
};

// GLSL program lacking a stage combined with the ARB program for it
// Programs of a pipeline object joined for drawing, one source per stage (GL_ARB_separate_shader_objects)
struct JoinEntry {
    ProgObj* src[sl::kLinkStages];
    ProgObj* prog;
};

struct MixEntry {
    const ProgObj* glsl;
    const ArbProg* arb;
    uint32_t stage, serial, plain;
    ProgObj* prog;
};

// glDrawPixels / glBitmap version of a program with an application fragment stage
struct PixVariant {
    const ProgObj* src;
    uint32_t kind; // PixDraw
    ProgObj* prog;
};

// Pipeline program of a combination of ARB programs and the fixed-function stage they leave
struct ArbEntry {
    const ArbProg* vp;
    uint32_t vs_serial;
    const ArbProg* fp;
    uint32_t fs_serial;
    uint32_t plain; // arb_plain_units of the fragment program
    FfKey key;
    uint32_t cm; // colour material lowering of the vertex program (arb_cm_key)
    ProgObj* prog;
    uint32_t alpha_off;
};

struct GlslState {
    Vec<uint32_t> fmt_caps; // abi::kFmtCap* per PipeFmt (DrmOp::kFormatCaps), empty when the pipe does not report them
    Vec<TexImage> tex_images;
    Vec<SharedImages> shared;
    Vec<Obj> objs; // shader and program names share one namespace (name = index + 1)
    ProgObj* cur = nullptr;
    GLuint cur_name = 0;
    Vec<FfEntry> ff_cache;
    ProgObj* ff_cur = nullptr;
    uint32_t next_pipe_id = 1;
    uint32_t stream_h = 0, stream_bytes = 0, stream_pos = 0, stream_shm_id = 0;
    uint32_t stream_slice = 0;
    bool stream_fenced[kStreamSlices]{};
    uint8_t* stream_cpu = nullptr;
    uint32_t probe_h = 0, probe_bytes = 0; // outputs of raster_vertex_gpu
    uint32_t instances = 1; // of the draw being emitted
    uint32_t first_vertex = 0; // vertex the draw starts at, nonzero for programs reading gl_VertexID
    CapPass cap_pass = CapPass::kBoth;
    uint32_t prims = 0; // primitives of a draw with restart indices, otherwise its vertex count tells
    uint32_t points = 0;    // faces it draws as points: 1 front, 2 back, 3 also for GL_POINTS
    bool quads = false;     // it draws quads, whose provoking vertex is always the last
    NameTable<Mirror> mirrors{}; // per GL buffer
    uint32_t spare_count = 0, spare_pages = 0;
    bool trying_spare = false, no_spares = false;
    uint32_t buf_seq = 0;
    Vec<IdxRange> idx_ranges; // open-addressed by buffer range, power-of-two size
    uint32_t idx_used = 0;
    Vec<uint8_t> scratch;
    Vec<uint32_t> idx;
    Vec<float> imm;
    Vec<uint8_t> imm_edge; // glEdgeFlag per immediate vertex
    Vec<float> imm_mat;    // kPvmFloats material floats per immediate vertex, once glMaterial ran in Begin/End
    bool imm_mat_on = false;
    bool imm_edges_on = false;
    bool imm_direct_join = false;
    size_t imm_join_base = 0;
    uint8_t imm_locs[kMaxAttribs];
    uint32_t imm_nlocs = 0;
    GLenum imm_mode = 0;
    // Begin/End primitives of one state and type joined into one draw
    struct {
        Vec<float> v, packed; // float4 per location, packed: the varying components sent
        Vec<uint32_t> idx; // triangles of quads and polygons
        Vec<uint16_t> idx16;
        const ProgObj* prog = nullptr;
        uint32_t n = 0, nlocs = 0;
        uint8_t locs[kMaxAttribs];
        abi::PipePrim prim = abi::PipePrim::kPoints;
        bool native = false;
        uint64_t sg_gen[kSgCount]{};
    } joined;
    Vec<uint32_t> cache[kKeyCount];
    // Commands of a state group sent as of its change sg_gen[group] that are still the last ones under their keys
    struct SgSent {
        uint64_t gen = 0;
        uint32_t push = 0;
        bool valid = false;
    } sg_raster, sg_frag, sg_tex;
    uint8_t key_grp[kKeyCount] = {}; // 1 + group index of a cache key, 0 for keys outside the groups
    uint32_t sg_push[kSgCount] = {}; // commands sent under the keys of each group
    uint32_t sg_prim = 0;            // points, quads and record pass of the raster group's commands
    const ProgObj* sg_tex_prog = nullptr;
    // ff_resolve_program result as of kSgFf change ff_gen for pix, pvm and draw points
    uint64_t ff_gen = 0;
    uint32_t ff_pix = 0, ff_pvm = 0, ff_entry = 0;
    uint32_t ff_points = 0;
    bool ff_valid = false;
    bool sg_verify = false; // GL_STATE_VERIFY: emit compares with the cached commands instead of sending
    const ProgObj* cb_owner[kBindStages] = {}; // program whose constants are bound per stage
    uint32_t cb_owner_gen[kBindStages] = {};
    Vec<uint32_t> wr_bufs, wr_texs; // buffers and textures the shaders in use write
    sl::Options opt;
    ProgObj* pix[5] = {}; // window-space image programs, by kPixFs index
    uint32_t absent[kTgtCount][4] = {}; // 1x1 textures read for incomplete ones: colour, depth, signed, unsigned
    Vec<ArbEntry> arb_cache;
    Vec<PixVariant> pix_var;
    Vec<MixEntry> mix_cache;
    Vec<JoinEntry> join_cache;
    bool pipe_stale = false;        // cur follows the bound pipeline object again before it is used
    const char* pipe_bad = nullptr; // why that one cannot draw
    ProgObj* uni_prog = nullptr;    // target of glProgramUniform*
};

namespace {

GlslState* S() { return ctx().glsl; }

// --- Command stream -----------------------------------------------------------------------------

// Largest payload per command for an upload of want bytes; large ones grow the shared window up to the longest command.
uint32_t payload_room(uint64_t want) {
    constexpr uint32_t kHead = 64u, kMaxCmd = (0xffffu * 4u - kHead) & ~15u, kFixed = kGlShmBytes - kGlCsBytes + kHead;
    GlContext& g = ctx();
    if (want > kMaxCmd) want = kMaxCmd;
    if (want + kFixed > g.shm_bytes) flush_cs(), (void)shm_reserve(static_cast<size_t>(want) + kFixed);
    const size_t room = (g.shm_bytes - kFixed) & ~size_t{15};
    return room < kMaxCmd ? static_cast<uint32_t>(room) : kMaxCmd;
}

#ifdef GL_STATE_VERIFY
// A cached state group whose commands differ from those of the current GL state: a setter misses its state_changed
[[noreturn]] void sg_verify_failed(const char* what, uint32_t key) {
    std::fprintf(stderr, "gl: cached %s state is stale (key 0x%x): a change was not tracked\n", what, key);
    std::abort();
}
#endif

} // namespace

void push_words(const uint32_t* w, uint32_t n) {
    cs_reserve(n * 4u);
    GlContext& g = ctx();
    uint8_t* d = cs_buf() + g.cs_pos;
    for (uint32_t i = 0; i < n; ++i) abi::wr_le32(d + i * 4u, w[i]);
    g.cs_pos += n * 4u;
}

#ifdef GL_STATE_VERIFY
void emit_verify(bool on) { S()->sg_verify = on; }
#endif

// Emits w unless it equals the last command sent under key.
void emit(uint32_t key, const uint32_t* w, uint32_t n) {
    GlslState* st = S();
    Vec<uint32_t>& c = st->cache[key];
    if (c.size() == n && !__builtin_memcmp(c.data(), w, n * 4u)) return;
#ifdef GL_STATE_VERIFY
    if (st->sg_verify) sg_verify_failed("pipe", key);
#endif
    if (ctx().imm_pending) glsl_imm_flush(); // drawn with the previous state
    c.clear();
    if (!c.append(w, n)) c.clear();
    push_words(w, n);
    if (key == key_of(GpuCmdOp::kPipeSetViewport) || key == key_of(GpuCmdOp::kPipeSetScissor)) st->cache[kKeyViews].clear(); // replaced
    if (const uint8_t gr = st->key_grp[key]) ++st->sg_push[gr - 1u];
}

// Drops the cached command of key, so the next one under it is sent
void drop_key(uint32_t key) {
    GlslState* st = S();
    st->cache[key].clear();
    if (const uint8_t gr = st->key_grp[key]) ++st->sg_push[gr - 1u];
}

namespace {

// Group index of a kSg* bit
constexpr uint32_t sg_index(uint32_t bit) { return static_cast<uint32_t>(__builtin_ctz(bit)); }

// Whether the commands of group bit were sent for the current state and are still the last ones under their keys
bool sg_current(const GlslState::SgSent& s, uint32_t bit) {
    const uint32_t i = sg_index(bit);
    return s.valid && s.gen == ctx().sg_gen[i] && s.push == S()->sg_push[i];
}

// Runs the emission f of group bit unless its commands are current; gen is read first, so a change while f runs
// makes the next draw send them again. GL_STATE_VERIFY builds recompute and compare instead of skipping.
template <class F> void sg_emit(GlslState::SgSent& s, uint32_t bit, bool extra_ok, F&& f) {
    GlslState* st = S();
    if (extra_ok && sg_current(s, bit)) {
#ifdef GL_STATE_VERIFY
        st->sg_verify = true;
        f();
        st->sg_verify = false;
#endif
        return;
    }
    const uint64_t gen = ctx().sg_gen[sg_index(bit)];
    f();
    s.gen = gen, s.push = st->sg_push[sg_index(bit)], s.valid = true;
}

// Command with nbytes of payload, at most payload_room(); it is written in place at the returned pointer
uint8_t* push_payload(GpuCmdOp op, const uint32_t* args, uint32_t nargs, uint32_t nbytes) {
    GlContext& g = ctx();
    const uint32_t pad = (nbytes + 3u) & ~3u, words = 1u + nargs + pad / 4u;
    cs_reserve(words * 4u);
    cs_push(abi::gpu_cmd_hdr(op, static_cast<uint16_t>(words)));
    for (uint32_t i = 0; i < nargs; ++i) cs_push(args[i]);
    uint8_t* d = cs_buf() + g.cs_pos;
    for (uint32_t i = nbytes; i < pad; ++i) d[i] = 0;
    g.cs_pos += pad;
    return d;
}

void push_data(GpuCmdOp op, const uint32_t* args, uint32_t nargs, const void* data, uint32_t nbytes) {
    __builtin_memcpy(push_payload(op, args, nargs, nbytes), data, nbytes);
}

// Largest payload of one command (16-bit word count, up to 8 argument words); uploads above one command stream's
// payload go out in bulk
constexpr uint32_t kMaxCmdPayload = (0xffffu - 9u) * 4u, kCsPayload = (static_cast<uint32_t>(kGlCsBytes) - 64u) & ~15u;

// Payload commands of an upload larger than the command stream, collected in the upload SHM and sent in one
// round trip per abi::kDrmShmBulkBytes; push returns nullptr when the caller must use push_payload instead.
class Bulk {
public:
    explicit Bulk(uint64_t payload) : left_(payload) {}
    Bulk(const Bulk&) = delete;
    Bulk& operator=(const Bulk&) = delete;
    ~Bulk() { flush(); }
    // Upload SHM space for what is left, with headers, within the cap
    bool ready() {
        if (cs_) return true;
        const uint64_t want = left_ + (left_ / kMaxCmdPayload + 1u) * 64u;
        constexpr uint64_t kCap = abi::kDrmShmBulkBytes - sizeof(abi::DrmReq);
        cs_ = upload_cs(static_cast<size_t>(want < kCap ? want : kCap), avail_);
        return cs_ != nullptr;
    }
    uint8_t* push(GpuCmdOp op, const uint32_t* args, uint32_t nargs, uint32_t nbytes) {
        const uint32_t pad = (nbytes + 3u) & ~3u, words = 1u + nargs + pad / 4u;
        if (nbytes > kMaxCmdPayload) return nullptr;
        if (cs_ && pos_ + words * 4u > avail_) flush();
        if (!ready() || words * 4u > avail_) return nullptr;
        uint8_t* p = cs_ + pos_;
        abi::wr_le32(p, abi::gpu_cmd_hdr(op, static_cast<uint16_t>(words)));
        for (uint32_t i = 0; i < nargs; ++i) abi::wr_le32(p + 4u + i * 4u, args[i]);
        uint8_t* d = p + 4u + nargs * 4u;
        for (uint32_t i = nbytes; i < pad; ++i) d[i] = 0;
        pos_ += words * 4u;
        left_ -= nbytes < left_ ? nbytes : left_;
        return d;
    }
    void flush() {
        if (cs_ && pos_) (void)upload_submit(pos_);
        cs_ = nullptr, pos_ = 0;
    }

private:
    uint8_t* cs_ = nullptr;
    size_t pos_ = 0, avail_ = 0;
    uint64_t left_;
};

bool buf_write(uint32_t handle, uint32_t off, const void* data, uint32_t n) {
    const auto* p = static_cast<const uint8_t*>(data);
    Bulk bk(n);
    const bool bulk = n > kCsPayload && bk.ready();
    const uint32_t room = bulk ? kMaxCmdPayload : payload_room(n);
    for (uint32_t o = 0; o < n;) {
        const uint32_t len = n - o < room ? n - o : room;
        const uint32_t a[3] = {handle, off + o, len};
        uint8_t* d = bulk ? bk.push(GpuCmdOp::kBufWrite, a, 3, len) : push_payload(GpuCmdOp::kBufWrite, a, 3, len);
        if (!d) return set_err(GL_OUT_OF_MEMORY), false;
        __builtin_memcpy(d, p + o, len);
        o += len;
    }
    return true;
}

uint32_t gem_create(abi::DrmReq& r, abi::DrmResp* out = nullptr) {
    flush_cs();
    r.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
    abi::DrmResp resp{};
    if (!drm_call(r, &resp)) return 0u;
    if (out) *out = resp;
    return resp.handle;
}

} // namespace

void gem_close(uint32_t h) {
    if (!h) return;
    flush_cs();
    abi::DrmReq r{};
    r.op = static_cast<uint32_t>(abi::DrmOp::kGemClose);
    r.handle = h;
    abi::DrmResp resp{};
    drm_call(r, &resp);
}

namespace {

uint32_t gem_buffer(uint32_t bytes) {
    abi::DrmReq r{};
    r.flags = abi::kGemFlagBuffer;
    r.width = bytes;
    const uint32_t h = gem_create(r);
    if (!h) set_err(GL_OUT_OF_MEMORY);
    return h;
}

// --- Object names -------------------------------------------------------------------------------

Obj* obj(GLuint name) {
    GlslState* st = S();
    return st && name && name <= st->objs.size() ? &st->objs[name - 1u] : nullptr;
}

ShaderObj* shader(GLuint name) {
    Obj* o = obj(name);
    if (!o || o->kind == kObjFree) { set_err(GL_INVALID_VALUE); return nullptr; }
    if (o->kind != kObjShader) { set_err(GL_INVALID_OPERATION); return nullptr; }
    return o->s;
}

ProgObj* program(GLuint name) {
    Obj* o = obj(name);
    if (!o || o->kind == kObjFree) { set_err(GL_INVALID_VALUE); return nullptr; }
    if (o->kind != kObjProgram) { set_err(GL_INVALID_OPERATION); return nullptr; }
    return o->p;
}

GLuint new_name(const Obj& o) {
    GlslState* st = S();
    for (size_t i = 0; i < st->objs.size(); ++i)
        if (st->objs[i].kind == kObjFree) { st->objs[i] = o; return static_cast<GLuint>(i + 1u); }
    return st->objs.push(o) ? static_cast<GLuint>(st->objs.size()) : 0u;
}

void free_shader(GLuint name) {
    Obj* o = obj(name);
    if (!o || o->kind != kObjShader) return;
    gpu::destroy(o->s);
    label_drop(GL_SHADER, name);
    *o = {};
}

void shader_unref(GLuint name) {
    Obj* o = obj(name);
    if (!o || o->kind != kObjShader) return;
    if (o->s->refs) --o->s->refs;
    if (!o->s->refs && o->s->del) free_shader(name);
}

void pipe_shader_destroy(uint32_t id) {
    if (!id || hw_fixed(ctx())) return;
    uint32_t w[2];
    hdr(w, GpuCmdOp::kPipeShaderDestroy, 2);
    w[1] = id;
    push_words(w, 2);
    S()->cache[key_of(GpuCmdOp::kPipeBindShaders)].clear();
}

void release_link(ProgObj& p) {
    flush_tris();
    // Cached commands may name the program's shaders and samplers; its address may be reused
    state_changed(kSgAll);
    p.sg_stale = kSgAll;
    if (GlslState* st = S()) {
        for (size_t i = 0; i < st->pix_var.size();) {
            PixVariant& v = st->pix_var[i];
            if (v.src != &p) {
                ++i;
                continue;
            }
            ProgObj* vp = v.prog;
            v = st->pix_var.back();
            st->pix_var.pop();
            release_link(*vp);
            gpu::destroy(vp);
        }
        for (size_t i = 0; i < st->mix_cache.size();) {
            MixEntry& e = st->mix_cache[i];
            if (e.glsl != &p) {
                ++i;
                continue;
            }
            ProgObj* mp = e.prog;
            e = st->mix_cache.back();
            st->mix_cache.pop();
            if (st->ff_cur == mp) st->ff_cur = nullptr;
            release_link(*mp);
            gpu::destroy(mp);
        }
        for (size_t i = 0; i < st->join_cache.size();) {
            JoinEntry& e = st->join_cache[i];
            bool uses = false;
            for (const ProgObj* q : e.src) uses |= q == &p;
            if (!uses) {
                ++i;
                continue;
            }
            ProgObj* jp = e.prog;
            e = st->join_cache.back();
            st->join_cache.pop();
            if (st->cur == jp) st->cur = nullptr, st->pipe_stale = true;
            release_link(*jp);
            gpu::destroy(jp);
        }
    }
    pipe_shader_destroy(p.vs_id);
    pipe_shader_destroy(p.fs_id);
    pipe_shader_destroy(p.gs_id), pipe_shader_destroy(p.tc_id), pipe_shader_destroy(p.te_id);
    pipe_shader_destroy(p.vs_raw_id);
    pipe_shader_destroy(p.cs_id);
    p.cs_id = 0;
    for (uint32_t& id : p.vs_clip_id) pipe_shader_destroy(id), id = 0;
    p.vs_id = p.fs_id = p.gs_id = p.tc_id = p.te_id = p.vs_raw_id = 0, p.fs_ddy = p.fs_mask = p.views = -1;
    for (const FsVariant& v : p.fs_variants) pipe_shader_destroy(v.id);
    p.fs_variants.clear();
    gpu::shader::interp::destroy(p.vs_cpu);
    p.vs_cpu = nullptr;
    for (uint32_t s = 0; s < sl::kLinkStages; ++s) {
        gem_close(p.cb_h[s]);
        p.cb_h[s] = p.cb_h_bytes[s] = 0;
    }
    for (const ProgObj*& o : S()->cb_owner)
        if (o == &p) o = nullptr;
}

void free_program(GLuint name) {
    Obj* o = obj(name);
    if (!o || o->kind != kObjProgram) return;
    ProgObj* p = o->p;
    release_link(*p);
    label_drop(GL_PROGRAM, name);
    *o = {};
    for (GLuint s : p->attached) shader_unref(s);
    gpu::destroy(p);
}

// --- Logs ---------------------------------------------------------------------------------------

void set_log(Vec<char>& log, const char* msg) {
    log.clear();
    for (; *msg; ++msg) log.push(*msg);
    log.push('\n');
    log.push('\0');
}

// Result of the compiler for a Shader or a Program; without memory it is also an error of GL
template <class T> bool built(const T& made) {
    if (made.no_memory) set_err(GL_OUT_OF_MEMORY);
    return made.ok;
}

bool log_no_memory(Vec<char>& log) { return set_err(GL_OUT_OF_MEMORY), set_log(log, "error: out of memory"), false; }
void log_copy(Vec<char>& log, const Vec<char>& from) { log.clear(), log.append(from.data(), from.size()); }

GLint log_len(const Vec<char>& log) { return log.size() > 1 ? static_cast<GLint>(log.size()) : 0; }

void copy_str(const char* src, size_t n, GLsizei bufsize, GLsizei* length, GLchar* out) {
    GLsizei w = 0;
    if (out && bufsize > 0) {
        w = static_cast<GLsizei>(n < static_cast<size_t>(bufsize - 1) ? n : static_cast<size_t>(bufsize - 1));
        for (GLsizei i = 0; i < w; ++i) out[i] = src[i];
        out[w] = '\0';
    }
    if (length) *length = w;
}

size_t cstr_len(const char* s) {
    size_t n = 0;
    while (s[n]) ++n;
    return n;
}

bool str_eq(const char* a, size_t n, const char* b) {
    for (size_t i = 0; i < n; ++i)
        if (a[i] != b[i]) return false;
    return b[n] == '\0';
}

// --- Built-in uniform state ---------------------------------------------------------------------

constexpr const char* kBuiltins[] = {
    "ModelViewMatrix", "ModelViewMatrixInverse", "ModelViewMatrixTranspose", "ModelViewMatrixInverseTranspose",
    "ProjectionMatrix", "ProjectionMatrixInverse", "ProjectionMatrixTranspose", "ProjectionMatrixInverseTranspose",
    "ModelViewProjectionMatrix", "ModelViewProjectionMatrixInverse", "ModelViewProjectionMatrixTranspose",
    "ModelViewProjectionMatrixInverseTranspose",
    "TextureMatrix", "TextureMatrixInverse", "TextureMatrixTranspose", "TextureMatrixInverseTranspose",
    "NormalMatrix", "NormalScale", "DepthRange.near", "DepthRange.far", "DepthRange.diff", "ClipPlane",
    "Point.size", "Point.sizeMin", "Point.sizeMax", "Point.fadeThresholdSize", "Point.distanceConstantAttenuation",
    "Point.distanceLinearAttenuation", "Point.distanceQuadraticAttenuation",
    "FrontMaterial.emission", "FrontMaterial.ambient", "FrontMaterial.diffuse", "FrontMaterial.specular",
    "FrontMaterial.shininess",
    "BackMaterial.emission", "BackMaterial.ambient", "BackMaterial.diffuse", "BackMaterial.specular",
    "BackMaterial.shininess",
    "LightSource.ambient", "LightSource.diffuse", "LightSource.specular", "LightSource.position",
    "LightSource.halfVector", "LightSource.spotDirection", "LightSource.spotExponent", "LightSource.spotCutoff",
    "LightSource.spotCosCutoff", "LightSource.constantAttenuation", "LightSource.linearAttenuation",
    "LightSource.quadraticAttenuation",
    "LightModel.ambient", "FrontLightModelProduct.sceneColor", "BackLightModelProduct.sceneColor",
    "FrontLightProduct.ambient", "FrontLightProduct.diffuse", "FrontLightProduct.specular",
    "BackLightProduct.ambient", "BackLightProduct.diffuse", "BackLightProduct.specular",
    "TextureEnvColor",
    "EyePlaneS", "EyePlaneT", "EyePlaneR", "EyePlaneQ", "ObjectPlaneS", "ObjectPlaneT", "ObjectPlaneR", "ObjectPlaneQ",
    "Fog.color", "Fog.density", "Fog.start", "Fog.end", "Fog.scale",
};
enum : uint16_t {
    kBiMatrices = 0, kBiNormalMatrix = 16, kBiNormalScale, kBiDepthNear, kBiDepthFar, kBiDepthDiff, kBiClipPlane,
    kBiPoint, kBiFrontMaterial = kBiPoint + 7, kBiBackMaterial = kBiFrontMaterial + 5, kBiLight = kBiBackMaterial + 5,
    kBiLightModelAmbient = kBiLight + 12, kBiFrontScene, kBiBackScene, kBiFrontProduct, kBiBackProduct = kBiFrontProduct + 3,
    kBiTexEnvColor = kBiBackProduct + 3, kBiEyePlane, kBiObjectPlane = kBiEyePlane + 4, kBiFog = kBiObjectPlane + 4,
    kBiCount = kBiFog + 5,
};
static_assert(sizeof(kBuiltins) / sizeof(kBuiltins[0]) == kBiCount);

// "gl_LightSource[3].diffuse" -> kind of "LightSource.diffuse", index 3
bool parse_builtin(const char* name, uint16_t& kind, uint16_t& index) {
    if (name[0] != 'g' || name[1] != 'l' || name[2] != '_') return false;
    char key[64];
    size_t n = 0;
    index = 0;
    for (const char* s = name + 3; *s; ++s) {
        if (*s == '[') {
            uint32_t v = 0;
            for (++s; *s >= '0' && *s <= '9'; ++s) v = v * 10u + static_cast<uint32_t>(*s - '0');
            index = static_cast<uint16_t>(v);
            if (*s != ']') return false;
            continue;
        }
        if (n + 1 >= sizeof(key)) return false;
        key[n++] = *s;
    }
    key[n] = '\0';
    for (uint16_t k = 0; k < kBiCount; ++k)
        if (str_eq(key, n, kBuiltins[k])) { kind = k; return true; }
    return false;
}

Mat4 mat_transpose(const Mat4& a) {
    Mat4 r;
    for (int c = 0; c < 4; ++c)
        for (int row = 0; row < 4; ++row) r.m[c * 4 + row] = a.m[row * 4 + c];
    return r;
}

} // namespace
// Cofactor inverse; singular matrices give zero.
Mat4 mat_inverse(const Mat4& a) {
    const float* m = a.m;
    float inv[16];
    inv[0] = m[5] * m[10] * m[15] - m[5] * m[11] * m[14] - m[9] * m[6] * m[15] + m[9] * m[7] * m[14] +
             m[13] * m[6] * m[11] - m[13] * m[7] * m[10];
    inv[4] = -m[4] * m[10] * m[15] + m[4] * m[11] * m[14] + m[8] * m[6] * m[15] - m[8] * m[7] * m[14] -
             m[12] * m[6] * m[11] + m[12] * m[7] * m[10];
    inv[8] = m[4] * m[9] * m[15] - m[4] * m[11] * m[13] - m[8] * m[5] * m[15] + m[8] * m[7] * m[13] +
             m[12] * m[5] * m[11] - m[12] * m[7] * m[9];
    inv[12] = -m[4] * m[9] * m[14] + m[4] * m[10] * m[13] + m[8] * m[5] * m[14] - m[8] * m[6] * m[13] -
              m[12] * m[5] * m[10] + m[12] * m[6] * m[9];
    inv[1] = -m[1] * m[10] * m[15] + m[1] * m[11] * m[14] + m[9] * m[2] * m[15] - m[9] * m[3] * m[14] -
             m[13] * m[2] * m[11] + m[13] * m[3] * m[10];
    inv[5] = m[0] * m[10] * m[15] - m[0] * m[11] * m[14] - m[8] * m[2] * m[15] + m[8] * m[3] * m[14] +
             m[12] * m[2] * m[11] - m[12] * m[3] * m[10];
    inv[9] = -m[0] * m[9] * m[15] + m[0] * m[11] * m[13] + m[8] * m[1] * m[15] - m[8] * m[3] * m[13] -
             m[12] * m[1] * m[11] + m[12] * m[3] * m[9];
    inv[13] = m[0] * m[9] * m[14] - m[0] * m[10] * m[13] - m[8] * m[1] * m[14] + m[8] * m[2] * m[13] +
              m[12] * m[1] * m[10] - m[12] * m[2] * m[9];
    inv[2] = m[1] * m[6] * m[15] - m[1] * m[7] * m[14] - m[5] * m[2] * m[15] + m[5] * m[3] * m[14] +
             m[13] * m[2] * m[7] - m[13] * m[3] * m[6];
    inv[6] = -m[0] * m[6] * m[15] + m[0] * m[7] * m[14] + m[4] * m[2] * m[15] - m[4] * m[3] * m[14] -
             m[12] * m[2] * m[7] + m[12] * m[3] * m[6];
    inv[10] = m[0] * m[5] * m[15] - m[0] * m[7] * m[13] - m[4] * m[1] * m[15] + m[4] * m[3] * m[13] +
              m[12] * m[1] * m[7] - m[12] * m[3] * m[5];
    inv[14] = -m[0] * m[5] * m[14] + m[0] * m[6] * m[13] + m[4] * m[1] * m[14] - m[4] * m[2] * m[13] -
              m[12] * m[1] * m[6] + m[12] * m[2] * m[5];
    inv[3] = -m[1] * m[6] * m[11] + m[1] * m[7] * m[10] + m[5] * m[2] * m[11] - m[5] * m[3] * m[10] -
             m[9] * m[2] * m[7] + m[9] * m[3] * m[6];
    inv[7] = m[0] * m[6] * m[11] - m[0] * m[7] * m[10] - m[4] * m[2] * m[11] + m[4] * m[3] * m[10] +
             m[8] * m[2] * m[7] - m[8] * m[3] * m[6];
    inv[11] = -m[0] * m[5] * m[11] + m[0] * m[7] * m[9] + m[4] * m[1] * m[11] - m[4] * m[3] * m[9] -
              m[8] * m[1] * m[7] + m[8] * m[3] * m[5];
    inv[15] = m[0] * m[5] * m[10] - m[0] * m[6] * m[9] - m[4] * m[1] * m[10] + m[4] * m[2] * m[9] +
              m[8] * m[1] * m[6] - m[8] * m[2] * m[5];
    const float det = m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12];
    Mat4 r;
    if (det == 0.0f) return r;
    const float d = 1.0f / det;
    for (int i = 0; i < 16; ++i) r.m[i] = inv[i] * d;
    return r;
}
namespace {

float fsqrt(float x) { return gpu::fmath::sqrt(x); }

void set4(float* o, float a, float b, float c, float d) { o[0] = a, o[1] = b, o[2] = c, o[3] = d; }
void cpy4(float* o, const float* s) { set4(o, s[0], s[1], s[2], s[3]); }
float sat(float v) { return v > 0.0f ? (v < 1.0f ? v : 1.0f) : 0.0f; }
// Colour state of fragment operations, clamped while fragment colours clamp
void frag_color(const GlContext& g, const float* s, float* o) {
    const bool c = fragment_clamp(g);
    for (int i = 0; i < 4; ++i) o[i] = c ? sat(s[i]) : s[i];
}

// Value of one built-in leaf element as vec4 columns; returns the column count.
uint32_t builtin_value(uint16_t kind, uint32_t index, float* out) {
    GlContext& g = ctx();
    for (int i = 0; i < 16; ++i) out[i] = 0.0f;
    if (kind < kBiNormalMatrix) {
        const uint32_t which = kind / 4u, variant = kind % 4u;
        Mat4 m = Mat4::identity();
        if (which == 0) m = g.mv_stack[g.mv_top];
        else if (which == 1) m = g.proj_stack[g.proj_top];
        else if (which == 2) m = get_mvp();
        else if (index < kMaxTexUnits) m = g.tex_units[index].tex_stack[g.tex_units[index].tex_top];
        if (variant & 1u) m = mat_inverse(m);
        if (variant & 2u) m = mat_transpose(m);
        for (int i = 0; i < 16; ++i) out[i] = m.m[i];
        return 4;
    }
    // Uniforms of a Begin/End primitive see the materials at glBegin
    const GlMaterial& front = g.in_begin ? g.mat_begin[0] : g.mat;
    const GlMaterial& back = g.in_begin ? g.mat_begin[1] : g.mat_back;
    auto material = [&](const GlMaterial& mt, uint32_t member) {
        if (member == 0) cpy4(out, mt.emis);
        else if (member == 1) cpy4(out, mt.amb);
        else if (member == 2) cpy4(out, mt.diff);
        else if (member == 3) cpy4(out, mt.spec);
        else out[0] = mt.shininess;
    };
    if (kind == kBiNormalMatrix || kind == kBiNormalScale) {
        const Mat4 it = mat_transpose(mat_inverse(g.mv_stack[g.mv_top]));
        if (kind == kBiNormalScale) {
            // Third row of the inverse modelview upper 3x3 = third column of its transpose
            const float x = it.m[8], y = it.m[9], z = it.m[10], l = fsqrt(x * x + y * y + z * z);
            out[0] = l > 0.0f ? 1.0f / l : 1.0f;
            return 1;
        }
        for (int c = 0; c < 3; ++c)
            for (int r = 0; r < 3; ++r) out[c * 4 + r] = it.m[c * 4 + r];
        return 3;
    }
    if (kind == kBiDepthNear) out[0] = g.vp.min_depth;
    else if (kind == kBiDepthFar) out[0] = g.vp.max_depth;
    else if (kind == kBiDepthDiff) out[0] = g.vp.max_depth - g.vp.min_depth;
    else if (kind == kBiClipPlane) {
        if (index < kMaxClipPlanes) cpy4(out, g.clip_planes[index]);
    } else if (kind >= kBiPoint && kind < kBiFrontMaterial) {
        const float v[7] = {g.point_size, g.point_size_min, g.point_size_max, g.point_fade_thresh,
                            g.point_atten[0], g.point_atten[1], g.point_atten[2]};
        out[0] = v[kind - kBiPoint];
    } else if (kind >= kBiFrontMaterial && kind < kBiLight) {
        material(kind < kBiBackMaterial ? front : back, (kind - kBiFrontMaterial) % 5u);
    } else if (kind >= kBiLight && kind < kBiLightModelAmbient) {
        const uint32_t member = kind - kBiLight;
        const bool have = index < kMaxGlLights;
        const GlLight* L = have ? &g.lights[index] : nullptr;
        switch (member) {
        case 0: if (have) cpy4(out, L->amb); else set4(out, 0, 0, 0, 1); break;
        case 1: if (have) cpy4(out, L->diff); else set4(out, 0, 0, 0, 1); break;
        case 2: if (have) cpy4(out, L->spec); else set4(out, 0, 0, 0, 1); break;
        case 3: if (have) cpy4(out, L->eye_pos); else set4(out, 0, 0, 1, 0); break;
        case 4: {
            float p[3] = {0.0f, 0.0f, 1.0f};
            if (have) {
                const float l = fsqrt(L->eye_pos[0] * L->eye_pos[0] + L->eye_pos[1] * L->eye_pos[1] +
                                      L->eye_pos[2] * L->eye_pos[2]);
                if (l > 0.0f) p[0] = L->eye_pos[0] / l, p[1] = L->eye_pos[1] / l, p[2] = L->eye_pos[2] / l;
            }
            p[2] += 1.0f;
            const float l = fsqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
            if (l > 0.0f) set4(out, p[0] / l, p[1] / l, p[2] / l, 0.0f);
            break;
        }
        case 5: if (have) set4(out, L->spot_dir[0], L->spot_dir[1], L->spot_dir[2], 0); else set4(out, 0, 0, -1, 0); break;
        case 6: out[0] = have ? L->spot_exp : 0.0f; break;
        case 7: out[0] = have ? L->spot_cutoff : 180.0f; break;
        case 8: out[0] = have && L->spot_cutoff != 180.0f ? gpu::fmath::cos(L->spot_cutoff * 0.0174532925f) : -1.0f; break;
        case 9: case 10: case 11: out[0] = have ? L->att[member - 9] : member == 9 ? 1.0f : 0.0f; break;
        default: break;
        }
    } else if (kind == kBiLightModelAmbient) {
        cpy4(out, g.light_model_amb);
    } else if (kind == kBiFrontScene || kind == kBiBackScene) {
        const GlMaterial& mt = kind == kBiFrontScene ? front : back;
        for (int c = 0; c < 3; ++c) out[c] = mt.emis[c] + g.light_model_amb[c] * mt.amb[c];
        out[3] = mt.diff[3];
    } else if (kind >= kBiFrontProduct && kind < kBiTexEnvColor) {
        const uint32_t member = (kind - kBiFrontProduct) % 3u;
        float lm[4] = {0, 0, 0, 1};
        if (index < kMaxGlLights) cpy4(lm, member == 0 ? g.lights[index].amb : member == 1 ? g.lights[index].diff
                                                                                           : g.lights[index].spec);
        const GlMaterial& mt = kind < kBiBackProduct ? front : back;
        const float* mm = member == 0 ? mt.amb : member == 1 ? mt.diff : mt.spec;
        for (int c = 0; c < 4; ++c) out[c] = mm[c] * lm[c];
        out[3] = mm[3];
    } else if (kind == kBiTexEnvColor) {
        if (index < kMaxTexUnits) frag_color(g, g.tex_units[index].env_color, out);
    } else if (kind >= kBiEyePlane && kind < kBiFog) {
        const uint32_t c = (kind - kBiEyePlane) % 4u;
        if (index < kMaxTexUnits) cpy4(out, kind < kBiObjectPlane ? g.tex_units[index].gen_eye[c]
                                                                    : g.tex_units[index].gen_obj[c]);
    } else if (kind == kBiFog) {
        frag_color(g, g.fog_color, out);
    } else if (kind > kBiFog) {
        const float span = g.fog_end - g.fog_start;
        // An empty range scales by the largest float: as infinity, but 0 times it is not a NaN
        const float v[4] = {g.fog_density, g.fog_start, g.fog_end, span != 0.0f ? 1.0f / span : __FLT_MAX__};
        out[0] = v[kind - kBiFog - 1];
    }
    return 1;
}

// Value of an ARB program state binding (ARB_vertex_program section 2.14.1.4)
void arb_state_value(const gpu::shader::arb::State& st, float* out) {
    namespace A = gpu::shader::arb;
    float v[16];
    set4(out, 0.0f, 0.0f, 0.0f, 0.0f);
    auto fetch = [&](uint16_t kind, uint32_t index) { builtin_value(kind, index, v); };
    switch (st.kind) {
    case A::StateKind::kMatrix: {
        if (st.a == A::kMatProgram) {
            const GlContext& g = ctx();
            Mat4 m = st.index < kMaxProgramMatrices ? g.prog_stack[st.index][g.prog_top[st.index]] : Mat4::identity();
            if (st.b & 1u) m = mat_inverse(m);
            if (st.b & 2u) m = mat_transpose(m);
            for (int i = 0; i < 16; ++i) v[i] = m.m[i];
        } else {
            fetch(static_cast<uint16_t>(st.a * 4u + st.b), st.index);
        }
        // Row c of the column-major matrix
        for (uint32_t c = 0; c < 4; ++c) out[c] = v[c * 4u + st.c];
        return;
    }
    case A::StateKind::kMaterial: {
        static constexpr uint8_t kMember[5] = {1, 2, 3, 0, 4};
        fetch(static_cast<uint16_t>((st.a ? kBiBackMaterial : kBiFrontMaterial) + kMember[st.b < 5 ? st.b : 0]), 0);
        cpy4(out, v);
        if (st.b == 4) out[3] = 1.0f;
        return;
    }
    case A::StateKind::kLight:
        if (st.b < 4) {
            fetch(static_cast<uint16_t>(kBiLight + st.b), st.index), cpy4(out, v);
        } else if (st.b == 4) {
            for (uint32_t c = 0; c < 3; ++c) fetch(static_cast<uint16_t>(kBiLight + 9 + c), st.index), out[c] = v[0];
            fetch(kBiLight + 6, st.index), out[3] = v[0];
        } else if (st.b == 5) {
            fetch(kBiLight + 5, st.index), cpy4(out, v);
            fetch(kBiLight + 8, st.index), out[3] = v[0];
        } else {
            fetch(kBiLight + 4, st.index), cpy4(out, v), out[3] = 1.0f;
        }
        return;
    case A::StateKind::kLightModelAmbient: fetch(kBiLightModelAmbient, 0), cpy4(out, v); return;
    case A::StateKind::kLightModelScene: fetch(st.a ? kBiBackScene : kBiFrontScene, 0), cpy4(out, v); return;
    case A::StateKind::kLightProd:
        fetch(static_cast<uint16_t>((st.a ? kBiBackProduct : kBiFrontProduct) + st.b), st.index), cpy4(out, v);
        return;
    case A::StateKind::kTexGen:
        fetch(static_cast<uint16_t>((st.a ? kBiObjectPlane : kBiEyePlane) + st.b), st.index), cpy4(out, v);
        return;
    case A::StateKind::kFogColor: fetch(kBiFog, 0), cpy4(out, v); return;
    case A::StateKind::kFogParams:
        for (uint32_t c = 0; c < 4; ++c) fetch(static_cast<uint16_t>(kBiFog + 1 + c), 0), out[c] = v[0];
        return;
    case A::StateKind::kClipPlane: fetch(kBiClipPlane, st.index), cpy4(out, v); return;
    case A::StateKind::kPointSize:
        for (uint32_t c = 0; c < 4; ++c) fetch(static_cast<uint16_t>(kBiPoint + c), 0), out[c] = v[0];
        return;
    case A::StateKind::kPointAtten:
        for (uint32_t c = 0; c < 3; ++c) fetch(static_cast<uint16_t>(kBiPoint + 4 + c), 0), out[c] = v[0];
        out[3] = 1.0f;
        return;
    case A::StateKind::kTexEnvColor: fetch(kBiTexEnvColor, st.index), cpy4(out, v); return;
    case A::StateKind::kDepthRange:
        fetch(kBiDepthNear, 0), out[0] = v[0];
        fetch(kBiDepthFar, 0), out[1] = v[0];
        out[2] = out[1] - out[0], out[3] = 1.0f;
        return;
    }
}

// State groups a built-in uniform kind reads
uint32_t builtin_groups(uint16_t kind) {
    if (kind < kBiNormalMatrix) {
        constexpr uint32_t kMat[4] = {kSgMatMv, kSgMatProj, kSgMatMv | kSgMatProj, kSgMatTex};
        return kMat[kind / 4u];
    }
    return kind == kBiNormalMatrix || kind == kBiNormalScale ? kSgMatMv : kSgBuiltin;
}

// State groups an ARB state binding reads
uint32_t arb_state_groups(const gpu::shader::arb::State& st) {
    namespace A = gpu::shader::arb;
    if (st.kind != A::StateKind::kMatrix) return kSgBuiltin;
    return st.a == A::kMatProgram ? kSgArb : builtin_groups(static_cast<uint16_t>(st.a * 4u + st.b));
}

// Stores the four words of a parameter slot; GL_STATE_VERIFY: check stores a skipped slot would have kept
bool store_slot(uint32_t* w, const float* src, bool check) {
    bool changed = false;
    for (uint32_t c = 0; c < 4; ++c) {
        const uint32_t nv = fbits(src[c]);
#ifdef GL_STATE_VERIFY
        if (check && w[c] != nv) sg_verify_failed("ARB parameter", c);
#else
        (void)check;
#endif
        changed |= w[c] != nv;
        w[c] = nv;
    }
    return changed;
}

// Parameter slots of the ARB programs of p that read the state groups changed: constants, program.env /
// program.local and state
void update_arb_params(ProgObj& p, uint32_t changed_groups) {
    namespace A = gpu::shader::arb;
    const ArbState* as = ctx().arb;
    bool changed = false;
    float v[4];
    for (uint32_t s = 0; s < 2; ++s) {
        const ArbProg* ap = p.arb[s];
        if (!ap) continue;
        const Vec<A::Param>& ps = ap->prg.params;
        for (uint32_t k = 0; k < ps.size(); ++k) {
            const A::Param& q = ps[k];
            const bool state = q.kind != A::ParamKind::kConst && q.kind != A::ParamKind::kEnv && q.kind != A::ParamKind::kLocal;
            const bool skip = !((state ? arb_state_groups(q.state) : kSgArb) & changed_groups);
#ifndef GL_STATE_VERIFY
            if (skip) continue;
#endif
            const float* src = v;
            const size_t at = size_t{q.index} * 4u;
            set4(v, 0.0f, 0.0f, 0.0f, 0.0f);
            if (q.kind == A::ParamKind::kConst) src = q.v;
            else if (q.kind == A::ParamKind::kEnv) src = at < as->env[s].size() ? as->env[s].data() + at : v;
            else if (q.kind == A::ParamKind::kLocal) src = at < ap->local.size() ? ap->local.data() + at : v;
            else arb_state_value(q.state, v);
            changed |= store_slot(p.cb[s].data() + size_t{p.arb_base[s] + k} * 4u, src, skip);
        }
        if (changed) ++p.cb_gen[s], changed = false;
    }
    // Colour-material state of the vertex program, after its parameters in the vertex stage buffer
    for (uint32_t k = 0; k < p.arb_extra.size(); ++k) {
        const bool skip = !(arb_state_groups(p.arb_extra[k]) & changed_groups);
#ifndef GL_STATE_VERIFY
        if (skip) continue;
#endif
        arb_state_value(p.arb_extra[k], v);
        changed |= store_slot(p.cb[0].data() + size_t{p.arb_extra_base + k} * 4u, v, skip);
    }
    if (changed) ++p.cb_gen[0];
}

// Word i of uniform u in every stage buffer holding it
void store_uniform(ProgObj& p, const sl::Uniform& u, uint32_t i, uint32_t w) {
    for (uint32_t s = 0; s < sl::kLinkStages; ++s) {
        if (u.offset[s] == sl::kNoSlot) continue;
        uint32_t& d = p.cb[s][u.offset[s] + i];
        if (d != w) d = w, ++p.cb_gen[s];
    }
}

uint32_t load_uniform(const ProgObj& p, const sl::Uniform& u, uint32_t i) {
    for (uint32_t s = 0; s < sl::kLinkStages; ++s)
        if (u.offset[s] != sl::kNoSlot) return p.cb[s][u.offset[s] + i];
    return 0u;
}

// Registers built-in uniform i of the program for its updates
bool add_builtin(ProgObj& p, uint32_t i) {
    const char* nm = p.prg.str(p.prg.uniforms[i].name);
    if (p.prg.uniforms[i].draw_param) {
        uint32_t(&at)[2] = p.draw_param[nm[3] == 'D' ? kDrawId : nm[7] == 'V' ? kBaseVertex : kBaseInstance]; // gl_DrawID, gl_BaseVertex, gl_BaseInstance
        at[at[0] != 0u] = i + 1u;
        return true;
    }
    if (str_eq("gl_NumSamples", 13, nm)) return p.num_samples = i + 1u, true;
    BuiltinRef b{i, 0, 0};
    return !parse_builtin(nm, b.kind, b.index) || p.builtins.push(b);
}

void update_builtins(ProgObj& p) {
    for (uint32_t k = 0; k < 3; ++k)
        for (const uint32_t u : p.draw_param[k])
            if (u) store_uniform(p, p.prg.uniforms[u - 1u], 0, ctx().draw_param[k]);
    const GlContext& g = ctx();
    if (p.num_samples) store_uniform(p, p.prg.uniforms[p.num_samples - 1u], 0, draw_samples(g) ? draw_samples(g) : 1u);
    // Only uniforms reading a state group changed since the last update; generations are read first
    uint32_t changed = p.sg_stale;
    uint64_t gen[kSgCount];
    for (uint32_t i = 0; i < kSgCount; ++i) {
        gen[i] = g.sg_gen[i];
        if (gen[i] != p.sg_seen[i]) changed |= 1u << i;
    }
#ifndef GL_STATE_VERIFY
    if (!(changed & (kSgBuiltin | kSgMatMv | kSgMatProj | kSgMatTex | kSgArb))) return;
#endif
    if (p.arb[0] || p.arb[1]) update_arb_params(p, changed);
    float v[16];
    for (const BuiltinRef& b : p.builtins) {
        const bool current = !(builtin_groups(b.kind) & changed);
#ifndef GL_STATE_VERIFY
        if (current) continue;
#endif
        const sl::Uniform& u = p.prg.uniforms[b.uniform];
        for (uint32_t e = 0; e < u.array; ++e) {
            const uint32_t cols = builtin_value(b.kind, b.index + e, v);
            for (uint32_t c = 0; c < cols && c < u.cols; ++c)
                for (uint32_t r = 0; r < u.rows; ++r) {
                    const uint32_t i = (e * u.cols + c) * 4u + r;
#ifdef GL_STATE_VERIFY
                    if (current && load_uniform(p, u, i) != fbits(v[c * 4u + r])) sg_verify_failed("built-in", b.kind);
#endif
                    store_uniform(p, u, i, fbits(v[c * 4u + r]));
                }
        }
    }
    for (uint32_t i = 0; i < kSgCount; ++i) p.sg_seen[i] = gen[i];
    p.sg_stale = 0;
}

// --- Shader transport ---------------------------------------------------------------------------

uint32_t create_pipe_shader(const gpu::shader::Module& m) {
    Vec<uint8_t> wire;
    GlslState* st = S();
    if (hw_fixed(ctx())) return st->next_pipe_id++; // runs on the CPU only
    if (!gpu::shader::serialize(m, wire)) return 0;
    const uint32_t id = st->next_pipe_id++;
    const uint32_t n = static_cast<uint32_t>(wire.size());
    if (n <= payload_room(n)) {
        const uint32_t a[2] = {id, n};
        push_data(GpuCmdOp::kPipeShaderCreate, a, 2, wire.data(), n);
        return id;
    }
    // Large modules go through a temporary buffer
    const uint32_t h = gem_buffer(n);
    if (!h) return 0;
    buf_write(h, 0, wire.data(), n);
    uint32_t w[5];
    hdr(w, GpuCmdOp::kPipeShaderCreateBo, 5);
    w[1] = id, w[2] = h, w[3] = 0, w[4] = n;
    push_words(w, 5);
    gem_close(h);
    return id;
}

bool copy_module(const gpu::shader::Module& in, gpu::shader::Module& out) {
    Vec<uint8_t> wire;
    return gpu::shader::serialize(in, wire) && gpu::shader::deserialize(wire.data(), wire.size(), out);
}

// Copies code into m and runs epilogue where its outputs are final: before every return and at the end, in
// geometry shaders before every emitted vertex. edit changes the instructions after that.
template <typename E, typename F>
void rewrite_outputs(gpu::shader::Module& m, E edit, F epilogue) {
    namespace S = gpu::shader;
    const bool gs = m.stage == S::Stage::kGeometry;
    Vec<S::Inst> code = static_cast<Vec<S::Inst>&&>(m.code);
    m.code = Vec<S::Inst>{};
    for (S::Inst in : code) {
        if (in.op == (gs ? S::Op::kEmit : S::Op::kRet)) epilogue();
        edit(in);
        m.code.push(in);
    }
    if (!gs) epilogue();
}

// Clamps the colour outputs of any stage to [0, 1] (GL 3.0 sections 2.14.6 and 3.8): the module writes
// temporaries that are stored where the outputs are final. False when it writes no colour.
bool lower_color_clamp(gpu::shader::Module& m, uint32_t ints = 0) {
    namespace S = gpu::shader;
    const uint32_t n = static_cast<uint32_t>(m.outputs.size());
    // Integer outputs (bit per index in ints) are never clamped
    auto colour = [&](uint32_t i) {
        return m.outputs[i].sem == S::Sem::kBackColor || (m.outputs[i].sem == S::Sem::kColor && !(ints >> m.outputs[i].index & 1u));
    };
    bool any = false, rel = false;
    for (uint32_t i = 0; i < n; ++i) any |= colour(i);
    if (!any) return false;
    for (const S::Inst& in : m.code) {
        rel |= in.dst.file == S::File::kOutput && in.dst.rel != S::kNoRel;
        for (const S::Src& s : in.src) rel |= s.file == S::File::kOutput && s.rel != S::kNoRel;
    }
    const uint32_t base = m.temp(n);
    if (rel) m.array(base, n); // indexed access needs all outputs side by side
    auto moved = [&](uint32_t i) { return i < n && (rel || colour(i)); };
    rewrite_outputs(m, [&](S::Inst& in) {
        if (in.dst.file == S::File::kOutput && moved(in.dst.index)) in.dst.file = S::File::kTemp, in.dst.index += base;
        for (S::Src& s : in.src)
            if (s.file == S::File::kOutput && moved(s.index)) s.file = S::File::kTemp, s.index += base;
    }, [&] {
        for (uint32_t i = 0; i < n; ++i)
            if (moved(i)) m.emit(S::Op::kMov, S::odst(i, m.outputs[i].mask), S::rsrc(base + i)).dst.sat = colour(i);
    });
    return !m.failed() && S::validate(m);
}

// Pipe shader of a copy of m that edit() changes, or `same` if edit() returns false; 0 and an error without memory
template <class Edit> uint32_t create_edited_shader(const gpu::shader::Module& m, uint32_t same, Edit edit) {
    gpu::shader::Module out;
    bool edited = false;
    const bool fits = usr::Session::run([&] {
        gpu::shader::Module c;
        edited = copy_module(m, c) && edit(c);
        if (edited) out = static_cast<gpu::shader::Module&&>(c);
    });
    if (fits && !edited) return same;
    const uint32_t id = fits ? create_pipe_shader(out) : 0u;
    if (!id) set_err(GL_OUT_OF_MEMORY);
    return id;
}

// Last vertex stage with clamped colour outputs, the default, or as written
uint32_t create_vertex_shader(const gpu::shader::Module& vs, bool clamp) {
    constexpr uint32_t kSame = ~0u;
    const uint32_t id = clamp ? create_edited_shader(vs, kSame, [](gpu::shader::Module& m) { return lower_color_clamp(m); }) : kSame;
    return id == kSame ? create_pipe_shader(vs) : id;
}

// Redirects writes of output o to temp t and runs epilogue where the outputs are final
template <typename F> void wrap_output(gpu::shader::Module& m, uint32_t o, uint32_t t, F epilogue) {
    namespace S = gpu::shader;
    rewrite_outputs(m, [&](S::Inst& in) {
        if (in.dst.file == S::File::kOutput && in.dst.index == o) in.dst.file = S::File::kTemp, in.dst.index = t;
        for (S::Src& src : in.src)
            if (src.file == S::File::kOutput && src.index == o) src.file = S::File::kTemp, src.index = t;
    }, epilogue);
}

// User planes clip gl_Position unless the shader writes clip distances or a clip vertex (GLSL 1.30 section 7.1);
// c[0][slot..] holds the planes as glClipPlane stored them, which that section compares with gl_Position
bool lower_position_clip(gpu::shader::Module& m, uint32_t slot) {
    namespace S = gpu::shader;
    uint32_t o = 0;
    while (o < m.outputs.size() && m.outputs[o].sem != S::Sem::kPosition) ++o;
    if (o == m.outputs.size()) return false;
    for (const S::Inst& in : m.code)
        if (in.dst.file == S::File::kOutput && in.dst.rel != S::kNoRel) return false;
    m.cbuf(0, slot + kMaxClipPlanes);
    const uint32_t pos = m.temp(), d[2] = {m.output(S::Sem::kClipDist, 0), m.output(S::Sem::kClipDist, 1)};
    wrap_output(m, o, pos, [&] {
        m.emit(S::Op::kMov, S::odst(o, m.outputs[o].mask), S::rsrc(pos));
        for (uint32_t i = 0; i < kMaxClipPlanes; ++i)
            m.emit(S::Op::kDp4, S::odst(d[i / 4], static_cast<uint8_t>(1u << (i & 3u))), S::rsrc(pos), S::csrc(0, slot + i));
    });
    return !m.failed() && S::validate(m);
}

// Last vertex stage of program p for the current user clip planes and vertex colour clamping
uint32_t vs_variant_id(ProgObj& p) {
    const GlContext& g = ctx();
    const uint32_t s = p.prg.last(), base = stage_id(p, s);
    const gpu::shader::Module& last = p.prg.stage(s);
    const bool clamp = vertex_clamp(g);
    // Integer capable devices have the constants to spare; before GLSL 1.30 this clipping is undefined
    if (g.clip_plane_mask && p.own_vs && S()->opt.max_version >= 130 &&
        !(p.prg.flags & (sl::kPrgClipVertex | sl::kPrgClipDistance))) {
        const uint32_t slot = static_cast<uint32_t>(p.prg.defaults[s].size() / 4u); // after the stage's uniforms
        uint32_t& id = p.vs_clip_id[clamp];
        if (!id) id = create_edited_shader(last, base, [&](gpu::shader::Module& m) {
            return lower_position_clip(m, slot) && (!clamp || lower_color_clamp(m) || true); // it may write no colour
        });
        if (!id) return base;
        if (id != base) {
            const size_t words = (slot + kMaxClipPlanes) * 4u;
            Vec<uint32_t>& cb = p.cb[s];
            if (cb.size() < words && !cb.resize(words)) return set_err(GL_OUT_OF_MEMORY), base;
            for (uint32_t i = 0; i < kMaxClipPlanes * 4u; ++i) {
                uint32_t& w = cb[slot * 4u + i];
                const uint32_t v = fbits(g.clip_planes[i / 4u][i % 4u]);
                if (w != v) w = v, ++p.cb_gen[s];
            }
            return id;
        }
    }
    if (clamp) return base;
    if (!p.vs_raw_id) p.vs_raw_id = create_vertex_shader(last, false);
    return p.vs_raw_id ? p.vs_raw_id : base;
}

// Fragment program with the alpha test (GL 2.1 section 4.1.4) of alpha function code af (ff_alpha_code) on
// colour output 0 against word ref of constant buffer 0, like Mesa's nir_lower_alpha_test: the colour goes to a temporary
// that is tested and stored before every return and at the end. False when the program writes no testable colour.
bool lower_alpha_test(gpu::shader::Module& out, uint32_t af, uint32_t ref, bool clamp) {
    namespace S = gpu::shader;
    uint32_t o = 0;
    while (o < out.outputs.size() && !(out.outputs[o].sem == S::Sem::kColor && out.outputs[o].index == 0)) ++o;
    if (o == out.outputs.size()) return false;
    for (const S::Inst& in : out.code)
        if (in.dst.file == S::File::kOutput && in.dst.index == o && in.dst.rel != S::kNoRel) return false;
    const uint32_t slot = ref / 4u;
    out.cbuf(0, slot + 1);
    const uint32_t col = out.temp(), cmp = out.temp();
    // Fragments are discarded when the test fails: NEVER always, else the negated comparison
    constexpr S::Op kFail[8] = {S::Op::kNop, S::Op::kNop, S::Op::kSge, S::Op::kSne,
                                S::Op::kSgt, S::Op::kSle, S::Op::kSeq, S::Op::kSlt};
    wrap_output(out, o, col, [&] {
        if (af == 1u) {
            out.emit(S::Op::kKill);
        } else {
            // With fragment clamping the test sees the clamped colour (GL 3.0 section 3.8)
            out.emit(S::Op::kMov, S::rdst(cmp, 1), S::rsrc(col, S::swz_rep(3))).dst.sat = clamp;
            out.emit(kFail[af], S::rdst(cmp, 1), S::rsrc(cmp, S::swz_rep(0)), S::csrc(0, slot, S::swz_rep(static_cast<uint8_t>(ref % 4u))));
            out.emit(S::Op::kKill, {}, S::rsrc(cmp, S::swz_rep(0)));
        }
        out.emit(S::Op::kMov, S::odst(o, out.outputs[o].mask), S::rsrc(col));
    });
    out.early_depth = false;
    return !out.failed() && S::validate(out);
}

// Point sprites (GL 2.1 section 3.3): texture coordinate sets in `sets` read (s, t, 0, 1) of the point instead.
// faces: only polygons of this facing (1 front, 2 back) are points, 3 all primitives. False when nothing is read.
bool lower_point_coords(gpu::shader::Module& m, uint32_t sets, uint32_t faces) {
    namespace S = gpu::shader;
    const uint32_t n = static_cast<uint32_t>(m.inputs.size());
    auto replaced = [&](uint32_t i) {
        return m.inputs[i].sem == S::Sem::kTexCoord && m.inputs[i].index < 32u && (sets >> m.inputs[i].index & 1u);
    };
    bool any = false, rel = false;
    for (uint32_t i = 0; i < n; ++i) any |= replaced(i);
    if (!any) return false;
    for (const S::Inst& in : m.code)
        for (const S::Src& s : in.src) rel |= s.file == S::File::kInput && s.rel != S::kNoRel;
    const uint32_t base = m.temp(n), zw = m.imm_f(0.0f, 0.0f, 0.0f, 1.0f);
    const uint32_t pc = m.input(S::Sem::kPointCoord, 0, S::Interp::kSmooth, 3);
    const uint32_t face = faces == 3u ? 0u : m.input(S::Sem::kFrontFace, 0, S::Interp::kFlat, 1);
    if (rel) m.array(base, n); // indexed reads of gl_TexCoord need all inputs side by side
    Vec<S::Inst> code = static_cast<Vec<S::Inst>&&>(m.code);
    m.code = Vec<S::Inst>{};
    for (uint32_t i = 0; i < n; ++i) {
        if (replaced(i) && faces != 3u) {
            const S::Src f = S::isrc(face, S::swz_rep(0));
            auto pick = [&](uint32_t mask, S::Src point) {
                const S::Src in = S::isrc(i);
                m.emit(S::Op::kSel, S::rdst(base + i, static_cast<uint8_t>(mask)), f, faces == 1u ? point : in, faces == 1u ? in : point);
            };
            pick(3, S::isrc(pc)), pick(12, S::msrc(zw));
        } else if (replaced(i)) {
            m.emit(S::Op::kMov, S::rdst(base + i, 3), S::isrc(pc));
            m.emit(S::Op::kMov, S::rdst(base + i, 12), S::msrc(zw));
        } else if (rel) {
            m.emit(S::Op::kMov, S::rdst(base + i), S::isrc(i));
        }
    }
    for (S::Inst in : code) {
        for (S::Src& s : in.src)
            if (s.file == S::File::kInput && s.index < n && (s.rel != S::kNoRel || replaced(s.index)))
                s.file = S::File::kTemp, s.index += base;
        m.code.push(in);
    }
    return !m.failed() && S::validate(m);
}

// Stand-ins for a missing stage (GL 2.0 allows one stage to stay fixed function).
constexpr char kFfVertex[] =
    "void main() {\n"
    "  gl_Position = ftransform();\n"
    "  gl_ClipVertex = gl_ModelViewMatrix * gl_Vertex;\n"
    "  gl_FrontColor = gl_Color;\n"
    "  gl_FrontSecondaryColor = gl_SecondaryColor;\n"
    "  gl_TexCoord[0] = gl_TextureMatrix[0] * gl_MultiTexCoord0;\n"
    "  gl_TexCoord[1] = gl_TextureMatrix[1] * gl_MultiTexCoord1;\n"
    "  gl_TexCoord[2] = gl_TextureMatrix[2] * gl_MultiTexCoord2;\n"
    "  gl_TexCoord[3] = gl_TextureMatrix[3] * gl_MultiTexCoord3;\n"
    "  gl_FogFragCoord = abs((gl_ModelViewMatrix * gl_Vertex).z);\n"
    "}\n";
constexpr char kFfFragment[] = "void main() { gl_FragColor = gl_Color; }\n";

bool compile_ff(gpu::shader::Stage stage, sl::Shader& out) {
    const char* src = stage == gpu::shader::Stage::kVertex ? kFfVertex : kFfFragment;
    sl::compile(stage, src, cstr_len(src), S()->opt, out);
    if (!built(out)) return false;
    out.flags |= sl::kShFixedFunction;
    return true;
}

// Shader types by link stage, then compute
constexpr struct {
    GLenum type;
    gpu::shader::Stage stage;
} kStageKinds[kBindStages] = {{GL_VERTEX_SHADER, gpu::shader::Stage::kVertex}, {GL_FRAGMENT_SHADER, gpu::shader::Stage::kFragment},
                              {GL_GEOMETRY_SHADER, gpu::shader::Stage::kGeometry}, {GL_TESS_CONTROL_SHADER, gpu::shader::Stage::kTessCtrl},
                              {GL_TESS_EVALUATION_SHADER, gpu::shader::Stage::kTessEval}, {GL_COMPUTE_SHADER, gpu::shader::Stage::kCompute}};
// Index in there, kBindStages for other enums and types the context does not have
uint32_t stage_of(GLenum type) {
    uint32_t s = 0;
    while (s < kBindStages && kStageKinds[s].type != type) ++s;
    const bool have = s < sl::kLinkGeometry || (s == sl::kLinkGeometry ? gs_ok() : s < sl::kLinkStages ? tess_ok() : compute_ok());
    return have ? s : kBindStages;
}

// Pipe shaders of every stage of the program; the last one before rasterization clamps colours
bool create_stages(ProgObj& p) {
    if (p.prg.compute) return p.cs_id = create_pipe_shader(p.prg.vs);
    bool ok = true;
    for (uint32_t s = 0; s < sl::kLinkStages; ++s)
        if (p.prg.has(s)) ok &= (stage_id(p, s) = s == sl::kLinkFragment ? create_pipe_shader(p.prg.fs) : create_vertex_shader(p.prg.stage(s), s == p.prg.last())) != 0;
    return ok;
}

bool compile_combined_stage(const ProgObj& p, GLenum gl_stage, gpu::shader::Stage stage,
                            sl::Shader& out, Vec<char>& log) {
    Vec<const char*> srcs;
    Vec<size_t> lens;
    for (GLuint name : p.attached) {
        Obj* o = obj(name);
        if (!o || o->kind != kObjShader || o->s->type != gl_stage) continue;
        if (!srcs.push(o->s->src.data()) || !lens.push(o->s->src.size())) return log_no_memory(log);
    }
    sl::compile_units(stage, srcs.data(), lens.data(), static_cast<uint32_t>(srcs.size()), S()->opt, out);
    return built(out) || (log_copy(log, out.log), false);
}

// Components transform feedback records per vertex, and per varying in separate mode, within the pipe's limit
uint32_t max_cap_comps() {
    const uint32_t m = ctx().pipe_caps.max_xfb_components;
    return m && m < abi::kPipeMaxStreamDecls ? m : abi::kPipeMaxStreamDecls;
}
uint32_t max_cap_sep_comps() {
    const uint32_t m = ctx().pipe_caps.max_xfb_components;
    return m && m < 16u ? m : 16u;
}

void install_program(ProgObj& p, sl::Program& np, bool keep, bool own_vs, bool own_fs);

// Before a link or a load; returns whether the executables stay until it succeeds
bool begin_link(ProgObj& p) {
    GlslState* st = S();
    state_changed(kSgAll);
    // A program in use keeps its executables until a relink succeeds (GL 2.1 section 2.15.3)
    const bool keep = (st->cur == &p || p.pipe_refs) && p.exec;
    if (p.pipe_refs) st->pipe_stale = true;
    if (!keep) {
        release_link(p);
        p.exec = false;
        p.prg = sl::Program{};
    }
    p.linked = p.validated = false;
    return keep;
}

// Program without shaders: fixed-function fallback
void install_empty(ProgObj& p, bool keep) {
    if (keep) release_link(p), p.exec = false, p.prg = sl::Program{};
    p.linked = true, p.linked_retrievable = p.retrievable;
}

void link_program(ProgObj& p) {
    const bool keep = begin_link(p);
    sl::Program np;
    const sl::Shader* shs[kBindStages] = {}; // compute at kLinkStages
    uint32_t num[kBindStages] = {};
    constexpr uint32_t kCs = sl::kLinkStages;
    for (GLuint name : p.attached) {
        Obj* o = obj(name);
        if (!o || o->kind != kObjShader) continue;
        const uint32_t s = stage_of(o->s->type);
        shs[s] = &o->s->sh, ++num[s];
        if (!o->s->compiled) return set_log(p.log, "error: attached shader is not compiled");
    }
    uint32_t others = 0;
    for (uint32_t s = 0; s < kCs; ++s) others += num[s];
    sl::Shader joined[kBindStages]; // of several shader objects, or the fixed-function stand-in
    for (uint32_t s = 0; s < kBindStages; ++s) {
        if (num[kCs] && others) return set_log(p.log, "error: compute shaders do not link with shaders of other types");
        if (num[s] < 2) continue;
        // The text has no rule for symbols two modules of one stage would share; Mesa refuses them too
        for (GLuint name : p.attached)
            if (const Obj* o = obj(name); o && o->kind == kObjShader && o->s->spirv && stage_of(o->s->type) == s)
                return set_log(p.log, "error: more than one shader of a type with a SPIR-V module among them");
        if (!compile_combined_stage(p, kStageKinds[s].type, kStageKinds[s].stage, joined[s], p.log)) return;
        shs[s] = &joined[s];
    }
    if (num[kCs]) {
        sl::link_compute(*shs[kCs], np, p.separable);
        if (!built(np)) return log_copy(p.log, np.log);
        return install_program(p, np, keep, false, false);
    }
    if (!num[0] && others > num[1] && !p.separable) return set_log(p.log, "error: geometry and tessellation shaders need a vertex shader");
    if (!others) {
        if (ctx().core) return set_log(p.log, "error: no shader objects are attached");
        // OpenGL 2.0 compatibility profile allows linking an empty program (fixed-function fallback).
        return install_empty(p, keep);
    }
    for (uint32_t s = 0; s < 2; ++s) {
        if (shs[s]) continue;
        if (!compile_ff(kStageKinds[s].stage, joined[s])) return log_copy(p.log, joined[s].log);
        shs[s] = &joined[s];
    }
    Vec<sl::AttribBinding> binds, frag;
    for (size_t i = 0; i < p.bind_off.size(); ++i) binds.push({p.bind_names.data() + p.bind_off[i], p.bind_loc[i]});
    for (size_t i = 0; i < p.frag_off.size(); ++i) frag.push({p.bind_names.data() + p.frag_off[i], p.frag_loc[i] & ~kFragIndex1, p.frag_loc[i] >> 31});
    Vec<const char*> names;
    for (uint32_t off : p.cap_off) names.push(p.cap_names.data() + off);
    if (binds.failed() || frag.failed() || names.failed()) return void(log_no_memory(p.log));
    const sl::Capture cap{names.data(), static_cast<uint32_t>(names.size()), p.cap_separate,
                          p.cap_separate ? max_cap_sep_comps() : max_cap_comps()};
    sl::link(*shs[0], *shs[1], binds.data(), binds.size(), np, frag.data(), frag.size(), cap, shs[sl::kLinkGeometry], p.separable,
             shs[sl::kLinkControl], shs[sl::kLinkEval]);
    if (!built(np)) return log_copy(p.log, np.log);
    install_program(p, np, keep, num[0] != 0, num[1] != 0);
}

// Makes a linked program the executables of p
void install_program(ProgObj& p, sl::Program& np, bool keep, bool own_vs, bool own_fs) {
    GlslState* st = S();
    if (keep) release_link(p);
    p.exec = false;
    p.prg = static_cast<sl::Program&&>(np);
    log_copy(p.log, p.prg.log);
    bool cb_ok = true; // reset() also forgets a failure of the link before
    for (uint32_t s = 0; s < sl::kLinkStages; ++s) {
        p.cb[s].reset();
        p.cb[s].append(p.prg.defaults[s].data(), p.prg.defaults[s].size());
        cb_ok &= !p.cb[s].failed();
    }
    p.sg_stale = kSgAll;
    p.units.reset();
    p.units.resize(p.prg.samplers.size());
    p.block_bind.reset();
    p.block_bind.resize(p.prg.blocks.size());
    p.storage_bind.clear(), p.image_unit.clear();
    cb_ok &= p.storage_bind.resize(p.prg.storage.size()) && p.image_unit.resize(p.prg.images.size());
    p.builtins.clear();
    for (auto& d : p.draw_param) d[0] = d[1] = 0u;
    p.num_samples = 0u;
    for (uint32_t i = 0; i < p.prg.uniforms.size(); ++i) {
        const sl::Uniform& u = p.prg.uniforms[i];
        if (u.builtin) cb_ok &= add_builtin(p, i);
        for (uint32_t k = 0; u.binding != sl::kNoSlot && k < u.array && u.sampler + k < p.units.size(); ++k)
            p.units[u.sampler + k] = static_cast<uint8_t>(u.binding + k);
        for (uint32_t k = 0; u.binding != sl::kNoSlot && u.image != sl::kNoSlot && k < u.array && u.image + k < p.image_unit.size(); ++k)
            p.image_unit[u.image + k] = static_cast<uint8_t>(u.binding + k);
    }
    for (uint32_t i = 0; i < p.storage_bind.size(); ++i)
        if (p.prg.storage[i].binding != sl::kNoSlot) p.storage_bind[i] = p.prg.storage[i].binding;
    for (uint32_t i = 0; i < p.block_bind.size(); ++i)
        if (p.prg.blocks[i].binding != sl::kNoSlot) p.block_bind[i] = p.prg.blocks[i].binding;
    p.clash = -1;
    flush_tris();
    if (!create_stages(p) || !cb_ok || p.units.failed() || p.block_bind.failed()) {
        release_link(p);
        return void(log_no_memory(p.log));
    }
    p.linked = p.exec = p.user_fs = true, p.linked_retrievable = p.retrievable;
    p.own_vs = own_vs && !p.prg.compute, p.own_fs = own_fs && !p.prg.compute;
    for (uint32_t& gen : p.cb_gen) ++gen;
    for (const ProgObj*& o : st->cb_owner)
        if (o == &p) o = nullptr;
}

// --- Uniform access -----------------------------------------------------------------------------

bool is_float_type(sl::GlType t) {
    return t == sl::GlType::kFloat || t == sl::GlType::kVec2 || t == sl::GlType::kVec3 || t == sl::GlType::kVec4;
}
bool is_int_type(sl::GlType t) {
    return t == sl::GlType::kInt || t == sl::GlType::kIVec2 || t == sl::GlType::kIVec3 || t == sl::GlType::kIVec4;
}
bool is_uint_type(sl::GlType t) { return t == sl::GlType::kUint || (t >= sl::GlType::kUVec2 && t <= sl::GlType::kUVec4); }
bool is_bool_type(sl::GlType t) {
    return t == sl::GlType::kBool || t == sl::GlType::kBVec2 || t == sl::GlType::kBVec3 || t == sl::GlType::kBVec4;
}
bool is_sampler_type(sl::GlType t) {
    return (t >= sl::GlType::kSampler1D && t <= sl::GlType::kSampler2DRectShadow) ||
           (t >= sl::GlType::kSampler1DArray && t <= sl::GlType::kSamplerCubeShadow) ||
           (t >= sl::GlType::kISampler1D && t <= sl::GlType::kUSamplerBuffer) ||
           (t >= sl::GlType::kSamplerCubeArray && t <= sl::GlType::kUSamplerCubeArray) ||
           (t >= sl::GlType::kSampler2DMS && t <= sl::GlType::kUSampler2DMSArray);
}
bool is_mat_type(sl::GlType t) {
    return (t >= sl::GlType::kMat2 && t <= sl::GlType::kMat4) || (t >= sl::GlType::kMat2x3 && t <= sl::GlType::kMat4x3) ||
           (t >= sl::GlType::kDMat2 && t <= sl::GlType::kDMat4x3);
}

void store_double(ProgObj& p, const sl::Uniform& u, uint32_t i, double v) {
    const uint64_t w = __builtin_bit_cast(uint64_t, v);
    store_uniform(p, u, i, static_cast<uint32_t>(w)), store_uniform(p, u, i + 1u, static_cast<uint32_t>(w >> 32));
}

// Resolves a location of the current program; nullptr (with error) when invalid, or for location -1.
// glUniform* without a program in use change the active program of the bound pipeline object
ProgObj* pipeline_active_prog() {
    Obj* o = obj(pipeline_active());
    return o && o->kind == kObjProgram ? o->p : nullptr;
}

const sl::Uniform* uniform_at(GLint loc, ProgObj*& p, uint32_t& elem) {
    GlslState* st = S();
    p = !st ? nullptr : st->uni_prog ? st->uni_prog : st->cur_name ? st->cur : pipeline_active_prog();
    if (!p || !p->exec) { set_err(GL_INVALID_OPERATION); return nullptr; }
    if (loc == -1) return nullptr;
    const sl::UniformLoc at = loc >= 0 && static_cast<uint32_t>(loc) < p->prg.locations.size() ? p->prg.locations[static_cast<uint32_t>(loc)]
                                                                                                : sl::UniformLoc{};
    if (at.uniform == sl::kInactiveUniform) return nullptr; // ignored without an error
    if (at.uniform == sl::kNoSlot) return set_err(GL_INVALID_OPERATION), nullptr;
    elem = at.element;
    return &p->prg.uniforms[at.uniform];
}

// glUniform{n}{f,i,ui,d}[v]: values as f32, i32, u32 or f64 bits per component
void set_uniform(GLint loc, uint32_t n, GLsizei count, const void* vals, GLenum src) {
    const bool is_float = src == GL_FLOAT;
    const size_t bytes = (count > 0 ? static_cast<size_t>(count) : 0u) * n * (src == GL_DOUBLE ? 8u : 4u);
    if (gl_compile_data(vals, bytes, [=](const void* d) { set_uniform(loc, n, count, d, src); })) return;
    ProgObj* p;
    uint32_t elem;
    if (count < 0) return set_err(GL_INVALID_VALUE);
    const sl::Uniform* u = uniform_at(loc, p, elem);
    if (!u || !count) return;
    if (is_mat_type(u->type) || (count > 1 && !u->is_array) || u->rows != n || sl::is_double(u->type) != (src == GL_DOUBLE))
        return set_err(GL_INVALID_OPERATION);
    const bool samp = is_sampler_type(u->type), bl = is_bool_type(u->type), dbl = src == GL_DOUBLE;
    if (u->image == sl::kNoSlot && !bl && !dbl && (samp || is_int_type(u->type) ? src != GL_INT : is_uint_type(u->type) ? src != GL_UNSIGNED_INT : !is_float))
        return set_err(GL_INVALID_OPERATION);
    const uint32_t cnt = static_cast<uint32_t>(count) < u->array - elem ? static_cast<uint32_t>(count) : u->array - elem;
    const auto* f = static_cast<const float*>(vals);
    const auto* iv = static_cast<const int32_t*>(vals);
    if (samp) {
        for (uint32_t k = 0; k < cnt; ++k)
            if (iv[k] < 0 || static_cast<uint32_t>(iv[k]) >= image_units()) return set_err(GL_INVALID_VALUE);
        for (uint32_t k = 0; k < cnt; ++k)
            if (u->sampler + elem + k < p->units.size()) p->units[u->sampler + elem + k] = static_cast<uint8_t>(iv[k]);
        p->clash = -1;
        state_changed(kSgTex);
        return;
    }
    if (u->image != sl::kNoSlot) {
        if (src != GL_INT || n != 1) return set_err(GL_INVALID_OPERATION);
        for (uint32_t k = 0; k < cnt; ++k)
            if (iv[k] < 0 || static_cast<uint32_t>(iv[k]) >= kMaxImageUnits) return set_err(GL_INVALID_VALUE);
        for (uint32_t k = 0; k < cnt; ++k)
            if (u->image + elem + k < p->image_unit.size()) p->image_unit[u->image + elem + k] = static_cast<uint8_t>(iv[k]);
        return;
    }
    for (uint32_t i = 0; dbl && i < cnt * n; ++i)
        store_double(*p, *u, (elem + i / n) * u->col_slots() * 4u + i % n * 2u, static_cast<const double*>(vals)[i]);
    for (uint32_t k = 0; !dbl && k < cnt; ++k)
        for (uint32_t c = 0; c < n; ++c) {
            const uint32_t i = k * n + c;
            uint32_t w = is_float ? fbits(f[i]) : static_cast<uint32_t>(iv[i]);
            if (bl) w = (is_float ? f[i] != 0.0f : iv[i] != 0) ? 1u : 0u;
            store_uniform(*p, *u, (elem + k) * 4u + c, w);
        }
}

template <class T>
void set_uniform_matrix(GLint loc, uint32_t cols, uint32_t rows, GLsizei count, GLboolean transpose, const T* v) {
    constexpr bool kDbl = sizeof(T) == 8u;
    const size_t bytes = (count > 0 ? static_cast<size_t>(count) : 0u) * cols * rows * sizeof(T);
    if (gl_compile_data(v, bytes, [=](const void* d) {
            set_uniform_matrix(loc, cols, rows, count, transpose, static_cast<const T*>(d));
        })) return;
    ProgObj* p;
    uint32_t elem;
    if (count < 0) return set_err(GL_INVALID_VALUE);
    const sl::Uniform* u = uniform_at(loc, p, elem);
    if (!u || !count) return;
    if (!is_mat_type(u->type) || sl::is_double(u->type) != kDbl || u->cols != cols || u->rows != rows || (count > 1 && !u->is_array))
        return set_err(GL_INVALID_OPERATION);
    const uint32_t cnt = static_cast<uint32_t>(count) < u->array - elem ? static_cast<uint32_t>(count) : u->array - elem;
    for (uint32_t k = 0; k < cnt; ++k)
        for (uint32_t c = 0; c < cols; ++c)
            for (uint32_t r = 0; r < rows; ++r) {
                const T x = transpose ? v[k * cols * rows + r * cols + c] : v[k * cols * rows + c * rows + r];
                const uint32_t at = ((elem + k) * cols + c) * u->col_slots() * 4u;
                if constexpr (kDbl) store_double(*p, *u, at + r * 2u, x);
                else store_uniform(*p, *u, at + r, fbits(x));
            }
}

// --- Vertex data --------------------------------------------------------------------------------

struct Src {
    const uint8_t* cpu; // first element (client memory or the buffer's CPU copy)
    uint32_t vbo;       // GL buffer id or 0
    uint32_t off;       // byte offset in vbo
    GLint size;
    GLenum type;
    bool norm;
    uint32_t stride;
    uint32_t divisor = 0; // instances per element
    bool bgra = false;    // four components, blue first
    bool integer = false; // kept as 32-bit integers
    bool dbl = false;     // doubles kept as two integers, the low word first
    uint32_t words() const { return static_cast<uint32_t>(size) * (dbl ? 2u : 1u); } // of an element for the shader
};

uint32_t type_bytes(GLenum t) {
    switch (t) {
    case GL_BYTE: case GL_UNSIGNED_BYTE: return 1;
    case GL_SHORT: case GL_UNSIGNED_SHORT: case GL_HALF_FLOAT: return 2;
    case GL_DOUBLE: return 8;
    default: return 4;
    }
}

uint32_t elem_bytes(GLint size, GLenum type) { return attr_word(type) ? 4u : static_cast<uint32_t>(size) * type_bytes(type); }

bool make_src(const void* ptr, uint32_t vbo, GLint size, GLenum type, bool norm, GLsizei stride, Src& s) {
    GlContext& g = ctx();
    const bool bgra = size == GL_BGRA;
    if (bgra) size = 4;
    s = {nullptr, 0, 0, size, type, norm, stride ? static_cast<uint32_t>(stride) : elem_bytes(size, type)};
    s.bgra = bgra;
    if (vbo) {
        const GlBuffer* buf = find_buf(g, vbo);
        if (!buf || !buf->ptr) return false;
        const uintptr_t off = reinterpret_cast<uintptr_t>(ptr);
        if (off >= buf->size) return false;
        s.vbo = vbo, s.off = static_cast<uint32_t>(off), s.cpu = buf->ptr + off;
        return true;
    }
    s.cpu = static_cast<const uint8_t*>(ptr);
    return s.cpu != nullptr;
}

bool attrib_src(const GlContext& g, uint32_t i, Src& s) {
    const GlVertexAttrib& a = g.attribs[i];
    const GlVertexBinding& b = g.attribs[a.binding].bind;
    if (!make_src(reinterpret_cast<const void*>(b.off + a.rel), b.buf, a.size, a.type, a.normalized, 0, s)) return false;
    s.stride = b.stride, s.divisor = b.divisor, s.integer = a.integer, s.dbl = a.dbl;
    return true;
}

// Doubles 0 and 1 of an element, or with half the ones after them
bool attr_half(Src& s, bool half) {
    if (!s.dbl || s.size <= 2) return !half;
    if (half) s.cpu += 16, s.off += 16u, s.size -= 2;
    else s.size = 2;
    return true;
}

// A generic input of the vertex shader: an attribute location, or doubles 2 and 3 of one
struct AttrIn { uint32_t input, loc; bool builtin, half; };
template <class F> void each_input(const sl::Program& p, F f) {
    for (const sl::Attribute& a : p.attribs)
        for (uint32_t k = 0; k < a.locs; ++k) f(AttrIn{a.location + k, a.location + k, a.builtin, false});
    for (const sl::AttribHalf& h : p.attrib_halves) f(AttrIn{h.input, h.location, false, true});
}

AttrIn input_at(const sl::Program& p, uint32_t input) {
    AttrIn r{input, input, false, false};
    each_input(p, [&](const AttrIn& in) { in.input == input ? void(r = in) : void(); });
    return r;
}

// Array source of an input, else its current value in cur (always with arrays false).
bool attr_source(const AttrIn& in, Src& s, float* cur, bool arrays = true) {
    GlContext& g = ctx();
    const uint32_t loc = in.loc;
    const bool builtin = in.builtin;
    set4(cur, 0.0f, 0.0f, 0.0f, 1.0f);
    if (builtin) {
        // Generic attribute 0 aliases gl_Vertex and takes precedence over the vertex array (GL 2.1 section 2.7)
        if (loc == 0 && arrays && g.attribs[0].enabled) return attrib_src(g, 0, s) && attr_half(s, false);
        if (loc == 0 && arrays && g.va_pos_en)
            return make_src(g.va_pos_ptr, g.va_pos_vbo, g.va_pos_sz, g.va_pos_type, false, g.va_pos_stride, s);
        if (loc == 2) {
            if (arrays && g.va_norm_en) return make_src(g.va_norm_ptr, g.va_norm_vbo, 3, g.va_norm_type, true, g.va_norm_stride, s);
            set4(cur, g.cur_nx, g.cur_ny, g.cur_nz, 1.0f);
        } else if (loc == 3) {
            if (arrays && g.va_col_en) return make_src(g.va_col_ptr, g.va_col_vbo, g.va_col_sz, g.va_col_type, true, g.va_col_stride, s);
            set4(cur, g.cur_r, g.cur_g, g.cur_b, g.cur_a);
        } else if (loc == 4) {
            if (arrays && g.va_sec_en) return make_src(g.va_sec_ptr, g.va_sec_vbo, g.va_sec_sz, g.va_sec_type, true, g.va_sec_stride, s);
            set4(cur, g.cur_sec_r, g.cur_sec_g, g.cur_sec_b, 1.0f);
        } else if (loc == 5) {
            if (arrays && g.va_fog_en) return make_src(g.va_fog_ptr, g.va_fog_vbo, 1, g.va_fog_type, false, g.va_fog_stride, s);
            cur[0] = g.cur_fog_coord;
        } else if (loc >= 8 && loc - 8u < kMaxTexUnits) {
            const GlTexUnit& tu = g.tex_units[loc - 8u];
            if (arrays && tu.va_uv_en) return make_src(tu.va_uv_ptr, tu.va_uv_vbo, tu.va_uv_sz, tu.va_uv_type, false, tu.va_uv_stride, s);
            set4(cur, tu.cur_u, tu.cur_v, tu.cur_r, tu.cur_q);
        }
        if (loc == 0 || !arrays || !g.attribs[loc].enabled) return false; // generic arrays alias the built-ins
    }
    if (arrays && g.attribs[loc].enabled) return attrib_src(g, loc, s) && attr_half(s, in.half);
    // Generic attribute 0 is the vertex: without its own array it takes the vertex array (GL 2.1 section 2.8)
    if (loc == 0 && arrays && g.va_pos_en && !in.half)
        return make_src(g.va_pos_ptr, g.va_pos_vbo, g.va_pos_sz, g.va_pos_type, false, g.va_pos_stride, s);
    if (!builtin) __builtin_memcpy(cur, g.attr_cur[loc] + (in.half ? 4 : 0), 16);
    return false;
}

float read_comp(const uint8_t* p, GLenum type, bool norm) {
    switch (type) {
    case GL_BYTE: { int8_t v; __builtin_memcpy(&v, p, 1); return norm ? static_cast<float>(from_snorm(v, 8)) : v; }
    case GL_UNSIGNED_BYTE: return norm ? *p / 255.0f : *p;
    case GL_SHORT: { int16_t v; __builtin_memcpy(&v, p, 2); return norm ? static_cast<float>(from_snorm(v, 16)) : v; }
    case GL_UNSIGNED_SHORT: { uint16_t v; __builtin_memcpy(&v, p, 2); return norm ? v / 65535.0f : v; }
    case GL_INT: {
        int32_t v; __builtin_memcpy(&v, p, 4);
        return norm ? static_cast<float>(from_snorm(v, 32)) : static_cast<float>(v);
    }
    case GL_UNSIGNED_INT: {
        uint32_t v; __builtin_memcpy(&v, p, 4);
        return norm ? static_cast<float>(v / 4294967295.0) : static_cast<float>(v);
    }
    case GL_DOUBLE: { double v; __builtin_memcpy(&v, p, 8); return static_cast<float>(v); }
    case GL_HALF_FLOAT: { uint16_t v; __builtin_memcpy(&v, p, 2); return gpu::sw::h2f(v); }
    case GL_FIXED: { int32_t v; __builtin_memcpy(&v, p, 4); return static_cast<float>(v) / 65536.0f; } // s15.16, never normalized
    default: { float v; __builtin_memcpy(&v, p, 4); return v; }
    }
}

// Components of the element at p
uint32_t read_int(const uint8_t* p, GLenum type) {
    uint32_t v = 0;
    __builtin_memcpy(&v, p, type_bytes(type));
    if (type == GL_BYTE || type == GL_SHORT) {
        const uint32_t sh = type == GL_BYTE ? 24u : 16u;
        v = static_cast<uint32_t>(static_cast<int32_t>(v << sh) >> sh);
    }
    return v;
}

void read_elem(const Src& s, const uint8_t* p, float* out) {
    const uint32_t n = static_cast<uint32_t>(s.size), tb = type_bytes(s.type);
    for (uint32_t c = 0; s.dbl && c < n; ++c) {
        uint64_t v;
        __builtin_memcpy(&v, p + c * 8u, 8);
        const uint32_t w[2] = {static_cast<uint32_t>(v), static_cast<uint32_t>(v >> 32)};
        __builtin_memcpy(out + c * 2u, w, 8);
    }
    if (s.dbl) return;
    for (uint32_t c = 0; s.integer && c < n; ++c) {
        const uint32_t v = read_int(p + c * tb, s.type);
        __builtin_memcpy(out + c, &v, 4);
    }
    if (s.integer) return;
    if (attr_word(s.type)) {
        uint32_t v;
        __builtin_memcpy(&v, p, 4);
        for (uint32_t c = 0; c < n; ++c) out[c] = packed_comp(v, s.type, s.bgra && c < 3u ? 2u - c : c, s.norm);
        return;
    }
    for (uint32_t c = 0; c < n; ++c) out[c] = read_comp(p + (s.bgra && c < 3u ? 2u - c : c) * tb, s.type, s.norm);
}

abi::PipeFmt uint_fmt(uint32_t n) {
    constexpr abi::PipeFmt f[] = {abi::PipeFmt::kR32Uint, abi::PipeFmt::kR32G32Uint, abi::PipeFmt::kR32G32B32Uint,
                                  abi::PipeFmt::kR32G32B32A32Uint};
    return n - 1u < 4u ? f[n - 1u] : abi::PipeFmt::kNone;
}

// Input of the linked program read as words: int, uint, double and their vectors
bool attr_int(const ProgObj& p, uint32_t loc) {
    for (const sl::AttribHalf& h : p.prg.attrib_halves)
        if (loc == h.input) return true;
    for (const sl::Attribute& a : p.prg.attribs) {
        const uint32_t t = static_cast<uint32_t>(a.type);
        if (loc >= a.location && loc < a.location + a.locs)
            return sl::is_double(a.type) || t == GL_INT || t == GL_UNSIGNED_INT || (t >= GL_INT_VEC2 && t <= GL_INT_VEC4) || (t >= 0x8DC6u && t <= 0x8DC8u);
    }
    return false;
}

// Pipe format the GPU fetches directly; kNone when the data must be converted.
abi::PipeFmt direct_fmt(const Src& s) {
    using F = abi::PipeFmt;
    if (s.size < 1 || s.size > 4 || s.bgra) return F::kNone;
    const uint32_t n = static_cast<uint32_t>(s.size);
    if (s.dbl) return n <= 2u && !abi::is_big_endian() ? uint_fmt(s.words()) : F::kNone;
    if (s.integer) {
        switch (s.type) {
        case GL_INT: case GL_UNSIGNED_INT: return uint_fmt(n);
        case GL_UNSIGNED_BYTE: return n == 4 ? F::kR8G8B8A8Uint : F::kNone;
        case GL_BYTE: return n == 4 ? F::kR8G8B8A8Sint : F::kNone;
        case GL_SHORT: return n == 2 ? F::kR16G16Sint : n == 4 ? F::kR16G16B16A16Sint : F::kNone;
        default: return F::kNone;
        }
    }
    switch (s.type) {
    case GL_FLOAT: { constexpr F f[] = {F::kR32Float, F::kR32G32Float, F::kR32G32B32Float, F::kR32G32B32A32Float}; return f[n - 1]; }
    case GL_UNSIGNED_BYTE: return n == 4 ? (s.norm ? F::kR8G8B8A8Unorm : F::kR8G8B8A8Uscaled) : F::kNone;
    case GL_BYTE: return n == 4 && s.norm ? F::kR8G8B8A8Snorm : F::kNone;
    case GL_SHORT:
        if (n == 2) return s.norm ? F::kR16G16Snorm : F::kR16G16Sscaled;
        return n == 4 ? (s.norm ? F::kR16G16B16A16Snorm : F::kR16G16B16A16Sscaled) : F::kNone;
    case GL_UNSIGNED_SHORT:
        return !s.norm ? F::kNone : n == 2 ? F::kR16G16Unorm : n == 4 ? F::kR16G16B16A16Unorm : F::kNone;
    case GL_UNSIGNED_INT_10F_11F_11F_REV:
        return glsl_fmt_caps(F::kR11G11B10Float, 0u) & abi::kFmtCapVertex ? F::kR11G11B10Float : F::kNone;
    default: return F::kNone;
    }
}

abi::PipeFmt float_fmt(uint32_t n) {
    constexpr abi::PipeFmt f[] = {abi::PipeFmt::kR32Float, abi::PipeFmt::kR32G32Float, abi::PipeFmt::kR32G32B32Float,
                                  abi::PipeFmt::kR32G32B32A32Float};
    return f[n - 1];
}

uint32_t mirror_pages(const Mirror& m) {
    return (m.bytes + 4095u) / 4096u;
}

void release_spares(Mirror& m) {
    if (auto* r = m.spares) {
        for (uint32_t i = 0; i < r->count; ++i) gem_close(r->handles[i]);
        S()->spare_count -= r->count;
        S()->spare_pages -= r->count * mirror_pages(m);
        gpu::destroy(r);
        m.spares = nullptr;
    }
}

void release_mirror(Mirror& m) {
    release_spares(m);
    gem_close(m.handle);
}

// A whole replacement need not overwrite a buffer the last draw is reading.
// Keep up to 96 generations of a frequently replaced store. Even after wrap,
// kBufWrite still orders any genuine conflicts against the GPU. Allocation
// of a spare is optional, bounded in both handles and pages per context.
void rename_mirror(Mirror& m) {
    GlslState* st = S();
    if (st->no_spares) return;
    const uint32_t pages = mirror_pages(m);
    const bool room = st->spare_count < 512 && st->spare_pages + pages <= 2048; // 8 MiB
    if (!m.spares && room) m.spares = gpu::make<MirrorRing>();
    auto* r = m.spares;
    if (!r) return;
    // Allow three frames of this buffer's observed replacement rate.
    // A once-per-frame update should not grow to the per-buffer limit.
    if (r->frame != ctx().swaps) {
        r->frame = ctx().swaps;
        r->replacements = 0;
    }
    ++r->replacements;
    if (room && r->count < sizeof(r->handles) / sizeof(r->handles[0]) &&
        r->count + 1 < 3 * r->replacements) {
        abi::DrmReq req{};
        req.flags = abi::kGemFlagBuffer;
        req.width = m.bytes;
        st->trying_spare = true;
        const uint32_t h = gem_create(req);
        st->trying_spare = false;
        if (h) {
            ++st->spare_count;
            st->spare_pages += pages;
            r->handles[r->count++] = m.handle;
            m.handle = h;
            return;
        }
    }
    if (r->count) {
        const uint32_t h = r->handles[r->next];
        r->handles[r->next] = m.handle;
        if (++r->next == r->count) r->next = 0;
        m.handle = h;
    }
}

// GPU copy of a GL buffer object, refreshed when the CPU copy changed. The next command reads bytes [at, at + n).
uint32_t mirror(uint32_t id, size_t at = 0, size_t n = ~size_t{0}) {
    GlContext& g = ctx();
    GlslState* st = S();
    const GlBuffer* gb = find_buf(g, id);
    if (!gb || !gb->ptr) return 0;
    Mirror* mp = st->mirrors.ensure(id);
    if (!mp) return set_err(GL_OUT_OF_MEMORY), 0u;
    Mirror& m = *mp;
    if (gb->seen) glsl_buffer_refresh(id, at, n);
    if (m.gpu) return m.handle;
    const uint32_t bytes = static_cast<uint32_t>(gb->size);
    if (!m.handle || m.bytes < bytes) {
        release_mirror(m);
        m.handle = gem_buffer(bytes), m.bytes = bytes, m.dirty = true;
        if (!m.handle) return 0;
    } else if (m.dirty && (g.caps & abi::kDrmCapBufferedFlip) && m.bytes <= 65536u &&
               !gb->immutable && !gb->texels && (gb->usage == GL_STREAM_DRAW || gb->usage == GL_DYNAMIC_DRAW)) {
        rename_mirror(m);
    }
    auto upload = [&](size_t lo, size_t hi) {
        if (gb->seen) __builtin_memcpy(gb->seen + lo, gb->ptr + lo, hi - lo);
        buf_write(m.handle, static_cast<uint32_t>(lo), (gb->seen ? gb->seen : gb->ptr) + lo, static_cast<uint32_t>(hi - lo));
    };
    if (m.dirty) upload(0, bytes);
    for (size_t i = 0; !m.dirty && i < m.parts.v.count; ++i) upload(m.parts.v[i].lo, m.parts.v[i].hi);
    m.parts.clear();
    m.dirty = m.gpu = false;
    return m.handle;
}

} // namespace

// Space for one draw's streamed data; the buffer holds at least two draws so wrapping never overwrites
// data of the draw being assembled.
bool stream_reserve(uint32_t bytes) {
    GlslState* st = S();
    if (2u * bytes > st->stream_bytes) {
        uint32_t sz = st->stream_bytes ? st->stream_bytes : 1u << 20;
        while (sz < 2u * bytes) sz *= 2u;
        uint32_t h = 0, shm_id = 0;
        uint8_t* cpu = nullptr;
        if (ctx().caps & abi::kDrmCapShmBuffer) {
            abi::DrmReq r{};
            r.flags = abi::kGemFlagBuffer | abi::kGemFlagShm;
            r.width = sz;
            abi::DrmResp resp{};
            h = gem_create(r, &resp);
            if (h && resp.shm_id) {
                cpu = shm_buf_map(resp.shm_id, sz);
                if (cpu) shm_id = resp.shm_id;
            }
        }
        if (!h) h = gem_buffer(sz);
        if (!h) return false;
        if (st->stream_shm_id) {
            flush_cs();
            if (!hw_fixed(ctx())) sync_finish();
            shm_buf_unmap(st->stream_shm_id);
        }
        gem_close(st->stream_h);
        st->stream_h = h, st->stream_bytes = sz, st->stream_pos = 0, st->stream_slice = 0;
        for (bool& f : st->stream_fenced) f = false;
        st->stream_shm_id = shm_id, st->stream_cpu = cpu;
    }
    const bool sliced = st->stream_cpu != nullptr && !hw_fixed(ctx()) && st->stream_bytes >= kStreamSlices * 4096u;
    const uint32_t slice_sz = sliced ? (st->stream_bytes / kStreamSlices) : 0u;
    auto fence_slice = [&](uint32_t s) {
        if (!sliced || s >= kStreamSlices || st->stream_fenced[s]) return;
        query_cmd(abi::GpuCmdOp::kPipeQueryBegin, kStreamFenceBase + s, static_cast<uint32_t>(abi::PipeQueryType::kFence));
        query_cmd(abi::GpuCmdOp::kPipeQueryEnd, kStreamFenceBase + s);
        st->stream_fenced[s] = true;
    };
    auto wait_slice = [&](uint32_t s) {
        if (!sliced || s >= kStreamSlices || !st->stream_fenced[s]) return;
        uint64_t v = 0;
        (void)query_poll(kStreamFenceBase + s, true, v);
        st->stream_fenced[s] = false;
    };
    if (st->stream_pos + bytes > st->stream_bytes) {
        if (sliced) {
            fence_slice(st->stream_slice);
            flush_cs();
            st->stream_pos = 0;
            st->stream_slice = 0;
        } else {
            if (st->stream_cpu) {
                flush_cs();
                if (!hw_fixed(ctx())) sync_finish();
            }
            st->stream_pos = 0;
        }
    }
    if (sliced && bytes > 0u) {
        const uint32_t first_s = st->stream_pos / slice_sz;
        const uint32_t last_s = (st->stream_pos + bytes - 1u) / slice_sz;
        if (first_s > st->stream_slice) {
            for (uint32_t s = st->stream_slice; s < first_s && s < kStreamSlices; ++s) fence_slice(s);
        }
        for (uint32_t s = first_s; s <= last_s && s < kStreamSlices; ++s) wait_slice(s);
        st->stream_slice = last_s < kStreamSlices ? last_s : (kStreamSlices - 1u);
    }
    return true;
}

uint32_t stream_put(const void* data, uint32_t n) {
    GlslState* st = S();
    const uint32_t off = st->stream_pos;
    if (st->stream_cpu) {
        if (n) __builtin_memcpy(st->stream_cpu + off, data, n);
    } else {
        buf_write(st->stream_h, off, data, n);
    }
    st->stream_pos = (off + n + 15u) & ~15u;
    return off;
}

bool stream_alloc_direct(uint32_t n, uint32_t& off, uint8_t*& dst) {
    GlslState* st = S();
    if (st->stream_cpu) {
        off = st->stream_pos;
        dst = st->stream_cpu + off;
        st->stream_pos = (off + n + 15u) & ~15u;
        return true;
    }
    if (n > kCsPayload || n > payload_room(n)) return false;
    off = st->stream_pos;
    const uint32_t a[3] = {st->stream_h, off, n};
    dst = push_payload(GpuCmdOp::kBufWrite, a, 3, n);
    if (!dst) return false;
    st->stream_pos = (off + n + 15u) & ~15u;
    return true;
}

uint32_t stream_handle() { return S()->stream_h; }

// --- Pipeline state -----------------------------------------------------------------------------

uint32_t compare(GLenum f) { return f >= GL_NEVER && f <= GL_ALWAYS ? f - GL_NEVER : 7u; }

namespace {

uint32_t stencil_op(GLenum op) {
    using O = abi::PipeStencilOp;
    O r = O::kKeep;
    if (op == GL_ZERO) r = O::kZero;
    else if (op == GL_REPLACE) r = O::kReplace;
    else if (op == GL_INCR) r = O::kIncrSat;
    else if (op == GL_DECR) r = O::kDecrSat;
    else if (op == GL_INVERT) r = O::kInvert;
    else if (op == GL_INCR_WRAP) r = O::kIncrWrap;
    else if (op == GL_DECR_WRAP) r = O::kDecrWrap;
    return static_cast<uint32_t>(r);
}

} // namespace

uint32_t blend_factor(GLenum f) {
    using B = abi::PipeBlendFactor;
    B r = B::kOne;
    switch (f) {
    case GL_ZERO: r = B::kZero; break;
    case GL_SRC_COLOR: r = B::kSrcColor; break;
    case GL_ONE_MINUS_SRC_COLOR: r = B::kOneMinusSrcColor; break;
    case GL_DST_COLOR: r = B::kDstColor; break;
    case GL_ONE_MINUS_DST_COLOR: r = B::kOneMinusDstColor; break;
    case GL_SRC_ALPHA: r = B::kSrcAlpha; break;
    case GL_ONE_MINUS_SRC_ALPHA: r = B::kOneMinusSrcAlpha; break;
    case GL_DST_ALPHA: r = B::kDstAlpha; break;
    case GL_ONE_MINUS_DST_ALPHA: r = B::kOneMinusDstAlpha; break;
    case GL_CONSTANT_COLOR: r = B::kConstColor; break;
    case GL_ONE_MINUS_CONSTANT_COLOR: r = B::kOneMinusConstColor; break;
    case GL_CONSTANT_ALPHA: r = B::kConstAlpha; break;
    case GL_ONE_MINUS_CONSTANT_ALPHA: r = B::kOneMinusConstAlpha; break;
    case GL_SRC_ALPHA_SATURATE: r = B::kSrcAlphaSaturate; break;
    case GL_SRC1_COLOR: r = B::kSrc1Color; break;
    case GL_ONE_MINUS_SRC1_COLOR: r = B::kOneMinusSrc1Color; break;
    case GL_SRC1_ALPHA: r = B::kSrc1Alpha; break;
    case GL_ONE_MINUS_SRC1_ALPHA: r = B::kOneMinusSrc1Alpha; break;
    default: break;
    }
    return static_cast<uint32_t>(r);
}

uint32_t blend_eq(GLenum e) {
    using E = abi::PipeBlendEq;
    E r = E::kAdd;
    if (e == GL_FUNC_SUBTRACT) r = E::kSubtract;
    else if (e == GL_FUNC_REVERSE_SUBTRACT) r = E::kReverseSubtract;
    else if (e == GL_MIN) r = E::kMin;
    else if (e == GL_MAX) r = E::kMax;
    return static_cast<uint32_t>(r);
}

namespace {

uint32_t poly_mode(GLenum m) {
    return static_cast<uint32_t>(m == GL_POINT ? abi::PipePolyMode::kPoint
                                 : m == GL_LINE ? abi::PipePolyMode::kLine : abi::PipePolyMode::kFill);
}

} // namespace

uint32_t wrap(GLenum w) {
    using W = abi::PipeWrap;
    W r = W::kRepeat;
    if (w == GL_CLAMP) r = W::kClamp;
    else if (w == GL_CLAMP_TO_EDGE) r = W::kClampToEdge;
    else if (w == kGlClampToBorder) r = W::kClampToBorder;
    else if (w == GL_MIRRORED_REPEAT) r = W::kMirroredRepeat;
    else if (w == GL_MIRROR_CLAMP_TO_EDGE) r = W::kMirrorClampToEdge;
    return static_cast<uint32_t>(r);
}

namespace {

// Colour target of each draw buffer, handle 0 for none; GL_FRONT_AND_BACK and GL_LEFT write both window buffers.
// Returns the count up to the last target.
uint32_t draw_targets(GlImagePlace out[kMaxDrawBuffers]) {
    const GlContext& g = ctx();
    uint32_t win[kMaxDrawBuffers] = {};
    uint32_t n = g.bound_fbo ? g.dfb.ncolors : window_draw_bos(g, win);
    if (n > 1u && hw_fixed(g)) n = 1u; // push_draw repeats the draw for the front buffer
    for (uint32_t i = 0; i < kMaxDrawBuffers; ++i)
        out[i] = i >= n ? GlImagePlace{} : g.bound_fbo ? g.dfb.color_at[i] : GlImagePlace{win[i], 0u, 0u};
    return n;
}

// Front buffer of a window draw to both buffers where the hardware has one colour target, else 0
uint32_t second_buffer() {
    const GlContext& g = ctx();
    uint32_t win[kMaxDrawBuffers] = {};
    return hw_fixed(g) && !g.bound_fbo && window_draw_bos(g, win) > 1u ? win[1] : 0u;
}

// Runs f with bo as the colour target
template <class F> void with_target(uint32_t bo, F f) {
    Vec<uint32_t>& sent = S()->cache[key_of(GpuCmdOp::kPipeSetTargets)];
    uint32_t w[8];
    if (sent.size() != 8u) return; // out of memory
    __builtin_memcpy(w, sent.data(), sizeof(w));
    w[5] = bo;
    push_words(w, 8);
    f();
    push_words(sent.data(), 8);
}

void emit_targets() {
    GlImagePlace color[kMaxDrawBuffers];
    const GlContext& g = ctx();
    const uint32_t n = draw_targets(color);
    const GlImagePlace zs = g.bound_fbo ? g.dfb.zs_at : GlImagePlace{g.z_bo, 0u, 0u};
    // sRGB buffers take stored values unless GL_FRAMEBUFFER_SRGB encodes
    const bool raw = g.bound_fbo && g.dfb.any_srgb && !misc_cap_on<GL_FRAMEBUFFER_SRGB>();
    bool views = raw;
    for (uint32_t i = 0; i < n; ++i) views |= color[i].view != abi::PipeFmt::kNone;
    const uint32_t samples = no_targets(g) && no_attach_ok() ? g.dfb.samples : 0u;
    const bool apart = g.bound_fbo && g.dfb.zs_apart;
    const uint32_t len = apart ? 9 + 4 * n : samples ? 6u : 5 + (views ? 4 : 3) * n;
    uint32_t w[9 + 4 * kMaxDrawBuffers];
    hdr(w, GpuCmdOp::kPipeSetTargets, static_cast<uint16_t>(len));
    w[1] = n, w[2] = zs.handle ? zs.handle : abi::kPipeNone, w[3] = zs.level, w[4] = zs.layer, w[5] = samples;
    for (uint32_t i = 0; i < n; ++i)
        w[5 + 3 * i] = color[i].handle ? color[i].handle : abi::kPipeNone, w[6 + 3 * i] = color[i].level, w[7 + 3 * i] = color[i].layer;
    for (uint32_t i = 0; (views || apart) && i < n; ++i)
        w[5 + 3 * n + i] = color[i].handle && views ? static_cast<uint32_t>(raw ? raw_view(color[i].view, g.dfb.fmts[i]) : color[i].view) : 0u;
    if (apart) w[5 + 4 * n] = 0, w[6 + 4 * n] = g.dfb.s_at.handle, w[7 + 4 * n] = g.dfb.s_at.level, w[8 + 4 * n] = g.dfb.s_at.layer;
    emit(key_of(GpuCmdOp::kPipeSetTargets), w, len);
}

void emit_depth_stencil(bool clear);

// Multisample fragment operations (GL 2.1 section 4.1.3), off without GL_MULTISAMPLE or samples
void emit_samples(bool raw) {
    const GlContext& g = ctx();
    const uint32_t n = draw_samples(g), all = (1u << n) - 1u;
    const bool on = n && g.multisample_en && !raw;
    const uint32_t want = on && misc_cap_on<GL_SAMPLE_MASK>() ? g.sample_mask : ~0u;
    uint32_t w[4], mask = ~0u;
    if (on && misc_cap_on<GL_SAMPLE_COVERAGE>()) {
        mask = (1u << static_cast<uint32_t>(g.sample_cov_val * static_cast<float>(n) + 0.5f)) - 1u;
        if (g.sample_cov_inv) mask = ~mask & all;
    }
    // Integer colours have no alpha value to derive coverage from
    const bool ints = fmt_is_int(g.dfb.fmts[0]);
    const uint32_t len = sample_shading_ok() ? 4u : 3u;
    hdr(w, GpuCmdOp::kPipeSetSamples, len);
    w[1] = mask & want;
    w[2] = (on && !ints && g.sample_cov_en ? abi::kPipeMsAlphaToCoverage : 0u) |
           (on && !ints && misc_cap_on<GL_SAMPLE_ALPHA_TO_ONE>() ? abi::kPipeMsAlphaToOne : 0u);
    w[3] = fbits(on && misc_cap_on<GL_SAMPLE_SHADING>() ? g.min_sample_shading : 0.0f);
    emit(key_of(GpuCmdOp::kPipeSetSamples), w, len);
}

// Enable and rectangle of kPipeSetScissor for a scissor rectangle in storage rows
void scissor_words(bool on, const uint32_t sc[4], uint32_t w[5]) {
    const GlContext& g = ctx();
    uint32_t x0 = 0, y0 = 0, x1 = ~0u, y1 = ~0u;
    const bool win = window_in_part(g); // pixels beside the window do not belong to it (GL 2.1 section 4.1.1)
    if (win) y0 = g.height - g.win_h, x1 = g.win_w, y1 = g.height;
    const bool none = no_targets(g); // nor do those outside of a framebuffer whose images the draw does not reach
    if (none) x1 = g.dfb.width, y0 = draw_up(g) ? 0u : g.dfb.height - g.dfb.rows, y1 = y0 + g.dfb.rows;
    if (on) {
        x0 = x0 > sc[0] ? x0 : sc[0], y0 = y0 > sc[1] ? y0 : sc[1];
        x1 = x1 < sc[0] + sc[2] ? x1 : sc[0] + sc[2], y1 = y1 < sc[1] + sc[3] ? y1 : sc[1] + sc[3];
        if (x1 <= x0 || y1 <= y0) x1 = x0, y1 = y0;
    }
    w[0] = on || win || none, w[1] = x0, w[2] = y0, w[3] = x1 - x0, w[4] = y1 - y0;
    if (!w[0]) w[1] = w[2] = w[3] = w[4] = 0;
}

// All viewports, for a program that selects one by gl_ViewportIndex
void emit_views(ProgObj& p) {
    const GlContext& g = ctx();
    if (p.views < 0) {
        p.views = 0;
        for (const gpu::shader::Io& o : p.prg.stage(p.prg.last()).outputs) p.views |= o.sem == gpu::shader::Sem::kViewport;
    }
    if (!p.views) return;
    const bool up = draw_up(g);
    const float rows = static_cast<float>(active_fb_height(g));
    uint32_t w[2 + kMaxViewports * abi::kPipeViewportWords];
    hdr(w, GpuCmdOp::kPipeSetViewports, sizeof(w) / 4u);
    w[1] = kMaxViewports;
    for (uint32_t i = 0; i < kMaxViewports; ++i) {
        const GlViewRect r = view_rect(g, i);
        uint32_t* v = w + 2 + i * abi::kPipeViewportWords;
        const float edge = g.clip_upper ? r.y + r.h : r.y; // of clip y -1
        v[0] = fbits(r.x), v[1] = fbits(up ? edge : rows - edge), v[2] = fbits(r.w), v[3] = fbits(up != g.clip_upper ? r.h : -r.h);
        v[4] = fbits(r.n), v[5] = fbits(r.f);
        uint32_t sc[4];
        scissor_storage(view_scissor(g, i), sc);
        scissor_words(view_scissor_on(g, i), sc, v + 6);
    }
    emit(kKeyViews, w, sizeof(w) / 4u);
}

} // namespace

// A draw command; to both window buffers it is repeated on one colour target, first without depth and stencil
// writes so that the tests of both passes see the same values
void push_draw(const uint32_t* w, uint32_t n) {
    if (const uint32_t front = second_buffer()) {
        Vec<uint32_t>& sent = S()->cache[key_of(GpuCmdOp::kPipeSetDepthStencil)];
        uint32_t ds[17];
        if (sent.size() == 17u) {
            __builtin_memcpy(ds, sent.data(), sizeof(ds));
            ds[1] &= ~abi::kPipeDsDepthWrite, ds[9] = ds[16] = 0u;
            push_words(ds, 17);
            with_target(front, [&] { push_words(w, n); });
            push_words(sent.data(), 17);
        }
    }
    push_words(w, n);
}

// raw: only the scissor and colour masks apply, as for glAccum(GL_RETURN) (GL 2.1 section 4.2.4)
void emit_fragment_ops(bool raw) {
    GlContext& g = ctx();
    emit_targets();
    uint32_t w[18];
    hdr(w, GpuCmdOp::kPipeSetScissor, 6);
    const uint32_t sc[4] = {g.sc_x, g.sc_y, g.sc_w, g.sc_h};
    scissor_words(g.scissor_en, sc, w + 1);
    emit(key_of(GpuCmdOp::kPipeSetScissor), w, 6);

    // RGBA logic op replaces blending (GL 2.1 section 4.1.10)
    const bool logic = !raw && misc_cap_on<GL_COLOR_LOGIC_OP>();
    hdr(w, GpuCmdOp::kPipeSetLogicOp, 3);
    w[1] = logic, w[2] = g.logic_op - GL_CLEAR;
    emit(key_of(GpuCmdOp::kPipeSetLogicOp), w, 3);
    // Attachments blend by their draw buffer, all colour buffers of the window by the first one
    GlImagePlace color[kMaxDrawBuffers];
    const uint32_t nrt = draw_targets(color);
    for (uint32_t rt = 0; rt < (nrt > 1u ? nrt : 1u); ++rt) {
        // Formats without alpha keep it at 1: destination alpha factors read it as 1 (as Mesa st_atom_blend.c)
        const GLenum base = g.bound_fbo ? g.dfb.bases[rt] : window_base(g);
        const bool alpha = base == GL_RGBA || base == GL_ALPHA || base == GL_LUMINANCE_ALPHA;
        const GlBlend& bl = g.blend[g.bound_fbo ? rt : 0u];
        auto factor = [alpha](GLenum f) {
            if (!alpha && f == GL_DST_ALPHA) f = GL_ONE;
            else if (!alpha && (f == GL_ONE_MINUS_DST_ALPHA || f == GL_SRC_ALPHA_SATURATE)) f = GL_ZERO;
            return blend_factor(f);
        };
        hdr(w, GpuCmdOp::kPipeSetBlend, 10);
        const bool ints = g.bound_fbo && fmt_is_int(g.dfb.fmts[rt]);
        w[1] = rt, w[2] = bl.en && !logic && !raw && !ints, w[3] = factor(bl.src_rgb), w[4] = factor(bl.dst_rgb);
        w[5] = blend_eq(bl.eq), w[6] = factor(bl.src_a), w[7] = factor(bl.dst_a);
        w[8] = blend_eq(bl.eq_alpha), w[9] = g.color_mask_all ? bl.mask & (alpha ? 0xfu : 0x7u) : 0u;
        emit(rt ? kKeyBlend1 + rt - 1u : key_of(GpuCmdOp::kPipeSetBlend), w, 10);
    }

    if (max_samples(g)) emit_samples(raw);
    hdr(w, GpuCmdOp::kPipeSetBlendColor, 5);
    for (int i = 0; i < 4; ++i) w[1 + i] = fbits(draw_unclamped(g) ? g.blend_color[i] : sat(g.blend_color[i]));
    emit(key_of(GpuCmdOp::kPipeSetBlendColor), w, 5);

    if (!raw) return emit_depth_stencil(false);
    hdr(w, GpuCmdOp::kPipeSetDepthStencil, 17);
    for (uint32_t i = 1; i < 17; ++i) w[i] = 0;
    w[2] = compare(GL_ALWAYS);
    emit(key_of(GpuCmdOp::kPipeSetDepthStencil), w, 17);
}

namespace {

// Depth/stencil state of draws, or of clears where the depth mask applies without the depth test
void emit_depth_stencil(bool clear) {
    GlContext& g = ctx();
    uint32_t w[17];
    hdr(w, GpuCmdOp::kPipeSetDepthStencil, 17);
    const bool stencil = g.stencil_test && active_zs_24s8(g) && active_has_stencil(g);
    const bool depth = (clear ? g.depth_write : g.depth_test) && active_has_depth(g);
    w[1] = (depth ? abi::kPipeDsDepthTest : 0u) | (depth && g.depth_write ? abi::kPipeDsDepthWrite : 0u) |
           (stencil ? abi::kPipeDsStencil : 0u);
    w[2] = compare(clear ? GL_ALWAYS : g.depth_func);
    uint32_t* s = w + 3;
    s[0] = compare(g.stencil_func), s[1] = stencil_op(g.stencil_sfail), s[2] = stencil_op(g.stencil_zfail);
    s[3] = stencil_op(g.stencil_zpass), s[4] = g.stencil_ref, s[5] = g.stencil_mask, s[6] = g.stencil_writemask;
    s += 7;
    s[0] = compare(g.stencil_back_func), s[1] = stencil_op(g.stencil_back_sfail);
    s[2] = stencil_op(g.stencil_back_zfail), s[3] = stencil_op(g.stencil_back_zpass), s[4] = g.stencil_back_ref;
    s[5] = g.stencil_back_mask, s[6] = g.stencil_back_writemask;
    emit(key_of(GpuCmdOp::kPipeSetDepthStencil), w, 17);
}

// Distance attenuation changes the size of fixed-function points (GL 2.1 section 3.3)
bool point_attenuated(const GlContext& g) {
    return g.point_atten[0] != 1.0f || g.point_atten[1] != 0.0f || g.point_atten[2] != 0.0f;
}

// glShadeModel does not apply to colours the fragment shader declares with an interpolation qualifier
bool colors_qualified() {
    if (!glsl_active()) return false;
    const bool* q = S()->cur->prg.color_qualified;
    return q[0] || q[1];
}

// Window coordinates of the current fragment shader or program count from the top (ARB_fragment_coord_conventions)
bool coord_upper_left() {
    if (glsl_stage_owned(1)) return S()->cur->prg.flags & sl::kPrgUpperLeft;
    const ArbProg* fp = arb_stage(1);
    return fp && fp->prg.ok && fp->prg.origin_upper_left;
}

// Target row the window coordinates count from: a window is the lower part of its buffers, attachments can be higher
// than their framebuffer
uint32_t coord_row(const GlContext& g, bool upper) {
    if (!upper) return no_targets(g) && !draw_up(g) ? g.dfb.height : abi::kPipeNone;
    const uint32_t rows = g.bound_fbo ? g.dfb.rows : g.win_h;
    return draw_up(g) ? rows : active_fb_height(g) - rows;
}

// The pipe counts rows from the first one, which is GL row 0 in bottom-up targets only: what GL calls lower left is
// the pipe's upper left there.
void emit_raster() {
    GlContext& g = ctx();
    const bool upper = coord_upper_left(), up = draw_up(g);
    uint32_t w[13];
    hdr(w, GpuCmdOp::kPipeSetViewport, 7);
    const bool rising = up != g.clip_upper; // clip y and target rows
    w[1] = fbits(g.vp.x), w[2] = fbits((up ? g.vp_gl_y : g.vp.y) + (rising ? 0.0f : g.vp.height));
    w[3] = fbits(g.vp.width), w[4] = fbits(rising ? g.vp.height : -g.vp.height);
    w[5] = fbits(g.vp.min_depth), w[6] = fbits(g.vp.max_depth);
    emit(key_of(GpuCmdOp::kPipeSetViewport), w, 7);

    hdr(w, GpuCmdOp::kPipeSetRaster, 12);
    // Fixed-function hardware attenuates and limits the size itself
    const bool fixed = hw_fixed(g), prog_size = glsl_active() ? g.prog_point_size : S()->points && point_attenuated(g) && !fixed;
    w[1] = (g.front_ccw != rising ? abi::kPipeRsFrontCcw : 0u) | (g.clip_zero ? abi::kPipeRsClipHalfZ : 0u) | (prog_size ? abi::kPipeRsProgPointSize : 0u) |
           (g.sprite_lower_left != up ? abi::kPipeRsPointSpriteLowerLeft : 0u) |
           (g.poly_offset_fill ? abi::kPipeRsOffsetFill : 0u) |
           (g.poly_offset_line ? abi::kPipeRsOffsetLine : 0u) |
           (g.poly_offset_point ? abi::kPipeRsOffsetPoint : 0u) |
           (g.shade_model == GL_FLAT && !colors_qualified() ? abi::kPipeRsFlatShade : 0u) | abi::kPipeRsPointSprite |
           (misc_cap_on<GL_RASTERIZER_DISCARD>() || S()->cap_pass == CapPass::kRecord || S()->cap_pass == CapPass::kProbe ? abi::kPipeRsDiscard : 0u) |
           (misc_cap_on<GL_LINE_STIPPLE>() ? abi::kPipeRsLineStipple : 0u) |
           (misc_cap_on<GL_LINE_SMOOTH>() ? abi::kPipeRsLineSmooth : 0u) |
           (g.multisample_en ? abi::kPipeRsMultisample : 0u) |
           (misc_cap_on<GL_POINT_SMOOTH>() && !misc_cap_on<GL_POINT_SPRITE>() ? abi::kPipeRsPointSmooth : 0u) |
           (misc_cap_on<GL_POLYGON_STIPPLE>() ? abi::kPipeRsPolyStipple : 0u) |
           // Back colours: two-sided lighting for fixed function, GL_VERTEX_PROGRAM_TWO_SIDE for programs
           ((glsl_active() || (arb_active() && arb_stage(0)) ? misc_cap_on<GL_VERTEX_PROGRAM_TWO_SIDE>() : g.lighting_en && g.light_two_side)
                ? abi::kPipeRsTwoSide : 0u) |
           (g.provoking == GL_FIRST_VERTEX_CONVENTION && !S()->quads ? abi::kPipeRsFlatFirst : 0u) |
           (misc_cap_on<GL_DEPTH_CLAMP>() ? abi::kPipeRsDepthClamp : 0u) | (upper != up ? 0u : abi::kPipeRsFragCoordLowerLeft) |
           (fragment_clamp(g) ? abi::kPipeRsClampFragColor : 0u);
    abi::PipeCull cull = abi::PipeCull::kNone;
    if (g.cull_en)
        cull = g.cull_face == GL_FRONT ? abi::PipeCull::kFront
             : g.cull_face == GL_BACK  ? abi::PipeCull::kBack : abi::PipeCull::kFrontAndBack;
    w[2] = static_cast<uint32_t>(cull);
    w[3] = poly_mode(g.poly_mode_front);
    w[4] = poly_mode(g.poly_mode_back);
    w[5] = fbits(g.poly_offset_factor), w[6] = fbits(g.poly_offset_units), w[7] = fbits(g.poly_offset_clamp);
    // Widths clamp to the implementation range (GL 2.1 section 3.4); aliased widths round in the backend
    const float lw_max = g.pipe_caps.max_line_width ? __builtin_bit_cast(float, g.pipe_caps.max_line_width) : g.line_width;
    const float lw = g.line_width < 1.0f ? 1.0f : g.line_width > lw_max ? lw_max : g.line_width;
    // min, then max: GL 2.1 equation 3.1 leaves the result undefined when the minimum is larger
    const float ps = fixed || g.point_size >= g.point_size_min ? g.point_size : g.point_size_min;
    w[8] = fbits(!fixed && ps > g.point_size_max ? g.point_size_max : ps), w[9] = fbits(lw), w[10] = g.clip_plane_mask;
    w[11] = coord_row(g, upper);
    emit(key_of(GpuCmdOp::kPipeSetRaster), w, 12);
    uint32_t sw[35];
    hdr(sw, GpuCmdOp::kPipeSetStipple, 35);
    sw[1] = g.line_stipple_factor, sw[2] = g.line_stipple_pattern;
    // The pattern's rows follow the fragment coordinates
    for (uint32_t i = 0; i < 32; ++i) sw[3 + i] = g.poly_stipple[(upper ? active_fb_height(g) - 1u - i : i) & 31u];
    emit(key_of(GpuCmdOp::kPipeSetStipple), sw, 35);
}

// Components of a colour in the base format (GL 2.1 table 3.23)
uint32_t color_swizzle(GLenum base) {
    using abi::kPipeSwzR, abi::kPipeSwzG, abi::kPipeSwzB, abi::kPipeSwzA, abi::kPipeSwz0, abi::kPipeSwz1;
    auto sw = [](uint32_t r, uint32_t gg, uint32_t b, uint32_t a) { return r | gg << 8 | b << 16 | a << 24; };
    switch (base) {
    case GL_RGB: return sw(kPipeSwzR, kPipeSwzG, kPipeSwzB, kPipeSwz1);
    case GL_LUMINANCE: return sw(kPipeSwzR, kPipeSwzR, kPipeSwzR, kPipeSwz1);
    case GL_LUMINANCE_ALPHA: return sw(kPipeSwzR, kPipeSwzR, kPipeSwzR, kPipeSwzA);
    case GL_INTENSITY: return sw(kPipeSwzR, kPipeSwzR, kPipeSwzR, kPipeSwzR);
    case GL_ALPHA: return sw(kPipeSwz0, kPipeSwz0, kPipeSwz0, kPipeSwzA);
    case GL_RED: return sw(kPipeSwzR, kPipeSwz0, kPipeSwz0, kPipeSwz1);
    case GL_RG: return sw(kPipeSwzR, kPipeSwzG, kPipeSwz0, kPipeSwz1);
    default: return sw(kPipeSwzR, kPipeSwzG, kPipeSwzB, kPipeSwzA);
    }
}

// The same of a texture; rendered images store plain RGBA
uint32_t base_swizzle(const GlTexture& t, bool scalar) {
    using abi::kPipeSwzR, abi::kPipeSwzG, abi::kPipeSwzB, abi::kPipeSwzA, abi::kPipeSwz0, abi::kPipeSwz1;
    auto sw = [](uint32_t r, uint32_t gg, uint32_t b, uint32_t a) { return r | gg << 8 | b << 16 | a << 24; };
    if (hw_fixed(ctx())) return color_swizzle(GL_RGBA); // texels are stored expanded
    if (tex_stencil_view(t)) return sw(kPipeSwzR, kPipeSwz0, kPipeSwz0, kPipeSwz1);
    // Depth textures return depth (or the comparison result) as GL_DEPTH_TEXTURE_MODE selects (section 3.8.14)
    if (depth_base(t.base_fmt)) {
        // GLSL 1.30 shadow lookups return one float, the comparison result for every mode
        if (t.depth_mode == GL_ALPHA && !scalar) return sw(kPipeSwz0, kPipeSwz0, kPipeSwz0, kPipeSwzR);
        if (t.depth_mode == GL_RED) return sw(kPipeSwzR, kPipeSwz0, kPipeSwz0, kPipeSwz1);
        return t.depth_mode == GL_INTENSITY || t.depth_mode == GL_ALPHA ? sw(kPipeSwzR, kPipeSwzR, kPipeSwzR, kPipeSwzR)
                                            : sw(kPipeSwzR, kPipeSwzR, kPipeSwzR, kPipeSwz1);
    }
    return color_swizzle(t.base_fmt);
}

// GL_EXT_texture_swizzle selects among the components of the base format
uint32_t swizzle(const GlTexture& t, bool scalar) {
    const uint32_t b = base_swizzle(t, scalar);
    uint32_t r = 0u;
    for (uint32_t i = 0; i < 4; ++i) {
        const GLenum s = t.swizzle[i];
        r |= (s == GL_ZERO ? uint32_t{abi::kPipeSwz0} : s == GL_ONE ? uint32_t{abi::kPipeSwz1} : b >> (s - GL_RED) * 8u & 0xffu) << i * 8u;
    }
    return r;
}

// Pipe target of a texture object's typed copy
abi::PipeTexTarget pipe_target(GLenum target) {
    return target == GL_TEXTURE_1D ? abi::PipeTexTarget::k1D : target == GL_TEXTURE_3D ? abi::PipeTexTarget::k3D
         : target == GL_TEXTURE_CUBE_MAP ? abi::PipeTexTarget::kCube
         : target == GL_TEXTURE_CUBE_MAP_ARRAY ? abi::PipeTexTarget::kCubeArray
         : target == GL_TEXTURE_1D_ARRAY ? abi::PipeTexTarget::k1DArray
         : target == GL_TEXTURE_2D_ARRAY || target == GL_TEXTURE_2D_MULTISAMPLE_ARRAY ? abi::PipeTexTarget::k2DArray
         : target == GL_TEXTURE_RECTANGLE ? abi::PipeTexTarget::kRect : abi::PipeTexTarget::k2D;
}

// GL texture target a sampler type reads (GL 2.1 section 2.15.4), kTgtCount for targets GL does not offer
uint32_t sampler_tgt(gpu::shader::TexTarget t) {
    using T = gpu::shader::TexTarget;
    switch (t) {
    case T::k1D: case T::kShadow1D: return kTgt1D;
    case T::k2D: case T::kShadow2D: return kTgt2D;
    case T::k3D: return kTgt3D;
    case T::kCube: case T::kShadowCube: return kTgtCube;
    case T::kRect: case T::kShadowRect: return kTgtRect;
    case T::k1DArray: case T::kShadow1DArray: return kTgt1DArray;
    case T::k2DArray: case T::kShadow2DArray: return kTgt2DArray;
    case T::kCubeArray: case T::kShadowCubeArray: return kTgtCubeArray;
    case T::k2DMS: return kTgt2DMS;
    case T::k2DMSArray: return kTgt2DMSArray;
    default: return kTgtCount;
    }
}

uint32_t sampler_tgt(const sl::SamplerUnit& su) { return su.buffer ? uint32_t{kTgtBuffer} : sampler_tgt(su.target); }

GlTexture* sampler_tex(GlContext& g, uint32_t unit, uint32_t k) {
    return k < kTgtCount && unit < kMaxTexUnits ? find_tex(g, g.tex_units[unit].bound[k]) : nullptr;
}

// Texture standing in for an incomplete one, which reads (0, 0, 0, 1) through constant swizzles
uint32_t absent_tex(uint32_t k, bool shadow, gpu::shader::TexRet ret) {
    if (k >= kTgtCount) return abi::kPipeNone;
    using R = gpu::shader::TexRet;
    const uint32_t kind = shadow ? 1u : ret == R::kInt ? 2u : ret == R::kUint ? 3u : 0u;
    uint32_t& h = S()->absent[k][kind];
    if (h) return h;
    abi::DrmReq r{};
    r.flags = abi::kGemFlagTexture, r.x = abi::kTexUseSampled;
    constexpr abi::PipeFmt kFmts[4] = {abi::PipeFmt::kB8G8R8A8Unorm, abi::PipeFmt::kZ24UnormS8Uint, abi::PipeFmt::kR8G8B8A8Sint,
                                       abi::PipeFmt::kR8G8B8A8Uint};
    r.fmt = static_cast<uint32_t>(kFmts[kind]);
    r.width = r.height = r.levels = 1u, r.depth = k == kTgtCube || k == kTgtCubeArray ? kCubeFaces : 1u;
    r.target = static_cast<uint32_t>(pipe_target(tgt_enum(k)));
    if (tgt_ms(k)) r.pitch = sample_count(1u);
    h = gem_create(r);
    return h ? h : abi::kPipeNone;
}

// Object plus unit bias, clamped to GL_MAX_TEXTURE_LOD_BIAS (GL 2.1 equation 3.17)
float sampling_lod_bias(const GlContext& g, uint32_t unit, const GlSampling& sm) {
    const float bias = sm.lod_bias + (unit < kMaxTexUnits ? g.tex_units[unit].lod_bias : 0.0f);
    return bias < -kMaxTexLodBias ? -kMaxTexLodBias : bias > kMaxTexLodBias ? kMaxTexLodBias : bias;
}

// Two active samplers of different types must not refer to one texture image unit (GL 3.3 section 2.11.5)
bool units_clash(ProgObj& p) {
    if (p.clash >= 0) return p.clash;
    const auto& su = p.prg.samplers;
    auto read = [&](const sl::SamplerUnit& u) { // not so elements of a sampler array no lookup selects
        for (uint32_t s = 0; s < sl::kLinkStages; ++s)
            for (const gpu::shader::Sampler& m : p.prg.stage(s).samplers)
                if ((u.stages >> s & 1u) && m.unit == u.unit[s]) return true;
        return false;
    };
    p.clash = 0;
    for (uint32_t i = 1; i < su.size(); ++i)
        for (uint32_t k = 0; k < i; ++k)
            if (p.units[i] == p.units[k] && (su[i].target != su[k].target || su[i].buffer != su[k].buffer || su[i].ret != su[k].ret) && read(su[i]) && read(su[k])) p.clash = 1;
    return p.clash;
}

// Typed texture view and sampler of every sampler index the program uses.
void emit_textures(const ProgObj& p) {
    GlContext& g = ctx();
    for (uint32_t i = 0; i < p.prg.samplers.size(); ++i) {
        const sl::SamplerUnit& su = p.prg.samplers[i];
        const uint32_t unit = p.units[i];
        uint32_t k = sampler_tgt(su);
        if (unit == kPixImageUnit) continue;
        GlTexture* t = sampler_tex(g, unit, k);
        if (k == kTgtBuffer) {
            TexBufferView v;
            const uint32_t h = t && tex_buffer_view(*t, v) ? mirror(t->buffer) : 0u;
            for (uint32_t ls = 0; h && ls < sl::kLinkStages; ++ls) {
                if (!(su.stages & (1u << ls))) continue;
                const uint32_t at = su.unit[ls], s = bind_stage(p, ls);
                uint32_t w[8];
                hdr(w, GpuCmdOp::kPipeSetTexBuffer, 8);
                w[1] = pipe_stage(s), w[2] = at, w[3] = h, w[4] = static_cast<uint32_t>(v.fmt), w[5] = v.offset, w[6] = v.elements, w[7] = v.swizzle;
                emit(kKeyTex + s * kMaxUnits + at, w, 8);
            }
            if (h) continue;
            k = kTgt1D, t = nullptr;
        }
        if (t && !glsl_tex_complete(*t, unit_sampling(g, unit, *t))) t = nullptr;
        const GlSampling* sm = t ? &unit_sampling(g, unit, *t) : nullptr;
        // Level range [base_level, max_level] within the defined chain (GL 2.1 section 3.8.10); texel fetches
        // reach all of them with any filter
        const uint32_t base = t && t->base_level > 0 ? static_cast<uint32_t>(t->base_level) : 0u;
        uint32_t last = base;
        while (t && last + 1u < t->pipe_levels && static_cast<int32_t>(last) < t->max_level &&
               (t->pipe_defined >> (last + 1u) & 1u))
            ++last;
        using T = gpu::shader::TexTarget;
        const bool shadow = su.target == T::kShadow1D || su.target == T::kShadow2D || su.target == T::kShadowCube ||
                            su.target == T::kShadowRect || su.target == T::kShadow1DArray || su.target == T::kShadow2DArray;
        const uint32_t handle = t ? t->pipe_handle : absent_tex(k, shadow, su.ret);
        for (uint32_t ls = 0; ls < sl::kLinkStages; ++ls) {
            if (!(su.stages & (1u << ls))) continue;
            const uint32_t at = su.unit[ls], s = bind_stage(p, ls);
            uint32_t w[20];
            hdr(w, GpuCmdOp::kPipeSetTexture, 8);
            w[1] = pipe_stage(s), w[2] = at, w[3] = handle;
            w[4] = static_cast<uint32_t>(k == kTgt2DMS ? abi::PipeTexTarget::k2DMS : k == kTgt2DMSArray ? abi::PipeTexTarget::k2DMSArray : k < kTgtCount ? pipe_target(tgt_enum(k)) : abi::PipeTexTarget::k2D);
            w[5] = t ? swizzle(*t, su.scalar) : abi::kPipeSwz0 | abi::kPipeSwz0 << 8 | abi::kPipeSwz0 << 16 | abi::kPipeSwz1 << 24;
            const uint32_t first = t ? t->view_level : 0u;
            w[6] = first + base, w[7] = first + last;
            // Stored values of sRGB images without decoding (EXT_texture_sRGB_decode)
            const bool raw = t && sm->srgb_decode == GL_SKIP_DECODE_EXT && raw_fmt(t->pipe_fmt) != t->pipe_fmt;
            const bool stencil = t && tex_stencil_view(*t), view = raw || stencil || (t && t->shared);
            if (view) {
                hdr(w, GpuCmdOp::kPipeSetTexture, 11);
                w[8] = t->view_layer, w[9] = t->shared && t->target != GL_TEXTURE_3D ? tex_layer_count(*t) : 0u;
                w[10] = static_cast<uint32_t>(raw ? raw_fmt(t->pipe_fmt) : stencil ? abi::PipeFmt::kS8Uint : fmt_is_ds(t->pipe_fmt) ? abi::PipeFmt::kNone : t->pipe_fmt);
            }
            emit(kKeyTex + s * kMaxUnits + at, w, view ? 11u : 8u);
            hdr(w, GpuCmdOp::kPipeSetSampler, 18);
            if (!t) {
                const uint32_t edge = wrap(GL_CLAMP_TO_EDGE), nearest = static_cast<uint32_t>(abi::PipeFilter::kNearest);
                const uint32_t def[17] = {pipe_stage(s), at, edge, edge, edge, nearest, nearest,
                                          static_cast<uint32_t>(abi::PipeMipFilter::kNone), 0u, 0u, 0u, 1u,
                                          shadow ? 0u : abi::kPipeNone}; // GL_NEVER
                __builtin_memcpy(w + 1, def, sizeof(def));
                emit(kKeySamp + s * kMaxUnits + at, w, 18);
                continue;
            }
            w[1] = pipe_stage(s), w[2] = at, w[3] = wrap(sm->wrap_s), w[4] = wrap(sm->wrap_t), w[5] = wrap(sm->wrap_r);
            const GLenum mf = sm->min_filter;
            const bool min_lin = mf == GL_LINEAR || mf == GL_LINEAR_MIPMAP_NEAREST || mf == GL_LINEAR_MIPMAP_LINEAR;
            w[6] = static_cast<uint32_t>(min_lin ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest);
            w[7] = static_cast<uint32_t>(sm->mag_filter == GL_NEAREST ? abi::PipeFilter::kNearest : abi::PipeFilter::kLinear);
            abi::PipeMipFilter mp = abi::PipeMipFilter::kNone;
            if (mf == GL_NEAREST_MIPMAP_NEAREST || mf == GL_LINEAR_MIPMAP_NEAREST) mp = abi::PipeMipFilter::kNearest;
            else if (mf == GL_NEAREST_MIPMAP_LINEAR || mf == GL_LINEAR_MIPMAP_LINEAR) mp = abi::PipeMipFilter::kLinear;
            w[8] = static_cast<uint32_t>(mp);
            w[9] = fbits(sampling_lod_bias(g, unit, *sm));
            w[10] = fbits(sm->min_lod), w[11] = fbits(sm->max_lod), w[12] = static_cast<uint32_t>(sm->max_aniso);
            // GL compare functions share the PipeCompare order starting at GL_NEVER.
            w[13] = sm->compare_mode == GL_COMPARE_R_TO_TEXTURE && !stencil ? sm->compare_func - GL_NEVER : abi::kPipeNone;
            const bool border_float = fmt_is_float(t->pipe_fmt) || fmt_is_snorm(t->pipe_fmt);
            for (int c = 0; c < 4; ++c)
                w[14 + c] = stencil || fmt_is_int(t->pipe_fmt) ? sm->border_int[c] : fbits(border_float ? sm->border[c] : sat(sm->border[c]));
            for (uint32_t c = 0, z = color_swizzle(t->base_fmt); hw_fixed(g) && c < 4; ++c, z >>= 8) {
                const uint32_t i = z & 0xffu; // the border is expanded like the texels
                w[14 + c] = i == abi::kPipeSwz0 ? 0u : fbits(i == abi::kPipeSwz1 ? 1.0f : sat(sm->border[i - abi::kPipeSwzR]));
            }
            // Faces of cube maps filter by themselves without GL_TEXTURE_CUBE_MAP_SEAMLESS
            const bool faces = (k == kTgtCube || k == kTgtCubeArray) && (g.pipe_caps.features & abi::kPipeFeatCubeFaces) && !misc_cap_on<GL_TEXTURE_CUBE_MAP_SEAMLESS>();
            if (faces) hdr(w, GpuCmdOp::kPipeSetSampler, 19), w[18] = abi::kPipeSamplerCubeFaces;
            emit(kKeySamp + s * kMaxUnits + at, w, faces ? 19u : 18u);
        }
    }
}

// Word w of the constants of stage s
void store_word(ProgObj& p, uint32_t s, uint32_t at, uint32_t w) {
    if (at < p.cb[s].size() && p.cb[s][at] != w) p.cb[s][at] = w, ++p.cb_gen[s];
}

// What shaders ask about their samplers: LOD bias and range to apply texel offsets themselves, samples per texel
void update_sampler_words(ProgObj& p) {
    bool used = false;
    for (uint32_t slot : p.prg.sampler_lod) used |= slot != sl::kNoSlot;
    for (uint32_t slot : p.prg.tex_samples) used |= slot != sl::kNoSlot;
    if (!used) return;
    GlContext& g = ctx();
    for (uint32_t i = 0; i < p.prg.samplers.size(); ++i) {
        GlTexture* t = sampler_tex(g, p.units[i], sampler_tgt(p.prg.samplers[i]));
        if (!t || t->target == GL_TEXTURE_BUFFER) continue;
        const GlSampling& sm = unit_sampling(g, p.units[i], *t);
        const float v[3] = {sampling_lod_bias(g, p.units[i], sm), sm.min_lod, sm.max_lod};
        for (uint32_t s = 0; s < sl::kLinkStages; ++s) {
            if (p.prg.tex_samples[s] != sl::kNoSlot && (p.prg.samplers[i].stages >> s & 1u))
                store_word(p, s, p.prg.tex_samples[s] * 4u + p.prg.samplers[i].unit[s], t->samples);
            for (uint32_t c = 0; c < 3 && p.prg.sampler_lod[s] != sl::kNoSlot && (p.prg.samplers[i].stages >> s & 1u); ++c) {
                uint32_t& w = p.cb[s][(p.prg.sampler_lod[s] + p.prg.samplers[i].unit[s]) * 4u + c];
                if (w != fbits(v[c])) w = fbits(v[c]), ++p.cb_gen[s];
            }
        }
    }
}

// Buffer ranges of the uniform blocks; a block without a buffer reads zeros
void emit_block_buffers(const ProgObj& p) {
    const ProgObj& src = p.blk_src ? *p.blk_src : p;
    const GlContext& g = ctx();
    for (uint32_t i = 0; i < src.prg.blocks.size(); ++i) {
        const sl::UniformBlock& b = src.prg.blocks[i];
        const GlUboBinding& u = g.ubo.bind[src.block_bind[i]];
        const size_t room = ubo_range(u);
        const uint32_t h = room ? mirror(u.buf, u.off, room < b.size ? room : b.size) : 0u;
        for (uint32_t ls = 0; ls < sl::kLinkStages; ++ls) {
            const uint32_t at = b.cbuf[ls], s = bind_stage(src, ls);
            if (!at) continue;
            uint32_t w[6];
            hdr(w, GpuCmdOp::kPipeBindConstBuffer, 6);
            w[1] = pipe_stage(s), w[2] = at, w[3] = h ? h : abi::kPipeNone, w[4] = h ? static_cast<uint32_t>(u.off) : 0u;
            w[5] = !h ? 0u : static_cast<uint32_t>(room < b.size ? room : b.size);
            emit(kKeyUbo + s * gpu::pipe::kMaxCbufs + at, w, 6);
        }
    }
}

// Shader storage and atomic counter buffers, images, and the sizes of them shaders ask for
void emit_storage(ProgObj& p) {
    const ProgObj& src = p.blk_src ? *p.blk_src : p;
    const GlStorage& g = ctx().storage;
    GlslState* st = S();
    Vec<uint32_t> bufs, texs;
    auto buffer = [&](const sl::StorageBlock& b, const GlUboBinding& u) {
        const size_t room = ubo_range(u);
        const uint32_t h = room ? mirror(u.buf, u.off, room) : 0u;
        if (h && b.writes && !bufs.push(u.buf)) set_err(GL_OUT_OF_MEMORY);
        for (uint32_t ls = 0; ls < sl::kLinkStages; ++ls) {
            if (!(b.stages >> ls & 1u)) continue;
            const uint32_t s = bind_stage(src, ls), at = b.slot[ls];
            uint32_t w[6];
            hdr(w, GpuCmdOp::kPipeSetStorageBuffer, 6);
            w[1] = pipe_stage(s), w[2] = at, w[3] = h ? h : abi::kPipeNone, w[4] = h ? static_cast<uint32_t>(u.off) : 0u;
            w[5] = h ? static_cast<uint32_t>(room) : 0u;
            emit(kKeySbuf + s * gpu::pipe::kMaxStorageBufs + at, w, 6);
            if (p.prg.sbuf_size[ls] != sl::kNoSlot) store_word(p, ls, p.prg.sbuf_size[ls] * 4u + at, w[5]);
        }
    };
    for (uint32_t i = 0; i < src.prg.storage.size(); ++i) buffer(src.prg.storage[i], g.ssbo[src.storage_bind[i]]);
    for (const sl::StorageBlock& c : src.prg.counters) buffer(c, g.counter[c.binding]);
    for (uint32_t i = 0; i < src.prg.images.size(); ++i) {
        const sl::ImageUnit& im = src.prg.images[i];
        const GlImageUnit& u = g.image[src.image_unit[i]];
        ImageView v;
        bool ok = image_view(u, static_cast<GLenum>(src.prg.uniforms[im.uniform].type), v);
        const bool buf = ok && v.tex->target == GL_TEXTURE_BUFFER;
        if (buf) ok = (v.handle = mirror(v.tex->buffer)) != 0u;
        if (ok && im.writes && !(buf ? bufs.push(v.tex->buffer) : texs.push(u.tex))) set_err(GL_OUT_OF_MEMORY);
        for (uint32_t ls = 0; ls < sl::kLinkStages; ++ls) {
            if (!(im.stages >> ls & 1u)) continue;
            const uint32_t s = bind_stage(src, ls), at = im.unit[ls];
            uint32_t w[8];
            const uint32_t n = buf ? 7u : 8u;
            hdr(w, buf ? GpuCmdOp::kPipeSetStorageTexelBuffer : GpuCmdOp::kPipeSetImage, n);
            w[1] = pipe_stage(s), w[2] = at, w[3] = ok ? v.handle : abi::kPipeNone, w[4] = static_cast<uint32_t>(v.fmt);
            if (buf) w[5] = v.first, w[6] = v.layers;
            else w[5] = v.level, w[6] = v.first, w[7] = v.layers;
            emit(kKeyImage + s * gpu::pipe::kMaxImages + at, w, n);
            for (uint32_t c = 0; c < 4 && p.prg.image_size[ls] != sl::kNoSlot; ++c)
                store_word(p, ls, (p.prg.image_size[ls] + at) * 4u + c, ok || c == 3u ? v.size[c] : 0u);
        }
    }
    st->wr_bufs = static_cast<Vec<uint32_t>&&>(bufs), st->wr_texs = static_cast<Vec<uint32_t>&&>(texs);
}

// Textures of the image units before any of their commands
void refresh_images(const ProgObj& p) {
    const ProgObj& src = p.blk_src ? *p.blk_src : p;
    for (uint8_t i : src.image_unit) {
        const GLuint name = ctx().storage.image[i].tex;
        GlTexture* t = name ? find_tex(ctx(), name) : nullptr;
        if (!t || t->target == GL_TEXTURE_BUFFER) continue;
        if (t->pipe_stale) tex_pipe_refresh(*t);
        (void)glsl_tex_base_ready(*t);
        (void)glsl_tex_to_rgba(*t);
    }
}

// After a draw or dispatch whose shaders may have written memory
void mark_writes() {
    GlslState* st = S();
    for (uint32_t id : st->wr_bufs)
        if (Mirror* m = st->mirrors.find(id)) m->gpu = true, m->gen = ++st->buf_seq;
    for (uint32_t id : st->wr_texs)
        if (GlTexture* t = find_tex(ctx(), id)) t->gem_stale = true, ++t->gen, ctx().state_dirty = true;
}

void emit_constants(ProgObj& p) {
    GlslState* st = S();
    update_builtins(p);
    emit_block_buffers(p);
    update_sampler_words(p);
    emit_storage(p);
    for (uint32_t s = 0; s < sl::kLinkStages; ++s) {
        const uint32_t bs = bind_stage(p, s);
        if (p.cb[s].empty() || (st->cb_owner[bs] == &p && st->cb_owner_gen[bs] == p.cb_gen[s])) continue;
        const uint32_t bytes = static_cast<uint32_t>(p.cb[s].size() * 4u);
        if (bytes <= payload_room(bytes)) {
            const uint32_t a[3] = {pipe_stage(bs), 0, bytes};
            push_data(GpuCmdOp::kPipeSetConstants, a, 3, p.cb[s].data(), bytes);
        } else {
            if (p.cb_h_bytes[s] < bytes) {
                gem_close(p.cb_h[s]);
                p.cb_h[s] = gem_buffer(bytes), p.cb_h_bytes[s] = p.cb_h[s] ? bytes : 0u;
            }
            if (!p.cb_h[s]) continue;
            buf_write(p.cb_h[s], 0, p.cb[s].data(), bytes);
            uint32_t w[7];
            hdr(w, GpuCmdOp::kPipeBindConstBuffer, 6);
            w[1] = pipe_stage(bs), w[2] = 0, w[3] = p.cb_h[s], w[4] = 0, w[5] = bytes;
            push_words(w, 6);
        }
        st->cb_owner[bs] = &p, st->cb_owner_gen[bs] = p.cb_gen[s];
    }
}

// Binds every active attribute location rebased so vertex lo is element 0; false if unusable.
bool emit_vertices(const ProgObj& p, uint32_t lo, uint32_t hi, uint32_t extra) {
    GlContext& g = ctx();
    GlslState* st = S();
    const uint32_t nverts = hi - lo + 1u;
    // gl_VertexID counts from the start of the arrays, so programs reading it draw from vertex lo instead
    const uint32_t first = st->first_vertex = p.prg.flags & sl::kPrgVertexId ? lo : 0u;
    struct Bind {
        uint32_t loc, lo, n;
        Src s;
        bool array, direct;
        abi::PipeFmt fmt;
        float cur[4];
        int8_t group = -1; // >= 0: index of group leader for interleaved client-array copy
        uint32_t group_off = 0, group_bytes = 0;
        const uint8_t* group_base = nullptr;
    };
    Bind binds[kMaxAttribs];
    uint32_t nb = 0, stream_bytes = 0;
    bool usable = true;
    each_input(p.prg, [&](const AttrIn& in) {
        if (nb == kMaxAttribs) return;
        Bind& b = binds[nb++];
        b.loc = in.input;
        if (b.loc >= kMaxAttribs) return void(usable = false);
        b.array = attr_source(in, b.s, b.cur);
        if (!b.array) return;
        b.lo = b.s.divisor ? g.base_instance : lo, b.n = b.s.divisor ? (st->instances - 1u) / b.s.divisor + 1u : nverts;
        const uint64_t end = uint64_t{b.s.stride} * (uint64_t{b.lo} + b.n - 1u) + elem_bytes(b.s.size < 1 ? 1 : b.s.size, b.s.type);
        const GlBuffer* vb = b.s.vbo ? find_buf(g, b.s.vbo) : nullptr;
        if (b.s.size < 1 || b.s.words() > 4u || (b.s.vbo && (!vb || b.s.off + end > vb->size))) return void(usable = false);
        b.fmt = direct_fmt(b.s);
        b.direct = b.s.vbo && b.fmt != abi::PipeFmt::kNone && !(b.s.off & 3u) && !(b.s.stride & 3u) && b.s.stride <= kMaxVertexStride;
    });
    if (!usable) return false;
    // Coalesce interleaved client-side vertex arrays into one contiguous copy (better copy throughput and GPU L1 locality).
    if (!first) {
        for (uint32_t i = 0; i < nb; ++i) {
            Bind& bi = binds[i];
            if (!bi.array || bi.direct || bi.s.vbo || bi.fmt == abi::PipeFmt::kNone || bi.s.divisor || bi.group >= 0) continue;
            const uint32_t st_b = bi.s.stride;
            if (!st_b || (st_b & 3u) || st_b > kMaxVertexStride || !bi.n) continue;
            const uintptr_t p0 = reinterpret_cast<uintptr_t>(bi.s.cpu);
            uintptr_t lo_p = p0, hi_p = p0 + elem_bytes(bi.s.size, bi.s.type);
            uint32_t members[kMaxAttribs], nm = 1u, sum_e = elem_bytes(bi.s.size, bi.s.type);
            members[0] = i;
            for (uint32_t j = i + 1u; j < nb; ++j) {
                const Bind& bj = binds[j];
                if (!bj.array || bj.direct || bj.s.vbo || bj.fmt == abi::PipeFmt::kNone || bj.s.divisor || bj.group >= 0) continue;
                if (bj.s.stride != st_b || bj.lo != bi.lo || bj.n != bi.n) continue;
                const uintptr_t pj = reinterpret_cast<uintptr_t>(bj.s.cpu);
                const uint32_t ej = elem_bytes(bj.s.size, bj.s.type);
                const uintptr_t nlo = pj < lo_p ? pj : lo_p;
                const uintptr_t nhi = pj + ej > hi_p ? pj + ej : hi_p;
                if (nhi - nlo <= st_b && ((pj - nlo) & 3u) == 0u && ((lo_p - nlo) & 3u) == 0u) {
                    lo_p = nlo, hi_p = nhi, sum_e += ej;
                    members[nm++] = j;
                }
            }
            if (nm >= 2u && sum_e * 2u >= st_b) {
                const uint32_t span = static_cast<uint32_t>(hi_p - lo_p);
                const uint32_t gbytes = (bi.n - 1u) * st_b + span;
                bi.group_base = reinterpret_cast<const uint8_t*>(lo_p);
                bi.group_bytes = gbytes;
                for (uint32_t k = 0; k < nm; ++k) {
                    binds[members[k]].group = static_cast<int8_t>(i);
                    binds[members[k]].group_off = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(binds[members[k]].s.cpu) - lo_p);
                }
            }
        }
    }
    for (uint32_t i = 0; i < nb; ++i) {
        const Bind& b = binds[i];
        if (!b.array || b.direct) continue;
        if (b.group >= 0) {
            if (static_cast<uint32_t>(b.group) == i) stream_bytes += (b.group_bytes + 15u) & ~15u;
            continue;
        }
        const uint32_t elem = b.fmt != abi::PipeFmt::kNone ? elem_bytes(b.s.size, b.s.type) : b.s.words() * 4u;
        stream_bytes += ((b.n + (b.s.divisor ? 0u : first)) * elem + 15u) & ~15u;
    }
    if ((stream_bytes || extra) && !stream_reserve(stream_bytes + extra)) return false;
    uint32_t w[2 + 4 * kMaxAttribs];
    uint32_t na = 0;
    for (uint32_t i = 0; i < nb; ++i) {
        Bind& b = binds[i];
        uint32_t v[7];
        if (!b.array) {
            hdr(v, GpuCmdOp::kPipeSetAttribValue, 6);
            v[1] = b.loc;
            __builtin_memcpy(v + 2, b.cur, 16);
            emit(kKeyAttr + b.loc, v, 6);
            continue;
        }
        uint32_t handle, off, stride;
        abi::PipeFmt fmt = b.fmt;
        const uint32_t pad = b.s.divisor ? 0u : first;
        if (b.direct) {
            handle = mirror(b.s.vbo, b.s.off + size_t{b.lo} * b.s.stride, size_t{b.n - 1u} * b.s.stride + elem_bytes(b.s.size, b.s.type));
            off = b.s.off + (b.lo - pad) * b.s.stride, stride = b.s.stride;
            if (!handle) return false;
        } else if (b.group >= 0) {
            Bind& leader = binds[static_cast<uint32_t>(b.group)];
            if (static_cast<uint32_t>(b.group) == i) {
                leader.group_bytes = stream_put(leader.group_base + size_t{leader.lo} * leader.s.stride, leader.group_bytes);
            }
            handle = st->stream_h, off = leader.group_bytes + b.group_off, stride = b.s.stride;
        } else if (fmt != abi::PipeFmt::kNone) {
            const uint32_t elem = elem_bytes(b.s.size, b.s.type);
            glsl_buffer_sync(b.s.vbo);
            const uint8_t* src = b.s.cpu + size_t{b.lo} * b.s.stride;
            const uint32_t total = (b.n + pad) * elem;
            if (b.s.stride != elem || pad) {
                auto copy_strided = [&](uint8_t* dst) {
                    if (pad) __builtin_memset(dst, 0, size_t{pad} * elem), dst += size_t{pad} * elem;
                    const uint32_t st_b = b.s.stride;
                    if (elem == 12u) {
                        for (uint32_t vi = 0; vi < b.n; ++vi, src += st_b, dst += 12u) {
                            auto* d32 = reinterpret_cast<uint32_t*>(dst);
                            const auto* s32 = reinterpret_cast<const uint32_t*>(src);
                            d32[0] = s32[0], d32[1] = s32[1], d32[2] = s32[2];
                        }
                    } else if (elem == 8u) {
                        for (uint32_t vi = 0; vi < b.n; ++vi, src += st_b, dst += 8u) {
                            auto* d32 = reinterpret_cast<uint32_t*>(dst);
                            const auto* s32 = reinterpret_cast<const uint32_t*>(src);
                            d32[0] = s32[0], d32[1] = s32[1];
                        }
                    } else if (elem == 4u) {
                        for (uint32_t vi = 0; vi < b.n; ++vi, src += st_b, dst += 4u)
                            *reinterpret_cast<uint32_t*>(dst) = *reinterpret_cast<const uint32_t*>(src);
                    } else if (elem == 16u) {
                        for (uint32_t vi = 0; vi < b.n; ++vi, src += st_b, dst += 16u) {
                            auto* d32 = reinterpret_cast<uint32_t*>(dst);
                            const auto* s32 = reinterpret_cast<const uint32_t*>(src);
                            d32[0] = s32[0], d32[1] = s32[1], d32[2] = s32[2], d32[3] = s32[3];
                        }
                    } else {
                        for (uint32_t vi = 0; vi < b.n; ++vi, src += st_b, dst += elem)
                            __builtin_memcpy(dst, src, elem);
                    }
                };
                uint8_t* direct_dst = nullptr;
                if (stream_alloc_direct(total, off, direct_dst)) {
                    copy_strided(direct_dst);
                } else {
                    if (!st->scratch.resize(total)) return false;
                    copy_strided(st->scratch.data());
                    off = stream_put(st->scratch.data(), total);
                }
            } else {
                off = stream_put(src, total);
            }
            handle = st->stream_h, stride = elem;
        } else {
            const uint32_t n = b.s.words();
            if (!st->scratch.resize(size_t{b.n + pad} * n * 4u)) return false;
            __builtin_memset(st->scratch.data(), 0, size_t{pad} * n * 4u);
            glsl_buffer_sync(b.s.vbo);
            auto* out = reinterpret_cast<float*>(st->scratch.data()) + size_t{pad} * n;
            for (uint32_t vi = 0; vi < b.n; ++vi) read_elem(b.s, b.s.cpu + size_t{b.lo + vi} * b.s.stride, out + vi * n);
            handle = st->stream_h, off = stream_put(st->scratch.data(), (b.n + pad) * n * 4u), stride = n * 4u;
            fmt = b.s.integer || b.s.dbl ? uint_fmt(n) : float_fmt(n);
        }
        hdr(v, GpuCmdOp::kPipeSetVertexBuffer, 6);
        v[1] = b.loc, v[2] = handle, v[3] = off, v[4] = stride, v[5] = b.s.divisor;
        emit(kKeyVb + b.loc, v, 6);
        const uint32_t pa[4] = {b.loc, b.loc, static_cast<uint32_t>(fmt), 0};
        for (int c = 0; c < 4; ++c) w[2 + na * 4 + c] = pa[c];
        ++na;
    }
    hdr(w, GpuCmdOp::kPipeSetVertexAttribs, 2 + na * 4);
    w[1] = na;
    emit(key_of(GpuCmdOp::kPipeSetVertexAttribs), w, 2 + na * 4);
    return true;
}

void refresh_textures(const ProgObj& p) {
    GlContext& g = ctx();
    for (uint32_t i = 0; i < p.prg.samplers.size(); ++i)
        if (GlTexture* t = p.units[i] == kPixImageUnit ? nullptr : sampler_tex(g, p.units[i], sampler_tgt(p.prg.samplers[i]));
            t) {
            if (t->pipe_stale) tex_pipe_refresh(*t);
            if (t->base_level > 0) (void)glsl_tex_base_ready(*t); // may replace the storage of a render target
        }
}

// dFdy is written for top-down targets
uint32_t sample_mask_output(const gpu::shader::Module& m) {
    uint32_t o = 0;
    while (o < m.outputs.size() && m.outputs[o].sem != gpu::shader::Sem::kSampleMask) ++o;
    return o;
}

// gl_SampleMaskIn without multisample rasterization (OpenGL 4.6 section 15.2.2)
void one_sample_input(gpu::shader::Module& m) {
    namespace S = gpu::shader;
    uint32_t i = 0;
    while (i < m.inputs.size() && m.inputs[i].sem != S::Sem::kSampleMask) ++i;
    if (i == m.inputs.size()) return;
    const uint32_t t = m.temp(), one = m.imm_u(1, 1, 1, 1);
    Vec<S::Inst> code = static_cast<Vec<S::Inst>&&>(m.code);
    m.code = Vec<S::Inst>{};
    m.emit(S::Op::kAnd, S::rdst(t), S::isrc(i), S::msrc(one));
    for (S::Inst in : code) {
        for (S::Src& s : in.src)
            if (s.file == S::File::kInput && s.index == i) s.file = S::File::kTemp, s.index = t;
        m.code.push(in);
    }
}

bool reads_ddy(const gpu::shader::Module& m) {
    for (const gpu::shader::Inst& in : m.code)
        if (in.op == gpu::shader::Op::kDdy) return true;
    return false;
}

uint32_t ff_alpha_code(const GlContext& g);

// Fragment shader of program p for the current state: application programs get the alpha test and all programs
// the point sprite coordinates lowered into variants
uint32_t fs_variant_id(ProgObj& p) {
    const GlContext& g = ctx();
    const uint32_t af = p.user_fs && !(p.prg.int_outputs & 1u) ? ff_alpha_code(g) : 0u;
    const uint32_t coords = S()->points && misc_cap_on<GL_POINT_SPRITE>() ? g.coord_replace : 0u;
    const uint32_t faces = coords ? S()->points : 0u;
    // Fixed-point buffers clamp on their own; the alpha test tells both cases apart
    const uint32_t clamp = fragment_clamp(g) && (af || draw_unclamped(g));
    // With one colour qualified the other one still follows glShadeModel
    const uint32_t flat = g.shade_model == GL_FLAT && colors_qualified();
    if (p.fs_ddy < 0) p.fs_ddy = reads_ddy(p.prg.fs);
    const uint32_t up = p.fs_ddy && draw_up(g);
    if (p.fs_mask < 0) {
        p.fs_mask = sample_mask_output(p.prg.fs) < p.prg.fs.outputs.size();
        for (const gpu::shader::Io& in : p.prg.fs.inputs) p.fs_mask |= in.sem == gpu::shader::Sem::kSampleMask;
    }
    const uint32_t unmask = p.fs_mask && !(draw_samples(g) && g.multisample_en);
    if (!af && !coords && !clamp && !flat && !up && !unmask) return p.fs_id;
    // The reference value takes a component no uniform uses, else a vec4 after the fragment stage's uniforms
    const uint32_t at = p.prg.spare[1] != sl::kNoSlot ? p.prg.spare[1] : static_cast<uint32_t>(p.prg.defaults[1].size());
    if (af) {
        Vec<uint32_t>& cb = p.cb[1];
        if (cb.size() <= at && !cb.resize((at / 4u + 1u) * 4u)) return set_err(GL_OUT_OF_MEMORY), p.fs_id;
        const uint32_t ref = fbits(clamp ? sat(g.alpha_ref) : g.alpha_ref);
        if (cb[at] != ref) cb[at] = ref, ++p.cb_gen[1];
    }
    for (const FsVariant& v : p.fs_variants)
        if (v.af == af && v.coords == coords && v.faces == faces && v.clamp == clamp && v.flat == flat && v.up == up && v.unmask == unmask) return v.id ? v.id : p.fs_id;
    constexpr uint32_t kSame = ~0u;
    uint32_t id = create_edited_shader(p.prg.fs, kSame, [&](gpu::shader::Module& m) {
        const bool sprite = coords && lower_point_coords(m, coords, faces), alpha = af && lower_alpha_test(m, af, at, clamp);
        const bool sat_out = clamp && draw_unclamped(g) && lower_color_clamp(m, p.prg.int_outputs);
        for (gpu::shader::Io& in : m.inputs)
            if (flat && in.sem == gpu::shader::Sem::kColor && in.index < 2 && !p.prg.color_qualified[in.index])
                in.interp = gpu::shader::Interp::kFlat;
        for (gpu::shader::Inst& in : m.code)
            if (up && in.op == gpu::shader::Op::kDdy) in.src[0].neg = !in.src[0].neg;
        if (unmask) {
            namespace SH = gpu::shader;
            const uint32_t o = sample_mask_output(m), all = m.imm_u(~0u, ~0u, ~0u, ~0u);
            if (o < m.outputs.size()) wrap_output(m, o, m.temp(), [&] { m.emit(SH::Op::kMov, SH::odst(o, m.outputs[o].mask), SH::msrc(all)); });
            one_sample_input(m);
        }
        return sprite || alpha || sat_out || flat || up || unmask;
    });
    if (!id) return p.fs_id; // the next draw tries again
    if (id == kSame) id = 0;
    if (!p.fs_variants.push(FsVariant{af, coords, faces, clamp, flat, up, unmask, id})) {
        pipe_shader_destroy(id);
        return set_err(GL_OUT_OF_MEMORY), p.fs_id;
    }
    return id ? id : p.fs_id;
}

GLenum ff_tex_base(const GlContext& g, uint32_t unit, uint32_t k);
// Base formats of the textures of a fixed-function program's units
struct UnitBases {
    GLenum base[kFfPipeUnits] = {};
    explicit UnitBases(const ProgObj& p) {
        for (uint32_t i = 0; i < p.prg.samplers.size(); ++i)
            base[p.units[i]] = ff_tex_base(ctx(), p.units[i], sampler_tgt(p.prg.samplers[i]));
    }
};

void bind_shaders(ProgObj& p) {
    // Probes run the vertex shader alone
    const uint32_t last = vs_variant_id(p), s = p.prg.last(), n = S()->cap_pass == CapPass::kProbe ? 3u : p.te_id ? 6u : p.gs_id ? 4u : 3u;
    auto id = [&](uint32_t k) { return k == s ? last : stage_id(p, k); };
    uint32_t w[8];
    hdr(w, GpuCmdOp::kPipeBindShaders, n);
    w[1] = id(sl::kLinkVertex), w[2] = fs_variant_id(p), w[3] = id(sl::kLinkGeometry), w[4] = p.tc_id, w[5] = id(sl::kLinkEval);
    emit(key_of(GpuCmdOp::kPipeBindShaders), w, n);
    if (n < 6u) return;
    hdr(w, GpuCmdOp::kPipeSetTessellation, 8);
    w[1] = ctx().patch_vertices;
    __builtin_memcpy(w + 2, ctx().patch_levels, sizeof(ctx().patch_levels));
    emit(kKeyTess, w, 8);
}

void emit_program_state(ProgObj& p) {
    GlslState* st = S();
    flush_tris();
    const bool tex_prog = st->sg_tex_prog == &p, fixed = hw_fixed(ctx());
    if (!tex_prog || !sg_current(st->sg_tex, kSgTex)) refresh_textures(p);
    refresh_images(p);
    if (fixed) fixed_state(UnitBases(p).base, p.pvm);
    else bind_shaders(p);
    sg_emit(st->sg_frag, kSgFrag, true, [] { emit_fragment_ops(); });
    const uint32_t prim = st->points | (st->quads ? 4u : 0u) | (st->cap_pass == CapPass::kRecord || st->cap_pass == CapPass::kProbe ? 8u : 0u) | (coord_upper_left() ? 16u : 0u);
    sg_emit(st->sg_raster, kSgRaster, st->sg_prim == prim, [] { emit_raster(); });
    st->sg_prim = prim;
    if (!fixed) emit_views(p), emit_constants(p);
    for (uint32_t i = 0; ctx().persistent_maps && i < p.prg.samplers.size(); ++i) // emit_textures() may not run
        if (GlTexture* t = sampler_tgt(p.prg.samplers[i]) == kTgtBuffer ? sampler_tex(ctx(), p.units[i], kTgtBuffer) : nullptr) glsl_buffer_refresh(t->buffer);
    sg_emit(st->sg_tex, kSgTex, tex_prog, [&p] { emit_textures(p); });
    st->sg_tex_prog = &p;
}

// State and vertex bindings of a draw over vertices [lo, hi]; extra = streamed index bytes to reserve.
// pix kFfCpu: shaders also on fixed-function hardware, for the raster position
constexpr uint32_t kFfCpu = 3;
ProgObj* ff_resolve_program(uint32_t pix = 0, uint32_t pvm = 0);
ProgObj* arb_resolve_program();

ProgObj* mix_resolve_program(ProgObj& glsl);

ProgObj* active_prog() {
    GlslState* st = S();
    if (!st) return nullptr;
    if (glsl_active()) return mix_resolve_program(*st->cur);
    if (arb_active()) return arb_resolve_program();
    if (ff_pipe_active()) return ff_resolve_program();
    return nullptr;
}

} // namespace

namespace {

void raster_output(const gpu::shader::Io& io, const float v[4], RasterVertex& out) {
    using gpu::shader::Sem;
    if (io.sem == Sem::kPosition) {
        cpy4(out.clip, v);
    } else if (io.sem == Sem::kColor && io.index < 2) {
        cpy4(out.color[io.index], v), out.color_written[io.index] = true;
    } else if (io.sem == Sem::kTexCoord && io.index < kMaxTexCoords) {
        cpy4(out.tex[io.index], v), out.tex_written |= 1u << io.index;
    } else if (io.sem == Sem::kFog) {
        out.fog = v[0], out.fog_written = true;
    } else if (io.sem == Sem::kClipDist) {
        for (uint32_t c = 0; c < 4; ++c)
            if ((ctx().clip_plane_mask >> (io.index * 4u + c) & 1u) && v[c] < 0.0f) out.user_clipped = true;
    } else if (io.sem == Sem::kCullDist) {
        for (uint32_t c = 0; c < 4; ++c)
            if ((io.mask >> c & 1u) && !(v[c] >= 0.0f)) out.user_clipped = true;
    }
}

bool raster_vertex_gpu(ProgObj& p, const float pos[4], RasterVertex& out);

bool samples_in_vertex(const ProgObj& p) {
    if (!p.prg.vs.sbufs.empty() || !p.prg.vs.images.empty()) return true;
    for (const sl::SamplerUnit& su : p.prg.samplers)
        if (su.stages & 1u) return true;
    return false;
}

} // namespace

bool glsl_raster_vertex(const float pos[4], RasterVertex& out) {
    namespace ip = gpu::shader::interp;
    using gpu::shader::Io;
    using gpu::shader::Sem;
    GlslState* st = S();
    if (!st) return false;
    out.programmable = glsl_stage_owned(0) || arb_stage(0);
    ProgObj* p = glsl_active() || arb_active() ? active_prog() : ff_resolve_program(hw_fixed(ctx()) ? kFfCpu : 0u);
    if (!p || !p->exec || p->prg.vs.code.empty()) return false;
    if (samples_in_vertex(*p) && raster_vertex_gpu(*p, pos, out)) return true;
    if (!p->vs_cpu) {
        ip::Program* made = nullptr;
        if (!usr::Session::run([&] { made = ip::create(p->prg.vs); })) return set_err(GL_OUT_OF_MEMORY), false;
        if (!(p->vs_cpu = made)) return false;
    }
    ip::Machine m;
    if (!m.bind(p->vs_cpu)) return set_err(GL_OUT_OF_MEMORY), false;
    update_builtins(*p);
    m.set_cbuf(0, reinterpret_cast<const uint8_t*>(p->cb[0].data()), p->cb[0].size() * 4u);
    const ProgObj& blk = p->blk_src ? *p->blk_src : *p;
    for (uint32_t i = 0; i < blk.prg.blocks.size(); ++i) {
        const GlUboBinding& u = ctx().ubo.bind[blk.block_bind[i]];
        const size_t n = ubo_range(u);
        if (!n || !blk.prg.blocks[i].cbuf[0]) continue;
        glsl_buffer_sync(u.buf);
        m.set_cbuf(blk.prg.blocks[i].cbuf[0], find_buf(ctx(), u.buf)->ptr + u.off, n);
    }
    const ip::Info& info = ip::info(p->vs_cpu);
    for (uint32_t i = 0; i < info.inputs; ++i) {
        const Io& io = ip::input(p->vs_cpu, i);
        float v[4] = {0.0f, 0.0f, 0.0f, 1.0f};
        if (io.sem == Sem::kGeneric && io.index == 0) {
            cpy4(v, pos);
        } else if (io.sem == Sem::kGeneric) {
            Src s;
            attr_source(input_at(p->prg, io.index), s, v, false);
        }
        ip::Reg* r = m.in(i);
        for (uint32_t c = 0; c < 4; ++c) r->v[c][0] = bits_at(v + c);
    }
    if ((m.run(1u, false) & 1u) == 0u) {
        out.user_clipped = true;
        return true;
    }
    for (uint32_t o = 0; o < info.outputs; ++o) {
        float v[4];
        for (uint32_t c = 0; c < 4; ++c) v[c] = __builtin_bit_cast(float, m.out(o)->v[c][0]);
        raster_output(ip::output(p->vs_cpu, o), v, out);
    }
    return true;
}

namespace {

// Edge flags matter for outlines of independent triangles, quads and polygons (GL 2.1 section 3.5.4)
bool edge_flags_used(GLenum mode) {
    const GlContext& g = ctx();
    return (mode == GL_TRIANGLES || mode == GL_QUADS || mode == GL_POLYGON) &&
           (g.poly_mode_front != GL_FILL || g.poly_mode_back != GL_FILL);
}

// Streams n flags (null: all boundary edges) or none if every flag is set; stream space reserved by the caller
void emit_edge_flags(const uint8_t* flags, uint32_t n) {
    GlslState* st = S();
    uint32_t w[4];
    hdr(w, GpuCmdOp::kPipeSetEdgeFlags, 4);
    w[1] = abi::kPipeNone, w[2] = 0, w[3] = 1;
    bool all = true;
    for (uint32_t i = 0; flags && i < n && all; ++i) all = flags[i] != 0;
    if (!all) w[1] = st->stream_h, w[2] = stream_put(flags, n);
    emit(key_of(GpuCmdOp::kPipeSetEdgeFlags), w, 4);
}

uint32_t edge_bytes(uint32_t n) { return (n + 15u) & ~15u; }

// Edge flags of vertices [lo, hi] from GL_EDGE_FLAG_ARRAY or the current flag
bool emit_array_edge_flags(GLenum mode, uint32_t lo, uint32_t hi) {
    GlContext& g = ctx();
    GlslState* st = S();
    const uint32_t n = hi - lo + 1u;
    if (!edge_flags_used(mode) || (!g.va_edge_en && g.edge_flag)) return emit_edge_flags(nullptr, 0), true;
    if (!st->scratch.resize(n)) return false;
    uint8_t* out = st->scratch.data();
    Src s;
    const bool arr = g.va_edge_en && make_src(g.va_edge_ptr, g.va_edge_vbo, 1, GL_UNSIGNED_BYTE, false, g.va_edge_stride, s);
    const GlBuffer* vb = arr && s.vbo ? find_buf(g, s.vbo) : nullptr;
    if (vb) glsl_buffer_sync(s.vbo);
    for (uint32_t i = 0; i < n; ++i) {
        const size_t at = size_t{s.stride} * (lo + i);
        out[i] = !arr ? (g.edge_flag ? 1u : 0u) : (vb && s.off + at >= vb->size) ? 1u : s.cpu[at] != 0;
    }
    emit_edge_flags(out, n);
    return true;
}

// Faces of a primitive drawn as points; a culled face counts like the other one
GLenum gs_mode(gpu::shader::GsPrim p) {
    using P = gpu::shader::GsPrim;
    return p == P::kPoints ? GL_POINTS : p == P::kLines ? GL_LINES : p == P::kLinesAdj ? GL_LINES_ADJACENCY
         : p == P::kTriangles ? GL_TRIANGLES : GL_TRIANGLES_ADJACENCY;
}

uint32_t point_faces(GLenum mode) {
    const GlContext& g = ctx();
    mode = glsl_draw_class(mode);
    if (mode == GL_POINTS) return 3u;
    if (mode != GL_TRIANGLES) return 0u;
    const bool f = g.poly_mode_front == GL_POINT, b = g.poly_mode_back == GL_POINT;
    if (f == b) return f ? 3u : 0u;
    if (g.cull_en && g.cull_face != GL_FRONT_AND_BACK) return (g.cull_face == GL_BACK ? f : b) ? 3u : 0u;
    return f ? 1u : 2u;
}

bool prepare(GLenum mode, uint32_t lo, uint32_t hi, uint32_t extra) {
    glsl_imm_flush();
    if (S()) S()->points = point_faces(mode), S()->quads = mode == GL_QUADS || mode == GL_QUAD_STRIP;
    ProgObj* p = active_prog();
    if (!p) return false;
    emit_program_state(*p);
    const uint32_t eb = edge_flags_used(mode) ? edge_bytes(hi + 1u) : 0u;
    return emit_vertices(*p, lo, hi, extra + eb) && emit_array_edge_flags(mode, lo - S()->first_vertex, hi);
}

// gl_PrimitiveID of the fragment shader counts polygons rather than their triangles
bool numbers_prims() { return glsl_active() && (S()->cur->prg.flags & sl::kPrgPrimitiveId); }

bool native_prim(GLenum mode, abi::PipePrim& prim) {
    switch (mode) {
    case GL_POINTS: prim = abi::PipePrim::kPoints; return true;
    case GL_LINES: prim = abi::PipePrim::kLines; return true;
    case GL_LINE_LOOP: prim = abi::PipePrim::kLineLoop; return true;
    case GL_LINE_STRIP: prim = abi::PipePrim::kLineStrip; return true;
    case GL_TRIANGLES: prim = abi::PipePrim::kTriangles; return true;
    case GL_TRIANGLE_STRIP: prim = abi::PipePrim::kTriangleStrip; return true;
    case GL_TRIANGLE_FAN: prim = abi::PipePrim::kTriangleFan; return true;
    case GL_LINES_ADJACENCY: prim = abi::PipePrim::kLinesAdj; return true;
    case GL_LINE_STRIP_ADJACENCY: prim = abi::PipePrim::kLineStripAdj; return true;
    case GL_TRIANGLES_ADJACENCY: prim = abi::PipePrim::kTrianglesAdj; return true;
    case GL_TRIANGLE_STRIP_ADJACENCY: prim = abi::PipePrim::kTriangleStripAdj; return true;
    case GL_PATCHES: prim = abi::PipePrim::kPatches; return true;
    default: break;
    }
    if (S()->cap_pass == CapPass::kRecord) return prim = abi::PipePrim::kTriangles, false;
    // Outlines in line and point polygon modes need the whole polygon (GL 2.1 section 3.5.4)
    const GlContext& g = ctx();
    if (g.poly_mode_front != GL_FILL || g.poly_mode_back != GL_FILL || numbers_prims()) {
        prim = mode == GL_QUADS ? abi::PipePrim::kQuads : mode == GL_QUAD_STRIP ? abi::PipePrim::kQuadStrip
                                                                                : abi::PipePrim::kPolygon;
        return true;
    }
    prim = abi::PipePrim::kTriangles;
    return false;
}

// Triangle list of quads, quad strips and polygons keeping GL's provoking vertex last.
bool to_triangles(GLenum mode, const uint32_t* in, uint32_t n, Vec<uint32_t>& out) {
    out.clear();
    auto tri = [&](uint32_t a, uint32_t b, uint32_t c) { return out.push(in[a]) && out.push(in[b]) && out.push(in[c]); };
    bool ok = true;
    // The provoking vertex is the last of each triangle of a quad, vertex 0 of a polygon
    const bool first = ctx().provoking == GL_FIRST_VERTEX_CONVENTION;
    if (mode == GL_QUADS) {
        for (uint32_t i = 0; i + 3 < n; i += 4)
            ok &= tri(i, i + 1, i + 3) && tri(i + 1, i + 2, i + 3);
    } else if (mode == GL_QUAD_STRIP) {
        for (uint32_t i = 0; i + 3 < n; i += 2)
            ok &= tri(i, i + 1, i + 3) && tri(i + 2, i, i + 3);
    } else {
        for (uint32_t i = 1; i + 1 < n; ++i) ok &= first ? tri(0, i, i + 1) : tri(i, i + 1, 0);
    }
    return ok;
}

uint32_t prim_count(abi::PipePrim prim, uint32_t n) {
    using P = abi::PipePrim;
    switch (prim) {
    case P::kPoints: return n;
    case P::kLines: return n / 2u;
    case P::kLineLoop: return n < 2u ? 0u : n;
    case P::kLineStrip: return n ? n - 1u : 0u;
    case P::kTriangles: return n / 3u;
    case P::kQuads: return n / 4u * 2u;
    case P::kQuadStrip: return n < 4u ? 0u : (n / 2u - 1u) * 2u;
    case P::kLinesAdj: return n / 4u;
    case P::kLineStripAdj: return n < 4u ? 0u : n - 3u;
    case P::kTrianglesAdj: return n / 6u;
    case P::kTriangleStripAdj: return n < 6u ? 0u : n / 2u - 2u;
    case P::kPatches: return n / ctx().patch_vertices;
    default: return n < 3u ? 0u : n - 2u;
    }
}

void push_stream_out(const sl::Program& prg, const uint32_t* bufs, uint32_t nb, bool append) {
    const uint32_t nd = static_cast<uint32_t>(prg.capture_decls.size());
    Vec<uint32_t> w;
    if (!w.resize(3u + nb * 4u + nd * 3u)) return set_err(GL_OUT_OF_MEMORY);
    hdr(w.data(), GpuCmdOp::kPipeSetStreamOut, static_cast<uint32_t>(w.size()));
    uint32_t at[sl::kMaxCaptureBuffers] = {}, n = 0; // the pipe gets the buffers in use
    for (uint32_t i = 0; i < sl::kMaxCaptureBuffers; ++i)
        if (prg.capture_stride[i]) at[i] = n++;
    w[1] = nb | (append ? abi::kPipeStreamAppend : 0u), w[2] = nd;
    __builtin_memcpy(w.data() + 3, bufs, nb * 16u);
    uint32_t* d = w.data() + 3u + nb * 4u;
    for (const sl::CaptureDecl& c : prg.capture_decls) {
        *d++ = static_cast<uint32_t>(c.sem) | uint32_t{c.index} << 8;
        *d++ = c.first | uint32_t{c.count} << 8 | at[c.buffer] << 16 | uint32_t{c.stream} << 24;
        *d++ = c.offset;
    }
    push_words(w.data(), static_cast<uint32_t>(w.size()));
    const GlXfb& x = ctx().xfb;
    GlslState* st = S();
    for (uint32_t i = 0; i < sl::kMaxCaptureBuffers; ++i)
        if (Mirror* m = prg.capture_stride[i] ? st->mirrors.find(x.bind[i].buf) : nullptr) m->gpu = true, m->gen = ++st->buf_seq;
}

// Draws of prims_unknown(): the device counts the primitives and goes on recording after the last vertex
bool record_begin_counted() {
    GlXfb& x = ctx().xfb;
    const sl::Program& prg = S()->cur->prg;
    const uint32_t used = glsl_capture_buffers();
    const bool append = x.started && x.appends == x.object + 1u;
    // Appends within the ranges of the first draw; after recording for another object in new ones behind what it has
    for (uint32_t s = 0; s < kMaxStreams && x.recording() && !append; ++s) x.range_at[s] = x.started ? xfb_verts(x, x.object, s) : 0u;
    prim_queries(true);
    if (!x.recording()) return false;
    uint32_t full = 0, open = 0; // streams
    for (uint32_t i = 0; i < sl::kMaxCaptureBuffers; ++i) {
        if (!(used >> i & 1u)) continue;
        const uint32_t s = glsl_capture_stream(i);
        const uint64_t done = x.range_at[s];
        (done && (done + 1u) * prg.capture_stride[i] > xfb_room(x.bind[i]) ? full : open) |= 1u << s;
    }
    if (!(open & ~full)) return false;
    uint32_t bufs[abi::kPipeMaxStreamBuffers * 4], nb = 0;
    for (uint32_t i = 0; i < sl::kMaxCaptureBuffers; ++i) {
        if (!(used >> i & 1u)) continue;
        const uint32_t h = mirror(x.bind[i].buf, x.bind[i].off, xfb_room(x.bind[i]));
        if (!h) return set_err(GL_OUT_OF_MEMORY), false;
        const uint32_t s = glsl_capture_stream(i), room = static_cast<uint32_t>(xfb_room(x.bind[i]));
        const uint32_t skip = full >> s & 1u ? room : static_cast<uint32_t>(x.range_at[s] * prg.capture_stride[i]); // no room for a full stream
        const uint32_t b[4] = {h, static_cast<uint32_t>(x.bind[i].off) + (skip & ~3u), (room & ~3u) - (skip & ~3u), prg.capture_stride[i]};
        __builtin_memcpy(bufs + nb++ * 4u, b, sizeof(b));
    }
    push_stream_out(prg, bufs, nb, append);
    x.started = true, x.appends = x.object + 1u;
    return true;
}

// Counts the primitives of the next draw and sends the buffer ranges transform feedback records them to. True when record_end() has to follow the draw.
bool record_begin(abi::PipePrim prim, uint32_t n) {
    GlContext& g = ctx();
    GlslState* st = S();
    GlXfb& x = g.xfb;
    if (st->cap_pass == CapPass::kDraw || st->cap_pass == CapPass::kProbe) return false;
    if (prims_unknown()) return record_begin_counted();
    const uint64_t np = uint64_t{st->prims ? st->prims : prim_count(prim, n)} * st->instances;
    x.generated += np;
    if (!x.recording() || !np) return false;
    const sl::Program& prg = st->cur->prg;
    const uint32_t vpp = x.mode == GL_POINTS ? 1u : x.mode == GL_LINES ? 2u : 3u, used = glsl_capture_buffers();
    uint64_t room = ~uint64_t{0}; // vertices every buffer holds
    for (uint32_t i = 0; i < sl::kMaxCaptureBuffers; ++i) {
        if (!(used >> i & 1u)) continue;
        const uint64_t v = xfb_room(x.bind[i]) / prg.capture_stride[i];
        room = v < room ? v : room;
    }
    uint64_t wr = room > x.verts ? (room - x.verts) / vpp : 0u;
    wr = wr < np ? wr : np, x.lost += np - wr;
    if (!wr) return false;
    uint32_t bufs[abi::kPipeMaxStreamBuffers * 4], *d = bufs;
    for (uint32_t i = 0; i < sl::kMaxCaptureBuffers; ++i) {
        if (!(used >> i & 1u)) continue;
        const uint32_t stride = prg.capture_stride[i], h = mirror(x.bind[i].buf, x.bind[i].off, xfb_room(x.bind[i]));
        if (!h) return set_err(GL_OUT_OF_MEMORY), false;
        *d++ = h, *d++ = static_cast<uint32_t>(x.bind[i].off + x.verts * stride);
        *d++ = static_cast<uint32_t>(wr * vpp * stride), *d++ = stride;
    }
    push_stream_out(prg, bufs, static_cast<uint32_t>(d - bufs) / 4u, false);
    x.verts += wr * vpp, x.written += wr, x.appends = 0u;
    return true;
}

void record_end(bool recorded) {
    if (prims_unknown() && S()->cap_pass != CapPass::kProbe) prim_queries(false);
    if (!recorded) return;
    uint32_t w[3];
    hdr(w, GpuCmdOp::kPipeSetStreamOut, 3);
    w[1] = w[2] = 0;
    push_words(w, 3);
}

// Recorded quads and polygons that are outlined, drawn as points or numbered
bool record_split(GLenum mode) {
    const GlContext& g = ctx();
    return g.xfb.recording() && mode >= GL_QUADS && mode <= GL_POLYGON && S()->cap_pass == CapPass::kBoth &&
           (g.poly_mode_front != GL_FILL || g.poly_mode_back != GL_FILL || numbers_prims());
}

template <typename F> void record_passes(F draw) {
    GlslState* st = S();
    st->cap_pass = CapPass::kRecord;
    query_pause(true); // the draw counts once
    draw();
    query_pause(false);
    st->cap_pass = CapPass::kDraw;
    draw();
    st->cap_pass = CapPass::kBoth;
}

void draw_vertices(abi::PipePrim prim, uint32_t first, uint32_t n) {
    if (!prim_count(prim, n)) return;
    const bool rec = record_begin(prim, n);
    uint32_t w[6];
    hdr(w, GpuCmdOp::kPipeDraw, 6);
    w[1] = static_cast<uint32_t>(prim), w[2] = first, w[3] = n, w[4] = S()->instances, w[5] = 0;
    push_draw(w, 6);
    mark_writes();
    record_end(rec);
}

// Indexed draw of count indices with values in [lo, hi], so the driver knows which vertices are read.
void draw_indexed(abi::PipePrim prim, uint32_t count, int32_t base_vertex, uint32_t lo, uint32_t hi) {
    if (!S()->prims && !prim_count(prim, count)) return;
    const bool rec = record_begin(prim, count);
    uint32_t w[9];
    hdr(w, GpuCmdOp::kPipeDrawIndexed, 9);
    w[1] = static_cast<uint32_t>(prim), w[2] = 0, w[3] = count, w[4] = static_cast<uint32_t>(base_vertex) + S()->first_vertex;
    w[5] = S()->instances, w[6] = 0, w[7] = lo, w[8] = hi;
    push_draw(w, 9);
    mark_writes();
    record_end(rec);
}

void draw_indexed_stream(abi::PipePrim prim, const void* idx, uint32_t count, uint32_t bytes, int32_t base_vertex,
                         uint32_t lo, uint32_t hi, RestartCut cut = {}) {
    GlslState* st = S();
    const uint32_t off = stream_put(idx, count * bytes); // reserved by the caller
    uint32_t w[6];
    hdr(w, GpuCmdOp::kPipeSetIndexBuffer, 6);
    w[1] = st->stream_h, w[2] = off, w[3] = bytes, w[4] = cut.on, w[5] = cut.on ? cut.index : 0u;
    emit(key_of(GpuCmdOp::kPipeSetIndexBuffer), w, 6);
    draw_indexed(prim, count, base_vertex, lo, hi);
}

// Triangle indices of a non-native primitive over in[0..n) (sequence 0..n-1 when in is null) in st->idx.
// Appends the independent primitives of n vertices to out, in the vertex order of transform feedback (GL 3.0 section 2.15)
bool append_list(GLenum mode, const uint32_t* in, uint32_t n, Vec<uint32_t>& out, abi::PipePrim& prim) {
    const bool first = ctx().provoking == GL_FIRST_VERTEX_CONVENTION;
    bool ok = true;
    auto put = [&](uint32_t i) { ok = ok && out.push(in[i]); };
    switch (mode) {
    case GL_POINTS:
        prim = abi::PipePrim::kPoints;
        for (uint32_t i = 0; i < n; ++i) put(i);
        return ok;
    case GL_LINES:
    case GL_LINE_STRIP:
    case GL_LINE_LOOP:
        prim = abi::PipePrim::kLines;
        for (uint32_t i = 0; i + 1 < n; i += mode == GL_LINES ? 2 : 1) put(i), put(i + 1);
        if (mode == GL_LINE_LOOP && n > 1) put(n - 1), put(0);
        return ok;
    case GL_PATCHES: // without the vertices of an incomplete one
        prim = abi::PipePrim::kPatches;
        for (uint32_t i = 0; i < n - n % ctx().patch_vertices; ++i) put(i);
        return ok;
    case GL_LINES_ADJACENCY:
    case GL_LINE_STRIP_ADJACENCY:
        prim = abi::PipePrim::kLines;
        for (uint32_t i = 0; i + 3 < n; i += mode == GL_LINES_ADJACENCY ? 4 : 1) put(i + 1), put(i + 2);
        return ok;
    case GL_TRIANGLES_ADJACENCY:
        prim = abi::PipePrim::kTriangles;
        for (uint32_t i = 0; i + 5 < n; i += 6) put(i), put(i + 2), put(i + 4);
        return ok;
    case GL_TRIANGLE_STRIP_ADJACENCY: // the strip of the even vertices
        prim = abi::PipePrim::kTriangles;
        for (uint32_t i = 0; i + 5 < n; i += 2) {
            const uint32_t odd = i & 2u;
            if (first) put(i), put(i + (odd ? 4u : 2u)), put(i + (odd ? 2u : 4u));
            else put(i + (odd ? 2u : 0u)), put(i + (odd ? 0u : 2u)), put(i + 4);
        }
        return ok;
    default: prim = abi::PipePrim::kTriangles; break;
    }
    if (mode == GL_TRIANGLES) {
        for (uint32_t i = 0; i < n / 3 * 3; ++i) put(i);
    } else if (mode == GL_TRIANGLE_STRIP) {
        for (uint32_t i = 0; i + 2 < n; ++i) {
            const bool odd = i & 1;
            if (first) put(i), put(i + 1 + odd), put(i + 2 - odd);
            else put(i + odd), put(i + 1 - odd), put(i + 2);
        }
    } else if (mode == GL_TRIANGLE_FAN) {
        for (uint32_t i = 1; i + 1 < n; ++i) {
            if (first) put(i), put(i + 1), put(0);
            else put(0), put(i), put(i + 1);
        }
    } else {
        Vec<uint32_t> t;
        return to_triangles(mode, in, n, t) && out.append(t.data(), t.size());
    }
    return ok;
}

bool build_tris(GLenum mode, const uint32_t* in, uint32_t n) {
    GlslState* st = S();
    Vec<uint32_t> seq;
    if (!in) {
        if (!seq.resize(n)) return false;
        for (uint32_t i = 0; i < n; ++i) seq[i] = i;
        in = seq.data();
    }
    return to_triangles(mode, in, n, st->idx);
}

uint32_t idx_bytes() { return static_cast<uint32_t>(S()->idx.size() * 4u) + 16u; }

// Draws vertices [0, n) of the bound (rebased) arrays; non-native modes use st->idx from build_tris.
void draw_range(GLenum mode, uint32_t n) {
    GlslState* st = S();
    abi::PipePrim prim;
    if (native_prim(mode, prim)) {
        draw_vertices(prim, st->first_vertex, n);
    } else if (!st->idx.empty()) {
        draw_indexed_stream(abi::PipePrim::kTriangles, st->idx.data(), static_cast<uint32_t>(st->idx.size()), 4, 0, 0,
                            n - 1u);
    }
}

AttrIn imm_input(uint32_t loc) {
    const GlslState* st = S();
    const ProgObj* p = (st && glsl_active()) ? st->cur : (st ? st->ff_cur : nullptr);
    if (st && glsl_active() && st->ff_cur && st->ff_cur->mix_src == st->cur) p = st->ff_cur;
    return p ? input_at(p->prg, loc) : AttrIn{loc, loc, false, false};
}


// --- Window-space images (glDrawPixels, glCopyPixels, glBitmap) -----------------------------------

constexpr char kPixVs[] = "attribute vec4 pos;\nattribute vec2 tc;\n"
                          "void main() { gl_Position = pos; gl_TexCoord[0] = vec4(tc, 0.0, 1.0); }\n";
// Texel channels: colour as is; depth as 24 bits in r:g:b; stencil index in r; bitmap bit in a.
// Programs by PixDraw, then depth from a float image
enum : uint32_t { kPixDepthFloat = 4, kPixPrograms };
constexpr const char* kPixFs[kPixPrograms] = {
    "uniform sampler2D img;\nvoid main() { gl_FragColor = texture2D(img, gl_TexCoord[0].xy); }\n",
    "uniform sampler2D img;\nuniform vec4 col;\n"
    "void main() {\n"
    "  vec3 t = floor(texture2D(img, gl_TexCoord[0].xy).rgb * 255.0 + 0.5);\n"
    "  gl_FragDepth = (t.r * 65536.0 + t.g * 256.0 + t.b) / 16777215.0;\n"
    "  gl_FragColor = col;\n"
    "}\n",
    "uniform sampler2D img;\nuniform float bit;\n"
    "void main() {\n"
    "  float s = floor(texture2D(img, gl_TexCoord[0].xy).r * 255.0 + 0.5);\n"
    "  if (bit > 0.0 && mod(floor(s / bit), 2.0) < 0.5) discard;\n"
    "  gl_FragColor = vec4(0.0);\n"
    "}\n",
    "uniform sampler2D img;\nuniform vec4 col;\n"
    "void main() {\n"
    "  if (texture2D(img, gl_TexCoord[0].xy).a < 0.5) discard;\n"
    "  gl_FragColor = col;\n"
    "}\n",
    "uniform sampler2D img;\nuniform vec4 col;\n"
    "void main() {\n"
    "  gl_FragDepth = texture2D(img, gl_TexCoord[0].xy).r;\n"
    "  gl_FragColor = col;\n"
    "}\n",
};

// Pipe shaders of a built program; destroys p on failure, which is one of memory
ProgObj* finish_program(ProgObj* p) {
    flush_tris();
    p->vs_id = create_vertex_shader(p->prg.vs, true);
    p->fs_id = create_pipe_shader(p->prg.fs);
    if (!p->vs_id || !p->fs_id) {
        release_link(*p);
        gpu::destroy(p);
        return set_err(GL_OUT_OF_MEMORY), nullptr;
    }
    p->linked = p->exec = true;
    ++p->cb_gen[0], ++p->cb_gen[1];
    return p;
}

// Program that fill() builds in a heap session, so fill() does not have to check allocations. Null if it returns false
// and without memory, which is an error of GL.
template <class Fill> ProgObj* make_program(Fill fill, bool pipe_shaders = true) {
    ProgObj* p = nullptr;
    const bool fits = usr::Session::run([&] {
        p = gpu::make<ProgObj>();
        if (!fill(*p)) gpu::destroy(p), p = nullptr;
    });
    if (!fits) return set_err(GL_OUT_OF_MEMORY), nullptr;
    return p && pipe_shaders ? finish_program(p) : p;
}

ProgObj* pix_program(uint32_t k) {
    GlslState* st = S();
    if (st->pix[k]) return st->pix[k];
    return st->pix[k] = make_program([&](ProgObj& p) { // after a failure the next use tries again
        sl::Shader vs, fs;
        const sl::AttribBinding binds[2] = {{"pos", 0}, {"tc", 1}};
        sl::compile(gpu::shader::Stage::kVertex, kPixVs, cstr_len(kPixVs), st->opt, vs);
        sl::compile(gpu::shader::Stage::kFragment, kPixFs[k], cstr_len(kPixFs[k]), st->opt, fs);
        if (!built(vs) || !built(fs)) return false;
        sl::link(vs, fs, binds, 2, p.prg);
        if (!built(p.prg)) return false;
        for (uint32_t s = 0; s < 2; ++s) p.cb[s].append(p.prg.defaults[s].data(), p.prg.defaults[s].size());
        return p.units.resize(p.prg.samplers.size());
    });
}

void pix_uniform(ProgObj& p, const char* name, const float* v, uint32_t n) {
    for (const sl::Uniform& u : p.prg.uniforms) {
        const char* un = p.prg.str(u.name);
        size_t i = 0;
        while (un[i] && un[i] == name[i]) ++i;
        if (un[i] || name[i]) continue;
        for (uint32_t c = 0; c < n; ++c) store_uniform(p, u, c, fbits(v[c]));
        return;
    }
}

uint32_t pix_image_slot(const ProgObj& p) {
    for (uint32_t i = 0; i < p.units.size(); ++i)
        if (p.units[i] == kPixImageUnit) return i;
    return 0;
}

// Draws [x0, x1) x [y0, y1) in GL window coordinates at depth z with the bound image texture.
void pix_rect(ProgObj& p, uint32_t tex, float x0, float y0, float x1, float y1, float z) {
    GlContext& g = ctx();
    GlslState* st = S();
    const float fw = static_cast<float>(active_fb_width(g)), fh = static_cast<float>(active_fb_height(g));
    uint32_t w[24];
    hdr(w, GpuCmdOp::kPipeBindShaders, 3);
    w[1] = p.vs_id, w[2] = fs_variant_id(p);
    emit(key_of(GpuCmdOp::kPipeBindShaders), w, 3);
    hdr(w, GpuCmdOp::kPipeSetViewport, 7);
    const bool up = draw_up(g);
    w[1] = fbits(0.0f), w[2] = fbits(up ? 0.0f : fh), w[3] = fbits(fw), w[4] = fbits(up ? fh : -fh), w[5] = fbits(0.0f), w[6] = fbits(1.0f);
    emit(key_of(GpuCmdOp::kPipeSetViewport), w, 7);
    hdr(w, GpuCmdOp::kPipeSetRaster, 12);
    w[1] = coord_upper_left() != up ? 0u : abi::kPipeRsFragCoordLowerLeft, w[2] = static_cast<uint32_t>(abi::PipeCull::kNone);
    w[3] = w[4] = static_cast<uint32_t>(abi::PipePolyMode::kFill);
    w[5] = w[6] = w[7] = fbits(0.0f), w[8] = w[9] = fbits(1.0f), w[10] = 0;
    w[11] = coord_row(ctx(), coord_upper_left());
    emit(key_of(GpuCmdOp::kPipeSetRaster), w, 12);
    emit_constants(p);
    // Fixed-function pixel programs sample the image next to the enabled texture units
    const uint32_t slot = pix_image_slot(p);
    if (p.units.size() > 1u) emit_textures(p);
    hdr(w, GpuCmdOp::kPipeSetTexture, 8);
    w[1] = 1, w[2] = slot, w[3] = tex, w[4] = static_cast<uint32_t>(abi::PipeTexTarget::k2D);
    w[5] = abi::kPipeSwzR | abi::kPipeSwzG << 8 | abi::kPipeSwzB << 16 | static_cast<uint32_t>(abi::kPipeSwzA) << 24;
    w[6] = w[7] = 0;
    emit(kKeyTex + kMaxUnits + slot, w, 8);
    hdr(w, GpuCmdOp::kPipeSetSampler, 18);
    w[1] = 1, w[2] = slot;
    w[3] = w[4] = w[5] = static_cast<uint32_t>(abi::PipeWrap::kClampToEdge);
    w[6] = w[7] = static_cast<uint32_t>(abi::PipeFilter::kNearest);
    w[8] = static_cast<uint32_t>(abi::PipeMipFilter::kNone);
    w[9] = w[10] = fbits(0.0f), w[11] = fbits(1000.0f), w[12] = 1, w[13] = abi::kPipeNone;
    for (int c = 0; c < 4; ++c) w[14 + c] = 0;
    emit(kKeySamp + kMaxUnits + slot, w, 18);
    const float cx0 = 2.0f * x0 / fw - 1.0f, cx1 = 2.0f * x1 / fw - 1.0f;
    const float cy0 = 2.0f * y0 / fh - 1.0f, cy1 = 2.0f * y1 / fh - 1.0f, cz = 2.0f * z - 1.0f;
    const float v[24] = {cx0, cy0, cz, 1.0f, 0.0f, 0.0f, cx1, cy0, cz, 1.0f, 1.0f, 0.0f,
                         cx0, cy1, cz, 1.0f, 0.0f, 1.0f, cx1, cy1, cz, 1.0f, 1.0f, 1.0f};
    if (!stream_reserve(sizeof(v))) return;
    const uint32_t off = stream_put(v, sizeof(v));
    uint32_t na = 0, a[2 + 8];
    for (const sl::Attribute& at : p.prg.attribs) {
        const char* an = p.prg.str(at.name);
        const bool pos = an[0] == 'p';
        uint32_t vb[6];
        hdr(vb, GpuCmdOp::kPipeSetVertexBuffer, 6);
        vb[1] = at.location, vb[2] = st->stream_h, vb[3] = off + (pos ? 0u : 16u), vb[4] = 24, vb[5] = 0;
        emit(kKeyVb + at.location, vb, 6);
        const uint32_t fmt = static_cast<uint32_t>(pos ? abi::PipeFmt::kR32G32B32A32Float : abi::PipeFmt::kR32G32Float);
        a[2 + na * 4] = at.location, a[3 + na * 4] = at.location, a[4 + na * 4] = fmt, a[5 + na * 4] = 0;
        if (++na == 2) break;
    }
    hdr(a, GpuCmdOp::kPipeSetVertexAttribs, 2 + na * 4);
    a[1] = na;
    emit(key_of(GpuCmdOp::kPipeSetVertexAttribs), a, 2 + na * 4);
    hdr(w, GpuCmdOp::kPipeDraw, 6);
    w[1] = static_cast<uint32_t>(abi::PipePrim::kTriangleStrip), w[2] = 0, w[3] = 4, w[4] = 1, w[5] = 0;
    push_words(w, 6);
}

void pix_no_color() {
    uint32_t w[10];
    hdr(w, GpuCmdOp::kPipeSetBlend, 10);
    w[1] = 0, w[2] = 0, w[3] = w[4] = w[6] = w[7] = static_cast<uint32_t>(abi::PipeBlendFactor::kOne);
    w[5] = w[8] = static_cast<uint32_t>(abi::PipeBlendEq::kAdd), w[9] = 0;
    emit(key_of(GpuCmdOp::kPipeSetBlend), w, 10);
}

} // namespace

// Depth values of GL_DEPTH_STENCIL images: written as they are, only the depth mask applies
void pix_depth_state() {
    pix_no_color();
    uint32_t w[17] = {};
    hdr(w, GpuCmdOp::kPipeSetDepthStencil, 17);
    w[1] = abi::kPipeDsDepthTest | (ctx().depth_write ? abi::kPipeDsDepthWrite : 0u);
    w[2] = static_cast<uint32_t>(abi::PipeCompare::kAlways);
    emit(key_of(GpuCmdOp::kPipeSetDepthStencil), w, 17);
}

// Stencil index writes (section 4.3.1): tests are bypassed, the writemask applies; one pass clears the
// rectangle, then one pass per bit sets it where the index has that bit.
void pix_stencil_state(uint32_t ref, uint32_t writemask) {
    GlContext& g = ctx();
    uint32_t w[17];
    pix_no_color();
    hdr(w, GpuCmdOp::kPipeSetDepthStencil, 17);
    w[1] = abi::kPipeDsStencil, w[2] = static_cast<uint32_t>(abi::PipeCompare::kAlways);
    for (int f = 0; f < 2; ++f) {
        uint32_t* s = w + 3 + f * 7;
        s[0] = static_cast<uint32_t>(abi::PipeCompare::kAlways);
        s[1] = s[2] = s[3] = static_cast<uint32_t>(abi::PipeStencilOp::kReplace);
        s[4] = ref, s[5] = 0xff, s[6] = writemask & g.stencil_writemask;
    }
    emit(key_of(GpuCmdOp::kPipeSetDepthStencil), w, 17);
}

// --- Internal interface (gl_int.h) ---------------------------------------------------------------

uint32_t glsl_fmt_caps(abi::PipeFmt f, uint32_t implied) {
    const GlslState* st = ctx().glsl;
    const uint32_t i = static_cast<uint32_t>(f);
    return st && i < st->fmt_caps.size() ? st->fmt_caps[i] : implied;
}

bool fmt_can(abi::PipeFmt f, uint32_t caps) {
    const bool draws = !gpu::pipe::fmt_info(f).compressed && f != abi::PipeFmt::kR9G9B9E5Float;
    if (fmt_is_int(f) && (caps & (abi::kFmtCapBlend | abi::kFmtCapFilter))) return false; // by the rules of GL
    const uint32_t implied = abi::kFmtCapFilter | (draws ? abi::kFmtCapRender | abi::kFmtCapMultisample : 0u) |
                             (draws && !fmt_is_ds(f) ? uint32_t{abi::kFmtCapBlend} : 0u);
    return (glsl_fmt_caps(f, implied) & caps) == caps;
}

bool glsl_init() {
    GlContext& g = ctx();
    if (g.glsl) return true;
    flush_cs();
    constexpr uint32_t kCapsOff = 128u;
    abi::DrmReq r{};
    r.op = static_cast<uint32_t>(abi::DrmOp::kPipeCaps);
    r.cs_shm_id = static_cast<uint32_t>(g.shm_id);
    r.cs_shm_off = kCapsOff;
    r.flags = abi::kPipeCapsFixed;
    abi::DrmResp resp{};
    if (!drm_call(r, &resp)) return false;
    abi::PipeCaps caps{};
    auto* cw = reinterpret_cast<uint32_t*>(&caps);
    for (size_t i = 0; i < sizeof(caps) / 4u; ++i)
        cw[i] = abi::rd_le32(reinterpret_cast<const uint8_t*>(g.shm_buf) + kCapsOff + i * 4u);
    if (caps.size < sizeof(caps) || caps.level < static_cast<uint32_t>(abi::PipeLevel::kFixed)) return false;
    GlslState* st = gpu::make<GlslState>();
    if (!st) return false;
    g.pipe_caps = caps;
    r = {};
    r.op = static_cast<uint32_t>(abi::DrmOp::kFormatCaps);
    r.cs_shm_id = static_cast<uint32_t>(g.shm_id);
    r.cs_shm_off = kCapsOff;
    r.cs_bytes = static_cast<uint32_t>(g.shm_bytes - kCapsOff);
    if (drm_call(r, &resp) && resp.size >= 4u) {
        const auto* fc = reinterpret_cast<const uint8_t*>(g.shm_buf) + kCapsOff;
        const uint32_t n = abi::rd_le32(fc), k = (resp.size - 4u) / 4u < n ? (resp.size - 4u) / 4u : n;
        if (st->fmt_caps.resize(k))
            for (uint32_t i = 0; i < k; ++i) st->fmt_caps[i] = abi::rd_le32(fc + 4u + i * 4u);
    }
    auto lim = [](uint32_t cap, uint32_t max) { return cap && cap < max ? cap : max; };
    sl::Options& o = st->opt;
    o.max_uniform_vec4s = lim(caps.max_cbuf_vec4s, 4096) - 1u; // one is kept for the alpha test reference
    if (caps.features & abi::kPipeFeatInteger) o.max_uniform_vec4s -= kMaxClipPlanes; // see vs_variant_id
    o.max_lights = 8, o.max_clip_planes = kMaxClipPlanes, o.max_texture_units = kMaxFfUnits, o.max_texture_coords = kMaxTexCoords;
    o.max_vertex_attribs = lim(caps.max_attribs, kMaxAttribs);
    o.max_varying_vec4s = lim(caps.max_varyings, sl::kMaxVaryingVec4s);
    o.max_texture_image_units = lim(caps.max_fs_units, kMaxStageTexUnits);
    o.max_vertex_texture_units = caps.features & abi::kPipeFeatVsTexture ? lim(caps.max_vs_units, kMaxStageTexUnits) : 0u;
    // Every combined unit is a context texture unit (glActiveTexture, sampler uniforms)
    o.max_combined_texture_units = lim(o.max_texture_image_units + o.max_vertex_texture_units, kMaxTexUnits);
    if (caps.features & abi::kPipeFeatInteger) o.max_version = 130, o.texture_lod = true;
    o.compat = !g.core;
    o.instancing = caps.features & abi::kPipeFeatInstancing;
    o.tex_offsets = caps.features & abi::kPipeFeatTexOffset;
    g.glsl = st;
    o.texture_gather = gather_ok();
    if (tex_buffer_ok()) o.max_version = 140;
    if (o.max_version == 140 && (caps.features & abi::kPipeFeatGeometry)) {
        o.max_version = 150;
        o.max_geometry_vertices = caps.max_gs_vertices, o.max_geometry_components = caps.max_gs_vec4s * 4u;
        o.max_geometry_texture_units = o.max_vertex_texture_units;
        o.max_combined_texture_units = lim(o.max_combined_texture_units + o.max_geometry_texture_units, kMaxTexUnits);
    }
    // With the extensions OpenGL 3.3 adds to 3.2
    if (o.max_version == 150 && max_dual_source(g) && rgb10_a2ui_ok() && caps.timer_bits) o.max_version = 330;
    if (o.max_version == 330 && etc2_ok()) o.max_es = 300; // ETC2 is the other part of GL_ARB_ES3_compatibility
    o.texture_array = max_tex_layers() != 0u, o.cube_array = cube_array_ok();
    o.texture_ms = tex_ms_ok();
    o.sample_shading = sample_shading_ok();
    o.max_cull_distances = cull_distance_ok() ? kMaxClipPlanes : 0u;
    o.max_viewports = viewports_ok() ? kMaxViewports : 0u, o.vertex_layer = vertex_layer_ok();
    o.max_draw_buffers = max_draw_buffers(g), o.max_dual_source_draw_buffers = max_dual_source(g);
    o.max_uniform_bindings = kMaxUboBindings, o.separate = true;
    o.draw_parameters = (caps.features & abi::kPipeFeatInstancing) && tex_buffer_ok();
    o.max_xfb_buffers = xfb_ok() ? sl::kMaxCaptureBuffers : 0u, o.max_xfb_components = max_cap_comps();
    o.max_geometry_invocations = gpu::shader::kMaxGsInvocations, o.max_vertex_streams = gpu::shader::kMaxVertexStreams;
    // Its gathers, interpolation functions and gl_SampleMaskIn come with these
    o.gpu_shader5 = o.max_version >= 150 && caps.max_vertex_streams >= o.max_vertex_streams && caps.max_gather_comps >= 4u && o.sample_shading && xfb_ok();
    o.max_samples = max_samples(g);
    tess_limits(o), storage_limits(o);
    o.group_vote = caps.features2 & abi::kPipeFeat2GroupVote;
    o.fp64 = o.max_version >= 150 && (caps.features2 & abi::kPipeFeat2Doubles);
    o.vertex_attrib_64bit = o.fp64, o.double_fma = caps.features2 & abi::kPipeFeat2DoubleFma;
    o.shader_precision = caps.features2 & abi::kPipeFeat2ShaderPrecision; // as has(kPrecision) advertises it in gl_ext.cc
    o.es_derivatives = false; // GL_OES_standard_derivatives is no extension of the desktop context
    o.derivative_control = o.max_version >= 130 && (caps.features2 & abi::kPipeFeat2FineDerivatives);
    o.uniform_blocks = true, o.max_block_size = lim(caps.max_cbuf_vec4s, 4096) * 16u;
    auto grp = [st](uint32_t key, uint32_t n, uint32_t bit) {
        for (uint32_t i = 0; i < n; ++i) st->key_grp[key + i] = static_cast<uint8_t>(1u + sg_index(bit));
    };
    constexpr GpuCmdOp kRaster[] = {GpuCmdOp::kPipeSetViewport, GpuCmdOp::kPipeSetRaster, GpuCmdOp::kPipeSetStipple};
    constexpr GpuCmdOp kFrag[] = {GpuCmdOp::kPipeSetTargets, GpuCmdOp::kPipeSetScissor, GpuCmdOp::kPipeSetLogicOp,
                                  GpuCmdOp::kPipeSetBlend, GpuCmdOp::kPipeSetBlendColor, GpuCmdOp::kPipeSetDepthStencil,
                                  GpuCmdOp::kPipeSetSamples};
    for (GpuCmdOp op : kRaster) grp(key_of(op), 1, kSgRaster);
    for (GpuCmdOp op : kFrag) grp(key_of(op), 1, kSgFrag);
    grp(kKeyBlend1, kMaxDrawBuffers - 1u, kSgFrag);
    grp(kKeyTex, sl::kLinkStages * kMaxUnits, kSgTex), grp(kKeySamp, sl::kLinkStages * kMaxUnits, kSgTex); // not those of compute
    state_changed(kSgAll);
    if (!hw_fixed(g)) arb_init(caps);
    g.version = device_version();
    if (g.version >= 40u) o.max_version = g.version * 10u;
    return true;
}

// On a failed allocation, give the application back the entire quota.
bool glsl_trim_spares() {
    GlslState* st = S();
    if (!st || st->trying_spare || !st->spare_count) return false;
    st->no_spares = true;
    st->mirrors.each([](uint32_t, Mirror& m) { release_spares(m); });
    return true;
}

void glsl_shutdown() {
    GlContext& g = ctx();
    GlslState* st = g.glsl;
    if (!st) return;
    arb_shutdown();
    for (size_t i = 0; i < st->ff_cache.size(); ++i) {
        if (ProgObj* p = st->ff_cache[i].prog) {
            release_link(*p);
            gpu::destroy(p);
        }
    }
    st->ff_cache.clear();
    st->ff_cur = nullptr;
    for (size_t i = 0; i < st->objs.size(); ++i) {
        if (st->objs[i].kind == kObjProgram) free_program(static_cast<GLuint>(i + 1u));
    }
    for (size_t i = 0; i < st->ff_cache.size(); ++i) {
        if (ProgObj* p = st->ff_cache[i].prog) {
            release_link(*p);
            gpu::destroy(p);
        }
    }
    st->ff_cache.clear();
    st->ff_cur = nullptr;
    for (size_t i = 0; i < st->objs.size(); ++i) {
        if (st->objs[i].kind == kObjShader) free_shader(static_cast<GLuint>(i + 1u));
    }
    st->mirrors.each([](uint32_t, Mirror& m) { release_mirror(m), m.parts.release(); });
    st->mirrors.release();
    if (st->stream_shm_id) shm_buf_unmap(st->stream_shm_id);
    gem_close(st->stream_h), gem_close(st->probe_h);
    for (auto& tgt : st->absent)
        for (const uint32_t h : tgt) gem_close(h);
    for (size_t i = 0; i < g.textures.count; ++i) glsl_tex_delete(g.textures[i]);
    for (GlTexture& t : g.def_tex) glsl_tex_delete(t);
    gpu::destroy(st);
    g.glsl = nullptr;
}

void glsl_arb_forget(const ArbProg& ap) {
    GlslState* st = S();
    if (!st) return;
    for (size_t i = 0; i < st->arb_cache.size();) {
        ArbEntry& e = st->arb_cache[i];
        if (e.vp != &ap && e.fp != &ap) {
            ++i;
            continue;
        }
        if (st->ff_cur == e.prog) st->ff_cur = nullptr;
        release_link(*e.prog);
        gpu::destroy(e.prog);
        e = st->arb_cache.back();
        st->arb_cache.pop();
    }
    for (size_t i = 0; i < st->mix_cache.size();) {
        MixEntry& e = st->mix_cache[i];
        if (e.arb != &ap) {
            ++i;
            continue;
        }
        ProgObj* mp = e.prog;
        e = st->mix_cache.back();
        st->mix_cache.pop();
        if (st->ff_cur == mp) st->ff_cur = nullptr;
        release_link(*mp);
        gpu::destroy(mp);
    }
}

bool glsl_stage_owned(uint32_t stage) {
    const GlslState* st = S();
    return glsl_active() && (stage ? st->cur->own_fs : st->cur->own_vs);
}

const sl::Options& glsl_options() { return S()->opt; }

uint32_t* glsl_storage_bind(GLuint name, uint32_t block) { return &program(name)->storage_bind[block]; }

void glsl_dispatch(const uint32_t* groups, size_t indirect) {
    GlslState* st = S();
    const Obj* o = st->cur_name ? nullptr : obj(pipeline_compute());
    ProgObj* p = st->cur_name ? st->cur : o && o->kind == kObjProgram ? o->p : nullptr;
    if (!p || !p->exec || !p->cs_id || units_clash(*p)) return set_err(GL_INVALID_OPERATION);
    glsl_imm_flush(), flush_tris();
    if (groups && (!groups[0] || !groups[1] || !groups[2])) return;
    const uint32_t ind = groups ? 0u : mirror(ctx().storage.dispatch_bound);
    if (!groups && !ind) return set_err(GL_OUT_OF_MEMORY);
    refresh_textures(*p), refresh_images(*p);
    uint32_t w[4];
    hdr(w, GpuCmdOp::kPipeBindCompute, 2);
    w[1] = p->cs_id;
    emit(key_of(GpuCmdOp::kPipeBindCompute), w, 2);
    emit_constants(*p);
    emit_textures(*p);
    hdr(w, groups ? GpuCmdOp::kPipeDispatch : GpuCmdOp::kPipeDispatchIndirect, groups ? 4u : 3u);
    for (uint32_t i = 0; i < 3 && groups; ++i) w[1 + i] = groups[i];
    if (!groups) w[1] = ind, w[2] = static_cast<uint32_t>(indirect);
    push_words(w, groups ? 4u : 3u);
    mark_writes();
    st->wr_bufs.clear(), st->wr_texs.clear();
}

const char* spirv_extension_name(uint32_t i) {
    if (!spirv_ok()) return nullptr;
    gpu::shader::SpirvOptions o;
    sl::spirv_options(gpu::shader::Stage::kVertex, S()->opt, o);
    return gpu::shader::spirv_extension(o, i);
}

uint32_t glsl_max_version() { return S() ? S()->opt.max_version : 0u; }
// GL primitive class the last vertex stage of a draw of mode outputs: GL_POINTS, GL_LINES or GL_TRIANGLES;
// kNoDrawClass when the geometry or tessellation shaders take other primitives
GLenum glsl_draw_class(GLenum mode) {
    using P = gpu::shader::GsPrim;
    const ProgObj* p = tess_active() ? S()->cur : nullptr;
    if ((mode == GL_PATCHES) != (p != nullptr) || (p && !p->te_id)) return kNoDrawClass;
    const gpu::shader::Module* te = p ? &p->prg.te : nullptr;
    const GLenum in = te ? (te->point_mode ? GL_POINTS : te->domain == gpu::shader::Domain::kIsolines ? GL_LINES : GL_TRIANGLES) : mode == GL_POINTS ? GL_POINTS
                    : (mode <= GL_LINE_STRIP || mode == GL_LINES_ADJACENCY || mode == GL_LINE_STRIP_ADJACENCY) ? GL_LINES : GL_TRIANGLES;
    if (!gs_active()) return in;
    const gpu::shader::Module& gs = S()->cur->prg.gs;
    const bool adj = mode >= GL_LINES_ADJACENCY && mode <= GL_TRIANGLE_STRIP_ADJACENCY;
    const P want = in == GL_POINTS ? P::kPoints : in == GL_LINES ? (adj ? P::kLinesAdj : P::kLines) : adj ? P::kTrianglesAdj : P::kTriangles;
    if (gs.gs_in != want || (mode >= GL_QUADS && mode <= GL_POLYGON)) return kNoDrawClass;
    return gs.gs_out == P::kPoints ? GL_POINTS : gs.gs_out == P::kLines ? GL_LINES : GL_TRIANGLES;
}

bool gather_ok() { return ctx().glsl && integer_ok() && ctx().pipe_caps.max_gather_comps; }

GLint glsl_texel_offset_limit(GLenum pname) {
    return pname == GL_MIN_PROGRAM_TEXEL_OFFSET ? S()->opt.min_texel_offset : S()->opt.max_texel_offset;
}

namespace {

// Values of the uniforms, units and block bindings of the joined programs
void join_sync(ProgObj& p) {
    uint32_t unit = 0, blk = 0, sto = 0, img = 0;
    for (uint32_t s = 0; s < sl::kLinkStages; ++s) {
        const ProgObj* q = p.join_src[s];
        if (!q) continue;
        if (p.join_gen[s] != q->cb_gen[s]) {
            for (size_t i = 0; i < p.cb[s].size() && i < q->cb[s].size(); ++i) p.cb[s][i] = q->cb[s][i];
            p.join_gen[s] = q->cb_gen[s], ++p.cb_gen[s], p.sg_stale = kSgAll;
        }
        bool seen = false;
        for (uint32_t k = 0; k < s; ++k) seen |= p.join_src[k] == q;
        if (seen) continue;
        for (uint32_t i = 0; i < q->units.size(); ++i, ++unit)
            if (p.units[unit] != q->units[i]) p.units[unit] = q->units[i], p.clash = -1;
        for (uint32_t i = 0; i < q->block_bind.size(); ++i, ++blk) p.block_bind[blk] = q->block_bind[i];
        for (uint32_t i = 0; i < q->storage_bind.size(); ++i, ++sto) p.storage_bind[sto] = q->storage_bind[i];
        for (uint32_t i = 0; i < q->image_unit.size(); ++i, ++img) p.image_unit[img] = q->image_unit[i];
    }
}

ProgObj* join_build(ProgObj* const (&src)[sl::kLinkStages]) {
    ProgObj* p = gpu::make<ProgObj>();
    if (!p) return nullptr;
    const sl::Program* in[sl::kLinkStages] = {};
    bool ok = true;
    for (uint32_t s = 0; s < sl::kLinkStages; ++s) {
        if (!(p->join_src[s] = src[s])) continue;
        in[s] = &src[s]->prg;
        ok = ok && p->cb[s].append(src[s]->cb[s].data(), src[s]->cb[s].size());
    }
    ok = ok && sl::join(in, p->prg) && p->units.resize(p->prg.samplers.size()) && p->block_bind.resize(p->prg.blocks.size()) &&
         p->storage_bind.resize(p->prg.storage.size()) && p->image_unit.resize(p->prg.images.size());
    for (uint32_t i = 0; ok && i < p->prg.uniforms.size(); ++i) ok = !p->prg.uniforms[i].builtin || add_builtin(*p, i);
    ok = ok && create_stages(*p);
    if (!ok) {
        release_link(*p);
        gpu::destroy(p);
        return nullptr;
    }
    p->clash = -1, p->linked = p->exec = p->user_fs = true;
    p->own_vs = src[0]->own_vs, p->own_fs = src[1]->own_fs;
    return p;
}

// Program the bound pipeline object draws with; null for fixed function
ProgObj* pipeline_program(const GLuint (&name)[sl::kLinkStages], const char*& bad) {
    GlslState* st = S();
    ProgObj* src[sl::kLinkStages] = {};
    bad = nullptr;
    for (uint32_t s = 0; s < sl::kLinkStages; ++s)
        if (name[s] && (glsl_stages(name[s]) >> s & 1u)) src[s] = obj(name[s])->p;
    bool any = false;
    for (const ProgObj* p : src) any |= p != nullptr;
    if (!any) return nullptr;
    uint32_t units = 0;
    for (uint32_t s = 0; s < sl::kLinkStages; ++s) {
        const ProgObj* p = src[s];
        if (!p) continue;
        bool seen = false;
        for (uint32_t k = 0; k < s; ++k) seen |= src[k] == p;
        if (!seen) units += static_cast<uint32_t>(p->units.size());
        if (!p->prg.separable) bad = "error: a program of the pipeline is not separable";
        const uint32_t own = glsl_stages(name[s]);
        for (uint32_t k = 0; k < sl::kLinkStages; ++k)
            if ((own >> k & 1u) && src[k] != p) bad = "error: a program is not active for all of its stages";
        for (uint32_t k = 0, left = 0; k < sl::kLinkStages; ++k) { // in the order of the pipeline
            const ProgObj* q = src[sl::kPipeOrder[k]];
            if (q == p && left == 2u) bad = "error: another program is active between two stages of a program";
            left = q == p ? 1u : q && left ? 2u : left;
        }
    }
    if ((src[sl::kLinkGeometry] || src[sl::kLinkControl] || src[sl::kLinkEval]) && !src[0]) bad = "error: geometry and tessellation shaders need a vertex shader";
    if (src[sl::kLinkControl] && !src[sl::kLinkEval]) bad = "error: a tessellation control shader needs an evaluation shader";
    if (units > st->opt.max_combined_texture_units) bad = "error: too many samplers";
    if (bad) return nullptr;
    if (!src[0]) src[0] = src[1]; // fixed-function stand-ins the programs were linked with
    if (!src[1]) src[1] = src[sl::kLinkGeometry] ? src[sl::kLinkGeometry] : src[sl::kLinkEval] ? src[sl::kLinkEval] : src[0];
    bool one = true;
    for (const ProgObj* p : src) one &= !p || p == src[0];
    if (one) return src[0];
    for (const JoinEntry& e : st->join_cache)
        if (!__builtin_memcmp(e.src, src, sizeof src)) return e.prog;
    ProgObj* p = join_build(src);
    JoinEntry e{{}, p};
    __builtin_memcpy(e.src, src, sizeof src);
    if (p && st->join_cache.push(e)) return p;
    if (p) release_link(*p), gpu::destroy(p);
    set_err(GL_OUT_OF_MEMORY);
    st->pipe_stale = true; // the next use tries again
    return bad = "error: out of memory", nullptr;
}

} // namespace

// Stages of the last successful link an executable program has
uint32_t glsl_stages(GLuint name) {
    const Obj* o = obj(name);
    const ProgObj* p = o && o->kind == kObjProgram ? o->p : nullptr;
    if (p && p->exec && p->prg.compute) return 1u << kGlStages;
    return p && p->exec ? (p->own_vs ? 1u : 0u) | (p->own_fs ? 2u : 0u) | (p->prg.has_gs ? 4u : 0u) | (p->prg.has_tc ? 8u : 0u) | (p->prg.has_te ? 16u : 0u) : 0u;
}

bool glsl_in_use() { return S() && S()->cur_name; }

// Program in use for a binding stage, also from the bound pipeline object
static ProgObj* stage_prog(uint32_t stage) {
    GLuint name[sl::kLinkStages] = {}, used = S() ? S()->cur_name : 0u;
    if (S() && !used) {
        pipeline_stages(name);
        used = stage < sl::kLinkStages ? name[stage] : pipeline_compute();
    }
    return used && (glsl_stages(used) >> stage & 1u) ? obj(used)->p : nullptr;
}
const sl::Program* glsl_stage_program(uint32_t stage) {
    const ProgObj* p = stage_prog(stage);
    return p ? &p->prg : nullptr;
}
void glsl_stage_store(uint32_t stage, uint32_t uniform, uint32_t element, uint32_t v) {
    ProgObj* p = stage_prog(stage);
    store_uniform(*p, p->prg.uniforms[uniform], element * 4u, v);
}
uint32_t glsl_stage_load(uint32_t stage, uint32_t uniform, uint32_t element) {
    const ProgObj* p = stage_prog(stage);
    return load_uniform(*p, p->prg.uniforms[uniform], element * 4u);
}

bool glsl_separable(GLuint name) {
    ProgObj* p = program(name);
    if (p && (!p->linked || !p->prg.separable)) set_err(GL_INVALID_OPERATION);
    return p && p->linked && p->prg.separable;
}

bool glsl_linked(GLuint name) {
    const ProgObj* p = program(name);
    if (p && !p->linked) set_err(GL_INVALID_OPERATION);
    return p && p->linked;
}

void glsl_prog_ref(GLuint name, bool add) {
    Obj* o = obj(name);
    if (!o || o->kind != kObjProgram) return;
    if (add) ++o->p->pipe_refs;
    else if (!--o->p->pipe_refs && o->p->del && S()->cur_name != name) free_program(name);
}

void glsl_pipeline_changed() {
    GlslState* st = S();
    if (!st) return;
    flush_tris();
    flush_cs();
    state_changed(kSgAll);
    if (st->cur_name) return;
    st->cur = nullptr, st->pipe_stale = true;
}

const char* glsl_pipeline_invalid(const GLuint (&name)[sl::kLinkStages]) {
    const char* bad;
    if (ProgObj* p = pipeline_program(name, bad)) {
        if (p->join_src[0]) join_sync(*p);
        if (units_clash(*p)) bad = "error: samplers of different types use the same texture image unit";
    }
    return bad;
}

void set_draw_param(DrawParam k, uint32_t v) {
    if (ctx().in_begin || gl_compile([=] { set_draw_param(k, v); }) || ctx().draw_param[k] == v) return;
    glsl_imm_flush();
    ctx().draw_param[k] = v;
}

bool glsl_active() {
    GlslState* st = S();
    if (st && st->pipe_stale) {
        st->pipe_stale = false;
        if (!st->cur_name) {
            GLuint name[sl::kLinkStages];
            st->cur = nullptr, st->pipe_bad = nullptr;
            if (pipeline_stages(name)) st->cur = pipeline_program(name, st->pipe_bad);
        }
    }
    if (st && st->cur && st->cur->join_src[0]) join_sync(*st->cur);
    return st && st->cur && st->cur->exec && st->cur->vs_id && st->cur->fs_id;
}

bool vertex_layer_ok() { return gs_ok() && (ctx().pipe_caps.features2 & abi::kPipeFeat2VertexLayer); }
bool gs_ok() { return S() && S()->opt.max_version >= 150u; }
bool gs5_ok() { return S() && S()->opt.gpu_shader5; }
bool units_invalid() {
    if (glsl_active()) return units_clash(*S()->cur);
    return S() && !S()->cur_name && S()->pipe_bad; // a pipeline object that cannot draw
}

bool gs_active() { return glsl_active() && S()->cur->gs_id; }
bool tess_active() { return glsl_active() && (S()->cur->te_id || S()->cur->tc_id); }

// With the old triangle commands only, fixed function runs on the software pipe where they do not do what is asked for.
namespace {
// A fixed-function unit textures from a depth texture by comparison (ARB_shadow), an image the 8-bit copy does not
// represent, through a swizzle or with a sampler object: pipe only
bool ff_pipe_tex_bound(const GlContext& g) {
    for (uint32_t u = 0; u < kFfPipeUnits; ++u) {
        const GlTexUnit& tu = g.tex_units[u];
        const uint32_t k = tu.tex_en[kTgtCube] ? kTgtCube : tu.tex_en[kTgt3D] ? kTgt3D : tu.tex_en[kTgtRect] ? kTgtRect : tu.tex_en[kTgt2D] ? kTgt2D : tu.tex_en[kTgt1D] ? kTgt1D : kTgtCount;
        const GlTexture* t = k < kTgtCount ? find_tex(g, tu.bound[k]) : nullptr;
        if (t && tu.sampler) return true;
        if (t && depth_base(t->base_fmt) && t->compare_mode == GL_COMPARE_R_TO_TEXTURE) return true;
        if (t && !depth_base(t->base_fmt) && color_fmt(t->ifmt) != kColorFmt) return true;
        for (uint32_t i = 0; t && i < 4; ++i)
            if (t->swizzle[i] != GL_RED + i) return true;
    }
    return false;
}
} // namespace

bool ff_pipe_active() {
    const GlContext& g = ctx();
    const GlslState* st = S();
    const bool counting = g.active_query[kQuerySamples] && query_counter_bits();
    return g.ready && st != nullptr &&
           (!old_3d(g) || counting || g.win_rgb || multi_target(g) || draw_wide(g) || draw_int(g) || (g.bound_fbo && g.dfb.any_srgb) || no_targets(g) || g.xfb.query[0][0] || misc_cap_on<GL_RASTERIZER_DISCARD>() || draw_samples(g) || ff_pipe_tex_bound(g) || arb_active()) &&
           !glsl_active();
}

namespace {

uint32_t ff_alpha_code(const GlContext& g) {
    if (!g.alpha_test || (g.bound_fbo && fmt_is_int(g.dfb.fmts[0]))) return 0u; // not with integer colours
    switch (g.alpha_func) {
    case GL_NEVER:    return 1u;
    case GL_LESS:     return 2u;
    case GL_EQUAL:    return 3u;
    case GL_LEQUAL:   return 4u;
    case GL_GREATER:  return 5u;
    case GL_NOTEQUAL: return 6u;
    case GL_GEQUAL:   return 7u;
    default:          return 0u; // GL_ALWAYS
    }
}

uint32_t ff_fog_code(const GlContext& g) {
    if (!g.fog_en) return 0u;
    if (g.fog_mode == GL_EXP)  return 2u;
    if (g.fog_mode == GL_EXP2) return 3u;
    return 1u; // GL_LINEAR
}

// Target a unit textures from: the highest enabled one (GL 2.1 section 3.8.16), kTgtCount for none or an
// incomplete texture
uint32_t ff_tex_target(GlContext& g, uint32_t unit) {
    const GlTexUnit& tu = g.tex_units[unit];
    const uint32_t k = tu.tex_en[kTgtCube] ? kTgtCube : tu.tex_en[kTgtRect] ? kTgtRect : tu.tex_en[kTgt3D] ? kTgt3D
                     : tu.tex_en[kTgt2D] ? kTgt2D : tu.tex_en[kTgt1D] ? kTgt1D : kTgtCount;
    GlTexture* t = k < kTgtCount ? find_tex(g, tu.bound[k]) : nullptr;
    return t && glsl_tex_complete(*t, unit_sampling(g, unit, *t)) ? k : kTgtCount;
}

// 0 off, 1 object linear, 2 eye linear, 3 sphere map, 4 normal map, 5 reflection map
uint32_t ff_gen_code(const GlTexUnit& tu, uint32_t c);
// Mode codes of the four coordinates of a unit, 3 bits each
uint16_t ff_gen_codes(const GlTexUnit& tu) {
    uint32_t v = 0;
    for (uint32_t c = 0; c < 4u; ++c) v |= ff_gen_code(tu, c) << (c * 3u);
    return static_cast<uint16_t>(v);
}

uint32_t ff_gen_code(const GlTexUnit& tu, uint32_t c) {
    if (!(tu.gen_en >> c & 1u)) return 0u;
    const GLenum m = tu.gen_mode[c];
    return m == GL_OBJECT_LINEAR ? 1u : m == GL_EYE_LINEAR ? 2u : m == GL_SPHERE_MAP ? 3u : m == GL_NORMAL_MAP ? 4u : 5u;
}

// Base format a texture samples as; depth textures by GL_DEPTH_TEXTURE_MODE. RED and RG apply as RGB
// (GL 3.0 table 3.22, the texel has B = 0 and A = 1).
GLenum ff_tex_base(const GlContext& g, uint32_t unit, uint32_t k) {
    const GlTexture* t = find_tex(g, g.tex_units[unit].bound[k]);
    const GLenum b = depth_base(t->base_fmt) ? t->depth_mode : t->base_fmt;
    return b == GL_RED || b == GL_RG ? GL_RGB : b;
}

// pix: fragments of glDrawPixels (1) or glBitmap (2) at the raster position; vertex stages do not apply
FfKey ff_state_key(uint32_t pix = 0, uint32_t pvm = 0) {
    GlContext& g = ctx();
    FfKey k{};
    k.pvm = pvm;
    for (uint32_t u = 0; u < kFfPipeUnits; ++u) {
        const uint32_t tgt = ff_tex_target(g, u);
        if (tgt == kTgtCount) continue;
        const GlTexUnit& tu = g.tex_units[u];
        FfUnitKey& f = k.unit[u];
        f.mode = tu.env_mode, f.base = ff_tex_base(g, u, tgt), f.target = tgt;
        const GlTexture* t = find_tex(g, tu.bound[tgt]);
        f.shadow = tgt != kTgt3D && tgt != kTgtCube && depth_base(t->base_fmt) && unit_sampling(g, u, *t).compare_mode == GL_COMPARE_R_TO_TEXTURE;
        if (tu.env_mode != GL_COMBINE) continue;
        f.comb_rgb = tu.combine_rgb, f.comb_a = tu.combine_alpha, f.rgb_scale = tu.rgb_scale, f.a_scale = tu.alpha_scale;
        for (int i = 0; i < 3; ++i)
            f.src_rgb[i] = tu.src_rgb[i], f.src_a[i] = tu.src_alpha[i], f.op_rgb[i] = tu.op_rgb[i], f.op_a[i] = tu.op_alpha[i];
    }
    const uint32_t af = ff_alpha_code(g);
    const uint32_t fm = ff_fog_code(g);
    const uint64_t noclamp = fragment_clamp(g) ? 0u : uint64_t{1} << 47;
    if (pix) {
        k.state = (af << 8) | (fm << 11) | noclamp | uint64_t{pix} << 48;
        return k;
    }
    const uint32_t lit = g.lighting_en ? 1u : 0u;
    uint32_t lm = 0u;
    if (lit) {
        for (uint32_t i = 0; i < kMaxGlLights && i < 8u; ++i)
            if (g.lights[i].enabled) lm |= (1u << i);
    }
    const uint32_t cm = (lit && g.color_mat_en) ? 1u : 0u;
    const uint32_t nrm = (lit && (g.normalize_en || g.rescale_norm_en)) ? 1u : 0u;
    const uint32_t csum = (!lit && g.color_sum_en) ? 1u : 0u;
    const uint32_t clip = static_cast<uint32_t>(g.clip_plane_mask) & 0x3Fu;
    // Lighting model: two-sided, local viewer, separate specular, colour material members and faces
    uint64_t lmodel = 0;
    if (lit) {
        const GLenum m = g.color_mat_mode;
        const uint64_t bits = m == GL_AMBIENT ? 1u : m == GL_DIFFUSE ? 2u : m == GL_AMBIENT_AND_DIFFUSE ? 3u
                            : m == GL_SPECULAR ? 4u : 8u;
        const uint64_t faces = g.color_mat_face == GL_FRONT ? 1u : g.color_mat_face == GL_BACK ? 2u : 3u;
        lmodel = (g.light_two_side ? 1u : 0u) | (g.light_local_viewer ? 2u : 0u) |
                 (g.color_ctrl == GL_SEPARATE_SPECULAR_COLOR ? 4u : 0u) | (cm ? bits << 3 | faces << 7 : 0u);
    }
    const uint32_t sum = g.color_sum_en ? 1u : 0u;
    for (uint32_t u = 0; u < kFfPipeUnits; ++u)
        if (k.unit[u].mode) k.gen[u] = ff_gen_codes(g.tex_units[u]);
    k.state = (af << 8) | (fm << 11) | (lit << 13) | (lm << 14) | (cm << 22) | (nrm << 23) | (csum << 24) | (clip << 25) |
              uint64_t{sum} << 31 | lmodel << 32 | uint64_t{S()->points && point_attenuated(g)} << 44 |
              uint64_t{g.fog_coord_src == GL_FOG_COORD ? 1u : 0u} << 46 | noclamp;
    return k;
}

void sb_add(Vec<char>& b, const char* s) { b.append(s, cstr_len(s)); }
void sb_add_u(Vec<char>& b, uint32_t v) {
    char tmp[12];
    size_t n = 0;
    do { tmp[n++] = static_cast<char>('0' + (v % 10u)); v /= 10u; } while (v);
    while (n--) b.push(tmp[n]);
}

// Texture environment of unit u applied to the previous colour c (GL 2.1 tables 3.22, 3.24, 3.25)
void ff_tex_env(Vec<char>& fs, const FfKey& key, uint32_t u) {
    const FfUnitKey& f = key.unit[u];
    const char n = static_cast<char>('0' + u);
    auto add = [&](const char* a) { sb_add(fs, a); };
    auto addn = [&](const char* a, const char* b) { sb_add(fs, a), fs.push(n), sb_add(fs, b); };
    const GLenum b = f.base;
    const bool has_c = b != GL_ALPHA, has_a = b != GL_LUMINANCE && b != GL_RGB;
    addn("  { vec4 t = t", ";\n");
    switch (f.mode) {
    case GL_REPLACE:
        if (has_c) add("    c.rgb = t.rgb;\n");
        if (has_a) add("    c.a = t.a;\n");
        break;
    case GL_DECAL:
        if (b == GL_RGB) add("    c.rgb = t.rgb;\n");
        else if (b == GL_RGBA) add("    c.rgb = mix(c.rgb, t.rgb, t.a);\n");
        break;
    case GL_BLEND:
        if (has_c) addn("    c.rgb = mix(c.rgb, gl_TextureEnvColor[", "].rgb, t.rgb);\n");
        if (b == GL_INTENSITY) addn("    c.a = mix(c.a, gl_TextureEnvColor[", "].a, t.a);\n");
        else if (has_a) add("    c.a *= t.a;\n");
        break;
    case GL_ADD:
        if (has_c) add("    c.rgb += t.rgb;\n");
        if (b == GL_INTENSITY) add("    c.a += t.a;\n");
        else if (has_a) add("    c.a *= t.a;\n");
        break;
    case GL_COMBINE: {
        auto src = [&](GLenum e) {
            if (e >= GL_TEXTURE0 && e < GL_TEXTURE0 + kFfPipeUnits && key.unit[e - GL_TEXTURE0].mode) {
                fs.push('t'), fs.push(static_cast<char>('0' + (e - GL_TEXTURE0)));
            } else if (e == GL_CONSTANT) {
                addn("gl_TextureEnvColor[", "]");
            } else if (e == GL_PRIMARY_COLOR) {
                add("gl_Color");
            } else if (e == GL_PREVIOUS) {
                add("p");
            } else {
                add("t");
            }
        };
        auto arg = [&](uint32_t i, bool alpha) {
            const GLenum op = alpha ? f.op_a[i] : f.op_rgb[i];
            const bool inv = op == GL_ONE_MINUS_SRC_COLOR || op == GL_ONE_MINUS_SRC_ALPHA;
            add(inv ? "(1.0 - " : "(");
            src(alpha ? f.src_a[i] : f.src_rgb[i]);
            add(alpha || op == GL_SRC_ALPHA || op == GL_ONE_MINUS_SRC_ALPHA ? ".a" : ".rgb");
            add(")");
        };
        auto func = [&](GLenum fn, bool alpha) {
            switch (fn) {
            case GL_REPLACE: arg(0, alpha); break;
            case GL_ADD: arg(0, alpha), add(" + "), arg(1, alpha); break;
            case GL_ADD_SIGNED: arg(0, alpha), add(" + "), arg(1, alpha), add(" - 0.5"); break;
            case GL_INTERPOLATE:
                arg(0, alpha), add(" * "), arg(2, alpha), add(" + "), arg(1, alpha), add(" * (1.0 - "), arg(2, alpha);
                add(")");
                break;
            case GL_SUBTRACT: arg(0, alpha), add(" - "), arg(1, alpha); break;
            case GL_DOT3_RGB: case GL_DOT3_RGBA:
                add("4.0 * dot("), arg(0, false), add(" - 0.5, "), arg(1, false), add(" - 0.5)");
                break;
            default: arg(0, alpha), add(" * "), arg(1, alpha); break;
            }
        };
        const bool dot4 = f.comb_rgb == GL_DOT3_RGBA;
        add("    vec4 p = c;\n    c.rgb = vec3(");
        func(f.comb_rgb, false);
        add(");\n    c.a = ");
        if (dot4) add("c.r");
        else func(f.comb_a, true);
        add(";\n");
        if (f.rgb_scale != 1.0f) add(f.rgb_scale == 2.0f ? "    c.rgb *= 2.0;\n" : "    c.rgb *= 4.0;\n");
        if (f.a_scale != 1.0f && !dot4) add(f.a_scale == 2.0f ? "    c.a *= 2.0;\n" : "    c.a *= 4.0;\n");
        break;
    }
    default: // GL_MODULATE
        if (has_c) add("    c.rgb *= t.rgb;\n");
        if (has_a) add("    c.a *= t.a;\n");
        break;
    }
    add(key.state >> 47 & 1u ? "  }\n" : "    c = clamp(c, 0.0, 1.0);\n  }\n");
}

void build_ff_sources(const FfKey& fk, Vec<char>& vs, Vec<char>& fs) {
    const uint64_t key = fk.state;
    const uint32_t af = (key >> 8) & 7u;
    const uint32_t fm = (key >> 11) & 3u;
    const bool lit = ((key >> 13) & 1u) != 0u;
    const uint32_t lm = (key >> 14) & 0xFFu;
    const bool cm = ((key >> 22) & 1u) != 0u;
    const bool nrm = ((key >> 23) & 1u) != 0u;
    const bool csum = ((key >> 24) & 1u) != 0u;
    const uint32_t clip = (key >> 25) & 0x3Fu;
    const bool sum = ((key >> 31) & 1u) != 0u;
    const bool fog_coord = ((key >> 46) & 1u) != 0u; // GL_FOG_COORD_SRC is GL_FOG_COORD
    const bool two_side = ((key >> 32) & 1u) != 0u, local = ((key >> 33) & 1u) != 0u, sep = ((key >> 34) & 1u) != 0u;
    const uint32_t cm_bits = static_cast<uint32_t>(key >> 35) & 0xfu, cm_faces = static_cast<uint32_t>(key >> 39) & 3u;
    const uint32_t pix = static_cast<uint32_t>(key >> 48) & 3u;
    const bool attenuate = (key >> 44 & 1u) != 0u, noclamp = (key >> 47 & 1u) != 0u;

    // --- Vertex shader ---
    if (pix) {
        // Window-space image quad; texture coordinates and fog distance of the raster position (GL 2.1 3.6.5)
        sb_add(vs, "attribute vec4 pos;\nattribute vec2 tc;\nvarying vec2 pix_tc;\nuniform float ff_pix_fog;\n");
        for (uint32_t u = 0; u < kFfPipeUnits; ++u)
            if (fk.unit[u].mode) sb_add(vs, "uniform vec4 ff_pix_tc"), vs.push(static_cast<char>('0' + u)), sb_add(vs, ";\n");
        sb_add(vs, "void main() {\n  gl_Position = pos;\n  pix_tc = tc;\n");
        for (uint32_t u = 0; u < kFfPipeUnits; ++u) {
            if (!fk.unit[u].mode) continue;
            const char n = static_cast<char>('0' + u);
            sb_add(vs, "  gl_TexCoord["), vs.push(n), sb_add(vs, "] = ff_pix_tc"), vs.push(n), sb_add(vs, ";\n");
        }
        if (fm != 0u) sb_add(vs, "  gl_FogFragCoord = ff_pix_fog;\n");
        sb_add(vs, "}\n");
    } else {
        for (uint32_t s = 0; s < kPvmSlots; ++s)
            if (fk.pvm >> s & 1u) sb_add(vs, "attribute vec4 "), sb_add(vs, kPvmNames[s]), sb_add(vs, ";\n");
        sb_add(vs, "void main() {\n");
        sb_add(vs, "  gl_Position = gl_ModelViewProjectionMatrix * gl_Vertex;\n");
        uint32_t gen_all = 0; // bit per mode code in use
        for (uint32_t u = 0; u < kMaxTexCoords; ++u)
            for (uint32_t c = 0; c < 4u; ++c) gen_all |= 1u << (fk.gen[u] >> (c * 3u) & 7u);
        const bool need_ep = (fm != 0u) || (clip != 0u) || (lit && lm != 0u) || (gen_all & 0x2cu) || attenuate;
        if (need_ep) sb_add(vs, "  vec4 ep = gl_ModelViewMatrix * gl_Vertex;\n");
        if (attenuate) // the distance to the eye is approximated by |ze|, as Mesa does
            sb_add(vs, "  float pd = abs(ep.z);\n  gl_PointSize = clamp(gl_Point.size * inversesqrt("
                       "gl_Point.distanceConstantAttenuation + pd * (gl_Point.distanceLinearAttenuation + "
                       "pd * gl_Point.distanceQuadraticAttenuation)), gl_Point.sizeMin, gl_Point.sizeMax);\n");
        // Texture coordinate generation (GL 2.1 section 2.11.4)
        if (gen_all & 0x38u) {
            sb_add(vs, nrm || (gen_all & 0x28u) ? "  vec3 tn = normalize(gl_NormalMatrix * gl_Normal);\n"
                                                : "  vec3 tn = gl_NormalMatrix * gl_Normal;\n");
            if (gen_all & 0x28u) sb_add(vs, "  vec3 tr = reflect(normalize(ep.xyz), tn);\n");
            if (gen_all & 0x08u) {
                sb_add(vs, "  float tm = 2.0 * sqrt(tr.x * tr.x + tr.y * tr.y + (tr.z + 1.0) * (tr.z + 1.0));\n");
                sb_add(vs, "  vec2 tsph = tm != 0.0 ? tr.xy / tm + 0.5 : vec2(0.5);\n");
            }
        }
        // Coordinate sets the fixed-function texture units or a fragment program read
        for (uint32_t u = 0; u < kMaxTexCoords; ++u) {
            if (!((u < kFfPipeUnits && fk.unit[u].mode) || (fk.io >> u & 1u))) continue;
            const char unit[2] = {static_cast<char>('0' + u), 0};
            sb_add(vs, "  {\n    vec4 tc = gl_MultiTexCoord"); sb_add(vs, unit); sb_add(vs, ";\n");
            for (uint32_t c = 0; c < 4u; ++c) {
                const uint32_t m = fk.gen[u] >> (c * 3u) & 7u;
                if (!m) continue;
                const char comp[2] = {"stpq"[c], 0}, plane[2] = {"STRQ"[c], 0}, xyz[2] = {"xyz"[c < 3 ? c : 0], 0};
                sb_add(vs, "    tc."); sb_add(vs, comp); sb_add(vs, " = ");
                if (m == 1u || m == 2u) {
                    sb_add(vs, m == 1u ? "dot(gl_Vertex, gl_ObjectPlane" : "dot(ep, gl_EyePlane");
                    sb_add(vs, plane); sb_add(vs, "["); sb_add(vs, unit); sb_add(vs, "])");
                } else if (m == 3u) {
                    sb_add(vs, "tsph."); sb_add(vs, xyz);
                } else {
                    sb_add(vs, m == 4u ? "tn." : "tr."); sb_add(vs, xyz);
                }
                sb_add(vs, ";\n");
            }
            sb_add(vs, "    gl_TexCoord["); sb_add(vs, unit); sb_add(vs, "] = gl_TextureMatrix["); sb_add(vs, unit);
            sb_add(vs, "] * tc;\n  }\n");
        }
        // Signed eye z, abs() per fragment: a primitive crossing the eye plane must not interpolate |z| (GL 2.1 3.10)
        if ((fk.io & kFfIoFog) || fm != 0u)
            sb_add(vs, fog_coord ? "  gl_FogFragCoord = gl_FogCoord;\n"
                       : fk.io & kFfIoFog ? "  gl_FogFragCoord = abs(ep.z);\n" : "  gl_FogFragCoord = ep.z;\n");
        if (clip != 0u) sb_add(vs, "  gl_ClipVertex = ep;\n");
        if (!lit) {
            sb_add(vs, "  gl_FrontColor = gl_Color;\n");
            if (csum) sb_add(vs, "  gl_FrontSecondaryColor = gl_SecondaryColor;\n");
        } else {
            // GL 2.1 section 2.14.1 per face; colour material members read the vertex colour
            if (lm != 0u) {
                if (nrm) sb_add(vs, "  vec3 N = normalize(gl_NormalMatrix * gl_Normal);\n");
                else     sb_add(vs, "  vec3 N = gl_NormalMatrix * gl_Normal;\n");
                sb_add(vs, local ? "  vec3 VE = -normalize(ep.xyz);\n" : "  vec3 VE = vec3(0.0, 0.0, 1.0);\n");
            }
            for (uint32_t f = 0; f < (two_side ? 2u : 1u); ++f) {
                const char* mat = f ? "gl_BackMaterial." : "gl_FrontMaterial.";
                const bool track = cm && (cm_faces >> f & 1u);
                auto member = [&](const char* var, const char* name, uint32_t bit) {
                    const uint32_t slot = f * 4u + static_cast<uint32_t>(__builtin_ctz(bit));
                    sb_add(vs, "  vec4 "); sb_add(vs, var); sb_add(vs, " = ");
                    if (track && (cm_bits & bit)) sb_add(vs, "gl_Color");
                    else if (fk.pvm >> slot & 1u) sb_add(vs, kPvmNames[slot]);
                    else { sb_add(vs, mat); sb_add(vs, name); }
                    sb_add(vs, ";\n");
                };
                sb_add(vs, "  {\n");
                member("ma", "ambient", 1u), member("md", "diffuse", 2u), member("ms", "specular", 4u);
                member("me", "emission", 8u);
                sb_add(vs, "  vec3 acc = me.rgb + gl_LightModel.ambient.rgb * ma.rgb;\n  vec3 spc = vec3(0.0);\n");
                if (lm != 0u) {
                    sb_add(vs, f ? "  vec3 n = -N;\n" : "  vec3 n = N;\n");
                    sb_add(vs, "  float sh = ");
                    if (fk.pvm >> 8 & 1u) sb_add(vs, f ? "ff_mat8.y" : "ff_mat8.x");
                    else sb_add(vs, mat), sb_add(vs, "shininess");
                    sb_add(vs, ";\n");
                }
                for (uint32_t i = 0; i < 8u; ++i) {
                    if (!((lm >> i) & 1u)) continue;
                    auto ls = [&](const char* m) {
                        sb_add(vs, "gl_LightSource["); sb_add_u(vs, i); sb_add(vs, "]."); sb_add(vs, m);
                    };
                    sb_add(vs, "  {\n    vec4 lp = "); ls("position"); sb_add(vs, ";\n");
                    // Attenuation and spotlight factor scale the whole light (GL 2.1 section 2.14.1)
                    sb_add(vs, "    vec3 L = (lp.w == 0.0) ? normalize(lp.xyz) : normalize(lp.xyz - ep.xyz);\n");
                    sb_add(vs, "    float d = length(lp.xyz - ep.xyz);\n");
                    sb_add(vs, "    float k = (lp.w == 0.0) ? 1.0 : 1.0 / ("); ls("constantAttenuation");
                    sb_add(vs, " + "); ls("linearAttenuation"); sb_add(vs, " * d + "); ls("quadraticAttenuation");
                    sb_add(vs, " * d * d);\n    if ("); ls("spotCutoff"); sb_add(vs, " != 180.0) {\n");
                    sb_add(vs, "      float sd = dot(-L, normalize("); ls("spotDirection"); sb_add(vs, ".xyz));\n");
                    sb_add(vs, "      float se = "); ls("spotExponent"); sb_add(vs, ";\n");
                    sb_add(vs, "      k *= (sd < "); ls("spotCosCutoff");
                    sb_add(vs, ") ? 0.0 : (se == 0.0 ? 1.0 : pow(max(sd, 0.0), se));\n    }\n");
                    sb_add(vs, "    float ndl = max(dot(n, L), 0.0);\n");
                    sb_add(vs, "    acc += k * ("); ls("ambient.rgb"); sb_add(vs, " * ma.rgb + "); ls("diffuse.rgb");
                    sb_add(vs, " * md.rgb * ndl);\n    if (ndl > 0.0) {\n");
                    sb_add(vs, "      float ndh = max(dot(n, normalize(L + VE)), 0.0);\n");
                    sb_add(vs, "      float pf = (ndh > 0.0) ? ((sh > 0.0) ? pow(ndh, sh) : 1.0) : 0.0;\n");
                    sb_add(vs, "      spc += k * "); ls("specular.rgb"); sb_add(vs, " * ms.rgb * pf;\n    }\n  }\n");
                }
                const char* out = f ? "gl_BackColor" : "gl_FrontColor";
                const char* out2 = f ? "gl_BackSecondaryColor" : "gl_FrontSecondaryColor";
                sb_add(vs, "  "); sb_add(vs, out);
                sb_add(vs, sep ? " = vec4(acc, md.a);\n" : " = vec4(acc + spc, md.a);\n"); // vs_variant_id clamps
                sb_add(vs, "  "); sb_add(vs, out2);
                sb_add(vs, sep ? " = vec4(spc, 0.0);\n  }\n" : " = vec4(0.0);\n  }\n");
            }
        }
        sb_add(vs, "}\n");
    }

    // --- Fragment shader ---
    static const char* const kDim[] = {"1D", "2D", "3D", "Cube", "2DRect"};
    for (uint32_t u = 0; u < kFfPipeUnits; ++u) {
        if (!fk.unit[u].mode) continue;
        sb_add(fs, "uniform sampler"), sb_add(fs, kDim[fk.unit[u].target]);
        sb_add(fs, fk.unit[u].shadow ? "Shadow ff_tex" : " ff_tex");
        fs.push(static_cast<char>('0' + u)), sb_add(fs, ";\n");
    }
    if (af != 0u) sb_add(fs, "uniform float ff_alpha_ref;\n");
    if (pix) sb_add(fs, "uniform sampler2D pix_img;\nuniform vec4 ff_pix_col;\nvarying vec2 pix_tc;\n");
    sb_add(fs, "void main() {\n");
    // Image colour, or a set bitmap bit of the raster colour
    if (pix == 1u) sb_add(fs, "  vec4 c = texture2D(pix_img, pix_tc);\n");
    else if (pix == 2u) sb_add(fs, "  if (texture2D(pix_img, pix_tc).a < 0.5) discard;\n  vec4 c = ff_pix_col;\n");
    else sb_add(fs, "  vec4 c = gl_Color;\n");
    // Every unit samples first: GL_TEXTUREn combiner sources read any enabled unit
    for (uint32_t u = 0; u < kFfPipeUnits; ++u) {
        if (!fk.unit[u].mode) continue;
        const char n = static_cast<char>('0' + u);
        // s, t and r divide by q (GL 2.1 section 3.8.7); cube maps select by direction (s, t, r)
        sb_add(fs, "  vec4 t"), fs.push(n), sb_add(fs, fk.unit[u].shadow ? " = shadow" : " = texture");
        sb_add(fs, kDim[fk.unit[u].target]);
        const bool cube = fk.unit[u].target == kTgtCube;
        sb_add(fs, cube ? "(ff_tex" : "Proj(ff_tex"), fs.push(n), sb_add(fs, ", gl_TexCoord["), fs.push(n);
        sb_add(fs, cube ? "].stp);\n" : "]);\n");
    }
    for (uint32_t u = 0; u < kFfPipeUnits; ++u)
        if (fk.unit[u].mode) ff_tex_env(fs, fk, u);
    if (csum || (lit && (sep || sum)))
        sb_add(fs, noclamp ? "  c.rgb += gl_SecondaryColor.rgb;\n" : "  c.rgb = clamp(c.rgb + gl_SecondaryColor.rgb, 0.0, 1.0);\n");
    if (af != 0u) {
        const char* cond = "true";
        if (af == 2u) cond = "c.a >= ff_alpha_ref";      // LESS -> discard if >=
        else if (af == 3u) cond = "c.a != ff_alpha_ref"; // EQUAL
        else if (af == 4u) cond = "c.a > ff_alpha_ref";  // LEQUAL
        else if (af == 5u) cond = "c.a <= ff_alpha_ref"; // GREATER
        else if (af == 6u) cond = "c.a == ff_alpha_ref"; // NOTEQUAL
        else if (af == 7u) cond = "c.a < ff_alpha_ref";  // GEQUAL
        sb_add(fs, "  if ("); sb_add(fs, cond); sb_add(fs, ") discard;\n");
    }
    if (fm != 0u) sb_add(fs, "  float fc = abs(gl_FogFragCoord);\n");
    if (fm == 1u) {
        sb_add(fs, "  float f = clamp((gl_Fog.end - fc) * gl_Fog.scale, 0.0, 1.0);\n");
        sb_add(fs, "  c.rgb = mix(gl_Fog.color.rgb, c.rgb, f);\n");
    } else if (fm == 2u) {
        sb_add(fs, "  float f = clamp(exp(-gl_Fog.density * fc), 0.0, 1.0);\n");
        sb_add(fs, "  c.rgb = mix(gl_Fog.color.rgb, c.rgb, f);\n");
    } else if (fm == 3u) {
        sb_add(fs, "  float d = gl_Fog.density * fc;\n");
        sb_add(fs, "  float f = clamp(exp(-d * d), 0.0, 1.0);\n");
        sb_add(fs, "  c.rgb = mix(gl_Fog.color.rgb, c.rgb, f);\n");
    }
    sb_add(fs, "  gl_FragColor = c;\n}\n");
}

// Compiles and links the fixed-function program of key into p (pix / pvm attribute bindings) with its
// reflection: built-in uniforms, GL texture unit per sampler and the alpha reference word (kNoSlot if none).
// Runs in make_program().
bool ff_link(const FfKey& key, uint32_t pix, uint32_t pvm, ProgObj& p, uint32_t& alpha_off) {
    GlslState* st = S();
    Vec<char> vsrc, fsrc;
    build_ff_sources(key, vsrc, fsrc);
    sl::Shader vs, fs;
    sl::compile(gpu::shader::Stage::kVertex, vsrc.data(), vsrc.size(), st->opt, vs);
    sl::compile(gpu::shader::Stage::kFragment, fsrc.data(), fsrc.size(), st->opt, fs);
    if (!built(vs) || !built(fs)) return false;
    sl::AttribBinding binds[kPvmSlots] = {{"pos", 0}, {"tc", 1}};
    size_t nb = pix ? 2u : 0u;
    for (uint32_t s = 0; s < kPvmSlots; ++s)
        if (pvm >> s & 1u) binds[nb++] = sl::AttribBinding{kPvmNames[s], kPvmLocs[s]};
    sl::link(vs, fs, nb ? binds : nullptr, nb, p.prg);
    if (!built(p.prg)) return false;
    for (uint32_t s = 0; s < 2; ++s) p.cb[s].append(p.prg.defaults[s].data(), p.prg.defaults[s].size());
    p.units.resize(p.prg.samplers.size());
    alpha_off = sl::kNoSlot;
    for (uint32_t i = 0; i < p.prg.uniforms.size(); ++i) {
        const sl::Uniform& u = p.prg.uniforms[i];
        const char* un = p.prg.str(u.name);
        if (u.builtin) {
            add_builtin(p, i);
        } else if ((u.type == sl::GlType::kSampler1D || u.type == sl::GlType::kSampler2D ||
                    u.type == sl::GlType::kSampler3D || u.type == sl::GlType::kSamplerCube ||
                    u.type == sl::GlType::kSampler2DRect) &&
                   u.sampler < p.units.size()) {
            p.units[u.sampler] = un[0] == 'p' ? kPixImageUnit
                               : un[0] == 'f' && un[6] >= '0' && un[6] <= '9' ? static_cast<uint32_t>(un[6] - '0') : 0u;
        } else if (u.offset[1] != sl::kNoSlot && str_eq(un, cstr_len(un), "ff_alpha_ref")) {
            alpha_off = u.offset[1];
        }
    }
    return true;
}

// Attributes and units of a draw on fixed-function hardware, which takes the rest as state: FfKey::state lists the
// attribute locations
constexpr uint64_t kFfFixed = uint64_t{1} << 63;
FfKey ff_fixed_key(uint32_t pvm) {
    GlContext& g = ctx();
    FfKey k{};
    uint32_t units = 0;
    for (uint32_t u = 0; u < fixed_units(g); ++u)
        if (const uint32_t tgt = ff_tex_target(g, u); tgt != kTgtCount) k.unit[u].mode = GL_TEXTURE, k.unit[u].target = tgt, units |= 1u << u;
    k.pvm = pvm, k.state = kFfFixed | fixed_inputs(g, units, pvm);
    return k;
}

void ff_fixed_prog(const FfKey& key, ProgObj& p) {
    using T = gpu::shader::TexTarget;
    constexpr T kTargets[] = {T::k1D, T::k2D, T::k3D, T::kCube, T::kRect}; // by kTgt*
    for (uint32_t loc = 0; loc < kMaxAttribs; ++loc) {
        sl::Attribute a;
        a.location = loc, a.builtin = true;
        if (key.state >> loc & 1u) p.prg.attribs.push(a);
    }
    for (uint32_t u = 0; u < kFfPipeUnits; ++u) {
        if (!key.unit[u].mode) continue;
        sl::SamplerUnit su;
        su.target = kTargets[key.unit[u].target], su.stages = 2, su.unit[1] = static_cast<uint8_t>(u);
        p.prg.samplers.push(su), p.units.push(static_cast<uint8_t>(u));
    }
    p.pvm = key.pvm, p.linked = p.exec = true;
}

void set_alpha_ref(ProgObj& p, uint32_t alpha_off) {
    Vec<uint32_t>& cb = p.cb[1];
    if (alpha_off == sl::kNoSlot || alpha_off >= cb.size()) return;
    const uint32_t nv = fbits(fragment_clamp(ctx()) ? sat(ctx().alpha_ref) : ctx().alpha_ref);
    if (cb[alpha_off] != nv) cb[alpha_off] = nv, ++p.cb_gen[1];
}

ProgObj* ff_resolve_program(uint32_t pix, uint32_t pvm) {
    GlslState* st = S();
    if (!st) return nullptr;
    const bool fixed = hw_fixed(ctx()) && pix != kFfCpu;
    auto state_key = [&] { return fixed ? ff_fixed_key(pvm) : ff_state_key(pix == kFfCpu ? 0u : pix, pvm); };
    // The entry of the last lookup while no fixed-function key state changed
    const uint64_t gen = ctx().sg_gen[sg_index(kSgFf)];
    FfEntry* found = nullptr;
    if (st->ff_valid && st->ff_gen == gen && st->ff_pix == pix && st->ff_pvm == pvm && st->ff_points == st->points &&
        st->ff_entry < st->ff_cache.size()) {
        found = &st->ff_cache[st->ff_entry];
#ifdef GL_STATE_VERIFY
        if (!(state_key() == found->key)) sg_verify_failed("fixed-function key", 0);
#endif
    }
    const FfKey key = found ? FfKey{} : state_key();
    for (size_t i = 0; !found && i < st->ff_cache.size(); ++i) {
        if (st->ff_cache[i].key == key) found = &st->ff_cache[i], st->ff_entry = static_cast<uint32_t>(i);
    }
    if (!found) {
        uint32_t alpha_off = sl::kNoSlot;
        ProgObj* p = make_program([&](ProgObj& made) {
            return fixed ? (ff_fixed_prog(key, made), true) : ff_link(key, pix == kFfCpu ? 0u : pix, pvm, made, alpha_off);
        }, !fixed);
        if (!p) return nullptr;
        if (!st->ff_cache.push(FfEntry{key, p, alpha_off})) {
            release_link(*p);
            gpu::destroy(p);
            return set_err(GL_OUT_OF_MEMORY), nullptr;
        }
        st->ff_entry = static_cast<uint32_t>(st->ff_cache.size() - 1u);
        found = &st->ff_cache[st->ff_entry];
    }
    st->ff_gen = gen, st->ff_pix = pix, st->ff_pvm = pvm, st->ff_points = st->points, st->ff_valid = true;
    ProgObj* p = found->prog;
    set_alpha_ref(*p, found->alpha_off);
    if (!pix && !pvm) st->ff_cur = p;
    return p;
}

} // namespace

void emit_unit_textures() {
    ProgObj* p = ff_resolve_program();
    if (p) refresh_textures(*p), emit_textures(*p);
}

namespace {

// Instance count of one draw call; every other draw has one instance
struct Instances {
    explicit Instances(uint32_t n) { S()->instances = n; }
    ~Instances() { S()->instances = 1; }
    Instances(const Instances&) = delete;
    Instances& operator=(const Instances&) = delete;
};
// --- ARB programs ---------------------------------------------------------------------------------

// Stage module of an ARB program with its parameters moved to constant slot base
// Units a fragment program samples with a shadow target while their texture has no depth: undefined by
// ARB_fragment_program_shadow, applications expect the plain lookup
uint32_t arb_plain_units(const ArbProg& fp) {
    using T = gpu::shader::TexTarget;
    uint32_t r = 0;
    for (const gpu::shader::Sampler& sm : fp.prg.m.samplers) {
        if (sm.target != T::kShadow1D && sm.target != T::kShadow2D && sm.target != T::kShadowRect) continue;
        const GlTexture* t = sampler_tex(ctx(), sm.unit, sampler_tgt(sm.target));
        if (t && t->allocated && !depth_base(t->base_fmt)) r |= 1u << sm.unit;
    }
    return r;
}

void plain_targets(gpu::shader::Module& m, uint32_t units) {
    using T = gpu::shader::TexTarget;
    auto plain = [](T t) { return t == T::kShadow1D ? T::k1D : t == T::kShadow2D ? T::k2D : t == T::kShadowRect ? T::kRect : t; };
    for (gpu::shader::Sampler& sm : m.samplers)
        if (units >> sm.unit & 1u) sm.target = plain(sm.target);
    for (gpu::shader::Inst& in : m.code)
        if (gpu::shader::op_info(in.op).cls == gpu::shader::OpClass::kTex && (units >> in.unit & 1u)) in.target = plain(in.target);
}

bool arb_module(const ArbProg& ap, uint32_t base, gpu::shader::Module& m) {
    namespace S = gpu::shader;
    if (!copy_module(ap.prg.m, m)) return false;
    for (S::Inst& in : m.code)
        for (S::Src& sr : in.src)
            if (sr.file == S::File::kConst) sr.index += base;
    for (S::ConstBuf& c : m.cbufs)
        if (c.binding == 0) c.vec4s += base;
    return true;
}

// Fixed-function key of the stage an ARB program does not replace; a fixed-function vertex stage feeding a
// fragment program outputs what the program reads, the fragment part is unused
FfKey arb_ff_key(const ArbProg* vp, const ArbProg* fp) {
    namespace S = gpu::shader;
    FfKey k = ff_state_key();
    if (vp || !fp) return k;
    uint32_t io = 0;
    for (const S::Io& in : fp->prg.m.inputs) {
        if (in.sem == S::Sem::kTexCoord && in.index < 8) io |= 1u << in.index;
        else if (in.sem == S::Sem::kColor && in.index == 1) io |= kFfIoSecondary;
        else if (in.sem == S::Sem::kFog) io |= kFfIoFog;
    }
    const GlContext& g = ctx();
    for (FfUnitKey& u : k.unit) u = FfUnitKey{};
    for (uint32_t u = 0; u < kMaxTexCoords; ++u) k.gen[u] = io >> u & 1u ? ff_gen_codes(g.tex_units[u]) : 0u;
    k.state &= ~(uint64_t{7} << 8 | uint64_t{3} << 11); // alpha test and fog belong to the fragment program
    if (io & kFfIoFog) k.state |= uint64_t{1} << 11;
    if ((io & kFfIoSecondary) && !(k.state >> 13 & 1u)) k.state |= uint64_t{1} << 24;
    k.io = io;
    return k;
}

// GL_COLOR_MATERIAL members (bit = arb material member: ambient, diffuse, specular, emission) and faces
// (bits 4-5) a vertex program's state bindings follow per vertex; 0 when nothing it reads is tracked
uint32_t arb_cm_key(const ArbProg* vp) {
    namespace A = gpu::shader::arb;
    const GlContext& g = ctx();
    if (!vp || !g.color_mat_en || (vp->prg.attr_generic >> 3 & 1u)) return 0u;
    const GLenum m = g.color_mat_mode;
    const uint32_t members = m == GL_AMBIENT ? 1u : m == GL_DIFFUSE ? 2u : m == GL_AMBIENT_AND_DIFFUSE ? 3u
                           : m == GL_SPECULAR ? 4u : 8u;
    const uint32_t faces = g.color_mat_face == GL_FRONT ? 1u : g.color_mat_face == GL_BACK ? 2u : 3u;
    for (const A::Param& q : vp->prg.params) {
        if (q.kind != A::ParamKind::kState || !(faces >> q.state.a & 1u)) continue;
        const A::StateKind k = q.state.kind;
        if ((k == A::StateKind::kMaterial || k == A::StateKind::kLightProd) && q.state.b < 4 && (members >> q.state.b & 1u))
            return members | faces << 4;
        if (k == A::StateKind::kLightModelScene && (members & 0xbu)) return members | faces << 4;
    }
    return 0u;
}

// Tracked material state read per vertex from the colour (GL 2.1 section 2.14.3): computed into temps at
// the start of the vertex program; untracked inputs of products come from extra state slots
bool arb_lower_color_material(ProgObj& p, const ArbProg& vp, uint32_t cm, uint32_t& slots) {
    namespace S = gpu::shader;
    namespace A = gpu::shader::arb;
    S::Module& m = p.prg.vs;
    const uint32_t members = cm & 0xfu, faces = cm >> 4 & 3u, base = p.arb_base[0];
    const uint32_t col = m.input(S::Sem::kGeneric, 3);
    const size_t head = m.code.size();
    p.arb_extra_base = slots;
    auto extra = [&](A::StateKind kind, uint8_t a, uint8_t b, uint16_t index) {
        A::State st;
        st.kind = kind, st.a = a, st.b = b, st.index = index;
        for (uint32_t k = 0; k < p.arb_extra.size(); ++k)
            if (p.arb_extra[k] == st) return S::csrc(0, p.arb_extra_base + k);
        p.arb_extra.push(st);
        return S::csrc(0, slots++);
    };
    auto tracked = [&](uint32_t member) { return (members >> member & 1u) != 0u; };
    Vec<uint32_t> temp_of;
    if (!temp_of.resize(vp.prg.params.size())) return false;
    for (uint32_t i = 0; i < vp.prg.params.size(); ++i) {
        temp_of[i] = ~0u;
        const A::Param& q = vp.prg.params[i];
        if (q.kind != A::ParamKind::kState || !(faces >> q.state.a & 1u)) continue;
        const A::State& st = q.state;
        const S::Src c = S::isrc(col);
        if (st.kind == A::StateKind::kMaterial && st.b < 4 && tracked(st.b)) {
            temp_of[i] = m.temp();
            m.emit(S::Op::kMov, S::rdst(temp_of[i]), c);
        } else if (st.kind == A::StateKind::kLightProd && st.b < 3 && tracked(st.b)) {
            temp_of[i] = m.temp();
            m.emit(S::Op::kMul, S::rdst(temp_of[i], 7), c, extra(A::StateKind::kLight, 0, st.b, st.index));
            m.emit(S::Op::kMov, S::rdst(temp_of[i], 8), c);
        } else if (st.kind == A::StateKind::kLightModelScene && (members & 0xbu)) {
            const S::Src amb = tracked(0) ? c : extra(A::StateKind::kMaterial, st.a, 0, 0);
            const S::Src emis = tracked(3) ? c : extra(A::StateKind::kMaterial, st.a, 3, 0);
            const S::Src diff = tracked(1) ? c : extra(A::StateKind::kMaterial, st.a, 1, 0);
            temp_of[i] = m.temp();
            m.emit(S::Op::kMad, S::rdst(temp_of[i], 7), amb, extra(A::StateKind::kLightModelAmbient, 0, 0, 0), emis);
            m.emit(S::Op::kMov, S::rdst(temp_of[i], 8), diff);
        }
    }
    // The computation runs first; static reads of the replaced parameters take the temps
    Vec<S::Inst> code;
    for (size_t k = head; k < m.code.size(); ++k) code.push(m.code[k]);
    for (size_t k = 0; k < head; ++k) {
        S::Inst in = m.code[k];
        for (S::Src& sr : in.src) {
            if (sr.file != S::File::kConst || sr.rel != S::kNoRel || sr.index < base) continue;
            const uint32_t i = sr.index - base;
            if (i < temp_of.size() && temp_of[i] != ~0u) sr.file = S::File::kTemp, sr.index = temp_of[i];
        }
        code.push(in);
    }
    if (code.failed() || p.arb_extra.failed()) return false;
    m.code = static_cast<Vec<S::Inst>&&>(code);
    for (S::ConstBuf& cb : m.cbufs)
        if (cb.binding == 0) cb.vec4s = slots;
    return !m.failed();
}

bool arb_build_program(const ArbProg* vp, const ArbProg* fp, const FfKey& key, uint32_t cm, uint32_t plain, ProgObj& p, uint32_t& alpha_off) {
    namespace S = gpu::shader;
    alpha_off = sl::kNoSlot;
    if ((!vp || !fp) && !ff_link(key, 0, 0, p, alpha_off)) return false;
    if (fp) alpha_off = sl::kNoSlot;
    sl::Program& prg = p.prg;
    uint32_t slots[2];
    for (uint32_t s = 0; s < 2; ++s) slots[s] = static_cast<uint32_t>(prg.defaults[s].size() / 4u);
    bool ok = true;
    if (vp) {
        p.arb[0] = vp, p.arb_base[0] = slots[0];
        S::Module m;
        ok = arb_module(*vp, slots[0], m);
        prg.vs = static_cast<S::Module&&>(m);
        slots[0] += static_cast<uint32_t>(vp->prg.params.size());
        ok = ok && (!cm || arb_lower_color_material(p, *vp, cm, slots[0]));
        // Conventional bindings read the built-in attribute state, vertex.attrib[n] the generic one
        prg.attribs.clear();
        if (prg.strings.empty()) prg.strings.push('\0');
        for (const S::Io& in : prg.vs.inputs) {
            sl::Attribute a;
            a.type = sl::GlType::kVec4, a.location = in.index;
            a.builtin = (vp->prg.attr_conv >> in.index & 1u) != 0u || (cm && in.index == 3);
            prg.attribs.push(a);
        }
    }
    if (fp) {
        p.arb[1] = fp, p.arb_base[1] = slots[1], p.user_fs = true;
        S::Module m;
        ok = ok && arb_module(*fp, slots[1], m);
        plain_targets(m, plain);
        slots[1] += static_cast<uint32_t>(fp->prg.params.size());
        // IR sampler units become program sampler indices mapped to the GL texture units
        prg.samplers.clear();
        p.units.clear();
        uint8_t index_of[256] = {};
        for (S::Sampler& sm : m.samplers) {
            const uint8_t idx = static_cast<uint8_t>(prg.samplers.size());
            sl::SamplerUnit su;
            su.target = sm.target, su.stages = 2, su.unit[1] = idx;
            prg.samplers.push(su);
            p.units.push(sm.unit);
            index_of[sm.unit] = idx;
            sm.unit = idx;
        }
        for (S::Inst& in : m.code)
            if (S::op_info(in.op).cls == S::OpClass::kTex) in.unit = index_of[in.unit];
        prg.fs = static_cast<S::Module&&>(m);
    }
    for (uint32_t s = 0; s < 2; ++s) {
        ok = ok && prg.defaults[s].resize(size_t{slots[s]} * 4u) && p.cb[s].resize(size_t{slots[s]} * 4u);
        prg.uniform_vec4s[s] = slots[s];
    }
    return ok;
}

template <typename T> bool vec_copy(Vec<T>& d, const Vec<T>& s) {
    d.clear();
    return d.append(s.data(), s.size());
}

// The GLSL program's executables with the ARB program in place of its missing stage; the GLSL stage keeps
// its constant buffer, the ARB parameters fill the other stage's
bool mix_build_program(const ProgObj& g, const ArbProg& ap, uint32_t stage, uint32_t plain, ProgObj& p) {
    namespace SH = gpu::shader;
    sl::Program& prg = p.prg;
    const sl::Program& gp = g.prg;
    const uint32_t gs = stage ^ 1u, base = gp.uniform_vec4s[stage];
    bool ok = copy_module(stage ? gp.vs : gp.fs, stage ? prg.vs : prg.fs) && vec_copy(prg.strings, gp.strings) &&
              vec_copy(prg.uniforms, gp.uniforms) && vec_copy(prg.samplers, gp.samplers) &&
              vec_copy(p.units, g.units) && vec_copy(p.builtins, g.builtins) && vec_copy(p.cb[gs], g.cb[gs]) &&
              vec_copy(prg.defaults[gs], gp.defaults[gs]) && vec_copy(p.cb[stage], g.cb[stage]);
    prg.uniform_vec4s[gs] = gp.uniform_vec4s[gs];
    p.arb[stage] = &ap, p.arb_base[stage] = base, p.mix_src = p.blk_src = &g, p.user_fs = true;
    SH::Module m;
    ok = ok && arb_module(ap, base, m);
    plain_targets(m, plain);
    if (stage == 0) {
        if (prg.strings.empty()) ok = ok && prg.strings.push('\0');
        for (const SH::Io& in : m.inputs) {
            sl::Attribute a;
            a.type = sl::GlType::kVec4, a.location = in.index;
            a.builtin = (ap.prg.attr_conv >> in.index & 1u) != 0u;
            ok = ok && prg.attribs.push(a);
        }
        prg.vs = static_cast<SH::Module&&>(m);
        prg.int_outputs = gp.int_outputs, prg.sampler_lod[1] = gp.sampler_lod[1];
        prg.sbuf_size[1] = gp.sbuf_size[1], prg.image_size[1] = gp.image_size[1], prg.tex_samples[1] = gp.tex_samples[1];
    } else {
        prg.flags = gp.flags & sl::kPrgVertexId, prg.sampler_lod[0] = gp.sampler_lod[0];
        prg.sbuf_size[0] = gp.sbuf_size[0], prg.image_size[0] = gp.image_size[0], prg.tex_samples[0] = gp.tex_samples[0];
        ok = ok && vec_copy(prg.attribs, gp.attribs) && vec_copy(prg.attrib_halves, gp.attrib_halves);
        // Fragment program samplers after the vertex shader's, mapped to their GL texture units
        uint8_t index_of[256] = {};
        for (SH::Sampler& sm : m.samplers) {
            const uint8_t idx = static_cast<uint8_t>(prg.samplers.size());
            sl::SamplerUnit su;
            su.target = sm.target, su.stages = 2, su.unit[1] = idx;
            ok = ok && idx < kMaxUnits && prg.samplers.push(su) && p.units.push(sm.unit);
            index_of[sm.unit] = idx;
            sm.unit = idx;
        }
        for (SH::Inst& in : m.code)
            if (SH::op_info(in.op).cls == SH::OpClass::kTex) in.unit = index_of[in.unit];
        prg.fs = static_cast<SH::Module&&>(m);
    }
    const uint32_t slots = base + static_cast<uint32_t>(ap.prg.params.size());
    ok = ok && prg.defaults[stage].resize(size_t{slots} * 4u) && p.cb[stage].resize(size_t{slots} * 4u);
    prg.uniform_vec4s[stage] = slots;
    return ok;
}

// Program for the GLSL program in use: itself, or combined with the ARB program of a stage it lacks
ProgObj* mix_resolve_program(ProgObj& glsl) {
    GlslState* st = S();
    if (glsl.gs_id || glsl.te_id) return st->ff_cur = st->ff_cur && st->ff_cur->mix_src ? nullptr : st->ff_cur, &glsl;
    uint32_t stage = 2;
    const ArbProg* ap = nullptr;
    for (uint32_t s = 0; s < 2 && !ap; ++s)
        if (const ArbProg* a = arb_stage(s); a && a->prg.ok) ap = a, stage = s;
    if (!ap) {
        if (st->ff_cur && st->ff_cur->mix_src) st->ff_cur = nullptr;
        return &glsl;
    }
    ProgObj* p = nullptr;
    const uint32_t plain = stage ? arb_plain_units(*ap) : 0u;
    for (const MixEntry& e : st->mix_cache)
        if (e.glsl == &glsl && e.arb == ap && e.stage == stage && e.serial == ap->serial && e.plain == plain) p = e.prog;
    if (!p) {
        if (!(p = make_program([&](ProgObj& made) { return mix_build_program(glsl, *ap, stage, plain, made); }))) return nullptr;
        if (!st->mix_cache.push(MixEntry{&glsl, ap, stage, ap->serial, plain, p})) {
            release_link(*p);
            gpu::destroy(p);
            return set_err(GL_OUT_OF_MEMORY), nullptr;
        }
    }
    // Uniform values and sampler units of the GLSL program
    for (uint32_t s = 0; s < 2; ++s) {
        if (p->mix_gen[s] == glsl.cb_gen[s]) continue;
        const size_t n = size_t{glsl.prg.uniform_vec4s[s]} * 4u;
        for (size_t i = 0; i < n && i < glsl.cb[s].size() && i < p->cb[s].size(); ++i) p->cb[s][i] = glsl.cb[s][i];
        p->mix_gen[s] = glsl.cb_gen[s], ++p->cb_gen[s], p->sg_stale = kSgAll;
    }
    for (uint32_t i = 0; i < glsl.units.size() && i < p->units.size(); ++i) p->units[i] = glsl.units[i];
    return st->ff_cur = p;
}

ProgObj* arb_resolve_program() {
    GlslState* st = S();
    if (!st) return nullptr;
    const ArbProg* vp = arb_stage(0);
    const ArbProg* fp = arb_stage(1);
    if (vp && !vp->prg.ok) vp = nullptr;
    if (fp && !fp->prg.ok) fp = nullptr;
    const FfKey key = vp && fp ? FfKey{} : arb_ff_key(vp, fp);
    const uint32_t cm = arb_cm_key(vp), plain = fp ? arb_plain_units(*fp) : 0u;
    for (const ArbEntry& e : st->arb_cache) {
        if (e.vp != vp || e.fp != fp || (vp && e.vs_serial != vp->serial) || (fp && e.fs_serial != fp->serial) ||
            !(e.key == key) || e.cm != cm || e.plain != plain)
            continue;
        set_alpha_ref(*e.prog, e.alpha_off);
        return st->ff_cur = e.prog;
    }
    uint32_t alpha_off;
    ProgObj* p = make_program([&](ProgObj& made) { return arb_build_program(vp, fp, key, cm, plain, made, alpha_off); });
    if (!p) return nullptr;
    if (!st->arb_cache.push(ArbEntry{vp, vp ? vp->serial : 0u, fp, fp ? fp->serial : 0u, plain, key, cm, p, alpha_off})) {
        release_link(*p);
        gpu::destroy(p);
        return set_err(GL_OUT_OF_MEMORY), nullptr;
    }
    set_alpha_ref(*p, alpha_off);
    return st->ff_cur = p;
}

} // namespace

void glsl_draw_arrays(GLenum mode, GLint first, GLsizei count, uint32_t instances) {
    if (!draw_mode_valid(mode)) return set_err(GL_INVALID_ENUM);
    if (count < 0 || first < 0) return set_err(GL_INVALID_VALUE);
    if (!count || !instances || !ctx().ready) return;
    if (record_split(mode)) return record_passes([=] { glsl_draw_arrays(mode, first, count, instances); });
    const Instances scope(instances);
    const uint32_t lo = static_cast<uint32_t>(first), n = static_cast<uint32_t>(count);
    abi::PipePrim prim;
    const bool native = native_prim(mode, prim);
    if (!native && !build_tris(mode, nullptr, n)) return set_err(GL_OUT_OF_MEMORY);
    if (!prepare(mode, lo, lo + n - 1u, native ? 0u : idx_bytes())) return;
    draw_range(mode, n);
}

namespace {
uint32_t buf_gen(uint32_t id) {
    const GlslState* st = S();
    const Mirror* m = st->mirrors.find(id);
    return m ? m->gen : 0u;
}

uint32_t idx_slot(const Vec<IdxRange>& t, uint32_t buf, uint32_t off, uint32_t count, uint32_t ib) {
    const size_t mask = t.size() - 1u;
    size_t i = (buf * 0x9e3779b1u ^ off * 0x85ebca77u ^ count * 0xc2b2ae3du ^ ib) & mask;
    while (t[i].buf && !(t[i].buf == buf && t[i].off == off && t[i].count == count && t[i].ib == ib)) i = (i + 1u) & mask;
    return static_cast<uint32_t>(i);
}

// Cached index range of a buffer range whose data did not change since it was scanned
bool idx_range_find(uint32_t buf, uint32_t off, uint32_t count, uint32_t ib, uint32_t& lo, uint32_t& hi) {
    const GlslState* st = S();
    const uint32_t gen = buf_gen(buf);
    if (!gen || st->idx_ranges.empty()) return false;
    const IdxRange& r = st->idx_ranges[idx_slot(st->idx_ranges, buf, off, count, ib)];
    if (!r.buf || r.gen != gen || !(r.cut == restart_cut(ib))) return false;
    lo = r.lo, hi = r.hi;
    return true;
}

void idx_range_store(uint32_t buf, uint32_t off, uint32_t count, uint32_t ib, uint32_t lo, uint32_t hi) {
    GlslState* st = S();
    const uint32_t gen = buf_gen(buf);
    if (!gen) return;
    Vec<IdxRange>& t = st->idx_ranges;
    if ((st->idx_used + 1u) * 2u > t.size()) {
        // Rebuilt with the entries of unchanged buffers only, so stale ranges do not accumulate
        Vec<IdxRange> old = static_cast<Vec<IdxRange>&&>(t);
        size_t live = 0;
        for (const IdxRange& r : old) live += r.buf && r.gen == buf_gen(r.buf);
        size_t cap = 16;
        while (cap < (live + 1u) * 4u) cap *= 2;
        st->idx_used = 0;
        if (!t.resize(cap)) return t.reset();
        for (const IdxRange& r : old)
            if (r.buf && r.gen == buf_gen(r.buf)) t[idx_slot(t, r.buf, r.off, r.count, r.ib)] = r, ++st->idx_used;
    }
    IdxRange& r = t[idx_slot(t, buf, off, count, ib)];
    if (!r.buf) ++st->idx_used;
    r = IdxRange{buf, off, count, gen, lo, hi, static_cast<uint8_t>(ib), restart_cut(ib)};
}
} // namespace

void glsl_draw_elements(GLenum mode, GLsizei count, GLenum type, const void* indices, uint32_t instances) {
    GlContext& g = ctx();
    if (!draw_mode_valid(mode)) return set_err(GL_INVALID_ENUM);
    if (type != GL_UNSIGNED_BYTE && type != GL_UNSIGNED_SHORT && type != GL_UNSIGNED_INT) return set_err(GL_INVALID_ENUM);
    if (count < 0) return set_err(GL_INVALID_VALUE);
    if (!count || !instances || !g.ready) return;
    if (record_split(mode)) return record_passes([=] { glsl_draw_elements(mode, count, type, indices, instances); });
    const Instances scope(instances);
    const uint32_t n = static_cast<uint32_t>(count), ib = type_bytes(type);
    const uint8_t* src = static_cast<const uint8_t*>(indices);
    uint32_t ibo_off = 0;
    if (g.bound_ibo) {
        const GlBuffer* b = find_buf(g, g.bound_ibo);
        ibo_off = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(indices));
        if (!b || !b->ptr || ibo_off > b->size || uint64_t{n} * ib > b->size - ibo_off) return set_err(GL_INVALID_OPERATION);
        glsl_buffer_sync(g.bound_ibo);
        if (b->seen) glsl_buffer_refresh(g.bound_ibo, ibo_off, size_t{n} * ib);
        src = b->ptr + ibo_off;
    }
    if (!src) return;
    auto at = [&](uint32_t i) -> uint32_t {
        if (ib == 1) return src[i];
        if (ib == 2) { uint16_t v; __builtin_memcpy(&v, src + i * 2u, 2); return v; }
        uint32_t v; __builtin_memcpy(&v, src + i * 4u, 4); return v;
    };
    uint32_t lo = 0xffffffffu, hi = 0;
    // Index buffers keep the range of a scanned range until their data changes; client indices are scanned each time
    uint32_t cached_lo = 0, cached_hi = 0;
    const bool cached = g.bound_ibo && idx_range_find(g.bound_ibo, ibo_off, n, ib, cached_lo, cached_hi);
    // One loop per index type, without a size switch per index
    const RestartCut rc = restart_cut(ib);
    const bool restart = rc.on;
    const uint32_t cut = rc.index;
    auto range = [&](const auto* q) {
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t v = q[i];
            lo = v < lo ? v : lo, hi = v > hi ? v : hi;
        }
    };
#ifndef GL_STATE_VERIFY
    if (cached) {
        lo = cached_lo, hi = cached_hi;
    } else
#endif
    if (restart || ib == 1 || (reinterpret_cast<uintptr_t>(src) & (ib - 1u))) {
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t v = at(i);
            if (restart && v == cut) continue;
            lo = v < lo ? v : lo, hi = v > hi ? v : hi;
        }
    } else if (ib == 2) {
        range(reinterpret_cast<const uint16_t*>(src));
    } else {
        range(reinterpret_cast<const uint32_t*>(src));
    }
#ifdef GL_STATE_VERIFY
    if (cached && (lo != cached_lo || hi != cached_hi)) sg_verify_failed("index range", g.bound_ibo);
#endif
    if (g.bound_ibo && !cached) idx_range_store(g.bound_ibo, ibo_off, n, ib, lo, hi);
    if (lo > hi) return; // only restart indices
    // Vertices lo + bv .. hi + bv are fetched; the command's base vertex maps index lo to the first of them
    if (int64_t{lo} + g.base_vertex < 0 || int64_t{hi} + g.base_vertex > 0xffffffffll) return;
    const uint32_t bv = static_cast<uint32_t>(g.base_vertex);
    // Calls fn(first, count) for the indices between restart indices
    auto segments = [&](auto&& fn) {
        for (uint32_t i = 0, start = 0; i <= n; ++i)
            if (i == n || (restart && at(i) == cut)) fn(start, i - start), start = i + 1;
    };
    GlslState* st = S();
    abi::PipePrim prim;
    const bool native = native_prim(mode, prim);
    // Captured primitives are counted and placed one by one, so restart indices are resolved here, also next to
    // line loops of a single vertex, which are no primitive, and for patches, which not all hardware restarts
    bool lists = restart && ((g.xfb.recording() && !prims_unknown() && st->cap_pass != CapPass::kDraw) || mode == GL_PATCHES);
    if (restart && mode == GL_LINE_LOOP) segments([&](uint32_t, uint32_t k) { lists |= k == 1; });
    if (lists || !native) {
        Vec<uint32_t> seq, all;
        if (!seq.resize(n)) return set_err(GL_OUT_OF_MEMORY);
        bool ok = true;
        segments([&](uint32_t first, uint32_t k) {
            for (uint32_t i = 0; i < k; ++i) seq[i] = at(first + i) - lo;
            if (lists) ok = ok && append_list(mode, seq.data(), k, all, prim);
            else ok = ok && to_triangles(mode, seq.data(), k, st->idx) && all.append(st->idx.data(), st->idx.size());
        });
        if (!ok) return set_err(GL_OUT_OF_MEMORY);
        const uint32_t k = static_cast<uint32_t>(all.size());
        if (k && prepare(mode, lo + bv, hi + bv, k * 4u + 16u)) draw_indexed_stream(prim, all.data(), k, 4, 0, 0, hi - lo);
        return;
    }
    struct Prims { // of this draw only
        ~Prims() { S()->prims = 0; }
    } const prims_scope;
    if (restart) {
        segments([&](uint32_t, uint32_t k) { st->prims += prim_count(prim, k); });
        if (!st->prims) return;
    }
    const bool stream_ib = !g.bound_ibo || ib == 1;
    if (!prepare(mode, lo + bv, hi + bv, stream_ib ? n * (ib == 1 ? 2u : ib) + 16u : 0u)) return;
    const int32_t base = -static_cast<int32_t>(lo);
    if (stream_ib) return draw_indexed_stream(prim, src, n, ib, base, lo, hi, rc);
    const uint32_t h = mirror(g.bound_ibo, 0, 0);
    if (!h) return set_err(GL_OUT_OF_MEMORY);
    uint32_t w[7];
    hdr(w, GpuCmdOp::kPipeSetIndexBuffer, 6);
    w[1] = h, w[2] = ibo_off, w[3] = ib, w[4] = restart, w[5] = restart ? cut : 0u;
    emit(key_of(GpuCmdOp::kPipeSetIndexBuffer), w, 6);
    draw_indexed(prim, n, base, lo, hi);
}

// Front and back materials in kPvmSlots order, then both shininesses
void mat_snapshot(const GlMaterial& front, const GlMaterial& back, float* out) {
    const GlMaterial* m[2] = {&front, &back};
    for (uint32_t f = 0; f < 2; ++f) {
        cpy4(out + f * 16u, m[f]->amb), cpy4(out + f * 16u + 4u, m[f]->diff);
        cpy4(out + f * 16u + 8u, m[f]->spec), cpy4(out + f * 16u + 12u, m[f]->emis);
    }
    out[32] = front.shininess, out[33] = back.shininess;
}

void glsl_imm_begin(GLenum mode) {
    GlslState* st = S();
    if (st) st->points = point_faces(mode), st->quads = mode == GL_QUADS || mode == GL_QUAD_STRIP;
    ProgObj* p = active_prog();
    if (!st) return;
    st->imm_mode = mode;
    st->imm.clear();
    st->imm_edge.clear();
    st->imm_mat.clear();
    st->imm_mat_on = false;
    st->imm_edges_on = edge_flags_used(mode);
    st->imm_direct_join = false;
    st->imm_join_base = 0;
    st->imm_nlocs = 0;
    if (!p) return; // no program, no vertices
    each_input(p->prg, [st](const AttrIn& in) {
        if (st->imm_nlocs < kMaxAttribs) st->imm_locs[st->imm_nlocs++] = static_cast<uint8_t>(in.input);
    });
    if (!st->imm_nlocs) st->imm_locs[st->imm_nlocs++] = 0; // counts the vertices of a shader without inputs
    const GlContext& g = ctx();
    const auto& jn = st->joined;
    abi::PipePrim prim;
    const bool native = native_prim(mode, prim);
    const uint32_t per = !native || mode == GL_POINTS ? 1u : mode == GL_LINES ? 2u : mode == GL_TRIANGLES ? 3u
                       : mode == GL_LINES_ADJACENCY ? 4u : mode == GL_TRIANGLES_ADJACENCY ? 6u
                       : mode == GL_PATCHES ? g.patch_vertices : 0u;
    const bool writes = !st->wr_bufs.empty() || !st->wr_texs.empty();
    if (g.imm_pending && !g.xfb.recording() && per != 0u && !st->imm_edges_on && !writes &&
        !record_split(mode) && jn.prog == p && jn.prim == prim && jn.native == native &&
        jn.nlocs == st->imm_nlocs && !__builtin_memcmp(jn.locs, st->imm_locs, jn.nlocs) &&
        !__builtin_memcmp(jn.sg_gen, g.sg_gen, sizeof(jn.sg_gen)) &&
        jn.v.size() * sizeof(float) < (256u << 10)) {
        st->imm_direct_join = true;
        st->imm_join_base = jn.v.size();
    }
}

void glsl_imm_vertex(float x, float y, float z, float w) {
    GlslState* st = S();
    const uint32_t nlocs = st->imm_nlocs;
    Vec<float>& vbuf = st->imm_direct_join ? st->joined.v : st->imm;
    const size_t base = vbuf.size();
    if (!vbuf.resize(base + size_t{nlocs} * 4u)) return set_err(GL_OUT_OF_MEMORY);
    float* dst = vbuf.data() + base;
    const GlContext& g = ctx();
    const bool ff_only = !glsl_active() && !arb_active();
    for (uint32_t i = 0; i < nlocs; ++i, dst += 4u) {
        const uint32_t loc = st->imm_locs[i];
        if (loc == 0u) {
            set4(dst, x, y, z, w);
        } else if (ff_only) {
            if (loc == 3u) set4(dst, g.cur_r, g.cur_g, g.cur_b, g.cur_a);
            else if (loc >= 8u && loc - 8u < kMaxTexUnits) {
                const GlTexUnit& tu = g.tex_units[loc - 8u];
                set4(dst, tu.cur_u, tu.cur_v, tu.cur_r, tu.cur_q);
            } else if (loc == 2u) set4(dst, g.cur_nx, g.cur_ny, g.cur_nz, 1.0f);
            else if (loc == 4u) set4(dst, g.cur_sec_r, g.cur_sec_g, g.cur_sec_b, 1.0f);
            else if (loc == 5u) set4(dst, g.cur_fog_coord, 0.0f, 0.0f, 1.0f);
            else set4(dst, 0.0f, 0.0f, 0.0f, 1.0f);
        } else {
            Src s;
            attr_source(imm_input(loc), s, dst, false); // arrays do not apply inside Begin/End
        }
    }
    if (st->imm_mat_on) {
        float m[kPvmFloats];
        mat_snapshot(g.mat, g.mat_back, m);
        if (!st->imm_mat.append(m, kPvmFloats)) set_err(GL_OUT_OF_MEMORY);
    }
    if (st->imm_edges_on && !st->imm_edge.push(g.edge_flag ? 1u : 0u))
        set_err(GL_OUT_OF_MEMORY);
}

void glsl_imm_material() {
    GlslState* st = S();
    if (!st || st->imm_mat_on || glsl_active() || arb_active()) return;
    if (st->imm_direct_join) {
        const size_t cnt = st->joined.v.size() - st->imm_join_base;
        if (cnt && !st->imm.append(st->joined.v.data() + st->imm_join_base, cnt)) return set_err(GL_OUT_OF_MEMORY);
        (void)st->joined.v.resize(st->imm_join_base);
        st->imm_direct_join = false;
    }
    // Vertices so far keep the materials of glBegin
    const GlContext& g = ctx();
    const size_t n = st->imm_nlocs ? st->imm.size() / (st->imm_nlocs * 4u) : 0u;
    float m[kPvmFloats];
    mat_snapshot(g.mat_begin[0], g.mat_begin[1], m);
    for (size_t i = 0; i < n; ++i) st->imm_mat.append(m, kPvmFloats);
    st->imm_mat_on = true;
}

namespace {
// Switches a Begin/End primitive whose materials change between vertices to a program reading them per vertex
ProgObj* imm_material_program(ProgObj* p, uint32_t n) {
    GlslState* st = S();
    const GlContext& g = ctx();
    if (!st->imm_mat_on || glsl_active() || arb_active() || st->imm_mat.size() != size_t{n} * kPvmFloats) return p;
    float m0[kPvmFloats];
    mat_snapshot(g.mat_begin[0], g.mat_begin[1], m0);
    uint32_t pvm = 0;
    for (uint32_t v = 0; v < n; ++v) {
        const float* m = st->imm_mat.data() + size_t{v} * kPvmFloats;
        for (uint32_t s = 0; s < kPvmFloats; ++s)
            if (m[s] != m0[s]) pvm |= 1u << (s < 32u ? s / 4u : 8u);
    }
    uint32_t extra = 0;
    for (uint32_t s = 0; s < kPvmSlots; ++s) extra += pvm >> s & 1u;
    if (!pvm || st->imm_nlocs + extra > kMaxAttribs) return p;
    ProgObj* q = ff_resolve_program(0, pvm);
    if (!q) return p;
    // Interleave the material slots after each vertex's attributes
    const uint32_t old = st->imm_nlocs * 4u, stride = old + extra * 4u;
    Vec<float> out;
    if (!out.resize(size_t{n} * stride)) return p;
    for (uint32_t v = 0; v < n; ++v) {
        float* o = out.data() + size_t{v} * stride;
        const float* m = st->imm_mat.data() + size_t{v} * kPvmFloats;
        __builtin_memcpy(o, st->imm.data() + size_t{v} * old, old * sizeof(float));
        o += old;
        for (uint32_t s = 0; s < kPvmSlots; ++s) {
            if (!(pvm >> s & 1u)) continue;
            if (s < 8u) cpy4(o, m + s * 4u);
            else set4(o, m[32], m[33], 0.0f, 1.0f);
            o += 4;
        }
    }
    st->imm = static_cast<Vec<float>&&>(out);
    for (uint32_t s = 0; s < kPvmSlots; ++s)
        if (pvm >> s & 1u) st->imm_locs[st->imm_nlocs++] = kPvmLocs[s];
    return q;
}
} // namespace

namespace {
// Draws the joined primitives with the pipeline state already sent: interleaved float4 per active location, one
// vertex buffer slot per location
void imm_draw(const uint8_t* edges) {
    GlContext& g = ctx();
    GlslState* st = S();
    auto& jn = st->joined;
    g.imm_pending = false; // the commands below must not come back here
    const uint32_t n = jn.n, nlocs = jn.nlocs, nidx = static_cast<uint32_t>(jn.idx.size());
    if (!n || !(jn.native || nidx)) return jn.v.clear(), jn.idx.clear(), void(jn.n = 0);
    // Attributes equal for every vertex become current values; the others keep only the components that
    // differ from the fetch defaults (0, 0, 0, 1) somewhere
    const float* data = jn.v.data();
    const auto* udata = reinterpret_cast<const uint32_t*>(data);
    const size_t vstep = size_t{nlocs} * 4u;
    uint32_t comps[kMaxAttribs], sz = 0;
    bool same[kMaxAttribs], any = false;
    for (uint32_t i = 0; i < nlocs; ++i) {
        const uint32_t* p = udata + i * 4u;
        const uint32_t v0_0 = p[0], v0_1 = p[1], v0_2 = p[2], v0_3 = p[3];
        uint32_t diff = 0, set = jn.prog && attr_int(*jn.prog, jn.locs[i]) ? 8u : 0u; // integers stay whole
        uint32_t or0 = 0, or1 = 0, or2 = 0, or3 = 0;
        for (uint32_t v = 0; v < n; ++v, p += vstep) {
            const uint32_t q0 = p[0], q1 = p[1], q2 = p[2], q3 = p[3];
            diff |= (q0 ^ v0_0) | (q1 ^ v0_1) | (q2 ^ v0_2) | (q3 ^ v0_3);
            or0 |= q0;
            or1 |= q1;
            or2 |= q2;
            or3 |= (q3 ^ 0x3f800000u);
        }
        if (or0) set |= 1u;
        if (or1) set |= 2u;
        if (or2) set |= 4u;
        if (or3) set |= 8u;
        same[i] = !diff, comps[i] = set ? 32u - static_cast<uint32_t>(__builtin_clz(set)) : 0u;
        any |= !same[i];
    }
    if (!any) same[0] = false; // one array carries the vertex count
    uint32_t var_idx[kMaxAttribs], var_cnt = 0;
    for (uint32_t i = 0; i < nlocs; ++i) {
        if (!same[i] && !comps[i]) comps[i] = 1u;
        if (!same[i]) {
            sz += comps[i];
            var_idx[var_cnt++] = i;
        }
    }
    // 16-bit indices when every vertex fits
    const uint32_t ib = n <= 0x10000u ? 2u : 4u, stride = sz * 4u;
    const uint32_t vbytes = n * stride;
    bool ok = jn.native || ib == 4u || jn.idx16.resize(nidx);
    if (ok && !jn.native && ib == 2u) {
        uint16_t* idst = jn.idx16.data();
        const uint32_t* isrc = jn.idx.data();
        for (uint32_t i = 0; i < nidx; ++i) idst[i] = static_cast<uint16_t>(isrc[i]);
    }
    auto pack_into = [&](uint32_t* dst) {
        const uint32_t* row = udata;
        for (uint32_t v = 0; v < n; ++v, row += vstep) {
            for (uint32_t j = 0; j < var_cnt; ++j) {
                const uint32_t i = var_idx[j];
                const uint32_t* src = row + i * 4u;
                const uint32_t c = comps[i];
                dst[0] = src[0];
                if (c > 1u) dst[1] = src[1];
                if (c > 2u) dst[2] = src[2];
                if (c > 3u) dst[3] = src[3];
                dst += c;
            }
        }
    };
    if (!ok) set_err(GL_OUT_OF_MEMORY);
    if (ok && stream_reserve(vbytes + 16u + nidx * ib + 16u + (edges ? edge_bytes(n) : 0u))) {
        uint32_t off = 0;
        uint8_t* direct_dst = nullptr;
        if (stream_alloc_direct(vbytes, off, direct_dst)) {
            pack_into(reinterpret_cast<uint32_t*>(direct_dst));
        } else if (jn.packed.resize(size_t{n} * sz)) {
            pack_into(reinterpret_cast<uint32_t*>(jn.packed.data()));
            off = stream_put(jn.packed.data(), vbytes);
        } else {
            set_err(GL_OUT_OF_MEMORY);
            ok = false;
        }
        if (ok) {
        emit_edge_flags(edges, n);
        uint32_t w[2 + 4 * kMaxAttribs], na = 0, at = 0;
        for (uint32_t i = 0; i < nlocs; ++i) {
            const uint32_t loc = jn.locs[i];
            uint32_t v[6];
            if (same[i]) {
                hdr(v, GpuCmdOp::kPipeSetAttribValue, 6);
                v[1] = loc;
                __builtin_memcpy(v + 2, data + i * 4u, 16);
                emit(kKeyAttr + loc, v, 6);
                continue;
            }
            hdr(v, GpuCmdOp::kPipeSetVertexBuffer, 6);
            v[1] = loc, v[2] = st->stream_h, v[3] = off + at * 4u, v[4] = stride, v[5] = 0;
            emit(kKeyVb + loc, v, 6);
            const uint32_t fmt = static_cast<uint32_t>(jn.prog && attr_int(*jn.prog, loc) ? uint_fmt(comps[i]) : float_fmt(comps[i]));
            w[2 + na * 4] = loc, w[3 + na * 4] = loc, w[4 + na * 4] = fmt, w[5 + na * 4] = 0;
            ++na, at += comps[i];
        }
        hdr(w, GpuCmdOp::kPipeSetVertexAttribs, 2 + na * 4);
        w[1] = na;
        emit(key_of(GpuCmdOp::kPipeSetVertexAttribs), w, 2 + na * 4);
        const uint32_t instances = st->instances;
        st->instances = 1, st->first_vertex = 0;
        if (jn.native) {
            draw_vertices(jn.prim, 0, n);
        } else {
            draw_indexed_stream(abi::PipePrim::kTriangles, ib == 2u ? static_cast<const void*>(jn.idx16.data()) : jn.idx.data(),
                                nidx, ib, 0, 0, n - 1u);
        }
        st->instances = instances;
        }
    }
    jn.v.clear(), jn.idx.clear(), jn.n = 0;
}
} // namespace

// Compile only complete position/normal primitives. Adjacent filled quads
// and quad strips have the same raster state and share the usual triangulator.
// Vertex and index buffers are little endian on every host.
bool dl_mesh(DlBlock* block, size_t i, DlMesh& m, Vec<uint32_t>& data, Vec<uint16_t>& indices) {
    GLenum mode = block->ops[i].e0;
    if (mode < GL_TRIANGLES || mode > GL_QUAD_STRIP) return false;
    const bool quads = mode == GL_QUADS || mode == GL_QUAD_STRIP;
    const auto& g = ctx();
    m.initial[0] = g.cur_nx, m.initial[1] = g.cur_ny, m.initial[2] = g.cur_nz;
    const float* normal = nullptr;
    uint32_t vertices = 0;
    bool inherited = false;
    Vec<uint32_t> seq, tri;
    auto next = [&]() -> const DlOp* {
        if (++i == block->count) i = 0, block = block->next;
        return block ? &block->ops[i] : nullptr;
    };
    for (;;) {
        const DlOp* op;
        while ((op = next()) && op->kind != DlOpKind::kEnd) {
            if (op->kind == DlOpKind::kNormal3f) {
                normal = op->f;
                continue;
            }
            if (op->kind != DlOpKind::kVertex4f || vertices > UINT16_MAX) break;
            if (!normal) inherited = true;
            uint32_t v[7];
            for (unsigned k = 0; k < 4; ++k) v[k] = abi::cpu_to_le32(fbits(op->f[k]));
            for (unsigned k = 0; k < 3; ++k) v[4 + k] = abi::cpu_to_le32(fbits((normal ? normal : m.initial)[k]));
            if (!data.append(v, 7) || (quads && !seq.push(vertices))) return false;
            ++vertices;
        }
        // Keep the completed prefix so a later unsupported Begin does not
        // force every earlier Begin to rescan the rest of the list.
        if (!op || op->kind != DlOpKind::kEnd) {
            if (!m.end) return false;
            data.resize(m.vertices * 7);
            break;
        }
        m.vertices = vertices, m.inherited = inherited;
        m.end = block, m.last = i, m.normal = normal;
        if (!quads) break;
        if (!to_triangles(mode, seq.data(), seq.size(), tri)) return false;
        for (uint32_t index : tri)
            if (!indices.push(abi::cpu_to_le16(index))) return false;
        seq.clear();
        while ((op = next()) && op->kind == DlOpKind::kNormal3f) normal = op->f;
        if (!op || op->kind != DlOpKind::kBegin || (op->e0 != GL_QUADS && op->e0 != GL_QUAD_STRIP)) break;
        mode = op->e0;
    }
    m.indices = indices.size();
    if (!m.normal) {
        for (unsigned j = 0; j < m.vertices; ++j)
            for (unsigned k = 0; k < 4; ++k) data[j * 4 + k] = data[j * 7 + k];
        data.resize(m.vertices * 4);
    }
    return m.vertices >= 3 && (!quads || m.indices);
}

// glBegin already validated this draw and selected the current program.
// Keep all non-geometric inputs and shader constants live at playback.
bool glsl_draw_list(DlBlock*& block, size_t& i) {
    auto& g = ctx();
    auto* st = S();
    if (!st || fb_mode() || !ff_pipe_active() || arb_active() || !st->ff_cur || !st->imm_nlocs ||
        g.cond_discard || g.xfb.recording() || g.poly_mode_front != GL_FILL || g.poly_mode_back != GL_FILL ||
        (g.bound_fbo && g.dfb.status != GL_FRAMEBUFFER_COMPLETE)) return false;
    auto& blob = block->ops[i].blob;
    auto* m = static_cast<DlMesh*>(blob);
    if (!m) {
        Vec<uint32_t> vertices;
        Vec<uint16_t> indices;
        DlMesh run;
        if (!dl_mesh(block, i, run, vertices, indices)) return false;
        m = static_cast<DlMesh*>(usr::malloc(sizeof(DlMesh)));
        if (!m) return false;
        const uint32_t bytes = vertices.size() * 4;
        abi::DrmReq r{};
        r.flags = abi::kGemFlagBuffer;
        r.width = bytes + run.indices * 2;
        run.handle = gem_create(r);
        if (!run.handle || !buf_write(run.handle, 0, vertices.data(), bytes) ||
            (run.indices && !buf_write(run.handle, bytes, indices.data(), run.indices * 2))) {
            gem_close(run.handle);
            usr::free(m);
            return false;
        }
        *m = run;
        blob = m;
    }
    if (m->normal && m->inherited) {
        const float n[] = {g.cur_nx, g.cur_ny, g.cur_nz};
        if (__builtin_memcmp(n, m->initial, sizeof(n))) return false;
    }
    glsl_imm_flush();
    emit_program_state(*st->ff_cur);
    emit_edge_flags(nullptr, 0);
    const uint32_t stride = m->normal ? 28 : 16;
    uint32_t b[6];
    hdr(b, GpuCmdOp::kPipeSetVertexBuffer, 6);
    b[1] = 0, b[2] = m->handle, b[3] = 0, b[4] = stride, b[5] = 0;
    emit(kKeyVb, b, 6);
    uint32_t attrs[10], count = 0;
    for (unsigned j = 0; j < st->imm_nlocs; ++j) {
        const auto loc = st->imm_locs[j];
        const auto input = imm_input(loc);
        if (loc == 0 || (input.builtin && loc == 2 && m->normal)) {
            auto* a = attrs + 2 + 4 * count++;
            a[0] = loc, a[1] = 0, a[2] = static_cast<uint32_t>(float_fmt(loc ? 3 : 4)), a[3] = loc ? 16 : 0;
        } else {
            Src s;
            float cur[4];
            attr_source(input, s, cur, false);
            hdr(b, GpuCmdOp::kPipeSetAttribValue, 6);
            b[1] = loc;
            __builtin_memcpy(b + 2, cur, 16);
            emit(kKeyAttr + loc, b, 6);
        }
    }
    hdr(attrs, GpuCmdOp::kPipeSetVertexAttribs, 2 + 4 * count);
    attrs[1] = count;
    emit(key_of(GpuCmdOp::kPipeSetVertexAttribs), attrs, 2 + 4 * count);
    const auto instances = st->instances;
    st->instances = 1, st->first_vertex = 0;
    if (m->indices) {
        hdr(b, GpuCmdOp::kPipeSetIndexBuffer, 6);
        b[1] = m->handle, b[2] = m->vertices * stride, b[3] = 2, b[4] = b[5] = 0;
        emit(key_of(GpuCmdOp::kPipeSetIndexBuffer), b, 6);
        draw_indexed(abi::PipePrim::kTriangles, m->indices, 0, 0, m->vertices - 1);
    } else {
        abi::PipePrim prim;
        native_prim(g.begin_mode, prim);
        draw_vertices(prim, 0, m->vertices);
    }
    st->instances = instances;
    if (m->normal) glNormal3f(m->normal[0], m->normal[1], m->normal[2]);
    block = m->end, i = m->last;
    return true;
}

void glsl_imm_end() {
    GlContext& g = ctx();
    GlslState* st = S();
    auto& jn = st->joined;
    // The program resolved at glBegin (a combined GLSL and ARB program is kept in ff_cur)
    ProgObj* p = glsl_active() && !(st->ff_cur && st->ff_cur->mix_src == st->cur) ? st->cur : st->ff_cur;
    if (st->imm_direct_join) {
        st->imm_direct_join = false;
        const size_t floats = jn.v.size() - st->imm_join_base;
        const uint32_t n = st->imm_nlocs ? static_cast<uint32_t>(floats / (st->imm_nlocs * 4u)) : 0u;
        const uint32_t stride = st->imm_nlocs * 16u;
        abi::PipePrim prim;
        const bool native = native_prim(st->imm_mode, prim);
        const uint32_t per = !native || st->imm_mode == GL_POINTS ? 1u : st->imm_mode == GL_LINES ? 2u : st->imm_mode == GL_TRIANGLES ? 3u
                           : st->imm_mode == GL_LINES_ADJACENCY ? 4u : st->imm_mode == GL_TRIANGLES_ADJACENCY ? 6u
                           : st->imm_mode == GL_PATCHES ? g.patch_vertices : 0u;
        const uint32_t used = per ? n - n % per : n;
        const bool fb_ok = !g.cond_discard && (!g.bound_fbo || g.dfb.status == GL_FRAMEBUFFER_COMPLETE);
        constexpr uint32_t kMaxJoinedBytes = 256u << 10;
        if (p == jn.prog && n && g.ready && fb_ok && !st->imm_mat_on &&
            (native || build_tris(st->imm_mode, nullptr, n)) &&
            (jn.n + used) * stride <= kMaxJoinedBytes) {
            if (used < n) (void)jn.v.resize(st->imm_join_base + size_t{used} * st->imm_nlocs * 4u);
            const size_t old_idx = jn.idx.size();
            bool ok = true;
            if (!native) ok = jn.idx.append(st->idx.data(), st->idx.size());
            if (!ok) {
                jn.v.clear(), jn.idx.clear(), jn.n = 0, g.imm_pending = false;
                return set_err(GL_OUT_OF_MEMORY);
            }
            for (size_t i = old_idx; i < jn.idx.size(); ++i) jn.idx[i] += jn.n;
            jn.n += used;
            return;
        }
        // Fallback: move directly-appended vertices into st->imm and run the full path.
        if (floats && !st->imm.append(jn.v.data() + st->imm_join_base, floats)) {
            (void)jn.v.resize(st->imm_join_base);
            return set_err(GL_OUT_OF_MEMORY);
        }
        (void)jn.v.resize(st->imm_join_base);
    }
    if (!p) { st->imm.clear(); return; }
    const uint32_t n = st->imm_nlocs ? static_cast<uint32_t>(st->imm.size() / (st->imm_nlocs * 4u)) : 0u;
    if (record_split(st->imm_mode)) {
        Vec<float> verts;
        if (!verts.append(st->imm.data(), st->imm.size())) return set_err(GL_OUT_OF_MEMORY);
        return record_passes([&] {
            st->imm.clear();
            if (st->imm.append(verts.data(), verts.size())) glsl_imm_end();
        });
    }
    p = imm_material_program(p, n);
    st->imm_mat.clear();
    st->imm_mat_on = false;
    const uint32_t stride = st->imm_nlocs * 16u;
    abi::PipePrim prim;
    const bool native = native_prim(st->imm_mode, prim);
    const bool fb_ok = !g.cond_discard && (!g.bound_fbo || g.dfb.status == GL_FRAMEBUFFER_COMPLETE);
    if (!n || !g.ready || !fb_ok || (!native && !build_tris(st->imm_mode, nullptr, n))) { st->imm.clear(); return; }
    const bool edges = edge_flags_used(st->imm_mode) && st->imm_edge.size() == n;
    // Vertices per primitive of independent ones
    const uint32_t per = !native || st->imm_mode == GL_POINTS ? 1u : st->imm_mode == GL_LINES ? 2u : st->imm_mode == GL_TRIANGLES ? 3u
                       : st->imm_mode == GL_LINES_ADJACENCY ? 4u : st->imm_mode == GL_TRIANGLES_ADJACENCY ? 6u : st->imm_mode == GL_PATCHES ? g.patch_vertices : 0u;
    const bool list = per != 0u;
    // An incomplete last line or triangle must not take vertices of the next primitive
    const uint32_t used = list ? n - n % per : n;
    emit_program_state(*p); // draws the joined primitives first when the state differs
    const bool writes = !st->wr_bufs.empty() || !st->wr_texs.empty(); // drawn at once, the next command may read it
    constexpr uint32_t kMaxJoinedBytes = 256u << 10;
    const bool join = g.imm_pending && !g.xfb.recording() && list && !edges && jn.prog == p && jn.prim == prim && jn.native == native && !writes &&
                      jn.nlocs == st->imm_nlocs && !__builtin_memcmp(jn.locs, st->imm_locs, jn.nlocs) &&
                      (jn.n + used) * stride <= kMaxJoinedBytes;
    if (!join) glsl_imm_flush();
    const size_t old_idx = jn.idx.size();
    bool ok = true;
    if (!join && used == n && jn.v.empty()) {
        jn.v.swap(st->imm);
    } else {
        ok = jn.v.append(st->imm.data(), size_t{used} * st->imm_nlocs * 4u);
    }
    if (!native) {
        if (!join && jn.idx.empty()) jn.idx.swap(st->idx);
        else ok = ok && jn.idx.append(st->idx.data(), st->idx.size());
    }
    st->imm.clear();
    if (!ok) {
        jn.v.clear(), jn.idx.clear(), jn.n = 0, g.imm_pending = false;
        return set_err(GL_OUT_OF_MEMORY);
    }
    for (size_t i = old_idx; i < jn.idx.size(); ++i) jn.idx[i] += jn.n;
    jn.prog = p, jn.prim = prim, jn.native = native, jn.nlocs = st->imm_nlocs, jn.n += used;
    __builtin_memcpy(jn.locs, st->imm_locs, jn.nlocs);
    __builtin_memcpy(jn.sg_gen, g.sg_gen, sizeof(jn.sg_gen));
    g.imm_pending = jn.n != 0;
    if (!list || edges || writes) imm_draw(edges ? st->imm_edge.data() : nullptr);
    st->imm_edge.clear();
}

void glsl_imm_flush() {
    if (ctx().imm_pending) imm_draw(nullptr);
}

void glsl_vertex_attrib(GLuint index) {
    GlContext& g = ctx();
    float v[4];
    __builtin_memcpy(v, g.attr_cur[0], 16);
    if (index == 0 && g.in_begin && fb_mode())
        fb_vertex(v[0], v[1], v[2], v[3]);
    else if (index == 0 && g.in_begin && (glsl_active() || arb_active()))
        glsl_imm_vertex(v[0], v[1], v[2], v[3]);
    else if (index == 0 && g.in_begin) { // the same as glVertex, which a list being compiled already has
        const uint32_t rec = g.rec_list_id;
        g.rec_list_id = 0u;
        glVertex4f(v[0], v[1], v[2], v[3]);
        g.rec_list_id = rec;
    }
}

namespace {
void tex_pipe_free(GlTexture& t) {
    state_changed(kSgTexObj);
    if (!t.pipe_handle) return;
    bool last = true;
    for (size_t i = 0; t.shared && i < S()->shared.size(); ++i) {
        Vec<SharedImages>& v = S()->shared;
        if (v[i].handle != t.pipe_handle) continue;
        if ((last = !--v[i].users)) v[i] = v.back(), v.pop();
        break;
    }
    if (last) gem_close(t.pipe_handle);
    t.shared = false, t.view_level = t.view_layer = 0u;
    t.pipe_handle = t.pipe_levels = t.pipe_defined = 0;
    t.pipe_w = t.pipe_h = t.pipe_d = 0, t.pipe_fmt = abi::PipeFmt::kNone;
}

const TexImage* tex_image_find(uint32_t serial, uint32_t level, uint32_t face) {
    for (const TexImage& ti : S()->tex_images)
        if (ti.serial == serial && ti.level == level && ti.face == face) return &ti;
    return nullptr;
}

void tex_image_remove(size_t i) {
    Vec<TexImage>& v = S()->tex_images;
    v[i] = v.back();
    v.pop();
}

void tex_image_drop(uint32_t serial, uint32_t level, uint32_t face) {
    Vec<TexImage>& v = S()->tex_images;
    for (size_t i = 0; i < v.size(); ++i)
        if (v[i].serial == serial && v[i].level == level && v[i].face == face) {
            gem_close(v[i].handle);
            return tex_image_remove(i);
        }
}

// One-level pipe texture holding mip `level` of t (of one cube face) on its own
uint32_t tex_image_store(const GlTexture& t, uint32_t level, uint32_t w, uint32_t h, uint32_t d, uint32_t face) {
    tex_image_drop(t.serial, level, face);
    const abi::PipeFmt fmt = tex_store_fmt(t);
    abi::DrmReq r{};
    r.flags = abi::kGemFlagTexture, r.x = abi::kTexUseSampled;
    r.width = w, r.height = h, r.fmt = static_cast<uint32_t>(fmt), r.levels = 1, r.depth = d;
    const abi::PipeTexTarget tgt = pipe_target(t.target);
    r.target = static_cast<uint32_t>(tgt == abi::PipeTexTarget::kCube ? abi::PipeTexTarget::k2D : tgt);
    const uint32_t h_ = gem_create(r);
    if (!h_) return set_err(GL_OUT_OF_MEMORY), 0;
    if (!S()->tex_images.push(TexImage{t.serial, level, h_, w, h, d, fmt, face})) {
        gem_close(h_);
        set_err(GL_OUT_OF_MEMORY);
        return 0;
    }
    return h_;
}

// Separately stored images that fit the (re)defined mip chain are copied in, like Mesa's st_finalize_texture
void tex_images_adopt(GlTexture& t) {
    state_changed(kSgTexObj);
    Vec<TexImage>& v = S()->tex_images;
    for (size_t i = 0; i < v.size();) {
        const TexImage& ti = v[i];
        const uint32_t l = ti.level;
        const uint32_t lw = t.pipe_w >> l ? t.pipe_w >> l : 1u, lh = t.pipe_h >> l ? t.pipe_h >> l : 1u;
        const uint32_t ld = tex_slices(t, t.pipe_d, l);
        if (ti.serial != t.serial || l >= t.pipe_levels || ti.w != lw || ti.h != lh || ti.d != ld || ti.fmt != t.pipe_fmt) {
            ++i;
            continue;
        }
        const int32_t r[4] = {0, 0, static_cast<int32_t>(lw), static_cast<int32_t>(lh)};
        const uint32_t clip[4] = {0u, 0u, lw, lh};
        const uint32_t mask = fmt_is_ds(ti.fmt) ? abi::kPipeBlitDepth | abi::kPipeBlitStencil : abi::kPipeBlitColor;
        for (uint32_t z = 0; z < ld; ++z)
            glsl_blit(t.pipe_handle, l, ti.handle, 0u, r, r, clip, mask, false, ti.face < kCubeFaces ? ti.face : z, z);
        tex_mark_defined(t, ti.face, l);
        gem_close(ti.handle);
        tex_image_remove(i);
    }
    const DynArray<GlCompImage>& c = ctx().comp_images;
    for (size_t i = 0; i < c.count; ++i)
        if (c[i].serial == t.serial && !(tex_levels(t, c[i].face) >> c[i].level & 1u)) glsl_comp_load(t, c[i]);
}
void tex_upload(const GlTexture& t, uint32_t dst, uint32_t dst_level, uint32_t z, uint32_t x, uint32_t y, uint32_t w,
                uint32_t h, uint32_t img_w, GLenum format, GLenum type, const void* pixels, bool use_pixel_store,
                uint32_t d);

} // namespace

abi::PipeFmt tex_pipe_fmt(const GlTexture& t) {
    // Compressed chains where the pipe samples them, else their decoded texels
    if (const abi::PipeFmt f = comp_store_fmt(comp_fmt(static_cast<GLint>(t.ifmt))); f != abi::PipeFmt::kNone) return f;
    const abi::PipeFmt f = tex_store_fmt(t);
    return !t.rgba ? f : f == kColorFmt ? abi::PipeFmt::kR8G8B8A8Unorm : f == kSrgbFmt ? abi::PipeFmt::kR8G8B8A8Srgb : f;
}

namespace {

// Full mip chain pipe texture with level 0 of w x h x d (1D, 2D and 3D targets)
bool tex_pipe_alloc(GlTexture& t, uint32_t w, uint32_t h, uint32_t d) {
    state_changed(kSgTexObj);
    flush_tris();
    uint32_t levels = 1;
    while ((w >> levels) || (h >> levels) || (t.target == GL_TEXTURE_3D && (d >> levels))) ++levels;
    const abi::PipeFmt fmt = tex_pipe_fmt(t);
    abi::DrmReq r{};
    r.flags = abi::kGemFlagTexture, r.x = abi::kTexUseSampled;
    r.width = w, r.height = h, r.fmt = static_cast<uint32_t>(fmt), r.levels = levels, r.depth = d;
    r.target = static_cast<uint32_t>(pipe_target(t.target));
    t.pipe_handle = gem_create(r);
    if (!t.pipe_handle) return set_err(GL_OUT_OF_MEMORY), false;
    t.pipe_levels = levels, t.pipe_fmt = fmt;
    t.pipe_w = w, t.pipe_h = h, t.pipe_d = d;
    t.width = w, t.height = h, t.depth = d;
    t.pipe_defined = 0u;
    return true;
}

// Levels of the complete mip chain
uint32_t chain_levels(const GlTexture& t) {
    if (t.storage_levels) return t.storage_levels;
    uint32_t n = 1;
    while (!t.samples && t.target != GL_TEXTURE_RECTANGLE &&
           ((t.pipe_w >> n) || (t.pipe_h >> n) || (t.target == GL_TEXTURE_3D && (t.pipe_d >> n)))) ++n;
    return n;
}

// Storage of level 0 alone is enough while nothing asks for mipmaps, like Mesa's guess in st_AllocTextureImageBuffer
bool one_level_enough(const GlTexture& t) {
    if ((t.min_filter != GL_NEAREST && t.min_filter != GL_LINEAR) || t.auto_mips || t.storage_levels || comp_fmt(static_cast<GLint>(t.ifmt)) != abi::PipeFmt::kNone) return false;
    for (const TexImage& ti : S()->tex_images)
        if (ti.serial == t.serial && ti.level) return false;
    const DynArray<GlCompImage>& c = ctx().comp_images;
    for (size_t i = 0; i < c.count; ++i)
        if (c[i].serial == t.serial) return false;
    return true;
}

// Replaces single-level storage by the whole chain once another level is needed
void tex_pipe_grow(GlTexture& t) {
    const uint32_t levels = chain_levels(t);
    if (!t.pipe_handle || t.pipe_levels >= levels) return;
    state_changed(kSgTexObj);
    flush_tris();
    abi::DrmReq r{};
    r.flags = abi::kGemFlagTexture, r.x = abi::kTexUseSampled;
    r.width = t.pipe_w, r.height = t.pipe_h, r.depth = t.pipe_d, r.levels = levels;
    r.fmt = static_cast<uint32_t>(t.pipe_fmt), r.target = static_cast<uint32_t>(pipe_target(t.target));
    const uint32_t h = gem_create(r);
    if (!h) return set_err(GL_OUT_OF_MEMORY);
    const int32_t rc[4] = {0, 0, static_cast<int32_t>(t.pipe_w), static_cast<int32_t>(t.pipe_h)};
    const uint32_t clip[4] = {0u, 0u, t.pipe_w, t.pipe_h};
    const uint32_t mask = fmt_is_ds(t.pipe_fmt) ? abi::kPipeBlitDepth | abi::kPipeBlitStencil : abi::kPipeBlitColor;
    for (uint32_t z = 0; z < t.pipe_d; ++z) glsl_blit(h, 0u, t.pipe_handle, 0u, rc, rc, clip, mask, false, z, z);
    gem_close(t.pipe_handle);
    t.pipe_handle = h, t.pipe_levels = levels;
    fb_tex_moved(t);
}

// Moves the defined levels of the pipe texture into separate images and frees it
void tex_pipe_evict(GlTexture& t) {
    state_changed(kSgTexObj);
    for (uint32_t l = 0; l < t.pipe_levels; ++l) {
        if (!(t.pipe_defined >> l & 1u) || comp_find(t, l, kCubeFaces)) continue;
        const uint32_t lw = t.pipe_w >> l ? t.pipe_w >> l : 1u, lh = t.pipe_h >> l ? t.pipe_h >> l : 1u;
        const uint32_t ld = tex_slices(t, t.pipe_d, l);
        const uint32_t h = tex_image_store(t, l, lw, lh, ld, kCubeFaces);
        if (!h) continue;
        const int32_t r[4] = {0, 0, static_cast<int32_t>(lw), static_cast<int32_t>(lh)};
        const uint32_t clip[4] = {0u, 0u, lw, lh};
        const uint32_t mask = fmt_is_ds(t.pipe_fmt) ? abi::kPipeBlitDepth | abi::kPipeBlitStencil : abi::kPipeBlitColor;
        for (uint32_t z = 0; z < ld; ++z) glsl_blit(h, 0u, t.pipe_handle, l, r, r, clip, mask, false, z, z);
    }
    tex_pipe_free(t);
}
} // namespace

// The base level image is in the pipe texture. A base level other than 0 sizes a new pipe texture from its
// image when needed, like Mesa's st_finalize_texture.
bool glsl_tex_base_ready(GlTexture& t) {
    const uint32_t b = t.base_level > 0 && t.base_level < 32 ? static_cast<uint32_t>(t.base_level) : 0u;
    if (t.pipe_handle && (t.pipe_defined >> b & 1u)) return true;
    // Cube maps and rectangle textures keep their level 0 sized chain
    if (!b || !S() || t.target == GL_TEXTURE_CUBE_MAP || t.target == GL_TEXTURE_RECTANGLE) return false;
    const TexImage* ti = tex_image_find(t.serial, b, kCubeFaces);
    TexImage comp{};
    if (const GlCompImage* im = comp_find(t, b, kCubeFaces)) {
        t.ifmt = im->ifmt, t.base_fmt = base_internal_format(static_cast<GLint>(im->ifmt));
        comp = TexImage{t.serial, b, 0u, im->w, im->h, im->d, tex_pipe_fmt(t), kCubeFaces}, ti = &comp;
    }
    if (!ti || ti->fmt != tex_pipe_fmt(t)) return false;
    const bool is3d = t.target == GL_TEXTURE_3D;
    uint32_t w = ti->w > 1 ? ti->w << b : 1u, h = ti->h > 1 ? ti->h << b : 1u;
    const uint32_t d = tex_layered(t) ? ti->d : is3d && ti->d > 1 ? ti->d << b : 1u;
    if (w == 1 && h == 1 && (d == 1 || !is3d)) w <<= b;
    const uint32_t max_tex = is3d ? 0u : ctx().pipe_caps.max_tex_size;
    if (max_tex && (w > max_tex || h > max_tex)) return false;
    if (t.pipe_handle) tex_pipe_evict(t);
    if (!tex_pipe_alloc(t, w, h, d)) return false;
    tex_images_adopt(t);
    fb_tex_moved(t);
    return (t.pipe_defined >> b & 1u) != 0u;
}

bool glsl_tex_complete(GlTexture& t, const GlSampling& s) {
    if (!glsl_tex_base_ready(t)) return false;
    if (t.samples) return true; // fetched without filters
    // Integer texels and stencil do not filter (EXT_texture_integer, section 3.8.10)
    if ((fmt_is_int(t.pipe_fmt) || tex_stencil_view(t)) && (s.mag_filter != GL_NEAREST || (s.min_filter != GL_NEAREST && s.min_filter != GL_NEAREST_MIPMAP_NEAREST)))
        return false;
    if (s.min_filter == GL_NEAREST || s.min_filter == GL_LINEAR) return true;
    const uint32_t base = t.base_level > 0 ? static_cast<uint32_t>(t.base_level) : 0u;
    if (t.max_level < static_cast<int32_t>(base)) return false;
    // q: the smaller of the chain's last level and GL_TEXTURE_MAX_LEVEL; defined levels match the base size
    const uint32_t top = chain_levels(t) - 1u;
    const uint32_t q = static_cast<int32_t>(top) < t.max_level ? top : static_cast<uint32_t>(t.max_level);
    for (uint32_t l = base; l <= q; ++l)
        if (l >= 32u || !(t.pipe_defined >> l & 1u)) return false;
    return true;
}

void glsl_tex_image(GlTexture& t, uint32_t level, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t img_w,
                    GLenum format, GLenum type, const void* pixels, bool define, bool use_pixel_store, uint32_t z,
                    uint32_t d) {
    state_changed(kSgTexObj);
    GlContext& g = ctx();
    if (!g.glsl || level >= 32u || !w || !h || !d) return;
    const bool is3d = t.target == GL_TEXTURE_3D, sliced = is3d || tex_layered(t);
    // Cube maps: z selects the face, each specified on its own
    const uint32_t face = t.target == GL_TEXTURE_CUBE_MAP ? z : kCubeFaces;
    if (define) comp_drop(t.serial, level, face);
    if (define && level == 0) {
        // Depth textures keep their depth for comparisons; colour images are stored as B8G8R8A8 or their blocks
        const abi::PipeFmt fmt = tex_pipe_fmt(t);
        const uint32_t dd = sliced ? d : face < kCubeFaces ? kCubeFaces : 1u;
        // A cube face of another size than the faces already in the chain is kept apart (cube incomplete)
        bool other = false;
        for (uint32_t f = 0; f < kCubeFaces && face < kCubeFaces; ++f) other |= f != face && (t.face_defined[f] & 1u);
        if (other && t.pipe_handle && (t.pipe_w != w || t.pipe_h != h || t.pipe_fmt != fmt)) {
            t.face_defined[face] = 0u;
            cube_update(t);
            if (comp_fmt(static_cast<GLint>(t.ifmt)) != abi::PipeFmt::kNone) return;
            const uint32_t dst = tex_image_store(t, 0u, w, h, 1u, face);
            if (dst && pixels) tex_upload(t, dst, 0u, 0u, x, y, w, h, img_w, format, type, pixels, use_pixel_store, 1u);
            return;
        }
        if (face < kCubeFaces) tex_image_drop(t.serial, 0u, face);
        uint32_t levels = 1;
        const bool mips = t.target != GL_TEXTURE_RECTANGLE;
        while (mips && ((w >> levels) || (h >> levels) || (is3d && (dd >> levels)))) ++levels;
        if (t.storage_levels) levels = t.storage_levels;
        else if (one_level_enough(t)) levels = 1;
        const uint32_t max_tex = g.pipe_caps.max_tex_size;
        if (max_tex && (w > max_tex || h > max_tex || dd > max_tex)) return;
        if (!t.pipe_handle || t.pipe_w != w || t.pipe_h != h || t.pipe_d != dd || t.pipe_fmt != fmt) {
            flush_tris();
            tex_pipe_free(t);
            const abi::PipeTexTarget tgt = pipe_target(t.target);
            abi::DrmReq r{};
            r.flags = abi::kGemFlagTexture, r.x = abi::kTexUseSampled;
            r.width = w, r.height = h, r.fmt = static_cast<uint32_t>(fmt);
            r.levels = levels, r.depth = dd, r.target = static_cast<uint32_t>(tgt);
            t.pipe_handle = gem_create(r);
            if (!t.pipe_handle) return set_err(GL_OUT_OF_MEMORY);
            t.pipe_levels = levels, t.pipe_fmt = fmt;
            t.pipe_w = w, t.pipe_h = h, t.pipe_d = dd;
            t.width = w, t.height = h, t.depth = dd;
            t.pipe_defined = 0u;
            for (uint32_t f = 0; f < kCubeFaces; ++f) t.face_defined[f] = 0u;
        }
        tex_mark_defined(t, face, 0u);
        tex_images_adopt(t);
    }
    uint32_t dst = t.pipe_handle, dst_level = level;
    // A cube face kept apart from the chain at level 0 (another size or format) is updated in its own image
    if (!define && level == 0 && face < kCubeFaces && !(tex_levels(t, face) & 1u)) {
        if (const TexImage* ti = tex_image_find(t.serial, 0u, face)) dst = ti->handle;
    }
    if (level > 0) {
        const uint32_t lw = t.width >> level ? t.width >> level : 1u, lh = t.height >> level ? t.height >> level : 1u;
        const uint32_t ld = tex_slices(t, t.depth, level);
        const bool same = w == lw && h == lh && (!sliced || d == ld);
        if (define && same && level < chain_levels(t)) tex_pipe_grow(t), dst = t.pipe_handle;
        const bool fits = t.pipe_handle && level < t.pipe_levels && same && !gpu::bc::block_bytes(t.pipe_fmt);
        if (define && fits) {
            tex_image_drop(t.serial, level, face);
            tex_mark_defined(t, face, level);
        } else if (define) {
            dst = tex_image_store(t, level, w, h, sliced ? d : 1u, face), dst_level = 0;
        } else if (const TexImage* ti = tex_image_find(t.serial, level, face)) {
            dst = ti->handle, dst_level = 0;
        } else if (!(tex_levels(t, face) >> level & 1u)) {
            return;
        }
    }
    // Separately stored cube faces are single images
    if (face < kCubeFaces && dst != t.pipe_handle) z = 0;
    if (!pixels || !dst || (dst == t.pipe_handle && level >= t.pipe_levels)) return;
    tex_upload(t, dst, dst_level, z, x, y, w, h, img_w, format, type, pixels, use_pixel_store, d);
}

// Storage of a multisampled texture, whose contents come from rendering
bool glsl_tex_image_ms(GlTexture& t, uint32_t w, uint32_t h, uint32_t d, uint32_t samples) {
    if (!ctx().glsl) return false;
    flush_tris();
    tex_pipe_free(t);
    t.pipe_levels = t.pipe_defined = 0u;
    t.width = t.pipe_w = w, t.height = t.pipe_h = h, t.depth = t.pipe_d = d, t.samples = samples;
    if (!w || !h || !d) return true;
    t.pipe_fmt = tex_pipe_fmt(t);
    abi::DrmReq r{};
    r.flags = abi::kGemFlagTexture, r.x = abi::kTexUseSampled | abi::kTexUseTarget;
    r.width = w, r.height = h, r.depth = d, r.levels = 1u, r.pitch = samples;
    r.fmt = static_cast<uint32_t>(t.pipe_fmt), r.target = static_cast<uint32_t>(pipe_target(t.target));
    t.pipe_handle = gem_create(r);
    if (!t.pipe_handle) return t.width = t.height = t.depth = t.samples = 0u, false;
    t.pipe_levels = t.pipe_defined = 1u;
    return true;
}

bool tex_place(const GlTexture& t, uint32_t level, uint32_t face, TexPlace& o) {
    if (level < 32u && t.pipe_handle && tex_levels(t, face) >> level & 1u) {
        auto dim = [level](uint32_t v) { return v >> level ? v >> level : 1u; };
        return o = {t.pipe_handle, t.view_level + level, dim(t.width), dim(t.height), tex_slices(t, t.depth, level), t.pipe_fmt, false,
                    t.view_layer, tex_view_fmt(t)}, true;
    }
    o = {0u, 0u, 0u, 0u, 1u, tex_pipe_fmt(t), true, 0u, abi::PipeFmt::kNone};
    return (o.handle = glsl_tex_stored(t, level, face, o.w, o.h, o.d)) != 0u;
}

// Stores the colours of a shared image in RGBA order, the one in which other 32-bit formats see the bits GL defines
static uint32_t rgba_copy(abi::DrmReq& r, uint32_t old) {
    const auto fmt = static_cast<abi::PipeFmt>(r.fmt) == kSrgbFmt ? abi::PipeFmt::kR8G8B8A8Srgb : abi::PipeFmt::kR8G8B8A8Unorm;
    r.fmt = static_cast<uint32_t>(fmt);
    const uint32_t h = gem_create(r);
    if (!h) return set_err(GL_OUT_OF_MEMORY), 0u;
    const bool is3d = r.target == static_cast<uint32_t>(abi::PipeTexTarget::k3D);
    for (uint32_t l = 0; l < r.levels; ++l) {
        const uint32_t w = r.width >> l ? r.width >> l : 1u, lh = r.height >> l ? r.height >> l : 1u;
        const uint32_t d = !is3d ? r.depth : r.depth >> l ? r.depth >> l : 1u;
        const int32_t rc[4] = {0, 0, static_cast<int32_t>(w), static_cast<int32_t>(lh)};
        const uint32_t clip[4] = {0u, 0u, w, lh};
        for (uint32_t z = 0; z < d; ++z)
            glsl_blit(h, l, old, l, rc, rc, clip, abi::kPipeBlitColor, false, z, z, abi::PipeFmt::kR8G8B8A8Unorm, kColorFmt);
    }
    return h;
}

static bool shared_to_rgba(SharedImages& s) {
    const uint32_t old = s.handle, h = rgba_copy(s.req, old);
    if (!h) return false;
    gem_close(old);
    s.handle = h;
    DynArray<GlTexture>& v = ctx().textures;
    for (size_t i = 0; i < v.count; ++i) {
        GlTexture& t = v[i];
        if (!t.allocated || t.pipe_handle != old) continue;
        t.pipe_handle = h, t.pipe_fmt = t.pipe_fmt == kSrgbFmt ? abi::PipeFmt::kR8G8B8A8Srgb : abi::PipeFmt::kR8G8B8A8Unorm;
        tex_changed(t);
    }
    return true;
}

// Colours of a texture image units refer to; images stored apart from the chain follow
bool glsl_tex_to_rgba(GlTexture& t) {
    auto bgra = [](abi::PipeFmt f) { return f == kColorFmt || f == kSrgbFmt; };
    GlslState* st = S();
    if (!t.rgba || !bgra(t.pipe_fmt) || !t.pipe_handle) return true;
    if (t.shared) {
        for (SharedImages& s : st->shared)
            if (s.handle == t.pipe_handle) return shared_to_rgba(s);
        return false;
    }
    abi::DrmReq r{};
    r.flags = abi::kGemFlagTexture;
    r.width = t.pipe_w, r.height = t.pipe_h, r.depth = t.pipe_d, r.levels = t.pipe_levels, r.pitch = t.samples;
    r.fmt = static_cast<uint32_t>(t.pipe_fmt), r.target = static_cast<uint32_t>(pipe_target(t.target));
    const uint32_t h = rgba_copy(r, t.pipe_handle);
    if (!h) return false;
    gem_close(t.pipe_handle);
    t.pipe_handle = h, t.pipe_fmt = static_cast<abi::PipeFmt>(r.fmt);
    for (TexImage& ti : st->tex_images) {
        if (ti.serial != t.serial || !bgra(ti.fmt)) continue;
        abi::DrmReq q{};
        q.flags = abi::kGemFlagTexture;
        q.width = ti.w, q.height = ti.h, q.depth = ti.d, q.levels = 1u;
        q.fmt = static_cast<uint32_t>(ti.fmt), q.target = static_cast<uint32_t>(ti.face < kCubeFaces ? abi::PipeTexTarget::k2D : pipe_target(t.target));
        if (const uint32_t n = rgba_copy(q, ti.handle)) gem_close(ti.handle), ti.handle = n, ti.fmt = static_cast<abi::PipeFmt>(q.fmt);
    }
    tex_changed(t);
    return true;
}

void glsl_tex_undefine(GlTexture& t, uint32_t level, uint32_t face) {
    if (!t.width) return;
    flush_tris();
    tex_resolve(t);
    if (face >= kCubeFaces) t.pipe_defined &= ~(1u << level);
    tex_image_drop(t.serial, level, face);
    comp_drop(t.serial, level, face);
    ctx().state_dirty = true;
    tex_changed(t);
}

bool glsl_tex_view(GlTexture& t, GlTexture& v, const ViewRange& r) {
    state_changed(kSgTexObj);
    flush_tris();
    Vec<SharedImages>& all = S()->shared;
    size_t i = 0;
    while (t.shared && i < all.size() && all[i].handle != t.pipe_handle) ++i;
    if (!t.shared) {
        SharedImages s{t.pipe_handle, 1u, {}};
        s.req.flags = abi::kGemFlagTexture, s.req.x = abi::kTexUseSampled | (t.samples ? abi::kTexUseTarget : 0u);
        s.req.width = t.pipe_w, s.req.height = t.pipe_h, s.req.depth = t.pipe_d;
        s.req.levels = t.pipe_levels, s.req.pitch = t.samples, s.req.fmt = static_cast<uint32_t>(t.pipe_fmt);
        s.req.target = static_cast<uint32_t>(pipe_target(t.target));
        i = all.size();
        if (!all.push(s)) return set_err(GL_OUT_OF_MEMORY), false;
        t.shared = true;
    }
    auto bgra = [](abi::PipeFmt f) { return raw_fmt(f) == kColorFmt; };
    abi::PipeFmt fmt = tex_pipe_fmt(v);
    if (bgra(t.pipe_fmt) && !bgra(fmt) && !shared_to_rgba(all[i])) return false;
    if (!bgra(t.pipe_fmt) && bgra(fmt)) fmt = fmt == kSrgbFmt ? abi::PipeFmt::kR8G8B8A8Srgb : abi::PipeFmt::kR8G8B8A8Unorm;
    ++all[i].users;
    auto dim = [&](uint32_t n) { return n >> r.level ? n >> r.level : 1u; };
    const bool is3d = t.target == GL_TEXTURE_3D;
    v.shared = true, v.pipe_handle = t.pipe_handle, v.pipe_fmt = fmt, v.samples = t.samples, v.fixed_samples = t.fixed_samples;
    v.width = v.pipe_w = dim(t.width), v.height = v.pipe_h = dim(t.height), v.depth = v.pipe_d = is3d ? dim(t.depth) : r.layers;
    v.view_level = t.view_level + r.level, v.view_layer = t.view_layer + r.layer;
    v.pipe_levels = r.levels, v.pipe_defined = r.levels < 32u ? (1u << r.levels) - 1u : ~0u;
    v.storage_levels = t.samples ? 0u : r.levels, v.imm_levels = t.imm_levels, v.immutable = true;
    for (uint32_t f = 0; f < kCubeFaces && v.target == GL_TEXTURE_CUBE_MAP; ++f) v.face_defined[f] = v.pipe_defined, v.face_ifmt[f] = v.ifmt;
    clamp_levels(v);
    comp_view(t, v, r);
    tex_changed(v);
    return true;
}

uint32_t glsl_tex_stored(const GlTexture& t, uint32_t level, uint32_t face, uint32_t& w, uint32_t& h, uint32_t& d) {
    if (!S()) return 0u;
    const TexImage* ti = tex_image_find(t.serial, level, face);
    if (!ti) return 0u;
    w = ti->w, h = ti->h, d = ti->d;
    return ti->handle;
}

namespace {
// n client pixels to texels of t in the format zf, and these to the storage format sf through tmp where it differs
void store_texels(const GlTexture& t, abi::PipeFmt zf, abi::PipeFmt sf, GLenum format, GLenum type, const uint8_t* src,
                  uint32_t n, uint32_t* tmp, uint8_t* dst) {
    if (!depth_base(t.base_fmt)) {
        uint32_t* out = sf != zf ? tmp : reinterpret_cast<uint32_t*>(dst);
        if (fmt_is_int(zf)) px_texels_int(format, type, src, n, t.base_fmt, zf, out);
        else if (fmt_wide(zf)) px_texels_float(format, type, src, n, t.base_fmt, zf, out);
        else px_texels(format, type, src, n, t.base_fmt, false, out);
        if (sf != zf) narrow_texels(zf, sf, out, n, dst);
        return;
    }
    const size_t bpp = px_bytes(format, type);
    const uint32_t words = fmt_words(zf);
    for (uint32_t c = 0; c < n; ++c) {
        DsTexel px{};
        if (format == GL_DEPTH_STENCIL) {
            px = px_unpack_ds(type, src + c * bpp);
            if (t.base_fmt != GL_DEPTH_STENCIL) px.s = 0u;
        } else if (format == GL_STENCIL_INDEX) {
            px.s = px_unpack_stencil(type, src + c * bpp);
        } else {
            float v[4];
            px_unpack(format, type, src + c * bpp, v);
            px.z = v[0] > 0.0f ? (v[0] < 1.0f ? v[0] : 1.0f) : 0.0f;
        }
        ds_store(zf, reinterpret_cast<uint32_t*>(dst) + size_t{c} * words, px);
    }
}

// Texel rows of an image into (level, layer z) of pipe texture dst through kTexWrite chunks
void tex_upload(const GlTexture& t, uint32_t dst, uint32_t dst_level, uint32_t z, uint32_t x, uint32_t y, uint32_t w,
                uint32_t h, uint32_t img_w, GLenum format, GLenum type, const void* pixels, bool use_pixel_store,
                uint32_t d) {
    GlContext& g = ctx();
    const bool is3d = tex_stacked(t);
    flush_tris();
    const auto* src8 = reinterpret_cast<const uint8_t*>(pixels);
    const size_t src_bpp = px_bytes(format, type);
    const size_t row_px = (use_pixel_store && g.unpack_row_len > 0u) ? g.unpack_row_len : img_w;
    const size_t align = (use_pixel_store && g.unpack_align > 0u) ? g.unpack_align : 1u;
    const size_t row_stride = ((row_px * src_bpp) + align - 1u) & ~(align - 1u);
    const size_t skip_x = use_pixel_store ? g.unpack_skip_px : 0u;
    const size_t skip_y = use_pixel_store ? g.unpack_skip_rows : 0u;
    // Images of a 3D upload follow each other at GL_UNPACK_IMAGE_HEIGHT rows (GL 2.1 section 3.8.1)
    const size_t img_rows = use_pixel_store && is3d && g.unpack_img_height ? g.unpack_img_height : h;
    const size_t skip_img = use_pixel_store && is3d ? g.unpack_skip_imgs : 0u;
    // Rows (or row pieces) per kTexWrite chunk; uploads beyond one command stream go out in bulk
    const abi::PipeFmt zf = image_fmt(t.base_fmt, t.ifmt);
    const abi::PipeFmt sf = dst == t.pipe_handle ? t.pipe_fmt : tex_pipe_fmt(t);
    if (dst == t.pipe_handle) dst_level += t.view_level, z += t.view_layer;
    const uint32_t tb = texel_bytes(sf), row_bytes = w * tb;
    Vec<uint32_t> texels; // a row before its components are dropped
    if (sf != zf && !texels.resize(size_t{w} * fmt_words(zf))) return set_err(GL_OUT_OF_MEMORY);
    const uint64_t total = uint64_t{row_bytes} * h * d;
    Bulk bk(total);
    const bool bulk = total > kCsPayload && row_bytes <= kMaxCmdPayload && bk.ready();
    const uint32_t room = bulk ? kMaxCmdPayload : payload_room(uint64_t{row_bytes} * h);
    const uint32_t rows = row_bytes <= room ? room / row_bytes : 0u;
    const uint32_t span = rows ? w : room / tb;
    for (uint32_t i = 0; i < d; ++i) {
        const uint8_t* img = src8 + (skip_img + i) * img_rows * row_stride;
        for (uint32_t r0 = 0; r0 < h; r0 += rows ? rows : 1u) {
            const uint32_t nr = rows ? (h - r0 < rows ? h - r0 : rows) : 1u;
            for (uint32_t c0 = 0; c0 < w; c0 += span) {
                const uint32_t nc = w - c0 < span ? w - c0 : span;
                // Texels convert straight into the command stream
                const uint32_t a[7] = {dst, dst_level, z + i, x + c0, y + r0, nc, nr};
                auto* buf = reinterpret_cast<uint32_t*>(bulk ? bk.push(GpuCmdOp::kTexWrite, a, 7, nr * nc * tb)
                                                             : push_payload(GpuCmdOp::kTexWrite, a, 7, nr * nc * tb));
                if (!buf) return set_err(GL_OUT_OF_MEMORY);
                for (uint32_t r = 0; r < nr; ++r)
                    store_texels(t, zf, sf, format, type, img + (skip_y + r0 + r) * row_stride + (skip_x + c0) * src_bpp, nc,
                                 texels.data(), reinterpret_cast<uint8_t*>(buf) + size_t{r} * nc * tb);
            }
        }
    }
}
} // namespace

namespace {
// Raster position values after the program's uniforms: colours, fog distance, texture coordinate sets
constexpr uint32_t kPixRasterSlots = 3 + kMaxTexCoords;

// Pixel rectangle fragments through the program's fragment stage (GL 2.1 sections 3.6.5, 3.7, 3.11): a
// window-space quad whose varyings carry the raster position's associated data; DrawPixels colours come
// from the image in place of the primary colour, a bitmap discards where it has no bit set
bool pix_fill(ProgObj& src, PixDraw kind, ProgObj& p) {
    namespace SH = gpu::shader;
    sl::Program& prg = p.prg;
    const uint32_t fslots = src.prg.uniform_vec4s[1];
    bool ok = copy_module(src.prg.fs, prg.fs);
    for (const sl::SamplerUnit& su : src.prg.samplers) ok = ok && prg.samplers.push(su);
    for (uint8_t u : src.units) ok = ok && p.units.push(u);
    const uint8_t img = static_cast<uint8_t>(prg.samplers.size());
    sl::SamplerUnit isu;
    isu.target = SH::TexTarget::k2D, isu.stages = 2, isu.unit[1] = img;
    ok = ok && img < kMaxUnits && prg.samplers.push(isu) && p.units.push(kPixImageUnit);
    // Image coordinates in the varying after the fragment stage's own
    uint8_t vary = 0;
    for (const SH::Io& in : prg.fs.inputs)
        if (in.sem == SH::Sem::kGeneric && in.index + 1u > vary) vary = static_cast<uint8_t>(in.index + 1u);
    SH::Module& vs = prg.vs;
    vs.stage = SH::Stage::kVertex;
    const uint32_t pos = vs.input(SH::Sem::kGeneric, 0), tc = vs.input(SH::Sem::kGeneric, 1);
    vs.emit(SH::Op::kMov, SH::odst(vs.output(SH::Sem::kPosition)), SH::isrc(pos));
    vs.emit(SH::Op::kMov, SH::odst(vs.output(SH::Sem::kGeneric, vary)), SH::isrc(tc));
    for (const SH::Io& in : prg.fs.inputs) {
        uint32_t slot = ~0u;
        if (in.sem == SH::Sem::kColor && in.index < 2) slot = in.index;
        else if (in.sem == SH::Sem::kFog) slot = 2;
        else if (in.sem == SH::Sem::kTexCoord && in.index < kMaxTexCoords) slot = 3u + in.index;
        else if (in.sem != SH::Sem::kGeneric) continue;
        const uint32_t o = vs.output(in.sem, in.index);
        vs.emit(SH::Op::kMov, SH::odst(o), slot == ~0u ? SH::msrc(vs.imm_f(0, 0, 0, 0)) : SH::csrc(0, slot));
    }
    vs.cbuf(0, kPixRasterSlots);
    // Image sample first; the primary colour reads it, or a bitmap kills unset pixels
    SH::Module& fs = prg.fs;
    const size_t head = fs.code.size();
    const uint32_t t = fs.temp(), tin = fs.input(SH::Sem::kGeneric, vary);
    fs.sampler(img, SH::TexTarget::k2D);
    SH::Inst& tex = fs.emit(SH::Op::kTex, SH::rdst(t), SH::isrc(tin));
    tex.unit = img, tex.target = SH::TexTarget::k2D;
    if (kind == PixDraw::kBitmap) {
        const uint32_t k = fs.temp();
        fs.emit(SH::Op::kSlt, SH::rdst(k, 1), SH::rsrc(t, SH::swz(3, 3, 3, 3)), SH::msrc(fs.imm_f(0.5f, 0.5f, 0.5f, 0.5f)));
        fs.emit(SH::Op::kKill, SH::Dst{}, SH::rsrc(k));
    }
    uint32_t col = ~0u;
    for (uint32_t i = 0; i < fs.inputs.size(); ++i)
        if (fs.inputs[i].sem == SH::Sem::kColor && fs.inputs[i].index == 0) col = i;
    Vec<SH::Inst> code;
    for (size_t i = head; i < fs.code.size(); ++i) ok = ok && code.push(fs.code[i]);
    for (size_t i = 0; i < head; ++i) {
        SH::Inst in = fs.code[i];
        if (kind == PixDraw::kColor)
            for (SH::Src& sr : in.src)
                if (sr.file == SH::File::kInput && sr.index == col && sr.rel == SH::kNoRel) sr.file = SH::File::kTemp, sr.index = t;
        ok = ok && code.push(in);
    }
    fs.code = static_cast<Vec<SH::Inst>&&>(code);
    // Window quad attributes as pix_rect binds them
    ok = ok && prg.strings.append("pos\0tc\0", 7);
    sl::Attribute a;
    a.type = sl::GlType::kVec4, a.name = 0, a.location = 0;
    ok = ok && prg.attribs.push(a);
    a.type = sl::GlType::kVec2, a.name = 4, a.location = 1;
    ok = ok && prg.attribs.push(a);
    prg.uniform_vec4s[0] = kPixRasterSlots, prg.uniform_vec4s[1] = fslots;
    prg.sbuf_size[1] = src.prg.sbuf_size[1], prg.image_size[1] = src.prg.image_size[1], prg.tex_samples[1] = src.prg.tex_samples[1];
    ok = ok && !vs.failed() && !fs.failed() && SH::validate(vs) && SH::validate(fs) &&
         prg.defaults[0].resize(size_t{kPixRasterSlots} * 4u) && vec_copy(prg.defaults[1], src.prg.defaults[1]) &&
         p.cb[0].resize(size_t{kPixRasterSlots} * 4u) && vec_copy(p.cb[1], src.cb[1]);
    p.user_fs = true, p.blk_src = src.blk_src ? src.blk_src : &src;
    return ok;
}

ProgObj* pix_variant(ProgObj& src, PixDraw kind) {
    GlslState* st = S();
    for (const PixVariant& v : st->pix_var)
        if (v.src == &src && v.kind == static_cast<uint32_t>(kind)) return v.prog;
    ProgObj* p = make_program([&](ProgObj& made) { return pix_fill(src, kind, made); });
    if (!p) return nullptr;
    if (!st->pix_var.push(PixVariant{&src, static_cast<uint32_t>(kind), p})) {
        release_link(*p);
        gpu::destroy(p);
        return set_err(GL_OUT_OF_MEMORY), nullptr;
    }
    return p;
}

// The source program's constants plus the raster position's data
void pix_variant_constants(ProgObj& src, ProgObj& p) {
    const GlContext& g = ctx();
    update_builtins(src);
    for (uint32_t i = 0; i < src.cb[1].size() && i < p.cb[1].size(); ++i) p.cb[1][i] = src.cb[1][i];
    ++p.cb_gen[1], p.sg_stale = kSgAll;
    float v[kPixRasterSlots * 4] = {};
    cpy4(v, g.raster_color), cpy4(v + 4, g.raster_color2), v[8] = g.raster_dist;
    for (uint32_t u = 0; u < kMaxTexCoords; ++u) cpy4(v + 12 + u * 4, g.raster_tex[u]);
    for (uint32_t i = 0; i < kPixRasterSlots * 4; ++i) p.cb[0][i] = fbits(v[i]);
    ++p.cb_gen[0];
}
} // namespace

uint32_t image_tex(abi::PipeFmt fmt, uint32_t w, uint32_t h, const uint32_t* texels, uint32_t stride, uint32_t tw, uint32_t th) {
    abi::DrmReq r{};
    r.flags = abi::kGemFlagTexture, r.x = abi::kTexUseSampled;
    r.width = tw, r.height = th;
    r.fmt = static_cast<uint32_t>(fmt);
    r.levels = 1, r.depth = 1, r.target = static_cast<uint32_t>(abi::PipeTexTarget::k2D);
    const uint32_t tex = gem_create(r);
    if (!tex) return 0u;
    // Rows per kTexWrite chunk, or pieces of one row
    const uint32_t words = fmt_words(fmt), row_bytes = w * words * 4u, room = payload_room(uint64_t{row_bytes} * h);
    const uint32_t fit = row_bytes <= room ? (stride == w ? room / row_bytes : 1u) : 0u, span = fit ? w : room / (words * 4u);
    for (uint32_t r0 = 0; r0 < h; r0 += fit ? fit : 1u) {
        const uint32_t nr = fit ? (h - r0 < fit ? h - r0 : fit) : 1u;
        for (uint32_t c0 = 0; c0 < w; c0 += span) {
            const uint32_t nc = w - c0 < span ? w - c0 : span;
            const uint32_t a[7] = {tex, 0, 0, c0, r0, nc, nr};
            push_data(GpuCmdOp::kTexWrite, a, 7, texels + (size_t{r0} * stride + c0) * words, nr * nc * words * 4u);
        }
    }
    return tex;
}

bool glsl_draw_image(PixDraw kind, const uint32_t* texels, uint32_t w, uint32_t h, float x0, float y0, float x1,
                     float y1, abi::PipeFmt fmt) {
    GlContext& g = ctx();
    if (!g.glsl || !w || !h) return true;
    glsl_imm_flush();
    S()->points = 0;
    if (hw_fixed(g)) {
        const ProgObj* units = ff_resolve_program();
        g.state_dirty = g.stencil_dirty = true;
        return units && fixed_draw_image(kind, texels, w, h, x0, y0, x1, y1, UnitBases(*units).base);
    }
    // Colour fragments pass texturing, fog and the alpha test of the fixed-function pipe (GL 2.1 section 3.6.5)
    const bool colour = kind == PixDraw::kColor || kind == PixDraw::kBitmap;
    const bool zdraw = kind == PixDraw::kDepth || kind == PixDraw::kDepthDirect;
    const bool zfloat = fmt == abi::PipeFmt::kR32Float;
    ProgObj* user = colour && (glsl_active() || arb_active()) ? active_prog() : nullptr;
    if (user && !user->user_fs) user = nullptr;
    bool ff = colour && !user;
    ProgObj* p = ff ? ff_resolve_program(kind == PixDraw::kColor ? 1u : 2u) : nullptr;
    if (user) {
        ff = true; // no "col" uniform
        if (!(p = pix_variant(*user, kind))) return false;
        refresh_textures(*p);
        pix_variant_constants(*user, *p);
    } else if (p) {
        refresh_textures(*p);
        for (uint32_t u = 0; u < kFfPipeUnits; ++u) {
            const char name[] = {'f', 'f', '_', 'p', 'i', 'x', '_', 't', 'c', static_cast<char>('0' + u), 0};
            pix_uniform(*p, name, g.raster_tex[u], 4);
        }
        pix_uniform(*p, "ff_pix_fog", &g.raster_dist, 1);
        pix_uniform(*p, "ff_pix_col", g.raster_color, 4);
    } else {
        ff = false;
        p = pix_program(zfloat ? kPixDepthFloat : static_cast<uint32_t>(kind == PixDraw::kRaw ? PixDraw::kColor
                                                                         : zdraw             ? PixDraw::kDepth : kind));
    }
    if (!p) return false;
    flush_tris();
    const uint32_t tex = image_tex(fmt, w, h, texels, w, w, h);
    if (!tex) return false;
    const float z = g.raster_pos[2];
    switch (kind) {
    case PixDraw::kColor:
    case PixDraw::kRaw:
        emit_fragment_ops(kind == PixDraw::kRaw);
        pix_rect(*p, tex, x0, y0, x1, y1, z);
        break;
    case PixDraw::kDepth:
    case PixDraw::kBitmap:
    case PixDraw::kDepthDirect:
        if (!ff) pix_uniform(*p, "col", g.raster_color, 4);
        emit_fragment_ops(kind == PixDraw::kDepthDirect);
        if (kind == PixDraw::kDepthDirect) pix_depth_state();
        pix_rect(*p, tex, x0, y0, x1, y1, z);
        break;
    case PixDraw::kStencil:
        emit_fragment_ops();
        for (uint32_t bit = 0; bit <= 8u; ++bit) {
            const float b = bit ? static_cast<float>(1u << (bit - 1u)) : 0.0f;
            pix_uniform(*p, "bit", &b, 1);
            pix_stencil_state(bit ? 0xffu : 0u, bit ? 1u << (bit - 1u) : 0xffu);
            if (bit == 1u) query_pause(true); // the rectangle counts once
            pix_rect(*p, tex, x0, y0, x1, y1, z);
        }
        query_pause(false);
        break;
    }
    gem_close(tex);
    // The handle may come back for the next object: its binding must be sent again
    drop_key(kKeyTex + kMaxUnits + pix_image_slot(*p));
    g.state_dirty = g.stencil_dirty = true; // fixed-function state is re-sent after the pipe draw
    return true;
}

void glsl_tex_delete(GlTexture& t) {
    state_changed(kSgTexObj);
    if (!ctx().glsl) return;
    comp_drop_all(t.serial);
    tex_pipe_free(t);
    Vec<TexImage>& v = S()->tex_images;
    for (size_t i = 0; i < v.size();)
        if (v[i].serial == t.serial) gem_close(v[i].handle), tex_image_remove(i);
        else ++i;
}

bool glsl_buffer_reserve(uint32_t id) {
    GlslState* st = S();
    const GlBuffer* b = find_buf(ctx(), id);
    Mirror* mp = st && b ? st->mirrors.find(id) : nullptr;
    if (!mp) return true;
    Mirror& m = *mp;
    const uint32_t bytes = static_cast<uint32_t>(b->size);
    if (m.handle && m.bytes >= bytes) return true;
    release_mirror(m);
    m.handle = gem_buffer(bytes), m.bytes = m.handle ? bytes : 0u, m.dirty = true;
    return m.handle != 0u;
}

void glsl_buffer_refresh(uint32_t id, size_t at, size_t n) {
    GlslState* st = S();
    const GlBuffer* b = find_buf(ctx(), id);
    Mirror* m = st && b && b->seen ? st->mirrors.find(id) : nullptr;
    if (!m) return; // the first use uploads all of it
    if (m->dirty || !m->handle) return void(m->gen = ++st->buf_seq);
    size_t end = n < b->size - (at < b->size ? at : b->size) ? at + n : b->size;
    const size_t map_end = b->map_off + b->map_len;
    end = end < map_end ? end : map_end;
    constexpr size_t kBlock = 64;
    auto same = [&](size_t p) {
        const size_t k = end - p < kBlock ? end - p : kBlock;
        return !__builtin_memcmp(b->ptr + p, b->seen + p, k);
    };
    for (size_t p = (at > b->map_off ? at : b->map_off) & ~(kBlock - 1u); p < end; p += kBlock) {
        if (same(p)) continue;
        const size_t from = p;
        while (p < end && !same(p)) p += kBlock;
        const size_t k = (p < end ? p : end) - from;
        __builtin_memcpy(b->seen + from, b->ptr + from, k); // the client may go on writing
        buf_write(m->handle, static_cast<uint32_t>(from), b->seen + from, static_cast<uint32_t>(k));
        m->gen = ++st->buf_seq;
    }
}

void glsl_maps_sync() {
    if (ctx().persistent_maps)
        ctx().buffers.each([](uint32_t id, GlBuffer& b) { if (b.mapped && !b.locked()) glsl_buffer_sync(id); });
}

void glsl_buffer_changed(uint32_t id, size_t at, size_t n) {
    GlslState* st = S();
    Mirror* mp = st ? st->mirrors.ensure(id) : nullptr;
    if (!mp) return;
    Mirror& m = *mp;
    const GlBuffer* b = find_buf(ctx(), id);
    const bool texels = b && b->texels;
    if (ctx().imm_pending && (texels || ubo_is_bound(id))) glsl_imm_flush(); // collected vertices read the old contents
    if (texels) state_changed(kSgTex); // the copy may move
    const size_t size = b ? b->size : 0u;
    constexpr size_t kAlign = 16;
    if (at < size && n < size - at) {
        const size_t lo = at & ~(kAlign - 1u), hi = (at + n + kAlign - 1u) & ~(kAlign - 1u);
        if (!m.dirty && !m.parts.add(lo, hi < size ? hi : size)) m.dirty = true;
    } else if (at && at < size) {
        if (!m.dirty && !m.parts.add(at & ~(kAlign - 1u), size)) m.dirty = true;
    } else {
        m.dirty = true;
    }
    m.gpu = false, m.gen = ++st->buf_seq;
}

namespace {

bool buf_read(uint32_t handle, uint8_t* out, size_t size) {
    GlContext& g = ctx();
    sync_finish(); // the server would block on the GPU
    constexpr uint32_t kOff = 128u;
    (void)shm_reserve(kOff + size < kMaxReadBytes ? kOff + size : kMaxReadBytes); // smaller parts otherwise
    const size_t cap = g.shm_bytes - kOff;
    for (size_t pos = 0; pos < size;) {
        const size_t n = size - pos < cap ? size - pos : cap;
        abi::DrmReq r{};
        r.op = static_cast<uint32_t>(abi::DrmOp::kBufRead);
        r.handle = handle, r.x = static_cast<uint32_t>(pos), r.width = static_cast<uint32_t>(n);
        r.cs_shm_id = static_cast<uint32_t>(g.shm_id), r.cs_shm_off = kOff;
        abi::DrmResp resp{};
        if (!drm_call(r, &resp)) return false;
        __builtin_memcpy(out + pos, g.shm_buf + kOff, n);
        pos += n;
    }
    return true;
}

// Runs the vertex stage for one point on the GPU, where its textures are, and reads the captured outputs back
bool raster_vertex_gpu(ProgObj& p, const float pos[4], RasterVertex& out) {
    GlContext& g = ctx();
    GlslState* st = S();
    const auto& io = p.prg.vs.outputs;
    const uint32_t no = static_cast<uint32_t>(io.size()), stride = no * 16u;
    if (!(g.pipe_caps.features & abi::kPipeFeatStreamOut) || !g.ready || no > abi::kPipeMaxStreamDecls ||
        (g.bound_fbo && g.dfb.status != GL_FRAMEBUFFER_COMPLETE))
        return false;
    glsl_imm_flush(), flush_tris();
    if (st->probe_bytes < stride) {
        gem_close(st->probe_h);
        st->probe_h = gem_buffer(stride), st->probe_bytes = st->probe_h ? stride : 0u;
    }
    Vec<uint32_t> w;
    Vec<float> v;
    if (!st->probe_h || !w.resize(7u + no * 3u) || !v.resize(no * 4u)) return false;

    const uint32_t points = st->points;
    const bool quads = st->quads;
    st->cap_pass = CapPass::kProbe, st->points = point_faces(GL_POINTS), st->quads = false;
    emit_program_state(p);
    hdr(w.data(), GpuCmdOp::kPipeSetStreamOut, static_cast<uint32_t>(w.size()));
    w[1] = 1, w[2] = no, w[3] = st->probe_h, w[4] = 0, w[5] = w[6] = stride;
    for (uint32_t i = 0; i < no; ++i) {
        w[7 + i * 3] = static_cast<uint32_t>(io[i].sem) | uint32_t{io[i].index} << 8;
        w[8 + i * 3] = 4u << 8, w[9 + i * 3] = i * 16u;
    }
    push_words(w.data(), static_cast<uint32_t>(w.size()));

    auto& jn = st->joined;
    jn.v.clear(), jn.idx.clear(), jn.nlocs = 0;
    bool ok = true;
    auto put = [&](const AttrIn& in) {
        if (jn.nlocs == kMaxAttribs) return;
        float a[4];
        Src s;
        if (in.input) attr_source(in, s, a, false);
        else cpy4(a, pos);
        jn.locs[jn.nlocs++] = static_cast<uint8_t>(in.input);
        ok = ok && jn.v.append(a, 4);
    };
    each_input(p.prg, put);
    if (!jn.nlocs) put(AttrIn{0, 0, true, false});
    jn.prog = &p, jn.prim = abi::PipePrim::kPoints, jn.native = true, jn.n = ok ? 1u : 0u;
    query_pause(true);
    imm_draw(nullptr);
    query_pause(false);
    record_end(true);
    st->cap_pass = CapPass::kBoth, st->points = points, st->quads = quads;
    if (!ok || !buf_read(st->probe_h, reinterpret_cast<uint8_t*>(v.data()), stride)) return false;
    for (uint32_t i = 0; i < no; ++i) raster_output(io[i], v.data() + i * 4u, out);
    return true;
}

} // namespace

void glsl_buffer_sync(uint32_t id) {
    GlslState* st = S();
    Mirror* m = st ? st->mirrors.find(id) : nullptr;
    if (!m || !m->gpu) return;
    GlContext& g = ctx();
    const uint32_t h = m->handle;
    GlBuffer* b = find_buf(g, id);
    m->gpu = false;
    if (!b || !b->ptr) return;
    Vec<uint8_t> now;
    if (!(b->seen ? now.resize(b->size) && buf_read(h, now.data(), b->size) : buf_read(h, b->ptr, b->size))) return set_err(GL_OUT_OF_MEMORY);
    // Around what the GPU wrote the client may have written through its mapping
    for (size_t i = 0; i < now.size(); ++i)
        if (now[i] != b->seen[i]) b->ptr[i] = b->seen[i] = now[i];
}

const sl::Program* glsl_program(GLuint name, Vec<uint32_t>** block_bind, bool* linked) {
    ProgObj* p = program(name);
    if (p && linked) *linked = p->linked;
    if (p && block_bind) *block_bind = &p->block_bind;
    return p ? &p->prg : nullptr;
}

void glsl_programs_used(GLuint (&prog)[kGlStages]) {
    for (GLuint& p : prog) p = 0u;
    if (S()->cur_name) prog[0] = S()->cur_name;
    else pipeline_stages(prog);
}

uint32_t glsl_capture_stream(uint32_t buffer) {
    for (const sl::CaptureDecl& d : S()->cur->prg.capture_decls)
        if (d.buffer == buffer) return d.stream;
    return 0u;
}

uint32_t glsl_capture_buffers() {
    if (!glsl_active()) return 0u;
    uint32_t mask = 0;
    for (uint32_t i = 0; i < sl::kMaxCaptureBuffers; ++i)
        if (S()->cur->prg.capture_stride[i]) mask |= 1u << i;
    return mask;
}

void glsl_buffer_deleted(uint32_t id) {
    GlslState* st = S();
    Mirror* m = st ? st->mirrors.find(id) : nullptr;
    if (!m) return;
    release_mirror(*m), m->parts.release();
    *m = {};
    m->gen = ++st->buf_seq;
}

// kPipeBlitRegion in surface coordinates (pipe::Blit)
void glsl_blit(uint32_t dst, uint32_t dst_level, uint32_t src, uint32_t src_level, const int32_t d[4], const int32_t s[4],
               const uint32_t clip[4], uint32_t mask, bool linear, uint32_t dst_layer, uint32_t src_layer,
               abi::PipeFmt dst_fmt, abi::PipeFmt src_fmt) {
    if (!ctx().glsl) return;
    flush_tris();
    const uint32_t n = dst_fmt != abi::PipeFmt::kNone || src_fmt != abi::PipeFmt::kNone ? 23u : 21u;
    uint32_t w[23];
    hdr(w, GpuCmdOp::kPipeBlitRegion, n);
    w[1] = dst, w[2] = dst_level, w[3] = dst_layer, w[4] = src, w[5] = src_level, w[6] = src_layer;
    for (int i = 0; i < 4; ++i)
        w[7 + i] = static_cast<uint32_t>(d[i]), w[11 + i] = static_cast<uint32_t>(s[i]), w[15 + i] = clip[i];
    w[19] = mask;
    w[20] = static_cast<uint32_t>(linear ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest);
    w[21] = static_cast<uint32_t>(dst_fmt), w[22] = static_cast<uint32_t>(src_fmt);
    push_words(w, n);
}

void glsl_comp_load(GlTexture& t, const GlCompImage& im) {
    const uint32_t l = im.level;
    if (!t.pipe_handle || l >= t.pipe_levels || im.ifmt != t.ifmt || im.w != (t.pipe_w >> l ? t.pipe_w >> l : 1u) ||
        im.h != (t.pipe_h >> l ? t.pipe_h >> l : 1u) || im.d != tex_slices(t, t.pipe_d, l))
        return;
    tex_image_drop(t.serial, l, im.face);
    tex_mark_defined(t, im.face, l);
    for (uint32_t z = 0; z < im.d; ++z) glsl_comp_upload(t, comp_layer(im, z), 0u, 0u, im.w, im.h);
}

// Block rows in kTexWrite chunks, split where a row exceeds one command
void glsl_comp_upload(const GlTexture& t, const GlCompImage& im, uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    const uint32_t layer = im.face < kCubeFaces ? im.face : im.z;
    if (!t.pipe_handle || !(tex_levels(t, im.face) >> im.level & 1u)) return;
    // Decoded where the pipe lacks the format: the region only
    if (t.pipe_fmt != im.fmt) {
        DynArray<uint32_t> px{};
        const bool half = t.pipe_fmt == abi::PipeFmt::kR16G16B16A16Float;
        if (half ? comp_decode_half(im, x, y, w, h, px) : comp_decode(im, x, y, w, h, px))
            with_packed_transfer([&] {
                tex_upload(t, t.pipe_handle, im.level, layer, x, y, w, h, w, half ? GL_RGBA : GL_BGRA, half ? GL_HALF_FLOAT : GL_UNSIGNED_BYTE,
                           px.data, false, 1u);
            });
        return px.release();
    }
    const uint32_t bb = gpu::bc::block_bytes(im.fmt), stride = (im.w + 3u) / 4u * bb;
    glsl_tex_write(t.pipe_handle, t.view_level + im.level, t.view_layer + layer, x, y, w, h, bb, 4u, im.blocks + size_t{y / 4u} * stride + size_t{x / 4u} * bb, stride);
}

void glsl_tex_write(uint32_t dst, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t bytes,
                    uint32_t dim, const uint8_t* src, size_t stride) {
    flush_tris();
    const uint32_t bw = (w + dim - 1u) / dim, bh = (h + dim - 1u) / dim, room = payload_room(uint64_t{bw} * bh * bytes);
    const uint32_t cols = room / bytes < bw ? room / bytes : bw, rows = cols < bw ? 1u : room / (bw * bytes);
    for (uint32_t r = 0; r < bh; r += rows)
        for (uint32_t c = 0; c < bw; c += cols) {
            const uint32_t nr = bh - r < rows ? bh - r : rows, nc = bw - c < cols ? bw - c : cols;
            const uint32_t tw = w - c * dim < nc * dim ? w - c * dim : nc * dim, th = h - r * dim < nr * dim ? h - r * dim : nr * dim;
            const uint32_t a[7] = {dst, level, layer, x + c * dim, y + r * dim, tw, th};
            uint8_t* d = push_payload(GpuCmdOp::kTexWrite, a, 7, nr * nc * bytes);
            for (uint32_t i = 0; i < nr; ++i)
                __builtin_memcpy(d + size_t{i} * nc * bytes, src + (size_t{r} + i) * stride + size_t{c} * bytes, nc * bytes);
        }
}

void glsl_texel(const GlTexture& t, GLenum ifmt, abi::PipeFmt fmt, GLenum format, GLenum type, const void* src, uint32_t out[4]) {
    uint32_t tmp[4] = {};
    store_texels(t, image_fmt(t.base_fmt, ifmt), fmt, format, type, static_cast<const uint8_t*>(src), 1u, tmp, reinterpret_cast<uint8_t*>(out));
}

void glsl_clear_rect(uint32_t handle, uint32_t level, uint32_t layer, abi::PipeFmt fmt, const uint32_t r[4], const uint32_t texel[4]) {
    flush_tris();
    const bool zs = fmt_is_ds(fmt);
    uint32_t w[10];
    hdr(w, GpuCmdOp::kPipeSetTargets, zs ? 5 : 9);
    w[1] = zs ? 0u : 1u, w[2] = zs ? handle : abi::kPipeNone, w[3] = zs ? level : 0u, w[4] = zs ? layer : 0u;
    w[5] = handle, w[6] = level, w[7] = layer, w[8] = static_cast<uint32_t>(raw_bits_fmt(texel_bytes(fmt)));
    emit(key_of(GpuCmdOp::kPipeSetTargets), w, zs ? 5u : 9u);
    hdr(w, GpuCmdOp::kPipeSetScissor, 6);
    w[1] = 1u, w[2] = r[0], w[3] = r[1], w[4] = r[2], w[5] = r[3];
    emit(key_of(GpuCmdOp::kPipeSetScissor), w, 6);
    const DsTexel d = zs ? ds_load(fmt, texel) : DsTexel{};
    hdr(w, GpuCmdOp::kPipeClear, 8);
    w[1] = abi::kPipeClearNoMasks | (zs ? abi::kPipeClearDepth | abi::kPipeClearStencil : abi::kPipeClearColor);
    raw_comps(texel_bytes(fmt), texel, w + 2);
    w[6] = fbits(static_cast<float>(d.z)), w[7] = d.s;
    push_words(w, 8);
}

// Mip chain of the typed copy, each level a linear 2:1 reduction of the one above (2x2 box filter).
void glsl_tex_gen_mips(GlTexture& t) {
    state_changed(kSgTexObj);
    if (t.max_level != 0) tex_pipe_grow(t);
    // The colour blit reduces 1D and 2D colour images, each cube map face and array layer
    const bool cube = t.target == GL_TEXTURE_CUBE_MAP;
    // Depth images reduce depth alone with the linear filter, like Mesa's util_gen_mipmap; stencil does not filter
    const bool zs = fmt_is_ds(t.pipe_fmt), index = t.base_fmt == GL_STENCIL_INDEX;
    // 3D textures and other storage reduce on the CPU through float images
    if (t.target == GL_TEXTURE_3D || (!zs && !fmt_can(t.pipe_fmt, abi::kFmtCapRender | abi::kFmtCapFilter))) return tex_gen_mips_cpu(t);
    flush_tris();
    // Levels base + 1 .. q from the base level (GL 2.1 section 3.8.8)
    const uint32_t base = t.base_level > 0 ? static_cast<uint32_t>(t.base_level) : 0u;
    const uint32_t q = t.max_level >= 0 && static_cast<uint32_t>(t.max_level) + 1u < t.pipe_levels
                     ? static_cast<uint32_t>(t.max_level) + 1u : t.pipe_levels;
    const abi::PipeFmt own = tex_view_fmt(t);
    const uint32_t vl = t.view_level, vf = t.view_layer;
    for (uint32_t f = 0; f < (cube ? kCubeFaces : tex_layered(t) ? t.pipe_d : 1u); ++f)
        for (uint32_t l = base + 1u; l < q; ++l) {
            const uint32_t sw = t.width >> (l - 1) ? t.width >> (l - 1) : 1u;
            const uint32_t sh = t.height >> (l - 1) ? t.height >> (l - 1) : 1u;
            const uint32_t dw = sw > 1u ? sw / 2u : 1u, dh = sh > 1u ? sh / 2u : 1u;
            if (zs) {
                const int32_t d[4] = {0, 0, static_cast<int32_t>(dw), static_cast<int32_t>(dh)};
                const int32_t s[4] = {0, 0, static_cast<int32_t>(sw), static_cast<int32_t>(sh)};
                const uint32_t clip[4] = {0u, 0u, dw, dh};
                glsl_blit(t.pipe_handle, vl + l, t.pipe_handle, vl + l - 1, d, s, clip, index ? abi::kPipeBlitStencil : abi::kPipeBlitDepth, !index && (dw != sw || dh != sh),
                          vf + f, vf + f);
                tex_mark_defined(t, f, l);
                continue;
            }
            const bool skip = t.srgb_decode == GL_SKIP_DECODE_EXT && raw_fmt(t.pipe_fmt) != t.pipe_fmt; // averages the stored values
            if (skip || own != abi::PipeFmt::kNone) {
                const int32_t d[4] = {0, 0, static_cast<int32_t>(dw), static_cast<int32_t>(dh)};
                const int32_t s[4] = {0, 0, static_cast<int32_t>(sw), static_cast<int32_t>(sh)};
                const uint32_t clip[4] = {0u, 0u, dw, dh};
                const abi::PipeFmt as = skip ? raw_fmt(t.pipe_fmt) : own;
                glsl_blit(t.pipe_handle, vl + l, t.pipe_handle, vl + l - 1, d, s, clip, abi::kPipeBlitColor, dw != sw || dh != sh, vf + f,
                          vf + f, as, as);
                tex_mark_defined(t, f, l);
                continue;
            }
            uint32_t w[16];
            hdr(w, GpuCmdOp::kPipeBlit, 16);
            w[1] = t.pipe_handle, w[2] = l, w[3] = f, w[4] = 0, w[5] = 0, w[6] = dw, w[7] = dh;
            w[8] = t.pipe_handle, w[9] = l - 1, w[10] = f, w[11] = 0, w[12] = 0, w[13] = sw, w[14] = sh;
            w[15] = static_cast<uint32_t>(dw == sw && dh == sh ? abi::PipeFilter::kNearest : abi::PipeFilter::kLinear);
            push_words(w, 16);
            tex_mark_defined(t, f, l);
        }
}

void glsl_init_image(uint32_t tex, bool zs, uint32_t alpha) {
    if (!tex || !ctx().glsl) return;
    flush_tris();
    uint32_t w[10];
    hdr(w, GpuCmdOp::kPipeSetTargets, zs ? 5 : 8);
    w[1] = zs ? 0u : 1u, w[2] = zs ? tex : abi::kPipeNone, w[3] = w[4] = 0u, w[5] = tex, w[6] = w[7] = 0u;
    emit(key_of(GpuCmdOp::kPipeSetTargets), w, zs ? 5u : 8u);
    hdr(w, GpuCmdOp::kPipeSetScissor, 6);
    for (uint32_t i = 1; i < 6; ++i) w[i] = 0u;
    emit(key_of(GpuCmdOp::kPipeSetScissor), w, 6);
    hdr(w, GpuCmdOp::kPipeClear, 8);
    w[1] = abi::kPipeClearNoMasks | (zs ? abi::kPipeClearDepth | abi::kPipeClearStencil : abi::kPipeClearColor);
    w[2] = w[3] = w[4] = w[7] = 0u, w[5] = alpha, w[6] = fbits(1.0f);
    push_words(w, 8);
}

void glsl_fill_components(const GlImagePlace& at, abi::PipeFmt fmt, const uint32_t r[4], uint32_t mask) {
    if (!ctx().glsl) return;
    flush_tris();
    uint32_t w[10];
    const uint32_t n = at.view != abi::PipeFmt::kNone ? 9u : 8u;
    hdr(w, GpuCmdOp::kPipeSetTargets, static_cast<uint16_t>(n));
    w[1] = 1u, w[2] = abi::kPipeNone, w[3] = w[4] = 0u, w[5] = at.handle, w[6] = at.level, w[7] = at.layer, w[8] = static_cast<uint32_t>(at.view);
    emit(key_of(GpuCmdOp::kPipeSetTargets), w, n);
    hdr(w, GpuCmdOp::kPipeSetScissor, 6);
    w[1] = 1u, w[2] = r[0], w[3] = r[1], w[4] = r[2], w[5] = r[3];
    emit(key_of(GpuCmdOp::kPipeSetScissor), w, 6);
    hdr(w, GpuCmdOp::kPipeSetBlend, 10);
    w[1] = w[2] = 0u, w[3] = w[4] = w[6] = w[7] = static_cast<uint32_t>(abi::PipeBlendFactor::kOne);
    w[5] = w[8] = static_cast<uint32_t>(abi::PipeBlendEq::kAdd), w[9] = mask;
    emit(key_of(GpuCmdOp::kPipeSetBlend), w, 10);
    hdr(w, GpuCmdOp::kPipeClear, 8);
    w[1] = abi::kPipeClearColor, w[2] = w[3] = w[4] = w[6] = w[7] = 0u, w[5] = fmt_is_int(fmt) ? 1u : fbits(1.0f);
    push_words(w, 8);
}

// Clears draw buffer i alone, the window's buffers for 0: bound as the only target with its colour mask
void glsl_clear_color(uint32_t i, const uint32_t v[4]) {
    GlContext& g = ctx();
    GlImagePlace color[kMaxDrawBuffers];
    const uint32_t n = draw_targets(color);
    emit_fragment_ops();
    if (g.bound_fbo && (i >= n || !color[i].handle)) return;
    const abi::PipeFmt fmt = g.bound_fbo ? g.dfb.fmts[i] : kColorFmt;
    uint32_t w[10];
    if (g.bound_fbo && n > 1u) {
        const bool raw = fmt == kSrgbFmt && !misc_cap_on<GL_FRAMEBUFFER_SRGB>();
        const bool view = raw || color[i].view != abi::PipeFmt::kNone;
        hdr(w, GpuCmdOp::kPipeSetTargets, view ? 9 : 8);
        w[1] = 1u, w[2] = abi::kPipeNone, w[3] = w[4] = 0u, w[5] = color[i].handle, w[6] = color[i].level, w[7] = color[i].layer, w[8] = static_cast<uint32_t>(raw ? raw_view(color[i].view, fmt) : color[i].view);
        emit(key_of(GpuCmdOp::kPipeSetTargets), w, view ? 9u : 8u);
        const GLenum base = g.dfb.bases[i];
        const bool alpha = base == GL_RGBA || base == GL_ALPHA || base == GL_LUMINANCE_ALPHA;
        hdr(w, GpuCmdOp::kPipeSetBlend, 10);
        w[1] = w[2] = 0u, w[3] = w[4] = w[6] = w[7] = static_cast<uint32_t>(abi::PipeBlendFactor::kOne);
        w[5] = w[8] = static_cast<uint32_t>(abi::PipeBlendEq::kAdd), w[9] = g.color_mask_all ? g.blend[i].mask & (alpha ? 0xfu : 0x7u) : 0u;
        emit(key_of(GpuCmdOp::kPipeSetBlend), w, 10);
    }
    hdr(w, GpuCmdOp::kPipeClear, 8);
    w[1] = abi::kPipeClearColor, w[6] = w[7] = 0u;
    for (int c = 0; c < 4; ++c) {
        float f;
        __builtin_memcpy(&f, &v[c], 4);
        w[2 + c] = fmt_is_int(fmt) || fmt_is_float(fmt) || fmt_is_snorm(fmt) ? v[c] : fbits(sat(f));
    }
    push_words(w, 8);
}

bool glsl_clear(GLbitfield mask, bool force) {
    GlContext& g = ctx();
    GlImagePlace color[kMaxDrawBuffers];
    if (!g.glsl || !(force || window_in_part(g) || glsl_active() || ff_pipe_active() || g.scissor_en || color_write_mask(g, true) != 0xf || !g.depth_write ||
                    g.stencil_writemask != 0xffu || draw_targets(color) > 1u)) return false;
    emit_fragment_ops();
    emit_depth_stencil(true);
    bool clr_c = (mask & GL_COLOR_BUFFER_BIT) != 0u && color_write_mask(g) != 0u && fb_any_draw_buffer(g) && (!g.bound_fbo || g.dfb.ncolors);
    if (clr_c && draw_int(g)) { // each buffer to the value of its type
        for (uint32_t i = 0; i < g.dfb.ncolors; ++i) {
            uint32_t v[4];
            for (int c = 0; c < 4; ++c) v[c] = fmt_is_int(g.dfb.fmts[i]) ? g.clear_int[c] : fbits(g.clear_color[c]);
            glsl_clear_color(i, v);
        }
        emit_fragment_ops(), emit_depth_stencil(true);
        clr_c = false;
    }
    const bool clr_d = (mask & GL_DEPTH_BUFFER_BIT) != 0u && g.depth_write && active_has_depth(g);
    const bool clr_s = (mask & GL_STENCIL_BUFFER_BIT) != 0u && active_zs_24s8(g) && active_has_stencil(g) &&
                       g.stencil_writemask != 0u;
    if (!clr_c && !clr_d && !clr_s) return true;
    const bool full_masks = (!clr_c || color_write_mask(g, true) == 0xfu) && (!clr_s || g.stencil_writemask == 0xffu);
    auto send_clear = [&](uint32_t cm) {
        uint32_t w[8];
        hdr(w, GpuCmdOp::kPipeClear, 8);
        w[1] = cm;
        for (int i = 0; i < 4; ++i) w[2 + i] = fbits(draw_unclamped(g) ? g.clear_color[i] : sat(g.clear_color[i]));
        if (!g.bound_fbo && g.win_rgb) w[5] = fbits(1.0f); // the window's alpha stays 1 for copies of it
        w[6] = fbits(g.clear_depth), w[7] = g.clear_stencil;
        push_words(w, 8);
        if (const uint32_t front = cm & abi::kPipeClearColor ? second_buffer() : 0u) {
            w[1] = cm & ~(abi::kPipeClearDepth | abi::kPipeClearStencil);
            with_target(front, [&] { push_words(w, 8); });
        }
    };
    if (full_masks) {
        send_clear((clr_c ? abi::kPipeClearColor : 0u) | (clr_d ? abi::kPipeClearDepth : 0u) |
                   (clr_s ? abi::kPipeClearStencil : 0u) | abi::kPipeClearNoMasks);
    } else {
        if (clr_c || clr_s) {
            send_clear((clr_c ? abi::kPipeClearColor : 0u) | (clr_s ? abi::kPipeClearStencil : 0u));
        }
        if (clr_d) send_clear(abi::kPipeClearDepth | abi::kPipeClearNoMasks);
    }
    return true;
}

uint32_t image_units() { return S() ? S()->opt.max_combined_texture_units : 0u; }

uint32_t attrib_bytes(GLint size, GLenum type) { return elem_bytes(size == GL_BGRA ? 4 : size, type); }

bool glsl_get_integer(GLenum pname, GLint* params) {
    GlContext& g = ctx();
    const GlslState* st = g.glsl;
    if (!st) return false;
    const sl::Options& o = st->opt;
    if (ubo_get_integer(pname, o, *params)) return true;
    if (GLint v; storage_get_integer(pname, o, v)) return *params = v, true;
    if (GLint v; tess_get_integer(pname, o, v)) return *params = v, true;
    switch (pname) {
    case GL_CURRENT_PROGRAM: *params = static_cast<GLint>(st->cur_name); return true;
    case GL_PROGRAM_PIPELINE_BINDING: *params = static_cast<GLint>(ctx().bound_pipeline); return true;
    case GL_MAX_VERTEX_ATTRIB_BINDINGS: *params = static_cast<GLint>(kMaxAttribs); return true;
    case GL_MAX_VERTEX_ATTRIB_RELATIVE_OFFSET: *params = static_cast<GLint>(kMaxVertexStride - 1u); return true;
    case GL_MAX_VERTEX_ATTRIB_STRIDE: *params = 0x7fffffff; return true; // elements too far apart for the pipe are copied
    case GL_MAX_VERTEX_ATTRIBS: *params = static_cast<GLint>(o.max_vertex_attribs); return true;
    case GL_MAX_TEXTURE_IMAGE_UNITS: *params = static_cast<GLint>(o.max_texture_image_units); return true;
    case GL_MAX_VERTEX_TEXTURE_IMAGE_UNITS: *params = static_cast<GLint>(o.max_vertex_texture_units); return true;
    case GL_MAX_COMBINED_TEXTURE_IMAGE_UNITS: *params = static_cast<GLint>(o.max_combined_texture_units); return true;
    case GL_MAX_VERTEX_UNIFORM_COMPONENTS:
    case GL_MAX_FRAGMENT_UNIFORM_COMPONENTS: *params = static_cast<GLint>(sl::stage_uniform_components(o)); return true;
    case GL_MAX_UNIFORM_LOCATIONS: *params = static_cast<GLint>(o.max_uniform_locations); return true;
    case GL_MAX_SUBROUTINES: *params = static_cast<GLint>(o.max_subroutines); return subroutine_ok();
    case GL_MAX_SUBROUTINE_UNIFORM_LOCATIONS: *params = static_cast<GLint>(o.max_subroutine_locations); return subroutine_ok();
    case GL_MAX_VARYING_FLOATS: *params = static_cast<GLint>(o.max_varying_vec4s * 4u); return true;
    // GL_ARB_ES2_compatibility: vec4 counts, an online compiler and no binary formats
    case GL_MAX_VERTEX_UNIFORM_VECTORS:
    case GL_MAX_FRAGMENT_UNIFORM_VECTORS: *params = static_cast<GLint>(sl::stage_uniform_components(o) / 4u); return true;
    case GL_MAX_VARYING_VECTORS: *params = static_cast<GLint>(o.max_varying_vec4s); return true;
    case GL_SHADER_COMPILER: *params = GL_TRUE; return true;
    case GL_NUM_SHADER_BINARY_FORMATS: *params = spirv_ok(); return true;
    case GL_SHADER_BINARY_FORMATS:
        if (spirv_ok()) *params = GL_SHADER_BINARY_FORMAT_SPIR_V;
        return true;
    case GL_NUM_SPIR_V_EXTENSIONS:
        for (*params = 0; spirv_extension_name(static_cast<uint32_t>(*params));) ++*params;
        return spirv_ok();
    case GL_NUM_PROGRAM_BINARY_FORMATS: *params = 1; return true;
    case GL_PROGRAM_BINARY_FORMATS: *params = GL_PROGRAM_BINARY_FORMAT_KRNL; return true;
    case GL_IMPLEMENTATION_COLOR_READ_FORMAT: case GL_IMPLEMENTATION_COLOR_READ_TYPE: {
        if ((g.read_fbo && g.rfb.status != GL_FRAMEBUFFER_COMPLETE) || !fb_read_color(g)) return set_err(GL_INVALID_OPERATION), true;
        const abi::PipeFmt f = g.read_fbo ? g.rfb.color_fmt : kColorFmt;
        GLenum format = GL_RGBA, type = GL_UNSIGNED_BYTE;
        if (fmt_is_int(f)) copy_transfer(f, format, type);
        *params = static_cast<GLint>(pname == GL_IMPLEMENTATION_COLOR_READ_FORMAT ? format : type);
        return true;
    }
    case GL_MAX_DRAW_BUFFERS: *params = static_cast<GLint>(o.max_draw_buffers); return true;
    case GL_MAX_DUAL_SOURCE_DRAW_BUFFERS: *params = static_cast<GLint>(max_dual_source(g)); return max_dual_source(g);
    case GL_MAX_TEXTURE_COORDS: *params = static_cast<GLint>(o.max_texture_coords); return true;
    case GL_MAX_TRANSFORM_FEEDBACK_INTERLEAVED_COMPONENTS: *params = static_cast<GLint>(max_cap_comps()); return xfb_ok();
    case GL_MAX_TRANSFORM_FEEDBACK_SEPARATE_COMPONENTS: *params = static_cast<GLint>(max_cap_sep_comps()); return xfb_ok();
    case GL_MAX_TRANSFORM_FEEDBACK_BUFFERS: case GL_MAX_TRANSFORM_FEEDBACK_SEPARATE_ATTRIBS: *params = sl::kMaxCaptureBuffers; return xfb_ok();
    case GL_MAX_VERTEX_STREAMS: *params = static_cast<GLint>(vertex_streams()); return xfb_ok();
    case GL_MAX_GEOMETRY_SHADER_INVOCATIONS: *params = static_cast<GLint>(o.max_geometry_invocations); return o.gpu_shader5;
    case GL_FRAGMENT_INTERPOLATION_OFFSET_BITS: *params = 4; return o.gpu_shader5;
    case GL_MAX_GEOMETRY_TEXTURE_IMAGE_UNITS: *params = static_cast<GLint>(o.max_geometry_texture_units); return gs_ok();
    case GL_MAX_GEOMETRY_UNIFORM_COMPONENTS: *params = static_cast<GLint>(sl::stage_uniform_components(o)); return gs_ok();
    case GL_MAX_GEOMETRY_OUTPUT_VERTICES: *params = static_cast<GLint>(o.max_geometry_vertices); return gs_ok();
    case GL_MAX_GEOMETRY_TOTAL_OUTPUT_COMPONENTS: *params = static_cast<GLint>(o.max_geometry_components); return gs_ok();
    case GL_MAX_VERTEX_OUTPUT_COMPONENTS: case GL_MAX_GEOMETRY_INPUT_COMPONENTS:
    case GL_MAX_GEOMETRY_OUTPUT_COMPONENTS: case GL_MAX_FRAGMENT_INPUT_COMPONENTS:
        *params = static_cast<GLint>(o.max_varying_vec4s * 4u); return gs_ok();
    default: return false;
    }
}

} // namespace glint

using namespace glint;
namespace sl = gpu::shader::glsl;

// --- GL 2.0 API ---------------------------------------------------------------------------------

// GL_ARB_ES2_compatibility: the compiler stays resident; all precisions are IEEE single floats and 32-bit integers.
void glReleaseShaderCompiler() { (void)begin_reject(); }

void glShaderBinary(GLsizei count, const GLuint* shaders, GLenum format, const void* binary, GLsizei length) {
    if (begin_reject()) return;
    if (count < 0 || length < 0) return set_err(GL_INVALID_VALUE);
    for (GLsizei i = 0; i < count; ++i)
        if (!shader(shaders ? shaders[i] : 0u)) return;
    if (format != GL_SHADER_BINARY_FORMAT_SPIR_V || !spirv_ok()) return set_err(GL_INVALID_ENUM);
    const size_t words = static_cast<size_t>(length) / 4u;
    uint32_t head[5] = {};
    if (binary && words >= 5u) __builtin_memcpy(head, binary, sizeof(head)); // the pointer may be unaligned
    if (length % 4 || !gpu::shader::spirv_header(head, 5)) return set_err(GL_INVALID_VALUE);
    for (GLsizei i = 0; i < count; ++i) {
        ShaderObj& s = *shader(shaders[i]);
        s.src.clear(), s.sh = sl::Shader{};
        s.compiled = s.specialized = s.spirv = false;
        if (!s.module.resize(words)) return s.module.clear(), set_err(GL_OUT_OF_MEMORY);
        __builtin_memcpy(s.module.data(), binary, words * 4u);
        s.spirv = true;
    }
}

void glSpecializeShader(GLuint shader_name, const GLchar* entry, GLuint count, const GLuint* index, const GLuint* value) {
    if (begin_reject()) return;
    ShaderObj* s = shader(shader_name);
    if (!s) return;
    if (!s->spirv || s->specialized) return set_err(GL_INVALID_OPERATION);
    if (!entry || (count && (!index || !value))) return set_err(GL_INVALID_VALUE);
    const gpu::shader::Stage stage = kStageKinds[stage_of(s->type)].stage;
    using Found = gpu::shader::SpirvEntry;
    const Found f = gpu::shader::spirv_find_entry(s->module.data(), s->module.size(), entry, stage, index, count);
    if (f != Found::kFound) return set_err(f == Found::kStage ? GL_INVALID_OPERATION : GL_INVALID_VALUE);
    s->sh = sl::Shader{};
    sl::compile_spirv(stage, s->module.data(), s->module.size(), {entry, index, value, count}, S()->opt, s->sh);
    s->compiled = s->specialized = built(s->sh);
    if (s->specialized) s->module = {};
}

void glGetShaderPrecisionFormat(GLenum shadertype, GLenum precisiontype, GLint* range, GLint* precision) {
    if (begin_reject()) return;
    if (shadertype != GL_VERTEX_SHADER && shadertype != GL_FRAGMENT_SHADER) return set_err(GL_INVALID_ENUM);
    const bool fl = precisiontype >= GL_LOW_FLOAT && precisiontype <= GL_HIGH_FLOAT;
    if (!fl && (precisiontype < GL_LOW_INT || precisiontype > GL_HIGH_INT)) return set_err(GL_INVALID_ENUM);
    if (range) range[0] = fl ? 127 : 31, range[1] = fl ? 127 : 30;
    if (precision) *precision = fl ? 23 : 0;
}

GLuint glCreateShader(GLenum type) {
    if (begin_reject()) return 0u;
    if (!has_glsl(ctx())) { set_err(GL_INVALID_OPERATION); return 0; }
    if (stage_of(type) == kBindStages) return set_err(GL_INVALID_ENUM), 0u;
    ShaderObj* s = gpu::make<ShaderObj>();
    if (!s) { set_err(GL_OUT_OF_MEMORY); return 0; }
    s->type = type;
    const GLuint name = new_name({kObjShader, s, nullptr});
    if (!name) { gpu::destroy(s); set_err(GL_OUT_OF_MEMORY); }
    return name;
}

void glShaderSource(GLuint shader_name, GLsizei count, const GLchar* const* strings, const GLint* lengths) {
    if (begin_reject()) return;
    ShaderObj* s = shader(shader_name);
    if (!s) return;
    if (count < 0 || (count && !strings)) return set_err(GL_INVALID_VALUE);
    s->src.clear();
    if (s->spirv) s->module = {}, s->spirv = s->specialized = false;
    for (GLsizei i = 0; i < count; ++i) {
        if (!strings[i]) continue;
        const size_t n = lengths && lengths[i] >= 0 ? static_cast<size_t>(lengths[i]) : cstr_len(strings[i]);
        s->src.append(strings[i], n);
    }
    if (s->src.failed()) set_err(GL_OUT_OF_MEMORY);
}

void glCompileShader(GLuint shader_name) {
    if (begin_reject()) return;
    ShaderObj* s = shader(shader_name);
    if (!s) return;
    if (s->spirv) return set_err(GL_INVALID_OPERATION);
    const gpu::shader::Stage stage = kStageKinds[stage_of(s->type)].stage;
    s->sh = sl::Shader{};
    sl::compile(stage, s->src.data(), s->src.size(), S()->opt, s->sh);
    s->compiled = built(s->sh);
}

void glDeleteShader(GLuint shader_name) {
    if (begin_reject()) return;
    if (!shader_name) return;
    ShaderObj* s = shader(shader_name);
    if (!s) return;
    s->del = true;
    if (!s->refs) free_shader(shader_name);
}

GLboolean glIsShader(GLuint name) {
    if (begin_reject()) return GL_FALSE;
    const Obj* o = obj(name);
    return o && o->kind == kObjShader ? GL_TRUE : GL_FALSE;
}

void glGetShaderiv(GLuint shader_name, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    ShaderObj* s = shader(shader_name);
    if (!s || !params) return;
    switch (pname) {
    case GL_SHADER_TYPE: *params = static_cast<GLint>(s->type); break;
    case GL_DELETE_STATUS: *params = s->del; break;
    case GL_COMPILE_STATUS: *params = s->compiled; break;
    case GL_INFO_LOG_LENGTH: *params = log_len(s->sh.log); break;
    case GL_SHADER_SOURCE_LENGTH: *params = s->src.size() ? static_cast<GLint>(s->src.size() + 1u) : 0; break;
    case GL_SPIR_V_BINARY:
        if (spirv_ok()) *params = s->spirv;
        else set_err(GL_INVALID_ENUM);
        break;
    default: set_err(GL_INVALID_ENUM); break;
    }
}

void glGetShaderInfoLog(GLuint shader_name, GLsizei bufsize, GLsizei* length, GLchar* log) {
    if (begin_reject()) return;
    ShaderObj* s = shader(shader_name);
    if (!s) return;
    if (bufsize < 0) return set_err(GL_INVALID_VALUE);
    const size_t n = s->sh.log.size() ? s->sh.log.size() - 1u : 0u;
    copy_str(s->sh.log.data(), n, bufsize, length, log);
}

void glGetShaderSource(GLuint shader_name, GLsizei bufsize, GLsizei* length, GLchar* source) {
    if (begin_reject()) return;
    ShaderObj* s = shader(shader_name);
    if (!s) return;
    if (bufsize < 0) return set_err(GL_INVALID_VALUE);
    copy_str(s->src.data(), s->src.size(), bufsize, length, source);
}

GLuint glCreateProgram() {
    if (begin_reject()) return 0u;
    if (!has_glsl(ctx())) { set_err(GL_INVALID_OPERATION); return 0; }
    ProgObj* p = gpu::make<ProgObj>();
    if (!p) { set_err(GL_OUT_OF_MEMORY); return 0; }
    const GLuint name = new_name({kObjProgram, nullptr, p});
    if (!name) { gpu::destroy(p); set_err(GL_OUT_OF_MEMORY); }
    return name;
}

void glAttachShader(GLuint prog, GLuint shader_name) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    ShaderObj* s = p ? shader(shader_name) : nullptr;
    if (!s) return;
    for (GLuint a : p->attached)
        if (a == shader_name) return set_err(GL_INVALID_OPERATION);
    if (!p->attached.push(shader_name)) return set_err(GL_OUT_OF_MEMORY);
    ++s->refs;
}

void glDetachShader(GLuint prog, GLuint shader_name) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p || !shader(shader_name)) return;
    for (size_t i = 0; i < p->attached.size(); ++i) {
        if (p->attached[i] != shader_name) continue;
        p->attached[i] = p->attached.back();
        p->attached.pop();
        shader_unref(shader_name);
        return;
    }
    set_err(GL_INVALID_OPERATION);
}

namespace {


// First byte of a program binary: the stages that are the application's own; 0 alone for a program without shaders
constexpr uint8_t kBinVs = 1, kBinFs = 2, kBinExec = 4;

// What else the compiler's output depends on: the capabilities of the pipe and the profile
uint32_t binary_key() {
    const auto* b = reinterpret_cast<const uint8_t*>(&ctx().pipe_caps);
    uint32_t h = 0x811c9dc5u ^ static_cast<uint32_t>(ctx().core);
    for (size_t i = 0; i < sizeof(abi::PipeCaps); ++i) h = (h ^ b[i]) * 0x01000193u;
    return h;
}

bool program_binary(const ProgObj& p, Vec<uint8_t>& out) {
    Vec<uint8_t> body;
    if (p.exec && !sl::save(p.prg, binary_key(), body)) return false;
    return out.push(static_cast<uint8_t>((p.own_vs ? kBinVs : 0) | (p.own_fs ? kBinFs : 0) | (p.exec ? kBinExec : 0))) &&
           out.append(body.data(), body.size());
}

} // namespace

void glLinkProgram(GLuint prog) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (xfb_uses_program(prog)) return set_err(GL_INVALID_OPERATION);
    link_program(*p);
}

void glUseProgram(GLuint prog) {
    if (gl_compile([=] { glUseProgram(prog); })) return;
    GlslState* st = S();
    if (!st) { if (prog) set_err(GL_INVALID_OPERATION); return; }
    ProgObj* p = nullptr;
    if (prog) {
        p = program(prog);
        if (!p) return;
        if (!p->linked) return set_err(GL_INVALID_OPERATION);
    }
    if (ctx().in_begin || ctx().xfb.recording()) return set_err(GL_INVALID_OPERATION);
    flush_tris();
    // Finish collected vertices while their program is still alive. A switch
    // between two pipe programs stays ordered in the same command stream.
    // Preserve the submit boundary when entering or leaving legacy 3D.
    if (prog && st->cur_name && (ctx().caps & abi::kDrmCapBufferedFlip) && has_glsl(ctx()) && !old_3d(ctx())) glsl_imm_flush();
    else flush_cs();
    state_changed(kSgAll);
    const GLuint old_name = st->cur_name;
    ProgObj* old = old_name ? st->cur : nullptr;
    st->cur = p, st->cur_name = prog, st->pipe_stale = !prog;
    if (old && old != p && old->del && !old->pipe_refs) free_program(old_name);
    subroutines_reset(~0u);
}

void glValidateProgram(GLuint prog) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    const bool clash = p->linked && units_clash(*p);
    p->validated = p->linked && !clash;
    if (p->validated) p->log.clear();
    else set_log(p->log, clash ? "error: samplers of different types use the same texture image unit" : "error: program is not linked");
}

void glDeleteProgram(GLuint prog) {
    if (begin_reject()) return;
    if (!prog) return;
    ProgObj* p = program(prog);
    if (!p) return;
    p->del = true;
    if (S()->cur_name != prog && !p->pipe_refs) free_program(prog);
}

GLboolean glIsProgram(GLuint name) {
    if (begin_reject()) return GL_FALSE;
    const Obj* o = obj(name);
    return o && o->kind == kObjProgram ? GL_TRUE : GL_FALSE;
}

void glGetProgramiv(GLuint prog, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p || !params) return;
    const sl::Program& g = p->prg;
    GLint maxlen = 0;
    if (pname == GL_COMPUTE_WORK_GROUP_SIZE && compute_ok() && !p->linked) return set_err(GL_INVALID_OPERATION);
    if (ubo_program_iv(g, pname, params) || storage_program_iv(g, pname, params) || tess_program_iv(g, p->linked, pname, params)) return;
    switch (pname) {
    case GL_DELETE_STATUS: *params = p->del; break;
    case GL_LINK_STATUS: *params = p->linked; break;
    case GL_VALIDATE_STATUS: *params = p->validated; break;
    case GL_PROGRAM_SEPARABLE: *params = p->separable; break;
    case GL_PROGRAM_BINARY_RETRIEVABLE_HINT: *params = p->linked_retrievable; break;
    case GL_PROGRAM_BINARY_LENGTH: {
        Vec<uint8_t> bin;
        if (p->linked && !program_binary(*p, bin)) return set_err(GL_OUT_OF_MEMORY);
        *params = static_cast<GLint>(bin.size());
        break;
    }
    case GL_INFO_LOG_LENGTH: *params = log_len(p->log); break;
    case GL_ATTACHED_SHADERS: *params = static_cast<GLint>(p->attached.size()); break;
    case GL_ACTIVE_UNIFORMS: *params = p->linked ? static_cast<GLint>(g.active_uniforms) : 0; break;
    case GL_ACTIVE_ATTRIBUTES: *params = p->linked ? static_cast<GLint>(g.attribs.size()) : 0; break;
    case GL_ACTIVE_UNIFORM_MAX_LENGTH:
        for (uint32_t i = 0; i < g.active_uniforms; ++i) {
            const sl::Uniform& u = g.uniforms[i];
            const GLint n = static_cast<GLint>(cstr_len(g.str(u.name)) + (g.suffixed(u.name, u.is_array) ? 4u : 1u));
            maxlen = n > maxlen ? n : maxlen;
        }
        *params = p->linked ? maxlen : 0;
        break;
    case GL_ACTIVE_ATTRIBUTE_MAX_LENGTH:
        for (const sl::Attribute& a : g.attribs) {
            const GLint n = static_cast<GLint>(cstr_len(g.str(a.name)) + 1u);
            maxlen = n > maxlen ? n : maxlen;
        }
        *params = p->linked ? maxlen : 0;
        break;
    case GL_GEOMETRY_VERTICES_OUT: case GL_GEOMETRY_INPUT_TYPE: case GL_GEOMETRY_OUTPUT_TYPE: case GL_GEOMETRY_SHADER_INVOCATIONS: {
        if (!(pname == GL_GEOMETRY_SHADER_INVOCATIONS ? gs5_ok() : gs_ok())) return set_err(GL_INVALID_ENUM);
        if (!p->linked || !g.has_gs) return set_err(GL_INVALID_OPERATION);
        *params = static_cast<GLint>(pname == GL_GEOMETRY_VERTICES_OUT ? g.gs.gs_max_vertices
                                     : pname == GL_GEOMETRY_SHADER_INVOCATIONS ? g.gs.gs_invocations
                                     : pname == GL_GEOMETRY_INPUT_TYPE ? gs_mode(g.gs.gs_in)
                                     : g.gs.gs_out == gpu::shader::GsPrim::kPoints ? GL_POINTS
                                     : g.gs.gs_out == gpu::shader::GsPrim::kLines ? GL_LINE_STRIP : GL_TRIANGLE_STRIP);
        break;
    }
    case GL_TRANSFORM_FEEDBACK_BUFFER_MODE:
        *params = static_cast<GLint>(p->prg.capture_separate ? GL_SEPARATE_ATTRIBS : GL_INTERLEAVED_ATTRIBS);
        break;
    case GL_TRANSFORM_FEEDBACK_VARYINGS: *params = static_cast<GLint>(g.captured.size()); break;
    case GL_TRANSFORM_FEEDBACK_VARYING_MAX_LENGTH:
        for (const sl::Captured& c : g.captured) {
            const GLint n = static_cast<GLint>(cstr_len(g.str(c.name)) + 1u);
            maxlen = n > maxlen ? n : maxlen;
        }
        *params = maxlen;
        break;
    default: set_err(GL_INVALID_ENUM); break;
    }
}

void glGetProgramInfoLog(GLuint prog, GLsizei bufsize, GLsizei* length, GLchar* log) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (bufsize < 0) return set_err(GL_INVALID_VALUE);
    copy_str(p->log.data(), p->log.size() ? p->log.size() - 1u : 0u, bufsize, length, log);
}

void glGetAttachedShaders(GLuint prog, GLsizei maxcount, GLsizei* count, GLuint* shaders) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (maxcount < 0) return set_err(GL_INVALID_VALUE);
    GLsizei n = 0;
    for (; n < maxcount && static_cast<size_t>(n) < p->attached.size(); ++n)
        if (shaders) shaders[n] = p->attached[static_cast<size_t>(n)];
    if (count) *count = n;
}

namespace {

// Stores a location requested for the next link
void bind_name(ProgObj& p, Vec<uint32_t>& off, Vec<uint32_t>& loc, const char* name, uint32_t index) {
    const size_t n = cstr_len(name);
    for (size_t i = 0; i < off.size(); ++i)
        if (str_eq(name, n, p.bind_names.data() + off[i])) { loc[i] = index; return; }
    off.push(static_cast<uint32_t>(p.bind_names.size()));
    loc.push(index);
    p.bind_names.append(name, n + 1u);
    if (p.bind_names.failed() || off.failed() || loc.failed()) set_err(GL_OUT_OF_MEMORY);
}

} // namespace

void glBindAttribLocation(GLuint prog, GLuint index, const GLchar* name) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p || !name) return;
    if (index >= kMaxAttribs) return set_err(GL_INVALID_VALUE);
    if (name[0] == 'g' && name[1] == 'l' && name[2] == '_') return set_err(GL_INVALID_OPERATION);
    bind_name(*p, p->bind_off, p->bind_loc, name, index);
}

void glBindFragDataLocation(GLuint prog, GLuint color, const GLchar* name) { glBindFragDataLocationIndexed(prog, color, 0, name); }

void glBindFragDataLocationIndexed(GLuint prog, GLuint color, GLuint index, const GLchar* name) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p || !name) return;
    const sl::Options& o = S()->opt;
    if (index > 1u || color >= (index ? o.max_dual_source_draw_buffers : o.max_draw_buffers)) return set_err(GL_INVALID_VALUE);
    if (name[0] == 'g' && name[1] == 'l' && name[2] == '_') return set_err(GL_INVALID_OPERATION);
    bind_name(*p, p->frag_off, p->frag_loc, name, color | (index ? kFragIndex1 : 0u));
}

void glTransformFeedbackVaryings(GLuint prog, GLsizei count, const GLchar* const* names, GLenum mode) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (!xfb_ok() || (mode != GL_INTERLEAVED_ATTRIBS && mode != GL_SEPARATE_ATTRIBS)) return set_err(GL_INVALID_ENUM);
    if (count < 0 || (mode == GL_SEPARATE_ATTRIBS && count > static_cast<GLsizei>(sl::kMaxCaptureBuffers)))
        return set_err(GL_INVALID_VALUE);
    uint32_t skip, buffers = 1;
    for (GLsizei i = 0; i < count; ++i) {
        if (!sl::capture_layout_name(names[i], skip)) continue;
        if (mode == GL_SEPARATE_ATTRIBS || (!skip && ++buffers > sl::kMaxCaptureBuffers)) return set_err(GL_INVALID_OPERATION);
    }
    p->cap_names.clear(), p->cap_off.clear();
    p->cap_separate = mode == GL_SEPARATE_ATTRIBS;
    for (GLsizei i = 0; i < count; ++i) {
        if (!p->cap_off.push(static_cast<uint32_t>(p->cap_names.size())) ||
            !p->cap_names.append(names[i], cstr_len(names[i]) + 1u))
            return set_err(GL_OUT_OF_MEMORY);
    }
}

void glGetTransformFeedbackVarying(GLuint prog, GLuint index, GLsizei bufsize, GLsizei* length, GLsizei* size, GLenum* type,
                                   GLchar* name) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (index >= p->prg.captured.size() || bufsize < 0) return set_err(GL_INVALID_VALUE);
    const sl::Captured& c = p->prg.captured[index];
    const char* nm = p->prg.str(c.name);
    copy_str(nm, cstr_len(nm), bufsize, length, name);
    if (size) *size = static_cast<GLsizei>(c.size);
    if (type) *type = static_cast<GLenum>(c.type);
}

namespace {
GLint frag_output(GLuint prog, const GLchar* name, uint32_t& index) {
    if (begin_reject()) return -1;
    ProgObj* p = program(prog);
    if (!p) return -1;
    if (!p->linked) { set_err(GL_INVALID_OPERATION); return -1; }
    if (!name || (name[0] == 'g' && name[1] == 'l' && name[2] == '_')) return -1;
    return sl::find_frag_output(p->prg, name, cstr_len(name), &index);
}
} // namespace

GLint glGetFragDataLocation(GLuint prog, const GLchar* name) {
    uint32_t index = 0;
    return frag_output(prog, name, index);
}

GLint glGetFragDataIndex(GLuint prog, const GLchar* name) {
    uint32_t index = 0;
    return frag_output(prog, name, index) < 0 ? -1 : static_cast<GLint>(index);
}

GLint glGetAttribLocation(GLuint prog, const GLchar* name) {
    if (begin_reject()) return -1;
    ProgObj* p = program(prog);
    if (!p) return -1;
    if (!p->linked) { set_err(GL_INVALID_OPERATION); return -1; }
    if (!name || (name[0] == 'g' && name[1] == 'l' && name[2] == '_')) return -1;
    return sl::find_attrib(p->prg, name, cstr_len(name));
}

void glGetActiveAttrib(GLuint prog, GLuint index, GLsizei bufsize, GLsizei* length, GLint* size, GLenum* type,
                       GLchar* name) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (!p->linked || index >= p->prg.attribs.size() || bufsize < 0) return set_err(GL_INVALID_VALUE);
    const sl::Attribute& a = p->prg.attribs[index];
    const char* nm = p->prg.str(a.name);
    copy_str(nm, cstr_len(nm), bufsize, length, name);
    if (size) *size = static_cast<GLint>(a.array);
    if (type) *type = static_cast<GLenum>(a.type);
}

GLint glGetUniformLocation(GLuint prog, const GLchar* name) {
    if (begin_reject()) return -1;
    ProgObj* p = program(prog);
    if (!p) return -1;
    if (!p->linked) { set_err(GL_INVALID_OPERATION); return -1; }
    if (!name || (name[0] == 'g' && name[1] == 'l' && name[2] == '_')) return -1;
    uint32_t u, e;
    if (!sl::find_uniform(p->prg, name, cstr_len(name), u, e) || p->prg.uniforms[u].location == sl::kNoSlot) return -1;
    return static_cast<GLint>(p->prg.uniforms[u].location + e);
}

void glGetActiveUniform(GLuint prog, GLuint index, GLsizei bufsize, GLsizei* length, GLint* size, GLenum* type,
                        GLchar* name) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (!p->linked || index >= p->prg.active_uniforms || bufsize < 0) return set_err(GL_INVALID_VALUE);
    const sl::Uniform& u = p->prg.uniforms[index];
    const char* nm = p->prg.str(u.name);
    Vec<char> full;
    full.append(nm, cstr_len(nm));
    if (p->prg.suffixed(u.name, u.is_array)) full.append("[0]", 3);
    copy_str(full.data(), full.size(), bufsize, length, name);
    if (size) *size = static_cast<GLint>(u.array);
    if (type) *type = static_cast<GLenum>(u.type);
}

namespace {

template <class T> void get_uniform(GLuint prog, GLint loc, T* params) {
    ProgObj* p = program(prog);
    if (!p || !params) return;
    if (!p->linked) return set_err(GL_INVALID_OPERATION);
    if (loc < 0 || static_cast<uint32_t>(loc) >= p->prg.locations.size()) return set_err(GL_INVALID_OPERATION);
    const uint32_t ui = p->prg.locations[static_cast<uint32_t>(loc)].uniform, e = p->prg.locations[static_cast<uint32_t>(loc)].element;
    if (ui >= p->prg.uniforms.size()) return set_err(GL_INVALID_OPERATION);
    const sl::Uniform& u = p->prg.uniforms[ui];
    const bool opaque = is_sampler_type(u.type) || u.image != sl::kNoSlot;
    const bool dbl = sl::is_double(u.type);
    if (!pack_fits((opaque ? 1u : u.cols * u.rows) * sizeof(T))) return set_err(GL_INVALID_OPERATION);
    if (is_sampler_type(u.type)) {
        params[0] = static_cast<T>(u.sampler + e < p->units.size() ? p->units[u.sampler + e] : 0);
        return;
    }
    if (u.image != sl::kNoSlot) {
        params[0] = static_cast<T>(u.image + e < p->image_unit.size() ? p->image_unit[u.image + e] : 0);
        return;
    }
    const bool fl = !dbl && (is_float_type(u.type) || is_mat_type(u.type));
    for (uint32_t c = 0; c < u.cols; ++c)
        for (uint32_t r = 0; r < u.rows; ++r) {
            const uint32_t at = (e * u.cols + c) * u.col_slots() * 4u + (dbl ? r * 2u : r), w = load_uniform(*p, u, at);
            const uint32_t hi = dbl ? load_uniform(*p, u, at + 1u) : 0u;
            const double f = dbl ? __builtin_bit_cast(double, uint64_t{hi} << 32 | w) : __builtin_bit_cast(float, w);
            T& out = params[c * u.rows + r];
            // Floats round to the nearest integer, at most the ends of its range (GL 4.5 section 2.2.2)
            if (!fl && !dbl) out = is_uint_type(u.type) ? static_cast<T>(w) : static_cast<T>(static_cast<int32_t>(w));
            else if constexpr (__is_same(T, GLuint)) out = !(f > 0.0) ? 0u : f >= 4294967295.0 ? ~0u : static_cast<T>(f + 0.5);
            else if constexpr (__is_same(T, GLint)) out = f >= 2147483647.0 ? 0x7fffffff : f <= -2147483648.0 ? -0x7fffffff - 1 : static_cast<T>(f < 0.0 ? f - 0.5 : f + 0.5);
            else out = static_cast<T>(f);
        }
}

} // namespace

void glGetUniformfv(GLuint prog, GLint loc, GLfloat* params) {
    if (begin_reject()) return;
    get_uniform(prog, loc, params);
}
void glGetUniformdv(GLuint prog, GLint loc, GLdouble* params) {
    if (begin_reject()) return;
    get_uniform(prog, loc, params);
}
void glGetUniformiv(GLuint prog, GLint loc, GLint* params) {
    if (begin_reject()) return;
    get_uniform(prog, loc, params);
}
void glGetUniformuiv(GLuint prog, GLint loc, GLuint* params) {
    if (begin_reject()) return;
    get_uniform(prog, loc, params);
}

void glUniform1f(GLint l, GLfloat a) { set_uniform(l, 1, 1, &a, GL_FLOAT); }
void glUniform2f(GLint l, GLfloat a, GLfloat b) { const GLfloat v[2] = {a, b}; set_uniform(l, 2, 1, v, GL_FLOAT); }
void glUniform3f(GLint l, GLfloat a, GLfloat b, GLfloat c) { const GLfloat v[3] = {a, b, c}; set_uniform(l, 3, 1, v, GL_FLOAT); }
void glUniform4f(GLint l, GLfloat a, GLfloat b, GLfloat c, GLfloat d) {
    const GLfloat v[4] = {a, b, c, d};
    set_uniform(l, 4, 1, v, GL_FLOAT);
}
void glUniform1i(GLint l, GLint a) { set_uniform(l, 1, 1, &a, GL_INT); }
void glUniform2i(GLint l, GLint a, GLint b) { const GLint v[2] = {a, b}; set_uniform(l, 2, 1, v, GL_INT); }
void glUniform3i(GLint l, GLint a, GLint b, GLint c) { const GLint v[3] = {a, b, c}; set_uniform(l, 3, 1, v, GL_INT); }
void glUniform4i(GLint l, GLint a, GLint b, GLint c, GLint d) {
    const GLint v[4] = {a, b, c, d};
    set_uniform(l, 4, 1, v, GL_INT);
}
void glUniform1fv(GLint l, GLsizei n, const GLfloat* v) { set_uniform(l, 1, n, v, GL_FLOAT); }
void glUniform2fv(GLint l, GLsizei n, const GLfloat* v) { set_uniform(l, 2, n, v, GL_FLOAT); }
void glUniform3fv(GLint l, GLsizei n, const GLfloat* v) { set_uniform(l, 3, n, v, GL_FLOAT); }
void glUniform4fv(GLint l, GLsizei n, const GLfloat* v) { set_uniform(l, 4, n, v, GL_FLOAT); }
void glUniform1iv(GLint l, GLsizei n, const GLint* v) { set_uniform(l, 1, n, v, GL_INT); }
void glUniform2iv(GLint l, GLsizei n, const GLint* v) { set_uniform(l, 2, n, v, GL_INT); }
void glUniform3iv(GLint l, GLsizei n, const GLint* v) { set_uniform(l, 3, n, v, GL_INT); }
void glUniform4iv(GLint l, GLsizei n, const GLint* v) { set_uniform(l, 4, n, v, GL_INT); }
void glUniform1ui(GLint l, GLuint a) { set_uniform(l, 1, 1, &a, GL_UNSIGNED_INT); }
void glUniform2ui(GLint l, GLuint a, GLuint b) { const GLuint v[2] = {a, b}; set_uniform(l, 2, 1, v, GL_UNSIGNED_INT); }
void glUniform3ui(GLint l, GLuint a, GLuint b, GLuint c) { const GLuint v[3] = {a, b, c}; set_uniform(l, 3, 1, v, GL_UNSIGNED_INT); }
void glUniform4ui(GLint l, GLuint a, GLuint b, GLuint c, GLuint d) { const GLuint v[4] = {a, b, c, d}; set_uniform(l, 4, 1, v, GL_UNSIGNED_INT); }
void glUniform1uiv(GLint l, GLsizei n, const GLuint* v) { set_uniform(l, 1, n, v, GL_UNSIGNED_INT); }
void glUniform2uiv(GLint l, GLsizei n, const GLuint* v) { set_uniform(l, 2, n, v, GL_UNSIGNED_INT); }
void glUniform3uiv(GLint l, GLsizei n, const GLuint* v) { set_uniform(l, 3, n, v, GL_UNSIGNED_INT); }
void glUniform4uiv(GLint l, GLsizei n, const GLuint* v) { set_uniform(l, 4, n, v, GL_UNSIGNED_INT); }
void glUniform1d(GLint l, GLdouble a) { set_uniform(l, 1, 1, &a, GL_DOUBLE); }
void glUniform2d(GLint l, GLdouble a, GLdouble b) { const GLdouble v[2] = {a, b}; set_uniform(l, 2, 1, v, GL_DOUBLE); }
void glUniform3d(GLint l, GLdouble a, GLdouble b, GLdouble c) { const GLdouble v[3] = {a, b, c}; set_uniform(l, 3, 1, v, GL_DOUBLE); }
void glUniform4d(GLint l, GLdouble a, GLdouble b, GLdouble c, GLdouble d) { const GLdouble v[4] = {a, b, c, d}; set_uniform(l, 4, 1, v, GL_DOUBLE); }
void glUniform1dv(GLint l, GLsizei n, const GLdouble* v) { set_uniform(l, 1, n, v, GL_DOUBLE); }
void glUniform2dv(GLint l, GLsizei n, const GLdouble* v) { set_uniform(l, 2, n, v, GL_DOUBLE); }
void glUniform3dv(GLint l, GLsizei n, const GLdouble* v) { set_uniform(l, 3, n, v, GL_DOUBLE); }
void glUniform4dv(GLint l, GLsizei n, const GLdouble* v) { set_uniform(l, 4, n, v, GL_DOUBLE); }
void glUniformMatrix2fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 2, 2, n, t, v); }
void glUniformMatrix3fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 3, 3, n, t, v); }
void glUniformMatrix4fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 4, 4, n, t, v); }
void glUniformMatrix2x3fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 2, 3, n, t, v); }
void glUniformMatrix3x2fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 3, 2, n, t, v); }
void glUniformMatrix2x4fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 2, 4, n, t, v); }
void glUniformMatrix4x2fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 4, 2, n, t, v); }
void glUniformMatrix3x4fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 3, 4, n, t, v); }
void glUniformMatrix4x3fv(GLint l, GLsizei n, GLboolean t, const GLfloat* v) { set_uniform_matrix(l, 4, 3, n, t, v); }

void glProgramParameteri(GLuint prog, GLenum pname, GLint value) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (pname != GL_PROGRAM_SEPARABLE && pname != GL_PROGRAM_BINARY_RETRIEVABLE_HINT) return set_err(GL_INVALID_ENUM);
    if (value != GL_TRUE && value != GL_FALSE) return set_err(GL_INVALID_VALUE);
    (pname == GL_PROGRAM_SEPARABLE ? p->separable : p->retrievable) = value;
}

void glGetProgramBinary(GLuint prog, GLsizei bufSize, GLsizei* length, GLenum* binaryFormat, GLvoid* binary) {
    if (begin_reject()) return;
    const ProgObj* p = program(prog);
    if (!p) return;
    if (bufSize < 0) return set_err(GL_INVALID_VALUE);
    if (!p->linked) return set_err(GL_INVALID_OPERATION);
    Vec<uint8_t> bin;
    if (!program_binary(*p, bin)) return set_err(GL_OUT_OF_MEMORY);
    if (bin.size() > static_cast<size_t>(bufSize)) return set_err(GL_INVALID_OPERATION);
    if (binary) __builtin_memcpy(binary, bin.data(), bin.size());
    if (binaryFormat) *binaryFormat = GL_PROGRAM_BINARY_FORMAT_KRNL;
    if (length) *length = static_cast<GLsizei>(bin.size());
}

void glProgramBinary(GLuint prog, GLenum binaryFormat, const GLvoid* binary, GLsizei length) {
    if (begin_reject()) return;
    ProgObj* p = program(prog);
    if (!p) return;
    if (binaryFormat != GL_PROGRAM_BINARY_FORMAT_KRNL) return set_err(GL_INVALID_ENUM);
    if (length < 0) return set_err(GL_INVALID_VALUE);
    if (xfb_uses_program(prog)) return set_err(GL_INVALID_OPERATION);
    const bool keep = begin_link(*p);
    const auto* b = static_cast<const uint8_t*>(binary);
    if (b && length == 1 && !b[0] && !ctx().core) return install_empty(*p, keep);
    sl::Program np;
    if (b && length) sl::load(b + 1, static_cast<size_t>(length) - 1u, binary_key(), S()->opt, np);
    if (np.no_memory) return void(log_no_memory(p->log));
    if (!np.ok) return set_log(p->log, "error: the program binary is damaged or from another implementation");
    p->separable = np.separable;
    install_program(*p, np, keep, b[0] & kBinVs, b[0] & kBinFs);
}

GLuint glCreateShaderProgramv(GLenum type, GLsizei count, const GLchar* const* strings) {
    if (begin_reject()) return 0;
    if (count < 0) return set_err(GL_INVALID_VALUE), 0u;
    const GLuint s = glCreateShader(type);
    if (!s) return 0;
    const GLuint name = glCreateProgram();
    if (name) {
        glShaderSource(s, count, strings, nullptr), glCompileShader(s);
        const ShaderObj* so = shader(s);
        ProgObj* p = program(name);
        p->separable = true;
        if (so->compiled) glAttachShader(name, s), glLinkProgram(name), glDetachShader(name, s);
        else p->log.append(so->sh.log.data(), so->sh.log.size());
    }
    glDeleteShader(s);
    return name;
}

namespace {

// glUniform* for a program that need not be in use
struct UniformTarget {
    ProgObj* p;
    explicit UniformTarget(GLuint prog) : p(program(prog)) {
        if (p && !p->linked) set_err(GL_INVALID_OPERATION), p = nullptr;
        S()->uni_prog = p;
    }
    ~UniformTarget() { S()->uni_prog = nullptr; }
    UniformTarget(const UniformTarget&) = delete;
    UniformTarget& operator=(const UniformTarget&) = delete;
};

void prog_uniform(GLuint prog, GLint loc, uint32_t n, GLsizei count, const void* vals, GLenum src) {
    const size_t bytes = (count > 0 ? static_cast<size_t>(count) : 0u) * n * (src == GL_DOUBLE ? 8u : 4u);
    if (gl_compile_data(vals, bytes, [=](const void* d) { prog_uniform(prog, loc, n, count, d, src); })) return;
    if (!S()) return set_err(GL_INVALID_OPERATION);
    if (const UniformTarget t(prog); t.p) set_uniform(loc, n, count, vals, src);
}

template <class T> void prog_matrix(GLuint prog, GLint loc, uint32_t cols, uint32_t rows, GLsizei count, GLboolean transpose, const T* v) {
    const size_t bytes = (count > 0 ? static_cast<size_t>(count) : 0u) * cols * rows * sizeof(T);
    if (gl_compile_data(v, bytes, [=](const void* d) { prog_matrix(prog, loc, cols, rows, count, transpose, static_cast<const T*>(d)); })) return;
    if (!S()) return set_err(GL_INVALID_OPERATION);
    if (const UniformTarget t(prog); t.p) set_uniform_matrix(loc, cols, rows, count, transpose, v);
}

} // namespace

#define PROG_UNIFORM(S, T, E) \
    void glProgramUniform1##S(GLuint p, GLint l, T a) { prog_uniform(p, l, 1, 1, &a, E); } \
    void glProgramUniform2##S(GLuint p, GLint l, T a, T b) { const T v[2] = {a, b}; prog_uniform(p, l, 2, 1, v, E); } \
    void glProgramUniform3##S(GLuint p, GLint l, T a, T b, T c) { const T v[3] = {a, b, c}; prog_uniform(p, l, 3, 1, v, E); } \
    void glProgramUniform4##S(GLuint p, GLint l, T a, T b, T c, T d) { const T v[4] = {a, b, c, d}; prog_uniform(p, l, 4, 1, v, E); } \
    void glProgramUniform1##S##v(GLuint p, GLint l, GLsizei n, const T* v) { prog_uniform(p, l, 1, n, v, E); } \
    void glProgramUniform2##S##v(GLuint p, GLint l, GLsizei n, const T* v) { prog_uniform(p, l, 2, n, v, E); } \
    void glProgramUniform3##S##v(GLuint p, GLint l, GLsizei n, const T* v) { prog_uniform(p, l, 3, n, v, E); } \
    void glProgramUniform4##S##v(GLuint p, GLint l, GLsizei n, const T* v) { prog_uniform(p, l, 4, n, v, E); }
PROG_UNIFORM(f, GLfloat, GL_FLOAT)
PROG_UNIFORM(i, GLint, GL_INT)
PROG_UNIFORM(ui, GLuint, GL_UNSIGNED_INT)
PROG_UNIFORM(d, GLdouble, GL_DOUBLE)
#undef PROG_UNIFORM
#define PROG_MATRIX(N, C, R) \
    void glUniformMatrix##N##dv(GLint l, GLsizei n, GLboolean t, const GLdouble* v) { set_uniform_matrix(l, C, R, n, t, v); } \
    void glProgramUniformMatrix##N##dv(GLuint p, GLint l, GLsizei n, GLboolean t, const GLdouble* v) { prog_matrix(p, l, C, R, n, t, v); } \
    void glProgramUniformMatrix##N##fv(GLuint p, GLint l, GLsizei n, GLboolean t, const GLfloat* v) { prog_matrix(p, l, C, R, n, t, v); }
PROG_MATRIX(2, 2, 2)
PROG_MATRIX(3, 3, 3)
PROG_MATRIX(4, 4, 4)
PROG_MATRIX(2x3, 2, 3)
PROG_MATRIX(3x2, 3, 2)
PROG_MATRIX(2x4, 2, 4)
PROG_MATRIX(4x2, 4, 2)
PROG_MATRIX(3x4, 3, 4)
PROG_MATRIX(4x3, 4, 3)
#undef PROG_MATRIX

void glVertexAttribPointer(GLuint index, GLint size, GLenum type, GLboolean normalized, GLsizei stride,
                           const GLvoid* pointer) {
    if (begin_reject() || vao_missing()) return;
    if (index >= kMaxAttribs) return set_err(GL_INVALID_VALUE);
    if (ctx().core && pointer && !ctx().bound_vbo) return set_err(GL_INVALID_OPERATION);
    if (!array_args(kArrAll | kArrPacked | kArrPackedFloat | arr_type(GL_FIXED), 1, 4, true, size, type, stride, pointer)) return;
    if (size == GL_BGRA && !normalized) return set_err(GL_INVALID_OPERATION);
    attrib_pointer(index, size, type, normalized ? AttribKind::kNorm : AttribKind::kFloat, stride, pointer);
}

void glEnableVertexAttribArray(GLuint index) {
    if (begin_reject() || vao_missing()) return;
    if (index >= kMaxAttribs) return set_err(GL_INVALID_VALUE);
    ctx().attribs[index].enabled = true;
}

void glDisableVertexAttribArray(GLuint index) {
    if (begin_reject() || vao_missing()) return;
    if (index >= kMaxAttribs) return set_err(GL_INVALID_VALUE);
    ctx().attribs[index].enabled = false;
}

void glVertexAttrib4f(GLuint index, GLfloat x, GLfloat y, GLfloat z, GLfloat w) {
    if (index >= kMaxAttribs) return set_err(GL_INVALID_VALUE);
    if (dl_record(DlOp{DlOpKind::kVertexAttrib, index, {x, y, z, w}, 0u})) return;
    uint32_t* c = ctx().attr_cur[index];
    c[0] = fbits(x), c[1] = fbits(y), c[2] = fbits(z), c[3] = fbits(w);
    glsl_vertex_attrib(index);
}
void glVertexAttrib1f(GLuint i, GLfloat x) { glVertexAttrib4f(i, x, 0.0f, 0.0f, 1.0f); }
void glVertexAttrib2f(GLuint i, GLfloat x, GLfloat y) { glVertexAttrib4f(i, x, y, 0.0f, 1.0f); }
void glVertexAttrib3f(GLuint i, GLfloat x, GLfloat y, GLfloat z) { glVertexAttrib4f(i, x, y, z, 1.0f); }
void glVertexAttrib1fv(GLuint i, const GLfloat* v) { if (v) glVertexAttrib4f(i, v[0], 0.0f, 0.0f, 1.0f); }
void glVertexAttrib2fv(GLuint i, const GLfloat* v) { if (v) glVertexAttrib4f(i, v[0], v[1], 0.0f, 1.0f); }
void glVertexAttrib3fv(GLuint i, const GLfloat* v) { if (v) glVertexAttrib4f(i, v[0], v[1], v[2], 1.0f); }
void glVertexAttrib4fv(GLuint i, const GLfloat* v) { if (v) glVertexAttrib4f(i, v[0], v[1], v[2], v[3]); }

// GL 2.1 section 2.8: element i of every enabled array as the matching immediate command, the vertex last
void glArrayElement(GLint i) {
    if (core_rejects()) return;
    if (misc_cap_on<GL_PRIMITIVE_RESTART>() && !misc_cap_on<GL_PRIMITIVE_RESTART_FIXED_INDEX>() && static_cast<uint32_t>(i) == ctx().restart_index) return glPrimitiveRestartNV();
    array_element(i);
}

void glint::array_element(GLint i) {
    GlContext& g = ctx();
    if (i < 0) return set_err(GL_INVALID_VALUE);
    auto read = [&](const Src& s, float* v) {
        if (s.size < 1 || s.size > 4) return false;
        const size_t at = size_t{s.stride} * static_cast<size_t>(i), n = elem_bytes(s.size, s.type);
        if (s.vbo) {
            const GlBuffer* buf = find_buf(g, s.vbo);
            if (s.off + at + n > buf->size) return false;
            glsl_buffer_sync(s.vbo);
        }
        read_elem(s, s.cpu + at, v);
        return true;
    };
    auto fetch = [&](const void* ptr, uint32_t vbo, GLint size, GLenum type, bool norm, GLsizei stride, float* v) {
        Src s;
        set4(v, 0.0f, 0.0f, 0.0f, 1.0f);
        return make_src(ptr, vbo, size, type, norm, stride, s) && read(s, v);
    };
    auto generic = [&](uint32_t a, float* v) {
        Src s;
        set4(v, 0.0f, 0.0f, 0.0f, 1.0f);
        return g.attribs[a].enabled && attrib_src(g, a, s) && read(s, v);
    };
    float v[8];
    auto integers = [&](uint32_t a) {
        const GlContext::GlAttrib& at = g.attribs[a];
        if (!at.enabled || !(at.integer || at.dbl)) return false;
        if (at.dbl) {
            GLdouble d[4] = {0.0, 0.0, 0.0, 1.0};
            const bool have = generic(a, v);
            for (GLint c = 0; have && c < at.size; ++c)
                d[c] = __builtin_bit_cast(double, uint64_t{bits_at(v + c * 2 + 1)} << 32 | bits_at(v + c * 2));
            return glVertexAttribL4dv(a, d), true;
        }
        uint32_t i4[4] = {0u, 0u, 0u, 1u};
        if (generic(a, v)) __builtin_memcpy(i4, v, 4u * static_cast<uint32_t>(at.size)), glVertexAttribI4uiv(a, i4);
        return true;
    };
    for (uint32_t a = 1; a < kMaxAttribs; ++a) {
        if (integers(a)) continue;
        if (generic(a, v))
            glVertexAttrib4f(a, v[0], v[1], v[2], v[3]);
    }
    if (g.va_norm_en && fetch(g.va_norm_ptr, g.va_norm_vbo, 3, g.va_norm_type, true, g.va_norm_stride, v))
        glNormal3f(v[0], v[1], v[2]);
    if (g.va_col_en && fetch(g.va_col_ptr, g.va_col_vbo, g.va_col_sz, g.va_col_type, true, g.va_col_stride, v))
        glColor4f(v[0], v[1], v[2], v[3]);
    if (g.va_sec_en && fetch(g.va_sec_ptr, g.va_sec_vbo, g.va_sec_sz, g.va_sec_type, true, g.va_sec_stride, v))
        glSecondaryColor3f(v[0], v[1], v[2]);
    if (g.va_fog_en && fetch(g.va_fog_ptr, g.va_fog_vbo, 1, g.va_fog_type, false, g.va_fog_stride, v)) glFogCoordf(v[0]);
    if (g.va_edge_en && fetch(g.va_edge_ptr, g.va_edge_vbo, 1, GL_UNSIGNED_BYTE, false, g.va_edge_stride, v))
        glEdgeFlag(v[0] != 0.0f);
    for (uint32_t u = 0; u < kMaxTexUnits; ++u) {
        const GlTexUnit& tu = g.tex_units[u];
        if (tu.va_uv_en && fetch(tu.va_uv_ptr, tu.va_uv_vbo, tu.va_uv_sz, tu.va_uv_type, false, tu.va_uv_stride, v))
            glMultiTexCoord4f(GL_TEXTURE0 + u, v[0], v[1], v[2], v[3]);
    }
    if (integers(0)) return;
    if (generic(0, v))
        glVertexAttrib4f(0, v[0], v[1], v[2], v[3]);
    else if (g.va_pos_en && fetch(g.va_pos_ptr, g.va_pos_vbo, g.va_pos_sz, g.va_pos_type, false, g.va_pos_stride, v))
        glVertex4f(v[0], v[1], v[2], v[3]);
}

void glGetVertexAttribfv(GLuint index, GLenum pname, GLfloat* params) {
    if (begin_reject()) return;
    if (index >= kMaxAttribs || !params) return set_err(GL_INVALID_VALUE);
    if (pname == GL_CURRENT_VERTEX_ATTRIB) {
        for (int c = 0; c < 4; ++c) params[c] = __builtin_bit_cast(float, ctx().attr_cur[index][c]);
        return;
    }
    GLint v = 0;
    glGetVertexAttribiv(index, pname, &v);
    params[0] = static_cast<GLfloat>(v);
}

void glGetVertexAttribdv(GLuint index, GLenum pname, GLdouble* params) {
    if (begin_reject()) return;
    if (index >= kMaxAttribs || !params) return set_err(GL_INVALID_VALUE);
    GLfloat v[4] = {};
    glGetVertexAttribfv(index, pname, v);
    for (int c = 0; c < (pname == GL_CURRENT_VERTEX_ATTRIB ? 4 : 1); ++c) params[c] = v[c];
}

void glGetVertexAttribPointerv(GLuint index, GLenum pname, GLvoid** pointer) {
    if (begin_reject()) return;
    if (index >= kMaxAttribs || !pointer) return set_err(GL_INVALID_VALUE);
    if (pname != GL_VERTEX_ATTRIB_ARRAY_POINTER) return set_err(GL_INVALID_ENUM);
    *pointer = const_cast<void*>(ctx().attribs[index].ptr);
}

void glGetVertexAttribiv(GLuint index, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    if (index >= kMaxAttribs || !params) return set_err(GL_INVALID_VALUE);
    if (pname == GL_CURRENT_VERTEX_ATTRIB)
        for (int c = 0; c < 4; ++c) params[c] = static_cast<GLint>(__builtin_bit_cast(float, ctx().attr_cur[index][c]));
    else if (!attrib_get(ctx().attribs, index, pname, *params)) set_err(GL_INVALID_ENUM);
}

// GL_ARB_shader_objects: handles are the GL 2.0 shader and program names (one namespace)
void glDeleteObjectARB(GLuint obj) {
    if (begin_reject()) return;
    if (glIsProgram(obj)) glDeleteProgram(obj);
    else if (glIsShader(obj)) glDeleteShader(obj);
    else if (obj) set_err(GL_INVALID_VALUE);
}

GLuint glGetHandleARB(GLenum pname) {
    if (begin_reject()) return 0u;
    if (pname != GL_PROGRAM_OBJECT_ARB) return set_err(GL_INVALID_ENUM), 0u;
    GLint cur = 0;
    glGetIntegerv(GL_CURRENT_PROGRAM, &cur);
    return static_cast<GLuint>(cur);
}

void glGetObjectParameterivARB(GLuint obj, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    if (!params) return;
    const bool prog = glIsProgram(obj), sh = !prog && glIsShader(obj);
    if (!prog && !sh) return set_err(GL_INVALID_VALUE);
    if (pname == GL_OBJECT_TYPE_ARB) *params = static_cast<GLint>(prog ? GL_PROGRAM_OBJECT_ARB : GL_SHADER_OBJECT_ARB);
    else if (prog) glGetProgramiv(obj, pname, params);
    else glGetShaderiv(obj, pname, params);
}

void glGetObjectParameterfvARB(GLuint obj, GLenum pname, GLfloat* params) {
    if (begin_reject()) return;
    GLint v = 0;
    const ErrScope err;
    glGetObjectParameterivARB(obj, pname, &v);
    if (params && err.ok()) *params = static_cast<GLfloat>(v);
}

void glGetInfoLogARB(GLuint obj, GLsizei maxlen, GLsizei* length, GLchar* log) {
    if (begin_reject()) return;
    if (glIsProgram(obj)) glGetProgramInfoLog(obj, maxlen, length, log);
    else if (glIsShader(obj)) glGetShaderInfoLog(obj, maxlen, length, log);
    else set_err(GL_INVALID_VALUE);
}
