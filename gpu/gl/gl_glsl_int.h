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


#pragma once

namespace glint {



namespace sl = gpu::shader::glsl;
using abi::GpuCmdOp;
using gpu::Vec;

constexpr GLenum kGlClampToBorder = 0x812Du;
constexpr uint32_t kMaxAttribs = gpu::pipe::kMaxAttribs;
constexpr uint32_t kMaxUnits = gpu::pipe::kMaxUnits;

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
    uint32_t vs_full_id = 0, vs_full_raw_id = 0, vs_full_clip_id[2] = {}; // the same of prg.vs_full (raster position)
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
inline constexpr auto& kPvmLocs = abi::kFixedMaterial;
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
    bool stream_draw_tried = false;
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


// Group index of a kSg* bit
constexpr uint32_t sg_index(uint32_t bit) { return static_cast<uint32_t>(__builtin_ctz(bit)); }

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

// Shader types by link stage, then compute
constexpr struct {
    GLenum type;
    gpu::shader::Stage stage;
} kStageKinds[kBindStages] = {{GL_VERTEX_SHADER, gpu::shader::Stage::kVertex}, {GL_FRAGMENT_SHADER, gpu::shader::Stage::kFragment},
                              {GL_GEOMETRY_SHADER, gpu::shader::Stage::kGeometry}, {GL_TESS_CONTROL_SHADER, gpu::shader::Stage::kTessCtrl},
                              {GL_TESS_EVALUATION_SHADER, gpu::shader::Stage::kTessEval}, {GL_COMPUTE_SHADER, gpu::shader::Stage::kCompute}};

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

// A generic input of the vertex shader: an attribute location, or doubles 2 and 3 of one
struct AttrIn { uint32_t input, loc; bool builtin, half; };
GLenum ff_tex_base(const GlContext& g, uint32_t unit, uint32_t k);
uint32_t sampler_tgt(gpu::shader::TexTarget t);
uint32_t sampler_tgt(const sl::SamplerUnit& su);
GlslState* S();

// Base formats of the textures of a fixed-function program's units
struct UnitBases {
    GLenum base[kFfPipeUnits] = {};
    explicit UnitBases(const ProgObj& p) {
        for (uint32_t i = 0; i < p.prg.samplers.size(); ++i)
            base[p.units[i]] = ff_tex_base(ctx(), p.units[i], sampler_tgt(p.prg.samplers[i]));
    }
};

// State and vertex bindings of a draw over vertices [lo, hi]; extra = streamed index bytes to reserve.
// pix kFfCpu: shaders also on fixed-function hardware, for the raster position
constexpr uint32_t kFfCpu = 3;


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

// Attributes and units of a draw on fixed-function hardware, which takes the rest as state: FfKey::state lists the
// attribute locations
constexpr uint64_t kFfFixed = uint64_t{1} << 63;


// Instance count of one draw call; every other draw has one instance
struct Instances {
    explicit Instances(uint32_t n) { S()->instances = n; }
    ~Instances() { S()->instances = 1; }
    Instances(const Instances&) = delete;
    Instances& operator=(const Instances&) = delete;
};

// Raster position values after the program's uniforms: colours, fog distance, texture coordinate sets
constexpr uint32_t kPixRasterSlots = 3 + kMaxTexCoords;


uint32_t& stage_id(ProgObj& p, uint32_t s);
uint32_t bind_stage(const ProgObj& p, uint32_t s);
GlslState* S();
uint32_t payload_room(uint64_t want);
// A cached state group whose commands differ from those of the current GL state: a setter misses its state_changed
[[noreturn]] void sg_verify_failed(const char* what, uint32_t key);
void push_words(const uint32_t* w, uint32_t n);
void emit_verify(bool on);
void emit(uint32_t key, const uint32_t* w, uint32_t n);
void drop_key(uint32_t key);
bool sg_current(const GlslState::SgSent& s, uint32_t bit);
uint8_t* push_payload(GpuCmdOp op, const uint32_t* args, uint32_t nargs, uint32_t nbytes);
void push_data(GpuCmdOp op, const uint32_t* args, uint32_t nargs, const void* data, uint32_t nbytes);
bool buf_write(uint32_t handle, uint32_t off, const void* data, uint32_t n);
uint32_t gem_create(abi::DrmReq& r, abi::DrmResp* out = nullptr);
void gem_close(uint32_t h);
uint32_t gem_buffer(uint32_t bytes);
Obj* obj(GLuint name);
ShaderObj* shader(GLuint name);
ProgObj* program(GLuint name);
GLuint new_name(const Obj& o);
void free_shader(GLuint name);
void shader_unref(GLuint name);
void pipe_shader_destroy(uint32_t id);
void release_link(ProgObj& p);
void free_program(GLuint name);
void set_log(Vec<char>& log, const char* msg);
bool log_no_memory(Vec<char>& log);
void log_copy(Vec<char>& log, const Vec<char>& from);
GLint log_len(const Vec<char>& log);
void copy_str(const char* src, size_t n, GLsizei bufsize, GLsizei* length, GLchar* out);
size_t cstr_len(const char* s);
bool str_eq(const char* a, size_t n, const char* b);
bool parse_builtin(const char* name, uint16_t& kind, uint16_t& index);
Mat4 mat_transpose(const Mat4& a);
Mat4 mat_inverse(const Mat4& a);
float fsqrt(float x);
void set4(float* o, float a, float b, float c, float d);
void cpy4(float* o, const float* s);
float sat(float v);
void frag_color(const GlContext& g, const float* s, float* o);
uint32_t builtin_value(uint16_t kind, uint32_t index, float* out);
void arb_state_value(const gpu::shader::arb::State& st, float* out);
uint32_t builtin_groups(uint16_t kind);
uint32_t arb_state_groups(const gpu::shader::arb::State& st);
bool store_slot(uint32_t* w, const float* src, bool check);
void update_arb_params(ProgObj& p, uint32_t changed_groups);
void store_uniform(ProgObj& p, const sl::Uniform& u, uint32_t i, uint32_t w);
uint32_t load_uniform(const ProgObj& p, const sl::Uniform& u, uint32_t i);
bool add_builtin(ProgObj& p, uint32_t i);
void update_builtins(ProgObj& p);
uint32_t create_pipe_shader(const gpu::shader::Module& m);
bool copy_module(const gpu::shader::Module& in, gpu::shader::Module& out);
bool lower_color_clamp(gpu::shader::Module& m, uint32_t ints = 0);
uint32_t create_vertex_shader(const gpu::shader::Module& vs, bool clamp);
bool lower_position_clip(gpu::shader::Module& m, uint32_t slot);
uint32_t vs_variant_id(ProgObj& p, bool full = false);
bool lower_alpha_test(gpu::shader::Module& out, uint32_t af, uint32_t ref, bool clamp);
bool lower_point_coords(gpu::shader::Module& m, uint32_t sets, uint32_t faces);
bool compile_ff(gpu::shader::Stage stage, sl::Shader& out);
uint32_t stage_of(GLenum type);
bool create_stages(ProgObj& p);
bool compile_combined_stage(const ProgObj& p, GLenum gl_stage, gpu::shader::Stage stage,
                            sl::Shader& out, Vec<char>& log);
uint32_t max_cap_comps();
uint32_t max_cap_sep_comps();
bool begin_link(ProgObj& p);
void install_empty(ProgObj& p, bool keep);
void link_program(ProgObj& p);
void install_program(ProgObj& p, sl::Program& np, bool keep, bool own_vs, bool own_fs);
bool is_float_type(sl::GlType t);
bool is_int_type(sl::GlType t);
bool is_uint_type(sl::GlType t);
bool is_bool_type(sl::GlType t);
bool is_sampler_type(sl::GlType t);
bool is_mat_type(sl::GlType t);
void store_double(ProgObj& p, const sl::Uniform& u, uint32_t i, double v);
ProgObj* pipeline_active_prog();
const sl::Uniform* uniform_at(GLint loc, ProgObj*& p, uint32_t& elem);
void set_uniform(GLint loc, uint32_t n, GLsizei count, const void* vals, GLenum src);
uint32_t type_bytes(GLenum t);
uint32_t elem_bytes(GLint size, GLenum type);
bool make_src(const void* ptr, uint32_t vbo, GLint size, GLenum type, bool norm, GLsizei stride, Src& s);
bool attrib_src(const GlContext& g, uint32_t i, Src& s);
bool attr_half(Src& s, bool half);
AttrIn input_at(const sl::Program& p, uint32_t input);
bool attr_source(const AttrIn& in, Src& s, float* cur, bool arrays = true);
float read_comp(const uint8_t* p, GLenum type, bool norm);
uint32_t read_int(const uint8_t* p, GLenum type);
void read_elem(const Src& s, const uint8_t* p, float* out);
abi::PipeFmt uint_fmt(uint32_t n);
bool attr_int(const ProgObj& p, uint32_t loc);
abi::PipeFmt direct_fmt(const Src& s);
abi::PipeFmt float_fmt(uint32_t n);
uint32_t mirror_pages(const Mirror& m);
void release_spares(Mirror& m);
void release_mirror(Mirror& m);
void rename_mirror(Mirror& m);
uint32_t mirror(uint32_t id, size_t at = 0, size_t n = ~size_t{0});
bool stream_input(uint32_t id, uint64_t bytes);
bool stream_reserve(uint32_t bytes);
uint32_t stream_put(const void* data, uint32_t n);
bool stream_alloc_direct(uint32_t n, uint32_t& off, uint8_t*& dst);
uint32_t stream_handle();
uint32_t compare(GLenum f);
uint32_t stencil_op(GLenum op);
uint32_t blend_factor(GLenum f);
uint32_t blend_eq(GLenum e);
uint32_t poly_mode(GLenum m);
uint32_t wrap(GLenum w);
uint32_t draw_targets(GlImagePlace out[kMaxDrawBuffers]);
uint32_t second_buffer();
void emit_targets();
void emit_samples(bool raw);
void scissor_words(bool on, const uint32_t sc[4], uint32_t w[5]);
void emit_views(ProgObj& p);
void push_draw(const uint32_t* w, uint32_t n);
void emit_fragment_ops(bool raw);
void emit_depth_stencil(bool clear);
bool point_attenuated(const GlContext& g);
bool colors_qualified();
bool coord_upper_left();
uint32_t coord_row(const GlContext& g, bool upper);
void emit_raster();
uint32_t color_swizzle(GLenum base);
uint32_t base_swizzle(const GlTexture& t, bool scalar);
uint32_t swizzle(const GlTexture& t, bool scalar);
abi::PipeTexTarget pipe_target(GLenum target);
GLenum ff_tex_base(const GlContext& g, uint32_t unit, uint32_t k);
uint32_t sampler_tgt(gpu::shader::TexTarget t);
uint32_t sampler_tgt(const sl::SamplerUnit& su);
GlTexture* sampler_tex(GlContext& g, uint32_t unit, uint32_t k);
uint32_t absent_tex(uint32_t k, bool shadow, gpu::shader::TexRet ret);
float sampling_lod_bias(const GlContext& g, uint32_t unit, const GlSampling& sm);
bool units_clash(ProgObj& p);
void emit_textures(const ProgObj& p);
void store_word(ProgObj& p, uint32_t s, uint32_t at, uint32_t w);
void update_sampler_words(ProgObj& p);
void emit_block_buffers(const ProgObj& p);
void emit_storage(ProgObj& p);
void refresh_images(const ProgObj& p);
void mark_writes();
void emit_constants(ProgObj& p);
bool emit_vertices(const ProgObj& p, uint32_t lo, uint32_t hi, uint32_t extra);
void refresh_textures(const ProgObj& p);
uint32_t sample_mask_output(const gpu::shader::Module& m);
void one_sample_input(gpu::shader::Module& m);
bool reads_ddy(const gpu::shader::Module& m);
uint32_t fs_variant_id(ProgObj& p);
void bind_shaders(ProgObj& p);
void emit_program_state(ProgObj& p);
ProgObj* ff_resolve_program(uint32_t pix = 0, uint32_t pvm = 0);
ProgObj* active_prog();
void raster_output(const gpu::shader::Io& io, const float v[4], RasterVertex& out);
bool samples_in_vertex(const ProgObj& p);
bool glsl_raster_vertex(const float pos[4], RasterVertex& out);
bool edge_flags_used(GLenum mode);
void emit_edge_flags(const uint8_t* flags, uint32_t n);
uint32_t edge_bytes(uint32_t n);
bool emit_array_edge_flags(GLenum mode, uint32_t lo, uint32_t hi);
GLenum gs_mode(gpu::shader::GsPrim p);
uint32_t point_faces(GLenum mode);
bool prepare(GLenum mode, uint32_t lo, uint32_t hi, uint32_t extra);
bool numbers_prims();
bool native_prim(GLenum mode, abi::PipePrim& prim);
bool to_triangles(GLenum mode, const uint32_t* in, uint32_t n, Vec<uint32_t>& out);
uint32_t prim_count(abi::PipePrim prim, uint32_t n);
void push_stream_out(const sl::Program& prg, const uint32_t* bufs, uint32_t nb, bool append);
bool record_begin_counted();
bool record_begin(abi::PipePrim prim, uint32_t n);
void record_end(bool recorded);
bool record_split(GLenum mode);
void draw_vertices(abi::PipePrim prim, uint32_t first, uint32_t n);
void draw_indexed(abi::PipePrim prim, uint32_t count, int32_t base_vertex, uint32_t lo, uint32_t hi);
void draw_indexed_stream(abi::PipePrim prim, const void* idx, uint32_t count, uint32_t bytes, int32_t base_vertex,
                         uint32_t lo, uint32_t hi, RestartCut cut = {});
bool append_list(GLenum mode, const uint32_t* in, uint32_t n, Vec<uint32_t>& out, abi::PipePrim& prim);
bool build_tris(GLenum mode, const uint32_t* in, uint32_t n);
uint32_t idx_bytes();
void draw_range(GLenum mode, uint32_t n);
AttrIn imm_input(uint32_t loc);
ProgObj* finish_program(ProgObj* p);
ProgObj* pix_program(uint32_t k);
void pix_uniform(ProgObj& p, const char* name, const float* v, uint32_t n);
uint32_t pix_image_slot(const ProgObj& p);
void pix_rect(ProgObj& p, uint32_t tex, float x0, float y0, float x1, float y1, float z);
void pix_no_color();
void pix_depth_state();
void pix_stencil_state(uint32_t ref, uint32_t writemask);
uint32_t glsl_fmt_caps(abi::PipeFmt f, uint32_t implied);
bool fmt_can(abi::PipeFmt f, uint32_t caps);
bool glsl_init();
bool glsl_trim_spares();
void glsl_shutdown();
void glsl_arb_forget(const ArbProg& ap);
bool glsl_stage_owned(uint32_t stage);
const sl::Options& glsl_options();
uint32_t* glsl_storage_bind(GLuint name, uint32_t block);
void glsl_dispatch(const uint32_t* groups, size_t indirect);
const char* spirv_extension_name(uint32_t i);
uint32_t glsl_max_version();
GLenum glsl_draw_class(GLenum mode);
bool gather_ok();
GLint glsl_texel_offset_limit(GLenum pname);
void join_sync(ProgObj& p);
ProgObj* join_build(ProgObj* const (&src)[sl::kLinkStages]);
ProgObj* pipeline_program(const GLuint (&name)[sl::kLinkStages], const char*& bad);
uint32_t glsl_stages(GLuint name);
bool glsl_in_use();
ProgObj* stage_prog(uint32_t stage);
const sl::Program* glsl_stage_program(uint32_t stage);
void glsl_stage_store(uint32_t stage, uint32_t uniform, uint32_t element, uint32_t v);
uint32_t glsl_stage_load(uint32_t stage, uint32_t uniform, uint32_t element);
bool glsl_separable(GLuint name);
bool glsl_linked(GLuint name);
void glsl_prog_ref(GLuint name, bool add);
void glsl_pipeline_changed();
const char* glsl_pipeline_invalid(const GLuint (&name)[sl::kLinkStages]);
void set_draw_param(DrawParam k, uint32_t v);
bool glsl_active();
bool vertex_layer_ok();
bool gs_ok();
bool gs5_ok();
bool units_invalid();
bool gs_active();
bool tess_active();
bool ff_pipe_active();
uint32_t ff_alpha_code(const GlContext& g);
uint32_t ff_fog_code(const GlContext& g);
uint32_t ff_tex_target(GlContext& g, uint32_t unit);
uint16_t ff_gen_codes(const GlTexUnit& tu);
uint32_t ff_gen_code(const GlTexUnit& tu, uint32_t c);
GLenum ff_tex_base(const GlContext& g, uint32_t unit, uint32_t k);
FfKey ff_state_key(uint32_t pix = 0, uint32_t pvm = 0);
void sb_add(Vec<char>& b, const char* s);
void sb_add_u(Vec<char>& b, uint32_t v);
void ff_tex_env(Vec<char>& fs, const FfKey& key, uint32_t u);
void build_ff_sources(const FfKey& fk, Vec<char>& vs, Vec<char>& fs);
bool ff_link(const FfKey& key, uint32_t pix, uint32_t pvm, ProgObj& p, uint32_t& alpha_off, bool fs_replaced = false);
FfKey ff_fixed_key(uint32_t pvm);
void ff_fixed_prog(const FfKey& key, ProgObj& p);
void set_alpha_ref(ProgObj& p, uint32_t alpha_off);
ProgObj* ff_resolve_program(uint32_t pix, uint32_t pvm);
void emit_unit_textures();
uint32_t arb_plain_units(const ArbProg& fp);
void plain_targets(gpu::shader::Module& m, uint32_t units);
bool arb_module(const ArbProg& ap, uint32_t base, gpu::shader::Module& m);
FfKey arb_ff_key(const ArbProg* vp, const ArbProg* fp);
uint32_t arb_cm_key(const ArbProg* vp);
bool arb_lower_color_material(ProgObj& p, const ArbProg& vp, uint32_t cm, uint32_t& slots);
bool arb_build_program(const ArbProg* vp, const ArbProg* fp, const FfKey& key, uint32_t cm, uint32_t plain, ProgObj& p, uint32_t& alpha_off);
bool mix_build_program(const ProgObj& g, const ArbProg& ap, uint32_t stage, uint32_t plain, ProgObj& p);
ProgObj* mix_resolve_program(ProgObj& glsl);
ProgObj* arb_resolve_program();
void glsl_draw_arrays(GLenum mode, GLint first, GLsizei count, uint32_t instances);
uint32_t buf_gen(uint32_t id);
uint32_t idx_slot(const Vec<IdxRange>& t, uint32_t buf, uint32_t off, uint32_t count, uint32_t ib);
bool idx_range_find(uint32_t buf, uint32_t off, uint32_t count, uint32_t ib, uint32_t& lo, uint32_t& hi);
void idx_range_store(uint32_t buf, uint32_t off, uint32_t count, uint32_t ib, uint32_t lo, uint32_t hi);
void glsl_draw_elements(GLenum mode, GLsizei count, GLenum type, const void* indices, uint32_t instances);
void mat_snapshot(const GlMaterial& front, const GlMaterial& back, float* out);
void glsl_imm_begin(GLenum mode);
void glsl_imm_vertex(float x, float y, float z, float w);
void glsl_imm_material();
ProgObj* imm_material_program(ProgObj* p, uint32_t n);
void imm_draw(const uint8_t* edges);
bool dl_mesh(DlBlock* block, size_t i, DlMesh& m, Vec<uint32_t>& data, Vec<uint16_t>& indices);
bool glsl_draw_list(DlBlock*& block, size_t& i);
void glsl_imm_end();
void glsl_imm_flush();
void glsl_vertex_attrib(GLuint index);
void tex_pipe_free(GlTexture& t);
const TexImage* tex_image_find(uint32_t serial, uint32_t level, uint32_t face);
void tex_image_remove(size_t i);
void tex_image_drop(uint32_t serial, uint32_t level, uint32_t face);
uint32_t tex_image_store(const GlTexture& t, uint32_t level, uint32_t w, uint32_t h, uint32_t d, uint32_t face);
void tex_images_adopt(GlTexture& t);
abi::PipeFmt tex_pipe_fmt(const GlTexture& t);
bool tex_pipe_alloc(GlTexture& t, uint32_t w, uint32_t h, uint32_t d);
uint32_t chain_levels(const GlTexture& t);
bool one_level_enough(const GlTexture& t);
void tex_pipe_grow(GlTexture& t);
void tex_pipe_evict(GlTexture& t);
bool glsl_tex_base_ready(GlTexture& t);
bool glsl_tex_complete(GlTexture& t, const GlSampling& s);
void glsl_tex_image(GlTexture& t, uint32_t level, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t img_w,
                    GLenum format, GLenum type, const void* pixels, bool define, bool use_pixel_store, uint32_t z,
                    uint32_t d);
bool glsl_tex_image_ms(GlTexture& t, uint32_t w, uint32_t h, uint32_t d, uint32_t samples);
bool tex_place(const GlTexture& t, uint32_t level, uint32_t face, TexPlace& o);
uint32_t rgba_copy(abi::DrmReq& r, uint32_t old);
bool shared_to_rgba(SharedImages& s);
bool glsl_tex_to_rgba(GlTexture& t);
void glsl_tex_undefine(GlTexture& t, uint32_t level, uint32_t face);
bool glsl_tex_view(GlTexture& t, GlTexture& v, const ViewRange& r);
uint32_t glsl_tex_stored(const GlTexture& t, uint32_t level, uint32_t face, uint32_t& w, uint32_t& h, uint32_t& d);
void store_texels(const GlTexture& t, abi::PipeFmt zf, abi::PipeFmt sf, GLenum format, GLenum type, const uint8_t* src,
                  uint32_t n, uint32_t* tmp, uint8_t* dst);
void tex_upload(const GlTexture& t, uint32_t dst, uint32_t dst_level, uint32_t z, uint32_t x, uint32_t y, uint32_t w,
                uint32_t h, uint32_t img_w, GLenum format, GLenum type, const void* pixels, bool use_pixel_store,
                uint32_t d);
bool pix_fill(ProgObj& src, PixDraw kind, ProgObj& p);
ProgObj* pix_variant(ProgObj& src, PixDraw kind);
void pix_variant_constants(ProgObj& src, ProgObj& p);
uint32_t image_tex(abi::PipeFmt fmt, uint32_t w, uint32_t h, const uint32_t* texels, uint32_t stride, uint32_t tw, uint32_t th);
bool glsl_draw_image(PixDraw kind, const uint32_t* texels, uint32_t w, uint32_t h, float x0, float y0, float x1,
                     float y1, abi::PipeFmt fmt);
void glsl_tex_delete(GlTexture& t);
bool glsl_buffer_reserve(uint32_t id);
void glsl_buffer_refresh(uint32_t id, size_t at, size_t n);
void glsl_maps_sync();
void glsl_buffer_changed(uint32_t id, size_t at, size_t n);
bool buf_read(uint32_t handle, uint8_t* out, size_t size);
bool raster_vertex_gpu(ProgObj& p, const float pos[4], RasterVertex& out);
// The vertex stage with every output, which the raster position takes
inline const gpu::shader::Module& raster_vs(const sl::Program& p) { return p.vs_full.code.empty() ? p.vs : p.vs_full; }
void glsl_buffer_sync(uint32_t id);
const sl::Program* glsl_program(GLuint name, Vec<uint32_t>** block_bind, bool* linked);
void glsl_programs_used(GLuint (&prog)[kGlStages]);
uint32_t glsl_capture_stream(uint32_t buffer);
uint32_t glsl_capture_buffers();
void glsl_buffer_deleted(uint32_t id);
void glsl_blit(uint32_t dst, uint32_t dst_level, uint32_t src, uint32_t src_level, const int32_t d[4], const int32_t s[4],
               const uint32_t clip[4], uint32_t mask, bool linear, uint32_t dst_layer, uint32_t src_layer,
               abi::PipeFmt dst_fmt, abi::PipeFmt src_fmt);
void glsl_comp_load(GlTexture& t, const GlCompImage& im);
void glsl_comp_upload(const GlTexture& t, const GlCompImage& im, uint32_t x, uint32_t y, uint32_t w, uint32_t h);
void glsl_tex_write(uint32_t dst, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t bytes,
                    uint32_t dim, const uint8_t* src, size_t stride);
void glsl_texel(const GlTexture& t, GLenum ifmt, abi::PipeFmt fmt, GLenum format, GLenum type, const void* src, uint32_t out[4]);
void glsl_clear_rect(uint32_t handle, uint32_t level, uint32_t layer, abi::PipeFmt fmt, const uint32_t r[4], const uint32_t texel[4]);
void glsl_tex_gen_mips(GlTexture& t);
void glsl_init_image(uint32_t tex, bool zs, uint32_t alpha, float depth, uint32_t stencil);
void glsl_fill_components(const GlImagePlace& at, abi::PipeFmt fmt, const uint32_t r[4], uint32_t mask);
void glsl_clear_color(uint32_t i, const uint32_t v[4]);
bool glsl_clear(GLbitfield mask);
uint32_t image_units();
uint32_t attrib_bytes(GLint size, GLenum type);
bool glsl_get_integer(GLenum pname, GLint* params);


inline uint32_t fbits(float f) { return __builtin_bit_cast(uint32_t, f); }
// Bits of a float that may hold an integer or half of a double
inline uint32_t bits_at(const float* p) {
    uint32_t v;
    __builtin_memcpy(&v, p, 4);
    return v;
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

// Result of the compiler for a Shader or a Program; without memory it is also an error of GL
template <class T> bool built(const T& made) {
    if (made.no_memory) set_err(GL_OUT_OF_MEMORY);
    return made.ok;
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

// Redirects writes of output o to temp t and runs epilogue where the outputs are final
template <typename F> void wrap_output(gpu::shader::Module& m, uint32_t o, uint32_t t, F epilogue) {
    namespace S = gpu::shader;
    rewrite_outputs(m, [&](S::Inst& in) {
        if (in.dst.file == S::File::kOutput && in.dst.index == o) in.dst.file = S::File::kTemp, in.dst.index = t;
        for (S::Src& src : in.src)
            if (src.file == S::File::kOutput && src.index == o) src.file = S::File::kTemp, src.index = t;
    }, epilogue);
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
template <class F> void each_input(const sl::Program& p, F f) {
    for (const sl::Attribute& a : p.attribs)
        for (uint32_t k = 0; k < a.locs; ++k) f(AttrIn{a.location + k, a.location + k, a.builtin, false});
    for (const sl::AttribHalf& h : p.attrib_halves) f(AttrIn{h.input, h.location, false, true});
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

template <typename T> bool vec_copy(Vec<T>& d, const Vec<T>& s) {
    d.clear();
    return d.append(s.data(), s.size());
}

} // namespace glint
