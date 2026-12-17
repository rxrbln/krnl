// GLSL 1.10/1.20/1.30 and GLSL ES 1.00 compiler front end and program linker producing shader IR
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/ir.h"

// compile() preprocesses, parses and type checks one shader and keeps the checked AST.
// link() resolves a vertex and a fragment shader into two validated IR modules, each with its own
// uniform layout (constant buffer binding 0 of its stage) holding the uniforms the stage uses, and
// produces the reflection data libGL needs.
//
// Uniform layout: scalars and vectors that are not array elements or struct members share vec4
// slots (a vec3 and a float, two vec2s, four floats; never split across slots). Matrices take one
// slot per column (rows in components 0..r-1), arrays one slot (matrices: one slot per column) per
// element, so relative addressing stays per slot. Structs are flattened member by member. Booleans
// are any non-zero 32-bit pattern (libGL should store 0 / 1), ints are i32, uints u32, floats f32.
// Built-in uniform state uses the GLSL names, struct members flattened with GL syntax
// ("gl_LightSource[0].diffuse", "gl_DepthRange.near"); only statically used built-ins are
// allocated, arrays only up to the highest constant index used unless indexed dynamically.
//
// Samplers do not occupy slots: each sampler leaf gets a program-wide sampler index 0..N-1 that is
// the IR texture unit in both stages; libGL maps it to the GL texture unit set with glUniform1i.
//
// Attributes: built-ins alias the conventional NV locations gl_Vertex 0, gl_Normal 2, gl_Color 3,
// gl_SecondaryColor 4, gl_FogCoord 5, gl_MultiTexCoordN 8+N. User attributes use the caller's
// bindings (glBindAttribLocation) or are assigned to the lowest free locations; a matCxR takes C
// consecutive locations. In the IR they are Sem::kGeneric inputs with index = location. Integer
// attributes read the raw 32-bit lanes.
//
// Fragment outputs: user-defined outputs (GLSL 1.30) use the caller's bindings (glBindFragDataLocation)
// or are assigned to the lowest free locations; location n is FS output kColor n, the nth draw buffer.
//
// Varyings: user varyings become Sem::kGeneric with linker-assigned indices (VS out == FS in);
// gl_FrontColor/gl_Color kColor 0, gl_FrontSecondaryColor/gl_SecondaryColor kColor 1,
// gl_BackColor kBackColor 0, gl_BackSecondaryColor kBackColor 1, gl_TexCoord[n] kTexCoord n,
// gl_FogFragCoord kFog, gl_PointSize kPointSize, gl_Position kPosition, gl_FragCoord kFragCoord,
// gl_FrontFacing kFrontFace, gl_PointCoord kPointCoord, gl_FragColor / gl_FragData[n] FS output
// kColor 0 / n, gl_FragDepth kDepth. A written gl_ClipVertex becomes clip distances
// dot(gl_ClipVertex, gl_ClipPlane[i]) for i = 0..7 in kClipDist 0 (planes 0-3) and 1 (4-7); a written
// gl_ClipDistance supplies elements 0..Program::clip_distances-1 of them instead. gl_CullDistance becomes kCullDist 0 and 1.
namespace gpu::shader::glsl {

constexpr uint32_t kNoSlot = 0xffffffffu;
// Stage index of per-stage arrays and bit of stage masks
enum LinkStage : uint32_t { kLinkVertex, kLinkFragment, kLinkGeometry, kLinkControl, kLinkEval, kLinkStages };
// They in the order of the pipeline
constexpr uint32_t kPipeOrder[kLinkStages] = {kLinkVertex, kLinkControl, kLinkEval, kLinkGeometry, kLinkFragment};

// One word per stage, kNoSlot until set
struct StageWords {
    uint32_t v[kLinkStages];
    constexpr StageWords() : v{} {
        for (uint32_t& x : v) x = kNoSlot;
    }
    uint32_t& operator[](uint32_t s) { return v[s]; }
    const uint32_t& operator[](uint32_t s) const { return v[s]; }
    const uint32_t* begin() const { return v; }
    const uint32_t* end() const { return v + kLinkStages; }
};

constexpr uint32_t kStages = static_cast<uint32_t>(Stage::kTessEval) + 1u;
constexpr uint32_t kMaxCaptureBuffers = 4; // of transform feedback
// Varying vec4s, which always fit the IR I/O slots next to the vertex outputs not counted as varyings
// (position, point size, three clip and cull distance vectors, front and back colours, fog coordinate)
constexpr uint32_t kMaxVaryingVec4s = 32;
static_assert(kMaxVaryingVec4s + 10 <= kMaxIo);

struct Options {
    bool es = false; // GLSL ES context: #version defaults to 100 and desktop versions are rejected
    bool instancing = false; // GL_ARB_draw_instanced
    bool texture_array = false; // GL_EXT_texture_array
    bool texture_ms = false;    // GL_ARB_texture_multisample
    bool uniform_blocks = false; // GL_ARB_uniform_buffer_object
    uint32_t max_stage_blocks = 12, max_block_size = 65536;
    bool texture_lod = false;   // GL_ARB_shader_texture_lod: explicit LOD and gradients in both stages
    bool texture_gather = false; // GL_ARB_texture_gather, GL_ARB_texture_query_lod
    bool cube_array = false; // GL_ARB_texture_cube_map_array
    bool separate = false;   // GL_ARB_separate_shader_objects
    bool draw_parameters = false; // GL_ARB_shader_draw_parameters
    bool sample_shading = false; // GL_ARB_sample_shading; gl_NumSamples is a built-in uniform
    uint32_t max_viewports = 0; // GL_ARB_viewport_array, GL_ARB_fragment_layer_viewport
    bool vertex_layer = false;  // GL_AMD_vertex_shader_layer, GL_AMD_vertex_shader_viewport_index
    uint32_t max_version = 120; // highest desktop #version accepted; 130 needs integer shader support, 140 buffer textures, 150 geometry
                                // shaders, 330 the other OpenGL 3.3 features; 400 to 460 take those of their OpenGL version
    uint32_t max_es = 100; // highest GLSL ES #version accepted: 300 of GL_ARB_ES3_compatibility, 310 of GL_ARB_ES3_1_compatibility
    uint32_t max_samples = 4; // gl_MaxSamples
    bool compat = true; // GL_ARB_compatibility: the fixed-function built-ins of GLSL 1.30 stay in later versions
    uint32_t max_uniform_vec4s = 4096; // per stage constant buffer
    uint32_t max_uniform_locations = 65536; // GL_ARB_explicit_uniform_location
    uint32_t max_uniform_bindings = 36;     // GL_MAX_UNIFORM_BUFFER_BINDINGS: layout(binding) of uniform blocks
    uint32_t max_xfb_buffers = 4, max_xfb_components = 64; // layout(xfb_*) of GL_ARB_enhanced_layouts
    // Built-in constants (gl_Max*)
    uint32_t max_cull_distances = 0; // GL_ARB_cull_distance; also the limit of clip and cull distances together
    uint32_t max_lights = 8, max_clip_planes = 8, max_texture_units = 8, max_texture_coords = 8;
    uint32_t max_vertex_attribs = 16, max_varying_vec4s = kMaxVaryingVec4s, max_vertex_texture_units = 16;
    uint32_t max_geometry_texture_units = 16, max_combined_texture_units = 32, max_texture_image_units = 16, max_draw_buffers = 8;
    uint32_t max_dual_source_draw_buffers = 0; // GL_ARB_blend_func_extended
    uint32_t max_geometry_vertices = 256, max_geometry_components = 1024; // gl_MaxGeometryOutputVertices, total components
    int32_t min_texel_offset = -8, max_texel_offset = 7;
    // GL_ARB_tessellation_shader; vec4s without the built-in variables
    bool tessellation = false;
    uint32_t max_patch_vertices = 32, max_tess_level = 64, max_patch_vec4s = 30, max_control_vec4s = 1024;
    uint32_t max_control_texture_units = 16, max_eval_texture_units = 16;
    bool gpu_shader5 = false; // GL_ARB_gpu_shader5
    bool derivative_control = false; // GL_ARB_derivative_control
    bool shader_precision = false; // GL_ARB_shader_precision (no language changes)
    bool es_derivatives = true; // GL_OES_standard_derivatives in GLSL ES 1.00 (the context advertises it)
    bool group_vote = false;  // the driver has Op::kVoteAny, else the groups of GL_ARB_shader_group_vote have one invocation
    uint32_t max_geometry_invocations = 32, max_vertex_streams = 4;
    uint32_t max_subroutines = 256, max_subroutine_locations = 1024; // GL_ARB_shader_subroutine, per stage
    bool tex_offsets = false; // the driver takes constant texel offsets in ir::Inst::offset (else coordinate shifts)
    // Writable memory. Per-stage limits are indexed by Stage.
    // GL_ARB_shader_storage_buffer_object, GL_ARB_shader_atomic_counters and _ops, GL_ARB_shader_image_load_store and _size
    bool storage_buffers = false, atomic_counters = false, images = false;
    uint32_t max_storage_blocks[kStages] = {}, max_combined_storage_blocks = 0, max_storage_bindings = 0, max_storage_block_size = 0;
    uint32_t max_counter_buffers[kStages] = {}, max_combined_counter_buffers = 0, max_counters[kStages] = {}, max_combined_counters = 0;
    uint32_t max_counter_bindings = 0, max_counter_buffer_size = 0;
    uint32_t max_images[kStages] = {}, max_combined_images = 0, max_image_units = 0, max_shader_outputs = 0;
    // GL_ARB_compute_shader
    bool compute = false;
    uint32_t max_group_count[3] = {}, max_group_size[3] = {}, max_group_invocations = 0, max_shared_bytes = 0;
    uint32_t max_compute_texture_units = 0;
};

// Per-stage uniform components (gl_MaxVertexUniformComponents). An element of an array takes a vec4 of the buffer, but
// counts with its own components, one for a scalar (GL 4.6 section 7.6).
inline uint32_t stage_uniform_components(const Options& o) {
    constexpr uint32_t kRequired = 1024; // by OpenGL, also where scalar arrays of that size do not fit
    const uint32_t n = o.max_uniform_vec4s;
    return n >= kRequired ? n : n * 4 < kRequired ? n * 4 : kRequired;
}

// Uniform blocks of a program (GL_MAX_COMBINED_UNIFORM_BLOCKS): those of every stage
inline uint32_t combined_blocks(const Options& o) { return o.max_stage_blocks * ((o.max_version >= 150 ? 3u : 2u) + (o.tessellation ? 2u : 0u)); }

// GL type enums as returned by glGetActiveUniform / glGetActiveAttrib
enum class GlType : uint32_t {
    kNone = 0,
    kInt = 0x1404, kUint = 0x1405, kFloat = 0x1406,
    kVec2 = 0x8B50, kVec3 = 0x8B51, kVec4 = 0x8B52, kIVec2 = 0x8B53, kIVec3 = 0x8B54, kIVec4 = 0x8B55,
    kBool = 0x8B56, kBVec2 = 0x8B57, kBVec3 = 0x8B58, kBVec4 = 0x8B59,
    kMat2 = 0x8B5A, kMat3 = 0x8B5B, kMat4 = 0x8B5C,
    kSampler1D = 0x8B5D, kSampler2D = 0x8B5E, kSampler3D = 0x8B5F, kSamplerCube = 0x8B60,
    kSampler1DShadow = 0x8B61, kSampler2DShadow = 0x8B62, kSampler2DRect = 0x8B63,
    kSampler2DRectShadow = 0x8B64,
    kSampler1DArray = 0x8DC0, kSampler2DArray = 0x8DC1, kSampler1DArrayShadow = 0x8DC3, kSampler2DArrayShadow = 0x8DC4,
    kMat2x3 = 0x8B65, kMat2x4 = 0x8B66, kMat3x2 = 0x8B67, kMat3x4 = 0x8B68, kMat4x2 = 0x8B69, kMat4x3 = 0x8B6A,
    kSamplerCubeShadow = 0x8DC5, kUVec2 = 0x8DC6, kUVec3 = 0x8DC7, kUVec4 = 0x8DC8,
    kISampler1D = 0x8DC9, kISampler2D = 0x8DCA, kISampler3D = 0x8DCB, kISamplerCube = 0x8DCC,
    kISampler1DArray = 0x8DCE, kISampler2DArray = 0x8DCF,
    kUSampler1D = 0x8DD1, kUSampler2D = 0x8DD2, kUSampler3D = 0x8DD3, kUSamplerCube = 0x8DD4,
    kUSampler1DArray = 0x8DD6, kUSampler2DArray = 0x8DD7,
    kSamplerBuffer = 0x8DC2, kISampler2DRect = 0x8DCD, kISamplerBuffer = 0x8DD0, kUSampler2DRect = 0x8DD5, kUSamplerBuffer = 0x8DD8,
    kSamplerCubeArray = 0x900C, kSamplerCubeArrayShadow = 0x900D, kISamplerCubeArray = 0x900E, kUSamplerCubeArray = 0x900F,
    kSampler2DMS = 0x9108, kISampler2DMS = 0x9109, kUSampler2DMS = 0x910A,
    kSampler2DMSArray = 0x910B, kISampler2DMSArray = 0x910C, kUSampler2DMSArray = 0x910D,
    kImage1D = 0x904C, kUImage2DMSArray = 0x906C, // first and last of the 33 image types
    kAtomicCounter = 0x92DB,
};
bool image_format(uint32_t gl_enum); // format layout qualifiers exist for (GL 4.2 table 8.26)
constexpr bool is_image(GlType t) { return t >= GlType::kImage1D && t <= GlType::kUImage2DMSArray; }

// Interned identifier pool
struct Names {
    Vec<char> pool;
    Vec<uint32_t> off, hash;
    uint32_t intern(const char* s, size_t n); // kNoSlot on allocation failure
    uint32_t find(const char* s, size_t n) const;
    const char* str(uint32_t id) const { return pool.data() + off[id]; }
    size_t count() const { return off.size(); }
};

namespace detail {
struct Struct;
struct Member;
struct Symbol;
struct Node;
struct Function;
struct Edge;
struct Block;
struct IoBlock;
} // namespace detail

// Layout qualifiers of evaluation shaders
constexpr uint8_t kTessDomain = 1, kTessSpacing = 2, kTessWinding = 4;

// Shader flags
constexpr uint32_t kShDiscard = 1u << 0, kShFragDepth = 1u << 1, kShFragColor = 1u << 2, kShFragData = 1u << 3,
                   kShInvariantAll = 1u << 4, // #pragma STDGL invariant(all)
                   kShFixedFunction = 1u << 5, // stand-in for a fixed-function stage, set by the caller
                   kShFragOut = 1u << 6,       // writes a user-defined fragment output
                   kShTexOffset = 1u << 7,     // texture lookups with texel offsets
                   kShUpperLeft = 1u << 8, kShPixelInteger = 1u << 9, // layout qualifiers of gl_FragCoord
                   kShEarlyTests = 1u << 10,  // layout(early_fragment_tests) in
                   kShBufLength = 1u << 11, kShImageSize = 1u << 12, // length() of runtime-sized arrays, imageSize()
                   kShNoSize = 1u << 13, // a storage block array that is not the last member has no size
                   kShStreams = 1u << 14, kShBadStream = 1u << 15, // emits to a vertex stream other than 0, beyond the limit
                   kShPrecise = 1u << 16, // declares a precise variable, member or parameter
                   kShTexSamples = 1u << 17; // textureSamples()

// A compiled shader: log plus the checked AST link() consumes. Move-only.
struct Shader {
    Stage stage = Stage::kVertex;
    bool ok = false;
    bool no_memory = false; // nothing else is valid then
    bool es = false;
    uint16_t version = 110;
    uint16_t es3 = 0; // 300 or 310: GLSL ES 3, based on desktop GLSL version with es false
    uint32_t flags = 0;
    Options opt;
    Vec<char> log; // NUL-terminated "0:LINE(COL): error: ..." lines

    // Checked representation (see glsl/internal.h)
    Names names;
    Vec<detail::Struct> structs;
    Vec<detail::Member> members;
    Vec<detail::Symbol> syms;
    Vec<detail::Node> nodes;
    Vec<detail::Function> fns;
    Vec<detail::Edge> edges;
    Vec<detail::Block> blocks;
    Vec<detail::IoBlock> io_blocks; // of shader inputs and outputs
    Vec<uint32_t> lists;   // child lists of nodes and function parameters
    Vec<uint32_t> consts;  // flattened 32-bit constant components
    Vec<uint32_t> globals; // global symbols in declaration order
    Vec<uint32_t> inits;   // global declarations with initializers, run at the start of main
    uint32_t main = kNoSlot;
    // Layout qualifiers of a geometry shader
    bool gs_has_in = false, gs_has_out = false;
    GsPrim gs_in = GsPrim::kPoints, gs_out = GsPrim::kPoints;
    uint32_t gs_max_vertices = kNoSlot, gs_invocations = kNoSlot;
    // Layout qualifiers of the tessellation stages; tess_set: kTess* declared by an evaluation shader
    uint32_t patch_vertices = kNoSlot;
    uint8_t tess_set = 0;
    Domain domain = Domain::kTriangles;
    Spacing spacing = Spacing::kEqual;
    bool ccw = true, point_mode = false;
    uint32_t local_size[3] = {0, 0, 0}; // of a compute shader, 0 without a layout qualifier
    uint32_t xfb_stride[kMaxCaptureBuffers] = {kNoSlot, kNoSlot, kNoSlot, kNoSlot}; // layout(xfb_stride)
    // gl_PerVertex of the outputs (0) and of inputs with an element per vertex (1): members of a redeclaration, used without one
    uint32_t per_vertex[2] = {0, 0};
    bool per_vertex_bare[2] = {false, false};
    uint32_t prelude_syms = 0; // symbols [0, prelude_syms) are built-in

    bool v140() const { return !es && version >= 140; }
    bool v150() const { return !es && version >= 150; }
    bool v330() const { return !es && version >= 330; }
    bool compat() const { return !es && (version < 140 || opt.compat); } // has the fixed-function built-ins
};

// Compiles one shader; returns out.ok. The source need not be NUL-terminated.
bool compile(Stage stage, const char* src, size_t len, const Options& opt, Shader& out);
// Compiles the n shaders attached to one stage of a program as separate compilation units: each is
// preprocessed on its own and globals declared in several units are one variable.
bool compile_units(Stage stage, const char* const* src, const size_t* len, uint32_t n, const Options& opt, Shader& out);

// glBindAttribLocation / glBindFragDataLocation pair
struct AttribBinding {
    const char* name;
    uint32_t location;
    uint32_t index = 0; // glBindFragDataLocationIndexed
};

struct Uniform {
    uint32_t name = 0;         // offset into Program::strings
    GlType type = GlType::kNone;
    uint32_t array = 1;        // active element count (1 for non-arrays)
    bool is_array = false;
    // First word in each stage's constant buffer, kNoSlot if the stage does not use it and for samplers;
    // element k, column c, row r at offset[stage] + (k * cols + c) * 4 + r
    StageWords offset;
    uint8_t cols = 1, rows = 1; // matrix columns (slots per element) and components per slot
    uint32_t sampler = kNoSlot; // first sampler index (element k uses sampler + k)
    uint32_t location = kNoSlot; // first index into Program::locations, none for built-ins and block members
    bool builtin = false;       // gl_* state, filled by libGL from fixed-function state
    bool draw_param = false;    // gl_BaseVertexARB, gl_BaseInstanceARB or gl_DrawIDARB, an attribute to applications
    bool has_init = false;      // 1.20 initializer stored in Program::defaults
    uint32_t binding = kNoSlot; // layout(binding) of a sampler: texture unit of the first element
    uint8_t stages = 0;
    // Member of a uniform or storage block or an atomic counter: layout in bytes, without a location
    uint32_t block = kNoSlot;   // index into Program::blocks or, in Program::buffer_vars, into Program::storage
    uint32_t counter = kNoSlot; // index into Program::counters
    uint32_t block_offset = 0, array_stride = 0, matrix_stride = 0;
    bool row_major = false;
    bool unsized = false; // runtime-sized array of a storage block, counted as one element
    uint32_t top_size = 1, top_stride = 0; // storage blocks: the top-level array this member of its elements is in
    uint32_t image = kNoSlot; // first image index (element k uses image + k)
    bool subroutine = false;  // holds subroutine indices, listed in Program::sub_uniforms
};

// GL_ARB_shader_subroutine: a function that subroutine uniforms of its stage may select
struct Subroutine {
    uint32_t name = 0, index = 0; // index: what the uniforms hold
    uint8_t stage = 0;            // LinkStage
};

struct SubUniform {
    uint32_t name = 0;
    uint32_t uniform = 0;  // index into Program::uniforms
    uint32_t location = 0; // of the first element, in a space of its own per stage
    uint32_t array = 1;
    uint32_t compat = 0, ncompat = 0; // indices of the subroutines that fit, in Program::sub_compat
    uint8_t stage = 0;
    bool is_array = false;
};

// What a uniform location refers to
struct UniformLoc {
    uint32_t uniform = kNoSlot; // index into Program::uniforms, kNoSlot for an unused location
    uint32_t element = 0;
};
constexpr uint32_t kInactiveUniform = kNoSlot - 1u; // location of a declared uniform the program does not use

struct UniformBlock {
    uint32_t name = 0; // "Block", or "Block[n]" for an element of a block array
    uint32_t size = 0; // bytes
    uint32_t binding = kNoSlot; // layout(binding)
    uint8_t stages = 0;
    uint16_t cbuf[kLinkStages] = {}; // IR constant buffer per stage, 0 if the stage does not declare the block
};

// Shader storage block, or the atomic counters of one binding point (without a name)
struct StorageBlock {
    uint32_t name = 0;
    uint32_t size = 0; // bytes, with one element in a runtime-sized array
    uint32_t binding = kNoSlot;
    uint8_t stages = 0;
    uint8_t writes = 0; // stages storing to it
    uint8_t slot[kLinkStages] = {}; // IR storage buffer per stage
};

struct ImageUnit {
    uint32_t uniform = 0; // index into Program::uniforms
    uint32_t element = 0;
    uint8_t stages = 0, writes = 0;
    bool ms = false;      // multisampled, which no image unit provides
    uint8_t unit[kLinkStages] = {}; // image of each stage's IR
};

struct Attribute {
    uint32_t name = 0;
    GlType type = GlType::kNone;
    uint8_t location = 0, locs = 1; // locs consecutive locations (matrix columns, array elements)
    uint8_t array = 1;              // elements of an array (GLSL 1.50)
    bool builtin = false;           // locs 0: gl_VertexID, gl_InstanceID or a draw parameter, without a location
    bool is_array = false;
};

// User-defined fragment output; element k of an array is draw buffer location + k
struct FragOutput {
    uint32_t name = 0;
    GlType type = GlType::kNone;
    uint32_t location = 0, array = 1;
    bool is_array = false;
    uint8_t index = 0; // 1: second source colour (Sem::kColor1)
};

// Vertex shader outputs to record by transform feedback, in the order they are stored
struct Capture {
    const char* const* names = nullptr;
    uint32_t count = 0;
    bool separate = false;    // one buffer per varying instead of a single interleaved one
    uint32_t max_comps = 0;   // components in total, per varying when separate
};

struct Captured {
    uint32_t name = 0;
    GlType type = GlType::kNone; // kNone for gl_NextBuffer and gl_SkipComponents
    uint32_t size = 1; // array elements recorded
    uint32_t buffer = 0, offset = 0; // bytes from the start of the vertex
};

// Consecutive components of one output stored in a buffer
struct CaptureDecl {
    Sem sem = Sem::kGeneric;
    uint8_t index = 0, first = 0, count = 0, buffer = 0;
    uint16_t offset = 0; // bytes from the start of the vertex
    uint8_t stream = 0, unused = 0; // vertex stream, the same for all of a buffer
};

// Varying at the interface of a separable program to another one
struct IoVar {
    uint32_t name = 0; // "Block.member" for interface blocks, also gl_ClipDistance
    uint32_t location = kNoSlot;
    uint8_t component = 0;
    uint32_t slot = 0, slots = 1; // Sem::kGeneric indices
    bool patch = false;           // Sem::kPatch indices instead
};

// Active input of a program's first stage or output of its last one, one per basic type or array of it
struct Resource {
    uint32_t name = 0; // of the array itself if is_array
    GlType type = GlType::kNone;
    uint32_t array = 1;
    uint32_t location = kNoSlot; // none for built-ins and variables of inner interfaces without a layout qualifier
    uint32_t step = 0;           // locations from one array element to the next
    uint8_t component = 0, index = 0, stages = 0;
    bool is_array = false, builtin = false, patch = false;
};

struct SamplerUnit {
    uint32_t uniform = 0; // index into Program::uniforms
    uint32_t element = 0; // array element
    TexTarget target = TexTarget::k2D;
    uint8_t stages = 0;
    TexRet ret = TexRet::kFloat; // isampler* / usampler* read integer textures
    bool buffer = false; // samplerBuffer types, whose target is k1D
    bool scalar = false; // shadow lookups return the comparison result itself instead of a vec4 (GLSL 1.30)
    uint8_t unit[kLinkStages] = {}; // sampler of each stage's IR
};

// Program flags
constexpr uint32_t kPrgPointSize = 1u << 0, kPrgClipVertex = 1u << 1, kPrgDiscard = 1u << 2,
                   kPrgFragDepth = 1u << 3, kPrgFragData = 1u << 4,
                   kPrgVertexId = 1u << 5,     // reads gl_VertexID, which counts from the first array element
                   kPrgClipDistance = 1u << 6, // writes gl_ClipDistance[0..clip_distances-1]
                   kPrgUpperLeft = 1u << 7,    // gl_FragCoord.y counts from the top (layout(origin_upper_left))
                   kPrgPrimitiveId = 1u << 8;  // the fragment shader reads gl_PrimitiveID

struct Program {
    bool ok = false;
    bool no_memory = false; // nothing else is valid then
    bool compute = false;        // vs is a compute shader, the program's only stage with the index 0 of per-stage arrays
    Module vs, fs, gs, tc, te;   // validated IR
    bool has_gs = false, has_tc = false, has_te = false;
    Module& stage(uint32_t s) { return s == kLinkVertex ? vs : s == kLinkFragment ? fs : s == kLinkGeometry ? gs : s == kLinkControl ? tc : te; }
    const Module& stage(uint32_t s) const { return const_cast<Program*>(this)->stage(s); }
    bool has(uint32_t s) const { return s <= kLinkFragment ? !s || !compute : s == kLinkGeometry ? has_gs : s == kLinkControl ? has_tc : has_te; }
    // The stage whose primitives are rasterized
    uint32_t last() const { return has_gs ? kLinkGeometry : has_te ? kLinkEval : has_tc ? kLinkControl : kLinkVertex; }
    Vec<char> strings;           // NUL-terminated names referenced by offset
    Vec<Uniform> uniforms;       // one entry per uniform leaf (struct members flattened)
    uint32_t active_uniforms = 0; // those before it; the rest belong to fixed-function stand-ins only or are draw parameters
    Vec<UniformLoc> locations;
    Vec<UniformBlock> blocks;
    Vec<StorageBlock> storage, counters;
    Vec<Uniform> buffer_vars;    // members of storage blocks, Uniform::block indexes storage
    Vec<SamplerUnit> samplers;   // indexed by sampler index
    Vec<ImageUnit> images;       // indexed by image index
    Vec<Attribute> attribs;
    Vec<FragOutput> frag_outputs;
    Vec<Captured> captured;
    Vec<CaptureDecl> capture_decls; // ascending offsets per buffer
    uint16_t capture_stride[kMaxCaptureBuffers] = {}; // bytes per vertex, 0 for unused buffers
    bool capture_separate = false;
    Vec<uint32_t> defaults[kLinkStages];   // initial constant buffer image per stage, 4 lanes per vec4 slot
    uint32_t uniform_vec4s[kLinkStages] = {}; // constant buffer size per stage in vec4 slots
    StageWords spare; // word of a component no uniform uses, per stage (kNoSlot: none)
    // First of the vec4 slots libGL fills with (LOD bias, min, max, 0), one per sampler of the stage's IR
    StageWords sampler_lod;
    // The same for a word per storage buffer with the bytes bound, a vec4 per image with the results of
    // imageSize() and imageSamples(), and a word per sampler with the samples of its texture
    StageWords sbuf_size, image_size, tex_samples;
    uint32_t varying_vec4s = 0;  // user varying slots
    uint32_t color_outputs = 0;  // bit n: FS writes color output n
    uint32_t int_outputs = 0;    // bit n: color output n holds signed or unsigned integers
    uint32_t clip_distances = 0, cull_distances = 0; // elements of gl_ClipDistance and gl_CullDistance the last stage before the FS provides
    // Interpolation qualifier of gl_Color / gl_SecondaryColor in the FS; without one the shade model applies
    bool color_qualified[2] = {false, false};
    uint32_t flags = 0;
    bool separable = false;
    Vec<IoVar> io_in, io_out;    // of a separable program: inputs of its first and outputs of its last stage
    Vec<Resource> inputs, outputs;
    Vec<Subroutine> subroutines; // by stage and index
    Vec<SubUniform> sub_uniforms; // by stage
    Vec<uint32_t> sub_compat;
    Vec<char> log;               // NUL-terminated link log
    const char* str(uint32_t off) const { return strings.data() + off; }
};

// Links one vertex and one fragment shader with optional tessellation and geometry shaders between them; returns out.ok. binds are glBindAttribLocation pairs,
// frag glBindFragDataLocation pairs, capture the varyings of glTransformFeedbackVaryings. A separable program
// (GL_ARB_separate_shader_objects) keeps the interface of the stages that fixed-function stand-ins replace.
bool link(const Shader& vs, const Shader& fs, const AttribBinding* binds, size_t nbinds, Program& out,
          const AttribBinding* frag = nullptr, size_t nfrag = 0, const Capture& capture = {}, const Shader* gs = nullptr, bool separable = false,
          const Shader* tc = nullptr, const Shader* te = nullptr);

// Links a compute shader
bool link_compute(const Shader& cs, Program& out, bool separable = false);

// Combines the stages of linked separable programs, src per stage (null: without the optional ones), into one that draws:
// inputs are renumbered to the outputs of the stage before them. Uniforms, samplers and blocks of every distinct
// program follow each other in stage order and keep their places in the stages' constant buffers.
bool join(const Program* const (&src)[kLinkStages], Program& out);

// Writes a linked program for load(), which refuses it under another key or from another build
bool save(const Program& p, uint32_t key, Vec<uint8_t>& out);
bool load(const uint8_t* data, size_t n, uint32_t key, Program& p);

// Resolves a glGetUniformLocation name ("a", "a[3]", "s[1].m", "arr[0]") to a uniform entry and
// array element; returns false if not active.
bool find_uniform(const Program& p, const char* name, size_t len, uint32_t& uniform, uint32_t& element);

// The same for an input or output in Program::inputs or Program::outputs
bool find_resource(const Program& p, const Vec<Resource>& list, const char* name, size_t len, uint32_t& resource, uint32_t& element);

// The same for a subroutine uniform of a stage in Program::sub_uniforms
bool find_sub_uniform(const Program& p, uint32_t stage, const char* name, size_t len, uint32_t& uniform, uint32_t& element);
// Locations of subroutine uniforms and indices of subroutines in a stage, with unused ones below the highest
uint32_t sub_locations(const Program& p, uint32_t stage);
uint32_t sub_indices(const Program& p, uint32_t stage);

// Resolves a glGetAttribLocation name; returns -1 if not active.
int32_t find_attrib(const Program& p, const char* name, size_t len);

// Resolves a glGetFragDataLocation name ("a", "a[0]", "a[2]"); returns -1 if not active.
int32_t find_frag_output(const Program& p, const char* name, size_t len, uint32_t* index = nullptr);
// The names of GL_ARB_transform_feedback3 that are no variables: the components to leave out, 0 for gl_NextBuffer
bool capture_layout_name(const char* name, uint32_t& skip);

} // namespace gpu::shader::glsl
