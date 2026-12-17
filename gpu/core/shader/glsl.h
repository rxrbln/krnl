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
// Stage index of per-stage arrays and bit of stage masks: 0 vertex, 1 fragment, 2 geometry
constexpr uint32_t kLinkStages = 3;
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
                                // shaders, 330 the other OpenGL 3.3 features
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
    bool tex_offsets = false; // the driver takes constant texel offsets in ir::Inst::offset (else coordinate shifts)
};

// Per-stage uniform components (gl_MaxVertexUniformComponents): the stage's whole buffer
inline uint32_t stage_uniform_components(const Options& o) { return o.max_uniform_vec4s * 4; }

// Uniform blocks of a program (GL_MAX_COMBINED_UNIFORM_BLOCKS): those of every stage
inline uint32_t combined_blocks(const Options& o) { return o.max_stage_blocks * (o.max_version >= 150 ? kLinkStages : 2u); }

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
};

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

// Shader flags
constexpr uint32_t kShDiscard = 1u << 0, kShFragDepth = 1u << 1, kShFragColor = 1u << 2, kShFragData = 1u << 3,
                   kShInvariantAll = 1u << 4, // #pragma STDGL invariant(all)
                   kShFixedFunction = 1u << 5, // stand-in for a fixed-function stage, set by the caller
                   kShFragOut = 1u << 6,       // writes a user-defined fragment output
                   kShTexOffset = 1u << 7,     // texture lookups with texel offsets
                   kShUpperLeft = 1u << 8, kShPixelInteger = 1u << 9; // layout qualifiers of gl_FragCoord

// A compiled shader: log plus the checked AST link() consumes. Move-only.
struct Shader {
    Stage stage = Stage::kVertex;
    bool ok = false;
    bool es = false;
    uint16_t version = 110;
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
    uint32_t gs_max_vertices = kNoSlot;
    uint32_t xfb_stride[kMaxCaptureBuffers] = {kNoSlot, kNoSlot, kNoSlot, kNoSlot}; // layout(xfb_stride)
    // gl_PerVertex of the outputs (0) and geometry shader inputs (1): members of a redeclaration, used without one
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
    uint32_t offset[kLinkStages] = {kNoSlot, kNoSlot, kNoSlot};
    uint8_t cols = 1, rows = 1; // matrix columns (slots per element) and components per slot
    uint32_t sampler = kNoSlot; // first sampler index (element k uses sampler + k)
    uint32_t location = kNoSlot; // first index into Program::locations, none for built-ins and block members
    bool builtin = false;       // gl_* state, filled by libGL from fixed-function state
    bool draw_param = false;    // gl_BaseVertexARB, gl_BaseInstanceARB or gl_DrawIDARB, an attribute to applications
    bool has_init = false;      // 1.20 initializer stored in Program::defaults
    uint32_t binding = kNoSlot; // layout(binding) of a sampler: texture unit of the first element
    uint8_t stages = 0;
    // Member of a uniform block: std140 layout in bytes, without a location
    uint32_t block = kNoSlot;
    uint32_t block_offset = 0, array_stride = 0, matrix_stride = 0;
    bool row_major = false;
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
};

// Varying at the interface of a separable program to another one
struct IoVar {
    uint32_t name = 0; // "Block.member" for interface blocks, also gl_ClipDistance
    uint32_t location = kNoSlot;
    uint8_t component = 0;
    uint32_t slot = 0, slots = 1; // Sem::kGeneric indices
};

// Active input of a program's first stage or output of its last one, one per basic type or array of it
struct Resource {
    uint32_t name = 0; // of the array itself if is_array
    GlType type = GlType::kNone;
    uint32_t array = 1;
    uint32_t location = kNoSlot; // none for built-ins and variables of inner interfaces without a layout qualifier
    uint32_t step = 0;           // locations from one array element to the next
    uint8_t component = 0, index = 0, stages = 0;
    bool is_array = false, builtin = false;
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
    Module vs, fs, gs;           // validated IR
    bool has_gs = false;
    Vec<char> strings;           // NUL-terminated names referenced by offset
    Vec<Uniform> uniforms;       // one entry per uniform leaf (struct members flattened)
    uint32_t active_uniforms = 0; // those before it; the rest belong to fixed-function stand-ins only or are draw parameters
    Vec<UniformLoc> locations;
    Vec<UniformBlock> blocks;
    Vec<SamplerUnit> samplers;   // indexed by sampler index
    Vec<Attribute> attribs;
    Vec<FragOutput> frag_outputs;
    Vec<Captured> captured;
    Vec<CaptureDecl> capture_decls; // ascending offsets per buffer
    uint16_t capture_stride[kMaxCaptureBuffers] = {}; // bytes per vertex, 0 for unused buffers
    bool capture_separate = false;
    Vec<uint32_t> defaults[kLinkStages];   // initial constant buffer image per stage, 4 lanes per vec4 slot
    uint32_t uniform_vec4s[kLinkStages] = {}; // constant buffer size per stage in vec4 slots
    uint32_t spare[kLinkStages] = {kNoSlot, kNoSlot, kNoSlot}; // word of a component no uniform uses, per stage (kNoSlot: none)
    // First of the vec4 slots libGL fills with (LOD bias, min, max, 0), one per sampler of the stage's IR
    uint32_t sampler_lod[kLinkStages] = {kNoSlot, kNoSlot, kNoSlot};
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
    Vec<char> log;               // NUL-terminated link log
    const char* str(uint32_t off) const { return strings.data() + off; }
};

// Links one vertex and one fragment shader with an optional geometry shader between them; returns out.ok. binds are glBindAttribLocation pairs,
// frag glBindFragDataLocation pairs, capture the varyings of glTransformFeedbackVaryings. A separable program
// (GL_ARB_separate_shader_objects) keeps the interface of the stages that fixed-function stand-ins replace.
bool link(const Shader& vs, const Shader& fs, const AttribBinding* binds, size_t nbinds, Program& out,
          const AttribBinding* frag = nullptr, size_t nfrag = 0, const Capture& capture = {}, const Shader* gs = nullptr, bool separable = false);

// Combines the stages of linked separable programs, src per stage (null: no geometry shader), into one that draws:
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

// Resolves a glGetAttribLocation name; returns -1 if not active.
int32_t find_attrib(const Program& p, const char* name, size_t len);

// Resolves a glGetFragDataLocation name ("a", "a[0]", "a[2]"); returns -1 if not active.
int32_t find_frag_output(const Program& p, const char* name, size_t len, uint32_t* index = nullptr);
// The names of GL_ARB_transform_feedback3 that are no variables: the components to leave out, 0 for gl_NextBuffer
bool capture_layout_name(const char* name, uint32_t& skip);

} // namespace gpu::shader::glsl
