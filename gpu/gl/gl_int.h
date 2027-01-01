// OpenGL client library internals shared by the context and the GLSL / programmable pipeline paths
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "gl_client.h"
#include "abi/drm.h"
#include "abi/wm.h"
#include "abi/endian.h"
#include "usr/usr.h"
#include "common/math.h"
#include "common/ring_client.h"
#include "core/state.h"
#include "core/util/sw_tnl.h"
#include "core/pipe.h"
#include "core/fmt2d.h"
#include "core/shader/arb.h"

namespace gpu::shader::glsl {
struct Options;
struct Program;
} // namespace gpu::shader::glsl

namespace glint {

// User clip planes: the G80 class hardware and the shader linkage provide 8 clip distances
inline constexpr uint32_t kMaxClipPlanes = 8;
// Draw buffers and colour attachments the state holds; max_draw_buffers() is what the context provides
inline constexpr uint32_t kMaxDrawBuffers = gpu::pipe::kMaxTargets;
// Largest texture image in MB (proxy and specification limit)
inline constexpr uint32_t kMaxTextureMbytes = 1024;

struct GlslState;
struct ArbState;
struct SavedClientAttrib;

template <typename T>
struct DynArray {
    T*     data;
    size_t count;
    size_t cap;

    bool ensure(size_t n) {
        if (n <= cap) return true;
        size_t nc = cap ? cap * 2u : 16u;
        while (nc < n) nc *= 2u;
        T* p = static_cast<T*>(usr::malloc(nc * sizeof(T)));
        if (!p) return false;
        if (data && count) __builtin_memcpy(p, data, count * sizeof(T));
        __builtin_memset(p + count, 0, (nc - count) * sizeof(T));
        if (data) usr::free(data);
        data = p;
        cap = nc;
        return true;
    }
    bool resize(size_t n) {
        if (!ensure(n)) return false;
        if (n > count) __builtin_memset(data + count, 0, (n - count) * sizeof(T));
        count = n;
        return true;
    }
    void release() {
        if (data) usr::free(data);
        data = nullptr;
        count = 0u;
        cap = 0u;
    }
    T& operator[](size_t i) { return data[i]; }
    const T& operator[](size_t i) const { return data[i]; }
};


} // namespace glint

#include "gl/gl_names.h"

namespace glint {

using gpu::core::CullMode;
using gpu::core::ViewportState;
using gpu::core::util::Mat4;

constexpr size_t kMatrixStackDepth = 32;
// ARB_vertex_program matrices GL_MATRIXi_ARB and their stack depth
constexpr uint32_t kMaxProgramMatrices = 8, kProgMatrixStackDepth = 8;
constexpr size_t kMaxTexUnits      = 96; // storage, image_units() is the limit; fixed function uses the first fixed_units()
constexpr size_t kMapAlign         = 64; // GL_MIN_MAP_BUFFER_ALIGNMENT
constexpr size_t kMaxStageTexUnits = 32; // limit of the pipe applies, GL_MAX_(VERTEX_)TEXTURE_IMAGE_UNITS
constexpr size_t kMaxTexCoords     = 8; // GL_MAX_TEXTURE_COORDS: units with coordinates and texture matrices
constexpr size_t kHints            = 8;   // hint targets of glHint
constexpr size_t kMaxAttribStack   = 16;  // GL_MAX_ATTRIB_STACK_DEPTH
constexpr size_t kPixelMaps        = 10;  // GL_PIXEL_MAP_I_TO_I .. GL_PIXEL_MAP_A_TO_A
constexpr size_t kMaxGlLights      = 8;
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
constexpr size_t kGlShmBytes       = 65536u;
#elif defined(__i386__)
constexpr size_t kGlShmBytes       = 65536u;
#else
constexpr size_t kGlShmBytes       = 4096u;
#endif
constexpr size_t kGlCsBytes        = kGlShmBytes - 128u;
// Buffered draws whose vertex data travels in the command stream can fill
// the default window several times per frame. Keep the inline array small.
constexpr size_t kStreamWindow = 512u << 10;
constexpr size_t kMaxReadBytes     = 16u << 20; // most the shared window grows to for reads
constexpr size_t kDlBlockOps       = 128;

struct GlBuffer {
    bool     allocated;
    uint8_t* ptr; // from buffer_alloc
    size_t   size;
    size_t   cap;
    GLenum   usage;
    bool     bound = false; // object exists once its name was bound (GL 2.1 section 2.9)
    bool     mapped = false;
    bool     deleted = false; // only vertex array objects and textures still use it
    bool     texels = false;  // was attached to a buffer texture
    GLbitfield map_access = 0; // GL_MAP_*_BIT of the current mapping
    size_t   map_off = 0, map_len = 0;
    bool     immutable = false; // made by glBufferStorage with the flags of storage
    GLbitfield storage = 0;
    uint8_t* seen = nullptr;  // while mapped persistently for writing: the contents commands issued so far were given

    // A mapping that keeps the buffer from being used otherwise
    bool locked() const { return mapped && !(map_access & GL_MAP_PERSISTENT_BIT); }
};
uint8_t* buffer_alloc(size_t bytes); // at a multiple of kMapAlign
void buffer_release(uint8_t* p);

// Fence sync object (ARB_sync): server query kSyncQuery + index
struct GlSync {
    bool allocated, signaled;
};
constexpr uint32_t kSyncQuery = 0x80000000u; // above the query names
constexpr uint32_t kFinishQuery = kSyncQuery - 1u, kNowQuery = kSyncQuery - 2u;
constexpr uint32_t kStreamSlices = 4u, kStreamFenceBase = kSyncQuery - 2u - kStreamSlices;
bool gl_timestamp(GLint64& ns); // GL_TIMESTAMP, false without GL_ARB_timer_query
bool glsl_buffer_reserve(uint32_t id); // GPU memory for the buffer's current size, gl_glsl.cc
void sync_finish(); // waits until the GPU completed every command, gl_sync.cc
uint8_t* shm_buf_map(uint32_t shm_id, uint32_t bytes);
void shm_buf_unmap(uint32_t shm_id);

// Shader stages of a program apart from compute, in the order of gpu::shader::glsl::LinkStage
constexpr uint32_t kGlStages = 5;

struct GlQuery {
    bool     allocated; // name in use (GenQueries or BeginQuery)
    bool     created;   // object exists: BeginQuery was called (IsQuery)
    bool     active;
    bool     on_server; // gpu-srv holds the query object (counted queries)
    bool     pending;   // ended, result not yet received
    bool     gpu_part;  // primitive query: gpu-srv counted draws with a geometry shader, added to result
    GLenum   target;    // of the first glBeginQuery
    uint32_t stream;    // primitive query: vertex stream of the last glBeginQueryIndexed
    uint64_t result;
};

// Transform feedback (gl_xfb.cc)
constexpr uint32_t kMaxStreams = gpu::shader::kMaxVertexStreams;
struct GlXfbBinding {
    uint32_t buf;
    size_t   off, size; // size 0: up to the end of the buffer
};
// Transform feedback object (GL_ARB_transform_feedback2), the bound one's state lives in GlXfb
struct GlXfbObject {
    bool     allocated, created;
    bool     active, paused, ended; // ended: after a glEndTransformFeedback
    bool     started; // a draw of prims_unknown() recorded since glBeginTransformFeedback
    GLenum   mode;
    GLuint   prog[kGlStages]; // programs it records with, referenced while active
    GlXfbBinding bind[abi::kPipeMaxStreamBuffers];
    uint64_t verts;   // recorded since glBeginTransformFeedback by other draws
    uint64_t range_at[kMaxStreams]; // vertices ahead of the ranges that draws with one append to
    bool recording() const { return active && !paused; }
};
enum PrimQuery : uint32_t { kPrimsGenerated, kPrimsWritten, kStreamOverflow, kAnyOverflow, kPrimQueries, kPrimCounts = 2 };
// Primitives that draws with a geometry shader made or recorded: counted by server query kCountQuery + index on behalf
// of a feedback object and the queries active meanwhile. An overflow is the difference of the two counts.
struct GlXfbCount {
    bool     allocated, ready, used; // used: the server has its query
    bool     generated;
    uint32_t object, query, over[2]; // object: name + 1; 0 for none or gone. over: queries of the stream's and of any overflow
    uint64_t value;
    uint32_t stream;
};
constexpr uint32_t kCountQuery = 0x40000000u; // above the query names
struct GlXfb : GlXfbObject {
    uint32_t object; // its name
    uint32_t bound;  // GL_TRANSFORM_FEEDBACK_BUFFER
    uint64_t generated, written, lost; // primitives so far, without those of GlXfbCount; lost: no room for them in a recording
    uint32_t query[kPrimQueries][kMaxStreams]; // active queries by vertex stream, of kAnyOverflow the first only
    uint32_t count[kPrimCounts][kMaxStreams];  // index + 1 of the open GlXfbCount
    uint32_t appends;            // name + 1 of the object the pipe can append to
};

// Uniform buffer binding points (gl_ubo.cc)
constexpr uint32_t kMaxUboBindings = 84u, kUboAlign = 256u;
struct GlUboBinding {
    uint32_t buf;
    size_t   off, size; // size 0: up to the end of the buffer
};
struct GlUbo {
    uint32_t     bound; // GL_UNIFORM_BUFFER
    GlUboBinding bind[kMaxUboBindings];
};

// Binding points of buffers and images shaders write (gl_storage.cc)
constexpr uint32_t kMaxSsboBindings = 32u, kMaxCounterBindings = 8u, kMaxImageUnits = 32u, kSsboAlign = 256u;
struct GlImageUnit {
    GLuint tex;
    GLint  level, layer;
    GLenum access, format; // 0: not bound since the context was made
    bool   layered;
};
struct GlStorage {
    uint32_t     ssbo_bound, counter_bound, dispatch_bound; // GL_SHADER_STORAGE_BUFFER, GL_ATOMIC_COUNTER_BUFFER, GL_DISPATCH_INDIRECT_BUFFER
    GlUboBinding ssbo[kMaxSsboBindings], counter[kMaxCounterBindings];
    GlImageUnit  image[kMaxImageUnits];
};

// Program pipeline object (gl_sso.cc): program names per stage, in the order of glsl::LinkStage
struct GlPipeline {
    bool        allocated, created; // named by glGenProgramPipelines, and used since
    bool        validated;
    GLuint      stage[kGlStages], compute;
    GLuint      active;             // glActiveShaderProgram
    const char* log;                // why glValidateProgramPipeline failed
};

// Texture targets a unit binds separately (GL 2.1 section 3.8.12); kTgtCount for other enums
enum : uint8_t { kTgt1D, kTgt2D, kTgt3D, kTgtCube, kTgtRect, kTgt1DArray, kTgt2DArray, kTgtCubeArray, kTgt2DMS, kTgt2DMSArray, kTgtBuffer, kTgtCount };
constexpr uint32_t kTgtFixed = kTgt1DArray; // the targets before it texture without shaders
inline uint32_t tex_tgt(GLenum target) {
    return target == GL_TEXTURE_1D ? kTgt1D : target == GL_TEXTURE_2D ? kTgt2D : target == GL_TEXTURE_3D ? kTgt3D
         : target == GL_TEXTURE_CUBE_MAP ? kTgtCube : target == GL_TEXTURE_RECTANGLE ? kTgtRect
         : target == GL_TEXTURE_1D_ARRAY ? kTgt1DArray : target == GL_TEXTURE_2D_ARRAY ? kTgt2DArray
         : target == GL_TEXTURE_CUBE_MAP_ARRAY ? kTgtCubeArray
         : target == GL_TEXTURE_2D_MULTISAMPLE ? kTgt2DMS : target == GL_TEXTURE_2D_MULTISAMPLE_ARRAY ? kTgt2DMSArray
         : target == GL_TEXTURE_BUFFER ? kTgtBuffer : kTgtCount;
}
// Layers given as the depth of the image; cube map arrays count each face
constexpr bool tgt_depth_layers(uint32_t k) { return k == kTgt2DArray || k == kTgtCubeArray; }
constexpr bool tgt_ms(uint32_t k) { return k == kTgt2DMS || k == kTgt2DMSArray; }
inline GLenum tgt_enum(uint32_t k) {
    constexpr GLenum e[kTgtCount] = {GL_TEXTURE_1D, GL_TEXTURE_2D, GL_TEXTURE_3D, GL_TEXTURE_CUBE_MAP,
                                     GL_TEXTURE_RECTANGLE, GL_TEXTURE_1D_ARRAY, GL_TEXTURE_2D_ARRAY, GL_TEXTURE_CUBE_MAP_ARRAY,
                                     GL_TEXTURE_2D_MULTISAMPLE, GL_TEXTURE_2D_MULTISAMPLE_ARRAY, GL_TEXTURE_BUFFER};
    return e[k];
}

inline uint32_t proxy_tgt(GLenum target) {
    return target == GL_PROXY_TEXTURE_1D ? kTgt1D : target == GL_PROXY_TEXTURE_2D ? kTgt2D
         : target == GL_PROXY_TEXTURE_3D ? kTgt3D : target == GL_PROXY_TEXTURE_CUBE_MAP ? kTgtCube
         : target == GL_PROXY_TEXTURE_RECTANGLE ? kTgtRect : target == GL_PROXY_TEXTURE_1D_ARRAY ? kTgt1DArray
         : target == GL_PROXY_TEXTURE_2D_ARRAY ? kTgt2DArray : target == GL_PROXY_TEXTURE_CUBE_MAP_ARRAY ? kTgtCubeArray
         : target == GL_PROXY_TEXTURE_2D_MULTISAMPLE ? kTgt2DMS
         : target == GL_PROXY_TEXTURE_2D_MULTISAMPLE_ARRAY ? kTgt2DMSArray : kTgtCount;
}
// Target index for image data, levels and mipmaps, which multisampled and buffer textures do not have
inline uint32_t tex_img_tgt(GLenum target) {
    const uint32_t k = tex_tgt(target);
    return k < kTgt2DMS ? k : kTgtCount;
}

// Cube map face 0..5 of a GL_TEXTURE_CUBE_MAP_POSITIVE_X.. image target, 6 for other enums
constexpr uint32_t kCubeFaces = 6;
inline uint32_t cube_face(GLenum target) {
    const uint32_t f = target - GL_TEXTURE_CUBE_MAP_POSITIVE_X;
    return f < kCubeFaces ? f : kCubeFaces;
}
// Pipe-only 2D image targets: the target index and cube face of a cube face or rectangle target
inline bool pipe2d_target(GLenum target, uint32_t& k, uint32_t& face) {
    face = cube_face(target);
    k = face < kCubeFaces ? kTgtCube : target == GL_TEXTURE_RECTANGLE ? kTgtRect : kTgtCount;
    return k != kTgtCount;
}

// Last image specified on a proxy target, all zero when it did not fit (GL 2.1 section 3.8.1)
struct GlProxy {
    uint32_t level, width, height, depth;
    GLenum   ifmt, base;
    uint32_t samples;       // multisampled targets
    bool     fixed_samples;
};

// Sampling state of a texture or sampler object (GL 2.1 table 3.19)
struct GlSampling {
    GLenum wrap_s, wrap_t, wrap_r, min_filter, mag_filter, compare_mode, compare_func, srgb_decode;
    float  border[4], min_lod, max_lod, lod_bias, max_aniso;
    uint32_t border_int[4]; // for integer images
};
inline void init_sampling(GlSampling& s) {
    s = GlSampling{};
    s.wrap_s = s.wrap_t = s.wrap_r = GL_REPEAT;
    s.min_filter = GL_NEAREST_MIPMAP_LINEAR, s.mag_filter = GL_LINEAR;
    s.compare_mode = GL_NONE, s.compare_func = GL_LEQUAL, s.srgb_decode = GL_DECODE_EXT;
    s.min_lod = -1000.0f, s.max_lod = 1000.0f, s.max_aniso = 1.0f;
}
struct GlSampler : GlSampling {
    bool allocated;
};

// Texture object parameters (GL 2.1 table 6.16), GL_TEXTURE_BIT state of the bound objects
struct GlTexParams : GlSampling {
    GLenum   depth_mode;
    GLenum   ds_mode;    // GL_DEPTH_STENCIL_TEXTURE_MODE
    GLenum   swizzle[4]; // GL_RED .. GL_ALPHA, GL_ZERO, GL_ONE
    float    priority;
    int32_t  base_level, max_level;
    bool     auto_mips;  // GL_GENERATE_MIPMAP
};

struct GlTexture : GlTexParams {
    bool     allocated;
    bool     immutable;      // glTexStorage*: the images stay as they were specified
    uint32_t storage_levels; // of an immutable texture, 0 for a full mipmap chain
    GLenum   target; // set by the first bind
    uint32_t width, height, depth;
    GLenum   base_fmt, ifmt;
    bool     has_mips;
    // Typed copy for the programmable pipeline (B8G8R8A8, full mip chain)
    uint32_t pipe_handle, pipe_levels, pipe_defined; // pipe_defined: bit per uploaded level
    uint32_t pipe_w, pipe_h, pipe_d;                  // level 0 extent of the pipe copy
    abi::PipeFmt pipe_fmt;
    uint32_t gen;        // content generation, render targets reload when it changes
    uint32_t serial;     // unique per texture object, keys its separately stored mip images
    uint32_t samples;    // per texel of multisampled targets, else 0
    bool     fixed_samples; // as given to glTexImage*Multisample
    uint32_t face_defined[6]; // cube maps: bit per level defined on the face
    GLenum   face_ifmt[6];    // cube maps: internal format of each face's level 0
    uint32_t buffer;          // buffer textures: the attached object, its texel format is ifmt
    size_t   buf_off, buf_size; // range of it, size 0 for all
    // Texture views (GL_ARB_texture_view): textures share pipe_handle, each with its own format pipe_fmt and part of it
    bool     shared;
    uint32_t view_level, view_layer; // first ones in the storage
    uint32_t imm_levels;             // GL_TEXTURE_IMMUTABLE_LEVELS
    bool     rgba; // colours are stored in RGBA order, as images of other formats see them
};
// Block data of a compressed image (gl_compress.cc)
struct GlCompImage {
    uint32_t serial, level, face, w, h, d; // texture serial; cube map face or kCubeFaces; array layers
    GLenum   ifmt;
    abi::PipeFmt fmt;
    uint8_t* blocks; // of the layers in turn
    uint32_t z;      // of a single layer from comp_layer()
    uint8_t* mem;    // allocation with the blocks, which the images of texture views share
};

struct GlLight {
    bool  enabled;
    float pos[4];
    float eye_pos[4]; // position transformed by the modelview matrix at specification
    float amb[4];
    float diff[4];
    float spec[4];
    float spot_dir[3]; // eye space, transformed by the modelview matrix at specification
    float spot_exp, spot_cutoff;
    float att[3];      // constant, linear, quadratic
};

struct GlMaterial {
    float amb[4];
    float diff[4];
    float spec[4];
    float emis[4];
    float shininess;
};

struct GlImmVert {
    float x, y, z, w, r, g, b, a, u, v, u1, v1;
};

// Texture coordinate array of a client texture unit
struct GlTexCoordArray {
    bool        va_uv_en;
    const void* va_uv_ptr;
    uint32_t    va_uv_vbo;
    GLint       va_uv_sz;
    GLenum      va_uv_type;
    GLsizei     va_uv_stride;
    GLsizei     va_uv_count; // EXT_vertex_array: static elements given to glTexCoordPointerEXT
};

// Texture environment of a unit (GL 2.1 section 3.8.13)
struct GlTexEnv {
    GLenum env_mode, combine_rgb, combine_alpha;
    GLenum src_rgb[3], src_alpha[3], op_rgb[3], op_alpha[3]; // GL_COMBINE arguments (GL 2.1 table 3.24)
    float  rgb_scale, alpha_scale;
    float  env_color[4];
    float  lod_bias; // GL_TEXTURE_FILTER_CONTROL bias added to the object's (GL 2.1 section 3.8.8)
};

struct GlTexUnit : GlTexCoordArray, GlTexEnv {
    bool        tex_en[kTgtCount];
    uint8_t     gen_en; // bits: GL_TEXTURE_GEN_S, T, R, Q, GL_TEXTURE_CUBE_MAP
    GLenum      gen_mode[4];               // GL_TEXTURE_GEN_MODE of S, T, R, Q
    float       gen_obj[4][4], gen_eye[4][4]; // GL_OBJECT_PLANE, GL_EYE_PLANE (eye space)
    uint32_t    bound[kTgtCount];
    uint32_t    sampler; // sampler object in place of the textures' own state
    Mat4        tex_stack[kMatrixStackDepth];
    size_t      tex_top;
    bool        tex_non_ident;
    float       cur_u, cur_v, cur_r, cur_q; // current texture coordinates s, t, r, q
};

// Projected s and t of the current texture coordinates for the screen-space paths
inline float tc_s(const GlTexUnit& tu) { return tu.cur_q != 0.0f && tu.cur_q != 1.0f ? tu.cur_u / tu.cur_q : tu.cur_u; }
inline float tc_t(const GlTexUnit& tu) { return tu.cur_q != 0.0f && tu.cur_q != 1.0f ? tu.cur_v / tu.cur_q : tu.cur_v; }

// Texture environment and current texture coordinate defaults (GL 2.1 tables 6.5, 6.21)
inline void init_tex_unit(GlTexUnit& tu) {
    tu.env_mode = tu.combine_rgb = tu.combine_alpha = GL_MODULATE;
    tu.rgb_scale = tu.alpha_scale = 1.0f;
    tu.cur_q = 1.0f;
    tu.src_rgb[0] = tu.src_alpha[0] = GL_TEXTURE;
    tu.src_rgb[1] = tu.src_alpha[1] = GL_PREVIOUS;
    tu.src_rgb[2] = tu.src_alpha[2] = GL_CONSTANT;
    tu.op_rgb[0] = tu.op_rgb[1] = GL_SRC_COLOR, tu.op_rgb[2] = GL_SRC_ALPHA;
    tu.op_alpha[0] = tu.op_alpha[1] = tu.op_alpha[2] = GL_SRC_ALPHA;
}

constexpr uint32_t kMaxListNesting = 64; // GL_MAX_LIST_NESTING

enum class DlOpKind : uint8_t {
    kBegin = 1, kEnd, kVertex4f, kColor4f, kNormal3f, kTexCoord2f,
    kEnable, kDisable, kTranslate, kRotate, kScale, kPushMat, kPopMat,
    kBindTex, kShadeModel, kRasterPos4f, kWindowPos3f, kIndexf,
    kCallList, kListBase, kClear, kClearColor, kMaterial, kLight, kLightModel, kColorMaterial, kVertexAttrib,
    kRect, kBitmap, kDrawList, kEdgeFlag, kCall,
};

struct DlOp {
    DlOpKind kind;
    GLenum   e0;
    float    f[4];
    GLenum   e1 = 0u;
    void*    blob = nullptr; // owned bitmap bits, nested DisplayList, DlCall or cached DlMesh (kBegin)
};

// Lists are chains of heap blocks; released blocks are reused by later recordings.
struct DlBlock {
    DlBlock* next;
    size_t count;
    DlOp ops[kDlBlockOps];
};

// An immutable run of a display list. The original commands stay available
// for feedback, outlined polygons and draws that need different inputs.
struct DlMesh {
    DlBlock* end = nullptr;
    size_t last = 0;
    uint32_t handle = 0, vertices = 0, indices = 0;
    const float* normal = nullptr; // last Normal command, if any
    float initial[3]{};
    bool inherited = false;
};

bool dl_mesh(DlBlock* block, size_t i, DlMesh& m, gpu::Vec<uint32_t>& data, gpu::Vec<uint16_t>& indices);
bool glsl_draw_list(DlBlock*& block, size_t& i);
void gem_close(uint32_t h);

struct DisplayList {
    bool allocated;
    DlBlock* first;
    DlBlock* last;
};

// Renderbuffer: colour formats share the 32-bit window layout, depth and stencil formats a Z24S8 BO.
struct GlRbo {
    bool     allocated, created; // created: bound once (glIsRenderbuffer)
    GLenum   ifmt, base;         // requested format; colour base format, GL_DEPTH_COMPONENT, GL_STENCIL_INDEX or GL_DEPTH_STENCIL
    uint32_t handle, width, height;
    uint32_t rows;               // of the storage, the image is at the bottom
    abi::PipeFmt fmt;
    uint32_t samples;            // 0 for a single-sampled image
};

// Colour attachment i is att[kAttColor + i]
enum : uint8_t { kAttColor, kAttDepth = kAttColor + kMaxDrawBuffers, kAttStencil, kAttCount };
struct GlAttach {
    GLenum   type;      // GL_NONE, GL_TEXTURE or GL_RENDERBUFFER
    uint32_t name, level;
    GLenum   textarget;
    uint32_t layer;     // 3D texture slice (zoffset) or cube map face
    bool     layered;   // all layers (glFramebufferTexture)
};

struct GlFbo {
    bool     allocated, created;
    GlAttach att[kAttCount];
    GLenum   draw_bufs[kMaxDrawBuffers], read_buf;
    uint32_t dummy_color, dummy_w, dummy_h, dummy_samples; // fixed-function colour target without colour attachment
    GLint    def_w, def_h, def_layers, def_samples;        // without attachments (GL_ARB_framebuffer_no_attachments)
    bool     def_fixed;
};

// Render target of an attached texture level the pipe does not render into in place, synced to the texture by copies
struct GlTexRt {
    uint32_t tex, level, layer, handle, width, height, gen;
    uint32_t rows;  // of the storage, the image is at the bottom
    bool     dirty; // rendered since the last copy to the texture
    abi::PipeFmt fmt;
    uint32_t samples;
};

// Framebuffer as rendering and reading resolve it (window or FBO). The attachments of an FBO share their storage height,
// so that GL row 0 is the last row of all of them: height is that, width the smallest one.
// Where the image of an attachment lies in its storage
struct GlImagePlace {
    uint32_t handle, level, layer;
    bool part = false; // one image of a mipmapped or layered texture, or stored in fewer components
    abi::PipeFmt view = abi::PipeFmt::kNone; // format of a texture view, kNone: the storage's own
};

struct GlFbView {
    GLenum   status;
    uint32_t color, target, zs, width, height; // color: first colour buffer; target: it or the fixed-function stand-in
    uint32_t rows;   // of the framebuffer itself; height covers the highest attachment in top-down ones
    GLenum   color_base;                         // GL_NONE without colour buffer
    bool     depth, stencil, zs_24s8;            // zs_24s8: the depth buffer has stencil bits
    abi::PipeFmt zs_fmt, s_fmt;
    bool     zs_apart;                           // depth in zs_at, stencil in s_at; otherwise both are the same
    abi::PipeFmt color_fmt;                      // of the first colour buffer
    bool     any_srgb;                           // a colour buffer is sRGB encoded
    bool     any_float;                          // a colour buffer has floating-point components
    bool     any_signed;                         // a colour buffer is signed normalized
    bool     any_wide;                           // fmt_wide holds for a colour buffer
    bool     any_int;                            // a colour buffer has integer components
    uint32_t colors[kMaxDrawBuffers];            // draw: colour buffer of each draw buffer, 0 for none
    GlImagePlace color_at[kMaxDrawBuffers], zs_at, s_at;
    GLenum   bases[kMaxDrawBuffers];
    abi::PipeFmt fmts[kMaxDrawBuffers];
    uint32_t ncolors;                            // draw buffers up to the last one with a colour buffer
    uint32_t samples;                            // of every attachment, 0 when single-sampled
};

// Point size, distance attenuation and point sprites (GL 2.1 table 6.7)
struct GlPointState {
    float    point_size, point_size_min, point_size_max, point_fade_thresh, point_atten[3];
    uint32_t coord_replace; // bit per texture unit
    bool     sprite_lower_left;
};

// Blending and colour mask of a draw buffer
struct GlBlend {
    GLenum  src_rgb, dst_rgb, src_a, dst_a, eq, eq_alpha;
    bool    en;
    uint8_t mask; // RGBA write bits
};
// All draw buffers
struct GlBlendState {
    GlBlend blend[kMaxDrawBuffers];
};

// Pixel transfer, map switches and zoom (GL_PIXEL_MODE_BIT)
struct GlPixelMode {
    float   px_scale[4], px_bias[4], depth_scale, depth_bias;
    int32_t index_shift, index_offset;
    bool    map_color, map_stencil;
    float   zoom_x, zoom_y;
};

constexpr uint32_t kMaxViewports = abi::kPipeMaxViewports;
struct GlViewRect { float x, y, w, h, n, f; }; // window coordinates of GL and the depth range

struct SavedAttrib {
    GLbitfield mask;
    // GL_ENABLE_BIT
    bool depth_test, cull_en, scissor_en, alpha_test, color_sum_en, multisample_en, sample_cov_en, prog_point_size;
    bool lighting_en, color_mat_en, normalize_en, rescale_norm_en, fog_en, stencil_test;
    bool poly_offset_fill, poly_offset_line, poly_offset_point;
    uint8_t clip_plane_mask;
    bool clip_upper, clip_zero;
    GlLight lights[kMaxGlLights]; // enables, and GL_LIGHTING_BIT
    bool tex_en[kMaxTexUnits][kTgtCount];
    uint8_t gen_en[kMaxTexUnits];
    uint64_t misc_caps;
    GlPointState point; // GL_POINT_BIT
    // GL_TRANSFORM_BIT, GL_HINT_BIT, GL_LIST_BIT, GL_MULTISAMPLE_BIT
    GLenum mat_mode, hints[kHints];
    float clip_planes[kMaxClipPlanes][4];
    uint32_t list_base;
    float sample_cov_val, min_sample_shading;
    uint32_t sample_mask;
    bool sample_cov_inv;
    GlPixelMode pixel; // GL_PIXEL_MODE_BIT; the pixel maps are copies owned by the entry
    GLenum read_buffer;
    DynArray<float> pixel_maps[kPixelMaps];
    // GL_EVAL_BIT
    uint64_t eval_caps;
    uint32_t grid1_n, grid2_n[2];
    float grid1_u[2], grid2_u[2], grid2_v[2];
    // GL_CURRENT_BIT
    float cur_r, cur_g, cur_b, cur_a, cur_nx, cur_ny, cur_nz, cur_sec_r, cur_sec_g, cur_sec_b, cur_fog_coord;
    float cur_index, cur_tex[kMaxTexCoords][4];
    uint32_t attr_cur[gpu::pipe::kMaxAttribs][8];
    float raster_pos[4], raster_color[4], raster_color2[4], raster_tex[kMaxTexCoords][4], raster_dist, raster_index;
    bool raster_valid, edge_flag;
    // GL_VIEWPORT_BIT
    ViewportState vp;
    // GL_SCISSOR_BIT
    uint32_t sc_x, sc_y, sc_w, sc_h;
    float vp_gl_y;
    int32_t sc_gl[4];
    GlViewRect more_vp[kMaxViewports - 1];
    int32_t more_sc[kMaxViewports - 1][4];
    uint32_t more_sc_en; // also GL_ENABLE_BIT
    // GL_COLOR_BUFFER_BIT
    GlBlendState blending; // GL_ENABLE_BIT takes the enables
    GLenum alpha_func, draw_bufs[kMaxDrawBuffers], logic_op;
    GLenum clamp_color[3]; // the vertex mode belongs to GL_LIGHTING_BIT
    float alpha_ref, blend_color[4], clear_color[4], clear_index;
    uint32_t clear_int[4];
    uint32_t index_mask;
    float clear_accum[4]; // GL_ACCUM_BUFFER_BIT
    // GL_DEPTH_BUFFER_BIT
    bool depth_write;
    GLenum depth_func;
    float clear_depth;
    // GL_STENCIL_BUFFER_BIT
    GLenum stencil_func, stencil_sfail, stencil_zfail, stencil_zpass;
    uint8_t stencil_ref, stencil_mask, stencil_writemask, clear_stencil;
    GLenum stencil_back_func, stencil_back_sfail, stencil_back_zfail, stencil_back_zpass;
    uint8_t stencil_back_ref, stencil_back_mask, stencil_back_writemask;
    // GL_POLYGON_BIT
    bool front_ccw;
    CullMode cull_mode;
    GLenum cull_face, poly_mode, poly_mode_front, poly_mode_back;
    float poly_offset_factor, poly_offset_units, poly_offset_clamp;
    // GL_LINE_BIT, GL_POLYGON_STIPPLE_BIT
    float line_width;
    uint16_t line_stipple_pattern, line_stipple_factor;
    uint32_t poly_stipple[32];
    // GL_LIGHTING_BIT
    GLenum provoking, shade_model, color_mat_mode, color_mat_face, color_ctrl;
    GlMaterial mat, mat_back;
    float light_model_amb[4];
    bool light_two_side, light_local_viewer;
    // GL_FOG_BIT
    GLenum fog_mode, fog_coord_src;
    float fog_start, fog_end, fog_density, fog_index, fog_color[4];
    // GL_TEXTURE_BIT: unit state and the parameters of the objects bound to each unit
    uint32_t active_tex_unit;
    uint32_t bound_tex[kMaxTexUnits][kTgtCount];
    uint32_t sampler[kMaxTexUnits];
    GlTexEnv env[kMaxTexUnits];
    GLenum gen_mode[kMaxTexUnits][4];
    float gen_obj[kMaxTexUnits][4][4], gen_eye[kMaxTexUnits][4][4];
    GlTexParams params[kMaxTexUnits][kTgtCount];
};

// Client vertex array state of GlContext (GL_CLIENT_VERTEX_ARRAY_BIT, GL 2.1 table 6.8)
struct GlClientArrays {
    bool        va_pos_en, va_col_en, va_norm_en, va_sec_en, va_fog_en;
    const void* va_pos_ptr;
    const void* va_col_ptr;
    const void* va_norm_ptr;
    const void* va_sec_ptr;
    const void* va_fog_ptr;
    bool        va_edge_en;  // GL_EDGE_FLAG_ARRAY of GLboolean
    const void* va_edge_ptr;
    uint32_t    va_edge_vbo;
    GLsizei     va_edge_stride;
    bool        va_idx_en; // GL_INDEX_ARRAY: stored and queried (no colour index rendering)
    const void* va_idx_ptr;
    uint32_t    va_idx_vbo;
    GLenum      va_idx_type;
    GLsizei     va_idx_stride;
    uint32_t    va_pos_vbo, va_col_vbo, va_norm_vbo, va_sec_vbo, va_fog_vbo;
    GLint       va_pos_sz, va_col_sz, va_sec_sz;
    GLenum      va_pos_type, va_col_type, va_norm_type, va_sec_type, va_fog_type;
    GLsizei     va_pos_stride, va_col_stride, va_norm_stride, va_sec_stride, va_fog_stride;
};

// Generic vertex attribute array
// Vertex buffer binding point (GL_ARB_vertex_attrib_binding)
struct GlVertexBinding {
    uint32_t  buf;
    uintptr_t off; // client address without a buffer
    uint32_t  stride, divisor; // divisor: instances per element, 0 advances per vertex
};

struct GlVertexAttrib {
    bool        enabled, normalized, integer; // integer: glVertexAttribIPointer, read without conversion
    bool        dbl; // glVertexAttribLPointer, for inputs of doubles
    GLint       size;
    GLenum      type;
    GLsizei     stride; // as given to gl*Pointer, with ptr
    const void* ptr;
    uint32_t    rel, binding; // offset in the elements of a binding point
    GlVertexBinding bind;     // the binding point of the same index
};

// Contents of a vertex array object (gl_vao.cc)
struct GlArrayState {
    GlClientArrays  arrays;
    GlTexCoordArray tex[kMaxTexUnits];
    GlVertexAttrib  attribs[gpu::pipe::kMaxAttribs];
    uint32_t        ibo;
};
struct GlVao {
    bool         created, arb; // arb: from ARB_vertex_array_object, takes arrays from buffers only
    GlArrayState state;        // valid while another object is bound
};

// Vertex of a primitive in selection or feedback mode (GL 2.1 sections 5.2, 5.3)
struct FbVert {
    float clip[4], eye[4], col[4], tc[4];
    bool  edge;
};
constexpr uint32_t kMaxNameStack = 64u; // GL_MAX_NAME_STACK_DEPTH

// One evaluator map (GL 2.1 section 5.1); uorder 0 is the initial order-1 map over [0, 1]
struct EvalMap {
    float           u1, u2, v1, v2;
    uint32_t        uorder, vorder;
    DynArray<float> pts; // uorder x vorder control points of k floats, v varying fastest
};

// Groups of GL state whose pipe commands are kept between draws; the setters of a group mark it changed
// kSgBuiltin: uniform state other than matrices; kSgMat*: matrix stacks; kSgArb: ARB env and local parameters and
// program matrices
enum : uint32_t {
    kSgRaster = 1u, kSgFrag = 2u, kSgTex = 4u, kSgFf = 8u, kSgBuiltin = 16u,
    kSgMatMv = 32u, kSgMatProj = 64u, kSgMatTex = 128u, kSgArb = 256u, kSgAll = 511u
};
constexpr uint32_t kSgCount = 9;
// Texture objects feed the samplers, the fixed-function program (completeness, base format) and render targets
constexpr uint32_t kSgTexObj = kSgTex | kSgFf | kSgFrag;

// State the last fixed-function commands were sent for (gl_fixed.cc): per-vertex materials and state_changed sequences
struct GlFixedSent {
    bool     valid;
    uint32_t pvm;
    uint64_t mv, proj, tex, ff, values;
};

struct GlContext : GlClientArrays, GlPointState, GlBlendState, GlPixelMode {
    bool      imm_pending; // Begin/End primitives wait for more to join (glsl_imm_flush)
    bool      ready;
    uint8_t   image_caps; // of raw_images_ok() and classes_ok(), 0 before the first use
    uint64_t  sg_seq, sg_gen[kSgCount]; // state_changed: sequence of the last change of each group
    abi::IoRing ring;
    int32_t   drm_fd, shm_id;
    char*     shm_buf;
    size_t    shm_bytes;
    int32_t   other_id;  // alternate command window, owned by gpu-srv while cs_pending
    char*     other_buf;
    size_t    other_bytes;
    bool      cs_pending;
    uint32_t  render_spare; // safe to render into before the mailbox reply
    uint32_t  pending_front; // predecessor of the outstanding present
    int32_t   up_id;    // upload SHM of bulk submissions (0 = none yet), grown up to abi::kDrmShmBulkBytes
    char*     up_buf;
    size_t    up_bytes;
    char      driver[16];
    uint32_t  width, height, caps;  // colour and depth BOs: screen pitch, at least the window's height
    uint32_t  win_w, win_h;         // window (default framebuffer), at the bottom left of the BOs
    uint32_t  bo[2];
    uint32_t  z_bo, cur_buf;
    bool      deferred_mailbox;      // request extra frames on the first unsynchronized swap
    uint32_t  mailbox_bo;           // second spare for a display latch plus one waiting frame
    bool padded_swap;
    uint32_t  spare_bo;             // previous front, reserved while a buffered swap completes
    bool      double_buf;
    bool      covers;               // the window is at least as large as the screen: presents may flip
    bool      front_present;        // the front buffer is a private BO: glFlush presents it
    bool      front_drawn;          // the front buffer may have changed since it was presented
    int32_t   wm_fd;                // /wm/session fd when composited by wm-srv (-1 = direct scanout)
    int32_t   wm_shm_id;            // 4KB SHM page for reading /wm/session events
    uint8_t*  wm_shm_buf;           // mapped VA of wm_shm_id
    uint32_t  wm_win_id;            // compositor window ID
    bool      wm_active;            // true when presenting through wm-srv
    abi::WmEvent wm_ev_buf[16];     // buffered WM events so glSwapBuffers can handle kResize without dropping SDL events
    uint8_t   wm_ev_head, wm_ev_tail;

    // Error & queries
    GLenum    last_error;

    // Pipeline state
    ViewportState vp;
    GLenum    clamp_color[3]; // GL_CLAMP_VERTEX_COLOR, _FRAGMENT_COLOR, _READ_COLOR
    float     clear_color[4], clear_depth;
    uint32_t  clear_int[4]; // glClearColorI*EXT, for integer buffers
    bool      depth_test, depth_write, cull_en;
    bool      scissor_en, alpha_test;
    bool      color_sum_en;
    bool      lighting_en, color_mat_en, normalize_en, rescale_norm_en, fog_en, stencil_test;
    bool      poly_offset_fill, poly_offset_line, poly_offset_point;
    bool      multisample_en, sample_cov_en, sample_cov_inv, z_is_24s8;
    uint64_t  misc_caps; // enables without an implementation of their own, bit per kMiscCaps entry
    bool      front_ccw, color_mask_all;
    bool      clip_upper, clip_zero; // glClipControl
    GLenum    depth_func, alpha_func, provoking, shade_model, poly_mode, poly_mode_front, poly_mode_back;
    GLenum    color_ctrl, color_mat_mode;
    GLenum    draw_bufs[kMaxDrawBuffers], read_buffer; // window draw buffers
    GLenum    stencil_func, stencil_sfail, stencil_zfail, stencil_zpass;
    uint8_t   stencil_ref, stencil_mask, stencil_writemask, clear_stencil;
    GLenum    stencil_back_func, stencil_back_sfail, stencil_back_zfail, stencil_back_zpass; // GL 2.0 back-face state
    uint8_t   stencil_back_ref, stencil_back_mask, stencil_back_writemask;
    GLenum    fog_coord_src;
    float     alpha_ref, line_width, sample_cov_val, min_sample_shading;
    uint32_t  sample_mask; // GL_SAMPLE_MASK_VALUE
    float     poly_offset_factor, poly_offset_units, poly_offset_clamp;
    float     blend_color[4];
    GLenum    logic_op; // glLogicOp
    uint16_t  line_stipple_pattern, line_stipple_factor;
    uint32_t  poly_stipple[32]; // rows bottom-up, pixel x at bit 31 - x (kPipeSetStipple layout)
    float     cur_sec_r, cur_sec_g, cur_sec_b;
    float     cur_fog_coord;
    bool      edge_flag; // glEdgeFlag
    float     cur_index;
    // Current raster position in window coordinates with its colour, texture coordinates and eye distance
    float     raster_pos[4], raster_color[4], raster_color2[4], raster_tex[kMaxTexCoords][4], raster_dist, raster_index;
    bool      raster_valid;
    uint32_t  index_mask;
    float     clear_index, clear_accum[4];
    GLenum    hints[kHints]; // GL_DONT_CARE (0x1100) when zero
    bool      unpack_lsb, unpack_swap, pack_lsb, pack_swap;
    DynArray<float> pixel_maps[kPixelMaps]; // GL_PIXEL_MAP_I_TO_I.. A_TO_A; empty is the initial one-entry 0 map
    EvalMap   eval1[kEvalMaps], eval2[kEvalMaps];
    uint32_t  grid1_n, grid2_n[2]; // glMapGrid segments
    float     grid1_u[2], grid2_u[2], grid2_v[2];
    DynArray<GlCompImage> comp_images;      // of all textures
    DynArray<float> accum;                  // window accumulation buffer, RGBA floats bottom-up, allocated on use
    GLsizei   va_count[5]; // EXT_vertex_array counts: vertex, normal, colour, index, edge flag
    // Selection and feedback: render mode, client buffers, name stack and the vertices of the open primitive
    GLenum    render_mode; // 0 is GL_RENDER
    GLuint*   sel_buf;
    GLfloat*  fb_buf;
    uint32_t  sel_size, sel_count, sel_hits, fb_size, fb_count;
    GLenum    fb_type;
    bool      sel_hit;
    float     sel_zmin, sel_zmax;
    DynArray<GLuint> names;
    DynArray<FbVert> fb_verts;
    uint32_t  unpack_align, unpack_row_len, unpack_skip_px, unpack_skip_rows, unpack_img_height, unpack_skip_imgs;
    uint32_t  pack_align, pack_row_len, pack_skip_px, pack_skip_rows, pack_img_height, pack_skip_imgs;
    uint32_t  unpack_block[4], pack_block[4]; // GL_UNPACK_COMPRESSED_BLOCK_WIDTH, _HEIGHT, _DEPTH, _SIZE
    uint8_t   clip_plane_mask;
    float     clip_planes[kMaxClipPlanes][4]; // eye space
    DynArray<GlQuery>     queries;
    uint32_t  active_query[abi::kPipeQueryTypes]; // per target: GL_SAMPLES_PASSED, GL_TIME_ELAPSED_EXT
    GlXfb     xfb;
    GlUbo             ubo;
    GlStorage         storage;
    uint32_t  cond_query;   // query of the conditional rendering in progress
    bool      cond_discard; // its result discards rendering commands
    bool      win_rgb; // window colour buffers without alpha bits: alpha reads as 1 and is not written
    abi::Fmt2d win_fmt; // of the window colour buffers, kNative: 32 bits
    uint32_t  sc_x, sc_y, sc_w, sc_h;
    CullMode  cull_mode;
    uint32_t  active_tex_unit, client_tex_unit;
    GLint     lock_first, lock_count; // EXT_compiled_vertex_array, zero count when unlocked
    uint32_t  bound_vbo, bound_ibo, active_prog, bound_fbo, read_fbo, bound_rbo;
    uint32_t  bound_pack_buf, bound_unpack_buf; // GL_PIXEL_PACK_BUFFER, GL_PIXEL_UNPACK_BUFFER
    size_t    pack_at, pack_bytes;              // what the current pack operation may write of its buffer
    uint32_t  bound_copy_read, bound_copy_write; // ARB_copy_buffer
    uint32_t  bound_tex_buf;
    uint32_t  bound_indirect; // ARB_draw_indirect
    uint32_t  bound_query_buf; // ARB_query_buffer_object
    uint32_t  bound_param_buf; // ARB_indirect_parameters
    uint32_t  restart_index; // GL_PRIMITIVE_RESTART
    GLuint    base_instance; // first element of per-instance arrays in the draw in progress (ARB_base_instance)
    GLint     base_vertex;   // added to the indices of the draw in progress (ARB_draw_elements_base_vertex)
    uint32_t  patch_vertices;  // GL_PATCH_VERTICES
    float     patch_levels[6]; // GL_PATCH_DEFAULT_OUTER_LEVEL, _INNER_LEVEL
    uint32_t  draw_param[3]; // DrawParam of it, as vertex shaders read them (ARB_shader_draw_parameters)
    DynArray<GlPipeline> pipelines;
    DynArray<GlXfbObject> xfb_objects;
    GlXfbObject          xfb_default; // object 0 while another one is bound
    DynArray<GlXfbCount> xfb_counts;
    uint32_t          bound_pipeline;
    DynArray<GlSync> syncs;  // fences, the GLsync of entry i is i + 1
    bool      core;          // core profile: fixed function and the other removed features do not exist
    bool      no_error;      // created with GL_CONTEXT_FLAG_NO_ERROR_BIT
    bool      fwd_compat;    // created with the forward-compatible flag
    uint32_t  device_version, version; // of OpenGL, 33 for 3.3: what the device can do from 3.0 on, and what the context is
    char      gl_string[16], glsl_string[8];
    bool      debug_ctx, debug_output; // created as debug context, GL_DEBUG_OUTPUT
    struct DebugState* debug; // gl_debug.cc, with the first use
    bool      robust, lose_on_reset, lost; // GL_KHR_robustness, see glContextRobustness
    uint32_t  losses[3];     // DrmResetStatus guilty, innocent, unknown that the application knows
    uint64_t  pack_limit;    // bytes the client memory of a pack operation has plus 1, 0 without a limit
    DynArray<GlFbo>       fbos;
    DynArray<GlRbo>       rbos;
    DynArray<GlTexRt>     tex_rts;
    GlFbView  dfb, rfb;          // bound draw and read FBOs (unused for the window)
    float     vp_gl_y;           // viewport and scissor in GL window coordinates (origin bottom-left)
    uint32_t  coord_w, coord_h;  // draw framebuffer size the viewport and scissor were derived for
    bool      coord_up;          // draw_up() then
    int32_t   sc_gl[4];
    GlViewRect more_vp[kMaxViewports - 1]; // viewports from 1 on, for programs with gl_ViewportIndex (gl_viewport.cc)
    int32_t   more_sc[kMaxViewports - 1][4];
    uint32_t  more_sc_en; // bit i: scissor test of viewport i
    GlTexUnit tex_units[kMaxTexUnits];
    GlTexture def_tex[kTgtCount]; // texture objects named 0 (GL 2.1 section 3.8.12), bound as kDefTex + target
    GlProxy   proxy[kTgtCount];
    DynArray<SavedAttrib> attrib_stack;
    DynArray<SavedClientAttrib> client_attrib_stack;
    DynArray<char> extensions;    // GL_EXTENSIONS, built on first use
    DynArray<GlVao*> vaos;        // by name - 1
    GlArrayState*    vao_default; // arrays of object 0 while another one is bound
    uint32_t         bound_vao, deleted_bufs;
    uint32_t         persistent_maps; // buffers with a persistent mapping

    // Lighting, material & fog
    GlLight    lights[kMaxGlLights];
    GlMaterial mat, mat_back;   // front and back material
    GlMaterial mat_begin[2];    // materials at glBegin: glMaterial between Begin and End applies after the primitive
    GLenum     color_mat_face;  // faces whose color_mat_mode members track the current colour
    float      light_model_amb[4];
    bool       light_two_side, light_local_viewer;
    GLenum     fog_mode;
    float      fog_start, fog_end, fog_density, fog_index;
    float      fog_color[4];

    // Matrix stacks
    GLenum    mat_mode;
    Mat4      mv_stack[kMatrixStackDepth];
    Mat4      prog_stack[kMaxProgramMatrices][kProgMatrixStackDepth];
    size_t    prog_top[kMaxProgramMatrices];
    Mat4      proj_stack[kMatrixStackDepth];
    size_t    mv_top, proj_top;
    Mat4      mvp_cached;
    bool      mvp_dirty;

    // Textures, VBOs, GLSL
    DynArray<GlTexture> textures;
    DynArray<GlSampler> samplers;
    uint32_t  tex_serial;
    NameSet             buf_names;
    NameTable<GlBuffer> buffers; // exist once bound
    GlslState* glsl;      // pipe state and GLSL objects, nullptr without kDrmCapPipe
    ArbState* arb;        // ARB vertex and fragment programs, with glsl
    abi::PipeCaps pipe_caps;
    uint32_t      ff_units; // fixed_units()
    GlFixedSent   fixed_sent;

    // Generic vertex attributes (GL 2.0)
    using GlAttrib = GlVertexAttrib;
    GlAttrib  attribs[gpu::pipe::kMaxAttribs];
    uint32_t  attr_cur[gpu::pipe::kMaxAttribs][8]; // bits of the float, integer or double values
    GLenum    cull_face;      // GL_FRONT, GL_BACK, GL_FRONT_AND_BACK
    bool      prog_point_size; // GL_VERTEX_PROGRAM_POINT_SIZE

    // Command stream builder
    uint8_t   cs[kGlCsBytes];
    size_t    cs_pos;
    uint32_t  submissions;
    uint32_t  swaps; // frame boundary for sizing streamed buffer pools
    bool      gpu_idle; // the GPU completed all submissions

    // Immediate-mode state
    bool      in_begin;
    GLenum    begin_mode;
    float     cur_r, cur_g, cur_b, cur_a;
    float     cur_nx, cur_ny, cur_nz;

    // Display list recording state
    uint32_t  rec_list_id;
    bool      rec_exec, rec_failed;
    uint32_t  list_base, list_depth;
    DisplayList recording;
};

// Keep large pools in .bss so user ELF binaries stay compact.
extern uint8_t g_gl_storage[];
inline GlContext& ctx() { return *reinterpret_cast<GlContext*>(g_gl_storage); }

// Cards without shaders take the fixed-function state itself (gl_fixed.cc)
// User clip planes (clip distances) of the device, at most kMaxClipPlanes
inline uint32_t clip_planes(const abi::PipeCaps& c) {
    return c.max_clip_distances && c.max_clip_distances < kMaxClipPlanes ? c.max_clip_distances : kMaxClipPlanes;
}
inline GLint stencil_bits(const GlContext& g) { return g.pipe_caps.stencil_bits ? static_cast<GLint>(g.pipe_caps.stencil_bits) : 8; }
inline bool hw_fixed(const GlContext& g) { return g.glsl && g.pipe_caps.level == static_cast<uint32_t>(abi::PipeLevel::kFixed); }
inline bool has_glsl(const GlContext& g) { return g.glsl && !hw_fixed(g); }
// No GPU draws here: the software pipe does
inline bool sw_display(uint32_t caps) { return (caps & (abi::kDrmCapPipe | abi::kDrmCapPipeHw | abi::kDrmCap3dAccel)) == abi::kDrmCapPipe; }

inline void state_changed(uint32_t groups) {
    GlContext& g = ctx();
    const uint64_t v = ++g.sg_seq;
    for (uint32_t i = 0; i < kSgCount; ++i)
        if (groups >> i & 1u) g.sg_gen[i] = v;
}

// Internal names of the default texture objects; queries report them as 0
constexpr uint32_t kDefTex = 0xfffffff0u;
inline uint32_t tex_user_name(uint32_t id) { return id >= kDefTex ? 0u : id; }
inline GlTexture* find_tex(GlContext& g, uint32_t id) {
    if (id >= kDefTex) return id - kDefTex < kTgtCount && g.def_tex[id - kDefTex].allocated ? &g.def_tex[id - kDefTex] : nullptr;
    return (id > 0u && id <= g.textures.count) ? &g.textures[id - 1u] : nullptr;
}
inline const GlTexture* find_tex(const GlContext& g, uint32_t id) {
    return find_tex(const_cast<GlContext&>(g), id);
}
inline uint32_t tex_name(const GlContext& g, const GlTexture& t) {
    const auto d = &t - g.def_tex;
    return d >= 0 && d < kTgtCount ? kDefTex + static_cast<uint32_t>(d) : static_cast<uint32_t>(&t - &g.textures[0]) + 1u;
}
inline void init_tex(GlTexture& t) {
    t = GlTexture{};
    t.allocated = true;
    t.serial = ++ctx().tex_serial;
    init_sampling(t);
    t.depth_mode = ctx().core ? GL_RED : GL_LUMINANCE, t.ds_mode = GL_DEPTH_COMPONENT, t.base_fmt = GL_RGBA;
    for (uint32_t i = 0; i < 4; ++i) t.swizzle[i] = GL_RED + i;
    t.priority = 1.0f;
    t.max_level = 1000;
    t.fixed_samples = true;
}
// Array textures keep their layers in the depth, 1D arrays with a height of 1
inline bool tex_layered(const GlTexture& t) {
    return t.target == GL_TEXTURE_1D_ARRAY || t.target == GL_TEXTURE_2D_ARRAY || t.target == GL_TEXTURE_2D_MULTISAMPLE_ARRAY ||
           t.target == GL_TEXTURE_CUBE_MAP_ARRAY;
}
// Slices of a level of 3D depth or of as many layers
inline uint32_t tex_slices(const GlTexture& t, uint32_t depth, uint32_t level) {
    return tex_layered(t) ? depth : t.target == GL_TEXTURE_3D && depth >> level ? depth >> level : 1u;
}
// Images follow each other at the image height of the pixel store state
inline bool tex_stacked(const GlTexture& t) {
    return t.target == GL_TEXTURE_3D || t.target == GL_TEXTURE_2D_ARRAY || t.target == GL_TEXTURE_CUBE_MAP_ARRAY;
}
// Levels defined on one image: a face of a cube map, else the texture
inline uint32_t tex_levels(const GlTexture& t, uint32_t face) {
    return t.target != GL_TEXTURE_CUBE_MAP ? t.pipe_defined : face < kCubeFaces ? t.face_defined[face] : 0u;
}
// A cube map level counts as defined once all six faces have it, all with one internal format
// (cube completeness, GL 2.1 section 3.8.10)
inline void cube_update(GlTexture& t) {
    uint32_t m = ~0u;
    for (uint32_t f = 0; f < kCubeFaces; ++f) m &= t.face_ifmt[f] == t.face_ifmt[0] ? t.face_defined[f] : 0u;
    t.pipe_defined = m;
}
inline void tex_mark_defined(GlTexture& t, uint32_t face, uint32_t level) {
    if (t.target != GL_TEXTURE_CUBE_MAP) return void(t.pipe_defined |= 1u << level);
    if (face < kCubeFaces) t.face_defined[face] |= 1u << level;
    cube_update(t);
}
// First binding fixes the target; rectangle textures start clamped and unfiltered by mipmaps (ARB_texture_rectangle)
inline void tex_set_target(GlTexture& t, GLenum target) {
    t.target = target;
    const bool ms = target == GL_TEXTURE_2D_MULTISAMPLE || target == GL_TEXTURE_2D_MULTISAMPLE_ARRAY;
    if (target != GL_TEXTURE_RECTANGLE && !ms) return;
    t.wrap_s = t.wrap_t = t.wrap_r = GL_CLAMP_TO_EDGE, t.min_filter = ms ? GL_NEAREST : GL_LINEAR;
    if (ms) t.mag_filter = GL_NEAREST;
}
inline GlTexture* ensure_tex(GlContext& g, uint32_t id) {
    if (id == 0u) return nullptr;
    if (id >= kDefTex) {
        if (id - kDefTex >= kTgtCount) return nullptr;
        GlTexture& t = g.def_tex[id - kDefTex];
        if (!t.allocated) {
            init_tex(t);
            tex_set_target(t, tgt_enum(id - kDefTex));
        }
        return &t;
    }
    if (id > g.textures.count && !g.textures.resize(id)) return nullptr;
    GlTexture& t = g.textures[id - 1u];
    if (!t.allocated) init_tex(t);
    return &t;
}
inline GlBuffer* find_buf(GlContext& g, uint32_t id) {
    return g.buffers.find(id);
}
inline const GlBuffer* find_buf(const GlContext& g, uint32_t id) {
    return g.buffers.find(id);
}
inline GlBuffer* ensure_buf(GlContext& g, uint32_t id) {
    GlBuffer* b = g.buffers.ensure(id);
    if (!b || !g.buf_names.add(id)) return nullptr;
    b->allocated = true;
    return b;
}
// The bound framebuffer is a window smaller than its buffers
inline bool window_in_part(const GlContext& g) {
    return !g.bound_fbo && g.win_w && (g.win_w < g.width || g.win_h < g.height);
}
// Names not from glGenBuffers are errors in the core profile
inline bool buf_name_ok(const GlContext& g, uint32_t id) {
    const GlBuffer* b = find_buf(g, id);
    return !g.core || !id || (g.buf_names.has(id) && !(b && b->deleted));
}
bool xfb_ok();
bool gs5_ok(); // GL_ARB_gpu_shader5
bool fp64_ok(), attrib64_ok(); // GL_ARB_gpu_shader_fp64, GL_ARB_vertex_attrib_64bit
inline GLuint vertex_streams() { return gs5_ok() ? kMaxStreams : 1u; }
// Enum passed as a float parameter; 0 for values that are none
inline GLenum float_enum(GLfloat v) { return v >= 0.0f && v < 65536.0f ? static_cast<GLenum>(v) : 0u; }
void array_element(GLint i); // glArrayElement without GL_PRIMITIVE_RESTART
inline bool restart_ok() { return has_glsl(ctx()); } // GL_PRIMITIVE_RESTART
bool es3_ok();   // GL_ARB_ES3_compatibility
bool es31_ok();  // GL_ARB_ES3_1_compatibility
bool spirv_ok(); // GL_ARB_gl_spirv
const char* spirv_extension_name(uint32_t i); // nullptr after the last
bool stats_ok(); // GL_ARB_pipeline_statistics_query
// Buffer textures (gl_texbuf.cc)
constexpr GLintptr kTexBufferAlign = 16;
struct TexBufferView {
    abi::PipeFmt fmt;
    uint32_t swizzle, offset, elements;
};
bool tex_buffer_ok();
inline bool enhanced_ok() { return xfb_ok() && tex_buffer_ok(); } // GL_ARB_enhanced_layouts: GLSL 1.40
bool tex_buffer_rgb_ok(); // GL_ARB_texture_buffer_object_rgb32
abi::PipeFmt tex_buffer_fmt(GLenum ifmt); // kNone for formats buffer textures do not have
bool tex_buffer_view(const GlTexture& t, TexBufferView& v);
bool tex_buffer_level(const GlTexture& t, GLenum pname, GLint* v); // glGetTexLevelParameter
void tex_buffer_deleted(uint32_t id);
bool buffer_in_texture(uint32_t id);
// GL_INVALID_OPERATION for primitives that the geometry shader or the active recording does not take
bool xfb_mode_ok(GLenum mode);
size_t xfb_room(const GlXfbBinding& b); // bytes of the buffer range
// Around a draw with a geometry shader: gpu-srv counts its primitives for the active queries and feedback objects
void prim_queries(bool on);
bool xfb_query_result(uint32_t id, bool wait, uint64_t& v); // adds the counts of query id, false while one is pending
void xfb_query_drop(uint32_t id);
inline void xfb_count_close() { // the next draw with a geometry shader starts others
    for (auto& k : ctx().xfb.count)
        for (uint32_t& c : k) c = 0u;
}
inline bool overflow_target(GLenum target) { return target == GL_TRANSFORM_FEEDBACK_OVERFLOW || target == GL_TRANSFORM_FEEDBACK_STREAM_OVERFLOW; }
GlXfbObject* xfb_object(GLuint name); // object of a name, 0 for the default one; nullptr with an error for others
uint64_t xfb_verts(const GlXfbObject& o, uint32_t name, uint32_t stream); // vertices recorded, waits for those of geometry shaders
bool xfb_uses_buffer(uint32_t id);     // by an object other than the bound one
bool xfb_uses_program(GLuint prog);    // by an active object
void xfb_release();
// gl_viewport.cc
bool viewports_ok(); // GL_ARB_viewport_array
bool cull_distance_ok(); // GL_ARB_cull_distance
bool no_attach_ok();     // GL_ARB_framebuffer_no_attachments
bool stencil_tex_ok(); // GL_ARB_stencil_texturing, GL_ARB_texture_stencil8
uint32_t max_viewports();
float window_y(const GlContext& g, float ndc); // window coordinates of the first viewport
float window_z(const GlContext& g, float ndc);
bool vertex_layer_ok(); // gl_Layer and gl_ViewportIndex in vertex shaders
GlViewRect view_rect(const GlContext& g, uint32_t i);
const int32_t* view_scissor(const GlContext& g, uint32_t i);
bool view_scissor_on(const GlContext& g, uint32_t i);
void views_init(GlContext& g); // like viewport 0
void viewport_set(uint32_t first, uint32_t end, float x, float y, float w, float h);
void depth_range_set(uint32_t first, uint32_t end, double n, double f);
void scissor_set(uint32_t first, uint32_t end, const int32_t box[4]);
void scissor_enable(uint32_t first, uint32_t end, bool on);
int view_state(GLenum pname, float v[2]);
int view_indexed(GLenum target, GLuint index, double v[4]);
void scissor_storage(const int32_t gl[4], uint32_t out[4]); // in rows of the draw framebuffer, x, y, w, h (gl_fbo.cc)
bool gs_ok();     // geometry shaders, adjacency primitives and layered framebuffers
bool gs_active(); // the program in use has a geometry shader
bool tess_active(); // it has tessellation shaders
inline bool prims_unknown() { return gs_active() || tess_active(); } // only the device knows how many primitives a draw makes
// gl_tess.cc
bool tess_ok(); // GL_ARB_tessellation_shader
// GL_ARB_shader_subroutine (gl_subroutine.cc); stages by GlslState binding stage, kGlStages is compute
bool subroutine_ok();
uint32_t subroutine_stage(GLenum interface, bool& uniform); // stage of a program interface, kNoSlot for others
bool glsl_in_use();                                         // glUseProgram, rather than a pipeline object
void subroutines_reset(uint32_t stages);                    // the stages (bits) got another program: default functions
const gpu::shader::glsl::Program* glsl_stage_program(uint32_t stage); // in use for a stage, or null
void glsl_stage_store(uint32_t stage, uint32_t uniform, uint32_t element, uint32_t v); // subroutine uniform of that program
uint32_t glsl_stage_load(uint32_t stage, uint32_t uniform, uint32_t element);
void tess_limits(gpu::shader::glsl::Options& o);
bool tess_get_integer(GLenum pname, const gpu::shader::glsl::Options& o, GLint& v);
bool tess_program_iv(const gpu::shader::glsl::Program& p, bool linked, GLenum pname, GLint* params);
constexpr GLenum kNoDrawClass = 0xffffffffu;
GLenum glsl_draw_class(GLenum mode);
void xfb_buffer_deleted(uint32_t id);
bool xfb_indexed(GLenum target, GLuint index, GLint64& v);
uint64_t xfb_count(GLenum target, uint32_t stream); // primitives counted so far for a primitive query target
uint32_t* query_slot(GLenum target, uint32_t stream = 0); // active query of a target, nullptr for unknown ones
uint32_t glsl_capture_buffers();
uint32_t glsl_capture_stream(uint32_t buffer); // vertex stream of a buffer
void glsl_programs_used(GLuint (&prog)[kGlStages]); // names in use: the program, or those of the pipeline's stages // bit per buffer the program in use records to, 0 without captured varyings
bool bind_range(GLuint first, GLsizei count, GLuint limit); // of the bind commands for several objects, gl_bind.cc
void glsl_buffer_sync(uint32_t id); // makes the CPU copy of a buffer current after the GPU wrote to it

bool ubo_ok();
size_t ubo_range(const GlUboBinding& b);
void ubo_buffer_deleted(uint32_t id);
bool ubo_is_bound(uint32_t id);
bool ubo_indexed(GLenum target, GLuint index, GLint64& v); // as xfb_indexed
bool ubo_get_integer(GLenum pname, const gpu::shader::glsl::Options& o, GLint& v);
void ubo_bind(GLenum target, GLuint index, GLuint buffer, GLintptr offset, GLsizeiptr size); // of buf_slots()
bool ubo_program_iv(const gpu::shader::glsl::Program& p, GLenum pname, GLint* v);
// gl_storage.cc
bool ssbo_ok();     // GL_ARB_shader_storage_buffer_object
bool counters_ok(); // GL_ARB_shader_atomic_counters
bool images_ok();   // GL_ARB_shader_image_load_store
bool compute_ok();  // GL_ARB_compute_shader
void storage_limits(gpu::shader::glsl::Options& o); // from the pipe's capabilities
// Indexed binding points of a buffer target: uniform, shader storage and atomic counter buffers
struct BufSlots {
    GlUboBinding* bind;
    uint32_t      n, align;
};
bool buf_slots(GLenum target, BufSlots& s);
void storage_buffer_deleted(uint32_t id);
void storage_texture_deleted(uint32_t id);
bool storage_indexed(GLenum target, GLuint index, GLint64& v); // as xfb_indexed
bool storage_get_integer(GLenum pname, const gpu::shader::glsl::Options& o, GLint& v);
bool storage_program_iv(const gpu::shader::glsl::Program& p, GLenum pname, GLint* v);
uint32_t storage_block_members(const gpu::shader::glsl::Program& p, uint32_t block, GLint* out); // as ubo_block_members
uint32_t counter_buffer_members(const gpu::shader::glsl::Program& p, uint32_t buffer, GLint* out);
abi::PipeFmt image_unit_fmt(GLenum format); // texel format of an image unit's accesses
// Image a unit refers to for a variable of IR target ir; kNone handle when its accesses are undefined
struct ImageView {
    GlTexture* tex;
    uint32_t   handle, level, first, layers, size[4]; // size: as imageSize() returns it, then the samples
    abi::PipeFmt fmt;
};
bool image_view(const GlImageUnit& u, GLenum type, ImageView& v);
uint32_t* glsl_storage_bind(GLuint prog, uint32_t block); // binding point of a storage block of program prog
void glsl_dispatch(const uint32_t* groups, size_t indirect); // indirect: offset in the buffer bound for it, without groups
bool glsl_tex_to_rgba(GlTexture& t); // converts the stored colours
// Reflection of a program object's last link and the binding point of each of its blocks; nullptr with an error
const gpu::shader::glsl::Program* glsl_program(GLuint name, gpu::Vec<uint32_t>** block_bind, bool* linked = nullptr);
// Indices of the uniforms in a block, returns their number
uint32_t ubo_block_members(const gpu::shader::glsl::Program& p, uint32_t block, GLint* out);
const gpu::shader::glsl::Options& glsl_options(); // with a programmable pipe only
// abi::kFmtCap* the pipe reports for f, or implied (GL's own assumption) when it reports none
uint32_t glsl_fmt_caps(abi::PipeFmt f, uint32_t implied);
// Whether f has all of the caps kFmtCapRender, Blend, Filter and Multisample, implied ones if the pipe reports none
bool fmt_can(abi::PipeFmt f, uint32_t caps);

// Binding point of a buffer target, nullptr for an unknown target
inline uint32_t* buf_binding(GlContext& g, GLenum target) {
    switch (target) {
    case GL_ARRAY_BUFFER:         return &g.bound_vbo;
    case GL_ELEMENT_ARRAY_BUFFER: return &g.bound_ibo;
    case GL_PIXEL_PACK_BUFFER:    return &g.bound_pack_buf;
    case GL_PIXEL_UNPACK_BUFFER:  return &g.bound_unpack_buf;
    case GL_COPY_READ_BUFFER:     return &g.bound_copy_read;
    case GL_COPY_WRITE_BUFFER:    return &g.bound_copy_write;
    case GL_TRANSFORM_FEEDBACK_BUFFER: return xfb_ok() ? &g.xfb.bound : nullptr;
    case GL_UNIFORM_BUFFER:       return ubo_ok() ? &g.ubo.bound : nullptr;
    case GL_SHADER_STORAGE_BUFFER: return ssbo_ok() ? &g.storage.ssbo_bound : nullptr;
    case GL_ATOMIC_COUNTER_BUFFER: return counters_ok() ? &g.storage.counter_bound : nullptr;
    case GL_DISPATCH_INDIRECT_BUFFER: return compute_ok() ? &g.storage.dispatch_bound : nullptr;
    case GL_DRAW_INDIRECT_BUFFER: return has_glsl(g) ? &g.bound_indirect : nullptr;
    case GL_QUERY_BUFFER:         return has_glsl(g) ? &g.bound_query_buf : nullptr;
    case GL_PARAMETER_BUFFER:     return has_glsl(g) ? &g.bound_param_buf : nullptr;
    case GL_TEXTURE_BUFFER:       return tex_buffer_ok() ? &g.bound_tex_buf : nullptr;
    default:                      return nullptr;
    }
}
inline GlRbo* find_rbo(GlContext& g, uint32_t id) { return id && id <= g.rbos.count ? &g.rbos[id - 1u] : nullptr; }
inline GlFbo* find_fbo(GlContext& g, uint32_t id) {
    return (id > 0u && id <= g.fbos.count) ? &g.fbos[id - 1u] : nullptr;
}
inline const GlFbo* find_fbo(const GlContext& g, uint32_t id) {
    return (id > 0u && id <= g.fbos.count) ? &g.fbos[id - 1u] : nullptr;
}
inline GlQuery* find_query(GlContext& g, uint32_t id) {
    return (id > 0u && id <= g.queries.count) ? &g.queries[id - 1u] : nullptr;
}
// GL_QUERY_COUNTER_BITS of GL_SAMPLES_PASSED: 0 when the pipe does not count samples
inline uint32_t query_counter_bits() {
    const GlContext& g = ctx();
    const uint32_t b = g.glsl ? g.pipe_caps.samples_bits : 0u;
    return b < 32u ? b : 32u; // results are read as 32-bit values
}
// GL_QUERY_COUNTER_BITS of GL_TIME_ELAPSED_EXT: 0 without EXT_timer_query
inline uint32_t query_timer_bits() {
    const GlContext& g = ctx();
    const uint32_t b = g.glsl ? g.pipe_caps.timer_bits : 0u;
    return b < 64u ? b : 64u;
}
constexpr uint32_t kQuerySamples = static_cast<uint32_t>(abi::PipeQueryType::kSamplesPassed);
constexpr uint32_t kQueryTime    = static_cast<uint32_t>(abi::PipeQueryType::kTimeElapsed);
constexpr uint32_t kQueryStamp   = static_cast<uint32_t>(abi::PipeQueryType::kTimestamp);
constexpr uint32_t kNoQueryTarget = abi::kPipeQueryTypes;
uint32_t stat_target(GLenum target); // query type of a pipeline statistic, kNoQueryTarget for those of missing stages, too
// Occlusion queries with a boolean result; the conservative ones are exact, too
inline bool any_samples(GLenum target) { return target == GL_ANY_SAMPLES_PASSED || (target == GL_ANY_SAMPLES_PASSED_CONSERVATIVE && es3_ok()); }
// Query type of a query target; kNoQueryTarget for other enums and GL_TIME_ELAPSED_EXT without EXT_timer_query
inline uint32_t query_target(GLenum target) {
    if (target == GL_SAMPLES_PASSED || (any_samples(target) && query_counter_bits())) return kQuerySamples;
    return target == GL_TIME_ELAPSED_EXT && query_timer_bits() ? kQueryTime : stat_target(target);
}
// GL_QUERY_COUNTER_BITS of a target; primitives are counted by libGL
inline uint32_t query_bits(GLenum target) {
    const uint32_t t = query_target(target);
    if (any_samples(target) || overflow_target(target)) return 1u;
    return t == kQuerySamples ? query_counter_bits() : t == kQueryTime ? query_timer_bits() : t != kNoQueryTarget ? 64u : 32u;
}
// Result of an ended server query; with wait it polls until there is one, kPending only without
enum class QueryPoll : uint8_t { kPending, kReady, kLost };
QueryPoll query_poll(uint32_t id, bool wait, uint64_t& v);
void sleep_ms(uint32_t ms); // gl_drm.cc
uint64_t now_us();          // 0 without a clock
// Pauses between polls of the server: yields for up to 20 ms, then sleeps, which lasts a whole scheduler tick
struct PollWait {
    uint64_t start = now_us(), now = start;
    uint32_t polls = 0;
    void pause();
    uint64_t elapsed_us() const { return now - start; }
};
// Query calls with the vertex stream of a primitive query
void query_start(GLenum target, uint32_t stream, GLuint id);
void query_stop(GLenum target, uint32_t stream);
void query_info(GLenum target, uint32_t stream, GLenum pname, GLint* params);
// Queues a pipe query command for query name id (kPipeQueryBegin: the abi::PipeQueryType, flags)
bool query_cmd(abi::GpuCmdOp op, uint32_t id, uint32_t type = kQuerySamples, uint32_t flags = 0u);
// Keeps internal passes out of the active occlusion and statistics queries
void query_pause(bool pause);

void set_err(GLenum e, const char* where = __builtin_FUNCTION());
void debug_error(GLenum e, const char* where);   // message of an error
bool debug_enable(GLenum cap, bool on);          // GL_DEBUG_OUTPUT, GL_DEBUG_OUTPUT_SYNCHRONOUS
bool debug_enabled(GLenum cap);
bool debug_state(GLenum pname, GLint& v);
bool debug_pointer(GLenum pname, GLvoid** p);
void debug_release();
void label_drop(GLenum kind, GLuint name);       // the object of this name ends
bool robust_init();                              // reset counts of a new context
inline bool pack_fits(uint64_t bytes) { return !ctx().pack_limit || bytes < ctx().pack_limit; }
int state_count(GLenum pname); // values of a glGet state, gl_ctx.cc
// Errors of the calls in this scope only; an earlier error stays the one that glGetError returns
struct ErrScope {
    const GLenum prev;
    ErrScope() : prev(ctx().last_error) { ctx().last_error = GL_NO_ERROR; }
    ~ErrScope() { if (prev != GL_NO_ERROR) ctx().last_error = prev; }
    bool ok() const { return ctx().last_error == GL_NO_ERROR; }
};
// Pixel map lookups (GL 2.1 section 3.6.5): index maps wrap with mask size - 1, colour maps scale [0, 1]
float pixel_map_index(GLenum map, int64_t index);
float pixel_map_color(GLenum map, float c);
size_t pixel_map_size(GLenum map);
void color_material_apply();
// Compiles a vertex-array draw of count elements into the open list; true when it must not execute now
bool dl_compile_draw(GLenum mode, GLsizei count, const GLint* first, GLenum type, const uint8_t* indices);
void bitmap_exec(uint32_t w, uint32_t h, const float* orig_move, const uint8_t* bits);
// GL_BITMAP data with the unpack pixel store state to one byte (0 / 1) per pixel, rows bottom-up
void unpack_bitmap(uint32_t w, uint32_t h, const uint8_t* src, uint8_t* out);
bool dl_record(const DlOp& op); // true when the call is only compiled into the open list

// Compiled command: replay thunk, captured arguments and an optional copy of client data
struct DlCall {
    void (*run)(const DlCall*);
    size_t data_off, data_bytes;
    const void* data() const { return data_bytes ? reinterpret_cast<const uint8_t*>(this) + data_off : nullptr; }
};
template <class F> struct DlCallOf : DlCall { F fn; };
bool dl_record_call(DlCall* call); // takes ownership; true when the command is only compiled

// Functions the core profile removes
inline bool core_rejects(const char* where = __builtin_FUNCTION()) {
    if (!ctx().core) return false;
    set_err(GL_INVALID_OPERATION, where);
    return true;
}
bool enum_removed(GLenum e);    // e does not exist in this core context (enums from 0x0b00 on)
inline bool cap_removed(GLenum cap) { return enum_removed(cap) || (ctx().core && tex_tgt(cap) != kTgtCount); }
bool ifmt_removed(GLenum ifmt); // the same of texture and renderbuffer formats
bool vao_missing();             // INVALID_OPERATION in core contexts without a vertex array object
inline bool draw_mode_valid(GLenum mode) {
    return mode <= (ctx().core ? GL_TRIANGLE_FAN : GL_POLYGON) ||
           (mode >= GL_LINES_ADJACENCY && mode <= GL_TRIANGLE_STRIP_ADJACENCY && gs_ok()) || (mode == GL_PATCHES && tess_ok());
}

// Commands not allowed between Begin and End (GL 2.1 section 2.6.3) or in a lost context; true when the caller returns
inline bool begin_reject(const char* where = __builtin_FUNCTION()) {
    if (!ctx().in_begin && !ctx().lost) return false;
    set_err(GL_INVALID_OPERATION, where);
    return true;
}
// Queries without a current context return nothing, as in Mesa (the spec leaves them undefined)
inline bool query_reject() { return !ctx().ready || begin_reject(); }

// Shared prologue of display-list commands (GL 2.1 section 5.4): records fn while a list is compiled,
// runs it once unrecorded in GL_COMPILE_AND_EXECUTE, else rejects it between Begin and End.
// fn takes the copy of data_bytes of client data (nullptr without data); true when the caller returns.
template <class F> bool dl_compile_call(const void* data, size_t data_bytes, const F& fn) {
    static_assert(__is_trivially_copyable(F), "captures must be plain values");
    const size_t off = (sizeof(DlCallOf<F>) + 15u) & ~size_t{15u};
    auto* c = static_cast<DlCallOf<F>*>(usr::malloc(off + (data ? data_bytes : 0u)));
    if (c) {
        c->run = [](const DlCall* p) { static_cast<const DlCallOf<F>*>(p)->fn(p->data()); };
        c->data_off = off, c->data_bytes = data ? data_bytes : 0u;
        __builtin_memcpy(static_cast<void*>(&c->fn), &fn, sizeof(F));
        if (c->data_bytes) __builtin_memcpy(reinterpret_cast<uint8_t*>(c) + off, data, data_bytes);
    }
    if (dl_record_call(c)) return true;
    const uint32_t rec = ctx().rec_list_id;
    ctx().rec_list_id = 0u;
    fn(c ? c->data() : data);
    ctx().rec_list_id = rec;
    return true;
}
template <class F> bool gl_compile_data(const void* data, size_t data_bytes, const F& fn, const char* where = __builtin_FUNCTION()) {
    return ctx().rec_list_id ? dl_compile_call(data, data_bytes, fn) : begin_reject(where);
}
// Commands allowed between Begin and End (vertex attributes) only compile
template <class F> bool dl_compile_attr(const F& fn) {
    return ctx().rec_list_id && dl_compile_call(nullptr, 0u, [fn](const void*) { fn(); });
}
template <class F> bool gl_compile(const F& fn, const char* where = __builtin_FUNCTION()) {
    return gl_compile_data(nullptr, 0u, [fn](const void*) { fn(); }, where);
}

// Unpack pixel store state; images compile with the state of compile time (GL 2.1 section 5.4)
struct UnpackState {
    uint32_t align, row_len, skip_px, skip_rows, img_height, skip_imgs;
    bool lsb, swap;
    uint32_t block[4] = {};
    static UnpackState save() {
        const GlContext& g = ctx();
        UnpackState s{g.unpack_align, g.unpack_row_len, g.unpack_skip_px, g.unpack_skip_rows, g.unpack_img_height,
                      g.unpack_skip_imgs, g.unpack_lsb, g.unpack_swap};
        __builtin_memcpy(s.block, g.unpack_block, sizeof(s.block));
        return s;
    }
    void apply() const {
        GlContext& g = ctx();
        g.unpack_align = align, g.unpack_row_len = row_len, g.unpack_skip_px = skip_px, g.unpack_skip_rows = skip_rows;
        g.unpack_img_height = img_height, g.unpack_skip_imgs = skip_imgs, g.unpack_lsb = lsb, g.unpack_swap = swap;
        __builtin_memcpy(g.unpack_block, block, sizeof(block));
    }
};
bool px_buffer_ptr(bool pack, GLenum format, GLenum type, GLsizei w, GLsizei h, GLsizei d, const void*& p);
// Byte range variant for data outside the pixel store state (pixel maps); elem is the offset alignment
bool px_buffer_range(bool pack, uint64_t bytes, uint32_t elem, const void*& p);
void px_buffer_written();
// Source of an unpack command: p becomes the client pointer into the bound pixel unpack buffer, which stays
// unbound while the command runs so nested commands (index conversion, display list replay) read client memory
class UnpackSource {
    uint32_t saved_;
public:
    bool ok;
    UnpackSource(GLenum format, GLenum type, GLsizei w, GLsizei h, GLsizei d, const void*& p, bool active = true) {
        GlContext& g = ctx();
        saved_ = g.bound_unpack_buf;
        ok = !active || px_buffer_ptr(false, format, type, w, h, d, p);
        g.bound_unpack_buf = 0;
    }
    UnpackSource(uint64_t bytes, uint32_t elem, const void*& p) {
        GlContext& g = ctx();
        saved_ = g.bound_unpack_buf;
        ok = px_buffer_range(false, bytes, elem, p);
        g.bound_unpack_buf = 0;
    }
    ~UnpackSource() { ctx().bound_unpack_buf = saved_; }
    UnpackSource(const UnpackSource&) = delete;
    UnpackSource& operator=(const UnpackSource&) = delete;
};
// glPushClientAttrib entry (GL 2.1 section 6.1.14, table 6.8 and the pixel store state of table 6.15)
struct SavedClientAttrib {
    GLbitfield      mask;
    UnpackState     unpack;
    uint32_t        pack_align, pack_row_len, pack_skip_px, pack_skip_rows, pack_img_height, pack_skip_imgs, pack_block[4];
    bool            pack_lsb, pack_swap;
    GlClientArrays  arrays;
    GlTexCoordArray tex[kMaxTexUnits];
    GlContext::GlAttrib attribs[gpu::pipe::kMaxAttribs];
    uint32_t        client_tex_unit, bound_vbo, bound_ibo, bound_vao, restart_index;
    GLint           lock_first, lock_count;
    bool            vao_apple, restart, restart_fixed;
    uint32_t        bound_pack_buf, bound_unpack_buf; // pixel-store attributes (ARB_pixel_buffer_object)
};
constexpr size_t kMaxClientAttribStack = 16; // GL_MAX_CLIENT_ATTRIB_STACK_DEPTH
constexpr float kMaxTexLodBias = 15.0f;       // GL_MAX_TEXTURE_LOD_BIAS: the summed bias is clamped to it

// Colour index image (integer types or GL_BITMAP) to tightly packed RGBA floats; false after an error
bool index_image_rgba(GLsizei w, GLsizei h, GLsizei d, GLenum type, const void* pixels, DynArray<float>& out);
// Runs fn with packed unpack state and pass-through pixel transfer, for images converted beforehand
template <class F> void with_packed_transfer(const F& fn) {
    GlContext& g = ctx();
    const UnpackState st = UnpackState::save();
    float scale[4], bias[4];
    for (int i = 0; i < 4; ++i) scale[i] = g.px_scale[i], bias[i] = g.px_bias[i], g.px_scale[i] = 1.0f, g.px_bias[i] = 0.0f;
    const bool map_c = g.map_color;
    UnpackState{1u, 0u, 0u, 0u, 0u, 0u, false, false}.apply();
    g.map_color = false;
    fn();
    st.apply();
    for (int i = 0; i < 4; ++i) g.px_scale[i] = scale[i], g.px_bias[i] = bias[i];
    g.map_color = map_c;
}
// Texture image of colour index data: converted to RGBA floats, then fn(rgba) uploads it
template <class F> void index_tex_image(GLsizei w, GLsizei h, GLsizei d, GLenum type, const void* pixels, const F& fn) {
    DynArray<float> rgba{};
    if (!index_image_rgba(w, h, d, type, pixels, rgba)) return;
    with_packed_transfer([&] { fn(pixels ? static_cast<const void*>(rgba.data) : nullptr); });
    rgba.release();
}

// Place of compressed blocks in client memory with the pixel store state (GL_ARB_compressed_texture_pixel_storage)
struct BlockStore {
    uint64_t skip, row, image; // bytes to the first block, between rows of blocks and between images
    uint64_t bytes;            // to the end of the last block
};
BlockStore block_store(bool pack, bool sliced, abi::PipeFmt f, uint32_t w, uint32_t h, uint32_t d);
bool block_store_ok(bool pack, bool sliced); // false after an error
uint32_t px_elem_bytes(GLenum type);
// Components of a pixel of a packed integer type in format order; store clamps to their widths. False: not packed
bool px_packed_load(GLenum type, const uint8_t* p, bool swap, int64_t c[4]);
bool px_packed_store(GLenum type, uint8_t* p, bool swap, const int64_t c[4]);
template <class F> bool gl_compile_image(const void* pixels, GLsizei w, GLsizei h, GLsizei d, GLenum format, GLenum type,
                                         const F& fn, const char* where = __builtin_FUNCTION()) {
    if (!ctx().rec_list_id) return begin_reject(where);
    const UnpackState st = UnpackState::save();
    const uint64_t bytes = image_bytes(false, w, h, d, format, type);
    if (bytes > static_cast<size_t>(-1)) return set_err(GL_OUT_OF_MEMORY), true; // too large for a list
    return gl_compile_data(pixels, static_cast<size_t>(bytes), [st, fn](const void* px) {
        const UnpackState prev = UnpackState::save();
        GlContext& g = ctx();
        const uint32_t buf = g.bound_unpack_buf;
        st.apply();
        g.bound_unpack_buf = 0; // the list holds the image
        fn(px);
        prev.apply();
        g.bound_unpack_buf = buf;
    });
}
bool drm_call(const abi::DrmReq& req, abi::DrmResp* resp_out);
int32_t drm_export_bo(uint32_t handle);
bool drm_submit_cs(const uint8_t* cs, size_t cs_bytes);
// Grows the shared window to at least bytes; needs a flushed command stream.
bool shm_reserve(size_t bytes);

// Part of a read rectangle: (x, y) is relative to it, texels are B8G8R8A8 words, valid until the next command.
struct ReadTile {
    uint32_t x, y, w, h;
    const uint32_t* px;
    uint32_t words; // per texel
    const uint32_t* row(uint32_t r) const { return px + size_t{r} * w * words; }
};

// Reads a rectangle of a buffer or texture level in tiles as large as the shared window; refused tiles are left out.
class RectReader {
public:
    RectReader(uint32_t handle, uint32_t level, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t words = 1u);
    bool next(ReadTile& t);

private:
    static constexpr uint32_t kOff = 128u; // texels follow the request in the window
    uint32_t handle_, level_, x_, y_, w_, h_, words_, tile_w_ = 0, tile_h_ = 0, at_x_ = 0, at_y_ = 0;
};

// Bulk submission: command stream space of at least want bytes (avail on return, nullptr without an upload
// SHM) after flushing the queued commands; upload_submit sends its first cs_bytes in one round trip.
uint8_t* upload_cs(size_t want, size_t& avail);
bool upload_submit(size_t cs_bytes);
bool flush_cs(bool wait = false, uint32_t* dropped = nullptr);
void drm_release_cs();
void cs_reserve(size_t bytes);
void cs_push(uint32_t v);
const Mat4& get_mvp();
Mat4 mat_inverse(const Mat4& a);

// Window colour buffer read by a read buffer: GL_FRONT and GL_LEFT name the front left buffer (GL 2.1 4.3.2)
inline uint32_t window_bo(const GlContext& g, GLenum buf) {
    const bool front = buf == GL_FRONT || buf == GL_FRONT_LEFT || buf == GL_LEFT;
    return g.double_buf && front ? g.bo[g.cur_buf ^ 1u] : g.bo[g.cur_buf];
}
// Whether a draw buffer of the window is, or includes, the front buffer
inline bool draws_front(const GlContext& g) {
    for (const GLenum b : g.draw_bufs)
        if (b == GL_FRONT || b == GL_FRONT_LEFT || b == GL_LEFT || b == GL_FRONT_AND_BACK) return true;
    return false;
}
// Window colour targets of the draw buffers (GL 2.1 table 4.4), 0 for GL_NONE; returns the count up to the last
// target. A single GL_FRONT_AND_BACK or GL_LEFT draw buffer writes both buffers, its colour going to both.
inline uint32_t window_draw_bos(const GlContext& g, uint32_t out[kMaxDrawBuffers]) {
    const uint32_t front = g.double_buf ? g.bo[g.cur_buf ^ 1u] : g.bo[g.cur_buf], back = g.bo[g.cur_buf];
    uint32_t n = 0;
    for (uint32_t i = 0; i < kMaxDrawBuffers; ++i) {
        const GLenum buf = g.draw_bufs[i];
        out[i] = buf == GL_NONE ? 0u : buf == GL_FRONT || buf == GL_FRONT_LEFT ? front : back;
        if (out[i]) n = i + 1u;
    }
    const bool both = g.draw_bufs[0] == GL_FRONT_AND_BACK || g.draw_bufs[0] == GL_LEFT;
    if (both && front != back && n <= 1u) out[1] = front, n = 2u;
    return n;
}
// Base format of the window colour buffers
inline GLenum window_base(const GlContext& g) { return g.win_rgb ? GL_RGB : GL_RGBA; }
inline void window_color_bits(const GlContext& g, GLint bits[4]) { // R, G, B, A sizes of the window colour buffers
    const gpu::Fmt2dInfo& f = gpu::fmt2d(g.win_fmt == abi::Fmt2d::kNative ? abi::Fmt2d::kArgb8888 : g.win_fmt);
    bits[0] = f.r.bits, bits[1] = f.g.bits, bits[2] = f.b.bits, bits[3] = g.win_rgb ? 0 : f.a.bits;
}
// Window colour buffers of format f (kNative: 32 bits), the format for a screen's (gl_ctx.cc), and whether they lack alpha
void window_color_req(abi::DrmReq& gc, abi::Fmt2d f);
abi::Fmt2d window_format(GlContext& g, abi::Fmt2d screen, int want_bpp);
inline bool window_rgb(const GlContext& g, bool want_alpha) {
    return (!want_alpha || (g.win_fmt != abi::Fmt2d::kNative && !gpu::fmt2d(g.win_fmt).a.bits)) && g.glsl;
}
// First drawn window buffer, or the draw framebuffer's colour target
inline uint32_t active_color_bo(const GlContext& g) {
    if (g.bound_fbo) return g.dfb.target;
    uint32_t b[kMaxDrawBuffers] = {};
    const uint32_t n = window_draw_bos(g, b);
    for (uint32_t i = 0; i < n; ++i)
        if (b[i]) return b[i];
    return g.bo[g.cur_buf];
}
uint32_t max_dual_source(const GlContext& g); // draw buffers blending takes a second source colour for, or 0
// Draw buffers the context provides: several with the programmable pipeline, which then runs every draw
inline uint32_t max_draw_buffers(const GlContext& g) {
    if (!g.glsl) return 1u;
    const uint32_t m = g.pipe_caps.max_targets;
    return m && m < kMaxDrawBuffers ? m : kMaxDrawBuffers;
}
// Draws reach no image, only the viewport and the scissor limit them in the pipe
inline bool no_targets(const GlContext& g) { return g.bound_fbo && !g.dfb.ncolors && !g.dfb.zs; }
inline uint32_t draw_samples(const GlContext& g) { return g.bound_fbo ? g.dfb.samples : 0u; }
inline uint32_t read_samples(const GlContext& g) { return g.read_fbo ? g.rfb.samples : 0u; }
// GL_MAX_SAMPLES, 0 without multisampled render targets
inline uint32_t max_samples(const GlContext& g) {
    const uint32_t c = g.glsl ? g.pipe_caps.sample_counts & ~1u : 0u;
    return c ? 1u << (31 - __builtin_clz(c)) : 0u;
}
bool tex_ms_ok();                   // GL_ARB_texture_multisample
bool sample_shading_ok();           // GL_ARB_sample_shading
// Pixel as a texel of a buffer texture format, zeros without data; its size or 0 with an error set
uint32_t clear_texel(GLenum ifmt, GLenum format, GLenum type, const void* data, uint8_t out[16]);
bool cube_array_ok();               // GL_ARB_texture_cube_map_array
bool tgt_ok(uint32_t k);            // whether the context has the texture target
bool gather_ok();                   // GL_ARB_texture_gather, GL_ARB_texture_query_lod
uint32_t sample_count(uint32_t n);  // smallest supported count of at least n samples, 0 for none
uint32_t sample_count(uint32_t n, abi::PipeFmt f); // the same for images of format f
GLenum fb_base_format(GLenum ifmt); // base format of a renderable internal format, GL_NONE for others
bool glsl_tex_image_ms(GlTexture& t, uint32_t w, uint32_t h, uint32_t d, uint32_t samples);
// Images of framebuffer objects have GL row 0 first like textures; window buffers are top-down.
inline bool draw_up(const GlContext& g) { return g.bound_fbo != 0u; }
inline bool read_up(const GlContext& g) { return g.read_fbo != 0u; }
inline uint32_t active_fb_width(const GlContext& g) { return g.bound_fbo ? g.dfb.width : g.width; }
inline uint32_t active_fb_height(const GlContext& g) { return g.bound_fbo ? g.dfb.height : g.height; }
inline uint32_t active_zs_bo(const GlContext& g) { return g.bound_fbo ? g.dfb.zs : g.z_bo; }
inline bool active_has_depth(const GlContext& g) { return g.bound_fbo ? g.dfb.depth : g.z_bo != 0u; }
inline bool active_has_stencil(const GlContext& g) { return g.bound_fbo ? g.dfb.stencil : g.z_bo != 0u && g.z_is_24s8; }
inline bool active_zs_24s8(const GlContext& g) { return g.bound_fbo ? g.dfb.zs_24s8 : g.z_is_24s8; }
inline abi::PipeFmt window_zs_fmt(const GlContext& g) {
    return g.z_is_24s8 ? abi::PipeFmt::kZ24UnormS8Uint : abi::PipeFmt::kZ16Unorm;
}
inline abi::PipeFmt active_zs_fmt(const GlContext& g) { return g.bound_fbo ? g.dfb.zs_fmt : window_zs_fmt(g); }
inline abi::PipeFmt read_zs_fmt(const GlContext& g) { return g.read_fbo ? g.rfb.zs_fmt : window_zs_fmt(g); }
inline abi::PipeFmt active_stencil_fmt(const GlContext& g) { return g.bound_fbo ? g.dfb.s_fmt : window_zs_fmt(g); }
inline abi::PipeFmt read_stencil_fmt(const GlContext& g) { return g.read_fbo ? g.rfb.s_fmt : window_zs_fmt(g); }
// Colour clamping (GL 3.0 sections 2.14.6, 3.8, 4.3.2): GL_FIXED_ONLY clamps while all colour buffers are fixed point
inline bool draw_int(const GlContext& g) { return g.bound_fbo && g.dfb.any_int; }
inline bool draw_float(const GlContext& g) { return g.bound_fbo && g.dfb.any_float; }
// Buffers store colours outside [0, 1]
inline bool draw_unclamped(const GlContext& g) { return g.bound_fbo && (g.dfb.any_float || g.dfb.any_signed); }
inline bool draw_wide(const GlContext& g) { return g.bound_fbo && g.dfb.any_wide; }
inline bool clamp_on(GLenum mode, bool any_float) { return mode == GL_TRUE || (mode == GL_FIXED_ONLY && !any_float); }
inline bool vertex_clamp(const GlContext& g) { return clamp_on(g.clamp_color[0], draw_float(g)); }
inline bool fragment_clamp(const GlContext& g) { return clamp_on(g.clamp_color[1], draw_float(g)); }
inline bool read_clamp(const GlContext& g) { return clamp_on(g.clamp_color[2], g.read_fbo && g.rfb.any_float); }
inline bool read_has_depth(const GlContext& g) { return g.read_fbo ? g.rfb.depth : g.z_bo != 0u; }
inline bool read_has_stencil(const GlContext& g) {
    return g.read_fbo ? g.rfb.stencil && g.rfb.zs_24s8 : g.z_bo != 0u && g.z_is_24s8;
}

// Compatibility contexts can stream client arrays inline on devices without shared vertex buffers.
inline bool inline_arrays(const GlContext& g) {
    return !g.core && has_glsl(g) && !(g.caps & abi::kDrmCapShmBuffer);
}

// A private window is copied into scanout. Its back buffers are never
// queued for a flip, so the next frame can be recorded without waiting
// for the server to return a reusable mailbox buffer.
inline bool private_window(const GlContext& g) {
    return (g.caps & abi::kDrmCapPrivateWindow) && g.double_buf && !g.covers &&
           !g.wm_active && !g.spare_bo && has_glsl(g);
}

// Private windows can submit a whole frame at once. For inline arrays
// expand the next batch only while the first submission is pending.
inline size_t cs_capacity(const GlContext& g) {
    if (g.shm_buf && g.shm_bytes >= kStreamWindow && (private_window(g) || (g.cs_pending && inline_arrays(g))))
        return kStreamWindow - 128u;
    return kGlCsBytes;
}

inline uint8_t* cs_buf() {
    GlContext& g = ctx();
    return g.shm_buf ? reinterpret_cast<uint8_t*>(g.shm_buf + sizeof(abi::DrmReq)) : g.cs;
}

// ARB vertex and fragment programs (gl_arb.cc); stage 0 vertex, 1 fragment
struct ArbProg {
    GLenum target = 0;
    bool bound = false;           // a program object once bound (glIsProgramARB)
    gpu::Vec<char> src;
    gpu::shader::arb::Program prg;
    gpu::Vec<float> local;             // 4 floats per program.local index
    uint32_t serial = 0;          // changes with each successful glProgramStringARB
};
struct ArbState {
    gpu::Vec<ArbProg*> objs;           // name - 1, nullptr if unused
    ArbProg def[2];               // program objects 0
    ArbProg* cur[2] = {&def[0], &def[1]};
    GLuint cur_name[2] = {0, 0};
    gpu::Vec<float> env[2];            // 4 floats per program.env index
    gpu::shader::arb::Limits lim[2];
    int32_t err_pos = -1;
    gpu::Vec<char> err;                // GL_PROGRAM_ERROR_STRING_ARB, NUL-terminated
    uint32_t serial = 0;
};
bool arb_init(const abi::PipeCaps& caps);
void arb_shutdown();
// Enabled stage program, nullptr when disabled; draws fail while an enabled program is not loaded
const ArbProg* arb_stage(uint32_t stage);
bool arb_active();  // an ARB program replaces a stage and no GLSL program is in use
bool dual_source_invalid(const GlContext& g);
bool draw_invalid(); // arb_invalid(), fixed-function fragments for integer colour buffers, second sources for further targets
bool arb_invalid(); // an enabled stage has no valid program (GL_INVALID_OPERATION on draws)
bool glsl_stage_owned(uint32_t stage); // the GLSL program in use has its own vertex (0) or fragment (1) shader
// Raster position vertex from the vertex stage drawing would use, run on the CPU (GL 2.1 section 2.13)
struct RasterVertex {
    float clip[4], color[2][4], tex[kMaxTexCoords][4], fog;
    uint32_t tex_written; // texture coordinate sets the stage wrote
    bool color_written[2], fog_written, user_clipped, programmable;
};
bool glsl_raster_vertex(const float pos[4], RasterVertex& out);
int arb_state(GLenum pname, GLfloat* p); // single-value program queries, 0 if pname is none of them
const char* arb_error_string();
void glsl_arb_forget(const ArbProg& p); // drops pipeline programs built from p (gl_glsl.cc)

// GLSL programs on the programmable pipeline (gl_glsl.cc)
bool glsl_init();
void glsl_shutdown();
bool glsl_trim_spares();
bool glsl_active();
bool units_invalid(); // the program in use reads one unit through samplers of different types
// Program pipeline objects (gl_sso.cc) and the programs in them
bool pipeline_stages(GLuint (&stage)[kGlStages]); // of the bound pipeline object, false without one
GLuint pipeline_active();                 // its active program
GLuint pipeline_compute();                // its compute program
bool glsl_separable(GLuint prog);         // whether a pipeline can use the program, else sets the error
bool glsl_linked(GLuint prog);            // the same for an active program
uint32_t glsl_stages(GLuint prog);        // bit per stage with an executable
void glsl_prog_ref(GLuint prog, bool add); // a pipeline stage takes or drops it
void glsl_pipeline_changed();             // the bound pipeline object or its stages
const char* glsl_pipeline_invalid(const GLuint (&stage)[kGlStages]); // why the stages cannot draw
// GL 2.1 enables whose state is only stored and queried (GL 2.1 table 6.x); others are GL_INVALID_ENUM
constexpr GLenum kMiscCaps[] = {
    GL_DITHER, GL_AUTO_NORMAL, GL_COLOR_LOGIC_OP, GL_INDEX_LOGIC_OP, GL_LINE_SMOOTH, GL_LINE_STIPPLE,
    GL_POINT_SMOOTH, GL_POINT_SPRITE, GL_POLYGON_SMOOTH, GL_POLYGON_STIPPLE, GL_SAMPLE_ALPHA_TO_ONE,
    GL_SAMPLE_COVERAGE, GL_VERTEX_PROGRAM_TWO_SIDE, GL_VERTEX_PROGRAM_ARB, GL_FRAGMENT_PROGRAM_ARB, GL_DEPTH_CLAMP,
    GL_FRAMEBUFFER_SRGB, GL_RASTERIZER_DISCARD, GL_SAMPLE_MASK, GL_TEXTURE_CUBE_MAP_SEAMLESS,
    GL_PRIMITIVE_RESTART, GL_PRIMITIVE_RESTART_FIXED_INDEX, GL_SAMPLE_SHADING,
};
constexpr GLenum kUnitCaps[] = {GL_TEXTURE_GEN_S, GL_TEXTURE_GEN_T, GL_TEXTURE_GEN_R, GL_TEXTURE_GEN_Q};
static_assert(sizeof(kMiscCaps) / sizeof(kMiscCaps[0]) + 18 <= 64);

// Bit of a stored-only cap in misc_caps (evaluator maps follow the list) or per-unit gen_en, -1 if neither
constexpr int misc_cap_bit(GLenum cap, bool& unit) {
    unit = false;
    constexpr int n = sizeof(kMiscCaps) / sizeof(kMiscCaps[0]);
    for (int i = 0; i < n; ++i)
        if (kMiscCaps[i] == cap) return i;
    if (cap >= GL_MAP1_COLOR_4 && cap <= GL_MAP1_VERTEX_4) return n + static_cast<int>(cap - GL_MAP1_COLOR_4);
    if (cap >= GL_MAP2_COLOR_4 && cap <= GL_MAP2_VERTEX_4) return n + 9 + static_cast<int>(cap - GL_MAP2_COLOR_4);
    unit = true;
    for (int i = 0; i < 4; ++i)
        if (kUnitCaps[i] == cap) return i;
    return -1;
}

// State of an enable kept in misc_caps
inline bool misc_cap_on(GLenum cap) {
    bool unit = false;
    const int b = misc_cap_bit(cap, unit);
    return b >= 0 && !unit && (ctx().misc_caps >> b & 1u);
}
template <GLenum cap> bool misc_cap_on() {
    constexpr int b = [] { bool unit = false; const int n = misc_cap_bit(cap, unit); return unit ? -1 : n; }();
    static_assert(b >= 0);
    return ctx().misc_caps >> b & 1u;
}

// Index that restarts primitives in draws with indices of ib bytes; the fixed ones win (GL_ARB_ES3_compatibility)
struct RestartCut {
    bool     on;
    uint32_t index;
    bool operator==(const RestartCut& o) const { return on == o.on && (!on || index == o.index); }
};
inline RestartCut restart_cut(uint32_t ib) {
    if (misc_cap_on<GL_PRIMITIVE_RESTART_FIXED_INDEX>()) return {true, 0xffffffffu >> (32u - 8u * ib)};
    return {misc_cap_on<GL_PRIMITIVE_RESTART>(), ctx().restart_index};
}
uint64_t eval_cap_mask();     // misc_caps bits of GL_EVAL_BIT: the maps and GL_AUTO_NORMAL
int eval_state(GLenum pname, GLfloat* p); // grid and order limit queries, 0 if pname is none of them
// Selection and feedback (gl_select.cc): primitives between fb_begin and fb_end are reported, not drawn
bool fb_mode();
void fb_begin();
void fb_vertex(float x, float y, float z, float w);
void fb_end(GLenum mode);
bool fb_raster(GLenum token); // pixel token at the raster position; true in selection or feedback mode
void fb_draw(GLenum mode, GLsizei count, GLint first, GLenum type, const uint8_t* indices);
int select_state(GLenum pname, GLfloat* p);
GlImmVert shade_vertex(float x, float y, float z, float r, float g_c, float b, float a,
                       float nx, float ny, float nz, float u0, float v0, float u1, float v1);
bool ff_pipe_active();
void glsl_draw_arrays(GLenum mode, GLint first, GLsizei count, uint32_t instances = 1);
void glsl_draw_elements(GLenum mode, GLsizei count, GLenum type, const void* indices, uint32_t instances = 1);
// Vertex array objects (gl_vao.cc)
void attribs_init(GlVertexAttrib* a);
// State of gl{Vertex,VertexAttrib,VertexAttribI}Pointer for a generic array; the arguments are valid
enum class AttribKind : uint8_t { kFloat, kNorm, kInt, kDouble }; // of what the shader reads
void attrib_pointer(GLuint index, GLint size, GLenum type, AttribKind kind, GLsizei stride, const void* ptr);
uint32_t attrib_bytes(GLint size, GLenum type);
bool vertex_indexed(GLenum target, GLuint index, GLint64& v); // as xfb_indexed
bool vertex_binding_get(const GlVertexBinding& b, GLenum pname, GLint64& v);
bool attrib_get(const GlVertexAttrib* a, GLuint index, GLenum pname, GLint& v); // false for other names
void vao_create(GLsizei n, GLuint* ids); // glCreateVertexArrays
// Calls on the arrays a of an array object (gl_bind.cc)
constexpr uint32_t kMaxVertexStride = 2048; // of buffers the pipe reads directly; offsets in an element are below it
void attrib_format(GlVertexAttrib* a, GLuint index, GLint size, GLenum type, AttribKind kind, GLuint rel);
void attrib_binding(GlVertexAttrib* a, GLuint index, GLuint binding);
void vertex_divisor(GlVertexAttrib* a, GLuint binding, GLuint divisor);
void vertex_buffer(GlVertexAttrib* a, GLuint binding, GLuint buffer, GLintptr offset, GLsizei stride);
void vertex_buffers(GlVertexAttrib* a, GLuint first, GLsizei count, const GLuint* buffers, const GLintptr* offsets, const GLsizei* strides);
void bind_unit_texture(GLuint unit, GLuint texture);
// Attributes and element buffer binding of an array object, the bound one's live in the context; nullptr for other names
GlVertexAttrib* vao_attribs(uint32_t id, uint32_t** ibo = nullptr);
void arrays_init(GlClientArrays& a, GlTexCoordArray* tex, GlVertexAttrib* attribs); // initial values
void vao_release();
// gl_ext.cc
const char* extension_string();
uint32_t extension_count();
const char* extension_name(uint32_t i); // null past the last one
uint32_t max_aniso(); // of GL_EXT_texture_filter_anisotropic, 0 without it
// Fixed-function hardware (gl_fixed.cc): what its capabilities are enough for. The *_ok functions hold for all values
// on other devices
// Texture units of fixed-function draws, GL_MAX_TEXTURE_UNITS: from the pipe caps at glsl_init
inline uint32_t fixed_units(const GlContext& g) { return g.ff_units; }
const char* fixed_version();
const char* fixed_extension(uint32_t i);      // null past the last one
bool fixed_env_ok(GLenum pname, GLenum e);    // texture environment modes and combiner functions
bool fixed_factor_ok(GLenum f, bool dst);
bool fixed_equation_ok(GLenum e);
bool fixed_wrap_ok(GLenum w);
bool mirror_clamp_ok(); // GL_ARB_texture_mirror_clamp_to_edge
bool fixed_target_ok(uint32_t k);             // texture target index
bool fixed_image_ok(uint32_t k, GLenum base, uint32_t w, uint32_t h); // texture image of a base format
bool s3tc_ok();                               // S3TC images, decoded where a programmable device does not sample them
abi::PipeFmt fixed_store_fmt(GLenum ifmt);    // storage of a colour texture: 16-bit formats for few components
void fixed_pack(abi::PipeFmt f, const uint32_t* src, uint32_t n, uint8_t* dst); // texels of kColorFmt to them
// The device has everything the version of OpenGL requires; GlContext::version is that of the context
inline bool gl30() { return ctx().device_version >= 30u; }
inline bool gl31() { return ctx().device_version >= 31u; }
inline bool gl32() { return ctx().device_version >= 32u; }
inline bool gl33() { return ctx().device_version >= 33u; }
uint32_t device_version(); // finds GlContext::device_version, with the compiler's options set
struct VersionRequest { GLint major, minor; bool core, forward; };
bool choose_version(const VersionRequest& want); // the context's version for a request, false: there is none
const char* version_string(bool glsl);
const char* glsl_version_text(uint32_t i); // GL_SHADING_LANGUAGE_VERSION, nullptr past the last one
uint32_t max_cube_size(); // 0 without cube maps
uint32_t max_tex_layers(); // 0 without array textures
bool vao_is_apple();                    // rules of the bound object: APPLE or ARB
bool vao_restore(uint32_t id, bool apple); // binds an object again, false if it was deleted
void sweep_buffers();                   // frees deleted buffers without remaining users
bool buffer_in_vao(uint32_t id);        // an array object that is not bound uses the buffer
// Argument checks of the array pointer commands: types are 1 << (type - GL_BYTE), bgra allows GL_BGRA as size
constexpr uint32_t arr_type(GLenum t) { return 1u << (t - GL_BYTE); }
constexpr uint32_t kArrFloats = arr_type(GL_FLOAT) | arr_type(GL_DOUBLE) | arr_type(GL_HALF_FLOAT);
constexpr uint32_t kArrCoord = kArrFloats | arr_type(GL_SHORT) | arr_type(GL_INT), kArrNormal = kArrCoord | arr_type(GL_BYTE);
constexpr uint32_t kArrAll = kArrNormal | arr_type(GL_UNSIGNED_BYTE) | arr_type(GL_UNSIGNED_SHORT) | arr_type(GL_UNSIGNED_INT);
// GL_ARB_vertex_type_2_10_10_10_rev: four components in one word
constexpr uint32_t kArrPacked = 1u << 31;
// GL_ARB_vertex_type_10f_11f_11f_rev: three, only for generic attributes
constexpr uint32_t kArrPackedFloat = 1u << 30;
inline bool attr_packed(GLenum t) { return t == GL_INT_2_10_10_10_REV || t == GL_UNSIGNED_INT_2_10_10_10_REV; }
inline bool attr_word(GLenum t) { return attr_packed(t) || t == GL_UNSIGNED_INT_10F_11F_11F_REV; }
float packed_comp(uint32_t v, GLenum type, uint32_t c, bool norm);
// Signed normalized integers of `bits` bits as floats and back: OpenGL 4.2 replaced the rule without an exact zero
inline double from_snorm(double c, uint32_t bits) {
    const double max = static_cast<double>((uint64_t{1} << (bits - 1u)) - 1u);
    if (ctx().version < 42u) return (2.0 * c + 1.0) / (2.0 * max + 1.0);
    return c < -max ? -1.0 : c / max;
}
inline GLint to_snorm32(double f) {
    double v = ctx().version < 42u ? (4294967295.0 * f - 1.0) / 2.0 : 2147483647.0 * (f < -1.0 ? -1.0 : f);
    v = v < 0.0 ? v - 0.5 : v + 0.5;
    return static_cast<GLint>(v > 2147483647.0 ? 2147483647.0 : v < -2147483648.0 ? -2147483648.0 : v);
}
bool array_args(uint32_t types, GLint min_size, GLint max_size, bool bgra, GLint size, GLenum type, GLsizei stride, const void* ptr);
void buffer_free(uint32_t id);
void buffer_unmap(uint32_t id, GlBuffer& b);
void glsl_imm_begin(GLenum mode);
void glsl_imm_vertex(float x, float y, float z, float w);
void glsl_imm_end();
enum DrawParam : uint32_t { kBaseVertex, kBaseInstance, kDrawId };
void set_draw_param(DrawParam k, uint32_t v); // display lists keep it, too
void glsl_imm_flush(); // emits the joined primitives not drawn yet, before any other command
void glsl_imm_material(); // glMaterial between glBegin and glEnd
void glsl_tex_image(GlTexture& t, uint32_t level, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t img_w,
                    GLenum format, GLenum type, const void* pixels, bool define, bool use_pixel_store = true,
                    uint32_t z = 0, uint32_t d = 1);
void glsl_tex_delete(GlTexture& t);
// Mip image (of a cube face) stored apart from the mip chain: its one-level pipe texture and size, 0 for none
uint32_t glsl_tex_stored(const GlTexture& t, uint32_t level, uint32_t face, uint32_t& w, uint32_t& h, uint32_t& d);
// Where the image of a level (of a cube face) lives, in the mip chain or apart from it; false if undefined
struct TexPlace {
    uint32_t handle, level, w, h, d;
    abi::PipeFmt fmt;
    bool     stored; // apart from the chain, where a cube face has no layer
    uint32_t first;  // storage layer of the first slice
    abi::PipeFmt view; // format blits and targets name for texture views, else kNone
};
bool tex_place(const GlTexture& t, uint32_t level, uint32_t face, TexPlace& o);
// Compressed textures (gl_compress.cc)
abi::PipeFmt comp_fmt(GLint internalformat);  // kNone unless an S3TC, RGTC, BPTC, ETC2 or EAC format
bool comp_sliced(uint32_t k, GLint internalformat); // whether images of target k with depth take the format
bool bptc_ok();
bool etc2_ok(); // ETC2 and EAC, the formats of GL_ARB_ES3_compatibility
abi::PipeFmt comp_store_fmt(abi::PipeFmt f); // pipe copy of format f: f where sampled, its decoded format, kNone
bool rgtc_ok();
uint32_t comp_query_formats(GLint* out);      // GL_COMPRESSED_TEXTURE_FORMATS, returns their count
const GlCompImage* comp_find(const GlTexture& t, uint32_t level, uint32_t face);
uint32_t comp_size(const GlCompImage& im);    // bytes of its blocks
GlCompImage comp_layer(const GlCompImage& im, uint32_t z);
void comp_drop(uint32_t serial, uint32_t level, uint32_t face);
void comp_drop_all(uint32_t serial);
void comp_release();
// Texels of a rectangle as tight A8R8G8B8
bool comp_decode(const GlCompImage& im, uint32_t x, uint32_t y, uint32_t w, uint32_t h, DynArray<uint32_t>& out);
// BC6H as four half floats R, G, B, A per texel, the others as above
bool comp_decode_half(const GlCompImage& im, uint32_t x, uint32_t y, uint32_t w, uint32_t h, DynArray<uint32_t>& out);
inline float comp_snorm(uint32_t biased) { return (static_cast<float>(biased & 0xffu) - 128.0f) / 127.0f; } // signed formats
void comp_tex_image(GlTexture& t, uint32_t k, uint32_t face, uint32_t level, GLenum ifmt, uint32_t w, uint32_t h,
                    uint32_t d, GLenum format, GLenum type, const void* pixels);
void comp_tex_sub_image(GlTexture& t, uint32_t k, uint32_t face, uint32_t level, GLint x, GLint y, GLint z, GLsizei w, GLsizei h,
                        GLsizei d, GLenum format, GLenum type, const void* pixels);
void comp_copy_sub_image(GlTexture& t, uint32_t k, uint32_t face, uint32_t level, GLint xoff, GLint yoff, GLint zoff,
                         GLint x, GLint y, GLsizei w, GLsizei h);
void comp_gen_mips(GlTexture& t);
// Compressed image into the pipe texture: the whole image if it fits the mip chain, or a rectangle of one loaded layer
void glsl_comp_load(GlTexture& t, const GlCompImage& im);
void glsl_comp_upload(const GlTexture& t, const GlCompImage& im, uint32_t x, uint32_t y, uint32_t w, uint32_t h);
// Texels, or compressed blocks of dim x dim texels, of `bytes` each from rows at stride, as they are stored
void glsl_tex_write(uint32_t dst, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t bytes,
                    uint32_t dim, const uint8_t* src, size_t stride);
// A client pixel as a texel of t with the internal format ifmt, stored as fmt
void glsl_texel(const GlTexture& t, GLenum ifmt, abi::PipeFmt fmt, GLenum format, GLenum type, const void* src, uint32_t out[4]);
void glsl_clear_rect(uint32_t handle, uint32_t level, uint32_t layer, abi::PipeFmt fmt, const uint32_t r[4], const uint32_t texel[4]);
// Texture image access by name (gl_image.cc)
abi::PipeFmt raw_bits_fmt(uint32_t bytes);                               // integer format of that texel size
void raw_comps(uint32_t bytes, const uint32_t* texel, uint32_t out[4]); // components of its texels
bool raw_images_ok(); // texels of every format can be written and copied as they are stored
bool classes_ok();    // and the formats of a view class have one texel size: GL_ARB_copy_image, GL_ARB_texture_view
bool view_ok();       // GL_ARB_texture_view
// Makes v, with target and formats set, a view of levels and layers of t
struct ViewRange {
    uint32_t level, levels, layer, layers;
};
// An image without texels becomes the level, of a cube map face whose defined levels are up to the caller
void glsl_tex_undefine(GlTexture& t, uint32_t level, uint32_t face = kCubeFaces);
bool glsl_tex_view(GlTexture& t, GlTexture& v, const ViewRange& r);
void comp_view(GlTexture& t, GlTexture& v, const ViewRange& r); // its compressed images
inline uint32_t tex_layer_count(const GlTexture& t) { return t.target == GL_TEXTURE_CUBE_MAP ? kCubeFaces : tex_layered(t) ? t.depth : 1u; }
GLenum view_class(GLenum ifmt); // GL_NONE for formats without a class
bool view_class_row(uint32_t i, GLenum& ifmt, GLenum& cls); // row of the table of them, false past the last
// Extent of a level: cube map faces and the layers of every array are its depth
struct TexBox {
    uint32_t w, h, d;
};
bool level_box(const GlTexture& t, uint32_t level, TexBox& b); // false without an image
// Region of a level as given to the API
struct TexRegion {
    GLint   x, y, z;
    GLsizei w, h, d;
    bool fit(const GlTexture& t, TexBox b); // in pipe slices from now on, false when it reaches out of b
};
// Decoded texels of one layer of a compressed image, like read_tex_slice
void read_comp_slice(const GlCompImage& im, uint32_t x, uint32_t y, uint32_t w, uint32_t h, GLenum format, GLenum type,
                     uint8_t* dst, size_t stride, size_t bpp);
GlTexture* user_tex(GLuint name); // existing texture object, not a default one
// Fixed-function BO of a texture: level 0 storage, and texels of one of its levels
void tex_gen_mips(GlTexture& t);
bool tex_format_param(GLenum base, GLenum ifmt, bool comp_signed, GLenum pname, GLint* params);
bool tex_image_args(uint32_t k, bool proxy, GLint level, GLint internalformat, GLsizei width, GLsizei height,
                    GLsizei depth, GLint border, GLenum format, GLenum type);
void tex_image_12(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLint border,
                  GLenum format, GLenum type, const void* pixels);
void copy_tex_sub_12(GLenum target, GLint level, GLint xoffset, GLint yoffset, GLint x, GLint y, GLsizei width,
                     GLsizei height);
void glsl_buffer_changed(uint32_t id, size_t at = 0, size_t n = ~size_t{0}); // bytes [at, at + n) of the CPU copy
// What the client wrote to bytes [at, at + n) through a persistent mapping since the last command that read them
void glsl_buffer_refresh(uint32_t id, size_t at = 0, size_t n = ~size_t{0});
// Persistently mapped buffers the GPU wrote become current for the client
void glsl_maps_sync();
void glsl_buffer_deleted(uint32_t id);
bool fb_state_get(uint32_t framebuffer, GLenum pname, GLint* param); // false: pname is no such parameter
bool glsl_clear(GLbitfield mask);
void glsl_blit(uint32_t dst, uint32_t dst_level, uint32_t src, uint32_t src_level, const int32_t d[4], const int32_t s[4],
               const uint32_t clip[4], uint32_t mask, bool linear, uint32_t dst_layer = 0, uint32_t src_layer = 0,
               abi::PipeFmt dst_fmt = abi::PipeFmt::kNone, abi::PipeFmt src_fmt = abi::PipeFmt::kNone);
void glsl_tex_gen_mips(GlTexture& t);
bool glsl_tex_base_ready(GlTexture& t);
// Texture completeness for sampling (GL 2.1 section 3.8.10): mipmap filters need levels base..q defined
bool glsl_tex_complete(GlTexture& t, const GlSampling& s);
// Framebuffer objects (gl_fbo.cc)
void fb_update();
bool fb_draw_ok();
bool fb_raster_ok(); // fb_draw_ok() for commands that GL_RASTERIZER_DISCARD discards altogether
bool fb_read_ok();
bool fb_read_pixels_ok();
void fb_apply_coords();
void fb_color_write();
// gl_blend.cc
void blend_init(GlContext& g);
void blend_enable(uint32_t first, uint32_t end, bool on); // draw buffers [first, end)
bool blend_state_name(GLenum pname);
GLenum blend_state(const GlBlend& b, GLenum pname); // GL_BLEND_SRC .. GL_BLEND_EQUATION_ALPHA
// Colour channels any draw buffer writes, or with all those every one writes
inline uint8_t color_write_mask(const GlContext& g, bool all = false) {
    uint8_t any = 0, every = 0xf;
    for (uint32_t i = 0, n = max_draw_buffers(g); i < n; ++i) any |= g.blend[i].mask, every &= g.blend[i].mask;
    return all ? every : any;
}
GLenum fb_draw_buffer(const GlContext& g, uint32_t i = 0);
bool fb_any_draw_buffer(const GlContext& g);
GLenum fb_read_buffer(const GlContext& g);
uint32_t fb_read_color(const GlContext& g);
uint32_t fb_read_width(const GlContext& g);
uint32_t fb_read_height(const GlContext& g);
uint32_t fb_read_zs(const GlContext& g);
uint32_t gem_new(uint32_t w, uint32_t h, abi::PipeFmt fmt, uint32_t samples = 0); // 2D surface or render target
void gem_free(uint32_t& h);
GlImagePlace fb_color_place(const GlContext& g); // of the read buffers
GlImagePlace fb_zs_place(const GlContext& g);
GlImagePlace fb_stencil_place(const GlContext& g);
void fb_tex_moved(const GlTexture& t); // its pipe storage was replaced
bool fb_read_alpha(const GlContext& g);
void tex_resolve(GlTexture& t);
void read_tex_slice(GlContext& g, GlTexture& t, uint32_t level, uint32_t z, uint32_t w, uint32_t h, GLenum format,
                    GLenum type, uint8_t* dst, size_t stride, size_t bpp, uint32_t stored = 0, uint32_t x = 0, uint32_t y = 0);
void tex_discard(GlTexture& t); // before images are specified anew
void tex_changed(GlTexture& t);
void tex_detach(uint32_t name);
void fb_release_all();
void glsl_vertex_attrib(GLuint index);
void read_pixels(GLint x, GLint y, GLsizei width, GLsizei height, GLenum format, GLenum type, GLvoid* pixels);
bool glsl_get_integer(GLenum pname, GLint* params);
uint32_t image_units(); // GL_MAX_COMBINED_TEXTURE_IMAGE_UNITS of the device
// Units glActiveTexture selects: images or coordinate sets (GL 2.1 section 2.7)
inline uint32_t tex_unit_limit() { return image_units() > kMaxTexCoords ? image_units() : static_cast<uint32_t>(kMaxTexCoords); }
// Pixel unpacking (gl_pixels.cc)
bool px_valid(GLenum format, GLenum type);
GLenum px_error(GLenum format, GLenum type);
size_t px_bytes(GLenum format, GLenum type);
void px_unpack(GLenum format, GLenum type, const void* src, float rgba[4]);
// clamp: colours to [0, 1] for floating-point types too
void px_pack(GLenum format, GLenum type, const float v[4], void* dst, bool tex_image = false, bool clamp = true, bool snorm = false);
bool px_plain(); // no pixel transfer operation changes colours
// Depth and stencil of one texel; double holds 24-bit unorm and float depth exactly
struct DsTexel {
    double   z;
    uint32_t s;
};
// Storage of depth and stencil images: Z24S8, or float depth for the GL_ARB_depth_buffer_float formats
abi::PipeFmt ds_fmt(GLenum ifmt);
inline bool fmt_is_ds(abi::PipeFmt f) {
    return f == abi::PipeFmt::kZ24UnormS8Uint || f == abi::PipeFmt::kZ32FloatS8X24Uint;
}
// Whether samplers read the stencil of a texture, as unsigned integers
inline bool tex_stencil_view(const GlTexture& t) {
    return t.base_fmt == GL_STENCIL_INDEX || (t.base_fmt == GL_DEPTH_STENCIL && t.ds_mode == GL_STENCIL_INDEX);
}
inline abi::PipeFmt tex_view_fmt(const GlTexture& t) { return t.shared && !fmt_is_ds(t.pipe_fmt) ? t.pipe_fmt : abi::PipeFmt::kNone; }
// Storage of colour images: 8 bits per component, sRGB encoded for the GL_EXT_texture_sRGB formats, half / float
// RGBA for the GL_ARB_texture_float formats, the packed float formats, 16-bit or 10/10/10/2-bit normalized, or signed
constexpr abi::PipeFmt kColorFmt = abi::PipeFmt::kB8G8R8A8Unorm, kSrgbFmt = abi::PipeFmt::kB8G8R8A8Srgb;
bool srgb_tex_ok(); // sRGB textures (GL_EXT_texture_sRGB)
bool srgb_ok();     // and sRGB rendering (GL_FRAMEBUFFER_SRGB); without it sRGB targets take stored values
bool packed_float_ok(); // GL_EXT_packed_float and GL_EXT_texture_shared_exponent
// What framebuffer completeness and the format queries answer: GL leaves only the signed normalized formats to the pipe
bool fmt_renderable(abi::PipeFmt f);
// Storage of an image that is drawn to: a texture's own where the pipe renders into it, else a render target copy
abi::PipeFmt target_fmt(GLenum base, GLenum ifmt, bool rbo);
abi::PipeFmt tex_pipe_fmt(const GlTexture& t); // storage of a texture
// Format that accesses the stored values without sRGB conversion
inline abi::PipeFmt raw_fmt(abi::PipeFmt f) {
    using F = abi::PipeFmt;
    return f == kSrgbFmt ? kColorFmt : f == F::kR8G8B8A8Srgb ? F::kR8G8B8A8Unorm : f == F::kBc1Srgb ? F::kBc1Unorm : f == F::kBc2Srgb ? F::kBc2Unorm : f == F::kBc3Srgb ? F::kBc3Unorm
         : f == F::kBc7Srgb ? F::kBc7Unorm : f == F::kEtc2Rgb8Srgb ? F::kEtc2Rgb8Unorm : f == F::kEtc2Rgb8A1Srgb ? F::kEtc2Rgb8A1Unorm
         : f == F::kEtc2Rgba8Srgb ? F::kEtc2Rgba8Unorm : f;
}
// The same as a view of an image, kNone: the image's own format
inline abi::PipeFmt raw_view(abi::PipeFmt f) { return raw_fmt(f) == f ? abi::PipeFmt::kNone : raw_fmt(f); }
// Of an image accessed as the format view, or as its own format f when that is kNone
inline abi::PipeFmt raw_view(abi::PipeFmt view, abi::PipeFmt f) { return view != abi::PipeFmt::kNone ? raw_fmt(view) : raw_view(f); }
abi::PipeFmt color_fmt(GLenum ifmt); // of the texels libGL converts from and to
abi::PipeFmt store_fmt(GLenum base, abi::PipeFmt f); // of textures: f without the components the base format lacks
abi::PipeFmt tex_store_fmt(const GlTexture& t); // the same of a texture
uint32_t texel_bytes(abi::PipeFmt f);
void narrow_texels(abi::PipeFmt from, abi::PipeFmt to, const uint32_t* src, uint32_t n, uint8_t* dst); // to store_fmt()
void color_fmt_bits(abi::PipeFmt f, GLint bits[4]);
inline bool base_lum(GLenum b) { return b == GL_LUMINANCE || b == GL_LUMINANCE_ALPHA || b == GL_INTENSITY; }
void color_bits(GLenum base, abi::PipeFmt fmt, GLint out[4]); // of the components a base format has
bool fmt_is_float(abi::PipeFmt f);
bool fmt_is_snorm(abi::PipeFmt f);
// Fixed-point alpha test of draw buffer 0 (GL 4.6 compatibility section 17.3.2): its alpha bits, at least 8 as common
// hardware (the minimum is 2), with kAlphaSnorm for signed normalized ones; 0 for floating-point buffers, which
// compare as they are
constexpr uint32_t kAlphaSnorm = 1u << 5;
inline uint32_t alpha_test_bits(const GlContext& g) {
    GLint bits[4] = {0, 0, 0, 8};
    uint32_t snorm = 0u;
    if (!g.bound_fbo) {
        window_color_bits(g, bits);
    } else if (g.dfb.colors[0]) {
        if (fmt_is_float(g.dfb.fmts[0])) return 0u;
        color_bits(g.dfb.bases[0], g.dfb.fmts[0], bits);
        snorm = fmt_is_snorm(g.dfb.fmts[0]) ? kAlphaSnorm : 0u;
    }
    return (bits[3] < 8 ? 8u : static_cast<uint32_t>(bits[3]) & 31u) | snorm;
}
// Largest fixed-point value of alpha_test_bits() a: 2^b - 1, or 2^(b - 1) - 1 when signed
inline float alpha_steps(uint32_t a) { return static_cast<float>((1u << ((a & 31u) - (a & kAlphaSnorm ? 1u : 0u))) - 1u); }
// The reference value the test compares with: converted by equation 2.3 (2.4 when signed) when fixed-point
inline float alpha_test_ref(const GlContext& g, uint32_t a, bool clamp) {
    const float v = g.alpha_ref, r = clamp || a ? (v > 0.0f ? (v < 1.0f ? v : 1.0f) : 0.0f) : v;
    return a ? static_cast<float>(static_cast<uint32_t>(r * alpha_steps(a) + 0.5f)) : r;
}
bool fmt_wide(abi::PipeFmt f); // colours with more range or precision than 8-bit normalized components
bool norm_wide_ok(); // the device has the normalized ones of them, GL_EXT_texture_snorm
bool fmt_is_sint(abi::PipeFmt f);
bool fmt_is_int(abi::PipeFmt f);
inline uint32_t fmt_words(abi::PipeFmt f) {
    switch (f) {
    case abi::PipeFmt::kR32G32B32A32Float: case abi::PipeFmt::kR32G32B32A32Uint: case abi::PipeFmt::kR32G32B32A32Sint: return 4u;
    case abi::PipeFmt::kR16G16B16A16Float: case abi::PipeFmt::kR16G16B16A16Uint: case abi::PipeFmt::kR16G16B16A16Sint:
    case abi::PipeFmt::kR16G16B16A16Unorm: case abi::PipeFmt::kR16G16B16A16Snorm: case abi::PipeFmt::kZ32FloatS8X24Uint: return 2u;
    default: return 1u;
    }
}
void color_load(abi::PipeFmt f, const uint32_t* p, float v[4]);
void color_store(abi::PipeFmt f, uint32_t* p, const float v[4]);
inline GLint ds_depth_bits(abi::PipeFmt f) {
    return f == abi::PipeFmt::kZ32FloatS8X24Uint ? 32 : f == abi::PipeFmt::kZ16Unorm ? 16 : 24;
}
DsTexel ds_load(abi::PipeFmt f, const uint32_t* p);
void ds_store(abi::PipeFmt f, uint32_t* p, const DsTexel& t);
// GL_DEPTH_STENCIL pixels with the depth and index transfer operations
void px_pack_ds(GLenum type, const DsTexel& t, void* dst, bool tex_image = false); // tex_image: no pixel transfer
DsTexel px_unpack_ds(GLenum type, const void* src);
uint32_t px_unpack_stencil(GLenum type, const void* src); // GL_STENCIL_INDEX pixel with the index transfer operations
GLenum base_internal_format(GLint internalformat);
bool generic_compressed(GLenum ifmt); // glTexImage stores these formats uncompressed
// Images in depth/stencil storage: GL_DEPTH_COMPONENT, GL_DEPTH_STENCIL and GL_STENCIL_INDEX, whose depth is unused
inline bool depth_base(GLenum base) { return base == GL_DEPTH_COMPONENT || base == GL_DEPTH_STENCIL || base == GL_STENCIL_INDEX; }
// Whether pixels of a format specify images of a base format; depth and depth/stencil data go into either
// depth base format (like Mesa's texture_formats_agree)
inline bool format_agrees(GLenum base, GLenum format) {
    return depth_base(base) == depth_base(format) && (base == GL_STENCIL_INDEX) == (format == GL_STENCIL_INDEX);
}
// Whether images of a base format can be read as format: each of the two parts of packed images too
inline bool read_agrees(GLenum base, GLenum format) {
    return depth_base(base) == depth_base(format) && (!depth_base(base) || base == GL_DEPTH_STENCIL || base == format);
}
inline abi::PipeFmt image_fmt(GLenum base, GLenum ifmt) { return depth_base(base) ? ds_fmt(ifmt) : color_fmt(ifmt); }
uint32_t px_texel(GLenum format, GLenum type, const void* src, GLenum base, bool ff);
void px_texels(GLenum format, GLenum type, const uint8_t* src, uint32_t n, GLenum base, bool ff, uint32_t* out);
// As px_texels into texels of a floating-point storage format
void px_texels_float(GLenum format, GLenum type, const uint8_t* src, uint32_t n, GLenum base, abi::PipeFmt fmt, uint32_t* out);
uint32_t px_index(GLenum type, const void* src);
// Float to integer state: toward zero, within the range of int
inline uint32_t int_bits(float f) {
    return static_cast<uint32_t>(f >= 2147483648.0f ? 0x7fffffff : f > -2147483648.0f ? static_cast<int32_t>(f) : f == f ? -0x7fffffff - 1 : 0);
}
// Integer images (gl_integer.cc), stored as RGBA of 8, 16 or 32 bits
uint32_t glsl_max_version(); // highest #version accepted
GLint glsl_texel_offset_limit(GLenum pname);
bool integer_ok();                // GL_EXT_texture_integer
bool rgb10_a2ui_ok();             // GL_ARB_texture_rgb10_a2ui
abi::PipeFmt int_fmt(GLenum ifmt); // storage, kNone unless an integer internal format
GLenum int_base(GLenum ifmt);      // base format, GL_NONE unless an integer internal format
GLenum plain_format(GLenum format); // pixel format without _INTEGER
inline bool int_pixels(GLenum format) { return plain_format(format) != format; }
void int_load(abi::PipeFmt f, const uint32_t* p, int64_t v[4]);
void px_texels_int(GLenum format, GLenum type, const uint8_t* src, uint32_t n, GLenum base, abi::PipeFmt fmt, uint32_t* out);
void px_pack_int(GLenum format, GLenum type, const int64_t v[4], void* dst);
// Pixel format and type that hold the texels of a colour format
void copy_transfer(abi::PipeFmt fmt, GLenum& format, GLenum& type);
bool fmt_class_ok(abi::PipeFmt a, abi::PipeFmt b); // both signed, both unsigned integers or neither
bool sub_format_ok(const GlTexture& t, GLenum format, GLenum type); // sub-image pixels fit the texture, sets the error
GlTexture* param_tex(GLenum target); // bound texture of a glTexParameter target
void glsl_init_image(uint32_t image, bool zs, uint32_t alpha, float depth = 1.0f, uint32_t stencil = 0u); // initial contents
// Sets the components in mask of a colour target to those of (0, 0, 0, 1) within the rectangle r
void glsl_fill_components(const GlImagePlace& at, abi::PipeFmt fmt, const uint32_t r[4], uint32_t mask);
// Rows of stored texels that reach the client without pixel transfer operations or conversion of each component
enum class PxRow : uint8_t { kNone, kBytes, kRed, kFloats, kHalves, kHalfFloats }; // kRed: the bytes of red, or red and green; kHalfFloats: stored halves to GL_FLOAT
PxRow px_row_kind(abi::PipeFmt fmt, GLenum base, GLenum format, GLenum type);
void px_row(PxRow kind, uint8_t* d, const uint32_t* s, uint32_t n, GLenum format, bool has_alpha);
void glsl_clear_color(uint32_t i, const uint32_t v[4]); // draw buffer i to values of its type, float unless integer
void pixels_draw(GLsizei w, GLsizei h, GLenum format, GLenum type, const void* pixels, bool store);

// Window-space rectangles of glDrawPixels, glCopyPixels and glBitmap; texels are A8R8G8B8 words, depth as
// 24-bit integers and stencil indices in the red channel.
// Pack pixel store and pixel transfer state at their initial values for the object's lifetime
struct PlainTransfer {
    uint32_t pack[4];
    float    scale[4], bias[4], dscale, dbias;
    int32_t  shift, offset;
    bool     map_c, map_s, swap;
    GLenum   clamp;
    PlainTransfer();
    ~PlainTransfer();
};
// GL_UNPACK_SWAP_BYTES off for the object's lifetime: images libGL packed itself are in host order (GL 2.1 section 4.3.3)
struct HostUnpack {
    bool swap;
    HostUnpack() : swap(ctx().unpack_swap) { ctx().unpack_swap = false; }
    ~HostUnpack() { ctx().unpack_swap = swap; }
};
// Mip levels above the base level reduced on the CPU through float images (3D textures)
void tex_gen_mips_cpu(GlTexture& t);
// Colour, depth or stencil rectangle of the read framebuffer without pixel transfer or pack state
void raw_read(GLint x, GLint y, GLsizei w, GLsizei h, GLenum format, GLenum type, void* dst);
void accum_clear(); // glClear(GL_ACCUM_BUFFER_BIT) of the window's accumulation buffer
// kRaw: colour image written with only the scissor and colour masks (glAccum GL_RETURN)
enum class PixDraw : uint32_t { kColor, kDepth, kStencil, kBitmap, kRaw, kDepthDirect }; // direct: no fragment operations
// Depth texels are 24-bit unorm, or floats for a float depth buffer
bool glsl_draw_image(PixDraw kind, const uint32_t* texels, uint32_t w, uint32_t h, float x0, float y0, float x1,
                     float y1, abi::PipeFmt fmt = kColorFmt);

// gl_sampler.cc: the sampling state a unit applies to a texture
const GlSampling& unit_sampling(const GlContext& g, uint32_t unit, const GlTexture& t);
bool sampling_set(GlSampling& s, GLenum pname, const float* v, bool rect, bool& ok);
uint32_t sampling_get(const GlSampling& s, GLenum pname, float* v); // number of values, 0 for other names
void clamp_levels(GlTexture& t);

// Reserves n names of a growable table whose entries start with `bool allocated`.
template <typename T> void gen_names(DynArray<T>& tab, GLsizei n, GLuint* out) {
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (!out) return;
    size_t s = 0;
    for (GLsizei i = 0; i < n; ++i) {
        while (s < tab.count && tab[s].allocated) ++s;
        if (s == tab.count && !tab.resize(s + 1u)) return set_err(GL_OUT_OF_MEMORY);
        tab[s] = T{};
        tab[s].allocated = true;
        out[i] = static_cast<GLuint>(++s);
    }
}

// Object of a name, created when bound first; nullptr for names not from Gen in the core profile
template <typename T> T* bind_name(DynArray<T>& tab, GLuint id, bool& first) {
    if (ctx().core && (id > tab.count || !tab[id - 1u].allocated)) return set_err(GL_INVALID_OPERATION), nullptr;
    if (id > tab.count && !tab.resize(id)) return set_err(GL_OUT_OF_MEMORY), nullptr;
    T& o = tab[id - 1u];
    if (!o.allocated) o = T{}, o.allocated = true;
    first = !o.created;
    o.created = true;
    return &o;
}

} // namespace glint
