// OpenGL client library internals shared by the context and the GLSL / programmable pipeline paths
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "gl/gl.h"
#include "abi/drm.h"
#include "abi/endian.h"
#include "common/math.h"
#include "common/ring_client.h"
#include "core/state.h"
#include "core/util/sw_tnl.h"
#include "core/pipe.h"

namespace glint {

struct GlslState;


using gpu::core::CullMode;
using gpu::core::ViewportState;
using gpu::core::util::ClipVertex;
using gpu::core::util::Mat4;
using gpu::core::util::ScreenTri;

inline uintptr_t gl_shm_va() {
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
    return 0x0000001018240000ULL;
#elif defined(__i386__)
    return 0x13E00000U;
#else
    return 0x10240000U;
#endif
}

constexpr size_t kMatrixStackDepth = 8;
constexpr size_t kMaxGlTextures    = 512;
constexpr size_t kMaxTexUnits      = 16; // GL_MAX_TEXTURE_IMAGE_UNITS; fixed function uses the first kMaxFfUnits
constexpr size_t kMaxFfUnits       = 4;
constexpr size_t kMaxGlBuffers     = 1024;
constexpr size_t kMaxGlLights      = 4;
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__)
constexpr size_t kGlShmBytes       = 65536u;
constexpr size_t kMaxBatchTris     = 256;
constexpr size_t kVboArenaBytes    = 16u * 1024u * 1024u;
#elif defined(__i386__)
constexpr size_t kGlShmBytes       = 65536u;
constexpr size_t kMaxBatchTris     = 256;
constexpr size_t kVboArenaBytes    = 12u * 1024u * 1024u;
#else
constexpr size_t kGlShmBytes       = 4096u;
constexpr size_t kMaxBatchTris     = 30;
constexpr size_t kVboArenaBytes    = 512u * 1024u;
#endif
constexpr size_t kGlCsBytes        = kGlShmBytes - 128u;
constexpr size_t kMaxDisplayLists  = 64;
constexpr size_t kDlBlockCount     = 64;
constexpr size_t kDlBlockOps       = 128;

struct GlBuffer {
    bool     allocated;
    uint8_t* ptr;
    size_t   size;
    GLenum   usage;
};

struct GlQuery {
    bool     allocated;
    bool     active;
    bool     ready;
    uint32_t samples;
};
constexpr size_t kMaxGlQueries = 16u;

struct GlTexture {
    bool     allocated;
    uint32_t gem_handle, width, height;
    GLenum   wrap_s, wrap_t, min_filter, mag_filter;
    uint8_t  tex_fmt; // 0=ARGB8888, 1=RGB565, 2=ARGB4444, 3=ARGB1555
    bool     has_mips;
    // Typed copy for the programmable pipeline (B8G8R8A8, full mip chain)
    uint32_t pipe_handle, pipe_levels, pipe_defined; // pipe_defined: bit per uploaded level
};

struct GlLight {
    bool  enabled;
    float pos[4];
    float eye_pos[4]; // position transformed by the modelview matrix at specification
    float amb[4];
    float diff[4];
    float spec[4];
};

struct GlMaterial {
    float amb[4];
    float diff[4];
    float emis[4];
    float shininess;
};

struct GlImmVert {
    float   x, y, z, r, g, b, a, u, v, u1, v1;
    uint8_t fog_f;
};

struct GlTexUnit {
    bool        tex_2d;
    uint32_t    bound_tex;
    GLenum      env_mode, combine_rgb, combine_alpha;
    float       rgb_scale;
    float       env_color[4];
    Mat4        tex_stack[kMatrixStackDepth];
    size_t      tex_top;
    bool        tex_non_ident;
    float       cur_u, cur_v;
    bool        va_uv_en;
    const void* va_uv_ptr;
    uint32_t    va_uv_vbo;
    GLint       va_uv_sz;
    GLsizei     va_uv_stride;
};

enum class DlOpKind : uint8_t {
    kBegin = 1, kEnd, kVertex3f, kColor4f, kNormal3f, kTexCoord2f,
    kEnable, kDisable, kTranslate, kRotate, kScale, kPushMat, kPopMat,
    kBindTex, kShadeModel,
};

struct DlOp {
    DlOpKind kind;
    GLenum   e0;
    float    f[4];
};

// Lists share a pool so a complex mesh can span blocks without reserving
// the worst-case mesh size for every list name.
struct DlBlock {
    DlBlock* next;
    size_t count;
    DlOp ops[kDlBlockOps];
};

struct DisplayList {
    bool allocated;
    DlBlock* first;
    DlBlock* last;
};

struct XformVert {
    float    cx, cy, cz, cw;
    float    r, g, b, a;
    float    u0, v0, u1, v1;
    uint8_t  outcode;
    uint8_t  fog_f;
};

struct GlFbo {
    bool     allocated;
    uint32_t color_tex;
};
constexpr size_t kMaxGlFbos = 16u;

struct GlContext {
    bool      ready;
    abi::IoRing ring;
    int32_t   drm_fd, shm_id;
    char*     shm_buf;
    char      driver[16];
    uint32_t  width, height, caps;
    uint32_t  bo[2];
    uint32_t  z_bo, cur_buf;
    bool      double_buf;

    // Error & queries
    GLenum    last_error;

    // Pipeline state
    ViewportState vp;
    uint32_t  clear_rgb;
    float     clear_color[4], clear_depth;
    uint16_t  clear_z16;
    bool      depth_test, depth_write, cull_en;
    bool      blend_en, blend_add, blend_mul, blend_mul2x, blend_srccol, blend_dsta, scissor_en, alpha_test;
    bool      color_sum_en;
    bool      lighting_en, color_mat_en, normalize_en, rescale_norm_en, fog_en, stencil_test;
    bool      multisample_en, sample_cov_en, sample_cov_inv, z_is_24s8;
    bool      front_ccw, color_mask_all;
    GLenum    depth_func, alpha_func, shade_model, poly_mode, blend_eq, color_ctrl;
    GLenum    stencil_func, stencil_sfail, stencil_zfail, stencil_zpass;
    uint8_t   stencil_ref, stencil_mask, stencil_writemask, clear_stencil;
    uint32_t  clear_z24;
    GLenum    blend_src_rgb, blend_dst_rgb, blend_src_a, blend_dst_a;
    GLenum    fog_coord_src;
    float     alpha_ref, point_size, point_size_min, point_size_max, point_fade_thresh, line_width, sample_cov_val;
    float     point_atten[3];
    float     blend_color[4];
    float     cur_sec_r, cur_sec_g, cur_sec_b;
    float     cur_fog_coord;
    GlQuery   queries[kMaxGlQueries];
    uint32_t  active_query;
    uint32_t  sc_x, sc_y, sc_w, sc_h;
    bool      scissor_dirty, state_dirty, alpha_dirty, fog_dirty, stencil_dirty;
    CullMode  cull_mode;
    uint32_t  active_tex_unit, client_tex_unit;
    uint32_t  bound_vbo, bound_ibo, active_prog, bound_fbo;
    GlFbo     fbos[kMaxGlFbos];
    GlTexUnit tex_units[kMaxTexUnits];

    // Lighting, material & fog
    GlLight    lights[kMaxGlLights];
    GlMaterial mat;
    float      light_model_amb[4];
    GLenum     fog_mode;
    float      fog_start, fog_end, fog_density;
    float      fog_color[4];

    // Matrix stacks
    GLenum    mat_mode;
    Mat4      mv_stack[kMatrixStackDepth];
    Mat4      proj_stack[kMatrixStackDepth];
    size_t    mv_top, proj_top;
    Mat4      mvp_cached;
    bool      mvp_dirty;

    // Textures, VBOs, GLSL
    GlTexture textures[kMaxGlTextures];
    GlBuffer  buffers[kMaxGlBuffers];
    GlslState* glsl;      // GLSL objects and programmable pipeline state, nullptr without kDrmCapPipe
    abi::PipeCaps pipe_caps;

    // Generic vertex attributes (GL 2.0)
    struct GlAttrib {
        bool        enabled, normalized;
        GLint       size;
        GLenum      type;
        GLsizei     stride;
        const void* ptr;
        uint32_t    vbo;
    };
    GlAttrib  attribs[gpu::pipe::kMaxAttribs];
    float     attr_cur[gpu::pipe::kMaxAttribs][4];
    uint8_t   color_mask;     // RGBA write mask bits
    GLenum    cull_face;      // GL_FRONT, GL_BACK, GL_FRONT_AND_BACK
    bool      prog_point_size; // GL_VERTEX_PROGRAM_POINT_SIZE

    // Command stream builder
    uint8_t   cs[kGlCsBytes];
    size_t    cs_pos;
    uint32_t  submissions;

    // Batched screen-space triangles (pass 0 + multitexture pass 1 + float-native WARP)
    ScreenTri         tri_batch[kMaxBatchTris];
    size_t            tri_count;
    bool              batch_tex;
    uint32_t          batch_tex_gem;
    ScreenTri         tri_batch1[kMaxBatchTris];
    size_t            tri_count1;
    uint32_t          batch_tex1_gem;
    bool              in_pass1;
    abi::GpuWarpVtx2F warp_batch[kMaxBatchTris * 3u];
    size_t            warp_tri_count;
    bool              warp_batch_dual;
    uint32_t          warp_tex0_gem;
    uint32_t          warp_tex1_gem;

    // Immediate-mode state
    bool      in_begin;
    GLenum    begin_mode;
    float     cur_r, cur_g, cur_b, cur_a;
    float     cur_nx, cur_ny, cur_nz;
    GlImmVert imm_verts[4];
    GlImmVert first_vert;
    XformVert imm_xv[4];
    XformVert first_xv;
    size_t    imm_cnt, strip_idx;

    // Vertex array pointers
    bool        va_pos_en, va_col_en, va_norm_en;
    const void* va_pos_ptr;
    const void* va_col_ptr;
    const void* va_norm_ptr;
    uint32_t    va_pos_vbo, va_col_vbo, va_norm_vbo;
    GLint       va_pos_sz, va_col_sz;
    GLenum      va_pos_type, va_col_type, va_norm_type;
    GLsizei     va_pos_stride, va_col_stride, va_norm_stride;

    // Display list recording state
    uint32_t  rec_list_id;
    bool      rec_exec, rec_failed;
    DisplayList recording;
    DlBlock*  free_blocks;
    size_t    blocks_used;
};

// Keep large pools in .bss so user ELF binaries stay compact.
extern uint8_t g_gl_storage[];
inline GlContext& ctx() { return *reinterpret_cast<GlContext*>(g_gl_storage); }
extern uint8_t g_vbo_arena[];

void set_err(GLenum e);
bool drm_call(const abi::DrmReq& req, abi::DrmResp* resp_out);
bool drm_submit_cs(const uint8_t* cs, size_t cs_bytes);
void flush_cs();
void cs_reserve(size_t bytes);
void cs_push(uint32_t v);
void flush_tris();
const Mat4& get_mvp();

inline uint32_t active_color_bo(const GlContext& g) {
    if (g.bound_fbo > 0u && g.bound_fbo <= kMaxGlFbos && g.fbos[g.bound_fbo - 1u].allocated) {
        const uint32_t t = g.fbos[g.bound_fbo - 1u].color_tex;
        if (t > 0u && t <= kMaxGlTextures && g.textures[t - 1u].gem_handle != 0u) {
            return g.textures[t - 1u].gem_handle;
        }
    }
    return g.bo[g.cur_buf];
}

inline uint32_t active_fb_width(const GlContext& g) {
    if (g.bound_fbo > 0u && g.bound_fbo <= kMaxGlFbos && g.fbos[g.bound_fbo - 1u].allocated) {
        const uint32_t t = g.fbos[g.bound_fbo - 1u].color_tex;
        if (t > 0u && t <= kMaxGlTextures && g.textures[t - 1u].width > 0u) {
            return g.textures[t - 1u].width;
        }
    }
    return g.width;
}

inline uint32_t active_fb_height(const GlContext& g) {
    if (g.bound_fbo > 0u && g.bound_fbo <= kMaxGlFbos && g.fbos[g.bound_fbo - 1u].allocated) {
        const uint32_t t = g.fbos[g.bound_fbo - 1u].color_tex;
        if (t > 0u && t <= kMaxGlTextures && g.textures[t - 1u].height > 0u) {
            return g.textures[t - 1u].height;
        }
    }
    return g.height;
}

inline uint8_t* cs_buf() {
    GlContext& g = ctx();
    return g.shm_buf ? reinterpret_cast<uint8_t*>(g.shm_buf + sizeof(abi::DrmReq)) : g.cs;
}

// GLSL programs on the programmable pipeline (gl_glsl.cc)
bool glsl_init();
void glsl_shutdown();
bool glsl_active();
void glsl_draw_arrays(GLenum mode, GLint first, GLsizei count);
void glsl_draw_elements(GLenum mode, GLsizei count, GLenum type, const void* indices);
void glsl_imm_begin(GLenum mode);
void glsl_imm_vertex(float x, float y, float z, float w);
void glsl_imm_end();
void glsl_tex_image(GlTexture& t, uint32_t level, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t img_w,
                    GLenum format, GLenum type, const void* pixels, bool define);
void glsl_tex_delete(GlTexture& t);
void glsl_buffer_changed(uint32_t id);
void glsl_buffer_deleted(uint32_t id);
void glsl_fbo_sync(uint32_t color_tex);
bool glsl_clear(GLbitfield mask);
void glsl_vertex_attrib(GLuint index);
bool glsl_get_integer(GLenum pname, GLint* params);
uint32_t argb_texel(GLenum format, GLenum type, const void* pixels, size_t idx);

} // namespace glint
