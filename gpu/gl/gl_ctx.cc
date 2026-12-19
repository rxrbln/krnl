// OpenGL 1.3 client context, state machine, and DRM command submission
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"
#include "core/util/bc.h"
#include "core/mem.h"
#include "core/util/sw_fmt.h"
#include "core/vec.h"

extern "C" [[gnu::weak]] char* getenv(const char* name);

namespace glint {

alignas(GlContext) uint8_t g_gl_storage[sizeof(GlContext)];

// Heap-owned so no exit-time destructor is needed; both outlive context re-creation.
gpu::Vec<DisplayList>* g_dlists = nullptr;
DlBlock* g_dl_free = nullptr;

void set_err(GLenum e, const char* where) {
    GlContext& g = ctx();
    if (g.lost) e = GL_CONTEXT_LOST;
    if (g.last_error == GL_NO_ERROR || (g.no_error && e == GL_OUT_OF_MEMORY)) g.last_error = e;
    if (g.debug_output) debug_error(e, where);
}

uint8_t clamp_u8(float f) {
    if (f <= 0.0f) return 0u;
    if (f >= 1.0f) return 255u;
    return static_cast<uint8_t>(f * 255.0f + 0.5f);
}

float clamp01(float f) {
    if (f < 0.0f) return 0.0f;
    if (f > 1.0f) return 1.0f;
    return f;
}

void release_list(DisplayList& dl) {
    for (DlBlock* b = dl.first; b; b = b->next) {
        for (size_t i = 0; i < b->count; ++i) {
            DlOp& op = b->ops[i];
            if (!op.blob) continue;
            if (op.kind == DlOpKind::kDrawList) release_list(*static_cast<DisplayList*>(op.blob));
            if (op.kind == DlOpKind::kBegin && ctx().ready) gem_close(static_cast<DlMesh*>(op.blob)->handle);
            usr::free(op.blob);
            op.blob = nullptr;
        }
    }
    if (dl.first) {
        dl.last->next = g_dl_free;
        g_dl_free = dl.first;
    }
    dl = {};
}

DisplayList* dlist(GLuint list) {
    return (g_dlists && list > 0u && list <= g_dlists->size()) ? &(*g_dlists)[list - 1u] : nullptr;
}

// Grows the name table to hold `count` names.
bool dlists_reserve(size_t count) {
    if (!g_dlists && !(g_dlists = gpu::make<gpu::Vec<DisplayList>>())) return false;
    return count <= g_dlists->size() || g_dlists->resize(count);
}

bool dl_record(const DlOp& op) {
    GlContext& g = ctx();
    if (!g.rec_list_id) return false;
    if (g.rec_failed) return !g.rec_exec;
    DisplayList& dl = g.recording;
    if (!dl.last || dl.last->count == kDlBlockOps) {
        DlBlock* block = g_dl_free;
        if (block) {
            g_dl_free = block->next;
        } else if (!(block = static_cast<DlBlock*>(usr::malloc(sizeof(DlBlock))))) {
            g.rec_failed = true;
            set_err(GL_OUT_OF_MEMORY);
            return !g.rec_exec;
        }
        block->count = 0;
        block->next = nullptr;
        if (dl.last) dl.last->next = block;
        else dl.first = block;
        dl.last = block;
    }
    dl.last->ops[dl.last->count++] = op;
    return !g.rec_exec;
}

bool dl_record_call(DlCall* call) {
    GlContext& g = ctx();
    if (!call && !g.rec_failed) {
        set_err(GL_OUT_OF_MEMORY);
        g.rec_failed = true;
    }
    if (!call || g.rec_failed) {
        if (call) usr::free(call);
        return !g.rec_exec;
    }
    const bool only = dl_record(DlOp{DlOpKind::kCall, 0u, {}, 0u, call});
    if (g.rec_failed) usr::free(call);
    return only;
}

// Vertex-array draws compile to Begin/ArrayElement/End in a nested list: the arrays are read now (GL 2.1
// section 5.4); the nested list runs as one command that is illegal inside Begin/End.
bool dl_compile_draw(GLenum mode, GLsizei count, const GLint* first, GLenum type, const uint8_t* indices) {
    GlContext& g = ctx();
    if (!g.rec_list_id) return false;
    if (g.rec_failed) return !g.rec_exec;
    auto* sub = static_cast<DisplayList*>(usr::malloc(sizeof(DisplayList)));
    if (!sub) {
        g.rec_failed = true;
        set_err(GL_OUT_OF_MEMORY);
        return !g.rec_exec;
    }
    const DisplayList outer = g.recording;
    const bool exec = g.rec_exec;
    g.recording = {true, nullptr, nullptr}, g.rec_exec = false;
    glBegin(mode);
    for (GLsizei i = 0; i < count; ++i) {
        GLint idx = first ? *first + i : 0;
        if (!first && type == GL_UNSIGNED_BYTE) idx = indices[i];
        else if (!first && type == GL_UNSIGNED_SHORT) { uint16_t v; __builtin_memcpy(&v, indices + 2 * i, 2); idx = v; }
        else if (!first) { uint32_t v; __builtin_memcpy(&v, indices + 4 * i, 4); idx = static_cast<GLint>(v); }
        array_element(idx + (first ? 0 : g.base_vertex));
    }
    glEnd();
    *sub = g.recording;
    g.recording = outer, g.rec_exec = exec;
    if (!dl_record(DlOp{DlOpKind::kDrawList, mode, {}, 0u, sub}) && (g.rec_failed || !exec)) {
        release_list(*sub);
        usr::free(sub);
    }
    return !exec;
}

void emit_state_if_dirty() {
    GlContext& g = ctx();
    if (g.scissor_dirty) {
        cs_reserve(20u);
        cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dSetScissor, 5u));
        cs_push(g.sc_x);
        cs_push(g.sc_y);
        cs_push(g.sc_w);
        cs_push(g.sc_h);
        g.scissor_dirty = false;
    }
    if (g.alpha_dirty) {
        cs_reserve(12u);
        uint32_t af = 4u; // GL_GREATER
        switch (g.alpha_func) {
            case GL_NEVER:    af = 0u; break;
            case GL_LESS:     af = 1u; break;
            case GL_EQUAL:    af = 2u; break;
            case GL_LEQUAL:   af = 3u; break;
            case GL_GREATER:  af = 4u; break;
            case GL_NOTEQUAL: af = 5u; break;
            case GL_GEQUAL:   af = 6u; break;
            case GL_ALWAYS:   af = 7u; break;
            default:          af = 4u; break;
        }
        cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dSetAlphaFunc, 3u));
        cs_push(af);
        cs_push(static_cast<uint32_t>(clamp_u8(g.alpha_ref)));
        g.alpha_dirty = false;
    }
    if (g.fog_dirty) {
        cs_reserve(12u);
        const uint32_t frgb = (static_cast<uint32_t>(clamp_u8(g.fog_color[0])) << 16) |
                              (static_cast<uint32_t>(clamp_u8(g.fog_color[1])) << 8) |
                              static_cast<uint32_t>(clamp_u8(g.fog_color[2]));
        cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dSetFog, 3u));
        cs_push(g.fog_en ? 1u : 0u);
        cs_push(frgb);
        g.fog_dirty = false;
    }
    if (g.stencil_dirty) {
        cs_reserve(32u);
        auto map_func = [](GLenum f) -> uint32_t {
            switch (f) {
                case GL_NEVER:    return 0u;
                case GL_LESS:     return 1u;
                case GL_EQUAL:    return 2u;
                case GL_LEQUAL:   return 3u;
                case GL_GREATER:  return 4u;
                case GL_NOTEQUAL: return 5u;
                case GL_GEQUAL:   return 6u;
                default:          return 7u; // GL_ALWAYS
            }
        };
        auto map_op = [](GLenum o) -> uint32_t {
            switch (o) {
                case GL_ZERO:    return 1u;
                case GL_REPLACE: return 2u;
                case GL_INCR:    return 3u;
                case GL_DECR:    return 4u;
                case GL_INVERT:  return 5u;
                default:         return 0u; // GL_KEEP
            }
        };
        cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dSetStencil, 8u));
        cs_push(map_func(g.stencil_func));
        cs_push(static_cast<uint32_t>(g.stencil_ref));
        cs_push(static_cast<uint32_t>(g.stencil_mask));
        cs_push(static_cast<uint32_t>(g.stencil_writemask));
        cs_push(map_op(g.stencil_sfail));
        cs_push(map_op(g.stencil_zfail));
        cs_push(map_op(g.stencil_zpass));
        g.stencil_dirty = false;
    }
    if (!g.state_dirty) return;
    cs_reserve(12u);
    uint32_t fl = 0u;
    const uint32_t zbo = active_zs_bo(g);
    if (g.depth_test && zbo != 0u && active_has_depth(g)) fl |= abi::k3dStateDepthTest;
    if (g.depth_write && zbo != 0u && active_has_depth(g)) fl |= abi::k3dStateDepthWrite;
    if (g.stencil_test && active_zs_24s8(g) && active_has_stencil(g)) fl |= abi::k3dStateStencilTest;
    if (!g.color_mask_all) fl |= abi::k3dStateNoColorWrite;
    if (g.blend[0].en) fl |= abi::k3dStateBlend;
    if (g.blend[0].en && g.blend_add) fl |= abi::k3dStateBlendAdd;
    if (g.blend[0].en && g.blend_mul) fl |= abi::k3dStateBlendMul;
    if (g.blend[0].en && g.blend_mul2x) fl |= abi::k3dStateBlendMul2x;
    if (g.blend[0].en && g.blend_srccol) fl |= abi::k3dStateBlendSrcCol;
    if (g.blend[0].en && g.blend_dsta) fl |= abi::k3dStateBlendDstA;
    if (g.scissor_en) fl |= abi::k3dStateScissor;
    if (g.depth_func == GL_LEQUAL)   fl |= abi::k3dStateDepthLeq;
    else if (g.depth_func == GL_ALWAYS)   fl |= abi::k3dStateDepthAlways;
    else if (g.depth_func == GL_GEQUAL)   fl |= abi::k3dStateDepthGeq;
    else if (g.depth_func == GL_GREATER)  fl |= abi::k3dStateDepthGt;
    else if (g.depth_func == GL_EQUAL)    fl |= abi::k3dStateDepthEq;
    else if (g.depth_func == GL_NOTEQUAL) fl |= abi::k3dStateDepthNeq;
    if (g.alpha_test) fl |= abi::k3dStateAlphaTest;
    if (g.color_sum_en) fl |= abi::k3dStateColorSum;
    const GlTexUnit& tu = g.tex_units[g.in_pass1 ? 1u : 0u];
    const GlTexture* txp = tu.tex_en[kTgt2D] ? find_tex(g, tu.bound[kTgt2D]) : nullptr;
    if (txp) {
        const GlTexture& tx = *txp;
        if (tx.mag_filter == GL_LINEAR || tx.min_filter == GL_LINEAR ||
            tx.min_filter == GL_LINEAR_MIPMAP_NEAREST || tx.min_filter == GL_LINEAR_MIPMAP_LINEAR) {
            fl |= abi::k3dStateTexFilterLin;
        }
        if (tx.wrap_s == GL_CLAMP_TO_EDGE || tx.wrap_s == GL_CLAMP) fl |= abi::k3dStateTexClampU;
        if (tx.wrap_t == GL_CLAMP_TO_EDGE || tx.wrap_t == GL_CLAMP) fl |= abi::k3dStateTexClampV;
        if (tx.wrap_s == GL_MIRRORED_REPEAT) fl |= abi::k3dStateTexMirrorU;
        if (tx.wrap_t == GL_MIRRORED_REPEAT) fl |= abi::k3dStateTexMirrorV;
        if (tu.env_mode == GL_ADD) fl |= abi::k3dStateTexAdd;
        if (tu.rgb_scale >= 1.9f) fl |= abi::k3dStateTexMod2x;
        if (tx.has_mips && (tx.min_filter == GL_NEAREST_MIPMAP_NEAREST || tx.min_filter == GL_LINEAR_MIPMAP_NEAREST ||
                            tx.min_filter == GL_NEAREST_MIPMAP_LINEAR  || tx.min_filter == GL_LINEAR_MIPMAP_LINEAR)) {
            fl |= abi::k3dStateTexMipmap;
        }
    }
    cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dSetState, 3u));
    cs_push(zbo);
    cs_push(fl);
    g.state_dirty = false;
}

inline bool tex_hw_ok(size_t u) {
    const GlContext& g = ctx();
    const GlTexture* txp = find_tex(g, g.tex_units[u].bound[kTgt2D]);
    if (!txp) return false;
    const GlTexture& tx = *txp;
    if (g.caps & abi::kDrmCapTexAny) return true;
    return tx.width >= 8u && tx.height >= 8u &&
           (tx.width & (tx.width - 1u)) == 0u && (tx.height & (tx.height - 1u)) == 0u &&
           tx.wrap_s != GL_MIRRORED_REPEAT && tx.wrap_t != GL_MIRRORED_REPEAT;
}

inline uint32_t build_tex1_flags() {
    const GlContext& g = ctx();
    uint32_t t1fl = 0u;
    const GlTexUnit& tu1 = g.tex_units[1];
    const GLenum op1 = (tu1.env_mode == GL_COMBINE) ? tu1.combine_rgb : tu1.env_mode;
    if (op1 == GL_DECAL) t1fl |= abi::kDualTex1Decal;
    else if (op1 == GL_ADD || op1 == GL_ADD_SIGNED) t1fl |= abi::kDualTex1Add;
    else if (tu1.rgb_scale >= 1.9f) t1fl |= abi::kDualTex1Mod2x;
    if (const GlTexture* tx1p = find_tex(g, tu1.bound[kTgt2D])) {
        const GlTexture& tx1 = *tx1p;
        if (tx1.mag_filter == GL_LINEAR || tx1.min_filter == GL_LINEAR ||
            tx1.min_filter == GL_LINEAR_MIPMAP_NEAREST || tx1.min_filter == GL_LINEAR_MIPMAP_LINEAR) {
            t1fl |= abi::kDualTex1FilterLin;
        }
        if (tx1.wrap_s == GL_CLAMP_TO_EDGE || tx1.wrap_s == GL_CLAMP) t1fl |= abi::kDualTex1ClampU;
        if (tx1.wrap_t == GL_CLAMP_TO_EDGE || tx1.wrap_t == GL_CLAMP) t1fl |= abi::kDualTex1ClampV;
        if (tx1.has_mips && (tx1.min_filter == GL_NEAREST_MIPMAP_NEAREST || tx1.min_filter == GL_LINEAR_MIPMAP_NEAREST ||
                             tx1.min_filter == GL_NEAREST_MIPMAP_LINEAR  || tx1.min_filter == GL_LINEAR_MIPMAP_LINEAR)) {
            t1fl |= abi::kDualTex1Mipmap;
        }
    }
    return t1fl;
}

void flush_tris() {
    GlContext& g = ctx();
    // Nothing renders into an incomplete framebuffer object
    if (g.bound_fbo && g.dfb.status != GL_FRAMEBUFFER_COMPLETE) {
        g.warp_tri_count = g.tri_count = g.tri_count1 = 0u;
        return;
    }
    if (g.warp_tri_count > 0u) {
        emit_state_if_dirty();
        const uint32_t target = active_color_bo(g);
        if (g.warp_batch_dual) {
            const uint32_t t1fl = build_tex1_flags();
            const size_t words = 6u + g.warp_tri_count * 30u;
            cs_reserve(words * 4u);
            cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dDrawDualTexTrisF, static_cast<uint16_t>(words)));
            cs_push(target);
            cs_push(g.warp_tex0_gem);
            cs_push(g.warp_tex1_gem);
            cs_push(t1fl);
            cs_push(static_cast<uint32_t>(g.warp_tri_count));
            auto* dst = reinterpret_cast<uint32_t*>(cs_buf() + g.cs_pos);
            const auto* src = reinterpret_cast<const uint32_t*>(g.warp_batch);
            const size_t n32 = g.warp_tri_count * 30u;
            for (size_t i = 0; i < n32; ++i) dst[i] = src[i];
            g.cs_pos += n32 * 4u;
        } else {
            const size_t words = 4u + g.warp_tri_count * 24u;
            cs_reserve(words * 4u);
            cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dDrawTexTrisF, static_cast<uint16_t>(words)));
            cs_push(target);
            cs_push(g.warp_tex0_gem);
            cs_push(static_cast<uint32_t>(g.warp_tri_count));
            auto* dst = reinterpret_cast<abi::GpuWarpVtx1F*>(cs_buf() + g.cs_pos);
            const size_t nv = g.warp_tri_count * 3u;
            for (size_t i = 0; i < nv; ++i) {
                const auto& s = g.warp_batch[i];
                dst[i] = abi::GpuWarpVtx1F{s.x, s.y, s.z, s.rhw, s.color, s.specular, s.u0, s.v0};
            }
            g.cs_pos += nv * sizeof(abi::GpuWarpVtx1F);
        }
        g.warp_tri_count = 0u;
        g.warp_batch_dual = false;
        g.warp_tex0_gem = 0u;
        g.warp_tex1_gem = 0u;
    }
    if (g.tri_count == 0u) return;
    emit_state_if_dirty();
    const uint32_t target = active_color_bo(g);
    bool can_dual = g.batch_tex && g.batch_tex_gem != 0u &&
                    g.tri_count1 == g.tri_count && g.batch_tex1_gem != 0u &&
                    (g.caps & abi::kDrmCapDualTex) != 0u &&
                    tex_hw_ok(0u) && tex_hw_ok(1u);
    if (can_dual) {
        // Single-pass hardware Dual-TMU multitexture (Matrox G400/G450/G550 WARP T2GZA)
        const uint32_t t1fl = build_tex1_flags();
        const size_t words = 6u + g.tri_count * 27u;
        cs_reserve(words * 4u);
        cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dDrawDualTexTrisZ, static_cast<uint16_t>(words)));
        cs_push(target);
        cs_push(g.batch_tex_gem);
        cs_push(g.batch_tex1_gem);
        cs_push(t1fl);
        cs_push(static_cast<uint32_t>(g.tri_count));
        for (size_t i = 0; i < g.tri_count; ++i) {
            for (int k = 0; k < 3; ++k) {
                const auto& v0 = g.tri_batch[i].v[k];
                const auto& v1 = g.tri_batch1[i].v[k];
                cs_push(static_cast<uint32_t>(v0.x));
                cs_push(static_cast<uint32_t>(v0.y));
                cs_push(static_cast<uint32_t>(v0.z16));
                cs_push(v0.rgb);
                cs_push(static_cast<uint32_t>(v0.u16));
                cs_push(static_cast<uint32_t>(v0.v16));
                cs_push(static_cast<uint32_t>(v0.q16));
                cs_push(static_cast<uint32_t>(v1.u16));
                cs_push(static_cast<uint32_t>(v1.v16));
            }
        }
        g.tri_count = 0u;
        g.tri_count1 = 0u;
        g.batch_tex1_gem = 0u;
        return;
    }
    if (g.batch_tex && g.batch_tex_gem != 0u) {
        const size_t words = 4u + g.tri_count * 21u;
        cs_reserve(words * 4u);
        cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dDrawTexTrisZ, static_cast<uint16_t>(words)));
        cs_push(target);
        cs_push(g.batch_tex_gem);
        cs_push(static_cast<uint32_t>(g.tri_count));
        for (size_t i = 0; i < g.tri_count; ++i) {
            for (int k = 0; k < 3; ++k) {
                const auto& v = g.tri_batch[i].v[k];
                cs_push(static_cast<uint32_t>(v.x));
                cs_push(static_cast<uint32_t>(v.y));
                cs_push(static_cast<uint32_t>(v.z16));
                cs_push(v.rgb);
                cs_push(static_cast<uint32_t>(v.u16));
                cs_push(static_cast<uint32_t>(v.v16));
                cs_push(static_cast<uint32_t>(v.q16));
            }
        }
    } else {
        const size_t words = 3u + g.tri_count * 12u;
        cs_reserve(words * 4u);
        cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dDrawTrisZ, static_cast<uint16_t>(words)));
        cs_push(target);
        cs_push(static_cast<uint32_t>(g.tri_count));
        for (size_t i = 0; i < g.tri_count; ++i) {
            for (int k = 0; k < 3; ++k) {
                const auto& v = g.tri_batch[i].v[k];
                cs_push(static_cast<uint32_t>(v.x));
                cs_push(static_cast<uint32_t>(v.y));
                cs_push(static_cast<uint32_t>(v.z16));
                cs_push(v.rgb);
            }
        }
    }
    g.tri_count = 0u;

    // Flush batched GL 1.3 multitexture pass 1 (lightmap / detail) in one command.
    if (g.tri_count1 > 0u && g.batch_tex1_gem != 0u) {
        const bool saved_blend = g.blend[0].en, saved_add = g.blend_add, saved_mul = g.blend_mul;
        const bool saved_mul2x = g.blend_mul2x, saved_srccol = g.blend_srccol, saved_dsta = g.blend_dsta;
        const bool saved_zw = g.depth_write;
        const GLenum saved_df = g.depth_func;
        const GLenum op1 = (g.tex_units[1].env_mode == GL_COMBINE) ? g.tex_units[1].combine_rgb : g.tex_units[1].env_mode;
        g.blend[0].en = true;
        g.blend_add = (op1 == GL_ADD || op1 == GL_ADD_SIGNED);
        g.blend_mul2x = (!g.blend_add && op1 == GL_MODULATE && g.tex_units[1].rgb_scale >= 1.9f);
        g.blend_mul = (!g.blend_add && (op1 == GL_MODULATE || op1 == GL_DOT3_RGB || op1 == GL_DOT3_RGBA));
        g.blend_srccol = false;
        g.blend_dsta = false;
        g.depth_write = false;
        g.depth_func = GL_LEQUAL;
        g.in_pass1 = true;
        g.state_dirty = true;
        emit_state_if_dirty();

        const size_t words = 4u + g.tri_count1 * 21u;
        cs_reserve(words * 4u);
        cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dDrawTexTrisZ, static_cast<uint16_t>(words)));
        cs_push(target);
        cs_push(g.batch_tex1_gem);
        cs_push(static_cast<uint32_t>(g.tri_count1));
        for (size_t i = 0; i < g.tri_count1; ++i) {
            for (int k = 0; k < 3; ++k) {
                const auto& v = g.tri_batch1[i].v[k];
                cs_push(static_cast<uint32_t>(v.x));
                cs_push(static_cast<uint32_t>(v.y));
                cs_push(static_cast<uint32_t>(v.z16));
                cs_push(v.rgb);
                cs_push(static_cast<uint32_t>(v.u16));
                cs_push(static_cast<uint32_t>(v.v16));
                cs_push(static_cast<uint32_t>(v.q16));
            }
        }
        g.tri_count1 = 0u;
        g.batch_tex1_gem = 0u;

        g.blend[0].en = saved_blend; g.blend_add = saved_add; g.blend_mul = saved_mul;
        g.blend_mul2x = saved_mul2x; g.blend_srccol = saved_srccol; g.blend_dsta = saved_dsta;
        g.depth_write = saved_zw; g.depth_func = saved_df;
        g.in_pass1 = false;
        g.state_dirty = true;
    }
}

// Texture matrices exist for the GL_MAX_TEXTURE_COORDS coordinate units only (GL 2.1 section 2.11.2)
bool tex_matrix_ok() {
    const GlContext& g = ctx();
    if (g.mat_mode != GL_TEXTURE || g.active_tex_unit < kMaxTexCoords) return true;
    set_err(GL_INVALID_OPERATION);
    return false;
}

// Program matrix index of a GL_MATRIXi_ARB mode, -1 for other modes
int prog_matrix(GLenum mode) {
    return mode >= GL_MATRIX0_ARB && mode < GL_MATRIX0_ARB + kMaxProgramMatrices ? static_cast<int>(mode - GL_MATRIX0_ARB)
                                                                               : -1;
}

// State group of the current matrix stack
static uint32_t mat_group() {
    const GlContext& g = ctx();
    return g.mat_mode == GL_PROJECTION ? kSgMatProj : g.mat_mode == GL_TEXTURE ? kSgMatTex
         : prog_matrix(g.mat_mode) >= 0 ? kSgArb : kSgMatMv;
}

Mat4& cur_matrix() {
    state_changed(mat_group());
    GlContext& g = ctx();
    if (g.mat_mode == GL_PROJECTION) return g.proj_stack[g.proj_top];
    if (const int i = prog_matrix(g.mat_mode); i >= 0) return g.prog_stack[i][g.prog_top[i]];
    if (g.mat_mode == GL_TEXTURE) {
        GlTexUnit& tu = g.tex_units[g.active_tex_unit];
        tu.tex_non_ident = true;
        return tu.tex_stack[tu.tex_top];
    }
    return g.mv_stack[g.mv_top];
}

const Mat4& get_mvp() {
    GlContext& g = ctx();
    if (g.mvp_dirty) {
        g.mvp_cached = gpu::core::util::mat4_mul(g.proj_stack[g.proj_top], g.mv_stack[g.mv_top]);
        g.mvp_dirty = false;
    }
    return g.mvp_cached;
}

uint32_t unit_tex_gem(size_t unit) {
    GlContext& g = ctx();
    if (unit >= kMaxTexUnits) return 0u;
    const GlTexUnit& tu = g.tex_units[unit];
    const GlTexture* tp = tu.tex_en[kTgt2D] ? find_tex(g, tu.bound[kTgt2D]) : nullptr;
    return tp ? tp->gem_handle : 0u;
}

void push_screen_tri_raw(const ScreenTri& tri, bool use_tex, uint32_t tgem) {
    GlContext& g = ctx();
    if (g.tri_count > 0u && (g.batch_tex != use_tex || g.batch_tex_gem != tgem || g.tri_count >= kMaxBatchTris)) {
        flush_tris();
    }
    g.batch_tex = use_tex;
    g.batch_tex_gem = tgem;
    g.tri_batch[g.tri_count++] = tri;
}

// Evaluate GL 1.1/1.2/1.3 lighting, fog, and per-unit texture matrices on a model-space vertex.
GlImmVert shade_vertex(float x, float y, float z, float r, float g_c, float b, float a,
                       float nx, float ny, float nz, float u0, float v0, float u1, float v1) {
    GlContext& g = ctx();
    uint8_t fog_f = 255u;
    if (g.lighting_en || g.fog_en) {
        const Mat4& mv = g.mv_stack[g.mv_top];
        const float ex = mv.m[0] * x + mv.m[4] * y + mv.m[8]  * z + mv.m[12];
        const float ey = mv.m[1] * x + mv.m[5] * y + mv.m[9]  * z + mv.m[13];
        const float ez = mv.m[2] * x + mv.m[6] * y + mv.m[10] * z + mv.m[14];

        if (g.lighting_en) {
            const float enx = mv.m[0] * nx + mv.m[4] * ny + mv.m[8]  * nz;
            const float eny = mv.m[1] * nx + mv.m[5] * ny + mv.m[9]  * nz;
            const float enz = mv.m[2] * nx + mv.m[6] * ny + mv.m[10] * nz;
            const float nlen = usr::sqrtf(enx * enx + eny * eny + enz * enz);
            const float invn = (nlen > 1e-5f) ? (1.0f / nlen) : 1.0f;
            const float nnx = enx * invn, nny = eny * invn, nnz = enz * invn;

            const bool cm_amb = g.color_mat_en &&
                (g.color_mat_mode == GL_AMBIENT || g.color_mat_mode == GL_AMBIENT_AND_DIFFUSE);
            const bool cm_diff = g.color_mat_en &&
                (g.color_mat_mode == GL_DIFFUSE || g.color_mat_mode == GL_AMBIENT_AND_DIFFUSE);
            const bool cm_emis = g.color_mat_en && (g.color_mat_mode == GL_EMISSION);
            const float ma[3] = {cm_amb ? r : g.mat.amb[0],
                                 cm_amb ? g_c : g.mat.amb[1],
                                 cm_amb ? b : g.mat.amb[2]};
            const float md[3] = {cm_diff ? r : g.mat.diff[0],
                                 cm_diff ? g_c : g.mat.diff[1],
                                 cm_diff ? b : g.mat.diff[2]};
            const float me[3] = {cm_emis ? r : g.mat.emis[0],
                                 cm_emis ? g_c : g.mat.emis[1],
                                 cm_emis ? b : g.mat.emis[2]};

            float lr = me[0] + ma[0] * g.light_model_amb[0];
            float lg = me[1] + ma[1] * g.light_model_amb[1];
            float lb = me[2] + ma[2] * g.light_model_amb[2];

            for (size_t i = 0u; i < kMaxGlLights; ++i) {
                if (!g.lights[i].enabled) continue;
                const GlLight& L = g.lights[i];
                float lx = L.pos[0], ly = L.pos[1], lz = L.pos[2];
                if (L.pos[3] != 0.0f) { lx -= ex; ly -= ey; lz -= ez; }
                const float llen = usr::sqrtf(lx * lx + ly * ly + lz * lz);
                float ndotl = 0.0f;
                if (llen > 1e-5f) {
                    ndotl = (nnx * lx + nny * ly + nnz * lz) / llen;
                    if (ndotl < 0.0f) ndotl = 0.0f;
                }
                lr += ma[0] * L.amb[0] + md[0] * L.diff[0] * ndotl;
                lg += ma[1] * L.amb[1] + md[1] * L.diff[1] * ndotl;
                lb += ma[2] * L.amb[2] + md[2] * L.diff[2] * ndotl;
            }
            r = clamp01(lr); g_c = clamp01(lg); b = clamp01(lb);
        }

        if (g.fog_en) {
            const float dist = g.fog_coord_src == GL_FOG_COORD ? g.cur_fog_coord : (ez < 0.0f) ? -ez : ez;
            float f = 1.0f;
            if (g.fog_mode == GL_LINEAR) {
                const float denom = g.fog_end - g.fog_start;
                f = (denom > 1e-5f) ? ((g.fog_end - dist) / denom) : 0.0f;
            } else if (g.fog_mode == GL_EXP) {
                const float x_f = g.fog_density * dist;
                f = 1.0f / (1.0f + x_f + 0.5f * x_f * x_f);
            } else {
                const float x_f = g.fog_density * dist;
                f = 1.0f / (1.0f + x_f * x_f);
            }
            f = clamp01(f);
            fog_f = clamp_u8(f);
            // Use hardware per-pixel WARP fog (TGZAF/T2GZAF) when available; software fallback otherwise.
            if ((g.caps & abi::kDrmCapWarp1) == 0u) {
                r   = f * r   + (1.0f - f) * g.fog_color[0];
                g_c = f * g_c + (1.0f - f) * g.fog_color[1];
                b   = f * b   + (1.0f - f) * g.fog_color[2];
            }
        }
    }

    // GL 1.4 GL_COLOR_SUM: add secondary specular color post-lighting/fog.
    if (g.color_sum_en) {
        r   = clamp01(r   + g.cur_sec_r);
        g_c = clamp01(g_c + g.cur_sec_g);
        b   = clamp01(b   + g.cur_sec_b);
    }

    // Apply per-unit GL_TEXTURE matrices only when non-identity.
    float tu0 = u0, tv0 = v0, tu1 = u1, tv1 = v1;
    if (g.tex_units[0].tex_non_ident) {
        const Mat4& tm0 = g.tex_units[0].tex_stack[g.tex_units[0].tex_top];
        tu0 = tm0.m[0] * u0 + tm0.m[4] * v0 + tm0.m[12];
        tv0 = tm0.m[1] * u0 + tm0.m[5] * v0 + tm0.m[13];
    }
    if (g.tex_units[1].tex_non_ident) {
        const Mat4& tm1 = g.tex_units[1].tex_stack[g.tex_units[1].tex_top];
        tu1 = tm1.m[0] * u1 + tm1.m[4] * v1 + tm1.m[12];
        tv1 = tm1.m[1] * u1 + tm1.m[5] * v1 + tm1.m[13];
    }
    return GlImmVert{x, y, z, 1.0f, r, g_c, b, a, tu0, tv0, tu1, tv1, fog_f};
}

void emit_screen_line(const gpu::core::util::ScreenVertex& a, const gpu::core::util::ScreenVertex& b) {
    GlContext& g = ctx();
    const float dx = static_cast<float>(b.x - a.x), dy = static_cast<float>(b.y - a.y);
    const float len = usr::sqrtf(dx * dx + dy * dy);
    if (len < 0.5f) return;
    const float hw = (g.line_width > 1.0f ? g.line_width : 1.5f) * 0.5f;
    const int32_t ox = static_cast<int32_t>((-dy / len) * hw + (dy <= 0.0f ? 0.5f : -0.5f));
    const int32_t oy = static_cast<int32_t>(( dx / len) * hw + (dx >= 0.0f ? 0.5f : -0.5f));
    auto p0 = a; p0.x += ox; p0.y += oy;
    auto p1 = a; p1.x -= ox; p1.y -= oy;
    auto p2 = b; p2.x -= ox; p2.y -= oy;
    auto p3 = b; p3.x += ox; p3.y += oy;
    push_screen_tri_raw(ScreenTri{{p0, p1, p2}}, false, 0u);
    push_screen_tri_raw(ScreenTri{{p0, p2, p3}}, false, 0u);
}

void emit_screen_point(const gpu::core::util::ScreenVertex& p) {
    GlContext& g = ctx();
    const int32_t hs = static_cast<int32_t>((g.point_size > 1.0f ? g.point_size : 2.0f) * 0.5f);
    auto v0 = p; v0.x -= hs; v0.y -= hs;
    auto v1 = p; v1.x += hs + 1; v1.y -= hs;
    auto v2 = p; v2.x += hs + 1; v2.y += hs + 1;
    auto v3 = p; v3.x -= hs; v3.y += hs + 1;
    push_screen_tri_raw(ScreenTri{{v0, v1, v2}}, false, 0u);
    push_screen_tri_raw(ScreenTri{{v0, v2, v3}}, false, 0u);
}

inline uint8_t xform_outcode(float x, float y, float z, float w) {
    uint8_t oc = 0u;
    if (w <= 1e-4f || z + w < 0.0f) oc |= 0x01u;
    if (w - z < 0.0f)               oc |= 0x02u;
    if (x + w < 0.0f)               oc |= 0x04u;
    if (w - x < 0.0f)               oc |= 0x08u;
    if (y + w < 0.0f)               oc |= 0x10u;
    if (w - y < 0.0f)               oc |= 0x20u;
    return oc;
}

inline XformVert xform_vert(const Mat4& mvp, const GlImmVert& v) {
    const float cx = mvp.m[0] * v.x + mvp.m[4] * v.y + mvp.m[8]  * v.z + mvp.m[12] * v.w;
    const float cy = mvp.m[1] * v.x + mvp.m[5] * v.y + mvp.m[9]  * v.z + mvp.m[13] * v.w;
    const float cz = mvp.m[2] * v.x + mvp.m[6] * v.y + mvp.m[10] * v.z + mvp.m[14] * v.w;
    const float cw = mvp.m[3] * v.x + mvp.m[7] * v.y + mvp.m[11] * v.z + mvp.m[15] * v.w;
    return XformVert{cx, cy, cz, cw, v.r, v.g, v.b, v.a, v.u, v.v, v.u1, v.v1, xform_outcode(cx, cy, cz, cw), v.fog_f};
}

inline ClipVertex clip_vert(const Mat4& mvp, const GlImmVert& v) {
    const auto c = xform_vert(mvp, v);
    return {c.cx, c.cy, c.cz, c.cw, c.r, c.g, c.b, c.a, c.u0, c.v0};
}

inline uint32_t pack_rgba_f(float r, float g, float b, float a) {
    auto c8 = [](float f) -> uint32_t {
        if (f <= 0.0f) return 0u;
        if (f >= 1.0f) return 255u;
        return static_cast<uint32_t>(f * 255.0f);
    };
    return (c8(a) << 24) | (c8(r) << 16) | (c8(g) << 8) | c8(b);
}

// Projects a clip-space triangle with w > 0 and queues it on the float WARP batch (per-pixel fog and specular).
void emit_warp_tri(const XformVert& a, const XformVert& b, const XformVert& c, CullMode cm, uint32_t tgem0,
                   uint32_t tgem1) {
    GlContext& g = ctx();
    const float hw = g.vp.width * 0.5f, hh = g.vp.height * 0.5f;
    const float vx = g.vp.x + hw, vy = g.vp.y + hh;
    const float zmin = g.vp.min_depth, zrng = g.vp.max_depth - g.vp.min_depth;
    constexpr float kZScale = 65535.0f / 65536.0f;

    const float iw0 = 1.0f / a.cw, iw1 = 1.0f / b.cw, iw2 = 1.0f / c.cw;
    const float sx0 = vx + a.cx * iw0 * hw, sy0 = vy - a.cy * iw0 * hh;
    const float sx1 = vx + b.cx * iw1 * hw, sy1 = vy - b.cy * iw1 * hh;
    const float sx2 = vx + c.cx * iw2 * hw, sy2 = vy - c.cy * iw2 * hh;
    if (cm != CullMode::kNone) {
        float cross = (sx1 - sx0) * (sy2 - sy0) - (sy1 - sy0) * (sx2 - sx0);
        if (!g.front_ccw) cross = -cross;
        if (cm == CullMode::kBack && cross >= 0.0f) return;
        if (cm == CullMode::kFront && cross <= 0.0f) return;
    }
    auto proj_z = [&](float cz, float iw) -> float {
        float zc = zmin + (cz * iw * 0.5f + 0.5f) * zrng;
        if (zc < 0.0f) zc = 0.0f;
        if (zc > 1.0f) zc = 1.0f;
        return zc * kZScale;
    };
    const bool is_dual = (tgem1 != 0u);
    if (g.tri_count > 0u) flush_tris();
    if (g.warp_tri_count > 0u &&
        (g.warp_batch_dual != is_dual || g.warp_tex0_gem != tgem0 ||
         g.warp_tex1_gem != tgem1 || g.warp_tri_count >= kMaxBatchTris)) {
        flush_tris();
    }
    g.warp_batch_dual = is_dual;
    g.warp_tex0_gem = tgem0;
    g.warp_tex1_gem = tgem1;
    abi::GpuWarpVtx2F* out = g.warp_batch + g.warp_tri_count * 3u;
    const uint32_t col0 = pack_rgba_f(a.r, a.g, a.b, a.a);
    const uint32_t col1 = pack_rgba_f(b.r, b.g, b.b, b.a);
    const uint32_t col2 = pack_rgba_f(c.r, c.g, c.b, c.a);
    const uint32_t sp0 = static_cast<uint32_t>(a.fog_f) << 24;
    const uint32_t sp1 = static_cast<uint32_t>(b.fog_f) << 24;
    const uint32_t sp2 = static_cast<uint32_t>(c.fog_f) << 24;
    out[0] = abi::GpuWarpVtx2F{sx0, sy0, proj_z(a.cz, iw0), iw0, col0, sp0, a.u0, a.v0, a.u1, a.v1};
    out[1] = abi::GpuWarpVtx2F{sx1, sy1, proj_z(b.cz, iw1), iw1, col1, sp1, b.u0, b.v0, b.u1, b.v1};
    out[2] = abi::GpuWarpVtx2F{sx2, sy2, proj_z(c.cz, iw2), iw2, col2, sp2, c.u0, c.v0, c.u1, c.v1};
    ++g.warp_tri_count;
}

// Sutherland-Hodgman clip of a triangle against the frustum planes in `mask` (outcode bits), every attribute
// interpolated in clip space; returns the vertex count of the convex result.
size_t clip_xform_poly(const XformVert& a, const XformVert& b, const XformVert& c, uint8_t mask, XformVert* out,
                       XformVert* tmp) {
    auto dist = [](const XformVert& v, uint32_t plane) -> float {
        switch (plane) {
        case 0:  return v.cz + v.cw;
        case 1:  return v.cw - v.cz;
        case 2:  return v.cx + v.cw;
        case 3:  return v.cw - v.cx;
        case 4:  return v.cy + v.cw;
        default: return v.cw - v.cy;
        }
    };
    auto lerp = [](const XformVert& p, const XformVert& q, float t) {
        auto l = [t](float x, float y) { return x + (y - x) * t; };
        const float fog = l(static_cast<float>(p.fog_f), static_cast<float>(q.fog_f));
        return XformVert{l(p.cx, q.cx), l(p.cy, q.cy), l(p.cz, q.cz), l(p.cw, q.cw), l(p.r, q.r), l(p.g, q.g),
                         l(p.b, q.b), l(p.a, q.a), l(p.u0, q.u0), l(p.v0, q.v0), l(p.u1, q.u1), l(p.v1, q.v1),
                         0u, static_cast<uint8_t>(fog + 0.5f)};
    };
    out[0] = a, out[1] = b, out[2] = c;
    size_t n = 3;
    for (uint32_t plane = 0; plane < 6 && n >= 3; ++plane) {
        if (!(mask & (1u << plane))) continue;
        size_t m = 0;
        for (size_t i = 0; i < n; ++i) {
            const XformVert& p = out[i];
            const XformVert& q = out[(i + 1) % n];
            const float dp = dist(p, plane), dq = dist(q, plane);
            if (dp >= 0.0f) tmp[m++] = p;
            if ((dp >= 0.0f) != (dq >= 0.0f)) tmp[m++] = lerp(p, q, dp / (dp - dq));
        }
        for (size_t i = 0; i < m; ++i) out[i] = tmp[i];
        n = m;
    }
    return n >= 3 ? n : 0;
}

void submit_xform_tri(XformVert a, XformVert b, XformVert c) {
    GlContext& g = ctx();
    // Trivial reject: all 3 vertices outside the same frustum plane.
    if ((a.outcode & b.outcode & c.outcode) != 0u) return;
    if (!g.color_mask_all && !g.depth_test && !g.stencil_test) return;
    if (g.depth_test && g.depth_func == GL_NEVER) return;
    if (g.cull_en && g.cull_mode == CullMode::kNone) return;

    const uint32_t tgem0 = unit_tex_gem(0u);
    const uint32_t tgem1 = unit_tex_gem(1u);
    const bool use_tex0 = (tgem0 != 0u);
    if (use_tex0 && g.tex_units[0].env_mode == GL_REPLACE) {
        a.r = a.g = a.b = a.a = 1.0f;
        b.r = b.g = b.b = b.a = 1.0f;
        c.r = c.g = c.b = c.a = 1.0f;
    } else if (g.shade_model == GL_FLAT) {
        a.r = c.r; a.g = c.g; a.b = c.b; a.a = c.a;
        b.r = c.r; b.g = c.g; b.b = c.b; b.a = c.a;
    }

    const CullMode cm = g.cull_en ? g.cull_mode : CullMode::kNone;
    const bool warp_ok = ((g.caps & abi::kDrmCapWarp1) != 0u) &&
                         g.poly_mode == GL_FILL &&
                         use_tex0 && tex_hw_ok(0u) &&
                         (tgem1 == 0u || (((g.caps & abi::kDrmCapDualTex) != 0u) && tex_hw_ok(1u)));

    if (warp_ok) {
        const uint8_t clip = a.outcode | b.outcode | c.outcode;
        if (!clip) {
            emit_warp_tri(a, b, c, cm, tgem0, tgem1);
            return;
        }
        // Each plane adds at most one vertex to the convex polygon.
        XformVert poly[9], tmp[9];
        const size_t n = clip_xform_poly(a, b, c, clip, poly, tmp);
        for (size_t i = 1; i + 1 < n; ++i)
            if (poly[0].cw > 1e-6f && poly[i].cw > 1e-6f && poly[i + 1].cw > 1e-6f)
                emit_warp_tri(poly[0], poly[i], poly[i + 1], cm, tgem0, tgem1);
        return;
    }

    if (g.warp_tri_count > 0u) flush_tris();

    const ClipVertex c0{a.cx, a.cy, a.cz, a.cw, a.r, a.g, a.b, a.a, a.u0, a.v0};
    const ClipVertex c1{b.cx, b.cy, b.cz, b.cw, b.r, b.g, b.b, b.a, b.u0, b.v0};
    const ClipVertex c2{c.cx, c.cy, c.cz, c.cw, c.r, c.g, c.b, c.a, c.u0, c.v0};

    ScreenTri out_tris[gpu::core::util::kMaxClippedTris]{};
    const size_t n = gpu::core::util::clip_and_project_tri(c0, c1, c2, g.vp, cm, out_tris, g.front_ccw);
    if (g.poly_mode == GL_FILL && n > 0u) {
        if (g.tri_count > 0u &&
            (g.batch_tex != use_tex0 || g.batch_tex_gem != tgem0 || g.batch_tex1_gem != tgem1 ||
             g.tri_count + n > kMaxBatchTris || (tgem1 != 0u && g.tri_count1 + n > kMaxBatchTris))) {
            flush_tris();
        }
        g.batch_tex1_gem = tgem1;
    }
    for (size_t i = 0; i < n; ++i) {
        if (g.poly_mode == GL_LINE) {
            emit_screen_line(out_tris[i].v[0], out_tris[i].v[1]);
            emit_screen_line(out_tris[i].v[1], out_tris[i].v[2]);
            emit_screen_line(out_tris[i].v[2], out_tris[i].v[0]);
        } else if (g.poly_mode == GL_POINT) {
            emit_screen_point(out_tris[i].v[0]);
            emit_screen_point(out_tris[i].v[1]);
            emit_screen_point(out_tris[i].v[2]);
        } else {
            push_screen_tri_raw(out_tris[i], use_tex0, tgem0);
        }
    }

    // GL 1.3 Multitexture Pass 1 (batched in tri_batch1 and flushed alongside pass 0)
    if (tgem1 != 0u && g.poly_mode == GL_FILL && n > 0u) {
        if ((a.outcode | b.outcode | c.outcode) == 0u && n == 1u && g.tri_count1 < kMaxBatchTris) {
            ScreenTri st = out_tris[0];
            st.v[0].rgb = 0xFFFFFFFFu; st.v[0].u16 = static_cast<int32_t>(a.u1 * 65536.0f); st.v[0].v16 = static_cast<int32_t>(a.v1 * 65536.0f);
            st.v[1].rgb = 0xFFFFFFFFu; st.v[1].u16 = static_cast<int32_t>(b.u1 * 65536.0f); st.v[1].v16 = static_cast<int32_t>(b.v1 * 65536.0f);
            st.v[2].rgb = 0xFFFFFFFFu; st.v[2].u16 = static_cast<int32_t>(c.u1 * 65536.0f); st.v[2].v16 = static_cast<int32_t>(c.v1 * 65536.0f);
            g.tri_batch1[g.tri_count1++] = st;
        } else {
            const ClipVertex m0{c0.x, c0.y, c0.z, c0.w, 1.0f, 1.0f, 1.0f, 1.0f, a.u1, a.v1};
            const ClipVertex m1{c1.x, c1.y, c1.z, c1.w, 1.0f, 1.0f, 1.0f, 1.0f, b.u1, b.v1};
            const ClipVertex m2{c2.x, c2.y, c2.z, c2.w, 1.0f, 1.0f, 1.0f, 1.0f, c.u1, c.v1};
            ScreenTri mt[gpu::core::util::kMaxClippedTris]{};
            const size_t mn = gpu::core::util::clip_and_project_tri(m0, m1, m2, g.vp, cm, mt, g.front_ccw);
            for (size_t i = 0; i < mn && g.tri_count1 < kMaxBatchTris; ++i) {
                g.tri_batch1[g.tri_count1++] = mt[i];
            }
        }
    }
}

void submit_model_line(const GlImmVert& a, const GlImmVert& b) {
    GlContext& g = ctx();
    const Mat4& mvp = get_mvp();
    const ClipVertex c0 = clip_vert(mvp, a);
    const ClipVertex c1 = clip_vert(mvp, b);
    if (c0.w <= 1e-4f || c1.w <= 1e-4f) return;
    ScreenTri tmp[gpu::core::util::kMaxClippedTris]{};
    if (gpu::core::util::clip_and_project_tri(c0, c1, c1, g.vp, CullMode::kNone, tmp) > 0u) {
        emit_screen_line(tmp[0].v[0], tmp[0].v[1]);
    }
}

void submit_model_point(const GlImmVert& a) {
    GlContext& g = ctx();
    const Mat4& mvp = get_mvp();
    const ClipVertex c0 = clip_vert(mvp, a);
    if (c0.w <= 1e-4f || c0.z < 0.0f) return;
    ScreenTri tmp[gpu::core::util::kMaxClippedTris]{};
    if (gpu::core::util::clip_and_project_tri(c0, c0, c0, g.vp, CullMode::kNone, tmp) > 0u) {
        emit_screen_point(tmp[0].v[0]);
    }
}

const uint8_t* resolve_vbo_elem(const void* ptr, uint32_t vbo_id, size_t idx, size_t stride, size_t elem_bytes) {
    if (vbo_id != 0u) {
        const GlBuffer* bop = find_buf(ctx(), vbo_id);
        if (!bop || !bop->ptr) return nullptr;
        glsl_buffer_sync(vbo_id);
        const GlBuffer& bo = *bop;
        const size_t off = static_cast<size_t>(reinterpret_cast<uintptr_t>(ptr));
        if (off > bo.size || idx > (bo.size - off) / (stride ? stride : 1u)) return nullptr;
        const size_t pos = off + idx * stride;
        if (pos > bo.size || elem_bytes > bo.size - pos) return nullptr;
        return bo.ptr + pos;
    }
    if (!ptr) return nullptr;
    return reinterpret_cast<const uint8_t*>(ptr) + idx * stride;
}

GlImmVert fetch_va_vert(GLint idx) {
    if (idx < 0) return GlImmVert{};
    GlContext& g = ctx();
    const size_t uidx = static_cast<size_t>(idx);
    const size_t pos_comp_bytes = (g.va_pos_type == GL_SHORT) ? sizeof(int16_t)
                                : (g.va_pos_type == GL_INT)   ? sizeof(int32_t)
                                : (g.va_pos_type == GL_DOUBLE) ? sizeof(double) : sizeof(float);
    const size_t pos_sz = (g.va_pos_sz >= 2 && g.va_pos_sz <= 4) ? static_cast<size_t>(g.va_pos_sz) : 3u;
    const size_t ps = g.va_pos_stride ? static_cast<size_t>(g.va_pos_stride) : pos_sz * pos_comp_bytes;
    const uint8_t* pe = resolve_vbo_elem(g.va_pos_ptr, g.va_pos_vbo, uidx, ps, pos_sz * pos_comp_bytes);
    if (!pe) return GlImmVert{};
    float px = 0.0f, py = 0.0f, pz = 0.0f;
    if (g.va_pos_type == GL_SHORT) {
        const auto* pi = reinterpret_cast<const int16_t*>(pe);
        px = static_cast<float>(pi[0]); py = static_cast<float>(pi[1]);
        if (pos_sz >= 3u) pz = static_cast<float>(pi[2]);
    } else if (g.va_pos_type == GL_INT) {
        const auto* pi = reinterpret_cast<const int32_t*>(pe);
        px = static_cast<float>(pi[0]); py = static_cast<float>(pi[1]);
        if (pos_sz >= 3u) pz = static_cast<float>(pi[2]);
    } else if (g.va_pos_type == GL_DOUBLE) {
        const auto* pd = reinterpret_cast<const double*>(pe);
        px = static_cast<float>(pd[0]); py = static_cast<float>(pd[1]);
        if (pos_sz >= 3u) pz = static_cast<float>(pd[2]);
    } else {
        const auto* pf = reinterpret_cast<const float*>(pe);
        px = pf[0]; py = pf[1];
        if (pos_sz >= 3u) pz = pf[2];
    }

    float r = g.cur_r, gc = g.cur_g, b = g.cur_b, a = g.cur_a;
    float nx = g.cur_nx, ny = g.cur_ny, nz = g.cur_nz;

    if (g.va_col_en && (g.va_col_ptr || g.va_col_vbo != 0u)) {
        const size_t csz = (g.va_col_sz >= 3 && g.va_col_sz <= 4) ? static_cast<size_t>(g.va_col_sz) : 3u;
        const bool is_ub = (g.va_col_type == GL_UNSIGNED_BYTE);
        const size_t cbytes = csz * (is_ub ? 1u : sizeof(float));
        const size_t cs = g.va_col_stride ? static_cast<size_t>(g.va_col_stride) : cbytes;
        const uint8_t* ce = resolve_vbo_elem(g.va_col_ptr, g.va_col_vbo, uidx, cs, cbytes);
        if (ce) {
            if (is_ub) {
                r = static_cast<float>(ce[0]) / 255.0f;
                gc = static_cast<float>(ce[1]) / 255.0f;
                b = static_cast<float>(ce[2]) / 255.0f;
                if (csz >= 4u) a = static_cast<float>(ce[3]) / 255.0f;
            } else {
                const auto* cf = reinterpret_cast<const float*>(ce);
                r = cf[0]; gc = cf[1]; b = cf[2];
                if (csz >= 4u) a = cf[3];
            }
        }
    }
    if (g.va_norm_en && (g.va_norm_ptr || g.va_norm_vbo != 0u)) {
        const size_t ns = g.va_norm_stride ? static_cast<size_t>(g.va_norm_stride) : 3u * sizeof(float);
        const uint8_t* ne = resolve_vbo_elem(g.va_norm_ptr, g.va_norm_vbo, uidx, ns, 3u * sizeof(float));
        if (ne) {
            const auto* nf = reinterpret_cast<const float*>(ne);
            nx = nf[0]; ny = nf[1]; nz = nf[2];
        }
    }
    // The current fog coordinate is undefined after an array draw (GL 2.1 section 2.8)
    if (g.va_fog_en && (g.va_fog_ptr || g.va_fog_vbo != 0u)) {
        const size_t fs = g.va_fog_stride ? static_cast<size_t>(g.va_fog_stride) : sizeof(float);
        if (const uint8_t* fe = resolve_vbo_elem(g.va_fog_ptr, g.va_fog_vbo, uidx, fs, sizeof(float)))
            __builtin_memcpy(&g.cur_fog_coord, fe, sizeof(float));
    }
    float u0 = tc_s(g.tex_units[0]), v0 = tc_t(g.tex_units[0]);
    float u1 = tc_s(g.tex_units[1]), v1 = tc_t(g.tex_units[1]);
    if (g.tex_units[0].va_uv_en && (g.tex_units[0].va_uv_ptr || g.tex_units[0].va_uv_vbo != 0u)) {
        const size_t usz = (g.tex_units[0].va_uv_sz >= 1 && g.tex_units[0].va_uv_sz <= 4)
                         ? static_cast<size_t>(g.tex_units[0].va_uv_sz) : 2u;
        const size_t us = g.tex_units[0].va_uv_stride ? static_cast<size_t>(g.tex_units[0].va_uv_stride) : usz * sizeof(float);
        const uint8_t* ue = resolve_vbo_elem(g.tex_units[0].va_uv_ptr, g.tex_units[0].va_uv_vbo, uidx, us, usz * sizeof(float));
        if (ue) {
            const auto* uf = reinterpret_cast<const float*>(ue);
            u0 = uf[0]; if (usz >= 2u) v0 = uf[1];
        }
    }
    if (g.tex_units[1].va_uv_en && (g.tex_units[1].va_uv_ptr || g.tex_units[1].va_uv_vbo != 0u)) {
        const size_t usz = (g.tex_units[1].va_uv_sz >= 1 && g.tex_units[1].va_uv_sz <= 4)
                         ? static_cast<size_t>(g.tex_units[1].va_uv_sz) : 2u;
        const size_t us = g.tex_units[1].va_uv_stride ? static_cast<size_t>(g.tex_units[1].va_uv_stride) : usz * sizeof(float);
        const uint8_t* ue = resolve_vbo_elem(g.tex_units[1].va_uv_ptr, g.tex_units[1].va_uv_vbo, uidx, us, usz * sizeof(float));
        if (ue) {
            const auto* uf = reinterpret_cast<const float*>(ue);
            u1 = uf[0]; if (usz >= 2u) v1 = uf[1];
        }
    }
    return shade_vertex(px, py, pz, r, gc, b, a, nx, ny, nz, u0, v0, u1, v1);
}

bool str_contains(const char* hay, const char* needle) {
    if (!hay || !needle) return false;
    for (size_t i = 0u; hay[i] != '\0'; ++i) {
        size_t j = 0u;
        while (needle[j] != '\0' && hay[i + j] == needle[j]) ++j;
        if (needle[j] == '\0') return true;
    }
    return false;
}

inline uint16_t argb8888_to_tex16(uint32_t px, uint8_t fmt) {
    const uint32_t a = (px >> 24) & 0xFFu, r = (px >> 16) & 0xFFu,
                   g = (px >> 8) & 0xFFu, b = px & 0xFFu;
    if (fmt == 1u) { // RGB565
        return static_cast<uint16_t>(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
    }
    if (fmt == 2u) { // ARGB4444
        return static_cast<uint16_t>(((a >> 4) << 12) | ((r >> 4) << 8) | ((g >> 4) << 4) | (b >> 4));
    }
    // ARGB1555
    return static_cast<uint16_t>(((a >= 128u ? 1u : 0u) << 15) | ((r >> 3) << 10) | ((g >> 3) << 5) | (b >> 3));
}

// Converts texel idx of a client image to 0xAARRGGBB.
void upload_tex_subrect(uint32_t gem_handle, uint32_t level, uint8_t tex_fmt, GLenum base,
                        uint32_t xoff, uint32_t yoff,
                        uint32_t w, uint32_t h, GLenum format, GLenum type, const void* pixels,
                        bool use_pixel_store = true) {
    flush_cs();
    const GlContext& g = ctx();
    const auto* src8 = reinterpret_cast<const uint8_t*>(pixels);
    const size_t src_bpp = px_bytes(format, type);
    const size_t row_px = (use_pixel_store && g.unpack_row_len > 0u) ? g.unpack_row_len : w;
    const size_t align = (use_pixel_store && g.unpack_align > 0u) ? g.unpack_align : 1u;
    const size_t row_stride = ((row_px * src_bpp) + align - 1u) & ~(align - 1u);
    const size_t skip_x = use_pixel_store ? g.unpack_skip_px : 0u;
    const size_t skip_y = use_pixel_store ? g.unpack_skip_rows : 0u;
    const bool is16 = (tex_fmt != 0u);
    const uint32_t max_px = is16 ? static_cast<uint32_t>((kGlCsBytes / 4u - 7u) * 2u)
                                 : static_cast<uint32_t>(kGlCsBytes / 4u - 7u);
    const uint32_t tile_w = (w <= max_px) ? w : max_px;
    const uint32_t max_rows = (tile_w > 0u) ? (max_px / tile_w) : 1u;
    const uint32_t strip_rows = (max_rows > 0u) ? max_rows : 1u;
    uint8_t* tcs = cs_buf();
    for (uint32_t y = 0; y < h; y += strip_rows) {
        const uint32_t rh = (y + strip_rows <= h) ? strip_rows : (h - y);
        for (uint32_t x = 0; x < w; x += tile_w) {
            const uint32_t rw = (x + tile_w <= w) ? tile_w : (w - x);
            const uint32_t count = rw * rh;
            if (count == 0u || count > max_px) continue;
            auto fetch_argb = [&](uint32_t rrow, uint32_t rcol) -> uint32_t {
                const uint8_t* p = src8 + (skip_y + y + rrow) * row_stride + (skip_x + x + rcol) * src_bpp;
                return px_texel(format, type, p, base, true);
            };
            if (is16) {
                const uint32_t pwords = (count + 1u) / 2u;
                abi::wr_le32(tcs + 0u,  abi::gpu_cmd_hdr(abi::GpuCmdOp::kTexUpload16, static_cast<uint16_t>(7u + pwords)));
                abi::wr_le32(tcs + 4u,  gem_handle);
                abi::wr_le32(tcs + 8u,  level);
                abi::wr_le32(tcs + 12u, xoff + x);
                abi::wr_le32(tcs + 16u, yoff + y);
                abi::wr_le32(tcs + 20u, rw);
                abi::wr_le32(tcs + 24u, rh);
                auto* dst16 = reinterpret_cast<uint16_t*>(tcs + 28u);
                for (uint32_t rrow = 0u; rrow < rh; ++rrow) {
                    for (uint32_t rcol = 0u; rcol < rw; ++rcol) {
                        dst16[rrow * rw + rcol] = argb8888_to_tex16(fetch_argb(rrow, rcol), tex_fmt);
                    }
                }
                if ((count & 1u) != 0u) dst16[count] = 0u;
                drm_submit_cs(tcs, (7u + pwords) * 4u);
            } else {
                uint8_t* dst32 = nullptr;
                uint32_t hdr_words = 0u;
                if (level > 0u) {
                    abi::wr_le32(tcs + 0u,  abi::gpu_cmd_hdr(abi::GpuCmdOp::kTexUploadLevel, static_cast<uint16_t>(7u + count)));
                    abi::wr_le32(tcs + 4u,  gem_handle);
                    abi::wr_le32(tcs + 8u,  level);
                    abi::wr_le32(tcs + 12u, xoff + x);
                    abi::wr_le32(tcs + 16u, yoff + y);
                    abi::wr_le32(tcs + 20u, rw);
                    abi::wr_le32(tcs + 24u, rh);
                    dst32 = tcs + 28u;
                    hdr_words = 7u;
                } else {
                    abi::wr_le32(tcs + 0u,  abi::gpu_cmd_hdr(abi::GpuCmdOp::kTexUpload, static_cast<uint16_t>(6u + count)));
                    abi::wr_le32(tcs + 4u,  gem_handle);
                    abi::wr_le32(tcs + 8u,  xoff + x);
                    abi::wr_le32(tcs + 12u, yoff + y);
                    abi::wr_le32(tcs + 16u, rw);
                    abi::wr_le32(tcs + 20u, rh);
                    dst32 = tcs + 24u;
                    hdr_words = 6u;
                }
                for (uint32_t rrow = 0u; rrow < rh; ++rrow) {
                    const uint8_t* srow = src8 + (skip_y + y + rrow) * row_stride + (skip_x + x) * src_bpp;
                    px_texels(format, type, srow, rw, base, true,
                              reinterpret_cast<uint32_t*>(dst32 + static_cast<size_t>(rrow) * rw * 4u));
                }
                drm_submit_cs(tcs, (hdr_words + count) * 4u);
            }
        }
    }
}

} // namespace glint

using namespace glint;

float max_point_size() {
    const GlContext& g = ctx();
    return g.glsl && g.pipe_caps.max_point_size ? __builtin_bit_cast(float, g.pipe_caps.max_point_size) : 64.0f;
}

bool glCreateContext() {
    return glCreateWindowContext(GL_TRUE, 0, 0);
}

GLboolean glCreateContextWithBuffering(GLboolean double_buffer) { return glCreateWindowContext(double_buffer, 0, 0); }

namespace {
bool g_win_alpha = true;
int  g_win_color_bpp = 0; // 0 = default (32), 16 = RGB565
int  g_win_depth_bits = 0; // 0 = default (24/Z24S8), 16 = Z16
char g_win_title[32] = "OpenGL";
VersionRequest g_attribs{1, 0, false, false}; // of the next context
bool g_debug = false, g_robust = false, g_lose = false, g_no_error = false;
} // namespace

void glContextDebug(GLboolean on) { g_debug = on != GL_FALSE; }
void glContextNoError(GLboolean on) { g_no_error = on != GL_FALSE; }
void glContextRobustness(GLboolean access, GLboolean lose_on_reset) { g_robust = access != GL_FALSE, g_lose = lose_on_reset != GL_FALSE; }

static void set_gl_cap(GLenum cap, bool en, const char* where = __builtin_FUNCTION());

void glContextAttribs(GLint major, GLint minor, GLboolean core, GLboolean forward) {
    g_attribs = {major ? major : 1, minor, core != GL_FALSE, forward != GL_FALSE};
}

void glWindowAlpha(GLboolean alpha) { g_win_alpha = alpha != GL_FALSE; }
void glWindowBits(GLint color_bpp, GLint depth_bits) {
    g_win_color_bpp = (color_bpp == 16 || color_bpp == 32) ? static_cast<int>(color_bpp) : 0;
    g_win_depth_bits = (depth_bits == 16 || depth_bits == 24) ? static_cast<int>(depth_bits) : 0;
}
void glWindowTitle(const char* title) {
    size_t i = 0;
    if (title) {
        while (i + 1u < sizeof(g_win_title) && title[i] != '\0') { g_win_title[i] = title[i]; ++i; }
    }
    g_win_title[i] = '\0';
}
static bool wm_attach_slot(GlContext& g, uint32_t slot, uint32_t bo_handle);

static void wm_resize_buffers(GlContext& g, uint32_t new_w, uint32_t new_h) {
    if (!g.wm_active || new_w < 32u || new_h < 32u) return;
    if (new_w == g.win_w && new_h == g.win_h) return;
    const uint32_t bw = (new_w + 63u) & ~63u;
    const uint32_t bh = new_h;
    abi::DrmReq gc{};
    gc.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
    gc.flags = abi::kGemFlagVram;
    gc.width = bw; gc.height = bh; gc.bpp = 32u; gc.x = abi::kTexUseTarget;
    abi::DrmResp r0{}, r1{};
    if (!drm_call(gc, &r0) || r0.handle == 0u) return;
    uint32_t new_bo0 = r0.handle, new_bo1 = r0.handle;
    if (g.double_buf) {
        if (drm_call(gc, &r1) && r1.handle != 0u) new_bo1 = r1.handle;
        else {
            abi::DrmReq cl{}; cl.op = static_cast<uint32_t>(abi::DrmOp::kGemClose); cl.handle = new_bo0;
            abi::DrmResp clr{}; (void)drm_call(cl, &clr);
            return;
        }
    }
    uint32_t new_z = 0u;
    if (g.z_bo != 0u) {
        abi::DrmReq zgc{};
        zgc.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
        zgc.flags = abi::kGemFlagVram | (g.z_is_24s8 ? abi::kGemFlagDepth24S8 : abi::kGemFlagDepth);
        zgc.width = bw; zgc.height = bh; zgc.bpp = g.z_is_24s8 ? 32u : 16u; zgc.x = abi::kTexUseDepth;
        abi::DrmResp zr{};
        if (drm_call(zgc, &zr) && zr.handle != 0u) new_z = zr.handle;
    }
    if (!wm_attach_slot(g, 0u, new_bo0) || (g.double_buf && !wm_attach_slot(g, 1u, new_bo1))) {
        auto close_h = [](uint32_t h) {
            if (!h) return;
            abi::DrmReq cl{}; cl.op = static_cast<uint32_t>(abi::DrmOp::kGemClose); cl.handle = h;
            abi::DrmResp clr{}; (void)drm_call(cl, &clr);
        };
        close_h(new_bo0);
        if (new_bo1 != new_bo0) close_h(new_bo1);
        close_h(new_z);
        return;
    }
    auto close_old = [](uint32_t h) {
        if (!h || h == abi::kDrmHandleScanout) return;
        abi::DrmReq cl{}; cl.op = static_cast<uint32_t>(abi::DrmOp::kGemClose); cl.handle = h;
        abi::DrmResp clr{}; (void)drm_call(cl, &clr);
    };
    const uint32_t old0 = g.bo[0], old1 = g.double_buf ? g.bo[1] : 0u, oldz = g.z_bo;
    g.bo[0] = new_bo0;
    g.bo[1] = new_bo1;
    if (new_z != 0u) g.z_bo = new_z;
    g.win_w = new_w;
    g.win_h = new_h;
    g.width = bw;
    g.height = bh;
    g.vp = ViewportState{0.0f, 0.0f, static_cast<float>(g.win_w), static_cast<float>(g.win_h), 0.0f, 1.0f};
    g.sc_gl[0] = 0; g.sc_gl[1] = 0;
    g.sc_gl[2] = static_cast<int32_t>(g.win_w);
    g.sc_gl[3] = static_cast<int32_t>(g.win_h);
    views_init(g);
    fb_apply_coords();
    g.state_dirty = true;
    close_old(old0);
    if (old1 && old1 != old0) close_old(old1);
    if (new_z != 0u && oldz) close_old(oldz);
}

static void wm_pump_events(GlContext& g) {
    if (!g.ready || !g.wm_active || g.wm_fd < 0) return;
    if (!g.wm_shm_buf) {
        if (g.wm_shm_id <= 0) {
            g.wm_shm_id = usr::ring_call(g.ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 4096u, 0, 18));
        }
        if (g.wm_shm_id <= 0) return;
        g.wm_shm_buf = reinterpret_cast<uint8_t*>(usr::shm_map(g.ring, static_cast<uint32_t>(g.wm_shm_id), 4096u));
        if (!g.wm_shm_buf) return;
    }
    abi::Sqe rq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(g.wm_fd), 0,
                                sizeof(abi::WmEvent) * 8u, 0, 19);
    rq.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
    rq.aux[0] = static_cast<uint32_t>(g.wm_shm_id);
    rq.aux[1] = 0u;
    const int32_t n = usr::call_service(g.ring, rq);
    const size_t cnt = (n > 0) ? static_cast<size_t>(n) / sizeof(abi::WmEvent) : 0u;
    abi::WmEvent tmp[8]{};
    if (cnt > 0u) __builtin_memcpy(tmp, g.wm_shm_buf, (cnt < 8u ? cnt : 8u) * sizeof(abi::WmEvent));
    uint32_t pending_rw = 0u, pending_rh = 0u;
    for (size_t i = 0; i < cnt && i < 8u; ++i) {
        if (static_cast<abi::WmEvType>(tmp[i].type) == abi::WmEvType::kResize && tmp[i].a > 0 && tmp[i].b > 0) {
            pending_rw = static_cast<uint32_t>(tmp[i].a);
            pending_rh = static_cast<uint32_t>(tmp[i].b);
        }
        if (static_cast<uint8_t>(g.wm_ev_tail - g.wm_ev_head) >= 16u) ++g.wm_ev_head;
        g.wm_ev_buf[g.wm_ev_tail & 15u] = tmp[i];
        ++g.wm_ev_tail;
    }
    if (pending_rw && pending_rh) wm_resize_buffers(g, pending_rw, pending_rh);
}

int glPollWmEvent(void* ev_out, unsigned int max_bytes) {
    GlContext& g = ctx();
    if (!g.ready || !g.wm_active || g.wm_fd < 0 || !ev_out || max_bytes < sizeof(abi::WmEvent)) return 0;
    wm_pump_events(g);
    size_t written = 0u;
    auto* dst = static_cast<char*>(ev_out);
    while (g.wm_ev_head != g.wm_ev_tail && written + sizeof(abi::WmEvent) <= max_bytes) {
        __builtin_memcpy(dst + written, &g.wm_ev_buf[g.wm_ev_head & 15u], sizeof(abi::WmEvent));
        ++g.wm_ev_head;
        written += sizeof(abi::WmEvent);
    }
    return static_cast<int>(written);
}

static int32_t wm_call(GlContext& g, const abi::WmReq& req, int32_t pass_fd = -1) {
    if (g.wm_fd < 0) return abi::kErrBadFd;
    abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(g.wm_fd),
                                reinterpret_cast<uint64_t>(&req), sizeof(req), 0, 16);
    wr.flags = abi::kSqeFlagWaitReply;
    if (pass_fd >= 0) {
        wr.flags |= abi::kSqeFlagPassFd;
        wr.aux[2] = static_cast<uint32_t>(pass_fd);
    }
    int32_t r = abi::kErrAgain;
    while (r == abi::kErrAgain) r = usr::ring_call(g.ring, wr);
    return r;
}

static bool wm_attach_slot(GlContext& g, uint32_t slot, uint32_t bo_handle) {
    const int32_t cap_fd = drm_export_bo(bo_handle);
    if (cap_fd < 0) return false;
    abi::WmReq areq{};
    areq.op = static_cast<uint32_t>(abi::WmOp::kAttachBuffer);
    areq.win_id = g.wm_win_id;
    areq.slot = slot;
    const int32_t r = wm_call(g, areq, cap_fd);
    usr::ring_call(g.ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(cap_fd), 0, 0, 0, 17));
    return r == 0;
}

GLboolean glCreateWindowContext(GLboolean double_buffer, GLsizei win_w, GLsizei win_h) {
    for (size_t i = 0u; i < sizeof(GlContext); ++i) g_gl_storage[i] = 0u;
    if (g_dlists) {
        for (size_t i = 0; i < g_dlists->size(); ++i) release_list((*g_dlists)[i]);
        g_dlists->clear();
    }
    while (g_dl_free) {
        DlBlock* next = g_dl_free->next;
        usr::free(g_dl_free);
        g_dl_free = next;
    }

    GlContext& g = ctx();
    g.drm_fd = -1; g.shm_id = -1; g.wm_fd = -1; g.wm_shm_id = -1; g.wm_shm_buf = nullptr; g.wm_win_id = 0u; g.wm_active = false;
    g.up_id = 0, g.up_buf = nullptr, g.up_bytes = 0;
    g.bo[0] = g.bo[1] = abi::kDrmHandleScanout;
    g.clear_z16 = 0xFFFFu;
    g.clear_depth = 1.0f;
    g.depth_write = true;
    g.front_ccw = true;
    g.color_mask_all = true;
    g.cull_mode = CullMode::kBack;
    g.depth_func = GL_LESS;
    g.alpha_func = GL_ALWAYS;
    g.shade_model = GL_SMOOTH;
    g.poly_mode = GL_FILL;
    g.poly_mode_front = GL_FILL;
    g.poly_mode_back = GL_FILL;
    blend_init(g);
    g.provoking = GL_LAST_VERTEX_CONVENTION;
    g.patch_vertices = 3u;
    for (float& l : g.patch_levels) l = 1.0f;
    g.clamp_color[0] = GL_TRUE, g.clamp_color[1] = g.clamp_color[2] = GL_FIXED_ONLY;
    g.logic_op = GL_COPY;
    g.line_stipple_pattern = 0xffffu, g.line_stipple_factor = 1u;
    for (uint32_t& r : g.poly_stipple) r = 0xffffffffu;
    g.color_ctrl = GL_SINGLE_COLOR;
    g.color_mat_mode = GL_AMBIENT_AND_DIFFUSE;
    g.draw_bufs[0] = double_buffer ? GL_BACK : GL_FRONT;
    g.read_buffer = double_buffer ? GL_BACK : GL_FRONT;
    g.unpack_align = 4u;
    g.pack_align = 4u;
    g.point_size = 1.0f; g.line_width = 1.0f; g.sample_cov_val = 1.0f; g.sample_mask = ~0u; g.multisample_en = true;
    g.point_atten[0] = 1.0f, g.point_fade_thresh = 1.0f;
    g.mat_mode = GL_MODELVIEW;
    g.state_dirty = true;
    g.mvp_dirty = true;
    g.cull_face = GL_BACK;
    for (auto& a : g.attr_cur) a[3] = __builtin_bit_cast(uint32_t, 1.0f);
    attribs_init(g.attribs);
    g.cur_r = g.cur_g = g.cur_b = g.cur_a = 1.0f;
    g.cur_nz = 1.0f;
    g.edge_flag = true;
    g.cur_index = 1.0f, g.raster_index = 1.0f, g.index_mask = ~0u;
    for (float& s : g.px_scale) s = 1.0f;
    g.depth_scale = 1.0f;
    g.zoom_x = g.zoom_y = 1.0f;
    g.raster_pos[3] = 1.0f, g.raster_valid = true;
    for (auto& t : g.raster_tex) t[3] = 1.0f;
    for (float& c : g.raster_color) c = 1.0f;
    g.raster_color2[3] = 1.0f;
    // Initial array state (GL 2.1 tables 6.6 - 6.8)
    g.va_pos_sz = 4, g.va_col_sz = 4, g.va_sec_sz = 3;
    g.va_pos_type = g.va_col_type = g.va_norm_type = g.va_sec_type = g.va_fog_type = g.va_idx_type = GL_FLOAT;
    for (size_t u = 0u; u < kMaxTexUnits; ++u) {
        init_tex_unit(g.tex_units[u]);
        g.tex_units[u].tex_stack[0] = Mat4::identity();
        g.tex_units[u].va_uv_sz = 4, g.tex_units[u].va_uv_type = GL_FLOAT;
        for (uint32_t k = 0; k < kTgtCount; ++k) g.tex_units[u].bound[k] = kDefTex + k;
        for (uint32_t c = 0; c < 4; ++c) g.tex_units[u].gen_mode[c] = GL_EYE_LINEAR;
        g.tex_units[u].gen_obj[0][0] = g.tex_units[u].gen_eye[0][0] = 1.0f;
        g.tex_units[u].gen_obj[1][1] = g.tex_units[u].gen_eye[1][1] = 1.0f;
    }

    // Default GL 1.1 lighting, material, and fog state
    g.light_model_amb[0] = g.light_model_amb[1] = g.light_model_amb[2] = 0.2f; g.light_model_amb[3] = 1.0f;
    g.mat.amb[0] = g.mat.amb[1] = g.mat.amb[2] = 0.2f; g.mat.amb[3] = 1.0f;
    g.mat.diff[0] = g.mat.diff[1] = g.mat.diff[2] = 0.8f; g.mat.diff[3] = 1.0f;
    g.mat.spec[3] = g.mat.emis[3] = 1.0f;
    g.mat_back = g.mat;
    g.color_mat_face = GL_FRONT_AND_BACK;
    for (auto& l : g.lights) {
        l.pos[2] = l.eye_pos[2] = 1.0f;
        l.amb[3] = l.diff[3] = l.spec[3] = 1.0f;
        l.spot_dir[2] = -1.0f, l.spot_cutoff = 180.0f, l.att[0] = 1.0f;
    }
    g.lights[0].diff[0] = g.lights[0].diff[1] = g.lights[0].diff[2] = g.lights[0].diff[3] = 1.0f;
    g.lights[0].spec[0] = g.lights[0].spec[1] = g.lights[0].spec[2] = g.lights[0].spec[3] = 1.0f;
    g.fog_mode = GL_EXP; g.fog_density = 1.0f; g.fog_start = 0.0f; g.fog_end = 1.0f;
    g.fog_coord_src = GL_FRAGMENT_DEPTH;
    g.stencil_func = GL_ALWAYS; g.stencil_sfail = GL_KEEP; g.stencil_zfail = GL_KEEP; g.stencil_zpass = GL_KEEP;
    g.stencil_ref = 0u; g.stencil_mask = 0xFFu; g.stencil_writemask = 0xFFu; g.clear_stencil = 0u;
    g.stencil_back_func = GL_ALWAYS, g.stencil_back_sfail = g.stencil_back_zfail = g.stencil_back_zpass = GL_KEEP;
    g.stencil_back_ref = 0u, g.stencil_back_mask = g.stencil_back_writemask = 0xFFu;
    g.clear_z24 = 0x00FFFFFFu;
    g.misc_caps = 1u; // GL_DITHER
    g.point_fade_thresh = g.point_atten[0] = 1.0f;
    g.grid1_n = g.grid2_n[0] = g.grid2_n[1] = 1u;
    g.grid1_u[1] = g.grid2_u[1] = g.grid2_v[1] = 1.0f;

    usr::ring_init(g.ring);
    // Display lists and GLSL objects live on the user heap; keep an application's own setup.
    usr::init_heap(&g.ring);
    if (!shm_reserve(kGlShmBytes)) return false;

    int32_t fd = usr::p9_open(g.ring, "/dev/dri/card0", abi::kOpenRead | abi::kOpenWrite);
    while (fd == abi::kErrAgain) fd = usr::p9_open(g.ring, "/dev/dri/card0", abi::kOpenRead | abi::kOpenWrite);
    if (fd < 0) return false;
    g.drm_fd = fd;

    abi::DrmReq q{};
    q.op = static_cast<uint32_t>(abi::DrmOp::kGetResources);
    abi::DrmResp res{};
    if (!drm_call(q, &res)) return false;

    // Detect running desktop compositor (/wm/session) unless fullscreen override is requested.
    bool want_wm = true;
    if (getenv) {
        if (const char* fs = getenv("KRNL_GL_FULLSCREEN"))
            if (fs[0] == '1' && fs[1] == '\0') want_wm = false;
    }
    if (want_wm) {
        int32_t wfd = usr::p9_open(g.ring, "/wm/session", abi::kOpenRead | abi::kOpenWrite);
        while (wfd == abi::kErrAgain) wfd = usr::p9_open(g.ring, "/wm/session", abi::kOpenRead | abi::kOpenWrite);
        if (wfd >= 0) {
            g.wm_fd = wfd;
            g.wm_active = true;
        }
    }

    // The window is the bottom left of buffers with the screen's pitch, so GL and buffer rows flip alike;
    // a window larger than the screen makes them larger, in width only with the pipe and in steps of 256 bytes
    bool wide = false;
    if (g.wm_active) {
        uint32_t req_w = win_w > 0 ? static_cast<uint32_t>(win_w) : 0u;
        uint32_t req_h = win_h > 0 ? static_cast<uint32_t>(win_h) : 0u;
        if (req_w == 0u || req_h == 0u) {
            uint32_t def_w = (res.width > 96u) ? ((res.width - 64u) / 2u) : res.width;
            if (def_w > 512u) def_w = 512u;
            def_w = (def_w >= 64u) ? (def_w & ~63u) : 64u;
            uint32_t def_h = (res.height > 96u) ? (res.height - 80u) : res.height;
            if (def_h > 480u) def_h = 480u;
            if (def_h > def_w) def_h = def_w;
            if (req_w == 0u) req_w = def_w;
            if (req_h == 0u) req_h = def_h;
        }
        if (req_w > res.width) req_w = res.width;
        if (req_h > res.height) req_h = res.height;
        g.win_w = req_w;
        g.win_h = req_h;
        g.width = (req_w + 63u) & ~63u;
        g.height = req_h;
        abi::WmReq wreq{};
        wreq.op = static_cast<uint32_t>(abi::WmOp::kCreateWindow);
        wreq.width = g.win_w;
        wreq.height = g.win_h;
        wreq.flags = abi::kWmFlagOpaque;
        for (size_t i = 0; i + 1u < sizeof(wreq.title) && g_win_title[i] != '\0'; ++i) wreq.title[i] = g_win_title[i];
        const int32_t wid = wm_call(g, wreq);
        if (wid > 0) {
            g.wm_win_id = static_cast<uint32_t>(wid);
        } else {
            usr::ring_call(g.ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(g.wm_fd), 0, 0, 0, 21));
            g.wm_fd = -1;
            g.wm_active = false;
        }
    }
    if (!g.wm_active) {
        const uint32_t want_w = win_w > 0 ? static_cast<uint32_t>(win_w) : res.width;
        wide = want_w > res.width && want_w <= abi::kMaxTexDim && (res.caps & abi::kDrmCapPipe) != 0u;
        g.win_w = want_w < res.width || wide ? want_w : res.width;
        g.win_h = win_h > 0 ? static_cast<uint32_t>(win_h) : res.height;
        g.width = wide ? (want_w + 63u) & ~63u : res.width, g.height = g.win_h > res.height ? g.win_h : res.height;
    }
    g.caps   = res.caps;
    for (size_t i = 0; i < sizeof(g.driver); ++i) g.driver[i] = res.driver[i];
    g.vp = ViewportState{0.0f, static_cast<float>(g.height - g.win_h), static_cast<float>(g.win_w),
                         static_cast<float>(g.win_h), 0.0f, 1.0f};
    g.sc_gl[2] = static_cast<int32_t>(g.win_w), g.sc_gl[3] = static_cast<int32_t>(g.win_h);
    views_init(g);
    fb_apply_coords();
    g.mv_stack[0]   = Mat4::identity();
    for (uint32_t i = 0; i < kMaxProgramMatrices; ++i) g.prog_stack[i][0] = Mat4::identity(), g.prog_top[i] = 0;
    g.proj_stack[0] = Mat4::identity();

    int want_bpp = g_win_color_bpp;
    int want_depth = g_win_depth_bits;
    if (getenv) {
        if (const char* env = getenv("KRNL_GL_BPP")) {
            if (env[0] == '1' && env[1] == '6' && env[2] == '\0') want_bpp = 16;
            else if (env[0] == '3' && env[1] == '2' && env[2] == '\0') want_bpp = 32;
        }
        if (const char* env = getenv("KRNL_GL_DEPTH")) {
            if (env[0] == '1' && env[1] == '6' && env[2] == '\0') want_depth = 16;
            else if (env[0] == '2' && env[1] == '4' && env[2] == '\0') want_depth = 24;
        }
    }
    const uint32_t color_bpp = (want_bpp == 16 && (g.caps & abi::kDrmCapPipeHw) != 0u) ? 16u : 32u;

    abi::DrmReq gc{};
    gc.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
    gc.width = g.width; gc.height = g.height; gc.bpp = color_bpp;
    // The BOs take turns as the back buffer. On a fixed scanout, drawing
    // into any of them must leave the displayed frame intact until kPresent.
    const bool accelerated = (g.caps & (abi::kDrmCap3dAccel | abi::kDrmCapPipeHw)) != 0u;
    // A window smaller than the screen is copied, as a flip would replace what is around it
    g.covers = !g.wm_active && g.win_w >= res.width && g.win_h >= res.height;
    // A partial window can have screen-sized backing buffers. Keep those
    // out of reserved scanout memory so the tile renderer can copy them.
    const bool scanout = !g.wm_active && color_bpp == 32u && (g.covers || !(g.caps & abi::kDrmCapPrivateWindow));
    const bool direct = scanout && accelerated && !wide && (!double_buffer || (g.covers && (g.caps & abi::kDrmCapHwScanout)));
    // The framebuffer itself is linear: windows that flip leave it alone when others are faster
    const bool framebuffer = direct && !(double_buffer && (g.caps & abi::kDrmCapTileScanout));
    gc.flags = abi::kGemFlagVram | (framebuffer ? abi::kGemFlagScanout : 0u);
    gc.x = abi::kTexUseTarget | (scanout && (direct || (g.caps & abi::kDrmCapHwScanout)) ? abi::kTexUseScanout : 0u);
    abi::DrmResp r0{};
    bool allocated = drm_call(gc, &r0);
    // Another client may own the fixed scanout and the device may have no
    // spare VRAM. Present from a private color buffer in that case.
    if (!allocated && framebuffer && r0.status == abi::kErrNoMem) {
        gc.flags &= ~abi::kGemFlagScanout;
        gc.x = abi::kTexUseTarget;
        allocated = drm_call(gc, &r0);
    }
    if (allocated && r0.handle != 0u) {
        g.bo[0] = g.bo[1] = r0.handle;
        g.front_present = !g.wm_active && !(r0.caps & abi::kDrmCapBoScanout); // the screen may belong to another program
        gc.flags = abi::kGemFlagVram;
        abi::DrmResp r1{};
        if (double_buffer && drm_call(gc, &r1) && r1.handle != 0u) {
            g.bo[1] = r1.handle;
            g.double_buf = true;
        }
        if (g.wm_active) {
            const bool ok0 = wm_attach_slot(g, 0u, g.bo[0]);
            const bool ok1 = !g.double_buf || wm_attach_slot(g, 1u, g.bo[1]);
            if (!ok0 || !ok1) {
                abi::WmReq dreq{};
                dreq.op = static_cast<uint32_t>(abi::WmOp::kDestroyWindow);
                dreq.win_id = g.wm_win_id;
                (void)wm_call(g, dreq);
                usr::ring_call(g.ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(g.wm_fd), 0, 0, 0, 21));
                g.wm_fd = -1;
                g.wm_win_id = 0u;
                g.wm_active = false;
                g.front_present = !(r0.caps & abi::kDrmCapBoScanout);
            }
        }
    }
    // Z24S8 for hardware without 16-bit depth, and for the pipe, whose visual reports 24 depth and 8 stencil bits;
    // allow opting into 16-bit Z16 (halving depth bandwidth on retro GPUs) via glWindowBits() / KRNL_GL_DEPTH=16.
    constexpr uint32_t kPipeStencil = abi::kDrmCapPipe | abi::kDrmCapStencil;
    const bool z24 = (want_depth == 16 && !sw_display(g.caps))
        ? false
        : ((g.caps & abi::kDrmCapDepth24) != 0u || (g.caps & kPipeStencil) == kPipeStencil || sw_display(g.caps));
    abi::DrmReq zgc{};
    zgc.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
    zgc.flags = abi::kGemFlagVram | (z24 ? abi::kGemFlagDepth24S8 : abi::kGemFlagDepth);
    zgc.width = g.width; zgc.height = g.height; zgc.bpp = z24 ? 32u : 16u; zgc.x = abi::kTexUseDepth;
    abi::DrmResp zr{};
    if (drm_call(zgc, &zr) && zr.handle != 0u) {
        g.z_bo = zr.handle;
        g.z_is_24s8 = z24;
    }

    // Allocate the optional third colour buffer last so a tight VRAM budget
    // never trades the depth buffer for queued presentation.
    // Another client may hold the fixed framebuffer. Private linear
    // scanout buffers can still flip, and glFlush still presents GL_FRONT.
    // The low-memory retry above drops the scanout hint.
    if (g.double_buf && framebuffer && (gc.x & abi::kTexUseScanout) && (g.caps & abi::kDrmCapBufferedFlip)) {
        g.deferred_mailbox = (g.caps & abi::kDrmCapMailbox) != 0;
        abi::DrmResp spare{};
        if (!g.deferred_mailbox && drm_call(gc, &spare)) g.spare_bo = spare.handle;
    }
    g.cur_buf = g.double_buf ? 1u : 0u;
    g.ready = true;
    const VersionRequest want = g_attribs;
    g_attribs = {1, 0, false, false};
    g.core = want.major == 3 && want.minor == 1 ? want.forward : (want.major > 3 || (want.major == 3 && want.minor > 1)) && want.core;
    g.debug_ctx = g_debug, g_debug = false;
    if (g.debug_ctx) debug_enable(GL_DEBUG_OUTPUT, true);
    if ((g.caps & abi::kDrmCapPipe) != 0u) glsl_init();
    g.robust = g_robust, g.lose_on_reset = g_lose, g_robust = g_lose = false;
    g.no_error = g_no_error, g_no_error = false;
    if ((g.no_error && (g.robust || g.debug_ctx)) || (g.robust && !has_glsl(g)) || (g.lose_on_reset && !robust_init())) {
        glDestroyContext();
        return false;
    }
    if (!g.version) g.version = device_version(); // without glsl_init()
    if (!choose_version(want)) {
        glDestroyContext();
        return false;
    }
    if (g.core) set_gl_cap(GL_POINT_SPRITE, true); // always on there
    // The pipe keeps alpha out of draws and blending; the fixed-function paths always have it
    g.win_rgb = !g_win_alpha && g.glsl;
    g.point_size_max = max_point_size();
    return true;
}

void glDestroyContext() {
    GlContext& g = ctx();
    if (!g.ready) return;
    g.lost = false;
    flush_tris();
    if (g_dlists) {
        for (auto& dl : *g_dlists) release_list(dl);
        g_dlists->clear();
    }
    glsl_shutdown();
    flush_cs(true);

    if (g.wm_active) {
        abi::WmReq dreq{};
        dreq.op = static_cast<uint32_t>(abi::WmOp::kDestroyWindow);
        dreq.win_id = g.wm_win_id;
        (void)wm_call(g, dreq);
        usr::ring_call(g.ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(g.wm_fd), 0, 0, 0, 21));
        g.wm_fd = -1;
        g.wm_win_id = 0u;
        g.wm_active = false;
    } else {
        abi::DrmReq pf{};
        pf.op = static_cast<uint32_t>(abi::DrmOp::kPageFlip);
        pf.handle = abi::kDrmHandleScanout;
        abi::DrmResp pfr{};
        drm_call(pf, &pfr);
    }

    auto close_bo = [](uint32_t h) {
        if (h == 0u || h == abi::kDrmHandleScanout) return;
        abi::DrmReq cl{};
        cl.op = static_cast<uint32_t>(abi::DrmOp::kGemClose);
        cl.handle = h;
        abi::DrmResp clr{};
        drm_call(cl, &clr);
    };
    fb_release_all();
    for (size_t i = 0; i < g.textures.count; ++i) close_bo(g.textures[i].gem_handle);
    for (GlTexture& t : g.def_tex) close_bo(t.gem_handle), t = {};
    g.buffers.each([](uint32_t, GlBuffer& b) { buffer_release(b.ptr), usr::free(b.seen); });
    g.textures.release();
    g.buffers.release();
    g.buf_names.release();
    g.queries.release();
    g.syncs.release(), g.pipelines.release(), xfb_release();
    for (size_t i = 0; i < g.attrib_stack.count; ++i)
        for (DynArray<float>& pm : g.attrib_stack[i].pixel_maps) pm.release();
    g.attrib_stack.release();
    g.client_attrib_stack.release();
    vao_release();
    g.extensions.release();
    for (auto& m : g.pixel_maps) m.release();
    comp_release();
    for (uint32_t i = 0; i < kEvalMaps; ++i) g.eval1[i].pts.release(), g.eval2[i].pts.release();
    g.accum.release();
    g.names.release(), g.fb_verts.release();
    debug_release();
    close_bo(g.z_bo);
    close_bo(g.mailbox_bo);
    close_bo(g.spare_bo);
    if (g.double_buf) close_bo(g.bo[1]);
    close_bo(g.bo[0]);
    drm_release_cs();

    if (g.wm_shm_id > 0) {
        (void)usr::shm_unmap(g.ring, static_cast<uint32_t>(g.wm_shm_id));
        g.wm_shm_id = -1;
        g.wm_shm_buf = nullptr;
    }
    if (g.wm_fd >= 0) {
        usr::ring_call(g.ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(g.wm_fd), 0, 0, 0, 21));
        g.wm_fd = -1;
    }
    usr::ring_call(g.ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(g.drm_fd), 0, 0, 0, 20));
    g.ready = false;
}

// The rectangle of kPresent
static void push_window(const GlContext& g) {
    cs_push(0u), cs_push(g.covers ? 0u : g.height - g.win_h);
    cs_push(g.covers ? 0u : g.win_w), cs_push(g.covers ? 0u : g.win_h);
}

void glSwapBuffers(bool vsync) {
    state_changed(kSgFrag);
    GlContext& g = ctx();
    if (!g.ready) return;
    flush_tris();
    if (g.wm_active) {
        flush_cs(true);
        abi::WmReq creq{};
        creq.op = static_cast<uint32_t>(abi::WmOp::kCommit);
        creq.win_id = g.wm_win_id;
        creq.slot = g.cur_buf;
        (void)wm_call(g, creq);
        ++g.swaps;
        if (g.double_buf) g.cur_buf ^= 1u;
        wm_pump_events(g);
        return;
    }
    if (!vsync && g.deferred_mailbox) {
        // Require real scanout storage. A private fallback cannot be flipped.
        g.deferred_mailbox = false;
        abi::DrmReq gc{};
        gc.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
        gc.width = g.width; gc.height = g.height; gc.bpp = 32;
        gc.flags = abi::kGemFlagVram | abi::kGemFlagScanout;
        gc.x = abi::kTexUseTarget | abi::kTexUseScanout;
        abi::DrmResp spare{}, extra{};
        if (drm_call(gc, &spare) && (g.spare_bo = spare.handle) && drm_call(gc, &extra))
            g.mailbox_bo = extra.handle;
    }
    cs_reserve(28u);
    cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::kPresent, 7u));
    cs_push(g.bo[g.cur_buf]);
    push_window(g);
    const bool buffered = !vsync && g.spare_bo;
    uint32_t flags = vsync ? abi::kPageFlipFlagVsync : 0u;
    if (buffered) flags |= abi::kPageFlipFlagBuffered;
    const bool mailbox = buffered && g.mailbox_bo;
    if (mailbox) flags |= abi::kPageFlipFlagMailbox;
    cs_push(flags);
    uint32_t dropped = 0;
    flush_cs(true, mailbox ? &dropped : nullptr);
    ++g.swaps;
    if (g.double_buf) g.cur_buf ^= 1u;
    if (buffered) {
        // GL_FRONT now names the submitted frame. Keep its predecessor out
        // of GL_BACK until the server has retired the previous flip.
        const uint32_t old_front = g.bo[g.cur_buf];
        // A superseded frame never reached the mixer. Reuse it immediately
        // without advancing the queue of protected display buffers.
        if (dropped == old_front) return;
        g.bo[g.cur_buf] = g.spare_bo;
        if (mailbox) {
            g.spare_bo = g.mailbox_bo;
            g.mailbox_bo = old_front;
        } else {
            g.spare_bo = old_front;
        }
    }
}

const char* glGetDriverName()   { return ctx().driver; }
uint32_t    glGetSubmissionCount() { return ctx().submissions; }
uint32_t    glGetWidth()        { return ctx().wm_active ? ctx().win_w : ctx().width; }
uint32_t    glGetHeight()       { return ctx().wm_active ? ctx().win_h : ctx().height; }
bool        glHasHw3d()         { return (ctx().caps & abi::kDrmCap3dAccel) != 0u; }
bool        glHasDoubleBuffer() { return ctx().double_buf; }
bool        glHasDepthBuffer()  { return ctx().z_bo != 0u; }

void glViewport(GLint x, GLint y, GLsizei width, GLsizei height) {
    if (gl_compile([=] { glViewport(x, y, width, height); })) return;
    if (width < 0 || height < 0) { set_err(GL_INVALID_VALUE); return; }
    flush_tris();
    viewport_set(0, kMaxViewports, static_cast<float>(x), static_cast<float>(y), static_cast<float>(width), static_cast<float>(height));
}

void glDepthRange(GLclampd znear, GLclampd zfar) {
    if (gl_compile([=] { glDepthRange(znear, zfar); })) return;
    flush_tris();
    depth_range_set(0, kMaxViewports, znear, zfar);
}

void glDepthRangef(GLfloat n, GLfloat f) { glDepthRange(n, f); }

void glScissor(GLint x, GLint y, GLsizei width, GLsizei height) {
    if (gl_compile([=] { glScissor(x, y, width, height); })) return;
    if (width < 0 || height < 0) { set_err(GL_INVALID_VALUE); return; }
    flush_tris();
    const int32_t box[4] = {x, y, width, height};
    scissor_set(0, kMaxViewports, box);
}

void glSampleCoverage(GLclampf value, GLboolean invert) {
    if (gl_compile([=] { glSampleCoverage(value, invert); })) return;
    state_changed(kSgFrag);
    ctx().sample_cov_val = clamp01(value);
    ctx().sample_cov_inv = (invert != GL_FALSE);
}

void glAlphaFunc(GLenum func, GLclampf ref) {
    if (core_rejects()) return;
    state_changed(kSgFf);
    if (gl_compile([=] { glAlphaFunc(func, ref); })) return;
    if (func < GL_NEVER || func > GL_ALWAYS) return set_err(GL_INVALID_ENUM);
    GlContext& g = ctx();
    if (g.alpha_func == func && g.alpha_ref == ref) return;
    flush_tris();
    g.alpha_func = func;
    g.alpha_ref = ref;
    g.alpha_dirty = true;
    g.state_dirty = true;
}

void glDepthFunc(GLenum func) {
    state_changed(kSgFrag);
    if (gl_compile([=] { glDepthFunc(func); })) return;
    if (func < GL_NEVER || func > GL_ALWAYS) return set_err(GL_INVALID_ENUM);
    GlContext& g = ctx();
    if (g.depth_func == func) return;
    flush_tris();
    g.depth_func = func;
    g.state_dirty = true;
}

void glClearColor(GLclampf r, GLclampf g_c, GLclampf b, GLclampf a) {
    if (dl_record(DlOp{DlOpKind::kClearColor, 0, {r, g_c, b, a}})) return;
    if (begin_reject()) return;
    float* cc = ctx().clear_color;
    cc[0] = r, cc[1] = g_c, cc[2] = b, cc[3] = a;
    for (int i = 0; i < 4; ++i) ctx().clear_int[i] = int_bits(cc[i]);
    ctx().clear_rgb = (static_cast<uint32_t>(clamp_u8(a)) << 24) | (static_cast<uint32_t>(clamp_u8(r)) << 16) |
                      (static_cast<uint32_t>(clamp_u8(g_c)) << 8) |
                      static_cast<uint32_t>(clamp_u8(b));
}

void glClearDepthf(GLfloat d) { glClearDepth(d); }

void glClearDepth(GLclampd depth) {
    if (gl_compile([=] { glClearDepth(depth); })) return;
    const float d = clamp01(static_cast<float>(depth));
    ctx().clear_depth = d;
    ctx().clear_z16 = static_cast<uint16_t>(d * 65535.0f);
    ctx().clear_z24 = static_cast<uint32_t>(d * 16777215.0f) & 0x00FFFFFFu;
}

static void ensure_z24s8() {
    state_changed(kSgFrag);
    GlContext& g = ctx();
    if (g.z_is_24s8 || !g.ready || (g.caps & abi::kDrmCapStencil) == 0u) return;
    flush_tris();
    flush_cs();
    abi::DrmReq zgc{};
    zgc.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
    zgc.flags = abi::kGemFlagVram | abi::kGemFlagDepth24S8;
    zgc.width = g.width; zgc.height = g.height; zgc.bpp = 32u; zgc.x = abi::kTexUseDepth;
    abi::DrmResp zr{};
    if (drm_call(zgc, &zr) && zr.handle != 0u) {
        if (g.z_bo != 0u) {
            abi::DrmReq cl{};
            cl.op = static_cast<uint32_t>(abi::DrmOp::kGemClose);
            cl.handle = g.z_bo;
            abi::DrmResp clr{};
            drm_call(cl, &clr);
        }
        g.z_bo = zr.handle;
        g.z_is_24s8 = true;
        g.state_dirty = true;
        g.stencil_dirty = true;
        cs_reserve(16u);
        const uint32_t z24_s8 = (static_cast<uint32_t>(g.clear_stencil) << 24) | (g.clear_z24 & 0x00FFFFFFu);
        cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dClearDepthStencil, 4u));
        cs_push(g.z_bo);
        cs_push(z24_s8);
        cs_push(3u);
    }
}

void glClearStencil(GLint s) {
    if (gl_compile([=] { glClearStencil(s); })) return;
    ctx().clear_stencil = static_cast<uint8_t>(s & 0xFF);
}

void glStencilFunc(GLenum func, GLint ref, GLuint mask) { glStencilFuncSeparate(GL_FRONT_AND_BACK, func, ref, mask); }
void glStencilOp(GLenum sfail, GLenum dpfail, GLenum dppass) {
    glStencilOpSeparate(GL_FRONT_AND_BACK, sfail, dpfail, dppass);
}
void glStencilMask(GLuint mask) { glStencilMaskSeparate(GL_FRONT_AND_BACK, mask); }

static bool stencil_face_ok(GLenum face) { return face == GL_FRONT || face == GL_BACK || face == GL_FRONT_AND_BACK; }
static bool stencil_op_ok(GLenum op) {
    return op == GL_KEEP || op == GL_ZERO || op == GL_REPLACE || op == GL_INCR || op == GL_DECR || op == GL_INVERT ||
           op == GL_INCR_WRAP || op == GL_DECR_WRAP;
}

// GL 2.1 section 4.1.5: front state applies to front faces, points, lines and bitmaps; back state to back faces
void glStencilFuncSeparate(GLenum face, GLenum func, GLint ref, GLuint mask) {
    state_changed(kSgFrag);
    if (gl_compile([=] { glStencilFuncSeparate(face, func, ref, mask); })) return;
    if (!stencil_face_ok(face) || func < GL_NEVER || func > GL_ALWAYS) return set_err(GL_INVALID_ENUM);
    flush_tris();
    ensure_z24s8();
    GlContext& g = ctx();
    const uint8_t r = static_cast<uint8_t>(ref < 0 ? 0 : (ref > 255 ? 255 : ref)), m = static_cast<uint8_t>(mask & 0xFFu);
    if (face != GL_BACK) g.stencil_func = func, g.stencil_ref = r, g.stencil_mask = m;
    if (face != GL_FRONT) g.stencil_back_func = func, g.stencil_back_ref = r, g.stencil_back_mask = m;
    g.stencil_dirty = true;
}

void glStencilOpSeparate(GLenum face, GLenum sfail, GLenum dpfail, GLenum dppass) {
    state_changed(kSgFrag);
    if (gl_compile([=] { glStencilOpSeparate(face, sfail, dpfail, dppass); })) return;
    if (!stencil_face_ok(face) || !stencil_op_ok(sfail) || !stencil_op_ok(dpfail) || !stencil_op_ok(dppass))
        return set_err(GL_INVALID_ENUM);
    flush_tris();
    ensure_z24s8();
    GlContext& g = ctx();
    if (face != GL_BACK) g.stencil_sfail = sfail, g.stencil_zfail = dpfail, g.stencil_zpass = dppass;
    if (face != GL_FRONT) g.stencil_back_sfail = sfail, g.stencil_back_zfail = dpfail, g.stencil_back_zpass = dppass;
    g.stencil_dirty = true;
}

void glStencilMaskSeparate(GLenum face, GLuint mask) {
    state_changed(kSgFrag);
    if (gl_compile([=] { glStencilMaskSeparate(face, mask); })) return;
    if (!stencil_face_ok(face)) return set_err(GL_INVALID_ENUM);
    flush_tris();
    ensure_z24s8();
    GlContext& g = ctx();
    if (face != GL_BACK) g.stencil_writemask = static_cast<uint8_t>(mask & 0xFFu);
    if (face != GL_FRONT) g.stencil_back_writemask = static_cast<uint8_t>(mask & 0xFFu);
    g.stencil_dirty = true;
}

void glClear(GLbitfield mask) {
    GlContext& g = ctx();
    if (mask & ~(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT | GL_ACCUM_BUFFER_BIT))
        return set_err(GL_INVALID_VALUE);
    if (dl_record(DlOp{DlOpKind::kClear, mask, {}})) return;
    if (begin_reject()) return;
    if (!g.ready || !fb_raster_ok()) return;
    flush_tris();
    if (mask & GL_ACCUM_BUFFER_BIT) accum_clear();
    uint32_t win_bos[kMaxDrawBuffers] = {};
    const uint32_t nwin = g.bound_fbo ? 0u : window_draw_bos(g, win_bos);
    if ((mask & GL_STENCIL_BUFFER_BIT) != 0u && !g.bound_fbo) ensure_z24s8();
    // Framebuffer objects and both window buffers always clear through the pipe, one window buffer when the clear
    // has to honour a scissor or write masks
    if (glsl_clear(mask, g.bound_fbo != 0u || nwin > 1u)) return;
    if (!g.color_mask_all) mask &= ~static_cast<GLbitfield>(GL_COLOR_BUFFER_BIT);
    const uint32_t zbo = active_zs_bo(g);
    const bool has_d = zbo != 0u && active_has_depth(g), has_s = zbo != 0u && active_zs_24s8(g) && active_has_stencil(g);
    if (g.scissor_en) {
        const bool clr_c = (mask & GL_COLOR_BUFFER_BIT) != 0u && g.color_mask_all;
        const bool clr_d = (mask & GL_DEPTH_BUFFER_BIT) != 0u && g.depth_write && has_d;
        const bool clr_s = (mask & GL_STENCIL_BUFFER_BIT) != 0u && has_s && g.stencil_writemask != 0u;
        if (g.sc_w > 0u && g.sc_h > 0u && (clr_c || clr_d || clr_s)) {
            const uint32_t x0 = g.sc_x, y0 = g.sc_y;
            const uint32_t x1 = g.sc_x + g.sc_w, y1 = g.sc_y + g.sc_h;
            const uint32_t target = active_color_bo(g);
            if (clr_s) {
                cs_reserve(32u);
                cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dSetStencil, 8u));
                cs_push(7u); // GL_ALWAYS
                cs_push(static_cast<uint32_t>(g.clear_stencil));
                cs_push(0xFFu);
                cs_push(static_cast<uint32_t>(g.stencil_writemask));
                cs_push(2u); // GL_REPLACE
                cs_push(2u);
                cs_push(2u);
            }
            uint32_t fl = 0u;
            if (!clr_c) fl |= abi::k3dStateNoColorWrite;
            if (clr_d)  fl |= abi::k3dStateDepthTest | abi::k3dStateDepthAlways | abi::k3dStateDepthWrite;
            if (clr_s)  fl |= abi::k3dStateStencilTest;
            cs_reserve(12u);
            cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dSetState, 3u));
            cs_push(zbo);
            cs_push(fl);
            const size_t words = 3u + 2u * 12u;
            cs_reserve(words * 4u);
            cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dDrawTrisZ, static_cast<uint16_t>(words)));
            cs_push(target);
            cs_push(2u);
            const uint32_t col = g.clear_rgb;
            const uint32_t cz = clr_d ? static_cast<uint32_t>(g.clear_z16) : 0u;
            auto emit_v = [&](uint32_t vx, uint32_t vy) {
                cs_push(vx); cs_push(vy); cs_push(cz); cs_push(col);
            };
            emit_v(x0, y0); emit_v(x1, y0); emit_v(x1, y1);
            emit_v(x0, y0); emit_v(x1, y1); emit_v(x0, y1);
            g.state_dirty = true;
            if (clr_s) g.stencil_dirty = true;
        }
        return;
    }
    for (uint32_t i = 0; (mask & GL_COLOR_BUFFER_BIT) != 0u && i < (g.bound_fbo ? 1u : nwin); ++i) {
        if (!g.bound_fbo && !win_bos[i]) continue;
        cs_reserve(12u);
        cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dClear, 3u));
        cs_push(g.bound_fbo ? active_color_bo(g) : win_bos[i]);
        cs_push(g.clear_rgb);
    }
    const bool clr_d = (mask & GL_DEPTH_BUFFER_BIT) != 0u && has_d;
    const bool clr_s = (mask & GL_STENCIL_BUFFER_BIT) != 0u && has_s;
    if ((clr_d || clr_s) && zbo != 0u) {
        if (active_zs_24s8(g)) {
            cs_reserve(16u);
            const uint32_t z24_s8 = (static_cast<uint32_t>(g.clear_stencil) << 24) | (g.clear_z24 & 0x00FFFFFFu);
            const uint32_t cmask  = (clr_d ? 1u : 0u) | (clr_s ? 2u : 0u);
            cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dClearDepthStencil, 4u));
            cs_push(zbo);
            cs_push(z24_s8);
            cs_push(cmask);
        } else if (clr_d) {
            cs_reserve(12u);
            cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::k3dClearDepth, 3u));
            cs_push(zbo);
            cs_push(static_cast<uint32_t>(g.clear_z16));
        }
    }
}

uint64_t glint::eval_cap_mask() {
    bool unit;
    uint64_t m = uint64_t{1} << misc_cap_bit(GL_AUTO_NORMAL, unit);
    for (GLenum c = GL_MAP1_COLOR_4; c <= GL_MAP1_VERTEX_4; ++c) m |= uint64_t{1} << misc_cap_bit(c, unit);
    for (GLenum c = GL_MAP2_COLOR_4; c <= GL_MAP2_VERTEX_4; ++c) m |= uint64_t{1} << misc_cap_bit(c, unit);
    return m;
}

// State groups an enable belongs to
static uint32_t cap_groups(GLenum cap) {
    if (cap == GL_DEPTH_TEST || cap == GL_STENCIL_TEST || cap == GL_BLEND || cap == GL_SCISSOR_TEST) return kSgFrag;
    if (tex_tgt(cap) != kTgtCount) return kSgTex | kSgFf;
    if (cap == GL_CULL_FACE || cap == GL_VERTEX_PROGRAM_POINT_SIZE || cap == GL_POLYGON_OFFSET_FILL ||
        cap == GL_POLYGON_OFFSET_LINE || cap == GL_POLYGON_OFFSET_POINT)
        return kSgRaster;
    if (cap == GL_ALPHA_TEST || cap == GL_FOG || cap == GL_COLOR_SUM || cap == GL_NORMALIZE || cap == GL_RESCALE_NORMAL ||
        (cap >= GL_LIGHT0 && cap < GL_LIGHT0 + kMaxGlLights))
        return kSgFf;
    if (cap == GL_LIGHTING || (cap >= GL_CLIP_PLANE0 && cap < GL_CLIP_PLANE0 + kMaxClipPlanes)) return kSgRaster | kSgFf;
    if (cap == GL_COLOR_MATERIAL) return kSgFf | kSgBuiltin;
    if (cap == GL_VERTEX_ARRAY || cap == GL_COLOR_ARRAY || cap == GL_NORMAL_ARRAY || cap == GL_TEXTURE_COORD_ARRAY ||
        cap == GL_SECONDARY_COLOR_ARRAY || cap == GL_FOG_COORD_ARRAY || cap == GL_EDGE_FLAG_ARRAY || cap == GL_INDEX_ARRAY)
        return 0u;
    if (cap == GL_TEXTURE_CUBE_MAP_SEAMLESS) return kSgTex;
    if (cap == GL_PRIMITIVE_RESTART || cap == GL_PRIMITIVE_RESTART_FIXED_INDEX || cap == GL_DEBUG_OUTPUT || cap == GL_DEBUG_OUTPUT_SYNCHRONOUS) return 0u;
    if (cap == GL_MULTISAMPLE) return kSgRaster | kSgFrag;
    if (cap == GL_SAMPLE_ALPHA_TO_COVERAGE || cap == GL_SAMPLE_MASK || cap == GL_SAMPLE_SHADING) return kSgFrag;
    return kSgAll;
}

static void set_gl_cap(GLenum cap, bool en, const char* where) {
    GlContext& g = ctx();
    state_changed(cap_groups(cap));
    if (g.in_begin) return set_err(GL_INVALID_OPERATION, where);
    auto apply = [&](bool& field, bool mark_state, bool mark_fog = false) {
        if (field == en) return;
        flush_tris();
        field = en;
        if (mark_state) g.state_dirty = true;
        if (mark_fog) g.fog_dirty = true;
    };
    if (cap == GL_DEPTH_TEST)                 apply(g.depth_test, true);
    else if (cap == GL_STENCIL_TEST) {
        if (en) ensure_z24s8();
        if (g.stencil_test == en) return;
        flush_tris();
        g.stencil_test = en;
        g.state_dirty = true;
        if (en) g.stencil_dirty = true;
    }
    else if (tex_tgt(cap) < kTgtFixed && fixed_target_ok(tex_tgt(cap))) apply(g.tex_units[g.active_tex_unit].tex_en[tex_tgt(cap)], true);
    else if (cap == GL_CULL_FACE)             apply(g.cull_en, false);
    else if (cap == GL_BLEND)                 blend_enable(0, kMaxDrawBuffers, en);
    else if (cap == GL_SCISSOR_TEST)          scissor_enable(0, kMaxViewports, en);
    else if (cap == GL_COLOR_SUM)             apply(g.color_sum_en, true);
    else if (cap == GL_ALPHA_TEST)            apply(g.alpha_test, true);
    else if (cap == GL_LIGHTING)              apply(g.lighting_en, false);
    else if (cap == GL_COLOR_MATERIAL)        apply(g.color_mat_en, false), color_material_apply();
    // Client array enables through glEnable, as compatibility profiles accept (Mesa _mesa_set_enable)
    else if (cap == GL_VERTEX_ARRAY || cap == GL_COLOR_ARRAY || cap == GL_NORMAL_ARRAY || cap == GL_TEXTURE_COORD_ARRAY ||
             cap == GL_SECONDARY_COLOR_ARRAY || cap == GL_FOG_COORD_ARRAY || cap == GL_EDGE_FLAG_ARRAY ||
             cap == GL_INDEX_ARRAY)
        en ? glEnableClientState(cap) : glDisableClientState(cap);
    else if (cap == GL_NORMALIZE)             apply(g.normalize_en, false);
    else if (cap == GL_RESCALE_NORMAL)        apply(g.rescale_norm_en, false);
    else if (cap == GL_FOG)                   apply(g.fog_en, false, true);
    else if (cap == GL_MULTISAMPLE)           apply(g.multisample_en, false);
    else if (cap == GL_VERTEX_PROGRAM_POINT_SIZE) g.prog_point_size = en;
    else if (cap == GL_DEBUG_OUTPUT || cap == GL_DEBUG_OUTPUT_SYNCHRONOUS) debug_enable(cap, en);
    else if (cap == GL_SAMPLE_ALPHA_TO_COVERAGE) apply(g.sample_cov_en, false);
    else if (cap == GL_POLYGON_OFFSET_FILL)    apply(g.poly_offset_fill, false);
    else if (cap == GL_POLYGON_OFFSET_LINE)    apply(g.poly_offset_line, false);
    else if (cap == GL_POLYGON_OFFSET_POINT)   apply(g.poly_offset_point, false);
    else if (cap >= GL_CLIP_PLANE0 && cap < GL_CLIP_PLANE0 + kMaxClipPlanes) {
        const uint8_t bit = static_cast<uint8_t>(1u << (cap - GL_CLIP_PLANE0));
        if (en) g.clip_plane_mask |= bit;
        else    g.clip_plane_mask &= static_cast<uint8_t>(~bit);
    }
    else if (cap >= GL_LIGHT0 && cap < GL_LIGHT0 + kMaxGlLights) {
        apply(g.lights[cap - GL_LIGHT0].enabled, false);
    } else {
        bool unit;
        const int b = misc_cap_bit(cap, unit);
        if (b < 0 || (cap == GL_FRAMEBUFFER_SRGB && !srgb_ok()) || (cap == GL_RASTERIZER_DISCARD && !xfb_ok()) ||
            (cap == GL_PRIMITIVE_RESTART && !restart_ok()) || (cap == GL_PRIMITIVE_RESTART_FIXED_INDEX && !es3_ok()) || (cap == GL_SAMPLE_SHADING && !sample_shading_ok())) return set_err(GL_INVALID_ENUM, where);
        uint8_t& u = g.tex_units[g.active_tex_unit].gen_en;
        flush_tris();
        if (unit) u = static_cast<uint8_t>(en ? u | 1u << b : u & ~(1u << b));
        else g.misc_caps = en ? g.misc_caps | uint64_t{1} << b : g.misc_caps & ~(uint64_t{1} << b);
    }
}

void glEnable(GLenum cap) {
    if (cap_removed(cap)) return set_err(GL_INVALID_ENUM);
    if (dl_record(DlOp{DlOpKind::kEnable, cap, {}})) return;
    if (begin_reject()) return;
    set_gl_cap(cap, true);
}

void glDisable(GLenum cap) {
    if (cap_removed(cap)) return set_err(GL_INVALID_ENUM);
    if (dl_record(DlOp{DlOpKind::kDisable, cap, {}})) return;
    if (begin_reject()) return;
    set_gl_cap(cap, false);
}

// Enable state of cap, -1 when cap is no GL 2.1 enable
static int cap_state(GLenum cap) {
    const GlContext& g = ctx();
    if (cap_removed(cap)) return -1;
    if (cap == GL_PRIMITIVE_RESTART_NV && restart_ok()) cap = GL_PRIMITIVE_RESTART;
    if (cap == GL_DEPTH_TEST)                 return g.depth_test ? 1 : 0;
    if (cap == GL_STENCIL_TEST)               return g.stencil_test ? 1 : 0;
    if (tex_tgt(cap) < kTgtFixed)             return g.tex_units[g.active_tex_unit].tex_en[tex_tgt(cap)] ? 1 : 0;
    if (cap == GL_CULL_FACE)                  return g.cull_en ? 1 : 0;
    if (cap == GL_BLEND)                      return g.blend[0].en ? 1 : 0;
    if (cap == GL_SCISSOR_TEST)               return g.scissor_en ? 1 : 0;
    if (cap == GL_ALPHA_TEST)                 return g.alpha_test ? 1 : 0;
    if (cap == GL_LIGHTING)                   return g.lighting_en ? 1 : 0;
    if (cap == GL_COLOR_MATERIAL)             return g.color_mat_en ? 1 : 0;
    if (cap == GL_NORMALIZE)                  return g.normalize_en ? 1 : 0;
    if (cap == GL_RESCALE_NORMAL)             return g.rescale_norm_en ? 1 : 0;
    if (cap == GL_FOG)                        return g.fog_en ? 1 : 0;
    if (cap == GL_MULTISAMPLE)                return g.multisample_en ? 1 : 0;
    if (cap == GL_SAMPLE_ALPHA_TO_COVERAGE)   return g.sample_cov_en ? 1 : 0;
    if (cap == GL_VERTEX_PROGRAM_POINT_SIZE)  return g.prog_point_size ? 1 : 0;
    if (cap == GL_POLYGON_OFFSET_FILL)        return g.poly_offset_fill ? 1 : 0;
    if (cap == GL_POLYGON_OFFSET_LINE)        return g.poly_offset_line ? 1 : 0;
    if (cap == GL_POLYGON_OFFSET_POINT)       return g.poly_offset_point ? 1 : 0;
    if (cap >= GL_CLIP_PLANE0 && cap < GL_CLIP_PLANE0 + kMaxClipPlanes)
        return ((g.clip_plane_mask >> (cap - GL_CLIP_PLANE0)) & 1u) ? 1 : 0;
    if (cap >= GL_LIGHT0 && cap < GL_LIGHT0 + kMaxGlLights) return g.lights[cap - GL_LIGHT0].enabled ? 1 : 0;
    if (cap == GL_COLOR_SUM)                  return g.color_sum_en ? 1 : 0;
    if (cap == GL_VERTEX_ARRAY)               return g.va_pos_en ? 1 : 0;
    if (cap == GL_COLOR_ARRAY)                return g.va_col_en ? 1 : 0;
    if (cap == GL_NORMAL_ARRAY)               return g.va_norm_en ? 1 : 0;
    if (cap == GL_SECONDARY_COLOR_ARRAY)      return g.va_sec_en ? 1 : 0;
    if (cap == GL_FOG_COORD_ARRAY)            return g.va_fog_en ? 1 : 0;
    if (cap == GL_TEXTURE_COORD_ARRAY)        return g.tex_units[g.client_tex_unit].va_uv_en ? 1 : 0;
    if (cap == GL_EDGE_FLAG_ARRAY)            return g.va_edge_en ? 1 : 0;
    if (cap == GL_INDEX_ARRAY)                return g.va_idx_en ? 1 : 0;
    if (cap == GL_DEBUG_OUTPUT || cap == GL_DEBUG_OUTPUT_SYNCHRONOUS) return debug_enabled(cap) ? 1 : 0;
    bool unit;
    const int b = misc_cap_bit(cap, unit);
    if (b < 0 || (cap == GL_SAMPLE_SHADING && !sample_shading_ok())) return -1;
    return (unit ? g.tex_units[g.active_tex_unit].gen_en >> b : g.misc_caps >> b) & 1u ? 1 : 0;
}

GLboolean glIsEnabled(GLenum cap) {
    if (begin_reject()) return GL_FALSE;
    const int v = cap_state(cap);
    if (v < 0) set_err(GL_INVALID_ENUM);
    return v > 0 ? GL_TRUE : GL_FALSE;
}

void glFrontFace(GLenum mode) {
    state_changed(kSgRaster);
    if (gl_compile([=] { glFrontFace(mode); })) return;
    if (mode != GL_CW && mode != GL_CCW) { set_err(GL_INVALID_ENUM); return; }
    ctx().front_ccw = (mode == GL_CCW);
}

void glCullFace(GLenum mode) {
    state_changed(kSgRaster);
    if (gl_compile([=] { glCullFace(mode); })) return;
    if (mode == GL_FRONT || mode == GL_BACK || mode == GL_FRONT_AND_BACK) ctx().cull_face = mode;
    if (mode == GL_FRONT) ctx().cull_mode = CullMode::kFront;
    else if (mode == GL_BACK) ctx().cull_mode = CullMode::kBack;
    else if (mode == GL_FRONT_AND_BACK) ctx().cull_mode = CullMode::kNone;
    else set_err(GL_INVALID_ENUM);
}

void glDepthMask(GLboolean flag) {
    state_changed(kSgFrag);
    if (gl_compile([=] { glDepthMask(flag); })) return;
    GlContext& g = ctx();
    const bool dw = (flag != GL_FALSE);
    if (g.depth_write == dw) return;
    flush_tris();
    g.depth_write = dw;
    g.state_dirty = true;
}

void glShadeModel(GLenum mode) {
    if (core_rejects()) return;
    state_changed(kSgRaster);
    if (dl_record(DlOp{DlOpKind::kShadeModel, mode, {}})) return;
    if (begin_reject()) return;
    if (mode != GL_FLAT && mode != GL_SMOOTH) { set_err(GL_INVALID_ENUM); return; }
    flush_tris();
    ctx().shade_model = mode;
}

void glProvokingVertexEXT(GLenum mode) {
    if (gl_compile([=] { glProvokingVertexEXT(mode); })) return;
    if (mode != GL_FIRST_VERTEX_CONVENTION && mode != GL_LAST_VERTEX_CONVENTION) return set_err(GL_INVALID_ENUM);
    flush_tris();
    state_changed(kSgRaster);
    ctx().provoking = mode;
}

// GL_ARB_color_buffer_float
void glClampColor(GLenum target, GLenum clamp) {
    if (gl_compile([=] { glClampColor(target, clamp); })) return;
    if (enum_removed(target) || target < GL_CLAMP_VERTEX_COLOR || target > GL_CLAMP_READ_COLOR ||
        (clamp != GL_TRUE && clamp != GL_FALSE && clamp != GL_FIXED_ONLY))
        return set_err(GL_INVALID_ENUM);
    flush_tris();
    state_changed(kSgAll);
    ctx().clamp_color[target - GL_CLAMP_VERTEX_COLOR] = clamp;
    ctx().state_dirty = true;
}

void glPolygonMode(GLenum face, GLenum mode) {
    state_changed(kSgRaster);
    if (gl_compile([=] { glPolygonMode(face, mode); })) return;
    if ((mode != GL_POINT && mode != GL_LINE && mode != GL_FILL) || (ctx().core && face != GL_FRONT_AND_BACK)) { set_err(GL_INVALID_ENUM); return; }
    GlContext& g = ctx();
    if (face == GL_FRONT) { g.poly_mode_front = mode; g.poly_mode = mode; }
    else if (face == GL_BACK) { g.poly_mode_back = mode; }
    else if (face == GL_FRONT_AND_BACK) { g.poly_mode_front = g.poly_mode_back = g.poly_mode = mode; }
    else set_err(GL_INVALID_ENUM);
}

void glPointSize(GLfloat size) {
    state_changed(kSgRaster | kSgFf | kSgBuiltin);
    if (gl_compile([=] { glPointSize(size); })) return;
    if (size <= 0.0f) { set_err(GL_INVALID_VALUE); return; }
    ctx().point_size = size;
}

void glLineWidth(GLfloat width) {
    state_changed(kSgRaster);
    if (gl_compile([=] { glLineWidth(width); })) return;
    if (width <= 0.0f || (ctx().core && ctx().fwd_compat && width > 1.0f)) { // wide lines are deprecated
        set_err(GL_INVALID_VALUE); return; }
    ctx().line_width = width;
}

namespace {
// Hint slot of a glHint target (GL 2.1 table 5.7), kHints if unknown
size_t hint_slot(GLenum target) {
    constexpr GLenum kTargets[kHints] = {GL_PERSPECTIVE_CORRECTION_HINT, GL_POINT_SMOOTH_HINT, GL_LINE_SMOOTH_HINT,
                                         GL_POLYGON_SMOOTH_HINT, GL_FOG_HINT, GL_GENERATE_MIPMAP_HINT,
                                         GL_TEXTURE_COMPRESSION_HINT, GL_FRAGMENT_SHADER_DERIVATIVE_HINT};
    for (size_t i = 0; i < kHints; ++i)
        if (kTargets[i] == target) return i;
    return kHints;
}
} // namespace

void glHint(GLenum target, GLenum mode) {
    if (gl_compile([=] { glHint(target, mode); })) return;
    const size_t slot = hint_slot(target);
    if (slot == kHints || enum_removed(target) || (mode != GL_FASTEST && mode != GL_NICEST && mode != GL_DONT_CARE))
        return set_err(GL_INVALID_ENUM);
    ctx().hints[slot] = mode;
}

void glPixelStorei(GLenum pname, GLint param) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (pname == GL_UNPACK_ALIGNMENT) {
        if (param != 1 && param != 2 && param != 4 && param != 8) { set_err(GL_INVALID_VALUE); return; }
        g.unpack_align = static_cast<uint32_t>(param);
    } else if (pname == GL_UNPACK_ROW_LENGTH) {
        if (param < 0) { set_err(GL_INVALID_VALUE); return; }
        g.unpack_row_len = static_cast<uint32_t>(param);
    } else if (pname == GL_UNPACK_SKIP_PIXELS) {
        if (param < 0) { set_err(GL_INVALID_VALUE); return; }
        g.unpack_skip_px = static_cast<uint32_t>(param);
    } else if (pname == GL_UNPACK_SKIP_ROWS) {
        if (param < 0) { set_err(GL_INVALID_VALUE); return; }
        g.unpack_skip_rows = static_cast<uint32_t>(param);
    } else if (pname == GL_PACK_ALIGNMENT) {
        if (param != 1 && param != 2 && param != 4 && param != 8) { set_err(GL_INVALID_VALUE); return; }
        g.pack_align = static_cast<uint32_t>(param);
    } else if (pname == GL_PACK_ROW_LENGTH) {
        if (param < 0) { set_err(GL_INVALID_VALUE); return; }
        g.pack_row_len = static_cast<uint32_t>(param);
    } else if (pname == GL_PACK_SKIP_PIXELS) {
        if (param < 0) { set_err(GL_INVALID_VALUE); return; }
        g.pack_skip_px = static_cast<uint32_t>(param);
    } else if (pname == GL_PACK_SKIP_ROWS) {
        if (param < 0) { set_err(GL_INVALID_VALUE); return; }
        g.pack_skip_rows = static_cast<uint32_t>(param);
    } else if (pname == GL_UNPACK_LSB_FIRST) {
        g.unpack_lsb = param != 0;
    } else if (pname == GL_UNPACK_SWAP_BYTES || pname == GL_PACK_SWAP_BYTES) {
        (pname == GL_UNPACK_SWAP_BYTES ? g.unpack_swap : g.pack_swap) = param != 0;
    } else if (pname == GL_UNPACK_IMAGE_HEIGHT || pname == GL_UNPACK_SKIP_IMAGES) {
        if (param < 0) { set_err(GL_INVALID_VALUE); return; }
        (pname == GL_UNPACK_IMAGE_HEIGHT ? g.unpack_img_height : g.unpack_skip_imgs) = static_cast<uint32_t>(param);
    } else if (pname == GL_PACK_IMAGE_HEIGHT || pname == GL_PACK_SKIP_IMAGES) {
        if (param < 0) { set_err(GL_INVALID_VALUE); return; }
        (pname == GL_PACK_IMAGE_HEIGHT ? g.pack_img_height : g.pack_skip_imgs) = static_cast<uint32_t>(param);
    } else if (pname >= GL_UNPACK_COMPRESSED_BLOCK_WIDTH && pname <= GL_PACK_COMPRESSED_BLOCK_SIZE && has_glsl(g)) {
        if (param < 0) { set_err(GL_INVALID_VALUE); return; }
        const uint32_t i = pname - GL_UNPACK_COMPRESSED_BLOCK_WIDTH;
        (i < 4u ? g.unpack_block : g.pack_block)[i & 3u] = static_cast<uint32_t>(param);
    } else if (pname == GL_PACK_LSB_FIRST) {
        g.pack_lsb = param != 0;
    } else {
        set_err(GL_INVALID_ENUM);
    }
}

void glPixelZoom(GLfloat xfactor, GLfloat yfactor) {
    if (core_rejects()) return;
    if (gl_compile([=] { glPixelZoom(xfactor, yfactor); })) return;
    ctx().zoom_x = xfactor, ctx().zoom_y = yfactor;
}

void glClipPlane(GLenum plane, const GLdouble* equation) {
    if (core_rejects()) return;
    state_changed(kSgBuiltin);
    if (gl_compile_data(equation, 4u * sizeof(GLdouble), [=](const void* d_) { glClipPlane(plane, static_cast<const GLdouble*>(d_)); })) return;
    if (plane < GL_CLIP_PLANE0 || plane >= GL_CLIP_PLANE0 + kMaxClipPlanes) { set_err(GL_INVALID_ENUM); return; }
    if (!equation) return;
    GlContext& g = ctx();
    // Stored in eye space: the plane row vector times the inverse of the current modelview
    const Mat4 inv = mat_inverse(g.mv_stack[g.mv_top]);
    float* d = g.clip_planes[plane - GL_CLIP_PLANE0];
    for (int c = 0; c < 4; ++c) {
        double v = 0.0;
        for (int r = 0; r < 4; ++r) v += equation[r] * inv.m[c * 4 + r];
        d[c] = static_cast<float>(v);
    }
}

void glGetClipPlane(GLenum plane, GLdouble* equation) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    if (plane < GL_CLIP_PLANE0 || plane >= GL_CLIP_PLANE0 + kMaxClipPlanes) { set_err(GL_INVALID_ENUM); return; }
    if (!equation) return;
    for (int i = 0; i < 4; ++i) equation[i] = ctx().clip_planes[plane - GL_CLIP_PLANE0][i];
}

namespace {
// Owned copy of a pixel map; an empty map stays unallocated
void copy_map(DynArray<float>& d, const DynArray<float>& m) {
    d = DynArray<float>{};
    if (m.count && d.resize(m.count)) __builtin_memcpy(d.data, m.data, m.count * sizeof(float));
}
} // namespace

void glPushAttrib(GLbitfield mask) {
    if (core_rejects()) return;
    if (gl_compile([=] { glPushAttrib(mask); })) return;
    GlContext& g = ctx();
    const size_t n = g.attrib_stack.count;
    if (n >= kMaxAttribStack || !g.attrib_stack.resize(n + 1u)) { set_err(GL_STACK_OVERFLOW); return; }
    SavedAttrib& s = g.attrib_stack[n];
    s.mask = mask;
    s.depth_test = g.depth_test; s.cull_en = g.cull_en;
    s.multisample_en = g.multisample_en; s.sample_cov_en = g.sample_cov_en; s.prog_point_size = g.prog_point_size;
    s.sample_mask = g.sample_mask, s.min_sample_shading = g.min_sample_shading;
    s.sample_cov_val = g.sample_cov_val; s.sample_cov_inv = g.sample_cov_inv;
    s.scissor_en = g.scissor_en; s.alpha_test = g.alpha_test; s.color_sum_en = g.color_sum_en;
    s.lighting_en = g.lighting_en; s.color_mat_en = g.color_mat_en;
    s.normalize_en = g.normalize_en; s.rescale_norm_en = g.rescale_norm_en;
    s.fog_en = g.fog_en; s.stencil_test = g.stencil_test;
    s.poly_offset_fill = g.poly_offset_fill; s.poly_offset_line = g.poly_offset_line;
    s.poly_offset_point = g.poly_offset_point; s.clip_plane_mask = g.clip_plane_mask;
    s.clip_upper = g.clip_upper, s.clip_zero = g.clip_zero;
    for (size_t i = 0; i < kMaxGlLights; ++i) s.lights[i] = g.lights[i];
    s.misc_caps = g.misc_caps, s.point = g, s.pixel = g, s.read_buffer = g.read_buffer;
    if (mask & GL_PIXEL_MODE_BIT)
        for (size_t i = 0; i < kPixelMaps; ++i) copy_map(s.pixel_maps[i], g.pixel_maps[i]);
    s.mat_mode = g.mat_mode, s.list_base = g.list_base;
    for (size_t i = 0; i < kHints; ++i) s.hints[i] = g.hints[i];
    __builtin_memcpy(s.clip_planes, g.clip_planes, sizeof(s.clip_planes));
    s.eval_caps = g.misc_caps, s.grid1_n = g.grid1_n;
    for (int i = 0; i < 2; ++i) {
        s.grid2_n[i] = g.grid2_n[i], s.grid1_u[i] = g.grid1_u[i];
        s.grid2_u[i] = g.grid2_u[i], s.grid2_v[i] = g.grid2_v[i];
    }
    for (size_t u = 0; u < kMaxTexUnits; ++u) {
        for (uint32_t k = 0; k < kTgtCount; ++k)
            s.tex_en[u][k] = g.tex_units[u].tex_en[k], s.bound_tex[u][k] = g.tex_units[u].bound[k];
    for (size_t u = 0; u < kMaxTexUnits; ++u) s.sampler[u] = g.tex_units[u].sampler;
        s.gen_en[u] = g.tex_units[u].gen_en, s.env[u] = g.tex_units[u];
        for (uint32_t c = 0; c < 4; ++c) {
            s.gen_mode[u][c] = g.tex_units[u].gen_mode[c];
            for (int i = 0; i < 4; ++i)
                s.gen_obj[u][c][i] = g.tex_units[u].gen_obj[c][i], s.gen_eye[u][c][i] = g.tex_units[u].gen_eye[c][i];
        }
    }
    // Parameters of the bound texture objects only when they are restored
    if (mask & GL_TEXTURE_BIT)
        for (size_t u = 0; u < kMaxTexUnits; ++u)
            for (uint32_t k = 0; k < kTgtCount; ++k)
                if (const GlTexture* t = find_tex(g, g.tex_units[u].bound[k])) s.params[u][k] = *t;
    s.cur_r = g.cur_r; s.cur_g = g.cur_g; s.cur_b = g.cur_b; s.cur_a = g.cur_a;
    s.cur_nx = g.cur_nx; s.cur_ny = g.cur_ny; s.cur_nz = g.cur_nz;
    s.cur_sec_r = g.cur_sec_r; s.cur_sec_g = g.cur_sec_g; s.cur_sec_b = g.cur_sec_b;
    s.cur_fog_coord = g.cur_fog_coord, s.cur_index = g.cur_index;
    for (size_t u = 0; u < kMaxTexCoords; ++u) {
        const GlTexUnit& tu = g.tex_units[u];
        s.cur_tex[u][0] = tu.cur_u, s.cur_tex[u][1] = tu.cur_v, s.cur_tex[u][2] = tu.cur_r, s.cur_tex[u][3] = tu.cur_q;
    }
    __builtin_memcpy(s.attr_cur, g.attr_cur, sizeof(s.attr_cur));
    __builtin_memcpy(s.raster_pos, g.raster_pos, sizeof(s.raster_pos));
    __builtin_memcpy(s.raster_color, g.raster_color, sizeof(s.raster_color));
    __builtin_memcpy(s.raster_color2, g.raster_color2, sizeof(s.raster_color2));
    __builtin_memcpy(s.raster_tex, g.raster_tex, sizeof(s.raster_tex));
    s.raster_dist = g.raster_dist, s.raster_index = g.raster_index, s.raster_valid = g.raster_valid;
    s.edge_flag = g.edge_flag;
    s.vp = g.vp;
    s.sc_x = g.sc_x; s.sc_y = g.sc_y; s.sc_w = g.sc_w; s.sc_h = g.sc_h;
    s.vp_gl_y = g.vp_gl_y;
    for (int i = 0; i < 4; ++i) s.sc_gl[i] = g.sc_gl[i];
    __builtin_memcpy(s.more_vp, g.more_vp, sizeof(s.more_vp)), __builtin_memcpy(s.more_sc, g.more_sc, sizeof(s.more_sc));
    s.more_sc_en = g.more_sc_en;
    s.blending = g;
    s.alpha_func = g.alpha_func; s.alpha_ref = g.alpha_ref;
    for (int i = 0; i < 3; ++i) s.clamp_color[i] = g.clamp_color[i];
    for (uint32_t i = 0; i < kMaxDrawBuffers; ++i) s.draw_bufs[i] = g.draw_bufs[i];
    for (int i = 0; i < 4; ++i) { s.blend_color[i] = g.blend_color[i]; s.clear_color[i] = g.clear_color[i]; s.clear_int[i] = g.clear_int[i]; }
    s.logic_op = g.logic_op;
    s.clear_rgb = g.clear_rgb, s.clear_index = g.clear_index, s.index_mask = g.index_mask;
    for (int i = 0; i < 4; ++i) s.clear_accum[i] = g.clear_accum[i];
    s.depth_write = g.depth_write; s.depth_func = g.depth_func; s.clear_depth = g.clear_depth;
    s.clear_z16 = g.clear_z16; s.clear_z24 = g.clear_z24;
    s.stencil_func = g.stencil_func; s.stencil_sfail = g.stencil_sfail;
    s.stencil_zfail = g.stencil_zfail; s.stencil_zpass = g.stencil_zpass;
    s.stencil_ref = g.stencil_ref; s.stencil_mask = g.stencil_mask;
    s.stencil_writemask = g.stencil_writemask; s.clear_stencil = g.clear_stencil;
    s.stencil_back_func = g.stencil_back_func, s.stencil_back_sfail = g.stencil_back_sfail;
    s.stencil_back_zfail = g.stencil_back_zfail, s.stencil_back_zpass = g.stencil_back_zpass;
    s.stencil_back_ref = g.stencil_back_ref, s.stencil_back_mask = g.stencil_back_mask;
    s.stencil_back_writemask = g.stencil_back_writemask;
    s.front_ccw = g.front_ccw; s.cull_mode = g.cull_mode; s.cull_face = g.cull_face;
    s.poly_mode = g.poly_mode; s.poly_mode_front = g.poly_mode_front; s.poly_mode_back = g.poly_mode_back;
    s.poly_offset_factor = g.poly_offset_factor; s.poly_offset_units = g.poly_offset_units; s.poly_offset_clamp = g.poly_offset_clamp;
    s.line_stipple_pattern = g.line_stipple_pattern, s.line_stipple_factor = g.line_stipple_factor;
    for (int i = 0; i < 32; ++i) s.poly_stipple[i] = g.poly_stipple[i];
    s.provoking = g.provoking; s.line_width = g.line_width;
    s.shade_model = g.shade_model; s.color_mat_mode = g.color_mat_mode; s.mat = g.mat;
    s.mat_back = g.mat_back, s.color_mat_face = g.color_mat_face, s.color_ctrl = g.color_ctrl;
    s.light_two_side = g.light_two_side, s.light_local_viewer = g.light_local_viewer;
    for (int i = 0; i < 4; ++i) s.light_model_amb[i] = g.light_model_amb[i];
    s.fog_mode = g.fog_mode, s.fog_coord_src = g.fog_coord_src; s.fog_start = g.fog_start; s.fog_end = g.fog_end; s.fog_density = g.fog_density;
    s.fog_index = g.fog_index;
    for (int i = 0; i < 4; ++i) s.fog_color[i] = g.fog_color[i];
    s.active_tex_unit = g.active_tex_unit;
}

void glPopAttrib() {
    if (core_rejects()) return;
    state_changed(kSgAll);
    if (gl_compile([=] { glPopAttrib(); })) return;
    GlContext& g = ctx();
    if (g.attrib_stack.count == 0u) { set_err(GL_STACK_UNDERFLOW); return; }
    flush_tris();
    SavedAttrib& s = g.attrib_stack[--g.attrib_stack.count];
    const GLbitfield m = s.mask;
    // Enables of a group that live in misc_caps
    auto caps = [&](auto... cap) {
        bool unit;
        const uint64_t bits = ((uint64_t{1} << misc_cap_bit(cap, unit)) | ...);
        g.misc_caps = (g.misc_caps & ~bits) | (s.misc_caps & bits);
    };
    if (m & GL_ENABLE_BIT) {
        g.depth_test = s.depth_test; g.cull_en = s.cull_en;
        for (uint32_t i = 0; i < kMaxDrawBuffers; ++i) g.blend[i].en = s.blending.blend[i].en;
        g.multisample_en = s.multisample_en; g.sample_cov_en = s.sample_cov_en; g.prog_point_size = s.prog_point_size;
        g.scissor_en = s.scissor_en; g.more_sc_en = s.more_sc_en; g.alpha_test = s.alpha_test; g.color_sum_en = s.color_sum_en;
        g.lighting_en = s.lighting_en; g.color_mat_en = s.color_mat_en;
        g.normalize_en = s.normalize_en; g.rescale_norm_en = s.rescale_norm_en;
        g.fog_en = s.fog_en; g.stencil_test = s.stencil_test;
        g.poly_offset_fill = s.poly_offset_fill; g.poly_offset_line = s.poly_offset_line;
        g.poly_offset_point = s.poly_offset_point; g.clip_plane_mask = s.clip_plane_mask;
        for (size_t i = 0; i < kMaxGlLights; ++i) g.lights[i].enabled = s.lights[i].enabled;
        for (size_t u = 0; u < kMaxTexUnits; ++u)
            for (uint32_t k = 0; k < kTgtCount; ++k) g.tex_units[u].tex_en[k] = s.tex_en[u][k];
        for (size_t u = 0; u < kMaxTexUnits; ++u) g.tex_units[u].gen_en = s.gen_en[u];
        g.misc_caps = s.misc_caps;
        for (int i = 0; i < 3; ++i) g.clamp_color[i] = s.clamp_color[i];
    }
    if (m & GL_POINT_BIT) {
        static_cast<GlPointState&>(g) = s.point;
        caps(GL_POINT_SMOOTH, GL_POINT_SPRITE);
    }
    if (m & GL_TRANSFORM_BIT) {
        g.mat_mode = s.mat_mode;
        g.normalize_en = s.normalize_en; g.rescale_norm_en = s.rescale_norm_en; g.clip_plane_mask = s.clip_plane_mask;
        g.clip_upper = s.clip_upper, g.clip_zero = s.clip_zero;
        __builtin_memcpy(g.clip_planes, s.clip_planes, sizeof(g.clip_planes));
        caps(GL_DEPTH_CLAMP);
    }
    if (m & GL_HINT_BIT)
        for (size_t i = 0; i < kHints; ++i) g.hints[i] = s.hints[i];
    if (m & GL_LIST_BIT) g.list_base = s.list_base;
    if (m & GL_MULTISAMPLE_BIT) {
        g.multisample_en = s.multisample_en; g.sample_cov_en = s.sample_cov_en;
        g.sample_cov_val = s.sample_cov_val; g.sample_cov_inv = s.sample_cov_inv; g.sample_mask = s.sample_mask;
        g.min_sample_shading = s.min_sample_shading;
        caps(GL_SAMPLE_ALPHA_TO_ONE, GL_SAMPLE_COVERAGE, GL_SAMPLE_MASK, GL_SAMPLE_SHADING);
    }
    if (m & GL_PIXEL_MODE_BIT) {
        static_cast<GlPixelMode&>(g) = s.pixel, g.read_buffer = s.read_buffer;
        for (size_t i = 0; i < kPixelMaps; ++i) g.pixel_maps[i].release(), g.pixel_maps[i] = s.pixel_maps[i];
    }
    if (m & GL_EVAL_BIT) {
        const uint64_t em = eval_cap_mask();
        g.misc_caps = (g.misc_caps & ~em) | (s.eval_caps & em), g.grid1_n = s.grid1_n;
        for (int i = 0; i < 2; ++i) {
            g.grid2_n[i] = s.grid2_n[i], g.grid1_u[i] = s.grid1_u[i];
            g.grid2_u[i] = s.grid2_u[i], g.grid2_v[i] = s.grid2_v[i];
        }
    }
    if (m & GL_CURRENT_BIT) {
        g.cur_r = s.cur_r; g.cur_g = s.cur_g; g.cur_b = s.cur_b; g.cur_a = s.cur_a;
        g.cur_nx = s.cur_nx; g.cur_ny = s.cur_ny; g.cur_nz = s.cur_nz;
        g.cur_sec_r = s.cur_sec_r; g.cur_sec_g = s.cur_sec_g; g.cur_sec_b = s.cur_sec_b;
        g.cur_fog_coord = s.cur_fog_coord, g.cur_index = s.cur_index;
        for (size_t u = 0; u < kMaxTexCoords; ++u) {
            GlTexUnit& tu = g.tex_units[u];
            tu.cur_u = s.cur_tex[u][0], tu.cur_v = s.cur_tex[u][1], tu.cur_r = s.cur_tex[u][2], tu.cur_q = s.cur_tex[u][3];
        }
        __builtin_memcpy(g.attr_cur, s.attr_cur, sizeof(s.attr_cur));
        __builtin_memcpy(g.raster_pos, s.raster_pos, sizeof(s.raster_pos));
        __builtin_memcpy(g.raster_color, s.raster_color, sizeof(s.raster_color));
        __builtin_memcpy(g.raster_color2, s.raster_color2, sizeof(s.raster_color2));
        __builtin_memcpy(g.raster_tex, s.raster_tex, sizeof(s.raster_tex));
        g.raster_dist = s.raster_dist, g.raster_index = s.raster_index, g.raster_valid = s.raster_valid;
        g.edge_flag = s.edge_flag;
    }
    if (m & GL_VIEWPORT_BIT) g.vp = s.vp, g.vp_gl_y = s.vp_gl_y, __builtin_memcpy(g.more_vp, s.more_vp, sizeof(g.more_vp));
    if (m & GL_SCISSOR_BIT) {
        g.scissor_en = s.scissor_en, g.more_sc_en = s.more_sc_en;
        __builtin_memcpy(g.more_sc, s.more_sc, sizeof(g.more_sc));
        for (int i = 0; i < 4; ++i) g.sc_gl[i] = s.sc_gl[i];
    }
    if (m & (GL_VIEWPORT_BIT | GL_SCISSOR_BIT)) fb_apply_coords();
    if (m & GL_COLOR_BUFFER_BIT) {
        static_cast<GlBlendState&>(g) = s.blending;
        g.alpha_test = s.alpha_test;
        caps(GL_DITHER, GL_COLOR_LOGIC_OP, GL_INDEX_LOGIC_OP, GL_FRAMEBUFFER_SRGB);
        g.alpha_func = s.alpha_func; g.alpha_ref = s.alpha_ref;
        g.clamp_color[1] = s.clamp_color[1], g.clamp_color[2] = s.clamp_color[2];
        for (uint32_t i = 0; i < kMaxDrawBuffers; ++i) g.draw_bufs[i] = s.draw_bufs[i];
        fb_color_write();
        for (int i = 0; i < 4; ++i) { g.blend_color[i] = s.blend_color[i]; g.clear_color[i] = s.clear_color[i]; g.clear_int[i] = s.clear_int[i]; }
        g.logic_op = s.logic_op;
        g.clear_rgb = s.clear_rgb, g.clear_index = s.clear_index, g.index_mask = s.index_mask;
        g.alpha_dirty = true;
    }
    if (m & GL_ACCUM_BUFFER_BIT)
        for (int i = 0; i < 4; ++i) g.clear_accum[i] = s.clear_accum[i];
    if (m & GL_DEPTH_BUFFER_BIT) {
        g.depth_test = s.depth_test; g.depth_write = s.depth_write; g.depth_func = s.depth_func;
        g.clear_depth = s.clear_depth; g.clear_z16 = s.clear_z16; g.clear_z24 = s.clear_z24;
    }
    if (m & GL_STENCIL_BUFFER_BIT) {
        g.stencil_test = s.stencil_test; g.stencil_func = s.stencil_func;
        g.stencil_sfail = s.stencil_sfail; g.stencil_zfail = s.stencil_zfail; g.stencil_zpass = s.stencil_zpass;
        g.stencil_ref = s.stencil_ref; g.stencil_mask = s.stencil_mask;
        g.stencil_writemask = s.stencil_writemask; g.clear_stencil = s.clear_stencil;
        g.stencil_back_func = s.stencil_back_func, g.stencil_back_sfail = s.stencil_back_sfail;
        g.stencil_back_zfail = s.stencil_back_zfail, g.stencil_back_zpass = s.stencil_back_zpass;
        g.stencil_back_ref = s.stencil_back_ref, g.stencil_back_mask = s.stencil_back_mask;
        g.stencil_back_writemask = s.stencil_back_writemask;
        g.stencil_dirty = true;
    }
    if (m & GL_POLYGON_BIT) {
        g.cull_en = s.cull_en; g.front_ccw = s.front_ccw; g.cull_mode = s.cull_mode; g.cull_face = s.cull_face;
        g.poly_mode = s.poly_mode; g.poly_mode_front = s.poly_mode_front; g.poly_mode_back = s.poly_mode_back;
        g.poly_offset_fill = s.poly_offset_fill; g.poly_offset_line = s.poly_offset_line;
        g.poly_offset_point = s.poly_offset_point;
        g.poly_offset_factor = s.poly_offset_factor; g.poly_offset_units = s.poly_offset_units; g.poly_offset_clamp = s.poly_offset_clamp;
    }
    if (m & GL_POLYGON_BIT) caps(GL_POLYGON_SMOOTH, GL_POLYGON_STIPPLE);
    if (m & GL_LINE_BIT) {
        g.line_width = s.line_width;
        g.line_stipple_pattern = s.line_stipple_pattern, g.line_stipple_factor = s.line_stipple_factor;
        caps(GL_LINE_SMOOTH, GL_LINE_STIPPLE);
    }
    if (m & GL_POLYGON_STIPPLE_BIT)
        for (int i = 0; i < 32; ++i) g.poly_stipple[i] = s.poly_stipple[i];
    if (m & GL_LIGHTING_BIT) {
        g.lighting_en = s.lighting_en; g.color_mat_en = s.color_mat_en;
        g.clamp_color[0] = s.clamp_color[0];
        g.provoking = s.provoking; g.shade_model = s.shade_model; g.color_mat_mode = s.color_mat_mode; g.mat = s.mat;
        g.mat_back = s.mat_back, g.color_mat_face = s.color_mat_face, g.color_ctrl = s.color_ctrl;
        g.light_two_side = s.light_two_side, g.light_local_viewer = s.light_local_viewer;
        for (int i = 0; i < 4; ++i) g.light_model_amb[i] = s.light_model_amb[i];
        for (size_t i = 0; i < kMaxGlLights; ++i) g.lights[i] = s.lights[i];
    }
    if (m & GL_FOG_BIT) {
        g.fog_en = s.fog_en; g.fog_mode = s.fog_mode, g.fog_coord_src = s.fog_coord_src;
        g.fog_start = s.fog_start; g.fog_end = s.fog_end; g.fog_density = s.fog_density, g.fog_index = s.fog_index;
        for (int i = 0; i < 4; ++i) g.fog_color[i] = s.fog_color[i];
        g.color_sum_en = s.color_sum_en;
        g.fog_dirty = true;
    }
    if (m & GL_TEXTURE_BIT) {
        g.active_tex_unit = s.active_tex_unit;
        for (size_t u = 0; u < kMaxTexUnits; ++u) {
            for (uint32_t k = 0; k < kTgtCount; ++k)
                g.tex_units[u].tex_en[k] = s.tex_en[u][k], g.tex_units[u].bound[k] = s.bound_tex[u][k];
            g.tex_units[u].gen_en = s.gen_en[u];
        }
        for (size_t u = 0; u < kMaxTexUnits; ++u) g.tex_units[u].sampler = glIsSampler(s.sampler[u]) ? s.sampler[u] : 0u;
        for (size_t u = 0; u < kMaxTexUnits; ++u)
            for (uint32_t c = 0; c < 4; ++c) {
                static_cast<GlTexEnv&>(g.tex_units[u]) = s.env[u];
                g.tex_units[u].gen_mode[c] = s.gen_mode[u][c];
                for (int i = 0; i < 4; ++i)
                    g.tex_units[u].gen_obj[c][i] = s.gen_obj[u][c][i], g.tex_units[u].gen_eye[c][i] = s.gen_eye[u][c][i];
            }
        // Objects deleted since the push leave the default object bound
        for (size_t u = 0; u < kMaxTexUnits; ++u)
            for (uint32_t k = 0; k < kTgtCount; ++k) {
                uint32_t& b = g.tex_units[u].bound[k];
                GlTexture* t = find_tex(g, b);
                if (b && b < kDefTex && !(t && t->allocated)) t = find_tex(g, b = kDefTex + k);
                if (t && s.params[u][k].min_filter) static_cast<GlTexParams&>(*t) = s.params[u][k];
            }
    }
    g.state_dirty = true;
}

namespace {
// A private front buffer shows its rendering at each flush (GL 2.1 section 5.5)
void present_front() {
    GlContext& g = ctx();
    if (!g.ready || !g.front_present || (g.double_buf && !g.front_drawn)) return;
    g.front_drawn = draws_front(g);
    cs_reserve(28u);
    cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::kPresent, 7u));
    cs_push(window_bo(g, GL_FRONT));
    push_window(g);
    cs_push(0u);
}
} // namespace

void glFlush() {
    if (begin_reject()) return;
    flush_tris(), present_front(), flush_cs(true);
}
void glFinish() {
    if (begin_reject()) return;
    flush_tris(), present_front(), flush_cs(true);
    sync_finish();
    glsl_maps_sync();
}

GLenum glGetError() {
    if (!ctx().ready) return GL_NO_ERROR;
    if (ctx().in_begin) return set_err(GL_INVALID_OPERATION), GL_NO_ERROR;
    const GLenum e = ctx().last_error;
    ctx().last_error = GL_NO_ERROR;
    return ctx().no_error && e != GL_OUT_OF_MEMORY ? GL_NO_ERROR : e;
}

// Largest texture and viewport edge: the programmable pipeline's limit, else the fixed-function BO limit.
uint32_t max_tex_size() {
    const GlContext& g = ctx();
    const uint32_t c = g.glsl ? g.pipe_caps.max_tex_size : 0u;
    return c && c < abi::kMaxTexDim ? c : abi::kMaxTexDim;
}

// 3D textures exist on the programmable pipeline only
uint32_t max_tex_3d_size() {
    const GlContext& g = ctx();
    const uint32_t c = g.glsl ? g.pipe_caps.max_tex3d_size : 0u;
    return c < max_tex_size() ? c : max_tex_size();
}

// Array textures as well
uint32_t glint::max_tex_layers() {
    const GlContext& g = ctx();
    if (!g.glsl || !(g.pipe_caps.features & abi::kPipeFeatTexArray)) return 0u;
    return g.pipe_caps.max_layers ? g.pipe_caps.max_layers : 256u;
}

bool glint::cube_array_ok() {
    return (ctx().pipe_caps.features & abi::kPipeFeatTexCubeArray) && integer_ok() && max_tex_layers() && max_cube_size();
}

bool glint::tgt_ok(uint32_t k) {
    if (k == kTgtBuffer) return tex_buffer_ok();
    if (tgt_ms(k)) return tex_ms_ok();
    if (k == kTgtCubeArray) return cube_array_ok();
    return k < kTgtCount && (k < kTgtFixed || max_tex_layers()) && fixed_target_ok(k);
}

// Cube maps as well, where the pipe samples them
uint32_t glint::max_cube_size() {
    const GlContext& g = ctx();
    if (!g.glsl || !(g.pipe_caps.features & abi::kPipeFeatTexCube)) return 0u;
    const uint32_t c = g.pipe_caps.max_cube_size;
    return c && c < max_tex_size() ? c : max_tex_size();
}

// Rectangle textures: pipe copies of the 2D size limit
uint32_t max_rect_size() { return ctx().glsl && fixed_target_ok(kTgtRect) ? max_tex_size() : 0u; }

const GLubyte* glGetString(GLenum name) {
    if (query_reject()) return nullptr;
    if (name == GL_VENDOR)     return reinterpret_cast<const GLubyte*>("krnl");
    if (name == GL_RENDERER)   return reinterpret_cast<const GLubyte*>(ctx().driver[0] ? ctx().driver : "krnl-sw");
    if (name == GL_VERSION)    return reinterpret_cast<const GLubyte*>(version_string(false));
    if (name == GL_SHADING_LANGUAGE_VERSION && has_glsl(ctx())) return reinterpret_cast<const GLubyte*>(version_string(true));
    if (name == GL_PROGRAM_ERROR_STRING_ARB && ctx().arb) return reinterpret_cast<const GLubyte*>(arb_error_string());
    if (name == GL_EXTENSIONS && !ctx().core) return reinterpret_cast<const GLubyte*>(extension_string());
    set_err(GL_INVALID_ENUM);
    return nullptr;
}

const GLubyte* glGetStringi(GLenum name, GLuint index) {
    if (query_reject()) return nullptr;
    const bool glsl = name == GL_SHADING_LANGUAGE_VERSION && has_glsl(ctx());
    const bool spirv = name == GL_SPIR_V_EXTENSIONS && spirv_ok();
    if (!glsl && !spirv && name != GL_EXTENSIONS) return set_err(GL_INVALID_ENUM), nullptr;
    const char* s = glsl ? glsl_version_text(index) : spirv ? spirv_extension_name(index) : extension_name(index);
    if (!s) set_err(GL_INVALID_VALUE);
    return reinterpret_cast<const GLubyte*>(s);
}

// Float-valued GL 2.1 state without its own query path; returns the number of values, 0 if unknown.
int get_float_state(GLenum pname, GLfloat* p) {
    const GlContext& g = ctx();
    auto put = [p](const float* v, int n) { for (int i = 0; i < n; ++i) p[i] = v[i]; return n; };
    // Fragment colour state reads clamped while fragment colours clamp (GL_ARB_color_buffer_float)
    auto put_color = [p, &g](const float* v, int n) {
        for (int i = 0; i < n; ++i) p[i] = fragment_clamp(g) ? clamp01(v[i]) : v[i];
        return n;
    };
    if (const int v = cap_state(pname); v >= 0) return p[0] = static_cast<float>(v), 1;
    if (const int n = arb_state(pname, p)) return n;
    if (const int n = view_state(pname, p)) return n;
    if (GLint v; debug_state(pname, v)) return p[0] = static_cast<float>(v), 1;
    if (blend_state_name(pname)) return p[0] = static_cast<float>(blend_state(g.blend[0], pname)), 1;
    switch (pname) {
    case GL_ALPHA_TEST_FUNC:               return p[0] = static_cast<float>(g.alpha_func), 1;
    case GL_ALPHA_TEST_REF:                return put_color(&g.alpha_ref, 1);
    case GL_BLEND_COLOR:                   return put_color(g.blend_color, 4);
    case GL_LINE_WIDTH:                    return put(&g.line_width, 1);
    case GL_POLYGON_OFFSET_FACTOR:         return put(&g.poly_offset_factor, 1);
    case GL_POLYGON_OFFSET_UNITS:          return put(&g.poly_offset_units, 1);
    case GL_POLYGON_OFFSET_CLAMP:          return put(&g.poly_offset_clamp, 1);
    case GL_SAMPLE_COVERAGE_VALUE:         return put(&g.sample_cov_val, 1);
    case GL_MIN_SAMPLE_SHADING_VALUE:      return put(&g.min_sample_shading, sample_shading_ok());
    case GL_SAMPLE_COVERAGE_INVERT:        return p[0] = g.sample_cov_inv ? 1.0f : 0.0f, 1;
    case GL_POLYGON_MODE:
        return p[0] = static_cast<float>(g.poly_mode_front), p[1] = static_cast<float>(g.poly_mode_back), 2;
    case GL_RESET_NOTIFICATION_STRATEGY:   return p[0] = static_cast<float>(g.lose_on_reset ? GL_LOSE_CONTEXT_ON_RESET : GL_NO_RESET_NOTIFICATION), has_glsl(g) ? 1 : 0;
    case GL_CONTEXT_ROBUST_ACCESS:         return p[0] = g.robust ? 1.0f : 0.0f, has_glsl(g) ? 1 : 0;
    case GL_CLIP_ORIGIN:                   return p[0] = static_cast<float>(g.clip_upper ? GL_UPPER_LEFT : GL_LOWER_LEFT), has_glsl(g) ? 1 : 0;
    case GL_CLIP_DEPTH_MODE:               return p[0] = static_cast<float>(g.clip_zero ? GL_ZERO_TO_ONE : GL_NEGATIVE_ONE_TO_ONE), has_glsl(g) ? 1 : 0;
    case GL_PROVOKING_VERTEX:              return p[0] = static_cast<float>(g.provoking), 1;
    case GL_PATCH_DEFAULT_OUTER_LEVEL:     return tess_ok() ? put(g.patch_levels, 4) : 0;
    case GL_PATCH_DEFAULT_INNER_LEVEL:     return tess_ok() ? put(g.patch_levels + 4, 2) : 0;
    case GL_MIN_FRAGMENT_INTERPOLATION_OFFSET: return p[0] = -0.5f, gs5_ok();
    case GL_MAX_FRAGMENT_INTERPOLATION_OFFSET: return p[0] = 0.5f, gs5_ok();
    case GL_QUADS_FOLLOW_PROVOKING_VERTEX_CONVENTION: return p[0] = 0.0f, !(g.core && g.version >= 33u); // not in core profiles since 3.3
    case GL_INDEX_BITS:                    return p[0] = 0.0f, 1;
    case GL_ATTRIB_STACK_DEPTH:            return p[0] = static_cast<float>(g.attrib_stack.count), 1;
    case GL_MODELVIEW_STACK_DEPTH:         return p[0] = static_cast<float>(g.mv_top + 1u), 1;
    case GL_PROJECTION_STACK_DEPTH:        return p[0] = static_cast<float>(g.proj_top + 1u), 1;
    case GL_TEXTURE_STACK_DEPTH:
        if (g.active_tex_unit >= kMaxTexCoords) return set_err(GL_INVALID_OPERATION), 0;
        return p[0] = static_cast<float>(g.tex_units[g.active_tex_unit].tex_top + 1u), 1;
    case GL_CURRENT_RASTER_POSITION:       return put(g.raster_pos, 4);
    case GL_CURRENT_RASTER_COLOR:          return put(g.raster_color, 4);
    case GL_CURRENT_RASTER_SECONDARY_COLOR: return put(g.raster_color2, 4);
    case GL_CURRENT_RASTER_TEXTURE_COORDS: case GL_CURRENT_TEXTURE_COORDS: {
        // Per coordinate unit (GL 2.1 section 6.1.2)
        if (g.active_tex_unit >= kMaxTexCoords) return set_err(GL_INVALID_OPERATION), 0;
        if (pname == GL_CURRENT_RASTER_TEXTURE_COORDS) return put(g.raster_tex[g.active_tex_unit], 4);
        const GlTexUnit& tu = g.tex_units[g.active_tex_unit];
        const float c[4] = {tu.cur_u, tu.cur_v, tu.cur_r, tu.cur_q};
        return put(c, 4);
    }
    case GL_CURRENT_RASTER_DISTANCE:       return put(&g.raster_dist, 1);
    case GL_CURRENT_RASTER_INDEX:          return put(&g.raster_index, 1);
    case GL_CURRENT_INDEX:                 return put(&g.cur_index, 1);
    case GL_CURRENT_COLOR: {
        const float c[4] = {g.cur_r, g.cur_g, g.cur_b, g.cur_a};
        return put(c, 4);
    }
    case GL_CURRENT_SECONDARY_COLOR: {
        const float c[4] = {g.cur_sec_r, g.cur_sec_g, g.cur_sec_b, 1.0f};
        return put(c, 4);
    }
    case GL_CURRENT_NORMAL: {
        const float n[3] = {g.cur_nx, g.cur_ny, g.cur_nz};
        return put(n, 3);
    }
    case GL_CURRENT_FOG_COORD:             return put(&g.cur_fog_coord, 1);
    case GL_MODELVIEW_MATRIX: case GL_TRANSPOSE_MODELVIEW_MATRIX: case GL_PROJECTION_MATRIX:
    case GL_TRANSPOSE_PROJECTION_MATRIX: case GL_TEXTURE_MATRIX: case GL_TRANSPOSE_TEXTURE_MATRIX: {
        const bool tex = pname == GL_TEXTURE_MATRIX || pname == GL_TRANSPOSE_TEXTURE_MATRIX;
        if (tex && g.active_tex_unit >= kMaxTexCoords) return set_err(GL_INVALID_OPERATION), 0;
        const GlTexUnit& tu = g.tex_units[g.active_tex_unit];
        const Mat4& m = tex ? tu.tex_stack[tu.tex_top]
                      : pname == GL_PROJECTION_MATRIX || pname == GL_TRANSPOSE_PROJECTION_MATRIX ? g.proj_stack[g.proj_top]
                                                                                                 : g.mv_stack[g.mv_top];
        const bool tr = pname == GL_TRANSPOSE_MODELVIEW_MATRIX || pname == GL_TRANSPOSE_PROJECTION_MATRIX ||
                        pname == GL_TRANSPOSE_TEXTURE_MATRIX;
        for (int k = 0; k < 16; ++k) p[k] = m.m[tr ? (k % 4) * 4 + k / 4 : k];
        return 16;
    }
    case GL_DEPTH_RANGE: {
        const float r[2] = {g.vp.min_depth, g.vp.max_depth};
        return put(r, 2);
    }
    case GL_COLOR_CLEAR_VALUE:      return put_color(g.clear_color, 4);
    case GL_DEPTH_CLEAR_VALUE:      return put(&g.clear_depth, 1);
    case GL_POINT_SIZE:             return put(&g.point_size, 1);
    case GL_POINT_SIZE_MIN:         return put(&g.point_size_min, 1);
    case GL_POINT_SIZE_MAX:         return put(&g.point_size_max, 1);
    case GL_POINT_FADE_THRESHOLD_SIZE: return put(&g.point_fade_thresh, 1);
    case GL_POINT_DISTANCE_ATTENUATION: return put(g.point_atten, 3);
    case GL_FOG_INDEX:              return put(&g.fog_index, 1);
    case GL_VERTEX_ARRAY_BUFFER_BINDING:  return p[0] = static_cast<float>(g.va_pos_vbo), 1;
    case GL_NORMAL_ARRAY_BUFFER_BINDING:  return p[0] = static_cast<float>(g.va_norm_vbo), 1;
    case GL_COLOR_ARRAY_BUFFER_BINDING:   return p[0] = static_cast<float>(g.va_col_vbo), 1;
    case GL_INDEX_ARRAY_BUFFER_BINDING:   return p[0] = static_cast<float>(g.va_idx_vbo), 1;
    case GL_EDGE_FLAG_ARRAY_BUFFER_BINDING: return p[0] = static_cast<float>(g.va_edge_vbo), 1;
    case GL_SECONDARY_COLOR_ARRAY_BUFFER_BINDING: return p[0] = static_cast<float>(g.va_sec_vbo), 1;
    case GL_FOG_COORD_ARRAY_BUFFER_BINDING: return p[0] = static_cast<float>(g.va_fog_vbo), 1;
    case GL_TEXTURE_COORD_ARRAY_BUFFER_BINDING:
        return p[0] = static_cast<float>(g.tex_units[g.client_tex_unit].va_uv_vbo), 1;
    case GL_INDEX_CLEAR_VALUE:             return put(&g.clear_index, 1);
    case GL_LINE_WIDTH_RANGE: case GL_ALIASED_LINE_WIDTH_RANGE: {
        const float r[2] = {1.0f, g.glsl && g.pipe_caps.max_line_width ? __builtin_bit_cast(float, g.pipe_caps.max_line_width)
                                                                        : 16.0f};
        return put(r, 2);
    }
    case GL_POINT_SIZE_GRANULARITY: case GL_LINE_WIDTH_GRANULARITY: {
        const uint32_t v = pname == GL_LINE_WIDTH_GRANULARITY ? g.pipe_caps.line_width_gran : g.pipe_caps.point_size_gran;
        const float r = g.glsl && v ? __builtin_bit_cast(float, v) : 1.0f;
        return put(&r, 1);
    }
    case GL_POINT_SIZE_RANGE: case GL_ALIASED_POINT_SIZE_RANGE: {
        const float r[2] = {1.0f, max_point_size()};
        return put(r, 2);
    }
    case GL_POINT_SPRITE_COORD_ORIGIN:
        p[0] = static_cast<float>(g.sprite_lower_left ? GL_LOWER_LEFT : GL_UPPER_LEFT);
        return 1;
    case GL_RED_SCALE:   return put(&g.px_scale[0], 1);
    case GL_GREEN_SCALE: return put(&g.px_scale[1], 1);
    case GL_BLUE_SCALE:  return put(&g.px_scale[2], 1);
    case GL_ALPHA_SCALE: return put(&g.px_scale[3], 1);
    case GL_RED_BIAS:    return put(&g.px_bias[0], 1);
    case GL_GREEN_BIAS:  return put(&g.px_bias[1], 1);
    case GL_BLUE_BIAS:   return put(&g.px_bias[2], 1);
    case GL_ALPHA_BIAS:  return put(&g.px_bias[3], 1);
    case GL_DEPTH_SCALE: return put(&g.depth_scale, 1);
    case GL_DEPTH_BIAS:  return put(&g.depth_bias, 1);
    case GL_CURRENT_RASTER_POSITION_VALID: p[0] = g.raster_valid ? 1.0f : 0.0f; return 1;
    case GL_INDEX_WRITEMASK: p[0] = static_cast<float>(g.index_mask); return 1;
    case GL_INDEX_SHIFT:     p[0] = static_cast<float>(g.index_shift); return 1;
    case GL_INDEX_OFFSET:    p[0] = static_cast<float>(g.index_offset); return 1;
    case GL_MAP_COLOR:       p[0] = g.map_color ? 1.0f : 0.0f; return 1;
    case GL_MAP_STENCIL:     p[0] = g.map_stencil ? 1.0f : 0.0f; return 1;
    case GL_ACCUM_CLEAR_VALUE: return put(g.clear_accum, 4);
    case GL_PERSPECTIVE_CORRECTION_HINT: case GL_POINT_SMOOTH_HINT: case GL_LINE_SMOOTH_HINT: case GL_POLYGON_SMOOTH_HINT:
    case GL_FOG_HINT: case GL_GENERATE_MIPMAP_HINT: case GL_TEXTURE_COMPRESSION_HINT:
    case GL_FRAGMENT_SHADER_DERIVATIVE_HINT: {
        const GLenum h = g.hints[hint_slot(pname)];
        p[0] = static_cast<float>(h ? h : GL_DONT_CARE);
        return 1;
    }
    case GL_MAX_PIXEL_MAP_TABLE: p[0] = static_cast<float>(kMaxPixelMapTable); return 1;
    case GL_MAX_TEXTURE_LOD_BIAS: p[0] = kMaxTexLodBias; return 1;
    case GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT: return p[0] = static_cast<float>(max_aniso()), max_aniso() != 0u;
    case GL_VERTEX_ARRAY_COUNT_EXT: return p[0] = static_cast<float>(g.va_count[0]), 1;
    case GL_NORMAL_ARRAY_COUNT_EXT: return p[0] = static_cast<float>(g.va_count[1]), 1;
    case GL_COLOR_ARRAY_COUNT_EXT: return p[0] = static_cast<float>(g.va_count[2]), 1;
    case GL_INDEX_ARRAY_COUNT_EXT: return p[0] = static_cast<float>(g.va_count[3]), 1;
    case GL_EDGE_FLAG_ARRAY_COUNT_EXT: return p[0] = static_cast<float>(g.va_count[4]), 1;
    case GL_TEXTURE_COORD_ARRAY_COUNT_EXT:
        return p[0] = static_cast<float>(g.tex_units[g.client_tex_unit].va_uv_count), 1;
    case GL_RENDER_MODE: case GL_MAX_NAME_STACK_DEPTH: case GL_NAME_STACK_DEPTH: case GL_SELECTION_BUFFER_SIZE:
    case GL_FEEDBACK_BUFFER_SIZE: case GL_FEEDBACK_BUFFER_TYPE: return select_state(pname, p);
    case GL_MAX_EVAL_ORDER: case GL_MAP1_GRID_DOMAIN: case GL_MAP1_GRID_SEGMENTS:
    case GL_MAP2_GRID_DOMAIN: case GL_MAP2_GRID_SEGMENTS: return eval_state(pname, p);
    // The window has a 16-bit signed accumulation buffer, framebuffer objects none
    case GL_ACCUM_RED_BITS: case GL_ACCUM_GREEN_BITS: case GL_ACCUM_BLUE_BITS: case GL_ACCUM_ALPHA_BITS:
        p[0] = g.bound_fbo ? 0.0f : 16.0f;
        return 1;
    case GL_AUX_BUFFERS: p[0] = 0.0f; return 1;
    case GL_PIXEL_MAP_I_TO_I_SIZE: case GL_PIXEL_MAP_S_TO_S_SIZE: case GL_PIXEL_MAP_I_TO_R_SIZE:
    case GL_PIXEL_MAP_I_TO_G_SIZE: case GL_PIXEL_MAP_I_TO_B_SIZE: case GL_PIXEL_MAP_I_TO_A_SIZE:
    case GL_PIXEL_MAP_R_TO_R_SIZE: case GL_PIXEL_MAP_G_TO_G_SIZE: case GL_PIXEL_MAP_B_TO_B_SIZE:
    case GL_PIXEL_MAP_A_TO_A_SIZE:
        p[0] = static_cast<float>(glint::pixel_map_size(pname - GL_PIXEL_MAP_I_TO_I_SIZE + GL_PIXEL_MAP_I_TO_I));
        return 1;
    case GL_ZOOM_X:          p[0] = g.zoom_x; return 1;
    case GL_ZOOM_Y:          p[0] = g.zoom_y; return 1;
    case GL_UNPACK_LSB_FIRST: p[0] = g.unpack_lsb ? 1.0f : 0.0f; return 1;
    case GL_UNPACK_SWAP_BYTES: p[0] = g.unpack_swap ? 1.0f : 0.0f; return 1;
    case GL_PACK_SWAP_BYTES: p[0] = g.pack_swap ? 1.0f : 0.0f; return 1;
    case GL_PACK_LSB_FIRST:  p[0] = g.pack_lsb ? 1.0f : 0.0f; return 1;
    case GL_FOG_START:       return put(&g.fog_start, 1);
    case GL_FOG_END:         return put(&g.fog_end, 1);
    case GL_FOG_DENSITY:     return put(&g.fog_density, 1);
    case GL_FOG_COLOR:       return put_color(g.fog_color, 4);
    case GL_CLAMP_VERTEX_COLOR: case GL_CLAMP_FRAGMENT_COLOR: case GL_CLAMP_READ_COLOR:
        return p[0] = static_cast<float>(g.clamp_color[pname - GL_CLAMP_VERTEX_COLOR]), 1;
    case GL_RGBA_FLOAT_MODE_ARB: return p[0] = draw_float(g) ? 1.0f : 0.0f, 1;
    case GL_RGBA_INTEGER_MODE_EXT:
        if (!integer_ok()) return 0;
        return p[0] = draw_int(g) ? 1.0f : 0.0f, 1;
    case GL_RGBA_SIGNED_COMPONENTS_EXT: {
        if (!packed_float_ok()) return 0;
        const abi::PipeFmt f = g.dfb.fmts[0];
        const bool sgn = g.bound_fbo && g.dfb.colors[0] && ((fmt_is_float(f) && f != abi::PipeFmt::kR11G11B10Float) || fmt_is_sint(f) || fmt_is_snorm(f));
        GLint bits[4] = {};
        if (sgn) color_bits(g.dfb.bases[0], g.dfb.fmts[0], bits);
        // Luminance counts as red, green and blue
        if (!bits[1] && base_lum(g.dfb.bases[0])) bits[1] = bits[2] = bits[0];
        for (int i = 0; i < 4; ++i) p[i] = bits[i] ? 1.0f : 0.0f;
        return 4;
    }
    case GL_FRAMEBUFFER_SRGB_CAPABLE_EXT:
        if (!srgb_ok()) return 0;
        return p[0] = g.bound_fbo && g.dfb.any_srgb ? 1.0f : 0.0f, 1;
    case GL_FOG_MODE:        p[0] = static_cast<float>(g.fog_mode); return 1;
    case GL_FOG_COORD_SRC:   p[0] = static_cast<float>(g.fog_coord_src); return 1;
    case GL_LIGHT_MODEL_AMBIENT:       return put(g.light_model_amb, 4);
    case GL_LIGHT_MODEL_LOCAL_VIEWER:  p[0] = g.light_local_viewer ? 1.0f : 0.0f; return 1;
    case GL_LIGHT_MODEL_TWO_SIDE:      p[0] = g.light_two_side ? 1.0f : 0.0f; return 1;
    case GL_LIGHT_MODEL_COLOR_CONTROL: p[0] = static_cast<float>(g.color_ctrl); return 1;
    case GL_COLOR_MATERIAL_FACE:       p[0] = static_cast<float>(g.color_mat_face); return 1;
    case GL_COLOR_MATERIAL_PARAMETER:  p[0] = static_cast<float>(g.color_mat_mode); return 1;
    case GL_UNPACK_ROW_LENGTH:  p[0] = static_cast<float>(g.unpack_row_len); return 1;
    case GL_UNPACK_SKIP_PIXELS: p[0] = static_cast<float>(g.unpack_skip_px); return 1;
    case GL_UNPACK_SKIP_ROWS:   p[0] = static_cast<float>(g.unpack_skip_rows); return 1;
    case GL_PACK_ROW_LENGTH:    p[0] = static_cast<float>(g.pack_row_len); return 1;
    case GL_PACK_SKIP_PIXELS:   p[0] = static_cast<float>(g.pack_skip_px); return 1;
    case GL_PACK_SKIP_ROWS:     p[0] = static_cast<float>(g.pack_skip_rows); return 1;
    case GL_PACK_IMAGE_HEIGHT:  p[0] = static_cast<float>(g.pack_img_height); return 1;
    case GL_PACK_SKIP_IMAGES:   p[0] = static_cast<float>(g.pack_skip_imgs); return 1;
    default:                 return 0;
    }
}

// Client array sizes, types and strides (GL 2.1 tables 6.6 - 6.8)
constexpr int kNoArrayState = -1;
static int array_state(const GlContext& g, GLenum pname) {
    const GlTexUnit& tu = g.tex_units[g.client_tex_unit];
    switch (pname) {
    case GL_ARRAY_ELEMENT_LOCK_FIRST_EXT: return g.core ? kNoArrayState : g.lock_first;
    case GL_ARRAY_ELEMENT_LOCK_COUNT_EXT: return g.core ? kNoArrayState : g.lock_count;
    case GL_VERTEX_ARRAY_SIZE: return g.va_pos_sz;
    case GL_VERTEX_ARRAY_TYPE: return static_cast<int>(g.va_pos_type);
    case GL_VERTEX_ARRAY_STRIDE: return g.va_pos_stride;
    case GL_NORMAL_ARRAY_TYPE: return static_cast<int>(g.va_norm_type);
    case GL_NORMAL_ARRAY_STRIDE: return g.va_norm_stride;
    case GL_COLOR_ARRAY_SIZE: return g.va_col_sz;
    case GL_COLOR_ARRAY_TYPE: return static_cast<int>(g.va_col_type);
    case GL_COLOR_ARRAY_STRIDE: return g.va_col_stride;
    case GL_SECONDARY_COLOR_ARRAY_SIZE: return g.va_sec_sz;
    case GL_SECONDARY_COLOR_ARRAY_TYPE: return static_cast<int>(g.va_sec_type);
    case GL_SECONDARY_COLOR_ARRAY_STRIDE: return g.va_sec_stride;
    case GL_TEXTURE_COORD_ARRAY_SIZE: return tu.va_uv_sz;
    case GL_TEXTURE_COORD_ARRAY_TYPE: return static_cast<int>(tu.va_uv_type);
    case GL_TEXTURE_COORD_ARRAY_STRIDE: return tu.va_uv_stride;
    case GL_EDGE_FLAG_ARRAY_STRIDE: return g.va_edge_stride;
    case GL_INDEX_ARRAY_TYPE: return static_cast<int>(g.va_idx_type);
    case GL_INDEX_ARRAY_STRIDE: return g.va_idx_stride;
    case GL_FOG_COORD_ARRAY_TYPE: return static_cast<int>(g.va_fog_type);
    case GL_FOG_COORD_ARRAY_STRIDE: return g.va_fog_stride;
    case GL_VERTEX_ARRAY_BUFFER_BINDING: return static_cast<int>(g.va_pos_vbo);
    case GL_NORMAL_ARRAY_BUFFER_BINDING: return static_cast<int>(g.va_norm_vbo);
    case GL_COLOR_ARRAY_BUFFER_BINDING: return static_cast<int>(g.va_col_vbo);
    case GL_INDEX_ARRAY_BUFFER_BINDING: return static_cast<int>(g.va_idx_vbo);
    case GL_TEXTURE_COORD_ARRAY_BUFFER_BINDING: return static_cast<int>(tu.va_uv_vbo);
    case GL_EDGE_FLAG_ARRAY_BUFFER_BINDING: return static_cast<int>(g.va_edge_vbo);
    case GL_SECONDARY_COLOR_ARRAY_BUFFER_BINDING: return static_cast<int>(g.va_sec_vbo);
    case GL_FOG_COORD_ARRAY_BUFFER_BINDING: return static_cast<int>(g.va_fog_vbo);
    default: return kNoArrayState;
    }
}

void glGetIntegerv(GLenum pname, GLint* params) {
    if (query_reject()) return;
    if (enum_removed(pname)) return set_err(GL_INVALID_ENUM);
    if (!params || glsl_get_integer(pname, params)) return;
    if (GLint64 ns; pname == GL_TIMESTAMP && gl_timestamp(ns)) return (void)(*params = static_cast<GLint>(ns < 0x7fffffff ? ns : 0x7fffffff));
    GLfloat fs[16];
    if (const int n = get_float_state(pname, fs)) {
        // Colours, normals, depth ranges and depth clear values map [-1, 1] to the integer range, others round (GL 2.1 section 6.1.2)
        const bool color = pname == GL_CURRENT_RASTER_COLOR || pname == GL_CURRENT_RASTER_SECONDARY_COLOR || pname == GL_FOG_COLOR || pname == GL_LIGHT_MODEL_AMBIENT ||
                           pname == GL_ALPHA_TEST_REF || pname == GL_ACCUM_CLEAR_VALUE || pname == GL_CURRENT_COLOR ||
                           pname == GL_CURRENT_SECONDARY_COLOR || pname == GL_CURRENT_NORMAL || pname == GL_COLOR_CLEAR_VALUE ||
                           pname == GL_BLEND_COLOR || pname == GL_DEPTH_RANGE || pname == GL_DEPTH_CLEAR_VALUE;
        for (int i = 0; i < n; ++i) {
            if (color) {
                params[i] = to_snorm32(fs[i]);
                continue;
            }
            const double v = fs[i] < 0.0f ? fs[i] - 0.5 : fs[i] + 0.5;
            params[i] = static_cast<GLint>(v > 2147483647.0 ? 2147483647.0 : v < -2147483648.0 ? -2147483648.0 : v);
        }
        if (pname == GL_INDEX_WRITEMASK) params[0] = static_cast<GLint>(ctx().index_mask);
        if (pname == GL_FOG_MODE) params[0] = static_cast<GLint>(ctx().fog_mode);
        if (pname == GL_LIGHT_MODEL_COLOR_CONTROL) params[0] = static_cast<GLint>(ctx().color_ctrl);
        if (pname == GL_COLOR_MATERIAL_FACE) params[0] = static_cast<GLint>(ctx().color_mat_face);
        if (pname == GL_COLOR_MATERIAL_PARAMETER) params[0] = static_cast<GLint>(ctx().color_mat_mode);
        return;
    }
    const GlContext& g = ctx();
    if (pname == GL_VIEWPORT) {
        const float v[4] = {g.vp.x, g.vp_gl_y, g.vp.width, g.vp.height};
        for (int i = 0; i < 4; ++i) params[i] = static_cast<GLint>(v[i] + (v[i] < 0.0f ? -0.5f : 0.5f));
    } else if (pname == GL_MAX_TEXTURE_SIZE) {
        params[0] = static_cast<GLint>(max_tex_size());
    } else if (pname == GL_MAX_TEXTURE_UNITS) {
        params[0] = hw_fixed(g) ? static_cast<GLint>(fixed_units(g)) : 2; // the immediate and array paths feed two
    } else if (pname == GL_ACTIVE_TEXTURE) {
        params[0] = static_cast<GLint>(GL_TEXTURE0 + g.active_tex_unit);
    } else if (pname == GL_CLIENT_ACTIVE_TEXTURE) {
        params[0] = static_cast<GLint>(GL_TEXTURE0 + g.client_tex_unit);
    } else if (g.bound_fbo && (pname == GL_RED_BITS || pname == GL_GREEN_BITS || pname == GL_BLUE_BITS ||
                               pname == GL_ALPHA_BITS || pname == GL_DEPTH_BITS || pname == GL_STENCIL_BITS)) {
        const GLenum att = pname == GL_DEPTH_BITS ? GL_DEPTH_ATTACHMENT
                         : pname == GL_STENCIL_BITS ? GL_STENCIL_ATTACHMENT : GL_COLOR_ATTACHMENT0;
        const GLenum q = pname == GL_RED_BITS ? GL_FRAMEBUFFER_ATTACHMENT_RED_SIZE
                       : pname == GL_GREEN_BITS ? GL_FRAMEBUFFER_ATTACHMENT_GREEN_SIZE
                       : pname == GL_BLUE_BITS ? GL_FRAMEBUFFER_ATTACHMENT_BLUE_SIZE
                       : pname == GL_ALPHA_BITS ? GL_FRAMEBUFFER_ATTACHMENT_ALPHA_SIZE
                       : pname == GL_DEPTH_BITS ? GL_FRAMEBUFFER_ATTACHMENT_DEPTH_SIZE
                                                : GL_FRAMEBUFFER_ATTACHMENT_STENCIL_SIZE;
        GLint type = GL_NONE;
        glGetFramebufferAttachmentParameteriv(GL_DRAW_FRAMEBUFFER, att, GL_FRAMEBUFFER_ATTACHMENT_OBJECT_TYPE, &type);
        params[0] = 0;
        if (type != GL_NONE) glGetFramebufferAttachmentParameteriv(GL_DRAW_FRAMEBUFFER, att, q, params);
    } else if (pname == GL_RED_BITS || pname == GL_GREEN_BITS ||
               pname == GL_BLUE_BITS || pname == GL_ALPHA_BITS) {
        params[0] = pname == GL_ALPHA_BITS && g.win_rgb ? 0 : 8;
    } else if (pname == GL_DEPTH_BITS) {
        params[0] = (g.z_is_24s8 || has_glsl(g)) ? 24 : 16;
    } else if (pname == GL_STENCIL_BITS) {
        params[0] = (g.z_is_24s8 || has_glsl(g) || (g.caps & abi::kDrmCapStencil)) ? 8 : 0;
    } else if (pname == GL_SAMPLES || pname == GL_SAMPLE_BUFFERS) {
        params[0] = static_cast<GLint>(pname == GL_SAMPLES ? draw_samples(g) : draw_samples(g) != 0u);
    } else if (pname == GL_SUBPIXEL_BITS) {
        params[0] = 4;
    } else if (pname == GL_DOUBLEBUFFER) {
        params[0] = 1;
    } else if (pname == GL_MAX_ELEMENT_INDEX && es3_ok()) {
        params[0] = 0x7fffffff; // 2^32 - 1 as far as it fits
    } else if (pname == GL_MAX_ELEMENTS_VERTICES || pname == GL_MAX_ELEMENTS_INDICES) {
        params[0] = 65536;
    } else if (pname == GL_NUM_COMPRESSED_TEXTURE_FORMATS) {
        params[0] = static_cast<GLint>(comp_query_formats(nullptr));
    } else if (pname == GL_COMPRESSED_TEXTURE_FORMATS) {
        comp_query_formats(params);
    } else if (pname == GL_MAX_VIEWPORT_DIMS) {
        params[0] = params[1] = static_cast<GLint>(max_tex_size());
    } else if (pname == GL_SCISSOR_BOX) {
        for (int i = 0; i < 4; ++i) params[i] = g.sc_gl[i];
    } else if (pname == GL_DRAW_FRAMEBUFFER_BINDING) {
        params[0] = static_cast<GLint>(g.bound_fbo);
    } else if (pname == GL_READ_FRAMEBUFFER_BINDING) {
        params[0] = static_cast<GLint>(g.read_fbo);
    } else if (pname == GL_RENDERBUFFER_BINDING) {
        params[0] = static_cast<GLint>(g.bound_rbo);
    } else if (pname == GL_MAX_RENDERBUFFER_SIZE) {
        params[0] = static_cast<GLint>(max_tex_size());
    } else if (pname == GL_MAX_COLOR_ATTACHMENTS) {
        params[0] = static_cast<GLint>(max_draw_buffers(g));
    } else if ((pname == GL_MAX_FRAMEBUFFER_WIDTH || pname == GL_MAX_FRAMEBUFFER_HEIGHT) && no_attach_ok()) {
        params[0] = static_cast<GLint>(max_tex_size());
    } else if (pname == GL_MAX_FRAMEBUFFER_LAYERS && no_attach_ok()) {
        params[0] = static_cast<GLint>(max_tex_layers());
    } else if (pname == GL_MAX_SAMPLES || (pname == GL_MAX_FRAMEBUFFER_SAMPLES && no_attach_ok())) {
        params[0] = static_cast<GLint>(max_samples(g));
    } else if ((pname == GL_MAX_COLOR_TEXTURE_SAMPLES || pname == GL_MAX_DEPTH_TEXTURE_SAMPLES || pname == GL_MAX_INTEGER_SAMPLES) &&
               tex_ms_ok()) {
        params[0] = static_cast<GLint>(max_samples(g));
    } else if (pname == GL_MAX_SAMPLE_MASK_WORDS && tex_ms_ok()) {
        params[0] = 1;
    } else if (pname == GL_DRAW_BUFFER) {
        params[0] = static_cast<GLint>(fb_draw_buffer(g));
    } else if (pname >= GL_DRAW_BUFFER0 && pname < GL_DRAW_BUFFER0 + 16u) {
        // GL_DRAW_BUFFERi below GL_MAX_DRAW_BUFFERS (GL 2.1 table 6.21)
        if (pname - GL_DRAW_BUFFER0 >= max_draw_buffers(g)) return set_err(GL_INVALID_ENUM);
        params[0] = static_cast<GLint>(fb_draw_buffer(g, pname - GL_DRAW_BUFFER0));
    } else if (pname == GL_READ_BUFFER) {
        params[0] = static_cast<GLint>(fb_read_buffer(g));
    } else if (pname == GL_ARRAY_BUFFER_BINDING) {
        params[0] = static_cast<GLint>(g.bound_vbo);
    } else if (pname == GL_VERTEX_ARRAY_BINDING) {
        params[0] = static_cast<GLint>(g.bound_vao);
    } else if (pname == GL_ELEMENT_ARRAY_BUFFER_BINDING) {
        params[0] = static_cast<GLint>(g.bound_ibo);
    } else if (pname == GL_PIXEL_PACK_BUFFER_BINDING) {
        params[0] = static_cast<GLint>(g.bound_pack_buf);
    } else if (pname == GL_TRANSFORM_FEEDBACK_BUFFER_BINDING && xfb_ok()) {
        params[0] = static_cast<GLint>(g.xfb.bound);
    } else if (pname == GL_TRANSFORM_FEEDBACK_BINDING && xfb_ok()) {
        params[0] = static_cast<GLint>(g.xfb.object);
    } else if ((pname == GL_TRANSFORM_FEEDBACK_BUFFER_ACTIVE || pname == GL_TRANSFORM_FEEDBACK_BUFFER_PAUSED) && xfb_ok()) {
        params[0] = pname == GL_TRANSFORM_FEEDBACK_BUFFER_ACTIVE ? g.xfb.active : g.xfb.paused;
    } else if (pname == GL_PIXEL_UNPACK_BUFFER_BINDING) {
        params[0] = static_cast<GLint>(g.bound_unpack_buf);
    } else if (pname == GL_COPY_READ_BUFFER || pname == GL_COPY_WRITE_BUFFER) {
        params[0] = static_cast<GLint>(pname == GL_COPY_READ_BUFFER ? g.bound_copy_read : g.bound_copy_write);
    } else if (pname == GL_TEXTURE_BINDING_1D || pname == GL_TEXTURE_BINDING_2D || pname == GL_TEXTURE_BINDING_3D ||
               pname == GL_TEXTURE_BINDING_CUBE_MAP || pname == GL_TEXTURE_BINDING_RECTANGLE ||
               pname == GL_TEXTURE_BINDING_1D_ARRAY || pname == GL_TEXTURE_BINDING_2D_ARRAY ||
               (pname == GL_TEXTURE_BINDING_CUBE_MAP_ARRAY && cube_array_ok()) ||
               pname == GL_TEXTURE_BINDING_2D_MULTISAMPLE || pname == GL_TEXTURE_BINDING_2D_MULTISAMPLE_ARRAY ||
               (pname == GL_TEXTURE_BINDING_BUFFER && tex_buffer_ok())) {
        const uint32_t k = pname == GL_TEXTURE_BINDING_1D ? kTgt1D : pname == GL_TEXTURE_BINDING_2D ? kTgt2D
                         : pname == GL_TEXTURE_BINDING_3D ? kTgt3D : pname == GL_TEXTURE_BINDING_CUBE_MAP ? kTgtCube
                         : pname == GL_TEXTURE_BINDING_1D_ARRAY ? kTgt1DArray : pname == GL_TEXTURE_BINDING_2D_ARRAY ? kTgt2DArray
                         : pname == GL_TEXTURE_BINDING_CUBE_MAP_ARRAY ? kTgtCubeArray
                         : pname == GL_TEXTURE_BINDING_2D_MULTISAMPLE ? kTgt2DMS
                         : pname == GL_TEXTURE_BINDING_2D_MULTISAMPLE_ARRAY ? kTgt2DMSArray
                         : pname == GL_TEXTURE_BINDING_BUFFER ? kTgtBuffer : kTgtRect;
        params[0] = static_cast<GLint>(tex_user_name(g.tex_units[g.active_tex_unit].bound[k]));
    } else if ((pname == GL_TEXTURE_BUFFER_DATA_STORE_BINDING || pname == GL_TEXTURE_BUFFER_FORMAT_ARB) && tex_buffer_ok()) {
        const GlTexture* t = find_tex(g, g.tex_units[g.active_tex_unit].bound[kTgtBuffer]);
        params[0] = static_cast<GLint>(pname == GL_TEXTURE_BUFFER_FORMAT_ARB ? (t && t->ifmt ? t->ifmt : g.core ? GL_R8 : GL_LUMINANCE8) : t ? t->buffer : 0u);
    } else if (pname == GL_TEXTURE_BUFFER && tex_buffer_ok()) {
        params[0] = static_cast<GLint>(g.bound_tex_buf);
    } else if (pname == GL_DRAW_INDIRECT_BUFFER_BINDING && g.glsl) {
        params[0] = static_cast<GLint>(g.bound_indirect);
    } else if (pname == GL_QUERY_BUFFER_BINDING && has_glsl(g)) {
        params[0] = static_cast<GLint>(g.bound_query_buf);
    } else if (pname == GL_PARAMETER_BUFFER_BINDING && has_glsl(g)) {
        params[0] = static_cast<GLint>(g.bound_param_buf);
    } else if (pname == GL_MAX_TEXTURE_BUFFER_SIZE && tex_buffer_ok()) {
        params[0] = static_cast<GLint>(g.pipe_caps.max_texel_buffer);
    } else if (pname == GL_TEXTURE_BUFFER_OFFSET_ALIGNMENT && tex_buffer_ok()) {
        params[0] = static_cast<GLint>(kTexBufferAlign);
    } else if ((pname == GL_PRIMITIVE_RESTART_INDEX || pname == GL_PRIMITIVE_RESTART_INDEX_NV) && restart_ok()) {
        params[0] = static_cast<GLint>(g.restart_index);
    } else if (pname == GL_SAMPLER_BINDING) {
        params[0] = static_cast<GLint>(g.tex_units[g.active_tex_unit].sampler);
    } else if ((pname == GL_MIN_PROGRAM_TEXEL_OFFSET || pname == GL_MAX_PROGRAM_TEXEL_OFFSET) && glsl_max_version() >= 130u) {
        params[0] = glsl_texel_offset_limit(pname);
    } else if (pname == GL_MAX_PROGRAM_TEXTURE_GATHER_COMPONENTS_ARB && gather_ok()) {
        params[0] = static_cast<GLint>(g.pipe_caps.max_gather_comps);
    } else if ((pname == GL_MIN_PROGRAM_TEXTURE_GATHER_OFFSET_ARB || pname == GL_MAX_PROGRAM_TEXTURE_GATHER_OFFSET_ARB) && gather_ok()) {
        params[0] = glsl_texel_offset_limit(pname == GL_MIN_PROGRAM_TEXTURE_GATHER_OFFSET_ARB ? GL_MIN_PROGRAM_TEXEL_OFFSET : GL_MAX_PROGRAM_TEXEL_OFFSET);
    } else if (pname == GL_MAX_ARRAY_TEXTURE_LAYERS) {
        params[0] = static_cast<GLint>(max_tex_layers());
    } else if (pname == GL_MAX_3D_TEXTURE_SIZE) {
        params[0] = static_cast<GLint>(max_tex_3d_size());
    } else if (pname == GL_MAX_RECTANGLE_TEXTURE_SIZE) {
        params[0] = static_cast<GLint>(max_rect_size());
    } else if (pname == GL_MAX_CUBE_MAP_TEXTURE_SIZE) {
        params[0] = static_cast<GLint>(max_cube_size());
    } else if (pname == GL_UNPACK_IMAGE_HEIGHT) {
        params[0] = static_cast<GLint>(g.unpack_img_height);
    } else if (pname >= GL_UNPACK_COMPRESSED_BLOCK_WIDTH && pname <= GL_PACK_COMPRESSED_BLOCK_SIZE && has_glsl(g)) {
        const uint32_t i = pname - GL_UNPACK_COMPRESSED_BLOCK_WIDTH;
        params[0] = static_cast<GLint>((i < 4u ? g.unpack_block : g.pack_block)[i & 3u]);
    } else if (pname == GL_UNPACK_SKIP_IMAGES) {
        params[0] = static_cast<GLint>(g.unpack_skip_imgs);
    } else if (pname == GL_PACK_ALIGNMENT) {
        params[0] = static_cast<GLint>(g.pack_align);
    } else if (pname == GL_UNPACK_ALIGNMENT) {
        params[0] = static_cast<GLint>(g.unpack_align);
    } else if (pname == GL_MAX_CLIP_PLANES) {
        params[0] = static_cast<GLint>(kMaxClipPlanes);
    } else if ((pname == GL_MAX_CULL_DISTANCES || pname == GL_MAX_COMBINED_CLIP_AND_CULL_DISTANCES) && cull_distance_ok()) {
        params[0] = static_cast<GLint>(kMaxClipPlanes);
    } else if (pname == GL_MAX_LIGHTS) {
        params[0] = static_cast<GLint>(kMaxGlLights);
    } else if (pname == GL_MAX_MODELVIEW_STACK_DEPTH) {
        params[0] = static_cast<GLint>(kMatrixStackDepth);
    } else if (pname == GL_MAX_PROJECTION_STACK_DEPTH || pname == GL_MAX_TEXTURE_STACK_DEPTH) {
        params[0] = static_cast<GLint>(kMatrixStackDepth);
    } else if (pname == GL_MAX_ATTRIB_STACK_DEPTH) {
        params[0] = static_cast<GLint>(kMaxAttribStack);
    } else if (pname == GL_MAX_CLIENT_ATTRIB_STACK_DEPTH) {
        params[0] = static_cast<GLint>(kMaxClientAttribStack);
    } else if (pname == GL_CLIENT_ATTRIB_STACK_DEPTH) {
        params[0] = static_cast<GLint>(g.client_attrib_stack.count);
    } else if (pname == GL_DEPTH_WRITEMASK) {
        params[0] = g.depth_write;
    } else if (pname == GL_COLOR_WRITEMASK) {
        for (int i = 0; i < 4; ++i) params[i] = (g.blend[0].mask >> i) & 1u;
    } else if (pname == GL_STENCIL_WRITEMASK) {
        params[0] = g.stencil_writemask;
    } else if (pname == GL_STENCIL_VALUE_MASK) {
        params[0] = g.stencil_mask;
    } else if (pname == GL_STENCIL_REF) {
        params[0] = g.stencil_ref;
    } else if (pname == GL_STENCIL_CLEAR_VALUE) {
        params[0] = g.clear_stencil;
    } else if (pname == GL_LINE_STIPPLE_PATTERN) {
        params[0] = g.line_stipple_pattern;
    } else if (pname == GL_LINE_STIPPLE_REPEAT) {
        params[0] = g.line_stipple_factor;
    } else if (pname == GL_LOGIC_OP_MODE) {
        params[0] = static_cast<GLint>(g.logic_op);
    } else if (pname == GL_STENCIL_BACK_WRITEMASK) {
        params[0] = g.stencil_back_writemask;
    } else if (pname == GL_STENCIL_BACK_VALUE_MASK) {
        params[0] = g.stencil_back_mask;
    } else if (pname == GL_STENCIL_BACK_REF) {
        params[0] = g.stencil_back_ref;
    } else if (pname == GL_STENCIL_BACK_FUNC || pname == GL_STENCIL_BACK_FAIL ||
               pname == GL_STENCIL_BACK_PASS_DEPTH_FAIL || pname == GL_STENCIL_BACK_PASS_DEPTH_PASS) {
        params[0] = static_cast<GLint>(pname == GL_STENCIL_BACK_FUNC ? g.stencil_back_func
                                       : pname == GL_STENCIL_BACK_FAIL ? g.stencil_back_sfail
                                       : pname == GL_STENCIL_BACK_PASS_DEPTH_FAIL ? g.stencil_back_zfail
                                                                                  : g.stencil_back_zpass);
    } else if (pname == GL_STENCIL_FUNC || pname == GL_STENCIL_FAIL || pname == GL_STENCIL_PASS_DEPTH_FAIL ||
               pname == GL_STENCIL_PASS_DEPTH_PASS) {
        params[0] = static_cast<GLint>(pname == GL_STENCIL_FUNC ? g.stencil_func : pname == GL_STENCIL_FAIL ? g.stencil_sfail
                                       : pname == GL_STENCIL_PASS_DEPTH_FAIL ? g.stencil_zfail : g.stencil_zpass);
    } else if (pname == GL_DEPTH_FUNC) {
        params[0] = static_cast<GLint>(g.depth_func);
    } else if (pname == GL_SHADE_MODEL) {
        params[0] = static_cast<GLint>(g.shade_model);
    } else if (pname == GL_EDGE_FLAG) {
        params[0] = g.edge_flag ? 1 : 0;
    } else if (const int a = array_state(g, pname); a != kNoArrayState) {
        params[0] = a;
    } else if (pname == GL_CULL_FACE_MODE) {
        params[0] = static_cast<GLint>(g.cull_face);
    } else if (pname == GL_FRONT_FACE) {
        params[0] = static_cast<GLint>(g.front_ccw ? GL_CCW : GL_CW);
    } else if (pname == GL_MATRIX_MODE) {
        params[0] = static_cast<GLint>(g.mat_mode);
    } else if (pname == GL_LIST_BASE) {
        params[0] = static_cast<GLint>(g.list_base);
    } else if (pname == GL_LIST_INDEX) {
        params[0] = static_cast<GLint>(g.rec_list_id);
    } else if (pname == GL_LIST_MODE) {
        params[0] = g.rec_list_id ? static_cast<GLint>(g.rec_exec ? GL_COMPILE_AND_EXECUTE : GL_COMPILE) : 0;
    } else if (pname == GL_MAX_LIST_NESTING) {
        params[0] = static_cast<GLint>(kMaxListNesting);
    } else if (pname == GL_RGBA_MODE) {
        params[0] = 1;
    } else if (pname == GL_INDEX_MODE || pname == GL_STEREO) {
        params[0] = 0;
    } else if (pname == GL_MAJOR_VERSION) {
        params[0] = static_cast<GLint>(g.version / 10u);
    } else if (pname == GL_MINOR_VERSION) {
        params[0] = static_cast<GLint>(g.version % 10u);
    } else if (pname == GL_NUM_SHADING_LANGUAGE_VERSIONS && has_glsl(g)) {
        for (params[0] = 0; glsl_version_text(static_cast<uint32_t>(params[0]));) ++params[0];
    } else if (pname == GL_NUM_EXTENSIONS) {
        params[0] = static_cast<GLint>(extension_count());
    } else if (pname == GL_CONTEXT_PROFILE_MASK && g.version >= 32u) {
        params[0] = static_cast<GLint>(g.core ? GL_CONTEXT_CORE_PROFILE_BIT : GL_CONTEXT_COMPATIBILITY_PROFILE_BIT);
    } else if (pname == GL_CONTEXT_FLAGS) {
        params[0] = (g.fwd_compat ? GL_CONTEXT_FLAG_FORWARD_COMPATIBLE_BIT : 0) | (g.debug_ctx ? GL_CONTEXT_FLAG_DEBUG_BIT : 0) | (g.robust ? GL_CONTEXT_FLAG_ROBUST_ACCESS_BIT : 0) |
                    (g.no_error ? GL_CONTEXT_FLAG_NO_ERROR_BIT : 0);
    } else if (pname == GL_CONTEXT_RELEASE_BEHAVIOR) {
        params[0] = GL_CONTEXT_RELEASE_BEHAVIOR_FLUSH;
    } else if (pname == GL_MIN_MAP_BUFFER_ALIGNMENT) {
        params[0] = static_cast<GLint>(kMapAlign);
    } else {
        set_err(GL_INVALID_ENUM);
    }
}

// Number of values a state query returns (GL 2.1 section 6.2)
int glint::state_count(GLenum pname) {
    GLfloat fs[16];
    if (const int k = get_float_state(pname, fs)) return k;
    switch (pname) {
    case GL_CURRENT_MATRIX_ARB: case GL_TRANSPOSE_CURRENT_MATRIX_ARB: return 16;
    case GL_VIEWPORT: case GL_SCISSOR_BOX: case GL_COLOR_WRITEMASK: return 4;
    case GL_MAX_VIEWPORT_DIMS: return 2;
    case GL_COMPRESSED_TEXTURE_FORMATS: return static_cast<int>(comp_query_formats(nullptr));
    case GL_SHADER_BINARY_FORMATS: return spirv_ok();
    default: return 1;
    }
}

void glGetFloatv(GLenum pname, GLfloat* params) {
    if (query_reject()) return;
    if (enum_removed(pname)) return set_err(GL_INVALID_ENUM);
    if (!params || get_float_state(pname, params)) return;
    const GlContext& g = ctx();
    if ((pname == GL_CURRENT_MATRIX_ARB || pname == GL_TRANSPOSE_CURRENT_MATRIX_ARB) && g.arb) {
        if (g.mat_mode == GL_TEXTURE && g.active_tex_unit >= kMaxTexCoords) return set_err(GL_INVALID_OPERATION);
        const int i = prog_matrix(g.mat_mode);
        const Mat4& m = i >= 0 ? g.prog_stack[i][g.prog_top[i]] : g.mat_mode == GL_PROJECTION ? g.proj_stack[g.proj_top]
                      : g.mat_mode == GL_TEXTURE ? g.tex_units[g.active_tex_unit].tex_stack[g.tex_units[g.active_tex_unit].tex_top]
                                                 : g.mv_stack[g.mv_top];
        const bool tr = pname == GL_TRANSPOSE_CURRENT_MATRIX_ARB;
        for (int k = 0; k < 16; ++k) params[k] = m.m[tr ? (k % 4) * 4 + k / 4 : k];
    } else if (pname == GL_VIEWPORT) {
        params[0] = g.vp.x;
        params[1] = g.vp_gl_y;
        params[2] = g.vp.width;
        params[3] = g.vp.height;
    } else {
        GLint iv[4]{};
        const ErrScope err;
        glGetIntegerv(pname, iv);
        if (err.ok())
            for (int i = 0, n = state_count(pname); i < n; ++i) params[i] = static_cast<GLfloat>(iv[i]);
    }
}

void glGetDoublev(GLenum pname, GLdouble* params) {
    if (query_reject()) return;
    if (enum_removed(pname)) return set_err(GL_INVALID_ENUM);
    if (!params) return;
    GLfloat fv[16]{};
    glGetFloatv(pname, fv);
    for (int i = 0, n = state_count(pname); i < n; ++i) params[i] = static_cast<GLdouble>(fv[i]);
}

void glVertex2fv(const GLfloat* v) { if (v) glVertex2f(v[0], v[1]); }
void glVertex4fv(const GLfloat* v) { if (v) glVertex4f(v[0], v[1], v[2], v[3]); }
void glVertex2d(GLdouble x, GLdouble y) { glVertex2f(static_cast<GLfloat>(x), static_cast<GLfloat>(y)); }
void glVertex3d(GLdouble x, GLdouble y, GLdouble z) { glVertex3f(static_cast<GLfloat>(x), static_cast<GLfloat>(y), static_cast<GLfloat>(z)); }
void glVertex4d(GLdouble x, GLdouble y, GLdouble z, GLdouble w) { glVertex4f(static_cast<GLfloat>(x), static_cast<GLfloat>(y), static_cast<GLfloat>(z), static_cast<GLfloat>(w)); }
void glColor3d(GLdouble r, GLdouble g, GLdouble b) { glColor3f(static_cast<GLfloat>(r), static_cast<GLfloat>(g), static_cast<GLfloat>(b)); }
void glColor4d(GLdouble r, GLdouble g, GLdouble b, GLdouble a) { glColor4f(static_cast<GLfloat>(r), static_cast<GLfloat>(g), static_cast<GLfloat>(b), static_cast<GLfloat>(a)); }
void glTexCoord1f(GLfloat s) { glTexCoord2f(s, 0.0f); }
void glTexCoord3f(GLfloat s, GLfloat t, GLfloat r) { glMultiTexCoord4f(GL_TEXTURE0, s, t, r, 1.0f); }
void glTexCoord4f(GLfloat s, GLfloat t, GLfloat r, GLfloat q) { glMultiTexCoord4f(GL_TEXTURE0, s, t, r, q); }
void glEdgeFlag(GLboolean flag) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kEdgeFlag, flag != GL_FALSE ? 1u : 0u, {}})) return;
    ctx().edge_flag = flag != GL_FALSE;
}
void glEdgeFlagv(const GLboolean* flag) {
    if (flag) glEdgeFlag(*flag);
}
void glLineStipple(GLint factor, GLushort pattern) {
    if (core_rejects()) return;
    state_changed(kSgRaster);
    if (gl_compile([=] { glLineStipple(factor, pattern); })) return;
    flush_tris();
    // factor is clamped to [1, 256] (GL 2.1 section 3.4.2)
    ctx().line_stipple_factor = static_cast<uint16_t>(factor < 1 ? 1 : factor > 256 ? 256 : factor);
    ctx().line_stipple_pattern = pattern;
}
void glLogicOp(GLenum opcode) {
    state_changed(kSgFrag);
    if (gl_compile([=] { glLogicOp(opcode); })) return;
    if (opcode < GL_CLEAR || opcode > GL_SET) return set_err(GL_INVALID_ENUM);
    flush_tris();
    ctx().logic_op = opcode;
}
void glClearAccum(GLfloat r, GLfloat g_c, GLfloat b, GLfloat a) {
    if (core_rejects()) return;
    if (gl_compile([=] { glClearAccum(r, g_c, b, a); })) return;
    const float v[4] = {r, g_c, b, a};
    for (int i = 0; i < 4; ++i) ctx().clear_accum[i] = v[i] < -1.0f ? -1.0f : v[i] > 1.0f ? 1.0f : v[i];
}
void glEdgeFlagPointer(GLsizei stride, const GLvoid* pointer) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    if (!array_args(kArrAll, 1, 1, false, 1, GL_UNSIGNED_BYTE, stride, pointer)) return;
    GlContext& g = ctx();
    g.va_edge_stride = stride, g.va_edge_ptr = pointer, g.va_edge_vbo = g.bound_vbo;
}
void glPolygonStipple(const GLubyte* mask) {
    if (core_rejects()) return;
    state_changed(kSgRaster);
    const void* src = mask;
    UnpackSource us(GL_COLOR_INDEX, GL_BITMAP, 32, 32, 0, src);
    if (!us.ok) return;
    mask = static_cast<const GLubyte*>(src);
    if (gl_compile_image(mask, 32, 32, 0, GL_COLOR_INDEX, GL_BITMAP, [=](const void* d_) { glPolygonStipple(static_cast<const GLubyte*>(d_)); })) return;
    GlContext& g = ctx();
    if (!mask) return;
    uint8_t bits[32 * 32];
    unpack_bitmap(32, 32, mask, bits);
    flush_tris();
    for (uint32_t y = 0; y < 32; ++y) {
        uint32_t r = 0;
        for (uint32_t x = 0; x < 32; ++x) r |= uint32_t{bits[y * 32 + x]} << (31 - x);
        g.poly_stipple[y] = r;
    }
}

void glGetPolygonStipple(GLubyte* mask) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    const GlContext& g = ctx();
    const void* p = mask;
    if (!px_buffer_ptr(true, GL_COLOR_INDEX, GL_BITMAP, 32, 32, 0, p)) return;
    mask = static_cast<GLubyte*>(const_cast<void*>(p));
    struct Written { ~Written() { px_buffer_written(); } } written;
    if (!mask) return;
    const uint32_t align = g.pack_align ? g.pack_align : 1u, len = g.pack_row_len ? g.pack_row_len : 32u;
    const uint32_t row_bytes = ((len + 7u) / 8u + align - 1u) / align * align;
    for (uint32_t y = 0; y < 32; ++y) {
        uint8_t* row = mask + (g.pack_skip_rows + y) * row_bytes;
        for (uint32_t x = 0; x < 32; ++x) {
            const uint32_t bit = g.pack_skip_px + x;
            const uint8_t m = static_cast<uint8_t>(g.pack_lsb ? 1u << (bit & 7u) : 0x80u >> (bit & 7u));
            row[bit >> 3] = (g.poly_stipple[y] >> (31 - x) & 1u) ? row[bit >> 3] | m : row[bit >> 3] & ~m;
        }
    }
}
// Texture coordinate generation (GL 2.1 section 2.11.4); eye planes are stored times the inverse modelview
static void tex_gen(GLenum coord, GLenum pname, const GLfloat* p) {
    state_changed(kSgFf | kSgBuiltin);
    GlContext& g = ctx();
    if (begin_reject()) return;
    if (coord < GL_S || coord > GL_Q) return set_err(GL_INVALID_ENUM);
    const uint32_t c = coord - GL_S;
    GlTexUnit& tu = g.tex_units[g.active_tex_unit];
    flush_tris();
    if (pname == GL_TEXTURE_GEN_MODE) {
        const GLenum m = static_cast<GLenum>(p[0]);
        const bool ok = m == GL_OBJECT_LINEAR || m == GL_EYE_LINEAR || (m == GL_SPHERE_MAP && c < 2) ||
                        ((m == GL_NORMAL_MAP || m == GL_REFLECTION_MAP) && c < 3);
        if (!ok) return set_err(GL_INVALID_ENUM);
        tu.gen_mode[c] = m;
    } else if (pname == GL_OBJECT_PLANE) {
        for (int i = 0; i < 4; ++i) tu.gen_obj[c][i] = p[i];
    } else if (pname == GL_EYE_PLANE) {
        const Mat4 inv = mat_inverse(g.mv_stack[g.mv_top]);
        for (int col = 0; col < 4; ++col) {
            float v = 0.0f;
            for (int r = 0; r < 4; ++r) v += p[r] * inv.m[col * 4 + r];
            tu.gen_eye[c][col] = v;
        }
    } else {
        set_err(GL_INVALID_ENUM);
    }
}


void glTexGenf(GLenum coord, GLenum pname, GLfloat param) {
    if (core_rejects()) return;
    if (gl_compile([=] { glTexGenf(coord, pname, param); })) return;
    const float v[4] = {param, 0.0f, 0.0f, 0.0f}; // vector parameters take param as first component
    tex_gen(coord, pname, v);
}
void glTexGeni(GLenum coord, GLenum pname, GLint param) { glTexGenf(coord, pname, static_cast<GLfloat>(param)); }
void glTexGend(GLenum coord, GLenum pname, GLdouble param) { glTexGenf(coord, pname, static_cast<GLfloat>(param)); }
void glTexGenfv(GLenum coord, GLenum pname, const GLfloat* params) {
    if (core_rejects()) return;
    if (gl_compile_data(params, (pname == GL_TEXTURE_GEN_MODE ? 1u : 4u) * sizeof(GLfloat), [=](const void* d_) { glTexGenfv(coord, pname, static_cast<const GLfloat*>(d_)); })) return;
    if (params) tex_gen(coord, pname, params);
}
void glTexGeniv(GLenum coord, GLenum pname, const GLint* params) {
    if (core_rejects()) return;
    if (gl_compile_data(params, (pname == GL_TEXTURE_GEN_MODE ? 1u : 4u) * sizeof(GLint), [=](const void* d_) { glTexGeniv(coord, pname, static_cast<const GLint*>(d_)); })) return;
    if (!params) return;
    float v[4] = {static_cast<float>(params[0]), 0, 0, 0};
    if (pname != GL_TEXTURE_GEN_MODE)
        for (int i = 1; i < 4; ++i) v[i] = static_cast<float>(params[i]);
    tex_gen(coord, pname, v);
}
void glTexGendv(GLenum coord, GLenum pname, const GLdouble* params) {
    if (core_rejects()) return;
    if (gl_compile_data(params, (pname == GL_TEXTURE_GEN_MODE ? 1u : 4u) * sizeof(GLdouble), [=](const void* d_) { glTexGendv(coord, pname, static_cast<const GLdouble*>(d_)); })) return;
    if (!params) return;
    float v[4] = {static_cast<float>(params[0]), 0, 0, 0};
    if (pname != GL_TEXTURE_GEN_MODE)
        for (int i = 1; i < 4; ++i) v[i] = static_cast<float>(params[i]);
    tex_gen(coord, pname, v);
}

// Values of glGetTexGen: the mode, or the four plane coefficients
static bool get_tex_gen(GLenum coord, GLenum pname, float* out, uint32_t& n) {
    const GlContext& g = ctx();
    if (begin_reject()) return false;
    if (coord < GL_S || coord > GL_Q) return set_err(GL_INVALID_ENUM), false;
    const GlTexUnit& tu = g.tex_units[g.active_tex_unit];
    const uint32_t c = coord - GL_S;
    if (pname == GL_TEXTURE_GEN_MODE) {
        out[0] = static_cast<float>(tu.gen_mode[c]), n = 1;
        return true;
    }
    if (pname != GL_OBJECT_PLANE && pname != GL_EYE_PLANE) return set_err(GL_INVALID_ENUM), false;
    for (int i = 0; i < 4; ++i) out[i] = pname == GL_OBJECT_PLANE ? tu.gen_obj[c][i] : tu.gen_eye[c][i];
    n = 4;
    return true;
}

void glGetTexGenfv(GLenum coord, GLenum pname, GLfloat* params) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    float v[4];
    uint32_t n = 0;
    if (params && get_tex_gen(coord, pname, v, n))
        for (uint32_t i = 0; i < n; ++i) params[i] = v[i];
}
void glGetTexGeniv(GLenum coord, GLenum pname, GLint* params) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    float v[4];
    uint32_t n = 0;
    if (params && get_tex_gen(coord, pname, v, n))
        for (uint32_t i = 0; i < n; ++i) params[i] = static_cast<GLint>(v[i]);
}
void glGetTexGendv(GLenum coord, GLenum pname, GLdouble* params) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    float v[4];
    uint32_t n = 0;
    if (params && get_tex_gen(coord, pname, v, n))
        for (uint32_t i = 0; i < n; ++i) params[i] = v[i];
}
// Integer images copy from integer buffers of their signedness, others from neither (GL 3.0 section 3.8.2)
static bool read_class_ok(abi::PipeFmt f) {
    const GlContext& g = ctx();
    if (!fb_read_pixels_ok()) return false;
    return fmt_class_ok(f, g.read_fbo ? g.rfb.color_fmt : kColorFmt) || (set_err(GL_INVALID_OPERATION), false);
}

// Pixel format a copied image is specified with: depth images copy the depth (and stencil) buffer, which the
// read framebuffer must have (GL 2.1 section 3.8.2)
static bool copy_image_format(GLenum internalformat, GLenum& format, GLenum& type) {
    const GLenum b = base_internal_format(static_cast<GLint>(internalformat));
    copy_transfer(color_fmt(internalformat), format, type);
    if (!depth_base(b)) return read_class_ok(color_fmt(internalformat));
    format = b, type = b == GL_DEPTH_STENCIL ? GL_UNSIGNED_INT_24_8 : b == GL_STENCIL_INDEX ? GL_UNSIGNED_BYTE : GL_FLOAT;
    if (!(b == GL_STENCIL_INDEX ? read_has_stencil(ctx()) : read_has_depth(ctx()))) return set_err(GL_INVALID_OPERATION), false;
    return true;
}

void glCopyTexImage2D(GLenum target, GLint level, GLenum internalformat,
                      GLint x, GLint y, GLsizei width, GLsizei height, GLint border) {
    state_changed(kSgTexObj);
    if (gl_compile([=] { glCopyTexImage2D(target, level, internalformat, x, y, width, height, border); })) return;
    uint32_t pk, pface;
    if (target != GL_TEXTURE_2D && target != GL_TEXTURE_1D_ARRAY && !pipe2d_target(target, pk, pface)) return set_err(GL_INVALID_ENUM);
    if ((internalformat >= 1u && internalformat <= 4u) || ifmt_removed(internalformat)) return set_err(GL_INVALID_ENUM); // GL 1.1 section 3.8
    GLenum format, type;
    if (!copy_image_format(internalformat, format, type)) return;
    if (border == 1) { // stripped as in tex_image_12; layers have none
        x += 1, width -= 2, border = 0;
        if (target != GL_TEXTURE_1D_ARRAY) y += 1, height -= 2;
    }
    if (target != GL_TEXTURE_2D) {
        const void* none = nullptr;
        const UnpackSource no_pbo(GL_RGBA, GL_UNSIGNED_BYTE, 0, 0, 0, none, false);
        const ErrScope err;
        glTexImage2D(target, level, static_cast<GLint>(internalformat), width, height, border, format, type, nullptr);
        if (err.ok()) glCopyTexSubImage2D(target, level, 0, 0, x, y, width, height);
        return;
    }
    const ErrScope err;
    tex_image_12(target, level, static_cast<GLint>(internalformat), width, height, border, format, type, nullptr);
    if (err.ok()) copy_tex_sub_12(target, level, 0, 0, x, y, width, height);
}
void glCopyTexImage1D(GLenum target, GLint level, GLenum internalformat, GLint x, GLint y, GLsizei width,
                      GLint border) {
    state_changed(kSgTexObj);
    if (gl_compile([=] { glCopyTexImage1D(target, level, internalformat, x, y, width, border); })) return;
    if (target != GL_TEXTURE_1D) return set_err(GL_INVALID_ENUM);
    if (internalformat >= 1u && internalformat <= 4u) return set_err(GL_INVALID_ENUM); // GL 1.1 section 3.8
    GLenum format, type;
    if (!copy_image_format(internalformat, format, type)) return;
    if (border == 1) x += 1, width -= 2, border = 0; // stripped as in tex_image_12
    const ErrScope err;
    tex_image_12(target, level, static_cast<GLint>(internalformat), width, 1, border, format, type, nullptr);
    if (err.ok()) copy_tex_sub_12(target, level, 0, 0, x, y, width, 1);
}
void glCopyTexSubImage1D(GLenum target, GLint level, GLint xoffset, GLint x, GLint y, GLsizei width) {
    state_changed(kSgTexObj);
    if (gl_compile([=] { glCopyTexSubImage1D(target, level, xoffset, x, y, width); })) return;
    if (target != GL_TEXTURE_1D) return set_err(GL_INVALID_ENUM);
    copy_tex_sub_12(target, level, xoffset, 0, x, y, width, 1);
}

// Component sizes and types of a texture image (GL 2.1 table 6.17); false for other parameters
bool glint::tex_format_param(GLenum base, GLenum ifmt, bool comp_signed, GLenum pname, GLint* params) {
    const bool rgb = base == GL_RGB || base == GL_RGBA, depth = depth_base(base) && base != GL_STENCIL_INDEX;
    const abi::PipeFmt fmt = color_fmt(ifmt);
    GLint bits[4];
    color_fmt_bits(fmt, bits);
    const abi::PipeFmt comp = comp_fmt(static_cast<GLint>(ifmt));
    const bool eac = gpu::bc::is_eac(comp); // kept as half floats where it is decoded
    if (eac) bits[0] = bits[1] = 11, comp_signed = gpu::bc::eac_signed(comp);
    const GLint ctype = static_cast<GLint>(fmt_is_float(fmt) && !eac ? GL_FLOAT : fmt_is_sint(fmt) ? GL_INT : fmt_is_int(fmt) ? GL_UNSIGNED_INT
                                           : fmt_is_snorm(fmt) || comp_signed ? GL_SIGNED_NORMALIZED : GL_UNSIGNED_NORMALIZED);
    switch (pname) {
    case GL_TEXTURE_RED_SIZE: case GL_TEXTURE_RED_TYPE:
        *params = !rgb && base != GL_RED && base != GL_RG ? 0 : pname == GL_TEXTURE_RED_SIZE ? bits[0] : ctype;
        break;
    case GL_TEXTURE_GREEN_SIZE: case GL_TEXTURE_GREEN_TYPE:
        *params = !rgb && base != GL_RG ? 0 : pname == GL_TEXTURE_GREEN_SIZE ? bits[1] : ctype;
        break;
    case GL_TEXTURE_BLUE_SIZE: case GL_TEXTURE_BLUE_TYPE:
        *params = !rgb ? 0 : pname == GL_TEXTURE_BLUE_SIZE ? bits[2] : ctype;
        break;
    case GL_TEXTURE_ALPHA_SIZE: case GL_TEXTURE_ALPHA_TYPE:
        *params = base != GL_RGBA && base != GL_ALPHA && base != GL_LUMINANCE_ALPHA ? 0 : pname == GL_TEXTURE_ALPHA_SIZE ? bits[3] : ctype;
        break;
    case GL_TEXTURE_LUMINANCE_SIZE: case GL_TEXTURE_LUMINANCE_TYPE:
        *params = base != GL_LUMINANCE && base != GL_LUMINANCE_ALPHA ? 0 : pname == GL_TEXTURE_LUMINANCE_SIZE ? bits[0] : ctype;
        break;
    case GL_TEXTURE_INTENSITY_SIZE: case GL_TEXTURE_INTENSITY_TYPE:
        *params = base != GL_INTENSITY ? 0 : pname == GL_TEXTURE_INTENSITY_SIZE ? bits[0] : ctype;
        break;
    case GL_TEXTURE_SHARED_SIZE: *params = fmt == abi::PipeFmt::kR9G9B9E5Float ? 5 : 0; break;
    case GL_TEXTURE_DEPTH_TYPE:
        *params = !depth ? 0 : static_cast<GLint>(ds_depth_bits(ds_fmt(ifmt)) == 32 ? GL_FLOAT : GL_UNSIGNED_NORMALIZED);
        break;
    case GL_TEXTURE_DEPTH_SIZE: *params = depth ? ds_depth_bits(ds_fmt(ifmt)) : 0; break;
    case GL_TEXTURE_STENCIL_SIZE: *params = base == GL_DEPTH_STENCIL || base == GL_STENCIL_INDEX ? 8 : 0; break;
    default: return false;
    }
    return true;
}

// Level parameters (GL 2.1 table 6.17) of the texture bound to target; undefined levels report zero.
void glGetTexLevelParameteriv(GLenum target, GLint level, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    if (!params) return;
    // Cube maps have images per face, not on GL_TEXTURE_CUBE_MAP
    const uint32_t face = cube_face(target), pk = proxy_tgt(target);
    const uint32_t k = pk < kTgtCount ? pk : face < kCubeFaces ? kTgtCube : tex_tgt(target);
    if (k == kTgtCount || target == GL_TEXTURE_CUBE_MAP || (k == kTgtCubeArray && !cube_array_ok())) return set_err(GL_INVALID_ENUM);
    if (level < 0 || level >= static_cast<GLint>(abi::kMaxTexLevels)) return set_err(GL_INVALID_VALUE);
    const GlContext& g = ctx();
    const uint32_t l = static_cast<uint32_t>(level);
    uint32_t w = 0, h = 0, d = 0;
    GLenum base = GL_NONE, ifmt = 1;
    uint32_t samples = 0;
    bool fixed = true;
    const GlTexture* ct = pk < kTgtCount ? nullptr : find_tex(g, g.tex_units[g.active_tex_unit].bound[k]);
    if (enum_removed(pname)) return set_err(GL_INVALID_ENUM);
    if (k == kTgtBuffer) {
        if (!tex_buffer_ok() || !ct || !tex_buffer_level(*ct, pname, params)) return set_err(GL_INVALID_ENUM);
        if (l) return set_err(GL_INVALID_VALUE);
        return;
    }
    const GlCompImage* ci = ct ? comp_find(*ct, l, face) : nullptr;
    if (ci) {
        w = ci->w, h = ci->h, d = ci->d, ifmt = ci->ifmt, base = base_internal_format(static_cast<GLint>(ifmt));
    } else if (pk < kTgtCount) {
        const GlProxy& p = g.proxy[pk];
        if (p.level == l && p.base != GL_NONE)
            w = p.width, h = p.height, d = p.depth, base = p.base, ifmt = p.ifmt, samples = p.samples, fixed = !p.samples || p.fixed_samples;
    } else if (const GlTexture* t = find_tex(g, g.tex_units[g.active_tex_unit].bound[k]);
               t && t->width &&
               (g.glsl && t->pipe_handle ? (tex_levels(*t, face) >> l & 1u) != 0u : l == 0u && t->gem_handle)) {
        auto dim = [&](uint32_t v) { return v >> l ? v >> l : 1u; };
        w = dim(t->width), h = dim(t->height), d = tex_slices(*t, t->depth, l);
        samples = t->samples, fixed = t->fixed_samples;
        if (k == kTgt1DArray) h = d, d = 1u;
        base = t->base_fmt, ifmt = t->ifmt ? t->ifmt : 1;
        if (face < kCubeFaces) ifmt = t->face_ifmt[face], base = base_internal_format(static_cast<GLint>(ifmt));
    } else if (const GlTexture* t = find_tex(g, g.tex_units[g.active_tex_unit].bound[k]);
               t && g.glsl && glsl_tex_stored(*t, l, face, w, h, d)) {
        // Images kept apart from the mip chain (inconsistent sizes) still report their own
        if (k == kTgt1DArray) h = d, d = 1u;
        base = t->base_fmt, ifmt = t->ifmt ? t->ifmt : 1;
        if (face < kCubeFaces) ifmt = t->face_ifmt[face], base = base_internal_format(static_cast<GLint>(ifmt));
    }
    switch (pname) {
    case GL_TEXTURE_WIDTH: *params = static_cast<GLint>(w); break;
    case GL_TEXTURE_HEIGHT: *params = static_cast<GLint>(h); break;
    case GL_TEXTURE_DEPTH: *params = static_cast<GLint>(d); break;
    case GL_TEXTURE_INTERNAL_FORMAT: *params = static_cast<GLint>(generic_compressed(ifmt) ? base : ifmt); break;
    case GL_TEXTURE_BORDER: *params = 0; break;
    case GL_TEXTURE_SAMPLES: *params = static_cast<GLint>(samples); break;
    case GL_TEXTURE_FIXED_SAMPLE_LOCATIONS: *params = fixed ? GL_TRUE : GL_FALSE; break;
    case GL_TEXTURE_COMPRESSED: *params = ci ? GL_TRUE : GL_FALSE; break;
    case GL_TEXTURE_COMPRESSED_IMAGE_SIZE:
        if (!ci) return set_err(GL_INVALID_OPERATION);
        *params = static_cast<GLint>(comp_size(*ci));
        break;
    default:
        if (!tex_format_param(base, ifmt, ci && gpu::bc::is_signed(ci->fmt), pname, params)) set_err(GL_INVALID_ENUM);
        break;
    }
}
void glGetTexLevelParameterfv(GLenum target, GLint level, GLenum pname, GLfloat* params) {
    if (begin_reject()) return;
    GLint v = 0;
    const ErrScope err;
    glGetTexLevelParameteriv(target, level, pname, &v);
    if (params && err.ok()) *params = static_cast<GLfloat>(v);
}
void glGetQueryiv(GLenum target, GLenum pname, GLint* params) { query_info(target, 0u, pname, params); }
void glint::query_info(GLenum target, uint32_t stream, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    const bool stamp = target == GL_TIMESTAMP && query_timer_bits();
    const uint32_t* cur = query_slot(target, stream);
    if (!cur && !stamp) return set_err(GL_INVALID_ENUM);
    if (pname != GL_QUERY_COUNTER_BITS && pname != GL_CURRENT_QUERY) return set_err(GL_INVALID_ENUM);
    if (stamp) return params ? (void)(*params = pname == GL_CURRENT_QUERY ? 0 : 64) : void();
    const GlQuery* q = cur ? find_query(ctx(), *cur) : nullptr;
    const uint32_t active = q && q->target == target ? *cur : 0u;
    if (params) *params = static_cast<GLint>(pname == GL_CURRENT_QUERY ? active : query_bits(target));
}

// Raster position (GL 2.1 section 2.13): the point through the vertex stage drawing would use; the
// fixed-function CPU path remains for devices without the programmable pipe
void glRasterPos4f(GLfloat x, GLfloat y, GLfloat z, GLfloat w) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kRasterPos4f, 0u, {x, y, z, w}})) return;
    if (begin_reject()) return;
    if (arb_invalid()) return set_err(GL_INVALID_OPERATION);
    GlContext& g = ctx();
    const float in[4] = {x, y, z, w};
    RasterVertex rv{};
    const bool staged = glsl_raster_vertex(in, rv);
    float cx, cy, cz, cw;
    if (staged) {
        cx = rv.clip[0], cy = rv.clip[1], cz = rv.clip[2], cw = rv.clip[3];
    } else {
        const Mat4& m = get_mvp();
        cx = m.m[0] * x + m.m[4] * y + m.m[8]  * z + m.m[12] * w;
        cy = m.m[1] * x + m.m[5] * y + m.m[9]  * z + m.m[13] * w;
        cz = m.m[2] * x + m.m[6] * y + m.m[10] * z + m.m[14] * w;
        cw = m.m[3] * x + m.m[7] * y + m.m[11] * z + m.m[15] * w;
    }
    g.raster_valid = !rv.user_clipped && cw > 0.0f && cx >= -cw && cx <= cw && cy >= -cw && cy <= cw &&
                     ((cz >= (g.clip_zero ? 0.0f : -cw) && cz <= cw) || misc_cap_on<GL_DEPTH_CLAMP>());
    if (!g.raster_valid) return;
    const float iw = 1.0f / cw;
    g.raster_pos[0] = g.vp.x + (cx * iw + 1.0f) * 0.5f * g.vp.width;
    g.raster_pos[1] = window_y(g, cy * iw);
    const float zmin = g.clip_zero ? 0.0f : -1.0f;
    g.raster_pos[2] = window_z(g, cz * iw < zmin ? zmin : cz * iw > 1.0f ? 1.0f : cz * iw); // beyond the planes with depth clamp
    g.raster_pos[3] = cw;
    const bool vclamp = vertex_clamp(g);
    auto lim = [vclamp](float f) { return vclamp ? clamp01(f) : f; };
    const Mat4& mv = g.mv_stack[g.mv_top];
    const float ex = mv.m[0] * x + mv.m[4] * y + mv.m[8]  * z + mv.m[12] * w;
    const float ey = mv.m[1] * x + mv.m[5] * y + mv.m[9]  * z + mv.m[13] * w;
    const float ez = mv.m[2] * x + mv.m[6] * y + mv.m[10] * z + mv.m[14] * w;
    // A shader's fog coordinate output is the raster distance
    g.raster_dist = rv.programmable ? (rv.fog_written ? rv.fog : 0.0f)
                  : g.fog_coord_src == GL_FOG_COORD ? g.cur_fog_coord : usr::sqrtf(ex * ex + ey * ey + ez * ez);
    if (staged && rv.color_written[0]) {
        for (uint32_t c = 0; c < 4; ++c) g.raster_color[c] = lim(rv.color[0][c]);
    } else {
        const float ow = w != 0.0f ? 1.0f / w : 1.0f;
        const GlImmVert v = shade_vertex(x * ow, y * ow, z * ow, g.cur_r, g.cur_g, g.cur_b, g.cur_a,
                                         g.cur_nx, g.cur_ny, g.cur_nz, tc_s(g.tex_units[0]), tc_t(g.tex_units[0]),
                                         tc_s(g.tex_units[1]), tc_t(g.tex_units[1]));
        g.raster_color[0] = lim(v.r), g.raster_color[1] = lim(v.g), g.raster_color[2] = lim(v.b), g.raster_color[3] = lim(v.a);
    }
    // The secondary colour has no alpha; unlit without a stage writing it, it is the current one
    if (staged && rv.color_written[1]) {
        for (uint32_t c = 0; c < 3; ++c) g.raster_color2[c] = lim(rv.color[1][c]);
    } else {
        const bool cur = rv.programmable || !g.lighting_en;
        g.raster_color2[0] = cur ? lim(g.cur_sec_r) : 0.0f, g.raster_color2[1] = cur ? lim(g.cur_sec_g) : 0.0f;
        g.raster_color2[2] = cur ? lim(g.cur_sec_b) : 0.0f;
    }
    g.raster_color2[3] = 1.0f;
    // Sets the stage did not write: current coordinates through each texture matrix
    for (uint32_t u = 0; u < kMaxTexCoords; ++u) {
        if (rv.tex_written >> u & 1u) {
            for (uint32_t c = 0; c < 4; ++c) g.raster_tex[u][c] = rv.tex[u][c];
            continue;
        }
        const GlTexUnit& tu = g.tex_units[u];
        const Mat4& tm = tu.tex_stack[tu.tex_top];
        const float c[4] = {tu.cur_u, tu.cur_v, tu.cur_r, tu.cur_q};
        for (int r = 0; r < 4; ++r)
            g.raster_tex[u][r] = tm.m[r] * c[0] + tm.m[4 + r] * c[1] + tm.m[8 + r] * c[2] + tm.m[12 + r] * c[3];
    }
    g.raster_index = g.cur_index;
}

// Window position (GL 2.1 section 2.13): window coordinates directly, depth through the depth range.
void glWindowPos3f(GLfloat x, GLfloat y, GLfloat z) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kWindowPos3f, 0u, {x, y, z, 0.0f}})) return;
    if (begin_reject()) return;
    GlContext& g = ctx();
    const float zc = z < 0.0f ? 0.0f : (z > 1.0f ? 1.0f : z);
    g.raster_pos[0] = x, g.raster_pos[1] = y;
    g.raster_pos[2] = g.vp.min_depth + zc * (g.vp.max_depth - g.vp.min_depth);
    g.raster_pos[3] = 1.0f;
    g.raster_valid = true;
    g.raster_dist = g.fog_coord_src == GL_FOG_COORD ? g.cur_fog_coord : 0.0f;
    g.raster_color[0] = g.cur_r, g.raster_color[1] = g.cur_g, g.raster_color[2] = g.cur_b, g.raster_color[3] = g.cur_a;
    g.raster_color2[0] = g.cur_sec_r, g.raster_color2[1] = g.cur_sec_g, g.raster_color2[2] = g.cur_sec_b;
    g.raster_color2[3] = 1.0f;
    for (uint32_t u = 0; u < kMaxTexCoords; ++u) {
        const GlTexUnit& tu = g.tex_units[u];
        g.raster_tex[u][0] = tu.cur_u, g.raster_tex[u][1] = tu.cur_v, g.raster_tex[u][2] = tu.cur_r;
        g.raster_tex[u][3] = tu.cur_q;
    }
    g.raster_index = g.cur_index;
}

void glIndexf(GLfloat c) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kIndexf, 0u, {c, 0.0f, 0.0f, 0.0f}})) return;
    ctx().cur_index = c;
}
void glIndexMask(GLuint mask) {
    if (core_rejects()) return;
    if (!gl_compile([=] { glIndexMask(mask); })) ctx().index_mask = mask;
}
void glClearIndex(GLfloat c) {
    if (core_rejects()) return;
    if (!gl_compile([=] { glClearIndex(c); })) ctx().clear_index = c;
}

void glPixelTransferf(GLenum pname, GLfloat v) {
    if (core_rejects()) return;
    if (gl_compile([=] { glPixelTransferf(pname, v); })) return;
    GlContext& g = ctx();
    switch (pname) {
    case GL_MAP_COLOR:    g.map_color = v != 0.0f; break;
    case GL_MAP_STENCIL:  g.map_stencil = v != 0.0f; break;
    case GL_INDEX_SHIFT:  g.index_shift = static_cast<int32_t>(v); break;
    case GL_INDEX_OFFSET: g.index_offset = static_cast<int32_t>(v); break;
    case GL_RED_SCALE:    g.px_scale[0] = v; break;
    case GL_GREEN_SCALE:  g.px_scale[1] = v; break;
    case GL_BLUE_SCALE:   g.px_scale[2] = v; break;
    case GL_ALPHA_SCALE:  g.px_scale[3] = v; break;
    case GL_DEPTH_SCALE:  g.depth_scale = v; break;
    case GL_RED_BIAS:     g.px_bias[0] = v; break;
    case GL_GREEN_BIAS:   g.px_bias[1] = v; break;
    case GL_BLUE_BIAS:    g.px_bias[2] = v; break;
    case GL_ALPHA_BIAS:   g.px_bias[3] = v; break;
    case GL_DEPTH_BIAS:   g.depth_bias = v; break;
    default:              set_err(GL_INVALID_ENUM); break;
    }
}

namespace {
bool swizzle_ok(GLenum s) { return (s >= GL_RED && s <= GL_ALPHA) || s == GL_ZERO || s == GL_ONE; }
} // namespace
GlTexture* glint::param_tex(GLenum target) {
    const uint32_t k = tex_tgt(target);
    if (k >= kTgtBuffer) { set_err(GL_INVALID_ENUM); return nullptr; } // buffer textures have no parameters
    GlContext& g = ctx();
    return ensure_tex(g, g.tex_units[g.active_tex_unit].bound[k]);
}

// Texture parameters (GL 2.1 table 3.19); enum values arrive converted to float.
void glTexParameterfv(GLenum target, GLenum pname, const GLfloat* v) {
    state_changed(kSgTexObj);
    if (gl_compile_data(v, (pname == GL_TEXTURE_BORDER_COLOR || pname == GL_TEXTURE_SWIZZLE_RGBA ? 4u : 1u) * sizeof(GLfloat), [=](const void* d_) { glTexParameterfv(target, pname, static_cast<const GLfloat*>(d_)); })) return;
    if (!v) return;
    if (enum_removed(pname)) return set_err(GL_INVALID_ENUM);
    GlTexture* tp = param_tex(target);
    if (!tp) return;
    GlTexture& t = *tp;
    const GLenum e = float_enum(v[0]);
    const bool rect = t.target == GL_TEXTURE_RECTANGLE;
    bool ok = true;
    const bool ms = tgt_ms(tex_tgt(t.target));
    GlSampling unused = t; // multisampled textures have no sampling state
    if (sampling_set(ms ? unused : static_cast<GlSampling&>(t), pname, v, rect, ok)) {
        if (!ok || ms) return set_err(GL_INVALID_ENUM);
        flush_tris();
        ctx().state_dirty = true;
        return;
    }
    switch (pname) {
    case GL_TEXTURE_PRIORITY:     t.priority = v[0] < 0.0f ? 0.0f : (v[0] > 1.0f ? 1.0f : v[0]); break;
    case GL_TEXTURE_BASE_LEVEL:
    case GL_TEXTURE_MAX_LEVEL:
        if (v[0] < 0.0f) return set_err(GL_INVALID_VALUE);
        if ((ms || rect) && pname == GL_TEXTURE_BASE_LEVEL && v[0] != 0.0f) return set_err(GL_INVALID_OPERATION);
        (pname == GL_TEXTURE_BASE_LEVEL ? t.base_level : t.max_level) = static_cast<int32_t>(v[0]);
        clamp_levels(t);
        break;
    case GL_GENERATE_MIPMAP:      t.auto_mips = v[0] != 0.0f; break;
    case GL_DEPTH_TEXTURE_MODE:
        if ((ok = e == GL_LUMINANCE || e == GL_INTENSITY || e == GL_ALPHA || e == GL_RED)) t.depth_mode = e;
        break;
    case GL_DEPTH_STENCIL_TEXTURE_MODE:
        if ((ok = stencil_tex_ok() && (e == GL_DEPTH_COMPONENT || e == GL_STENCIL_INDEX))) t.ds_mode = e;
        break;
    case GL_TEXTURE_SWIZZLE_R: case GL_TEXTURE_SWIZZLE_G: case GL_TEXTURE_SWIZZLE_B: case GL_TEXTURE_SWIZZLE_A:
        if ((ok = has_glsl(ctx()) && swizzle_ok(e))) t.swizzle[pname - GL_TEXTURE_SWIZZLE_R] = e;
        break;
    case GL_TEXTURE_SWIZZLE_RGBA:
        ok = has_glsl(ctx());
        for (int i = 0; i < 4; ++i) ok = ok && swizzle_ok(float_enum(v[i]));
        for (int i = 0; ok && i < 4; ++i) t.swizzle[i] = float_enum(v[i]);
        break;
    default:                      ok = false; break;
    }
    if (!ok) { set_err(GL_INVALID_ENUM); return; }
    flush_tris();
    ctx().state_dirty = true;
}

void glTexParameterf(GLenum target, GLenum pname, GLfloat param) {
    const bool vector = pname == GL_TEXTURE_SWIZZLE_RGBA || pname == GL_TEXTURE_BORDER_COLOR;
    if (vector && ctx().rec_list_id) { // lists hold the vector form, as in other implementations
        const GLfloat v[4] = {param, 0.0f, 0.0f, 0.0f};
        return glTexParameterfv(target, pname, v);
    }
    if (gl_compile([=] { glTexParameterf(target, pname, param); })) return;
    if (vector) return set_err(GL_INVALID_ENUM);
    glTexParameterfv(target, pname, &param);
}

void glTexParameteri(GLenum target, GLenum pname, GLint param) {
    glTexParameterf(target, pname, static_cast<GLfloat>(param));
}

void glGetTexParameterfv(GLenum target, GLenum pname, GLfloat* params) {
    if (begin_reject()) return;
    if (!params) return;
    if (enum_removed(pname)) return set_err(GL_INVALID_ENUM);
    GlTexture* tp = param_tex(target);
    if (!tp) return;
    const GlTexture& t = *tp;
    if (sampling_get(t, pname, params)) return;
    switch (pname) {
    case GL_TEXTURE_IMMUTABLE_FORMAT: *params = t.immutable ? 1.0f : 0.0f; break;
    case GL_TEXTURE_IMMUTABLE_LEVELS:
        if (!view_ok() && !es3_ok()) return set_err(GL_INVALID_ENUM);
        *params = t.immutable ? static_cast<float>(t.imm_levels) : 0.0f;
        break;
    case GL_TEXTURE_VIEW_MIN_LEVEL: case GL_TEXTURE_VIEW_NUM_LEVELS:
    case GL_TEXTURE_VIEW_MIN_LAYER: case GL_TEXTURE_VIEW_NUM_LAYERS: {
        if (!view_ok()) return set_err(GL_INVALID_ENUM);
        const uint32_t v = pname == GL_TEXTURE_VIEW_MIN_LEVEL ? t.view_level
                         : pname == GL_TEXTURE_VIEW_MIN_LAYER ? t.view_layer : pname == GL_TEXTURE_VIEW_NUM_LEVELS ? t.pipe_levels : tex_layer_count(t);
        *params = t.immutable ? static_cast<float>(v) : 0.0f;
        break;
    }
    case GL_IMAGE_FORMAT_COMPATIBILITY_TYPE:
        if (!images_ok()) return set_err(GL_INVALID_ENUM);
        *params = GL_IMAGE_FORMAT_COMPATIBILITY_BY_SIZE;
        break;
    case GL_TEXTURE_PRIORITY:     *params = t.priority; break;
    case GL_TEXTURE_RESIDENT:     *params = 1.0f; break;
    case GL_TEXTURE_BASE_LEVEL:   *params = static_cast<float>(t.base_level); break;
    case GL_TEXTURE_MAX_LEVEL:    *params = static_cast<float>(t.max_level); break;
    case GL_GENERATE_MIPMAP:      *params = t.auto_mips ? 1.0f : 0.0f; break;
    case GL_DEPTH_TEXTURE_MODE:   *params = static_cast<float>(t.depth_mode); break;
    case GL_DEPTH_STENCIL_TEXTURE_MODE:
        if (!stencil_tex_ok()) return set_err(GL_INVALID_ENUM);
        *params = static_cast<float>(t.ds_mode);
        break;
    case GL_TEXTURE_SWIZZLE_R: case GL_TEXTURE_SWIZZLE_G: case GL_TEXTURE_SWIZZLE_B: case GL_TEXTURE_SWIZZLE_A:
    case GL_TEXTURE_SWIZZLE_RGBA: {
        if (!has_glsl(ctx())) return set_err(GL_INVALID_ENUM);
        const bool all = pname == GL_TEXTURE_SWIZZLE_RGBA;
        for (uint32_t i = 0; i < (all ? 4u : 1u); ++i)
            params[i] = static_cast<float>(t.swizzle[all ? i : pname - GL_TEXTURE_SWIZZLE_R]);
        break;
    }
    default:                      set_err(GL_INVALID_ENUM); break;
    }
}

void glGetTexParameteriv(GLenum target, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    if (!params) return;
    GLfloat f[4]{};
    const ErrScope err;
    glGetTexParameterfv(target, pname, f);
    if (!err.ok()) return;
    // Border colour components map to the full integer range (GL 2.1 section 6.1.2).
    if (pname == GL_TEXTURE_BORDER_COLOR) {
        for (int i = 0; i < 4; ++i) params[i] = to_snorm32(f[i]);
    } else if (pname == GL_TEXTURE_SWIZZLE_RGBA) {
        for (int i = 0; i < 4; ++i) params[i] = static_cast<GLint>(f[i]);
    } else {
        params[0] = static_cast<GLint>(f[0]);
    }
}

void glGetTexEnvfv(GLenum target, GLenum pname, GLfloat* params) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    if (!params) return;
    const GlTexUnit& tu = ctx().tex_units[ctx().active_tex_unit];
    if (target == GL_TEXTURE_FILTER_CONTROL && pname == GL_TEXTURE_LOD_BIAS) {
        *params = tu.lod_bias;
        return;
    }
    if (target == GL_POINT_SPRITE && pname == GL_COORD_REPLACE) {
        *params = ctx().coord_replace >> ctx().active_tex_unit & 1u ? 1.0f : 0.0f;
        return;
    }
    if (target != GL_TEXTURE_ENV) { set_err(GL_INVALID_ENUM); return; }
    switch (pname) {
    case GL_TEXTURE_ENV_MODE:  *params = static_cast<float>(tu.env_mode); break;
    case GL_COMBINE_RGB:       *params = static_cast<float>(tu.combine_rgb); break;
    case GL_COMBINE_ALPHA:     *params = static_cast<float>(tu.combine_alpha); break;
    case GL_RGB_SCALE:         *params = tu.rgb_scale; break;
    case GL_ALPHA_SCALE:       *params = tu.alpha_scale; break;
    case GL_TEXTURE_ENV_COLOR:
        for (int i = 0; i < 4; ++i) params[i] = fragment_clamp(ctx()) ? clamp01(tu.env_color[i]) : tu.env_color[i];
        break;
    default:
        if (pname >= GL_SOURCE0_RGB && pname <= GL_SOURCE2_RGB) *params = float(tu.src_rgb[pname - GL_SOURCE0_RGB]);
        else if (pname >= GL_SOURCE0_ALPHA && pname <= GL_SOURCE2_ALPHA) *params = float(tu.src_alpha[pname - GL_SOURCE0_ALPHA]);
        else if (pname >= GL_OPERAND0_RGB && pname <= GL_OPERAND2_RGB) *params = float(tu.op_rgb[pname - GL_OPERAND0_RGB]);
        else if (pname >= GL_OPERAND0_ALPHA && pname <= GL_OPERAND2_ALPHA) *params = float(tu.op_alpha[pname - GL_OPERAND0_ALPHA]);
        else set_err(GL_INVALID_ENUM);
        break;
    }
}

void glGetTexEnviv(GLenum target, GLenum pname, GLint* params) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    if (!params) return;
    GLfloat f[4]{};
    const ErrScope err;
    glGetTexEnvfv(target, pname, f);
    if (!err.ok()) return;
    if (pname == GL_TEXTURE_ENV_COLOR) {
        for (int i = 0; i < 4; ++i) params[i] = to_snorm32(f[i]);
    } else {
        params[0] = static_cast<GLint>(f[0]);
    }
}

void glGetBooleanv(GLenum pname, GLboolean* params) {
    if (query_reject()) return;
    if (enum_removed(pname)) return set_err(GL_INVALID_ENUM);
    if (!params) return;
    if (const int v = cap_state(pname); v >= 0) {
        *params = v ? GL_TRUE : GL_FALSE;
        return;
    }
    GLfloat fv[16]{};
    const ErrScope err;
    glGetFloatv(pname, fv);
    if (!err.ok()) return;
    for (int i = 0, n = state_count(pname); i < n; ++i) params[i] = fv[i] != 0.0f ? GL_TRUE : GL_FALSE;
}

void glMatrixMode(GLenum mode) {
    if (core_rejects()) return;
    if (gl_compile([=] { glMatrixMode(mode); })) return;
    if (mode != GL_MODELVIEW && mode != GL_PROJECTION && mode != GL_TEXTURE && !(prog_matrix(mode) >= 0 && ctx().arb)) {
        set_err(GL_INVALID_ENUM);
        return;
    }
    ctx().mat_mode = mode;
}

void glLoadIdentity() {
    if (core_rejects()) return;
    if (gl_compile([=] { glLoadIdentity(); })) return;
    if (!tex_matrix_ok()) return;
    cur_matrix() = Mat4::identity();
    GlContext& g = ctx();
    if (g.mat_mode == GL_TEXTURE) g.tex_units[g.active_tex_unit].tex_non_ident = false;
    else g.mvp_dirty = true;
}

namespace {
void mark_matrix_dirty() {
    GlContext& g = ctx();
    if (g.mat_mode == GL_TEXTURE) g.tex_units[g.active_tex_unit].tex_non_ident = true;
    else g.mvp_dirty = true;
}
} // namespace

void glLoadMatrixf(const GLfloat* m16) {
    if (core_rejects()) return;
    if (gl_compile_data(m16, 16u * sizeof(GLfloat), [=](const void* d_) { glLoadMatrixf(static_cast<const GLfloat*>(d_)); })) return;
    if (!tex_matrix_ok()) return;
    if (!m16) return;
    Mat4& dst = cur_matrix();
    for (int i = 0; i < 16; ++i) dst.m[i] = m16[i];
    mark_matrix_dirty();
}

void glLoadTransposeMatrixf(const GLfloat* m16) {
    if (core_rejects()) return;
    if (gl_compile_data(m16, 16u * sizeof(GLfloat), [=](const void* d_) { glLoadTransposeMatrixf(static_cast<const GLfloat*>(d_)); })) return;
    if (!tex_matrix_ok()) return;
    if (!m16) return;
    Mat4& dst = cur_matrix();
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) dst.m[c * 4 + r] = m16[r * 4 + c];
    }
    mark_matrix_dirty();
}

void glPushMatrix() {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kPushMat, 0u, {}})) return;
    if (begin_reject()) return;
    if (!tex_matrix_ok()) return;
    GlContext& g = ctx();
    if (const int i = prog_matrix(g.mat_mode); i >= 0) {
        if (g.prog_top[i] + 1u < kProgMatrixStackDepth) {
            g.prog_stack[i][g.prog_top[i] + 1u] = g.prog_stack[i][g.prog_top[i]];
            ++g.prog_top[i];
        } else {
            set_err(GL_STACK_OVERFLOW);
        }
    } else if (g.mat_mode == GL_PROJECTION) {
        if (g.proj_top + 1u < kMatrixStackDepth) { g.proj_stack[g.proj_top + 1u] = g.proj_stack[g.proj_top]; ++g.proj_top; }
        else set_err(GL_STACK_OVERFLOW);
    } else if (g.mat_mode == GL_TEXTURE) {
        GlTexUnit& tu = g.tex_units[g.active_tex_unit];
        if (tu.tex_top + 1u < kMatrixStackDepth) { tu.tex_stack[tu.tex_top + 1u] = tu.tex_stack[tu.tex_top]; ++tu.tex_top; }
        else set_err(GL_STACK_OVERFLOW);
    } else {
        if (g.mv_top + 1u < kMatrixStackDepth) { g.mv_stack[g.mv_top + 1u] = g.mv_stack[g.mv_top]; ++g.mv_top; }
        else set_err(GL_STACK_OVERFLOW);
    }
}

void glPopMatrix() {
    if (core_rejects()) return;
    state_changed(mat_group());
    if (dl_record(DlOp{DlOpKind::kPopMat, 0u, {}})) return;
    if (begin_reject()) return;
    if (!tex_matrix_ok()) return;
    GlContext& g = ctx();
    if (const int i = prog_matrix(g.mat_mode); i >= 0) {
        if (g.prog_top[i] > 0u) --g.prog_top[i]; else set_err(GL_STACK_UNDERFLOW);
    } else if (g.mat_mode == GL_PROJECTION) {
        if (g.proj_top > 0u) --g.proj_top; else set_err(GL_STACK_UNDERFLOW);
    } else if (g.mat_mode == GL_TEXTURE) {
        GlTexUnit& tu = g.tex_units[g.active_tex_unit];
        if (tu.tex_top > 0u) --tu.tex_top; else set_err(GL_STACK_UNDERFLOW);
    } else {
        if (g.mv_top > 0u) --g.mv_top; else set_err(GL_STACK_UNDERFLOW);
    }
    mark_matrix_dirty();
}

void glMultMatrixf(const GLfloat* m16) {
    if (core_rejects()) return;
    if (gl_compile_data(m16, 16u * sizeof(GLfloat), [=](const void* d_) { glMultMatrixf(static_cast<const GLfloat*>(d_)); })) return;
    if (!tex_matrix_ok()) return;
    if (!m16) return;
    Mat4 rhs{};
    for (int i = 0; i < 16; ++i) rhs.m[i] = m16[i];
    cur_matrix() = gpu::core::util::mat4_mul(cur_matrix(), rhs);
    mark_matrix_dirty();
}

void glMultTransposeMatrixf(const GLfloat* m16) {
    if (core_rejects()) return;
    if (gl_compile_data(m16, 16u * sizeof(GLfloat), [=](const void* d_) { glMultTransposeMatrixf(static_cast<const GLfloat*>(d_)); })) return;
    if (!tex_matrix_ok()) return;
    if (!m16) return;
    Mat4 rhs{};
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) rhs.m[c * 4 + r] = m16[r * 4 + c];
    }
    cur_matrix() = gpu::core::util::mat4_mul(cur_matrix(), rhs);
    mark_matrix_dirty();
}

void glTranslatef(GLfloat x, GLfloat y, GLfloat z) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kTranslate, 0u, {x, y, z, 0.0f}})) return;
    if (begin_reject()) return;
    if (!tex_matrix_ok()) return;
    Mat4 t = Mat4::identity();
    t.m[12] = x; t.m[13] = y; t.m[14] = z;
    cur_matrix() = gpu::core::util::mat4_mul(cur_matrix(), t);
    mark_matrix_dirty();
}

void glScalef(GLfloat x, GLfloat y, GLfloat z) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kScale, 0u, {x, y, z, 0.0f}})) return;
    if (begin_reject()) return;
    if (!tex_matrix_ok()) return;
    Mat4 s = Mat4::identity();
    s.m[0] = x; s.m[5] = y; s.m[10] = z;
    cur_matrix() = gpu::core::util::mat4_mul(cur_matrix(), s);
    mark_matrix_dirty();
}

void glRotatef(GLfloat angle_deg, GLfloat x, GLfloat y, GLfloat z) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kRotate, 0u, {angle_deg, x, y, z}})) return;
    if (begin_reject()) return;
    if (!tex_matrix_ok()) return;
    const float len = usr::sqrtf(x * x + y * y + z * z);
    if (len < 1e-6f) return;
    const float ux = x / len, uy = y / len, uz = z / len;
    const float rad = angle_deg * (usr::kPi / 180.0f);
    const float c = usr::cosf(rad), s = usr::sinf(rad), ic = 1.0f - c;
    Mat4 r = Mat4::identity();
    r.m[0]  = ux * ux * ic + c;      r.m[4] = ux * uy * ic - uz * s; r.m[8]  = ux * uz * ic + uy * s;
    r.m[1]  = uy * ux * ic + uz * s; r.m[5] = uy * uy * ic + c;      r.m[9]  = uy * uz * ic - ux * s;
    r.m[2]  = uz * ux * ic - uy * s; r.m[6] = uz * uy * ic + ux * s; r.m[10] = uz * uz * ic + c;
    cur_matrix() = gpu::core::util::mat4_mul(cur_matrix(), r);
    mark_matrix_dirty();
}

void glOrtho(GLdouble left, GLdouble right, GLdouble bottom, GLdouble top, GLdouble znear, GLdouble zfar) {
    if (core_rejects()) return;
    if (gl_compile([=] { glOrtho(left, right, bottom, top, znear, zfar); })) return;
    if (!tex_matrix_ok()) return;
    const float rl = static_cast<float>(right - left);
    const float tb = static_cast<float>(top - bottom);
    const float fn = static_cast<float>(zfar - znear);
    if (rl == 0.0f || tb == 0.0f || fn == 0.0f) { set_err(GL_INVALID_VALUE); return; }
    Mat4 o{};
    o.m[0]  = 2.0f / rl;
    o.m[5]  = 2.0f / tb;
    o.m[10] = -2.0f / fn;
    o.m[12] = -static_cast<float>(right + left) / rl;
    o.m[13] = -static_cast<float>(top + bottom) / tb;
    o.m[14] = -static_cast<float>(zfar + znear) / fn;
    o.m[15] = 1.0f;
    cur_matrix() = gpu::core::util::mat4_mul(cur_matrix(), o);
    mark_matrix_dirty();
}

void glFrustum(GLdouble left, GLdouble right, GLdouble bottom, GLdouble top, GLdouble znear, GLdouble zfar) {
    if (core_rejects()) return;
    if (gl_compile([=] { glFrustum(left, right, bottom, top, znear, zfar); })) return;
    if (!tex_matrix_ok()) return;
    const float l = static_cast<float>(left), r = static_cast<float>(right),
                b = static_cast<float>(bottom), t = static_cast<float>(top),
                zn = static_cast<float>(znear), zf = static_cast<float>(zfar);
    const float rl = r - l, tb = t - b, fn = zf - zn;
    if (rl == 0.0f || tb == 0.0f || fn == 0.0f || zn <= 0.0f) { set_err(GL_INVALID_VALUE); return; }
    Mat4 p{};
    p.m[0]  = (2.0f * zn) / rl;
    p.m[5]  = (2.0f * zn) / tb;
    p.m[8]  = (r + l) / rl;
    p.m[9]  = (t + b) / tb;
    p.m[10] = -(zf + zn) / fn;
    p.m[11] = -1.0f;
    p.m[14] = -(2.0f * zf * zn) / fn;
    cur_matrix() = gpu::core::util::mat4_mul(cur_matrix(), p);
    mark_matrix_dirty();
}

void glPerspective(GLfloat fovy_deg, GLfloat aspect, GLfloat znear, GLfloat zfar) {
    const float half_rad = (fovy_deg * 0.5f) * (usr::kPi / 180.0f);
    const float top = znear * (usr::sinf(half_rad) / usr::cosf(half_rad));
    const float right = top * aspect;
    glFrustum(-right, right, -top, top, znear, zfar);
}

void glNormal3f(GLfloat nx, GLfloat ny, GLfloat nz) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kNormal3f, 0u, {nx, ny, nz, 0.0f}})) return;
    ctx().cur_nx = nx; ctx().cur_ny = ny; ctx().cur_nz = nz;
}

void glNormal3fv(const GLfloat* v) { if (v) glNormal3f(v[0], v[1], v[2]); }


namespace {

// Floats a light parameter takes, 0 for an invalid pname
int light_count(GLenum pname) {
    switch (pname) {
    case GL_AMBIENT: case GL_DIFFUSE: case GL_SPECULAR: case GL_POSITION: return 4;
    case GL_SPOT_DIRECTION: return 3;
    case GL_SPOT_EXPONENT: case GL_SPOT_CUTOFF: case GL_CONSTANT_ATTENUATION: case GL_LINEAR_ATTENUATION:
    case GL_QUADRATIC_ATTENUATION: return 1;
    default: return 0;
    }
}

bool face_ok(GLenum face) { return face == GL_FRONT || face == GL_BACK || face == GL_FRONT_AND_BACK; }

// Material members (bit 0 ambient, 1 diffuse, 2 specular, 3 emission) the current colour drives
uint32_t color_mat_bits(GLenum mode) {
    return mode == GL_AMBIENT ? 1u : mode == GL_DIFFUSE ? 2u : mode == GL_AMBIENT_AND_DIFFUSE ? 3u
         : mode == GL_SPECULAR ? 4u : mode == GL_EMISSION ? 8u : 0u;
}

void set_material(GlMaterial& m, uint32_t bits, const float* v) {
    float* dst[4] = {m.amb, m.diff, m.spec, m.emis};
    for (uint32_t i = 0; i < 4; ++i)
        if (bits >> i & 1u) for (int c = 0; c < 4; ++c) dst[i][c] = v[c];
}

} // namespace

namespace glint {

// GL_COLOR_MATERIAL: the tracked members of the tracked faces follow the current colour (GL 2.1 section 2.14.3)
void color_material_apply() {
    GlContext& g = ctx();
    if (!g.color_mat_en) return;
    state_changed(kSgBuiltin);
    const float c[4] = {g.cur_r, g.cur_g, g.cur_b, g.cur_a};
    const uint32_t bits = color_mat_bits(g.color_mat_mode);
    if (g.color_mat_face != GL_BACK) set_material(g.mat, bits, c);
    if (g.color_mat_face != GL_FRONT) set_material(g.mat_back, bits, c);
}

} // namespace glint

void glLightfv(GLenum light, GLenum pname, const GLfloat* params) {
    if (core_rejects()) return;
    state_changed(kSgBuiltin);
    if (light < GL_LIGHT0 || light >= GL_LIGHT0 + kMaxGlLights || !light_count(pname)) return set_err(GL_INVALID_ENUM);
    if (!params) return;
    DlOp op{DlOpKind::kLight, light, {}, pname};
    for (int i = 0; i < light_count(pname); ++i) op.f[i] = params[i];
    if (dl_record(op)) return;
    if (begin_reject()) return;
    flush_tris();
    GlLight& L = ctx().lights[light - GL_LIGHT0];
    if (pname == GL_POSITION) {
        const Mat4& mv = ctx().mv_stack[ctx().mv_top];
        for (int i = 0; i < 4; ++i) {
            L.pos[i] = params[i];
            L.eye_pos[i] = mv.m[i] * params[0] + mv.m[4 + i] * params[1] + mv.m[8 + i] * params[2] + mv.m[12 + i] * params[3];
        }
    }
    else if (pname == GL_AMBIENT)  for (int i = 0; i < 4; ++i) L.amb[i]  = params[i];
    else if (pname == GL_DIFFUSE)  for (int i = 0; i < 4; ++i) L.diff[i] = params[i];
    else if (pname == GL_SPECULAR) for (int i = 0; i < 4; ++i) L.spec[i] = params[i];
    else if (pname == GL_SPOT_DIRECTION) {
        const Mat4& mv = ctx().mv_stack[ctx().mv_top];
        for (int i = 0; i < 3; ++i) L.spot_dir[i] = mv.m[i] * params[0] + mv.m[4 + i] * params[1] + mv.m[8 + i] * params[2];
    } else if (pname == GL_SPOT_EXPONENT) {
        if (params[0] < 0.0f || params[0] > 128.0f) return set_err(GL_INVALID_VALUE);
        L.spot_exp = params[0];
    } else if (pname == GL_SPOT_CUTOFF) {
        if ((params[0] < 0.0f || params[0] > 90.0f) && params[0] != 180.0f) return set_err(GL_INVALID_VALUE);
        L.spot_cutoff = params[0];
    } else {
        if (params[0] < 0.0f) return set_err(GL_INVALID_VALUE);
        L.att[pname - GL_CONSTANT_ATTENUATION] = params[0];
    }
}

void glGetLightfv(GLenum light, GLenum pname, GLfloat* params) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    if (light < GL_LIGHT0 || light >= GL_LIGHT0 + kMaxGlLights || !light_count(pname)) return set_err(GL_INVALID_ENUM);
    if (!params) return;
    const GlLight& L = ctx().lights[light - GL_LIGHT0];
    auto put = [params](const float* v, int n) { for (int i = 0; i < n; ++i) params[i] = v[i]; };
    switch (pname) {
    case GL_AMBIENT: put(L.amb, 4); break;
    case GL_DIFFUSE: put(L.diff, 4); break;
    case GL_SPECULAR: put(L.spec, 4); break;
    case GL_POSITION: put(L.eye_pos, 4); break;
    case GL_SPOT_DIRECTION: put(L.spot_dir, 3); break;
    case GL_SPOT_EXPONENT: params[0] = L.spot_exp; break;
    case GL_SPOT_CUTOFF: params[0] = L.spot_cutoff; break;
    default: params[0] = L.att[pname - GL_CONSTANT_ATTENUATION]; break;
    }
}

void glGetLightiv(GLenum light, GLenum pname, GLint* params) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    GLfloat f[4] = {};
    glGetLightfv(light, pname, f);
    if (!params || !light_count(pname)) return;
    // Colours map to the full integer range (GL 2.1 section 6.1.2)
    const bool color = pname == GL_AMBIENT || pname == GL_DIFFUSE || pname == GL_SPECULAR;
    for (int i = 0; i < light_count(pname); ++i)
        params[i] = color ? to_snorm32(f[i]) : static_cast<GLint>(f[i] < 0 ? f[i] - 0.5f : f[i] + 0.5f);
}

void glLightModelfv(GLenum pname, const GLfloat* params) {
    if (core_rejects()) return;
    state_changed(kSgRaster | kSgFf | kSgBuiltin);
    if (pname != GL_LIGHT_MODEL_AMBIENT && pname != GL_LIGHT_MODEL_LOCAL_VIEWER && pname != GL_LIGHT_MODEL_TWO_SIDE &&
        pname != GL_LIGHT_MODEL_COLOR_CONTROL)
        return set_err(GL_INVALID_ENUM);
    if (!params) return;
    if (pname == GL_LIGHT_MODEL_COLOR_CONTROL && params[0] != static_cast<float>(GL_SINGLE_COLOR) &&
        params[0] != static_cast<float>(GL_SEPARATE_SPECULAR_COLOR))
        return set_err(GL_INVALID_ENUM);
    DlOp op{DlOpKind::kLightModel, pname, {params[0]}, 0u};
    if (pname == GL_LIGHT_MODEL_AMBIENT) for (int i = 1; i < 4; ++i) op.f[i] = params[i];
    if (dl_record(op)) return;
    if (begin_reject()) return;
    flush_tris();
    GlContext& g = ctx();
    if (pname == GL_LIGHT_MODEL_AMBIENT) for (int i = 0; i < 4; ++i) g.light_model_amb[i] = params[i];
    else if (pname == GL_LIGHT_MODEL_LOCAL_VIEWER) g.light_local_viewer = params[0] != 0.0f;
    else if (pname == GL_LIGHT_MODEL_TWO_SIDE) g.light_two_side = params[0] != 0.0f;
    else g.color_ctrl = float_enum(params[0]);
}

void glLightModeli(GLenum pname, GLint param) {
    if (core_rejects()) return;
    if (gl_compile([=] { glLightModeli(pname, param); })) return;
    const GLfloat f[4] = {static_cast<GLfloat>(param), 0.0f, 0.0f, 0.0f};
    glLightModelfv(pname, f);
}

void glMaterialfv(GLenum face, GLenum pname, const GLfloat* params) {
    if (core_rejects()) return;
    state_changed(kSgBuiltin);
    const uint32_t bits = color_mat_bits(pname);
    if (!face_ok(face) || (!bits && pname != GL_SHININESS && pname != GL_COLOR_INDEXES)) return set_err(GL_INVALID_ENUM);
    if (!params) return;
    DlOp op{DlOpKind::kMaterial, face, {}, pname};
    for (int i = 0; i < (pname == GL_SHININESS ? 1 : pname == GL_COLOR_INDEXES ? 3 : 4); ++i) op.f[i] = params[i];
    if (dl_record(op)) return;
    GlContext& g = ctx();
    if (pname == GL_SHININESS && (params[0] < 0.0f || params[0] > 128.0f)) return set_err(GL_INVALID_VALUE);
    if (pname == GL_COLOR_INDEXES) return;
    flush_tris();
    if (g.in_begin && (glsl_active() || ff_pipe_active())) glsl_imm_material();
    // Members tracking the current colour ignore glMaterial while GL_COLOR_MATERIAL is enabled
    const uint32_t tracked = g.color_mat_en ? color_mat_bits(g.color_mat_mode) : 0u;
    for (int f = 0; f < 2; ++f) {
        const GLenum which = f ? GL_BACK : GL_FRONT;
        if (face != GL_FRONT_AND_BACK && face != which) continue;
        GlMaterial& m = f ? g.mat_back : g.mat;
        const bool track = g.color_mat_face == GL_FRONT_AND_BACK || g.color_mat_face == which;
        if (pname == GL_SHININESS) m.shininess = params[0];
        else set_material(m, track ? bits & ~tracked : bits, params);
    }
}

// Single-valued form of any material parameter, the other components zero (as Mesa _mesa_Materialf)
void glMaterialf(GLenum face, GLenum pname, GLfloat param) {
    const GLfloat v[4] = {param, 0.0f, 0.0f, 0.0f};
    glMaterialfv(face, pname, v);
}

void glGetMaterialfv(GLenum face, GLenum pname, GLfloat* params) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    if ((face != GL_FRONT && face != GL_BACK) ||
        (pname != GL_AMBIENT && pname != GL_DIFFUSE && pname != GL_SPECULAR && pname != GL_EMISSION &&
         pname != GL_SHININESS && pname != GL_COLOR_INDEXES))
        return set_err(GL_INVALID_ENUM);
    if (!params) return;
    const GlContext& g = ctx();
    const GlMaterial& m = face == GL_BACK ? g.mat_back : g.mat;
    const float* v = pname == GL_AMBIENT ? m.amb : pname == GL_DIFFUSE ? m.diff : pname == GL_SPECULAR ? m.spec : m.emis;
    if (pname == GL_SHININESS) params[0] = m.shininess;
    else if (pname == GL_COLOR_INDEXES) params[0] = 0.0f, params[1] = 1.0f, params[2] = 1.0f;
    else for (int i = 0; i < 4; ++i) params[i] = v[i];
}

void glGetMaterialiv(GLenum face, GLenum pname, GLint* params) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    GLfloat f[4] = {};
    glGetMaterialfv(face, pname, f);
    if (!params) return;
    const int n = pname == GL_SHININESS ? 1 : pname == GL_COLOR_INDEXES ? 3 : 4;
    const bool color = n == 4;
    for (int i = 0; i < n; ++i)
        params[i] = color ? to_snorm32(f[i]) : static_cast<GLint>(f[i] + 0.5f);
}

void glColorMaterial(GLenum face, GLenum mode) {
    if (core_rejects()) return;
    state_changed(kSgFf | kSgBuiltin);
    if (!face_ok(face) || !color_mat_bits(mode)) return set_err(GL_INVALID_ENUM);
    if (dl_record(DlOp{DlOpKind::kColorMaterial, face, {}, mode})) return;
    if (begin_reject()) return;
    flush_tris();
    GlContext& g = ctx();
    g.color_mat_face = face, g.color_mat_mode = mode;
    color_material_apply();
}

namespace {
// Scalar fog parameter (GL 2.1 section 3.10)
void fog_set(GLenum pname, GLfloat v) {
    state_changed(kSgFf | kSgBuiltin);
    GlContext& g = ctx();
    const GLenum e = float_enum(v);
    switch (pname) {
    case GL_FOG_MODE:
        if (e != GL_LINEAR && e != GL_EXP && e != GL_EXP2) return set_err(GL_INVALID_ENUM);
        g.fog_mode = e;
        break;
    case GL_FOG_COORD_SRC:
        if (e != GL_FOG_COORD && e != GL_FRAGMENT_DEPTH) return set_err(GL_INVALID_ENUM);
        g.fog_coord_src = e;
        break;
    case GL_FOG_DENSITY:
        if (v < 0.0f) return set_err(GL_INVALID_VALUE);
        g.fog_density = v;
        break;
    case GL_FOG_START: g.fog_start = v; break;
    case GL_FOG_END: g.fog_end = v; break;
    case GL_FOG_INDEX: g.fog_index = v; break;
    default: return set_err(GL_INVALID_ENUM);
    }
    g.fog_dirty = true;
}
} // namespace

void glFogi(GLenum pname, GLint param) {
    if (core_rejects()) return;
    if (gl_compile([=] { glFogi(pname, param); })) return;
    fog_set(pname, static_cast<GLfloat>(param));
}

void glFogf(GLenum pname, GLfloat param) {
    if (core_rejects()) return;
    if (gl_compile([=] { glFogf(pname, param); })) return;
    fog_set(pname, param);
}

void glFogfv(GLenum pname, const GLfloat* params) {
    if (core_rejects()) return;
    state_changed(kSgFf | kSgBuiltin);
    if (gl_compile_data(params, (pname == GL_FOG_COLOR ? 4u : 1u) * sizeof(GLfloat), [=](const void* d_) { glFogfv(pname, static_cast<const GLfloat*>(d_)); })) return;
    if (!params) return;
    if (pname != GL_FOG_COLOR) return fog_set(pname, params[0]);
    for (int i = 0; i < 4; ++i) ctx().fog_color[i] = params[i];
    ctx().fog_dirty = true;
}

void glActiveTexture(GLenum texture) {
    if (gl_compile([=] { glActiveTexture(texture); })) return;
    if (texture < GL_TEXTURE0 || texture >= GL_TEXTURE0 + tex_unit_limit()) { set_err(GL_INVALID_ENUM); return; }
    flush_tris();
    ctx().active_tex_unit = texture - GL_TEXTURE0;
}

void glClientActiveTexture(GLenum texture) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    // Texture coordinate sets end at GL_MAX_TEXTURE_COORDS (GL 2.1 section 2.8)
    if (texture < GL_TEXTURE0 || texture >= GL_TEXTURE0 + kMaxTexCoords) { set_err(GL_INVALID_ENUM); return; }
    ctx().client_tex_unit = texture - GL_TEXTURE0;
}

void glMultiTexCoord2f(GLenum target, GLfloat s, GLfloat t) { glMultiTexCoord4f(target, s, t, 0.0f, 1.0f); }

void glMultiTexCoord2fv(GLenum target, const GLfloat* v) {
    if (v) glMultiTexCoord2f(target, v[0], v[1]);
}

void glMultiTexCoord4f(GLenum target, GLfloat s, GLfloat t, GLfloat r, GLfloat q) {
    if (core_rejects()) return;
    if (target < GL_TEXTURE0 || target >= GL_TEXTURE0 + kMaxTexUnits) return;
    const uint32_t u = target - GL_TEXTURE0;
    if (dl_record(DlOp{DlOpKind::kTexCoord2f, u, {s, t, r, q}})) return;
    GlTexUnit& tu = ctx().tex_units[u];
    tu.cur_u = s, tu.cur_v = t, tu.cur_r = r, tu.cur_q = q;
}

void glGenTextures(GLsizei n, GLuint* textures) {
    if (begin_reject()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (!textures || n == 0) return;
    GlContext& g = ctx();
    GLsizei out = 0;
    for (size_t i = 0; i < g.textures.count && out < n; ++i) {
        if (!g.textures[i].allocated) {
            init_tex(g.textures[i]);
            textures[out++] = static_cast<GLuint>(i + 1u);
        }
    }
    while (out < n) {
        const size_t idx = g.textures.count;
        if (!g.textures.resize(idx + 1u)) { set_err(GL_OUT_OF_MEMORY); break; }
        init_tex(g.textures[idx]);
        textures[out++] = static_cast<GLuint>(idx + 1u);
    }
}

void glDeleteTextures(GLsizei n, const GLuint* textures) {
    state_changed(kSgTexObj);
    if (begin_reject()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (!textures || n == 0) return;
    GlContext& g = ctx();
    flush_tris();
    flush_cs();
    for (GLsizei i = 0; i < n; ++i) {
        const GLuint id = textures[i];
        GlTexture* tp = id < kDefTex ? find_tex(g, id) : nullptr;
        if (!tp || !tp->allocated) continue;
        GlTexture& t = *tp;
        tex_detach(id);
        label_drop(GL_TEXTURE, id);
        glsl_tex_delete(t);
        if (t.gem_handle != 0u) {
            abi::DrmReq cl{};
            cl.op = static_cast<uint32_t>(abi::DrmOp::kGemClose);
            cl.handle = t.gem_handle;
            abi::DrmResp clr{};
            drm_call(cl, &clr);
        }
        t.allocated = false;
        t.gem_handle = 0u;
        if (t.buffer) t.buffer = 0u, sweep_buffers();
        for (size_t u = 0u; u < kMaxTexUnits; ++u)
            for (uint32_t k = 0; k < kTgtCount; ++k)
                if (g.tex_units[u].bound[k] == id) g.tex_units[u].bound[k] = kDefTex + k, g.state_dirty = true;
    }
}

namespace {
// Texture objects exist from their first bind (GL 2.1 section 3.8.12)
GlTexture* named_tex(GlContext& g, GLuint id) {
    GlTexture* t = id && id < kDefTex ? find_tex(g, id) : nullptr;
    return t && t->allocated && t->target ? t : nullptr;
}
} // namespace

GLboolean glIsTexture(GLuint texture) {
    if (begin_reject()) return GL_FALSE;
    return named_tex(ctx(), texture) ? GL_TRUE : GL_FALSE;
}

// All texture objects are resident: GL_TRUE leaves residences unchanged
GLboolean glAreTexturesResident(GLsizei n, const GLuint* textures, GLboolean* residences) {
    if (core_rejects()) return GL_FALSE;
    if (begin_reject()) return GL_FALSE;
    if (n < 0) return set_err(GL_INVALID_VALUE), GL_FALSE;
    (void)residences;
    for (GLsizei i = 0; i < n; ++i)
        if (!textures || !named_tex(ctx(), textures[i])) return set_err(GL_INVALID_VALUE), GL_FALSE;
    return GL_TRUE;
}

void glPrioritizeTextures(GLsizei n, const GLuint* textures, const GLclampf* priorities) {
    if (core_rejects()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (n && (!textures || !priorities)) return;
    // Compiled with a copy of the names and priorities
    const size_t un = static_cast<size_t>(n);
    gpu::Vec<uint32_t> d;
    if (!d.resize(un * 2u)) return set_err(GL_OUT_OF_MEMORY);
    for (size_t i = 0; i < un; ++i) d[i] = textures[i], __builtin_memcpy(&d[un + i], &priorities[i], 4);
    auto run = [un](const void* p) {
        const auto* v = static_cast<const uint32_t*>(p);
        for (size_t i = 0; i < un; ++i) {
            float f;
            __builtin_memcpy(&f, &v[un + i], 4);
            if (GlTexture* t = named_tex(ctx(), v[i])) t->priority = f < 0.0f ? 0.0f : f > 1.0f ? 1.0f : f;
        }
    };
    if (gl_compile_data(un ? d.data() : nullptr, un * 8u, run)) return;
    run(d.data());
}

// A texture object takes the target of its first bind (GL 2.1 section 3.8.12).
void glBindTexture(GLenum target, GLuint texture) {
    state_changed(kSgTex | kSgFf);
    const uint32_t k = tex_tgt(target);
    if (!tgt_ok(k)) return set_err(GL_INVALID_ENUM);
    if (dl_record(DlOp{DlOpKind::kBindTex, texture, {static_cast<float>(target)}})) return;
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (texture >= kDefTex) return set_err(GL_INVALID_VALUE);
    if (texture == 0u) texture = kDefTex + k;
    {
        if (g.core && texture < kDefTex && !find_tex(g, texture)) return set_err(GL_INVALID_OPERATION); // not from glGenTextures
        GlTexture* t = ensure_tex(g, texture);
        if (!t) return set_err(GL_OUT_OF_MEMORY);
        if (t->target && t->target != target) return set_err(GL_INVALID_OPERATION);
        if (!t->target) tex_set_target(*t, target);
    }
    if (g.tex_units[g.active_tex_unit].bound[k] == texture) return;
    flush_tris();
    g.tex_units[g.active_tex_unit].bound[k] = texture;
    g.state_dirty = true;
}

void glTexEnvi(GLenum target, GLenum pname, GLint param) {
    if (core_rejects()) return;
    state_changed(kSgTex | kSgFf | kSgBuiltin);
    if (gl_compile([=] { glTexEnvi(target, pname, param); })) return;
    if (target == GL_TEXTURE_FILTER_CONTROL) return glTexEnvf(target, pname, static_cast<float>(param));
    if (target == GL_POINT_SPRITE) {
        if (pname != GL_COORD_REPLACE) return set_err(GL_INVALID_ENUM);
        if (param != GL_TRUE && param != GL_FALSE) return set_err(GL_INVALID_VALUE);
        GlContext& g = ctx();
        const uint32_t bit = 1u << g.active_tex_unit;
        g.coord_replace = param ? g.coord_replace | bit : g.coord_replace & ~bit;
        return;
    }
    if (target != GL_TEXTURE_ENV) return set_err(GL_INVALID_ENUM);
    if (pname == GL_RGB_SCALE || pname == GL_ALPHA_SCALE) return glTexEnvf(target, pname, static_cast<float>(param));
    GlTexUnit& tu = ctx().tex_units[ctx().active_tex_unit];
    const GLenum e = static_cast<GLenum>(param);
    // Values of GL 2.1 tables 3.22 - 3.24
    const bool combine = e == GL_REPLACE || e == GL_MODULATE || e == GL_ADD || e == GL_ADD_SIGNED ||
                         e == GL_INTERPOLATE || e == GL_SUBTRACT;
    const bool alpha_op = e == GL_SRC_ALPHA || e == GL_ONE_MINUS_SRC_ALPHA;
    GLenum* dst = nullptr;
    bool ok = false;
    if (pname == GL_TEXTURE_ENV_MODE) {
        dst = &tu.env_mode;
        ok = e == GL_MODULATE || e == GL_DECAL || e == GL_BLEND || e == GL_REPLACE || e == GL_ADD || e == GL_COMBINE;
    } else if (pname == GL_COMBINE_RGB) {
        dst = &tu.combine_rgb, ok = combine || e == GL_DOT3_RGB || e == GL_DOT3_RGBA;
    } else if (pname == GL_COMBINE_ALPHA) {
        dst = &tu.combine_alpha, ok = combine;
    } else if ((pname >= GL_SOURCE0_RGB && pname <= GL_SOURCE2_RGB) ||
               (pname >= GL_SOURCE0_ALPHA && pname <= GL_SOURCE2_ALPHA)) {
        dst = pname <= GL_SOURCE2_RGB ? &tu.src_rgb[pname - GL_SOURCE0_RGB] : &tu.src_alpha[pname - GL_SOURCE0_ALPHA];
        ok = e == GL_TEXTURE || (e >= GL_TEXTURE0 && e < GL_TEXTURE0 + tex_unit_limit()) || e == GL_CONSTANT ||
             e == GL_PRIMARY_COLOR || e == GL_PREVIOUS;
    } else if (pname >= GL_OPERAND0_RGB && pname <= GL_OPERAND2_RGB) {
        dst = &tu.op_rgb[pname - GL_OPERAND0_RGB], ok = alpha_op || e == GL_SRC_COLOR || e == GL_ONE_MINUS_SRC_COLOR;
    } else if (pname >= GL_OPERAND0_ALPHA && pname <= GL_OPERAND2_ALPHA) {
        dst = &tu.op_alpha[pname - GL_OPERAND0_ALPHA], ok = alpha_op;
    }
    if (!ok || !fixed_env_ok(pname, e)) return set_err(GL_INVALID_ENUM);
    flush_tris();
    *dst = e;
    ctx().state_dirty = true;
}

void glTexEnvf(GLenum target, GLenum pname, GLfloat param) {
    if (core_rejects()) return;
    state_changed(kSgTex | kSgFf | kSgBuiltin);
    if (gl_compile([=] { glTexEnvf(target, pname, param); })) return;
    if (target == GL_TEXTURE_FILTER_CONTROL) {
        if (pname != GL_TEXTURE_LOD_BIAS) return set_err(GL_INVALID_ENUM);
        flush_tris();
        ctx().tex_units[ctx().active_tex_unit].lod_bias = param;
        ctx().state_dirty = true;
        return;
    }
    if (target == GL_TEXTURE_ENV && (pname == GL_RGB_SCALE || pname == GL_ALPHA_SCALE)) {
        // Scales are 1, 2 or 4 (GL 2.1 section 3.8.13)
        if (param != 1.0f && param != 2.0f && param != 4.0f) return set_err(GL_INVALID_VALUE);
        flush_tris();
        GlTexUnit& tu = ctx().tex_units[ctx().active_tex_unit];
        (pname == GL_RGB_SCALE ? tu.rgb_scale : tu.alpha_scale) = param;
        ctx().state_dirty = true;
        return;
    }
    glTexEnvi(target, pname, static_cast<GLint>(param));
}

void glTexEnvfv(GLenum target, GLenum pname, const GLfloat* params) {
    if (core_rejects()) return;
    state_changed(kSgTex | kSgFf | kSgBuiltin);
    if (gl_compile_data(params, (pname == GL_TEXTURE_ENV_COLOR ? 4u : 1u) * sizeof(GLfloat), [=](const void* d_) { glTexEnvfv(target, pname, static_cast<const GLfloat*>(d_)); })) return;
    if (target == GL_TEXTURE_ENV && pname == GL_TEXTURE_ENV_COLOR && params) {
        flush_tris();
        GlTexUnit& tu = ctx().tex_units[ctx().active_tex_unit];
        for (int i = 0; i < 4; ++i) tu.env_color[i] = params[i];
        ctx().state_dirty = true;
    } else if (params) {
        glTexEnvf(target, pname, params[0]);
    }
}

// 1D images are stored as width x 1 two-dimensional images.
// Argument errors of GL 2.1 section 3.8.1 for an image of target k: levels up to log2 of the maximum size,
// each at most 2^(k - level) + 2 border wide. Proxy images only update the proxy state. True to specify the image.
bool glint::tex_image_args(uint32_t k, bool proxy, GLint level, GLint internalformat, GLsizei width, GLsizei height,
                           GLsizei depth, GLint border, GLenum format, GLenum type) {
    if (const GLenum e = px_error(format, type)) return set_err(e), false;
    if (const GlTexture* t = proxy ? nullptr : find_tex(ctx(), ctx().tex_units[ctx().active_tex_unit].bound[k]); t && t->immutable)
        return set_err(GL_INVALID_OPERATION), false;
    const GLenum base = ifmt_removed(static_cast<GLenum>(internalformat)) ? GL_NONE : base_internal_format(internalformat);
    // S3TC and RGTC images are two-dimensional, in layers too, BPTC also in slices, all without border
    if (comp_fmt(internalformat) != abi::PipeFmt::kNone) {
        if (k != kTgt2D && k != kTgtCube && !comp_sliced(k, internalformat)) return set_err(k == kTgt3D && gpu::bc::is_etc2(comp_fmt(internalformat)) ? GL_INVALID_OPERATION : GL_INVALID_ENUM), false;
        if (border) return set_err(GL_INVALID_OPERATION), false;
    }
    const uint32_t max = k == kTgt3D ? max_tex_3d_size() : k == kTgtCube || k == kTgtCubeArray ? max_cube_size()
                       : k == kTgtRect ? max_rect_size() : k >= kTgtFixed && !max_tex_layers() ? 0u : max_tex_size();
    int32_t maxl = 0;
    while (k != kTgtRect && (max >> maxl) > 1u) ++maxl;
    // Rectangles have one level and no border (ARB_texture_rectangle)
    if (k == kTgtRect && border) return set_err(GL_INVALID_VALUE), false;
    // Cube map faces are square (GL 2.1 section 3.8.1); proxies of other sizes do not fit
    if (!proxy && ((k == kTgtCube && width != height) || (k == kTgtCubeArray && (width != height || depth % 6)))) return set_err(GL_INVALID_VALUE), false;
    if (base == GL_NONE || level < 0 || level > maxl || width < 0 || height < 0 || depth < 0 ||
        (border != 0 && border != 1) ||
        (border && (width < 2 || k == kTgtCubeArray || (k != kTgt1D && k != kTgt1DArray && height < 2) || (k == kTgt3D && depth < 2))))
        return set_err(GL_INVALID_VALUE), false;
    if (!format_agrees(base, format) || (k == kTgt3D && depth_base(base)) ||
        int_pixels(format) != fmt_is_int(color_fmt(static_cast<GLenum>(internalformat))))
        return set_err(GL_INVALID_OPERATION), false;
    if (!fixed_image_ok(k, base, static_cast<uint32_t>(width - 2 * border), k == kTgt1D ? 1u : static_cast<uint32_t>(height - 2 * border)))
        return set_err(GL_INVALID_VALUE), false;
    const int64_t lim = max ? int64_t{max >> level} + 2 * border : 0;
    // Images above the texture memory budget are too large, like Mesa's max_texture_mb (gallium default 1024)
    const uint64_t faces = k == kTgtCube ? kCubeFaces : 1u;
    const uint32_t texel = fmt_words(image_fmt(base, static_cast<GLenum>(internalformat))) * 4u;
    const uint64_t bytes = uint64_t(width) * uint64_t(height) * uint64_t(depth) * texel * faces;
    const bool sized = bytes <= uint64_t{kMaxTextureMbytes} << 20;
    // Layers of array textures have a limit of their own, the same on every level (EXT_texture_array)
    const int64_t layers = k >= kTgtFixed ? max_tex_layers() : 0;
    const bool fits = width <= lim && height <= (k == kTgt1DArray ? layers : lim) && depth <= (tgt_depth_layers(k) ? layers : lim) &&
                      ((k != kTgtCube && k != kTgtCubeArray) || width == height) && (k != kTgtCubeArray || depth % 6 == 0);
    if (proxy) {
        ctx().proxy[k] = fits && sized ? GlProxy{static_cast<uint32_t>(level), static_cast<uint32_t>(width),
                                        static_cast<uint32_t>(height), static_cast<uint32_t>(depth),
                                        static_cast<GLenum>(internalformat), base, 0u, false}
                              : GlProxy{};
        return false;
    }
    if (!fits) return set_err(GL_INVALID_VALUE), false;
    if (!sized) return set_err(GL_OUT_OF_MEMORY), false;
    return true;
}

// The same for images of uncompressed texels, which ETC2 and EAC formats do not take (GL 4.6 table 8.14) but for glTexStorage
static bool texel_image_args(uint32_t k, bool proxy, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLsizei depth,
                             GLint border, GLenum format, GLenum type) {
    if (!tex_image_args(k, proxy, level, internalformat, width, height, depth, border, format, type)) return false;
    if (!gpu::bc::is_etc2(comp_fmt(internalformat))) return true;
    const GlTexture* t = proxy ? nullptr : find_tex(ctx(), ctx().tex_units[ctx().active_tex_unit].bound[k]);
    return (t && t->storage_levels) || (set_err(GL_INVALID_OPERATION), false);
}

namespace {
// Texture borders are stripped like Mesa does for gallium drivers: the image keeps its interior, the unpack
// state skips the border texels for the duration of the call
struct StripBorder {
    GlContext& g;
    uint32_t rl, ih, sp, sr, si;
    StripBorder(uint32_t k, GLsizei& w, GLsizei& h, GLsizei& d)
        : g(ctx()), rl(g.unpack_row_len), ih(g.unpack_img_height), sp(g.unpack_skip_px), sr(g.unpack_skip_rows),
          si(g.unpack_skip_imgs) {
        if (!rl) g.unpack_row_len = static_cast<uint32_t>(w);
        if (!ih) g.unpack_img_height = static_cast<uint32_t>(h);
        ++g.unpack_skip_px, w -= 2;
        if (k != kTgt1D && k != kTgt1DArray) ++g.unpack_skip_rows, h -= 2;
        if (k == kTgt3D) ++g.unpack_skip_imgs, d -= 2;
    }
    ~StripBorder() {
        g.unpack_row_len = rl, g.unpack_img_height = ih, g.unpack_skip_px = sp, g.unpack_skip_rows = sr;
        g.unpack_skip_imgs = si;
    }
};
} // namespace

// Level 0 storage of the plain BO the triangle commands sample; want_fmt is the GlTexture::tex_fmt code
bool glint::tex_gem_alloc(GlTexture& tex, uint32_t w, uint32_t h, uint8_t want_fmt) {
    GlContext& g = ctx();
    if (tex.gem_handle == 0u || tex.width != w || tex.height != h || tex.tex_fmt != want_fmt) {
        if (tex.gem_handle != 0u) {
            abi::DrmReq cl{};
            cl.op = static_cast<uint32_t>(abi::DrmOp::kGemClose);
            cl.handle = tex.gem_handle;
            abi::DrmResp clr{};
            drm_call(cl, &clr);
            tex.gem_handle = 0u;
        }
        abi::DrmReq tgc{};
        tgc.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
        tgc.flags = abi::kGemFlagVram, tgc.x = abi::kTexUseSampled;
        if (want_fmt == 1u)      tgc.flags |= abi::kGemFlagFmtRgb565;
        else if (want_fmt == 2u) tgc.flags |= abi::kGemFlagFmtArgb4444;
        else if (want_fmt == 3u) tgc.flags |= abi::kGemFlagFmtArgb1555;
        if ((g.caps & abi::kDrmCapTex16) != 0u &&
            ((g.caps & abi::kDrmCapTexAny) != 0u || ((w & (w - 1u)) == 0u && (h & (h - 1u)) == 0u))) {
            tgc.flags |= abi::kGemFlagMipmap;
        }
        tgc.width = w; tgc.height = h; tgc.bpp = (want_fmt != 0u) ? 16u : 32u;
        abi::DrmResp tr{};
        if (!drm_call(tgc, &tr) || tr.handle == 0u) return set_err(GL_OUT_OF_MEMORY), false;
        tex.gem_handle = tr.handle;
        tex.width = w; tex.height = h;
        tex.tex_fmt = want_fmt;
        tex.has_mips = false;
        tex.gem_mips = (tgc.flags & abi::kGemFlagMipmap) != 0u;
    }
    return true;
}

void glint::tex_gem_write(GlTexture& t, uint32_t level, uint32_t x, uint32_t y, uint32_t w, uint32_t h, GLenum format,
                          GLenum type, const void* pixels) {
    if (level < abi::kMaxTexLevels) upload_tex_subrect(t.gem_handle, level, t.tex_fmt, t.base_fmt, x, y, w, h, format, type, pixels);
}

static void tex_image_pipe2d(uint32_t k, uint32_t face, GLint level, GLint internalformat, GLsizei width,
                             GLsizei height, GLint border, GLenum format, GLenum type, const void* pixels);
static void tex_sub_image_pipe2d(uint32_t k, uint32_t face, GLint level, GLint xoffset, GLint yoffset, GLsizei width,
                                 GLsizei height, GLenum format, GLenum type, const void* pixels);

void glint::tex_image_12(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLint border,
                  GLenum format, GLenum type, const void* pixels) {
    if (!old_3d(ctx())) return tex_image_pipe2d(tex_tgt(target), kCubeFaces, level, internalformat, width, height, border, format, type, pixels);
    const GLenum base = base_internal_format(internalformat);
    if (!texel_image_args(tex_tgt(target), false, level, internalformat, width, height, 1, border, format, type)) return;
    if (border) {
        GLsizei d = 1;
        StripBorder sb(tex_tgt(target), width, height, d);
        return tex_image_12(target, level, internalformat, width, height, 0, format, type, pixels);
    }
    GlContext& g = ctx();
    const uint32_t btex = g.tex_units[g.active_tex_unit].bound[tex_tgt(target)];
    if (!g.ready) return;
    GlTexture* texp = ensure_tex(g, btex);
    if (!texp) return;
    if (!width || !height) return glsl_tex_undefine(*texp, static_cast<uint32_t>(level));
    if (comp_fmt(internalformat) != abi::PipeFmt::kNone)
        return comp_tex_image(*texp, kTgt2D, kCubeFaces, static_cast<uint32_t>(level), static_cast<GLenum>(internalformat),
                              static_cast<uint32_t>(width), static_cast<uint32_t>(height), 1u, format, type, pixels);
    flush_tris();
    tex_resolve(*texp);
    if (level == 0) texp->base_fmt = base, texp->ifmt = static_cast<GLenum>(internalformat);
    flush_cs();

    GlTexture& tex = *texp;
    const uint32_t w = static_cast<uint32_t>(width), h = static_cast<uint32_t>(height);
    if (level > 0) {
        glsl_tex_image(tex, static_cast<uint32_t>(level), 0u, 0u, w, h, w, format, type, pixels, true);
        if (tex.gem_handle != 0u && pixels && static_cast<uint32_t>(level) < abi::kMaxTexLevels) {
            upload_tex_subrect(tex.gem_handle, static_cast<uint32_t>(level), tex.tex_fmt, tex.base_fmt, 0u, 0u, w, h, format, type, pixels);
            tex.has_mips = true;
            g.state_dirty = true;
        }
        tex_changed(tex);
        return;
    }

    // Choose 16-bit hardware texture format when supported (2x less PCI/VRAM bandwidth).
    uint8_t want_fmt = 0u;
    if ((g.caps & abi::kDrmCapTex16) != 0u && w >= 8u && h >= 8u &&
        (w & (w - 1u)) == 0u && (h & (h - 1u)) == 0u) {
        if (type == GL_UNSIGNED_SHORT_5_6_5 || format == GL_RGB || format == GL_BGR ||
            format == GL_LUMINANCE || internalformat == GL_RGB || internalformat == 3) {
            want_fmt = 1u; // RGB565
        } else if (type == GL_UNSIGNED_SHORT_4_4_4_4) {
            want_fmt = 2u; // ARGB4444
        } else if (type == GL_UNSIGNED_SHORT_5_5_5_1) {
            want_fmt = 3u; // ARGB1555
        }
    }

    if (!tex_gem_alloc(tex, w, h, want_fmt)) return;
    glsl_tex_image(tex, 0u, 0u, 0u, w, h, w, format, type, pixels, true);
    if (pixels) {
        upload_tex_subrect(tex.gem_handle, 0u, tex.tex_fmt, tex.base_fmt, 0u, 0u, w, h, format, type, pixels);
        tex.pipe_stale &= static_cast<uint8_t>(~kPipeStaleBase), tex.gem_stale = false;
    }
    if (pixels && tex.auto_mips) tex_gen_mips(tex);
    tex_changed(tex);
}

// The bound 1D or 2D texture when level is defined and holds the rectangle (GL 2.1 section 3.8.2)
static GlTexture* sub_rect_tex(GLenum target, GLint level, GLint xoffset, GLint yoffset, GLsizei width, GLsizei height) {
    if (level < 0 || level >= static_cast<GLint>(abi::kMaxTexLevels)) return set_err(GL_INVALID_VALUE), nullptr;
    GlContext& g = ctx();
    GlTexture* t = find_tex(g, g.tex_units[g.active_tex_unit].bound[tex_tgt(target)]);
    const uint32_t l = static_cast<uint32_t>(level);
    if (!t || !t->width || !(g.glsl && t->pipe_handle ? tex_levels(*t, 0) >> l & 1u : t->gem_handle) ||
        (t->immutable && l >= t->storage_levels))
        return set_err(GL_INVALID_OPERATION), nullptr;
    const int64_t lw = t->width >> l ? t->width >> l : 1u, lh = t->height >> l ? t->height >> l : 1u;
    if (xoffset < 0 || yoffset < 0 || width < 0 || height < 0 || int64_t{xoffset} + width > lw || int64_t{yoffset} + height > lh)
        return set_err(GL_INVALID_VALUE), nullptr;
    return t;
}

static void tex_sub_image_12(GLenum target, GLint level, GLint xoffset, GLint yoffset, GLsizei width, GLsizei height,
                      GLenum format, GLenum type, const void* pixels) {
    if (!old_3d(ctx())) return tex_sub_image_pipe2d(tex_tgt(target), kCubeFaces, level, xoffset, yoffset, width, height, format, type, pixels);
    // Argument errors of GL 2.1 section 3.8.2: the level must be defined and hold the rectangle
    if (const GLenum e = px_error(format, type)) return set_err(e);
    GlContext& g = ctx();
    GlTexture* texp = sub_rect_tex(target, level, xoffset, yoffset, width, height);
    if (!texp || !sub_format_ok(*texp, format, type)) return;
    GlTexture& tex = *texp;
    if (!g.ready || !pixels || width == 0 || height == 0 || tex.gem_handle == 0u) return;
    if (comp_find(tex, static_cast<uint32_t>(level), kCubeFaces))
        return comp_tex_sub_image(tex, kTgt2D, kCubeFaces, static_cast<uint32_t>(level), xoffset, yoffset, 0, width, height, 1,
                                  format, type, pixels);
    flush_tris();
    tex_resolve(tex);
    flush_cs();
    glsl_tex_image(tex, static_cast<uint32_t>(level), static_cast<uint32_t>(xoffset), static_cast<uint32_t>(yoffset),
                   static_cast<uint32_t>(width), static_cast<uint32_t>(height), static_cast<uint32_t>(width), format,
                   type, pixels, false);
    if (level <= 4)
        upload_tex_subrect(tex.gem_handle, static_cast<uint32_t>(level), tex.tex_fmt, tex.base_fmt,
                           static_cast<uint32_t>(xoffset), static_cast<uint32_t>(yoffset),
                           static_cast<uint32_t>(width), static_cast<uint32_t>(height), format, type, pixels);
    if (level == 0 && tex.auto_mips) tex_gen_mips(tex);
    tex_changed(tex);
}

// Target index of the 3D image entry points, kTgtCount for other enums
static uint32_t slice_tgt(GLenum target) {
    const uint32_t k = tex_tgt(target);
    return k == kTgt3D || k == kTgt2DArray || (k == kTgtCubeArray && cube_array_ok()) ? k : kTgtCount;
}
static GlTexture* slice_bound(uint32_t k) {
    GlContext& g = ctx();
    GlTexture* t = ensure_tex(g, g.tex_units[g.active_tex_unit].bound[k]);
    if (!t) set_err(GL_OUT_OF_MEMORY);
    return t;
}
static void tex_image_slices(uint32_t k, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLsizei depth,
                             GLenum format, GLenum type, const void* pixels);
static void tex_sub_image_slices(uint32_t k, GLint level, GLint x, GLint y, GLint z, GLsizei w, GLsizei h, GLsizei d,
                                 GLenum format, GLenum type, const void* pixels);
static void copy_to_pipe(GlTexture& t, uint32_t l, uint32_t layer, GLint xoffset, GLint yoffset, GLint x, GLint y,
                         GLsizei width, GLsizei height);
static void copy_sub_1d_array(GLint level, GLint xoffset, GLint layer, GLint x, GLint y, GLsizei width, GLsizei height);

// Cube map faces and rectangle textures live in the programmable pipeline's typed copy only; cube faces are
// specified on their own (face kCubeFaces for the rectangle).
static GlTexture* pipe2d_bound(uint32_t k) {
    GlContext& g = ctx();
    GlTexture* t = ensure_tex(g, g.tex_units[g.active_tex_unit].bound[k]);
    if (!t) set_err(GL_OUT_OF_MEMORY);
    return t;
}

static void tex_image_pipe2d(uint32_t k, uint32_t face, GLint level, GLint internalformat, GLsizei width,
                             GLsizei height, GLint border, GLenum format, GLenum type, const void* pixels) {
    if (!texel_image_args(k, false, level, internalformat, width, height, 1, border, format, type)) return;
    if (border) {
        GLsizei d = 1;
        StripBorder sb(k, width, height, d);
        return tex_image_pipe2d(k, face, level, internalformat, width, height, 0, format, type, pixels);
    }
    GlTexture* tp = pipe2d_bound(k);
    if (!tp || !ctx().ready) return;
    GlTexture& t = *tp;
    const uint32_t l = static_cast<uint32_t>(level);
    const uint32_t w = static_cast<uint32_t>(width), h = static_cast<uint32_t>(height);
    if (w && h && comp_fmt(internalformat) != abi::PipeFmt::kNone)
        return comp_tex_image(t, k, face, l, static_cast<GLenum>(internalformat), w, h, 1u, format, type, pixels);
    flush_tris();
    tex_resolve(t);
    if (l == 0) t.base_fmt = base_internal_format(internalformat), t.ifmt = internalformat;
    if (face < kCubeFaces) {
        if (l == 0) t.face_ifmt[face] = internalformat;
        t.face_defined[face] &= ~(1u << l);
    } else {
        t.pipe_defined &= ~(1u << l);
    }
    if (w && h) glsl_tex_image(t, l, 0u, 0u, w, h, w, format, type, pixels, true, true, face < kCubeFaces ? face : 0u, 1u);
    else glsl_tex_undefine(t, l, face);
    if (face < kCubeFaces) cube_update(t);
    if (l == 0 && pixels && t.auto_mips && k != kTgtRect) tex_gen_mips(t);
    ctx().state_dirty = true;
    tex_changed(t);
}

// Bounds of a sub-image of (face, level) as glTexSubImage3D checks them; the texture on success.
static GlTexture* pipe2d_sub_args(uint32_t k, uint32_t face, GLint level, GLint xoffset, GLint yoffset, GLsizei width,
                                  GLsizei height) {
    GlTexture* tp = pipe2d_bound(k);
    if (!tp) return nullptr;
    TexPlace p;
    if (level < 0 || !tex_place(*tp, static_cast<uint32_t>(level), face, p))
        return set_err(level < 0 || level >= static_cast<GLint>(abi::kMaxTexLevels) || (k == kTgtRect && level) ? GL_INVALID_VALUE : GL_INVALID_OPERATION), nullptr;
    if (xoffset < 0 || yoffset < 0 || width < 0 || height < 0 || int64_t{xoffset} + width > p.w ||
        int64_t{yoffset} + height > p.h)
        return set_err(GL_INVALID_VALUE), nullptr;
    return tp;
}

static void tex_sub_image_pipe2d(uint32_t k, uint32_t face, GLint level, GLint xoffset, GLint yoffset, GLsizei width,
                                 GLsizei height, GLenum format, GLenum type, const void* pixels) {
    if (const GLenum e = px_error(format, type)) return set_err(e);
    GlTexture* tp = pipe2d_sub_args(k, face, level, xoffset, yoffset, width, height);
    if (!tp || !sub_format_ok(*tp, format, type) || !pixels || !width || !height) return;
    if (comp_find(*tp, static_cast<uint32_t>(level), face))
        return comp_tex_sub_image(*tp, k, face, static_cast<uint32_t>(level), xoffset, yoffset, 0, width, height, 1, format,
                                  type, pixels);
    flush_tris();
    tex_resolve(*tp);
    glsl_tex_image(*tp, static_cast<uint32_t>(level), static_cast<uint32_t>(xoffset), static_cast<uint32_t>(yoffset),
                   static_cast<uint32_t>(width), static_cast<uint32_t>(height), static_cast<uint32_t>(width), format,
                   type, pixels, false, true, face < kCubeFaces ? face : 0u, 1u);
    if (level == 0 && tp->auto_mips && k != kTgtRect) tex_gen_mips(*tp);
    tex_changed(*tp);
}

void glTexImage2D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLint border,
                  GLenum format, GLenum type, const void* pixels) {
    state_changed(kSgTexObj);
    const bool proxy =
        target == GL_PROXY_TEXTURE_2D || target == GL_PROXY_TEXTURE_CUBE_MAP || target == GL_PROXY_TEXTURE_RECTANGLE ||
        target == GL_PROXY_TEXTURE_1D_ARRAY;
    UnpackSource us(format, type, width, height, 0, pixels, !proxy);
    if (!us.ok) return;
    if (!proxy && gl_compile_image(pixels, width, height, 0, format, type, [=](const void* d_) {
            glTexImage2D(target, level, internalformat, width, height, border, format, type, static_cast<const void*>(d_));
        }))
        return;
    if (begin_reject()) return;
    // Colour index data converts through the I_TO_* maps (GL 2.1 section 3.8.1)
    if (format == GL_COLOR_INDEX)
        return index_tex_image(width, height, 0, type, pixels, [&](const void* rgba) {
            glTexImage2D(target, level, internalformat, width, height, border, GL_RGBA, GL_FLOAT, rgba); });
    if (proxy)
        return (void)texel_image_args(proxy_tgt(target), true, level, internalformat, width, height, 1, border, format,
                                    type);
    if (target == GL_TEXTURE_1D_ARRAY) {
        if (!texel_image_args(kTgt1DArray, false, level, internalformat, width, height, 1, border, format, type)) return;
        GLsizei d = 1;
        if (!border) return tex_image_slices(kTgt1DArray, level, internalformat, width, 1, height, format, type, pixels);
        StripBorder sb(kTgt1DArray, width, height, d);
        return tex_image_slices(kTgt1DArray, level, internalformat, width, 1, height, format, type, pixels);
    }
    uint32_t k, face;
    const bool pipe2d = pipe2d_target(target, k, face);
    if (!pipe2d && target != GL_TEXTURE_2D) return set_err(GL_INVALID_ENUM);
    if (pipe2d) return tex_image_pipe2d(k, face, level, internalformat, width, height, border, format, type, pixels);
    tex_image_12(target, level, internalformat, width, height, border, format, type, pixels);
}

void glTexImage1D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLint border, GLenum format,
                  GLenum type, const GLvoid* pixels) {
    state_changed(kSgTexObj);
    UnpackSource us(format, type, width, 1, 0, pixels, target != GL_PROXY_TEXTURE_1D);
    if (!us.ok) return;
    if (target != GL_PROXY_TEXTURE_1D && gl_compile_image(pixels, width, 1, 0, format, type, [=](const void* d_) { glTexImage1D(target, level, internalformat, width, border, format, type, static_cast<const GLvoid*>(d_)); })) return;
    if (begin_reject()) return;
    // Colour index data converts through the I_TO_* maps (GL 2.1 section 3.8.1)
    if (format == GL_COLOR_INDEX)
        return index_tex_image(width, 1, 0, type, pixels, [&](const void* rgba) {
            glTexImage1D(target, level, internalformat, width, border, GL_RGBA, GL_FLOAT, rgba); });
    if (target == GL_PROXY_TEXTURE_1D)
        return (void)texel_image_args(kTgt1D, true, level, internalformat, width, 1, 1, border, format, type);
    if (target != GL_TEXTURE_1D) return set_err(GL_INVALID_ENUM);
    tex_image_12(target, level, internalformat, width, 1, border, format, type, pixels);
}

void glTexSubImage2D(GLenum target, GLint level, GLint xoffset, GLint yoffset, GLsizei width, GLsizei height,
                     GLenum format, GLenum type, const void* pixels) {
    state_changed(kSgTexObj);
    UnpackSource us(format, type, width, height, 0, pixels);
    if (!us.ok) return;
    if (gl_compile_image(pixels, width, height, 0, format, type, [=](const void* d_) { glTexSubImage2D(target, level, xoffset, yoffset, width, height, format, type, static_cast<const void*>(d_)); })) return;
    // Colour index data converts through the I_TO_* maps (GL 2.1 section 3.8.1)
    if (format == GL_COLOR_INDEX)
        return index_tex_image(width, height, 0, type, pixels, [&](const void* rgba) {
            glTexSubImage2D(target, level, xoffset, yoffset, width, height, GL_RGBA, GL_FLOAT, rgba); });
    if (target == GL_TEXTURE_1D_ARRAY)
        return tex_sub_image_slices(kTgt1DArray, level, xoffset, 0, yoffset, width, 1, height, format, type, pixels);
    uint32_t k, face;
    const bool pipe2d = pipe2d_target(target, k, face);
    if (!pipe2d && target != GL_TEXTURE_2D) return set_err(GL_INVALID_ENUM);
    if (pipe2d) return tex_sub_image_pipe2d(k, face, level, xoffset, yoffset, width, height, format, type, pixels);
    tex_sub_image_12(target, level, xoffset, yoffset, width, height, format, type, pixels);
}

void glTexSubImage1D(GLenum target, GLint level, GLint xoffset, GLsizei width, GLenum format, GLenum type,
                     const GLvoid* pixels) {
    state_changed(kSgTexObj);
    UnpackSource us(format, type, width, 1, 0, pixels);
    if (!us.ok) return;
    if (gl_compile_image(pixels, width, 1, 0, format, type, [=](const void* d_) { glTexSubImage1D(target, level, xoffset, width, format, type, static_cast<const GLvoid*>(d_)); })) return;
    // Colour index data converts through the I_TO_* maps (GL 2.1 section 3.8.1)
    if (format == GL_COLOR_INDEX)
        return index_tex_image(width, 1, 0, type, pixels, [&](const void* rgba) {
            glTexSubImage1D(target, level, xoffset, width, GL_RGBA, GL_FLOAT, rgba); });
    if (target != GL_TEXTURE_1D) return set_err(GL_INVALID_ENUM);
    tex_sub_image_12(target, level, xoffset, 0, width, 1, format, type, pixels);
}

// 3D and array textures live in the programmable pipeline's typed copy only, array layers as slices
static void tex_image_slices(uint32_t k, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLsizei depth,
                             GLenum format, GLenum type, const void* pixels) {
    GlTexture* tp = slice_bound(k);
    if (!tp || !ctx().ready || !width || !height || !depth) return;
    GlTexture& t = *tp;
    flush_tris();
    tex_resolve(t);
    const uint32_t w = static_cast<uint32_t>(width), h = static_cast<uint32_t>(height), d = static_cast<uint32_t>(depth);
    if (comp_fmt(internalformat) != abi::PipeFmt::kNone)
        return comp_tex_image(t, k, kCubeFaces, static_cast<uint32_t>(level), static_cast<GLenum>(internalformat), w, h, d, format, type, pixels);
    if (level == 0) t.base_fmt = base_internal_format(internalformat), t.ifmt = static_cast<GLenum>(internalformat), t.width = w, t.height = h, t.depth = d;
    glsl_tex_image(t, static_cast<uint32_t>(level), 0u, 0u, w, h, w, format, type, pixels, true, true, 0u, d);
    if (level == 0 && pixels && t.auto_mips) tex_gen_mips(t);
    ctx().state_dirty = true;
    tex_changed(t);
}

// The bound texture when the box lies within its defined level (GL 2.1 section 3.8.2)
static GlTexture* slice_sub_args(uint32_t k, GLint level, GLint x, GLint y, GLint z, GLsizei w, GLsizei h, GLsizei d) {
    GlTexture* t = slice_bound(k);
    if (!t) return nullptr;
    TexPlace p;
    if (level < 0) return set_err(GL_INVALID_VALUE), nullptr;
    if (!tex_place(*t, static_cast<uint32_t>(level), kCubeFaces, p)) return set_err(GL_INVALID_OPERATION), nullptr;
    if (x < 0 || y < 0 || z < 0 || w < 0 || h < 0 || d < 0 || int64_t{x} + w > p.w || int64_t{y} + h > p.h || int64_t{z} + d > p.d)
        return set_err(GL_INVALID_VALUE), nullptr;
    return t;
}

static void tex_sub_image_slices(uint32_t k, GLint level, GLint x, GLint y, GLint z, GLsizei w, GLsizei h, GLsizei d,
                                 GLenum format, GLenum type, const void* pixels) {
    if (const GLenum e = px_error(format, type)) return set_err(e);
    GlTexture* t = slice_sub_args(k, level, x, y, z, w, h, d);
    if (!t || !sub_format_ok(*t, format, type) || !pixels || !w || !h || !d) return;
    if (comp_find(*t, static_cast<uint32_t>(level), kCubeFaces))
        return comp_tex_sub_image(*t, k, kCubeFaces, static_cast<uint32_t>(level), x, y, z, w, h, d, format, type, pixels);
    flush_tris();
    tex_resolve(*t);
    glsl_tex_image(*t, static_cast<uint32_t>(level), static_cast<uint32_t>(x), static_cast<uint32_t>(y), static_cast<uint32_t>(w),
                   static_cast<uint32_t>(h), static_cast<uint32_t>(w), format, type, pixels, false, true,
                   static_cast<uint32_t>(z), static_cast<uint32_t>(d));
    if (level == 0 && t->auto_mips) tex_gen_mips(*t);
    tex_changed(*t);
}

// Rows of the read framebuffer into the layers of a 1D array level
static void copy_sub_1d_array(GLint level, GLint xoffset, GLint layer, GLint x, GLint y, GLsizei width, GLsizei height) {
    GlTexture* t = slice_sub_args(kTgt1DArray, level, xoffset, 0, layer, width, 1, height);
    for (GLsizei i = 0; t && i < height; ++i)
        copy_to_pipe(*t, static_cast<uint32_t>(level), static_cast<uint32_t>(layer + i), xoffset, 0, x, y + i, width, 1);
    if (t && level == 0 && t->auto_mips) tex_gen_mips(*t);
}

void glTexImage3D(GLenum target, GLint level, GLint internalformat, GLsizei width, GLsizei height, GLsizei depth,
                  GLint border, GLenum format, GLenum type, const GLvoid* pixels) {
    state_changed(kSgTexObj);
    const bool proxy = target == GL_PROXY_TEXTURE_3D || target == GL_PROXY_TEXTURE_2D_ARRAY ||
                       (target == GL_PROXY_TEXTURE_CUBE_MAP_ARRAY && cube_array_ok());
    UnpackSource us(format, type, width, height, depth > 0 ? depth : -1, pixels, !proxy);
    if (!us.ok) return;
    if (!proxy && gl_compile_image(pixels, width, height, depth > 0 ? depth : -1, format, type, [=](const void* d_) { glTexImage3D(target, level, internalformat, width, height, depth, border, format, type, static_cast<const GLvoid*>(d_)); })) return;
    if (begin_reject()) return;
    // Colour index data converts through the I_TO_* maps (GL 2.1 section 3.8.1)
    if (format == GL_COLOR_INDEX)
        return index_tex_image(width, height, depth, type, pixels, [&](const void* rgba) {
            glTexImage3D(target, level, internalformat, width, height, depth, border, GL_RGBA, GL_FLOAT, rgba); });
    const uint32_t k = proxy ? proxy_tgt(target) : slice_tgt(target);
    if (k == kTgtCount) return set_err(GL_INVALID_ENUM);
    if (!texel_image_args(k, proxy, level, internalformat, width, height, depth, border, format, type)) return;
    if (border) {
        StripBorder sb(k, width, height, depth);
        return tex_image_slices(k, level, internalformat, width, height, depth, format, type, pixels);
    }
    tex_image_slices(k, level, internalformat, width, height, depth, format, type, pixels);
}

void glTexSubImage3D(GLenum target, GLint level, GLint xoffset, GLint yoffset, GLint zoffset, GLsizei width,
                     GLsizei height, GLsizei depth, GLenum format, GLenum type, const GLvoid* pixels) {
    state_changed(kSgTexObj);
    UnpackSource us(format, type, width, height, depth > 0 ? depth : -1, pixels);
    if (!us.ok) return;
    if (gl_compile_image(pixels, width, height, depth > 0 ? depth : -1, format, type, [=](const void* d_) { glTexSubImage3D(target, level, xoffset, yoffset, zoffset, width, height, depth, format, type, static_cast<const GLvoid*>(d_)); })) return;
    // Colour index data converts through the I_TO_* maps (GL 2.1 section 3.8.1)
    if (format == GL_COLOR_INDEX)
        return index_tex_image(width, height, depth, type, pixels, [&](const void* rgba) {
            glTexSubImage3D(target, level, xoffset, yoffset, zoffset, width, height, depth, GL_RGBA, GL_FLOAT, rgba); });
    const uint32_t k = slice_tgt(target);
    if (k == kTgtCount) return set_err(GL_INVALID_ENUM);
    tex_sub_image_slices(k, level, xoffset, yoffset, zoffset, width, height, depth, format, type, pixels);
}

// Read framebuffer rectangle into (level, layer) of the typed copy: a 3D slice or a cube map face, on the GPU like
// the 2D level-0 copy
static void copy_to_pipe(GlTexture& t, uint32_t l, uint32_t layer, GLint xoffset, GLint yoffset, GLint x, GLint y,
                         GLsizei width, GLsizei height) {
    state_changed(kSgTexObj);
    if (!fb_read_pixels_ok() || !width || !height) return;
    GlContext& g = ctx();
    const bool cube = t.target == GL_TEXTURE_CUBE_MAP;
    TexPlace at;
    if (!tex_place(t, l, cube ? layer : kCubeFaces, at)) return;
    const abi::PipeFmt fmt = at.fmt;
    if (!depth_base(t.base_fmt) && !fmt_renderable(fmt)) {
        gpu::Vec<float> px;
        if (!px.resize(size_t(width) * size_t(height) * 4u)) return set_err(GL_OUT_OF_MEMORY);
        raw_read(x, y, width, height, GL_RGBA, GL_FLOAT, px.data());
        glsl_tex_image(t, l, static_cast<uint32_t>(xoffset), static_cast<uint32_t>(yoffset), static_cast<uint32_t>(width),
                       static_cast<uint32_t>(height), static_cast<uint32_t>(width), GL_RGBA, GL_FLOAT, px.data(), false, false, layer, 1u);
        return tex_changed(t);
    }
    // Depth images copy the depth buffer, packed depth/stencil images the stencil too
    const bool depth = depth_base(t.base_fmt);
    if (!depth && !read_class_ok(fmt)) return;
    const bool index = t.base_fmt == GL_STENCIL_INDEX, has = index ? read_has_stencil(g) : read_has_depth(g);
    const GlImagePlace src = !depth ? fb_color_place(g) : !has ? GlImagePlace{} : index ? fb_stencil_place(g) : fb_zs_place(g);
    if (!src.handle) return set_err(GL_INVALID_OPERATION);
    // Whole texels of one depth format copy fastest; the part that a texture lacks has no meaning
    const bool same = (index ? read_stencil_fmt(g) : read_zs_fmt(g)) == fmt, stencil = index || (t.base_fmt == GL_DEPTH_STENCIL ? read_has_stencil(g) : same);
    const bool two = t.base_fmt == GL_DEPTH_STENCIL && stencil && g.read_fbo && g.rfb.zs_apart;
    const uint32_t mask = !depth ? abi::kPipeBlitColor : (!index || same ? abi::kPipeBlitDepth : 0u) | (stencil && !two ? abi::kPipeBlitStencil : 0u);
    flush_tris();
    const int32_t fb_h = static_cast<int32_t>(fb_read_height(g));
    const int32_t d[4] = {xoffset, yoffset, xoffset + width, yoffset + height};
    const bool up = read_up(g);
    const int32_t s[4] = {x, up ? y : fb_h - y, x + width, up ? y + height : fb_h - (y + height)};
    const uint32_t clip[4] = {0u, 0u, at.w, at.h};
    // Colour copies keep the stored values
    const abi::PipeFmt df = depth ? abi::PipeFmt::kNone : raw_view(at.view, fmt);
    const abi::PipeFmt sf = depth || !g.read_fbo ? abi::PipeFmt::kNone : raw_view(src.view, g.rfb.color_fmt);
    glsl_blit(at.handle, at.level, src.handle, src.level, d, s, clip, mask, false, cube && at.stored ? 0u : at.first + layer, src.layer, df, sf);
    if (const GlImagePlace sten = fb_stencil_place(g); two)
        glsl_blit(at.handle, at.level, sten.handle, sten.level, d, s, clip, abi::kPipeBlitStencil, false, cube && at.stored ? 0u : at.first + layer, sten.layer);
    g.state_dirty = true;
    tex_changed(t);
}

// Depth images of 1D and 2D textures: levels of the pipe chain on the GPU, images kept apart through a depth read
static void copy_depth_12(GlTexture& t, uint32_t l, GLint xoffset, GLint yoffset, GLint x, GLint y, GLsizei width,
                          GLsizei height) {
    state_changed(kSgTexObj);
    GlContext& g = ctx();
    if (!g.glsl) return;
    const bool index = t.base_fmt == GL_STENCIL_INDEX;
    if (!(index ? read_has_stencil(g) : read_has_depth(g))) return set_err(GL_INVALID_OPERATION);
    const int64_t lw = t.width >> l ? t.width >> l : 1u, lh = t.height >> l ? t.height >> l : 1u;
    if (int64_t{xoffset} + width > lw || int64_t{yoffset} + height > lh) return set_err(GL_INVALID_VALUE);
    if (t.pipe_handle && l < t.pipe_levels && (t.pipe_defined >> l & 1u)) {
        copy_to_pipe(t, l, 0u, xoffset, yoffset, x, y, width, height);
        if (l == 0 && t.auto_mips) tex_gen_mips(t);
        return;
    }
    const bool ds = t.base_fmt == GL_DEPTH_STENCIL && read_has_stencil(g);
    const GLenum format = ds ? GL_DEPTH_STENCIL : index ? GL_STENCIL_INDEX : GL_DEPTH_COMPONENT;
    const bool f32 = read_zs_fmt(g) == abi::PipeFmt::kZ32FloatS8X24Uint;
    const GLenum type = index ? GL_UNSIGNED_BYTE : !ds ? GL_FLOAT : f32 ? GL_FLOAT_32_UNSIGNED_INT_24_8_REV : GL_UNSIGNED_INT_24_8;
    gpu::Vec<uint8_t> buf;
    if (!buf.resize(size_t(width) * size_t(height) * px_bytes(format, type))) return set_err(GL_OUT_OF_MEMORY);
    const uint32_t pa = g.pack_align, pr = g.pack_row_len, px = g.pack_skip_px, py = g.pack_skip_rows;
    g.pack_align = 1u, g.pack_row_len = 0u, g.pack_skip_px = 0u, g.pack_skip_rows = 0u;
    read_pixels(x, y, width, height, format, type, buf.data());
    g.pack_align = pa, g.pack_row_len = pr, g.pack_skip_px = px, g.pack_skip_rows = py;
    glsl_tex_image(t, l, static_cast<uint32_t>(xoffset), static_cast<uint32_t>(yoffset), static_cast<uint32_t>(width),
                   static_cast<uint32_t>(height), static_cast<uint32_t>(width), format, type, buf.data(), false, false);
    tex_changed(t);
}

// Read framebuffer rectangle into slice zoffset of a 3D level
void glCopyTexSubImage3D(GLenum target, GLint level, GLint xoffset, GLint yoffset, GLint zoffset, GLint x, GLint y,
                         GLsizei width, GLsizei height) {
    state_changed(kSgTexObj);
    if (gl_compile([=] { glCopyTexSubImage3D(target, level, xoffset, yoffset, zoffset, x, y, width, height); })) return;
    const uint32_t k = slice_tgt(target);
    if (k == kTgtCount) return set_err(GL_INVALID_ENUM);
    GlTexture* t = slice_sub_args(k, level, xoffset, yoffset, zoffset, width, height, 1);
    if (!t) return;
    if (comp_find(*t, static_cast<uint32_t>(level), kCubeFaces))
        return comp_copy_sub_image(*t, k, kCubeFaces, static_cast<uint32_t>(level), xoffset, yoffset, zoffset, x, y, width, height);
    copy_to_pipe(*t, static_cast<uint32_t>(level), static_cast<uint32_t>(zoffset), xoffset, yoffset, x, y, width, height);
    if (level == 0 && t->auto_mips) tex_gen_mips(*t);
}

void glBegin(GLenum mode) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kBegin, mode, {}})) return;
    GlContext& g = ctx();
    if (!draw_mode_valid(mode)) return set_err(GL_INVALID_ENUM);
    if (g.in_begin) return set_err(GL_INVALID_OPERATION);
    // An enabled program that failed to load rejects rendering (ARB_vertex_program section 2.14.1.9)
    if (draw_invalid()) return set_err(GL_INVALID_OPERATION);
    if (!xfb_mode_ok(mode)) return;
    fb_draw_ok();
    g.in_begin = true;
    g.begin_mode = mode;
    g.mat_begin[0] = g.mat, g.mat_begin[1] = g.mat_back;
    g.imm_cnt = 0u;
    g.strip_idx = 0u;
    if (fb_mode()) fb_begin();
    else if (glsl_active() || ff_pipe_active()) glsl_imm_begin(mode);
}

void glEnd() {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kEnd, 0u, {}})) return;
    GlContext& g = ctx();
    if (!g.in_begin) return set_err(GL_INVALID_OPERATION);
    if (fb_mode()) { if (!g.cond_discard) fb_end(g.begin_mode); }
    else if (glsl_active() || ff_pipe_active()) glsl_imm_end();
    else if (g.in_begin && g.begin_mode == GL_LINE_LOOP && g.imm_cnt >= 2u) {
        submit_model_line(g.imm_verts[0], g.first_vert);
    }
    g.in_begin = false;
    // Materials changed within the primitive apply from now on (built-ins read mat_begin until here)
    if (__builtin_memcmp(&g.mat, &g.mat_begin[0], sizeof(g.mat)) || __builtin_memcmp(&g.mat_back, &g.mat_begin[1], sizeof(g.mat)))
        state_changed(kSgBuiltin);
    g.imm_cnt = 0u;
    g.strip_idx = 0u;
}

void glColor3f(GLfloat r, GLfloat g_c, GLfloat b) { glColor4f(r, g_c, b, 1.0f); }

void glColor4f(GLfloat r, GLfloat g_c, GLfloat b, GLfloat a) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kColor4f, 0u, {r, g_c, b, a}})) return;
    GlContext& g = ctx();
    g.cur_r = r; g.cur_g = g_c; g.cur_b = b; g.cur_a = a;
    color_material_apply();
}

void glColor3ub(GLubyte r, GLubyte g_c, GLubyte b) {
    glColor4f(static_cast<float>(r) / 255.0f, static_cast<float>(g_c) / 255.0f, static_cast<float>(b) / 255.0f, 1.0f);
}

void glColor4ub(GLubyte r, GLubyte g_c, GLubyte b, GLubyte a) {
    glColor4f(static_cast<float>(r) / 255.0f, static_cast<float>(g_c) / 255.0f,
              static_cast<float>(b) / 255.0f, static_cast<float>(a) / 255.0f);
}

void glColor4ubv(const GLubyte* v) { if (v) glColor4ub(v[0], v[1], v[2], v[3]); }

void glColor3fv(const GLfloat* v) { if (v) glColor3f(v[0], v[1], v[2]); }
void glColor4fv(const GLfloat* v) { if (v) glColor4f(v[0], v[1], v[2], v[3]); }

void glTexCoord2f(GLfloat u, GLfloat v) {
    glMultiTexCoord2f(GL_TEXTURE0, u, v);
}

void glTexCoord2fv(const GLfloat* v) { if (v) glTexCoord2f(v[0], v[1]); }
void glVertex2f(GLfloat x, GLfloat y) { glVertex3f(x, y, 0.0f); }
void glVertex2i(GLint x, GLint y) { glVertex3f(static_cast<float>(x), static_cast<float>(y), 0.0f); }
void glVertex3fv(const GLfloat* v) { if (v) glVertex3f(v[0], v[1], v[2]); }

void glRectf(GLfloat x1, GLfloat y1, GLfloat x2, GLfloat y2) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kRect, 0u, {x1, y1, x2, y2}})) return;
    GlContext& g = ctx();
    if (g.in_begin) return set_err(GL_INVALID_OPERATION);
    // One command: its Begin/Vertex/End are not compiled separately
    const uint32_t rec = g.rec_list_id;
    g.rec_list_id = 0u;
    glBegin(GL_QUADS);
    glVertex2f(x1, y1); glVertex2f(x2, y1); glVertex2f(x2, y2); glVertex2f(x1, y2);
    glEnd();
    g.rec_list_id = rec;
}

void glVertex3f(GLfloat x, GLfloat y, GLfloat z) { glVertex4f(x, y, z, 1.0f); }

void glVertex4f(GLfloat x, GLfloat y, GLfloat z, GLfloat w) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kVertex4f, 0u, {x, y, z, w}})) return;
    GlContext& g = ctx();
    if (!g.in_begin) return;
    if (fb_mode()) return fb_vertex(x, y, z, w);
    if (glsl_active() || ff_pipe_active()) return glsl_imm_vertex(x, y, z, w);
    // Legacy lighting takes Cartesian positions. Keep homogeneous coordinates
    // for transformation, clipping and perspective-correct interpolation.
    const float iw = w != 0.0f ? 1.0f / w : 1.0f;
    GlImmVert v = shade_vertex(x * iw, y * iw, z * iw, g.cur_r, g.cur_g, g.cur_b, g.cur_a,
                               g.cur_nx, g.cur_ny, g.cur_nz,
                               tc_s(g.tex_units[0]), tc_t(g.tex_units[0]),
                               tc_s(g.tex_units[1]), tc_t(g.tex_units[1]));
    v.x = x, v.y = y, v.z = z, v.w = w;
    switch (g.begin_mode) {
    case GL_POINTS:
        submit_model_point(v);
        break;
    case GL_LINES:
        g.imm_verts[g.imm_cnt++] = v;
        if (g.imm_cnt == 2u) {
            submit_model_line(g.imm_verts[0], g.imm_verts[1]);
            g.imm_cnt = 0u;
        }
        break;
    case GL_LINE_STRIP:
    case GL_LINE_LOOP:
        if (g.imm_cnt == 0u) {
            g.first_vert = v;
            g.imm_verts[0] = v;
            g.imm_cnt = 1u;
        } else {
            submit_model_line(g.imm_verts[0], v);
            g.imm_verts[0] = v;
            g.imm_cnt = 2u;
        }
        break;
    case GL_TRIANGLES:
        g.imm_xv[g.imm_cnt++] = xform_vert(get_mvp(), v);
        if (g.imm_cnt == 3u) {
            submit_xform_tri(g.imm_xv[0], g.imm_xv[1], g.imm_xv[2]);
            g.imm_cnt = 0u;
        }
        break;
    case GL_TRIANGLE_STRIP: {
        const XformVert xv = xform_vert(get_mvp(), v);
        if (g.imm_cnt < 2u) {
            g.imm_xv[g.imm_cnt++] = xv;
        } else {
            if ((g.strip_idx & 1u) == 0u) submit_xform_tri(g.imm_xv[0], g.imm_xv[1], xv);
            else                          submit_xform_tri(g.imm_xv[1], g.imm_xv[0], xv);
            g.imm_xv[0] = g.imm_xv[1];
            g.imm_xv[1] = xv;
            ++g.strip_idx;
        }
        break;
    }
    case GL_TRIANGLE_FAN:
    case GL_POLYGON: {
        const XformVert xv = xform_vert(get_mvp(), v);
        if (g.imm_cnt == 0u) {
            g.first_xv = xv;
            g.imm_cnt = 1u;
        } else if (g.imm_cnt == 1u) {
            g.imm_xv[0] = xv;
            g.imm_cnt = 2u;
        } else {
            submit_xform_tri(g.first_xv, g.imm_xv[0], xv);
            g.imm_xv[0] = xv;
        }
        break;
    }
    case GL_QUADS:
        g.imm_xv[g.imm_cnt++] = xform_vert(get_mvp(), v);
        if (g.imm_cnt == 4u) {
            submit_xform_tri(g.imm_xv[0], g.imm_xv[1], g.imm_xv[2]);
            submit_xform_tri(g.imm_xv[0], g.imm_xv[2], g.imm_xv[3]);
            g.imm_cnt = 0u;
        }
        break;
    case GL_QUAD_STRIP: {
        const XformVert xv = xform_vert(get_mvp(), v);
        if (g.imm_cnt < 3u) {
            g.imm_xv[g.imm_cnt++] = xv;
        } else {
            submit_xform_tri(g.imm_xv[0], g.imm_xv[1], xv);
            submit_xform_tri(g.imm_xv[0], xv, g.imm_xv[2]);
            g.imm_xv[0] = g.imm_xv[2];
            g.imm_xv[1] = xv;
            g.imm_cnt = 2u;
        }
        break;
    }
    default:
        break;
    }
}

GLuint glGenLists(GLsizei range) {
    if (core_rejects()) return 0u;
    if (begin_reject()) return 0u;
    if (range < 0) return set_err(GL_INVALID_VALUE), 0u;
    if (range == 0) return 0u;
    const size_t n = static_cast<size_t>(range);
    // First fit among existing names, else extend the table.
    size_t start = 0u, run = 0u;
    const size_t have = g_dlists ? g_dlists->size() : 0u;
    for (size_t i = 0u; i < have && run < n; ++i) {
        if ((*g_dlists)[i].allocated) run = 0u, start = i + 1u;
        else ++run;
    }
    if (start + n > 0xFFFFFFFFu || !dlists_reserve(start + n)) { set_err(GL_OUT_OF_MEMORY); return 0u; }
    for (size_t j = 0u; j < n; ++j) (*g_dlists)[start + j].allocated = true;
    return static_cast<GLuint>(start + 1u);
}

void glDeleteLists(GLuint list, GLsizei range) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    if (range < 0) return set_err(GL_INVALID_VALUE);
    if (list == 0u || range == 0) return;
    for (GLsizei i = 0; i < range; ++i, ++list) {
        if (DisplayList* dl = dlist(list)) label_drop(GL_DISPLAY_LIST, list), release_list(*dl);
    }
}

void glNewList(GLuint list, GLenum mode) {
    if (core_rejects()) return;
    GlContext& g = ctx();
    if (g.rec_list_id || g.in_begin) { set_err(GL_INVALID_OPERATION); return; }
    if (list == 0u) { set_err(GL_INVALID_VALUE); return; }
    if (!dlists_reserve(list)) { set_err(GL_OUT_OF_MEMORY); return; }
    if (mode != GL_COMPILE && mode != GL_COMPILE_AND_EXECUTE) { set_err(GL_INVALID_ENUM); return; }
    g.rec_list_id = list;
    g.rec_exec = (mode == GL_COMPILE_AND_EXECUTE);
    g.rec_failed = false;
    g.recording = {true, nullptr, nullptr};
}

void glEndList() {
    if (core_rejects()) return;
    GlContext& g = ctx();
    // Between Begin and End of a GL_COMPILE_AND_EXECUTE list the list stays open
    if (begin_reject()) return;
    if (!g.rec_list_id) { set_err(GL_INVALID_OPERATION); return; }
    // Publish only complete recordings. A failed replacement leaves the old list usable.
    if (g.rec_failed) {
        release_list(g.recording);
    } else {
        DisplayList& dl = *dlist(g.rec_list_id);
        release_list(dl);
        dl = g.recording;
        g.recording = {};
    }
    g.rec_list_id = 0u;
    g.rec_exec = false;
}

static void exec_list(const DisplayList& dl);

void glCallList(GLuint list) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kCallList, list, {}})) return;
    const DisplayList* found = dlist(list);
    if (!found || !found->allocated) return;
    exec_list(*found);
}

static void exec_list(const DisplayList& dl) {
    if (ctx().list_depth >= kMaxListNesting) return;
    const uint32_t saved = ctx().rec_list_id;
    ctx().rec_list_id = 0u;
    ++ctx().list_depth;
    for (DlBlock* block = dl.first; block; block = block->next) {
        for (size_t i = 0; i < block->count; ++i) {
            const DlOp& op = block->ops[i];
            switch (op.kind) {
            case DlOpKind::kBegin: {
                const bool nested = ctx().in_begin;
                glBegin(op.e0);
                if (!nested && ctx().in_begin && glsl_draw_list(block, i)) glEnd();
                break;
            }
            case DlOpKind::kEnd:        glEnd(); break;
            case DlOpKind::kVertex4f:   glVertex4f(op.f[0], op.f[1], op.f[2], op.f[3]); break;
            case DlOpKind::kRasterPos4f: glRasterPos4f(op.f[0], op.f[1], op.f[2], op.f[3]); break;
            case DlOpKind::kWindowPos3f: glWindowPos3f(op.f[0], op.f[1], op.f[2]); break;
            case DlOpKind::kIndexf:     glIndexf(op.f[0]); break;
            case DlOpKind::kEdgeFlag:   glEdgeFlag(op.e0 ? GL_TRUE : GL_FALSE); break;
            case DlOpKind::kColor4f:    glColor4f(op.f[0], op.f[1], op.f[2], op.f[3]); break;
            case DlOpKind::kNormal3f:   glNormal3f(op.f[0], op.f[1], op.f[2]); break;
            case DlOpKind::kTexCoord2f: glMultiTexCoord4f(GL_TEXTURE0 + op.e0, op.f[0], op.f[1], op.f[2], op.f[3]); break;
            case DlOpKind::kEnable:     glEnable(op.e0); break;
            case DlOpKind::kDisable:    glDisable(op.e0); break;
            case DlOpKind::kTranslate:  glTranslatef(op.f[0], op.f[1], op.f[2]); break;
            case DlOpKind::kRotate:     glRotatef(op.f[0], op.f[1], op.f[2], op.f[3]); break;
            case DlOpKind::kScale:      glScalef(op.f[0], op.f[1], op.f[2]); break;
            case DlOpKind::kPushMat:    glPushMatrix(); break;
            case DlOpKind::kPopMat:     glPopMatrix(); break;
            case DlOpKind::kBindTex:    glBindTexture(static_cast<GLenum>(op.f[0]), op.e0); break;
            case DlOpKind::kShadeModel: glShadeModel(op.e0); break;
            case DlOpKind::kCallList:   glCallList(op.e0 + (op.f[0] != 0.0f ? ctx().list_base : 0u)); break;
            case DlOpKind::kListBase:   glListBase(op.e0); break;
            case DlOpKind::kClear:      glClear(op.e0); break;
            case DlOpKind::kClearColor: glClearColor(op.f[0], op.f[1], op.f[2], op.f[3]); break;
            case DlOpKind::kMaterial:   glMaterialfv(op.e0, op.e1, op.f); break;
            case DlOpKind::kLight:      glLightfv(op.e0, op.e1, op.f); break;
            case DlOpKind::kLightModel: glLightModelfv(op.e0, op.f); break;
            case DlOpKind::kColorMaterial: glColorMaterial(op.e0, op.e1); break;
            case DlOpKind::kVertexAttrib: glVertexAttrib4f(op.e0, op.f[0], op.f[1], op.f[2], op.f[3]); break;
            case DlOpKind::kRect:       glRectf(op.f[0], op.f[1], op.f[2], op.f[3]); break;
            case DlOpKind::kCall:       static_cast<const DlCall*>(op.blob)->run(static_cast<const DlCall*>(op.blob)); break;
            case DlOpKind::kBitmap:     bitmap_exec(op.e0, op.e1, op.f, static_cast<const uint8_t*>(op.blob)); break;
            case DlOpKind::kDrawList:
                if (ctx().in_begin) set_err(GL_INVALID_OPERATION);
                else exec_list(*static_cast<const DisplayList*>(op.blob));
                break;
            }
        }
    }
    --ctx().list_depth;
    ctx().rec_list_id = saved;
}

void glListBase(GLuint base) {
    if (core_rejects()) return;
    if (dl_record(DlOp{DlOpKind::kListBase, base, {}})) return;
    if (begin_reject()) return;
    ctx().list_base = base;
}

// Lists named by an array of the given type, offset by the list base at execution (GL 2.1 section 5.4)
void glCallLists(GLsizei n, GLenum type, const GLvoid* lists) {
    if (core_rejects()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    const uint32_t size = type == GL_BYTE || type == GL_UNSIGNED_BYTE ? 1u
                        : type == GL_SHORT || type == GL_UNSIGNED_SHORT || type == GL_2_BYTES ? 2u
                        : type == GL_3_BYTES ? 3u
                        : type == GL_INT || type == GL_UNSIGNED_INT || type == GL_FLOAT || type == GL_4_BYTES ? 4u : 0u;
    if (!size) return set_err(GL_INVALID_ENUM);
    if (!lists) return;
    const auto* p = static_cast<const uint8_t*>(lists);
    for (GLsizei i = 0; i < n; ++i, p += size) {
        uint32_t id = 0;
        switch (type) {
        case GL_BYTE: id = static_cast<uint32_t>(static_cast<int32_t>(static_cast<int8_t>(p[0]))); break;
        case GL_SHORT: { int16_t v; __builtin_memcpy(&v, p, 2); id = static_cast<uint32_t>(static_cast<int32_t>(v)); break; }
        case GL_UNSIGNED_SHORT: { uint16_t v; __builtin_memcpy(&v, p, 2); id = v; break; }
        case GL_INT: case GL_UNSIGNED_INT: __builtin_memcpy(&id, p, 4); break;
        case GL_FLOAT: { float v; __builtin_memcpy(&v, p, 4); id = static_cast<uint32_t>(static_cast<int64_t>(v)); break; }
        default:
            for (uint32_t k = 0; k < size; ++k) id = id << 8 | p[k]; // GL_UNSIGNED_BYTE, GL_n_BYTES: big endian
            break;
        }
        if (dl_record(DlOp{DlOpKind::kCallList, id, {1.0f, 0, 0, 0}})) continue;
        glCallList(ctx().list_base + id);
    }
}

GLboolean glIsList(GLuint list) {
    if (core_rejects()) return GL_FALSE;
    if (begin_reject()) return GL_FALSE;
    const DisplayList* dl = dlist(list);
    return (dl && dl->allocated) ? GL_TRUE : GL_FALSE;
}

void glGenBuffers(GLsizei n, GLuint* buffers) {
    if (begin_reject()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (!buffers || n == 0) return;
    if (!ctx().buf_names.take(static_cast<uint32_t>(n), buffers)) set_err(GL_OUT_OF_MEMORY);
}

void glDeleteBuffers(GLsizei n, const GLuint* buffers) {
    if (begin_reject()) return;
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (!buffers || n == 0) return;
    GlContext& g = ctx();
    for (GLsizei i = 0; i < n; ++i) {
        const GLuint id = buffers[i];
        GlBuffer* bp = find_buf(g, id);
        label_drop(GL_BUFFER, id);
        if (!bp || !bp->allocated) g.buf_names.remove(id); // never bound
        else if (!bp->deleted) {
            if (g.bound_vbo == id) g.bound_vbo = 0u;
            if (g.bound_ibo == id) g.bound_ibo = 0u;
            if (g.bound_pack_buf == id) g.bound_pack_buf = 0u;
            if (g.bound_unpack_buf == id) g.bound_unpack_buf = 0u;
            if (g.bound_copy_read == id) g.bound_copy_read = 0u;
            if (g.bound_indirect == id) g.bound_indirect = 0u;
            if (g.bound_query_buf == id) g.bound_query_buf = 0u;
            if (g.bound_param_buf == id) g.bound_param_buf = 0u;
            if (g.bound_copy_write == id) g.bound_copy_write = 0u;
            xfb_buffer_deleted(id);
            ubo_buffer_deleted(id);
            storage_buffer_deleted(id);
            tex_buffer_deleted(id);
            if (g.va_pos_vbo == id)  { g.va_pos_vbo = 0u;  g.va_pos_ptr = nullptr; }
            if (g.va_col_vbo == id)  { g.va_col_vbo = 0u;  g.va_col_ptr = nullptr; }
            if (g.va_norm_vbo == id) { g.va_norm_vbo = 0u; g.va_norm_ptr = nullptr; }
            if (g.va_sec_vbo == id)  { g.va_sec_vbo = 0u;  g.va_sec_ptr = nullptr; }
            if (g.va_fog_vbo == id)  { g.va_fog_vbo = 0u;  g.va_fog_ptr = nullptr; }
            if (g.va_edge_vbo == id) { g.va_edge_vbo = 0u; g.va_edge_ptr = nullptr; }
            if (g.va_idx_vbo == id)  { g.va_idx_vbo = 0u;  g.va_idx_ptr = nullptr; }
            for (size_t u = 0u; u < kMaxTexUnits; ++u) {
                if (g.tex_units[u].va_uv_vbo == id) {
                    g.tex_units[u].va_uv_vbo = 0u;
                    g.tex_units[u].va_uv_ptr = nullptr;
                }
            }
            for (GlVertexAttrib& a : g.attribs)
                if (a.bind.buf == id) a.bind.buf = 0u, a.bind.off = 0u, a.ptr = nullptr;
            if (bp->mapped) buffer_unmap(id, *bp);
            if (buffer_in_vao(id) || buffer_in_texture(id) || xfb_uses_buffer(id)) bp->deleted = true, ++g.deleted_bufs;
            else buffer_free(id);
        }
    }
}

void glBindBuffer(GLenum target, GLuint buffer) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    uint32_t* bind = buf_binding(g, target);
    if (!bind) return set_err(GL_INVALID_ENUM);
    if (!buf_name_ok(g, buffer)) return set_err(GL_INVALID_OPERATION);
    // The name of a deleted buffer starts a new object
    if (const GlBuffer* old = find_buf(g, buffer); old && old->deleted) buffer_free(buffer), --g.deleted_bufs;
    GlBuffer* bp = buffer ? ensure_buf(g, buffer) : nullptr;
    if (buffer != 0u && !bp) { set_err(GL_OUT_OF_MEMORY); return; }
    if (bp) bp->bound = true;
    *bind = buffer;
}

namespace {
// Buffer bound to target; GL_INVALID_ENUM for an unknown target, GL_INVALID_OPERATION for name 0 (GL 2.1 section 2.9)
GlBuffer* target_buf(GLenum target, uint32_t* id = nullptr) {
    GlContext& g = ctx();
    const uint32_t* bind = buf_binding(g, target);
    if (!bind) return set_err(GL_INVALID_ENUM), nullptr;
    GlBuffer* bp = find_buf(g, *bind);
    if (!bp || !bp->allocated) return set_err(GL_INVALID_OPERATION), nullptr;
    if (id) *id = *bind;
    return bp;
}
} // namespace

namespace {
void buffer_data(uint32_t bid, GlBuffer& bo, ptrdiff_t size, const void* data, GLenum usage);
}

void glBufferData(GLenum target, ptrdiff_t size, const void* data, GLenum usage) {
    if (begin_reject()) return;
    if (size < 0) { set_err(GL_INVALID_VALUE); return; }
    uint32_t bid = 0;
    GlBuffer* bp = target_buf(target, &bid);
    if (!bp) return;
    if (bp->immutable) return set_err(GL_INVALID_OPERATION);
    buffer_data(bid, *bp, size, data, usage);
}

namespace {
void buffer_data(uint32_t bid, GlBuffer& bo, ptrdiff_t size, const void* data, GLenum usage) {
    bo.usage = usage;
    bo.mapped = false, bo.map_access = 0, bo.map_off = bo.map_len = 0;
    const size_t sz = (static_cast<size_t>(size) + 15u) & ~size_t{15u};
    if (sz == 0u) {
        buffer_release(bo.ptr);
        bo.ptr = nullptr; bo.size = 0u; bo.cap = 0u;
        glsl_buffer_changed(bid);
        return;
    }
    if (!bo.ptr || bo.cap < sz) {
        uint8_t* np = buffer_alloc(sz);
        if (!np) { set_err(GL_OUT_OF_MEMORY); return; }
        buffer_release(bo.ptr);
        bo.ptr = np;
        bo.cap = sz;
    }
    bo.size = static_cast<size_t>(size);
    if (data) {
        __builtin_memcpy(bo.ptr, data, bo.size);
    }
    glsl_buffer_changed(bid);
    // Small buffers get their GPU memory with the first draw; large ones may not fit and report that here
    constexpr size_t kReserve = size_t{16} << 20;
    if (bo.size >= kReserve && !glsl_buffer_reserve(bid)) {
        buffer_release(bo.ptr);
        bo.ptr = nullptr, bo.size = bo.cap = 0u;
        glsl_buffer_changed(bid);
        set_err(GL_OUT_OF_MEMORY);
    }
}
} // namespace

// GL_ARB_buffer_storage
void glBufferStorage(GLenum target, GLsizeiptr size, const GLvoid* data, GLbitfield flags) {
    if (begin_reject()) return;
    uint32_t id = 0;
    GlBuffer* bp = target_buf(target, &id);
    if (!bp) return;
    const GLbitfield rw = GL_MAP_READ_BIT | GL_MAP_WRITE_BIT;
    if (size <= 0 || (flags & ~(rw | GL_MAP_PERSISTENT_BIT | GL_MAP_COHERENT_BIT | GL_DYNAMIC_STORAGE_BIT | GL_CLIENT_STORAGE_BIT)) ||
        ((flags & GL_MAP_PERSISTENT_BIT) && !(flags & rw)) || ((flags & GL_MAP_COHERENT_BIT) && !(flags & GL_MAP_PERSISTENT_BIT)))
        return set_err(GL_INVALID_VALUE);
    if (bp->immutable) return set_err(GL_INVALID_OPERATION);
    const ErrScope err;
    buffer_data(id, *bp, size, data, GL_DYNAMIC_DRAW);
    if (err.ok()) bp->immutable = true, bp->storage = flags;
}

void glBufferSubData(GLenum target, ptrdiff_t offset, ptrdiff_t size, const void* data) {
    if (begin_reject()) return;
    uint32_t bid = 0;
    GlBuffer* bp = target_buf(target, &bid);
    if (!bp) return;
    GlBuffer& bo = *bp;
    if (offset < 0 || size < 0 || static_cast<size_t>(offset) > bo.size ||
        static_cast<size_t>(size) > bo.size - static_cast<size_t>(offset))
        return set_err(GL_INVALID_VALUE);
    if (bo.locked() || (bo.immutable && !(bo.storage & GL_DYNAMIC_STORAGE_BIT))) return set_err(GL_INVALID_OPERATION);
    if (!size || !data || !bo.ptr) return;
    glsl_buffer_sync(bid);
    __builtin_memcpy(bo.ptr + static_cast<size_t>(offset), data, static_cast<size_t>(size));
    glsl_buffer_changed(bid, static_cast<size_t>(offset), static_cast<size_t>(size));
}

void glCopyBufferSubData(GLenum read_target, GLenum write_target, GLintptr read_offset, GLintptr write_offset,
                         GLsizeiptr size) {
    if (begin_reject()) return;
    uint32_t src_id = 0, dst_id = 0;
    GlBuffer* src = target_buf(read_target, &src_id);
    GlBuffer* dst = src ? target_buf(write_target, &dst_id) : nullptr;
    if (!dst) return;
    if (src->locked() || dst->locked()) return set_err(GL_INVALID_OPERATION);
    const size_t r = static_cast<size_t>(read_offset), w = static_cast<size_t>(write_offset), n = static_cast<size_t>(size);
    if (read_offset < 0 || write_offset < 0 || size < 0 || r > src->size || n > src->size - r || w > dst->size ||
        n > dst->size - w || (src_id == dst_id && r < w + n && w < r + n))
        return set_err(GL_INVALID_VALUE);
    if (!n) return;
    glsl_buffer_sync(src_id), glsl_buffer_sync(dst_id);
    __builtin_memcpy(dst->ptr + w, src->ptr + r, n);
    glsl_buffer_changed(dst_id, w, n);
}

// GL_ARB_clear_buffer_object
static void clear_buffer(GLenum target, bool all, GLenum ifmt, GLintptr offset, GLsizeiptr size, GLenum format, GLenum type,
                         const void* data) {
    if (begin_reject()) return;
    const uint32_t* bind = buf_binding(ctx(), target);
    if (!bind) return set_err(GL_INVALID_ENUM);
    const uint32_t id = *bind;
    GlBuffer* b = find_buf(ctx(), id);
    if (!b || !b->allocated) return set_err(GL_INVALID_VALUE);
    uint8_t texel[16];
    const uint32_t n = clear_texel(ifmt, format, type, data, texel);
    if (!n) return;
    if (all) offset = 0, size = static_cast<GLsizeiptr>(b->size);
    const size_t at = static_cast<size_t>(offset), bytes = static_cast<size_t>(size);
    if (offset < 0 || size < 0 || at > b->size || bytes > b->size - at || at % n || bytes % n) return set_err(GL_INVALID_VALUE);
    if (b->locked() && at < b->map_off + b->map_len && b->map_off < at + bytes) return set_err(GL_INVALID_OPERATION);
    if (!bytes || !b->ptr) return;
    glsl_buffer_sync(id);
    uint8_t* p = b->ptr + at;
    __builtin_memcpy(p, texel, n);
    for (size_t done = n; done < bytes;) { // the cleared part doubles
        const size_t k = done < bytes - done ? done : bytes - done;
        __builtin_memcpy(p + done, p, k);
        done += k;
    }
    glsl_buffer_changed(id, at, bytes);
}
void glClearBufferData(GLenum target, GLenum internalformat, GLenum format, GLenum type, const void* data) {
    clear_buffer(target, true, internalformat, 0, 0, format, type, data);
}
void glClearBufferSubData(GLenum target, GLenum internalformat, GLintptr offset, GLsizeiptr size, GLenum format, GLenum type,
                          const void* data) {
    clear_buffer(target, false, internalformat, offset, size, format, type, data);
}

// Client attribute stack (GL 2.1 section 6.1.14)
void glPushClientAttrib(GLbitfield mask) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    GlContext& g = ctx();
    const size_t n = g.client_attrib_stack.count;
    if (n >= kMaxClientAttribStack || !g.client_attrib_stack.resize(n + 1u)) return set_err(GL_STACK_OVERFLOW);
    SavedClientAttrib& s = g.client_attrib_stack[n];
    s.mask = mask;
    s.unpack = UnpackState::save();
    s.pack_align = g.pack_align, s.pack_row_len = g.pack_row_len, s.pack_skip_px = g.pack_skip_px;
    s.pack_skip_rows = g.pack_skip_rows, s.pack_lsb = g.pack_lsb, s.pack_swap = g.pack_swap;
    s.pack_img_height = g.pack_img_height, s.pack_skip_imgs = g.pack_skip_imgs;
    __builtin_memcpy(s.pack_block, g.pack_block, sizeof(s.pack_block));
    s.lock_first = g.lock_first, s.lock_count = g.lock_count;
    s.arrays = g;
    for (size_t i = 0; i < kMaxTexUnits; ++i) s.tex[i] = g.tex_units[i];
    for (size_t i = 0; i < gpu::pipe::kMaxAttribs; ++i) s.attribs[i] = g.attribs[i];
    s.client_tex_unit = g.client_tex_unit, s.bound_vbo = g.bound_vbo, s.bound_ibo = g.bound_ibo;
    s.bound_vao = g.bound_vao, s.vao_apple = vao_is_apple();
    s.restart = misc_cap_on<GL_PRIMITIVE_RESTART>(), s.restart_fixed = misc_cap_on<GL_PRIMITIVE_RESTART_FIXED_INDEX>(), s.restart_index = g.restart_index;
    s.bound_pack_buf = g.bound_pack_buf, s.bound_unpack_buf = g.bound_unpack_buf;
}

void glPopClientAttrib() {
    if (core_rejects()) return;
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (!g.client_attrib_stack.count) return set_err(GL_STACK_UNDERFLOW);
    const SavedClientAttrib& s = g.client_attrib_stack[--g.client_attrib_stack.count];
    if (s.mask & GL_CLIENT_PIXEL_STORE_BIT) {
        s.unpack.apply();
        g.pack_align = s.pack_align, g.pack_row_len = s.pack_row_len, g.pack_skip_px = s.pack_skip_px;
        g.pack_skip_rows = s.pack_skip_rows, g.pack_lsb = s.pack_lsb, g.pack_swap = s.pack_swap;
        g.pack_img_height = s.pack_img_height, g.pack_skip_imgs = s.pack_skip_imgs;
        __builtin_memcpy(g.pack_block, s.pack_block, sizeof(g.pack_block));
        g.bound_pack_buf = s.bound_pack_buf, g.bound_unpack_buf = s.bound_unpack_buf;
    }
    if (s.mask & GL_CLIENT_VERTEX_ARRAY_BIT) {
        g.lock_first = s.lock_first, g.lock_count = s.lock_count;
        if (!vao_restore(s.bound_vao, s.vao_apple)) return;
        static_cast<GlClientArrays&>(g) = s.arrays;
        set_gl_cap(GL_PRIMITIVE_RESTART, s.restart), g.restart_index = s.restart_index;
        if (es3_ok()) set_gl_cap(GL_PRIMITIVE_RESTART_FIXED_INDEX, s.restart_fixed);
        for (size_t i = 0; i < kMaxTexUnits; ++i) static_cast<GlTexCoordArray&>(g.tex_units[i]) = s.tex[i];
        for (size_t i = 0; i < gpu::pipe::kMaxAttribs; ++i) g.attribs[i] = s.attribs[i];
        g.client_tex_unit = s.client_tex_unit, g.bound_vbo = s.bound_vbo, g.bound_ibo = s.bound_ibo;
    }
}

void glGetPointerv(GLenum pname, GLvoid** params) {
    if (params && debug_pointer(pname, params)) return;
    if (core_rejects()) return;
    if (begin_reject() || !params) return;
    const GlContext& g = ctx();
    switch (pname) {
    case GL_VERTEX_ARRAY_POINTER:          *params = const_cast<void*>(g.va_pos_ptr); break;
    case GL_NORMAL_ARRAY_POINTER:          *params = const_cast<void*>(g.va_norm_ptr); break;
    case GL_COLOR_ARRAY_POINTER:           *params = const_cast<void*>(g.va_col_ptr); break;
    case GL_SECONDARY_COLOR_ARRAY_POINTER: *params = const_cast<void*>(g.va_sec_ptr); break;
    case GL_FOG_COORD_ARRAY_POINTER:       *params = const_cast<void*>(g.va_fog_ptr); break;
    case GL_INDEX_ARRAY_POINTER:           *params = const_cast<void*>(g.va_idx_ptr); break;
    case GL_EDGE_FLAG_ARRAY_POINTER:       *params = const_cast<void*>(g.va_edge_ptr); break;
    case GL_SELECTION_BUFFER_POINTER:      *params = g.sel_buf; break;
    case GL_FEEDBACK_BUFFER_POINTER:       *params = g.fb_buf; break;
    case GL_TEXTURE_COORD_ARRAY_POINTER:   *params = const_cast<void*>(g.tex_units[g.client_tex_unit].va_uv_ptr); break;
    default: set_err(GL_INVALID_ENUM); break;
    }
}

// Interleaved array layouts (GL 2.1 section 2.8, table 2.5)
void glInterleavedArrays(GLenum format, GLsizei stride, const GLvoid* pointer) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    if (stride < 0) return set_err(GL_INVALID_VALUE);
    struct Layout { GLenum format; uint8_t tc, cc, nv, vc; GLenum ctype; uint8_t pc, pn, pv, s; };
    constexpr uint8_t f = sizeof(GLfloat), c = 4u * sizeof(GLubyte);
    constexpr Layout kLayouts[] = {
        {GL_V2F, 0, 0, 0, 2, 0, 0, 0, 0, 2 * f},
        {GL_V3F, 0, 0, 0, 3, 0, 0, 0, 0, 3 * f},
        {GL_C4UB_V2F, 0, 4, 0, 2, GL_UNSIGNED_BYTE, 0, 0, c, c + 2 * f},
        {GL_C4UB_V3F, 0, 4, 0, 3, GL_UNSIGNED_BYTE, 0, 0, c, c + 3 * f},
        {GL_C3F_V3F, 0, 3, 0, 3, GL_FLOAT, 0, 0, 3 * f, 6 * f},
        {GL_N3F_V3F, 0, 0, 1, 3, 0, 0, 0, 3 * f, 6 * f},
        {GL_C4F_N3F_V3F, 0, 4, 1, 3, GL_FLOAT, 0, 4 * f, 7 * f, 10 * f},
        {GL_T2F_V3F, 2, 0, 0, 3, 0, 0, 0, 2 * f, 5 * f},
        {GL_T4F_V4F, 4, 0, 0, 4, 0, 0, 0, 4 * f, 8 * f},
        {GL_T2F_C4UB_V3F, 2, 4, 0, 3, GL_UNSIGNED_BYTE, 2 * f, 0, c + 2 * f, c + 5 * f},
        {GL_T2F_C3F_V3F, 2, 3, 0, 3, GL_FLOAT, 2 * f, 0, 5 * f, 8 * f},
        {GL_T2F_N3F_V3F, 2, 0, 1, 3, 0, 0, 2 * f, 5 * f, 8 * f},
        {GL_T2F_C4F_N3F_V3F, 2, 4, 1, 3, GL_FLOAT, 2 * f, 6 * f, 9 * f, 12 * f},
        {GL_T4F_C4F_N3F_V4F, 4, 4, 1, 4, GL_FLOAT, 4 * f, 8 * f, 11 * f, 15 * f},
    };
    const Layout* l = nullptr;
    for (const Layout& e : kLayouts)
        if (e.format == format) l = &e;
    if (!l) return set_err(GL_INVALID_ENUM);
    const auto* p = static_cast<const uint8_t*>(pointer);
    const GLsizei s = stride ? stride : l->s;
    glDisableClientState(GL_EDGE_FLAG_ARRAY);
    glDisableClientState(GL_INDEX_ARRAY);
    glDisableClientState(GL_SECONDARY_COLOR_ARRAY);
    glDisableClientState(GL_FOG_COORD_ARRAY);
    if (l->tc) {
        glEnableClientState(GL_TEXTURE_COORD_ARRAY);
        glTexCoordPointer(l->tc, GL_FLOAT, s, p);
    } else {
        glDisableClientState(GL_TEXTURE_COORD_ARRAY);
    }
    if (l->cc) {
        glEnableClientState(GL_COLOR_ARRAY);
        glColorPointer(l->cc, l->ctype, s, p + l->pc);
    } else {
        glDisableClientState(GL_COLOR_ARRAY);
    }
    if (l->nv) {
        glEnableClientState(GL_NORMAL_ARRAY);
        glNormalPointer(GL_FLOAT, s, p + l->pn);
    } else {
        glDisableClientState(GL_NORMAL_ARRAY);
    }
    glEnableClientState(GL_VERTEX_ARRAY);
    glVertexPointer(l->vc, GL_FLOAT, s, p + l->pv);
}

void glEnableClientState(GLenum array) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (array == GL_VERTEX_ARRAY)               g.va_pos_en = true;
    else if (array == GL_COLOR_ARRAY)           g.va_col_en = true;
    else if (array == GL_NORMAL_ARRAY)          g.va_norm_en = true;
    else if (array == GL_SECONDARY_COLOR_ARRAY) g.va_sec_en = true;
    else if (array == GL_FOG_COORD_ARRAY)       g.va_fog_en = true;
    else if (array == GL_EDGE_FLAG_ARRAY)       g.va_edge_en = true;
    else if (array == GL_INDEX_ARRAY)           g.va_idx_en = true;
    else if (array == GL_TEXTURE_COORD_ARRAY)   g.tex_units[g.client_tex_unit].va_uv_en = true;
    else if (array == GL_PRIMITIVE_RESTART_NV && restart_ok()) set_gl_cap(GL_PRIMITIVE_RESTART, true);
    else set_err(GL_INVALID_ENUM);
}

void glDisableClientState(GLenum array) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (array == GL_VERTEX_ARRAY)               g.va_pos_en = false;
    else if (array == GL_COLOR_ARRAY)           g.va_col_en = false;
    else if (array == GL_NORMAL_ARRAY)          g.va_norm_en = false;
    else if (array == GL_SECONDARY_COLOR_ARRAY) g.va_sec_en = false;
    else if (array == GL_FOG_COORD_ARRAY)       g.va_fog_en = false;
    else if (array == GL_EDGE_FLAG_ARRAY)       g.va_edge_en = false;
    else if (array == GL_INDEX_ARRAY)           g.va_idx_en = false;
    else if (array == GL_TEXTURE_COORD_ARRAY)   g.tex_units[g.client_tex_unit].va_uv_en = false;
    else if (array == GL_PRIMITIVE_RESTART_NV && restart_ok()) set_gl_cap(GL_PRIMITIVE_RESTART, false);
    else set_err(GL_INVALID_ENUM);
}

void glVertexPointer(GLint size, GLenum type, GLsizei stride, const GLvoid* ptr) {
    if (core_rejects()) return;
    if (begin_reject() || !array_args(kArrCoord | kArrPacked, 2, 4, false, size, type, stride, ptr)) return;
    ctx().va_pos_sz = size; ctx().va_pos_type = type; ctx().va_pos_stride = stride;
    ctx().va_pos_ptr = ptr; ctx().va_pos_vbo = ctx().bound_vbo;
}

void glColorPointer(GLint size, GLenum type, GLsizei stride, const GLvoid* ptr) {
    if (core_rejects()) return;
    if (begin_reject() || !array_args(kArrAll | kArrPacked, 3, 4, true, size, type, stride, ptr)) return;
    ctx().va_col_sz = size; ctx().va_col_type = type; ctx().va_col_stride = stride;
    ctx().va_col_ptr = ptr; ctx().va_col_vbo = ctx().bound_vbo;
}

void glNormalPointer(GLenum type, GLsizei stride, const GLvoid* ptr) {
    if (core_rejects()) return;
    const GLint n = attr_packed(type) ? 4 : 3; // a word holds four components
    if (begin_reject() || !array_args(kArrNormal | kArrPacked, n, n, false, n, type, stride, ptr)) return;
    ctx().va_norm_type = type; ctx().va_norm_stride = stride;
    ctx().va_norm_ptr = ptr; ctx().va_norm_vbo = ctx().bound_vbo;
}

void glTexCoordPointer(GLint size, GLenum type, GLsizei stride, const GLvoid* ptr) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    if (!array_args(kArrCoord | kArrPacked, 1, 4, false, size, type, stride, ptr)) return;
    GlTexUnit& tu = ctx().tex_units[ctx().client_tex_unit];
    tu.va_uv_sz = size, tu.va_uv_type = type, tu.va_uv_stride = stride, tu.va_uv_ptr = ptr, tu.va_uv_vbo = ctx().bound_vbo;
}

void glIndexPointer(GLenum type, GLsizei stride, const GLvoid* ptr) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    constexpr uint32_t kTypes = (kArrCoord & ~arr_type(GL_HALF_FLOAT)) | arr_type(GL_UNSIGNED_BYTE);
    if (!array_args(kTypes, 1, 1, false, 1, type, stride, ptr)) return;
    GlContext& g = ctx();
    g.va_idx_type = type, g.va_idx_stride = stride, g.va_idx_ptr = ptr, g.va_idx_vbo = g.bound_vbo;
}

// EXT_vertex_array: the core commands plus the count of static elements, kept for its query
namespace {
template <class F> void ext_pointer(GLsizei count, GLsizei& slot, const F& core) {
    if (begin_reject()) return;
    if (count < 0) return set_err(GL_INVALID_VALUE);
    const ErrScope err;
    core();
    if (err.ok()) slot = count;
}
} // namespace

// Client state takes effect immediately, including during display-list compilation.
// The existing draw paths can read the locked range directly without caching a copy.
void glLockArraysEXT(GLint first, GLsizei count) {
    if (core_rejects() || begin_reject()) return;
    GlContext& g = ctx();
    if (g.lock_count) return set_err(GL_INVALID_OPERATION);
    if (first < 0 || count <= 0) return set_err(GL_INVALID_VALUE);
    g.lock_first = first, g.lock_count = count;
}

void glUnlockArraysEXT() {
    if (core_rejects() || begin_reject()) return;
    GlContext& g = ctx();
    if (!g.lock_count) return set_err(GL_INVALID_OPERATION);
    g.lock_first = g.lock_count = 0;
}

void glArrayElementEXT(GLint i) { glArrayElement(i); }
void glDrawArraysEXT(GLenum mode, GLint first, GLsizei count) { glDrawArrays(mode, first, count); }
void glGetPointervEXT(GLenum pname, GLvoid** params) { glGetPointerv(pname, params); }
void glVertexPointerEXT(GLint size, GLenum type, GLsizei stride, GLsizei count, const GLvoid* ptr) {
    ext_pointer(count, ctx().va_count[0], [&] { glVertexPointer(size, type, stride, ptr); });
}
void glNormalPointerEXT(GLenum type, GLsizei stride, GLsizei count, const GLvoid* ptr) {
    ext_pointer(count, ctx().va_count[1], [&] { glNormalPointer(type, stride, ptr); });
}
void glColorPointerEXT(GLint size, GLenum type, GLsizei stride, GLsizei count, const GLvoid* ptr) {
    ext_pointer(count, ctx().va_count[2], [&] { glColorPointer(size, type, stride, ptr); });
}
void glIndexPointerEXT(GLenum type, GLsizei stride, GLsizei count, const GLvoid* ptr) {
    ext_pointer(count, ctx().va_count[3], [&] { glIndexPointer(type, stride, ptr); });
}
void glTexCoordPointerEXT(GLint size, GLenum type, GLsizei stride, GLsizei count, const GLvoid* ptr) {
    ext_pointer(count, ctx().tex_units[ctx().client_tex_unit].va_uv_count,
                [&] { glTexCoordPointer(size, type, stride, ptr); });
}
void glEdgeFlagPointerEXT(GLsizei stride, GLsizei count, const GLboolean* ptr) {
    ext_pointer(count, ctx().va_count[4], [&] { glEdgeFlagPointer(stride, ptr); });
}

void glDrawArrays(GLenum mode, GLint first, GLsizei count) {
    GlContext& g = ctx();
    if (g.rec_list_id && count > 0 && dl_compile_draw(mode, count, &first, 0u, nullptr)) return;
    if (!draw_mode_valid(mode)) return set_err(GL_INVALID_ENUM);
    if (count < 0) return set_err(GL_INVALID_VALUE);
    if (g.in_begin || draw_invalid()) return set_err(GL_INVALID_OPERATION);
    if (!xfb_mode_ok(mode) || !fb_draw_ok()) return;
    if (fb_mode()) return fb_draw(mode, count, first, 0u, nullptr);
    if (glsl_active() || ff_pipe_active()) return glsl_draw_arrays(mode, first, count);
    if (!g.ready || !g.va_pos_en || (!g.va_pos_ptr && g.va_pos_vbo == 0u) || count <= 0) return;
    if (mode == GL_POINTS) {
        for (GLint i = 0; i < count; ++i) submit_model_point(fetch_va_vert(first + i));
    } else if (mode == GL_LINES) {
        for (GLint i = 0; i + 1 < count; i += 2) submit_model_line(fetch_va_vert(first + i), fetch_va_vert(first + i + 1));
    } else if (mode == GL_LINE_STRIP || mode == GL_LINE_LOOP) {
        for (GLint i = 0; i + 1 < count; ++i) submit_model_line(fetch_va_vert(first + i), fetch_va_vert(first + i + 1));
        if (mode == GL_LINE_LOOP && count >= 2) submit_model_line(fetch_va_vert(first + count - 1), fetch_va_vert(first));
    } else if (mode == GL_TRIANGLES) {
        const Mat4& mvp = get_mvp();
        for (GLint i = 0; i + 2 < count; i += 3) {
            submit_xform_tri(xform_vert(mvp, fetch_va_vert(first + i)),
                             xform_vert(mvp, fetch_va_vert(first + i + 1)),
                             xform_vert(mvp, fetch_va_vert(first + i + 2)));
        }
    } else if (mode == GL_TRIANGLE_STRIP) {
        if (count >= 3) {
            const Mat4& mvp = get_mvp();
            XformVert v0 = xform_vert(mvp, fetch_va_vert(first));
            XformVert v1 = xform_vert(mvp, fetch_va_vert(first + 1));
            for (GLint i = 2; i < count; ++i) {
                const XformVert v2 = xform_vert(mvp, fetch_va_vert(first + i));
                if ((i & 1) == 0) submit_xform_tri(v0, v1, v2);
                else              submit_xform_tri(v1, v0, v2);
                v0 = v1; v1 = v2;
            }
        }
    } else if (mode == GL_TRIANGLE_FAN || mode == GL_POLYGON) {
        if (count >= 3) {
            const Mat4& mvp = get_mvp();
            const XformVert v0 = xform_vert(mvp, fetch_va_vert(first));
            XformVert prev = xform_vert(mvp, fetch_va_vert(first + 1));
            for (GLint i = 2; i < count; ++i) {
                const XformVert cur = xform_vert(mvp, fetch_va_vert(first + i));
                submit_xform_tri(v0, prev, cur);
                prev = cur;
            }
        }
    } else if (mode == GL_QUADS) {
        const Mat4& mvp = get_mvp();
        for (GLint i = 0; i + 3 < count; i += 4) {
            const XformVert v0 = xform_vert(mvp, fetch_va_vert(first + i));
            const XformVert v1 = xform_vert(mvp, fetch_va_vert(first + i + 1));
            const XformVert v2 = xform_vert(mvp, fetch_va_vert(first + i + 2));
            const XformVert v3 = xform_vert(mvp, fetch_va_vert(first + i + 3));
            submit_xform_tri(v0, v1, v2);
            submit_xform_tri(v0, v2, v3);
        }
    }
}

// Draws the index runs between restart indices one by one, for lists, feedback and the fixed-function drivers
static bool draw_restart_runs(GLenum mode, GLsizei count, GLenum type, const void* indices) {
    GlContext& g = ctx();
    const size_t sz = type == GL_UNSIGNED_BYTE ? 1u : type == GL_UNSIGNED_SHORT ? 2u : 4u;
    const uint8_t* ib = resolve_vbo_elem(indices, g.bound_ibo, 0u, sz, static_cast<size_t>(count) * sz);
    if (!ib) return false;
    const RestartCut cut = restart_cut(static_cast<uint32_t>(sz));
    const GLenum cap = misc_cap_on<GL_PRIMITIVE_RESTART_FIXED_INDEX>() ? GL_PRIMITIVE_RESTART_FIXED_INDEX : GL_PRIMITIVE_RESTART;
    const bool both = cap != GL_PRIMITIVE_RESTART && misc_cap_on<GL_PRIMITIVE_RESTART>();
    set_gl_cap(GL_PRIMITIVE_RESTART, false);
    if (cap != GL_PRIMITIVE_RESTART) set_gl_cap(cap, false);
    for (GLsizei i = 0, at = 0; i <= count; ++i) {
        uint32_t v = 0;
        if (i < count) __builtin_memcpy(&v, ib + static_cast<size_t>(i) * sz, sz);
        if (i < count && v != cut.index) continue;
        if (i > at) glDrawElements(mode, i - at, type, static_cast<const uint8_t*>(indices) + static_cast<size_t>(at) * sz);
        at = i + 1;
    }
    set_gl_cap(cap, true);
    if (both) set_gl_cap(GL_PRIMITIVE_RESTART, true);
    return true;
}

void glDrawElements(GLenum mode, GLsizei count, GLenum type, const void* indices) {
    GlContext& g = ctx();
    if (restart_cut(1u).on && count > 0 && draw_mode_valid(mode) && !g.in_begin &&
        (type == GL_UNSIGNED_BYTE || type == GL_UNSIGNED_SHORT || type == GL_UNSIGNED_INT) &&
        (g.rec_list_id || fb_mode() || !(glsl_active() || ff_pipe_active())) && draw_restart_runs(mode, count, type, indices))
        return;
    if (g.rec_list_id && count > 0 && (type == GL_UNSIGNED_BYTE || type == GL_UNSIGNED_SHORT || type == GL_UNSIGNED_INT)) {
        const size_t sz = type == GL_UNSIGNED_BYTE ? 1u : type == GL_UNSIGNED_SHORT ? 2u : 4u;
        const uint8_t* ib = resolve_vbo_elem(indices, g.bound_ibo, 0u, sz, static_cast<size_t>(count) * sz);
        if (ib && dl_compile_draw(mode, count, nullptr, type, ib)) return;
    }
    if (!draw_mode_valid(mode) || (type != GL_UNSIGNED_BYTE && type != GL_UNSIGNED_SHORT && type != GL_UNSIGNED_INT))
        return set_err(GL_INVALID_ENUM);
    if (count < 0) return set_err(GL_INVALID_VALUE);
    if (g.in_begin || draw_invalid() || (g.core && !g.bound_ibo && !indices)) return set_err(GL_INVALID_OPERATION); // client memory: undefined
    if (!xfb_mode_ok(mode) || !fb_draw_ok()) return;
    if (fb_mode()) {
        const size_t sz = type == GL_UNSIGNED_BYTE ? 1u : type == GL_UNSIGNED_SHORT ? 2u : 4u;
        const uint8_t* ib = resolve_vbo_elem(indices, g.bound_ibo, 0u, sz, static_cast<size_t>(count) * sz);
        if (ib) fb_draw(mode, count, 0, type, ib);
        return;
    }
    if (glsl_active() || ff_pipe_active()) return glsl_draw_elements(mode, count, type, indices);
    if (!g.ready || !g.va_pos_en || (!g.va_pos_ptr && g.va_pos_vbo == 0u) || count <= 0) return;
    const size_t idx_bytes = (type == GL_UNSIGNED_BYTE) ? 1u : ((type == GL_UNSIGNED_INT) ? 4u : 2u);
    const uint8_t* ibase = resolve_vbo_elem(indices, g.bound_ibo, 0u, idx_bytes, static_cast<size_t>(count) * idx_bytes);
    if (!ibase) return;
    auto get_idx = [&](GLsizei i) -> GLint {
        if (type == GL_UNSIGNED_BYTE) return static_cast<GLint>(ibase[i]) + g.base_vertex;
        if (type == GL_UNSIGNED_INT)  return static_cast<GLint>(reinterpret_cast<const uint32_t*>(ibase)[i]) + g.base_vertex;
        return static_cast<GLint>(reinterpret_cast<const uint16_t*>(ibase)[i]) + g.base_vertex;
    };
    if (mode == GL_POINTS) {
        for (GLsizei i = 0; i < count; ++i) submit_model_point(fetch_va_vert(get_idx(i)));
    } else if (mode == GL_LINES) {
        for (GLsizei i = 0; i + 1 < count; i += 2) submit_model_line(fetch_va_vert(get_idx(i)), fetch_va_vert(get_idx(i + 1)));
    } else if (mode == GL_LINE_STRIP || mode == GL_LINE_LOOP) {
        for (GLsizei i = 0; i + 1 < count; ++i) submit_model_line(fetch_va_vert(get_idx(i)), fetch_va_vert(get_idx(i + 1)));
        if (mode == GL_LINE_LOOP && count >= 2) submit_model_line(fetch_va_vert(get_idx(count - 1)), fetch_va_vert(get_idx(0)));
    } else if (mode == GL_TRIANGLES) {
        const Mat4& mvp = get_mvp();
        for (GLsizei i = 0; i + 2 < count; i += 3) {
            submit_xform_tri(xform_vert(mvp, fetch_va_vert(get_idx(i))),
                             xform_vert(mvp, fetch_va_vert(get_idx(i + 1))),
                             xform_vert(mvp, fetch_va_vert(get_idx(i + 2))));
        }
    } else if (mode == GL_TRIANGLE_STRIP) {
        if (count >= 3) {
            const Mat4& mvp = get_mvp();
            XformVert v0 = xform_vert(mvp, fetch_va_vert(get_idx(0)));
            XformVert v1 = xform_vert(mvp, fetch_va_vert(get_idx(1)));
            for (GLsizei i = 2; i < count; ++i) {
                const XformVert v2 = xform_vert(mvp, fetch_va_vert(get_idx(i)));
                if ((i & 1) == 0) submit_xform_tri(v0, v1, v2);
                else              submit_xform_tri(v1, v0, v2);
                v0 = v1; v1 = v2;
            }
        }
    } else if (mode == GL_TRIANGLE_FAN || mode == GL_POLYGON) {
        if (count >= 3) {
            const Mat4& mvp = get_mvp();
            const XformVert v0 = xform_vert(mvp, fetch_va_vert(get_idx(0)));
            XformVert prev = xform_vert(mvp, fetch_va_vert(get_idx(1)));
            for (GLsizei i = 2; i < count; ++i) {
                const XformVert cur = xform_vert(mvp, fetch_va_vert(get_idx(i)));
                submit_xform_tri(v0, prev, cur);
                prev = cur;
            }
        }
    } else if (mode == GL_QUADS) {
        const Mat4& mvp = get_mvp();
        for (GLsizei i = 0; i + 3 < count; i += 4) {
            const XformVert v0 = xform_vert(mvp, fetch_va_vert(get_idx(i)));
            const XformVert v1 = xform_vert(mvp, fetch_va_vert(get_idx(i + 1)));
            const XformVert v2 = xform_vert(mvp, fetch_va_vert(get_idx(i + 2)));
            const XformVert v3 = xform_vert(mvp, fetch_va_vert(get_idx(i + 3)));
            submit_xform_tri(v0, v1, v2);
            submit_xform_tri(v0, v2, v3);
        }
    }
}

void glDrawRangeElements(GLenum mode, GLuint start, GLuint end, GLsizei count, GLenum type, const void* indices) {
    if (end < start) return set_err(GL_INVALID_VALUE);
    glDrawElements(mode, count, type, indices);
}

// --- GL 1.4 & GL 1.5 Entry Points ---

void glSecondaryColor3f(GLfloat r, GLfloat g_c, GLfloat b) {
    if (core_rejects()) return;
    if (dl_compile_attr([=] { glSecondaryColor3f(r, g_c, b); })) return;
    GlContext& g = ctx();
    g.cur_sec_r = r, g.cur_sec_g = g_c, g.cur_sec_b = b;
}

void glSecondaryColor3fv(const GLfloat* v) {
    if (v) glSecondaryColor3f(v[0], v[1], v[2]);
}

void glSecondaryColorPointer(GLint size, GLenum type, GLsizei stride, const void* ptr) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    if (!array_args(kArrAll | kArrPacked, 3, 3, true, size, type, stride, ptr)) return;
    GlContext& g = ctx();
    g.va_sec_sz = size;
    g.va_sec_type = type;
    g.va_sec_stride = stride;
    g.va_sec_ptr = ptr;
    g.va_sec_vbo = g.bound_vbo;
}

void glFogCoordf(GLfloat coord) {
    if (core_rejects()) return;
    if (!dl_compile_attr([=] { glFogCoordf(coord); })) ctx().cur_fog_coord = coord;
}
void glFogCoordfv(const GLfloat* coord) {
    if (coord) glFogCoordf(*coord);
}
void glFogCoordPointer(GLenum type, GLsizei stride, const void* ptr) {
    if (core_rejects()) return;
    if (begin_reject()) return;
    if (!array_args(kArrFloats, 1, 1, false, 1, type, stride, ptr)) return;
    GlContext& g = ctx();
    g.va_fog_type = type;
    g.va_fog_stride = stride;
    g.va_fog_ptr = ptr;
    g.va_fog_vbo = g.bound_vbo;
}

void glMultiDrawArrays(GLenum mode, const GLint* first, const GLsizei* count, GLsizei drawcount) {
    if (!draw_mode_valid(mode)) { set_err(GL_INVALID_ENUM); return; }
    if (drawcount < 0) { set_err(GL_INVALID_VALUE); return; }
    if (!first || !count || drawcount == 0) return;
    for (GLsizei i = 0; i < drawcount; ++i) {
        if (count[i] < 0) { set_err(GL_INVALID_VALUE); return; }
    }
    for (GLsizei i = 0; i < drawcount; ++i) {
        if (count[i] <= 0) continue;
        set_draw_param(kDrawId, static_cast<uint32_t>(i));
        glDrawArrays(mode, first[i], count[i]);
    }
    set_draw_param(kDrawId, 0);
}

void glMultiDrawElements(GLenum mode, const GLsizei* count, GLenum type, const void* const* indices, GLsizei drawcount) {
    if (!draw_mode_valid(mode)) return set_err(GL_INVALID_ENUM);
    if (drawcount < 0) return set_err(GL_INVALID_VALUE);
    if (!count || !indices || drawcount == 0) return;
    for (GLsizei i = 0; i < drawcount; ++i)
        if (count[i] < 0) return set_err(GL_INVALID_VALUE);
    for (GLsizei i = 0; i < drawcount; ++i) {
        if (count[i] <= 0) continue;
        set_draw_param(kDrawId, static_cast<uint32_t>(i));
        glDrawElements(mode, count[i], type, indices[i]);
    }
    set_draw_param(kDrawId, 0);
}

void glPointParameterf(GLenum pname, GLfloat param) {
    state_changed(kSgRaster | kSgFf | kSgBuiltin);
    if (gl_compile([=] { glPointParameterf(pname, param); })) return;
    GlContext& g = ctx();
    if (pname == GL_POINT_SPRITE_COORD_ORIGIN) {
        if (param != static_cast<float>(GL_LOWER_LEFT) && param != static_cast<float>(GL_UPPER_LEFT)) return set_err(GL_INVALID_VALUE);
        g.sprite_lower_left = param == static_cast<float>(GL_LOWER_LEFT);
        return;
    }
    float* v = pname == GL_POINT_SIZE_MIN ? &g.point_size_min : pname == GL_POINT_SIZE_MAX ? &g.point_size_max
             : pname == GL_POINT_FADE_THRESHOLD_SIZE ? &g.point_fade_thresh : nullptr;
    if (!v) return set_err(GL_INVALID_ENUM);
    if (param < 0.0f) return set_err(GL_INVALID_VALUE);
    *v = param;
}

void glPointParameterfv(GLenum pname, const GLfloat* params) {
    state_changed(kSgRaster | kSgFf | kSgBuiltin);
    if (gl_compile_data(params, (pname == GL_POINT_DISTANCE_ATTENUATION ? 3u : 1u) * sizeof(GLfloat), [=](const void* d_) { glPointParameterfv(pname, static_cast<const GLfloat*>(d_)); })) return;
    if (!params) return;
    if (pname == GL_POINT_DISTANCE_ATTENUATION) {
        ctx().point_atten[0] = params[0];
        ctx().point_atten[1] = params[1];
        ctx().point_atten[2] = params[2];
    } else {
        glPointParameterf(pname, params[0]);
    }
}

GLboolean glIsBuffer(GLuint buffer) {
    if (begin_reject()) return GL_FALSE;
    const GlBuffer* bp = find_buf(ctx(), buffer);
    return (bp && bp->allocated && bp->bound && !bp->deleted) ? GL_TRUE : GL_FALSE;
}

void glGetBufferSubData(GLenum target, ptrdiff_t offset, ptrdiff_t size, void* data) {
    if (begin_reject()) return;
    uint32_t bid = 0;
    const GlBuffer* bp = target_buf(target, &bid);
    if (!bp) return;
    if (offset < 0 || size < 0 || static_cast<size_t>(offset) > bp->size ||
        static_cast<size_t>(size) > bp->size - static_cast<size_t>(offset))
        return set_err(GL_INVALID_VALUE);
    if (bp->locked()) return set_err(GL_INVALID_OPERATION);
    if (!data || !size || !bp->ptr) return;
    glsl_buffer_sync(bid);
    __builtin_memcpy(data, bp->ptr + static_cast<size_t>(offset), static_cast<size_t>(size));
}

void glGetBufferParameteriv(GLenum target, GLenum pname, GLint* params) {
    GLint64 v = 0;
    const ErrScope err;
    glGetBufferParameteri64v(target, pname, &v);
    if (params && err.ok()) *params = v > 0x7fffffff ? 0x7fffffff : static_cast<GLint>(v);
}

void glGetBufferParameteri64v(GLenum target, GLenum pname, GLint64* params) {
    if (begin_reject()) return;
    if (!params) return;
    const GlBuffer* bp = target_buf(target);
    if (!bp) return;
    // Access of glMapBuffer mappings; glMapBufferRange ones report the one their bits allow
    const GLbitfield rw = bp->map_access & (GL_MAP_READ_BIT | GL_MAP_WRITE_BIT);
    switch (pname) {
    case GL_BUFFER_SIZE:         *params = static_cast<GLint64>(bp->size); break;
    case GL_BUFFER_USAGE:        *params = static_cast<GLint>(bp->usage ? bp->usage : GL_STATIC_DRAW); break;
    case GL_BUFFER_MAPPED:       *params = bp->mapped; break;
    case GL_BUFFER_ACCESS:       *params = static_cast<GLint>(rw == GL_MAP_READ_BIT ? GL_READ_ONLY
                                                              : rw == GL_MAP_WRITE_BIT ? GL_WRITE_ONLY : GL_READ_WRITE); break;
    case GL_BUFFER_ACCESS_FLAGS: *params = static_cast<GLint>(bp->map_access); break;
    case GL_BUFFER_MAP_OFFSET:   *params = static_cast<GLint64>(bp->map_off); break;
    case GL_BUFFER_MAP_LENGTH:   *params = static_cast<GLint64>(bp->map_len); break;
    case GL_BUFFER_IMMUTABLE_STORAGE: *params = bp->immutable; break;
    case GL_BUFFER_STORAGE_FLAGS: *params = bp->storage; break;
    default:                     set_err(GL_INVALID_ENUM); break;
    }
}

void glGetBufferPointerv(GLenum target, GLenum pname, GLvoid** params) {
    if (!params) return;
    if (pname != GL_BUFFER_MAP_POINTER) return set_err(GL_INVALID_ENUM);
    const GlBuffer* bp = target_buf(target);
    if (bp) *params = bp->mapped && bp->ptr ? bp->ptr + bp->map_off : nullptr;
}

bool glint::query_cmd(abi::GpuCmdOp op, uint32_t id, uint32_t type, uint32_t flags) {
    const bool begin = op == abi::GpuCmdOp::kPipeQueryBegin;
    cs_reserve(begin ? 16u : 8u);
    cs_push(abi::gpu_cmd_hdr(op, begin ? 4u : 2u));
    cs_push(id);
    if (begin) cs_push(type), cs_push(flags);
    return true;
}

static QueryPoll query_read(uint32_t id, uint64_t& v) {
    constexpr uint32_t kResOff = 128u;
    GlContext& g = ctx();
    flush_cs();
    abi::DrmReq r{};
    r.op = static_cast<uint32_t>(abi::DrmOp::kPipeQuery);
    r.handle = id;
    r.cs_shm_id = static_cast<uint32_t>(g.shm_id), r.cs_shm_off = kResOff;
    abi::DrmResp resp{};
    if (!drm_call(r, &resp)) return QueryPoll::kLost;
    const auto* p = reinterpret_cast<const uint8_t*>(g.shm_buf) + kResOff;
    const uint32_t state = abi::rd_le32(p + 4);
    if (state != abi::kPipeQueryReady) return state ? QueryPoll::kLost : QueryPoll::kPending;
    v = abi::rd_le32(p + 8) | uint64_t{abi::rd_le32(p + 12)} << 32;
    return QueryPoll::kReady;
}

// Waits here and not in the server: the kernel ends a server call after 5 s, which a legal draw may exceed
QueryPoll glint::query_poll(uint32_t id, bool wait, uint64_t& v) {
    QueryPoll p = query_read(id, v);
    if (!wait || p != QueryPoll::kPending) return p;
    for (PollWait w; p == QueryPoll::kPending; p = query_read(id, v)) w.pause();
    return p;
}

void glint::query_pause(bool pause) {
    GlContext& g = ctx();
    for (uint32_t t = 0; t < abi::kPipeQueryTypes; ++t) {
        const uint32_t id = t == kQuerySamples || t >= abi::kPipeQueryStatFirst ? g.active_query[t] : 0u;
        const GlQuery* q = find_query(g, id);
        if (!q || !q->on_server) continue;
        if (pause) query_cmd(abi::GpuCmdOp::kPipeQueryEnd, id);
        else query_cmd(abi::GpuCmdOp::kPipeQueryBegin, id, t, abi::kPipeQueryResume);
    }
}

uint32_t glint::stat_target(GLenum target) {
    using QT = abi::PipeQueryType;
    QT t;
    bool stage = true;
    switch (target) {
    case GL_VERTICES_SUBMITTED:                 t = QT::kIaVertices; break;
    case GL_PRIMITIVES_SUBMITTED:               t = QT::kIaPrims; break;
    case GL_VERTEX_SHADER_INVOCATIONS:          t = QT::kVsInvocations; break;
    case GL_TESS_CONTROL_SHADER_PATCHES:        t = QT::kTcsPatches, stage = tess_ok(); break;
    case GL_TESS_EVALUATION_SHADER_INVOCATIONS: t = QT::kTesInvocations, stage = tess_ok(); break;
    case GL_GEOMETRY_SHADER_INVOCATIONS:        t = QT::kGsInvocations, stage = gs_ok(); break;
    case GL_GEOMETRY_SHADER_PRIMITIVES_EMITTED: t = QT::kGsPrims, stage = gs_ok(); break;
    case GL_FRAGMENT_SHADER_INVOCATIONS:        t = QT::kFsInvocations; break;
    case GL_COMPUTE_SHADER_INVOCATIONS:         t = QT::kCsInvocations, stage = compute_ok(); break;
    case GL_CLIPPING_INPUT_PRIMITIVES:          t = QT::kClipInvocations; break;
    case GL_CLIPPING_OUTPUT_PRIMITIVES:         t = QT::kClipPrims; break;
    default:                                    return kNoQueryTarget;
    }
    return stage && stats_ok() ? static_cast<uint32_t>(t) : kNoQueryTarget;
}

// Query objects (GL 2.1 section 4.1.7, EXT_timer_query): names from GenQueries become objects at their first
// BeginQuery, which fixes their target.
static void end_query(GlQuery& q) {
    flush_tris();
    uint32_t& id = *query_slot(q.target, q.stream);
    q.active = false;
    if (query_target(q.target) == kNoQueryTarget) q.result = xfb_count(q.target, q.stream) - q.result, q.pending = q.gpu_part, xfb_count_close();
    else q.pending = q.on_server && query_cmd(abi::GpuCmdOp::kPipeQueryEnd, id);
    id = 0u;
}

void glGenQueries(GLsizei n, GLuint* ids) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (!ids) return;
    GLsizei out = 0;
    for (size_t i = 0; i < g.queries.count && out < n; ++i)
        if (!g.queries[i].allocated) g.queries[i] = GlQuery{}, g.queries[i].allocated = true, ids[out++] = static_cast<GLuint>(i + 1u);
    while (out < n) {
        const size_t idx = g.queries.count;
        if (!g.queries.resize(idx + 1u)) return set_err(GL_OUT_OF_MEMORY);
        g.queries[idx].allocated = true;
        ids[out++] = static_cast<GLuint>(idx + 1u);
    }
}

void glDeleteQueries(GLsizei n, const GLuint* ids) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    if (n < 0) return set_err(GL_INVALID_VALUE);
    if (!ids) return;
    for (GLsizei i = 0; i < n; ++i) {
        GlQuery* q = find_query(g, ids[i]);
        if (!q || !q->allocated) continue;
        if (q->active) end_query(*q); // the name becomes unused at once
        if (q->on_server) query_cmd(abi::GpuCmdOp::kPipeQueryDestroy, ids[i]);
        xfb_query_drop(ids[i]);
        label_drop(GL_QUERY, ids[i]);
        *q = GlQuery{};
    }
}

GLboolean glIsQuery(GLuint id) {
    if (begin_reject()) return GL_FALSE;
    GlContext& g = ctx();
    const GlQuery* q = find_query(g, id);
    return q && q->created ? GL_TRUE : GL_FALSE;
}

void glBeginQuery(GLenum target, GLuint id) {
    if (gl_compile([=] { glBeginQuery(target, id); })) return;
    query_start(target, 0u, id);
}
void glint::query_start(GLenum target, uint32_t stream, GLuint id) {
    GlContext& g = ctx();
    uint32_t* cur = query_slot(target, stream);
    if (!cur) return set_err(GL_INVALID_ENUM);
    if (id == 0u || *cur || id == g.cond_query) return set_err(GL_INVALID_OPERATION);
    if (g.core && !(find_query(g, id) && find_query(g, id)->allocated)) return set_err(GL_INVALID_OPERATION);
    // Names never generated are accepted (compatibility profile)
    if (id > g.queries.count && !g.queries.resize(id)) return set_err(GL_OUT_OF_MEMORY);
    GlQuery& q = g.queries[id - 1u];
    // An object keeps its target; one active as another target cannot begin again
    if (q.active || (q.created && q.target != target)) return set_err(GL_INVALID_OPERATION);
    flush_tris(); // earlier geometry is not counted
    q.allocated = q.created = q.active = true;
    q.pending = q.gpu_part = false, q.result = 0u, q.target = target, q.stream = stream;
    *cur = id;
    const uint32_t t = query_target(target);
    xfb_query_drop(id);
    if (t == kNoQueryTarget) xfb_count_close(), q.result = xfb_count(target, stream); // counted on the CPU, the difference is the result
    else if (query_bits(target)) q.on_server = query_cmd(abi::GpuCmdOp::kPipeQueryBegin, id, t);
}

void glQueryCounter(GLuint id, GLenum target) {
    if (gl_compile([=] { glQueryCounter(id, target); })) return;
    GlContext& g = ctx();
    if (target != GL_TIMESTAMP || !query_timer_bits()) return set_err(GL_INVALID_ENUM);
    GlQuery* q = find_query(g, id);
    if (!q || !q->allocated || q->active || (q->created && q->target != target)) return set_err(GL_INVALID_OPERATION);
    flush_tris();
    q->created = true, q->target = target, q->result = 0u;
    q->on_server = query_cmd(abi::GpuCmdOp::kPipeQueryBegin, id, kQueryStamp);
    q->pending = q->on_server && query_cmd(abi::GpuCmdOp::kPipeQueryEnd, id);
}

void glEndQuery(GLenum target) {
    if (gl_compile([=] { glEndQuery(target); })) return;
    query_stop(target, 0u);
}
void glint::query_stop(GLenum target, uint32_t stream) {
    GlContext& g = ctx();
    const uint32_t* cur = query_slot(target, stream);
    if (!cur) return set_err(GL_INVALID_ENUM);
    GlQuery* q = find_query(g, *cur);
    if (!q || q->target != target) return set_err(GL_INVALID_OPERATION); // both occlusion targets share a slot
    end_query(*q);
}

namespace {

// Ended query result; only QUERY_RESULT waits. False also for a QUERY_RESULT_NO_WAIT that is not available
bool query_value(GLuint id, GLenum pname, uint64_t& v) {
    if (begin_reject()) return ctx().lost && pname == GL_QUERY_RESULT_AVAILABLE && (v = GL_TRUE); // ends polling
    GlContext& g = ctx();
    GlQuery* q = find_query(g, id);
    if (!q || !q->created || q->active) return set_err(GL_INVALID_OPERATION), false;
    if (pname == GL_QUERY_TARGET) return v = q->target, true;
    if (pname != GL_QUERY_RESULT && pname != GL_QUERY_RESULT_AVAILABLE && pname != GL_QUERY_RESULT_NO_WAIT) return set_err(GL_INVALID_ENUM), false;
    if (q->pending) {
        uint64_t r = 0u;
        const bool wait = pname == GL_QUERY_RESULT;
        if (query_target(q->target) == kNoQueryTarget && q->target != GL_TIMESTAMP) {
            q->pending = !xfb_query_result(id, wait, q->result);
        } else {
            const QueryPoll p = query_poll(id, wait, r);
            if (p == QueryPoll::kReady) q->result = r;
            q->pending = p == QueryPoll::kPending;
        }
    }
    const uint64_t n = any_samples(q->target) || overflow_target(q->target) ? q->result != 0u : q->result;
    v = pname != GL_QUERY_RESULT_AVAILABLE ? n : (q->pending ? GL_FALSE : GL_TRUE);
    return pname != GL_QUERY_RESULT_NO_WAIT || !q->pending;
}

// To client memory, or at that offset in the buffer of GL_QUERY_BUFFER
template <typename T> void query_get(GLuint id, GLenum pname, T* params, uint64_t max) {
    GlContext& g = ctx();
    GlBuffer* b = g.bound_query_buf ? find_buf(g, g.bound_query_buf) : nullptr;
    const uintptr_t off = reinterpret_cast<uintptr_t>(params);
    if (b && (b->locked() || off > b->size || sizeof(T) > b->size - off)) return set_err(GL_INVALID_OPERATION);
    uint64_t v;
    if (!query_value(id, pname, v)) return;
    const T r = static_cast<T>(v < max ? v : max);
    if (b) {
        glsl_buffer_sync(g.bound_query_buf);
        __builtin_memcpy(b->ptr + off, &r, sizeof(T));
        glsl_buffer_changed(g.bound_query_buf, off, sizeof(T));
    } else if (params) {
        *params = r;
    }
}

} // namespace

// Conditional rendering (GL 3.0 section 2.14): the NO_WAIT modes draw while the result is not known
void glBeginConditionalRender(GLuint id, GLenum mode) {
    if (gl_compile([=] { glBeginConditionalRender(id, mode); })) return;
    GlContext& g = ctx();
    if (mode < GL_QUERY_WAIT || mode > GL_QUERY_BY_REGION_NO_WAIT_INVERTED) return set_err(GL_INVALID_ENUM);
    const bool inverted = mode >= GL_QUERY_WAIT_INVERTED;
    if (inverted) mode -= GL_QUERY_WAIT_INVERTED - GL_QUERY_WAIT;
    const GlQuery* q = find_query(g, id);
    if (g.cond_query) return set_err(GL_INVALID_OPERATION);
    if (!q || !q->created) return set_err(GL_INVALID_VALUE);
    uint64_t known = GL_TRUE, result = 0u;
    const bool wait = mode == GL_QUERY_WAIT || mode == GL_QUERY_BY_REGION_WAIT;
    if (q->active || (query_target(q->target) != kQuerySamples && !overflow_target(q->target))) return set_err(GL_INVALID_OPERATION);
    flush_tris();
    if (!wait && !query_value(id, GL_QUERY_RESULT_AVAILABLE, known)) return;
    if (known && !query_value(id, GL_QUERY_RESULT, result)) return;
    g.cond_query = id, g.cond_discard = known && (result != 0u) == inverted;
}

void glEndConditionalRender() {
    if (gl_compile([] { glEndConditionalRender(); })) return;
    GlContext& g = ctx();
    if (!g.cond_query) return set_err(GL_INVALID_OPERATION);
    flush_tris();
    g.cond_query = 0u, g.cond_discard = false;
}

void glGetQueryObjectiv(GLuint id, GLenum pname, GLint* params) { query_get(id, pname, params, 0x7fffffffu); }
void glGetQueryObjectuiv(GLuint id, GLenum pname, GLuint* params) { query_get(id, pname, params, 0xffffffffu); }
void glGetQueryObjecti64vEXT(GLuint id, GLenum pname, GLint64EXT* params) { query_get(id, pname, params, 0x7fffffffffffffffu); }
void glGetQueryObjectui64vEXT(GLuint id, GLenum pname, GLuint64EXT* params) { query_get(id, pname, params, ~uint64_t{0}); }

void glGetQueryObjecti64v(GLuint id, GLenum pname, GLint64* params) { glGetQueryObjecti64vEXT(id, pname, params); }
void glGetQueryObjectui64v(GLuint id, GLenum pname, GLuint64* params) { glGetQueryObjectui64vEXT(id, pname, params); }

// GL_ARB_polygon_offset_clamp
void glPolygonOffsetClamp(GLfloat factor, GLfloat units, GLfloat clamp) {
    state_changed(kSgRaster);
    if (gl_compile([=] { glPolygonOffsetClamp(factor, units, clamp); })) return;
    GlContext& g = ctx();
    g.poly_offset_factor = factor, g.poly_offset_units = units, g.poly_offset_clamp = clamp;
}
void glPolygonOffsetClampEXT(GLfloat factor, GLfloat units, GLfloat clamp) { glPolygonOffsetClamp(factor, units, clamp); }
void glPolygonOffset(GLfloat factor, GLfloat units) { glPolygonOffsetClamp(factor, units, 0.0f); }

namespace {
// Colour buffer selection: GL_NONE or a colour attachment on framebuffer objects, front / back on the window
bool color_buffer_ok(GLenum mode, bool fbo) {
    if (mode == GL_NONE) return true;
    if (mode >= GL_COLOR_ATTACHMENT0 && mode < GL_COLOR_ATTACHMENT0 + 32) { // the tokens OpenGL 4.5 defines
        if (fbo && mode - GL_COLOR_ATTACHMENT0 < max_draw_buffers(ctx())) return true;
        set_err(GL_INVALID_OPERATION);
        return false;
    }
    const bool win = mode == GL_FRONT || mode == GL_BACK || mode == GL_LEFT || mode == GL_FRONT_LEFT ||
                     mode == GL_BACK_LEFT || mode == GL_FRONT_AND_BACK;
    if (win && !fbo) return true;
    // Right (stereo) and auxiliary buffers name buffers a mono window without aux buffers lacks
    const bool absent = mode == GL_RIGHT || mode == GL_FRONT_RIGHT || mode == GL_BACK_RIGHT ||
                        (mode >= GL_AUX0 && mode < GL_AUX0 + 4u);
    set_err(win || absent ? GL_INVALID_OPERATION : GL_INVALID_ENUM);
    return false;
}
} // namespace

namespace {
// Draw buffers of the bound draw framebuffer; the rest become GL_NONE
void set_draw_buffers(GlContext& g, GlFbo* f, const GLenum* bufs, uint32_t n) {
    flush_tris();
    GLenum* d = f ? f->draw_bufs : g.draw_bufs;
    for (uint32_t i = 0; i < kMaxDrawBuffers; ++i) d[i] = i < n ? bufs[i] : GL_NONE;
    if (f) {
        fb_update();
    } else {
        g.front_drawn |= draws_front(g);
        g.state_dirty = true;
        fb_color_write();
    }
}
} // namespace

void glDrawBuffer(GLenum mode) {
    state_changed(kSgFrag);
    if (gl_compile([=] { glDrawBuffer(mode); })) return;
    GlContext& g = ctx();
    GlFbo* f = find_fbo(g, g.bound_fbo);
    if (!color_buffer_ok(mode, f != nullptr)) return;
    const GLenum bufs[1] = {mode};
    set_draw_buffers(g, f, bufs, 1u);
}

// Draw buffer list (GL 2.1 section 4.2.1): fragment colour i goes to bufs[i], gl_FragColor to all of them
void glDrawBuffers(GLsizei n, const GLenum* bufs) {
    state_changed(kSgFrag);
    if (gl_compile_data(bufs, (n > 0 ? static_cast<size_t>(n) : 0u) * sizeof(GLenum), [=](const void* d_) { glDrawBuffers(n, static_cast<const GLenum*>(d_)); })) return;
    GlContext& g = ctx();
    if (n < 0 || static_cast<uint32_t>(n) > max_draw_buffers(g)) return set_err(GL_INVALID_VALUE);
    if (n && !bufs) return;
    GlFbo* f = find_fbo(g, g.bound_fbo);
    for (GLsizei i = 0; i < n; ++i) {
        const GLenum b = bufs[i];
        if (b == GL_BACK && es31_ok()) { // the left one
            if (f || n != 1) return set_err(GL_INVALID_OPERATION);
            break;
        }
        // Buffers that name several colour buffers are not accepted, nor one buffer twice
        if (b == GL_FRONT || b == GL_BACK || b == GL_LEFT || b == GL_RIGHT || b == GL_FRONT_AND_BACK)
            return set_err(GL_INVALID_ENUM);
        if (!color_buffer_ok(b, f != nullptr)) return;
        for (GLsizei k = 0; k < i; ++k)
            if (b != GL_NONE && bufs[k] == b) return set_err(GL_INVALID_OPERATION);
    }
    set_draw_buffers(g, f, bufs, static_cast<uint32_t>(n));
}

void glReadBuffer(GLenum mode) {
    if (gl_compile([=] { glReadBuffer(mode); })) return;
    GlContext& g = ctx();
    GlFbo* f = find_fbo(g, g.read_fbo);
    if (!color_buffer_ok(mode, f != nullptr)) return;
    if (f) {
        f->read_buf = mode;
        fb_update();
    } else {
        g.read_buffer = mode;
    }
}

// The word before the data is the address of the allocation
uint8_t* glint::buffer_alloc(size_t bytes) {
    constexpr size_t kHead = sizeof(void*) + kMapAlign - 1u;
    if (bytes > ~size_t{0} - kHead) return nullptr;
    auto* raw = static_cast<uint8_t*>(usr::malloc(bytes + kHead));
    if (!raw) return nullptr;
    auto* p = reinterpret_cast<uint8_t*>((reinterpret_cast<uintptr_t>(raw) + kHead) & ~uintptr_t{kMapAlign - 1u});
    __builtin_memcpy(p - sizeof(void*), &raw, sizeof(void*));
    return p;
}

void glint::buffer_release(uint8_t* p) {
    void* raw = nullptr;
    if (p) __builtin_memcpy(&raw, p - sizeof(void*), sizeof(void*));
    usr::free(raw);
}

void glint::buffer_free(uint32_t id) {
    GlBuffer* b = find_buf(ctx(), id);
    if (!b) return;
    glsl_buffer_deleted(id);
    buffer_release(b->ptr), usr::free(b->seen);
    *b = GlBuffer{};
    ctx().buf_names.remove(id);
}

void glint::tex_gen_mips(GlTexture& t) {
    state_changed(kSgTexObj);
    GlContext& g = ctx();
    if (comp_find(t, 0u, t.target == GL_TEXTURE_CUBE_MAP ? 0u : kCubeFaces)) {
        comp_gen_mips(t);
        g.state_dirty = true;
        return;
    }
    // Generated levels replace compressed images of an earlier format
    const uint32_t lo = t.base_level > 0 ? static_cast<uint32_t>(t.base_level) : 0u;
    for (uint32_t l = lo + 1u; l < abi::kMaxTexLevels && (t.max_level < 0 || l <= static_cast<uint32_t>(t.max_level)); ++l)
        for (uint32_t f = 0; f <= kCubeFaces; ++f) comp_drop(t.serial, l, f);
    t.has_mips = true;
    if (!t.gem_handle) { // only the triangle commands need the plain BO
        if (g.glsl && t.pipe_handle && (t.pipe_defined & 1u)) glsl_tex_gen_mips(t);
        g.state_dirty = true;
        return;
    }
    cs_reserve(8u);
    cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::kTexGenMips, 2u));
    cs_push(t.gem_handle);
    // The typed copy reduces its own levels when its base level is current
    if (g.glsl && t.pipe_handle && (t.pipe_defined & 1u) && !(t.pipe_stale & kPipeStaleBase)) glsl_tex_gen_mips(t);
    else t.pipe_stale |= kPipeStaleMips;
    g.state_dirty = true;
}

void glGenerateMipmap(GLenum target) {
    state_changed(kSgTexObj);
    if (begin_reject()) return;
    if (tex_img_tgt(target) == kTgtCount || target == GL_TEXTURE_RECTANGLE) return set_err(GL_INVALID_ENUM);
    GlContext& g = ctx();
    if (!g.ready) return;
    GlTexture* tp = find_tex(g, g.tex_units[g.active_tex_unit].bound[tex_tgt(target)]);
    if (tp && (fmt_is_int(color_fmt(tp->ifmt)) || tp->base_fmt == GL_DEPTH_STENCIL || tp->base_fmt == GL_STENCIL_INDEX)) // do not filter, as in Mesa
        return set_err(GL_INVALID_OPERATION);
    // Cube maps: per face, from a cube complete base level (ARB_framebuffer_object)
    if (target == GL_TEXTURE_CUBE_MAP) {
        if (!tp || !(tp->pipe_defined & 1u)) return set_err(GL_INVALID_OPERATION);
        flush_tris();
        tex_resolve(*tp);
        tex_gen_mips(*tp);
        return tex_changed(*tp);
    }
    if (!tp || (!tp->gem_handle && !(g.glsl && tp->pipe_handle)) ||
        (tp->width <= 1u && tp->height <= 1u && tp->depth <= 1u))
        return;
    flush_tris();
    tex_resolve(*tp);
    tex_gen_mips(*tp);
    tex_changed(*tp);
}

// Reloads the pipe copy from the texture BO after GPU-side copies or mip generation.
void glint::tex_pipe_refresh(GlTexture& t) {
    state_changed(kSgTexObj);
    GlContext& g = ctx();
    const uint8_t stale = t.pipe_stale;
    t.pipe_stale = 0u;
    if (!g.glsl || !g.shm_buf || !t.gem_handle || !t.pipe_handle) return;
    if ((t.gem_stale || !(stale & kPipeStaleBase)) && (t.pipe_defined & 1u)) {
        if (stale & kPipeStaleMips) glsl_tex_gen_mips(t);
        return;
    }
    flush_tris();
    flush_cs();
    const uint32_t w0 = t.width, h0 = t.height;
    auto* cur = static_cast<uint32_t*>(usr::malloc(static_cast<size_t>(w0) * h0 * 4u));
    if (!cur) { set_err(GL_OUT_OF_MEMORY); return; }
    RectReader rd(t.gem_handle, 0u, 0u, 0u, w0, h0);
    for (ReadTile tile; rd.next(tile);)
        for (uint32_t r = 0u; r < tile.h; ++r)
            __builtin_memcpy(cur + static_cast<size_t>(tile.y + r) * w0 + tile.x, tile.row(r), size_t{tile.w} * 4u);
    if (stale & kPipeStaleBase) glsl_tex_image(t, 0u, 0u, 0u, w0, h0, w0, GL_BGRA, GL_UNSIGNED_BYTE, cur, false, false);
    if (!(stale & kPipeStaleMips)) { usr::free(cur); return; }
    // The pipe copy carries the full chain; rebuild it from the base level with the same 2x2 box filter.
    uint32_t cw = w0, ch = h0;
    for (uint32_t lvl = 1u; (cw > 1u || ch > 1u) && lvl < t.pipe_levels; ++lvl) {
        const uint32_t nw = (cw > 1u) ? (cw >> 1) : 1u;
        const uint32_t nh = (ch > 1u) ? (ch >> 1) : 1u;
        auto* nxt = static_cast<uint32_t*>(usr::malloc(static_cast<size_t>(nw) * nh * 4u));
        if (!nxt) break;
        for (uint32_t y = 0u; y < nh; ++y) {
            const uint32_t sy0 = (y * 2u < ch) ? (y * 2u) : (ch - 1u);
            const uint32_t sy1 = (sy0 + 1u < ch) ? (sy0 + 1u) : sy0;
            for (uint32_t x = 0u; x < nw; ++x) {
                const uint32_t sx0 = (x * 2u < cw) ? (x * 2u) : (cw - 1u);
                const uint32_t sx1 = (sx0 + 1u < cw) ? (sx0 + 1u) : sx0;
                const uint32_t p[4] = {cur[static_cast<size_t>(sy0) * cw + sx0], cur[static_cast<size_t>(sy0) * cw + sx1],
                                       cur[static_cast<size_t>(sy1) * cw + sx0], cur[static_cast<size_t>(sy1) * cw + sx1]};
                uint32_t out = 0u;
                for (uint32_t sh = 0u; sh < 32u; sh += 8u) {
                    const uint32_t sum = ((p[0] >> sh) & 0xFFu) + ((p[1] >> sh) & 0xFFu) +
                                         ((p[2] >> sh) & 0xFFu) + ((p[3] >> sh) & 0xFFu) + 2u;
                    out |= ((sum >> 2) & 0xFFu) << sh;
                }
                nxt[static_cast<size_t>(y) * nw + x] = out;
            }
        }
        glsl_tex_image(t, lvl, 0u, 0u, nw, nh, nw, GL_BGRA, GL_UNSIGNED_BYTE, nxt, true, false);
        usr::free(cur);
        cur = nxt;
        cw = nw;
        ch = nh;
    }
    usr::free(cur);
}

static void copy_tex_sub_pipe2d(uint32_t k, uint32_t face, GLint level, GLint xoffset, GLint yoffset, GLint x, GLint y,
                                GLsizei width, GLsizei height) {
    GlTexture* tp = pipe2d_sub_args(k, face, level, xoffset, yoffset, width, height);
    if (!tp) return;
    if (comp_find(*tp, static_cast<uint32_t>(level), face))
        return comp_copy_sub_image(*tp, k, face, static_cast<uint32_t>(level), xoffset, yoffset, 0, x, y, width, height);
    copy_to_pipe(*tp, static_cast<uint32_t>(level), face < kCubeFaces ? face : 0u, xoffset, yoffset, x, y, width, height);
    if (level == 0 && tp->auto_mips && k != kTgtRect) tex_gen_mips(*tp);
}

void glCopyTexSubImage2D(GLenum target, GLint level, GLint xoffset, GLint yoffset,
                         GLint x, GLint y, GLsizei width, GLsizei height) {
    state_changed(kSgTexObj);
    if (gl_compile([=] { glCopyTexSubImage2D(target, level, xoffset, yoffset, x, y, width, height); })) return;
    if (uint32_t k, face; pipe2d_target(target, k, face)) return copy_tex_sub_pipe2d(k, face, level, xoffset, yoffset, x, y, width, height);
    if (target == GL_TEXTURE_1D_ARRAY) return copy_sub_1d_array(level, xoffset, yoffset, x, y, width, height);
    if (target != GL_TEXTURE_2D) return set_err(GL_INVALID_ENUM);
    copy_tex_sub_12(target, level, xoffset, yoffset, x, y, width, height);
}

void glint::copy_tex_sub_12(GLenum target, GLint level, GLint xoffset, GLint yoffset, GLint x, GLint y, GLsizei width,
                            GLsizei height) {
    GlContext& g = ctx();
    if (!old_3d(g)) return copy_tex_sub_pipe2d(tex_tgt(target), kCubeFaces, level, xoffset, yoffset, x, y, width, height);
    GlTexture* tp = sub_rect_tex(target, level, xoffset, yoffset, width, height);
    if (!tp || tp->gem_handle == 0u || !fb_read_pixels_ok() || !width || !height) return;
    if (comp_find(*tp, static_cast<uint32_t>(level), kCubeFaces))
        return comp_copy_sub_image(*tp, kTgt2D, kCubeFaces, static_cast<uint32_t>(level), xoffset, yoffset, 0, x, y, width,
                                   height);
    flush_tris();
    tex_resolve(*tp);
    if (depth_base(tp->base_fmt)) return copy_depth_12(*tp, static_cast<uint32_t>(level), xoffset, yoffset, x, y,
                                                       width, height);
    if (!read_class_ok(color_fmt(tp->ifmt))) return;

    // Level 0 copies stay on the GPU: the read framebuffer rect goes straight into the texture BO.
    const uint32_t fb_w = fb_read_width(g), fb_h = fb_read_height(g);
    const uint32_t tw = tp->width, th = tp->height;
    if (level == 0 && g.ready && fmt_renderable(color_fmt(tp->ifmt)) && x >= 0 && y >= 0 && static_cast<uint32_t>(x) <= fb_w &&
        static_cast<uint32_t>(width) <= fb_w - static_cast<uint32_t>(x) && static_cast<uint32_t>(y) <= fb_h &&
        static_cast<uint32_t>(height) <= fb_h - static_cast<uint32_t>(y) && static_cast<uint32_t>(xoffset) <= tw &&
        static_cast<uint32_t>(width) <= tw - static_cast<uint32_t>(xoffset) && static_cast<uint32_t>(yoffset) <= th &&
        static_cast<uint32_t>(height) <= th - static_cast<uint32_t>(yoffset)) {
        const uint32_t col_bo = fb_read_color(g);
        if (!col_bo) return set_err(GL_INVALID_OPERATION);
        // The fixed-function copy takes plain surfaces only
        const bool typed = tp->pipe_fmt != kColorFmt || (g.read_fbo && g.rfb.color_fmt != kColorFmt);
        if (tp->pipe_handle && typed) {
            if (tp->pipe_stale) tex_pipe_refresh(*tp);
            // Bottom-up GL rows of the read buffer to the texture's bottom-up rows
            const int32_t d[4] = {xoffset, yoffset, xoffset + width, yoffset + height};
            const int32_t top = static_cast<int32_t>(fb_h);
            const bool up = read_up(g);
            const int32_t s[4] = {x, up ? y : top - y, x + width, up ? y + height : top - (y + height)};
            const GlImagePlace src = fb_color_place(g);
            const uint32_t clip[4] = {0u, 0u, tw, th};
            glsl_blit(tp->pipe_handle, tp->view_level, src.handle, src.level, d, s, clip, abi::kPipeBlitColor, false, tp->view_layer, src.layer,
                      raw_view(tex_view_fmt(*tp), tp->pipe_fmt), g.read_fbo ? raw_view(src.view, g.rfb.color_fmt) : abi::PipeFmt::kNone);
            tp->pipe_defined |= 1u;
            tp->gem_stale = true;
            if (tp->auto_mips) tex_gen_mips(*tp);
            g.state_dirty = true;
            tex_changed(*tp);
            return;
        }
        cs_reserve(44u);
        cs_push(abi::gpu_cmd_hdr(abi::GpuCmdOp::kTexCopy, 11u));
        cs_push(tp->gem_handle);
        cs_push(0u);
        cs_push(static_cast<uint32_t>(xoffset));
        cs_push(static_cast<uint32_t>(yoffset));
        cs_push(col_bo != 0u ? col_bo : abi::kDrmHandleScanout);
        cs_push(static_cast<uint32_t>(x));
        cs_push(fb_h - static_cast<uint32_t>(y + height));
        cs_push(static_cast<uint32_t>(width));
        cs_push(static_cast<uint32_t>(height));
        cs_push(abi::kTexCopyFlipY | uint32_t{tex_copy_base(tp->base_fmt)} << abi::kTexCopyBaseShift);
        tp->pipe_stale |= kPipeStaleBase;
        if (tp->auto_mips) tex_gen_mips(*tp);
        g.state_dirty = true;
        tex_changed(*tp);
        return;
    }

    GLenum format, type;
    copy_transfer(color_fmt(tp->ifmt), format, type);
    const size_t nbytes = static_cast<size_t>(width) * static_cast<size_t>(height) * px_bytes(format, type);
    auto* tmp = static_cast<uint8_t*>(usr::malloc(nbytes));
    if (!tmp) { set_err(GL_OUT_OF_MEMORY); return; }

    // Temporarily save pack/unpack pixel store so glReadPixels + upload use tight packing
    const uint32_t pa = g.pack_align, pr = g.pack_row_len, px = g.pack_skip_px, py = g.pack_skip_rows;
    const GLenum clamp = g.clamp_color[2]; // glReadPixels alone clamps
    g.pack_align = 1u; g.pack_row_len = 0u; g.pack_skip_px = 0u; g.pack_skip_rows = 0u; g.clamp_color[2] = GL_FALSE;
    read_pixels(x, y, width, height, format, type, tmp);
    g.clamp_color[2] = clamp; g.pack_align = pa; g.pack_row_len = pr; g.pack_skip_px = px; g.pack_skip_rows = py;

    if (level <= 4) {
        upload_tex_subrect(tp->gem_handle, static_cast<uint32_t>(level), tp->tex_fmt, tp->base_fmt,
                           static_cast<uint32_t>(xoffset), static_cast<uint32_t>(yoffset),
                           static_cast<uint32_t>(width), static_cast<uint32_t>(height),
                           format, type, tmp, false);
    }
    glsl_tex_image(*tp, static_cast<uint32_t>(level), static_cast<uint32_t>(xoffset),
                   static_cast<uint32_t>(yoffset), static_cast<uint32_t>(width),
                   static_cast<uint32_t>(height), static_cast<uint32_t>(width),
                   format, type, tmp, false, false);
    usr::free(tmp);
    if (level == 0 && tp->auto_mips) tex_gen_mips(*tp);
    tex_changed(*tp);
}

// Copies a framebuffer rectangle to the raster position (section 4.3.3); the pixel transfer operations
// apply once, when the read pixels are drawn.
void glCopyPixels(GLint x, GLint y, GLsizei w, GLsizei h, GLenum type) {
    if (core_rejects()) return;
    if (gl_compile([=] { glCopyPixels(x, y, w, h, type); })) return;
    GlContext& g = ctx();
    if (w < 0 || h < 0) { set_err(GL_INVALID_VALUE); return; }
    const GLenum format = type == GL_COLOR ? GL_RGBA : type == GL_DEPTH ? GL_DEPTH_COMPONENT
                        : type == GL_STENCIL ? GL_STENCIL_INDEX
                        : type == GL_DEPTH_STENCIL && g.glsl ? GL_DEPTH_STENCIL : GL_NONE; // EXT_packed_depth_stencil
    if (format == GL_NONE) { set_err(GL_INVALID_ENUM); return; }
    const bool both = type == GL_DEPTH_STENCIL;
    if (g.in_begin || ((type == GL_DEPTH || both) && !active_has_depth(g)) ||
        ((type == GL_STENCIL || both) && !active_has_stencil(g))) {
        set_err(GL_INVALID_OPERATION);
        return;
    }
    if (draw_invalid()) return set_err(GL_INVALID_OPERATION);
    if (!fb_raster_ok() || !fb_read_pixels_ok() || !g.raster_valid || fb_raster(GL_COPY_PIXEL_TOKEN) || !w || !h) return;
    const bool f32 = read_zs_fmt(g) == abi::PipeFmt::kZ32FloatS8X24Uint;
    const GLenum dtype = both ? (f32 ? GL_FLOAT_32_UNSIGNED_INT_24_8_REV : GL_UNSIGNED_INT_24_8)
                       : type == GL_STENCIL ? GL_UNSIGNED_INT : GL_FLOAT;
    gpu::Vec<uint8_t> buf;
    if (!buf.resize(size_t{static_cast<uint32_t>(w)} * static_cast<uint32_t>(h) * px_bytes(format, dtype))) {
        set_err(GL_OUT_OF_MEMORY);
        return;
    }
    raw_read(x, y, w, h, format, dtype, buf.data());
    pixels_draw(w, h, format, dtype, buf.data(), false);
}

glint::PlainTransfer::PlainTransfer() {
    GlContext& g = ctx();
    pack[0] = g.pack_align, pack[1] = g.pack_row_len, pack[2] = g.pack_skip_px, pack[3] = g.pack_skip_rows;
    for (int i = 0; i < 4; ++i) scale[i] = g.px_scale[i], bias[i] = g.px_bias[i];
    dscale = g.depth_scale, dbias = g.depth_bias, shift = g.index_shift, offset = g.index_offset;
    map_c = g.map_color, map_s = g.map_stencil;
    g.map_color = g.map_stencil = false;
    clamp = g.clamp_color[2], g.clamp_color[2] = GL_FALSE;
    g.pack_align = 4, g.pack_row_len = g.pack_skip_px = g.pack_skip_rows = 0;
    for (int i = 0; i < 4; ++i) g.px_scale[i] = 1.0f, g.px_bias[i] = 0.0f;
    g.depth_scale = 1.0f, g.depth_bias = 0.0f, g.index_shift = g.index_offset = 0;
}

glint::PlainTransfer::~PlainTransfer() {
    GlContext& g = ctx();
    g.pack_align = pack[0], g.pack_row_len = pack[1], g.pack_skip_px = pack[2], g.pack_skip_rows = pack[3];
    for (int i = 0; i < 4; ++i) g.px_scale[i] = scale[i], g.px_bias[i] = bias[i];
    g.depth_scale = dscale, g.depth_bias = dbias, g.index_shift = shift, g.index_offset = offset;
    g.map_color = map_c, g.map_stencil = map_s, g.clamp_color[2] = clamp;
}

void glint::raw_read(GLint x, GLint y, GLsizei w, GLsizei h, GLenum format, GLenum type, void* dst) {
    const PlainTransfer plain;
    read_pixels(x, y, w, h, format, type, dst);
}

void glReadPixels(GLint x, GLint y, GLsizei width, GLsizei height, GLenum format, GLenum type, GLvoid* pixels) {
    const void* p = pixels;
    if (!px_buffer_ptr(true, format, type, width, height, 0, p)) return;
    if (begin_reject()) return;
    read_pixels(x, y, width, height, format, type, const_cast<void*>(p));
    px_buffer_written();
}

namespace {

// One row of B8G8R8A8 words as 8-bit BGR(A) or RGB(A)
void read_row(uint8_t* d, const uint32_t* s, uint32_t n, bool bgr, bool has_alpha, bool four) {
    const uint32_t a = has_alpha ? 0u : 0xff000000u;
    auto word = [&](uint32_t p) { return (bgr ? p : (p & 0xff00ff00u) | (p >> 16 & 0xffu) | (p & 0xffu) << 16) | a; };
    if (four) {
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t v = abi::cpu_to_le32(word(s[i]));
            __builtin_memcpy(d + size_t{i} * 4u, &v, 4);
        }
        return;
    }
    for (uint32_t i = 0; i < n; ++i, d += 3) {
        const uint32_t v = word(s[i]);
        d[0] = static_cast<uint8_t>(v), d[1] = static_cast<uint8_t>(v >> 8), d[2] = static_cast<uint8_t>(v >> 16);
    }
}

} // namespace

PxRow glint::px_row_kind(abi::PipeFmt fmt, GLenum base, GLenum format, GLenum type) {
    if (!px_plain()) return PxRow::kNone;
    if (raw_fmt(fmt) == kColorFmt && type == GL_UNSIGNED_BYTE && (base == GL_RGBA || base == GL_RGB) &&
        (format == GL_RGBA || format == GL_BGRA || format == GL_RGB || format == GL_BGR))
        return PxRow::kBytes;
    const bool red = base == GL_RED || base == GL_RG || base == GL_RGB || base == GL_RGBA;
    if (raw_fmt(fmt) == kColorFmt && type == GL_UNSIGNED_BYTE && red && (format == GL_RED || (format == GL_RG && base != GL_RED))) return PxRow::kRed;
    if (base != GL_RGBA || format != GL_RGBA) return PxRow::kNone;
    if (fmt == abi::PipeFmt::kR32G32B32A32Float) return type == GL_FLOAT ? PxRow::kFloats : PxRow::kNone;
    if (fmt != abi::PipeFmt::kR16G16B16A16Float) return PxRow::kNone;
    return type == GL_FLOAT ? PxRow::kHalfFloats : type == GL_HALF_FLOAT ? PxRow::kHalves : PxRow::kNone;
}

void glint::px_row(PxRow kind, uint8_t* d, const uint32_t* s, uint32_t n, GLenum format, bool has_alpha) {
    if (kind == PxRow::kRed) {
        if (format == GL_RED)
            for (uint32_t i = 0; i < n; ++i) d[i] = static_cast<uint8_t>(s[i] >> 16);
        else
            for (size_t i = 0; i < n; ++i) d[2 * i] = static_cast<uint8_t>(s[i] >> 16), d[2 * i + 1] = static_cast<uint8_t>(s[i] >> 8);
        return;
    }
    if (kind == PxRow::kFloats) return void(__builtin_memcpy(d, s, size_t{n} * 16u));
    if (kind == PxRow::kHalves || kind == PxRow::kHalfFloats) {
        for (size_t i = 0; i < size_t{n} * 4u; ++i) { // client rows may be unaligned
            const auto h = static_cast<uint16_t>(s[i / 2] >> (i & 1) * 16);
            const float f = gpu::sw::h2f(h);
            if (kind == PxRow::kHalves) __builtin_memcpy(d + i * 2u, &h, 2);
            else __builtin_memcpy(d + i * 4u, &f, 4);
        }
        return;
    }
    read_row(d, s, n, format == GL_BGRA || format == GL_BGR, has_alpha, format == GL_RGBA || format == GL_BGRA);
}

void glint::read_pixels(GLint x, GLint y, GLsizei width, GLsizei height, GLenum format, GLenum type, GLvoid* pixels) {
    GlContext& g = ctx();
    // Argument errors of GL 2.1 section 4.3.2
    if (width < 0 || height < 0) return set_err(GL_INVALID_VALUE);
    const bool packed_ds = format == GL_DEPTH_STENCIL;
    if (format == GL_INTENSITY) return set_err(GL_INVALID_ENUM);
    // RGBA mode: no colour index reads (GL 2.1 section 4.3.2)
    if (format == GL_COLOR_INDEX) return set_err(GL_INVALID_OPERATION);
    if (const GLenum e = px_error(format, type)) return set_err(e);
    if (!fb_read_pixels_ok()) return;
    const bool depth = format == GL_DEPTH_COMPONENT || packed_ds, stencil = format == GL_STENCIL_INDEX || packed_ds;
    const uint32_t zs = fb_read_zs(g);
    const bool has_d = g.read_fbo ? g.rfb.depth : zs != 0u;
    const bool has_s = g.read_fbo ? g.rfb.stencil && g.rfb.zs_24s8 : zs != 0u && g.z_is_24s8;
    if ((depth && !has_d) || (stencil && !has_s)) return set_err(GL_INVALID_OPERATION);
    if (!depth && !stencil && (!fb_read_color(g) || int_pixels(format) != (g.read_fbo && fmt_is_int(g.rfb.color_fmt))))
        return set_err(GL_INVALID_OPERATION);
    if (begin_reject()) return;
    if (!pixels || width == 0 || height == 0 || !g.ready || g.shm_buf == nullptr) return;
    flush_tris();
    flush_cs();

    const size_t bpp = px_bytes(format, type);
    const size_t pack_row_px = (g.pack_row_len > 0u) ? g.pack_row_len : static_cast<size_t>(width);
    const size_t pack_align = (g.pack_align > 0u) ? g.pack_align : 1u;
    const size_t pack_stride = ((pack_row_px * bpp) + pack_align - 1u) & ~(pack_align - 1u);
    auto* dst = reinterpret_cast<uint8_t*>(pixels);

    // OpenGL glReadPixels y=0 is bottom of framebuffer; VRAM y=0 is top.
    const uint32_t fb_w = fb_read_width(g);
    const uint32_t fb_h = fb_read_height(g);
    const bool has_alpha = fb_read_alpha(g);
    const GLenum base = g.read_fbo ? g.rfb.color_base : window_base(g);
    const abi::PipeFmt zf = depth ? read_zs_fmt(g) : stencil ? read_stencil_fmt(g) : g.read_fbo ? g.rfb.color_fmt : kColorFmt;
    // Pixels outside the framebuffer are undefined (section 4.3.2): their client memory stays untouched
    // Clip [x, x+width) x [y, y+height) against the framebuffer: the window of the default one
    const int32_t lim_w = static_cast<int32_t>(g.read_fbo ? fb_w : g.win_w);
    const int32_t lim_h = static_cast<int32_t>(g.read_fbo ? fb_h : g.win_h);
    const int32_t cx0 = (x < 0) ? 0 : x;
    const int32_t cy0 = (y < 0) ? 0 : y;
    const int32_t cx1 = (x + width > lim_w) ? lim_w : (x + width);
    const int32_t cy1 = (y + height > lim_h) ? lim_h : (y + height);
    if (cx0 >= cx1 || cy0 >= cy1) return;
    const GLsizei r_off_x = cx0 - x;
    const GLsizei r_off_y = cy0 - y;
    const GLsizei clip_w = cx1 - cx0;
    const GLsizei clip_h = cy1 - cy0;
    const bool up = read_up(g);
    auto src_x = static_cast<uint32_t>(cx0), src_y = static_cast<uint32_t>(up ? cy0 : static_cast<int32_t>(fb_h) - cy1);
    const uint32_t words = fmt_words(zf);
    // Reads take plain surfaces: images inside a texture go through a scratch one, as do depth and stencil of two images
    GlImagePlace at = depth ? fb_zs_place(g) : stencil ? fb_stencil_place(g) : fb_color_place(g);
    const bool two = packed_ds && g.read_fbo && g.rfb.zs_apart;
    uint32_t scratch = 0u;
    if (at.part || two) {
        if (!(scratch = gem_new(static_cast<uint32_t>(clip_w), static_cast<uint32_t>(clip_h), zf))) return set_err(GL_OUT_OF_MEMORY);
        const int32_t d[4] = {0, 0, clip_w, clip_h};
        const int32_t s[4] = {cx0, static_cast<int32_t>(src_y), cx1, static_cast<int32_t>(src_y) + clip_h};
        const uint32_t clip[4] = {0u, 0u, static_cast<uint32_t>(clip_w), static_cast<uint32_t>(clip_h)};
        const uint32_t mask = two ? abi::kPipeBlitDepth : depth || stencil ? abi::kPipeBlitDepth | abi::kPipeBlitStencil : abi::kPipeBlitColor;
        glsl_blit(scratch, 0u, at.handle, at.level, d, s, clip, mask, false, 0u, at.layer, abi::PipeFmt::kNone, at.view);
        if (const GlImagePlace sten = fb_stencil_place(g); two)
            glsl_blit(scratch, 0u, sten.handle, sten.level, d, s, clip, abi::kPipeBlitStencil, false, 0u, sten.layer);
        flush_cs();
        at = {scratch, 0u, 0u}, src_x = src_y = 0u;
    }
    const bool clamp = read_clamp(g);
    PxRow direct = depth || stencil ? PxRow::kNone : px_row_kind(zf, base, format, type);
    if (clamp && direct != PxRow::kBytes) direct = PxRow::kNone;
    RectReader rd(at.handle ? at.handle : abi::kDrmHandleScanout, at.level, src_x, src_y, static_cast<uint32_t>(clip_w),
                  static_cast<uint32_t>(clip_h), words);
    for (ReadTile tile; rd.next(tile);) {
        for (uint32_t r = 0; r < tile.h; ++r) {
            const size_t row = tile.y + r, gl_row = static_cast<size_t>(r_off_y) + (up ? row : static_cast<size_t>(clip_h) - 1u - row);
            uint8_t* drow = dst + (gl_row + g.pack_skip_rows) * pack_stride +
                            (static_cast<size_t>(r_off_x) + tile.x + g.pack_skip_px) * bpp;
            const uint32_t* srow = tile.row(r);
            if (direct != PxRow::kNone) {
                px_row(direct, drow, srow, tile.w, format, has_alpha);
                continue;
            }
            for (uint32_t c = 0; c < tile.w; ++c) {
                float v[4];
                if (fmt_is_int(zf)) {
                    int64_t n[4];
                    int_load(zf, srow + size_t{c} * words, n);
                    if (base_lum(base) || base == GL_RED) n[1] = n[2] = 0;
                    else if (base == GL_RG) n[2] = 0;
                    else if (base == GL_ALPHA) n[0] = n[1] = n[2] = 0;
                    if (!has_alpha) n[3] = 1;
                    px_pack_int(format, type, n, drow + c * bpp);
                    continue;
                }
                if (depth || stencil) {
                    const DsTexel t = ds_load(zf, srow + size_t{c} * words);
                    if (packed_ds) {
                        px_pack_ds(type, t, drow + c * bpp);
                        continue;
                    }
                    v[0] = depth ? static_cast<float>(t.z) : static_cast<float>(t.s);
                } else {
                    color_load(zf, srow + size_t{c} * words, v);
                    if (!has_alpha) v[3] = 1.0f;
                    // Luminance and alpha buffers read back as R = L and missing components 0
                    if (base == GL_LUMINANCE || base == GL_LUMINANCE_ALPHA || base == GL_INTENSITY || base == GL_RED)
                        v[1] = v[2] = 0.0f;
                    else if (base == GL_ALPHA) v[0] = v[1] = v[2] = 0.0f;
                    else if (base == GL_RG) v[2] = 0.0f;
                }
                px_pack(format, type, v, drow + c * bpp, false, clamp);
            }
        }
    }
    gem_free(scratch);
}

// The data store lives in client memory: a mapping is a pointer into it (GL 2.1 section 2.9.1, ARB_map_buffer_range)
GLvoid* glMapBufferRange(GLenum target, GLintptr offset, GLsizeiptr length, GLbitfield access) {
    if (begin_reject()) return nullptr;
    uint32_t bid = 0;
    GlBuffer* bp = target_buf(target, &bid);
    if (!bp) return nullptr;
    GlBuffer& bo = *bp;
    if (offset < 0 || length <= 0 || static_cast<size_t>(offset) > bo.size ||
        static_cast<size_t>(length) > bo.size - static_cast<size_t>(offset) || (access & ~0xffu))
        return set_err(GL_INVALID_VALUE), nullptr;
    const bool rd = access & GL_MAP_READ_BIT, wr = access & GL_MAP_WRITE_BIT;
    if (bo.mapped || (!rd && !wr) ||
        (rd && (access & (GL_MAP_INVALIDATE_RANGE_BIT | GL_MAP_INVALIDATE_BUFFER_BIT | GL_MAP_UNSYNCHRONIZED_BIT))) ||
        ((access & GL_MAP_FLUSH_EXPLICIT_BIT) && !wr) ||
        (access & (GL_MAP_READ_BIT | GL_MAP_WRITE_BIT | GL_MAP_PERSISTENT_BIT | GL_MAP_COHERENT_BIT) &
         ~(bo.immutable ? bo.storage : GLbitfield{GL_MAP_READ_BIT | GL_MAP_WRITE_BIT})))
        return set_err(GL_INVALID_OPERATION), nullptr;
    if (!bo.ptr) return set_err(GL_OUT_OF_MEMORY), nullptr;
    flush_tris();
    glsl_buffer_sync(bid);
    // Every persistent mapping is coherent: commands compare what they read with the contents earlier ones were given
    if (wr && (access & GL_MAP_PERSISTENT_BIT)) {
        bo.seen = static_cast<uint8_t*>(usr::malloc(bo.size));
        if (!bo.seen) return set_err(GL_OUT_OF_MEMORY), nullptr;
        __builtin_memcpy(bo.seen, bo.ptr, bo.size);
    }
    if (access & GL_MAP_PERSISTENT_BIT) ++ctx().persistent_maps;
    bo.mapped = true, bo.map_access = access;
    bo.map_off = static_cast<size_t>(offset), bo.map_len = static_cast<size_t>(length);
    return bo.ptr + bo.map_off;
}

GLvoid* glMapBuffer(GLenum target, GLenum access) {
    if (begin_reject()) return nullptr;
    const GLbitfield bits = access == GL_READ_ONLY ? GL_MAP_READ_BIT : access == GL_WRITE_ONLY ? GL_MAP_WRITE_BIT
                          : access == GL_READ_WRITE ? GL_MAP_READ_BIT | GL_MAP_WRITE_BIT : 0u;
    if (!bits) return set_err(GL_INVALID_ENUM), nullptr;
    GlBuffer* bp = target_buf(target);
    if (!bp) return nullptr;
    if (bp->mapped) return set_err(GL_INVALID_OPERATION), nullptr;
    if (!bp->size) return nullptr;
    return glMapBufferRange(target, 0, static_cast<GLsizeiptr>(bp->size), bits);
}

void glFlushMappedBufferRange(GLenum target, GLintptr offset, GLsizeiptr length) {
    if (begin_reject()) return;
    uint32_t bid = 0;
    GlBuffer* bp = target_buf(target, &bid);
    if (!bp) return;
    if (offset < 0 || length < 0 || static_cast<size_t>(offset) + static_cast<size_t>(length) > bp->map_len)
        return set_err(GL_INVALID_VALUE);
    if (!bp->mapped || !(bp->map_access & GL_MAP_FLUSH_EXPLICIT_BIT)) return set_err(GL_INVALID_OPERATION);
    glsl_buffer_sync(bid);
    if (length) glsl_buffer_changed(bid, bp->map_off + static_cast<size_t>(offset), static_cast<size_t>(length));
}

GLboolean glUnmapBuffer(GLenum target) {
    if (begin_reject()) return GL_FALSE;
    uint32_t bid = 0;
    GlBuffer* bp = target_buf(target, &bid);
    if (!bp) return GL_FALSE;
    if (!bp->mapped) return set_err(GL_INVALID_OPERATION), GL_FALSE;
    buffer_unmap(bid, *bp);
    return GL_TRUE;
}

void glint::buffer_unmap(uint32_t id, GlBuffer& b) {
    // Of explicitly flushed mappings the flushed ranges count
    const bool wrote = (b.map_access & (GL_MAP_WRITE_BIT | GL_MAP_FLUSH_EXPLICIT_BIT)) == GL_MAP_WRITE_BIT && !b.seen;
    const size_t at = b.map_off, n = b.map_len;
    if (!b.locked()) --ctx().persistent_maps;
    if (b.seen) glsl_buffer_sync(id), glsl_buffer_refresh(id), usr::free(b.seen), b.seen = nullptr;
    b.mapped = false, b.map_access = 0, b.map_off = b.map_len = 0;
    if (wrote) glsl_buffer_changed(id, at, n);
}

// Pixel operations with a pixel buffer bound take their pointer as an offset into it (GL 2.1 sections 3.6.1, 4.3.5);
// the image must lie inside a buffer that is not mapped.
bool glint::px_buffer_ptr(bool pack, GLenum format, GLenum type, GLsizei w, GLsizei h, GLsizei d, const void*& p) {
    // The offset is a multiple of the type's element size; unknown types raise their own error
    const uint32_t elem = px_elem_bytes(type);
    return px_buffer_range(pack, image_bytes(pack, w, h, d, format, type), elem ? elem : 1u, p);
}

// The offset of data in a pixel buffer is a multiple of its element size (ARB_pixel_buffer_object)
bool glint::px_buffer_range(bool pack, uint64_t bytes, uint32_t elem, const void*& p) {
    GlContext& g = ctx();
    const uint32_t id = pack ? g.bound_pack_buf : g.bound_unpack_buf;
    if (!id) return !pack || pack_fits(bytes) || (set_err(GL_INVALID_OPERATION), false);
    const GlBuffer* bp = find_buf(g, id);
    const uint64_t off = reinterpret_cast<uintptr_t>(p);
    if (!bp || bp->locked() || (off & (elem - 1u)) || off > bp->size || bytes > bp->size - off)
        return set_err(GL_INVALID_OPERATION), false;
    glsl_buffer_sync(id);
    if (pack) g.pack_at = static_cast<size_t>(off), g.pack_bytes = static_cast<size_t>(bytes);
    p = bp->ptr ? bp->ptr + off : nullptr;
    return true;
}

// Pack operations wrote into the bound pixel pack buffer
void glint::px_buffer_written() {
    const uint32_t id = ctx().bound_pack_buf;
    if (id && ctx().pack_bytes) glsl_buffer_changed(id, ctx().pack_at, ctx().pack_bytes);
}

static bool gl_streq(const char* a, const char* b) {
    if (!a || !b) return false;
    while (*a && *b) { if (*a++ != *b++) return false; }
    return *a == *b;
}

void* krnl_gl_get_proc_address(const char* name) {
    if (!name) return nullptr;
    struct Entry {
        const char* name;
        void* fn;
    };
#define GL_PROC(fn) {#fn, reinterpret_cast<void*>(&fn)}
#define GL_PROC_ALIAS(alias, fn) {#alias, reinterpret_cast<void*>(&fn)}
    static const Entry kEntries[] = {
        // OpenGL 4.x extensions
        GL_PROC(glGetInternalformativ),
        GL_PROC(glGetInternalformati64v),
        GL_PROC(glClearTexImage),
        GL_PROC(glClearTexSubImage),
        GL_PROC(glCopyImageSubData),
        GL_PROC(glGetTextureSubImage),
        GL_PROC(glGetCompressedTextureSubImage),
        GL_PROC(glTextureView),
        GL_PROC(glProgramParameteri),
        GL_PROC(glCreateShaderProgramv),
        GL_PROC(glGenProgramPipelines),
        GL_PROC(glDeleteProgramPipelines),
        GL_PROC(glIsProgramPipeline),
        GL_PROC(glBindProgramPipeline),
        GL_PROC(glUseProgramStages),
        GL_PROC(glActiveShaderProgram),
        GL_PROC(glGetProgramPipelineiv),
        GL_PROC(glValidateProgramPipeline),
        GL_PROC(glGetProgramPipelineInfoLog),
        GL_PROC(glBufferStorage),
        GL_PROC(glCreateTransformFeedbacks),
        GL_PROC(glTransformFeedbackBufferBase),
        GL_PROC(glTransformFeedbackBufferRange),
        GL_PROC(glGetTransformFeedbackiv),
        GL_PROC(glGetTransformFeedbacki_v),
        GL_PROC(glGetTransformFeedbacki64_v),
        GL_PROC(glCreateBuffers),
        GL_PROC(glNamedBufferStorage),
        GL_PROC(glNamedBufferData),
        GL_PROC(glNamedBufferSubData),
        GL_PROC(glCopyNamedBufferSubData),
        GL_PROC(glClearNamedBufferData),
        GL_PROC(glClearNamedBufferSubData),
        GL_PROC(glMapNamedBuffer),
        GL_PROC(glMapNamedBufferRange),
        GL_PROC(glUnmapNamedBuffer),
        GL_PROC(glFlushMappedNamedBufferRange),
        GL_PROC(glGetNamedBufferParameteriv),
        GL_PROC(glGetNamedBufferParameteri64v),
        GL_PROC(glGetNamedBufferPointerv),
        GL_PROC(glGetNamedBufferSubData),
        GL_PROC(glCreateFramebuffers),
        GL_PROC(glNamedFramebufferRenderbuffer),
        GL_PROC(glNamedFramebufferParameteri),
        GL_PROC(glNamedFramebufferTexture),
        GL_PROC(glNamedFramebufferTextureLayer),
        GL_PROC(glNamedFramebufferDrawBuffer),
        GL_PROC(glNamedFramebufferDrawBuffers),
        GL_PROC(glNamedFramebufferReadBuffer),
        GL_PROC(glInvalidateNamedFramebufferData),
        GL_PROC(glInvalidateNamedFramebufferSubData),
        GL_PROC(glClearNamedFramebufferiv),
        GL_PROC(glClearNamedFramebufferuiv),
        GL_PROC(glClearNamedFramebufferfv),
        GL_PROC(glClearNamedFramebufferfi),
        GL_PROC(glBlitNamedFramebuffer),
        GL_PROC(glCheckNamedFramebufferStatus),
        GL_PROC(glGetNamedFramebufferParameteriv),
        GL_PROC(glGetNamedFramebufferAttachmentParameteriv),
        GL_PROC(glCreateRenderbuffers),
        GL_PROC(glNamedRenderbufferStorage),
        GL_PROC(glNamedRenderbufferStorageMultisample),
        GL_PROC(glGetNamedRenderbufferParameteriv),
        GL_PROC(glCreateTextures),
        GL_PROC(glTextureBuffer),
        GL_PROC(glTextureBufferRange),
        GL_PROC(glTextureStorage1D),
        GL_PROC(glTextureStorage2D),
        GL_PROC(glTextureStorage3D),
        GL_PROC(glTextureStorage2DMultisample),
        GL_PROC(glTextureStorage3DMultisample),
        GL_PROC(glTextureSubImage1D),
        GL_PROC(glTextureSubImage2D),
        GL_PROC(glTextureSubImage3D),
        GL_PROC(glCompressedTextureSubImage1D),
        GL_PROC(glCompressedTextureSubImage2D),
        GL_PROC(glCompressedTextureSubImage3D),
        GL_PROC(glCopyTextureSubImage1D),
        GL_PROC(glCopyTextureSubImage2D),
        GL_PROC(glCopyTextureSubImage3D),
        GL_PROC(glTextureParameterf),
        GL_PROC(glTextureParameterfv),
        GL_PROC(glTextureParameteri),
        GL_PROC(glTextureParameterIiv),
        GL_PROC(glTextureParameterIuiv),
        GL_PROC(glTextureParameteriv),
        GL_PROC(glGenerateTextureMipmap),
        GL_PROC(glBindTextureUnit),
        GL_PROC(glGetTextureImage),
        GL_PROC(glGetCompressedTextureImage),
        GL_PROC(glGetTextureLevelParameterfv),
        GL_PROC(glGetTextureLevelParameteriv),
        GL_PROC(glGetTextureParameterfv),
        GL_PROC(glGetTextureParameterIiv),
        GL_PROC(glGetTextureParameterIuiv),
        GL_PROC(glGetTextureParameteriv),
        GL_PROC(glCreateVertexArrays),
        GL_PROC(glDisableVertexArrayAttrib),
        GL_PROC(glEnableVertexArrayAttrib),
        GL_PROC(glVertexArrayElementBuffer),
        GL_PROC(glVertexArrayVertexBuffer),
        GL_PROC(glVertexArrayVertexBuffers),
        GL_PROC(glVertexArrayAttribBinding),
        GL_PROC(glVertexArrayAttribFormat),
        GL_PROC(glVertexArrayAttribIFormat),
        GL_PROC(glVertexArrayAttribLFormat),
        GL_PROC(glVertexArrayBindingDivisor),
        GL_PROC(glGetVertexArrayiv),
        GL_PROC(glGetVertexArrayIndexediv),
        GL_PROC(glGetVertexArrayIndexed64iv),
        GL_PROC(glCreateSamplers),
        GL_PROC(glCreateProgramPipelines),
        GL_PROC(glCreateQueries),
        GL_PROC(glDepthRangeArrayv), GL_PROC(glDepthRangeIndexed), GL_PROC(glGetDoublei_v), GL_PROC(glGetFloati_v),
        GL_PROC(glScissorArrayv), GL_PROC(glScissorIndexed), GL_PROC(glScissorIndexedv),
        GL_PROC(glViewportArrayv), GL_PROC(glViewportIndexedf), GL_PROC(glViewportIndexedfv),
        GL_PROC(glMinSampleShading), GL_PROC(glPatchParameteri), GL_PROC(glPatchParameterfv),
        GL_PROC(glGetSubroutineUniformLocation), GL_PROC(glGetSubroutineIndex), GL_PROC(glGetActiveSubroutineUniformiv),
        GL_PROC(glGetActiveSubroutineUniformName), GL_PROC(glGetActiveSubroutineName), GL_PROC(glUniformSubroutinesuiv),
        GL_PROC(glGetUniformSubroutineuiv), GL_PROC(glGetProgramStageiv),
        GL_PROC_ALIAS(glMinSampleShadingARB, glMinSampleShading),
        GL_PROC(glGetQueryBufferObjecti64v),
        GL_PROC(glGetQueryBufferObjectiv),
        GL_PROC(glGetQueryBufferObjectui64v),
        GL_PROC(glGetQueryBufferObjectuiv),
        GL_PROC(glGenTransformFeedbacks),
        GL_PROC(glDeleteTransformFeedbacks),
        GL_PROC(glIsTransformFeedback),
        GL_PROC(glBindTransformFeedback),
        GL_PROC(glPauseTransformFeedback),
        GL_PROC(glResumeTransformFeedback),
        GL_PROC(glDrawTransformFeedback),
        GL_PROC(glDrawTransformFeedbackInstanced),
        GL_PROC(glBeginQueryIndexed),
        GL_PROC(glEndQueryIndexed),
        GL_PROC(glGetQueryIndexediv),
        GL_PROC(glDrawTransformFeedbackStream),
        GL_PROC(glDrawTransformFeedbackStreamInstanced),
        GL_PROC(glBindVertexBuffer),
        GL_PROC(glVertexAttribFormat),
        GL_PROC(glVertexAttribIFormat),
        GL_PROC(glVertexAttribLFormat),
        GL_PROC(glVertexAttribBinding),
        GL_PROC(glVertexBindingDivisor),
        GL_PROC(glBindBuffersBase),
        GL_PROC(glBindBuffersRange),
        GL_PROC(glBindTextures),
        GL_PROC(glBindSamplers),
        GL_PROC(glBindImageTextures),
        GL_PROC(glBindVertexBuffers),
        GL_PROC(glGetProgramBinary),
        GL_PROC(glProgramBinary),
        GL_PROC(glGetProgramInterfaceiv),
        GL_PROC(glGetProgramResourceIndex),
        GL_PROC(glGetProgramResourceName),
        GL_PROC(glGetProgramResourceiv),
        GL_PROC(glGetProgramResourceLocation),
        GL_PROC(glGetProgramResourceLocationIndex),
        GL_PROC(glShaderStorageBlockBinding),
        GL_PROC(glGetActiveAtomicCounterBufferiv),
        GL_PROC(glBindImageTexture),
        GL_PROC(glMemoryBarrier), GL_PROC(glMemoryBarrierByRegion), GL_PROC(glTextureBarrier), GL_PROC(glTextureBarrierNV),
        GL_PROC(glMultiDrawArraysIndirectCount), GL_PROC(glMultiDrawArraysIndirectCountARB),
        GL_PROC(glMultiDrawElementsIndirectCount), GL_PROC(glMultiDrawElementsIndirectCountARB),
        GL_PROC(glDispatchCompute),
        GL_PROC(glClipControl),
        GL_PROC(glGetGraphicsResetStatus),
        GL_PROC_ALIAS(glGetGraphicsResetStatusARB, glGetGraphicsResetStatus),
        GL_PROC(glReadnPixels),
        GL_PROC_ALIAS(glReadnPixelsARB, glReadnPixels),
        GL_PROC(glGetnUniformfv),
        GL_PROC_ALIAS(glGetnUniformfvARB, glGetnUniformfv),
        GL_PROC(glGetnUniformiv),
        GL_PROC_ALIAS(glGetnUniformivARB, glGetnUniformiv),
        GL_PROC(glGetnUniformuiv),
        GL_PROC_ALIAS(glGetnUniformuivARB, glGetnUniformuiv),
        GL_PROC(glGetnTexImage),
        GL_PROC_ALIAS(glGetnTexImageARB, glGetnTexImage),
        GL_PROC(glGetnCompressedTexImage),
        GL_PROC_ALIAS(glGetnCompressedTexImageARB, glGetnCompressedTexImage),
        GL_PROC(glGetnPolygonStipple),
        GL_PROC_ALIAS(glGetnPolygonStippleARB, glGetnPolygonStipple),
        GL_PROC(glGetnMapfv),
        GL_PROC_ALIAS(glGetnMapfvARB, glGetnMapfv),
        GL_PROC(glGetnMapdv),
        GL_PROC_ALIAS(glGetnMapdvARB, glGetnMapdv),
        GL_PROC(glGetnMapiv),
        GL_PROC_ALIAS(glGetnMapivARB, glGetnMapiv),
        GL_PROC(glGetnPixelMapfv),
        GL_PROC_ALIAS(glGetnPixelMapfvARB, glGetnPixelMapfv),
        GL_PROC(glGetnPixelMapuiv),
        GL_PROC_ALIAS(glGetnPixelMapuivARB, glGetnPixelMapuiv),
        GL_PROC(glGetnPixelMapusv),
        GL_PROC_ALIAS(glGetnPixelMapusvARB, glGetnPixelMapusv),
        GL_PROC(glDebugMessageControl),
        GL_PROC(glDebugMessageControlARB),
        GL_PROC(glDebugMessageInsert),
        GL_PROC(glDebugMessageInsertARB),
        GL_PROC(glDebugMessageCallback),
        GL_PROC(glDebugMessageCallbackARB),
        GL_PROC(glGetDebugMessageLog),
        GL_PROC(glGetDebugMessageLogARB),
        GL_PROC(glPushDebugGroup),
        GL_PROC(glPopDebugGroup),
        GL_PROC(glObjectLabel),
        GL_PROC(glGetObjectLabel),
        GL_PROC(glObjectPtrLabel),
        GL_PROC(glGetObjectPtrLabel),
        GL_PROC(glDispatchComputeIndirect),
        GL_PROC(glProgramUniform1f),
        GL_PROC(glProgramUniform1fv),
        GL_PROC(glProgramUniform2f),
        GL_PROC(glProgramUniform2fv),
        GL_PROC(glProgramUniform3f),
        GL_PROC(glProgramUniform3fv),
        GL_PROC(glProgramUniform4f),
        GL_PROC(glProgramUniform4fv),
        GL_PROC(glProgramUniform1i),
        GL_PROC(glProgramUniform1iv),
        GL_PROC(glProgramUniform2i),
        GL_PROC(glProgramUniform2iv),
        GL_PROC(glProgramUniform3i),
        GL_PROC(glProgramUniform3iv),
        GL_PROC(glProgramUniform4i),
        GL_PROC(glProgramUniform4iv),
        GL_PROC(glProgramUniform1ui),
        GL_PROC(glProgramUniform1uiv),
        GL_PROC(glProgramUniform2ui),
        GL_PROC(glProgramUniform2uiv),
        GL_PROC(glProgramUniform3ui),
        GL_PROC(glProgramUniform3uiv),
        GL_PROC(glProgramUniform4ui),
        GL_PROC(glProgramUniform4uiv),
        GL_PROC(glProgramUniformMatrix2fv),
        GL_PROC(glProgramUniformMatrix3fv),
        GL_PROC(glProgramUniformMatrix4fv),
        GL_PROC(glProgramUniformMatrix2x3fv),
        GL_PROC(glProgramUniformMatrix3x2fv),
        GL_PROC(glProgramUniformMatrix2x4fv),
        GL_PROC(glProgramUniformMatrix4x2fv),
        GL_PROC(glProgramUniformMatrix3x4fv),
        GL_PROC(glProgramUniformMatrix4x3fv),
        GL_PROC(glUniform1d),
        GL_PROC(glUniform1dv),
        GL_PROC(glUniform2d),
        GL_PROC(glUniform2dv),
        GL_PROC(glUniform3d),
        GL_PROC(glUniform3dv),
        GL_PROC(glUniform4d),
        GL_PROC(glUniform4dv),
        GL_PROC(glUniformMatrix2dv),
        GL_PROC(glUniformMatrix3dv),
        GL_PROC(glUniformMatrix4dv),
        GL_PROC(glUniformMatrix2x3dv),
        GL_PROC(glUniformMatrix3x2dv),
        GL_PROC(glUniformMatrix2x4dv),
        GL_PROC(glUniformMatrix4x2dv),
        GL_PROC(glUniformMatrix3x4dv),
        GL_PROC(glUniformMatrix4x3dv),
        GL_PROC(glProgramUniform1d),
        GL_PROC(glProgramUniform1dv),
        GL_PROC(glProgramUniform2d),
        GL_PROC(glProgramUniform2dv),
        GL_PROC(glProgramUniform3d),
        GL_PROC(glProgramUniform3dv),
        GL_PROC(glProgramUniform4d),
        GL_PROC(glProgramUniform4dv),
        GL_PROC(glProgramUniformMatrix2dv),
        GL_PROC(glProgramUniformMatrix3dv),
        GL_PROC(glProgramUniformMatrix4dv),
        GL_PROC(glProgramUniformMatrix2x3dv),
        GL_PROC(glProgramUniformMatrix3x2dv),
        GL_PROC(glProgramUniformMatrix2x4dv),
        GL_PROC(glProgramUniformMatrix4x2dv),
        GL_PROC(glProgramUniformMatrix3x4dv),
        GL_PROC(glProgramUniformMatrix4x3dv),
        GL_PROC(glGetUniformdv),
        GL_PROC(glGetnUniformdv),
        GL_PROC(glVertexAttribL1d),
        GL_PROC(glVertexAttribL1dv),
        GL_PROC(glVertexAttribL2d),
        GL_PROC(glVertexAttribL2dv),
        GL_PROC(glVertexAttribL3d),
        GL_PROC(glVertexAttribL3dv),
        GL_PROC(glVertexAttribL4d),
        GL_PROC(glVertexAttribL4dv),
        GL_PROC(glVertexAttribLPointer),
        GL_PROC(glGetVertexAttribLdv),
        GL_PROC_ALIAS(glGetnUniformdvARB, glGetnUniformdv),
        GL_PROC(glInvalidateTexSubImage),
        GL_PROC(glInvalidateTexImage),
        GL_PROC(glInvalidateBufferSubData),
        GL_PROC(glInvalidateBufferData),
        GL_PROC(glInvalidateFramebuffer),
        GL_PROC(glInvalidateSubFramebuffer),
        // GL 1.0 - 1.5 core
        GL_PROC(glActiveTexture),
        GL_PROC_ALIAS(glActiveTextureARB, glActiveTexture),
        GL_PROC(glAlphaFunc),
        GL_PROC(glBegin),
        GL_PROC(glBeginQuery),
        GL_PROC_ALIAS(glBeginQueryARB, glBeginQuery),
        GL_PROC(glBindBuffer),
        GL_PROC_ALIAS(glBindBufferARB, glBindBuffer),
        GL_PROC(glBindTexture),
        GL_PROC(glBlendColor),
        GL_PROC_ALIAS(glBlendColorEXT, glBlendColor),
        GL_PROC(glBlendEquation),
        GL_PROC_ALIAS(glBlendEquationEXT, glBlendEquation),
        GL_PROC(glBlendEquationSeparate),
        GL_PROC(glBlendEquationSeparateiARB),
        GL_PROC_ALIAS(glBlendEquationSeparatei, glBlendEquationSeparateiARB),
        GL_PROC(glBlendEquationiARB),
        GL_PROC_ALIAS(glBlendEquationi, glBlendEquationiARB),
        GL_PROC(glBlendFuncSeparateiARB),
        GL_PROC_ALIAS(glBlendFuncSeparatei, glBlendFuncSeparateiARB),
        GL_PROC(glBlendFunciARB),
        GL_PROC_ALIAS(glBlendFunci, glBlendFunciARB),
        GL_PROC(glColorMaskIndexedEXT),
        GL_PROC_ALIAS(glColorMaski, glColorMaskIndexedEXT),
        GL_PROC(glCopyBufferSubData),
        GL_PROC(glClearBufferData), GL_PROC(glClearBufferSubData),
        GL_PROC(glDisableIndexedEXT),
        GL_PROC_ALIAS(glDisablei, glDisableIndexedEXT),
        GL_PROC(glEnableIndexedEXT),
        GL_PROC_ALIAS(glEnablei, glEnableIndexedEXT),
        GL_PROC(glGetBooleanIndexedvEXT),
        GL_PROC_ALIAS(glGetBooleani_v, glGetBooleanIndexedvEXT),
        GL_PROC(glGetIntegerIndexedvEXT),
        GL_PROC_ALIAS(glGetIntegeri_v, glGetIntegerIndexedvEXT),
        GL_PROC(glGetInteger64i_v),
        GL_PROC(glIsEnabledIndexedEXT),
        GL_PROC_ALIAS(glIsEnabledi, glIsEnabledIndexedEXT),
        GL_PROC(glClampColor),
        GL_PROC_ALIAS(glClampColorARB, glClampColor),
        GL_PROC(glProvokingVertexEXT),
        GL_PROC_ALIAS(glProvokingVertex, glProvokingVertexEXT),
        GL_PROC_ALIAS(glBlendEquationSeparateEXT, glBlendEquationSeparate),
        GL_PROC(glBlendFunc),
        GL_PROC(glBlendFuncSeparate),
        GL_PROC_ALIAS(glBlendFuncSeparateEXT, glBlendFuncSeparate),
        GL_PROC(glBufferData),
        GL_PROC_ALIAS(glBufferDataARB, glBufferData),
        GL_PROC(glBufferSubData),
        GL_PROC_ALIAS(glBufferSubDataARB, glBufferSubData),
        GL_PROC(glCallList),
        GL_PROC(glClear),
        GL_PROC(glClearColor),
        GL_PROC(glClearColorIiEXT),
        GL_PROC(glClearColorIuiEXT),
        GL_PROC(glVertexAttribIPointer),
        GL_PROC_ALIAS(glVertexAttribIPointerEXT, glVertexAttribIPointer),
        GL_PROC(glVertexAttribI1i),
        GL_PROC_ALIAS(glVertexAttribI1iEXT, glVertexAttribI1i),
        GL_PROC(glVertexAttribI1iv),
        GL_PROC_ALIAS(glVertexAttribI1ivEXT, glVertexAttribI1iv),
        GL_PROC(glVertexAttribI2i),
        GL_PROC_ALIAS(glVertexAttribI2iEXT, glVertexAttribI2i),
        GL_PROC(glVertexAttribI2iv),
        GL_PROC_ALIAS(glVertexAttribI2ivEXT, glVertexAttribI2iv),
        GL_PROC(glVertexAttribI3i),
        GL_PROC_ALIAS(glVertexAttribI3iEXT, glVertexAttribI3i),
        GL_PROC(glVertexAttribI3iv),
        GL_PROC_ALIAS(glVertexAttribI3ivEXT, glVertexAttribI3iv),
        GL_PROC(glVertexAttribI4i),
        GL_PROC_ALIAS(glVertexAttribI4iEXT, glVertexAttribI4i),
        GL_PROC(glVertexAttribI4iv),
        GL_PROC_ALIAS(glVertexAttribI4ivEXT, glVertexAttribI4iv),
        GL_PROC(glVertexAttribI1ui),
        GL_PROC_ALIAS(glVertexAttribI1uiEXT, glVertexAttribI1ui),
        GL_PROC(glVertexAttribI1uiv),
        GL_PROC_ALIAS(glVertexAttribI1uivEXT, glVertexAttribI1uiv),
        GL_PROC(glVertexAttribI2ui),
        GL_PROC_ALIAS(glVertexAttribI2uiEXT, glVertexAttribI2ui),
        GL_PROC(glVertexAttribI2uiv),
        GL_PROC_ALIAS(glVertexAttribI2uivEXT, glVertexAttribI2uiv),
        GL_PROC(glVertexAttribI3ui),
        GL_PROC_ALIAS(glVertexAttribI3uiEXT, glVertexAttribI3ui),
        GL_PROC(glVertexAttribI3uiv),
        GL_PROC_ALIAS(glVertexAttribI3uivEXT, glVertexAttribI3uiv),
        GL_PROC(glVertexAttribI4ui),
        GL_PROC_ALIAS(glVertexAttribI4uiEXT, glVertexAttribI4ui),
        GL_PROC(glVertexAttribI4uiv),
        GL_PROC_ALIAS(glVertexAttribI4uivEXT, glVertexAttribI4uiv),
        GL_PROC(glVertexAttribI4bv),
        GL_PROC_ALIAS(glVertexAttribI4bvEXT, glVertexAttribI4bv),
        GL_PROC(glVertexAttribI4sv),
        GL_PROC_ALIAS(glVertexAttribI4svEXT, glVertexAttribI4sv),
        GL_PROC(glVertexAttribI4ubv),
        GL_PROC_ALIAS(glVertexAttribI4ubvEXT, glVertexAttribI4ubv),
        GL_PROC(glVertexAttribI4usv),
        GL_PROC_ALIAS(glVertexAttribI4usvEXT, glVertexAttribI4usv),
        GL_PROC(glGetVertexAttribIiv),
        GL_PROC_ALIAS(glGetVertexAttribIivEXT, glGetVertexAttribIiv),
        GL_PROC(glGetVertexAttribIuiv),
        GL_PROC_ALIAS(glGetVertexAttribIuivEXT, glGetVertexAttribIuiv),
        GL_PROC(glClearBufferiv),
        GL_PROC(glClearBufferuiv),
        GL_PROC(glClearBufferfv),
        GL_PROC(glClearBufferfi),
        GL_PROC(glTexParameterIiv),
        GL_PROC(glTexParameterIuiv),
        GL_PROC(glGetTexParameterIiv),
        GL_PROC(glGetTexParameterIuiv),
        GL_PROC_ALIAS(glTexParameterIivEXT, glTexParameterIiv),
        GL_PROC_ALIAS(glTexParameterIuivEXT, glTexParameterIuiv),
        GL_PROC_ALIAS(glGetTexParameterIivEXT, glGetTexParameterIiv),
        GL_PROC_ALIAS(glGetTexParameterIuivEXT, glGetTexParameterIuiv),
        GL_PROC(glClearDepth),
        GL_PROC(glClearDepthf),
        GL_PROC(glClearStencil),
        GL_PROC(glClientActiveTexture),
        GL_PROC_ALIAS(glClientActiveTextureARB, glClientActiveTexture),
        GL_PROC(glClipPlane),
        GL_PROC(glGetClipPlane),
        GL_PROC(glColor3d),
        GL_PROC(glColor3f),
        GL_PROC(glColor3fv),
        GL_PROC(glColor3ub),
        GL_PROC(glColor4d),
        GL_PROC(glColor4f),
        GL_PROC(glColor4fv),
        GL_PROC(glColor4ub),
        GL_PROC(glColor4ubv),
        GL_PROC(glColorMask),
        GL_PROC(glColorMaterial),
        GL_PROC(glColorPointer),
        GL_PROC(glCompressedTexImage1D),
        GL_PROC_ALIAS(glCompressedTexImage1DARB, glCompressedTexImage1D),
        GL_PROC(glCompressedTexImage3D),
        GL_PROC_ALIAS(glCompressedTexImage3DARB, glCompressedTexImage3D),
        GL_PROC(glCompressedTexSubImage1D),
        GL_PROC_ALIAS(glCompressedTexSubImage1DARB, glCompressedTexSubImage1D),
        GL_PROC(glCompressedTexSubImage3D),
        GL_PROC_ALIAS(glCompressedTexSubImage3DARB, glCompressedTexSubImage3D),
        GL_PROC(glGetCompressedTexImage),
        GL_PROC_ALIAS(glGetCompressedTexImageARB, glGetCompressedTexImage),
        GL_PROC(glCompressedTexImage2D),
        GL_PROC_ALIAS(glCompressedTexImage2DARB, glCompressedTexImage2D),
        GL_PROC(glCompressedTexSubImage2D),
        GL_PROC_ALIAS(glCompressedTexSubImage2DARB, glCompressedTexSubImage2D),
        GL_PROC(glCopyTexSubImage2D),
        GL_PROC(glCullFace),
        GL_PROC(glDeleteBuffers),
        GL_PROC_ALIAS(glDeleteBuffersARB, glDeleteBuffers),
        GL_PROC(glDeleteLists),
        GL_PROC(glDeleteQueries),
        GL_PROC_ALIAS(glDeleteQueriesARB, glDeleteQueries),
        GL_PROC(glDeleteTextures),
        GL_PROC(glDepthFunc),
        GL_PROC(glDepthMask),
        GL_PROC(glDepthRange),
        GL_PROC(glDepthRangef),
        GL_PROC(glDisable),
        GL_PROC(glDisableClientState),
        GL_PROC(glDrawArrays),
        GL_PROC(glArrayElement),
        GL_PROC(glDrawBuffer),
        GL_PROC(glDrawBuffers),
        GL_PROC_ALIAS(glDrawBuffersARB, glDrawBuffers),
        GL_PROC(glDrawElements),
        GL_PROC(glDrawRangeElements),
        GL_PROC_ALIAS(glDrawRangeElementsEXT, glDrawRangeElements),
        GL_PROC(glEnable),
        GL_PROC(glEnableClientState),
        GL_PROC(glListBase),
        GL_PROC(glCallLists),
        GL_PROC(glEnd),
        GL_PROC(glEndList),
        GL_PROC(glEndQuery),
        GL_PROC_ALIAS(glEndQueryARB, glEndQuery),
        GL_PROC(glBeginConditionalRender),
        GL_PROC(glBindBufferBase),
        GL_PROC_ALIAS(glBindBufferBaseEXT, glBindBufferBase),
        GL_PROC(glBindBufferOffsetEXT),
        GL_PROC(glBindBufferRange),
        GL_PROC(glGetUniformIndices),
        GL_PROC(glGetActiveUniformsiv),
        GL_PROC(glGetActiveUniformName),
        GL_PROC(glGetUniformBlockIndex),
        GL_PROC(glGetActiveUniformBlockiv),
        GL_PROC(glGetActiveUniformBlockName),
        GL_PROC(glUniformBlockBinding),
        GL_PROC(glFenceSync),
        GL_PROC(glIsSync),
        GL_PROC(glDeleteSync),
        GL_PROC(glClientWaitSync),
        GL_PROC(glWaitSync),
        GL_PROC(glGetSynciv),
        GL_PROC(glGetInteger64v),
        GL_PROC(glDrawElementsBaseVertex),
        GL_PROC(glDrawRangeElementsBaseVertex),
        GL_PROC(glDrawElementsInstancedBaseVertex),
        GL_PROC(glDrawArraysInstancedBaseInstance), GL_PROC(glDrawElementsInstancedBaseInstance),
        GL_PROC(glDrawElementsInstancedBaseVertexBaseInstance), GL_PROC(glDrawArraysIndirect), GL_PROC(glDrawElementsIndirect),
        GL_PROC(glMultiDrawArraysIndirect), GL_PROC(glMultiDrawElementsIndirect),
        GL_PROC(glMultiDrawElementsBaseVertex),
        GL_PROC(glTexBuffer),
        GL_PROC_ALIAS(glTexBufferARB, glTexBuffer),
        GL_PROC(glTexBufferRange),
        GL_PROC(glPrimitiveRestartIndex),
        GL_PROC(glPrimitiveRestartIndexNV),
        GL_PROC(glPrimitiveRestartNV),
        GL_PROC(glVertex2hNV),
        GL_PROC(glVertex2hvNV),
        GL_PROC(glVertex3hNV),
        GL_PROC(glVertex3hvNV),
        GL_PROC(glVertex4hNV),
        GL_PROC(glVertex4hvNV),
        GL_PROC(glNormal3hNV),
        GL_PROC(glNormal3hvNV),
        GL_PROC(glColor3hNV),
        GL_PROC(glColor3hvNV),
        GL_PROC(glColor4hNV),
        GL_PROC(glColor4hvNV),
        GL_PROC(glTexCoord1hNV),
        GL_PROC(glTexCoord1hvNV),
        GL_PROC(glTexCoord2hNV),
        GL_PROC(glTexCoord2hvNV),
        GL_PROC(glTexCoord3hNV),
        GL_PROC(glTexCoord3hvNV),
        GL_PROC(glTexCoord4hNV),
        GL_PROC(glTexCoord4hvNV),
        GL_PROC(glMultiTexCoord1hNV),
        GL_PROC(glMultiTexCoord1hvNV),
        GL_PROC(glMultiTexCoord2hNV),
        GL_PROC(glMultiTexCoord2hvNV),
        GL_PROC(glMultiTexCoord3hNV),
        GL_PROC(glMultiTexCoord3hvNV),
        GL_PROC(glMultiTexCoord4hNV),
        GL_PROC(glMultiTexCoord4hvNV),
        GL_PROC(glSecondaryColor3hNV),
        GL_PROC(glSecondaryColor3hvNV),
        GL_PROC(glFogCoordhNV),
        GL_PROC(glFogCoordhvNV),
        GL_PROC_ALIAS(glBindBufferRangeEXT, glBindBufferRange),
        GL_PROC(glBeginTransformFeedback),
        GL_PROC_ALIAS(glBeginTransformFeedbackEXT, glBeginTransformFeedback),
        GL_PROC(glEndTransformFeedback),
        GL_PROC_ALIAS(glEndTransformFeedbackEXT, glEndTransformFeedback),
        GL_PROC(glTransformFeedbackVaryings),
        GL_PROC_ALIAS(glTransformFeedbackVaryingsEXT, glTransformFeedbackVaryings),
        GL_PROC(glGetTransformFeedbackVarying),
        GL_PROC_ALIAS(glGetTransformFeedbackVaryingEXT, glGetTransformFeedbackVarying),
        GL_PROC_ALIAS(glBeginConditionalRenderNV, glBeginConditionalRender),
        GL_PROC(glEndConditionalRender),
        GL_PROC_ALIAS(glEndConditionalRenderNV, glEndConditionalRender),
        GL_PROC(glFinish),
        GL_PROC(glFlush),
        GL_PROC(glFlushMappedBufferRange),
        GL_PROC(glFogCoordPointer),
        GL_PROC_ALIAS(glFogCoordPointerEXT, glFogCoordPointer),
        GL_PROC(glFogCoordf),
        GL_PROC_ALIAS(glFogCoordfEXT, glFogCoordf),
        GL_PROC(glFogCoordfv),
        GL_PROC_ALIAS(glFogCoordfvEXT, glFogCoordfv),
        GL_PROC(glFogf),
        GL_PROC(glFogfv),
        GL_PROC(glFogi),
        GL_PROC(glFrontFace),
        GL_PROC(glFrustum),
        GL_PROC(glGenBuffers),
        GL_PROC_ALIAS(glGenBuffersARB, glGenBuffers),
        GL_PROC(glGenLists),
        GL_PROC(glGenQueries),
        GL_PROC_ALIAS(glGenQueriesARB, glGenQueries),
        GL_PROC(glGenTextures),
        GL_PROC(glGenerateMipmap),
        GL_PROC_ALIAS(glGenerateMipmapEXT, glGenerateMipmap),
        GL_PROC(glGetBooleanv),
        GL_PROC(glGetBufferParameteriv),
        GL_PROC(glGetBufferParameteri64v),
        GL_PROC_ALIAS(glGetBufferParameterivARB, glGetBufferParameteriv),
        GL_PROC(glGetBufferPointerv),
        GL_PROC_ALIAS(glGetBufferPointervARB, glGetBufferPointerv),
        GL_PROC(glGetBufferSubData),
        GL_PROC_ALIAS(glGetBufferSubDataARB, glGetBufferSubData),
        GL_PROC(glGetDoublev),
        GL_PROC(glGetError),
        GL_PROC(glGetFloatv),
        GL_PROC(glGetIntegerv),
        GL_PROC(glGetQueryObjectiv),
        GL_PROC_ALIAS(glGetQueryObjectivARB, glGetQueryObjectiv),
        GL_PROC(glGetQueryObjectuiv),
        GL_PROC_ALIAS(glGetQueryObjectuivARB, glGetQueryObjectuiv),
        GL_PROC(glGetQueryObjecti64vEXT),
        GL_PROC(glGetQueryObjectui64vEXT),
        GL_PROC(glQueryCounter),
        GL_PROC(glGetQueryObjecti64v),
        GL_PROC(glGetQueryObjectui64v),
        GL_PROC(glGetString),
        GL_PROC(glGetStringi),
        GL_PROC(glGetTexParameterfv),
        GL_PROC(glHint),
        GL_PROC(glAreTexturesResident),
        GL_PROC(glIsTexture),
        GL_PROC(glPrioritizeTextures),
        GL_PROC(glGenVertexArrays),
        GL_PROC(glGenVertexArraysAPPLE),
        GL_PROC(glBindVertexArray),
        GL_PROC(glBindVertexArrayAPPLE),
        GL_PROC(glDeleteVertexArrays),
        GL_PROC_ALIAS(glDeleteVertexArraysAPPLE, glDeleteVertexArrays),
        GL_PROC(glIsVertexArray),
        GL_PROC_ALIAS(glIsVertexArrayAPPLE, glIsVertexArray),
        GL_PROC(glVertexAttribDivisor),
        GL_PROC_ALIAS(glVertexAttribDivisorARB, glVertexAttribDivisor),
        GL_PROC(glDrawArraysInstanced),
        GL_PROC_ALIAS(glDrawArraysInstancedARB, glDrawArraysInstanced),
        GL_PROC_ALIAS(glDrawArraysInstancedEXT, glDrawArraysInstanced),
        GL_PROC(glDrawElementsInstanced),
        GL_PROC_ALIAS(glDrawElementsInstancedARB, glDrawElementsInstanced),
        GL_PROC_ALIAS(glDrawElementsInstancedEXT, glDrawElementsInstanced),
        GL_PROC(glIsBuffer),
        GL_PROC_ALIAS(glIsBufferARB, glIsBuffer),
        GL_PROC(glIsEnabled),
        GL_PROC(glIsList),
        GL_PROC(glIsQuery),
        GL_PROC_ALIAS(glIsQueryARB, glIsQuery),
        GL_PROC(glLightModelfv),
        GL_PROC(glLightModeli),
        GL_PROC(glGetLightfv),
        GL_PROC(glGetLightiv),
        GL_PROC(glGetMaterialfv),
        GL_PROC(glGetMaterialiv),
        GL_PROC(glLightf),
        GL_PROC(glLightfv),
        GL_PROC(glLineWidth),
        GL_PROC(glLoadIdentity),
        GL_PROC(glLoadMatrixf),
        GL_PROC(glLoadTransposeMatrixf),
        GL_PROC_ALIAS(glLoadTransposeMatrixfARB, glLoadTransposeMatrixf),
        GL_PROC(glMapBuffer),
        GL_PROC_ALIAS(glMapBufferARB, glMapBuffer),
        GL_PROC(glMapBufferRange),
        GL_PROC(glMaterialf),
        GL_PROC(glMaterialfv),
        GL_PROC(glMatrixMode),
        GL_PROC(glMultMatrixf),
        GL_PROC(glMultTransposeMatrixf),
        GL_PROC_ALIAS(glMultTransposeMatrixfARB, glMultTransposeMatrixf),
        GL_PROC(glMultiDrawArrays),
        GL_PROC_ALIAS(glMultiDrawArraysEXT, glMultiDrawArrays),
        GL_PROC(glMultiDrawElements),
        GL_PROC_ALIAS(glMultiDrawElementsEXT, glMultiDrawElements),
        GL_PROC(glMultiTexCoord2f),
        GL_PROC_ALIAS(glMultiTexCoord2fARB, glMultiTexCoord2f),
        GL_PROC(glMultiTexCoord2fv),
        GL_PROC_ALIAS(glMultiTexCoord2fvARB, glMultiTexCoord2fv),
        GL_PROC(glNewList),
        GL_PROC(glNormal3f),
        GL_PROC(glNormal3fv),
        GL_PROC(glNormalPointer),
        GL_PROC(glOrtho),
        GL_PROC(glPixelStorei),
        GL_PROC(glPointParameterf),
        GL_PROC_ALIAS(glPointParameterfARB, glPointParameterf),
        GL_PROC(glPointParameterfv),
        GL_PROC_ALIAS(glPointParameterfvARB, glPointParameterfv),
        GL_PROC(glPointSize),
        GL_PROC(glPolygonMode),
        GL_PROC(glPolygonOffset),
        GL_PROC(glPolygonOffsetClamp),
        GL_PROC(glPolygonOffsetClampEXT),
        GL_PROC(glPopAttrib),
        GL_PROC(glPopMatrix),
        GL_PROC(glPushAttrib),
        GL_PROC(glPushMatrix),
        GL_PROC(glReadBuffer),
        GL_PROC(glReadPixels),
        GL_PROC(glRectf),
        GL_PROC(glRotatef),
        GL_PROC(glSampleCoverage),
        GL_PROC_ALIAS(glSampleCoverageARB, glSampleCoverage),
        GL_PROC(glScalef),
        GL_PROC(glScissor),
        GL_PROC(glSecondaryColor3f),
        GL_PROC_ALIAS(glSecondaryColor3fEXT, glSecondaryColor3f),
        GL_PROC(glSecondaryColor3fv),
        GL_PROC_ALIAS(glSecondaryColor3fvEXT, glSecondaryColor3fv),
        GL_PROC(glSecondaryColorPointer),
        GL_PROC_ALIAS(glSecondaryColorPointerEXT, glSecondaryColorPointer),
        GL_PROC(glShadeModel),
        GL_PROC(glStencilFunc),
        GL_PROC(glStencilMask),
        GL_PROC(glStencilOp),
        GL_PROC(glTexCoord1f),
        GL_PROC(glTexCoord2f),
        GL_PROC(glTexCoord2fv),
        GL_PROC(glTexCoord3f),
        GL_PROC(glTexCoord4f),
        GL_PROC(glTexCoord4fv),
        GL_PROC(glEdgeFlag),
        GL_PROC(glEdgeFlagv),
        GL_PROC(glLineStipple),
        GL_PROC(glRasterPos2f),
        GL_PROC(glRasterPos2i),
        GL_PROC(glRasterPos2fv),
        GL_PROC(glRasterPos3f),
        GL_PROC(glRasterPos3fv),
        GL_PROC(glWindowPos2i),
        GL_PROC_ALIAS(glWindowPos2iARB, glWindowPos2i),
        GL_PROC(glWindowPos2f),
        GL_PROC_ALIAS(glWindowPos2fARB, glWindowPos2f),
        GL_PROC(glWindowPos3f),
        GL_PROC_ALIAS(glWindowPos3fARB, glWindowPos3f),
        GL_PROC(glLogicOp),
        GL_PROC(glClearAccum),
        GL_PROC(glPixelTransferi),
        GL_PROC(glPixelTransferf),
        GL_PROC(glPixelMapfv),
        GL_PROC(glPixelMapuiv),
        GL_PROC(glPushClientAttrib),
        GL_PROC(glPopClientAttrib),
        GL_PROC(glGetPointerv),
        GL_PROC(glInterleavedArrays),
        GL_PROC(glPixelMapusv),
        GL_PROC(glGetPixelMapfv),
        GL_PROC(glGetPixelMapuiv),
        GL_PROC(glGetPixelMapusv),
        GL_PROC(glFeedbackBuffer),
        GL_PROC(glEdgeFlagPointer),
        GL_PROC(glIndexPointer),
        GL_PROC(glPolygonStipple),
        GL_PROC(glGetPolygonStipple),
        GL_PROC(glTexGeni),
        GL_PROC(glTexGenf),
        GL_PROC(glTexGenfv),
        GL_PROC(glTexGend),
        GL_PROC(glTexGeniv),
        GL_PROC(glTexGendv),
        GL_PROC(glGetTexGenfv),
        GL_PROC(glGetTexGeniv),
        GL_PROC(glGetTexGendv),
        GL_PROC(glTexImage1D),
        GL_PROC(glTexSubImage1D),
        GL_PROC(glCopyTexImage1D),
        GL_PROC(glCopyTexSubImage1D),
        GL_PROC(glTexImage3D),
        GL_PROC_ALIAS(glTexImage3DEXT, glTexImage3D),
        GL_PROC(glTexSubImage3D),
        GL_PROC(glCopyTexSubImage3D),
        GL_PROC_ALIAS(glCopyTexSubImage3DEXT, glCopyTexSubImage3D),
        GL_PROC_ALIAS(glTexSubImage3DEXT, glTexSubImage3D),
        GL_PROC(glBitmap),
        GL_PROC(glDrawPixels),
        GL_PROC(glCopyPixels),
        GL_PROC(glAccum),
        GL_PROC(glArrayElementEXT),
        GL_PROC(glLockArraysEXT),
        GL_PROC(glUnlockArraysEXT),
        GL_PROC(glDrawArraysEXT),
        GL_PROC(glGetPointervEXT),
        GL_PROC(glVertexPointerEXT),
        GL_PROC(glNormalPointerEXT),
        GL_PROC(glColorPointerEXT),
        GL_PROC(glIndexPointerEXT),
        GL_PROC(glTexCoordPointerEXT),
        GL_PROC(glEdgeFlagPointerEXT),
        GL_PROC(glRenderMode),
        GL_PROC(glSelectBuffer),
        GL_PROC(glInitNames),
        GL_PROC(glPushName),
        GL_PROC(glPopName),
        GL_PROC(glLoadName),
        GL_PROC(glPassThrough),
        GL_PROC(glMap1f),
        GL_PROC(glMap1d),
        GL_PROC(glMap2f),
        GL_PROC(glMap2d),
        GL_PROC(glGetMapfv),
        GL_PROC(glGetMapdv),
        GL_PROC(glGetMapiv),
        GL_PROC(glEvalCoord1f),
        GL_PROC(glEvalCoord1d),
        GL_PROC(glEvalCoord1fv),
        GL_PROC(glEvalCoord1dv),
        GL_PROC(glEvalCoord2f),
        GL_PROC(glEvalCoord2d),
        GL_PROC(glEvalCoord2fv),
        GL_PROC(glEvalCoord2dv),
        GL_PROC(glEvalPoint1),
        GL_PROC(glEvalPoint2),
        GL_PROC(glMapGrid1f),
        GL_PROC(glMapGrid1d),
        GL_PROC(glMapGrid2f),
        GL_PROC(glMapGrid2d),
        GL_PROC(glEvalMesh1),
        GL_PROC(glEvalMesh2),
        GL_PROC(glPixelZoom),
        GL_PROC(glCopyTexImage2D),
        GL_PROC(glGetTexLevelParameteriv),
        GL_PROC(glGetTexLevelParameterfv),
        GL_PROC(glPixelStoref),
        GL_PROC(glGetQueryiv),
        GL_PROC_ALIAS(glGetQueryivARB, glGetQueryiv),
        GL_PROC(glStencilFuncSeparate),
        GL_PROC(glStencilOpSeparate),
        GL_PROC(glStencilMaskSeparate),
        GL_PROC(glScaled),
        GL_PROC(glLoadMatrixd),
        GL_PROC(glMultMatrixd),
        GL_PROC(glTexCoordPointer),
        GL_PROC(glTexEnvf),
        GL_PROC(glTexEnvfv),
        GL_PROC(glTexEnvi),
        GL_PROC(glTexImage2D),
        GL_PROC(glTexParameterf),
        GL_PROC(glTexParameteriv),
        GL_PROC(glTexParameterfv),
        GL_PROC(glTexParameteri),
        GL_PROC(glTexSubImage2D),
        GL_PROC(glTranslatef),
        GL_PROC(glUnmapBuffer),
        GL_PROC_ALIAS(glUnmapBufferARB, glUnmapBuffer),
        GL_PROC(glVertex2d),
        GL_PROC(glVertex2f),
        GL_PROC(glVertex2fv),
        GL_PROC(glVertex2i),
        GL_PROC(glVertex3d),
        GL_PROC(glVertex3f),
        GL_PROC(glVertex3fv),
        GL_PROC(glVertex4d),
        GL_PROC(glVertex4f),
        GL_PROC(glVertex4fv),
        GL_PROC(glVertexPointer),
        GL_PROC(glViewport),
        // FBO (EXT_framebuffer_object / GL 3.0)
        GL_PROC(glGenFramebuffers),
        GL_PROC_ALIAS(glGenFramebuffersEXT, glGenFramebuffers),
        GL_PROC(glDeleteFramebuffers),
        GL_PROC_ALIAS(glDeleteFramebuffersEXT, glDeleteFramebuffers),
        GL_PROC(glBindFramebuffer),
        GL_PROC_ALIAS(glBindFramebufferEXT, glBindFramebuffer),
        GL_PROC(glFramebufferTexture2D),
        GL_PROC_ALIAS(glFramebufferTexture2DEXT, glFramebufferTexture2D),
        GL_PROC(glCheckFramebufferStatus),
        GL_PROC_ALIAS(glCheckFramebufferStatusEXT, glCheckFramebufferStatus),
        GL_PROC(glIsFramebuffer),
        GL_PROC_ALIAS(glIsFramebufferEXT, glIsFramebuffer),
        GL_PROC(glFramebufferTexture1D),
        GL_PROC_ALIAS(glFramebufferTexture1DEXT, glFramebufferTexture1D),
        GL_PROC(glFramebufferTexture3D),
        GL_PROC_ALIAS(glFramebufferTexture3DEXT, glFramebufferTexture3D),
        GL_PROC(glFramebufferTextureLayer),
        GL_PROC(glFramebufferTexture),
        GL_PROC(glFramebufferRenderbuffer),
        GL_PROC_ALIAS(glFramebufferRenderbufferEXT, glFramebufferRenderbuffer),
        GL_PROC(glGetFramebufferAttachmentParameteriv),
        GL_PROC(glFramebufferParameteri),
        GL_PROC(glGetFramebufferParameteriv),
        GL_PROC_ALIAS(glGetFramebufferAttachmentParameterivEXT, glGetFramebufferAttachmentParameteriv),
        GL_PROC(glBlitFramebuffer),
        GL_PROC_ALIAS(glBlitFramebufferEXT, glBlitFramebuffer),
        GL_PROC(glGenRenderbuffers),
        GL_PROC_ALIAS(glGenRenderbuffersEXT, glGenRenderbuffers),
        GL_PROC(glDeleteRenderbuffers),
        GL_PROC_ALIAS(glDeleteRenderbuffersEXT, glDeleteRenderbuffers),
        GL_PROC(glBindRenderbuffer),
        GL_PROC_ALIAS(glBindRenderbufferEXT, glBindRenderbuffer),
        GL_PROC(glIsRenderbuffer),
        GL_PROC(glGenSamplers),
        GL_PROC(glDeleteSamplers),
        GL_PROC(glIsSampler),
        GL_PROC(glBindSampler),
        GL_PROC(glSamplerParameteri),
        GL_PROC(glSamplerParameterf),
        GL_PROC(glSamplerParameteriv),
        GL_PROC(glSamplerParameterfv),
        GL_PROC(glSamplerParameterIiv),
        GL_PROC(glSamplerParameterIuiv),
        GL_PROC(glGetSamplerParameteriv),
        GL_PROC(glGetSamplerParameterfv),
        GL_PROC(glGetSamplerParameterIiv),
        GL_PROC(glGetSamplerParameterIuiv),
        GL_PROC(glTexStorage1D),
        GL_PROC(glTexStorage2D),
        GL_PROC(glTexStorage3D),
        GL_PROC(glTexStorage2DMultisample),
        GL_PROC(glTexStorage3DMultisample),
        GL_PROC(glTexImage2DMultisample),
        GL_PROC(glTexImage3DMultisample),
        GL_PROC(glGetMultisamplefv),
        GL_PROC(glSampleMaski),
        GL_PROC_ALIAS(glIsRenderbufferEXT, glIsRenderbuffer),
        GL_PROC(glRenderbufferStorage),
        GL_PROC_ALIAS(glRenderbufferStorageEXT, glRenderbufferStorage),
        GL_PROC(glRenderbufferStorageMultisample),
        GL_PROC_ALIAS(glRenderbufferStorageMultisampleEXT, glRenderbufferStorageMultisample),
        GL_PROC(glGetRenderbufferParameteriv),
        GL_PROC_ALIAS(glGetRenderbufferParameterivEXT, glGetRenderbufferParameteriv),
        GL_PROC(glGetTexImage),
        // GL 2.0 / 2.1 programmable entry points
        GL_PROC(glCreateShader),
        GL_PROC(glShaderSource),
        GL_PROC(glCompileShader),
        GL_PROC(glDeleteShader),
        GL_PROC(glIsShader),
        GL_PROC(glGetShaderiv),
        GL_PROC(glGetShaderInfoLog),
        GL_PROC(glGetShaderSource),
        GL_PROC(glGetShaderPrecisionFormat),
        GL_PROC(glReleaseShaderCompiler),
        GL_PROC(glShaderBinary),
        GL_PROC(glSpecializeShader),
        GL_PROC_ALIAS(glSpecializeShaderARB, glSpecializeShader),
        GL_PROC(glCreateProgram),
        GL_PROC(glAttachShader),
        GL_PROC(glDetachShader),
        GL_PROC(glLinkProgram),
        GL_PROC(glUseProgram),
        GL_PROC(glValidateProgram),
        GL_PROC(glDeleteProgram),
        GL_PROC(glIsProgram),
        GL_PROC(glGetProgramiv),
        GL_PROC(glGetProgramInfoLog),
        GL_PROC(glGetAttachedShaders),
        GL_PROC(glBindAttribLocation),
        GL_PROC(glGetAttribLocation),
        GL_PROC(glGetActiveAttrib),
        GL_PROC(glGetUniformLocation),
        GL_PROC(glGetActiveUniform),
        GL_PROC(glGetUniformfv),
        GL_PROC(glGetUniformiv),
        GL_PROC(glUniform1f),
        GL_PROC(glUniform2f),
        GL_PROC(glUniform3f),
        GL_PROC(glUniform4f),
        GL_PROC(glUniform1i),
        GL_PROC(glUniform2i),
        GL_PROC(glUniform3i),
        GL_PROC(glUniform4i),
        GL_PROC(glUniform1fv),
        GL_PROC(glUniform2fv),
        GL_PROC(glUniform3fv),
        GL_PROC(glUniform4fv),
        GL_PROC(glUniform1iv),
        GL_PROC(glUniform2iv),
        GL_PROC(glUniform3iv),
        GL_PROC(glUniform4iv),
        GL_PROC(glUniform1ui),
        GL_PROC_ALIAS(glUniform1uiEXT, glUniform1ui),
        GL_PROC(glUniform2ui),
        GL_PROC_ALIAS(glUniform2uiEXT, glUniform2ui),
        GL_PROC(glUniform3ui),
        GL_PROC_ALIAS(glUniform3uiEXT, glUniform3ui),
        GL_PROC(glUniform4ui),
        GL_PROC_ALIAS(glUniform4uiEXT, glUniform4ui),
        GL_PROC(glUniform1uiv),
        GL_PROC_ALIAS(glUniform1uivEXT, glUniform1uiv),
        GL_PROC(glUniform2uiv),
        GL_PROC_ALIAS(glUniform2uivEXT, glUniform2uiv),
        GL_PROC(glUniform3uiv),
        GL_PROC_ALIAS(glUniform3uivEXT, glUniform3uiv),
        GL_PROC(glUniform4uiv),
        GL_PROC_ALIAS(glUniform4uivEXT, glUniform4uiv),
        GL_PROC(glGetUniformuiv),
        GL_PROC_ALIAS(glGetUniformuivEXT, glGetUniformuiv),
        GL_PROC(glBindFragDataLocation),
        GL_PROC_ALIAS(glBindFragDataLocationEXT, glBindFragDataLocation),
        GL_PROC(glGetFragDataLocation),
        GL_PROC_ALIAS(glGetFragDataLocationEXT, glGetFragDataLocation),
        GL_PROC(glBindFragDataLocationIndexed),
        GL_PROC(glGetFragDataIndex),
        GL_PROC(glUniformMatrix2fv),
        GL_PROC(glUniformMatrix3fv),
        GL_PROC(glUniformMatrix4fv),
        GL_PROC(glUniformMatrix2x3fv),
        GL_PROC(glUniformMatrix3x2fv),
        GL_PROC(glUniformMatrix2x4fv),
        GL_PROC(glUniformMatrix4x2fv),
        GL_PROC(glUniformMatrix3x4fv),
        GL_PROC(glUniformMatrix4x3fv),
        GL_PROC_ALIAS(glCreateShaderObjectARB, glCreateShader),
        GL_PROC_ALIAS(glShaderSourceARB, glShaderSource),
        GL_PROC_ALIAS(glCompileShaderARB, glCompileShader),
        GL_PROC_ALIAS(glCreateProgramObjectARB, glCreateProgram),
        GL_PROC_ALIAS(glAttachObjectARB, glAttachShader),
        GL_PROC_ALIAS(glDetachObjectARB, glDetachShader),
        GL_PROC_ALIAS(glLinkProgramARB, glLinkProgram),
        GL_PROC_ALIAS(glUseProgramObjectARB, glUseProgram),
        GL_PROC_ALIAS(glValidateProgramARB, glValidateProgram),
        GL_PROC_ALIAS(glGetAttachedObjectsARB, glGetAttachedShaders),
        GL_PROC_ALIAS(glGetShaderSourceARB, glGetShaderSource),
        GL_PROC_ALIAS(glGetUniformLocationARB, glGetUniformLocation),
        GL_PROC_ALIAS(glGetActiveUniformARB, glGetActiveUniform),
        GL_PROC_ALIAS(glGetUniformfvARB, glGetUniformfv),
        GL_PROC_ALIAS(glGetUniformivARB, glGetUniformiv),
        GL_PROC_ALIAS(glBindAttribLocationARB, glBindAttribLocation),
        GL_PROC_ALIAS(glGetActiveAttribARB, glGetActiveAttrib),
        GL_PROC_ALIAS(glGetAttribLocationARB, glGetAttribLocation),
        GL_PROC_ALIAS(glUniform1fARB, glUniform1f),
        GL_PROC_ALIAS(glUniform2fARB, glUniform2f),
        GL_PROC_ALIAS(glUniform3fARB, glUniform3f),
        GL_PROC_ALIAS(glUniform4fARB, glUniform4f),
        GL_PROC_ALIAS(glUniform1iARB, glUniform1i),
        GL_PROC_ALIAS(glUniform2iARB, glUniform2i),
        GL_PROC_ALIAS(glUniform3iARB, glUniform3i),
        GL_PROC_ALIAS(glUniform4iARB, glUniform4i),
        GL_PROC_ALIAS(glUniform1fvARB, glUniform1fv),
        GL_PROC_ALIAS(glUniform2fvARB, glUniform2fv),
        GL_PROC_ALIAS(glUniform3fvARB, glUniform3fv),
        GL_PROC_ALIAS(glUniform4fvARB, glUniform4fv),
        GL_PROC_ALIAS(glUniform1ivARB, glUniform1iv),
        GL_PROC_ALIAS(glUniform2ivARB, glUniform2iv),
        GL_PROC_ALIAS(glUniform3ivARB, glUniform3iv),
        GL_PROC_ALIAS(glUniform4ivARB, glUniform4iv),
        GL_PROC_ALIAS(glUniformMatrix2fvARB, glUniformMatrix2fv),
        GL_PROC_ALIAS(glUniformMatrix3fvARB, glUniformMatrix3fv),
        GL_PROC_ALIAS(glUniformMatrix4fvARB, glUniformMatrix4fv),
        GL_PROC(glDeleteObjectARB),
        GL_PROC(glGetHandleARB),
        GL_PROC(glGetObjectParameterivARB),
        GL_PROC(glGetObjectParameterfvARB),
        GL_PROC(glGetInfoLogARB),
        GL_PROC(glVertexAttribPointer),
        GL_PROC_ALIAS(glVertexAttribPointerARB, glVertexAttribPointer),
        GL_PROC(glEnableVertexAttribArray),
        GL_PROC_ALIAS(glEnableVertexAttribArrayARB, glEnableVertexAttribArray),
        GL_PROC(glDisableVertexAttribArray),
        GL_PROC_ALIAS(glDisableVertexAttribArrayARB, glDisableVertexAttribArray),
        GL_PROC(glVertexAttrib1f),
        GL_PROC_ALIAS(glVertexAttrib1fARB, glVertexAttrib1f),
        GL_PROC(glVertexAttrib2f),
        GL_PROC_ALIAS(glVertexAttrib2fARB, glVertexAttrib2f),
        GL_PROC(glVertexAttrib3f),
        GL_PROC_ALIAS(glVertexAttrib3fARB, glVertexAttrib3f),
        GL_PROC(glVertexAttrib4f),
        GL_PROC_ALIAS(glVertexAttrib4fARB, glVertexAttrib4f),
        GL_PROC(glVertexAttrib1fv),
        GL_PROC_ALIAS(glVertexAttrib1fvARB, glVertexAttrib1fv),
        GL_PROC(glVertexAttrib2fv),
        GL_PROC_ALIAS(glVertexAttrib2fvARB, glVertexAttrib2fv),
        GL_PROC(glVertexAttrib3fv),
        GL_PROC_ALIAS(glVertexAttrib3fvARB, glVertexAttrib3fv),
        GL_PROC(glVertexAttrib4fv),
        GL_PROC_ALIAS(glVertexAttrib4fvARB, glVertexAttrib4fv),
        GL_PROC(glGetVertexAttribfv),
        GL_PROC_ALIAS(glGetVertexAttribfvARB, glGetVertexAttribfv),
        GL_PROC(glGetVertexAttribdv),
        GL_PROC_ALIAS(glGetVertexAttribdvARB, glGetVertexAttribdv),
        GL_PROC(glGetVertexAttribPointerv),
        GL_PROC_ALIAS(glGetVertexAttribPointervARB, glGetVertexAttribPointerv),
        GL_PROC(glGetVertexAttribiv),
        GL_PROC_ALIAS(glGetVertexAttribivARB, glGetVertexAttribiv),
        // GL 1.0 - 2.1 type variants, raster position and parameter calls
        GL_PROC(glClearIndex),
        GL_PROC(glColor3b),
        GL_PROC(glColor3bv),
        GL_PROC(glColor3dv),
        GL_PROC(glColor3i),
        GL_PROC(glColor3iv),
        GL_PROC(glColor3s),
        GL_PROC(glColor3sv),
        GL_PROC(glColor3ubv),
        GL_PROC(glColor3ui),
        GL_PROC(glColor3uiv),
        GL_PROC(glColor3us),
        GL_PROC(glColor3usv),
        GL_PROC(glColor4b),
        GL_PROC(glColor4bv),
        GL_PROC(glColor4dv),
        GL_PROC(glColor4i),
        GL_PROC(glColor4iv),
        GL_PROC(glColor4s),
        GL_PROC(glColor4sv),
        GL_PROC(glColor4ui),
        GL_PROC(glColor4uiv),
        GL_PROC(glColor4us),
        GL_PROC(glColor4usv),
        GL_PROC(glFogCoordd),
        GL_PROC_ALIAS(glFogCoorddEXT, glFogCoordd),
        GL_PROC(glFogCoorddv),
        GL_PROC_ALIAS(glFogCoorddvEXT, glFogCoorddv),
        GL_PROC(glFogiv),
        GL_PROC(glGetTexEnvfv),
        GL_PROC(glGetTexEnviv),
        GL_PROC(glGetTexParameteriv),
        GL_PROC(glIndexMask),
        GL_PROC(glIndexd),
        GL_PROC(glIndexdv),
        GL_PROC(glIndexf),
        GL_PROC(glIndexfv),
        GL_PROC(glIndexi),
        GL_PROC(glIndexiv),
        GL_PROC(glIndexs),
        GL_PROC(glIndexsv),
        GL_PROC(glIndexub),
        GL_PROC(glIndexubv),
        GL_PROC(glLightModelf),
        GL_PROC(glLightModeliv),
        GL_PROC(glLighti),
        GL_PROC(glLightiv),
        GL_PROC(glLoadTransposeMatrixd),
        GL_PROC(glMateriali),
        GL_PROC(glMaterialiv),
        GL_PROC(glMultTransposeMatrixd),
        GL_PROC(glMultiTexCoord1d),
        GL_PROC_ALIAS(glMultiTexCoord1dARB, glMultiTexCoord1d),
        GL_PROC(glMultiTexCoord1dv),
        GL_PROC_ALIAS(glMultiTexCoord1dvARB, glMultiTexCoord1dv),
        GL_PROC(glMultiTexCoord1f),
        GL_PROC_ALIAS(glMultiTexCoord1fARB, glMultiTexCoord1f),
        GL_PROC(glMultiTexCoord1fv),
        GL_PROC_ALIAS(glMultiTexCoord1fvARB, glMultiTexCoord1fv),
        GL_PROC(glMultiTexCoord1i),
        GL_PROC_ALIAS(glMultiTexCoord1iARB, glMultiTexCoord1i),
        GL_PROC(glMultiTexCoord1iv),
        GL_PROC_ALIAS(glMultiTexCoord1ivARB, glMultiTexCoord1iv),
        GL_PROC(glMultiTexCoord1s),
        GL_PROC_ALIAS(glMultiTexCoord1sARB, glMultiTexCoord1s),
        GL_PROC(glMultiTexCoord1sv),
        GL_PROC_ALIAS(glMultiTexCoord1svARB, glMultiTexCoord1sv),
        GL_PROC(glMultiTexCoord2d),
        GL_PROC_ALIAS(glMultiTexCoord2dARB, glMultiTexCoord2d),
        GL_PROC(glMultiTexCoord2dv),
        GL_PROC_ALIAS(glMultiTexCoord2dvARB, glMultiTexCoord2dv),
        GL_PROC(glMultiTexCoord2i),
        GL_PROC_ALIAS(glMultiTexCoord2iARB, glMultiTexCoord2i),
        GL_PROC(glMultiTexCoord2iv),
        GL_PROC_ALIAS(glMultiTexCoord2ivARB, glMultiTexCoord2iv),
        GL_PROC(glMultiTexCoord2s),
        GL_PROC_ALIAS(glMultiTexCoord2sARB, glMultiTexCoord2s),
        GL_PROC(glMultiTexCoord2sv),
        GL_PROC_ALIAS(glMultiTexCoord2svARB, glMultiTexCoord2sv),
        GL_PROC(glMultiTexCoord3d),
        GL_PROC_ALIAS(glMultiTexCoord3dARB, glMultiTexCoord3d),
        GL_PROC(glMultiTexCoord3dv),
        GL_PROC_ALIAS(glMultiTexCoord3dvARB, glMultiTexCoord3dv),
        GL_PROC(glMultiTexCoord3f),
        GL_PROC_ALIAS(glMultiTexCoord3fARB, glMultiTexCoord3f),
        GL_PROC(glMultiTexCoord3fv),
        GL_PROC_ALIAS(glMultiTexCoord3fvARB, glMultiTexCoord3fv),
        GL_PROC(glMultiTexCoord3i),
        GL_PROC_ALIAS(glMultiTexCoord3iARB, glMultiTexCoord3i),
        GL_PROC(glMultiTexCoord3iv),
        GL_PROC_ALIAS(glMultiTexCoord3ivARB, glMultiTexCoord3iv),
        GL_PROC(glMultiTexCoord3s),
        GL_PROC_ALIAS(glMultiTexCoord3sARB, glMultiTexCoord3s),
        GL_PROC(glMultiTexCoord3sv),
        GL_PROC_ALIAS(glMultiTexCoord3svARB, glMultiTexCoord3sv),
        GL_PROC(glMultiTexCoord4d),
        GL_PROC_ALIAS(glMultiTexCoord4dARB, glMultiTexCoord4d),
        GL_PROC(glMultiTexCoord4dv),
        GL_PROC_ALIAS(glMultiTexCoord4dvARB, glMultiTexCoord4dv),
        GL_PROC(glMultiTexCoord4f),
        GL_PROC_ALIAS(glMultiTexCoord4fARB, glMultiTexCoord4f),
        GL_PROC(glMultiTexCoord4fv),
        GL_PROC_ALIAS(glMultiTexCoord4fvARB, glMultiTexCoord4fv),
        GL_PROC(glMultiTexCoord4i),
        GL_PROC_ALIAS(glMultiTexCoord4iARB, glMultiTexCoord4i),
        GL_PROC(glMultiTexCoord4iv),
        GL_PROC_ALIAS(glMultiTexCoord4ivARB, glMultiTexCoord4iv),
        GL_PROC(glMultiTexCoord4s),
        GL_PROC_ALIAS(glMultiTexCoord4sARB, glMultiTexCoord4s),
        GL_PROC(glMultiTexCoord4sv),
        GL_PROC_ALIAS(glMultiTexCoord4svARB, glMultiTexCoord4sv),
        GL_PROC(glNormal3b),
        GL_PROC(glNormal3bv),
        GL_PROC(glNormal3d),
        GL_PROC(glNormal3dv),
        GL_PROC(glNormal3i),
        GL_PROC(glNormal3iv),
        GL_PROC(glNormal3s),
        GL_PROC(glNormal3sv),
        GL_PROC(glPointParameteri),
        GL_PROC(glPointParameteriv),
        GL_PROC(glRasterPos2d),
        GL_PROC(glRasterPos2dv),
        GL_PROC(glRasterPos2iv),
        GL_PROC(glRasterPos2s),
        GL_PROC(glRasterPos2sv),
        GL_PROC(glRasterPos3d),
        GL_PROC(glRasterPos3dv),
        GL_PROC(glRasterPos3i),
        GL_PROC(glRasterPos3iv),
        GL_PROC(glRasterPos3s),
        GL_PROC(glRasterPos3sv),
        GL_PROC(glRasterPos4d),
        GL_PROC(glRasterPos4dv),
        GL_PROC(glRasterPos4f),
        GL_PROC(glRasterPos4fv),
        GL_PROC(glRasterPos4i),
        GL_PROC(glRasterPos4iv),
        GL_PROC(glRasterPos4s),
        GL_PROC(glRasterPos4sv),
        GL_PROC(glRectd),
        GL_PROC(glRectdv),
        GL_PROC(glRectfv),
        GL_PROC(glRecti),
        GL_PROC(glRectiv),
        GL_PROC(glRects),
        GL_PROC(glRectsv),
        GL_PROC(glRotated),
        GL_PROC(glSecondaryColor3b),
        GL_PROC_ALIAS(glSecondaryColor3bEXT, glSecondaryColor3b),
        GL_PROC(glSecondaryColor3bv),
        GL_PROC_ALIAS(glSecondaryColor3bvEXT, glSecondaryColor3bv),
        GL_PROC(glSecondaryColor3d),
        GL_PROC_ALIAS(glSecondaryColor3dEXT, glSecondaryColor3d),
        GL_PROC(glSecondaryColor3dv),
        GL_PROC_ALIAS(glSecondaryColor3dvEXT, glSecondaryColor3dv),
        GL_PROC(glSecondaryColor3i),
        GL_PROC_ALIAS(glSecondaryColor3iEXT, glSecondaryColor3i),
        GL_PROC(glSecondaryColor3iv),
        GL_PROC_ALIAS(glSecondaryColor3ivEXT, glSecondaryColor3iv),
        GL_PROC(glSecondaryColor3s),
        GL_PROC_ALIAS(glSecondaryColor3sEXT, glSecondaryColor3s),
        GL_PROC(glSecondaryColor3sv),
        GL_PROC_ALIAS(glSecondaryColor3svEXT, glSecondaryColor3sv),
        GL_PROC(glSecondaryColor3ub),
        GL_PROC_ALIAS(glSecondaryColor3ubEXT, glSecondaryColor3ub),
        GL_PROC(glSecondaryColor3ubv),
        GL_PROC_ALIAS(glSecondaryColor3ubvEXT, glSecondaryColor3ubv),
        GL_PROC(glSecondaryColor3ui),
        GL_PROC_ALIAS(glSecondaryColor3uiEXT, glSecondaryColor3ui),
        GL_PROC(glSecondaryColor3uiv),
        GL_PROC_ALIAS(glSecondaryColor3uivEXT, glSecondaryColor3uiv),
        GL_PROC(glSecondaryColor3us),
        GL_PROC_ALIAS(glSecondaryColor3usEXT, glSecondaryColor3us),
        GL_PROC(glSecondaryColor3usv),
        GL_PROC_ALIAS(glSecondaryColor3usvEXT, glSecondaryColor3usv),
        GL_PROC(glTexCoord1d),
        GL_PROC(glTexCoord1dv),
        GL_PROC(glTexCoord1fv),
        GL_PROC(glTexCoord1i),
        GL_PROC(glTexCoord1iv),
        GL_PROC(glTexCoord1s),
        GL_PROC(glTexCoord1sv),
        GL_PROC(glTexCoord2d),
        GL_PROC(glTexCoord2dv),
        GL_PROC(glTexCoord2i),
        GL_PROC(glTexCoord2iv),
        GL_PROC(glTexCoord2s),
        GL_PROC(glTexCoord2sv),
        GL_PROC(glTexCoord3d),
        GL_PROC(glTexCoord3dv),
        GL_PROC(glTexCoord3fv),
        GL_PROC(glTexCoord3i),
        GL_PROC(glTexCoord3iv),
        GL_PROC(glTexCoord3s),
        GL_PROC(glTexCoord3sv),
        GL_PROC(glTexCoord4d),
        GL_PROC(glTexCoord4dv),
        GL_PROC(glTexCoord4i),
        GL_PROC(glTexCoord4iv),
        GL_PROC(glTexCoord4s),
        GL_PROC(glTexCoord4sv),
        GL_PROC(glTexEnviv),
        GL_PROC(glTranslated),
        GL_PROC(glVertex2dv),
        GL_PROC(glVertex2iv),
        GL_PROC(glVertex2s),
        GL_PROC(glVertex2sv),
        GL_PROC(glVertex3dv),
        GL_PROC(glVertex3i),
        GL_PROC(glVertex3iv),
        GL_PROC(glVertex3s),
        GL_PROC(glVertex3sv),
        GL_PROC(glVertex4dv),
        GL_PROC(glVertex4i),
        GL_PROC(glVertex4iv),
        GL_PROC(glVertex4s),
        GL_PROC(glVertex4sv),
        GL_PROC(glVertexAttrib1d),
        GL_PROC_ALIAS(glVertexAttrib1dARB, glVertexAttrib1d),
        GL_PROC(glVertexAttrib1dv),
        GL_PROC_ALIAS(glVertexAttrib1dvARB, glVertexAttrib1dv),
        GL_PROC(glVertexAttrib1s),
        GL_PROC_ALIAS(glVertexAttrib1sARB, glVertexAttrib1s),
        GL_PROC(glVertexAttrib1sv),
        GL_PROC_ALIAS(glVertexAttrib1svARB, glVertexAttrib1sv),
        GL_PROC(glVertexAttrib2d),
        GL_PROC_ALIAS(glVertexAttrib2dARB, glVertexAttrib2d),
        GL_PROC(glVertexAttrib2dv),
        GL_PROC_ALIAS(glVertexAttrib2dvARB, glVertexAttrib2dv),
        GL_PROC(glVertexAttrib2s),
        GL_PROC_ALIAS(glVertexAttrib2sARB, glVertexAttrib2s),
        GL_PROC(glVertexAttrib2sv),
        GL_PROC_ALIAS(glVertexAttrib2svARB, glVertexAttrib2sv),
        GL_PROC(glVertexAttrib3d),
        GL_PROC_ALIAS(glVertexAttrib3dARB, glVertexAttrib3d),
        GL_PROC(glVertexAttrib3dv),
        GL_PROC_ALIAS(glVertexAttrib3dvARB, glVertexAttrib3dv),
        GL_PROC(glVertexAttrib3s),
        GL_PROC_ALIAS(glVertexAttrib3sARB, glVertexAttrib3s),
        GL_PROC(glVertexAttrib3sv),
        GL_PROC_ALIAS(glVertexAttrib3svARB, glVertexAttrib3sv),
        GL_PROC(glVertexAttrib4Nbv),
        GL_PROC_ALIAS(glVertexAttrib4NbvARB, glVertexAttrib4Nbv),
        GL_PROC(glVertexAttrib4Niv),
        GL_PROC_ALIAS(glVertexAttrib4NivARB, glVertexAttrib4Niv),
        GL_PROC(glVertexAttrib4Nsv),
        GL_PROC_ALIAS(glVertexAttrib4NsvARB, glVertexAttrib4Nsv),
        GL_PROC(glVertexAttrib4Nub),
        GL_PROC_ALIAS(glVertexAttrib4NubARB, glVertexAttrib4Nub),
        GL_PROC(glVertexAttrib4Nubv),
        GL_PROC_ALIAS(glVertexAttrib4NubvARB, glVertexAttrib4Nubv),
        GL_PROC(glVertexAttrib4Nuiv),
        GL_PROC_ALIAS(glVertexAttrib4NuivARB, glVertexAttrib4Nuiv),
        GL_PROC(glVertexAttrib4Nusv),
        GL_PROC_ALIAS(glVertexAttrib4NusvARB, glVertexAttrib4Nusv),
        GL_PROC(glVertexAttrib4bv),
        GL_PROC_ALIAS(glVertexAttrib4bvARB, glVertexAttrib4bv),
        GL_PROC(glVertexAttrib4d),
        GL_PROC_ALIAS(glVertexAttrib4dARB, glVertexAttrib4d),
        GL_PROC(glVertexAttrib4dv),
        GL_PROC_ALIAS(glVertexAttrib4dvARB, glVertexAttrib4dv),
        GL_PROC(glVertexAttrib4iv),
        GL_PROC_ALIAS(glVertexAttrib4ivARB, glVertexAttrib4iv),
        GL_PROC(glVertexAttrib4s),
        GL_PROC_ALIAS(glVertexAttrib4sARB, glVertexAttrib4s),
        GL_PROC(glVertexAttrib4sv),
        GL_PROC_ALIAS(glVertexAttrib4svARB, glVertexAttrib4sv),
        GL_PROC(glVertexAttrib4ubv),
        GL_PROC(glVertexAttribP1ui),
        GL_PROC(glVertexAttribP1uiv),
        GL_PROC(glVertexAttribP2ui),
        GL_PROC(glVertexAttribP2uiv),
        GL_PROC(glVertexAttribP3ui),
        GL_PROC(glVertexAttribP3uiv),
        GL_PROC(glVertexAttribP4ui),
        GL_PROC(glVertexAttribP4uiv),
        GL_PROC(glVertexP2ui),
        GL_PROC(glVertexP2uiv),
        GL_PROC(glVertexP3ui),
        GL_PROC(glVertexP3uiv),
        GL_PROC(glVertexP4ui),
        GL_PROC(glVertexP4uiv),
        GL_PROC(glTexCoordP1ui),
        GL_PROC(glTexCoordP1uiv),
        GL_PROC(glTexCoordP2ui),
        GL_PROC(glTexCoordP2uiv),
        GL_PROC(glTexCoordP3ui),
        GL_PROC(glTexCoordP3uiv),
        GL_PROC(glTexCoordP4ui),
        GL_PROC(glTexCoordP4uiv),
        GL_PROC(glMultiTexCoordP1ui),
        GL_PROC(glMultiTexCoordP1uiv),
        GL_PROC(glMultiTexCoordP2ui),
        GL_PROC(glMultiTexCoordP2uiv),
        GL_PROC(glMultiTexCoordP3ui),
        GL_PROC(glMultiTexCoordP3uiv),
        GL_PROC(glMultiTexCoordP4ui),
        GL_PROC(glMultiTexCoordP4uiv),
        GL_PROC(glColorP3ui),
        GL_PROC(glColorP3uiv),
        GL_PROC(glColorP4ui),
        GL_PROC(glColorP4uiv),
        GL_PROC(glNormalP3ui),
        GL_PROC(glNormalP3uiv),
        GL_PROC(glSecondaryColorP3ui),
        GL_PROC(glSecondaryColorP3uiv),
        GL_PROC_ALIAS(glVertexAttrib4ubvARB, glVertexAttrib4ubv),
        GL_PROC(glVertexAttrib4uiv),
        GL_PROC_ALIAS(glVertexAttrib4uivARB, glVertexAttrib4uiv),
        GL_PROC(glVertexAttrib4usv),
        GL_PROC_ALIAS(glVertexAttrib4usvARB, glVertexAttrib4usv),
        GL_PROC(glGenProgramsARB),
        GL_PROC(glDeleteProgramsARB),
        GL_PROC(glIsProgramARB),
        GL_PROC(glBindProgramARB),
        GL_PROC(glProgramStringARB),
        GL_PROC(glProgramEnvParameter4fARB),
        GL_PROC(glProgramEnvParameter4dARB),
        GL_PROC(glProgramEnvParameter4fvARB),
        GL_PROC(glProgramEnvParameter4dvARB),
        GL_PROC(glProgramLocalParameter4fARB),
        GL_PROC(glProgramLocalParameter4dARB),
        GL_PROC(glProgramLocalParameter4fvARB),
        GL_PROC(glProgramLocalParameter4dvARB),
        GL_PROC(glGetProgramEnvParameterfvARB),
        GL_PROC(glGetProgramEnvParameterdvARB),
        GL_PROC(glGetProgramLocalParameterfvARB),
        GL_PROC(glGetProgramLocalParameterdvARB),
        GL_PROC(glGetProgramivARB),
        GL_PROC(glGetProgramStringARB),
        GL_PROC(glWindowPos2d),
        GL_PROC_ALIAS(glWindowPos2dARB, glWindowPos2d),
        GL_PROC(glWindowPos2dv),
        GL_PROC_ALIAS(glWindowPos2dvARB, glWindowPos2dv),
        GL_PROC(glWindowPos2fv),
        GL_PROC_ALIAS(glWindowPos2fvARB, glWindowPos2fv),
        GL_PROC(glWindowPos2iv),
        GL_PROC_ALIAS(glWindowPos2ivARB, glWindowPos2iv),
        GL_PROC(glWindowPos2s),
        GL_PROC_ALIAS(glWindowPos2sARB, glWindowPos2s),
        GL_PROC(glWindowPos2sv),
        GL_PROC_ALIAS(glWindowPos2svARB, glWindowPos2sv),
        GL_PROC(glWindowPos3d),
        GL_PROC_ALIAS(glWindowPos3dARB, glWindowPos3d),
        GL_PROC(glWindowPos3dv),
        GL_PROC_ALIAS(glWindowPos3dvARB, glWindowPos3dv),
        GL_PROC(glWindowPos3fv),
        GL_PROC_ALIAS(glWindowPos3fvARB, glWindowPos3fv),
        GL_PROC(glWindowPos3i),
        GL_PROC_ALIAS(glWindowPos3iARB, glWindowPos3i),
        GL_PROC(glWindowPos3iv),
        GL_PROC_ALIAS(glWindowPos3ivARB, glWindowPos3iv),
        GL_PROC(glWindowPos3s),
        GL_PROC_ALIAS(glWindowPos3sARB, glWindowPos3s),
        GL_PROC(glWindowPos3sv),
        GL_PROC_ALIAS(glWindowPos3svARB, glWindowPos3sv),
    };
#undef GL_PROC
#undef GL_PROC_ALIAS
    for (const Entry& e : kEntries)
        if (gl_streq(name, e.name)) return e.fn;
    return nullptr;
}
