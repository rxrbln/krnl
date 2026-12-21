// OpenGL 1.3 client context, state machine, and DRM command submission
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_ctx_int.h"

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
uint32_t mat_group() {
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

XformVert xform_vert(const Mat4& mvp, const GlImmVert& v) {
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
                        bool use_pixel_store) {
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
    bool wide = false, padded = false;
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
    // Keep the 1024 visible pixels, but avoid a page-sized render pitch.
    // Only the private BO is wider. The window and the console stay packed.
    if (!g.wm_active && double_buffer && (res.caps & abi::kDrmCap3dAccel) &&
        !__builtin_memcmp(res.driver, "intel-pnv", sizeof("intel-pnv")) &&
        g.width == 1024 && res.width == 1024 && !wide) {
        g.width += 64;
        padded = true;
    }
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
    const bool scanout = !padded && !g.wm_active && color_bpp == 32u && (g.covers || !(g.caps & abi::kDrmCapPrivateWindow));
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
    g.padded_swap = padded && g.covers && g.double_buf && color_bpp == 32 && g.height == 600;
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
void glint::push_window(const GlContext& g) {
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
    // Defer the extra private target until a synchronized swap is requested.
    if (vsync && g.padded_swap && !g.spare_bo) {
        abi::DrmReq gc{};
        gc.op = static_cast<uint32_t>(abi::DrmOp::kGemCreate);
        gc.width = g.width; gc.height = g.height; gc.bpp = 32;
        gc.flags = abi::kGemFlagVram;
        gc.x = abi::kTexUseTarget;
        abi::DrmResp spare{};
        if (drm_call(gc, &spare) && spare.handle) g.spare_bo = spare.handle;
        else g.padded_swap = false;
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
    const bool buffered = g.spare_bo && (g.padded_swap ? vsync : !vsync);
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

void glint::ensure_z24s8() {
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
