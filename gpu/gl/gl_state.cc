// OpenGL client library: state, lighting, fog, queries, and texture parameters
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_ctx_int.h"

using namespace glint;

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

void glint::set_gl_cap(GLenum cap, bool en, const char* where) {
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
bool glint::read_class_ok(abi::PipeFmt f) {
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

