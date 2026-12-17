// Blending and colour masks per draw buffer: GL 2.1, EXT_draw_buffers2 and ARB_draw_buffers_blend
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"

using namespace glint;

namespace {

// GL 2.1 table 4.2
bool valid_factor(GLenum f, bool dst) {
    if (!fixed_factor_ok(f, dst)) return false;
    switch (f) {
    case GL_ZERO: case GL_ONE: case GL_SRC_COLOR: case GL_ONE_MINUS_SRC_COLOR: case GL_DST_COLOR:
    case GL_ONE_MINUS_DST_COLOR: case GL_SRC_ALPHA: case GL_ONE_MINUS_SRC_ALPHA: case GL_DST_ALPHA:
    case GL_ONE_MINUS_DST_ALPHA: case GL_CONSTANT_COLOR: case GL_ONE_MINUS_CONSTANT_COLOR: case GL_CONSTANT_ALPHA:
    case GL_ONE_MINUS_CONSTANT_ALPHA:
        return true;
    case GL_SRC_ALPHA_SATURATE: return !dst || max_dual_source(ctx());
    case GL_SRC1_COLOR: case GL_ONE_MINUS_SRC1_COLOR: case GL_SRC1_ALPHA: case GL_ONE_MINUS_SRC1_ALPHA: return max_dual_source(ctx());
    default: return false;
    }
}

bool valid_equation(GLenum e) {
    return (e == GL_FUNC_ADD || e == GL_FUNC_SUBTRACT || e == GL_FUNC_REVERSE_SUBTRACT || e == GL_MIN || e == GL_MAX) &&
           fixed_equation_ok(e);
}

// Draw buffers [first, end) of a command: all of them, or the one at buf
struct Bufs {
    uint32_t first, end;
};
constexpr Bufs kAllBufs{0, kMaxDrawBuffers};

// GL 4.0 and Mesa raise GL_INVALID_VALUE, where the extension specifications disagree with each other
bool one_buf(GLuint buf, Bufs& b) {
    if (buf >= max_draw_buffers(ctx())) return set_err(GL_INVALID_VALUE), false;
    b = {buf, buf + 1u};
    return true;
}

void blend_func(Bufs b, GLenum src, GLenum dst, GLenum src_a, GLenum dst_a) {
    if (!valid_factor(src, false) || !valid_factor(dst, true) || !valid_factor(src_a, false) || !valid_factor(dst_a, true))
        return set_err(GL_INVALID_ENUM);
    flush_tris();
    state_changed(kSgFrag);
    GlContext& g = ctx();
    for (uint32_t i = b.first; i < b.end; ++i)
        g.blend[i].src_rgb = src, g.blend[i].dst_rgb = dst, g.blend[i].src_a = src_a, g.blend[i].dst_a = dst_a;
    const GlBlend& f = g.blend[0];
    g.blend_add = f.src_rgb == GL_ONE && f.dst_rgb == GL_ONE;
    g.blend_mul2x = f.src_rgb == GL_DST_COLOR && f.dst_rgb == GL_SRC_COLOR;
    g.blend_mul = g.blend_mul2x || (f.src_rgb == GL_DST_COLOR && f.dst_rgb == GL_ZERO) ||
                  (f.src_rgb == GL_ZERO && f.dst_rgb == GL_SRC_COLOR);
    g.blend_srccol = f.src_rgb == GL_ONE_MINUS_DST_COLOR || f.dst_rgb == GL_ONE_MINUS_SRC_COLOR;
    g.blend_dsta = f.src_rgb == GL_DST_ALPHA || f.dst_rgb == GL_ONE_MINUS_DST_ALPHA;
    g.state_dirty = true;
}

void blend_equation(Bufs b, GLenum rgb, GLenum alpha) {
    if (!valid_equation(rgb) || !valid_equation(alpha)) return set_err(GL_INVALID_ENUM);
    flush_tris();
    state_changed(kSgFrag);
    GlContext& g = ctx();
    for (uint32_t i = b.first; i < b.end; ++i) g.blend[i].eq = rgb, g.blend[i].eq_alpha = alpha;
    g.state_dirty = true;
}

void write_mask(Bufs b, GLboolean r, GLboolean gr, GLboolean bl, GLboolean a) {
    state_changed(kSgFrag);
    GlContext& g = ctx();
    const uint8_t m = static_cast<uint8_t>((r ? 1u : 0u) | (gr ? 2u : 0u) | (bl ? 4u : 0u) | (a ? 8u : 0u));
    for (uint32_t i = b.first; i < b.end; ++i) g.blend[i].mask = m;
    fb_color_write();
}

void enable_indexed(GLenum cap, GLuint index, bool on) {
    if (cap == GL_SCISSOR_TEST && viewports_ok())
        return index < max_viewports() ? scissor_enable(index, index + 1u, on) : set_err(GL_INVALID_VALUE);
    if (cap != GL_BLEND) return set_err(GL_INVALID_ENUM);
    Bufs b;
    if (one_buf(index, b)) blend_enable(b.first, b.end, on);
}

// Indexed state (EXT_draw_buffers2, ARB_draw_buffers_blend); number of values, 0 after an error
int indexed_state(GLenum target, GLuint index, GLint v[4]) {
    if (target != GL_COLOR_WRITEMASK && target != GL_BLEND && !blend_state_name(target)) return set_err(GL_INVALID_ENUM), 0;
    Bufs b;
    if (!one_buf(index, b)) return 0;
    const GlBlend& f = ctx().blend[index];
    if (target == GL_COLOR_WRITEMASK) {
        for (int i = 0; i < 4; ++i) v[i] = f.mask >> i & 1;
        return 4;
    }
    v[0] = target == GL_BLEND ? f.en : static_cast<GLint>(blend_state(f, target));
    return 1;
}

} // namespace

namespace glint {

uint32_t max_dual_source(const GlContext& g) { return integer_ok() && (g.pipe_caps.features & abi::kPipeFeatDualSrc) ? 1u : 0u; }

// GL_ARB_blend_func_extended: draws fail with such factors and a draw buffer beyond MAX_DUAL_SOURCE_DRAW_BUFFERS
bool dual_source_invalid(const GlContext& g) {
    const uint32_t max = max_dual_source(g);
    if (!max || !g.bound_fbo) return false;
    const auto src1 = [](GLenum f) { return f == GL_SRC1_ALPHA || (f >= GL_SRC1_COLOR && f <= GL_ONE_MINUS_SRC1_ALPHA); };
    bool any = false, beyond = false;
    for (uint32_t i = 0; i < g.dfb.ncolors; ++i) {
        const GlBlend& b = g.blend[i];
        any |= b.en && (src1(b.src_rgb) || src1(b.dst_rgb) || src1(b.src_a) || src1(b.dst_a));
        beyond |= i >= max && g.dfb.colors[i];
    }
    return any && beyond;
}

void blend_init(GlContext& g) {
    for (GlBlend& b : g.blend) b = {GL_ONE, GL_ZERO, GL_ONE, GL_ZERO, GL_FUNC_ADD, GL_FUNC_ADD, false, 0xf};
}

void blend_enable(uint32_t first, uint32_t end, bool on) {
    GlContext& g = ctx();
    bool same = true;
    for (uint32_t i = first; i < end; ++i) same = same && g.blend[i].en == on;
    if (same) return;
    flush_tris();
    state_changed(kSgFrag);
    for (uint32_t i = first; i < end; ++i) g.blend[i].en = on;
    g.state_dirty = true;
}

bool blend_state_name(GLenum pname) {
    switch (pname) {
    case GL_BLEND_SRC: case GL_BLEND_SRC_RGB: case GL_BLEND_SRC_ALPHA: case GL_BLEND_DST: case GL_BLEND_DST_RGB:
    case GL_BLEND_DST_ALPHA: case GL_BLEND_EQUATION_RGB: case GL_BLEND_EQUATION_ALPHA:
        return true;
    default: return false;
    }
}

GLenum blend_state(const GlBlend& b, GLenum pname) {
    switch (pname) {
    case GL_BLEND_SRC: case GL_BLEND_SRC_RGB: return b.src_rgb;
    case GL_BLEND_DST: case GL_BLEND_DST_RGB: return b.dst_rgb;
    case GL_BLEND_SRC_ALPHA: return b.src_a;
    case GL_BLEND_DST_ALPHA: return b.dst_a;
    case GL_BLEND_EQUATION_ALPHA: return b.eq_alpha;
    default: return b.eq;
    }
}

} // namespace glint

void glBlendFunc(GLenum src, GLenum dst) { glBlendFuncSeparate(src, dst, src, dst); }

void glBlendFuncSeparate(GLenum src, GLenum dst, GLenum src_a, GLenum dst_a) {
    if (gl_compile([=] { glBlendFuncSeparate(src, dst, src_a, dst_a); })) return;
    blend_func(kAllBufs, src, dst, src_a, dst_a);
}

void glBlendFunciARB(GLuint buf, GLenum src, GLenum dst) { glBlendFuncSeparateiARB(buf, src, dst, src, dst); }

void glBlendFuncSeparateiARB(GLuint buf, GLenum src, GLenum dst, GLenum src_a, GLenum dst_a) {
    if (gl_compile([=] { glBlendFuncSeparateiARB(buf, src, dst, src_a, dst_a); })) return;
    Bufs b;
    if (one_buf(buf, b)) blend_func(b, src, dst, src_a, dst_a);
}

void glBlendEquation(GLenum mode) { glBlendEquationSeparate(mode, mode); }

void glBlendEquationSeparate(GLenum rgb, GLenum alpha) {
    if (gl_compile([=] { glBlendEquationSeparate(rgb, alpha); })) return;
    blend_equation(kAllBufs, rgb, alpha);
}

void glBlendEquationiARB(GLuint buf, GLenum mode) { glBlendEquationSeparateiARB(buf, mode, mode); }

void glBlendEquationSeparateiARB(GLuint buf, GLenum rgb, GLenum alpha) {
    if (gl_compile([=] { glBlendEquationSeparateiARB(buf, rgb, alpha); })) return;
    Bufs b;
    if (one_buf(buf, b)) blend_equation(b, rgb, alpha);
}

void glBlendColor(GLclampf r, GLclampf g, GLclampf b, GLclampf a) {
    if (gl_compile([=] { glBlendColor(r, g, b, a); })) return;
    state_changed(kSgFrag);
    const float c[4] = {r, g, b, a};
    for (int i = 0; i < 4; ++i) ctx().blend_color[i] = c[i]; // clamped when used with fixed-point buffers
}

void glColorMask(GLboolean r, GLboolean g, GLboolean b, GLboolean a) {
    if (gl_compile([=] { glColorMask(r, g, b, a); })) return;
    write_mask(kAllBufs, r, g, b, a);
}

void glColorMaskIndexedEXT(GLuint buf, GLboolean r, GLboolean g, GLboolean b, GLboolean a) {
    if (gl_compile([=] { glColorMaskIndexedEXT(buf, r, g, b, a); })) return;
    Bufs bufs;
    if (one_buf(buf, bufs)) write_mask(bufs, r, g, b, a);
}

void glEnableIndexedEXT(GLenum target, GLuint index) {
    if (gl_compile([=] { glEnableIndexedEXT(target, index); })) return;
    enable_indexed(target, index, true);
}

void glDisableIndexedEXT(GLenum target, GLuint index) {
    if (gl_compile([=] { glDisableIndexedEXT(target, index); })) return;
    enable_indexed(target, index, false);
}

GLboolean glIsEnabledIndexedEXT(GLenum target, GLuint index) {
    if (begin_reject()) return GL_FALSE;
    if (double v[4]; target == GL_SCISSOR_TEST && viewports_ok()) return view_indexed(target, index, v) && v[0] != 0.0 ? GL_TRUE : GL_FALSE;
    if (target != GL_BLEND) return set_err(GL_INVALID_ENUM), GL_FALSE;
    Bufs b;
    return one_buf(index, b) && ctx().blend[index].en ? GL_TRUE : GL_FALSE;
}

namespace {
// Values of an indexed state, 0 after an error
int indexed_values(GLenum target, GLuint index, GLint64 out[4]) {
    if (query_reject()) return 0;
    const ErrScope err;
    if (double d[4]; const int n = view_indexed(target, index, d) + 1) { // rounded to the nearest
        for (int i = 0; i < n - 1; ++i) out[i] = static_cast<GLint64>(d[i] + (d[i] < 0.0 ? -0.5 : 0.5));
        return n - 1;
    }
    if (xfb_indexed(target, index, out[0]) || ubo_indexed(target, index, out[0]) || storage_indexed(target, index, out[0]) || vertex_indexed(target, index, out[0])) return err.ok();
    if (target == GL_SAMPLE_MASK_VALUE && tex_ms_ok()) {
        if (index) return set_err(GL_INVALID_VALUE), 0;
        return out[0] = static_cast<GLint>(ctx().sample_mask), 1;
    }
    GLint v[4];
    const int n = indexed_state(target, index, v);
    for (int i = 0; i < n; ++i) out[i] = v[i];
    return n;
}

int indexed_reals(GLenum target, GLuint index, double out[4]) {
    if (query_reject()) return 0;
    if (const int n = view_indexed(target, index, out); n >= 0) return n;
    GLint64 v[4];
    const int n = indexed_values(target, index, v);
    for (int i = 0; i < n; ++i) out[i] = static_cast<double>(v[i]);
    return n;
}
} // namespace

void glGetBooleanIndexedvEXT(GLenum target, GLuint index, GLboolean* data) {
    GLdouble v[4];
    const int n = indexed_reals(target, index, v);
    for (int i = 0; data && i < n; ++i) data[i] = v[i] != 0.0 ? GL_TRUE : GL_FALSE;
}

// GL_ARB_viewport_array
void glGetFloati_v(GLenum target, GLuint index, GLfloat* data) {
    GLdouble v[4];
    const int n = indexed_reals(target, index, v);
    for (int i = 0; data && i < n; ++i) data[i] = static_cast<GLfloat>(v[i]);
}

void glGetDoublei_v(GLenum target, GLuint index, GLdouble* data) {
    GLdouble v[4];
    const int n = indexed_reals(target, index, v);
    for (int i = 0; data && i < n; ++i) data[i] = v[i];
}

void glGetIntegerIndexedvEXT(GLenum target, GLuint index, GLint* data) {
    GLint64 v[4];
    const int n = indexed_values(target, index, v);
    for (int i = 0; data && i < n; ++i) data[i] = static_cast<GLint>(v[i]);
}

void glGetInteger64i_v(GLenum target, GLuint index, GLint64* data) {
    GLint64 v[4];
    const int n = indexed_values(target, index, v);
    for (int i = 0; data && i < n; ++i) data[i] = v[i];
}
