// Viewport, depth range and scissor rectangle of every viewport (GL_ARB_viewport_array).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "gl/gl_int.h"

uint32_t max_tex_size(); // also GL_MAX_VIEWPORT_DIMS

using namespace glint;

namespace glint {

namespace {
constexpr float kViewportMin = -32768.0f, kViewportMax = 32767.0f; // GL_VIEWPORT_BOUNDS_RANGE
float within(float v, float lo, float hi) { return v > lo ? (v < hi ? v : hi) : lo; }
} // namespace

bool viewports_ok() {
    return gs_ok() && (ctx().pipe_caps.features2 & abi::kPipeFeat2MultiViewport);
}
bool cull_distance_ok() {
    const GlContext& g = ctx();
    return g.glsl && (g.pipe_caps.features & abi::kPipeFeatInteger) && (g.pipe_caps.features2 & abi::kPipeFeat2CullDistance);
}
uint32_t max_viewports() { return viewports_ok() ? kMaxViewports : 1u; }

// Viewport 0 is GlContext::vp, sc_gl and scissor_en, which everything but programs with gl_ViewportIndex uses
GlViewRect view_rect(const GlContext& g, uint32_t i) {
    if (i) return g.more_vp[i - 1u];
    return {g.vp.x, g.vp_gl_y, g.vp.width, g.vp.height, g.vp.min_depth, g.vp.max_depth};
}
const int32_t* view_scissor(const GlContext& g, uint32_t i) { return i ? g.more_sc[i - 1u] : g.sc_gl; }
bool view_scissor_on(const GlContext& g, uint32_t i) { return i ? g.more_sc_en >> i & 1u : g.scissor_en; }

void views_init(GlContext& g) {
    g.more_sc_en = 0;
    for (uint32_t i = 1; i < kMaxViewports; ++i) {
        g.more_vp[i - 1u] = view_rect(g, 0);
        for (int k = 0; k < 4; ++k) g.more_sc[i - 1u][k] = g.sc_gl[k];
    }
}

void viewport_set(uint32_t first, uint32_t end, float x, float y, float w, float h) {
    GlContext& g = ctx();
    const float lim = static_cast<float>(max_tex_size());
    w = w < lim ? w : lim, h = h < lim ? h : lim;
    if (viewports_ok()) x = within(x, kViewportMin, kViewportMax), y = within(y, kViewportMin, kViewportMax);
    const float vy = static_cast<float>(active_fb_height(g)) - (y + h);
    bool same = first || (g.vp.x == x && g.vp_gl_y == y && g.vp.y == vy && g.vp.width == w && g.vp.height == h);
    for (uint32_t i = first ? first : 1u; same && i < end; ++i) {
        const GlViewRect& v = g.more_vp[i - 1u];
        same = v.x == x && v.y == y && v.w == w && v.h == h;
    }
    if (same) return;
    state_changed(kSgRaster | kSgBuiltin);
    for (uint32_t i = first ? first : 1u; i < end; ++i) {
        GlViewRect& v = g.more_vp[i - 1u];
        v.x = x, v.y = y, v.w = w, v.h = h;
    }
    if (first) return;
    g.vp.x = x, g.vp_gl_y = y, g.vp.width = w, g.vp.height = h;
    g.vp.y = vy;
}

void depth_range_set(uint32_t first, uint32_t end, double n, double f) {
    GlContext& g = ctx();
    const float n0 = within(static_cast<float>(n), 0.0f, 1.0f), f0 = within(static_cast<float>(f), 0.0f, 1.0f);
    bool same = first || (g.vp.min_depth == n0 && g.vp.max_depth == f0);
    for (uint32_t i = first ? first : 1u; same && i < end; ++i)
        same = g.more_vp[i - 1u].n == n0 && g.more_vp[i - 1u].f == f0;
    if (same) return;
    state_changed(kSgRaster | kSgBuiltin);
    for (uint32_t i = first ? first : 1u; i < end; ++i) g.more_vp[i - 1u].n = n0, g.more_vp[i - 1u].f = f0;
    if (!first) g.vp.min_depth = n0, g.vp.max_depth = f0;
}

void scissor_set(uint32_t first, uint32_t end, const int32_t box[4]) {
    GlContext& g = ctx();
    uint32_t sc[4];
    bool same = true;
    if (!first) {
        scissor_storage(box, sc);
        same = g.sc_x == sc[0] && g.sc_y == sc[1] && g.sc_w == sc[2] && g.sc_h == sc[3];
    }
    for (uint32_t i = first; same && i < end; ++i) {
        const int32_t* s = i ? g.more_sc[i - 1u] : g.sc_gl;
        same = s[0] == box[0] && s[1] == box[1] && s[2] == box[2] && s[3] == box[3];
    }
    if (same) return;
    state_changed(kSgFrag);
    for (uint32_t i = first; i < end; ++i)
        for (int k = 0; k < 4; ++k) (i ? g.more_sc[i - 1u] : g.sc_gl)[k] = box[k];
    if (!first) fb_apply_coords();
}

void scissor_enable(uint32_t first, uint32_t end, bool on) {
    GlContext& g = ctx();
    bool same = first || g.scissor_en == on;
    for (uint32_t i = first ? first : 1u; same && i < end; ++i)
        same = ((g.more_sc_en >> i) & 1u) == static_cast<uint32_t>(on);
    if (same) return;
    state_changed(kSgFrag);
    for (uint32_t i = first ? first : 1u; i < end; ++i) g.more_sc_en = on ? g.more_sc_en | 1u << i : g.more_sc_en & ~(1u << i);
    if (!first && g.scissor_en != on) g.scissor_en = on;
}

float window_y(const GlContext& g, float ndc) {
    return g.vp_gl_y + (1.0f + (g.clip_upper ? -ndc : ndc)) * 0.5f * g.vp.height;
}
float window_z(const GlContext& g, float ndc) {
    return g.vp.min_depth + (g.clip_zero ? ndc : (ndc + 1.0f) * 0.5f) * (g.vp.max_depth - g.vp.min_depth);
}

// State without an index, number of values
int view_state(GLenum pname, float v[2]) {
    if (!viewports_ok()) return 0;
    switch (pname) {
    case GL_MAX_VIEWPORTS: return v[0] = static_cast<float>(kMaxViewports), 1;
    case GL_VIEWPORT_SUBPIXEL_BITS: return v[0] = 0.0f, 1;
    case GL_VIEWPORT_BOUNDS_RANGE: return v[0] = kViewportMin, v[1] = kViewportMax, 2;
    case GL_LAYER_PROVOKING_VERTEX: case GL_VIEWPORT_INDEX_PROVOKING_VERTEX: return v[0] = static_cast<float>(GL_UNDEFINED_VERTEX), 1;
    default: return 0;
    }
}

// Values of a viewport's state, -1 when target is another one, 0 after an error
int view_indexed(GLenum target, GLuint index, double v[4]) {
    const bool sc = target == GL_SCISSOR_BOX;
    if (!viewports_ok() || !(sc || target == GL_SCISSOR_TEST || target == GL_VIEWPORT || target == GL_DEPTH_RANGE)) return -1;
    if (index >= kMaxViewports) return set_err(GL_INVALID_VALUE), 0;
    const GlContext& g = ctx();
    const GlViewRect r = view_rect(g, index);
    if (target == GL_SCISSOR_TEST) return v[0] = view_scissor_on(g, index), 1;
    if (target == GL_DEPTH_RANGE) return v[0] = static_cast<double>(r.n), v[1] = static_cast<double>(r.f), 2;
    const float f[4] = {r.x, r.y, r.w, r.h};
    for (int k = 0; k < 4; ++k) v[k] = sc ? view_scissor(g, index)[k] : static_cast<double>(f[k]);
    return 4;
}

} // namespace glint

namespace {

bool range_ok(GLuint first, GLsizei count) {
    if (count >= 0 && first <= max_viewports() && static_cast<GLuint>(count) <= max_viewports() - first) return true;
    return set_err(GL_INVALID_VALUE), false;
}
size_t array_bytes(GLsizei count, size_t each) {
    return count > 0 && static_cast<uint32_t>(count) <= kMaxViewports ? static_cast<size_t>(count) * each : 0u;
}
// A size below zero makes the whole command do nothing
template <class T> bool sizes_ok(const T* v, GLsizei count) {
    for (GLsizei i = 0; i < count; ++i)
        if (v[i * 4 + 2] < 0 || v[i * 4 + 3] < 0) return set_err(GL_INVALID_VALUE), false;
    return true;
}

} // namespace

void glViewportArrayv(GLuint first, GLsizei count, const GLfloat* v) {
    if (gl_compile_data(v, array_bytes(count, 4u * sizeof(GLfloat)), [=](const void* d) { glViewportArrayv(first, count, static_cast<const GLfloat*>(d)); })) return;
    if (!range_ok(first, count) || !v || !sizes_ok(v, count)) return;
    for (GLsizei i = 0; i < count; ++i, v += 4) viewport_set(first + static_cast<GLuint>(i), first + static_cast<GLuint>(i) + 1u, v[0], v[1], v[2], v[3]);
}

void glViewportIndexedf(GLuint index, GLfloat x, GLfloat y, GLfloat w, GLfloat h) {
    const GLfloat v[4] = {x, y, w, h};
    glViewportArrayv(index, 1, v);
}

void glViewportIndexedfv(GLuint index, const GLfloat* v) { glViewportArrayv(index, 1, v); }

void glDepthRangeArrayv(GLuint first, GLsizei count, const GLclampd* v) {
    if (gl_compile_data(v, array_bytes(count, 2u * sizeof(GLclampd)), [=](const void* d) { glDepthRangeArrayv(first, count, static_cast<const GLclampd*>(d)); })) return;
    if (!range_ok(first, count) || !v) return;
    for (GLsizei i = 0; i < count; ++i, v += 2) depth_range_set(first + static_cast<GLuint>(i), first + static_cast<GLuint>(i) + 1u, v[0], v[1]);
}

void glDepthRangeIndexed(GLuint index, GLclampd n, GLclampd f) {
    const GLclampd v[2] = {n, f};
    glDepthRangeArrayv(index, 1, v);
}

// GL_ARB_clip_control
void glClipControl(GLenum origin, GLenum depth) {
    if (gl_compile([=] { glClipControl(origin, depth); })) return;
    if (!has_glsl(ctx())) return set_err(GL_INVALID_OPERATION);
    if ((origin != GL_LOWER_LEFT && origin != GL_UPPER_LEFT) || (depth != GL_NEGATIVE_ONE_TO_ONE && depth != GL_ZERO_TO_ONE)) return set_err(GL_INVALID_ENUM);
    state_changed(kSgRaster);
    ctx().clip_upper = origin == GL_UPPER_LEFT, ctx().clip_zero = depth == GL_ZERO_TO_ONE;
}

void glScissorArrayv(GLuint first, GLsizei count, const GLint* v) {
    if (gl_compile_data(v, array_bytes(count, 4u * sizeof(GLint)), [=](const void* d) { glScissorArrayv(first, count, static_cast<const GLint*>(d)); })) return;
    if (!range_ok(first, count) || !v || !sizes_ok(v, count)) return;
    for (GLsizei i = 0; i < count; ++i, v += 4) scissor_set(first + static_cast<GLuint>(i), first + static_cast<GLuint>(i) + 1u, v);
}

void glScissorIndexed(GLuint index, GLint left, GLint bottom, GLsizei width, GLsizei height) {
    const GLint v[4] = {left, bottom, width, height};
    glScissorArrayv(index, 1, v);
}

void glScissorIndexedv(GLuint index, const GLint* v) { glScissorArrayv(index, 1, v); }
