// Selection and feedback render modes (GL 2.1 sections 5.2 and 5.3): primitives are transformed, clipped
// and culled on the CPU and reported as hit records or feedback tokens instead of being rasterized.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "gl/gl_int.h"
#include "core/vec.h"

using namespace glint;

namespace {

bool selecting() { return ctx().render_mode == GL_SELECT; }

void select_write(GLuint v) {
    GlContext& g = ctx();
    if (g.sel_count < g.sel_size) __builtin_memcpy(g.sel_buf + g.sel_count, &v, sizeof(v));
    ++g.sel_count;
}

void feedback_write(float v) {
    GlContext& g = ctx();
    if (g.fb_count < g.fb_size) __builtin_memcpy(g.fb_buf + g.fb_count, &v, sizeof(v));
    ++g.fb_count;
}

void hit(float z) {
    GlContext& g = ctx();
    if (!g.sel_hit) g.sel_zmin = z, g.sel_zmax = z;
    g.sel_hit = true;
    if (z < g.sel_zmin) g.sel_zmin = z;
    if (z > g.sel_zmax) g.sel_zmax = z;
}

// Hit record of the name stack as it was while the hits happened (section 5.2)
void write_hit_record() {
    GlContext& g = ctx();
    if (!g.sel_hit) return;
    auto zu = [](float z) {
        const double v = static_cast<double>(z < 0.0f ? 0.0f : z > 1.0f ? 1.0f : z) * 4294967295.0 + 0.5;
        return static_cast<GLuint>(v > 4294967295.0 ? 4294967295.0 : v);
    };
    select_write(static_cast<GLuint>(g.names.count));
    select_write(zu(g.sel_zmin));
    select_write(zu(g.sel_zmax));
    for (size_t i = 0; i < g.names.count; ++i) select_write(g.names[i]);
    g.sel_hit = false;
    ++g.sel_hits;
}

float vertex_z(const FbVert& v) { return window_z(ctx(), v.clip[2] / v.clip[3]); }

// Window coordinates, clip w, colour and texture coordinates of a vertex for the feedback type
void feedback_vertex(const float win[4], const float col[4], const float tc[4]) {
    const GLenum t = ctx().fb_type;
    feedback_write(win[0]), feedback_write(win[1]);
    if (t != GL_2D) feedback_write(win[2]);
    if (t == GL_4D_COLOR_TEXTURE) feedback_write(win[3]);
    if (t == GL_3D_COLOR || t == GL_3D_COLOR_TEXTURE || t == GL_4D_COLOR_TEXTURE)
        for (int c = 0; c < 4; ++c) feedback_write(col[c]);
    if (t == GL_3D_COLOR_TEXTURE || t == GL_4D_COLOR_TEXTURE)
        for (int c = 0; c < 4; ++c) feedback_write(tc[c]);
}

void emit_vertex(const FbVert& v) {
    if (selecting()) return hit(vertex_z(v));
    const GlContext& g = ctx();
    const float iw = 1.0f / v.clip[3];
    const float win[4] = {g.vp.x + (v.clip[0] * iw + 1.0f) * 0.5f * g.vp.width,
                          window_y(g, v.clip[1] * iw), vertex_z(v), v.clip[3]};
    feedback_vertex(win, v.col, v.tc);
}

void token(GLenum t) {
    if (!selecting()) feedback_write(static_cast<float>(t));
}

// Signed distance to clip plane p: the six view volume planes, then the enabled client planes in eye space
float plane_dist(const FbVert& v, uint32_t p) {
    if (p < 6u) {
        const float c = v.clip[p >> 1];
        if (p == 4u && ctx().clip_zero) return c;
        return v.clip[3] + ((p & 1u) ? -c : c);
    }
    const float* e = ctx().clip_planes[p - 6u];
    return e[0] * v.eye[0] + e[1] * v.eye[1] + e[2] * v.eye[2] + e[3] * v.eye[3];
}

bool plane_on(uint32_t p) { return p < 6u || (ctx().clip_plane_mask >> (p - 6u) & 1u); }

FbVert lerp(const FbVert& a, const FbVert& b, float t) {
    FbVert r;
    for (int c = 0; c < 4; ++c) {
        r.clip[c] = a.clip[c] + (b.clip[c] - a.clip[c]) * t, r.eye[c] = a.eye[c] + (b.eye[c] - a.eye[c]) * t;
        r.col[c] = a.col[c] + (b.col[c] - a.col[c]) * t, r.tc[c] = a.tc[c] + (b.tc[c] - a.tc[c]) * t;
    }
    r.edge = a.edge;
    return r;
}

void point(const FbVert& v) {
    for (uint32_t p = 0; p < 6u + kMaxClipPlanes; ++p)
        if (plane_on(p) && plane_dist(v, p) < 0.0f) return;
    token(GL_POINT_TOKEN);
    emit_vertex(v);
}

void line(FbVert a, FbVert b, bool reset) {
    for (uint32_t p = 0; p < 6u + kMaxClipPlanes; ++p) {
        if (!plane_on(p)) continue;
        const float da = plane_dist(a, p), db = plane_dist(b, p);
        if (da < 0.0f && db < 0.0f) return;
        if (da < 0.0f) a = lerp(a, b, da / (da - db));
        else if (db < 0.0f) b = lerp(a, b, da / (da - db));
    }
    token(reset ? GL_LINE_RESET_TOKEN : GL_LINE_TOKEN);
    emit_vertex(a);
    emit_vertex(b);
}

// Clipped, culled polygon in its polygon mode; edge flags mark the boundary edge leaving each vertex
void polygon(gpu::Vec<FbVert>& in) {
    GlContext& g = ctx();
    gpu::Vec<FbVert> out;
    for (uint32_t p = 0; p < 6u + kMaxClipPlanes && in.size() >= 3u; ++p) {
        if (!plane_on(p)) continue;
        out.clear();
        const size_t n = in.size();
        for (size_t i = 0; i < n; ++i) {
            const FbVert& a = in[i];
            const FbVert& b = in[(i + 1u) % n];
            const float da = plane_dist(a, p), db = plane_dist(b, p);
            bool ok = true;
            if (da >= 0.0f) ok = out.push(a);
            if ((da >= 0.0f) != (db >= 0.0f)) {
                FbVert m = lerp(a, b, da / (da - db));
                // The edge along the clip plane is new and not a boundary edge
                m.edge = da >= 0.0f ? false : a.edge;
                ok = ok && out.push(m);
            }
            if (!ok) return set_err(GL_OUT_OF_MEMORY);
        }
        if (!in.copy_from(out)) return set_err(GL_OUT_OF_MEMORY);
    }
    const size_t n = in.size();
    if (n < 3u) return;
    float area = 0.0f;
    for (size_t i = 0; i < n; ++i) {
        const FbVert& a = in[i];
        const FbVert& b = in[(i + 1u) % n];
        area += a.clip[0] / a.clip[3] * (b.clip[1] / b.clip[3]) - b.clip[0] / b.clip[3] * (a.clip[1] / a.clip[3]);
    }
    const bool front = (area > 0.0f) == g.front_ccw;
    if (g.cull_en && (g.cull_face == GL_FRONT_AND_BACK || (g.cull_face == GL_FRONT) == front)) return;
    const GLenum mode = front ? g.poly_mode_front : g.poly_mode_back;
    if (mode == GL_POINT) {
        for (size_t i = 0; i < n; ++i)
            if (in[i].edge) point(in[i]);
    } else if (mode == GL_LINE) {
        bool first = true;
        for (size_t i = 0; i < n; ++i)
            if (in[i].edge) line(in[i], in[(i + 1u) % n], first), first = false;
    } else {
        token(GL_POLYGON_TOKEN);
        if (!selecting()) feedback_write(static_cast<float>(n));
        for (size_t i = 0; i < n; ++i) emit_vertex(in[i]);
    }
}

bool provoking_first() { return ctx().provoking == GL_FIRST_VERTEX_CONVENTION; }

// Polygon of the buffered vertices idx[0..n); flat shading gives every vertex the provoking colour
void polygon_of(const uint32_t* idx, uint32_t n, uint32_t provoking, bool all_edges) {
    GlContext& g = ctx();
    gpu::Vec<FbVert> poly;
    if (!poly.resize(n)) return set_err(GL_OUT_OF_MEMORY);
    for (uint32_t i = 0; i < n; ++i) {
        poly[i] = g.fb_verts[idx[i]];
        if (all_edges) poly[i].edge = true;
        if (g.shade_model == GL_FLAT)
            for (int c = 0; c < 4; ++c) poly[i].col[c] = g.fb_verts[provoking].col[c];
    }
    polygon(poly);
}

void line_of(uint32_t a, uint32_t b, bool reset) {
    const GlContext& g = ctx();
    FbVert va = g.fb_verts[a];
    FbVert vb = g.fb_verts[b];
    if (g.shade_model == GL_FLAT)
        for (int c = 0; c < 4; ++c) (provoking_first() ? vb : va).col[c] = (provoking_first() ? va : vb).col[c];
    line(va, vb, reset);
}

// Raster position as one vertex of a pixel token (bitmap, draw and copy pixels)
void raster_vertex() {
    const GlContext& g = ctx();
    if (selecting()) return hit(g.raster_pos[2]);
    const float win[4] = {g.raster_pos[0], g.raster_pos[1], g.raster_pos[2],
                          g.raster_pos[3] != 0.0f ? 1.0f / g.raster_pos[3] : 1.0f};
    feedback_vertex(win, g.raster_color, g.raster_tex[0]);
}

void name_op(int op, GLuint name) {
    GlContext& g = ctx();
    if (g.render_mode != GL_SELECT) return;
    if (op == 1 && g.names.count >= kMaxNameStack) return set_err(GL_STACK_OVERFLOW);
    if (op == 2 && g.names.count == 0u) return set_err(GL_STACK_UNDERFLOW);
    if (op == 3 && g.names.count == 0u) return set_err(GL_INVALID_OPERATION);
    write_hit_record();
    if (op == 0) g.names.count = 0u;
    else if (op == 1 && !g.names.resize(g.names.count + 1u)) set_err(GL_OUT_OF_MEMORY);
    else if (op == 2) --g.names.count;
    if (op == 1 || op == 3) g.names[g.names.count - 1u] = name;
}

} // namespace

bool glint::fb_mode() {
    const GLenum m = ctx().render_mode;
    return m == GL_SELECT || m == GL_FEEDBACK;
}

void glint::fb_begin() { ctx().fb_verts.count = 0u; }

void glint::fb_vertex(float x, float y, float z, float w) {
    GlContext& g = ctx();
    FbVert v;
    const float obj[4] = {x, y, z, w};
    const Mat4& mv = g.mv_stack[g.mv_top];
    const Mat4& pr = g.proj_stack[g.proj_top];
    for (int r = 0; r < 4; ++r)
        v.eye[r] = mv.m[r] * obj[0] + mv.m[4 + r] * obj[1] + mv.m[8 + r] * obj[2] + mv.m[12 + r] * obj[3];
    // Feedback reports what vertex processing gives, before fog and colour sum (GL 2.1 5.3): the raster stage's program
    RasterVertex rv{};
    const bool staged = glsl_raster_vertex(obj, rv) && !rv.user_clipped;
    for (int r = 0; r < 4; ++r)
        v.clip[r] = staged ? rv.clip[r]
                           : pr.m[r] * v.eye[0] + pr.m[4 + r] * v.eye[1] + pr.m[8 + r] * v.eye[2] + pr.m[12 + r] * v.eye[3];
    float col[4] = {g.cur_r, g.cur_g, g.cur_b, g.cur_a};
    if (staged && rv.color_written[0]) {
        for (int c = 0; c < 4; ++c) col[c] = rv.color[0][c];
    } else if (g.lighting_en) {
        const float ow = w != 0.0f ? 1.0f / w : 1.0f;
        const GlImmVert s = shade_vertex(x * ow, y * ow, z * ow, g.cur_r, g.cur_g, g.cur_b, g.cur_a, g.cur_nx,
                                         g.cur_ny, g.cur_nz, 0.0f, 0.0f, 0.0f, 0.0f);
        col[0] = s.r, col[1] = s.g, col[2] = s.b, col[3] = s.a;
    }
    const bool vclamp = vertex_clamp(g);
    for (int c = 0; c < 4; ++c) v.col[c] = vclamp ? (col[c] < 0.0f ? 0.0f : col[c] > 1.0f ? 1.0f : col[c]) : col[c];
    const GlTexUnit& tu = g.tex_units[0];
    const Mat4& tm = tu.tex_stack[tu.tex_top];
    const float tc[4] = {tu.cur_u, tu.cur_v, tu.cur_r, tu.cur_q};
    for (int r = 0; r < 4; ++r)
        v.tc[r] = staged && (rv.tex_written & 1u) ? rv.tex[0][r]
                : tm.m[r] * tc[0] + tm.m[4 + r] * tc[1] + tm.m[8 + r] * tc[2] + tm.m[12 + r] * tc[3];
    v.edge = g.edge_flag;
    if (!g.fb_verts.resize(g.fb_verts.count + 1u)) return set_err(GL_OUT_OF_MEMORY);
    g.fb_verts[g.fb_verts.count - 1u] = v;
}

void glint::fb_end(GLenum mode) {
    const uint32_t n = static_cast<uint32_t>(ctx().fb_verts.count);
    const bool first = provoking_first();
    switch (mode) {
    case GL_POINTS:
        for (uint32_t i = 0; i < n; ++i) point(ctx().fb_verts[i]);
        break;
    case GL_LINES:
        for (uint32_t i = 0; i + 1u < n; i += 2u) line_of(i, i + 1u, true);
        break;
    case GL_LINE_STRIP:
    case GL_LINE_LOOP:
        for (uint32_t i = 0; i + 1u < n; ++i) line_of(i, i + 1u, i == 0u);
        if (mode == GL_LINE_LOOP && n >= 2u) line_of(n - 1u, 0u, false);
        break;
    case GL_TRIANGLES:
        for (uint32_t i = 0; i + 2u < n; i += 3u) {
            const uint32_t t[3] = {i, i + 1u, i + 2u};
            polygon_of(t, 3u, first ? i : i + 2u, false);
        }
        break;
    case GL_TRIANGLE_STRIP:
        for (uint32_t i = 0; i + 2u < n; ++i) {
            const uint32_t t[3] = {(i & 1u) ? i + 1u : i, (i & 1u) ? i : i + 1u, i + 2u};
            polygon_of(t, 3u, first ? i : i + 2u, true);
        }
        break;
    case GL_TRIANGLE_FAN:
        for (uint32_t i = 1; i + 1u < n; ++i) {
            const uint32_t t[3] = {0u, i, i + 1u};
            polygon_of(t, 3u, first ? i : i + 1u, true);
        }
        break;
    case GL_QUADS:
        for (uint32_t i = 0; i + 3u < n; i += 4u) {
            const uint32_t q[4] = {i, i + 1u, i + 2u, i + 3u};
            polygon_of(q, 4u, i + 3u, false);
        }
        break;
    case GL_QUAD_STRIP:
        for (uint32_t i = 0; i + 3u < n; i += 2u) {
            const uint32_t q[4] = {i, i + 1u, i + 3u, i + 2u};
            polygon_of(q, 4u, i + 3u, true);
        }
        break;
    case GL_POLYGON:
        if (n >= 3u) {
            gpu::Vec<uint32_t> idx;
            if (!idx.resize(n)) return set_err(GL_OUT_OF_MEMORY);
            for (uint32_t i = 0; i < n; ++i) idx[i] = i;
            polygon_of(idx.data(), n, 0u, false);
        }
        break;
    default:
        break;
    }
    ctx().fb_verts.count = 0u;
}

bool glint::fb_raster(GLenum tok) {
    if (!fb_mode()) return false;
    token(tok);
    raster_vertex();
    return true;
}

void glint::fb_draw(GLenum mode, GLsizei count, GLint first, GLenum type, const uint8_t* indices) {
    glBegin(mode);
    for (GLsizei i = 0; i < count; ++i) {
        GLint idx = first + i;
        if (type == GL_UNSIGNED_BYTE) idx = indices[i];
        else if (type == GL_UNSIGNED_SHORT) { uint16_t v; __builtin_memcpy(&v, indices + 2 * i, 2); idx = v; }
        else if (type == GL_UNSIGNED_INT) { uint32_t v; __builtin_memcpy(&v, indices + 4 * i, 4); idx = static_cast<GLint>(v); }
        array_element(type ? idx + ctx().base_vertex : idx);
    }
    glEnd();
}

int glint::select_state(GLenum pname, GLfloat* p) {
    const GlContext& g = ctx();
    switch (pname) {
    case GL_RENDER_MODE: p[0] = static_cast<float>(g.render_mode ? g.render_mode : GL_RENDER); return 1;
    case GL_MAX_NAME_STACK_DEPTH: p[0] = static_cast<float>(kMaxNameStack); return 1;
    case GL_NAME_STACK_DEPTH: p[0] = static_cast<float>(g.names.count); return 1;
    case GL_SELECTION_BUFFER_SIZE: p[0] = static_cast<float>(g.sel_size); return 1;
    case GL_FEEDBACK_BUFFER_SIZE: p[0] = static_cast<float>(g.fb_size); return 1;
    case GL_FEEDBACK_BUFFER_TYPE: p[0] = static_cast<float>(g.fb_type ? g.fb_type : GL_2D); return 1;
    default: return 0;
    }
}

GLint glRenderMode(GLenum mode) {
    if (core_rejects()) return 0;
    GlContext& g = ctx();
    if (begin_reject()) return 0;
    if (mode != GL_RENDER && mode != GL_SELECT && mode != GL_FEEDBACK) return set_err(GL_INVALID_ENUM), 0;
    // Entering a mode needs its buffer (section 5.2, 5.3)
    if ((mode == GL_SELECT && !g.sel_buf) || (mode == GL_FEEDBACK && !g.fb_buf)) return set_err(GL_INVALID_OPERATION), 0;
    GLint result = 0;
    if (g.render_mode == GL_SELECT) {
        write_hit_record();
        result = g.sel_count > g.sel_size ? -1 : static_cast<GLint>(g.sel_hits);
        g.sel_count = g.sel_hits = 0u, g.names.count = 0u;
    } else if (g.render_mode == GL_FEEDBACK) {
        result = g.fb_count > g.fb_size ? -1 : static_cast<GLint>(g.fb_count);
        g.fb_count = 0u;
    }
    g.render_mode = mode;
    return result;
}

void glSelectBuffer(GLsizei size, GLuint* buffer) {
    if (core_rejects()) return;
    GlContext& g = ctx();
    if (begin_reject()) return;
    if (size < 0) return set_err(GL_INVALID_VALUE);
    if (g.render_mode == GL_SELECT) return set_err(GL_INVALID_OPERATION);
    g.sel_buf = buffer, g.sel_size = static_cast<uint32_t>(size), g.sel_count = 0u, g.sel_hit = false;
}

void glFeedbackBuffer(GLsizei size, GLenum type, GLfloat* buffer) {
    if (core_rejects()) return;
    GlContext& g = ctx();
    if (begin_reject()) return;
    if (type != GL_2D && type != GL_3D && type != GL_3D_COLOR && type != GL_3D_COLOR_TEXTURE &&
        type != GL_4D_COLOR_TEXTURE)
        return set_err(GL_INVALID_ENUM);
    if (size < 0) return set_err(GL_INVALID_VALUE);
    if (g.render_mode == GL_FEEDBACK) return set_err(GL_INVALID_OPERATION);
    g.fb_buf = buffer, g.fb_size = static_cast<uint32_t>(size), g.fb_type = type, g.fb_count = 0u;
}

void glInitNames() {
    if (core_rejects()) return;
    if (!gl_compile([] { glInitNames(); })) name_op(0, 0u);
}
void glPushName(GLuint name) {
    if (core_rejects()) return;
    if (!gl_compile([=] { glPushName(name); })) name_op(1, name);
}
void glPopName() {
    if (core_rejects()) return;
    if (!gl_compile([] { glPopName(); })) name_op(2, 0u);
}
void glLoadName(GLuint name) {
    if (core_rejects()) return;
    if (!gl_compile([=] { glLoadName(name); })) name_op(3, name);
}

void glPassThrough(GLfloat t) {
    if (core_rejects()) return;
    if (gl_compile([=] { glPassThrough(t); })) return;
    if (ctx().render_mode != GL_FEEDBACK) return;
    feedback_write(static_cast<float>(GL_PASS_THROUGH_TOKEN));
    feedback_write(t);
}
