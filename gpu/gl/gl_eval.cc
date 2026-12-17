// Evaluators (GL 2.1 section 5.1): one- and two-dimensional Bezier maps, glEvalCoord, grids and meshes.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "gl/gl_int.h"
#include "core/shader/fmath.h"
#include "core/vec.h"

using namespace glint;

namespace {

// Map index of a GL_MAP1_* / GL_MAP2_* target and its component count, -1 if invalid
int map_index(GLenum target, bool two) {
    const GLenum base = two ? GL_MAP2_COLOR_4 : GL_MAP1_COLOR_4;
    return target >= base && target < base + kEvalMaps ? static_cast<int>(target - base) : -1;
}
constexpr uint32_t kMapSize[kEvalMaps] = {4, 1, 3, 1, 2, 3, 4, 3, 4};
// Single control point of the initial maps: colour, index, normal, texture coordinates, vertex
constexpr float kMapInit[kEvalMaps][4] = {
    {1, 1, 1, 1}, {1, 0, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}, {0, 0, 0, 1}, {0, 0, 0, 1}, {0, 0, 0, 1},
    {0, 0, 0, 0}, {0, 0, 0, 1},
};

const float* map_points(const EvalMap& m, int idx) { return m.uorder ? m.pts.data : kMapInit[idx]; }

// Bernstein basis of the given order at t and its derivative by t
bool bernstein(float t, uint32_t order, gpu::Vec<float>& b, gpu::Vec<float>& db) {
    if (!b.resize(order) || !db.resize(order)) return false;
    const uint32_t deg = order - 1u;
    auto raise = [&](uint32_t d) {
        for (uint32_t i = d + 1u; i-- > 0u;)
            b[i] = (i < d ? (1.0f - t) * b[i] : 0.0f) + (i > 0u ? t * b[i - 1u] : 0.0f);
    };
    b[0] = 1.0f;
    for (uint32_t d = 1; d < deg; ++d) raise(d);
    for (uint32_t i = 0; i <= deg; ++i)
        db[i] = static_cast<float>(deg) * ((i > 0u ? b[i - 1u] : 0.0f) - (i < deg ? b[i] : 0.0f));
    if (deg) raise(deg);
    return true;
}

struct Evaluated {
    float v[4], du[4], dv[4];
};

// Value and partial derivatives (by u and v) of map idx at (u, v); false if out of memory
bool eval_map(const EvalMap& m, int idx, bool two, float u, float v, Evaluated& out) {
    const uint32_t k = kMapSize[idx];
    const uint32_t uo = m.uorder ? m.uorder : 1u, vo = two && m.uorder ? m.vorder : 1u;
    const float u1 = m.uorder ? m.u1 : 0.0f, u2 = m.uorder ? m.u2 : 1.0f;
    const float v1 = m.uorder ? m.v1 : 0.0f, v2 = m.uorder ? m.v2 : 1.0f;
    gpu::Vec<float> bu, dbu, bv, dbv;
    if (!bernstein((u - u1) / (u2 - u1), uo, bu, dbu)) return false;
    if (!bernstein(two ? (v - v1) / (v2 - v1) : 0.0f, vo, bv, dbv)) return false;
    const float* p = map_points(m, idx);
    for (uint32_t c = 0; c < 4; ++c) out.v[c] = out.du[c] = out.dv[c] = 0.0f;
    for (uint32_t i = 0; i < uo; ++i)
        for (uint32_t j = 0; j < vo; ++j)
            for (uint32_t c = 0; c < k; ++c) {
                const float q = p[(i * vo + j) * k + c];
                out.v[c] += bu[i] * bv[j] * q, out.du[c] += dbu[i] * bv[j] * q, out.dv[c] += bu[i] * dbv[j] * q;
            }
    // Derivatives by the domain coordinates rather than by the [0, 1] parameters
    for (uint32_t c = 0; c < k; ++c) out.du[c] /= u2 - u1, out.dv[c] /= v2 - v1;
    return true;
}

bool map_on(bool two, int idx) { return misc_cap_on((two ? GL_MAP2_COLOR_4 : GL_MAP1_COLOR_4) + idx); }

// glEvalCoord: the enabled maps give the vertex's attributes; the current values stay unchanged
void eval_coord(bool two, float u, float v) {
    GlContext& g = ctx();
    EvalMap* maps = two ? g.eval2 : g.eval1;
    const int vtx = map_on(two, 8) ? 8 : map_on(two, 7) ? 7 : -1;
    const float col[4] = {g.cur_r, g.cur_g, g.cur_b, g.cur_a}, nrm[3] = {g.cur_nx, g.cur_ny, g.cur_nz};
    const float index = g.cur_index;
    const GlTexUnit& tu = g.tex_units[0];
    const float tc[4] = {tu.cur_u, tu.cur_v, tu.cur_r, tu.cur_q};
    Evaluated e;
    auto eval = [&](int idx) {
        if (eval_map(maps[idx], idx, two, u, v, e)) return true;
        set_err(GL_OUT_OF_MEMORY);
        return false;
    };
    bool set_col = false, set_nrm = false, set_idx = false, set_tc = false;
    if (map_on(two, 0) && (set_col = eval(0))) glColor4f(e.v[0], e.v[1], e.v[2], e.v[3]);
    if (map_on(two, 1) && (set_idx = eval(1))) glIndexf(e.v[0]);
    if (two && vtx >= 0 && misc_cap_on<GL_AUTO_NORMAL>()) {
        // Analytic normal: cross product of the partial derivatives of the (projected) position
        if ((set_nrm = eval(vtx))) {
            if (vtx == 8)
                for (int c = 0; c < 3; ++c)
                    e.du[c] = e.du[c] * e.v[3] - e.du[3] * e.v[c], e.dv[c] = e.dv[c] * e.v[3] - e.dv[3] * e.v[c];
            float n[3] = {e.du[1] * e.dv[2] - e.du[2] * e.dv[1], e.du[2] * e.dv[0] - e.du[0] * e.dv[2],
                          e.du[0] * e.dv[1] - e.du[1] * e.dv[0]};
            const float len = gpu::fmath::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
            if (len > 0.0f) n[0] /= len, n[1] /= len, n[2] /= len;
            glNormal3f(n[0], n[1], n[2]);
        }
    } else if (map_on(two, 2) && (set_nrm = eval(2))) {
        glNormal3f(e.v[0], e.v[1], e.v[2]);
    }
    for (int idx = 6; idx >= 3; --idx) {
        if (!map_on(two, idx)) continue;
        if ((set_tc = eval(idx))) {
            const int n = idx - 2;
            glMultiTexCoord4f(GL_TEXTURE0, e.v[0], n > 1 ? e.v[1] : 0.0f, n > 2 ? e.v[2] : 0.0f, n > 3 ? e.v[3] : 1.0f);
        }
        break;
    }
    if (vtx >= 0 && eval(vtx)) {
        if (vtx == 8) glVertex4f(e.v[0], e.v[1], e.v[2], e.v[3]);
        else glVertex3f(e.v[0], e.v[1], e.v[2]);
    }
    if (set_col) glColor4f(col[0], col[1], col[2], col[3]);
    if (set_idx) glIndexf(index);
    if (set_nrm) glNormal3f(nrm[0], nrm[1], nrm[2]);
    if (set_tc) glMultiTexCoord4f(GL_TEXTURE0, tc[0], tc[1], tc[2], tc[3]);
}

// Grid coordinate i of n segments over [a, b]; the last one is exactly b (section 5.1)
float grid_at(int32_t i, uint32_t n, float a, float b) {
    return static_cast<uint32_t>(i) == n ? b : a + static_cast<float>(i) * (b - a) / static_cast<float>(n);
}

void eval_point1(GLint i) {
    const GlContext& g = ctx();
    eval_coord(false, grid_at(i, g.grid1_n, g.grid1_u[0], g.grid1_u[1]), 0.0f);
}
void eval_point2(GLint i, GLint j) {
    const GlContext& g = ctx();
    eval_coord(true, grid_at(i, g.grid2_n[0], g.grid2_u[0], g.grid2_u[1]),
               grid_at(j, g.grid2_n[1], g.grid2_v[0], g.grid2_v[1]));
}

// Error of a glMap call (GL 2.1 section 5.1 and F.2.13), GL_NO_ERROR if it defines the map
GLenum map_error(bool two, GLenum target, float u1, float u2, GLint ustride, GLint uorder, float v1, float v2,
                 GLint vstride, GLint vorder, const void* points) {
    const int idx = map_index(target, two);
    if (idx < 0) return GL_INVALID_ENUM;
    const GLint k = static_cast<GLint>(kMapSize[idx]), mo = static_cast<GLint>(kMaxEvalOrder);
    if (u1 == u2 || uorder < 1 || uorder > mo || ustride < k) return GL_INVALID_VALUE;
    if (two && (v1 == v2 || vorder < 1 || vorder > mo || vstride < k)) return GL_INVALID_VALUE;
    if (!points) return GL_INVALID_VALUE;
    if (ctx().active_tex_unit != 0u) return GL_INVALID_OPERATION;
    return GL_NO_ERROR;
}

void map_store(bool two, GLenum target, float u1, float u2, uint32_t uorder, float v1, float v2, uint32_t vorder,
               const float* pts) {
    const int idx = map_index(target, two);
    EvalMap& m = (two ? ctx().eval2 : ctx().eval1)[idx];
    const size_t n = size_t{uorder} * vorder * kMapSize[idx];
    if (!m.pts.resize(n)) return set_err(GL_OUT_OF_MEMORY);
    for (size_t i = 0; i < n; ++i) m.pts[i] = pts[i];
    m.u1 = u1, m.u2 = u2, m.v1 = v1, m.v2 = v2, m.uorder = uorder, m.vorder = vorder;
}

// glMap1 / glMap2: the control points are copied packed, also into a display list
template <class T>
void map_define(bool two, GLenum target, T u1, T u2, GLint ustride, GLint uorder, T v1, T v2, GLint vstride,
                GLint vorder, const T* points) {
    const float fu1 = static_cast<float>(u1), fu2 = static_cast<float>(u2);
    const float fv1 = static_cast<float>(v1), fv2 = static_cast<float>(v2);
    const GLenum err = map_error(two, target, fu1, fu2, ustride, uorder, fv1, fv2, vstride, vorder, points);
    gpu::Vec<float> pts;
    uint32_t uo = 0, vo = 0;
    if (err == GL_NO_ERROR) {
        const uint32_t k = kMapSize[map_index(target, two)];
        uo = static_cast<uint32_t>(uorder), vo = two ? static_cast<uint32_t>(vorder) : 1u;
        if (!pts.resize(size_t{uo} * vo * k)) return set_err(GL_OUT_OF_MEMORY);
        for (uint32_t i = 0; i < uo; ++i)
            for (uint32_t j = 0; j < vo; ++j)
                for (uint32_t c = 0; c < k; ++c)
                    pts[(i * vo + j) * k + c] = static_cast<float>(
                        points[size_t(i) * size_t(ustride) + size_t(j) * size_t(two ? vstride : 0) + c]);
    }
    auto run = [=](const void* d) {
        if (err != GL_NO_ERROR) return set_err(err);
        map_store(two, target, fu1, fu2, uo, fv1, fv2, vo, static_cast<const float*>(d));
    };
    const size_t bytes = pts.size() * sizeof(float);
    if (gl_compile_data(bytes ? pts.data() : nullptr, bytes, run)) return;
    run(pts.data());
}

template <class T> void get_map(GLenum target, GLenum query, T* v) {
    if (begin_reject()) return;
    const bool two = map_index(target, true) >= 0;
    const int idx = map_index(target, two);
    if (idx < 0) return set_err(GL_INVALID_ENUM);
    const EvalMap& m = (two ? ctx().eval2 : ctx().eval1)[idx];
    const uint32_t uo = m.uorder ? m.uorder : 1u, vo = two && m.uorder ? m.vorder : 1u;
    auto put = [&](uint32_t i, float f) {
        if constexpr (__is_same(T, GLint)) v[i] = static_cast<GLint>(f < 0.0f ? f - 0.5f : f + 0.5f);
        else v[i] = static_cast<T>(f);
    };
    if (!v) return;
    const uint32_t n = query == GL_COEFF ? uo * vo * kMapSize[idx] : query == GL_ORDER ? (two ? 2u : 1u) : two ? 4u : 2u;
    if (!pack_fits(uint64_t{n} * sizeof(T))) return set_err(GL_INVALID_OPERATION);
    if (query == GL_COEFF) {
        const float* p = map_points(m, idx);
        for (uint32_t i = 0; i < n; ++i) put(i, p[i]);
    } else if (query == GL_ORDER) {
        put(0, static_cast<float>(uo));
        if (two) put(1, static_cast<float>(vo));
    } else if (query == GL_DOMAIN) {
        put(0, m.uorder ? m.u1 : 0.0f), put(1, m.uorder ? m.u2 : 1.0f);
        if (two) put(2, m.uorder ? m.v1 : 0.0f), put(3, m.uorder ? m.v2 : 1.0f);
    } else {
        set_err(GL_INVALID_ENUM);
    }
}

void map_grid1(GLint un, float u1, float u2) {
    if (gl_compile([=] { map_grid1(un, u1, u2); })) return;
    if (un < 1) return set_err(GL_INVALID_VALUE);
    GlContext& g = ctx();
    g.grid1_n = static_cast<uint32_t>(un), g.grid1_u[0] = u1, g.grid1_u[1] = u2;
}

void map_grid2(GLint un, float u1, float u2, GLint vn, float v1, float v2) {
    if (gl_compile([=] { map_grid2(un, u1, u2, vn, v1, v2); })) return;
    if (un < 1 || vn < 1) return set_err(GL_INVALID_VALUE);
    GlContext& g = ctx();
    g.grid2_n[0] = static_cast<uint32_t>(un), g.grid2_u[0] = u1, g.grid2_u[1] = u2;
    g.grid2_n[1] = static_cast<uint32_t>(vn), g.grid2_v[0] = v1, g.grid2_v[1] = v2;
}

} // namespace

int glint::eval_state(GLenum pname, GLfloat* p) {
    const GlContext& g = ctx();
    switch (pname) {
    case GL_MAX_EVAL_ORDER: p[0] = static_cast<float>(kMaxEvalOrder); return 1;
    case GL_MAP1_GRID_DOMAIN: p[0] = g.grid1_u[0], p[1] = g.grid1_u[1]; return 2;
    case GL_MAP1_GRID_SEGMENTS: p[0] = static_cast<float>(g.grid1_n); return 1;
    case GL_MAP2_GRID_DOMAIN: p[0] = g.grid2_u[0], p[1] = g.grid2_u[1], p[2] = g.grid2_v[0], p[3] = g.grid2_v[1]; return 4;
    case GL_MAP2_GRID_SEGMENTS: p[0] = static_cast<float>(g.grid2_n[0]), p[1] = static_cast<float>(g.grid2_n[1]); return 2;
    default: return 0;
    }
}

void glMap1f(GLenum target, GLfloat u1, GLfloat u2, GLint stride, GLint order, const GLfloat* points) {
    if (core_rejects()) return;
    map_define<GLfloat>(false, target, u1, u2, stride, order, 0.0f, 1.0f, 0, 1, points);
}
void glMap1d(GLenum target, GLdouble u1, GLdouble u2, GLint stride, GLint order, const GLdouble* points) {
    if (core_rejects()) return;
    map_define<GLdouble>(false, target, u1, u2, stride, order, 0.0, 1.0, 0, 1, points);
}
void glMap2f(GLenum target, GLfloat u1, GLfloat u2, GLint ustride, GLint uorder, GLfloat v1, GLfloat v2,
             GLint vstride, GLint vorder, const GLfloat* points) {
    if (core_rejects()) return;
    map_define<GLfloat>(true, target, u1, u2, ustride, uorder, v1, v2, vstride, vorder, points);
}
void glMap2d(GLenum target, GLdouble u1, GLdouble u2, GLint ustride, GLint uorder, GLdouble v1, GLdouble v2,
             GLint vstride, GLint vorder, const GLdouble* points) {
    if (core_rejects()) return;
    map_define<GLdouble>(true, target, u1, u2, ustride, uorder, v1, v2, vstride, vorder, points);
}
void glGetMapfv(GLenum target, GLenum query, GLfloat* v) { if (core_rejects()) return; get_map(target, query, v); }
void glGetMapdv(GLenum target, GLenum query, GLdouble* v) { if (core_rejects()) return; get_map(target, query, v); }
void glGetMapiv(GLenum target, GLenum query, GLint* v) { if (core_rejects()) return; get_map(target, query, v); }

void glEvalCoord1f(GLfloat u) {
    if (core_rejects()) return;
    if (!dl_compile_attr([=] { glEvalCoord1f(u); })) eval_coord(false, u, 0.0f);
}
void glEvalCoord1d(GLdouble u) { glEvalCoord1f(static_cast<GLfloat>(u)); }
void glEvalCoord1fv(const GLfloat* u) { if (u) glEvalCoord1f(u[0]); }
void glEvalCoord1dv(const GLdouble* u) { if (u) glEvalCoord1f(static_cast<GLfloat>(u[0])); }
void glEvalCoord2f(GLfloat u, GLfloat v) {
    if (core_rejects()) return;
    if (!dl_compile_attr([=] { glEvalCoord2f(u, v); })) eval_coord(true, u, v);
}
void glEvalCoord2d(GLdouble u, GLdouble v) { glEvalCoord2f(static_cast<GLfloat>(u), static_cast<GLfloat>(v)); }
void glEvalCoord2fv(const GLfloat* u) { if (u) glEvalCoord2f(u[0], u[1]); }
void glEvalCoord2dv(const GLdouble* u) { if (u) glEvalCoord2f(static_cast<GLfloat>(u[0]), static_cast<GLfloat>(u[1])); }
void glEvalPoint1(GLint i) {
    if (core_rejects()) return;
    if (!dl_compile_attr([=] { glEvalPoint1(i); })) eval_point1(i);
}
void glEvalPoint2(GLint i, GLint j) {
    if (core_rejects()) return;
    if (!dl_compile_attr([=] { glEvalPoint2(i, j); })) eval_point2(i, j);
}

void glMapGrid1f(GLint un, GLfloat u1, GLfloat u2) { if (core_rejects()) return; map_grid1(un, u1, u2); }
void glMapGrid1d(GLint un, GLdouble u1, GLdouble u2) {
    if (core_rejects()) return;
    map_grid1(un, static_cast<float>(u1), static_cast<float>(u2));
}
void glMapGrid2f(GLint un, GLfloat u1, GLfloat u2, GLint vn, GLfloat v1, GLfloat v2) {
    if (core_rejects()) return;
    map_grid2(un, u1, u2, vn, v1, v2);
}
void glMapGrid2d(GLint un, GLdouble u1, GLdouble u2, GLint vn, GLdouble v1, GLdouble v2) {
    if (core_rejects()) return;
    map_grid2(un, static_cast<float>(u1), static_cast<float>(u2), vn, static_cast<float>(v1), static_cast<float>(v2));
}

void glEvalMesh1(GLenum mode, GLint i1, GLint i2) {
    if (core_rejects()) return;
    if (gl_compile([=] { glEvalMesh1(mode, i1, i2); })) return;
    if (mode != GL_POINT && mode != GL_LINE) return set_err(GL_INVALID_ENUM);
    glBegin(mode == GL_POINT ? GL_POINTS : GL_LINE_STRIP);
    for (GLint i = i1; i <= i2; ++i) eval_point1(i);
    glEnd();
}

void glEvalMesh2(GLenum mode, GLint i1, GLint i2, GLint j1, GLint j2) {
    if (core_rejects()) return;
    if (gl_compile([=] { glEvalMesh2(mode, i1, i2, j1, j2); })) return;
    if (mode == GL_FILL) {
        for (GLint j = j1; j < j2; ++j) {
            glBegin(GL_QUAD_STRIP);
            for (GLint i = i1; i <= i2; ++i) eval_point2(i, j), eval_point2(i, j + 1);
            glEnd();
        }
    } else if (mode == GL_LINE) {
        for (GLint j = j1; j <= j2; ++j) {
            glBegin(GL_LINE_STRIP);
            for (GLint i = i1; i <= i2; ++i) eval_point2(i, j);
            glEnd();
        }
        for (GLint i = i1; i <= i2; ++i) {
            glBegin(GL_LINE_STRIP);
            for (GLint j = j1; j <= j2; ++j) eval_point2(i, j);
            glEnd();
        }
    } else if (mode == GL_POINT) {
        glBegin(GL_POINTS);
        for (GLint j = j1; j <= j2; ++j)
            for (GLint i = i1; i <= i2; ++i) eval_point2(i, j);
        glEnd();
    } else {
        set_err(GL_INVALID_ENUM);
    }
}
