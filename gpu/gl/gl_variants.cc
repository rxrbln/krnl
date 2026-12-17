// GL 1.0 - 2.1 entry points that convert their arguments and forward to the float entry points.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "gl/gl.h"
#include "core/util/sw_fmt.h"

namespace {

// Integer colour and normal components (GL 2.1 table 2.9): signed (2c + 1) / (2^b - 1), unsigned c / (2^b - 1).
inline float nf(GLbyte c) { return (2.0f * c + 1.0f) / 255.0f; }
inline float nf(GLshort c) { return (2.0f * c + 1.0f) / 65535.0f; }
inline float nf(GLint c) { return static_cast<float>((2.0 * c + 1.0) / 4294967295.0); }
inline float nf(GLubyte c) { return c / 255.0f; }
inline float nf(GLushort c) { return c / 65535.0f; }
inline float nf(GLuint c) { return static_cast<float>(c / 4294967295.0); }
template <typename T> inline float pf(T c) { return static_cast<float>(c); }
inline float hf(GLhalfNV h) { return gpu::sw::h2f(h); }

} // namespace

extern "C" {

// Colours: N normalized components, s/v pointer forms.
#define COLOR3(sfx, T) \
    void glColor3##sfx(T r, T g, T b) { glColor3f(nf(r), nf(g), nf(b)); } \
    void glColor3##sfx##v(const T* v) { if (v) glColor3f(nf(v[0]), nf(v[1]), nf(v[2])); }
#define COLOR4(sfx, T) \
    void glColor4##sfx(T r, T g, T b, T a) { glColor4f(nf(r), nf(g), nf(b), nf(a)); } \
    void glColor4##sfx##v(const T* v) { if (v) glColor4f(nf(v[0]), nf(v[1]), nf(v[2]), nf(v[3])); }
COLOR3(b, GLbyte) COLOR3(s, GLshort) COLOR3(i, GLint) COLOR3(us, GLushort) COLOR3(ui, GLuint)
COLOR4(b, GLbyte) COLOR4(s, GLshort) COLOR4(i, GLint) COLOR4(us, GLushort) COLOR4(ui, GLuint)
void glColor3ubv(const GLubyte* v) { if (v) glColor3f(nf(v[0]), nf(v[1]), nf(v[2])); }
void glColor3dv(const GLdouble* v) { if (v) glColor3f(pf(v[0]), pf(v[1]), pf(v[2])); }
void glColor4dv(const GLdouble* v) { if (v) glColor4f(pf(v[0]), pf(v[1]), pf(v[2]), pf(v[3])); }

#define SCOLOR3(sfx, T, cv) \
    void glSecondaryColor3##sfx(T r, T g, T b) { glSecondaryColor3f(cv(r), cv(g), cv(b)); } \
    void glSecondaryColor3##sfx##v(const T* v) { if (v) glSecondaryColor3f(cv(v[0]), cv(v[1]), cv(v[2])); }
SCOLOR3(b, GLbyte, nf) SCOLOR3(s, GLshort, nf) SCOLOR3(i, GLint, nf) SCOLOR3(ub, GLubyte, nf)
SCOLOR3(us, GLushort, nf) SCOLOR3(ui, GLuint, nf) SCOLOR3(d, GLdouble, pf)

#define NORMAL3(sfx, T, cv) \
    void glNormal3##sfx(T x, T y, T z) { glNormal3f(cv(x), cv(y), cv(z)); } \
    void glNormal3##sfx##v(const T* v) { if (v) glNormal3f(cv(v[0]), cv(v[1]), cv(v[2])); }
NORMAL3(b, GLbyte, nf) NORMAL3(s, GLshort, nf) NORMAL3(i, GLint, nf) NORMAL3(d, GLdouble, pf)

// Texture coordinates, vertices, raster and window positions: plain conversion.
#define TEX1(sfx, T) \
    void glTexCoord1##sfx(T s) { glTexCoord1f(pf(s)); } \
    void glTexCoord1##sfx##v(const T* v) { if (v) glTexCoord1f(pf(v[0])); }
#define TEX2(sfx, T) \
    void glTexCoord2##sfx(T s, T t) { glTexCoord2f(pf(s), pf(t)); } \
    void glTexCoord2##sfx##v(const T* v) { if (v) glTexCoord2f(pf(v[0]), pf(v[1])); }
#define TEX3(sfx, T) \
    void glTexCoord3##sfx(T s, T t, T r) { glTexCoord3f(pf(s), pf(t), pf(r)); } \
    void glTexCoord3##sfx##v(const T* v) { if (v) glTexCoord3f(pf(v[0]), pf(v[1]), pf(v[2])); }
#define TEX4(sfx, T) \
    void glTexCoord4##sfx(T s, T t, T r, T q) { glTexCoord4f(pf(s), pf(t), pf(r), pf(q)); } \
    void glTexCoord4##sfx##v(const T* v) { if (v) glTexCoord4f(pf(v[0]), pf(v[1]), pf(v[2]), pf(v[3])); }
TEX1(s, GLshort) TEX1(i, GLint) TEX1(d, GLdouble)
TEX2(s, GLshort) TEX2(i, GLint) TEX2(d, GLdouble)
TEX3(s, GLshort) TEX3(i, GLint) TEX3(d, GLdouble)
TEX4(s, GLshort) TEX4(i, GLint) TEX4(d, GLdouble)
void glTexCoord1fv(const GLfloat* v) { if (v) glTexCoord1f(v[0]); }
void glTexCoord3fv(const GLfloat* v) { if (v) glTexCoord3f(v[0], v[1], v[2]); }
void glTexCoord4fv(const GLfloat* v) { if (v) glTexCoord4f(v[0], v[1], v[2], v[3]); }

void glMultiTexCoord1f(GLenum u, GLfloat s) { glMultiTexCoord4f(u, s, 0.0f, 0.0f, 1.0f); }
void glMultiTexCoord3f(GLenum u, GLfloat s, GLfloat t, GLfloat r) { glMultiTexCoord4f(u, s, t, r, 1.0f); }
void glMultiTexCoord1fv(GLenum u, const GLfloat* v) { if (v) glMultiTexCoord1f(u, v[0]); }
void glMultiTexCoord3fv(GLenum u, const GLfloat* v) { if (v) glMultiTexCoord3f(u, v[0], v[1], v[2]); }
void glMultiTexCoord4fv(GLenum u, const GLfloat* v) { if (v) glMultiTexCoord4f(u, v[0], v[1], v[2], v[3]); }
#define MTEXT(sfx, T) \
    void glMultiTexCoord1##sfx(GLenum u, T s) { glMultiTexCoord1f(u, pf(s)); } \
    void glMultiTexCoord1##sfx##v(GLenum u, const T* v) { if (v) glMultiTexCoord1f(u, pf(v[0])); } \
    void glMultiTexCoord2##sfx(GLenum u, T s, T t) { glMultiTexCoord2f(u, pf(s), pf(t)); } \
    void glMultiTexCoord2##sfx##v(GLenum u, const T* v) { if (v) glMultiTexCoord2f(u, pf(v[0]), pf(v[1])); } \
    void glMultiTexCoord3##sfx(GLenum u, T s, T t, T r) { glMultiTexCoord3f(u, pf(s), pf(t), pf(r)); } \
    void glMultiTexCoord3##sfx##v(GLenum u, const T* v) { if (v) glMultiTexCoord3f(u, pf(v[0]), pf(v[1]), pf(v[2])); } \
    void glMultiTexCoord4##sfx(GLenum u, T s, T t, T r, T q) { glMultiTexCoord4f(u, pf(s), pf(t), pf(r), pf(q)); } \
    void glMultiTexCoord4##sfx##v(GLenum u, const T* v) { \
        if (v) glMultiTexCoord4f(u, pf(v[0]), pf(v[1]), pf(v[2]), pf(v[3])); }
MTEXT(s, GLshort) MTEXT(i, GLint) MTEXT(d, GLdouble)

void glVertex2s(GLshort x, GLshort y) { glVertex2f(x, y); }
void glVertex2sv(const GLshort* v) { if (v) glVertex2f(v[0], v[1]); }
void glVertex2iv(const GLint* v) { if (v) glVertex2f(pf(v[0]), pf(v[1])); }
void glVertex2dv(const GLdouble* v) { if (v) glVertex2f(pf(v[0]), pf(v[1])); }
void glVertex3s(GLshort x, GLshort y, GLshort z) { glVertex3f(x, y, z); }
void glVertex3sv(const GLshort* v) { if (v) glVertex3f(v[0], v[1], v[2]); }
void glVertex3i(GLint x, GLint y, GLint z) { glVertex3f(pf(x), pf(y), pf(z)); }
void glVertex3iv(const GLint* v) { if (v) glVertex3f(pf(v[0]), pf(v[1]), pf(v[2])); }
void glVertex3dv(const GLdouble* v) { if (v) glVertex3f(pf(v[0]), pf(v[1]), pf(v[2])); }
void glVertex4s(GLshort x, GLshort y, GLshort z, GLshort w) { glVertex4f(x, y, z, w); }
void glVertex4sv(const GLshort* v) { if (v) glVertex4f(v[0], v[1], v[2], v[3]); }
void glVertex4i(GLint x, GLint y, GLint z, GLint w) { glVertex4f(pf(x), pf(y), pf(z), pf(w)); }
void glVertex4iv(const GLint* v) { if (v) glVertex4f(pf(v[0]), pf(v[1]), pf(v[2]), pf(v[3])); }
void glVertex4dv(const GLdouble* v) { if (v) glVertex4f(pf(v[0]), pf(v[1]), pf(v[2]), pf(v[3])); }

#define POS2(fn, sfx, T) \
    void fn##2##sfx(T x, T y) { fn##4f(pf(x), pf(y), 0.0f, 1.0f); } \
    void fn##2##sfx##v(const T* v) { if (v) fn##4f(pf(v[0]), pf(v[1]), 0.0f, 1.0f); }
#define POS3(fn, sfx, T) \
    void fn##3##sfx(T x, T y, T z) { fn##4f(pf(x), pf(y), pf(z), 1.0f); } \
    void fn##3##sfx##v(const T* v) { if (v) fn##4f(pf(v[0]), pf(v[1]), pf(v[2]), 1.0f); }
#define POS4(fn, sfx, T) \
    void fn##4##sfx##v(const T* v) { if (v) fn##4f(pf(v[0]), pf(v[1]), pf(v[2]), pf(v[3])); }
#define POS4S(fn, sfx, T) \
    void fn##4##sfx(T x, T y, T z, T w) { fn##4f(pf(x), pf(y), pf(z), pf(w)); } POS4(fn, sfx, T)
POS2(glRasterPos, s, GLshort) POS2(glRasterPos, i, GLint) POS2(glRasterPos, f, GLfloat) POS2(glRasterPos, d, GLdouble)
POS3(glRasterPos, s, GLshort) POS3(glRasterPos, i, GLint) POS3(glRasterPos, f, GLfloat) POS3(glRasterPos, d, GLdouble)
POS4S(glRasterPos, s, GLshort) POS4S(glRasterPos, i, GLint) POS4S(glRasterPos, d, GLdouble) POS4(glRasterPos, f, GLfloat)

#define WPOS(sfx, T) \
    void glWindowPos2##sfx(T x, T y) { glWindowPos3f(pf(x), pf(y), 0.0f); } \
    void glWindowPos2##sfx##v(const T* v) { if (v) glWindowPos3f(pf(v[0]), pf(v[1]), 0.0f); } \
    void glWindowPos3##sfx##v(const T* v) { if (v) glWindowPos3f(pf(v[0]), pf(v[1]), pf(v[2])); }
#define WPOS3(sfx, T) void glWindowPos3##sfx(T x, T y, T z) { glWindowPos3f(pf(x), pf(y), pf(z)); }
WPOS(s, GLshort) WPOS(i, GLint) WPOS(f, GLfloat) WPOS(d, GLdouble)
WPOS3(s, GLshort) WPOS3(i, GLint) WPOS3(d, GLdouble)

#define RECT(sfx, T) \
    void glRect##sfx##v(const T* a, const T* b) { if (a && b) glRectf(pf(a[0]), pf(a[1]), pf(b[0]), pf(b[1])); }
#define RECTS(sfx, T) \
    void glRect##sfx(T x1, T y1, T x2, T y2) { glRectf(pf(x1), pf(y1), pf(x2), pf(y2)); } RECT(sfx, T)
RECTS(s, GLshort) RECTS(i, GLint) RECTS(d, GLdouble) RECT(f, GLfloat)

#define INDEX(sfx, T) \
    void glIndex##sfx(T c) { glIndexf(pf(c)); } \
    void glIndex##sfx##v(const T* c) { if (c) glIndexf(pf(c[0])); }
INDEX(s, GLshort) INDEX(i, GLint) INDEX(d, GLdouble) INDEX(ub, GLubyte)
void glIndexfv(const GLfloat* c) { if (c) glIndexf(c[0]); }

void glFogCoordd(GLdouble f) { glFogCoordf(pf(f)); }
void glFogCoorddv(const GLdouble* f) { if (f) glFogCoordf(pf(f[0])); }

// Generic attributes: plain (4xv) or normalized (4Nxv) conversion.
#define VA(sfx, T) \
    void glVertexAttrib1##sfx(GLuint i, T x) { glVertexAttrib4f(i, pf(x), 0.0f, 0.0f, 1.0f); } \
    void glVertexAttrib1##sfx##v(GLuint i, const T* v) { if (v) glVertexAttrib4f(i, pf(v[0]), 0.0f, 0.0f, 1.0f); } \
    void glVertexAttrib2##sfx(GLuint i, T x, T y) { glVertexAttrib4f(i, pf(x), pf(y), 0.0f, 1.0f); } \
    void glVertexAttrib2##sfx##v(GLuint i, const T* v) { if (v) glVertexAttrib4f(i, pf(v[0]), pf(v[1]), 0.0f, 1.0f); } \
    void glVertexAttrib3##sfx(GLuint i, T x, T y, T z) { glVertexAttrib4f(i, pf(x), pf(y), pf(z), 1.0f); } \
    void glVertexAttrib3##sfx##v(GLuint i, const T* v) { \
        if (v) glVertexAttrib4f(i, pf(v[0]), pf(v[1]), pf(v[2]), 1.0f); } \
    void glVertexAttrib4##sfx(GLuint i, T x, T y, T z, T w) { glVertexAttrib4f(i, pf(x), pf(y), pf(z), pf(w)); }
VA(s, GLshort) VA(d, GLdouble)
#define VA4V(sfx, T) \
    void glVertexAttrib4##sfx##v(GLuint i, const T* v) { if (v) glVertexAttrib4f(i, pf(v[0]), pf(v[1]), pf(v[2]), pf(v[3])); }
#define VA4N(sfx, T) \
    void glVertexAttrib4N##sfx##v(GLuint i, const T* v) { if (v) glVertexAttrib4f(i, nf(v[0]), nf(v[1]), nf(v[2]), nf(v[3])); }
VA4V(s, GLshort) VA4V(d, GLdouble) VA4V(b, GLbyte) VA4V(i, GLint) VA4V(ub, GLubyte) VA4V(us, GLushort) VA4V(ui, GLuint)
VA4N(b, GLbyte) VA4N(s, GLshort) VA4N(i, GLint) VA4N(ub, GLubyte) VA4N(us, GLushort) VA4N(ui, GLuint)
void glVertexAttrib4Nub(GLuint i, GLubyte x, GLubyte y, GLubyte z, GLubyte w) { glVertexAttrib4f(i, nf(x), nf(y), nf(z), nf(w)); }

// NV_half_float: the conventional attributes from half-precision components
void glVertex2hNV(GLhalfNV x, GLhalfNV y) { glVertex2f(hf(x), hf(y)); }
void glVertex2hvNV(const GLhalfNV* v) { if (v) glVertex2f(hf(v[0]), hf(v[1])); }
void glVertex3hNV(GLhalfNV x, GLhalfNV y, GLhalfNV z) { glVertex3f(hf(x), hf(y), hf(z)); }
void glVertex3hvNV(const GLhalfNV* v) { if (v) glVertex3f(hf(v[0]), hf(v[1]), hf(v[2])); }
void glVertex4hNV(GLhalfNV x, GLhalfNV y, GLhalfNV z, GLhalfNV w) { glVertex4f(hf(x), hf(y), hf(z), hf(w)); }
void glVertex4hvNV(const GLhalfNV* v) { if (v) glVertex4f(hf(v[0]), hf(v[1]), hf(v[2]), hf(v[3])); }
void glNormal3hNV(GLhalfNV x, GLhalfNV y, GLhalfNV z) { glNormal3f(hf(x), hf(y), hf(z)); }
void glNormal3hvNV(const GLhalfNV* v) { if (v) glNormal3f(hf(v[0]), hf(v[1]), hf(v[2])); }
void glColor3hNV(GLhalfNV r, GLhalfNV g, GLhalfNV b) { glColor3f(hf(r), hf(g), hf(b)); }
void glColor3hvNV(const GLhalfNV* v) { if (v) glColor3f(hf(v[0]), hf(v[1]), hf(v[2])); }
void glColor4hNV(GLhalfNV r, GLhalfNV g, GLhalfNV b, GLhalfNV a) { glColor4f(hf(r), hf(g), hf(b), hf(a)); }
void glColor4hvNV(const GLhalfNV* v) { if (v) glColor4f(hf(v[0]), hf(v[1]), hf(v[2]), hf(v[3])); }
void glTexCoord1hNV(GLhalfNV s) { glTexCoord1f(hf(s)); }
void glTexCoord1hvNV(const GLhalfNV* v) { if (v) glTexCoord1f(hf(v[0])); }
void glTexCoord2hNV(GLhalfNV s, GLhalfNV t) { glTexCoord2f(hf(s), hf(t)); }
void glTexCoord2hvNV(const GLhalfNV* v) { if (v) glTexCoord2f(hf(v[0]), hf(v[1])); }
void glTexCoord3hNV(GLhalfNV s, GLhalfNV t, GLhalfNV r) { glTexCoord3f(hf(s), hf(t), hf(r)); }
void glTexCoord3hvNV(const GLhalfNV* v) { if (v) glTexCoord3f(hf(v[0]), hf(v[1]), hf(v[2])); }
void glTexCoord4hNV(GLhalfNV s, GLhalfNV t, GLhalfNV r, GLhalfNV q) { glTexCoord4f(hf(s), hf(t), hf(r), hf(q)); }
void glTexCoord4hvNV(const GLhalfNV* v) { if (v) glTexCoord4f(hf(v[0]), hf(v[1]), hf(v[2]), hf(v[3])); }
void glMultiTexCoord1hNV(GLenum u, GLhalfNV s) { glMultiTexCoord1f(u, hf(s)); }
void glMultiTexCoord1hvNV(GLenum u, const GLhalfNV* v) { if (v) glMultiTexCoord1f(u, hf(v[0])); }
void glMultiTexCoord2hNV(GLenum u, GLhalfNV s, GLhalfNV t) { glMultiTexCoord2f(u, hf(s), hf(t)); }
void glMultiTexCoord2hvNV(GLenum u, const GLhalfNV* v) { if (v) glMultiTexCoord2f(u, hf(v[0]), hf(v[1])); }
void glMultiTexCoord3hNV(GLenum u, GLhalfNV s, GLhalfNV t, GLhalfNV r) { glMultiTexCoord3f(u, hf(s), hf(t), hf(r)); }
void glMultiTexCoord3hvNV(GLenum u, const GLhalfNV* v) { if (v) glMultiTexCoord3f(u, hf(v[0]), hf(v[1]), hf(v[2])); }
void glMultiTexCoord4hNV(GLenum u, GLhalfNV s, GLhalfNV t, GLhalfNV r, GLhalfNV q) { glMultiTexCoord4f(u, hf(s), hf(t), hf(r), hf(q)); }
void glMultiTexCoord4hvNV(GLenum u, const GLhalfNV* v) { if (v) glMultiTexCoord4f(u, hf(v[0]), hf(v[1]), hf(v[2]), hf(v[3])); }
void glFogCoordhNV(GLhalfNV f) { glFogCoordf(hf(f)); }
void glFogCoordhvNV(const GLhalfNV* f) { if (f) glFogCoordf(hf(f[0])); }
void glSecondaryColor3hNV(GLhalfNV r, GLhalfNV g, GLhalfNV b) { glSecondaryColor3f(hf(r), hf(g), hf(b)); }
void glSecondaryColor3hvNV(const GLhalfNV* v) { if (v) glSecondaryColor3f(hf(v[0]), hf(v[1]), hf(v[2])); }

// Matrices in double precision.
void glLoadMatrixd(const GLdouble* m) {
    if (!m) return;
    GLfloat f[16];
    for (int i = 0; i < 16; ++i) f[i] = pf(m[i]);
    glLoadMatrixf(f);
}
void glMultMatrixd(const GLdouble* m) {
    if (!m) return;
    GLfloat f[16];
    for (int i = 0; i < 16; ++i) f[i] = pf(m[i]);
    glMultMatrixf(f);
}
void glLoadTransposeMatrixd(const GLdouble* m) {
    if (!m) return;
    GLfloat f[16];
    for (int i = 0; i < 16; ++i) f[i] = pf(m[(i & 3) * 4 + (i >> 2)]);
    glLoadMatrixf(f);
}
void glMultTransposeMatrixd(const GLdouble* m) {
    if (!m) return;
    GLfloat f[16];
    for (int i = 0; i < 16; ++i) f[i] = pf(m[(i & 3) * 4 + (i >> 2)]);
    glMultMatrixf(f);
}
void glRotated(GLdouble a, GLdouble x, GLdouble y, GLdouble z) { glRotatef(pf(a), pf(x), pf(y), pf(z)); }
void glScaled(GLdouble x, GLdouble y, GLdouble z) { glScalef(pf(x), pf(y), pf(z)); }
void glTranslated(GLdouble x, GLdouble y, GLdouble z) { glTranslatef(pf(x), pf(y), pf(z)); }

// Scalar and integer forms of the lighting, fog, point and texture parameter calls.
namespace {
// Integer colours of lights, materials and fog map to [-1, 1] (GL 2.1 section 2.14.1); other values convert.
bool is_color_pname(GLenum p) {
    return p == GL_AMBIENT || p == GL_DIFFUSE || p == GL_SPECULAR || p == GL_EMISSION ||
           p == GL_AMBIENT_AND_DIFFUSE || p == GL_LIGHT_MODEL_AMBIENT || p == GL_FOG_COLOR;
}
int param_count(GLenum p) {
    switch (p) {
    case GL_AMBIENT: case GL_DIFFUSE: case GL_SPECULAR: case GL_EMISSION: case GL_AMBIENT_AND_DIFFUSE:
    case GL_POSITION: case GL_LIGHT_MODEL_AMBIENT: case GL_FOG_COLOR: case GL_TEXTURE_ENV_COLOR:
    case GL_TEXTURE_BORDER_COLOR: case GL_TEXTURE_SWIZZLE_RGBA:
        return 4;
    case GL_SPOT_DIRECTION: case GL_COLOR_INDEXES: case GL_POINT_DISTANCE_ATTENUATION:
        return 3;
    default:
        return 1;
    }
}
void ivtof(GLenum p, const GLint* in, GLfloat* out) {
    const int n = param_count(p);
    for (int i = 0; i < n; ++i) out[i] = is_color_pname(p) ? nf(in[i]) : pf(in[i]);
}
} // namespace

// Scalar forms of vector parameters set the first component, the others zero (as Mesa)
void glLightf(GLenum l, GLenum p, GLfloat v) {
    const GLfloat f[4] = {v, 0.0f, 0.0f, 0.0f};
    glLightfv(l, p, f);
}
void glLighti(GLenum l, GLenum p, GLint v) { glLightf(l, p, pf(v)); }
void glLightiv(GLenum l, GLenum p, const GLint* v) { if (v) { GLfloat f[4]; ivtof(p, v, f); glLightfv(l, p, f); } }
void glLightModelf(GLenum p, GLfloat v) {
    const GLfloat f[4] = {v, 0.0f, 0.0f, 0.0f};
    glLightModelfv(p, f);
}
void glLightModeliv(GLenum p, const GLint* v) { if (v) { GLfloat f[4]; ivtof(p, v, f); glLightModelfv(p, f); } }
void glMateriali(GLenum face, GLenum p, GLint v) { glMaterialf(face, p, pf(v)); }
void glMaterialiv(GLenum face, GLenum p, const GLint* v) {
    if (v) { GLfloat f[4]; ivtof(p, v, f); glMaterialfv(face, p, f); }
}
void glFogiv(GLenum p, const GLint* v) { if (v) { GLfloat f[4]; ivtof(p, v, f); glFogfv(p, f); } }
void glPointParameteri(GLenum p, GLint v) { glPointParameterf(p, pf(v)); }
void glPointParameteriv(GLenum p, const GLint* v) { if (v) { GLfloat f[3]; ivtof(p, v, f); glPointParameterfv(p, f); } }
void glTexEnviv(GLenum t, GLenum p, const GLint* v) {
    if (!v) return;
    GLfloat f[4];
    for (int i = 0; i < param_count(p); ++i) f[i] = p == GL_TEXTURE_ENV_COLOR ? nf(v[i]) : pf(v[i]);
    glTexEnvfv(t, p, f);
}
void glTexParameteriv(GLenum t, GLenum p, const GLint* v) {
    if (!v) return;
    GLfloat f[4];
    for (int i = 0; i < param_count(p); ++i) f[i] = p == GL_TEXTURE_BORDER_COLOR ? nf(v[i]) : pf(v[i]);
    glTexParameterfv(t, p, f);
}
void glPixelStoref(GLenum p, GLfloat v) { glPixelStorei(p, static_cast<GLint>(v < 0.0f ? v - 0.5f : v + 0.5f)); }
void glPixelTransferi(GLenum p, GLint v) { glPixelTransferf(p, pf(v)); }

} // extern "C"
