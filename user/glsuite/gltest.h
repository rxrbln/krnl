// What the tests of glsuite share: programs, a target of kN x kN pixels, comparisons
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "GL/gl.h"
#include "libc/stdio.h"
#include "libc/string.h"

namespace gltest {

constexpr int kN = 32;
using Image = GLfloat[kN][kN][4];
inline Image g_px;
inline bool g_ok, g_no_memory; // of the running test
inline char g_lacks[64]; // what the running test found missing: it is skipped

inline const char* const kVs = "#version 150\nvoid main() { gl_Position = vec4(gl_VertexID == 1 ? 3 : -1, gl_VertexID == 2 ? 3 : -1, 0.5, 1); }";

inline bool has(const char* name) {
    GLint n = 0;
    glGetIntegerv(GL_NUM_EXTENSIONS, &n);
    for (GLint i = 0; i < n; ++i)
        if (!strcmp(reinterpret_cast<const char*>(glGetStringi(GL_EXTENSIONS, static_cast<GLuint>(i))), name)) return true;
    return false;
}

inline GLuint link(GLuint p) {
    GLint ok = 0;
    char log[512] = "";
    glLinkProgram(p), glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) glGetProgramInfoLog(p, sizeof log, nullptr, log), printf("  link: %s\n", log), g_ok = false;
    return p;
}
// head goes before the source, for the #version and #extension lines that shaders share
inline void attach(GLuint p, GLenum stage, const char* src, const char* head = "") {
    const GLuint s = glCreateShader(stage);
    const GLchar* text[2] = {head, src};
    GLint ok = 0;
    char log[512] = "";
    glShaderSource(s, 2, text, nullptr), glCompileShader(s), glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (!ok) glGetShaderInfoLog(s, sizeof log, nullptr, log), printf("  compile: %s\n", log), g_ok = false;
    glAttachShader(p, s), glDeleteShader(s);
}
inline GLuint program(const char* vs, const char* fs, const char* gs = nullptr) {
    const GLuint p = glCreateProgram();
    attach(p, GL_VERTEX_SHADER, vs), attach(p, GL_FRAGMENT_SHADER, fs);
    if (gs) attach(p, GL_GEOMETRY_SHADER, gs);
    return link(p);
}

inline void draw() { glDrawArrays(GL_TRIANGLES, 0, 3); }
inline void clear(float r = 0, float g = 0, float b = 0) { glClearColor(r, g, b, 0), glClear(GL_COLOR_BUFFER_BIT); }
inline void read() { glReadPixels(0, 0, kN, kN, GL_RGBA, GL_FLOAT, g_px); }

inline bool close(float a, float b, float tol) { return a - b <= tol && b - a <= tol; }
inline void expect(int x, int y, float r, float g, float b, float tol = 0.004f) {
    const GLfloat* p = g_px[y][x];
    if (close(p[0], r, tol) && close(p[1], g, tol) && close(p[2], b, tol)) return;
    printf("  pixel %d, %d: %d %d %d, not %d %d %d (1/1000)\n", x, y, static_cast<int>(p[0] * 1000), static_cast<int>(p[1] * 1000), static_cast<int>(p[2] * 1000),
           static_cast<int>(r * 1000), static_cast<int>(g * 1000), static_cast<int>(b * 1000));
    g_ok = false;
}

inline void nearest(GLenum target) { glTexParameteri(target, GL_TEXTURE_MIN_FILTER, GL_NEAREST), glTexParameteri(target, GL_TEXTURE_MAG_FILTER, GL_NEAREST); }

} // namespace gltest
