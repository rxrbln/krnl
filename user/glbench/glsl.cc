// OpenGL micro benchmark: fragment shader bound fills (ALU, indexed uniforms, conditions, loops)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bench.h"
#include "libc/string.h"

namespace {

const char* const kVs = "#version 120\n"
                        "varying vec2 uv;\n"
                        "void main() { uv = gl_MultiTexCoord0.xy; gl_Position = ftransform(); }\n";

struct Case {
    const char* name;
    const char* fs;
};

const Case kCases[] = {
    {"glsl alu 1024x768", "#version 120\n"
                          "varying vec2 uv;\n"
                          "uniform vec4 k;\n"
                          "void main() {\n"
                          "  vec4 c = vec4(uv, 0.5, 1.0);\n"
                          "  for (int i = 0; i < 8; ++i) c = fract(c * k + c.yzwx);\n"
                          "  gl_FragColor = c;\n"
                          "}\n"},
    {"glsl uniform array 1024x768", "#version 120\n"
                                    "varying vec2 uv;\n"
                                    "uniform vec4 pal[16];\n"
                                    "void main() {\n"
                                    "  int i = int(uv.x * 255.0), j = int(uv.y * 255.0);\n"
                                    "  vec4 c = pal[clamp(i, 0, 15)] + pal[clamp(j, 0, 15)];\n"
                                    "  c += pal[clamp(i - j, 0, 15)] * pal[clamp(i + j, 0, 15)];\n"
                                    "  c += pal[clamp(i / 2, 0, 15)] - pal[clamp(j / 3, 0, 15)];\n"
                                    "  gl_FragColor = c;\n"
                                    "}\n"},
    {"glsl conditions 1024x768", "#version 120\n"
                                 "varying vec2 uv;\n"
                                 "uniform vec4 k;\n"
                                 "void main() {\n"
                                 "  bool a = uv.x > k.x, b = uv.y > k.y;\n"
                                 "  vec4 c = vec4(0.0), d = vec4(1.0);\n"
                                 "  if (a) c.x = 1.0; else c.y = 1.0;\n"
                                 "  if (a) d.z = 0.0;\n"
                                 "  if (b) c.z = 0.5; else d.x = 0.25;\n"
                                 "  if (a && b) c.w = 1.0;\n"
                                 "  if (b) d.y = c.x;\n"
                                 "  if (a || b) c += d * k;\n"
                                 "  gl_FragColor = c;\n"
                                 "}\n"},
    {"glsl loop + local array 1024x768", "#version 120\n"
                                         "varying vec2 uv;\n"
                                         "uniform vec4 k;\n"
                                         "void main() {\n"
                                         "  float v[8];\n"
                                         "  for (int i = 0; i < 8; ++i) v[i] = float(i) * k.x + uv.x;\n"
                                         "  float s = 0.0;\n"
                                         "  for (int i = 0; i < 8; ++i) {\n"
                                         "    int j = int(mod(uv.y * 7.0 + float(i), 8.0));\n"
                                         "    if (v[j] > k.y) s += v[j]; else s -= k.z;\n"
                                         "  }\n"
                                         "  gl_FragColor = vec4(s, fract(s), uv);\n"
                                         "}\n"},
};

GLuint compile(GLenum type, const char* src) {
    const GLuint s = glCreateShader(type);
    glShaderSource(s, 1, &src, nullptr);
    glCompileShader(s);
    GLint ok = 0;
    glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
    if (ok) return s;
    char log[512];
    glGetShaderInfoLog(s, sizeof(log), nullptr, log);
    printf("[glbench] shader does not compile: %s\n", log);
    glDeleteShader(s);
    return 0;
}

void area_quad(float w, float h) {
    glBegin(GL_QUADS);
    glTexCoord2f(0, 0), glVertex2f(0, 0);
    glTexCoord2f(1, 0), glVertex2f(w, 0);
    glTexCoord2f(1, 1), glVertex2f(w, h);
    glTexCoord2f(0, 1), glVertex2f(0, h);
    glEnd();
}

} // namespace

uint32_t glbench::glsl_tests() {
    uint32_t bad = 0;
    const GLuint vs = compile(GL_VERTEX_SHADER, kVs);
    if (!vs) return 1;
    float pal[16 * 4];
    for (uint32_t i = 0; i < 16 * 4; ++i) pal[i] = static_cast<float>(i) / 64.0f;
    for (const Case& c : kCases) {
        const GLuint fs = compile(GL_FRAGMENT_SHADER, c.fs);
        const GLuint p = glCreateProgram();
        GLint ok = 0;
        if (fs) glAttachShader(p, vs), glAttachShader(p, fs), glLinkProgram(p), glGetProgramiv(p, GL_LINK_STATUS, &ok);
        if (!ok) {
            printf("%-34s not linked\n", c.name);
            ++bad;
        } else {
            glUseProgram(p);
            glUniform4f(glGetUniformLocation(p, "k"), 1.37f, 0.5f, 0.25f, 0.75f);
            glUniform4fv(glGetUniformLocation(p, "pal"), 16, pal);
            bench(c.name, 16, [] {
                for (int i = 0; i < 16; ++i) area_quad(1024, 768);
                glFinish();
            });
            glUseProgram(0);
        }
        glDeleteProgram(p);
        if (fs) glDeleteShader(fs);
    }
    glDeleteShader(vs);
    if (const GLenum e = glGetError()) printf("[glbench] GL error %x\n", e), ++bad;
    return bad;
}
