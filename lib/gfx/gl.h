// The effects of gpu.h by OpenGL 2.1 with framebuffer objects, 3.0 or 3.3 core and later
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "gpu.h"

#include <cstddef>
#include <memory>

#if defined(_WIN32) && !defined(_WIN64)
#define GFX_GLAPI __stdcall
#else
#define GFX_GLAPI
#endif

namespace gfx {

// Functions of the context: type of the result, name without "gl", arguments. Programs look them up by name or
// link them: #define X(r, n, a) t.n = reinterpret_cast<decltype(t.n)>(get("gl" #n));  GFX_GL_FUNCTIONS(X)
#define GFX_GL_FUNCTIONS(X) \
    X(const unsigned char*, GetString, (unsigned)) \
    X(void, GetIntegerv, (unsigned, int*)) \
    X(unsigned, GetError, ()) \
    X(void, Enable, (unsigned)) \
    X(void, Disable, (unsigned)) \
    X(void, ColorMask, (unsigned char, unsigned char, unsigned char, unsigned char)) \
    X(void, Viewport, (int, int, int, int)) \
    X(void, DrawArrays, (unsigned, int, int)) \
    X(void, PixelStorei, (unsigned, int)) \
    X(void, ReadPixels, (int, int, int, int, unsigned, unsigned, void*)) \
    X(void, GenTextures, (int, unsigned*)) \
    X(void, DeleteTextures, (int, const unsigned*)) \
    X(void, BindTexture, (unsigned, unsigned)) \
    X(void, TexParameteri, (unsigned, unsigned, int)) \
    X(void, TexImage2D, (unsigned, int, int, int, int, int, unsigned, unsigned, const void*)) \
    X(void, TexSubImage2D, (unsigned, int, int, int, int, int, unsigned, unsigned, const void*)) \
    X(void, ActiveTexture, (unsigned)) \
    X(unsigned, CreateShader, (unsigned)) \
    X(void, DeleteShader, (unsigned)) \
    X(void, ShaderSource, (unsigned, int, const char* const*, const int*)) \
    X(void, CompileShader, (unsigned)) \
    X(void, GetShaderiv, (unsigned, unsigned, int*)) \
    X(void, GetShaderInfoLog, (unsigned, int, int*, char*)) \
    X(unsigned, CreateProgram, ()) \
    X(void, DeleteProgram, (unsigned)) \
    X(void, AttachShader, (unsigned, unsigned)) \
    X(void, BindAttribLocation, (unsigned, unsigned, const char*)) \
    X(void, LinkProgram, (unsigned)) \
    X(void, GetProgramiv, (unsigned, unsigned, int*)) \
    X(void, GetProgramInfoLog, (unsigned, int, int*, char*)) \
    X(void, UseProgram, (unsigned)) \
    X(int, GetUniformLocation, (unsigned, const char*)) \
    X(void, Uniform1i, (int, int)) \
    X(void, Uniform2f, (int, float, float)) \
    X(void, Uniform4f, (int, float, float, float, float)) \
    X(void, Uniform2fv, (int, int, const float*)) \
    X(void, Uniform4fv, (int, int, const float*)) \
    X(void, GenBuffers, (int, unsigned*)) \
    X(void, DeleteBuffers, (int, const unsigned*)) \
    X(void, BindBuffer, (unsigned, unsigned)) \
    X(void, BufferData, (unsigned, ptrdiff_t, const void*, unsigned)) \
    X(void, EnableVertexAttribArray, (unsigned)) \
    X(void, VertexAttribPointer, (unsigned, int, unsigned, unsigned char, int, const void*)) \
    X(void, GenFramebuffers, (int, unsigned*)) \
    X(void, DeleteFramebuffers, (int, const unsigned*)) \
    X(void, BindFramebuffer, (unsigned, unsigned)) \
    X(void, FramebufferTexture2D, (unsigned, unsigned, unsigned, unsigned, int)) \
    X(unsigned, CheckFramebufferStatus, (unsigned))

// May be null. Vertex arrays are used from OpenGL 3.0 on and samplers from 3.3 on. The status after a reset has to be null
// unless the context has it, from 4.5 on or by KHR_robustness: drivers give addresses for functions that do nothing.
#define GFX_GL_OPTIONAL(X) \
    X(void, GenVertexArrays, (int, unsigned*)) \
    X(void, DeleteVertexArrays, (int, const unsigned*)) \
    X(void, BindVertexArray, (unsigned)) \
    X(void, BindSampler, (unsigned, unsigned)) \
    X(unsigned, GetGraphicsResetStatus, ())

struct GlTable {
#define GFX_GL_MEMBER(r, n, a) r(GFX_GLAPI* n) a = nullptr;
    GFX_GL_FUNCTIONS(GFX_GL_MEMBER)
    GFX_GL_OPTIONAL(GFX_GL_MEMBER)
#undef GFX_GL_MEMBER
    bool complete() const;
};

// State that Gpu::run(), store() and caps() leave changed:
//   the program, the array buffer, the vertex array (without vertex arrays: attribute 0), the framebuffer for reading and drawing,
//   the viewport, texture unit 0 as the active one with its 2D texture and its sampler;
//   off: blending, scissor, depth, stencil, culling, dithering. On: writing of all colours.
//   A source texture is sampled with GL_LINEAR and GL_CLAMP_TO_EDGE from then on.
// State that has to be as in a new context: polygon mode and offset, logic operation, multisample coverage, clip distances,
// rasterizer discard, primitive restart. All other state, pixel storage and buffers included, is as before the call.
// Null if the table is not complete.
std::unique_ptr<Gpu> make_gl(const GlTable& table, const Limits& limits = {});

} // namespace gfx
