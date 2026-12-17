// GPU resets as a context sees them, queries with the size of their client memory (GL_KHR_robustness, GL_ARB_robustness)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"

using namespace glint;

namespace {

// guilty, innocent, unknown of abi::DrmResetStatus; down: the GPU runs nothing any more
bool read_losses(uint32_t n[3], bool& down) {
    GlContext& g = ctx();
    flush_cs();
    abi::DrmReq r{};
    r.op = static_cast<uint32_t>(abi::DrmOp::kResetStatus);
    r.cs_shm_id = static_cast<uint32_t>(g.shm_id), r.cs_shm_off = sizeof(abi::DrmReq);
    if (!drm_call(r, nullptr)) return false;
    const auto* res = reinterpret_cast<const uint8_t*>(g.shm_buf) + sizeof(abi::DrmReq);
    for (uint32_t i = 0; i < 3; ++i) n[i] = abi::rd_le32(res + 4 + i * 4);
    down = abi::rd_le32(res + 16) & abi::kResetGpuDown;
    return true;
}

// Client memory of size bytes for the query made in its lifetime
class Limit {
public:
    explicit Limit(GLsizei size) : ok(size >= 0) {
        if (ok) ctx().pack_limit = static_cast<uint64_t>(size) + 1u;
        else set_err(GL_INVALID_VALUE);
    }
    ~Limit() { ctx().pack_limit = 0; }
    const bool ok;
};

} // namespace

bool glint::robust_init() {
    bool down = false;
    return read_losses(ctx().losses, down) && !down;
}

GLenum glGetGraphicsResetStatus() {
    GlContext& g = ctx();
    if (!g.lose_on_reset) return GL_NO_ERROR;
    uint32_t n[3] = {};
    bool down = false;
    if (!read_losses(n, down)) return g.lost = true, GLenum{GL_UNKNOWN_CONTEXT_RESET};
    constexpr GLenum kPart[] = {GL_GUILTY_CONTEXT_RESET, GL_INNOCENT_CONTEXT_RESET, GL_UNKNOWN_CONTEXT_RESET};
    GLenum s = GL_NO_ERROR;
    for (uint32_t i = 3; i--;)
        if (n[i] != g.losses[i]) s = kPart[i], g.losses[i] = n[i];
    if (down && s == GL_NO_ERROR) s = GL_UNKNOWN_CONTEXT_RESET; // the reset does not end
    if (s != GL_NO_ERROR) g.lost = true;
    return s;
}

void glReadnPixels(GLint x, GLint y, GLsizei width, GLsizei height, GLenum format, GLenum type, GLsizei size, GLvoid* data) {
    if (const Limit l(size); l.ok) glReadPixels(x, y, width, height, format, type, data);
}
void glGetnUniformfv(GLuint program, GLint location, GLsizei size, GLfloat* params) {
    if (const Limit l(size); l.ok) glGetUniformfv(program, location, params);
}
void glGetnUniformiv(GLuint program, GLint location, GLsizei size, GLint* params) {
    if (const Limit l(size); l.ok) glGetUniformiv(program, location, params);
}
void glGetnUniformuiv(GLuint program, GLint location, GLsizei size, GLuint* params) {
    if (const Limit l(size); l.ok) glGetUniformuiv(program, location, params);
}
void glGetnTexImage(GLenum target, GLint level, GLenum format, GLenum type, GLsizei size, GLvoid* pixels) {
    if (const Limit l(size); l.ok) glGetTexImage(target, level, format, type, pixels);
}
void glGetnCompressedTexImage(GLenum target, GLint level, GLsizei size, GLvoid* pixels) {
    if (const Limit l(size); l.ok) glGetCompressedTexImage(target, level, pixels);
}
void glGetnPolygonStipple(GLsizei size, GLubyte* pattern) {
    if (const Limit l(size); l.ok) glGetPolygonStipple(pattern);
}
void glGetnMapfv(GLenum target, GLenum query, GLsizei size, GLfloat* v) {
    if (const Limit l(size); l.ok) glGetMapfv(target, query, v);
}
void glGetnMapdv(GLenum target, GLenum query, GLsizei size, GLdouble* v) {
    if (const Limit l(size); l.ok) glGetMapdv(target, query, v);
}
void glGetnMapiv(GLenum target, GLenum query, GLsizei size, GLint* v) {
    if (const Limit l(size); l.ok) glGetMapiv(target, query, v);
}
void glGetnPixelMapfv(GLenum map, GLsizei size, GLfloat* values) {
    if (const Limit l(size); l.ok) glGetPixelMapfv(map, values);
}
void glGetnPixelMapuiv(GLenum map, GLsizei size, GLuint* values) {
    if (const Limit l(size); l.ok) glGetPixelMapuiv(map, values);
}
void glGetnPixelMapusv(GLenum map, GLsizei size, GLushort* values) {
    if (const Limit l(size); l.ok) glGetPixelMapusv(map, values);
}
