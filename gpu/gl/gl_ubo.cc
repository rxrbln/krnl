// Uniform buffer objects (GL 3.1 section 2.11.4, GL_ARB_uniform_buffer_object): binding points and block reflection
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"
#include "core/shader/glsl.h"

namespace glint {

namespace sl = gpu::shader::glsl;
using gpu::Vec;

bool ubo_ok() { return has_glsl(ctx()); }

// Bytes of the bound range inside the buffer's current size
size_t ubo_range(const GlUboBinding& b) {
    const GlBuffer* o = find_buf(ctx(), b.buf);
    if (!o || !o->ptr || o->size <= b.off) return 0u;
    const size_t n = o->size - b.off;
    return b.size && b.size < n ? b.size : n;
}

void ubo_buffer_deleted(uint32_t id) {
    GlUbo& u = ctx().ubo;
    if (u.bound == id) u.bound = 0u;
    for (GlUboBinding& b : u.bind)
        if (b.buf == id) b = {};
}

bool ubo_is_bound(uint32_t id) {
    const GlContext& g = ctx();
    for (const GlUboBinding& b : g.ubo.bind)
        if (b.buf == id) return true;
    for (const GlUboBinding& b : g.storage.ssbo)
        if (b.buf == id) return true;
    for (const GlUboBinding& b : g.storage.counter)
        if (b.buf == id) return true;
    return false;
}

bool ubo_indexed(GLenum target, GLuint index, GLint64& v) {
    if (target != GL_UNIFORM_BUFFER_BINDING && target != GL_UNIFORM_BUFFER_START && target != GL_UNIFORM_BUFFER_SIZE) return false;
    if (!ubo_ok()) return false;
    if (index >= kMaxUboBindings) return set_err(GL_INVALID_VALUE), true;
    const GlUboBinding& b = ctx().ubo.bind[index];
    v = static_cast<GLint64>(target == GL_UNIFORM_BUFFER_BINDING ? b.buf : target == GL_UNIFORM_BUFFER_START ? b.off : b.size);
    return true;
}

bool ubo_get_integer(GLenum pname, const sl::Options& o, GLint& v) {
    const uint32_t comps = sl::stage_uniform_components(o);
    switch (pname) {
    case GL_UNIFORM_BUFFER_BINDING: v = static_cast<GLint>(ctx().ubo.bound); return true;
    case GL_MAX_VERTEX_UNIFORM_BLOCKS:
    case GL_MAX_FRAGMENT_UNIFORM_BLOCKS: v = static_cast<GLint>(o.max_stage_blocks); return true;
    case GL_MAX_GEOMETRY_UNIFORM_BLOCKS: v = static_cast<GLint>(gs_ok() ? o.max_stage_blocks : 0u); return true;
    case GL_MAX_COMBINED_UNIFORM_BLOCKS: v = static_cast<GLint>(sl::combined_blocks(o)); return true;
    case GL_MAX_UNIFORM_BUFFER_BINDINGS: v = static_cast<GLint>(kMaxUboBindings); return true;
    case GL_MAX_UNIFORM_BLOCK_SIZE: v = static_cast<GLint>(o.max_block_size); return true;
    case GL_MAX_COMBINED_VERTEX_UNIFORM_COMPONENTS:
    case GL_MAX_COMBINED_GEOMETRY_UNIFORM_COMPONENTS:
    case GL_MAX_COMBINED_FRAGMENT_UNIFORM_COMPONENTS:
        v = static_cast<GLint>(comps + o.max_stage_blocks * (o.max_block_size / 4u));
        return true;
    case GL_UNIFORM_BUFFER_OFFSET_ALIGNMENT: v = static_cast<GLint>(kUboAlign); return true;
    default: return false;
    }
}

void ubo_bind(GLenum target, GLuint index, GLuint buffer, GLintptr offset, GLsizeiptr size) {
    BufSlots s;
    if (!buf_slots(target, s)) return set_err(GL_INVALID_ENUM);
    if (index >= s.n) return set_err(GL_INVALID_VALUE);
    if (buffer) {
        const ErrScope err;
        glBindBuffer(target, buffer);
        if (!err.ok()) return;
        s.bind[index] = {buffer, static_cast<size_t>(offset), static_cast<size_t>(size)};
    } else {
        s.bind[index] = {}, *buf_binding(ctx(), target) = 0u;
    }
}

namespace {

// Name of an active uniform as the application sees it
uint32_t uniform_name(const sl::Program& p, const sl::Uniform& u, const char*& nm) {
    nm = p.str(u.name);
    uint32_t n = 0;
    while (nm[n]) ++n;
    return n;
}

void put_name(const char* nm, uint32_t n, const char* suffix, GLsizei bufsize, GLsizei* length, GLchar* out) {
    GLsizei k = 0;
    if (out && bufsize > 0) {
        for (; k < bufsize - 1 && static_cast<uint32_t>(k) < n; ++k) out[k] = nm[k];
        for (; k < bufsize - 1 && *suffix; ++k) out[k] = *suffix++;
        out[k] = 0;
    }
    if (length) *length = k;
}

uint32_t block_uniforms(const sl::Program& p, uint32_t block, GLint* out) {
    uint32_t n = 0;
    for (uint32_t i = 0; i < p.uniforms.size(); ++i)
        if (p.uniforms[i].block == block) {
            if (out) out[n] = static_cast<GLint>(i);
            ++n;
        }
    return n;
}

// Elements of a block array share the members listed for the first one
uint32_t block_head(const sl::Program& p, uint32_t block) {
    while (block && !block_uniforms(p, block, nullptr)) --block;
    return block;
}

const sl::Program* linked(GLuint prog, Vec<uint32_t>** bind = nullptr) {
    if (!ubo_ok()) return set_err(GL_INVALID_OPERATION), nullptr;
    return glsl_program(prog, bind);
}

} // namespace

uint32_t ubo_block_members(const sl::Program& p, uint32_t block, GLint* out) { return block_uniforms(p, block_head(p, block), out); }

// GL_ACTIVE_UNIFORM_BLOCKS and the longest block name of glGetProgramiv
bool ubo_program_iv(const sl::Program& p, GLenum pname, GLint* v) {
    if (pname == GL_ACTIVE_UNIFORM_BLOCKS) return *v = static_cast<GLint>(p.blocks.size()), true;
    if (pname != GL_ACTIVE_UNIFORM_BLOCK_MAX_NAME_LENGTH) return false;
    uint32_t max = 0;
    for (const sl::UniformBlock& b : p.blocks) {
        uint32_t n = 1;
        for (const char* s = p.str(b.name); *s; ++s) ++n;
        max = n > max ? n : max;
    }
    return *v = static_cast<GLint>(max), true;
}

} // namespace glint

using namespace glint;

extern "C" {

void glGetUniformIndices(GLuint program, GLsizei count, const GLchar* const* names, GLuint* indices) {
    if (begin_reject()) return;
    const sl::Program* p = linked(program);
    if (!p) return;
    if (count < 0) return set_err(GL_INVALID_VALUE);
    for (GLsizei i = 0; names && indices && i < count; ++i) {
        indices[i] = GL_INVALID_INDEX;
        if (!names[i]) continue;
        size_t n = 0;
        while (names[i][n]) ++n;
        uint32_t u, e;
        indices[i] = sl::find_uniform(*p, names[i], n, u, e) && !e && u < p->active_uniforms ? u : GL_INVALID_INDEX;
    }
}

void glGetActiveUniformsiv(GLuint program, GLsizei count, const GLuint* indices, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    const sl::Program* p = linked(program);
    if (!p) return;
    if (count < 0) return set_err(GL_INVALID_VALUE);
    if (!indices || !params) return;
    for (GLsizei i = 0; i < count; ++i)
        if (indices[i] >= p->active_uniforms) return set_err(GL_INVALID_VALUE);
    for (GLsizei i = 0; i < count; ++i) {
        const sl::Uniform& u = p->uniforms[indices[i]];
        const bool blk = u.block != sl::kNoSlot, mem = blk || u.counter != sl::kNoSlot;
        const char* nm;
        GLint v = 0;
        switch (pname) {
        case GL_UNIFORM_TYPE: v = static_cast<GLint>(u.type); break;
        case GL_UNIFORM_SIZE: v = static_cast<GLint>(u.array); break;
        case GL_UNIFORM_NAME_LENGTH: v = static_cast<GLint>(uniform_name(*p, u, nm) + (u.is_array ? 4u : 1u)); break;
        case GL_UNIFORM_BLOCK_INDEX: v = blk ? static_cast<GLint>(u.block) : -1; break;
        case GL_UNIFORM_OFFSET: v = mem ? static_cast<GLint>(u.block_offset) : -1; break;
        case GL_UNIFORM_ARRAY_STRIDE: v = mem ? static_cast<GLint>(u.array_stride) : -1; break;
        case GL_UNIFORM_MATRIX_STRIDE: v = mem ? static_cast<GLint>(u.matrix_stride) : -1; break;
        case GL_UNIFORM_IS_ROW_MAJOR: v = u.row_major; break;
        case GL_UNIFORM_ATOMIC_COUNTER_BUFFER_INDEX:
            if (!counters_ok()) return set_err(GL_INVALID_ENUM);
            v = u.counter != sl::kNoSlot ? static_cast<GLint>(u.counter) : -1;
            break;
        default: return set_err(GL_INVALID_ENUM);
        }
        params[i] = v;
    }
}

void glGetActiveUniformName(GLuint program, GLuint index, GLsizei bufsize, GLsizei* length, GLchar* name) {
    if (begin_reject()) return;
    const sl::Program* p = linked(program);
    if (!p) return;
    if (bufsize < 0 || index >= p->active_uniforms) return set_err(GL_INVALID_VALUE);
    const sl::Uniform& u = p->uniforms[index];
    const char* nm;
    const uint32_t n = uniform_name(*p, u, nm);
    put_name(nm, n, u.is_array ? "[0]" : "", bufsize, length, name);
}

GLuint glGetUniformBlockIndex(GLuint program, const GLchar* name) {
    if (begin_reject()) return GL_INVALID_INDEX;
    const sl::Program* p = linked(program);
    for (uint32_t i = 0; p && name && i < p->blocks.size(); ++i) {
        const char* s = p->str(p->blocks[i].name);
        size_t k = 0;
        while (s[k] && s[k] == name[k]) ++k;
        if (s[k] == name[k]) return i;
    }
    return GL_INVALID_INDEX;
}

void glGetActiveUniformBlockiv(GLuint program, GLuint index, GLenum pname, GLint* params) {
    if (begin_reject()) return;
    Vec<uint32_t>* bind = nullptr;
    const sl::Program* p = linked(program, &bind);
    if (!p) return;
    if (index >= p->blocks.size()) return set_err(GL_INVALID_VALUE);
    if (!params) return;
    const sl::UniformBlock& b = p->blocks[index];
    switch (pname) {
    case GL_UNIFORM_BLOCK_BINDING: *params = static_cast<GLint>((*bind)[index]); break;
    case GL_UNIFORM_BLOCK_DATA_SIZE: *params = static_cast<GLint>(b.size); break;
    case GL_UNIFORM_BLOCK_NAME_LENGTH: {
        GLint n = 1;
        for (const char* s = p->str(b.name); *s; ++s) ++n;
        *params = n;
        break;
    }
    case GL_UNIFORM_BLOCK_ACTIVE_UNIFORMS: *params = static_cast<GLint>(block_uniforms(*p, block_head(*p, index), nullptr)); break;
    case GL_UNIFORM_BLOCK_ACTIVE_UNIFORM_INDICES: block_uniforms(*p, block_head(*p, index), params); break;
    case GL_UNIFORM_BLOCK_REFERENCED_BY_VERTEX_SHADER: *params = !p->compute && (b.stages & 1u); break;
    case GL_UNIFORM_BLOCK_REFERENCED_BY_COMPUTE_SHADER:
        if (!compute_ok()) return set_err(GL_INVALID_ENUM);
        *params = p->compute;
        break;
    case GL_UNIFORM_BLOCK_REFERENCED_BY_GEOMETRY_SHADER: *params = b.stages >> 2 & 1u; break;
    case GL_UNIFORM_BLOCK_REFERENCED_BY_TESS_CONTROL_SHADER: case GL_UNIFORM_BLOCK_REFERENCED_BY_TESS_EVALUATION_SHADER:
        if (!tess_ok()) return set_err(GL_INVALID_ENUM);
        *params = b.stages >> (pname == GL_UNIFORM_BLOCK_REFERENCED_BY_TESS_CONTROL_SHADER ? 3 : 4) & 1u;
        break;
    case GL_UNIFORM_BLOCK_REFERENCED_BY_FRAGMENT_SHADER: *params = b.stages >> 1 & 1u; break;
    default: set_err(GL_INVALID_ENUM); break;
    }
}

void glGetActiveUniformBlockName(GLuint program, GLuint index, GLsizei bufsize, GLsizei* length, GLchar* name) {
    if (begin_reject()) return;
    const sl::Program* p = linked(program);
    if (!p) return;
    if (bufsize < 0 || index >= p->blocks.size()) return set_err(GL_INVALID_VALUE);
    const char* nm = p->str(p->blocks[index].name);
    uint32_t n = 0;
    while (nm[n]) ++n;
    put_name(nm, n, "", bufsize, length, name);
}

void glUniformBlockBinding(GLuint program, GLuint index, GLuint binding) {
    if (gl_compile([=] { glUniformBlockBinding(program, index, binding); })) return;
    if (begin_reject()) return;
    Vec<uint32_t>* bind = nullptr;
    const sl::Program* p = linked(program, &bind);
    if (!p) return;
    if (index >= p->blocks.size() || binding >= kMaxUboBindings) return set_err(GL_INVALID_VALUE);
    (*bind)[index] = binding;
}

} // extern "C"
