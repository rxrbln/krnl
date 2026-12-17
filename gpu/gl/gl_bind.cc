// Vertex buffer binding points (GL_ARB_vertex_attrib_binding) and binds of several objects (GL_ARB_multi_bind)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gl/gl_int.h"

namespace glint {

namespace {
constexpr GLuint kMaxAttribs = gpu::pipe::kMaxAttribs;
constexpr GLsizei kInitialStride = 16;
} // namespace

// Entries [first, first + count) of the limit binding points
bool bind_range(GLuint first, GLsizei count, GLuint limit) {
    if (begin_reject()) return false;
    if (count < 0) return set_err(GL_INVALID_VALUE), false;
    if (first > limit || static_cast<GLuint>(count) > limit - first) return set_err(GL_INVALID_OPERATION), false;
    return true;
}

void attribs_init(GlVertexAttrib* a) {
    for (uint32_t i = 0; i < kMaxAttribs; ++i) {
        a[i] = GlVertexAttrib{};
        a[i].size = 4, a[i].type = GL_FLOAT, a[i].binding = i, a[i].bind.stride = kInitialStride;
    }
}

void attrib_pointer(GLuint index, GLint size, GLenum type, bool norm, bool integer, GLsizei stride, const void* ptr) {
    GlVertexAttrib& a = ctx().attribs[index];
    a.size = size, a.type = type, a.normalized = norm, a.integer = integer;
    a.stride = stride, a.ptr = ptr, a.rel = 0u, a.binding = index;
    a.bind.buf = ctx().bound_vbo, a.bind.off = reinterpret_cast<uintptr_t>(ptr);
    a.bind.stride = stride ? static_cast<uint32_t>(stride) : attrib_bytes(size, type);
}

void attrib_format(GlVertexAttrib* a, GLuint index, GLint size, GLenum type, bool norm, bool integer, GLuint rel) {
    if (index >= kMaxAttribs || rel >= kMaxVertexStride) return set_err(GL_INVALID_VALUE);
    const uint32_t types = integer ? kArrAll & ~kArrFloats : kArrAll | kArrPacked | kArrPackedFloat | arr_type(GL_FIXED);
    if (!array_args(types, 1, 4, !integer, size, type, 0, nullptr)) return;
    if (size == GL_BGRA && !norm) return set_err(GL_INVALID_OPERATION);
    a[index].size = size, a[index].type = type, a[index].normalized = norm, a[index].integer = integer, a[index].rel = rel;
}

void attrib_binding(GlVertexAttrib* a, GLuint index, GLuint binding) {
    if (index >= kMaxAttribs || binding >= kMaxAttribs) return set_err(GL_INVALID_VALUE);
    a[index].binding = binding;
}

void vertex_divisor(GlVertexAttrib* a, GLuint binding, GLuint divisor) {
    if (binding >= kMaxAttribs) return set_err(GL_INVALID_VALUE);
    a[binding].bind.divisor = divisor;
}

void vertex_buffer(GlVertexAttrib* a, GLuint binding, GLuint buffer, GLintptr offset, GLsizei stride) {
    GlContext& g = ctx();
    if (binding >= kMaxAttribs || offset < 0 || stride < 0) return set_err(GL_INVALID_VALUE);
    GlVertexBinding& b = a[binding].bind;
    if (buffer && buffer != b.buf) {
        // The first bind of a name makes the object; the target's own binding stays
        const uint32_t keep = g.bound_copy_write;
        const ErrScope err;
        glBindBuffer(GL_COPY_WRITE_BUFFER, buffer);
        g.bound_copy_write = keep;
        if (!err.ok()) return;
    }
    b.buf = buffer, b.off = static_cast<uintptr_t>(offset), b.stride = static_cast<uint32_t>(stride);
    sweep_buffers();
}

void vertex_buffers(GlVertexAttrib* a, GLuint first, GLsizei count, const GLuint* buffers, const GLintptr* offsets, const GLsizei* strides) {
    if (!bind_range(first, count, kMaxAttribs)) return;
    for (GLuint i = 0; i < static_cast<GLuint>(count); ++i) {
        const GLuint id = buffers ? buffers[i] : 0u;
        if (!buffers) vertex_buffer(a, first + i, 0, 0, kInitialStride);
        else if (id && !glIsBuffer(id)) set_err(GL_INVALID_OPERATION);
        else vertex_buffer(a, first + i, id, offsets[i], strides[i]);
    }
}

bool vertex_indexed(GLenum target, GLuint index, GLint64& v) {
    if (target != GL_VERTEX_BINDING_DIVISOR && target != GL_VERTEX_BINDING_OFFSET && target != GL_VERTEX_BINDING_STRIDE &&
        target != GL_VERTEX_BINDING_BUFFER)
        return false;
    if (!has_glsl(ctx())) return false;
    if (index >= kMaxAttribs) return set_err(GL_INVALID_VALUE), true;
    vertex_binding_get(ctx().attribs[index].bind, target, v);
    return true;
}

bool vertex_binding_get(const GlVertexBinding& b, GLenum pname, GLint64& v) {
    switch (pname) {
    case GL_VERTEX_BINDING_DIVISOR: v = b.divisor; return true;
    case GL_VERTEX_BINDING_OFFSET: v = static_cast<GLint64>(b.off); return true;
    case GL_VERTEX_BINDING_STRIDE: v = b.stride; return true;
    case GL_VERTEX_BINDING_BUFFER: v = b.buf; return true;
    default: return false;
    }
}

bool attrib_get(const GlVertexAttrib* arr, GLuint index, GLenum pname, GLint& v) {
    const GlVertexAttrib& a = arr[index];
    const GlVertexBinding& b = arr[a.binding].bind;
    switch (pname) {
    case GL_VERTEX_ATTRIB_BINDING: v = static_cast<GLint>(a.binding); return true;
    case GL_VERTEX_ATTRIB_RELATIVE_OFFSET: v = static_cast<GLint>(a.rel); return true;
    case GL_VERTEX_ATTRIB_ARRAY_ENABLED: v = a.enabled; return true;
    case GL_VERTEX_ATTRIB_ARRAY_SIZE: v = a.size; return true;
    case GL_VERTEX_ATTRIB_ARRAY_STRIDE: v = a.stride; return true;
    case GL_VERTEX_ATTRIB_ARRAY_TYPE: v = static_cast<GLint>(a.type); return true;
    case GL_VERTEX_ATTRIB_ARRAY_NORMALIZED: v = a.normalized; return true;
    case GL_VERTEX_ATTRIB_ARRAY_INTEGER: v = a.integer; return true;
    case GL_VERTEX_ATTRIB_ARRAY_LONG: v = GL_FALSE; return true;
    case GL_VERTEX_ATTRIB_ARRAY_DIVISOR: v = static_cast<GLint>(b.divisor); return true;
    case GL_VERTEX_ATTRIB_ARRAY_BUFFER_BINDING: v = static_cast<GLint>(b.buf); return true;
    default: return false;
    }
}

// Texture to the target it was made with, name 0 resets every target of the unit
void bind_unit_texture(GLuint unit, GLuint texture) {
    GlContext& g = ctx();
    GlTexUnit& u = g.tex_units[unit];
    const GlTexture* t = texture ? user_tex(texture) : nullptr;
    if (texture && !t) return set_err(GL_INVALID_OPERATION);
    flush_tris();
    state_changed(kSgTex | kSgFf);
    for (uint32_t k = 0; !t && k < kTgtCount; ++k) u.bound[k] = kDefTex + k;
    if (t) u.bound[tex_tgt(t->target)] = texture;
    g.state_dirty = true;
}

namespace {
void bind_buffers(GLenum target, GLuint first, GLsizei count, const GLuint* buffers, const GLintptr* offsets, const GLsizeiptr* sizes) {
    if (begin_reject()) return;
    GlContext& g = ctx();
    BufSlots s;
    const bool ubo = buf_slots(target, s);
    if (!ubo && (target != GL_TRANSFORM_FEEDBACK_BUFFER || !xfb_ok())) return set_err(GL_INVALID_ENUM);
    if (!ubo && g.xfb.active) return set_err(GL_INVALID_OPERATION);
    if (!bind_range(first, count, ubo ? s.n : abi::kPipeMaxStreamBuffers)) return;
    const GLintptr align = ubo ? static_cast<GLintptr>(s.align) : 4;
    for (GLuint i = 0; i < static_cast<GLuint>(count); ++i) {
        const GLuint id = buffers ? buffers[i] : 0u;
        size_t off = 0, size = 0;
        if (id && !glIsBuffer(id)) {
            set_err(GL_INVALID_OPERATION);
            continue;
        }
        if (id && offsets) {
            if (offsets[i] < 0 || sizes[i] <= 0 || (offsets[i] & (align - 1)) || (!ubo && (sizes[i] & (align - 1)))) {
                set_err(GL_INVALID_VALUE);
                continue;
            }
            off = static_cast<size_t>(offsets[i]), size = static_cast<size_t>(sizes[i]);
        }
        if (ubo) s.bind[first + i] = {id, off, size};
        else g.xfb.bind[first + i] = {id, off, size};
    }
}
} // namespace

} // namespace glint

using namespace glint;

extern "C" {

// GL_ARB_vertex_attrib_binding
void glBindVertexBuffer(GLuint bindingindex, GLuint buffer, GLintptr offset, GLsizei stride) {
    if (!begin_reject() && !vao_missing()) vertex_buffer(ctx().attribs, bindingindex, buffer, offset, stride);
}
void glVertexAttribFormat(GLuint attribindex, GLint size, GLenum type, GLboolean normalized, GLuint relativeoffset) {
    if (!begin_reject() && !vao_missing()) attrib_format(ctx().attribs, attribindex, size, type, normalized != GL_FALSE, false, relativeoffset);
}
void glVertexAttribIFormat(GLuint attribindex, GLint size, GLenum type, GLuint relativeoffset) {
    if (!begin_reject() && !vao_missing()) attrib_format(ctx().attribs, attribindex, size, type, false, true, relativeoffset);
}
// 64-bit attributes take GL_ARB_vertex_attrib_64bit
void glVertexAttribLFormat(GLuint, GLint, GLenum, GLuint) {
    if (!begin_reject()) set_err(GL_INVALID_OPERATION);
}
void glVertexAttribBinding(GLuint attribindex, GLuint bindingindex) {
    if (!begin_reject() && !vao_missing()) attrib_binding(ctx().attribs, attribindex, bindingindex);
}
void glVertexBindingDivisor(GLuint bindingindex, GLuint divisor) {
    if (!begin_reject() && !vao_missing()) vertex_divisor(ctx().attribs, bindingindex, divisor);
}

// GL_ARB_multi_bind: an error in one entry leaves the others in effect
void glBindBuffersBase(GLenum target, GLuint first, GLsizei count, const GLuint* buffers) {
    bind_buffers(target, first, count, buffers, nullptr, nullptr);
}
void glBindBuffersRange(GLenum target, GLuint first, GLsizei count, const GLuint* buffers, const GLintptr* offsets, const GLsizeiptr* sizes) {
    bind_buffers(target, first, count, buffers, offsets, sizes);
}
void glBindTextures(GLuint first, GLsizei count, const GLuint* textures) {
    if (!bind_range(first, count, image_units())) return;
    for (GLuint i = 0; i < static_cast<GLuint>(count); ++i) bind_unit_texture(first + i, textures ? textures[i] : 0u);
}
void glBindSamplers(GLuint first, GLsizei count, const GLuint* samplers) {
    if (!bind_range(first, count, image_units())) return;
    flush_tris();
    state_changed(kSgTexObj);
    for (GLuint i = 0; i < static_cast<GLuint>(count); ++i) {
        const GLuint s = samplers ? samplers[i] : 0u;
        if (s && !glIsSampler(s)) set_err(GL_INVALID_OPERATION);
        else ctx().tex_units[first + i].sampler = s;
    }
    ctx().state_dirty = true;
}
void glBindVertexBuffers(GLuint first, GLsizei count, const GLuint* buffers, const GLintptr* offsets, const GLsizei* strides) {
    if (!begin_reject() && !vao_missing()) vertex_buffers(ctx().attribs, first, count, buffers, offsets, strides);
}

} // extern "C"
