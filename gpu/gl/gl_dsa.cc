// Calls that name their object instead of a binding (GL_ARB_direct_state_access)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Most bind the object for the time of the call they correspond to.

#include "gl/gl_int.h"

using namespace glint;

namespace {

constexpr GLenum kBuf = GL_COPY_WRITE_BUFFER;

// Executed at once, also while a display list is compiled
struct NamedCall {
    const uint32_t rec = ctx().rec_list_id;
    NamedCall() { ctx().rec_list_id = 0u; }
    ~NamedCall() { ctx().rec_list_id = rec; }
    NamedCall(const NamedCall&) = delete;
};

// n new names that are objects already: gen() makes the names, init() the object of one
template <class Gen, class Init> void create(GLsizei n, GLuint* ids, const Gen& gen, const Init& init) {
    if (begin_reject()) return;
    const NamedCall call;
    const ErrScope err;
    gen(n, ids);
    for (GLsizei i = 0; err.ok() && ids && i < n; ++i) init(ids[i]);
}

struct NamedBuffer : NamedCall {
    uint32_t& bind;
    const uint32_t old;
    const bool ok;
    NamedBuffer(GLuint name, uint32_t& at = ctx().bound_copy_write) : bind(at), old(at), ok(glIsBuffer(name)) {
        if (ok) bind = name;
        else if (!ctx().in_begin) set_err(GL_INVALID_OPERATION);
    }
    ~NamedBuffer() { bind = old; }
};

struct NamedTexture : NamedCall {
    const GlTexture* t;
    uint32_t* bind = nullptr;
    uint32_t old = 0;
    GLenum target = 0;
    explicit NamedTexture(GLuint name) : t(begin_reject() ? nullptr : user_tex(name)) {
        if (!t) {
            if (!ctx().in_begin) set_err(GL_INVALID_OPERATION);
            return;
        }
        target = t->target;
        bind = &ctx().tex_units[ctx().active_tex_unit].bound[tex_tgt(target)];
        swap(old = *bind, name);
    }
    ~NamedTexture() { if (bind) swap(*bind, old); }
    explicit operator bool() const { return t != nullptr; }
    // Whether the call takes this target
    template <class... T> bool is(T... e) const {
        if (!t) return false;
        if (((target == static_cast<GLenum>(e)) || ...)) return true;
        set_err(GL_INVALID_OPERATION);
        return false;
    }
    // For setting parameters: multisample textures have no sampler state
    bool sampling(GLenum pname) const {
        float v[4];
        if (t && tgt_ms(tex_tgt(target)) && sampling_get(GlSampling{}, pname, v)) return set_err(GL_INVALID_OPERATION), false;
        return t != nullptr;
    }
    GLenum image() const { return target == GL_TEXTURE_CUBE_MAP ? GL_TEXTURE_CUBE_MAP_POSITIVE_X : target; }

private:
    void swap(uint32_t from, uint32_t to) {
        if (from == to) return;
        glsl_imm_flush(), flush_tris(); // earlier draws use what is bound
        *bind = to;
        state_changed(kSgTex | kSgFf);
        ctx().state_dirty = true;
    }
};

struct NamedFbo : NamedCall {
    const uint32_t draw = ctx().bound_fbo, read = ctx().read_fbo;
    bool ok;
    NamedFbo(GLuint name, GLenum target) : ok(!begin_reject() && (!name || glIsFramebuffer(name))) {
        if (ok) glBindFramebuffer(target, name);
        else if (!ctx().in_begin) set_err(GL_INVALID_OPERATION);
    }
    ~NamedFbo() {
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, draw);
        glBindFramebuffer(GL_READ_FRAMEBUFFER, read);
    }
};

struct NamedRbo {
    const uint32_t old = ctx().bound_rbo;
    const bool ok;
    explicit NamedRbo(GLuint name) : ok(glIsRenderbuffer(name)) {
        if (ok) ctx().bound_rbo = name;
        else if (!ctx().in_begin) set_err(GL_INVALID_OPERATION);
    }
    ~NamedRbo() { ctx().bound_rbo = old; }
};

// Arrays of a named array object, 0 is the compatibility profile's default one
GlVertexAttrib* vao(GLuint name, uint32_t** ibo = nullptr) {
    if (begin_reject()) return nullptr;
    GlVertexAttrib* a = name || !ctx().core ? vao_attribs(name, ibo) : nullptr;
    if (!a) set_err(GL_INVALID_OPERATION);
    return a;
}

// Calls fn(face, image index) for the faces [z, z + d) of a cube map
template <class F> void faces(GLint z, GLsizei d, const F& fn) {
    if (z < 0 || d < 0 || int64_t{z} + d > int64_t{kCubeFaces}) return set_err(GL_INVALID_VALUE);
    const ErrScope err;
    for (GLsizei i = 0; i < d && err.ok(); ++i) fn(GL_TEXTURE_CUBE_MAP_POSITIVE_X + static_cast<GLenum>(z + i), static_cast<uint32_t>(i));
}

GlXfbObject* feedback(GLuint xfb) { return begin_reject() || !xfb_ok() ? nullptr : xfb_object(xfb); }

void feedback_buffer(GLuint xfb, GLuint index, GLuint buffer, GLintptr offset, GLsizeiptr size, bool range) {
    GlXfbObject* o = feedback(xfb);
    if (!o) return;
    if (o->active) return set_err(GL_INVALID_OPERATION);
    if (index >= abi::kPipeMaxStreamBuffers || (buffer && !glIsBuffer(buffer)) ||
        (range && buffer && (offset < 0 || (offset & 3) || size <= 0 || (size & 3))))
        return set_err(GL_INVALID_VALUE);
    if (!buffer) offset = size = 0;
    o->bind[index] = {buffer, static_cast<size_t>(offset), static_cast<size_t>(size)};
    sweep_buffers();
}

void query_buffer(GLuint buffer, GLintptr offset, void (*get)(GLuint, GLenum, void*), GLuint id, GLenum pname) {
    if (begin_reject()) return;
    const NamedBuffer b(buffer, ctx().bound_query_buf);
    if (!b.ok) return;
    if (offset < 0) return set_err(GL_INVALID_VALUE);
    get(id, pname, reinterpret_cast<void*>(offset));
}

} // namespace

// Parameters of every framebuffer, also the window's (GL 4.5 table 23.73)
bool glint::fb_state_get(GLuint framebuffer, GLenum pname, GLint* param) {
    switch (pname) {
    case GL_DOUBLEBUFFER: case GL_STEREO: case GL_SAMPLES: case GL_SAMPLE_BUFFERS:
    case GL_IMPLEMENTATION_COLOR_READ_FORMAT: case GL_IMPLEMENTATION_COLOR_READ_TYPE: break;
    default: return false;
    }
    const NamedFbo f(framebuffer, GL_FRAMEBUFFER);
    if (f.ok && param) glGetIntegerv(pname, param);
    return true;
}

extern "C" {

// Transform feedback objects
void glCreateTransformFeedbacks(GLsizei n, GLuint* ids) {
    create(n, ids, glGenTransformFeedbacks, [](GLuint id) { ctx().xfb_objects[id - 1u].created = true; });
}
void glTransformFeedbackBufferBase(GLuint xfb, GLuint index, GLuint buffer) { feedback_buffer(xfb, index, buffer, 0, 0, false); }
void glTransformFeedbackBufferRange(GLuint xfb, GLuint index, GLuint buffer, GLintptr offset, GLsizeiptr size) {
    feedback_buffer(xfb, index, buffer, offset, size, true);
}
void glGetTransformFeedbackiv(GLuint xfb, GLenum pname, GLint* param) {
    const GlXfbObject* o = feedback(xfb);
    if (!o) return;
    if (pname != GL_TRANSFORM_FEEDBACK_PAUSED && pname != GL_TRANSFORM_FEEDBACK_ACTIVE) return set_err(GL_INVALID_ENUM);
    *param = pname == GL_TRANSFORM_FEEDBACK_PAUSED ? o->paused : o->active;
}
void glGetTransformFeedbacki_v(GLuint xfb, GLenum pname, GLuint index, GLint* param) {
    const GlXfbObject* o = feedback(xfb);
    if (!o) return;
    if (pname != GL_TRANSFORM_FEEDBACK_BUFFER_BINDING) return set_err(GL_INVALID_ENUM);
    if (index >= abi::kPipeMaxStreamBuffers) return set_err(GL_INVALID_VALUE);
    *param = static_cast<GLint>(o->bind[index].buf);
}
void glGetTransformFeedbacki64_v(GLuint xfb, GLenum pname, GLuint index, GLint64* param) {
    const GlXfbObject* o = feedback(xfb);
    if (!o) return;
    if (pname != GL_TRANSFORM_FEEDBACK_BUFFER_START && pname != GL_TRANSFORM_FEEDBACK_BUFFER_SIZE) return set_err(GL_INVALID_ENUM);
    if (index >= abi::kPipeMaxStreamBuffers) return set_err(GL_INVALID_VALUE);
    const GlXfbBinding& b = o->bind[index];
    *param = static_cast<GLint64>(pname == GL_TRANSFORM_FEEDBACK_BUFFER_START ? b.off : b.size);
}

// Buffer objects
void glCreateBuffers(GLsizei n, GLuint* buffers) {
    create(n, buffers, glGenBuffers, [](GLuint id) {
        const uint32_t old = ctx().bound_copy_write;
        glBindBuffer(kBuf, id);
        ctx().bound_copy_write = old;
    });
}
void glNamedBufferStorage(GLuint buffer, GLsizeiptr size, const GLvoid* data, GLbitfield flags) {
    const NamedBuffer b(buffer);
    if (b.ok) glBufferStorage(kBuf, size, data, flags);
}
void glNamedBufferData(GLuint buffer, GLsizeiptr size, const GLvoid* data, GLenum usage) {
    const NamedBuffer b(buffer);
    if (b.ok) glBufferData(kBuf, size, data, usage);
}
void glNamedBufferSubData(GLuint buffer, GLintptr offset, GLsizeiptr size, const GLvoid* data) {
    const NamedBuffer b(buffer);
    if (b.ok) glBufferSubData(kBuf, offset, size, data);
}
void glCopyNamedBufferSubData(GLuint readBuffer, GLuint writeBuffer, GLintptr readOffset, GLintptr writeOffset, GLsizeiptr size) {
    const NamedBuffer r(readBuffer, ctx().bound_copy_read), w(writeBuffer);
    if (r.ok && w.ok) glCopyBufferSubData(GL_COPY_READ_BUFFER, kBuf, readOffset, writeOffset, size);
}
void glClearNamedBufferData(GLuint buffer, GLenum internalformat, GLenum format, GLenum type, const GLvoid* data) {
    const NamedBuffer b(buffer);
    if (b.ok) glClearBufferData(kBuf, internalformat, format, type, data);
}
void glClearNamedBufferSubData(GLuint buffer, GLenum internalformat, GLintptr offset, GLsizeiptr size, GLenum format, GLenum type,
                               const GLvoid* data) {
    const NamedBuffer b(buffer);
    if (b.ok) glClearBufferSubData(kBuf, internalformat, offset, size, format, type, data);
}
GLvoid* glMapNamedBuffer(GLuint buffer, GLenum access) {
    const NamedBuffer b(buffer);
    return b.ok ? glMapBuffer(kBuf, access) : nullptr;
}
GLvoid* glMapNamedBufferRange(GLuint buffer, GLintptr offset, GLsizeiptr length, GLbitfield access) {
    const NamedBuffer b(buffer);
    return b.ok ? glMapBufferRange(kBuf, offset, length, access) : nullptr;
}
GLboolean glUnmapNamedBuffer(GLuint buffer) {
    const NamedBuffer b(buffer);
    return b.ok ? glUnmapBuffer(kBuf) : GLboolean{GL_FALSE};
}
void glFlushMappedNamedBufferRange(GLuint buffer, GLintptr offset, GLsizeiptr length) {
    const NamedBuffer b(buffer);
    if (b.ok) glFlushMappedBufferRange(kBuf, offset, length);
}
void glGetNamedBufferParameteriv(GLuint buffer, GLenum pname, GLint* params) {
    const NamedBuffer b(buffer);
    if (b.ok) glGetBufferParameteriv(kBuf, pname, params);
}
void glGetNamedBufferParameteri64v(GLuint buffer, GLenum pname, GLint64* params) {
    const NamedBuffer b(buffer);
    if (b.ok) glGetBufferParameteri64v(kBuf, pname, params);
}
void glGetNamedBufferPointerv(GLuint buffer, GLenum pname, GLvoid** params) {
    const NamedBuffer b(buffer);
    if (b.ok) glGetBufferPointerv(kBuf, pname, params);
}
void glGetNamedBufferSubData(GLuint buffer, GLintptr offset, GLsizeiptr size, GLvoid* data) {
    const NamedBuffer b(buffer);
    if (b.ok) glGetBufferSubData(kBuf, offset, size, data);
}

// Framebuffer objects, 0 is the default framebuffer
void glCreateFramebuffers(GLsizei n, GLuint* framebuffers) {
    const uint32_t old = ctx().read_fbo;
    create(n, framebuffers, glGenFramebuffers, [](GLuint id) { glBindFramebuffer(GL_READ_FRAMEBUFFER, id); });
    if (ctx().read_fbo != old) glBindFramebuffer(GL_READ_FRAMEBUFFER, old);
}
void glNamedFramebufferRenderbuffer(GLuint framebuffer, GLenum attachment, GLenum renderbuffertarget, GLuint renderbuffer) {
    const NamedFbo f(framebuffer, GL_READ_FRAMEBUFFER);
    if (f.ok) glFramebufferRenderbuffer(GL_READ_FRAMEBUFFER, attachment, renderbuffertarget, renderbuffer);
}
// The parameters of framebuffers without attachments (GL_ARB_framebuffer_no_attachments) are the only ones
void glNamedFramebufferParameteri(GLuint framebuffer, GLenum pname, GLint param) {
    const NamedFbo f(framebuffer, GL_READ_FRAMEBUFFER);
    if (!f.ok) return;
    if (!no_attach_ok()) return set_err(framebuffer ? GL_INVALID_ENUM : GL_INVALID_OPERATION);
    glFramebufferParameteri(GL_READ_FRAMEBUFFER, pname, param);
}
void glNamedFramebufferTexture(GLuint framebuffer, GLenum attachment, GLuint texture, GLint level) {
    const NamedFbo f(framebuffer, GL_READ_FRAMEBUFFER);
    if (f.ok) glFramebufferTexture(GL_READ_FRAMEBUFFER, attachment, texture, level);
}
void glNamedFramebufferTextureLayer(GLuint framebuffer, GLenum attachment, GLuint texture, GLint level, GLint layer) {
    const NamedFbo f(framebuffer, GL_READ_FRAMEBUFFER);
    if (f.ok) glFramebufferTextureLayer(GL_READ_FRAMEBUFFER, attachment, texture, level, layer);
}
void glNamedFramebufferDrawBuffer(GLuint framebuffer, GLenum buf) {
    const NamedFbo f(framebuffer, GL_DRAW_FRAMEBUFFER);
    if (f.ok) glDrawBuffer(buf);
}
void glNamedFramebufferDrawBuffers(GLuint framebuffer, GLsizei n, const GLenum* bufs) {
    const NamedFbo f(framebuffer, GL_DRAW_FRAMEBUFFER);
    if (f.ok) glDrawBuffers(n, bufs);
}
void glNamedFramebufferReadBuffer(GLuint framebuffer, GLenum src) {
    const NamedFbo f(framebuffer, GL_READ_FRAMEBUFFER);
    if (f.ok) glReadBuffer(src);
}
void glInvalidateNamedFramebufferData(GLuint framebuffer, GLsizei numAttachments, const GLenum* attachments) {
    const NamedFbo f(framebuffer, GL_READ_FRAMEBUFFER);
    if (f.ok) glInvalidateFramebuffer(GL_READ_FRAMEBUFFER, numAttachments, attachments);
}
void glInvalidateNamedFramebufferSubData(GLuint framebuffer, GLsizei numAttachments, const GLenum* attachments, GLint x, GLint y,
                                         GLsizei width, GLsizei height) {
    const NamedFbo f(framebuffer, GL_READ_FRAMEBUFFER);
    if (f.ok) glInvalidateSubFramebuffer(GL_READ_FRAMEBUFFER, numAttachments, attachments, x, y, width, height);
}
void glClearNamedFramebufferiv(GLuint framebuffer, GLenum buffer, GLint drawbuffer, const GLint* value) {
    const NamedFbo f(framebuffer, GL_DRAW_FRAMEBUFFER);
    if (f.ok) glClearBufferiv(buffer, drawbuffer, value);
}
void glClearNamedFramebufferuiv(GLuint framebuffer, GLenum buffer, GLint drawbuffer, const GLuint* value) {
    const NamedFbo f(framebuffer, GL_DRAW_FRAMEBUFFER);
    if (f.ok) glClearBufferuiv(buffer, drawbuffer, value);
}
void glClearNamedFramebufferfv(GLuint framebuffer, GLenum buffer, GLint drawbuffer, const GLfloat* value) {
    const NamedFbo f(framebuffer, GL_DRAW_FRAMEBUFFER);
    if (f.ok) glClearBufferfv(buffer, drawbuffer, value);
}
void glClearNamedFramebufferfi(GLuint framebuffer, GLenum buffer, GLint drawbuffer, GLfloat depth, GLint stencil) {
    const NamedFbo f(framebuffer, GL_DRAW_FRAMEBUFFER);
    if (f.ok) glClearBufferfi(buffer, drawbuffer, depth, stencil);
}
void glBlitNamedFramebuffer(GLuint readFramebuffer, GLuint drawFramebuffer, GLint srcX0, GLint srcY0, GLint srcX1, GLint srcY1,
                            GLint dstX0, GLint dstY0, GLint dstX1, GLint dstY1, GLbitfield mask, GLenum filter) {
    const NamedFbo r(readFramebuffer, GL_READ_FRAMEBUFFER), d(drawFramebuffer, GL_DRAW_FRAMEBUFFER);
    if (r.ok && d.ok) glBlitFramebuffer(srcX0, srcY0, srcX1, srcY1, dstX0, dstY0, dstX1, dstY1, mask, filter);
}
GLenum glCheckNamedFramebufferStatus(GLuint framebuffer, GLenum target) {
    if (target != GL_FRAMEBUFFER && target != GL_DRAW_FRAMEBUFFER && target != GL_READ_FRAMEBUFFER) return set_err(GL_INVALID_ENUM), 0u;
    const NamedFbo f(framebuffer, target == GL_READ_FRAMEBUFFER ? GL_READ_FRAMEBUFFER : GL_DRAW_FRAMEBUFFER);
    return f.ok ? glCheckFramebufferStatus(target) : 0u;
}
void glGetNamedFramebufferParameteriv(GLuint framebuffer, GLenum pname, GLint* param) {
    if (fb_state_get(framebuffer, pname, param)) return;
    if (!no_attach_ok()) return set_err(GL_INVALID_ENUM);
    const NamedFbo f(framebuffer, GL_READ_FRAMEBUFFER);
    if (f.ok) glGetFramebufferParameteriv(GL_READ_FRAMEBUFFER, pname, param);
}
void glGetNamedFramebufferAttachmentParameteriv(GLuint framebuffer, GLenum attachment, GLenum pname, GLint* params) {
    const NamedFbo f(framebuffer, GL_READ_FRAMEBUFFER);
    if (f.ok) glGetFramebufferAttachmentParameteriv(GL_READ_FRAMEBUFFER, attachment, pname, params);
}

// Renderbuffer objects
void glCreateRenderbuffers(GLsizei n, GLuint* renderbuffers) {
    const uint32_t old = ctx().bound_rbo;
    create(n, renderbuffers, glGenRenderbuffers, [](GLuint id) { glBindRenderbuffer(GL_RENDERBUFFER, id); });
    ctx().bound_rbo = old;
}
void glNamedRenderbufferStorage(GLuint renderbuffer, GLenum internalformat, GLsizei width, GLsizei height) {
    const NamedRbo r(renderbuffer);
    if (r.ok) glRenderbufferStorage(GL_RENDERBUFFER, internalformat, width, height);
}
void glNamedRenderbufferStorageMultisample(GLuint renderbuffer, GLsizei samples, GLenum internalformat, GLsizei width, GLsizei height) {
    const NamedRbo r(renderbuffer);
    if (r.ok) glRenderbufferStorageMultisample(GL_RENDERBUFFER, samples, internalformat, width, height);
}
void glGetNamedRenderbufferParameteriv(GLuint renderbuffer, GLenum pname, GLint* params) {
    const NamedRbo r(renderbuffer);
    if (r.ok) glGetRenderbufferParameteriv(GL_RENDERBUFFER, pname, params);
}

// Texture objects
void glCreateTextures(GLenum target, GLsizei n, GLuint* textures) {
    if (!tgt_ok(tex_tgt(target))) return set_err(GL_INVALID_ENUM);
    create(n, textures, glGenTextures, [=](GLuint id) {
        GlTexture* t = ensure_tex(ctx(), id);
        if (!t) return set_err(GL_OUT_OF_MEMORY);
        tex_set_target(*t, target);
    });
}
void glTextureBuffer(GLuint texture, GLenum internalformat, GLuint buffer) {
    const NamedTexture t(texture);
    if (t.is(GL_TEXTURE_BUFFER)) glTexBuffer(t.target, internalformat, buffer);
}
void glTextureBufferRange(GLuint texture, GLenum internalformat, GLuint buffer, GLintptr offset, GLsizeiptr size) {
    const NamedTexture t(texture);
    if (t.is(GL_TEXTURE_BUFFER)) glTexBufferRange(t.target, internalformat, buffer, offset, size);
}
void glTextureStorage1D(GLuint texture, GLsizei levels, GLenum internalformat, GLsizei width) {
    const NamedTexture t(texture);
    if (t.is(GL_TEXTURE_1D)) glTexStorage1D(t.target, levels, internalformat, width);
}
void glTextureStorage2D(GLuint texture, GLsizei levels, GLenum internalformat, GLsizei width, GLsizei height) {
    const NamedTexture t(texture);
    if (t.is(GL_TEXTURE_2D, GL_TEXTURE_1D_ARRAY, GL_TEXTURE_RECTANGLE, GL_TEXTURE_CUBE_MAP)) glTexStorage2D(t.target, levels, internalformat, width, height);
}
void glTextureStorage3D(GLuint texture, GLsizei levels, GLenum internalformat, GLsizei width, GLsizei height, GLsizei depth) {
    const NamedTexture t(texture);
    if (t.is(GL_TEXTURE_3D, GL_TEXTURE_2D_ARRAY, GL_TEXTURE_CUBE_MAP_ARRAY)) glTexStorage3D(t.target, levels, internalformat, width, height, depth);
}
void glTextureStorage2DMultisample(GLuint texture, GLsizei samples, GLenum internalformat, GLsizei width, GLsizei height,
                                   GLboolean fixedsamplelocations) {
    const NamedTexture t(texture);
    if (t.is(GL_TEXTURE_2D_MULTISAMPLE)) glTexStorage2DMultisample(t.target, samples, internalformat, width, height, fixedsamplelocations);
}
void glTextureStorage3DMultisample(GLuint texture, GLsizei samples, GLenum internalformat, GLsizei width, GLsizei height, GLsizei depth,
                                   GLboolean fixedsamplelocations) {
    const NamedTexture t(texture);
    if (t.is(GL_TEXTURE_2D_MULTISAMPLE_ARRAY))
        glTexStorage3DMultisample(t.target, samples, internalformat, width, height, depth, fixedsamplelocations);
}
void glTextureSubImage1D(GLuint texture, GLint level, GLint xoffset, GLsizei width, GLenum format, GLenum type, const GLvoid* pixels) {
    const NamedTexture t(texture);
    if (t.is(GL_TEXTURE_1D)) glTexSubImage1D(t.target, level, xoffset, width, format, type, pixels);
}
void glTextureSubImage2D(GLuint texture, GLint level, GLint xoffset, GLint yoffset, GLsizei width, GLsizei height, GLenum format,
                         GLenum type, const GLvoid* pixels) {
    const NamedTexture t(texture);
    if (t.is(GL_TEXTURE_2D, GL_TEXTURE_1D_ARRAY, GL_TEXTURE_RECTANGLE))
        glTexSubImage2D(t.target, level, xoffset, yoffset, width, height, format, type, pixels);
}
void glTextureSubImage3D(GLuint texture, GLint level, GLint xoffset, GLint yoffset, GLint zoffset, GLsizei width, GLsizei height,
                         GLsizei depth, GLenum format, GLenum type, const GLvoid* pixels) {
    const NamedTexture t(texture);
    if (!t.is(GL_TEXTURE_3D, GL_TEXTURE_2D_ARRAY, GL_TEXTURE_CUBE_MAP_ARRAY, GL_TEXTURE_CUBE_MAP)) return;
    if (t.target != GL_TEXTURE_CUBE_MAP)
        return glTexSubImage3D(t.target, level, xoffset, yoffset, zoffset, width, height, depth, format, type, pixels);
    // The images of the faces follow each other, GL_UNPACK_IMAGE_HEIGHT rows apart
    GlContext& g = ctx();
    const uint32_t skip = g.unpack_skip_rows, rows = g.unpack_img_height ? g.unpack_img_height : static_cast<uint32_t>(height > 0 ? height : 0);
    faces(zoffset, depth, [&](GLenum face, uint32_t i) {
        g.unpack_skip_rows = skip + rows * (g.unpack_skip_imgs + i);
        glTexSubImage2D(face, level, xoffset, yoffset, width, height, format, type, pixels);
    });
    g.unpack_skip_rows = skip;
}
void glCompressedTextureSubImage1D(GLuint texture, GLint level, GLint xoffset, GLsizei width, GLenum format, GLsizei imageSize,
                                   const GLvoid* data) {
    const NamedTexture t(texture);
    if (t.is(GL_TEXTURE_1D)) glCompressedTexSubImage1D(t.target, level, xoffset, width, format, imageSize, data);
}
void glCompressedTextureSubImage2D(GLuint texture, GLint level, GLint xoffset, GLint yoffset, GLsizei width, GLsizei height,
                                   GLenum format, GLsizei imageSize, const GLvoid* data) {
    const NamedTexture t(texture);
    if (t.is(GL_TEXTURE_2D)) glCompressedTexSubImage2D(t.target, level, xoffset, yoffset, width, height, format, imageSize, data);
}
void glCompressedTextureSubImage3D(GLuint texture, GLint level, GLint xoffset, GLint yoffset, GLint zoffset, GLsizei width,
                                   GLsizei height, GLsizei depth, GLenum format, GLsizei imageSize, const GLvoid* data) {
    const NamedTexture t(texture);
    if (!t.is(GL_TEXTURE_3D, GL_TEXTURE_2D_ARRAY, GL_TEXTURE_CUBE_MAP_ARRAY, GL_TEXTURE_CUBE_MAP)) return;
    if (t.target != GL_TEXTURE_CUBE_MAP)
        return glCompressedTexSubImage3D(t.target, level, xoffset, yoffset, zoffset, width, height, depth, format, imageSize, data);
    if (depth > 0 && imageSize % depth) return set_err(GL_INVALID_VALUE);
    const GLsizei one = depth > 0 ? imageSize / depth : 0;
    faces(zoffset, depth, [&](GLenum face, uint32_t i) {
        const uintptr_t p = reinterpret_cast<uintptr_t>(data);
        const bool null = !p && !ctx().bound_unpack_buf;
        glCompressedTexSubImage2D(face, level, xoffset, yoffset, width, height, format, one,
                                  null ? nullptr : reinterpret_cast<const void*>(p + size_t{i} * static_cast<uint32_t>(one)));
    });
}
void glCopyTextureSubImage1D(GLuint texture, GLint level, GLint xoffset, GLint x, GLint y, GLsizei width) {
    const NamedTexture t(texture);
    if (t.is(GL_TEXTURE_1D)) glCopyTexSubImage1D(t.target, level, xoffset, x, y, width);
}
void glCopyTextureSubImage2D(GLuint texture, GLint level, GLint xoffset, GLint yoffset, GLint x, GLint y, GLsizei width, GLsizei height) {
    const NamedTexture t(texture);
    if (t.is(GL_TEXTURE_2D, GL_TEXTURE_1D_ARRAY, GL_TEXTURE_RECTANGLE)) glCopyTexSubImage2D(t.target, level, xoffset, yoffset, x, y, width, height);
}
void glCopyTextureSubImage3D(GLuint texture, GLint level, GLint xoffset, GLint yoffset, GLint zoffset, GLint x, GLint y, GLsizei width,
                             GLsizei height) {
    const NamedTexture t(texture);
    if (!t.is(GL_TEXTURE_3D, GL_TEXTURE_2D_ARRAY, GL_TEXTURE_CUBE_MAP_ARRAY, GL_TEXTURE_CUBE_MAP)) return;
    if (t.target != GL_TEXTURE_CUBE_MAP) return glCopyTexSubImage3D(t.target, level, xoffset, yoffset, zoffset, x, y, width, height);
    faces(zoffset, 1, [&](GLenum face, uint32_t) { glCopyTexSubImage2D(face, level, xoffset, yoffset, x, y, width, height); });
}
void glTextureParameterf(GLuint texture, GLenum pname, GLfloat param) {
    const NamedTexture t(texture);
    if (t.sampling(pname)) glTexParameterf(t.target, pname, param);
}
void glTextureParameterfv(GLuint texture, GLenum pname, const GLfloat* param) {
    const NamedTexture t(texture);
    if (t.sampling(pname)) glTexParameterfv(t.target, pname, param);
}
void glTextureParameteri(GLuint texture, GLenum pname, GLint param) {
    const NamedTexture t(texture);
    if (t.sampling(pname)) glTexParameteri(t.target, pname, param);
}
void glTextureParameterIiv(GLuint texture, GLenum pname, const GLint* params) {
    const NamedTexture t(texture);
    if (t.sampling(pname)) glTexParameterIiv(t.target, pname, params);
}
void glTextureParameterIuiv(GLuint texture, GLenum pname, const GLuint* params) {
    const NamedTexture t(texture);
    if (t.sampling(pname)) glTexParameterIuiv(t.target, pname, params);
}
void glTextureParameteriv(GLuint texture, GLenum pname, const GLint* param) {
    const NamedTexture t(texture);
    if (t.sampling(pname)) glTexParameteriv(t.target, pname, param);
}
void glGenerateTextureMipmap(GLuint texture) {
    const NamedTexture t(texture);
    if (t.is(GL_TEXTURE_1D, GL_TEXTURE_2D, GL_TEXTURE_3D, GL_TEXTURE_1D_ARRAY, GL_TEXTURE_2D_ARRAY, GL_TEXTURE_CUBE_MAP,
             GL_TEXTURE_CUBE_MAP_ARRAY))
        glGenerateMipmap(t.target);
}
void glBindTextureUnit(GLuint unit, GLuint texture) {
    if (begin_reject()) return;
    if (unit >= image_units()) return set_err(GL_INVALID_VALUE);
    bind_unit_texture(unit, texture);
}
void glGetTextureImage(GLuint texture, GLint level, GLenum format, GLenum type, GLsizei bufSize, GLvoid* pixels) {
    const GlTexture* t = user_tex(texture);
    TexBox b{};
    if (t && level >= 0) level_box(*t, static_cast<uint32_t>(level), b);
    const bool rows = t && t->target == GL_TEXTURE_1D_ARRAY; // its layers
    glGetTextureSubImage(texture, level, 0, 0, 0, static_cast<GLsizei>(b.w), static_cast<GLsizei>(rows ? b.d : b.h),
                         static_cast<GLsizei>(rows ? 1u : b.d), format, type, bufSize, pixels);
}
void glGetCompressedTextureImage(GLuint texture, GLint level, GLsizei bufSize, GLvoid* pixels) {
    const GlTexture* t = user_tex(texture);
    TexBox b{};
    if (t && level >= 0) level_box(*t, static_cast<uint32_t>(level), b);
    glGetCompressedTextureSubImage(texture, level, 0, 0, 0, static_cast<GLsizei>(b.w), static_cast<GLsizei>(b.h), static_cast<GLsizei>(b.d),
                                   bufSize, pixels);
}
void glGetTextureLevelParameterfv(GLuint texture, GLint level, GLenum pname, GLfloat* params) {
    const NamedTexture t(texture);
    if (t) glGetTexLevelParameterfv(t.image(), level, pname, params);
}
void glGetTextureLevelParameteriv(GLuint texture, GLint level, GLenum pname, GLint* params) {
    const NamedTexture t(texture);
    if (t) glGetTexLevelParameteriv(t.image(), level, pname, params);
}
void glGetTextureParameterfv(GLuint texture, GLenum pname, GLfloat* params) {
    const NamedTexture t(texture);
    if (!t) return;
    if (pname == GL_TEXTURE_TARGET) *params = static_cast<GLfloat>(t.target);
    else glGetTexParameterfv(t.target, pname, params);
}
void glGetTextureParameterIiv(GLuint texture, GLenum pname, GLint* params) {
    const NamedTexture t(texture);
    if (!t) return;
    if (pname == GL_TEXTURE_TARGET) *params = static_cast<GLint>(t.target);
    else glGetTexParameterIiv(t.target, pname, params);
}
void glGetTextureParameterIuiv(GLuint texture, GLenum pname, GLuint* params) {
    const NamedTexture t(texture);
    if (!t) return;
    if (pname == GL_TEXTURE_TARGET) *params = t.target;
    else glGetTexParameterIuiv(t.target, pname, params);
}
void glGetTextureParameteriv(GLuint texture, GLenum pname, GLint* params) {
    const NamedTexture t(texture);
    if (!t) return;
    if (pname == GL_TEXTURE_TARGET) *params = static_cast<GLint>(t.target);
    else glGetTexParameteriv(t.target, pname, params);
}

// Vertex array objects
void glCreateVertexArrays(GLsizei n, GLuint* arrays) { vao_create(n, arrays); }
void glDisableVertexArrayAttrib(GLuint vaobj, GLuint index) {
    GlVertexAttrib* a = vao(vaobj);
    if (a && index >= gpu::pipe::kMaxAttribs) return set_err(GL_INVALID_VALUE);
    if (a) a[index].enabled = false;
}
void glEnableVertexArrayAttrib(GLuint vaobj, GLuint index) {
    GlVertexAttrib* a = vao(vaobj);
    if (a && index >= gpu::pipe::kMaxAttribs) return set_err(GL_INVALID_VALUE);
    if (a) a[index].enabled = true;
}
void glVertexArrayElementBuffer(GLuint vaobj, GLuint buffer) {
    uint32_t* ibo = nullptr;
    if (!vao(vaobj, &ibo)) return;
    if (buffer && !glIsBuffer(buffer)) return set_err(GL_INVALID_OPERATION);
    *ibo = buffer;
    sweep_buffers();
}
void glVertexArrayVertexBuffer(GLuint vaobj, GLuint bindingindex, GLuint buffer, GLintptr offset, GLsizei stride) {
    if (GlVertexAttrib* a = vao(vaobj)) vertex_buffer(a, bindingindex, buffer, offset, stride);
}
void glVertexArrayVertexBuffers(GLuint vaobj, GLuint first, GLsizei count, const GLuint* buffers, const GLintptr* offsets,
                                const GLsizei* strides) {
    if (GlVertexAttrib* a = vao(vaobj)) vertex_buffers(a, first, count, buffers, offsets, strides);
}
void glVertexArrayAttribBinding(GLuint vaobj, GLuint attribindex, GLuint bindingindex) {
    if (GlVertexAttrib* a = vao(vaobj)) attrib_binding(a, attribindex, bindingindex);
}
void glVertexArrayAttribFormat(GLuint vaobj, GLuint attribindex, GLint size, GLenum type, GLboolean normalized, GLuint relativeoffset) {
    if (GlVertexAttrib* a = vao(vaobj)) attrib_format(a, attribindex, size, type, normalized != GL_FALSE, false, relativeoffset);
}
void glVertexArrayAttribIFormat(GLuint vaobj, GLuint attribindex, GLint size, GLenum type, GLuint relativeoffset) {
    if (GlVertexAttrib* a = vao(vaobj)) attrib_format(a, attribindex, size, type, false, true, relativeoffset);
}
void glVertexArrayAttribLFormat(GLuint, GLuint attribindex, GLint size, GLenum type, GLuint relativeoffset) {
    glVertexAttribLFormat(attribindex, size, type, relativeoffset);
}
void glVertexArrayBindingDivisor(GLuint vaobj, GLuint bindingindex, GLuint divisor) {
    if (GlVertexAttrib* a = vao(vaobj)) vertex_divisor(a, bindingindex, divisor);
}
void glGetVertexArrayiv(GLuint vaobj, GLenum pname, GLint* param) {
    uint32_t* ibo = nullptr;
    if (!vao(vaobj, &ibo)) return;
    if (pname != GL_ELEMENT_ARRAY_BUFFER_BINDING) return set_err(GL_INVALID_ENUM);
    *param = static_cast<GLint>(*ibo);
}
void glGetVertexArrayIndexediv(GLuint vaobj, GLuint index, GLenum pname, GLint* param) {
    const GlVertexAttrib* a = vao(vaobj);
    if (!a) return;
    if (index >= gpu::pipe::kMaxAttribs) return set_err(GL_INVALID_VALUE);
    if (pname == GL_VERTEX_ATTRIB_BINDING || pname == GL_VERTEX_ATTRIB_ARRAY_BUFFER_BINDING || !attrib_get(a, index, pname, *param))
        set_err(GL_INVALID_ENUM);
}
void glGetVertexArrayIndexed64iv(GLuint vaobj, GLuint index, GLenum pname, GLint64* param) {
    const GlVertexAttrib* a = vao(vaobj);
    if (!a) return;
    if (pname != GL_VERTEX_BINDING_OFFSET) return set_err(GL_INVALID_ENUM);
    if (index >= gpu::pipe::kMaxAttribs) return set_err(GL_INVALID_VALUE);
    vertex_binding_get(a[index].bind, pname, *param);
}

// Sampler, program pipeline and query objects
void glCreateSamplers(GLsizei n, GLuint* samplers) { glGenSamplers(n, samplers); }
void glCreateProgramPipelines(GLsizei n, GLuint* pipelines) {
    create(n, pipelines, glGenProgramPipelines, [](GLuint id) { ctx().pipelines[id - 1u].created = true; });
}
void glCreateQueries(GLenum target, GLsizei n, GLuint* ids) {
    if (!query_slot(target) && !(target == GL_TIMESTAMP && query_timer_bits())) return set_err(GL_INVALID_ENUM);
    create(n, ids, glGenQueries, [=](GLuint id) { ctx().queries[id - 1u].created = true, ctx().queries[id - 1u].target = target; });
}
void glGetQueryBufferObjecti64v(GLuint id, GLuint buffer, GLenum pname, GLintptr offset) {
    query_buffer(buffer, offset, [](GLuint q, GLenum n, void* p) { glGetQueryObjecti64v(q, n, static_cast<GLint64*>(p)); }, id, pname);
}
void glGetQueryBufferObjectiv(GLuint id, GLuint buffer, GLenum pname, GLintptr offset) {
    query_buffer(buffer, offset, [](GLuint q, GLenum n, void* p) { glGetQueryObjectiv(q, n, static_cast<GLint*>(p)); }, id, pname);
}
void glGetQueryBufferObjectui64v(GLuint id, GLuint buffer, GLenum pname, GLintptr offset) {
    query_buffer(buffer, offset, [](GLuint q, GLenum n, void* p) { glGetQueryObjectui64v(q, n, static_cast<GLuint64*>(p)); }, id, pname);
}
void glGetQueryBufferObjectuiv(GLuint id, GLuint buffer, GLenum pname, GLintptr offset) {
    query_buffer(buffer, offset, [](GLuint q, GLenum n, void* p) { glGetQueryObjectuiv(q, n, static_cast<GLuint*>(p)); }, id, pname);
}

} // extern "C"
