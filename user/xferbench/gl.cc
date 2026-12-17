// Transfer benchmark: buffers, textures, streamed vertices and reads in OpenGL
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// libGL may keep data until a draw needs it, so uploads end with a draw that uses the object and glFinish().

#include "xferbench.h"

#include "GL/gl.h"
#include "libc/stdlib.h"

namespace xfer {

namespace {

constexpr uint32_t kGrid = 256; // width and height of the image that checks draw to

GLuint g_fbo, g_target, g_positions, g_quad, g_points_prog, g_tex_prog, g_fill_prog;
GLint g_shift, g_seed;
uint8_t* g_px;

void* at(uint64_t offset) { return reinterpret_cast<void*>(static_cast<uintptr_t>(offset)); }

bool ok() {
    const GLenum e = glGetError();
    return !e || why("%s", e == GL_OUT_OF_MEMORY ? "GL_OUT_OF_MEMORY" : e == GL_INVALID_VALUE ? "GL_INVALID_VALUE" : "GL error");
}

GLuint program(const char* vs, const char* fs, const char* captured = nullptr) {
    const GLuint p = glCreateProgram();
    const char* const src[2] = {vs, fs};
    const GLenum kind[2] = {GL_VERTEX_SHADER, GL_FRAGMENT_SHADER};
    for (int i = 0; i < 2 && src[i]; ++i) {
        const GLuint s = glCreateShader(kind[i]);
        glShaderSource(s, 1, &src[i], nullptr), glCompileShader(s), glAttachShader(p, s), glDeleteShader(s);
    }
    glBindAttribLocation(p, 0, "c"), glBindAttribLocation(p, 1, "p");
    if (captured) glTransformFeedbackVaryings(p, 1, &captured, GL_INTERLEAVED_ATTRIBS);
    glLinkProgram(p);
    GLint linked = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &linked);
    if (linked) return p;
    glDeleteProgram(p);
    return 0;
}

// n pixels of the grid from `pixel` on get the four bytes at offset, offset + stride, ... of a buffer
void points(GLuint buffer, uint64_t offset, uint32_t stride, uint32_t pixel, uint32_t n) {
    glUseProgram(g_points_prog), glViewport(0, 0, kGrid, kGrid);
    glBindBuffer(GL_ARRAY_BUFFER, g_positions);
    glEnableVertexAttribArray(1), glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 8, at(uint64_t{pixel} * 8));
    glBindBuffer(GL_ARRAY_BUFFER, buffer);
    glEnableVertexAttribArray(0), glVertexAttribPointer(0, 4, GL_UNSIGNED_BYTE, GL_TRUE, static_cast<GLsizei>(stride), at(offset));
    glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(n));
}

// The bound texture over w x w pixels; shift moves the samples to the centres of texels
void quad(uint32_t w, float shift) {
    glUseProgram(g_tex_prog), glViewport(0, 0, static_cast<GLsizei>(w), static_cast<GLsizei>(w));
    glUniform1f(g_shift, shift);
    glDisableVertexAttribArray(1), glBindBuffer(GL_ARRAY_BUFFER, g_quad);
    glEnableVertexAttribArray(0), glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 8, nullptr);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
}

void read_grid(uint32_t pixels) {
    glReadPixels(0, 0, kGrid, static_cast<GLsizei>((pixels + kGrid - 1) / kGrid), GL_RGBA, GL_UNSIGNED_BYTE, g_px);
}

// Contents of a buffer as the GPU sees them, at least four bytes of each KiB
bool check_buffer(GLuint buffer, uint64_t size, const uint8_t* want) {
    const uint32_t n = size / 4 < kGrid * kGrid ? static_cast<uint32_t>(size / 4) : kGrid * kGrid;
    const uint32_t stride = static_cast<uint32_t>(size / n);
    glClear(GL_COLOR_BUFFER_BIT), points(buffer, 0, stride, 0, n), read_grid(n);
    for (uint32_t i = 0; i < n; ++i)
        if (memcmp(g_px + i * 4, want + uint64_t{i} * stride, 4)) return why("buffer differs at byte %u", i * stride);
    return ok();
}

struct Names {
    GLuint* v;
    uint32_t n;
    explicit Names(uint32_t count) : v(static_cast<GLuint*>(calloc(count, sizeof(GLuint)))), n(v ? count : 0) {}
    ~Names() { free(v); }
    Names(const Names&) = delete;
    Names& operator=(const Names&) = delete;
    GLuint operator[](uint32_t k) const { return n ? v[k % n] : 0; }
};

// A draw without new data: what each upload contains besides the transfer
struct Draw final : Transfer {
    GLuint buffer = 0;
    Draw() {
        batch = 64;
        glGenBuffers(1, &buffer), glBindBuffer(GL_ARRAY_BUFFER, buffer), glBufferData(GL_ARRAY_BUFFER, 4096, source(0), GL_STATIC_DRAW);
    }
    ~Draw() { glDeleteBuffers(1, &buffer); }
    bool prepare(uint32_t) override { return glClear(GL_COLOR_BUFFER_BIT), glFinish(), ok(); }
    bool run(uint32_t k) override { return points(buffer, k % batch * 4, 4, k % batch, 1), glFinish(), true; }
    bool check(uint32_t) override { return read_grid(batch), !memcmp(g_px, source(0), batch * 4) || why("draw without a result"); }
};

// New contents for a whole buffer: in new memory, or in a buffer that a draw not yet finished reads
struct Upload final : Transfer {
    const uint64_t size;
    const bool in_use;
    Names b;
    Upload(uint64_t bytes, bool used) : size(bytes), in_use(used), b(batch_of(bytes)) {
        batch = b.n ? b.n : 1;
        glGenBuffers(static_cast<GLsizei>(b.n), b.v);
        for (uint32_t j = 0; in_use && j < b.n; ++j)
            glBindBuffer(GL_ARRAY_BUFFER, b[j]), glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(size), old(j), GL_DYNAMIC_DRAW);
    }
    ~Upload() { glDeleteBuffers(static_cast<GLsizei>(b.n), b.v); }
    // what buffer k % batch had before transfer k
    const uint8_t* old(uint32_t k) const { return k < batch ? source(kSeeds - 1 - k) : source(k - batch); }
    bool prepare(uint32_t) override { return glClear(GL_COLOR_BUFFER_BIT), glFinish(), ok(); }
    bool run(uint32_t k) override {
        const GLuint id = b[k];
        const uint32_t px = k % batch * 3;
        if (in_use) points(id, 0, 4, px + 2, 1);
        glBindBuffer(GL_ARRAY_BUFFER, id);
        if (in_use) glBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(size), source(k));
        else glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(size), source(k), GL_STATIC_DRAW);
        points(id, 0, 4, px, 1), points(id, size - 4, 4, px + 1, 1), glFinish();
        return ok();
    }
    bool check(uint32_t k) override {
        read_grid(batch * 3);
        for (uint32_t j = 0; j < batch; ++j) {
            const uint8_t* p = g_px + j * 12;
            if (memcmp(p, source(k + j), 4) || memcmp(p + 4, source(k + j) + size - 4, 4)) return why("draw without the new data");
            if (in_use && memcmp(p + 8, old(k + j), 4)) return why("draw before the change sees the new data");
        }
        for (uint32_t j = 0; j < batch; ++j)
            if (!check_buffer(b[k + j], size, source(k + j))) return false;
        return true;
    }
};

// Vertices for a small draw, 4 KiB, go into one buffer before each of 16 draws
struct Stream final : Transfer {
    static constexpr uint32_t kPiece = 4096, kDraws = 16, kPoints = 4;
    const uint64_t size;
    GLuint buffer = 0;
    explicit Stream(uint64_t bytes) : size(bytes) {
        batch = batch_of(bytes, 64);
        glGenBuffers(1, &buffer), glBindBuffer(GL_ARRAY_BUFFER, buffer);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(size), source(0), GL_STREAM_DRAW);
    }
    ~Stream() { glDeleteBuffers(1, &buffer); }
    bool prepare(uint32_t) override { return glClear(GL_COLOR_BUFFER_BIT), glFinish(), ok(); }
    bool run(uint32_t k) override {
        for (uint32_t i = 0; i < kDraws; ++i) {
            const uint64_t off = (uint64_t{k} * kDraws + i) * kPiece % size;
            glBindBuffer(GL_ARRAY_BUFFER, buffer);
            glBufferSubData(GL_ARRAY_BUFFER, static_cast<GLintptr>(off), kPiece, source(k * kDraws + i));
            points(buffer, off, kPiece / kPoints, (k % batch * kDraws + i) * kPoints, kPoints);
        }
        return glFinish(), ok();
    }
    bool check(uint32_t k) override {
        read_grid(batch * kDraws * kPoints);
        for (uint32_t i = 0; i < batch * kDraws * kPoints; ++i)
            if (memcmp(g_px + i * 4, source(k * kDraws + i / kPoints) + i % kPoints * (kPiece / kPoints), 4))
                return why("draw %u has other data", i / kPoints);
        return true;
    }
};

void nearest() {
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
}

uint32_t width_of(uint64_t size) {
    uint32_t w = 1;
    while (uint64_t{w} * w * 4 < size) w *= 2;
    return w;
}

// Images are square: every second size when they double
bool square(uint64_t size) { return uint64_t{width_of(size)} * width_of(size) * 4 == size; }

// Whole images: RGBA bytes, or RGB ones that have no equal format in most drivers
struct Image final : Transfer {
    const uint32_t w;
    const bool rgb, sub;
    Names t;
    Image(uint64_t size, bool three, bool update) : w(width_of(size)), rgb(three), sub(update), t(batch_of(size)) {
        batch = t.n ? t.n : 1;
        glGenTextures(static_cast<GLsizei>(t.n), t.v);
        for (uint32_t j = 0; j < t.n; ++j) {
            glBindTexture(GL_TEXTURE_2D, t[j]);
            nearest();
            if (sub) define(source(kSeeds - 1 - j));
        }
    }
    ~Image() { glDeleteTextures(static_cast<GLsizei>(t.n), t.v); }
    uint64_t bytes() const { return uint64_t{w} * w * (rgb ? 3 : 4); }
    void define(const uint8_t* data) const {
        const GLsizei n = static_cast<GLsizei>(w);
        glTexImage2D(GL_TEXTURE_2D, 0, rgb ? GL_RGB8 : GL_RGBA8, n, n, 0, rgb ? GL_RGB : GL_RGBA, GL_UNSIGNED_BYTE, data);
    }
    bool prepare(uint32_t) override {
        GLint most = 0;
        glGetIntegerv(GL_MAX_TEXTURE_SIZE, &most);
        if (static_cast<uint32_t>(most) < w) return why("textures have at most %d texels in a row", most);
        return glFinish(), ok();
    }
    bool run(uint32_t k) override {
        glBindTexture(GL_TEXTURE_2D, t[k]);
        const GLsizei n = static_cast<GLsizei>(w);
        if (sub) glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, n, n, rgb ? GL_RGB : GL_RGBA, GL_UNSIGNED_BYTE, source(k));
        else define(source(k));
        quad(1, 0), glFinish();
        return ok();
    }
    bool check(uint32_t k) override {
        const uint32_t g = w < kGrid ? w : kGrid, step = w / g, n = rgb ? 3 : 4;
        for (uint32_t j = 0; j < batch; ++j) {
            glBindTexture(GL_TEXTURE_2D, t[k + j]), glClear(GL_COLOR_BUFFER_BIT);
            quad(g, step > 1 ? 0.5f / static_cast<float>(w) : 0.0f);
            glReadPixels(0, 0, static_cast<GLsizei>(g), static_cast<GLsizei>(g), GL_RGBA, GL_UNSIGNED_BYTE, g_px);
            for (uint32_t i = 0; i < g * g; ++i) {
                const uint32_t x = i % g * step + step / 2, y = i / g * step + step / 2;
                if (memcmp(g_px + i * 4, source(k + j) + (uint64_t{y} * w + x) * n, n)) return why("texel %u,%u differs", x, y);
            }
        }
        return ok();
    }
};

// Memory of the program that reads go to
struct Into {
    uint8_t* p;
    const uint64_t size;
    const uint32_t n;
    Into(uint64_t bytes, uint32_t count) : p(static_cast<uint8_t*>(malloc(bytes * count))), size(bytes), n(count) {}
    ~Into() { free(p); }
    Into(const Into&) = delete;
    Into& operator=(const Into&) = delete;
    uint8_t* at(uint32_t k) const { return p + k % n * size; }
    void clear() const { memset(p, 0xa5, size * n); }
};

// Images that the GPU has drawn
struct ReadPixels final : Transfer {
    const uint32_t w;
    Names t, f;
    Into to;
    explicit ReadPixels(uint64_t size) : w(width_of(size)), t(batch_of(size)), f(t.n), to(size, batch_of(size)) {
        batch = to.n;
        GLint most = 0;
        glGetIntegerv(GL_MAX_TEXTURE_SIZE, &most);
        if (static_cast<uint32_t>(most) < w) return;
        const GLsizei n = static_cast<GLsizei>(w);
        GLuint from = 0;
        glGenTextures(1, &from), glGenTextures(static_cast<GLsizei>(t.n), t.v), glGenFramebuffers(static_cast<GLsizei>(f.n), f.v);
        for (uint32_t j = 0; j < batch; ++j) {
            const GLuint both[] = {t[j], from};
            for (const GLuint id : both) {
                glBindTexture(GL_TEXTURE_2D, id);
                nearest();
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, n, n, 0, GL_RGBA, GL_UNSIGNED_BYTE, id == from ? source(j) : nullptr);
            }
            glBindFramebuffer(GL_FRAMEBUFFER, f[j]);
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, t[j], 0);
            quad(w, 0);
        }
        glDeleteTextures(1, &from), glFinish();
    }
    ~ReadPixels() {
        glBindFramebuffer(GL_FRAMEBUFFER, g_fbo);
        glDeleteFramebuffers(static_cast<GLsizei>(f.n), f.v), glDeleteTextures(static_cast<GLsizei>(t.n), t.v);
    }
    bool prepare(uint32_t) override {
        if (!to.p) return why("out of memory");
        if (!f[0]) return why("textures are not that large");
        return to.clear(), ok();
    }
    bool run(uint32_t k) override {
        glBindFramebuffer(GL_FRAMEBUFFER, f[k]);
        glReadPixels(0, 0, static_cast<GLsizei>(w), static_cast<GLsizei>(w), GL_RGBA, GL_UNSIGNED_BYTE, to.at(k));
        return ok();
    }
    bool check(uint32_t k) override {
        for (uint32_t j = 0; j < batch; ++j)
            if (memcmp(to.at(k + j), source((k + j) % batch), to.size)) return why("pixels differ");
        return true;
    }
};

// Buffers that the GPU has written
struct ReadBuffer final : Transfer {
    Names b;
    Into to;
    explicit ReadBuffer(uint64_t size) : b(batch_of(size)), to(size, batch_of(size)) {
        batch = to.n;
        glGenBuffers(static_cast<GLsizei>(b.n), b.v);
        for (uint32_t j = 0; g_fill_prog && j < b.n; ++j)
            glBindBuffer(GL_ARRAY_BUFFER, b[j]), glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(size), nullptr, GL_STREAM_READ);
    }
    ~ReadBuffer() { glDeleteBuffers(static_cast<GLsizei>(b.n), b.v); }
    bool prepare(uint32_t k) override {
        if (!g_fill_prog) return why("no transform feedback of integers");
        if (!to.p) return why("out of memory");
        to.clear(), glUseProgram(g_fill_prog), glEnable(GL_RASTERIZER_DISCARD);
        glDisableVertexAttribArray(0), glDisableVertexAttribArray(1);
        for (uint32_t j = 0; j < batch; ++j) {
            glUniform1ui(g_seed, seed(k + j) / 4), glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, b[k + j]);
            glBeginTransformFeedback(GL_POINTS), glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(to.size / 16)), glEndTransformFeedback();
        }
        glDisable(GL_RASTERIZER_DISCARD), glFinish();
        return ok();
    }
    bool run(uint32_t k) override {
        glBindBuffer(GL_ARRAY_BUFFER, b[k]);
        glGetBufferSubData(GL_ARRAY_BUFFER, 0, static_cast<GLsizeiptr>(to.size), to.at(k));
        return ok();
    }
    bool check(uint32_t k) override {
        for (uint32_t j = 0; j < batch; ++j)
            if (memcmp(to.at(k + j), source(k + j), to.size)) return why("contents differ");
        return true;
    }
};

bool init() {
    g_points_prog = program("#version 110\nattribute vec4 c; attribute vec2 p; varying vec4 v;\n"
                            "void main() { v = c; gl_Position = vec4(p, 0.0, 1.0); }",
                            "#version 110\nvarying vec4 v;\nvoid main() { gl_FragColor = v; }");
    g_tex_prog = program("#version 110\nattribute vec2 c; uniform float shift; varying vec2 v;\n"
                         "void main() { v = c * 0.5 + 0.5 + shift; gl_Position = vec4(c, 0.0, 1.0); }",
                         "#version 110\nuniform sampler2D t; varying vec2 v;\nvoid main() { gl_FragColor = texture2D(t, v); }");
    // writes the words of the pattern
    g_fill_prog = program("#version 130\nuniform uint seed; flat out uvec4 d;\nvoid main() { uint i = uint(gl_VertexID) * 4u + seed;\n"
                          "d = uvec4(i, i + 1u, i + 2u, i + 3u) * 2654435761u; gl_Position = vec4(0.0); }", nullptr, "d");
    if (g_fill_prog) g_seed = glGetUniformLocation(g_fill_prog, "seed");
    g_px = static_cast<uint8_t*>(malloc(kGrid * kGrid * 4));
    auto* pos = static_cast<float*>(malloc(kGrid * kGrid * 8));
    if (!g_points_prog || !g_tex_prog || !g_px || !pos) return free(pos), false;
    g_shift = glGetUniformLocation(g_tex_prog, "shift");
    for (uint32_t i = 0; i < kGrid * kGrid; ++i) {
        pos[i * 2] = (static_cast<float>(i % kGrid) + 0.5f) / (kGrid / 2) - 1.0f;
        pos[i * 2 + 1] = (static_cast<float>(i / kGrid) + 0.5f) / (kGrid / 2) - 1.0f;
    }
    const float corners[] = {-1, -1, 1, -1, -1, 1, 1, 1};
    glGenBuffers(1, &g_positions), glBindBuffer(GL_ARRAY_BUFFER, g_positions), glBufferData(GL_ARRAY_BUFFER, kGrid * kGrid * 8, pos, GL_STATIC_DRAW);
    glGenBuffers(1, &g_quad), glBindBuffer(GL_ARRAY_BUFFER, g_quad), glBufferData(GL_ARRAY_BUFFER, sizeof(corners), corners, GL_STATIC_DRAW);
    free(pos);
    glGenTextures(1, &g_target), glBindTexture(GL_TEXTURE_2D, g_target);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, kGrid, kGrid, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glGenFramebuffers(1, &g_fbo), glBindFramebuffer(GL_FRAMEBUFFER, g_fbo);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, g_target, 0);
    glDisable(GL_DEPTH_TEST), glDisable(GL_DITHER), glPixelStorei(GL_UNPACK_ALIGNMENT, 1), glPixelStorei(GL_PACK_ALIGNMENT, 1);
    return glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE && ok();
}

template <class T, class... A> void path(const char* name, uint64_t size, uint64_t bytes, A... a) {
    T t(a...);
    measure(name, size, bytes, t);
    while (glGetError()) {}
}

} // namespace

void run_gl() {
    if (!glCreateContext() || !init()) return why("no GL context with shaders and framebuffer objects"), refused("gl", 0);
    if (!g_opt.only) path<Draw>("gl draw and wait, no data", 0, 0);
    sizes("gl glBufferData", [](uint64_t n) { path<Upload>("gl glBufferData", n, n, n, false); });
    sizes("gl glBufferSubData in use", [](uint64_t n) { path<Upload>("gl glBufferSubData in use", n, n, n, true); });
    sizes("gl 16 x 4 KiB, 16 draws", [](uint64_t n) { path<Stream>("gl 16 x 4 KiB, 16 draws", n, Stream::kDraws * Stream::kPiece, n); });
    sizes("gl glTexImage2D RGBA", [](uint64_t n) { if (square(n)) path<Image>("gl glTexImage2D RGBA", n, n, n, false, false); });
    sizes("gl glTexSubImage2D RGBA", [](uint64_t n) { if (square(n)) path<Image>("gl glTexSubImage2D RGBA", n, n, n, false, true); });
    sizes("gl glTexImage2D RGB", [](uint64_t n) { if (square(n)) path<Image>("gl glTexImage2D RGB", n, n / 4 * 3, n, true, false); });
    sizes("gl glTexSubImage2D RGB", [](uint64_t n) { if (square(n)) path<Image>("gl glTexSubImage2D RGB", n, n / 4 * 3, n, true, true); });
    sizes("gl glReadPixels", [](uint64_t n) { if (square(n)) path<ReadPixels>("gl glReadPixels", n, n, n); });
    sizes("gl glGetBufferSubData", [](uint64_t n) { path<ReadBuffer>("gl glGetBufferSubData", n, n, n); });
    glFinish(), free(g_px);
}

} // namespace xfer
