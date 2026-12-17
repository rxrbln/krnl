// OpenGL micro benchmark: time per draw, readback and upload on the current driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bench.h"
#include "libc/fcntl.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"

using namespace glbench;

namespace {

int g_clock = -1;

void quad(float x, float y, float s) {
    glBegin(GL_QUADS);
    glTexCoord2f(0, 0), glVertex2f(x, y);
    glTexCoord2f(1, 0), glVertex2f(x + s, y);
    glTexCoord2f(1, 1), glVertex2f(x + s, y + s);
    glTexCoord2f(0, 1), glVertex2f(x, y + s);
    glEnd();
}

void area_quad(float w, float h) {
    glBegin(GL_QUADS);
    glTexCoord2f(0, 0), glVertex2f(0, 0);
    glTexCoord2f(1, 0), glVertex2f(w, 0);
    glTexCoord2f(1, 1), glVertex2f(w, h);
    glTexCoord2f(0, 1), glVertex2f(0, h);
    glEnd();
}

// Clock and limits of the GPU as the driver reports them, read while the last work is recent
void gpu_status(const char* when) {
    char buf[1024];
    const int fd = open("/dev/fb0/ctl", O_RDONLY);
    const int n = fd < 0 ? 0 : static_cast<int>(read(fd, buf, sizeof(buf) - 1));
    if (fd >= 0) close(fd);
    for (int i = 0; i + 3 < n; ++i) {
        if (buf[i] != ' ' || buf[i + 1] != 'g' || buf[i + 2] != 't' || buf[i + 3] != '_') continue;
        int e = i + 1;
        for (int spaces = 0; e < n && buf[e] != '\n' && (buf[e] != ' ' || ++spaces < 2); ++e) {}
        buf[e] = 0;
        printf("%-28s %s\n", when, buf + i + 1);
        return;
    }
}

} // namespace

uint32_t glbench::now_us() {
    char buf[96];
    const int n = static_cast<int>(pread(g_clock, buf, sizeof(buf), 0));
    uint32_t us = 0;
    for (int i = 0; i + 3 < n; ++i) {
        if (buf[i] != 'u' || buf[i + 1] != 's' || buf[i + 2] != '=') continue;
        for (int j = i + 3; j < n && buf[j] >= '0' && buf[j] <= '9'; ++j) us = us * 10u + static_cast<uint32_t>(buf[j] - '0');
        break;
    }
    return us;
}

extern "C" int main(int argc, char** argv) {
    if (!glCreateContext()) return printf("[glbench] no GL context\n"), 1;
    g_clock = open("/dev/time", O_RDONLY);
    if (g_clock < 0) return printf("[glbench] no clock\n"), 1;
    printf("[glbench] %s\n", reinterpret_cast<const char*>(glGetString(GL_RENDERER)));
    if (argc > 1 && strcmp(argv[1], "raster") == 0) {
        const uint32_t wrong = raster_tests();
        printf("[glbench] %u wrong pictures\n", wrong);
        return wrong != 0;
    }
    glViewport(0, 0, 1024, 768);
    glMatrixMode(GL_PROJECTION), glLoadIdentity(), glOrtho(0, 1024, 0, 768, -1, 1);
    glMatrixMode(GL_MODELVIEW), glLoadIdentity();
    glDisable(GL_DEPTH_TEST);
    if (argc > 1 && strcmp(argv[1], "glsl") == 0) {
        const uint32_t bad = glsl_tests();
        gpu_status("after shaders");
        printf("[glbench] %u programs not built\n", bad);
        return bad != 0;
    }
    auto* px = static_cast<uint8_t*>(malloc(1024u * 768u * 4u));
    if (!px) return 1;
    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);

    bench("clock", 1, [] { (void)now_us(); });
    bench("flush, nothing queued", 1, [] { glFinish(); });
    bench("clear + finish", 1, [] { glClear(GL_COLOR_BUFFER_BIT), glFinish(); });
    gpu_status("after clears");
    glEnable(GL_SCISSOR_TEST);
    glScissor(0, 0, 256, 256);
    bench("clear 256x256 + finish", 1, [] { glClear(GL_COLOR_BUFFER_BIT), glFinish(); });
    glScissor(0, 0, 1024, 768);
    bench("clear 1024x768 + finish", 1, [] { glClear(GL_COLOR_BUFFER_BIT), glFinish(); });
    bench("clear depth 1024x768", 1, [] { glClear(GL_DEPTH_BUFFER_BIT), glFinish(); });
    bench("clear colour+depth 1024x768", 1, [] { glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT), glFinish(); });
    glDisable(GL_SCISSOR_TEST);
    bench("quad 1024x768, 16 layers", 16, [] { for (int i = 0; i < 16; ++i) area_quad(1024, 768); glFinish(); });
    glEnable(GL_BLEND), glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    bench("blended 1024x768, 16 layers", 16, [] { for (int i = 0; i < 16; ++i) area_quad(1024, 768); glFinish(); });
    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
    bench("depth 1024x768, 16 layers", 16, [] { for (int i = 0; i < 16; ++i) area_quad(1024, 768); glFinish(); });
    glDisable(GL_DEPTH_TEST);
    gpu_status("after fills");
    uint32_t c = 0;
    auto color = [&] { ++c, glColor3ub(static_cast<GLubyte>(c), static_cast<GLubyte>(c >> 8), 128); };
    bench("quad, state unchanged", 100, [&] { for (int i = 0; i < 100; ++i) quad(static_cast<float>(i), 10, 8); });
    bench("quad, matrix changed", 100, [&] {
        for (int i = 0; i < 100; ++i) glLoadIdentity(), glTranslatef(static_cast<float>(i), 0, 0), color(), quad(0, 10, 8);
        glLoadIdentity();
    });
    bench("quad + finish", 1, [&] { color(), quad(10, 10, 8), glFinish(); });
    bench("read 1x1", 1, [&] { glReadPixels(12, 12, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px); });
    bench("quad + read 1x1", 1, [&] { color(), quad(10, 10, 8), glReadPixels(12, 12, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px); });
    bench("read 16x16", 1, [&] { glReadPixels(0, 0, 16, 16, GL_RGBA, GL_UNSIGNED_BYTE, px); });
    bench("read 256x256", 1, [&] { glReadPixels(0, 0, 256, 256, GL_RGBA, GL_UNSIGNED_BYTE, px); });
    bench("read 1024x768", 1, [&] { glReadPixels(0, 0, 1024, 768, GL_RGBA, GL_UNSIGNED_BYTE, px); });
    bench("define texture 16x16", 1, [&] { glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 16, 16, 0, GL_RGBA, GL_UNSIGNED_BYTE, px); });
    glEnable(GL_TEXTURE_2D);
    bench("define 16x16 + draw", 1, [&] {
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 16, 16, 0, GL_RGBA, GL_UNSIGNED_BYTE, px), quad(10, 10, 16);
    });
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 256, 256, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    bench("update 16x16 + draw", 1, [&] {
        glTexSubImage2D(GL_TEXTURE_2D, 0, 8, 8, 16, 16, GL_RGBA, GL_UNSIGNED_BYTE, px), quad(10, 10, 16);
    });
    bench("update 256x256 + draw", 1, [&] {
        glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 256, 256, GL_RGBA, GL_UNSIGNED_BYTE, px), quad(10, 10, 16);
    });
    bench("update 256x256", 1, [&] { glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 256, 256, GL_RGBA, GL_UNSIGNED_BYTE, px); });
    glDisable(GL_TEXTURE_2D);
    glEnable(GL_BLEND);
    uint32_t k = 0;
    bench("blend state + quad", 100, [&] {
        for (int i = 0; i < 100; ++i, ++k) glBlendFunc(k & 1u ? GL_ONE : GL_SRC_ALPHA, k & 2u ? GL_ZERO : GL_ONE), quad(10, 10, 8);
    });
    glDisable(GL_BLEND);
    // One triangle from a part of a vertex buffer that changes each time
    for (uint32_t i = 0; i < 4096u; ++i) px[i] = 0;
    GLuint vbo = 0;
    glGenBuffers(1, &vbo), glBindBuffer(GL_ARRAY_BUFFER, vbo), glEnableClientState(GL_VERTEX_ARRAY);
    for (uint32_t kib = 64; kib <= 16384; kib *= 16u) {
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(kib) << 10, nullptr, GL_DYNAMIC_DRAW);
        char name[40];
        snprintf(name, sizeof(name), "update 4 KiB of %u KiB + draw", kib);
        uint32_t at = 0;
        bench(name, 1, [&] {
            glBufferSubData(GL_ARRAY_BUFFER, at, 4096, px);
            glVertexPointer(2, GL_FLOAT, 8, reinterpret_cast<const void*>(static_cast<uintptr_t>(at)));
            glDrawArrays(GL_TRIANGLES, 0, 3);
            at = at + 4096u < kib << 10 ? at + 4096u : 0u;
        });
    }
    glDisableClientState(GL_VERTEX_ARRAY), glBindBuffer(GL_ARRAY_BUFFER, 0), glDeleteBuffers(1, &vbo);
    // Float images: definition without data, and reads of the whole image
    if (auto* f = static_cast<GLfloat*>(malloc(1024u * 1024u * 16u))) {
        const struct { const char* name; GLint fmt; GLenum type; } images[] = {
            {"RGBA32F", GL_RGBA32F, GL_FLOAT}, {"RGBA16F", GL_RGBA16F, GL_FLOAT}, {"RGBA8", GL_RGBA8, GL_UNSIGNED_BYTE}};
        for (const auto& im : images) {
            const auto define = [&] { glTexImage2D(GL_TEXTURE_2D, 0, im.fmt, 1024, 1024, 0, GL_RGBA, im.type, nullptr); };
            char name[40];
            if (const GLenum e = glGetError()) printf("[glbench] GL error %x\n", e);
            if (define(), glGetError()) {
                snprintf(name, sizeof(name), "%s 1024x1024", im.name);
                printf("%-34s not supported: texture refused\n", name);
                continue;
            }
            snprintf(name, sizeof(name), "define %s 1024x1024", im.name);
            bench(name, 1, [&] { define(), glFinish(); });
            snprintf(name, sizeof(name), "get %s 1024x1024", im.name);
            bench(name, 1, [&] { glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, im.type, f); });
        }
        free(f);
    }
    if (const GLenum e = glGetError()) printf("[glbench] GL error %x\n", e);
    free(px);
    const uint32_t wrong = raster_tests();
    printf("[glbench] %u wrong pictures\n", wrong);
    close(g_clock);
    return wrong != 0;
}
