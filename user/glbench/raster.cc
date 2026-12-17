// OpenGL micro benchmark: what tiling, hierarchical depth and fast clears change, at the size of the window
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Every repetition draws with a blue value of its own. The picture is read back after each test, so a driver that
// skips work or draws something else reports an error and not only a time.

#include "bench.h"
#include "libc/stdlib.h"

namespace glbench {
namespace {

constexpr uint32_t kLayers = 16;

struct Rgb { int r, g, b; };

int g_w, g_h;
uint32_t g_turn, g_wrong;

// Far from the value of the repetition before
int blue_byte() { return static_cast<int>(g_turn * 37u & 0xff); }
float blue() { return static_cast<float>(blue_byte()) / 255.0f; }
int absolute(int v) { return v < 0 ? -v : v; }

void rect(float x, float y, float w, float h, float z, float s = 0, float t = 0, bool turned = false) {
    glBegin(GL_QUADS);
    glTexCoord2f(0, 0), glVertex3f(x, y, z);
    glTexCoord2f(turned ? 0 : s, turned ? t : 0), glVertex3f(x + w, y, z);
    glTexCoord2f(s, t), glVertex3f(x + w, y + h, z);
    glTexCoord2f(turned ? s : 0, turned ? 0 : t), glVertex3f(x, y + h, z);
    glEnd();
}

void window(float z, float s = 0, float t = 0, bool turned = false) {
    rect(0, 0, static_cast<float>(g_w), static_cast<float>(g_h), z, s, t, turned);
}

bool unsupported(const char* name, const char* why) {
    printf("%-34s not supported: %s\n", name, why);
    while (glGetError() != GL_NO_ERROR) {}
    return false;
}

// Compares the picture with want(x, y) on a grid that leaves the edges out
template <class F> void check(const char* name, int tolerance, const F& want) {
    const GLenum err = glGetError();
    if (err) printf("%-34s WRONG: GL error %x\n", name, err);
    uint32_t bad = err ? 1u : 0u;
    for (int j = 1; j < 8 && !bad; ++j) {
        for (int i = 1; i < 8 && !bad; ++i) {
            const int x = g_w * i / 8 + i, y = g_h * j / 8 + j;
            const Rgb e = want(x, y);
            GLubyte p[4]{};
            glReadPixels(x, y, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, p);
            if (absolute(p[0] - e.r) <= tolerance && absolute(p[1] - e.g) <= tolerance && absolute(p[2] - e.b) <= tolerance) continue;
            printf("%-34s WRONG: pixel %d,%d is %u,%u,%u, not %d,%d,%d\n", name, x, y, p[0], p[1], p[2], e.r, e.g, e.b);
            bad = 1;
        }
    }
    g_wrong += bad;
}

// A small quad after each clear keeps drivers from dropping clears of what is clear already.
void clears() {
    const auto clear = [](const char* name, GLbitfield what) {
        bench(name, 1, [=] {
            ++g_turn;
            glClear(what);
            glColor3f(1, 0, blue()), rect(0, 0, 8, 8, 0);
        });
    };
    const auto color = [&](const char* name, GLfloat v) {
        glClearColor(v, v, v, 1);
        clear(name, GL_COLOR_BUFFER_BIT);
        glColor3f(0, 1, 0), window(0);
        glClear(GL_COLOR_BUFFER_BIT);
        const int e = static_cast<int>(v * 255.0f + 0.5f);
        check(name, 1, [e](int, int) { return Rgb{e, e, e}; });
    };
    color("clear colour 0, window", 0);
    color("clear colour 0.4, window", 0.4f);
    glClearColor(0, 0, 0, 1);

    // After something in front of it and a clear, the far quad shows, and one that fails the test does not.
    const auto far_shows = [](const char* name, GLbitfield what) {
        ++g_turn;
        glStencilFunc(GL_ALWAYS, 2, 0xff);
        glColor3f(0, 1, 0), window(0.5f);
        glClear(what);
        if (what & GL_STENCIL_BUFFER_BIT) glStencilFunc(GL_EQUAL, 1, 0xff);
        if (!(what & GL_DEPTH_BUFFER_BIT)) glDisable(GL_DEPTH_TEST);
        glColor3f(1, 0, blue()), window(-0.5f);
        if (what & GL_STENCIL_BUFFER_BIT) glStencilFunc(GL_EQUAL, 2, 0xff);
        glColor3f(0, 0, 0), window(what & GL_STENCIL_BUFFER_BIT ? 0.5f : -0.6f);
        check(name, 1, [](int, int) { return Rgb{255, 0, blue_byte()}; });
    };
    GLint depth = 0, stencil = 0;
    glGetIntegerv(GL_DEPTH_BITS, &depth), glGetIntegerv(GL_STENCIL_BITS, &stencil);
    glDepthFunc(GL_LESS), glClearDepth(1), glClearStencil(1);
    glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE), glStencilMask(0xff);
    const struct { const char* name; GLbitfield what; } kinds[] = {
        {"clear depth, window", GL_DEPTH_BUFFER_BIT},
        {"clear stencil, window", GL_STENCIL_BUFFER_BIT},
        {"clear depth+stencil, window", GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT},
    };
    for (const auto& k : kinds) {
        const bool zb = k.what & GL_DEPTH_BUFFER_BIT, sb = k.what & GL_STENCIL_BUFFER_BIT;
        if ((zb && !depth) || (sb && !stencil)) {
            unsupported(k.name, sb && !stencil ? "no stencil bits" : "no depth bits");
            continue;
        }
        if (zb) glEnable(GL_DEPTH_TEST);
        if (sb) glEnable(GL_STENCIL_TEST);
        glStencilFunc(GL_ALWAYS, 2, 0xff);
        clear(k.name, k.what);
        far_shows(k.name, k.what);
        glDisable(GL_DEPTH_TEST), glDisable(GL_STENCIL_TEST);
    }
    glClearStencil(0);
}

// Red and green of texel (x, y) count along the axes
bool counting_texture(int n) {
    auto* px = static_cast<GLubyte*>(malloc(static_cast<size_t>(n) * static_cast<size_t>(n) * 4u));
    if (!px) return false;
    GLubyte* p = px;
    for (int y = 0; y < n; ++y)
        for (int x = 0; x < n; ++x, p += 4) p[0] = static_cast<GLubyte>(x), p[1] = static_cast<GLubyte>(y), p[2] = p[3] = 255;
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, n, n, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    free(px);
    return glGetError() == GL_NO_ERROR;
}

// Each level has one colour, red 16 * level
bool level_texture(int n) {
    auto* px = static_cast<GLubyte*>(malloc(static_cast<size_t>(n) * static_cast<size_t>(n) * 4u));
    if (!px) return false;
    for (int l = 0; n; ++l, n >>= 1) {
        const size_t bytes = static_cast<size_t>(n) * static_cast<size_t>(n) * 4u;
        for (size_t i = 0; i < bytes; i += 4) px[i] = static_cast<GLubyte>(16 * l), px[i + 1] = 0, px[i + 2] = px[i + 3] = 255;
        glTexImage2D(GL_TEXTURE_2D, l, GL_RGBA8, n, n, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    }
    free(px);
    return glGetError() == GL_NO_ERROR;
}

void filter(GLint min, GLint mag) {
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, min), glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, mag);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT), glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
}

void sampling() {
    GLint max = 0;
    glGetIntegerv(GL_MAX_TEXTURE_SIZE, &max);
    int n = 1;
    while (n < (g_w > g_h ? g_w : g_h) && n * 2 <= max) n *= 2;
    const auto w = static_cast<float>(g_w), h = static_cast<float>(g_h), size = static_cast<float>(n);
    const auto layers = [](const char* name, float s, float t, bool turned) {
        bench(name, kLayers, [=] {
            for (uint32_t i = 0; i < kLayers; ++i) ++g_turn, glColor3f(1, 1, blue()), window(0, s, t, turned);
        });
    };
    GLuint tex[3];
    glGenTextures(3, tex);
    glEnable(GL_TEXTURE_2D), glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);

    glBindTexture(GL_TEXTURE_2D, tex[0]), filter(GL_NEAREST, GL_NEAREST);
    printf("[glbench] large texture %dx%d\n", n, n);
    if (counting_texture(n)) {
        layers("sample 1:1 along rows", w / size, h / size, false);
        check("sample 1:1 along rows", 1, [](int x, int y) { return Rgb{x & 255, y & 255, blue_byte()}; });
        layers("sample 1:1 along columns", h / size, w / size, true);
        check("sample 1:1 along columns", 1, [](int x, int y) { return Rgb{y & 255, x & 255, blue_byte()}; });
    } else {
        unsupported("sample 1:1", "no memory for the texture");
    }

    glBindTexture(GL_TEXTURE_2D, tex[1]), filter(GL_LINEAR, GL_LINEAR);
    constexpr int kSmall = 64;
    if (counting_texture(kSmall)) {
        layers("sample magnified, linear", 1, 1, false);
        const auto at = [](int p, int of) { return (static_cast<float>(p) + 0.5f) * kSmall / static_cast<float>(of); };
        check("sample magnified, linear", 1, [&](int x, int y) {
            return Rgb{static_cast<int>(at(x, g_w)), static_cast<int>(at(y, g_h)), blue_byte()};
        });
    }

    // 2^2.5 texels for a pixel: half of level 2 and half of level 3
    glBindTexture(GL_TEXTURE_2D, tex[2]), filter(GL_LINEAR_MIPMAP_LINEAR, GL_LINEAR);
    if (n < 16 || !level_texture(n)) {
        unsupported("sample minified, trilinear", "no memory for the texture");
    } else {
        constexpr float kScale = 5.656854f;
        layers("sample minified, trilinear", w * kScale / size, h * kScale / size, false);
        check("sample minified, trilinear", 4, [](int, int) { return Rgb{40, 0, blue_byte()}; });
    }
    glDisable(GL_TEXTURE_2D);
    glDeleteTextures(3, tex);
}

// kLayers full rectangles after a clear of depth; the last one in order is the nearest or the farthest.
void depth_layers(bool front_first) {
    ++g_turn;
    glClear(GL_DEPTH_BUFFER_BIT);
    for (uint32_t i = 0; i < kLayers; ++i) {
        const uint32_t k = front_first ? kLayers - 1 - i : i; // kLayers - 1 is in front
        glColor3f(static_cast<float>(k * 17u) / 255.0f, 1, blue());
        window(-0.8f + static_cast<float>(k) * 0.1f);
    }
}

void hidden_pixels() {
    GLint depth = 0;
    glGetIntegerv(GL_DEPTH_BITS, &depth);
    if (!depth) return void(unsupported("hidden pixels", "no depth bits"));
    glEnable(GL_DEPTH_TEST), glDepthFunc(GL_LESS);
    const auto front = [](int, int) { return Rgb{255, 255, blue_byte()}; };
    bench("16 layers, front to back", kLayers, [] { depth_layers(true); });
    check("16 layers, front to back", 1, front);
    bench("16 layers, back to front", kLayers, [] { depth_layers(false); });
    check("16 layers, back to front", 1, front);
    glDisable(GL_DEPTH_TEST);
}

// Rows whose pixels along the diagonal of the window mix both sides
uint32_t mixed_rows() {
    uint32_t rows = 0;
    for (int j = 1; j < 8; ++j) {
        const int y = g_h * j / 8, x = g_w - g_w * j / 8;
        GLubyte p[9 * 4]{};
        glReadPixels(x - 4, y, 9, 1, GL_RGBA, GL_UNSIGNED_BYTE, p);
        bool mixed = false;
        for (int i = 0; i < 9; ++i) mixed |= p[i * 4] > 8 && p[i * 4] < 247;
        rows += mixed;
    }
    return rows;
}

void samples(GLint count) {
    char draw[40], resolve[40];
    snprintf(draw, sizeof(draw), "%d samples, 16 layers", count);
    snprintf(resolve, sizeof(resolve), "%d samples, resolve", count);
    GLint max = 0, got = 0;
    glGetIntegerv(GL_MAX_SAMPLES, &max);
    if (glGetError() || max < count) return void(unsupported(draw, "more than GL_MAX_SAMPLES"));
    GLuint fbo, rb[2];
    glGenFramebuffers(1, &fbo), glGenRenderbuffers(2, rb);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo);
    const GLenum fmt[2] = {GL_RGBA8, GL_DEPTH24_STENCIL8}, at[2] = {GL_COLOR_ATTACHMENT0, GL_DEPTH_STENCIL_ATTACHMENT};
    for (int i = 0; i < 2; ++i) {
        glBindRenderbuffer(GL_RENDERBUFFER, rb[i]);
        glRenderbufferStorageMultisample(GL_RENDERBUFFER, count, fmt[i], g_w, g_h);
        glFramebufferRenderbuffer(GL_FRAMEBUFFER, at[i], GL_RENDERBUFFER, rb[i]);
    }
    glGetRenderbufferParameteriv(GL_RENDERBUFFER, GL_RENDERBUFFER_SAMPLES, &got);
    const bool ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE && !glGetError();
    if (!ok || got != count) {
        unsupported(draw, !ok ? "no such framebuffer" : "another number of samples");
    } else {
        const auto blit = [] { glBlitFramebuffer(0, 0, g_w, g_h, 0, 0, g_w, g_h, GL_COLOR_BUFFER_BIT, GL_NEAREST); };
        glEnable(GL_DEPTH_TEST), glDepthFunc(GL_LESS);
        bench(draw, kLayers, [] { depth_layers(false); });
        // Half of the window in front of the layers: the diagonal has mixed pixels
        glColor3f(0, 1, 0);
        glBegin(GL_TRIANGLES);
        glVertex3f(0, 0, 0.9f), glVertex3f(static_cast<float>(g_w), 0, 0.9f), glVertex3f(0, static_cast<float>(g_h), 0.9f);
        glEnd();
        glDisable(GL_DEPTH_TEST);
        glBindFramebuffer(GL_DRAW_FRAMEBUFFER, 0);
        bench(resolve, 1, blit);
        glBindFramebuffer(GL_READ_FRAMEBUFFER, 0);
        check(draw, 1, [](int x, int y) {
            const bool below = int64_t{x} * g_h + int64_t{y} * g_w < int64_t{g_w} * g_h;
            return below ? Rgb{0, 255, 0} : Rgb{255, 255, blue_byte()};
        });
        if (const uint32_t rows = mixed_rows(); rows < 4) printf("%-34s WRONG: %u of 7 rows have a smooth edge\n", draw, rows), ++g_wrong;
    }
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteFramebuffers(1, &fbo), glDeleteRenderbuffers(2, rb);
}

void frames() {
    const char* const name = "frame: clear, 16 layers, swap";
    if (!glHasDoubleBuffer()) return void(unsupported(name, "one buffer only"));
    glEnable(GL_DEPTH_TEST), glDepthFunc(GL_LESS);
    bench(name, 1, [] {
        glClear(GL_COLOR_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
        depth_layers(false);
        glSwapBuffers(false);
    });
    glDisable(GL_DEPTH_TEST);
    glReadBuffer(GL_FRONT);
    check(name, 1, [](int, int) { return Rgb{255, 255, blue_byte()}; });
    glReadBuffer(GL_BACK);
}

} // namespace

uint32_t raster_tests() {
    g_w = static_cast<int>(glGetWidth()), g_h = static_cast<int>(glGetHeight());
    printf("[glbench] window %dx%d\n", g_w, g_h);
    glViewport(0, 0, g_w, g_h);
    glMatrixMode(GL_PROJECTION), glLoadIdentity(), glOrtho(0, g_w, 0, g_h, -1, 1);
    glMatrixMode(GL_MODELVIEW), glLoadIdentity();
    glDisable(GL_DEPTH_TEST), glDisable(GL_BLEND), glDisable(GL_TEXTURE_2D), glDisable(GL_SCISSOR_TEST);
    clears();
    sampling();
    hidden_pixels();
    samples(4), samples(8);
    frames();
    return g_wrong;
}

} // namespace glbench
