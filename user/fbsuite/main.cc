// What OpenGL drawing puts on the screen: each frame read back from the shown buffer (/dev/fb0/data) and compared in
// full with a CPU reference of primitives whose coverage is exact
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "GL/gl.h"
#include "common/fbshown.h"

namespace {

using fbshown::Frame;

int g_pass = 0, g_fail = 0;
fbshown::Shown g_shown;
Frame g_got, g_want, g_outside; // read-back, expected screen, screen outside of the window

// CPU reference of the drawable (GL coordinates, origin bottom left) with the GL state the cases use
struct Ref {
    int w = 0, h = 0;
    Frame img;
    float* depth = nullptr;
    bool scissor = false, depth_test = false;
    int sx = 0, sy = 0, sw = 0, sh = 0;
    uint32_t mask = 0xffffffu; // colour mask per channel
    enum class Blend { kNone, kAdd, kAlpha } blend = Blend::kNone;

    ~Ref() { free(depth); }
    bool init(int width, int height) {
        w = width, h = height;
        free(depth);
        depth = static_cast<float*>(calloc(size_t(w) * size_t(h), sizeof(float)));
        return img.alloc(uint32_t(w), uint32_t(h)) && depth;
    }
    uint32_t& px(int x, int y) { return img.at(uint32_t(x), uint32_t(h - 1 - y)); }
    // A fragment of colour c (alpha a) and window depth z at (x, y)
    void frag(int x, int y, uint32_t c, float z = 0.5f, int a = 255) {
        if (x < 0 || y < 0 || x >= w || y >= h) return;
        if (scissor && (x < sx || y < sy || x >= sx + sw || y >= sy + sh)) return;
        float& d = depth[size_t(y) * size_t(w) + size_t(x)];
        if (depth_test) {
            if (!(z < d)) return;
            d = z;
        }
        uint32_t& o = px(x, y);
        uint32_t v = c;
        if (blend == Blend::kAdd) {
            v = 0;
            for (int s = 0; s < 24; s += 8) {
                const uint32_t t = (c >> s & 0xffu) + (o >> s & 0xffu);
                v |= (t > 255 ? 255u : t) << s;
            }
        } else if (blend == Blend::kAlpha) {
            v = a == 255 ? c : a == 0 ? o : c; // the cases blend only with alpha 0 and 1
        }
        o = (v & mask) | (o & ~mask & 0xffffffu);
    }
    void clear(uint32_t c, float z = 1.0f) {
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) {
                if (scissor && (x < sx || y < sy || x >= sx + sw || y >= sy + sh)) continue;
                uint32_t& o = px(x, y);
                o = (c & mask) | (o & ~mask & 0xffffffu);
                depth[size_t(y) * size_t(w) + size_t(x)] = z;
            }
    }
    void rect(int x0, int y0, int x1, int y1, uint32_t c, float z = 0.5f, int a = 255) {
        for (int y = y0; y < y1; ++y)
            for (int x = x0; x < x1; ++x) frag(x, y, c, z, a);
    }
    // Pixel centres inside the triangle; its corners lie on pixel corners and its edges never meet a centre
    void tri(const int (&v)[3][2], uint32_t c) {
        auto edge = [](const int* a, const int* b, int64_t px2, int64_t py2) {
            return (int64_t(b[0] - a[0]) * (py2 - 2 * a[1]) - int64_t(b[1] - a[1]) * (px2 - 2 * a[0]));
        };
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x) {
                const int64_t cx = 2 * x + 1, cy = 2 * y + 1;
                const int64_t e0 = edge(v[0], v[1], cx, cy), e1 = edge(v[1], v[2], cx, cy), e2 = edge(v[2], v[0], cx, cy);
                if ((e0 > 0 && e1 > 0 && e2 > 0) || (e0 < 0 && e1 < 0 && e2 < 0)) frag(x, y, c);
            }
    }
};

Ref g_ref;
int g_W = 0, g_H = 0; // drawable size

void ortho(bool top_down = false) {
    glViewport(0, 0, g_W, g_H);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    if (top_down) glOrtho(0.0, double(g_W), double(g_H), 0.0, -1.0, 1.0);
    else glOrtho(0.0, double(g_W), 0.0, double(g_H), -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}

void color(uint32_t c, int a = 255) { glColor4ub(GLubyte(c >> 16), GLubyte(c >> 8), GLubyte(c), GLubyte(a)); }
void clear_color(uint32_t c) { glClearColor(float(c >> 16 & 0xffu) / 255.0f, float(c >> 8 & 0xffu) / 255.0f, float(c & 0xffu) / 255.0f, 1.0f); }

// Window depth of glOrtho(..., -1, 1) for object z
float wz(float z) { return (1.0f - z) * 0.5f; }

void rect(int x0, int y0, int x1, int y1, uint32_t c, float z = 0.0f, int a = 255) {
    color(c, a);
    glBegin(GL_QUADS);
    glVertex3f(float(x0), float(y0), z), glVertex3f(float(x1), float(y0), z);
    glVertex3f(float(x1), float(y1), z), glVertex3f(float(x0), float(y1), z);
    glEnd();
    g_ref.rect(x0, y0, x1, y1, c, wz(z), a);
}

void reset_state() {
    glDisable(GL_DEPTH_TEST), glDisable(GL_BLEND), glDisable(GL_SCISSOR_TEST), glDisable(GL_TEXTURE_2D);
    glDisable(GL_CULL_FACE), glDisable(GL_DITHER), glDisable(GL_LIGHTING), glDisable(GL_ALPHA_TEST);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE), glDepthMask(GL_TRUE), glDepthFunc(GL_LESS);
    glPointSize(1.0f), glLineWidth(1.0f);
    g_ref.scissor = g_ref.depth_test = false, g_ref.mask = 0xffffffu, g_ref.blend = Ref::Blend::kNone;
    ortho();
}

// Background of frame f and the orientation marks every frame has: unequal corners tell a flip or mirror
void begin_frame(int f) {
    reset_state();
    const uint32_t bg = (uint32_t(f * 37 + 16) & 0xffu) << 16 | (uint32_t(f * 71 + 32) & 0xffu) << 8 | (uint32_t(f * 13 + 48) & 0xffu);
    clear_color(bg);
    glClearDepth(1.0);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    g_ref.clear(bg);
    rect(0, 0, 7, 3, 0xff00ffu);
    rect(g_W - 5, g_H - 2, g_W, g_H, 0x00ffffu);
}

// Shows the frame and compares the whole screen: the window, the rest as it was
void end_frame(bool dbl, const char* what, int f, int tol = 0) {
    if (dbl) glSwapBuffers(false);
    glFinish();
    g_want.copy(g_outside);
    // the window is the bottom left of the screen (gl_ctx.cc glCreateWindowContext)
    const int top = int(g_want.h) - g_H;
    for (int y = 0; y < g_H; ++y)
        for (int x = 0; x < g_W && x < int(g_want.w); ++x)
            if (top + y >= 0) g_want.at(uint32_t(x), uint32_t(top + y)) = g_ref.img.at(uint32_t(x), uint32_t(y));
    const char* why = nullptr;
    bool ok = glGetError() == GL_NO_ERROR && g_shown.capture(g_got);
    if (!ok) why = "GL error or read-back failed";
    if (ok && !g_shown.same_scanout(&why)) ok = false;
    fbshown::Diff d;
    if (ok && (d = fbshown::compare(g_got, g_want, tol)).count) {
        ok = false;
        uint32_t outside = 0;
        for (uint32_t y = 0; y < g_want.h; ++y)
            for (uint32_t x = 0; x < g_want.w; ++x)
                outside += (x >= uint32_t(g_W) || int(y) < top) && g_got.at(x, y) != g_want.at(x, y);
        printf("[FAIL] %s frame %d: %u pixels differ (%u outside the window), first at %u,%u is %06x, expected %06x\n", what,
               f, d.count, outside, d.x, d.y, d.got, d.want);
        // where the expected colour of the first wrong pixel shows instead, to tell an offset or flip
        for (uint32_t i = 0; i < g_got.w * g_got.h; ++i)
            if (g_got.px[i] == d.want) {
                printf("       %06x first shows at %u,%u\n", d.want, i % g_got.w, i / g_got.w);
                break;
            }
    } else if (!ok) {
        printf("[FAIL] %s frame %d: %s\n", what, f, why);
    } else {
        printf("[PASS] %s frame %d\n", what, f);
    }
    ok ? ++g_pass : ++g_fail;
}

void case_rects() {
    // odd positions and sizes, single pixels and rows, clipped at the drawable edges
    rect(13, 9, 14, 10, 0xff0000u), rect(21, 5, 58, 6, 0x00ff00u), rect(61, 3, 62, 40, 0x0000ffu);
    rect(101, 37, 234, 121, 0x80c040u), rect(-7, 50, 9, 61, 0xffff00u), rect(g_W - 11, 70, g_W + 13, 97, 0x40ffc0u);
    rect(250, g_H - 3, 371, g_H + 9, 0xc04080u), rect(133, -5, 177, 2, 0x204080u);
}

void case_points_lines() {
    const int pts[][2] = {{0, 5}, {3, 0}, {g_W - 1, 17}, {40, g_H - 1}, {77, 41}, {78, 41}, {78, 42}, {g_W / 2 + 1, g_H / 2 - 3}};
    color(0xffffffu);
    glBegin(GL_POINTS);
    for (const auto& p : pts) glVertex2f(float(p[0]) + 0.5f, float(p[1]) + 0.5f), g_ref.frag(p[0], p[1], 0xffffffu);
    glEnd();
    // ends at pixel centres: the first pixel is drawn, the last one not
    color(0xff8000u);
    glBegin(GL_LINES);
    glVertex2f(10.5f, 30.5f), glVertex2f(201.5f, 30.5f);
    glVertex2f(300.5f, 12.5f), glVertex2f(300.5f, 155.5f);
    glVertex2f(401.5f, 99.5f), glVertex2f(350.5f, 99.5f);
    glEnd();
    for (int x = 10; x < 201; ++x) g_ref.frag(x, 30, 0xff8000u);
    for (int y = 12; y < 155; ++y) g_ref.frag(300, y, 0xff8000u);
    for (int x = 401; x > 350; --x) g_ref.frag(x, 99, 0xff8000u);
}

void case_triangles() {
    // edges between pixel corners whose reduced steps have one even component never pass a pixel centre
    static const int kTris[][3][2] = {{{20, 20}, {120, 20}, {20, 220}},  {{200, 40}, {300, 90}, {200, 140}},
                                      {{330, 10}, {430, 60}, {370, 140}}, {{470, 200}, {420, 100}, {520, 100}}};
    static const uint32_t kCol[] = {0xff4040u, 0x40ff40u, 0x4040ffu, 0xe0e020u};
    for (int i = 0; i < 4; ++i) {
        color(kCol[i]);
        glBegin(GL_TRIANGLES);
        for (const auto& v : kTris[i]) glVertex2f(float(v[0]), float(v[1]));
        glEnd();
        g_ref.tri(kTris[i], kCol[i]);
    }
}

void case_texture() {
    // 8x8 distinct texels, 4x4 pixels each: nearest samples never fall on a texel edge
    uint8_t tex[8 * 8 * 4];
    uint32_t col[64];
    for (int i = 0; i < 64; ++i) {
        col[i] = uint32_t(i * 4) << 16 | uint32_t(255 - i * 3) << 8 | uint32_t((i * 37) & 0xff);
        tex[i * 4] = uint8_t(col[i] >> 16), tex[i * 4 + 1] = uint8_t(col[i] >> 8), tex[i * 4 + 2] = uint8_t(col[i]), tex[i * 4 + 3] = 255;
    }
    GLuint t;
    glGenTextures(1, &t), glBindTexture(GL_TEXTURE_2D, t);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST), glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 8, 8, 0, GL_RGBA, GL_UNSIGNED_BYTE, tex);
    glEnable(GL_TEXTURE_2D), glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    constexpr int kX = 37, kY = 23;
    glBegin(GL_QUADS);
    glTexCoord2f(0, 0), glVertex2f(kX, kY), glTexCoord2f(1, 0), glVertex2f(kX + 32, kY);
    glTexCoord2f(1, 1), glVertex2f(kX + 32, kY + 32), glTexCoord2f(0, 1), glVertex2f(kX, kY + 32);
    glEnd();
    glDisable(GL_TEXTURE_2D);
    glDeleteTextures(1, &t);
    for (int y = 0; y < 32; ++y)
        for (int x = 0; x < 32; ++x) g_ref.frag(kX + x, kY + y, col[(y / 4) * 8 + x / 4]);
}

void case_depth() {
    glEnable(GL_DEPTH_TEST), g_ref.depth_test = true;
    rect(40, 40, 140, 100, 0xff0000u, 0.2f); // far first, near over it
    rect(90, 60, 190, 130, 0x00ff00u, 0.6f);
    rect(240, 60, 340, 130, 0x0000ffu, 0.6f); // near first, far behind it
    rect(200, 40, 300, 100, 0xffff00u, 0.2f);
}

void case_blend() {
    glEnable(GL_BLEND), glBlendFunc(GL_ONE, GL_ONE), g_ref.blend = Ref::Blend::kAdd;
    rect(30, 30, 130, 90, 0x403020u), rect(80, 50, 180, 110, 0x302010u);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA), g_ref.blend = Ref::Blend::kAlpha;
    rect(220, 30, 320, 90, 0x10e0a0u, 0.0f, 255), rect(260, 50, 360, 110, 0xff00ffu, 0.0f, 0);
}

void case_mask_scissor() {
    glColorMask(GL_TRUE, GL_FALSE, GL_TRUE, GL_TRUE), g_ref.mask = 0xff00ffu;
    rect(25, 25, 125, 75, 0xc0c0c0u);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE), g_ref.mask = 0xffffffu;
    glEnable(GL_SCISSOR_TEST), glScissor(151, 33, 97, 61), g_ref.scissor = true, g_ref.sx = 151, g_ref.sy = 33, g_ref.sw = 97, g_ref.sh = 61;
    clear_color(0x2060a0u), glClear(GL_COLOR_BUFFER_BIT), g_ref.clear(0x2060a0u);
    glScissor(201, 71, 103, 47), g_ref.sx = 201, g_ref.sy = 71, g_ref.sw = 103, g_ref.sh = 47;
    rect(171, 51, 331, 151, 0xa0ff20u);
    glDisable(GL_SCISSOR_TEST), g_ref.scissor = false;
}

void case_viewport() {
    // a quad over the whole of normalized device coordinates fills exactly the viewport
    static const int kVp[][4] = {{17, 11, 61, 37}, {101, 3, 1, 90}, {131, 57, 213, 1}, {251, 77, 129, 131}};
    static const uint32_t kCol[] = {0xff8080u, 0x80ff80u, 0x8080ffu, 0xfff0a0u};
    glMatrixMode(GL_PROJECTION), glLoadIdentity(), glMatrixMode(GL_MODELVIEW), glLoadIdentity();
    for (int i = 0; i < 4; ++i) {
        glViewport(kVp[i][0], kVp[i][1], kVp[i][2], kVp[i][3]);
        color(kCol[i]);
        glBegin(GL_QUADS);
        glVertex2f(-1, -1), glVertex2f(1, -1), glVertex2f(1, 1), glVertex2f(-1, 1);
        glEnd();
        g_ref.rect(kVp[i][0], kVp[i][1], kVp[i][0] + kVp[i][2], kVp[i][1] + kVp[i][3], kCol[i]);
    }
    ortho();
}

void case_top_down() {
    // y down from the top: the same rectangles land mirrored to the bottom-up ones
    ortho(true);
    static const int kR[][4] = {{11, 7, 91, 29}, {131, 3, 137, 203}, {201, 151, 307, 152}};
    static const uint32_t kCol[] = {0x10f0f0u, 0xf010f0u, 0xf0f010u};
    for (int i = 0; i < 3; ++i) {
        color(kCol[i]);
        glBegin(GL_QUADS);
        glVertex2f(float(kR[i][0]), float(kR[i][1])), glVertex2f(float(kR[i][2]), float(kR[i][1]));
        glVertex2f(float(kR[i][2]), float(kR[i][3])), glVertex2f(float(kR[i][0]), float(kR[i][3]));
        glEnd();
        g_ref.rect(kR[i][0], g_H - kR[i][3], kR[i][2], g_H - kR[i][1], kCol[i]);
    }
    ortho();
}

// One context: every case on its own frame, then frames whose content moves
void run_config(bool dbl, int ww, int wh) {
    char what[96];
    if (!glCreateWindowContext(dbl ? GL_TRUE : GL_FALSE, ww, wh)) {
        printf("[FAIL] %s context %dx%d: cannot create\n", dbl ? "double-buffered" : "single-buffered", ww, wh);
        return void(++g_fail);
    }
    g_W = ww ? ww : int(glGetWidth()), g_H = wh ? wh : int(glGetHeight());
    const bool depth = glHasDepthBuffer();
    snprintf(what, sizeof(what), "%s %s %dx%d", dbl ? "double" : "single", ww ? "window" : "screen", g_W, g_H);
    // the screen outside the window stays as it is now
    if (!g_ref.init(g_W, g_H) || !g_shown.capture(g_outside)) {
        printf("[FAIL] %s: setup\n", what);
        glDestroyContext();
        return void(++g_fail);
    }
    if (glHasDoubleBuffer() != dbl) printf("[NOTE] %s: double buffering %d\n", what, glHasDoubleBuffer());
    struct Case {
        const char* name;
        void (*draw)();
        int tol;
    };
    const Case cases[] = {{"clear", [] {}, 0},
                          {"rectangles", case_rects, 0},
                          {"points and lines", case_points_lines, 0},
                          {"triangles", case_triangles, 0},
                          {"nearest texture", case_texture, 0},
                          {"depth order", depth ? case_depth : nullptr, 0},
                          {"blend", case_blend, 1},
                          {"colour mask and scissor", case_mask_scissor, 0},
                          {"viewport", case_viewport, 0},
                          {"top-down projection", case_top_down, 0}};
    int f = 0;
    for (const Case& c : cases) {
        if (!c.draw) continue;
        char name[160];
        snprintf(name, sizeof(name), "%s: %s", what, c.name);
        begin_frame(f);
        c.draw();
        end_frame(dbl, name, f++, c.tol);
    }
    // consecutive frames with moving content: a stale or half-updated frame differs
    for (int k = 0; k < 6; ++k, ++f) {
        char name[160];
        snprintf(name, sizeof(name), "%s: moving frame %d", what, k);
        begin_frame(f);
        rect(20 + k * 29, 40 + k * 13, 90 + k * 29, 70 + k * 13, 0xffffffu);
        rect(g_W - 120 - k * 17, g_H - 60 - k * 7, g_W - 31 - k * 17, g_H - 21 - k * 7, 0x000000u);
        end_frame(dbl, name, f);
    }
    glDestroyContext();
}

} // namespace

extern "C" int main(int argc, char** argv) {
    fbshown::Fault fault = fbshown::Fault::kNone;
    const char* inject = "";
    int only = -1; // --config=0..3: one of double screen, double window, single screen, single window
    for (int i = 1; i < argc; ++i) {
        if (!strncmp(argv[i], "--inject=", 9)) inject = argv[i] + 9, fault = fbshown::parse_fault(inject);
        if (!strncmp(argv[i], "--config=", 9)) only = atoi(argv[i] + 9);
    }
    if (!g_shown.open_fb(fault) || !g_got.alloc(g_shown.w, g_shown.h) || !g_want.alloc(g_shown.w, g_shown.h) ||
        !g_outside.alloc(g_shown.w, g_shown.h)) {
        printf("[fbsuite] no 32-bit screen in /dev/fb0/ctl or no /dev/fb0/data\n");
        return 1;
    }
    printf("[fbsuite] screen %ux%u pitch %u, display registers %s%s%s\n", g_shown.w, g_shown.h, g_shown.pitch,
           strstr(g_shown.ctl, " scanout") ? "compared" : "not reported", *inject ? ", injected " : "", inject);
    // odd window sizes so that the window pitch differs from the screen pitch
    const int ww = int(g_shown.w) * 3 / 4 | 1, wh = int(g_shown.h) * 2 / 3 | 1;
    for (int c = 0; c < 4; ++c)
        if (only < 0 || only == c) run_config(c < 2, c & 1 ? ww : 0, c & 1 ? wh : 0);
    printf("[fbsuite] SUMMARY: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
