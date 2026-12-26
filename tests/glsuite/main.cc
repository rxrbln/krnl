// Systematic OpenGL API permutation & multi-pixel conformance test suite
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "GL/gl.h"
#include "gl4.h"
#include "libc/fcntl.h"
#include "libc/math.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace {

int g_pass = 0;
int g_fail = 0;
char** g_argv = nullptr; // --skip <test name>: tests not to run (OpenGL 4 tests and those that check skipped())
int g_argc = 0;

int g_skip = 0;

bool skipped(const char* name, const char* why) {
    for (int i = 1; i + 1 < g_argc && !why; ++i)
        if (!strcmp(g_argv[i], "--skip") && !strcmp(g_argv[i + 1], name)) why = "--skip";
    if (why) ++g_skip, printf("[SKIP] %s: %s\n", name, why);
    return why;
}
int g_W = 1024;
int g_H = 768;

int iabs_val(int v) { return v < 0 ? -v : v; }

bool near_rgb(const uint8_t* p, int er, int eg, int eb, int tol) {
    return iabs_val(static_cast<int>(p[0]) - er) <= tol &&
           iabs_val(static_cast<int>(p[1]) - eg) <= tol &&
           iabs_val(static_cast<int>(p[2]) - eb) <= tol;
}

// Probe a 4x2 multi-pixel patch (catches 2px/4px striping, tiling, and CB export bugs)
void probe_patch(const char* name, int x, int y, int er, int eg, int eb, int tol = 14) {
    uint8_t px[4 * 2 * 4]{};
    glReadPixels(x, y, 4, 2, GL_RGBA, GL_UNSIGNED_BYTE, px);
    bool ok = true;
    int bad_i = -1;
    for (int i = 0; i < 8; ++i) {
        if (!near_rgb(px + i * 4, er, eg, eb, tol)) {
            ok = false;
            bad_i = i;
            break;
        }
    }
    if (ok) {
        ++g_pass;
        printf("[PASS] %-24s @(%d,%d) got=(%u,%u,%u) exp=(%d,%d,%d)\n",
               name, x, y, px[0], px[1], px[2], er, eg, eb);
    } else {
        ++g_fail;
        printf("[FAIL] %-24s @(%d,%d) exp=(%d,%d,%d) bad[%d]=(%u,%u,%u) row0=(%u,%u,%u) (%u,%u,%u) (%u,%u,%u) (%u,%u,%u)\n",
               name, x, y, er, eg, eb, bad_i,
               px[bad_i * 4 + 0], px[bad_i * 4 + 1], px[bad_i * 4 + 2],
               px[0], px[1], px[2], px[4], px[5], px[6],
               px[8], px[9], px[10], px[12], px[13], px[14]);
    }
}

void draw_quad(float x0, float y0, float x1, float y1, float z = 0.0f,
               float u0 = 0.0f, float v0 = 0.0f, float u1 = 1.0f, float v1 = 1.0f) {
    glBegin(GL_QUADS);
    glTexCoord2f(u0, v0); glVertex3f(x0, y0, z);
    glTexCoord2f(u1, v0); glVertex3f(x1, y0, z);
    glTexCoord2f(u1, v1); glVertex3f(x1, y1, z);
    glTexCoord2f(u0, v1); glVertex3f(x0, y1, z);
    glEnd();
}

void set_ortho_2d() {
    glViewport(0, 0, g_W, g_H);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0.0, static_cast<double>(g_W), 0.0, static_cast<double>(g_H), -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}

void reset_state() {
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
    glDepthFunc(GL_LESS);
    glDepthRange(0.0, 1.0);
    glDisable(GL_BLEND);
    glDisable(GL_ALPHA_TEST);
    glDisable(GL_SCISSOR_TEST);
    glDisable(GL_CULL_FACE);
    glDisable(GL_FOG);
    glDisable(GL_STENCIL_TEST);
    glDisable(GL_COLOR_SUM);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glActiveTexture(GL_TEXTURE1);
    glDisable(GL_TEXTURE_2D);
    glTexEnvf(GL_TEXTURE_ENV, GL_RGB_SCALE, 1.0f);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glActiveTexture(GL_TEXTURE0);
    glDisable(GL_TEXTURE_2D);
    glTexEnvf(GL_TEXTURE_ENV, GL_RGB_SCALE, 1.0f);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glColor4f(1.0f, 1.0f, 1.0f, 1.0f);
}

void write_all(int fd, const void* data, size_t len) {
    const auto* b = static_cast<const uint8_t*>(data);
    size_t pos = 0;
    while (pos < len) {
        ssize_t r = write(fd, b + pos, len - pos);
        if (r <= 0) break;
        pos += static_cast<size_t>(r);
    }
}

void save_ppm(const char* path, int scale) {
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) {
        printf("[glsuite] open %s failed\n", path);
        return;
    }
    int ow = g_W / scale;
    int oh = g_H / scale;
    char hdr[64]{};
    int hl = snprintf(hdr, sizeof(hdr), "P6\n%d %d\n255\n", ow, oh);
    if (hl > 0) write_all(fd, hdr, static_cast<size_t>(hl));
    static uint8_t row_rgba[4096 * 4];
    static uint8_t out_buf[32768];
    size_t out_pos = 0;
    for (int oy = 0; oy < oh; ++oy) {
        int gl_y = g_H - 1 - oy * scale;
        glReadPixels(0, gl_y, g_W, 1, GL_RGBA, GL_UNSIGNED_BYTE, row_rgba);
        size_t row_bytes = static_cast<size_t>(ow) * 3u;
        if (out_pos + row_bytes > sizeof(out_buf)) {
            write_all(fd, out_buf, out_pos);
            out_pos = 0;
        }
        uint8_t* dst = out_buf + out_pos;
        for (int ox = 0; ox < ow; ++ox) {
            int sx = ox * scale;
            dst[ox * 3 + 0] = row_rgba[sx * 4 + 0];
            dst[ox * 3 + 1] = row_rgba[sx * 4 + 1];
            dst[ox * 3 + 2] = row_rgba[sx * 4 + 2];
        }
        out_pos += row_bytes;
    }
    if (out_pos > 0) write_all(fd, out_buf, out_pos);
    close(fd);
    printf("[glsuite] saved %dx%d PPM to %s\n", ow, oh, path);
}

GLuint make_solid_tex(int w, int h, uint8_t r, uint8_t g, uint8_t b, uint8_t a) {
    static uint8_t buf[64 * 64 * 4];
    for (int i = 0; i < w * h; ++i) {
        buf[i * 4 + 0] = r;
        buf[i * 4 + 1] = g;
        buf[i * 4 + 2] = b;
        buf[i * 4 + 3] = a;
    }
    GLuint id = 0;
    glGenTextures(1, &id);
    glBindTexture(GL_TEXTURE_2D, id);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, buf);
    return id;
}

// Sample scanout itself. GL_FRONT readback can see a private copy instead.
bool check_present() {
    if (!glHasDoubleBuffer()) return false;
    const int fd = open("/dev/fb0/data", O_RDONLY);
    if (fd < 0) return false;
    auto visible = [fd](const char* step, unsigned char value) {
        glFlush(); // gpu-srv waits for pending work before reading scanout
        unsigned char pixel[4];
        if (glGetError() != GL_NO_ERROR || pread(fd, pixel, sizeof(pixel), 0) != sizeof(pixel)) {
            printf("[glsuite] %s: readback failed\n", step);
            return false;
        }
        if (pixel[0] == value && pixel[1] == value && pixel[2] == value) return true;
        printf("[glsuite] %s: expected %u, got %u %u %u\n", step, value, pixel[0], pixel[1], pixel[2]);
        return false;
    };
    // Begin with only the two synchronous buffers. The first mailbox
    // swap may acquire new storage while this frame is still on screen.
    glClearColor(0, 0, 0, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    glSwapBuffers(true);
    bool ok = visible("initial vsync", 0);
    glClearColor(1, 1, 1, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    ok = visible("before first async swap", 0) && ok;
    glSwapBuffers(false);
    ok = visible("first async swap", 255) && ok;
    glClearColor(0, 0, 0, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    ok = visible("back clear", 255) && ok;
    glSwapBuffers(false);
    ok = visible("second swap", 0) && ok;
    // A mailbox may skip intermediate frames. Make the last one unique
    // so a stale image from two swaps ago cannot pass the readback.
    for (int i = 0; i < 9; ++i) {
        const float v = (i & 1) ? 1.0f : 0.0f;
        glClearColor(v, i == 8 ? 0.0f : 1.0f, v, 1);
        glClear(GL_COLOR_BUFFER_BIT);
        glSwapBuffers(false);
    }
    glClearColor(1, 1, 1, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    ok = visible("back clear after queued swaps", 0) && ok;
    glDrawBuffer(GL_FRONT);
    glClearColor(1, 1, 1, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    ok = visible("front clear", 255) && ok;
    glDrawBuffer(GL_BACK);
    // Change swap interval with work pending. The last submitted image
    // must remain both GL_FRONT and scanout while the next back is drawn.
    for (int i = 0; i < 3; ++i) {
        glClearColor(i == 0 ? 1.0f : 0.0f, i == 1 ? 1.0f : 0.0f, 0, 1);
        glClear(GL_COLOR_BUFFER_BIT);
        glSwapBuffers(i == 1);
    }
    glClearColor(1, 1, 1, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    ok = visible("back clear after vsync change", 0) && ok;
    unsigned char front[4]{255, 255, 255, 255};
    glReadBuffer(GL_FRONT);
    glReadPixels(0, 0, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, front);
    glReadBuffer(GL_BACK);
    if (glGetError() != GL_NO_ERROR || front[0] || front[1] || front[2]) {
        printf("[glsuite] wrong GL_FRONT after vsync change\n");
        ok = false;
    }
    if (glHasDepthBuffer()) {
        // Render several frames without finishing. A stale depth clear
        // changes which colour wins at z = 0.5. Five swaps per check
        // exercises buffer rotation across consecutive bursts.
        g_W = static_cast<int>(glGetWidth());
        g_H = static_cast<int>(glGetHeight());
        reset_state();
        set_ortho_2d();
        glEnable(GL_DEPTH_TEST);
        for (int i = 0; i < 30 && ok; ++i) {
            glClearDepth((i & 1) ? 0.75 : 0.25);
            glClear(GL_DEPTH_BUFFER_BIT);
            glDepthFunc(GL_LESS);
            glColor3ub(255, 255, 255);
            draw_quad(0, 0, g_W, g_H);
            glDepthFunc(GL_GREATER);
            glColor3ub(0, 0, 0);
            draw_quad(0, 0, g_W, g_H);
            glSwapBuffers(false);
            if (i % 5 == 4) ok = visible("queued depth clear", (i & 1) ? 255 : 0);
        }
        glClearDepth(1.0);
        reset_state();
    }
    close(fd);
    return ok;
}

// Number after "<key>=" in /dev/fb0/ctl, or fallback when absent
uint32_t ctl_field(const char* ctl, const char* key, uint32_t fallback) {
    const char* p = strstr(ctl, key);
    if (!p) return fallback;
    p += strlen(key);
    uint32_t v = 0;
    while (*p >= '0' && *p <= '9') v = v * 10u + static_cast<uint32_t>(*p++ - '0');
    return v;
}

// Frames of tiles in rotating colours, one tile textured, each frame read back from the shown buffer after its swap
bool check_scanout(int frames) {
    if (!glHasDoubleBuffer()) return false;
    char ctl[1024]{};
    const int cfd = open("/dev/fb0/ctl", O_RDONLY);
    const ssize_t cn = cfd >= 0 ? read(cfd, ctl, sizeof(ctl) - 1) : -1;
    if (cfd >= 0) close(cfd);
    uint32_t sw = 0, sh = 0, bpp = 0;
    if (cn <= 0 || sscanf(ctl, "%ux%ux%u", &sw, &sh, &bpp) != 3 || bpp != 32) {
        printf("[glsuite] scanout: no 32-bit screen in /dev/fb0/ctl\n");
        return false;
    }
    const uint32_t pitch = ctl_field(ctl, "pitch=", sw * 4u);
    const int fd = open("/dev/fb0/data", O_RDONLY);
    if (fd < 0) return false;
    g_W = static_cast<int>(glGetWidth());
    g_H = static_cast<int>(glGetHeight());
    const int w = g_W < static_cast<int>(sw) ? g_W : static_cast<int>(sw);
    const int h = g_H < static_cast<int>(sh) ? g_H : static_cast<int>(sh);
    constexpr int kCols = 4, kRows = 3;
    static const uint8_t kPal[kCols * kRows][3] = {
        {255, 0, 0}, {0, 255, 0}, {0, 0, 255}, {255, 255, 0}, {255, 0, 255}, {0, 255, 255},
        {255, 255, 255}, {128, 64, 0}, {0, 128, 64}, {64, 0, 128}, {192, 192, 64}, {32, 32, 32}};
    const GLuint tex = make_solid_tex(8, 8, 255, 128, 0, 255);
    uint8_t* row = static_cast<uint8_t*>(malloc(pitch));
    bool ok = row != nullptr;
    reset_state();
    set_ortho_2d();
    for (int f = 0; ok && f < frames; ++f) {
        glClearColor(0, 0, 0, 1);
        glClear(GL_COLOR_BUFFER_BIT);
        for (int t = 0; t < kCols * kRows; ++t) {
            const uint8_t* c = kPal[(t + f) % (kCols * kRows)];
            const float x0 = static_cast<float>(t % kCols * w / kCols), y0 = static_cast<float>(t / kCols * h / kRows);
            const float x1 = static_cast<float>((t % kCols + 1) * w / kCols), y1 = static_cast<float>((t / kCols + 1) * h / kRows);
            if (t == f % (kCols * kRows)) {
                glEnable(GL_TEXTURE_2D);
                glBindTexture(GL_TEXTURE_2D, tex);
                glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
            }
            glColor3ub(c[0], c[1], c[2]);
            draw_quad(x0, y0, x1, y1);
            glDisable(GL_TEXTURE_2D);
        }
        glSwapBuffers(false);
        glFinish();
        // Tile centres and inset corners; GL rows count from the bottom, scanout rows from the top
        for (int t = 0; ok && t < kCols * kRows; ++t) {
            const bool textured = t == f % (kCols * kRows);
            const uint8_t* c = kPal[(t + f) % (kCols * kRows)];
            const int er = textured ? 255 : c[0], eg = textured ? 128 : c[1], eb = textured ? 0 : c[2];
            const int tx0 = t % kCols * w / kCols, ty0 = t / kCols * h / kRows;
            const int tx1 = (t % kCols + 1) * w / kCols - 1, ty1 = (t / kCols + 1) * h / kRows - 1;
            const int pts[5][2] = {{(tx0 + tx1) / 2, (ty0 + ty1) / 2}, {tx0 + 2, ty0 + 2}, {tx1 - 2, ty0 + 2},
                                   {tx0 + 2, ty1 - 2}, {tx1 - 2, ty1 - 2}};
            for (const auto& p : pts) {
                const int sy = g_H - 1 - p[1];
                if (sy < 0 || sy >= static_cast<int>(sh)) continue;
                if (pread(fd, row, pitch, static_cast<off_t>(sy) * pitch) != static_cast<ssize_t>(pitch)) {
                    printf("[glsuite] scanout frame %d: readback failed at row %d\n", f, sy);
                    ok = false;
                    break;
                }
                const uint8_t* px = row + p[0] * 4; // xrgb8888: b, g, r, x
                if (iabs_val(px[2] - er) > 2 || iabs_val(px[1] - eg) > 2 || iabs_val(px[0] - eb) > 2) {
                    printf("[glsuite] scanout frame %d tile %d @(%d,%d): expected %d %d %d, shown %u %u %u\n", f, t, p[0],
                           sy, er, eg, eb, px[2], px[1], px[0]);
                    ok = false;
                    break;
                }
            }
        }
    }
    // The driver's display address against gpu-srv's shown buffer, where both report them
    const char* shown = strstr(ctl, " shown=");
    const char* scan = strstr(ctl, " scanout=");
    if (ok && shown && scan) {
        char now[1024]{};
        const int nfd = open("/dev/fb0/ctl", O_RDONLY);
        if (nfd >= 0 && read(nfd, now, sizeof(now) - 1) > 0) {
            const uint32_t a = ctl_field(now, " shown=", 0), b = ctl_field(now, " scanout=", 1);
            if (a != b) printf("[glsuite] scanout: display shows %u, gpu-srv shows %u\n", b, a), ok = false;
        }
        if (nfd >= 0) close(nfd);
    }
    free(row);
    glDeleteTextures(1, &tex);
    close(fd);
    return ok;
}

void count(const char* name, bool ok) { ok ? ++g_pass : ++g_fail, printf("[%s] %s\n", ok ? "PASS" : "FAIL", name); }

void run_gl43(const char* only) {
    gl43_tests(count, [](const char* name, const char* why) { ++g_skip, printf("[SKIP] %s: no %s\n", name, why); }, only);
}

int summary() {
    printf("[glsuite] SUMMARY: %d passed, %d failed, %d skipped\n", g_pass, g_fail, g_skip);
    return g_fail == 0 ? 0 : 1;
}

} // namespace

// --gl43 [part of a name]: only the OpenGL 4.3 tests; --precision [batches]: only those of the precision
extern "C" int main(int argc, char** argv) {
    bool present = false, gl43 = false;
    const char* only = nullptr;
    const char* ppm_path = nullptr;
    int precision = 0;
    g_argc = argc, g_argv = argv;
    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--present") == 0) present = true;
        else if (strcmp(argv[i], "--skip") == 0 && i + 1 < argc) ++i;
        else if (strcmp(argv[i], "--gl43") == 0) {
            gl43 = true;
            if (i + 1 < argc && argv[i + 1][0] != '-') only = argv[++i];
        }
        else if (strcmp(argv[i], "--precision") == 0) {
            precision = i + 1 < argc ? atoi(argv[i + 1]) : 0;
            if (precision < 1) precision = 64;
        }
        else if (strcmp(argv[i], "--ppm") == 0 && i + 1 < argc) {
            ppm_path = argv[++i];
        }
    }

    if (!glCreateContext()) {
        printf("[glsuite] glCreateContext failed\n");
        return 1;
    }
    if (present) {
        const bool pok = check_present();
        printf("[glsuite] present=%s\n", pok ? "PASS" : "FAIL");
        const bool sok = check_scanout(24);
        printf("[glsuite] scanout=%s\n", sok ? "PASS" : "FAIL");
        const bool ok = pok && sok;
        glDestroyContext();
        return ok ? 0 : 1;
    }
    g_W = static_cast<int>(glGetWidth());
    g_H = static_cast<int>(glGetHeight());
    const char* renderer = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
    printf("[glsuite] renderer=%s %dx%d\n", renderer ? renderer : "unknown", g_W, g_H);
    if (gl43) {
        run_gl43(only);
        return summary();
    }
    if (precision) {
        precision_tests(count, skipped, precision);
        return summary();
    }

    // =========================================================================
    // Indexed client arrays start at the minimum used vertex. Exercise
    // both index widths, then ensure the following draw resets the offset.
    set_ortho_2d();
    reset_state();
    glClearColor(0, 0, 0, 1);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    {
        static const float pos[] = {20, 20, 80, 20, 20, 80,
                                    100, 20, 160, 20, 100, 80,
                                    180, 20, 240, 20, 180, 80};
        static const uint16_t mid[] = {3, 4, 5}, first[] = {0, 1, 2};
        static const uint32_t last[] = {6, 7, 8};
        glEnableClientState(GL_VERTEX_ARRAY);
        glVertexPointer(2, GL_FLOAT, 0, pos);
        glColor3f(1, 0, 0);
        glDrawElements(GL_TRIANGLES, 3, GL_UNSIGNED_SHORT, mid);
        glColor3f(0, 1, 0);
        glDrawElements(GL_TRIANGLES, 3, GL_UNSIGNED_INT, last);
        glColor3f(0, 0, 1);
        glDrawElements(GL_TRIANGLES, 3, GL_UNSIGNED_SHORT, first);
        glDisableClientState(GL_VERTEX_ARRAY);
        probe_patch("indexed_offset_u16", 110, 30, 255, 0, 0);
        probe_patch("indexed_offset_u32", 190, 30, 0, 255, 0);
        probe_patch("indexed_offset_reset", 30, 30, 0, 0, 255);
    }
    // Write near depth, clear only a non-aligned subrectangle and then
    // draw farther away. Only the cleared pixels should pass GL_LESS.
    glEnable(GL_DEPTH_TEST);
    glColor3f(1, 0, 0);
    draw_quad(260, 20, 400, 140, 0.5f);
    glEnable(GL_SCISSOR_TEST);
    glScissor(283, 43, 79, 61);
    glClear(GL_DEPTH_BUFFER_BIT);
    glDisable(GL_SCISSOR_TEST);
    glColor3f(0, 1, 0);
    draw_quad(260, 20, 400, 140, 0.0f);
    probe_patch("depth_clear_min", 283, 43, 0, 255, 0);
    probe_patch("depth_clear_max", 358, 102, 0, 255, 0);
    probe_patch("depth_keep_left", 279, 50, 255, 0, 0);
    probe_patch("depth_keep_right", 362, 50, 255, 0, 0);
    probe_patch("depth_keep_bottom", 290, 41, 255, 0, 0);
    probe_patch("depth_keep_top", 290, 104, 255, 0, 0);

    // =========================================================================
    // PASS 1: 2D / Core / Texture / Multitexture / Blend / Alpha / Fog / GLSL
    // =========================================================================
    set_ortho_2d();
    reset_state();
    glClearColor(0.15f, 0.20f, 0.30f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    probe_patch("clear_color", 4, 4, 38, 51, 76);

    // --- Row 0 (y=20..100): Primitives, Topologies, Scissor, Cull ---
    // 1. GL_TRIANGLES Gouraud
    glBegin(GL_TRIANGLES);
    glColor3f(1, 0, 0); glVertex2f(20, 20);
    glColor3f(0, 1, 0); glVertex2f(100, 20);
    glColor3f(0, 0, 1); glVertex2f(60, 100);
    glEnd();
    probe_patch("prim_gouraud_tri", 58, 46, 85, 85, 85, 20);

    // 2. GL_TRIANGLE_STRIP
    glBegin(GL_TRIANGLE_STRIP);
    glColor3f(0, 1, 0);
    glVertex2f(120, 20); glVertex2f(120, 100);
    glVertex2f(200, 20); glVertex2f(200, 100);
    glEnd();
    probe_patch("prim_tri_strip", 156, 56, 0, 255, 0);

    // 3. GL_TRIANGLE_FAN
    glBegin(GL_TRIANGLE_FAN);
    glColor3f(1, 1, 0);
    glVertex2f(260, 60);
    glVertex2f(220, 20); glVertex2f(300, 20);
    glVertex2f(300, 100); glVertex2f(220, 100);
    glVertex2f(220, 20);
    glEnd();
    probe_patch("prim_tri_fan", 256, 56, 255, 255, 0);

    // 4. glDrawArrays + glDrawElements (uint16)
    {
        static const float v_pos[4 * 2] = {320, 20, 400, 20, 400, 100, 320, 100};
        static const uint8_t v_col[4 * 4] = {
            255, 128, 0, 255,  255, 128, 0, 255,
            255, 128, 0, 255,  255, 128, 0, 255
        };
        static const uint16_t idx[6] = {0, 1, 2, 0, 2, 3};
        glEnableClientState(GL_VERTEX_ARRAY);
        glEnableClientState(GL_COLOR_ARRAY);
        glVertexPointer(2, GL_FLOAT, 0, v_pos);
        glColorPointer(4, GL_UNSIGNED_BYTE, 0, v_col);
        glDrawElements(GL_TRIANGLES, 6, GL_UNSIGNED_SHORT, idx);
        glDisableClientState(GL_VERTEX_ARRAY);
        glDisableClientState(GL_COLOR_ARRAY);
    }
    probe_patch("draw_elements_u16", 356, 56, 255, 128, 0);

    // 5. Scissor inside & outside
    glEnable(GL_SCISSOR_TEST);
    glScissor(440, 40, 40, 40);
    glColor3f(0, 1, 1);
    draw_quad(420, 20, 500, 100);
    glDisable(GL_SCISSOR_TEST);
    probe_patch("scissor_in",  456, 56, 0, 255, 255);
    probe_patch("scissor_out", 424, 24, 38, 51, 76);

    // 6. Culling: CCW front visible, CW back culled; then reverse with GL_FRONT
    glEnable(GL_CULL_FACE);
    glFrontFace(GL_CCW);
    glCullFace(GL_BACK);
    glColor3f(0, 1, 0);
    glBegin(GL_TRIANGLES);
    glVertex2f(520, 20); glVertex2f(600, 20); glVertex2f(560, 100); // CCW -> kept
    glEnd();
    glColor3f(1, 0, 0);
    glBegin(GL_TRIANGLES);
    glVertex2f(520, 20); glVertex2f(560, 100); glVertex2f(600, 20); // CW -> culled
    glEnd();
    probe_patch("cull_back_ccw", 556, 48, 0, 255, 0);

    glCullFace(GL_FRONT);
    glColor3f(1, 0, 1);
    glBegin(GL_TRIANGLES);
    glVertex2f(620, 20); glVertex2f(660, 100); glVertex2f(700, 20); // CW -> kept
    glEnd();
    glColor3f(1, 0, 0);
    glBegin(GL_TRIANGLES);
    glVertex2f(620, 20); glVertex2f(700, 20); glVertex2f(660, 100); // CCW -> culled
    glEnd();
    glDisable(GL_CULL_FACE);
    probe_patch("cull_front_cw", 656, 48, 255, 0, 255);

    // 7. ColorSum (specular addition)
    glEnable(GL_COLOR_SUM);
    glColor3f(0.5f, 0.0f, 0.0f);
    glSecondaryColor3f(0.0f, 0.5f, 0.5f);
    draw_quad(720, 20, 800, 100);
    glSecondaryColor3f(0.0f, 0.0f, 0.0f);
    glDisable(GL_COLOR_SUM);
    probe_patch("color_sum_spec", 756, 56, 128, 128, 128);

    // --- Row 1 (y=120..200): Texture Formats, Narrow Widths, Wrap, Filter, TexEnv ---
    GLuint tex_gray = make_solid_tex(16, 16, 128, 128, 128, 255);
    GLuint tex_red  = make_solid_tex(16, 16, 255, 0, 0, 255);
    GLuint tex_narrow8 = make_solid_tex(8, 8, 40, 200, 120, 255);

    // 2x2 quad-color texture for wrap/filter tests: (0,0)=R, (1,0)=G, (0,1)=B, (1,1)=W
    GLuint tex_2x2 = 0;
    glGenTextures(1, &tex_2x2);
    glBindTexture(GL_TEXTURE_2D, tex_2x2);
    static const uint8_t px2x2[4 * 4] = {
        255, 0, 0, 255,    0, 255, 0, 255,
        0, 0, 255, 255,    255, 255, 255, 255
    };
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, px2x2);

    // 16-bit textures: RGB565, RGBA4, RGB5_A1
    GLuint tex_565 = 0, tex_4444 = 0, tex_5551 = 0;
    static uint16_t b565[16 * 16], b4444[16 * 16], b5551[16 * 16];
    for (int i = 0; i < 256; ++i) {
        b565[i]  = 0x07FFu; // R=0, G=63, B=31 -> cyan
        b4444[i] = 0xF0F8u; // R=15, G=0, B=15, A=8 -> half-alpha magenta
        b5551[i] = 0xF83Fu; // R=31, G=1, B=31, A=1 -> magenta opaque
    }
    glGenTextures(1, &tex_565);
    glBindTexture(GL_TEXTURE_2D, tex_565);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, 16, 16, 0, GL_RGB, GL_UNSIGNED_SHORT_5_6_5, b565);

    glGenTextures(1, &tex_4444);
    glBindTexture(GL_TEXTURE_2D, tex_4444);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA4, 16, 16, 0, GL_RGBA, GL_UNSIGNED_SHORT_4_4_4_4, b4444);

    glGenTextures(1, &tex_5551);
    glBindTexture(GL_TEXTURE_2D, tex_5551);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB5_A1, 16, 16, 0, GL_RGBA, GL_UNSIGNED_SHORT_5_5_5_1, b5551);

    // 8. Narrow 8x8 RGBA8 texture (exercises <64B row pitch repacking!)
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, tex_narrow8);
    glColor4f(1, 1, 1, 1);
    draw_quad(20, 120, 100, 200);
    probe_patch("tex_narrow_8x8", 56, 156, 40, 200, 120);

    // 9. RGB565
    glBindTexture(GL_TEXTURE_2D, tex_565);
    draw_quad(120, 120, 200, 200);
    probe_patch("tex_rgb565", 156, 156, 0, 255, 255);

    // 10. RGBA4 blended over green
    glDisable(GL_TEXTURE_2D);
    glColor4f(0, 1, 0, 1);
    draw_quad(220, 120, 300, 200);
    glEnable(GL_TEXTURE_2D);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glBindTexture(GL_TEXTURE_2D, tex_4444);
    glColor4f(1, 1, 1, 1);
    draw_quad(220, 120, 300, 200);
    glDisable(GL_BLEND);
    probe_patch("tex_rgba4_blend", 256, 156, 136, 119, 136, 20);

    // 11. TexEnv MODULATE, ADD, RGB_SCALE=2.0
    glBindTexture(GL_TEXTURE_2D, tex_gray);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glColor4f(1.0f, 0.5f, 0.0f, 1.0f);
    draw_quad(320, 120, 400, 200);
    probe_patch("texenv_modulate", 356, 156, 128, 64, 0);

    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_ADD);
    glColor4f(0.25f, 0.5f, 0.0f, 1.0f);
    draw_quad(420, 120, 500, 200);
    probe_patch("texenv_add", 456, 156, 192, 255, 128);

    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_COMBINE);
    glTexEnvi(GL_TEXTURE_ENV, GL_COMBINE_RGB, GL_MODULATE);
    glTexEnvf(GL_TEXTURE_ENV, GL_RGB_SCALE, 2.0f);
    glColor4f(1, 1, 1, 1);
    draw_quad(520, 120, 600, 200);
    probe_patch("texenv_mod2x", 556, 156, 255, 255, 255);
    glTexEnvf(GL_TEXTURE_ENV, GL_RGB_SCALE, 1.0f);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);

    // 12. Wrap REPEAT (large UV 150..151) & CLAMP_TO_EDGE (UV 0..2 -> right half clamped to green/white)
    glBindTexture(GL_TEXTURE_2D, tex_2x2);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    draw_quad(620, 120, 700, 200, 0.0f, 150.0f, 150.0f, 151.0f, 151.0f);
    probe_patch("tex_wrap_repeat_lo", 636, 136, 255, 0, 0);
    probe_patch("tex_wrap_repeat_hi", 676, 176, 255, 255, 255);

    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    draw_quad(720, 120, 800, 200, 0.0f, 0.0f, 0.0f, 2.0f, 2.0f);
    probe_patch("tex_wrap_clamp", 776, 176, 255, 255, 255);

    // 13. GL_LINEAR filtering at center (u=0.5, v=0.5) of 2x2 R/G/B/W -> avg (128,128,128)
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    draw_quad(820, 120, 900, 200, 0.0f, 0.5f, 0.5f, 0.5f, 0.5f);
    probe_patch("tex_filter_linear", 856, 156, 128, 128, 128, 24);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);

    // --- Row 2 (y=220..300): Multitexture (Quake lightmap modes!) ---
    GLuint tex_blue_half = make_solid_tex(16, 16, 0, 0, 128, 255);
    GLuint tex_decal_half = make_solid_tex(16, 16, 0, 255, 0, 128);

    auto draw_multitex_quad = [](float x0, float y0, float x1, float y1) {
        glBegin(GL_QUADS);
        glMultiTexCoord2f(GL_TEXTURE0, 0, 0); glMultiTexCoord2f(GL_TEXTURE1, 0, 0); glVertex2f(x0, y0);
        glMultiTexCoord2f(GL_TEXTURE0, 1, 0); glMultiTexCoord2f(GL_TEXTURE1, 1, 0); glVertex2f(x1, y0);
        glMultiTexCoord2f(GL_TEXTURE0, 1, 1); glMultiTexCoord2f(GL_TEXTURE1, 1, 1); glVertex2f(x1, y1);
        glMultiTexCoord2f(GL_TEXTURE0, 0, 1); glMultiTexCoord2f(GL_TEXTURE1, 0, 1); glVertex2f(x0, y1);
        glEnd();
    };

    // 14. Multitex MODULATE + MODULATE: red (255,0,0) * gray (128,128,128) = (128,0,0)
    glActiveTexture(GL_TEXTURE0); glEnable(GL_TEXTURE_2D); glBindTexture(GL_TEXTURE_2D, tex_red);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glActiveTexture(GL_TEXTURE1); glEnable(GL_TEXTURE_2D); glBindTexture(GL_TEXTURE_2D, tex_gray);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glTexEnvf(GL_TEXTURE_ENV, GL_RGB_SCALE, 1.0f);
    glColor4f(1, 1, 1, 1);
    draw_multitex_quad(20, 220, 100, 300);
    probe_patch("mtex_mod_mod", 56, 256, 128, 0, 0);

    // 15. Multitex MODULATE + MODULATE 2X (Quake lightmap!): red * gray * 2 = (255,0,0)
    glActiveTexture(GL_TEXTURE1);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_COMBINE);
    glTexEnvi(GL_TEXTURE_ENV, GL_COMBINE_RGB, GL_MODULATE);
    glTexEnvf(GL_TEXTURE_ENV, GL_RGB_SCALE, 2.0f);
    draw_multitex_quad(120, 220, 200, 300);
    probe_patch("mtex_quake_lm2x", 156, 256, 255, 0, 0);

    // 16. Multitex MODULATE + ADD: red (255,0,0) + blue_half (0,0,128) = (255,0,128)
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, tex_blue_half);
    glTexEnvf(GL_TEXTURE_ENV, GL_RGB_SCALE, 1.0f);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_ADD);
    draw_multitex_quad(220, 220, 300, 300);
    probe_patch("mtex_add", 256, 256, 255, 0, 128);

    // 17. Multitex MODULATE + DECAL: red (255,0,0) decal green@50% = (128,128,0)
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, tex_decal_half);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_DECAL);
    draw_multitex_quad(320, 220, 400, 300);
    probe_patch("mtex_decal", 356, 256, 128, 128, 0, 18);

    glActiveTexture(GL_TEXTURE1); glDisable(GL_TEXTURE_2D);
    glActiveTexture(GL_TEXTURE0); glDisable(GL_TEXTURE_2D);

    // --- Row 2 right & Row 3 (y=220..300, y=320..400): ALL 6 Blend Modes (4x2 multi-pixel!) ---
    // 18. Alpha blend (SRC_ALPHA, ONE_MINUS_SRC_ALPHA) solid
    glColor4f(1, 0, 0, 1); draw_quad(420, 220, 500, 300);
    glEnable(GL_BLEND); glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glColor4f(0, 1, 1, 0.5f); draw_quad(420, 220, 500, 300);
    glDisable(GL_BLEND);
    probe_patch("blend_alpha_solid", 456, 256, 128, 128, 128);

    // 19. Additive blend (ONE, ONE)
    glColor4f(0.4f, 0.2f, 0.0f, 1.0f); draw_quad(520, 220, 600, 300);
    glEnable(GL_BLEND); glBlendFunc(GL_ONE, GL_ONE);
    glColor4f(0.2f, 0.4f, 0.6f, 1.0f); draw_quad(520, 220, 600, 300);
    glDisable(GL_BLEND);
    probe_patch("blend_additive", 556, 256, 153, 153, 153);

    // 20. Multiply blend (DST_COLOR, ZERO)
    glColor4f(0.5f, 1.0f, 0.5f, 1.0f); draw_quad(620, 220, 700, 300);
    glEnable(GL_BLEND); glBlendFunc(GL_DST_COLOR, GL_ZERO);
    glColor4f(0.5f, 0.5f, 1.0f, 1.0f); draw_quad(620, 220, 700, 300);
    glDisable(GL_BLEND);
    probe_patch("blend_mul", 656, 256, 64, 128, 128);

    // 21. 2x Multiply blend (DST_COLOR, SRC_COLOR) - Quake 2-pass lightmap!
    glColor4f(0.5f, 0.5f, 0.5f, 1.0f); draw_quad(720, 220, 800, 300);
    glEnable(GL_BLEND); glBlendFunc(GL_DST_COLOR, GL_SRC_COLOR);
    glColor4f(0.5f, 0.5f, 0.5f, 1.0f); draw_quad(720, 220, 800, 300);
    glDisable(GL_BLEND);
    probe_patch("blend_mul2x", 756, 256, 128, 128, 128);

    // 22. Alpha test (GL_GREATER vs GL_LESS)
    glColor4f(0, 0, 1, 1); draw_quad(820, 220, 900, 300);
    glEnable(GL_ALPHA_TEST);
    glAlphaFunc(GL_GREATER, 0.5f);
    glColor4f(1, 0, 0, 0.2f); draw_quad(820, 220, 860, 300); // rejected
    glColor4f(1, 1, 0, 0.8f); draw_quad(860, 220, 900, 300); // passed
    glDisable(GL_ALPHA_TEST);
    probe_patch("alpha_test_rej",  836, 256, 0, 0, 255);
    probe_patch("alpha_test_pass", 876, 256, 255, 255, 0);

    // --- Row 3 (y=320..420): Depth Compare Ops, DepthMask, Intersecting Quads, FBO, GLSL ---
    glEnable(GL_DEPTH_TEST); glDepthMask(GL_TRUE);

    // 23. Depth LESS + LEQUAL + GREATER + DepthMask(FALSE)
    glDepthFunc(GL_LESS);
    glColor3f(1, 0, 0); draw_quad(20, 320, 100, 420, 0.0f);  // z=0.5
    glColor3f(0, 1, 0); draw_quad(20, 320, 100, 420, 0.4f);  // z=0.3 (closer -> wins)
    probe_patch("depth_less_win", 56, 366, 0, 255, 0);

    glDepthMask(GL_FALSE);
    glColor3f(0, 0, 1); draw_quad(20, 320, 100, 420, 0.6f);  // z=0.2 (closer, no Z write -> blue)
    glDepthMask(GL_TRUE);
    glColor3f(1, 1, 0); draw_quad(20, 320, 100, 420, 0.5f);  // z=0.25 (<0.3 since blue didn't write Z! -> yellow)
    probe_patch("depth_mask_false", 56, 366, 255, 255, 0);

    // 24. Intersecting 3D quads (check top, mid, bottom on both left & right!)
    glDepthFunc(GL_LESS);
    glColor3f(1, 0.2f, 0.2f);
    glBegin(GL_QUADS);
    glVertex3f(120, 320,  0.3f); glVertex3f(280, 320, -0.3f);
    glVertex3f(280, 420, -0.3f); glVertex3f(120, 420,  0.3f);
    glEnd();
    glColor3f(0.2f, 1, 0.2f);
    glBegin(GL_QUADS);
    glVertex3f(120, 320, -0.3f); glVertex3f(280, 320,  0.3f);
    glVertex3f(280, 420,  0.3f); glVertex3f(120, 420, -0.3f);
    glEnd();
    probe_patch("depth_xsect_l_bot", 150, 336, 255, 51, 51);
    probe_patch("depth_xsect_l_top", 150, 400, 255, 51, 51);
    probe_patch("depth_xsect_r_bot", 240, 336, 51, 255, 51);
    probe_patch("depth_xsect_r_top", 240, 400, 51, 255, 51);
    glDisable(GL_DEPTH_TEST);

    // 25. FBO Render-to-Texture
    {
        GLuint fbo_tex = 0, fbo = 0;
        glGenTextures(1, &fbo_tex);
        glBindTexture(GL_TEXTURE_2D, fbo_tex);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 64, 64, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
        glGenFramebuffers(1, &fbo);
        glBindFramebuffer(GL_FRAMEBUFFER, fbo);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, fbo_tex, 0);
        if (glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE) {
            glViewport(0, 0, 64, 64);
            glMatrixMode(GL_PROJECTION); glLoadIdentity(); glOrtho(0, 64, 0, 64, -1, 1);
            glMatrixMode(GL_MODELVIEW); glLoadIdentity();
            glClearColor(0, 0, 0, 1); glClear(GL_COLOR_BUFFER_BIT);
            glColor3f(1, 1, 0); draw_quad(0, 0, 64, 64);
        }
        glBindFramebuffer(GL_FRAMEBUFFER, 0);
        set_ortho_2d();
        glEnable(GL_TEXTURE_2D); glBindTexture(GL_TEXTURE_2D, fbo_tex);
        glColor3f(1, 1, 1); draw_quad(300, 320, 380, 420);
        glDisable(GL_TEXTURE_2D);
        glDeleteFramebuffers(1, &fbo);
        probe_patch("fbo_rtt", 336, 366, 255, 255, 0);
    }

    // 26. GLSL 1.20 Fragment Shader (RGB invert when GL 2.0+ pipe is advertised)
    {
        const char* ver = reinterpret_cast<const char*>(glGetString(GL_VERSION));
        const bool has_gl2 = (ver && ver[0] >= '2');
        if (has_gl2) {
            const char* fs_src = "void main() { gl_FragColor = 1.0 - gl_Color; }\n";
            GLuint fs = glCreateShader(GL_FRAGMENT_SHADER);
            glShaderSource(fs, 1, &fs_src, nullptr);
            glCompileShader(fs);
            GLuint prog = glCreateProgram();
            glAttachShader(prog, fs);
            glLinkProgram(prog);
            glUseProgram(prog);
            glColor4f(1, 0, 0, 1);
            draw_quad(400, 320, 480, 420);
            glUseProgram(0);
            glDeleteProgram(prog);
            glDeleteShader(fs);
            probe_patch("glsl_fs_invert", 436, 366, 0, 255, 255);

            auto make_prog = [](const char* vs_s, const char* fs_s) -> GLuint {
                GLuint p = glCreateProgram();
                if (vs_s) {
                    GLuint vs = glCreateShader(GL_VERTEX_SHADER);
                    glShaderSource(vs, 1, &vs_s, nullptr);
                    glCompileShader(vs);
                    glAttachShader(p, vs);
                    glDeleteShader(vs);
                }
                if (fs_s) {
                    GLuint fs = glCreateShader(GL_FRAGMENT_SHADER);
                    glShaderSource(fs, 1, &fs_s, nullptr);
                    glCompileShader(fs);
                    glAttachShader(p, fs);
                    glDeleteShader(fs);
                }
                glLinkProgram(p);
                return p;
            };

            // A program change drains immediate vertices before a deleted
            // current program can go away. Both draws can share one stream.
            {
                const char* vs = "void main() { gl_Position = gl_ModelViewProjectionMatrix * gl_Vertex; }";
                const GLuint red = make_prog(vs, "void main() { gl_FragColor = vec4(1., 0., 0., 1.); }");
                const GLuint green = make_prog(vs, "void main() { gl_FragColor = vec4(0., 1., 0., 1.); }");
                auto triangle = [](float x) {
                    glBegin(GL_TRIANGLES);
                    glVertex2f(x, 320), glVertex2f(x + 32, 320), glVertex2f(x, 352);
                    glEnd();
                };
                glUseProgram(red);
                triangle(400);
                glDeleteProgram(red);
                glUseProgram(green);
                triangle(440);
                glUseProgram(0);
                glDeleteProgram(green);
                probe_patch("program_switch_old", 406, 326, 255, 0, 0);
                probe_patch("program_switch_new", 446, 326, 0, 255, 0);
            }

            // 26b. GLSL uniform + VS/FS varying
            {
                const char* vs_s =
                    "varying vec4 v_c;\n"
                    "void main() { gl_Position = gl_ModelViewProjectionMatrix * gl_Vertex; v_c = gl_Color; }\n";
                const char* fs_s =
                    "uniform vec4 u_tint; varying vec4 v_c;\n"
                    "void main() { gl_FragColor = v_c * u_tint; }\n";
                GLuint p = make_prog(vs_s, fs_s);
                glUseProgram(p);
                GLint loc = glGetUniformLocation(p, "u_tint");
                if (loc >= 0) glUniform4f(loc, 0.5f, 1.0f, 0.25f, 1.0f);
                glColor4f(1.0f, 0.5f, 1.0f, 1.0f);
                draw_quad(500, 320, 580, 420);
                glUseProgram(0);
                glDeleteProgram(p);
                probe_patch("glsl_uniform_tint", 536, 366, 128, 128, 64);
            }

            // 26c. GLSL texture2D sampling
            {
                GLuint t = 0;
                glGenTextures(1, &t);
                glBindTexture(GL_TEXTURE_2D, t);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
                static uint8_t px[16 * 16 * 4];
                for (int i = 0; i < 16 * 16; ++i) {
                    px[i * 4 + 0] = 200; px[i * 4 + 1] = 200; px[i * 4 + 2] = 100; px[i * 4 + 3] = 255;
                }
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 16, 16, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
                const char* vs_s =
                    "varying vec2 v_uv;\n"
                    "void main() { gl_Position = gl_ModelViewProjectionMatrix * gl_Vertex; v_uv = gl_MultiTexCoord0.xy; }\n";
                const char* fs_s =
                    "uniform sampler2D u_tex; varying vec2 v_uv;\n"
                    "void main() { gl_FragColor = texture2D(u_tex, v_uv) * vec4(1.0, 0.5, 1.0, 1.0); }\n";
                GLuint p = make_prog(vs_s, fs_s);
                glUseProgram(p);
                GLint loc = glGetUniformLocation(p, "u_tex");
                if (loc >= 0) glUniform1i(loc, 0);
                draw_quad(600, 320, 680, 420);
                glUseProgram(0);
                glDeleteProgram(p);
                glDeleteTextures(1, &t);
                probe_patch("glsl_tex_sample", 636, 366, 200, 100, 100);

                // 8x8 texels: a narrow row pitch drivers may leave to the software pipeline
                glGenTextures(1, &t);
                glBindTexture(GL_TEXTURE_2D, t);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
                for (int i = 0; i < 8 * 8; ++i) {
                    px[i * 4 + 0] = 40; px[i * 4 + 1] = 200; px[i * 4 + 2] = 120; px[i * 4 + 3] = 255;
                }
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 8, 8, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
                p = make_prog(vs_s, fs_s);
                glUseProgram(p);
                loc = glGetUniformLocation(p, "u_tex");
                if (loc >= 0) glUniform1i(loc, 0);
                draw_quad(600, 320, 680, 420);
                glUseProgram(0);
                glDeleteProgram(p);
                glDeleteTextures(1, &t);
                probe_patch("glsl_tex_narrow", 636, 366, 40, 100, 120);

                // Vary both coordinates to exercise row pitch and component order.
                const uint8_t texels[] = {255, 0, 0, 255, 0, 255, 0, 255,
                                          0, 0, 255, 255, 255, 255, 255, 255};
                glGenTextures(1, &t);
                glBindTexture(GL_TEXTURE_2D, t);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, texels);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
                p = make_prog(vs_s, "uniform sampler2D s; varying vec2 v_uv;\n"
                                    "void main() { gl_FragColor = texture2D(s, v_uv); }\n");
                glUseProgram(p);
                draw_quad(600, 320, 680, 420);
                probe_patch("glsl_nearest_00", 618, 344, 255, 0, 0, 1);
                probe_patch("glsl_nearest_10", 658, 344, 0, 255, 0, 1);
                probe_patch("glsl_nearest_01", 618, 394, 0, 0, 255, 1);
                probe_patch("glsl_nearest_11", 658, 394, 255, 255, 255, 1);
                draw_quad(600, 320, 680, 420, 0, 1.25f, -0.25f, 1.25f, -0.25f);
                probe_patch("glsl_nearest_repeat", 636, 366, 0, 0, 255, 1);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                draw_quad(600, 320, 680, 420, 0, 1.25f, -0.25f, 1.25f, -0.25f);
                probe_patch("glsl_nearest_clamp", 636, 366, 0, 255, 0, 1);
                // The right vertex has w=4. At 65% of the projected width
                // the interpolated u is about 0.32, still in the left texel.
                glBegin(GL_TRIANGLES);
                glTexCoord2f(0, 0.25f); glVertex4f(600, 320, 0, 1);
                glTexCoord2f(1, 0.25f); glVertex4f(2720, 1280, 0, 4);
                glTexCoord2f(0, 0.25f); glVertex4f(600, 420, 0, 1);
                glEnd();
                probe_patch("glsl_perspective_uv", 650, 330, 255, 0, 0, 1);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                draw_quad(600, 320, 680, 420, 0, 0.5f, 0.5f, 0.5f, 0.5f);
                probe_patch("glsl_bilinear_center", 636, 366, 128, 128, 128, 1);
                glUseProgram(0);
                glDeleteProgram(p);
                glDeleteTextures(1, &t);
            }

            // 26d. GLSL discard + varying UV
            {
                glColor4f(0.0f, 0.0f, 0.784f, 1.0f);
                draw_quad(700, 320, 780, 420);
                const char* vs_s =
                    "varying vec2 v_uv;\n"
                    "void main() { gl_Position = gl_ModelViewProjectionMatrix * gl_Vertex; v_uv = gl_MultiTexCoord0.xy; }\n";
                const char* fs_s =
                    "varying vec2 v_uv;\n"
                    "void main() { if (v_uv.x < 0.5) discard; gl_FragColor = vec4(1.0, 0.5, 0.0, 1.0); }\n";
                GLuint p = make_prog(vs_s, fs_s);
                glUseProgram(p);
                draw_quad(700, 320, 780, 420);
                glUseProgram(0);
                glDeleteProgram(p);
                probe_patch("glsl_discard_bg", 718, 366, 0, 0, 200);
                probe_patch("glsl_discard_fg", 758, 366, 255, 128, 0);
            }

            // 26e. GLSL structured loop + break + if/else
            {
                const char* vs_s =
                    "void main() { gl_Position = gl_ModelViewProjectionMatrix * gl_Vertex; }\n";
                const char* fs_s =
                    "void main() {\n"
                    "  float acc = 0.0;\n"
                    "  for (int i = 0; i < 4; ++i) { acc += 0.2; if (acc > 0.55) break; }\n"
                    "  float g = (acc > 0.5) ? 0.8 : 0.1;\n"
                    "  gl_FragColor = vec4(acc, g, 0.2, 1.0);\n"
                    "}\n";
                GLuint p = make_prog(vs_s, fs_s);
                glUseProgram(p);
                draw_quad(800, 320, 880, 420);
                glUseProgram(0);
                glDeleteProgram(p);
                probe_patch("glsl_loop_branch", 836, 366, 153, 204, 51);
            }
        } else {
            glColor4f(0, 1, 1, 1);
            draw_quad(400, 320, 480, 420);
            probe_patch("glsl_fs_skip_gl15", 436, 366, 0, 255, 255);
        }
    }

    // 27. 3D Perspective UV accuracy + Near-Plane Clipping (CRITICAL for Quake!)
    // Render into bottom half (y=460..740) using glFrustum
    {
        // 27a. Perspective-correct UV test on a strongly foreshortened horizontal floor quad
        // Left half of bottom region: viewport (20, 460, 460, 280)
        glViewport(20, 460, 460, 280);
        glMatrixMode(GL_PROJECTION); glLoadIdentity();
        glFrustum(-1.0, 1.0, -1.0, 1.0, 1.0, 20.0);
        glMatrixMode(GL_MODELVIEW); glLoadIdentity();
        glEnable(GL_DEPTH_TEST); glDepthMask(GL_TRUE); glDepthFunc(GL_LESS);

        // 2x1 texture: left half (u < 0.5) = RED, right half (u >= 0.5) = GREEN
        GLuint tex_split = 0;
        static const uint8_t split_px[2 * 4] = {255, 0, 0, 255,  0, 255, 0, 255};
        glGenTextures(1, &tex_split);
        glBindTexture(GL_TEXTURE_2D, tex_split);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 2, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, split_px);

        // Quad receding in Z from z=-2 (u=0, red) to z=-10 (u=1, green).
        // At screen center (ndc_x=0):
        //   - Perspective-correct u = (0/2 + 1/10) / (1/2 + 1/10) = 0.1 / 0.6 = 0.167 < 0.5 -> MUST BE RED!
        //   - Affine (broken!) u = 0.50 -> would be GREEN on the right of center!
        // Specifically at ndc_x = +0.2 (x = 20 + 460*0.6 = 296):
        //   alpha = 0.6, persp u = (0.6/10) / (0.4/2 + 0.6/10) = 0.06 / 0.26 = 0.231 < 0.5 -> RED!
        //   affine u = 0.6 > 0.5 -> GREEN!
        glEnable(GL_TEXTURE_2D);
        glBindTexture(GL_TEXTURE_2D, tex_split);
        glColor4f(1, 1, 1, 1);
        glBegin(GL_QUADS);
        glTexCoord2f(0, 0); glVertex3f(-2.0f, -1.5f, -2.0f);
        glTexCoord2f(1, 0); glVertex3f(10.0f, -7.5f, -10.0f);
        glTexCoord2f(1, 1); glVertex3f(10.0f,  7.5f, -10.0f);
        glTexCoord2f(0, 1); glVertex3f(-2.0f,  1.5f, -2.0f);
        glEnd();
        glDisable(GL_TEXTURE_2D);
        probe_patch("persp_uv_correct", 296, 598, 255, 0, 0);

        // 27b. Near-plane clipping test (quad straddling z=-near=-1.0 from z=+0.5 behind eye to z=-4.0!)
        // Right half of bottom region: viewport (520, 460, 460, 280)
        glViewport(520, 460, 460, 280);
        glColor4f(0.2f, 0.8f, 1.0f, 1.0f);
        glBegin(GL_QUADS);
        glVertex3f(-2.0f, -1.0f,  0.5f); // behind near plane (z > -1)!
        glVertex3f( 2.0f, -1.0f,  0.5f); // behind near plane!
        glVertex3f( 2.0f,  1.0f, -4.0f); // in front of near plane
        glVertex3f(-2.0f,  1.0f, -4.0f); // in front of near plane
        glEnd();
        // Center of viewport (520 + 230 = 750, 460 + 140 = 600) MUST be covered by clipped quad!
        probe_patch("near_plane_clip_mid", 748, 598, 51, 204, 255);
        // Bottom-center inside clipped edge (z=-1 -> y=-0.333 -> screen_y=553; probe at y=566)
        probe_patch("near_plane_clip_near", 748, 566, 51, 204, 255);

        glDisable(GL_DEPTH_TEST);
    }

    if (ppm_path) save_ppm(ppm_path, 2);

    // =========================================================================
    // PASS 2: Full-screen Stencil Mask Test (separate pass so it doesn't clobber PPM)
    // =========================================================================
    set_ortho_2d();
    reset_state();
    glClearColor(0, 0, 0, 1);
    glClearStencil(0);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
    glEnable(GL_STENCIL_TEST);
    glStencilFunc(GL_ALWAYS, 1, 0xFFu);
    glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);
    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
    draw_quad(256, 192, 768, 576);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
    glStencilFunc(GL_EQUAL, 1, 0xFFu);
    glStencilOp(GL_KEEP, GL_KEEP, GL_KEEP);
    glColor3f(0, 1, 0);
    draw_quad(0, 0, static_cast<float>(g_W), static_cast<float>(g_H));
    glStencilFunc(GL_NOTEQUAL, 1, 0xFFu);
    glColor3f(0, 0, 1);
    draw_quad(0, 0, static_cast<float>(g_W), static_cast<float>(g_H));
    glDisable(GL_STENCIL_TEST);
    probe_patch("stencil_eq_in",   512, 384, 0, 255, 0);
    probe_patch("stencil_neq_out",  16,  16, 0, 0, 255);

    // =========================================================================
    // PASS 3: 3D Quake-style Frustum Clipping (Left/Right/Near + w<0),
    //         Clipped Multitexture (DECAL sky + MOD2X lightmap), Right-Edge FB
    // =========================================================================
    reset_state();
    glViewport(0, 0, g_W, g_H);
    glClearColor(0.5f, 0.5f, 0.5f, 1.0f); // Quake's gray clear color!
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    // 3a. 2D right-edge framebuffer coverage (x=960..1020)
    set_ortho_2d();
    glColor3f(0.2f, 0.9f, 0.3f);
    draw_quad(950, 20, 1024, 120);
    probe_patch("right_edge_2d", 1004, 68, 51, 230, 76);

    // 3b. 3D Frustum: Left wall & Right wall straddling Near (z=+3 behind eye to z=-8) + Left/Right planes
    glViewport(0, 0, 1024, 768); // the probes below assume this layout at any screen size
    glMatrixMode(GL_PROJECTION); glLoadIdentity();
    glFrustum(-1.0, 1.0, -0.75, 0.75, 1.0, 100.0);
    glMatrixMode(GL_MODELVIEW); glLoadIdentity();
    glEnable(GL_DEPTH_TEST); glDepthMask(GL_TRUE); glDepthFunc(GL_LESS);
    glEnable(GL_CULL_FACE); glFrontFace(GL_CCW); glCullFace(GL_BACK);

    // Left wall (x = -2, inward-facing normal = +X -> CCW when viewed from x=0)
    glColor3f(0.0f, 0.6f, 1.0f);
    glBegin(GL_POLYGON);
    glVertex3f(-2.0f, -1.5f,  3.0f);
    glVertex3f(-2.0f, -1.5f, -8.0f);
    glVertex3f(-2.0f,  1.5f, -8.0f);
    glVertex3f(-2.0f,  1.5f,  3.0f);
    glEnd();

    // Right wall (x = +2, inward-facing normal = -X -> CCW when viewed from x=0)
    glColor3f(1.0f, 0.5f, 0.0f);
    glBegin(GL_POLYGON);
    glVertex3f( 2.0f, -1.5f, -8.0f);
    glVertex3f( 2.0f, -1.5f,  3.0f);
    glVertex3f( 2.0f,  1.5f,  3.0f);
    glVertex3f( 2.0f,  1.5f, -8.0f);
    glEnd();

    probe_patch("clip_left_wall_near",   40, 384,   0, 153, 255);
    probe_patch("clip_left_wall_mid",   200, 384,   0, 153, 255);
    probe_patch("clip_right_wall_mid",  820, 384, 255, 128,   0);
    probe_patch("clip_right_wall_near", 980, 384, 255, 128,   0);

    // 3c. Clipped Multitexture DECAL (Quake sky: opaque blue TEX0 + cutout red/transparent TEX1)
    GLuint tex_sky_base = make_solid_tex(64, 64, 30, 30, 180, 255);
    GLuint tex_sky_cloud = 0;
    {
        static uint8_t cld[64 * 64 * 4];
        for (int y = 0; y < 64; ++y) {
            for (int x = 0; x < 64; ++x) {
                bool cloud = (x < 32);
                int idx = (y * 64 + x) * 4;
                cld[idx + 0] = cloud ? 220 : 0;
                cld[idx + 1] = cloud ? 40  : 0;
                cld[idx + 2] = cloud ? 60  : 0;
                cld[idx + 3] = cloud ? 255 : 0;
            }
        }
        glGenTextures(1, &tex_sky_cloud);
        glBindTexture(GL_TEXTURE_2D, tex_sky_cloud);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 64, 64, 0, GL_RGBA, GL_UNSIGNED_BYTE, cld);
    }
    glDisable(GL_CULL_FACE);
    glActiveTexture(GL_TEXTURE0); glEnable(GL_TEXTURE_2D); glBindTexture(GL_TEXTURE_2D, tex_sky_base);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    glActiveTexture(GL_TEXTURE1); glEnable(GL_TEXTURE_2D); glBindTexture(GL_TEXTURE_2D, tex_sky_cloud);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_DECAL);
    glColor4f(1, 1, 1, 1);
    // Straddles top + near planes (y=+1.2, z=+2 to z=-8) so it MUST go through the clipped multitex path!
    glBegin(GL_QUADS);
    glMultiTexCoord2f(GL_TEXTURE0, 0, 0); glMultiTexCoord2f(GL_TEXTURE1, 0, 0); glVertex3f(-4.0f, 1.2f,  2.0f);
    glMultiTexCoord2f(GL_TEXTURE0, 1, 0); glMultiTexCoord2f(GL_TEXTURE1, 1, 0); glVertex3f( 4.0f, 1.2f,  2.0f);
    glMultiTexCoord2f(GL_TEXTURE0, 1, 1); glMultiTexCoord2f(GL_TEXTURE1, 1, 1); glVertex3f( 4.0f, 1.2f, -8.0f);
    glMultiTexCoord2f(GL_TEXTURE0, 0, 1); glMultiTexCoord2f(GL_TEXTURE1, 0, 1); glVertex3f(-4.0f, 1.2f, -8.0f);
    glEnd();
    // Left half (u<0.5): cloud (220,40,60); Right half (u>=0.5): transparent gap -> MUST be blue base (30,30,180), NOT gray (128,128,128)!
    probe_patch("clip_mtex_decal_cld", 360, 680, 220,  40,  60);
    probe_patch("clip_mtex_decal_gap", 660, 680,  30,  30, 180);

    // 3d. Clipped Multitexture MOD2X (Quake clipped lightmapped floor: red TEX0 * gray TEX1 * 2 = red)
    glActiveTexture(GL_TEXTURE0); glBindTexture(GL_TEXTURE_2D, tex_red);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_MODULATE);
    glActiveTexture(GL_TEXTURE1); glBindTexture(GL_TEXTURE_2D, tex_gray);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_COMBINE);
    glTexEnvi(GL_TEXTURE_ENV, GL_COMBINE_RGB, GL_MODULATE);
    glTexEnvf(GL_TEXTURE_ENV, GL_RGB_SCALE, 2.0f);
    glBegin(GL_QUADS);
    glMultiTexCoord2f(GL_TEXTURE0, 0, 0); glMultiTexCoord2f(GL_TEXTURE1, 0, 0); glVertex3f(-4.0f, -1.2f,  2.0f);
    glMultiTexCoord2f(GL_TEXTURE0, 1, 0); glMultiTexCoord2f(GL_TEXTURE1, 1, 0); glVertex3f( 4.0f, -1.2f,  2.0f);
    glMultiTexCoord2f(GL_TEXTURE0, 1, 1); glMultiTexCoord2f(GL_TEXTURE1, 1, 1); glVertex3f( 4.0f, -1.2f, -8.0f);
    glMultiTexCoord2f(GL_TEXTURE0, 0, 1); glMultiTexCoord2f(GL_TEXTURE1, 0, 1); glVertex3f(-4.0f, -1.2f, -8.0f);
    glEnd();
    probe_patch("clip_mtex_lm2x_l",   360, 80, 255, 0, 0);
    probe_patch("clip_mtex_lm2x_r",   660, 80, 255, 0, 0);
    glViewport(0, 0, g_W, g_H);

    // 3e. TyrQuake exact sky pipeline: 128x128 RGB565 mipmapped TMU0 + 128x128 ARGB8888 GL_DECAL TMU1
    //     behind a glColorMask(0,0,0,0) depth-only brush mark + glDepthFunc(GL_GEQUAL) skybox pass.
    static uint16_t sky_bg565[128 * 128];
    static uint16_t sky_bg565_m1[64 * 64];
    static uint32_t sky_fg8888[128 * 128];
    // Dark purple RGB565: R=40/255->5, G=16/255->4, B=64/255->8 -> (5<<11)|(4<<5)|8
    const uint16_t bg_px = static_cast<uint16_t>((5u << 11) | (4u << 5) | 8u);
    for (int i = 0; i < 128 * 128; ++i) sky_bg565[i] = bg_px;
    for (int i = 0; i < 64 * 64; ++i)   sky_bg565_m1[i] = bg_px;
    for (int y = 0; y < 128; ++y) {
        for (int x = 0; x < 128; ++x) {
            sky_fg8888[y * 128 + x] = (x < 64) ? (200u | (50u << 8) | (90u << 16) | (255u << 24)) : 0u;
        }
    }
    GLuint tex_sky_bg = 0, tex_sky_fg = 0;
    glGenTextures(1, &tex_sky_bg);
    glBindTexture(GL_TEXTURE_2D, tex_sky_bg);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, 128, 128, 0, GL_RGB, GL_UNSIGNED_SHORT_5_6_5, sky_bg565);
    glTexImage2D(GL_TEXTURE_2D, 1, GL_RGB, 64, 64, 0, GL_RGB, GL_UNSIGNED_SHORT_5_6_5, sky_bg565_m1);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, 1); // two levels: complete for the mipmap filter

    glGenTextures(1, &tex_sky_fg);
    glBindTexture(GL_TEXTURE_2D, tex_sky_fg);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 128, 128, 0, GL_RGBA, GL_UNSIGNED_BYTE, sky_fg8888);

    glActiveTexture(GL_TEXTURE1); glDisable(GL_TEXTURE_2D);
    glActiveTexture(GL_TEXTURE0); glDisable(GL_TEXTURE_2D);
    glClearColor(0.5f, 0.5f, 0.5f, 1.0f);
    glClearDepth(1.0);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glDisable(GL_ALPHA_TEST);
    glDisable(GL_CULL_FACE);

    // Depth-only sky brush mark at z = -3.0 (should NOT touch color buffer!)
    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
    glColor4f(1, 1, 1, 1);
    glBegin(GL_QUADS);
    glVertex3f(-2.0f, -1.0f, -3.0f);
    glVertex3f( 2.0f, -1.0f, -3.0f);
    glVertex3f( 2.0f,  1.0f, -3.0f);
    glVertex3f(-2.0f,  1.0f, -3.0f);
    glEnd();
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);

    // Skybox pass at z = -6.0 (farther than -3.0 -> passes GL_GEQUAL ONLY inside the brush mark!)
    glDepthMask(GL_FALSE);
    glDepthFunc(GL_GEQUAL);
    glActiveTexture(GL_TEXTURE0); glEnable(GL_TEXTURE_2D); glBindTexture(GL_TEXTURE_2D, tex_sky_bg);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
    glActiveTexture(GL_TEXTURE1); glEnable(GL_TEXTURE_2D); glBindTexture(GL_TEXTURE_2D, tex_sky_fg);
    glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_DECAL);
    glBegin(GL_QUADS);
    glMultiTexCoord2f(GL_TEXTURE0, 0, 0); glMultiTexCoord2f(GL_TEXTURE1, 0, 0); glVertex3f(-4.0f, -2.0f, -6.0f);
    glMultiTexCoord2f(GL_TEXTURE0, 1, 0); glMultiTexCoord2f(GL_TEXTURE1, 1, 0); glVertex3f( 4.0f, -2.0f, -6.0f);
    glMultiTexCoord2f(GL_TEXTURE0, 1, 1); glMultiTexCoord2f(GL_TEXTURE1, 1, 1); glVertex3f( 4.0f,  2.0f, -6.0f);
    glMultiTexCoord2f(GL_TEXTURE0, 0, 1); glMultiTexCoord2f(GL_TEXTURE1, 0, 1); glVertex3f(-4.0f,  2.0f, -6.0f);
    glEnd();
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_TRUE);
    probe_patch("quake_sky_cloud", g_W / 2 - 112, g_H / 2, 200, 50, 90);
    probe_patch("quake_sky_gap565", g_W / 2 + 112, g_H / 2, 41, 16, 66);

    // 4. libGL State Tracker regression tests
    glActiveTexture(GL_TEXTURE1); glDisable(GL_TEXTURE_2D);
    glActiveTexture(GL_TEXTURE0); glDisable(GL_TEXTURE_2D);
    glDisable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glDisable(GL_SCISSOR_TEST);
    glMatrixMode(GL_PROJECTION); glLoadIdentity(); glOrtho(0, g_W, 0, g_H, -1, 1);
    glMatrixMode(GL_MODELVIEW); glLoadIdentity();

    // 4a. glPushAttrib / glPopAttrib
    glEnable(GL_BLEND);
    glDisable(GL_CULL_FACE);
    glPushAttrib(GL_ENABLE_BIT | GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glDisable(GL_BLEND);
    glEnable(GL_CULL_FACE);
    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
    glPopAttrib();
    if (glIsEnabled(GL_BLEND) && !glIsEnabled(GL_CULL_FACE)) {
        printf("[glsuite] PASS push_pop_attrib_state\n");
        ++g_pass;
    } else {
        printf("[glsuite] FAIL push_pop_attrib_state\n");
        ++g_fail;
    }
    glDisable(GL_BLEND);

    // 4b. glPixelStorei (GL_UNPACK_ROW_LENGTH + SKIP_PIXELS + SKIP_ROWS)
    {
        static uint8_t atlas[32 * 32 * 4];
        for (int y = 0; y < 32; ++y) {
            for (int x = 0; x < 32; ++x) {
                bool inner = (x >= 8 && x < 24 && y >= 8 && y < 24);
                int idx = (y * 32 + x) * 4;
                atlas[idx + 0] = inner ? 0 : 255;
                atlas[idx + 1] = inner ? 220 : 0;
                atlas[idx + 2] = inner ? 240 : 0;
                atlas[idx + 3] = 255;
            }
        }
        GLuint t_ps = 0;
        glGenTextures(1, &t_ps);
        glBindTexture(GL_TEXTURE_2D, t_ps);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
        glPixelStorei(GL_UNPACK_ROW_LENGTH, 32);
        glPixelStorei(GL_UNPACK_SKIP_PIXELS, 8);
        glPixelStorei(GL_UNPACK_SKIP_ROWS, 8);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 16, 16, 0, GL_RGBA, GL_UNSIGNED_BYTE, atlas);
        glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
        glPixelStorei(GL_UNPACK_SKIP_PIXELS, 0);
        glPixelStorei(GL_UNPACK_SKIP_ROWS, 0);

        glClearColor(0, 0, 0, 1);
        glClear(GL_COLOR_BUFFER_BIT);
        glEnable(GL_TEXTURE_2D);
        glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
        glColor4f(1, 1, 1, 1);
        glBegin(GL_QUADS);
        glTexCoord2f(0, 0); glVertex2f(100, 100);
        glTexCoord2f(1, 0); glVertex2f(228, 100);
        glTexCoord2f(1, 1); glVertex2f(228, 228);
        glTexCoord2f(0, 1); glVertex2f(100, 228);
        glEnd();
        probe_patch("pixel_store_subrect", 164, 164, 0, 220, 240);
        glDeleteTextures(1, &t_ps);
    }

    // 4c. glCopyTexSubImage2D
    {
        glDisable(GL_TEXTURE_2D);
        glClearColor(0, 0, 0, 1);
        glClear(GL_COLOR_BUFFER_BIT);
        glColor4f(240.0f / 255.0f, 20.0f / 255.0f, 200.0f / 255.0f, 1.0f);
        glBegin(GL_QUADS);
        glVertex2f(64, 64); glVertex2f(128, 64); glVertex2f(128, 128); glVertex2f(64, 128);
        glEnd();

        GLuint t_copy = make_solid_tex(32, 32, 0, 0, 0, 255);
        glBindTexture(GL_TEXTURE_2D, t_copy);
        glCopyTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 80, 80, 32, 32);

        glClearColor(0, 0, 0, 1);
        glClear(GL_COLOR_BUFFER_BIT);
        glEnable(GL_TEXTURE_2D);
        glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
        glColor4f(1, 1, 1, 1);
        glBegin(GL_QUADS);
        glTexCoord2f(0, 0); glVertex2f(300, 100);
        glTexCoord2f(1, 0); glVertex2f(428, 100);
        glTexCoord2f(1, 1); glVertex2f(428, 228);
        glTexCoord2f(0, 1); glVertex2f(300, 228);
        glEnd();
        probe_patch("copy_tex_subimage2d", 364, 164, 240, 20, 200);
        glDeleteTextures(1, &t_copy);
    }

    // 4d. glGenerateMipmap
    {
        GLuint t_mip = make_solid_tex(32, 32, 20, 220, 40, 255);
        glBindTexture(GL_TEXTURE_2D, t_mip);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glGenerateMipmap(GL_TEXTURE_2D);

        glClearColor(0, 0, 0, 1);
        glClear(GL_COLOR_BUFFER_BIT);
        glEnable(GL_TEXTURE_2D);
        glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_REPLACE);
        glColor4f(1, 1, 1, 1);
        glBegin(GL_QUADS);
        glTexCoord2f(0, 0); glVertex2f(500, 100);
        glTexCoord2f(1, 0); glVertex2f(508, 100);
        glTexCoord2f(1, 1); glVertex2f(508, 108);
        glTexCoord2f(0, 1); glVertex2f(500, 108);
        glEnd();
        probe_patch("generate_mipmap", 504, 104, 20, 220, 40);
        glDeleteTextures(1, &t_mip);
    }

    // 4e. Dynamic heap-backed VBO map/unmap + readback
    {
        GLuint vbo = 0;
        glGenBuffers(1, &vbo);
        glBindBuffer(GL_ARRAY_BUFFER, vbo);
        uint32_t init_data[4] = {1u, 2u, 3u, 4u};
        glBufferData(GL_ARRAY_BUFFER, sizeof(init_data), init_data, GL_DYNAMIC_DRAW);
        auto* mapped = static_cast<uint32_t*>(glMapBuffer(GL_ARRAY_BUFFER, GL_WRITE_ONLY));
        bool ok = (mapped != nullptr);
        if (mapped) {
            mapped[2] = 0x12345678u;
            ok = ok && (glUnmapBuffer(GL_ARRAY_BUFFER) == GL_TRUE);
        }
        uint32_t readback[4] = {};
        glGetBufferSubData(GL_ARRAY_BUFFER, 0, sizeof(readback), readback);
        ok = ok && (readback[0] == 1u && readback[2] == 0x12345678u && readback[3] == 4u);
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glDeleteBuffers(1, &vbo);
        if (ok) {
            printf("[glsuite] PASS vbo_map_unmap\n");
            ++g_pass;
        } else {
            printf("[glsuite] FAIL vbo_map_unmap\n");
            ++g_fail;
        }
    }

    // 4f. Occlusion queries: exact sample counts, unaffected by clears and texture uploads inside the query
    {
        GLint bits = 0;
        glGetQueryiv(GL_SAMPLES_PASSED, GL_QUERY_COUNTER_BITS, &bits);
        GLuint q = 0, tex = 0;
        glGenQueries(1, &q);
        auto check = [&](const char* name, GLuint expect) {
            GLuint got = ~0u;
            glEndQuery(GL_SAMPLES_PASSED);
            glGetQueryObjectuiv(q, GL_QUERY_RESULT, &got);
            const bool ok = got == expect;
            ok ? ++g_pass : ++g_fail;
            printf("[%s] %-24s samples=%u exp=%u\n", ok ? "PASS" : "FAIL", name, got, expect);
        };
        if (bits > 0) {
            set_ortho_2d();
            reset_state();
            glBeginQuery(GL_SAMPLES_PASSED, q);
            check("query_empty", 0u);

            glBeginQuery(GL_SAMPLES_PASSED, q);
            draw_quad(20, 20, 60, 50);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            draw_quad(100, 20, 110, 30);
            check("query_clear_between", 40u * 30u + 100u);

            glEnable(GL_SCISSOR_TEST);
            glScissor(30, 30, 10, 10);
            glBeginQuery(GL_SAMPLES_PASSED, q);
            draw_quad(20, 20, 60, 50);
            glClear(GL_COLOR_BUFFER_BIT);
            check("query_scissor", 100u);
            glDisable(GL_SCISSOR_TEST);

            glEnable(GL_DEPTH_TEST);
            glDepthFunc(GL_LESS);
            glClear(GL_DEPTH_BUFFER_BIT);
            draw_quad(20, 20, 60, 50, 0.5f);
            glBeginQuery(GL_SAMPLES_PASSED, q);
            draw_quad(20, 20, 60, 50, 0.0f);
            draw_quad(40, 20, 80, 50, 0.0f);
            check("query_depth", 20u * 30u); // z 0.5 is in front of 0
            glDisable(GL_DEPTH_TEST);

            static uint8_t texels[16 * 16 * 4];
            memset(texels, 255, sizeof(texels));
            glGenTextures(1, &tex);
            glBindTexture(GL_TEXTURE_2D, tex);
            glEnable(GL_TEXTURE_2D);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST_MIPMAP_NEAREST);
            glBeginQuery(GL_SAMPLES_PASSED, q);
            for (int l = 0, s = 16; s; ++l, s /= 2)
                glTexImage2D(GL_TEXTURE_2D, l, GL_RGBA, s, s, 0, GL_RGBA, GL_UNSIGNED_BYTE, texels);
            draw_quad(20, 20, 36, 36);
            check("query_texture_upload", 256u);
            glDisable(GL_TEXTURE_2D);
            glDeleteTextures(1, &tex);
        } else {
            printf("[glsuite] occlusion queries not counted here, skipped\n");
        }
        glDeleteQueries(1, &q);
    }

    {
        auto check = [](const char* name, bool ok) {
            ok ? ++g_pass : ++g_fail;
            printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
        };
        // Depth-only clears preserve stencil. A subsequent stencil test
        // must see the preceding draw's depth, including across a tile edge.
        GLint sbits = 0;
        glGetIntegerv(GL_STENCIL_BITS, &sbits);
        if (sbits >= 8) {
            set_ortho_2d();
            reset_state();
            glPushAttrib(GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT | GL_CURRENT_BIT);
            glStencilMask(0xff);
            glClearStencil(0x5a);
            glClear(GL_STENCIL_BUFFER_BIT);
            glClearDepth(0.75);
            glClear(GL_DEPTH_BUFFER_BIT);
            glEnable(GL_DEPTH_TEST);
            glColor3f(1, 0, 0);
            draw_quad(124, 124, 132, 132, 0.5f);
            glEnable(GL_STENCIL_TEST);
            glStencilFunc(GL_EQUAL, 0x5a, 0xff);
            glStencilOp(GL_KEEP, GL_INCR, GL_DECR);
            glColor3f(0, 1, 0);
            draw_quad(120, 120, 136, 136, 0.f);
            glDisable(GL_STENCIL_TEST);
            glColor3f(0, 0, 1);
            draw_quad(120, 120, 136, 136, -0.25f);
            bool valid = true;
            for (int x = 122; x <= 134; x += 4) {
                const bool inside = x >= 124 && x < 132;
                GLfloat z = 0.f;
                uint8_t stencil = 0, rgba[4]{};
                glReadPixels(x, 128, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
                glReadPixels(x, 128, 1, 1, GL_DEPTH_COMPONENT, GL_FLOAT, &z);
                glReadPixels(x, 128, 1, 1, GL_STENCIL_INDEX, GL_UNSIGNED_BYTE, &stencil);
                valid &= near_rgb(rgba, inside ? 255 : 0, inside ? 0 : 255, 0, 1) &&
                         fabsf(z - (inside ? 0.25f : 0.5f)) < 0.0001f && stencil == (inside ? 0x5b : 0x59);
            }
            glPopAttrib();
            check("depth_stencil_visibility", valid && glGetError() == GL_NO_ERROR);
        }

        GLuint tex = 0;
        GLint v = 0;
        glGenTextures(1, &tex);
        bool ok = !glIsTexture(tex);
        glBindTexture(GL_TEXTURE_2D, tex);
        glGetTexParameteriv(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, &v);
        ok = ok && glIsTexture(tex) && v == GL_NEAREST_MIPMAP_LINEAR;
        glDeleteTextures(1, &tex);
        check("tex_object_lifetime", ok && !glIsTexture(tex));

        const char* ext = reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS));
        if (ext && strstr(ext, "GL_EXT_texture_compression_s3tc")) {
            constexpr GLenum kFmts[] = {GL_COMPRESSED_RGB_S3TC_DXT1_EXT, GL_COMPRESSED_RGBA_S3TC_DXT1_EXT,
                                        GL_COMPRESSED_RGBA_S3TC_DXT3_EXT, GL_COMPRESSED_RGBA_S3TC_DXT5_EXT};
            const char* names[] = {"s3tc_rgb_dxt1", "s3tc_rgba_dxt1", "s3tc_dxt3", "s3tc_dxt5"};
            // Red, green, blue and white quadrants of 8 x 8 texels
            static uint8_t img[16 * 16 * 4], blk[256], back[256];
            for (int i = 0; i < 256; ++i) {
                const bool r = i % 16 >= 8, t = i / 16 >= 8;
                img[4 * i] = !r || t ? (r || !t ? 255 : 0) : 0;
                img[4 * i + 1] = r ? 255 : 0, img[4 * i + 2] = t ? 255 : 0, img[4 * i + 3] = 255;
            }
            set_ortho_2d();
            reset_state();
            glColor3f(1, 1, 1);
            for (int f = 0; f < 4; ++f) {
                const GLint want = f < 2 ? 128 : 256;
                GLint size = 0, ci = 0;
                glGenTextures(1, &tex);
                glBindTexture(GL_TEXTURE_2D, tex);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
                glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(kFmts[f]), 16, 16, 0, GL_RGBA, GL_UNSIGNED_BYTE, img);
                glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_COMPRESSED, &ci);
                glGetTexLevelParameteriv(GL_TEXTURE_2D, 0, GL_TEXTURE_COMPRESSED_IMAGE_SIZE, &size);
                glGetCompressedTexImage(GL_TEXTURE_2D, 0, blk);
                // The same blocks specified directly, then the top right quadrant copied over the bottom left one
                const int bb = want / 16;
                static uint8_t quad[64];
                for (int r = 0; r < 2; ++r) memcpy(quad + 2 * r * bb, blk + ((2 + r) * 4 + 2) * bb, static_cast<size_t>(2 * bb));
                glCompressedTexImage2D(GL_TEXTURE_2D, 0, kFmts[f], 16, 16, 0, want, blk);
                glGetCompressedTexImage(GL_TEXTURE_2D, 0, back);
                ok = ci && size == want && !memcmp(blk, back, static_cast<size_t>(want));
                glCompressedTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, 8, 8, kFmts[f], want / 4, quad);
                ok = ok && glGetError() == GL_NO_ERROR;
                glClear(GL_COLOR_BUFFER_BIT);
                glEnable(GL_TEXTURE_2D);
                draw_quad(100, 100, 164, 164);
                glDisable(GL_TEXTURE_2D);
                uint8_t p[4][4] = {};
                glReadPixels(110, 110, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, p[0]);
                glReadPixels(150, 110, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, p[1]);
                glReadPixels(110, 150, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, p[2]);
                glReadPixels(150, 150, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, p[3]);
                ok = ok && near_rgb(p[0], 255, 255, 255, 2) && near_rgb(p[1], 0, 255, 0, 2) &&
                     near_rgb(p[2], 0, 0, 255, 2) && near_rgb(p[3], 255, 255, 255, 2);
                check(names[f], ok);
                glDeleteTextures(1, &tex);
            }
        }
    }

    {
        // Each unit has its own texture and filter: units from 16 on sample (0, 255) red at 0.6 with nearest, the others
        // with linear filtering, and every texture carries its number in blue.
        GLint units = 0;
        glGetIntegerv(GL_MAX_TEXTURE_IMAGE_UNITS, &units);
        constexpr int kUnits = 24;
        if (units >= kUnits) {
            static char src[4096];
            int at = snprintf(src, sizeof(src), "uniform sampler2D t[%d];\nvoid main() {\n vec4 v; float lo = 0.0, hi = 0.0, ok = 1.0;\n", kUnits);
            for (int u = 0; u < kUnits; ++u)
                at += snprintf(src + at, sizeof(src) - static_cast<size_t>(at),
                               " v = texture2D(t[%d], vec2(0.6, 0.5)); %s += v.r; if (abs(v.b * 255.0 - %d.0) > 0.5) ok = 0.0;\n",
                               u, u < 16 ? "lo" : "hi", u * 10);
            snprintf(src + at, sizeof(src) - static_cast<size_t>(at), " gl_FragColor = vec4(lo / 16.0, hi / %d.0, ok, 1.0);\n}\n", kUnits - 16);
            const char* s = src;
            const GLuint fs = glCreateShader(GL_FRAGMENT_SHADER), p = glCreateProgram();
            glShaderSource(fs, 1, &s, nullptr);
            glCompileShader(fs);
            glAttachShader(p, fs);
            glLinkProgram(p);
            GLint linked = 0;
            glGetProgramiv(p, GL_LINK_STATUS, &linked);
            static GLuint tex[kUnits];
            GLint unit[kUnits];
            glGenTextures(kUnits, tex);
            for (int u = 0; u < kUnits; ++u) {
                const uint8_t b = static_cast<uint8_t>(u * 10);
                const uint8_t px[8] = {0, 0, b, 255, 255, 0, b, 255};
                unit[u] = u;
                glActiveTexture(GL_TEXTURE0 + static_cast<GLenum>(u));
                glBindTexture(GL_TEXTURE_2D, tex[u]);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, u < 16 ? GL_LINEAR : GL_NEAREST);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, u < 16 ? GL_LINEAR : GL_NEAREST);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 2, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
            }
            set_ortho_2d();
            reset_state();
            glUseProgram(p);
            glUniform1iv(glGetUniformLocation(p, "t"), kUnits, unit);
            glClear(GL_COLOR_BUFFER_BIT);
            draw_quad(100, 100, 164, 164);
            glUseProgram(0);
            uint8_t px[4] = {};
            glReadPixels(130, 130, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px);
            const bool ok = linked && near_rgb(px, 178, 255, 255, 4); // 0.6 * 2 - 0.5 of the way to the second texel
            ok ? ++g_pass : ++g_fail;
            printf("[%s] texture_units_%d got=%u,%u,%u\n", ok ? "PASS" : "FAIL", kUnits, px[0], px[1], px[2]);
            for (int u = kUnits - 1; u >= 0; --u) glActiveTexture(GL_TEXTURE0 + static_cast<GLenum>(u)), glBindTexture(GL_TEXTURE_2D, 0);
            glDeleteTextures(kUnits, tex);
            glDeleteShader(fs);
            glDeleteProgram(p);
        } else {
            printf("[glsuite] %d texture units, check of %d skipped\n", units, kUnits);
        }
    }

    {
        auto check = [](const char* name, bool ok) {
            ok ? ++g_pass : ++g_fail;
            printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
        };
        const char* ext = reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS));
        // Two array objects with a colour each; the buffer of one is deleted while the other is bound
        GLuint vao[2] = {}, vbo[4] = {};
        const GLfloat quad[8] = {0, 0, 32, 0, 32, 32, 0, 32};
        const GLubyte bgra[2][4] = {{0, 0, 255, 255}, {255, 0, 0, 255}};
        glGenVertexArrays(2, vao);
        glGenBuffers(4, vbo);
        set_ortho_2d();
        reset_state();
        glClear(GL_COLOR_BUFFER_BIT);
        bool ok = !glIsVertexArray(vao[0]);
        for (int i = 0; i < 2; ++i) {
            GLubyte col[16];
            for (int k = 0; k < 16; ++k) col[k] = bgra[i][(k % 4 == 0 ? 2 : k % 4 == 2 ? 0 : k % 4)];
            glBindVertexArray(vao[i]);
            glBindBuffer(GL_ARRAY_BUFFER, vbo[2 * i]);
            glBufferData(GL_ARRAY_BUFFER, sizeof(quad), quad, GL_STATIC_DRAW);
            glVertexPointer(2, GL_FLOAT, 0, nullptr);
            glEnableClientState(GL_VERTEX_ARRAY);
            glBindBuffer(GL_ARRAY_BUFFER, vbo[2 * i + 1]);
            glBufferData(GL_ARRAY_BUFFER, sizeof(col), col, GL_STATIC_DRAW);
            glColorPointer(4, GL_UNSIGNED_BYTE, 0, nullptr);
            glEnableClientState(GL_COLOR_ARRAY);
        }
        glBindBuffer(GL_ARRAY_BUFFER, 0);
        glDeleteBuffers(1, &vbo[1]); // of vao[0], which stays drawable
        ok = ok && glIsVertexArray(vao[0]) && !glIsBuffer(vbo[1]);
        for (int i = 0; i < 2; ++i) {
            glBindVertexArray(vao[i]);
            glPushMatrix();
            glTranslatef(100.0f + 50.0f * static_cast<float>(i), 100, 0);
            glDrawArrays(GL_QUADS, 0, 4);
            glPopMatrix();
        }
        glBindVertexArray(0);
        ok = ok && !glIsEnabled(GL_VERTEX_ARRAY) && glGetError() == GL_NO_ERROR;
        uint8_t px[2][4] = {};
        glReadPixels(116, 116, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px[0]);
        glReadPixels(166, 116, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px[1]);
        check("vertex_array_objects", ok && near_rgb(px[0], 255, 0, 0, 2) && near_rgb(px[1], 0, 0, 255, 2));
        glDeleteVertexArrays(2, vao);
        glDeleteBuffers(4, vbo);
        glBindVertexArray(vao[0]);
        check("vertex_array_deleted", glGetError() == GL_INVALID_OPERATION);

        // Keep earlier draws live through several wraps of streamed storage.
        // A partial update must preserve the rest of the latest replacement.
        {
            constexpr int kDraws = 208;
            GLuint array = 0, buf[2]{};
            glGenVertexArrays(1, &array), glBindVertexArray(array);
            glGenBuffers(2, buf);
            glBindBuffer(GL_ARRAY_BUFFER, buf[0]);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, buf[1]);
            glVertexPointer(2, GL_FLOAT, 0, nullptr);
            glEnableClientState(GL_VERTEX_ARRAY);
            glClear(GL_COLOR_BUFFER_BIT);
            for (int i = 0; i < kDraws; ++i) {
                const GLfloat x = i * 4.0f;
                const GLfloat v[] = {x, 0, x + 4, 0, x + 4, 8, x, 8};
                // Alternate direct and streamed indices, skipping a degenerate prefix.
                const GLushort idx[] = {0, 0, 0, 1, 2, 0, 2, 3};
                glBufferData(GL_ARRAY_BUFFER, sizeof(v), v, GL_STREAM_DRAW);
                glBufferData(GL_ELEMENT_ARRAY_BUFFER, sizeof(idx), idx, i & 1 ? GL_STREAM_DRAW : GL_DYNAMIC_DRAW);
                glColor3ub(static_cast<GLubyte>(5 * i), 255, 0);
                glDrawElements(GL_TRIANGLES, 6, GL_UNSIGNED_SHORT, reinterpret_cast<void*>(2 * sizeof(GLushort)));
            }
            const GLfloat right[] = {kDraws * 4 + 4, 0, kDraws * 4 + 4, 8};
            glBufferSubData(GL_ARRAY_BUFFER, 2 * sizeof(GLfloat), sizeof(right), right);
            glColor3ub(0, 0, 255);
            glDrawElements(GL_TRIANGLES, 6, GL_UNSIGNED_SHORT, reinterpret_cast<void*>(2 * sizeof(GLushort)));
            uint8_t row[kDraws + 1][4][4]{};
            glReadPixels(0, 3, 4 * (kDraws + 1), 1, GL_RGBA, GL_UNSIGNED_BYTE, row);
            bool valid = true;
            for (int i = 0; i < kDraws - 1; ++i) valid &= near_rgb(row[i][2], static_cast<GLubyte>(5 * i), 255, 0, 2);
            valid &= near_rgb(row[kDraws - 1][2], 0, 0, 255, 2) && near_rgb(row[kDraws][2], 0, 0, 255, 2);
            glColor3f(1, 1, 1);
            glBindVertexArray(0), glBindBuffer(GL_ARRAY_BUFFER, 0);
            glDeleteVertexArrays(1, &array), glDeleteBuffers(2, buf);
            check("stream_replacement", valid && glGetError() == GL_NO_ERROR);
        }

        if (ext && strstr(ext, "GL_ARB_fragment_shader")) {
            // Alpha test of a user program: alpha is the uniform, one quad per function and reference value
            const char* fs_s = "uniform float a;\nvoid main() { if (a < 0.0) { gl_FragColor = vec4(1.0); return; }"
                               " gl_FragColor = vec4(0.0, 1.0, 0.0, a); }\n";
            const GLuint fs = glCreateShader(GL_FRAGMENT_SHADER), p = glCreateProgram();
            glShaderSource(fs, 1, &fs_s, nullptr), glCompileShader(fs);
            glAttachShader(p, fs), glLinkProgram(p), glUseProgram(p);
            const struct { GLenum func; GLfloat ref, a; bool drawn; } cases[] = {
                {GL_NEVER, 0.0f, 0.5f, false},   {GL_LESS, 0.6f, 0.5f, true},    {GL_LESS, 0.4f, 0.5f, false},
                {GL_EQUAL, 0.5f, 0.5f, true},    {GL_LEQUAL, 0.5f, 0.5f, true},  {GL_GREATER, 0.5f, 0.5f, false},
                {GL_GREATER, 0.25f, 0.5f, true}, {GL_NOTEQUAL, 0.5f, 0.5f, false}, {GL_GEQUAL, 0.75f, 0.5f, false},
                {GL_GEQUAL, 0.25f, 0.5f, true},  {GL_ALWAYS, 1.0f, 0.5f, true},  {GL_GREATER, 1.0f, 2.0f, false},
                {GL_LESS, 1.0f, -1.0f, false},
            };
            glClear(GL_COLOR_BUFFER_BIT);
            glEnable(GL_ALPHA_TEST);
            glVertexPointer(2, GL_FLOAT, 0, quad);
            glEnableClientState(GL_VERTEX_ARRAY);
            int n = 0;
            for (const auto& c : cases) {
                glAlphaFunc(c.func, c.ref);
                glUniform1f(glGetUniformLocation(p, "a"), c.a);
                glPushMatrix();
                glTranslatef(40.0f * static_cast<float>(n++), 300, 0);
                glDrawArrays(GL_QUADS, 0, 4);
                glPopMatrix();
            }
            glDisable(GL_ALPHA_TEST);
            glDisableClientState(GL_VERTEX_ARRAY);
            glUseProgram(0);
            ok = glGetError() == GL_NO_ERROR;
            n = 0;
            for (const auto& c : cases) {
                uint8_t q[4] = {};
                glReadPixels(16 + 40 * n, 316, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, q);
                const bool good = near_rgb(q, 0, c.drawn ? 255 : 0, 0, 2);
                if (!good) printf("[glsuite] alpha test case %d: %u,%u,%u\n", n, q[0], q[1], q[2]);
                ok = ok && good, ++n;
            }
            check("alpha_test_program", ok);
            glDeleteShader(fs), glDeleteProgram(p);
        }

        {
            // Primitives of consecutive Begin/End pairs join only while their state is the same
            glClear(GL_COLOR_BUFFER_BIT);
            auto box = [](GLenum mode, float x, float y) {
                glBegin(mode);
                glVertex2f(x, y), glVertex2f(x + 10, y), glVertex2f(x + 10, y + 10), glVertex2f(x, y + 10);
                glEnd();
            };
            auto is = [](int x, int y, int r, int gr, int b) {
                uint8_t q[4] = {};
                glReadPixels(x, y, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, q);
                const bool good = near_rgb(q, r, gr, b, 2);
                if (!good) printf("[glsuite] joined at %d,%d: %u,%u,%u, not %d,%d,%d\n", x, y, q[0], q[1], q[2], r, gr, b);
                return good;
            };
            glColor3f(1, 0, 0), box(GL_QUADS, 20, 20);
            glColor3f(0, 1, 0), box(GL_POLYGON, 40, 20), box(GL_QUADS, 25, 25); // later primitives on top
            glBegin(GL_TRIANGLES); // the second triangle is incomplete
            glVertex2f(60, 20), glVertex2f(80, 20), glVertex2f(60, 40), glVertex2f(80, 40);
            glEnd();
            glColor3f(0, 0, 1);
            glBegin(GL_TRIANGLES);
            glVertex2f(100, 20), glVertex2f(120, 20), glVertex2f(100, 40);
            glEnd();
            glPushMatrix();
            glTranslatef(100, 0, 0), box(GL_QUADS, 40, 20); // matrix change between primitives
            glPopMatrix();
            glEnable(GL_SCISSOR_TEST), glScissor(0, 0, 10, 10);
            box(GL_QUADS, 160, 20);
            glDisable(GL_SCISSOR_TEST);
            glColor3f(1, 1, 1), box(GL_QUADS, 180, 20);
            glClearColor(0, 0, 0, 1), glScissor(180, 20, 5, 10);
            glEnable(GL_SCISSOR_TEST), glClear(GL_COLOR_BUFFER_BIT), glDisable(GL_SCISSOR_TEST); // after the quad
            ok = is(22, 22, 255, 0, 0) && is(27, 27, 0, 255, 0) && is(45, 25, 0, 255, 0) && is(64, 24, 0, 255, 0);
            ok = is(78, 38, 0, 0, 0) && is(104, 24, 0, 0, 255) && is(90, 30, 0, 0, 0) && is(145, 25, 0, 0, 255) && ok;
            ok = is(165, 25, 0, 0, 0) && is(182, 25, 0, 0, 0) && is(187, 25, 255, 255, 255) && ok;
            check("joined_primitives", ok && glGetError() == GL_NO_ERROR);
        }

        if (ext && strstr(ext, "GL_ARB_provoking_vertex")) {
            // Flat colour of the second primitive of each type, filled and as outline; quads keep the last vertex
            const GLubyte cols[8][3] = {{255, 0, 0}, {0, 255, 0}, {0, 0, 255}, {255, 255, 0},
                                        {0, 255, 255}, {255, 0, 255}, {128, 128, 128}, {255, 128, 0}};
            struct Case {
                GLenum mode;
                int n, first, last, x, y; // vertices, provoking vertices, pixel inside the primitive
            };
            static const GLfloat strip[8][2] = {{0, 0}, {0, 20}, {20, 0}, {20, 20}, {40, 0}, {40, 20}, {60, 0}, {60, 20}};
            static const GLfloat quads[8][2] = {{0, 0}, {0, 20}, {20, 20}, {20, 0}, {20, 0}, {20, 20}, {40, 20}, {40, 0}};
            static const Case cases[] = {{GL_TRIANGLE_STRIP, 4, 1, 3, 15, 14}, {GL_QUAD_STRIP, 6, 5, 5, 30, 10},
                                         {GL_QUADS, 8, 7, 7, 30, 10}, {GL_POLYGON, 4, 0, 0, 10, 10}};
            bool ok = true;
            GLint v = 0;
            glGetIntegerv(GL_PROVOKING_VERTEX, &v);
            ok = v == GL_LAST_VERTEX_CONVENTION;
            glPushAttrib(GL_LIGHTING_BIT | GL_POLYGON_BIT);
            glShadeModel(GL_FLAT);
            for (int outline = 0; outline < 2; ++outline)
                for (int first = 0; first < 2; ++first)
                    for (unsigned c = 0; c < sizeof(cases) / sizeof(cases[0]); ++c) {
                        const Case& t = cases[c];
                        glPolygonMode(GL_FRONT_AND_BACK, outline ? GL_LINE : GL_FILL);
                        glProvokingVertexEXT(first ? GL_FIRST_VERTEX_CONVENTION : GL_LAST_VERTEX_CONVENTION);
                        glClear(GL_COLOR_BUFFER_BIT);
                        const bool q = t.mode == GL_QUADS || t.mode == GL_POLYGON;
                        glBegin(t.mode);
                        for (int i = 0; i < t.n; ++i) {
                            glColor3ubv(cols[i]);
                            glVertex2f((q ? quads : strip)[i][0] + 100.5f, (q ? quads : strip)[i][1] + 100.5f);
                        }
                        glEnd();
                        uint8_t px[4] = {};
                        // the outline is looked up on its right edge, which no earlier primitive draws
                        const int x = outline ? (t.mode == GL_POLYGON || t.mode == GL_TRIANGLE_STRIP ? 120 : 140) : 100 + t.x;
                        glReadPixels(x, outline ? 110 : 100 + t.y, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px);
                        const GLubyte* e = cols[first ? t.first : t.last];
                        const bool good = near_rgb(px, e[0], e[1], e[2], 2);
                        if (!good) printf("[glsuite] provoking mode %u outline %d first %d: %u,%u,%u, not %u,%u,%u\n", t.mode,
                                          outline, first, px[0], px[1], px[2], e[0], e[1], e[2]);
                        ok = ok && good;
                    }
            // The provoking vertex is behind the eye. Clipping must preserve its colour at every depth.
            glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
            glProvokingVertexEXT(GL_LAST_VERTEX_CONVENTION);
            glClear(GL_COLOR_BUFFER_BIT);
            glBegin(GL_TRIANGLES);
            glColor3ub(255, 0, 0);
            glVertex4f(100, 100, 0, 1);
            glColor3ub(0, 255, 0);
            glVertex4f(600, 200, 0, 2);
            glColor3ub(64, 128, 192);
            glVertex4f(-200, 100, 0, -1);
            glEnd();
            uint8_t lo[4] = {}, hi[4] = {};
            glReadPixels(200, 120, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, lo);
            glReadPixels(200, 300, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, hi);
            check("flat_clipped_color", near_rgb(lo, 64, 128, 192, 2) && near_rgb(hi, 64, 128, 192, 2) && glGetError() == GL_NO_ERROR);
            glPopAttrib();
            glGetIntegerv(GL_PROVOKING_VERTEX, &v);
            glColor3f(1, 1, 1);
            check("provoking_vertex", ok && v == GL_LAST_VERTEX_CONVENTION && glGetError() == GL_NO_ERROR);
        }

        if (ext && strstr(ext, "GL_ARB_draw_buffers_blend")) {
            // Two attachments with their own blending and colour mask
            GLuint fbo = 0, tex[2] = {};
            glGenFramebuffers(1, &fbo), glGenTextures(2, tex);
            glBindFramebuffer(GL_FRAMEBUFFER, fbo);
            for (int i = 0; i < 2; ++i) {
                glBindTexture(GL_TEXTURE_2D, tex[i]);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 16, 16, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
                glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0 + i, GL_TEXTURE_2D, tex[i], 0);
            }
            const GLenum bufs[2] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1};
            glDrawBuffers(2, bufs);
            const char* fs_s = "void main() { gl_FragData[0] = vec4(0.5); gl_FragData[1] = vec4(0.5); }\n";
            const GLuint fs = glCreateShader(GL_FRAGMENT_SHADER), p = glCreateProgram();
            glShaderSource(fs, 1, &fs_s, nullptr), glCompileShader(fs), glAttachShader(p, fs), glLinkProgram(p);
            glPushAttrib(GL_COLOR_BUFFER_BIT | GL_VIEWPORT_BIT);
            glViewport(0, 0, 16, 16);
            glClearColor(0.25f, 0.25f, 0.25f, 0.25f), glClear(GL_COLOR_BUFFER_BIT);
            glEnableIndexedEXT(GL_BLEND, 0), glEnableIndexedEXT(GL_BLEND, 1);
            glBlendFunciARB(0, GL_ONE, GL_ONE);
            glBlendFunciARB(1, GL_ONE, GL_ONE), glBlendEquationiARB(1, GL_FUNC_REVERSE_SUBTRACT);
            glColorMaskIndexedEXT(1, GL_TRUE, GL_FALSE, GL_TRUE, GL_TRUE);
            glBlendFunciARB(0, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
            GLint f = 0, e = 0;
            GLboolean mask[4] = {};
            glGetIntegerIndexedvEXT(GL_BLEND_DST_RGB, 0, &f), glGetIntegerIndexedvEXT(GL_BLEND_EQUATION_RGB, 1, &e);
            glGetBooleanIndexedvEXT(GL_COLOR_WRITEMASK, 1, mask);
            bool ok = f == GL_ONE_MINUS_SRC_ALPHA && e == GL_FUNC_REVERSE_SUBTRACT && mask[0] && !mask[1] && mask[2] && mask[3];
            glUseProgram(p);
            glBegin(GL_TRIANGLE_STRIP);
            for (int i = 0; i < 4; ++i) glVertex2f(i & 1 ? 4096.0f : -4096.0f, i & 2 ? 4096.0f : -4096.0f);
            glEnd();
            glUseProgram(0);
            glPopAttrib();
            ok = ok && !glIsEnabledIndexedEXT(GL_BLEND, 1);
            uint8_t px[2][4] = {};
            for (int i = 0; i < 2; ++i)
                glReadBuffer(GL_COLOR_ATTACHMENT0 + i), glReadPixels(8, 8, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px[i]);
            // 0.5 + 0.25 * 0.5 everywhere; 0.25 - 0.5 clamps to 0 except in the masked green
            ok = ok && near_rgb(px[0], 159, 159, 159, 2) && near_rgb(px[1], 0, 64, 0, 2);
            if (!ok) printf("[glsuite] indexed blend %u,%u,%u and %u,%u,%u\n", px[0][0], px[0][1], px[0][2], px[1][0], px[1][1],
                            px[1][2]);
            glBindFramebuffer(GL_FRAMEBUFFER, 0);
            glDeleteFramebuffers(1, &fbo), glDeleteTextures(2, tex), glDeleteProgram(p), glDeleteShader(fs);
            glBindTexture(GL_TEXTURE_2D, 0);
            check("indexed_blend", ok && glGetError() == GL_NO_ERROR);
        }

        if (ext && strstr(ext, "GL_ARB_depth_clamp")) {
            // A quad in front of the near plane appears with clamping only, at the near depth
            uint8_t px[2][4] = {};
            GLfloat z = 1.0f;
            glPushAttrib(GL_ENABLE_BIT | GL_DEPTH_BUFFER_BIT);
            glEnable(GL_DEPTH_TEST), glDepthFunc(GL_LEQUAL), glColor3f(0, 1, 0);
            for (int i = 0; i < 2; ++i) {
                glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
                i ? glEnable(GL_DEPTH_CLAMP) : glDisable(GL_DEPTH_CLAMP);
                glBegin(GL_QUADS);
                for (int k = 0; k < 4; ++k) glVertex3f(quad[2 * k] + 100, quad[2 * k + 1] + 100, 1000.0f);
                glEnd();
                glReadPixels(110, 110, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px[i]);
                glReadPixels(110, 110, 1, 1, GL_DEPTH_COMPONENT, GL_FLOAT, &z);
            }
            glPopAttrib();
            glColor3f(1, 1, 1);
            check("depth_clamp", near_rgb(px[0], 0, 0, 0, 2) && near_rgb(px[1], 0, 255, 0, 2) && z == 0.0f &&
                                     !glIsEnabled(GL_DEPTH_CLAMP) && glGetError() == GL_NO_ERROR);
        }

        const bool glsl = glGetString(GL_SHADING_LANGUAGE_VERSION) != nullptr;
        if (!glsl) (void)glGetError(); // an unknown name for OpenGL 1.x
        if (glsl) {
            // Incomplete textures of every target read (0, 0, 0, 1); a compressed level gives way to a generated one
            static const char* const look[4] = {"uniform sampler1D s; void main() { gl_FragColor = texture1D(s, 0.5); }\n",
                                                "uniform sampler2D s; void main() { gl_FragColor = texture2D(s, vec2(0.5)); }\n",
                                                "uniform sampler3D s; void main() { gl_FragColor = texture3D(s, vec3(0.5)); }\n",
                                                "uniform samplerCube s; void main() { gl_FragColor = textureCube(s, vec3(1.0)); }\n"};
            bool ok = true;
            glClearColor(0.5f, 0.5f, 0.5f, 0.5f);
            for (int i = 0; i < 4; ++i) {
                const GLuint fs = glCreateShader(GL_FRAGMENT_SHADER), p = glCreateProgram();
                glShaderSource(fs, 1, &look[i], nullptr), glCompileShader(fs), glAttachShader(p, fs), glLinkProgram(p);
                glClear(GL_COLOR_BUFFER_BIT);
                glUseProgram(p);
                glBegin(GL_QUADS);
                for (int k = 0; k < 4; ++k) glVertex2f(quad[2 * k] + 100, quad[2 * k + 1] + 100);
                glEnd();
                glUseProgram(0);
                uint8_t px[4] = {9, 9, 9, 9};
                glReadPixels(110, 110, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px);
                const bool good = near_rgb(px, 0, 0, 0, 0) && px[3] == 255;
                if (!good) printf("[glsuite] incomplete texture %d: %u,%u,%u,%u\n", i, px[0], px[1], px[2], px[3]);
                ok = ok && good;
                glDeleteProgram(p), glDeleteShader(fs);
            }
            glClearColor(0, 0, 0, 0);
            check("incomplete_texture", ok && glGetError() == GL_NO_ERROR);
        }

        if (glsl) {
            // Linear filtering next to a cube edge: per face, it clamps to the face's edge texels (the +X colour);
            // with GL_TEXTURE_CUBE_MAP_SEAMLESS it blends with the +Y face across the edge
            static const uint8_t col[6][3] = {{255, 0, 0}, {0, 255, 255}, {0, 255, 0}, {255, 0, 255}, {0, 0, 255}, {255, 255, 0}};
            static const char* const src = "uniform samplerCube s; void main() { gl_FragColor = textureCube(s, vec3(1.0, 0.995, 0.3)); }\n";
            GLuint tex = 0;
            glGenTextures(1, &tex);
            glBindTexture(GL_TEXTURE_CUBE_MAP, tex);
            for (int f = 0; f < 6; ++f) {
                uint8_t texel[2 * 2 * 4];
                for (int i = 0; i < 4; ++i) texel[i * 4] = col[f][0], texel[i * 4 + 1] = col[f][1], texel[i * 4 + 2] = col[f][2], texel[i * 4 + 3] = 255;
                glTexImage2D(GL_TEXTURE_CUBE_MAP_POSITIVE_X + f, 0, GL_RGBA, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, texel);
            }
            glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_CUBE_MAP, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            const GLuint fs = glCreateShader(GL_FRAGMENT_SHADER), p = glCreateProgram();
            glShaderSource(fs, 1, &src, nullptr), glCompileShader(fs), glAttachShader(p, fs), glLinkProgram(p);
            const bool seamless = ext && strstr(ext, "GL_ARB_seamless_cube_map");
            uint8_t px[2][4] = {};
            for (int i = 0; i < (seamless ? 2 : 1); ++i) {
                if (seamless) i ? glEnable(GL_TEXTURE_CUBE_MAP_SEAMLESS) : glDisable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
                glClear(GL_COLOR_BUFFER_BIT);
                glUseProgram(p);
                glBegin(GL_QUADS);
                for (int k = 0; k < 4; ++k) glVertex2f(quad[2 * k] + 100, quad[2 * k + 1] + 100);
                glEnd();
                glUseProgram(0);
                glReadPixels(110, 110, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px[i]);
                printf("[glsuite] cube edge, seamless %d: %u,%u,%u\n", i, px[i][0], px[i][1], px[i][2]);
            }
            if (seamless) glDisable(GL_TEXTURE_CUBE_MAP_SEAMLESS);
            glDeleteProgram(p), glDeleteShader(fs), glDeleteTextures(1, &tex);
            glBindTexture(GL_TEXTURE_CUBE_MAP, 0);
            // without the extension the driver decides (pipe drivers without kPipeFeatCubeFaces filter seamlessly)
            check("cube_edge", glGetError() == GL_NO_ERROR && (!seamless || near_rgb(px[0], 255, 0, 0, 2)));
            if (seamless) check("cube_edge_seamless", px[1][0] > 64 && px[1][1] > 64 && px[1][2] < 8);
        }

        if (ext && strstr(ext, "GL_ARB_copy_buffer")) {
            GLuint buf[2] = {};
            const GLubyte src[8] = {1, 2, 3, 4, 5, 6, 7, 8};
            GLubyte got[8] = {};
            glGenBuffers(2, buf);
            glBindBuffer(GL_COPY_READ_BUFFER, buf[0]), glBufferData(GL_COPY_READ_BUFFER, 8, src, GL_STATIC_DRAW);
            glBindBuffer(GL_COPY_WRITE_BUFFER, buf[1]), glBufferData(GL_COPY_WRITE_BUFFER, 8, nullptr, GL_STATIC_DRAW);
            glCopyBufferSubData(GL_COPY_READ_BUFFER, GL_COPY_WRITE_BUFFER, 0, 4, 4);
            glCopyBufferSubData(GL_COPY_READ_BUFFER, GL_COPY_WRITE_BUFFER, 4, 0, 4);
            glGetBufferSubData(GL_COPY_WRITE_BUFFER, 0, 8, got);
            bool ok = glGetError() == GL_NO_ERROR;
            for (int i = 0; i < 8; ++i) ok = ok && got[i] == src[(i + 4) % 8];
            glCopyBufferSubData(GL_COPY_READ_BUFFER, GL_COPY_READ_BUFFER, 0, 2, 4); // overlap
            ok = ok && glGetError() == GL_INVALID_VALUE;
            glDeleteBuffers(2, buf);
            GLint b = 1;
            glGetIntegerv(GL_COPY_READ_BUFFER, &b);
            check("copy_buffer", ok && b == 0 && glGetError() == GL_NO_ERROR);
        }

        {
            // State of attribute groups comes back with glPopAttrib
            const GLfloat amb[4] = {0.1f, 0.2f, 0.3f, 1.0f}, dflt[4] = {0, 0, 0, 1};
            GLfloat w = 0, l[4] = {}, zx = 0;
            GLint mm = 0, env = 0, pm[2] = {};
            GLfloat w0 = 0;
            GLint mm0 = 0;
            glGetFloatv(GL_LINE_WIDTH, &w0), glGetIntegerv(GL_MATRIX_MODE, &mm0);
            glLightfv(GL_LIGHT3, GL_AMBIENT, dflt);
            glPushAttrib(GL_ALL_ATTRIB_BITS);
            glLineWidth(w0 + 2.0f), glLightfv(GL_LIGHT3, GL_AMBIENT, amb), glPixelZoom(3.0f, 3.0f);
            glMatrixMode(mm0 == GL_TEXTURE ? GL_PROJECTION : GL_TEXTURE), glEnable(GL_LINE_STIPPLE);
            glTexEnvi(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, GL_DECAL), glPolygonMode(GL_BACK, GL_LINE);
            glGetIntegerv(GL_POLYGON_MODE, pm);
            bool ok = pm[0] == GL_FILL && pm[1] == GL_LINE;
            glPopAttrib();
            glGetFloatv(GL_LINE_WIDTH, &w), glGetLightfv(GL_LIGHT3, GL_AMBIENT, l), glGetFloatv(GL_ZOOM_X, &zx);
            glGetIntegerv(GL_MATRIX_MODE, &mm), glGetTexEnviv(GL_TEXTURE_ENV, GL_TEXTURE_ENV_MODE, &env);
            glGetIntegerv(GL_POLYGON_MODE, pm);
            ok = ok && w == w0 && l[0] == 0.0f && zx == 1.0f && mm == mm0 && env == GL_MODULATE && pm[1] == GL_FILL &&
                 !glIsEnabled(GL_LINE_STIPPLE);
            check("attrib_groups", ok && glGetError() == GL_NO_ERROR);
        }

        if (ext && strstr(ext, "GL_ARB_fragment_program")) {
            // A base 16 counter in rotating components, long enough for the large module path
            constexpr int kLen = 12293;
            auto* text = static_cast<char*>(malloc(kLen * 72 + 128));
            bool ok = text != nullptr;
            if (text) {
                char* p = text + sprintf(text, "!!ARBfp1.0\nTEMP r;\nMOV r, 0;\n");
                for (int i = 1; i <= kLen; ++i) {
                    int add[4] = {};
                    add[(i - 1) % 4] = i % 16 ? 1 : -15;
                    add[i % 4] = i % 16 ? 0 : i % 256 ? 1 : -15;
                    add[(i + 1) % 4] = i % 256 ? 0 : i % 4096 ? 1 : -15;
                    add[(i + 2) % 4] = i % 4096 ? 0 : 1;
                    p += sprintf(p, "ADD %s, r.wxyz, {%f, %f, %f, %f};\n", i == kLen ? "result.color" : "r", add[0] / 16.0,
                                 add[1] / 16.0, add[2] / 16.0, add[3] / 16.0);
                }
                p += sprintf(p, "END\n");
                GLuint prg = 0;
                glGenProgramsARB(1, &prg), glBindProgramARB(GL_FRAGMENT_PROGRAM_ARB, prg);
                glProgramStringARB(GL_FRAGMENT_PROGRAM_ARB, GL_PROGRAM_FORMAT_ASCII_ARB, static_cast<GLsizei>(p - text), text);
                const GLenum e0 = glGetError();
                glEnable(GL_FRAGMENT_PROGRAM_ARB);
                draw_quad(100, 100, 120, 120);
                glDisable(GL_FRAGMENT_PROGRAM_ARB), glDeleteProgramsARB(1, &prg);
                const GLenum e1 = glGetError();
                uint8_t px[4] = {};
                glReadPixels(110, 110, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px);
                ok = !e0 && !e1 && near_rgb(px, 80, 0, 0, 2);
                if (!ok) printf("[glsuite] long program: errors 0x%x 0x%x, pixel %u,%u,%u\n", e0, e1, px[0], px[1], px[2]);
                free(text);
            }
            check("arb_long_program", ok);
        }

        if (ext && strstr(ext, "GL_ARB_point_sprite")) {
            // One 32 pixel point: texture coordinates of a program, then a 2x2 texture of the fixed function
            auto point = [](int x, int y) {
                glBegin(GL_POINTS);
                glTexCoord2f(0.0f, 1.0f), glVertex2f(static_cast<float>(x), static_cast<float>(y));
                glEnd();
            };
            auto at = [](int x, int y, int r, int gr, int b) {
                uint8_t q[4] = {};
                glReadPixels(x, y, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, q);
                const bool good = near_rgb(q, r, gr, b, 8);
                if (!good) printf("[glsuite] point at %d,%d: %u,%u,%u, not %d,%d,%d\n", x, y, q[0], q[1], q[2], r, gr, b);
                return good;
            };
            const char* fs_s = "void main() { gl_FragColor = vec4(gl_TexCoord[0].xyz, 1.0); }\n";
            const GLuint fs = glsl ? glCreateShader(GL_FRAGMENT_SHADER) : 0, p = glsl ? glCreateProgram() : 0;
            if (glsl) {
                glShaderSource(fs, 1, &fs_s, nullptr), glCompileShader(fs);
                glAttachShader(p, fs), glLinkProgram(p);
            }
            glClear(GL_COLOR_BUFFER_BIT);
            glPushAttrib(GL_POINT_BIT | GL_TEXTURE_BIT | GL_ENABLE_BIT);
            glPointSize(32.0f);
            if (glsl) glUseProgram(p);
            point(40, 400); // no sprite: the vertex coordinates
            glEnable(GL_POINT_SPRITE);
            glTexEnvi(GL_POINT_SPRITE, GL_COORD_REPLACE, GL_TRUE);
            point(90, 400);
            glPointParameteri(GL_POINT_SPRITE_COORD_ORIGIN, GL_LOWER_LEFT);
            point(140, 400);
            glBegin(GL_QUADS); // other primitives keep their coordinates
            for (int i = 0; i < 4; ++i) glTexCoord2f(0.0f, 1.0f), glVertex2f(quad[2 * i] + 174, quad[2 * i + 1] + 384);
            glEnd();
            glUseProgram(0);
            const GLubyte texels[4][4] = {{255, 0, 0, 255}, {0, 255, 0, 255}, {0, 0, 255, 255}, {255, 255, 255, 255}};
            GLuint tex = 0;
            glGenTextures(1, &tex), glBindTexture(GL_TEXTURE_2D, tex);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 2, 2, 0, GL_RGBA, GL_UNSIGNED_BYTE, texels);
            glEnable(GL_TEXTURE_2D);
            glColor3f(1, 1, 1);
            point(240, 400);
            glPointParameteri(GL_POINT_SPRITE_COORD_ORIGIN, GL_UPPER_LEFT);
            point(290, 400);
            glDisable(GL_TEXTURE_2D);
            const GLfloat half[3] = {4.0f, 0.0f, 0.0f};
            glPointParameterfv(GL_POINT_DISTANCE_ATTENUATION, half);
            point(340, 400); // 32 / sqrt(4)
            glPointParameterf(GL_POINT_SIZE_MIN, 24.0f);
            point(390, 400);
            glPopAttrib();
            GLfloat size = 0, atten[3] = {};
            GLint origin = 0, replace = 1;
            glGetFloatv(GL_POINT_SIZE, &size), glGetFloatv(GL_POINT_DISTANCE_ATTENUATION, atten);
            glGetIntegerv(GL_POINT_SPRITE_COORD_ORIGIN, &origin);
            glGetTexEnviv(GL_POINT_SPRITE, GL_COORD_REPLACE, &replace);
            ok = glGetError() == GL_NO_ERROR && size == 1.0f && atten[0] == 1.0f && origin == GL_UPPER_LEFT && !replace &&
                 !glIsEnabled(GL_POINT_SPRITE);
            glPointParameterf(GL_POINT_SIZE_MIN, -1.0f);
            ok = ok && glGetError() == GL_INVALID_VALUE;
            glPointParameterf(GL_TEXTURE_2D, 1.0f);
            ok = ok && glGetError() == GL_INVALID_ENUM;
            if (glsl) { // the coordinates as colours
                ok = at(48, 408, 0, 255, 0) && ok;
                ok = at(98, 408, 195, 60, 0) && ok; // 8.5 pixels right of and above the centre
                ok = at(148, 408, 195, 195, 0) && ok;
                ok = at(190, 400, 0, 255, 0) && ok;
            }
            ok = at(232, 392, 255, 0, 0) && at(248, 392, 0, 255, 0) && at(232, 408, 0, 0, 255) && ok;
            ok = at(282, 408, 255, 0, 0) && at(298, 408, 0, 255, 0) && at(282, 392, 0, 0, 255) && ok;
            ok = at(346, 400, 255, 255, 255) && at(350, 400, 0, 0, 0) && ok;
            ok = at(399, 400, 255, 255, 255) && at(404, 400, 0, 0, 0) && ok;
            // Polygons drawn as points are sprites too; here only front faces, back faces keep their coordinates
            if (glsl) {
                glClear(GL_COLOR_BUFFER_BIT);
                glPushAttrib(GL_POINT_BIT | GL_POLYGON_BIT | GL_ENABLE_BIT);
                glUseProgram(p);
                glPointSize(32.0f);
                glEnable(GL_POINT_SPRITE);
                glTexEnvi(GL_POINT_SPRITE, GL_COORD_REPLACE, GL_TRUE);
                for (int i = 0; i < 2; ++i) {
                    glPolygonMode(GL_FRONT, i ? GL_FILL : GL_POINT), glPolygonMode(GL_BACK, i ? GL_POINT : GL_FILL);
                    const float x = 100.0f + 100.0f * static_cast<float>(i);
                    glBegin(GL_TRIANGLES); // counter-clockwise: front
                    glTexCoord2f(0.0f, 1.0f);
                    glVertex2f(x, 100), glVertex2f(x + 60, 100), glVertex2f(x, 160);
                    glEnd();
                }
                glUseProgram(0);
                glPopAttrib();
                ok = ok && at(108, 108, 195, 60, 0) && at(168, 108, 195, 60, 0) && at(125, 125, 0, 0, 0);
                ok = at(208, 108, 0, 255, 0) && at(225, 125, 0, 255, 0) && ok;
            }
            check("point_sprites", ok);
            glDeleteTextures(1, &tex), glDeleteShader(fs), glDeleteProgram(p);
        }

        if (ext && strstr(ext, "GL_ARB_instanced_arrays") && strstr(ext, "GL_ARB_draw_instanced")) {
            // Six instances side by side: the colour array advances every second one, gl_InstanceIDARB places them
            const char* vs_s = "#version 120\n#extension GL_ARB_draw_instanced : enable\n"
                               "attribute vec2 p; attribute vec4 c; varying vec4 v;\n"
                               "void main() { v = c; gl_Position = gl_ModelViewProjectionMatrix *"
                               " vec4(p.x + float(gl_InstanceIDARB) * 40.0 + 100.0, p.y + 200.0, 0.0, 1.0); }\n";
            const char* fs_s = "varying vec4 v;\nvoid main() { gl_FragColor = v; }\n";
            const GLuint vs = glCreateShader(GL_VERTEX_SHADER), fs = glCreateShader(GL_FRAGMENT_SHADER), p = glCreateProgram();
            glShaderSource(vs, 1, &vs_s, nullptr), glCompileShader(vs);
            glShaderSource(fs, 1, &fs_s, nullptr), glCompileShader(fs);
            glAttachShader(p, vs), glAttachShader(p, fs);
            glBindAttribLocation(p, 0, "p"), glBindAttribLocation(p, 1, "c");
            glLinkProgram(p);
            glUseProgram(p);
            const GLubyte col[3][4] = {{255, 0, 0, 255}, {0, 255, 0, 255}, {0, 0, 255, 255}}; // BGRA: blue, green, red
            const GLubyte idx[4] = {0, 1, 2, 3};
            glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, quad);
            glVertexAttribPointer(1, GL_BGRA, GL_UNSIGNED_BYTE, GL_TRUE, 0, col);
            glEnableVertexAttribArray(0), glEnableVertexAttribArray(1);
            glVertexAttribDivisor(1, 2);
            for (int pass = 0; pass < 2; ++pass) {
                glClear(GL_COLOR_BUFFER_BIT);
                if (pass) glDrawElementsInstanced(GL_QUADS, 4, GL_UNSIGNED_BYTE, idx, 6);
                else glDrawArraysInstanced(GL_TRIANGLE_FAN, 0, 4, 6);
                ok = glGetError() == GL_NO_ERROR;
                for (int i = 0; i < 6; ++i) {
                    uint8_t q[4] = {};
                    glReadPixels(116 + 40 * i, 216, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, q);
                    ok = ok && near_rgb(q, i / 2 == 2 ? 255 : 0, i / 2 == 1 ? 255 : 0, i / 2 == 0 ? 255 : 0, 2);
                }
                check(pass ? "instanced_elements" : "instanced_arrays", ok);
            }
            glVertexAttribDivisor(1, 0);
            glDisableVertexAttribArray(0), glDisableVertexAttribArray(1);
            glUseProgram(0);
            glDeleteShader(vs), glDeleteShader(fs), glDeleteProgram(p);
        }

        if (ext && strstr(ext, "GL_ARB_texture_rectangle")) {
            // Integer coordinates select the texel starting there
            const char* fs_s = "#extension GL_ARB_texture_rectangle : require\nuniform sampler2DRect t;\n"
                               "void main() { gl_FragColor = texture2DRect(t, floor(gl_FragCoord.xy)); }\n";
            const GLuint fs = glCreateShader(GL_FRAGMENT_SHADER), p = glCreateProgram();
            glShaderSource(fs, 1, &fs_s, nullptr), glCompileShader(fs);
            glAttachShader(p, fs), glLinkProgram(p), glUseProgram(p);
            GLuint tex;
            glGenTextures(1, &tex), glBindTexture(GL_TEXTURE_RECTANGLE, tex);
            glTexParameteri(GL_TEXTURE_RECTANGLE, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
            glTexParameteri(GL_TEXTURE_RECTANGLE, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
            static uint8_t img[255 * 255 * 4], out[255 * 255 * 4];
            ok = true;
            for (int n = 1; n < 256; n += 7) {
                for (int i = 0; i < n * n; ++i)
                    img[i * 4] = static_cast<uint8_t>(i % n), img[i * 4 + 1] = static_cast<uint8_t>(i / n), img[i * 4 + 3] = 255;
                glTexImage2D(GL_TEXTURE_RECTANGLE, 0, GL_RGBA8, n, n, 0, GL_RGBA, GL_UNSIGNED_BYTE, img);
                glRecti(0, 0, n, n);
                glReadPixels(0, 0, n, n, GL_RGBA, GL_UNSIGNED_BYTE, out);
                int bad = 0;
                for (int i = 0; i < n * n; ++i) bad += out[i * 4] != i % n || out[i * 4 + 1] != i / n;
                if (bad) printf("  size %d: %d texels differ\n", n, bad), ok = false;
            }
            check("rectangle_texel_edges", ok && glGetError() == GL_NO_ERROR);
            glUseProgram(0), glDeleteTextures(1, &tex), glDeleteShader(fs), glDeleteProgram(p);
        }

        if (ext && strstr(ext, "GL_EXT_transform_feedback")) {
            // Twelve vectors of uniforms and constants captured from one point
            const char* vs_s = "#version 120\nuniform vec4 u[12];\n"
                               "varying vec4 v0, v1, v2, v3, v4, v5, v6, v7, v8, v9, v10, v11;\n"
                               "void main() { gl_Position = vec4(0.0); v0 = u[0]; v1 = u[1]; v2 = u[2]; v3 = u[3]; v4 = vec4(u[4].xy, 0.0, 0.0);"
                               " v5 = u[5]; v6 = u[6]; v7 = u[7]; v8 = u[8]; v9 = u[9]; v10 = u[10]; v11 = u[11]; }\n";
            const char* names[12] = {"v0", "v1", "v2", "v3", "v4", "v5", "v6", "v7", "v8", "v9", "v10", "v11"};
            const GLuint vs = glCreateShader(GL_VERTEX_SHADER), p = glCreateProgram();
            glShaderSource(vs, 1, &vs_s, nullptr), glCompileShader(vs);
            glAttachShader(p, vs);
            glTransformFeedbackVaryings(p, 12, names, GL_INTERLEAVED_ATTRIBS);
            glLinkProgram(p);
            glUseProgram(p);
            float u[48], out[48] = {};
            for (int i = 0; i < 48; ++i) u[i] = static_cast<float>(i) + 0.5f;
            glUniform4fv(glGetUniformLocation(p, "u"), 12, u);
            u[18] = u[19] = 0.0f;
            GLuint buf = 0;
            glGenBuffers(1, &buf);
            glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, buf);
            glBufferData(GL_TRANSFORM_FEEDBACK_BUFFER, sizeof(out), nullptr, GL_STREAM_READ);
            glEnable(GL_RASTERIZER_DISCARD);
            glBeginTransformFeedback(GL_POINTS);
            glBegin(GL_POINTS), glVertex2f(0, 0), glEnd();
            glEndTransformFeedback();
            glDisable(GL_RASTERIZER_DISCARD);
            glGetBufferSubData(GL_TRANSFORM_FEEDBACK_BUFFER, 0, sizeof(out), out);
            ok = glGetError() == GL_NO_ERROR;
            for (int i = 0; i < 48; ++i) {
                if (out[i] == u[i]) continue;
                uint32_t b;
                memcpy(&b, &out[i], 4);
                printf("  v%d.%c = %08x, expected %d + 1/2\n", i / 4, "xyzw"[i % 4], b, i);
                ok = false;
            }
            check("xfb_twelve_vectors", ok);
            glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, 0), glDeleteBuffers(1, &buf);
            glUseProgram(0), glDeleteShader(vs), glDeleteProgram(p);
        }

        if (ext && strstr(ext, "GL_EXT_texture_filter_anisotropic")) {
            // Stripes squeezed 16:1 along their length: grey with trilinear filtering, distinct with 16 samples
            const char* fs_s = "#version 120\nuniform sampler2D t;\nvoid main() { gl_FragColor = texture2D(t, gl_FragCoord.xy / vec2(256.0, 16.0)); }\n";
            const GLuint fs = glCreateShader(GL_FRAGMENT_SHADER), p = glCreateProgram();
            glShaderSource(fs, 1, &fs_s, nullptr), glCompileShader(fs);
            glAttachShader(p, fs), glLinkProgram(p), glUseProgram(p);
            static uint8_t img[256 * 256 * 4];
            for (int i = 0; i < 256 * 256 * 4; ++i) img[i] = (i / 4 & 2) ? 255 : 0;
            GLuint tex = 0;
            glGenTextures(1, &tex), glBindTexture(GL_TEXTURE_2D, tex);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_GENERATE_MIPMAP, GL_TRUE);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 256, 256, 0, GL_RGBA, GL_UNSIGNED_BYTE, img);
            float most = 0.0f;
            glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT, &most);
            int spread[2];
            for (int k = 0; k < 2; ++k) {
                glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY_EXT, k ? most : 1.0f);
                glRecti(0, 0, 256, 16);
                uint8_t row[256 * 4];
                glReadPixels(0, 8, 256, 1, GL_RGBA, GL_UNSIGNED_BYTE, row);
                int lo = 255, hi = 0;
                for (int x = 8; x < 248; ++x) lo = row[x * 4] < lo ? row[x * 4] : lo, hi = row[x * 4] > hi ? row[x * 4] : hi;
                spread[k] = hi - lo;
            }
            ok = most >= 2.0f && spread[0] < 32 && spread[1] > (most >= 16.0f ? 160 : spread[0]) && glGetError() == GL_NO_ERROR;
            if (!ok) printf("  contrast %d without, %d with %d samples\n", spread[0], spread[1], static_cast<int>(most));
            check("anisotropic_filter", ok);
            glUseProgram(0), glDeleteTextures(1, &tex), glDeleteShader(fs), glDeleteProgram(p);
        }

        if (ext && strstr(ext, "GL_ARB_texture_multisample") && strstr(ext, "GL_EXT_transform_feedback") &&
            !skipped("multisample_feedback", nullptr)) {
            // One pixel covered sample by sample: a vertex shader records its samples, a fragment shader shows them
            constexpr int kSteps = 8;
            const char* src[4] = {"#version 130\nattribute vec2 pos;\nvoid main() { gl_Position = vec4(pos, 0.0, 1.0); }\n",
                                  "#version 130\nvoid main() { gl_FragColor = vec4(0.0, 1.0, 0.0, 1.0); }\n",
                                  "#version 130\n#extension GL_ARB_texture_multisample : require\nuniform sampler2DMS tex;\nout float v[32];\n"
                                  "void main() { for (int i = 0; i < 32; ++i) v[i] = texelFetch(tex, ivec2(0, 0), i).g; gl_Position = vec4(0.0); }\n",
                                  "#version 130\n#extension GL_ARB_texture_multisample : require\nuniform sampler2DMS tex;\n"
                                  "void main() { gl_FragColor = texelFetch(tex, ivec2(0, 0), int(gl_FragCoord.x)); }\n"};
            GLuint sh[4], prg[3];
            for (int i = 0; i < 4; ++i) {
                sh[i] = glCreateShader(i == 1 || i == 3 ? GL_FRAGMENT_SHADER : GL_VERTEX_SHADER);
                glShaderSource(sh[i], 1, &src[i], nullptr), glCompileShader(sh[i]);
            }
            for (int i = 0; i < 3; ++i) prg[i] = glCreateProgram();
            glAttachShader(prg[0], sh[0]), glAttachShader(prg[0], sh[1]), glLinkProgram(prg[0]);
            const char* names[] = {"v"};
            glAttachShader(prg[1], sh[2]), glAttachShader(prg[1], sh[1]);
            glTransformFeedbackVaryings(prg[1], 1, names, GL_INTERLEAVED_ATTRIBS), glLinkProgram(prg[1]);
            glAttachShader(prg[2], sh[0]), glAttachShader(prg[2], sh[3]), glLinkProgram(prg[2]);
            GLuint buf = 0, tex = 0, fb = 0;
            glGenBuffers(1, &buf), glGenTextures(1, &tex), glGenFramebuffers(1, &fb);
            glBindBuffer(GL_TRANSFORM_FEEDBACK_BUFFER, buf);
            glBufferData(GL_TRANSFORM_FEEDBACK_BUFFER, 128 * kSteps, nullptr, GL_STREAM_DRAW);
            glBindTexture(GL_TEXTURE_2D_MULTISAMPLE, tex);
            glTexImage2DMultisample(GL_TEXTURE_2D_MULTISAMPLE, 4, GL_RGBA8, 1, 1, GL_TRUE);
            glBindFramebuffer(GL_FRAMEBUFFER, fb);
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D_MULTISAMPLE, tex, 0);
            float pos[4][2] = {};
            for (GLuint i = 0; i < 4; ++i) glGetMultisamplefv(GL_SAMPLE_POSITION, i, pos[i]);
            uint8_t px[kSteps][16] = {};
            glClearColor(0, 0, 0, 0);
            glEnableVertexAttribArray(0);
            const float full[3][2] = {{-1, -1}, {3, -1}, {-1, 3}};
            for (int k = 0; k < kSteps; ++k) {
                const float p = -1.0f + float(k) / (kSteps / 2), tri[3][2] = {{p, -1}, {p + 4, -1}, {p, 3}};
                glBindFramebuffer(GL_FRAMEBUFFER, fb), glViewport(0, 0, 1, 1);
                glClear(GL_COLOR_BUFFER_BIT);
                glUseProgram(prg[0]);
                glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, tri), glDrawArrays(GL_TRIANGLES, 0, 3);
                glBindFramebuffer(GL_FRAMEBUFFER, 0);
                glUseProgram(prg[1]);
                glBindBufferRange(GL_TRANSFORM_FEEDBACK_BUFFER, 0, buf, 128 * k, 128);
                glBeginTransformFeedback(GL_POINTS), glDrawArrays(GL_POINTS, 0, 1), glEndTransformFeedback();
                glViewport(0, 0, 4, 1), glUseProgram(prg[2]);
                glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 0, full), glDrawArrays(GL_TRIANGLES, 0, 3);
                glReadPixels(0, 0, 4, 1, GL_RGBA, GL_UNSIGNED_BYTE, px[k]);
            }
            glDisableVertexAttribArray(0);
            const auto* r = static_cast<const float*>(glMapBuffer(GL_TRANSFORM_FEEDBACK_BUFFER, GL_READ_ONLY));
            int bad_vs = 0, bad_fs = 0;
            for (int k = 0; r && k < kSteps; ++k)
                for (int i = 0; i < 4; ++i) {
                    const bool in = pos[i][0] >= float(k) / kSteps;
                    const bool v = r[k * 32 + i] == 1.0f, f = px[k][i * 4 + 1] == 255;
                    if ((bad_vs += v != in, bad_fs += f != in, v != in || f != in) && bad_vs + bad_fs < 12)
                        printf("  step %d sample %d at %d/1000: want %d, recorded %d/1000, drawn %d\n", k, i, int(pos[i][0] * 1000), in,
                               int(r[k * 32 + i] * 1000), px[k][i * 4 + 1]);
                }
            check("multisample_feedback", r && !bad_vs && !bad_fs && glGetError() == GL_NO_ERROR);
            glUnmapBuffer(GL_TRANSFORM_FEEDBACK_BUFFER);
            glBindBufferBase(GL_TRANSFORM_FEEDBACK_BUFFER, 0, 0), glBindTexture(GL_TEXTURE_2D_MULTISAMPLE, 0);
            glDeleteBuffers(1, &buf), glDeleteTextures(1, &tex), glDeleteFramebuffers(1, &fb);
            glUseProgram(0), glViewport(0, 0, g_W, g_H);
            for (GLuint s : sh) glDeleteShader(s);
            for (GLuint p : prg) glDeleteProgram(p);
        }

        if (ext && strstr(ext, "GL_ARB_texture_multisample") && !skipped("multisample_textures", nullptr)) {
            // A slanted edge in multisampled textures: its samples averaged by a shader match the resolve
            const char* fs_s = "#version 130\n#extension GL_ARB_texture_multisample : require\nuniform sampler2DMS t; uniform int n;\n"
                               "void main() { vec4 c = vec4(0.0); for (int i = 0; i < n; ++i) c += texelFetch(t, ivec2(gl_FragCoord.xy), i);"
                               " gl_FragColor = textureSize(t) == ivec2(64) ? c / float(n) : vec4(1.0, 0.0, 1.0, 1.0); }\n";
            const GLuint fs = glCreateShader(GL_FRAGMENT_SHADER), p = glCreateProgram();
            glShaderSource(fs, 1, &fs_s, nullptr), glCompileShader(fs);
            glAttachShader(p, fs), glLinkProgram(p);
            GLuint tex[2] = {}, fb = 0;
            glGenTextures(2, tex), glGenFramebuffers(1, &fb);
            GLint max = 0, linked = 0;
            glGetIntegerv(GL_MAX_COLOR_TEXTURE_SAMPLES, &max);
            glGetProgramiv(p, GL_LINK_STATUS, &linked);
            ok = glGetError() == GL_NO_ERROR && max >= 4;
            if (!ok || !linked) printf("  max samples %d, linked %d\n", max, linked);
            // the step whose commands the server refuses: their errors come with the flush
            auto step = [](int n, int zs, const char* what) {
                glFinish();
                if (const GLenum e = glGetError(); e != GL_NO_ERROR) printf("  %d samples %s: error %x after %s\n", n, zs ? "depth" : "colour", e, what);
            };
            for (int n = 2; n <= max; n *= 2)
                for (int zs = 0; zs < 2; ++zs) {
                    step(n, zs, "the previous case");
                    glBindFramebuffer(GL_FRAMEBUFFER, fb);
                    for (int i = 0; i < 2; ++i) {
                        glBindTexture(GL_TEXTURE_2D_MULTISAMPLE, tex[i]);
                        glTexImage2DMultisample(GL_TEXTURE_2D_MULTISAMPLE, n, i ? GL_DEPTH24_STENCIL8 : GL_RGBA8, 64, 64, GL_TRUE);
                        glFramebufferTexture2D(GL_FRAMEBUFFER, i ? GL_DEPTH_STENCIL_ATTACHMENT : GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D_MULTISAMPLE, tex[i], 0);
                        step(n, zs, i ? "the depth texture" : "the colour texture");
                    }
                    if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
                        printf("  %d samples: framebuffer %x\n", n, glCheckFramebufferStatus(GL_FRAMEBUFFER));
                    ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE && ok;
                    glViewport(0, 0, 64, 64);
                    glMatrixMode(GL_PROJECTION), glPushMatrix(), glLoadIdentity(), glMatrixMode(GL_MODELVIEW);
                    glEnable(GL_DEPTH_TEST), glDepthFunc(GL_ALWAYS);
                    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
                    step(n, zs, "the clear");
                    glColor4f(1, 1, 1, 1);
                    glBegin(GL_TRIANGLES), glVertex3f(-0.9f, -0.8f, -1), glVertex3f(0.8f, -0.7f, -1), glVertex3f(-0.3f, 0.95f, -1), glEnd();
                    step(n, zs, "the triangle");
                    glDisable(GL_DEPTH_TEST), glDepthFunc(GL_LESS);
                    glBindFramebuffer(GL_DRAW_FRAMEBUFFER, 0);
                    glMatrixMode(GL_PROJECTION), glPopMatrix(), glMatrixMode(GL_MODELVIEW);
                    glViewport(0, 0, g_W, g_H);
                    glClear(GL_COLOR_BUFFER_BIT);
                    step(n, zs, "the window clear");
                    glBlitFramebuffer(0, 0, 64, 64, 100, 0, 164, 64, GL_COLOR_BUFFER_BIT, GL_NEAREST);
                    step(n, zs, "the resolve");
                    glBindFramebuffer(GL_FRAMEBUFFER, 0);
                    glBindTexture(GL_TEXTURE_2D_MULTISAMPLE, tex[zs]);
                    glUseProgram(p);
                    GLint got = 0; // may be more than requested
                    glGetTexLevelParameteriv(GL_TEXTURE_2D_MULTISAMPLE, 0, GL_TEXTURE_SAMPLES, &got);
                    ok = got >= n && ok;
                    glUniform1i(glGetUniformLocation(p, "n"), got);
                    step(n, zs, "the uniform");
                    glRecti(0, 0, 64, 64);
                    glUseProgram(0);
                    step(n, zs, "the sampling draw");
                    static uint8_t a[64 * 64 * 4], b[64 * 64 * 4];
                    glReadPixels(0, 0, 64, 64, GL_RGBA, GL_UNSIGNED_BYTE, a);
                    glReadPixels(100, 0, 64, 64, GL_RGBA, GL_UNSIGNED_BYTE, b);
                    int bad = 0, edge = 0, first = -1;
                    for (int i = 0; i < 64 * 64; ++i) {
                        const int want = zs ? 255 - b[i * 4] : b[i * 4]; // depth 0 inside, 1 outside
                        edge += b[i * 4] != 0 && b[i * 4] != 255;
                        if (iabs_val(a[i * 4] - want) <= 2) continue;
                        if (!bad++) first = i;
                    }
                    if (bad || !edge)
                        printf("  %d samples %s: %d pixels differ, %d edge pixels, first (%d, %d) %u, resolved %u\n", n, zs ? "depth" : "colour", bad,
                               edge, first & 63, first / 64, first < 0 ? 0u : a[first * 4], first < 0 ? 0u : b[first * 4]);
                    ok = ok && !bad && edge && glGetError() == GL_NO_ERROR;
                }
            check("multisample_textures", ok);
            glDeleteFramebuffers(1, &fb), glDeleteTextures(2, tex), glDeleteShader(fs), glDeleteProgram(p);
        }
        if (ext && strstr(ext, "GL_ARB_texture_float")) { // more texels than the GL reads at once
            if (const GLenum e = glGetError(); e != GL_NO_ERROR) printf("  error %x pending before tex_image_bands\n", e);
            constexpr int w = 1500, h = 800;
            auto* in = static_cast<float*>(malloc(w * h * 16));
            auto* out = static_cast<float*>(calloc(w * h, 16));
            bool ok = in && out, short_of_memory = !ok;
            for (int i = 0; ok && i < w * h * 4; ++i) in[i] = static_cast<float>((i * 7) % 65521);
            GLuint tex = 0;
            glGenTextures(1, &tex), glBindTexture(GL_TEXTURE_2D, tex);
            if (ok) {
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA32F, w, h, 0, GL_RGBA, GL_FLOAT, in);
                glGetTexImage(GL_TEXTURE_2D, 0, GL_RGBA, GL_FLOAT, out);
                const GLenum err = glGetError();
                int first = -1, n = 0;
                for (int i = 0; i < w * h * 4; ++i)
                    if (memcmp(&in[i], &out[i], 4)) n++, first = first < 0 ? i : first;
                ok = !n && err == GL_NO_ERROR, short_of_memory = err == GL_OUT_OF_MEMORY;
                if (!ok) printf("  error %x, %d floats differ, first at texel (%d, %d) channel %d: %g, read %g\n", err, n,
                                first < 0 ? 0 : first / 4 % w, first < 0 ? 0 : first / 4 / w, first < 0 ? 0 : first % 4,
                                first < 0 ? 0.0 : in[first], first < 0 ? 0.0 : out[first]);
            }
            if (short_of_memory) printf("  no memory\n");
            check("tex_image_bands", ok);
            glDeleteTextures(1, &tex), free(in), free(out);
        }
        if (ext && strstr(ext, "GL_ARB_color_buffer_float")) { // clamped colours of a float target: NaN becomes 0
            GLuint tex = 0, fb = 0;
            glGenTextures(1, &tex), glBindTexture(GL_TEXTURE_2D, tex);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA32F, 8, 8, 0, GL_RGBA, GL_FLOAT, nullptr);
            glGenFramebuffers(1, &fb), glBindFramebuffer(GL_FRAMEBUFFER, fb);
            glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
            glViewport(0, 0, 8, 8);
            auto shader = [](GLenum type, const char* src) {
                const GLuint sh = glCreateShader(type);
                glShaderSource(sh, 1, &src, nullptr), glCompileShader(sh);
                return sh;
            };
            // the vertex colour (pass 0) or the fragment colour (passes 1, 2) is (NaN, 2, -1, 0.5) made at run time
            const char* vs[2] = {"uniform float u_zero; void main() { gl_Position = gl_Vertex;\n"
                                 "  gl_FrontColor = vec4(u_zero / u_zero, 2.0, -1.0, 0.5); }\n",
                                 "void main() { gl_Position = gl_Vertex; }\n"};
            const char* fs[2] = {"void main() { gl_FragColor = gl_Color; }\n",
                                 "uniform float u_zero; void main() { gl_FragColor = vec4(u_zero / u_zero, 2.0, -1.0, 0.5); }\n"};
            bool ok = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
            float clear[4];
            glGetFloatv(GL_COLOR_CLEAR_VALUE, clear);
            // pass 2 is the unclamped control: the shader really makes NaN there
            for (int pass = 0; pass < 3 && ok; ++pass) {
                const int sp = pass ? 1 : 0;
                const GLuint v = shader(GL_VERTEX_SHADER, vs[sp]), f = shader(GL_FRAGMENT_SHADER, fs[sp]), p = glCreateProgram();
                glAttachShader(p, v), glAttachShader(p, f), glLinkProgram(p), glUseProgram(p);
                glUniform1f(glGetUniformLocation(p, "u_zero"), 0.0f);
                glClampColor(GL_CLAMP_FRAGMENT_COLOR, pass == 2 ? GL_FALSE : pass ? GL_TRUE : GL_FIXED_ONLY);
                glClearColor(0.25f, 0.25f, 0.25f, 0.25f), glClear(GL_COLOR_BUFFER_BIT);
                glBegin(GL_QUADS);
                glVertex2f(-1, -1), glVertex2f(1, -1), glVertex2f(1, 1), glVertex2f(-1, 1);
                glEnd();
                float px[8 * 8 * 4];
                glReadPixels(0, 0, 8, 8, GL_RGBA, GL_FLOAT, px);
                const float want[2][4] = {{0.0f, 1.0f, 0.0f, 0.5f}, {0.0f, 2.0f, -1.0f, 0.5f}};
                int bad = -1;
                for (int i = 0; i < 8 * 8 * 4 && bad < 0; ++i)
                    if (pass == 2 && i % 4 == 0 ? px[i] == px[i] : !(px[i] == want[pass == 2][i % 4])) bad = i;
                if (bad >= 0) {
                    uint32_t b;
                    memcpy(&b, &px[bad], 4);
                    printf("  %s: component %d of pixel %d is 0x%08x\n", pass == 2 ? "unclamped" : pass ? "fragment clamp" : "vertex clamp", bad % 4,
                           bad / 4, b);
                    ok = false;
                }
                glUseProgram(0), glDeleteProgram(p), glDeleteShader(v), glDeleteShader(f);
            }
            glClampColor(GL_CLAMP_FRAGMENT_COLOR, GL_FIXED_ONLY), glClearColor(clear[0], clear[1], clear[2], clear[3]);
            glBindFramebuffer(GL_FRAMEBUFFER, 0), glViewport(0, 0, g_W, g_H);
            check("clamp_color_nan", ok && glGetError() == GL_NO_ERROR);
            glDeleteFramebuffers(1, &fb), glDeleteTextures(1, &tex);
        }
        if (ext && strstr(ext, "GL_ARB_framebuffer_object")) { // scaled blits: the part inside the scissor and the window is that of the whole blit
            uint32_t px[16 * 16];
            for (int i = 0; i < 256; ++i) px[i] = 0xff000000u | (i * 0x35a7c1u & 0xffffffu);
            GLuint tex = 0, fb = 0;
            glGenTextures(1, &tex), glBindTexture(GL_TEXTURE_2D, tex);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 16, 16, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
            {
                GLint dfb = -1, rfb = -1, db = -1;
                const GLenum e = glGetError();
                glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &dfb), glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &rfb);
                glGetIntegerv(GL_DRAW_BUFFER, &db);
                if (e != GL_NO_ERROR || dfb || rfb || db != GL_BACK || glIsEnabled(GL_SCISSOR_TEST))
                    printf("  before blit_scaled_clipped: error %x, draw fb %d, read fb %d, draw buffer %x, scissor %d\n", e, dfb, rfb, db,
                           glIsEnabled(GL_SCISSOR_TEST));
            }
            glGenFramebuffers(1, &fb), glBindFramebuffer(GL_READ_FRAMEBUFFER, fb);
            glFramebufferTexture2D(GL_READ_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, tex, 0);
            bool ok = glGetError() == GL_NO_ERROR;
            if (!ok || glCheckFramebufferStatus(GL_READ_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE)
                printf("  read framebuffer %x, error %d\n", glCheckFramebufferStatus(GL_READ_FRAMEBUFFER), !ok);
            for (int k = 0; k < 4; ++k) {
                const GLenum filter = k & 1 ? GL_LINEAR : GL_NEAREST;
                const int sx0 = k & 2 ? 16 : 0, sx1 = 16 - sx0; // mirrored
                static uint8_t whole[90 * 90 * 4], part[90 * 90 * 4];
                glClearColor(0, 0, 0, 1), glClear(GL_COLOR_BUFFER_BIT);
                glBlitFramebuffer(sx0, 0, sx1, 16, 40, 40, 130, 130, GL_COLOR_BUFFER_BIT, filter);
                if (const GLenum e = glGetError(); e != GL_NO_ERROR && !k) printf("  error %x after the clear and the whole blit\n", e);
                glBindFramebuffer(GL_READ_FRAMEBUFFER, 0);
                glReadPixels(40, 40, 90, 90, GL_RGBA, GL_UNSIGNED_BYTE, whole);
                glClear(GL_COLOR_BUFFER_BIT);
                glBindFramebuffer(GL_READ_FRAMEBUFFER, fb);
                glEnable(GL_SCISSOR_TEST), glScissor(53, 61, 47, 38);
                glBlitFramebuffer(sx0, 0, sx1, 16, 40, 40, 130, 130, GL_COLOR_BUFFER_BIT, filter);
                glDisable(GL_SCISSOR_TEST);
                glBindFramebuffer(GL_READ_FRAMEBUFFER, 0);
                glReadPixels(40, 40, 90, 90, GL_RGBA, GL_UNSIGNED_BYTE, part);
                int bad = 0, at = -1;
                for (int y = 0; y < 90; ++y)
                    for (int x = 0; x < 90; ++x)
                        for (int c = 0; c < 3; ++c) {
                            const bool in = x >= 13 && x < 60 && y >= 21 && y < 59;
                            const int i = (y * 90 + x) * 4 + c;
                            const bool b = iabs_val(part[i] - (in ? whole[i] : 0)) > (filter == GL_LINEAR ? 4 : 0);
                            bad += b, at = b && at < 0 ? i : at;
                        }
                if (at >= 0) // the first differing pixel of the scissored blit, window (40, 40) at 0, 0
                    printf("  scissored: first at (%d, %d): part %02x%02x%02x, whole %02x%02x%02x\n", at / 4 % 90, at / 4 / 90,
                           part[at & ~3], part[(at & ~3) + 1], part[(at & ~3) + 2], whole[at & ~3], whole[(at & ~3) + 1], whole[(at & ~3) + 2]);
                const int bad_scissor = bad;
                // off the window to the left and below: pixel (0, 0) is pixel (40, 40) of the whole
                glClear(GL_COLOR_BUFFER_BIT);
                glBindFramebuffer(GL_READ_FRAMEBUFFER, fb);
                glBlitFramebuffer(sx0, 0, sx1, 16, -40, -40, 50, 50, GL_COLOR_BUFFER_BIT, filter);
                glBindFramebuffer(GL_READ_FRAMEBUFFER, 0);
                glReadPixels(0, 0, 50, 50, GL_RGBA, GL_UNSIGNED_BYTE, part);
                at = -1;
                for (int y = 0; y < 50; ++y)
                    for (int x = 0; x < 50; ++x)
                        for (int c = 0; c < 3; ++c) {
                            const int i = (y * 50 + x) * 4 + c, j = ((y + 40) * 90 + x + 40) * 4 + c;
                            const bool b = iabs_val(part[i] - whole[j]) > (filter == GL_LINEAR ? 4 : 0);
                            bad += b, at = b && at < 0 ? i : at;
                        }
                if (at >= 0) {
                    const int x = at / 4 % 50, y = at / 4 / 50, j = ((y + 40) * 90 + x + 40) * 4;
                    printf("  off the window: first at (%d, %d): part %02x%02x%02x, whole %02x%02x%02x\n", x, y, part[at & ~3],
                           part[(at & ~3) + 1], part[(at & ~3) + 2], whole[j], whole[j + 1], whole[j + 2]);
                }
                if (bad) { // and the whole blit's pixel (45, 45) against its texel (8, 8), mirrored (7, 8)
                    const uint32_t t = px[8 * 16 + (k & 2 ? 7 : 8)];
                    printf("  clipped blit %s%s: %d channels differ (%d scissored), whole (45, 45) %02x%02x%02x, texel %02x%02x%02x\n",
                           k & 1 ? "linear" : "nearest", k & 2 ? " mirrored" : "", bad, bad_scissor, whole[(45 * 90 + 45) * 4],
                           whole[(45 * 90 + 45) * 4 + 1], whole[(45 * 90 + 45) * 4 + 2], t & 0xffu, t >> 8 & 0xffu, t >> 16 & 0xffu);
                }
                ok = ok && !bad;
                glBindFramebuffer(GL_READ_FRAMEBUFFER, fb);
            }
            bool edges = true; // unscaled: pixels whose texel lies beyond an edge of the source keep their value
            for (int k = 0; k < 32; ++k) {
                const int x0 = k & 1 ? -5 : 7, y0 = k & 2 ? -3 : 6; // 14 x 13 texels
                const bool mx = k & 4, my = k & 8;
                static uint8_t got[14 * 13 * 4];
                glClearColor(0, 0, 0, 1), glClear(GL_COLOR_BUFFER_BIT);
                glBlitFramebuffer(mx ? x0 + 14 : x0, my ? y0 + 13 : y0, mx ? x0 : x0 + 14, my ? y0 : y0 + 13, 40, 50, 54, 63, GL_COLOR_BUFFER_BIT,
                                  k & 16 ? GL_LINEAR : GL_NEAREST);
                glBindFramebuffer(GL_READ_FRAMEBUFFER, 0);
                glReadPixels(40, 50, 14, 13, GL_RGBA, GL_UNSIGNED_BYTE, got);
                glBindFramebuffer(GL_READ_FRAMEBUFFER, fb);
                int bad = 0;
                for (int y = 0; y < 13; ++y)
                    for (int x = 0; x < 14; ++x) {
                        const int sx = x0 + (mx ? 13 - x : x), sy = y0 + (my ? 12 - y : y);
                        const uint32_t want = sx < 0 || sy < 0 || sx > 15 || sy > 15 ? 0u : px[sy * 16 + sx];
                        for (int c = 0; c < 3; ++c) bad += got[(y * 14 + x) * 4 + c] != (want >> 8 * c & 0xffu);
                    }
                if (bad) printf("  unscaled blit %d beyond the source: %d channels differ\n", k, bad);
                edges = edges && !bad;
            }
            check("blit_beyond_source", edges && glGetError() == GL_NO_ERROR);
            check("blit_scaled_clipped", ok && glGetError() == GL_NO_ERROR);
            glBindFramebuffer(GL_FRAMEBUFFER, 0), glDeleteFramebuffers(1, &fb), glDeleteTextures(1, &tex);
        }
        if (ext && strstr(ext, "GL_ARB_framebuffer_object") && strstr(ext, "GL_ARB_depth_buffer_float")) { // scaled blits of depth, stencil or both
            constexpr int kN = 16, kD = 48; // no sample on the edge of a texel
            static const GLenum fmt[] = {GL_DEPTH24_STENCIL8, GL_DEPTH32F_STENCIL8, GL_DEPTH_COMPONENT16, GL_DEPTH_COMPONENT24, GL_DEPTH_COMPONENT32F};
            static const GLbitfield bits[] = {GL_DEPTH_BUFFER_BIT, GL_STENCIL_BUFFER_BIT, GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT};
            static float z[kN * kN], zo[kD * kD];
            static uint8_t st[kN * kN], so[kD * kD];
            for (int i = 0; i < kN * kN; ++i) z[i] = static_cast<float>(i * 37 % 256) / 256.0f, st[i] = static_cast<uint8_t>(i * 91 + 5);
            bool ok = true, mips = true;
            for (const GLenum f : fmt) {
                const bool packed = f == GL_DEPTH24_STENCIL8 || f == GL_DEPTH32F_STENCIL8;
                GLuint tex[2] = {}, fb[2] = {};
                glGenTextures(2, tex), glGenFramebuffers(2, fb);
                for (int i = 0; i < 2; ++i) {
                    const int n = i ? kD : kN;
                    glBindTexture(GL_TEXTURE_2D, tex[i]);
                    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
                    if (packed) glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(f), n, n, 0, GL_DEPTH_STENCIL, f == GL_DEPTH24_STENCIL8 ? GL_UNSIGNED_INT_24_8 : GL_FLOAT_32_UNSIGNED_INT_24_8_REV, nullptr);
                    else glTexImage2D(GL_TEXTURE_2D, 0, static_cast<GLint>(f), n, n, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
                    glBindFramebuffer(GL_FRAMEBUFFER, fb[i]);
                    glFramebufferTexture2D(GL_FRAMEBUFFER, packed ? GL_DEPTH_STENCIL_ATTACHMENT : GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, tex[i], 0);
                    glDrawBuffer(GL_NONE), glReadBuffer(GL_NONE);
                }
                ok = ok && glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
                // the source is cleared texel by texel
                glBindFramebuffer(GL_FRAMEBUFFER, fb[0]);
                glEnable(GL_SCISSOR_TEST);
                for (int i = 0; i < kN * kN; ++i)
                    glScissor(i % kN, i / kN, 1, 1), glClearDepth(z[i]), glClearStencil(st[i]), glClear(GL_DEPTH_BUFFER_BIT | (packed ? GL_STENCIL_BUFFER_BIT : 0));
                for (int k = 0; k < (packed ? 6 : 2); ++k) {
                    const GLbitfield m = bits[packed ? k / 2 : 0];
                    const bool mirror = k & 1;
                    glDisable(GL_SCISSOR_TEST);
                    glBindFramebuffer(GL_FRAMEBUFFER, fb[1]);
                    glClearDepth(0.25), glClearStencil(0x33), glClear(GL_DEPTH_BUFFER_BIT | (packed ? GL_STENCIL_BUFFER_BIT : 0));
                    glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[0]);
                    glEnable(GL_SCISSOR_TEST), glScissor(3, 5, 31, 29);
                    glBlitFramebuffer(mirror ? kN : 0, 0, mirror ? 0 : kN, kN, 0, 0, kD, kD, m, GL_NEAREST);
                    glBindFramebuffer(GL_READ_FRAMEBUFFER, fb[1]);
                    glReadPixels(0, 0, kD, kD, GL_DEPTH_COMPONENT, GL_FLOAT, zo);
                    if (packed) glReadPixels(0, 0, kD, kD, GL_STENCIL_INDEX, GL_UNSIGNED_BYTE, so);
                    int bad = 0;
                    for (int y = 0; y < kD; ++y)
                        for (int x = 0; x < kD; ++x) {
                            const bool in = x >= 3 && x < 34 && y >= 5 && y < 34;
                            const int sx = (2 * (mirror ? kD - 1 - x : x) + 1) * kN / (2 * kD), i = (2 * y + 1) * kN / (2 * kD) * kN + sx, o = y * kD + x;
                            const float want = in && (m & GL_DEPTH_BUFFER_BIT) ? z[i] : 0.25f, dz = zo[o] - want;
                            bad += dz > 1e-4f || dz < -1e-4f;
                            if (packed) bad += so[o] != (in && (m & GL_STENCIL_BUFFER_BIT) ? st[i] : 0x33);
                        }
                    if (bad) printf("  depth format %x, mask %x%s: %d values differ\n", f, m, mirror ? " mirrored" : "", bad), ok = false;
                }
                glDisable(GL_SCISSOR_TEST);
                glBindFramebuffer(GL_FRAMEBUFFER, 0);
                glBindTexture(GL_TEXTURE_2D, tex[0]);
                if (!packed) { // GL refuses the others
                    glGenerateMipmap(GL_TEXTURE_2D);
                    glGetTexImage(GL_TEXTURE_2D, 1, GL_DEPTH_COMPONENT, GL_FLOAT, zo);
                }
                int bad = 0;
                for (int y = 0; y < kN / 2 && !packed; ++y)
                    for (int x = 0; x < kN / 2; ++x) {
                        const float* q = &z[2 * y * kN + 2 * x];
                        const float dz = zo[y * kN / 2 + x] - (q[0] + q[1] + q[kN] + q[kN + 1]) / 4;
                        bad += dz > 1e-3f || dz < -1e-3f;
                    }
                if (bad) printf("  depth format %x: %d texels of the mipmap are not the average\n", f, bad), mips = false;
                glDeleteFramebuffers(2, fb), glDeleteTextures(2, tex);
            }
            glClearDepth(1.0), glClearStencil(0);
            check("blit_scaled_depth_stencil", ok && glGetError() == GL_NO_ERROR);
            check("depth_mipmap_average", mips);
        }
        gl4_tests(check, skipped), precision_tests(count, skipped, 2);
    }
    run_gl43(nullptr);

    glSwapBuffers(false);
    return summary();
}
