// OpenGL Gouraud and textured cube demo application
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/input.h"
#include "abi/wm.h"
#include "common/math.h"
#include "GL/gl.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace {

constexpr uint32_t kTexSide = 64;

// Gold frame, dark bevel, cyan cross-brace and an orange/cobalt checker
GLuint make_texture() {
    static uint8_t px[kTexSide * kTexSide * 4];
    for (uint32_t ty = 0; ty < kTexSide; ++ty)
        for (uint32_t tx = 0; tx < kTexSide; ++tx) {
            const bool border = tx < 4u || tx >= 60u || ty < 4u || ty >= 60u;
            const bool inner = tx < 7u || tx >= 57u || ty < 7u || ty >= 57u;
            const bool diag = (tx + ty >= 61u && tx + ty <= 66u) || (tx >= ty && tx - ty <= 2u) || (ty > tx && ty - tx <= 2u);
            const uint32_t chk = ((tx >> 3) ^ (ty >> 3)) & 1u;
            const uint32_t rgb = border ? 0xE8B838u : inner ? 0x303848u : diag ? 0x28E0FFu : chk ? 0xD85030u : 0x2858B8u;
            uint8_t* p = px + (ty * kTexSide + tx) * 4u;
            p[0] = static_cast<uint8_t>(rgb >> 16), p[1] = static_cast<uint8_t>(rgb >> 8), p[2] = static_cast<uint8_t>(rgb), p[3] = 255;
        }
    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, kTexSide, kTexSide, 0, GL_RGBA, GL_UNSIGNED_BYTE, px);
    return tex;
}

struct Screen {
    float w, h;
    // Pixel position with y down and depth in [0, 1], as a clip coordinate with the given w
    void vertex(float x, float y, float z, float cw = 1.0f) const {
        glVertex4f((2.0f * x / w - 1.0f) * cw, (1.0f - 2.0f * y / h) * cw, (2.0f * z - 1.0f) * cw, cw);
    }
};

void color(uint32_t rgb) {
    glColor3ub(static_cast<GLubyte>(rgb >> 16), static_cast<GLubyte>(rgb >> 8), static_cast<GLubyte>(rgb));
}

void draw_triangles(const Screen& s, float t) {
    const float cx = s.w / 2, cy = s.h / 2, m = s.h < s.w ? s.h : s.w;
    const float r1 = m * 0.38f, r2 = m * 0.26f, r3 = m * 0.14f, orb = m * 0.32f;
    constexpr float kStep120 = usr::kTwoPi / 3.0f;
    glBegin(GL_TRIANGLES);
    // Large RGB triangle in the background
    static constexpr uint32_t kRgb[3] = {0xFF2020u, 0x20FF40u, 0x2060FFu};
    for (uint32_t k = 0; k < 3u; ++k) {
        const float a = t * 0.045f + k * kStep120;
        color(kRgb[k]);
        s.vertex(cx + r1 * usr::cosf(a), cy + r1 * usr::sinf(a), 52000.0f / 65535.0f);
    }
    // CMY triangle tilted in depth, through the cube
    static constexpr uint32_t kCmy[3] = {0x00FFFFu, 0xFF00FFu, 0xFFFF00u};
    for (uint32_t k = 0; k < 3u; ++k) {
        const float a = -t * 0.07f + k * kStep120;
        color(kCmy[k]);
        s.vertex(cx + r2 * usr::cosf(a), cy + r2 * usr::sinf(a), (33000.0f + 11000.0f * usr::cosf(a)) / 65535.0f);
    }
    // Small triangle orbiting the cube in depth
    static constexpr uint32_t kOrb[3] = {0xFFD020u, 0xA020FFu, 0x20FFE0u};
    const float oa = t * 0.06f, ox = cx + orb * usr::cosf(oa), oy = cy + orb * usr::sinf(oa);
    const float oz = (33000.0f + 15000.0f * usr::sinf(oa)) / 65535.0f;
    for (uint32_t k = 0; k < 3u; ++k) {
        const float a = t * 0.12f + k * kStep120;
        color(kOrb[k]);
        s.vertex(ox + r3 * usr::cosf(a), oy + r3 * usr::sinf(a), oz);
    }
    glEnd();
}

// Spinning, perspective-projected, directionally lit textured cube
void draw_cube(const Screen& s, float t, GLuint tex) {
    static constexpr float kCubeV[8][3] = {
        {-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1}, {-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1},
    };
    static constexpr uint8_t kCubeF[6][4] = {{0, 1, 2, 3}, {5, 4, 7, 6}, {4, 0, 3, 7}, {1, 5, 6, 2}, {4, 5, 1, 0}, {3, 2, 6, 7}};
    static constexpr float kCubeN[6][3] = {{0, 0, -1}, {0, 0, 1}, {-1, 0, 0}, {1, 0, 0}, {0, -1, 0}, {0, 1, 0}};
    static constexpr float kUv[4][2] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
    const float sx = usr::sinf(t * 0.031f), cxr = usr::cosf(t * 0.031f), sy = usr::sinf(t * 0.047f),
                cyr = usr::cosf(t * 0.047f), sz = usr::sinf(t * 0.019f), czr = usr::cosf(t * 0.019f);
    auto rot3 = [&](const float* v, float* o) {
        const float y1 = v[1] * cxr - v[2] * sx, z1 = v[1] * sx + v[2] * cxr;
        const float x2 = v[0] * cyr + z1 * sy, z2 = -v[0] * sy + z1 * cyr;
        o[0] = x2 * czr - y1 * sz, o[1] = x2 * sz + y1 * czr, o[2] = z2;
    };
    const float cx = s.w / 2, cy = s.h / 2, focal = (s.h < s.w ? s.h : s.w) * 0.68f;
    float px[8], py[8], pz[8], pw[8];
    for (uint32_t i = 0; i < 8u; ++i) {
        float r[3];
        rot3(kCubeV[i], r);
        pw[i] = r[2] + 3.8f;
        px[i] = cx + r[0] * focal / pw[i], py[i] = cy + r[1] * focal / pw[i];
        const float zn = (pw[i] - 1.8f) / 4.0f;
        pz[i] = zn < 0.0f ? 0.0f : zn > 1.0f ? 1.0f : zn;
    }
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, tex);
    glBegin(GL_QUADS);
    for (uint32_t f = 0; f < 6u; ++f) {
        const uint8_t* q = kCubeF[f];
        if ((px[q[1]] - px[q[0]]) * (py[q[2]] - py[q[0]]) - (py[q[1]] - py[q[0]]) * (px[q[2]] - px[q[0]]) <= 0.0f) continue;
        float n[3];
        rot3(kCubeN[f], n);
        float ndl = n[0] * 0.40f - n[1] * 0.45f - n[2] * 0.79f;
        if (ndl < 0.0f) ndl = 0.0f;
        const float lit = 0.38f + 0.62f * ndl;
        glColor3f(lit, lit, lit);
        for (uint32_t k = 0; k < 4u; ++k) {
            glTexCoord2f(kUv[k][0], kUv[k][1]);
            s.vertex(px[q[k]], py[q[k]], pz[q[k]], pw[q[k]]);
        }
    }
    glEnd();
    glDisable(GL_TEXTURE_2D);
}

bool quit_key(int fd) {
    abi::InputEvent events[8];
    const int n = read(fd, events, sizeof(events));
    for (int i = 0; i < n / static_cast<int>(sizeof(events[0])); ++i) {
        const auto& ev = events[i];
        if (ev.type == static_cast<uint16_t>(abi::InputEvType::kKey) && ev.value == 1 &&
            (ev.ascii == 'q' || ev.ascii == 'Q' || ev.ascii == 27 || ev.code == 1))
            return true;
    }
    return false;
}

bool wm_quit() {
    abi::WmEvent ev{};
    while (glPollWmEvent(&ev, sizeof(ev)) > 0) {
        if (ev.type == static_cast<uint16_t>(abi::WmEvType::kClose)) return true;
        if (ev.type == static_cast<uint16_t>(abi::WmEvType::kKey) && ev.b == 1 &&
            (ev.c == 'q' || ev.c == 'Q' || ev.c == 27 || ev.a == 1))
            return true;
    }
    return false;
}

// Microseconds from /dev/time; only differences are used
bool read_time_us(int fd, uint32_t& us) {
    char buf[96];
    const int n = pread(fd, buf, sizeof(buf), 0);
    for (int i = 0; i + 3 < n; ++i) {
        if (buf[i] != 'u' || buf[i + 1] != 's' || buf[i + 2] != '=') continue;
        us = 0;
        for (int j = i + 3; j < n && buf[j] >= '0' && buf[j] <= '9'; ++j) us = us * 10u + static_cast<uint32_t>(buf[j] - '0');
        return true;
    }
    return false;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    uint32_t frames = 300;
    bool once = false;
    for (int i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--once")) {
            once = true, frames = 1;
        } else if (argv[i][0] >= '0' && argv[i][0] <= '9') {
            uint32_t v = 0;
            for (const char* p = argv[i]; *p >= '0' && *p <= '9'; ++p) v = v * 10u + static_cast<uint32_t>(*p - '0');
            if (v) frames = v;
        } else {
            printf("usage: tri3d [frames | --once]\n");
            return 2;
        }
    }
    glWindowTitle("tri3d");
    if (!glCreateWindowContext(!once, 0, 0)) {
        printf("[tri3d] cannot create GL context, check gpu-srv\n");
        return 1;
    }
    GLint vp[4];
    glGetIntegerv(GL_VIEWPORT, vp);
    const Screen s{static_cast<float>(vp[2]), static_cast<float>(vp[3])};
    GLuint tex = make_texture();
    printf("[tri3d] drv=%s %dx%d hw3d=%u dblbuf=%u zbuf=%u frames=%u\n", glGetDriverName(), vp[2], vp[3],
           unsigned(glHasHw3d()), unsigned(glHasDoubleBuffer()), unsigned(glHasDepthBuffer()), frames);
    glEnable(GL_DEPTH_TEST);
    glClearColor(8 / 255.0f, 12 / 255.0f, 24 / 255.0f, 1.0f);
    const int kbd = once ? -1 : open("/dev/kbd", O_RDONLY);
    const int clock = open("/dev/time", O_RDONLY);
    uint32_t start = 0, now = 0;
    const bool timed = clock >= 0 && read_time_us(clock, start);
    uint32_t rendered = 0;
    while (rendered < frames) {
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        draw_triangles(s, static_cast<float>(rendered));
        draw_cube(s, static_cast<float>(rendered), tex);
        glSwapBuffers(true);
        if (const GLenum err = glGetError()) {
            printf("[tri3d] render failed err=%x\n", err);
            break;
        }
        ++rendered;
        if (wm_quit() || (kbd >= 0 && (rendered & 7u) == 0u && quit_key(kbd))) break;
    }
    if (timed && read_time_us(clock, now)) {
        const uint32_t ms = (now - start) / 1000u;
        printf("[tri3d] done rendered=%u ms=%u fps=%u\n", rendered, ms, ms ? rendered * 1000u / ms : 0u);
    }
    if (clock >= 0) close(clock);
    if (kbd >= 0) close(kbd);
    glDeleteTextures(1, &tex);
    glDestroyContext();
    return 0;
}
