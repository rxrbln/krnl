// Native OpenGL gears demo and frame statistics
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "reference.h"
#include "abi/drm.h"
#include "abi/input.h"
#include "common/math.h"
#include "GL/gl.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace {

struct Options {
    uint32_t frames = 0;
    uint32_t stress = 1;
    uint32_t width = 0, height = 0;
    bool vsync = false;
    bool info = false;
    bool verify = false;
};

bool positive_number(const char* s, uint32_t& result) {
    uint32_t n = 0;
    for (; *s; ++s) {
        if (*s < '0' || *s > '9') return false;
        const uint32_t digit = *s - '0';
        if (n > (UINT32_MAX - digit) / 10u) return false;
        n = n * 10u + digit;
    }
    result = n;
    return n != 0;
}

bool parse_options(int argc, char** argv, Options& opts) {
    for (int i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--vsync")) opts.vsync = true;
        else if (!strcmp(argv[i], "--verify")) opts.verify = true;
        else if (!strcmp(argv[i], "--info")) opts.info = true;
        else if (!strcmp(argv[i], "--size")) {
            if (opts.width || i + 2 >= argc || !positive_number(argv[++i], opts.width) ||
                !positive_number(argv[++i], opts.height) || opts.width > abi::kMaxTexDim || opts.height > abi::kMaxTexDim)
                return false;
        } else if (!strcmp(argv[i], "--stress")) {
            if (++i == argc || !positive_number(argv[i], opts.stress) || opts.stress > 4) return false;
        } else if (!strcmp(argv[i], "--once")) {
            if (opts.frames) return false;
            opts.frames = 1;
        } else if (opts.frames || !positive_number(argv[i], opts.frames)) {
            return false;
        }
    }
    return !opts.verify || argc == 2;
}

struct Point { float x, y; };

Point polar(float radius, float angle) {
    return {radius * usr::cosf(angle), radius * usr::sinf(angle)};
}

void vertex(Point p, float z) {
    glVertex3f(p.x, p.y, z);
}

// The four edges in each pitch are the rising flank, tip, falling flank and gap.
void compile_gear(GLuint list, float radius, float bore, float width, uint32_t teeth) {
    const float pitch = usr::kTwoPi / teeth;
    const float depth = 0.26f * radius * pitch;
    const float root = radius - depth, tip = radius + depth, z = width * 0.5f;
    constexpr float base_half = 0.34f, tip_half = 0.14f;

    glNewList(list, GL_COMPILE);
    glShadeModel(GL_FLAT);
    glBegin(GL_QUADS);
    for (uint32_t i = 0; i < teeth; ++i) {
        const Point edge[] = {
            polar(root, (i - base_half) * pitch), polar(tip, (i - tip_half) * pitch),
            polar(tip, (i + tip_half) * pitch), polar(root, (i + base_half) * pitch),
            polar(root, (i + 1 - base_half) * pitch),
        };
        for (int j = 0; j < 4; ++j) {
            const Point a = edge[j], b = edge[j + 1];
            glNormal3f(b.y - a.y, a.x - b.x, 0);
            vertex(a, z); vertex(a, -z); vertex(b, -z); vertex(b, z);
        }
    }
    glEnd();

    glShadeModel(GL_SMOOTH);
    glBegin(GL_QUAD_STRIP);
    for (uint32_t i = 0; i <= teeth * 2; ++i) {
        const float a = (i / 2 + ((i & 1u) ? base_half : -base_half)) * pitch;
        const Point p = polar(bore, a);
        glNormal3f(-p.x, -p.y, 0);
        vertex(p, -z); vertex(p, z);
    }
    glEnd();

    // Draw the caps last so they cover the inside walls on displays without depth storage.
    glShadeModel(GL_FLAT);
    for (int face = 1; face >= -1; face -= 2) {
        const float plane = face * z;
        glNormal3f(0, 0, static_cast<float>(face));
        glBegin(GL_QUAD_STRIP);
        for (uint32_t i = 0; i <= teeth * 2; ++i) {
            const float a = (i / 2 + ((i & 1u) ? base_half : -base_half)) * pitch;
            vertex(polar(face > 0 ? bore : root, a), plane);
            vertex(polar(face > 0 ? root : bore, a), plane);
        }
        glEnd();
        glBegin(GL_QUADS);
        for (uint32_t i = 0; i < teeth; ++i) {
            vertex(polar(root, (i - face * base_half) * pitch), plane);
            vertex(polar(tip,  (i - face * tip_half) * pitch), plane);
            vertex(polar(tip,  (i + face * tip_half) * pitch), plane);
            vertex(polar(root, (i + face * base_half) * pitch), plane);
        }
        glEnd();
    }
    glShadeModel(GL_SMOOTH);
    glEndList();
}

void draw_gear(GLuint list, float x, float y, float angle, float r, float g, float b) {
    glPushMatrix();
    glTranslatef(x, y, 0);
    glRotatef(angle, 0, 0, 1);
    glColor3f(r, g, b);
    glCallList(list);
    glPopMatrix();
}

struct View {
    float tilt = 20, turn = 28;
};

void draw_scene(GLuint gears, const View& view, float angle, uint32_t stress) {
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glLoadIdentity();
    glTranslatef(0, 0, -28);
    glRotatef(view.tilt, 1, 0, 0);
    glRotatef(view.turn, 0, 1, 0);
    // The two smaller gears rotate twice as fast. Centre a gap on each contact axis.
    const float gap = 18.0f / stress;
    draw_gear(gears + 1, 4.06f, -2, gap - 2 * angle, 0.12f, 0.89f, 0.26f);
    draw_gear(gears, -2, -2, angle, 0.97f, 0.16f, 0.08f);
    draw_gear(gears + 2, -2, 4.06f, 450 - gap - 2 * angle, 0.18f, 0.41f, 1.0f);
}

bool quit_requested(int fd, bool keyboard, View& view) {
    if (!keyboard) {
        char line[32];
        const int n = read(fd, line, sizeof(line));
        return n > 0 && (line[0] == 'q' || line[0] == 'Q' || line[0] == 27);
    }
    abi::InputEvent events[8];
    const int n = read(fd, events, sizeof(events));
    for (int i = 0; i < n / static_cast<int>(sizeof(events[0])); ++i) {
        const auto& ev = events[i];
        if (ev.type != static_cast<uint16_t>(abi::InputEvType::kKey) || ev.value != 1) continue;
        if (ev.ascii == 'q' || ev.ascii == 'Q' || ev.ascii == 27 || ev.code == 1) return true;
        switch (ev.code) {
        case 103: case 0x48: view.tilt += 5; break;
        case 108: case 0x50: view.tilt -= 5; break;
        case 105: case 0x4b: view.turn += 5; break;
        case 106: case 0x4d: view.turn -= 5; break;
        }
    }
    return false;
}

// Only differences between successive readings are used, so the low 32 bits suffice.
bool read_time_us(int fd, uint32_t& us) {
    char buf[96];
    const int n = pread(fd, buf, sizeof(buf), 0);
    for (int i = 0; i + 3 < n; ++i) {
        if (buf[i] != 'u' || buf[i + 1] != 's' || buf[i + 2] != '=') continue;
        if (buf[i + 3] < '0' || buf[i + 3] > '9') return false;
        us = 0;
        for (int j = i + 3; j < n && buf[j] >= '0' && buf[j] <= '9'; ++j) {
            us = us * 10u + (buf[j] - '0');
        }
        return true;
    }
    return false;
}

void report(const char* label, uint32_t frames, double us, uint32_t submissions) {
    const uint32_t fps10 = us > 0 ? static_cast<uint32_t>(frames * 1.0e7 / us + 0.5) : 0;
    const uint32_t ms100 = static_cast<uint32_t>(us / (10.0 * frames) + 0.5);
    const uint32_t calls10 = static_cast<uint32_t>(submissions * 10.0 / frames + 0.5);
    printf("[glgears] %s rendered=%u ms=%u fps=%u.%u ms/frame=%u.%u%u submissions/frame=%u.%u\n",
           label, frames, static_cast<uint32_t>(us / 1000), fps10 / 10, fps10 % 10,
           ms100 / 100, ms100 / 10 % 10, ms100 % 10, calls10 / 10, calls10 % 10);
}

int verify_frames(GLuint gears) {
    constexpr int side = reference::kSide;
    static reference::Pixel pixels[side * side];
    if (glGetWidth() < side || glGetHeight() < side) {
        printf("[glgears] verify=FAIL reason=viewport\n");
        return 1;
    }
    const int x = (static_cast<int>(glGetWidth()) - side) / 2;
    const int y = (static_cast<int>(glGetHeight()) - side) / 2;
    glViewport(x, y, side, side);
    uint32_t first_hash = 0;
    for (unsigned i = 0; i < 3; ++i) {
        const bool rotated = i == 1;
        const unsigned angle = rotated ? 9 : 0;
        draw_scene(gears, View{}, angle, 1);
        glSwapBuffers(false);
        // krnl GL writes opaque RGBA. A zero alpha marks a missing readback.
        memset(pixels, 0, sizeof(pixels));
        glReadPixels(x, y, side, side, GL_RGBA, GL_UNSIGNED_BYTE, pixels);
        const GLenum error = glGetError();
        const auto result = reference::inspect(pixels, rotated);
        printf("[glgears] frame=%u angle=%u hash=%08x red=%u green=%u blue=%u mismatches=%u unread=%u\n",
               i, angle, result.hash, result.red, result.green, result.blue, result.mismatches, result.unread);
        const char* failure = error ? "gl" : result.failure();
        if (i == 0) first_hash = result.hash;
        if (!failure && i == 2 && result.hash != first_hash) failure = "repeat";
        if (failure) {
            printf("[glgears] verify=FAIL frame=%u reason=%s err=%x\n", i, failure, error);
            return 1;
        }
    }
    printf("[glgears] verify=PASS frames=3\n");
    return 0;
}

int run(const Options& opts) {
    const float aspect = opts.verify ? 1.0f : static_cast<float>(opts.width) / opts.height;
    const float half = 2.65f / (aspect < 1 ? aspect : 1);
    glMatrixMode(GL_PROJECTION);
    glFrustum(-half * aspect, half * aspect, -half, half, 10, 50);
    glMatrixMode(GL_MODELVIEW);
    glClearColor(0.015f, 0.02f, 0.035f, 1);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_CULL_FACE);
    glEnable(GL_NORMALIZE);
    glEnable(GL_COLOR_MATERIAL);
    glEnable(GL_LIGHTING);
    glEnable(GL_LIGHT0);
    const GLfloat light[] = {0.35f, 0.65f, 1.0f, 0.0f};
    glLightfv(GL_LIGHT0, GL_POSITION, light);

    const GLuint gears = glGenLists(3);
    if (!gears) {
        printf("[glgears] cannot allocate display lists\n");
        return 1;
    }
    compile_gear(gears, 4, 1, 1, 20 * opts.stress);
    compile_gear(gears + 1, 2, 0.55f, 2, 10 * opts.stress);
    compile_gear(gears + 2, 2, 1.25f, 0.65f, 10 * opts.stress);
    const GLenum error = glGetError();
    if (error) {
        printf("[glgears] list compilation failed err=%x\n", error);
        return 1;
    }

    if (opts.verify) {
        const int status = verify_frames(gears);
        glDeleteLists(gears, 3);
        return status;
    }
    int input = -1;
    bool keyboard = false;
    if (!opts.frames) {
        input = open("/dev/kbd", O_RDONLY);
        keyboard = input >= 0;
        if (!keyboard) input = open("/dev/cons", O_RDONLY | O_NONBLOCK);
        if (input < 0) {
            printf("[glgears] no input device, specify a frame count\n");
            return 1;
        }
        printf("[glgears] %s\n", keyboard ? "arrows rotate, q or Esc quits" : "type q and Enter to quit");
    }

    const int clock = open("/dev/time", O_RDONLY);
    uint32_t now = 0;
    if (clock < 0 || !read_time_us(clock, now)) {
        printf("[glgears] cannot read /dev/time\n");
        return 1;
    }
    View view;
    uint32_t frames = 0, last_frame = 0, last_report = now, last_input = now;
    const uint32_t initial = glGetSubmissionCount();
    uint32_t last_count = initial;
    double elapsed = 0;
    float angle = 0;
    int status = 0;
    while (!opts.frames || frames < opts.frames) {
        draw_scene(gears, view, angle, opts.stress);
        glSwapBuffers(opts.vsync);
        const GLenum err = glGetError();
        if (err) {
            printf("[glgears] render failed err=%x\n", err);
            status = 1;
            break;
        }
        ++frames;
        const uint32_t prev = now;
        if (!read_time_us(clock, now)) {
            printf("[glgears] clock read failed\n");
            status = 1;
            break;
        }
        elapsed += now - prev;
        angle += (now - prev) * 0.00007f;
        while (angle >= 360) angle -= 360;
        if (now - last_report >= 5000000u && frames != opts.frames) {
            report("interval", frames - last_frame, now - last_report, glGetSubmissionCount() - last_count);
            last_frame = frames;
            last_count = glGetSubmissionCount();
            last_report = now;
        }
        if (input >= 0 && now - last_input >= 30000u) {
            last_input = now;
            if (quit_requested(input, keyboard, view)) break;
        }
    }
    if (frames && !status) report("done", frames, elapsed, glGetSubmissionCount() - initial);
    close(clock);
    if (input >= 0) close(input);
    glDeleteLists(gears, 3);
    return status;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    Options opts;
    const bool help = argc == 2 && !strcmp(argv[1], "--help");
    if (help || !parse_options(argc, argv, opts)) {
        printf("usage: glgears [frames | --once] [--vsync] [--size width height] [--stress 1..4] [--info] | glgears --verify\n");
        return help ? 0 : 2;
    }
    // For captures and readback, keep the rendered surface current across swaps.
    if (!glCreateWindowContext(!opts.verify && opts.frames != 1, opts.width, opts.height)) {
        printf("[glgears] cannot create GL context, check gpu-srv\n");
        return 1;
    }
    // A window may occupy only part of a full-size backing buffer.
    GLint viewport[4];
    glGetIntegerv(GL_VIEWPORT, viewport);
    if (viewport[2] <= 0 || viewport[3] <= 0 ||
        (opts.width && (opts.width != uint32_t(viewport[2]) || opts.height != uint32_t(viewport[3])))) {
        printf("[glgears] requested window size unavailable\n");
        glDestroyContext();
        return 1;
    }
    opts.width = viewport[2];
    opts.height = viewport[3];
    printf("[glgears] drv=%s %ux%u hw3d=%u zbuf=%u double=%u vsync_requested=%u stress=%u\n",
           glGetDriverName(), opts.width, opts.height, unsigned(glHasHw3d()),
           unsigned(glHasDepthBuffer()), unsigned(glHasDoubleBuffer()), unsigned(opts.vsync), opts.stress);
    int status = 0;
    if (opts.info) {
        printf("[glgears] OpenGL %s extensions=%s\n", reinterpret_cast<const char*>(glGetString(GL_VERSION)),
               reinterpret_cast<const char*>(glGetString(GL_EXTENSIONS)));
    } else {
        status = run(opts);
    }
    glDestroyContext();
    return status;
}
