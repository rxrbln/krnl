// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include <GL/gl.h>
#include <stdio.h>

static int checks, errors, frame;
static const unsigned char colors[][3] = {
    {18, 75, 231}, {190, 46, 17}, {65, 205, 123}, {33, 91, 41}, {174, 88, 207}
};

static void clear(int c, float z, GLbitfield bits) {
    glClearColor(colors[c][0]/255.f, colors[c][1]/255.f, colors[c][2]/255.f, 1);
    glClearDepth(z);
    glClear(bits);
}

static void draw(int c, float z) {
    glColor4f(colors[c][0]/255.f, colors[c][1]/255.f, colors[c][2]/255.f, 1);
    z = 2 * z - 1;
    glBegin(GL_TRIANGLE_STRIP);
    glVertex3f(-1, -1, z); glVertex3f(1, -1, z);
    glVertex3f(-1, 1, z); glVertex3f(1, 1, z);
    glEnd();
}

static void sample(const char *phase, int x, int y, int c, float z) {
    unsigned char p[4] = {0};
    float got = -1;
    glReadPixels(x, y, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, p);
    glReadPixels(x, y, 1, 1, GL_DEPTH_COMPONENT, GL_FLOAT, &got);
    unsigned err = glGetError();
    ++checks;
    if (err || p[0] != colors[c][0] || p[1] != colors[c][1] || p[2] != colors[c][2] ||
        !(got >= z-0.00001f && got <= z+0.00001f)) {
        if (++errors <= 12)
            printf("frame=%d %s (%d,%d) rgb=%u,%u,%u want=%u,%u,%u z1000=%d want=%d error=%x\n",
                   frame, phase, x, y, p[0], p[1], p[2], colors[c][0], colors[c][1], colors[c][2],
                   (int)(got*1000), (int)(z*1000), err);
    }
}

int main(void) {
    if (!glCreateWindowContext(GL_TRUE, 0, 0)) {
        puts("probe: context failed");
        return 1;
    }
    glViewport(0, 0, 1920, 1080);
    glEnable(GL_DEPTH_TEST);
    glDisable(GL_DITHER);
    const GLbitfield both = GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT;
    const float depths[] = {1.f, 0.f, .625f};
    for (frame = 0; frame < 12; ++frame) {
        float z = depths[frame % 3];
        int base = frame % 3, pass = (base + 1) % 3;
        int reverse = z == 0.f;
        float near = reverse ? .75f : .25f;
        glDepthFunc(reverse ? GL_GREATER : GL_LESS);
        glDisable(GL_SCISSOR_TEST);
        clear(base, z, both);
        // Even frames check untouched metadata. Odd frames draw directly after the clear.
        if (!(frame & 1)) {
            sample("full", 0, 0, base, z);
            sample("full", 1919, 1079, base, z);
        }
        glEnable(GL_SCISSOR_TEST);
        glScissor(23, 37, 1753, 987);
        draw(pass, near);
        draw(4, .5f); // rejected throughout this scissor
        sample("outside", 22, 37, base, z);
        sample("bottom", 23, 36, base, z);
        sample("inside", 23, 37, pass, near);
        sample("inside", 1775, 1023, pass, near);
        sample("outside", 1776, 1023, base, z);
        sample("outside", 1775, 1024, base, z);
        // Readback must leave both attachments usable by subsequent draws.
        glScissor(127, 127, 387, 259);
        clear(3, z, GL_DEPTH_BUFFER_BIT);
        sample("z-only", 128, 128, pass, z);
        draw(3, .5f);
        sample("after-z", 513, 385, 3, .5f);
        sample("after-z", 514, 385, pass, near);
        glScissor(255, 255, 65, 65);
        clear(4, 1.f, GL_COLOR_BUFFER_BIT);
        draw(base, reverse ? .25f : .75f); // rejected, color clear must preserve Z
        sample("color-only", 255, 255, 4, .5f);
        sample("color-only", 319, 319, 4, .5f);
        sample("color-only", 320, 319, 3, .5f);
        clear(3, z, both);
        draw(pass, near);
        sample("partial", 256, 256, pass, near);
        sample("partial", 254, 255, 3, .5f);
        // Present a fresh GPU write without intervening CPU readback.
        glDisable(GL_SCISSOR_TEST);
        clear(base, z, both);
        glEnable(GL_SCISSOR_TEST);
        glScissor(23, 37, 1753, 987);
        draw(pass, near);
        glSwapBuffers(frame < 6 ? GL_FALSE : GL_TRUE);
        unsigned err = glGetError();
        if (err) { printf("swap frame=%d error=%x\n", frame, err); ++errors; }
    }
    glFinish();
    if (glGetError()) ++errors;
    printf("probe: frames=%d checks=%d errors=%d\n", frame, checks, errors);
    glDestroyContext();
    return errors != 0;
}
