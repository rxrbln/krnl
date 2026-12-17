// Minimal GLUT and EGL proc-address implementation over krnl libGL
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "GL/glut.h"
#include "EGL/egl.h"

namespace {

struct GlutState {
    int          req_w = 160;
    int          req_h = 160;
    unsigned int mode  = GLUT_RGB | GLUT_DOUBLE;
    int          major = 0, minor = 0; // 0: highest compatibility version
    int          profile = 0, flags = 0;
    int          win_id = 0;
    void (*error_fn)(const char*, va_list) = nullptr;
    bool         ctx_open = false;
    bool         redisplay = false;
    void (*display_fn)(void) = nullptr;
    void (*reshape_fn)(int, int) = nullptr;
    void (*keyboard_fn)(unsigned char, int, int) = nullptr;
    void (*special_fn)(int, int, int) = nullptr;
    void (*idle_fn)(void) = nullptr;
};

GlutState g_glut{};

void glut_error(const char* fmt, ...) {
    if (!g_glut.error_fn) return;
    va_list ap;
    va_start(ap, fmt);
    g_glut.error_fn(fmt, ap);
    va_end(ap);
}

} // namespace

extern "C" {

void glutInit(int* /*argcp*/, char** /*argv*/) {}

void glutInitWindowPosition(int /*x*/, int /*y*/) {}

void glutInitWindowSize(int width, int height) {
    if (width > 0) g_glut.req_w = width;
    if (height > 0) g_glut.req_h = height;
}

void glutInitDisplayMode(unsigned int mode) {
    g_glut.mode = mode;
}

void glutInitContextVersion(int major, int minor) { g_glut.major = major, g_glut.minor = minor; }
void glutInitContextProfile(int profile) { g_glut.profile = profile; }
void glutInitContextFlags(int flags) { g_glut.flags = flags; }
void glutInitErrorFunc(void (*func)(const char* fmt, va_list ap)) { g_glut.error_fn = func; }

int glutCreateWindow(const char* /*title*/) {
    if (!g_glut.ctx_open) {
        const bool dbl = (g_glut.mode & GLUT_DOUBLE) != 0u;
        glWindowAlpha((g_glut.mode & GLUT_ALPHA) != 0u ? GL_TRUE : GL_FALSE);
        // Without a profile bit the attribute defaults to core (GLX_ARB_create_context_profile)
        glContextAttribs(g_glut.major, g_glut.minor, (g_glut.profile & GLUT_COMPATIBILITY_PROFILE) == 0,
                         (g_glut.flags & GLUT_FORWARD_COMPATIBLE) != 0);
        glContextDebug((g_glut.flags & GLUT_DEBUG) != 0);
        if (!glCreateWindowContext(dbl, g_glut.req_w, g_glut.req_h)) {
            glut_error("Unable to create OpenGL %d.%d context", g_glut.major, g_glut.minor);
            return 0;
        }
        g_glut.ctx_open = true;
    }
    g_glut.win_id = 1;
    // Set initial viewport to requested window size (clamped to actual framebuffer if larger).
    const int fb_w = static_cast<int>(glGetWidth());
    const int fb_h = static_cast<int>(glGetHeight());
    const int w = (fb_w > 0 && g_glut.req_w > fb_w) ? fb_w : g_glut.req_w;
    const int h = (fb_h > 0 && g_glut.req_h > fb_h) ? fb_h : g_glut.req_h;
    glViewport(0, 0, w, h);
    return g_glut.win_id;
}

void glutDestroyWindow(int win) {
    if (win == g_glut.win_id && g_glut.ctx_open) {
        glDestroyContext();
        g_glut.ctx_open = false;
        g_glut.win_id = 0;
    }
}

void glutDisplayFunc(void (*func)(void)) { g_glut.display_fn = func; }
void glutReshapeFunc(void (*func)(int, int)) { g_glut.reshape_fn = func; }
void glutKeyboardFunc(void (*func)(unsigned char, int, int)) { g_glut.keyboard_fn = func; }
void glutSpecialFunc(void (*func)(int, int, int)) { g_glut.special_fn = func; }
void glutIdleFunc(void (*func)(void)) { g_glut.idle_fn = func; }

void glutMainLoop(void) {
    if (g_glut.reshape_fn) {
        g_glut.reshape_fn(g_glut.req_w, g_glut.req_h);
    }
    if (g_glut.display_fn) {
        g_glut.display_fn();
    }
    while (g_glut.redisplay && g_glut.ctx_open && g_glut.display_fn) {
        g_glut.redisplay = false;
        g_glut.display_fn();
    }
}

void glutSwapBuffers(void) {
    if (g_glut.ctx_open) glSwapBuffers();
}

void glutPostRedisplay(void) {
    g_glut.redisplay = true;
}

int glutGet(GLenum state) {
    switch (state) {
        case GLUT_WINDOW_WIDTH:  return g_glut.req_w;
        case GLUT_WINDOW_HEIGHT: return g_glut.req_h;
        default: return 0;
    }
}

__eglMustCastToProperFunctionPointerType eglGetProcAddress(const char* procname) {
    return reinterpret_cast<__eglMustCastToProperFunctionPointerType>(
        krnl_gl_get_proc_address(procname));
}

} // extern "C"
