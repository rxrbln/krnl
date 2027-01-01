// OpenGL contexts without a window for the test and the benchmark of lib/gfx, by EGL loaded at run time
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "gfx/gl.h"

#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <string>
#include <vector>

namespace gfx_test {

enum : int {
    kEglNone = 0x3038, kEglSurfaceType = 0x3033, kEglPbufferBit = 1, kEglRenderableType = 0x3040, kEglOpenglBit = 8, kEglRed = 0x3024,
    kEglAlpha = 0x3021, kEglStencil = 0x3026, kEglWidth = 0x3057, kEglHeight = 0x3056, kEglMajor = 0x3098, kEglMinor = 0x30FB,
    kEglProfile = 0x30FD, kEglCore = 1, kEglCompat = 2, kEglExtensions = 0x3055, kEglVendor = 0x3053,
};
enum : unsigned { kEglOpenglApi = 0x30A2, kEglPlatformDevice = 0x313F };

struct Egl {
    using P = void*;
    P    lib = nullptr;
    P    (*get_proc)(const char*) = nullptr;
    P    (*get_display)(P) = nullptr;
    int  (*initialize)(P, int*, int*) = nullptr;
    int  (*terminate)(P) = nullptr;
    int  (*bind_api)(unsigned) = nullptr;
    int  (*choose)(P, const int*, P*, int, int*) = nullptr;
    P    (*pbuffer)(P, P, const int*) = nullptr;
    P    (*create)(P, P, P, const int*) = nullptr;
    int  (*destroy)(P, P) = nullptr;
    int  (*current)(P, P, P, P) = nullptr;
    const char* (*query)(P, int) = nullptr;
    int  (*query_devices)(int, P*, int*) = nullptr;               // EGL_EXT_device_enumeration
    P    (*platform_display)(unsigned, P, const int*) = nullptr;  // EGL_EXT_platform_base

    template <class F> static bool set(F& f, void* sym) {
        static_assert(sizeof(f) == sizeof(sym));
        std::memcpy(&f, &sym, sizeof(f));
        return sym != nullptr;
    }
    bool load() {
        lib = dlopen("libEGL.so.1", RTLD_NOW | RTLD_GLOBAL);
        const bool ok = lib && set(get_proc, dlsym(lib, "eglGetProcAddress")) && set(get_display, dlsym(lib, "eglGetDisplay")) &&
            set(initialize, dlsym(lib, "eglInitialize")) && set(terminate, dlsym(lib, "eglTerminate")) && set(bind_api, dlsym(lib, "eglBindAPI")) &&
            set(choose, dlsym(lib, "eglChooseConfig")) && set(pbuffer, dlsym(lib, "eglCreatePbufferSurface")) &&
            set(create, dlsym(lib, "eglCreateContext")) && set(destroy, dlsym(lib, "eglDestroyContext")) &&
            set(current, dlsym(lib, "eglMakeCurrent")) && set(query, dlsym(lib, "eglQueryString"));
        if (!ok) return false;
        set(query_devices, get_proc("eglQueryDevicesEXT"));
        set(platform_display, get_proc("eglGetPlatformDisplayEXT"));
        return true;
    }
    std::vector<P> displays() const { // one for each device, or the default one
        std::vector<P> out;
        int n = 0;
        if (query_devices && platform_display && query_devices(0, nullptr, &n) && n > 0) {
            std::vector<P> dev(static_cast<size_t>(n));
            query_devices(n, dev.data(), &n);
            for (int i = 0; i < n; ++i)
                if (P d = platform_display(kEglPlatformDevice, dev[static_cast<size_t>(i)], nullptr)) out.push_back(d);
        }
        if (out.empty()) out.push_back(get_display(nullptr));
        return out;
    }
};

struct Context {
    Egl&  egl;
    void *display = nullptr, *config = nullptr, *surface = nullptr, *context = nullptr;
    explicit Context(Egl& e) : egl(e) {}
    Context(const Context&) = delete;
    Context& operator=(const Context&) = delete;
    ~Context() { close(); }

    // major 0: whatever the driver gives
    bool open(void* dpy, int major = 0, int minor = 0, bool core = false) {
        int a = 0, b = 0, n = 0;
        display = dpy;
        if (!dpy || !egl.initialize(dpy, &a, &b) || !egl.bind_api(kEglOpenglApi)) return false;
        const int want[] = {kEglSurfaceType, kEglPbufferBit, kEglRenderableType, kEglOpenglBit, kEglRed, 8, kEglAlpha, 8, kEglStencil, 8, kEglNone};
        if (!egl.choose(dpy, want, &config, 1, &n) || n < 1) return false;
        const int size[] = {kEglWidth, 64, kEglHeight, 64, kEglNone};
        surface = egl.pbuffer(dpy, config, size);
        return surface && open_context(major, minor, core);
    }
    bool open_context(int major = 0, int minor = 0, bool core = false) {
        const int attr[] = {kEglMajor, major, kEglMinor, minor, kEglProfile, core ? kEglCore : kEglCompat, kEglNone};
        context = egl.create(display, config, nullptr, major ? attr : nullptr);
        return context && egl.current(display, surface, surface, context);
    }
    void close_context() {
        if (!context) return;
        egl.current(display, nullptr, nullptr, nullptr);
        egl.destroy(display, context);
        context = nullptr;
    }
    void close() {
        close_context();
        if (surface) egl.terminate(display);
        surface = nullptr;
    }
};

inline gfx::GlTable load_table(const Egl& egl) {
    gfx::GlTable t;
    void* gl = dlopen("libGL.so.1", RTLD_NOW | RTLD_GLOBAL);
    if (!gl) gl = dlopen("libOpenGL.so.0", RTLD_NOW | RTLD_GLOBAL);
    const auto get = [&](const char* name) {
        void* p = gl ? dlsym(gl, name) : nullptr;
        return p ? p : egl.get_proc(name);
    };
#define GFX_LOAD(r, n, a) Egl::set(t.n, get("gl" #n));
    GFX_GL_FUNCTIONS(GFX_LOAD)
    GFX_GL_OPTIONAL(GFX_LOAD)
#undef GFX_LOAD
    const unsigned char* version = t.GetString ? t.GetString(0x1F02) : nullptr;
    if (!version || std::atof(reinterpret_cast<const char*>(version)) < 4.5) t.GetGraphicsResetStatus = nullptr;
    return t;
}

} // namespace gfx_test
