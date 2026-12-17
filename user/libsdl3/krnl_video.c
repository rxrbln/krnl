// SDL3 video backend for krnl's single scanout and process-wide GL context.
// SPDX-License-Identifier: GPL-2.0-only

#include "SDL_internal.h"
#include "video/SDL_sysvideo.h"
#include "video/SDL_rect_c.h"
#include "events/SDL_keyboard_c.h"
#include "events/SDL_mouse_c.h"
#include "events/SDL_windowevents_c.h"
#include "GL/gl.h"

// The build adapts private SDL driver tables and relies on these internal layouts.
#if SDL_VERSION != SDL_VERSIONNUM(3, 4, 22)
#error "Use SDL release-3.4.22 for the krnl backend"
#endif

extern void KRNL_InitInput(int width, int height);
extern void KRNL_QuitInput(void);
extern void KRNL_PumpEvents(SDL_VideoDevice *device);
extern void *KRNL_OpenDisplay(int *width, int *height);
extern void KRNL_CloseDisplay(void *display);
extern Uint32 KRNL_CreateBuffer(void *display, int w, int h);
extern void KRNL_DestroyBuffer(void *display, Uint32 buffer);
extern bool KRNL_Clear(void *display, int x, int y, int w, int h);
extern bool KRNL_Present(void *display, Uint32 buffer, const void *pixels, int pitch,
                         int x, int y, int w, int h, bool vsync);

struct SDL_VideoData {
    void *display;
    int width, height;
    SDL_Window *surface_window;
    SDL_Surface *surface;
    Uint32 buffer;
    SDL_Window *gl_window;
    int swap_interval;
    bool surface_vsync;
};

static bool VideoInit(SDL_VideoDevice *device)
{
    SDL_VideoData *data = device->internal;
    SDL_DisplayMode mode = {0};
    data->display = KRNL_OpenDisplay(&data->width, &data->height);
    if (!data->display) {
        return SDL_SetError("Cannot query krnl /dev/dri/card0");
    }
    mode.w = data->width;
    mode.h = data->height;
    mode.format = SDL_PIXELFORMAT_BGRX32; // gpu-srv uploads use little-endian XRGB8888.
    if (!SDL_AddBasicVideoDisplay(&mode)) {
        return false;
    }
    KRNL_InitInput(data->width, data->height);
    return true;
}

static void VideoQuit(SDL_VideoDevice *device)
{
    KRNL_QuitInput();
    if (device->internal->gl_window) {
        glDestroyContext();
    }
    KRNL_CloseDisplay(device->internal->display);
}

static bool CreateWindow(SDL_VideoDevice *device, SDL_Window *window, SDL_PropertiesID props)
{
    (void)props;
    if (window->next || window->prev) {
        return SDL_SetError("krnl supports one window at a time");
    }
    // Keep the saved geometry in sync when SDL restores a window.
    if (window->undefined_x || (window->flags & SDL_WINDOW_OPENGL))
        window->floating.x = window->windowed.x = window->x = 0;
    if (window->undefined_y || (window->flags & SDL_WINDOW_OPENGL))
        window->floating.y = window->windowed.y = window->y = 0;
    if (window->flags & SDL_WINDOW_OPENGL) {
        window->floating.w = window->windowed.w = window->w = SDL_min(window->w, device->internal->width);
        window->floating.h = window->windowed.h = window->h = SDL_min(window->h, device->internal->height);
    }
    return true;
}

static void ShowWindow(SDL_VideoDevice *device, SDL_Window *window)
{
    (void)device;
    SDL_SetMouseFocus(window);
    if (!(window->flags & SDL_WINDOW_NOT_FOCUSABLE)) {
        SDL_SetKeyboardFocus(window);
    }
}

static void HideWindow(SDL_VideoDevice *device, SDL_Window *window)
{
    (void)device;
    if (SDL_GetMouseFocus() == window) SDL_SetMouseFocus(NULL);
    if (SDL_GetKeyboardFocus() == window) SDL_SetKeyboardFocus(NULL);
}

static void SetWindowSize(SDL_VideoDevice *device, SDL_Window *window)
{
    SDL_VideoData *data = device->internal;
    if (data->gl_window == window) {
        window->last_size_pending = false; // libGL fixes the drawable size at creation.
        return;
    }
    SDL_SendWindowEvent(window, SDL_EVENT_WINDOW_RESIZED, window->pending.w, window->pending.h);
}

static void DestroyFramebuffer(SDL_VideoDevice *device, SDL_Window *window)
{
    SDL_VideoData *data = device->internal;
    if (window != data->surface_window) return;
    data->surface_window = NULL;
    KRNL_DestroyBuffer(data->display, data->buffer);
    data->buffer = 0;
    SDL_DestroySurface(data->surface);
    data->surface = NULL;
}

static bool CreateFramebuffer(SDL_VideoDevice *device, SDL_Window *window,
                              SDL_PixelFormat *format, void **pixels, int *pitch)
{
    SDL_VideoData *data = device->internal;
    DestroyFramebuffer(device, window);
    data->surface = SDL_CreateSurface(window->w, window->h, SDL_PIXELFORMAT_BGRX32);
    if (!data->surface) return false;
    data->surface_window = window;
    data->buffer = KRNL_CreateBuffer(data->display, SDL_min(window->w, data->width),
                                     SDL_min(window->h, data->height));
    if (!data->buffer) {
        DestroyFramebuffer(device, window);
        return SDL_SetError("Cannot allocate krnl scanout buffer");
    }
    *format = data->surface->format;
    *pixels = data->surface->pixels;
    *pitch = data->surface->pitch;
    return true;
}

static bool UpdateFramebuffer(SDL_VideoDevice *device, SDL_Window *window, const SDL_Rect *rects, int count)
{
    SDL_VideoData *data = device->internal;
    SDL_Surface *surface = data->surface;
    SDL_Rect span;
    if (window->flags & SDL_WINDOW_HIDDEN) return true;
    if (!SDL_GetSpanEnclosingRect(surface->w, surface->h, count, rects, &span)) return true;
    // Keep the full software surface, but upload only the visible rows and columns.
    if (window->x <= -surface->w || window->y <= -surface->h ||
        window->x >= data->width || window->y >= data->height) return true;
    const SDL_Rect screen = { -window->x, -window->y, data->width, data->height };
    if (!SDL_GetRectIntersection(&span, &screen, &span)) return true;
    const Uint8 *pixels = (Uint8 *)surface->pixels + (size_t)span.y * surface->pitch + span.x * 4;
    return KRNL_Present(data->display, data->buffer, pixels, surface->pitch,
                        window->x + span.x, window->y + span.y, span.w, span.h, data->surface_vsync)
           || SDL_SetError("krnl framebuffer update failed");
}

static bool SetWindowPosition(SDL_VideoDevice *device, SDL_Window *window)
{
    SDL_VideoData *data = device->internal;
    if (window->flags & SDL_WINDOW_OPENGL) {
        window->last_position_pending = false;
        return SDL_Unsupported();
    }
    const bool redraw = data->surface_window == window && !(window->flags & SDL_WINDOW_HIDDEN);
    if (redraw) {
        const SDL_Rect screen = { 0, 0, data->width, data->height };
        SDL_Rect old = { window->x, window->y, data->surface->w, data->surface->h };
        if (old.x < screen.w && old.y < screen.h && old.x > -old.w && old.y > -old.h &&
            SDL_GetRectIntersection(&old, &screen, &old) &&
            !KRNL_Clear(data->display, old.x, old.y, old.w, old.h)) {
            window->last_position_pending = false;
            return SDL_SetError("Cannot clear previous krnl window position");
        }
    }
    SDL_SendWindowEvent(window, SDL_EVENT_WINDOW_MOVED, window->pending.x, window->pending.y);
    if (!redraw) return true;
    const SDL_Rect full = { 0, 0, data->surface->w, data->surface->h };
    return UpdateFramebuffer(device, window, &full, 1);
}

static bool SetFramebufferVSync(SDL_VideoDevice *device, SDL_Window *window, int vsync)
{
    (void)window;
    if (vsync != 0 && vsync != 1) return SDL_Unsupported();
    device->internal->surface_vsync = vsync != 0;
    return true;
}

static bool GetFramebufferVSync(SDL_VideoDevice *device, SDL_Window *window, int *vsync)
{
    (void)window;
    *vsync = device->internal->surface_vsync;
    return true;
}

static bool LoadGL(SDL_VideoDevice *device, const char *path)
{
    (void)device;
    return !path || SDL_SetError("krnl GL is statically linked");
}

static SDL_FunctionPointer GetProc(SDL_VideoDevice *device, const char *name)
{
    (void)device;
    return (SDL_FunctionPointer)krnl_gl_get_proc_address(name);
}

static void DefaultProfile(SDL_VideoDevice *device, int *mask, int *major, int *minor)
{
    (void)device;
    *mask = 0;
    *major = 1;
    *minor = 5; // Baseline on krnl's fixed-function drivers.
}

static SDL_GLContext CreateContext(SDL_VideoDevice *device, SDL_Window *window)
{
    if (device->internal->gl_window) {
        SDL_SetError("krnl supports one GL context");
        return NULL;
    }
    if (device->gl_config.profile_mask == SDL_GL_CONTEXT_PROFILE_ES ||
        device->gl_config.multisamplebuffers || device->gl_config.stereo ||
        device->gl_config.share_with_current_context) {
        SDL_SetError("Unsupported krnl GL configuration");
        return NULL;
    }
    glContextAttribs(device->gl_config.major_version, device->gl_config.minor_version,
                     device->gl_config.profile_mask == SDL_GL_CONTEXT_PROFILE_CORE,
                     (device->gl_config.flags & SDL_GL_CONTEXT_FORWARD_COMPATIBLE_FLAG) != 0);
    glWindowAlpha(device->gl_config.alpha_size > 0);
    if (!glCreateWindowContext(device->gl_config.double_buffer != 0, window->w, window->h)) {
        SDL_SetError("Cannot create krnl GL %d.%d context",
                     device->gl_config.major_version, device->gl_config.minor_version);
        return NULL;
    }
    device->internal->gl_window = window;
    return (SDL_GLContext)device->internal;
}

static bool MakeCurrent(SDL_VideoDevice *device, SDL_Window *window, SDL_GLContext context)
{
    if (!context) return true;
    return (context == (SDL_GLContext)device->internal && window == device->internal->gl_window)
           || SDL_SetError("Invalid krnl GL context or window");
}

static bool DestroyContext(SDL_VideoDevice *device, SDL_GLContext context)
{
    if (!device->internal->gl_window || context != (SDL_GLContext)device->internal) {
        return SDL_SetError("Invalid krnl GL context");
    }
    glDestroyContext();
    device->internal->gl_window = NULL;
    return true;
}

static bool SetSwapInterval(SDL_VideoDevice *device, int interval)
{
    if (interval != 0 && interval != 1) return SDL_Unsupported();
    device->internal->swap_interval = interval;
    return true;
}

static bool GetSwapInterval(SDL_VideoDevice *device, int *interval)
{
    *interval = device->internal->swap_interval;
    return true;
}

static bool SwapWindow(SDL_VideoDevice *device, SDL_Window *window)
{
    if (device->internal->gl_window != window) return SDL_SetError("No krnl GL context for window");
    glSwapBuffers(device->internal->swap_interval != 0);
    return true;
}

static void DeleteDevice(SDL_VideoDevice *device)
{
    SDL_free(device->internal);
    SDL_free(device);
}

static SDL_VideoDevice *CreateDevice(void)
{
    SDL_VideoDevice *device = SDL_calloc(1, sizeof(*device));
    if (!device) return NULL;
    device->internal = SDL_calloc(1, sizeof(*device->internal));
    if (!device->internal) {
        SDL_free(device);
        return NULL;
    }
    device->VideoInit = VideoInit;
    device->VideoQuit = VideoQuit;
    device->PumpEvents = KRNL_PumpEvents;
    device->CreateSDLWindow = CreateWindow;
    device->ShowWindow = ShowWindow;
    device->HideWindow = HideWindow;
    device->SetWindowPosition = SetWindowPosition;
    device->SetWindowSize = SetWindowSize;
    device->checked_texture_framebuffer = true;
    device->CreateWindowFramebuffer = CreateFramebuffer;
    device->UpdateWindowFramebuffer = UpdateFramebuffer;
    device->DestroyWindowFramebuffer = DestroyFramebuffer;
    device->SetWindowFramebufferVSync = SetFramebufferVSync;
    device->GetWindowFramebufferVSync = GetFramebufferVSync;
    device->GL_LoadLibrary = LoadGL;
    device->GL_GetProcAddress = GetProc;
    device->GL_DefaultProfileConfig = DefaultProfile;
    device->GL_CreateContext = CreateContext;
    device->GL_MakeCurrent = MakeCurrent;
    device->GL_DestroyContext = DestroyContext;
    device->GL_SetSwapInterval = SetSwapInterval;
    device->GL_GetSwapInterval = GetSwapInterval;
    device->GL_SwapWindow = SwapWindow;
    device->free = DeleteDevice;
    return device;
}

VideoBootStrap KRNL_bootstrap = { "krnl", "krnl gpu-srv", CreateDevice, NULL, false };
