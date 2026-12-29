// Minimal SDL2 video, OpenGL, input, and audio bridge header for krnl
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>
#include "SDL_audio.h"
#include "SDL_endian.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef int8_t   Sint8;
typedef uint8_t  Uint8;
typedef int16_t  Sint16;
typedef uint16_t Uint16;
typedef int32_t  Sint32;
typedef uint32_t Uint32;
typedef int64_t  Sint64;
typedef uint64_t Uint64;

typedef enum { SDL_FALSE = 0, SDL_TRUE = 1 } SDL_bool;

#define SDL_INIT_TIMER      0x00000001u
#define SDL_INIT_AUDIO      0x00000010u
#define SDL_INIT_VIDEO      0x00000020u
#define SDL_INIT_EVENTS     0x00004000u
#define SDL_INIT_EVERYTHING 0x0000FFFFu

#define SDL_WINDOW_FULLSCREEN 0x00000001u
#define SDL_WINDOW_OPENGL     0x00000002u
#define SDL_WINDOW_SHOWN      0x00000004u
#define SDL_WINDOW_RESIZABLE  0x00000020u

#define SDL_WINDOWPOS_UNDEFINED 0x1FFF0000
#define SDL_WINDOWPOS_CENTERED  0x2FFF0000

#define SDL_PIXELFORMAT_UNKNOWN  0u
#define SDL_PIXELTYPE_PACKED16 5u
#define SDL_PIXELTYPE_PACKED32 6u
#define SDL_PIXELTYPE(f)       (((f) >> 24) & 0x0Fu)
#define SDL_PIXELFORMAT_ARGB8888 ((SDL_PIXELTYPE_PACKED32 << 24) | 0x00032004u)
#define SDL_PIXELFORMAT_RGB888   ((SDL_PIXELTYPE_PACKED32 << 24) | 0x00012004u)

#define SDL_PIXELFORMAT_ABGR8888 0x16762004u
#define SDL_PIXELFORMAT_RGB565   0x15151002u
#define SDL_PIXELFORMAT_RGB24    0x17101803u

#define SDL_RENDERER_SOFTWARE     0x00000001u
#define SDL_RENDERER_ACCELERATED  0x00000002u
#define SDL_RENDERER_PRESENTVSYNC 0x00000004u
#define SDL_TEXTUREACCESS_STATIC 0
#define SDL_TEXTUREACCESS_STREAMING 1

typedef enum {
    SDL_GL_RED_SIZE,
    SDL_GL_GREEN_SIZE,
    SDL_GL_BLUE_SIZE,
    SDL_GL_ALPHA_SIZE,
    SDL_GL_BUFFER_SIZE,
    SDL_GL_DOUBLEBUFFER,
    SDL_GL_DEPTH_SIZE,
    SDL_GL_STENCIL_SIZE,
    SDL_GL_CONTEXT_PROFILE_MASK,
} SDL_GLattr;

#define SDL_GL_CONTEXT_PROFILE_CORE          0x0001
#define SDL_GL_CONTEXT_PROFILE_COMPATIBILITY 0x0002

typedef struct SDL_Window   SDL_Window;
typedef struct SDL_Renderer SDL_Renderer;
typedef struct SDL_Texture  SDL_Texture;
typedef void*               SDL_GLContext;

typedef struct SDL_Rect {
    int x, y, w, h;
} SDL_Rect;

typedef enum {
    SDL_BLENDMODE_NONE  = 0,
    SDL_BLENDMODE_BLEND = 1,
    SDL_BLENDMODE_ADD   = 2,
} SDL_BlendMode;

typedef enum { SDL_ScaleModeNearest = 0, SDL_ScaleModeLinear = 1, SDL_ScaleModeBest = 2 } SDL_ScaleMode;

typedef struct SDL_PixelFormat {
    Uint32 format;
    Uint8  BitsPerPixel;
    Uint8  BytesPerPixel;
    Uint32 Rmask, Gmask, Bmask, Amask;
} SDL_PixelFormat;

typedef struct SDL_Surface {
    Uint32           flags;
    SDL_PixelFormat* format;
    int              w, h, pitch;
    void*            pixels;
} SDL_Surface;

typedef struct SDL_DisplayMode {
    Uint32 format;
    int    w, h, refresh_rate;
    void*  driverdata;
} SDL_DisplayMode;

typedef struct SDL_RendererInfo {
    const char* name;
    Uint32      flags;
    Uint32      num_texture_formats;
    Uint32      texture_formats[16];
    int         max_texture_width;
    int         max_texture_height;
} SDL_RendererInfo;

typedef int32_t SDL_Keycode;
typedef int32_t SDL_Scancode;

enum {
    SDLK_UNKNOWN = 0,
    SDLK_BACKSPACE = '\b',
    SDLK_TAB = '\t',
    SDLK_RETURN = '\r',
    SDLK_ESCAPE = 27,
    SDLK_SPACE = ' ',
    SDLK_EXCLAIM = '!',
    SDLK_QUOTEDBL = '"',
    SDLK_HASH = '#',
    SDLK_DOLLAR = '$',
    SDLK_AMPERSAND = '&',
    SDLK_QUOTE = '\'',
    SDLK_LEFTPAREN = '(',
    SDLK_RIGHTPAREN = ')',
    SDLK_ASTERISK = '*',
    SDLK_PLUS = '+',
    SDLK_COMMA = ',',
    SDLK_MINUS = '-',
    SDLK_PERIOD = '.',
    SDLK_SLASH = '/',
    SDLK_0 = '0', SDLK_1, SDLK_2, SDLK_3, SDLK_4, SDLK_5, SDLK_6, SDLK_7, SDLK_8, SDLK_9,
    SDLK_COLON = ':',
    SDLK_SEMICOLON = ';',
    SDLK_LESS = '<',
    SDLK_EQUALS = '=',
    SDLK_GREATER = '>',
    SDLK_QUESTION = '?',
    SDLK_AT = '@',
    SDLK_LEFTBRACKET = '[',
    SDLK_BACKSLASH = '\\',
    SDLK_RIGHTBRACKET = ']',
    SDLK_CARET = '^',
    SDLK_UNDERSCORE = '_',
    SDLK_BACKQUOTE = '`',
    SDLK_a = 'a', SDLK_b, SDLK_c, SDLK_d, SDLK_e, SDLK_f, SDLK_g, SDLK_h, SDLK_i,
    SDLK_j, SDLK_k, SDLK_l, SDLK_m, SDLK_n, SDLK_o, SDLK_p, SDLK_q, SDLK_r, SDLK_s,
    SDLK_t, SDLK_u, SDLK_v, SDLK_w, SDLK_x, SDLK_y, SDLK_z,
    SDLK_DELETE = 127,

    SDLK_CAPSLOCK = 0x40000039,
    SDLK_F1, SDLK_F2, SDLK_F3, SDLK_F4, SDLK_F5, SDLK_F6,
    SDLK_F7, SDLK_F8, SDLK_F9, SDLK_F10, SDLK_F11, SDLK_F12,
    SDLK_PRINTSCREEN, SDLK_SCROLLLOCK, SDLK_PAUSE, SDLK_INSERT,
    SDLK_HOME, SDLK_PAGEUP, SDLK_END, SDLK_PAGEDOWN,
    SDLK_RIGHT, SDLK_LEFT, SDLK_DOWN, SDLK_UP,
    SDLK_NUMLOCKCLEAR,
    SDLK_KP_DIVIDE, SDLK_KP_MULTIPLY, SDLK_KP_MINUS, SDLK_KP_PLUS, SDLK_KP_ENTER,
    SDLK_KP_1, SDLK_KP_2, SDLK_KP_3, SDLK_KP_4, SDLK_KP_5,
    SDLK_KP_6, SDLK_KP_7, SDLK_KP_8, SDLK_KP_9, SDLK_KP_0,
    SDLK_KP_PERIOD, SDLK_KP_EQUALS,
    SDLK_F13, SDLK_F14, SDLK_F15,
    SDLK_HELP, SDLK_MENU, SDLK_UNDO, SDLK_CLEAR, SDLK_SYSREQ, SDLK_POWER,
    SDLK_LCTRL, SDLK_LSHIFT, SDLK_LALT, SDLK_LGUI,
    SDLK_RCTRL, SDLK_RSHIFT, SDLK_RALT, SDLK_RGUI,
    SDLK_MODE,
    SDLK_PRINT = SDLK_PRINTSCREEN,
    SDLK_BREAK = SDLK_PAUSE,
    SDLK_LSUPER = SDLK_LGUI,
    SDLK_RSUPER = SDLK_RGUI,
    SDLK_LMETA = SDLK_LGUI,
    SDLK_RMETA = SDLK_RGUI,
    SDLK_COMPOSE = SDLK_MENU,
    SDLK_EURO = 0x40000100,
    SDLK_KP0 = SDLK_KP_0,
    SDLK_KP9 = SDLK_KP_9,
};

#define SDL_BUTTON_LEFT   1
#define SDL_BUTTON_MIDDLE 2
#define SDL_BUTTON_RIGHT  3
#define SDL_BUTTON_X1     4
#define SDL_BUTTON_X2     5

enum {
    SDL_QUIT = 0x100,
    SDL_WINDOWEVENT = 0x200,
    SDL_KEYDOWN = 0x300,
    SDL_KEYUP = 0x301,
    SDL_MOUSEMOTION = 0x400,
    SDL_MOUSEBUTTONDOWN = 0x401,
    SDL_MOUSEBUTTONUP = 0x402,
    SDL_MOUSEWHEEL = 0x403,
};

enum {
    SDL_WINDOWEVENT_NONE = 0,
    SDL_WINDOWEVENT_SHOWN = 1,
    SDL_WINDOWEVENT_EXPOSED = 3,
    SDL_WINDOWEVENT_RESIZED = 5,
    SDL_WINDOWEVENT_SIZE_CHANGED = 6,
    SDL_WINDOWEVENT_MAXIMIZED = 8,
    SDL_WINDOWEVENT_RESTORED = 9,
    SDL_WINDOWEVENT_FOCUS_GAINED = 12,
    SDL_WINDOWEVENT_FOCUS_LOST = 13,
    SDL_WINDOWEVENT_CLOSE = 14,
};

typedef struct SDL_Keysym {
    SDL_Scancode scancode;
    SDL_Keycode  sym;
    Uint16       mod;
    Uint32       unused;
} SDL_Keysym;

typedef struct SDL_WindowEvent {
    Uint32 type;
    Uint32 timestamp;
    Uint32 windowID;
    Uint8  event;
    Sint32 data1;
    Sint32 data2;
} SDL_WindowEvent;

typedef struct SDL_KeyboardEvent {
    Uint32     type;
    Uint32     timestamp;
    Uint32     windowID;
    Uint8      state;
    Uint8      repeat;
    SDL_Keysym keysym;
} SDL_KeyboardEvent;

typedef struct SDL_MouseMotionEvent {
    Uint32 type;
    Uint32 timestamp;
    Uint32 windowID;
    Uint32 which;
    Uint32 state;
    Sint32 x, y;
    Sint32 xrel, yrel;
} SDL_MouseMotionEvent;

typedef struct SDL_MouseButtonEvent {
    Uint32 type;
    Uint32 timestamp;
    Uint32 windowID;
    Uint32 which;
    Uint8  button;
    Uint8  state;
    Uint8  clicks;
    Sint32 x, y;
} SDL_MouseButtonEvent;

typedef struct SDL_MouseWheelEvent {
    Uint32 type;
    Uint32 timestamp;
    Uint32 windowID;
    Uint32 which;
    Sint32 x, y;
} SDL_MouseWheelEvent;

typedef union SDL_Event {
    Uint32               type;
    SDL_WindowEvent      window;
    SDL_KeyboardEvent    key;
    SDL_MouseMotionEvent motion;
    SDL_MouseButtonEvent button;
    SDL_MouseWheelEvent  wheel;
} SDL_Event;

int              SDL_Init(Uint32 flags);
int              SDL_InitSubSystem(Uint32 flags);
void             SDL_Quit(void);
const char*      SDL_GetError(void);

int              SDL_GetNumVideoDisplays(void);
int              SDL_GetNumDisplayModes(int displayIndex);
int              SDL_GetDisplayMode(int displayIndex, int modeIndex, SDL_DisplayMode* mode);
int              SDL_GetDesktopDisplayMode(int displayIndex, SDL_DisplayMode* mode);
int              SDL_GetWindowDisplayIndex(SDL_Window* window);

SDL_PixelFormat* SDL_AllocFormat(Uint32 pixel_format);
void             SDL_FreeFormat(SDL_PixelFormat* format);
const char*      SDL_GetPixelFormatName(Uint32 format);
Uint32           SDL_MapRGB(const SDL_PixelFormat* format, Uint8 r, Uint8 g, Uint8 b);
SDL_Surface*     SDL_CreateRGBSurfaceFrom(void* pixels, int width, int height, int depth, int pitch,
                                          Uint32 Rmask, Uint32 Gmask, Uint32 Bmask, Uint32 Amask);
void             SDL_FreeSurface(SDL_Surface* surface);

SDL_Window*      SDL_CreateWindow(const char* title, int x, int y, int w, int h, Uint32 flags);
void             SDL_DestroyWindow(SDL_Window* window);
void             SDL_SetWindowIcon(SDL_Window* window, SDL_Surface* icon);

SDL_Renderer*    SDL_CreateRenderer(SDL_Window* window, int index, Uint32 flags);
void             SDL_DestroyRenderer(SDL_Renderer* renderer);
int              SDL_GetRendererInfo(SDL_Renderer* renderer, SDL_RendererInfo* info);
SDL_Texture*     SDL_CreateTexture(SDL_Renderer* renderer, Uint32 format, int access, int w, int h);
void             SDL_DestroyTexture(SDL_Texture* texture);
int              SDL_UpdateTexture(SDL_Texture* texture, const SDL_Rect* rect, const void* pixels, int pitch);
int              SDL_SetTextureBlendMode(SDL_Texture* texture, SDL_BlendMode mode);
int              SDL_SetTextureScaleMode(SDL_Texture* texture, SDL_ScaleMode mode);
int              SDL_SetTextureAlphaMod(SDL_Texture* texture, Uint8 alpha);
int              SDL_SetTextureColorMod(SDL_Texture* texture, Uint8 r, Uint8 g, Uint8 b);
int              SDL_LockTexture(SDL_Texture* texture, const SDL_Rect* rect, void** pixels, int* pitch);
void             SDL_UnlockTexture(SDL_Texture* texture);
int              SDL_RenderCopy(SDL_Renderer* renderer, SDL_Texture* texture,
                                const SDL_Rect* srcrect, const SDL_Rect* dstrect);
int              SDL_GetRendererOutputSize(SDL_Renderer* renderer, int* w, int* h);
int              SDL_SetRenderDrawColor(SDL_Renderer* renderer, Uint8 r, Uint8 g, Uint8 b, Uint8 a);
int              SDL_SetRenderDrawBlendMode(SDL_Renderer* renderer, SDL_BlendMode mode);
int              SDL_RenderClear(SDL_Renderer* renderer);
int              SDL_RenderFillRect(SDL_Renderer* renderer, const SDL_Rect* rect);
int              SDL_RenderReadPixels(SDL_Renderer* renderer, const SDL_Rect* rect, Uint32 format, void* pixels, int pitch);
void             SDL_RenderPresent(SDL_Renderer* renderer);

int              SDL_GL_SetAttribute(SDL_GLattr attr, int value);
SDL_GLContext    SDL_GL_CreateContext(SDL_Window* window);
void             SDL_GL_DeleteContext(SDL_GLContext context);
int              SDL_GL_MakeCurrent(SDL_Window* window, SDL_GLContext context);
int              SDL_GL_SetSwapInterval(int interval);
void             SDL_GL_SwapWindow(SDL_Window* window);
void*            SDL_GL_GetProcAddress(const char* proc);

int              SDL_PollEvent(SDL_Event* event);
int              SDL_SetRelativeMouseMode(SDL_bool enabled);
SDL_bool         SDL_GetRelativeMouseMode(void);
void             SDL_WarpMouseInWindow(SDL_Window* window, int x, int y);
const char*      SDL_GetKeyName(SDL_Keycode key);
Uint32           SDL_GetTicks(void);
const char*      SDL_GetScancodeName(SDL_Scancode scancode);

#ifdef __cplusplus
}
#endif
