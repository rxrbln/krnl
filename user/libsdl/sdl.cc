// Minimal SDL2 bridge over krnl libGL, /dev/kbd, /dev/mouse, and /dev/snd
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "SDL/SDL.h"
#include "GL/gl.h"
#include "abi/input.h"
#include "abi/wm.h"
#include "common/pcm_stream.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/time.h"
#include "libc/unistd.h"

struct SDL_Window {
    int w, h;
    Uint32 flags;
};

namespace {

struct Size {
    int w, h;
    bool operator==(const Size&) const = default;
};

SDL_Window      g_win{};
Size            g_win_screen{}; // when the window was created
Size            g_orig_screen{}; // desktop mode before fullscreen modeset
bool            g_gl_ready = false;
int             g_gl_color_bpp = 0;
int             g_gl_depth_bits = 0;
int             g_gl_stencil_bits = 0;
int             g_swap_interval = 0;
SDL_bool        g_rel_mouse = SDL_FALSE;
int             g_kbd_fd = -1;
int             g_mouse_fd = -1;
alignas(4096) abi::IoRing g_audio_ring;
usr::PcmStream  g_audio;
bool            g_audio_paused = true;
SDL_AudioSpec   g_audio_spec{};
bool            g_sent_focus = false;

constexpr size_t kInputBatchCap = 16;
abi::InputEvent g_kbd_batch[kInputBatchCap]{};
size_t          g_kbd_head = 0;
size_t          g_kbd_count = 0;
abi::InputEvent g_mouse_batch[kInputBatchCap]{};
size_t          g_mouse_head = 0;
size_t          g_mouse_count = 0;
int32_t         g_mouse_pos[2]{};

SDL_Scancode translate_krnl_scancode(const abi::InputEvent& ev) {
    // Map PS/2 Set-1 scancodes to USB HID Usage Page 0x07 (SDL2 SDL_SCANCODE_*).
    switch (ev.code) {
    case 1:   return 41;  // ESCAPE
    case 2:   return 30;  case 3:  return 31;  case 4:  return 32;  case 5:  return 33;  // 1..4
    case 6:   return 34;  case 7:  return 35;  case 8:  return 36;  case 9:  return 37;  // 5..8
    case 10:  return 38;  case 11: return 39;  case 12: return 45;  case 13: return 46;  // 9, 0, -, =
    case 14:  return 42;  // BACKSPACE
    case 15:  return 43;  // TAB
    case 16:  return 20;  case 17: return 26;  case 18: return 8;   case 19: return 21;  // q, w, e, r
    case 20:  return 23;  case 21: return 28;  case 22: return 24;  case 23: return 12;  // t, y, u, i
    case 24:  return 18;  case 25: return 19;  case 26: return 47;  case 27: return 48;  // o, p, [, ]
    case 28:  return 40;  // RETURN
    case 29:  return 224; // LCTRL
    case 30:  return 4;   case 31: return 22;  case 32: return 7;   case 33: return 9;   // a, s, d, f
    case 34:  return 10;  case 35: return 11;  case 36: return 13;  case 37: return 14;  // g, h, j, k
    case 38:  return 15;  case 39: return 51;  case 40: return 52;  case 41: return 53;  // l, ;, ', `
    case 42:  return 225; // LSHIFT
    case 43:  return 49;  // BACKSLASH
    case 44:  return 29;  case 45: return 27;  case 46: return 6;   case 47: return 25;  // z, x, c, v
    case 48:  return 5;   case 49: return 17;  case 50: return 16;  case 51: return 54;  // b, n, m, ,
    case 52:  return 55;  case 53: return 56;  // ., /
    case 54:  return 229; // RSHIFT
    case 55:  return 85;  // KP_MULTIPLY
    case 56:  return 226; // LALT
    case 57:  return 44;  // SPACE
    case 58:  return 57;  // CAPSLOCK
    case 59:  return 58;  case 60: return 59;  case 61: return 60;  case 62: return 61;  // F1..F4
    case 63:  return 62;  case 64: return 63;  case 65: return 64;  case 66: return 65;  // F5..F8
    case 67:  return 66;  case 68: return 67;  // F9, F10
    case 71:  return 74;  // HOME
    case 72:  return 82;  // UP
    case 73:  return 75;  // PAGEUP
    case 74:  return 86;  // KP_MINUS
    case 75:  return 80;  // LEFT
    case 77:  return 79;  // RIGHT
    case 78:  return 87;  // KP_PLUS
    case 79:  return 77;  // END
    case 80:  return 81;  // DOWN
    case 81:  return 78;  // PAGEDOWN
    case 82:  return 73;  // INSERT
    case 83:  return 76;  // DELETE
    case 87:  return 68;  // F11
    case 88:  return 69;  // F12
    case 96:  return 88;  case 98: return 84;  // KP_ENTER, KP_DIVIDE
    case 97:  return 228; case 100: return 230; // RCTRL, RALT
    case 99:  return 70;  case 119: return 72;  // PRINTSCREEN, PAUSE
    case 125: return 227; case 126: return 231; case 127: return 101; // LGUI, RGUI, APPLICATION
    default:  return 0;   // SDL_SCANCODE_UNKNOWN
    }
}

SDL_Keycode translate_krnl_key(const abi::InputEvent& ev) {
    if (ev.ascii >= 0x20 && ev.ascii <= 0x7E) {
        if (ev.ascii >= 'A' && ev.ascii <= 'Z') return static_cast<SDL_Keycode>(ev.ascii - 'A' + 'a');
        return static_cast<SDL_Keycode>(ev.ascii);
    }
    if (ev.ascii == '\r' || ev.ascii == '\n') return SDLK_RETURN;
    if (ev.ascii == '\b' || ev.ascii == 0x7F) return SDLK_BACKSPACE;
    if (ev.ascii == '\t') return SDLK_TAB;
    if (ev.ascii == 27)   return SDLK_ESCAPE;
    switch (ev.code) {
    case 1:   return SDLK_ESCAPE;
    case 2:   return '1';  case 3:  return '2';  case 4:  return '3';  case 5:  return '4';
    case 6:   return '5';  case 7:  return '6';  case 8:  return '7';  case 9:  return '8';
    case 10:  return '9';  case 11: return '0';  case 12: return '-';  case 13: return '=';
    case 14:  return SDLK_BACKSPACE;
    case 15:  return SDLK_TAB;
    case 16:  return 'q';  case 17: return 'w';  case 18: return 'e';  case 19: return 'r';
    case 20:  return 't';  case 21: return 'y';  case 22: return 'u';  case 23: return 'i';
    case 24:  return 'o';  case 25: return 'p';  case 26: return '[';  case 27: return ']';
    case 28:  return SDLK_RETURN;
    case 29:  return SDLK_LCTRL;
    case 30:  return 'a';  case 31: return 's';  case 32: return 'd';  case 33: return 'f';
    case 34:  return 'g';  case 35: return 'h';  case 36: return 'j';  case 37: return 'k';
    case 38:  return 'l';  case 39: return ';';  case 40: return '\''; case 41: return '`';
    case 42:  return SDLK_LSHIFT;
    case 43:  return '\\';
    case 44:  return 'z';  case 45: return 'x';  case 46: return 'c';  case 47: return 'v';
    case 48:  return 'b';  case 49: return 'n';  case 50: return 'm';  case 51: return ',';
    case 52:  return '.';  case 53: return '/';
    case 54:  return SDLK_RSHIFT;
    case 56:  return SDLK_LALT;
    case 57:  return ' ';
    case 59:  return SDLK_F1;
    case 60:  return SDLK_F2;
    case 61:  return SDLK_F3;
    case 62:  return SDLK_F4;
    case 63:  return SDLK_F5;
    case 64:  return SDLK_F6;
    case 65:  return SDLK_F7;
    case 66:  return SDLK_F8;
    case 67:  return SDLK_F9;
    case 68:  return SDLK_F10;
    case 71:  return SDLK_HOME;
    case 72:  return SDLK_UP;
    case 73:  return SDLK_PAGEUP;
    case 75:  return SDLK_LEFT;
    case 77:  return SDLK_RIGHT;
    case 79:  return SDLK_END;
    case 80:  return SDLK_DOWN;
    case 81:  return SDLK_PAGEDOWN;
    case 82:  return SDLK_INSERT;
    case 83:  return SDLK_DELETE;
    case 87:  return SDLK_F11;
    case 88:  return SDLK_F12;
    case 58:  return SDLK_CAPSLOCK;
    case 97:  return SDLK_RCTRL;
    case 99:  return SDLK_PRINTSCREEN;
    case 100: return SDLK_RALT;
    case 119: return SDLK_PAUSE;
    case 125: return SDLK_LGUI;
    case 126: return SDLK_RGUI;
    case 127: return SDLK_MENU;
    default:  return SDLK_UNKNOWN;
    }
}

// /dev/fb<GPU_CARD>/ctl, of the card libGL draws on
const char* fb_ctl() {
    static char path[40];
    const char* card = getenv("GPU_CARD");
    snprintf(path, sizeof(path), "/dev/fb%u/ctl", card ? static_cast<unsigned>(atoi(card)) : 0u);
    return path;
}

// Of the current mode; the framebuffer's ctl begins with <width>x<height>
Size screen_size() {
    char text[32]{};
    const int fd = open(fb_ctl(), O_RDONLY);
    const ssize_t n = fd >= 0 ? read(fd, text, sizeof(text) - 1) : -1;
    if (fd >= 0) close(fd);
    char* end = text;
    const long w = n > 0 ? strtol(text, &end, 10) : 0, h = *end == 'x' ? strtol(end + 1, nullptr, 10) : 0;
    if (w > 0 && h > 0) return {static_cast<int>(w), static_cast<int>(h)};
    if (g_gl_ready && glGetWidth() && glGetHeight()) return {static_cast<int>(glGetWidth()), static_cast<int>(glGetHeight())};
    return {1280, 800};
}

bool set_screen_mode(int w, int h) {
    char cmd[32]{};
    const int len = snprintf(cmd, sizeof(cmd), "mode %d %d", w, h);
    if (len <= 0) return false;
    const int fd = open(fb_ctl(), O_WRONLY);
    if (fd < 0) return false;
    const ssize_t wr = write(fd, cmd, static_cast<size_t>(len));
    close(fd);
    return wr == len;
}

Uint32 sdl_get_ticks_ms() {
    struct timeval tv{};
    gettimeofday(&tv, nullptr);
    return static_cast<Uint32>(static_cast<uint32_t>(tv.tv_sec) * 1000u +
                               static_cast<uint32_t>(tv.tv_usec) / 1000u);
}

void open_input() {
    if (g_kbd_fd < 0)   g_kbd_fd   = open("/dev/kbd", O_RDONLY | O_EXCL | O_CLOEXEC);
    if (g_mouse_fd < 0) g_mouse_fd = open("/dev/mouse", O_RDONLY | O_EXCL | O_CLOEXEC);
}

// The device plays U8 and S16LSB.
void to_device_format(uint8_t* p, uint32_t bytes) {
    const bool wide = g_audio_spec.format & 16u, swap = wide && (g_audio_spec.format & 0x1000u);
    const uint8_t flip = wide == bool(g_audio_spec.format & 0x8000u) ? 0u : 0x80u;
    if (!swap && !flip) return;
    for (uint32_t i = 0; i < bytes; i += 1u + wide) {
        if (const uint8_t first = p[i]; swap) p[i] = p[i + 1], p[i + 1] = first;
        p[i + wide] ^= flip;
    }
}

void pump_audio_slice() {
    if (!g_audio || g_audio_paused || !g_audio_spec.callback) return;
    const uint32_t frame = g_audio.frame(), ahead = static_cast<uint32_t>(g_audio_spec.freq) * 80u / 1000u * frame; // more than a frame of the slower games
    while (g_audio.queued() < ahead) {
        uint32_t bytes = g_audio_spec.size;
        uint8_t* const to = g_audio.room(bytes);
        // TyrQuake's snd_sdl.c wants multiples of channels * bits per sample; fall back to whole frames at ring wrap.
        bytes -= bytes >= 8u * frame ? bytes % (8u * frame) : bytes % frame;
        if (!bytes) return;
        memset(to, g_audio_spec.silence, bytes);
        g_audio_spec.callback(g_audio_spec.userdata, to, static_cast<int>(bytes));
        to_device_format(to, bytes);
        if (!g_audio.commit(g_audio_ring, bytes)) return;
    }
}

} // namespace

extern "C" {

int SDL_Init(Uint32 flags) {
    return SDL_InitSubSystem(flags);
}

int SDL_InitSubSystem(Uint32 flags) {
    if (flags & SDL_INIT_VIDEO) {
        open_input();
    }
    return 0;
}

void SDL_Quit(void) {
    SDL_CloseAudio();
    if (g_kbd_fd >= 0)   { close(g_kbd_fd); g_kbd_fd = -1; }
    if (g_mouse_fd >= 0) { close(g_mouse_fd); g_mouse_fd = -1; }
    g_kbd_head = g_kbd_count = 0;
    g_mouse_head = g_mouse_count = 0;
    if (g_gl_ready)      { glDestroyContext(); g_gl_ready = false; }
    if (g_orig_screen.w > 0 && g_orig_screen.h > 0) {
        const Size cur = screen_size();
        if (cur != g_orig_screen) (void)set_screen_mode(g_orig_screen.w, g_orig_screen.h);
        g_orig_screen = {};
    }
}

const char* SDL_GetError(void) { return ""; }

int SDL_GetNumVideoDisplays(void) { return 1; }
int SDL_GetNumDisplayModes(int /*displayIndex*/) { return 2; }

int SDL_GetDisplayMode(int /*displayIndex*/, int modeIndex, SDL_DisplayMode* mode) {
    if (!mode) return -1;
    mode->format = SDL_PIXELFORMAT_ARGB8888;
    mode->refresh_rate = 60;
    mode->driverdata = nullptr;
    if (modeIndex == 0) {
        const Size screen = screen_size();
        mode->w = screen.w;
        mode->h = screen.h;
    } else {
        mode->w = 640;
        mode->h = 480;
    }
    return 0;
}

int SDL_GetDesktopDisplayMode(int displayIndex, SDL_DisplayMode* mode) {
    return SDL_GetDisplayMode(displayIndex, 0, mode);
}

int SDL_GetWindowDisplayIndex(SDL_Window* /*window*/) { return 0; }

SDL_PixelFormat* SDL_AllocFormat(Uint32 pixel_format) {
    auto* f = static_cast<SDL_PixelFormat*>(calloc(1, sizeof(SDL_PixelFormat)));
    if (!f) return nullptr;
    f->format = pixel_format ? pixel_format : SDL_PIXELFORMAT_ARGB8888;
    f->BitsPerPixel = 32;
    f->BytesPerPixel = 4;
    f->Rmask = 0x00FF0000u;
    f->Gmask = 0x0000FF00u;
    f->Bmask = 0x000000FFu;
    f->Amask = 0xFF000000u;
    return f;
}

void SDL_FreeFormat(SDL_PixelFormat* format) { free(format); }
const char* SDL_GetPixelFormatName(Uint32 /*format*/) { return "SDL_PIXELFORMAT_ARGB8888"; }

Uint32 SDL_MapRGB(const SDL_PixelFormat* /*format*/, Uint8 r, Uint8 g, Uint8 b) {
    return 0xFF000000u | (static_cast<Uint32>(r) << 16) | (static_cast<Uint32>(g) << 8) | b;
}

SDL_Surface* SDL_CreateRGBSurfaceFrom(void* pixels, int width, int height, int depth, int pitch,
                                      Uint32 Rmask, Uint32 Gmask, Uint32 Bmask, Uint32 Amask) {
    auto* s = static_cast<SDL_Surface*>(calloc(1, sizeof(SDL_Surface)));
    if (!s) return nullptr;
    s->format = SDL_AllocFormat(SDL_PIXELFORMAT_ARGB8888);
    if (s->format) {
        s->format->BitsPerPixel = static_cast<Uint8>(depth);
        s->format->BytesPerPixel = static_cast<Uint8>((depth + 7) / 8);
        s->format->Rmask = Rmask; s->format->Gmask = Gmask;
        s->format->Bmask = Bmask; s->format->Amask = Amask;
    }
    s->w = width; s->h = height; s->pitch = pitch; s->pixels = pixels;
    return s;
}

void SDL_FreeSurface(SDL_Surface* surface) {
    if (!surface) return;
    if (surface->format) SDL_FreeFormat(surface->format);
    free(surface);
}

SDL_Window* SDL_CreateWindow(const char* title, int /*x*/, int /*y*/, int w, int h, Uint32 flags) {
    if (title && title[0]) glWindowTitle(title);
    Size screen = screen_size();
    if ((flags & SDL_WINDOW_FULLSCREEN) && w > 0 && h > 0 && (w != screen.w || h != screen.h)) {
        if (g_orig_screen.w == 0) g_orig_screen = screen;
        if (g_gl_ready) {
            glDestroyContext();
            g_gl_ready = false;
        }
        if (set_screen_mode(w, h)) screen = screen_size();
    }
    if ((flags & SDL_WINDOW_FULLSCREEN) || w <= 0 || h <= 0 || w > screen.w || h > screen.h) w = screen.w, h = screen.h;
    if (g_gl_ready && (g_win.w != w || g_win.h != h || g_win_screen != screen)) { // the context holds both sizes
        glDestroyContext();
        g_gl_ready = false;
    }
    g_win = {};
    if (!g_gl_ready) {
        const int depth_req = (g_gl_depth_bits == 16 && g_gl_stencil_bits == 0) ? 16 : 0;
        glWindowBits(g_gl_color_bpp == 16 ? 16 : 0, depth_req);
        g_gl_ready = glCreateWindowContext(GL_TRUE, w, h);
    }
    if (!g_gl_ready) return nullptr;
    g_win = {w, h, flags}, g_win_screen = screen;
    return &g_win;
}

void SDL_DestroyWindow(SDL_Window* /*window*/) {}
void SDL_SetWindowIcon(SDL_Window* /*window*/, SDL_Surface* /*icon*/) {}

int SDL_GL_SetAttribute(SDL_GLattr attr, int value) {
    if (attr == SDL_GL_BUFFER_SIZE) g_gl_color_bpp = value;
    else if (attr == SDL_GL_DEPTH_SIZE) g_gl_depth_bits = value;
    else if (attr == SDL_GL_STENCIL_SIZE) g_gl_stencil_bits = value;
    return 0;
}

SDL_GLContext SDL_GL_CreateContext(SDL_Window* /*window*/) {
    if (!g_gl_ready) g_gl_ready = glCreateContext();
    return g_gl_ready ? reinterpret_cast<SDL_GLContext>(&g_win) : nullptr;
}

void SDL_GL_DeleteContext(SDL_GLContext /*context*/) {}
int SDL_GL_MakeCurrent(SDL_Window* /*window*/, SDL_GLContext /*context*/) { return 0; }
int SDL_GL_SetSwapInterval(int interval) { g_swap_interval = interval; return 0; }

void dump_backbuffer_ppm(const char* path) {
    if (!path || !path[0] || !g_gl_ready) return;
    const int w = static_cast<int>(glGetWidth());
    const int h = static_cast<int>(glGetHeight());
    if (w <= 0 || h <= 0) return;
    auto* rgb = static_cast<uint8_t*>(malloc(static_cast<size_t>(w) * static_cast<size_t>(h) * 3u));
    if (!rgb) return;
    glReadPixels(0, 0, w, h, GL_RGB, GL_UNSIGNED_BYTE, rgb);
    const int dw = (w >= 512) ? (w / 2) : w;
    const int dh = (h >= 384) ? (h / 2) : h;
    const int step = (w >= 512) ? 2 : 1;
    const int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (fd >= 0) {
        char hdr[64]{};
        int p = 0;
        hdr[p++] = 'P'; hdr[p++] = '6'; hdr[p++] = '\n';
        auto put_u = [&](int v) {
            char tmp[16]; int n = 0;
            if (v == 0) tmp[n++] = '0';
            else while (v > 0 && n < 15) { tmp[n++] = static_cast<char>('0' + (v % 10)); v /= 10; }
            while (n > 0) hdr[p++] = tmp[--n];
        };
        put_u(dw); hdr[p++] = ' '; put_u(dh); hdr[p++] = '\n';
        hdr[p++] = '2'; hdr[p++] = '5'; hdr[p++] = '5'; hdr[p++] = '\n';
        (void)write(fd, hdr, static_cast<size_t>(p));
        // glReadPixels is bottom-up; write rows top-down for PPM.
        const size_t src_rb = static_cast<size_t>(w) * 3u;
        const size_t dst_rb = static_cast<size_t>(dw) * 3u;
        auto* rowbuf = static_cast<uint8_t*>(malloc(dst_rb));
        if (rowbuf) {
            for (int dy = 0; dy < dh; ++dy) {
                const int sy = h - 1 - dy * step;
                const uint8_t* rptr = rgb + static_cast<size_t>(sy) * src_rb;
                for (int dx = 0; dx < dw; ++dx) {
                    const uint8_t* sp = rptr + static_cast<size_t>(dx * step) * 3u;
                    rowbuf[dx * 3 + 0] = sp[0];
                    rowbuf[dx * 3 + 1] = sp[1];
                    rowbuf[dx * 3 + 2] = sp[2];
                }
                if (write(fd, rowbuf, dst_rb) <= 0) break;
            }
            free(rowbuf);
        }
        close(fd);
        printf("[sdl] dumped %dx%d -> %s\n", dw, dh, path);
    }
    free(rgb);
}

void SDL_GL_SwapWindow(SDL_Window* /*window*/) {
    static int frame_no = 0;
    static uint64_t fps_t0_us = 0;
    ++frame_no;
    if (frame_no == 10) {
        struct timeval tv{};
        gettimeofday(&tv, nullptr);
        fps_t0_us = static_cast<uint64_t>(tv.tv_sec) * 1000000ULL + static_cast<uint64_t>(tv.tv_usec);
    } else if (frame_no == 110) {
        const char* fe = getenv("KRNL_GL_FPS");
        if (fe && fe[0] == '1') {
            struct timeval tv{};
            gettimeofday(&tv, nullptr);
            const uint64_t now_us = static_cast<uint64_t>(tv.tv_sec) * 1000000ULL + static_cast<uint64_t>(tv.tv_usec);
            const uint32_t dt_ms = static_cast<uint32_t>((now_us - fps_t0_us) / 1000ULL);
            const uint32_t fps10 = (dt_ms > 0u) ? (1000000u / dt_ms) : 0u;
            printf("[sdl] 100 frames in %u ms -> %u.%u fps\n", dt_ms, fps10 / 10u, fps10 % 10u);
            const char* ex = getenv("KRNL_GL_FPS_EXIT");
            if (ex && ex[0] == '1') {
                glDestroyContext();
                exit(0);
            }
        }
    }
    if (frame_no == 25) {
        const char* dp = getenv("KRNL_GL_DUMP");
        if (dp && dp[0]) {
            dump_backbuffer_ppm(dp);
            const char* ex = getenv("KRNL_GL_DUMP_EXIT");
            if (ex && ex[0] == '1') {
                glDestroyContext();
                exit(0);
            }
        }
    }
    if (g_gl_ready) glSwapBuffers(g_swap_interval != 0);
    pump_audio_slice();
}

void* SDL_GL_GetProcAddress(const char* proc) {
    return krnl_gl_get_proc_address(proc);
}

int SDL_PollEvent(SDL_Event* event) {
    if (!event) return 0;
    memset(event, 0, sizeof(*event));
    if (!g_sent_focus) {
        g_sent_focus = true;
        event->type = SDL_WINDOWEVENT;
        event->window.type = SDL_WINDOWEVENT;
        event->window.event = SDL_WINDOWEVENT_FOCUS_GAINED;
        return 1;
    }
    static abi::WmEvent wm_batch[8]{};
    static size_t wm_head = 0, wm_count = 0;
    if (wm_head >= wm_count) {
        const int n = glPollWmEvent(wm_batch, sizeof(wm_batch));
        wm_head = 0;
        wm_count = (n >= static_cast<int>(sizeof(abi::WmEvent))) ? static_cast<size_t>(n) / sizeof(abi::WmEvent) : 0u;
    }
    while (wm_head < wm_count) {
        const abi::WmEvent we = wm_batch[wm_head++];
        const auto wt = static_cast<abi::WmEvType>(we.type);
        if (wt == abi::WmEvType::kClose) {
            event->type = SDL_QUIT;
            return 1;
        }
        if (wt == abi::WmEvType::kFocus) {
            event->type = SDL_WINDOWEVENT;
            event->window.type = SDL_WINDOWEVENT;
            event->window.event = we.a ? SDL_WINDOWEVENT_FOCUS_GAINED : SDL_WINDOWEVENT_FOCUS_LOST;
            return 1;
        }
        if (wt == abi::WmEvType::kResize && we.a > 0 && we.b > 0) {
            g_win.w = we.a;
            g_win.h = we.b;
            event->type = SDL_WINDOWEVENT;
            event->window.type = SDL_WINDOWEVENT;
            event->window.event = SDL_WINDOWEVENT_RESIZED;
            event->window.data1 = we.a;
            event->window.data2 = we.b;
            return 1;
        }
        if (wt == abi::WmEvType::kKey) {
            abi::InputEvent ie{};
            ie.type = static_cast<uint16_t>(abi::InputEvType::kKey);
            ie.code = static_cast<uint16_t>(we.a);
            ie.value = we.b;
            ie.ascii = static_cast<uint8_t>(we.c);
            ie.mods = static_cast<uint8_t>(we.d);
            event->type = ie.value ? SDL_KEYDOWN : SDL_KEYUP;
            event->key.type = event->type;
            event->key.state = ie.value ? 1 : 0;
            event->key.keysym.sym = translate_krnl_key(ie);
            event->key.keysym.scancode = translate_krnl_scancode(ie);
            Uint16 mod = 0;
            if (ie.mods & abi::kModShift) mod |= 0x0001u;
            if (ie.mods & abi::kModCtrl)  mod |= 0x0040u;
            if (ie.mods & abi::kModAlt)   mod |= 0x0100u;
            event->key.keysym.mod = mod;
            return 1;
        }
        if (wt == abi::WmEvType::kPointerBtn) {
            event->type = we.b ? SDL_MOUSEBUTTONDOWN : SDL_MOUSEBUTTONUP;
            event->button.type = event->type;
            event->button.button = static_cast<Uint8>(we.a == 1 ? SDL_BUTTON_RIGHT : we.a == 2 ? SDL_BUTTON_MIDDLE
                                                                 : we.a == 0 ? SDL_BUTTON_LEFT : we.a + 1);
            event->button.x = we.c;
            event->button.y = we.d;
            event->button.state = we.b ? 1 : 0;
            g_mouse_pos[0] = we.c;
            g_mouse_pos[1] = we.d;
            return 1;
        }
        if (wt == abi::WmEvType::kPointerMove) {
            event->type = SDL_MOUSEMOTION;
            event->motion.type = SDL_MOUSEMOTION;
            event->motion.xrel = we.a - g_mouse_pos[0];
            event->motion.yrel = we.b - g_mouse_pos[1];
            event->motion.x = g_mouse_pos[0] = we.a;
            event->motion.y = g_mouse_pos[1] = we.b;
            return 1;
        }
    }
    static uint32_t hid_retry = 0;
    if ((g_kbd_fd < 0 || g_mouse_fd < 0) && (++hid_retry & 63u) == 1u) {
        open_input();
    }
    if (g_kbd_fd >= 0) {
        if (g_kbd_head >= g_kbd_count) {
            const ssize_t n = read(g_kbd_fd, g_kbd_batch, sizeof(g_kbd_batch));
            g_kbd_head = 0;
            g_kbd_count = (n >= static_cast<ssize_t>(sizeof(abi::InputEvent)))
                ? static_cast<size_t>(n) / sizeof(abi::InputEvent) : 0;
        }
        while (g_kbd_head < g_kbd_count) {
            const abi::InputEvent ev = g_kbd_batch[g_kbd_head++];
            if (ev.type == static_cast<uint16_t>(abi::InputEvType::kKey)) {
                event->type = ev.value ? SDL_KEYDOWN : SDL_KEYUP;
                event->key.type = event->type;
                event->key.state = ev.value ? 1 : 0;
                event->key.keysym.sym = translate_krnl_key(ev);
                event->key.keysym.scancode = translate_krnl_scancode(ev);
                Uint16 mod = 0;
                if (ev.mods & abi::kModShift) mod |= 0x0001u;
                if (ev.mods & abi::kModCtrl)  mod |= 0x0040u;
                if (ev.mods & abi::kModAlt)   mod |= 0x0100u;
                event->key.keysym.mod = mod;
                return 1;
            }
        }
    }
    if (g_mouse_fd >= 0) {
        if (g_mouse_head >= g_mouse_count) {
            const ssize_t n = read(g_mouse_fd, g_mouse_batch, sizeof(g_mouse_batch));
            g_mouse_head = 0;
            g_mouse_count = (n >= static_cast<ssize_t>(sizeof(abi::InputEvent)))
                ? static_cast<size_t>(n) / sizeof(abi::InputEvent) : 0;
        }
        while (g_mouse_head < g_mouse_count) {
            const abi::InputEvent ev = g_mouse_batch[g_mouse_head++];
            if (ev.type == static_cast<uint16_t>(abi::InputEvType::kBtn)) {
                event->type = ev.value ? SDL_MOUSEBUTTONDOWN : SDL_MOUSEBUTTONUP;
                event->button.type = event->type;
                event->button.button = static_cast<Uint8>(ev.code == 1 ? SDL_BUTTON_RIGHT : ev.code == 2 ? SDL_BUTTON_MIDDLE
                                                                       : ev.code == 0 ? SDL_BUTTON_LEFT : ev.code + 1);
                event->button.x = g_mouse_pos[0];
                event->button.y = g_mouse_pos[1];
                event->button.state = ev.value ? 1 : 0;
                return 1;
            }
            const bool abs = ev.type == static_cast<uint16_t>(abi::InputEvType::kAbs) && ev.code < 2;
            if (abs || ev.type == static_cast<uint16_t>(abi::InputEvType::kRel)) {
                if (ev.code >= 2) {
                    event->type = SDL_MOUSEWHEEL;
                    event->wheel.type = SDL_MOUSEWHEEL;
                    (ev.code == 2 ? event->wheel.y : event->wheel.x) = ev.value;
                } else {
                    event->type = SDL_MOUSEMOTION;
                    event->motion.type = SDL_MOUSEMOTION;
                    const int32_t size = ev.code ? g_win.h : g_win.w;
                    int32_t& pos = g_mouse_pos[ev.code];
                    const int32_t to = abs ? static_cast<int32_t>(static_cast<int64_t>(ev.value) * (size - 1) / 65535) : pos + ev.value;
                    (ev.code ? event->motion.yrel : event->motion.xrel) = to - pos;
                    pos = to < 0 ? 0 : to >= size ? size - 1 : to;
                    event->motion.x = g_mouse_pos[0];
                    event->motion.y = g_mouse_pos[1];
                }
                return 1;
            }
        }
    }
    return 0;
}

int SDL_SetRelativeMouseMode(SDL_bool enabled) { g_rel_mouse = enabled; return 0; }
SDL_bool SDL_GetRelativeMouseMode(void) { return g_rel_mouse; }
void SDL_WarpMouseInWindow(SDL_Window* /*window*/, int /*x*/, int /*y*/) {}
const char* SDL_GetKeyName(SDL_Keycode /*key*/) { return ""; }
const char* SDL_GetScancodeName(SDL_Scancode /*scancode*/) { return ""; }

Uint32 SDL_GetTicks(void) { return sdl_get_ticks_ms(); }

int SDL_OpenAudio(SDL_AudioSpec* desired, SDL_AudioSpec* obtained) {
    if (!desired) return -1;
    SDL_CloseAudio();
    const uint32_t bits = desired->format & 0xFFu;
    if ((bits != 8u && bits != 16u) || desired->freq <= 0 || !desired->channels) return -1;
    usr::ring_init(g_audio_ring);
    if (g_audio.open(g_audio_ring, "/dev/snd/pcmC0D0p", {static_cast<uint32_t>(desired->freq), desired->channels, static_cast<uint16_t>(bits)}) < 0) return -1;
    g_audio_spec = *desired;
    g_audio_spec.samples = 512;
    g_audio_spec.silence = desired->format & 0x8000u ? 0u : 0x80u;
    g_audio_spec.size = 512u * g_audio.frame();
    if (obtained) *obtained = g_audio_spec;
    return 0;
}

void SDL_PauseAudio(int pause_on) {
    g_audio_paused = (pause_on != 0);
}
void SDL_LockAudio(void) {}
void SDL_UnlockAudio(void) {}
void SDL_CloseAudio(void) {
    g_audio_paused = true;
    if (g_audio) g_audio.close(g_audio_ring);
}

} // extern "C"
