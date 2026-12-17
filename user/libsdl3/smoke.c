// Exercise the public SDL3 API in the interactive x86-64 QEMU image.
// SPDX-License-Identifier: GPL-2.0-only
#include <SDL3/SDL.h>
#include <GL/gl.h>
#include <fcntl.h>
#include <stdio.h>
#include <unistd.h>

#define CHECK(expr) do { if (!(expr)) { \
    printf("[sdl3] FAIL %s (%s)\n", #expr, SDL_GetError()); \
    SDL_Quit(); return 1; \
} } while (0)

static int frames(void)
{
    char buf[256];
    int fd = open("/dev/snd/controlC0", O_RDONLY);
    if (fd < 0) return -1;
    ssize_t n = read(fd, buf, sizeof(buf) - 1);
    close(fd);
    if (n <= 0) return -1;
    buf[n] = 0;
    char *p = SDL_strstr(buf, " frames=");
    return p ? SDL_atoi(p + 8) : -1;
}

static bool inject(int fd, const char *cmd)
{
    return write(fd, cmd, SDL_strlen(cmd)) == (ssize_t)SDL_strlen(cmd);
}

int main(void)
{
    printf("[sdl3] version %d\n", SDL_GetVersion());
    CHECK(SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO));
    CHECK(!SDL_strcmp(SDL_GetCurrentVideoDriver(), "krnl"));
    CHECK(!SDL_strcmp(SDL_GetCurrentAudioDriver(), "krnl"));
    SDL_IOStream *file = SDL_IOFromFile("/boot/sdl3smoke", "rb");
    CHECK(file);
    char magic[4];
    CHECK(SDL_ReadIO(file, magic, sizeof(magic)) == sizeof(magic));
    CHECK(!SDL_memcmp(magic, "\177ELF", 4));
    CHECK(SDL_CloseIO(file));
    printf("[sdl3] file I/O OK\n");
    SDL_Window *window;
    SDL_Renderer *renderer;
    CHECK(SDL_CreateWindowAndRenderer("smoke", 320, 240, 0, &window, &renderer));
    CHECK(SDL_SetRenderDrawColor(renderer, 40, 120, 200, 255));
    CHECK(SDL_RenderClear(renderer));
    CHECK(SDL_RenderPresent(renderer));
    CHECK(SDL_SetWindowSize(window, 256, 192));
    int width, height;
    CHECK(SDL_GetWindowSize(window, &width, &height));
    CHECK(width == 256 && height == 192);
    CHECK(SDL_RenderClear(renderer));
    CHECK(SDL_RenderPresent(renderer));
    printf("[sdl3] software present and resize OK\n");

    CHECK(SDL_StartTextInput(window));
    CHECK(SDL_SetWindowRelativeMouseMode(window, true));
    int fd = open("/dev/hidctl", O_WRONLY);
    CHECK(fd >= 0);
    CHECK(inject(fd, "sc 2a 1e 9e aa"));
    CHECK(inject(fd, "ms 09 05 00"));
    CHECK(inject(fd, "ms 08 00 00"));
    close(fd);
    bool key = false, text = false, motion = false, down = false, up = false;
    Uint64 until = SDL_GetTicks() + 1500;
    while (SDL_GetTicks() < until && !(key && text && motion && down && up)) {
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            switch (event.type) {
            case SDL_EVENT_KEY_DOWN:
                if (event.key.scancode == SDL_SCANCODE_A && (event.key.mod & SDL_KMOD_SHIFT)) key = true;
                break;
            case SDL_EVENT_TEXT_INPUT: text |= !SDL_strcmp(event.text.text, "A"); break;
            case SDL_EVENT_MOUSE_MOTION: motion |= event.motion.xrel > 0; break;
            case SDL_EVENT_MOUSE_BUTTON_DOWN: down |= event.button.button == SDL_BUTTON_LEFT; break;
            case SDL_EVENT_MOUSE_BUTTON_UP: up |= event.button.button == SDL_BUTTON_LEFT; break;
            }
        }
        SDL_Delay(5);
    }
    CHECK(key);
    CHECK(text);
    CHECK(motion);
    CHECK(down && up);
    printf("[sdl3] keyboard, text and mouse OK\n");
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);

    window = SDL_CreateWindow("GL", 320, 240, SDL_WINDOW_OPENGL);
    CHECK(window);
    SDL_GLContext ctx = SDL_GL_CreateContext(window);
    CHECK(ctx);
    CHECK(SDL_GL_GetProcAddress("glClear"));
    CHECK(SDL_GL_SetSwapInterval(0));
    glClearColor(0.8f, 0.2f, 0.4f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    Uint8 pixel[4] = {0};
    glReadPixels(1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, pixel);
    CHECK(glGetError() == GL_NO_ERROR);
    CHECK(pixel[0] == 204 && pixel[1] == 51 && pixel[2] == 102);
    CHECK(SDL_GL_SwapWindow(window));
    CHECK(SDL_GL_DestroyContext(ctx));
    SDL_DestroyWindow(window);
    printf("[sdl3] OpenGL OK\n");

    int before = frames();
    CHECK(before >= 0);
    SDL_AudioSpec spec = {SDL_AUDIO_S16, 1, 22050};
    SDL_AudioStream *stream = SDL_OpenAudioDeviceStream(SDL_AUDIO_DEVICE_DEFAULT_PLAYBACK, &spec, NULL, NULL);
    CHECK(stream);
    static Sint16 samples[4096];
    for (int i = 0; i < 4096; ++i) samples[i] = (i % 50 < 25) ? 1600 : -1600;
    CHECK(SDL_PutAudioStreamData(stream, samples, sizeof(samples)));
    CHECK(SDL_FlushAudioStream(stream));
    CHECK(SDL_ResumeAudioStreamDevice(stream));
    until = SDL_GetTicks() + 3000;
    while (SDL_GetAudioStreamQueued(stream) > 0 && SDL_GetTicks() < until) SDL_Delay(10);
    CHECK(SDL_GetAudioStreamQueued(stream) == 0);
    SDL_DestroyAudioStream(stream);
    int after = frames();
    CHECK(after > before);
    printf("[sdl3] PCM OK (%d frames)\n", after - before);
    // Leave a clipped surface on scanout for the host to sample after exit.
    window = SDL_CreateWindow("clip", 320, 240, 0);
    CHECK(window);
    SDL_Surface *surface = SDL_GetWindowSurface(window);
    CHECK(surface);
    CHECK(SDL_FillSurfaceRect(surface, NULL, SDL_MapSurfaceRGB(surface, 40, 120, 200)));
    const SDL_Rect marker = { 100, 60, 32, 32 };
    CHECK(SDL_FillSurfaceRect(surface, &marker, SDL_MapSurfaceRGB(surface, 220, 50, 60)));
    CHECK(SDL_UpdateWindowSurface(window));
    CHECK(SDL_SetWindowPosition(window, -80, 40));
    SDL_DestroyWindow(window);
    SDL_Quit();
    printf("[sdl3] PASS\n");
    return 0;
}
