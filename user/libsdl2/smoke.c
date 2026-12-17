// Exercise the public SDL2 API in the interactive x86-64 QEMU image.
// SPDX-License-Identifier: GPL-2.0-only
#include <SDL2/SDL.h>
#include <stdbool.h>
#include <GL/gl.h>
#include <fcntl.h>
#include <stdio.h>
#include <unistd.h>

#define CHECK(expr) do { if (!(expr)) { \
    printf("[sdl2] FAIL %s (%s)\n", #expr, SDL_GetError()); \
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
    SDL_version version;
    SDL_GetVersion(&version);
    printf("[sdl2] version %d.%d.%d\n", version.major, version.minor, version.patch);
    CHECK(version.major == 2 && version.minor == SDL_MINOR_VERSION && version.patch == SDL_PATCHLEVEL);
    CHECK(!SDL_strcmp(SDL_GetPlatform(), "krnl"));
    CHECK(SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO) == 0);
    CHECK(!SDL_strcmp(SDL_GetCurrentVideoDriver(), "krnl"));
    CHECK(!SDL_strcmp(SDL_GetCurrentAudioDriver(), "krnl"));
    SDL_RWops *file = SDL_RWFromFile("/boot/sdl2smoke", "rb");
    CHECK(file);
    char magic[4];
    CHECK(SDL_RWread(file, magic, 1, sizeof(magic)) == sizeof(magic));
    CHECK(!SDL_memcmp(magic, "\177ELF", 4));
    CHECK(SDL_RWclose(file) == 0);
    printf("[sdl2] file I/O OK\n");

    SDL_Window *window = SDL_CreateWindow("smoke", 0, 0, 320, 240, SDL_WINDOW_SHOWN);
    CHECK(window);
    SDL_Renderer *renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_SOFTWARE);
    CHECK(renderer);
    CHECK(SDL_SetRenderDrawColor(renderer, 40, 120, 200, 255) == 0);
    CHECK(SDL_RenderClear(renderer) == 0);
    SDL_Texture *texture = SDL_CreateTexture(renderer, SDL_PIXELFORMAT_ARGB8888,
                                             SDL_TEXTUREACCESS_STREAMING, 2, 2);
    CHECK(texture);
    const Uint32 pixels[4] = {0xff123456, 0xff123456, 0xff123456, 0xff123456};
    CHECK(SDL_UpdateTexture(texture, NULL, pixels, 8) == 0);
    CHECK(SDL_RenderCopy(renderer, texture, NULL, NULL) == 0);
    SDL_Rect sample = {10, 10, 1, 1};
    Uint32 color = 0;
    CHECK(SDL_RenderReadPixels(renderer, &sample, SDL_PIXELFORMAT_ARGB8888, &color, 4) == 0);
    CHECK((color & 0xffffff) == 0x123456);
    SDL_DestroyTexture(texture);
    SDL_RenderPresent(renderer);
    SDL_SetWindowSize(window, 256, 192);
    int width, height;
    SDL_GetWindowSize(window, &width, &height);
    CHECK(width == 256 && height == 192);
    CHECK(SDL_RenderClear(renderer) == 0);
    SDL_RenderPresent(renderer);
    printf("[sdl2] software present and resize OK\n");

    SDL_StartTextInput();
    CHECK(SDL_SetRelativeMouseMode(SDL_TRUE) == 0);
    int fd = open("/dev/hidctl", O_WRONLY);
    CHECK(fd >= 0);
    CHECK(inject(fd, "sc 2a 1e 9e aa"));
    CHECK(inject(fd, "ms 09 05 00"));
    CHECK(inject(fd, "ms 08 00 00"));
    close(fd);
    bool key = false, text = false, motion = false, down = false, up = false;
    Uint64 until = SDL_GetTicks64() + 1500;
    while (SDL_GetTicks64() < until && !(key && text && motion && down && up)) {
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            switch (event.type) {
            case SDL_KEYDOWN:
                if (event.key.keysym.scancode == SDL_SCANCODE_A && (event.key.keysym.mod & KMOD_SHIFT)) key = true;
                break;
            case SDL_TEXTINPUT: text |= !SDL_strcmp(event.text.text, "A"); break;
            case SDL_MOUSEMOTION: motion |= event.motion.xrel > 0; break;
            case SDL_MOUSEBUTTONDOWN: down |= event.button.button == SDL_BUTTON_LEFT; break;
            case SDL_MOUSEBUTTONUP: up |= event.button.button == SDL_BUTTON_LEFT; break;
            }
        }
        SDL_Delay(5);
    }
    CHECK(key);
    CHECK(text);
    CHECK(motion);
    CHECK(down && up);
    printf("[sdl2] keyboard, text and mouse OK\n");
    SDL_StopTextInput();
    CHECK(SDL_SetRelativeMouseMode(SDL_FALSE) == 0);
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);

    window = SDL_CreateWindow("GL", 0, 0, 320, 240, SDL_WINDOW_OPENGL);
    CHECK(window);
    SDL_GLContext ctx = SDL_GL_CreateContext(window);
    CHECK(ctx);
    CHECK(SDL_GL_GetProcAddress("glClear"));
    CHECK(SDL_GL_SetSwapInterval(0) == 0);
    glClearColor(0.8f, 0.2f, 0.4f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    Uint8 pixel[4] = {0};
    glReadPixels(1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, pixel);
    CHECK(glGetError() == GL_NO_ERROR);
    CHECK(pixel[0] == 204 && pixel[1] == 51 && pixel[2] == 102);
    SDL_GL_SwapWindow(window);
    SDL_GL_DeleteContext(ctx);
    SDL_DestroyWindow(window);
    printf("[sdl2] OpenGL OK\n");

    int before = frames();
    CHECK(before >= 0);
    SDL_AudioSpec spec = {.freq = 22050, .format = AUDIO_S16SYS, .channels = 1, .samples = 512};
    SDL_AudioDeviceID device = SDL_OpenAudioDevice(NULL, 0, &spec, NULL, 0);
    CHECK(device != 0);
    static Sint16 samples[4096];
    for (int i = 0; i < 4096; ++i) samples[i] = (i % 50 < 25) ? 1600 : -1600;
    CHECK(SDL_QueueAudio(device, samples, sizeof(samples)) == 0);
    CHECK(SDL_GetQueuedAudioSize(device) > 0);
    SDL_PauseAudioDevice(device, 0);
    until = SDL_GetTicks64() + 3000;
    while (SDL_GetQueuedAudioSize(device) > 0 && SDL_GetTicks64() < until) SDL_Delay(10);
    CHECK(SDL_GetQueuedAudioSize(device) == 0);
    SDL_CloseAudioDevice(device);
    int after = frames();
    CHECK(after > before);
    printf("[sdl2] PCM OK (%d frames)\n", after - before);
    SDL_Quit();
    printf("[sdl2] PASS\n");
    return 0;
}
