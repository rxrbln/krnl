// Exercise the public SDL 1.2 API in the interactive x86-64 QEMU image.
// SPDX-License-Identifier: GPL-2.0-only
#include <SDL/SDL.h>
#include <stdbool.h>
#include <SDL/SDL_opengl.h>
#include <fcntl.h>
#include <stdio.h>
#include <unistd.h>

#define CHECK(expr) do { if (!(expr)) { \
    printf("[sdl12] FAIL %s (%s)\n", #expr, SDL_GetError()); \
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

static int callbacks;

static void SDLCALL audio(void *userdata, Uint8 *stream, int len)
{
    (void)userdata;
    Sint16 *samples = (Sint16 *)stream;
    for (int i = 0; i < len / 2; ++i) samples[i] = (i % 50 < 25) ? 1600 : -1600;
    __atomic_add_fetch(&callbacks, 1, __ATOMIC_RELAXED);
}

int main(void)
{
    const SDL_version *version = SDL_Linked_Version();
    CHECK(version);
    printf("[sdl12] version %d.%d.%d\n", version->major, version->minor, version->patch);
    CHECK(version->major == 1 && version->minor == 2 && version->patch == SDL_PATCHLEVEL);
    CHECK(SDL_Init(SDL_INIT_VIDEO | SDL_INIT_AUDIO) == 0);
    char name[32];
    CHECK(SDL_VideoDriverName(name, sizeof(name)) && !SDL_strcmp(name, "krnl"));
    CHECK(SDL_AudioDriverName(name, sizeof(name)) && !SDL_strcmp(name, "krnl"));
    SDL_RWops *file = SDL_RWFromFile("/boot/sdl12smoke", "rb");
    CHECK(file);
    char magic[4];
    CHECK(SDL_RWread(file, magic, 1, sizeof(magic)) == sizeof(magic));
    CHECK(!SDL_memcmp(magic, "\177ELF", 4));
    CHECK(SDL_RWclose(file) == 0);
    printf("[sdl12] file I/O OK\n");

    SDL_Surface *screen = SDL_SetVideoMode(320, 240, 32, SDL_SWSURFACE);
    CHECK(screen && screen->w == 320 && screen->h == 240 && screen->format->BytesPerPixel == 4);
    CHECK(SDL_FillRect(screen, NULL, SDL_MapRGB(screen->format, 40, 120, 200)) == 0);
    SDL_Surface *tile = SDL_CreateRGBSurface(SDL_SWSURFACE, 8, 8, 32, 0, 0, 0, 0);
    CHECK(tile);
    CHECK(SDL_FillRect(tile, NULL, SDL_MapRGB(tile->format, 18, 52, 86)) == 0);
    SDL_Rect dest = {10, 10, 0, 0};
    CHECK(SDL_BlitSurface(tile, NULL, screen, &dest) == 0);
    SDL_FreeSurface(tile);
    CHECK(SDL_LockSurface(screen) == 0);
    Uint32 color = *(Uint32 *)((Uint8 *)screen->pixels + 10 * screen->pitch + 10 * 4);
    SDL_UnlockSurface(screen);
    Uint8 r, g, b;
    SDL_GetRGB(color, screen->format, &r, &g, &b);
    CHECK(r == 18 && g == 52 && b == 86);
    CHECK(SDL_Flip(screen) == 0);
    printf("[sdl12] software blit and flip OK\n");

    SDL_EnableUNICODE(1);
    SDL_ShowCursor(SDL_DISABLE);
    SDL_WM_GrabInput(SDL_GRAB_ON);
    int fd = open("/dev/hidctl", O_WRONLY);
    CHECK(fd >= 0);
    CHECK(inject(fd, "sc 2a 1e 9e aa"));
    CHECK(inject(fd, "ms 09 05 00"));
    CHECK(inject(fd, "ms 08 00 00"));
    close(fd);
    bool key = false, text = false, motion = false, down = false, up = false;
    Uint32 start = SDL_GetTicks();
    while (SDL_GetTicks() - start < 1500 && !(key && text && motion && down && up)) {
        SDL_Event event;
        while (SDL_PollEvent(&event)) {
            switch (event.type) {
            case SDL_KEYDOWN:
                if (event.key.keysym.sym == SDLK_a && (event.key.keysym.mod & KMOD_SHIFT)) key = true;
                text |= event.key.keysym.unicode == 'A';
                break;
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
    printf("[sdl12] keyboard, text and mouse OK\n");
    SDL_EnableUNICODE(0);
    SDL_WM_GrabInput(SDL_GRAB_OFF);
    SDL_ShowCursor(SDL_ENABLE);

    screen = SDL_SetVideoMode(320, 240, 32, SDL_OPENGL);
    CHECK(screen && (screen->flags & SDL_OPENGL));
    CHECK(SDL_GL_GetProcAddress("glClear"));
    glClearColor(0.8f, 0.2f, 0.4f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    Uint8 pixel[4] = {0};
    glReadPixels(1, 1, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, pixel);
    CHECK(glGetError() == GL_NO_ERROR);
    CHECK(pixel[0] == 204 && pixel[1] == 51 && pixel[2] == 102);
    SDL_GL_SwapBuffers();
    printf("[sdl12] OpenGL OK\n");

    int before = frames();
    CHECK(before >= 0);
    SDL_AudioSpec spec = {.freq = 22050, .format = AUDIO_S16SYS, .channels = 1, .samples = 512, .callback = audio};
    CHECK(SDL_OpenAudio(&spec, NULL) == 0);
    SDL_PauseAudio(0);
    start = SDL_GetTicks();
    while (__atomic_load_n(&callbacks, __ATOMIC_RELAXED) < 8 && SDL_GetTicks() - start < 3000) SDL_Delay(10);
    SDL_CloseAudio();
    CHECK(__atomic_load_n(&callbacks, __ATOMIC_RELAXED) >= 8);
    int after = frames();
    CHECK(after > before);
    printf("[sdl12] PCM OK (%d frames)\n", after - before);
    SDL_Quit();
    printf("[sdl12] PASS\n");
    return 0;
}
