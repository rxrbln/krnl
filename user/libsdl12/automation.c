// Run one unmodified sdl12-compat test per process, including its usual argv[0].
// SPDX-License-Identifier: GPL-2.0-only
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#define PROBE(name) int name##_main(int argc, char **argv);
SDL12_PROBES
#undef PROBE

static const struct {
    const char *name;
    int (*run)(int, char **);
} probes[] = {
#define PROBE(name) { #name, name##_main },
    SDL12_PROBES
#undef PROBE
};

extern const char sample_bmp[], sample_bmp_end[], utf8_txt[], utf8_txt_end[];
static char scratch[64];

static void cleanup(void)
{
    unlink("sample.bmp");
    unlink("utf8.txt");
    unlink("sdldata1");
    unlink("sdldata2");
    chdir("/");
    rmdir(scratch);
}

// testfile unconditionally unlinks two relative names. Never run it in the
// caller's directory, and never reuse an existing scratch directory.
static int prepare(const char *test)
{
    snprintf(scratch, sizeof(scratch), "/fs/sdl12-%d", (int)getpid());
    if (mkdir(scratch, 0700) != 0 || chdir(scratch) != 0 || atexit(cleanup) != 0) return -1;
    if (!strcmp(test, "testfile")) return 0;
    const int blit = !strcmp(test, "testblitspeed");
    const char *data = blit ? sample_bmp : utf8_txt;
    const ssize_t size = (blit ? sample_bmp_end : utf8_txt_end) - data;
    const int fd = open(blit ? "sample.bmp" : "utf8.txt", O_CREAT | O_EXCL | O_WRONLY, 0600);
    if (fd < 0) return -1;
    const ssize_t written = write(fd, data, size);
    return close(fd) == 0 && written == size ? 0 : -1;
}

int main(int argc, char **argv)
{
    const int list = argc == 2 && !strcmp(argv[1], "--list");
    for (size_t i = 0; i < sizeof(probes) / sizeof(probes[0]); ++i) {
        const char *name = probes[i].name;
        if (list) {
            printf("test: %s\n", name);
        } else if (argc >= 2 && !strcmp(argv[1], name)) {
            if ((!strcmp(name, "testfile") || !strcmp(name, "testblitspeed") || !strcmp(name, "testiconv")) &&
                prepare(name) != 0) {
                printf("[sdl12auto] cannot prepare %s\n", name);
                return 1;
            }
            const int rc = probes[i].run(argc - 1, argv + 1);
            printf("[sdl12auto] %s exit=%d\n", name, rc);
            return rc;
        }
    }
    if (list) return 0;
    printf("usage: sdlauto --list | testname [arguments]\n");
    return 2;
}
