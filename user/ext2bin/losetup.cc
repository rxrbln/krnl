// losetup — attach, detach, and list file-backed loop block devices via /dev/loop.ctl
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace {

int read_ctl(char* buf, size_t cap) {
    const int fd = open("/dev/loop.ctl", O_RDONLY);
    if (fd < 0) return -1;
    size_t got = 0;
    while (got + 1 < cap) {
        const ssize_t n = read(fd, buf + got, cap - 1 - got);
        if (n <= 0) break;
        got += static_cast<size_t>(n);
    }
    close(fd);
    buf[got] = '\0';
    return static_cast<int>(got);
}

uint32_t used_mask() {
    char buf[4096];
    if (read_ctl(buf, sizeof(buf)) < 0) return 0u;
    uint32_t mask = 0u;
    for (const char* p = buf; *p;) {
        if (strncmp(p, "/dev/loop", 9) == 0 && p[9] >= '0' && p[9] <= '9') {
            char* end = nullptr;
            const unsigned long n = strtoul(p + 9, &end, 10);
            if (n < 32ul && end && *end == ' ') mask |= (1u << n);
        }
        while (*p && *p++ != '\n') {}
    }
    return mask;
}

int write_ctl(const char* cmd) {
    const int fd = open("/dev/loop.ctl", O_WRONLY);
    if (fd < 0) return -1;
    const size_t len = strlen(cmd);
    const ssize_t n = write(fd, cmd, len);
    const int saved = errno;
    close(fd);
    errno = saved;
    return n == static_cast<ssize_t>(len) ? 0 : -1;
}

void resolve_abs(const char* in, char* out, size_t cap) {
    if (in[0] == '/') {
        snprintf(out, cap, "%s", in);
        return;
    }
    char cwd[256];
    if (!getcwd(cwd, sizeof(cwd))) strcpy(cwd, "/");
    const char* rel = (in[0] == '.' && in[1] == '/') ? in + 2 : in;
    const size_t cl = strlen(cwd);
    snprintf(out, cap, (cl > 0 && cwd[cl - 1] == '/') ? "%s%s" : "%s/%s", cwd, rel);
}

void usage() {
    fprintf(stderr,
            "usage: losetup [-a]                 list attached loop devices\n"
            "       losetup -f                   print first unused /dev/loopN\n"
            "       losetup [-r] [--show] <file> attach file to a loop device\n"
            "       losetup -d <loopdev|N>       detach loop device\n");
}

} // namespace

extern "C" int main(int argc, char** argv) {
    if (argc == 1 || (argc == 2 && strcmp(argv[1], "-a") == 0)) {
        char buf[4096];
        const int n = read_ctl(buf, sizeof(buf));
        if (n < 0) {
            perror("losetup: /dev/loop.ctl");
            return 1;
        }
        if (n > 0) fwrite(buf, 1, static_cast<size_t>(n), stdout);
        return 0;
    }
    if (argc == 2 && strcmp(argv[1], "-f") == 0) {
        const uint32_t m = used_mask();
        for (uint32_t i = 0; i < 32u; ++i) {
            if (((m >> i) & 1u) == 0u) {
                printf("/dev/loop%u\n", i);
                return 0;
            }
        }
        fprintf(stderr, "losetup: no free loop devices\n");
        return 1;
    }
    if (argc == 3 && strcmp(argv[1], "-d") == 0) {
        char cmd[128];
        snprintf(cmd, sizeof(cmd), "detach %s", argv[2]);
        if (write_ctl(cmd) != 0) {
            perror("losetup: detach");
            return 1;
        }
        return 0;
    }

    bool ro = false;
    bool show = true;
    const char* file = nullptr;
    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "-r") == 0) ro = true;
        else if (strcmp(argv[i], "--show") == 0 || strcmp(argv[i], "-f") == 0) show = true;
        else if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) { usage(); return 0; }
        else if (argv[i][0] == '-') { usage(); return 2; }
        else if (!file) file = argv[i];
        else { usage(); return 2; }
    }
    if (!file) { usage(); return 2; }

    char abs[384];
    resolve_abs(file, abs, sizeof(abs));
    const uint32_t before = used_mask();
    char cmd[416];
    snprintf(cmd, sizeof(cmd), "%s %s", ro ? "attach_ro" : "attach_rw", abs);
    if (write_ctl(cmd) != 0) {
        perror("losetup: attach");
        return 1;
    }
    if (show) {
        const uint32_t added = used_mask() & ~before;
        for (uint32_t i = 0; i < 32u; ++i) {
            if ((added >> i) & 1u) {
                printf("/dev/loop%u\n", i);
                break;
            }
        }
    }
    return 0;
}
