// umount — unmount a filesystem (and auto-detach loop devices managed by init)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/ring_client.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/unistd.h"

namespace {

void resolve_abs(const char* in, char* out, size_t cap) {
    if (!in || !*in || in[0] == '/') {
        snprintf(out, cap, "%s", in ? in : "");
        return;
    }
    char cwd[256];
    if (!getcwd(cwd, sizeof(cwd))) strcpy(cwd, "/");
    const char* rel = (in[0] == '.' && in[1] == '/') ? in + 2 : in;
    const size_t cl = strlen(cwd);
    snprintf(out, cap, (cl > 0 && cwd[cl - 1] == '/') ? "%s%s" : "%s/%s", cwd, rel);
}

} // namespace

extern "C" int main(int argc, char** argv) {
    int argi = 1;
    while (argi < argc && argv[argi][0] == '-') ++argi;
    if (argi >= argc) {
        fprintf(stderr, "usage: umount TARGET...\n");
        return 2;
    }

    abi::IoRing ring;
    usr::ring_init(ring);
    int status = 0;

    for (; argi < argc; ++argi) {
        char target[256];
        resolve_abs(argv[argi], target, sizeof(target));
        size_t len = strlen(target);
        while (len > 1 && target[len - 1] == '/') target[--len] = '\0';

        if (strcmp(target, "/nfs") == 0) {
            const int fd = open("/nfs/ctl", O_WRONLY);
            if (fd >= 0) {
                const ssize_t w = write(fd, "umount", 6);
                close(fd);
                if (w == 6) continue;
            }
        }

        const int32_t r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kUnmount, 0,
                                                             reinterpret_cast<uintptr_t>(target),
                                                             static_cast<uint32_t>(len), 0, 1));
        if (r == abi::kErrOk) continue;

        if (r == abi::kErrNoEnt) {
            const int fd = open("/proc/svc", O_WRONLY);
            if (fd >= 0) {
                char cmd[300];
                const int clen = snprintf(cmd, sizeof(cmd), "umount %s", target);
                const ssize_t w = write(fd, cmd, static_cast<size_t>(clen));
                const int saved = errno;
                close(fd);
                if (w == clen) continue;
                errno = saved;
            }
            fprintf(stderr, "umount: %s: %s\n", argv[argi], strerror(errno));
            status = 1;
        } else {
            fprintf(stderr, "umount: %s: %s\n", argv[argi],
                    r == abi::kErrBusy ? "device or resource busy" : "failed");
            status = 1;
        }
    }
    return status;
}
