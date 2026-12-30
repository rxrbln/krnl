// System log daemon persisting kernel and server messages
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/unistd.h"

// syslogd [file]: copies /dev/klog to file, /var/log/syslog by default. Started on purpose only,
// since a test machine may hold disks of other systems; /nfs/... serves machines without a disk of ours.
extern "C" int main(int argc, char** argv) {
    const char* path = argc > 1 ? argv[1] : "/var/log/syslog";
    const char* slash = strrchr(path, '/');
    if (!slash || slash[1] == '\0') {
        fprintf(stderr, "syslogd: %s: not a file path\n", path);
        return 1;
    }
    char* dir = strdup(path);
    if (!dir) return 1;
    dir[slash == path ? 1 : slash - path] = '\0';
    struct stat st{};
    const bool have_dir = stat(dir, &st) == 0 && S_ISDIR(st.st_mode);
    if (!have_dir) fprintf(stderr, "syslogd: %s: no such directory, %s not written\n", dir, path);
    free(dir);
    if (!have_dir) return 1;

    uint32_t ticks = 0;
    readfile(AT_FDCWD, "/dev/ticks", &ticks, sizeof(ticks), 0);

    // The log may grow while it is read.
    size_t cap = 65536, len = 0;
    char* text = static_cast<char*>(malloc(cap));
    if (!text) return 1;
    len = static_cast<size_t>(snprintf(text, cap, "[syslogd] t=%u\n", static_cast<unsigned>(ticks)));
    const int fd = open("/dev/klog", O_RDONLY);
    if (fd < 0) {
        fprintf(stderr, "syslogd: /dev/klog: %s\n", strerror(errno));
        free(text);
        return 1;
    }
    constexpr size_t kMaxLogBytes = 16u * 1024u * 1024u;
    bool read_err = false;
    for (;;) {
        const ssize_t n = read(fd, text + len, cap - len);
        if (n < 0) { read_err = true; break; }
        if (n == 0) break;
        len += static_cast<size_t>(n);
        if (len < cap) continue;
        if (cap >= kMaxLogBytes) break;
        char* more = static_cast<char*>(realloc(text, cap * 2u));
        if (!more) break;
        text = more;
        cap *= 2u;
    }
    close(fd);
    if (read_err) {
        fprintf(stderr, "syslogd: /dev/klog read failed: %s\n", strerror(errno));
        free(text);
        return 2;
    }

    if (writefile(AT_FDCWD, path, text, len, O_WRONLY | O_CREAT | O_TRUNC) < 0) {
        fprintf(stderr, "syslogd: %s: %s\n", path, strerror(errno));
        free(text);
        return 2;
    }
    free(text);

    // FIFO sync barrier via stat before exiting.
    stat(path, &st);
    return 0;
}
