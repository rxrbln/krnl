// User-space utility to print the kernel log (/dev/klog)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/sys/stat.h"
#include "libc/unistd.h"

extern "C" int main(int /*argc*/, char** /*argv*/) {
    int fd = open("/dev/klog", O_RDONLY);
    if (fd < 0) {
        fprintf(stderr, "dmesg: cannot open /dev/klog\n");
        return 1;
    }
    // Stop at the initial length even if more messages arrive while printing.
    struct stat st{};
    if (fstat(fd, &st) < 0) {
        fprintf(stderr, "dmesg: cannot stat /dev/klog\n");
        close(fd);
        return 1;
    }
    char buf[1024];
    char last = '\n';
    size_t left = static_cast<size_t>(st.st_size);
    if (left == 0) {
        close(fd);
        return 1;
    }
    while (left) {
        const ssize_t n = read(fd, buf, left < sizeof(buf) ? left : sizeof(buf));
        if (n <= 0 || fwrite(buf, 1, static_cast<size_t>(n), stdout) != static_cast<size_t>(n)) {
            close(fd);
            return 1;
        }
        left -= static_cast<size_t>(n);
        last = buf[n - 1];
    }
    close(fd);
    if (last != '\n') printf("\n");
    return 0;
}
