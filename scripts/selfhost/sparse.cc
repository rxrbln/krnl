// Create and export the 1 GiB x86-64 development volume on krnl.
// SPDX-License-Identifier: GPL-2.0-only
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

static constexpr off_t size = 1LL << 30;
static char buf[65536], zeros[sizeof(buf)];

static int copy(int src, int dst) {
    for (off_t offset = 0; offset < size;) {
        ssize_t n = pread(src, buf, sizeof(buf), offset);
        if (n <= 0) return 1;
        // Leave unused space as holes on the outer filesystem. Even a
        // completely empty tail must contribute to the final file length.
        if (offset + n == size || memcmp(buf, zeros, n)) {
            for (ssize_t done = 0; done < n;) {
                ssize_t wrote = pwrite(dst, buf + done, n - done, offset + done);
                if (wrote <= 0) return 1;
                done += wrote;
            }
        }
        offset += n;
    }
    return 0;
}

int main(int argc, char** argv) {
    int result = 1;
    if (argc == 3 && !strcmp(argv[1], "create")) {
        // krnl limits ftruncate to sizes below 256 MiB. Grow a new tmpfs
        // file in one write so tmpfs can allocate it without reallocations.
        int fd = open(argv[2], O_WRONLY | O_CREAT | O_EXCL, 0600);
        if (fd >= 0) {
            result = pwrite(fd, "", 1, size - 1) != 1;
            if (close(fd)) result = 1;
        }
    } else if (argc == 4 && !strcmp(argv[1], "copy")) {
        int src = open(argv[2], O_RDONLY);
        int dst = src < 0 ? -1 : open(argv[3], O_WRONLY | O_TRUNC);
        if (src >= 0 && dst >= 0) result = copy(src, dst);
        if (dst >= 0 && close(dst)) result = 1;
        if (src >= 0 && close(src)) result = 1;
    } else {
        fprintf(stderr, "usage: sparse create FILE | sparse copy SOURCE DESTINATION\n");
        return 2;
    }
    if (result) fprintf(stderr, "development image: %s failed, check tmpfs and disk space\n", argv[1]);
    return result;
}
