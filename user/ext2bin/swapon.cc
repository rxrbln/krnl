// swapon: enable swap space on a block device or swap file, or show /proc/swaps
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "abi/ring.h"
#include "common/parse_num.h"
#include "common/ring_client.h"
#include "fs/volume.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/unistd.h"

namespace {

int show_swaps() {
    const int fd = open("/proc/swaps", O_RDONLY);
    if (fd < 0) {
        fprintf(stderr, "swapon: cannot open /proc/swaps\n");
        return 1;
    }
    char buf[1024];
    ssize_t n;
    while ((n = read(fd, buf, sizeof(buf))) > 0) {
        (void)write(1, buf, static_cast<size_t>(n));
    }
    close(fd);
    return 0;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    if (argc <= 1 || (argc == 2 && (strcmp(argv[1], "-s") == 0 || strcmp(argv[1], "--show") == 0))) {
        return show_swaps();
    }
    if (strcmp(argv[1], "-h") == 0 || strcmp(argv[1], "--help") == 0) {
        fprintf(stderr, "usage: swapon [-s] <device-or-file> [size] | -w <ms>\n");
        return 0;
    }
    if (strcmp(argv[1], "-w") == 0 && argc == 3) { // how long page-ins wait for a successor of the server of an area
        abi::IoRing ring{};
        usr::ring_init(ring);
        const int32_t rc = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kSwap, static_cast<uint32_t>(strtoul(argv[2], nullptr, 10)), 0, 0, abi::kSwapWait, 2));
        if (rc != 0) fprintf(stderr, "swapon: -w %s failed (err=%d)\n", argv[2], static_cast<int>(rc));
        return rc != 0;
    }
    const char* path = argv[1];
    uint64_t bytes = 0;
    if (argc >= 3 && (!usr::parse_size(argv[2], &bytes) || bytes < 8192u)) {
        fprintf(stderr, "swapon: invalid size '%s'\n", argv[2]);
        return 1;
    }
    const bool is_blk = strncmp(path, "/dev/blk", 8) == 0 || strncmp(path, "/dev/zram", 9) == 0 ||
                        strncmp(path, "/dev/loop", 9) == 0;
    const int fd = open(path, O_RDWR | (is_blk ? O_EXCL : 0));
    if (fd < 0) {
        fprintf(stderr, "swapon: open %s failed (errno=%d)\n", path, errno);
        return 1;
    }
    uint8_t* const head = static_cast<uint8_t*>(calloc(1, volume::kProbeBytes));
    if (!head) return 1;
    for (size_t at = 0; at < volume::kProbeBytes;) {
        const ssize_t got = pread(fd, head + at, volume::kProbeBytes - at, static_cast<off_t>(at));
        if (got <= 0) break;
        at += static_cast<size_t>(got);
    }
    if (bytes == 0) { // the size of the swap header, else of the file or device
        struct stat st{};
        if (fstat(fd, &st) == 0 && st.st_size > 0) bytes = static_cast<uint64_t>(st.st_size);
        const uint32_t version = abi::rd_le32(head + volume::kSwapVersionOff);
        const uint32_t last_page = abi::rd_le32(head + volume::kSwapLastPageOff);
        if (volume::has_swap_header(head) && version == 1u && last_page >= 1u) {
            const uint64_t hdr_bytes = (static_cast<uint64_t>(last_page) + 1u) * 4096u;
            if (bytes == 0 || hdr_bytes < bytes) bytes = hdr_bytes;
        }
    }
    const char* there = volume::swap_refusal(head);
    if (bytes < 8192u) { // the kernel would refuse the size before it looks at the data
        if (there) fprintf(stderr, "swapon: %s has %s and no swap header, not swapping on it (mkswap makes one)\n", path, there);
        else fprintf(stderr, "swapon: %s: no swap header and no size, give one\n", path);
        close(fd);
        free(head);
        return 1;
    }
    abi::IoRing ring{};
    usr::ring_init(ring);
    abi::Sqe sq = usr::make_sqe(abi::OpCode::kSwap, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>(path),
                                static_cast<uint32_t>(strlen(path)), abi::kSwapOn, 1);
    sq.offset = bytes;
    const int32_t rc = usr::ring_call(ring, sq);
    close(fd);
    free(head);
    if (rc == abi::kErrExists) { // the kernel found a file system, encrypted volume or partition table there
        fprintf(stderr, "swapon: %s has %s and no swap header, not swapping on it (mkswap makes one)\n", path, there ? there : "data");
        return 1;
    }
    if (rc != 0) {
        fprintf(stderr, "swapon: %s failed (err=%d)\n", path, static_cast<int>(rc));
        return 1;
    }
    return 0;
}
