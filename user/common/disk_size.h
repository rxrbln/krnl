// The size of disks and partitions of blk-srv, for programs with libc
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/vec.h"
#include "libc/fcntl.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/unistd.h"
#include "libc/sys/stat.h"

namespace usr {

// Bytes of /dev/blkN or /dev/blkNpM by the listing /dev/blkN.parts; 0: unknown. "start" gets the first sector of a partition,
// "sector_size" the size of sectors.
inline uint64_t disk_bytes(const char* dev, uint64_t* start = nullptr, uint32_t* sector_size = nullptr) {
    static constexpr char kLoop[] = "/dev/loop";
    if (strncmp(dev, kLoop, sizeof(kLoop) - 1u) == 0) {
        struct stat st{};
        return ::stat(dev, &st) == 0 && (st.st_mode & S_IFMT) == S_IFBLK ? static_cast<uint64_t>(st.st_size) : 0;
    }
    static constexpr char kDisk[] = "/dev/blk";
    if (strncmp(dev, kDisk, sizeof(kDisk) - 1u) != 0) return 0;
    char* end = nullptr;
    (void)strtoul(dev + sizeof(kDisk) - 1u, &end, 10);
    Vec<char> text;
    text.append(dev, static_cast<size_t>(end - dev));
    text.append(".parts", 7);
    const int fd = ::open(text.data(), O_RDONLY);
    if (fd < 0) return 0;
    text.clear();
    constexpr size_t kPart = 1024;
    for (size_t at = 0; text.resize(at + kPart + 1);) {
        const ssize_t n = ::read(fd, text.data() + at, kPart);
        if (n > 0) at += static_cast<size_t>(n);
        text[at] = '\0';
        if (n <= 0) break;
    }
    ::close(fd);
    // The first line has the disk, "scheme=.. sectors=.. bs=..", the others begin with the path of a partition.
    const size_t name = strlen(dev);
    uint64_t sector = 512;
    if (!text.size()) return 0;
    if (const char* bs = strstr(text.data(), " bs=")) sector = strtoul(bs + 4, nullptr, 10);
    if (sector_size) *sector_size = static_cast<uint32_t>(sector);
    for (char *line = text.data(), *next; line; line = next) {
        if ((next = strchr(line, '\n')) != nullptr) *next++ = '\0';
        const char* count = strstr(line, " sectors=");
        const bool found = *end ? strncmp(line, dev, name) == 0 && line[name] == ' ' : line == text.data();
        const char* first = strstr(line, " lba=");
        if (found && start) *start = *end && first ? strtoull(first + 5, nullptr, 10) : 0;
        if (found) return count ? strtoull(count + 9, nullptr, 10) * sector : 0;
    }
    return 0;
}

} // namespace usr
