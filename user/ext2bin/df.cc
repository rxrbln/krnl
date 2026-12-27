// Report space on mounted krnl filesystems
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/ring.h"
#include "common/fs_space.h"
#include "libc/errno.h"
#include "libc/fcntl.h"
#include "libc/getopt.h"
#include "libc/stdio.h"
#include "libc/string.h"
#include "libc/sys/stat.h"
#include "libc/unistd.h"

namespace {

struct Options {
    bool human = false, inodes = false, posix = false;
};

int32_t find_mount(abi::IoRing& ring, const char* path, char (&mount)[abi::kPathMax]) {
    auto sq = usr::make_sqe(abi::OpCode::kStat, 0, reinterpret_cast<uintptr_t>(path),
                            static_cast<uint32_t>(strlen(path)), abi::kStatMount, 1);
    sq.aux[0] = reinterpret_cast<uintptr_t>(mount);
    sq.aux[1] = sizeof(mount);
    return usr::call_service(ring, sq);
}

void quantity(char (&text)[32], uint64_t count, uint32_t unit) {
    if (unit == 0) {
        snprintf(text, sizeof(text), "%llu", static_cast<unsigned long long>(count));
        return;
    }
    const uint64_t bytes = count * unit;
    if (bytes < 1024) {
        snprintf(text, sizeof(text), "%llu", static_cast<unsigned long long>(bytes));
        return;
    }
    constexpr char units[] = "KMGTPE";
    unsigned scale = 0;
    uint64_t divisor = 1024;
    while (bytes / divisor >= 1024 && scale + 1 < sizeof(units) - 1) {
        ++scale;
        divisor *= 1024;
    }
    const uint64_t whole = bytes / divisor, remainder = bytes % divisor;
    if (whole < 10) {
        const unsigned digit = static_cast<unsigned>((remainder * 10 + divisor - 1) / divisor);
        snprintf(text, sizeof(text), "%llu.%u%c", static_cast<unsigned long long>(whole + digit / 10),
                 digit % 10, units[scale]);
    } else {
        snprintf(text, sizeof(text), "%llu%c", static_cast<unsigned long long>(whole + (remainder != 0)), units[scale]);
    }
}

bool report(const char* mount, const Options& options) {
    char path[abi::kPathMax];
    const int len = snprintf(path, sizeof(path), "%s%s%s", mount, !strcmp(mount, "/") ? "" : "/",
                             usr::kFsSpaceName);
    abi::FsSpace space{};
    if (len < 0 || static_cast<size_t>(len) >= sizeof(path) ||
        readfile(AT_FDCWD, path, &space, sizeof(space), 0) != sizeof(space) ||
        space.block_size == 0 || space.blocks > UINT64_MAX / space.block_size ||
        space.free_blocks > space.blocks || space.available_blocks > space.free_blocks ||
        space.free_inodes > space.inodes) {
        fprintf(stderr, "df: %s: cannot read filesystem statistics\n", mount);
        return false;
    }
    space.source[sizeof(space.source) - 1] = 0;
    const char* source = space.source[0] ? space.source : mount;
    if (options.inodes && space.inodes == 0) {
        printf("%-14s %10s %10s %10s %4s %s\n", source, "-", "-", "-", "-", mount);
        return true;
    }

    uint64_t total = options.inodes ? space.inodes : space.blocks;
    uint64_t free = options.inodes ? space.free_inodes : space.free_blocks;
    uint64_t available = options.inodes ? space.free_inodes : space.available_blocks;
    const uint64_t denom = total - free + available;
    const double usage = denom ? 100.0 * (static_cast<double>(total - free) / denom) : 0;
    unsigned pct = static_cast<unsigned>(usage);
    if (pct < usage) ++pct;

    const uint32_t unit = options.human && !options.inodes ? space.block_size : 0;
    if (!unit && !options.inodes) {
        total = total * space.block_size / 1024;
        free = free * space.block_size / 1024;
        available = available * space.block_size / 1024;
    }
    char limit[32], fill[32], remaining[32];
    quantity(limit, total, unit);
    quantity(fill, total - free, unit);
    quantity(remaining, available, unit);
    printf("%-14s %10s %10s %10s %3u%% %s\n", source, limit, fill, remaining, pct, mount);
    return true;
}

bool report_all(abi::IoRing& ring, const Options& options) {
    FILE* mounts = fopen("/proc/mounts", "r");
    if (!mounts) { perror("df: /proc/mounts"); return false; }
    char line[abi::kPathMax + 128], mount[abi::kPathMax];
    bool ok = true, found = false;
    while (fgets(line, sizeof(line), mounts)) {
        char* path = strchr(line, ' ');
        if (!path) continue;
        ++path;
        char* end = strchr(path, ' ');
        if (!end) continue;
        *end = 0;
        if (find_mount(ring, path, mount) != 0 || strcmp(path, mount)) continue;
        found = true;
        if (!report(mount, options)) ok = false;
    }
    if (ferror(mounts)) {
        perror("df: /proc/mounts");
        ok = false;
    }
    fclose(mounts);
    if (!found) fputs("df: no mounts report filesystem statistics\n", stderr);
    return ok && found;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    Options flags;
    static const option options[] = {
        {"human-readable", no_argument, nullptr, 'h'}, {"inodes", no_argument, nullptr, 'i'},
        {"portability", no_argument, nullptr, 'P'}, {"help", no_argument, nullptr, 1}, {}
    };
    for (int c; (c = getopt_long(argc, argv, "hikP", options, nullptr)) != -1;) {
        if (c == 'h') flags.human = true;
        else if (c == 'k') flags.human = false;
        else if (c == 'i') flags.inodes = true;
        else if (c == 'P') flags.posix = true;
        else {
            fputs("usage: df [-h|-k] [-i] [-P] [FILE...]\n", c == 1 ? stdout : stderr);
            return c == 1 ? 0 : 2;
        }
    }
    if (flags.inodes) puts("Filesystem         Inodes      IUsed      IFree IUse% Mounted on");
    else if (flags.human) puts("Filesystem           Size       Used      Avail Use% Mounted on");
    else if (flags.posix) puts("Filesystem     1024-blocks       Used  Available Capacity Mounted on");
    else puts("Filesystem      1K-blocks       Used  Available Use% Mounted on");

    abi::IoRing ring;
    usr::ring_init(ring);
    bool ok = true;
    if (optind == argc) ok = report_all(ring, flags);
    for (int i = optind; i < argc; ++i) {
        struct stat info{};
        char mount[abi::kPathMax];
        if (stat(argv[i], &info) != 0) {
            fprintf(stderr, "df: %s: %s\n", argv[i], strerror(errno));
            ok = false;
        } else if (find_mount(ring, argv[i], mount) != 0) {
            fprintf(stderr, "df: %s: filesystem statistics unavailable\n", argv[i]);
            ok = false;
        } else if (!report(mount, flags)) ok = false;
    }
    return fflush(stdout) == 0 && ok ? 0 : 1;
}
