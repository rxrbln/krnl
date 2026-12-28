// fsck.btrfs: checks btrfs file systems, and repairs what follows from their other contents
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/block_dev.h"
#include "fsck_btrfs.h"
#include "libc/getopt.h"
#include "libc/time.h"

extern "C" int main(int argc, char** argv) {
    bool repair = false, data = false, is_wrong = false;
    for (int c; (c = getopt(argc, argv, "anpydh")) != -1;) {
        if (c == 'n') repair = false;
        else if (c == 'a' || c == 'p' || c == 'y') repair = true;
        else if (c == 'd') data = true;
        else is_wrong = true;
    }
    if (is_wrong || argc - optind != 1) {
        fprintf(stderr, "usage: fsck.btrfs [-n | -y] [-d] device\n"
                        "  -n: only check, as without an option; -y, -a, -p: repair\n"
                        "  -d: also compare the data of files with its checksums\n");
        return usr::kFsckUsage;
    }
    return usr::run_fsck_dev("fsck.btrfs", argv[optind], repair,
                             "fsck.btrfs -y repairs what follows from the other contents", [&](const usr::VolumeIo& io) {
                                 return btrfs::check_volume(io, repair, data, static_cast<uint64_t>(time(nullptr)));
                             });
}
