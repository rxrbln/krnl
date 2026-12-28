// fsck.reiserfs: checks and repairs ReiserFS v3.5/v3.6 file systems
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/block_dev.h"
#include "fsck_reiserfs.h"
#include "libc/getopt.h"
#include "libc/time.h"

extern "C" int main(int argc, char** argv) {
    bool repair = false, is_wrong = false;
    for (int c; (c = getopt(argc, argv, "anpyh")) != -1;) {
        if (c == 'n') repair = false;
        else if (c == 'a' || c == 'p' || c == 'y') repair = true;
        else is_wrong = true;
    }
    if (is_wrong || argc - optind != 1) {
        fprintf(stderr, "usage: fsck.reiserfs [-n | -y] device\n"
                        "  -n: check only (default); -y, -a, -p: replay journal and repair bitmaps\n");
        return usr::kFsckUsage;
    }
    usr::BlockDev d;
    if (!d.open_or_tell("fsck.reiserfs", argv[optind], repair)) return usr::kFsckFailed;
    int status = reiserfs::check_volume(d.io(), repair, static_cast<uint64_t>(time(nullptr)));
    if (!d.finish() && repair) status = usr::kFsckFailed;
    if (status == usr::kFsckDamaged && !repair) printf("fsck.reiserfs -y replays the journal and repairs bitmaps\n");
    return status;
}
