// fsck.reiserfs: checks and repairs ReiserFS v3.5/v3.6 file systems (including --rebuild-tree)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/block_dev.h"
#include "fsck_reiserfs.h"
#include "libc/getopt.h"
#include "libc/time.h"

extern "C" int main(int argc, char** argv) {
    bool repair = false, rebuild = false, is_wrong = false;
    const char* dev_path = nullptr;
    for (int i = 1; i < argc; ++i) {
        const char* a = argv[i];
        if (strcmp(a, "--rebuild-tree") == 0) {
            rebuild = true;
            repair = true;
        } else if (strcmp(a, "--fix-fixable") == 0 || strcmp(a, "-y") == 0 ||
                   strcmp(a, "-a") == 0 || strcmp(a, "-p") == 0) {
            repair = true;
        } else if (strcmp(a, "--check") == 0 || strcmp(a, "-n") == 0) {
            repair = false;
        } else if (strcmp(a, "-r") == 0) {
            rebuild = true;
            repair = true;
        } else if (a[0] == '-') {
            is_wrong = true;
        } else if (!dev_path) {
            dev_path = a;
        } else {
            is_wrong = true;
        }
    }
    if (is_wrong || !dev_path) {
        fprintf(stderr, "usage: fsck.reiserfs [-n | -y] [--rebuild-tree] device\n"
                        "  -n, --check:        check only (default)\n"
                        "  -y, --fix-fixable:  replay journal, clean orphans, repair bitmaps (and rebuild damaged trees)\n"
                        "  -r, --rebuild-tree: force full S+ tree reconstruction from intact leaves\n");
        return usr::kFsckUsage;
    }
    usr::BlockDev d;
    if (!d.open_or_tell("fsck.reiserfs", dev_path, repair)) return usr::kFsckFailed;
    int status = reiserfs::check_volume(d.io(), repair, static_cast<uint64_t>(time(nullptr)), rebuild);
    if (!d.finish() && repair) status = usr::kFsckFailed;
    if (status == usr::kFsckDamaged && !repair) printf("fsck.reiserfs -y repairs bitmaps and rebuilds damaged S+ trees\n");
    return status;
}
