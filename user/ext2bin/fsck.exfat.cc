// fsck.exfat: checks and repairs exFAT file systems
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/block_dev.h"
#include "fsck_exfat.h"
#include "libc/getopt.h"
#include "libc/time.h"

extern "C" int main(int argc, char** argv) {
    bool repair = false, save = false, is_wrong = false;
    for (int c; (c = getopt(argc, argv, "anpyfh")) != -1;) {
        if (c == 'n') repair = false;
        else if (c == 'a' || c == 'p' || c == 'y') repair = true;
        else if (c == 'f') save = true;
        else is_wrong = true;
    }
    if (is_wrong || argc - optind != 1) {
        fprintf(stderr, "usage: fsck.exfat [-n | -y] [-f] device\n"
                        "  -n: only check, as without an option; -y, -a, -p: repair\n"
                        "  -f: a repair keeps lost clusters as files FSCKnnnn.REC\n");
        return usr::kFsckUsage;
    }
    return usr::run_fsck_dev("fsck.exfat", argv[optind], repair, "use fsck.exfat -y to repair it", [&](const usr::VolumeIo& io) {
        return exfat::Checker{io, repair, save, exfat::encode_timestamp(static_cast<uint64_t>(time(nullptr)))}.run();
    });
}
