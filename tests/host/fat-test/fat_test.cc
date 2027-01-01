// Legacy FAT metadata failure propagation and close handling
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define KRNL_HOST_TEST
#include "scripts/fake-kernel.h"

#define _start fat_server_start
#include "../../../fs/fat-srv/main.cc"
#undef _start

int main() {
    Fat32Fs fs{};
    fs.max_clus = 4;
    fs.fat_bits = 32;
    fs.num_fats = 1;
    fs.rsvd_sec_cnt = 1;
    fs.fat_sz = 1;
    fs.sec_per_clus = 1;
    fs.clus_size = 512;

    DirEntryLoc loc{};
    loc.entry_sec = 1;
    CHECK(!fs.update_entry(loc));
    CHECK(fs.metadata_failed);

    fs.metadata_failed = false;
    CHECK(!fs.free_chain(2));
    CHECK(fs.metadata_failed);

    // The entry names no cluster that may be free, whatever fails.
    fs.metadata_failed = false;
    loc.first_clus = 2;
    loc.size = 512;
    CHECK(!fs.resize(loc, 0) && fs.metadata_failed);
    CHECK(loc.first_clus == 0 && loc.size == 0);

    const int32_t slot = g_fids.free_slot();
    CHECK(slot >= 0);
    if (slot >= 0) {
        g_fids[slot].used = true;
        g_fids[slot].is_root = false;
        g_fids[slot].loc.entry_sec = 0;
        g_fids[slot].loc.first_clus = 2;
        CHECK(!close_file(fs, static_cast<uint32_t>(slot + 1)));
    }
    return fake::result("fat metadata failures");
}
