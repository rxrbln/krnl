// Writes back what the servers of all mounted file systems hold
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/read_all.h"

namespace usr {

inline bool sync_control(abi::IoRing& ring, const char* path) { // one that is not there has nothing to write
    const int32_t fd = p9_open(ring, path, abi::kOpenWrite);
    if (fd < 0) return fd == abi::kErrNoEnt;
    abi::Sqe wr = make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd), reinterpret_cast<uintptr_t>("sync"), 4, 0, 170);
    wr.flags = abi::kSqeFlagWaitReply;
    const int32_t n = call_service(ring, wr);
    close(ring, fd);
    return n == 4;
}

// The file systems of /proc/mounts that have a .ctl file, then the block cache
inline bool sync_volumes(abi::IoRing& ring) {
    Vec<char> mounts, path;
    bool ok = read_all(ring, "/proc/mounts", mounts);
    for (size_t at = 0; at < mounts.size();) {
        size_t word[4], n = 0; // of "service directory type ..."
        size_t end = at;
        for (word[n++] = at; end < mounts.size() && mounts[end] != '\n' && mounts[end] != '\0'; ++end) {
            if (mounts[end] == ' ' && n < 4) word[n++] = end + 1;
        }
        at = end + 1;
        if (n < 4) continue;
        const auto is = [&](const auto& type) { return str_eq(&mounts[word[2]], word[3] - word[2] - 1, type); };
        if (!is("ext2") && !is("btrfs") && !is("reiserfs") && !is("vfat") && !is("exfat")) continue;
        const size_t len = word[2] - word[1] - 1;
        path.clear();
        ok = path.append(&mounts[word[1]], len == 1 ? 0 : len) && path.append("/.ctl", 6) && sync_control(ring, path.data()) && ok;
    }
    return sync_control(ring, "/dev/blk0.ctl") && ok;
}

} // namespace usr
