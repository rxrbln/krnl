// POSIX process record locks for filesystem servers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/ring.h"
#include "common/vec.h"

namespace usr {

// The server serializes all requests for a volume. Each lock belongs to a process.
// Replacing part of a lock preserves both outside fragments.
struct RecordLock {
    uint32_t inode, owner, type;
    uint64_t first, last;
};
using RecordLocks = Vec<RecordLock>;

inline void drop_locks(RecordLocks& locks, uint32_t ino, uint32_t pid) {
    for (size_t i = locks.size(); i--;) {
        if (locks[i].inode == ino && locks[i].owner == pid) {
            locks[i] = locks[locks.size() - 1];
            locks.pop();
        }
    }
}

inline int32_t record_lock(RecordLocks& locks, uint32_t ino, uint32_t pid, abi::FileLock& q, bool query) {
    if (q.first > q.last || q.last > INT64_MAX || q.type > 2 || (query && q.type == 2)) return abi::kErrInval;
    for (size_t i = 0; i < locks.size(); ++i) {
        const auto& l = locks[i];
        if (l.inode != ino || l.owner == pid || q.last < l.first || q.first > l.last) continue;
        if (q.type == 2 || (!q.type && !l.type)) continue;
        if (!query) return abi::kErrWouldBlock;
        q = {l.first, l.last, l.type, l.owner};
        return 0;
    }
    if (query) {
        q.type = 2;
        return 0;
    }
    // At most one old range splits. Reserve before changing anything.
    if (!locks.reserve(locks.size() + 2)) return abi::kErrNoMem;
    for (size_t i = locks.size(); i--;) {
        auto& l = locks[i];
        if (l.inode != ino || l.owner != pid || q.last < l.first || q.first > l.last) continue;
        if (l.first < q.first) {
            if (l.last > q.last) locks.push({ino, pid, l.type, q.last + 1, l.last});
            l.last = q.first - 1;
        } else if (l.last > q.last) {
            l.first = q.last + 1;
        } else {
            l = locks[locks.size() - 1];
            locks.pop();
        }
    }
    if (q.type == 2) return 0;
    // Adjacent ranges of the same type form one lock, including after a downgrade.
    for (size_t i = locks.size(); i--;) {
        const auto& l = locks[i];
        if (l.inode != ino || l.owner != pid || l.type != q.type) continue;
        if (l.last + 1 == q.first) q.first = l.first;
        else if (q.last + 1 == l.first) q.last = l.last;
        else continue;
        locks[i] = locks[locks.size() - 1];
        locks.pop();
    }
    locks.push({ino, pid, q.type, q.first, q.last});
    return 0;
}

inline int32_t file_lock(RecordLocks& locks, uint32_t ino, uint32_t pid, abi::FileControl op, char* page,
                         bool readable, bool writable) {
    abi::FileLock q;
    __builtin_memcpy(&q, page, sizeof(q));
    const bool query = op == abi::FileControl::kGetLock;
    if (!query && ((!q.type && !readable) || (q.type == 1 && !writable))) return abi::kErrBadFd;
    const int32_t rc = record_lock(locks, ino, pid, q, query);
    if (!rc && query) __builtin_memcpy(page, &q, sizeof(q));
    return rc;
}

} // namespace usr
