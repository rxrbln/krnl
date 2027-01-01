// Who may do what with a file: the one permission check of all file servers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/ring_client.h"

namespace usr {

// What a file system stores about access to a file. Those that store nothing use the default.
struct Owner {
    uint32_t uid = 0, gid = 0;
    uint16_t mode = 0755; // the low 12 bits count
};

enum Access : uint32_t { kMayExec = 1, kMayWrite = 2, kMayRead = 4 };

// The process behind a request, as the kernel names it.
class Client {
public:
    Client(abi::IoRing& ring, const abi::IpcMsg& msg)
        : ring_(ring), pid_(msg.client_id), uid_(msg.client_uid), gid_(msg.client_gid) {}

    uint32_t uid() const { return uid_; }
    bool owns(const Owner& f) const { return uid_ == 0 || uid_ == f.uid; }

    // The kernel knows the supplementary groups.
    bool in_group(uint32_t gid) const {
        if (gid == gid_) return true;
        return gid <= UINT16_MAX && ring_call(ring_, make_sqe(abi::OpCode::kGroups, pid_, 0, gid, abi::kGroupsTest, 0)) > 0;
    }

    bool may(const Owner& f, uint32_t want) const {
        if (uid_ == 0) return true;
        uint32_t bits = f.mode;
        if (uid_ == f.uid) bits >>= 6;
        else if (((bits >> 3 ^ bits) & want) != 0 && in_group(f.gid)) bits >>= 3; // the group matters only if it differs
        return (bits & want) == want;
    }

    bool may_open(const Owner& f, uint64_t flags) const {
        const uint32_t write = (flags & (abi::kOpenWrite | abi::kOpenTrunc)) != 0 ? kMayWrite : 0u;
        const uint32_t exec = (flags & abi::kOpenExec) != 0 ? kMayExec : 0u;
        return may(f, write | exec | ((flags & abi::kOpenRead) != 0 || write == 0 ? kMayRead : 0u)); // with neither it is a read
    }

    // In a sticky directory only the owners of the file and of the directory remove or rename it.
    bool may_remove(const Owner& dir, const Owner& f) const {
        return may(dir, kMayWrite | kMayExec) && ((dir.mode & 01000u) == 0 || owns(f) || owns(dir));
    }

    // A hard link keeps a file and its blocks alive, so it takes more than being able to name the file.
    bool may_link(const Owner& f, bool regular) const {
        return owns(f) || (regular && (f.mode & 06000u) == 0 && may(f, kMayRead | kMayWrite));
    }

    // Of a new file in dir, which passes on its group with the set-group-id bit.
    Owner creates(const Owner& dir, uint16_t mode, bool is_dir) const {
        const bool inherit = (dir.mode & 02000u) != 0;
        return {uid_, inherit ? dir.gid : gid_, static_cast<uint16_t>(mode | (inherit && is_dir ? 02000u : 0u))};
    }

    // kChmod, kChown and the permission for kSetTimes: changes f if that is allowed.
    int32_t change(Owner& f, abi::FileControl op, const abi::FileAttributes& to) const {
        if (!owns(f)) return abi::kErrPerm;
        if (op == abi::FileControl::kSetTimes) return abi::kErrOk;
        if (op == abi::FileControl::kChmod) {
            const bool keep_sgid = uid_ == 0 || in_group(f.gid);
            f.mode = static_cast<uint16_t>(to.mode & (keep_sgid ? 07777u : 05777u));
            return abi::kErrOk;
        }
        if (op != abi::FileControl::kChown) return abi::kErrInval;
        const uint32_t uid = to.uid == UINT32_MAX ? f.uid : to.uid, gid = to.gid == UINT32_MAX ? f.gid : to.gid;
        if (uid_ != 0 && (uid != f.uid || (gid != f.gid && !in_group(gid)))) return abi::kErrPerm;
        if (uid != f.uid || gid != f.gid) f.mode &= 01777u;
        f.uid = uid, f.gid = gid;
        return abi::kErrOk;
    }

private:
    abi::IoRing& ring_;
    uint32_t pid_, uid_, gid_;
};

// Strips SUID/SGID bits on non-root file writes/truncates (POSIX semantics).
inline void strip_suid_sgid(uint16_t& mode) {
    mode &= static_cast<uint16_t>(~04000u);
    if (mode & 0010u) mode &= static_cast<uint16_t>(~02000u);
}

inline uint16_t strip_suid_sgid(uint16_t mode, uint32_t client_uid) {
    if (client_uid != 0u) strip_suid_sgid(mode);
    return mode;
}

// For file systems that store no owners or act as one user on their server: only uid 0 may change files there.
inline bool may_request(abi::IoRing& ring, const abi::IpcMsg& msg) {
    const auto op = static_cast<abi::OpCode>(msg.op);
    const bool changes = op == abi::OpCode::kOpen
        ? (msg.file_offset & (abi::kOpenWrite | abi::kOpenCreate | abi::kOpenTrunc | abi::kOpenAppend)) != 0
        : op == abi::OpCode::kWrite || op == abi::OpCode::kFtruncate || op == abi::OpCode::kMkdir ||
          op == abi::OpCode::kUnlink || op == abi::OpCode::kRename || op == abi::OpCode::kLink ||
          op == abi::OpCode::kFileControl;
    return !changes || Client(ring, msg).may(Owner{}, kMayWrite);
}

} // namespace usr
