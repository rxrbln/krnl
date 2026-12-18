// Filesystem space reporting over a filesystem server's /.fsinfo file
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/ring_client.h"

namespace usr {

constexpr uint32_t kFsSpaceFid = 0x7ffffffdu;
constexpr char kFsSpaceName[] = ".fsinfo";

inline bool is_fs_space(const IpcPathView& path) {
    return path.ok() && path.len() == sizeof(kFsSpaceName) - 1 &&
           __builtin_memcmp(path.data(), kFsSpaceName, sizeof(kFsSpaceName) - 1) == 0;
}

inline int32_t open_fs_space(uint64_t flags) {
    return (flags & (abi::kOpenWrite | abi::kOpenCreate | abi::kOpenTrunc)) ?
        abi::kErrPerm : static_cast<int32_t>(kFsSpaceFid);
}

inline int32_t read_fs_space(const abi::IpcMsg& msg, char* dst, abi::FsSpace space, const char* source) {
    if (!dst) return abi::kErrInval;
    for (size_t i = 0; source && source[i] && i + 1 < sizeof(space.source); ++i) space.source[i] = source[i];
    return static_cast<int32_t>(read_slice(reinterpret_cast<const char*>(&space), sizeof(space),
                                          msg.file_offset, dst + msg.shm_offset, msg.len));
}

} // namespace usr
