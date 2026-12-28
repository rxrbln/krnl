// What the start of a volume holds: file systems, encrypted volumes, partition tables and swap headers.
// Thin facade over include/fs/blkid.h and include/fs/uuid.h, used by the kernel (swap) and tools.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "fs/blkid.h"
#include "fs/uuid.h"

namespace volume {

inline constexpr size_t kProbeBytes      = blkid::kProbeBytes;
inline constexpr size_t kSwapVersionOff  = blkid::kSwapVersionOff;
inline constexpr size_t kSwapLastPageOff = blkid::kSwapLastPageOff;
inline constexpr size_t kSwapUuidOff     = blkid::kSwapUuidOff;
inline constexpr size_t kSwapLabelOff    = blkid::kSwapLabelOff;
inline constexpr size_t kSwapMagicOff    = blkid::kSwapMagicOff;

inline void set_uuid_v4(uint8_t u[16]) { uuid::set_v4(u); }
inline void format_uuid(const uint8_t u[16], char out[37]) { uuid::format(u, out); }

// The file system or container in b (kProbeBytes), nullptr if none is known
inline const char* content(const uint8_t* b) {
    const char* found = nullptr;
    blkid::probe_head(b, kProbeBytes, [&](const blkid::Signature& s) {
        if (!found && s.usage != blkid::Usage::kPartitionTable && s.usage != blkid::Usage::kOther) {
            found = s.description;
        }
    });
    return found;
}

// A partition table of a whole disk in b, nullptr if there is none
inline const char* partition_table(const uint8_t* b) {
    const char* found = nullptr;
    blkid::probe_head(b, kProbeBytes, [&](const blkid::Signature& s) {
        if (!found && s.usage == blkid::Usage::kPartitionTable) {
            found = s.description;
        }
    });
    return found;
}

// Linux v1 swap header: "SWAPSPACE2" at the end of the first 4 KiB
inline bool has_swap_header(const uint8_t* b) { return __builtin_memcmp(b + kSwapMagicOff, "SWAPSPACE2", 10) == 0; }

// Why swap must not go onto this volume, nullptr if it may: a swap header, or nothing known there
inline const char* swap_refusal(const uint8_t* b) {
    if (has_swap_header(b)) return nullptr;
    const char* there = content(b);
    return there ? there : partition_table(b);
}

} // namespace volume
