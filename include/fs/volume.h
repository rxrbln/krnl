// What the start of a volume holds: file systems, encrypted volumes, partition tables and swap headers.
// Used by the kernel (swap) and the tools.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "fs/btrfs.h"
#include "fs/exfat.h"
#include "fs/ext2.h"
#include "fs/reiserfs.h"

namespace volume {

// Bytes from the start of a volume that the checks read, zero beyond its end
inline constexpr size_t kProbeBytes = btrfs::kSuperblockOffset + 4096u;

// The file system or container in b (kProbeBytes), nullptr if none is known
inline const char* content(const uint8_t* b) {
    const auto has = [&](size_t at, const char* mark, size_t n) { return __builtin_memcmp(b + at, mark, n) == 0; };
    if (abi::rd_le16(b + ext2::kSuperOffset + ext2::kSbMagic) == ext2::kMagic) return "an ext2, ext3 or ext4 file system";
    if (abi::rd_le64(b + btrfs::kSuperblockOffset + btrfs::kSuperMagicAt) == btrfs::kSuperMagic) return "a btrfs file system";
    if (reiserfs::magic_valid(b + reiserfs::kSuperOffset) || reiserfs::magic_valid(b + reiserfs::kSuperOffsetOld)) return "a ReiserFS file system";
    if (has(0, "LUKS\xBA\xBE", 6)) return "an encrypted volume";
    if (has(exfat::kBsFsName, exfat::kFsName, exfat::kFsNameSize)) return "an exFAT file system";
    if (has(54, "FAT1", 4) || has(82, "FAT32", 5)) return "a FAT file system";
    if (has(3, "NTFS    ", 8)) return "an NTFS file system";
    if (has(0, "XFSB", 4)) return "an XFS file system";
    return nullptr;
}

// A partition table of a whole disk in b, nullptr if there is none
inline const char* partition_table(const uint8_t* b) {
    if (__builtin_memcmp(b + 512, "EFI PART", 8) == 0) return "a GPT partition table";
    if (b[510] != 0x55 || b[511] != 0xAA) return nullptr;
    for (size_t e = 446; e < 510; e += 16) // an entry with a type, a valid boot flag and a start
        if (b[e + 4] != 0 && (b[e] == 0 || b[e] == 0x80) && abi::rd_le32(b + e + 8) != 0) return "an MBR partition table";
    return nullptr;
}

// Linux v1 swap header: "SWAPSPACE2" at the end of the first 4 KiB
inline bool has_swap_header(const uint8_t* b) { return __builtin_memcmp(b + 4086, "SWAPSPACE2", 10) == 0; }

// Why swap must not go onto this volume, nullptr if it may: a swap header, or nothing known there
inline const char* swap_refusal(const uint8_t* b) {
    if (has_swap_header(b)) return nullptr;
    const char* there = content(b);
    return there ? there : partition_table(b);
}

} // namespace volume
