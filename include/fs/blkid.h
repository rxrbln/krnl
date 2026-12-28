// Shared blkid-style volume signature probing and metadata extraction (filesystems, swap, LUKS, partition tables)
// Used by kernel swap, blk-srv/volume probing, filesystem servers (UUID=/LABEL=), mkfs.*, swapon, and wipefs.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"
#include "fs/btrfs.h"
#include "fs/exfat.h"
#include "fs/ext2.h"
#include "fs/fat.h"
#include "fs/part.h"
#include "fs/reiserfs.h"
#include "fs/uuid.h"

namespace blkid {

inline constexpr size_t kProbeBytes = btrfs::kSuperblockOffset + 4096u; // 68 KiB head covers all primary superblocks

// Linux v1 swap header offsets within the first 4 KiB page
inline constexpr size_t kSwapVersionOff  = 1024u;
inline constexpr size_t kSwapLastPageOff = 1028u;
inline constexpr size_t kSwapUuidOff     = 1036u;
inline constexpr size_t kSwapLabelOff    = 1052u;
inline constexpr size_t kSwapMagicOff    = 4086u;

enum class Usage : uint8_t {
    kFilesystem     = 0,
    kCrypto         = 1,
    kOther          = 2, // swap
    kPartitionTable = 3,
    kRaid           = 4,
};

inline const char* usage_name(Usage u) {
    switch (u) {
    case Usage::kFilesystem:     return "filesystem";
    case Usage::kCrypto:         return "crypto";
    case Usage::kOther:          return "other";
    case Usage::kPartitionTable: return "partitiontable";
    case Usage::kRaid:           return "raid";
    }
    return "unknown";
}

struct Signature {
    const char* type        = nullptr; // canonical blkid TYPE (e.g. "ext4", "btrfs", "reiserfs", "vfat", "gpt", "dos")
    const char* description = nullptr; // human-readable phrase (e.g. "a btrfs file system")
    Usage       usage       = Usage::kFilesystem;
    uint64_t    magic_off   = 0;       // exact byte offset of the magic bytes on the device
    uint32_t    magic_len   = 0;       // number of magic bytes to zero when wiping
    bool        is_backup   = false;   // secondary/backup superblock or partition header
    char        uuid[uuid::kTextSize]{};
    char        label[65]{};
};

namespace detail {

inline void copy_clean_label(const uint8_t* raw, size_t max_len, char (&out)[65], bool trim_spaces) {
    size_t len = 0;
    while (len < max_len && raw[len] != 0u) ++len;
    if (trim_spaces) {
        while (len > 0u && raw[len - 1u] == ' ') --len;
    }
    if (len >= sizeof(out)) len = sizeof(out) - 1u;
    for (size_t i = 0; i < len; ++i) {
        const uint8_t c = raw[i];
        out[i] = (c < 0x20u || c == 0x7Fu) ? '?' : static_cast<char>(c);
    }
    out[len] = '\0';
}

inline bool mem_eq(const uint8_t* p, const char* s, size_t n) {
    return __builtin_memcmp(p, s, n) == 0;
}

} // namespace detail

// Probe a head buffer (up to kProbeBytes bytes from offset 0) for ALL filesystem, swap, LUKS,
// and partition-table signatures. Invokes `emit(const Signature&)` for every signature found.
template <class Emit>
inline void probe_head(const uint8_t* b, size_t len, Emit&& emit) {
    if (!b || len < 512u) return;

    // 1. ext2 / ext3 / ext4 (superblock at 1024)
    if (len >= ext2::kSuperOffset + ext2::kSuperSize) {
        const uint8_t* const sb = b + ext2::kSuperOffset;
        if (abi::rd_le16(sb + ext2::kSbMagic) == ext2::kMagic &&
            abi::rd_le32(sb + ext2::kSbLogBlockSize) <= 6u &&
            abi::rd_le32(sb + ext2::kSbBlocksCount) != 0u &&
            abi::rd_le32(sb + ext2::kSbBlocksPerGroup) != 0u) {
            const uint32_t compat = abi::rd_le32(sb + ext2::kSbFeatureCompat);
            const uint32_t incompat = abi::rd_le32(sb + ext2::kSbFeatureIncompat);
            const bool is_ext4 = (incompat & (ext2::kIncompatExtents | ext2::kIncompat64Bit | ext2::kIncompatFlexBg)) != 0u;
            const bool is_ext3 = !is_ext4 && (compat & ext2::kCompatHasJournal) != 0u;
            Signature s{};
            s.type = is_ext4 ? "ext4" : (is_ext3 ? "ext3" : "ext2");
            s.description = "an ext2, ext3 or ext4 file system";
            s.usage = Usage::kFilesystem;
            s.magic_off = ext2::kSuperOffset + ext2::kSbMagic;
            s.magic_len = 2u;
            if (!uuid::is_zero(sb + ext2::kSbUuid)) uuid::format(sb + ext2::kSbUuid, s.uuid);
            detail::copy_clean_label(sb + ext2::kSbVolumeName, ext2::kVolumeNameLen, s.label, false);
            emit(s);
        }
    }

    // 2. Btrfs primary superblock (64 KiB)
    if (len >= btrfs::kSuperblockOffset + 0x1000u) {
        const uint8_t* const sb = b + btrfs::kSuperblockOffset;
        if (abi::rd_le64(sb + btrfs::kSuperMagicAt) == btrfs::kSuperMagic) {
            Signature s{};
            s.type = "btrfs";
            s.description = "a btrfs file system";
            s.usage = Usage::kFilesystem;
            s.magic_off = btrfs::kSuperblockOffset + btrfs::kSuperMagicAt;
            s.magic_len = 8u;
            if (!uuid::is_zero(sb + btrfs::kSuperFsid)) uuid::format(sb + btrfs::kSuperFsid, s.uuid);
            detail::copy_clean_label(sb + btrfs::kSuperLabel, btrfs::kSuperLabelSize, s.label, false);
            emit(s);
        }
    }

    // 3. ReiserFS v3.6 / v3.5 (64 KiB primary, or legacy 8 KiB superblock)
    const auto probe_reiser = [&](size_t off) {
        if (len < off + 204u) return;
        const uint8_t* const sb = b + off;
        if (!reiserfs::magic_valid(sb)) return;
        const bool is_v2 = reiserfs::magic_is_v2(sb);
        Signature s{};
        s.type = "reiserfs";
        s.description = "a ReiserFS file system";
        s.usage = Usage::kFilesystem;
        s.magic_off = off + reiserfs::kSbMagic;
        s.magic_len = is_v2 ? 10u : 9u;
        if (is_v2) {
            if (!uuid::is_zero(sb + reiserfs::kSbUuid)) uuid::format(sb + reiserfs::kSbUuid, s.uuid);
            detail::copy_clean_label(sb + reiserfs::kSbLabel, 16u, s.label, false);
        }
        emit(s);
    };
    probe_reiser(reiserfs::kSuperOffset);
    probe_reiser(reiserfs::kSuperOffsetOld);

    // 4. LUKS1 / LUKS2 encrypted container (offset 0)
    if (detail::mem_eq(b, "LUKS\xBA\xBE", 6u)) {
        Signature s{};
        s.type = "crypto_LUKS";
        s.description = "an encrypted volume";
        s.usage = Usage::kCrypto;
        s.magic_off = 0u;
        s.magic_len = 6u;
        const uint16_t ver = abi::rd_be16(b + 6u);
        if (ver == 1u && len >= 208u) {
            size_t n = 0;
            while (n < 36u && b[168u + n] != 0u) { s.uuid[n] = static_cast<char>(b[168u + n]); ++n; }
            s.uuid[n] = '\0';
        }
        emit(s);
    }

    // 5. exFAT (boot sector at 0)
    if (detail::mem_eq(b + exfat::kBsFsName, exfat::kFsName, exfat::kFsNameSize)) {
        Signature s{};
        s.type = "exfat";
        s.description = "an exFAT file system";
        s.usage = Usage::kFilesystem;
        s.magic_off = exfat::kBsFsName;
        s.magic_len = exfat::kFsNameSize;
        uuid::format_serial(abi::rd_le32(b + exfat::kBsSerial), s.uuid);
        emit(s);
    }

    // 6. FAT12 / FAT16 / FAT32 (boot sector at 0)
    const bool fat32 = detail::mem_eq(b + fat::kBsExt32 + fat::kExtType, "FAT32", 5u);
    const bool fat16 = !fat32 && detail::mem_eq(b + fat::kBsExt16 + fat::kExtType, "FAT1", 4u);
    if (fat32 || fat16) {
        const size_t ext = fat32 ? fat::kBsExt32 : fat::kBsExt16;
        Signature s{};
        s.type = "vfat";
        s.description = "a FAT file system";
        s.usage = Usage::kFilesystem;
        s.magic_off = ext + fat::kExtType;
        s.magic_len = fat32 ? 5u : 4u;
        uuid::format_serial(abi::rd_le32(b + ext + fat::kExtSerial), s.uuid);
        if (!detail::mem_eq(b + ext + fat::kExtLabel, "NO NAME    ", fat::kNameSize)) {
            detail::copy_clean_label(b + ext + fat::kExtLabel, fat::kNameSize, s.label, true);
        }
        emit(s);
    }

    // 7. NTFS (offset 3)
    if (detail::mem_eq(b + 3u, "NTFS    ", 8u)) {
        Signature s{};
        s.type = "ntfs";
        s.description = "an NTFS file system";
        s.usage = Usage::kFilesystem;
        s.magic_off = 3u;
        s.magic_len = 8u;
        emit(s);
    }

    // 8. XFS (offset 0)
    if (detail::mem_eq(b, "XFSB", 4u)) {
        Signature s{};
        s.type = "xfs";
        s.description = "an XFS file system";
        s.usage = Usage::kFilesystem;
        s.magic_off = 0u;
        s.magic_len = 4u;
        if (len >= 120u) {
            if (!uuid::is_zero(b + 32u)) uuid::format(b + 32u, s.uuid);
            detail::copy_clean_label(b + 108u, 12u, s.label, false);
        }
        emit(s);
    }

    // 9. SquashFS v4 (offset 0)
    if (abi::rd_le32(b) == 0x73717368u) {
        Signature s{};
        s.type = "squashfs";
        s.description = "a SquashFS file system";
        s.usage = Usage::kFilesystem;
        s.magic_off = 0u;
        s.magic_len = 4u;
        emit(s);
    }

    // 10. HFS+ / HFSX (volume header at 1024)
    if (len >= 1026u && (detail::mem_eq(b + 1024u, "H+", 2u) || detail::mem_eq(b + 1024u, "HX", 2u))) {
        Signature s{};
        s.type = "hfsplus";
        s.description = "an HFS+ file system";
        s.usage = Usage::kFilesystem;
        s.magic_off = 1024u;
        s.magic_len = 2u;
        emit(s);
    }

    // 11. ISO9660 (Primary Volume Descriptor at 32 KiB)
    if (len >= 32840u && b[32768u] == 1u && detail::mem_eq(b + 32769u, "CD001", 5u)) {
        Signature s{};
        s.type = "iso9660";
        s.description = "an ISO 9660 file system";
        s.usage = Usage::kFilesystem;
        s.magic_off = 32769u;
        s.magic_len = 5u;
        detail::copy_clean_label(b + 32808u, 32u, s.label, true);
        emit(s);
    }

    // 12. UDF (NSR02/NSR03 recognition sequence at 32 KiB..38 KiB)
    if (len >= 38912u && detail::mem_eq(b + 32769u, "BEA01", 5u)) {
        for (size_t off = 34816u; off <= 36864u; off += 2048u) {
            if (detail::mem_eq(b + off + 1u, "NSR02", 5u) || detail::mem_eq(b + off + 1u, "NSR03", 5u)) {
                Signature s{};
                s.type = "udf";
                s.description = "a UDF file system";
                s.usage = Usage::kFilesystem;
                s.magic_off = off + 1u;
                s.magic_len = 5u;
                emit(s);
                break;
            }
        }
    }

    // 13. Linux v1 swap ("SWAPSPACE2" at 4086)
    if (len >= kSwapMagicOff + 10u && detail::mem_eq(b + kSwapMagicOff, "SWAPSPACE2", 10u)) {
        Signature s{};
        s.type = "swap";
        s.description = "Linux swap space";
        s.usage = Usage::kOther;
        s.magic_off = kSwapMagicOff;
        s.magic_len = 10u;
        if (!uuid::is_zero(b + kSwapUuidOff)) uuid::format(b + kSwapUuidOff, s.uuid);
        detail::copy_clean_label(b + kSwapLabelOff, 16u, s.label, false);
        emit(s);
    }

    // 14. Partition tables: GPT, DOS (MBR), APM, Sun, SGI
    if (len >= 1024u && part::has_gpt_header(b + 512u)) {
        Signature s{};
        s.type = "gpt";
        s.description = "a GPT partition table";
        s.usage = Usage::kPartitionTable;
        s.magic_off = 512u;
        s.magic_len = 8u;
        if (!uuid::is_zero(b + 512u + part::kGptDiskGuidOff)) {
            uuid::format_guid(b + 512u + part::kGptDiskGuidOff, s.uuid);
        }
        emit(s);
    } else if (len >= 4096u + 512u && part::has_gpt_header(b + 4096u)) {
        Signature s{};
        s.type = "gpt";
        s.description = "a GPT partition table";
        s.usage = Usage::kPartitionTable;
        s.magic_off = 4096u;
        s.magic_len = 8u;
        if (!uuid::is_zero(b + 4096u + part::kGptDiskGuidOff)) {
            uuid::format_guid(b + 4096u + part::kGptDiskGuidOff, s.uuid);
        }
        emit(s);
    }

    // DOS MBR (skip if boot sector is FAT/exFAT/NTFS with no real partition table entries,
    // or if this is purely a protective MBR paired with a GPT header already reported above).
    if (part::has_valid_mbr_entries(b) && !(fat32 || fat16 || detail::mem_eq(b + exfat::kBsFsName, exfat::kFsName, 8u) || detail::mem_eq(b + 3u, "NTFS    ", 8u))) {
        Signature s{};
        s.type = "dos";
        s.description = "an MBR partition table";
        s.usage = Usage::kPartitionTable;
        s.magic_off = part::kMbrSigOff;
        s.magic_len = 2u;
        const uint32_t dsig = abi::rd_le32(b + part::kMbrDiskSigOff);
        if (dsig != 0u) {
            const size_t n = uuid::put_hex(s.uuid, 0, dsig, 8u);
            s.uuid[n] = '\0';
        }
        emit(s);
    }

    if (len >= 1024u && part::has_apm_map(b, b + 512u)) {
        Signature s{};
        s.type = "mac";
        s.description = "an Apple partition map";
        s.usage = Usage::kPartitionTable;
        s.magic_off = 512u;
        s.magic_len = 2u;
        emit(s);
    }
    if (part::has_sun_label(b)) {
        Signature s{};
        s.type = "sun";
        s.description = "a Sun disklabel";
        s.usage = Usage::kPartitionTable;
        s.magic_off = part::kSunMagicOff;
        s.magic_len = 2u;
        emit(s);
    }
    if (part::has_sgi_label(b)) {
        Signature s{};
        s.type = "sgi";
        s.description = "an SGI disklabel";
        s.usage = Usage::kPartitionTable;
        s.magic_off = part::kSgiMagicOff;
        s.magic_len = 4u;
        emit(s);
    }
}

// Probe backup signatures beyond the 68 KiB head (GPT backup header, Btrfs backup superblocks,
// exFAT backup boot sector) using a byte-offset read callback `read_at(uint64_t off, uint8_t* dst, size_t len)`.
template <class ReadAt, class Emit>
inline void probe_backups(uint64_t dev_bytes, uint32_t sector_size, ReadAt&& read_at, Emit&& emit) {
    uint8_t buf[512]{};

    // GPT backup header at the last sector (512B and 4096B sector sizes).
    const uint32_t ss = (sector_size >= 512u && sector_size <= 4096u) ? sector_size : 512u;
    if (dev_bytes >= static_cast<uint64_t>(ss) * 2u) {
        const uint64_t off = dev_bytes - ss;
        if (read_at(off, buf, sizeof(buf)) && part::has_gpt_header(buf)) {
            Signature s{};
            s.type = "gpt";
            s.description = "a GPT backup partition table";
            s.usage = Usage::kPartitionTable;
            s.magic_off = off;
            s.magic_len = 8u;
            s.is_backup = true;
            if (!uuid::is_zero(buf + part::kGptDiskGuidOff)) uuid::format_guid(buf + part::kGptDiskGuidOff, s.uuid);
            emit(s);
        }
    }

    // Btrfs backup superblocks (64 MiB and 256 GiB).
    for (size_t i = 1u; i < 3u; ++i) {
        const uint64_t sb_off = btrfs::kSuperblocks[i];
        if (dev_bytes >= sb_off + 4096u && read_at(sb_off, buf, sizeof(buf)) &&
            abi::rd_le64(buf + btrfs::kSuperMagicAt) == btrfs::kSuperMagic) {
            Signature s{};
            s.type = "btrfs";
            s.description = "a btrfs backup superblock";
            s.usage = Usage::kFilesystem;
            s.magic_off = sb_off + btrfs::kSuperMagicAt;
            s.magic_len = 8u;
            s.is_backup = true;
            if (!uuid::is_zero(buf + btrfs::kSuperFsid)) uuid::format(buf + btrfs::kSuperFsid, s.uuid);
            emit(s);
        }
    }

    // exFAT backup boot sector (at 12 * sector_size).
    for (uint32_t ex_ss = 512u; ex_ss <= 4096u; ex_ss *= 2u) {
        const uint64_t off = static_cast<uint64_t>(exfat::kBootSectors) * ex_ss;
        if (dev_bytes >= off + 512u && read_at(off, buf, sizeof(buf)) &&
            detail::mem_eq(buf + exfat::kBsFsName, exfat::kFsName, exfat::kFsNameSize)) {
            Signature s{};
            s.type = "exfat";
            s.description = "an exFAT backup boot sector";
            s.usage = Usage::kFilesystem;
            s.magic_off = off + exfat::kBsFsName;
            s.magic_len = exfat::kFsNameSize;
            s.is_backup = true;
            uuid::format_serial(abi::rd_le32(buf + exfat::kBsSerial), s.uuid);
            emit(s);
            break;
        }
    }
}

} // namespace blkid
