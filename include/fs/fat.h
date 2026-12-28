// On-disk format of FAT12, FAT16 and FAT32 with VFAT long names, for fat-srv, mkfs.fat and fsck.fat
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/cp437.h"
#include "abi/endian.h"
#include "fs/upcase.h"

namespace fat {

using abi::rd_le16;
using abi::rd_le32;
using abi::wr_le16;
using abi::wr_le32;

constexpr uint32_t kSector = 512;

// Boot sector
constexpr size_t kBsOemName      = 3;
constexpr size_t kBpbSectorSize  = 11;
constexpr size_t kBpbClusterSecs = 13;
constexpr size_t kBpbReserved    = 14;
constexpr size_t kBpbFats        = 16;
constexpr size_t kBpbRootEntries = 17;
constexpr size_t kBpbTotal16     = 19;
constexpr size_t kBpbMedia       = 21;
constexpr size_t kBpbFatSecs16   = 22;
constexpr size_t kBpbTrackSecs   = 24;
constexpr size_t kBpbHeads       = 26;
constexpr size_t kBpbHidden      = 28;
constexpr size_t kBpbTotal32     = 32;
constexpr size_t kBpbFatSecs32   = 36; // from here on FAT32 only
constexpr size_t kBpbExtFlags    = 40;
constexpr size_t kBpbRootCluster = 44;
constexpr size_t kBpbInfoSector  = 48;
constexpr size_t kBpbBackupBoot  = 50;
constexpr size_t kBsExt16        = 36; // drive number, flags, 0x29, serial number, label, type
constexpr size_t kBsExt32        = 64;
constexpr size_t kExtFlags       = 1;
constexpr size_t kExtSignature   = 2;
constexpr size_t kExtSerial      = 3;
constexpr size_t kExtLabel       = 7;
constexpr size_t kExtType        = 18;
constexpr size_t kExtSize        = 26;
constexpr uint8_t kExtHasSerial  = 0x29;
constexpr uint8_t kExtDirty      = 0x01; // not unmounted
constexpr size_t kBootSignature  = 510;

// FSInfo sector of FAT32
constexpr uint32_t kInfoLead     = 0x41615252u;
constexpr uint32_t kInfoStruct   = 0x61417272u;
constexpr uint32_t kInfoTrail    = 0xAA550000u;
constexpr size_t kInfoStructAt   = 484;
constexpr size_t kInfoFree       = 488;
constexpr size_t kInfoNext       = 492;
constexpr size_t kInfoTrailAt    = 508;
constexpr uint32_t kInfoUnknown  = 0xFFFFFFFFu;

// FAT entries of 12 and 16 bits are widened to these values of FAT32.
constexpr uint32_t kEntryMask    = 0x0FFFFFFFu;
constexpr uint32_t kBad          = 0x0FFFFFF7u;
constexpr uint32_t kEoc          = 0x0FFFFFF8u; // and above
constexpr uint32_t kLast         = 0x0FFFFFFFu; // the end mark to write
constexpr uint32_t kClusters12   = 4085; // that many are too much for FAT12
constexpr uint32_t kClusters16   = 65525;
constexpr uint32_t kMostClusters = 0x0FFFFFF5u;

// Directory entries
constexpr size_t kEntrySize      = 32;
constexpr uint32_t kSectorEntries = kSector / kEntrySize;
constexpr size_t kNameSize       = 11;
constexpr size_t kDirAttr        = 11;
constexpr size_t kDirCase        = 12;
constexpr size_t kDirCreateTime  = 14;
constexpr size_t kDirCreateDate  = 16;
constexpr size_t kDirAccessDate  = 18;
constexpr size_t kDirClusterHigh = 20;
constexpr size_t kDirWriteTime   = 22;
constexpr size_t kDirWriteDate   = 24;
constexpr size_t kDirClusterLow  = 26;
constexpr size_t kDirSize        = 28;
constexpr uint8_t kDirEnd        = 0x00; // first byte of the entry behind the last one
constexpr uint8_t kDirFree       = 0xE5;
constexpr uint8_t kCaseBits      = 0x18; // name and extension in lower case; the others are reserved
constexpr uint8_t kAttrReadOnly  = 0x01;
constexpr uint8_t kAttrVolumeId  = 0x08;
constexpr uint8_t kAttrLfn       = 0x0F;
constexpr uint8_t kAttrDir       = 0x10;
constexpr uint8_t kAttrArchive   = 0x20;

// Entries of a long name
constexpr size_t kLfnChecksum    = 13;
constexpr uint8_t kLfnLast       = 0x40; // in the first byte, with the number of the part
constexpr uint32_t kLfnChars     = 13;
constexpr uint32_t kLfnMostParts = 20;
constexpr uint32_t kLongest      = 255;
constexpr uint8_t kLfnAt[kLfnChars] = {1, 3, 5, 7, 9, 14, 16, 18, 20, 22, 24, 28, 30};

// Where everything is on a volume
struct Geometry {
    uint32_t bytes_per_sec;
    uint32_t sec_per_clus;
    uint32_t clus_size;
    uint32_t rsvd_sec_cnt;
    uint32_t num_fats;
    uint32_t fat_sz;
    uint32_t fat_bits;     // 12, 16 or 32
    uint32_t root_clus;    // 0 on FAT12 and FAT16: the root is the fixed region below
    uint32_t root_sec;
    uint32_t root_entries;
    uint32_t total_sec;
    uint32_t data_start_sec;
    uint32_t max_clus;
    uint32_t fs_info; // sector of the free cluster count, 0: none

    bool parse(const uint8_t boot[kSector]) {
        if (boot[kBootSignature] != 0x55u || boot[kBootSignature + 1] != 0xAAu) return false;
        const uint32_t spc = boot[kBpbClusterSecs], rsvd = rd_le16(boot + kBpbReserved), nfats = boot[kBpbFats];
        const uint32_t root_cnt = rd_le16(boot + kBpbRootEntries), fsz16 = rd_le16(boot + kBpbFatSecs16), tot16 = rd_le16(boot + kBpbTotal16);
        if (rd_le16(boot + kBpbSectorSize) != kSector || spc == 0 || (spc & (spc - 1u)) != 0 || spc > 64u) return false;
        if (rsvd == 0 || nfats == 0 || nfats > 4u) return false;
        const uint32_t fsz = fsz16 != 0 ? fsz16 : rd_le32(boot + kBpbFatSecs32);
        const uint32_t root_secs = (root_cnt * kEntrySize + kSector - 1u) / kSector;
        const uint32_t tot = tot16 != 0 ? tot16 : rd_le32(boot + kBpbTotal32);
        const uint64_t first_data = rsvd + uint64_t{nfats} * fsz + root_secs;
        if (fsz == 0 || tot <= first_data) return false;
        const uint32_t data_start = static_cast<uint32_t>(first_data), clus_cnt = (tot - data_start) / spc;
        // The count of clusters decides the type. A volume without a 16-bit FAT size and
        // a fixed root can only be laid out as FAT32, whatever its count.
        const uint32_t bits = (fsz16 == 0 && root_cnt == 0) ? 32u : clus_cnt < kClusters12 ? 12u : clus_cnt < kClusters16 ? 16u : 0u;
        const uint32_t rclus = rd_le32(boot + kBpbRootCluster), info = rd_le16(boot + kBpbInfoSector);
        if (bits == 32u) {
            if (rclus < 2u || clus_cnt < 16u) return false;
        } else {
            if (bits == 0u || fsz16 == 0 || root_cnt == 0 || clus_cnt == 0u) return false;
            if (boot[kBpbMedia] != 0xF0u && boot[kBpbMedia] < 0xF8u) return false;
            if (uint64_t{fsz} * (kSector * 8u) / bits < clus_cnt + 2u) return false;
        }
        bytes_per_sec  = kSector;
        sec_per_clus   = spc;
        clus_size      = kSector * spc;
        rsvd_sec_cnt   = rsvd;
        fs_info        = bits == 32u && info < rsvd ? info : 0;
        num_fats       = nfats;
        fat_sz         = fsz;
        fat_bits       = bits;
        root_clus      = bits == 32u ? rclus : 0u;
        root_sec       = data_start - root_secs;
        root_entries   = bits == 32u ? 0u : root_cnt;
        total_sec      = tot;
        data_start_sec = data_start;
        max_clus       = clus_cnt + 2u;
        return true;
    }

    bool fat_holds_all() const { return max_clus <= uint64_t{fat_sz} * (kSector * 8u) / fat_bits; }
    bool is_cluster(uint32_t clus) const { return clus >= 2u && clus < max_clus; }
    uint32_t clus_to_sec(uint32_t clus) const { return data_start_sec + (clus - 2u) * sec_per_clus; }

    uint32_t fat_entry_off(uint32_t clus) const { return fat_bits == 12u ? clus + clus / 2u : clus * (fat_bits / 8u); }
    uint32_t fat_entry_len() const { return fat_bits == 32u ? 4u : 2u; }
    uint32_t fat_entry_mask() const { return fat_bits == 32u ? kEntryMask : (1u << fat_bits) - 1u; }

    // The value in the bytes of an entry, as on FAT32: the marks of FAT12 and FAT16 for bad clusters and the end are widened.
    uint32_t fat_decode(uint32_t clus, uint32_t bytes) const {
        const uint32_t mask = fat_entry_mask(), val = (fat_bits == 12u && (clus & 1u) ? bytes >> 4 : bytes) & mask;
        return val >= mask - 8u ? val | (kEntryMask ^ mask) : val;
    }
    // The bytes with a new value. The reserved bits of FAT32 and the neighbour of a 12-bit entry stay.
    uint32_t fat_encode(uint32_t clus, uint32_t bytes, uint32_t val) const {
        const uint32_t mask = fat_entry_mask(), shift = fat_bits == 12u && (clus & 1u) ? 4u : 0u;
        return (bytes & ~(mask << shift)) | ((val & mask) << shift);
    }

    uint32_t entry_clus(const uint8_t* e) const {
        return (fat_bits == 32u ? uint32_t{rd_le16(e + kDirClusterHigh)} << 16 : 0u) | rd_le16(e + kDirClusterLow);
    }
};

inline void set_entry_clus(uint8_t* e, uint32_t clus) {
    wr_le16(e + kDirClusterHigh, static_cast<uint16_t>(clus >> 16));
    wr_le16(e + kDirClusterLow, static_cast<uint16_t>(clus));
}

inline bool is_info_sector(const uint8_t* s) { return rd_le32(s) == kInfoLead && rd_le32(s + kInfoStructAt) == kInfoStruct; }

// --- Names ---

inline char to_upper(char c) { return c >= 'a' && c <= 'z' ? static_cast<char>(c - 'a' + 'A') : c; }

inline bool is_dot_or_dotdot(const char* s, size_t n) { return (n == 1 && s[0] == '.') || (n == 2 && s[0] == '.' && s[1] == '.'); }

inline uint8_t lfn_checksum(const uint8_t sname[kNameSize]) {
    uint8_t sum = 0;
    for (size_t i = 0; i < kNameSize; ++i) sum = static_cast<uint8_t>(((sum & 1u) ? 0x80u : 0u) + (sum >> 1) + sname[i]);
    return sum;
}

constexpr size_t kShortText = (kNameSize + 1) * 3 + 1; // "NAME.EXT" in UTF-8 with a NUL

inline size_t format_short_name(const uint8_t raw[kNameSize], char* out) {
    size_t n = 0, base_end = 8, ext_end = 3;
    // The first byte 0x05 stands for 0xe5, which marks a free entry.
    const auto put = [&](uint8_t c) { n += utf8::encode(cp437::decode(n == 0 && c == 0x05u ? 0xE5u : c), out + n); };
    while (base_end > 0 && raw[base_end - 1] == ' ') --base_end;
    while (ext_end > 0 && raw[8 + ext_end - 1] == ' ') --ext_end;
    for (size_t i = 0; i < base_end; ++i) put(raw[i]);
    if (ext_end > 0) out[n++] = '.';
    for (size_t i = 0; i < ext_end; ++i) put(raw[8 + i]);
    out[n] = '\0';
    return n;
}

// Collects the entries of a long name, which come before the short one from the last part to the first.
struct LongName {
    char     text[kLfnMostParts * kLfnChars * 3u + 1u]; // in UTF-8, once all parts are there
    uint16_t units[kLfnMostParts * kLfnChars];
    uint32_t start = 0; // index of its first entry
    uint32_t parts = 0;
    uint32_t seen = 0; // the number of the part that came last, 0: none
    uint8_t  sum = 0;

    void clear() { seen = 0; }

    bool add(const uint8_t* e, uint32_t index) { // false: this part does not follow the one before
        const uint32_t part = e[0] & 0x1Fu;
        const bool first = (e[0] & kLfnLast) != 0;
        if (part == 0 || part > kLfnMostParts || (!first && (part + 1u != seen || e[kLfnChecksum] != sum))) {
            clear();
            return false;
        }
        if (first) {
            __builtin_memset(units, 0, sizeof(units));
            start = index;
            parts = part;
            sum = e[kLfnChecksum];
        }
        seen = part;
        for (size_t k = 0; k < kLfnChars; ++k) {
            const uint16_t c = rd_le16(e + kLfnAt[k]);
            if (c == 0 || c == 0xFFFFu) break;
            units[(part - 1u) * kLfnChars + k] = c;
        }
        if (part == 1u) {
            size_t count = 0, n = 0;
            while (count < parts * kLfnChars && units[count] != 0) ++count;
            utf8::from_utf16(count, [&](size_t i) { return uint32_t{units[i]}; }, [&](uint32_t c) { n += utf8::encode(c, text + n); });
            text[n] = '\0';
        }
        return true;
    }
    bool belongs_to(const uint8_t* e) const { return seen == 1u && lfn_checksum(e) == sum; }
    size_t length() const {
        size_t n = 0;
        while (text[n]) ++n;
        return n;
    }
};

// Characters forbidden in FAT 8.3 names and volume labels
inline bool is_bad_name_char(uint8_t c) {
    for (const char* bad = "\"*+,./:;<=>?[\\]|"; *bad; ++bad) {
        if (c == static_cast<uint8_t>(*bad)) return true;
    }
    return false;
}

// --- Times ---

// Seconds since 1970 as date and time, both 0 out of the range from 1980 to 2107
inline void encode_time(uint64_t secs, uint16_t* date, uint16_t* time) {
    *date = *time = 0;
    if (secs < 315532800u || secs >= 4354819200u) return;
    // Civil from days (Howard Hinnant)
    const uint32_t tod = static_cast<uint32_t>(secs % 86400u);
    const uint32_t z = static_cast<uint32_t>(secs / 86400u) + 719468u, era = z / 146097u, doe = z - era * 146097u;
    const uint32_t yoe = (doe - doe / 1460u + doe / 36524u - doe / 146096u) / 365u;
    const uint32_t doy = doe - (365u * yoe + yoe / 4u - yoe / 100u), mp = (5u * doy + 2u) / 153u;
    const uint32_t d = doy - (153u * mp + 2u) / 5u + 1u, m = mp < 10u ? mp + 3u : mp - 9u, y = yoe + era * 400u + (m <= 2u);
    *date = static_cast<uint16_t>((y - 1980u) << 9 | m << 5 | d);
    *time = static_cast<uint16_t>(tod / 3600u << 11 | tod % 3600u / 60u << 5 | tod % 60u / 2u);
}

} // namespace fat
