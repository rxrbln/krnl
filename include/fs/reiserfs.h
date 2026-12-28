// On-disk format of ReiserFS v3.5 and v3.6, for reiserfs-srv, mkfs.reiserfs and fsck.reiserfs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"

namespace reiserfs {

using abi::rd_le16;
using abi::rd_le32;
using abi::rd_le64;
using abi::wr_le16;
using abi::wr_le32;
using abi::wr_le64;

// Superblock byte offsets (standard 64 KiB, legacy v3.5 8 KiB)
constexpr uint64_t kSuperOffset     = 65536ULL;
constexpr uint64_t kSuperOffsetOld  = 8192ULL;

// Superblock magic strings (offset 0x34, up to 10 bytes)
constexpr char kMagicV1[]           = "ReIsErFs";
constexpr char kMagicV2[]           = "ReIsEr2Fs";
constexpr char kMagicV3[]           = "ReIsEr3Fs";
constexpr char kJournalDescMagic[]  = "ReIsErLB";

// Superblock field offsets (all little-endian)
constexpr size_t kSbBlockCount      = 0x00; // u32
constexpr size_t kSbFreeBlocks      = 0x04; // u32
constexpr size_t kSbRootBlock       = 0x08; // u32
constexpr size_t kSbJournal1stBlk   = 0x0C; // u32
constexpr size_t kSbJournalDev      = 0x10; // u32
constexpr size_t kSbJournalSize     = 0x14; // u32
constexpr size_t kSbJournalTransMax = 0x18; // u32
constexpr size_t kSbJournalMagic    = 0x1C; // u32
constexpr size_t kSbJournalMaxBatch = 0x20; // u32
constexpr size_t kSbJournalCommitAge = 0x24; // u32
constexpr size_t kSbJournalTransAge = 0x28; // u32
constexpr size_t kSbBlockSize       = 0x2C; // u16
constexpr size_t kSbOidMaxSize      = 0x2E; // u16
constexpr size_t kSbOidCurSize      = 0x30; // u16
constexpr size_t kSbUmountState     = 0x32; // u16 (1 = valid, 2 = error)
constexpr size_t kSbMagic           = 0x34; // char[10]
constexpr size_t kSbFsState         = 0x3E; // u16 (0 = clean)
constexpr size_t kSbHashCode        = 0x40; // u32
constexpr size_t kSbTreeHeight      = 0x44; // u16 (2 = leaf root)
constexpr size_t kSbBmapNr          = 0x46; // u16
constexpr size_t kSbVersion         = 0x48; // u16 (0 = 3.5, 2 = 3.6)
constexpr size_t kSbReservedJournal = 0x4A; // u16
constexpr size_t kSbV1Size          = 0x4C; // 76 bytes (objectid map starts here on v3.5)

// v3.6 extended superblock fields
constexpr size_t kSbInodeGen        = 0x4C; // u32
constexpr size_t kSbFlags           = 0x50; // u32
constexpr size_t kSbUuid            = 0x54; // u8[16]
constexpr size_t kSbLabel           = 0x64; // char[16]
constexpr size_t kSbMntCount        = 0x74; // u16
constexpr size_t kSbMaxMntCount     = 0x76; // u16
constexpr size_t kSbLastCheck       = 0x78; // u32
constexpr size_t kSbCheckInterval   = 0x7C; // u32
constexpr size_t kSbV2Size          = 0xCC; // 204 bytes (objectid map starts here on v3.6)

constexpr uint16_t kUmountValid     = 1u;
constexpr uint16_t kUmountError     = 2u;
constexpr uint16_t kVersion1        = 0u; // ReiserFS 3.5
constexpr uint16_t kVersion2        = 2u; // ReiserFS 3.6

constexpr uint32_t kHashUnset       = 0u;
constexpr uint32_t kHashTea         = 1u;
constexpr uint32_t kHashYura        = 2u;
constexpr uint32_t kHashR5          = 3u;

// Well-known object IDs & Linux ReiserFS safe-link / xattr constants
constexpr uint32_t kRootParentDirId = 1u;
constexpr uint32_t kRootObjectId    = 2u;
constexpr uint32_t kSafeLinkDirId   = 0xFFFFFFFFu;
constexpr uint32_t kXattrMagic      = 0x52465841u; // "AFXR" (REISERFS_XATTR_MAGIC)
constexpr size_t   kXattrHeaderSize = 8u;          // u32 h_magic + u32 h_hash
constexpr char     kPrivDirName[]   = ".reiserfs_priv";

// Tree structure constants
constexpr uint16_t kLeafLevel       = 1u;
constexpr uint16_t kMaxTreeHeight   = 8u;
constexpr size_t   kBlockHeadSize   = 24u;
constexpr size_t   kKeySize         = 16u;
constexpr size_t   kDiskChildSize   = 8u;
constexpr size_t   kItemHeadSize    = 24u;
constexpr size_t   kDeHeadSize      = 16u;
constexpr size_t   kStatDataV1Size  = 32u;
constexpr size_t   kStatDataV2Size  = 44u;

// Block header offsets
constexpr size_t kBhLevel           = 0x00; // u16
constexpr size_t kBhNrItem          = 0x02; // u16
constexpr size_t kBhFreeSpace       = 0x04; // u16
constexpr size_t kBhReserved        = 0x06; // u16
constexpr size_t kBhRightDelimKey   = 0x08; // 16 bytes

// Item head offsets
constexpr size_t kIhKey             = 0x00; // 16 bytes
constexpr size_t kIhCountOrFree     = 0x10; // u16 (entry_count for direntry, 0xFFFF for v2 indirect/direct/sd)
constexpr size_t kIhItemLen         = 0x12; // u16
constexpr size_t kIhItemLocation    = 0x14; // u16
constexpr size_t kIhVersion         = 0x16; // u16 (0 = v1/3.5, 1 = v2/3.6)

constexpr uint16_t kKeyFmt35        = 0u;
constexpr uint16_t kKeyFmt36        = 1u;
constexpr uint16_t kMaxUsInt        = 0xFFFFu;

// Canonical item types (matches v2 4-bit type encoding and sort order)
constexpr uint32_t kTypeStatData    = 0u;
constexpr uint32_t kTypeIndirect    = 1u;
constexpr uint32_t kTypeDirect      = 2u;
constexpr uint32_t kTypeDirentry    = 3u;

// v1 key uniqueness values
constexpr uint32_t kV1UniqStatData  = 0u;
constexpr uint32_t kV1UniqDirentry  = 500u;
constexpr uint32_t kV1UniqIndirect  = 0xFFFFFFFEu;
constexpr uint32_t kV1UniqDirect    = 0xFFFFFFFFu;

// Stat data v1 offsets (32 bytes)
constexpr size_t kSd1Mode           = 0x00; // u16
constexpr size_t kSd1Nlink          = 0x02; // u16
constexpr size_t kSd1Uid            = 0x04; // u16
constexpr size_t kSd1Gid            = 0x06; // u16
constexpr size_t kSd1Size           = 0x08; // u32
constexpr size_t kSd1Atime          = 0x0C; // u32
constexpr size_t kSd1Mtime          = 0x10; // u32
constexpr size_t kSd1Ctime          = 0x14; // u32
constexpr size_t kSd1Blocks         = 0x18; // u32 (512B sectors)
constexpr size_t kSd1FirstDirect    = 0x1C; // u32

// Stat data v2 offsets (44 bytes)
constexpr size_t kSd2Mode           = 0x00; // u16
constexpr size_t kSd2Attrs          = 0x02; // u16
constexpr size_t kSd2Nlink          = 0x04; // u32
constexpr size_t kSd2Size           = 0x08; // u64
constexpr size_t kSd2Uid            = 0x10; // u32
constexpr size_t kSd2Gid            = 0x14; // u32
constexpr size_t kSd2Atime          = 0x18; // u32
constexpr size_t kSd2Mtime          = 0x1C; // u32
constexpr size_t kSd2Ctime          = 0x20; // u32
constexpr size_t kSd2Blocks         = 0x24; // u32 (512B sectors)
constexpr size_t kSd2Rdev           = 0x28; // u32

// Directory entry head offsets (16 bytes)
constexpr size_t kDehOffset         = 0x00; // u32
constexpr size_t kDehDirId          = 0x04; // u32
constexpr size_t kDehObjectId       = 0x08; // u32
constexpr size_t kDehLocation       = 0x0C; // u16
constexpr size_t kDehState          = 0x0E; // u16

constexpr uint16_t kDehVisibleBit   = 1u << 2; // bit 2 = DEH_Visible
constexpr uint32_t kDotOffset       = 1u;
constexpr uint32_t kDotDotOffset    = 2u;
constexpr uint32_t kHashMask        = 0x7FFFFF80u;
constexpr uint32_t kGenMask         = 0x0000007Fu;
constexpr uint32_t kMinHashValue    = 0x00000080u;

// Journal header & descriptor/commit block offsets
constexpr size_t kJhLastFlushId     = 0x00; // u32
constexpr size_t kJhFirstUnflushed  = 0x04; // u32
constexpr size_t kJhMountId         = 0x08; // u32
constexpr size_t kJhParams          = 0x0C; // 32 bytes
constexpr size_t kJdTransId         = 0x00; // u32
constexpr size_t kJdLen             = 0x04; // u32
constexpr size_t kJdMountId         = 0x08; // u32
constexpr size_t kJdRealBlock       = 0x0C; // u32[]
constexpr size_t kJcTransId         = 0x00; // u32
constexpr size_t kJcLen             = 0x04; // u32
constexpr size_t kJcRealBlock       = 0x08; // u32[]

constexpr uint32_t kJournalDefaultSize     = 8192u;
constexpr uint32_t kJournalDefaultTransMax = 1024u;
constexpr uint32_t kJournalDefaultMaxBatch = 900u;

inline uint32_t journal_trans_half(uint32_t blocksize) {
    return blocksize > 24u ? (blocksize - 24u) / 4u : 0u;
}

inline uint32_t bitmap_block_nr(uint32_t sb_block, uint32_t blocksize, uint32_t bmap_idx) {
    return bmap_idx == 0u ? (sb_block + 1u) : (bmap_idx * blocksize * 8u);
}

inline size_t round_up8(size_t n) {
    return (n + 7u) & ~size_t{7u};
}

// Decoded canonical key (format-independent in memory)
struct Key {
    uint32_t dir_id   = 0;
    uint32_t objectid = 0;
    uint64_t offset   = 0;
    uint32_t type     = 0;
};

inline int cmp_key(const Key& a, const Key& b) {
    if (a.dir_id != b.dir_id) return a.dir_id < b.dir_id ? -1 : 1;
    if (a.objectid != b.objectid) return a.objectid < b.objectid ? -1 : 1;
    if (a.offset != b.offset) return a.offset < b.offset ? -1 : 1;
    if (a.type != b.type) return a.type < b.type ? -1 : 1;
    return 0;
}

inline bool is_v1_key_raw(const uint8_t* raw) {
    const uint32_t uniq = rd_le32(raw + 12);
    return uniq == kV1UniqStatData || uniq == kV1UniqDirentry ||
           uniq == kV1UniqIndirect || uniq == kV1UniqDirect;
}

inline uint32_t v1_uniq_to_type(uint32_t uniq) {
    if (uniq == kV1UniqStatData) return kTypeStatData;
    if (uniq == kV1UniqIndirect) return kTypeIndirect;
    if (uniq == kV1UniqDirect)   return kTypeDirect;
    if (uniq == kV1UniqDirentry) return kTypeDirentry;
    return 15u;
}

inline uint32_t type_to_v1_uniq(uint32_t type) {
    if (type == kTypeStatData) return kV1UniqStatData;
    if (type == kTypeIndirect) return kV1UniqIndirect;
    if (type == kTypeDirect)   return kV1UniqDirect;
    if (type == kTypeDirentry) return kV1UniqDirentry;
    return 0u;
}

inline Key decode_key(const uint8_t* raw, uint16_t fmt) {
    Key k{};
    k.dir_id = rd_le32(raw + 0);
    k.objectid = rd_le32(raw + 4);
    if (fmt == kKeyFmt35) {
        k.offset = rd_le32(raw + 8);
        k.type = v1_uniq_to_type(rd_le32(raw + 12));
    } else {
        const uint64_t v = rd_le64(raw + 8);
        k.offset = v & ((uint64_t{1} << 60) - 1u);
        k.type = static_cast<uint32_t>(v >> 60);
    }
    return k;
}

inline Key decode_internal_key(const uint8_t* raw) {
    return decode_key(raw, is_v1_key_raw(raw) ? kKeyFmt35 : kKeyFmt36);
}

inline void encode_key(uint8_t* raw, const Key& k, uint16_t fmt) {
    wr_le32(raw + 0, k.dir_id);
    wr_le32(raw + 4, k.objectid);
    if (fmt == kKeyFmt35) {
        wr_le32(raw + 8, static_cast<uint32_t>(k.offset));
        wr_le32(raw + 12, type_to_v1_uniq(k.type));
    } else {
        const uint64_t v = (k.offset & ((uint64_t{1} << 60) - 1u)) | (static_cast<uint64_t>(k.type & 0xFu) << 60);
        wr_le64(raw + 8, v);
    }
}

// --- ReiserFS Directory Name Hash Functions ---

// R5 hash (default in ReiserFS 3.6)
inline uint32_t r5_hash(const char* name, size_t len) {
    uint32_t a = 0;
    for (size_t i = 0; i < len; ++i) {
        const int32_t c = static_cast<int8_t>(name[i]);
        a += static_cast<uint32_t>(c) << 4;
        a += static_cast<uint32_t>(c >> 4);
        a *= 11u;
    }
    return a;
}

// TEA hash (Davies-Meyer 16-round TEA over 16-byte chunks)
inline uint32_t tea_hash(const char* name, size_t len) {
    constexpr uint32_t kDelta = 0x9E3779B9u;
    uint32_t h0 = 0x67452301u;
    uint32_t h1 = 0xEFCDAB89u;
    const auto* msg = reinterpret_cast<const uint8_t*>(name);
    const uint32_t pad_byte = static_cast<uint32_t>(len & 0xFFu);
    const uint32_t pad = pad_byte | (pad_byte << 8) | (pad_byte << 16) | (pad_byte << 24);

    size_t pos = 0;
    while (len - pos >= 16u) {
        const uint32_t a = static_cast<uint32_t>(static_cast<int8_t>(msg[pos + 0])) |
                           (static_cast<uint32_t>(static_cast<int8_t>(msg[pos + 1])) << 8) |
                           (static_cast<uint32_t>(static_cast<int8_t>(msg[pos + 2])) << 16) |
                           (static_cast<uint32_t>(static_cast<int8_t>(msg[pos + 3])) << 24);
        const uint32_t b = static_cast<uint32_t>(static_cast<int8_t>(msg[pos + 4])) |
                           (static_cast<uint32_t>(static_cast<int8_t>(msg[pos + 5])) << 8) |
                           (static_cast<uint32_t>(static_cast<int8_t>(msg[pos + 6])) << 16) |
                           (static_cast<uint32_t>(static_cast<int8_t>(msg[pos + 7])) << 24);
        const uint32_t c = static_cast<uint32_t>(static_cast<int8_t>(msg[pos + 8])) |
                           (static_cast<uint32_t>(static_cast<int8_t>(msg[pos + 9])) << 8) |
                           (static_cast<uint32_t>(static_cast<int8_t>(msg[pos + 10])) << 16) |
                           (static_cast<uint32_t>(static_cast<int8_t>(msg[pos + 11])) << 24);
        const uint32_t d = static_cast<uint32_t>(static_cast<int8_t>(msg[pos + 12])) |
                           (static_cast<uint32_t>(static_cast<int8_t>(msg[pos + 13])) << 8) |
                           (static_cast<uint32_t>(static_cast<int8_t>(msg[pos + 14])) << 16) |
                           (static_cast<uint32_t>(static_cast<int8_t>(msg[pos + 15])) << 24);
        uint32_t sum = 0, x = h0, y = h1;
        for (int r = 0; r < 16; ++r) {
            sum += kDelta;
            x += ((y << 4) + a) ^ (y + sum) ^ ((y >> 5) + b);
            y += ((x << 4) + c) ^ (x + sum) ^ ((x >> 5) + d);
        }
        h0 += x;
        h1 += y;
        pos += 16u;
    }

    uint32_t w[4] = {pad, pad, pad, pad};
    size_t rem = len - pos;
    for (size_t i = 0; i < 4u && rem > 0u; ++i) {
        uint32_t v = pad;
        for (size_t j = 0; j < 4u && rem > 0u; ++j, --rem, ++pos) {
            v = (v << 8) | static_cast<uint32_t>(static_cast<uint8_t>(msg[pos]));
        }
        w[i] = v;
    }
    uint32_t sum = 0, x = h0, y = h1;
    for (int r = 0; r < 16; ++r) {
        sum += kDelta;
        x += ((y << 4) + w[0]) ^ (y + sum) ^ ((y >> 5) + w[1]);
        y += ((x << 4) + w[2]) ^ (x + sum) ^ ((x >> 5) + w[3]);
    }
    h0 += x;
    h1 += y;
    return (h0 ^ h1);
}

// Yura (Rupasov) hash
inline uint32_t yura_hash(const char* name, size_t len) {
    uint32_t a = 0;
    uint32_t pow = 1;
    for (size_t i = 0; i < len; ++i) {
        const uint32_t c = static_cast<uint8_t>(name[i]);
        const uint32_t c4 = c << 4;
        for (size_t j = i + 1u; j < len; ++j) {
            const uint32_t d = static_cast<uint8_t>(name[j]);
            a += (c4 + d) * pow;
            pow = (pow << 7) - pow;
        }
        a += c * pow;
        pow = (pow << 7) - pow;
    }
    return a << 7;
}

inline uint32_t dir_name_hash(uint32_t hash_code, const char* name, size_t len) {
    if (len == 1u && name[0] == '.') return kDotOffset;
    if (len == 2u && name[0] == '.' && name[1] == '.') return kDotDotOffset;
    uint32_t raw = 0;
    if (hash_code == kHashTea) raw = tea_hash(name, len);
    else if (hash_code == kHashYura) raw = yura_hash(name, len);
    else raw = r5_hash(name, len);
    const uint32_t h = raw & kHashMask;
    return h == 0u ? kMinHashValue : h;
}

inline bool magic_is_v1(const uint8_t* sb) {
    return __builtin_memcmp(sb + kSbMagic, kMagicV1, 9) == 0;
}

inline bool magic_is_v2(const uint8_t* sb) {
    return __builtin_memcmp(sb + kSbMagic, kMagicV2, 10) == 0 ||
           __builtin_memcmp(sb + kSbMagic, kMagicV3, 10) == 0;
}

inline bool magic_valid(const uint8_t* sb) {
    return magic_is_v1(sb) || magic_is_v2(sb);
}

} // namespace reiserfs
