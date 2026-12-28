// mkfs.reiserfs core: creates a ReiserFS v3.6 (or v3.5) file system image
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "common/vec.h"
#include "common/volume_io.h"
#include "fs/reiserfs.h"

namespace reiserfs {

struct MakeParams {
    uint64_t bytes        = 0;
    uint32_t blocksize    = 4096u;
    uint32_t journal_size = 0; // 0 = auto (8192 for >= 64 MiB, smaller for compact volumes)
    uint32_t hash_code    = kHashR5;
    uint16_t version      = kVersion2; // kVersion2 (3.6) or kVersion1 (3.5)
    const char* label     = nullptr;
    uint64_t now          = 0;
    bool (*random)(void* ctx, uint8_t* out, size_t len) = nullptr;
    void* random_ctx      = nullptr;
};

struct MakeResult {
    uint32_t block_count  = 0;
    uint32_t free_blocks  = 0;
    uint32_t journal_size = 0;
    uint32_t root_block   = 0;
    uint8_t  uuid[16]{};
};

inline const char* make_volume(const usr::VolumeIo& io, const MakeParams& p, MakeResult* out = nullptr) {
    if (p.blocksize != 1024u && p.blocksize != 2048u && p.blocksize != 4096u && p.blocksize != 8192u) {
        return "block size must be 1024, 2048, 4096, or 8192";
    }
    if (p.hash_code != kHashR5 && p.hash_code != kHashTea && p.hash_code != kHashYura) {
        return "unknown hash function";
    }
    if (p.version != kVersion1 && p.version != kVersion2) {
        return "format version must be 3.5 or 3.6";
    }

    const uint64_t total_blks64 = p.bytes / p.blocksize;
    if (total_blks64 > 0xFFFFFFFFULL) return "volume exceeds 32-bit block count";
    const uint32_t block_count = static_cast<uint32_t>(total_blks64);
    const uint64_t sb_off = kSuperOffset;
    const uint32_t sb_block = static_cast<uint32_t>(sb_off / p.blocksize);
    const uint32_t bmap0_block = sb_block + 1u;
    const uint32_t j_start = bmap0_block + 1u;

    uint32_t j_size = p.journal_size;
    if (j_size == 0u) {
        if (block_count >= j_start + kJournalDefaultSize + 256u) {
            j_size = kJournalDefaultSize;
        } else if (block_count >= j_start + 512u + 64u) {
            j_size = 512u;
        } else if (block_count >= j_start + 32u + 16u) {
            j_size = 32u;
        } else {
            return "volume is too small for ReiserFS";
        }
    }
    if (j_size < 16u || j_size > 32749u) return "journal size out of range (16..32749)";
    const uint32_t j_header_blk = j_start + j_size;
    const uint32_t root_block = j_header_blk + 1u;
    if (root_block + 4u >= block_count) return "volume is too small for the requested journal size";

    const uint32_t bits_per_bmap = p.blocksize * 8u;
    const uint32_t bmap_nr = (block_count + bits_per_bmap - 1u) / bits_per_bmap;
    if (bmap_nr > 65536u) return "volume requires too many bitmap blocks";

    // Choose a root block that does not land on a secondary bitmap block.
    uint32_t actual_root = root_block;
    while (actual_root < block_count && (actual_root % bits_per_bmap) == 0u) ++actual_root;
    if (actual_root >= block_count) return "no block available for root node";

    uint8_t uuid[16]{};
    uint8_t jmagic_bytes[4]{};
    if (p.random) {
        (void)p.random(p.random_ctx, uuid, sizeof(uuid));
        (void)p.random(p.random_ctx, jmagic_bytes, sizeof(jmagic_bytes));
    } else {
        for (size_t i = 0; i < 16; ++i) uuid[i] = static_cast<uint8_t>((p.now >> ((i & 7u) * 8u)) ^ (i * 0x5Au + 0x33u));
        wr_le32(jmagic_bytes, static_cast<uint32_t>(p.now ^ 0x52454953u));
    }
    uuid[6] = static_cast<uint8_t>((uuid[6] & 0x0Fu) | 0x40u);
    uuid[8] = static_cast<uint8_t>((uuid[8] & 0x3Fu) | 0x80u);
    uint32_t j_magic = rd_le32(jmagic_bytes);
    if (j_magic == 0u) j_magic = 0x52454953u;

    usr::Vec<uint8_t> zero_blk;
    if (!zero_blk.resize(p.blocksize)) return "out of memory";
    __builtin_memset(zero_blk.data(), 0, p.blocksize);

    // Clear initial superblock area (0..64 KiB) so stale signatures (ext2/FAT/GPT/etc.) are wiped.
    for (uint32_t b = 0u; b < sb_block; ++b) {
        if (!io.write(io.ctx, static_cast<uint64_t>(b) * p.blocksize, zero_blk.data(), p.blocksize)) return "write failed";
    }

    // Build and write bitmap blocks, counting free blocks accurately.
    uint32_t free_blocks = 0u;
    usr::Vec<uint8_t> bm;
    if (!bm.resize(p.blocksize)) return "out of memory";
    for (uint32_t bi = 0u; bi < bmap_nr; ++bi) {
        __builtin_memset(bm.data(), 0, p.blocksize);
        const uint32_t base = bi * bits_per_bmap;
        const uint32_t limit = (base + bits_per_bmap > block_count) ? (block_count - base) : bits_per_bmap;
        auto mark = [&](uint32_t idx) { bm[idx >> 3] |= static_cast<uint8_t>(1u << (idx & 7u)); };

        for (uint32_t idx = 0u; idx < bits_per_bmap; ++idx) {
            if (idx >= limit) {
                mark(idx); // trailing unused bits beyond block_count are marked 1
                continue;
            }
            const uint32_t blk = base + idx;
            const bool used = (blk <= bmap0_block) ||
                              (blk >= j_start && blk <= j_header_blk) ||
                              (blk == actual_root) ||
                              (blk % bits_per_bmap == 0u);
            if (used) mark(idx);
            else ++free_blocks;
        }
        const uint32_t bm_blk = bitmap_block_nr(sb_block, p.blocksize, bi);
        if (!io.write(io.ctx, static_cast<uint64_t>(bm_blk) * p.blocksize, bm.data(), p.blocksize)) return "write bitmap failed";
    }

    // Zero journal ring and write journal header block.
    for (uint32_t i = 0u; i < j_size; ++i) {
        if (!io.write(io.ctx, static_cast<uint64_t>(j_start + i) * p.blocksize, zero_blk.data(), p.blocksize)) return "write journal failed";
    }
    uint32_t trans_max = kJournalDefaultTransMax;
    const uint32_t max_from_j = j_size / 2u;
    if (trans_max > max_from_j) trans_max = max_from_j;
    const uint32_t max_from_bs = journal_trans_half(p.blocksize) * 2u;
    if (trans_max > max_from_bs) trans_max = max_from_bs;
    if (trans_max < 4u) trans_max = 4u;
    uint32_t max_batch = (trans_max * 9u) / 10u;
    if (max_batch < 2u) max_batch = 2u;

    usr::Vec<uint8_t> jh;
    if (!jh.resize(p.blocksize)) return "out of memory";
    __builtin_memset(jh.data(), 0, p.blocksize);
    wr_le32(jh.data() + kJhLastFlushId, 0u);
    wr_le32(jh.data() + kJhFirstUnflushed, 0u);
    wr_le32(jh.data() + kJhMountId, 1u);
    wr_le32(jh.data() + kJhParams + 0x00, j_start);
    wr_le32(jh.data() + kJhParams + 0x04, 0u);
    wr_le32(jh.data() + kJhParams + 0x08, j_size);
    wr_le32(jh.data() + kJhParams + 0x0C, trans_max);
    wr_le32(jh.data() + kJhParams + 0x10, j_magic);
    wr_le32(jh.data() + kJhParams + 0x14, max_batch);
    wr_le32(jh.data() + kJhParams + 0x18, 30u);
    wr_le32(jh.data() + kJhParams + 0x1C, 0u);
    if (!io.write(io.ctx, static_cast<uint64_t>(j_header_blk) * p.blocksize, jh.data(), p.blocksize)) return "write journal header failed";

    // Build root leaf block containing root directory STAT_DATA + "."/".." DIRENTRY.
    const bool is_v1 = (p.version == kVersion1);
    const uint16_t kfmt = is_v1 ? kKeyFmt35 : kKeyFmt36;
    const size_t dot_slot = is_v1 ? 1u : 8u;
    const size_t dotdot_slot = is_v1 ? 2u : 8u;
    const size_t dir_len = 2u * kDeHeadSize + dot_slot + dotdot_slot; // 48 (v3.6) or 35 (v3.5)
    const size_t sd_len = is_v1 ? kStatDataV1Size : kStatDataV2Size;

    usr::Vec<uint8_t> root;
    if (!root.resize(p.blocksize)) return "out of memory";
    __builtin_memset(root.data(), 0, p.blocksize);

    const uint16_t sd_loc = static_cast<uint16_t>(p.blocksize - sd_len);
    const uint16_t dir_loc = static_cast<uint16_t>(sd_loc - dir_len);
    const size_t used = kBlockHeadSize + 2u * kItemHeadSize + sd_len + dir_len;
    wr_le16(root.data() + kBhLevel, kLeafLevel);
    wr_le16(root.data() + kBhNrItem, 2u);
    wr_le16(root.data() + kBhFreeSpace, static_cast<uint16_t>(p.blocksize - used));

    // Item 0: STAT_DATA for root (1, 2)
    uint8_t* ih0 = root.data() + kBlockHeadSize;
    encode_key(ih0 + kIhKey, Key{kRootParentDirId, kRootObjectId, 0ULL, kTypeStatData}, kfmt);
    wr_le16(ih0 + kIhCountOrFree, kMaxUsInt);
    wr_le16(ih0 + kIhItemLen, static_cast<uint16_t>(sd_len));
    wr_le16(ih0 + kIhItemLocation, sd_loc);
    wr_le16(ih0 + kIhVersion, kfmt);

    const uint32_t now32 = static_cast<uint32_t>(p.now);
    uint8_t* sd = root.data() + sd_loc;
    if (is_v1) {
        wr_le16(sd + kSd1Mode, 0040755u);
        wr_le16(sd + kSd1Nlink, 3u);
        wr_le16(sd + kSd1Uid, 0u);
        wr_le16(sd + kSd1Gid, 0u);
        wr_le32(sd + kSd1Size, static_cast<uint32_t>(dir_len));
        wr_le32(sd + kSd1Atime, now32);
        wr_le32(sd + kSd1Mtime, now32);
        wr_le32(sd + kSd1Ctime, now32);
        wr_le32(sd + kSd1Blocks, 1u);
        wr_le32(sd + kSd1FirstDirect, 0xFFFFFFFFu);
    } else {
        wr_le16(sd + kSd2Mode, 0040755u);
        wr_le16(sd + kSd2Attrs, 0u);
        wr_le32(sd + kSd2Nlink, 3u);
        wr_le64(sd + kSd2Size, dir_len);
        wr_le32(sd + kSd2Uid, 0u);
        wr_le32(sd + kSd2Gid, 0u);
        wr_le32(sd + kSd2Atime, now32);
        wr_le32(sd + kSd2Mtime, now32);
        wr_le32(sd + kSd2Ctime, now32);
        wr_le32(sd + kSd2Blocks, 1u);
        wr_le32(sd + kSd2Rdev, 0u);
    }

    // Item 1: DIRENTRY for root (1, 2) with "." and ".."
    uint8_t* ih1 = root.data() + kBlockHeadSize + kItemHeadSize;
    encode_key(ih1 + kIhKey, Key{kRootParentDirId, kRootObjectId, kDotOffset, kTypeDirentry}, kfmt);
    wr_le16(ih1 + kIhCountOrFree, 2u);
    wr_le16(ih1 + kIhItemLen, static_cast<uint16_t>(dir_len));
    wr_le16(ih1 + kIhItemLocation, dir_loc);
    wr_le16(ih1 + kIhVersion, kfmt);

    uint8_t* d = root.data() + dir_loc;
    const uint16_t dot_loc = static_cast<uint16_t>(dir_len - dot_slot);
    const uint16_t dotdot_loc = static_cast<uint16_t>(dot_loc - dotdot_slot);
    wr_le32(d + 0x00 + kDehOffset, kDotOffset);
    wr_le32(d + 0x00 + kDehDirId, kRootParentDirId);
    wr_le32(d + 0x00 + kDehObjectId, kRootObjectId);
    wr_le16(d + 0x00 + kDehLocation, dot_loc);
    wr_le16(d + 0x00 + kDehState, kDehVisibleBit);
    d[dot_loc] = '.';

    wr_le32(d + kDeHeadSize + kDehOffset, kDotDotOffset);
    wr_le32(d + kDeHeadSize + kDehDirId, kRootParentDirId);
    wr_le32(d + kDeHeadSize + kDehObjectId, kRootObjectId);
    wr_le16(d + kDeHeadSize + kDehLocation, dotdot_loc);
    wr_le16(d + kDeHeadSize + kDehState, kDehVisibleBit);
    d[dotdot_loc] = '.';
    d[dotdot_loc + 1u] = '.';

    if (!io.write(io.ctx, static_cast<uint64_t>(actual_root) * p.blocksize, root.data(), p.blocksize)) return "write root block failed";

    // Build and write superblock (with initial objectid map [1, 3]).
    usr::Vec<uint8_t> sb;
    if (!sb.resize(p.blocksize)) return "out of memory";
    __builtin_memset(sb.data(), 0, p.blocksize);

    const size_t sb_hdr = is_v1 ? kSbV1Size : kSbV2Size;
    const uint16_t oid_max = static_cast<uint16_t>(((p.blocksize - sb_hdr) / 4u) & ~1u);
    wr_le32(sb.data() + kSbBlockCount, block_count);
    wr_le32(sb.data() + kSbFreeBlocks, free_blocks);
    wr_le32(sb.data() + kSbRootBlock, actual_root);
    __builtin_memcpy(sb.data() + kSbJournal1stBlk, jh.data() + kJhParams, 32u);
    wr_le16(sb.data() + kSbBlockSize, static_cast<uint16_t>(p.blocksize));
    wr_le16(sb.data() + kSbOidMaxSize, oid_max);
    wr_le16(sb.data() + kSbOidCurSize, 2u);
    wr_le16(sb.data() + kSbUmountState, kUmountValid);
    if (is_v1) __builtin_memcpy(sb.data() + kSbMagic, kMagicV1, 8u);
    else __builtin_memcpy(sb.data() + kSbMagic, kMagicV2, 9u);
    wr_le16(sb.data() + kSbFsState, 0u);
    wr_le32(sb.data() + kSbHashCode, p.hash_code);
    wr_le16(sb.data() + kSbTreeHeight, 2u);
    wr_le16(sb.data() + kSbBmapNr, static_cast<uint16_t>(bmap_nr & 0xFFFFu));
    wr_le16(sb.data() + kSbVersion, p.version);
    wr_le16(sb.data() + kSbReservedJournal, 0u);

    if (!is_v1) {
        wr_le32(sb.data() + kSbInodeGen, 0u);
        wr_le32(sb.data() + kSbFlags, 1u);
        __builtin_memcpy(sb.data() + kSbUuid, uuid, 16u);
        if (p.label) {
            size_t llen = 0;
            while (llen < 16u && p.label[llen]) ++llen;
            __builtin_memcpy(sb.data() + kSbLabel, p.label, llen);
        }
        wr_le16(sb.data() + kSbMaxMntCount, 30u);
        wr_le32(sb.data() + kSbLastCheck, now32);
    }

    // ObjectID map: [1, 3) allocated (1 = root parent, 2 = root dir).
    wr_le32(sb.data() + sb_hdr + 0u, kRootParentDirId);
    wr_le32(sb.data() + sb_hdr + 4u, kRootObjectId + 1u);

    if (!io.write(io.ctx, sb_off, sb.data(), p.blocksize)) return "write superblock failed";

    if (out) {
        out->block_count = block_count;
        out->free_blocks = free_blocks;
        out->journal_size = j_size;
        out->root_block = actual_root;
        __builtin_memcpy(out->uuid, uuid, 16u);
    }
    return nullptr;
}

} // namespace reiserfs
