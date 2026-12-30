// Freestanding ReiserFS v3.5/v3.6 core engine (S+ tree, journal, bitmaps, tail packing, R/W)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "fs/reiserfs.h"
#include "common/crc32c.h"
#include "common/lru_cache.h"
#include "common/sort.h"
#include "common/vec.h"

namespace reiserfs {

struct BlockIo {
    void* ctx = nullptr;
    bool (*read_phys)(void* ctx, uint64_t phys_off, uint8_t* out, size_t len) = nullptr;
    bool (*write_phys)(void* ctx, uint64_t phys_off, const uint8_t* in, size_t len) = nullptr;
    bool (*sync)(void* ctx) = nullptr;
    uint64_t (*now_sec)(void* ctx) = nullptr;
    void (*log)(void* ctx, const char* msg) = nullptr;
};

struct Inode {
    uint32_t dir_id   = 0;
    uint32_t objectid = 0;
    uint16_t mode     = 0;
    uint16_t attrs    = 0;
    uint32_t nlink    = 0;
    uint64_t size     = 0;
    uint32_t uid      = 0;
    uint32_t gid      = 0;
    uint32_t atime    = 0;
    uint32_t mtime    = 0;
    uint32_t ctime    = 0;
    uint32_t blocks   = 0; // 512-byte sectors
    uint32_t rdev     = 0;
    uint32_t first_direct_byte = 0xFFFFFFFFu;
    uint16_t sd_ver   = kKeyFmt36;
    bool     is_dir   = false;
    bool     is_symlink = false;
    bool     is_fifo  = false;
};

struct DirEntry {
    uint32_t deh_offset = 0;
    uint32_t dir_id     = 0;
    uint32_t objectid   = 0;
    uint16_t state      = kDehVisibleBit;
    uint32_t name_off   = 0;
    uint16_t name_len   = 0;
};

struct ReiserFs {
    BlockIo io{};

    bool     mounted = false;
    bool     read_only = true;
    bool     dirty = false;
    bool     sb_dirty = false;
    bool     aborted = false;

    uint64_t sb_offset = kSuperOffset;
    uint32_t sb_block = 16u;
    uint32_t blocksize = 4096u;
    uint32_t block_count = 0;
    uint32_t free_blocks = 0;
    uint32_t root_block = 0;
    uint16_t tree_height = 2u;
    uint16_t version = kVersion2;
    uint16_t key_fmt = kKeyFmt36;
    uint32_t hash_code = kHashR5;
    uint32_t bmap_nr = 0;
    uint16_t oid_maxsize = 0;
    uint16_t oid_cursize = 0;
    uint16_t umount_state = kUmountValid;
    uint16_t fs_state = 0;
    uint32_t inode_gen = 0;
    uint32_t sb_flags = 0;
    uint8_t  uuid[16]{};
    char     label[17]{};

    // Internal journal parameters and runtime state
    uint32_t j_start = 0;
    uint32_t j_dev = 0;
    uint32_t j_size = 0;
    uint32_t j_trans_max = 0;
    uint32_t j_magic = 0;
    uint32_t j_max_batch = 0;
    uint32_t j_last_flush_id = 0;
    uint32_t j_next_off = 0;
    uint32_t j_mount_id = 1u;
    uint32_t j_trans_id = 1u;

    Inode root_inode{};

    // Block LRU cache
    size_t cache_bytes = 2u << 20;
    usr::LruCacheCore blocks{};
    usr::Vec<uint8_t> blocks_buf{};
    usr::Vec<uint8_t> level_buf{};
    usr::Vec<uint8_t> nested_level_buf{};
    uint32_t scan_depth = 0;
    usr::Vec<uint8_t> sb_raw{};
    uint32_t alloc_hint_bmap = 0;

    static constexpr uint32_t kMinCacheSlots = 64u;

    bool read_phys(uint64_t off, uint8_t* out, size_t len) const {
        return io.read_phys && io.read_phys(io.ctx, off, out, len);
    }
    bool write_phys(uint64_t off, const uint8_t* in, size_t len) const {
        return io.write_phys && io.write_phys(io.ctx, off, in, len);
    }
    uint32_t now_sec() const {
        return io.now_sec ? static_cast<uint32_t>(io.now_sec(io.ctx)) : 0u;
    }
    void log_msg(const char* s) const {
        if (io.log && s) io.log(io.ctx, s);
    }

    size_t sb_header_size() const { return version == kVersion1 ? kSbV1Size : kSbV2Size; }
    uint32_t bits_per_bmap() const { return blocksize * 8u; }
    uint32_t max_internal_keys() const {
        return blocksize > (kBlockHeadSize + kDiskChildSize)
            ? (blocksize - kBlockHeadSize - kDiskChildSize) / (kKeySize + kDiskChildSize)
            : 0u;
    }
    uint32_t max_leaf_item_bytes() const {
        return blocksize > (kBlockHeadSize + kItemHeadSize)
            ? (blocksize - kBlockHeadSize - kItemHeadSize)
            : 0u;
    }
    size_t max_dir_item_bytes() const {
        return max_leaf_item_bytes();
    }
    size_t max_direct_bytes() const {
        return blocksize / 2u;
    }
    size_t max_indirect_ptrs() const {
        const size_t lim = max_leaf_item_bytes();
        return (lim > 64u ? lim - 64u : lim) / 4u;
    }
    size_t name_slot_len(size_t nlen) const {
        return version == kVersion1 ? nlen : round_up8(nlen);
    }
    bool has_internal_journal() const {
        return j_dev == 0u && j_size >= 4u && j_start > 0u &&
               static_cast<uint64_t>(j_start) + j_size < block_count;
    }

    // --- Block Cache ---

    bool init_cache() {
        uint32_t slots = usr::cache_floor_pow2(static_cast<uint32_t>(cache_bytes / blocksize));
        if (slots < kMinCacheSlots) slots = kMinCacheSlots;
        while (!blocks_buf.resize(usr::LruCacheCore::required_bytes(slots, blocksize))) {
            if (slots <= kMinCacheSlots) return false;
            slots /= 2u;
        }
        return blocks.init_buffer(blocks_buf.data(), blocks_buf.size(), slots, blocksize);
    }

    uint8_t* fetch_block(uint32_t blk, bool zero_init, uint32_t* slot_out = nullptr) {
        if (blk >= block_count) return nullptr;
        bool there = false;
        const uint32_t slot = blocks.insert_or_acquire(blk, [this](uint64_t at, uint8_t* data) {
            if (read_only) return false;
            return write_phys(at * blocksize, data, blocksize);
        }, &there);
        if (slot == usr::kCacheNil) return nullptr;
        uint8_t* ptr = blocks.slot_data(slot);
        if (!there) {
            if (zero_init) {
                __builtin_memset(ptr, 0, blocksize);
            } else if (!read_phys(static_cast<uint64_t>(blk) * blocksize, ptr, blocksize)) {
                (void)blocks.invalidate(blk);
                return nullptr;
            }
        }
        if (slot_out) *slot_out = slot;
        return ptr;
    }

    bool read_block(uint32_t blk, uint8_t* dst) {
        const uint8_t* p = fetch_block(blk, false);
        if (!p) return false;
        __builtin_memcpy(dst, p, blocksize);
        return true;
    }

    bool write_block(uint32_t blk, const uint8_t* src) {
        if (read_only || blk >= block_count) return false;
        uint32_t slot = 0;
        uint8_t* p = fetch_block(blk, true, &slot);
        if (!p) return false;
        __builtin_memcpy(p, src, blocksize);
        blocks.mark_dirty(slot);
        dirty = true;
        return true;
    }

    bool maybe_flush_pressure() {
        if (read_only || !dirty) return true;
        const uint32_t half = blocks.slot_count() / 2u;
        uint32_t max_tx = j_trans_max ? j_trans_max : kJournalDefaultTransMax;
        const uint32_t th = journal_trans_half(blocksize) * 2u;
        if (th > 0u && th < max_tx) max_tx = th;
        if (has_internal_journal() && j_size > 2u && j_size - 2u < max_tx) max_tx = j_size - 2u;
        const uint32_t limit = half < max_tx / 2u ? half : (max_tx / 2u > 8u ? max_tx / 2u : 8u);
        if (blocks.stats().dirty_slots >= limit) return commit_transaction();
        return true;
    }

    // --- Superblock & ObjectID Map ---

    void parse_sb_fields() {
        block_count = rd_le32(sb_raw.data() + kSbBlockCount);
        free_blocks = rd_le32(sb_raw.data() + kSbFreeBlocks);
        root_block = rd_le32(sb_raw.data() + kSbRootBlock);
        j_start = rd_le32(sb_raw.data() + kSbJournal1stBlk);
        j_dev = rd_le32(sb_raw.data() + kSbJournalDev);
        j_size = rd_le32(sb_raw.data() + kSbJournalSize);
        j_trans_max = rd_le32(sb_raw.data() + kSbJournalTransMax);
        j_magic = rd_le32(sb_raw.data() + kSbJournalMagic);
        j_max_batch = rd_le32(sb_raw.data() + kSbJournalMaxBatch);
        blocksize = rd_le16(sb_raw.data() + kSbBlockSize);
        version = rd_le16(sb_raw.data() + kSbVersion);
        if (magic_is_v1(sb_raw.data())) version = kVersion1;
        else if (version != kVersion2) version = kVersion2;
        key_fmt = version == kVersion1 ? kKeyFmt35 : kKeyFmt36;
        oid_maxsize = rd_le16(sb_raw.data() + kSbOidMaxSize);
        oid_cursize = rd_le16(sb_raw.data() + kSbOidCurSize);
        const size_t max_oids = (sb_raw.size() > sb_header_size())
            ? ((sb_raw.size() - sb_header_size()) / 4u) : 0u;
        if (oid_maxsize > max_oids) oid_maxsize = static_cast<uint16_t>(max_oids & ~size_t(1u));
        if (oid_cursize > oid_maxsize) oid_cursize = static_cast<uint16_t>(oid_maxsize & ~size_t(1u));
        umount_state = rd_le16(sb_raw.data() + kSbUmountState);
        fs_state = rd_le16(sb_raw.data() + kSbFsState);
        hash_code = rd_le32(sb_raw.data() + kSbHashCode);
        if (hash_code == kHashUnset) hash_code = kHashR5;
        tree_height = rd_le16(sb_raw.data() + kSbTreeHeight);
        bmap_nr = rd_le16(sb_raw.data() + kSbBmapNr);
        if (blocksize >= 512u && bmap_nr == 0u && block_count > 0u) {
            bmap_nr = (block_count + blocksize * 8u - 1u) / (blocksize * 8u);
        }
        if (version == kVersion2) {
            inode_gen = rd_le32(sb_raw.data() + kSbInodeGen);
            sb_flags = rd_le32(sb_raw.data() + kSbFlags);
            __builtin_memcpy(uuid, sb_raw.data() + kSbUuid, 16);
            __builtin_memcpy(label, sb_raw.data() + kSbLabel, 16);
            label[16] = '\0';
        } else {
            __builtin_memset(uuid, 0, sizeof(uuid));
            __builtin_memset(label, 0, sizeof(label));
        }
    }

    void sync_sb_fields() {
        wr_le32(sb_raw.data() + kSbBlockCount, block_count);
        wr_le32(sb_raw.data() + kSbFreeBlocks, free_blocks);
        wr_le32(sb_raw.data() + kSbRootBlock, root_block);
        wr_le16(sb_raw.data() + kSbOidMaxSize, oid_maxsize);
        wr_le16(sb_raw.data() + kSbOidCurSize, oid_cursize);
        wr_le16(sb_raw.data() + kSbUmountState, umount_state);
        wr_le16(sb_raw.data() + kSbFsState, fs_state);
        wr_le32(sb_raw.data() + kSbHashCode, hash_code);
        wr_le16(sb_raw.data() + kSbTreeHeight, tree_height);
        wr_le16(sb_raw.data() + kSbBmapNr, static_cast<uint16_t>(bmap_nr & 0xFFFFu));
        if (version == kVersion2) {
            wr_le32(sb_raw.data() + kSbInodeGen, inode_gen);
            wr_le32(sb_raw.data() + kSbFlags, sb_flags);
        }
    }

    uint32_t oid_get(uint16_t idx) const {
        const size_t off = sb_header_size() + static_cast<size_t>(idx) * 4u;
        if (off + 4u > sb_raw.size()) return 0u;
        return rd_le32(sb_raw.data() + off);
    }
    void oid_set(uint16_t idx, uint32_t val) {
        const size_t off = sb_header_size() + static_cast<size_t>(idx) * 4u;
        if (off + 4u > sb_raw.size()) return;
        wr_le32(sb_raw.data() + off, val);
    }

    uint32_t alloc_objectid() {
        if (read_only || oid_cursize < 2u) return 0u;
        const uint32_t unused = oid_get(1u);
        if (unused == 0xFFFFFFFFu) return 0u;
        if (oid_cursize > 2u && unused + 1u == oid_get(2u)) {
            oid_set(1u, oid_get(3u));
            for (uint16_t i = 2u; i + 2u < oid_cursize; ++i) oid_set(i, oid_get(static_cast<uint16_t>(i + 2u)));
            oid_cursize = static_cast<uint16_t>(oid_cursize - 2u);
        } else {
            oid_set(1u, unused + 1u);
        }
        sb_dirty = true;
        dirty = true;
        return unused;
    }

    void release_objectid(uint32_t oid) {
        if (read_only || oid <= kRootObjectId || oid_cursize < 2u) return;
        for (uint16_t i = 0u; i + 1u < oid_cursize; i = static_cast<uint16_t>(i + 2u)) {
            const uint32_t start = oid_get(i);
            const uint32_t end = oid_get(static_cast<uint16_t>(i + 1u));
            if (oid < start || oid >= end) continue;
            if (oid == start && oid + 1u == end) {
                if (i == 0u) return;
                for (uint16_t j = i; j + 2u < oid_cursize; ++j) oid_set(j, oid_get(static_cast<uint16_t>(j + 2u)));
                oid_cursize = static_cast<uint16_t>(oid_cursize - 2u);
            } else if (oid == start) {
                oid_set(i, start + 1u);
            } else if (oid + 1u == end) {
                oid_set(static_cast<uint16_t>(i + 1u), end - 1u);
            } else if (oid_cursize + 2u <= oid_maxsize) {
                for (uint16_t j = oid_cursize; j > i + 2u; --j) oid_set(static_cast<uint16_t>(j + 1u), oid_get(static_cast<uint16_t>(j - 1u)));
                oid_set(static_cast<uint16_t>(i + 1u), oid);
                oid_set(static_cast<uint16_t>(i + 2u), oid + 1u);
                oid_set(static_cast<uint16_t>(i + 3u), end);
                oid_cursize = static_cast<uint16_t>(oid_cursize + 2u);
            }
            sb_dirty = true;
            dirty = true;
            return;
        }
    }

    // --- Block Bitmap Allocator ---

    bool is_block_reserved(uint32_t blk) const {
        if (blk <= sb_block + 1u) return true;
        if (has_internal_journal() && blk >= j_start && blk <= j_start + j_size) return true;
        if (blk % bits_per_bmap() == 0u) return true;
        return false;
    }

    bool alloc_block(uint32_t* out_blk, bool zero_init = true) {
        if (read_only || free_blocks == 0u || bmap_nr == 0u) return false;
        const uint32_t bpb = bits_per_bmap();
        for (uint32_t pass = 0u; pass < bmap_nr; ++pass) {
            const uint32_t bi = (alloc_hint_bmap + pass) % bmap_nr;
            const uint32_t bm_blk = bitmap_block_nr(sb_block, blocksize, bi);
            uint32_t slot = 0;
            uint8_t* bm = fetch_block(bm_blk, false, &slot);
            if (!bm) return false;
            const uint32_t base = bi * bpb;
            const uint32_t limit = (base + bpb > block_count) ? (block_count - base) : bpb;
            const uint32_t bytes = (limit + 7u) / 8u;
            for (uint32_t by = 0u; by < bytes; ++by) {
                if (bm[by] == 0xFFu) continue;
                for (uint32_t bit = 0u; bit < 8u; ++bit) {
                    const uint32_t idx = by * 8u + bit;
                    if (idx >= limit) break;
                    if ((bm[by] & (1u << bit)) != 0u) continue;
                    const uint32_t cand = base + idx;
                    if (is_block_reserved(cand)) {
                        bm[by] |= static_cast<uint8_t>(1u << bit);
                        blocks.mark_dirty(slot);
                        continue;
                    }
                    bm[by] |= static_cast<uint8_t>(1u << bit);
                    blocks.mark_dirty(slot);
                    --free_blocks;
                    sb_dirty = true;
                    dirty = true;
                    alloc_hint_bmap = bi;
                    if (zero_init) {
                        uint32_t dslot = 0;
                        uint8_t* data = fetch_block(cand, true, &dslot);
                        if (!data) return false;
                        __builtin_memset(data, 0, blocksize);
                        blocks.mark_dirty(dslot);
                    }
                    *out_blk = cand;
                    return true;
                }
            }
        }
        return false;
    }

    bool free_block(uint32_t blk) {
        if (read_only || blk >= block_count || is_block_reserved(blk)) return false;
        const uint32_t bpb = bits_per_bmap();
        const uint32_t bi = blk / bpb;
        const uint32_t idx = blk % bpb;
        const uint32_t bm_blk = bitmap_block_nr(sb_block, blocksize, bi);
        uint32_t slot = 0;
        uint8_t* bm = fetch_block(bm_blk, false, &slot);
        if (!bm) return false;
        const uint8_t mask = static_cast<uint8_t>(1u << (idx & 7u));
        if ((bm[idx >> 3] & mask) != 0u) {
            bm[idx >> 3] &= static_cast<uint8_t>(~mask);
            blocks.mark_dirty(slot);
            ++free_blocks;
            sb_dirty = true;
            dirty = true;
            if (bi < alloc_hint_bmap) alloc_hint_bmap = bi;
        }
        (void)blocks.invalidate(blk);
        return true;
    }

    // --- Journal Replay & Atomic Commit ---

    bool replay_journal(bool apply_to_disk) {
        if (!has_internal_journal()) return true;
        usr::Vec<uint8_t> jh, desc, cmt, blkbuf;
        if (!jh.resize(blocksize) || !desc.resize(blocksize) ||
            !cmt.resize(blocksize) || !blkbuf.resize(blocksize)) {
            return false;
        }
        const uint64_t jh_blk = static_cast<uint64_t>(j_start) + j_size;
        if (!read_phys(jh_blk * blocksize, jh.data(), blocksize)) return false;

        j_last_flush_id = rd_le32(jh.data() + kJhLastFlushId);
        j_next_off = rd_le32(jh.data() + kJhFirstUnflushed);
        j_mount_id = rd_le32(jh.data() + kJhMountId);
        if (j_next_off >= j_size) j_next_off = 0u;
        j_trans_id = j_last_flush_id + 1u;

        const uint32_t th = journal_trans_half(blocksize);
        const uint32_t max_len = (j_trans_max > 0u && j_trans_max < th * 2u) ? j_trans_max : (th * 2u);
        uint32_t off = j_next_off;
        uint32_t cur_id = j_last_flush_id;
        uint32_t highest_mount = j_mount_id;
        uint32_t replayed = 0u;

        for (uint32_t iter = 0u; iter < j_size; ++iter) {
            const uint64_t dblk = static_cast<uint64_t>(j_start) + off;
            if (!read_phys(dblk * blocksize, desc.data(), blocksize)) break;
            if (__builtin_memcmp(desc.data() + blocksize - 12u, kJournalDescMagic, 8) != 0) break;

            const uint32_t tid = rd_le32(desc.data() + kJdTransId);
            const uint32_t tlen = rd_le32(desc.data() + kJdLen);
            const uint32_t mid = rd_le32(desc.data() + kJdMountId);
            if (tlen == 0u || tlen > max_len || tlen + 2u > j_size) break;
            if (tid <= cur_id || mid < highest_mount) break;

            const uint32_t c_off = static_cast<uint32_t>((static_cast<uint64_t>(off) + 1u + tlen) % j_size);
            const uint64_t cblk = static_cast<uint64_t>(j_start) + c_off;
            if (!read_phys(cblk * blocksize, cmt.data(), blocksize)) break;
            if (rd_le32(cmt.data() + kJcTransId) != tid || rd_le32(cmt.data() + kJcLen) != tlen) break;

            if (apply_to_disk) {
                for (uint32_t i = 0u; i < tlen; ++i) {
                    const uint32_t real_blk = (i < th)
                        ? rd_le32(desc.data() + kJdRealBlock + static_cast<size_t>(i) * 4u)
                        : rd_le32(cmt.data() + kJcRealBlock + static_cast<size_t>(i - th) * 4u);
                    if (real_blk >= block_count) return false;
                    const uint64_t src_blk = static_cast<uint64_t>(j_start) + ((off + 1u + i) % j_size);
                    if (!read_phys(src_blk * blocksize, blkbuf.data(), blocksize)) return false;
                    if (!write_phys(static_cast<uint64_t>(real_blk) * blocksize, blkbuf.data(), blocksize)) return false;
                }
            }
            cur_id = tid;
            if (mid > highest_mount) highest_mount = mid;
            off = (c_off + 1u) % j_size;
            ++replayed;
        }

        if (apply_to_disk) {
            if (replayed > 0u) {
                if (io.sync && !io.sync(io.ctx)) return false;
                j_last_flush_id = cur_id;
                j_next_off = off;
                j_trans_id = cur_id + 1u;
                log_msg("reiserfs: replayed journal transactions");
            }
            j_mount_id = highest_mount + 1u;
            wr_le32(jh.data() + kJhLastFlushId, j_last_flush_id);
            wr_le32(jh.data() + kJhFirstUnflushed, j_next_off);
            wr_le32(jh.data() + kJhMountId, j_mount_id);
            if (!write_phys(jh_blk * blocksize, jh.data(), blocksize)) return false;
            if (io.sync && !io.sync(io.ctx)) return false;
        } else if (replayed > 0u) {
            log_msg("reiserfs: dirty journal present on read-only mount (not replayed)");
        }
        return true;
    }

    bool abort_changes(const char* why) {
        log_msg("reiserfs: transaction failed, rolling back to last commit (read-only):");
        log_msg(why);
        dirty = false;
        sb_dirty = false;
        blocks.invalidate_all();
        (void)probe_and_mount(false);
        aborted = true;
        return false;
    }

    bool commit_transaction() {
        if (aborted) return false;
        if (read_only || (!dirty && !sb_dirty)) return true;

        if (sb_dirty) {
            sync_sb_fields();
            uint32_t sslot = 0;
            uint8_t* sblk = fetch_block(sb_block, true, &sslot);
            if (!sblk) return abort_changes("cannot cache superblock");
            __builtin_memcpy(sblk, sb_raw.data(), blocksize);
            blocks.mark_dirty(sslot);
            sb_dirty = false;
        }

        usr::Vec<uint32_t> slots;
        for (uint32_t i = 0u; i < blocks.slot_count(); ++i) {
            if (blocks.is_dirty(i) && !slots.push(i)) return abort_changes("out of memory");
        }
        if (slots.empty()) {
            dirty = false;
            return true;
        }
        usr::sort(slots, [this](uint32_t a, uint32_t b) { return blocks.slot_key(a) < blocks.slot_key(b); });

        if (has_internal_journal()) {
            const uint32_t th = journal_trans_half(blocksize);
            uint32_t max_batch = j_trans_max ? j_trans_max : kJournalDefaultTransMax;
            if (th * 2u < max_batch) max_batch = th * 2u;
            if (j_size - 2u < max_batch) max_batch = j_size - 2u;
            if (max_batch == 0u) return abort_changes("invalid journal geometry");

            usr::Vec<uint8_t> desc, cmt, jh;
            if (!desc.resize(blocksize) || !cmt.resize(blocksize) || !jh.resize(blocksize)) return abort_changes("out of memory");
            const uint64_t jh_blk = static_cast<uint64_t>(j_start) + j_size;
            if (!read_phys(jh_blk * blocksize, jh.data(), blocksize)) return abort_changes("cannot read journal header");

            for (size_t pos = 0u; pos < slots.size();) {
                size_t n = slots.size() - pos;
                if (n > max_batch) n = max_batch;

                const uint32_t tid = j_trans_id++;
                const uint32_t d_off = j_next_off;
                const uint32_t c_off = (d_off + 1u + static_cast<uint32_t>(n)) % j_size;

                __builtin_memset(desc.data(), 0, blocksize);
                __builtin_memset(cmt.data(), 0, blocksize);
                wr_le32(desc.data() + kJdTransId, tid);
                wr_le32(desc.data() + kJdLen, static_cast<uint32_t>(n));
                wr_le32(desc.data() + kJdMountId, j_mount_id);
                __builtin_memcpy(desc.data() + blocksize - 12u, kJournalDescMagic, 8);
                wr_le32(cmt.data() + kJcTransId, tid);
                wr_le32(cmt.data() + kJcLen, static_cast<uint32_t>(n));

                for (size_t i = 0u; i < n; ++i) {
                    const uint32_t rblk = static_cast<uint32_t>(blocks.slot_key(slots[pos + i]));
                    if (i < th) wr_le32(desc.data() + kJdRealBlock + i * 4u, rblk);
                    else wr_le32(cmt.data() + kJcRealBlock + (i - th) * 4u, rblk);
                }

                // 1. Write descriptor + logged blocks + commit block to journal ring.
                if (!write_phys((static_cast<uint64_t>(j_start) + d_off) * blocksize, desc.data(), blocksize)) return abort_changes("journal descriptor write failed");
                for (size_t i = 0u; i < n; ++i) {
                    const uint32_t j_off = (d_off + 1u + static_cast<uint32_t>(i)) % j_size;
                    if (!write_phys((static_cast<uint64_t>(j_start) + j_off) * blocksize,
                                    blocks.slot_data(slots[pos + i]), blocksize)) return abort_changes("journal block write failed");
                }
                if (!write_phys((static_cast<uint64_t>(j_start) + c_off) * blocksize, cmt.data(), blocksize)) return abort_changes("journal commit write failed");
                if (io.sync && !io.sync(io.ctx)) return abort_changes("journal sync failed");

                // 2. Write logged blocks to their home locations on disk.
                for (size_t i = 0u; i < n; ++i) {
                    const uint64_t rblk = blocks.slot_key(slots[pos + i]);
                    if (!write_phys(rblk * blocksize, blocks.slot_data(slots[pos + i]), blocksize)) return abort_changes("home block write failed");
                }
                if (io.sync && !io.sync(io.ctx)) return abort_changes("home sync failed");

                // 3. Advance journal header past the flushed transaction.
                j_last_flush_id = tid;
                j_next_off = (c_off + 1u) % j_size;
                wr_le32(jh.data() + kJhLastFlushId, j_last_flush_id);
                wr_le32(jh.data() + kJhFirstUnflushed, j_next_off);
                wr_le32(jh.data() + kJhMountId, j_mount_id);
                if (!write_phys(jh_blk * blocksize, jh.data(), blocksize)) return abort_changes("journal header write failed");
                if (io.sync && !io.sync(io.ctx)) return abort_changes("journal header sync failed");

                for (size_t i = 0u; i < n; ++i) blocks.mark_flushed(slots[pos + i]);
                pos += n;
            }
        } else {
            for (size_t i = 0u; i < slots.size(); ++i) {
                const uint64_t rblk = blocks.slot_key(slots[i]);
                if (!write_phys(rblk * blocksize, blocks.slot_data(slots[i]), blocksize)) return abort_changes("block write failed");
                blocks.mark_flushed(slots[i]);
            }
            if (io.sync && !io.sync(io.ctx)) return abort_changes("disk sync failed");
        }
        dirty = false;
        return true;
    }

    // --- S+ Tree Inspection Helpers ---

    static uint16_t bh_level(const uint8_t* blk) { return rd_le16(blk + kBhLevel); }
    static uint16_t bh_nr_item(const uint8_t* blk) { return rd_le16(blk + kBhNrItem); }
    static uint16_t bh_free_space(const uint8_t* blk) { return rd_le16(blk + kBhFreeSpace); }

    static const uint8_t* leaf_ih(const uint8_t* blk, uint16_t idx) {
        return blk + kBlockHeadSize + static_cast<size_t>(idx) * kItemHeadSize;
    }
    static uint8_t* leaf_ih_mut(uint8_t* blk, uint16_t idx) {
        return blk + kBlockHeadSize + static_cast<size_t>(idx) * kItemHeadSize;
    }
    static Key leaf_key(const uint8_t* blk, uint16_t idx) {
        const uint8_t* ih = leaf_ih(blk, idx);
        return decode_key(ih + kIhKey, rd_le16(ih + kIhVersion));
    }
    static uint16_t leaf_item_count_or_free(const uint8_t* blk, uint16_t idx) {
        return rd_le16(leaf_ih(blk, idx) + kIhCountOrFree);
    }
    static uint16_t leaf_item_len(const uint8_t* blk, uint16_t idx) {
        return rd_le16(leaf_ih(blk, idx) + kIhItemLen);
    }
    static uint16_t leaf_item_loc(const uint8_t* blk, uint16_t idx) {
        return rd_le16(leaf_ih(blk, idx) + kIhItemLocation);
    }
    static uint16_t leaf_item_ver(const uint8_t* blk, uint16_t idx) {
        return rd_le16(leaf_ih(blk, idx) + kIhVersion);
    }

    static const uint8_t* internal_key_ptr(const uint8_t* blk, uint16_t idx) {
        return blk + kBlockHeadSize + static_cast<size_t>(idx) * kKeySize;
    }
    static uint8_t* internal_key_ptr_mut(uint8_t* blk, uint16_t idx) {
        return blk + kBlockHeadSize + static_cast<size_t>(idx) * kKeySize;
    }
    static const uint8_t* internal_child_ptr(const uint8_t* blk, uint16_t nr_keys, uint16_t child_idx) {
        return blk + kBlockHeadSize + static_cast<size_t>(nr_keys) * kKeySize + static_cast<size_t>(child_idx) * kDiskChildSize;
    }
    static uint8_t* internal_child_ptr_mut(uint8_t* blk, uint16_t nr_keys, uint16_t child_idx) {
        return blk + kBlockHeadSize + static_cast<size_t>(nr_keys) * kKeySize + static_cast<size_t>(child_idx) * kDiskChildSize;
    }

    static uint16_t internal_find_child(const uint8_t* blk, const Key& k) {
        const uint16_t nr = bh_nr_item(blk);
        uint16_t lo = 0u, hi = nr;
        while (lo < hi) {
            const uint16_t mid = static_cast<uint16_t>((lo + hi) / 2u);
            if (cmp_key(k, decode_internal_key(internal_key_ptr(blk, mid))) < 0) hi = mid;
            else lo = static_cast<uint16_t>(mid + 1u);
        }
        return lo;
    }

    // --- Re-Entrant S+ Tree Scan ---

    template <class Fn>
    bool scan_node(uint32_t blk_nr, uint32_t depth, uint8_t* scan_buf,
                   const Key& min_key, const Key& max_key, bool& stop, Fn&& fn) {
        if (stop) return true;
        if (depth >= kMaxTreeHeight) return false;
        uint8_t* buf = scan_buf + static_cast<size_t>(depth) * blocksize;
        if (!read_block(blk_nr, buf)) return false;

        const uint16_t level = bh_level(buf);
        const uint16_t nr = bh_nr_item(buf);
        if (level == kLeafLevel) {
            if (kBlockHeadSize + static_cast<size_t>(nr) * kItemHeadSize > blocksize) return false;
            for (uint16_t i = 0u; i < nr; ++i) {
                const Key k = leaf_key(buf, i);
                if (cmp_key(k, min_key) < 0) continue;
                if (cmp_key(k, max_key) > 0) { stop = true; return true; }
                const uint16_t loc = leaf_item_loc(buf, i);
                const uint16_t len = leaf_item_len(buf, i);
                if (static_cast<size_t>(loc) + len > blocksize) return false;
                if (!fn(k, leaf_item_count_or_free(buf, i), leaf_item_ver(buf, i), buf + loc, len)) {
                    stop = true;
                    return true;
                }
            }
            return true;
        }
        if (level < kLeafLevel || level > kMaxTreeHeight) return false;
        if (kBlockHeadSize + static_cast<size_t>(nr) * kKeySize + static_cast<size_t>(nr + 1u) * kDiskChildSize > blocksize) return false;

        uint16_t start = internal_find_child(buf, min_key);
        for (uint16_t ci = start; ci <= nr && !stop; ++ci) {
            if (ci > 0u) {
                const Key sep = decode_internal_key(internal_key_ptr(buf, static_cast<uint16_t>(ci - 1u)));
                if (cmp_key(sep, max_key) > 0) break;
            }
            const uint32_t child_blk = rd_le32(internal_child_ptr(buf, nr, ci));
            if (!scan_node(child_blk, depth + 1u, scan_buf, min_key, max_key, stop, fn)) return false;
        }
        return true;
    }

    template <class Fn>
    bool scan_items(const Key& min_key, const Key& max_key, Fn&& fn) {
        const size_t need = static_cast<size_t>(kMaxTreeHeight) * blocksize;
        usr::Vec<uint8_t> extra;
        uint8_t* scan_buf = nullptr;
        if (scan_depth == 0u) {
            scan_buf = level_buf.data();
        } else if (scan_depth == 1u) {
            if (nested_level_buf.size() != need && !nested_level_buf.resize(need)) return false;
            scan_buf = nested_level_buf.data();
        } else {
            if (!extra.resize(need)) return false;
            scan_buf = extra.data();
        }
        ++scan_depth;
        bool stop = false;
        const bool ok = scan_node(root_block, 0u, scan_buf, min_key, max_key, stop, fn);
        --scan_depth;
        return ok;
    }

    bool find_item(const Key& key, usr::Vec<uint8_t>& out, uint16_t* count_out = nullptr, uint16_t* ver_out = nullptr) {
        bool found = false;
        out.clear();
        if (!scan_items(key, key, [&](const Key&, uint16_t cnt, uint16_t ver, const uint8_t* data, uint16_t len) {
            found = out.append(data, len);
            if (count_out) *count_out = cnt;
            if (ver_out) *ver_out = ver;
            return false;
        })) return false;
        return found;
    }

    // --- S+ Tree Mutation (Insert / Update / Split / Delete / Merge) ---

    struct PathStep {
        uint32_t blk = 0;
        uint16_t child_idx = 0;
    };

    struct LeafItemOwned {
        Key      key{};
        uint16_t count_or_free = kMaxUsInt;
        uint16_t version = kKeyFmt36;
        uint32_t body_off = 0;
        uint16_t body_len = 0;
    };

    struct InternalChild {
        uint32_t blk = 0;
        uint16_t used_size = 0;
    };

    bool descend_path(const Key& key, PathStep (&path)[kMaxTreeHeight], uint32_t* depth_out) {
        uint32_t blk = root_block;
        uint32_t depth = 0u;
        usr::Vec<uint8_t> buf;
        if (!buf.resize(blocksize)) return false;
        while (depth < kMaxTreeHeight) {
            if (!read_block(blk, buf.data())) return false;
            const uint16_t level = bh_level(buf.data());
            const uint16_t nr = bh_nr_item(buf.data());
            if (level == kLeafLevel) {
                path[depth] = PathStep{blk, 0u};
                *depth_out = depth + 1u;
                return true;
            }
            if (level < kLeafLevel || level > kMaxTreeHeight) return false;
            if (kBlockHeadSize + static_cast<size_t>(nr) * kKeySize + static_cast<size_t>(nr + 1u) * kDiskChildSize > blocksize) return false;
            const uint16_t ci = internal_find_child(buf.data(), key);
            path[depth] = PathStep{blk, ci};
            blk = rd_le32(internal_child_ptr(buf.data(), nr, ci));
            ++depth;
        }
        return false;
    }

    bool unpack_leaf(const uint8_t* blk, usr::Vec<LeafItemOwned>& items, usr::Vec<uint8_t>& arena) const {
        items.clear();
        arena.clear();
        const uint16_t nr = bh_nr_item(blk);
        if (kBlockHeadSize + static_cast<size_t>(nr) * kItemHeadSize > blocksize) return false;
        if (!items.reserve(nr + 1u)) return false;
        for (uint16_t i = 0u; i < nr; ++i) {
            const uint16_t loc = leaf_item_loc(blk, i);
            const uint16_t len = leaf_item_len(blk, i);
            if (static_cast<size_t>(loc) + len > blocksize) return false;
            LeafItemOwned it{};
            it.key = leaf_key(blk, i);
            it.count_or_free = leaf_item_count_or_free(blk, i);
            it.version = leaf_item_ver(blk, i);
            it.body_off = static_cast<uint32_t>(arena.size());
            it.body_len = len;
            if (len > 0u && !arena.append(blk + loc, len)) return false;
            if (!items.push(it)) return false;
        }
        return true;
    }

    bool pack_leaf(uint8_t* out, const LeafItemOwned* items, size_t count,
                   const uint8_t* arena, uint16_t* used_size_out = nullptr) const {
        size_t total_body = 0u;
        for (size_t i = 0u; i < count; ++i) total_body += items[i].body_len;
        const size_t need = kBlockHeadSize + count * kItemHeadSize + total_body;
        if (need > blocksize) return false;

        __builtin_memset(out, 0, blocksize);
        wr_le16(out + kBhLevel, kLeafLevel);
        wr_le16(out + kBhNrItem, static_cast<uint16_t>(count));
        wr_le16(out + kBhFreeSpace, static_cast<uint16_t>(blocksize - need));

        uint16_t loc = static_cast<uint16_t>(blocksize);
        for (size_t i = 0u; i < count; ++i) {
            const uint16_t len = items[i].body_len;
            loc = static_cast<uint16_t>(loc - len);
            uint8_t* ih = leaf_ih_mut(out, static_cast<uint16_t>(i));
            encode_key(ih + kIhKey, items[i].key, items[i].version);
            wr_le16(ih + kIhCountOrFree, items[i].count_or_free);
            wr_le16(ih + kIhItemLen, len);
            wr_le16(ih + kIhItemLocation, loc);
            wr_le16(ih + kIhVersion, items[i].version);
            if (len > 0u) __builtin_memcpy(out + loc, arena + items[i].body_off, len);
        }
        if (used_size_out) *used_size_out = static_cast<uint16_t>(need - kBlockHeadSize);
        return true;
    }

    bool pack_internal(uint8_t* out, uint16_t level, const Key* keys, size_t nr_keys,
                       const InternalChild* children, uint16_t* used_size_out = nullptr) const {
        const size_t need = kBlockHeadSize + nr_keys * kKeySize + (nr_keys + 1u) * kDiskChildSize;
        if (need > blocksize) return false;
        __builtin_memset(out, 0, blocksize);
        wr_le16(out + kBhLevel, level);
        wr_le16(out + kBhNrItem, static_cast<uint16_t>(nr_keys));
        wr_le16(out + kBhFreeSpace, static_cast<uint16_t>(blocksize - need));
        for (size_t i = 0u; i < nr_keys; ++i) {
            encode_key(internal_key_ptr_mut(out, static_cast<uint16_t>(i)), keys[i], key_fmt);
        }
        for (size_t i = 0u; i <= nr_keys; ++i) {
            uint8_t* cp = internal_child_ptr_mut(out, static_cast<uint16_t>(nr_keys), static_cast<uint16_t>(i));
            wr_le32(cp + 0, children[i].blk);
            wr_le16(cp + 4, children[i].used_size);
            wr_le16(cp + 6, 0u);
        }
        if (used_size_out) *used_size_out = static_cast<uint16_t>(need - kBlockHeadSize);
        return true;
    }

    bool unpack_internal(const uint8_t* blk, uint16_t* level_out, usr::Vec<Key>& keys, usr::Vec<InternalChild>& children) const {
        const uint16_t nr = bh_nr_item(blk);
        if (kBlockHeadSize + static_cast<size_t>(nr) * kKeySize + static_cast<size_t>(nr + 1u) * kDiskChildSize > blocksize) return false;
        keys.clear();
        children.clear();
        if (!keys.reserve(nr + 1u) || !children.reserve(nr + 2u)) return false;
        *level_out = bh_level(blk);
        for (uint16_t i = 0u; i < nr; ++i) {
            if (!keys.push(decode_internal_key(internal_key_ptr(blk, i)))) return false;
        }
        for (uint16_t i = 0u; i <= nr; ++i) {
            const uint8_t* cp = internal_child_ptr(blk, nr, i);
            if (!children.push(InternalChild{rd_le32(cp + 0), rd_le16(cp + 4)})) return false;
        }
        return true;
    }

    bool update_parent_child_size(const PathStep* path, uint32_t child_depth, uint16_t new_used) {
        if (child_depth == 0u) return true;
        const PathStep& p = path[child_depth - 1u];
        uint32_t slot = 0;
        uint8_t* buf = fetch_block(p.blk, false, &slot);
        if (!buf) return false;
        const uint16_t nr = bh_nr_item(buf);
        if (p.child_idx > nr) return false;
        wr_le16(internal_child_ptr_mut(buf, nr, p.child_idx) + 4, new_used);
        blocks.mark_dirty(slot);
        dirty = true;
        return true;
    }

    // Propagates a new minimum key for path[from_depth] up to the nearest ancestor separator.
    bool propagate_first_key(const PathStep* path, uint32_t from_depth, const Key& new_first) {
        for (uint32_t d = from_depth; d > 0u; --d) {
            const PathStep& p = path[d - 1u];
            if (p.child_idx == 0u) continue;
            uint32_t slot = 0;
            uint8_t* buf = fetch_block(p.blk, false, &slot);
            if (!buf) return false;
            encode_key(internal_key_ptr_mut(buf, static_cast<uint16_t>(p.child_idx - 1u)), new_first, key_fmt);
            blocks.mark_dirty(slot);
            dirty = true;
            return true;
        }
        return true;
    }

    bool insert_into_parent(const PathStep* path, uint32_t child_depth,
                            uint32_t left_blk, uint16_t left_used,
                            const Key& sep_key, uint32_t right_blk, uint16_t right_used) {
        if (child_depth == 0u) {
            // Root split: allocate a new root internal node.
            if (tree_height >= kMaxTreeHeight) return false;
            uint32_t new_root = 0u;
            if (!alloc_block(&new_root, true)) return false;
            usr::Vec<uint8_t> rbuf;
            if (!rbuf.resize(blocksize)) return false;
            const Key rkeys[1] = {sep_key};
            const InternalChild rch[2] = {{left_blk, left_used}, {right_blk, right_used}};
            if (!pack_internal(rbuf.data(), tree_height, rkeys, 1u, rch)) return false;
            if (!write_block(new_root, rbuf.data())) return false;
            root_block = new_root;
            ++tree_height;
            sb_dirty = true;
            dirty = true;
            return true;
        }

        const PathStep& p = path[child_depth - 1u];
        usr::Vec<uint8_t> pbuf;
        if (!pbuf.resize(blocksize) || !read_block(p.blk, pbuf.data())) return false;
        uint16_t plevel = 0u;
        usr::Vec<Key> keys;
        usr::Vec<InternalChild> children;
        if (!unpack_internal(pbuf.data(), &plevel, keys, children)) return false;
        if (p.child_idx >= children.size()) return false;

        children[p.child_idx].used_size = left_used;
        // Insert sep_key at index p.child_idx and right child at index p.child_idx + 1.
        if (!keys.push(Key{})) return false;
        for (size_t i = keys.size() - 1u; i > p.child_idx; --i) keys[i] = keys[i - 1u];
        keys[p.child_idx] = sep_key;

        if (!children.push(InternalChild{})) return false;
        for (size_t i = children.size() - 1u; i > p.child_idx + 1u; --i) children[i] = children[i - 1u];
        children[p.child_idx + 1u] = InternalChild{right_blk, right_used};

        if (keys.size() <= max_internal_keys()) {
            uint16_t pused = 0u;
            if (!pack_internal(pbuf.data(), plevel, keys.data(), keys.size(), children.data(), &pused)) return false;
            if (!write_block(p.blk, pbuf.data())) return false;
            return update_parent_child_size(path, child_depth - 1u, pused);
        }

        // Split internal node: middle key promotes upward.
        const size_t mid = keys.size() / 2u;
        const Key promote = keys[mid];
        uint32_t new_right = 0u;
        if (!alloc_block(&new_right, true)) return false;
        usr::Vec<uint8_t> rbuf;
        if (!rbuf.resize(blocksize)) return false;
        uint16_t lused = 0u, rused = 0u;
        if (!pack_internal(pbuf.data(), plevel, keys.data(), mid, children.data(), &lused)) return false;
        if (!pack_internal(rbuf.data(), plevel, keys.data() + mid + 1u, keys.size() - mid - 1u,
                           children.data() + mid + 1u, &rused)) return false;
        if (!write_block(p.blk, pbuf.data()) || !write_block(new_right, rbuf.data())) return false;
        return insert_into_parent(path, child_depth - 1u, p.blk, lused, promote, new_right, rused);
    }

    // Merges two adjacent DIRENTRY LeafItemOwned entries belonging to the same directory.
    // Returns 1 if merged into `dst`, 0 if combined size exceeds max_dir_item_bytes(), -1 on error.
    int merge_dir_leaf_items(LeafItemOwned& dst, const LeafItemOwned& src,
                             usr::Vec<uint8_t>& arena, uint32_t src_arena_base) {
        usr::Vec<DirEntry> lents, rents;
        usr::Vec<char> lnames, rnames;
        if (!parse_dir_item(arena.data() + dst.body_off, dst.body_len, dst.count_or_free, lents, lnames) ||
            !parse_dir_item(arena.data() + src_arena_base + src.body_off, src.body_len, src.count_or_free, rents, rnames)) {
            return -1;
        }
        const uint32_t nbase = static_cast<uint32_t>(lnames.size());
        if (!rnames.empty() && !lnames.append(rnames.data(), rnames.size())) return -1;
        for (size_t i = 0u; i < rents.size(); ++i) {
            DirEntry e = rents[i];
            e.name_off += nbase;
            if (!lents.push(e)) return -1;
        }
        if (packed_dir_item_size(lents.data(), lents.size()) > max_dir_item_bytes()) return 0;
        usr::Vec<uint8_t> merged;
        if (!pack_dir_item(lents.data(), lents.size(), lnames.data(), merged)) return -1;
        dst.key.offset = lents[0].deh_offset;
        dst.body_off = static_cast<uint32_t>(arena.size());
        dst.body_len = static_cast<uint16_t>(merged.size());
        dst.count_or_free = static_cast<uint16_t>(lents.size());
        if (!arena.append(merged.data(), merged.size())) return -1;
        return 1;
    }

    bool put_item(const Key& key, uint16_t count_or_free, uint16_t ver, const uint8_t* data, size_t len) {
        if (read_only || len > max_leaf_item_bytes()) return false;
        if (!maybe_flush_pressure()) return false;

        PathStep path[kMaxTreeHeight]{};
        uint32_t depth = 0u;
        if (!descend_path(key, path, &depth) || depth == 0u) return false;
        const uint32_t leaf_depth = depth - 1u;
        const uint32_t leaf_blk = path[leaf_depth].blk;

        usr::Vec<uint8_t> lbuf, arena;
        if (!lbuf.resize(blocksize) || !read_block(leaf_blk, lbuf.data())) return false;
        usr::Vec<LeafItemOwned> items;
        if (!unpack_leaf(lbuf.data(), items, arena)) return false;

        const bool had_items = !items.empty();
        const Key old_first = had_items ? items[0].key : Key{};

        size_t pos = 0u;
        while (pos < items.size() && cmp_key(items[pos].key, key) < 0) ++pos;
        LeafItemOwned fresh{};
        fresh.key = key;
        fresh.count_or_free = count_or_free;
        fresh.version = ver;
        fresh.body_off = static_cast<uint32_t>(arena.size());
        fresh.body_len = static_cast<uint16_t>(len);
        if (len > 0u && !arena.append(data, len)) return false;

        if (pos < items.size() && cmp_key(items[pos].key, key) == 0) {
            items[pos] = fresh;
        } else {
            if (!items.push(LeafItemOwned{})) return false;
            for (size_t i = items.size() - 1u; i > pos; --i) items[i] = items[i - 1u];
            items[pos] = fresh;
        }

        // Enforce ReiserFS invariant: no two DIRENTRY items of the same directory in one leaf.
        // Coalesce adjacent same-dir DIRENTRY items if they fit; otherwise record forced leaf split.
        size_t force_split = 0u;
        if (key.type == kTypeDirentry) {
            for (size_t i = 0u; i + 1u < items.size(); ) {
                if (items[i].key.dir_id == key.dir_id && items[i].key.objectid == key.objectid &&
                    items[i].key.type == kTypeDirentry &&
                    items[i + 1u].key.dir_id == key.dir_id && items[i + 1u].key.objectid == key.objectid &&
                    items[i + 1u].key.type == kTypeDirentry) {
                    const int mr = merge_dir_leaf_items(items[i], items[i + 1u], arena, 0u);
                    if (mr < 0) return false;
                    if (mr > 0) {
                        for (size_t j = i + 1u; j + 1u < items.size(); ++j) items[j] = items[j + 1u];
                        items.pop();
                        continue;
                    }
                    force_split = i + 1u;
                }
                ++i;
            }
        }

        // Fast path: fits in single leaf and no forced DIRENTRY split.
        uint16_t lused = 0u;
        if (force_split == 0u && pack_leaf(lbuf.data(), items.data(), items.size(), arena.data(), &lused)) {
            if (!write_block(leaf_blk, lbuf.data())) return false;
            if (!update_parent_child_size(path, leaf_depth, lused)) return false;
            if (had_items && cmp_key(items[0].key, old_first) != 0) {
                if (!propagate_first_key(path, leaf_depth, items[0].key)) return false;
            }
            return true;
        }

        const size_t max_pay = blocksize - kBlockHeadSize;
        size_t total_bytes = 0u;
        for (size_t i = 0u; i < items.size(); ++i) total_bytes += kItemHeadSize + items[i].body_len;

        size_t split = 0u, acc = 0u;
        if (force_split != 0u) {
            split = force_split;
            for (size_t i = 0u; i < split; ++i) acc += kItemHeadSize + items[i].body_len;
        } else {
            while (split + 1u < items.size()) {
                const size_t next = acc + kItemHeadSize + items[split].body_len;
                if (split > 0u && (next > max_pay || next * 2u > total_bytes)) break;
                acc = next;
                ++split;
            }
            if (split == 0u) split = 1u;
            size_t right_bytes = total_bytes - acc;
            while (right_bytes > max_pay && split + 1u < items.size()) {
                const size_t mv = kItemHeadSize + items[split].body_len;
                acc += mv;
                right_bytes -= mv;
                ++split;
            }
        }

        const size_t right_bytes = total_bytes - acc;
        if (acc <= max_pay && right_bytes <= max_pay) {
            uint32_t right_blk = 0u;
            if (!alloc_block(&right_blk, true)) return false;
            usr::Vec<uint8_t> rbuf;
            if (!rbuf.resize(blocksize)) return false;
            uint16_t rused = 0u;
            if (!pack_leaf(lbuf.data(), items.data(), split, arena.data(), &lused) ||
                !pack_leaf(rbuf.data(), items.data() + split, items.size() - split, arena.data(), &rused)) {
                return false;
            }
            if (!write_block(leaf_blk, lbuf.data()) || !write_block(right_blk, rbuf.data())) return false;
            if (had_items && cmp_key(items[0].key, old_first) != 0) {
                if (!propagate_first_key(path, leaf_depth, items[0].key)) return false;
            }
            return insert_into_parent(path, leaf_depth, leaf_blk, lused, items[split].key, right_blk, rused);
        }

        // 3-way split when a forced DIRENTRY split leaves one side exceeding max_pay.
        const size_t s1 = (acc > max_pay) ? (split - 1u) : split;
        const size_t s2 = (acc > max_pay) ? split : (split + 1u);
        uint32_t mid_blk = 0u, right_blk = 0u;
        if (!alloc_block(&mid_blk, true) || !alloc_block(&right_blk, true)) return false;
        usr::Vec<uint8_t> mbuf, rbuf;
        if (!mbuf.resize(blocksize) || !rbuf.resize(blocksize)) return false;
        uint16_t mused = 0u, rused = 0u;
        if (!pack_leaf(lbuf.data(), items.data(), s1, arena.data(), &lused) ||
            !pack_leaf(mbuf.data(), items.data() + s1, s2 - s1, arena.data(), &mused) ||
            !pack_leaf(rbuf.data(), items.data() + s2, items.size() - s2, arena.data(), &rused)) {
            return false;
        }
        if (!write_block(leaf_blk, lbuf.data()) || !write_block(mid_blk, mbuf.data()) ||
            !write_block(right_blk, rbuf.data())) {
            return false;
        }
        if (had_items && cmp_key(items[0].key, old_first) != 0) {
            if (!propagate_first_key(path, leaf_depth, items[0].key)) return false;
        }
        if (!insert_into_parent(path, leaf_depth, leaf_blk, lused, items[s1].key, mid_blk, mused)) return false;
        // Re-descend to mid_blk to attach right_blk cleanly even if the parent split above.
        PathStep path2[kMaxTreeHeight]{};
        uint32_t depth2 = 0u;
        if (!descend_path(items[s1].key, path2, &depth2) || depth2 == 0u) return false;
        return insert_into_parent(path2, depth2 - 1u, mid_blk, mused, items[s2].key, right_blk, rused);
    }

    bool min_key_of_subtree(uint32_t blk, Key* out) {
        usr::Vec<uint8_t> buf;
        if (!buf.resize(blocksize)) return false;
        for (uint32_t d = 0u; d < kMaxTreeHeight; ++d) {
            if (!read_block(blk, buf.data())) return false;
            const uint16_t level = bh_level(buf.data());
            const uint16_t nr = bh_nr_item(buf.data());
            if (level == kLeafLevel) {
                if (nr == 0u) return false;
                *out = leaf_key(buf.data(), 0u);
                return true;
            }
            if (level < kLeafLevel || level > kMaxTreeHeight) return false;
            blk = rd_le32(internal_child_ptr(buf.data(), nr, 0u));
        }
        return false;
    }

    // Removes child at path[parent_depth].child_idx from path[parent_depth].blk, handling root collapse and internal underflow.
    bool remove_from_parent(const PathStep* path, uint32_t parent_depth) {
        const PathStep& p = path[parent_depth];
        usr::Vec<uint8_t> pbuf;
        if (!pbuf.resize(blocksize) || !read_block(p.blk, pbuf.data())) return false;
        uint16_t plevel = 0u;
        usr::Vec<Key> keys;
        usr::Vec<InternalChild> children;
        if (!unpack_internal(pbuf.data(), &plevel, keys, children)) return false;
        if (p.child_idx >= children.size() || keys.empty()) return false;

        const bool removed_first = (p.child_idx == 0u);
        const size_t key_rm = removed_first ? 0u : static_cast<size_t>(p.child_idx - 1u);

        for (size_t i = key_rm; i + 1u < keys.size(); ++i) keys[i] = keys[i + 1u];
        keys.pop();
        for (size_t i = p.child_idx; i + 1u < children.size(); ++i) children[i] = children[i + 1u];
        children.pop();

        // Still has at least 1 key -> pack in place.
        if (!keys.empty()) {
            uint16_t pused = 0u;
            if (!pack_internal(pbuf.data(), plevel, keys.data(), keys.size(), children.data(), &pused)) return false;
            if (!write_block(p.blk, pbuf.data())) return false;
            if (!update_parent_child_size(path, parent_depth, pused)) return false;
            if (removed_first) {
                Key actual_first{};
                if (!min_key_of_subtree(children[0].blk, &actual_first)) return false;
                if (!propagate_first_key(path, parent_depth, actual_first)) return false;
            }
            return true;
        }

        // Now has 0 keys and 1 remaining child: children[0].
        const InternalChild only = children[0];
        if (parent_depth == 0u) {
            // Root collapse!
            root_block = only.blk;
            --tree_height;
            sb_dirty = true;
            dirty = true;
            return free_block(p.blk);
        }

        // Non-root internal node with 0 keys (1 child): merge with or borrow from adjacent sibling.
        const PathStep& gp = path[parent_depth - 1u];
        usr::Vec<uint8_t> gpbuf, sbuf;
        if (!gpbuf.resize(blocksize) || !sbuf.resize(blocksize) || !read_block(gp.blk, gpbuf.data())) return false;
        uint16_t gplevel = 0u;
        usr::Vec<Key> gp_keys;
        usr::Vec<InternalChild> gp_ch;
        if (!unpack_internal(gpbuf.data(), &gplevel, gp_keys, gp_ch)) return false;
        if (gp.child_idx >= gp_ch.size() || gp_keys.empty()) return false;

        Key only_min{};
        if (!min_key_of_subtree(only.blk, &only_min)) return false;
        if (gp.child_idx > 0u) gp_keys[gp.child_idx - 1u] = only_min;

        const bool use_left = (gp.child_idx > 0u);
        const uint16_t sib_idx = use_left ? static_cast<uint16_t>(gp.child_idx - 1u) : static_cast<uint16_t>(gp.child_idx + 1u);
        const uint16_t sep_idx = use_left ? static_cast<uint16_t>(gp.child_idx - 1u) : gp.child_idx;
        const uint32_t sib_blk = gp_ch[sib_idx].blk;
        if (!read_block(sib_blk, sbuf.data())) return false;
        uint16_t slevel = 0u;
        usr::Vec<Key> s_keys;
        usr::Vec<InternalChild> s_ch;
        if (!unpack_internal(sbuf.data(), &slevel, s_keys, s_ch)) return false;

        if (s_keys.size() + 1u <= max_internal_keys()) {
            // Merge `only` + `gp_keys[sep_idx]` into sibling, free `p.blk`, remove `p` from grandparent!
            if (use_left) {
                if (!s_keys.push(gp_keys[sep_idx]) || !s_ch.push(only)) return false;
            } else {
                if (!s_keys.push(Key{}) || !s_ch.push(InternalChild{})) return false;
                for (size_t i = s_keys.size() - 1u; i > 0u; --i) s_keys[i] = s_keys[i - 1u];
                for (size_t i = s_ch.size() - 1u; i > 0u; --i) s_ch[i] = s_ch[i - 1u];
                s_keys[0] = gp_keys[sep_idx];
                s_ch[0] = only;
            }
            uint16_t sused = 0u;
            if (!pack_internal(sbuf.data(), slevel, s_keys.data(), s_keys.size(), s_ch.data(), &sused)) return false;
            if (!write_block(sib_blk, sbuf.data())) return false;
            gp_ch[sib_idx].used_size = sused;
            uint16_t gpused = 0u;
            if (!pack_internal(gpbuf.data(), gplevel, gp_keys.data(), gp_keys.size(), gp_ch.data(), &gpused)) return false;
            if (!write_block(gp.blk, gpbuf.data())) return false;
            if (!free_block(p.blk)) return false;
            return remove_from_parent(path, parent_depth - 1u);
        }

        // Borrow 1 key + child from sibling through grandparent.
        Key moved_sep{};
        Key p_key{};
        InternalChild p_ch[2]{};
        if (use_left) {
            moved_sep = s_keys.back();
            const InternalChild moved_ch = s_ch.back();
            s_keys.pop();
            s_ch.pop();
            p_key = gp_keys[sep_idx];
            p_ch[0] = moved_ch;
            p_ch[1] = only;
            gp_keys[sep_idx] = moved_sep;
        } else {
            moved_sep = s_keys[0];
            const InternalChild moved_ch = s_ch[0];
            for (size_t i = 0u; i + 1u < s_keys.size(); ++i) s_keys[i] = s_keys[i + 1u];
            for (size_t i = 0u; i + 1u < s_ch.size(); ++i) s_ch[i] = s_ch[i + 1u];
            s_keys.pop();
            s_ch.pop();
            p_key = gp_keys[sep_idx];
            p_ch[0] = only;
            p_ch[1] = moved_ch;
            gp_keys[sep_idx] = moved_sep;
        }
        uint16_t sused = 0u, pused = 0u, gpused = 0u;
        if (!pack_internal(sbuf.data(), slevel, s_keys.data(), s_keys.size(), s_ch.data(), &sused) ||
            !pack_internal(pbuf.data(), plevel, &p_key, 1u, p_ch, &pused)) {
            return false;
        }
        gp_ch[sib_idx].used_size = sused;
        gp_ch[gp.child_idx].used_size = pused;
        if (!pack_internal(gpbuf.data(), gplevel, gp_keys.data(), gp_keys.size(), gp_ch.data(), &gpused)) return false;
        if (!write_block(sib_blk, sbuf.data()) || !write_block(p.blk, pbuf.data()) || !write_block(gp.blk, gpbuf.data())) return false;
        if (!update_parent_child_size(path, parent_depth - 1u, gpused)) return false;
        if (!use_left) {
            if (!propagate_first_key(path, parent_depth - 1u, only_min)) return false;
        }
        return true;
    }

    // Merges an underfull non-root leaf with an adjacent sibling when their combined payload fits cleanly.
    bool try_merge_leaf(const PathStep* path, uint32_t leaf_depth, uint16_t leaf_used) {
        if (leaf_depth == 0u) return true;
        const size_t max_payload = blocksize - kBlockHeadSize;
        if (leaf_used >= max_payload / 4u) return true;

        const PathStep& p = path[leaf_depth - 1u];
        usr::Vec<uint8_t> pbuf;
        if (!pbuf.resize(blocksize) || !read_block(p.blk, pbuf.data())) return false;
        const uint16_t nr = bh_nr_item(pbuf.data());
        if (nr == 0u || p.child_idx > nr) return true;

        const bool merge_with_left = (p.child_idx > 0u);
        const uint16_t left_ci = merge_with_left ? static_cast<uint16_t>(p.child_idx - 1u) : p.child_idx;
        const uint16_t right_ci = static_cast<uint16_t>(left_ci + 1u);
        const uint32_t left_blk = rd_le32(internal_child_ptr(pbuf.data(), nr, left_ci));
        const uint32_t right_blk = rd_le32(internal_child_ptr(pbuf.data(), nr, right_ci));

        usr::Vec<uint8_t> lbuf, rbuf, arena;
        if (!lbuf.resize(blocksize) || !rbuf.resize(blocksize)) return false;
        if (!read_block(left_blk, lbuf.data()) || !read_block(right_blk, rbuf.data())) return false;

        const size_t lpay = blocksize - bh_free_space(lbuf.data()) - kBlockHeadSize;
        const size_t rpay = blocksize - bh_free_space(rbuf.data()) - kBlockHeadSize;
        if (lpay + rpay > (max_payload * 7u) / 8u) return true;

        usr::Vec<LeafItemOwned> litems, ritems;
        if (!unpack_leaf(lbuf.data(), litems, arena)) return false;
        usr::Vec<uint8_t> rarena;
        if (!unpack_leaf(rbuf.data(), ritems, rarena)) return false;

        const uint32_t base_off = static_cast<uint32_t>(arena.size());
        if (!rarena.empty() && !arena.append(rarena.data(), rarena.size())) return false;
        size_t rstart = 0u;
        if (!litems.empty() && !ritems.empty()) {
            LeafItemOwned& lb = litems[litems.size() - 1u];
            const LeafItemOwned& rf = ritems[0];
            if (lb.key.dir_id == rf.key.dir_id && lb.key.objectid == rf.key.objectid && lb.key.type == rf.key.type) {
                if (lb.key.type == kTypeDirentry) {
                    const int mr = merge_dir_leaf_items(lb, rf, arena, base_off);
                    if (mr < 0) return false;
                    if (mr == 0) return true;
                    rstart = 1u;
                } else if (lb.key.type == kTypeIndirect) {
                    const uint64_t lb_end = lb.key.offset + static_cast<uint64_t>(lb.body_len / 4u) * blocksize;
                    if (lb_end != rf.key.offset || static_cast<size_t>(lb.body_len) + rf.body_len > max_leaf_item_bytes()) {
                        return true;
                    }
                    const uint32_t new_off = static_cast<uint32_t>(arena.size());
                    const uint32_t lb_old_off = lb.body_off;
                    const uint32_t rf_old_off = base_off + rf.body_off;
                    if (!arena.reserve(arena.size() + lb.body_len + rf.body_len)) return false;
                    if (lb.body_len > 0u && !arena.append(arena.data() + lb_old_off, lb.body_len)) return false;
                    if (rf.body_len > 0u && !arena.append(arena.data() + rf_old_off, rf.body_len)) return false;
                    lb.body_off = new_off;
                    lb.body_len = static_cast<uint16_t>(lb.body_len + rf.body_len);
                    lb.count_or_free = rf.count_or_free;
                    rstart = 1u;
                }
            }
        }
        for (size_t i = rstart; i < ritems.size(); ++i) {
            LeafItemOwned it = ritems[i];
            it.body_off += base_off;
            if (!litems.push(it)) return false;
        }

        uint16_t merged_used = 0u;
        if (!pack_leaf(lbuf.data(), litems.data(), litems.size(), arena.data(), &merged_used)) return true;
        if (!write_block(left_blk, lbuf.data())) return false;

        // Update left child's dc_size in parent and detach freed right child.
        PathStep rm_path[kMaxTreeHeight]{};
        for (uint32_t i = 0u; i < leaf_depth; ++i) rm_path[i] = path[i];
        rm_path[leaf_depth - 1u].child_idx = left_ci;
        if (!update_parent_child_size(rm_path, leaf_depth, merged_used)) return false;
        if (!free_block(right_blk)) return false;
        rm_path[leaf_depth - 1u].child_idx = right_ci;
        return remove_from_parent(rm_path, leaf_depth - 1u);
    }

    bool del_item(const Key& key) {
        if (read_only) return false;
        if (!maybe_flush_pressure()) return false;

        PathStep path[kMaxTreeHeight]{};
        uint32_t depth = 0u;
        if (!descend_path(key, path, &depth) || depth == 0u) return false;
        const uint32_t leaf_depth = depth - 1u;
        const uint32_t leaf_blk = path[leaf_depth].blk;

        usr::Vec<uint8_t> lbuf, arena;
        if (!lbuf.resize(blocksize) || !read_block(leaf_blk, lbuf.data())) return false;
        usr::Vec<LeafItemOwned> items;
        if (!unpack_leaf(lbuf.data(), items, arena)) return false;

        size_t pos = 0u;
        while (pos < items.size() && cmp_key(items[pos].key, key) < 0) ++pos;
        if (pos >= items.size() || cmp_key(items[pos].key, key) != 0) return false;

        for (size_t i = pos; i + 1u < items.size(); ++i) items[i] = items[i + 1u];
        items.pop();

        if (!items.empty() || leaf_depth == 0u) {
            uint16_t lused = 0u;
            if (!pack_leaf(lbuf.data(), items.data(), items.size(), arena.data(), &lused)) return false;
            if (!write_block(leaf_blk, lbuf.data())) return false;
            if (!update_parent_child_size(path, leaf_depth, lused)) return false;
            if (pos == 0u && !items.empty()) {
                if (!propagate_first_key(path, leaf_depth, items[0].key)) return false;
            }
            if (!items.empty() && leaf_depth > 0u) {
                return try_merge_leaf(path, leaf_depth, lused);
            }
            return true;
        }

        // Empty non-root leaf: free leaf block and detach from parent.
        if (!free_block(leaf_blk)) return false;
        return remove_from_parent(path, leaf_depth - 1u);
    }

    // --- Stat Data (Inodes) ---

    bool read_inode(uint32_t dir_id, uint32_t objectid, Inode* out) {
        usr::Vec<uint8_t> raw;
        uint16_t ver = kKeyFmt36;
        if (!find_item(Key{dir_id, objectid, 0ULL, kTypeStatData}, raw, nullptr, &ver)) return false;

        Inode ino{};
        ino.dir_id = dir_id;
        ino.objectid = objectid;
        ino.sd_ver = ver;
        if (ver == kKeyFmt35 || raw.size() == kStatDataV1Size) {
            if (raw.size() < kStatDataV1Size) return false;
            ino.sd_ver = kKeyFmt35;
            ino.mode = rd_le16(raw.data() + kSd1Mode);
            ino.nlink = rd_le16(raw.data() + kSd1Nlink);
            ino.uid = rd_le16(raw.data() + kSd1Uid);
            ino.gid = rd_le16(raw.data() + kSd1Gid);
            ino.size = rd_le32(raw.data() + kSd1Size);
            ino.atime = rd_le32(raw.data() + kSd1Atime);
            ino.mtime = rd_le32(raw.data() + kSd1Mtime);
            ino.ctime = rd_le32(raw.data() + kSd1Ctime);
            ino.blocks = rd_le32(raw.data() + kSd1Blocks);
            ino.rdev = ino.blocks;
            ino.first_direct_byte = rd_le32(raw.data() + kSd1FirstDirect);
        } else {
            if (raw.size() < kStatDataV2Size) return false;
            ino.sd_ver = kKeyFmt36;
            ino.mode = rd_le16(raw.data() + kSd2Mode);
            ino.attrs = rd_le16(raw.data() + kSd2Attrs);
            ino.nlink = rd_le32(raw.data() + kSd2Nlink);
            ino.size = rd_le64(raw.data() + kSd2Size);
            ino.uid = rd_le32(raw.data() + kSd2Uid);
            ino.gid = rd_le32(raw.data() + kSd2Gid);
            ino.atime = rd_le32(raw.data() + kSd2Atime);
            ino.mtime = rd_le32(raw.data() + kSd2Mtime);
            ino.ctime = rd_le32(raw.data() + kSd2Ctime);
            ino.blocks = rd_le32(raw.data() + kSd2Blocks);
            ino.rdev = rd_le32(raw.data() + kSd2Rdev);
            ino.first_direct_byte = 0xFFFFFFFFu;
        }
        const uint16_t ft = ino.mode & 0170000u;
        ino.is_dir = ft == 0040000u;
        ino.is_symlink = ft == 0120000u;
        ino.is_fifo = ft == 0010000u;
        *out = ino;
        return true;
    }

    bool write_inode(const Inode& ino) {
        if (read_only) return false;
        const uint16_t ver = version == kVersion1 ? kKeyFmt35 : ino.sd_ver;
        const uint16_t ft = ino.mode & 0170000u;
        const bool is_dev = (ft == 0020000u || ft == 0060000u);
        if (ver == kKeyFmt35) {
            uint8_t raw[kStatDataV1Size]{};
            wr_le16(raw + kSd1Mode, ino.mode);
            wr_le16(raw + kSd1Nlink, static_cast<uint16_t>(ino.nlink > 0xFFFFu ? 0xFFFFu : ino.nlink));
            wr_le16(raw + kSd1Uid, static_cast<uint16_t>(ino.uid & 0xFFFFu));
            wr_le16(raw + kSd1Gid, static_cast<uint16_t>(ino.gid & 0xFFFFu));
            wr_le32(raw + kSd1Size, static_cast<uint32_t>(ino.size));
            wr_le32(raw + kSd1Atime, ino.atime);
            wr_le32(raw + kSd1Mtime, ino.mtime);
            wr_le32(raw + kSd1Ctime, ino.ctime);
            wr_le32(raw + kSd1Blocks, is_dev ? ino.rdev : ino.blocks);
            wr_le32(raw + kSd1FirstDirect, ino.first_direct_byte);
            return put_item(Key{ino.dir_id, ino.objectid, 0ULL, kTypeStatData}, kMaxUsInt, kKeyFmt35, raw, sizeof(raw));
        }
        uint8_t raw[kStatDataV2Size]{};
        wr_le16(raw + kSd2Mode, ino.mode);
        wr_le16(raw + kSd2Attrs, ino.attrs);
        wr_le32(raw + kSd2Nlink, ino.nlink);
        wr_le64(raw + kSd2Size, ino.size);
        wr_le32(raw + kSd2Uid, ino.uid);
        wr_le32(raw + kSd2Gid, ino.gid);
        wr_le32(raw + kSd2Atime, ino.atime);
        wr_le32(raw + kSd2Mtime, ino.mtime);
        wr_le32(raw + kSd2Ctime, ino.ctime);
        wr_le32(raw + kSd2Blocks, ino.blocks);
        wr_le32(raw + kSd2Rdev, ino.rdev);
        return put_item(Key{ino.dir_id, ino.objectid, 0ULL, kTypeStatData}, kMaxUsInt, kKeyFmt36, raw, sizeof(raw));
    }

    // --- Directory Items ---

    bool parse_dir_item(const uint8_t* data, uint16_t len, uint16_t count,
                        usr::Vec<DirEntry>& out, usr::Vec<char>& names) const {
        out.clear();
        names.clear();
        if (static_cast<size_t>(count) * kDeHeadSize > len) return false;
        if (!out.reserve(count + 1u)) return false;
        for (uint16_t i = 0u; i < count; ++i) {
            const uint8_t* deh = data + static_cast<size_t>(i) * kDeHeadSize;
            const uint16_t loc = rd_le16(deh + kDehLocation);
            const uint16_t end = (i == 0u) ? len : rd_le16(data + static_cast<size_t>(i - 1u) * kDeHeadSize + kDehLocation);
            if (loc > end || end > len) return false;
            size_t nlen = static_cast<size_t>(end - loc);
            while (nlen > 0u && data[loc + nlen - 1u] == '\0') --nlen;
            DirEntry e{};
            e.deh_offset = rd_le32(deh + kDehOffset);
            e.dir_id = rd_le32(deh + kDehDirId);
            e.objectid = rd_le32(deh + kDehObjectId);
            e.state = rd_le16(deh + kDehState);
            e.name_off = static_cast<uint32_t>(names.size());
            e.name_len = static_cast<uint16_t>(nlen);
            if (nlen > 0u && !names.append(reinterpret_cast<const char*>(data + loc), nlen)) return false;
            if (!out.push(e)) return false;
        }
        return true;
    }

    size_t packed_dir_item_size(const DirEntry* entries, size_t count) const {
        size_t sz = count * kDeHeadSize;
        for (size_t i = 0u; i < count; ++i) sz += name_slot_len(entries[i].name_len);
        return sz;
    }

    bool pack_dir_item(const DirEntry* entries, size_t count, const char* names, usr::Vec<uint8_t>& out) const {
        const size_t total = packed_dir_item_size(entries, count);
        if (total > max_leaf_item_bytes()) return false;
        out.clear();
        if (!out.resize(total)) return false;
        __builtin_memset(out.data(), 0, total);
        uint16_t loc = static_cast<uint16_t>(total);
        for (size_t i = 0u; i < count; ++i) {
            const size_t slot = name_slot_len(entries[i].name_len);
            loc = static_cast<uint16_t>(loc - slot);
            uint8_t* deh = out.data() + i * kDeHeadSize;
            wr_le32(deh + kDehOffset, entries[i].deh_offset);
            wr_le32(deh + kDehDirId, entries[i].dir_id);
            wr_le32(deh + kDehObjectId, entries[i].objectid);
            wr_le16(deh + kDehLocation, loc);
            wr_le16(deh + kDehState, entries[i].state);
            if (entries[i].name_len > 0u) {
                __builtin_memcpy(out.data() + loc, names + entries[i].name_off, entries[i].name_len);
            }
        }
        return true;
    }

    template <class Add>
    bool list_dir(const Inode& dir, Add&& add) {
        if (!dir.is_dir) return false;
        usr::Vec<DirEntry> ents;
        usr::Vec<char> names;
        return scan_items(Key{dir.dir_id, dir.objectid, 0ULL, kTypeDirentry},
                          Key{dir.dir_id, dir.objectid, ~0ULL >> 4, kTypeDirentry},
                          [&](const Key&, uint16_t cnt, uint16_t, const uint8_t* data, uint16_t len) {
                              if (!parse_dir_item(data, len, cnt, ents, names)) return false;
                              for (size_t i = 0u; i < ents.size(); ++i) {
                                  const DirEntry& e = ents[i];
                                  if ((e.state & kDehVisibleBit) == 0u) continue;
                                  const char* nm = names.data() + e.name_off;
                                  if (e.name_len == 1u && nm[0] == '.') continue;
                                  if (e.name_len == 2u && nm[0] == '.' && nm[1] == '.') continue;
                                  add(nm, e.name_len, e.dir_id, e.objectid);
                              }
                              return true;
                          });
    }

    bool dir_is_empty(const Inode& dir) {
        bool empty = true;
        return list_dir(dir, [&](const char*, size_t, uint32_t, uint32_t) { empty = false; }) && empty;
    }

    static bool same_name(const char* names, const DirEntry& e, const char* b, size_t blen) {
        return e.name_len == blen && (blen == 0u || __builtin_memcmp(names + e.name_off, b, blen) == 0);
    }

    bool dir_lookup(const Inode& dir, const char* name, size_t nlen,
                    uint32_t* target_dir_id, uint32_t* target_oid,
                    uint32_t* deh_off_out = nullptr, uint64_t* item_off_out = nullptr) {
        if (!dir.is_dir || nlen == 0u) return false;
        const uint32_t h = dir_name_hash(hash_code, name, nlen);
        const uint32_t h_max = (h == kDotOffset || h == kDotDotOffset) ? h : (h | kGenMask);

        bool found = false;
        usr::Vec<DirEntry> ents;
        usr::Vec<char> names;
        // A DIRENTRY item's key.offset is its smallest deh_offset, so an entry with hash h
        // could reside in an earlier DIRENTRY item whose key.offset <= h.
        (void)scan_items(Key{dir.dir_id, dir.objectid, 0ULL, kTypeDirentry},
                         Key{dir.dir_id, dir.objectid, h_max, kTypeDirentry},
                         [&](const Key& k, uint16_t cnt, uint16_t, const uint8_t* data, uint16_t len) {
                             if (!parse_dir_item(data, len, cnt, ents, names)) return false;
                             if (ents.empty()) return true;
                             if (ents.back().deh_offset < h) return true;
                             for (size_t i = 0u; i < ents.size(); ++i) {
                                 const DirEntry& e = ents[i];
                                 if (e.deh_offset > h_max) return false;
                                 if (e.deh_offset < h) continue;
                                 if ((e.state & kDehVisibleBit) == 0u) continue;
                                 if (same_name(names.data(), e, name, nlen)) {
                                     if (target_dir_id) *target_dir_id = e.dir_id;
                                     if (target_oid) *target_oid = e.objectid;
                                     if (deh_off_out) *deh_off_out = e.deh_offset;
                                     if (item_off_out) *item_off_out = k.offset;
                                     found = true;
                                     return false;
                                 }
                             }
                             return true;
                         });
        return found;
    }

    bool lookup(const Inode& dir, const char* name, size_t nlen, Inode* out) {
        uint32_t td = 0u, to = 0u;
        if (!dir_lookup(dir, name, nlen, &td, &to)) return false;
        if (td == 0u && to == kRootParentDirId) {
            *out = root_inode;
            return true;
        }
        return read_inode(td, to, out);
    }

    bool resolve_path(const char* rel, size_t rlen, Inode* out) {
        Inode cur = root_inode;
        size_t p = 0u;
        while (p < rlen) {
            while (p < rlen && rel[p] == '/') ++p;
            if (p >= rlen) break;
            const size_t start = p;
            while (p < rlen && rel[p] != '/') ++p;
            const size_t clen = p - start;
            if (clen == 1u && rel[start] == '.') continue;
            if (!cur.is_dir) return false;
            Inode next{};
            if (!lookup(cur, rel + start, clen, &next)) return false;
            cur = next;
        }
        *out = cur;
        return true;
    }

    bool is_within(const Inode& n, const Inode& dir) {
        Inode cur = n;
        for (uint32_t hops = 0u; hops < 1024u; ++hops) {
            if (cur.dir_id == dir.dir_id && cur.objectid == dir.objectid) return true;
            if (cur.dir_id == kRootParentDirId && cur.objectid == kRootObjectId) return false;
            Inode parent{};
            if (!lookup(cur, "..", 2u, &parent)) return false;
            if (parent.dir_id == cur.dir_id && parent.objectid == cur.objectid) return false;
            cur = parent;
        }
        return false;
    }

    bool add_dir_entry(Inode& dir, const char* name, size_t nlen, uint32_t target_dir_id, uint32_t target_oid) {
        if (read_only || !dir.is_dir || nlen == 0u || nlen > 255u) return false;
        const uint32_t h = dir_name_hash(hash_code, name, nlen);
        const uint32_t h_max = h | kGenMask;

        uint8_t used_gen[16]{};
        bool dup = false;
        uint64_t target_item_off = 0ULL;
        bool have_target = false;
        usr::Vec<DirEntry> target_ents;
        usr::Vec<char> target_names;
        uint16_t target_old_len = 0u;

        usr::Vec<DirEntry> tmp;
        usr::Vec<char> tmp_names;
        if (!scan_items(Key{dir.dir_id, dir.objectid, 0ULL, kTypeDirentry},
                        Key{dir.dir_id, dir.objectid, ~0ULL >> 4, kTypeDirentry},
                        [&](const Key& k, uint16_t cnt, uint16_t, const uint8_t* data, uint16_t len) {
                            if (!parse_dir_item(data, len, cnt, tmp, tmp_names)) return false;
                            if (!have_target || k.offset <= h_max) {
                                target_item_off = k.offset;
                                target_old_len = len;
                                target_ents.clear();
                                target_names.clear();
                                if (!target_ents.append(tmp.data(), tmp.size()) ||
                                    !target_names.append(tmp_names.data(), tmp_names.size())) return false;
                                have_target = true;
                            }
                            for (size_t i = 0u; i < tmp.size(); ++i) {
                                const DirEntry& e = tmp[i];
                                if (e.deh_offset >= h && e.deh_offset <= h_max) {
                                    if ((e.state & kDehVisibleBit) != 0u && same_name(tmp_names.data(), e, name, nlen)) {
                                        dup = true;
                                        return false;
                                    }
                                    const uint32_t g = e.deh_offset & kGenMask;
                                    used_gen[g >> 3] |= static_cast<uint8_t>(1u << (g & 7u));
                                }
                            }
                            return k.offset <= h_max;
                        })) {
            return false;
        }
        if (dup || !have_target) return false;

        uint32_t gen = 0u;
        while (gen < 128u && (used_gen[gen >> 3] & (1u << (gen & 7u))) != 0u) ++gen;
        if (gen >= 128u) return false;
        const uint32_t deh_off = h | gen;

        DirEntry ne{};
        ne.deh_offset = deh_off;
        ne.dir_id = target_dir_id;
        ne.objectid = target_oid;
        ne.state = kDehVisibleBit;
        ne.name_off = static_cast<uint32_t>(target_names.size());
        ne.name_len = static_cast<uint16_t>(nlen);
        if (!target_names.append(name, nlen)) return false;

        size_t ins = 0u;
        while (ins < target_ents.size() && target_ents[ins].deh_offset < deh_off) ++ins;
        if (!target_ents.push(DirEntry{})) return false;
        for (size_t i = target_ents.size() - 1u; i > ins; --i) target_ents[i] = target_ents[i - 1u];
        target_ents[ins] = ne;

        const size_t new_sz = packed_dir_item_size(target_ents.data(), target_ents.size());
        usr::Vec<uint8_t> body;
        if (new_sz <= max_dir_item_bytes()) {
            if (!pack_dir_item(target_ents.data(), target_ents.size(), target_names.data(), body)) return false;
            const uint64_t new_off = target_ents[0].deh_offset;
            if (new_off != target_item_off && !del_item(Key{dir.dir_id, dir.objectid, target_item_off, kTypeDirentry})) return false;
            if (!put_item(Key{dir.dir_id, dir.objectid, new_off, kTypeDirentry},
                          static_cast<uint16_t>(target_ents.size()), key_fmt, body.data(), body.size())) {
                return false;
            }
        } else {
            const size_t mid = target_ents.size() / 2u;
            usr::Vec<uint8_t> lbody, rbody;
            if (!pack_dir_item(target_ents.data(), mid, target_names.data(), lbody) ||
                !pack_dir_item(target_ents.data() + mid, target_ents.size() - mid, target_names.data(), rbody)) {
                return false;
            }
            const uint64_t loff = target_ents[0].deh_offset;
            const uint64_t roff = target_ents[mid].deh_offset;
            if (loff != target_item_off && !del_item(Key{dir.dir_id, dir.objectid, target_item_off, kTypeDirentry})) return false;
            if (!put_item(Key{dir.dir_id, dir.objectid, loff, kTypeDirentry},
                          static_cast<uint16_t>(mid), key_fmt, lbody.data(), lbody.size()) ||
                !put_item(Key{dir.dir_id, dir.objectid, roff, kTypeDirentry},
                          static_cast<uint16_t>(target_ents.size() - mid), key_fmt, rbody.data(), rbody.size())) {
                return false;
            }
        }

        const uint64_t delta = static_cast<uint64_t>(new_sz - target_old_len);
        dir.size += delta;
        dir.blocks = static_cast<uint32_t>((dir.size + 511ULL) / 512ULL);
        dir.mtime = dir.ctime = now_sec();
        return write_inode(dir);
    }

    // Coalesces an underfull DIRENTRY item with an adjacent DIRENTRY item of the same directory.
    bool try_coalesce_dir_item(const Inode& dir, uint64_t item_off, size_t cur_len) {
        if (cur_len >= max_dir_item_bytes() / 4u) return true;
        usr::Vec<uint64_t> offs;
        usr::Vec<uint16_t> lens;
        if (!scan_items(Key{dir.dir_id, dir.objectid, 0ULL, kTypeDirentry},
                        Key{dir.dir_id, dir.objectid, ~0ULL >> 4, kTypeDirentry},
                        [&](const Key& k, uint16_t, uint16_t, const uint8_t*, uint16_t len) {
                            return offs.push(k.offset) && lens.push(len);
                        })) {
            return false;
        }
        if (offs.size() < 2u) return true;
        size_t idx = offs.size();
        for (size_t i = 0u; i < offs.size(); ++i) {
            if (offs[i] == item_off) { idx = i; break; }
        }
        if (idx >= offs.size()) return true;

        size_t left_i = offs.size(), right_i = offs.size();
        const size_t limit = (max_dir_item_bytes() * 3u) / 4u;
        if (idx > 0u && static_cast<size_t>(lens[idx - 1u]) + lens[idx] <= limit) {
            left_i = idx - 1u; right_i = idx;
        } else if (idx + 1u < offs.size() && static_cast<size_t>(lens[idx]) + lens[idx + 1u] <= limit) {
            left_i = idx; right_i = idx + 1u;
        } else {
            return true;
        }

        const Key lkey{dir.dir_id, dir.objectid, offs[left_i], kTypeDirentry};
        const Key rkey{dir.dir_id, dir.objectid, offs[right_i], kTypeDirentry};
        usr::Vec<uint8_t> lraw, rraw;
        uint16_t lcnt = 0u, rcnt = 0u, lver = key_fmt, rver = key_fmt;
        if (!find_item(lkey, lraw, &lcnt, &lver) || !find_item(rkey, rraw, &rcnt, &rver)) return false;

        usr::Vec<DirEntry> lents, rents;
        usr::Vec<char> lnames, rnames;
        if (!parse_dir_item(lraw.data(), static_cast<uint16_t>(lraw.size()), lcnt, lents, lnames) ||
            !parse_dir_item(rraw.data(), static_cast<uint16_t>(rraw.size()), rcnt, rents, rnames)) {
            return false;
        }
        const uint32_t base = static_cast<uint32_t>(lnames.size());
        if (!rnames.empty() && !lnames.append(rnames.data(), rnames.size())) return false;
        for (size_t i = 0u; i < rents.size(); ++i) {
            DirEntry e = rents[i];
            e.name_off += base;
            if (!lents.push(e)) return false;
        }
        usr::Vec<uint8_t> merged;
        if (!pack_dir_item(lents.data(), lents.size(), lnames.data(), merged)) return true;
        if (!del_item(rkey)) return false;
        return put_item(lkey, static_cast<uint16_t>(lents.size()), lver, merged.data(), merged.size());
    }

    bool remove_dir_entry(Inode& dir, const char* name, size_t nlen) {
        if (read_only || !dir.is_dir || nlen == 0u) return false;
        uint32_t deh_off = 0u;
        uint64_t item_off = 0ULL;
        if (!dir_lookup(dir, name, nlen, nullptr, nullptr, &deh_off, &item_off)) return false;

        usr::Vec<uint8_t> raw;
        uint16_t cnt = 0u, ver = key_fmt;
        const Key ikey{dir.dir_id, dir.objectid, item_off, kTypeDirentry};
        if (!find_item(ikey, raw, &cnt, &ver)) return false;
        const size_t old_len = raw.size();

        usr::Vec<DirEntry> ents;
        usr::Vec<char> names;
        if (!parse_dir_item(raw.data(), static_cast<uint16_t>(raw.size()), cnt, ents, names)) return false;
        size_t pos = 0u;
        while (pos < ents.size() && !(ents[pos].deh_offset == deh_off && same_name(names.data(), ents[pos], name, nlen))) ++pos;
        if (pos >= ents.size()) return false;

        for (size_t i = pos; i + 1u < ents.size(); ++i) ents[i] = ents[i + 1u];
        ents.pop();

        size_t new_len = 0u;
        uint64_t kept_off = 0ULL;
        bool kept = false;
        if (ents.empty()) {
            if (!del_item(ikey)) return false;
        } else {
            usr::Vec<uint8_t> body;
            if (!pack_dir_item(ents.data(), ents.size(), names.data(), body)) return false;
            new_len = body.size();
            const uint64_t new_off = ents[0].deh_offset;
            if (new_off != item_off && !del_item(ikey)) return false;
            if (!put_item(Key{dir.dir_id, dir.objectid, new_off, kTypeDirentry},
                          static_cast<uint16_t>(ents.size()), ver, body.data(), body.size())) {
                return false;
            }
            kept_off = new_off;
            kept = true;
        }

        const uint64_t shrink = old_len >= new_len ? static_cast<uint64_t>(old_len - new_len) : 0ULL;
        dir.size = dir.size >= shrink ? (dir.size - shrink) : 0ULL;
        dir.blocks = static_cast<uint32_t>((dir.size + 511ULL) / 512ULL);
        dir.mtime = dir.ctime = now_sec();
        if (!write_inode(dir)) return false;
        if (kept) return try_coalesce_dir_item(dir, kept_off, new_len);
        return true;
    }

    bool update_dotdot(Inode& dir, uint32_t new_parent_dir_id, uint32_t new_parent_oid) {
        uint64_t item_off = 0ULL;
        if (!dir_lookup(dir, "..", 2u, nullptr, nullptr, nullptr, &item_off)) return false;
        usr::Vec<uint8_t> raw;
        uint16_t cnt = 0u, ver = key_fmt;
        const Key ikey{dir.dir_id, dir.objectid, item_off, kTypeDirentry};
        if (!find_item(ikey, raw, &cnt, &ver)) return false;
        usr::Vec<DirEntry> ents;
        usr::Vec<char> names;
        if (!parse_dir_item(raw.data(), static_cast<uint16_t>(raw.size()), cnt, ents, names)) return false;
        for (size_t i = 0u; i < ents.size(); ++i) {
            if (ents[i].deh_offset == kDotDotOffset) {
                ents[i].dir_id = new_parent_dir_id;
                ents[i].objectid = new_parent_oid;
                usr::Vec<uint8_t> body;
                if (!pack_dir_item(ents.data(), ents.size(), names.data(), body)) return false;
                return put_item(ikey, static_cast<uint16_t>(ents.size()), ver, body.data(), body.size());
            }
        }
        return false;
    }

    // --- File Data Read / Write / Truncate ---

    bool read_file(const Inode& ino, uint64_t file_off, uint8_t* dst, size_t len, size_t* got_out) {
        *got_out = 0u;
        if (file_off >= ino.size || len == 0u) return true;
        size_t want = len;
        if (want > ino.size - file_off) want = static_cast<size_t>(ino.size - file_off);
        __builtin_memset(dst, 0, want);

        const uint64_t req_end = file_off + want;
        usr::Vec<uint8_t> blk_tmp;
        bool io_err = false;

        if (!scan_items(Key{ino.dir_id, ino.objectid, 1ULL, kTypeIndirect},
                        Key{ino.dir_id, ino.objectid, req_end, kTypeDirect},
                        [&](const Key& k, uint16_t, uint16_t, const uint8_t* data, uint16_t ilen) {
                            if (k.offset == 0ULL) return true;
                            const uint64_t item_start = k.offset - 1ULL;
                            if (k.type == kTypeDirect) {
                                const uint64_t item_end = item_start + ilen;
                                const uint64_t ov_s = file_off > item_start ? file_off : item_start;
                                const uint64_t ov_e = req_end < item_end ? req_end : item_end;
                                if (ov_s < ov_e) {
                                    __builtin_memcpy(dst + (ov_s - file_off), data + (ov_s - item_start), static_cast<size_t>(ov_e - ov_s));
                                }
                            } else if (k.type == kTypeIndirect) {
                                const size_t nptrs = ilen / 4u;
                                const uint64_t item_end = item_start + static_cast<uint64_t>(nptrs) * blocksize;
                                if (item_end <= file_off) return true;
                                if (item_start >= req_end) return false;
                                if (blk_tmp.size() != blocksize && !blk_tmp.resize(blocksize)) {
                                    io_err = true;
                                    return false;
                                }
                                size_t first_b = file_off > item_start ? static_cast<size_t>((file_off - item_start) / blocksize) : 0u;
                                for (size_t b = first_b; b < nptrs; ++b) {
                                    const uint64_t bstart = item_start + static_cast<uint64_t>(b) * blocksize;
                                    if (bstart >= req_end) break;
                                    const uint32_t blk_nr = rd_le32(data + b * 4u);
                                    if (blk_nr == 0u) continue;
                                    const uint64_t ov_s = file_off > bstart ? file_off : bstart;
                                    const uint64_t ov_e = req_end < bstart + blocksize ? req_end : bstart + blocksize;
                                    if (!read_block(blk_nr, blk_tmp.data())) {
                                        io_err = true;
                                        return false;
                                    }
                                    __builtin_memcpy(dst + (ov_s - file_off), blk_tmp.data() + (ov_s - bstart), static_cast<size_t>(ov_e - ov_s));
                                }
                            }
                            return true;
                        })) {
            return false;
        }
        if (io_err) return false;
        *got_out = want;
        return true;
    }

    struct IndirectRun {
        Key key{};
        uint16_t ver = kKeyFmt36;
        uint32_t ptr_off = 0;
        uint32_t ptr_len = 0;
    };

    bool collect_file_items(const Inode& ino, usr::Vec<IndirectRun>& indirects,
                            usr::Vec<uint32_t>& ptr_arena, usr::Vec<Key>& directs) {
        indirects.clear();
        ptr_arena.clear();
        directs.clear();
        return scan_items(Key{ino.dir_id, ino.objectid, 1ULL, kTypeIndirect},
                          Key{ino.dir_id, ino.objectid, ~0ULL >> 4, kTypeDirect},
                          [&](const Key& k, uint16_t, uint16_t ver, const uint8_t* data, uint16_t ilen) {
                              if (k.type == kTypeDirect) {
                                  return directs.push(k);
                              }
                              if (k.type == kTypeIndirect) {
                                  IndirectRun r{};
                                  r.key = k;
                                  r.ver = ver;
                                  r.ptr_off = static_cast<uint32_t>(ptr_arena.size());
                                  const size_t n = ilen / 4u;
                                  r.ptr_len = static_cast<uint32_t>(n);
                                  for (size_t i = 0u; i < n; ++i) {
                                      if (!ptr_arena.push(rd_le32(data + i * 4u))) return false;
                                  }
                                  return indirects.push(r);
                              }
                              return true;
                          });
    }

    bool write_indirect_run(const IndirectRun& r, const uint32_t* ptrs) {
        usr::Vec<uint8_t> raw;
        if (!raw.resize(static_cast<size_t>(r.ptr_len) * 4u)) return false;
        for (size_t i = 0u; i < r.ptr_len; ++i) wr_le32(raw.data() + i * 4u, ptrs[i]);
        return put_item(r.key, kMaxUsInt, r.ver, raw.data(), raw.size());
    }

    bool set_indirect_block(Inode& ino, usr::Vec<IndirectRun>& indirects, usr::Vec<uint32_t>& ptr_arena,
                            uint64_t blk_idx, uint32_t new_blk) {
        const size_t max_p = max_indirect_ptrs();

        // Check existing indirect runs.
        for (size_t i = 0u; i < indirects.size(); ++i) {
            const uint64_t rblk = (indirects[i].key.offset - 1ULL) / blocksize;
            const uint64_t rend = rblk + indirects[i].ptr_len;
            if (blk_idx >= rblk && blk_idx < rend) {
                ptr_arena[indirects[i].ptr_off + static_cast<size_t>(blk_idx - rblk)] = new_blk;
                return write_indirect_run(indirects[i], ptr_arena.data() + indirects[i].ptr_off);
            }
        }

        // ReiserFS requires INDIRECT items to cover [0 .. blk_idx] contiguously without offset gaps
        // (sparse holes are encoded as 0u entries inside INDIRECT items).
        uint64_t cur_end = 0ULL;
        if (!indirects.empty()) {
            const IndirectRun& last = indirects.back();
            cur_end = (last.key.offset - 1ULL) / blocksize + last.ptr_len;
        }

        // Extend the trailing run up to min(blk_idx + 1, last_start + max_p) if any.
        if (!indirects.empty() && blk_idx >= cur_end) {
            IndirectRun& last = indirects.back();
            const uint64_t rblk = (last.key.offset - 1ULL) / blocksize;
            if (last.ptr_len < max_p) {
                const uint64_t target_end = blk_idx + 1ULL;
                const uint64_t lim = rblk + max_p;
                const uint64_t new_end = target_end < lim ? target_end : lim;
                const size_t need = static_cast<size_t>(new_end - rblk);
                const uint32_t new_off = static_cast<uint32_t>(ptr_arena.size());
                for (uint32_t j = 0u; j < last.ptr_len; ++j) {
                    const uint32_t v = ptr_arena[last.ptr_off + j];
                    if (!ptr_arena.push(v)) return false;
                }
                while (ptr_arena.size() - new_off < need) {
                    if (!ptr_arena.push(0u)) return false;
                }
                if (blk_idx < new_end) ptr_arena[new_off + static_cast<size_t>(blk_idx - rblk)] = new_blk;
                last.ptr_off = new_off;
                last.ptr_len = static_cast<uint32_t>(need);
                if (!write_indirect_run(last, ptr_arena.data() + last.ptr_off)) return false;
                cur_end = new_end;
                if (blk_idx < cur_end) return true;
            }
        }

        // Create contiguous INDIRECT items covering [cur_end .. blk_idx].
        while (cur_end <= blk_idx) {
            const uint64_t rem = blk_idx - cur_end + 1ULL;
            const size_t take = rem > max_p ? max_p : static_cast<size_t>(rem);
            IndirectRun nr{};
            nr.key = Key{ino.dir_id, ino.objectid, cur_end * blocksize + 1ULL, kTypeIndirect};
            nr.ver = key_fmt;
            nr.ptr_off = static_cast<uint32_t>(ptr_arena.size());
            nr.ptr_len = static_cast<uint32_t>(take);
            for (size_t j = 0u; j < take; ++j) {
                if (!ptr_arena.push(0u)) return false;
            }
            if (cur_end + take > blk_idx) {
                ptr_arena[nr.ptr_off + static_cast<size_t>(blk_idx - cur_end)] = new_blk;
            }
            if (!write_indirect_run(nr, ptr_arena.data() + nr.ptr_off)) return false;
            if (!indirects.push(nr)) return false;
            cur_end += take;
        }
        return true;
    }

    uint32_t get_indirect_block(const usr::Vec<IndirectRun>& indirects, const usr::Vec<uint32_t>& ptr_arena, uint64_t blk_idx) const {
        for (size_t i = 0u; i < indirects.size(); ++i) {
            const uint64_t rblk = (indirects[i].key.offset - 1ULL) / blocksize;
            if (blk_idx >= rblk && blk_idx < rblk + indirects[i].ptr_len) {
                return ptr_arena[indirects[i].ptr_off + static_cast<size_t>(blk_idx - rblk)];
            }
        }
        return 0u;
    }

    // Converts all DIRECT (tail-packed) items of an inode into full INDIRECT blocks.
    bool unpack_direct_items(Inode& ino, usr::Vec<IndirectRun>& indirects, usr::Vec<uint32_t>& ptr_arena, usr::Vec<Key>& directs) {
        if (directs.empty()) return true;
        usr::Vec<uint8_t> raw, blk_buf;
        if (!blk_buf.resize(blocksize)) return false;

        for (size_t di = 0u; di < directs.size(); ++di) {
            const Key dk = directs[di];
            if (!find_item(dk, raw)) return false;
            const uint64_t dstart = dk.offset - 1ULL;
            size_t done = 0u;
            while (done < raw.size()) {
                const uint64_t cur = dstart + done;
                const uint64_t blk_idx = cur / blocksize;
                const size_t in_blk = static_cast<size_t>(cur % blocksize);
                size_t take = blocksize - in_blk;
                if (take > raw.size() - done) take = raw.size() - done;

                uint32_t blk_nr = get_indirect_block(indirects, ptr_arena, blk_idx);
                if (blk_nr == 0u) {
                    if (!alloc_block(&blk_nr, true)) return false;
                    __builtin_memset(blk_buf.data(), 0, blocksize);
                    __builtin_memcpy(blk_buf.data() + in_blk, raw.data() + done, take);
                    if (!write_block(blk_nr, blk_buf.data())) return false;
                    if (!set_indirect_block(ino, indirects, ptr_arena, blk_idx, blk_nr)) return false;
                    ino.blocks += blocksize / 512u;
                } else {
                    if (!read_block(blk_nr, blk_buf.data())) return false;
                    __builtin_memcpy(blk_buf.data() + in_blk, raw.data() + done, take);
                    if (!write_block(blk_nr, blk_buf.data())) return false;
                }
                done += take;
            }
            if (!del_item(dk)) return false;
        }
        directs.clear();
        return true;
    }

    bool write_file(Inode& ino, uint64_t file_off, const uint8_t* src, size_t len, size_t* written_out) {
        *written_out = 0u;
        if (read_only || ino.is_dir) return false;
        if (len == 0u) return true;

        const uint64_t end_off = file_off + len;
        const uint64_t new_size = end_off > ino.size ? end_off : ino.size;
        if (version == kVersion1 && new_size > 0x7FFFFFFFULL) return false;

        usr::Vec<IndirectRun> indirects;
        usr::Vec<uint32_t> ptr_arena;
        usr::Vec<Key> directs;
        if (!collect_file_items(ino, indirects, ptr_arena, directs)) return false;

        // Fast path: tail-packed inline DIRECT item for small files!
        if (indirects.empty() && new_size <= max_direct_bytes() &&
            (directs.empty() || (directs.size() == 1u && directs[0].offset == 1ULL))) {
            usr::Vec<uint8_t> buf;
            if (!buf.resize(static_cast<size_t>(new_size))) return false;
            __builtin_memset(buf.data(), 0, buf.size());
            if (!directs.empty()) {
                usr::Vec<uint8_t> old;
                if (!find_item(directs[0], old)) return false;
                const size_t copy = old.size() < buf.size() ? old.size() : buf.size();
                if (copy > 0u) __builtin_memcpy(buf.data(), old.data(), copy);
            }
            __builtin_memcpy(buf.data() + file_off, src, len);
            if (!put_item(Key{ino.dir_id, ino.objectid, 1ULL, kTypeDirect},
                          kMaxUsInt, key_fmt, buf.data(), buf.size())) {
                return false;
            }
            ino.size = new_size;
            ino.blocks = new_size > 0u ? (blocksize / 512u) : 0u;
            ino.first_direct_byte = new_size > 0u ? 1u : 0xFFFFFFFFu;
            ino.mtime = ino.ctime = now_sec();
            if (!write_inode(ino)) return false;
            *written_out = len;
            return true;
        }

        // Unpack any existing DIRECT items into INDIRECT blocks.
        if (!directs.empty()) {
            uint32_t allocated_blks = 0u;
            for (size_t i = 0u; i < indirects.size(); ++i) {
                for (uint32_t j = 0u; j < indirects[i].ptr_len; ++j) {
                    if (ptr_arena[indirects[i].ptr_off + j] != 0u) ++allocated_blks;
                }
            }
            ino.blocks = allocated_blks * (blocksize / 512u);
            if (!unpack_direct_items(ino, indirects, ptr_arena, directs)) return false;
        }

        usr::Vec<uint8_t> blk_buf;
        if (!blk_buf.resize(blocksize)) return false;

        size_t done = 0u;
        while (done < len) {
            if (!maybe_flush_pressure()) return false;
            const uint64_t cur = file_off + done;
            const uint64_t blk_idx = cur / blocksize;
            const size_t in_blk = static_cast<size_t>(cur % blocksize);
            size_t take = blocksize - in_blk;
            if (take > len - done) take = len - done;

            uint32_t blk_nr = get_indirect_block(indirects, ptr_arena, blk_idx);
            if (blk_nr == 0u) {
                if (!alloc_block(&blk_nr, true)) return false;
                if (in_blk == 0u && take == blocksize) {
                    if (!write_block(blk_nr, src + done)) return false;
                } else {
                    __builtin_memset(blk_buf.data(), 0, blocksize);
                    __builtin_memcpy(blk_buf.data() + in_blk, src + done, take);
                    if (!write_block(blk_nr, blk_buf.data())) return false;
                }
                if (!set_indirect_block(ino, indirects, ptr_arena, blk_idx, blk_nr)) return false;
                ino.blocks += blocksize / 512u;
            } else {
                if (in_blk == 0u && take == blocksize) {
                    if (!write_block(blk_nr, src + done)) return false;
                } else {
                    if (!read_block(blk_nr, blk_buf.data())) return false;
                    __builtin_memcpy(blk_buf.data() + in_blk, src + done, take);
                    if (!write_block(blk_nr, blk_buf.data())) return false;
                }
            }
            done += take;
        }

        ino.size = new_size;
        ino.first_direct_byte = 0xFFFFFFFFu;
        ino.mtime = ino.ctime = now_sec();
        if (!write_inode(ino)) return false;
        *written_out = len;
        return true;
    }

    // Packs a small file or a large file's trailing partial block (<= blocksize/2) into an inline DIRECT tail item.
    bool pack_tail(Inode& ino) {
        if (read_only || ino.is_dir || ino.is_symlink || ino.is_fifo || ino.size == 0u) return true;
        usr::Vec<IndirectRun> indirects;
        usr::Vec<uint32_t> ptr_arena;
        usr::Vec<Key> directs;
        if (!collect_file_items(ino, indirects, ptr_arena, directs)) return false;
        if (indirects.empty()) return true;

        // Case 1: entire file fits in a single inline DIRECT item (e.g. after shrink).
        if (ino.size <= max_direct_bytes()) {
            usr::Vec<uint8_t> data;
            size_t got = 0u;
            if (!data.resize(static_cast<size_t>(ino.size)) ||
                !read_file(ino, 0ULL, data.data(), data.size(), &got) || got != data.size()) {
                return false;
            }
            for (size_t i = 0u; i < indirects.size(); ++i) {
                for (uint32_t j = 0u; j < indirects[i].ptr_len; ++j) {
                    const uint32_t b = ptr_arena[indirects[i].ptr_off + j];
                    if (b != 0u && !free_block(b)) return false;
                }
                if (!del_item(indirects[i].key)) return false;
            }
            for (size_t i = 0u; i < directs.size(); ++i) {
                if (!del_item(directs[i])) return false;
            }
            if (!put_item(Key{ino.dir_id, ino.objectid, 1ULL, kTypeDirect},
                          kMaxUsInt, key_fmt, data.data(), data.size())) {
                return false;
            }
            ino.blocks = blocksize / 512u;
            ino.first_direct_byte = 1u;
            return write_inode(ino);
        }

        // Case 2: large file with a partial trailing block <= max_direct_bytes().
        const size_t tail_len = static_cast<size_t>(ino.size % blocksize);
        if (tail_len == 0u || tail_len > max_direct_bytes() || !directs.empty()) return true;
        const uint64_t tail_blk_idx = ino.size / blocksize;
        const uint32_t tail_blk_nr = get_indirect_block(indirects, ptr_arena, tail_blk_idx);
        if (tail_blk_nr == 0u) return true; // trailing hole stays sparse

        usr::Vec<uint8_t> blk_buf;
        if (!blk_buf.resize(blocksize) || !read_block(tail_blk_nr, blk_buf.data())) return false;

        // Detach trailing block from its INDIRECT run.
        for (size_t i = 0u; i < indirects.size(); ++i) {
            IndirectRun& r = indirects[i];
            const uint64_t rblk = (r.key.offset - 1ULL) / blocksize;
            if (tail_blk_idx < rblk || tail_blk_idx >= rblk + r.ptr_len) continue;
            const uint32_t idx = static_cast<uint32_t>(tail_blk_idx - rblk);
            ptr_arena[r.ptr_off + idx] = 0u;
            while (r.ptr_len > 0u && ptr_arena[r.ptr_off + r.ptr_len - 1u] == 0u) --r.ptr_len;
            if (r.ptr_len == 0u) {
                if (!del_item(r.key)) return false;
            } else {
                if (!write_indirect_run(r, ptr_arena.data() + r.ptr_off)) return false;
            }
            break;
        }
        if (!free_block(tail_blk_nr)) return false;

        const uint64_t tail_off = tail_blk_idx * blocksize + 1ULL;
        if (!put_item(Key{ino.dir_id, ino.objectid, tail_off, kTypeDirect},
                      kMaxUsInt, key_fmt, blk_buf.data(), tail_len)) {
            return false;
        }
        // In ReiserFS, a DIRECT tail item still counts as one full filesystem block (blocksize / 512 sectors) in sd_blocks.
        ino.first_direct_byte = tail_off <= 0xFFFFFFFFULL ? static_cast<uint32_t>(tail_off) : 0xFFFFFFFFu;
        return write_inode(ino);
    }

    bool truncate_file(Inode& ino, uint64_t new_size) {
        if (read_only || ino.is_dir) return false;
        if (version == kVersion1 && new_size > 0x7FFFFFFFULL) return false;

        const bool shrinking = (new_size < ino.size);
        usr::Vec<IndirectRun> indirects;
        usr::Vec<uint32_t> ptr_arena;
        usr::Vec<Key> directs;
        if (!collect_file_items(ino, indirects, ptr_arena, directs)) return false;

        if (shrinking) {
            for (size_t i = 0u; i < directs.size(); ++i) {
                const Key dk = directs[i];
                const uint64_t dstart = dk.offset - 1ULL;
                if (dstart >= new_size) {
                    if (!del_item(dk)) return false;
                } else {
                    usr::Vec<uint8_t> raw;
                    if (!find_item(dk, raw)) return false;
                    if (dstart + raw.size() > new_size) {
                        const size_t keep = static_cast<size_t>(new_size - dstart);
                        if (!put_item(dk, kMaxUsInt, key_fmt, raw.data(), keep)) return false;
                    }
                }
            }

            const uint64_t keep_blks = (new_size + blocksize - 1u) / blocksize;
            const size_t tail_rem = static_cast<size_t>(new_size % blocksize);
            usr::Vec<uint8_t> blk_buf;
            if (tail_rem != 0u && !blk_buf.resize(blocksize)) return false;

            uint32_t kept_alloc = 0u;
            for (size_t i = 0u; i < indirects.size(); ++i) {
                IndirectRun& r = indirects[i];
                const uint64_t rblk = (r.key.offset - 1ULL) / blocksize;
                if (rblk >= keep_blks) {
                    for (uint32_t j = 0u; j < r.ptr_len; ++j) {
                        const uint32_t b = ptr_arena[r.ptr_off + j];
                        if (b != 0u && !free_block(b)) return false;
                    }
                    if (!del_item(r.key)) return false;
                    continue;
                }
                const uint32_t keep_n = (rblk + r.ptr_len > keep_blks)
                    ? static_cast<uint32_t>(keep_blks - rblk) : r.ptr_len;
                for (uint32_t j = keep_n; j < r.ptr_len; ++j) {
                    const uint32_t b = ptr_arena[r.ptr_off + j];
                    if (b != 0u && !free_block(b)) return false;
                }
                if (tail_rem != 0u && keep_blks > 0u) {
                    const uint64_t last_blk_idx = keep_blks - 1u;
                    if (last_blk_idx >= rblk && last_blk_idx < rblk + keep_n) {
                        const uint32_t bnr = ptr_arena[r.ptr_off + static_cast<size_t>(last_blk_idx - rblk)];
                        if (bnr != 0u) {
                            if (!read_block(bnr, blk_buf.data())) return false;
                            __builtin_memset(blk_buf.data() + tail_rem, 0, blocksize - tail_rem);
                            if (!write_block(bnr, blk_buf.data())) return false;
                        }
                    }
                }
                if (keep_n < r.ptr_len) {
                    r.ptr_len = keep_n;
                    if (!write_indirect_run(r, ptr_arena.data() + r.ptr_off)) return false;
                }
                for (uint32_t j = 0u; j < r.ptr_len; ++j) {
                    if (ptr_arena[r.ptr_off + j] != 0u) ++kept_alloc;
                }
            }
            bool has_direct = false;
            for (size_t i = 0u; i < directs.size(); ++i) {
                if (directs[i].offset - 1ULL < new_size) has_direct = true;
            }
            ino.blocks = (kept_alloc + (has_direct ? 1u : 0u)) * (blocksize / 512u);
        } else if (new_size > ino.size) {
            if (indirects.empty() && new_size <= max_direct_bytes() &&
                (directs.empty() || (directs.size() == 1u && directs[0].offset == 1ULL))) {
                usr::Vec<uint8_t> buf;
                if (!buf.resize(static_cast<size_t>(new_size))) return false;
                __builtin_memset(buf.data(), 0, buf.size());
                if (!directs.empty()) {
                    usr::Vec<uint8_t> old;
                    if (!find_item(directs[0], old)) return false;
                    const size_t copy = old.size() < buf.size() ? old.size() : buf.size();
                    if (copy > 0u) __builtin_memcpy(buf.data(), old.data(), copy);
                }
                if (!put_item(Key{ino.dir_id, ino.objectid, 1ULL, kTypeDirect},
                              kMaxUsInt, key_fmt, buf.data(), buf.size())) return false;
                ino.blocks = blocksize / 512u;
                ino.first_direct_byte = 1u;
            } else if (!directs.empty()) {
                uint32_t allocated_blks = 0u;
                for (size_t i = 0u; i < indirects.size(); ++i) {
                    for (uint32_t j = 0u; j < indirects[i].ptr_len; ++j) {
                        if (ptr_arena[indirects[i].ptr_off + j] != 0u) ++allocated_blks;
                    }
                }
                ino.blocks = allocated_blks * (blocksize / 512u);
                ino.first_direct_byte = 0xFFFFFFFFu;
                if (!unpack_direct_items(ino, indirects, ptr_arena, directs)) return false;
            }
        }

        ino.size = new_size;
        if (new_size == 0u) ino.first_direct_byte = 0xFFFFFFFFu;
        ino.mtime = ino.ctime = now_sec();
        if (!write_inode(ino)) return false;
        if (shrinking) return pack_tail(ino);
        return true;
    }

    // --- Safe-Link Orphan Recovery (Linux ReiserFS Unlink Safe Links) ---

    bool add_safe_link(const Inode& ino) {
        if (read_only) return false;
        uint8_t body[4]{};
        wr_le32(body, ino.dir_id);
        return put_item(Key{kSafeLinkDirId, ino.objectid, ino.dir_id, kTypeIndirect},
                        kMaxUsInt, key_fmt, body, sizeof(body));
    }

    void remove_safe_link(const Inode& ino) {
        if (read_only) return;
        (void)del_item(Key{kSafeLinkDirId, ino.objectid, ino.dir_id, kTypeIndirect});
    }

    bool finish_unfinished() {
        if (read_only) return true;
        usr::Vec<Key> links;
        if (!scan_items(Key{kSafeLinkDirId, 0u, 0ULL, 0u},
                        Key{kSafeLinkDirId, 0xFFFFFFFFu, ~0ULL >> 4, 15u},
                        [&](const Key& k, uint16_t, uint16_t, const uint8_t*, uint16_t) {
                            return links.push(k);
                        })) {
            return false;
        }
        if (links.empty()) return true;
        for (size_t i = 0u; i < links.size(); ++i) {
            const Key& lk = links[i];
            if (lk.type == kTypeIndirect) {
                Inode orphan{};
                if (read_inode(static_cast<uint32_t>(lk.offset), lk.objectid, &orphan) && orphan.nlink == 0u) {
                    if (!destroy_inode(orphan)) return false;
                }
            }
            (void)del_item(lk);
        }
        log_msg("reiserfs: cleaned up orphan safe-links");
        return commit_transaction();
    }

    // --- Extended Attributes (.reiserfs_priv/xattrs/<dir_id>.<oid>/<attr>) ---

    static size_t fmt_hex_u32(char* dst, uint32_t v) {
        char tmp[8];
        size_t n = 0u;
        do {
            tmp[n++] = "0123456789abcdef"[v & 0xFu];
            v >>= 4;
        } while (v != 0u);
        for (size_t i = 0u; i < n; ++i) dst[i] = tmp[n - 1u - i];
        return n;
    }

    static size_t format_xattr_dir_name(uint32_t dir_id, uint32_t oid, char (&out)[24]) {
        size_t p = fmt_hex_u32(out, dir_id);
        out[p++] = '.';
        p += fmt_hex_u32(out + p, oid);
        out[p] = '\0';
        return p;
    }

    bool find_xattr_dir(const Inode& ino, Inode* out) {
        Inode priv{}, xroot{};
        if (!lookup(root_inode, kPrivDirName, sizeof(kPrivDirName) - 1u, &priv) || !priv.is_dir) return false;
        if (!lookup(priv, "xattrs", 6u, &xroot) || !xroot.is_dir) return false;
        char dname[24]{};
        const size_t dlen = format_xattr_dir_name(ino.dir_id, ino.objectid, dname);
        return lookup(xroot, dname, dlen, out) && out->is_dir;
    }

    bool ensure_xattr_dir(const Inode& ino, Inode* out) {
        if (read_only) return false;
        Inode priv{}, xroot{};
        if (!lookup(root_inode, kPrivDirName, sizeof(kPrivDirName) - 1u, &priv)) {
            if (!create_entry(root_inode, kPrivDirName, sizeof(kPrivDirName) - 1u, 0040700u, 0u, 0u, &priv)) return false;
        }
        if (!priv.is_dir) return false;
        if (!lookup(priv, "xattrs", 6u, &xroot)) {
            if (!create_entry(priv, "xattrs", 6u, 0040700u, 0u, 0u, &xroot)) return false;
        }
        if (!xroot.is_dir) return false;
        char dname[24]{};
        const size_t dlen = format_xattr_dir_name(ino.dir_id, ino.objectid, dname);
        if (!lookup(xroot, dname, dlen, out)) {
            if (!create_entry(xroot, dname, dlen, 0040700u, 0u, 0u, out)) return false;
        }
        return out->is_dir;
    }

    bool set_xattr(const Inode& ino, const char* name, size_t nlen, const uint8_t* val, size_t vlen) {
        if (read_only || nlen == 0u || nlen > 255u) return false;
        Inode xdir{};
        if (!ensure_xattr_dir(ino, &xdir)) return false;
        Inode xf{};
        if (!lookup(xdir, name, nlen, &xf)) {
            if (!create_entry(xdir, name, nlen, 0100600u, 0u, 0u, &xf)) return false;
        } else if (!truncate_file(xf, 0u)) {
            return false;
        }
        usr::Vec<uint8_t> blob;
        if (!blob.resize(kXattrHeaderSize + vlen)) return false;
        wr_le32(blob.data() + 0u, kXattrMagic);
        wr_le32(blob.data() + 4u, usr::crc32c(~0u, val, vlen));
        if (vlen > 0u) __builtin_memcpy(blob.data() + kXattrHeaderSize, val, vlen);
        size_t w = 0u;
        return write_file(xf, 0ULL, blob.data(), blob.size(), &w) && w == blob.size();
    }

    bool get_xattr(const Inode& ino, const char* name, size_t nlen, usr::Vec<uint8_t>& out) {
        out.clear();
        if (nlen == 0u || nlen > 255u) return false;
        Inode xdir{}, xf{};
        if (!find_xattr_dir(ino, &xdir) || !lookup(xdir, name, nlen, &xf) || xf.is_dir) return false;
        if (xf.size < kXattrHeaderSize || xf.size > (1u << 20)) return false;
        usr::Vec<uint8_t> blob;
        size_t got = 0u;
        if (!blob.resize(static_cast<size_t>(xf.size)) ||
            !read_file(xf, 0ULL, blob.data(), blob.size(), &got) || got != blob.size()) {
            return false;
        }
        if (rd_le32(blob.data() + 0u) != kXattrMagic) return false;
        const size_t vlen = blob.size() - kXattrHeaderSize;
        if (rd_le32(blob.data() + 4u) != usr::crc32c(~0u, blob.data() + kXattrHeaderSize, vlen)) return false;
        return vlen == 0u || out.append(blob.data() + kXattrHeaderSize, vlen);
    }

    bool remove_xattr(const Inode& ino, const char* name, size_t nlen) {
        if (read_only || nlen == 0u) return false;
        Inode priv{}, xroot{}, xdir{};
        if (!lookup(root_inode, kPrivDirName, sizeof(kPrivDirName) - 1u, &priv) || !priv.is_dir) return false;
        if (!lookup(priv, "xattrs", 6u, &xroot) || !xroot.is_dir) return false;
        char dname[24]{};
        const size_t dlen = format_xattr_dir_name(ino.dir_id, ino.objectid, dname);
        if (!lookup(xroot, dname, dlen, &xdir) || !xdir.is_dir) return false;
        if (!unlink_in(xdir, name, nlen)) return false;
        if (dir_is_empty(xdir)) (void)unlink_in(xroot, dname, dlen);
        return true;
    }

    template <class Fn>
    bool list_xattrs(const Inode& ino, Fn&& fn) {
        Inode xdir{};
        if (!find_xattr_dir(ino, &xdir)) return true;
        return list_dir(xdir, [&](const char* name, size_t len, uint32_t, uint32_t) { fn(name, len); });
    }

    void remove_all_xattrs(const Inode& ino) {
        if (read_only) return;
        Inode priv{}, xroot{}, xdir{};
        if (!lookup(root_inode, kPrivDirName, sizeof(kPrivDirName) - 1u, &priv) || !priv.is_dir) return;
        if (ino.dir_id == priv.objectid || ino.objectid == priv.objectid) return;
        if (!lookup(priv, "xattrs", 6u, &xroot) || !xroot.is_dir) return;
        if (ino.dir_id == xroot.objectid || ino.objectid == xroot.objectid) return;
        char dname[24]{};
        const size_t dlen = format_xattr_dir_name(ino.dir_id, ino.objectid, dname);
        if (!lookup(xroot, dname, dlen, &xdir) || !xdir.is_dir) return;
        if (ino.dir_id == xdir.objectid || ino.objectid == xdir.objectid) return;

        usr::Vec<char> names_buf;
        usr::Vec<uint32_t> name_offs;
        usr::Vec<uint16_t> name_lens;
        (void)list_dir(xdir, [&](const char* nm, size_t len, uint32_t, uint32_t) {
            const uint32_t off = static_cast<uint32_t>(names_buf.size());
            if (names_buf.append(nm, len) && name_offs.push(off)) (void)name_lens.push(static_cast<uint16_t>(len));
        });
        for (size_t i = 0u; i < name_offs.size(); ++i) {
            (void)unlink_in(xdir, names_buf.data() + name_offs[i], name_lens[i]);
        }
        if (dir_is_empty(xdir)) (void)unlink_in(xroot, dname, dlen);
    }

    // Creates the root directory (1, 2) STAT_DATA and "."/".." DIRENTRY items in the S+ tree.
    // Shared by mkfs.reiserfs and fsck.reiserfs (--rebuild-tree).
    bool create_root_dir(uint32_t now) {
        if (read_only) return false;
        static constexpr char kDotNames[] = "...";
        DirEntry dots[2]{};
        dots[0] = DirEntry{kDotOffset, kRootParentDirId, kRootObjectId, kDehVisibleBit, 0u, 1u};
        dots[1] = DirEntry{kDotDotOffset, 0u, kRootParentDirId, kDehVisibleBit, 1u, 2u};
        usr::Vec<uint8_t> dbody;
        if (!pack_dir_item(dots, 2u, kDotNames, dbody)) return false;
        Inode root{};
        root.dir_id = kRootParentDirId;
        root.objectid = kRootObjectId;
        root.mode = 0040755u;
        root.nlink = 3u;
        root.size = dbody.size();
        root.atime = root.mtime = root.ctime = now;
        root.blocks = 1u;
        root.sd_ver = key_fmt;
        root.is_dir = true;
        if (!write_inode(root)) return false;
        if (!put_item(Key{kRootParentDirId, kRootObjectId, kDotOffset, kTypeDirentry},
                      2u, key_fmt, dbody.data(), dbody.size())) return false;
        root_inode = root;
        return true;
    }

    // --- Create / Symlink / Hard Link / Unlink / Rename / Destroy ---

    bool create_entry(Inode& dir, const char* name, size_t nlen, uint16_t mode,
                      uint32_t uid, uint32_t gid, Inode* out,
                      const char* link_target = nullptr, size_t target_len = 0u, uint32_t rdev = 0u) {
        if (read_only || !dir.is_dir || nlen == 0u || nlen > 255u) return false;
        if (dir_lookup(dir, name, nlen, nullptr, nullptr)) return false;
        if (!maybe_flush_pressure()) return false;

        const uint32_t oid = alloc_objectid();
        if (oid == 0u) return false;

        const uint32_t now = now_sec();
        const uint16_t ft = mode & 0170000u;
        Inode ino{};
        ino.dir_id = dir.objectid;
        ino.objectid = oid;
        ino.mode = mode;
        ino.uid = uid;
        ino.gid = gid;
        ino.rdev = rdev;
        ino.atime = ino.mtime = ino.ctime = now;
        ino.sd_ver = key_fmt;
        ino.is_dir = ft == 0040000u;
        ino.is_symlink = ft == 0120000u;
        ino.is_fifo = ft == 0010000u;
        ino.nlink = ino.is_dir ? 2u : 1u;

        if (ino.is_dir) {
            static constexpr char kDotNames[] = "...";
            DirEntry dots[2]{};
            dots[0].deh_offset = kDotOffset;
            dots[0].dir_id = ino.dir_id;
            dots[0].objectid = ino.objectid;
            dots[0].state = kDehVisibleBit;
            dots[0].name_off = 0u;
            dots[0].name_len = 1u;

            dots[1].deh_offset = kDotDotOffset;
            dots[1].dir_id = dir.dir_id;
            dots[1].objectid = dir.objectid;
            dots[1].state = kDehVisibleBit;
            dots[1].name_off = 1u;
            dots[1].name_len = 2u;

            usr::Vec<uint8_t> dbody;
            if (!pack_dir_item(dots, 2u, kDotNames, dbody)) return false;
            ino.size = dbody.size();
            ino.blocks = static_cast<uint32_t>((ino.size + 511ULL) / 512ULL);
            if (!write_inode(ino)) return false;
            if (!put_item(Key{ino.dir_id, ino.objectid, kDotOffset, kTypeDirentry},
                          2u, key_fmt, dbody.data(), dbody.size())) return false;
        } else if (ino.is_symlink && link_target && target_len > 0u) {
            // ReiserFS symlinks always store their DIRECT item in 3.5 key format (reiserfsck vpf-10732).
            ino.size = target_len;
            ino.blocks = static_cast<uint32_t>((target_len + 511ULL) / 512ULL);
            ino.first_direct_byte = 1u;
            if (!write_inode(ino)) return false;
            if (target_len <= max_direct_bytes()) {
                if (!put_item(Key{ino.dir_id, ino.objectid, 1ULL, kTypeDirect},
                              kMaxUsInt, kKeyFmt35, reinterpret_cast<const uint8_t*>(link_target), target_len)) {
                    return false;
                }
            } else {
                size_t written = 0u;
                ino.size = 0u;
                ino.blocks = 0u;
                if (!write_file(ino, 0ULL, reinterpret_cast<const uint8_t*>(link_target), target_len, &written)) return false;
            }
        } else {
            if (!write_inode(ino)) return false;
        }

        if (ino.is_dir) ++dir.nlink;
        if (!add_dir_entry(dir, name, nlen, ino.dir_id, ino.objectid)) return false;
        if (out) *out = ino;
        return true;
    }

    bool destroy_inode(const Inode& ino) {
        if (read_only) return false;
        remove_all_xattrs(ino);
        remove_safe_link(ino);
        usr::Vec<Key> all_keys;
        usr::Vec<uint32_t> data_blks;
        if (!scan_items(Key{ino.dir_id, ino.objectid, 0ULL, kTypeStatData},
                        Key{ino.dir_id, ino.objectid, ~0ULL >> 4, kTypeDirentry},
                        [&](const Key& k, uint16_t, uint16_t, const uint8_t* data, uint16_t ilen) {
                            if (!all_keys.push(k)) return false;
                            if (k.type == kTypeIndirect) {
                                const size_t n = ilen / 4u;
                                for (size_t i = 0u; i < n; ++i) {
                                    const uint32_t b = rd_le32(data + i * 4u);
                                    if (b != 0u && !data_blks.push(b)) return false;
                                }
                            }
                            return true;
                        })) {
            return false;
        }
        for (size_t i = 0u; i < data_blks.size(); ++i) {
            if (!free_block(data_blks[i])) return false;
        }
        for (size_t i = 0u; i < all_keys.size(); ++i) {
            if (!del_item(all_keys[i])) return false;
        }
        release_objectid(ino.objectid);
        return true;
    }

    bool link_entry(Inode& target, Inode& dir, const char* name, size_t nlen) {
        if (read_only || target.is_dir || !dir.is_dir) return false;
        if (!add_dir_entry(dir, name, nlen, target.dir_id, target.objectid)) return false;
        ++target.nlink;
        target.ctime = now_sec();
        return write_inode(target);
    }

    // Unlinks `name` from `dir`. If `defer_destroy` is true and target's nlink hits 0,
    // writes a Linux-compatible unlink safe-link so crash recovery reclaims it if closed unexpectedly.
    bool unlink_in(Inode& dir, const char* name, size_t nlen, bool defer_destroy = false, Inode* unlinked_out = nullptr) {
        if (read_only || !dir.is_dir) return false;
        Inode target{};
        if (!lookup(dir, name, nlen, &target)) return false;
        if (target.is_dir && !dir_is_empty(target)) return false;

        if (target.is_dir && dir.nlink > 0u) --dir.nlink;
        if (!remove_dir_entry(dir, name, nlen)) return false;

        if (target.is_dir) target.nlink = 0u;
        else if (target.nlink > 0u) --target.nlink;
        target.ctime = now_sec();

        if (unlinked_out) *unlinked_out = target;
        if (target.nlink == 0u) {
            if (defer_destroy) return write_inode(target) && add_safe_link(target);
            return destroy_inode(target);
        }
        return write_inode(target);
    }

    bool rename_in(Inode& from_dir, const char* from_name, size_t from_len,
                   Inode& to_dir, const char* to_name, size_t to_len,
                   bool defer_replaced_destroy = false, Inode* replaced_out = nullptr) {
        if (read_only || !from_dir.is_dir || !to_dir.is_dir) return false;
        Inode src{};
        if (!lookup(from_dir, from_name, from_len, &src)) return false;

        const bool same_dir = (from_dir.dir_id == to_dir.dir_id && from_dir.objectid == to_dir.objectid);
        if (same_dir && from_len == to_len && __builtin_memcmp(from_name, to_name, from_len) == 0) {
            return true;
        }
        if (src.is_dir && is_within(to_dir, src)) return false;

        Inode dst{};
        const bool has_dst = lookup(to_dir, to_name, to_len, &dst);
        if (has_dst) {
            if (dst.dir_id == src.dir_id && dst.objectid == src.objectid) return true;
            if (dst.is_dir != src.is_dir) return false;
            if (dst.is_dir && !dir_is_empty(dst)) return false;
            if (!unlink_in(to_dir, to_name, to_len, defer_replaced_destroy, replaced_out)) return false;
            if (same_dir) from_dir = to_dir;
        }

        if (!remove_dir_entry(from_dir, from_name, from_len)) return false;
        if (same_dir) to_dir = from_dir;
        if (!add_dir_entry(to_dir, to_name, to_len, src.dir_id, src.objectid)) return false;
        if (same_dir) from_dir = to_dir;

        if (src.is_dir && !same_dir) {
            if (!update_dotdot(src, to_dir.dir_id, to_dir.objectid)) return false;
            if (from_dir.nlink > 0u) --from_dir.nlink;
            ++to_dir.nlink;
            if (!write_inode(from_dir) || !write_inode(to_dir)) return false;
        }
        src.ctime = now_sec();
        return write_inode(src);
    }

    // --- Probe & Mount ---

    bool probe_and_mount(bool want_rw) {
        blocks.invalidate_all();
        mounted = false;
        read_only = true;
        dirty = false;
        sb_dirty = false;
        aborted = false;
        alloc_hint_bmap = 0u;

        // Try standard 64 KiB superblock first, then legacy 8 KiB.
        uint8_t probe[512]{};
        const uint64_t offsets[2] = {kSuperOffset, kSuperOffsetOld};
        bool found_sb = false;
        for (int i = 0; i < 2; ++i) {
            if (!read_phys(offsets[i], probe, sizeof(probe))) continue;
            if (!magic_valid(probe)) continue;
            const uint16_t bs = rd_le16(probe + kSbBlockSize);
            if (bs != 512u && bs != 1024u && bs != 2048u && bs != 4096u && bs != 8192u) continue;
            if ((offsets[i] % bs) != 0ULL) continue;
            sb_offset = offsets[i];
            blocksize = bs;
            sb_block = static_cast<uint32_t>(sb_offset / blocksize);
            found_sb = true;
            break;
        }
        if (!found_sb) return false;

        if (!sb_raw.resize(blocksize) || !read_phys(sb_offset, sb_raw.data(), blocksize)) return false;
        parse_sb_fields();

        if (block_count == 0u || root_block >= block_count || tree_height < 2u || tree_height > kMaxTreeHeight) {
            return false;
        }
        if (j_dev != 0u) {
            log_msg("reiserfs: external journal device not supported; mounting read-only");
            want_rw = false;
        }
        if (fs_state != 0u) {
            log_msg("reiserfs: filesystem marked with errors; mounting read-only");
            want_rw = false;
        }

        if (!level_buf.resize(static_cast<size_t>(kMaxTreeHeight) * blocksize)) return false;
        if (!init_cache()) return false;

        // Replay internal journal on RW mount (then reload superblock if replayed).
        if (has_internal_journal()) {
            if (!replay_journal(want_rw)) {
                log_msg("reiserfs: journal replay failed; mounting read-only");
                want_rw = false;
            } else if (want_rw) {
                if (!read_phys(sb_offset, sb_raw.data(), blocksize)) return false;
                parse_sb_fields();
            }
        }

        read_only = !want_rw;
        if (!read_inode(kRootParentDirId, kRootObjectId, &root_inode) || !root_inode.is_dir) {
            return false;
        }
        if (!read_only && !finish_unfinished()) {
            log_msg("reiserfs: orphan cleanup failed; mounting read-only");
            read_only = true;
        }

        mounted = true;
        return true;
    }

    // --- Strict S+ Tree Invariant Verifier (for tests & fsck) ---

    bool verify_subtree(uint32_t blk_nr, uint16_t expected_level, bool has_min, const Key& min_k,
                        bool has_max, const Key& max_k, uint16_t* actual_used_out,
                        usr::Vec<uint32_t>* visited_nodes = nullptr) {
        if (blk_nr >= block_count) return false;
        if (visited_nodes && !visited_nodes->push(blk_nr)) return false;

        usr::Vec<uint8_t> buf;
        if (!buf.resize(blocksize) || !read_block(blk_nr, buf.data())) return false;

        const uint16_t level = bh_level(buf.data());
        const uint16_t nr = bh_nr_item(buf.data());
        const uint16_t free_sp = bh_free_space(buf.data());
        if (level != expected_level) return false;

        if (level == kLeafLevel) {
            if (kBlockHeadSize + static_cast<size_t>(nr) * kItemHeadSize > blocksize) return false;
            uint16_t expected_loc = static_cast<uint16_t>(blocksize);
            Key prev{};
            for (uint16_t i = 0u; i < nr; ++i) {
                const Key k = leaf_key(buf.data(), i);
                const uint16_t len = leaf_item_len(buf.data(), i);
                const uint16_t loc = leaf_item_loc(buf.data(), i);
                if (len > expected_loc) return false;
                expected_loc = static_cast<uint16_t>(expected_loc - len);
                if (loc != expected_loc) return false;
                if (i > 0u && cmp_key(prev, k) >= 0) return false;
                if (i > 0u && prev.dir_id == k.dir_id && prev.objectid == k.objectid && prev.type == k.type &&
                    (k.type == kTypeDirentry || k.type == kTypeIndirect)) {
                    return false;
                }
                if (i == 0u && has_min && cmp_key(k, min_k) != 0) return false;
                if (has_max && cmp_key(k, max_k) >= 0) return false;
                prev = k;
            }
            const size_t used = kBlockHeadSize + static_cast<size_t>(nr) * kItemHeadSize + (blocksize - expected_loc);
            if (used > blocksize || free_sp != static_cast<uint16_t>(blocksize - used)) return false;
            if (actual_used_out) *actual_used_out = static_cast<uint16_t>(used - kBlockHeadSize);
            return true;
        }

        if (nr == 0u) return false;
        const size_t used = kBlockHeadSize + static_cast<size_t>(nr) * kKeySize + static_cast<size_t>(nr + 1u) * kDiskChildSize;
        if (used > blocksize || free_sp != static_cast<uint16_t>(blocksize - used)) return false;

        for (uint16_t i = 0u; i < nr; ++i) {
            const Key k = decode_internal_key(internal_key_ptr(buf.data(), i));
            if (i > 0u && cmp_key(decode_internal_key(internal_key_ptr(buf.data(), static_cast<uint16_t>(i - 1u))), k) >= 0) return false;
        }
        for (uint16_t ci = 0u; ci <= nr; ++ci) {
            const uint8_t* cp = internal_child_ptr(buf.data(), nr, ci);
            const uint32_t cblk = rd_le32(cp + 0);
            const uint16_t csize = rd_le16(cp + 4);
            const bool c_has_min = (ci == 0u) ? has_min : true;
            const Key c_min = (ci == 0u) ? min_k : decode_internal_key(internal_key_ptr(buf.data(), static_cast<uint16_t>(ci - 1u)));
            const bool c_has_max = (ci == nr) ? has_max : true;
            const Key c_max = (ci == nr) ? max_k : decode_internal_key(internal_key_ptr(buf.data(), ci));
            uint16_t actual_child_used = 0u;
            if (!verify_subtree(cblk, static_cast<uint16_t>(expected_level - 1u),
                                c_has_min, c_min, c_has_max, c_max, &actual_child_used, visited_nodes)) {
                return false;
            }
            if (actual_child_used != csize) return false;
        }
        if (actual_used_out) *actual_used_out = static_cast<uint16_t>(used - kBlockHeadSize);
        return true;
    }

    bool verify_tree(usr::Vec<uint32_t>* visited_nodes = nullptr) {
        if (tree_height < 2u || tree_height > kMaxTreeHeight) return false;
        return verify_subtree(root_block, static_cast<uint16_t>(tree_height - 1u),
                              false, Key{}, false, Key{}, nullptr, visited_nodes);
    }
};

} // namespace reiserfs
