// fsck.reiserfs core: checks S+ tree, bitmaps, journal, and directory consistency, repairing bitmaps and counters
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "common/vec.h"
#include "common/volume_io.h"
#include "fs/reiserfs-srv/reiserfs.h"

namespace reiserfs {

inline int check_volume(const usr::VolumeIo& io, bool repair, uint64_t now) {
    struct IoWrap {
        usr::VolumeIo vio;
        uint64_t now;
    } wrap{io, now};

    ReiserFs fs{};
    fs.io = BlockIo{
        &wrap,
        [](void* c, uint64_t off, uint8_t* out, size_t len) {
            auto* w = static_cast<IoWrap*>(c);
            return w->vio.read(w->vio.ctx, off, out, len);
        },
        [](void* c, uint64_t off, const uint8_t* in, size_t len) {
            auto* w = static_cast<IoWrap*>(c);
            return w->vio.write(w->vio.ctx, off, in, len);
        },
        [](void*) { return true; },
        [](void* c) { return static_cast<IoWrap*>(c)->now; },
        [](void* c, const char* msg) {
            auto* w = static_cast<IoWrap*>(c);
            if (w->vio.print && msg) {
                size_t n = 0;
                while (msg[n]) ++n;
                w->vio.print(w->vio.ctx, msg, n);
            }
        },
    };

    const auto tell = [&](const char* s) {
        if (io.print && s) {
            size_t n = 0;
            while (s[n]) ++n;
            io.print(io.ctx, s, n);
        }
    };

    if (!fs.probe_and_mount(repair)) {
        tell("reiserfs: superblock or root directory is invalid");
        return usr::kFsckDamaged;
    }

    // 1. Verify S+ tree structure, key ordering, separators, and free space counters.
    usr::Vec<uint32_t> tree_nodes;
    if (!fs.verify_tree(&tree_nodes)) {
        tell("reiserfs: S+ tree structural error");
        return usr::kFsckDamaged;
    }

    // 2. Build expected used-block bitmap from reserved blocks, S+ tree nodes, and INDIRECT data pointers.
    const size_t bm_bytes = (static_cast<size_t>(fs.block_count) + 7u) / 8u;
    usr::Vec<uint8_t> expected;
    if (!expected.resize(bm_bytes)) return usr::kFsckFailed;
    __builtin_memset(expected.data(), 0, bm_bytes);

    auto mark_exp = [&](uint32_t blk) -> bool {
        if (blk >= fs.block_count) return false;
        expected[blk >> 3] |= static_cast<uint8_t>(1u << (blk & 7u));
        return true;
    };
    auto test_exp = [&](uint32_t blk) -> bool {
        return blk < fs.block_count && (expected[blk >> 3] & (1u << (blk & 7u))) != 0u;
    };

    const uint32_t bpb = fs.bits_per_bmap();
    for (uint32_t b = 0u; b < fs.block_count; ++b) {
        if (fs.is_block_reserved(b)) (void)mark_exp(b);
    }

    bool dup_blk = false;
    for (size_t i = 0u; i < tree_nodes.size(); ++i) {
        if (test_exp(tree_nodes[i])) dup_blk = true;
        if (!mark_exp(tree_nodes[i])) return usr::kFsckDamaged;
    }

    bool bad_items = false;
    (void)fs.scan_items(Key{0u, 0u, 0ULL, 0u}, Key{0xFFFFFFFFu, 0xFFFFFFFFu, ~0ULL >> 4, 15u},
                        [&](const Key& k, uint16_t cnt, uint16_t, const uint8_t* data, uint16_t ilen) {
                            if (k.type == kTypeIndirect) {
                                if ((ilen % 4u) != 0u) { bad_items = true; return false; }
                                const size_t n = ilen / 4u;
                                for (size_t i = 0u; i < n; ++i) {
                                    const uint32_t b = rd_le32(data + i * 4u);
                                    if (b == 0u) continue;
                                    if (b >= fs.block_count || test_exp(b)) { dup_blk = true; return false; }
                                    (void)mark_exp(b);
                                }
                            } else if (k.type == kTypeDirentry) {
                                usr::Vec<DirEntry> ents;
                                usr::Vec<char> names;
                                if (!fs.parse_dir_item(data, ilen, cnt, ents, names) || ents.empty() || ents[0].deh_offset != k.offset) {
                                    bad_items = true;
                                    return false;
                                }
                                for (size_t i = 1u; i < ents.size(); ++i) {
                                    if (ents[i].deh_offset <= ents[i - 1u].deh_offset) {
                                        bad_items = true;
                                        return false;
                                    }
                                }
                            }
                            return true;
                        });
    if (dup_blk) {
        tell("reiserfs: duplicate or out-of-range block reference");
        return usr::kFsckDamaged;
    }
    if (bad_items) {
        tell("reiserfs: corrupt indirect or directory item");
        return usr::kFsckDamaged;
    }

    // 3. Compare on-disk bitmaps and free_blocks counter against expected map; repair if -y.
    uint32_t exp_free = 0u;
    for (uint32_t b = 0u; b < fs.block_count; ++b) {
        if (!test_exp(b)) ++exp_free;
    }

    bool bmap_mismatch = (fs.free_blocks != exp_free) || (fs.fs_state != 0u);
    usr::Vec<uint8_t> on_disk, rebuilt;
    if (!on_disk.resize(fs.blocksize) || !rebuilt.resize(fs.blocksize)) return usr::kFsckFailed;

    for (uint32_t bi = 0u; bi < fs.bmap_nr; ++bi) {
        const uint32_t bm_blk = bitmap_block_nr(fs.sb_block, fs.blocksize, bi);
        if (!fs.read_block(bm_blk, on_disk.data())) return usr::kFsckDamaged;
        __builtin_memset(rebuilt.data(), 0, fs.blocksize);
        const uint32_t base = bi * bpb;
        for (uint32_t idx = 0u; idx < bpb; ++idx) {
            const uint32_t blk = base + idx;
            if (blk >= fs.block_count || test_exp(blk)) {
                rebuilt[idx >> 3] |= static_cast<uint8_t>(1u << (idx & 7u));
            }
        }
        if (__builtin_memcmp(on_disk.data(), rebuilt.data(), fs.blocksize) != 0) {
            bmap_mismatch = true;
            if (repair && !fs.write_block(bm_blk, rebuilt.data())) return usr::kFsckFailed;
        }
    }

    if (bmap_mismatch) {
        if (!repair) {
            tell("reiserfs: block bitmap or free block count mismatch");
            return usr::kFsckDamaged;
        }
        fs.free_blocks = exp_free;
        fs.fs_state = 0u;
        fs.umount_state = kUmountValid;
        fs.sb_dirty = true;
        fs.dirty = true;
        if (!fs.commit_transaction()) return usr::kFsckFailed;
        tell("reiserfs: repaired bitmaps and superblock counters");
        return usr::kFsckRepaired;
    }

    return usr::kFsckClean;
}

} // namespace reiserfs
