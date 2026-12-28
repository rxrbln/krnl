// fsck.reiserfs core: checks and repairs ReiserFS v3.5/v3.6 S+ tree, bitmaps, journal, and supports full --rebuild-tree
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "common/sort.h"
#include "common/vec.h"
#include "common/volume_io.h"
#include "fs/reiserfs-srv/reiserfs.h"

namespace reiserfs {

namespace fsck_detail {

inline bool is_valid_leaf_candidate(const ReiserFs& fs, const uint8_t* blk) {
    if (ReiserFs::bh_level(blk) != kLeafLevel) return false;
    const uint16_t nr = ReiserFs::bh_nr_item(blk);
    if (nr == 0u) return false;
    if (kBlockHeadSize + static_cast<size_t>(nr) * kItemHeadSize > fs.blocksize) return false;

    uint16_t expected_loc = static_cast<uint16_t>(fs.blocksize);
    Key prev{};
    usr::Vec<DirEntry> dents;
    usr::Vec<char> dnames;

    for (uint16_t i = 0u; i < nr; ++i) {
        const uint16_t ver = ReiserFs::leaf_item_ver(blk, i);
        if (ver != kKeyFmt35 && ver != kKeyFmt36) return false;
        const uint16_t len = ReiserFs::leaf_item_len(blk, i);
        const uint16_t loc = ReiserFs::leaf_item_loc(blk, i);
        if (len > expected_loc) return false;
        expected_loc = static_cast<uint16_t>(expected_loc - len);
        if (loc != expected_loc) return false;
        const Key k = ReiserFs::leaf_key(blk, i);
        if (k.type > kTypeDirentry) return false;
        if (i > 0u && cmp_key(prev, k) >= 0) return false;

        if (k.dir_id != kSafeLinkDirId) {
            if (k.type == kTypeStatData) {
                if (k.offset != 0ULL) return false;
                if (ver == kKeyFmt35 && len != kStatDataV1Size) return false;
                if (ver == kKeyFmt36 && len != kStatDataV2Size) return false;
            } else if (k.type == kTypeIndirect) {
                if (k.offset == 0ULL || (len % 4u) != 0u || len == 0u) return false;
                for (uint16_t j = 0u; j < len; j = static_cast<uint16_t>(j + 4u)) {
                    const uint32_t b = rd_le32(blk + loc + j);
                    if (b >= fs.block_count) return false;
                }
            } else if (k.type == kTypeDirect) {
                if (k.offset == 0ULL) return false;
            } else if (k.type == kTypeDirentry) {
                const uint16_t cnt = ReiserFs::leaf_item_count_or_free(blk, i);
                if (cnt == 0u || !fs.parse_dir_item(blk + loc, len, cnt, dents, dnames)) return false;
                if (dents.empty() || dents[0].deh_offset != k.offset) return false;
                for (size_t j = 1u; j < dents.size(); ++j) {
                    if (dents[j].deh_offset <= dents[j - 1u].deh_offset) return false;
                }
            }
        }
        prev = k;
    }

    const size_t used = kBlockHeadSize + static_cast<size_t>(nr) * kItemHeadSize + (fs.blocksize - expected_loc);
    if (used > fs.blocksize) return false;
    return ReiserFs::bh_free_space(blk) == static_cast<uint16_t>(fs.blocksize - used);
}

struct HarvestItem {
    Key      key{};
    uint16_t count_or_free = kMaxUsInt;
    uint16_t version = kKeyFmt36;
    uint32_t body_off = 0;
    uint16_t body_len = 0;
};

struct InoPair {
    uint32_t dir_id = 0;
    uint32_t oid    = 0;
    uint32_t refs   = 0;
    bool     is_dir = false;
};

inline int cmp_inopair(const InoPair& a, const InoPair& b) {
    if (a.dir_id != b.dir_id) return a.dir_id < b.dir_id ? -1 : 1;
    if (a.oid != b.oid) return a.oid < b.oid ? -1 : 1;
    return 0;
}

inline InoPair* find_inopair(usr::Vec<InoPair>& pairs, uint32_t dir_id, uint32_t oid) {
    size_t lo = 0u, hi = pairs.size();
    const InoPair target{dir_id, oid, 0u, false};
    while (lo < hi) {
        const size_t mid = (lo + hi) / 2u;
        const int c = cmp_inopair(pairs[mid], target);
        if (c < 0) lo = mid + 1u;
        else if (c > 0) hi = mid;
        else return &pairs[mid];
    }
    return nullptr;
}

inline bool load_sb_for_fsck(ReiserFs& fs, bool replay_journal_rw) {
    fs.blocks.invalidate_all();
    fs.mounted = false;
    fs.read_only = true;
    fs.dirty = false;
    fs.sb_dirty = false;
    fs.aborted = false;
    fs.alloc_hint_bmap = 0u;

    uint8_t probe[512]{};
    const uint64_t offsets[2] = {kSuperOffset, kSuperOffsetOld};
    bool found_sb = false;
    for (int i = 0; i < 2; ++i) {
        if (!fs.read_phys(offsets[i], probe, sizeof(probe))) continue;
        if (!magic_valid(probe)) continue;
        const uint16_t bs = rd_le16(probe + kSbBlockSize);
        if (bs != 512u && bs != 1024u && bs != 2048u && bs != 4096u && bs != 8192u) continue;
        if ((offsets[i] % bs) != 0ULL) continue;
        fs.sb_offset = offsets[i];
        fs.blocksize = bs;
        fs.sb_block = static_cast<uint32_t>(fs.sb_offset / fs.blocksize);
        found_sb = true;
        break;
    }
    if (!found_sb) return false;
    if (!fs.sb_raw.resize(fs.blocksize) || !fs.read_phys(fs.sb_offset, fs.sb_raw.data(), fs.blocksize)) return false;
    fs.parse_sb_fields();
    if (fs.block_count == 0u || fs.bmap_nr == 0u) return false;
    if (!fs.level_buf.resize(static_cast<size_t>(kMaxTreeHeight) * fs.blocksize)) return false;
    if (!fs.init_cache()) return false;
    if (replay_journal_rw && fs.has_internal_journal()) {
        if (fs.replay_journal(true)) {
            if (!fs.read_phys(fs.sb_offset, fs.sb_raw.data(), fs.blocksize)) return false;
            fs.parse_sb_fields();
        }
    }
    return true;
}

// Rebuilds the entire S+ tree, bitmaps, objectid map, and /lost+found from intact leaf blocks on disk.
inline bool rebuild_tree_from_leaves(ReiserFs& fs) {
    usr::Vec<HarvestItem> items;
    usr::Vec<uint8_t> arena;
    usr::Vec<uint8_t> blk;
    if (!blk.resize(fs.blocksize)) return false;

    // 1. Scan all non-reserved blocks on disk and harvest every valid leaf item.
    for (uint32_t b = 0u; b < fs.block_count; ++b) {
        if (fs.is_block_reserved(b)) continue;
        if (!fs.read_phys(static_cast<uint64_t>(b) * fs.blocksize, blk.data(), fs.blocksize)) return false;
        if (!is_valid_leaf_candidate(fs, blk.data())) continue;

        const uint16_t nr = ReiserFs::bh_nr_item(blk.data());
        for (uint16_t i = 0u; i < nr; ++i) {
            const Key k = ReiserFs::leaf_key(blk.data(), i);
            if (k.dir_id == kSafeLinkDirId) continue;
            const uint16_t len = ReiserFs::leaf_item_len(blk.data(), i);
            const uint16_t loc = ReiserFs::leaf_item_loc(blk.data(), i);
            HarvestItem hi{};
            hi.key = k;
            hi.count_or_free = ReiserFs::leaf_item_count_or_free(blk.data(), i);
            hi.version = ReiserFs::leaf_item_ver(blk.data(), i);
            hi.body_off = static_cast<uint32_t>(arena.size());
            hi.body_len = len;
            if (len > 0u && !arena.append(blk.data() + loc, len)) return false;
            if (!items.push(hi)) return false;
        }
    }

    // Sort harvested items by key and deduplicate identical keys.
    usr::sort(items, [](const HarvestItem& a, const HarvestItem& b) { return cmp_key(a.key, b.key) < 0; });
    size_t unique_n = 0u;
    for (size_t i = 0u; i < items.size(); ++i) {
        if (unique_n > 0u && cmp_key(items[unique_n - 1u].key, items[i].key) == 0) continue;
        items[unique_n++] = items[i];
    }
    while (items.size() > unique_n) items.pop();

    // 2. Mark reserved blocks + all INDIRECT data blocks from harvested items in a clean bitmap.
    const size_t bm_bytes = (static_cast<size_t>(fs.block_count) + 7u) / 8u;
    usr::Vec<uint8_t> used_map;
    if (!used_map.resize(bm_bytes)) return false;
    __builtin_memset(used_map.data(), 0, bm_bytes);
    auto mark_used = [&](uint32_t b) {
        if (b < fs.block_count) used_map[b >> 3] |= static_cast<uint8_t>(1u << (b & 7u));
    };
    auto is_used = [&](uint32_t b) {
        return b >= fs.block_count || (used_map[b >> 3] & (1u << (b & 7u))) != 0u;
    };

    for (uint32_t b = 0u; b < fs.block_count; ++b) {
        if (fs.is_block_reserved(b)) mark_used(b);
    }
    for (size_t i = 0u; i < items.size(); ++i) {
        if (items[i].key.type != kTypeIndirect) continue;
        const uint8_t* p = arena.data() + items[i].body_off;
        for (uint16_t j = 0u; j + 4u <= items[i].body_len; j = static_cast<uint16_t>(j + 4u)) {
            const uint32_t db = rd_le32(p + j);
            if (db != 0u && db < fs.block_count && !fs.is_block_reserved(db)) mark_used(db);
        }
    }

    // Pick a free block for the brand-new root leaf.
    uint32_t new_root = 0u;
    for (uint32_t b = fs.sb_block + 2u; b < fs.block_count; ++b) {
        if (!is_used(b)) { new_root = b; break; }
    }
    if (new_root == 0u) return false;
    mark_used(new_root);

    // Write clean bitmaps into the block cache and initialize the empty root leaf.
    fs.blocks.invalidate_all();
    fs.read_only = false;
    fs.aborted = false;
    fs.alloc_hint_bmap = 0u;
    const uint32_t bpb = fs.bits_per_bmap();
    uint32_t free_cnt = 0u;
    for (uint32_t b = 0u; b < fs.block_count; ++b) {
        if (!is_used(b)) ++free_cnt;
    }
    fs.free_blocks = free_cnt;

    for (uint32_t bi = 0u; bi < fs.bmap_nr; ++bi) {
        __builtin_memset(blk.data(), 0, fs.blocksize);
        const uint32_t base = bi * bpb;
        for (uint32_t idx = 0u; idx < bpb; ++idx) {
            const uint32_t b = base + idx;
            if (b >= fs.block_count || is_used(b)) blk[idx >> 3] |= static_cast<uint8_t>(1u << (idx & 7u));
        }
        if (!fs.write_block(bitmap_block_nr(fs.sb_block, fs.blocksize, bi), blk.data())) return false;
    }

    __builtin_memset(blk.data(), 0, fs.blocksize);
    wr_le16(blk.data() + kBhLevel, kLeafLevel);
    wr_le16(blk.data() + kBhNrItem, 0u);
    wr_le16(blk.data() + kBhFreeSpace, static_cast<uint16_t>(fs.blocksize - kBlockHeadSize));
    if (!fs.write_block(new_root, blk.data())) return false;
    fs.root_block = new_root;
    fs.tree_height = 2u;
    fs.sb_dirty = true;
    fs.dirty = true;

    // 3. Re-insert every harvested item into the brand-new balanced S+ tree.
    for (size_t i = 0u; i < items.size(); ++i) {
        const HarvestItem& hi = items[i];
        if (!fs.put_item(hi.key, hi.count_or_free, hi.version, arena.data() + hi.body_off, hi.body_len)) return false;
    }

    // 4. Ensure root directory (1, 2) exists.
    if (!fs.read_inode(kRootParentDirId, kRootObjectId, &fs.root_inode)) {
        static constexpr char kDotNames[] = "...";
        DirEntry dots[2]{};
        dots[0] = DirEntry{kDotOffset, kRootParentDirId, kRootObjectId, kDehVisibleBit, 0u, 1u};
        dots[1] = DirEntry{kDotDotOffset, kRootParentDirId, kRootObjectId, kDehVisibleBit, 1u, 2u};
        usr::Vec<uint8_t> dbody;
        if (!fs.pack_dir_item(dots, 2u, kDotNames, dbody)) return false;
        Inode root{};
        root.dir_id = kRootParentDirId;
        root.objectid = kRootObjectId;
        root.mode = 0040755u;
        root.nlink = 3u;
        root.size = dbody.size();
        root.blocks = 1u;
        root.sd_ver = fs.key_fmt;
        root.is_dir = true;
        if (!fs.write_inode(root)) return false;
        if (!fs.put_item(Key{kRootParentDirId, kRootObjectId, kDotOffset, kTypeDirentry},
                         2u, fs.key_fmt, dbody.data(), dbody.size())) return false;
        fs.root_inode = root;
    }

    // 5. Rebuild superblock ObjectID map from all STAT_DATA items in the rebuilt tree.
    usr::Vec<uint32_t> oids;
    usr::Vec<InoPair> inodes;
    if (!oids.push(kRootParentDirId) || !oids.push(kRootObjectId)) return false;
    if (!fs.scan_items(Key{0u, 0u, 0ULL, 0u}, Key{0xFFFFFFFFu, 0xFFFFFFFFu, ~0ULL >> 4, 15u},
                       [&](const Key& k, uint16_t, uint16_t, const uint8_t* data, uint16_t ilen) {
                           if (k.type != kTypeStatData || ilen < kStatDataV1Size) return true;
                           const uint16_t mode = rd_le16(data + kSd1Mode);
                           return oids.push(k.objectid) &&
                                  inodes.push(InoPair{k.dir_id, k.objectid, 0u, (mode & 0170000u) == 0040000u});
                       })) {
        return false;
    }
    usr::sort(oids, [](uint32_t a, uint32_t b) { return a < b; });
    usr::sort(inodes, [](const InoPair& a, const InoPair& b) { return cmp_inopair(a, b) < 0; });

    uint16_t cur_sz = 0u;
    for (size_t i = 0u; i < oids.size();) {
        const uint32_t start = oids[i];
        uint32_t end = start + 1u;
        ++i;
        while (i < oids.size() && oids[i] <= end) {
            if (oids[i] == end) ++end;
            ++i;
        }
        if (cur_sz + 2u <= fs.oid_maxsize) {
            fs.oid_set(cur_sz, start);
            fs.oid_set(static_cast<uint16_t>(cur_sz + 1u), end);
            cur_sz = static_cast<uint16_t>(cur_sz + 2u);
        } else if (cur_sz >= 2u) {
            fs.oid_set(static_cast<uint16_t>(cur_sz - 1u), end);
        }
    }
    fs.oid_cursize = cur_sz;
    fs.sb_dirty = true;

    // 6. Drop dangling directory entries and count live references to attach orphaned inodes into /lost+found.
    struct BadEnt {
        uint32_t d_dir = 0, d_oid = 0, name_off = 0;
        uint16_t name_len = 0;
    };
    usr::Vec<BadEnt> bad_ents;
    usr::Vec<char> bad_names;
    usr::Vec<DirEntry> dents;
    usr::Vec<char> dnames;

    if (!fs.scan_items(Key{0u, 0u, 0ULL, 0u}, Key{0xFFFFFFFFu, 0xFFFFFFFFu, ~0ULL >> 4, 15u},
                       [&](const Key& k, uint16_t cnt, uint16_t, const uint8_t* data, uint16_t ilen) {
                           if (k.type != kTypeDirentry) return true;
                           if (!fs.parse_dir_item(data, ilen, cnt, dents, dnames)) return true;
                           for (size_t i = 0u; i < dents.size(); ++i) {
                               const DirEntry& e = dents[i];
                               if ((e.state & kDehVisibleBit) == 0u) continue;
                               if (e.deh_offset == kDotOffset || e.deh_offset == kDotDotOffset) continue;
                               InoPair* target = find_inopair(inodes, e.dir_id, e.objectid);
                               if (target) {
                                   ++target->refs;
                               } else {
                                   const uint32_t noff = static_cast<uint32_t>(bad_names.size());
                                   if (!bad_names.append(dnames.data() + e.name_off, e.name_len)) return false;
                                   if (!bad_ents.push(BadEnt{k.dir_id, k.objectid, noff, e.name_len})) return false;
                               }
                           }
                           return true;
                       })) {
        return false;
    }

    for (size_t i = 0u; i < bad_ents.size(); ++i) {
        Inode parent{};
        if (fs.read_inode(bad_ents[i].d_dir, bad_ents[i].d_oid, &parent)) {
            (void)fs.remove_dir_entry(parent, bad_names.data() + bad_ents[i].name_off, bad_ents[i].name_len);
        }
    }

    // Reattach any unreferenced non-root inodes with nlink > 0 into /lost+found.
    Inode lost_found{};
    bool have_lf = false;
    for (size_t i = 0u; i < inodes.size(); ++i) {
        if (inodes[i].dir_id == kRootParentDirId && inodes[i].oid == kRootObjectId) continue;
        if (inodes[i].refs > 0u) continue;
        Inode orph{};
        if (!fs.read_inode(inodes[i].dir_id, inodes[i].oid, &orph) || orph.nlink == 0u) continue;
        if (!have_lf) {
            if (!fs.lookup(fs.root_inode, "lost+found", 10u, &lost_found)) {
                if (!fs.create_entry(fs.root_inode, "lost+found", 10u, 0040755u, 0u, 0u, &lost_found)) return false;
            }
            have_lf = lost_found.is_dir;
        }
        if (!have_lf) continue;
        char lname[24]{};
        size_t lp = 0u;
        const char* pfx = "lost_";
        while (pfx[lp]) { lname[lp] = pfx[lp]; ++lp; }
        lp += ReiserFs::fmt_hex_u32(lname + lp, orph.objectid);
        lname[lp] = '\0';
        if (fs.add_dir_entry(lost_found, lname, lp, orph.dir_id, orph.objectid)) {
            if (orph.is_dir) {
                (void)fs.update_dotdot(orph, lost_found.dir_id, lost_found.objectid);
                ++lost_found.nlink;
                (void)fs.write_inode(lost_found);
            }
        }
    }

    fs.fs_state = 0u;
    fs.umount_state = kUmountValid;
    fs.sb_dirty = true;
    fs.dirty = true;
    return fs.commit_transaction();
}

} // namespace fsck_detail

inline int check_volume(const usr::VolumeIo& io, bool repair, uint64_t now, bool rebuild_tree = false) {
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

    if (!fsck_detail::load_sb_for_fsck(fs, repair || rebuild_tree)) {
        tell("reiserfs: superblock is invalid");
        return usr::kFsckDamaged;
    }

    // 1. Verify S+ tree structure, key ordering, separators, and free space counters.
    usr::Vec<uint32_t> tree_nodes;
    const bool root_ok = fs.root_block < fs.block_count &&
                         fs.tree_height >= 2u && fs.tree_height <= kMaxTreeHeight &&
                         fs.verify_tree(&tree_nodes) &&
                         fs.read_inode(kRootParentDirId, kRootObjectId, &fs.root_inode) &&
                         fs.root_inode.is_dir;

    if (!root_ok || rebuild_tree) {
        if (!repair && !rebuild_tree) {
            tell("reiserfs: S+ tree structural error (use fsck.reiserfs -y or --rebuild-tree)");
            return usr::kFsckDamaged;
        }
        tell("reiserfs: rebuilding S+ tree from intact leaves...");
        if (!fsck_detail::rebuild_tree_from_leaves(fs)) {
            tell("reiserfs: --rebuild-tree failed");
            return usr::kFsckFailed;
        }
        tell("reiserfs: S+ tree rebuilt cleanly");
        return usr::kFsckRepaired;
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
    bool has_safe_links = false;
    (void)fs.scan_items(Key{0u, 0u, 0ULL, 0u}, Key{0xFFFFFFFFu, 0xFFFFFFFFu, ~0ULL >> 4, 15u},
                        [&](const Key& k, uint16_t cnt, uint16_t, const uint8_t* data, uint16_t ilen) {
                            if (k.dir_id == kSafeLinkDirId) {
                                has_safe_links = true;
                                return true;
                            }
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
    if (dup_blk || bad_items) {
        if (repair) {
            tell("reiserfs: item or block corruption detected; rebuilding S+ tree...");
            return fsck_detail::rebuild_tree_from_leaves(fs) ? usr::kFsckRepaired : usr::kFsckFailed;
        }
        tell(dup_blk ? "reiserfs: duplicate or out-of-range block reference" : "reiserfs: corrupt indirect or directory item");
        return usr::kFsckDamaged;
    }

    if (has_safe_links && repair) {
        fs.read_only = false;
        if (!fs.finish_unfinished()) return usr::kFsckFailed;
        // Re-scan after orphan cleanup!
        return check_volume(io, true, now, false) == usr::kFsckClean ? usr::kFsckRepaired : usr::kFsckFailed;
    }

    // 3. Compare on-disk bitmaps and free_blocks counter against expected map; repair if -y.
    uint32_t exp_free = 0u;
    for (uint32_t b = 0u; b < fs.block_count; ++b) {
        if (!test_exp(b)) ++exp_free;
    }

    bool bmap_mismatch = (fs.free_blocks != exp_free) || (fs.fs_state != 0u) || has_safe_links;
    usr::Vec<uint8_t> on_disk, rebuilt;
    if (!on_disk.resize(fs.blocksize) || !rebuilt.resize(fs.blocksize)) return usr::kFsckFailed;

    if (repair) fs.read_only = false;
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
            tell("reiserfs: block bitmap, orphan safe-links, or free block count mismatch");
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
