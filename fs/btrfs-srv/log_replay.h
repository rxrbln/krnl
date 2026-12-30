// Replay of the log tree, in which Linux stores what fsync() writes between two commits
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "btrfs.h"

namespace btrfs {

// The log of a subvolume has items as they are to be in its tree, and which parts of directories it has all entries of.
struct LogReplay {
    BtrfsFs& fs;
    TreeRoot& tree;
    const TreeRoot& log;
    usr::Vec<BtrfsKey> keys{};
    usr::Vec<uint64_t> skipped{}; // inodes that had no name anymore
    usr::Vec<uint64_t> touched{}; // inodes that get or lose names or data

    struct Entry {
        uint64_t index;
        uint64_t id;
        size_t   name; // where it is in the names
        size_t   len;
    };

    bool exists(uint64_t ino) {
        BtrfsInode n{};
        return fs.read_inode(tree, ino, &n);
    }

    bool touch(uint64_t ino) { return touched.push(ino) || fs.abort_changes("no memory"); }

    size_t first_from(const BtrfsKey& key) const {
        size_t lo = 0, hi = keys.size();
        while (lo < hi) {
            const size_t mid = (lo + hi) / 2u;
            if (cmp_key(keys[mid], key) < 0) lo = mid + 1u;
            else hi = mid;
        }
        return lo;
    }

    bool is_skipped(uint64_t ino) const {
        for (const uint64_t s : skipped) {
            if (s == ino) return true;
        }
        return false;
    }

    static uint8_t type_of(uint32_t mode) {
        return mode_to_ft(mode);
    }

    bool unlink(uint64_t dir, uint64_t ino, const char* name, size_t len, uint64_t index) {
        return touch(ino) && fs.remove_dir_entry(tree, dir, ino, name, len, index);
    }

    // What has a name or a place in a directory that an inode is to get
    bool clear_place(uint64_t dir, const char* name, size_t len, uint64_t index) {
        DirEntry e{};
        if (fs.dir_lookup(tree, dir, name, len, &e, true) && (e.is_subvol ? !fs.abort_changes("subvolume in the way of a file") : !unlink(dir, e.id, name, len, e.index))) return false;
        usr::Vec<uint8_t> raw;
        if (!fs.read_item(tree, BtrfsKey{dir, kKeyDirIndex, index}, raw) || raw.size() < kDirItemHeaderSize) return true;
        e = BtrfsFs::decode_entry(raw.data(), index);
        const size_t other = rd_le16(raw.data() + 0x1B);
        if (e.is_subvol || kDirItemHeaderSize + other > raw.size()) return fs.abort_changes("directory entry in the way of a file");
        return unlink(dir, e.id, reinterpret_cast<const char*>(raw.data() + kDirItemHeaderSize), other, index);
    }

    bool drop_xattrs(uint64_t ino) {
        usr::Vec<BtrfsKey> items;
        usr::Vec<uint8_t> now, want, kept;
        if (!fs.btree_scan(tree.bytenr, BtrfsKey{ino, kKeyXattrItem, 0}, BtrfsKey{ino, kKeyXattrItem, ~0ULL}, [&](const BtrfsKey& k, const uint8_t*, size_t) {
                return items.push(k);
            }) || items.failed()) return fs.abort_changes("unreadable attributes");
        for (const BtrfsKey& k : items) {
            if (!fs.read_item(tree, k, now)) return fs.abort_changes("unreadable attributes");
            (void)fs.read_item(log, k, want);
            kept.clear();
            (void)BtrfsFs::each_entry(now.data(), now.size(), [&](const uint8_t* entry, size_t size, const uint8_t* name, size_t len) {
                const bool gone = BtrfsFs::each_entry(want.data(), want.size(), [&](const uint8_t*, size_t, const uint8_t* n, size_t n_len) {
                    return !BtrfsFs::is_name(n, n_len, reinterpret_cast<const char*>(name), len);
                });
                if (!gone) (void)kept.append(entry, size);
                return true;
            });
            if (kept.failed()) return fs.abort_changes("no memory");
            if (kept.size() != now.size() && !fs.change_item(tree, k, kept.empty() ? nullptr : kept.data(), static_cast<uint32_t>(kept.size()))) return false;
        }
        return true;
    }

    // Removes the entries between two places of a directory that the log does not have, or all.
    bool drop_entries(uint64_t dir, uint64_t from, uint64_t to, bool all) {
        usr::Vec<Entry> entries;
        usr::Vec<char> names;
        usr::Vec<uint8_t> raw;
        if (!fs.btree_scan(tree.bytenr, BtrfsKey{dir, kKeyDirIndex, from}, BtrfsKey{dir, kKeyDirIndex, to}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
                return BtrfsFs::each_entry(data, size, [&](const uint8_t* entry, size_t, const uint8_t* name, size_t len) {
                    const DirEntry e = BtrfsFs::decode_entry(entry, k.offset);
                    if (!e.is_subvol) (void)entries.push(Entry{k.offset, e.id, names.size(), len}), (void)names.append(reinterpret_cast<const char*>(name), len);
                    return true;
                });
            }) || entries.failed() || names.failed()) return fs.abort_changes("unreadable directory");
        for (const Entry& e : entries) {
            const char* const name = names.data() + e.name;
            if (!all && fs.read_item(log, BtrfsKey{dir, kKeyDirIndex, e.index}, raw) &&
                !BtrfsFs::each_entry(raw.data(), raw.size(), [&](const uint8_t*, size_t, const uint8_t* n, size_t len) {
                    return !BtrfsFs::is_name(n, len, name, e.len);
                })) continue;
            if (!room() || !unlink(dir, e.id, name, e.len, e.index)) return false;
        }
        return true;
    }

    bool drop_entries(uint64_t dir) {
        usr::Vec<uint8_t> end;
        for (size_t i = first_from(BtrfsKey{dir, kKeyDirLogIndex, 0}); i < keys.size() && keys[i].objectid == dir && keys[i].type == kKeyDirLogIndex; ++i) {
            const BtrfsKey k = keys[i];
            if (!fs.read_item(log, k, end) || end.size() < 8u) return fs.abort_changes("unreadable log");
            if (!drop_entries(dir, k.offset, rd_le64(end.data()), false)) return false;
        }
        return true;
    }

    bool room() { return fs.make_room() || fs.abort_changes("no space to replay the log tree"); }

    bool replay_inode(const BtrfsKey& k, uint8_t* raw) {
        const uint64_t ino = k.objectid, size = rd_le64(raw + 0x10);
        const uint32_t mode = rd_le32(raw + 0x34);
        const bool is_dir = (mode & 0170000u) == 0040000u, is_file = (mode & 0170000u) == 0100000u;
        if (!drop_xattrs(ino) || (is_dir && exists(ino) && !drop_entries(ino))) return false;

        uint8_t old[kInodeItemSize]{};
        const bool there = fs.read_inode_raw(tree, ino, old);
        const uint32_t old_type = rd_le32(old + 0x34) & 0170000u;
        if (there && rd_le64(raw) == 0) { // only logged to exist: it is as it was, except for this
            if (is_file && old_type == 0100000u && size != 0) wr_le64(old + 0x10, size);
            __builtin_memcpy(raw, old, kInodeItemSize);
        } else {
            if (rd_le64(raw) == 0) wr_le64(raw, fs.generation);
            wr_le64(raw + 0x18, there ? rd_le64(old + 0x18) : 0u); // Linux does not set how much data it has
            if (is_dir) wr_le64(raw + 0x10, there && old_type == 0040000u ? rd_le64(old + 0x10) : 0u); // follows its entries
        }
        if (!fs.change_item(tree, BtrfsKey{ino, kKeyInodeItem, 0}, raw, kInodeItemSize)) return false;
        if (is_file) {
            usr::Vec<BtrfsFs::OldExtent> exts;
            fs.collect_extents(tree, ino, exts);
            const uint64_t mask = fs.sectorsize - 1u;
            if (exts.failed() || !fs.punch_extents(tree, ino, exts, (rd_le64(raw + 0x10) + mask) & ~mask, ~0ULL)) return false;
        }
        return touch(ino);
    }

    bool replay_entry(const BtrfsKey& k, const usr::Vec<uint8_t>& raw) {
        const uint64_t dir = k.objectid;
        if (raw.size() < kDirItemHeaderSize || kDirItemHeaderSize + rd_le16(raw.data() + 0x1B) > raw.size()) return fs.abort_changes("invalid log");
        const DirEntry e = BtrfsFs::decode_entry(raw.data(), k.offset);
        const char* const name = reinterpret_cast<const char*>(raw.data() + kDirItemHeaderSize);
        const size_t len = rd_le16(raw.data() + 0x1B);
        BtrfsKey ref{};
        usr::Vec<uint8_t> rest;
        DirEntry now{};
        // The log of a directory does not have all the files in it; a name in the log of a file is added with it.
        if (e.is_subvol || !exists(dir) || !exists(e.id)) return true;
        if (fs.dir_lookup(tree, dir, name, len, &now) && now.id == e.id && !now.is_subvol) return true;
        if (!clear_place(dir, name, len, k.offset)) return false;
        if (fs.find_inode_ref(log, e.id, dir, name, len, &ref, rest)) return true;
        return fs.add_dir_items(tree, dir, BtrfsKey{e.id, kKeyInodeItem, 0}, e.type, name, len, k.offset) &&
               fs.add_inode_ref(tree, e.id, dir, name, len, k.offset) && touch(e.id);
    }

    bool replay_names(const BtrfsKey& k, const usr::Vec<uint8_t>& raw) {
        const uint64_t ino = k.objectid;
        BtrfsInode n{};
        if (k.type == kKeyInodeRef && k.offset == ino) return true; // ".." of a subvolume
        if (!fs.read_inode(tree, ino, &n)) return fs.abort_changes("names in the log without their inode");
        usr::Vec<uint8_t> old, kept;
        bool ok = true;
        (void)fs.read_item(tree, k, old);
        (void)BtrfsFs::each_name(k, old.data(), old.size(), [&](const BtrfsFs::NameRef& o) {
            const char* const name = reinterpret_cast<const char*>(o.name);
            const bool gone = BtrfsFs::each_name(k, raw.data(), raw.size(), [&](const BtrfsFs::NameRef& w) {
                return w.dir != o.dir || !BtrfsFs::is_name(w.name, w.len, name, o.len);
            });
            if (gone && exists(o.dir)) ok = unlink(o.dir, ino, name, o.len, o.index);
            return ok;
        });
        ok = ok && BtrfsFs::each_name(k, raw.data(), raw.size(), [&](const BtrfsFs::NameRef& w) {
            if (!exists(w.dir)) return true;
            const char* const name = reinterpret_cast<const char*>(w.name);
            DirEntry now{};
            (void)kept.append(w.raw, w.size);
            if (fs.dir_lookup(tree, w.dir, name, w.len, &now, true) && now.id == ino && !now.is_subvol && now.index == w.index) return true;
            return clear_place(w.dir, name, w.len, w.index) &&
                   fs.add_dir_items(tree, w.dir, BtrfsKey{ino, kKeyInodeItem, 0}, type_of(n.mode), name, w.len, w.index);
        });
        if (!ok || kept.failed()) return fs.aborted ? false : fs.abort_changes("cannot add names of the log");
        if (kept.empty() ? !fs.remove_item(tree, k) && fs.aborted : !fs.change_item(tree, k, kept.data(), static_cast<uint32_t>(kept.size()))) return false;
        return touch(ino);
    }

    bool replay_sums(uint64_t start, uint64_t end) {
        const uint32_t cs = csum_bytes_for(fs.csum_type);
        const uint64_t reach = uint64_t{fs.nodesize} / cs * fs.sectorsize;
        usr::Vec<uint8_t> sums;
        for (size_t i = first_from(BtrfsKey{kExtentCsumObjectId, kKeyExtentCsum, start > reach ? start - reach : 0u}); i < keys.size() && keys[i].offset < end; ++i) {
            const BtrfsKey k = keys[i];
            if (k.type != kKeyExtentCsum || k.objectid != kExtentCsumObjectId) break;
            if (!fs.read_item(log, k, sums)) return fs.abort_changes("unreadable log");
            const uint64_t k_end = k.offset + sums.size() / cs * fs.sectorsize;
            const uint64_t from = k.offset > start ? k.offset : start, to = k_end < end ? k_end : end;
            if (from >= to) continue;
            if (!fs.remove_csums(from, to - from) ||
                !fs.change_item(fs.csum_root, BtrfsKey{kExtentCsumObjectId, kKeyExtentCsum, from}, sums.data() + (from - k.offset) / fs.sectorsize * cs,
                                static_cast<uint32_t>((to - from) / fs.sectorsize * cs))) return false;
        }
        return true;
    }

    bool replay_extent(const BtrfsKey& k, const usr::Vec<uint8_t>& raw) {
        const uint64_t ino = k.objectid, start = k.offset, mask = fs.sectorsize - 1u;
        const uint8_t type = raw.size() >= kExtentInlineOffset ? raw[kExtentType] : 255u;
        if (type > kExtentPrealloc || (type != kExtentInline && raw.size() < kExtentRegSize)) return fs.abort_changes("invalid log");
        usr::Vec<BtrfsFs::OldExtent> exts;
        fs.collect_extents(tree, ino, exts);
        if (exts.failed()) return fs.abort_changes("no memory");
        if (type == kExtentInline) {
            const uint64_t ram_bytes = rd_le64(raw.data() + 0x08);
            if (ram_bytes > ~uint64_t{0} - start || start + ram_bytes > ~uint64_t{0} - mask) return fs.abort_changes("invalid log");
            return fs.punch_extents(tree, ino, exts, start, (start + ram_bytes + mask) & ~mask) &&
                   fs.change_item(tree, k, raw.data(), static_cast<uint32_t>(raw.size())) && touch(ino);
        }
        const Extent e{rd_le64(raw.data() + kExtentDiskBytenr), rd_le64(raw.data() + kExtentDiskBytes), false, 0};
        const uint64_t skip = rd_le64(raw.data() + kExtentOffset), len = rd_le64(raw.data() + kExtentBytes);
        if (len > ~uint64_t{0} - start || e.len > ~uint64_t{0} - e.start) return fs.abort_changes("invalid log");
        const bool packed = raw[kExtentCompression] != 0;
        const uint64_t bound = packed ? rd_le64(raw.data() + kExtentRamBytes) : e.len;
        if (e.start != 0 && (skip > bound || len > bound - skip)) return fs.abort_changes("invalid log");
        for (const BtrfsFs::OldExtent& o : exts) {
            if (o.file_off == start && o.type == type && __builtin_memcmp(o.raw, raw.data(), kExtentRegSize) == 0) return true;
        }
        // The new reference comes first: without any the checksums would go, and the log only has those of new data.
        if (e.start != 0) {
            const ExtentRef ref{kKeyExtentDataRef, tree.objectid, ino, start - skip};
            BtrfsKey key{};
            usr::Vec<uint8_t> item;
            if (!(fs.find_extent(e, &key, item) ? fs.change_ref(e, ref, true) : fs.add_data_extent(e.start, e.len, ref))) return false;
        }
        if (!fs.punch_extents(tree, ino, exts, start, start + len)) return false;
        if ((e.start != 0 || (fs.incompat_flags & kIncompatNoHoles) == 0) && !fs.change_item(tree, k, raw.data(), static_cast<uint32_t>(raw.size()))) return false;
        return (e.start == 0 || replay_sums(packed ? e.start : e.start + skip, packed ? e.start + e.len : e.start + skip + len)) && touch(ino);
    }

    // The items say how many names and how much data an inode has. One without a name goes.
    bool settle_inode(uint64_t ino) {
        BtrfsInode n{};
        if (!fs.read_inode(tree, ino, &n)) return true;
        const uint32_t nlink = n.nlink;
        const uint64_t nbytes = n.nbytes;
        n.nlink = 0;
        if (!fs.btree_scan(tree.bytenr, BtrfsKey{ino, kKeyInodeRef, 0}, BtrfsKey{ino, kKeyInodeExtref, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
                return BtrfsFs::each_name(k, data, size, [&](const BtrfsFs::NameRef&) { return ++n.nlink != 0; });
            })) return fs.abort_changes("unreadable inode");
        if (n.nlink == 0) return (!n.is_dir || drop_entries(ino, 0, ~0ULL, true)) && fs.drop_inode(tree, ino);
        if (!n.is_dir) {
            usr::Vec<BtrfsFs::OldExtent> exts;
            fs.collect_extents(tree, ino, exts);
            n.nbytes = BtrfsFs::bytes_of(exts);
        }
        return (n.nlink == nlink && n.nbytes == nbytes) || fs.write_inode_item(n);
    }

    bool run() {
        if (!fs.btree_scan(log.bytenr, BtrfsKey{0, 0, 0}, BtrfsKey{~0ULL, 255u, ~0ULL}, [&](const BtrfsKey& k, const uint8_t*, size_t) {
                return keys.push(k);
            }) || keys.failed()) return fs.abort_changes("unreadable log");
        usr::Vec<uint8_t> raw;
        for (int stage = 0; stage < 3; ++stage) { // inodes, entries of directories, and what refers to them
            for (const BtrfsKey& k : keys) {
                const bool wanted = stage == 0 ? k.type == kKeyInodeItem : stage == 1 ? k.type == kKeyDirIndex
                    : k.type == kKeyXattrItem || k.type == kKeyInodeRef || k.type == kKeyInodeExtref || k.type == kKeyExtentData;
                if (!wanted || is_skipped(k.objectid)) continue;
                if (!room()) return false;
                if (!fs.read_item(log, k, raw)) return fs.abort_changes("unreadable log");
                bool ok = false;
                if (k.type == kKeyInodeItem) {
                    if (raw.size() < kInodeItemSize) return fs.abort_changes("invalid log");
                    ok = rd_le32(raw.data() + 0x28) == 0 ? skipped.push(k.objectid) : replay_inode(k, raw.data());
                } else if (k.type == kKeyDirIndex) {
                    ok = replay_entry(k, raw);
                } else if (k.type == kKeyExtentData) {
                    ok = replay_extent(k, raw);
                } else if (k.type == kKeyXattrItem) {
                    ok = fs.change_item(tree, k, raw.data(), static_cast<uint32_t>(raw.size()));
                } else {
                    ok = replay_names(k, raw);
                }
                if (!ok) return false;
            }
        }
        for (size_t i = 0; i < touched.size(); ++i) { // more come from directories that go
            const uint64_t ino = touched[i];
            if (!room() || !settle_inode(ino)) return false;
        }
        return true;
    }
};

// The nodes of the log are not in the extent tree, nor is the data that only the log refers to.
inline bool BtrfsFs::reserve_log_nodes(uint64_t at, uint8_t level, bool allow_sublog) {
    usr::Vec<uint8_t> node;
    if (level >= kMaxTreeLevel || !node.resize(nodesize) || !read_node(at, node.data()) || !verify_csum(csum_type, node.data(), nodesize) ||
        node[kNodeLevel] != level || rd_le64(node.data() + kNodeGeneration) != generation + 1u || !add_used_range(at, nodesize)) return false;
    const uint32_t n = rd_le32(node.data() + kNodeCount);
    if (kHeaderSize + uint64_t{n} * (level ? kKeyPtrSize : kItemSize) > nodesize) return false;
    for (uint32_t i = 0; i < n; ++i) {
        const uint8_t* const p = node.data() + kHeaderSize + size_t{i} * (level ? kKeyPtrSize : kItemSize);
        if (level != 0) {
            if (!reserve_log_nodes(rd_le64(p + 17), static_cast<uint8_t>(level - 1u), allow_sublog)) return false;
            continue;
        }
        const BtrfsKey k = read_key(p);
        const uint64_t off = rd_le32(p + 17), size = rd_le32(p + 21);
        if (kHeaderSize + off + size > nodesize) return false;
        const uint8_t* const data = node.data() + kHeaderSize + off;
        TreeRoot log{};
        if (k.objectid == kTreeLogObjectId && k.type == kKeyRootItem) {
            if (!allow_sublog || !decode_root(k.objectid, data, size, &log) || !reserve_log_nodes(log.bytenr, log.level, false)) return false;
        } else if (k.type == kKeyExtentData && size >= kExtentRegSize && data[kExtentType] != kExtentInline && rd_le64(data + kExtentDiskBytenr) != 0) {
            if (!add_used_range(rd_le64(data + kExtentDiskBytenr), rd_le64(data + kExtentDiskBytes))) return false;
        }
    }
    return true;
}

inline bool BtrfsFs::reserve_log() {
    const uint64_t at = rd_le64(sb_raw + kSuperLogRoot);
    return at == 0 || reserve_log_nodes(at, sb_raw[kSuperLogLevel], true);
}

// All in one transaction, which ends with the log gone from the superblock. Before that the volume is as it was.
inline bool BtrfsFs::replay_log() {
    log_msg("btrfs: replaying the log tree");
    replaying = true;
    usr::Vec<TreeRoot> logs;
    usr::Vec<uint64_t> ids;
    if (!btree_scan(rd_le64(sb_raw + kSuperLogRoot), BtrfsKey{kTreeLogObjectId, kKeyRootItem, 0}, BtrfsKey{kTreeLogObjectId, kKeyRootItem, ~0ULL},
                    [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
                        TreeRoot log{};
                        return decode_root(k.objectid, data, size, &log) && logs.push(log) && ids.push(k.offset);
                    }) || logs.failed() || ids.failed()) return abort_changes("unreadable log");
    for (size_t i = 0; i < logs.size(); ++i) {
        TreeRoot& tree = tree_of(ids[i]);
        if (tree.bytenr == 0 || tree.refs == 0) continue; // removed since then
        LogReplay replay{*this, tree, logs[i]};
        if (!replay.run()) return false;
    }
    return own_path(top(), BtrfsKey{}, 0) && commit_transaction();
}

} // namespace btrfs
