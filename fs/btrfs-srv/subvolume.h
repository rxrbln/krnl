// Subvolumes and snapshots of BtrfsFs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "btrfs.h"

namespace btrfs {

// The directory entry of a subvolume, and in the root tree the references between it and the subvolume of the directory
inline bool BtrfsFs::link_subvol(const BtrfsInode& dir, const char* name, size_t nlen, uint64_t id) {
    TreeRoot& tree = tree_of(dir);
    const uint64_t index = next_dir_index(tree, dir.ino);
    usr::Vec<uint8_t> ref;
    if (!ref.resize(kRootRefHeaderSize + nlen)) return abort_changes("no memory");
    wr_le64(ref.data(), dir.ino);
    wr_le64(ref.data() + 0x08, index);
    wr_le16(ref.data() + 0x10, static_cast<uint16_t>(nlen));
    __builtin_memcpy(ref.data() + kRootRefHeaderSize, name, nlen);
    const auto size = static_cast<uint32_t>(ref.size());
    return add_dir_items(tree, dir.ino, BtrfsKey{id, kKeyRootItem, ~0ULL}, kFtDir, name, nlen, index) &&
           change_item(root_tree, BtrfsKey{id, kKeyRootBackref, dir.root}, ref.data(), size) &&
           change_item(root_tree, BtrfsKey{dir.root, kKeyRootRef, id}, ref.data(), size);
}

inline bool BtrfsFs::unlink_subvol(const BtrfsInode& dir, const char* name, size_t nlen, const DirEntry& entry) {
    return remove_dir_items(tree_of(dir), dir.ino, name, nlen, entry.index) &&
           remove_item(root_tree, BtrfsKey{entry.id, kKeyRootBackref, dir.root}) &&
           remove_item(root_tree, BtrfsKey{dir.root, kKeyRootRef, entry.id});
}

inline bool BtrfsFs::change_uuid(const uint8_t* uuid, uint8_t type, uint64_t id, bool more) {
    const BtrfsKey key{rd_le64(uuid), type, rd_le64(uuid + 8)};
    if (uuid_root.bytenr == 0 || (key.objectid == 0 && key.offset == 0)) return true;
    usr::Vec<uint8_t> old, kept;
    (void)read_item(uuid_root, key, old);
    for (size_t at = 0; at + 8u <= old.size(); at += 8u) {
        if (rd_le64(old.data() + at) != id) (void)kept.append(old.data() + at, 8u);
    }
    uint8_t raw[8];
    wr_le64(raw, id);
    if (more) (void)kept.append(raw, sizeof(raw));
    if (kept.failed()) return abort_changes("no memory");
    if (kept.empty()) return old.empty() || remove_item(uuid_root, key);
    return change_item(uuid_root, key, kept.data(), static_cast<uint32_t>(kept.size()));
}

inline bool BtrfsFs::create_subvol(const BtrfsInode& dir, const char* name, size_t nlen, uint32_t mode, uint32_t uid, uint32_t gid) {
    DirEntry there{};
    uint8_t raw[kRootItemSize]{};
    if (!can_change(dir) || nlen == 0 || nlen > 255u || !make_room() || dir_lookup(tree_of(dir), dir.ino, name, nlen, &there) ||
        !io.random || !io.random(io.ctx, raw + kRootItemUuid, kUuidSize)) return false;
    TreeRoot t{};
    t.objectid = next_id(root_tree);
    if (!start_tree(t) ||
        !subvols.push(t)) return abort_changes("cannot make a tree");

    init_root_item(raw, kFirstFreeObjectId);
    if (!change_item(root_tree, BtrfsKey{t.objectid, kKeyRootItem, 0}, raw, sizeof(raw)) ||
        !change_uuid(raw + kRootItemUuid, kKeyUuidSubvol, t.objectid, true)) return false;

    BtrfsInode n{};
    n.ino = kFirstFreeObjectId;
    n.root = t.objectid;
    n.nlink = 1u;
    n.uid = uid;
    n.gid = gid;
    n.mode = 0040000u | (mode & 07777u);
    n.mtime_sec = n.ctime_sec = now_sec();
    n.flags = dir.flags & (kInodeCompress | kInodeNoCompress);
    return write_inode_item(n) && inherit_compression(dir, n) && add_inode_ref(tree_of(n), n.ino, n.ino, "..", 2, 0) && link_subvol(dir, name, nlen, t.objectid);
}

// In a transaction of its own: nothing changes the nodes that it made before they can be told from those that are shared.
inline bool BtrfsFs::create_snapshot(uint64_t source, const BtrfsInode& dir, const char* name, size_t nlen, bool is_read_only) {
    DirEntry there{};
    uint8_t uuid[kUuidSize];
    if (!can_change(dir) || nlen == 0 || nlen > 255u || tree_of(source).bytenr == 0 || tree_of(source).refs == 0 ||
        dir_lookup(tree_of(dir), dir.ino, name, nlen, &there) || !io.random || !io.random(io.ctx, uuid, sizeof(uuid)) ||
        !make_room() || !commit_transaction()) return false;

    TreeRoot& from = tree_of(source);
    if (!own_path(from, BtrfsKey{}, 0)) return false;
    from.last_snapshot = generation;
    from.dirty = true;
    TreeRoot t = from;
    t.objectid = next_id(root_tree);
    t.bytes_used -= nodesize;
    t.flags = is_read_only ? kSubvolReadOnly : 0u;
    usr::Vec<uint8_t> node, raw;
    if (!node.resize(nodesize)) return abort_changes("no memory");
    if (!read_node(from.bytenr, node.data())) return abort_changes("unreadable tree");
    const BtrfsKey first = rd_le32(node.data() + kNodeCount) ? read_key(node.data() + kHeaderSize) : BtrfsKey{};
    if (!change_refs_in(node.data(), false, t.objectid, true)) return false;
    if (!add_node(t, first, t.level, &t.bytenr) || !write_cow_node(node.data(), t.bytenr, t.objectid, rd_le32(node.data() + kNodeCount), t.level))
        return abort_changes("cannot copy the root of a tree");

    if (!btree_scan(root_tree.bytenr, BtrfsKey{source, kKeyRootItem, 0}, BtrfsKey{source, kKeyRootItem, ~0ULL}, [&](const BtrfsKey&, const uint8_t* data, size_t size) {
            (void)raw.append(data, size);
            return false;
        }) || raw.empty() || (raw.size() < kRootItemSize && !raw.resize(kRootItemSize))) return abort_changes("unreadable root item");
    wr_le64(raw.data() + kRootFlags, t.flags);
    __builtin_memcpy(raw.data() + kRootItemParent, raw.data() + kRootItemUuid, kUuidSize);
    __builtin_memcpy(raw.data() + kRootItemUuid, uuid, kUuidSize);
    wr_le64(raw.data() + kRootMadeTransid, generation);
    __builtin_memset(raw.data() + kRootMadeTime, 0, 12);
    wr_le64(raw.data() + kRootMadeTime, now_sec());
    if (!is_read_only) { // it is not what was received anymore: received_uuid, stransid, rtransid, stime, rtime
        __builtin_memset(raw.data() + kRootItemReceived, 0, kUuidSize);
        __builtin_memset(raw.data() + kRootSentTransid, 0, 16);
        __builtin_memset(raw.data() + kRootSentTime, 0, 24);
    }
    if (!subvols.push(t)) return abort_changes("no memory"); // "from" is not valid from here on
    if (!change_item(root_tree, BtrfsKey{t.objectid, kKeyRootItem, generation}, raw.data(), static_cast<uint32_t>(raw.size())) ||
        !change_uuid(uuid, kKeyUuidSubvol, t.objectid, true) || !link_subvol(dir, name, nlen, t.objectid) || !commit_transaction()) return false;
    return drop_orphans(tree_of(t.objectid)); // of the source, in a read-only snapshot as well
}

inline bool BtrfsFs::has_subvols(uint64_t id) {
    bool any = false;
    return !btree_scan(root_tree.bytenr, BtrfsKey{id, kKeyRootRef, 0}, BtrfsKey{id, kKeyRootRef, ~0ULL}, [&](const BtrfsKey&, const uint8_t*, size_t) {
        any = true;
        return false;
    }) || any;
}

inline uint64_t BtrfsFs::default_subvol_id() {
    DirEntry e{};
    if (dir_lookup(root_tree, root_dir_objectid, "default", 7, &e) && e.id != 0) {
        const TreeRoot& t = tree_of(e.id);
        if (t.bytenr != 0 && t.refs != 0) return e.id;
    }
    return kFsTreeObjectId;
}

inline bool BtrfsFs::is_default_subvol(uint64_t id) {
    DirEntry e{};
    return dir_lookup(root_tree, root_dir_objectid, "default", 7, &e) && e.id == id;
}

inline bool BtrfsFs::set_default_subvol(uint64_t id) {
    if (read_only || !make_room()) return false;
    const TreeRoot& t = tree_of(id);
    if (t.bytenr == 0 || t.refs == 0) return false;
    uint8_t raw[kDirItemHeaderSize + 7u];
    encode_default_subvol_dir_item(raw, id);
    return change_item(root_tree, BtrfsKey{root_dir_objectid, kKeyDirItem, btrfs_name_hash("default", 7)}, raw, sizeof(raw));
}

inline bool BtrfsFs::resolve_subvol_path(const char* path, uint64_t* id_out) {
    if (!path) return false;
    const char* p = path;
    while (*p == '/') ++p;
    size_t len = 0u;
    while (p[len]) ++len;
    while (len > 0u && p[len - 1u] == '/') --len;
    if (len == 0u) {
        *id_out = kFsTreeObjectId;
        return true;
    }
    BtrfsInode cur{};
    if (!read_inode(top(), top().dirid, &cur)) return false;
    for (size_t i = 0u; i < len;) {
        while (i < len && p[i] == '/') ++i;
        if (i >= len) break;
        size_t j = i;
        while (j < len && p[j] != '/') ++j;
        const size_t clen = j - i;
        if (clen == 1u && p[i] == '.') { i = j; continue; }
        if (clen == 2u && p[i] == '.' && p[i + 1u] == '.') return false;
        BtrfsInode next{};
        if (!lookup(cur, p + i, clen, &next) || !next.is_dir) return false;
        cur = next;
        i = j;
    }
    const TreeRoot& t = tree_of(cur);
    if (t.bytenr == 0 || t.refs == 0 || cur.ino != t.dirid) return false;
    *id_out = cur.root;
    return true;
}

inline bool BtrfsFs::select_mount_subvol(const MountOpts& opts, uint64_t* id_out) {
    if (opts.has_subvolid) {
        if (opts.subvolid == 0) return false;
        const TreeRoot& t = tree_of(opts.subvolid);
        if (t.bytenr == 0 || t.refs == 0) return false;
        if (opts.subvol != nullptr) {
            uint64_t path_id = 0;
            if (!resolve_subvol_path(opts.subvol, &path_id) || path_id != opts.subvolid) return false;
        }
        *id_out = opts.subvolid;
        return true;
    }
    if (opts.subvol != nullptr) return resolve_subvol_path(opts.subvol, id_out);
    *id_out = default_subvol_id();
    return true;
}

// From the root of the volume, without a slash at the start
inline bool BtrfsFs::subvol_path(uint64_t id, usr::Vec<char>& out) {
    usr::Vec<char> path;
    const auto prepend = [&](const uint8_t* name, size_t len) {
        usr::Vec<char> all;
        const bool ok = all.append(reinterpret_cast<const char*>(name), len) && (path.empty() || (all.push('/') && all.append(path.data(), path.size())));
        path = static_cast<usr::Vec<char>&&>(all);
        return ok;
    };
    for (size_t depth = 0; id != kFsTreeObjectId; ++depth) {
        uint64_t dir = 0, root = 0;
        bool ok = false;
        if (depth > subvols.size()) return false;
        (void)btree_scan(root_tree.bytenr, BtrfsKey{id, kKeyRootBackref, 0}, BtrfsKey{id, kKeyRootBackref, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
            if (size <= kRootRefHeaderSize) return false;
            dir = rd_le64(data);
            root = k.offset;
            ok = prepend(data + kRootRefHeaderSize, size - kRootRefHeaderSize);
            return false;
        });
        if (!ok) return false;
        const TreeRoot& tree = tree_of(root);
        while (dir != tree.dirid) {
            uint64_t parent = dir;
            ok = false;
            for (uint8_t type = kKeyInodeRef; type <= kKeyInodeExtref && !ok; ++type) {
                (void)btree_scan(tree.bytenr, BtrfsKey{dir, type, 0}, BtrfsKey{dir, type, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
                    return each_name(k, data, size, [&](const NameRef& n) {
                        parent = n.dir;
                        ok = prepend(n.name, n.len);
                        return false;
                    });
                });
            }
            if (!ok || parent == dir || path.size() > (1u << 20)) return false;
            dir = parent;
        }
        id = root;
    }
    out = static_cast<usr::Vec<char>&&>(path);
    return true;
}

// Takes the subvolume out of its directory. drop_some() removes what is in it.
inline bool BtrfsFs::delete_subvol(const BtrfsInode& dir, const char* name, size_t nlen) {
    DirEntry e{};
    if (!can_change(dir) || !dir_lookup(tree_of(dir), dir.ino, name, nlen, &e, true) || !e.is_subvol || !has_subvol(dir, e, name, nlen)) return false;
    TreeRoot& tree = tree_of(e.id);
    usr::Vec<uint8_t> raw;
    if (tree.refs == 0 || e.id == mounted_subvol || has_subvols(e.id) || is_default_subvol(e.id) || !make_room_to_remove(tree_of(dir))) return false;
    if (!btree_scan(root_tree.bytenr, BtrfsKey{e.id, kKeyRootItem, 0}, BtrfsKey{e.id, kKeyRootItem, ~0ULL}, [&](const BtrfsKey&, const uint8_t* data, size_t size) {
            (void)raw.append(data, size);
            return false;
        })) return abort_changes("unreadable root item");
    if (!own_path(tree, BtrfsKey{}, 0) || !unlink_subvol(dir, name, nlen, e)) return false; // the root item has the generation of the root
    if (raw.size() >= kRootItemSize && (!change_uuid(raw.data() + kRootItemUuid, kKeyUuidSubvol, e.id, false) ||
                                        !change_uuid(raw.data() + kRootItemReceived, kKeyUuidReceived, e.id, false))) return false;
    tree.refs = 0;
    tree.drop_progress = BtrfsKey{};
    tree.drop_level = 0;
    tree.dirty = true;
    return change_item(root_tree, BtrfsKey{kOrphanObjectId, kKeyOrphanItem, e.id}, &kNoData, 0);
}

// Before a tree goes that made nodes which others have, these nodes refer to what they have themselves.
// Goes on at convert_from; it is not finished as long as nothing is left of the number of nodes to do.
inline bool BtrfsFs::convert_nodes(const TreeRoot& tree, uint64_t at, uint8_t level, uint32_t& left) {
    usr::Vec<uint8_t> node;
    if (!node.resize(nodesize)) return abort_changes("no memory");
    if (!read_node(at, node.data()) || node[kNodeLevel] != level) return abort_changes("unreadable tree");
    if (rd_le64(node.data() + kNodeOwner) != tree.objectid) return true;
    uint64_t refs = 0;
    bool full = false;
    if (!read_sharing(node.data(), &refs, &full)) return false;
    if (!full) {
        if (!change_refs_in(node.data(), true, at, true) || !change_refs_in(node.data(), false, tree.objectid, false) || !set_full_backref(at, level)) return false;
        --left;
    }
    const uint32_t n = level ? rd_le32(node.data() + kNodeCount) : 0u;
    for (uint32_t i = 0; i < n; ++i) {
        const uint8_t* const entry = node.data() + kHeaderSize + size_t{i} * kKeyPtrSize;
        if (i + 1u < n && cmp_key(read_key(entry + kKeyPtrSize), convert_from) <= 0) continue;
        if (left == 0) {
            convert_from = read_key(entry);
            return true;
        }
        if (!convert_nodes(tree, rd_le64(entry + 17), static_cast<uint8_t>(level - 1u), left)) return false;
    }
    return true;
}

inline TreeRoot* BtrfsFs::dead_subvol() {
    for (TreeRoot& t : subvols) {
        if (t.refs == 0 && t.objectid != kFsTreeObjectId) return &t;
    }
    return nullptr;
}

// Linux removes from the start, and its nodes still have what is gone: takes that out of them.
inline bool BtrfsFs::resume_drop(TreeRoot& tree) {
    const BtrfsKey key = tree.drop_progress;
    if (key.objectid == 0) return true;
    usr::Vec<uint8_t> node, parent;
    if (tree.drop_level > tree.level || !node.resize(nodesize) || !parent.resize(nodesize)) return false;
    uint64_t at = tree.bytenr;
    for (uint8_t level = tree.level;; --level) {
        if (!read_node(at, node.data()) || node[kNodeLevel] != level || rd_le32(node.data() + kNodeCount) == 0) return abort_changes("unreadable tree");
        uint64_t refs = 0, where = 0;
        bool full = false;
        if (level != tree.level && (!read_sharing(node.data(), &refs, &full) || refs != 1u)) return aborted ? false : abort_changes("removed subvolume shares a node");
        const uint32_t skip = level ? child_slot(node.data(), key) : 0u;
        const uint64_t child = level ? rd_le64(node.data() + kHeaderSize + size_t{skip} * kKeyPtrSize + 17u) : 0u;
        if (!copy_node(tree, at, level, &where, skip)) return false;
        if (level == tree.level) {
            tree.bytenr = where;
        } else { // the first one there
            wr_le64(parent.data() + kHeaderSize + 17u, where);
            wr_le64(parent.data() + kHeaderSize + 25u, generation);
            if (!write_cow_node(parent.data(), rd_le64(parent.data() + kNodeBytenr), tree.objectid, rd_le32(parent.data() + kNodeCount), static_cast<uint8_t>(level + 1u)))
                return abort_changes("cannot write a node");
        }
        if (level == tree.drop_level) break;
        if (!read_node(where, parent.data())) return abort_changes("unreadable tree");
        at = child;
    }
    tree.drop_progress = BtrfsKey{};
    tree.drop_level = 0;
    tree.dirty = true;
    return true;
}

// Removes the last leaf of a tree, or the last node that others have, too. What stays is a valid tree.
inline bool BtrfsFs::drop_last(TreeRoot& tree, uint32_t& left) {
    usr::Vec<uint8_t> path, child;
    if (!path.resize((size_t{tree.level} + 1u) * nodesize) || !child.resize(nodesize)) return abort_changes("no memory");
    if (!own_path(tree, BtrfsKey{}, 0) || !read_node(tree.bytenr, path.data())) return aborted ? false : abort_changes("unreadable tree");
    if (tree.level == 0) {
        const uint64_t id = tree.objectid;
        if (!change_refs_in(path.data(), false, id, false)) return false;
        if (!free_node(tree, tree.bytenr, 0)) return abort_changes("no memory");
        usr::Vec<BtrfsKey> items;
        if (!btree_scan(root_tree.bytenr, BtrfsKey{id, kKeyRootItem, 0}, BtrfsKey{id, kKeyRootItem, ~0ULL}, [&](const BtrfsKey& k, const uint8_t*, size_t) {
                return items.push(k);
            }) || items.failed()) return abort_changes("unreadable root item");
        for (const BtrfsKey& k : items) {
            if (!remove_item(root_tree, k)) return false;
        }
        const auto at = static_cast<size_t>(&tree - subvols.data());
        for (size_t i = at + 1u; i < subvols.size(); ++i) subvols[i - 1u] = subvols[i];
        subvols.pop();
        (void)remove_item(root_tree, BtrfsKey{kOrphanObjectId, kKeyOrphanItem, id});
        return !aborted;
    }

    uint8_t* node = path.data();
    for (uint8_t level = tree.level;; --level, node += nodesize) {
        const uint32_t ncnt = rd_le32(node + kNodeCount);
        if (ncnt == 0 || kHeaderSize + uint64_t{ncnt} * kKeyPtrSize > nodesize) return abort_changes("unreadable tree");
        uint8_t* const entry = node + kHeaderSize + size_t{ncnt - 1u} * kKeyPtrSize;
        const auto below = static_cast<uint8_t>(level - 1u);
        uint64_t at = rd_le64(entry + 17), refs = 1;
        bool full = false;
        if (!read_node(at, child.data()) || child[0x64] != below) return abort_changes("unreadable tree");
        const bool look = may_be_shared(tree, child.data());
        if (look && !read_sharing(child.data(), &refs, &full)) return false;
        if (refs > 1u) {
            if (convert_id != tree.objectid) convert_from = BtrfsKey{};
            convert_id = tree.objectid;
            if (!convert_nodes(tree, at, below, left)) return false; // a full one may have nodes left from the last step
            if (left == 0) return true;
            convert_from = BtrfsKey{};
        } else if (below != 0) {
            if (rd_le64(child.data() + 0x50) != generation) {
                if (!copy_node(tree, at, below, &at)) return false;
                wr_le64(entry + 17, at);
                wr_le64(entry + 25, generation);
                if (!write_cow_node(node, rd_le64(node + kNodeBytenr), tree.objectid, rd_le32(node + kNodeCount), level)) return abort_changes("cannot write a node");
            }
            if (!read_node(at, node + nodesize) || rd_le32(node + nodesize + kNodeCount) == 0) return abort_changes("unreadable tree");
            continue;
        } else if (!change_refs_in(child.data(), full, full ? at : tree.objectid, false)) {
            return false;
        }
        if (!(look ? drop_node_ref(tree, at, below) : free_node(tree, at, below))) return aborted ? false : abort_changes("no memory");
        --left;
        break;
    }

    for (;; node -= nodesize) {
        const uint32_t n = rd_le32(node + kNodeCount) - 1u;
        const uint64_t at = rd_le64(node + kNodeBytenr);
        if (n != 0) return write_cow_node(node, at, tree.objectid, n, node[kNodeLevel]) || abort_changes("cannot write a node");
        if (!free_node(tree, at, node[kNodeLevel])) return abort_changes("no memory");
        if (node == path.data()) break;
    }
    __builtin_memset(node_buf.data(), 0, nodesize);
    tree.level = 0;
    return (add_node(tree, BtrfsKey{}, 0, &tree.bytenr) && write_cow_node(node_buf.data(), tree.bytenr, tree.objectid, 0, 0)) || abort_changes("cannot write a node");
}

// Goes on with the removal of subvolumes, for about this many nodes. The volume can be written at any time in between.
inline bool BtrfsFs::drop_some(uint32_t left) {
    while (left != 0 && !read_only) {
        TreeRoot* const tree = dead_subvol();
        if (!tree) break;
        if (!make_room(0) || !drop_last(*tree, left)) return false;
    }
    return true;
}

} // namespace btrfs
