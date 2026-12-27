// fsck.btrfs core: compares everything on a volume with what its trees refer to, and repairs what follows from them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/mem.h"
#include "common/sort.h"
#include "common/volume_io.h"
#include "fs/btrfs-srv/btrfs.h"

namespace btrfs {

struct Checker {
    const usr::VolumeIo& io;
    const bool     repair;
    const bool     check_data; // against its checksums
    const uint64_t now;

    BtrfsFs  fs{};
    uint8_t  super[kSuperblockSize]{};
    bool     use_super = false; // instead of the first one on the volume
    uint32_t found = 0;
    uint32_t mended = 0; // copies of nodes
    bool     bad_supers = false;
    bool     trees_broken = false; // nodes cannot be read, or extents overlap: nothing can be derived from them
    bool     space_wrong = false;  // the trees that describe the space, which follow from the others
    uint64_t files = 0, dirs = 0;

    static constexpr uint32_t kMostShown = 200;

    // --- Results ---

    [[gnu::format(printf, 2, 3)]] void problem(const char* pattern, ...) {
        va_list ap;
        if (++found > kMostShown) return;
        va_start(ap, pattern);
        io.vsay(pattern, ap);
        va_end(ap);
    }

    int failed(const char* why) const {
        io.say("%s", why);
        return usr::kFsckFailed;
    }

    static unsigned long long num(uint64_t v) { return v; }

    // --- The volume ---

    static bool read_phys(void* ctx, uint64_t off, uint8_t* out, size_t len) {
        const auto& c = *static_cast<Checker*>(ctx);
        if (c.use_super && off == kSuperblockOffset && len == kSuperblockSize) {
            __builtin_memcpy(out, c.super, len);
            return true;
        }
        return c.io.get(off, out, len);
    }
    static bool write_phys(void* ctx, uint64_t off, const uint8_t* in, size_t len) {
        auto& c = *static_cast<Checker*>(ctx);
        if (off == kSuperblockOffset) c.use_super = false;
        return c.io.put(off, in, len);
    }
    static uint64_t now_sec(void* ctx) { return static_cast<Checker*>(ctx)->now; }
    static void log(void* ctx, const char* line) { static_cast<Checker*>(ctx)->io.say("%s", line); }

    static bool is_super(const uint8_t* sb, uint64_t at) {
        return rd_le64(sb + kSuperMagicAt) == kSuperMagic && rd_le64(sb + kSuperBytenr) == at && verify_csum(rd_le16(sb + kSuperCsumType), sb, kSuperblockSize);
    }

    // The first one, or the newest valid copy. Copies can be older: Linux writes only the first one for a log tree.
    const char* choose_super() {
        uint8_t copy[kSuperblockSize];
        if (!io.get(kSuperblockOffset, copy, sizeof(copy))) return "cannot read the superblock";
        const uint16_t csum = rd_le16(copy + kSuperCsumType);
        if (rd_le64(copy + kSuperMagicAt) == kSuperMagic && !csum_supported(csum)) return "checksums of this type are not supported";
        for (const uint64_t at : kSuperblocks) {
            if (!io.get(at, copy, sizeof(copy)) || !is_super(copy, at)) continue;
            if (!use_super || rd_le64(copy + kSuperGeneration) > rd_le64(super + kSuperGeneration)) __builtin_memcpy(super, copy, sizeof(super)), use_super = true;
            if (at == kSuperblockOffset) break;
        }
        if (!use_super) return "no btrfs file system";
        for (const uint64_t at : kSuperblocks) {
            if (at + kSuperblockSize > rd_le64(super + kSuperTotalBytes)) break;
            if (io.get(at, copy, sizeof(copy)) && is_super(copy, at) && __builtin_memcmp(copy + kSuperFsid, super + kSuperFsid, 16) == 0) continue;
            problem("the superblock at %llu is damaged", num(at));
            bad_supers = true;
        }
        return nullptr;
    }

    // --- The trees ---

    // A reference to a node or to data, with what it says about it
    struct Use {
        uint64_t  start;
        uint64_t  len;
        ExtentRef ref;
        uint32_t  count = 1;
        bool      is_node = false;
        uint8_t   level = 0;
        bool      is_root = false;
        bool      in_drop = false; // on the way to where Linux stopped to remove a subvolume
        uint32_t  drop = 0;
        uint64_t  generation = 0; // of the node, or of the leaf that refers to the data
        BtrfsKey  first{};
        bool      is_full = false; // the node itself refers to what it has
    };
    struct Drop {
        BtrfsKey key;
        uint8_t  level;
    };
    usr::Vec<Use>  uses{};
    usr::Vec<Use>  nodes[kMaxTreeLevel]{}; // to visit
    usr::Vec<Drop> drops{};
    usr::Vec<uint8_t> node{}, copy{};

    static bool is_space_tree(uint64_t id) { return id == kExtentTreeObjectId || id == kFreeSpaceTreeObjectId || id == kBlockGroupTreeObjectId; }

    static int cmp(uint64_t a, uint64_t b) { return a < b ? -1 : a > b; }
    static int cmp_ref(const ExtentRef& a, const ExtentRef& b) {
        if (a.type != b.type) return cmp(a.type, b.type);
        if (a.id != b.id) return cmp(a.id, b.id);
        return a.ino != b.ino ? cmp(a.ino, b.ino) : cmp(a.offset, b.offset);
    }
    static bool before(const Use& a, const Use& b) {
        if (a.start != b.start) return a.start < b.start;
        if (a.len != b.len) return a.len < b.len;
        return a.is_node != b.is_node ? b.is_node : cmp_ref(a.ref, b.ref) < 0;
    }

    bool add_root(const TreeRoot& t) {
        Use u{t.bytenr, fs.nodesize, ExtentRef{kKeyTreeBlockRef, t.objectid}};
        if (t.bytenr == 0) return true;
        if (t.level >= kMaxTreeLevel) return false;
        u.is_node = u.is_root = true;
        u.level = t.level;
        u.generation = t.generation;
        if (t.refs == 0 && t.drop_progress.objectid != 0) {
            u.in_drop = true;
            u.drop = static_cast<uint32_t>(drops.size());
            if (!drops.push(Drop{t.drop_progress, t.drop_level})) return false;
        }
        return nodes[t.level].push(u);
    }

    // Why the content of a node is not valid
    const char* judge(const uint8_t* n, const Use& u) const {
        const uint32_t count = rd_le32(n + kNodeCount);
        const size_t entry = u.level ? kKeyPtrSize : kItemSize;
        if (n[kNodeLevel] != u.level) return "has the wrong level";
        if (rd_le64(n + kNodeGeneration) != u.generation) return "is not from the transaction that the tree has";
        if (__builtin_memcmp(n + kNodeFsid, fs.fsid, 16) != 0) return "is of another file system";
        if (count > (fs.nodesize - kHeaderSize) / entry) return "has too many entries";
        if (count == 0) return u.is_root && u.level == 0 ? nullptr : "has no entries";
        if (!u.is_root && cmp_key(read_key(n + kHeaderSize), u.first) != 0) return "does not start with the key that the tree has";
        uint64_t end = fs.nodesize - kHeaderSize;
        for (uint32_t i = 0; i < count; ++i) {
            const uint8_t* const p = n + kHeaderSize + i * entry;
            if (i && cmp_key(read_key(p - entry), read_key(p)) >= 0) return "has keys in the wrong order";
            if (u.level != 0) continue;
            const uint64_t off = rd_le32(p + 17), size = rd_le32(p + 21);
            if (off + size != end || off < size_t{count} * kItemSize) return "has items in the wrong place";
            end = off;
        }
        return nullptr;
    }

    // Reads all copies of a node. A repair writes a good one over the others.
    bool read_node(const Use& u) {
        const uint16_t copies = fs.copies_of(u.start);
        uint16_t good = copies;
        for (uint16_t i = 0; i < copies && good == copies; ++i) {
            if (fs.read_copy(u.start, i, node.data(), fs.nodesize) && fs.is_node(node.data(), u.start)) good = i;
        }
        const ChunkEntry* const c = fs.find_chunk(u.start);
        for (uint16_t i = 0; i < copies && good != copies; ++i) {
            if (i == good || (fs.read_copy(u.start, i, copy.data(), fs.nodesize) && __builtin_memcmp(copy.data(), node.data(), fs.nodesize) == 0)) continue;
            problem("copy %u of the node at %llu is damaged", i + 1u, num(u.start));
            if (repair && io.put(fs.stripes[c->first_stripe + i].offset + (u.start - c->logical), node.data(), fs.nodesize)) ++mended;
        }
        const char* const why = good == copies ? "cannot be read" : judge(node.data(), u);
        if (why) problem("the node at %llu, level %u of tree %lld, %s", num(u.start), u.level, static_cast<long long>(u.ref.id), why);
        return why == nullptr;
    }

    bool is_marked_full(const Use& u) {
        BtrfsKey key{};
        usr::Vec<uint8_t> item;
        return fs.extent_root.bytenr != 0 && fs.find_extent(Extent{u.start, u.len, true, u.level}, &key, item) && (rd_le64(item.data() + kExtentItemFlags) & kExtentFlagFullBackref) != 0;
    }

    // Collects the uses of all space. With "derive" the trees of the space are left out, and it is not asked which nodes refer to what they have themselves.
    bool walk(bool derive) {
        uses.clear();
        drops.clear();
        if (!node.resize(fs.nodesize) || !copy.resize(fs.nodesize)) return false;
        TreeRoot root = fs.root_tree, chunk = fs.chunk_tree;
        root.generation = rd_le64(fs.sb_raw + kSuperGeneration);
        chunk.generation = rd_le64(fs.sb_raw + kSuperChunkGeneration);
        bool ok = add_root(root) && add_root(chunk);
        const bool read = fs.btree_scan(fs.root_tree.bytenr, BtrfsKey{0, 0, 0}, BtrfsKey{~0ULL, 255u, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
            TreeRoot t{};
            if (k.type != kKeyRootItem || (derive && is_space_tree(k.objectid)) || !BtrfsFs::decode_root(k.objectid, data, size, &t)) return true;
            return ok = ok && add_root(t);
        });
        if (!read) problem("the root tree cannot be read"), trees_broken = true;
        for (uint32_t level = kMaxTreeLevel; level-- > 0 && ok;) {
            usr::Vec<Use>& all = nodes[level];
            usr::sort(all, before);
            for (size_t i = 0, n = 0; i < all.size() && ok; i += n) {
                for (n = 1; i + n < all.size() && all[i + n].start == all[i].start; ++n) {}
                ok = visit(&all[i], n, derive);
            }
            all.reset();
        }
        return ok;
    }

    bool visit(Use* group, size_t n, bool derive) {
        const Use& u = group[0];
        for (size_t i = 0; i < n; ++i) {
            if (group[i].generation != u.generation) problem("the node at %llu has references of different transactions", num(u.start)), trees_broken = true;
        }
        const ChunkEntry* const c = fs.find_chunk(u.start);
        const bool is_there = c && (c->type & (u.ref.id == kChunkTreeObjectId ? kBgSystem : kBgMetadata)) != 0 && u.start % fs.sectorsize == 0 && u.len <= c->logical + c->length - u.start;
        if (!is_there) problem("the node at %llu of tree %lld is outside of the space for nodes", num(u.start), static_cast<long long>(u.ref.id));
        if (!is_there || !read_node(u)) {
            (is_space_tree(u.ref.id) ? space_wrong : trees_broken) = true;
            return true;
        }
        const uint64_t owner = rd_le64(node.data() + kNodeOwner);
        bool is_full = !derive && TreeRoot::is_subvol(owner) && is_marked_full(u);
        if (derive || is_full) { // the tree that made it does not have it anymore
            bool by_owner = false;
            for (size_t i = 0; i < n; ++i) by_owner = by_owner || (group[i].ref.type == kKeyTreeBlockRef && group[i].ref.id == owner);
            is_full = derive ? !by_owner : is_full;
        }
        const Use* on_drop = nullptr;
        for (size_t i = 0; i < n; ++i) {
            group[i].is_full = is_full;
            group[i].first = rd_le32(node.data() + kNodeCount) ? read_key(node.data() + kHeaderSize) : BtrfsKey{};
            if (group[i].in_drop) on_drop = &group[i];
            if (!uses.push(group[i])) return false;
        }
        const uint32_t count = rd_le32(node.data() + kNodeCount);
        const uint32_t skip = on_drop && u.level ? BtrfsFs::child_slot(node.data(), drops[on_drop->drop].key) : 0u;
        const ExtentRef by_node{is_full ? kKeySharedBlockRef : kKeyTreeBlockRef, is_full ? u.start : owner};
        for (uint32_t i = skip; i < count; ++i) {
            if (u.level != 0) {
                const uint8_t* const p = node.data() + kHeaderSize + size_t{i} * kKeyPtrSize;
                Use child{rd_le64(p + 17), fs.nodesize, by_node};
                child.is_node = true;
                child.level = static_cast<uint8_t>(u.level - 1u);
                child.generation = rd_le64(p + 25);
                child.first = read_key(p);
                child.in_drop = on_drop && i == skip && u.level > drops[on_drop->drop].level;
                child.drop = on_drop ? on_drop->drop : 0u;
                if (!nodes[child.level].push(child)) return false;
                continue;
            }
            const uint8_t* const ip = node.data() + kHeaderSize + size_t{i} * kItemSize;
            const uint8_t* const data = node.data() + kHeaderSize + rd_le32(ip + 17);
            const BtrfsKey k = read_key(ip);
            if (k.type != kKeyExtentData || rd_le32(ip + 21) < kExtentRegSize || data[kExtentType] == kExtentInline || rd_le64(data + kExtentDiskBytenr) == 0) continue;
            if (!TreeRoot::is_subvol(owner) && owner != kDataRelocObjectId) continue; // space cache of the old format, in the root tree
            Use e{rd_le64(data + kExtentDiskBytenr), rd_le64(data + kExtentDiskBytes), is_full ? ExtentRef{kKeySharedDataRef, u.start} : ExtentRef{kKeyExtentDataRef, owner, k.objectid, k.offset - rd_le64(data + kExtentOffset)}};
            e.generation = rd_le64(data);
            if (!uses.push(e)) return false;
        }
        return true;
    }

    // Equal references become one with a count.
    void merge_uses() {
        usr::sort(uses, before);
        size_t n = 0;
        for (size_t i = 0; i < uses.size(); ++i) {
            if (n && uses[n - 1u].start == uses[i].start && uses[n - 1u].len == uses[i].len && uses[n - 1u].is_node == uses[i].is_node && uses[n - 1u].ref == uses[i].ref) uses[n - 1u].count += uses[i].count;
            else uses[n++] = uses[i];
        }
        while (uses.size() > n) uses.pop();
    }

    // Calls fn(first use, number of uses) for each extent.
    template <class Fn> void each_extent(Fn&& fn) const {
        for (size_t i = 0, n = 0; i < uses.size(); i += n) {
            for (n = 1; i + n < uses.size() && uses[i + n].start == uses[i].start && uses[i + n].len == uses[i].len && uses[i + n].is_node == uses[i].is_node; ++n) {}
            fn(&uses[i], n);
        }
    }

    void check_overlaps() {
        uint64_t end = 0;
        each_extent([&](const Use* u, size_t) {
            const ChunkEntry* const c = fs.find_chunk(u->start);
            if (u->start < end) problem("the extent at %llu overlaps with the one before", num(u->start)), trees_broken = true;
            if (!u->is_node && (!c || (c->type & kBgData) == 0 || u->len == 0 || u->len > c->logical + c->length - u->start || u->start % fs.sectorsize != 0))
                problem("the extent at %llu is outside of the space for data", num(u->start)), trees_broken = true;
            if (u->start + u->len > end) end = u->start + u->len;
        });
    }

    // --- The extent tree ---

    struct Item {
        uint64_t start;
        uint64_t len;
        bool     is_node;
        uint8_t  level;
        uint64_t refs;
        uint64_t generation;
    };

    bool parse_extent(const BtrfsKey& k, const uint8_t* data, size_t size, usr::Vec<Item>& items, usr::Vec<Use>& refs) {
        if (k.type == kKeyExtentItem || k.type == kKeyMetadataItem) {
            if (size < kExtentItemHeaderSize) return false;
            const uint64_t flags = rd_le64(data + kExtentItemFlags);
            Item e{k.objectid, k.type == kKeyMetadataItem ? fs.nodesize : k.offset, (flags & kExtentFlagTreeBlock) != 0, 0, rd_le64(data), rd_le64(data + kExtentItemGeneration)};
            size_t at = kExtentItemHeaderSize;
            if (k.type == kKeyMetadataItem) {
                e.level = static_cast<uint8_t>(k.offset);
            } else if (e.is_node) {
                if (size < at + kKeySize + 1u) return false;
                e.level = data[at + kKeySize];
                at += kKeySize + 1u;
            }
            if (!items.push(e)) return false;
            for (size_t len = 0; at < size; at += len) {
                Use u{e.start, e.len, ExtentRef{data[at], 0}};
                if (!is_ref(u.ref.type) || (len = 1u + u.ref.size()) > size - at) return false;
                u.ref = ExtentRef::decode(u.ref.type, data + at + 1u);
                u.is_node = e.is_node;
                if (u.ref.has_count()) u.count = rd_le32(data + at + 1u + u.ref.count_at());
                if (!refs.push(u)) return false;
            }
            return true;
        }
        if (!is_ref(k.type)) return k.type == kKeyBlockGroupItem;
        Use u{k.objectid, 0, ExtentRef{k.type, k.offset}};
        if (items.empty() || items.back().start != k.objectid) return false;
        u.len = items.back().len;
        u.is_node = items.back().is_node;
        if (k.type == kKeyExtentDataRef) {
            if (size < 28u) return false;
            u.ref = ExtentRef::decode(k.type, data);
            u.count = rd_le32(data + u.ref.count_at());
        } else if (k.type == kKeySharedDataRef) {
            if (size < 4u) return false;
            u.count = rd_le32(data);
        }
        return refs.push(u);
    }

    static bool is_ref(uint8_t type) { return type == kKeyTreeBlockRef || type == kKeySharedBlockRef || type == kKeyExtentDataRef || type == kKeySharedDataRef; }

    void say_ref(const char* what, const Use& u) {
        const char* const kind = u.is_node ? "node" : "data";
        if (u.ref.type == kKeySharedBlockRef || u.ref.type == kKeySharedDataRef) problem("%s at %llu: %s the node at %llu", kind, num(u.start), what, num(u.ref.id));
        else if (u.is_node) problem("%s at %llu: %s tree %lld", kind, num(u.start), what, static_cast<long long>(u.ref.id));
        else problem("%s at %llu: %s inode %llu of tree %lld", kind, num(u.start), what, num(u.ref.ino), static_cast<long long>(u.ref.id));
    }

    bool check_extent_tree() {
        usr::Vec<Item> items;
        usr::Vec<Use> refs;
        const uint32_t before_it = found;
        bool valid = true;
        const bool read = fs.extent_root.bytenr != 0 && fs.btree_scan(fs.extent_root.bytenr, BtrfsKey{0, 0, 0}, BtrfsKey{~0ULL, 255u, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
            if (!parse_extent(k, data, size, items, refs)) problem("invalid item (%llu %u %llu) in the extent tree", num(k.objectid), k.type, num(k.offset)), valid = false;
            return !items.failed() && !refs.failed();
        });
        if (items.failed() || refs.failed()) return false;
        if (!read) problem("the extent tree cannot be read");
        usr::sort(refs, before);

        size_t i = 0, r = 0;
        if (read) each_extent([&](const Use* u, size_t n) {
            for (; i < items.size() && items[i].start < u->start; ++i) problem("the extent tree has an extent at %llu that nothing uses", num(items[i].start));
            if (i == items.size() || items[i].start != u->start) {
                say_ref("missing in the extent tree, used by", *u);
                return;
            }
            const Item& e = items[i++];
            uint64_t total = 0;
            for (size_t k = 0; k < n; ++k) total += u[k].count;
            if (e.len != u->len || e.is_node != u->is_node || (u->is_node && e.level != u->level)) problem("the extent at %llu has the wrong size or type in the extent tree", num(u->start));
            else if (e.refs != total) problem("the extent at %llu has %llu references, not %llu as in the extent tree", num(u->start), num(total), num(e.refs));
            if (e.generation == 0 || e.generation > fs.generation) problem("the extent at %llu has an invalid transaction in the extent tree", num(u->start));
            for (; r < refs.size() && refs[r].start < u->start; ++r) {}
            for (size_t k = 0; k < n || (r < refs.size() && refs[r].start == u->start);) {
                const bool has = r < refs.size() && refs[r].start == u->start;
                const int order = !has ? -1 : k == n ? 1 : cmp_ref(u[k].ref, refs[r].ref);
                if (order < 0) say_ref("the extent tree does not have", u[k++]);
                else if (order > 0) say_ref("the extent tree has too much:", refs[r++]);
                else if (u[k].count != refs[r].count) say_ref("wrong count in the extent tree for", u[k]), ++k, ++r;
                else ++k, ++r;
            }
        });
        for (; read && i < items.size(); ++i) problem("the extent tree has an extent at %llu that nothing uses", num(items[i].start));
        space_wrong = space_wrong || !valid || found != before_it;
        return true;
    }

    // --- Block groups, free space and the device ---

    usr::Vec<uint64_t> used{}; // bytes, by chunk

    bool count_space() {
        used.clear();
        for (size_t i = 0; i < fs.chunks.size(); ++i) {
            if (!used.push(0)) return false;
        }
        each_extent([&](const Use* u, size_t) {
            const ChunkEntry* const c = fs.find_chunk(u->start);
            if (c) used[static_cast<size_t>(c - fs.chunks.data())] += u->len;
        });
        return true;
    }

    void check_block_groups() {
        const uint32_t before_it = found;
        const TreeRoot& tree = fs.block_group_tree();
        uint64_t total = 0;
        for (size_t i = 0; i < fs.chunks.size(); ++i) {
            const ChunkEntry& c = fs.chunks[i];
            usr::Vec<uint8_t> raw;
            total += used[i];
            if (!fs.read_item(tree, BtrfsKey{c.logical, kKeyBlockGroupItem, c.length}, raw) || raw.size() < kBlockGroupItemSize) problem("the block group at %llu has no item", num(c.logical));
            else if (rd_le64(raw.data() + kBlockGroupFlags) != c.type) problem("the block group at %llu has the wrong type", num(c.logical));
            else if (rd_le64(raw.data() + kBlockGroupUsed) != used[i]) problem("the block group at %llu has %llu bytes in use, not %llu", num(c.logical), num(used[i]), num(rd_le64(raw.data() + kBlockGroupUsed)));
        }
        (void)fs.btree_scan(tree.bytenr, BtrfsKey{0, 0, 0}, BtrfsKey{~0ULL, 255u, ~0ULL}, [&](const BtrfsKey& k, const uint8_t*, size_t) {
            const ChunkEntry* const c = k.type == kKeyBlockGroupItem ? fs.find_chunk(k.objectid) : nullptr;
            if (k.type == kKeyBlockGroupItem && (!c || c->logical != k.objectid || c->length != k.offset)) problem("the block group at %llu has no chunk", num(k.objectid));
            return true;
        });
        if (fs.bytes_used != total) problem("%llu bytes are in use, not %llu as in the superblock", num(total), num(fs.bytes_used));
        space_wrong = space_wrong || found != before_it;
    }

    // The free ranges of a chunk, by what is used
    bool free_ranges(const ChunkEntry& c, usr::Vec<AllocRange>& out) const {
        uint64_t at = c.logical;
        size_t lo = 0, hi = uses.size();
        while (lo < hi) {
            const size_t mid = (lo + hi) / 2u;
            if (uses[mid].start < c.logical) lo = mid + 1u;
            else hi = mid;
        }
        out.clear();
        for (; lo < uses.size() && uses[lo].start < c.logical + c.length; ++lo) {
            if (uses[lo].start > at && !out.push(AllocRange{at, uses[lo].start - at})) return false;
            if (uses[lo].start + uses[lo].len > at) at = uses[lo].start + uses[lo].len;
        }
        return at == c.logical + c.length || out.push(AllocRange{at, c.logical + c.length - at});
    }

    bool check_free_space() {
        if ((fs.compat_ro_flags & kCompatRoFreeSpaceTree) == 0) return true;
        const uint32_t before_it = found;
        const bool is_valid = (fs.compat_ro_flags & kCompatRoFreeSpaceValid) != 0 && fs.free_space_root.bytenr != 0;
        if (!is_valid) problem("the free space tree is marked as not valid");
        usr::Vec<AllocRange> want, have;
        for (size_t i = 0; is_valid && i < fs.chunks.size(); ++i) {
            const ChunkEntry& c = fs.chunks[i];
            const uint64_t end = c.logical + c.length;
            uint32_t count = 0, ranges = 0;
            bool has_info = false, in_place = true, use_maps = false;
            have.clear();
            const auto add = [&](uint64_t from, uint64_t len) {
                in_place = in_place && from >= c.logical && len <= end - from;
                if (!have.empty() && have.back().start + have.back().len == from) have.back().len += len;
                else (void)have.push(AllocRange{from, len}), ++ranges;
            };
            const bool read = fs.btree_scan(fs.free_space_root.bytenr, BtrfsKey{c.logical, 0, 0}, BtrfsKey{end - 1u, 255u, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
                if (k.type == kKeyFreeSpaceInfo && size >= 8u) {
                    has_info = k.objectid == c.logical && k.offset == c.length;
                    count = rd_le32(data);
                    use_maps = (rd_le32(data + 4) & kFreeSpaceBitmaps) != 0;
                } else if (k.type == kKeyFreeSpaceExtent && !use_maps) {
                    add(k.objectid, k.offset);
                } else if (k.type == kKeyFreeSpaceBitmap && use_maps && size == (k.offset / fs.sectorsize + 7u) / 8u) {
                    for (uint64_t bit = 0; bit < k.offset / fs.sectorsize; ++bit) {
                        if ((data[bit / 8u] >> (bit % 8u) & 1u) != 0) add(k.objectid + bit * fs.sectorsize, fs.sectorsize);
                    }
                } else {
                    in_place = false;
                }
                return true;
            });
            if (!free_ranges(c, want) || have.failed()) return false;
            bool same = read && has_info && in_place && count == ranges && have.size() == want.size();
            for (size_t n = 0; same && n < want.size(); ++n) same = want[n].start == have[n].start && want[n].len == have[n].len;
            if (!same) problem("the free space tree is wrong for the block group at %llu", num(c.logical));
        }
        space_wrong = space_wrong || found != before_it;
        return true;
    }

    bool check_device() {
        const uint8_t* const super_dev = fs.sb_raw + kSuperDevItem;
        const uint64_t devid = rd_le64(super_dev);
        struct Place { uint64_t phys, len, logical; };
        usr::Vec<Place> want, have;
        uint64_t total = 0, end = 0;
        for (const ChunkEntry& c : fs.chunks) {
            const uint64_t data_stripes = (c.type & kBgRaid0) != 0 ? c.num_stripes : 1u;
            for (uint16_t i = 0; i < c.num_stripes; ++i) {
                if (!want.push(Place{fs.stripes[c.first_stripe + i].offset, c.length / data_stripes, c.logical})) return false;
                total += c.length / data_stripes;
            }
        }
        (void)fs.btree_scan(fs.dev_root.bytenr, BtrfsKey{devid, kKeyDevExtent, 0}, BtrfsKey{devid, kKeyDevExtent, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
            return size >= kDevExtentSize && have.push(Place{k.offset, rd_le64(data + kDevExtentLength), rd_le64(data + kDevExtentChunk)});
        });
        if (have.failed()) return false;
        usr::sort(want, [](const Place& a, const Place& b) { return a.phys < b.phys; });
        bool same = want.size() == have.size();
        for (size_t i = 0; i < want.size(); ++i) {
            if (want[i].phys < end || want[i].phys + want[i].len > fs.total_bytes) problem("the chunk at %llu overlaps with another one, or is outside of the device", num(want[i].logical)), trees_broken = true;
            end = want[i].phys + want[i].len;
            same = same && want[i].phys == have[i].phys && want[i].len == have[i].len && want[i].logical == have[i].logical;
        }
        if (!same) problem("the device tree does not match the chunks");
        usr::Vec<uint8_t> dev;
        if (!fs.read_item(fs.chunk_tree, BtrfsKey{kDevItemsObjectId, kKeyDevItem, devid}, dev) || dev.size() < kDevItemSize) problem("the device has no item");
        else if (rd_le64(dev.data() + kDevItemBytesUsed) != total) problem("the chunks take %llu bytes of the device, not %llu", num(total), num(rd_le64(dev.data() + kDevItemBytesUsed)));
        return true;
    }

    // --- Checksums of data ---

    usr::Vec<AllocRange> sums{};       // what has checksums; neighbours are one range
    usr::Vec<AllocRange> extra_sums{}; // for data that is not there

    bool check_csums() {
        const uint32_t cs = csum_bytes_for(fs.csum_type);
        uint64_t end = 0;
        if (fs.csum_root.bytenr == 0) return true;
        const bool read = fs.btree_scan(fs.csum_root.bytenr, BtrfsKey{0, 0, 0}, BtrfsKey{~0ULL, 255u, ~0ULL}, [&](const BtrfsKey& k, const uint8_t*, size_t size) {
            const uint64_t len = size / cs * fs.sectorsize;
            if (k.objectid != kExtentCsumObjectId || k.type != kKeyExtentCsum || size % cs != 0 || size == 0 || k.offset < end || k.offset % fs.sectorsize != 0) {
                problem("invalid item (%llu %u %llu) in the checksum tree", num(k.objectid), k.type, num(k.offset));
                return true;
            }
            end = k.offset + len;
            if (!sums.empty() && sums.back().start + sums.back().len == k.offset) sums.back().len += len;
            else (void)sums.push(AllocRange{k.offset, len});
            return true;
        });
        if (!read || sums.failed()) return false;
        // What of them is not within an extent
        size_t i = 0;
        uint64_t at = sums.empty() ? 0 : sums[0].start;
        const auto pass = [&](uint64_t start, uint64_t stop) { // the data from start to stop is there
            for (; i < sums.size(); at = ++i < sums.size() ? sums[i].start : 0) {
                const uint64_t sums_end = sums[i].start + sums[i].len;
                if (at < start) (void)extra_sums.push(AllocRange{at, (sums_end < start ? sums_end : start) - at});
                if (sums_end > stop) {
                    if (at < stop) at = stop;
                    return;
                }
            }
        };
        each_extent([&](const Use* u, size_t) {
            if (!u->is_node) pass(u->start, u->start + u->len);
        });
        pass(~0ULL, ~0ULL);
        for (const AllocRange& r : extra_sums) problem("%llu bytes at %llu have checksums, but no file has them", num(r.len), num(r.start));
        return !extra_sums.failed();
    }

    bool has_sums(uint64_t start, uint64_t len) const {
        size_t lo = 0, hi = sums.size();
        while (lo < hi) {
            const size_t mid = (lo + hi) / 2u;
            if (sums[mid].start + sums[mid].len <= start) lo = mid + 1u;
            else hi = mid;
        }
        return lo < sums.size() && sums[lo].start <= start && start + len <= sums[lo].start + sums[lo].len;
    }

    // Reads all data with checksums, in each copy.
    bool verify_data() {
        const uint32_t cs = csum_bytes_for(fs.csum_type);
        constexpr size_t kPart = 65536;
        usr::Vec<BtrfsKey> keys;
        usr::Vec<uint8_t> want, data;
        if (!fs.btree_scan(fs.csum_root.bytenr, BtrfsKey{kExtentCsumObjectId, kKeyExtentCsum, 0}, BtrfsKey{kExtentCsumObjectId, kKeyExtentCsum, ~0ULL}, [&](const BtrfsKey& k, const uint8_t*, size_t) {
                return keys.push(k);
            }) || keys.failed() || !data.resize(kPart)) return false;
        for (const BtrfsKey& k : keys) {
            if (!fs.read_item(fs.csum_root, k, want)) return false;
            const uint64_t len = want.size() / cs * fs.sectorsize;
            for (uint64_t at = 0, n = 0; at < len; at += n) {
                const ChunkEntry* const c = fs.find_chunk(k.offset + at); // Linux has items that go from one into the next
                const uint16_t copies = fs.copies_of(k.offset + at);
                n = len - at < kPart ? len - at : kPart;
                if (c && n > c->logical + c->length - (k.offset + at)) n = c->logical + c->length - (k.offset + at);
                for (uint16_t i = 0; i < copies; ++i) {
                    const bool read = fs.read_copy(k.offset + at, i, data.data(), static_cast<size_t>(n));
                    for (size_t off = 0; off < n; off += fs.sectorsize) {
                        uint8_t sum[kCsumSize];
                        compute_csum(fs.csum_type, data.data() + off, fs.sectorsize, sum);
                        if (read && __builtin_memcmp(sum, want.data() + (at + off) / fs.sectorsize * cs, cs) == 0) continue;
                        problem("the data at %llu does not match its checksum%s", num(k.offset + at + off), copies > 1u ? ", in one copy" : "");
                    }
                }
            }
        }
        return true;
    }

    // --- Files and directories ---

    struct Inode {
        uint64_t ino;
        uint64_t size = 0, nbytes = 0, flags = 0;
        uint32_t nlink = 0, mode = 0;
        bool     has_item = false, is_orphan = false;
        uint64_t names = 0; // in the directory
        uint64_t bytes = 0; // of its extents
        uint32_t refs = 0;
        bool is_dir() const { return (mode & 0170000u) == 0040000u; }
    };
    enum Source : uint8_t { kFromRef = 1, kFromItem = 2, kFromIndex = 4 };
    struct Name { // of the three places that have each one
        uint64_t dir;
        uint64_t hash;
        uint64_t ino; // or a subvolume
        uint64_t index;
        uint32_t len;
        uint8_t  source;
        uint8_t  type;
        bool     is_subvol;
    };
    struct Fix {
        enum Kind : uint8_t { kName, kInode, kLost, kDead, kNoItem, kItem } kind;
        uint64_t root;
        uint64_t ino; // or the directory
        uint64_t hash;
        uint64_t children[3]; // or the type of the invalid item, with "hash" as its offset
    };
    usr::Vec<Fix> fixes{};

    static uint64_t hash_of(const uint8_t* name, size_t len) { return usr::xxh64(name, len); }

    static uint8_t type_of(uint32_t mode) {
        switch (mode & 0170000u) {
        case 0100000u: return kFtRegFile;
        case 0040000u: return kFtDir;
        case 0020000u: return 3u; // character device, block device, FIFO, socket
        case 0060000u: return 4u;
        case 0010000u: return 5u;
        case 0140000u: return 6u;
        case 0120000u: return kFtSymlink;
        }
        return 0;
    }

    static Inode* find_inode(usr::Vec<Inode>& inodes, uint64_t ino) {
        size_t lo = 0, hi = inodes.size();
        while (lo < hi) {
            const size_t mid = (lo + hi) / 2u;
            if (inodes[mid].ino < ino) lo = mid + 1u;
            else hi = mid;
        }
        return lo < inodes.size() && inodes[lo].ino == ino ? &inodes[lo] : nullptr;
    }

    static bool is_name_item(uint8_t type) { return type == kKeyInodeRef || type == kKeyInodeExtref || type == kKeyDirItem || type == kKeyDirIndex; }

    static bool is_valid_item(const BtrfsKey& k, const uint8_t* data, size_t size) {
        size_t at = 0, count = 0;
        const auto is_valid_name = [](const uint8_t* name, size_t len) {
            for (size_t i = 0; i < len; ++i) if (name[i] == 0 || name[i] == '/') return false;
            return len != 0 && len <= 255u;
        };
        if (k.type == kKeyInodeRef || k.type == kKeyInodeExtref) {
            return BtrfsFs::each_name(k, data, size, [&](const BtrfsFs::NameRef& n) {
                at += n.size;
                return is_valid_name(n.name, n.len) && (k.type == kKeyInodeRef || BtrfsFs::extref_key(k.objectid, n.dir, reinterpret_cast<const char*>(n.name), n.len).offset == k.offset);
            }) && at == size;
        }
        return BtrfsFs::each_entry(data, size, [&](const uint8_t* entry, size_t len, const uint8_t* name, size_t n) {
            const uint8_t type = read_key(entry).type;
            at += len;
            ++count;
            return rd_le16(entry + kDirDataLen) == 0 && is_valid_name(name, n) && (type == kKeyInodeItem || type == kKeyRootItem) &&
                   (k.type == kKeyDirIndex ? count == 1u : btrfs_name_hash(reinterpret_cast<const char*>(name), n) == k.offset);
        }) && at == size;
    }

    bool check_subvol(const TreeRoot& tree) {
        usr::Vec<Inode> inodes;
        usr::Vec<Name> names;
        usr::Vec<uint64_t> orphans;
        const auto root = static_cast<long long>(tree.objectid);
        uint64_t file_end = 0;
        bool no_sums = false;
        const bool with_holes = (fs.incompat_flags & kIncompatNoHoles) != 0;
        const bool read = fs.btree_scan(tree.bytenr, BtrfsKey{0, 0, 0}, BtrfsKey{~0ULL, 255u, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
            if (k.objectid == kOrphanObjectId && k.type == kKeyOrphanItem) return orphans.push(k.offset);
            if (k.objectid < kFirstFreeObjectId || k.objectid > kLastFreeObjectId) return true;
            if (inodes.empty() || inodes.back().ino != k.objectid) {
                if (!inodes.push(Inode{k.objectid})) return false;
                file_end = 0;
                no_sums = false;
            }
            Inode& n = inodes.back();
            if (k.type == kKeyInodeItem && size >= kInodeItemSize) {
                n.has_item = true;
                n.size = rd_le64(data + kInodeSize);
                n.nbytes = rd_le64(data + kInodeBytes);
                n.nlink = rd_le32(data + kInodeLinks);
                n.mode = rd_le32(data + kInodeMode);
                n.flags = rd_le64(data + kInodeFlags);
            } else if (is_name_item(k.type) && !is_valid_item(k, data, size)) {
                problem("inode %llu of subvolume %lld: invalid item %u %llu", num(k.objectid), root, k.type, num(k.offset));
                return fixes.push(Fix{Fix::kItem, tree.objectid, k.objectid, k.offset, {k.type, 0, 0}});
            } else if (k.type == kKeyInodeRef || k.type == kKeyInodeExtref) {
                (void)BtrfsFs::each_name(k, data, size, [&](const BtrfsFs::NameRef& r) {
                    if (r.dir == k.objectid) return true; // ".." of the first directory
                    return names.push(Name{r.dir, hash_of(r.name, r.len), k.objectid, r.index, static_cast<uint32_t>(r.len), kFromRef, 0, false});
                });
            } else if (k.type == kKeyDirItem || k.type == kKeyDirIndex) {
                (void)BtrfsFs::each_entry(data, size, [&](const uint8_t* entry, size_t, const uint8_t* name, size_t len) {
                    const DirEntry e = BtrfsFs::decode_entry(entry, k.offset);
                    const bool is_item = k.type == kKeyDirItem;
                    return names.push(Name{k.objectid, hash_of(name, len), e.id, is_item ? 0u : k.offset, static_cast<uint32_t>(len), is_item ? kFromItem : kFromIndex, e.type, e.is_subvol});
                });
            } else if (k.type == kKeyExtentData && size >= kExtentInlineOffset) {
                check_file_extent(tree, n, k, data, size, file_end, with_holes, no_sums);
            }
            return !names.failed();
        });
        if (inodes.failed() || names.failed() || orphans.failed()) return false;
        if (!read) problem("subvolume %lld cannot be read", root);

        // The names of subvolumes have their references in the root tree.
        (void)fs.btree_scan(fs.root_tree.bytenr, BtrfsKey{tree.objectid, kKeyRootRef, 0}, BtrfsKey{tree.objectid, kKeyRootRef, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
            if (size < kRootRefHeaderSize) return true;
            const auto len = static_cast<uint32_t>(size - kRootRefHeaderSize);
            return names.push(Name{rd_le64(data), hash_of(data + kRootRefHeaderSize, len), k.offset, rd_le64(data + 8), len, kFromRef, 0, true});
        });
        for (const uint64_t ino : orphans) {
            if (Inode* const n = find_inode(inodes, ino)) n->is_orphan = true;
        }

        usr::sort(names, [](const Name& a, const Name& b) { return a.dir != b.dir ? a.dir < b.dir : a.hash != b.hash ? a.hash < b.hash : a.source < b.source; });
        for (size_t i = 0, n = 0; i < names.size(); i += n) {
            for (n = 1; i + n < names.size() && names[i + n].dir == names[i].dir && names[i + n].hash == names[i].hash; ++n) {}
            if (!check_name(tree, inodes, &names[i], n)) return false;
        }
        for (Inode& n : inodes) {
            if (!check_inode(tree, n)) return false;
        }
        return true;
    }

    void check_file_extent(const TreeRoot& tree, Inode& n, const BtrfsKey& k, const uint8_t* data, size_t size, uint64_t& file_end, bool with_holes, bool& no_sums) {
        const auto root = static_cast<long long>(tree.objectid);
        const uint8_t type = data[kExtentType];
        const uint64_t mask = fs.sectorsize - 1u;
        uint64_t len = rd_le64(data + kExtentRamBytes);
        if (k.offset < file_end) problem("inode %llu of subvolume %lld: extents overlap at %llu", num(k.objectid), root, num(k.offset));
        // Beyond the size Linux leaves gaps: a later write can be on the disk before an earlier one.
        if (k.offset > file_end && file_end < n.size && !with_holes) problem("inode %llu of subvolume %lld: no extent at %llu", num(k.objectid), root, num(file_end));
        if (type == kExtentInline) {
            n.bytes += len;
            file_end = (k.offset + len + mask) & ~mask;
            return;
        }
        if (size < kExtentRegSize) {
            problem("inode %llu of subvolume %lld: invalid extent at %llu", num(k.objectid), root, num(k.offset));
            return;
        }
        const uint64_t disk = rd_le64(data + kExtentDiskBytenr), disk_len = rd_le64(data + kExtentDiskBytes), off = rd_le64(data + kExtentOffset);
        len = rd_le64(data + kExtentBytes);
        file_end = k.offset + len;
        if (disk == 0) return;
        n.bytes += len;
        const bool packed = data[kExtentCompression] != 0;
        if (off + len > (packed ? rd_le64(data + kExtentRamBytes) : disk_len)) problem("inode %llu of subvolume %lld: more than its extent at %llu has", num(k.objectid), root, num(k.offset));
        if (type == kExtentPrealloc || (n.flags & kInodeNoDataSum) != 0 || no_sums) return;
        if (!has_sums(packed ? disk : disk + off, packed ? disk_len : len)) {
            problem("inode %llu of subvolume %lld: data without checksums at %llu", num(k.objectid), root, num(k.offset));
            no_sums = true;
        }
    }

    // One name of a directory: its item, its index and the reference of the inode have to be the same.
    bool check_name(const TreeRoot& tree, usr::Vec<Inode>& inodes, const Name* names, size_t n) {
        const auto root = static_cast<long long>(tree.objectid);
        const Name& a = names[0];
        const Inode* const dir = find_inode(inodes, a.dir);
        uint8_t sources = 0;
        uint64_t index = 0;
        bool same = dir && dir->has_item && dir->is_dir();
        for (size_t i = 0; i < n; ++i) {
            same = same && names[i].ino == a.ino && names[i].is_subvol == a.is_subvol && (sources & names[i].source) == 0;
            sources |= names[i].source;
            if (names[i].source == kFromItem) continue;
            same = same && (index == 0 || names[i].index == index);
            index = names[i].index;
        }
        Inode* const child = a.is_subvol ? nullptr : find_inode(inodes, a.ino);
        // A snapshot has no references to the subvolumes of its source.
        same = same && (sources == (kFromRef | kFromItem | kFromIndex) || (a.is_subvol && sources == (kFromItem | kFromIndex)));
        for (size_t i = 0; i < n && same; ++i) {
            if (names[i].source != kFromRef) same = names[i].type == (a.is_subvol ? kFtDir : child && child->has_item ? type_of(child->mode) : 0);
        }
        if (same) {
            find_inode(inodes, a.dir)->names += uint64_t{a.len} * 2u;
            if (child) ++child->refs;
            return true;
        }
        Fix f{Fix::kName, tree.objectid, a.dir, a.hash, {}};
        size_t known = 0;
        bool has_subvol = false;
        for (size_t i = 0; i < n; ++i) {
            bool is_new = !names[i].is_subvol;
            has_subvol = has_subvol || names[i].is_subvol;
            for (size_t k = 0; k < known; ++k) is_new = is_new && f.children[k] != names[i].ino;
            if (is_new && known < 3u) f.children[known++] = names[i].ino;
            if (Inode* const c = names[i].is_subvol ? nullptr : find_inode(inodes, names[i].ino)) ++c->refs; // not a lost one
        }
        problem("directory %llu of subvolume %lld: the name of %llu is not the same everywhere", num(a.dir), root, num(a.ino));
        return has_subvol || fixes.push(f);
    }

    bool check_inode(const TreeRoot& tree, Inode& n) {
        const auto root = static_cast<long long>(tree.objectid);
        const bool is_top = n.ino == tree.dirid;
        (n.is_dir() ? dirs : files) += 1u;
        if (!n.has_item) {
            problem("inode %llu of subvolume %lld has no item", num(n.ino), root);
            if (n.refs == 0 && !is_top && !fixes.push(Fix{Fix::kLost, tree.objectid, n.ino, 0, {}})) return false;
            return fixes.push(Fix{Fix::kNoItem, tree.objectid, n.ino, 0, {}});
        }
        if (n.refs == 0 && !is_top) {
            if (n.nlink == 0 && n.is_orphan) return true;
            problem("inode %llu of subvolume %lld has no name", num(n.ino), root);
            return fixes.push(Fix{n.nlink == 0 && n.names == 0 ? Fix::kDead : Fix::kLost, tree.objectid, n.ino, 0, {}});
        }
        const uint32_t links = n.is_dir() ? 1u : n.refs;
        if (n.nlink == links && (n.is_dir() ? n.size == n.names : n.nbytes == n.bytes)) return true;
        if (n.nlink != links) problem("inode %llu of subvolume %lld has %u names, not %u", num(n.ino), root, links, n.nlink);
        else if (n.is_dir()) problem("directory %llu of subvolume %lld has names of %llu bytes, not %llu", num(n.ino), root, num(n.names), num(n.size));
        else problem("inode %llu of subvolume %lld has %llu bytes, not %llu", num(n.ino), root, num(n.bytes), num(n.nbytes));
        return fixes.push(Fix{Fix::kInode, tree.objectid, n.ino, 0, {}});
    }

    // --- Repair ---

    bool start_changes() {
        if (!fs.path_buf.resize(kMaxTreeLevel * fs.nodesize) || !fs.node_buf.resize(fs.nodesize)) return false;
        ++fs.generation;
        fs.read_only = false;
        return true;
    }

    bool put_extent(const Use* u, size_t n) {
        struct Ref { ExtentRef ref; uint32_t count; uint64_t order; };
        usr::Vec<Ref> refs;
        usr::Vec<uint8_t> item;
        uint64_t total = 0;
        for (size_t i = 0; i < n; ++i) {
            total += u[i].count;
            if (!refs.push(Ref{u[i].ref, u[i].count, u[i].ref.order()})) return false;
        }
        usr::sort(refs, [](const Ref& a, const Ref& b) { return a.ref.type != b.ref.type ? a.ref.type < b.ref.type : a.order > b.order; });
        BtrfsKey key{u->start, kKeyExtentItem, u->len};
        if (u->is_node && fs.skinny_metadata) key = BtrfsKey{u->start, kKeyMetadataItem, u->level};
        if (!item.resize(kExtentItemHeaderSize + (u->is_node && !fs.skinny_metadata ? kKeySize + 1u : 0u))) return false;
        __builtin_memset(item.data(), 0, item.size());
        wr_le64(item.data() + kExtentItemRefs, total);
        wr_le64(item.data() + kExtentItemGeneration, u->generation);
        wr_le64(item.data() + kExtentItemFlags, !u->is_node ? kExtentFlagData : kExtentFlagTreeBlock | (u->is_full ? kExtentFlagFullBackref : 0u));
        if (u->is_node && !fs.skinny_metadata) write_key(item.data() + kExtentItemHeaderSize, u->first), item[kExtentItemHeaderSize + kKeySize] = u->level;
        size_t i = 0;
        for (; i < refs.size(); ++i) {
            const size_t at = item.size(), size = 1u + refs[i].ref.size();
            if (at + size >= (fs.nodesize - kHeaderSize) / 16u - kItemSize) break;
            if (!item.resize(at + size)) return false;
            item[at] = refs[i].ref.type;
            refs[i].ref.encode(item.data() + at + 1u);
            if (refs[i].ref.has_count()) wr_le32(item.data() + at + 1u + refs[i].ref.count_at(), refs[i].count);
        }
        if (!fs.change_item(fs.extent_root, key, item.data(), static_cast<uint32_t>(item.size()))) return false;
        for (; i < refs.size(); ++i) { // in items of their own, those with the same hash one after the other
            const ExtentRef& ref = refs[i].ref;
            const bool with_key = ref.type == kKeyExtentDataRef;
            uint8_t body[28]{};
            BtrfsKey k{u->start, ref.type, refs[i].order};
            usr::Vec<uint8_t> there;
            while (with_key && fs.read_item(fs.extent_root, k, there)) ++k.offset;
            if (with_key) ref.encode(body);
            if (ref.has_count()) wr_le32(body + (with_key ? 24u : 0u), refs[i].count);
            if (!fs.change_item(fs.extent_root, k, body, with_key ? 28u : ref.has_count() ? 4u : 0u)) return false;
        }
        return true;
    }

    // New trees for the space, by what the others use. The old ones are valid until the commit.
    const char* rebuild_space() {
        constexpr const char* kFailed = "cannot make a new extent tree";
        const uint64_t log_root = rd_le64(fs.sb_raw + kSuperLogRoot);
        usr::Vec<AllocRange> old, gaps;
        fs.used_extents.clear();
        bool ok = true;
        each_extent([&](const Use* u, size_t) {
            ok = ok && fs.used_extents.push(AllocRange{u->start, u->len});
            if (u->is_node && is_space_tree(u->ref.id)) ok = ok && old.push(AllocRange{u->start, u->len});
        });
        if (!ok || !fs.reserve_log() || !fs.reserve_superblocks() || !walk(true)) return kFailed;
        merge_uses();
        if (trees_broken || !count_space() || !start_changes()) return kFailed;

        fs.bytes_used = 0;
        fs.metadata_free = 0;
        for (size_t i = 0; i < fs.chunks.size(); ++i) {
            ChunkEntry& c = fs.chunks[i];
            c.used_change = 0;
            c.free_extents = 0;
            c.free_bitmaps = c.free_changed = false;
            c.free_known = true;
            fs.bytes_used += used[i];
            if (BtrfsFs::can_allocate(c, kBgMetadata)) fs.metadata_free += fs.free_length(c);
        }
        const bool with_free_space = (fs.compat_ro_flags & kCompatRoFreeSpaceTree) != 0, with_groups = (fs.compat_ro_flags & kCompatRoBlockGroupTree) != 0;
        if (with_free_space) fs.compat_ro_flags |= kCompatRoFreeSpaceValid;
        wr_le64(fs.sb_raw + kSuperCompatRo, fs.compat_ro_flags);
        fs.extent_root = fs.free_space_root = fs.block_group_root = TreeRoot{};
        if (!new_tree(fs.extent_root, kExtentTreeObjectId) || (with_groups && !new_tree(fs.block_group_root, kBlockGroupTreeObjectId)) ||
            (with_free_space && !new_tree(fs.free_space_root, kFreeSpaceTreeObjectId))) return kFailed;
        for (size_t i = 0; i < fs.chunks.size(); ++i) {
            const uint64_t logical = fs.chunks[i].logical, length = fs.chunks[i].length;
            if (!fs.put_block_group_item(logical, length, fs.chunks[i].type, used[i])) return kFailed;
            if (!with_free_space) continue;
            if (!free_ranges(fs.chunks[i], gaps)) return kFailed;
            for (const AllocRange& g : gaps) {
                if (!fs.put_free_extent(g.start, g.start + g.len)) return kFailed;
            }
            fs.chunks[i].free_extents = static_cast<uint32_t>(gaps.size());
            if (!fs.write_free_space_info(fs.chunks[i]) || !fs.use_free_bitmaps(fs.chunks[i])) return kFailed;
        }
        each_extent([&](const Use* u, size_t n) { ok = ok && (fs.metadata_free > fs.nodesize * uint64_t{kSpareNodes} || fs.add_block_group(kBgMetadata)) && put_extent(u, n); });
        for (const AllocRange& r : old) ok = ok && fs.deferred_frees.push(r);
        if (!ok) return fs.aborted ? kFailed : "no space for a new extent tree";
        return (log_root != 0 ? fs.replay_log() : fs.commit_transaction()) ? nullptr : kFailed;
    }

    bool new_tree(TreeRoot& tree, uint64_t id) {
        uint8_t raw[kRootItemSize]{};
        TreeRoot there{};
        tree.objectid = id;
        const bool has_item = fs.load_tree_root(id, there);
        fs.init_root_item(raw, 0);
        return fs.start_tree(tree) && (has_item || fs.change_item(fs.root_tree, BtrfsKey{id, kKeyRootItem, 0}, raw, sizeof(raw)));
    }

    // Takes a name out of all places, and enters it again if it leads to an inode.
    bool fix_name(TreeRoot& tree, const Fix& f) {
        usr::Vec<char> name;
        usr::Vec<BtrfsKey> keys;
        uint64_t child = 0;
        const auto is_it = [&](const uint8_t* n, size_t len) { return hash_of(n, len) == f.hash && (!name.empty() || name.append(reinterpret_cast<const char*>(n), len)); };
        BtrfsInode n{}, dir{};
        for (const uint64_t ino : f.children) {
            bool has_ref = false;
            for (uint8_t type = kKeyInodeRef; ino && type <= kKeyInodeExtref; ++type) {
                (void)fs.btree_scan(tree.bytenr, BtrfsKey{ino, type, 0}, BtrfsKey{ino, type, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
                    return BtrfsFs::each_name(k, data, size, [&](const BtrfsFs::NameRef& r) { return !(has_ref = r.dir == f.ino && is_it(r.name, r.len)); });
                });
            }
            if (ino && fs.read_inode(tree, ino, &n) && (child == 0 || has_ref)) child = ino;
        }
        constexpr uint8_t kEntries[] = {kKeyDirItem, kKeyDirIndex};
        for (const uint8_t type : kEntries) {
            (void)fs.btree_scan(tree.bytenr, BtrfsKey{f.ino, type, 0}, BtrfsKey{f.ino, type, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
                bool has = false;
                (void)BtrfsFs::each_entry(data, size, [&](const uint8_t*, size_t, const uint8_t* s, size_t len) { return !(has = has || is_it(s, len)); });
                return !has || keys.push(k);
            });
        }
        if (name.failed() || keys.failed() || !fs.make_room()) return false;
        usr::Vec<uint8_t> raw, rest;
        for (const BtrfsKey& k : keys) {
            rest.clear();
            if (!fs.read_item(tree, k, raw)) return false;
            (void)BtrfsFs::each_entry(raw.data(), raw.size(), [&](const uint8_t* entry, size_t size, const uint8_t* s, size_t len) { return hash_of(s, len) == f.hash || rest.append(entry, size); });
            if (!fs.change_item(tree, k, rest.empty() ? nullptr : rest.data(), static_cast<uint32_t>(rest.size()))) return false;
        }
        for (const uint64_t ino : f.children) {
            BtrfsKey key{};
            while (ino && !name.empty() && fs.find_inode_ref(tree, ino, f.ino, name.data(), name.size(), &key, rest)) {
                if (!fs.change_item(tree, key, rest.empty() ? nullptr : rest.data(), static_cast<uint32_t>(rest.size()))) return false;
            }
        }
        if (name.empty() || name.size() > 255u || child == 0 || !fs.read_inode(tree, f.ino, &dir) || !dir.is_dir || !fs.read_inode(tree, child, &n)) return !fs.aborted;
        return fs.add_dir_entry(tree, f.ino, child, type_of(n.mode), name.data(), name.size());
    }

    // Makes the item of an inode again, with what its other items tell about it. Its owner and mode are lost.
    bool restore_inode(TreeRoot& tree, uint64_t ino) {
        BtrfsInode n{};
        usr::Vec<BtrfsFs::OldExtent> exts;
        uint64_t dir = 0, index = 0;
        uint8_t type = 0;
        const auto read_type = [&](uint64_t from, uint64_t first, uint64_t last, uint8_t* out) {
            (void)fs.btree_scan(tree.bytenr, BtrfsKey{from, kKeyDirIndex, first}, BtrfsKey{from, kKeyDirIndex, last}, [&](const BtrfsKey&, const uint8_t* data, size_t size) {
                return size < kDirItemHeaderSize || (*out = data[kDirType], false);
            });
        };
        if (fs.read_inode(tree, ino, &n)) return true;
        (void)fs.btree_scan(tree.bytenr, BtrfsKey{ino, kKeyInodeRef, 0}, BtrfsKey{ino, kKeyInodeExtref, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
            return BtrfsFs::each_name(k, data, size, [&](const BtrfsFs::NameRef& r) { return dir = r.dir, index = r.index, false; });
        });
        if (dir != 0 && dir != ino) read_type(dir, index, index, &type);
        uint8_t entry = 0;
        read_type(ino, 0, ~0ULL, &entry);
        fs.collect_extents(tree, ino, exts);
        n.ino = ino;
        n.root = tree.objectid;
        n.is_dir = entry != 0 || type == kFtDir || ino == tree.dirid;
        n.mode = n.is_dir ? 0040700u : type == kFtSymlink ? 0120777u : 0100600u;
        n.nlink = 1;
        n.mtime_sec = n.ctime_sec = now;
        if (!n.is_dir && !exts.empty()) n.size = exts.back().end();
        return !exts.failed() && fs.make_room() && fs.write_inode_item(n);
    }

    // The number of names, the size of a directory and the bytes of a file, by what there is
    bool fix_inode(TreeRoot& tree, uint64_t ino) {
        BtrfsInode n{};
        usr::Vec<BtrfsFs::OldExtent> exts;
        if (!fs.read_inode(tree, ino, &n)) return true; // removed
        if (n.is_dir) {
            n.nlink = 1;
            n.size = 0;
            (void)fs.btree_scan(tree.bytenr, BtrfsKey{ino, kKeyDirIndex, 0}, BtrfsKey{ino, kKeyDirIndex, ~0ULL}, [&](const BtrfsKey&, const uint8_t* data, size_t size) {
                return BtrfsFs::each_entry(data, size, [&](const uint8_t*, size_t, const uint8_t*, size_t len) { return n.size += len * 2u, true; });
            });
        } else {
            n.nlink = 0;
            for (uint8_t type = kKeyInodeRef; type <= kKeyInodeExtref; ++type) {
                (void)fs.btree_scan(tree.bytenr, BtrfsKey{ino, type, 0}, BtrfsKey{ino, type, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
                    return BtrfsFs::each_name(k, data, size, [&](const BtrfsFs::NameRef&) { return ++n.nlink != 0; });
                });
            }
            fs.collect_extents(tree, ino, exts);
            n.nbytes = BtrfsFs::bytes_of(exts);
        }
        return !exts.failed() && fs.make_room() && fs.write_inode_item(n);
    }

    // Gives an inode without a name one in the directory "lost+found".
    bool link_lost(TreeRoot& tree, uint64_t ino) {
        static constexpr char kLost[] = "lost+found";
        BtrfsInode top{}, dir{}, n{};
        DirEntry e{};
        char name[24];
        if (!fs.read_inode(tree, tree.dirid, &top) || !fs.read_inode(tree, ino, &n)) return !fs.aborted;
        if (fs.dir_lookup(tree, top.ino, kLost, sizeof(kLost) - 1u, &e)) {
            if (e.is_subvol || !fs.read_inode(tree, e.id, &dir) || !dir.is_dir) return true; // the next check finds it again
        } else if (!fs.create_entry(top, kLost, sizeof(kLost) - 1u, 0040700u, 0, 0, &dir)) {
            return false;
        }
        const size_t len = abi::fmt_buf(name, "%llu", num(ino));
        return fs.make_room() && (fs.dir_lookup(tree, dir.ino, name, len, &e) || fs.add_dir_entry(tree, dir.ino, ino, type_of(n.mode), name, len));
    }

    // The names come first: sizes and counts follow from them.
    const char* repair_files() {
        constexpr const char* kFailed = "cannot repair the files";
        if (!fs.probe_and_mount(true) || fs.read_only) return "cannot be mounted for writing";
        for (TreeRoot& t : fs.subvols) t.flags &= ~kSubvolReadOnly; // only here, not in its item
        for (const AllocRange& r : extra_sums) {
            if (!fs.make_room() || !fs.remove_csums(r.start, r.len)) return kFailed;
        }
        for (const Fix& f : fixes) {
            if (f.kind == Fix::kItem && fs.find_subvol(f.root) && (!fs.make_room() || !fs.remove_item(fs.tree_of(f.root), BtrfsKey{f.ino, static_cast<uint8_t>(f.children[0]), f.hash}))) return kFailed;
        }
        for (const Fix& f : fixes) {
            if (f.kind == Fix::kNoItem && fs.find_subvol(f.root) && !restore_inode(fs.tree_of(f.root), f.ino)) return kFailed;
        }
        for (const Fix& f : fixes) {
            if (f.kind == Fix::kName && fs.find_subvol(f.root) && !fix_name(fs.tree_of(f.root), f)) return kFailed;
        }
        for (const Fix& f : fixes) {
            if (!fs.find_subvol(f.root)) continue;
            TreeRoot& tree = fs.tree_of(f.root);
            if ((f.kind == Fix::kLost && !link_lost(tree, f.ino)) || (f.kind == Fix::kDead && (!fs.make_room() || !fs.drop_inode(tree, f.ino)))) return kFailed;
        }
        for (const Fix& f : fixes) {
            if (!fs.find_subvol(f.root)) continue;
            if (!fix_inode(fs.tree_of(f.root), f.ino)) return kFailed;
            for (const uint64_t ino : f.children) {
                if (ino && f.kind == Fix::kName && !fix_inode(fs.tree_of(f.root), ino)) return kFailed;
            }
        }
        return fs.commit_transaction() ? nullptr : kFailed;
    }

    bool write_supers() {
        for (const uint64_t at : kSuperblocks) {
            if (at + kSuperblockSize > rd_le64(super + kSuperTotalBytes)) break;
            wr_le64(super + kSuperBytenr, at);
            stamp_csum(rd_le16(super + kSuperCsumType), super, kSuperblockSize);
            if (!io.put(at, super, kSuperblockSize)) return false;
        }
        use_super = false;
        return true;
    }

    // --- All of it ---

    int run() {
        constexpr const char* kNoMemory = "not enough memory";
        if (const char* const why = choose_super()) return failed(why);
        if ((rd_le64(super + kSuperIncompat) & ~kIncompatWritable) != 0 ||
            (rd_le64(super + kSuperCompatRo) & ~(kCompatRoFreeSpaceTree | kCompatRoFreeSpaceValid | kCompatRoBlockGroupTree)) != 0) return failed("the file system has features that are not supported");
        fs.io.ctx = this;
        fs.io.read_phys = read_phys;
        fs.io.write_phys = write_phys;
        fs.io.now_sec = now_sec;
        if (!fs.probe_and_mount(false)) return failed("the root, chunk or top level tree cannot be read");
        bool moving = false;
        (void)fs.btree_scan(fs.root_tree.bytenr, BtrfsKey{kTreeRelocObjectId, kKeyRootItem, 0}, BtrfsKey{kTreeRelocObjectId, kKeyRootItem, ~0ULL}, [&](const BtrfsKey&, const uint8_t*, size_t) { return !(moving = true); });
        if (moving) return failed("a balance was interrupted, which has to be finished by Linux first");
        if (rd_le64(super + kSuperLogRoot) != 0) io.say("there is a log tree: the next mount for writing replays it");

        if (!walk(false)) return failed(kNoMemory);
        merge_uses();
        check_overlaps();
        if (!check_device()) return failed(kNoMemory);
        if (!trees_broken) {
            if (!check_extent_tree() || !count_space()) return failed(kNoMemory);
            check_block_groups();
            if (!check_free_space() || !check_csums()) return failed("cannot check the free space or the checksums");
            for (const TreeRoot& t : fs.subvols) {
                if (t.refs != 0 && !check_subvol(t)) return failed(kNoMemory);
            }
            if (check_data && !verify_data()) return failed("cannot check the data");
        }
        if (found > kMostShown) io.say("and %u more", found - kMostShown);
        uint64_t total = 0;
        for (const uint64_t n : used) total += n;
        if (trees_broken) io.say("trees are damaged: what follows from them cannot be checked");
        else io.say("%llu files, %llu directories, %u subvolumes, %llu of %llu bytes used", num(files), num(dirs), static_cast<unsigned>(fs.subvols.size()), num(total), num(fs.total_bytes));
        if (found == 0) return usr::kFsckClean;
        if (!repair) return usr::kFsckDamaged;
        if (trees_broken) {
            if (bad_supers) (void)write_supers();
            return usr::kFsckDamaged;
        }
        if (!bad_supers && !space_wrong && !mended && fixes.empty() && extra_sums.empty()) return usr::kFsckDamaged;

        fs.io.log = log;
        if (bad_supers && !write_supers()) return failed("cannot write the superblock");
        if (space_wrong) {
            if (const char* const why = rebuild_space()) return failed(why);
        }
        if (!fixes.empty() || !extra_sums.empty()) {
            if (const char* const why = repair_files()) return failed(why);
        }
        return usr::kFsckRepaired;
    }
};

// Repairs until a check finds nothing, or nothing that can be repaired: names can lead to an inode only after that is there again.
inline int check_volume(const usr::VolumeIo& io, bool repair, bool check_data, uint64_t now) {
    int status = usr::kFsckClean;
    bool repaired = false;
    for (int pass = 0; pass < 4; ++pass) {
        void* const memory = usr::malloc(sizeof(Checker));
        if (!memory) return usr::kFsckFailed;
        auto* const c = new (memory) Checker{io, repair, check_data, now};
        if (pass) io.say("checking again");
        status = c->run();
        usr::destroy(c);
        if (status != usr::kFsckRepaired) break;
        repaired = true;
    }
    return status == usr::kFsckClean && repaired ? usr::kFsckRepaired : status == usr::kFsckRepaired ? usr::kFsckDamaged : status;
}

} // namespace btrfs
