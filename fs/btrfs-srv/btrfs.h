// Single-device Btrfs CoW read/write filesystem core
// Native multi-device Btrfs pools are intentionally unsupported (use LVM2).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"
#include "common/compress.h"
#include "common/crc32c.h"
#include "common/decompress.h"
#include "common/lru_cache.h"
#include "common/sort.h"
#include "common/vec.h"
#include "crypto/blake2.h"
#include "crypto/sha256.h"
#include "fs/btrfs.h"

namespace btrfs {

constexpr size_t   kMaxInlineBytes       = 2048u;
constexpr uint64_t kEmptySubvolIno       = 2ULL; // of the empty directory where a snapshot has a subvolume of its source
constexpr uint64_t kIncompatWritable       = (1ULL << 10) - 1u; // these and the older ones
constexpr uint32_t kFewestCached         = 32u; // nodes
constexpr size_t   kWriteRun             = 256u << 10; // bytes of neighbouring nodes that are written together
constexpr uint64_t kMostReserved         = 512ULL << 20; // bytes of metadata for a commit, as in Linux
constexpr uint64_t kChangeSpace          = 256u; // bytes in half full leaves for the items of a node, in the extent and free space tree
constexpr uint32_t kMostLinks            = 65535u; // as in Linux
constexpr uint64_t kSpareNodes           = 128u;  // of metadata, that removing files can still use

// --- Checksums (CRC32C Castagnoli, XXH64, SHA-256, BLAKE2b-256) ---

// Btrfs CRC32C: ~crc32c(~0u, data, len)
inline uint32_t btrfs_crc32c(const uint8_t* data, size_t len) {
    return ~usr::crc32c(0xFFFFFFFFu, data, len);
}

// Btrfs DIR_ITEM name hash: crc32c(~1u, name, len) without final invert (Linux fs/btrfs/hash.h).
inline uint64_t btrfs_name_hash(const char* name, size_t len) {
    return static_cast<uint64_t>(usr::crc32c(0xFFFFFFFEu, reinterpret_cast<const uint8_t*>(name), len));
}

inline bool csum_supported(uint16_t csum_type) {
    return csum_type <= kCsumTypeBlake2;
}

inline uint32_t csum_bytes_for(uint16_t csum_type) {
    if (csum_type == kCsumTypeCrc32c) return 4u;
    if (csum_type == kCsumTypeXxh64) return 8u;
    return 32u;
}

inline void compute_csum(uint16_t csum_type, const uint8_t* data, size_t len, uint8_t out[kCsumSize]) {
    __builtin_memset(out, 0, kCsumSize);
    if (csum_type == kCsumTypeCrc32c) {
        wr_le32(out, btrfs_crc32c(data, len));
    } else if (csum_type == kCsumTypeXxh64) {
        wr_le64(out, usr::xxh64(data, len));
    } else if (csum_type == kCsumTypeSha256) {
        crypto::Sha256 h;
        h.update(data, len);
        h.final(out);
    } else if (csum_type == kCsumTypeBlake2) {
        crypto::Blake2b h(32u);
        h.update(data, len);
        h.final(out);
    }
}

inline bool verify_csum(uint16_t csum_type, const uint8_t* buf, size_t total_len) {
    if (total_len <= kCsumSize) return false;
    if (!csum_supported(csum_type)) return false;
    uint8_t calc[kCsumSize]{};
    compute_csum(csum_type, buf + kCsumSize, total_len - kCsumSize, calc);
    return __builtin_memcmp(buf, calc, csum_bytes_for(csum_type)) == 0;
}

// Btrfs LZO extent framing: 4-byte LE total length, followed by per-sector 4-byte LE chunk lengths
// (zero-padded to the next sector boundary if fewer than 4 bytes remain in the current sector).
inline bool decompress_btrfs_lzo(const uint8_t* src, size_t src_len, uint8_t* dst, size_t dst_cap,
                                 uint32_t sectorsize, size_t* out_len) {
    if (!src || src_len < 4u || sectorsize < 4u) return false;
    const uint32_t tot_len = rd_le32(src);
    if (tot_len < 4u || tot_len > src_len) return false;
    size_t pos = 4u, op = 0u;
    while (pos < tot_len) {
        const size_t rem = sectorsize - (pos % sectorsize);
        if (rem < 4u) {
            if (pos + rem >= tot_len) break;
            pos += rem;
        }
        if (tot_len - pos < 4u) return false;
        const uint32_t clen = rd_le32(src + pos);
        pos += 4u;
        if (clen == 0u || clen > tot_len - pos) return false;
        size_t dec = 0u;
        if (!usr::decompress_lzo1x(src + pos, clen, dst + op, dst_cap - op, &dec)) return false;
        pos += clen;
        op += dec;
    }
    if (out_len) *out_len = op;
    return true;
}

inline size_t compress_btrfs_lzo(usr::Lzo1xCompressor& lzo, const uint8_t* src, size_t len,
                                 uint8_t* dst, size_t room, uint32_t sectorsize) {
    if (!src || !dst || len == 0u || room < 8u || sectorsize < 4u) return 0u;
    size_t pos = 4u;
    for (size_t at = 0u; at < len; at += sectorsize) {
        const size_t chunk = (len - at) < sectorsize ? (len - at) : sectorsize;
        const size_t rem = sectorsize - (pos % sectorsize);
        if (rem < 4u) {
            if (pos + rem > room) return 0u;
            __builtin_memset(dst + pos, 0, rem);
            pos += rem;
        }
        if (room - pos <= 4u) return 0u;
        const size_t clen = lzo.compress(src + at, chunk, dst + pos + 4u, room - pos - 4u);
        if (clen == 0u) return 0u;
        wr_le32(dst + pos, static_cast<uint32_t>(clen));
        pos += 4u + clen;
    }
    wr_le32(dst, static_cast<uint32_t>(pos));
    return pos;
}

inline void stamp_csum(uint16_t csum_type, uint8_t* buf, size_t total_len) {
    if (total_len <= kCsumSize) return;
    compute_csum(csum_type, buf + kCsumSize, total_len - kCsumSize, buf);
}

// --- Core Structures ---

struct ChunkStripe {
    uint64_t devid;
    uint64_t offset;
};

struct ChunkEntry {
    uint64_t logical;
    uint64_t length;
    uint64_t stripe_len;
    uint64_t type;
    uint16_t num_stripes;
    uint16_t sub_stripes;
    uint32_t first_stripe;
    int64_t  used_change = 0; // in this transaction, not in the extent tree yet
    uint32_t free_extents = 0; // in the free space tree
    bool     free_bitmaps = false;
    bool     free_known = false;
    bool     free_changed = false; // the item with these is out of date
};

struct AllocRange {
    uint64_t start;
    uint64_t len;
};

struct BtrfsInode {
    uint64_t ino;
    uint64_t root; // the subvolume
    uint64_t size;
    uint64_t nbytes;
    uint32_t nlink;
    uint32_t uid;
    uint32_t gid;
    uint32_t mode;
    uint64_t mtime_sec;
    uint32_t mtime_nsec;
    uint64_t ctime_sec;
    uint32_t ctime_nsec;
    uint64_t sequence;
    uint64_t flags;
    bool     is_dir;
    bool     is_symlink;
};

struct BtrfsBlockIo {
    void* ctx = nullptr;
    bool (*read_phys)(void* ctx, uint64_t phys_off, uint8_t* out, size_t len) = nullptr;
    bool (*write_phys)(void* ctx, uint64_t phys_off, const uint8_t* in, size_t len) = nullptr;
    bool (*sync)(void* ctx) = nullptr;
    uint64_t (*now_sec)(void* ctx) = nullptr;
    void (*log)(void* ctx, const char* msg) = nullptr;
    bool (*is_open)(void* ctx, uint64_t root, uint64_t ino) = nullptr;
    bool (*random)(void* ctx, uint8_t* out, size_t len) = nullptr;
};

struct TreeRoot {
    uint64_t objectid = 0;
    uint64_t bytenr = 0;
    uint8_t  level = 0;
    uint64_t generation = 0;
    uint64_t bytes_used = 0;
    bool     dirty = false; // its root item is out of date
    uint64_t dirid = kFirstFreeObjectId;
    uint64_t last_snapshot = 0; // nodes up to this generation can belong to other trees, too
    uint64_t flags = 0;
    uint32_t refs = 1; // none: it is being removed
    BtrfsKey drop_progress{}; // Linux has removed what comes before it
    uint8_t  drop_level = 0;
    uint64_t next_ino = 0; // not known yet

    static bool is_subvol(uint64_t id) { return id == kFsTreeObjectId || (id >= kFirstFreeObjectId && id <= kLastFreeObjectId); }
    bool is_subvol() const { return is_subvol(objectid); }
};

struct DirEntry {
    uint64_t id; // inode, or subvolume
    uint64_t index;
    uint8_t  type;
    bool     is_subvol;
};

// Space in use, with an item in the extent tree
struct Extent {
    uint64_t start;
    uint64_t len;
    bool     is_node;
    uint8_t  level;
};

// Who uses an extent: the nodes of a tree ("id"), or one node ("id") that several trees have
struct ExtentRef {
    uint8_t  type;
    uint64_t id;
    uint64_t ino = 0;
    uint64_t offset = 0; // where the extent would start in the file

    size_t size() const { return type == kKeyExtentDataRef ? 28u : type == kKeySharedDataRef ? 12u : 8u; }
    size_t count_at() const { return type == kKeyExtentDataRef ? 24u : 8u; }
    bool has_count() const { return type == kKeyExtentDataRef || type == kKeySharedDataRef; }
    // Items of the extent tree have references in this order, the highest first.
    uint64_t order() const {
        if (type != kKeyExtentDataRef) return id;
        uint8_t raw[24];
        encode(raw);
        return (uint64_t{usr::crc32c(~0u, raw, 8)} << 31) ^ usr::crc32c(~0u, raw + 8, 16);
    }
    void encode(uint8_t* p) const {
        wr_le64(p, id);
        if (type == kKeyExtentDataRef) wr_le64(p + 8, ino), wr_le64(p + 16, offset);
    }
    static ExtentRef decode(uint8_t type, const uint8_t* p) {
        return type == kKeyExtentDataRef ? ExtentRef{type, rd_le64(p), rd_le64(p + 8), rd_le64(p + 16)} : ExtentRef{type, rd_le64(p)};
    }
    bool operator==(const ExtentRef& o) const { return type == o.type && id == o.id && ino == o.ino && offset == o.offset; }
};

// A tree block that this transaction adds to the extent tree or removes from it
struct BlockChange {
    uint64_t logical;
    uint64_t owner;
    BtrfsKey first;
    uint8_t  level;
    bool     added;
};

struct MountOpts {
    const char* subvol = nullptr;
    uint64_t    subvolid = 0;
    bool        has_subvolid = false;
};

struct BtrfsFs {
    using MountOpts = btrfs::MountOpts;
    BtrfsBlockIo io{};

    bool     mounted = false;
    bool     read_only = true;
    bool     dirty = false;
    bool     aborted = false; // a change failed: back to the last commit, and read only

    uint8_t  sb_raw[kSuperblockSize]{};
    uint8_t  fsid[16]{};
    uint8_t  chunk_tree_uuid[16]{};
    uint64_t generation = 0;
    uint64_t total_bytes = 0;
    uint64_t bytes_used = 0;
    uint64_t root_dir_objectid = 0;
    uint32_t sectorsize = 4096u;
    uint32_t nodesize = 16384u;
    uint16_t csum_type = kCsumTypeCrc32c;
    uint64_t incompat_flags = 0;
    uint64_t compat_ro_flags = 0;
    bool     skinny_metadata = false;

    TreeRoot root_tree{};
    usr::Vec<TreeRoot> subvols{}; // sorted by id, the top level is the first
    TreeRoot no_subvol{};
    TreeRoot uuid_root{};
    TreeRoot extent_root{};
    TreeRoot csum_root{};
    TreeRoot chunk_tree{}; // the superblock has its root
    TreeRoot dev_root{};
    TreeRoot block_group_root{}; // none: in the extent tree
    TreeRoot free_space_root{};
    uint64_t full_types = 0; // for which the device has no space for another block group
    BtrfsInode root_inode{};
    bool replaying = false; // the log tree, in one transaction
    BtrfsKey convert_from{}; // of the subvolume that is being removed: the nodes before are done
    uint64_t convert_id = 0; // of the subvolume that this key is for

    usr::Vec<ChunkEntry>  chunks{};
    usr::Vec<ChunkStripe> stripes{};
    usr::Vec<AllocRange>  used_extents{}; // sorted by start
    uint64_t metadata_free = 0;
    usr::Vec<BlockChange> block_changes{};

    size_t cache_bytes = 1u << 20; // for nodes, set before the volume is mounted
    usr::LruCacheCore nodes{}; // a changed one stays here until the commit, or until most of them are changed
    usr::Vec<uint8_t> nodes_buf{};
    usr::Vec<uint32_t> changed{};
    usr::Vec<uint8_t> run_buf{};
    usr::Vec<uint8_t> level_buf{};
    usr::Vec<uint8_t> nested_level_buf{};
    uint32_t scan_depth = 0;
    usr::Vec<uint8_t> path_buf{}; // the nodes that change_item() came by
    usr::Vec<uint8_t> node_buf{};
    uint64_t mounted_subvol = kFsTreeObjectId;
    usr::ZstdCompressor compressor{};
    usr::ZlibCompressor zlib_compressor{};
    usr::Lzo1xCompressor lzo_compressor{};
    usr::Vec<uint8_t> unpacked{}; // the compressed extent that was read last
    uint64_t unpacked_at = 0;

    // Pending frees deferred until after commit_transaction writes the new superblock
    // so CoW never overwrites blocks referenced by the previous committed generation!
    usr::Vec<AllocRange> deferred_frees{};

    bool read_phys(uint64_t phys_off, uint8_t* out, size_t len) const {
        return io.read_phys && io.read_phys(io.ctx, phys_off, out, len);
    }

    bool write_phys(uint64_t phys_off, const uint8_t* in, size_t len) const {
        return io.write_phys && io.write_phys(io.ctx, phys_off, in, len);
    }

    uint64_t now_sec() const {
        return io.now_sec ? io.now_sec(io.ctx) : 0ULL;
    }

    void log_msg(const char* s) const {
        if (io.log) io.log(io.ctx, s);
    }

    TreeRoot* find_subvol(uint64_t id) {
        size_t lo = 0, hi = subvols.size();
        while (lo < hi) {
            const size_t mid = (lo + hi) / 2u;
            if (subvols[mid].objectid < id) lo = mid + 1u;
            else hi = mid;
        }
        return lo < subvols.size() && subvols[lo].objectid == id ? &subvols[lo] : nullptr;
    }

    // Without the subvolume the tree cannot be read.
    TreeRoot& tree_of(uint64_t id) {
        TreeRoot* const tree = find_subvol(id);
        return tree ? *tree : no_subvol = TreeRoot{};
    }
    TreeRoot& tree_of(const BtrfsInode& n) { return tree_of(n.root); }
    TreeRoot& top() { return tree_of(kFsTreeObjectId); }

    bool can_change(const BtrfsInode& n) {
        const TreeRoot& tree = tree_of(n);
        return !read_only && n.ino != kEmptySubvolIno && tree.bytenr != 0 && tree.refs != 0 && (tree.flags & kSubvolReadOnly) == 0;
    }

    // --- Chunk mapping ---

    bool add_chunk(uint64_t logical, const uint8_t* data, size_t size) {
        if (size < kChunkHeaderSize) return false;
        const uint64_t length = rd_le64(data + kChunkLength);
        const uint64_t stripe_len = rd_le64(data + kChunkStripeLen);
        const uint64_t type = rd_le64(data + kChunkType);
        const uint16_t num_stripes = rd_le16(data + kChunkStripes);
        const uint16_t sub_stripes = rd_le16(data + kChunkSubStripes);
        if (length == 0 || num_stripes == 0) return false;
        if (kChunkHeaderSize + static_cast<size_t>(num_stripes) * kStripeSize > size) return false;

        for (size_t i = 0; i < chunks.size(); ++i) {
            if (chunks[i].logical == logical) return true;
        }
        const uint32_t first = static_cast<uint32_t>(stripes.size());
        for (uint16_t i = 0; i < num_stripes; ++i) {
            const uint8_t* sp = data + kChunkHeaderSize + static_cast<size_t>(i) * kStripeSize;
            if (!stripes.push(ChunkStripe{rd_le64(sp + kStripeDevid), rd_le64(sp + kStripeOffset)})) return false;
        }
        return chunks.push(ChunkEntry{logical, length, stripe_len, type, num_stripes, sub_stripes, first});
    }

    ChunkEntry* find_chunk(uint64_t logical) { return const_cast<ChunkEntry*>(static_cast<const BtrfsFs*>(this)->find_chunk(logical)); }

    const ChunkEntry* find_chunk(uint64_t logical) const {
        for (size_t i = 0; i < chunks.size(); ++i) {
            if (logical >= chunks[i].logical && logical < chunks[i].logical + chunks[i].length) {
                return &chunks[i];
            }
        }
        return nullptr;
    }

    bool map_logical(uint64_t logical, uint64_t* phys_out, uint64_t* avail_out) const {
        const ChunkEntry* c = find_chunk(logical);
        if (!c) return false;
        const uint64_t off = logical - c->logical;
        const uint64_t rem = c->length - off;
        if ((c->type & (kBgRaid5 | kBgRaid6)) != 0) return false;
        if ((c->type & kBgRaid0) != 0 && c->num_stripes > 1 && c->stripe_len > 0) {
            const uint64_t stripe_nr = off / c->stripe_len;
            const uint64_t stripe_off = off % c->stripe_len;
            const size_t stripe_idx = static_cast<size_t>(stripe_nr % c->num_stripes);
            const uint64_t stripe_row = stripe_nr / c->num_stripes;
            *phys_out = stripes[c->first_stripe + stripe_idx].offset + stripe_row * c->stripe_len + stripe_off;
            const uint64_t stripe_avail = c->stripe_len - stripe_off;
            *avail_out = (stripe_avail < rem) ? stripe_avail : rem;
            return true;
        }
        *phys_out = stripes[c->first_stripe].offset + off;
        *avail_out = rem;
        return true;
    }

    bool read_logical(uint64_t logical, uint8_t* out, size_t len) const {
        size_t done = 0;
        while (done < len) {
            uint64_t phys = 0, avail = 0;
            if (!map_logical(logical + done, &phys, &avail) || avail == 0) return false;
            size_t take = len - done;
            if (take > avail) take = static_cast<size_t>(avail);
            if (!read_phys(phys, out + done, take)) return false;
            done += take;
        }
        return true;
    }

    // How often the volume has what is stored there: each stripe of a mirrored chunk has all of it.
    uint16_t copies_of(uint64_t logical) const {
        const ChunkEntry* const c = find_chunk(logical);
        return !c ? 0u : (c->type & (kBgDup | kBgRaid1)) != 0 ? c->num_stripes : 1u;
    }

    bool read_copy(uint64_t logical, uint16_t copy, uint8_t* out, size_t len) const {
        const ChunkEntry* const c = find_chunk(logical);
        if (copy == 0) return read_logical(logical, out, len);
        return c && copy < c->num_stripes && len <= c->logical + c->length - logical && read_phys(stripes[c->first_stripe + copy].offset + (logical - c->logical), out, len);
    }

    // Whether these are the bytes of the node at that place. Volumes with unknown checksums are only read, without a check.
    bool is_node(const uint8_t* node, uint64_t logical) const {
        return rd_le64(node + kNodeBytenr) == logical && (!csum_supported(csum_type) || verify_csum(csum_type, node, nodesize));
    }

    // Read file data and verify sector checksums from csum_root, falling back to mirrored copies on mismatch.
    bool read_verified_data(uint64_t logical, uint8_t* dst, size_t len, bool verify_sums) {
        if (!verify_sums || len == 0u || csum_root.bytenr == 0u || !csum_supported(csum_type)) {
            return read_logical(logical, dst, len);
        }
        constexpr size_t kRun = 256u << 10;
        const uint32_t cs = csum_bytes_for(csum_type);
        const uint64_t reach = uint64_t{nodesize} / cs * sectorsize;
        const uint64_t mask = uint64_t{sectorsize} - 1u;
        usr::Vec<uint8_t> has_sum, want, sec_buf;

        size_t done = 0u;
        while (done < len) {
            const uint64_t cur = logical + done;
            size_t step = len - done;
            const uint64_t sec_start = cur & ~mask;
            if (step > kRun) step = kRun;
            const uint64_t sec_end = (cur + step + mask) & ~mask;
            const size_t num_secs = static_cast<size_t>((sec_end - sec_start) / sectorsize);
            const size_t total_bytes = num_secs * sectorsize;

            has_sum.clear();
            want.clear();
            if (!has_sum.resize(num_secs) || !want.resize(num_secs * cs)) return false;
            __builtin_memset(has_sum.data(), 0, num_secs);

            if (!btree_scan(csum_root.bytenr,
                            BtrfsKey{kExtentCsumObjectId, kKeyExtentCsum, sec_start > reach ? sec_start - reach : 0u},
                            BtrfsKey{kExtentCsumObjectId, kKeyExtentCsum, sec_end - 1u},
                            [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
                                const uint64_t end = k.offset + (size / cs) * sectorsize;
                                if (end <= sec_start) return true;
                                uint64_t s = k.offset > sec_start ? k.offset : sec_start;
                                const uint64_t lim = end < sec_end ? end : sec_end;
                                for (; s < lim; s += sectorsize) {
                                    const size_t idx = static_cast<size_t>((s - sec_start) / sectorsize);
                                    const size_t off = static_cast<size_t>((s - k.offset) / sectorsize) * cs;
                                    __builtin_memcpy(want.data() + idx * cs, data + off, cs);
                                    has_sum[idx] = 1u;
                                }
                                return true;
                            })) {
                return false;
            }

            const bool direct = (cur == sec_start && step == total_bytes);
            uint8_t* buf = dst + done;
            if (!direct) {
                if (!sec_buf.resize(total_bytes)) return false;
                buf = sec_buf.data();
            }

            const bool bulk_ok = read_logical(sec_start, buf, total_bytes);
            for (size_t i = 0u; i < num_secs; ++i) {
                const uint64_t saddr = sec_start + i * sectorsize;
                uint8_t* const sp = buf + i * sectorsize;
                uint8_t got[kCsumSize];
                bool ok = bulk_ok;
                if (ok && has_sum[i]) {
                    compute_csum(csum_type, sp, sectorsize, got);
                    ok = __builtin_memcmp(got, want.data() + i * cs, cs) == 0;
                }
                if (!ok) {
                    const uint16_t copies = copies_of(saddr);
                    for (uint16_t c = bulk_ok ? 1u : 0u; c < copies && !ok; ++c) {
                        if (!read_copy(saddr, c, sp, sectorsize)) continue;
                        if (!has_sum[i]) {
                            ok = true;
                        } else {
                            compute_csum(csum_type, sp, sectorsize, got);
                            ok = __builtin_memcmp(got, want.data() + i * cs, cs) == 0;
                        }
                    }
                    if (!ok) {
                        log_msg("btrfs: data checksum mismatch");
                        return false;
                    }
                    log_msg("btrfs: data checksum mismatch, using good copy");
                }
            }

            if (!direct) {
                __builtin_memcpy(dst + done, buf + (cur - sec_start), step);
            }
            done += step;
        }
        return true;
    }

    // Writes to all mirrored stripes for DUP/RAID1 single-device chunks.
    bool write_logical(uint64_t logical, const uint8_t* in, size_t len) const {
        if (read_only) return false;
        size_t done = 0;
        while (done < len) {
            const ChunkEntry* c = find_chunk(logical + done);
            if (!c) return false;
            if ((c->type & (kBgRaid0 | kBgRaid10 | kBgRaid5 | kBgRaid6)) != 0) return false;
            const uint64_t off = (logical + done) - c->logical;
            const uint64_t rem = c->length - off;
            size_t take = len - done;
            if (take > rem) take = static_cast<size_t>(rem);
            for (uint16_t s = 0; s < c->num_stripes; ++s) {
                const uint64_t phys = stripes[c->first_stripe + s].offset + off;
                if (!write_phys(phys, in + done, take)) return false;
            }
            done += take;
        }
        return true;
    }

    // --- Node Cache ---

    bool init_cache() {
        uint32_t slots = usr::cache_floor_pow2(static_cast<uint32_t>(cache_bytes / nodesize));
        if (slots < kFewestCached) slots = kFewestCached;
        while (!nodes_buf.resize(usr::LruCacheCore::required_bytes(slots, nodesize))) {
            if (slots == kFewestCached) return false;
            slots /= 2u;
        }
        return nodes.init_buffer(nodes_buf.data(), nodes_buf.size(), slots, nodesize);
    }

    uint8_t* cache_slot(uint64_t logical, uint32_t* slot, bool* there) {
        *slot = nodes.insert_or_acquire(logical, [this](uint64_t at, uint8_t* node) {
            stamp_csum(csum_type, node, nodesize);
            return write_logical(at, node, nodesize);
        }, there);
        return *slot == usr::kCacheNil ? nullptr : nodes.slot_data(*slot);
    }

    bool read_node(uint64_t logical, uint8_t* dst) {
        uint32_t slot = 0;
        bool there = false;
        uint8_t* const node = cache_slot(logical, &slot, &there);
        if (!node) return false;
        bool valid = there;
        for (uint16_t i = 0, n = there ? 0 : copies_of(logical); i < n && !valid; ++i) {
            valid = read_copy(logical, i, node, nodesize) && is_node(node, logical);
            if (!valid) log_msg("btrfs: a node is damaged, see fsck.btrfs");
        }
        if (!valid) {
            (void)nodes.invalidate(logical);
            return false;
        }
        __builtin_memcpy(dst, node, nodesize);
        return true;
    }

    // Nothing on the volume refers to the changed nodes before the superblock does: they can be written at any time.
    bool write_nodes() {
        changed.clear();
        for (uint32_t i = 0; i < nodes.slot_count(); ++i) {
            if (nodes.is_dirty(i) && !changed.push(i)) return false;
        }
        usr::sort(changed, [this](uint32_t a, uint32_t b) { return nodes.slot_key(a) < nodes.slot_key(b); });
        for (size_t i = 0, n = 0; i < changed.size(); i += n) {
            const uint64_t at = nodes.slot_key(changed[i]);
            run_buf.clear();
            for (n = 0; i + n < changed.size() && nodes.slot_key(changed[i + n]) == at + n * nodesize && (n + 1u) * nodesize <= kWriteRun; ++n) {
                uint8_t* const node = nodes.slot_data(changed[i + n]);
                stamp_csum(csum_type, node, nodesize);
                if (!run_buf.append(node, nodesize)) return false;
            }
            if (!write_logical(at, run_buf.data(), run_buf.size())) return false;
            for (size_t k = i; k < i + n; ++k) nodes.mark_flushed(changed[k]);
        }
        return true;
    }

    // --- Logical Space Allocator ---

    static bool can_allocate(const ChunkEntry& c, uint64_t type_mask) {
        return (c.type & type_mask) != 0 && (c.type & (kBgRaid0 | kBgRaid10 | kBgRaid5 | kBgRaid6)) == 0;
    }

    // The first used range that does not start before a place.
    size_t used_from(uint64_t start) const {
        size_t lo = 0, hi = used_extents.size();
        while (lo < hi) {
            const size_t mid = (lo + hi) / 2u;
            if (used_extents[mid].start < start) lo = mid + 1u;
            else hi = mid;
        }
        return lo;
    }

    bool add_used_range(uint64_t start, uint64_t len) {
        if (len == 0) return true;
        const size_t pos = used_from(start);
        if (pos < used_extents.size() && used_extents[pos].start == start) {
            if (len > used_extents[pos].len) used_extents[pos].len = len;
            return true;
        }
        if (!used_extents.push(AllocRange{start, len})) return false;
        __builtin_memmove(used_extents.data() + pos + 1u, used_extents.data() + pos, (used_extents.size() - pos - 1u) * sizeof(AllocRange));
        used_extents[pos] = AllocRange{start, len};
        return true;
    }

    void remove_used_range(uint64_t start) {
        const size_t pos = used_from(start);
        if (pos == used_extents.size() || used_extents[pos].start != start) return;
        const ChunkEntry* c = find_chunk(start);
        if (c && can_allocate(*c, kBgMetadata)) metadata_free += used_extents[pos].len;
        __builtin_memmove(used_extents.data() + pos, used_extents.data() + pos + 1u, (used_extents.size() - pos - 1u) * sizeof(AllocRange));
        used_extents.pop();
    }

    // Keeps what is stored where the superblock and its copies are out of use.
    bool reserve_superblocks() {
        for (size_t ci = 0; ci < chunks.size(); ++ci) {
            const ChunkEntry& c = chunks[ci];
            if (!can_allocate(c, kBgData | kBgMetadata | kBgSystem)) continue;
            for (uint16_t i = 0; i < c.num_stripes; ++i) {
                const uint64_t phys = stripes[c.first_stripe + i].offset;
                for (const uint64_t super : kSuperblocks) {
                    const uint64_t from = super > phys ? super : phys;
                    const uint64_t to = super + kSuperblockReserve < phys + c.length ? super + kSuperblockReserve : phys + c.length;
                    if (from < to && !add_used_range(c.logical + (from - phys), to - from)) return false;
                }
            }
        }
        return true;
    }

    // Whether a change can start: one that runs out of space halfway loses the transaction.
    // A commit can copy all of the trees that describe the space, and adds an item there for each node that changed.
    // Without spare nodes, as to remove files, twice that is not needed.
    bool has_room(uint64_t spare = kSpareNodes) const {
        uint64_t space_trees = extent_root.bytes_used + block_group_root.bytes_used + free_space_root.bytes_used;
        if (space_trees > kMostReserved) space_trees = kMostReserved;
        if (spare != 0) space_trees *= 2u;
        space_trees += block_changes.size() * kChangeSpace;
        return !read_only && metadata_free / nodesize >= spare + 32u + space_trees / nodesize;
    }

    // Reserve a free aligned range inside a chunk matching type_mask (kBgData or kBgMetadata).
    bool alloc_logical(uint64_t len, uint64_t align, uint64_t type_mask, uint64_t* out_logical) {
        if (len == 0 || align == 0) return false;
        // Prefer exact chunk profile first, then mixed DATA|METADATA chunks.
        for (int pass = 0; pass < 2; ++pass) {
            for (size_t ci = 0; ci < chunks.size(); ++ci) {
                const ChunkEntry& c = chunks[ci];
                if (!can_allocate(c, type_mask)) continue;
                const bool is_mixed = (c.type & (kBgData | kBgMetadata)) == (kBgData | kBgMetadata);
                if (pass == 0 && is_mixed) continue;

                uint64_t cand = (c.logical + align - 1u) & ~(align - 1u);
                const uint64_t c_end = c.logical + c.length;
                if (cand < c.logical || cand + len > c_end) continue;

                for (size_t i = used_from(c.logical); i < used_extents.size() && cand + len <= c_end; ++i) {
                    const uint64_t es = used_extents[i].start;
                    const uint64_t ee = es + used_extents[i].len;
                    if (ee <= cand) continue;
                    if (es >= cand + len) break;
                    cand = (ee + align - 1u) & ~(align - 1u);
                }
                if (cand + len <= c_end) {
                    if (!add_used_range(cand, len)) return false;
                    if ((c.type & kBgMetadata) != 0) metadata_free -= len;
                    if (unpacked_at >= cand && unpacked_at < cand + len) unpacked_at = 0;
                    *out_logical = cand;
                    return true;
                }
            }
        }
        return false;
    }

    // --- B-Tree Read Scan ---

    template <class Fn>
    bool btree_scan_node(uint64_t node_logical, uint32_t depth, uint8_t* scan_buf,
                         const BtrfsKey& min_key, const BtrfsKey& max_key,
                         bool& stop, Fn&& fn) {
        if (stop) return true;
        if (depth >= kMaxTreeLevel) return false;
        uint8_t* buf = scan_buf + static_cast<size_t>(depth) * nodesize;
        if (!read_node(node_logical, buf)) return false;

        const uint32_t nritems = rd_le32(buf + kNodeCount);
        const uint8_t level = buf[kNodeLevel];
        if (level == 0) {
            if (kHeaderSize + static_cast<uint64_t>(nritems) * kItemSize > nodesize) return false;
            for (uint32_t i = 0; i < nritems; ++i) {
                const uint8_t* ip = buf + kHeaderSize + static_cast<size_t>(i) * kItemSize;
                const BtrfsKey k = read_key(ip);
                if (cmp_key(k, min_key) < 0) continue;
                if (cmp_key(k, max_key) > 0) { stop = true; return true; }
                const uint32_t data_off = rd_le32(ip + 17);
                const uint32_t data_sz = rd_le32(ip + 21);
                if (kHeaderSize + static_cast<uint64_t>(data_off) + data_sz > nodesize) continue;
                if (!fn(k, buf + kHeaderSize + data_off, data_sz)) {
                    stop = true;
                    return true;
                }
            }
            return true;
        }

        if (kHeaderSize + static_cast<uint64_t>(nritems) * kKeyPtrSize > nodesize) return false;
        for (uint32_t i = 0; i < nritems && !stop; ++i) {
            const uint8_t* kp = buf + kHeaderSize + static_cast<size_t>(i) * kKeyPtrSize;
            const BtrfsKey k = read_key(kp);
            if (cmp_key(k, max_key) > 0) break;
            if (i + 1u < nritems) {
                const BtrfsKey next_k = read_key(buf + kHeaderSize + static_cast<size_t>(i + 1u) * kKeyPtrSize);
                if (cmp_key(next_k, min_key) <= 0) continue;
            }
            const uint64_t child_logical = rd_le64(kp + 17);
            if (!btree_scan_node(child_logical, depth + 1u, scan_buf, min_key, max_key, stop, fn)) return false;
        }
        return true;
    }

    template <class Fn>
    bool btree_scan(uint64_t root_logical, const BtrfsKey& min_key, const BtrfsKey& max_key, Fn&& fn) {
        const size_t need = static_cast<size_t>(kMaxTreeLevel) * nodesize;
        usr::Vec<uint8_t> extra_buf;
        uint8_t* scan_buf = nullptr;
        if (scan_depth == 0u) {
            scan_buf = level_buf.data();
        } else if (scan_depth == 1u) {
            if (nested_level_buf.size() != need && !nested_level_buf.resize(need)) return false;
            scan_buf = nested_level_buf.data();
        } else {
            if (!extra_buf.resize(need)) return false;
            scan_buf = extra_buf.data();
        }
        ++scan_depth;
        bool stop = false;
        const bool ok = btree_scan_node(root_logical, 0, scan_buf, min_key, max_key, stop, fn);
        --scan_depth;
        return ok;
    }

    // --- CoW B-Tree Mutation Engine ---

    void init_node_header(uint8_t* buf, uint64_t logical, uint64_t owner, uint32_t nritems, uint8_t level) const {
        __builtin_memset(buf, 0, kHeaderSize);
        __builtin_memcpy(buf + kNodeFsid, fsid, 16);
        wr_le64(buf + kNodeBytenr, logical);
        wr_le64(buf + kNodeFlags, kHeaderFlagWritten | kHeaderBackrefRev1);
        __builtin_memcpy(buf + kNodeChunkUuid, chunk_tree_uuid, 16);
        wr_le64(buf + kNodeGeneration, generation);
        wr_le64(buf + kNodeOwner, owner);
        wr_le32(buf + kNodeCount, nritems);
        buf[kNodeLevel] = level;
    }

    bool write_cow_node(uint8_t* buf, uint64_t new_logical, uint64_t owner, uint32_t nritems, uint8_t level) {
        __builtin_memcpy(buf + kNodeFsid, fsid, 16);
        wr_le64(buf + kNodeBytenr, new_logical);
        wr_le64(buf + kNodeFlags, kHeaderFlagWritten | kHeaderBackrefRev1);
        __builtin_memcpy(buf + kNodeChunkUuid, chunk_tree_uuid, 16);
        wr_le64(buf + kNodeGeneration, generation);
        wr_le64(buf + kNodeOwner, owner);
        wr_le32(buf + kNodeCount, nritems);
        buf[kNodeLevel] = level;
        if (nodes.stats().dirty_slots >= nodes.slot_count() / 4u * 3u && !write_nodes()) return false;
        uint32_t slot = 0;
        uint8_t* const node = cache_slot(new_logical, &slot, nullptr);
        if (!node) return false;
        __builtin_memcpy(node, buf, nodesize);
        nodes.mark_dirty(slot);
        return true;
    }

    // Repack leaf items cleanly with zero fragmentation from a list of keys & payloads.
    struct LeafItemRef {
        BtrfsKey       key;
        const uint8_t* data;
        uint32_t       size;
    };

    bool pack_leaf(uint8_t* out, uint64_t logical, uint64_t owner,
                   const LeafItemRef* items, uint32_t count) const {
        const uint32_t data_area = nodesize - static_cast<uint32_t>(kHeaderSize);
        uint32_t total_data = 0;
        for (uint32_t i = 0; i < count; ++i) total_data += items[i].size;
        if (static_cast<uint64_t>(count) * kItemSize + total_data > data_area) return false;

        __builtin_memset(out, 0, nodesize);
        init_node_header(out, logical, owner, count, 0);
        uint32_t end_off = data_area;
        for (uint32_t i = 0; i < count; ++i) {
            end_off -= items[i].size;
            uint8_t* ip = out + kHeaderSize + static_cast<size_t>(i) * kItemSize;
            write_key(ip, items[i].key);
            wr_le32(ip + 17, end_off);
            wr_le32(ip + 21, items[i].size);
            if (items[i].size > 0) {
                __builtin_memcpy(out + kHeaderSize + end_off, items[i].data, items[i].size);
            }
        }
        return true;
    }

    // The volume stays as the last commit left it. Always false.
    bool abort_changes(const char* why) {
        log_msg("btrfs: changes since the last commit are lost, now read only:");
        log_msg(why);
        const MountOpts keep = mounted ? MountOpts{nullptr, mounted_subvol, true} : MountOpts{};
        (void)probe_and_mount(false, keep);
        aborted = true;
        return false;
    }

    bool account_space(uint64_t logical, int64_t change) {
        ChunkEntry* c = find_chunk(logical);
        if (!c) return false;
        bytes_used += static_cast<uint64_t>(change);
        c->used_change += change;
        return true;
    }

    // The extent tree describes its own blocks, too: what changes in the trees is added there at commit.
    bool account_node(TreeRoot& tree, uint64_t logical, const BtrfsKey& first, uint8_t level, bool added) {
        const int64_t change = added ? int64_t{nodesize} : -int64_t{nodesize};
        tree.bytes_used += static_cast<uint64_t>(change);
        tree.dirty = true;
        return account_space(logical, change) && block_changes.push(BlockChange{logical, tree.objectid, first, level, added});
    }

    bool add_node(TreeRoot& tree, const BtrfsKey& first, uint8_t level, uint64_t* logical) {
        const uint64_t type = tree.objectid == kChunkTreeObjectId ? kBgSystem : kBgMetadata;
        return alloc_logical(nodesize, nodesize, type, logical) && account_node(tree, *logical, first, level, true);
    }

    // Nothing takes the place of a node before the next commit.
    bool free_node(TreeRoot& tree, uint64_t logical, uint8_t level) {
        (void)nodes.invalidate(logical);
        return deferred_frees.push(AllocRange{logical, nodesize}) && account_node(tree, logical, BtrfsKey{}, level, false);
    }

    // Where the new content of a node goes: a node of this transaction can change in place.
    bool renew_node(TreeRoot& tree, const uint8_t* old, uint64_t at, const BtrfsKey& first, uint8_t level, uint64_t* logical) {
        *logical = at;
        return rd_le64(old + kNodeGeneration) == generation || (add_node(tree, first, level, logical) && free_node(tree, at, level));
    }

    // --- Nodes That Several Trees Have ---

    // A snapshot copies only the root node. Nothing refers to a node of this transaction but the tree that made it.
    bool may_be_shared(const TreeRoot& tree, const uint8_t* node) const {
        const uint64_t made = rd_le64(node + kNodeGeneration);
        return tree.is_subvol() && made != generation && (made <= tree.last_snapshot || (rd_le64(node + kNodeFlags) & kHeaderFlagReloc) != 0);
    }

    // The item of an extent; that of a node can be in the format of before the "skinny metadata" feature.
    bool find_extent(const Extent& e, BtrfsKey* key, usr::Vec<uint8_t>& item) {
        *key = BtrfsKey{e.start, kKeyMetadataItem, e.level};
        if (e.is_node && skinny_metadata && read_item(extent_root, *key, item)) return item.size() >= kExtentItemHeaderSize;
        *key = BtrfsKey{e.start, kKeyExtentItem, e.len};
        return read_item(extent_root, *key, item) && item.size() >= kExtentItemHeaderSize;
    }

    // Adds or removes a reference to an extent. Without any the extent is free.
    bool change_ref(const Extent& e, const ExtentRef& ref, bool more) {
        BtrfsKey key{};
        usr::Vec<uint8_t> item, single;
        if (!find_extent(e, &key, item)) return abort_changes("extent without an item");
        const uint32_t change = more ? 1u : ~0u;
        const uint64_t order = ref.order(), refs = rd_le64(item.data()) + (more ? 1ULL : ~0ULL);
        const size_t size = 1u + ref.size();
        size_t at = kExtentItemHeaderSize + (e.is_node && key.type == kKeyExtentItem ? kKeySize + 1u : 0u), place = 0;
        bool found = false;
        while (at < item.size() && !found) {
            const uint8_t type = item[at];
            const size_t len = 1u + ExtentRef{type, 0}.size();
            if ((type != kKeyTreeBlockRef && type != kKeySharedBlockRef && type != kKeyExtentDataRef && type != kKeySharedDataRef) ||
                at + len > item.size()) return abort_changes("unknown reference to an extent");
            const ExtentRef other = ExtentRef::decode(type, item.data() + at + 1u);
            if (place == 0 && (type > ref.type || (type == ref.type && other.order() < order))) place = at;
            if (other == ref) found = true;
            else at += len;
        }
        if (place == 0) place = item.size();
        if (found) {
            uint32_t count = change;
            if (ref.has_count()) {
                uint8_t* const p = item.data() + at + 1u + ref.count_at();
                count += rd_le32(p);
                wr_le32(p, count);
            } else if (more) {
                return abort_changes("second reference of a tree to a node");
            } else {
                count = 0;
            }
            if (count == 0) {
                __builtin_memmove(item.data() + at, item.data() + at + size, item.size() - at - size);
                (void)item.resize(item.size() - size);
            }
        } else {
            BtrfsKey k{e.start, ref.type, order};
            bool there = read_item(extent_root, k, single);
            while (there && ref.type == kKeyExtentDataRef && single.size() == 28u && !(ExtentRef::decode(ref.type, single.data()) == ref)) {
                ++k.offset;
                there = read_item(extent_root, k, single);
            }
            const size_t count_at = ref.type == kKeyExtentDataRef ? 24u : 0u; // the key has the node
            if (!there && !more) return abort_changes("extent without a reference");
            if (there && (single.size() != (ref.has_count() ? count_at + 4u : 0u) || (more && !ref.has_count()))) return abort_changes("invalid reference to an extent");
            if (!there && item.size() + size < (nodesize - kHeaderSize) / 16u - kItemSize) {
                const size_t behind = item.size() - place;
                if (!item.resize(item.size() + size)) return abort_changes("no memory");
                __builtin_memmove(item.data() + place + size, item.data() + place, behind);
                item[place] = ref.type;
                ref.encode(item.data() + place + 1u);
                if (ref.has_count()) wr_le32(item.data() + place + 1u + ref.count_at(), 1u);
            } else {
                uint8_t body[28]{};
                uint32_t count = there ? 0u : 1u;
                if (ref.type == kKeyExtentDataRef) ref.encode(body);
                if (there && ref.has_count()) count = rd_le32(single.data() + count_at) + change;
                if (ref.has_count()) wr_le32(body + count_at, count);
                if (!(count ? change_item(extent_root, k, body, ref.has_count() ? static_cast<uint32_t>(count_at + 4u) : 0u) : remove_item(extent_root, k))) return false;
            }
        }
        wr_le64(item.data(), refs);
        if (refs != 0) return change_item(extent_root, key, item.data(), static_cast<uint32_t>(item.size()));
        if (e.is_node) (void)nodes.invalidate(e.start);
        if (!deferred_frees.push(AllocRange{e.start, e.len}) || !account_space(e.start, -static_cast<int64_t>(e.len))) return abort_changes("cannot free an extent");
        if (!change_free_space(e.start, e.len, true)) return abort_changes("wrong free space tree");
        return remove_item(extent_root, key) && (e.is_node || remove_csums(e.start, e.len));
    }

    // References from what a node has, but its first entries: to its children, or to the data of files
    bool change_refs_in(const uint8_t* node, bool by_node, uint64_t id, bool more, uint32_t skip = 0) {
        const uint32_t n = rd_le32(node + kNodeCount);
        const uint8_t level = node[kNodeLevel];
        if (kHeaderSize + uint64_t{n} * (level ? kKeyPtrSize : kItemSize) > nodesize) return abort_changes("invalid node");
        for (uint32_t i = skip; i < n; ++i) {
            if (level != 0) {
                const uint64_t child = rd_le64(node + kHeaderSize + size_t{i} * kKeyPtrSize + 17u);
                if (!change_ref(Extent{child, nodesize, true, static_cast<uint8_t>(level - 1u)}, ExtentRef{by_node ? kKeySharedBlockRef : kKeyTreeBlockRef, id}, more)) return false;
                continue;
            }
            const uint8_t* const ip = node + kHeaderSize + size_t{i} * kItemSize;
            const BtrfsKey k = read_key(ip);
            const uint64_t off = rd_le32(ip + 17), size = rd_le32(ip + 21);
            if (k.type != kKeyExtentData || size < kExtentRegSize || kHeaderSize + off + size > nodesize) continue;
            const uint8_t* const data = node + kHeaderSize + off;
            const Extent e{rd_le64(data + kExtentDiskBytenr), rd_le64(data + kExtentDiskBytes), false, 0};
            if (data[kExtentType] == kExtentInline || e.start == 0) continue;
            const ExtentRef ref = by_node ? ExtentRef{kKeySharedDataRef, id} : ExtentRef{kKeyExtentDataRef, id, k.objectid, k.offset - rd_le64(data + kExtentOffset)};
            if (!change_ref(e, ref, more)) return false;
        }
        return true;
    }

    // From now on the node itself refers to what it has, and not the tree that made it.
    bool set_full_backref(uint64_t at, uint8_t level) {
        BtrfsKey key{};
        usr::Vec<uint8_t> item;
        if (!find_extent(Extent{at, nodesize, true, level}, &key, item)) return abort_changes("node without an item");
        wr_le64(item.data() + kExtentItemFlags, rd_le64(item.data() + kExtentItemFlags) | kExtentFlagFullBackref);
        return change_item(extent_root, key, item.data(), static_cast<uint32_t>(item.size()));
    }

    bool read_sharing(const uint8_t* node, uint64_t* refs, bool* full) {
        BtrfsKey key{};
        usr::Vec<uint8_t> item;
        if (!find_extent(Extent{rd_le64(node + kNodeBytenr), nodesize, true, node[kNodeLevel]}, &key, item)) return abort_changes("node without an item");
        *refs = rd_le64(item.data());
        *full = (rd_le64(item.data() + kExtentItemFlags) & kExtentFlagFullBackref) != 0;
        return *refs != 0 || abort_changes("node without a reference");
    }

    bool drop_node_ref(TreeRoot& tree, uint64_t at, uint8_t level) {
        tree.bytes_used -= nodesize;
        tree.dirty = true;
        return change_ref(Extent{at, nodesize, true, level}, ExtentRef{kKeyTreeBlockRef, tree.objectid}, false);
    }

    // A copy for this transaction, without the first entries. Other trees go on with the old node.
    bool copy_node(TreeRoot& tree, uint64_t at, uint8_t level, uint64_t* where, uint32_t skip = 0) {
        usr::Vec<uint8_t> node;
        if (!node.resize(nodesize)) return abort_changes("no memory");
        if (!read_node(at, node.data()) || node[kNodeLevel] != level || rd_le32(node.data() + kNodeCount) < skip) return abort_changes("unreadable tree");
        const size_t entry = level ? kKeyPtrSize : kItemSize;
        const uint32_t n = rd_le32(node.data() + kNodeCount) - skip; // none in a tree that is empty
        const BtrfsKey first = n ? read_key(node.data() + kHeaderSize + skip * entry) : BtrfsKey{};
        if (!add_node(tree, first, level, where)) return abort_changes("no space for a node");
        if (at == tree.bytenr || !may_be_shared(tree, node.data())) {
            if (!free_node(tree, at, level)) return abort_changes("no memory");
        } else {
            uint64_t refs = 0;
            bool full = false;
            if (!read_sharing(node.data(), &refs, &full)) return false;
            if (refs > 1u && !full && rd_le64(node.data() + kNodeOwner) == tree.objectid) {
                if (!change_refs_in(node.data(), true, at, true) || !set_full_backref(at, level)) return false;
            } else if (refs > 1u || full) {
                if (!change_refs_in(node.data(), false, tree.objectid, true, skip) ||
                    (refs == 1u && !change_refs_in(node.data(), true, at, false, skip))) return false;
            }
            if (!drop_node_ref(tree, at, level)) return false;
        }
        if (skip) __builtin_memmove(node.data() + kHeaderSize, node.data() + kHeaderSize + skip * entry, n * entry);
        return write_cow_node(node.data(), *where, tree.objectid, n, level) || abort_changes("cannot write a node");
    }

    static uint32_t child_slot(const uint8_t* node, const BtrfsKey& key) { // the last child that does not start after the key, or the first one
        uint32_t lo = 0, hi = rd_le32(node + kNodeCount);
        while (hi - lo > 1u) {
            const uint32_t mid = (lo + hi) / 2u;
            if (cmp_key(read_key(node + kHeaderSize + size_t{mid} * kKeyPtrSize), key) <= 0) lo = mid;
            else hi = mid;
        }
        return lo;
    }

    // The nodes on the way to a key, down to a depth, are of this transaction then.
    bool own_path(TreeRoot& tree, const BtrfsKey& key, uint32_t depth) {
        usr::Vec<uint8_t> node, parent;
        if (depth > tree.level || !node.resize(nodesize) || !parent.resize(nodesize)) return abort_changes("no memory");
        uint64_t at = tree.bytenr;
        for (uint32_t d = 0, slot = 0;; ++d) {
            const auto level = static_cast<uint8_t>(tree.level - d);
            if (!read_node(at, node.data()) || node[kNodeLevel] != level) return abort_changes("unreadable tree");
            if (rd_le64(node.data() + kNodeGeneration) != generation) {
                if (!copy_node(tree, at, level, &at) || !read_node(at, node.data())) return aborted ? false : abort_changes("unreadable tree");
                if (d == 0) {
                    tree.bytenr = at;
                } else {
                    uint8_t* const entry = parent.data() + kHeaderSize + size_t{slot} * kKeyPtrSize;
                    wr_le64(entry + 17, at);
                    wr_le64(entry + 25, generation);
                    if (!write_cow_node(parent.data(), rd_le64(parent.data() + kNodeBytenr), tree.objectid, rd_le32(parent.data() + kNodeCount), static_cast<uint8_t>(level + 1u)))
                        return abort_changes("cannot write a node");
                }
            }
            if (d == depth) return true;
            slot = child_slot(node.data(), key);
            at = rd_le64(node.data() + kHeaderSize + size_t{slot} * kKeyPtrSize + 17u);
            __builtin_memcpy(parent.data(), node.data(), nodesize);
        }
    }

    // An only child takes the place of the root, which has the generation of the tree.
    bool lower_root(TreeRoot& tree) {
        while (tree.level > 0) {
            if (!read_node(tree.bytenr, node_buf.data())) return abort_changes("unreadable tree");
            if (rd_le32(node_buf.data() + kNodeCount) != 1u) break;
            const uint64_t old = tree.bytenr, made = rd_le64(node_buf.data() + kHeaderSize + 25u);
            uint64_t child = rd_le64(node_buf.data() + kHeaderSize + 17u);
            const auto level = static_cast<uint8_t>(tree.level - 1u);
            if ((made != generation && !copy_node(tree, child, level, &child)) || !free_node(tree, old, tree.level)) return aborted ? false : abort_changes("no memory");
            tree.bytenr = child;
            tree.level = level;
        }
        return true;
    }

    // Ends of the leaves that take the items: one if they fit, two of similar size, or as many as it needs.
    bool divide_items(const usr::Vec<LeafItemRef>& items, usr::Vec<uint32_t>& ends) const {
        const size_t room = nodesize - kHeaderSize;
        const auto count = static_cast<uint32_t>(items.size());
        size_t total = 0, used = 0;
        for (const LeafItemRef& i : items) total += kItemSize + i.size;
        if (total <= room) return ends.push(count);
        uint32_t n = 0;
        for (; n < count && used + kItemSize + items[n].size <= total / 2u; ++n) used += kItemSize + items[n].size;
        if (n > 0 && total - used <= room) return ends.push(n) && ends.push(count);
        if (n + 1u < count && used + kItemSize + items[n].size <= room) return ends.push(n + 1u) && ends.push(count);
        used = 0;
        for (n = 0; n < count; ++n) {
            const size_t size = kItemSize + items[n].size;
            if (used + size > room) {
                if (!ends.push(n)) return false;
                used = 0;
            }
            used += size;
        }
        return ends.push(count);
    }

    struct Child {
        BtrfsKey key;
        uint64_t ptr;
        uint64_t gen;
    };

    bool write_parent(TreeRoot& tree, uint64_t logical, uint8_t level, const Child* children, size_t count) {
        __builtin_memset(node_buf.data(), 0, nodesize);
        for (size_t i = 0; i < count; ++i) {
            uint8_t* kp = node_buf.data() + kHeaderSize + i * kKeyPtrSize;
            write_key(kp, children[i].key);
            wr_le64(kp + 17, children[i].ptr);
            wr_le64(kp + 25, children[i].gen);
        }
        return write_cow_node(node_buf.data(), logical, tree.objectid, static_cast<uint32_t>(count), level);
    }

    bool read_item(const TreeRoot& tree, const BtrfsKey& key, usr::Vec<uint8_t>& out) {
        bool found = false;
        out.clear();
        return btree_scan(tree.bytenr, key, key, [&](const BtrfsKey&, const uint8_t* data, size_t size) {
            found = out.append(data, size);
            return false;
        }) && found;
    }

    bool remove_item(TreeRoot& tree, const BtrfsKey& key) { return change_item(tree, key, nullptr, 0); }

    // Adds or replaces an item, or removes it without a payload. Only for an item to remove that is not there
    // it returns false with the transaction intact.
    bool change_item(TreeRoot& tree, const BtrfsKey& key, const uint8_t* payload, uint32_t size) {
        if (read_only) return false;
        if (kHeaderSize + kItemSize + size > nodesize) return abort_changes("item too large");

        uint64_t at[kMaxTreeLevel]{};
        uint32_t slot[kMaxTreeLevel]{};
        uint8_t* node = path_buf.data();
        at[0] = tree.bytenr;
        const uint32_t depth = tree.level;
        for (uint32_t d = 0;; ++d) {
            if (!read_node(at[d], node) || node[kNodeLevel] != depth - d) return abort_changes("unreadable tree");
            if (d > 0 && may_be_shared(tree, node)) return own_path(tree, key, d) && change_item(tree, key, payload, size);
            const uint32_t n = rd_le32(node + kNodeCount);
            if (d == depth) {
                if (n > (nodesize - kHeaderSize) / kItemSize) return abort_changes("invalid leaf");
                break;
            }
            if (n == 0 || n > (nodesize - kHeaderSize) / kKeyPtrSize) return abort_changes("invalid node");
            slot[d] = child_slot(node, key);
            at[d + 1u] = rd_le64(node + kHeaderSize + static_cast<size_t>(slot[d]) * kKeyPtrSize + 17u);
            node += nodesize;
        }

        usr::Vec<LeafItemRef> items;
        bool found = false, placed = !payload;
        for (uint32_t i = 0, n = rd_le32(node + kNodeCount); i < n; ++i) {
            const uint8_t* ip = node + kHeaderSize + static_cast<size_t>(i) * kItemSize;
            const BtrfsKey k = read_key(ip);
            const uint32_t off = rd_le32(ip + 17), len = rd_le32(ip + 21);
            if (kHeaderSize + uint64_t{off} + len > nodesize) return abort_changes("invalid leaf");
            const int order = cmp_key(k, key);
            if (order >= 0 && !placed) (void)items.push(LeafItemRef{key, payload, size}), placed = true;
            if (order == 0) found = true;
            else (void)items.push(LeafItemRef{k, node + kHeaderSize + off, len});
        }
        if (!placed) (void)items.push(LeafItemRef{key, payload, size});
        if (!payload && !found) return false;
        dirty = true;

        usr::Vec<Child> made, all; // what takes the place of the child in its parent
        usr::Vec<uint32_t> ends;
        uint8_t level = 0;
        if (items.empty() && depth > 0) {
            if (!free_node(tree, at[depth], 0)) return abort_changes("no memory");
        } else {
            if (!divide_items(items, ends)) return abort_changes("no memory");
            for (size_t i = 0; i < ends.size(); ++i) {
                const uint32_t from = i ? ends[i - 1u] : 0u;
                const BtrfsKey first = items.empty() ? BtrfsKey{} : items[from].key;
                uint64_t where = 0;
                if (!(i ? add_node(tree, first, 0, &where) : renew_node(tree, node, at[depth], first, 0, &where)) ||
                    !pack_leaf(node_buf.data(), where, tree.objectid, items.data() + from, ends[i] - from) ||
                    !write_cow_node(node_buf.data(), where, tree.objectid, ends[i] - from, 0) ||
                    !made.push(Child{first, where, generation})) return abort_changes("cannot write a leaf");
            }
        }

        for (uint32_t d = depth; d-- > 0;) {
            ++level;
            node -= nodesize;
            const uint32_t n = rd_le32(node + kNodeCount);
            const uint8_t* entry = node + kHeaderSize + static_cast<size_t>(slot[d]) * kKeyPtrSize;
            if (made.size() == 1u && made[0].ptr == rd_le64(entry + 17) && cmp_key(made[0].key, read_key(entry)) == 0) return true;
            all.clear();
            for (uint32_t i = 0; i < n; ++i) {
                const uint8_t* kp = node + kHeaderSize + static_cast<size_t>(i) * kKeyPtrSize;
                if (i == slot[d]) (void)all.append(made.data(), made.size());
                else (void)all.push(Child{read_key(kp), rd_le64(kp + 17), rd_le64(kp + 25)});
            }
            made.clear();
            if (all.failed()) return abort_changes("no memory");
            if (all.empty()) {
                if (!free_node(tree, at[d], level)) return abort_changes("no memory");
                if (d > 0) continue;
                uint64_t where = 0; // of an empty leaf
                level = 0;
                __builtin_memset(node_buf.data(), 0, nodesize);
                if (!add_node(tree, BtrfsKey{}, 0, &where) || !write_cow_node(node_buf.data(), where, tree.objectid, 0, 0) ||
                    !made.push(Child{BtrfsKey{}, where, generation})) return abort_changes("cannot write a node");
                break;
            }
            const size_t most = (nodesize - kHeaderSize) / kKeyPtrSize, parts = (all.size() + most - 1u) / most;
            for (size_t i = 0; i < parts; ++i) {
                const size_t from = all.size() * i / parts, to = all.size() * (i + 1u) / parts;
                uint64_t where = 0;
                if (!(i ? add_node(tree, all[from].key, level, &where) : renew_node(tree, node, at[d], all[from].key, level, &where)) ||
                    !write_parent(tree, where, level, all.data() + from, to - from) ||
                    !made.push(Child{all[from].key, where, generation})) return abort_changes("cannot write a node");
            }
        }

        if (made.size() > 1u) {
            uint64_t where = 0;
            if (++level >= kMaxTreeLevel || !add_node(tree, made[0].key, level, &where) ||
                !write_parent(tree, where, level, made.data(), made.size())) return abort_changes("cannot write a root");
            made[0].ptr = where;
        }
        tree.bytenr = made[0].ptr;
        tree.level = level;
        return made.size() > 1u || lower_root(tree);
    }

    // Before a change: what the transaction frees is only available after a commit.
    bool make_room(uint64_t spare = kSpareNodes) {
        if (has_room(spare)) return true;
        if (replaying) return add_block_group(kBgMetadata) && has_room(spare);
        if (read_only || (dirty && !commit_transaction())) return false;
        return has_room(spare) || (add_block_group(kBgMetadata) && has_room(spare));
    }

    // Without spare nodes files can be removed, but not if that copies nodes of a snapshot.
    bool make_room_to_remove(const TreeRoot& tree) { return make_room(tree.last_snapshot != 0 ? kSpareNodes : 0u); }

    bool alloc_data(uint64_t len, uint64_t* logical) {
        if (alloc_logical(len, sectorsize, kBgData, logical)) return true;
        if (!deferred_frees.empty() && !commit_transaction()) return false;
        return alloc_logical(len, sectorsize, kBgData, logical) ||
               (add_block_group(kBgData) && alloc_logical(len, sectorsize, kBgData, logical));
    }

    // --- New Trees ---

    // The item of a new tree. The inode in it describes nothing.
    void init_root_item(uint8_t raw[kRootItemSize], uint64_t dirid) const {
        const uint64_t now = now_sec();
        wr_le64(raw + kInodeGeneration, 1u);
        wr_le64(raw + kInodeSize, 3u);
        wr_le64(raw + kInodeBytes, nodesize);
        wr_le32(raw + kInodeLinks, 1u);
        wr_le32(raw + kInodeMode, 0040755u);
        wr_le64(raw + kInodeFlags, kInodeRootItemInit);
        wr_le64(raw + kRootDirid, dirid);
        wr_le64(raw + kRootMadeTransid, generation);
        wr_le64(raw + kRootMadeTime, now);
    }

    // A leaf without items as the root of a tree
    bool start_tree(TreeRoot& tree) {
        const BtrfsKey key{};
        usr::Vec<uint8_t> leaf;
        if (!leaf.resize(nodesize)) return false;
        __builtin_memset(leaf.data(), 0, nodesize);
        tree.level = 0;
        tree.bytes_used = 0;
        return add_node(tree, key, 0, &tree.bytenr) && write_cow_node(leaf.data(), tree.bytenr, tree.objectid, 0, 0);
    }

    // --- Free Space Tree ---

    // The last item that does not come after a key.
    bool find_last(const TreeRoot& tree, const BtrfsKey& key, BtrfsKey* out) {
        uint8_t* const node = node_buf.data();
        uint64_t at = tree.bytenr;
        for (uint32_t level = tree.level;; --level) {
            if (!read_node(at, node) || node[kNodeLevel] != level) return false;
            const size_t entry = level ? kKeyPtrSize : kItemSize;
            uint32_t lo = 0, hi = rd_le32(node + kNodeCount);
            if (hi > (nodesize - kHeaderSize) / entry) return false;
            while (lo < hi) {
                const uint32_t mid = (lo + hi) / 2u;
                if (cmp_key(read_key(node + kHeaderSize + mid * entry), key) <= 0) lo = mid + 1u;
                else hi = mid;
            }
            if (lo == 0) return false;
            const uint8_t* const found = node + kHeaderSize + (lo - 1u) * entry;
            if (level == 0) {
                *out = read_key(found);
                return true;
            }
            at = rd_le64(found + 17);
        }
    }

    static constexpr uint8_t kNoData = 0; // for items that are only a key

    bool put_free_extent(uint64_t from, uint64_t to) {
        return from == to || change_item(free_space_root, BtrfsKey{from, kKeyFreeSpaceExtent, to - from}, &kNoData, 0);
    }

    uint64_t bitmap_range() const { return uint64_t{kFreeBitmapSize} * 8u * sectorsize; }

    BtrfsKey bitmap_key(const ChunkEntry& c, uint64_t at) const {
        const uint64_t from = c.logical + (at - c.logical) / bitmap_range() * bitmap_range(), end = c.logical + c.length;
        return BtrfsKey{from, kKeyFreeSpaceBitmap, end - from < bitmap_range() ? end - from : bitmap_range()};
    }

    // Whether the sector is free; without an answer the tree is damaged.
    bool read_free_bit(const ChunkEntry& c, uint64_t at, bool* is_free) {
        usr::Vec<uint8_t> map;
        const BtrfsKey key = bitmap_key(c, at);
        const uint64_t bit = (at - key.objectid) / sectorsize;
        if (!read_item(free_space_root, key, map) || map.size() <= bit / 8u) return false;
        *is_free = (map[static_cast<size_t>(bit / 8u)] >> (bit % 8u) & 1u) != 0;
        return true;
    }

    bool change_free_bits(const ChunkEntry& c, uint64_t start, uint64_t end, bool freed) {
        usr::Vec<uint8_t> map;
        while (start < end) {
            const BtrfsKey key = bitmap_key(c, start);
            const uint64_t to = end < key.objectid + key.offset ? end : key.objectid + key.offset;
            if (!read_item(free_space_root, key, map) || map.size() != (key.offset / sectorsize + 7u) / 8u) return false;
            for (; start < to; start += sectorsize) {
                const auto bit = static_cast<size_t>((start - key.objectid) / sectorsize);
                if (((map[bit / 8u] >> (bit % 8u) & 1u) != 0) == freed) return false;
                map[bit / 8u] ^= static_cast<uint8_t>(1u << (bit % 8u));
            }
            if (!change_item(free_space_root, key, map.data(), static_cast<uint32_t>(map.size()))) return false;
        }
        return true;
    }

    // Bitmaps take less space than many extents. Linux changes the format at the same number.
    bool use_free_bitmaps(ChunkEntry& c) {
        const uint64_t end = c.logical + c.length;
        const uint64_t maps = (c.length + bitmap_range() - 1u) / bitmap_range();
        if (c.free_bitmaps || c.free_extents <= maps * (kItemSize + kFreeBitmapSize) / kItemSize) return true;
        usr::Vec<BtrfsKey> free;
        usr::Vec<uint8_t> map;
        if (!btree_scan(free_space_root.bytenr, BtrfsKey{c.logical, kKeyFreeSpaceExtent, 0}, BtrfsKey{end - 1u, 255u, ~0ULL},
                        [&](const BtrfsKey& k, const uint8_t*, size_t) {
                            if (k.type == kKeyFreeSpaceExtent) (void)free.push(k);
                            return true;
                        }) || free.failed()) return false;
        for (const BtrfsKey& k : free) {
            if (!remove_item(free_space_root, k)) return false;
        }
        for (uint64_t at = c.logical; at < end; at += bitmap_range()) {
            const BtrfsKey key = bitmap_key(c, at);
            map.clear();
            if (!map.resize(static_cast<size_t>((key.offset / sectorsize + 7u) / 8u)) ||
                !change_item(free_space_root, key, map.data(), static_cast<uint32_t>(map.size()))) return false;
        }
        for (const BtrfsKey& k : free) {
            if (!change_free_bits(c, k.objectid, k.objectid + k.offset, true)) return false;
        }
        c.free_bitmaps = c.free_changed = true;
        return true;
    }

    // Follows what happens to the extent tree. False if the free space tree does not match it.
    bool change_free_space(uint64_t start, uint64_t len, bool freed) {
        if (free_space_root.bytenr == 0) return true;
        ChunkEntry* const c = find_chunk(start);
        if (!c || !c->free_known) return false;
        const uint64_t end = start + len, c_end = c->logical + c->length;
        bool before = false, after = false; // free space next to it
        if (end > c_end) return false;
        if (c->free_bitmaps) {
            if ((start > c->logical && !read_free_bit(*c, start - sectorsize, &before)) || (end < c_end && !read_free_bit(*c, end, &after)) ||
                !change_free_bits(*c, start, end, freed)) return false;
        } else {
            BtrfsKey left{}, right{};
            if (!find_last(free_space_root, BtrfsKey{start, kKeyFreeSpaceExtent, ~0ULL}, &left)) return false;
            const bool is_left = left.type == kKeyFreeSpaceExtent && left.objectid >= c->logical;
            const uint64_t left_end = left.objectid + left.offset;
            if (freed) {
                if (is_left && left_end > start) return false;
                before = is_left && left_end == start;
                after = end < c_end && find_last(free_space_root, BtrfsKey{end, kKeyFreeSpaceExtent, ~0ULL}, &right) &&
                        right.type == kKeyFreeSpaceExtent && right.objectid == end;
                if ((before && !remove_item(free_space_root, left)) || (after && !remove_item(free_space_root, right)) ||
                    !put_free_extent(before ? left.objectid : start, after ? right.objectid + right.offset : end)) return false;
            } else {
                if (!is_left || left_end < end) return false;
                before = left.objectid < start;
                after = left_end > end;
                if (!remove_item(free_space_root, left) || !put_free_extent(left.objectid, start) || !put_free_extent(end, left_end)) return false;
            }
        }
        const uint32_t beside = uint32_t{before} + uint32_t{after};
        c->free_extents += freed ? 1u - beside : beside - 1u;
        c->free_changed = true;
        return use_free_bitmaps(*c);
    }

    bool write_free_space_info(ChunkEntry& c) {
        uint8_t info[8];
        wr_le32(info, c.free_extents);
        wr_le32(info + 4, c.free_bitmaps ? kFreeSpaceBitmaps : 0u);
        c.free_changed = false;
        return change_item(free_space_root, BtrfsKey{c.logical, kKeyFreeSpaceInfo, c.length}, info, sizeof(info));
    }

    // --- New Block Groups ---

    // Places of the device for the stripes of a block group, which is smaller if there is no more space.
    bool find_device_space(uint64_t devid, uint64_t size, uint16_t count, uint64_t* length, usr::Vec<uint64_t>& places) {
        usr::Vec<AllocRange> holes;
        uint64_t from = kChunkUnit;
        auto add_hole = [&](uint64_t to) {
            if (to >= from + kChunkUnit) (void)holes.push(AllocRange{from, (to - from) & ~(kChunkUnit - 1u)});
        };
        bool valid = true;
        if (!btree_scan(dev_root.bytenr, BtrfsKey{devid, kKeyDevExtent, 0}, BtrfsKey{devid, kKeyDevExtent, ~0ULL},
                        [&](const BtrfsKey& k, const uint8_t* data, size_t len) {
                            valid = valid && len >= kDevExtentSize;
                            if (!valid) return false;
                            add_hole(k.offset);
                            const uint64_t end = (k.offset + rd_le64(data + kDevExtentLength) + kChunkUnit - 1u) & ~(kChunkUnit - 1u);
                            if (end > from) from = end;
                            return true;
                        }) || !valid) return false;
        add_hole(size);
        if (holes.failed()) return false;
        for (; *length >= kChunkUnit; *length = *length / 2u & ~(kChunkUnit - 1u)) {
            places.clear();
            for (const AllocRange& h : holes) {
                for (uint64_t at = h.start; places.size() < count && at + *length <= h.start + h.len; at += *length) (void)places.push(at);
            }
            if (places.size() == count) return true;
        }
        return false;
    }

    // Another block group with the profile of those that exist. It is part of the transaction.
    bool add_block_group(uint64_t type) {
        if (read_only || dev_root.bytenr == 0 || (full_types & type) != 0 || !has_room(0)) return false;
        const ChunkEntry* like = nullptr;
        uint64_t logical = 0;
        for (const ChunkEntry& c : chunks) {
            if (can_allocate(c, type)) like = &c;
            if (c.logical + c.length > logical) logical = c.logical + c.length;
        }
        const uint8_t* const super_dev = sb_raw + kSuperDevItem;
        const uint64_t devid = rd_le64(super_dev), size = rd_le64(super_dev + kDevItemTotalBytes);
        // As Linux: 1 GiB, 256 MiB of metadata for up to 50 GiB, but not more than a tenth of the device
        uint64_t length = type == kBgMetadata && size <= (50ULL << 30) ? 256ULL << 20 : 1ULL << 30;
        if (length > size / 10u) length = size / 10u & ~(kChunkUnit - 1u);
        if (length < kChunkUnit) length = kChunkUnit;
        usr::Vec<uint64_t> places;
        if (!like || !find_device_space(devid, size, like->num_stripes, &length, places)) {
            full_types |= type;
            return false;
        }
        return put_block_group(logical, length, like->type, places);
    }

    bool encode_chunk(usr::Vec<uint8_t>& chunk, uint64_t length, uint64_t flags, const usr::Vec<uint64_t>& places) const {
        const uint8_t* const super_dev = sb_raw + kSuperDevItem;
        chunk.clear();
        if (!chunk.resize(kChunkHeaderSize + places.size() * kStripeSize)) return false;
        __builtin_memset(chunk.data(), 0, chunk.size());
        wr_le64(chunk.data() + kChunkLength, length);
        wr_le64(chunk.data() + kChunkOwner, kExtentTreeObjectId);
        wr_le64(chunk.data() + kChunkStripeLen, kStripeLen);
        wr_le64(chunk.data() + kChunkType, flags);
        wr_le32(chunk.data() + kChunkIoAlign, kStripeLen);
        wr_le32(chunk.data() + kChunkIoWidth, kStripeLen);
        wr_le32(chunk.data() + kChunkSectorSize, sectorsize);
        wr_le16(chunk.data() + kChunkStripes, static_cast<uint16_t>(places.size()));
        wr_le16(chunk.data() + kChunkSubStripes, 1u);
        for (size_t i = 0; i < places.size(); ++i) {
            uint8_t* const stripe = chunk.data() + kChunkHeaderSize + i * kStripeSize;
            wr_le64(stripe + kStripeDevid, rd_le64(super_dev));
            wr_le64(stripe + kStripeOffset, places[i]);
            __builtin_memcpy(stripe + kStripeDevUuid, super_dev + kDevItemUuid, 16);
        }
        return true;
    }

    // An empty block group with everything that describes it
    bool put_block_group(uint64_t logical, uint64_t length, uint64_t flags, const usr::Vec<uint64_t>& places) {
        const uint64_t devid = rd_le64(sb_raw + kSuperDevItem);
        usr::Vec<uint8_t> chunk, dev;
        if (!encode_chunk(chunk, length, flags, places)) return false;
        uint8_t extent[kDevExtentSize]{};
        wr_le64(extent + kDevExtentChunkTree, kChunkTreeObjectId);
        wr_le64(extent + kDevExtentChunkObject, kChunkObjectId);
        wr_le64(extent + kDevExtentChunk, logical);
        wr_le64(extent + kDevExtentLength, length);
        __builtin_memcpy(extent + kDevExtentChunkUuid, chunk_tree_uuid, 16);
        for (const uint64_t place : places) {
            if (!change_item(dev_root, BtrfsKey{devid, kKeyDevExtent, place}, extent, sizeof(extent))) return false;
        }

        const BtrfsKey dev_key{kDevItemsObjectId, kKeyDevItem, devid};
        if (!read_item(chunk_tree, dev_key, dev) || dev.size() != kDevItemSize) return abort_changes("no item of the device");
        wr_le64(dev.data() + kDevItemBytesUsed, rd_le64(dev.data() + kDevItemBytesUsed) + length * places.size());
        __builtin_memcpy(sb_raw + kSuperDevItem, dev.data(), kDevItemSize);

        if (!change_item(chunk_tree, dev_key, dev.data(), kDevItemSize) ||
            !change_item(chunk_tree, BtrfsKey{kChunkObjectId, kKeyChunkItem, logical}, chunk.data(), static_cast<uint32_t>(chunk.size())) ||
            !put_block_group_item(logical, length, flags, 0)) return false;
        const bool is_known = find_chunk(logical) != nullptr;
        if (!add_chunk(logical, chunk.data(), chunk.size()) || !reserve_superblocks()) return abort_changes("no memory");
        ChunkEntry& c = *find_chunk(logical);
        if ((flags & kBgMetadata) != 0 && !is_known) metadata_free += free_length(c);
        if (free_space_root.bytenr != 0) {
            c.free_known = true;
            c.free_extents = 1;
            if (!write_free_space_info(c) || !put_free_extent(logical, logical + length)) return false;
        }
        return true;
    }

    bool put_block_group_item(uint64_t logical, uint64_t length, uint64_t flags, uint64_t used) {
        uint8_t group[kBlockGroupItemSize]{};
        wr_le64(group + kBlockGroupUsed, used);
        wr_le64(group + kBlockGroupChunkObject, kChunkObjectId);
        wr_le64(group + kBlockGroupFlags, flags);
        return change_item(block_group_tree(), BtrfsKey{logical, kKeyBlockGroupItem, length}, group, sizeof(group));
    }

    uint64_t free_length(const ChunkEntry& c) const {
        uint64_t len = c.length;
        for (size_t i = used_from(c.logical); i < used_extents.size() && used_extents[i].start < c.logical + c.length; ++i) len -= used_extents[i].len;
        return len;
    }

    // --- Extent Data & CSUM Helpers ---

    bool add_data_extent(uint64_t logical, uint64_t len, const ExtentRef& ref) {
        uint8_t item[kExtentItemHeaderSize + 29u]{};
        wr_le64(item + kExtentItemRefs, 1ULL);
        wr_le64(item + kExtentItemGeneration, generation);
        wr_le64(item + kExtentItemFlags, kExtentFlagData);
        item[0x18] = ref.type;
        ref.encode(item + 0x19);
        wr_le32(item + 0x31, 1u);
        if (!account_space(logical, static_cast<int64_t>(len)) ||
            !change_item(extent_root, BtrfsKey{logical, kKeyExtentItem, len}, item, sizeof(item))) return false;
        return change_free_space(logical, len, false) || abort_changes("wrong free space tree");
    }

    bool record_data_extent_alloc(const TreeRoot& tree, uint64_t logical, uint64_t len, uint64_t ino, uint64_t file_off,
                                  const uint8_t* data) {
        if (!add_data_extent(logical, len, ExtentRef{kKeyExtentDataRef, tree.objectid, ino, file_off})) return false;
        if (csum_root.bytenr == 0 || data == nullptr) return true;

        const uint32_t cs = csum_bytes_for(csum_type);
        const uint32_t max_per_item = (nodesize - static_cast<uint32_t>(kHeaderSize) - 256u) / cs;
        usr::Vec<uint8_t> cbuf;
        for (uint64_t off = 0; off < len;) {
            uint64_t secs = (len - off) / sectorsize;
            if (secs > max_per_item) secs = max_per_item;
            if (!cbuf.resize(static_cast<size_t>(secs) * cs)) return abort_changes("no memory");
            for (uint64_t s = 0; s < secs; ++s) {
                uint8_t tmp[kCsumSize]{};
                compute_csum(csum_type, data + off + s * sectorsize, sectorsize, tmp);
                __builtin_memcpy(cbuf.data() + s * cs, tmp, cs);
            }
            if (!change_item(csum_root, BtrfsKey{kExtentCsumObjectId, kKeyExtentCsum, logical + off},
                             cbuf.data(), static_cast<uint32_t>(cbuf.size()))) return false;
            off += secs * sectorsize;
        }
        return true;
    }

    // Removes the checksums of a range. Linux merges those of neighbours into one item.
    bool remove_csums(uint64_t start, uint64_t len) {
        if (csum_root.bytenr == 0) return true;
        const uint32_t cs = csum_bytes_for(csum_type);
        const uint64_t end = start + len, reach = uint64_t{nodesize} / cs * sectorsize;
        usr::Vec<BtrfsKey> keys;
        if (!btree_scan(csum_root.bytenr, BtrfsKey{kExtentCsumObjectId, kKeyExtentCsum, start > reach ? start - reach : 0u},
                        BtrfsKey{kExtentCsumObjectId, kKeyExtentCsum, end - 1u},
                        [&](const BtrfsKey& k, const uint8_t*, size_t size) {
                            if (k.offset + size / cs * sectorsize > start) (void)keys.push(k);
                            return true;
                        }) || keys.failed()) return abort_changes("unreadable checksums");
        usr::Vec<uint8_t> sums;
        for (const BtrfsKey& k : keys) {
            if (!read_item(csum_root, k, sums)) return abort_changes("unreadable checksums");
            const uint64_t k_end = k.offset + sums.size() / cs * sectorsize;
            if (k_end > end) {
                const size_t skip = static_cast<size_t>((end - k.offset) / sectorsize * cs);
                if (!change_item(csum_root, BtrfsKey{k.objectid, k.type, end}, sums.data() + skip, static_cast<uint32_t>(sums.size() - skip))) return false;
            }
            if (k.offset < start ? !change_item(csum_root, k, sums.data(), static_cast<uint32_t>((start - k.offset) / sectorsize * cs))
                                 : !remove_item(csum_root, k)) return false;
        }
        return true;
    }

    // --- Transaction Commit (Atomic CoW Superblock Update) ---

    bool write_root_item(TreeRoot& tree) {
        BtrfsKey key{};
        usr::Vec<uint8_t> raw;
        if (!btree_scan(root_tree.bytenr, BtrfsKey{tree.objectid, kKeyRootItem, 0}, BtrfsKey{tree.objectid, kKeyRootItem, ~0ULL},
                        [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
                            key = k;
                            (void)raw.append(data, size);
                            return false;
                        }) || raw.size() < kRootItemMinSize) return false;
        wr_le64(raw.data() + kRootGeneration, generation);
        wr_le64(raw.data() + kRootBytenr, tree.bytenr);
        wr_le64(raw.data() + kRootBytesUsed, tree.bytes_used);
        wr_le64(raw.data() + kRootLastSnapshot, tree.last_snapshot);
        wr_le32(raw.data() + kRootRefs, tree.refs);
        write_key(raw.data() + kRootDropProgress, tree.drop_progress);
        raw[kRootDropLevel] = tree.drop_level;
        raw[kRootLevel] = tree.level;
        if (raw.size() >= kRootItemV2Size) wr_le64(raw.data() + kRootGenerationV2, generation);
        if (raw.size() >= kRootItemSize && tree.is_subvol()) {
            wr_le64(raw.data() + kRootChangeTransid, generation);
            wr_le64(raw.data() + kRootChangeTime, now_sec());
            wr_le32(raw.data() + 0x14F, 0);
        }
        tree.dirty = false;
        return change_item(root_tree, key, raw.data(), static_cast<uint32_t>(raw.size()));
    }

    bool apply_block_change(const BlockChange& c) {
        BtrfsKey key = skinny_metadata ? BtrfsKey{c.logical, kKeyMetadataItem, c.level} : BtrfsKey{c.logical, kKeyExtentItem, nodesize};
        if (!change_free_space(c.logical, nodesize, !c.added)) return false;
        usr::Vec<uint8_t> old;
        if (!c.added) return find_extent(Extent{c.logical, nodesize, true, c.level}, &key, old) && remove_item(extent_root, key);
        uint8_t item[kExtentItemHeaderSize + kKeySize + 1u + 9u]{};
        uint32_t size = kExtentItemHeaderSize;
        wr_le64(item + kExtentItemRefs, 1ULL);
        wr_le64(item + kExtentItemGeneration, generation);
        wr_le64(item + kExtentItemFlags, kExtentFlagTreeBlock);
        if (!skinny_metadata) {
            write_key(item + size, c.first);
            item[size + kKeySize] = c.level;
            size += kKeySize + 1u;
        }
        item[size] = kKeyTreeBlockRef;
        wr_le64(item + size + 1u, c.owner);
        return change_item(extent_root, key, item, size + 9u);
    }

    TreeRoot& block_group_tree() { return block_group_root.bytenr != 0 ? block_group_root : extent_root; }

    bool update_block_group(ChunkEntry& c) {
        const BtrfsKey key{c.logical, kKeyBlockGroupItem, c.length};
        usr::Vec<uint8_t> raw;
        if (!read_item(block_group_tree(), key, raw) || raw.size() < kBlockGroupItemSize) return false;
        wr_le64(raw.data(), rd_le64(raw.data()) + static_cast<uint64_t>(c.used_change));
        c.used_change = 0;
        return change_item(block_group_tree(), key, raw.data(), static_cast<uint32_t>(raw.size()));
    }

    // Each step may change more blocks, but one that is new in this transaction changes in place: this comes to an end.
    bool settle_trees() {
        for (bool more = true; more;) {
            more = !block_changes.empty();
            for (size_t i = 0; i < block_changes.size(); ++i) {
                const BlockChange c = block_changes[i];
                if (!apply_block_change(c)) return false;
            }
            block_changes.clear();
            for (size_t i = 0; i < chunks.size(); ++i) {
                if (chunks[i].used_change != 0) {
                    if (!update_block_group(chunks[i])) return false;
                    more = true;
                }
                if (chunks[i].free_changed) {
                    if (!write_free_space_info(chunks[i])) return false;
                    more = true;
                }
            }
            for (TreeRoot& tree : subvols) {
                if (!tree.dirty) continue;
                if (!write_root_item(tree)) return false;
                more = true;
            }
            TreeRoot* const trees[] = {&uuid_root, &csum_root, &extent_root, &dev_root, &block_group_root, &free_space_root};
            for (TreeRoot* tree : trees) {
                if (!tree->dirty) continue;
                if (!write_root_item(*tree)) return false;
                more = true;
            }
        }
        return true;
    }

    bool commit_transaction() {
        if (aborted) return false;
        if (read_only || !dirty) return true;
        if (!settle_trees()) return aborted ? false : abort_changes("the extent tree does not match the volume");

        // Sync all data extents and CoW B-tree nodes before updating the superblock!
        if (!write_nodes()) return abort_changes("cannot write the trees");
        if (io.sync && !io.sync(io.ctx)) return abort_changes("cannot flush the drive");

        wr_le64(sb_raw + kSuperGeneration, generation);
        wr_le64(sb_raw + kSuperRoot, root_tree.bytenr);
        wr_le64(sb_raw + kSuperLogRoot, 0); // the log tree is replayed
        wr_le64(sb_raw + kSuperBytesUsed, bytes_used);
        sb_raw[kSuperRootLevel] = root_tree.level;
        sb_raw[kSuperLogLevel] = 0;
        if (chunk_tree.dirty) {
            wr_le64(sb_raw + kSuperChunkRoot, chunk_tree.bytenr);
            wr_le64(sb_raw + kSuperChunkGeneration, generation);
            sb_raw[kSuperChunkLevel] = chunk_tree.level;
            chunk_tree.dirty = false;
        }
        for (const uint64_t super : kSuperblocks) {
            if (super + kSuperblockSize > total_bytes) break;
            wr_le64(sb_raw + kSuperBytenr, super);
            stamp_csum(csum_type, sb_raw, kSuperblockSize);
            if (!write_phys(super, sb_raw, kSuperblockSize) && super == kSuperblockOffset) return abort_changes("cannot write the superblock");
        }
        if (io.sync && !io.sync(io.ctx)) return abort_changes("cannot flush the drive");

        // Now that the new generation is durable on disk, release deferred old CoW blocks.
        for (const AllocRange& old : deferred_frees) remove_used_range(old.start);
        deferred_frees.clear();
        dirty = false;
        ++generation;
        return true;
    }

    // --- Inode & Directory Helpers ---

    bool read_inode_raw(const TreeRoot& tree, uint64_t ino, uint8_t out[kInodeItemSize]) {
        bool found = false;
        const BtrfsKey min_k{ino, kKeyInodeItem, 0};
        const BtrfsKey max_k{ino, kKeyInodeItem, ~0ULL};
        if (!btree_scan(tree.bytenr, min_k, max_k,
                        [&](const BtrfsKey&, const uint8_t* data, size_t sz) -> bool {
                            if (sz < kInodeItemSize) return true;
                            __builtin_memcpy(out, data, kInodeItemSize);
                            found = true;
                            return false;
                        })) {
            return false;
        }
        return found;
    }

    static void decode_inode(uint64_t ino, const uint8_t data[kInodeItemSize], BtrfsInode* out) {
        const uint32_t mode = rd_le32(data + kInodeMode);
        out->ino = ino;
        out->size = rd_le64(data + kInodeSize);
        out->nbytes = rd_le64(data + kInodeBytes);
        out->nlink = rd_le32(data + kInodeLinks);
        out->uid = rd_le32(data + kInodeUid);
        out->gid = rd_le32(data + kInodeGid);
        out->mode = mode;
        out->sequence = rd_le64(data + kInodeSequence);
        out->flags = rd_le64(data + kInodeFlags);
        out->ctime_sec = rd_le64(data + kInodeCtime);
        out->ctime_nsec = rd_le32(data + kInodeCtime + 8u);
        out->mtime_sec = rd_le64(data + kInodeMtime);
        out->mtime_nsec = rd_le32(data + kInodeMtime + 8u);
        out->is_dir = (mode & 0170000u) == 0040000u;
        out->is_symlink = (mode & 0170000u) == 0120000u;
    }

    bool read_inode(const TreeRoot& tree, uint64_t ino, BtrfsInode* out) {
        uint8_t raw[kInodeItemSize];
        if (!read_inode_raw(tree, ino, raw)) return false;
        decode_inode(ino, raw, out);
        out->root = tree.objectid;
        return true;
    }

    bool read_again(BtrfsInode& n) { return n.ino == kEmptySubvolIno || read_inode(tree_of(n), n.ino, &n); }

    bool write_inode_item(const BtrfsInode& ino) {
        uint8_t raw[kInodeItemSize]{};
        TreeRoot& tree = tree_of(ino);
        if (!can_change(ino)) return false;
        (void)read_inode_raw(tree, ino.ino, raw);
        if (rd_le64(raw + kInodeGeneration) == 0) wr_le64(raw + kInodeGeneration, generation);
        wr_le64(raw + kInodeTransid, generation);
        wr_le64(raw + kInodeSize, ino.size);
        wr_le64(raw + kInodeBytes, ino.nbytes);
        wr_le32(raw + kInodeLinks, ino.nlink);
        wr_le32(raw + kInodeUid, ino.uid);
        wr_le32(raw + kInodeGid, ino.gid);
        wr_le32(raw + kInodeMode, ino.mode);
        wr_le64(raw + kInodeFlags, ino.flags);
        wr_le64(raw + kInodeSequence, ino.sequence);
        wr_le64(raw + kInodeCtime, ino.ctime_sec);
        wr_le32(raw + kInodeCtime + 8u, ino.ctime_nsec);
        wr_le64(raw + kInodeMtime, ino.mtime_sec);
        wr_le32(raw + kInodeMtime + 8u, ino.mtime_nsec);
        if (rd_le64(raw + kInodeOtime) == 0) wr_le64(raw + kInodeOtime, ino.ctime_sec);
        const bool ok = change_item(tree, BtrfsKey{ino.ino, kKeyInodeItem, 0}, raw, kInodeItemSize);
        if (ok && ino.ino == root_inode.ino && ino.root == root_inode.root) root_inode = ino;
        return ok;
    }

    // Calls fn(place, entry, name, length) for the entries of a directory item until it returns false.
    template <class Fn> static bool each_entry(const uint8_t* data, size_t size, Fn&& fn) {
        for (size_t at = 0; at + kDirItemHeaderSize <= size;) {
            const uint8_t* const p = data + at;
            const size_t name_len = rd_le16(p + kDirNameLen), len = kDirItemHeaderSize + name_len + rd_le16(p + kDirDataLen);
            if (at + len > size) break;
            if (!fn(p, len, p + kDirItemHeaderSize, name_len)) return false;
            at += len;
        }
        return true;
    }

    static bool is_name(const uint8_t* name, size_t len, const char* want, size_t want_len) {
        return len == want_len && __builtin_memcmp(name, want, len) == 0;
    }

    static DirEntry decode_entry(const uint8_t* p, uint64_t index) {
        const BtrfsKey at = read_key(p);
        return DirEntry{at.objectid, index, p[kDirType], at.type == kKeyRootItem};
    }

    // The place of the entry in the order of the directory is only looked up to change it.
    bool dir_lookup(const TreeRoot& tree, uint64_t dir, const char* name, size_t nlen, DirEntry* out, bool with_index = false) {
        usr::Vec<uint8_t> same_hash;
        bool found = false;
        if (!read_item(tree, BtrfsKey{dir, kKeyDirItem, btrfs_name_hash(name, nlen)}, same_hash)) return false;
        (void)each_entry(same_hash.data(), same_hash.size(), [&](const uint8_t* entry, size_t, const uint8_t* n, size_t len) {
            if (!is_name(n, len, name, nlen)) return true;
            *out = decode_entry(entry, 0);
            found = true;
            return false;
        });
        if (!found || !with_index) return found;
        return btree_scan(tree.bytenr, BtrfsKey{dir, kKeyDirIndex, 0}, BtrfsKey{dir, kKeyDirIndex, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
            return each_entry(data, size, [&](const uint8_t*, size_t, const uint8_t* n, size_t len) {
                if (is_name(n, len, name, nlen)) out->index = k.offset;
                return out->index == 0;
            });
        });
    }

    // Whether a directory is where a subvolume is. A snapshot of the directory has the entry, too.
    bool has_subvol(const BtrfsInode& dir, const DirEntry& e, const char* name, size_t nlen) {
        usr::Vec<uint8_t> ref;
        return read_item(root_tree, BtrfsKey{dir.root, kKeyRootRef, e.id}, ref) && ref.size() == kRootRefHeaderSize + nlen &&
               rd_le64(ref.data()) == dir.ino && __builtin_memcmp(ref.data() + kRootRefHeaderSize, name, nlen) == 0;
    }

    bool lookup(const BtrfsInode& dir, const char* name, size_t nlen, BtrfsInode* out, DirEntry* entry = nullptr) {
        DirEntry e{};
        if (!dir_lookup(tree_of(dir), dir.ino, name, nlen, &e, entry != nullptr)) return false;
        if (entry) *entry = e;
        if (!e.is_subvol) return read_inode(tree_of(dir), e.id, out);
        const TreeRoot& tree = tree_of(e.id);
        if (tree.refs != 0 && has_subvol(dir, e, name, nlen)) return read_inode(tree, tree.dirid, out);
        *out = BtrfsInode{};
        out->ino = kEmptySubvolIno;
        out->root = dir.root;
        out->mode = 0040555u;
        out->nlink = 1u;
        out->is_dir = true;
        return true;
    }

    bool resolve_path(const char* rel, size_t rlen, BtrfsInode* out) {
        while (rlen > 0 && rel[0] == '/') { ++rel; --rlen; }
        while (rlen > 0 && rel[rlen - 1] == '/') --rlen;
        if (rlen == 0 || (rlen == 1 && rel[0] == '.')) {
            *out = root_inode;
            return true;
        }
        BtrfsInode cur = root_inode;
        usr::Vec<BtrfsInode> parents;
        size_t p = 0;
        while (p < rlen) {
            while (p < rlen && rel[p] == '/') ++p;
            if (p >= rlen) break;
            const size_t start = p;
            while (p < rlen && rel[p] != '/') ++p;
            const size_t clen = p - start;
            if (clen == 1 && rel[start] == '.') continue;
            if (clen == 2 && rel[start] == '.' && rel[start + 1] == '.') {
                if (!cur.is_dir) return false;
                if (!parents.empty()) {
                    cur = parents.back();
                    parents.pop();
                }
                continue;
            }
            if (!cur.is_dir) return false;
            BtrfsInode next{};
            if (!lookup(cur, rel + start, clen, &next)) return false;
            if (!parents.push(cur)) return false;
            cur = next;
        }
        *out = cur;
        return true;
    }

    bool resolve_parent(const char* rel, size_t rlen, BtrfsInode* parent_out,
                        const char** leaf_out, size_t* leaf_len_out) {
        while (rlen > 0 && rel[0] == '/') { ++rel; --rlen; }
        while (rlen > 0 && rel[rlen - 1] == '/') --rlen;
        if (rlen == 0) return false;
        size_t slash = rlen;
        for (size_t i = 0; i < rlen; ++i) {
            if (rel[i] == '/') slash = i;
        }
        if (slash == rlen) {
            *parent_out = root_inode;
            *leaf_out = rel;
            *leaf_len_out = rlen;
            return true;
        }
        if (!resolve_path(rel, slash, parent_out) || !parent_out->is_dir) return false;
        *leaf_out = rel + slash + 1u;
        *leaf_len_out = rlen - slash - 1u;
        return *leaf_len_out > 0;
    }

    // Calls add(name, length, is a directory)
    template <class Add> bool list_dir(const BtrfsInode& dir, Add&& add) {
        const TreeRoot& tree = tree_of(dir);
        bool any = false;
        auto scan_type = [&](uint8_t type) {
            return btree_scan(tree.bytenr, BtrfsKey{dir.ino, type, 0}, BtrfsKey{dir.ino, type, ~0ULL}, [&](const BtrfsKey&, const uint8_t* data, size_t size) {
                return each_entry(data, size, [&](const uint8_t* entry, size_t, const uint8_t* name, size_t len) {
                    if (len > 0) add(reinterpret_cast<const char*>(name), len, entry[kDirType] == kFtDir), any = true;
                    return true;
                });
            });
        };
        return scan_type(kKeyDirIndex) && (any || scan_type(kKeyDirItem));
    }

    bool dir_is_empty(const BtrfsInode& dir) {
        bool empty = true;
        return list_dir(dir, [&](const char*, size_t, bool) { empty = false; }) && empty;
    }

    // Whether a directory is another one or anywhere below it.
    bool is_within(const BtrfsInode& n, const BtrfsInode& dir) {
        uint64_t root = n.root, ino = n.ino;
        while (root != dir.root || ino != dir.ino) {
            uint64_t parent = ino; // the root is its own parent
            const TreeRoot& tree = tree_of(root);
            if (ino != tree.dirid) {
                for (uint8_t type = kKeyInodeRef; type <= kKeyInodeExtref && parent == ino; ++type) {
                    (void)btree_scan(tree.bytenr, BtrfsKey{ino, type, 0}, BtrfsKey{ino, type, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
                        parent = type == kKeyInodeRef ? k.offset : size >= kInodeExtrefHeaderSize ? rd_le64(data) : ino;
                        return false;
                    });
                }
                if (parent == ino) return false;
            } else {
                uint64_t above = 0;
                (void)btree_scan(root_tree.bytenr, BtrfsKey{root, kKeyRootBackref, 0}, BtrfsKey{root, kKeyRootBackref, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
                    if (size >= kRootRefHeaderSize) above = k.offset, parent = rd_le64(data);
                    return false;
                });
                if (above == 0) return false;
                root = above;
            }
            ino = parent;
        }
        return true;
    }

    uint64_t next_dir_index(const TreeRoot& tree, uint64_t dir) {
        BtrfsKey last{};
        const bool any = find_last(tree, BtrfsKey{dir, kKeyDirIndex, ~0ULL}, &last) && last.objectid == dir && last.type == kKeyDirIndex;
        return any && last.offset > 1u ? last.offset + 1u : 2u;
    }

    // Names of an inode: INODE_REF items have those in one directory, INODE_EXTREF items those with the same hash that found no space there.
    struct NameRef {
        uint64_t dir;
        uint64_t index;
        const uint8_t* name;
        size_t   len;
        const uint8_t* raw;
        size_t   size;
    };

    template <class Fn> static bool each_name(const BtrfsKey& k, const uint8_t* data, size_t size, Fn&& fn) {
        const bool ext = k.type == kKeyInodeExtref;
        const size_t header = ext ? kInodeExtrefHeaderSize : kInodeRefHeaderSize;
        for (size_t at = 0; at + header <= size;) {
            const uint8_t* const p = data + at;
            const size_t len = rd_le16(p + header - 2u);
            if (at + header + len > size) break;
            if (!fn(NameRef{ext ? rd_le64(p) : k.offset, rd_le64(p + (ext ? 8 : 0)), p + header, len, p, header + len})) return false;
            at += header + len;
        }
        return true;
    }

    static BtrfsKey extref_key(uint64_t ino, uint64_t dir, const char* name, size_t len) {
        return BtrfsKey{ino, kKeyInodeExtref, usr::crc32c(static_cast<uint32_t>(dir), reinterpret_cast<const uint8_t*>(name), len)};
    }

    bool change_size_of_dir(TreeRoot& tree, uint64_t dir, size_t nlen, bool more) {
        BtrfsInode p{};
        if (!read_inode(tree, dir, &p)) return abort_changes("directory without an inode");
        const uint64_t names = uint64_t{nlen} * 2u;
        p.size = more ? p.size + names : p.size > names ? p.size - names : 0u;
        p.mtime_sec = p.ctime_sec = now_sec();
        p.mtime_nsec = p.ctime_nsec = 0;
        ++p.sequence;
        return write_inode_item(p);
    }

    // An entry for an inode or a subvolume ("location"), in both orders that a directory has
    bool add_dir_items(TreeRoot& tree, uint64_t dir, const BtrfsKey& location, uint8_t type, const char* name, size_t nlen, uint64_t index) {
        usr::Vec<uint8_t> entry, same_hash;
        if (nlen == 0 || nlen > 255u || !entry.resize(kDirItemHeaderSize + nlen)) return false;
        write_key(entry.data(), location);
        wr_le64(entry.data() + 0x11, generation);
        wr_le16(entry.data() + 0x1B, static_cast<uint16_t>(nlen));
        entry[kDirType] = type;
        __builtin_memcpy(entry.data() + kDirItemHeaderSize, name, nlen);
        if (!change_item(tree, BtrfsKey{dir, kKeyDirIndex, index}, entry.data(), static_cast<uint32_t>(entry.size()))) return false;
        const BtrfsKey key{dir, kKeyDirItem, btrfs_name_hash(name, nlen)};
        (void)read_item(tree, key, same_hash);
        return same_hash.append(entry.data(), entry.size()) && change_item(tree, key, same_hash.data(), static_cast<uint32_t>(same_hash.size())) &&
               change_size_of_dir(tree, dir, nlen, true);
    }

    bool remove_dir_items(TreeRoot& tree, uint64_t dir, const char* name, size_t nlen, uint64_t index) {
        const BtrfsKey key{dir, kKeyDirItem, btrfs_name_hash(name, nlen)};
        usr::Vec<uint8_t> old, kept;
        if (index != 0 && !remove_item(tree, BtrfsKey{dir, kKeyDirIndex, index}) && aborted) return false;
        if (read_item(tree, key, old)) {
            (void)each_entry(old.data(), old.size(), [&](const uint8_t* entry, size_t len, const uint8_t* n, size_t n_len) {
                if (!is_name(n, n_len, name, nlen)) (void)kept.append(entry, len);
                return true;
            });
            if (kept.failed() || !change_item(tree, key, kept.empty() ? nullptr : kept.data(), static_cast<uint32_t>(kept.size()))) return false;
        }
        return change_size_of_dir(tree, dir, nlen, false);
    }

    // The item that takes another name of an inode, with those that it has. False if there is no space for the name.
    bool place_inode_ref(const TreeRoot& tree, uint64_t ino, uint64_t dir, const char* name, size_t nlen, BtrfsKey* key, usr::Vec<uint8_t>& refs) {
        const bool extended = (incompat_flags & kIncompatExtendedIref) != 0;
        const size_t most = nodesize - kHeaderSize - kItemSize;
        *key = BtrfsKey{ino, kKeyInodeRef, dir};
        (void)read_item(tree, *key, refs);
        if (refs.size() + kInodeRefHeaderSize + nlen <= (extended ? most / 4u : most)) return true;
        *key = extref_key(ino, dir, name, nlen);
        (void)read_item(tree, *key, refs);
        return extended && refs.size() + kInodeExtrefHeaderSize + nlen <= most;
    }

    bool add_inode_ref(TreeRoot& tree, uint64_t ino, uint64_t dir, const char* name, size_t nlen, uint64_t index) {
        BtrfsKey key{};
        usr::Vec<uint8_t> refs;
        if (!place_inode_ref(tree, ino, dir, name, nlen, &key, refs)) return abort_changes("no space for a name of an inode");
        const size_t at = refs.size(), header = key.type == kKeyInodeExtref ? kInodeExtrefHeaderSize : kInodeRefHeaderSize;
        if (!refs.resize(at + header + nlen)) return false;
        uint8_t* p = refs.data() + at;
        if (header == kInodeExtrefHeaderSize) wr_le64(p, dir), p += 8;
        wr_le64(p, index);
        wr_le16(p + 8, static_cast<uint16_t>(nlen));
        __builtin_memcpy(p + 10, name, nlen);
        return change_item(tree, key, refs.data(), static_cast<uint32_t>(refs.size()));
    }

    // The item that has a name of an inode, and the item without it
    bool find_inode_ref(const TreeRoot& tree, uint64_t ino, uint64_t dir, const char* name, size_t nlen, BtrfsKey* key, usr::Vec<uint8_t>& rest) {
        usr::Vec<uint8_t> refs;
        const BtrfsKey keys[] = {BtrfsKey{ino, kKeyInodeRef, dir}, extref_key(ino, dir, name, nlen)};
        for (const BtrfsKey& k : keys) {
            bool found = false;
            rest.clear();
            if (!read_item(tree, k, refs)) continue;
            (void)each_name(k, refs.data(), refs.size(), [&](const NameRef& n) {
                if (n.dir == dir && is_name(n.name, n.len, name, nlen)) found = true;
                else (void)rest.append(n.raw, n.size);
                return true;
            });
            *key = k;
            if (found) return !rest.failed();
        }
        return false;
    }

    bool add_dir_entry(TreeRoot& tree, uint64_t dir, uint64_t ino, uint8_t type, const char* name, size_t nlen) {
        const uint64_t index = next_dir_index(tree, dir);
        return add_dir_items(tree, dir, BtrfsKey{ino, kKeyInodeItem, 0}, type, name, nlen, index) && add_inode_ref(tree, ino, dir, name, nlen, index);
    }

    bool remove_dir_entry(TreeRoot& tree, uint64_t dir, uint64_t ino, const char* name, size_t nlen, uint64_t index) {
        BtrfsKey key{};
        usr::Vec<uint8_t> rest;
        if (find_inode_ref(tree, ino, dir, name, nlen, &key, rest) &&
            !change_item(tree, key, rest.empty() ? nullptr : rest.data(), static_cast<uint32_t>(rest.size()))) return false;
        return !aborted && remove_dir_items(tree, dir, name, nlen, index);
    }

    // --- File Read ---

    bool read_file(const BtrfsInode& ino, uint64_t file_off, uint8_t* dst, size_t len, size_t* got_out) {
        *got_out = 0;
        if (file_off >= ino.size || len == 0) return true;
        size_t want = len;
        if (want > ino.size - file_off) want = static_cast<size_t>(ino.size - file_off);
        __builtin_memset(dst, 0, want);

        const uint64_t req_end = file_off + want;
        const BtrfsKey min_k{ino.ino, kKeyExtentData, 0};
        const BtrfsKey max_k{ino.ino, kKeyExtentData, req_end - 1u};
        bool io_err = false;

        if (!btree_scan(tree_of(ino).bytenr, min_k, max_k,
                        [&](const BtrfsKey& k, const uint8_t* data, size_t sz) -> bool {
                            if (sz < kExtentInlineOffset) return true;
                            const uint64_t ram_bytes = rd_le64(data + 0x08);
                            const uint8_t compression = data[0x10];
                            const uint8_t encryption = data[0x11];
                            const uint16_t other_enc = rd_le16(data + 0x12);
                            const uint8_t ext_type = data[kExtentType];

                            const uint64_t ext_start = k.offset;
                            uint64_t ext_end = ext_start;
                            if (ext_type == kExtentInline) {
                                const uint64_t ext_len = compression ? ram_bytes
                                    : (ram_bytes < (sz - kExtentInlineOffset) ? ram_bytes : (sz - kExtentInlineOffset));
                                if (ext_len > ~uint64_t{0} - ext_start) { io_err = true; return false; }
                                ext_end = ext_start + ext_len;
                            } else if (ext_type == kExtentReg || ext_type == kExtentPrealloc) {
                                if (sz < kExtentRegSize) return true;
                                const uint64_t ext_len = rd_le64(data + kExtentBytes);
                                if (ext_len > ~uint64_t{0} - ext_start) { io_err = true; return false; }
                                ext_end = ext_start + ext_len;
                            } else {
                                return true;
                            }

                            const uint64_t ov_start = (file_off > ext_start) ? file_off : ext_start;
                            const uint64_t ov_end = (req_end < ext_end) ? req_end : ext_end;
                            if (ov_start >= ov_end) return true;

                            if (encryption != 0 || other_enc != 0 ||
                                (compression != kCompressionNone && compression != kCompressionZlib &&
                                 compression != kCompressionLzo && compression != kCompressionZstd)) {
                                io_err = true;
                                return false;
                            }

                            const bool verify = (ino.flags & kInodeNoDataSum) == 0;
                            const size_t ov_len = static_cast<size_t>(ov_end - ov_start);
                            const size_t dst_off = static_cast<size_t>(ov_start - file_off);
                            if (compression == 0) {
                                if (ext_type == kExtentInline) {
                                    const size_t src_off = static_cast<size_t>(ov_start - ext_start);
                                    __builtin_memcpy(dst + dst_off, data + kExtentInlineOffset + src_off, ov_len);
                                } else if (ext_type == kExtentReg) {
                                    const uint64_t disk_bytenr = rd_le64(data + kExtentDiskBytenr);
                                    const uint64_t disk_offset = rd_le64(data + kExtentOffset);
                                    if (disk_bytenr != 0) {
                                        const uint64_t log_addr = disk_bytenr + disk_offset + (ov_start - ext_start);
                                        if (!read_verified_data(log_addr, dst + dst_off, ov_len, verify)) {
                                            io_err = true;
                                            return false;
                                        }
                                    }
                                }
                            } else if (ext_type == kExtentInline || ext_type == kExtentReg) {
                                if (ram_bytes == 0 || ram_bytes > (2u << 20)) {
                                    io_err = true;
                                    return false;
                                }
                                usr::Vec<uint8_t> comp_buf;
                                const uint8_t* csrc = nullptr;
                                size_t csrc_len = 0;
                                const uint64_t at = ext_type == kExtentInline ? 0 : rd_le64(data + kExtentDiskBytenr);
                                const uint64_t ext_off = ext_type == kExtentInline ? 0 : rd_le64(data + kExtentOffset);
                                const uint64_t rel_off = ov_start - ext_start;
                                if (ext_off > ram_bytes || rel_off > ram_bytes - ext_off ||
                                    ov_len > ram_bytes - ext_off - rel_off) {
                                    io_err = true;
                                    return false;
                                }
                                const uint64_t src_off = ext_off + rel_off;
                                if (at != 0 && at == unpacked_at && unpacked.size() == ram_bytes) {
                                    __builtin_memcpy(dst + dst_off, unpacked.data() + src_off, ov_len);
                                    return true;
                                }
                                unpacked_at = 0;
                                unpacked.clear();
                                if (ext_type == kExtentInline) {
                                    csrc = data + kExtentInlineOffset;
                                    csrc_len = sz - kExtentInlineOffset;
                                } else {
                                    const uint64_t disk_bytenr = rd_le64(data + kExtentDiskBytenr);
                                    const uint64_t disk_num_bytes = rd_le64(data + kExtentDiskBytes);
                                    if (disk_bytenr == 0) return true;
                                    if (disk_num_bytes == 0 || disk_num_bytes > (2u << 20) ||
                                        !comp_buf.resize(static_cast<size_t>(disk_num_bytes)) ||
                                        !read_verified_data(disk_bytenr, comp_buf.data(), static_cast<size_t>(disk_num_bytes), verify)) {
                                        io_err = true;
                                        return false;
                                    }
                                    csrc = comp_buf.data();
                                    csrc_len = static_cast<size_t>(disk_num_bytes);
                                }
                                size_t dec_len = 0;
                                bool dec_ok = unpacked.resize(static_cast<size_t>(ram_bytes));
                                if (dec_ok) {
                                    if (compression == kCompressionZlib)
                                        dec_ok = usr::inflate_zlib(csrc, csrc_len, unpacked.data(), unpacked.size(), &dec_len);
                                    else if (compression == kCompressionLzo)
                                        dec_ok = decompress_btrfs_lzo(csrc, csrc_len, unpacked.data(), unpacked.size(), sectorsize, &dec_len);
                                    else
                                        dec_ok = usr::decompress_zstd(csrc, csrc_len, unpacked.data(), unpacked.size(), &dec_len, true);
                                }
                                if (!dec_ok) {
                                    io_err = true;
                                    return false;
                                }
                                // Zeros follow where the compressed data ends before the last sector.
                                __builtin_memset(unpacked.data() + dec_len, 0, unpacked.size() - dec_len);
                                __builtin_memcpy(dst + dst_off, unpacked.data() + src_off, ov_len);
                                unpacked_at = at;
                            }
                            return true;
                        })) {
            return false;
        }
        if (io_err) return false;
        *got_out = want;
        return true;
    }

    // --- File Create / Mkdir / Unlink / Rename / Truncate / Write ---

    // Highest number in use + 1, of inodes or in the root tree of subvolumes
    uint64_t next_id(const TreeRoot& tree) {
        BtrfsKey last{};
        const bool any = find_last(tree, BtrfsKey{kLastFreeObjectId, 255u, ~0ULL}, &last);
        return any && last.objectid >= kFirstFreeObjectId ? last.objectid + 1u : kFirstFreeObjectId + 1u;
    }

    bool create_entry(const BtrfsInode& dir, const char* name, size_t nlen, uint32_t mode,
                      uint32_t uid, uint32_t gid, BtrfsInode* out) {
        TreeRoot& tree = tree_of(dir);
        if (!can_change(dir) || !make_room() || nlen == 0 || nlen > 255u) return false;
        DirEntry existing{};
        if (dir_lookup(tree, dir.ino, name, nlen, &existing)) return false;

        if (tree.next_ino == 0) tree.next_ino = next_id(tree);
        const uint64_t ino_num = tree.next_ino++;
        const uint64_t now = now_sec();
        BtrfsInode ino{};
        ino.ino = ino_num;
        ino.root = tree.objectid;
        ino.size = 0;
        ino.nbytes = 0;
        ino.nlink = 1u;
        ino.uid = uid;
        ino.gid = gid;
        ino.mode = mode;
        ino.mtime_sec = ino.ctime_sec = now;
        ino.sequence = 1ULL;
        ino.is_dir = (mode & 0170000u) == 0040000u;
        ino.is_symlink = (mode & 0170000u) == 0120000u;

        if (!ino.is_symlink) ino.flags = dir.flags & (kInodeCompress | kInodeNoCompress);
        if (!write_inode_item(ino) || !inherit_compression(dir, ino)) return false;
        const uint8_t ft = ino.is_dir ? kFtDir : (ino.is_symlink ? kFtSymlink : kFtRegFile);
        if (!add_dir_entry(tree, dir.ino, ino_num, ft, name, nlen)) return false;
        if (out) *out = ino;
        return true;
    }

    struct OldExtent {
        uint64_t file_off;
        uint64_t file_len;
        uint8_t  type;
        uint8_t  compression;
        uint64_t disk_bytenr;
        uint64_t disk_num_bytes;
        uint64_t disk_offset;
        uint64_t ram_bytes;
        uint8_t  raw[kExtentRegSize];

        uint64_t end() const { return file_off + file_len; }
        uint64_t ref_offset() const { return file_off - disk_offset; }
        bool has_space() const { return type != kExtentInline && disk_bytenr != 0; }
    };

    void collect_extents(const TreeRoot& tree, uint64_t ino, usr::Vec<OldExtent>& out) {
        out.clear();
        (void)btree_scan(tree.bytenr,
                         BtrfsKey{ino, kKeyExtentData, 0},
                         BtrfsKey{ino, kKeyExtentData, ~0ULL},
                         [&](const BtrfsKey& k, const uint8_t* data, size_t sz) -> bool {
                             if (sz < kExtentInlineOffset) return true;
                             OldExtent e{};
                             e.file_off = k.offset;
                             e.ram_bytes = rd_le64(data + 0x08);
                             e.compression = data[0x10];
                             e.type = data[kExtentType];
                             if (e.type == kExtentInline) {
                                 e.file_len = e.compression ? e.ram_bytes
                                     : (e.ram_bytes < (sz - kExtentInlineOffset) ? e.ram_bytes : (sz - kExtentInlineOffset));
                             } else if (sz >= kExtentRegSize) {
                                 e.disk_bytenr = rd_le64(data + kExtentDiskBytenr);
                                 e.disk_num_bytes = rd_le64(data + kExtentDiskBytes);
                                 e.disk_offset = rd_le64(data + kExtentOffset);
                                 e.file_len = rd_le64(data + kExtentBytes);
                                 __builtin_memcpy(e.raw, data, kExtentRegSize);
                             }
                             (void)out.push(e);
                             return true;
                         });
    }

    bool write_reg_extent_item(TreeRoot& tree, uint64_t ino, uint64_t file_off, uint64_t disk_bytenr,
                               uint64_t disk_num_bytes, uint64_t num_bytes, uint8_t compression = kCompressionNone) {
        uint8_t ext[kExtentRegSize]{};
        wr_le64(ext + 0x00, generation);
        wr_le64(ext + kExtentRamBytes, num_bytes);
        ext[kExtentCompression] = disk_bytenr && compression != kCompressionNone ? compression : kCompressionNone;
        ext[kExtentType] = kExtentReg;
        wr_le64(ext + kExtentDiskBytenr, disk_bytenr);
        wr_le64(ext + kExtentDiskBytes, disk_num_bytes);
        wr_le64(ext + kExtentBytes, num_bytes);
        return change_item(tree, BtrfsKey{ino, kKeyExtentData, file_off}, ext, kExtentRegSize);
    }

    // Keeps a part of an extent, which stays compressed or preallocated.
    bool write_extent_part(TreeRoot& tree, uint64_t ino, const OldExtent& e, uint64_t from, uint64_t to) {
        uint8_t ext[kExtentRegSize];
        __builtin_memcpy(ext, e.raw, kExtentRegSize);
        if (e.disk_bytenr != 0) wr_le64(ext + kExtentOffset, e.disk_offset + (from - e.file_off));
        wr_le64(ext + kExtentBytes, to - from);
        return change_item(tree, BtrfsKey{ino, kKeyExtentData, from}, ext, kExtentRegSize);
    }

    bool count_extent(const TreeRoot& tree, uint64_t ino, const OldExtent& e, bool more) {
        return !e.has_space() || change_ref(Extent{e.disk_bytenr, e.disk_num_bytes, false, 0}, ExtentRef{kKeyExtentDataRef, tree.objectid, ino, e.ref_offset()}, more);
    }

    // The item goes first: that copies a leaf that a snapshot has, and only then the tree refers to its extents.
    bool drop_extent(TreeRoot& tree, uint64_t ino, const OldExtent& e) {
        return remove_item(tree, BtrfsKey{ino, kKeyExtentData, e.file_off}) && count_extent(tree, ino, e, false);
    }

    // Removes what the extents have in a range of sectors.
    bool punch_extents(TreeRoot& tree, uint64_t ino, const usr::Vec<OldExtent>& exts, uint64_t from, uint64_t to) {
        for (const OldExtent& e : exts) {
            if (e.end() <= from || e.file_off >= to) continue;
            const bool keep_head = e.type != kExtentInline && e.file_off < from;
            const bool keep_tail = e.type != kExtentInline && e.end() > to;
            if (!keep_head && !keep_tail) {
                if (!drop_extent(tree, ino, e)) return false;
                continue;
            }
            if (keep_head ? !write_extent_part(tree, ino, e, e.file_off, from)
                          : !remove_item(tree, BtrfsKey{ino, kKeyExtentData, e.file_off})) return false;
            if (keep_tail && !write_extent_part(tree, ino, e, to, e.end())) return false;
            if (keep_head && keep_tail && !count_extent(tree, ino, e, true)) return false;
        }
        return true;
    }

    static uint64_t bytes_of(const usr::Vec<OldExtent>& exts) { // holes have none
        uint64_t bytes = 0;
        for (const OldExtent& e : exts) bytes += e.type == kExtentInline || e.disk_bytenr != 0 ? e.file_len : 0u;
        return bytes;
    }

    // Without the NO_HOLES feature an item describes each hole.
    bool fill_hole(TreeRoot& tree, uint64_t ino, const usr::Vec<OldExtent>& exts, uint64_t from, uint64_t to) {
        if ((incompat_flags & kIncompatNoHoles) != 0) return true;
        for (const OldExtent& e : exts) {
            const uint64_t end = (e.end() + sectorsize - 1u) & ~static_cast<uint64_t>(sectorsize - 1u);
            if (end > from) from = end;
        }
        return from >= to || write_reg_extent_item(tree, ino, from, 0, 0, to - from);
    }

    bool truncate_file(BtrfsInode& ino, uint64_t new_size) {
        TreeRoot& tree = tree_of(ino);
        if (!can_change(ino) || !(new_size > ino.size ? make_room() : make_room_to_remove(tree)) || ino.is_dir) return false;
        if (new_size == ino.size) return true;

        if (new_size < ino.size) {
            const uint64_t keep_aligned = (new_size + sectorsize - 1u) & ~static_cast<uint64_t>(sectorsize - 1u);
            usr::Vec<OldExtent> exts;
            collect_extents(tree, ino.ino, exts);

            // If shrinking into the middle of a regular extent sector, CoW-zero [new_size, keep_aligned)
            // so subsequent extends read zeros and data CSUMs remain valid.
            if (new_size < keep_aligned) {
                bool overlaps_reg = false;
                for (size_t i = 0; i < exts.size(); ++i) {
                    if (exts[i].type == kExtentReg && exts[i].disk_bytenr != 0 &&
                        exts[i].file_off < keep_aligned &&
                        exts[i].file_off + exts[i].file_len > new_size) {
                        overlaps_reg = true;
                        break;
                    }
                }
                if (overlaps_reg) {
                    const size_t zlen = static_cast<size_t>(keep_aligned - new_size);
                    usr::Vec<uint8_t> zeros;
                    if (!zeros.resize(zlen)) return false;
                    size_t w = 0;
                    if (!write_file(ino, new_size, zeros.data(), zlen, &w)) return false;
                    collect_extents(tree, ino.ino, exts);
                }
            }

            uint64_t new_nbytes = 0;

            for (size_t i = 0; i < exts.size(); ++i) {
                const OldExtent& e = exts[i];
                if (e.type == kExtentInline) {
                    if (new_size == 0) {
                        if (!drop_extent(tree, ino.ino, e)) return false;
                    } else if (new_size < e.file_len) {
                        usr::Vec<uint8_t> tmp;
                        size_t got = 0;
                        if (!tmp.resize(static_cast<size_t>(new_size)) ||
                            !read_file(ino, 0, tmp.data(), static_cast<size_t>(new_size), &got)) {
                            return false;
                        }
                        usr::Vec<uint8_t> item;
                        if (!item.resize(kExtentInlineOffset + static_cast<size_t>(new_size))) return false;
                        __builtin_memset(item.data(), 0, kExtentInlineOffset);
                        wr_le64(item.data() + 0x00, generation);
                        wr_le64(item.data() + 0x08, new_size);
                        item[kExtentType] = kExtentInline;
                        __builtin_memcpy(item.data() + kExtentInlineOffset, tmp.data(), static_cast<size_t>(new_size));
                        if (!change_item(tree, BtrfsKey{ino.ino, kKeyExtentData, 0}, item.data(), static_cast<uint32_t>(item.size()))) {
                            return false;
                        }
                        new_nbytes += new_size;
                    } else {
                        new_nbytes += e.file_len;
                    }
                    continue;
                }
                if (e.file_off >= keep_aligned) {
                    if (!drop_extent(tree, ino.ino, e)) return false;
                    continue;
                }
                const uint64_t end = e.end() < keep_aligned ? e.end() : keep_aligned;
                if (end < e.end() && !write_extent_part(tree, ino.ino, e, e.file_off, end)) return false;
                if (e.disk_bytenr != 0) new_nbytes += end - e.file_off;
            }
            ino.nbytes = new_nbytes;
        } else {
            const uint64_t mask = static_cast<uint64_t>(sectorsize - 1u);
            usr::Vec<OldExtent> exts;
            collect_extents(tree, ino.ino, exts);
            if (!exts.empty() && exts[0].type == kExtentInline) { // no other extent follows an inline one
                uint8_t zeros[256]{};
                while (ino.size < new_size && ino.size < sectorsize) {
                    const uint64_t end = new_size < sectorsize ? new_size : sectorsize, left = end - ino.size;
                    size_t wrote = 0;
                    if (!write_file(ino, ino.size, zeros, left < sizeof(zeros) ? static_cast<size_t>(left) : sizeof(zeros), &wrote)) return false;
                }
                if (ino.size == new_size) return true;
                collect_extents(tree, ino.ino, exts);
            }
            if (!fill_hole(tree, ino.ino, exts, (ino.size + mask) & ~mask, (new_size + mask) & ~mask)) return false;
        }

        ino.size = new_size;
        ino.mtime_sec = ino.ctime_sec = now_sec();
        ++ino.sequence;
        return write_inode_item(ino);
    }

    // What a write adds to a file: data that is stored as it is, or compressed to less sectors
    struct NewExtent {
        uint64_t       file_off;
        uint64_t       file_len;
        const uint8_t* data;
        size_t         packed_at; // in the buffer for compressed data
        uint64_t       disk_len;
        uint64_t       logical = 0;
        uint8_t        compression = kCompressionNone;
    };

    static bool may_compress(const BtrfsInode& n) { return (n.flags & (kInodeNoDataSum | kInodeNoDataCow)) == 0; }

    void add_incompat(uint64_t feature) { // with the next commit
        incompat_flags |= feature;
        wr_le64(sb_raw + kSuperIncompat, incompat_flags);
    }

    // Divides the data into extents, and compresses what gets at least a sector smaller. False without memory.
    bool divide_data(const BtrfsInode& ino, uint64_t file_off, const usr::Vec<uint8_t>& data, usr::Vec<NewExtent>& out, usr::Vec<uint8_t>& packed) {
        const uint8_t algo = inode_compression(ino);
        const bool compress = algo != kCompressionNone;
        for (size_t at = 0, len = 0; at < data.size(); at += len) {
            len = compress && data.size() - at > kMostCompressed ? kMostCompressed : data.size() - at;
            NewExtent e{file_off + at, len, data.data() + at, 0, len, 0, kCompressionNone};
            if (compress && len > sectorsize) {
                e.packed_at = packed.size();
                const size_t max_out = len - sectorsize;
                if (!packed.resize(e.packed_at + max_out)) return false;
                size_t size = 0u;
                if (algo == kCompressionZlib)
                    size = zlib_compressor.compress(e.data, len, packed.data() + e.packed_at, max_out);
                else if (algo == kCompressionLzo)
                    size = compress_btrfs_lzo(lzo_compressor, e.data, len, packed.data() + e.packed_at, max_out, sectorsize);
                else
                    size = compressor.compress(e.data, len, packed.data() + e.packed_at, max_out);
                const size_t end = (size + sectorsize - 1u) & ~static_cast<size_t>(sectorsize - 1u);
                if (size && end <= max_out) {
                    __builtin_memset(packed.data() + e.packed_at + size, 0, end - size);
                    e.data = nullptr;
                    e.disk_len = end;
                    e.compression = algo;
                    (void)packed.resize(e.packed_at + end);
                } else {
                    (void)packed.resize(e.packed_at);
                }
            }
            NewExtent* const last = out.empty() ? nullptr : &out.back();
            if (last && last->data && e.data) last->file_len += len, last->disk_len += len;
            else if (!out.push(e)) return false;
        }
        for (NewExtent& e : out) if (!e.data) e.data = packed.data() + e.packed_at;
        return true;
    }

    // CoW file write supporting inline small files and sectorsize-aligned regular CoW extents.
    bool write_file(BtrfsInode& ino, uint64_t file_off, const uint8_t* src, size_t len, size_t* written_out) {
        *written_out = 0;
        TreeRoot& tree = tree_of(ino);
        if (!can_change(ino) || !make_room() || ino.is_dir) return false;
        if (len == 0) return true;

        const uint64_t end_off = file_off + len;
        const uint64_t new_size = (end_off > ino.size) ? end_off : ino.size;

        // Fast path: small file fitting cleanly in an inline extent (<= kMaxInlineBytes, no regular extents).
        if (new_size <= kMaxInlineBytes) {
            usr::Vec<OldExtent> exts;
            collect_extents(tree, ino.ino, exts);
            bool has_reg = false;
            for (size_t i = 0; i < exts.size(); ++i) {
                if (exts[i].type != kExtentInline) has_reg = true;
            }
            if (!has_reg) {
                usr::Vec<uint8_t> item;
                if (!item.resize(kExtentInlineOffset + static_cast<size_t>(new_size))) return false;
                __builtin_memset(item.data(), 0, item.size());
                if (ino.size > 0) {
                    size_t got = 0;
                    if (!read_file(ino, 0, item.data() + kExtentInlineOffset, static_cast<size_t>(ino.size), &got)) {
                        return false;
                    }
                }
                __builtin_memcpy(item.data() + kExtentInlineOffset + file_off, src, len);
                wr_le64(item.data() + 0x00, generation);
                wr_le64(item.data() + 0x08, new_size);
                item[kExtentType] = kExtentInline;
                if (!change_item(tree, BtrfsKey{ino.ino, kKeyExtentData, 0}, item.data(), static_cast<uint32_t>(item.size()))) {
                    return false;
                }
                ino.size = new_size;
                ino.nbytes = new_size;
                ino.mtime_sec = ino.ctime_sec = now_sec();
                ++ino.sequence;
                if (!write_inode_item(ino)) return false;
                *written_out = len;
                return true;
            }
        }

        // Prepare a CoW sectorsize-aligned extent covering [aligned_start, aligned_end).
        const uint64_t mask = static_cast<uint64_t>(sectorsize - 1u);
        const uint64_t aligned_start = file_off & ~mask;
        const uint64_t aligned_end = (end_off + mask) & ~mask;
        const uint64_t ext_len = aligned_end - aligned_start;

        usr::Vec<uint8_t> wbuf, page;
        if (!wbuf.resize(static_cast<size_t>(ext_len))) return false;

        // Preserve untouched head/tail bytes of partial edge sectors.
        size_t got = 0;
        if (file_off > aligned_start && aligned_start < ino.size) {
            if (!read_file(ino, aligned_start, wbuf.data(), sectorsize, &got)) return false;
        }
        if (end_off < aligned_end && aligned_end - sectorsize < ino.size) {
            const uint64_t tail_sec = aligned_end - sectorsize;
            if (tail_sec != aligned_start || file_off == aligned_start) {
                if (!read_file(ino, tail_sec, wbuf.data() + (tail_sec - aligned_start), sectorsize, &got)) return false;
            }
        }
        __builtin_memcpy(wbuf.data() + (file_off - aligned_start), src, len);

        // An inline extent becomes a regular one, if this write leaves some of it.
        usr::Vec<OldExtent> exts;
        collect_extents(tree, ino.ino, exts);
        if (exts.failed()) return false;
        const bool was_inline = !exts.empty() && exts[0].type == kExtentInline;
        const bool keep_inline = was_inline && aligned_start > 0 && ino.size > 0;
        if (keep_inline && (!page.resize(sectorsize) || !read_file(ino, 0, page.data(), sectorsize, &got))) return false;

        usr::Vec<NewExtent> added;
        usr::Vec<uint8_t> packed;
        if (!divide_data(ino, aligned_start, wbuf, added, packed)) return false;

        // Space and data come first: a failure here changes nothing.
        uint64_t page_logical = 0;
        bool has_space = !keep_inline || alloc_data(sectorsize, &page_logical);
        for (NewExtent& e : added) has_space = has_space && alloc_data(e.disk_len, &e.logical);
        bool written = has_space && (!keep_inline || write_logical(page_logical, page.data(), sectorsize));
        for (const NewExtent& e : added) written = written && write_logical(e.logical, e.data, static_cast<size_t>(e.disk_len));
        if (!written) {
            for (const NewExtent& e : added) if (e.logical != 0) remove_used_range(e.logical);
            if (page_logical != 0) remove_used_range(page_logical);
            // Free space can be in smaller pieces: write less.
            const uint64_t half = aligned_start + ((ext_len / 2u + mask) & ~mask);
            return !read_only && !has_space && ext_len > sectorsize && write_file(ino, file_off, src, static_cast<size_t>(half - file_off), written_out);
        }

        const bool sums = (ino.flags & kInodeNoDataSum) == 0;
        if (was_inline && !drop_extent(tree, ino.ino, exts[0])) return false;
        if (keep_inline && (!record_data_extent_alloc(tree, page_logical, sectorsize, ino.ino, 0, sums ? page.data() : nullptr) ||
                            !write_reg_extent_item(tree, ino.ino, 0, page_logical, sectorsize, sectorsize))) return false;
        for (const NewExtent& e : added) {
            if (e.compression == kCompressionLzo) add_incompat(kIncompatCompressLzo);
            else if (e.compression == kCompressionZstd) add_incompat(kIncompatCompressZstd);
            if (!record_data_extent_alloc(tree, e.logical, e.disk_len, ino.ino, e.file_off, sums ? e.data : nullptr)) return false;
        }

        if (was_inline) exts[0].file_len = 0; // done
        if (!punch_extents(tree, ino.ino, exts, aligned_start, aligned_end)) return false;

        for (const NewExtent& e : added) {
            if (!write_reg_extent_item(tree, ino.ino, e.file_off, e.logical, e.disk_len, e.file_len, e.compression)) return false;
        }
        collect_extents(tree, ino.ino, exts);
        if (aligned_start > ino.size) {
            usr::Vec<OldExtent> before;
            for (const OldExtent& e : exts) {
                if (e.file_off < aligned_start) (void)before.push(e);
            }
            if (!fill_hole(tree, ino.ino, before, (ino.size + mask) & ~mask, aligned_start)) return false;
        }

        ino.size = new_size;
        ino.nbytes = bytes_of(exts);
        ino.mtime_sec = ino.ctime_sec = now_sec();
        ++ino.sequence;
        if (!write_inode_item(ino)) return false;

        *written_out = len;
        return true;
    }

    bool unlink_entry(const char* rel, size_t rlen) {
        BtrfsInode parent{};
        const char* leaf = nullptr;
        size_t llen = 0;
        return resolve_parent(rel, rlen, &parent, &leaf, &llen) && unlink_in(parent, leaf, llen);
    }

    // Removes an inode with all it has: extents, attributes and its orphan item.
    bool drop_inode(TreeRoot& tree, uint64_t ino) {
        usr::Vec<OldExtent> exts;
        collect_extents(tree, ino, exts);
        for (const OldExtent& e : exts) {
            if (!drop_extent(tree, ino, e)) return false;
        }
        usr::Vec<BtrfsKey> keys;
        if (exts.failed() || !btree_scan(tree.bytenr, BtrfsKey{ino, 0, 0}, BtrfsKey{ino, 255u, ~0ULL}, [&](const BtrfsKey& k, const uint8_t*, size_t) {
                (void)keys.push(k);
                return true;
            }) || keys.failed()) return abort_changes("unreadable inode");
        for (const BtrfsKey& k : keys) {
            if (!remove_item(tree, k)) return false;
        }
        (void)remove_item(tree, BtrfsKey{kOrphanObjectId, kKeyOrphanItem, ino});
        return !aborted;
    }

    // After the last close of a file: one without a name goes.
    bool closed(const BtrfsInode& file) {
        BtrfsInode n = file;
        return !can_change(n) || !read_again(n) || n.nlink != 0 || n.is_dir || drop_inode(tree_of(n), n.ino);
    }

    // Those that were open when the volume was unmounted
    bool drop_orphans(TreeRoot& tree) {
        usr::Vec<uint64_t> inodes;
        if (!btree_scan(tree.bytenr, BtrfsKey{kOrphanObjectId, kKeyOrphanItem, 0}, BtrfsKey{kOrphanObjectId, kKeyOrphanItem, ~0ULL},
                        [&](const BtrfsKey& k, const uint8_t*, size_t) {
                            (void)inodes.push(k.offset);
                            return true;
                        })) return false;
        for (const uint64_t ino : inodes) {
            BtrfsInode n{};
            if (!make_room_to_remove(tree)) return true; // the next mount can have space
            if (read_inode(tree, ino, &n) && n.nlink != 0 ? !remove_item(tree, BtrfsKey{kOrphanObjectId, kKeyOrphanItem, ino}) : !drop_inode(tree, ino)) return false;
        }
        return true;
    }

    bool unlink_in(const BtrfsInode& parent, const char* leaf, size_t llen) {
        TreeRoot& tree = tree_of(parent);
        if (!can_change(parent) || !make_room_to_remove(tree)) return false;
        DirEntry entry{};
        BtrfsInode child{};
        if (!lookup(parent, leaf, llen, &child, &entry)) return false;
        if (child.is_dir && !dir_is_empty(child)) return false;
        if (entry.is_subvol) return child.ino == kEmptySubvolIno ? remove_dir_items(tree, parent.ino, leaf, llen, entry.index) : delete_subvol(parent, leaf, llen);

        if (!remove_dir_entry(tree, parent.ino, child.ino, leaf, llen, entry.index)) return false;
        const bool keep = child.nlink > 1u || (!child.is_dir && io.is_open && io.is_open(io.ctx, child.root, child.ino));
        if (!keep) return drop_inode(tree, child.ino);
        --child.nlink;
        child.ctime_sec = now_sec();
        ++child.sequence;
        return write_inode_item(child) &&
               (child.nlink > 0u || change_item(tree, BtrfsKey{kOrphanObjectId, kKeyOrphanItem, child.ino}, &kNoData, 0));
    }

    // Another name for a file, in a directory of the same subvolume. False with the volume as it was if the inode cannot have it.
    bool link_in(BtrfsInode& file, const BtrfsInode& dir, const char* name, size_t nlen) {
        TreeRoot& tree = tree_of(file);
        if (!can_change(file) || file.root != dir.root || file.is_dir || nlen == 0 || nlen > 255u || !make_room() || !can_link(file, dir, name, nlen)) return false;
        DirEntry there{};
        if (dir_lookup(tree, dir.ino, name, nlen, &there)) return false;
        if (!add_dir_entry(tree, dir.ino, file.ino, file.is_symlink ? kFtSymlink : kFtRegFile, name, nlen)) return false;
        ++file.nlink;
        file.ctime_sec = now_sec();
        file.ctime_nsec = 0;
        ++file.sequence;
        return write_inode_item(file);
    }

    bool can_link(const BtrfsInode& file, const BtrfsInode& dir, const char* name, size_t nlen) {
        BtrfsKey key{};
        usr::Vec<uint8_t> refs;
        return file.nlink != 0 && file.nlink < kMostLinks && place_inode_ref(tree_of(file), file.ino, dir.ino, name, nlen, &key, refs);
    }

    bool rename_entry(const char* src, size_t slen, const char* dst, size_t dlen) {
        BtrfsInode sp{}, dp{};
        const char *sleaf = nullptr, *dleaf = nullptr;
        size_t sllen = 0, dllen = 0;
        return resolve_parent(src, slen, &sp, &sleaf, &sllen) && resolve_parent(dst, dlen, &dp, &dleaf, &dllen) &&
               rename_in(sp, sleaf, sllen, dp, dleaf, dllen);
    }

    bool rename_in(const BtrfsInode& sp, const char* sleaf, size_t sllen, const BtrfsInode& dp, const char* dleaf, size_t dllen) {
        TreeRoot& tree = tree_of(sp);
        if (!can_change(sp) || !can_change(dp) || !make_room()) return false;
        DirEntry entry{}, there{};
        BtrfsInode sent{};
        if (!lookup(sp, sleaf, sllen, &sent, &entry) || sent.ino == kEmptySubvolIno || (sp.root != dp.root && !entry.is_subvol)) return false;
        const bool same_dir = sp.root == dp.root && sp.ino == dp.ino;
        if (same_dir && sllen == dllen && __builtin_memcmp(sleaf, dleaf, sllen) == 0) return true;

        BtrfsKey ref_key{};
        usr::Vec<uint8_t> refs;
        if (!entry.is_subvol && !place_inode_ref(tree, sent.ino, dp.ino, dleaf, dllen, &ref_key, refs)) return false;

        // If destination exists, remove it first (must be file or empty dir).
        if (dir_lookup(tree_of(dp), dp.ino, dleaf, dllen, &there)) {
            if (sp.root == dp.root && there.id == entry.id && there.is_subvol == entry.is_subvol) return true;
            if (!unlink_in(dp, dleaf, dllen)) return false;
        }
        if (entry.is_subvol) return unlink_subvol(sp, sleaf, sllen, entry) && link_subvol(dp, dleaf, dllen, entry.id);

        const uint8_t ft = sent.is_dir ? kFtDir : (sent.is_symlink ? kFtSymlink : kFtRegFile);
        if (!remove_dir_entry(tree, sp.ino, sent.ino, sleaf, sllen, entry.index)) return false;
        if (!add_dir_entry(tree, dp.ino, sent.ino, ft, dleaf, dllen)) return false;
        sent.ctime_sec = now_sec();
        ++sent.sequence;
        return write_inode_item(sent);
    }

    // --- Subvolumes and Snapshots, in subvolume.h ---

    bool link_subvol(const BtrfsInode& dir, const char* name, size_t nlen, uint64_t id);
    bool unlink_subvol(const BtrfsInode& dir, const char* name, size_t nlen, const DirEntry& entry);
    bool change_uuid(const uint8_t* uuid, uint8_t type, uint64_t id, bool more);
    bool create_subvol(const BtrfsInode& dir, const char* name, size_t nlen, uint32_t mode, uint32_t uid, uint32_t gid);
    bool create_snapshot(uint64_t source, const BtrfsInode& dir, const char* name, size_t nlen, bool is_read_only);
    bool has_subvols(uint64_t id);
    uint64_t default_subvol_id();
    bool is_default_subvol(uint64_t id);
    bool set_default_subvol(uint64_t id);
    bool resolve_subvol_path(const char* path, uint64_t* id_out);
    bool select_mount_subvol(const MountOpts& opts, uint64_t* id_out);
    bool delete_subvol(const BtrfsInode& dir, const char* name, size_t nlen);
    bool convert_nodes(const TreeRoot& tree, uint64_t at, uint8_t level, uint32_t& left);
    TreeRoot* dead_subvol();
    bool subvol_path(uint64_t id, usr::Vec<char>& out);
    bool resume_drop(TreeRoot& tree);
    bool drop_last(TreeRoot& tree, uint32_t& left);
    bool drop_some(uint32_t left);

    // --- Compression, in compression.h ---

    static BtrfsKey compression_key(uint64_t ino);
    static uint8_t parse_compression(const char* value, size_t len);
    uint8_t inode_compression(const BtrfsInode& n);
    bool read_compression(const BtrfsInode& n, usr::Vec<char>& value);
    bool write_compression(const BtrfsInode& n, const char* value, size_t len);
    bool set_compression(BtrfsInode& n, const char* value, size_t len);
    bool inherit_compression(const BtrfsInode& dir, const BtrfsInode& n);

    // --- Log Tree, in log_replay.h ---

    bool reserve_log_nodes(uint64_t at, uint8_t level, bool allow_sublog = true);
    bool reserve_log();
    bool replay_log();

    // --- Mount / Probe ---

    static bool decode_root(uint64_t id, const uint8_t* data, size_t size, TreeRoot* out) {
        if (size < kRootItemMinSize || rd_le64(data + kRootBytenr) == 0) return false;
        *out = TreeRoot{};
        out->objectid = id;
        out->bytenr = rd_le64(data + kRootBytenr);
        out->level = data[kRootLevel];
        out->generation = rd_le64(data + kRootGeneration);
        out->bytes_used = rd_le64(data + kRootBytesUsed);
        if (rd_le64(data + kRootDirid) != 0) out->dirid = rd_le64(data + kRootDirid);
        out->last_snapshot = rd_le64(data + kRootLastSnapshot);
        out->flags = rd_le64(data + kRootFlags);
        out->refs = rd_le32(data + kRootRefs);
        out->drop_progress = read_key(data + kRootDropProgress);
        out->drop_level = data[kRootDropLevel];
        return true;
    }

    bool load_tree_root(uint64_t objid, TreeRoot& out) {
        bool found = false;
        return btree_scan(root_tree.bytenr, BtrfsKey{objid, kKeyRootItem, 0}, BtrfsKey{objid, kKeyRootItem, ~0ULL}, [&](const BtrfsKey&, const uint8_t* data, size_t size) {
            TreeRoot t{};
            if (decode_root(objid, data, size, &t) && (!found || t.generation >= out.generation)) out = t, found = true;
            return true;
        }) && found;
    }

    bool load_subvols() {
        return btree_scan(root_tree.bytenr, BtrfsKey{kFsTreeObjectId, kKeyRootItem, 0}, BtrfsKey{kLastFreeObjectId, kKeyRootItem, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
            TreeRoot t{};
            if (k.type != kKeyRootItem || !TreeRoot::is_subvol(k.objectid) || !decode_root(k.objectid, data, size, &t)) return true;
            if (subvols.empty() || subvols.back().objectid != k.objectid) (void)subvols.push(t);
            else if (t.generation >= subvols.back().generation) subvols.back() = t;
            return true;
        }) && !subvols.failed() && !subvols.empty() && subvols[0].objectid == kFsTreeObjectId;
    }

    // Collects the space in use. Returns why the volume cannot be written.
    const char* index_extents() {
        const TreeRoot* const fixed[] = {&root_tree, &extent_root, &csum_root, &chunk_tree, &dev_root, &block_group_root, &free_space_root, &uuid_root};
        usr::Vec<uint64_t> roots; // their nodes, sorted
        bool too_high = false;
        auto add_root = [&](const TreeRoot& t) {
            if (t.bytenr != 0) (void)roots.push(t.bytenr);
            too_high = too_high || t.level >= kMaxTreeLevel;
        };
        for (const TreeRoot* t : fixed) add_root(*t);
        for (const TreeRoot& t : subvols) add_root(t);
        if (too_high) return "btrfs: tree too high; mounting read-only";
        usr::sort(roots, [](uint64_t a, uint64_t b) { return a < b; });
        size_t known = 0;
        bool stored = !roots.failed();
        const bool read = extent_root.bytenr != 0 &&
            btree_scan(extent_root.bytenr, BtrfsKey{0, 0, 0}, BtrfsKey{~0ULL, 255u, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
                if ((k.type != kKeyExtentItem && k.type != kKeyMetadataItem) || size < kExtentItemHeaderSize) return true;
                stored = stored && add_used_range(k.objectid, k.type == kKeyExtentItem ? k.offset : nodesize);
                if ((rd_le64(data + kExtentItemFlags) & kExtentFlagTreeBlock) != 0 && known < roots.size() && roots[known] == k.objectid) ++known;
                return true;
            });
        if (!read) return "btrfs: unreadable extent tree; mounting read-only";
        if (known != roots.size()) return "btrfs: tree blocks missing in the extent tree, see btrfs check; mounting read-only";
        if (!reserve_log()) return "btrfs: unreadable log tree; mounting read-only";
        if (!stored || !reserve_superblocks()) return "btrfs: no memory; mounting read-only";
        if (free_space_root.bytenr != 0) {
            const bool scanned = btree_scan(free_space_root.bytenr, BtrfsKey{0, 0, 0}, BtrfsKey{~0ULL, 255u, ~0ULL}, [&](const BtrfsKey& k, const uint8_t* data, size_t size) {
                ChunkEntry* const c = k.type == kKeyFreeSpaceInfo && size >= 8u ? find_chunk(k.objectid) : nullptr;
                if (!c || c->logical != k.objectid || c->length != k.offset) return true;
                c->free_extents = rd_le32(data);
                c->free_bitmaps = (rd_le32(data + 4) & kFreeSpaceBitmaps) != 0;
                c->free_known = true;
                return true;
            });
            for (const ChunkEntry& c : chunks) {
                if (!scanned || !c.free_known) return "btrfs: incomplete free space tree; mounting read-only";
            }
        }
        for (const ChunkEntry& c : chunks) {
            if (!can_allocate(c, kBgMetadata)) continue;
            metadata_free += free_length(c);
        }
        return nullptr;
    }

    bool mount_committed(const char* why) {
        if (!aborted) (void)abort_changes(why);
        return mounted;
    }

    bool probe_and_mount(bool want_rw, MountOpts opts = {}) {
        nodes.invalidate_all();
        chunks.clear();
        stripes.clear();
        used_extents.clear();
        deferred_frees.clear();
        block_changes.clear();
        metadata_free = 0;
        unpacked_at = 0;
        subvols.clear();
        convert_from = BtrfsKey{};
        replaying = false;
        root_tree = uuid_root = extent_root = csum_root = chunk_tree = dev_root = block_group_root = free_space_root = TreeRoot{};
        full_types = 0;
        mounted = false;
        aborted = false;
        read_only = true;
        dirty = false;

        if (!read_phys(kSuperblockOffset, sb_raw, sizeof(sb_raw))) return false;
        if (rd_le64(sb_raw + kSuperMagicAt) != kSuperMagic) return false;

        __builtin_memcpy(fsid, sb_raw + kSuperFsid, 16);
        generation = rd_le64(sb_raw + kSuperGeneration);
        root_tree.bytenr = rd_le64(sb_raw + kSuperRoot);
        chunk_tree.bytenr = rd_le64(sb_raw + kSuperChunkRoot);
        total_bytes = rd_le64(sb_raw + kSuperTotalBytes);
        bytes_used = rd_le64(sb_raw + kSuperBytesUsed);
        root_dir_objectid = rd_le64(sb_raw + kSuperRootDir);
        const uint64_t num_devices = rd_le64(sb_raw + kSuperDevices);
        if (num_devices > 1u) {
            log_msg("btrfs: native multi-device pools are not supported (use LVM2)");
            return false;
        }
        sectorsize = rd_le32(sb_raw + kSuperSectorSize);
        nodesize = rd_le32(sb_raw + kSuperNodeSize);
        const uint32_t sys_chunk_array_size = rd_le32(sb_raw + kSuperSysArraySize);
        compat_ro_flags = rd_le64(sb_raw + kSuperCompatRo);
        incompat_flags = rd_le64(sb_raw + kSuperIncompat);
        csum_type = rd_le16(sb_raw + kSuperCsumType);
        root_tree.objectid = kRootTreeObjectId;
        root_tree.level = sb_raw[kSuperRootLevel];
        chunk_tree.objectid = kChunkTreeObjectId;
        chunk_tree.level = sb_raw[kSuperChunkLevel];
        skinny_metadata = (incompat_flags & kIncompatSkinnyMetadata) != 0;

        if (sectorsize < 512u || sectorsize > 65536u || (sectorsize & (sectorsize - 1u)) != 0u) return false;
        if (nodesize < 4096u || nodesize > 65536u || (nodesize & (nodesize - 1u)) != 0u) return false;
        if (sys_chunk_array_size == 0 || sys_chunk_array_size > kSysChunkArrayMax) return false;

        if (!init_cache()) return false;
        if (!level_buf.resize(kMaxTreeLevel * nodesize)) return false;
        if (want_rw && (!path_buf.resize(kMaxTreeLevel * nodesize) || !node_buf.resize(nodesize))) return false;

        // Bootstrap logical-to-physical mappings from superblock sys_chunk_array.
        const uint8_t* arr = sb_raw + kSysChunkArrayOff;
        size_t pos = 0;
        while (pos + kKeySize + kChunkHeaderSize <= sys_chunk_array_size) {
            const BtrfsKey k = read_key(arr + pos);
            pos += kKeySize;
            const uint16_t num_stripes = rd_le16(arr + pos + 0x2C);
            const size_t chunk_sz = kChunkHeaderSize + static_cast<size_t>(num_stripes) * kStripeSize;
            if (num_stripes == 0 || pos + chunk_sz > sys_chunk_array_size) break;
            if (k.type == kKeyChunkItem) {
                if (!add_chunk(k.offset, arr + pos, chunk_sz)) return false;
            }
            pos += chunk_sz;
        }
        if (chunks.empty()) return false;

        // Read chunk tree header to capture chunk_tree_uuid for CoW node headers.
        {
            uint8_t* croot = level_buf.data();
            if (!read_node(chunk_tree.bytenr, croot)) return false;
            __builtin_memcpy(chunk_tree_uuid, croot + kNodeChunkUuid, 16);
        }

        // Walk Chunk Tree to load all CHUNK_ITEMs.
        if (!btree_scan(chunk_tree.bytenr, BtrfsKey{0, 0, 0}, BtrfsKey{~0ULL, 255u, ~0ULL},
                        [&](const BtrfsKey& k, const uint8_t* data, size_t sz) -> bool {
                            if (k.type == kKeyChunkItem) (void)add_chunk(k.offset, data, sz);
                            return true;
                        })) {
            return false;
        }

        if (!load_subvols()) return false;
        (void)load_tree_root(kExtentTreeObjectId, extent_root);
        (void)load_tree_root(kCsumTreeObjectId, csum_root);
        (void)load_tree_root(kDevTreeObjectId, dev_root);
        if ((compat_ro_flags & kCompatRoBlockGroupTree) != 0) (void)load_tree_root(kBlockGroupTreeObjectId, block_group_root);
        if ((compat_ro_flags & kCompatRoFreeSpaceTree) != 0) (void)load_tree_root(kFreeSpaceTreeObjectId, free_space_root);

        (void)load_tree_root(kUuidTreeObjectId, uuid_root);

        uint64_t target_subvol = kFsTreeObjectId;
        if (!select_mount_subvol(opts, &target_subvol)) {
            log_msg("btrfs: requested subvolume not found");
            return false;
        }
        mounted_subvol = target_subvol;
        const TreeRoot& mtree = tree_of(mounted_subvol);
        if (!read_inode(mtree, mtree.dirid, &root_inode)) {
            root_inode = BtrfsInode{};
            root_inode.ino = mtree.dirid;
            root_inode.root = mounted_subvol;
            root_inode.mode = 0040755u;
            root_inode.nlink = 1u;
            root_inode.is_dir = true;
        }

        // Determine if RW mount is safe.
        bool can_rw = want_rw && io.write_phys != nullptr;
        if (can_rw) {
            if (!csum_supported(csum_type)) {
                log_msg("btrfs: unsupported csum_type for write; mounting read-only");
                can_rw = false;
            } else if (!verify_csum(csum_type, sb_raw, kSuperblockSize)) {
                log_msg("btrfs: superblock checksum mismatch; mounting read-only");
                can_rw = false;
            } else if ((compat_ro_flags & ~(kCompatRoFreeSpaceTree | kCompatRoFreeSpaceValid | kCompatRoBlockGroupTree)) != 0) {
                log_msg("btrfs: compat_ro feature that is only read; mounting read-only");
                can_rw = false;
            } else if (((compat_ro_flags & kCompatRoFreeSpaceTree) != 0) != (free_space_root.bytenr != 0) ||
                       ((compat_ro_flags & kCompatRoFreeSpaceTree) != 0) != ((compat_ro_flags & kCompatRoFreeSpaceValid) != 0) ||
                       ((compat_ro_flags & kCompatRoBlockGroupTree) != 0) != (block_group_root.bytenr != 0)) {
                log_msg("btrfs: free space tree or block group tree not valid; mounting read-only");
                can_rw = false;
            } else if ((incompat_flags & ~kIncompatWritable) != 0) {
                log_msg("btrfs: feature that is only read; mounting read-only");
                can_rw = false;
            }
        } else if (rd_le64(sb_raw + kSuperLogRoot) != 0) {
            log_msg("btrfs: mounted read-only without the changes in the log tree");
        }

        if (can_rw) {
            const char* const trouble = index_extents();
            if (trouble) {
                log_msg(trouble);
                can_rw = false;
                used_extents.reset();
            }
        }

        if (can_rw) {
            ++generation; // next transaction generation
            read_only = false;
            if (rd_le64(sb_raw + kSuperLogRoot) != 0) return replay_log() ? probe_and_mount(true, opts) : mount_committed("cannot replay the log tree");
            for (size_t i = 0; i < subvols.size(); ++i) {
                TreeRoot& tree = subvols[i];
                if (tree.refs == 0 ? !resume_drop(tree) : !drop_orphans(tree))
                    return mount_committed("cannot remove the orphans");
            }
        }

        mounted = true;
        return true;
    }
};

} // namespace btrfs

#include "compression.h"
#include "log_replay.h"
#include "subvolume.h"
