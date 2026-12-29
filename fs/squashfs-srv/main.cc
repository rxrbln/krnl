// SquashFS v4 read-only filesystem server
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "common/decompress.h"
#include "common/fs_space.h"
#include "common/blk_link.h"
#include "common/mount_args.h"
#include "common/open_files.h"
#include "common/path_walk.h"
#include "common/ring_client.h"
#include "common/vec.h"

namespace {

using abi::rd_le16;
using abi::rd_le32;
using abi::rd_le64;

constexpr uint32_t kSqfsMagic            = 0x73717368u; // "hsqs"
constexpr uint16_t kSqfsCompGzip         = 1u;
constexpr uint16_t kSqfsCompLzo          = 3u;
constexpr uint16_t kSqfsCompLz4          = 5u;
constexpr uint16_t kSqfsCompZstd         = 6u;
constexpr uint32_t kSqfsMetaBlockSize    = 8192u;
constexpr uint16_t kSqfsMetaUncompressed = 0x8000u;
constexpr uint32_t kSqfsDataUncompressed = 0x01000000u;
constexpr uint32_t kSqfsDataSizeMask     = 0x00FFFFFFu;
constexpr uint32_t kSqfsNoFragment       = 0xFFFFFFFFu;
constexpr uint64_t kSqfsInvalidTable     = 0xFFFFFFFFFFFFFFFFULL;

// Inode types
constexpr uint16_t kInodeBasicDir     = 1u;
constexpr uint16_t kInodeBasicFile    = 2u;
constexpr uint16_t kInodeBasicSymlink = 3u;
constexpr uint16_t kInodeExtDir       = 8u;
constexpr uint16_t kInodeExtFile      = 9u;
constexpr uint16_t kInodeExtSymlink   = 10u;

using usr::map_client_shm;

bool name_eq(const char* a, size_t alen, const char* b, size_t blen) {
    return usr::str_eq(a, alen, b, blen);
}

bool name_eq_cstr(const char* a, size_t alen, const char* b) {
    return name_eq(a, alen, b, usr::cstr_len(b));
}

// ---------------------------------------------------------------------------
// SquashFS v4 structures & filesystem driver
// ---------------------------------------------------------------------------

struct SqfsSuperblock {
    uint32_t inodes;
    uint32_t block_size;
    uint32_t fragments;
    uint16_t compression_id;
    uint16_t block_log;
    uint16_t flags;
    uint16_t major;
    uint16_t minor;
    uint64_t root_inode;
    uint64_t bytes_used;
    uint64_t inode_table_start;
    uint64_t directory_table_start;
    uint64_t fragment_table_start;
};

struct SqfsInode {
    uint64_t ref;
    uint32_t ino;
    uint16_t type;
    uint16_t mode;
    uint32_t uid, gid;
    uint32_t mtime, links;
    uint64_t size;

    // Directory fields
    uint32_t dir_block_index;
    uint16_t dir_block_offset;

    // Regular file fields
    uint64_t blocks_start;
    uint32_t frag_index;
    uint32_t frag_offset;
    uint32_t num_blocks;
    uint64_t block_sizes_blk_off;
    uint32_t block_sizes_byte_off;

    // Symlink fields
    uint64_t sym_blk_off;
    uint32_t sym_byte_off;

    bool is_dir() const { return type == kInodeBasicDir || type == kInodeExtDir; }
    bool is_file() const { return type == kInodeBasicFile || type == kInodeExtFile; }
    bool is_symlink() const { return type == kInodeBasicSymlink || type == kInodeExtSymlink; }
};

struct MetaCacheSlot {
    bool     valid;
    uint64_t disk_off;
    uint64_t next_disk_off;
    uint32_t decoded_len;
    uint32_t age;
    uint8_t  data[kSqfsMetaBlockSize];
};

struct SquashFs {
    abi::IoRing*   ring;
    int32_t        blk_fd;
    usr::BlkLink   link;
    uint32_t       shm_id;
    char*          shm_buf;
    SqfsSuperblock sb;
    SqfsInode      root_inode;
    usr::Vec<uint32_t> ids; // uids and gids, which inodes index
    bool           mounted;

    // 8-slot 2048-byte raw disk block cache inside 16 KiB SHM.
    static constexpr size_t   kDiskSlots    = 8u;
    static constexpr uint32_t kBulkOff      = static_cast<uint32_t>(kDiskSlots) * 2048u;
    static constexpr uint32_t kBulkBytes    = 65536u;
    static constexpr uint32_t kTotalShmSize = kBulkOff + kBulkBytes;
    uint64_t disk_lba[kDiskSlots];
    uint32_t disk_age[kDiskSlots];
    bool     disk_valid[kDiskSlots];
    uint32_t disk_clock;

    // 8-slot decoded 8 KiB metadata block LRU cache.
    static constexpr size_t kMetaSlots = 8u;
    MetaCacheSlot meta_cache[kMetaSlots];
    uint32_t      meta_clock;

    // 1-slot decoded data/fragment block cache.
    bool             data_valid;
    uint64_t         data_disk_off;
    uint32_t         data_disk_size;
    size_t           data_decoded_len;
    usr::Vec<uint8_t> data_buf;
    usr::Vec<uint8_t> scratch_buf;

    const uint8_t* read_disk_lba(uint64_t lba2k) {
        for (size_t i = 0; i < kDiskSlots; ++i) {
            if (disk_valid[i] && disk_lba[i] == lba2k) {
                disk_age[i] = ++disk_clock;
                return reinterpret_cast<const uint8_t*>(shm_buf) + i * 2048u;
            }
        }
        size_t victim = 0;
        uint32_t oldest = 0xFFFFFFFFu;
        for (size_t i = 0; i < kDiskSlots; ++i) {
            if (!disk_valid[i]) { victim = i; break; }
            if (disk_age[i] < oldest) { oldest = disk_age[i]; victim = i; }
        }
        abi::Sqe sq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(blk_fd),
                                    0, 2048u, 0, 300);
        sq.flags = abi::kSqeFlagShm;
        sq.aux[0] = shm_id;
        sq.offset = static_cast<uint32_t>(victim) * 2048u;
        sq.aux[1] = lba2k << 11;
        const int32_t r = link.io(sq, nullptr);
        if (r < 0) return nullptr;
        disk_valid[victim] = true;
        disk_lba[victim] = lba2k;
        disk_age[victim] = ++disk_clock;
        return reinterpret_cast<const uint8_t*>(shm_buf) + victim * 2048u;
    }

    bool read_disk_bytes(uint64_t offset, uint8_t* dst, size_t len) {
        if (len > 2048u && shm_buf) {
            size_t done = 0u;
            while (done < len) {
                const uint64_t cur = offset + done;
                const uint64_t sec_off = cur & ~511ULL;
                const size_t in_sec = static_cast<size_t>(cur & 511ULL);
                const size_t want = len - done;
                size_t read_len = (in_sec + want + 511u) & ~static_cast<size_t>(511u);
                if (read_len > kBulkBytes) read_len = kBulkBytes;
                const usr::BlkBatchReq req{false, kBulkOff, sec_off, static_cast<uint32_t>(read_len)};
                if (!link.batch(shm_id, nullptr, &req, 1u)) return false;
                size_t take = read_len - in_sec;
                if (take > want) take = want;
                __builtin_memcpy(dst + done, shm_buf + kBulkOff + in_sec, take);
                done += take;
            }
            return true;
        }
        size_t done = 0u;
        while (done < len) {
            const uint64_t cur = offset + done;
            const uint64_t lba = cur >> 11;
            const size_t boff = static_cast<size_t>(cur & 2047u);
            size_t chunk = 2048u - boff;
            if (chunk > len - done) chunk = len - done;
            const uint8_t* blk = read_disk_lba(lba);
            if (!blk) return false;
            __builtin_memcpy(dst + done, blk + boff, chunk);
            done += chunk;
        }
        return true;
    }

    bool decompress_payload(const uint8_t* src, size_t src_len, bool uncompressed,
                            uint8_t* dst, size_t dst_cap, size_t* out_len) {
        if (uncompressed) {
            if (src_len > dst_cap) return false;
            for (size_t i = 0; i < src_len; ++i) dst[i] = src[i];
            *out_len = src_len;
            return true;
        }
        if (sb.compression_id == kSqfsCompGzip) return usr::inflate_zlib(src, src_len, dst, dst_cap, out_len);
        if (sb.compression_id == kSqfsCompLzo)  return usr::decompress_lzo1x(src, src_len, dst, dst_cap, out_len);
        if (sb.compression_id == kSqfsCompLz4)  return usr::decompress_lz4_block(src, src_len, dst, dst_cap, out_len);
        if (sb.compression_id == kSqfsCompZstd) return usr::decompress_zstd(src, src_len, dst, dst_cap, out_len);
        return false;
    }

    const MetaCacheSlot* read_meta_block(uint64_t disk_off) {
        for (size_t i = 0; i < kMetaSlots; ++i) {
            if (meta_cache[i].valid && meta_cache[i].disk_off == disk_off) {
                meta_cache[i].age = ++meta_clock;
                return &meta_cache[i];
            }
        }
        uint8_t hdr_bytes[2];
        if (!read_disk_bytes(disk_off, hdr_bytes, 2u)) return nullptr;
        const uint16_t hdr = rd_le16(hdr_bytes);
        const bool uncompressed = (hdr & kSqfsMetaUncompressed) != 0u;
        const uint32_t dsize = hdr & 0x7FFFu;
        if (dsize == 0u || dsize > kSqfsMetaBlockSize) return nullptr;

        if (!scratch_buf.resize(dsize)) return nullptr;
        if (!read_disk_bytes(disk_off + 2u, scratch_buf.data(), dsize)) return nullptr;

        size_t victim = 0u;
        uint32_t oldest = 0xFFFFFFFFu;
        for (size_t i = 0; i < kMetaSlots; ++i) {
            if (!meta_cache[i].valid) { victim = i; break; }
            if (meta_cache[i].age < oldest) { oldest = meta_cache[i].age; victim = i; }
        }
        MetaCacheSlot& slot = meta_cache[victim];
        slot.valid = false;
        size_t decoded = 0u;
        if (!decompress_payload(scratch_buf.data(), dsize, uncompressed,
                                slot.data, kSqfsMetaBlockSize, &decoded) || decoded == 0u) {
            return nullptr;
        }
        slot.valid = true;
        slot.disk_off = disk_off;
        slot.next_disk_off = disk_off + 2u + dsize;
        slot.decoded_len = static_cast<uint32_t>(decoded);
        slot.age = ++meta_clock;
        return &slot;
    }

    bool read_meta_stream(uint64_t table_start, uint64_t* blk_off, uint32_t* byte_off,
                          uint8_t* dst, size_t len) {
        size_t done = 0u;
        while (done < len) {
            const MetaCacheSlot* m = read_meta_block(table_start + *blk_off);
            if (!m) return false;
            if (*byte_off >= m->decoded_len) {
                if (m->next_disk_off <= table_start + *blk_off) return false;
                *blk_off = m->next_disk_off - table_start;
                *byte_off -= m->decoded_len;
                continue;
            }
            size_t avail = m->decoded_len - *byte_off;
            size_t take = (len - done < avail) ? (len - done) : avail;
            for (size_t i = 0; i < take; ++i) dst[done + i] = m->data[*byte_off + i];
            *byte_off += static_cast<uint32_t>(take);
            done += take;
            if (*byte_off == m->decoded_len) {
                *blk_off = m->next_disk_off - table_start;
                *byte_off = 0u;
            }
        }
        return true;
    }

    bool read_inode(uint64_t ref, SqfsInode* out) {
        *out = SqfsInode{};
        out->ref = ref;
        uint64_t blk_off = ref >> 16;
        uint32_t byte_off = static_cast<uint32_t>(ref & 0xFFFFu);
        if (byte_off >= kSqfsMetaBlockSize) return false;

        uint8_t hdr[16];
        if (!read_meta_stream(sb.inode_table_start, &blk_off, &byte_off, hdr, sizeof(hdr))) {
            return false;
        }
        out->type = rd_le16(hdr + 0);
        out->mode = rd_le16(hdr + 2);
        out->mtime = rd_le32(hdr + 8);
        out->ino  = rd_le32(hdr + 12);
        out->links = 1u;
        const uint16_t uid = rd_le16(hdr + 4), gid = rd_le16(hdr + 6);
        if (uid >= ids.size() || gid >= ids.size()) return false;
        out->uid = ids[uid];
        out->gid = ids[gid];

        if (out->type == kInodeBasicDir) {
            uint8_t b[16];
            if (!read_meta_stream(sb.inode_table_start, &blk_off, &byte_off, b, sizeof(b))) return false;
            out->dir_block_index  = rd_le32(b + 0);
            out->links            = rd_le32(b + 4);
            out->size             = rd_le16(b + 8);
            out->dir_block_offset = rd_le16(b + 10);
            return true;
        }
        if (out->type == kInodeExtDir) {
            uint8_t b[24];
            if (!read_meta_stream(sb.inode_table_start, &blk_off, &byte_off, b, sizeof(b))) return false;
            out->links            = rd_le32(b + 0);
            out->size             = rd_le32(b + 4);
            out->dir_block_index  = rd_le32(b + 8);
            out->dir_block_offset = rd_le16(b + 18);
            return true;
        }
        if (out->type == kInodeBasicFile) {
            uint8_t b[16];
            if (!read_meta_stream(sb.inode_table_start, &blk_off, &byte_off, b, sizeof(b))) return false;
            out->blocks_start         = rd_le32(b + 0);
            out->frag_index           = rd_le32(b + 4);
            out->frag_offset          = rd_le32(b + 8);
            out->size                 = rd_le32(b + 12);
            out->block_sizes_blk_off  = blk_off;
            out->block_sizes_byte_off = byte_off;
            if (out->frag_index != kSqfsNoFragment && out->frag_offset > sb.block_size) return false;
            const uint64_t nblks = (out->frag_index == kSqfsNoFragment)
                ? ((out->size + sb.block_size - 1ULL) >> sb.block_log)
                : (out->size >> sb.block_log);
            if (nblks > 0x1000000ULL) return false;
            out->num_blocks = static_cast<uint32_t>(nblks);
            return true;
        }
        if (out->type == kInodeExtFile) {
            uint8_t b[40];
            if (!read_meta_stream(sb.inode_table_start, &blk_off, &byte_off, b, sizeof(b))) return false;
            out->blocks_start         = rd_le64(b + 0);
            out->size                 = rd_le64(b + 8);
            out->links                = rd_le32(b + 24);
            out->frag_index           = rd_le32(b + 28);
            out->frag_offset          = rd_le32(b + 32);
            out->block_sizes_blk_off  = blk_off;
            out->block_sizes_byte_off = byte_off;
            if (out->size > ~uint64_t{0} - sb.block_size) return false;
            if (out->frag_index != kSqfsNoFragment && out->frag_offset > sb.block_size) return false;
            const uint64_t nblks = (out->frag_index == kSqfsNoFragment)
                ? ((out->size + sb.block_size - 1ULL) >> sb.block_log)
                : (out->size >> sb.block_log);
            if (nblks > 0x1000000ULL) return false;
            out->num_blocks = static_cast<uint32_t>(nblks);
            return true;
        }
        if (out->type == kInodeBasicSymlink || out->type == kInodeExtSymlink) {
            uint8_t b[8];
            if (!read_meta_stream(sb.inode_table_start, &blk_off, &byte_off, b, sizeof(b))) return false;
            out->links        = rd_le32(b + 0);
            out->size         = rd_le32(b + 4);
            out->sym_blk_off  = blk_off;
            out->sym_byte_off = byte_off;
            return true;
        }
        return true;
    }

    bool probe_and_mount(int32_t fd) {
        blk_fd = fd;
        for (size_t i = 0; i < kDiskSlots; ++i) disk_valid[i] = false;
        for (size_t i = 0; i < kMetaSlots; ++i) meta_cache[i].valid = false;
        data_valid = false;

        uint8_t raw[96];
        if (!read_disk_bytes(0u, raw, sizeof(raw))) return false;
        if (rd_le32(raw + 0) != kSqfsMagic) return false;

        sb.inodes                = rd_le32(raw + 4);
        sb.block_size            = rd_le32(raw + 12);
        sb.fragments             = rd_le32(raw + 16);
        sb.compression_id        = rd_le16(raw + 20);
        sb.block_log             = rd_le16(raw + 22);
        sb.flags                 = rd_le16(raw + 24);
        sb.major                 = rd_le16(raw + 28);
        sb.minor                 = rd_le16(raw + 30);
        sb.root_inode            = rd_le64(raw + 32);
        sb.bytes_used            = rd_le64(raw + 40);
        sb.inode_table_start     = rd_le64(raw + 64);
        sb.directory_table_start = rd_le64(raw + 72);
        sb.fragment_table_start  = rd_le64(raw + 80);

        if (sb.major != 4u || sb.minor != 0u) return false;
        if (sb.block_log < 12u || sb.block_log > 20u) return false;
        if ((1u << sb.block_log) != sb.block_size) return false;
        if (!data_buf.resize(sb.block_size)) return false;

        // The table is in metadata blocks, whose positions are at id_table_start.
        const uint16_t count = rd_le16(raw + 26);
        const uint64_t id_table_start = rd_le64(raw + 48);
        if (!ids.resize(count)) return false;
        for (uint32_t i = 0; i < count; i += kSqfsMetaBlockSize / 4u) {
            const uint32_t n = count - i < kSqfsMetaBlockSize / 4u ? count - i : kSqfsMetaBlockSize / 4u;
            uint8_t pos[8];
            uint64_t blk_off = 0;
            uint32_t byte_off = 0;
            if (!read_disk_bytes(id_table_start + i / (kSqfsMetaBlockSize / 4u) * 8u, pos, sizeof(pos)) ||
                !read_meta_stream(rd_le64(pos), &blk_off, &byte_off, reinterpret_cast<uint8_t*>(&ids[i]), n * 4u)) return false;
            for (uint32_t k = i; k < i + n; ++k) ids[k] = rd_le32(reinterpret_cast<const uint8_t*>(&ids[k]));
        }

        if (!read_inode(sb.root_inode, &root_inode) || !root_inode.is_dir()) return false;
        mounted = true;
        return true;
    }

    bool dir_lookup(const SqfsInode& dir, const char* name, size_t nlen, SqfsInode* out) {
        if (!dir.is_dir() || dir.size < 3u) return false;
        const size_t dir_bytes = static_cast<size_t>(dir.size - 3u);
        uint64_t blk_off = dir.dir_block_index;
        uint32_t byte_off = dir.dir_block_offset;
        size_t consumed = 0u;

        while (consumed < dir_bytes) {
            if (consumed + 12u > dir_bytes) return false;
            uint8_t dh[12];
            if (!read_meta_stream(sb.directory_table_start, &blk_off, &byte_off, dh, sizeof(dh))) {
                return false;
            }
            consumed += 12u;
            const uint32_t count = rd_le32(dh + 0) + 1u;
            const uint32_t start_block = rd_le32(dh + 4);
            if (count > 256u) return false;

            for (uint32_t i = 0u; i < count && consumed < dir_bytes; ++i) {
                if (consumed + 8u > dir_bytes) return false;
                uint8_t de[8];
                if (!read_meta_stream(sb.directory_table_start, &blk_off, &byte_off, de, sizeof(de))) {
                    return false;
                }
                consumed += 8u;
                const uint16_t off = rd_le16(de + 0);
                const size_t elen = static_cast<size_t>(rd_le16(de + 6)) + 1u;
                if (elen > 256u || consumed + elen > dir_bytes) return false;
                char ename[256];
                if (!read_meta_stream(sb.directory_table_start, &blk_off, &byte_off,
                                      reinterpret_cast<uint8_t*>(ename), elen)) {
                    return false;
                }
                consumed += elen;
                if (name_eq(ename, elen, name, nlen)) {
                    const uint64_t child_ref = (static_cast<uint64_t>(start_block) << 16) | off;
                    return read_inode(child_ref, out);
                }
            }
        }
        return false;
    }

    // What usr::walk() asks
    const SqfsInode& root() const { return root_inode; }
    static bool same(const SqfsInode& a, const SqfsInode& b) { return a.ino == b.ino; }
    static bool is_dir(const SqfsInode& n) { return n.is_dir(); }
    static usr::Owner owner(const SqfsInode& n) { return {n.uid, n.gid, static_cast<uint16_t>(n.mode & 07777u)}; }
    int32_t lookup(const SqfsInode& dir, const char* name, size_t len, SqfsInode& out) {
        return dir_lookup(dir, name, len, &out) ? abi::kErrOk : abi::kErrNoEnt;
    }
    static bool is_link(const SqfsInode& n) { return n.is_symlink(); }
    bool read_link(const SqfsInode& n, usr::Vec<char>& out) {
        uint64_t blk_off = n.sym_blk_off;
        uint32_t byte_off = n.sym_byte_off;
        return n.size < abi::kPathMax && out.resize(static_cast<size_t>(n.size)) &&
               read_meta_stream(sb.inode_table_start, &blk_off, &byte_off, reinterpret_cast<uint8_t*>(out.data()), out.size());
    }
    void attributes(const SqfsInode& n, abi::FileAttributes& a) const {
        static constexpr uint16_t kTypes[] = {0, 0040000, 0100000, 0120000, 0060000, 0020000, 0010000, 0140000};
        const uint32_t type = n.type > 7u ? n.type - 7u : n.type; // the extended ones follow the basic ones
        const uint32_t size = n.is_dir() ? 0u : static_cast<uint32_t>(n.size > UINT32_MAX ? UINT32_MAX : n.size);
        a = {.inode = n.ino, .mode = type < 8u ? kTypes[type] : 0u, .size = size, .blocks = size / 512u + (size % 512u != 0), .block_size = sb.block_size,
             .links = n.links, .uid = 0, .gid = 0, .atime = n.mtime, .mtime = n.mtime, .ctime = n.mtime};
    }

    bool list_dir(const SqfsInode& dir, usr::DirText& out) {
        if (!dir.is_dir() || dir.size < 3u) return true;
        const size_t dir_bytes = static_cast<size_t>(dir.size - 3u);
        uint64_t blk_off = dir.dir_block_index;
        uint32_t byte_off = dir.dir_block_offset;
        size_t consumed = 0u;

        while (consumed < dir_bytes) {
            if (consumed + 12u > dir_bytes) return false;
            uint8_t dh[12];
            if (!read_meta_stream(sb.directory_table_start, &blk_off, &byte_off, dh, sizeof(dh))) {
                return false;
            }
            consumed += 12u;
            const uint32_t count = rd_le32(dh + 0) + 1u;
            if (count > 256u) return false;

            for (uint32_t i = 0u; i < count && consumed < dir_bytes; ++i) {
                if (consumed + 8u > dir_bytes) return false;
                uint8_t de[8];
                if (!read_meta_stream(sb.directory_table_start, &blk_off, &byte_off, de, sizeof(de))) {
                    return false;
                }
                consumed += 8u;
                const uint16_t etype = rd_le16(de + 4);
                const size_t elen = static_cast<size_t>(rd_le16(de + 6)) + 1u;
                if (elen > 256u || consumed + elen > dir_bytes) return false;
                char ename[256];
                if (!read_meta_stream(sb.directory_table_start, &blk_off, &byte_off,
                                      reinterpret_cast<uint8_t*>(ename), elen)) {
                    return false;
                }
                consumed += elen;
                out.add(ename, elen, etype == kInodeBasicDir || etype == kInodeExtDir);
            }
        }
        return true;
    }

    const uint8_t* read_data_block(uint64_t disk_off, uint32_t raw_size, size_t* out_len) {
        const bool uncompressed = (raw_size & kSqfsDataUncompressed) != 0u;
        const uint32_t dsize = raw_size & kSqfsDataSizeMask;
        if (data_valid && data_disk_off == disk_off && data_disk_size == raw_size) {
            *out_len = data_decoded_len;
            return data_buf.data();
        }
        if (dsize == 0u || dsize > sb.block_size) return nullptr;
        if (!scratch_buf.resize(dsize)) return nullptr;
        if (!read_disk_bytes(disk_off, scratch_buf.data(), dsize)) return nullptr;

        size_t decoded = 0u;
        data_valid = false;
        if (!decompress_payload(scratch_buf.data(), dsize, uncompressed,
                                data_buf.data(), sb.block_size, &decoded)) {
            return nullptr;
        }
        data_valid = true;
        data_disk_off = disk_off;
        data_disk_size = raw_size;
        data_decoded_len = decoded;
        *out_len = decoded;
        return data_buf.data();
    }

    bool lookup_fragment(uint32_t frag_idx, uint64_t* start_out, uint32_t* size_out) {
        if (sb.fragment_table_start == kSqfsInvalidTable || frag_idx >= sb.fragments) return false;
        const uint32_t meta_idx = frag_idx / 512u;
        const uint32_t entry_idx = frag_idx % 512u;
        uint8_t ptr_raw[8];
        if (!read_disk_bytes(sb.fragment_table_start + static_cast<uint64_t>(meta_idx) * 8u,
                             ptr_raw, sizeof(ptr_raw))) {
            return false;
        }
        const uint64_t meta_disk_off = rd_le64(ptr_raw);
        const MetaCacheSlot* m = read_meta_block(meta_disk_off);
        const uint32_t off = entry_idx * 16u;
        if (!m || off + 16u > m->decoded_len) return false;
        *start_out = rd_le64(m->data + off);
        *size_out  = rd_le32(m->data + off + 8u);
        return true;
    }

    bool read_file(const SqfsInode& ino, uint64_t offset, uint8_t* dst, size_t len, size_t* got_out) {
        *got_out = 0u;
        if (offset >= ino.size || len == 0u) return true;
        size_t to_read = len;
        if (to_read > ino.size - offset) to_read = static_cast<size_t>(ino.size - offset);

        if (!ino.is_file()) return false;

        // Read the file's block_sizes table up to the last full block needed.
        const uint64_t first_blk64 = offset >> sb.block_log;
        const uint64_t last_blk64  = (offset + to_read - 1u) >> sb.block_log;
        if (first_blk64 > ino.num_blocks || last_blk64 > 0x1000000ULL) return false;
        const uint32_t first_blk = static_cast<uint32_t>(first_blk64);
        const uint32_t last_blk  = static_cast<uint32_t>(last_blk64);
        const uint32_t need_blks = (last_blk < ino.num_blocks) ? (last_blk + 1u) : ino.num_blocks;
        if (need_blks > 1048576u) return false;

        usr::Vec<uint32_t> blk_sizes;
        if (need_blks > 0u) {
            if (!blk_sizes.resize(need_blks)) return false;
            uint64_t mblk = ino.block_sizes_blk_off;
            uint32_t moff = ino.block_sizes_byte_off;
            for (uint32_t i = 0u; i < need_blks; ++i) {
                uint8_t b[4];
                if (!read_meta_stream(sb.inode_table_start, &mblk, &moff, b, 4u)) return false;
                blk_sizes[i] = rd_le32(b);
            }
        }

        uint64_t cur_disk_off = ino.blocks_start;
        for (uint32_t i = 0u; i < first_blk && i < need_blks; ++i) {
            cur_disk_off += blk_sizes[i] & kSqfsDataSizeMask;
        }

        size_t copied = 0u;
        uint32_t cur_blk = first_blk;
        while (copied < to_read) {
            const uint64_t pos = offset + copied;
            const uint32_t boff = static_cast<uint32_t>(pos & (sb.block_size - 1u));
            size_t chunk = sb.block_size - boff;
            if (chunk > to_read - copied) chunk = to_read - copied;

            if (cur_blk < ino.num_blocks) {
                const uint32_t raw_sz = blk_sizes[cur_blk];
                const uint32_t dsz = raw_sz & kSqfsDataSizeMask;
                if (dsz == 0u) {
                    // Sparse block: zero-filled.
                    for (size_t i = 0; i < chunk; ++i) dst[copied + i] = 0u;
                } else {
                    size_t decoded = 0u;
                    const uint8_t* bp = read_data_block(cur_disk_off, raw_sz, &decoded);
                    if (!bp || boff + chunk > decoded) return false;
                    for (size_t i = 0; i < chunk; ++i) dst[copied + i] = bp[boff + i];
                }
                cur_disk_off += dsz;
                ++cur_blk;
            } else {
                // Tail in fragment block.
                uint64_t fstart = 0u;
                uint32_t fraw_sz = 0u;
                if (!lookup_fragment(ino.frag_index, &fstart, &fraw_sz)) return false;
                size_t decoded = 0u;
                const uint8_t* fp = read_data_block(fstart, fraw_sz, &decoded);
                if (!fp || ino.frag_offset > decoded || boff > decoded - ino.frag_offset ||
                    chunk > decoded - ino.frag_offset - boff) return false;
                const size_t foff = static_cast<size_t>(ino.frag_offset) + boff;
                for (size_t i = 0; i < chunk; ++i) dst[copied + i] = fp[foff + i];
            }
            copied += chunk;
        }

        *got_out = copied;
        return true;
    }
};

struct OpenFid {
    bool      used;
    bool      is_ctl;
    SqfsInode ino;
};

usr::OpenFiles<OpenFid> g_fids;
usr::ClientChains g_chains;

int32_t file_control(SquashFs& fs, abi::IoRing& ring, const abi::IpcMsg& msg) {
    const OpenFid* const file = msg.fid && g_fids.open(msg.fid) ? &g_fids[msg.fid - 1u] : nullptr;
    if (msg.fid && !file) return abi::kErrBadFd;
    if (file && file->is_ctl) return abi::kErrNotImpl;
    char* const page = map_client_shm(ring, static_cast<uint32_t>(msg.file_offset >> 32), 0, 4096);
    return usr::read_only_control(fs, ring, msg, file ? &file->ino : nullptr, page);
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    const int32_t shm_id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, SquashFs::kTotalShmSize, 0, 100));
    char* shm_buf = shm_id > 0
        ? reinterpret_cast<char*>(usr::shm_map(ring, static_cast<uint32_t>(shm_id), SquashFs::kTotalShmSize))
        : nullptr;

    static SquashFs fs{};
    fs.ring = &ring;
    fs.shm_id = static_cast<uint32_t>(shm_id);
    fs.shm_buf = shm_buf;

    const usr::MountArgs args(ring);
    const char* const at = args.at ? args.at : "/squashfs";
    char dev_path[usr::kDevicePath]{};
    const int32_t dev = args.open(ring, &dev_path);
    if (dev < 0 || !fs.link.init(ring, dev_path, args.open_flags(), dev) || !fs.probe_and_mount(dev)) usr::exit(ring, 1);
    fs.blk_fd = dev;

    auto serve = usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(at),
        static_cast<uint32_t>(usr::cstr_len(at)),
        abi::kServePrefix | abi::kServeBatch | abi::kServeFiles |
        abi::kServeFsSpace | abi::kServeFileControl | abi::kServeReadOnly, 103);
    usr::set_serve_fstype(serve, "squashfs");
    const int32_t ep_root = usr::ring_call(ring, serve);

    abi::IpcMsg msg;
    for (;;) {
        const int32_t r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcRecv,
                                                             static_cast<uint32_t>(ep_root),
                                                             reinterpret_cast<uintptr_t>(&msg),
                                                             sizeof(msg), 0, 104));
        if (r <= 0) continue;

        int32_t reply_status = abi::kErrOk;
        const uint32_t op = msg.op;
        const bool is_linked = (msg.reserved & abi::kIpcFlagLink) != 0;
        const bool use_last_fid = (msg.reserved & abi::kIpcFlagLastFid) != 0;
        usr::ClientChain* ch = (is_linked || use_last_fid) ? g_chains.get(msg.client_id) : nullptr;
        if (use_last_fid) msg.fid = ch ? ch->fid : 0u;

        if (!fs.mounted) {
            reply_status = abi::kErrNoEnt;
        } else if (ch && ch->err < 0) {
            if (op == static_cast<uint32_t>(abi::OpCode::kClose) && use_last_fid &&
                g_fids.open(ch->fid)) {
                g_fids.close(ch->fid);
                ch->fid = 0;
            }
            reply_status = ch->err;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
            usr::IpcPathView pv(ring, msg);
            SqfsInode ino{};
            if (usr::is_fs_space(pv)) {
                reply_status = usr::open_fs_space(msg.file_offset);
            } else if (!pv.ok()) {
                reply_status = abi::kErrInval;
            } else if ((reply_status = usr::open_read_only(fs, usr::Client(ring, msg), pv, msg.file_offset, ino)) != abi::kErrNoEnt) {
                if (reply_status == abi::kErrOk) {
                    const int32_t slot = g_fids.free_slot();
                    if (slot < 0) {
                        reply_status = abi::kErrNoMem;
                    } else {
                        g_fids[slot] = OpenFid{true, false, ino};
                        reply_status = slot + 1;
                    }
                }
            } else if (name_eq_cstr(pv.data(), pv.len(), ".ctl") ||
                       name_eq_cstr(pv.data(), pv.len(), "ctl")) {
                const int32_t slot = g_fids.free_slot();
                if ((msg.file_offset & abi::kOpenWrite) != 0) {
                    reply_status = abi::kErrPerm;
                } else if (slot < 0) {
                    reply_status = abi::kErrNoMem;
                } else {
                    g_fids[slot] = OpenFid{true, true, SqfsInode{}};
                    reply_status = slot + 1;
                }
            } else {
                reply_status = abi::kErrNoEnt;
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            const uint32_t fid = msg.fid;
            if (fid == usr::kFsSpaceFid) {
                char* dst = msg.shm_id ? map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
                const uint64_t blocks = (fs.sb.bytes_used + fs.sb.block_size - 1u) >> fs.sb.block_log;
                reply_status = usr::read_fs_space(msg, dst,
                    {.blocks = blocks, .inodes = fs.sb.inodes, .block_size = fs.sb.block_size},
                    args.dev);
            } else if (!g_fids.open(fid)) {
                reply_status = abi::kErrBadFd;
            } else {
                char* dst = (msg.shm_id != 0) ? map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
                if (!dst) {
                    reply_status = abi::kErrInval;
                } else if (g_fids[fid - 1].is_ctl) {
                    char info[128]{};
                    const size_t n = usr::fmt_buf(
                        info, "squashfs v%u.%u inodes=%u bsz=%u comp=%u flags=0x%x bytes=%llu\n",
                        static_cast<unsigned>(fs.sb.major), static_cast<unsigned>(fs.sb.minor),
                        fs.sb.inodes, fs.sb.block_size, static_cast<unsigned>(fs.sb.compression_id),
                        static_cast<unsigned>(fs.sb.flags),
                        static_cast<unsigned long long>(fs.sb.bytes_used));
                    reply_status = static_cast<int32_t>(
                        usr::read_slice(info, n, msg.file_offset, dst + msg.shm_offset, msg.len));
                } else {
                    const SqfsInode& ino = g_fids[fid - 1].ino;
                    if (ino.is_dir()) {
                        reply_status = g_fids.read_dir(fid, msg.file_offset, dst + msg.shm_offset, msg.len, [&](usr::DirText& out) {
                            return fs.list_dir(ino, out) ? abi::kErrOk : abi::kErrIo;
                        });
                    } else {
                        size_t got = 0u;
                        if (!fs.read_file(ino, msg.file_offset,
                                          reinterpret_cast<uint8_t*>(dst + msg.shm_offset),
                                          msg.len, &got)) {
                            reply_status = abi::kErrIo;
                        } else {
                            if (got < msg.len) dst[msg.shm_offset + got] = '\0';
                            reply_status = static_cast<int32_t>(got);
                        }
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            const uint32_t fid = msg.fid;
            g_fids.close(fid);
            if (use_last_fid && ch) ch->fid = 0;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kStat)) {
            usr::IpcPathView pv(ring, msg);
            SqfsInode ino{};
            bool is_ctl = false;
            bool found = false;
            if (g_fids.open(msg.fid)) {
                found = true;
                is_ctl = g_fids[msg.fid - 1].is_ctl;
                ino = g_fids[msg.fid - 1].ino;
            } else if (msg.fid == 0 && pv.ok()) {
                usr::Walked<SqfsInode> w;
                reply_status = usr::walk(fs, usr::Client(ring, msg), pv.data(), pv.len(), !(msg.file_offset & abi::kStatNoFollow), w);
                ino = w.node;
                if (reply_status != abi::kErrNoEnt) {
                    found = reply_status == abi::kErrOk;
                } else if (name_eq_cstr(pv.data(), pv.len(), ".ctl") ||
                           name_eq_cstr(pv.data(), pv.len(), "ctl")) {
                    found = true;
                    is_ctl = true;
                }
            }
            if (!found) {
                if (reply_status == abi::kErrOk) reply_status = abi::kErrNoEnt;
            } else {
                const uint32_t kind = is_ctl ? 4u : (ino.is_dir() ? 2u : (ino.is_symlink() ? 3u : 1u));
                const uint32_t size = (is_ctl || ino.is_dir()) ? 0u : static_cast<uint32_t>(ino.size);
                abi::StatInfo st{};
                st.inode = ino.ino;
                st.kind = kind;
                st.size = size;
                st.blocks = (size + 511u) / 512u;
                if (msg.shm_id != 0 && (msg.reserved & abi::kIpcFlagPathShm) == 0) {
                    char* dst = map_client_shm(ring, msg.shm_id, msg.shm_offset, sizeof(st));
                    if (dst) {
                        const auto* s = reinterpret_cast<const uint8_t*>(&st);
                        for (size_t i = 0; i < sizeof(st); ++i) dst[msg.shm_offset + i] = static_cast<char>(s[i]);
                    }
                }
                reply_status = static_cast<int32_t>((kind << 28) | (size & 0x0FFFFFFFu));
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kFileControl)) {
            reply_status = file_control(fs, ring, msg);
        } else if (op == static_cast<uint32_t>(abi::OpCode::kMkdir) ||
                   op == static_cast<uint32_t>(abi::OpCode::kUnlink) ||
                   op == static_cast<uint32_t>(abi::OpCode::kRename) || op == static_cast<uint32_t>(abi::OpCode::kLink)) {
            reply_status = usr::refuse_change<SqfsInode>(fs, ring, msg);
        } else if (op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            reply_status = abi::kErrPerm;
        } else {
            reply_status = abi::kErrNotImpl;
        }

        if (ch && ch->err == 0 && is_linked) {
            if (op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
                if (reply_status >= 0) ch->fid = static_cast<uint32_t>(reply_status);
                else ch->err = reply_status;
            } else if (reply_status < 0) {
                ch->err = reply_status;
            }
        }
        if (ch && !is_linked) {
            ch->fid = 0;
            ch->err = 0;
        }

        abi::Sqe reply = usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, static_cast<uint32_t>(reply_status), 105);
        usr::reply_link(reply);
        usr::ring_call(ring, reply);
    }
}
