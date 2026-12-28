// mkfs.ext2 core: ext2 layout planning and formatting through a byte-offset write callback
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"
#include "common/vec.h"
#include "common/volume_io.h"
#include "fs/ext2.h"
#include "fs/volume.h"

namespace mkext2 {

using abi::wr_le16;
using abi::wr_le32;

constexpr uint32_t kLostFoundIno = ext2::kGoodOldFirstIno;
constexpr uint32_t kMinLastGroupData = 50; // a shorter trailing group is dropped
constexpr uint32_t kLostFoundBytes = 16384;

struct Params {
    uint64_t dev_bytes = 0;       // 0: unknown, blocks must be given
    uint64_t blocks = 0;          // 0: whole device
    uint32_t block_size = 1024;
    uint32_t inodes = 0;          // 0: derive from bytes_per_inode
    uint32_t bytes_per_inode = 0; // 0: size dependent default
    uint16_t inode_size = 256; // room for extra fields (crtime), as mke2fs
    uint32_t reserved_pct = 5;
    bool sparse_super = false;
    const char* label = nullptr;
    uint8_t uuid[ext2::kUuidLen] = {};
    uint32_t now = 0;
};

struct Layout {
    uint32_t block_size;
    uint32_t log_block_size;
    uint32_t blocks_count;
    uint32_t first_data_block;
    uint32_t blocks_per_group;
    uint32_t groups;
    uint32_t inodes_per_group;
    uint32_t inodes_count;
    uint32_t itable_blocks;
    uint32_t gdt_blocks;
    uint32_t reserved_blocks;
    uint32_t lost_found_blocks;
    uint16_t inode_size;
    bool sparse_super;
};

enum class Err {
    kOk,
    kBadBlockSize,
    kBadInodeSize,
    kBadReserved,
    kNoSize,
    kBeyondDevice,
    kTooLarge,
    kTooSmall,
    kTooManyInodes,
    kNoMem,
    kIo,
};

inline const char* err_str(Err e) {
    switch (e) {
    case Err::kOk:            return "success";
    case Err::kBadBlockSize:  return "block size must be 1024, 2048 or 4096";
    case Err::kBadInodeSize:  return "inode size must be 128 or 256 and not exceed the block size";
    case Err::kBadReserved:   return "reserved percentage must be 0..50";
    case Err::kNoSize:        return "device size unknown, give the block count";
    case Err::kBeyondDevice:  return "block count exceeds the device size";
    case Err::kTooLarge:      return "too many blocks for ext2 (32-bit block numbers)";
    case Err::kTooSmall:      return "device too small for an ext2 filesystem";
    case Err::kTooManyInodes: return "too many inodes for this filesystem size";
    case Err::kNoMem:         return "out of memory";
    case Err::kIo:            return "write error";
    }
    return "unknown error";
}

inline uint64_t div_up(uint64_t a, uint64_t b) { return (a + b - 1u) / b; }

// Default bytes per inode by size class, as the usual mke2fs.conf types floppy/small/default/big/huge.
inline uint32_t default_bytes_per_inode(uint64_t fs_bytes) {
    constexpr uint64_t kMiB = 1024u * 1024u;
    if (fs_bytes < 3u * kMiB) return 8192u;
    if (fs_bytes < 512u * kMiB) return 4096u;
    if (fs_bytes < 4096ull * 1024u * kMiB) return 16384u;
    if (fs_bytes < 16384ull * 1024u * kMiB) return 32768u;
    return 65536u;
}

inline uint32_t group_first_block(const Layout& l, uint32_t g) { return l.first_data_block + g * l.blocks_per_group; }

inline uint32_t group_blocks(const Layout& l, uint32_t g) {
    const uint32_t start = group_first_block(l, g);
    const uint32_t rem = l.blocks_count - start;
    return rem < l.blocks_per_group ? rem : l.blocks_per_group;
}

inline uint32_t group_overhead(const Layout& l, uint32_t g) {
    const uint32_t sb = ext2::group_has_super(g, l.sparse_super) ? 1u + l.gdt_blocks : 0u;
    return sb + 2u + l.itable_blocks;
}

inline Err plan(const Params& p, Layout& l) {
    if (p.block_size != 1024u && p.block_size != 2048u && p.block_size != 4096u) return Err::kBadBlockSize;
    if ((p.inode_size != 128u && p.inode_size != 256u) || p.inode_size > p.block_size) return Err::kBadInodeSize;
    if (p.reserved_pct > 50u) return Err::kBadReserved;
    const uint32_t bs = p.block_size;
    uint64_t n = p.blocks;
    if (n == 0) {
        if (p.dev_bytes == 0) return Err::kNoSize;
        n = p.dev_bytes / bs;
    } else if (p.dev_bytes != 0 && n > p.dev_bytes / bs) {
        return Err::kBeyondDevice;
    }
    if (n > 0xFFFFFFFFull) return Err::kTooLarge;

    l = Layout{};
    l.block_size = bs;
    l.log_block_size = static_cast<uint32_t>(__builtin_ctz(bs)) - ext2::kMinBlockLog;
    l.first_data_block = bs == 1024u ? 1u : 0u;
    l.blocks_per_group = bs * 8u;
    l.inode_size = p.inode_size;
    l.sparse_super = p.sparse_super;
    l.lost_found_blocks = static_cast<uint32_t>(div_up(kLostFoundBytes, bs));
    if (l.lost_found_blocks < 2u) l.lost_found_blocks = 2u;
    if (l.lost_found_blocks > ext2::kNDirBlocks) l.lost_found_blocks = ext2::kNDirBlocks;

    const uint32_t bpi = p.bytes_per_inode ? p.bytes_per_inode : default_bytes_per_inode(n * bs);
    const uint32_t ipb = bs / p.inode_size;
    const uint32_t ipg_align = ipb > 8u ? ipb : 8u;
    const uint32_t ipg_max = bs * 8u;
    // Dropping a too short trailing group changes the group count, so iterate to a fixed point.
    for (;;) {
        if (n <= l.first_data_block) return Err::kTooSmall;
        l.blocks_count = static_cast<uint32_t>(n);
        const uint64_t groups = div_up(n - l.first_data_block, l.blocks_per_group);
        l.groups = static_cast<uint32_t>(groups);
        l.gdt_blocks = static_cast<uint32_t>(div_up(groups * ext2::kDescSize, bs));

        const uint64_t want = p.inodes ? p.inodes : (n * bs) / bpi;
        uint64_t ipg = div_up(want, groups);
        if (ipg < 2u * ext2::kGoodOldFirstIno) ipg = 2u * ext2::kGoodOldFirstIno;
        ipg = div_up(ipg, ipg_align) * ipg_align;
        if (ipg > ipg_max) {
            if (p.inodes) return Err::kTooManyInodes;
            ipg = ipg_max;
        }
        if (ipg * groups > 0xFFFFFFFFull) {
            if (p.inodes) return Err::kTooManyInodes;
            ipg = (0xFFFFFFFFull / groups) / ipg_align * ipg_align;
        }
        l.inodes_per_group = static_cast<uint32_t>(ipg);
        l.inodes_count = static_cast<uint32_t>(ipg * groups);
        l.itable_blocks = static_cast<uint32_t>(div_up(ipg * p.inode_size, bs));

        const uint32_t last = l.groups - 1u;
        if (l.groups > 1u && group_blocks(l, last) < group_overhead(l, last) + kMinLastGroupData) {
            n = group_first_block(l, last);
            continue;
        }
        break;
    }
    if (group_blocks(l, 0) < group_overhead(l, 0) + 1u + l.lost_found_blocks) return Err::kTooSmall;
    for (uint32_t g = 1; g < l.groups; ++g) {
        if (group_blocks(l, g) <= group_overhead(l, g)) return Err::kTooSmall;
    }
    l.reserved_blocks = static_cast<uint32_t>(static_cast<uint64_t>(l.blocks_count) * p.reserved_pct / 100u);
    return Err::kOk;
}

class Formatter {
public:
    Formatter(const Params& p, const Layout& l, const usr::VolumeIo& io) : p_(p), l_(l), io_(io) {}

    Err run() {
        const uint32_t bs = l_.block_size;
        const size_t blk_sz = bs > ext2::kSuperOffset + ext2::kSuperSize ? bs : 2u * ext2::kSuperSize;
        if (!gdt_.resize(static_cast<size_t>(l_.gdt_blocks) * bs) || !blk_.resize(blk_sz)) return Err::kNoMem;
        __builtin_memset(gdt_.data(), 0, gdt_.size());
        // Invalidate an old primary superblock first; the new one is written last.
        if (!io_.zero(ext2::kSuperOffset, ext2::kSuperSize)) return Err::kIo;

        const uint32_t g0_data = group_first_block(l_, 0) + group_overhead(l_, 0);
        root_blk_ = g0_data;
        lpf_blk_ = g0_data + 1u;
        uint64_t free_blocks = 0, free_inodes = 0;
        for (uint32_t g = 0; g < l_.groups; ++g) {
            const uint32_t bb = block_bitmap(g);
            uint32_t used = group_overhead(l_, g);
            uint32_t used_inodes = 0;
            if (g == 0) {
                used += 1u + l_.lost_found_blocks;
                used_inodes = kLostFoundIno;
            }
            const uint32_t fb = group_blocks(l_, g) - used;
            const uint32_t fi = l_.inodes_per_group - used_inodes;
            uint8_t* d = gdt_.data() + static_cast<size_t>(g) * ext2::kDescSize;
            wr_le32(d + ext2::kGdBlockBitmap, bb);
            wr_le32(d + ext2::kGdInodeBitmap, bb + 1u);
            wr_le32(d + ext2::kGdInodeTable, bb + 2u);
            wr_le16(d + ext2::kGdFreeBlocksCount, static_cast<uint16_t>(fb));
            wr_le16(d + ext2::kGdFreeInodesCount, static_cast<uint16_t>(fi));
            wr_le16(d + ext2::kGdUsedDirsCount, static_cast<uint16_t>(g == 0 ? 2u : 0u));
            free_blocks += fb;
            free_inodes += fi;

            if (!write_bitmap(bb, used, group_blocks(l_, g))) return Err::kIo;
            if (!write_bitmap(bb + 1u, used_inodes, l_.inodes_per_group)) return Err::kIo;
            if (!write_inode_table(g, bb + 2u)) return Err::kIo;
        }
        if (!write_root_dir() || !write_lost_found()) return Err::kIo;

        fill_super(static_cast<uint32_t>(free_blocks), static_cast<uint32_t>(free_inodes));
        // Backups first, the primary superblock last: an interrupted run leaves no valid filesystem.
        for (uint32_t g = l_.groups; g-- > 0;) {
            if (!ext2::group_has_super(g, l_.sparse_super)) continue;
            if (!write_super_and_gdt(g)) return Err::kIo;
        }
        return Err::kOk;
    }

private:
    uint32_t block_bitmap(uint32_t g) const {
        const uint32_t sb = ext2::group_has_super(g, l_.sparse_super) ? 1u + l_.gdt_blocks : 0u;
        return group_first_block(l_, g) + sb;
    }

    bool write_blocks(uint32_t blk, const uint8_t* buf, size_t len) {
        return io_.put(static_cast<uint64_t>(blk) * l_.block_size, buf, len);
    }

    void set_bits(uint32_t lo, uint32_t hi) {
        while (lo < hi && (lo & 7u)) { blk_[lo >> 3] = static_cast<uint8_t>(blk_[lo >> 3] | (1u << (lo & 7u))); ++lo; }
        while (hi > lo && (hi & 7u)) { --hi; blk_[hi >> 3] = static_cast<uint8_t>(blk_[hi >> 3] | (1u << (hi & 7u))); }
        if (lo < hi) __builtin_memset(blk_.data() + (lo >> 3), 0xFF, (hi - lo) >> 3);
    }

    // Marks bits [0, used) and the padding [valid, 8 * block_size) in use.
    bool write_bitmap(uint32_t blk, uint32_t used, uint32_t valid) {
        __builtin_memset(blk_.data(), 0, l_.block_size);
        set_bits(0, used);
        set_bits(valid, l_.block_size * 8u);
        return write_blocks(blk, blk_.data(), l_.block_size);
    }

    bool write_inode_table(uint32_t g, uint32_t first) {
        const uint64_t total = static_cast<uint64_t>(l_.itable_blocks) * l_.block_size;
        uint64_t off = 0;
        if (g == 0) {
            // The reserved inodes, root and lost+found fit in the first table blocks.
            const uint32_t head = static_cast<uint32_t>(div_up(static_cast<uint64_t>(kLostFoundIno) * l_.inode_size,
                                                               l_.block_size)) * l_.block_size;
            usr::Vec<uint8_t> buf;
            if (!buf.resize(head)) return false;
            __builtin_memset(buf.data(), 0, head);
            init_dir_inode(buf.data() + (ext2::kRootIno - 1u) * l_.inode_size, 040755u, 3u, root_blk_, 1u);
            init_dir_inode(buf.data() + (kLostFoundIno - 1u) * l_.inode_size, 040700u, 2u, lpf_blk_, l_.lost_found_blocks);
            if (!write_blocks(first, buf.data(), head)) return false;
            off = head;
        }
        return off >= total || io_.zero(static_cast<uint64_t>(first) * l_.block_size + off, total - off);
    }

    void init_dir_inode(uint8_t* ino, uint32_t mode, uint16_t links, uint32_t blk, uint32_t nblocks) {
        const uint32_t bs = l_.block_size;
        wr_le16(ino + ext2::kInoMode, static_cast<uint16_t>(mode));
        wr_le32(ino + ext2::kInoSize, nblocks * bs);
        wr_le32(ino + ext2::kInoAtime, p_.now);
        wr_le32(ino + ext2::kInoCtime, p_.now);
        wr_le32(ino + ext2::kInoMtime, p_.now);
        wr_le16(ino + ext2::kInoLinksCount, links);
        wr_le32(ino + ext2::kInoBlocks, nblocks * (bs / 512u));
        for (uint32_t i = 0; i < nblocks; ++i) wr_le32(ino + ext2::kInoBlock + i * 4u, blk + i);
        if (l_.inode_size > ext2::kGoodOldInodeSize) {
            wr_le16(ino + ext2::kInoExtraIsize, kExtraIsize);
            wr_le32(ino + ext2::kInoCrtime, p_.now);
        }
    }

    bool write_root_dir() {
        const uint32_t bs = l_.block_size;
        __builtin_memset(blk_.data(), 0, bs);
        uint32_t off = ext2::write_dirent(blk_.data(), 0, ext2::kRootIno, ext2::dirent_rec_len(1), ext2::kFtDir, ".");
        off = ext2::write_dirent(blk_.data(), off, ext2::kRootIno, ext2::dirent_rec_len(2), ext2::kFtDir, "..");
        ext2::write_dirent(blk_.data(), off, kLostFoundIno, bs - off, ext2::kFtDir, "lost+found");
        return write_blocks(root_blk_, blk_.data(), bs);
    }

    // First block holds "." and "..", the preallocated rest are empty entries spanning a block.
    bool write_lost_found() {
        const uint32_t bs = l_.block_size;
        __builtin_memset(blk_.data(), 0, bs);
        const uint32_t off = ext2::write_dirent(blk_.data(), 0, kLostFoundIno, ext2::dirent_rec_len(1), ext2::kFtDir, ".");
        ext2::write_dirent(blk_.data(), off, ext2::kRootIno, bs - off, ext2::kFtDir, "..");
        if (!write_blocks(lpf_blk_, blk_.data(), bs)) return false;
        __builtin_memset(blk_.data(), 0, bs);
        wr_le16(blk_.data() + ext2::kDeRecLen, static_cast<uint16_t>(bs));
        for (uint32_t i = 1; i < l_.lost_found_blocks; ++i) {
            if (!write_blocks(lpf_blk_ + i, blk_.data(), bs)) return false;
        }
        return true;
    }

    void fill_super(uint32_t free_blocks, uint32_t free_inodes) {
        uint8_t* s = sb_;
        __builtin_memset(s, 0, sizeof(sb_));
        wr_le32(s + ext2::kSbInodesCount, l_.inodes_count);
        wr_le32(s + ext2::kSbBlocksCount, l_.blocks_count);
        wr_le32(s + ext2::kSbRBlocksCount, l_.reserved_blocks);
        wr_le32(s + ext2::kSbFreeBlocksCount, free_blocks);
        wr_le32(s + ext2::kSbFreeInodesCount, free_inodes);
        wr_le32(s + ext2::kSbFirstDataBlock, l_.first_data_block);
        wr_le32(s + ext2::kSbLogBlockSize, l_.log_block_size);
        wr_le32(s + ext2::kSbLogFragSize, l_.log_block_size);
        wr_le32(s + ext2::kSbBlocksPerGroup, l_.blocks_per_group);
        wr_le32(s + ext2::kSbFragsPerGroup, l_.blocks_per_group);
        wr_le32(s + ext2::kSbInodesPerGroup, l_.inodes_per_group);
        wr_le32(s + ext2::kSbWtime, p_.now);
        wr_le16(s + ext2::kSbMaxMntCount, 0xFFFFu);
        wr_le16(s + ext2::kSbMagic, ext2::kMagic);
        wr_le16(s + ext2::kSbState, ext2::kStateValid);
        wr_le16(s + ext2::kSbErrors, ext2::kErrorsContinue);
        wr_le32(s + ext2::kSbLastCheck, p_.now);
        wr_le32(s + ext2::kSbCreatorOs, ext2::kOsLinux);
        wr_le32(s + ext2::kSbRevLevel, ext2::kDynamicRev);
        wr_le32(s + ext2::kSbFirstIno, ext2::kGoodOldFirstIno);
        wr_le16(s + ext2::kSbInodeSize, l_.inode_size);
        wr_le32(s + ext2::kSbFeatureIncompat, ext2::kIncompatFiletype);
        wr_le32(s + ext2::kSbFeatureRoCompat, l_.sparse_super ? ext2::kRoCompatSparseSuper : 0u);
        for (size_t i = 0; i < ext2::kUuidLen; ++i) s[ext2::kSbUuid + i] = p_.uuid[i];
        volume::set_uuid_v4(s + ext2::kSbUuid);
        if (p_.label) {
            for (size_t i = 0; i < ext2::kVolumeNameLen && p_.label[i]; ++i) {
                s[ext2::kSbVolumeName + i] = static_cast<uint8_t>(p_.label[i]);
            }
        }
        wr_le32(s + ext2::kSbMkfsTime, p_.now);
        if (l_.inode_size > ext2::kGoodOldInodeSize) {
            wr_le16(s + ext2::kSbMinExtraIsize, kExtraIsize);
            wr_le16(s + ext2::kSbWantExtraIsize, kExtraIsize);
        }
    }

    bool write_super_and_gdt(uint32_t g) {
        const uint32_t bs = l_.block_size;
        const uint32_t first = group_first_block(l_, g);
        wr_le16(sb_ + ext2::kSbBlockGroupNr, static_cast<uint16_t>(g));
        if (!write_blocks(first + 1u, gdt_.data(), static_cast<size_t>(l_.gdt_blocks) * bs)) return false;
        // The primary superblock sits at byte 1024 and leaves the boot sectors before it untouched.
        const uint64_t at = g == 0 ? ext2::kSuperOffset : static_cast<uint64_t>(first) * bs;
        const uint32_t len = g == 0 && bs > ext2::kSuperOffset ? bs - ext2::kSuperOffset : (bs > ext2::kSuperSize ? bs : ext2::kSuperSize);
        __builtin_memset(blk_.data(), 0, len);
        __builtin_memcpy(blk_.data(), sb_, ext2::kSuperSize);
        return io_.put(at, blk_.data(), len);
    }

    static constexpr uint16_t kExtraIsize = 32;

    const Params& p_;
    const Layout& l_;
    const usr::VolumeIo& io_;
    usr::Vec<uint8_t> gdt_{};
    usr::Vec<uint8_t> blk_{};
    uint32_t root_blk_ = 0;
    uint32_t lpf_blk_ = 0;
    uint8_t sb_[ext2::kSuperSize];
};

inline Err format(const Params& p, const Layout& l, const usr::VolumeIo& io) {
    Formatter f(p, l, io);
    return f.run();
}

} // namespace mkext2
