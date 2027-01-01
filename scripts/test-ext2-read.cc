// Host regression for ext2 and ext4 read errors and sparse files
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// c++ -std=c++20 -O2 -Iinclude -Iuser scripts/test-ext2-read.cc -o build/test-ext2-read && build/test-ext2-read

#include "fake-kernel.h"

#define _start ext2_server_start
#include "../fs/ext2-srv/main.cc"
#undef _start

// Unused by the read path but referenced by the server entry point.
namespace usr {
int32_t close(abi::IoRing&, int32_t) { abort(); }
[[noreturn]] void exit(abi::IoRing&, uint32_t) { abort(); }
} // namespace usr

int main() {
    constexpr uint32_t bs = 1024;
    alignas(4096) static uint8_t cache[16384];
    static uint8_t disk[bs * 9];
    static uint8_t run[kExt2RunBytes];
    g_use_mem_disk = true;
    g_tftp_disk = disk;
    g_tftp_disk_bytes = 8 * bs;
    Ext2Fs fs{};
    fs.block_size = bs;
    fs.run_buf = run;
    fs.blocks_count = 16;
    CHECK(fs.blk_cache.init_buffer(cache, sizeof(cache), 8, bs));

    uint8_t ino[128]{};
    uint8_t* blocks = ino + ext2::kInoBlock;
    // Truncate the backing disk just before the second data block. Speculative
    // reads can fail harmlessly but the real read across that boundary must fail.
    wr_le32(ino + ext2::kInoSize, 2 * bs);
    wr_le32(blocks, 7);
    wr_le32(blocks + 4, 8);
    disk[7 * bs] = 'z';
    disk[8 * bs - 1] = 'x';
    disk[8 * bs] = 'y';
    char dst[2]{};
    uint32_t next = bs - 1;
    CHECK(fs.read_file(ino, bs - 1, dst, 1, next) == 1 && dst[0] == 'x');
    CHECK(fs.read_file(ino, bs - 1, dst, 2, next) == abi::kErrIo);
    CHECK(next == bs && fs.blk_cache.peek(8) == usr::kCacheNil);
    g_tftp_disk_bytes = sizeof(disk);
    CHECK(fs.read_file(ino, bs - 1, dst, 2, next) == 2 && dst[0] == 'x' && dst[1] == 'y');
    wr_le32(blocks + 4, 0);
    CHECK(fs.read_file(ino, bs - 1, dst, 2, next) == 2 && dst[0] == 'x' && dst[1] == 0);
    CHECK(fs.read_file(ino, 2 * bs, dst, 2, next) == 0);

    // Reuse one path of three indirect blocks for single, double and triple
    // indirection. Each has a hole, a valid mapping and an unreadable mapping.
    constexpr uint32_t ppb = bs / 4;
    constexpr uint32_t bad = 9;
    wr_le32(ino + ext2::kInoSize, 256 * 1024 * 1024);
    wr_le32(blocks + 4 * ext2::kIndBlock, 1);
    wr_le32(blocks + 4 * ext2::kDIndBlock, 2);
    wr_le32(blocks + 4 * ext2::kTIndBlock, 3);
    for (uint32_t level = 1; level <= 3; ++level) {
        wr_le32(disk + level * bs + 4, level == 1 ? 8 : level - 1);
        wr_le32(disk + level * bs + 8, bad);
    }
    const auto check_block = [&](uint32_t lbn, int32_t status, char value = 0) {
        dst[0] = '!';
        CHECK(fs.read_file(ino, bs * lbn, dst, 1, next) == status);
        if (status == 1) CHECK(dst[0] == value);
    };
    constexpr uint32_t single = 12;
    constexpr uint32_t dbl = single + ppb;
    constexpr uint32_t triple = dbl + ppb * ppb;
    check_block(single, 1);
    check_block(single + 1, 1, 'y');
    check_block(single + 2, abi::kErrIo);
    check_block(dbl, 1);
    check_block(dbl + ppb + 1, 1, 'y');
    check_block(dbl + 2 * ppb, abi::kErrIo);
    check_block(triple, 1);
    check_block(triple + ppb * ppb + ppb + 1, 1, 'y');
    check_block(triple + ppb * ppb + 2 * ppb, abi::kErrIo);
    wr_le32(blocks + 4 * ext2::kIndBlock, bad);
    check_block(single, abi::kErrIo);

    // ext4 gaps and unwritten extents are holes. An inaccessible extent leaf is not.
    Ext2Fs::ext4_init_inode_extents(ino);
    wr_le16(blocks + ext2::kExtHdrDepth, 1);
    wr_le16(blocks + ext2::kExtHdrEntries, 1);
    uint8_t* index = blocks + ext2::kExtHdrSize;
    wr_le32(index + ext2::kExtBlock, 1);
    wr_le32(index + ext2::kExtIdxLeafLo, bad);
    check_block(0, 1);
    check_block(1, abi::kErrIo);
    wr_le32(index + ext2::kExtIdxLeafLo, 4);
    uint8_t* leaf = disk + 4 * bs;
    wr_le16(leaf + ext2::kExtHdrMagic, ext2::kExtMagic);
    wr_le16(leaf + ext2::kExtHdrEntries, 2);
    uint8_t* ex = leaf + ext2::kExtHdrSize;
    wr_le32(ex + ext2::kExtBlock, 1);
    wr_le16(ex + ext2::kExtLen, ext2::kExtInitMaxLen + 1);
    wr_le32(ex + ext2::kExtStartLo, 7);
    ex += ext2::kExtEntrySize;
    wr_le32(ex + ext2::kExtBlock, 3);
    wr_le16(ex + ext2::kExtLen, 1);
    wr_le32(ex + ext2::kExtStartLo, 8);
    check_block(1, 1);
    check_block(2, 1);
    check_block(3, 1, 'y');

    // No file has metadata: groups of 8 blocks, each with its superblock, descriptors, bitmaps and inode table.
    uint8_t gd[bs]{};
    fs.first_data_block = 1;
    fs.blocks_count = 17;
    fs.blocks_per_group = 8;
    fs.inodes_per_group = 16;
    fs.inode_size = 128;
    fs.num_groups = 2;
    fs.desc_size = 32;
    fs.gd_blocks = 1;
    fs.gd_raw = gd;
    for (uint32_t g = 0; g < 2; ++g) {
        wr_le32(gd + 32 * g + ext2::kGdBlockBitmap, 8 * g + 3);
        wr_le32(gd + 32 * g + ext2::kGdInodeBitmap, 8 * g + 4);
        wr_le32(gd + 32 * g + ext2::kGdInodeTable, 8 * g + 5);
    }
    CHECK(fs.find_zones() && fs.zones.size() == 2);
    CHECK(fs.file_blocks(7, 2) == 2 && fs.file_blocks(7, 3) == 2 && fs.file_blocks(15, 9) == 2);
    for (const uint32_t blk : {0u, 1u, 2u, 3u, 4u, 5u, 6u, 9u, 14u, 17u}) CHECK(fs.file_blocks(blk, 1) == 0);
    CHECK(fs.file_blocks(UINT64_MAX, 2) == 0);
    fs.feature_compat = ext2::kCompatSparseSuper2; // no backup in group 1
    CHECK(fs.find_zones() && fs.file_blocks(7, 4) == 4);
    fs.feature_incompat = ext2::kIncompatMetaBg; // but descriptors
    CHECK(fs.gd_disk_block(0) == 2 && fs.find_zones() && fs.file_blocks(7, 4) == 2);
    uint8_t file[128]{};
    wr_le32(file + ext2::kInoBlock, 5);
    uint64_t phys = 0;
    CHECK(!fs.get_inode_block(file, 0, phys));
    wr_le32(file + ext2::kInoBlock + 4 * ext2::kIndBlock, 5); // nor its table of blocks
    CHECK(!fs.get_inode_block(file, 12, phys) && !fs.set_inode_block(12, file, 12, 7));
    return fake::result("ext2-read");
}
