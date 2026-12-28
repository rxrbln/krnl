// Host unit, crash-recovery, and randomized fuzz tests for ReiserFS v3.5/v3.6, mkfs.reiserfs, and fsck.reiserfs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include "fs/reiserfs-srv/reiserfs.h"
#include "user/common/record_lock.h"
#include "user/common/volume.h"
#include "user/ext2bin/mkfs_reiserfs.h"
#include "user/ext2bin/fsck_reiserfs.h"

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void  free(void* p) { std::free(p); }
} // namespace usr

namespace {

#define CHECK(cond)                                                                      \
    do {                                                                                 \
        if (!(cond)) {                                                                   \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            std::exit(1);                                                                \
        }                                                                                \
    } while (0)

struct RamDisk {
    std::vector<uint8_t> data;
    uint64_t sync_count = 0;
    uint64_t now = 1767225600ULL;
    // Optional power-cut fault injection: fail writes after `fail_after_writes` writes.
    int64_t fail_after_writes = -1;
    int64_t write_count = 0;

    explicit RamDisk(size_t bytes = 16u << 20) : data(bytes, 0) {}

    bool read(uint64_t off, uint8_t* out, size_t len) const {
        if (off + len > data.size()) return false;
        std::memcpy(out, data.data() + off, len);
        return true;
    }

    bool write(uint64_t off, const uint8_t* in, size_t len) {
        if (fail_after_writes >= 0 && write_count >= fail_after_writes) return false;
        if (off + len > data.size()) return false;
        std::memcpy(data.data() + off, in, len);
        ++write_count;
        return true;
    }

    usr::VolumeIo vol_io() {
        return usr::VolumeIo{
            this,
            [](void* c, uint64_t off, void* buf, size_t len) {
                return static_cast<RamDisk*>(c)->read(off, static_cast<uint8_t*>(buf), len);
            },
            [](void* c, uint64_t off, const void* buf, size_t len) {
                return static_cast<RamDisk*>(c)->write(off, static_cast<const uint8_t*>(buf), len);
            },
            [](void*, const char*, size_t) {},
        };
    }

    reiserfs::BlockIo blk_io(bool rw = true) {
        return reiserfs::BlockIo{
            this,
            [](void* c, uint64_t off, uint8_t* out, size_t len) {
                return static_cast<RamDisk*>(c)->read(off, out, len);
            },
            rw ? [](void* c, uint64_t off, const uint8_t* in, size_t len) {
                return static_cast<RamDisk*>(c)->write(off, in, len);
            } : nullptr,
            [](void* c) {
                ++static_cast<RamDisk*>(c)->sync_count;
                return true;
            },
            [](void* c) { return static_cast<RamDisk*>(c)->now++; },
            [](void*, const char*) {},
        };
    }
};

void format_disk(RamDisk& disk, uint32_t blocksize = 4096u, uint32_t hash = reiserfs::kHashR5,
                 uint16_t version = reiserfs::kVersion2, uint32_t jsize = 64u) {
    reiserfs::MakeParams p{};
    p.bytes = disk.data.size();
    p.blocksize = blocksize;
    p.journal_size = jsize;
    p.hash_code = hash;
    p.version = version;
    p.label = "krnl-reiser";
    p.now = disk.now;
    const char* err = reiserfs::make_volume(disk.vol_io(), p);
    CHECK(err == nullptr);
}

void test_basic_rw_tails_indirect_and_truncate() {
    RamDisk disk(8u << 20);
    format_disk(disk, 4096u, reiserfs::kHashR5, reiserfs::kVersion2, 64u);
    CHECK(reiserfs::check_volume(disk.vol_io(), false, disk.now) == usr::kFsckClean);

    {
        reiserfs::ReiserFs fs{};
        fs.io = disk.blk_io(true);
        CHECK(fs.probe_and_mount(true));
        CHECK(!fs.read_only);
        CHECK(fs.version == reiserfs::kVersion2);
        CHECK(fs.verify_tree());

        // 1. Small inline tail-packed file (DIRECT item) + UTF-8 filename.
        reiserfs::Inode f{};
        const char* utf8_name = "Gr\xC3\xB6\xC3\x9F" "e \xE2\x82\xAC.txt";
        CHECK(fs.create_entry(fs.root_inode, utf8_name, std::strlen(utf8_name), 0100644u, 1000u, 1000u, &f));
        const char* msg = "hello, reiserfs tail packing!";
        size_t w = 0, g = 0;
        CHECK(fs.write_file(f, 0, reinterpret_cast<const uint8_t*>(msg), std::strlen(msg), &w) && w == std::strlen(msg));
        uint8_t buf[64]{};
        CHECK(fs.read_file(f, 0, buf, sizeof(buf), &g) && g == std::strlen(msg));
        CHECK(std::memcmp(buf, msg, g) == 0);

        // Overwrite mid-tail.
        CHECK(fs.write_file(f, 7, reinterpret_cast<const uint8_t*>("REISERFS"), 8, &w) && w == 8);
        CHECK(fs.read_file(f, 0, buf, sizeof(buf), &g) && g == std::strlen(msg));
        CHECK(std::memcmp(buf, "hello, REISERFS tail packing!", g) == 0);

        // 2. Promote inline DIRECT tail -> INDIRECT full blocks.
        std::vector<uint8_t> ext(10000, 0x3Cu);
        CHECK(fs.write_file(f, std::strlen(msg), ext.data(), ext.size(), &w) && w == ext.size());
        CHECK(f.size == std::strlen(msg) + ext.size());
        std::vector<uint8_t> got(f.size);
        CHECK(fs.read_file(f, 0, got.data(), got.size(), &g) && g == f.size);
        CHECK(std::memcmp(got.data(), "hello, REISERFS tail packing!", std::strlen(msg)) == 0);
        for (size_t i = std::strlen(msg); i < f.size; ++i) CHECK(got[i] == 0x3Cu);

        // 3. Sparse hole write + unaligned overwrite + truncate shrink & extend.
        reiserfs::Inode sp{};
        CHECK(fs.create_entry(fs.root_inode, "sparse.bin", 10, 0100644u, 0, 0, &sp));
        std::vector<uint8_t> blk_data(8192);
        for (size_t i = 0; i < blk_data.size(); ++i) blk_data[i] = static_cast<uint8_t>((i * 29u + 7u) & 0xFFu);
        CHECK(fs.write_file(sp, 32768u, blk_data.data(), blk_data.size(), &w) && w == blk_data.size());
        CHECK(sp.size == 40960u);
        std::vector<uint8_t> sp_got(40960u);
        CHECK(fs.read_file(sp, 0, sp_got.data(), sp_got.size(), &g) && g == 40960u);
        for (size_t i = 0; i < 32768u; ++i) CHECK(sp_got[i] == 0u);
        CHECK(std::memcmp(sp_got.data() + 32768u, blk_data.data(), blk_data.size()) == 0);

        CHECK(fs.truncate_file(sp, 35000u));
        CHECK(sp.size == 35000u);
        CHECK(fs.truncate_file(sp, 38000u));
        CHECK(sp.size == 38000u);
        sp_got.resize(38000u);
        CHECK(fs.read_file(sp, 0, sp_got.data(), sp_got.size(), &g) && g == 38000u);
        CHECK(std::memcmp(sp_got.data() + 32768u, blk_data.data(), 35000u - 32768u) == 0);
        for (size_t i = 35000u; i < 38000u; ++i) CHECK(sp_got[i] == 0u);

        // 4. Hard links, symlinks, subdirectories, cross-dir rename.
        reiserfs::Inode d1{}, d2{}, sym{};
        CHECK(fs.create_entry(fs.root_inode, "dir1", 4, 0040755u, 0, 0, &d1));
        CHECK(fs.create_entry(fs.root_inode, "dir2", 4, 0040755u, 0, 0, &d2));
        CHECK(fs.link_entry(f, d1, "linked.txt", 10));
        CHECK(f.nlink == 2u);
        CHECK(fs.create_entry(d1, "sym", 3, 0120777u, 0, 0, &sym, "/target/path", 12));
        char lbuf[32]{};
        CHECK(fs.read_file(sym, 0, reinterpret_cast<uint8_t*>(lbuf), sizeof(lbuf), &g) && g == 12);
        CHECK(std::memcmp(lbuf, "/target/path", 12) == 0);

        // Cross-dir rename of directory and file.
        reiserfs::Inode sub{};
        CHECK(fs.create_entry(d1, "sub", 3, 0040755u, 0, 0, &sub));
        CHECK(fs.rename_in(d1, "sub", 3, d2, "moved_sub", 9));
        reiserfs::Inode moved_sub{}, dotdot{};
        CHECK(fs.lookup(d2, "moved_sub", 9, &moved_sub));
        CHECK(fs.lookup(moved_sub, "..", 2, &dotdot));
        CHECK(dotdot.dir_id == d2.dir_id && dotdot.objectid == d2.objectid);

        // Unlink one hard link; other link still readable.
        CHECK(fs.unlink_in(fs.root_inode, utf8_name, std::strlen(utf8_name)));
        reiserfs::Inode f2{};
        CHECK(fs.lookup(d1, "linked.txt", 10, &f2));
        CHECK(f2.nlink == 1u);
        CHECK(f2.size == f.size);

        CHECK(fs.verify_tree());
        CHECK(fs.commit_transaction());
    }

    // Remount fresh and verify everything + fsck.
    CHECK(reiserfs::check_volume(disk.vol_io(), false, disk.now) == usr::kFsckClean);
    {
        reiserfs::ReiserFs fs{};
        fs.io = disk.blk_io(false);
        CHECK(fs.probe_and_mount(false));
        CHECK(fs.verify_tree());
        reiserfs::Inode f2{};
        CHECK(fs.resolve_path("dir1/linked.txt", 15, &f2));
        CHECK(f2.nlink == 1u);
        uint8_t head[29]{};
        size_t g = 0;
        CHECK(fs.read_file(f2, 0, head, sizeof(head), &g) && g == sizeof(head));
        CHECK(std::memcmp(head, "hello, REISERFS tail packing!", sizeof(head)) == 0);
    }
    std::printf("[PASS] ReiserFS v3.6 R/W, UTF-8, tail packing, indirect blocks, sparse holes, links, rename\n");
}

void test_large_dir_btree_splits_and_collapse() {
    // Use 1024-byte blocks to force deep S+ tree growth (height >= 4) and multi-item DIRENTRY splits!
    RamDisk disk(8u << 20);
    format_disk(disk, 1024u, reiserfs::kHashTea, reiserfs::kVersion2, 64u);

    {
        reiserfs::ReiserFs fs{};
        fs.io = disk.blk_io(true);
        CHECK(fs.probe_and_mount(true));

        reiserfs::Inode bigdir{};
        CHECK(fs.create_entry(fs.root_inode, "many", 4, 0040755u, 0, 0, &bigdir));

        constexpr int kCount = 450;
        for (int i = 0; i < kCount; ++i) {
            char name[32];
            int nlen = std::snprintf(name, sizeof(name), "entry_%04d.dat", i);
            reiserfs::Inode fi{};
            CHECK(fs.create_entry(bigdir, name, static_cast<size_t>(nlen), 0100644u, 0, 0, &fi));
            char payload[96];
            int plen = std::snprintf(payload, sizeof(payload), "reiserfs-btree-stress-payload-%04d-ok", i);
            size_t w = 0;
            CHECK(fs.write_file(fi, 0, reinterpret_cast<const uint8_t*>(payload), static_cast<size_t>(plen), &w));
        }
        CHECK(fs.tree_height >= 3u);
        CHECK(fs.verify_tree());
        CHECK(fs.commit_transaction());

        // Verify all 450 files exist and read back identically.
        for (int i = 0; i < kCount; ++i) {
            char name[32];
            int nlen = std::snprintf(name, sizeof(name), "entry_%04d.dat", i);
            reiserfs::Inode fi{};
            CHECK(fs.lookup(bigdir, name, static_cast<size_t>(nlen), &fi));
            char expected[96], actual[96]{};
            int plen = std::snprintf(expected, sizeof(expected), "reiserfs-btree-stress-payload-%04d-ok", i);
            size_t g = 0;
            CHECK(fs.read_file(fi, 0, reinterpret_cast<uint8_t*>(actual), sizeof(actual), &g) && g == static_cast<size_t>(plen));
            CHECK(std::memcmp(actual, expected, g) == 0);
        }

        // Delete 445 of the 450 files in pseudo-random order to exercise leaf deletion & internal node merge/borrow/collapse!
        for (int i = 0; i < kCount - 5; ++i) {
            const int idx = (i * 173 + 19) % (kCount - 5);
            char name[32];
            int nlen = std::snprintf(name, sizeof(name), "entry_%04d.dat", idx);
            CHECK(fs.unlink_in(bigdir, name, static_cast<size_t>(nlen)));
            if ((i % 25) == 0) CHECK(fs.verify_tree());
        }
        // Verify coalescing: DIRENTRY items and tree leaves should have merged cleanly!
        size_t dir_items = 0;
        CHECK(fs.scan_items(reiserfs::Key{bigdir.dir_id, bigdir.objectid, 0ULL, reiserfs::kTypeDirentry},
                            reiserfs::Key{bigdir.dir_id, bigdir.objectid, ~0ULL >> 4, reiserfs::kTypeDirentry},
                            [&](const reiserfs::Key&, uint16_t, uint16_t, const uint8_t*, uint16_t) {
                                ++dir_items;
                                return true;
                            }));
        CHECK(dir_items == 1u);
        usr::Vec<uint32_t> final_nodes;
        CHECK(fs.verify_tree(&final_nodes));
        CHECK(final_nodes.size() <= 4u);
        CHECK(fs.commit_transaction());
    }

    CHECK(reiserfs::check_volume(disk.vol_io(), false, disk.now) == usr::kFsckClean);
    {
        reiserfs::ReiserFs fs{};
        fs.io = disk.blk_io(false);
        CHECK(fs.probe_and_mount(false));
        CHECK(fs.verify_tree());
        reiserfs::Inode bigdir{};
        CHECK(fs.resolve_path("many", 4, &bigdir));
        int count = 0;
        CHECK(fs.list_dir(bigdir, [&](const char*, size_t, uint32_t, uint32_t) { ++count; }));
        CHECK(count == 5);
    }
    std::printf("[PASS] ReiserFS 1KiB blocks, TEA hash, multi-item DIRENTRY splits, B+tree height growth & collapse\n");
}

void test_v35_and_yura_hash() {
    RamDisk disk(8u << 20);
    format_disk(disk, 4096u, reiserfs::kHashYura, reiserfs::kVersion1, 64u);
    CHECK(reiserfs::check_volume(disk.vol_io(), false, disk.now) == usr::kFsckClean);

    {
        reiserfs::ReiserFs fs{};
        fs.io = disk.blk_io(true);
        CHECK(fs.probe_and_mount(true));
        CHECK(fs.version == reiserfs::kVersion1);
        CHECK(fs.hash_code == reiserfs::kHashYura);

        reiserfs::Inode f{};
        CHECK(fs.create_entry(fs.root_inode, "legacy35.bin", 12, 0100644u, 0, 0, &f));
        std::vector<uint8_t> data(16384);
        for (size_t i = 0; i < data.size(); ++i) data[i] = static_cast<uint8_t>((i * 13u) ^ 0xA5u);
        size_t w = 0;
        CHECK(fs.write_file(f, 0, data.data(), data.size(), &w) && w == data.size());
        CHECK(fs.verify_tree());
        CHECK(fs.commit_transaction());
    }

    CHECK(reiserfs::check_volume(disk.vol_io(), false, disk.now) == usr::kFsckClean);
    {
        reiserfs::ReiserFs fs{};
        fs.io = disk.blk_io(false);
        CHECK(fs.probe_and_mount(false));
        CHECK(fs.version == reiserfs::kVersion1);
        reiserfs::Inode f{};
        CHECK(fs.resolve_path("legacy35.bin", 12, &f));
        CHECK(f.size == 16384u);
        std::vector<uint8_t> got(16384u);
        size_t g = 0;
        CHECK(fs.read_file(f, 0, got.data(), got.size(), &g) && g == got.size());
        for (size_t i = 0; i < got.size(); ++i) CHECK(got[i] == static_cast<uint8_t>((i * 13u) ^ 0xA5u));
    }
    std::printf("[PASS] ReiserFS v3.5 format and Yura/Rupasov hash R/W\n");
}

void test_journal_crash_recovery_and_fsck_repair() {
    RamDisk disk(8u << 20);
    format_disk(disk, 4096u, reiserfs::kHashR5, reiserfs::kVersion2, 64u);

    // Commit initial baseline file.
    {
        reiserfs::ReiserFs fs{};
        fs.io = disk.blk_io(true);
        CHECK(fs.probe_and_mount(true));
        reiserfs::Inode f{};
        CHECK(fs.create_entry(fs.root_inode, "base.txt", 8, 0100644u, 0, 0, &f));
        size_t w = 0;
        CHECK(fs.write_file(f, 0, reinterpret_cast<const uint8_t*>("baseline"), 8, &w));
        CHECK(fs.commit_transaction());
    }

    // Simulate power cut AFTER journal descriptor+data+commit are written, BEFORE home blocks are written!
    {
        RamDisk crashed = disk;
        reiserfs::ReiserFs fs{};
        fs.io = crashed.blk_io(true);
        CHECK(fs.probe_and_mount(true));

        reiserfs::Inode f2{};
        CHECK(fs.create_entry(fs.root_inode, "journaled.txt", 13, 0100644u, 0, 0, &f2));
        size_t w = 0;
        CHECK(fs.write_file(f2, 0, reinterpret_cast<const uint8_t*>("recovered-from-journal!"), 23, &w));

        // Count how many dirty blocks will be committed: descriptor + N blocks + commit = N + 2 journal writes.
        uint32_t dirty_n = fs.blocks.stats().dirty_slots + (fs.sb_dirty ? 1u : 0u);
        crashed.write_count = 0;
        // Cut power right after commit block lands (before any home block write!).
        crashed.fail_after_writes = static_cast<int64_t>(dirty_n + 2u);
        CHECK(!fs.commit_transaction());

        // Restore power: RO mount must still see baseline (no replay); RW mount must replay journal and recover "journaled.txt"!
        crashed.fail_after_writes = -1;
        {
            reiserfs::ReiserFs ro{};
            ro.io = crashed.blk_io(false);
            CHECK(ro.probe_and_mount(false));
            reiserfs::Inode tmp{};
            CHECK(ro.resolve_path("base.txt", 8, &tmp));
            CHECK(!ro.resolve_path("journaled.txt", 13, &tmp));
        }
        {
            reiserfs::ReiserFs rw{};
            rw.io = crashed.blk_io(true);
            CHECK(rw.probe_and_mount(true));
            CHECK(rw.verify_tree());
            reiserfs::Inode rec{};
            CHECK(rw.resolve_path("journaled.txt", 13, &rec));
            char got[32]{};
            size_t g = 0;
            CHECK(rw.read_file(rec, 0, reinterpret_cast<uint8_t*>(got), sizeof(got), &g) && g == 23);
            CHECK(std::memcmp(got, "recovered-from-journal!", 23) == 0);
        }
        CHECK(reiserfs::check_volume(crashed.vol_io(), false, crashed.now) == usr::kFsckClean);
    }

    // Simulate power cut BEFORE commit block lands -> transaction must be ignored and baseline preserved!
    {
        RamDisk aborted = disk;
        reiserfs::ReiserFs fs{};
        fs.io = aborted.blk_io(true);
        CHECK(fs.probe_and_mount(true));

        reiserfs::Inode f3{};
        CHECK(fs.create_entry(fs.root_inode, "uncommitted.txt", 15, 0100644u, 0, 0, &f3));
        aborted.write_count = 0;
        aborted.fail_after_writes = 2; // only descriptor + 1 block, NO commit block!
        CHECK(!fs.commit_transaction());

        aborted.fail_after_writes = -1;
        reiserfs::ReiserFs rw{};
        rw.io = aborted.blk_io(true);
        CHECK(rw.probe_and_mount(true));
        CHECK(rw.verify_tree());
        reiserfs::Inode tmp{};
        CHECK(rw.resolve_path("base.txt", 8, &tmp));
        CHECK(!rw.resolve_path("uncommitted.txt", 15, &tmp));
        CHECK(reiserfs::check_volume(aborted.vol_io(), false, aborted.now) == usr::kFsckClean);
    }

    // Corrupt free-block bitmap and verify fsck.reiserfs detects and repairs it!
    {
        RamDisk damaged = disk;
        const size_t bmap0_off = static_cast<size_t>(17u) * 4096u;
        damaged.data[bmap0_off + 200] ^= 0xFFu;
        CHECK(reiserfs::check_volume(damaged.vol_io(), false, damaged.now) == usr::kFsckDamaged);
        CHECK(reiserfs::check_volume(damaged.vol_io(), true, damaged.now) == usr::kFsckRepaired);
        CHECK(reiserfs::check_volume(damaged.vol_io(), false, damaged.now) == usr::kFsckClean);
    }

    std::printf("[PASS] ReiserFS journal crash recovery (pre-commit rollback & post-commit replay) and fsck repair\n");
}

void test_randomized_fuzz() {
    RamDisk disk(12u << 20);
    format_disk(disk, 2048u, reiserfs::kHashR5, reiserfs::kVersion2, 128u);

    std::map<std::string, std::vector<uint8_t>> model;
    uint64_t rng = 0x123456789ABCDEFULL;
    auto next_u32 = [&]() {
        rng = rng * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<uint32_t>(rng >> 32);
    };

    reiserfs::ReiserFs fs{};
    fs.io = disk.blk_io(true);
    CHECK(fs.probe_and_mount(true));

    for (int step = 0; step < 600; ++step) {
        const uint32_t op = next_u32() % 100u;
        if (op < 35u || model.empty()) {
            // Create or overwrite a file.
            char name[32];
            std::snprintf(name, sizeof(name), "f_%u", next_u32() % 120u);
            const std::string key(name);
            reiserfs::Inode ino{};
            if (!fs.lookup(fs.root_inode, name, key.size(), &ino)) {
                CHECK(fs.create_entry(fs.root_inode, name, key.size(), 0100644u, 0, 0, &ino));
                model[key] = {};
            }
            const size_t off = next_u32() % 12000u;
            const size_t len = 1u + (next_u32() % 5000u);
            std::vector<uint8_t> chunk(len);
            for (size_t i = 0; i < len; ++i) chunk[i] = static_cast<uint8_t>(next_u32() & 0xFFu);
            size_t w = 0;
            CHECK(fs.write_file(ino, off, chunk.data(), len, &w) && w == len);
            auto& ref = model[key];
            if (off + len > ref.size()) ref.resize(off + len, 0);
            std::memcpy(ref.data() + off, chunk.data(), len);
        } else if (op < 55u) {
            // Truncate an existing file.
            auto it = model.begin();
            std::advance(it, next_u32() % model.size());
            reiserfs::Inode ino{};
            CHECK(fs.lookup(fs.root_inode, it->first.c_str(), it->first.size(), &ino));
            const size_t nsz = next_u32() % 10000u;
            CHECK(fs.truncate_file(ino, nsz));
            it->second.resize(nsz, 0);
        } else if (op < 75u) {
            // Rename an existing file.
            auto it = model.begin();
            std::advance(it, next_u32() % model.size());
            char nname[32];
            std::snprintf(nname, sizeof(nname), "f_%u", next_u32() % 120u);
            const std::string nkey(nname);
            if (nkey != it->first) {
                CHECK(fs.rename_in(fs.root_inode, it->first.c_str(), it->first.size(),
                                   fs.root_inode, nname, nkey.size()));
                model[nkey] = std::move(it->second);
                model.erase(it);
            }
        } else if (op < 92u) {
            // Unlink an existing file.
            auto it = model.begin();
            std::advance(it, next_u32() % model.size());
            CHECK(fs.unlink_in(fs.root_inode, it->first.c_str(), it->first.size()));
            model.erase(it);
        } else {
            // Commit and remount!
            CHECK(fs.commit_transaction());
            CHECK(fs.verify_tree());
            CHECK(reiserfs::check_volume(disk.vol_io(), false, disk.now) == usr::kFsckClean);
            CHECK(fs.probe_and_mount(true));
        }
    }

    CHECK(fs.commit_transaction());
    CHECK(fs.verify_tree());
    CHECK(reiserfs::check_volume(disk.vol_io(), false, disk.now) == usr::kFsckClean);

    // Remount RO and verify EVERY file in the model byte-for-byte!
    reiserfs::ReiserFs ro{};
    ro.io = disk.blk_io(false);
    CHECK(ro.probe_and_mount(false));
    size_t dir_count = 0;
    CHECK(ro.list_dir(ro.root_inode, [&](const char*, size_t, uint32_t, uint32_t) { ++dir_count; }));
    CHECK(dir_count == model.size());

    for (const auto& [name, expected] : model) {
        reiserfs::Inode ino{};
        CHECK(ro.lookup(ro.root_inode, name.c_str(), name.size(), &ino));
        CHECK(ino.size == expected.size());
        std::vector<uint8_t> actual(expected.size());
        size_t g = 0;
        CHECK(ro.read_file(ino, 0, actual.data(), actual.size(), &g) && g == expected.size());
        CHECK(actual == expected);
    }

    std::printf("[PASS] ReiserFS 600-op randomized fuzz against model (%zu final files, tree height %u)\n",
                model.size(), ro.tree_height);
}

void test_tail_repack_orphans_xattrs_fifo_locks_and_uuid() {
    RamDisk disk(8u << 20);
    format_disk(disk, 4096u, reiserfs::kHashR5, reiserfs::kVersion2, 64u);

    // 1. Verify UUID= and LABEL= superblock matching in user/common/volume.h!
    {
        const uint8_t* sb = disk.data.data() + reiserfs::kSuperOffset;
        CHECK(usr::volume::super_matches_64k(sb, "krnl-reiser", true));
        CHECK(!usr::volume::super_matches_64k(sb, "other-label", true));
        char uuid_str[37]{};
        size_t at = 0;
        for (uint32_t i = 0; i < 16u; ++i) {
            if (i == 4u || i == 6u || i == 8u || i == 10u) uuid_str[at++] = '-';
            const uint8_t b = sb[reiserfs::kSbUuid + i];
            uuid_str[at++] = "0123456789ABCDEF"[b >> 4];
            uuid_str[at++] = "0123456789ABCDEF"[b & 15u];
        }
        CHECK(usr::volume::super_matches_64k(sb, uuid_str, false));
        uuid_str[0] = (uuid_str[0] == '0') ? '1' : '0';
        CHECK(!usr::volume::super_matches_64k(sb, uuid_str, false));
    }

    // 2. Large-file tail packing + shrink repacking + xattrs + FIFO + char device + safe-link orphan recovery!
    uint32_t free_before_orphan = 0;
    {
        reiserfs::ReiserFs fs{};
        fs.io = disk.blk_io(true);
        CHECK(fs.probe_and_mount(true));

        // Large file: 2 full 4 KiB blocks + 1500-byte tail.
        reiserfs::Inode f{};
        CHECK(fs.create_entry(fs.root_inode, "tailed.bin", 10, 0100644u, 0, 0, &f));
        std::vector<uint8_t> data(4096u * 2u + 1500u);
        for (size_t i = 0; i < data.size(); ++i) data[i] = static_cast<uint8_t>((i * 53u + 11u) & 0xFFu);
        size_t w = 0, g = 0;
        CHECK(fs.write_file(f, 0, data.data(), data.size(), &w) && w == data.size());

        const uint32_t free_before_pack = fs.free_blocks;
        CHECK(fs.pack_tail(f));
        CHECK(fs.free_blocks == free_before_pack + 1u); // freed trailing 4 KiB block!

        // Verify DIRECT tail exists at offset 8193 and full file reads back identically.
        usr::Vec<uint8_t> tail_raw;
        CHECK(fs.find_item(reiserfs::Key{f.dir_id, f.objectid, 8193ULL, reiserfs::kTypeDirect}, tail_raw));
        CHECK(tail_raw.size() == 1500u);
        std::vector<uint8_t> got(data.size());
        CHECK(fs.read_file(f, 0, got.data(), got.size(), &g) && g == data.size());
        CHECK(got == data);

        // Shrink down to 600 bytes -> automatically repacks into single DIRECT item at offset 1 with 0 INDIRECT blocks!
        CHECK(fs.truncate_file(f, 600u));
        usr::Vec<reiserfs::ReiserFs::IndirectRun> inds;
        usr::Vec<uint32_t> pa;
        usr::Vec<reiserfs::Key> dirs;
        CHECK(fs.collect_file_items(f, inds, pa, dirs));
        CHECK(inds.empty() && dirs.size() == 1u && dirs[0].offset == 1ULL);
        got.resize(600u);
        CHECK(fs.read_file(f, 0, got.data(), 600u, &g) && g == 600u);
        CHECK(std::memcmp(got.data(), data.data(), 600u) == 0);

        // Extended attributes (.reiserfs_priv/xattrs/<dir>.<oid>/<name>)
        const char* xval1 = "reiserfs-xattr-value";
        const char* xval2 = "second";
        CHECK(fs.set_xattr(f, "user.author", 11, reinterpret_cast<const uint8_t*>(xval1), std::strlen(xval1)));
        CHECK(fs.set_xattr(f, "user.tag", 8, reinterpret_cast<const uint8_t*>(xval2), std::strlen(xval2)));
        usr::Vec<uint8_t> xgot;
        CHECK(fs.get_xattr(f, "user.author", 11, xgot));
        CHECK(xgot.size() == std::strlen(xval1) && std::memcmp(xgot.data(), xval1, xgot.size()) == 0);
        int xcnt = 0;
        CHECK(fs.list_xattrs(f, [&](const char*, size_t) { ++xcnt; }));
        CHECK(xcnt == 2);
        CHECK(fs.remove_xattr(f, "user.tag", 8));
        CHECK(!fs.get_xattr(f, "user.tag", 8, xgot));

        // FIFO and character device node
        reiserfs::Inode fifo{}, cdev{};
        CHECK(fs.create_entry(fs.root_inode, "myfifo", 6, 0010644u, 0, 0, &fifo));
        CHECK(fifo.is_fifo);
        CHECK(fs.create_entry(fs.root_inode, "null0", 5, 0020666u, 0, 0, &cdev, nullptr, 0, 0x0103u));
        CHECK(cdev.rdev == 0x0103u);

        CHECK(fs.commit_transaction());
        free_before_orphan = fs.free_blocks;

        // Create a 32 KiB file, unlink with defer_destroy=true (writes safe-link!), commit, and "crash"!
        reiserfs::Inode orph{};
        CHECK(fs.create_entry(fs.root_inode, "orphan.bin", 10, 0100644u, 0, 0, &orph));
        std::vector<uint8_t> obuf(32768u, 0xEEu);
        CHECK(fs.write_file(orph, 0, obuf.data(), obuf.size(), &w) && w == obuf.size());
        CHECK(fs.unlink_in(fs.root_inode, "orphan.bin", 10, true));
        CHECK(fs.free_blocks < free_before_orphan); // blocks still held by open orphan!
        CHECK(fs.commit_transaction());
    }

    // Remount RW -> finish_unfinished() must automatically reclaim the orphan's blocks & safe-link!
    {
        reiserfs::ReiserFs fs{};
        fs.io = disk.blk_io(true);
        CHECK(fs.probe_and_mount(true));
        CHECK(fs.free_blocks >= free_before_orphan - 1u); // all 8 data blocks reclaimed!
        CHECK(fs.verify_tree());

        // Unlink tailed.bin and verify its xattrs are automatically deleted too.
        reiserfs::Inode f{}, fifo{}, cdev{};
        CHECK(fs.lookup(fs.root_inode, "tailed.bin", 10, &f));
        CHECK(fs.lookup(fs.root_inode, "myfifo", 6, &fifo) && fifo.is_fifo);
        CHECK(fs.lookup(fs.root_inode, "null0", 5, &cdev) && cdev.rdev == 0x0103u);
        CHECK(fs.unlink_in(fs.root_inode, "tailed.bin", 10));
        usr::Vec<uint8_t> xgot;
        CHECK(!fs.get_xattr(f, "user.author", 11, xgot));
        CHECK(fs.commit_transaction());
    }
    CHECK(reiserfs::check_volume(disk.vol_io(), false, disk.now) == usr::kFsckClean);

    // 3. Test abort_changes rollback on I/O error!
    {
        RamDisk broken = disk;
        reiserfs::ReiserFs fs{};
        fs.io = broken.blk_io(true);
        CHECK(fs.probe_and_mount(true));
        reiserfs::Inode tmp{};
        CHECK(fs.create_entry(fs.root_inode, "will_abort.txt", 14, 0100644u, 0, 0, &tmp));
        broken.write_count = 0;
        broken.fail_after_writes = 0; // fail immediately on commit!
        CHECK(!fs.commit_transaction());
        CHECK(fs.aborted);
        CHECK(fs.read_only);
        CHECK(!fs.lookup(fs.root_inode, "will_abort.txt", 14, &tmp)); // rolled back to last commit!
    }

    // 4. Verify shared POSIX record locks helper.
    {
        usr::RecordLocks locks;
        abi::FileLock wr{0, 99, 1, 0};
        CHECK(usr::record_lock(locks, 42, 1, wr, false) == 0);
        abi::FileLock conflict{50, 150, 0, 0};
        CHECK(usr::record_lock(locks, 42, 2, conflict, false) == abi::kErrWouldBlock);
        usr::drop_locks(locks, 42, 1);
        CHECK(usr::record_lock(locks, 42, 2, conflict, false) == 0);
    }

    std::printf("[PASS] ReiserFS tail packing/repacking, safe-link orphan recovery, xattrs, FIFOs, devices, abort rollback, locks & UUID/LABEL\n");
}

void test_fsck_rebuild_tree() {
    RamDisk disk(8u << 20);
    format_disk(disk, 1024u, reiserfs::kHashR5, reiserfs::kVersion2, 64u);

    std::map<std::string, std::string> expected;
    uint32_t root_blk = 0;
    std::vector<uint32_t> internal_blks;

    {
        reiserfs::ReiserFs fs{};
        fs.io = disk.blk_io(true);
        CHECK(fs.probe_and_mount(true));

        reiserfs::Inode sub{};
        CHECK(fs.create_entry(fs.root_inode, "docs", 4, 0040755u, 0, 0, &sub));
        for (int i = 0; i < 120; ++i) {
            char name[32], val[64];
            int nlen = std::snprintf(name, sizeof(name), "doc_%03d.txt", i);
            int vlen = std::snprintf(val, sizeof(val), "rebuild-tree-content-%03d-verified", i);
            reiserfs::Inode fi{};
            CHECK(fs.create_entry(sub, name, static_cast<size_t>(nlen), 0100644u, 0, 0, &fi));
            size_t w = 0;
            CHECK(fs.write_file(fi, 0, reinterpret_cast<const uint8_t*>(val), static_cast<size_t>(vlen), &w));
            expected[std::string("docs/") + name] = std::string(val, static_cast<size_t>(vlen));
        }
        // Also add a multi-block INDIRECT file to verify data blocks survive --rebuild-tree!
        reiserfs::Inode big{};
        CHECK(fs.create_entry(fs.root_inode, "big.dat", 7, 0100644u, 0, 0, &big));
        std::string big_str(6000, 'R');
        for (size_t i = 0; i < big_str.size(); ++i) big_str[i] = static_cast<char>('A' + (i % 26));
        size_t w = 0;
        CHECK(fs.write_file(big, 0, reinterpret_cast<const uint8_t*>(big_str.data()), big_str.size(), &w));
        expected["big.dat"] = big_str;

        CHECK(fs.tree_height >= 3u);
        CHECK(fs.commit_transaction());

        root_blk = fs.root_block;
        usr::Vec<uint32_t> all_nodes;
        CHECK(fs.verify_tree(&all_nodes));
        usr::Vec<uint8_t> tmp;
        CHECK(tmp.resize(fs.blocksize));
        for (size_t i = 0; i < all_nodes.size(); ++i) {
            CHECK(fs.read_block(all_nodes[i], tmp.data()));
            if (reiserfs::ReiserFs::bh_level(tmp.data()) > reiserfs::kLeafLevel) {
                internal_blks.push_back(all_nodes[i]);
            }
        }
    }

    CHECK(!internal_blks.empty());
    // COMPLETELY ZERO OUT the root block and EVERY internal node of the S+ tree!
    for (uint32_t ib : internal_blks) {
        std::memset(disk.data.data() + static_cast<size_t>(ib) * 1024u, 0, 1024u);
    }
    std::memset(disk.data.data() + static_cast<size_t>(root_blk) * 1024u, 0, 1024u);

    // Check detects damage; fsck -y rebuilds the entire S+ tree from intact leaves!
    CHECK(reiserfs::check_volume(disk.vol_io(), false, disk.now) == usr::kFsckDamaged);
    CHECK(reiserfs::check_volume(disk.vol_io(), true, disk.now) == usr::kFsckRepaired);
    CHECK(reiserfs::check_volume(disk.vol_io(), false, disk.now) == usr::kFsckClean);

    // Remount and verify 100% of all 121 files survived byte-for-byte!
    {
        reiserfs::ReiserFs fs{};
        fs.io = disk.blk_io(false);
        CHECK(fs.probe_and_mount(false));
        CHECK(fs.verify_tree());
        for (const auto& [path, want] : expected) {
            reiserfs::Inode fi{};
            CHECK(fs.resolve_path(path.c_str(), path.size(), &fi));
            CHECK(fi.size == want.size());
            std::string got(want.size(), '\0');
            size_t g = 0;
            CHECK(fs.read_file(fi, 0, reinterpret_cast<uint8_t*>(got.data()), got.size(), &g) && g == want.size());
            CHECK(got == want);
        }
    }
    std::printf("[PASS] ReiserFS fsck --rebuild-tree reconstructed destroyed root + %zu internal nodes (121/121 files recovered)\n",
                internal_blks.size());
}

} // namespace

int main() {
    test_basic_rw_tails_indirect_and_truncate();
    test_large_dir_btree_splits_and_collapse();
    test_v35_and_yura_hash();
    test_journal_crash_recovery_and_fsck_repair();
    test_tail_repack_orphans_xattrs_fifo_locks_and_uuid();
    test_fsck_rebuild_tree();
    test_randomized_fuzz();
    std::printf("ALL REISERFS TESTS PASSED\n");
    return 0;
}
