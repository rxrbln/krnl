// Host driver for cross-checking krnl ReiserFS against host reiserfsprogs (mkreiserfs, reiserfsck, debugreiserfs)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

#include "fs/reiserfs-srv/reiserfs.h"
#include "user/ext2bin/mkfs_reiserfs.h"
#include "user/ext2bin/fsck_reiserfs.h"

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void  free(void* p) { std::free(p); }
} // namespace usr

namespace {

struct FileDisk {
    int fd = -1;
    uint64_t bytes = 0;
    uint64_t now = 1767225600ULL;

    bool open_img(const char* path, bool rw) {
        fd = ::open(path, rw ? O_RDWR : O_RDONLY);
        if (fd < 0) return false;
        struct stat st{};
        if (::fstat(fd, &st) != 0) return false;
        bytes = static_cast<uint64_t>(st.st_size);
        return true;
    }

    ~FileDisk() {
        if (fd >= 0) ::close(fd);
    }

    bool read(uint64_t off, uint8_t* out, size_t len) const {
        size_t done = 0;
        while (done < len) {
            const ssize_t r = ::pread(fd, out + done, len - done, static_cast<off_t>(off + done));
            if (r <= 0) return false;
            done += static_cast<size_t>(r);
        }
        return true;
    }

    bool write(uint64_t off, const uint8_t* in, size_t len) const {
        size_t done = 0;
        while (done < len) {
            const ssize_t w = ::pwrite(fd, in + done, len - done, static_cast<off_t>(off + done));
            if (w <= 0) return false;
            done += static_cast<size_t>(w);
        }
        return true;
    }

    usr::VolumeIo vol_io() {
        return usr::VolumeIo{
            this,
            [](void* c, uint64_t off, void* buf, size_t len) {
                return static_cast<FileDisk*>(c)->read(off, static_cast<uint8_t*>(buf), len);
            },
            [](void* c, uint64_t off, const void* buf, size_t len) {
                return static_cast<FileDisk*>(c)->write(off, static_cast<const uint8_t*>(buf), len);
            },
            [](void*, const char* s, size_t n) { std::fprintf(stderr, "%.*s\n", static_cast<int>(n), s); },
        };
    }

    reiserfs::BlockIo blk_io(bool rw) {
        return reiserfs::BlockIo{
            this,
            [](void* c, uint64_t off, uint8_t* out, size_t len) {
                return static_cast<FileDisk*>(c)->read(off, out, len);
            },
            rw ? [](void* c, uint64_t off, const uint8_t* in, size_t len) {
                return static_cast<FileDisk*>(c)->write(off, in, len);
            } : nullptr,
            [](void* c) { return ::fsync(static_cast<FileDisk*>(c)->fd) == 0; },
            [](void* c) { return static_cast<FileDisk*>(c)->now++; },
            [](void*, const char* msg) { std::fprintf(stderr, "%s\n", msg); },
        };
    }
};

#define MUST(cond)                                                                       \
    do {                                                                                 \
        if (!(cond)) {                                                                   \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            return 1;                                                                    \
        }                                                                                \
    } while (0)

int cmd_mkfs(const char* path, const char* ver_str, const char* hash_str, uint32_t bs) {
    FileDisk d;
    MUST(d.open_img(path, true));
    reiserfs::MakeParams p{};
    p.bytes = d.bytes;
    p.blocksize = bs;
    p.version = (std::strcmp(ver_str, "3.5") == 0) ? reiserfs::kVersion1 : reiserfs::kVersion2;
    if (std::strcmp(hash_str, "tea") == 0) p.hash_code = reiserfs::kHashTea;
    else if (std::strcmp(hash_str, "rupasov") == 0) p.hash_code = reiserfs::kHashYura;
    else p.hash_code = reiserfs::kHashR5;
    p.label = "krnl-interop";
    p.now = d.now;
    const char* err = reiserfs::make_volume(d.vol_io(), p);
    if (err) {
        std::fprintf(stderr, "mkfs error: %s\n", err);
        return 1;
    }
    return 0;
}

int cmd_populate(const char* path) {
    FileDisk d;
    MUST(d.open_img(path, true));
    reiserfs::ReiserFs fs{};
    fs.io = d.blk_io(true);
    MUST(fs.probe_and_mount(true));
    MUST(!fs.read_only);

    // 1. Small tail-packed file + UTF-8 filename + 16/17/48-byte names (multi-block TEA & >40B Yura).
    reiserfs::Inode f1{};
    const char* u8 = "Gr\xC3\xB6\xC3\x9F" "e \xE2\x82\xAC.txt";
    MUST(fs.create_entry(fs.root_inode, u8, std::strlen(u8), 0100644u, 1000u, 1000u, &f1));
    const char* s1 = "hello from krnl reiserfs!";
    size_t w = 0;
    MUST(fs.write_file(f1, 0, reinterpret_cast<const uint8_t*>(s1), std::strlen(s1), &w) && w == std::strlen(s1));
    const char* long_names[] = {
        "0123456789abcdef",
        "0123456789abcdefX",
        "long_filename_over_forty_characters_0123456789ab",
    };
    for (const char* ln : long_names) {
        reiserfs::Inode fl{};
        MUST(fs.create_entry(fs.root_inode, ln, std::strlen(ln), 0100644u, 0, 0, &fl));
    }

    // 2. Large file with indirect blocks + packed tail (2.3 blocks).
    reiserfs::Inode f2{};
    MUST(fs.create_entry(fs.root_inode, "tailed.bin", 10, 0100644u, 0, 0, &f2));
    std::vector<uint8_t> big(fs.blocksize * 2u + 777u);
    for (size_t i = 0; i < big.size(); ++i) big[i] = static_cast<uint8_t>((i * 41u + 3u) & 0xFFu);
    MUST(fs.write_file(f2, 0, big.data(), big.size(), &w) && w == big.size());
    MUST(fs.pack_tail(f2));

    // 3. Sparse file with hole.
    reiserfs::Inode f3{};
    MUST(fs.create_entry(fs.root_inode, "sparse.bin", 10, 0100644u, 0, 0, &f3));
    std::vector<uint8_t> chunk(fs.blocksize, 0x5Au);
    MUST(fs.write_file(f3, fs.blocksize * 4u, chunk.data(), chunk.size(), &w) && w == chunk.size());

    // 4. Hard link, symlink, FIFO, char device.
    reiserfs::Inode sub{}, sym{}, fifo{}, cdev{};
    MUST(fs.create_entry(fs.root_inode, "sub", 3, 0040755u, 0, 0, &sub));
    MUST(fs.link_entry(f1, sub, "hardlink.txt", 12));
    MUST(fs.create_entry(sub, "link", 4, 0120777u, 0, 0, &sym, "../tailed.bin", 13));
    MUST(fs.create_entry(sub, "pipe", 4, 0010644u, 0, 0, &fifo));
    MUST(fs.create_entry(sub, "null", 4, 0020666u, 0, 0, &cdev, nullptr, 0, 0x0103u));

    // 5. Many files in one directory (forces multi-item DIRENTRY splits + B+tree splits, then partial delete).
    reiserfs::Inode many{};
    MUST(fs.create_entry(fs.root_inode, "many", 4, 0040755u, 0, 0, &many));
    for (int i = 0; i < 260; ++i) {
        char nm[32], pl[64];
        int nl = std::snprintf(nm, sizeof(nm), "file_%04d.txt", i);
        int pln = std::snprintf(pl, sizeof(pl), "payload-%04d-check", i);
        reiserfs::Inode fi{};
        MUST(fs.create_entry(many, nm, static_cast<size_t>(nl), 0100644u, 0, 0, &fi));
        MUST(fs.write_file(fi, 0, reinterpret_cast<const uint8_t*>(pl), static_cast<size_t>(pln), &w));
    }
    for (int i = 0; i < 200; ++i) {
        char nm[32];
        int nl = std::snprintf(nm, sizeof(nm), "file_%04d.txt", i);
        MUST(fs.unlink_in(many, nm, static_cast<size_t>(nl)));
    }

    // 6. Cross-directory rename of directory.
    reiserfs::Inode d2{}, mv{};
    MUST(fs.create_entry(fs.root_inode, "dst", 3, 0040755u, 0, 0, &d2));
    MUST(fs.create_entry(sub, "moveme", 6, 0040755u, 0, 0, &mv));
    MUST(fs.rename_in(sub, "moveme", 6, d2, "moved", 5));

    MUST(fs.verify_tree());
    MUST(fs.commit_transaction());
    return 0;
}

int cmd_verify(const char* path) {
    FileDisk d;
    MUST(d.open_img(path, false));
    reiserfs::ReiserFs fs{};
    fs.io = d.blk_io(false);
    MUST(fs.probe_and_mount(false));
    MUST(fs.verify_tree());
    reiserfs::Inode f2{};
    MUST(fs.resolve_path("tailed.bin", 10, &f2));
    const size_t expect_sz = fs.blocksize * 2u + 777u;
    MUST(f2.size == expect_sz);
    std::vector<uint8_t> got(expect_sz);
    size_t g = 0;
    MUST(fs.read_file(f2, 0, got.data(), got.size(), &g) && g == expect_sz);
    for (size_t i = 0; i < expect_sz; ++i) {
        MUST(got[i] == static_cast<uint8_t>((i * 41u + 3u) & 0xFFu));
    }
    return 0;
}

int cmd_damage_root(const char* path) {
    FileDisk d;
    MUST(d.open_img(path, true));
    reiserfs::ReiserFs fs{};
    fs.io = d.blk_io(false);
    MUST(fs.probe_and_mount(false));
    std::vector<uint8_t> zeros(fs.blocksize, 0);
    MUST(d.write(static_cast<uint64_t>(fs.root_block) * fs.blocksize, zeros.data(), zeros.size()));
    return 0;
}

int cmd_dirty_journal(const char* path) {
    FileDisk d;
    MUST(d.open_img(path, true));
    struct CutCtx {
        FileDisk* d;
        uint64_t j_lo = 0, j_hi = 0;
        bool drop_home = false;
    } cut{&d, 0, 0, false};

    reiserfs::ReiserFs fs{};
    fs.io = reiserfs::BlockIo{
        &cut,
        [](void* c, uint64_t off, uint8_t* out, size_t len) {
            return static_cast<CutCtx*>(c)->d->read(off, out, len);
        },
        [](void* c, uint64_t off, const uint8_t* in, size_t len) {
            auto* ctx = static_cast<CutCtx*>(c);
            if (ctx->drop_home && (off < ctx->j_lo || off >= ctx->j_hi)) return true;
            return ctx->d->write(off, in, len);
        },
        [](void* c) { return ::fsync(static_cast<CutCtx*>(c)->d->fd) == 0; },
        [](void* c) { return static_cast<CutCtx*>(c)->d->now++; },
        [](void*, const char* msg) { std::fprintf(stderr, "%s\n", msg); },
    };
    MUST(fs.probe_and_mount(true));
    cut.j_lo = static_cast<uint64_t>(fs.j_start) * fs.blocksize;
    cut.j_hi = static_cast<uint64_t>(fs.j_start + fs.j_size + 1u) * fs.blocksize;

    reiserfs::Inode jf{};
    MUST(fs.create_entry(fs.root_inode, "journaled.txt", 13, 0100644u, 0, 0, &jf));
    const char* msg = "replayed-by-host-reiserfsck";
    size_t w = 0;
    MUST(fs.write_file(jf, 0, reinterpret_cast<const uint8_t*>(msg), std::strlen(msg), &w));
    cut.drop_home = true;
    MUST(fs.commit_transaction());
    return 0;
}

int cmd_fsck(const char* path, bool repair, bool rebuild) {
    FileDisk d;
    MUST(d.open_img(path, repair || rebuild));
    const int rc = reiserfs::check_volume(d.vol_io(), repair, d.now, rebuild);
    return (rc == usr::kFsckClean || rc == usr::kFsckRepaired) ? 0 : rc;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 3) return 2;
    const std::string cmd = argv[1];
    if (cmd == "mkfs" && argc == 6) {
        return cmd_mkfs(argv[2], argv[3], argv[4], static_cast<uint32_t>(std::atoi(argv[5])));
    }
    if (cmd == "populate") return cmd_populate(argv[2]);
    if (cmd == "verify") return cmd_verify(argv[2]);
    if (cmd == "damage-root") return cmd_damage_root(argv[2]);
    if (cmd == "dirty-journal") return cmd_dirty_journal(argv[2]);
    if (cmd == "fsck") return cmd_fsck(argv[2], false, false);
    if (cmd == "repair") return cmd_fsck(argv[2], true, false);
    if (cmd == "rebuild") return cmd_fsck(argv[2], true, true);
    return 2;
}
