// mkfs.ext2: create an ext2 filesystem on a block device served by blk-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/block_dev.h"
#include "libc/getopt.h"
#include "libc/stdio.h"
#include "libc/stdlib.h"
#include "libc/string.h"
#include "libc/time.h"
#include "mkfs_ext2.h"

namespace {

void usage() {
    fprintf(stderr, "usage: mkfs.ext2 [-b block-size] [-N inodes] [-i bytes-per-inode] [-I inode-size]\n"
                    "                 [-L label] [-m reserved-percent] [-O sparse_super] [-F] [-q] device [blocks]\n"
                    "  blocks: count of filesystem blocks, or a size with K, M, G or T suffix\n");
}

// A plain number counts blocks, a K/M/G/T suffix gives the size in bytes.
bool parse_blocks(const char* s, uint32_t block_size, uint64_t* out) {
    bool is_bytes = false;
    if (!usr::parse_size(s, out, &is_bytes)) return false;
    if (is_bytes) *out /= block_size;
    return *out != 0;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    mkext2::Params p;
    bool force = false, quiet = false;
    const char* blocks_arg = nullptr;
    for (int c; (c = getopt(argc, argv, "b:N:i:I:L:m:O:Fqh")) != -1;) {
        uint32_t v = 0;
        switch (c) {
        case 'b':
            if (!usr::parse_num(optarg, 1024, 4096, &p.block_size)) { usage(); return 1; }
            break;
        case 'N':
            if (!usr::parse_num(optarg, 1, 0xFFFFFFFFu, &p.inodes)) { usage(); return 1; }
            break;
        case 'i':
            if (!usr::parse_num(optarg, 1024, 67108864, &p.bytes_per_inode)) { usage(); return 1; }
            break;
        case 'I':
            if (!usr::parse_num(optarg, 128, 256, &v)) { usage(); return 1; }
            p.inode_size = static_cast<uint16_t>(v);
            break;
        case 'L':
            if (strlen(optarg) > ext2::kVolumeNameLen) {
                fprintf(stderr, "mkfs.ext2: label longer than %u bytes\n", static_cast<unsigned>(ext2::kVolumeNameLen));
                return 1;
            }
            p.label = optarg;
            break;
        case 'm':
            if (!usr::parse_num(optarg, 0, 50, &p.reserved_pct)) { usage(); return 1; }
            break;
        case 'O':
            if (strcmp(optarg, "sparse_super") == 0) p.sparse_super = true;
            else if (strcmp(optarg, "^sparse_super") == 0 || strcmp(optarg, "none") == 0) p.sparse_super = false;
            else { fprintf(stderr, "mkfs.ext2: unsupported feature '%s'\n", optarg); return 1; }
            break;
        case 'F': force = true; break;
        case 'q': quiet = true; break;
        default: usage(); return 1;
        }
    }
    if (optind >= argc || argc - optind > 2) {
        usage();
        return 1;
    }
    const char* path = argv[optind];
    if (argc - optind == 2) blocks_arg = argv[optind + 1];
    if (blocks_arg && !parse_blocks(blocks_arg, p.block_size, &p.blocks)) {
        fprintf(stderr, "mkfs.ext2: invalid block count '%s'\n", blocks_arg);
        return 1;
    }

    usr::BlockDev d;
    if (!d.open_or_tell("mkfs.ext2", path, true)) return 1;
    p.dev_bytes = d.bytes;

    if (!force && !d.may_overwrite("mkfs.ext2", path, "-F")) return 1;
    if (!usr::read_entropy(p.uuid, sizeof(p.uuid))) {
        fprintf(stderr, "mkfs.ext2: cannot read /dev/urandom for the UUID\n");
        return 1;
    }
    p.now = static_cast<uint32_t>(time(nullptr));

    mkext2::Layout l;
    mkext2::Err e = mkext2::plan(p, l);
    if (e != mkext2::Err::kOk) {
        fprintf(stderr, "mkfs.ext2: %s: %s\n", path, mkext2::err_str(e));
        return 1;
    }
    if (!quiet) {
        printf("%s: %u blocks of %u bytes, %u inodes of %u bytes, %u groups\n"
               "%u blocks and %u inodes per group, %u reserved blocks, features: filetype%s\n",
               path, l.blocks_count, l.block_size, l.inodes_count, static_cast<unsigned>(l.inode_size), l.groups,
               l.blocks_per_group, l.inodes_per_group, l.reserved_blocks, l.sparse_super ? " sparse_super" : "");
    }
    const usr::VolumeIo io = d.io();
    e = mkext2::format(p, l, io);
    if (!d.finish() && e == mkext2::Err::kOk) e = mkext2::Err::kIo;
    if (e != mkext2::Err::kOk) {
        fprintf(stderr, "mkfs.ext2: %s: %s\n", path, mkext2::err_str(e));
        return 1;
    }
    return 0;
}
