// mkfs.btrfs: makes a btrfs file system on one device
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/block_dev.h"
#include "common/mem.h"
#include "libc/getopt.h"
#include "libc/time.h"
#include "mkfs_btrfs.h"

namespace {

int usage() {
    fprintf(stderr, "usage: mkfs.btrfs [-L label] [-n node-size] [-s sector-size] [-c crc32c|xxhash|sha256|blake2] [-m single|dup]\n"
                    "                  [-d single|dup] [-O [^]feature] [-b size] [-f] [-q] device\n"
                    "  -f: also where there is a file system\n"
                    "  features, both on: free-space-tree, block-group-tree\n"
                    "  sizes in bytes, or with K, M, G or T suffix\n");
    return 1;
}

bool parse_profile(const char* s, uint16_t* copies) {
    *copies = strcmp(s, "dup") == 0 ? 2 : 1;
    return *copies == 2 || strcmp(s, "single") == 0;
}

bool parse_feature(const char* s, btrfs::MakeParams& p) {
    const bool on = *s != '^';
    if (!on) ++s;
    if (strcmp(s, "block-group-tree") == 0) p.block_group_tree = on;
    else if (strcmp(s, "free-space-tree") != 0) return false;
    else if ((p.free_space_tree = on) == false) p.block_group_tree = false;
    return true;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    btrfs::MakeParams p;
    bool force = false, quiet = false, is_bytes = false;
    uint64_t v = 0;
    for (int c; (c = getopt(argc, argv, "L:n:s:c:m:d:O:b:fqh")) != -1;) {
        bool ok = true;
        switch (c) {
        case 'L': p.label = optarg, ok = strlen(optarg) < btrfs::kSuperLabelSize; break;
        case 'n': ok = usr::parse_size(optarg, &v, &is_bytes) && v <= 65536u, p.nodesize = static_cast<uint32_t>(v); break;
        case 's': ok = usr::parse_size(optarg, &v, &is_bytes) && v <= 65536u, p.sectorsize = static_cast<uint32_t>(v); break;
        case 'c':
            if (strcmp(optarg, "crc32c") == 0) p.csum_type = btrfs::kCsumTypeCrc32c;
            else if (strcmp(optarg, "xxhash") == 0) p.csum_type = btrfs::kCsumTypeXxh64;
            else if (strcmp(optarg, "sha256") == 0) p.csum_type = btrfs::kCsumTypeSha256;
            else if (strcmp(optarg, "blake2") == 0 || strcmp(optarg, "blake2b") == 0) p.csum_type = btrfs::kCsumTypeBlake2;
            else ok = false;
            break;
        case 'm': ok = parse_profile(optarg, &p.metadata_copies); break;
        case 'd': ok = parse_profile(optarg, &p.data_copies); break;
        case 'O': ok = parse_feature(optarg, p); break;
        case 'b': ok = usr::parse_size(optarg, &p.bytes, &is_bytes); break;
        case 'f': force = true; break;
        case 'q': quiet = true; break;
        default: ok = false;
        }
        if (!ok) return usage();
    }
    if (argc - optind != 1) return usage();
    const char* const path = argv[optind];
    if (p.nodesize < p.sectorsize) p.nodesize = p.sectorsize;

    usr::BlockDev d;
    if (!d.open_or_tell("mkfs.btrfs", path, true) || (!force && !d.may_overwrite("mkfs.btrfs", path, "-f"))) return 1;
    if (p.bytes == 0) p.bytes = d.bytes;
    if (p.bytes == 0 || (d.bytes != 0 && p.bytes > d.bytes)) {
        fprintf(stderr, "mkfs.btrfs: %s: %s\n", path, p.bytes ? "is smaller than that" : "unknown size, give one with -b");
        return 1;
    }
    p.now = static_cast<uint64_t>(time(nullptr));
    p.random = [](void*, uint8_t* out, size_t len) { return usr::read_entropy(out, len); };

    const usr::VolumeIo io = d.io();
    void* const memory = usr::malloc(sizeof(btrfs::Maker));
    if (!memory) {
        fprintf(stderr, "mkfs.btrfs: not enough memory\n");
        return 1;
    }
    auto* const m = new (memory) btrfs::Maker{io, p};
    const char* error = m->plan();
    if (!error) error = m->write();
    if (!d.finish() && !error) error = "cannot flush the drive";
    if (!error && !quiet) {
        const uint8_t* const u = m->fs.fsid;
        printf("%s: btrfs, %llu bytes, nodes of %u bytes, metadata %s, data %s\nUUID ", path, static_cast<unsigned long long>(m->fs.total_bytes), p.nodesize,
               p.metadata_copies == 2 ? "dup" : "single", p.data_copies == 2 ? "dup" : "single");
        for (int i = 0; i < 16; ++i) printf(i == 4 || i == 6 || i == 8 || i == 10 ? "-%02x" : "%02x", u[i]);
        printf("\n");
    }
    if (error) fprintf(stderr, "mkfs.btrfs: %s: %s\n", path, error);
    usr::destroy(m);
    return error != nullptr;
}
