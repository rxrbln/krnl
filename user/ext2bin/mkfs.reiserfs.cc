// mkfs.reiserfs: creates a ReiserFS v3.6 (or v3.5) file system
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/block_dev.h"
#include "libc/getopt.h"
#include "libc/time.h"
#include "mkfs_reiserfs.h"

namespace {

int usage() {
    fprintf(stderr, "usage: mkfs.reiserfs [-l label] [-b block-size] [-s journal-blocks] [-h r5|tea|rupasov]\n"
                    "                     [-v 3.5|3.6] [-B size] [-f] [-q] device\n"
                    "  -f: overwrite an existing file system\n"
                    "  -B: device size when the driver does not report it (K, M, G, T suffix)\n");
    return 1;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    reiserfs::MakeParams p{};
    bool force = false, quiet = false, is_bytes = false;
    uint64_t v = 0;

    for (int c; (c = getopt(argc, argv, "l:b:s:h:v:B:fq")) != -1;) {
        bool ok = true;
        switch (c) {
        case 'l': p.label = optarg; ok = strlen(optarg) <= 16u; break;
        case 'b': ok = usr::parse_size(optarg, &v, &is_bytes) && v <= 8192u; p.blocksize = static_cast<uint32_t>(v); break;
        case 's': ok = usr::parse_size(optarg, &v, &is_bytes) && v <= 32749u; p.journal_size = static_cast<uint32_t>(v); break;
        case 'h':
            if (strcmp(optarg, "r5") == 0) p.hash_code = reiserfs::kHashR5;
            else if (strcmp(optarg, "tea") == 0) p.hash_code = reiserfs::kHashTea;
            else if (strcmp(optarg, "rupasov") == 0 || strcmp(optarg, "yura") == 0) p.hash_code = reiserfs::kHashYura;
            else ok = false;
            break;
        case 'v':
            if (strcmp(optarg, "3.6") == 0) p.version = reiserfs::kVersion2;
            else if (strcmp(optarg, "3.5") == 0) p.version = reiserfs::kVersion1;
            else ok = false;
            break;
        case 'B': ok = usr::parse_size(optarg, &p.bytes, &is_bytes); break;
        case 'f': force = true; break;
        case 'q': quiet = true; break;
        default: ok = false;
        }
        if (!ok) return usage();
    }
    if (argc - optind != 1) return usage();
    const char* const path = argv[optind];

    usr::BlockDev d;
    if (!d.open_or_tell("mkfs.reiserfs", path, true) || (!force && !d.may_overwrite("mkfs.reiserfs", path, "-f"))) return 1;
    if (p.bytes == 0u) p.bytes = d.bytes;
    if (p.bytes == 0u || (d.bytes != 0u && p.bytes > d.bytes)) {
        fprintf(stderr, "mkfs.reiserfs: %s: %s\n", path, p.bytes ? "is smaller than that" : "unknown size, give one with -B");
        return 1;
    }

    p.now = static_cast<uint64_t>(time(nullptr));
    p.random = [](void*, uint8_t* out, size_t len) { return usr::read_entropy(out, len); };

    reiserfs::MakeResult res{};
    const char* err = reiserfs::make_volume(d.io(), p, &res);
    if (!d.finish() && !err) err = "cannot flush the drive";
    if (!err && !quiet) {
        printf("%s: reiserfs 3.%u, %u blocks of %u bytes (%u free), journal %u blocks\n",
               path, p.version == reiserfs::kVersion1 ? 5u : 6u,
               res.block_count, p.blocksize, res.free_blocks, res.journal_size);
        if (p.version == reiserfs::kVersion2) {
            printf("UUID ");
            for (int i = 0; i < 16; ++i) printf(i == 4 || i == 6 || i == 8 || i == 10 ? "-%02x" : "%02x", res.uuid[i]);
            printf("\n");
        }
    }
    if (err) fprintf(stderr, "mkfs.reiserfs: %s: %s\n", path, err);
    return err != nullptr;
}
