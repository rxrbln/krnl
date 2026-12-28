// mkfs.fat: makes a FAT12, FAT16 or FAT32 file system
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/block_dev.h"
#include "libc/getopt.h"
#include "libc/time.h"
#include "mkfs_fat.h"

namespace {

int usage() {
    fprintf(stderr, "usage: mkfs.fat [-F 12|16|32] [-s sectors-per-cluster] [-n label] [-i volume-id] [-f fats]\n"
                    "                [-r root-entries] [-R reserved-sectors] [-I] [-q] device [size]\n"
                    "  -I: also where there is a file system, -i: hexadecimal\n"
                    "  size: in KiB, or with K, M, G or T suffix\n");
    return 1;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    fat::MakeParams p;
    bool force = false, quiet = false, has_serial = false;
    for (int c; (c = getopt(argc, argv, "F:s:n:i:f:r:R:Iqh")) != -1;) {
        switch (c) {
        case 'F':
            if (!usr::parse_num(optarg, 12, 32, &p.bits) || (p.bits != 12u && p.bits != 16u && p.bits != 32u)) return usage();
            break;
        case 's':
            if (!usr::parse_num(optarg, 1, 64, &p.clus_secs) || (p.clus_secs & (p.clus_secs - 1u)) != 0) return usage();
            break;
        case 'n':
            if (!fat::make_label(optarg, p.label)) {
                fprintf(stderr, "mkfs.fat: a label has up to 11 characters, without \"*+,./:;<=>?[\\]|\n");
                return 1;
            }
            p.has_label = true;
            break;
        case 'i': {
            char* end = nullptr;
            const unsigned long long v = strtoull(optarg, &end, 16);
            if (end == optarg || *end || v > 0xFFFFFFFFu) return usage();
            p.serial = static_cast<uint32_t>(v);
            has_serial = true;
            break;
        }
        case 'f':
            if (!usr::parse_num(optarg, 1, 4, &p.fats)) return usage();
            break;
        case 'r':
            if (!usr::parse_num(optarg, 16, 65520, &p.root_entries)) return usage();
            p.root_entries = (p.root_entries + fat::kSectorEntries - 1u) & ~(fat::kSectorEntries - 1u);
            break;
        case 'R':
            if (!usr::parse_num(optarg, 1, 65535, &p.reserved)) return usage();
            break;
        case 'I': force = true; break;
        case 'q': quiet = true; break;
        default: return usage();
        }
    }
    if (argc - optind < 1 || argc - optind > 2) return usage();
    const char* const path = argv[optind];
    if (argc - optind == 2) {
        bool is_bytes = false;
        if (!usr::parse_size(argv[optind + 1], &p.bytes, &is_bytes) || (!is_bytes && p.bytes > (~0ull >> 10))) return usage();
        if (!is_bytes) p.bytes <<= 10;
    }

    usr::BlockDev d;
    if (!d.open_or_tell("mkfs.fat", path, true) || !d.confirm_or_wipe("mkfs.fat", path, "-I", force)) return 1;
    if (p.bytes == 0) p.bytes = d.bytes;
    if (p.bytes == 0 || (d.bytes != 0 && p.bytes > d.bytes)) {
        fprintf(stderr, "mkfs.fat: %s: %s\n", path, p.bytes ? "is smaller than that" : "unknown size, give one");
        return 1;
    }
    if (!has_serial && !usr::read_entropy(&p.serial, sizeof(p.serial))) {
        fprintf(stderr, "mkfs.fat: cannot read /dev/urandom for the volume id\n");
        return 1;
    }
    p.hidden = d.start > 0xFFFFFFFFu ? 0u : static_cast<uint32_t>(d.start);
    fat::encode_time(static_cast<uint64_t>(time(nullptr)), &p.date, &p.time);

    const usr::VolumeIo io = d.io();
    fat::Maker m{io, p};
    const char* error = m.plan();
    if (!error && !quiet) printf("%s: FAT%u, %u clusters of %u bytes, volume id %08x\n", path, m.g.fat_bits, m.g.max_clus - 2u, m.g.clus_size, p.serial);
    if (!error) error = m.write();
    if (!d.finish() && !error) error = "cannot flush the drive";
    if (error) fprintf(stderr, "mkfs.fat: %s: %s\n", path, error);
    return error != nullptr;
}
