// mkfs.exfat: makes an exFAT file system
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/block_dev.h"
#include "libc/getopt.h"
#include "mkfs_exfat.h"

namespace {

int usage() {
    fprintf(stderr, "usage: mkfs.exfat [-L label] [-c cluster-size] [-s sector-size] [-b boundary] [-i volume-id] [-I] [-q] device [size]\n"
                    "  -b: the FAT and the clusters begin at a multiple of this on the disk\n"
                    "  -I: also where there is a file system, -i: hexadecimal\n"
                    "  sizes in bytes, or with K, M, G or T suffix; that of the device in KiB, or with a suffix\n");
    return 1;
}

bool parse_bytes(const char* s, uint32_t* out) {
    uint64_t v = 0;
    bool is_bytes = false;
    if (!usr::parse_size(s, &v, &is_bytes) || v > 0x80000000u) return false;
    *out = static_cast<uint32_t>(v);
    return true;
}

} // namespace

extern "C" int main(int argc, char** argv) {
    exfat::MakeParams p;
    bool force = false, quiet = false, has_serial = false, has_sector = false;
    for (int c; (c = getopt(argc, argv, "L:n:c:s:b:i:Iqh")) != -1;) {
        switch (c) {
        case 'L':
        case 'n':
            if (!exfat::make_label(optarg, strlen(optarg), p)) {
                fprintf(stderr, "mkfs.exfat: a label has up to 11 characters, without \"*/:<>?\\|\n");
                return 1;
            }
            break;
        case 'c':
            if (!parse_bytes(optarg, &p.cluster)) return usage();
            break;
        case 's':
            if (!parse_bytes(optarg, &p.sector)) return usage();
            has_sector = true;
            break;
        case 'b':
            if (!parse_bytes(optarg, &p.boundary)) return usage();
            break;
        case 'i': {
            char* end = nullptr;
            const unsigned long long v = strtoull(optarg, &end, 16);
            if (end == optarg || *end || v > 0xFFFFFFFFu) return usage();
            p.serial = static_cast<uint32_t>(v);
            has_serial = true;
            break;
        }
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
    if (!d.open_or_tell("mkfs.exfat", path, true) || !d.confirm_or_wipe("mkfs.exfat", path, "-I", force)) return 1;
    if (p.bytes == 0) p.bytes = d.bytes;
    if (p.bytes == 0 || (d.bytes != 0 && p.bytes > d.bytes)) {
        fprintf(stderr, "mkfs.exfat: %s: %s\n", path, p.bytes ? "is smaller than that" : "unknown size, give one");
        return 1;
    }
    if (!has_serial && !usr::read_entropy(&p.serial, sizeof(p.serial))) {
        fprintf(stderr, "mkfs.exfat: cannot read /dev/urandom for the volume id\n");
        return 1;
    }
    if (!has_sector) p.sector = d.sector;
    p.partition = d.start;

    const usr::VolumeIo io = d.io();
    exfat::Maker m{io, p};
    const char* error = m.plan();
    if (!error && !quiet) printf("%s: exFAT, %u clusters of %u bytes, volume id %08x\n", path, m.g.clusters, m.g.cluster_size(), p.serial);
    if (!error) error = m.write();
    if (!d.finish() && !error) error = "cannot flush the drive";
    if (error) fprintf(stderr, "mkfs.exfat: %s: %s\n", path, error);
    return error != nullptr;
}
