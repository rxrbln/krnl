// mkfs.exfat core: the layout of an exFAT volume and an empty file system in it
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/volume_io.h"
#include "fs/exfat.h"

namespace exfat {

struct MakeParams {
    uint64_t bytes = 0;
    uint32_t sector = 512;
    uint32_t cluster = 0;   // 0: by the size
    uint32_t boundary = 0;  // of the FAT and the clusters on the disk; 0: by the size
    uint64_t partition = 0; // its first sector
    uint32_t serial = 0;
    uint16_t label[kMostLabelChars];
    uint32_t label_len = 0;
};

struct Maker {
    const usr::VolumeIo& io;
    const MakeParams&    p;
    Geometry             g{};
    usr::Vec<uint8_t>    region{}; // the boot region
    usr::Vec<uint8_t>    upcase{};
    uint32_t             bitmap_clusters = 0, upcase_clusters = 0;

    static constexpr uint64_t kLeast = 1u << 20;
    static constexpr bool is_power(uint32_t v) { return v != 0 && (v & (v - 1)) == 0; }
    static uint32_t bits_of(uint32_t v) { return static_cast<uint32_t>(__builtin_ctz(v)); }

    uint64_t aligned(uint64_t sector, uint32_t to) const { // counted from the start of the disk
        const uint64_t unit = to / p.sector, at = p.partition + sector;
        return (at + unit - 1) / unit * unit - p.partition;
    }

    uint32_t clusters_for(uint64_t bytes) const { return static_cast<uint32_t>((bytes + g.cluster_size() - 1) >> g.cluster_bits); }

    const char* plan() {
        if (!is_power(p.sector) || p.sector < 512 || p.sector > 4096) return "a sector has 512 to 4096 bytes";
        if (p.bytes < kLeast) return "too small for exFAT";
        if (p.cluster && (!is_power(p.cluster) || p.cluster < p.sector || p.cluster > 32u << 20)) return "a cluster has at least the size of a sector and up to 32 MiB";
        if (p.boundary && (!is_power(p.boundary) || p.boundary < p.sector)) return "the boundary is no power of two, or less than a sector";
        const uint64_t total = p.bytes / p.sector;
        uint32_t cluster = p.cluster ? p.cluster : p.bytes <= 256u << 20 ? 4096 : p.bytes <= 32ull << 30 ? 32768 : 131072;
        while (!p.cluster && cluster < 32u << 20 && p.bytes / cluster > kMostClusters) cluster *= 2;
        const uint32_t usual = p.bytes <= 256u << 20 ? 65536 : 1u << 20, boundary = p.boundary ? p.boundary : usual;

        const uint64_t per_cluster = cluster / p.sector;
        const auto fat_sectors = [&](uint64_t clusters) { return ((clusters + kFirstCluster) * 4 + p.sector - 1) / p.sector; };
        const uint64_t fat = aligned(2 * kBootSectors, boundary);
        if (fat >= total) return "too small for this boundary";
        const uint64_t heap = aligned(fat + fat_sectors((total - fat) / per_cluster), boundary);
        if (heap >= total) return "too small for this boundary";
        uint64_t clusters = (total - heap) / per_cluster;
        if (clusters > kMostClusters) {
            if (p.cluster) return "too many clusters of this size";
            clusters = kMostClusters;
        }
        if (heap > 0xFFFFFFFFu) return "too large";

        if (!region.resize(size_t{kBootSectors} * p.sector) || !make_upcase(upcase)) return "not enough memory";
        uint8_t* const boot = region.data();
        const uint8_t jump[3] = {0xEB, kBsCode - 2, 0x90}, code[4] = {0xCD, 0x18, 0xEB, 0xFE}; // int 18h: nothing to boot here
        __builtin_memcpy(boot, jump, sizeof(jump));
        __builtin_memcpy(boot + kBsFsName, kFsName, kFsNameSize);
        wr_le64(boot + kBsPartition, p.partition);
        wr_le64(boot + kBsLength, total);
        wr_le32(boot + kBsFatOffset, static_cast<uint32_t>(fat));
        wr_le32(boot + kBsFatLength, static_cast<uint32_t>(fat_sectors(clusters)));
        wr_le32(boot + kBsHeapOffset, static_cast<uint32_t>(heap));
        wr_le32(boot + kBsClusters, static_cast<uint32_t>(clusters));
        wr_le32(boot + kBsRootCluster, kFirstCluster);
        wr_le32(boot + kBsSerial, p.serial);
        boot[kBsRevision + 1] = 1;
        boot[kBsSectorBits] = static_cast<uint8_t>(bits_of(p.sector));
        boot[kBsClusterBits] = static_cast<uint8_t>(bits_of(cluster / p.sector));
        boot[kBsFats] = 1;
        boot[kBsDrive] = 0x80;
        __builtin_memcpy(boot + kBsCode, code, sizeof(code));
        wr_le16(boot + kBsSignature, kBootSignature);
        for (uint32_t i = 1; i <= kBootExtended; ++i) wr_le32(boot + size_t{i + 1} * p.sector - 4, kExtSignature);

        if (!g.parse(boot)) return "no layout for this size";
        bitmap_clusters = clusters_for(g.bitmap_size());
        upcase_clusters = clusters_for(upcase.size());
        if (used() > g.clusters) return "too small for clusters of this size";
        g.root = kFirstCluster + bitmap_clusters + upcase_clusters;
        wr_le32(boot + kBsRootCluster, g.root);
        boot[kBsPercent] = static_cast<uint8_t>(uint64_t{used()} * 100 / g.clusters);
        seal_boot_region(boot, p.sector);
        return nullptr;
    }

    uint32_t used() const { return bitmap_clusters + upcase_clusters + 1; }

    // Whole sectors
    bool put(uint64_t at, usr::Vec<uint8_t>& data) const {
        return data.resize((data.size() + p.sector - 1) / p.sector * p.sector) && io.put(at, data.data(), data.size());
    }

    const char* write() {
        constexpr const char* kError = "write error";
        const uint32_t first_upcase = kFirstCluster + bitmap_clusters;
        const uint64_t heap = uint64_t{g.heap_offset} << g.sector_bits, system = g.cluster_at(g.root + 1);
        // Up to 128 KiB there can be the marks of another file system.
        if (!io.zero(0, heap) || !io.zero(heap, (system > 131072 ? system : 131072) - heap)) return kError;

        usr::Vec<uint8_t> data;
        if (!data.resize((used() + 7) / 8)) return "not enough memory";
        for (uint32_t i = 0; i < used(); ++i) data[i / 8] = static_cast<uint8_t>(data[i / 8] | 1u << (i % 8));
        if (!put(g.cluster_at(kFirstCluster), data)) return kError;

        data.clear();
        if (!data.resize((size_t{used()} + kFirstCluster) * 4)) return "not enough memory";
        wr_le32(&data[0], kMedia);
        wr_le32(&data[4], kLastCluster);
        for (uint32_t c = kFirstCluster; c <= g.root; ++c) wr_le32(&data[size_t{c} * 4], c + 1 == first_upcase || c + 1 == g.root || c == g.root ? kLastCluster : c + 1);
        if (!put(g.fat_at(), data)) return kError;

        const uint32_t sum = upcase_sum(upcase);
        const uint64_t upcase_size = upcase.size();
        if (!put(g.cluster_at(first_upcase), upcase)) return kError;

        data.clear();
        if (!data.resize(3 * kEntrySize)) return "not enough memory";
        uint8_t* e = data.data();
        if (p.label_len) {
            e[0] = kTypeLabel;
            e[kLabelLen] = static_cast<uint8_t>(p.label_len);
            for (uint32_t i = 0; i < p.label_len; ++i) wr_le16(e + kLabelChars + 2 * i, p.label[i]);
            e += kEntrySize;
        }
        e[0] = kTypeBitmap;
        wr_le32(e + kEntryCluster, kFirstCluster);
        wr_le64(e + kEntryLength, g.bitmap_size());
        e += kEntrySize;
        e[0] = kTypeUpcase;
        wr_le32(e + kUpcaseSum, sum);
        wr_le32(e + kEntryCluster, first_upcase);
        wr_le64(e + kEntryLength, upcase_size);
        if (!put(g.cluster_at(g.root), data)) return kError;

        // Last: before it there is no file system
        return io.put(region.size(), region.data(), region.size()) && io.put(0, region.data(), region.size()) ? nullptr : kError;
    }
};

// A label from UTF-8, or false if it is too long or has characters that must not be in one
inline bool make_label(const char* text, size_t len, MakeParams& p) {
    p.label_len = 0;
    bool fits = true;
    const bool valid = utf8::to_utf16(text, len, [&](uint16_t c) {
        fits = fits && p.label_len < kMostLabelChars && is_name_char(c);
        if (fits) p.label[p.label_len++] = c;
    });
    return valid && fits;
}

} // namespace exfat
