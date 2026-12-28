// mkfs.fat core: the layout of FAT12, FAT16 and FAT32 volumes and an empty file system in it
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/volume_io.h"
#include "fs/fat.h"

namespace fat {

struct MakeParams {
    uint64_t bytes = 0;
    uint32_t bits = 0;         // 0: by the size
    uint32_t clus_secs = 0;    // 0: by the size
    uint32_t fats = 2;
    uint32_t reserved = 0;     // 0: 32 sectors on FAT32, else 1
    uint32_t root_entries = 0; // 0: 512, less on floppies
    uint32_t hidden = 0;       // sectors before the partition
    uint32_t serial = 0;
    uint8_t  label[kNameSize]; // padded with spaces
    bool     has_label = false;
    uint16_t date = 0, time = 0;
};

struct Maker {
    const usr::VolumeIo& io;
    const MakeParams&    p;
    Geometry             g{};
    uint8_t              boot[kSector]{};

    struct Floppy { uint32_t kib; uint8_t clus_secs, media, track_secs, heads; uint16_t root_entries; };
    static constexpr Floppy kFloppies[] = {{360, 2, 0xFD, 9, 2, 112}, {720, 2, 0xF9, 9, 2, 112}, {1200, 1, 0xF9, 15, 2, 224}, {1440, 1, 0xF0, 18, 2, 224}, {2880, 2, 0xF0, 36, 2, 240}};

    static uint32_t usual_cluster(uint32_t bits, uint64_t bytes) { // in sectors, as other systems choose them
        const uint64_t mib = bytes >> 20;
        if (bits == 32u) return mib <= 260u ? 1u : mib <= 8192u ? 8u : mib <= 16384u ? 16u : mib <= 32768u ? 32u : 64u;
        return bits == 12u || mib < 16u ? 1u : 4u;
    }

    // Fills the boot sector for a type and cluster size; its count of clusters may not fit the type.
    uint32_t lay_out(uint32_t bits, uint32_t spc, const Floppy* floppy) {
        const uint64_t total = p.bytes / kSector;
        const uint32_t root = bits == 32u ? 0u : p.root_entries ? p.root_entries : floppy ? floppy->root_entries : 512u;
        const uint32_t root_secs = (root * kEntrySize + kSector - 1u) / kSector;
        uint32_t rsvd = p.reserved ? p.reserved : bits == 32u ? 32u : 1u;
        uint64_t fat_secs = 0, clusters = 0;
        for (int pass = 0; pass < 2; ++pass) {
            const uint64_t fixed = uint64_t{rsvd} + root_secs;
            fat_secs = 0;
            for (uint64_t need = 1; need > fat_secs;) { // the smallest one that has an entry for all clusters it leaves room for
                fat_secs = need;
                if (total <= fixed + p.fats * fat_secs) return 0;
                clusters = (total - fixed - p.fats * fat_secs) / spc;
                need = ((clusters + 2u) * bits + kSector * 8u - 1u) / (kSector * 8u);
            }
            const uint64_t data = fixed + p.fats * fat_secs;
            if (p.reserved || floppy || data % spc == 0) break; // else clusters lie at multiples of their size
            rsvd += static_cast<uint32_t>(spc - data % spc);
        }
        if (rsvd > 0xFFFFu || (bits != 32u && fat_secs > 0xFFFFu) || clusters > kMostClusters) return 0;

        __builtin_memset(boot, 0, sizeof(boot));
        const uint8_t jump[3] = {0xEB, static_cast<uint8_t>((bits == 32u ? kBsExt32 : kBsExt16) + kExtSize - 2u), 0x90};
        __builtin_memcpy(boot, jump, 3);
        __builtin_memcpy(boot + kBsOemName, "mkfs.fat", 8);
        wr_le16(boot + kBpbSectorSize, kSector);
        boot[kBpbClusterSecs] = static_cast<uint8_t>(spc);
        wr_le16(boot + kBpbReserved, static_cast<uint16_t>(rsvd));
        boot[kBpbFats] = static_cast<uint8_t>(p.fats);
        wr_le16(boot + kBpbRootEntries, static_cast<uint16_t>(root));
        const bool is_small = bits != 32u && total < 0x10000u;
        if (is_small) wr_le16(boot + kBpbTotal16, static_cast<uint16_t>(total));
        else wr_le32(boot + kBpbTotal32, static_cast<uint32_t>(total));
        boot[kBpbMedia] = floppy ? floppy->media : 0xF8u;
        wr_le16(boot + kBpbTrackSecs, floppy ? floppy->track_secs : 63u);
        wr_le16(boot + kBpbHeads, floppy ? floppy->heads : 255u);
        wr_le32(boot + kBpbHidden, p.hidden);
        if (bits == 32u) {
            wr_le32(boot + kBpbFatSecs32, static_cast<uint32_t>(fat_secs));
            wr_le32(boot + kBpbRootCluster, 2);
            wr_le16(boot + kBpbInfoSector, 1);
            wr_le16(boot + kBpbBackupBoot, rsvd > 7u ? 6 : 0);
        } else {
            wr_le16(boot + kBpbFatSecs16, static_cast<uint16_t>(fat_secs));
        }
        uint8_t* const ext = boot + (bits == 32u ? kBsExt32 : kBsExt16);
        ext[0] = floppy ? 0x00 : 0x80;
        ext[kExtSignature] = kExtHasSerial;
        wr_le32(ext + kExtSerial, p.serial);
        __builtin_memcpy(ext + kExtLabel, p.has_label ? reinterpret_cast<const char*>(p.label) : "NO NAME    ", kNameSize);
        __builtin_memcpy(ext + kExtType, bits == 32u ? "FAT32   " : bits == 16u ? "FAT16   " : "FAT12   ", 8);
        const uint8_t code[4] = {0xCD, 0x18, 0xEB, 0xFE}; // int 18h: nothing to boot here
        __builtin_memcpy(ext + kExtSize, code, sizeof(code));
        boot[kBootSignature] = 0x55, boot[kBootSignature + 1] = 0xAA;
        return static_cast<uint32_t>(clusters);
    }

    static bool fits(uint32_t bits, uint32_t clusters) {
        return bits == 12u ? clusters > 0u && clusters < kClusters12 : bits == 16u ? clusters >= kClusters12 && clusters < kClusters16 : clusters >= 16u;
    }

    const char* plan() {
        if (p.bytes / kSector > 0xFFFFFFFFu) return "too large for FAT";
        const Floppy* floppy = nullptr;
        for (const Floppy& f : kFloppies) {
            if (p.bytes == uint64_t{f.kib} * 1024u && (p.bits == 0u || p.bits == 12u)) floppy = &f;
        }
        const uint32_t first = p.bits ? p.bits : floppy || p.bytes <= 4u << 20 ? 12u : p.bytes < 512u << 20 ? 16u : 32u;
        for (uint32_t bits = first;; bits = bits == 12u ? 16u : 32u) {
            for (uint32_t spc = p.clus_secs ? p.clus_secs : floppy ? floppy->clus_secs : usual_cluster(bits, p.bytes); spc <= 64u; spc *= 2u) {
                const uint32_t clusters = lay_out(bits, spc, floppy);
                if (fits(bits, clusters) && (bits == 32u ? p.bits != 0u || clusters >= kClusters16 : true)) {
                    return g.parse(boot) && g.fat_bits == bits && g.fat_holds_all() ? nullptr : "no layout for this size";
                }
                if (p.clus_secs) break;
            }
            if (p.bits || bits == 32u) return "no layout of this type for this size and cluster size";
        }
    }

    const char* write() {
        constexpr const char* kError = "write error";
        uint8_t sector[kSector]{};
        const uint64_t root_bytes = g.root_entries ? uint64_t{g.data_start_sec - g.root_sec} * kSector : g.clus_size;
        const uint64_t end = uint64_t{g.root_entries ? g.data_start_sec : g.clus_to_sec(2) + g.sec_per_clus} * kSector;
        // Up to 128 KiB there can be the marks of another file system.
        if (!io.zero(0, end > 131072u ? end : p.bytes < 131072u ? p.bytes : 131072u)) return kError;

        uint32_t used = 0;
        if (g.fat_bits == 32u) {
            used = 1;
            wr_le32(sector, kInfoLead);
            wr_le32(sector + kInfoStructAt, kInfoStruct);
            wr_le32(sector + kInfoFree, g.max_clus - 2u - used);
            wr_le32(sector + kInfoNext, 3);
            wr_le32(sector + kInfoTrailAt, kInfoTrail);
            const uint64_t backup = rd_le16(boot + kBpbBackupBoot);
            if (g.fs_info && !io.put(uint64_t{g.fs_info} * kSector, sector, kSector)) return kError;
            if (backup && (!io.put(backup * kSector, boot, kSector) || !io.put((backup + 1u) * kSector, sector, kSector))) return kError;
        }
        __builtin_memset(sector, 0, sizeof(sector));
        const uint32_t media = (kEntryMask & ~0xFFu) | boot[kBpbMedia], marks[3] = {media, kLast, kLast};
        for (uint32_t c = 0; c < 2u + used; ++c) wr_le32(sector + g.fat_entry_off(c), g.fat_encode(c, rd_le32(sector + g.fat_entry_off(c)), marks[c]));
        for (uint32_t f = 0; f < g.num_fats; ++f) {
            if (!io.put((g.rsvd_sec_cnt + uint64_t{f} * g.fat_sz) * kSector, sector, kSector)) return kError;
        }
        if (p.has_label && root_bytes) {
            __builtin_memset(sector, 0, sizeof(sector));
            __builtin_memcpy(sector, p.label, kNameSize);
            sector[kDirAttr] = kAttrVolumeId;
            wr_le16(sector + kDirWriteTime, p.time);
            wr_le16(sector + kDirWriteDate, p.date);
            if (!io.put(uint64_t{g.root_entries ? g.root_sec : g.clus_to_sec(2)} * kSector, sector, kSector)) return kError;
        }
        return io.put(0, boot, kSector) ? nullptr : kError; // last: before it there is no file system
    }
};

// A label as in a directory entry, or false if it has characters that must not be in one
inline bool make_label(const char* text, uint8_t out[kNameSize]) {
    __builtin_memset(out, ' ', kNameSize);
    size_t n = 0;
    bool ok = true;
    utf8::decode(text, __builtin_strlen(text), [&](uint32_t c) {
        const uint8_t b = cp437::encode(upcase::upper(c));
        ok = ok && n < kNameSize && b >= ' ' && b != 0x7Fu && !is_bad_name_char(b);
        if (ok) out[n++] = b;
    });
    return ok && n > 0 && out[0] != ' ';
}

} // namespace fat
