// exFAT volumes on the FAT service's 512-byte sector cache
// Copyright (C) 2026-2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "fs/exfat.h"
#include "read_run.h"

namespace exfat {

struct File {
    uint64_t size = 0, valid = 0;
    uint32_t first_clus = 0;
    uint32_t entry_sec = 0, entry_off = 0;
    uint8_t attr = 0;
    bool parent_contiguous = false, checked = false;
    bool contiguous = false;
};

struct Volume : Geometry {
    uint32_t fat = 0, heap = 0, sectors = 0; // in the sectors of the cache
    const Fold* folds = nullptr; // by WritableVolume::read_folds()
    uint32_t fold_count = 0;
    bool has_folds = false;

    uint16_t upper(uint16_t c) const { return exfat::upper(folds, fold_count, c); }

    bool same_name(const char* a, size_t alen, const char* b, size_t blen) const {
        return upcase::same_name(a, alen, b, blen, [&](uint32_t c) { return c > 0xffff ? c : upper(static_cast<uint16_t>(c)); });
    }

    uint32_t sector(uint32_t c) const { return heap + (c - kFirstCluster) * sectors; }

    template<class Disk>
    bool mount(Disk& disk, const uint8_t* boot) {
        if (!parse(boot)) return false;
        const uint32_t scale = 1u << (sector_bits - 9);
        if (length > 0xffffffffu / scale) return false;
        uint32_t sum = 0;
        for (uint32_t i = 0; i < kBootSectors * scale; ++i) {
            const uint8_t* p = disk.sec_get(i);
            if (!p) return false;
            if (i < kBootSumSector * scale) sum = boot_sum(sum, p, 512, size_t{i} * 512);
            else for (unsigned j = 0; j < 512; j += 4) if (rd_le32(p + j) != sum) return false;
        }
        fat = (fat_offset + active_fat * fat_length) * scale;
        heap = heap_offset * scale;
        sectors = 1u << (cluster_bits - 9);
        return true;
    }

    template<class Disk>
    uint32_t next(Disk& disk, uint32_t c, bool contiguous) const {
        if (contiguous) return c + 1;
        const uint8_t* p = disk.sec_get(fat + c / 128);
        return p ? rd_le32(p + (c % 128) * 4) : 0;
    }

    // Assemble one checked file entry set. The stream and name entries may
    // straddle sector and cluster boundaries. Unknown benign entries are skipped.
    struct Entry : NameText {
        File file{};
        uint32_t units = 0;
        uint16_t sum = 0, expected = 0;
        uint8_t left = 0;
        bool stream = false, valid = false;

        bool accept(const uint8_t* p) {
            const bool primary = p[0] == kTypeFile;
            if (primary) {
                left = p[kFileSecondaries];
                valid = left >= 2 && left <= kMostSecondaries;
                expected = rd_le16(p + kFileSum);
                stream = true;
                sum = used = surrogate = 0;
                file.attr = p[kFileAttr];
            } else if (!left || !valid) return false;
            else {
                --left;
                if (stream) {
                    stream = false;
                    if (p[0] != kTypeStream || !(p[kEntryFlags] & kCanAllocate) || !p[kStreamNameLen]) return valid = false;
                    units = p[kStreamNameLen];
                    file.contiguous = (p[kEntryFlags] & kNoFatChain) != 0;
                    file.valid = rd_le64(p + kStreamValid);
                    file.first_clus = rd_le32(p + kEntryCluster);
                    file.size = rd_le64(p + kEntryLength);
                } else if (units) {
                    if (p[0] != kTypeName) return valid = false;
                    for (unsigned i = kNameChars; i < kEntrySize && units; i += 2, --units)
                        if (!append(rd_le16(p + i))) return valid = false;
                } else if (!is_benign_secondary(p[0])) return valid = false;
            }
            sum = entry_sum(sum, p, primary);
            return valid && !left && !units && !surrogate && sum == expected && file.valid <= file.size;
        }
    };

    template<class Disk, class Visit>
    bool scan(Disk& disk, const File& dir, Visit visit) const {
        Entry e;
        uint32_t c = dir.first_clus;
        const uint64_t bytes = uint64_t{sectors} * 512;
        // Only the root has no declared length. exFAT limits directories to 256 MiB.
        uint64_t left = dir.size ? dir.size : kMostDirBytes;
        for (uint32_t hop = 0; hop < clusters && contains(c); ++hop) {
            for (uint32_t i = 0; i < sectors; ++i) {
                const uint8_t* p = disk.sec_get(sector(c) + i);
                if (!p) return false;
                for (unsigned j = 0; j < 512; j += kEntrySize) {
                    if (!p[j]) return true;
                    if (p[j] == kTypeFile) {
                        e.file.entry_sec = sector(c) + i;
                        e.file.entry_off = j;
                        e.file.parent_contiguous = dir.contiguous;
                    }
                    if (!e.accept(p + j)) continue;
                    const File& f = e.file;
                    if ((f.attr & kAttrDir) && (!f.size || f.size > kMostDirBytes || f.valid != f.size || f.size % bytes)) continue;
                    if (f.size && (!contains(f.first_clus) || f.size > bytes * clusters ||
                        (f.contiguous && f.size > bytes * (clusters - (f.first_clus - 2))))) continue;
                    if (visit(e)) return true;
                }
            }
            if (left <= bytes) return true;
            left -= bytes;
            c = next(disk, c, dir.contiguous);
            if (c == kLastCluster) return !dir.size;
        }
        return false;
    }

    template<class Disk>
    int32_t read(Disk& disk, const File& f, uint64_t pos, char* dst, uint32_t len) const {
        if (pos >= f.size || !len) return 0;
        if (f.size - pos < len) len = static_cast<uint32_t>(f.size - pos);
        const uint32_t bytes = sectors * 512;
        uint32_t c = f.first_clus, copied = 0;
        if (pos < f.valid) {
            const uint32_t skip = static_cast<uint32_t>(pos / bytes);
            if (f.contiguous) c += skip;
            else for (uint32_t i = 0; i < skip; ++i) {
                if (!contains(c)) return -1;
                c = next(disk, c, false);
            }
        }
        while (copied < len && pos < f.valid) {
            if (!contains(c)) return -1;
            const uint32_t sec = sector(c) + (pos % bytes) / 512;
            if (!(pos % 512)) {
                uint32_t chunk = len - copied;
                if (chunk > f.valid - pos) chunk = static_cast<uint32_t>(f.valid - pos);
                chunk &= ~511u;
                if (chunk) {
                    if (f.contiguous) {
                        const uint32_t advance = (pos % bytes + uint64_t{chunk} - 1) / bytes;
                        if (advance >= clusters - (c - kFirstCluster)) return -1;
                        c += advance;
                    } else {
                        chunk = fat::read_run(c, pos % bytes, bytes, chunk, [&](uint32_t at) {
                            return contains(at + 1) ? next(disk, at, false) : kLastCluster;
                        });
                    }
                    if (!disk.transfer(false, sec, dst + copied, nullptr, chunk)) return -1;
                    pos += chunk;
                    copied += chunk;
                    if (!(pos % bytes) && copied < len && pos < f.valid) c = next(disk, c, f.contiguous);
                    continue;
                }
            }
            const uint8_t* p = disk.sec_get(sec);
            if (!p) return -1;
            uint32_t n = 512 - pos % 512;
            if (n > len - copied) n = len - copied;
            if (n > f.valid - pos) n = static_cast<uint32_t>(f.valid - pos);
            __builtin_memcpy(dst + copied, p + pos % 512, n);
            pos += n;
            copied += n;
            if (!(pos % bytes) && copied < len && pos < f.valid) c = next(disk, c, f.contiguous);
        }
        __builtin_memset(dst + copied, 0, len - copied);
        return static_cast<int32_t>(len);
    }
};

} // namespace exfat
