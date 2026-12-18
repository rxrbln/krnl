// exFAT volumes on the FAT service's 512-byte sector cache
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include <stddef.h>

namespace exfat {

struct File {
    uint64_t size = 0, valid = 0;
    uint32_t first_clus = 0;
    uint32_t entry_sec = 0, entry_off = 0;
    uint8_t attr = 0;
    bool parent_contiguous = false, checked = false;
    bool contiguous = false;
};

struct Volume {
    uint32_t fat = 0, heap = 0, clusters = 0, sectors = 0, root = 0;

    bool contains(uint32_t c) const { return c >= 2 && c - 2 < clusters; }
    uint32_t sector(uint32_t c) const { return heap + (c - 2) * sectors; }

    template<class Disk>
    bool mount(Disk& disk, const uint8_t* boot) {
        if (__builtin_memcmp(boot + 3, "EXFAT   ", 8) || abi::rd_le16(boot + 510) != 0xaa55 ||
            boot[105] != 1 || boot[108] < 9 || boot[108] > 12 || boot[108] + boot[109] > 25) return false;
        const uint32_t scale = 1u << (boot[108] - 9);
        const uint64_t length = abi::rd_le64(boot + 72);
        const uint32_t offset = abi::rd_le32(boot + 80), span = abi::rd_le32(boot + 84), data = abi::rd_le32(boot + 88);
        clusters = abi::rd_le32(boot + 92);
        root = abi::rd_le32(boot + 96);
        const uint32_t copies = boot[110], active = boot[106] & 1u;
        if (copies < 1 || copies > 2 || active >= copies || length > 0xffffffffu / scale ||
            offset < 24 || offset + uint64_t{span} * copies > data || !contains(root) ||
            (uint64_t{clusters} + 2) * 4 > uint64_t{span} * scale * 512 ||
            data + (uint64_t{clusters} << boot[109]) > length) return false;
        // VolumeFlags and PercentInUse can change independently of the boot checksum.
        uint32_t sum = 0;
        for (uint32_t i = 0; i < 12 * scale; ++i) {
            const uint8_t* p = disk.sec_get(i);
            if (!p) return false;
            if (i >= 11 * scale) {
                for (unsigned j = 0; j < 512; j += 4) if (abi::rd_le32(p + j) != sum) return false;
                continue;
            }
            for (unsigned j = 0; j < 512; ++j) {
                if (!i && (j == 106 || j == 107 || j == 112)) continue;
                sum = ((sum >> 1) | (sum << 31)) + p[j];
            }
        }
        fat = (offset + active * span) * scale;
        heap = data * scale;
        sectors = scale << boot[109];
        return true;
    }

    template<class Disk>
    uint32_t next(Disk& disk, uint32_t c, bool contiguous) const {
        if (contiguous) return c + 1;
        const uint8_t* p = disk.sec_get(fat + c / 128);
        return p ? abi::rd_le32(p + (c % 128) * 4) : 0;
    }

    // Assemble one checked file entry set. The stream and name entries may
    // straddle sector and cluster boundaries. Unknown benign entries are skipped.
    struct Entry {
        File file{};
        char name[255 * 3];
        uint32_t used = 0, units = 0, surrogate = 0;
        uint16_t sum = 0, expected = 0;
        uint8_t left = 0;
        bool stream = false, valid = false;

        bool append(uint32_t c) {
            if (surrogate) {
                if (c < 0xdc00 || c > 0xdfff) return false;
                c = 0x10000 + ((surrogate - 0xd800) << 10) + (c - 0xdc00);
                surrogate = 0;
            } else if (c >= 0xd800 && c <= 0xdbff) {
                surrogate = c;
                return true;
            } else if ((c >= 0xdc00 && c <= 0xdfff) || c < 32 || c == '/' || c == '\\') return false;
            if (c < 128) name[used++] = static_cast<char>(c);
            else {
                const unsigned tail = c < 0x800 ? 1 : c < 0x10000 ? 2 : 3;
                name[used++] = static_cast<char>((0xffu << (7 - tail)) | (c >> (6 * tail)));
                for (unsigned i = tail; i; --i) name[used++] = static_cast<char>(0x80 | ((c >> (6 * (i - 1))) & 63));
            }
            return true;
        }

        bool accept(const uint8_t* p) {
            const bool primary = p[0] == 0x85;
            if (primary) {
                left = p[1];
                valid = left >= 2 && left <= 18;
                expected = abi::rd_le16(p + 2);
                stream = true;
                sum = used = surrogate = 0;
                file.attr = p[4];
            } else if (!left || !valid) return false;
            else {
                --left;
                if (stream) {
                    stream = false;
                    if (p[0] != 0xc0 || !(p[1] & 1) || !p[3]) return valid = false;
                    units = p[3];
                    file.contiguous = (p[1] & 2) != 0;
                    file.valid = abi::rd_le64(p + 8);
                    file.first_clus = abi::rd_le32(p + 20);
                    file.size = abi::rd_le64(p + 24);
                } else if (units) {
                    if (p[0] != 0xc1) return valid = false;
                    for (unsigned i = 2; i < 32 && units; i += 2, --units)
                        if (!append(abi::rd_le16(p + i))) return valid = false;
                } else if ((p[0] & 0xe0) != 0xe0) return valid = false;
            }
            for (unsigned i = 0; i < 32; ++i) {
                if (primary && (i == 2 || i == 3)) continue;
                sum = static_cast<uint16_t>(((sum >> 1) | (sum << 15)) + p[i]);
            }
            return valid && !left && !units && !surrogate && sum == expected && file.valid <= file.size;
        }
    };

    template<class Disk, class Visit>
    bool scan(Disk& disk, const File& dir, Visit visit) const {
        Entry e;
        uint32_t c = dir.first_clus;
        const uint64_t bytes = uint64_t{sectors} * 512;
        // Only the root has no declared length. exFAT limits directories to 256 MiB.
        uint64_t left = dir.size ? dir.size : 256u << 20;
        for (uint32_t hop = 0; hop < clusters && contains(c); ++hop) {
            for (uint32_t i = 0; i < sectors; ++i) {
                const uint8_t* p = disk.sec_get(sector(c) + i);
                if (!p) return false;
                for (unsigned j = 0; j < 512; j += 32) {
                    if (!p[j]) return true;
                    if (p[j] == 0x85) {
                        e.file.entry_sec = sector(c) + i;
                        e.file.entry_off = j;
                        e.file.parent_contiguous = dir.contiguous;
                    }
                    if (!e.accept(p + j)) continue;
                    const File& f = e.file;
                    if ((f.attr & 16) && (!f.size || f.size > (256u << 20) || f.valid != f.size || f.size % bytes)) continue;
                    if (f.size && (!contains(f.first_clus) || f.size > bytes * clusters ||
                        (f.contiguous && f.size > bytes * (clusters - (f.first_clus - 2))))) continue;
                    if (visit(e)) return true;
                }
            }
            if (left <= bytes) return true;
            left -= bytes;
            c = next(disk, c, dir.contiguous);
            if (c == 0xffffffffu) return !dir.size;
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
                uint32_t chunk = bytes - pos % bytes;
                if (chunk > len - copied) chunk = len - copied;
                if (chunk > f.valid - pos) chunk = static_cast<uint32_t>(f.valid - pos);
                chunk &= ~511u;
                if (chunk) {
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
