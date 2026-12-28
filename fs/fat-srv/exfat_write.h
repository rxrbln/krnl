// exFAT allocation bitmap, file entry sets and regular file writes
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/ring.h"
#include "exfat.h"

namespace exfat {

struct WritableVolume : Volume {
    uint32_t bitmap = 0, hint = 2;
    bool dirty = false, failed = false;

    uint32_t count(uint64_t size) const {
        return size ? static_cast<uint32_t>((size - 1) / (sectors * 512)) + 1 : 0;
    }

    // Advance one directory slot, including entry sets split over clusters.
    struct Cursor {
        uint32_t sec, off;
        bool contiguous;

        template<class Disk>
        bool step(Disk& disk, const Volume& v) {
            off += kEntrySize;
            if (off < 512) return true;
            off = 0;
            if ((++sec - v.heap) % v.sectors) return true;
            const uint32_t c = v.next(disk, 1 + (sec - v.heap) / v.sectors, contiguous);
            if (!v.contains(c)) return false;
            sec = v.sector(c);
            return true;
        }
    };

    // Only clean, single-FAT volumes. Check the system file chain before
    // using sector arithmetic to address the allocation bitmap.
    template<class Disk>
    bool prepare(Disk& disk) {
        const uint8_t* b = disk.sec_get(0);
        if (!b || b[kBsFats] != 1 || rd_le16(b + kBsFlags)) return false;
        uint32_t start = 0;
        Cursor pos{sector(root), 0, false};
        for (uint32_t n = 0; n < kMostDirBytes / kEntrySize; ++n) {
            const uint8_t* p = disk.sec_get(pos.sec);
            if (!p) return false;
            p += pos.off;
            if (!*p) break;
            if (*p == kTypeBitmap) {
                if (start || p[1] || rd_le64(p + kEntryLength) != bitmap_size()) return false;
                start = rd_le32(p + kEntryCluster);
                if (!contains(start)) return false;
            } else if ((*p & 0xe0) == kTypeInUse && *p != kTypeUpcase && *p != kTypeLabel && *p != kTypeFile) return false;
            if (!pos.step(disk, *this)) break;
        }
        if (!start) return false;
        const uint32_t length = count(bitmap_size());
        for (uint32_t i = 0; i < length; ++i) {
            if (!contains(start + i) || next(disk, start + i, false) != (i + 1 == length ? kLastCluster : start + i + 1)) return false;
        }
        bitmap = sector(start);
        for (uint32_t i = 0; i < length; ++i) if (bit(disk, start + i) != 1) return false;
        return bit(disk, root) == 1;
    }

    // The entry of an allocation bitmap or of the upper case table in the root directory
    template<class Disk>
    bool system_entry(Disk& disk, uint8_t type, uint8_t flags, uint8_t out[kEntrySize]) const {
        Cursor pos{sector(root), 0, false};
        for (uint32_t n = 0; n < kMostDirBytes / kEntrySize; ++n) {
            const uint8_t* p = disk.sec_get(pos.sec);
            if (!p || !p[pos.off]) return false;
            p += pos.off;
            if (p[0] == type && p[1] == flags) {
                __builtin_memcpy(out, p, kEntrySize);
                return true;
            }
            if (!pos.step(disk, *this)) return false;
        }
        return false;
    }

    // Reads the upper case table. Its content counts only if this returns true: the checksum comes last.
    template<class Disk, class Emit>
    bool read_folds(Disk& disk, Emit emit) const {
        uint8_t entry[kEntrySize];
        if (!system_entry(disk, kTypeUpcase, 0, entry)) return false;
        uint32_t c = rd_le32(entry + kEntryCluster);
        const uint64_t size = rd_le64(entry + kEntryLength);
        if (!size || size > kMostUpcaseBytes || size % 2) return false;
        FoldReader reader;
        for (uint32_t i = 0; i < size; i += 2) {
            const uint32_t in = i % (sectors * 512);
            if (i && !in) c = next(disk, c, false);
            const uint8_t* p = contains(c) ? disk.sec_get(sector(c) + in / 512) : nullptr;
            if (!p) return false;
            if (!reader.take(p + in % 512, emit)) return false;
        }
        return reader.sum == rd_le32(entry + kUpcaseSum);
    }

    template<class Disk>
    bool count_free(Disk& disk, uint32_t& free) const {
        const uint8_t* boot = disk.sec_get(0);
        uint8_t entry[kEntrySize];
        if (!boot || !system_entry(disk, kTypeBitmap, boot[kBsFlags] & kFlagSecondFat, entry) || rd_le64(entry + kEntryLength) < bitmap_size()) return false;
        const uint32_t start = rd_le32(entry + kEntryCluster);
        free = 0;
        uint32_t c = start, remain = clusters;
        while (remain && contains(c)) {
            for (uint32_t i = 0; i < sectors && remain; ++i) {
                const uint8_t* p = disk.sec_get(sector(c) + i);
                if (!p) return false;
                for (unsigned j = 0; j < 512 && remain; ++j) {
                    const unsigned bits = remain < 8 ? remain : 8;
                    unsigned used = p[j] & ((1u << bits) - 1);
                    free += bits;
                    for (; used; used &= used - 1) --free;
                    remain -= bits;
                }
            }
            if (remain) c = next(disk, c, false);
        }
        return remain == 0;
    }

    // VolumeFlags and PercentInUse are outside the checksum. Persist the dirty
    // flag before modifying anything and clear it only after a successful flush.
    template<class Disk>
    bool mark(Disk& disk, bool busy) {
        if (failed || !bitmap) return false;
        if (dirty == busy) return true;
        auto* p = disk.sec_get(0);
        if (!p) return false;
        p[kBsFlags] = busy ? kFlagDirty : 0;
        p[kBsPercent] = kPercentUnknown;
        if (!disk.sec_write(0, p) || !disk.fsync_all()) {
            failed = true;
            return false;
        }
        dirty = busy;
        return true;
    }

    template<class Disk>
    int bit(Disk& disk, uint32_t c, int value = -1) const {
        if (!contains(c)) return -1;
        const uint32_t sec = bitmap + (c - 2) / 4096;
        auto* p = disk.sec_get(sec);
        if (!p) return -1;
        auto& byte = p[((c - 2) / 8) % 512];
        const uint8_t mask = 1u << ((c - 2) % 8);
        const int old = (byte & mask) != 0;
        if (value >= 0 && old != value) {
            byte ^= mask;
            if (!disk.sec_write(sec, p)) return -1;
        }
        return old;
    }

    template<class Disk>
    bool link(Disk& disk, uint32_t c, uint32_t to) const {
        if (!contains(c)) return false;
        const uint32_t sec = fat + c / 128;
        auto* p = disk.sec_get(sec);
        if (!p) return false;
        wr_le32(p + (c % 128) * 4, to);
        return disk.sec_write(sec, p);
    }

    template<class Disk>
    uint32_t at(Disk& disk, const File& f, uint32_t index) const {
        uint32_t c = f.first_clus;
        if (f.contiguous) return c + index;
        while (index-- && contains(c)) c = next(disk, c, false);
        return c;
    }

    // The clusters are those of this file, as far as FAT and bitmap can tell.
    template<class Disk>
    bool check(Disk& disk, File& f) const {
        if (f.checked) return true;
        uint32_t c = f.first_clus;
        const uint32_t n = count(f.size);
        if (!n && c) return false;
        for (uint32_t i = 0; i < n; ++i) {
            if (c == root || bit(disk, c) != 1) return false;
            c = next(disk, c, f.contiguous);
        }
        if (n && !f.contiguous && c != kLastCluster) return false;
        f.checked = true;
        return true;
    }

    template<class Disk>
    bool shrink(Disk& disk, File& f, uint32_t keep, uint32_t n) {
        if (keep >= n) return true;
        uint32_t c = at(disk, f, keep);
        if (keep && !f.contiguous && !link(disk, at(disk, f, keep - 1), kLastCluster)) return false;
        uint32_t run_start = 0, run_len = 0;
        for (uint32_t i = keep; i < n; ++i) {
            const uint32_t following = next(disk, c, f.contiguous);
            if (bit(disk, c, 0) != 1 || (!f.contiguous && !link(disk, c, 0))) {
                if (run_len > 0u) disk.discard_sectors(sector(run_start), run_len * sectors);
                return false;
            }
            if (c < hint) hint = c;
            if (run_len > 0u && c == run_start + run_len) {
                ++run_len;
            } else {
                if (run_len > 0u) disk.discard_sectors(sector(run_start), run_len * sectors);
                run_start = c;
                run_len = 1u;
            }
            c = following;
        }
        if (run_len > 0u) disk.discard_sectors(sector(run_start), run_len * sectors);
        if (!keep) {
            f.first_clus = 0;
            f.contiguous = false;
        }
        return true;
    }

    // Prefer adjacent clusters. Materialize the FAT only on fragmentation.
    template<class Disk>
    bool grow(Disk& disk, File& f, uint32_t need) {
        const uint32_t before = count(f.size);
        if (need <= before) return true;
        uint32_t tail = before ? at(disk, f, before - 1) : 0;
        for (uint32_t n = before; n < need; ++n) {
            uint32_t c = contains(tail + 1) ? tail + 1 : hint;
            uint32_t scanned = 0;
            for (; scanned < clusters; ++scanned) {
                const int in_use = bit(disk, c);
                if (in_use < 0) {
                    failed = true;
                    return false;
                }
                if (!in_use) break;
                if (!contains(++c)) c = 2;
            }
            if (scanned == clusters) {
                if (shrink(disk, f, before, n)) return false;
                failed = true;
                return false;
            }
            if (bit(disk, c, 1) != 0) {
                failed = true;
                return false;
            }
            if (!n) {
                f.first_clus = c;
                f.contiguous = true;
            } else {
                if (f.contiguous && c != tail + 1) {
                    for (uint32_t j = f.first_clus; j < tail; ++j) {
                        if (!link(disk, j, j + 1)) {
                            failed = true;
                            return false;
                        }
                    }
                    f.contiguous = false;
                }
                if (!f.contiguous && (!link(disk, c, kLastCluster) || !link(disk, tail, c))) {
                    failed = true;
                    return false;
                }
            }
            tail = c;
            hint = contains(c + 1) ? c + 1 : 2;
        }
        return true;
    }

    // Keep the primary and its secondaries together while recalculating the
    // checksum. Preserve all fields we do not own on an existing file.
    struct Set {
        uint8_t data[kMostSecondaries + 1][kEntrySize]{};

        // False if a volume cannot have this name. Beyond ASCII its hash needs the upper case table.
        bool name(const Volume& v, const char* text, size_t len) {
            if (!len || text[len - 1] == '.' || text[len - 1] == ' ') return false;
            __builtin_memset(data[2], 0, sizeof(data) - sizeof(data[0]) * 2);
            uint16_t hash = 0;
            unsigned n = 0;
            bool fits = true;
            const bool valid = utf8::to_utf16(text, len, [&](uint16_t c) {
                fits = fits && n < kMostNameChars && is_name_char(c) && (c < 128 || v.has_folds);
                if (!fits) return;
                auto* part = data[2 + n / kEntryChars];
                part[0] = kTypeName;
                wr_le16(part + kNameChars + 2 * (n++ % kEntryChars), c);
                hash = name_hash(hash, v.upper(c));
            });
            if (!valid || !fits) return false;
            data[0][kFileSecondaries] = static_cast<uint8_t>(1 + (n + kEntryChars - 1) / kEntryChars);
            data[1][kStreamNameLen] = static_cast<uint8_t>(n);
            wr_le16(data[1] + kStreamNameHash, hash);
            return true;
        }

        template<class Disk>
        bool load(Disk& disk, const Volume& v, const File& f) {
            Entry e;
            return load(disk, v, f, e);
        }

        // An open file that was removed has no entries.
        template<class Disk>
        bool load(Disk& disk, const Volume& v, const File& f, Entry& e) {
            if (!f.entry_sec) return true;
            Cursor pos{f.entry_sec, f.entry_off, f.parent_contiguous};
            for (unsigned i = 0; i <= kMostSecondaries; ++i) {
                const auto* p = disk.sec_get(pos.sec);
                if (!p) return false;
                __builtin_memcpy(data[i], p + pos.off, kEntrySize);
                if (!i && data[i][0] != kTypeFile) return false;
                if (e.accept(data[i])) return i == data[0][kFileSecondaries] && i == 1u + (data[1][kStreamNameLen] + kEntryChars - 1) / kEntryChars;
                if (!e.valid || !pos.step(disk, v)) return false;
            }
            return false;
        }

        // Without a stamp the file keeps its time.
        template<class Disk>
        bool save(Disk& disk, const Volume& v, const File& f, uint32_t stamp, bool remove = false) {
            if (!f.entry_sec) return true;
            auto* stream = data[1];
            stream[kEntryFlags] = f.contiguous ? kCanAllocate | kNoFatChain : kCanAllocate;
            wr_le64(stream + kStreamValid, f.valid);
            wr_le32(stream + kEntryCluster, f.first_clus);
            wr_le64(stream + kEntryLength, f.size);
            if (stamp) {
                if (!(data[0][kFileAttr] & kAttrDir)) data[0][kFileAttr] |= kAttrArchive;
                wr_le32(data[0] + kFileWriteTime, stamp);
                data[0][kFileWriteTenMs] = 0;
                data[0][kFileWriteZone] = 0;
            }
            const uint16_t sum = entry_set_sum(data[0]);
            Cursor pos{f.entry_sec, f.entry_off, f.parent_contiguous};
            for (unsigned i = 1; i <= data[0][kFileSecondaries]; ++i) {
                if (!pos.step(disk, v)) return false;
                auto* p = disk.sec_get(pos.sec);
                if (!p) return false;
                if (remove) data[i][0] &= static_cast<uint8_t>(~kTypeInUse);
                __builtin_memcpy(p + pos.off, data[i], kEntrySize);
                if (!disk.sec_write(pos.sec, p)) return false;
            }
            auto* p = disk.sec_get(f.entry_sec);
            if (!p) return false;
            wr_le16(data[0] + kFileSum, sum);
            if (remove) data[0][0] &= static_cast<uint8_t>(~kTypeInUse);
            __builtin_memcpy(p + f.entry_off, data[0], kEntrySize);
            return disk.sec_write(f.entry_sec, p);
        }
    };

    // One more cluster of free entries. The root directory has no entry of its own.
    template<class Disk>
    bool grow_dir(Disk& disk, File& dir, uint32_t stamp) {
        const uint32_t bytes = sectors * 512;
        File f = dir;
        Set set;
        if (dir.entry_sec) {
            if (!set.load(disk, *this, dir)) return false;
        } else {
            f.contiguous = false;
            f.size = 0;
            for (uint32_t c = f.first_clus; contains(c) && f.size < kMostDirBytes; c = next(disk, c, false)) f.size += bytes;
        }
        const uint32_t n = count(f.size);
        if (f.size > kMostDirBytes - bytes || !mark(disk, true) || !grow(disk, f, n + 1)) return false;
        f.size = f.valid = f.size + bytes;
        if (!disk.transfer(true, sector(at(disk, f, n)), nullptr, nullptr, bytes) ||
            (dir.entry_sec && !set.save(disk, *this, f, stamp))) failed = true;
        if (!failed && dir.entry_sec) dir = f;
        return !failed;
    }

    int32_t error() const { return failed ? abi::kErrIo : abi::kErrNoMem; }

    // Finds room for n entries in a directory, which may grow for them.
    template<class Disk>
    bool place(Disk& disk, File& dir, unsigned n, File& f, uint32_t stamp) {
        do {
            Cursor pos{sector(dir.first_clus), 0, dir.contiguous};
            unsigned free = 0;
            const uint32_t slots = (dir.size ? dir.size : kMostDirBytes) / kEntrySize;
            for (uint32_t i = 0; i < slots; ++i) {
                const auto* p = disk.sec_get(pos.sec);
                if (!p) return false;
                if (p[pos.off] & kTypeInUse) free = 0;
                else {
                    if (!free) {
                        f.entry_sec = pos.sec;
                        f.entry_off = pos.off;
                        f.parent_contiguous = dir.contiguous;
                    }
                    if (++free == n) return true;
                }
                if (!pos.step(disk, *this)) break;
            }
        } while (grow_dir(disk, dir, stamp));
        return false;
    }

    // A new file, or a directory with one cluster of free entries
    template<class Disk>
    int32_t create(Disk& disk, File& dir, const char* name, size_t len, File& f, uint32_t stamp, bool directory = false) {
        Set set;
        if (!set.name(*this, name, len)) return abi::kErrInval;
        if (dir.attr & kAttrReadOnly) return abi::kErrPerm;
        auto& data = set.data;
        data[0][0] = kTypeFile;
        data[0][kFileAttr] = directory ? kAttrDir : kAttrArchive;
        wr_le32(data[0] + kFileCreateTime, stamp);
        wr_le32(data[0] + kFileAccessTime, stamp);
        data[1][0] = kTypeStream;
        File made;
        made.attr = data[0][kFileAttr];
        if (!place(disk, dir, data[0][kFileSecondaries] + 1u, made, stamp) || !mark(disk, true)) return error();
        if (directory) {
            if (!grow(disk, made, 1)) return error();
            made.size = made.valid = sectors * 512;
            if (!disk.transfer(true, sector(made.first_clus), nullptr, nullptr, sectors * 512)) failed = true;
        }
        if (failed || !set.save(disk, *this, made, stamp)) failed = true;
        if (!failed) f = made;
        return failed ? abi::kErrIo : abi::kErrOk;
    }

    // Whether a directory has no entries, damaged ones included
    template<class Disk>
    bool empty(Disk& disk, const File& dir) const {
        Cursor pos{sector(dir.first_clus), 0, dir.contiguous};
        const uint32_t slots = dir.size / kEntrySize;
        for (uint32_t i = 0; i < slots; ++i) {
            const auto* p = disk.sec_get(pos.sec);
            if (!p || (p[pos.off] & kTypeInUse)) return false;
            if (!p[pos.off]) return true;
            if (!pos.step(disk, *this)) return i + 1 == slots;
        }
        return true;
    }

    // Takes a file or directory out of its directory. Its clusters stay in use until release().
    template<class Disk>
    bool remove(Disk& disk, const File& f) {
        Set set;
        if (!set.load(disk, *this, f) || !mark(disk, true)) return false;
        if (!set.save(disk, *this, f, 0, true)) failed = true;
        return !failed;
    }

    template<class Disk>
    bool release(Disk& disk, File f) {
        if (!f.size) return true;
        if (!mark(disk, true)) return false;
        if (!shrink(disk, f, 0, count(f.size))) failed = true;
        return !failed;
    }

    // Moves src to a name in dir. The entries of `old`, which has that name already, are replaced in place,
    // so that this needs no space; its clusters are left to release(). It may be src itself.
    template<class Disk>
    int32_t rename(Disk& disk, const File& src, File& dir, const char* name, size_t len, const File* old, File& to, uint32_t stamp) {
        Set from, set;
        Entry e;
        if (!from.load(disk, *this, src, e)) return abi::kErrIo;
        set = from;
        // A name that stays needs no table.
        const bool same = e.used == len && !__builtin_memcmp(e.name, name, len);
        if (!same && !set.name(*this, name, len)) return abi::kErrInval;
        if (dir.attr & kAttrReadOnly) return abi::kErrPerm;
        File at, moved = src;
        if (old) {
            Set was;
            if (!was.load(disk, *this, *old) || was.data[0][kFileSecondaries] != set.data[0][kFileSecondaries]) return abi::kErrIo;
            at = *old;
        } else if (!place(disk, dir, set.data[0][kFileSecondaries] + 1u, at, stamp)) return error();
        moved.entry_sec = at.entry_sec;
        moved.entry_off = at.entry_off;
        moved.parent_contiguous = at.parent_contiguous;
        if (!mark(disk, true)) return error();
        const bool stays = at.entry_sec == src.entry_sec && at.entry_off == src.entry_off;
        if (!set.save(disk, *this, moved, 0) || (!stays && !from.save(disk, *this, src, 0, true))) failed = true;
        if (!failed) to = moved;
        return failed ? abi::kErrIo : abi::kErrOk;
    }

    template<class Disk>
    bool resize(Disk& disk, File& original, uint64_t size, uint32_t stamp) {
        if (size > uint64_t{clusters} * sectors * 512 || (original.attr & (kAttrReadOnly | kAttrDir)) || !check(disk, original)) return false;
        Set set;
        if (!set.load(disk, *this, original) || !mark(disk, true)) return false;
        File f = original;
        if (!grow(disk, f, count(size))) return false;
        if (!shrink(disk, f, count(size), count(f.size))) failed = true;
        f.size = size;
        if (f.valid > size) f.valid = size;
        if (failed || !set.save(disk, *this, f, stamp)) failed = true;
        if (!failed) original = f;
        return !failed;
    }

    template<class Disk>
    bool write(Disk& disk, File& original, uint64_t pos, const char* src, uint32_t len, uint32_t stamp) {
        if (!len) return true;
        const uint32_t bytes = sectors * 512;
        const uint64_t end = pos + len;
        if (end < pos || end > uint64_t{clusters} * bytes || (original.attr & (kAttrReadOnly | kAttrDir)) || !check(disk, original)) return false;
        Set set;
        if (!set.load(disk, *this, original) || !mark(disk, true)) return false;
        File f = original;
        if (!grow(disk, f, count(end))) return false;
        // ValidDataLength lets truncate grow without exposing stale bytes.
        // Fill holes before publishing the new initialized prefix.
        uint64_t off = pos > f.valid ? f.valid : pos;
        uint32_t c = at(disk, f, static_cast<uint32_t>(off / bytes));
        while (off < end) {
            if (!contains(c)) break;
            const uint32_t sec = sector(c) + (off % bytes) / 512;
            uint32_t n = bytes - off % bytes;
            const uint64_t left = (off < pos ? pos : end) - off;
            if (n > left) n = static_cast<uint32_t>(left);
            if (!(off % 512) && n >= 512) {
                n &= ~511u;
                if (!disk.transfer(true, sec, nullptr, off < pos ? nullptr : src, n)) break;
            } else {
                if (n > 512 - off % 512) n = 512 - off % 512;
                auto* p = disk.sec_get(sec);
                if (!p) break;
                if (off < pos) __builtin_memset(p + off % 512, 0, n);
                else __builtin_memcpy(p + off % 512, src, n);
                if (!disk.sec_write(sec, p)) break;
            }
            if (off >= pos) src += n;
            off += n;
            if (!(off % bytes) && off < end) c = next(disk, c, f.contiguous);
        }
        if (end > f.size) f.size = end;
        if (end > f.valid) f.valid = end;
        if (off != end || !set.save(disk, *this, f, stamp)) failed = true;
        if (!failed) original = f;
        return !failed;
    }
};

} // namespace exfat
