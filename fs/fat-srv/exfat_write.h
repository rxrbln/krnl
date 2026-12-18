// exFAT allocation bitmap, file entry sets and regular file writes
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "exfat.h"

namespace exfat {

struct WritableVolume : Volume {
    static constexpr uint32_t kEnd = 0xffffffffu;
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
            off += 32;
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
        if (!b || b[110] != 1 || abi::rd_le16(b + 106)) return false;
        uint32_t start = 0;
        Cursor pos{sector(root), 0, false};
        for (uint32_t n = 0; n < (256u << 20) / 32; ++n) {
            const uint8_t* p = disk.sec_get(pos.sec);
            if (!p) return false;
            p += pos.off;
            if (!*p) break;
            if (*p == 0x81) {
                if (start || p[1] || abi::rd_le64(p + 24) != (clusters + 7u) / 8) return false;
                start = abi::rd_le32(p + 20);
                if (!contains(start)) return false;
            } else if ((*p & 0xe0) == 0x80 && *p != 0x82 && *p != 0x83 && *p != 0x85) return false;
            if (!pos.step(disk, *this)) break;
        }
        if (!start) return false;
        const uint32_t length = count((clusters + 7u) / 8);
        for (uint32_t i = 0; i < length; ++i) {
            if (!contains(start + i) || next(disk, start + i, false) != (i + 1 == length ? kEnd : start + i + 1)) return false;
        }
        bitmap = sector(start);
        for (uint32_t i = 0; i < length; ++i) if (bit(disk, start + i) != 1) return false;
        return bit(disk, root) == 1;
    }

    template<class Disk>
    bool count_free(Disk& disk, uint32_t& free) const {
        const uint8_t* boot = disk.sec_get(0);
        if (!boot) return false;
        const unsigned active = boot[106] & 1u;
        uint32_t start = 0;
        Cursor pos{sector(root), 0, false};
        for (uint32_t n = 0; n < (256u << 20) / 32; ++n) {
            const uint8_t* p = disk.sec_get(pos.sec);
            if (!p || !p[pos.off]) break;
            p += pos.off;
            if (p[0] == 0x81 && p[1] == active) {
                if (abi::rd_le64(p + 24) < (uint64_t{clusters} + 7) / 8) return false;
                start = abi::rd_le32(p + 20);
                break;
            }
            if (!pos.step(disk, *this)) break;
        }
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
        p[106] = busy ? 2 : 0;
        p[112] = 0xff; // unknown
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
        abi::wr_le32(p + (c % 128) * 4, to);
        return disk.sec_write(sec, p);
    }

    template<class Disk>
    uint32_t at(Disk& disk, const File& f, uint32_t index) const {
        uint32_t c = f.first_clus;
        if (f.contiguous) return c + index;
        while (index-- && contains(c)) c = next(disk, c, false);
        return c;
    }

    template<class Disk>
    bool check(Disk& disk, File& f) const {
        if (!f.entry_sec || (f.attr & 17)) return false;
        if (f.checked) return true;
        uint32_t c = f.first_clus;
        const uint32_t n = count(f.size);
        if (!n && c) return false;
        for (uint32_t i = 0; i < n; ++i) {
            if (c == root || bit(disk, c) != 1) return false;
            c = next(disk, c, f.contiguous);
        }
        if (n && !f.contiguous && c != kEnd) return false;
        f.checked = true;
        return true;
    }

    template<class Disk>
    bool shrink(Disk& disk, File& f, uint32_t keep, uint32_t n) {
        if (keep >= n) return true;
        uint32_t c = at(disk, f, keep);
        if (keep && !f.contiguous && !link(disk, at(disk, f, keep - 1), kEnd)) return false;
        for (uint32_t i = keep; i < n; ++i) {
            const uint32_t following = next(disk, c, f.contiguous);
            if (bit(disk, c, 0) != 1 || (!f.contiguous && !link(disk, c, 0))) return false;
            if (c < hint) hint = c;
            c = following;
        }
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
                if (!f.contiguous && (!link(disk, c, kEnd) || !link(disk, tail, c))) {
                    failed = true;
                    return false;
                }
            }
            tail = c;
            hint = contains(c + 1) ? c + 1 : 2;
        }
        return true;
    }

    static uint16_t add(uint16_t sum, uint8_t byte) {
        return static_cast<uint16_t>(((sum >> 1) | (sum << 15)) + byte);
    }

    // Keep the primary and its secondaries together while recalculating the
    // checksum. Preserve all fields we do not own on an existing file.
    struct Set {
        uint8_t data[19][32]{};

        template<class Disk>
        bool load(Disk& disk, const Volume& v, const File& f) {
            Cursor pos{f.entry_sec, f.entry_off, f.parent_contiguous};
            Entry e;
            for (unsigned i = 0; i < 19; ++i) {
                const auto* p = disk.sec_get(pos.sec);
                if (!p) return false;
                __builtin_memcpy(data[i], p + pos.off, 32);
                if (!i && data[i][0] != 0x85) return false;
                if (e.accept(data[i])) return i == data[0][1] && i == 1u + (data[1][3] + 14u) / 15;
                if (!e.valid || !pos.step(disk, v)) return false;
            }
            return false;
        }

        template<class Disk>
        bool save(Disk& disk, const Volume& v, const File& f, uint32_t stamp, bool remove = false) {
            auto* stream = data[1];
            stream[1] = f.contiguous ? 3 : 1;
            abi::wr_le64(stream + 8, f.valid);
            abi::wr_le32(stream + 20, f.first_clus);
            abi::wr_le64(stream + 24, f.size);
            data[0][4] |= 32;
            abi::wr_le32(data[0] + 12, stamp);
            data[0][21] = 0;
            data[0][23] = 0;
            uint16_t sum = 0;
            Cursor pos{f.entry_sec, f.entry_off, f.parent_contiguous};
            for (unsigned i = 0; i <= data[0][1]; ++i) {
                for (unsigned j = 0; j < 32; ++j) if (i || (j != 2 && j != 3)) sum = add(sum, data[i][j]);
                if (!i) continue;
                if (!pos.step(disk, v)) return false;
                auto* p = disk.sec_get(pos.sec);
                if (!p) return false;
                if (remove) data[i][0] &= 0x7f;
                __builtin_memcpy(p + pos.off, data[i], 32);
                if (!disk.sec_write(pos.sec, p)) return false;
            }
            auto* p = disk.sec_get(f.entry_sec);
            if (!p) return false;
            abi::wr_le16(data[0] + 2, sum);
            if (remove) data[0][0] &= 0x7f;
            __builtin_memcpy(p + f.entry_off, data[0], 32);
            return disk.sec_write(f.entry_sec, p);
        }
    };

    template<class Disk>
    bool create(Disk& disk, const File& dir, const char* name, size_t len, File& f, uint32_t stamp) {
        if (!len || len > 255 || name[len - 1] == '.' || name[len - 1] == ' ' || (dir.attr & 1)) return false;
        Set set;
        auto& data = set.data;
        data[0][0] = 0x85;
        data[0][1] = 1 + (len + 14) / 15;
        abi::wr_le32(data[0] + 8, stamp);
        abi::wr_le32(data[0] + 16, stamp);
        data[1][0] = 0xc0;
        data[1][3] = len;
        uint16_t hash = 0;
        for (size_t i = 0; i < len; ++i) {
            const unsigned char c = name[i];
            if (c < 32 || c >= 127 || c == '"' || c == '*' || c == '/' || c == ':' || c == '<' ||
                c == '>' || c == '?' || c == '\\' || c == '|') return false;
            hash = add(add(hash, c >= 'a' && c <= 'z' ? c - 32 : c), 0);
            auto* part = data[2 + i / 15];
            part[0] = 0xc1;
            part[2 + 2 * (i % 15)] = c;
        }
        abi::wr_le16(data[1] + 4, hash);
        Cursor pos{sector(dir.first_clus), 0, dir.contiguous};
        unsigned free = 0;
        const uint32_t slots = (dir.size ? dir.size : 256u << 20) / 32;
        for (uint32_t i = 0; i < slots; ++i) {
            const auto* p = disk.sec_get(pos.sec);
            if (!p) return false;
            if (p[pos.off] & 0x80) free = 0;
            else {
                if (!free) {
                    f = {};
                    f.entry_sec = pos.sec;
                    f.entry_off = pos.off;
                    f.parent_contiguous = dir.contiguous;
                    f.attr = 32;
                }
                if (++free > data[0][1]) {
                    if (!mark(disk, true)) return false;
                    if (!set.save(disk, *this, f, stamp)) failed = true;
                    return !failed;
                }
            }
            if (!pos.step(disk, *this)) break;
        }
        return false;
    }

    template<class Disk>
    bool resize(Disk& disk, File& original, uint64_t size, uint32_t stamp, bool remove = false) {
        if (size > uint64_t{clusters} * sectors * 512 || !check(disk, original)) return false;
        Set set;
        if (!set.load(disk, *this, original) || !mark(disk, true)) return false;
        File f = original;
        if (!grow(disk, f, count(size))) return false;
        if (!shrink(disk, f, count(size), count(f.size))) failed = true;
        f.size = size;
        if (f.valid > size) f.valid = size;
        if (failed || !set.save(disk, *this, f, stamp, remove)) failed = true;
        if (!failed) original = f;
        return !failed;
    }

    template<class Disk>
    bool write(Disk& disk, File& original, uint64_t pos, const char* src, uint32_t len, uint32_t stamp) {
        if (!len) return true;
        const uint32_t bytes = sectors * 512;
        const uint64_t end = pos + len;
        if (end < pos || end > uint64_t{clusters} * bytes || !check(disk, original)) return false;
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
