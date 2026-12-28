// fsck.exfat core: finds and repairs damage of exFAT volumes
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/sort.h"
#include "common/volume_io.h"
#include "fs/exfat.h"

namespace exfat {

// Everything is corrected in memory, so that what follows is judged with it; only a repair writes.
struct Checker {
    const usr::VolumeIo& io;
    const bool repair;
    const bool save_lost; // as files in the root directory, instead of freeing them
    const uint32_t stamp; // date and time of these files

    Geometry g{};
    usr::Vec<uint8_t> marked{}; // a bit for each cluster in use, as in the allocation bitmap
    usr::Vec<uint8_t> bitmap{}; // that of the volume; empty if it is lost
    usr::Vec<Fold> folds{};
    uint32_t bitmap_first = 0, upcase_first = 0; // 0: to be made again
    bool io_failed = false, writes = false, has_label = false;
    uint32_t files = 0, dirs = 0, found = 0;

    usr::Vec<uint8_t> root{};
    usr::Vec<uint32_t> root_clusters{};
    bool root_changed = false;

    struct Dir {
        uint32_t first;
        uint32_t count; // of clusters
        bool     contiguous;
        size_t   path; // where it is in the paths, up to a NUL
    };
    usr::Vec<Dir> pending{};
    usr::Vec<char> paths{};

    // Files with damaged entries come last, so that they cannot take the clusters of others.
    struct Doubt {
        Dir      dir;
        uint32_t index;
        bool     intact; // its checksum is right
        bool     odd;    // but not its values
    };
    usr::Vec<Doubt> doubts{};
    usr::Vec<char> doubt_paths{};

    static constexpr uint32_t kNone = ~0u;

    [[gnu::format(printf, 2, 3)]] void problem(const char* pattern, ...) {
        va_list ap;
        ++found;
        va_start(ap, pattern);
        io.vsay(pattern, ap);
        va_end(ap);
    }

    static unsigned long long num(uint64_t v) { return v; }

    // The volume counts as not unmounted from the first change to the last one.
    bool put(uint64_t at, const void* data, size_t len) {
        if (!writes) {
            usr::Vec<uint8_t> boot;
            writes = true;
            if (!boot.resize(size_t{1} << g.sector_bits) || !io.get(0, boot.data(), boot.size())) return false;
            wr_le16(&boot[kBsFlags], static_cast<uint16_t>(rd_le16(&boot[kBsFlags]) | kFlagDirty));
            if (!io.put(0, boot.data(), boot.size())) return false;
        }
        return io.put(at, data, len);
    }

    // --- The FAT, of which only the parts in use are read ---

    static constexpr uint32_t kPageBytes = 4096, kPageEntries = kPageBytes / 4;
    usr::Vec<uint32_t> page_of{}; // where a part is in the pages, from 1
    usr::Vec<uint32_t> page_at{};
    usr::Vec<uint8_t>  pages{};
    usr::Vec<uint8_t>  page_changed{};

    size_t page_len(uint32_t page) const {
        const uint64_t left = (uint64_t{g.fat_length} << g.sector_bits) - uint64_t{page} * kPageBytes;
        return left < kPageBytes ? static_cast<size_t>(left) : kPageBytes;
    }

    uint8_t* entry(uint32_t c, bool change) {
        const uint32_t page = c / kPageEntries;
        if (page_of[page] == 0) {
            const size_t at = pages.size();
            if (!pages.resize(at + kPageBytes) || !page_at.push(page) || !page_changed.push(0) ||
                !io.get(g.fat_at() + uint64_t{page} * kPageBytes, &pages[at], page_len(page))) return io_failed = true, nullptr;
            page_of[page] = static_cast<uint32_t>(page_at.size());
        }
        const uint32_t slot = page_of[page] - 1;
        if (change) page_changed[slot] = 1;
        return &pages[size_t{slot} * kPageBytes + c % kPageEntries * 4];
    }
    uint32_t get(uint32_t c) {
        const uint8_t* const e = entry(c, false);
        return e ? rd_le32(e) : kFreeCluster;
    }
    void set(uint32_t c, uint32_t to) {
        if (uint8_t* const e = entry(c, true)) wr_le32(e, to);
    }

    static bool bit(const usr::Vec<uint8_t>& bits, uint32_t c) { return (bits[(c - kFirstCluster) / 8] >> ((c - kFirstCluster) % 8) & 1) != 0; }
    bool is_marked(uint32_t c) const { return bit(marked, c); }
    void mark(uint32_t c, bool on) {
        uint8_t& byte = marked[(c - kFirstCluster) / 8];
        const auto mask = static_cast<uint8_t>(1u << ((c - kFirstCluster) % 8));
        byte = static_cast<uint8_t>(on ? byte | mask : byte & ~mask);
    }

    // --- Clusters ---

    enum class End { kGood, kInvalid, kFree, kBad, kTaken, kNoMark };
    static const char* text(End e) {
        return e == End::kInvalid ? "goes on at a cluster that does not exist" : e == End::kFree ? "has a free cluster" : e == End::kBad ? "has a bad cluster" : e == End::kNoMark ? "has no mark at its end" : "has a cluster of another file, or of itself";
    }

    // Marks up to "need" clusters, by the FAT or one after the other, up to the first wrong one. A chain ends after them, and "more" clusters of it become free.
    End trace(uint32_t first, bool contiguous, uint64_t need, uint32_t& have, uint32_t& more) {
        uint32_t c = first, last = 0;
        End end = End::kGood;
        more = 0;
        for (have = 0; have < need; ++have) {
            if (!contiguous && have > 0 && c == kLastCluster) return End::kGood;
            const uint32_t next = contiguous || !g.contains(c) ? c + 1 : get(c);
            end = !g.contains(c) ? c == kBadCluster ? End::kBad : c == kFreeCluster && have > 0 ? End::kFree : End::kInvalid : is_marked(c) ? End::kTaken :
                  !contiguous && next == kFreeCluster ? End::kFree : !contiguous && next == kBadCluster ? End::kBad : End::kGood;
            if (end != End::kGood) break;
            mark(c, true);
            last = c;
            c = next;
        }
        if (contiguous || have == 0 || (end == End::kGood && c == kLastCluster)) return end;
        set(last, kLastCluster);
        if (end != End::kGood) return end;
        for (; g.contains(c) && !is_marked(c); ++more) {
            const uint32_t next = get(c);
            if (next == kFreeCluster || next == kBadCluster) break;
            set(c, kFreeCluster);
            c = next;
        }
        return more ? End::kGood : End::kNoMark;
    }

    uint64_t clusters_for(uint64_t bytes) const { return (bytes >> g.cluster_bits) + ((bytes & (g.cluster_size() - 1)) != 0); }

    bool load(uint32_t first, uint32_t count, bool contiguous, usr::Vec<uint32_t>& clusters, usr::Vec<uint8_t>& data) {
        clusters.clear();
        data.clear();
        for (uint32_t c = first, i = 0; i < count; ++i, c = contiguous ? c + 1 : get(c)) {
            if (!clusters.push(c)) return false;
        }
        if (!data.resize(size_t{count} << g.cluster_bits)) return false;
        for (size_t i = 0; i < clusters.size(); ++i) {
            if (!io.get(g.cluster_at(clusters[i]), &data[i << g.cluster_bits], g.cluster_size())) return false;
        }
        return !io_failed;
    }

    bool store(const usr::Vec<uint32_t>& clusters, const usr::Vec<uint8_t>& data) {
        for (size_t i = 0; repair && i < clusters.size(); ++i) {
            if (!put(g.cluster_at(clusters[i]), &data[i << g.cluster_bits], g.cluster_size())) return false;
        }
        return true;
    }

    // Clusters one after the other that are not in use, 0 if there are none. The FAT gets them as a chain.
    uint32_t allocate(uint32_t count) {
        uint32_t run = 0;
        for (uint32_t c = kFirstCluster; g.contains(c); ++c) {
            run = is_marked(c) || get(c) == kBadCluster ? 0 : run + 1;
            if (run < count) continue;
            const uint32_t first = c - count + 1;
            for (uint32_t i = first; i <= c; ++i) mark(i, true), set(i, i == c ? kLastCluster : i + 1);
            return first;
        }
        return 0;
    }

    // --- Entry sets of files ---

    static uint32_t name_entries(uint32_t len) { return (len + kEntryChars - 1) / kEntryChars; }
    static uint8_t* char_at(uint8_t* set, uint32_t i) { return set + (2 + i / kEntryChars) * kEntrySize + kNameChars + 2 * (i % kEntryChars); }
    static const uint8_t* char_at(const uint8_t* set, uint32_t i) { return char_at(const_cast<uint8_t*>(set), i); }

    uint16_t upper_at(const uint8_t* set, uint32_t i) const { return upper(folds.data(), folds.size(), rd_le16(char_at(set, i))); }

    uint16_t hash_of(const uint8_t* set) const {
        uint16_t hash = 0;
        for (uint32_t i = 0; i < set[kEntrySize + kStreamNameLen]; ++i) hash = name_hash(hash, upper_at(set, i));
        return hash;
    }

    static uint16_t sum_of(const uint8_t* set) {
        return entry_set_sum(set);
    }

    // For messages
    static void text_of(const uint8_t* set, usr::Vec<char>& out) {
        NameText t;
        out.clear();
        for (uint32_t i = 0; i < set[kEntrySize + kStreamNameLen]; ++i) {
            const uint16_t c = rd_le16(char_at(set, i));
            if (!t.append(c)) t.surrogate = 0, (void)t.append('?');
        }
        (void)(out.append(t.name, t.used) && out.push('\0'));
    }

    // Gives a set another, short name in its place. Entries that are left over become free.
    void rename(uint8_t* set, const char* name, uint32_t len) const {
        const uint32_t old = name_entries(set[kEntrySize + kStreamNameLen]), now = name_entries(len), count = set[kFileSecondaries];
        for (uint32_t i = 1 + old; i < count && now < old; ++i) __builtin_memcpy(set + (i + 1 + now - old) * kEntrySize, set + (i + 1) * kEntrySize, kEntrySize);
        for (uint32_t i = count + 1 + now - old; i <= count; ++i) __builtin_memset(set + i * kEntrySize, 0, kEntrySize), set[i * kEntrySize] = kTypeName & ~kTypeInUse;
        set[kFileSecondaries] = static_cast<uint8_t>(count + now - old);
        for (uint32_t i = 0; i < now; ++i) __builtin_memset(set + (2 + i) * kEntrySize, 0, kEntrySize), set[(2 + i) * kEntrySize] = kTypeName;
        for (uint32_t i = 0; i < len; ++i) wr_le16(char_at(set, i), static_cast<uint8_t>(name[i]));
        set[kEntrySize + kStreamNameLen] = static_cast<uint8_t>(len);
        wr_le16(set + kEntrySize + kStreamNameHash, hash_of(set));
        wr_le16(set + kFileSum, sum_of(set));
    }

    struct Name {
        uint32_t index;
        uint16_t hash;
        bool     invalid;
    };

    bool same_name(const uint8_t* a, const uint8_t* b) const {
        const uint32_t len = a[kEntrySize + kStreamNameLen];
        if (len != b[kEntrySize + kStreamNameLen]) return false;
        for (uint32_t i = 0; i < len; ++i) if (upper_at(a, i) != upper_at(b, i)) return false;
        return true;
    }

    // A name like FSCK0001.REN that a directory does not have
    uint32_t new_name(const usr::Vec<uint8_t>& dir, uint32_t& number, const char* ending, char (&out)[24]) const {
        for (;; ++number) {
            (void)abi::fmt_buf(out, "FSCK%04u.%s", number, ending);
            uint32_t len = 0;
            while (out[len]) ++len;
            bool taken = false;
            for (size_t at = 0; at + 3 * kEntrySize <= dir.size() && !taken; at += kEntrySize) {
                const uint8_t* const set = &dir[at];
                if (set[0] != kTypeFile || set[kEntrySize] != kTypeStream || set[kEntrySize + kStreamNameLen] != len) continue;
                taken = true;
                for (uint32_t i = 0; i < len && taken; ++i) taken = upper_at(set, i) == static_cast<uint8_t>(out[i]);
            }
            if (!taken) return ++number, len;
        }
    }

    // How many entries belong to the file at "set", of "left" ones; 0 if it cannot be one. The length of the name is corrected by the name itself.
    static uint32_t measure(uint8_t* set, size_t left, bool intact) {
        uint32_t names = 0, len = 0;
        if (intact && set[kFileSecondaries] + 1u < left) left = set[kFileSecondaries] + 1u;
        if (left < 3 || set[kEntrySize] != kTypeStream) return 0;
        while (2 + names < left && names < kMostSecondaries - 1 && set[(2 + names) * kEntrySize] == kTypeName) ++names;
        uint8_t& said = set[kEntrySize + kStreamNameLen];
        if (names == 0) return 0;
        if (name_entries(said) != names) {
            while (len < names * kEntryChars && len < kMostNameChars && rd_le16(char_at(set, len)) != 0) ++len;
            if (len == 0) return 0;
            said = static_cast<uint8_t>(len);
            for (uint32_t i = 2 + name_entries(len); i < 2 + names; ++i) set[i * kEntrySize] &= static_cast<uint8_t>(~kTypeInUse);
            names = name_entries(len);
        }
        uint32_t n = 2 + names;
        while (n < left && n <= kMostSecondaries && is_benign_secondary(set[n * kEntrySize]) && (intact || set[n * kEntrySize] <= kTypeVendorAllocation)) ++n;
        return n;
    }

    static bool is_zero(const uint8_t* p, size_t len) {
        for (size_t i = 0; i < len; ++i) if (p[i] != 0) return false;
        return true;
    }

    // Counts entries that directories have, and data that they do not have.
    bool count_entries(uint32_t first, uint32_t count, bool contiguous, uint32_t& good, uint32_t& bad) {
        usr::Vec<uint8_t> data;
        good = bad = 0;
        if (!data.resize(g.cluster_size())) return false;
        for (uint32_t c = first, n = 0; n < count; ++n, c = contiguous ? c + 1 : get(c)) {
            if (!io.get(g.cluster_at(c), data.data(), data.size())) return false;
            for (size_t at = 0; at < data.size(); at += kEntrySize) {
                const uint8_t type = data[at] | kTypeInUse;
                if (!is_zero(&data[at], kEntrySize)) (type == kTypeFile || type == kTypeStream || type == kTypeName ? good : bad) += 1;
            }
        }
        return !io_failed;
    }

    // The clusters that a benign entry has for itself
    bool check_extra(uint8_t* e, uint8_t flags, const char* path) {
        const uint64_t size = rd_le64(e + kEntryLength), need = clusters_for(size);
        const uint32_t first = rd_le32(e + kEntryCluster);
        uint32_t have = 0, more = 0;
        if ((flags & kCanAllocate) == 0 || first == 0) return true;
        const End end = trace(first, (flags & kNoFatChain) != 0, need, have, more);
        if (need != 0 && have == need && end == End::kGood && !more) return true;
        problem("%s/: an additional entry %s", path, end != End::kGood ? text(end) : "has another size than its clusters");
        if (have != need || have == 0) wr_le32(e + kEntryCluster, have ? first : 0), wr_le64(e + kEntryLength, uint64_t{have} << g.cluster_bits);
        return false;
    }

    // --- Directories ---

    bool check_dir(const Dir& d) {
        usr::Vec<uint32_t> own_clusters;
        usr::Vec<uint8_t> own_data;
        usr::Vec<Name> names;
        usr::Vec<char> own_path, name;
        const bool is_root = d.first == g.root;
        usr::Vec<uint8_t>& data = is_root ? root : own_data;
        if (!own_path.append(&paths[d.path], paths.size() - d.path) || !paths.resize(d.path)) return false;
        if (!is_root && !load(d.first, d.count, d.contiguous, own_clusters, own_data)) return false;
        const char* const path = own_path.data();
        const size_t path_size = own_path.size() - 1, count = data.size() / kEntrySize;
        bool changed = false;
        uint32_t orphans = 0;
        ++dirs;

        const auto drop = [&](uint8_t* e) { e[0] &= static_cast<uint8_t>(~kTypeInUse), changed = true; };
        const auto tell_orphans = [&] {
            if (orphans) problem("%s/: %u entries belong to no file", path, orphans);
            orphans = 0;
        };

        for (size_t i = 0, n = 0; i < count; i += n) {
            uint8_t* const e = &data[i * kEntrySize];
            const uint8_t type = e[0];
            n = 1;
            if ((type & kTypeSecondary) == 0 || type < kTypeInUse) tell_orphans();
            if (type == kTypeEnd) {
                size_t next = i + 1;
                while (next < count && data[next * kEntrySize] < kTypeInUse) ++next;
                const bool is_last = next == count; // else some systems show the entries behind it, and others do not
                for (next = is_last ? i : next; next < count && is_last && data[next * kEntrySize] == kTypeEnd;) ++next;
                if (next == count) break;
                problem("%s/: entries behind the end of the directory", path);
                if (is_last) {
                    __builtin_memset(&data[i * kEntrySize], 0, (count - i) * kEntrySize);
                    changed = true;
                    break;
                }
                for (; i < next; ++i) if (data[i * kEntrySize] == kTypeEnd) data[i * kEntrySize] = kTypeFile & ~kTypeInUse;
                changed = true;
                n = 0;
                continue;
            }
            if (type < kTypeInUse) continue;
            if ((type & kTypeSecondary) != 0) {
                ++orphans;
                drop(e);
                continue;
            }
            if (type != kTypeFile) {
                if (is_root && (type == kTypeBitmap || type == kTypeUpcase || type == kTypeLabel)) continue; // see read_system()
                if ((type & kTypeBenign) == 0) {
                    problem("%s/: invalid entry of type %02x", path, type);
                    drop(e);
                    continue;
                }
                while (n <= e[kFileSecondaries] && i + n < count && is_benign_secondary(e[n * kEntrySize])) ++n;
                bool good = e[kFileSecondaries] == n - 1 && sum_of(e) == rd_le16(e + kFileSum);
                if (!good) problem("%s/: an entry of type %02x is damaged", path, type);
                else good = check_extra(e, e[4], path);
                for (size_t k = 1; good && k < n; ++k) good = check_extra(e + k * kEntrySize, e[k * kEntrySize + kEntryFlags], path);
                if (!good) drop(e), n = 1;
                continue;
            }

            const uint8_t said_len = i + 1 < count ? e[kEntrySize + kStreamNameLen] : 0;
            const bool intact = e[kFileSecondaries] <= kMostSecondaries && i + e[kFileSecondaries] < count && sum_of(e) == rd_le16(e + kFileSum);
            n = measure(e, count - i, intact);
            if (n == 0) {
                problem("%s/: a file without its other entries", path);
                drop(e);
                n = 1;
                continue;
            }
            text_of(e, name);
            if (name.failed()) return false;
            uint8_t* const stream = e + kEntrySize;
            bool fix = e[kFileSecondaries] != n - 1 || said_len != stream[kStreamNameLen];
            if (fix) problem("%s/%s: wrong count of entries", path, name.data()), e[kFileSecondaries] = static_cast<uint8_t>(n - 1);
            else if (!intact) problem("%s/%s: wrong checksum", path, name.data()), fix = true;
            const uint16_t hash = hash_of(e);
            if (hash != rd_le16(stream + kStreamNameHash)) problem("%s/%s: wrong hash of the name", path, name.data()), wr_le16(stream + kStreamNameHash, hash), fix = true;
            bool has_rest = false;
            for (uint32_t k = stream[kStreamNameLen]; k < name_entries(stream[kStreamNameLen]) * kEntryChars; ++k) {
                if (rd_le16(char_at(e, k)) != 0) has_rest = true, wr_le16(char_at(e, k), 0);
            }
            if (has_rest) problem("%s/%s: characters behind the end of the name", path, name.data()), fix = true;
            Name entry{static_cast<uint32_t>(i), hash, false};
            bool half = false; // of a character beyond 16 bits
            for (uint32_t k = 0; k < stream[kStreamNameLen]; ++k) {
                const uint16_t c = rd_le16(char_at(e, k));
                entry.invalid = entry.invalid || !is_name_char(c) || half != ((c & 0xFC00) == 0xDC00);
                half = (c & 0xFC00) == 0xD800;
            }
            entry.invalid = entry.invalid || half;
            for (size_t k = 2 + name_entries(stream[kStreamNameLen]); k < n; ++k) {
                if (!check_extra(e + k * kEntrySize, e[k * kEntrySize + kEntryFlags], path)) fix = true;
            }

            bool stays = true;
            const bool odd = fix || is_odd(e);
            fix = check_times(e, path, name.data()) || fix;
            if (!intact || odd || !has_own_clusters(e)) {
                const Doubt doubt{{d.first, d.count, d.contiguous, doubt_paths.size()}, static_cast<uint32_t>(i), intact, odd};
                if (!doubt_paths.append(path, path_size + 1) || !doubts.push(doubt)) return false;
            } else {
                stays = check_stream(e, path, path_size, name, false, fix);
            }
            if (io_failed) return false;
            if (stays && !names.push(entry)) return false;
            if (fix) wr_le16(e + kFileSum, sum_of(e)), changed = true;
            if (!stays) for (size_t k = 0; k < n; ++k) drop(e + k * kEntrySize);
        }
        tell_orphans();

        uint32_t number = 0;
        const auto give_name = [&](const Name& n, const char* why) {
            char fresh[24];
            uint8_t* const set = &data[size_t{n.index} * kEntrySize];
            text_of(set, name);
            const uint32_t len = new_name(data, number, "REN", fresh);
            problem("%s/%s: %s, now %s", path, name.data(), why, fresh);
            rename(set, fresh, len);
            changed = true;
        };
        for (const Name& n : names) if (n.invalid) give_name(n, "invalid name");
        usr::sort(names, [](const Name& a, const Name& b) { return a.hash != b.hash ? a.hash < b.hash : a.index < b.index; });
        for (size_t i = 0; i < names.size(); ++i) {
            for (size_t k = i; k > 0 && names[k - 1].hash == names[i].hash && !names[i].invalid; --k) {
                if (names[k - 1].invalid || !same_name(&data[size_t{names[k - 1].index} * kEntrySize], &data[size_t{names[i].index} * kEntrySize])) continue;
                give_name(names[i], "name exists twice");
                names[i].invalid = true;
            }
        }
        if (is_root) return root_changed = root_changed || changed, true;
        return !changed || store(own_clusters, own_data);
    }

    // Values that a file cannot have
    bool is_odd(const uint8_t* e) const {
        const uint8_t* const stream = e + kEntrySize;
        const uint32_t first = rd_le32(stream + kEntryCluster);
        const uint64_t size = rd_le64(stream + kEntryLength), valid = rd_le64(stream + kStreamValid);
        const bool is_dir = (e[kFileAttr] & kAttrDir) != 0;
        return valid > size || (size == 0) != (first == 0) || (size != 0 && !g.contains(first)) || clusters_for(size) > g.clusters ||
               (size == 0 && (stream[kEntryFlags] & kNoFatChain) != 0) || (is_dir && (valid != size || (size & (g.cluster_size() - 1)) != 0 || size > kMostDirBytes));
    }

    // Exactly that many clusters, none of them in use by something else
    bool is_chain(uint32_t c, uint64_t count) {
        for (; count > 0; --count) {
            if (!g.contains(c) || is_marked(c)) return false;
            c = get(c);
        }
        return c == kLastCluster;
    }

    void mark_chain(uint32_t c) {
        for (; g.contains(c); c = get(c)) mark(c, true);
    }

    // Whether all its clusters are in use as the bitmap says, and by nothing that came before it
    bool has_own_clusters(const uint8_t* e) {
        const uint8_t* const stream = e + kEntrySize;
        const bool contiguous = (stream[kEntryFlags] & kNoFatChain) != 0;
        uint32_t c = rd_le32(stream + kEntryCluster);
        for (uint64_t left = clusters_for(rd_le64(stream + kEntryLength)); left > 0; --left) {
            if (!g.contains(c) || is_marked(c) || (!bitmap.empty() && !bit(bitmap, c))) return false;
            c = contiguous ? c + 1 : get(c);
        }
        return true;
    }

    static bool is_time(uint32_t stamp) {
        const uint32_t month = stamp >> 21 & 15, day = stamp >> 16 & 31;
        return stamp >> 16 == 0 || (month >= 1 && month <= 12 && day >= 1 && (stamp >> 11 & 31) < 24 && (stamp >> 5 & 63) < 60 && (stamp & 31) < 30);
    }

    bool check_times(uint8_t* e, const char* path, const char* name) {
        constexpr uint32_t kFirstTime = 0x210000; // 1980-01-01
        bool wrong = false;
        for (size_t at = kFileCreateTime; at <= kFileAccessTime; at += 4) {
            if (!is_time(rd_le32(e + at))) wrong = true, wr_le32(e + at, kFirstTime);
        }
        if (wrong) problem("%s/%s: a time that does not exist", path, name);
        return wrong;
    }

    bool check_doubt() {
        const Doubt doubt = doubts.back();
        const bool is_root = doubt.dir.first == g.root;
        usr::Vec<uint32_t> clusters;
        usr::Vec<uint8_t> own_data;
        usr::Vec<uint8_t>& data = is_root ? root : own_data;
        usr::Vec<char> path, name;
        bool fix = false;
        doubts.pop();
        if (!path.append(&doubt_paths[doubt.dir.path], doubt_paths.size() - doubt.dir.path) || !doubt_paths.resize(doubt.dir.path) ||
            (!is_root && !load(doubt.dir.first, doubt.dir.count, doubt.dir.contiguous, clusters, own_data))) return false;
        uint8_t* const e = &data[size_t{doubt.index} * kEntrySize];
        const uint32_t n = measure(e, data.size() / kEntrySize - doubt.index, doubt.intact);
        if (n == 0) return false;
        e[kFileSecondaries] = static_cast<uint8_t>(n - 1);
        text_of(e, name);
        const bool stays = check_stream(e, path.data(), path.size() - 1, name, !doubt.intact || doubt.odd, fix);
        if (io_failed || name.failed()) return false;
        if (stays && !fix) return true;
        if (stays) wr_le16(e + kFileSum, sum_of(e));
        for (uint32_t k = 0; k < n && !stays; ++k) e[k * kEntrySize] &= static_cast<uint8_t>(~kTypeInUse);
        if (is_root) return root_changed = true;
        return store(clusters, data);
    }

    // How many clusters in a row are those of a directory, of which the size is in doubt
    uint32_t dir_extent(uint32_t first, uint64_t most) {
        usr::Vec<uint8_t> sector;
        if (!sector.resize(size_t{1} << g.sector_bits)) return io_failed = true, 0;
        for (uint32_t n = 0; n < most; ++n) {
            uint32_t good = 0, bad = 0;
            const uint32_t c = first + n;
            if (!g.contains(c) || is_marked(c)) return n;
            if (n > 0 && !count_entries(c, 1, true, good, bad)) return io_failed = true, 0;
            if (good < bad) return n;
            if (!io.get(g.cluster_at(c) + g.cluster_size() - sector.size(), sector.data(), sector.size())) return io_failed = true, 0;
            if (sector[sector.size() - kEntrySize] == kTypeEnd) return n + 1;
        }
        return static_cast<uint32_t>(most);
    }

    // The clusters and sizes of a file or directory; false if there is nothing left of it. "fix" gets true if its entries changed.
    bool check_stream(uint8_t* e, const char* path, size_t path_size, const usr::Vec<char>& name, bool doubtful, bool& fix) {
        uint8_t* const stream = e + kEntrySize;
        const uint32_t first = rd_le32(stream + kEntryCluster);
        const uint64_t old_size = rd_le64(stream + kEntryLength), old_valid = rd_le64(stream + kStreamValid);
        const char* const text_name = name.data();
        uint64_t size = old_size, valid = old_valid;
        uint8_t flags = stream[kEntryFlags];
        uint32_t have = 0, more = 0;
        bool is_dir = (e[kFileAttr] & kAttrDir) != 0;
        if ((flags & ~kNoFatChain) != kCanAllocate) problem("%s/%s: wrong flags", path, text_name), flags = static_cast<uint8_t>((flags & kNoFatChain) | kCanAllocate);
        const bool contiguous = (flags & kNoFatChain) != 0;

        if (size == 0) {
            if (first != 0) problem("%s/%s: clusters, but no size", path, text_name);
            else if (contiguous) problem("%s/%s: wrong flags for a file without clusters", path, text_name);
        } else {
            // The chain of a directory is right rather than its size.
            const uint64_t most = kMostDirBytes >> g.cluster_bits;
            uint64_t needs = clusters_for(size);
            if (is_dir && (!contiguous || needs > most)) needs = most;
            if (is_dir && contiguous && doubtful) {
                const uint32_t real = dir_extent(first, needs);
                if (real != 0) needs = real;
            }
            const End end = trace(first, contiguous, needs, have, more);
            if (contiguous && !is_dir && have < needs && !bitmap.empty()) { // the size is wrong, but the bitmap may tell
                uint32_t used = 0;
                while (used < have && bit(bitmap, first + used)) ++used;
                for (; have > used; --have) mark(first + have - 1, false);
            }
            if (end != End::kGood) problem("%s/%s: %s", path, text_name, text(end));
            if (more) problem("%s/%s: %u clusters more than its size of %llu bytes needs", path, text_name, more, num(size));
        }
        const uint64_t room = uint64_t{have} << g.cluster_bits;
        uint32_t good = 0, bad = 0;
        if (is_dir && have && !count_entries(first, doubtful ? have : 1, contiguous, good, bad)) return io_failed = true, false;
        if (is_dir && have && (good < bad || (doubtful && good == 0 && (bad != 0 || (old_size & (g.cluster_size() - 1)) != 0)))) {
            problem("%s/%s: no directory, now a file", path, text_name);
            e[kFileAttr] = static_cast<uint8_t>((e[kFileAttr] & ~kAttrDir) | kAttrArchive);
            is_dir = false, fix = true;
        }
        if (is_dir) {
            if (old_size != 0 && have == 0) {
                problem("%s/%s: directory without contents, removed", path, text_name);
                return false;
            }
            if (size != room || valid != room) problem("%s/%s: size of the directory is %llu bytes, not %llu", path, text_name, num(room), num(size != room ? size : valid)), size = valid = room;
            const Dir below{first, have, contiguous, paths.size()};
            if (have == 0) ++dirs;
            else if (!paths.append(path, path_size) || !paths.push('/') || !paths.append(name.data(), name.size())) return io_failed = true, false;
            else if (!pending.push(below)) return io_failed = true, false;
        } else {
            if (size > room) problem("%s/%s: size is %llu bytes, but there are only %llu", path, text_name, num(size), num(room)), size = room;
            if (valid > size) {
                if (old_valid > old_size) problem("%s/%s: %llu valid bytes of %llu", path, text_name, num(valid), num(size));
                valid = size;
            }
            ++files;
        }
        const uint32_t now_first = have ? first : 0;
        if (have == 0) flags = kCanAllocate;
        if (size == old_size && valid == old_valid && now_first == first && flags == stream[kEntryFlags]) return true;
        stream[kEntryFlags] = flags;
        wr_le64(stream + kStreamValid, valid);
        wr_le32(stream + kEntryCluster, now_first);
        wr_le64(stream + kEntryLength, size);
        return fix = true;
    }

    // --- The root directory ---

    // Finds the allocation bitmap, the upper case table and the label. What is not usable is made again.
    bool read_system() {
        for (size_t at = 0; at < root.size(); at += kEntrySize) {
            uint8_t* const e = &root[at];
            const uint32_t first = rd_le32(e + kEntryCluster);
            const uint64_t size = rd_le64(e + kEntryLength);
            const char* wrong = nullptr;
            usr::Vec<uint32_t> clusters;
            if (e[0] == kTypeBitmap) {
                const uint64_t need = clusters_for(g.bitmap_size());
                if (bitmap_first) wrong = "a second allocation bitmap";
                else if ((e[kEntryFlags] & 1) != 0 || size != g.bitmap_size() || !is_chain(first, need)) wrong = "the entry of the allocation bitmap is wrong";
                else {
                    if (!load(first, static_cast<uint32_t>(need), false, clusters, bitmap)) return false;
                    bool is_one = bit(bitmap, g.root) && (g.clusters % 8 == 0 || bitmap[g.bitmap_size() - 1] >> (g.clusters % 8) == 0);
                    uint32_t own = 0;
                    for (const uint32_t c : clusters) own += bit(bitmap, c);
                    is_one = is_one || own == clusters.size(); // one of these can be damaged
                    if (is_one) mark_chain(first), bitmap_first = first;
                    else wrong = "the allocation bitmap is something else", bitmap.reset();
                }
            } else if (e[0] == kTypeUpcase) {
                const uint64_t need = clusters_for(size);
                if (upcase_first) wrong = "a second upper case table";
                else if (size == 0 || size > kMostUpcaseBytes || size % 2 != 0 || !is_chain(first, need)) wrong = "the entry of the upper case table is wrong";
                else {
                    usr::Vec<uint8_t> table;
                    if (!load(first, static_cast<uint32_t>(need), false, clusters, table)) return false;
                    if (!read_folds(table.data(), static_cast<size_t>(size), rd_le32(e + kUpcaseSum))) wrong = "the upper case table is damaged";
                    else mark_chain(first), upcase_first = first;
                }
            } else if (e[0] == kTypeLabel) {
                if (has_label) wrong = "a second label";
                else if (e[kLabelLen] > kMostLabelChars) wrong = "the label is wrong";
                else has_label = true;
            }
            if (!wrong) continue;
            problem("%s", wrong);
            e[0] &= static_cast<uint8_t>(~kTypeInUse);
            root_changed = true;
        }
        if (io_failed) return false;
        if (!bitmap_first) problem("there is no usable allocation bitmap");
        if (upcase_first) return true;
        problem("there is no usable upper case table");
        usr::Vec<uint8_t> table;
        return make_upcase(table) && read_folds(table.data(), table.size(), kUsualUpcaseSum);
    }

    bool read_folds(const uint8_t* table, size_t size, uint32_t sum) {
        FoldReader reader;
        const auto emit = [&](Fold f) { return folds.push(f); };
        folds.clear();
        for (size_t i = 0; i < size; i += 2) if (!reader.take(table + i, emit)) return false;
        return reader.sum == sum;
    }

    // Free entries in the root directory, which grows for them; nullptr if the volume is full
    uint8_t* root_entries(uint32_t n) {
        for (uint32_t free = 0;;) { // those at the end count together with new ones
            for (size_t at = 0; at < root.size(); at += kEntrySize) {
                free = at == 0 ? root[at] < kTypeInUse : root[at] < kTypeInUse ? free + 1 : 0;
                if (free == n) return root_changed = true, &root[at - (n - 1) * kEntrySize];
            }
            const uint32_t c = root.size() + g.cluster_size() <= kMostDirBytes ? allocate(1) : 0;
            if (!c || !root.resize(root.size() + g.cluster_size()) || !root_clusters.push(c)) return nullptr;
            set(root_clusters[root_clusters.size() - 2], c);
        }
    }

    bool add_system(uint8_t type, uint32_t first, uint64_t size, uint32_t sum) {
        uint8_t* const e = root_entries(1);
        if (!e) return false;
        __builtin_memset(e, 0, kEntrySize);
        e[0] = type;
        if (type == kTypeUpcase) wr_le32(e + kUpcaseSum, sum);
        wr_le32(e + kEntryCluster, first);
        wr_le64(e + kEntryLength, size);
        return true;
    }

    // Clusters in use without a file, each row of them as one, as there can be no chain of them in the FAT
    bool check_lost() {
        uint32_t lost = 0, missing = 0, rows = 0, saved = 0, number = 0;
        if (bitmap.empty()) return true;
        for (uint32_t c = kFirstCluster, last = 0; g.contains(c); ++c) {
            const bool used = bit(bitmap, c);
            if (is_marked(c)) missing += !used;
            else if (used && get(c) == kBadCluster) mark(c, true);
            else if (used) rows += last + 1 != c, last = c, ++lost;
        }
        if (missing) problem("%u clusters of files are marked as free", missing);
        if (lost) problem("%u clusters in %u rows belong to no file%s", lost, rows, save_lost ? "" : ", freed");
        if (io_failed || !lost || !save_lost) return !io_failed;
        for (uint32_t c = kFirstCluster, end = 0; g.contains(c); c = end) {
            const auto is_lost = [&](uint32_t i) { return g.contains(i) && bit(bitmap, i) && !is_marked(i); };
            end = c + 1;
            if (!is_lost(c)) continue;
            while (is_lost(end)) ++end;
            for (uint32_t i = c; i < end; ++i) mark(i, true);
            uint8_t* const e = root_entries(3);
            if (!e) {
                for (uint32_t i = c; i < end; ++i) mark(i, false);
                break;
            }
            char name[24];
            const uint32_t len = new_name(root, number, "REC", name);
            __builtin_memset(e, 0, 3 * kEntrySize);
            e[0] = kTypeFile;
            e[kFileSecondaries] = 2;
            e[kFileAttr] = kAttrArchive;
            wr_le32(e + kFileCreateTime, stamp), wr_le32(e + kFileWriteTime, stamp), wr_le32(e + kFileAccessTime, stamp);
            uint8_t* const stream = e + kEntrySize;
            stream[0] = kTypeStream;
            stream[kEntryFlags] = kCanAllocate | kNoFatChain;
            stream[kStreamNameLen] = static_cast<uint8_t>(len);
            wr_le32(stream + kEntryCluster, c);
            wr_le64(stream + kEntryLength, uint64_t{end - c} << g.cluster_bits);
            wr_le64(stream + kStreamValid, uint64_t{end - c} << g.cluster_bits);
            rename(e, name, len);
            ++saved, ++files;
        }
        io.say("%u of them are now files FSCKnnnn.REC", saved);
        return !io_failed;
    }

    // --- The volume ---

    static bool same_region(const usr::Vec<uint8_t>& a, const usr::Vec<uint8_t>& b) {
        for (size_t i = 0; i < a.size(); ++i) {
            if (a[i] != b[i] && i != kBsFlags && i != kBsFlags + 1 && i != kBsPercent) return false;
        }
        return a.size() == b.size();
    }

    // A boot region with a right checksum
    bool read_region(uint64_t at, uint32_t sector, usr::Vec<uint8_t>& out, Geometry& geometry) const {
        if (!out.resize(size_t{kBootSectors} * sector) || !io.get(at, out.data(), out.size()) || !geometry.parse(out.data()) || 1u << geometry.sector_bits != sector) return false;
        return verify_boot_region(out.data(), sector);
    }

    int run() {
        usr::Vec<uint8_t> boot, backup;
        Geometry other;
        bool boot_changed = false, have_boot = false;
        for (uint32_t sector = 512; sector <= 4096 && !have_boot; sector *= 2) have_boot = read_region(0, sector, boot, g);
        for (uint32_t sector = 512; sector <= 4096 && !have_boot; sector *= 2) {
            if (!read_region(uint64_t{kBootSectors} * sector, sector, boot, g)) continue;
            problem("the boot region is damaged, its backup is used");
            have_boot = boot_changed = true;
        }
        if (!have_boot) return failed("no exFAT file system");
        if (g.fats != 1) return failed("volumes with two FATs (TexFAT) are not supported");
        const uint32_t sector = 1u << g.sector_bits;
        const uint64_t backup_at = uint64_t{kBootSectors} * sector;
        const uint16_t flags = rd_le16(&boot[kBsFlags]);
        if (repair && boot_changed) { // first, so that all that follows can be repeated
            wr_le16(&boot[kBsFlags], static_cast<uint16_t>(flags | kFlagDirty));
            if (!io.put(0, boot.data(), boot.size())) return failed("write error");
        }
        if (!read_region(backup_at, sector, backup, other) || !same_region(boot, backup)) {
            problem("the backup of the boot region differs");
            if (repair && !put(backup_at, boot.data(), boot.size())) return failed("write error");
        }
        if ((flags & kFlagDirty) != 0) io.say("the volume was not unmounted");
        if ((flags & kFlagMediaFailed) != 0) io.say("a failure of the media was reported");

        const uint64_t fat_bytes = (uint64_t{g.clusters} + kFirstCluster) * 4;
        if (!marked.resize(static_cast<size_t>(g.bitmap_size())) || !page_of.resize(static_cast<size_t>((fat_bytes + kPageBytes - 1) / kPageBytes))) return failed("not enough memory");
        if ((get(0) & 0xFFFFFF00u) != 0xFFFFFF00u || get(1) != kLastCluster) problem("the first entries of the FAT are wrong"), set(0, kMedia), set(1, kLastCluster);

        uint32_t have = 0, more = 0;
        if (get(g.root) == kFreeCluster || get(g.root) == kBadCluster) problem("the root directory has a free cluster"), set(g.root, kLastCluster);
        const End end = trace(g.root, false, kMostDirBytes >> g.cluster_bits, have, more);
        if (end != End::kGood || more) problem("the root directory %s, cut to %u clusters", end == End::kGood ? "is too long" : text(end), have);
        if (io_failed || !load(g.root, have, false, root_clusters, root) || !read_system()) return failed("cannot read the root directory");
        if (!paths.push('\0') || !pending.push(Dir{g.root, have, false, 0})) return failed("not enough memory");
        while (!pending.empty() || !doubts.empty()) {
            bool good = false;
            if (pending.empty()) {
                good = check_doubt();
            } else {
                const Dir d = pending.back();
                pending.pop();
                good = check_dir(d);
            }
            if (!good) return failed("cannot read or write a directory");
        }
        if (!check_lost()) return failed("cannot save lost clusters");

        usr::Vec<uint8_t> table;
        bool full = false;
        if (repair && !bitmap_first) {
            bitmap_first = allocate(static_cast<uint32_t>(clusters_for(g.bitmap_size())));
            if (!bitmap_first || !add_system(kTypeBitmap, bitmap_first, g.bitmap_size(), 0)) bitmap_first = 0, full = true, io.say("no room for the allocation bitmap");
        }
        if (repair && !upcase_first) {
            if (!make_upcase(table)) return failed("not enough memory");
            upcase_first = allocate(static_cast<uint32_t>(clusters_for(table.size())));
            if (!upcase_first || !add_system(kTypeUpcase, upcase_first, table.size(), kUsualUpcaseSum)) table.clear(), full = true, io.say("no room for the upper case table");
        }
        uint32_t used = 0;
        for (const uint8_t b : marked) used += static_cast<uint32_t>(__builtin_popcount(b));
        if (io_failed) return failed("cannot read the FAT");
        if (repair && !write_all(table)) return failed("write error");
        const bool was_mounted = (flags & ~kFlagMediaFailed) != 0;
        if (repair && (writes || boot_changed || was_mounted)) {
            wr_le16(&boot[kBsFlags], flags & kFlagMediaFailed);
            boot[kBsPercent] = static_cast<uint8_t>(uint64_t{used} * 100 / g.clusters);
            if (!io.put(0, boot.data(), sector)) return failed("write error");
        }
        io.say("exFAT, %u files, %u directories, %u of %u clusters used", files, dirs, used, g.clusters);
        return found == 0 ? usr::kFsckClean : repair && !full ? usr::kFsckRepaired : usr::kFsckDamaged;
    }

    bool write_all(usr::Vec<uint8_t>& table) {
        const auto put_padded = [&](uint32_t first, usr::Vec<uint8_t>& data) {
            const size_t sector = size_t{1} << g.sector_bits;
            return data.resize((data.size() + sector - 1) / sector * sector) && put(g.cluster_at(first), data.data(), data.size());
        };
        if (!table.empty() && !put_padded(upcase_first, table)) return false;
        for (size_t i = 0; i < page_at.size(); ++i) {
            if (page_changed[i] && !put(g.fat_at() + uint64_t{page_at[i]} * kPageBytes, &pages[i * kPageBytes], page_len(page_at[i]))) return false;
        }
        if (root_changed && !store(root_clusters, root)) return false;
        const size_t size = marked.size();
        if (!bitmap_first) return true;
        if (bitmap.size() >= size && __builtin_memcmp(bitmap.data(), marked.data(), size) == 0) return true;
        return put_bitmap();
    }

    bool put_bitmap() { // its clusters need not be in a row
        const size_t sector = size_t{1} << g.sector_bits;
        uint32_t c = bitmap_first;
        if (!marked.resize((marked.size() + sector - 1) / sector * sector)) return false;
        for (size_t at = 0; at < marked.size(); at += g.cluster_size(), c = get(c)) {
            const size_t left = marked.size() - at;
            if (!put(g.cluster_at(c), &marked[at], left < g.cluster_size() ? left : g.cluster_size())) return false;
        }
        return true;
    }

    int failed(const char* why) const {
        io.say("%s", why);
        return usr::kFsckFailed;
    }
};

} // namespace exfat
