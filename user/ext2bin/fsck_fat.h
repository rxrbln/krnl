// fsck.fat core: finds and repairs damage of FAT12, FAT16 and FAT32 volumes
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "common/sort.h"
#include "common/volume_io.h"
#include "fs/fat.h"

namespace fat {

// Everything is corrected in memory, so that what follows is judged with it; only a repair writes.
struct Checker {
    const usr::VolumeIo& io;
    const bool repair;
    const bool save_lost; // as files in the root directory, instead of freeing them

    Geometry g{};
    usr::Vec<uint8_t> table{};  // the FAT
    usr::Vec<uint8_t> marked{}; // a bit for each cluster of a file or directory
    bool table_changed = false;
    bool has_label = false;
    uint8_t label[kNameSize]{}; // of the root directory
    uint32_t files = 0, dirs = 0, found = 0, bad_clusters = 0;

    struct Dir {
        uint32_t first;
        uint32_t parent;
        size_t   path; // where it is in the paths, up to a NUL
    };
    usr::Vec<Dir> pending{};
    usr::Vec<char> paths{};

    // --- The table ---

    uint32_t raw(uint32_t c) const { return g.fat_entry_len() == 4u ? rd_le32(&table[g.fat_entry_off(c)]) : rd_le16(&table[g.fat_entry_off(c)]); }
    uint32_t get(uint32_t c) const { return g.fat_decode(c, raw(c)); }
    void set(uint32_t c, uint32_t val) {
        const uint32_t bytes = g.fat_encode(c, raw(c), val);
        if (g.fat_entry_len() == 4u) wr_le32(&table[g.fat_entry_off(c)], bytes);
        else wr_le16(&table[g.fat_entry_off(c)], static_cast<uint16_t>(bytes));
        table_changed = true;
    }
    bool is_marked(uint32_t c) const { return (marked[c / 8u] >> (c % 8u) & 1u) != 0; }
    void mark(uint32_t c, bool on) {
        const auto bit = static_cast<uint8_t>(1u << (c % 8u));
        marked[c / 8u] = static_cast<uint8_t>(on ? marked[c / 8u] | bit : marked[c / 8u] & ~bit);
    }

    [[gnu::format(printf, 2, 3)]] void problem(const char* pattern, ...) {
        va_list ap;
        ++found;
        va_start(ap, pattern);
        io.vsay(pattern, ap);
        va_end(ap);
    }

    enum class End { kGood, kInvalid, kFree, kBadCluster, kTaken };
    static const char* text(End e) {
        return e == End::kInvalid ? "goes on at a cluster that does not exist" : e == End::kFree ? "has a free cluster" : e == End::kBadCluster ? "has a bad cluster" : "has a cluster of another file, or of itself";
    }

    // Marks the clusters of a chain up to its end or the first wrong one, and ends it there. "keep" of them stay, the rest becomes free.
    End trace(uint32_t& first, uint64_t keep, uint32_t& count) {
        End end = End::kGood;
        uint32_t last = 0, cut = 0;
        count = 0;
        for (uint32_t c = first;; c = get(c)) {
            if (count > 0 && c >= kEoc) break;
            end = !g.is_cluster(c) ? c == kBad ? End::kBadCluster : c == 0u && count > 0 ? End::kFree : End::kInvalid : get(c) == 0u ? End::kFree : get(c) == kBad ? End::kBadCluster : is_marked(c) ? End::kTaken : End::kGood;
            if (end != End::kGood) break;
            mark(c, true);
            last = c;
            if (++count == keep) cut = c;
        }
        if (count == 0) first = 0;
        else if (end != End::kGood) set(last, kLast);
        if (count > keep) {
            uint32_t c = keep ? get(cut) : first;
            if (keep) set(cut, kLast);
            else first = 0;
            for (uint32_t i = static_cast<uint32_t>(keep); i < count; ++i) {
                const uint32_t next = get(c);
                set(c, 0);
                mark(c, false);
                c = next;
            }
        }
        return end;
    }

    // --- Directories ---

    static bool is_valid_name(const uint8_t* n) {
        if (n[0] == ' ') return false;
        for (size_t i = 0; i < kNameSize; ++i) {
            const uint8_t c = n[i];
            if ((c < ' ' && !(i == 0 && c == 0x05u)) || c == 0x7Fu || (c >= 'a' && c <= 'z') || is_bad_name_char(c)) return false;
        }
        return true;
    }

    static bool is_valid_label(const uint8_t* n) { // lower case is unusual, but in use
        for (size_t i = 0; i < kNameSize; ++i) {
            if (n[i] < ' ' || n[i] == 0x7Fu || is_bad_name_char(n[i])) return false;
        }
        return n[0] != ' ';
    }

    static bool is_dot(const uint8_t* e, bool two) { return __builtin_memcmp(e, two ? "..         " : ".          ", kNameSize) == 0; }

    struct Name {
        uint8_t  name[kNameSize];
        uint32_t index;
        uint32_t long_start;
    };

    // A free name like FSCK0001.REN in a directory
    static bool new_name(const usr::Vec<uint8_t>& dir, uint32_t& number, const char* ending, uint8_t out[kNameSize]) {
        for (; number < 10000u; ++number) {
            char text[16];
            (void)abi::fmt_buf(text, "FSCK%04u%s", number, ending);
            __builtin_memcpy(out, text, kNameSize);
            bool taken = false;
            for (size_t at = 0; at + kEntrySize <= dir.size() && dir[at] != kDirEnd && !taken; at += kEntrySize) taken = __builtin_memcmp(&dir[at], out, kNameSize) == 0;
            if (!taken) return true;
        }
        return false;
    }

    bool load(uint32_t first, usr::Vec<uint32_t>& clusters, usr::Vec<uint8_t>& data) {
        if (first == 0u) return data.resize(size_t{g.data_start_sec - g.root_sec} * kSector) && io.get(uint64_t{g.root_sec} * kSector, data.data(), data.size());
        for (uint32_t c = first; g.is_cluster(c); c = get(c)) {
            if (!clusters.push(c)) return false;
        }
        if (!data.resize(clusters.size() * size_t{g.clus_size})) return false;
        for (size_t i = 0; i < clusters.size(); ++i) {
            if (!io.get(uint64_t{g.clus_to_sec(clusters[i])} * kSector, &data[i * g.clus_size], g.clus_size)) return false;
        }
        return true;
    }

    bool store(const usr::Vec<uint32_t>& clusters, const usr::Vec<uint8_t>& data) {
        if (!repair) return true;
        if (clusters.empty()) return io.put(uint64_t{g.root_sec} * kSector, data.data(), data.size());
        for (size_t i = 0; i < clusters.size(); ++i) {
            if (!io.put(uint64_t{g.clus_to_sec(clusters[i])} * kSector, &data[i * g.clus_size], g.clus_size)) return false;
        }
        return true;
    }

    // Whether the clusters of an entry begin as those of a directory do
    bool starts_as_dir(uint32_t first, bool& is_dir) {
        uint8_t sector[kSector];
        if (!io.get(uint64_t{g.clus_to_sec(first)} * kSector, sector, kSector)) return false;
        is_dir = is_dot(sector, false) || is_dot(sector + kEntrySize, true);
        return true;
    }

    bool check_dir(const Dir& d) {
        usr::Vec<uint32_t> clusters;
        usr::Vec<uint8_t> data;
        usr::Vec<Name> names;
        usr::Vec<char> own_path;
        const size_t path_size = usr_len(&paths[d.path]);
        if (!load(d.first, clusters, data) || !own_path.append(&paths[d.path], path_size + 1u) || !paths.resize(d.path)) return false;
        const bool is_root = path_size == 0;
        const size_t count = g.root_entries && is_root ? g.root_entries : data.size() / kEntrySize;
        const char* const path = own_path.data();
        LongName lfn;
        uint32_t lfn_from = 0, lfn_count = 0; // the parts since the last other entry
        bool changed = false;
        ++dirs;

        const auto drop = [&](uint32_t from, uint32_t n) {
            for (uint32_t i = from; i < from + n; ++i) data[size_t{i} * kEntrySize] = kDirFree;
            changed = changed || n != 0;
        };
        const auto drop_parts = [&] {
            if (lfn_count) problem("%s/: %u parts of a long name belong to no file", path, lfn_count), drop(lfn_from, lfn_count);
            lfn_count = 0;
            lfn.clear();
        };

        for (uint32_t i = 0; i < count; ++i) {
            uint8_t* const e = &data[size_t{i} * kEntrySize];
            if (!is_root && i < 2u) {
                const uint32_t want = i == 0u ? d.first : d.parent == g.root_clus ? 0u : d.parent;
                if (is_dot(e, i == 1u) && e[kDirAttr] == kAttrDir && g.entry_clus(e) == want && rd_le32(e + kDirSize) == 0u) continue;
                problem("%s/%s: wrong entry for the directory itself or the one above", path, i == 0u ? "." : "..");
                __builtin_memset(e, 0, kDirCreateTime);
                __builtin_memcpy(e, i == 0u ? ".          " : "..         ", kNameSize);
                e[kDirAttr] = kAttrDir;
                set_entry_clus(e, want);
                wr_le32(e + kDirSize, 0);
                changed = true;
                continue;
            }
            if (e[0] == kDirEnd) {
                uint32_t next = i + 1u;
                while (next < count && data[size_t{next} * kEntrySize] == kDirEnd) ++next;
                if (next == count) break;
                problem("%s/: entries behind the end of the directory", path); // some systems show them, others do not
                drop(i, next - i);
                i = next - 1u;
                drop_parts();
                continue;
            }
            if (e[0] == kDirFree) {
                drop_parts();
                continue;
            }
            if (e[kDirAttr] == kAttrLfn) {
                if ((e[0] & kLfnLast) != 0) drop_parts();
                if (lfn_count == 0) lfn_from = i;
                ++lfn_count;
                if (!lfn.add(e, i)) drop_parts();
                else if (e[kDirCase] != 0u || rd_le16(e + kDirClusterLow) != 0u) problem("%s/: part of a long name with a cluster or type", path), e[kDirCase] = 0, wr_le16(e + kDirClusterLow, 0), changed = true;
                continue;
            }
            if (lfn_count && !lfn.belongs_to(e)) drop_parts();
            const uint32_t parts = lfn_count, parts_from = lfn_count ? lfn_from : i;
            lfn_count = 0;
            char short_text[kShortText];
            const size_t short_len = format_short_name(e, short_text);
            for (size_t k = 0; k < short_len; ++k) if (utf8::is_control(static_cast<uint8_t>(short_text[k])) && !utf8::is_tail(short_text[k])) short_text[k] = '?';
            if ((e[kDirAttr] & kAttrVolumeId) != 0) {
                const bool is_empty = g.entry_clus(e) == 0u && rd_le32(e + kDirSize) == 0u && (e[kDirAttr] & kAttrDir) == 0;
                if (is_empty && is_root && !has_label && is_valid_label(e)) {
                    has_label = true;
                    __builtin_memcpy(label, e, kNameSize);
                    lfn.clear();
                    continue;
                }
                problem("%s/%s: volume label %s", path, short_text, is_empty ? "that is invalid, removed" : "with contents, now a file");
                changed = true;
                if (is_empty) {
                    drop(parts_from, i + 1u - parts_from);
                    lfn.clear();
                    continue;
                }
                e[kDirAttr] = static_cast<uint8_t>(e[kDirAttr] & ~kAttrVolumeId);
            }
            const char* const name = parts ? lfn.text : short_text;

            if ((e[kDirCase] & ~kCaseBits) != 0) problem("%s/%s: reserved bits are set", path, name), e[kDirCase] &= kCaseBits, changed = true;
            if (!is_valid_name(e)) {
                uint32_t number = 0;
                uint8_t fresh[kNameSize];
                problem("%s/%s: invalid name", path, short_text);
                if (!new_name(data, number, "REN", fresh)) return false;
                rename(data, i, parts_from, parts, fresh);
                changed = true;
            }
            Name n{{}, i, parts_from};
            __builtin_memcpy(n.name, e, kNameSize);
            if (!names.push(n)) return false;

            uint32_t first = g.entry_clus(e), have = 0;
            uint32_t size = rd_le32(e + kDirSize);
            const uint32_t old_first = first;
            if ((e[kDirAttr] & kAttrDir) != 0) {
                bool is_dir = false;
                const End end = trace(first, ~0ULL, have);
                if (end != End::kGood) problem("%s/%s: directory %s, cut to %u clusters", path, name, text(end), have);
                if (have && !starts_as_dir(first, is_dir)) return false;
                if (have && !is_dir) {
                    problem("%s/%s: no directory, now a file", path, name);
                    e[kDirAttr] = static_cast<uint8_t>(e[kDirAttr] & ~kAttrDir);
                    const uint64_t all = uint64_t{have} * g.clus_size;
                    wr_le32(e + kDirSize, all > 0xFFFFFFFFu ? 0xFFFFFFFFu : static_cast<uint32_t>(all));
                    set_entry_clus(e, first);
                    changed = true;
                    ++files;
                } else if (have == 0) {
                    problem("%s/%s: directory without contents, removed", path, name);
                    drop(parts_from, i + 1u - parts_from);
                    names.pop();
                } else {
                    if (size != 0) problem("%s/%s: directory with a size", path, name), wr_le32(e + kDirSize, 0), changed = true;
                    const Dir below{first, d.first, paths.size()};
                    if (!paths.append(path, path_size) || !paths.push('/') || !paths.append(name, usr_len(name) + 1u) || !pending.push(below)) return false;
                }
            } else {
                const uint64_t need = (uint64_t{size} + g.clus_size - 1u) / g.clus_size;
                const End end = first ? trace(first, need, have) : End::kGood;
                if (end != End::kGood) problem("%s/%s: %s", path, name, text(end));
                if (have > need) problem("%s/%s: %u clusters more than its size of %u bytes needs", path, name, static_cast<uint32_t>(have - need), size);
                if (have < need) {
                    const auto less = static_cast<uint32_t>(uint64_t{have} * g.clus_size);
                    problem("%s/%s: size is %u bytes, but there are only %u", path, name, size, less);
                    wr_le32(e + kDirSize, less);
                    changed = true;
                }
                if (first != old_first) set_entry_clus(e, first), changed = true;
                ++files;
            }
            lfn.clear();
        }
        drop_parts();

        usr::sort(names, [](const Name& a, const Name& b) {
            const int c = __builtin_memcmp(a.name, b.name, kNameSize);
            return c < 0 || (c == 0 && a.index < b.index);
        });
        for (size_t i = 1; i < names.size(); ++i) {
            if (__builtin_memcmp(names[i].name, names[i - 1].name, kNameSize) != 0) continue;
            char short_text[kShortText];
            uint32_t number = 0;
            uint8_t fresh[kNameSize];
            (void)format_short_name(names[i].name, short_text);
            problem("%s/%s: name exists twice", path, short_text);
            if (!new_name(data, number, "REN", fresh)) return false;
            rename(data, names[i].index, names[i].long_start, names[i].index - names[i].long_start, fresh);
            changed = true;
        }
        return !changed || store(clusters, data);
    }

    static size_t usr_len(const char* s) {
        size_t n = 0;
        while (s[n]) ++n;
        return n;
    }

    // A long name stays, its entries have the checksum of the short one.
    static void rename(usr::Vec<uint8_t>& data, uint32_t index, uint32_t parts_from, uint32_t parts, const uint8_t fresh[kNameSize]) {
        __builtin_memcpy(&data[size_t{index} * kEntrySize], fresh, kNameSize);
        for (uint32_t i = 0; i < parts; ++i) data[size_t{parts_from + i} * kEntrySize + kLfnChecksum] = lfn_checksum(fresh);
    }

    // --- The volume ---

    static bool same_boot(const uint8_t* a, const uint8_t* b) { // except for the mark of a mounted volume
        for (size_t i = 0; i < kSector; ++i) {
            if (a[i] != b[i] && i != kBsExt32 + kExtFlags) return false;
        }
        return true;
    }

    uint32_t wrong_entries(const usr::Vec<uint8_t>& t) const {
        uint32_t wrong = 0;
        for (uint32_t c = 2; c < g.max_clus; ++c) {
            const uint32_t at = g.fat_entry_off(c), v = g.fat_decode(c, g.fat_entry_len() == 4u ? rd_le32(&t[at]) : rd_le16(&t[at]));
            wrong += v == 1u || (v >= g.max_clus && v < kBad);
        }
        return wrong;
    }

    uint64_t table_at(uint32_t copy) const { return (g.rsvd_sec_cnt + uint64_t{copy} * g.fat_sz) * kSector; }

    bool load_table() {
        if (!table.resize(size_t{g.fat_sz} * kSector) || !io.get(table_at(0), table.data(), table.size())) return false;
        uint32_t best = 0, wrong = 0;
        for (uint32_t f = 1; f < g.num_fats; ++f) {
            usr::Vec<uint8_t> other;
            if (!other.resize(table.size()) || !io.get(table_at(f), other.data(), other.size())) return false;
            if (__builtin_memcmp(other.data(), table.data(), table.size()) == 0) continue;
            if (!table_changed) wrong = wrong_entries(table);
            table_changed = true;
            const uint32_t its = wrong_entries(other);
            if (its < wrong) best = f, wrong = its, table = static_cast<usr::Vec<uint8_t>&&>(other);
        }
        if (table_changed) problem("the copies of the FAT differ, number %u is used", best + 1u);
        return true;
    }

    // Clusters that are neither free nor of any file
    bool check_lost() {
        usr::Vec<uint8_t> targets;
        uint32_t lost = 0, chains = 0, saved = 0, number = 0;
        if (!targets.resize(marked.size())) return false;
        __builtin_memset(targets.data(), 0, targets.size());
        const auto is_lost = [&](uint32_t c) { return !is_marked(c) && get(c) != 0u && get(c) != kBad; };
        for (uint32_t c = 2; c < g.max_clus; ++c) {
            if (!is_lost(c)) continue;
            ++lost;
            const uint32_t next = get(c);
            if (g.is_cluster(next)) targets[next / 8u] = static_cast<uint8_t>(targets[next / 8u] | 1u << (next % 8u));
        }
        if (lost == 0) return true;
        for (uint32_t c = 2; c < g.max_clus; ++c) chains += is_lost(c) && (targets[c / 8u] >> (c % 8u) & 1u) == 0;
        problem("%u clusters in %u chains belong to no file%s", lost, chains, save_lost ? "" : ", freed");
        usr::Vec<uint32_t> clusters;
        usr::Vec<uint8_t> root;
        if (save_lost && !load(g.root_clus, clusters, root)) return false;
        for (uint32_t c = 2; save_lost && c < g.max_clus; ++c) {
            if (!is_lost(c) || (targets[c / 8u] >> (c % 8u) & 1u) != 0) continue;
            size_t at = 0;
            while (at < root.size() && root[at] != kDirEnd && root[at] != kDirFree) at += kEntrySize;
            if (at >= root.size() && !grow_root(clusters, root)) break;
            if (at >= root.size()) break;
            uint8_t e[kEntrySize]{};
            uint32_t first = c, have = 0;
            if (!new_name(root, number, "REC", e)) break;
            (void)trace(first, 0xFFFFFFFFu / g.clus_size, have);
            e[kDirAttr] = kAttrArchive;
            set_entry_clus(e, first);
            wr_le32(e + kDirSize, have * g.clus_size);
            const bool was_end = root[at] == kDirEnd;
            __builtin_memcpy(&root[at], e, kEntrySize);
            if (was_end && at + kEntrySize < root.size()) root[at + kEntrySize] = kDirEnd;
            ++saved, ++files;
        }
        for (uint32_t c = 2; c < g.max_clus; ++c) { // also rings of clusters
            if (is_lost(c)) set(c, 0);
        }
        if (save_lost) io.say("%u of them are now files FSCKnnnn.REC", saved);
        return saved == 0 || store(clusters, root);
    }

    bool grow_root(usr::Vec<uint32_t>& clusters, usr::Vec<uint8_t>& root) {
        for (uint32_t c = 2; g.root_clus && c < g.max_clus; ++c) {
            if (get(c) != 0u) continue;
            const size_t old = root.size();
            if (!root.resize(old + g.clus_size)) return false;
            __builtin_memset(&root[old], 0, g.clus_size);
            set(clusters.back(), c);
            set(c, kLast);
            mark(c, true);
            return clusters.push(c);
        }
        return false;
    }

    int run() {
        uint8_t boot[kSector], other[kSector];
        bool boot_changed = false;
        if (!io.get(0, boot, kSector)) return failed("cannot read the boot sector");
        if (!g.parse(boot)) {
            if (!io.get(6 * kSector, other, kSector) || !g.parse(other) || g.fat_bits != 32u) return failed("no FAT12, FAT16 or FAT32 file system");
            problem("the boot sector is damaged, its backup is used");
            __builtin_memcpy(boot, other, kSector);
            boot_changed = true;
        }
        if (!g.fat_holds_all()) return failed("the FAT is too small for the volume");
        const uint32_t backup = g.fat_bits == 32u ? rd_le16(boot + kBpbBackupBoot) : 0u;
        if (backup && backup < g.rsvd_sec_cnt) {
            if (!io.get(uint64_t{backup} * kSector, other, kSector)) return failed("cannot read the backup of the boot sector");
            if (!same_boot(boot, other)) {
                problem("the backup of the boot sector differs");
                if (repair && !io.put(uint64_t{backup} * kSector, boot, kSector)) return failed("write error");
            }
        }
        if (!load_table()) return failed("cannot read the FAT");
        if (!marked.resize(g.max_clus / 8u + 1u)) return failed("not enough memory");
        __builtin_memset(marked.data(), 0, marked.size());

        // The mark of a volume that was not unmounted is in the boot sector, or a missing bit in the second entry.
        uint8_t& flags = boot[(g.fat_bits == 32u ? kBsExt32 : kBsExt16) + kExtFlags];
        const uint32_t clean = g.fat_bits == 32u ? 1u << 27 : g.fat_bits == 16u ? 1u << 15 : 0u;
        const bool was_mounted = (flags & kExtDirty) != 0 || (raw(1) & clean) != clean;
        if (was_mounted) io.say("the volume was not unmounted");
        const uint32_t media = (kEntryMask & ~0xFFu) | boot[kBpbMedia];
        if (((raw(0) ^ media) & g.fat_entry_mask()) != 0) problem("the first entry of the FAT is wrong"), set(0, media);

        if (g.root_clus) {
            uint32_t first = g.root_clus, have = 0;
            if (!g.is_cluster(first)) return failed("the root directory is outside of the volume");
            if (get(first) == 0u || get(first) == kBad) problem("the root directory has a free cluster"), set(first, kLast);
            const End end = trace(first, ~0ULL, have);
            if (end != End::kGood) problem("the root directory %s, cut to %u clusters", text(end), have);
        }
        if (!paths.push('\0') || !pending.push(Dir{g.root_clus, 0, 0})) return failed("not enough memory");
        while (!pending.empty()) {
            const Dir d = pending.back();
            pending.pop();
            if (!check_dir(d)) return failed("cannot read or write a directory");
        }
        if (!check_lost()) return failed("cannot save lost clusters");

        uint32_t used = 0;
        for (uint32_t c = 2; c < g.max_clus; ++c) used += get(c) != 0u, bad_clusters += get(c) == kBad;
        if (g.fs_info) {
            if (!io.get(uint64_t{g.fs_info} * kSector, other, kSector)) return failed("cannot read the FSInfo sector");
            const uint32_t free = g.max_clus - 2u - used, said = rd_le32(other + kInfoFree);
            const bool is_info = is_info_sector(other) && rd_le32(other + kInfoTrailAt) == kInfoTrail;
            if (!is_info) problem("the FSInfo sector is damaged");
            else if (said != kInfoUnknown && said != free) problem("%u clusters are free, not %u as FSInfo says", free, said);
            if (repair && (!is_info || said != free)) {
                if (!is_info) __builtin_memset(other, 0, kSector), wr_le32(other + kInfoNext, kInfoUnknown);
                wr_le32(other, kInfoLead);
                wr_le32(other + kInfoStructAt, kInfoStruct);
                wr_le32(other + kInfoTrailAt, kInfoTrail);
                wr_le32(other + kInfoFree, free);
                if (!io.put(uint64_t{g.fs_info} * kSector, other, kSector)) return failed("write error");
            }
        }
        uint8_t* const boot_label = boot + (g.fat_bits == 32u ? kBsExt32 : kBsExt16) + kExtLabel;
        if (repair && has_label && boot_label[static_cast<int>(kExtSignature) - static_cast<int>(kExtLabel)] == kExtHasSerial && __builtin_memcmp(boot_label, label, kNameSize) != 0) {
            __builtin_memcpy(boot_label, label, kNameSize); // many systems change only the one of the directory
            boot_changed = true;
        }
        if (repair && was_mounted) {
            flags = static_cast<uint8_t>(flags & ~kExtDirty);
            boot_changed = true;
            set(1, kLast);
        }
        for (uint32_t f = 0; repair && table_changed && f < g.num_fats; ++f) {
            if (!io.put(table_at(f), table.data(), table.size())) return failed("write error");
        }
        if (repair && boot_changed && !io.put(0, boot, kSector)) return failed("write error");
        io.say("FAT%u, %u files, %u directories, %u of %u clusters used, %u bad", g.fat_bits, files, dirs, used, g.max_clus - 2u, bad_clusters);
        return found == 0 ? usr::kFsckClean : repair ? usr::kFsckRepaired : usr::kFsckDamaged;
    }

    int failed(const char* why) const {
        io.say("%s", why);
        return usr::kFsckFailed;
    }
};

} // namespace fat
