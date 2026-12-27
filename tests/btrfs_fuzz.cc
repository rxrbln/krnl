// Random changes to a real btrfs volume, compared with a model and judged by "btrfs check"; see scripts/test-btrfs.sh
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// usage: btrfs_fuzz <image> <directory with the files of the image> <seed> <operations> <largest write> [fill | flood | deep]

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <vector>

#include "usr/usr.h"

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
} // namespace usr

#define KRNL_LRU_CACHE_HOST_TEST
#include "btrfs.h"
#include "scrub.h"

namespace {

namespace stdfs = std::filesystem;
using Bytes = std::vector<uint8_t>;

#define CHECK(cond)                                                              \
    do {                                                                         \
        if (!(cond)) {                                                           \
            std::fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #cond);         \
            std::exit(1);                                                        \
        }                                                                        \
    } while (0)

struct Disk {
    Bytes data;
    std::set<std::pair<uint64_t, uint64_t>> open; // subvolume and inode
    uint64_t clock = 1700000000;
    std::mt19937 uuids;
    struct Write {
        uint64_t off;
        Bytes before;
    };
    std::vector<Write> unsafe; // since the last flush
    size_t writes = 0, flushes = 0;
    size_t left = SIZE_MAX; // writes until the power fails

    bool write(uint64_t off, const uint8_t* in, size_t len) {
        if (off + len > data.size()) return false;
        for (size_t n = 0; len > 0; off += n, in += n, len -= n) { // a drive stores each block on its own
            n = std::min<size_t>(len, 4096 - off % 4096);
            if (left == 0) return true;
            if (left != SIZE_MAX) --left;
            unsafe.push_back({off, Bytes(data.begin() + static_cast<long>(off), data.begin() + static_cast<long>(off + n))});
            std::memcpy(data.data() + off, in, n);
        }
        ++writes;
        return true;
    }
    bool flush() {
        if (left == 0) return false;
        unsafe.clear();
        ++flushes;
        return true;
    }
    // Any of the blocks since the last flush may be lost.
    void power_cut(std::mt19937& random) {
        const unsigned kept = random() % 5;
        for (; !unsafe.empty(); unsafe.pop_back()) {
            const Write& w = unsafe.back();
            if (random() % 4 >= kept) std::copy(w.before.begin(), w.before.end(), data.begin() + static_cast<long>(w.off));
        }
        left = SIZE_MAX;
    }
};

btrfs::BtrfsBlockIo io_of(Disk& d) {
    return {&d,
            [](void* c, uint64_t off, uint8_t* out, size_t len) {
                const Bytes& b = static_cast<Disk*>(c)->data;
                return off + len <= b.size() && (len == 0 || std::memcpy(out, b.data() + off, len));
            },
            [](void* c, uint64_t off, const uint8_t* in, size_t len) {
                return static_cast<Disk*>(c)->write(off, in, len);
            },
            [](void* c) { return static_cast<Disk*>(c)->flush(); },
            [](void* c) { return ++static_cast<Disk*>(c)->clock; },
            [](void*, const char* text) { std::fprintf(stderr, "%s\n", text); },
            [](void* c, uint64_t root, uint64_t ino) { return static_cast<Disk*>(c)->open.count({root, ino}) != 0; },
            [](void* c, uint8_t* out, size_t len) {
                for (size_t i = 0; i < len; ++i) out[i] = static_cast<uint8_t>(static_cast<Disk*>(c)->uuids());
                return true;
            }};
}

struct File {
    std::shared_ptr<const Bytes> content;
    uint64_t id; // the names of one inode have the same
};

struct Model {
    std::map<std::string, File> files;
    std::set<std::string> dirs{""};
    std::map<std::string, bool> subvols{{"", false}}; // directories, too; true: read only
    std::set<std::string> holes; // where a snapshot has a subvolume of its source: nothing can be there

    static bool below(const std::string& path, const std::string& dir) { return dir.empty() ? !path.empty() : path.compare(0, dir.size() + 1, dir + "/") == 0; }
    static std::string parent(const std::string& path) { return path.substr(0, path.find_last_of('/') == std::string::npos ? 0 : path.find_last_of('/')); }
    static std::string leaf(const std::string& path) { return path.substr(path.find_last_of('/') + 1); }

    std::string subvol_of(const std::string& path) const { // that of a directory, for other paths that of their parent
        std::string at = path;
        while (!subvols.count(at)) at = parent(at);
        return at;
    }
    bool has(const std::string& path) const { return files.count(path) || dirs.count(path) || holes.count(path); }
    bool can_change_in(const std::string& dir) const { return !subvols.at(subvol_of(dir)); }
    size_t nested(const std::string& dir) const {
        size_t n = 0;
        for (const auto& s : subvols) n += below(s.first, dir);
        return n;
    }
    size_t names_of(uint64_t id) const {
        return static_cast<size_t>(std::count_if(files.begin(), files.end(), [&](const auto& f) { return f.second.id == id; }));
    }
    void store(uint64_t id, const std::shared_ptr<const Bytes>& content) {
        for (auto& f : files) if (f.second.id == id) f.second.content = content;
    }
    static uint64_t new_id() {
        static uint64_t last = 0;
        return ++last;
    }
    bool is_empty(const std::string& dir) const {
        const auto in = [&](const std::string& p) { return below(p, dir); };
        return std::none_of(files.begin(), files.end(), [&](const auto& f) { return in(f.first); }) && std::none_of(dirs.begin(), dirs.end(), in) &&
               std::none_of(holes.begin(), holes.end(), in);
    }
    void snapshot(const std::string& from, const std::string& to, bool is_read_only) {
        const Model old = *this;
        const auto there = [&](const std::string& p) { return to + (from.empty() ? "/" + p : p.substr(from.size())); };
        const auto in = [&](const std::string& p) { return below(p, from) && old.subvol_of(parent(p)) == from; };
        std::map<uint64_t, uint64_t> ids;
        for (const auto& f : old.files) {
            if (in(f.first)) files[there(f.first)] = {f.second.content, ids.try_emplace(f.second.id, new_id()).first->second};
        }
        for (const auto& d : old.dirs) if (in(d)) (old.subvols.count(d) ? holes : dirs).insert(there(d));
        for (const auto& h : old.holes) if (in(h)) holes.insert(there(h));
        dirs.insert(to);
        subvols[to] = is_read_only;
    }
    void remove(const std::string& dir) {
        const auto in = [&](const std::string& p) { return p == dir || below(p, dir); };
        std::erase_if(files, [&](const auto& f) { return in(f.first); });
        std::erase_if(subvols, [&](const auto& f) { return in(f.first); });
        std::erase_if(dirs, in);
        std::erase_if(holes, in);
    }
    void move(const std::string& from, const std::string& to) {
        const Model old = *this;
        const auto there = [&](const std::string& p) { return to + p.substr(from.size()); };
        remove(from);
        for (const auto& f : old.files) if (below(f.first, from)) files[there(f.first)] = f.second;
        for (const auto& d : old.dirs) if (d == from || below(d, from)) dirs.insert(there(d));
        for (const auto& h : old.holes) if (below(h, from)) holes.insert(there(h));
        for (const auto& v : old.subvols) if (v.first == from || below(v.first, from)) subvols[there(v.first)] = v.second;
    }
};

struct Fuzz : Model {
    std::string image;
    Disk disk;
    std::unique_ptr<btrfs::BtrfsFs> fs;
    std::unique_ptr<btrfs::Scrub> scrub; // goes on between the operations
    struct Open {
        btrfs::BtrfsInode inode;
        std::shared_ptr<const Bytes> content;
    };
    std::vector<Open> nameless; // open, but removed
    std::mt19937 random;
    std::set<unsigned long long> removed; // subvolumes
    std::map<uint64_t, size_t> short_ends; // inodes of mkfs.btrfs, where the last sector is not full
    size_t done = 0, refused = 0, copies = 0, groups = 0, cuts = 0, silent = 0, snapshots = 0, deleted = 0, links = 0, scrubs = 0;
    std::map<uint64_t, Model> committed; // what a power cut leaves, by generation

    template <class T> auto pick(T& from) { return std::next(from.begin(), static_cast<long>(random() % from.size())); }

    // Before the model has a change: an operation commits only before it changes anything.
    void note_commit() {
        if (committed.count(fs->generation)) return;
        committed[fs->generation] = *this;
        while (committed.size() > 3) committed.erase(committed.begin());
    }

    void commit() {
        CHECK(fs->commit_transaction());
        note_commit();
    }

    // Between two operations or anywhere in a commit
    void power_cut() {
        if (random() % 2) {
            disk.left = random() % 200;
            const uint64_t before = fs->generation;
            const bool changed = fs->dirty;
            if (random() % 3 == 0 && subvols.size() < 8) { // commits, and once more with the snapshot
                const std::string from = pick(subvols)->first, to = "cut" + std::to_string(snapshots++);
                const size_t chunks = fs->chunks.size();
                Model after = *this;
                after.snapshot(from, to, false);
                (void)fs->create_snapshot(inode(from).root, fs->root_inode, to.data(), to.size(), false);
                committed[before + changed] = *this;
                committed[before + changed + 1] = after;
                if (!fs->aborted && fs->chunks.size() != chunks) committed[fs->generation] = after;
            } else {
                (void)fs->commit_transaction();
                committed[before + 1] = *this;
            }
        }
        disk.power_cut(random);
        disk.open.clear();
        nameless.clear();
        mount();
        CHECK(committed.count(fs->generation));
        static_cast<Model&>(*this) = Model(committed[fs->generation]);
        committed.clear();
        note_commit();
        compare_all();
        judge();
        ++cuts;
    }

    void scrub_step() {
        const auto& n = scrub->counts;
        for (unsigned i = random() % 4; i > 0 && scrub->running(); --i) scrub->step();
        CHECK(n.read_errors + n.csum_errors + n.verify_errors + n.no_csum + n.unverified + n.uncorrectable == 0);
        CHECK(n.super_errors == 0 || cuts != 0); // a power cut can lose the write of a copy
        if (scrub->running()) return;
        CHECK(scrub->state == btrfs::Scrub::State::kFinished && n.tree_extents != 0);
        ++scrubs;
        scrub->start(false);
    }

    void mount() {
        scrub.reset();
        fs = std::make_unique<btrfs::BtrfsFs>();
        fs->io = io_of(disk);
        CHECK(fs->probe_and_mount(true) && !fs->read_only);
        scrub = std::make_unique<btrfs::Scrub>(*fs);
        scrub->start(false);
        // The copy of the superblock at 64 MiB can be within any block group.
        for (const auto& c : fs->chunks) {
            for (size_t i = 0; i < c.num_stripes; ++i) {
                const uint64_t at = btrfs::kSuperblocks[1] - fs->stripes[c.first_stripe + i].offset;
                if (at >= c.length || !fs->can_allocate(c, btrfs::kBgData | btrfs::kBgMetadata)) continue;
                const size_t pos = fs->used_from(c.logical + at);
                CHECK(pos < fs->used_extents.size() && fs->used_extents[pos].start == c.logical + at);
                ++copies;
            }
        }
    }

    // An orphan in a node that several trees have fails the check, but it has nothing to say about it. The other mode of the check knows better.
    bool only_shared_orphans() {
        std::ifstream log(image + ".log");
        size_t errors = 0;
        for (std::string line; std::getline(log, line);) {
            if (line == "ERROR: errors found in fs roots") ++errors;
            else if (line.rfind("root ", 0) == 0 || line.rfind("ERROR", 0) == 0 || (line.find("rror(s) found") == std::string::npos && line.find("rror") != std::string::npos) ||
                     line.find("warning") != std::string::npos || line.find("mismatch") != std::string::npos || line.find("unresolved") != std::string::npos) return false;
        }
        ++silent;
        if (errors != 1) return false;
        if (std::system(("btrfs check --readonly --mode=lowmem " + image + " > " + image + ".log 2>&1").c_str()) == 0) return true;
        std::ifstream again(image + ".log"); // that mode expects everything in a subvolume that is being removed, too
        for (std::string line; std::getline(again, line);) {
            unsigned long long id = 0;
            const bool known = std::sscanf(line.c_str(), "ERROR: root %llu ", &id) == 1 && removed.count(id);
            if (line.rfind("ERROR", 0) == 0 && !known && line != "ERROR: errors found in fs roots") return false;
        }
        return true;
    }

    void judge() {
        std::ofstream(image, std::ios::binary).write(reinterpret_cast<const char*>(disk.data.data()), static_cast<std::streamsize>(disk.data.size()));
        const std::string cmd = "btrfs check --readonly --check-data-csum " + image + " > " + image + ".log 2>&1";
        if (std::system(cmd.c_str()) != 0 && !only_shared_orphans()) {
            std::fprintf(stderr, "FAIL after %zu operations: %s\n", done, cmd.c_str());
            std::exit(1);
        }
    }

    btrfs::BtrfsInode inode(const std::string& path) {
        btrfs::BtrfsInode n{};
        if (!fs->resolve_path(path.data(), path.size(), &n)) std::fprintf(stderr, "FAIL after %zu operations: no %s\n", done, path.c_str()), std::exit(1);
        return n;
    }

    // btrfs-progs 7.1 "restore" has stale data, not zeros, behind the short end of a compressed extent, where Linux has zeros
    bool is_misread(const std::string& path) {
        const auto n = inode(path);
        const auto old = short_ends.find(n.ino);
        if (old == short_ends.end() || n.size <= old->second) return false;
        usr::Vec<uint8_t> item;
        for (uint64_t at = (old->second - 1) >> 17 << 17; at < old->second; at += fs->sectorsize) {
            if (fs->read_item(fs->tree_of(n), btrfs::BtrfsKey{n.ino, btrfs::kKeyExtentData, at}, item) && item[btrfs::kExtentCompression] != 0) return true;
        }
        return false;
    }

    void compare(const btrfs::BtrfsInode& n, const Bytes& want) {
        Bytes got(want.size() + 1);
        size_t len = 0;
        const bool read = fs->read_file(n, 0, got.data(), got.size(), &len);
        got.resize(len);
        if (read && n.size == want.size() && got == want) return;
        std::fprintf(stderr, "FAIL after %zu operations: inode %llu, size %llu, read %zu, expected %zu bytes\n", done,
                     static_cast<unsigned long long>(n.ino), static_cast<unsigned long long>(n.size), len, want.size());
        std::exit(1);
    }

    void compare_all() {
        std::map<std::string, std::set<std::string>> names;
        for (const auto& f : files) {
            const btrfs::BtrfsInode n = inode(f.first);
            names[parent(f.first)].insert(leaf(f.first)), compare(n, *f.second.content);
            CHECK(n.nlink == names_of(f.second.id));
        }
        for (const std::string& h : holes) names[parent(h)].insert(leaf(h));
        for (const std::string& d : dirs) if (!d.empty()) names[parent(d)].insert(leaf(d));
        for (const auto* in : {&dirs, &holes}) {
            for (const std::string& d : *in) {
                const btrfs::BtrfsInode n = inode(d);
                std::set<std::string> found;
                CHECK(n.is_dir && (in == &holes) == (n.ino == btrfs::kEmptySubvolIno));
                CHECK(fs->list_dir(n, [&](const char* name, size_t len, bool) { found.emplace(name, len); }) && found == names[d]);
            }
        }
        for (const Open& o : nameless) compare(o.inode, *o.content);
    }

    std::string new_name() {
        const std::string dir = *pick(dirs);
        return (dir.empty() ? "" : dir + "/") + std::string(1 + random() % (random() % 8 ? 12 : 200), static_cast<char>('a' + random() % 26)) + std::to_string(random() % 50);
    }

    // An operation that fails must have changed nothing, and may only fail for want of space.
    bool worked(bool ok) {
        CHECK(!fs->aborted);
        note_commit();
        if (!ok) ++refused;
        return ok;
    }

    // In a read-only snapshot nothing can change.
    bool worked_in(const std::string& dir, bool ok) {
        if (can_change_in(dir)) return worked(ok);
        CHECK(!ok && !fs->aborted);
        return false;
    }

    void write(const std::string& dir, btrfs::BtrfsInode& n, std::shared_ptr<const Bytes>& old, size_t largest) {
        Bytes content = *old;
        const size_t from = random() % 4 ? random() % (content.size() + 1) : content.size() + random() % 40000;
        Bytes data(1 + random() % (random() % 3 ? largest : 3000));
        const unsigned kind = random() % 3, letters = 1 + random() % 40;
        for (size_t i = 0; i < data.size(); ++i) { // noise, few letters, or both in turn
            const bool noise = kind == 0 || (kind == 1 && (i >> 16 & 1u));
            data[i] = static_cast<uint8_t>(noise ? random() : i % 97 < 60 ? i / 97 % letters : random() % letters);
        }
        size_t wrote = 0;
        if (!worked_in(dir, fs->write_file(n, from, data.data(), data.size(), &wrote))) return;
        CHECK(wrote > 0 && wrote <= data.size());
        data.resize(wrote); // less if free space is in small pieces
        if (content.size() < from + data.size()) content.resize(from + data.size());
        std::memcpy(content.data() + from, data.data(), data.size());
        old = std::make_shared<const Bytes>(std::move(content));
    }

    bool has_open_in(uint64_t root) const {
        return std::any_of(nameless.begin(), nameless.end(), [&](const Open& o) { return o.inode.root == root; });
    }

    void step_subvolumes() {
        const unsigned what = random() % 10;
        const std::string path = new_name(), dir = parent(path), name = leaf(path);
        const btrfs::BtrfsInode at = inode(dir);
        if (what < 5 && subvols.size() < 9) {
            const std::string from = pick(subvols)->first;
            const bool is_read_only = random() % 3 == 0, is_new = !has(path);
            const bool ok = fs->create_snapshot(inode(from).root, at, name.data(), name.size(), is_read_only);
            if (!is_new) CHECK(!ok);
            if (!worked_in(dir, ok)) return;
            committed[fs->generation - 1] = committed[fs->generation];
            snapshot(from, path, is_read_only);
            committed[fs->generation] = *this;
            ++snapshots;
        } else if (what < 6 && subvols.size() < 9) {
            const bool is_new = !has(path), ok = fs->create_subvol(at, name.data(), name.size(), 0755, 0, 0);
            if (!is_new) CHECK(!ok);
            if (worked_in(dir, ok)) dirs.insert(path), subvols[path] = false;
        } else if (subvols.size() > 1) {
            const std::string old = std::next(subvols.begin(), 1 + static_cast<long>(random() % (subvols.size() - 1)))->first;
            const btrfs::BtrfsInode n = inode(old), up = inode(parent(old));
            if (what < 9) {
                if (has_open_in(n.root)) return;
                const bool used = nested(old) != 0, ok = fs->delete_subvol(up, leaf(old).data(), leaf(old).size());
                if (used) CHECK(!ok);
                if (worked_in(parent(old), ok)) remove(old), ++deleted, removed.insert(n.root);
            } else if (!has(path) && !below(path, old)) {
                const bool both = can_change_in(parent(old)) && can_change_in(dir);
                const bool ok = fs->rename_entry(old.data(), old.size(), path.data(), path.size());
                if (!both) CHECK(!ok);
                if (worked(ok)) move(old, path);
            }
        }
    }

    // New data in the file, or in all that is made in the directory, is compressed from now on, or no more.
    void step_compression() {
        const std::string path = files.empty() || random() % 3 ? *pick(dirs) : pick(files)->first;
        static const char* const values[] = {"zstd", "zlib", "lzo", "none", ""};
        const std::string value = values[random() % 5];
        btrfs::BtrfsInode n = inode(path);
        if (!worked_in(dirs.count(path) ? path : parent(path), fs->set_compression(n, value.data(), value.size()))) return;
        usr::Vec<char> got;
        CHECK(fs->read_compression(n, got) && std::string(got.data(), got.size()) == value);
    }

    // One more name for a file, or so many that they do not fit into one item
    void step_links() {
        if (files.empty()) return;
        const std::string from = pick(files)->first, dir = random() % 3 ? *pick(dirs) : parent(from);
        const bool can = can_change_in(dir) && subvol_of(dir) == subvol_of(parent(from));
        const btrfs::BtrfsInode at = inode(dir);
        for (size_t n = random() % 10 ? 1 : 30; n > 0; --n) {
            const std::string path = (dir.empty() ? "" : dir + "/") + leaf(new_name());
            const bool is_new = !has(path);
            btrfs::BtrfsInode file = inode(from);
            const bool ok = fs->link_in(file, at, leaf(path).data(), leaf(path).size());
            if (!is_new || !can) {
                CHECK(!ok && !fs->aborted);
                note_commit();
            } else if (worked(ok)) {
                files[path] = files[from], ++links;
            }
        }
    }

    void step(size_t largest) {
        if (random() % 12 == 0) {
            CHECK(fs->drop_some(1 + random() % 30) && !fs->aborted);
            note_commit();
        }
        if (random() % 25 == 0) return step_subvolumes();
        if (random() % 15 == 0) return step_links();
        if (random() % 40 == 0) return step_compression();
        const unsigned what = random() % 100;
        if (what < 25) {
            const std::string path = new_name(), dir = parent(path), name = leaf(path);
            if (has(path)) return;
            const bool is_dir = random() % 5 == 0;
            if (!worked_in(dir, fs->create_entry(inode(dir), name.data(), name.size(), is_dir ? 0040755 : 0100644, 0, 0, nullptr))) return;
            if (is_dir) dirs.insert(path);
            else files[path] = {std::make_shared<const Bytes>(), new_id()};
        } else if (what < 60 && !files.empty()) {
            auto [path, file] = *pick(files);
            btrfs::BtrfsInode n = inode(path);
            write(parent(path), n, file.content, largest);
            store(file.id, file.content);
        } else if (what < 70 && !files.empty()) {
            const auto [path, file] = *pick(files);
            btrfs::BtrfsInode n = inode(path);
            const size_t size = random() % 4 ? random() % (file.content->size() + 1) : random() % 100000;
            if (!worked_in(parent(path), fs->truncate_file(n, size))) return;
            Bytes changed = *file.content;
            changed.resize(size);
            store(file.id, std::make_shared<const Bytes>(std::move(changed)));
        } else if (what < 82 && !files.empty()) {
            const auto it = pick(files);
            btrfs::BtrfsInode n = inode(it->first);
            const bool keep = random() % 3 == 0 && names_of(it->second.id) == 1;
            if (keep) disk.open.insert({n.root, n.ino});
            if (worked_in(parent(it->first), fs->unlink_entry(it->first.data(), it->first.size()))) {
                if (keep) {
                    CHECK(fs->read_again(n) && n.nlink == 0);
                    nameless.push_back({n, it->second.content});
                }
                files.erase(it);
            } else {
                disk.open.erase({n.root, n.ino});
            }
        } else if (what < 84 && !holes.empty()) {
            const std::string hole = *pick(holes);
            CHECK(!fs->create_entry(inode(hole), "x", 1, 0100644, 0, 0, nullptr) && !fs->aborted);
            if (worked_in(parent(hole), fs->unlink_entry(hole.data(), hole.size()))) holes.erase(hole);
        } else if (what < 87 && dirs.size() > 1) {
            const std::string dir = *std::next(dirs.begin(), 1 + static_cast<long>(random() % (dirs.size() - 1)));
            if (has_open_in(inode(dir).root) && subvols.count(dir)) return;
            if (subvols.count(dir)) removed.insert(inode(dir).root);
            const bool empty = is_empty(dir), ok = fs->unlink_entry(dir.data(), dir.size());
            if (!empty) CHECK(!ok);
            if (worked_in(parent(dir), ok)) remove(dir);
        } else if (what < 95 && !files.empty()) {
            const std::string from = pick(files)->first, to = random() % 3 ? new_name() : pick(files)->first;
            if (from == to || (has(to) && !files.count(to))) return;
            const bool both = can_change_in(parent(from)) && can_change_in(parent(to)) && subvol_of(parent(from)) == subvol_of(parent(to));
            const bool ok = fs->rename_entry(from.data(), from.size(), to.data(), to.size());
            if (!both) CHECK(!ok);
            if (!worked(ok) || (files.count(to) && files[to].id == files[from].id)) return; // two names of a file stay both
            files[to] = files[from];
            files.erase(from);
        } else if (!nameless.empty()) {
            const auto it = pick(nameless);
            if (random() % 2) return write("", it->inode, it->content, largest);
            disk.open.erase({it->inode.root, it->inode.ino});
            CHECK(fs->closed(it->inode) && !fs->aborted);
            note_commit();
            nameless.erase(it);
        }
    }

    // Small files until there is no space for their items, and all removed again
    void fill() {
        const Bytes content(1200, 'x');
        std::vector<std::string> made;
        for (size_t tries = 0; tries < 20;) {
            const std::string dir = "fill" + std::to_string(made.size() / 100), path = dir + "/" + std::string(180, 'n') + std::to_string(made.size());
            btrfs::BtrfsInode n{};
            size_t wrote = 0;
            const bool there = fs->resolve_path(dir.data(), dir.size(), &n) || worked(fs->create_entry(fs->root_inode, dir.data(), dir.size(), 0040755, 0, 0, &n));
            if (there && worked(fs->create_entry(n, path.data() + dir.size() + 1, path.size() - dir.size() - 1, 0100644, 0, 0, &n))) {
                made.push_back(path);
                (void)worked(fs->write_file(n, 0, content.data(), content.size(), &wrote));
            } else {
                ++tries;
            }
            if (random() % 16 == 0) CHECK(fs->commit_transaction());
        }
        CHECK(made.size() > 1000);
        judge();
        CHECK(fs->commit_transaction());
        mount();
        std::shuffle(made.begin(), made.end(), random);
        for (const std::string& path : made) {
            CHECK(fs->unlink_entry(path.data(), path.size()));
            if (random() % 16 == 0) CHECK(fs->commit_transaction());
        }
        for (size_t i = 0; i <= made.size() / 100; ++i) {
            const std::string dir = "fill" + std::to_string(i);
            CHECK(fs->unlink_entry(dir.data(), dir.size()) || i == made.size() / 100);
        }
        CHECK(fs->commit_transaction());
        judge();
        std::printf("filled with %zu files\n", made.size());
    }

    void change_some(const std::string& subvol, size_t count) {
        std::vector<std::string> names;
        for (const auto& f : files) if (subvol_of(parent(f.first)) == subvol) names.push_back(f.first);
        for (; count > 0; --count) {
            const std::string& path = names[random() % names.size()];
            if (!files.count(path)) continue;
            btrfs::BtrfsInode n = inode(path);
            if (random() % 4) {
                File file = files[path];
                write(parent(path), n, file.content, 9000);
                store(file.id, file.content);
            }
            else if (worked(fs->unlink_entry(path.data(), path.size()))) files.erase(path);
        }
    }

    // Subvolumes with trees of several levels go while others still have most of their nodes, and change.
    void deep() {
        const auto snap = [&](const std::string& from, const std::string& to) {
            CHECK(fs->create_snapshot(inode(from).root, fs->root_inode, to.data(), to.size(), false));
            snapshot(from, to, false);
        };
        CHECK(fs->create_subvol(fs->root_inode, "origin", 6, 0755, 0, 0));
        dirs.insert("origin"), subvols["origin"] = false;
        const btrfs::BtrfsInode dir = inode("origin");
        const auto content = std::make_shared<const Bytes>(1200, 'd');
        for (size_t i = 0; i < 2500; ++i) {
            btrfs::BtrfsInode n{};
            size_t wrote = 0;
            const std::string name = "file" + std::to_string(i);
            CHECK(fs->create_entry(dir, name.data(), name.size(), 0100644, 0, 0, &n) && fs->write_file(n, 0, content->data(), content->size(), &wrote));
            files["origin/" + name] = {content, new_id()};
        }
        CHECK(fs->tree_of(dir).level >= 2);
        snap("origin", "copy");
        change_some("origin", 60);
        change_some("copy", 60);
        snap("copy", "copy2");
        size_t steps = 0;
        for (const std::string old : {"origin", "copy", "copy2"}) {
            removed.insert(inode(old).root);
            change_some(old, 20);
            CHECK(fs->delete_subvol(fs->root_inode, old.data(), old.size()));
            remove(old);
            for (; fs->dead_subvol(); ++steps) {
                CHECK(fs->drop_some(1 + random() % 40) && !fs->aborted);
                if (old != "copy2") change_some("copy2", random() % 3);
                if (random() % 12 == 0) commit();
                if (random() % 40 == 0) commit(), mount();
                if (random() % 40 == 0) judge(), compare_all();
            }
            commit();
            judge();
            compare_all();
        }
        CHECK(steps > 50);
        committed.clear();
        std::printf("fill and remove in %zu steps\n", steps);
    }

    // One file as large as it can get, also with the small pieces of free space, and the space back again
    void flood() {
        for (size_t before = 0, round = 0; round < 2; ++round) {
            Bytes content, data(3000000);
            btrfs::BtrfsInode n{};
            CHECK(fs->create_entry(fs->root_inode, "flood", 5, 0100644, 0, 0, &n));
            size_t wrote = 0, less = 0;
            for (;; content.insert(content.end(), data.begin(), data.begin() + static_cast<long>(wrote)), less += wrote < data.size()) {
                for (size_t i = 0; i < data.size(); ++i) data[i] = static_cast<uint8_t>(i * 7 + content.size() / 4096);
                if (!worked(fs->write_file(n, content.size(), data.data(), data.size(), &wrote))) break;
            }
            compare(n, content);
            uint64_t left = disk.data.size(), data_free = 0; // how much the file gets depends on what the others and the snapshots have
            for (const auto& c : fs->chunks) left -= c.length * c.num_stripes, data_free += c.type & btrfs::kBgData ? fs->free_length(c) : 0;
            CHECK(less > 0 && left <= (2u << 20) && data_free == 0 && (round == 0 || content.size() > before / 10 * 9));
            before = content.size();
            judge();
            CHECK(fs->unlink_entry("flood", 5) && fs->commit_transaction());
            judge();
            std::printf("flooded with %zu bytes, %zu short writes\n", before, less);
        }
    }

    void run(size_t count, size_t largest) {
        const size_t judged = count / 8 + 1, often = random() % 2 ? 8 : 200;
        commit();
        for (done = 1; done <= count; ++done) {
            step(largest);
            scrub_step();
            if (done % judged == 0) judge(); // like a power cut in a transaction
            if (random() % often == 0) commit();
            if (random() % (count / 12 + 1) == 0) power_cut();
            if (random() % 400 == 0) {
                if (random() % 2) disk.open.clear(), nameless.clear(); // left behind as orphans
                if (nameless.empty()) {
                    commit();
                    mount();
                }
                compare_all();
            }
        }
        compare_all();
        disk.open.clear();
        nameless.clear();
        commit();
        mount();
        compare_all();
        while (fs->dead_subvol()) CHECK(fs->drop_some(50));
        commit();
        judge();
    }
};

} // namespace

int main(int argc, char** argv) {
    if (argc < 6 && argc != 2) return 2;
    Fuzz f;
    f.image = argv[1];
    std::ifstream in(argv[1], std::ios::binary);
    f.disk.data.assign(std::istreambuf_iterator<char>(in), {});
    if (argc == 2) { // only mounts it, which replays its log tree
        f.mount();
        while (f.fs->dead_subvol()) CHECK(f.fs->drop_some(50));
        f.commit();
        f.judge();
        return 0;
    }
    const stdfs::path tree = argv[2];
    for (const auto& e : stdfs::recursive_directory_iterator(tree)) {
        const std::string path = stdfs::relative(e.path(), tree);
        std::ifstream file(e.path(), std::ios::binary);
        if (e.is_directory()) f.dirs.insert(path);
        else f.files[path] = {std::make_shared<const Bytes>(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()), Model::new_id()};
    }
    f.random.seed(static_cast<unsigned>(std::atoi(argv[3])));
    f.mount();
    f.groups = f.fs->chunks.size();
    for (const auto& [path, file] : f.files) if (file.content->size() % f.fs->sectorsize != 0) f.short_ends[f.inode(path).ino] = file.content->size();
    f.compare_all();
    const std::string extra = argc > 6 ? argv[6] : "";
    if (extra == "fill") f.fill();
    if (extra == "deep") f.deep();
    f.run(static_cast<size_t>(std::atoi(argv[4])), static_cast<size_t>(std::atoi(argv[5])));
    if (extra == "flood") f.flood();

    // The files as they should be, for the comparison with what "btrfs restore" finds in the top level
    stdfs::remove_all(tree);
    stdfs::create_directories(tree);
    for (const std::string& d : f.dirs) if (f.subvol_of(d).empty()) stdfs::create_directories(tree / d);
    std::ofstream skip(f.image + ".skip"); // "btrfs restore" goes into subvolumes that are not snapshots
    for (const auto& [path, file] : f.files) {
        const Bytes& content = *file.content;
        if (!f.subvol_of(Model::parent(path)).empty()) continue;
        if (f.is_misread(path)) {
            skip << path << '\n';
            continue;
        }
        std::ofstream(tree / path, std::ios::binary).write(reinterpret_cast<const char*>(content.data()), static_cast<std::streamsize>(content.size()));
    }
    for (const auto& s : f.subvols) if (!s.first.empty()) skip << s.first << '\n';
    for (const std::string& h : f.holes) skip << h << '\n';
    size_t packed = 0;
    for (const auto& file : f.files) {
        usr::Vec<btrfs::BtrfsFs::OldExtent> extents;
        const auto n = f.inode(file.first);
        f.fs->collect_extents(f.fs->tree_of(n), n.ino, extents);
        for (const auto& e : extents) packed += e.compression != 0;
    }
    size_t maps = 0;
    for (const auto& c : f.fs->chunks) maps += c.free_bitmaps;
    std::printf("%zu operations, %zu refused, %zu files, %zu superblocks spared, levels %u %u %u, generation %llu, %zu of %zu block groups new, %zu with bitmaps, %zu power cuts, %zu snapshots, %zu subvolumes removed, %zu links, %zu compressed extents, %zu scrubs, %zu checks with shared orphans, %zu writes, %zu flushes\n",
                f.done - 1, f.refused, f.files.size(), f.copies, f.fs->top().level, f.fs->extent_root.level, f.fs->csum_root.level,
                static_cast<unsigned long long>(f.fs->generation), f.fs->chunks.size() - f.groups, f.fs->chunks.size(), maps, f.cuts, f.snapshots, f.deleted, f.links, packed, f.scrubs, f.silent, f.disk.writes, f.disk.flushes);
}
