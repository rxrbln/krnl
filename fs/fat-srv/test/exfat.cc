// exFAT directory boundaries, FAT chains, valid data lengths, and random changes of a directory tree against a model
// Copyright (C) 2026-2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../exfat_write.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <map>
#include <random>
#include <string>
#include <vector>

namespace {

struct Disk {
    std::vector<uint8_t> bytes;
    unsigned reads = 0;
    bool fail_sync = false;
    bool fsync_all() { return !fail_sync; }
    void discard_sectors(uint32_t sec, uint32_t n) { std::memset(sec_get(sec), 0xaa, n * 512); }
    bool sec_write(uint32_t n, const uint8_t* p) { return p == sec_get(n); }
    bool transfer(bool write, uint32_t sec, char* dst, const char* src, uint32_t len) {
        auto* p = sec_get(sec);
        if (!p || len > bytes.size() - sec * 512) return false;
        if (!write) ++reads, std::memcpy(dst, p, len);
        else if (src) std::memcpy(p, src, len);
        else std::memset(p, 0, len);
        return true;
    }
    uint8_t* sec_get(uint32_t n) {
        return n < bytes.size() / 512 ? bytes.data() + n * 512 : nullptr;
    }
};

void fixture(Disk& disk) {
    auto* b = disk.sec_get(0);
    std::memcpy(b + 3, "EXFAT   ", 8);
    abi::wr_le16(b + 510, 0xaa55);
    abi::wr_le64(b + 72, 64);
    abi::wr_le32(b + 80, 24);
    abi::wr_le32(b + 84, 1);
    abi::wr_le32(b + 88, 25);
    abi::wr_le32(b + 92, 39);
    abi::wr_le32(b + 96, 2);
    b[105] = 1;
    b[108] = 9;
    b[110] = 1;
    uint32_t sum = 0;
    for (unsigned i = 0; i < 11 * 512; ++i) {
        if (i != 106 && i != 107 && i != 112) sum = ((sum >> 1) | (sum << 31)) + b[i];
    }
    for (unsigned i = 0; i < 512; i += 4) abi::wr_le32(disk.sec_get(11) + i, sum);

    auto* fat = disk.sec_get(24);
    abi::wr_le32(fat + 2 * 4, 4);
    abi::wr_le32(fat + 4 * 4, 0xffffffff);
    abi::wr_le32(fat + 5 * 4, 7);
    abi::wr_le32(fat + 7 * 4, 0xffffffff);
    auto* root = disk.sec_get(25);
    for (int i = 0; i < 15; ++i) root[32 * i] = 0x05;
    auto* entry = root + 480;
    auto* stream = disk.sec_get(27);
    entry[0] = 0x85;
    entry[1] = 2;
    stream[0] = 0xc0;
    stream[1] = 1;
    stream[3] = 3;
    abi::wr_le64(stream + 8, 519);
    abi::wr_le32(stream + 20, 5);
    abi::wr_le64(stream + 24, 800);
    stream[32] = 0xc1;
    stream[34] = 'a';
    abi::wr_le16(stream + 36, 0xd83d);
    abi::wr_le16(stream + 38, 0xde00);
    uint16_t check = 0;
    for (int i = 0; i < 96; ++i) {
        if (i == 2 || i == 3) continue;
        check = static_cast<uint16_t>(((check >> 1) | (check << 15)) + (i < 32 ? entry[i] : stream[i - 32]));
    }
    abi::wr_le16(entry + 2, check);
    std::memset(disk.sec_get(28), 'A', 512);
    std::memset(disk.sec_get(29), 'B', 512);
    std::memset(disk.sec_get(30), 'C', 512);
}

void read_runs() {
    Disk disk{std::vector<uint8_t>(64 * 512)};
    fixture(disk);
    exfat::Volume v;
    assert(v.mount(disk, disk.sec_get(0)));
    exfat::File f;
    f.first_clus = 5;
    f.contiguous = true;
    f.size = 4 * 512;
    f.valid = 3 * 512 + 7;
    char out[4 * 512];
    std::memset(disk.sec_get(v.sector(8)), 'D', 512);
    assert(v.read(disk, f, 0, out, sizeof(out)) == sizeof(out));
    assert(disk.reads == 1);
    for (unsigned i = 0; i < sizeof(out); ++i) assert(out[i] == (i < f.valid ? "ABCD"[i / 512] : 0));

    // The same first two clusters followed by a gap, then two adjacent clusters.
    f.contiguous = false;
    f.valid = f.size;
    auto* table = disk.sec_get(v.fat);
    abi::wr_le32(table + 5 * 4, 6);
    abi::wr_le32(table + 6 * 4, 8);
    abi::wr_le32(table + 8 * 4, 9);
    std::memset(disk.sec_get(v.sector(9)), 'E', 512);
    disk.reads = 0;
    assert(v.read(disk, f, 0, out, sizeof(out)) == sizeof(out));
    assert(disk.reads == 2);
    for (unsigned i = 0; i < sizeof(out); ++i) assert(out[i] == "ABDE"[i / 512]);
}

void writes() {
    Disk disk{std::vector<uint8_t>(64 * 512)};
    fixture(disk);
    auto* primary = disk.sec_get(25);
    primary[0] = 0x81;
    abi::wr_le32(primary + 20, 3);
    abi::wr_le64(primary + 24, 5);
    abi::wr_le32(disk.sec_get(24) + 12, 0xffffffff);
    auto* bits = disk.sec_get(26);
    bits[0] = 0x2f; // root 2,4, bitmap 3, existing file 5,7
    exfat::WritableVolume v;
    assert(v.mount(disk, disk.sec_get(0)));
    disk.sec_get(0)[106] = 2;
    assert(!v.prepare(disk));
    disk.sec_get(0)[106] = 0;
    assert(v.prepare(disk));
    exfat::File root{}, file{};
    root.first_clus = v.root;
    assert(v.create(disk, root, "a?", 2, file, 0) == abi::kErrInval);
    assert(!v.create(disk, root, "test", 4, file, 0));
    assert(disk.sec_get(0)[106] == 2);
    assert(v.write(disk, file, 0, "abc", 3, 0));
    assert(file.contiguous && file.first_clus == 6);
    assert(v.write(disk, file, 1025, "def", 3, 0));
    assert(!file.contiguous && v.next(disk, 6, false) == 8);
    char data[1300];
    assert(v.read(disk, file, 0, data, sizeof(data)) == 1028);
    assert(!std::memcmp(data, "abc", 3) && !std::memcmp(data + 1025, "def", 3));
    for (unsigned i = 3; i < 1025; ++i) assert(!data[i]);
    assert(v.resize(disk, file, 2, 0));
    assert(v.resize(disk, file, 1300, 0));
    assert(v.read(disk, file, 0, data, sizeof(data)) == 1300);
    assert(data[0] == 'a' && data[1] == 'b');
    for (unsigned i = 2; i < 1300; ++i) assert(!data[i]);
    const auto saved = disk.bytes;
    assert(!v.resize(disk, file, 39 * 512, 0)); // no space, reclaim the provisional chain
    assert(!std::memcmp(bits, saved.data() + 26 * 512, 5));
    assert(!v.failed && v.remove(disk, file) && v.release(disk, file));
    assert(bits[0] == 0x2f && !bits[1] && !bits[2] && !bits[3] && !bits[4]);
    // The two clusters of the root directory have no room for these.
    char name[] = "a-name-of-thirty-characters-000";
    for (int i = 0; i < 20; ++i) {
        name[29] = static_cast<char>('0' + i / 10), name[30] = static_cast<char>('0' + i % 10);
        assert(!v.create(disk, root, name, sizeof(name) - 1, file, 0));
    }
    int files = 0;
    assert(v.scan(disk, root, [&](const exfat::Volume::Entry&) { return ++files, false; }));
    assert(files == 21 && !v.failed);
    assert(v.mark(disk, false) && disk.sec_get(0)[106] == 0);
    disk.fail_sync = true;
    assert(v.create(disk, root, "failed", 6, file, 0) == abi::kErrIo && v.failed);
    assert(!v.mark(disk, false));
}

constexpr uint32_t kStamp = 0x5b970000;

// A mounted volume with a file "a😀" of two clusters, and what should be on it: directories have no content.
struct Tree {
    Disk disk{std::vector<uint8_t>(64 * 512)};
    exfat::WritableVolume v;
    std::map<std::string, std::string> files;
    std::vector<exfat::Fold> folds;

    Tree() {
        fixture(disk);
        auto* primary = disk.sec_get(25);
        primary[0] = 0x81;
        abi::wr_le32(primary + 20, 3);
        abi::wr_le64(primary + 24, 5);
        abi::wr_le32(disk.sec_get(24) + 12, 0xffffffff);
        disk.sec_get(26)[0] = 0x6f;
        assert(v.mount(disk, disk.sec_get(0)) && v.prepare(disk));
        assert(!v.read_folds(disk, [](exfat::Fold) { return true; }));
        // The upper case table in cluster 8: ASCII, Latin-1, and one far character
        std::vector<uint16_t> table{0xffff, 97};
        for (unsigned c = 'A'; c <= 'Z'; ++c) table.push_back(c);
        table.insert(table.end(), {0xffff, 0xe0 - 0x7b});
        for (unsigned c = 0xe0; c < 0xff; ++c) table.push_back(c == 0xf7 ? c : c - 32);
        table.insert(table.end(), {0x178, 0xffff, 0xff41 - 0x100, 0xff21});
        uint32_t sum = 0;
        auto* at = disk.sec_get(31);
        for (const uint16_t c : table) {
            abi::wr_le16(at, c);
            for (int i = 0; i < 2; ++i) sum = ((sum >> 1) | (sum << 31)) + *at++;
        }
        auto* entry = primary + 32;
        entry[0] = 0x82;
        abi::wr_le32(entry + 4, sum);
        abi::wr_le32(entry + 20, 8);
        abi::wr_le64(entry + 24, table.size() * 2);
        abi::wr_le32(disk.sec_get(24) + 8 * 4, 0xffffffff);
        assert(v.read_folds(disk, [&](exfat::Fold f) { return folds.push_back(f), true; }) && folds.size() == 32);
        v.folds = folds.data();
        v.fold_count = folds.size();
        v.has_folds = true;
        files["/a\xf0\x9f\x98\x80"] = std::string(512, 'A') + "CCCCCCC" + std::string(281, '\0');
    }

    static std::string parent(const std::string& path) { return path.substr(0, path.rfind('/')); }
    static std::string leaf(const std::string& path) { return path.substr(path.rfind('/') + 1); }

    bool find(const std::string& path, exfat::File& f) {
        f = {};
        f.first_clus = v.root;
        for (size_t at = 1; at < path.size();) {
            const size_t end = std::min(path.find('/', at), path.size());
            const exfat::File dir = f;
            bool found = false;
            v.scan(disk, dir, [&](const exfat::Volume::Entry& e) {
                if (path.compare(at, end - at, e.name, e.used)) return false;
                f = e.file;
                return found = true;
            });
            if (!found) return false;
            at = end + 1;
        }
        return true;
    }

    void walk(const std::string& path, const exfat::File& dir, std::map<std::string, std::string>& seen, std::vector<bool>& used) {
        auto claim = [&](uint32_t c, bool contiguous, uint32_t n) {
            for (uint32_t i = 0; n ? i < n : c != 0xffffffff; ++i, c = v.next(disk, c, contiguous)) {
                assert(v.contains(c) && !used[c]);
                used[c] = true;
            }
        };
        claim(dir.first_clus, dir.contiguous, v.count(dir.size));
        assert(v.scan(disk, dir, [&](const exfat::Volume::Entry& e) {
            const std::string name = path + "/" + std::string(e.name, e.used);
            std::string data(e.file.size, '\0');
            assert(!seen.count(name));
            if (e.file.attr & 16) walk(name, e.file, seen, used), data = "directory";
            else {
                if (e.file.size) claim(e.file.first_clus, e.file.contiguous, v.count(e.file.size));
                else assert(!e.file.first_clus);
                assert(v.read(disk, e.file, 0, data.data(), data.size()) == static_cast<int32_t>(data.size()));
            }
            seen[name] = data;
            return false;
        }));
    }

    void check() {
        std::map<std::string, std::string> seen;
        std::vector<bool> used(v.clusters + 2);
        used[3] = used[8] = true; // the bitmap itself and the upper case table
        exfat::File root;
        root.first_clus = v.root;
        walk("", root, seen, used);
        assert(seen == files && !v.failed);
        for (uint32_t c = 2; c < used.size(); ++c) assert(v.bit(disk, c) == used[c]);
    }

    bool below(const std::string& path, const std::string& dir) const { return path.compare(0, dir.size() + 1, dir + "/") == 0; }

    // As the server does it
    int32_t rename(const std::string& from, const std::string& to) {
        exfat::File src, dir, old, now;
        assert(find(from, src) && find(parent(to), dir));
        const bool exists = find(to, old), replaces = exists && from != to;
        if (replaces) assert(v.check(disk, old));
        const std::string name = leaf(to);
        const uint32_t time = abi::rd_le32(disk.sec_get(src.entry_sec) + src.entry_off + 12);
        const int32_t r = v.rename(disk, src, dir, name.data(), name.size(), exists ? &old : nullptr, now, kStamp + 1);
        if (r) return r;
        assert(!replaces || v.release(disk, old));
        assert(abi::rd_le32(disk.sec_get(now.entry_sec) + now.entry_off + 12) == time);
        std::map<std::string, std::string> after;
        files.erase(replaces ? to : "");
        for (auto& [path, data] : files) after[path == from || below(path, from) ? to + path.substr(from.size()) : path] = data;
        files = after;
        return 0;
    }
};

void tree(unsigned seed, unsigned (&done)[5]) {
    Tree t;
    std::mt19937 random(seed);
    t.check();
    const std::string emoji = "a\xf0\x9f\x98\x80";
    exfat::File f, dir;
    dir.first_clus = t.v.root;
    if (!seed) {
        assert(!t.v.create(t.disk, dir, "d", 1, f, kStamp, true) && (f.attr & 16) && t.v.empty(t.disk, f));
        t.files["/d"] = "directory";
        assert(!t.rename("/" + emoji, "/d/" + emoji));
        t.check();
        assert(t.find("/d", f) && !t.v.empty(t.disk, f));
        t.check();
        auto same = [&](const char* a, const char* b) { return t.v.same_name(a, strlen(a), b, strlen(b)); };
        assert(same("Gr\xc3\x9c\x4e \xe2\x82\xac", "gr\xc3\xbcn \xe2\x82\xac") && same("\xef\xbd\x81", "\xef\xbc\xa1") && same("\xc3\xbf", "\xc5\xb8"));
        assert(!same("\xc3\xb7", "\xc3\x97") && !same("\xc3\xa4", "\xc3\xa4\xc3\xa4") && !same("\xf0\x9f\x98\x80", "\xf0\x9f\x98\x81"));
        // Hash of "GR\u00dcN": as the specification computes it from the upper case
        uint16_t hash = 0;
        for (const unsigned c : {0x47u, 0u, 0x52u, 0u, 0xdcu, 0u, 0x4eu, 0u}) hash = static_cast<uint16_t>(((hash << 15) | (hash >> 1)) + c);
        assert(!t.rename("/d", "/gr\xc3\xbcn") && t.find("/gr\xc3\xbcn", f));
        exfat::WritableVolume::Set set;
        assert(set.load(t.disk, t.v, f) && set.data[1][3] == 4 && abi::rd_le16(set.data[1] + 4) == hash);
        // Truncated, overlong and surrogate characters; one more than 255 units
        for (const std::string& bad : {std::string("\xc3"), std::string("a\xc0\xaf"), std::string("\xe0\x80\x80"), std::string("\xed\xa0\x80"),
                                       std::string("\xf4\x90\x80\x80"), std::string("\x80"), std::string("a\x01"), std::string(256, 'x')})
            assert(t.v.create(t.disk, dir, bad.data(), bad.size(), f, kStamp) == abi::kErrInval);
        t.v.has_folds = false;
        assert(t.v.create(t.disk, dir, "\xc3\xa4", 2, f, kStamp) == abi::kErrInval);
        t.v.has_folds = true;
        t.check();
    }
    for (int step = 0; step < 1500; ++step) {
        auto any = [&] { return std::next(t.files.begin(), random() % t.files.size())->first; };
        const std::string old = t.files.empty() ? "" : any();
        std::string in = random() % 3 && !old.empty() ? old : "";
        if (!in.empty() && t.files[in] != "directory") in = Tree::parent(in);
        static const std::string kChars[] = {"a", "b", "\xc3\xa4", "\xe2\x82\xac", "\xf0\x9f\x98\x80"};
        const std::string& one = kChars[random() % std::size(kChars)];
        std::string path = in + "/";
        for (unsigned n = 1 + random() % (random() % 4 ? 9 : 100); n; --n) path += one;
        const std::string name = Tree::leaf(path);
        const bool exists = t.files.count(path) != 0;
        const unsigned op = random() % 5;
        assert(t.find(in, dir));
        if (op < 2 && !exists) {
            const int32_t r = t.v.create(t.disk, dir, name.data(), name.size(), f, kStamp, op == 1);
            assert(!r || r == abi::kErrNoMem);
            if (!r) t.files[path] = op == 1 ? "directory" : "", ++done[op];
        } else if (op == 2 && !old.empty() && t.files[old] != "directory") {
            const std::string data(random() % 2000, static_cast<char>('0' + step % 10));
            assert(t.find(old, f));
            const bool written = t.v.write(t.disk, f, 0, data.data(), data.size(), kStamp);
            if (written) t.files[old] = data + (data.size() < t.files[old].size() ? t.files[old].substr(data.size()) : ""), ++done[op];
        } else if (op == 3 && !old.empty()) {
            assert(t.find(old, f));
            const bool full = (f.attr & 16) && std::any_of(t.files.begin(), t.files.end(), [&](auto& e) { return t.below(e.first, old); });
            assert(!(f.attr & 16) || t.v.empty(t.disk, f) == !full);
            if (full) continue;
            assert(t.v.check(t.disk, f) && t.v.remove(t.disk, f) && t.v.release(t.disk, f));
            t.files.erase(old), ++done[op];
        } else if (op == 4 && !old.empty() && !t.below(path, old)) {
            if (exists && path != old) {
                assert(t.find(path, f));
                const bool is_dir = t.files[old] == "directory";
                if (is_dir != (t.files[path] == "directory") || (is_dir && !t.v.empty(t.disk, f))) continue;
            }
            const int32_t r = t.rename(old, path);
            assert(!r || (r == abi::kErrNoMem && !exists));
            done[op] += !r;
        }
        t.check();
    }
}

} // namespace

int main() {
    Disk disk{std::vector<uint8_t>(64 * 512)};
    fixture(disk);
    exfat::Volume volume;
    assert(volume.mount(disk, disk.sec_get(0)));
    exfat::File root{}, file{};
    root.first_clus = volume.root;
    int matches = 0;
    auto visit = [&](const exfat::Volume::Entry& e) {
        assert(e.used == 5 && !std::memcmp(e.name, "a\xf0\x9f\x98\x80", 5));
        file = e.file;
        ++matches;
        return false;
    };
    assert(volume.scan(disk, root, visit) && matches == 1);
    char out[24];
    assert(volume.read(disk, file, 508, out, sizeof(out)) == sizeof(out));
    assert(!std::memcmp(out, "AAAACCCCCCC", 11));
    for (unsigned i = 11; i < sizeof(out); ++i) assert(!out[i]);
    assert(volume.read(disk, file, 797, out, sizeof(out)) == 3);
    assert(volume.read(disk, file, 800, out, sizeof(out)) == 0);
    abi::wr_le32(disk.sec_get(24) + 5 * 4, 0xfffffff7);
    assert(volume.read(disk, file, 512, out, sizeof(out)) < 0);
    file.contiguous = true;
    assert(volume.read(disk, file, 508, out, sizeof(out)) == sizeof(out));
    assert(!std::memcmp(out, "AAAABBBBBBB", 11));
    disk.sec_get(27)[34] ^= 1;
    assert(volume.scan(disk, root, visit) && matches == 1);
    disk.sec_get(11)[17] ^= 1;
    assert(!volume.mount(disk, disk.sec_get(0)));
    read_runs();
    writes();
    unsigned done[5]{};
    for (unsigned seed = 0; seed < 40; ++seed) tree(seed, done);
    std::printf("files %u, directories %u, writes %u, removed %u, renamed %u\n", done[0], done[1], done[2], done[3], done[4]);
    for (const unsigned n : done) assert(n > 100);
    std::puts("exFAT read and write tests passed");
}
