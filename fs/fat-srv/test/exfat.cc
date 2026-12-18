// exFAT directory boundaries, FAT chains and valid data lengths
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../exfat_write.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

struct Disk {
    std::vector<uint8_t> bytes;
    bool fail_sync = false;
    bool fsync_all() { return !fail_sync; }
    bool sec_write(uint32_t n, const uint8_t* p) { return p == sec_get(n); }
    bool transfer(bool write, uint32_t sec, char* dst, const char* src, uint32_t len) {
        auto* p = sec_get(sec);
        if (!p || len > bytes.size() - sec * 512) return false;
        if (!write) std::memcpy(dst, p, len);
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
    assert(!v.create(disk, root, "a?", 2, file, 0));
    assert(v.create(disk, root, "test", 4, file, 0));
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
    assert(!v.failed && v.resize(disk, file, 0, 0, true));
    assert(bits[0] == 0x2f && !bits[1] && !bits[2] && !bits[3] && !bits[4]);
    assert(v.mark(disk, false) && disk.sec_get(0)[106] == 0);
    disk.fail_sync = true;
    assert(!v.create(disk, root, "failed", 6, file, 0) && v.failed);
    assert(!v.mark(disk, false));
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
    writes();
    std::puts("exFAT read and write tests passed");
}
