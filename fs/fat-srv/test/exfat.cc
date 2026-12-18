// exFAT directory boundaries, FAT chains and valid data lengths
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../exfat.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

namespace {

struct Disk {
    std::vector<uint8_t> bytes;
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
    std::puts("exFAT read tests passed");
}
