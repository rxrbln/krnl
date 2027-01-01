// Exercise removable block media across insertions and sudden removal
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// c++ -std=c++20 -O2 -ffunction-sections -Wl,--gc-sections -Iinclude -Iuser -Iblk scripts/test-blk-media.cc blk/blk-srv/{lvm2,crypt,raid}.cc -o build/test-blk-media

#include "fake-kernel.h"

#define _start block_server_start
#include "../blk/blk-srv/main.cc"
#undef _start
#include "../blk/blk-srv/partitions.cc"

namespace {
uint32_t card = 0, current = 0, writes = 0, released = 0;
bool ready(blk::BlkDev* dev, abi::IoRing&, bool online) {
    if (online) return card == current;
    if (!card) return false;
    current = card;
    dev->sectors = 1024 * current;
    return true;
}
bool read_card(blk::BlkDev*, abi::IoRing&, uint64_t sector, char* data, size_t n) {
    if (!card || current != card) return false;
    memset(data, sector ? current : 0, n);
    if (!sector) {
        auto* bytes = reinterpret_cast<uint8_t*>(data);
        abi::wr_le16(bytes + 510, 0xaa55);
        bytes[450] = 0x83;
        abi::wr_le32(bytes + 454, current * 8);
        abi::wr_le32(bytes + 458, 100);
    }
    return true;
}

constexpr uint32_t kGptSectors = 256;
uint8_t gpt_data[kGptSectors * 512];
uint32_t gpt_table_reads = 0;
bool read_gpt_sector(blk::BlkDev*, abi::IoRing&, uint64_t sector, char* data, size_t n) {
    if (sector >= kGptSectors || n != 512) return false;
    if (sector == 2) ++gpt_table_reads;
    __builtin_memcpy(data, gpt_data + sector * 512, n);
    return true;
}

void seal_gpt_header() {
    uint8_t* const h = gpt_data + 512;
    abi::wr_le32(h + part::kGptCrcOff, 0);
    abi::wr_le32(h + part::kGptCrcOff, usr::crc32(~0u, h, abi::rd_le32(h + part::kGptHeaderSizeOff)) ^ ~0u);
}

void make_gpt() {
    __builtin_memset(gpt_data, 0, sizeof(gpt_data));
    gpt_table_reads = 0;
    uint8_t* const h = gpt_data + 512;
    __builtin_memcpy(h, part::kGptMagic, sizeof(part::kGptMagic));
    abi::wr_le32(h + part::kGptHeaderSizeOff, part::kGptHeaderSize);
    abi::wr_le64(h + part::kGptPartLbaOff, 2);
    abi::wr_le32(h + part::kGptEntriesOff, 2);
    abi::wr_le32(h + part::kGptEntSizeOff, 128);
    uint8_t* const e = gpt_data + 1024;
    abi::wr_le32(e, 0x0FC63DAFu);
    abi::wr_le64(e + part::kGptEntFirstOff, 8);
    abi::wr_le64(e + part::kGptEntLastOff, 15);
    abi::wr_le32(e + 128, 0x0FC63DAFu);
    abi::wr_le64(e + 128 + part::kGptEntFirstOff, 16);
    abi::wr_le64(e + 128 + part::kGptEntLastOff, 31);
    abi::wr_le32(h + part::kGptEntCrcOff, usr::crc32(~0u, e, 256) ^ ~0u);
    seal_gpt_header();
}

void test_gpt_crc() {
    CHECK((usr::crc32(~0u, "abc", 3) ^ ~0u) == 0x352441C2u);
    blk::BlkDev dev{};
    dev.sectors = kGptSectors;
    dev.sector_size = 512;
    dev.read_sector = read_gpt_sector;
    blk::BlkDev* const devp = &dev;
    blk::Reader reader{devp, g_ring, 512};
    uint8_t sec0[512]{};
    sec0[450] = 0xEE;
    abi::wr_le16(sec0 + 510, 0xAA55);
    usr::Vec<blk::Partition> parts;
    make_gpt();
    CHECK(blk::read_gpt(reader, sec0, &parts) && parts.size() == 2 && parts[0].start == 8 && parts[1].start == 16);
    CHECK(gpt_table_reads == 1);
    uint8_t* const header = gpt_data + 512;
    abi::wr_le32(header + part::kGptHeaderSizeOff, 96);
    header[92] = 0xA5;
    seal_gpt_header();
    parts.reset();
    CHECK(blk::read_gpt(reader, sec0, &parts) && parts.size() == 2 && gpt_table_reads == 2);
    abi::wr_le32(header + part::kGptHeaderSizeOff, 91);
    seal_gpt_header();
    parts.reset();
    CHECK(!blk::read_gpt(reader, sec0, &parts) && parts.size() == 0);
    abi::wr_le32(header + part::kGptHeaderSizeOff, 513);
    parts.reset();
    CHECK(!blk::read_gpt(reader, sec0, &parts) && parts.size() == 0);
    make_gpt();
    gpt_data[512 + 24] ^= 1;
    parts.reset();
    CHECK(!blk::read_gpt(reader, sec0, &parts));
    gpt_data[512 + 24] ^= 1;
    gpt_data[1024 + 40] ^= 1;
    parts.reset();
    CHECK(!blk::read_gpt(reader, sec0, &parts));
    gpt_data[1024 + 40] ^= 1;
    abi::wr_le32(gpt_data + 512 + part::kGptEntriesOff, ~0u);
    seal_gpt_header();
    parts.reset();
    CHECK(!blk::read_gpt(reader, sec0, &parts));

    make_gpt(); // more entries than are published, the last ones unused
    abi::wr_le32(header + part::kGptEntriesOff, 400);
    abi::wr_le32(header + part::kGptEntCrcOff, usr::crc32(~0u, gpt_data + 1024, 400 * 128) ^ ~0u);
    seal_gpt_header();
    parts.reset();
    CHECK(blk::read_gpt(reader, sec0, &parts) && parts.size() == 2);
    __builtin_memcpy(gpt_data + (kGptSectors - 1) * 512, header, 512); // the second header
    header[24] ^= 1;
    parts.reset();
    CHECK(blk::read_gpt(reader, sec0, &parts) && parts.size() == 2 && parts[1].start == 16);
    gpt_data[(kGptSectors - 1) * 512 + 24] ^= 1; // both damaged: the protective entry is no partition
    abi::wr_le32(sec0 + 454, 1);
    abi::wr_le32(sec0 + 458, kGptSectors - 1);
    parts.reset();
    CHECK(!blk::read_gpt(reader, sec0, &parts));
    blk::read_mbr(reader, sec0, &parts);
    CHECK(parts.size() == 0);
}
} // namespace

int main(int argc, char** argv) {
    if (argc == 2 && __builtin_strcmp(argv[1], "--gpt") == 0) {
        test_gpt_crc();
        return fake::result("gpt-crc");
    }
    test_gpt_crc();
    usr::ring_init(g_ring);
    alignas(4096) static uint8_t cache[65536];
    CHECK(g_cache.init_buffer(cache, sizeof(cache), 8, kPageBytes));
    blk::BlkDev dev{};
    dev.name = "slot";
    dev.media_ready = ready;
    dev.read_sector = read_card;
    dev.write_sector = [](blk::BlkDev*, abi::IoRing&, uint64_t, const char*, size_t) { ++writes; return true; };
    dev.release = [](blk::BlkDev*, abi::IoRing&) { ++released; };
    CHECK(g_slots.push(Slot{0, &dev}));
    poll_slots();
    CHECK(!find_disk(0) && reserved(0) && !reserved(1));
    card = 1;
    poll_slots();
    Disk* first = find_disk(0);
    CHECK(first && first->parts.size() == 1 && first->parts[0].start == 8);
    CHECK(g_opens.claim(0, 0, dev.sectors, true) > 0);
    uint8_t bytes[512]{};
    CHECK(cached_io(*first, false, 16u * 512u, bytes, 512u) && bytes[0] == 1);
    CHECK(cached_io(*first, true, 24u * 512u, bytes, 512u) && g_cache.stats().dirty_slots == 1);
    poll_slots();
    // The empty slot's endpoint is served and unserved during media changes.
    CHECK(find_disk(0) == first && fake::served == 4);
    // Change directly between samples, leaving both clean and dirty cache entries.
    card = 2;
    poll_slots();
    CHECK(!find_disk(0) && !g_opens.in_use(0) && !g_cache.stats().dirty_slots);
    CHECK(!released && !writes && fake::unserved == 4);
    poll_slots();
    Disk* second = find_disk(0);
    CHECK(second && second->parts.size() == 1 && second->parts[0].start == 16 && dev.sectors == 2048);
    CHECK(cached_io(*second, false, 16u * 512u, bytes, 512u) && bytes[0] == 2);
    CHECK(cached_io(*second, false, 24u * 512u, bytes, 512u) && bytes[0] == 2);
    CHECK(sync_disk(*second) && !writes);
    card = 0;
    poll_slots();
    poll_slots();
    CHECK(!find_disk(0) && fake::unserved == 8 && reserved(0));
    card = 1;
    poll_slots();
    CHECK(find_disk(0) && fake::served == 12 && !released);
    card = 0;
    poll_slots();
    return fake::result("blk-media");
}
