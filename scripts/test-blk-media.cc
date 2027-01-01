// Exercise removable block media across insertions and sudden removal
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// c++ -std=c++20 -O2 -ffunction-sections -Wl,--gc-sections -Iinclude -Iuser -Iblk scripts/test-blk-media.cc -o build/test-blk-media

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
} // namespace

int main() {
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
