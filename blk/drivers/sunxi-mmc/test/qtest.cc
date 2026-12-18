// Drive the Allwinner SD host in QEMU over its qtest protocol
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../host.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>

namespace {

struct Bus {
    static constexpr unsigned base = 0x01c0f000;
    uint64_t time = 0;
    uint32_t reply() {
        char line[128];
        if (!fgets(line, sizeof(line), stdin) || strncmp(line, "OK", 2)) abort();
        return static_cast<uint32_t>(strtoul(line + 2, nullptr, 0));
    }
    uint32_t read(uint32_t off) {
        printf("readl 0x%x\n", base + off);
        return reply();
    }
    void write(uint32_t off, uint32_t value) {
        printf("writel 0x%x 0x%x\n", base + off, value);
        reply();
    }
    uint64_t now_us() { return time += 10000; }
    void sleep_ms(uint32_t ms) { time += 1000u * ms; }
};

} // namespace

int main(int argc, char** argv) {
    assert(argc == 2);
    setvbuf(stdout, nullptr, _IOLBF, 0);
    const uint64_t blocks = strtoull(argv[1], nullptr, 10);
    blk::sunxi::Host<Bus> host;
    if (!host.init()) {
        fprintf(stderr, "CMD%u failed, IRQ %08x, response %08x\n", host.last_cmd, host.status, host.io.read(blk::sunxi::kResp0));
        return blocks ? 1 : 0;
    }
    fprintf(stderr, "%llu sectors, block addressing %u\n", static_cast<unsigned long long>(host.blocks), host.block_addressed);
    assert(blocks && host.blocks == blocks);
    uint8_t buf[513];
    for (unsigned len : {512u, 1u, 3u, 127u, 511u, 512u}) {
        memset(buf, 0xcc, sizeof(buf));
        const uint64_t lba = len == 512 ? blocks - 1 : 1;
        assert(host.read(lba, buf, len));
        for (unsigned i = 0; i < len; ++i) assert(buf[i] == uint8_t(lba + i));
        assert(buf[len] == 0xcc);
    }
    uint8_t data[512];
    memset(data, 0x5a, sizeof(data));
    assert(host.write(1, data, 127));
    assert(host.read(1, buf, 512));
    for (unsigned i = 0; i < 512; ++i) assert(buf[i] == (i < 127 ? 0x5a : uint8_t(1 + i)));
    assert(host.write(blocks - 1, data, 512));
    assert(host.read(blocks - 1, buf, 512) && !memcmp(data, buf, 512));
    assert(!host.write(blocks, data, 512) && !host.write(0, data, 513) && !host.write(0, data, 0));
    host.writable = false;
    assert(!host.write(1, data, 512));
    assert(!host.read(blocks, buf, 1) && !host.read(0, buf, 513));
}
