// Drive the Allwinner SD host in QEMU over its qtest protocol
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../host.h"
#include "../speed.h"
#include "speed.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>

namespace {

struct Bus {
    static constexpr unsigned base = 0x01c0f000;
    uint64_t time = 0;
    enum Fault { none, crc, timeout, stale, replacement } fault = none;
    unsigned cmd = 0;
    uint32_t reply() {
        char line[128];
        if (!fgets(line, sizeof(line), stdin) || strncmp(line, "OK", 2)) abort();
        return static_cast<uint32_t>(strtoul(line + 2, nullptr, 0));
    }
    uint32_t read(uint32_t off) {
        printf("readl 0x%x\n", base + off);
        using namespace blk::sunxi;
        uint32_t value = reply();
        if (cmd == 17) {
            if (off == kInterrupt && fault == crc && (value & kDataDone)) value |= 1u << 7;
            if (off == kInterrupt && fault == timeout) value &= ~kDataDone;
            if (off == kStatus && fault == stale) value &= ~kEmpty;
        }
        if (cmd == 2 && off == kResp2 && fault == replacement) value ^= 1;
        return value;
    }
    void write(uint32_t off, uint32_t value) {
        if (off == blk::sunxi::kCmd) cmd = value & 63u;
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
    host.module_hz = 50000000;
    if (!host.init()) {
        fprintf(stderr, "CMD%u failed, IRQ %08x, response %08x\n", host.last_cmd, host.status, host.io.read(blk::sunxi::kResp0));
        return blocks ? 1 : 0;
    }
    fprintf(stderr, "%llu sectors, block addressing %u\n", static_cast<unsigned long long>(host.blocks), host.block_addressed);
    assert(blocks && host.blocks == blocks);
    blk::sunxi::Speed mode;
    assert(blk::sunxi::negotiate(host, mode, true) && mode.width == 4 && mode.high_speed);
    assert(!(host.io.read(blk::sunxi::kClock) & 255u));
    assert(host.selected());
    // CMD0 models a replacement already in idle before the next poll.
    assert(host.command(0, 0, blk::sunxi::kSendClocks) && !host.selected());
    assert(host.init() && host.selected());
    uint8_t buf[513];
    for (unsigned len : {512u, 1u, 3u, 127u, 511u, 512u}) {
        memset(buf, 0xcc, sizeof(buf));
        const uint64_t lba = len == 512 ? blocks - 1 : 1;
        assert(host.read(lba, buf, len));
        for (unsigned i = 0; i < len; ++i) assert(buf[i] == uint8_t(lba + i));
        assert(buf[len] == 0xcc);
    }
    for (auto fault : {Bus::crc, Bus::timeout, Bus::stale}) {
        host.io.fault = fault;
        memset(buf, 0xcc, sizeof(buf));
        assert(!host.read(1, buf, 512));
        for (auto c : buf) assert(c == 0xcc);
        host.io.fault = Bus::none;
        assert(host.init() && host.read(1, buf, 512));
        for (unsigned i = 0; i < 512; ++i) assert(buf[i] == uint8_t(1 + i));
    }
    uint8_t data[512];
    memset(data, 0x5a, sizeof(data));
    assert(host.write(1, data, 127));
    assert(host.read(1, buf, 512));
    for (unsigned i = 0; i < 512; ++i) assert(buf[i] == (i < 127 ? 0x5a : uint8_t(1 + i)));
    assert(host.write(blocks - 1, data, 512));
    assert(host.read(blocks - 1, buf, 512) && !memcmp(data, buf, 512));
    assert(!host.write(blocks, data, 512) && !host.write(0, data, 513) && !host.write(0, data, 0));
    host.io.fault = Bus::replacement;
    assert(!host.init() && !host.blocks && !host.writable);
    assert(!host.read(1, buf, 512));
    host.writable = false;
    assert(!host.write(1, data, 512));
    assert(!host.read(blocks, buf, 1) && !host.read(0, buf, 513));
    test_speed<Bus>();
}
