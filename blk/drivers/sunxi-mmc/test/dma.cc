// Test Allwinner IDMA transfers against the QEMU controller with shared guest RAM
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../dma.h"
#include "../speed.h"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <initializer_list>
#include <sys/mman.h>
#include <unistd.h>

namespace {

using namespace blk::sunxi;

enum Fault { kNone, kBusFault, kMissingCompletion, kMissingStop, kCrcFault, kHeld, kLocked, kStuck, kBusyLine, kProgramError };

struct Bus {
    static constexpr unsigned base = 0x01c0f000;
    uint64_t time = 0;
    Fault fault = kNone;
    uint8_t* desc = nullptr;
    unsigned stops = 0, writes = 0, cmd = 0;
    bool stopping = false;

    uint32_t reply() {
        char line[128];
        if (!fgets(line, sizeof(line), stdin) || strncmp(line, "OK", 2)) abort();
        return static_cast<uint32_t>(strtoul(line + 2, nullptr, 0));
    }
    uint32_t read(uint32_t off) {
        printf("readl 0x%x\n", base + off);
        uint32_t value = reply();
        if (off == kResp0 && fault == kProgramError && cmd == 13) value |= 1u << 19;
        if (off == kResp0 && fault == kLocked) value |= 1u << 25;
        if (off == kStatus && fault == kBusyLine) value |= kBusy;
        if (off == kIdst && fault == kStuck && stopping) value |= 1u << 13;
        if (off == kIdst && (value & (kRxDone | kTxDone))) {
            if (fault == kMissingCompletion) value &= ~(kRxDone | kTxDone);
            if (fault == kBusFault) value |= 4;
            if (fault == kHeld) desc[3] |= 0x80;
        }
        if (off == kInterrupt && fault == kCrcFault && (value & kDataDone)) value |= 1u << 7;
        return value;
    }
    void write(uint32_t off, uint32_t value) {
        if (off == kCmd) {
            cmd = value & 63u;
            if (cmd == 24 || cmd == 25) ++writes;
        }
        if (off == kDmac && value == 0) stopping = true;
        if (off == kCmd && (value & 63u) == 12) ++stops;
        if (off == kCmd && (value & kData) && (read(kControl) & kDmaEnable)) {
            assert(!(read(kIdst) & (kRxDone | kTxDone)) && !(read(kInterrupt) & (kAutoDone | kDataDone)));
            if (fault == kMissingStop || fault == kStuck) value &= ~kAutoStop;
        }
        printf("writel 0x%x 0x%x\n", base + off, value);
        reply();
    }
    uint64_t now_us() { return time += 100000; }
    void sleep_ms(uint32_t ms) { time += 1000u * ms; }
};

} // namespace

int main(int argc, char** argv) {
    assert(argc == 3);
    setvbuf(stdout, nullptr, _IOLBF, 0);
    const uint64_t sectors = strtoull(argv[1], nullptr, 10);
    Host<Bus> host;
    host.module_hz = 50000000;
    assert(host.init() && host.blocks == sectors);
    // The Orange Pi's RAM starts at 0x40000000. Share the same memory the
    // emulated IDMA engine fetches its descriptors from, 16 MiB into RAM.
    const int fd = open(argv[2], O_RDWR);
    assert(fd >= 0);
    void* ram = mmap(nullptr, kDmaBytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0x01000000);
    assert(ram != MAP_FAILED);
    close(fd);
    host.io.desc = static_cast<uint8_t*>(ram);
    struct {
        uintptr_t va;
        uint64_t pa;
        uint32_t bytes;
    } mem{reinterpret_cast<uintptr_t>(ram), 0x41000000, kDmaBytes};

    uint8_t buf[kMaxTransfer + 1];
    auto check = [&](uint64_t sector, uint32_t len) {
        memset(buf, 0xcc, sizeof(buf));
        assert(dma_read(host, mem, sector, buf, len));
        assert(dma_idle(host) && (host.io.read(kControl) & kPio));
        assert(host.last_cmd == (len > 512 ? 18u : 17u));
        for (uint32_t i = 0; i < len; ++i) assert(buf[i] == uint8_t(sector + i / 512 + i));
        assert(buf[len] == 0xcc);
    };
    for (uint32_t len : {1u, 511u, 512u, 513u, 4096u, 4097u, 16384u, kMaxTransfer})
        check(sectors - (len + 511) / 512, len);
    Speed mode;
    assert(negotiate(host, mode, true) && mode.width == 4 && mode.high_speed);
    // Alternate between different contents in the same 16-descriptor ring.
    for (unsigned i = 0; i < 32; ++i) check(sectors - 128 - ((i * 37) % 129), kMaxTransfer);
    assert(!dma_read(host, mem, sectors - 1, buf, 513));
    assert(!dma_read(host, mem, 0, buf, kMaxTransfer + 1));
    assert(!dma_read(host, mem, 0, buf, 0));
    mem.pa = 0xfffff000;
    assert(!dma_read(host, mem, 0, buf, 512));
    mem.pa = 0x41000000;

    for (Fault fault : {kBusFault, kMissingCompletion, kMissingStop, kCrcFault, kHeld, kLocked, kStuck, kBusyLine}) {
        host.io.stopping = false;
        host.io.fault = fault;
        memset(buf, 0xcc, sizeof(buf));
        assert(!dma_read(host, mem, sectors - 16, buf, 8192));
        for (auto c : buf) assert(c == 0xcc);
        if (fault == kBusFault) assert(host.idst & kDmaErrors);
        if (fault == kStuck) assert(!dma_idle(host) && (host.idst & kDmaState));
        host.io.fault = kNone;
        assert(host.init() && negotiate(host, mode, false) && !mode.high_speed);
        check(sectors - 19, 8192);
    }
    assert(host.io.stops == 2);
    assert(host.read(sectors - 1, buf, 512)); // PIO still available
    for (unsigned i = 0; i < 512; ++i) assert(buf[i] == uint8_t(sectors - 1 + i));
    assert(host.init() && negotiate(host, mode, true));
    const uint64_t start = sectors - 192;
    uint8_t data[kMaxTransfer];
    for (uint32_t len : {512u, 1024u, 4096u, 4608u, kMaxTransfer}) {
        for (uint32_t i = 0; i < len; ++i) data[i] = uint8_t(i * 13 + i / 512 + len / 512);
        assert(dma_write(host, mem, start, data, len));
        assert(host.last_cmd == 13 && dma_idle(host));
        memset(buf, 0xcc, sizeof(buf));
        memset(host.io.desc + kSegment, 0, len);
        assert(dma_read(host, mem, start, buf, len) && !memcmp(data, buf, len));
        assert(buf[len] == 0xcc);
        check(start - 1, 512);
        check(start + len / 512, 512);
    }
    assert(!dma_write(host, mem, start, nullptr, 512));
    assert(!dma_write(host, mem, start, data, 0));
    assert(!dma_write(host, mem, start, data, 511));
    assert(!dma_write(host, mem, start, data, kMaxTransfer + 512));
    assert(!dma_write(host, mem, sectors - 1, data, 1024));
    host.writable = false;
    assert(!dma_write(host, mem, start, data, 512));
    assert(host.io.writes == 5);
    host.writable = true;
    for (Fault fault : {kBusFault, kMissingCompletion, kMissingStop, kCrcFault, kHeld, kLocked, kProgramError, kBusyLine, kStuck}) {
        const unsigned before = host.io.writes;
        host.io.stopping = false;
        host.io.fault = fault;
        assert(!dma_write(host, mem, start, data, 8192));
        assert(host.io.writes == before + 1); // Never replay an uncertain write.
        host.io.fault = kNone;
        assert(host.init() && negotiate(host, mode, true));
    }
    assert(host.io.stops == 4);
    check(start - 1, 512);
    check(start + kMaxTransfer / 512, 512);
    munmap(ram, kDmaBytes);
    fprintf(stderr, "sunxi IDMA: %s reads, writes and recovery passed\n", host.block_addressed ? "SDHC" : "SDSC");
}
