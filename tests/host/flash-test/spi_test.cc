// Host test of spi-srv: who may open a chip, transactions in one direction after the other
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "spi_server.h"

#include "common/read_all.h"

namespace {

// Answers every byte with its complement and counts the transactions
struct Echo final : SpiModel {
    unsigned transactions = 0;
    std::vector<uint8_t> sent;
    explicit Echo(const char* name, const char* node) {
        is = {{}, 25'000'000, 0, {}};
        strcpy(is.name, name), strcpy(is.node, node);
    }
    void transfer(const uint8_t* out, uint8_t* in, size_t n) override {
        ++transactions;
        sent.assign(out, out + n);
        for (size_t i = 0; i < n; ++i) in[i] = static_cast<uint8_t>(~out[i]);
    }
};
Echo g_sensor("adc", "adc@0"), g_flash(abi::kSpiFlash, "flash@1");

int32_t open_as(uint32_t caps, const char* path) {
    g_caps = caps;
    return usr::p9_open(g_ring, path, abi::kOpenRead | abi::kOpenWrite);
}

void test_access() {
    EXPECT(open_as(abi::kCapHwCtl, "/dev/spi/1") == abi::kErrPerm);
    EXPECT(open_as(abi::kCapBlk, "/dev/spi/0") == abi::kErrPerm);
    EXPECT(open_as(0, "/dev/spi/0") == abi::kErrPerm);
    EXPECT(open_as(abi::kCapHwCtl | abi::kCapBlk, "/dev/spi/2") == abi::kErrNoEnt);
    EXPECT(open_as(abi::kCapHwCtl, "/dev/spi/0") > 0);
    usr::Vec<char> list;
    EXPECT(usr::read_all(g_ring, "/dev/spi/ctl", list) &&
           !strcmp(list.data(), "0\tadc\tmode=0\thz=25000000\tmax_hz=25000000\tnode=/dev/dt/soc/spi@0/adc@0\n"
                                "1\tspi-nor\tmode=0\thz=25000000\tmax_hz=25000000\tnode=/dev/dt/soc/spi@0/flash@1\n"));
}

void test_transactions() {
    const int32_t fd = open_as(abi::kCapBlk, "/dev/spi/1");
    EXPECT(fd > 0);
    usr::SharedPage page(g_ring);
    const auto run = [&](abi::SpiReq r, std::string bytes) {
        bytes.insert(0, reinterpret_cast<const char*>(&r), sizeof(r));
        return page.write(fd, bytes.data(), static_cast<uint32_t>(bytes.size()));
    };
    // In both directions at once
    EXPECT(run({3, 0}, "abc") == 11 && g_flash.transactions == 1);
    EXPECT(page.read(fd, 0) == 3 && !memcmp(page.data(), "\x9e\x9d\x9c", 3));
    EXPECT(page.read(fd, 0) == abi::kErrInval);
    // A command, then data: zeros go out for it, and only it is read, here in two parts
    EXPECT(run({5, abi::kSpiMax}, "\x0b....") == 13 && g_flash.transactions == 2);
    EXPECT(g_flash.sent.size() == 5 + abi::kSpiMax && !memcmp(g_flash.sent.data(), "\x0b....", 5));
    EXPECT(std::all_of(g_flash.sent.begin() + 5, g_flash.sent.end(), [](uint8_t b) { return !b; }));
    EXPECT(page.read(fd, 0, true, 4000) == 4000 && page.data()[0] == '\xff');
    EXPECT(page.read(fd, 0) == 96 && page.read(fd, 0) == abi::kErrInval);
    // In several writes
    EXPECT(run({4, 1}, "ab") == 10 && g_flash.transactions == 2 && page.write(fd, "cd", 2) == 2 && g_flash.transactions == 3);
    EXPECT(page.read(fd, 0) == 1);
    for (const abi::SpiReq r : {abi::SpiReq{0, 0}, {0, 1}, {abi::kSpiMax + 1, 0}, {1, abi::kSpiMax + 1}, {~0u, ~0u}}) EXPECT(run(r, "a") == abi::kErrInval);
    EXPECT(g_flash.transactions == 3 && page.read(fd, 0) == abi::kErrInval);
    EXPECT(run({1, 0}, "a") == 9 && page.read(fd, 0) == 1);
}

} // namespace

int main() {
    g_node = "/soc/spi@0";
    start_spi_server({&g_sensor, &g_flash});
    test_access();
    test_transactions();
    printf("spi: %u checks, %u failed\n", g_checks, g_failed);
    return g_failed != 0;
}
