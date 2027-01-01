// I2C completion counts, SMBus block bounds, and BCM SPI DONE handling
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#define KRNL_HOST_TEST
#define KRNL_HOST_MMIO
#include "scripts/fake-kernel.h"

#include "../../../i2c/core/core.cc"
#define _start i2c_server_start
#include "../../../i2c/i2c-srv/main.cc"
#undef _start
#include "../../../spi/bcm_spi.cc"

namespace {

int32_t master_result = 0;
int32_t fake_master(i2c::Adapter&, i2c::Msg*, size_t) { return master_result; }

uint8_t reply_count = 0;
int32_t fake_smbus(i2c::Adapter&, uint16_t, uint16_t, bool, uint8_t, i2c::SmbusOp, i2c::SmbusData* data) {
    data->block[0] = reply_count;
    data->block[1] = 0x42;
    return 0;
}

uint32_t mmio[6]{};
bool spi_done = false;

void test_i2c() {
    i2c::AdapterOps ops{};
    ops.master_xfer = fake_master;
    ops.smbus_xfer = fake_smbus;
    i2c::Adapter ad{};
    ad.ops = &ops;
    ad.hw_func = ~0u;
    uint8_t a = 0, b = 0;
    i2c::Msg msgs[2] = {{0x20, 1, 0, &a}, {0x20, 1, 0, &b}};
    master_result = 0;
    CHECK(i2c::transfer(ad, msgs, 2) == abi::kI2cErrProto);
    master_result = 2;
    CHECK(i2c::transfer(ad, msgs, 2) == 2);
    master_result = 1;
    CHECK(i2c::transfer(ad, msgs, 2) == abi::kI2cErrProto);
    master_result = 3;
    CHECK(i2c::transfer(ad, msgs, 2) == abi::kI2cErrProto);
    master_result = abi::kErrTimedOut;
    CHECK(i2c::transfer(ad, msgs, 2) == abi::kErrTimedOut);

    i2c::SmbusHost host{};
    host.ad = ad;
    Bus bus{};
    bus.host = &host;
    abi::I2cReq req{};
    req.read = 1;
    req.smbus = static_cast<uint8_t>(i2c::SmbusOp::kBlockData);
    Fid f{};
    reply_count = 33;
    CHECK(run_smbus(bus, req, nullptr, f) == abi::kI2cErrProto);
    reply_count = 0;
    CHECK(run_smbus(bus, req, nullptr, f) == abi::kI2cErrProto);
    reply_count = 1;
    CHECK(run_smbus(bus, req, nullptr, f) == 0);
    CHECK(f.resp.size() == sizeof(abi::I2cResp) + 1 && f.resp.back() == 0x42);

    uint8_t direct[i2c::kBlockMax + 2]{};
    const uint8_t bad_counts[] = {0, 33, 255};
    for (uint8_t count : bad_counts) {
        reply_count = count;
        CHECK(i2c::smbus_read_block_data(ad, 0x20, 0, direct) == abi::kI2cErrProto);
    }
    reply_count = 1;
    CHECK(i2c::smbus_read_block_data(ad, 0x20, 0, direct) == 1 && direct[0] == 0x42);

    struct {
        uint8_t block[i2c::kBlockMax + 2];
        uint8_t guard[i2c::kBlockMax + 2];
    } received{};
    i2c::AdapterOps smbus_only = ops;
    smbus_only.master_xfer = nullptr;
    i2c::Adapter native_ad = ad;
    native_ad.ops = &smbus_only;
    uint8_t cmd = 0;
    i2c::Msg native[2] = {{0x20, 0, 1, &cmd},
                          {0x20, i2c::kRd | i2c::kRecvLen, 1, received.block}};
    for (uint8_t count : bad_counts) {
        reply_count = count;
        for (uint8_t& b : received.guard) b = 0xA5;
        CHECK(i2c::transfer(native_ad, native, 2) == abi::kI2cErrProto);
        bool intact = true;
        for (uint8_t b : received.guard) intact &= b == 0xA5;
        CHECK(intact);
    }
    reply_count = 1;
    CHECK(i2c::transfer(native_ad, native, 2) == 2);
    CHECK(native[1].len == 2 && native[1].buf[0] == 1 && native[1].buf[1] == 0x42);
}

void test_spi() {
    spi::BcmSpi spi{};
    spi.init(0x1000);
    mmio[0] = spi::BcmSpi::kCsTxd | spi::BcmSpi::kCsRxd;
    spi_done = true;
    CHECK(spi.transfer(nullptr, nullptr, 1, 0));
    mmio[0] = spi::BcmSpi::kCsTxd | spi::BcmSpi::kCsRxd;
    spi_done = false;
    CHECK(!spi.transfer(nullptr, nullptr, 1, 0));
}

} // namespace

namespace usr {
uint32_t host_mmio_read(uintptr_t addr, uint32_t bytes) {
    const uintptr_t index = (addr - 0x1000) / 4;
    return bytes == 4 && index < 6 ? mmio[index] : 0;
}
void host_mmio_write(uintptr_t addr, uint32_t bytes, uint32_t val) {
    const uintptr_t index = (addr - 0x1000) / 4;
    if (bytes != 4 || index >= 6) return;
    const uint32_t status = mmio[0] & (spi::BcmSpi::kCsTxd | spi::BcmSpi::kCsRxd | spi::BcmSpi::kCsDone);
    mmio[index] = val;
    if (index == 0) mmio[0] |= status;
    if (index == 1 && spi_done) mmio[0] |= spi::BcmSpi::kCsDone;
}
} // namespace usr

int main() {
    test_i2c();
    test_spi();
    return fake::result("i2c and spi completion");
}
