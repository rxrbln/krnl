// SPI port of the ADSP-BF5xx Blackfin processors as a master
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "spi.h"

#include "common/hwio.h"

namespace spi {
namespace {

constexpr uint32_t kCtl = 0x00u, kStat = 0x08u, kTdbr = 0x0Cu, kRdbr = 0x10u, kBaud = 0x14u;
constexpr uint16_t kStartOnWrite = 1u << 0, kSize16 = 1u << 8, kCpha = 1u << 10, kCpol = 1u << 11, kMaster = 1u << 12, kEnable = 1u << 14;
constexpr uint16_t kFinished = 1u << 0, kReceived = 1u << 5;
constexpr uint32_t kPatience = 100000u; // reads of the status, each more than a microsecond

uint32_t divider(const Bus& bus, uint32_t max_hz) {
    const uint32_t d = max_hz ? (bus.clock_hz / 2u + max_hz - 1u) / max_hz : ~0u;
    return d < 2u ? 2u : d; // 0 and 1 stop the clock
}

uint32_t rate(const Bus& bus, uint32_t max_hz) {
    const uint32_t d = divider(bus, max_hz);
    return d > 0xFFFFu ? 0u : bus.clock_hz / 2u / d;
}

bool wait(const Bus& bus, uint16_t what) {
    for (uint32_t i = 0; i < kPatience; ++i) if (usr::mmio_r16(bus.base + kStat) & what) return true;
    return false;
}

int32_t transfer(Bus& bus, const Chip& chip, const uint8_t* out, uint8_t* in, size_t n) {
    const size_t step = n % 2u ? 1u : 2u; // words of two bytes go out in the same order
    const uint32_t mode = chip.is.mode;
    usr::mmio_w16(bus.base + kCtl, 0);
    (void)usr::mmio_r16(bus.base + kRdbr); // anomaly 05000501: off, it can still have a word
    usr::mmio_w16(bus.base + kBaud, static_cast<uint16_t>(divider(bus, chip.is.max_hz)));
    usr::mmio_w16(bus.base + kCtl, static_cast<uint16_t>(kEnable | kMaster | kStartOnWrite | (step == 2u ? kSize16 : 0u) |
                                                         (mode & abi::kSpiCpol ? kCpol : 0u) | (mode & abi::kSpiCpha ? kCpha : 0u)));
    int32_t rc = bus.call(abi::kSpiSelect, chip.index, 1); // after the clock has its level
    for (size_t i = 0; i < n && rc == 0; i += step) {
        usr::mmio_w16(bus.base + kTdbr, static_cast<uint16_t>(step == 2u ? out[i] << 8 | out[i + 1u] : out[i]));
        if (!wait(bus, kReceived)) {
            rc = abi::kErrIo;
            break;
        }
        const uint16_t v = usr::mmio_r16(bus.base + kRdbr);
        if (step == 2u) in[i] = static_cast<uint8_t>(v >> 8);
        in[i + step - 1u] = static_cast<uint8_t>(v);
    }
    if (!wait(bus, kFinished) && rc == 0) rc = abi::kErrIo; // half a clock after the last bit
    (void)bus.call(abi::kSpiSelect, chip.index, 0);
    usr::mmio_w16(bus.base + kCtl, 0);
    return rc;
}

} // namespace

const BusOps kBfinSpi{rate, transfer};

} // namespace spi
