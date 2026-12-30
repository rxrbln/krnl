// SPI: buses and the chips on them. Rate and mode belong to the chip, a bus sets them for each transaction.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/platform.h"
#include "abi/spi.h"
#include "common/ring_client.h"
#include "common/vec.h"
#include "../hwmon/core/hwmon.h"

namespace spi {

struct Bus;

struct Chip {
    Bus* bus = nullptr;
    uint32_t index = 0; // on its bus
    uint32_t hz = 0;    // what the bus makes of the highest rate
    abi::SpiChip is{};
    hwmon::Device sensor;
};

struct BusOps {
    // The bus's nearest rate that is not above max_hz, 0 if there is none
    uint32_t (*rate)(const Bus& bus, uint32_t max_hz);
    // Clocks n bytes out of `out` and as many into `in`, which may be the same; the chip is selected
    int32_t (*transfer)(Bus& bus, const Chip& chip, const uint8_t* out, uint8_t* in, size_t n);
};

struct Bus {
    const BusOps* ops = nullptr;
    abi::IoRing* ring = nullptr;
    uint32_t device = 0; // of kDevMapPlatform
    uintptr_t base = 0;
    uint32_t clock_hz = 0;
    usr::Vec<char> node; // "/dev/dt/..."

    int32_t call(uint32_t op, uint32_t chip, uint32_t arg, void* data = nullptr, uint32_t len = 0) {
        abi::PlatformCall c{.op = op, .data_len = len, .data = reinterpret_cast<uintptr_t>(data), .arg = {chip, arg}, .ret = {}};
        abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&c), sizeof(c), abi::kDevMapPlatformCall, 0);
        q.aux[0] = device;
        return usr::ring_call(*ring, q);
    }
};

// One transaction
inline int32_t transfer(const Chip& chip, const uint8_t* out, uint8_t* in, size_t n) { return chip.bus->ops->transfer(*chip.bus, chip, out, in, n); }

extern const BusOps kBfinSpi;           // bfin_spi.cc
extern const hwmon::DeviceOps kMax31723; // sensors/max31723.cc, priv = the Chip

} // namespace spi
