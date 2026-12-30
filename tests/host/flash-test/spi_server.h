// The real spi-srv for the flash tests, on a bus whose chips are models
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "kernel.h"

#define _start spi_srv_start
#include "../../../spi/spi-srv/main.cc"
#undef _start

namespace {

// A chip on the bus: what it answers to the bytes that are sent while it is selected
struct SpiModel {
    abi::SpiChip is;
    virtual void transfer(const uint8_t* out, uint8_t* in, size_t n) = 0;

protected:
    ~SpiModel() = default;
};
std::vector<SpiModel*> g_spi_chips;
auto& g_spi = *new std::vector<State*>; // for good, as in the server

int32_t spi_platform(const abi::Sqe& q) {
    if (q.aux[0]) return abi::kErrNoEnt;
    if (q.op_flags == abi::kDevMapPlatform) {
        abi::PlatformDevInfo info{};
        info.kind = abi::kPlatformBfinSpi, info.mmio_va = 0x1000, info.clock_hz = 100'000'000;
        std::memcpy(reinterpret_cast<void*>(q.addr), &info, sizeof(info));
        return 0;
    }
    const auto* const c = reinterpret_cast<const abi::PlatformCall*>(q.addr);
    if (c->op != abi::kSpiDescribe || c->data_len != sizeof(abi::SpiChip)) return abi::kErrInval;
    if (c->arg[0] >= g_spi_chips.size()) return abi::kErrNoEnt;
    std::memcpy(reinterpret_cast<void*>(c->data), &g_spi_chips[c->arg[0]]->is, sizeof(abi::SpiChip));
    return 0;
}

inline void start_spi_server(std::initializer_list<SpiModel*> chips) {
    g_spi_chips = chips;
    g_platform = spi_platform;
    g_served = "/dev/spi/";
    g_server = [](const abi::IpcMsg& msg, char* page) { return serve(*g_spi.back(), msg, page); };
    g_spi.push_back(new State{});
    g_spi.back()->ring = &g_ring;
    find_chips(*g_spi.back());
}

} // namespace

const spi::BusOps spi::kBfinSpi{
    [](const Bus& bus, uint32_t max_hz) { return max_hz ? bus.clock_hz / ((bus.clock_hz + max_hz - 1u) / max_hz) : 0u; },
    [](Bus&, const Chip& chip, const uint8_t* out, uint8_t* in, size_t n) {
        g_spi_chips.at(chip.index)->transfer(out, in, n);
        return static_cast<int32_t>(abi::kErrOk);
    }};
const hwmon::DeviceOps spi::kMax31723{};
void usr::exit(abi::IoRing&, uint32_t code) { std::exit(static_cast<int>(code)); }
