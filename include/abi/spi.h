// SPI: what a driver asks the HAL of a board without a devicetree, and the files of the server
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace abi {

// Clock phase and polarity: the usual mode numbers 0 to 3
enum SpiMode : uint32_t { kSpiCpha = 1u << 0, kSpiCpol = 1u << 1 };

// A chip on a bus, with what it stands
struct SpiChip {
    char name[24];
    uint32_t max_hz;
    uint32_t mode;
    char node[32]; // in the device tree, below that of the bus
};
static_assert(sizeof(SpiChip) == 64);
inline constexpr char kSpiFlash[] = "spi-nor"; // the name of all flash chips

// kDevMapPlatformCall of a bus; arg[0] = the chip, from 0 on, kErrNoEnt after the last
enum SpiCall : uint32_t {
    kSpiDescribe = 1, // data = SpiChip
    kSpiSelect = 2,   // arg[1] = 1 selects the chip, 0 ends that
};

// /dev/spi/<n>: SpiReq and `out` bytes, in one or several writes, are one transaction, for which the chip stays selected.
// Reads then get the `in` bytes that follow them, or the `out` bytes that came in meanwhile if none are asked for.
// /dev/spi/ctl lists the chips. Flash is for programs with kCapBlk, other chips are for those with kCapHwCtl.
struct SpiReq {
    uint32_t out; // 1 to kSpiMax
    uint32_t in;  // up to kSpiMax
};
inline constexpr uint32_t kSpiMax = 4096;

} // namespace abi
