// PowerVR Rogue/BXE register and identification constants
// JH7110 (VisionFive 2) PowerVR BXE-4-32
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace pvr::rogue {

// GPU register aperture at 0x18000000 on JH7110.
constexpr uint32_t kMmioSize = 0x100000u;
constexpr uint32_t kIrq = 82;

// PBVNC identification registers: two 32-bit little-endian words.
constexpr uint32_t kPbvncLo = 0x20u;
constexpr uint32_t kPbvncHi = 0x24u;

// Expected JH7110 BXE-4-32 product: B=36, V=50, N=54, C=182.
constexpr uint32_t kBvncB = 36;
constexpr uint32_t kBvncV = 50;
constexpr uint32_t kBvncN = 54;
constexpr uint32_t kBvncC = 182;
constexpr uint64_t kExpectedBvnc = (uint64_t{kBvncB} << 48) |
                                   (uint64_t{kBvncV} << 32) |
                                   (uint64_t{kBvncN} << 16) |
                                   uint64_t{kBvncC};
static_assert(kExpectedBvnc == 0x00240032003600B6ULL);

constexpr uint64_t bvnc_from_id(uint32_t lo, uint32_t hi) {
    return (uint64_t{hi} << 32) | lo;
}

} // namespace pvr::rogue
