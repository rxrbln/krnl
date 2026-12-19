// Host checks for the PowerVR Rogue Phase 0 identification probe
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/pvr-rogue/regs.h"
#include <cassert>
#include <cstdio>

int main() {
    namespace rogue = pvr::rogue;
    static_assert(rogue::kMmioSize == 0x100000u);
    static_assert(rogue::kIrq == 82);
    static_assert(rogue::kPbvncLo == 0x20u);
    static_assert(rogue::kPbvncHi == 0x24u);
    static_assert(rogue::kExpectedBvnc == 0x00240032003600B6ULL);
    assert(rogue::kBvncB == 36 && rogue::kBvncV == 50 &&
           rogue::kBvncN == 54 && rogue::kBvncC == 182);
    assert(rogue::bvnc_from_id(0x003600B6u, 0x00240032u) == 0x00240032003600B6ULL);
    assert(rogue::bvnc_from_id(0u, 0u) == 0);
    assert(rogue::bvnc_from_id(0xFFFFFFFFu, 0xFFFFFFFFu) == 0xFFFFFFFFFFFFFFFFULL);
    std::puts("pvr-rogue probe constants: ok");
    return 0;
}
