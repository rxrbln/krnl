// ISA gameport axis detection
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace hid {

// After the trigger, at least one axis timer must go from high to low.
template <class Read> bool gameport_discharge(Read read) {
    const uint8_t active = read() & 0x0Fu;
    if (!active) return false;
    for (uint32_t i = 0; i < 2048u; ++i)
        if (active & ~read()) return true;
    return false;
}

} // namespace hid
