// Battery-backed clock chips on I2C buses
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/i2c.h"

namespace i2c {

enum class ClockModel : uint8_t {
    kNone,
    kDs1307,   // Dallas DS1307, DS1338
    kM41t81s,  // STMicroelectronics M41T81S
    kMcp7940n, // Microchip MCP7940N
};

struct ClockChip {
    Adapter*   ad = nullptr;
    uint16_t   addr = 0;
    ClockModel model = ClockModel::kNone;
    abi::IoRing* ring = nullptr;
};

ClockModel clock_model(const char* name, size_t len);
const char* clock_name(ClockModel model);

// Unix time, 0 without an answer or while the chip has no valid time: never set, or the battery was empty.
uint64_t clock_read(const ClockChip& c);

// Sets and starts it; negative on errors. A result above 0: call clock_confirm() after that many milliseconds.
int32_t clock_set(const ClockChip& c, uint64_t secs);
// Whether the oscillator runs; only then the chip calls its time valid.
bool clock_confirm(const ClockChip& c);

} // namespace i2c
