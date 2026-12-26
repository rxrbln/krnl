// Ingenic JZ4780 AIC: kDevMapPlatformCall ops of the kPlatformIngenicAic device
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace abi {

// The clock registers and pins are shared with the whole SoC, so the HAL alone writes them.
enum AicCall : uint32_t {
    // Stops SYS_CLK and starts it again with arg[0] Hz, 0 leaves it stopped; ret[0] = its rate. kErrBusy while the AIC plays
    // or records, kErrInval for a rate that the audio PLL does not have, kErrIo when the PLL does not lock.
    kAicClock = 1,
    kAicMute = 2, // arg[0] = 1 cuts the headphone jack off from the codec, as the HAL leaves it
    kAicJack = 3, // ret[0] = 1 with a plug in the headphone jack
};

} // namespace abi
