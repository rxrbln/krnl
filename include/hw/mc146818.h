// MC146818 real-time clock, for drivers and device models
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace hw {

inline constexpr uint16_t kCmosIndex = 0x70, kCmosData = 0x71; // PC I/O ports

inline constexpr uint8_t kRtcSeconds = 0x00, kRtcMinutes = 0x02, kRtcHours = 0x04;
inline constexpr uint8_t kRtcWeekday = 0x06, kRtcDay = 0x07, kRtcMonth = 0x08, kRtcYear = 0x09;
inline constexpr uint8_t kRtcRegA = 0x0A, kRtcRegB = 0x0B, kRtcRegC = 0x0C, kRtcRegD = 0x0D;
inline constexpr uint8_t kRtcAUpdating = 0x80;
inline constexpr uint8_t kRtcB24h = 0x02, kRtcBBinary = 0x04, kRtcBSet = 0x80;
inline constexpr uint8_t kRtcHoursPm = 0x80;
inline constexpr uint8_t kRtcDValid = 0x80;
inline constexpr uint8_t kCmosFloppy = 0x10; // types of the drives, A in the high nibble, 0 = none

} // namespace hw
