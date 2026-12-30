// vrtl: the ROM and the data area of the BIOS
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace vrtl {

constexpr uint16_t kRom = 0xF000;
constexpr uint32_t kStub = 8, kVectors = 256, kHandlers = 0x900, kHandler = 16, kTimer = 0, kKeyboard = 1, kMasterEoi = 2, kSlaveEoi = 3, kFpu = 4, kRtcHandler = 5, kMouseHandler = 6;
constexpr uint16_t kFastInt16 = 0x0A00, kFastInt1A = 0x0A60, kFastInt21 = 0x0AA0;
constexpr uint32_t kText = 0xB8000, kMonoText = 0xB0000, kGraphics = 0xA0000;
constexpr uint32_t kRomFont16 = 0xA000, kRomFont8 = 0xB000, kRomFont14 = 0xB800, kRomVideo = 0xC600, kRomNothing = kRomVideo + 15, kRomEms = 0xD000; // behind the fonts what bios_vbe.cc puts there

// Data area
constexpr uint32_t kEquipment = 0x10, kMemory = 0x13, kShift = 0x17, kHead = 0x1A, kTail = 0x1C, kKeys = 0x1E, kKeysEnd = 0x3E,
                   kMotorStatus = 0x3F, kMotorTimeout = 0x40, kMode = 0x49, kWidth = 0x4A, kPageBytes = 0x4C,
                   kCursor = 0x50, kCursorShape = 0x60, kPage = 0x62, kCrtc = 0x63, kTicks = 0x6C, kKeysStart = 0x80, kKeysStop = 0x82, kLastRow = 0x84, kCharHeight = 0x85, kVideoControl = 0x87, kVideoSwitches = 0x88, kVideoLines = 0x89, kDisplay = 0x8A;
constexpr uint32_t kHardDisks = 0x75;
constexpr uint8_t kRight = 1, kLeft = 2, kCtrl = 4, kAlt = 8, kCaps = 0x40;
constexpr uint64_t kTicksPerDay = 0x1800B0;

} // namespace vrtl
