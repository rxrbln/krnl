// NS16550 UART registers, for drivers and device models
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace hw {

inline constexpr uint16_t kCom1 = 0x3F8, kCom2 = 0x2F8, kCom3 = 0x3E8, kCom4 = 0x2E8; // PC I/O ports
inline constexpr uint32_t kUartBaseBaud = 115200; // 1.8432 MHz / 16

// Register numbers. The divisor latch replaces the first two while kUartLcrDlab is set.
inline constexpr uint32_t kUartRbr = 0, kUartThr = 0, kUartDll = 0;
inline constexpr uint32_t kUartIer = 1, kUartDlm = 1;
inline constexpr uint32_t kUartIir = 2, kUartFcr = 2;
inline constexpr uint32_t kUartLcr = 3, kUartMcr = 4, kUartLsr = 5, kUartMsr = 6, kUartScr = 7;
inline constexpr uint32_t kUartRegs = 8;

inline constexpr uint8_t kUartIerRx = 0x01, kUartIerThre = 0x02, kUartIerLine = 0x04, kUartIerModem = 0x08;
inline constexpr uint8_t kUartIirNone = 0x01, kUartIirThre = 0x02, kUartIirRx = 0x04, kUartIirLine = 0x06, kUartIirFifo = 0xC0;
inline constexpr uint8_t kUartFcrEnable = 0x01, kUartFcrClearRx = 0x02, kUartFcrClearTx = 0x04, kUartFcrTrigger8 = 0x80, kUartFcrTrigger14 = 0xC0;
inline constexpr uint8_t kUartFcrStart = kUartFcrEnable | kUartFcrClearRx | kUartFcrClearTx | kUartFcrTrigger14;
inline constexpr uint8_t kUartLcr5 = 0x00, kUartLcr8 = 0x03, kUartLcrStop2 = 0x04, kUartLcrParity = 0x08, kUartLcrEven = 0x10, kUartLcrDlab = 0x80;
inline constexpr uint8_t kUartMcrDtr = 0x01, kUartMcrRts = 0x02, kUartMcrOut2 = 0x08, kUartMcrLoop = 0x10; // OUT2 gates the PC's IRQ
inline constexpr uint8_t kUartMcrStart = kUartMcrDtr | kUartMcrRts | kUartMcrOut2;
inline constexpr uint8_t kUartLsrDr = 0x01, kUartLsrOe = 0x02, kUartLsrThre = 0x20, kUartLsrTemt = 0x40;
inline constexpr uint8_t kUartMsrCts = 0x10, kUartMsrDsr = 0x20, kUartMsrRi = 0x40, kUartMsrDcd = 0x80;

} // namespace hw
