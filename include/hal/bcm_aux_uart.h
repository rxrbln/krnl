// Mini UART in the AUX block of the BCM2835 to BCM2711, the console of models whose PL011 belongs to Bluetooth
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "abi/endian.h"

namespace hal::bcm {

constexpr uint32_t kAuxUartOffset = 0x00215040u; // in the peripherals
constexpr uint32_t kAuxIrq = 29u;                // of the BCM2835 controller, shared with SPI 1 and 2

// 115200 baud, 8 bits; one that the firmware has enabled stays. `base`: its registers, laid out like a 16550 with 32-bit
// steps. `core_hz` changes with the load unless config.txt has enable_uart=1. BCM2835 ARM Peripherals 2.1 and 2.2
inline void mini_uart_init(uintptr_t base, uint32_t core_hz) {
    const auto reg = [](uintptr_t at) -> volatile uint32_t& { return *reinterpret_cast<volatile uint32_t*>(at); };
    const auto w32 = [&](uint32_t off, uint32_t v) { reg(base + off) = abi::cpu_to_le32(v); };
    volatile uint32_t& enables = reg((base & ~uintptr_t{0xFFF}) + 0x04u);
    if (enables & abi::cpu_to_le32(1u)) return;
    enables = enables | abi::cpu_to_le32(1u);
    w32(0x20u, 0u); // CNTL: off
    w32(0x04u, 0u); // IER
    w32(0x0Cu, 3u); // LCR: 8 bits
    w32(0x10u, 0u); // MCR
    w32(0x08u, 6u); // empty the FIFOs
    w32(0x28u, core_hz / (8u * 115200u) - 1u);
    w32(0x20u, 3u); // receiver and transmitter
}

inline void mini_uart_putc(uintptr_t base, char c) {
    const auto reg = [&](uint32_t off) -> volatile uint32_t& { return *reinterpret_cast<volatile uint32_t*>(base + off); };
    for (uint32_t i = 0; i < 1'000'000u && !(reg(0x14u) & abi::cpu_to_le32(1u << 5)); ++i) {} // LSR: room in the FIFO
    reg(0x00u) = abi::cpu_to_le32(static_cast<uint8_t>(c));
}

} // namespace hal::bcm
