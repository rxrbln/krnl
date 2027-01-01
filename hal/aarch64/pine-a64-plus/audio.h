// Audio clock and headphone power for the PINE A64+
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "../direct_map.h"

#include <stdint.h>

namespace pine {
namespace audio {

constexpr uintptr_t kRsb = 0x01f03400;
constexpr uint32_t kRsbStart = 1u << 7;
constexpr uint32_t kRsbDone = 1u;
constexpr uint32_t kRsbError = 6u;
constexpr uint32_t kPmicRuntimeAddress = 0x2du << 16;

inline volatile uint32_t& reg(uintptr_t address) {
    return *reinterpret_cast<volatile uint32_t*>(aarch64::kDirectBase + address);
}

inline bool rsb_wait() {
    for (unsigned poll = 0; poll < 100000u; ++poll) {
        const uint32_t status = reg(kRsb + 0x0c);
        if (!(status & (kRsbDone | kRsbError))) continue;
        reg(kRsb + 0x0c) = status;
        return (status & (kRsbDone | kRsbError)) == kRsbDone;
    }
    return false;
}

inline bool rsb_transfer(uint32_t command, uint32_t device) {
    reg(kRsb + 0x0c) = kRsbDone | kRsbError;
    reg(kRsb + 0x30) = device;
    reg(kRsb + 0x2c) = command;
    reg(kRsb) = reg(kRsb) | kRsbStart;
    return rsb_wait();
}

inline bool restore_pmic_bus() {
    constexpr uintptr_t kAlwaysOnCcu = 0x01f01400, kAlwaysOnGpio = 0x01f02c00;
    constexpr uint32_t kRsbGate = 1u << 3, kRsbReset = 1u;
    reg(kAlwaysOnCcu + 0x28) = reg(kAlwaysOnCcu + 0x28) | kRsbGate | 1u;
    reg(kAlwaysOnCcu + 0xb0) = reg(kAlwaysOnCcu + 0xb0) | kRsbGate;
    reg(kAlwaysOnGpio) = (reg(kAlwaysOnGpio) & ~0xffu) | 0x22u; // PL0/PL1 RSB
    reg(kAlwaysOnGpio + 0x1c) = (reg(kAlwaysOnGpio + 0x1c) & ~0xfu) | 0xau;
    reg(kAlwaysOnGpio + 0x24) = (reg(kAlwaysOnGpio + 0x24) & ~0xfu) | 0x5u;
    reg(kRsb) = kRsbReset;
    unsigned polls = 0;
    while ((reg(kRsb) & kRsbReset) && polls < 100000u) ++polls;
    if (polls == 100000u) return false;
    reg(kRsb + 0x04) = 0x103; // 3 MHz from the 24 MHz oscillator

    // The PMIC may already be in RSB mode after a warm reboot.
    constexpr uint32_t kPmicAddress = kPmicRuntimeAddress | 0x3a3u;
    if (rsb_transfer(0xe8, kPmicAddress)) return true;
    reg(kRsb + 0x0c) = kRsbDone | kRsbError;
    reg(kRsb + 0x28) = 0x807c3e00u;
    return rsb_wait() && rsb_transfer(0xe8, kPmicAddress);
}

inline bool pmic_byte(uint8_t address, uint8_t& data, bool write = false) {
    // A timed-out transfer may still own the address and data registers.
    if (reg(kRsb) & kRsbStart) return false;
    reg(kRsb + 0x10) = address;
    if (write) reg(kRsb + 0x1c) = data;
    if (!rsb_transfer(write ? 0x4eu : 0x8bu, kPmicRuntimeAddress)) return false;
    if (!write) data = static_cast<uint8_t>(reg(kRsb + 0x1c));
    return true;
}

inline bool enable_headphone_supply() {
    // The Pine routes headphone CPVDD through AXP803 ELDO1, fixed at 1.8 V.
    constexpr uint8_t kTypeReg = 0x03, kAxp803 = 0x41, kTypeMask = 0xcf;
    constexpr uint8_t kOutputEnable = 0x12, kEldo1Enable = 1u, kEldo1Voltage = 0x19;
    constexpr uint8_t kVoltageMask = 0x1f, kVoltage1800 = (1800u - 700u) / 50u;
    uint8_t id = 0, enabled = 0, voltage = 0;
    if (!pmic_byte(kTypeReg, id) &&
        (!restore_pmic_bus() || !pmic_byte(kTypeReg, id))) return false;
    if ((id & kTypeMask) != kAxp803 ||
        !pmic_byte(kOutputEnable, enabled) || !pmic_byte(kEldo1Voltage, voltage)) return false;
    if ((voltage & kVoltageMask) != kVoltage1800) {
        voltage = (voltage & ~kVoltageMask) | kVoltage1800;
        if (!pmic_byte(kEldo1Voltage, voltage, true)) return false;
    }
    if (enabled & kEldo1Enable) return true;
    enabled |= kEldo1Enable;
    return pmic_byte(kOutputEnable, enabled, true);
}

enum class Status { disabled, ready, supply_failed, pll_failed };

inline Status enable(uint64_t (*now)(), uint64_t ticks_per_ms) {
    constexpr uintptr_t kCcu = 0x01c20000;
    constexpr uint32_t kEnabled = 1u << 31, kLocked = 1u << 28, kSigmaDelta = 1u << 24;
    if (!enable_headphone_supply()) return Status::supply_failed;

    // PLL_AUDIO at 24.576 MHz for the 48 kHz sample-rate family.
    reg(kCcu + 0x284) = 0xc000ac02u;
    reg(kCcu + 0x008) = kEnabled | kSigmaDelta | (13u << 8) | 13u;
    const uint64_t start = now();
    while (!(reg(kCcu + 0x008) & kLocked)) {
        if (now() - start >= ticks_per_ms * 10u) return Status::pll_failed;
    }

    reg(kCcu + 0x060) = reg(kCcu + 0x060) | (1u << 6); // AHB DMA gate
    reg(kCcu + 0x2c0) = reg(kCcu + 0x2c0) | (1u << 6); // AHB DMA reset release
    reg(kCcu + 0x068) = reg(kCcu + 0x068) | 1u;        // APB codec gate
    reg(kCcu + 0x2d0) = reg(kCcu + 0x2d0) | 1u;        // APB codec reset release
    reg(kCcu + 0x140) = reg(kCcu + 0x140) | kEnabled;   // Codec digital module clock
    asm volatile("dsb sy" ::: "memory");
    return Status::ready;
}

} // namespace audio
} // namespace pine
