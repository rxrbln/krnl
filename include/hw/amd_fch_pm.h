// SB800 and AMD/Hygon FCH power management registers of the SMBus hosts, for the kernel and the piix4 driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Register use as documented by Linux 7.3 drivers/i2c/busses/i2c-piix4.c: 74-89 port select registers and masks,
// 341-359 base and enable, 388-398 register layout by revision, 443-470 the port select register of each chip,
// 748-768 the port select write; include/linux/platform_data/x86/amd-fch.h:8-9 DECODEEN and SMBUS0SEL.

#pragma once

#include <stdint.h>

namespace hw::fch {

inline constexpr uint16_t kPmIndex = 0xCD6, kPmData = 0xCD7;
inline constexpr uint16_t kImcIndex = 0x3E, kImcData = 0x3F;
inline constexpr uint8_t kPmSelSel = 0x2f; // ATI SB800: bit 0 picks 0x2e over 0x2c for the port select

struct SmbusPm {
    bool     sb800 = false;      // base and enable are in PM registers
    bool     ati = false;
    bool     new_layout = false; // base in DECODEEN 0x00/0x01, else 0x2c/0x2d and the auxiliary host 0x28/0x29
    uint8_t  sel_reg = 0;
    uint8_t  sel_mask = 0;
    uint8_t  sel_shift = 0;
    uint32_t ports = 0;          // ports of the main host
};

// reg2f: PM 0x2f, only read on ATI SB800
inline SmbusPm smbus_pm(uint16_t vendor, uint16_t device, uint8_t rev, uint8_t reg2f) {
    SmbusPm p;
    const bool amd = vendor == 0x1022 || vendor == 0x1d94;
    p.ati = vendor == 0x1002 && device == 0x4385 && rev >= 0x40;
    p.sb800 = p.ati || (amd && (device == 0x780b || device == 0x790b));
    if (!p.sb800) return p;
    p.new_layout = (vendor == 0x1022 && device == 0x780b && rev >= 0x41) || (vendor == 0x1022 && device == 0x790b && rev >= 0x49) ||
                   vendor == 0x1d94;
    const bool kerncz = amd && (device == 0x790b || rev >= 0x1f);
    p.sel_reg = kerncz ? 0x02 : amd ? 0x2e : (reg2f & 1u) ? 0x2e : 0x2c;
    p.sel_mask = kerncz ? 0x18 : 0x06;
    p.sel_shift = kerncz ? 3 : 1;
    p.ports = kerncz ? 2 : 4;
    return p;
}

// New-layout AMD hosts decode the auxiliary controller immediately after the main one.
inline bool amd_aux(const SmbusPm& p, uint16_t vendor) { return p.new_layout && vendor == 0x1022; }

// Register for the SMBus base and enable of the main or the auxiliary host
inline uint8_t smbus_pm_base_reg(const SmbusPm& p, bool aux) { return p.new_layout ? 0x00 : aux ? 0x28 : 0x2c; }

// What a driver may do with PM register reg: false if it may not read it, else the bits it may write in *write_mask
inline bool smbus_pm_access(const SmbusPm& p, uint8_t reg, uint8_t* write_mask) {
    if (!p.sb800) return false;
    const uint8_t base = smbus_pm_base_reg(p, false);
    const bool aux = p.ati && !p.new_layout && (reg == 0x28 || reg == 0x29);
    *write_mask = reg == p.sel_reg ? p.sel_mask : 0;
    return reg == base || reg == base + 1 || aux || reg == p.sel_reg || (p.ati && reg == kPmSelSel);
}

// KERNCZ IMC firmware runs: bit 7 of config 0x40 in the LPC bridge 00:14.3 (coreboot AMD IMC notes)
inline bool imc_active(const SmbusPm& p, uint16_t device, uint32_t lpc_cfg40) { return p.sb800 && device == 0x790b && (lpc_cfg40 & 0x80u) != 0; }

// The driver notifies a running IMC around block transfers through its mailbox; without the mailbox it does none
enum class ImcUse : uint8_t { kNone, kNotify, kNoBlock };
inline ImcUse imc_use(bool active, bool mailbox) { return !active ? ImcUse::kNone : mailbox ? ImcUse::kNotify : ImcUse::kNoBlock; }

} // namespace hw::fch
