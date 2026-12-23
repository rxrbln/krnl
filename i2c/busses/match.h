// SMBus host-controller PCI ID matching, shared by i2c-srv and devmgr
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "busses/i801_ids.h"
#include "busses/piix4_ids.h"

namespace i2c {

inline constexpr uint16_t kPciVendorIntel = 0x8086;
inline constexpr uint16_t kPciVendorAli   = 0x10B9;
inline constexpr uint16_t kPciDeviceAliM7101 = 0x7101;

// Sunrise Point-LP Serial IO I2C can report class 11:80 instead of 0c:80.
inline constexpr bool intel_lpss_i2c(uint16_t vendor, uint16_t device) {
    return vendor == kPciVendorIntel && (device == 0x9d60 || device == 0x9d61);
}

inline bool ali15x3_lookup(uint16_t vendor, uint16_t device) {
    return vendor == kPciVendorAli && device == kPciDeviceAliM7101;
}

inline const i801::Id* i801_lookup(uint16_t vendor, uint16_t device) {
    if (vendor != kPciVendorIntel) return nullptr;
    for (const i801::Id& id : i801::kIds) {
        if (id.device == device) return &id;
    }
    return nullptr;
}

inline const piix4::Id* piix4_lookup(uint16_t vendor, uint16_t device) {
    for (const piix4::Id& id : piix4::kIds) {
        if (id.vendor == vendor && id.device == device) return &id;
    }
    return nullptr;
}

inline bool smbus_supported(uint16_t vendor, uint16_t device) {
    return i801_lookup(vendor, device) || piix4_lookup(vendor, device) || ali15x3_lookup(vendor, device);
}

} // namespace i2c
