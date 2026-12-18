// ABI for boot-discovered platform devices
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace abi {

// kDevMap with a boot-discovered device index in aux[0].
inline constexpr uint32_t kDevMapPlatform = 18;
// Read the platform slot switch without mapping the shared GPIO bank. Returns
// 0 or 1, or kErrNotImpl when there is no switch.
inline constexpr uint32_t kDevMapMediaPresent = 19;
enum PlatformDeviceKind : uint32_t {
    kPlatformOhci = 1, kPlatformEhci, kPlatformSun8iEmac,
    kPlatformA64AudioDai, kPlatformA64AudioDigital, kPlatformA64AudioAnalog, kPlatformA64AudioDma,
    kPlatformSunxiMmc = 12,
};

struct PlatformDevInfo {
    uint64_t mmio_va;
    uint32_t mmio_size;
    uint32_t irq;
    uint32_t kind;
    uint8_t mac[6];
    uint8_t reserved[2];
    uint32_t clock_hz; // Module input clock, or zero if unspecified.
};
static_assert(sizeof(PlatformDevInfo) == 32);

} // namespace abi
