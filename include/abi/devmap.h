// Guard of the kDevMap op_flags numbers: every op of the ABI headers in one list, each number once
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/acpi.h"
#include "abi/hwreg.h"
#include "abi/pci.h"
#include "abi/platform.h"

namespace abi::devmap {

// A new kDevMap op goes into this list; a number taken twice then fails the build
inline constexpr uint32_t kOps[] = {
    0, 1, 2, 3, 4, 5, 6, // numbered ops of kern handle_dev_map: console, virtio blk/net, PCI handle and config, ...
    kDevMapCpuReg, kDevMapSideband, kDevMapPciCfgWrite, kDevMapEhciHandoff, kDevMapPciIntx, kDevMapPhys,
    kDevMapCpuRegWrite, kDevMapPciRoutes, kDevMapPciDmaKeep, kDevMapPciDmaOn, kDevMapPlatform, kDevMapMediaPresent,
    kDevMapScanout, kDevMapPciUsbScan, kDevMapDtProp, kDevMapDtPhandle, kDevMapGpuTlbi, kDevMapPlatformRegion,
    kDevMapSmbusPm, kDevMapPlatformCall, kDevMapAgpGart, kDevMapConsolePanel, kDevMapPciPm,
};

constexpr bool unique() {
    for (size_t i = 0; i < sizeof(kOps) / sizeof(kOps[0]); ++i)
        for (size_t j = i + 1; j < sizeof(kOps) / sizeof(kOps[0]); ++j)
            if (kOps[i] == kOps[j]) return false;
    return true;
}
static_assert(unique(), "two kDevMap ops share a number");

} // namespace abi::devmap
