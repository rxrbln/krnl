// Host test helper: Intel driver claims by PCI device ID
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once
#include <stddef.h>
#include <stdint.h>
namespace abi { struct IoRing; struct PciDevInfo; }
namespace fb {
struct FbDev;
using Probe = FbDev* (*)(abi::IoRing&, const abi::PciDevInfo&);
struct IntelEntry {
    uint16_t device;
    Probe probe;
};
size_t intel_table(IntelEntry* out, size_t max);
Probe intel_dispatch(uint16_t device); // probe.cc intel_probe_for()
Probe nvidia_dispatch();
uint32_t wc_mask(uint16_t vendor, uint16_t device, Probe probe); // map_and_probe()'s write-combining BARs
} // namespace fb
