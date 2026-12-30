// I2C/SMBus host-controller drivers: PCI discovery and controller bring-up for i2c-srv
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/pci.h"
#include "abi/platform.h"
#include "busses/match.h"
#include "busses/smbus_host.h"
#include "../../gpu/core/vec.h"

#ifndef KRNL_VF2_I2C
#define KRNL_VF2_I2C 0
#endif

namespace i2c {

using gpu::Vec;

// Log line sink implemented by the server.
void host_log(const char* line);

// Bounded log line builder.
struct Line {
    char   b[192];
    size_t n = 0;
    Line() { b[0] = '\0'; }
    Line& s(const char* t);
    Line& u(uint64_t v);
    Line& hex(uint64_t v, int digits);
    Line& bdf(const abi::PciDevInfo& p);
    void  log() { host_log(b); }
};

struct PciFn {
    abi::IoRing*     ring = nullptr;
    abi::PciDevInfo  info{};
    uint32_t         bdf = 0;
};

// PCI config space through kDevMap op 4 (owned devices, or kCapSuper); false if refused.
bool pci_cfg_read32(abi::IoRing& ring, uint32_t bdf, uint16_t off, uint32_t* out);
bool pci_cfg_read8(abi::IoRing& ring, uint32_t bdf, uint16_t off, uint8_t* out);
bool pci_cfg_read16(abi::IoRing& ring, uint32_t bdf, uint16_t off, uint16_t* out);
// Owner-only byte write in the device-specific region (kDevMap op 5, offset >= 0x40).
bool pci_cfg_write8(abi::IoRing& ring, uint32_t bdf, uint16_t off, uint8_t v);

// Bring-up: append one adapter per usable bus/port; returns how many were added.
size_t i801_probe(PciFn& fn, Vec<SmbusHost*>& out);
size_t piix4_probe(PciFn& fn, Vec<SmbusHost*>& out);
size_t ali15x3_probe(PciFn& fn, Vec<SmbusHost*>& out);
size_t probe_dw_i2c_pci(PciFn& fn, Vec<SmbusHost*>& out);

// Add the controllers that are not in out yet: those of /dev/pci that devmgr has bound to this task, and those of ACPI.
size_t probe_pci_hosts(abi::IoRing& ring, Vec<SmbusHost*>& out);
size_t probe_acpi_hosts(abi::IoRing& ring, Vec<SmbusHost*>& out);
size_t probe_platform_hosts(abi::IoRing& ring, Vec<SmbusHost*>& out);
size_t probe_bcm_bsc(abi::IoRing& ring, const abi::PlatformDevInfo& dev, Vec<SmbusHost*>& out);
size_t probe_sunxi_twi(abi::IoRing& ring, const abi::PlatformDevInfo& dev, Vec<SmbusHost*>& out);
size_t probe_apple_i2c(abi::IoRing& ring, const abi::PlatformDevInfo& dev, Vec<SmbusHost*>& out);
size_t probe_bfin_twi(abi::IoRing& ring, uint32_t index, const abi::PlatformDevInfo& dev, Vec<SmbusHost*>& out);
#if KRNL_VF2_I2C
size_t probe_dw_i2c(abi::IoRing& ring, const abi::PlatformDevInfo& dev, Vec<SmbusHost*>& out);
#endif

} // namespace i2c
