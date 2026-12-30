// The block devices of a machine with flash alone, in place of probe.cc (BLK_DRIVERS=flash)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/pci_client.h"
#include "drivers/blk_drv.h"

namespace blk {

bool probe_blk_all(abi::IoRing& ring, usr::Vec<BlkDev*>* out, size_t, uint32_t, bool scan) {
    if (scan) return !out->empty();
    usr::for_each_platform_dev(ring, [&](uint32_t i, const abi::PlatformDevInfo& dev) {
        BlkDev* const d = dev.kind == abi::kPlatformBusNand ? probe_bus_nand(ring, dev, i) : nullptr;
        return !d || out->push(d);
    }, abi::kPlatformBusNand);
    probe_spi_nor(ring, *out);
    return !out->empty();
}

// No USB disks
bool usb_disks_attach(abi::IoRing&, uint32_t) { return false; }
bool usb_disks_changed() { return false; }
void usb_disks_find(usr::Vec<BlkDev*>*, bool) {}
bool usb_disk_present(const BlkDev*) { return false; }
const uint32_t* usb_disks_event() { return nullptr; }
uint32_t usb_disks_arm() { return 0; }

} // namespace blk
