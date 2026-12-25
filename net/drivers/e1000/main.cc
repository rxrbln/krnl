// Standalone isolated Intel e1000 network driver server
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/modinfo.h"
#include "drivers/nic_server.h"

KRNL_MOD_NAME("e1000-drv");
KRNL_MOD_ROLE("net");
KRNL_MATCH_PCI("8086:100e");
KRNL_MATCH_PCI("8086:10d3");
KRNL_MATCH_PCI("8086:10ea");
KRNL_MATCH_PCI("8086:10c9");
KRNL_MATCH_PCI("8086:150e");
KRNL_MATCH_PCI("8086:155a");
KRNL_MATCH_PCI("8086:100f");
KRNL_MATCH_PCI("8086:1004");

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    net::run_nic_server(ring, net::probe_e1000_pci);
}
