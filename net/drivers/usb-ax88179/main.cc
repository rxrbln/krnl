// Standalone ASIX AX88179 USB Ethernet driver server
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nic_server.h"
#include "drivers/usb-net.h"

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    net::run_usb_nic_server(ring, &net::kUsbAx88179);
}
