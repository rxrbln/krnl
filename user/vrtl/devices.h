// vrtl: options of the command line, and the devices they add
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "pci.h"
#include "publish.h"
#include "share.h"
#include "virtio_mem.h"
#include "vm.h"

namespace vrtl {

class Console;

// --net, --mac, --dns and --publish
struct NetSpec {
    const char *kind = nullptr, *mac = nullptr, *dns = nullptr; // none without a kind
    usr::Vec<PublishedPort> ports;

    bool parse(const char* option, const char* value); // false if it is another option or a wrong value
    bool is_user() const;
    bool valid() const { return ports.size() == 0 || is_user(); }
};

struct Devices {
    PciBus pci;
    usr::Vec<PciDevice*> all;
    Devices() = default;
    Devices(uint32_t pci_memory, uint8_t first_irq) : pci(pci_memory, first_irq) {}
    ~Devices() {
        for (PciDevice* d : all) delete d;
    }

    // They print why they cannot; a null device has done so.
    bool add(PciDevice* d);
    bool add_common(Vm& vm); // what each guest with a kernel has
    bool add_console(Vm& vm, Console& console);
    bool add_disk(Vm& vm, const char* spec, uint32_t cpus); // FILE or FILE,ro
    bool add_net(Vm& vm, NetSpec& spec, uint32_t cpus);
    VirtioMem* virtio_mem(Vm& vm, uint64_t addr, uint64_t region_size, uint64_t requested_size = 0, uint16_t node_id = 0);
};

// The devices of a guest with a kernel, as the options of the command line ask for them
struct GuestSpec {
    NetSpec net;
    std::vector<ShareSpec> shares, shares_9p;
    std::vector<const char*> disks;
    std::vector<PublishedPort> vsock_ports;
    bool vsock = false, vsock_connect = false, sound = true, virtio_console = false;

    bool parse(const char* option, const char* value); // false if it is another option or a wrong value
    bool add(Vm& vm, Devices& devices, uint32_t cpus); // prints why it cannot
};

} // namespace vrtl
