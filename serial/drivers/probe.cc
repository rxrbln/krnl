// Serial port discovery: the console the kernel reports, and the further ports of its bus
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/platform.h"
#include "common/pci_client.h"
#include "drivers/serial_drv.h"
#include "hw/uart16550.h"

namespace serial {
namespace {

SerialDev* probe_console(abi::IoRing& ring, const abi::ConsoleDevInfo& c) {
    const auto base = static_cast<uintptr_t>(c.mmio_va);
    switch (c.kind) {
    case abi::kConsole16550Mmio:      return probe_ns16550_mmio(base, c.irq, {});
    case abi::kConsole16550Stride256: return probe_ns16550_mmio(base, c.irq, {.shift = 8, .rx_irq = false});
    case abi::kConsole16550Stride8:   return probe_ns16550_mmio(base, c.irq, {.shift = 3, .fifo = false});
    case abi::kConsoleDwApbMmio:      return probe_ns16550_mmio(base, c.irq, {.shift = 2, .wide = true});
    // bit 4 of the FIFO control register is the unit enable of the Ingenic UART
    case abi::kConsoleIngenicMmio:    return probe_ns16550_mmio(base, c.irq, {.shift = 2, .wide = true, .burst = false, .fcr_keep = 0x10});
    case abi::kConsoleBcmAuxMmio:     return probe_ns16550_mmio(base, c.irq, {.shift = 2, .wide = true, .burst = false, .ier_keep = 0x04});
    case abi::kConsoleCom1Io:         return probe_ns16550_io(c.io_port, c.irq);
    case abi::kConsolePl011Mmio:      return probe_arm_pl011(base, c.irq);
    case abi::kConsoleEsccMmio:       return probe_zilog_z8530(base, c.irq, 0x20, 0x30);
    case abi::kConsoleZ8530Sun4m:     return probe_zilog_z8530(base, c.irq, 4, 6);
    case abi::kConsoleZ8530Stride2:   return probe_zilog_z8530(base, c.irq, 0, 2);
    case abi::kConsoleZ8530Stride4:   return probe_zilog_z8530(base, c.irq, 0, 4);
    case abi::kConsoleAppleS5lMmio:   return probe_apple_s5l(base, c.irq);
    case abi::kConsoleBfinUart:       return probe_bfin_uart(base, c.irq);
    case abi::kConsoleHvTerm:         return probe_hv_term(ring);
    default:                          return nullptr;
    }
}

} // namespace

bool probe_ports(abi::IoRing& ring, const abi::ConsoleDevInfo& console, usr::Vec<SerialDev*>& ports) {
    if (!ports.push(probe_console(ring, console))) return false;
    // A PC has up to four ports at fixed addresses; each keeps its number whichever is the console.
    if (console.kind == abi::kConsoleCom1Io) {
        for (uint32_t i = 1; i < kNs16550PcPorts; ++i) {
            SerialDev* dev = ns16550_pc_port(i) == console.io_port ? nullptr : probe_ns16550_pc(i);
            if (!ports.push(dev)) return false;
        }
        while (ports.size() > 1u && !ports[ports.size() - 1u]) (void)ports.resize(ports.size() - 1u);
    }
    bool ok = true;
    usr::for_each_platform_dev(ring, [&](uint32_t, const abi::PlatformDevInfo& p) {
        if (p.mmio_size < hw::kUartRegs) return true;
        const auto shift = static_cast<uint8_t>(__builtin_ctz(p.mmio_size / hw::kUartRegs));
        return ok = ports.push(probe_ns16550_mmio(static_cast<uintptr_t>(p.mmio_va), p.irq, {.shift = shift, .clock_hz = p.clock_hz}, true));
    }, abi::kPlatform16550, UINT32_MAX);
    return ok;
}

} // namespace serial
