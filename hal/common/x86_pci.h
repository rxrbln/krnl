// PCI of x86 and x86_64: INTx bridge swizzling, ACPI _PRT IRQ routing and stopping of bus masters
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hal/hal.h"
#include "acpi.h"

namespace hal::x86 {

template <typename PciRead32, typename IrqOfLine>
inline uint32_t pci_route_irq_acpi(const hal::AcpiInfo& acpi, PciRead32 pci_r32, IrqOfLine irq_of_line,
                                   uint8_t bus, uint8_t slot, uint8_t pin, uint8_t legacy_irq) {
    uint8_t cur_bus = bus;
    uint8_t cur_slot = slot;
    uint8_t cur_pin = pin;
    // Swizzle INTx across PCI-to-PCI / PCIe bridges up to bus 0 before consulting ACPI _PRT.
    for (int hops = 0; cur_bus > 0u && cur_pin >= 1u && cur_pin <= 4u && hops < 4; ++hops) {
        bool found = false;
        for (uint8_t pb = 0; pb < cur_bus && !found; ++pb) {
            for (uint8_t ps = 0; ps < 32u && !found; ++ps) {
                const uint32_t id0 = pci_r32(pb, ps, 0, 0x00);
                if ((id0 & 0xFFFFu) == 0xFFFFu || (id0 & 0xFFFFu) == 0x0000u) continue;
                const uint8_t hdr0 = static_cast<uint8_t>((pci_r32(pb, ps, 0, 0x0C) >> 16) & 0xFFu);
                const uint8_t mf = ((hdr0 & 0x80u) != 0) ? 8u : 1u;
                for (uint8_t pf = 0; pf < mf; ++pf) {
                    const uint32_t id = (pf == 0) ? id0 : pci_r32(pb, ps, pf, 0x00);
                    if ((id & 0xFFFFu) == 0xFFFFu || (id & 0xFFFFu) == 0x0000u) continue;
                    const uint8_t ht = static_cast<uint8_t>((pci_r32(pb, ps, pf, 0x0C) >> 16) & 0x7Fu);
                    if (ht != 1u) continue;
                    const uint32_t bus_reg = pci_r32(pb, ps, pf, 0x18);
                    const uint8_t sec_bus = static_cast<uint8_t>((bus_reg >> 8) & 0xFFu);
                    if (sec_bus == cur_bus) {
                        cur_pin = static_cast<uint8_t>(((cur_pin - 1u + cur_slot) & 3u) + 1u);
                        cur_bus = pb;
                        cur_slot = ps;
                        found = true;
                        break;
                    }
                }
            }
        }
        if (!found) break;
    }
    if (cur_bus == 0u) {
        uint32_t gsi = 0;
        if (hal::acpi_lookup_pci_gsi(acpi, cur_slot, cur_pin, &gsi)) {
            if (const hal::IrqId irq = irq_of_line(gsi)) return irq;
        }
    }
    return legacy_irq;
}

// Stops the DMA of all devices, stopped(at) gets bus << 8 | slot << 3 | func of each. Bridges, interrupt controllers
// and displays stay as they are. Devices found, or -1 if one goes on.
template <typename PciRead32, typename PciWrite32, typename Stopped>
inline int32_t pci_stop_masters(PciRead32 rd, PciWrite32 wr, Stopped stopped) {
    constexpr uint32_t kBusMaster = 1u << 2;
    int32_t found = 0;
    for (uint32_t at = 0; at < 0x10000u; ++at) {
        const uint8_t bus = static_cast<uint8_t>(at >> 8), slot = (at >> 3) & 31u, func = at & 7u;
        const bool there = (rd(bus, slot, func, 0x00) & 0xFFFFu) != 0xFFFFu;
        const uint32_t header = there ? rd(bus, slot, func, 0x0C) >> 16 & 0xFFu : 0u;
        if (there) {
            ++found;
            const uint32_t cls = rd(bus, slot, func, 0x08) >> 16, cmd = rd(bus, slot, func, 0x04) & 0xFFFFu;
            if ((header & 0x7Fu) == 0 && cls >> 8 != 0x03u && cls >> 8 != 0x06u && cls != 0x0800u && (cmd & kBusMaster)) {
                wr(bus, slot, func, 0x04, cmd & ~kBusMaster);
                if (rd(bus, slot, func, 0x04) & kBusMaster) return -1;
                stopped(at);
            }
        }
        if (func == 0 && !(header & 0x80u)) at += 7u;
    }
    return found;
}

// Saves and restores standard PCI configuration headers (BARs, bridge windows, IRQ line, Command)
// across ACPI S3 suspend/resume for up to 64 discovered devices.
struct PciSuspendState {
    static constexpr uint32_t kMaxDevs = 64u;
    struct Entry {
        uint8_t  bus, slot, func, pad;
        uint32_t id;
        uint16_t cmd;
        uint16_t pad2;
        uint32_t cl_lat;
        uint32_t regs[9]; // 0x10..0x30 (BAR0..5 or bridge windows)
        uint32_t int_line;
    };
    Entry    devs[kMaxDevs]{};
    uint32_t count = 0;

    template <typename PciRead32>
    void save(PciRead32 rd) {
        count = 0;
        for (uint32_t bus = 0; bus < 8u && count < kMaxDevs; ++bus) {
            for (uint32_t slot = 0; slot < 32u && count < kMaxDevs; ++slot) {
                const uint32_t id0 = rd(static_cast<uint8_t>(bus), static_cast<uint8_t>(slot), 0, 0x00);
                if ((id0 & 0xFFFFu) == 0xFFFFu || (id0 & 0xFFFFu) == 0x0000u) continue;
                const uint32_t hdr0 = rd(static_cast<uint8_t>(bus), static_cast<uint8_t>(slot), 0, 0x0C);
                const uint8_t mf = ((hdr0 >> 16) & 0x80u) ? 8u : 1u;
                for (uint8_t func = 0; func < mf && count < kMaxDevs; ++func) {
                    const uint32_t id = func == 0 ? id0 : rd(static_cast<uint8_t>(bus), static_cast<uint8_t>(slot), func, 0x00);
                    if ((id & 0xFFFFu) == 0xFFFFu || (id & 0xFFFFu) == 0x0000u) continue;
                    Entry& e = devs[count++];
                    e.bus = static_cast<uint8_t>(bus);
                    e.slot = static_cast<uint8_t>(slot);
                    e.func = func;
                    e.id = id;
                    e.cmd = static_cast<uint16_t>(rd(e.bus, e.slot, e.func, 0x04) & 0xFFFFu);
                    e.cl_lat = rd(e.bus, e.slot, e.func, 0x0C);
                    for (uint32_t r = 0; r < 9u; ++r) {
                        e.regs[r] = rd(e.bus, e.slot, e.func, static_cast<uint16_t>(0x10u + r * 4u));
                    }
                    e.int_line = rd(e.bus, e.slot, e.func, 0x3C);
                }
            }
        }
    }

    template <typename PciRead32, typename PciWrite32, typename PciWrite16>
    void restore(PciRead32 rd, PciWrite32 wr32, PciWrite16 wr16) const {
        for (uint32_t i = 0; i < count; ++i) {
            const Entry& e = devs[i];
            if (rd(e.bus, e.slot, e.func, 0x00) != e.id) continue;
            wr16(e.bus, e.slot, e.func, 0x04, static_cast<uint16_t>(e.cmd & ~0x07u)); // disable decode while writing BARs
            wr32(e.bus, e.slot, e.func, 0x0C, e.cl_lat);
            for (uint32_t r = 0; r < 9u; ++r) {
                wr32(e.bus, e.slot, e.func, static_cast<uint16_t>(0x10u + r * 4u), e.regs[r]);
            }
            wr32(e.bus, e.slot, e.func, 0x3C, e.int_line);
            wr16(e.bus, e.slot, e.func, 0x04, e.cmd);
        }
    }
};

} // namespace hal::x86
