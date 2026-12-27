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
// across ACPI S3/S4 suspend/resume for up to 128 discovered devices across all 256 PCI buses.
struct PciSuspendState {
    static constexpr uint32_t kMaxDevs = 128u;
    struct Entry {
        uint8_t  bus, slot, func, cls;
        uint32_t id;
        uint16_t cmd;
        uint8_t  pm_cap, pad;
        uint32_t cl_lat;
        uint32_t regs[9]; // 0x10..0x30 (BAR0..5 or bridge windows)
        uint32_t int_line;
    };
    Entry    devs[kMaxDevs]{};
    uint32_t count = 0;

    template <typename PciRead32, typename Fn>
    static void for_each_pci_func(PciRead32 rd, Fn&& fn) {
        uint8_t bus_seen[32]{};
        auto mark_bus = [&](uint8_t b) { bus_seen[b >> 3] |= static_cast<uint8_t>(1u << (b & 7u)); };
        auto has_bus = [&](uint8_t b) { return (bus_seen[b >> 3] & (1u << (b & 7u))) != 0u; };
        mark_bus(0);
        // Probe bus 0 plus secondary root buses (slot 0 func 0 present) and all bridge-reachable buses.
        for (uint32_t b = 1u; b < 256u; ++b) {
            const uint32_t id0 = rd(static_cast<uint8_t>(b), 0, 0, 0x00);
            if ((id0 & 0xFFFFu) != 0xFFFFu && (id0 & 0xFFFFu) != 0x0000u) mark_bus(static_cast<uint8_t>(b));
        }
        bool progress = true;
        while (progress) {
            progress = false;
            for (uint32_t b = 0; b < 256u; ++b) {
                if (!has_bus(static_cast<uint8_t>(b))) continue;
                for (uint8_t slot = 0; slot < 32u; ++slot) {
                    const uint32_t id0 = rd(static_cast<uint8_t>(b), slot, 0, 0x00);
                    if ((id0 & 0xFFFFu) == 0xFFFFu || (id0 & 0xFFFFu) == 0x0000u) continue;
                    const uint32_t hdr0 = rd(static_cast<uint8_t>(b), slot, 0, 0x0C);
                    const uint8_t mf = ((hdr0 >> 16) & 0x80u) ? 8u : 1u;
                    for (uint8_t func = 0; func < mf; ++func) {
                        const uint32_t id = func == 0 ? id0 : rd(static_cast<uint8_t>(b), slot, func, 0x00);
                        if ((id & 0xFFFFu) == 0xFFFFu || (id & 0xFFFFu) == 0x0000u) continue;
                        const uint8_t ht = static_cast<uint8_t>((rd(static_cast<uint8_t>(b), slot, func, 0x0C) >> 16) & 0x7Fu);
                        if (ht == 1u || ht == 2u) {
                            const uint32_t buses = rd(static_cast<uint8_t>(b), slot, func, 0x18);
                            const uint8_t sec = static_cast<uint8_t>((buses >> 8) & 0xFFu);
                            const uint8_t sub = static_cast<uint8_t>((buses >> 16) & 0xFFu);
                            if (sec != 0u && sec <= sub) {
                                for (uint32_t nb = sec; nb <= sub; ++nb) {
                                    if (!has_bus(static_cast<uint8_t>(nb))) {
                                        mark_bus(static_cast<uint8_t>(nb));
                                        progress = true;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        for (uint32_t b = 0; b < 256u; ++b) {
            if (!has_bus(static_cast<uint8_t>(b))) continue;
            for (uint8_t slot = 0; slot < 32u; ++slot) {
                const uint32_t id0 = rd(static_cast<uint8_t>(b), slot, 0, 0x00);
                if ((id0 & 0xFFFFu) == 0xFFFFu || (id0 & 0xFFFFu) == 0x0000u) continue;
                const uint32_t hdr0 = rd(static_cast<uint8_t>(b), slot, 0, 0x0C);
                const uint8_t mf = ((hdr0 >> 16) & 0x80u) ? 8u : 1u;
                for (uint8_t func = 0; func < mf; ++func) {
                    const uint32_t id = func == 0 ? id0 : rd(static_cast<uint8_t>(b), slot, func, 0x00);
                    if ((id & 0xFFFFu) == 0xFFFFu || (id & 0xFFFFu) == 0x0000u) continue;
                    if (!fn(static_cast<uint8_t>(b), slot, func, id)) return;
                }
            }
        }
    }

    template <typename PciRead32>
    static uint8_t find_pm_cap(PciRead32 rd, uint8_t bus, uint8_t slot, uint8_t func) {
        if ((rd(bus, slot, func, 0x04) & (1u << 20)) == 0u) return 0u;
        uint8_t cp = static_cast<uint8_t>(rd(bus, slot, func, 0x34) & 0xFCu);
        for (uint32_t hops = 0; cp >= 0x40u && hops < 48u; ++hops) {
            const uint32_t w = rd(bus, slot, func, cp);
            if ((w & 0xFFu) == 0x01u) return cp;
            cp = static_cast<uint8_t>((w >> 8) & 0xFCu);
        }
        return 0u;
    }

    template <typename PciRead32>
    void save(PciRead32 rd) {
        count = 0;
        for_each_pci_func(rd, [&](uint8_t bus, uint8_t slot, uint8_t func, uint32_t id) -> bool {
            if (count >= kMaxDevs) return false;
            Entry& e = devs[count++];
            e.bus = bus;
            e.slot = slot;
            e.func = func;
            e.cls = static_cast<uint8_t>(rd(bus, slot, func, 0x08) >> 24);
            e.id = id;
            e.cmd = static_cast<uint16_t>(rd(bus, slot, func, 0x04) & 0xFFFFu);
            e.pm_cap = find_pm_cap(rd, bus, slot, func);
            e.pad = 0;
            e.cl_lat = rd(bus, slot, func, 0x0C);
            for (uint32_t r = 0; r < 9u; ++r) {
                e.regs[r] = rd(bus, slot, func, static_cast<uint16_t>(0x10u + r * 4u));
            }
            e.int_line = rd(bus, slot, func, 0x3C);
            return true;
        });
    }

    template <typename PciRead32, typename PciWrite32, typename PciWrite16>
    void restore(PciRead32 rd, PciWrite32 wr32, PciWrite16 wr16) const {
        auto restore_one = [&](const Entry& e) {
            if (rd(e.bus, e.slot, e.func, 0x00) != e.id) return;
            // Wake device from D1/D2/D3hot into D0 before restoring BARs (D3hot ignores BAR writes).
            if (e.pm_cap >= 0x40u) {
                const uint16_t pmcsr_reg = static_cast<uint16_t>(e.pm_cap + 4u);
                const uint32_t pmcsr = rd(e.bus, e.slot, e.func, pmcsr_reg);
                if (pmcsr != 0xFFFFFFFFu && (pmcsr & 0x3u) != 0u) {
                    wr32(e.bus, e.slot, e.func, pmcsr_reg, (pmcsr & ~0x03u) | 0x8000u);
                    for (uint32_t spin = 0; spin < 200000u; ++spin) asm volatile("pause" ::: "memory");
                }
            }
            wr16(e.bus, e.slot, e.func, 0x04, static_cast<uint16_t>(e.cmd & ~0x07u)); // disable decode while writing BARs
            wr32(e.bus, e.slot, e.func, 0x0C, e.cl_lat);
            for (uint32_t r = 0; r < 9u; ++r) {
                wr32(e.bus, e.slot, e.func, static_cast<uint16_t>(0x10u + r * 4u), e.regs[r]);
            }
            wr32(e.bus, e.slot, e.func, 0x3C, e.int_line);
            wr16(e.bus, e.slot, e.func, 0x04, e.cmd);
        };
        // Restore PCI bridges first so downstream buses decode before restoring endpoint BARs.
        for (uint32_t i = 0; i < count; ++i) if (devs[i].cls == 0x06u) restore_one(devs[i]);
        for (uint32_t i = 0; i < count; ++i) if (devs[i].cls != 0x06u) restore_one(devs[i]);
    }
};

// Clears Bus Master Enable on every non-bridge PCI function across all 256 buses before S4 RAM restore.
template <typename PciRead32, typename PciWrite16>
inline void pci_stop_dma_all(PciRead32 rd, PciWrite16 wr16) {
    PciSuspendState::for_each_pci_func(rd, [&](uint8_t bus, uint8_t slot, uint8_t func, uint32_t) -> bool {
        const uint32_t cls = rd(bus, slot, func, 0x08);
        if (((cls >> 24) & 0xFFu) == 0x06u) return true; // never disable bridges
        const uint32_t cmd = rd(bus, slot, func, 0x04) & 0xFFFFu;
        if ((cmd & 0x04u) != 0u) wr16(bus, slot, func, 0x04, static_cast<uint16_t>(cmd & ~0x04u));
        return true;
    });
}

} // namespace hal::x86
