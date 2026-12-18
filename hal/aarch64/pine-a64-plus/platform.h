// Platform device discovery and clocks for the PINE A64+
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/platform.h"
#include "hal/fdt.h"
#include "hal/hal.h"

namespace pine {

struct Platform {
    hal::PlatformDevice devices[12]{}; // Four USB, Ethernet, four audio, Mali, DE2 and MMC0
    uint32_t count = 0;

    // Mixer registers are relative to the DE2 bus. Expose just the global,
    // blender and first two channel pages. No modesetting or clock control.
    bool hdmi_mixer(const hal::fdt::FdtView& fdt) {
        uint32_t parent = 0;
        uint64_t mixer = 0;
        fdt.walk([&](const hal::fdt::Node& node) {
            if (node.depth <= parent) parent = 0;
            if (!node.is_okay()) return;
            uint64_t base = 0, size = 0, child = 0, bus = 0, span = 0;
            if (node.has_compatible("allwinner,sun50i-a64-de2") && node.get_reg(0, base, size) &&
                base == 0x01000000 && size == 0x400000 && node.get_range(0, child, bus, span) &&
                !child && bus == base && span == size) parent = node.depth;
            if (parent && node.depth == parent + 1 && node.has_compatible("allwinner,sun50i-a64-de2-mixer-1") &&
                node.get_reg(0, base, size) && base == 0x200000 && size == 0x100000) mixer = 0x01000000 + base;
        });
        if (!mixer || count == sizeof(devices) / sizeof(devices[0])) return false;
        devices[count++] = {mixer, 0x4000, 0, abi::kPlatformA64De2Mixer1};
        return true;
    }

    void discover(const hal::fdt::FdtView& fdt, bool fel, bool audio, bool mali) {
        fdt.walk([&](const hal::fdt::Node& node) {
            if (!node.is_okay() || count == sizeof(devices) / sizeof(devices[0])) return;
            uint32_t kind = 0;
            if (node.has_compatible("allwinner,sun50i-a64-ehci")) kind = abi::kPlatformEhci;
            else if (node.has_compatible("allwinner,sun50i-a64-ohci")) kind = abi::kPlatformOhci;
            else if (node.has_compatible("allwinner,sun50i-a64-emac")) kind = abi::kPlatformSun8iEmac;
            else if (audio && node.has_compatible("allwinner,sun50i-a64-codec-i2s")) kind = abi::kPlatformA64AudioDai;
            else if (audio && node.has_compatible("allwinner,sun50i-a64-codec")) kind = abi::kPlatformA64AudioDigital;
            else if (audio && node.has_compatible("allwinner,sun50i-a64-codec-analog")) kind = abi::kPlatformA64AudioAnalog;
            else if (audio && node.has_compatible("allwinner,sun50i-a64-dma")) kind = abi::kPlatformA64AudioDma;
            else if (mali && node.has_compatible("allwinner,sun50i-a64-mali") &&
                     node.has_compatible("arm,mali-400")) kind = abi::kPlatformMali400;
            else return;
            uint64_t base = 0, size = 0;
            uint32_t irq = 0;
            if (!node.get_reg(0, base, size) || !base || !size || size > 0x10000) return;
            if (!node.first_irq(irq) && kind != abi::kPlatformA64AudioAnalog) return;
            // The upper port may still be attached to the USB host that booted us.
            if (fel && (base == 0x01c1a000 || base == 0x01c1a400)) return;
            auto& dev = devices[count++];
            dev = {base, static_cast<uint32_t>(size), irq, kind};
            if (kind == abi::kPlatformSun8iEmac) {
                uint32_t len = 0;
                const auto* mac = node.prop("local-mac-address", &len);
                if (!mac || len != sizeof(dev.mac)) mac = node.prop("mac-address", &len);
                if (mac && len == sizeof(dev.mac))
                    for (size_t i = 0; i < len; ++i) dev.mac[i] = mac[i];
            }
        });
    }

    static void update(uintptr_t addr, uint32_t clear, uint32_t set) {
        auto* reg = reinterpret_cast<volatile uint32_t*>(addr);
        *reg = (*reg & ~clear) | set;
    }

    static void phy_value(unsigned index, uint8_t address, uint8_t value, unsigned bits) {
        auto* phy = reinterpret_cast<volatile uint32_t*>(0x01c19410);
        auto* low = reinterpret_cast<volatile uint8_t*>(0x01c19410);
        const uint8_t strobe = 1u << (2u * index);
        *phy = 0;
        for (unsigned i = 0; i < bits; ++i) {
            *phy = static_cast<uint32_t>(address + i) << 8;
            const uint8_t data = (value >> i & 1u) << 7;
            *low = data;
            *low = data | strobe;
            *low = data;
        }
    }

    void enable() const {
        constexpr uintptr_t kCcu = 0x01c20000;
        uint32_t usb = 0;
        bool ethernet = false;
        for (uint32_t i = 0; i < count; ++i) {
            const auto& dev = devices[i];
            if (dev.kind == abi::kPlatformSun8iEmac) ethernet = true;
            else if (dev.kind == abi::kPlatformOhci || dev.kind == abi::kPlatformEhci)
                usb |= dev.phys < 0x01c1b000 ? 1u : 2u;
        }
        if (usb) {
            const uint32_t clocks = (usb << 24) | (usb << 28);
            update(kCcu + 0x060, 0, clocks);
            update(kCcu + 0x0cc, 0, (usb << 16) | (usb << 8) | usb);
            update(kCcu + 0x2c0, 0, clocks);
            // Select HCI for PHY0, release both PHYs from SIDDQ and enable AHB bursts.
            if (usb & 1u) update(0x01c19420, 1u, 0);
            for (unsigned i = 0; i < 2u; ++i) {
                if (!(usb & (1u << i))) continue;
                const uintptr_t pmu = 0x01c1a800 + i * 0x1000;
                update(pmu + 0x10, 1u << 1, 0);
                if (!i) phy_value(i, 0x0c, 1, 1); // 45-ohm calibration
                phy_value(i, 0x20, 0x14, 5); // TX magnitude and slew
                phy_value(i, 0x2a, 3, 2);    // Disconnect threshold
                update(pmu, 0, (7u << 8) | 1u);
            }
        }
        if (ethernet) {
            // Keep the PHY power, RGMII pinmux, and delays configured by U-Boot.
            update(kCcu + 0x060, 0, 1u << 17);
            update(kCcu + 0x2c0, 0, 1u << 17);
        }
        asm volatile("dsb sy" ::: "memory");
    }
};

} // namespace pine
