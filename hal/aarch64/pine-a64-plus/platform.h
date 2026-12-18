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

    void discover(const hal::fdt::FdtView& fdt, bool fel, bool audio) {
        fdt.walk([&](const hal::fdt::Node& node) {
            if (!node.is_okay() || count == sizeof(devices) / sizeof(devices[0])) return;
            uint32_t kind = 0;
            if (node.has_compatible("allwinner,sun50i-a64-ehci")) kind = abi::kPlatformEhci;
            else if (node.has_compatible("allwinner,sun50i-a64-ohci")) kind = abi::kPlatformOhci;
            else if (node.has_compatible("allwinner,sun50i-a64-emac")) kind = abi::kPlatformSun8iEmac;
            else if (node.has_compatible("allwinner,sun50i-a64-mmc")) kind = abi::kPlatformSunxiMmc;
            else if (audio && node.has_compatible("allwinner,sun50i-a64-codec-i2s")) kind = abi::kPlatformA64AudioDai;
            else if (audio && node.has_compatible("allwinner,sun50i-a64-codec")) kind = abi::kPlatformA64AudioDigital;
            else if (audio && node.has_compatible("allwinner,sun50i-a64-codec-analog")) kind = abi::kPlatformA64AudioAnalog;
            else if (audio && node.has_compatible("allwinner,sun50i-a64-dma")) kind = abi::kPlatformA64AudioDma;
            else return;
            uint64_t base = 0, size = 0;
            uint32_t irq = 0;
            if (!node.get_reg(0, base, size) || !base || !size || size > 0x10000) return;
            // Only MMC0 is the microSD socket. MMC1 is wired to the SDIO Wi-Fi header.
            if (kind == abi::kPlatformSunxiMmc && (base != 0x01c0f000 || size != 0x1000)) return;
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

    void enable() {
        constexpr uintptr_t kCcu = 0x01c20000;
        uint32_t usb = 0;
        bool ethernet = false;
        for (uint32_t i = 0; i < count; ++i) {
            auto& dev = devices[i];
            if (dev.kind == abi::kPlatformSunxiMmc) {
                // Keep the card supply on. PF0..PF5 are the six MMC0 signals.
                constexpr uintptr_t pf = 0x01c20800 + 5 * 0x24;
                // PF6 is the socket's active-low card detect switch. Input
                // with pull-up, independent of the six bus signals.
                update(pf, 0x0fffffff, 0x00222222);
                update(pf + 0x14, 0xfff, 0xaaa); // 30 mA
                update(pf + 0x1c, 0x3fff, 0x1555);
                dev.media_present = [] {
                    return !(*reinterpret_cast<volatile uint32_t*>(pf + 0x10) & (1u << 6));
                };
                constexpr uint32_t mmc0 = 1u << 8;
                update(kCcu + 0x2c0, mmc0, 0);
                update(kCcu + 0x060, 0, mmc0);
                // A64 MMC clocks have a fixed /2 after the mux and divider.
                // Use PLL_PERIPH0_2X / 12 only if firmware left it locked at
                // 1.2 GHz. Never retune a shared PLL. OSC24M / 2 is safe too.
                const uint32_t pll = *reinterpret_cast<volatile uint32_t*>(kCcu + 0x028);
                const uint32_t n = ((pll >> 8) & 31u) + 1, k = ((pll >> 4) & 3u) + 1;
                constexpr uint32_t enabled = 1u << 31, locked = 1u << 28;
                const bool fast = (pll & (enabled | locked)) == (enabled | locked) && n * k == 50;
                update(kCcu + 0x088, ~0u, enabled | (fast ? (1u << 24) | 11u : 0u));
                dev.clock_khz = fast ? 50000 : 12000;
                asm volatile("dsb sy" ::: "memory");
                update(kCcu + 0x2c0, 0, mmc0);
            }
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
