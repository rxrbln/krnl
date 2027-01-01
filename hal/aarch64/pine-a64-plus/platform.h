// Platform device discovery and clocks for the PINE A64+
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "../direct_map.h"

#include "abi/platform.h"
#include "../../common/fdt_platform.h"
#include "hal/fdt.h"
#include "hal/hal.h"

namespace pine {

struct Platform {
    hal::PlatformDevice devices[16]{}; // USB, Ethernet, audio, Mali, DE2, MMC and I2C
    uint32_t count = 0;

    // Mixer registers are relative to the DE2 bus. Expose just the global,
    // blender and first two channel pages. No modesetting or clock control.
    bool hdmi_mixer(const hal::fdt::FdtView& fdt) {
        uint32_t parent = 0, mixer_node = 0;
        uint64_t mixer = 0;
        fdt.walk([&](const hal::fdt::Node& node) {
            if (node.depth <= parent) parent = 0;
            if (!node.is_okay()) return;
            uint64_t base = 0, size = 0, child = 0, bus = 0, span = 0;
            if (node.has_compatible("allwinner,sun50i-a64-de2") && node.get_reg(0, base, size) &&
                base == 0x01000000 && size == 0x400000 && node.get_range(0, child, bus, span) &&
                !child && bus == base && span == size) parent = node.depth;
            if (parent && node.depth == parent + 1 && node.has_compatible("allwinner,sun50i-a64-de2-mixer-1") &&
                node.get_reg(0, base, size) && base == 0x200000 && size == 0x100000)
                mixer = 0x01000000 + base, mixer_node = node.offset + 1u;
        });
        if (!mixer || count == sizeof(devices) / sizeof(devices[0])) return false;
        devices[count] = {mixer, 0x4000, 0, abi::kPlatformA64De2Mixer1};
        devices[count++].fdt_node = mixer_node;
        return true;
    }

    void discover(const hal::fdt::FdtView& fdt, bool fel, bool audio, bool mali) {
        size_t cnt = count;
        (void)hal::fdt::discover_platform_devices(
            fdt, devices, sizeof(devices) / sizeof(devices[0]), cnt,
            [&](const hal::fdt::Node& node, hal::PlatformDevice& dev) {
                if (dev.size == 0 || dev.size > 0x10000u) return false;
                if (dev.kind == abi::kPlatformSunxiDe2) return false; // Handled via hdmi_mixer()
                if (!audio && (dev.kind == abi::kPlatformA64AudioDai || dev.kind == abi::kPlatformA64AudioDigital ||
                               dev.kind == abi::kPlatformA64AudioAnalog || dev.kind == abi::kPlatformA64AudioDma))
                    return false;
                if (dev.kind == abi::kPlatformMali400 && (!mali || !node.has_compatible("allwinner,sun50i-a64-mali")))
                    return false;
                // Only MMC0 is the microSD socket. MMC1 is wired to the SDIO Wi-Fi header.
                if (dev.kind == abi::kPlatformSunxiMmc && (dev.phys != 0x01c0f000u || dev.size != 0x1000u)) return false;
                if (!dev.irq && dev.kind != abi::kPlatformA64AudioAnalog) return false;
                // The upper port may still be attached to the USB host that booted us.
                if (fel && (dev.phys == 0x01c1a000u || dev.phys == 0x01c1a400u)) return false;
                return true;
            });
        count = static_cast<uint32_t>(cnt);
    }

    static void update(uintptr_t addr, uint32_t clear, uint32_t set) {
        auto* reg = reinterpret_cast<volatile uint32_t*>(aarch64::kDirectBase + addr);
        *reg = (*reg & ~clear) | set;
    }

    static void phy_value(unsigned index, uint8_t address, uint8_t value, unsigned bits) {
        auto* phy = reinterpret_cast<volatile uint32_t*>(aarch64::kDirectBase + 0x01c19410);
        auto* low = reinterpret_cast<volatile uint8_t*>(aarch64::kDirectBase + 0x01c19410);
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
                    return !(*reinterpret_cast<volatile uint32_t*>(aarch64::kDirectBase + pf + 0x10) & (1u << 6));
                };
                constexpr uint32_t mmc0 = 1u << 8;
                update(kCcu + 0x2c0, mmc0, 0);
                update(kCcu + 0x060, 0, mmc0);
                // A64 MMC clocks have a fixed /2 after the mux and divider.
                // Use PLL_PERIPH0_2X / 12 only if firmware left it locked at
                // 1.2 GHz. Never retune a shared PLL. OSC24M / 2 is safe too.
                const uint32_t pll = *reinterpret_cast<volatile uint32_t*>(aarch64::kDirectBase + kCcu + 0x028);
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

    // A64 VE has its own PLL, SRAM bank and DRAM port. Do not expose
    // its registers until the module clock is stable and reset released.
    void enable_video(const hal::fdt::FdtView& fdt, uint64_t (*now)(), uint64_t ticks_per_ms,
                      uintptr_t direct_base) {
        constexpr uintptr_t ccu = 0x01c20000, sys = 0x01c00000, ve = 0x01c0e000;
        if (count == sizeof(devices) / sizeof(devices[0])) return;
        uint32_t offset = 0, irq = 0;
        fdt.walk([&](const hal::fdt::Node& n) {
            uint64_t base = 0, bytes = 0;
            if (n.is_okay() && n.has_compatible("allwinner,sun50i-a64-video-engine") &&
                n.get_reg_phys(0, base, bytes) && base == ve && bytes == 0x1000 &&
                n.first_irq(irq)) offset = n.offset + 1;
        });
        if (!offset || !irq) return;
        constexpr uint32_t enable = 1u << 31, lock = 1u << 28;
        update(ccu + 0x2c4, 1, 0);
        update(ccu + 0x13c, enable, 0);
        // PLL_VE integer mode, 24 MHz * 67 / 4 = 402 MHz.
        update(ccu + 0x018, ~0u, enable | (1u << 24) | (66u << 8) | 3u);
        const auto start = now();
        while (!(*reinterpret_cast<volatile uint32_t*>(direct_base + ccu + 0x018) & lock)) {
            if (now() - start >= 10 * ticks_per_ms) {
                update(ccu + 0x018, enable, 0);
                return;
            }
        }
        update(sys, 0, 0x7fffffffu); // SRAM C1 to VE, leave DE2's SRAM C alone.
        update(ccu + 0x064, 0, 1); // AHB1
        update(ccu + 0x100, 0, 1); // DRAM
        update(ccu + 0x13c, 7u << 16, enable);
        asm volatile("dsb sy" ::: "memory");
        update(ccu + 0x2c4, 0, 1);
        asm volatile("dsb sy" ::: "memory");
        auto& dev = devices[count++];
        dev = {ve, 0x1000, irq, abi::kPlatformA64Ve};
        dev.clock_khz = 402000;
        // Only give the VE driver the VI scaler and CSC pages belonging
        // to a mixer that passed our HDMI device tree checks. The mixer
        // itself is mapped independently by the boot framebuffer driver.
        static constexpr hal::PlatformRegion vi[] = {
            {0x01220000, 0x1000, hal::kMapDevice},
            {0x012a0000, 0x1000, hal::kMapDevice},
        };
        for (unsigned i = 0; i < count; ++i) {
            if (devices[i].kind != abi::kPlatformA64De2Mixer1) continue;
            dev.regions = vi;
            dev.region_count = 2;
            return;
        }
        dev.fdt_node = offset;
    }
};

} // namespace pine
