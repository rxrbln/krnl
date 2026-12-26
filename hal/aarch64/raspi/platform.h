// Devices of the Raspberry Pi 3, 4 and 5: from the device tree, or the ones QEMU has when it passes none
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/platform.h"
#include "board.h"
#include "bcm2712.h"
#include "../../common/bcm2835_audio.h"
#include "../../common/bcm2835_rng.h"
#include "../../common/fdt_platform.h"
#include "../../common/percpu.h"

namespace raspi {

using hal::fdt::FdtView;
using hal::fdt::Node;

// Reading the registers of a block that the device tree disables, as QEMU does with those it lacks, is a bus error
inline bool in_tree(const FdtView& fdt, const char* compatible) {
    bool found = false;
    fdt.walk([&](const Node& n) { found |= n.is_okay() && n.has_compatible(compatible); });
    return found;
}

inline bool find(const FdtView& fdt, const char* compatible, Node& out) {
    bool found = false;
    fdt.walk([&](const Node& n) {
        if (!found && n.is_okay() && n.has_compatible(compatible)) out = n, found = true;
    });
    return found;
}

// fn(parent, child) for the children of okay nodes with this compatible string
template <class Fn>
inline void for_each_child_of(const FdtView& fdt, const char* parent_compatible, Fn&& fn) {
    fdt.walk([&](const Node& n) {
        Node parent;
        if (n.depth > 1 && n.is_okay() && n.ancestor(n.depth - 1u, parent) && parent.is_okay() && parent.has_compatible(parent_compatible))
            fn(parent, n);
    });
}

struct HalIo {
    uintptr_t direct = 0;
    uint32_t rd(uint64_t pa) const { return r32(direct + pa); }
    void wr(uint64_t pa, uint32_t v) const { w32(direct + pa, v); }
    void wait_us(uint32_t us) const { raspi::wait_us(us); }
};

struct Platform {
    hal::PlatformDevice* devices = nullptr;
    size_t count = 0, capacity = 0;
    uintptr_t direct = 0;
    Mailbox* mbox = nullptr;
    uint64_t console = 0; // physical address of its UART
    hal::bcm::Rng rng{};
    bcm2712::Pcie<HalIo> rp1_link{};
    bcm2712::Rp1<HalIo> rp1{};
    bcm2712::Pcie<HalIo> external{};
    bcm2712::ExternalMsi external_msi{};
    uint64_t rp1_levels = 0; // interrupts of the RP1 that are no pulses
    static constexpr uint32_t kRp1Irq = 32u + bcm2712::Rp1<HalIo>::kFirstSpi;

    hal::PlatformDevice* add(const hal::PlatformDevice& dev) {
        for (size_t i = 0; i < count; ++i)
            if (devices[i].kind == dev.kind && devices[i].phys == dev.phys) return &devices[i];
        if (count == capacity) {
            ++hal::fdt::g_platform_dropped;
            return nullptr;
        }
        return &(devices[count++] = dev);
    }

    // An output named by a "...-gpios" property: of the GPIO block, or of the expander behind the firmware
    void drive(const Node& owner, const char* prop, bool active) const {
        uint32_t len = 0;
        const uint8_t* const ref = owner.prop(prop, &len);
        Node ctl;
        if (!ref || len < 12u || !owner.by_phandle(abi::rd_be32(ref), ctl)) return;
        const uint32_t pin = abi::rd_be32(ref + 4);
        const bool high = active != ((abi::rd_be32(ref + 8) & 1u) != 0); // GPIO_ACTIVE_LOW
        if (ctl.has_compatible("raspberrypi,firmware-gpio")) (void)mbox->drive_expander(direct, pin, high);
        else if (ctl.has_compatible("raspberrypi,rp1-gpio")) {
            if (rp1.base) rp1.drive(pin, high);
        } else if (ctl.has_compatible("brcm,brcmstb-gpio")) {
            uint64_t base = 0, size = 0;
            if (ctl.get_reg_phys(0, base, size)) bcm2712::gio_drive(HalIo{direct}, base, pin, high);
        }
        else if (ctl.has_compatible("brcm,bcm2835-gpio") || ctl.has_compatible("brcm,bcm2711-gpio")) gpio(direct).drive(pin, high);
    }

    void pulse(const Node& owner, const char* prop, uint32_t us) const {
        drive(owner, prop, true);
        wait_us(us);
        drive(owner, prop, false);
    }

    // Files of the wireless chip are named after the board.
    static void board_name(const FdtView& fdt, hal::PlatformDevice& dev) {
        fdt.walk([&](const Node& n) {
            uint32_t len = 0;
            const uint8_t* const name = n.offset == 0 ? n.prop("compatible", &len) : nullptr;
            if (name && len) hal::fdt::copy_compat_str(dev.compat, reinterpret_cast<const char*>(name));
        });
    }

    // On the BCM2711 the line belongs to the host of the card slot, too.
    static void wireless(const FdtView& fdt, hal::PlatformDevice& dev) {
        dev.kind = abi::kPlatformBcmSdioWifi;
        if (is(Soc::kBcm2711)) dev.irq = 0;
        board_name(fdt, dev);
    }

    // The slow clock of the wireless chip on GPCLK2, 19.2 MHz / 585.9375. The firmware normally has it running.
    // BCM2835 ARM Peripherals 6.3, Linux drivers/clk/bcm/clk-bcm2835.c:77
    void slow_clock() const {
        const uintptr_t cm = direct + g_board->peripherals + 0x101000u;
        constexpr uint32_t kPass = 0x5A000000u, kEnable = 1u << 4, kMash1 = 1u << 9, kOscillator = 1u;
        if (!is(Soc::kBcm2837) || (r32(cm + 0x80u) & kEnable)) return;
        w32(cm + 0x84u, kPass | 585u << 12 | 3840u);
        w32(cm + 0x80u, kPass | kMash1 | kOscillator);
        w32(cm + 0x80u, kPass | kMash1 | kEnable | kOscillator);
    }

    // The firmware changes the core clock with the load, so the drivers get the divider for its maximum.
    uint32_t max_core_khz() const {
        uint32_t v[2]{hal::bcm::kClockCore, 0};
        return !is(Soc::kBcm2712) && mbox->tag(direct, hal::bcm::kTagGetMaxClockRate, v, 2) ? v[1] / 1000u : 0u;
    }

    // Both links. False: no answer from the RP1
    bool start_pcie(const FdtView& fdt, uintptr_t direct_base) {
        const HalIo io{direct_base};
        rp1_link.io = external.io = io;
        bool has[2]{};
        fdt.walk([&](const Node& n) {
            uint64_t base = 0, size = 0;
            if (!n.is_okay() || !n.has_compatible("brcm,bcm2712-pcie") || !n.get_reg_phys(0, base, size)) return;
            has[0] |= base == bcm2712::kPcieRp1, has[1] |= base == bcm2712::kPcieExternal;
        });
        if (!has[0] && !has[1]) return true;
        const bool calibrated = bcm2712::rescal(io);
        if (calibrated && has[1]) (void)bcm2712::start_external(external);
        return !has[0] || (calibrated && start_rp1());
    }

    // The RP1 has USB, Ethernet and the pins of the header of the Raspberry Pi 5. False: no answer from it
    bool start_rp1() {
        if (!bcm2712::start_rp1(rp1_link, rp1) || !rp1.start_clocks()) {
            rp1.base = 0;
            return false;
        }
        rp1.function(42, 2, 0), rp1.function(43, 2, 0); // power of the USB ports and its overload signal
        return true;
    }
    bool of_rp1(uint32_t irq) const { return rp1.base && irq - kRp1Irq < bcm2712::Rp1<HalIo>::kInterrupts; }
    void unmask(uint32_t irq) const {
        if (of_rp1(irq)) rp1.unmask(irq - kRp1Irq, rp1_levels >> (irq - kRp1Irq) & 1u);
    }

    // Devices of the RP1: interrupt number and trigger in the tree, RAM elsewhere on its bus
    bool behind_rp1(const Node& n, hal::PlatformDevice& dev) {
        if (!rp1.base || !n.interrupts_data || n.interrupts_len < 8u) return false;
        const uint32_t line = abi::rd_be32(n.interrupts_data);
        if (line >= bcm2712::Rp1<HalIo>::kInterrupts) return false;
        if (abi::rd_be32(n.interrupts_data + 4u) & 0xCu) rp1_levels |= 1ull << line;
        dev.irq = kRp1Irq + line;
        dev.dma_offset = bcm2712::Rp1<HalIo>::kDmaBase;
        return true;
    }

    // The boot loader may leave the card at 1.8 V, which only a new start of its supply ends.
    void restart_card(const Node& host) const {
        Node supply, signal;
        uint32_t len = 0;
        if (!host.by_phandle(host.prop_u32("vmmc-supply"), supply) || !host.by_phandle(host.prop_u32("vqmmc-supply"), signal)) return;
        const uint8_t* const states = signal.prop("states", &len);
        drive(supply, "gpios", false);
        for (uint32_t i = 0; states && i + 8u <= len; i += 8u)
            if (abi::rd_be32(states + i) == 3300000u) drive(signal, "gpios", abi::rd_be32(states + i + 4u) != 0);
        wait_us(20000);
        drive(supply, "gpios", true);
        wait_us(10000);
    }

    void discover_tree(const FdtView& fdt) {
        if (is(Soc::kBcm2712)) bcm2712::wireless_pins(HalIo{direct}, in_tree(fdt, "brcm,bcm2712d0-pinctrl"));
        const uint32_t core_khz = max_core_khz();
        if (g_board->peripherals) {
            const hal::bcm::Gpio pins = gpio(direct);
            fdt.walk([&](const Node& n) {
                if (n.is_okay()) pins.apply_default(n);
                if (hal::fdt::detail::str_eq(n.name, "audio_pins")) (void)pins.apply(n); // firmware's tree: no device refers to them
            });
        }
        (void)hal::fdt::discover_platform_devices(fdt, devices, capacity, count, [&](const Node& n, hal::PlatformDevice& dev) {
            using Rp1 = bcm2712::Rp1<HalIo>;
            if (is(Soc::kBcm2712) && dev.phys - Rp1::kCpuWindow < Rp1::kWindowSize && !behind_rp1(n, dev)) return false;
            switch (dev.kind) {
            case abi::kPlatformBcmThermal:  // the driver asks the firmware
            case abi::kPlatformBcmV3d:
                return false;
            case abi::kPlatformBcmVc4Disp:
                dev.fdt_node = 0;
                return !is(Soc::kBcm2712);
            case abi::kPlatformBcmGenet:
                (void)mbox->query_mac_address(direct, dev.mac);
                break;
            case abi::kPlatformCadenceGem: {
                uint8_t any = 0;
                for (const uint8_t b : dev.mac) any |= b;
                if (!any) (void)mbox->query_mac_address(direct, dev.mac);
                dev.clock_khz = bcm2712::Rp1<HalIo>::kSysHz / 1000u;
                pulse(n, "phy-reset-gpios", 5000);
                break;
            }
            case abi::kPlatformBcmI2c:
            case abi::kPlatformBcmSpi:      // clock-frequency there is that of the bus
            case abi::kPlatformBcmSdhost:
                dev.clock_khz = core_khz;
                break;
            case abi::kPlatformSdhci:
                if (is(Soc::kBcm2712)) {
                    uint64_t cfg = 0, size = 0;
                    if (n.get_reg_phys(1, cfg, size)) bcm2712::force_card(HalIo{direct}, cfg);
                    if (!n.prop("non-removable")) restart_card(n);
                    dev.clock_khz = 200000u; // clk_emmc2 in bcm2712.dtsi
                    break;
                }
                dev.clock_khz = mbox->clock_hz(direct, n.has_compatible("brcm,bcm2711-emmc2") ? hal::bcm::kClockEmmc2 : hal::bcm::kClockEmmc) / 1000u;
                // The host of the wireless chip: the firmware's tree does not list the chip itself
                if (n.has_compatible("brcm,bcm2835-sdhci") && n.prop("non-removable")) wireless(fdt, dev);
                break;
            default:
                break;
            }
            return true;
        });
        constexpr const char* kSdioHosts[] = {"brcm,bcm2835-sdhci", "brcm,bcm2712-sdhci"};
        for (const char* host : kSdioHosts) {
            for_each_child_of(fdt, host, [&](const Node& parent, const Node& child) {
                if (!child.has_compatible("brcm,bcm4329-fmac")) return;
                uint64_t base = 0, size = 0;
                if (!parent.get_reg_phys(0, base, size)) return;
                for (size_t i = 0; i < count; ++i)
                    if (devices[i].phys == base && devices[i].kind == abi::kPlatformSdhci) wireless(fdt, devices[i]);
                Node power;
                if (parent.by_phandle(parent.prop_u32("vmmc-supply"), power)) {
                    drive(power, "gpio", true);
                    wait_us(power.prop_u32("startup-delay-us"));
                }
                if (!parent.by_phandle(parent.prop_u32("mmc-pwrseq"), power)) return;
                slow_clock();
                drive(power, "reset-gpios", true);
                wait_us(10000);
                drive(power, "reset-gpios", false);
                wait_us(power.prop_u32("post-power-on-delay-ms") * 1000u);
            });
        }
        for_each_child_of(fdt, "raspberrypi,rp1-gem", [&](const Node&, const Node& mdio) {
            if (mdio.prop("reset-gpios")) pulse(mdio, "reset-gpios", mdio.prop_u32("reset-delay-us", 5000));
        });
        const auto bluetooth = [&](const Node& parent, const Node& child) {
            uint64_t base = 0, size = 0;
            uint32_t irq = 0;
            if (!hal::fdt::detail::str_starts_with(child.name, "bluetooth") || !parent.get_reg_phys(0, base, size) || base == console) return;
            (void)parent.first_irq(irq);
            drive(child, "shutdown-gpios", true);
            hal::PlatformDevice bt{.phys = base, .size = static_cast<uint32_t>(size), .irq = irq, .kind = abi::kPlatformBcmBtUart,
                                   .clock_khz = is(Soc::kBcm2712) ? 96000u : mbox->clock_hz(direct, hal::bcm::kClockUart) / 1000u};
            bt.fdt_node = parent.offset + 1u;
            board_name(fdt, bt);
            uint32_t len = 0;
            const uint8_t* const address = child.prop("local-bd-address", &len);
            for (uint32_t i = 0; address && len == sizeof(bt.mac) && i < len; ++i) bt.mac[i] = address[i];
            (void)add(bt);
        };
        for_each_child_of(fdt, "arm,pl011", bluetooth);
        for_each_child_of(fdt, "brcm,bcm7271-uart", bluetooth); // clk_sw_baud in bcm2712.dtsi
    }

    // The peripherals of the BCM2835 and its successors at their place in this one
    void add_vc(uint32_t offset, uint32_t size, uint32_t irq, uint32_t kind, uint32_t clock_khz = 0) {
        (void)add({.phys = g_board->peripherals + offset, .size = size, .irq = irq, .kind = kind, .clock_khz = clock_khz});
    }

    // fdt: null when it has no devices, as the one of "make run"
    void discover(const FdtView* fdt, uintptr_t direct_base, Mailbox& mailbox, hal::MemMap& mem, uint64_t limit) {
        direct = direct_base;
        mbox = &mailbox;
        capacity = 24; // those below, that no tree describes
        if (fdt) fdt->walk([&](const Node& n) { capacity += n.is_okay() && hal::fdt::match_platform_kind(n) != 0; });
        devices = static_cast<hal::PlatformDevice*>(mem.alloc(capacity * sizeof(hal::PlatformDevice), limit));
        if (!devices) {
            hal::fdt::g_platform_dropped = capacity;
            capacity = 0;
            return;
        }
        if (fdt) discover_tree(*fdt);
        random_numbers(fdt);
        if (is(Soc::kBcm2712)) {
            uint32_t v[2]{};
            if (mbox->tag(direct, hal::bcm::kTagGetTemperature, v, 2) && v[1]) (void)add({.phys = g_board->mbox, .size = 0x40u, .irq = 0u, .kind = abi::kPlatformBcmThermal});
            (void)add({.phys = g_board->mbox, .size = 0x40u, .irq = 0u, .kind = abi::kPlatformBcmVc4Disp});
            if (fdt) discover_v3d(*fdt);
            if (!rp1.base) return;
            for (uint32_t pin = 2; pin < 4u; ++pin) rp1.function(pin, 3, 2); // I2C 1 on the header. Linux drivers/pinctrl/pinctrl-rp1.c:566
            hal::PlatformDevice i2c{.phys = bcm2712::Rp1<HalIo>::kCpuWindow + 0x74000u, .size = 0x1000u, .irq = kRp1Irq + 8u,
                                    .kind = abi::kPlatformJh7110I2c, .clock_khz = bcm2712::Rp1<HalIo>::kSysHz / 1000u};
            hal::fdt::copy_compat_str(i2c.compat, "snps,designware-i2c");
            (void)add(i2c);
            return;
        }

        uint32_t usb_on[2]{hal::bcm::kPowerUsb, 3u}; // on, and wait for it
        (void)mbox->tag(direct, hal::bcm::kTagSetPowerState, usb_on, 2);
        const bool pi4 = is(Soc::kBcm2711), qemu_pi4 = pi4 && !(fdt && in_tree(*fdt, "brcm,bcm2711-genet-v5"));
        // QEMU disables what it lacks, and has the card of its Raspberry Pi 4 at the host of the wireless chip
        for (size_t i = 0; qemu_pi4 && i < count; ++i) {
            if (devices[i].kind != abi::kPlatformBcmSdioWifi) continue;
            devices[i].kind = abi::kPlatformSdhci;
            devices[i].irq = 32u + 126u;
        }
        const uint32_t core_khz = max_core_khz();
        const uint32_t i2c_irq = pi4 ? 32u + 117u : 53u;
        if (!fdt) {
            const uint32_t sdhci_irq = pi4 ? 32u + 126u : 62u;
            if (pi4) add_vc(0x340000u, 0x1000u, sdhci_irq, abi::kPlatformSdhci, mbox->clock_hz(direct, hal::bcm::kClockEmmc2) / 1000u);
            (void)add({.phys = g_board->peripherals + 0x300000u, .size = 0x1000u, .irq = sdhci_irq, .kind = abi::kPlatformSdhci,
                       .clock_khz = mbox->clock_hz(direct, hal::bcm::kClockEmmc) / 1000u, .compat = "brcm,bcm2835-sdhci"});
        }
        (void)add({.phys = g_board->peripherals + 0x980000u, .size = 0x11000u, .irq = pi4 ? 32u + 73u : 9u, .kind = abi::kPlatformDwc2,
                   .compat = "brcm,bcm2835-usb", .dma_offset = hal::bcm::kVcBusAliasUncached});
        add_vc(0x804000u, 0x1000u, i2c_irq, abi::kPlatformBcmI2c, core_khz); // GPIO 2 and 3
        if (pi4 && !qemu_pi4) add_vc(0xF04500u, 0x100u, i2c_irq, abi::kPlatformBcmI2c, core_khz); // of the first HDMI port
        add_vc(0x204000u, 0x1000u, pi4 ? 32u + 118u : 54u, abi::kPlatformBcmSpi, core_khz);
        add_vc(0x00B880u, 0x40u, 0u, abi::kPlatformBcmVc4Disp);
        const hal::bcm::Gpio pins = gpio(direct);
        constexpr uint8_t kHeaderPins[] = {2, 3, 7, 8, 9, 10, 11}; // I2C 1 and SPI 0
        for (const uint32_t pin : kHeaderPins) pins.function(pin, hal::bcm::Gpio::kAlt0);
        add_vc(0x00B880u, 0x40u, 0u, abi::kPlatformBcmThermal);
        if (!qemu_pi4) hal::bcm::setup_audio(g_board->peripherals, pins, direct + g_board->peripherals, pi4 ? 54'000'000u : 19'200'000u, pi4,
                              [&](uint32_t id, uint32_t (&v)[2]) { return mbox->tag(direct, id, v, 2); },
                              [&](const hal::PlatformDevice& dev) { (void)add(dev); }, r32, w32);
        if (fdt && pi4) discover_v3d(*fdt);
        if (!pi4) (void)add({.phys = g_board->peripherals + 0xC00000u, .size = 0x1000u, .irq = 10u, .kind = abi::kPlatformBcmV3d, .compat = "brcm,bcm2835-v3d"});
    }

    void random_numbers(const FdtView* fdt) {
        Node n;
        uint64_t base = 0, size = 0;
        if (!fdt) base = is(Soc::kBcm2837) ? g_board->peripherals + hal::bcm::kRngOffset : 0;
        else if (find(*fdt, "brcm,bcm2835-rng", n) || find(*fdt, "brcm,bcm2711-rng200", n)) (void)n.get_reg_phys(0, base, size);
        if (!base) return;
        rng = {.base = direct + base, .rng200 = !is(Soc::kBcm2837)};
        rng.init();
    }

    // Power manager and the window from the hub of the V3D to its AXI bridge
    void discover_v3d(const FdtView& fdt) {
        Node n;
        uint32_t irq = 0;
        const bool pi5 = is(Soc::kBcm2712);
        const char* const compat = pi5 ? "brcm,2712-v3d" : "brcm,2711-v3d";
        if (!find(fdt, compat, n) || !n.first_irq(irq)) return;
        if (pi5 && n.interrupts_len >= 24u) irq = 32u + abi::rd_be32(n.interrupts_data + 16); // the second one is that of the core
        hal::PlatformDevice gpu{.phys = pi5 ? 0x1002000000u : 0xFEC00000u, .size = pi5 ? 0x31000u : 0x12000u, .irq = irq, .kind = abi::kPlatformBcmV3d};
        hal::fdt::copy_compat_str(gpu.compat, compat);
        (void)add(gpu);
        (void)add({.phys = g_board->pm, .size = 0x1000u, .irq = 0u, .kind = abi::kPlatformBcmPm});
    }
};

} // namespace raspi
