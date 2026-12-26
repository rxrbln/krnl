// CI20 USB: the DWC2 OTG core on the Mini-B/OTG port, EHCI and OHCI on the other; clocks, the common PHY, resets and VBUS
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "soc.h"

namespace ci20 {

// Vendor kernel MIPS/CI20_linux, branch ci20-v3.18, arch/mips/boot/dts/jz4780.dtsi:729-748; Linux jz4780.dtsi:592 for the OTG core
constexpr uint32_t kEhciBase = 0x13490000u, kEhciSize = 0x10000u, kEhciIrq = 20u;
constexpr uint32_t kOhciBase = 0x134A0000u, kOhciSize = 0x10000u, kOhciIrq = 5u;
constexpr uint32_t kOtgBase = 0x13500000u, kOtgSize = 0x40000u, kOtgIrq = 21u;
constexpr uint32_t kVbusPin = 15u; // port F, active high, for both ports: ci20.dts:121; it switches the colour of the power LED, too

// Linux jz4780-cgu.c:29-92,469,559,745
constexpr uint32_t kCguOpcr = 0x24u, kCguUsbpcr = 0x3Cu, kCguUsbrdt = 0x40u, kCguUsbvbfil = 0x44u, kCguUsbpcr1 = 0x48u, kCguUhcCdr = 0x6Cu;
constexpr uint32_t kClkgr0Otg0 = 1u << 2, kClkgr0Uhc = 1u << 24, kClkgr1Otg1 = 1u << 8;
constexpr uint32_t kOpcrPortsAwake = 1u << 7 | 1u << 6;
constexpr uint32_t kPcrOtgMode = 1u << 31, kPcrCommonOn = 1u << 25, kPcrVbusValid = 1u << 24 | 1u << 23, kPcrReset = 1u << 22;
constexpr uint32_t kPcrOff = 1u << 21 | 1u << 20; // SIDDQ, OTG_DISABLE
constexpr uint32_t kPcr1Synopsys = 1u << 28, kPcr1RefMask = 0xFu << 24, kPcr1Ref48 = 2u << 26 | 2u << 24; // CLKCORE, 48 MHz
constexpr uint32_t kPcr1PullDown1 = 1u << 23 | 1u << 22, kPcr1Wide = 1u << 19 | 1u << 18; // host port; 16 bit UTMI+ on both
constexpr uint32_t kRdtLoad = 1u << 25, kRdtDetect = 0x96u; // vendor phy-jz4780-usb.c:22
constexpr uint32_t kUhcHz = 48'000'000u, kUhcFromSclkA = 0u << 30, kUhcFromMpll = 1u << 30, kUhcFromPhy = 3u << 30;
constexpr uint32_t kUhcCe = 1u << 29, kUhcBusy = 1u << 28, kUhcStop = 1u << 27;
constexpr uint32_t kCguSrbc = 0xC4u, kSrbcUhc = 1u << 14; // JZ4780 programming manual, soft reset and bus control

inline void cgu_update(uint32_t reg, uint32_t clear, uint32_t set) { reg_w(kCguBase + reg, (reg_r(kCguBase + reg) & ~clear) | set); }

// The full speed bit clock of the OHCI has to be exact. The PHY gives one that takes no divider.
inline uint32_t uhc_source() {
    const uint32_t mpll = pll_hz(kCguMpll), sclk = sclk_a_hz();
    const auto fits = [](uint32_t hz) { return hz && hz % kUhcHz == 0u && hz / kUhcHz <= 256u; };
    if (fits(mpll)) return kUhcFromMpll | (mpll / kUhcHz - 1u);
    if (fits(sclk)) return kUhcFromSclkA | (sclk / kUhcHz - 1u);
    return kUhcFromPhy;
}

inline bool uhc_clock() {
    const auto divider = [](uint32_t cdr) {
        reg_w(kCguBase + kCguUhcCdr, cdr);
        for (uint32_t us = 0; us < 1000u; ++us) {
            if (!(reg_r(kCguBase + kCguUhcCdr) & kUhcBusy)) return true;
            delay_us(1);
        }
        return false;
    };
    const uint32_t cdr = uhc_source() | kUhcCe;
    (void)divider(reg_r(kCguBase + kCguUhcCdr) | kUhcCe | kUhcStop); // stays busy without a running source
    return divider(cdr | kUhcStop) && divider(cdr);
}

// Steps and times of the vendor kernels: v3.18 drivers/phy/phy-jz4780-usb.c:29-111 and v3.0.8 arch/mips/xburst/soc-4780/
// common/clk.c:988-1047. The reset is common to both ports, so they are set up together.
inline bool usb_start() {
    cgu_update(kCguClkgr0, kClkgr0Otg0 | kClkgr0Uhc, 0u);
    cgu_update(kCguClkgr1, kClkgr1Otg1, 0u);
    cgu_update(kCguUsbpcr1, kPcr1RefMask, kPcr1Synopsys | kPcr1Ref48 | kPcr1PullDown1 | kPcr1Wide);
    reg_w(kCguBase + kCguUsbvbfil, 0u);
    reg_w(kCguBase + kCguUsbrdt, kRdtLoad | kRdtDetect);
    cgu_update(kCguUsbpcr, kPcrOff, kPcrOtgMode | kPcrCommonOn | kPcrVbusValid);
    cgu_update(kCguOpcr, 0u, kOpcrPortsAwake);
    cgu_update(kCguUsbpcr, 0u, kPcrReset);
    delay_us(1000);
    cgu_update(kCguUsbpcr, kPcrReset, 0u);
    delay_us(1000);
    if (!uhc_clock()) return false;
    cgu_update(kCguSrbc, 0u, kSrbcUhc);
    delay_us(300);
    cgu_update(kCguSrbc, kSrbcUhc, 0u);
    delay_us(300);
    return true;
}

inline void add_usb() {
    if (!usb_start()) return print("usb: the clock of the host controllers does not settle\n");
    gpio_output(kPortF, kVbusPin, true);
    const auto add = [](uint32_t base, uint32_t size, uint32_t irq, uint32_t kind, const char* compat) {
        hal::PlatformDevice* const dev = g_devices.add();
        if (!dev) return;
        dev->phys = base;
        dev->size = size;
        dev->irq = irq;
        dev->kind = kind;
        for (uint32_t i = 0; compat[i] && i + 1u < sizeof(dev->compat); ++i) dev->compat[i] = compat[i];
    };
    add(kEhciBase, kEhciSize, kEhciIrq, abi::kPlatformEhci, "ingenic,jz4780-ehci");
    add(kOhciBase, kOhciSize, kOhciIrq, abi::kPlatformOhci, "ingenic,jz4780-ohci");
    add(kOtgBase, kOtgSize, kOtgIrq, abi::kPlatformDwc2, "ingenic,jz4780-otg");
}

} // namespace ci20
