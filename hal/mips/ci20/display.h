// CI20 display: LCD controller 0 with the HDMI transmitter behind it
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "../../common/cmdline.h"
#include "abi/ingenic_lcdc.h"
#include "cores.h"
#include "pixel_clock.h"
#include "soc.h"

namespace ci20 {

// jz4780.dtsi lcdc0 and hdmi
constexpr uint32_t kLcdc0Base = 0x13050000u, kLcdc0Size = 0x1800u, kLcdc0Irq = 31u;
constexpr uint32_t kHdmiBase = 0x10180000u, kHdmiSize = 0x20000u;

// Gates and dividers: jz4780-cgu.c:365,522,686,691
constexpr uint32_t kClkgr0Lcd = 1u << 28, kClkgr0Tve = 1u << 27, kClkgr1Hdmi = 1u << 9;
constexpr uint32_t kHdmiCdr = 0x8Cu, kHdmiCdrCe = 1u << 29, kHdmiCdrBusy = 1u << 28, kHdmiCdrStop = 1u << 26;
constexpr uint32_t kHdmiSourceSclkA = 0u << 30, kHdmiSourceMpll = 1u << 30;
constexpr uint32_t kHdmiMaxHz = 27'000'000u; // JZ4780 Programming Manual 18.1.2.16: 18 to 27 MHz

constexpr uint32_t kHdmiDdcPins = (1u << 24) | (1u << 25); // port F, function 0: pinctrl-ingenic.c:1816,1915
constexpr uint32_t kDdcEnablePin = 25u;                    // port A, active high: ci20.dts:86
constexpr uint32_t kLcdMemDefault = 32u << 20;             // three frames of 1920x1080 and as much again for buffers

inline bool hdmi_divider(uint32_t cdr) {
    reg_w(kCguBase + kHdmiCdr, cdr);
    for (uint32_t us = 0; us < 1000u; ++us) {
        if (!(reg_r(kCguBase + kHdmiCdr) & kHdmiCdrBusy)) return true;
        delay_us(1);
    }
    return false;
}

// The boot loader leaves the transmitter on the VPLL, which changes with every mode.
inline bool hdmi_clock() {
    const uint32_t mpll = pll_hz(kCguMpll), parent = mpll ? mpll : sclk_a_hz();
    const uint32_t div = (parent + kHdmiMaxHz - 1u) / kHdmiMaxHz;
    if (!div || div > 256u) return false;
    const uint32_t cdr = (mpll ? kHdmiSourceMpll : kHdmiSourceSclkA) | kHdmiCdrCe | (div - 1u);
    (void)hdmi_divider(reg_r(kCguBase + kHdmiCdr) | kHdmiCdrCe | kHdmiCdrStop); // stays busy without a running source
    return hdmi_divider(cdr | kHdmiCdrStop) && hdmi_divider(cdr);
}

inline uint32_t ahb0_hz() {
    const uint32_t cc = reg_r(kCguBase + kCguClockControl);
    return mux_hz(cc >> 26 & 3u) / ((cc >> 8 & 0xFu) + 1u);
}

inline void add_display(const char* cmdline) {
    reg_w(kCguBase + kCguClkgr0, reg_r(kCguBase + kCguClkgr0) & ~(kClkgr0Lcd | kClkgr0Tve));
    reg_w(kCguBase + kCguClkgr1, reg_r(kCguBase + kCguClkgr1) & ~kClkgr1Hdmi);
    if (!hdmi_clock()) return;
    gpio_function(kPortF, kHdmiDdcPins, 0);
    gpio_output(kPortA, kDdcEnablePin, true);

    // Frames have to be contiguous: lcd_mem=<MiB> of RAM, 0 for no display
    uint64_t mib = kLcdMemDefault >> 20;
    (void)hal::cmdline_uint(cmdline, "lcd_mem", mib);
    if (!mib || mib >= kRamLow >> 20) return;
    const uint32_t bytes = static_cast<uint32_t>(mib) << 20;
    void* mem = g_mem.alloc(bytes, kRamLow);
    auto* regions = static_cast<hal::PlatformRegion*>(g_mem.alloc(2u * sizeof(hal::PlatformRegion), kRamLow));
    hal::PlatformDevice* dev = g_devices.add();
    if (!mem || !regions || !dev) return;
    const uint32_t phys = static_cast<uint32_t>(virt_to_phys(reinterpret_cast<uintptr_t>(mem)));
    cache_clean(phys, bytes);
    regions[0] = {kHdmiBase, kHdmiSize, hal::kMapDevice};
    regions[1] = {phys, bytes, hal::kMapDevice | hal::kMapWriteCombine};
    dev->phys = kLcdc0Base;
    dev->size = kLcdc0Size;
    dev->irq = kLcdc0Irq;
    dev->kind = abi::kPlatformIngenicLcdc;
    dev->regions = regions;
    dev->region_count = 2;
}

inline int32_t display_call(const hal::PlatformDevice& dev, abi::PlatformCall& pc, void*) {
    if (dev.kind != abi::kPlatformIngenicLcdc) return abi::kErrNotImpl;
    if (pc.op == abi::kLcdcInfo) {
        pc.ret[0] = ahb0_hz() / 1500u; // the bus clock is at least 1.5 times the pixel clock, manual 5.11.1
        return 0;
    }
    if (pc.op != abi::kLcdcPixelClock) return abi::kErrNotImpl;
    if (pc.arg[0] > ~0u) return abi::kErrInval;
    SocIo io;
    uint32_t hz = 0;
    const int32_t r = set_pixel_clock(io, static_cast<uint32_t>(pc.arg[0]), hz);
    pc.ret[0] = hz;
    return r;
}

} // namespace ci20
