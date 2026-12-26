// Ingenic JZ4780: register access, pins, clocks and the device table of the CI20 HAL
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#ifndef CI20_HOST_TEST // the test has its own
#include "../common/mips_hal.h"
#endif
#include "abi/endian.h"
#include "abi/platform.h"

namespace ci20 {

using namespace mips_hal;

// Addresses and interrupt numbers: Linux arch/mips/boot/dts/ingenic/jz4780.dtsi and ci20.dts
constexpr uint32_t kCguBase  = 0x10000000u;
constexpr uint32_t kIntcBase = 0x10001000u;
constexpr uint32_t kTcuBase  = 0x10002000u;
constexpr uint32_t kRtcBase  = 0x10003000u;
constexpr uint32_t kGpioBase = 0x10010000u;
constexpr uint32_t kUart4Base = 0x10034000u; // stdout-path of ci20.dts
constexpr uint32_t kUart4Irq = 34u;
constexpr uint32_t kExtHz    = 48'000'000u;  // EXCLK, ci20.dts:160
constexpr uint32_t kRamLow   = 0x10000000u, kRamHigh = 0x30000000u, kRamHighSize = 0x30000000u; // ci20.dts:27
constexpr uint32_t kCauseIp2 = 1u << 10;     // INTC, jz4780.dtsi:49

// INTC: two banks of 32 sources, drivers/irqchip/irq-ingenic.c:27-32
constexpr uint32_t kIntcBanks = 2u, kIntcBankSize = 0x20u, kIrqCount = kIntcBanks * 32u;
constexpr uint32_t kIntcSetMask = 0x08u, kIntcClearMask = 0x0Cu, kIntcPending = 0x10u;

// TCU, include/linux/mfd/ingenic-tcu.h:10-54
constexpr uint32_t kWdtTdr = 0x00u, kWdtTcer = 0x04u, kWdtTcnt = 0x08u, kWdtTcsr = 0x0Cu;
constexpr uint32_t kTcuTesr = 0x14u, kTcuTecr = 0x18u, kTcuTfr = 0x20u, kTcuTfcr = 0x28u;
constexpr uint32_t kTcuTmr = 0x30u, kTcuTmsr = 0x34u, kTcuTmcr = 0x38u, kTcuTscr = 0x3Cu;
constexpr uint32_t kTcuTdfr0 = 0x40u, kTcuTdhr0 = 0x44u, kTcuTcnt0 = 0x48u, kTcuTcsr0 = 0x4Cu;
constexpr uint32_t kOstDr = 0xE0u, kOstCntl = 0xE4u, kOstCnth = 0xE8u, kOstTcsr = 0xECu;
constexpr uint32_t kTcsrExt = 1u << 2, kTcsrPrescaleLsb = 3u, kTcsrPrescaleMax = 5u; // EXCLK / 4^n
constexpr uint32_t kOstCntMd = 1u << 15;    // the counter goes on past the compare value
constexpr uint32_t kChanOst = 1u << 15, kChanWdt = 1u << 16;
constexpr uint32_t kOstPrescale = 2u;       // 3 MHz as in ci20.dts:190
constexpr uint32_t kTimerHz = kExtHz >> (kOstPrescale * 2u);
constexpr uint32_t kTickMax = 0xFFFFu;      // TDFR has 16 bits

// GPIO, drivers/pinctrl/pinctrl-ingenic.c:32,57,58
constexpr uint32_t kGpioInt = 0x10u, kGpioMsk = 0x20u, kGpioPat1 = 0x30u, kGpioPat0 = 0x40u;
constexpr uint32_t kGpioSet = 0x4u, kGpioClear = 0x8u;
constexpr uint32_t kGpioPin = 0x00u, kGpioFlag = 0x50u, kGpioPen = 0x70u; // pinctrl-ingenic.c:32,57,58
constexpr uint32_t kPortA = 0u, kPortB = 1u, kPortC = 2u, kPortD = 3u, kPortE = 4u, kPortF = 5u, kGpioPorts = 6u;
constexpr uint32_t kGpioIntcTop = 17u;                 // INTC source of port n is 17 - n, jz4780.dtsi:181-256
constexpr uint32_t kGpioIntcIrqs = 0x3Fu << (kGpioIntcTop + 1u - kGpioPorts);
constexpr uint32_t kGpioIrqBase = kIrqCount;           // pin interrupts follow the INTC sources: base + port * 32 + pin

// Clock tree, drivers/clk/ingenic/jz4780-cgu.c:22-40,270-289,328-333,372-383,441-452,553-557
constexpr uint32_t kCguClockControl = 0x00u, kCguApll = 0x10u, kCguMpll = 0x14u, kCguClkgr0 = 0x20u, kCguClkgr1 = 0x28u, kCguMsc0Cdr = 0x68u;
constexpr uint32_t kClkgr0Nemc = 1u << 0, kClkgr0Msc0 = 1u << 3;
constexpr uint32_t kPllEnable = 1u << 0, kPllBypass = 1u << 1;
constexpr uint32_t kMuxSclkA = 1u, kMuxMpll = 2u, kSclkAApll = 1u, kSclkAExt = 2u;

inline hal::MemMap g_mem{kRamLow, kKseg0Base};

// The SoC is little endian; its registers are 32 bits wide.
#ifdef CI20_HOST_TEST // a model of the registers
uint32_t reg_r(uint32_t addr);
void reg_w(uint32_t addr, uint32_t v);
#else
inline uint32_t reg_r(uint32_t addr) { return abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(device_ptr(addr))); }
inline void reg_w(uint32_t addr, uint32_t v) { *reinterpret_cast<volatile uint32_t*>(device_ptr(addr)) = abi::cpu_to_le32(v); }
#endif
inline uint32_t tcu_r(uint32_t reg) { return reg_r(kTcuBase + reg); }
inline void tcu_w(uint32_t reg, uint32_t v) { reg_w(kTcuBase + reg, v); }

// Devices found by the HAL; the table moves to twice its size in RAM when it is full. A reference lasts until the next add.
class PlatformDevices {
public:
    hal::PlatformDevice* add() {
        if (count_ == cap_) {
            const uint32_t cap = cap_ ? cap_ * 2u : kPageSize / sizeof(hal::PlatformDevice);
            auto* to = static_cast<hal::PlatformDevice*>(g_mem.alloc(cap * sizeof(hal::PlatformDevice), kRamLow));
            if (!to) return nullptr;
            for (uint32_t i = 0; i < count_; ++i) to[i] = devs_[i];
            devs_ = to;
            cap_ = cap;
        }
        devs_[count_] = hal::PlatformDevice{};
        return &devs_[count_++];
    }
    const hal::PlatformDevice* data() const { return devs_; }
    uint32_t count() const { return count_; }

private:
    hal::PlatformDevice* devs_ = nullptr;
    uint32_t count_ = 0, cap_ = 0;
};
inline PlatformDevices g_devices;

inline uint64_t ost_now() {
    for (;;) {
        const uint32_t hi = tcu_r(kOstCnth), lo = tcu_r(kOstCntl);
        if (tcu_r(kOstCnth) == hi) return uint64_t{hi} << 32 | lo;
    }
}

inline uint32_t gpio_reg(uint32_t port, uint32_t reg) { return kGpioBase + port * 0x100u + reg; }

inline void gpio_function(uint32_t port, uint32_t pins, uint32_t fn) {
    reg_w(gpio_reg(port, kGpioInt) + kGpioClear, pins);
    reg_w(gpio_reg(port, kGpioMsk) + kGpioClear, pins);
    reg_w(gpio_reg(port, kGpioPat1) + (fn & 2u ? kGpioSet : kGpioClear), pins);
    reg_w(gpio_reg(port, kGpioPat0) + (fn & 1u ? kGpioSet : kGpioClear), pins);
    reg_w(gpio_reg(port, kGpioPen) + kGpioSet, pins); // no pull
}

inline void gpio_output(uint32_t port, uint32_t pin, bool high) {
    reg_w(gpio_reg(port, kGpioInt) + kGpioClear, 1u << pin);
    reg_w(gpio_reg(port, kGpioMsk) + kGpioSet, 1u << pin);
    reg_w(gpio_reg(port, kGpioPat1) + kGpioClear, 1u << pin);
    reg_w(gpio_reg(port, kGpioPat0) + (high ? kGpioSet : kGpioClear), 1u << pin);
}

inline void gpio_input(uint32_t port, uint32_t pin) {
    reg_w(gpio_reg(port, kGpioInt) + kGpioClear, 1u << pin);
    reg_w(gpio_reg(port, kGpioMsk) + kGpioSet, 1u << pin);
    reg_w(gpio_reg(port, kGpioPat1) + kGpioSet, 1u << pin);
}

// Interrupt while the pin is high, masked until irq_enable.
inline void gpio_irq_high(uint32_t port, uint32_t pin) {
    reg_w(gpio_reg(port, kGpioMsk) + kGpioSet, 1u << pin);
    reg_w(gpio_reg(port, kGpioPat1) + kGpioClear, 1u << pin);
    reg_w(gpio_reg(port, kGpioPat0) + kGpioSet, 1u << pin);
    reg_w(gpio_reg(port, kGpioInt) + kGpioSet, 1u << pin);
}

inline void delay_us(uint32_t us) {
    const uint64_t end = ost_now() + uint64_t{us} * (kTimerHz / 1000u) / 1000u + 1u;
    while (ost_now() < end) {}
}

// For the clock sequences, which host tests run on a model
struct SocIo {
    static uint32_t read(uint32_t addr) { return reg_r(addr); }
    static void write(uint32_t addr, uint32_t v) { reg_w(addr, v); }
    static void delay_us(uint32_t us) { ci20::delay_us(us); }
};

// EXCLK * (m + 1) / ((n + 1) * (od + 1)), drivers/clk/ingenic/cgu.c:80-127
inline uint32_t pll_hz(uint32_t reg) {
    const uint32_t ctl = reg_r(kCguBase + reg);
    if (ctl & kPllBypass) return kExtHz;
    if (!(ctl & kPllEnable)) return 0;
    const uint32_t m = (ctl >> 19 & 0x1FFFu) + 1u, n = (ctl >> 13 & 0x3Fu) + 1u, od = (ctl >> 9 & 0xFu) + 1u;
    return static_cast<uint32_t>(uint64_t{kExtHz} * m / (n * od));
}

inline uint32_t sclk_a_hz() {
    const uint32_t sel = reg_r(kCguBase + kCguClockControl) >> 30;
    return sel == kSclkAApll ? pll_hz(kCguApll) : sel == kSclkAExt ? kExtHz : 0;
}

inline uint32_t mux_hz(uint32_t sel) { return sel == kMuxSclkA ? sclk_a_hz() : sel == kMuxMpll ? pll_hz(kCguMpll) : 0; }

inline uint32_t ahb2_hz() {
    const uint32_t cc = reg_r(kCguBase + kCguClockControl);
    return mux_hz(cc >> 24 & 3u) / ((cc >> 12 & 0xFu) + 1u);
}

} // namespace ci20
