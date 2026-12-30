// NVIDIA Tegra 2/3 SoC: device tree configuration and the blocks the HAL drives (timers, ictlr, UART, PMC, PL310)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/platform.h"
#include "hal/fdt.h"
#include "hal/hal.h"
#include "hw/uart16550.h"
#include "../../common/fdt_platform.h"

namespace hal::tegra {

// Device sections mapped by start.S
constexpr uint32_t kHostPhys = 0x50000000u, kPpsbPhys = 0x60000000u, kApbPhys = 0x70000000u;
constexpr uint32_t kHostVirt = 0xFFC00000u, kPpsbVirt = 0xFFD00000u, kApbVirt = 0xFFE00000u;
constexpr uint32_t kSection = 0x100000u;

constexpr uintptr_t dev_va(uint64_t pa) {
    if (pa >= kHostPhys && pa < kHostPhys + kSection) return kHostVirt + static_cast<uint32_t>(pa - kHostPhys);
    if (pa >= kPpsbPhys && pa < kPpsbPhys + kSection) return kPpsbVirt + static_cast<uint32_t>(pa - kPpsbPhys);
    if (pa >= kApbPhys && pa < kApbPhys + kSection) return kApbVirt + static_cast<uint32_t>(pa - kApbPhys);
    return 0;
}

// Fixed blocks of Tegra20 and Tegra30 (TRM address maps; Linux arch/arm/mach-tegra/iomap.h)
constexpr uint32_t kA9Phys = 0x50040000u;      // SCU, GIC CPU interface +0x100, distributor +0x1000
constexpr uint32_t kPl310Phys = 0x50043000u;
constexpr uint32_t kIctlrPhys = 0x60004000u;   // banks of 0x100
constexpr uint32_t kTimerPhys = 0x60005000u;
constexpr uint32_t kCarPhys = 0x60006000u;
constexpr uint32_t kApbMiscPhys = 0x70000800u;
constexpr uint32_t kPmcPhys = 0x7000E400u;

enum class Chip : uint8_t { kUnknown = 0, kTegra20 = 0x20, kTegra30 = 0x30 };

// APB_MISC_GP_HIDREV, chip id in bits 15:8 (Linux drivers/soc/tegra/fuse/tegra-apbmisc.c tegra_get_chip_id)
constexpr Chip chip_of_hidrev(uint32_t hidrev) {
    const uint32_t id = (hidrev >> 8) & 0xFFu;
    return id == 0x20u ? Chip::kTegra20 : id == 0x30u ? Chip::kTegra30 : Chip::kUnknown;
}

// Oscillator in Hz from CAR OSC_CTRL (0x50): Tegra20 bits 31:30, Tegra30 bits 31:28
// (Linux drivers/clk/tegra/clk-tegra20.c:22-27, clk-tegra30.c:529-537); 0 if not listed
constexpr uint32_t osc_hz(Chip chip, uint32_t osc_ctrl) {
    if (chip == Chip::kTegra20) {
        constexpr uint32_t t20[4] = {13000000u, 19200000u, 12000000u, 26000000u};
        return t20[osc_ctrl >> 30];
    }
    switch (osc_ctrl >> 28) {
    case 0: return 13000000u;
    case 1: return 16800000u;
    case 4: return 19200000u;
    case 5: return 38400000u;
    case 8: return 12000000u;
    case 9: return 48000000u;
    case 12: return 26000000u;
    default: return 0;
    }
}

// TIMERUS_USEC_CFG for a 1 MHz count: hz * (bits 15:8 + 1) / (bits 7:0 + 1) (Linux drivers/clocksource/timer-tegra.c:269-291)
constexpr uint32_t usec_cfg(uint32_t hz) {
    switch (hz) {
    case 12000000u: return 0x000Bu;
    case 12800000u: return 0x043Fu;
    case 13000000u: return 0x000Cu;
    case 16800000u: return 0x0453u;
    case 19200000u: return 0x045Fu;
    case 26000000u: return 0x0019u;
    case 38400000u: return 0x04BFu;
    case 48000000u: return 0x002Fu;
    default: return 0;
    }
}

// What the HAL takes from the device tree
struct Config {
    uint64_t ram_base = 0, ram_size = 0;
    uint64_t uart = 0;      // stdout 8250 with 32-bit registers
    uint32_t uart_irq = 0;
    uint32_t ictlr_banks = 0; // Tegra20 4, Tegra30 5
    uint32_t timer_irq = 0; // TMR1
    uint64_t gicd = 0, gicc = 0;
    bool trusted_foundations = false; // the kernel runs in the non-secure world
    bool tegra30 = false;
};

namespace detail {
inline bool any_compat(const hal::fdt::Node& n, const char* t20, const char* t30) {
    return n.has_compatible(t20) || n.has_compatible(t30);
}
} // namespace detail

// Blocks the GPU driver maps as abi::kPlatformTegra, compat naming the block
inline constexpr const char* kGpuBlocks[] = {
    "nvidia,tegra20-host1x", "nvidia,tegra30-host1x", "nvidia,tegra20-gr2d", "nvidia,tegra30-gr2d",
    "nvidia,tegra20-gr3d",   "nvidia,tegra30-gr3d",   "nvidia,tegra20-dc",   "nvidia,tegra30-dc",
    "nvidia,tegra20-hdmi",   "nvidia,tegra30-hdmi",   "nvidia,tegra20-car",  "nvidia,tegra30-car",
    "nvidia,tegra20-pmc",    "nvidia,tegra30-pmc",    "nvidia,tegra20-mc-gart", "nvidia,tegra30-mc",
};

inline const char* gpu_block(const hal::fdt::Node& n) {
    const char* hit = nullptr;
    n.for_each_compatible([&](const char* c) {
        for (const char* b : kGpuBlocks)
            if (!hit && hal::fdt::detail::str_eq(c, b)) hit = b;
    });
    return hit;
}

// HDMI wiring for the GPU driver: the I2C controller of nvidia,ddc-i2c-bus (clock_khz = bus clock) and the GPIO
// controller of nvidia,hpd-gpio; the driver reads the pin through the HDMI node's phandle (kDevMapDtPhandle)
inline void hdmi_wiring(const hal::fdt::FdtView& fdt, bool t30, hal::PlatformDevice* devs, size_t max_devs, size_t& count) {
    uint32_t ddc = 0, gpio = 0;
    fdt.walk([&](const hal::fdt::Node& n) {
        if (!n.is_okay() || !detail::any_compat(n, "nvidia,tegra20-hdmi", "nvidia,tegra30-hdmi")) return;
        ddc = n.prop_u32("nvidia,ddc-i2c-bus");
        uint32_t len = 0;
        if (const uint8_t* p = n.prop("nvidia,hpd-gpio", &len); p && len >= 4) gpio = abi::rd_be32(p);
    });
    if (!ddc && !gpio) return;
    const char* i2c_compat = t30 ? "nvidia,tegra30-i2c" : "nvidia,tegra20-i2c";
    const char* gpio_compat = t30 ? "nvidia,tegra30-gpio" : "nvidia,tegra20-gpio";
    fdt.walk([&](const hal::fdt::Node& n) {
        if (!n.phandle || (n.phandle != ddc && n.phandle != gpio)) return;
        const bool is_i2c = n.phandle == ddc && n.has_compatible(i2c_compat);
        const bool is_gpio = n.phandle == gpio && n.has_compatible(gpio_compat);
        uint64_t base = 0, size = 0;
        if ((!is_i2c && !is_gpio) || !n.get_reg_phys(0, base, size) || !base) return;
        if (count >= max_devs) {
            ++hal::fdt::g_platform_dropped;
            return;
        }
        hal::PlatformDevice d{};
        d.phys = static_cast<hal::PhysAddr>(base);
        d.size = static_cast<uint32_t>(size ? size : 0x1000u);
        (void)n.first_irq(d.irq);
        d.kind = abi::kPlatformTegra;
        if (is_i2c) {
            d.clock_khz = static_cast<uint16_t>(n.prop_u32("clock-frequency", 100000u) / 1000u);
            hal::fdt::copy_compat_str(d.compat, i2c_compat);
        } else {
            hal::fdt::copy_compat_str(d.compat, gpio_compat);
        }
        d.fdt_node = n.offset + 1u;
        devs[count++] = d;
    });
}

inline bool parse_fdt(const hal::fdt::FdtView& fdt, Config& cfg, hal::PlatformDevice* devs, size_t max_devs, size_t& count) {
    cfg = Config{};
    bool soc = false;
    fdt.walk([&](const hal::fdt::Node& n) {
        if (n.depth == 0) {
            cfg.tegra30 = n.has_compatible("nvidia,tegra30");
            soc = cfg.tegra30 || n.has_compatible("nvidia,tegra20");
        }
        if (n.has_compatible("tlm,trusted-foundations")) cfg.trusted_foundations = true;
        if (!n.is_okay()) return;
        uint64_t base = 0, size = 0;
        if (detail::any_compat(n, "nvidia,tegra20-ictlr", "nvidia,tegra30-ictlr")) {
            cfg.ictlr_banks = static_cast<uint32_t>(n.reg_count());
        } else if (detail::any_compat(n, "nvidia,tegra20-timer", "nvidia,tegra30-timer")) {
            (void)n.first_irq(cfg.timer_irq);
        } else if (n.has_compatible("arm,cortex-a9-gic") && n.get_reg_phys(0, base, size)) {
            cfg.gicd = base;
            if (n.get_reg_phys(1, base, size)) cfg.gicc = base;
        }
        if (const char* block = gpu_block(n); block && n.get_reg_phys(0, base, size) && base && count < max_devs) {
            hal::PlatformDevice d{};
            d.phys = static_cast<hal::PhysAddr>(base);
            d.size = static_cast<uint32_t>(size ? size : 0x1000u);
            (void)n.first_irq(d.irq);
            d.kind = abi::kPlatformTegra;
            hal::fdt::copy_compat_str(d.compat, block);
            d.fdt_node = n.offset + 1u;
            devs[count++] = d;
        } else if (block) {
            ++hal::fdt::g_platform_dropped;
        }
    });
    if (soc) hdmi_wiring(fdt, cfg.tegra30, devs, max_devs, count);
    hal::fdt::DiscoveredUart uart{};
    fdt.walk([&](const hal::fdt::Node& n) {
        if (uart.base || !n.is_okay() || !n.has_compatible("nvidia,tegra20-uart")) return;
        const char* path = nullptr;
        size_t path_len = 0;
        if (fdt.stdout_path(path, path_len) && !n.path_is(path, path_len)) return;
        uint64_t size = 0;
        if (n.get_reg_phys(0, uart.base, size)) (void)n.first_irq(uart.irq);
    });
    cfg.uart = uart.base, cfg.uart_irq = uart.irq;
    (void)hal::fdt::discover_memory(fdt, 0, [&](uint64_t b, uint64_t s) {
        if (!cfg.ram_size) cfg.ram_base = b, cfg.ram_size = s;
    });
    return soc && cfg.ictlr_banks && cfg.gicd && cfg.gicc;
}

// Shrinks [start, end) clear of the reserved ranges of the device tree (reservation block and /reserved-memory)
inline void clip_reserved(const hal::fdt::FdtView& fdt, uint64_t& start, uint64_t& end) {
    fdt.for_each_reserved([&](uint64_t b, uint64_t s) {
        if (b + s <= start || b >= end) return;
        if (b <= start) start = b + s;
        else end = b;
    });
    if (end < start) end = start;
}

// 1 MHz time from TIMERUS, extended to 64 bits, and one-shot events on TMR1
template <class Io> struct Timer {
    Io io;
    uintptr_t base = 0; // timer block VA
    uint32_t last = 0;
    uint64_t high = 0;

    static constexpr uint32_t kPtv = 0x0, kPcr = 0x4, kCntr1us = 0x10, kUsecCfg = 0x14;
    static constexpr uint32_t kPtvEnable = 1u << 31, kPcrIntrClr = 1u << 30;
    static constexpr uint32_t kMaxTicks = 0x1FFFFFFFu + 1u; // 29-bit n+1 counter

    void init(uint32_t cfg) {
        if (cfg) io.w32(base + kUsecCfg, cfg);
        io.w32(base + kPtv, 0);
        io.w32(base + kPcr, kPcrIntrClr);
        last = io.r32(base + kCntr1us);
    }
    // Must be called more often than every 71 minutes (the idle tick does)
    uint64_t now() {
        const uint32_t c = io.r32(base + kCntr1us);
        if (c < last) high += uint64_t{1} << 32;
        last = c;
        return high | c;
    }
    void set_next(uint64_t deadline) {
        const uint64_t t = now();
        uint64_t d = deadline > t ? deadline - t : 1;
        if (d > kMaxTicks) d = kMaxTicks;
        io.w32(base + kPtv, kPtvEnable | static_cast<uint32_t>(d - 1));
    }
    void ack() {
        io.w32(base + kPtv, 0);
        io.w32(base + kPcr, kPcrIntrClr);
    }
};

// Legacy interrupt controller in front of the GIC: masks follow the GIC like Linux drivers/irqchip/irq-tegra.c
template <class Io> struct Ictlr {
    Io io;
    uintptr_t base = 0;
    uint32_t banks = 0;

    static constexpr uint32_t kIerSet = 0x24, kIerClr = 0x28, kIepClass = 0x2C;

    void init() {
        for (uint32_t i = 0; i < banks; ++i) {
            io.w32(base + i * 0x100u + kIerClr, ~0u);
            io.w32(base + i * 0x100u + kIepClass, 0);
        }
    }
    bool enable(uint32_t spi) {
        if (spi / 32u >= banks) return false;
        io.w32(base + (spi / 32u) * 0x100u + kIerSet, 1u << (spi % 32u));
        return true;
    }
};

// 8250 with 32-bit registers (reg-shift 2), as left configured by the bootloader
template <class Io> struct Uart {
    Io io;
    uintptr_t base = 0;
    static constexpr uint32_t kThr = hw::kUartThr << 2, kLsr = hw::kUartLsr << 2;

    void putc(char c) {
        if (!base) return;
        for (uint32_t spin = 0; spin < 1000000u; ++spin)
            if (io.r32(base + kLsr) & hw::kUartLsrThre) break;
        io.w32(base + kThr, static_cast<uint8_t>(c));
    }
};

// PMC_CNTRL MAIN_RST (Linux drivers/soc/tegra/pmc.c tegra_pmc_restart)
template <class Io> void reboot(Io io, uintptr_t pmc) {
    io.w32(pmc + 0x0, io.r32(pmc + 0x0) | (1u << 4));
}

// PL310 outer cache: the HAL keeps it off, so CP15 maintenance reaches DRAM (DMA of the user drivers)
namespace l2 {
constexpr uint32_t kCtrl = 0x100, kAux = 0x104, kSync = 0x730, kCleanInvWay = 0x7FC;
constexpr uint32_t kAux16Way = 1u << 16;
// TF_CACHE_MAINT / TF_CACHE_DISABLE (Linux drivers/firmware/trusted_foundations.c)
constexpr uint32_t kTfCacheMaint = 0xFFFFF100u, kTfCacheDisable = 2;

template <class Io> bool enabled(Io io, uintptr_t base) { return io.r32(base + kCtrl) & 1u; }

// Clean and invalidate all ways, then switch off: directly, or through the secure monitor (smc(type, a1, a2))
template <class Io, class Smc> void disable(Io io, uintptr_t base, bool via_monitor, Smc smc) {
    const uint32_t ways = (io.r32(base + kAux) & kAux16Way) ? 0xFFFFu : 0xFFu;
    io.w32(base + kCleanInvWay, ways);
    while (io.r32(base + kCleanInvWay) & ways) {}
    io.w32(base + kSync, 0);
    while (io.r32(base + kSync) & 1u) {}
    if (via_monitor) smc(kTfCacheMaint, kTfCacheDisable, ways);
    else io.w32(base + kCtrl, 0);
}
} // namespace l2

} // namespace hal::tegra
