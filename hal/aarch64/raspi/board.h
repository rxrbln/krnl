// Raspberry Pi 3 (BCM2837), 4 (BCM2711) and 5 (BCM2712): what one kernel image needs to know of each before the device tree
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hal/bcm_aux_uart.h"
#include "hal/bcm_mbox.h"
#include "hal/fdt.h"
#include "hal/hal.h"
#include "../../common/bcm2835_gpio.h"
#include "../../common/bcm_pm.h"
#include "../../common/pl011.h"

namespace raspi {

enum class Soc : uint8_t { kBcm2837, kBcm2711, kBcm2712 };

// A range of device registers, in whole GiB or, within the first four, in blocks of 2 MiB
struct Mmio {
    uint64_t base, size;
};

struct Board {
    Soc soc;
    const char* name;
    uint32_t midr_part;
    Mmio mmio[3];       // [0]: the end of the RAM below it
    uint64_t uart;      // the PL011 that is the console without a device tree
    uint32_t uart_irq;
    uint64_t gicd, gicc; // 0: the controllers of the BCM2836
    uint64_t mbox, pm;
    uint64_t peripherals; // what the VideoCore has at 0x7E000000
};

constexpr uint64_t kGiB = 1ULL << 30;

// The cores differ, so they tell the chip apart. Arm: MIDR_EL1.PartNum in the manuals of the Cortex-A53, A72 and A76.
// Addresses: BCM2835 ARM Peripherals 1.2, BCM2711 ARM Peripherals 1.2 (low peripheral mode), Linux
// arch/arm64/boot/dts/broadcom/bcm2712.dtsi
constexpr Board kBoards[] = {
    {Soc::kBcm2837, "raspi3b", 0xD03, {{0x3F000000, 0x1000000}, {0x40000000, kGiB}, {}},
     0x3F201000, 57, 0, 0, 0x3F00B880, 0x3F100000, 0x3F000000},
    {Soc::kBcm2711, "raspi4b", 0xD08, {{0xFC000000, 0x4000000}, {}, {}},
     0xFE201000, 32 + 121, 0xFF841000, 0xFF842000, 0xFE00B880, 0xFE100000, 0xFE000000},
    {Soc::kBcm2712, "raspi5", 0xD0B, {{0x1000000000, 2 * kGiB}, {0x1F00000000, kGiB}, {0x1BC0000000, kGiB}},
     0x107D001000, 32 + 121, 0x107FFF9000, 0x107FFFA000, 0x107C013880, 0x107D200000, 0},
};

inline const Board& detect(uint64_t midr) {
    for (const Board& b : kBoards)
        if ((midr >> 4 & 0xFFFu) == b.midr_part) return b;
    return kBoards[1];
}

constexpr uint32_t kUart2712Hz = 9216000; // clk_uart in bcm2712.dtsi

inline const Board* g_board = &kBoards[1];
inline bool is(Soc s) { return g_board->soc == s; }

inline uint32_t r32(uintptr_t addr) { return *reinterpret_cast<const volatile uint32_t*>(addr); }
inline void w32(uintptr_t addr, uint32_t v) { *reinterpret_cast<volatile uint32_t*>(addr) = v; }

inline void wait_us(uint32_t us) {
    uint64_t f, t, now;
    asm volatile("mrs %0, cntfrq_el0" : "=r"(f));
    asm volatile("isb; mrs %0, cntpct_el0" : "=r"(t));
    const uint64_t end = t + (f * us + 999999u) / 1000000u + 1u;
    do asm volatile("isb; mrs %0, cntpct_el0" : "=r"(now));
    while (now < end);
}

inline hal::bcm::Gpio gpio(uintptr_t direct_base) {
    return {.base = direct_base + g_board->peripherals + 0x200000u, .pins = is(Soc::kBcm2711) ? 58u : 54u,
            .pull_fields = is(Soc::kBcm2711), .wait_us = wait_us};
}

[[noreturn]] inline void reboot(uintptr_t direct_base) {
    hal::bcm::pm_watchdog_reset(direct_base + g_board->pm, 10u);
    for (;;) asm volatile("wfe");
}

using MboxFb = hal::bcm::MboxFb;

struct Mailbox {
    alignas(64) volatile uint32_t buf[36]{};

    static void flush_cache(const volatile void* ptr, size_t bytes) {
        const uintptr_t start = reinterpret_cast<uintptr_t>(ptr) & ~uintptr_t{63};
        const uintptr_t end = reinterpret_cast<uintptr_t>(ptr) + bytes;
        for (uintptr_t a = start; a < end; a += 64) {
            asm volatile("dc civac, %0" : : "r"(a) : "memory");
        }
        asm volatile("dsb sy" ::: "memory");
    }

    bool call(uintptr_t direct_base) {
        const uintptr_t va = reinterpret_cast<uintptr_t>(buf);
        const uint64_t pa = va - direct_base;
        auto flush = [this] { flush_cache(buf, sizeof(buf)); };
        return hal::bcm::mbox_call(
            direct_base + g_board->mbox, buf, pa, hal::bcm::kVcBusAliasUncached, hal::bcm::kMboxPropCh, r32, w32,
            flush, flush, 100000u, 200000u);
    }
    bool tag(uintptr_t direct_base, uint32_t id, uint32_t* values, uint32_t words) {
        return hal::bcm::mbox_tag(buf, id, values, words, [&] { return call(direct_base); });
    }

    uint64_t query_arm_memory(uintptr_t direct_base) {
        uint32_t v[2]{};
        return tag(direct_base, hal::bcm::kTagGetArmMemory, v, 2) ? v[1] : 0;
    }

    uint32_t clock_hz(uintptr_t direct_base, uint32_t clock) {
        uint32_t v[2]{clock, 0};
        return tag(direct_base, hal::bcm::kTagGetClockRate, v, 2) ? v[1] : 0;
    }

    bool query_mac_address(uintptr_t direct_base, uint8_t mac[6]) {
        uint32_t v[2]{};
        if (!tag(direct_base, hal::bcm::kTagGetBoardMac, v, 2)) return false;
        for (uint32_t i = 0; i < 6; ++i) mac[i] = static_cast<uint8_t>(v[i / 4u] >> i % 4u * 8u);
        return (v[0] | (v[1] & 0xFFFFu)) != 0u;
    }

    // Pins of the I/O expander, which only the firmware reaches. Linux drivers/gpio/gpio-raspberrypi-exp.c:17
    bool drive_expander(uintptr_t direct_base, uint32_t pin, bool high) {
        uint32_t v[2]{128u + pin, high};
        return tag(direct_base, hal::bcm::kTagSetGpioState, v, 2);
    }

    // In the size of the display that the firmware found
    MboxFb init_fb(uintptr_t direct_base) {
        uint32_t size[2]{};
        if (!tag(direct_base, hal::bcm::kTagGetPhysWh, size, 2) || !size[0] || !size[1]) size[0] = 1024u, size[1] = 768u;
        MboxFb fb{};
        (void)hal::bcm::mbox_init_fb(buf, size[0], size[1], size[1], 32u, [&] { return call(direct_base); }, fb);
        return fb;
    }
};

// The firmware sets up the UART it is told to use; one it left off gets 115200 baud.
inline void pl011_init(uintptr_t base, uint32_t clock_hz) {
    if ((r32(base + hal::pl011::kCr) & 1u) && r32(base + hal::pl011::kIbrd)) return;
    const uint32_t div = (clock_hz * 4u + 57600u) / 115200u; // clock / (16 * baud) in 1/64
    hal::pl011::init(base, div / 64u, div % 64u);
}

} // namespace raspi
