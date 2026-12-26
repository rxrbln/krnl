// Sound of the Raspberry Pi 0 to 4: pins and clock of the headphone jack, clock of the HDMI transmitter, DMA channels
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "abi/platform.h"
#include "bcm2835_gpio.h"
#include "fdt_platform.h"
#include "hal/bcm_mbox.h"
#include "hal/fdt.h"
#include "hal/hal.h"

namespace hal::bcm {

struct AudioJack {
    uint8_t left = 0, right = 0; // GPIO pins, both 0 without a jack
    bool pwm1 = false;           // the second PWM block, BCM2711 only
    bool present() const { return left != 0; }
    // Channel 1 of either block is GPIO 40.
    const char* compat() const { return left == 40u ? abi::kBcmAudioLeftRight : abi::kBcmAudioRightLeft; }
};

// By the revision code from the mailbox: bit 23 marks codes with a type field. The Zeros and compute modules have no jack.
constexpr AudioJack audio_jack(uint32_t revision) {
    constexpr AudioJack kFirst{40, 45}, kPlus{45, 40}, kPi3{41, 40}, kPi4{41, 40, true};
    if (revision & 1u << 23) {
        switch (revision >> 4 & 0xFFu) {
        case 0x00: case 0x01: return kFirst;             // A, B
        case 0x02: case 0x03: case 0x04: return kPlus;   // A+, B+, 2B
        case 0x08: case 0x0D: case 0x0E: return kPi3;    // 3B, 3B+, 3A+
        case 0x11: return kPi4;                          // 4B
        default: return {};
        }
    }
    const uint32_t code = revision & 0xFFFFu; // above it is the overvoltage bit
    if (code >= 0x02u && code <= 0x0Fu) return kFirst;
    return code == 0x10u || code == 0x12u || code == 0x13u || code == 0x15u ? kPlus : AudioJack{};
}

// Clock manager: Linux drivers/clk/bcm/clk-bcm2835.c:79-142,204-272,560-617,1559, BCM2835 ARM Peripherals 6.3
inline constexpr uint32_t kCmOscillator = 1u, kCmPllA = 4u, kCmPllD = 6u;

// Rate of a source for the peripherals, 0 for one that is off or unknown
template <typename Read32>
uint32_t cm_source_hz(uintptr_t cm, uint32_t source, uint32_t crystal_hz, bool bcm2711, Read32 rd32) {
    constexpr uint32_t kPrescaler = 1u << 14;
    if (source == kCmOscillator) return crystal_hz;
    if (source < kCmPllA || source > kCmPllD) return 0;
    const uintptr_t at = cm + (source - kCmPllA) * 0x20u;
    const uint32_t ctl = rd32(at + 0x1100u), frac = rd32(at + 0x1200u) & 0xFFFFFu, post = rd32(at + 0x1500u) & 0xFFu;
    const uint32_t shift = !bcm2711 && (rd32(at + 0x1014u) & kPrescaler) ? 1u : 0u, pre = ctl >> 12 & 7u;
    const uint64_t pll = pre ? (uint64_t{crystal_hz} * (((uint64_t{ctl & 0x3FFu} << 20) + frac) << shift) / pre) >> 20 : 0u;
    return static_cast<uint32_t>(pll / (post ? post : 256u));
}

// State machine of the HDMI transmitter and its sound FIFO, which the firmware has started
template <typename Read32>
uint32_t hdmi_clock_hz(uintptr_t cm, uint32_t crystal_hz, bool bcm2711, Read32 rd32) {
    if (bcm2711) return 108'000'000u; // fixed, bcm2711.dtsi:27,316
    const uint32_t control = rd32(cm + 0x088u), divider = rd32(cm + 0x08Cu) & 0xFFFFFFu;
    if (!(control & 1u << 4) || divider < 1u << 12) return 0;
    return static_cast<uint32_t>((uint64_t{cm_source_hz(cm, control & 0xFu, crystal_hz, false, rd32)} << 12) / divider);
}

template <typename Read32, typename Write32>
uint32_t start_pwm_clock(uintptr_t cm, uint32_t crystal_hz, bool bcm2711, Read32 rd32, Write32 wr32) {
    constexpr uint32_t kControl = 0x0A0u, kDivider = 0x0A4u, kPassword = 0x5A000000u, kEnable = 1u << 4, kBusy = 1u << 7;
    constexpr uint32_t kMaxHz = 125'000'000u;
    const uint32_t per = cm_source_hz(cm, kCmPllD, crystal_hz, bcm2711, rd32);
    const uint32_t source = per >= kMaxHz ? kCmPllD : kCmOscillator, from = per >= kMaxHz ? per : crystal_hz;
    const uint32_t divider = (from + kMaxHz - kMaxHz / 100u) / kMaxHz; // the PLL may be a few Hz above its nominal rate

    wr32(cm + kControl, kPassword | (rd32(cm + kControl) & 0xFu)); // the source stays until it stands still
    for (uint32_t i = 0; rd32(cm + kControl) & kBusy; ++i) if (i > 1'000'000u) return 0;
    wr32(cm + kDivider, kPassword | divider << 12);
    wr32(cm + kControl, kPassword | source);
    wr32(cm + kControl, kPassword | source | kEnable);
    return from / divider;
}

// Of those the firmware leaves to the ARM: a lite one is fast enough and leaves the others to 2D and wide transfers.
constexpr uint32_t audio_dma_channel(uint32_t free) {
    const uint32_t lite = free & 0x780u, any = lite ? lite : free & 0x7Fu;
    return any ? 31u - static_cast<uint32_t>(__builtin_clz(any)) : 32u;
}

// Adds the devices of the sound drivers, each with a DMA channel. `peri`: the peripherals, physical and mapped.
template <typename Tag, typename Add, typename Read32, typename Write32>
void setup_audio(uint64_t peri, const Gpio& gpio, uintptr_t map, uint32_t crystal_hz, bool bcm2711, Tag tag, Add add, Read32 rd32, Write32 wr32) {
    constexpr uint32_t kDma = 0x007000u, kDmaEnable = 0xFF0u, kClocks = 0x101000u, kPwm = 0x20C000u;
    uint32_t revision[2] = {}, channels[2] = {};
    if (!tag(kTagGetBoardRevision, revision) || !tag(kTagGetDmaChannels, channels)) return;
    const auto channel = [&]() -> uint64_t { // 0 when there is none left
        const uint32_t n = audio_dma_channel(channels[0]);
        if (n >= 32u) return 0;
        channels[0] &= ~(1u << n);
        wr32(map + kDma + kDmaEnable, rd32(map + kDma + kDmaEnable) | 1u << n);
        return peri + kDma + n * 0x100u;
    };

    const AudioJack jack = audio_jack(revision[0]);
    if (const uint32_t hz = jack.present() ? start_pwm_clock(map + kClocks, crystal_hz, bcm2711, rd32, wr32) : 0u) {
        if (const uint64_t dma = channel()) {
            gpio.function(jack.left, Gpio::kAlt0);
            gpio.function(jack.right, Gpio::kAlt0);
            hal::PlatformDevice pwm{.phys = peri + kPwm + (jack.pwm1 ? 0x800u : 0u), .size = 0x28u, .irq = 0u, .kind = abi::kPlatformBcmPwmAudio};
            pwm.clock_khz = hz / 1000u;
            hal::fdt::copy_compat_str(pwm.compat, jack.compat());
            add(pwm);
            add(hal::PlatformDevice{.phys = dma, .size = 0x100u, .irq = 0u, .kind = abi::kPlatformBcmAudioDma});
        }
    }
    if (const uint32_t hz = hdmi_clock_hz(map + kClocks, crystal_hz, bcm2711, rd32)) {
        static constinit hal::PlatformRegion regions[2]{};
        regions[0] = {peri + (bcm2711 ? 0xF20000u : 0x808000u), 0x100u, hal::kMapDevice};
        regions[1] = {channel(), 0x100u, hal::kMapDevice};
        if (!regions[1].phys) return;
        hal::PlatformDevice hdmi{.phys = peri + (bcm2711 ? 0xF00000u : 0x902000u), .size = bcm2711 ? 0x2000u : 0x600u, .irq = 0u,
                                 .kind = abi::kPlatformBcmHdmiAudio, .clock_khz = hz / 1000u};
        hdmi.regions = regions, hdmi.region_count = 2u;
        add(hdmi);
    }
}

} // namespace hal::bcm
