// CI20 sound: the audio controller with the codec of the JZ4780, the DMA controller and the headphone jack
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "abi/ingenic_aic.h"
#include "audio_clock.h"
#include "soc.h"

namespace ci20 {

// JZ4780 Programming Manual 12.2 and 23.5; the gates: Linux jz4780-cgu.c:592,658
constexpr uint32_t kAicBase = 0x10020000u, kAicSize = 0x1000u;
constexpr uint32_t kPdmaBase = 0x13420000u, kPdmaSize = 0x2000u;
constexpr uint32_t kClkgr0Aic = 1u << 8, kClkgr0Pdma = 1u << 21;

// DMAC: a word per clock for the MSC and AIC FIFOs as Linux sets it, dma-jz4780.c:949; both address error bits clear
constexpr uint32_t kPdmaControl = 0x1000u, kPdmacEnable = 1u << 0, kPdmacFastMsc = 1u << 31, kPdmacFastAic = 1u << 27;

// Linux 3.18 of the vendor, sound/soc/jz4780/ci20.c:30-32,53-61,206-219: the mute is active high, a plug pulls the detect
// pin low, and a rising edge of the microphone switch starts its detection of the headset wiring.
constexpr uint32_t kHpMutePin = 13u, kHpDetectPin = 7u, kMicSwitchPin = 14u; // ports D, E, F

constexpr uint32_t kSoundMem = 64u << 10; // descriptors and recorded samples, which the CPU reads uncached

inline void add_sound() {
    gpio_output(kPortD, kHpMutePin, true);
    gpio_input(kPortE, kHpDetectPin);
    gpio_output(kPortF, kMicSwitchPin, false);
    reg_w(kCguBase + kCguClkgr0, reg_r(kCguBase + kCguClkgr0) & ~(kClkgr0Aic | kClkgr0Pdma));
    reg_w(kPdmaBase + kPdmaControl, kPdmacEnable | kPdmacFastMsc | kPdmacFastAic);

    void* mem = g_mem.alloc(kSoundMem, kRamLow);
    auto* regions = static_cast<hal::PlatformRegion*>(g_mem.alloc(2u * sizeof(hal::PlatformRegion), kRamLow));
    if (!mem || !regions) return;
    const uint32_t phys = static_cast<uint32_t>(virt_to_phys(reinterpret_cast<uintptr_t>(mem)));
    cache_clean(phys, kSoundMem);
    regions[0] = {kPdmaBase, kPdmaSize, hal::kMapDevice};
    regions[1] = {phys, kSoundMem, hal::kMapDevice};
    hal::PlatformDevice* dev = g_devices.add();
    if (!dev) return;
    dev->phys = kAicBase;
    dev->size = kAicSize;
    dev->kind = abi::kPlatformIngenicAic;
    dev->regions = regions;
    dev->region_count = 2;
}

inline int32_t sound_call(abi::PlatformCall& call) {
    if (call.data_len) return abi::kErrInval;
    if (call.op == abi::kAicClock) {
        if (call.arg[0] > ~0u) return abi::kErrInval;
        SocIo io;
        const int32_t r = set_audio_clock(io, static_cast<uint32_t>(call.arg[0]));
        call.ret[0] = r ? 0 : call.arg[0];
        return r;
    }
    if (call.op == abi::kAicMute) {
        if (call.arg[0] > 1u) return abi::kErrInval;
        gpio_output(kPortD, kHpMutePin, call.arg[0]);
        return 0;
    }
    if (call.op != abi::kAicJack) return abi::kErrNotImpl;
    const bool plugged = !(reg_r(gpio_reg(kPortE, kGpioPin)) >> kHpDetectPin & 1u);
    gpio_output(kPortF, kMicSwitchPin, plugged);
    call.ret[0] = plugged;
    return 0;
}

} // namespace ci20
