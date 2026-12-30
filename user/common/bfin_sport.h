// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Synchronous serial ports (SPORT) of the ADSP-BF5xx Blackfin processors
#pragma once

#include "abi/platform.h"
#include "hwio.h"

namespace usr {

enum SportFlag : uint32_t { // where the bits of the first configuration register are
    kSportSigned    = 1u << 2,  // received words are sign-extended
    kSportLsbFirst  = 1u << 4,
    kSportOnTime    = 1u << 11, // sent frames start on time without new data, too: the last word goes out again
    kSportLowSync   = 1u << 12, // the frame sync is active low
    kSportLateSync  = 1u << 13, // it comes with the first bit and stays for the word, else for one clock before
    kSportFalling   = 1u << 14, // data changes with the falling edge of the clock and is taken with the rising one, else the other way round
    kSportTwoLines  = 1u << 16, // both data lines, a word of the first, then one of the second
};

struct SportFormat {
    uint32_t max_hz; // the port makes the bit clock, at most this fast; 0: it comes from outside
    uint32_t frame;  // the port makes the frame sync, one in so many clocks; 0: it comes from outside
    uint32_t bits;   // of a word, 3 to 32
    uint32_t flags;
};

struct Sport {
    enum Way : uint32_t { kSend = 0x00u, kReceive = 0x20u }; // where its registers are
    uintptr_t base;
    uint32_t clock_hz, irq;

    explicit Sport(const abi::PlatformDevInfo& dev) : base(static_cast<uintptr_t>(dev.mmio_va)), clock_hz(dev.clock_hz), irq(dev.irq) {}

    // For a DMA ring: the channel's interrupt, and the size of a word as abi::kDmaRingWidth
    uint32_t channel(Way way) const { return way == kReceive ? irq : irq + 1u; }
    static uint32_t width(const SportFormat& f) { return f.bits > 16u ? 2u : 1u; }

    uint32_t divider(uint32_t max_hz) const { return (clock_hz / 2u + max_hz - 1u) / max_hz; }
    uint32_t rate(const SportFormat& f) const { return f.max_hz ? clock_hz / 2u / divider(f.max_hz) : 0u; }

    // Its DMA ring runs already. False: the port cannot do it.
    bool start(Way way, const SportFormat& f) const {
        const uint32_t div = f.max_hz ? divider(f.max_hz) : 1u;
        if (f.bits < 3u || f.bits > 32u || div > 0x10000u || f.frame > 0x10000u || (f.frame && f.frame < f.bits)) return false;
        if (way == kReceive && f.bits > 16u && (f.flags & kSportTwoLines)) return false; // anomaly 05000326
        stop(way);
        mmio_w16(base + way + kClockDiv, static_cast<uint16_t>(div - 1u));
        mmio_w16(base + way + kFrameDiv, static_cast<uint16_t>(f.frame ? f.frame - 1u : 0u));
        mmio_w16(base + way + kConfig2, static_cast<uint16_t>(f.bits - 1u | (f.flags & kSportTwoLines ? kSecondLine : 0u)));
        mmio_w16(base + kStatus, failures(way));
        mmio_w16(base + way + kConfig1, static_cast<uint16_t>(kEnable | kSyncEachWord | (f.max_hz ? kOwnClock : 0u) | (f.frame ? kOwnSync : 0u) |
                                                              (f.flags & 0xFFFFu)));
        return true;
    }
    void stop(Way way) const {
        for (uint32_t i = 0; i < 2u; ++i) mmio_w16(base + way + kConfig1, 0); // while it runs, only the enable bit takes a write
    }
    // Since the start: received words found no room, or a frame to send had no new word
    bool failed(Way way) const { return mmio_r16(base + kStatus) & failures(way); }

private:
    static constexpr uint32_t kConfig1 = 0x00u, kConfig2 = 0x04u, kClockDiv = 0x08u, kFrameDiv = 0x0Cu, kStatus = 0x30u;
    static constexpr uint32_t kEnable = 1u << 0, kOwnClock = 1u << 1, kOwnSync = 1u << 9, kSyncEachWord = 1u << 10, kSecondLine = 1u << 8;
    static constexpr uint16_t failures(Way way) { return way == kReceive ? 1u << 2 : 1u << 4; }
};

} // namespace usr
