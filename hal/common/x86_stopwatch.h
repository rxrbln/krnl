// Elapsed time before timer interrupts run: HPET, or PIT channel 2 without one
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stdint.h>

#include "acpi.h"

namespace hal::x86 {

class Stopwatch {
public:
    explicit Stopwatch(const HpetState& hpet) : hpet_(hpet) {
        if (hpet_.active) {
            start_ = hpet_read_counter(hpet_);
            return;
        }
        out8(0x61, static_cast<uint8_t>((in8(0x61) & 0xFCu) | 1u)); // gate on, speaker off
        out8(0x43, 0xB4); // rate generator over the full 16 bits
        out8(0x42, 0);
        out8(0x42, 0);
        last_ = pit_count();
    }

    // With the PIT, call at least every 50 ms. A missed period only makes the wait longer.
    uint32_t us() {
        if (hpet_.active) {
            const uint64_t fs = (hpet_read_counter(hpet_) - start_) * hpet_.period_fs;
            return static_cast<uint32_t>(fs / 1000000000u);
        }
        const uint16_t now = pit_count();
        const uint16_t delta = static_cast<uint16_t>(last_ - now);
        last_ = now;
        same_ = delta ? 0 : same_ + 1;
        ticks_ += same_ > 1000u ? 1u : delta; // a stopped PIT must not stop the caller: a poll takes about one tick
        return static_cast<uint32_t>((ticks_ * 1000000u) / 1193182u);
    }

private:
    static void out8(uint16_t port, uint8_t v) { asm volatile("outb %0, %1" : : "a"(v), "Nd"(port)); }
    static uint8_t in8(uint16_t port) {
        uint8_t v;
        asm volatile("inb %1, %0" : "=a"(v) : "Nd"(port));
        return v;
    }
    static uint16_t pit_count() {
        out8(0x43, 0x80); // latch channel 2
        const uint8_t lo = in8(0x42);
        return static_cast<uint16_t>(lo | (in8(0x42) << 8));
    }

    const HpetState& hpet_;
    uint64_t start_ = 0, ticks_ = 0;
    uint32_t same_ = 0;
    uint16_t last_ = 0;
};

} // namespace hal::x86
