// vrtl: the 8254 timer with the speaker port
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "clock.h"

#include <stdint.h>

namespace vrtl {

// Time is in nanoseconds of CLOCK_MONOTONIC.
class Pit {
public:
    bool io(uint16_t port, bool in, uint8_t& v, uint64_t now);
    uint64_t next_irq() const { return _channels[0].due; }
    bool irq_due(uint64_t now); // takes one interrupt of channel 0
    bool speaker_on() const;
    int32_t speaker_sample(uint64_t now) const;
    bool take_speaker_touched() {
        const bool t = _speaker_touched;
        _speaker_touched = false;
        return t;
    }

private:
    struct Channel {
        uint8_t mode = 0, access = 3;
        bool gate = true, counting = false, high_next = false, latched = false;
        uint8_t low = 0;
        uint16_t latch = 0, held = 0; // held: where a control word has stopped it
        uint32_t reload = 0;     // 1 .. 65536
        uint64_t start = 0;      // when it began to count, or counted ticks while the gate is low
        uint64_t due = kNever;   // the next rising edge of its output

        uint64_t ticks(uint64_t now) const;
        uint16_t count(uint64_t now) const;
        bool out(uint64_t now) const;
        void load(uint32_t value, uint64_t now);
        void set_gate(bool on, uint64_t now);
        uint8_t read(uint64_t now);
        void write(uint8_t v, uint64_t now);
    };
    Channel _channels[3];
    uint8_t _port61 = 0;
    bool _speaker_touched = false;
};

} // namespace vrtl
