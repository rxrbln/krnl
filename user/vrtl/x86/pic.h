// vrtl: the two 8259A interrupt controllers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace vrtl {

// One 8259A
class Pic {
public:
    void set_line(uint32_t line, bool high);
    int32_t pending() const; // the line to deliver, or -1
    bool in_service(uint32_t line) const { return line < 8u && ((_isr >> line) & 1u); }
    uint8_t ack(uint32_t line);
    uint8_t spurious() const { return static_cast<uint8_t>(_base + 7u); }
    uint8_t read_cmd() const { return _read_isr ? _isr : _irr; }
    uint8_t read_data() const { return _imr; }
    void write_cmd(uint8_t v);
    void write_data(uint8_t v);

    uint8_t level = 0; // ELCR

private:
    uint8_t _lines = 0, _irr = 0, _isr = 0, _imr = 0xFF, _base = 0;
    uint8_t _init = 0; // the next ICW to come through the data port, 0 = none
    bool _icw4 = false, _single = false, _auto_eoi = false, _read_isr = false;
};

// Both 8259A as the PC wires them
class Pics {
public:
    void set_irq(uint32_t irq, bool high);
    void set_level(uint16_t irqs) { _master.level = static_cast<uint8_t>(irqs), _slave.level = static_cast<uint8_t>(irqs >> 8); }
    bool pending() const { return _master.pending() >= 0; }
    bool in_service(uint32_t line) const { return _master.in_service(line); }
    uint8_t ack();
    bool io(uint16_t port, bool in, uint8_t& v);

private:
    Pic _master, _slave;
};

} // namespace vrtl
