// vrtl: the CMOS clock
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "clock.h"

#include <stdint.h>

namespace vrtl {

class Rtc {
public:
    void set_memory(uint64_t ram_bytes);
    void io(uint16_t port, bool in, uint8_t& v, uint64_t now = 0);
    uint64_t next_irq() const { return _next_pie; }
    bool tick(uint64_t now);
    bool irq() const { return _irq; }

private:
    void schedule(uint64_t now);

    uint8_t _index = 0, _reg_a = 0x26, _reg_b = 0x02, _reg_c = 0, _ram[128]{};
    uint64_t _next_pie = kNever;
    bool _irq = false;
};

} // namespace vrtl
