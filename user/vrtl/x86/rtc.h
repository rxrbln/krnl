// vrtl: the CMOS clock
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace vrtl {

class Rtc {
public:
    void set_memory(uint64_t ram_bytes);
    void io(uint16_t port, bool in, uint8_t& v);

private:
    uint8_t _index = 0, _ram[128]{};
};

} // namespace vrtl
