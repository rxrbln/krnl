// vrtl: the I/O APIC
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hw/apic.h"

#include <stdint.h>

namespace vrtl {

class Machine;

class IoApic {
public:
    static constexpr uint32_t kPins = 24;

    explicit IoApic(Machine& machine) : _machine(machine) {
        for (uint64_t& e : _entries) e = hw::kIoApicMasked;
    }

    void set(uint32_t pin, bool on);
    void end_of_interrupt(uint32_t vector); // of a level-triggered one

    uint32_t read(uint32_t at) const;
    void write(uint32_t at, uint32_t v);

private:
    void deliver(uint32_t pin);

    Machine& _machine;
    uint32_t _select = 0, _lines = 0, _id = 0, _remote_irr_mask = 0;
    uint64_t _entries[kPins];
};

} // namespace vrtl
