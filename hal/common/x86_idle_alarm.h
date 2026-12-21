// Two-thread Atom: PIT channel 0 backs up local deadlines while MWAIT may stop the LAPIC.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace hal::x86 {

// Serialized with IRQ0. Times are absolute HPET ticks. An early wake need
// not cancel the PIT: the resulting stale interrupt checks both slots again.
struct IdleAlarm {
    uint64_t at[2]{};
    uint64_t armed = 0;

    // Only shorten an existing alarm. Otherwise repeated entries by one
    // thread could keep postponing the other thread's interrupt.
    bool join(uint32_t cpu, uint64_t deadline) {
        at[cpu] = deadline;
        if (armed && armed <= deadline) return false;
        armed = deadline;
        return true;
    }

    void leave(uint32_t cpu) { at[cpu] = 0; }

    // A long sleep can span several 16-bit PIT counts.
    uint32_t interrupt(uint64_t now) {
        uint32_t due = 0;
        armed = 0;
        for (uint32_t i = 0; i < 2; ++i) {
            if (!at[i]) continue;
            if (at[i] <= now) {
                due |= 1u << i;
                at[i] = 0;
            } else if (!armed || at[i] < armed) armed = at[i];
        }
        return due;
    }
};

} // namespace hal::x86
