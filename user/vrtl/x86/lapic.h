// vrtl: the local APIC of a vCPU
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "clock.h"
#include "hw/apic.h"

#include <stdint.h>

namespace vrtl {

class Machine;

// The vCPU's own thread uses it, others only raise(), accepts() and id().
class Lapic {
public:
    Lapic(Machine& machine, uint32_t id) : _machine(machine), _id(id) { reset(); }

    uint32_t id() const { return _id; }
    void reset();

    bool raise(uint32_t vector, bool level); // false: it waits already
    bool accepts(uint32_t dest, bool logical) const;

    // Its registers in memory, and its MSRs; false for one it does not have
    uint32_t read(uint32_t reg) const;
    void write(uint32_t reg, uint32_t v);
    bool msr(uint32_t index, bool read, uint64_t& v);
    bool in_memory() const { return (_base & hw::kApicBaseEnable) && !x2(); }

    int32_t pending() const; // the vector to deliver, or -1
    void ack(uint32_t vector);
    bool takes_pic() const; // from the 8259A

    uint64_t deadline() const { return _due; } // of its timer
    void tick(uint64_t now);
    void set_tsc_khz(uint32_t khz) { _tsc_khz = khz; }

private:
    static constexpr uint32_t kWords = 8, kLvts = 6;
    static constexpr uint64_t kMinPeriodicNs = 10'000ull; // 100 kHz cap against tiny-period IRQ storm DoS

    bool x2() const { return __atomic_load_n(&_base, __ATOMIC_RELAXED) & hw::kApicBaseX2; }
    bool enabled() const { return (_base & hw::kApicBaseEnable) && (_svr & hw::kApicSvrEnable); }
    static int32_t highest_atomic(const uint32_t (&bits)[kWords]);
    static int32_t highest_local(const uint32_t (&bits)[kWords]);
    uint32_t priority() const;
    void eoi();
    void set_mode(uint64_t base);
    void command(uint64_t icr);
    uint32_t* lvt(uint32_t reg);
    uint32_t divisor() const;
    bool tsc_deadline_mode() const { return ((_lvts[0] >> 17) & 3u) == 2u; }
    void start_timer(uint64_t now);

    Machine& _machine;
    uint32_t _id;
    uint32_t _base = hw::kApicBaseEnable; // of kMsrApicBase
    uint32_t _irr[kWords], _isr[kWords], _tmr[kWords];
    uint32_t _tpr, _svr, _ldr, _dfr, _esr, _esr_pending, _icr_high, _icr_low, _lvts[kLvts], _initial, _divide;
    uint64_t _due = kNever, _tsc_deadline = 0;
    uint32_t _tsc_khz = 1;
};

} // namespace vrtl
