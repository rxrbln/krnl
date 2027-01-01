// vrtl: the I/O APIC (Intel 82093AA)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "ioapic.h"

#include "machine.h"

namespace vrtl {

using namespace hw;

constexpr uint32_t kVersion = 0x11, kReadOnly = kApicPending | kIoApicRemoteIrr;

void IoApic::deliver(uint32_t pin) {
    if (pin >= kPins) return;
    uint64_t& e = _entries[pin];
    if (e & kIoApicMasked) return;
    const bool level = e & kApicLevel;
    if (level && (e & kIoApicRemoteIrr)) return;
    const uint32_t mode = (static_cast<uint32_t>(e) & kApicModeMask) >> kApicModeShift;
    if (mode == kApicExtInt) return; // the 8259A reach the first vCPU by its LINT0
    const uint32_t vec = static_cast<uint32_t>(e & 0xFFu);
    if ((mode == kApicFixed || mode == kApicLowest) && vec < 16u) return; // never latch RemoteIrr on illegal vector
    const bool accepted = _machine.interrupt({.dest = static_cast<uint32_t>(e >> 56), .vector = vec, .mode = static_cast<ApicMode>(mode), .logical = (e & kApicLogical) != 0, .level = level});
    if (accepted && level && (mode == kApicFixed || mode == kApicLowest)) {
        e |= kIoApicRemoteIrr;
        _remote_irr_mask |= 1u << pin;
    }
}

void IoApic::set(uint32_t pin, bool on) {
    if (pin >= kPins) return;
    const uint32_t bit = 1u << pin, was = _lines;
    _lines = on ? _lines | bit : _lines & ~bit;
    if (on && ((_entries[pin] & kApicLevel) || !(was & bit))) deliver(pin);
}

void IoApic::end_of_interrupt(uint32_t vector) {
    uint32_t mask = _remote_irr_mask;
    if (!mask) return;
    while (mask) {
        const uint32_t pin = static_cast<uint32_t>(__builtin_ctz(mask));
        mask &= mask - 1u;
        uint64_t& e = _entries[pin];
        if ((e & 0xFFu) != vector) continue;
        e &= ~uint64_t{kIoApicRemoteIrr};
        _remote_irr_mask &= ~(1u << pin);
        if (_lines >> pin & 1u) deliver(pin);
    }
}

uint32_t IoApic::read(uint32_t at) const {
    if (at == kIoApicSelect) return _select;
    if (at != kIoApicWindow) return 0;
    if (_select == kIoApicRegId) return _id;
    if (_select == kIoApicRegVersion) return kVersion | (kPins - 1u) << 16;
    const uint32_t i = _select - kIoApicRegEntries;
    return _select >= kIoApicRegEntries && i / 2u < kPins ? static_cast<uint32_t>(_entries[i / 2u] >> (i & 1u) * 32u) : 0;
}

void IoApic::write(uint32_t at, uint32_t v) {
    if (at == kIoApicSelect) {
        _select = v & 0xFFu;
        return;
    }
    if (at != kIoApicWindow) return;
    if (_select == kIoApicRegId) {
        _id = v & 0x0F000000u;
        return;
    }
    const uint32_t i = _select - kIoApicRegEntries, pin = i / 2u;
    if (_select < kIoApicRegEntries || pin >= kPins) return;
    uint64_t& e = _entries[pin];
    if (i & 1u) e = (e & 0xFFFFFFFFu) | static_cast<uint64_t>(v) << 32;
    else e = (e & ~0xFFFFFFFFull) | (v & ~kReadOnly) | (e & kReadOnly);
    if (!(e & kApicLevel)) {
        e &= ~uint64_t{kIoApicRemoteIrr};
        _remote_irr_mask &= ~(1u << pin);
    } else if (_lines >> pin & 1u) {
        deliver(pin);
    }
}

} // namespace vrtl
