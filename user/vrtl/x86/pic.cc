// vrtl: the two 8259A interrupt controllers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pic.h"

#include "hw/i8259.h"

namespace vrtl {

using namespace hw;

void Pic::set_line(uint32_t line, bool high) {
    if (line >= 8u) return;
    const uint8_t bit = static_cast<uint8_t>(1u << line);
    if (level & bit) _irr = static_cast<uint8_t>(high ? _irr | bit : _irr & ~bit);
    else if (high && !(_lines & bit)) _irr |= bit;
    _lines = static_cast<uint8_t>(high ? _lines | bit : _lines & ~bit);
}

int32_t Pic::pending() const {
    const uint32_t want = _irr & ~_imr & 0xFFu;
    if (want == 0) return -1;
    const int32_t line = __builtin_ctz(want);
    return _isr != 0 && __builtin_ctz(_isr) <= line ? -1 : line;
}

uint8_t Pic::ack(uint32_t line) {
    if (line >= 8u) return spurious();
    const uint8_t bit = static_cast<uint8_t>(1u << line);
    if (!(level & bit)) _irr &= static_cast<uint8_t>(~bit);
    if (!_auto_eoi) _isr |= bit;
    return static_cast<uint8_t>(_base + line);
}

void Pic::write_cmd(uint8_t v) {
    if (v & kPicIcw1) {
        _icw4 = v & kPicIcw1Icw4;
        _single = v & kPicIcw1Single;
        _init = 2;
        _irr = _isr = _imr = 0;
        _auto_eoi = _read_isr = false;
    } else if (v & kPicOcw3) {
        if (v == kPicReadIrr || v == kPicReadIsr) _read_isr = v == kPicReadIsr;
    } else if ((v & 0xE0u) == kPicEoi) {
        _isr &= static_cast<uint8_t>(_isr - 1u);
    } else if ((v & 0xE0u) == kPicEoiSpecific) {
        _isr &= static_cast<uint8_t>(~(1u << (v & 7u)));
    }
}

void Pic::write_data(uint8_t v) {
    if (_init == 0) {
        _imr = v;
        return;
    }
    if (_init == 2) _base = v & 0xF8u;
    if (_init == 4) _auto_eoi = v & kPicIcw4AutoEoi;
    if (_init == 2 && _single) _init = 3;
    _init = _init == 2 ? 3 : _init == 3 && _icw4 ? 4 : 0;
}

void Pics::set_irq(uint32_t irq, bool high) {
    if (irq >= 16u) return;
    if (irq < 8) _master.set_line(irq, high);
    else _slave.set_line(irq - 8u, high);
    const bool slave_pend = _slave.pending() >= 0;
    if (irq >= 8 && slave_pend) _master.set_line(kPicCascadeIrq, false);
    _master.set_line(kPicCascadeIrq, slave_pend);
}

uint8_t Pics::ack() {
    const int32_t line = _master.pending();
    if (line < 0) return _master.spurious(); // spurious: must not set ISR bit 7
    const uint8_t vector = _master.ack(static_cast<uint32_t>(line));
    if (line != static_cast<int32_t>(kPicCascadeIrq)) return vector;
    const int32_t second = _slave.pending();
    const uint8_t from_slave = second < 0 ? _slave.spurious() : _slave.ack(static_cast<uint32_t>(second));
    _master.set_line(kPicCascadeIrq, false);
    _master.set_line(kPicCascadeIrq, _slave.pending() >= 0);
    return from_slave;
}

bool Pics::io(uint16_t port, bool in, uint8_t& v) {
    if (port == kElcr1 || port == kElcr2) {
        Pic& pic = port == kElcr1 ? _master : _slave;
        if (in) v = pic.level;
        else pic.level = static_cast<uint8_t>(v & (port == kElcr1 ? 0xF8u : 0xDEu));
        return true;
    }
    const bool master = port == kPic1Cmd || port == kPic1Data;
    if (!master && port != kPic2Cmd && port != kPic2Data) return false;
    Pic& pic = master ? _master : _slave;
    const bool cmd = port == kPic1Cmd || port == kPic2Cmd;
    if (in) {
        v = cmd ? pic.read_cmd() : pic.read_data();
        return true;
    }
    if (cmd) pic.write_cmd(v);
    else pic.write_data(v);
    _master.set_line(kPicCascadeIrq, false); // a new edge if the second one still has some
    _master.set_line(kPicCascadeIrq, _slave.pending() >= 0);
    return true;
}

} // namespace vrtl
