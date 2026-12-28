// vrtl: the 8042 keyboard controller
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hw/i8042.h"

#include <stddef.h>
#include <stdint.h>

namespace vrtl {

// The keyboard controller with a keyboard, which is only heard: there is no mouse
class Ps2 {
public:
    void io(uint16_t port, bool in, uint8_t& v);
    bool irq() const { return (_status & (hw::kPs2StatOutFull | hw::kPs2StatAux)) == hw::kPs2StatOutFull && (_config & hw::kPs2ConfigKbdIrq); }
    bool aux_irq() const { return (_status & hw::kPs2StatOutFull) && (_status & hw::kPs2StatAux) && (_config & hw::kPs2ConfigAuxIrq); }
    bool reset() const { return _reset; }
    void enable() { _config = hw::kPs2ConfigKbdIrq | hw::kPs2ConfigTranslate; } // as a BIOS does

    void key(uint8_t scan) {
        if (static_cast<uint8_t>(_tail - _head) < 255u) _keys[_tail++] = scan;
    } // of set 1, with bit 7 for the release
    size_t keys() const { return static_cast<uint8_t>(_tail - _head); } // not yet moved
    void next_key(); // moves one to the output, if it is free

private:
    void answer(uint8_t v, uint8_t status = 0);

    static constexpr uint8_t kIdle = hw::kPs2StatSystem | hw::kPs2StatUnlocked;
    uint8_t _status = kIdle, _config = 0, _data = 0, _command = 0; // _command waits for its data byte
    bool _reset = false;
    uint8_t _keys[256]{};
    uint8_t _head = 0, _tail = 0;
};

} // namespace vrtl
