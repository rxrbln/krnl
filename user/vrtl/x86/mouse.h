// vrtl: the mouse driver of DOS programs (INT 33h), whose pointer is that of the window
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "vm.h"

namespace vrtl {

class Machine;

class Mouse {
public:
    static constexpr uint8_t kVector = 0x33, kIrqVector = 0x74;
    static constexpr uint32_t kButtons = 3;

    explicit Mouse(Vm& vm) : _vm(vm) {}
    void install(); // its code in the ROM, and the vector of its interrupt
    void call(Machine& machine, abi::x86::VmRegs& g);      // INT 33h
    void interrupt(Machine& machine, abi::x86::VmRegs& g); // the OUT of its interrupt handler: sets up the call of the program's
    void set_callback(uint16_t mask, uint16_t segment, uint16_t offset);
    void save_state(uint32_t linear_at) const;
    void restore_state(uint32_t linear_at);
    // From the screen: where the pointer is in a picture of that size, and the buttons that are down
    void moved(Machine& machine, int32_t x, int32_t y, uint32_t width, uint32_t height, uint32_t buttons);
    // Where to draw the pointer in such a picture; false: it is hidden
    bool pointer(Machine& machine, uint32_t width, uint32_t height, int32_t& x, int32_t& y) const;

private:
    enum Event : uint16_t { kMoved = 1 }; // then a bit for each press and release, from the left button on
    struct Button {
        uint16_t presses = 0, releases = 0;
        int16_t press_x = 0, press_y = 0, release_x = 0, release_y = 0;
    };
    struct State { // what functions 16h and 17h save and restore
        int16_t x = 0, y = 0, min_x = 0, max_x = 639, min_y = 0, max_y = 199;
        int16_t motion_x = 0, motion_y = 0; // mickeys since function 0Bh
        int16_t hidden = 1;                 // the pointer shows at 0
        uint16_t buttons = 0, mask = 0, handler[2] = {}, ratio_x = 8, ratio_y = 16, threshold = 64, page = 0;
        Button button[kButtons];
    };
    static void size(Machine& machine, uint32_t& width, uint32_t& height, uint32_t& cell); // of the coordinates in the mode
    void reset(Machine& machine);
    void clamp();

    Vm& _vm;
    State _s{};
    uint16_t _pending = 0; // events the handler has not been called for
    int16_t _mickeys_x = 0, _mickeys_y = 0;
};

} // namespace vrtl
