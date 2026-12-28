// vrtl: the VirtIO input device: a keyboard with a mouse, whose events come from the window of the screen
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_input.h"

#include "libc/string.h"

namespace vrtl {

using namespace hw;

constexpr uint16_t kLastKey = 0x7F; // of a keyboard, in Linux's numbers
constexpr uint16_t kInputAbs = 3, kInputAbsX = 0, kInputAbsY = 1, kInputRelWheel = 8;
constexpr uint32_t kAbsMax = 32767;

VirtioInput::VirtioInput(Vm& vm) : VirtioDevice(vm, {kVirtioPciVendor, kVirtioPciModern + kVirtioIdInput, kVirtioIdInput, 0x09, 0x80, 1}, 0, kVirtioInputQueues) {}

void VirtioInput::reset() {
    Guard guard(_mutex);
    _config = {};
}

// The driver chooses what the configuration shows.
void VirtioInput::config_write(uint32_t at, uint32_t size, uint32_t v) {
    Guard guard(_mutex);
    for (uint32_t i = 0; i < size; ++i) {
        if (at + i == offsetof(VirtioInputConfig, select)) _config.select = static_cast<uint8_t>(v >> i * 8u);
        if (at + i == offsetof(VirtioInputConfig, subsel)) _config.subsel = static_cast<uint8_t>(v >> i * 8u);
    }
    answer();
}

void VirtioInput::answer() {
    constexpr char kName[] = "vrtl keyboard and mouse";
    memset(_config.data, 0, sizeof(_config.data));
    size_t n = 0;
    const auto set = [&](uint32_t bit) {
        _config.data[bit / 8u] |= static_cast<uint8_t>(1u << bit % 8u);
        if (bit / 8u + 1u > n) n = bit / 8u + 1u;
    };
    switch (_config.select) {
    case kVirtioInputName: memcpy(_config.data, kName, n = sizeof(kName) - 1u); break;
    case kVirtioInputIds: {
        const VirtioInputIds ids{kInputBusVirtual, kVirtioPciVendor, 1, 1};
        memcpy(_config.data, &ids, n = sizeof(ids));
        break;
    }
    case kVirtioInputEventBits:
        if (_config.subsel == kInputKey) {
            for (uint32_t key = 1; key <= kLastKey; ++key) set(key);
            for (const uint32_t button : {kInputButtonLeft, kInputButtonRight, kInputButtonMiddle}) set(button);
        }
        if (_config.subsel == kInputRel) set(kInputRelX), set(kInputRelY), set(kInputRelWheel);
        if (_config.subsel == kInputAbs) set(kInputAbsX), set(kInputAbsY);
        break;
    case kVirtioInputAbsInfo:
        if (_config.subsel == kInputAbsX || _config.subsel == kInputAbsY) {
            const struct { uint32_t min, max, fuzz, flat, res; } info{0, kAbsMax, 0, 0, 0};
            memcpy(_config.data, &info, n = sizeof(info));
        }
        break;
    default: break;
    }
    _config.size = static_cast<uint8_t>(n);
}

void VirtioInput::send_batch(const VirtioInputEvent* events, size_t count) {
    Virtqueue& q = queue(kVirtioInputEvents);
    Guard guard(q.mutex);
    if (!running()) return;
    size_t popped = 0;
    for (; popped < count; ++popped) {
        if (!q.pop(_vm, _ev_chains[popped])) {
            if (popped) q.unpop(static_cast<uint16_t>(popped));
            return;
        }
    }
    for (size_t i = 0; i < count; ++i) {
        const size_t n = _ev_chains[i].put(0, events[i]) ? sizeof(events[i]) : 0u;
        q.put(_vm, _ev_chains[i].head(), n);
    }
    q.publish(_vm);
    if (running()) interrupt(kVirtioInputEvents);
}

void VirtioInput::send(uint16_t type, uint16_t code, uint32_t value) {
    const VirtioInputEvent ev[2] = {{type, code, value}, {kInputSyn, 0, 0}};
    send_batch(ev, 2);
}

void VirtioInput::send_abs(uint32_t x, uint32_t y) {
    const VirtioInputEvent ev[3] = {{kInputAbs, kInputAbsX, x}, {kInputAbs, kInputAbsY, y}, {kInputSyn, 0, 0}};
    send_batch(ev, 3);
}

// What the driver sends, such as the state of LEDs, is taken and not used.
void VirtioInput::notify(uint32_t i) {
    if (i != kVirtioInputStatus) return;
    Virtqueue& q = queue(i);
    Guard guard(q.mutex);
    const uint32_t limit = q.size;
    uint32_t popped = 0;
    Chain chain;
    do {
        for (; popped < limit && running() && q.pop(_vm, chain); ++popped) q.put(_vm, chain.head(), 0);
    } while (popped < limit && running() && q.ask(_vm, true));
    if (popped) {
        q.publish(_vm);
        if (running()) interrupt(i);
    }
    if (popped >= limit && running()) (void)q.ask(_vm, true);
}

} // namespace vrtl
