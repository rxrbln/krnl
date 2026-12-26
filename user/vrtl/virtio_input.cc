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

bool VirtioInput::put(const VirtioInputEvent& e) {
    Chain chain;
    Virtqueue& q = queue(kVirtioInputEvents);
    if (!q.pop(_vm, chain)) return false;
    q.push(_vm, chain, chain.put(0, e) ? sizeof(e) : 0);
    return true;
}

void VirtioInput::send(uint16_t type, uint16_t code, uint32_t value) {
    Guard guard(queue(kVirtioInputEvents).mutex);
    if (!running() || !put({type, code, value}) || !put({kInputSyn, 0, 0})) return;
    interrupt(kVirtioInputEvents);
}

void VirtioInput::send_abs(uint32_t x, uint32_t y) {
    Guard guard(queue(kVirtioInputEvents).mutex);
    if (!running() || !put({kInputAbs, kInputAbsX, x}) || !put({kInputAbs, kInputAbsY, y}) || !put({kInputSyn, 0, 0})) return;
    interrupt(kVirtioInputEvents);
}

// What the driver sends, such as the state of LEDs, is taken and not used.
void VirtioInput::notify(uint32_t i) {
    if (i != kVirtioInputStatus) return;
    Virtqueue& q = queue(i);
    Guard guard(q.mutex);
    uint32_t popped = 0;
    for (Chain chain; popped < q.size && running() && q.pop(_vm, chain); ++popped) q.put(_vm, chain.head(), 0);
    if (popped) {
        q.publish(_vm);
        interrupt(i);
    }
}

} // namespace vrtl
