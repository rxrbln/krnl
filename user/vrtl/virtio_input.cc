// vrtl: the VirtIO input device: a keyboard with a mouse, whose events come from the window of the screen
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "virtio_input.h"

#include "libc/string.h"

namespace vrtl {

using namespace hw;

constexpr uint16_t kLastKey = 0x7F; // of a keyboard, in Linux's numbers
constexpr uint16_t kInputAbs = 3, kInputAbsX = 0, kInputAbsY = 1, kInputRelWheel = 8;
constexpr uint16_t kInputAbsMtSlot = 0x2F, kInputAbsMtTouchMajor = 0x30, kInputAbsMtPosX = 0x35,
                   kInputAbsMtPosY = 0x36, kInputAbsMtTrackingId = 0x39, kInputAbsMtPressure = 0x3A;
constexpr uint16_t kInputBtnTouch = 0x14A;
constexpr uint32_t kInputPropDirect = 0x01;
constexpr uint32_t kAbsMax = 32767, kMtMaxSlots = 9;
// Android navigation & hardware keys (Linux input-event-codes.h)
constexpr uint32_t kAndroidExtraKeys[] = {114, 115, 116, 139, 158, 172, 217, 580};

VirtioInput::VirtioInput(Vm& vm, Mode mode)
    : VirtioDevice(vm, {kVirtioPciVendor, kVirtioPciModern + kVirtioIdInput, kVirtioIdInput, 0x09, 0x80, 1}, 0, kVirtioInputQueues),
      _mode(mode) {}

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
    memset(_config.data, 0, sizeof(_config.data));
    size_t n = 0;
    const auto set = [&](uint32_t bit) {
        if (bit / 8u >= sizeof(_config.data)) return;
        _config.data[bit / 8u] |= static_cast<uint8_t>(1u << bit % 8u);
        if (bit / 8u + 1u > n) n = bit / 8u + 1u;
    };
    const auto put_str = [&](const char* s) {
        n = strlen(s);
        if (n > sizeof(_config.data)) n = sizeof(_config.data);
        memcpy(_config.data, s, n);
    };
    switch (_config.select) {
    case kVirtioInputName:
        put_str(_mode == Mode::kTouchscreen     ? "vrtl touchscreen"
              : _mode == Mode::kAndroidKeyboard ? "vrtl android keyboard"
                                                : "vrtl keyboard and mouse");
        break;
    case kVirtioInputSerial:
        put_str(_mode == Mode::kTouchscreen ? "vrtl-touch0" : "vrtl-kbd0");
        break;
    case kVirtioInputIds: {
        const uint16_t prod = _mode == Mode::kTouchscreen ? 2u : _mode == Mode::kAndroidKeyboard ? 3u : 1u;
        const VirtioInputIds ids{kInputBusVirtual, kVirtioPciVendor, prod, 1};
        memcpy(_config.data, &ids, n = sizeof(ids));
        break;
    }
    case kVirtioInputProperties:
        if (_mode == Mode::kTouchscreen) set(kInputPropDirect);
        break;
    case kVirtioInputEventBits:
        if (_mode == Mode::kTouchscreen) {
            if (_config.subsel == kInputKey) set(kInputBtnTouch);
            if (_config.subsel == kInputAbs) {
                set(kInputAbsX);
                set(kInputAbsY);
                set(kInputAbsMtSlot);
                set(kInputAbsMtTouchMajor);
                set(kInputAbsMtPosX);
                set(kInputAbsMtPosY);
                set(kInputAbsMtTrackingId);
                set(kInputAbsMtPressure);
            }
            break;
        }
        if (_config.subsel == kInputKey) {
            for (uint32_t key = 1; key <= kLastKey; ++key) set(key);
            for (const uint32_t button : {kInputButtonLeft, kInputButtonRight, kInputButtonMiddle}) set(button);
            if (_mode == Mode::kAndroidKeyboard)
                for (const uint32_t key : kAndroidExtraKeys) set(key);
        }
        if (_config.subsel == kInputRel) set(kInputRelX), set(kInputRelY), set(kInputRelWheel);
        if (_config.subsel == kInputAbs) set(kInputAbsX), set(kInputAbsY);
        break;
    case kVirtioInputAbsInfo: {
        struct AbsInfo { uint32_t min, max, fuzz, flat, res; };
        if (_config.subsel == kInputAbsX || _config.subsel == kInputAbsY ||
            (_mode == Mode::kTouchscreen && (_config.subsel == kInputAbsMtPosX || _config.subsel == kInputAbsMtPosY))) {
            const AbsInfo info{0, kAbsMax, 0, 0, 0};
            memcpy(_config.data, &info, n = sizeof(info));
        } else if (_mode == Mode::kTouchscreen && _config.subsel == kInputAbsMtSlot) {
            const AbsInfo info{0, kMtMaxSlots, 0, 0, 0};
            memcpy(_config.data, &info, n = sizeof(info));
        } else if (_mode == Mode::kTouchscreen && _config.subsel == kInputAbsMtTrackingId) {
            const AbsInfo info{0, 65535u, 0, 0, 0};
            memcpy(_config.data, &info, n = sizeof(info));
        } else if (_mode == Mode::kTouchscreen &&
                   (_config.subsel == kInputAbsMtTouchMajor || _config.subsel == kInputAbsMtPressure)) {
            const AbsInfo info{0, 255u, 0, 0, 0};
            memcpy(_config.data, &info, n = sizeof(info));
        }
        break;
    }
    default: break;
    }
    _config.size = static_cast<uint8_t>(n);
}

void VirtioInput::send_batch(const VirtioInputEvent* events, size_t count) {
    if (count > sizeof(_ev_chains) / sizeof(_ev_chains[0])) return;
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

void VirtioInput::send_touch_down(uint32_t slot, int32_t tracking_id, uint32_t x, uint32_t y) {
    const VirtioInputEvent ev[9] = {
        {kInputAbs, kInputAbsMtSlot, slot},
        {kInputAbs, kInputAbsMtTrackingId, static_cast<uint32_t>(tracking_id)},
        {kInputAbs, kInputAbsMtPosX, x},
        {kInputAbs, kInputAbsMtPosY, y},
        {kInputAbs, kInputAbsMtPressure, 128u},
        {kInputKey, kInputBtnTouch, 1u},
        {kInputAbs, kInputAbsX, x},
        {kInputAbs, kInputAbsY, y},
        {kInputSyn, 0, 0},
    };
    send_batch(ev, 9);
}

void VirtioInput::send_touch_move(uint32_t slot, uint32_t x, uint32_t y) {
    const VirtioInputEvent ev[6] = {
        {kInputAbs, kInputAbsMtSlot, slot},
        {kInputAbs, kInputAbsMtPosX, x},
        {kInputAbs, kInputAbsMtPosY, y},
        {kInputAbs, kInputAbsX, x},
        {kInputAbs, kInputAbsY, y},
        {kInputSyn, 0, 0},
    };
    send_batch(ev, 6);
}

void VirtioInput::send_touch_up(uint32_t slot) {
    const VirtioInputEvent ev[4] = {
        {kInputAbs, kInputAbsMtSlot, slot},
        {kInputAbs, kInputAbsMtTrackingId, 0xFFFFFFFFu}, // -1 releases contact in MT-B
        {kInputKey, kInputBtnTouch, 0u},
        {kInputSyn, 0, 0},
    };
    send_batch(ev, 4);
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
