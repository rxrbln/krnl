// vrtl: the VirtIO input device: a keyboard with a mouse, whose events come from the window of the screen
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "virtio.h"

#include <vector>

namespace vrtl {

class VirtioInput : public VirtioDevice {
public:
    enum class Mode : uint8_t { kKeyboardMouse, kTouchscreen, kAndroidKeyboard };

    explicit VirtioInput(Vm& vm, Mode mode = Mode::kKeyboardMouse);

    // From any thread: an event and the report that ends it. It is lost if the guest has no buffer.
    void send(uint16_t type, uint16_t code, uint32_t value);
    void send_abs(uint32_t x, uint32_t y);
    // Linux Multi-Touch Type B (MT-B) protocol events for Android InputFlinger touchscreens.
    void send_touch_down(uint32_t slot, int32_t tracking_id, uint32_t x, uint32_t y);
    void send_touch_move(uint32_t slot, uint32_t x, uint32_t y);
    void send_touch_up(uint32_t slot);

private:
    void notify(uint32_t queue) override;
    void reset() override;
    const uint8_t* config(size_t& size) const override { return size = sizeof(_config), reinterpret_cast<const uint8_t*>(&_config); }
    void config_write(uint32_t at, uint32_t size, uint32_t v) override;
    void answer();
    void send_batch(const hw::VirtioInputEvent* events, size_t count);

    Mode _mode = Mode::kKeyboardMouse;
    Mutex _mutex; // for the configuration
    hw::VirtioInputConfig _config{};
    Chain _ev_chains[12]; // protected by queue(kVirtioInputEvents).mutex
};

} // namespace vrtl
