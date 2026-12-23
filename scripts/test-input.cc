// Host regression tests for PS/2 Set-1 and VirtIO input event translation
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cassert>
#include <initializer_list>
#include "common/terminal_input.h"
#include "drivers/ps2/driver.cc"
#include "drivers/virtio-input/driver.cc"

namespace {

struct Events {
    abi::InputEvent key{}, mouse{};
    unsigned keys = 0, movements = 0;

    hid::EventSink sink() {
        return {
            [](void* ctx, const abi::InputEvent& ev) {
                auto& state = *static_cast<Events*>(ctx);
                state.key = ev;
                ++state.keys;
            },
            [](void* ctx, const abi::InputEvent& ev) {
                auto& state = *static_cast<Events*>(ctx);
                state.mouse = ev;
                ++state.movements;
            },
            this,
        };
    }
};

template <typename Send>
void check_pair(Events& events, Send send, unsigned left, unsigned right, uint8_t mod) {
    for (unsigned i = 0; i < 2; ++i) {
        const unsigned first = i ? right : left, second = i ? left : right;
        send(first, true);
        assert(events.key.mods == mod);
        send(second, true);
        send(second, true); // Repeated make codes must not require extra releases.
        send(first, false);
        assert(events.key.mods == mod && events.key.value == 0);
        send(30, true);
        assert(events.key.mods == mod && events.key.ascii == (mod == abi::kModShift ? 'A' : 'a'));
        send(30, false);
        send(second, false);
        assert(events.key.mods == 0);
    }
}

void check_set1(hid::HidDev* dev, void (*feed)(hid::HidDev*, uint8_t, const hid::EventSink&)) {
    Events events;
    const auto sink = events.sink();
    auto send = [&](unsigned code, bool down) {
        if (code > 0xff) feed(dev, 0xe0, sink);
        feed(dev, static_cast<uint8_t>(code | (down ? 0 : 0x80)), sink);
    };
    check_pair(events, send, 0x2a, 0x36, abi::kModShift);
    check_pair(events, send, 0x1d, 0xe01d, abi::kModCtrl);
    check_pair(events, send, 0x38, 0xe038, abi::kModAlt);
    for (const unsigned code : {0xe020u, 0xe02eu, 0xe030u}) {
        send(code, true);
        assert(events.key.code == code && events.key.value == 1 && !events.key.ascii);
        send(code, false);
        assert(events.key.code == code && events.key.value == 0);
        send(code & 0xff, true);
        assert(!hid::speaker_key(events.key.code) && events.key.ascii);
        send(code & 0xff, false);
    }
    const unsigned count = events.keys;
    send(0xe02a, true); // Fake Shift in PrintScreen.
    assert(events.keys == count);
    send(30, true);
    assert(events.key.ascii == 'a' && events.key.mods == 0);
}

} // namespace

int main() {
    abi::InputEvent key{};
    key.ascii = 'c';
    assert(usr::terminal_ascii(key) == 'c');
    key.mods = abi::kModCtrl;
    assert(usr::terminal_ascii(key) == 3);
    key.ascii = 'D';
    assert(usr::terminal_ascii(key) == 4);
    key.ascii = '1';
    assert(usr::terminal_ascii(key) == '1');
    assert(!__builtin_strcmp(usr::terminal_key_sequence(0x53), "\x1b[3~"));
    assert(!__builtin_strcmp(usr::terminal_key_sequence(111), "\x1b[3~"));
    assert(!__builtin_strcmp(usr::terminal_key_sequence(0x4b), "\x1b[D"));
    assert(!__builtin_strcmp(usr::terminal_key_sequence(106), "\x1b[C"));
    assert(!usr::terminal_key_sequence(0));

    hid::Ps2Dev ps2{};
    hid::VirtioInputDev virtio{};
    check_set1(&ps2.base, hid::ps2_feed_scancode);
    check_set1(&virtio.base, hid::vinp_feed_scancode);

    // Only the HP panel quirk gives these extended codes a brightness action.
    char header[] = "DSDT......HPQOEM8417    ";
    assert(hid::hp_panel_keys(header, 24) && !hid::hp_panel_keys(header, 23));
    header[19] = '8';
    assert(!hid::hp_panel_keys(header, 24));
    {
        Events panel;
        const auto input = panel.sink();
        for (const uint8_t code : {0x12, 0x17}) {
            for (bool hp : {false, true}) {
                ps2.keyboard.hp_brightness = hp;
                for (uint8_t release : {0, 0x80}) {
                    ps2.keyboard.feed_set1(0xe0, input);
                    ps2.keyboard.feed_set1(code | release, input);
                    assert(!panel.key.ascii && panel.key.value == !release);
                    assert(hid::brightness_direction(panel.key.code) == (hp ? (code == 0x12 ? -1 : 1) : 0));
                    ps2.keyboard.feed_set1(code | release, input);
                    assert(panel.key.code == code && panel.key.ascii == (code == 0x12 ? 'e' : 'i'));
                    assert(!hid::brightness_direction(panel.key.code));
                }
            }
        }
    }

    Events events;
    const auto sink = events.sink();
    auto send = [&](unsigned code, bool down) {
        hid::translate_evdev(&virtio, 1, code, down, sink);
    };
    check_pair(events, send, 42, 54, abi::kModShift);
    check_pair(events, send, 29, 97, abi::kModCtrl);
    check_pair(events, send, 56, 100, abi::kModAlt);

    // Keep independent modifier bits when a repeated key from the same side is released.
    send(54, true);
    send(97, true);
    hid::translate_evdev(&virtio, 1, 97, 2, sink); // EV_KEY auto-repeat
    assert(events.key.mods == (abi::kModCtrl | abi::kModShift));
    send(97, false);
    assert(events.key.mods == abi::kModShift);
    send(54, false);
    assert(events.key.mods == 0);

    // evdev REL_WHEEL is 8. Axis 2 is REL_Z and must not become wheel motion.
    hid::translate_evdev(&virtio, 2, 2, 1, sink);
    hid::translate_evdev(&virtio, 2, 8, 0, sink);
    assert(events.movements == 0);
    for (uint16_t axis = 0; axis < 3; ++axis) {
        const int delta = axis == 2 ? -3 : 2;
        hid::translate_evdev(&virtio, 2, axis == 2 ? 8 : axis, delta, sink);
        assert(events.movements == axis + 1u);
        assert(events.mouse.type == static_cast<uint16_t>(abi::InputEvType::kRel));
        assert(events.mouse.code == axis && events.mouse.value == delta);
    }
}
