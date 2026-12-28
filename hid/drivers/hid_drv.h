// HID keyboard and mouse driver interface and probe declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "abi/input.h"
#include "abi/pci.h"
#include "common/pci_client.h"
#include "common/ring_client.h"

namespace hid {

// Keep the E0 prefix for media keys. Their low bytes alone are D, C and B.
constexpr uint16_t kSpeakerMute = 0xe020, kVolumeDown = 0xe02e, kVolumeUp = 0xe030;

constexpr uint16_t kBrightnessDown = 0xe012, kBrightnessUp = 0xe017;

inline int brightness_direction(uint16_t code) {
    return code == kBrightnessDown ? -1 : code == kBrightnessUp ? 1 : 0;
}

inline bool speaker_key(uint16_t code) {
    return code == kSpeakerMute || code == kVolumeDown || code == kVolumeUp;
}

struct EventSink {
    void (*push_kbd)(void* ctx, const abi::InputEvent& ev) = nullptr;
    void (*push_mouse)(void* ctx, const abi::InputEvent& ev) = nullptr;
    void* ctx = nullptr;
    bool pointer_open = true;
};

struct KeyboardState {
    // Track each side independently, even when the device repeats a key press.
    uint8_t left = 0, right = 0;
    bool hp_brightness = false;
    bool ext_e0 = false;
    uint8_t ext_e1_skip = 0;

    void set_modifier(uint8_t mod, bool is_right, bool down) {
        uint8_t& side = is_right ? right : left;
        if (down) side |= mod;
        else side &= static_cast<uint8_t>(~mod);
    }

    uint8_t modifiers() const { return left | right; }
    void feed_set1(uint8_t sc, const EventSink& sink);
};

struct SynapticsInfo {
    const char* state = nullptr;
    uint32_t id = 0, caps = 0, ext = 0;
    bool valid = false, has_ext = false, restored = false;

    bool syn3027() const { return valid && has_ext && id == 0x014718 && caps == 0xD00123 && ext == 0x027C00; }
    bool multifinger() const { return valid && (caps & 0x800002u) == 0x800002u; }
    bool advanced() const { return has_ext && (ext & (1u << 19)); }
    bool image_sensor() const { return has_ext && (ext & (1u << 11)); }
};

int32_t probe_alps(const EventSink& sink, int tapping);
int32_t probe_synaptics(const EventSink& sink);
void start_elan(const EventSink& sink);
void start_syn3027(abi::IoRing& ring, const EventSink& sink);

struct SynTrial {
    bool active = false, pending = false, started = false;
    bool pointer = false; // persistent clickpad mode, separate from the timed capture
    bool saved_valid = false, changed = false, pressure = false;
    uint8_t mode = 0, index = 0, w = 0, contacts = 0;
    uint64_t deadline = 0;
    uint32_t saved = 0, single = 0, two = 0, three_plus = 0;
    uint32_t secondary = 0, contact2 = 0, contact3 = 0, bad = 0;
};

int32_t syn_trial(abi::IoRing& ring, const EventSink& sink, bool cancel, bool pointer = false);

struct Ps2AuxStats {
    uint32_t configurations = 0;
    bool keyboard_ack = false;
    SynTrial trial{};
    bool elan = false;
    uint32_t elan_id = 0, elan_fw = 0;
    bool mux = false;
    uint32_t stick = 0, scroll = 0, horizontal = 0, left = 0, right = 0;
    uint32_t taps[3]{};
    SynapticsInfo syn{};
    struct {
        uint32_t e6 = 0, e7 = 0;
        const char* state = nullptr;
        bool restored = false;
    } alps;
    bool ack = false;
    bool stream_ack = false;
    uint32_t packets = 0;
    uint32_t bytes = 0;
    uint32_t errors = 0;
    uint32_t unsynced = 0;
    uint32_t moves = 0;
};

struct HidDev {
    const Ps2AuxStats* ps2_aux = nullptr;
    const char* name = nullptr;
    bool hw_present = false;
    uint32_t kbd_irq = 0;
    uint32_t mouse_irq = 0;
    uint32_t poll_ms = 0; // longest wait between two looks at hardware that does not announce its input, 0 = none needed
    // A futex word that changes with new input; arm() returns the value to wait for, before the last look.
    const uint32_t* event = nullptr;
    uint32_t (*arm)(HidDev* self) = nullptr;

    void (*poll_hw)(HidDev* self, abi::IoRing& ring, const EventSink& sink) = nullptr;
    void (*feed_scancode)(HidDev* self, uint8_t sc, const EventSink& sink) = nullptr;
    void (*feed_mouse_byte)(HidDev* self, uint8_t b, const EventSink& sink) = nullptr;
    void (*suspend)(HidDev* self, abi::IoRing& ring) = nullptr;
    void (*resume)(HidDev* self, abi::IoRing& ring) = nullptr;
};

struct GameportDev {
    const char* name = nullptr;
    bool hw_present = false;
    uint16_t io_port = 0;
    uint16_t axes[4]{};
    uint8_t buttons = 0;
    void (*poll)(GameportDev* self, const EventSink& sink) = nullptr;
};

HidDev* probe_ps2(abi::IoRing& ring);
bool retry_ps2(abi::IoRing& ring, const Ps2AuxStats* expected);
HidDev* probe_i2c_hid(abi::IoRing& ring);
HidDev* probe_apple_spi_hid(abi::IoRing& ring);
HidDev* probe_apple_dockchannel_hid(abi::IoRing& ring);
HidDev* probe_rk_gamepad(abi::IoRing& ring);
GameportDev* probe_gameport_isa(abi::IoRing& ring);
HidDev* probe_hid_ipc(abi::IoRing& ring);
HidDev* probe_virtio_input_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
HidDev* probe_ioc3_ps2_pci(abi::IoRing& ring, const abi::PciDevInfo& pinfo);
HidDev* probe_hid(abi::IoRing& ring);

} // namespace hid
