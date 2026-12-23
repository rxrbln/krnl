// Bluetooth HID Host profile (Classic HID + BLE HOGP) for krnl
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace bt {

// Classic HID transaction types (upper nibble of HIDP header byte)
constexpr uint8_t kHidTransHandshake   = 0x0u;
constexpr uint8_t kHidTransControl     = 0x1u;
constexpr uint8_t kHidTransGetReport   = 0x4u;
constexpr uint8_t kHidTransSetReport   = 0x5u;
constexpr uint8_t kHidTransGetProtocol = 0x6u;
constexpr uint8_t kHidTransSetProtocol = 0x7u;
constexpr uint8_t kHidTransData        = 0xAu;

// Common full HIDP header bytes
constexpr uint8_t kHidThdrSetProtoBoot   = 0x70u;
constexpr uint8_t kHidThdrSetProtoReport = 0x71u;
constexpr uint8_t kHidThdrGetProtocol    = 0x60u;
constexpr uint8_t kHidThdrDataInput      = 0xA1u;
constexpr uint8_t kHidThdrDataOutput     = 0xA2u;
constexpr uint8_t kHidThdrDataFeature    = 0xA3u;

// Classic Xbox HID input report 1. Keep the button mask in wire order.
struct XboxPad {
    uint16_t x1 = 0, y1 = 0, x2 = 0, y2 = 0;
    uint16_t lt = 0, rt = 0;
    uint8_t hat = 0;
    uint32_t buttons = 0;
    uint32_t reports = 0;

    bool receive(const uint8_t* data, size_t len);
};

enum class HidProtocol : uint8_t {
    kBoot   = 0,
    kReport = 1,
};

enum class HidReportType : uint8_t {
    kOther   = 0,
    kInput   = 1,
    kOutput  = 2,
    kFeature = 3,
};

enum class HidHandshake : uint8_t {
    kSuccessful          = 0x0u,
    kNotReady            = 0x1u,
    kErrInvalidReportId  = 0x2u,
    kErrUnsupportedReq   = 0x3u,
    kErrInvalidParameter = 0x4u,
    kErrUnknown          = 0xEu,
    kErrFatal            = 0xFu,
};

enum class HidDeviceKind : uint8_t {
    kAuto     = 0,
    kKeyboard = 1,
    kMouse    = 2,
};

enum class HidEventKind : uint8_t {
    kKey   = 0,
    kMouse = 1,
};

// Decoded HID input event (keyboard key-down/up or relative mouse motion/buttons)
struct HidInputEvent {
    HidEventKind kind = HidEventKind::kKey;

    // Keyboard fields (valid when kind == kKey)
    uint8_t keycode   = 0;     // USB HID Usage Page 0x07 keycode (0xE0..0xE7 for modifiers)
    uint8_t modifiers = 0;     // Bitmask: bit0=LCtrl..bit3=LGui, bit4=RCtrl..bit7=RGui
    bool    pressed   = false; // true = key down, false = key up

    // Mouse fields (valid when kind == kMouse)
    int8_t  dx      = 0;
    int8_t  dy      = 0;
    int8_t  wheel   = 0;
    uint8_t buttons = 0; // bit0=Left, bit1=Right, bit2=Middle, ...
};

// Transport & event delivery callbacks (decouples bt/profiles from bt/core)
struct HidCallbacks {
    void* ctx = nullptr;

    // Classic HID L2CAP Control channel (PSM 0x0011)
    bool (*send_ctrl)(void* ctx, const uint8_t* data, size_t len) = nullptr;
    // Classic HID L2CAP Interrupt channel (PSM 0x0013), optional (e.g. LED output reports)
    bool (*send_intr)(void* ctx, const uint8_t* data, size_t len) = nullptr;

    // Decoded keyboard/mouse input events
    void (*on_event)(void* ctx, const HidInputEvent& ev) = nullptr;
    // Raw HID report payload (without Classic HIDP 0xA1 header)
    void (*on_raw_report)(void* ctx, const uint8_t* report, size_t len) = nullptr;
    // Classic HID control handshake response
    void (*on_handshake)(void* ctx, HidHandshake status) = nullptr;
};

class HidHost {
public:
    static constexpr size_t kMaxGattReportHandles = 8;

    HidHost() = default;
    explicit HidHost(const HidCallbacks& cb) : cb_(cb) {}

    void set_callbacks(const HidCallbacks& cb) { cb_ = cb; }
    void reset();

    // Device / report-mode configuration
    void set_device_kind(HidDeviceKind kind) { device_kind_ = kind; }
    HidDeviceKind device_kind() const { return device_kind_; }

    void set_has_report_id(bool has_id) { has_report_id_ = has_id; }
    void set_report_ids(uint8_t kbd_report_id, uint8_t mouse_report_id) {
        kbd_report_id_ = kbd_report_id;
        mouse_report_id_ = mouse_report_id;
    }

    HidProtocol protocol() const { return protocol_; }
    HidHandshake last_handshake() const { return last_handshake_; }

    // Classic HID Control channel (PSM 0x0011) outbound commands
    bool set_protocol(HidProtocol proto);
    bool get_protocol();
    bool get_report(HidReportType type, uint8_t report_id = 0, bool include_report_id = false);
    bool set_report(HidReportType type, const uint8_t* payload, size_t len, bool via_intr = false);

    // Classic HID inbound L2CAP handlers
    void on_l2cap_ctrl(const uint8_t* data, size_t len);
    void on_l2cap_intr(const uint8_t* data, size_t len);

    // BLE HOGP (HID over GATT) handle registration & inbound notification handler
    void set_gatt_boot_kbd_handle(uint16_t handle) { gatt_boot_kbd_handle_ = handle; }
    void set_gatt_boot_mouse_handle(uint16_t handle) { gatt_boot_mouse_handle_ = handle; }
    bool add_gatt_report_handle(uint16_t handle, HidDeviceKind kind,
                                bool has_report_id = false, uint8_t report_id = 0);
    void clear_gatt_handles();

    void on_gatt_notification(uint16_t attr_handle, const uint8_t* data, size_t len);

    // Direct report decoder (shared by Classic HID and BLE HOGP)
    void decode_report(const uint8_t* report, size_t len,
                       HidDeviceKind hint = HidDeviceKind::kAuto,
                       bool force_strip_report_id = false);
    void decode_boot_keyboard(const uint8_t* report, size_t len);
    void decode_boot_mouse(const uint8_t* report, size_t len);

private:
    struct GattReportBinding {
        uint16_t      handle = 0;
        HidDeviceKind kind = HidDeviceKind::kAuto;
        bool          has_report_id = false;
        uint8_t       report_id = 0;
    };

    void emit_event(const HidInputEvent& ev);

    HidCallbacks  cb_{};
    HidDeviceKind device_kind_ = HidDeviceKind::kAuto;
    HidProtocol   protocol_ = HidProtocol::kBoot;
    HidHandshake  last_handshake_ = HidHandshake::kSuccessful;
    bool          has_report_id_ = false;
    uint8_t       kbd_report_id_ = 1;
    uint8_t       mouse_report_id_ = 2;

    // BLE HOGP attribute handle table
    uint16_t          gatt_boot_kbd_handle_ = 0;
    uint16_t          gatt_boot_mouse_handle_ = 0;
    GattReportBinding gatt_reports_[kMaxGattReportHandles]{};
    size_t            gatt_report_count_ = 0;

    // Boot keyboard diff state
    uint8_t prev_mods_ = 0;
    uint8_t prev_keys_[6]{};

    // Boot mouse state
    uint8_t prev_buttons_ = 0;
};

} // namespace bt
