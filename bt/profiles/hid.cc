// Bluetooth HID Host profile (Classic HID + BLE HOGP) for krnl
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bt/profiles/hid.h"

namespace bt {

namespace {

constexpr uint8_t kHidUsageLeftCtrl = 0xE0u;

bool key_in_array(uint8_t key, const uint8_t keys[6]) {
    for (int i = 0; i < 6; ++i) {
        if (keys[i] == key) return true;
    }
    return false;
}

} // namespace

bool XboxPad::receive(const uint8_t* data, size_t len) {
    // HIDP DATA/Input, report ID, four little-endian axes, two 10-bit
    // triggers, hat, two button bytes and an optional consumer control.
    if (!data || (len != 17 && len != 18) || data[0] != kHidThdrDataInput || data[1] != 1)
        return false;
    auto word = [data](size_t pos) -> uint16_t {
        return static_cast<uint16_t>(data[pos] | (data[pos + 1] << 8));
    };
    x1 = word(2);
    y1 = word(4);
    x2 = word(6);
    y2 = word(8);
    lt = word(10) & 0x03ffu;
    rt = word(12) & 0x03ffu;
    hat = data[14] & 0x0fu;
    buttons = word(15);
    if (len == 18) buttons |= static_cast<uint32_t>(data[17]) << 16;
    ++reports;
    return true;
}

void HidHost::reset() {
    prev_mods_ = 0;
    for (int i = 0; i < 6; ++i) prev_keys_[i] = 0;
    prev_buttons_ = 0;
    last_handshake_ = HidHandshake::kSuccessful;
}

bool HidHost::set_protocol(HidProtocol proto) {
    if (!cb_.send_ctrl) return false;
    const uint8_t pkt = (proto == HidProtocol::kBoot)
                            ? kHidThdrSetProtoBoot
                            : kHidThdrSetProtoReport;
    if (!cb_.send_ctrl(cb_.ctx, &pkt, 1)) return false;
    protocol_ = proto;
    return true;
}

bool HidHost::get_protocol() {
    if (!cb_.send_ctrl) return false;
    const uint8_t pkt = kHidThdrGetProtocol;
    return cb_.send_ctrl(cb_.ctx, &pkt, 1);
}

bool HidHost::get_report(HidReportType type, uint8_t report_id, bool include_report_id) {
    if (!cb_.send_ctrl) return false;
    uint8_t buf[2];
    buf[0] = static_cast<uint8_t>((kHidTransGetReport << 4) |
                                  (static_cast<uint8_t>(type) & 0x03u));
    size_t len = 1;
    if (include_report_id) {
        buf[1] = report_id;
        len = 2;
    }
    return cb_.send_ctrl(cb_.ctx, buf, len);
}

bool HidHost::set_report(HidReportType type, const uint8_t* payload, size_t len, bool via_intr) {
    if (len > 63u) return false;
    auto send_fn = via_intr ? cb_.send_intr : cb_.send_ctrl;
    if (!send_fn) return false;

    uint8_t buf[64];
    const uint8_t trans = via_intr ? kHidTransData : kHidTransSetReport;
    buf[0] = static_cast<uint8_t>((trans << 4) | (static_cast<uint8_t>(type) & 0x03u));
    for (size_t i = 0; i < len; ++i) {
        buf[1 + i] = payload[i];
    }
    return send_fn(cb_.ctx, buf, 1 + len);
}

void HidHost::on_l2cap_ctrl(const uint8_t* data, size_t len) {
    if (!data || len == 0) return;

    const uint8_t thdr  = data[0];
    const uint8_t trans = (thdr >> 4) & 0x0Fu;
    const uint8_t param = thdr & 0x0Fu;

    if (trans == kHidTransHandshake) {
        last_handshake_ = static_cast<HidHandshake>(param);
        if (cb_.on_handshake) {
            cb_.on_handshake(cb_.ctx, last_handshake_);
        }
        return;
    }

    if (trans == kHidTransData) {
        const uint8_t* payload = data + 1;
        const size_t payload_len = len - 1;
        if (param == static_cast<uint8_t>(HidReportType::kOther) && payload_len == 1) {
            // Response to GET_PROTOCOL: 0 = Boot, 1 = Report
            protocol_ = (payload[0] == 0u) ? HidProtocol::kBoot : HidProtocol::kReport;
            return;
        }
        if (param == static_cast<uint8_t>(HidReportType::kInput) && payload_len > 0) {
            if (cb_.on_raw_report) {
                cb_.on_raw_report(cb_.ctx, payload, payload_len);
            }
            decode_report(payload, payload_len, device_kind_, has_report_id_);
        }
    }
}

void HidHost::on_l2cap_intr(const uint8_t* data, size_t len) {
    if (!data || len < 2) return;

    // Classic HID Interrupt channel carries DATA|INPUT (0xA1) + report payload
    if (data[0] != kHidThdrDataInput) return;

    const uint8_t* report = data + 1;
    const size_t report_len = len - 1;

    if (cb_.on_raw_report) {
        cb_.on_raw_report(cb_.ctx, report, report_len);
    }

    decode_report(report, report_len, device_kind_, has_report_id_);
}

bool HidHost::add_gatt_report_handle(uint16_t handle, HidDeviceKind kind,
                                     bool has_report_id, uint8_t report_id) {
    if (handle == 0) return false;
    for (size_t i = 0; i < gatt_report_count_; ++i) {
        if (gatt_reports_[i].handle == handle) {
            gatt_reports_[i].kind = kind;
            gatt_reports_[i].has_report_id = has_report_id;
            gatt_reports_[i].report_id = report_id;
            return true;
        }
    }
    if (gatt_report_count_ >= kMaxGattReportHandles) return false;
    gatt_reports_[gatt_report_count_++] = {handle, kind, has_report_id, report_id};
    return true;
}

void HidHost::clear_gatt_handles() {
    gatt_boot_kbd_handle_ = 0;
    gatt_boot_mouse_handle_ = 0;
    gatt_report_count_ = 0;
}

void HidHost::on_gatt_notification(uint16_t attr_handle, const uint8_t* data, size_t len) {
    if (!data || len == 0) return;

    if (cb_.on_raw_report) {
        cb_.on_raw_report(cb_.ctx, data, len);
    }

    if (attr_handle != 0 && attr_handle == gatt_boot_kbd_handle_) {
        decode_boot_keyboard(data, len);
        return;
    }
    if (attr_handle != 0 && attr_handle == gatt_boot_mouse_handle_) {
        decode_boot_mouse(data, len);
        return;
    }

    for (size_t i = 0; i < gatt_report_count_; ++i) {
        if (gatt_reports_[i].handle == attr_handle) {
            decode_report(data, len, gatt_reports_[i].kind, gatt_reports_[i].has_report_id);
            return;
        }
    }

    // Fallback: auto-detect boot keyboard / boot mouse / report-ID format
    decode_report(data, len, device_kind_, has_report_id_);
}

void HidHost::decode_report(const uint8_t* report, size_t len,
                            HidDeviceKind hint, bool force_strip_report_id) {
    if (!report || len == 0) return;

    const uint8_t* body = report;
    size_t body_len = len;
    HidDeviceKind kind = hint;

    if (force_strip_report_id) {
        if (body_len < 2) return;
        const uint8_t rid = body[0];
        body += 1;
        body_len -= 1;
        if (kind == HidDeviceKind::kAuto) {
            if (rid == kbd_report_id_ && body_len >= 8) {
                kind = HidDeviceKind::kKeyboard;
            } else if (rid == mouse_report_id_ && body_len >= 3 && body_len <= 4) {
                kind = HidDeviceKind::kMouse;
            }
        }
    } else if (kind == HidDeviceKind::kAuto) {
        // Detect standard Report-mode prefix when length matches (1 + boot length)
        if (body_len == 9 && body[0] == kbd_report_id_) {
            body += 1;
            body_len -= 1;
            kind = HidDeviceKind::kKeyboard;
        } else if ((body_len == 4 || body_len == 5) &&
                   protocol_ == HidProtocol::kReport &&
                   body[0] == mouse_report_id_) {
            body += 1;
            body_len -= 1;
            kind = HidDeviceKind::kMouse;
        }
    } else if (kind == HidDeviceKind::kKeyboard && body_len == 9 && body[0] == kbd_report_id_) {
        body += 1;
        body_len -= 1;
    } else if (kind == HidDeviceKind::kMouse && body_len == 5 && body[0] == mouse_report_id_) {
        body += 1;
        body_len -= 1;
    }

    if (kind == HidDeviceKind::kKeyboard) {
        decode_boot_keyboard(body, body_len);
    } else if (kind == HidDeviceKind::kMouse) {
        decode_boot_mouse(body, body_len);
    } else {
        // Auto-detect by standard Boot report lengths
        if (body_len == 8) {
            decode_boot_keyboard(body, body_len);
        } else if (body_len == 3 || body_len == 4) {
            decode_boot_mouse(body, body_len);
        }
    }
}

void HidHost::decode_boot_keyboard(const uint8_t* report, size_t len) {
    if (!report || len < 8) return;

    const uint8_t mods = report[0];
    const uint8_t* keys = report + 2;

    // Ignore phantom / ErrorRollOver (0x01) reports
    if (keys[0] == 0x01u && keys[1] == 0x01u) return;

    // 1. Diff modifier bits (0..7 -> USB HID usages 0xE0..0xE7)
    const uint8_t mod_diff = static_cast<uint8_t>(mods ^ prev_mods_);
    if (mod_diff != 0u) {
        for (uint8_t bit = 0; bit < 8; ++bit) {
            const uint8_t mask = static_cast<uint8_t>(1u << bit);
            if ((mod_diff & mask) != 0u) {
                HidInputEvent ev{};
                ev.kind = HidEventKind::kKey;
                ev.keycode = static_cast<uint8_t>(kHidUsageLeftCtrl + bit);
                ev.modifiers = mods;
                ev.pressed = (mods & mask) != 0u;
                emit_event(ev);
            }
        }
        prev_mods_ = mods;
    }

    // 2. Key releases (present in prev_keys_, absent in keys)
    for (int i = 0; i < 6; ++i) {
        const uint8_t k = prev_keys_[i];
        if (k >= 0x04u && !key_in_array(k, keys)) {
            HidInputEvent ev{};
            ev.kind = HidEventKind::kKey;
            ev.keycode = k;
            ev.modifiers = mods;
            ev.pressed = false;
            emit_event(ev);
        }
    }

    // 3. Key presses (present in keys, absent in prev_keys_)
    for (int i = 0; i < 6; ++i) {
        const uint8_t k = keys[i];
        if (k >= 0x04u && !key_in_array(k, prev_keys_)) {
            HidInputEvent ev{};
            ev.kind = HidEventKind::kKey;
            ev.keycode = k;
            ev.modifiers = mods;
            ev.pressed = true;
            emit_event(ev);
        }
    }

    for (int i = 0; i < 6; ++i) {
        prev_keys_[i] = keys[i];
    }
}

void HidHost::decode_boot_mouse(const uint8_t* report, size_t len) {
    if (!report || len < 3) return;

    const uint8_t buttons = report[0];
    const int8_t  dx      = static_cast<int8_t>(report[1]);
    const int8_t  dy      = static_cast<int8_t>(report[2]);
    const int8_t  wheel   = (len >= 4) ? static_cast<int8_t>(report[3]) : 0;

    if (buttons != prev_buttons_ || dx != 0 || dy != 0 || wheel != 0) {
        prev_buttons_ = buttons;
        HidInputEvent ev{};
        ev.kind = HidEventKind::kMouse;
        ev.dx = dx;
        ev.dy = dy;
        ev.wheel = wheel;
        ev.buttons = buttons;
        emit_event(ev);
    }
}

void HidHost::emit_event(const HidInputEvent& ev) {
    if (cb_.on_event) {
        cb_.on_event(cb_.ctx, ev);
    }
}

} // namespace bt
