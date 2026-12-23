// Input events from HID reports: keyboards, pointers, touch screens, pens, and precision touchpads
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/hid_report.h"
#include "drivers/hid_drv.h"

namespace hid {

// Decodes the Input reports of one HID interface.
class Input {
public:
    // False if the descriptor is malformed or holds nothing that makes events.
    bool init(const uint8_t* desc, size_t len);
    // One whole report, with its ID byte if the descriptor uses them.
    void report(const uint8_t* data, size_t len, const EventSink& sink);
    // Lets go of everything still held, for a device that went away.
    void release(const EventSink& sink);

    bool keyboard() const { return keyboard_; }
    bool pointer() const { return pointer_; }
    bool pointer_only() const { return pointer_ && !has_keys_; }
    bool touchpad() const { return touchpad_; }
    const ReportMap& map() const { return map_; }

    // Build Precision Touchpad Feature reports to switch the device from legacy mouse
    // emulation into full multitouch mode. `buf` receives payload WITHOUT the report ID byte.
    bool ptp_mode_report(uint8_t* report_id, uint8_t* buf, size_t cap, size_t* len) const;
    bool ptp_selective_report(uint8_t* report_id, uint8_t* buf, size_t cap, size_t* len) const;
    // Mark that the transport switched the touchpad into PTP mode (suppresses fallback mouse collection).
    void set_touchpad_active(bool on) { tp_active_ = on; }

private:
    static constexpr size_t kMaxTpSlots = 10;

    // One finger or pen: value indices, ~0 where the device has none.
    struct Contact {
        uint8_t  id;                            // report ID
        uint32_t collection;
        uint32_t tip, range, confidence, contact, barrel, x, y;
    };

    // One active touchpad finger in a decoded frame.
    struct TpFinger {
        int32_t id = 0;
        int32_t x = 0;       // raw logical X
        int32_t y = 0;       // raw logical Y
        bool    confident = true;
    };

    bool add_contact_value(const ReportField& f, uint32_t usage, uint32_t value, bool is_touchpad);
    uint32_t contact_collection(const ReportField& f, bool* is_touchpad) const;
    void motion(const ReportField& f, const EventSink& sink);
    void field(const ReportField& f, const EventSink& sink);
    void contacts(uint8_t id, const EventSink& sink);
    void touchpad_report(uint8_t id, const EventSink& sink);
    void tp_process_frame(const EventSink& sink);
    void tp_reset_gesture(const EventSink& sink, bool release_buttons);
    void lift(const EventSink& sink);
    void change(uint32_t usage, bool down, const EventSink& sink);
    void key(uint16_t code, uint8_t ascii, bool down, const EventSink& sink);
    void pointer_event(abi::InputEvType type, uint16_t code, int32_t value, const EventSink& sink);
    void move_to(uint32_t x, uint32_t y, const EventSink& sink);
    const ReportField* field_of(uint32_t value) const;

    ReportMap          map_;
    usr::Vec<int32_t>  last_, now_;             // values of all Input fields

    // Touchscreen / pen state
    usr::Vec<Contact>  contacts_;
    uint32_t count_value_ = ~0u;                // Contact Count (touchscreen)
    uint32_t pending_ = 0;                      // contacts of the current frame still to come
    bool     touching_ = false, barrel_ = false;
    bool     frame_tip_ = false, frame_seen_ = false; // the current frame has a touch, has the one followed
    bool     wait_lift_ = false;                // all fingers have to leave before the next touch counts
    int32_t  touch_id_ = 0;
    int32_t  abs_[2] = {-1, -1};

    // Precision Touchpad (HID 0x0D/0x05) state
    usr::Vec<Contact>  tp_contacts_;
    uint8_t  tp_report_id_ = 0;
    uint32_t tp_count_val_ = ~0u;               // Contact Count (0x0D/0x54)
    uint32_t tp_scan_time_val_ = ~0u;           // Scan Time (0x0D/0x56, 100 us ticks)
    uint32_t tp_btn_val_[3] = {~0u, ~0u, ~0u};  // Physical Clickpad / Left / Right / Middle buttons
    int32_t  tp_x_min_ = 0, tp_x_max_ = 1000;
    int32_t  tp_y_min_ = 0, tp_y_max_ = 650;
    uint32_t tp_phys_w_ = 1000;                 // width in 0.1 mm (default 100.0 mm)
    uint32_t tp_phys_h_ = 650;                  // height in 0.1 mm (default 65.0 mm)
    bool     tp_active_ = false;                // PTP mode active (either via SET_REPORT or received TP report)
    bool     tp_has_mouse_fallback_ = false;    // descriptor also contains a Mouse collection
    uint32_t tp_pending_ = 0;                   // hybrid multi-report remaining contacts
    TpFinger tp_frame_[kMaxTpSlots]{};
    uint32_t tp_frame_count_ = 0;
    TpFinger tp_prev_[kMaxTpSlots]{};
    uint32_t tp_prev_count_ = 0;
    uint32_t tp_prev_fingers_ = 0;              // confident finger count in previous frame
    int32_t  tp_rem_x_ = 0, tp_rem_y_ = 0;      // sub-pixel pointer accumulators
    int32_t  tp_scroll_x_ = 0, tp_scroll_y_ = 0;// sub-tick 2-finger scroll accumulators
    uint8_t  tp_scroll_axis_ = 0;               // 0=none, 1=vertical, 2=horizontal
    bool     tp_phys_down_[3] = {};             // raw physical button state
    bool     tp_click_held_ = false;            // logical button held due to clickpad press
    uint16_t tp_click_btn_ = 0;                 // 0=left, 1=right, 2=middle
    // Tap-to-click state
    bool     tp_tap_possible_ = false;
    uint8_t  tp_tap_max_fingers_ = 0;
    uint16_t tp_tap_start_time_ = 0;
    uint32_t tp_tap_frames_ = 0;
    int32_t  tp_tap_travel_ = 0;                // cumulative travel in 0.01 mm

    // Keyboard state
    uint8_t  mod_keys_ = 0;                     // Left Control .. Right GUI
    bool     caps_ = false, num_ = true;
    bool     has_keys_ = false, keyboard_ = false, pointer_ = false, touchpad_ = false;
};

} // namespace hid
