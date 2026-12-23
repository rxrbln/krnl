// Input events from HID reports: keyboards, pointers, touch screens, pens, and precision touchpads
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/hid_input.h"

namespace hid {
namespace {

constexpr uint32_t kNone = ~0u;

constexpr uint32_t kPointer = usage(kPageDesktop, 0x01), kMouse = usage(kPageDesktop, 0x02);
constexpr uint32_t kX = usage(kPageDesktop, 0x30), kY = usage(kPageDesktop, 0x31), kWheel = usage(kPageDesktop, 0x38);
constexpr uint32_t kPan = usage(kPageConsumer, 0x238);
constexpr uint32_t kDigitizer = usage(kPageDigitizer, 0x01), kPen = usage(kPageDigitizer, 0x02),
                   kTouchScreen = usage(kPageDigitizer, 0x04), kTouchPad = usage(kPageDigitizer, 0x05),
                   kConfig = usage(kPageDigitizer, 0x0E),
                   kStylus = usage(kPageDigitizer, 0x20), kFinger = usage(kPageDigitizer, 0x22);
constexpr uint32_t kInRange = usage(kPageDigitizer, 0x32), kTip = usage(kPageDigitizer, 0x42),
                   kBarrel = usage(kPageDigitizer, 0x44), kConfidence = usage(kPageDigitizer, 0x47),
                   kContactId = usage(kPageDigitizer, 0x51), kInputMode = usage(kPageDigitizer, 0x52),
                   kContactCount = usage(kPageDigitizer, 0x54), kScanTime = usage(kPageDigitizer, 0x56),
                   kSurfaceSwitch = usage(kPageDigitizer, 0x57), kButtonSwitch = usage(kPageDigitizer, 0x58),
                   kLatencyMode = usage(kPageDigitizer, 0x60);
constexpr uint32_t kErrorRollOver = usage(kPageKeyboard, 0x01), kCapsLock = usage(kPageKeyboard, 0x39), kNumLock = usage(kPageKeyboard, 0x53);
constexpr uint32_t kFirstMod = usage(kPageKeyboard, 0xE0);

// Precision Touchpad input mode value (Microsoft PTP specification).
constexpr uint32_t kPtpInputModeTouchpad = 3u;

// Keyboard usages 0x00..0x94 as Set-1 scancodes, others as Linux key codes. Navigation keys have the keypad's codes.
constexpr uint8_t kKeyCode[] = {
    0,  0,  0,  0,  30, 48, 46, 32, 18, 33, 34, 35, 23, 36, 37, 38,   // a..l
    50, 49, 24, 25, 16, 19, 31, 20, 22, 47, 17, 45, 21, 44, 2,  3,    // m..z 1 2
    4,  5,  6,  7,  8,  9,  10, 11, 28, 1,  14, 15, 57, 12, 13, 26,   // 3..0 Enter Esc Backspace Tab Space - = [
    27, 43, 43, 39, 40, 41, 51, 52, 53, 58, 59, 60, 61, 62, 63, 64,   // ] \ # ; ' ` , . / Caps F1..F6
    65, 66, 67, 68, 87, 88, 99, 70, 119, 82, 71, 73, 83, 79, 81, 77,  // F7..F12 Print Scroll Pause Ins Home PgUp Del End PgDn Right
    75, 80, 72, 69, 98, 55, 74, 78, 96, 79, 80, 81, 75, 76, 77, 71,   // Left Down Up Num, keypad / * - + Enter 1..7
    72, 73, 82, 83, 86, 127, 116, 117, 183, 184, 185, 186, 187, 188, 189, 190, // 8 9 0 . <> Menu Power = F13..F20
    191, 192, 193, 194, 134, 138, 130, 132, 128, 129, 131, 137, 133, 135, 136, 113, // F21..F24, editing keys, mute
    115, 114, 0,  0,  0,  121, 0,  89, 93, 124, 92, 94, 95, 0,  0,  0,  // volume, keypad comma, international
    122, 123, 90, 91, 85,                                             // languages
};
static_assert(sizeof(kKeyCode) == 0x95);
constexpr uint8_t kModCode[8] = {29, 42, 56, 125, 97, 54, 100, 126};

// Usages 0x1E..0x38 and the keypad 0x54..0x63
constexpr char kSigns[]      = "1234567890\n\x1b\b\t -=[]\\\\;'`,./";
constexpr char kSignsShift[] = "!@#$%^&*()\n\x1b\b\t _+{}||:\"~<>?";
constexpr char kKeypad[]     = "/*-+\n1234567890.";
static_assert(sizeof(kSigns) == 0x38 - 0x1E + 2 && sizeof(kSignsShift) == sizeof(kSigns) && sizeof(kKeypad) == 0x63 - 0x54 + 2);

struct KeyOf {
    uint16_t usage, code;
};
constexpr KeyOf kConsumerKeys[] = {
    {0x30, 116}, {0x32, 142}, {0x40, 139}, {0x6F, 225}, {0x70, 224}, {0xB0, 207}, {0xB1, 119}, {0xB3, 208}, {0xB4, 168},
    {0xB5, 163}, {0xB6, 165}, {0xB7, 166}, {0xB8, 161}, {0xCD, 164}, {0xE2, 113}, {0xE9, 115}, {0xEA, 114}, {0x183, 171},
    {0x18A, 155}, {0x192, 140}, {0x194, 150}, {0x221, 217}, {0x223, 172}, {0x224, 158}, {0x225, 159}, {0x227, 173}, {0x22A, 156},
};
constexpr KeyOf kSystemKeys[] = {{0x81, 116}, {0x82, 142}, {0x83, 143}};

template <size_t N> uint16_t find_key(const KeyOf (&keys)[N], uint32_t id) {
    for (const KeyOf& k : keys) if (k.usage == id) return k.code;
    return 0;
}

uint8_t ascii_of(uint32_t id, bool shift, bool caps, bool num) {
    if (id >= 0x04 && id <= 0x1D) return static_cast<uint8_t>((shift != caps ? 'A' : 'a') + (id - 0x04));
    if (id >= 0x1E && id <= 0x38) return static_cast<uint8_t>((shift ? kSignsShift : kSigns)[id - 0x1E]);
    if (id == 0x64) return shift ? '|' : '\\';
    if (id >= 0x54 && id <= 0x63 && (id <= 0x58 || num)) return static_cast<uint8_t>(kKeypad[id - 0x54]);
    return 0;
}

bool is_key(uint32_t u) {
    return u >> 16 == kPageKeyboard || (u >> 16 == kPageConsumer && find_key(kConsumerKeys, u & 0xFFFFu)) ||
           (u >> 16 == kPageDesktop && find_key(kSystemKeys, u & 0xFFFFu));
}

// Absolute axis position on a scale of 0..65535; false outside the logical range, which means no position.
bool scale_axis(const ReportField& f, int32_t v, int32_t* out) {
    if (f.log_max <= f.log_min || v < f.log_min || v > f.log_max) return false;
    const uint32_t span = static_cast<uint32_t>(f.log_max) - static_cast<uint32_t>(f.log_min);
    const uint32_t at = static_cast<uint32_t>(v) - static_cast<uint32_t>(f.log_min);
    *out = static_cast<int32_t>(static_cast<uint64_t>(at) * 65535u / span);
    return true;
}

// Array value that selects nothing.
int32_t idle(const ReportField& f) { return f.log_max < INT32_MAX ? f.log_max + 1 : f.log_min > INT32_MIN ? f.log_min - 1 : 0; }

bool is_mouse(uint32_t application) { return application == kMouse || application == kPointer; }

int32_t iabs32(int32_t v) { return v < 0 ? -v : v; }

// Convert logical touchpad delta into hundredths of a millimeter (0.01 mm).
int32_t tp_delta_001mm(int32_t dlog, int32_t log_min, int32_t log_max, uint32_t phys_01mm) {
    const int64_t span = static_cast<int64_t>(log_max) - static_cast<int64_t>(log_min);
    if (span <= 0) return 0;
    const int64_t num = static_cast<int64_t>(dlog) * static_cast<int64_t>(phys_01mm) * 10LL;
    return static_cast<int32_t>(num / span);
}

} // namespace

const ReportField* Input::field_of(uint32_t value) const {
    for (const ReportField& f : map_.fields) if (value >= f.value && value - f.value < f.count) return &f;
    return nullptr;
}

// Collection of the finger or pen a field belongs to, kNone outside of touch screens, pens, and touchpads.
uint32_t Input::contact_collection(const ReportField& f, bool* is_touchpad) const {
    const uint32_t app = map_.application(f);
    if (app == kTouchPad) {
        if (is_touchpad) *is_touchpad = true;
    } else if (app == kDigitizer || app == kPen || app == kTouchScreen) {
        if (is_touchpad) *is_touchpad = false;
    } else {
        return kNone;
    }
    for (uint32_t c = f.collection;; c = map_.collections[c].parent) {
        const Collection& k = map_.collections[c];
        if (k.usage == kFinger || k.usage == kStylus || k.parent == c || k.type == 1u) return c;
    }
}

bool Input::add_contact_value(const ReportField& f, uint32_t u, uint32_t value, bool is_touchpad) {
    if (u != kTip && u != kInRange && u != kConfidence && u != kContactId && u != kBarrel && u != kX && u != kY) return true;
    const uint32_t col = contact_collection(f, nullptr);
    usr::Vec<Contact>& list = is_touchpad ? tp_contacts_ : contacts_;
    Contact* c = nullptr;
    for (Contact& x : list) if (x.id == f.id && x.collection == col) c = &x;
    if (!c) {
        if (!list.push({f.id, col, kNone, kNone, kNone, kNone, kNone, kNone, kNone})) return false;
        c = &list.back();
    }
    uint32_t& at = u == kTip        ? c->tip
                 : u == kInRange    ? c->range
                 : u == kConfidence ? c->confidence
                 : u == kContactId  ? c->contact
                 : u == kBarrel     ? c->barrel
                 : u == kX          ? c->x
                                    : c->y;
    if (at == kNone) at = value;
    return true;
}

bool Input::init(const uint8_t* desc, size_t len) {
    *this = Input{};
    if (!map_.parse(desc, len) || !last_.resize(map_.values) || !now_.resize(map_.values)) return false;
    for (const ReportField& f : map_.fields) {
        const uint32_t app = map_.application(f);
        for (uint32_t n = 0; f.array && n < f.count; ++n) last_[f.value + n] = idle(f);
        bool is_tp = false;
        const bool contact = contact_collection(f, &is_tp) != kNone;
        // Values beyond the listed usages repeat the last one.
        for (uint32_t n = 0; n < f.count; ++n) {
            const uint32_t u = map_.usage_at(f, n);
            if (!contact) {
                if (is_mouse(app) && (u == kX || u == kY)) {
                    pointer_ = true;
                    tp_has_mouse_fallback_ = true;
                }
            } else if (is_tp) {
                if (u == kContactCount) {
                    tp_count_val_ = f.value + n;
                } else if (u == kScanTime) {
                    tp_scan_time_val_ = f.value + n;
                } else if ((u >> 16) == kPageButton) {
                    const uint32_t bid = u & 0xFFFFu;
                    if (bid >= 1u && bid <= 3u && tp_btn_val_[bid - 1u] == kNone) {
                        tp_btn_val_[bid - 1u] = f.value + n;
                    }
                } else if (!f.array) {
                    if (!add_contact_value(f, u, f.value + n, true)) return false;
                }
            } else {
                if (u == kContactCount) count_value_ = f.value + n;
                else if (!f.array && !add_contact_value(f, u, f.value + n, false)) return false;
            }
            keyboard_ |= u >> 16 == kPageKeyboard;
            if (f.array) break;
        }
        for (uint32_t i = 0; f.array && i < f.ranges; ++i) keyboard_ |= map_.usages[f.range_at + i].min >> 16 == kPageKeyboard;
    }

    // Prune incomplete touchscreen contacts.
    for (size_t i = 0; i < contacts_.size();) {
        const Contact c = contacts_[i];
        if (c.tip != kNone && c.x != kNone && c.y != kNone) {
            pointer_ = true;
            ++i;
            continue;
        }
        contacts_[i] = contacts_.back();
        contacts_.pop();
    }

    // Prune incomplete touchpad contacts and extract logical/physical coordinate geometry.
    for (size_t i = 0; i < tp_contacts_.size();) {
        const Contact c = tp_contacts_[i];
        if (c.tip != kNone && c.x != kNone && c.y != kNone) {
            if (!touchpad_) {
                tp_report_id_ = c.id;
                if (const ReportField* fx = field_of(c.x)) {
                    tp_x_min_ = fx->log_min;
                    tp_x_max_ = fx->log_max > fx->log_min ? fx->log_max : fx->log_min + 1000;
                    const uint32_t pw = fx->phys_tenth_mm();
                    if (pw) tp_phys_w_ = pw;
                }
                if (const ReportField* fy = field_of(c.y)) {
                    tp_y_min_ = fy->log_min;
                    tp_y_max_ = fy->log_max > fy->log_min ? fy->log_max : fy->log_min + 650;
                    const uint32_t ph = fy->phys_tenth_mm();
                    if (ph) tp_phys_h_ = ph;
                }
            }
            touchpad_ = true;
            pointer_ = true;
            ++i;
            continue;
        }
        tp_contacts_[i] = tp_contacts_.back();
        tp_contacts_.pop();
    }

    // If a touchpad has no fallback mouse collection, activate PTP decoding immediately.
    if (touchpad_ && !tp_has_mouse_fallback_) tp_active_ = true;

    bool keys = keyboard_;
    for (const UsageRange& r : map_.usages) {
        for (const KeyOf& k : kConsumerKeys) keys |= r.min <= usage(kPageConsumer, k.usage) && r.max >= usage(kPageConsumer, k.usage);
        for (const KeyOf& k : kSystemKeys) keys |= r.min <= usage(kPageDesktop, k.usage) && r.max >= usage(kPageDesktop, k.usage);
    }
    return keys || pointer_;
}

bool Input::ptp_mode_report(uint8_t* report_id, uint8_t* buf, size_t cap, size_t* len) const {
    if (!touchpad_ || !report_id || !buf || !len) return false;
    // Locate the Digitizer Configuration (0x0D/0x0E) Feature field with Input Mode (0x0D/0x52).
    const ReportField* mode_f = nullptr;
    uint32_t mode_n = 0;
    for (const ReportField& f : map_.features) {
        const uint32_t app = map_.application(f);
        if (app != kConfig && app != kTouchPad && app != kDigitizer) continue;
        for (uint32_t n = 0; n < f.count; ++n) {
            if (map_.usage_at(f, n) == kInputMode) {
                mode_f = &f;
                mode_n = n;
                break;
            }
        }
        if (mode_f) break;
    }
    if (!mode_f) return false;
    const uint32_t pay_len = map_.feature_payload_bytes(mode_f->id);
    if (!pay_len || pay_len > cap) return false;
    __builtin_memset(buf, 0, pay_len);
    if (!set_field_value(*mode_f, mode_n, buf, pay_len, kPtpInputModeTouchpad)) return false;
    // Also set Latency Mode (0x0D/0x60) to 0 (normal) if present in the same Feature report.
    for (const ReportField& f : map_.features) {
        if (f.id != mode_f->id) continue;
        for (uint32_t n = 0; n < f.count; ++n) {
            if (map_.usage_at(f, n) == kLatencyMode) {
                (void)set_field_value(f, n, buf, pay_len, 0u);
            }
        }
    }
    *report_id = mode_f->id;
    *len = pay_len;
    return true;
}

bool Input::ptp_selective_report(uint8_t* report_id, uint8_t* buf, size_t cap, size_t* len) const {
    if (!touchpad_ || !report_id || !buf || !len) return false;
    uint8_t rid = 0;
    bool found = false;
    for (const ReportField& f : map_.features) {
        for (uint32_t n = 0; n < f.count; ++n) {
            const uint32_t u = map_.usage_at(f, n);
            if (u == kSurfaceSwitch || u == kButtonSwitch) {
                rid = f.id;
                found = true;
                break;
            }
        }
        if (found) break;
    }
    if (!found) return false;
    const uint32_t pay_len = map_.feature_payload_bytes(rid);
    if (!pay_len || pay_len > cap) return false;
    __builtin_memset(buf, 0, pay_len);
    for (const ReportField& f : map_.features) {
        if (f.id != rid) continue;
        for (uint32_t n = 0; n < f.count; ++n) {
            const uint32_t u = map_.usage_at(f, n);
            if (u == kSurfaceSwitch || u == kButtonSwitch) {
                (void)set_field_value(f, n, buf, pay_len, 1u);
            }
        }
    }
    *report_id = rid;
    *len = pay_len;
    return true;
}

void Input::key(uint16_t code, uint8_t ascii, bool down, const EventSink& sink) {
    if (!code || !sink.push_kbd) return;
    abi::InputEvent ev{};
    ev.type  = static_cast<uint16_t>(abi::InputEvType::kKey);
    ev.code  = code;
    ev.value = down ? 1 : 0;
    ev.ascii = ascii;
    if (mod_keys_ & 0x22u) ev.mods |= abi::kModShift;
    if (mod_keys_ & 0x11u) ev.mods |= abi::kModCtrl;
    if (mod_keys_ & 0x44u) ev.mods |= abi::kModAlt;
    sink.push_kbd(sink.ctx, ev);
}

void Input::pointer_event(abi::InputEvType type, uint16_t code, int32_t value, const EventSink& sink) {
    if (!sink.push_mouse) return;
    abi::InputEvent ev{};
    ev.type  = static_cast<uint16_t>(type);
    ev.code  = code;
    ev.value = value;
    sink.push_mouse(sink.ctx, ev);
}

void Input::change(uint32_t u, bool down, const EventSink& sink) {
    const uint32_t page = u >> 16, id = u & 0xFFFFu;
    if (page == kPageButton && id) {
        pointer_event(abi::InputEvType::kBtn, static_cast<uint16_t>(id - 1u), down, sink);
    } else if (page == kPageConsumer) {
        key(find_key(kConsumerKeys, id), 0, down, sink);
    } else if (page == kPageDesktop) {
        key(find_key(kSystemKeys, id), 0, down, sink);
    } else if (u >= kFirstMod && u < kFirstMod + 8u) {
        const uint8_t bit = static_cast<uint8_t>(1u << (u - kFirstMod));
        mod_keys_ = static_cast<uint8_t>(down ? mod_keys_ | bit : mod_keys_ & ~bit);
        key(kModCode[u - kFirstMod], 0, down, sink);
    } else if (page == kPageKeyboard) {
        if (down && u == kCapsLock) caps_ = !caps_;
        if (down && u == kNumLock) num_ = !num_;
        key(id < sizeof(kKeyCode) ? kKeyCode[id] : 0, ascii_of(id, (mod_keys_ & 0x22u) != 0, caps_, num_), down, sink);
    }
}

void Input::move_to(uint32_t x, uint32_t y, const EventSink& sink) {
    const uint32_t at[2] = {x, y};
    for (uint16_t i = 0; i < 2; ++i) {
        const ReportField* f = field_of(at[i]);
        int32_t v = 0;
        if (!f || !scale_axis(*f, now_[at[i]], &v) || v == abs_[i]) continue;
        abs_[i] = v;
        pointer_event(abi::InputEvType::kAbs, i, v, sink);
    }
}

// Keys and buttons that differ from the last report.
void Input::field(const ReportField& f, const EventSink& sink) {
    const bool mouse = is_mouse(map_.application(f)) && !(touchpad_ && tp_active_);
    auto wanted = [&](uint32_t u) { return is_key(u) || (mouse && u >> 16 == kPageButton); };
    if (!f.array) {
        if (f.size != 1u) return;
        for (uint32_t n = 0; n < f.count; ++n) {
            const bool was = last_[f.value + n] != 0, is = now_[f.value + n] != 0;
            const uint32_t u = was != is ? map_.usage_at(f, n) : 0;
            if (u && wanted(u)) change(u, is, sink);
        }
        return;
    }
    auto usage_of = [&](int32_t v) {
        return v < f.log_min || v > f.log_max ? 0u : map_.usage_at(f, static_cast<uint32_t>(v) - static_cast<uint32_t>(f.log_min));
    };
    int32_t* now = &now_[f.value];
    int32_t* last = &last_[f.value];
    bool overflow = false;
    for (uint32_t n = 0; n < f.count; ++n) overflow |= usage_of(now[n]) == kErrorRollOver;
    if (overflow) { // too many keys: the report does not say which
        for (uint32_t n = 0; n < f.count; ++n) now[n] = last[n];
        return;
    }
    auto only_in = [&](const int32_t* a, const int32_t* b, bool down) {
        for (uint32_t n = 0; n < f.count; ++n) {
            bool both = false;
            for (uint32_t k = 0; k < f.count && !both; ++k) both = a[n] == b[k];
            for (uint32_t k = 0; k < n && !both; ++k) both = a[n] == a[k];
            const uint32_t u = both ? 0 : usage_of(a[n]);
            if (u && wanted(u)) change(u, down, sink);
        }
    };
    only_in(last, now, false);
    only_in(now, last, true);
}

// Motion of a mouse or tablet.
void Input::motion(const ReportField& f, const EventSink& sink) {
    if (f.array || !is_mouse(map_.application(f)) || (touchpad_ && tp_active_)) return;
    for (uint32_t n = 0; n < f.count; ++n) {
        const uint32_t u = map_.usage_at(f, n);
        const int32_t v = now_[f.value + n];
        if (f.relative && v && (u == kX || u == kY || u == kWheel || u == kPan)) {
            pointer_event(abi::InputEvType::kRel, u == kX ? 0 : u == kY ? 1 : u == kWheel ? 2 : 3, v, sink);
        } else if (!f.relative && u == kX) {
            move_to(f.value + n, kNone, sink);
        } else if (!f.relative && u == kY) {
            move_to(kNone, f.value + n, sink);
        }
    }
}

// The first finger or the pen moves the pointer and holds the left button, the barrel switch is the right one.
void Input::contacts(uint8_t id, const EventSink& sink) {
    bool any = false;
    for (const Contact& c : contacts_) any |= c.id == id;
    if (!any) return;
    const ReportField* counter = count_value_ != kNone ? field_of(count_value_) : nullptr;
    const bool counted = counter && counter->id == id;
    // A frame with more fingers than a report holds goes on in reports with a count of 0.
    if (counted && now_[count_value_] > 0) pending_ = static_cast<uint32_t>(now_[count_value_]);
    for (const Contact& c : contacts_) {
        if (c.id != id) continue;
        if (counted) {
            if (!pending_) break;
            --pending_;
        }
        const bool tip = now_[c.tip] != 0;
        const int32_t who = c.contact != kNone ? now_[c.contact] : 0;
        frame_tip_ |= tip;
        frame_seen_ |= touching_ && who == touch_id_;
        if (touching_ && who == touch_id_) {
            if (tip) move_to(c.x, c.y, sink);
            else lift(sink);
        } else if (!touching_ && tip && !wait_lift_) {
            move_to(c.x, c.y, sink);
            touching_ = wait_lift_ = frame_seen_ = true;
            touch_id_ = who;
            pointer_event(abi::InputEvType::kBtn, 0, 1, sink);
        } else if (!touching_ && c.range != kNone && now_[c.range]) {
            move_to(c.x, c.y, sink);
        }
        const bool barrel = c.barrel != kNone && now_[c.barrel];
        if (c.barrel != kNone && barrel != barrel_) {
            barrel_ = barrel;
            pointer_event(abi::InputEvType::kBtn, 1, barrel, sink);
        }
    }
    if (!counted || !pending_) {
        // The finger may leave without a last report of its own.
        if (touching_ && !(counted ? frame_seen_ : frame_tip_)) lift(sink);
        if (!frame_tip_) wait_lift_ = false;
        frame_tip_ = frame_seen_ = false;
    }
}

void Input::touchpad_report(uint8_t id, const EventSink& sink) {
    if (!touchpad_ || id != tp_report_id_) return;
    // Receiving a TouchPad report confirms the device is speaking PTP.
    tp_active_ = true;

    const ReportField* counter = tp_count_val_ != kNone ? field_of(tp_count_val_) : nullptr;
    const bool counted = counter && counter->id == id;
    if (counted) {
        const int32_t cnt = now_[tp_count_val_];
        if (cnt > 0) {
            tp_pending_ = static_cast<uint32_t>(cnt);
            tp_frame_count_ = 0;
        } else {
            // A hybrid frame can lose its first report between I2C polls.
            // Never join contacts from different scans or turn an orphan
            // continuation with a live finger into a lift (a false tap).
            if (tp_pending_ && tp_scan_time_val_ != kNone && now_[tp_scan_time_val_] != last_[tp_scan_time_val_])
                tp_pending_ = tp_frame_count_ = 0;
            if (!tp_pending_) {
                for (const Contact& c : tp_contacts_) if (c.id == id && now_[c.tip]) return;
                tp_frame_count_ = 0;
            }
        }
    } else {
        tp_frame_count_ = 0;
    }

    uint32_t slot_idx = 0;
    for (const Contact& c : tp_contacts_) {
        if (c.id != id) continue;
        if (counted) {
            if (!tp_pending_) break;
            --tp_pending_;
        }
        const bool tip = now_[c.tip] != 0;
        const bool conf = c.confidence == kNone || now_[c.confidence] != 0;
        const int32_t cid = c.contact != kNone ? now_[c.contact] : static_cast<int32_t>(slot_idx);
        ++slot_idx;
        if (tip && tp_frame_count_ < kMaxTpSlots) {
            // Avoid duplicate Contact IDs within the same frame.
            bool dup = false;
            for (uint32_t k = 0; k < tp_frame_count_; ++k) {
                if (tp_frame_[k].id == cid) {
                    tp_frame_[k] = {cid, now_[c.x], now_[c.y], conf};
                    dup = true;
                    break;
                }
            }
            if (!dup) tp_frame_[tp_frame_count_++] = {cid, now_[c.x], now_[c.y], conf};
        }
    }

    if (!counted || tp_pending_ == 0) {
        tp_process_frame(sink);
        tp_frame_count_ = 0;
    }
}

void Input::tp_process_frame(const EventSink& sink) {
    // 1. Collect confident fingers (palm rejection: contacts with Confidence == 0 are dropped).
    TpFinger cur[kMaxTpSlots]{};
    uint32_t nf = 0;
    bool saw_palm = false;
    for (uint32_t i = 0; i < tp_frame_count_; ++i) {
        if (!tp_frame_[i].confident) {
            saw_palm = true;
            continue;
        }
        cur[nf++] = tp_frame_[i];
    }
    if (saw_palm) tp_tap_possible_ = false;

    const int64_t x_span = static_cast<int64_t>(tp_x_max_) - static_cast<int64_t>(tp_x_min_);
    const int64_t y_span = static_cast<int64_t>(tp_y_max_) - static_cast<int64_t>(tp_y_min_);

    // 2. Physical button handling (Clickpad button 1 + optional dedicated buttons 2 & 3).
    const bool click_now = tp_btn_val_[0] != kNone && now_[tp_btn_val_[0]] != 0;
    if (click_now != tp_phys_down_[0]) {
        tp_phys_down_[0] = click_now;
        tp_tap_possible_ = false;
        if (click_now) {
            uint16_t btn = 0; // Left default
            if (nf >= 3u) {
                btn = 2; // 3-finger clickpad press -> Middle
            } else if (nf == 2u) {
                btn = 1; // 2-finger clickpad press -> Right
            } else if (nf == 1u && x_span > 0 && y_span > 0) {
                // Bottom-right soft-button zone (right 25%, bottom 20%) -> Right click.
                const int64_t rx = static_cast<int64_t>(cur[0].x) - static_cast<int64_t>(tp_x_min_);
                const int64_t ry = static_cast<int64_t>(cur[0].y) - static_cast<int64_t>(tp_y_min_);
                if (rx * 4 >= x_span * 3 && ry * 5 >= y_span * 4) btn = 1;
            }
            tp_click_btn_ = btn;
            tp_click_held_ = true;
            pointer_event(abi::InputEvType::kBtn, btn, 1, sink);
        } else if (tp_click_held_) {
            tp_click_held_ = false;
            pointer_event(abi::InputEvType::kBtn, tp_click_btn_, 0, sink);
        }
    }
    for (uint16_t b = 1; b < 3; ++b) {
        if (tp_btn_val_[b] == kNone) continue;
        const bool down = now_[tp_btn_val_[b]] != 0;
        if (down != tp_phys_down_[b]) {
            tp_phys_down_[b] = down;
            tp_tap_possible_ = false;
            pointer_event(abi::InputEvType::kBtn, b, down ? 1 : 0, sink);
        }
    }

    // 3. Tap-to-click state machine (uses Scan Time 100 us ticks if available, else report count).
    const bool has_time = tp_scan_time_val_ != kNone;
    const uint16_t now_time = has_time ? static_cast<uint16_t>(now_[tp_scan_time_val_] & 0xFFFFu) : 0u;
    if (tp_prev_fingers_ == 0 && nf > 0) {
        tp_tap_possible_ = !tp_click_held_ && !tp_phys_down_[1] && !tp_phys_down_[2] && !saw_palm;
        tp_tap_max_fingers_ = static_cast<uint8_t>(nf > 3u ? 3u : nf);
        tp_tap_start_time_ = now_time;
        tp_tap_frames_ = 1u;
        tp_tap_travel_ = 0;
    } else if (nf > 0) {
        if (nf > tp_tap_max_fingers_) tp_tap_max_fingers_ = static_cast<uint8_t>(nf > 3u ? 3u : nf);
        ++tp_tap_frames_;
        if (tp_tap_possible_) {
            if (has_time) {
                const uint16_t dt = static_cast<uint16_t>(now_time - tp_tap_start_time_);
                if (dt > 2200u) tp_tap_possible_ = false; // > 220 ms
            } else if (tp_tap_frames_ > 28u) {
                tp_tap_possible_ = false;
            }
        }
    } else if (tp_prev_fingers_ > 0 && nf == 0) {
        if (tp_tap_possible_ && tp_tap_max_fingers_ >= 1u && tp_tap_travel_ <= 320) {
            const bool time_ok = !has_time || static_cast<uint16_t>(now_time - tp_tap_start_time_) <= 2200u;
            if (time_ok) {
                const uint16_t btn = tp_tap_max_fingers_ == 1u ? 0u : tp_tap_max_fingers_ == 2u ? 1u : 2u;
                pointer_event(abi::InputEvType::kBtn, btn, 1, sink);
                pointer_event(abi::InputEvType::kBtn, btn, 0, sink);
            }
        }
        tp_tap_possible_ = false;
        tp_tap_max_fingers_ = 0;
        tp_rem_x_ = tp_rem_y_ = 0;
        tp_scroll_x_ = tp_scroll_y_ = 0;
        tp_scroll_axis_ = 0;
    }

    // Helper: find matching finger in previous frame by Contact ID.
    auto find_prev = [&](int32_t cid) -> const TpFinger* {
        for (uint32_t i = 0; i < tp_prev_count_; ++i) {
            if (tp_prev_[i].id == cid) return &tp_prev_[i];
        }
        return nullptr;
    };

    // 4. Motion & 2-finger scroll (only when finger count is stable, or click-drag with resting thumb).
    if (nf == 1u && tp_prev_fingers_ == 1u) {
        if (const TpFinger* p = find_prev(cur[0].id)) {
            const int32_t ux = tp_delta_001mm(cur[0].x - p->x, tp_x_min_, tp_x_max_, tp_phys_w_);
            const int32_t uy = tp_delta_001mm(cur[0].y - p->y, tp_y_min_, tp_y_max_, tp_phys_h_);
            const int32_t step = iabs32(ux) + iabs32(uy);
            // Guard against spurious jumps (> 25 mm in one report).
            if (step > 0 && step < 2500) {
                tp_tap_travel_ += step;
                if (tp_tap_travel_ > 320) tp_tap_possible_ = false;
                // Mild velocity acceleration: 1.4 px/mm base, ramping up to ~3.0 px/mm on fast sweeps.
                const int32_t gain = step > 25 ? (140 + (step - 25 > 60 ? 160 : (step - 25) * 8 / 3)) : 140;
                tp_rem_x_ += ux * gain;
                tp_rem_y_ += uy * gain;
                constexpr int32_t kDiv = 10000;
                const int32_t dx = tp_rem_x_ / kDiv;
                const int32_t dy = tp_rem_y_ / kDiv;
                tp_rem_x_ -= dx * kDiv;
                tp_rem_y_ -= dy * kDiv;
                if (dx) pointer_event(abi::InputEvType::kRel, 0, dx, sink);
                if (dy) pointer_event(abi::InputEvType::kRel, 1, dy, sink);
            }
        }
    } else if (nf == 2u && tp_prev_fingers_ == 2u) {
        const TpFinger* p0 = find_prev(cur[0].id);
        const TpFinger* p1 = find_prev(cur[1].id);
        if (p0 && p1) {
            const int32_t ux0 = tp_delta_001mm(cur[0].x - p0->x, tp_x_min_, tp_x_max_, tp_phys_w_);
            const int32_t uy0 = tp_delta_001mm(cur[0].y - p0->y, tp_y_min_, tp_y_max_, tp_phys_h_);
            const int32_t ux1 = tp_delta_001mm(cur[1].x - p1->x, tp_x_min_, tp_x_max_, tp_phys_w_);
            const int32_t uy1 = tp_delta_001mm(cur[1].y - p1->y, tp_y_min_, tp_y_max_, tp_phys_h_);
            const int32_t s0 = iabs32(ux0) + iabs32(uy0);
            const int32_t s1 = iabs32(ux1) + iabs32(uy1);

            if (tp_click_held_) {
                // Click-and-drag with thumb resting on clickpad button: track the more active finger.
                const int32_t ux = s0 >= s1 ? ux0 : ux1;
                const int32_t uy = s0 >= s1 ? uy0 : uy1;
                const int32_t step = s0 >= s1 ? s0 : s1;
                if (step > 0 && step < 2500) {
                    const int32_t gain = step > 25 ? (140 + (step - 25 > 60 ? 160 : (step - 25) * 8 / 3)) : 140;
                    tp_rem_x_ += ux * gain;
                    tp_rem_y_ += uy * gain;
                    constexpr int32_t kDiv = 10000;
                    const int32_t dx = tp_rem_x_ / kDiv;
                    const int32_t dy = tp_rem_y_ / kDiv;
                    tp_rem_x_ -= dx * kDiv;
                    tp_rem_y_ -= dy * kDiv;
                    if (dx) pointer_event(abi::InputEvType::kRel, 0, dx, sink);
                    if (dy) pointer_event(abi::InputEvType::kRel, 1, dy, sink);
                }
            } else if (s0 < 2500 && s1 < 2500) {
                // 2-finger smooth vertical & horizontal scroll.
                const int32_t avg_ux = (ux0 + ux1) / 2;
                const int32_t avg_uy = (uy0 + uy1) / 2;
                const int32_t step = iabs32(avg_ux) + iabs32(avg_uy);
                tp_tap_travel_ += step;
                if (tp_tap_travel_ > 320) tp_tap_possible_ = false;

                // Axis hysteresis to avoid accidental horizontal ticks during vertical scroll.
                if (tp_scroll_axis_ == 0 && step >= 60) {
                    tp_scroll_axis_ = iabs32(avg_uy) >= iabs32(avg_ux) ? 1u : 2u;
                }
                const bool allow_v = tp_scroll_axis_ != 2u || iabs32(avg_uy) > iabs32(avg_ux) * 2;
                const bool allow_h = tp_scroll_axis_ != 1u || iabs32(avg_ux) > iabs32(avg_uy) * 2;

                if (allow_v) {
                    // Downward finger motion (uy > 0) emits negative wheel (-1, matching PS/2 Synaptics).
                    tp_scroll_y_ -= avg_uy;
                    constexpr int32_t kScrollStepV = 450; // 4.5 mm per wheel notch
                    const int32_t ticks = tp_scroll_y_ / kScrollStepV;
                    if (ticks) {
                        tp_scroll_y_ -= ticks * kScrollStepV;
                        pointer_event(abi::InputEvType::kRel, 2, ticks, sink);
                    }
                }
                if (allow_h) {
                    tp_scroll_x_ += avg_ux;
                    constexpr int32_t kScrollStepH = 550; // 5.5 mm per horizontal notch
                    const int32_t ticks = tp_scroll_x_ / kScrollStepH;
                    if (ticks) {
                        tp_scroll_x_ -= ticks * kScrollStepH;
                        pointer_event(abi::InputEvType::kRel, 3, ticks, sink);
                    }
                }
            }
        }
    } else if (nf != tp_prev_fingers_) {
        // Finger count changed: reset fractional accumulators so the cursor never jumps.
        tp_rem_x_ = tp_rem_y_ = 0;
        tp_scroll_x_ = tp_scroll_y_ = 0;
        tp_scroll_axis_ = 0;
    }

    // 5. Snapshot current fingers for the next frame.
    tp_prev_count_ = nf;
    tp_prev_fingers_ = nf;
    for (uint32_t i = 0; i < nf; ++i) tp_prev_[i] = cur[i];
}

void Input::tp_reset_gesture(const EventSink& sink, bool release_buttons) {
    tp_pending_ = 0;
    tp_frame_count_ = 0;
    tp_prev_count_ = 0;
    tp_prev_fingers_ = 0;
    tp_rem_x_ = tp_rem_y_ = 0;
    tp_scroll_x_ = tp_scroll_y_ = 0;
    tp_scroll_axis_ = 0;
    tp_tap_possible_ = false;
    tp_tap_max_fingers_ = 0;
    tp_tap_frames_ = 0;
    tp_tap_travel_ = 0;
    if (release_buttons) {
        if (tp_click_held_) {
            tp_click_held_ = false;
            pointer_event(abi::InputEvType::kBtn, tp_click_btn_, 0, sink);
        }
        tp_phys_down_[0] = false;
        for (uint16_t b = 1; b < 3; ++b) {
            if (tp_phys_down_[b]) {
                tp_phys_down_[b] = false;
                pointer_event(abi::InputEvType::kBtn, b, 0, sink);
            }
        }
    }
}

void Input::lift(const EventSink& sink) {
    touching_ = false;
    pointer_event(abi::InputEvType::kBtn, 0, 0, sink);
}

void Input::report(const uint8_t* data, size_t len, const EventSink& sink) {
    uint8_t id = 0;
    if (map_.numbered) {
        if (!len) return;
        id = *data++;
        --len;
    }
    auto each_non_tp = [&](auto&& visit) {
        for (const ReportField& f : map_.fields) if (f.id == id && map_.application(f) != kTouchPad) visit(f);
    };
    for (const ReportField& f : map_.fields) {
        if (f.id != id) continue;
        for (uint32_t n = 0; n < f.count; ++n) {
            int32_t v = 0;
            // What a short report leaves out keeps its state, but nothing moves.
            if (!field_value(f, n, data, len, &v)) v = f.relative ? 0 : last_[f.value + n];
            now_[f.value + n] = v;
        }
    }
    each_non_tp([&](const ReportField& f) { motion(f, sink); });
    each_non_tp([&](const ReportField& f) { field(f, sink); });
    contacts(id, sink);
    touchpad_report(id, sink);
    for (const ReportField& f : map_.fields) {
        if (f.id != id) continue;
        for (uint32_t n = 0; n < f.count; ++n) last_[f.value + n] = now_[f.value + n];
    }
}

void Input::release(const EventSink& sink) {
    for (const ReportField& f : map_.fields) {
        if (map_.application(f) == kTouchPad) continue;
        for (uint32_t n = 0; n < f.count; ++n) now_[f.value + n] = f.array ? idle(f) : 0;
        field(f, sink);
        for (uint32_t n = 0; n < f.count; ++n) last_[f.value + n] = now_[f.value + n];
    }
    if (touching_) lift(sink);
    if (barrel_) pointer_event(abi::InputEvType::kBtn, 1, 0, sink);
    barrel_ = wait_lift_ = frame_tip_ = frame_seen_ = false;
    pending_ = 0;
    if (touchpad_) tp_reset_gesture(sink, true);
}

} // namespace hid
