// i8042 PS/2 keyboard and mouse input driver
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/hid_drv.h"
#include "hw/i8042.h"

namespace hid {
namespace {

// PS/2 Set-1 scancode to ASCII tables (unshifted / shifted).
constexpr char kSet1Normal[128] = {
    0,  27, '1','2','3','4','5','6','7','8','9','0','-','=','\b','\t',
    'q','w','e','r','t','y','u','i','o','p','[',']','\n', 0, 'a','s',
    'd','f','g','h','j','k','l',';','\'','`', 0, '\\','z','x','c','v',
    'b','n','m',',','.','/', 0, '*', 0, ' ', 0,  0,  0,  0,  0,  0,
    0,  0,  0,  0,  0,  0,  0,  0,  0,  0, '-',  0,  0,  0, '+', 0,
    0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
    0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
    0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
};

constexpr char kSet1Shift[128] = {
    0,  27, '!','@','#','$','%','^','&','*','(',')','_','+','\b','\t',
    'Q','W','E','R','T','Y','U','I','O','P','{','}','\n', 0, 'A','S',
    'D','F','G','H','J','K','L',':','"','~', 0, '|','Z','X','C','V',
    'B','N','M','<','>','?', 0, '*', 0, ' ', 0,  0,  0,  0,  0,  0,
    0,  0,  0,  0,  0,  0,  0,  0,  0,  0, '-',  0,  0,  0, '+', 0,
    0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
    0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
    0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
};

using namespace hw;

#if defined(__i386__) || defined(__x86_64__)
inline uint8_t inb(uint16_t port) {
    uint8_t v = 0;
    asm volatile("inb %1, %0" : "=a"(v) : "Nd"(port));
    return v;
}

inline void outb(uint16_t port, uint8_t val) {
    asm volatile("outb %0, %1" : : "a"(val), "Nd"(port));
}
#endif

// Register access: the PC's ports, or memory mapped with the platform's distance from data to status/command.
struct I8042 {
    abi::IoRing* ring = nullptr;
    volatile uint8_t* mmio = nullptr;
    uint32_t cmd_offset = 0;
    bool aux = false; // an auxiliary (mouse) port is wired

#if defined(__i386__) || defined(__x86_64__)
    uint8_t status() const { return mmio ? mmio[cmd_offset] : inb(kPs2Stat); }
    uint8_t data() const { return mmio ? mmio[0] : inb(kPs2Data); }
    void write_data(uint8_t v) const { mmio ? void(mmio[0] = v) : outb(kPs2Data, v); }
    void command(uint8_t v) const { mmio ? void(mmio[cmd_offset] = v) : outb(kPs2Cmd, v); }
#else
    uint8_t status() const { return mmio[cmd_offset]; }
    uint8_t data() const { return mmio[0]; }
    void write_data(uint8_t v) const { mmio[0] = v; }
    void command(uint8_t v) const { mmio[cmd_offset] = v; }
#endif

    // Port accesses pace the loop by themselves; memory mapped reads need the clock for that.
    bool wait(uint8_t mask, uint8_t want) const {
        for (unsigned i = 0; i < 10000; ++i) {
            if ((status() & mask) == want) return true;
            if (mmio && i % 256 == 255) usr::sleep_ms(*ring, 1);
        }
        return false;
    }
};

I8042 g_io;

bool ps2_wait_in_clear() { return g_io.wait(kPs2StatInFull, 0); }
bool ps2_wait_out_full() { return g_io.wait(kPs2StatOutFull, kPs2StatOutFull); }

// Active multiplexing reuses the parity/timeout bits as the AUX port
// number and bit 2 as the channel error flag. SYN3027's ports are fixed.
constexpr uint8_t kMuxError = 0x04, kMuxPrefix = 0x90, kAuxLoopback = 0xD3;
constexpr int kStickPort = 1, kPadPort = 2;

struct Ps2Dev {
    HidDev base;
    KeyboardState keyboard;
    Ps2AuxStats aux;
    struct {
        uint8_t report[6]{};
        uint8_t fingers = 0, button = 0;
        int x = 0, y = 0, rx = 0, ry = 0;
        uint8_t axis = 0, tap = 0, frames = 0;
        int tap_x = 0, tap_y = 0;
    } pad;
    struct {
        uint8_t index = 0, contacts = 0;
        int x[5]{}, y[5]{};
    } elan;
    // The stick and pad can interleave bytes even in relative mode.
    uint8_t stick_pkt[3]{}, stick_idx = 0, stick_btns = 0;
    uint8_t injected_idx = 0;
    uint8_t injected_pkt[3]{};
    uint8_t mouse_pkt[3]{};
    uint8_t mouse_idx = 0;
    uint8_t mouse_btns = 0;
    uint8_t leds = 0; // bit 0: Scroll, bit 1: Num, bit 2: Caps
    // Set while a device has answered and its interrupt has not been seen: until then it is polled.
    bool kbd_silent = false, mouse_silent = false;
    bool translate = true;
};

void aux_byte(Ps2Dev* d, uint8_t status, uint8_t b, const EventSink& sink);

// Keyboard LED commands share the output buffer with live mouse reports.
template <class Read> bool wait_ack(uint8_t aux, Ps2Dev* d, const EventSink* sink, Read read) {
    uint8_t st, data;
    for (int i = 0; i < 16 && read(st, data); ++i) {
        if ((st & 0x20u) == aux) {
            if (st & 0xC0u) return false;
            if (data == 0xFAu) return true;
            if (data == 0xFEu) return false;
        } else if (d && sink && (st & 0x20u)) {
            aux_byte(d, st, data, *sink);
        }
    }
    return false;
}

bool ps2_acked(uint8_t aux, Ps2Dev* d = nullptr, const EventSink* sink = nullptr) {
    return wait_ack(aux, d, sink, [](uint8_t& st, uint8_t& data) {
        if (!ps2_wait_out_full()) return false;
        st = g_io.status();
        data = g_io.data();
        return true;
    });
}

void ps2_set_leds(Ps2Dev* d, const EventSink& sink) {
    if (!ps2_wait_in_clear()) return;
    g_io.write_data(0xEDu);
    if (!ps2_acked(0u, d, &sink) || !ps2_wait_in_clear()) return;
    g_io.write_data(d->leds & 0x07u);
    (void)ps2_acked(0u, d, &sink);
}

Ps2Dev g_ps2{};

} // namespace

void KeyboardState::feed_set1(uint8_t sc, const EventSink& sink) {
    if (ext_e1_skip > 0) {
        --ext_e1_skip;
        return;
    }
    if (sc == 0xE1u) {
        ext_e1_skip = 2;
        ext_e0 = false;
        return;
    }
    if (sc == 0xE0u) {
        ext_e0 = true;
        return;
    }
    const bool is_e0 = ext_e0;
    ext_e0 = false;
    const bool release = (sc & 0x80u) != 0;
    const uint8_t code = sc & 0x7Fu;
    // Ignore fake Shift codes (E0 2A / E0 36) generated by PrintScreen and NumLock+nav keys.
    if (is_e0 && (code == 0x2Au || code == 0x36u)) return;
    if (code == 0x2Au || code == 0x36u) set_modifier(abi::kModShift, code == 0x36u, !release);
    else if (code == 0x1Du) set_modifier(abi::kModCtrl, is_e0, !release);
    else if (code == 0x38u) set_modifier(abi::kModAlt, is_e0, !release);
    const uint8_t mods = modifiers();
    char ch = 0;
    if (is_e0) {
        if (code == 0x1Cu) ch = '\n';
        else if (code == 0x35u) ch = '/';
    } else {
        ch = (mods & abi::kModShift) ? kSet1Shift[code] : kSet1Normal[code];
    }
    abi::InputEvent ev{};
    ev.type = static_cast<uint16_t>(abi::InputEvType::kKey);
    const uint16_t extended = 0xe000u | code;
    const bool media = speaker_key(extended) || (hp_brightness && brightness_direction(extended));
    ev.code = is_e0 && media ? extended : code;
    ev.value = release ? 0 : 1;
    ev.ascii = static_cast<uint8_t>(ch);
    ev.mods = mods;
    if (sink.push_kbd) sink.push_kbd(sink.ctx, ev);
}

namespace {

void ps2_feed_scancode(HidDev* self, uint8_t sc, const EventSink& sink) {
    auto* d = reinterpret_cast<Ps2Dev*>(self);
    if (self->hw_present && !d->keyboard.ext_e0 && d->keyboard.ext_e1_skip == 0) {
        uint8_t bit = 0;
        if (sc == 0x46u) bit = 0x01u;      // Scroll Lock
        else if (sc == 0x45u) bit = 0x02u; // Num Lock
        else if (sc == 0x3Au) bit = 0x04u; // Caps Lock
        if (bit) {
            d->leds ^= bit;
            ps2_set_leds(d, sink);
        }
    }
    d->keyboard.feed_set1(sc, sink);
}

void mouse_byte(Ps2Dev* d, uint8_t b, const EventSink& sink, bool hardware, bool stick = false) {
    // A hidctl injection may arrive halfway through a hardware packet.
    auto& idx = stick ? d->stick_idx : hardware ? d->mouse_idx : d->injected_idx;
    auto* pkt = stick ? d->stick_pkt : hardware ? d->mouse_pkt : d->injected_pkt;
    // Byte 0 of a standard 3-byte PS/2 mouse packet always has bit 3 set.
    if (idx == 0 && (b & 0x08u) == 0) {
        if (hardware) ++d->aux.unsynced;
        return;
    }
    pkt[idx++] = b;
    if (idx < 3) return;
    idx = 0;
    if (hardware) ++d->aux.packets;
    if (stick) ++d->aux.stick;

    const uint8_t flags = pkt[0];
    int32_t dx = static_cast<int32_t>(pkt[1]);
    int32_t dy = static_cast<int32_t>(pkt[2]);
    if ((flags & 0x10u) != 0) dx -= 256;
    if ((flags & 0x20u) != 0) dy -= 256;
    dy = -dy; // Convert PS/2 upward-Y to screen downward-Y

    if (hardware && (dx || dy)) ++d->aux.moves;
    if (dx != 0 && sink.push_mouse) {
        sink.push_mouse(sink.ctx, abi::InputEvent{
            static_cast<uint16_t>(abi::InputEvType::kRel), 0, dx, 0, 0, 0
        });
    }
    if (dy != 0 && sink.push_mouse) {
        sink.push_mouse(sink.ctx, abi::InputEvent{
            static_cast<uint16_t>(abi::InputEvType::kRel), 1, dy, 0, 0, 0
        });
    }
    const uint8_t btns = flags & 0x07u;
    auto& held = stick ? d->stick_btns : d->mouse_btns;
    const uint8_t other = stick ? (d->pad.button | d->mouse_btns) : (d->stick_btns | d->pad.button);
    const uint8_t changed = (btns ^ held) & ~other;
    held = btns;
    for (uint16_t bit = 0; bit < 3; ++bit) {
        if ((changed & (1u << bit)) != 0 && sink.push_mouse) {
            sink.push_mouse(sink.ctx, abi::InputEvent{
                static_cast<uint16_t>(abi::InputEvType::kBtn), bit,
                (btns & (1u << bit)) ? 1 : 0, 0, 0, 0
            });
        }
    }
}

void ps2_feed_mouse_byte(HidDev* self, uint8_t b, const EventSink& sink) {
    mouse_byte(reinterpret_cast<Ps2Dev*>(self), b, sink, false);
}

// Keep only classification bits, never a packet or position.
void count_report(SynTrial& t, uint8_t b) {
    if ((t.index == 0 && (b & 0xC8) != 0x80) || (t.index == 3 && (b & 0xC8) != 0xC0)) {
        ++t.bad;
        t.index = 0;
        return;
    }
    switch (t.index++) {
    case 0: t.w = ((b & 0x30) >> 2) | ((b & 4) >> 1); break;
    case 1: t.contacts = t.w == 2 && b <= 5 ? b : 0; break;
    case 2: t.pressure = b > 0; break;
    case 3: t.w |= (b & 4) >> 2; break;
    case 5:
        t.index = 0;
        if (t.w == 2) {
            if ((b & 0x30) == 0x10) ++t.secondary;
            else if ((b & 0x30) == 0x20) {
                if (t.contacts == 2) ++t.contact2;
                if (t.contacts == 3) ++t.contact3;
            }
        } else if (t.pressure) {
            if (t.w == 0) ++t.two;
            else if (t.w == 1) ++t.three_plus;
            else if (t.w >= 4) ++t.single;
        }
        break;
    }
}

// Restart the movement baseline whenever the number of contacts changes.
void pad_motion(Ps2Dev& d, const EventSink& sink, int x, int y, uint8_t fingers, uint8_t buttons, unsigned w) {
    auto& pad = d.pad;
    auto emit = [&](abi::InputEvType type, uint16_t code, int value) {
        if (sink.push_mouse) sink.push_mouse(sink.ctx, abi::InputEvent{
            static_cast<uint16_t>(type), code, value, 0, 0, 0});
    };
    for (unsigned i = 0; i < 2; ++i) {
        const unsigned mask = 1u << i;
        if (!((buttons ^ pad.button) & mask)) continue;
        if (buttons & mask) {
            if (i) ++d.aux.right;
            else ++d.aux.left;
        }
        if (!((d.stick_btns | d.mouse_btns) & mask)) emit(abi::InputEvType::kBtn, i, (buttons >> i) & 1);
    }
    pad.button = buttons;
    const int dx = x - pad.x, dy = y - pad.y;
    if (d.aux.mux) {
        // Like the HID touchpad decoder, bound taps by report count when
        // the packets have no timestamps. The pad runs at 120 reports/s.
        if (!pad.fingers && fingers) {
            pad.tap = fingers;
            pad.frames = 0;
        }
        if (buttons || d.stick_btns || d.mouse_btns || (fingers && w >= 12)) pad.tap = 0;
        if (pad.tap && fingers) {
            if (fingers > pad.tap) pad.tap = fingers;
            // Jitter back and forth should not add up to a swipe. The
            // reported centroid also jumps when a second finger lands.
            if (pad.fingers != fingers) pad.tap_x = x, pad.tap_y = y;
            const int tx = x - pad.tap_x, ty = y - pad.tap_y;
            const int radius = fingers == 1 ? 130 : 95;
            if (++pad.frames > 26 || tx * tx + ty * ty > radius * radius) pad.tap = 0;
        } else if (pad.tap) {
            ++d.aux.taps[pad.tap - 1];
            emit(abi::InputEvType::kBtn, pad.tap - 1, 1);
            emit(abi::InputEvType::kBtn, pad.tap - 1, 0);
            pad.tap = 0;
        }
    }
    if (pad.fingers != fingers || dx > 800 || dx < -800 || dy > 800 || dy < -800) {
        pad.axis = 0;
        pad.rx = pad.ry = 0;
    } else if (fingers == 1 || fingers == 2) {
        auto axis = [&](int& rem, int delta, int scale, uint16_t code) {
            rem += delta;
            if (rem / scale) {
                emit(abi::InputEvType::kRel, code, rem / scale);
                rem %= scale;
                ++d.aux.moves;
                if (code >= 2) pad.tap = 0;
                if (code == 2) ++d.aux.scroll;
                if (code == 3) ++d.aux.horizontal;
            }
        };
        if (fingers == 1) {
            axis(pad.rx, dx, 5, 0);
            axis(pad.ry, -dy, 5, 1);
        } else if (!pad.button && !d.aux.mux && !d.aux.elan) {
            axis(pad.ry, dy, 100, 2);
        } else if (!pad.button) {
            // Lock to the dominant axis until the finger count changes.
            if (!pad.axis) {
                pad.rx += dx;
                pad.ry += dy;
                const int ax = pad.rx < 0 ? -pad.rx : pad.rx, ay = pad.ry < 0 ? -pad.ry : pad.ry;
                if (ax >= 100 || ay >= 100) pad.axis = ax > ay ? 3 : 2;
            } else if (pad.axis == 2) pad.ry += dy;
            else pad.rx += dx;
            if (pad.axis) axis(pad.axis == 2 ? pad.ry : pad.rx, 0, 100, pad.axis);
        }
    }
    pad.fingers = fingers;
    pad.x = x;
    pad.y = y;
}

// Synaptics new-format absolute packets.
void pad_report(Ps2Dev& d, const EventSink& sink) {
    auto& pad = d.pad;
    const auto* b = pad.report;
    const unsigned w = ((b[0] & 0x30) >> 2) | ((b[0] & 4) >> 1) | ((b[3] & 4) >> 2);
    if (w == 2 || w == 3) return; // auxiliary and pass-through packets
    ++d.aux.packets;
    const int x = ((b[3] & 16) << 8) | ((b[1] & 15) << 8) | b[4];
    const int y = ((b[3] & 32) << 7) | ((b[1] & 240) << 4) | b[5];
    const uint8_t fingers = !b[2] ? 0 : w == 0 ? 2 : w == 1 ? 3 : 1;
    // SYN3027 has separate buttons. A clickpad instead reports its switch
    // as a mismatch of the two L bits. Keep the chosen button through a drag.
    const bool down = (b[0] ^ b[3]) & 1;
    const uint8_t buttons = d.aux.mux ? b[0] & 3 :
                            !down ? 0 : pad.button ? pad.button : fingers == 2 ? 2 : 1;
    pad_motion(d, sink, x, y, fingers, buttons, w);
}

// ELAN v4 interleaves six-byte TrackPoint reports with touchpad contacts.
// Status releases slots, heads set absolute positions and motion updates up to two slots.
bool elan_report(Ps2Dev& d, const EventSink& sink) {
    const auto* b = d.pad.report;
    if ((b[3] & 15) == 6) {
        // The first byte carries standard PS/2 signs. The next two
        // bytes and the fourth byte repeat them with inverted polarity.
        const bool neg_x = b[0] & 0x10, neg_y = b[0] & 0x20;
        if ((b[0] & 0xC8) || b[1] != (neg_x ? 0 : 128) || b[2] != (neg_y ? 0 : 128) ||
            b[3] != (6 | (~b[0] & 0x30))) return false;
        if ((b[4] >> 7) != neg_x || (b[5] >> 7) != neg_y || b[4] == 128 || b[5] == 128) return true;
        const uint8_t flags = b[0] | 8;
        mouse_byte(&d, flags, sink, true, true);
        mouse_byte(&d, b[4], sink, true, true);
        mouse_byte(&d, b[5], sink, true, true);
        return true;
    }
    if (d.aux.elan_fw & 0x4000) {
        if (b[3] & 8) return false;
    } else if ((b[0] & 8) || (b[3] & 0x1c) != 0x10) return false;

    auto& pad = d.elan;
    const unsigned id = b[3] >> 5;
    switch (b[3] & 3) {
    case 0:
        pad.contacts &= b[1] & 31;
        break;
    case 1:
        if (!id || id > 5) return false;
        pad.x[id - 1] = ((b[1] & 15) << 8) | b[2];
        pad.y[id - 1] = ((b[4] & 15) << 8) | b[5];
        pad.contacts |= 1u << (id - 1);
        break;
    case 2: {
        const unsigned first = b[0] >> 5;
        if (!first || first > 5 || id > 5) return false;
        const int scale = b[0] & 16 ? 5 : 1;
        auto move = [&](unsigned slot, int8_t dx, int8_t dy) {
            if (!(pad.contacts & (1u << (slot - 1)))) return;
            pad.x[slot - 1] += dx * scale;
            pad.y[slot - 1] += dy * scale;
        };
        move(first, b[1], b[2]);
        if (id) move(id, b[4], b[5]);
        break;
    }
    default: return false;
    }
    ++d.aux.packets;
    int x = 0, y = 0;
    uint8_t fingers = 0;
    for (unsigned i = 0; i < 5; ++i) {
        if (!(pad.contacts & (1u << i))) continue;
        x += pad.x[i];
        y += pad.y[i];
        ++fingers;
    }
    if (fingers) {
        x /= fingers;
        y /= fingers;
    }
    const uint8_t buttons = !(b[0] & 3) ? 0 : d.pad.button ? d.pad.button : fingers == 2 ? 2 : 1;
    pad_motion(d, sink, x, y, fingers, buttons, 0);
    return true;
}

void aux_byte(Ps2Dev* d, uint8_t status, uint8_t b, const EventSink& sink) {
    ++d->aux.bytes;
    if (d->aux.mux && !(status & kMuxError)) {
        const unsigned port = status >> 6;
        if (port == kStickPort) {
            d->pad.tap = 0;
            mouse_byte(d, b, sink, true, true);
            return;
        }
        if (port != kPadPort) return;
    } else if (d->aux.mux || (status & 0xC0u)) {
        ++d->aux.errors;
        d->stick_idx = d->pad.tap = d->pad.fingers = 0;
        d->elan = {};
        d->aux.trial.index = 0;
        d->mouse_idx = 0;
        return;
    }
    if (d->aux.elan) {
        auto& index = d->elan.index;
        d->pad.report[index++] = b;
        if (index == 6) {
            if (elan_report(*d, sink)) index = 0;
            else {
                ++d->aux.unsynced;
                for (unsigned i = 1; i < 6; ++i) d->pad.report[i - 1] = d->pad.report[i];
                index = 5;
            }
        }
        return;
    }
    auto& t = d->aux.trial;
    if (t.active && t.pointer) {
        const unsigned index = t.index;
        count_report(t, b);
        d->pad.report[index] = b;
        if (index == 5) pad_report(*d, sink);
        else if (!t.index) d->pad.tap = d->pad.fingers = 0;
    } else if (t.active) count_report(t, b);
    else if (!d->aux.trial.pending) mouse_byte(d, b, sink, true);
}

// Enable reporting alone does not switch a device out of remote mode.
template <class Command> void start_mouse(Ps2AuxStats& aux, Command command) {
    aux.stream_ack = command(0xEAu);
    aux.ack = command(0xF4u);
}

template <class Send, class Receive>
struct SynCommands {
    Send send;
    Receive receive;

    bool status(uint32_t& word) {
        if (!send(0xE9)) return false;
        uint32_t value = 0;
        for (unsigned i = 0; i < 3; ++i) {
            uint8_t b;
            if (!receive(b)) return false;
            value = (value << 8) | b;
        }
        word = value;
        return true;
    }
    bool slice(uint8_t value) {
        if (!send(0xE6)) return false;
        for (int shift = 6; shift >= 0; shift -= 2)
            if (!send(0xE8) || !send((value >> shift) & 3u)) return false;
        return true;
    }
    bool query(uint8_t selector, uint32_t& word) { return slice(selector) && status(word); }
    bool set(uint8_t value, uint8_t rate) { return slice(value) && send(0xF3) && send(rate); }
    bool settings(uint32_t saved) {
        const bool resolution = send(0xE8) && send((saved >> 8) & 3u);
        return send((saved & 0x100000u) ? 0xE7 : 0xE6) && resolution;
    }

    bool finish(Ps2AuxStats& aux) {
        auto& t = aux.trial;
        t.active = false;
        t.index = 0;
        for (unsigned attempt = 0; attempt < 3; ++attempt) {
            bool ok = send(0xF5);
            if (t.changed) {
                uint32_t modes;
                ok = set(t.mode, 0x14) && query(1, modes) && (t.pointer || (modes >> 8) == 0x3B47) &&
                     (modes & 255) == t.mode && ok;
            }
            if (t.saved_valid && !settings(t.saved)) ok = false;
            start_mouse(aux, send);
            if (ok && aux.stream_ack && aux.ack) {
                t.pending = false;
                aux.syn.restored = true;
                return true;
            }
        }
        return false; // suppress unverified input until another cancel succeeds
    }

    void expire(Ps2AuxStats& aux, bool clock_ok, uint64_t now) {
        if (aux.trial.active && !aux.trial.pointer && (!clock_ok || now >= aux.trial.deadline)) finish(aux);
    }

    bool begin(Ps2AuxStats& aux, uint64_t now, bool pointer = false) {
        auto& t = aux.trial;
        const auto& s = aux.syn;
        if (t.pending || !s.restored || !s.valid || !s.has_ext) return false;
        if (pointer) {
            // SYN3098: newer firmware puts a board ID in the upper bytes
            // of query 1. Its low byte still carries the operating mode.
            const bool clickpad = s.id == 0x10471A && s.caps == 0xF00423 && s.ext == 0x12E800;
            if (aux.mux ? !s.syn3027() : !clickpad) return false;
        } else if (s.id != 0x024717 || s.caps != 0xD04731 || s.ext != 0x0A0000) return false;
        t = {};
        t.pending = true;
        t.pointer = pointer;
        aux.syn.restored = false;
        const uint8_t absolute_mode = aux.mux ? 0xC5 : 0x85;
        // SYN3098 can retain absolute mode with the disable-gestures bit clear.
        const uint8_t mode_mask = aux.mux ? 0xFF : 0xFB;
        uint32_t modes, model, id;
        if (send(0xF5) && status(t.saved) && ((t.saved >> 8) & 255) <= 3) {
            t.saved_valid = true;
            // Firmware 7.2 still has the legacy mode query signature.
            if (query(0, id) && id == s.id && query(3, model) && (model & 0x80) &&
                query(1, modes) && (t.pointer || (modes >> 8) == 0x3B47) &&
                (!(modes & 0x80) || (pointer && (modes & mode_mask) == (absolute_mode & mode_mask)))) {
                // A warm reboot or service restart can preserve our absolute mode.
                t.mode = modes & 0x80 ? 0x40 : static_cast<uint8_t>(modes);
                t.changed = true; // even a lost final ACK can leave absolute mode set
                // Absolute, disable firmware gestures, W. Only the timed trial requests AGM.
                if (set(absolute_mode, 0x14) && (pointer || set(3, 0xC8)) && send(0xF4)) {
                    t.active = t.started = true;
                    t.deadline = now + 15000000;
                    return true;
                }
            }
        }
        finish(aux);
        return false;
    }
};

// Synaptics encodes a read selector in four Set Resolution parameters.
// Never issue Set Sample Rate (would commit a mode), reset or enable absolute input.
template <class Send, class Receive>
void read_synaptics(Ps2AuxStats& aux, Send send, Receive receive) {
    auto& result = aux.syn;
    result = {};
    SynCommands io{send, receive};
    auto identify = [&]() -> const char* {
        if (!io.query(0, result.id)) return "identify_io";
        if ((result.id & 0xFF00u) != 0x4700u) return "unknown";
        if (!io.query(2, result.caps)) return "caps_io";
        const unsigned version = ((result.id & 15u) << 8) | (result.id >> 16);
        if (version < 0x705 && (result.caps & 0xFF00u) != 0x4700u) return "invalid";
        result.valid = true;
        if ((result.caps & 0x800000u) && ((result.caps >> 20) & 7u) >= 4u) {
            if (!io.query(0x0C, result.ext)) return "ext_io";
            result.has_ext = true;
        }
        return "ok";
    };

    // Pause the known relative stream. Save standard PS/2 settings before
    // touching resolution or scaling, even on a non-Synaptics mouse.
    uint32_t saved = 0;
    bool restored = true;
    if (!send(0xF5)) result.state = "pause_io";
    else if (!io.status(saved) || ((saved >> 8) & 255u) > 3u) result.state = "status_io";
    else {
        result.state = identify();
        restored = io.settings(saved) || io.settings(saved);
    }
    // Also run on partial replies and lost ACKs. Keep both ACKs observable.
    start_mouse(aux, send);
    if (!aux.stream_ack || !aux.ack) start_mouse(aux, send);
    result.restored = restored && aux.stream_ack && aux.ack;
}

// ALPS DualPoint v2. Keep both devices in standard relative packet mode.
// Only change hardware tapping on explicit request and an exact E7 match.
template <class Send, class Receive, class Drain>
bool read_alps(Ps2AuxStats& aux, Send send, Receive receive, Drain drain, int tapping) {
    SynCommands io{send, receive};
    auto& a = aux.alps;
    a = {};
    a.state = "io";
    auto report = [&](uint8_t scale, uint32_t& word) {
        return send(0xE8) && send(0) && send(scale) && send(scale) && send(scale) && io.status(word);
    };
    uint32_t saved = 0;
    bool restored = true, ok = false;
    if (send(0xF5) && io.status(saved) && ((saved >> 8) & 255u) <= 3u) {
        if (report(0xE6, a.e6)) {
            if (a.e6 != 10 && a.e6 != 100) a.state = "unknown", ok = tapping < 0;
            else if (report(0xE7, a.e7)) {
                if (a.e7 != 0x6303C8) a.state = "unknown", ok = tapping < 0;
                else if (tapping < 0) {
                    a.state = "dualpoint-v2";
                    ok = true;
                } else {
                    // Select the pad, issue the tapping sequence, then deselect
                    // even if a command lost its acknowledgement. Drain up to 3
                    // trailing bytes after passthrough transitions per ALPS v2.
                    auto route = [&](uint8_t c) {
                        const bool r = send(c) && send(c) && send(c) && send(0xF5);
                        drain();
                        return r;
                    };
                    uint32_t status;
                    ok = route(0xE7) && io.status(status) && send(0xF5) && send(0xF5) &&
                         send(tapping ? 0xF3 : 0xE8) && send(tapping ? 10 : 0) &&
                         send(0xF5) && send(0xF5) && send(0xF5) && io.status(status);
                    restored = route(0xE6) || route(0xE6);
                    if (ok) {
                        uint32_t e6_after = a.e6;
                        if (report(0xE6, e6_after)) a.e6 = e6_after;
                        a.state = tapping ? "tap-on" : "tap-off";
                    }
                }
            }
        }
        restored = (io.settings(saved) || io.settings(saved)) && restored;
    }
    start_mouse(aux, send);
    if (!aux.ack || !aux.stream_ack) start_mouse(aux, send);
    a.restored = restored && aux.ack && aux.stream_ack;
    return a.restored && ok;
}

template <class Send, class Receive>
bool read_alps(Ps2AuxStats& aux, Send send, Receive receive, int tapping) {
    return read_alps(aux, send, receive, []() {}, tapping);
}

auto syn_port(Ps2Dev& d, const EventSink& sink, int port = -1) {
    auto receive = [&d, &sink, port](uint8_t& b) {
        for (int i = 0; i < 16 && ps2_wait_out_full(); ++i) {
            const uint8_t st = g_io.status(), data = g_io.data();
            if (st & 0x20u) {
                if (port >= 0 && (st >> 6) != port) {
                    aux_byte(&d, st, data, sink);
                    continue;
                }
                if (st & (port >= 0 ? kMuxError : 0xC0)) return false;
                b = data;
                return true;
            }
            // Keep typing functional without issuing nested LED commands.
            if (!(st & 0xC0u)) d.keyboard.feed_set1(data, sink);
        }
        return false;
    };
    auto send = [receive, port](uint8_t cmd) {
        if (!ps2_wait_in_clear()) return false;
        g_io.command(port < 0 ? kPs2CmdWriteAux : kMuxPrefix + port);
        if (!ps2_wait_in_clear()) return false;
        g_io.write_data(cmd);
        uint8_t b;
        for (int i = 0; i < 16 && receive(b); ++i) {
            if (b == 0xFA) return true;
            if (b == 0xFE) return false;
        }
        return false;
    };
    return SynCommands{send, receive};
}

template <class Port>
bool elan_absolute(Port& io, Ps2AuxStats& aux) {
    if (!io.send(0xF6) || !io.send(0xF5) || !io.send(0xE6) || !io.send(0xE6) ||
        !io.send(0xE6) || !io.status(aux.elan_id)) return false;
    if (aux.elan_id != 0x3c03c8 && aux.elan_id != 0x3c0300) return false;
    if (!io.query(1, aux.elan_fw) || ((aux.elan_fw >> 16) & 15) < 6) return false;
    // ELAN v4 register 7 selects six-byte absolute mode.
    const uint8_t write[] = {0xF8, 0, 0xF8, 7, 0xF8, 0, 0xF8, 1, 0xE6, 0xF4};
    for (auto b : write) if (!io.send(b)) return false;
    return true;
}

bool trial_time(abi::IoRing& ring, uint64_t& now) {
    uint64_t sec;
    uint32_t ns;
    if (!usr::clock_monotonic(ring, &sec, &ns)) return false;
    now = sec * 1000000u + ns / 1000u;
    return true;
}

void ps2_poll_hw(HidDev* self, abi::IoRing& ring, const EventSink& sink) {
    if (!self->hw_present) return;
    auto* d = reinterpret_cast<Ps2Dev*>(self);
    auto take = [&](uint32_t irq, bool& silent) {
        if (irq && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqPoll, irq, 0, 0, 0, 121)) > 0) silent = false;
    };
    take(self->kbd_irq, d->kbd_silent);
    take(self->mouse_irq, d->mouse_silent);
    if (d->aux.trial.active && !d->aux.trial.pointer) {
        uint64_t now = 0;
        const bool ok = trial_time(ring, now);
        syn_port(*d, sink).expire(d->aux, ok, now);
    }
    self->poll_ms = d->kbd_silent || d->mouse_silent || d->aux.trial.active ? 10u : 0u;
    for (int limit = 0; limit < 32; ++limit) {
        const uint8_t st = g_io.status();
        if (st == 0xFFu || (st & 0x01u) == 0) break;
        const uint8_t data = g_io.data();
        if ((st & 0x20u) != 0) {
            aux_byte(d, st, data, sink);
        } else if (!(st & 0xC0u)) {
            ps2_feed_scancode(self, data, sink);
        }
    }
}

} // namespace

int32_t syn_trial(abi::IoRing& ring, const EventSink& sink, bool cancel, bool pointer) {
    auto& d = g_ps2;
    auto io = syn_port(d, sink, d.aux.mux ? kPadPort : -1);
    if (cancel) {
        if (!d.aux.trial.pending) return 0;
        for (uint16_t i = 0; i < 2; ++i)
            if ((d.pad.button & ~(d.stick_btns | d.mouse_btns) & (1u << i)) && sink.push_mouse)
                sink.push_mouse(sink.ctx, abi::InputEvent{static_cast<uint16_t>(abi::InputEvType::kBtn), i, 0, 0, 0, 0});
        d.pad = {};
        return io.finish(d.aux) ? 0 : abi::kErrIo;
    }
    uint64_t now;
    if (!d.base.hw_present || !d.aux.ack || !d.aux.stream_ack || d.mouse_idx || d.mouse_btns ||
        d.stick_idx || d.stick_btns || (g_io.status() & kPs2StatOutFull) || !trial_time(ring, now)) return abi::kErrBusy;
    return io.begin(d.aux, now, pointer) ? 0 : abi::kErrIo;
}

int32_t probe_alps(const EventSink& sink, int tapping) {
    auto& d = g_ps2;
    if (!d.base.hw_present || !d.aux.ack || !d.aux.stream_ack || d.aux.mux || d.aux.trial.pending ||
        d.mouse_idx || d.mouse_btns || (g_io.status() & kPs2StatOutFull)) return abi::kErrBusy;
    auto io = syn_port(d, sink);
    auto drain = [&]() {
        uint8_t dummy = 0;
        for (int i = 0; i < 3 && (g_io.status() & kPs2StatOutFull); ++i) (void)io.receive(dummy);
    };
    return read_alps(d.aux, io.send, io.receive, drain, tapping) ? 0 : abi::kErrIo;
}

void start_elan(const EventSink& sink) {
    auto& d = g_ps2;
    if (!d.aux.ack || !d.aux.stream_ack || d.aux.elan) return;
    auto io = syn_port(d, sink);
    d.mouse_idx = 0;
    d.elan = {};
    d.pad = {};
    d.aux.elan = elan_absolute(io, d.aux);
    if (!d.aux.elan) {
        io.send(0xF6);
        start_mouse(d.aux, io.send);
    }
}

int32_t probe_synaptics(const EventSink& sink) {
    auto& d = g_ps2;
    if (!d.base.hw_present || !d.aux.ack || !d.aux.stream_ack || d.mouse_idx || d.stick_idx ||
        (g_io.status() & kPs2StatOutFull))
        return abi::kErrBusy;
    if (d.aux.trial.pending) return abi::kErrBusy;
    auto io = syn_port(d, sink, d.aux.mux ? kPadPort : -1);
    read_synaptics(d.aux, io.send, io.receive);
    return d.aux.syn.restored ? 0 : abi::kErrIo;
}

// Active 8042 multiplexing. The first two loopback bytes echo, the last
// returns the controller version. Preserve keyboard input during the exchange.
static bool mux_mode(bool enable, const EventSink& sink) {
    const uint8_t seq[] = {0xF0, uint8_t(enable ? 0x56 : 0xF6), uint8_t(enable ? 0xA4 : 0xA5)};
    for (unsigned i = 0; i < 3; ++i) {
        if (!ps2_wait_in_clear()) return false;
        g_io.command(kAuxLoopback);
        if (!ps2_wait_in_clear()) return false;
        g_io.write_data(seq[i]);
        bool echo = false;
        for (unsigned n = 0; n < 16 && ps2_wait_out_full(); ++n) {
            const auto st = g_io.status(), b = g_io.data();
            if (!(st & 0x20)) {
                if (!(st & 0xC0)) g_ps2.keyboard.feed_set1(b, sink);
                continue;
            }
            if (i == 2) return b == 0x11; // verified active mux revision 1.1
            echo = b == seq[i];
            break;
        }
        if (!echo) return false;
    }
    return false;
}

void start_syn3027(abi::IoRing& ring, const EventSink& sink) {
    auto& d = g_ps2;
    if (!d.base.hw_present || !g_io.aux || g_io.mmio) return;
    if (mux_mode(true, sink)) {
        d.aux.mux = true;
        auto pad = syn_port(d, sink, kPadPort);
        auto stick = syn_port(d, sink, kStickPort);
        // Pause pad reporting and suppress port 2 relative decode while probing the
        // stick so unsolicited pad bytes (or absolute packets after a hid-srv restart)
        // are not fed to mouse_byte().
        d.aux.trial.pending = true;
        (void)pad.send(0xF5);
        Ps2AuxStats other{};
        read_synaptics(other, stick.send, stick.receive);
        d.aux.trial.pending = false;
        read_synaptics(d.aux, pad.send, pad.receive);
        // Clear partial packet state and drain buffered AUX bytes from probing
        // so syn_trial() does not spuriously return kErrBusy.
        d.mouse_idx = d.stick_idx = 0;
        for (int i = 0; i < 32 && (g_io.status() & kPs2StatOutFull); ++i) {
            const uint8_t st = g_io.status(), b = g_io.data();
            if (!(st & 0x20u) && !(st & 0xC0u)) d.keyboard.feed_set1(b, sink);
        }
        if (other.syn.id == 0x004612 && other.syn.restored && d.aux.syn.syn3027() &&
            syn_trial(ring, sink, false, true) == 0) return;
        // If falling back from mux mode after a restarted hid-srv left the pad in
        // absolute mode (0xC5), restore relative mode before disabling mux.
        if (!d.aux.trial.pending && d.aux.syn.syn3027()) {
            uint32_t modes = 0;
            if (pad.send(0xF5) && pad.query(1, modes) && (modes & 0x80)) (void)pad.set(0x40, 0x14);
            start_mouse(d.aux, pad.send);
        }
    }
    // If mode restoration failed, keep addressing the pad separately
    // so synstop can retry without interpreting absolute data as relative.
    if (d.aux.trial.pending) return;
    mux_mode(false, sink);
    d.aux.mux = false;
    start_mouse(d.aux, syn_port(d, sink).send);
}

// The EliteBook 1040 G4 reports the two brightness keys as vendor Set-1 codes.
inline bool hp_panel_keys(const char* header, int32_t n) {
    return n >= 24 && !__builtin_memcmp(header, "DSDT", 4) && !__builtin_memcmp(header + 10, "HPQOEM8417    ", 14);
}

void ps2_configure_controller(Ps2Dev& d, abi::IoRing& ring) {
    for (int i = 0; i < 16 && (g_io.status() & kPs2StatOutFull) != 0; ++i) {
        (void)g_io.data();
    }
    if (ps2_wait_in_clear()) {
        g_io.command(kPs2CmdEnableKbd);
    }
    if (g_io.aux && ps2_wait_in_clear()) {
        g_io.command(kPs2CmdEnableAux);
    }
    if (ps2_wait_in_clear()) {
        g_io.command(kPs2CmdReadConfig);
        if (ps2_wait_out_full()) {
            uint8_t cfg = g_io.data();
            cfg |= kPs2ConfigKbdIrq;
            cfg &= static_cast<uint8_t>(~kPs2ConfigKbdOff);
            if (d.translate) cfg |= kPs2ConfigTranslate;
            if (g_io.aux) {
                cfg |= kPs2ConfigAuxIrq;
                cfg &= static_cast<uint8_t>(~kPs2ConfigAuxOff);
            }
            if (ps2_wait_in_clear()) {
                g_io.command(kPs2CmdWriteConfig);
                if (ps2_wait_in_clear()) g_io.write_data(cfg);
            }
        }
    }
    auto command = [&](uint32_t irq, uint8_t aux, uint8_t cmd) {
        if (irq) (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqPoll, irq, 0, 0, 0, 121));
        if (!ps2_wait_in_clear()) return false;
        if (aux) {
            g_io.command(kPs2CmdWriteAux);
            if (!ps2_wait_in_clear()) return false;
        }
        g_io.write_data(cmd);
        return ps2_acked(aux);
    };
    d.aux.keyboard_ack = command(d.base.kbd_irq, 0u, 0xF4u);
    ++d.aux.configurations;
    if (g_io.aux) {
        start_mouse(d.aux, [&](uint8_t cmd) { return command(d.base.mouse_irq, 0x20u, cmd); });
        d.mouse_silent = d.aux.ack;
        d.base.ps2_aux = &d.aux;
    }
    d.kbd_silent = true;
    d.base.poll_ms = 10u;
}

void ps2_resume(HidDev* self, abi::IoRing& ring) {
    if (!self->hw_present || g_io.status() == 0xFFu) return;
    auto& d = *reinterpret_cast<Ps2Dev*>(self);
    d.elan = {};
    d.aux.elan = false;
    d.aux.elan_id = d.aux.elan_fw = 0;
    d.pad = {};
    d.mouse_idx = d.stick_idx = 0;
    // The controller restarts in relative mode. A pending absolute-mode
    // session would block the Synaptics probe and misdecode new packets.
    d.aux.trial = {};
    d.aux.syn = {};
    d.aux.mux = false;
    d.mouse_btns = d.stick_btns = 0;
    d.aux.alps = {};
    d.keyboard.left = d.keyboard.right = 0;
    d.keyboard.ext_e0 = false;
    d.keyboard.ext_e1_skip = 0;
    ps2_configure_controller(d, ring);
}

// Recover only the known controller, never replay a composite driver's
// entire resume callback while its other devices are already running.
bool retry_ps2(abi::IoRing& ring, const Ps2AuxStats* expected) {
    if (expected != &g_ps2.aux || !g_ps2.base.hw_present) return false;
    const auto before = g_ps2.aux.configurations;
    ps2_resume(&g_ps2.base, ring);
    return before != g_ps2.aux.configurations;
}

HidDev* probe_ps2(abi::IoRing& ring) {
    g_ps2 = Ps2Dev{};
    g_ps2.base.name = "ps2-i8042";
    g_ps2.base.poll_hw = ps2_poll_hw;
    g_ps2.base.feed_scancode = ps2_feed_scancode;
    g_ps2.base.feed_mouse_byte = ps2_feed_mouse_byte;
    g_ps2.base.resume = ps2_resume;

    g_io = I8042{};
    g_io.ring = &ring;
    uint32_t kbd_irq = 1, aux_irq = 12;
    // The PC keyboard sends set 2. On other machines the firmware chose between set 1 and the translation.
    bool translate = true;
    abi::PlatformDevInfo pdev{};
    if (usr::find_platform_dev(ring, abi::kPlatformMagicst2Kbd, pdev) && pdev.mmio_va) {
        g_io.mmio = reinterpret_cast<volatile uint8_t*>(static_cast<uintptr_t>(pdev.mmio_va));
        g_io.cmd_offset = 8;
        kbd_irq = pdev.irq;
        aux_irq = 0;
        translate = false;
    } else {
#if defined(__i386__) || defined(__x86_64__)
        if (usr::ring_call(ring, usr::make_sqe(abi::OpCode::kDevMap, 0, 0, 0, 5, 119)) != 0) return &g_ps2.base;
        g_io.aux = true;
#else
        return &g_ps2.base;
#endif
    }
    if (g_io.status() == 0xFFu) return &g_ps2.base; // no controller
    if (translate) {
        const int32_t dsdt = usr::p9_open(ring, "/dev/acpi/tables/DSDT", abi::kOpenRead);
        if (dsdt >= 0) {
            usr::SharedPage page(ring);
            const int32_t n = page.read(dsdt, 0, true, 24);
            g_ps2.keyboard.hp_brightness = hp_panel_keys(page.data(), n);
            (void)usr::close(ring, dsdt);
        }
    }
    // Flush any stale bytes from i8042 output buffer.
    for (int i = 0; i < 16 && (g_io.status() & kPs2StatOutFull) != 0; ++i) {
        (void)g_io.data();
    }
    auto claim = [&](uint32_t irq) {
        return irq && usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIrqClaim, irq, 0, 0, 0, 120)) == 0 ? irq : 0u;
    };
    g_ps2.base.kbd_irq = claim(kbd_irq);
    g_ps2.base.mouse_irq = g_io.aux ? claim(aux_irq) : 0u;
    g_ps2.translate = translate;
    ps2_configure_controller(g_ps2, ring);
    g_ps2.base.hw_present = true;
    return &g_ps2.base;
}

} // namespace hid
