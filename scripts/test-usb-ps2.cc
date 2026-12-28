// Host-only tests of cached interface enumeration and PS/2 packet accounting.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// clang++ -std=c++20 -Iinclude -Iuser -Iusb -Ihid -ffunction-sections -Wl,--gc-sections scripts/test-usb-ps2.cc -o /tmp/test-usb-ps2

#include "usb-srv/bus.h"
#include "drivers/ps2/driver.cc"
#include <cassert>
#include <cstdlib>

void* usr::malloc(size_t n) { return ::malloc(n); }
void usr::free(void* p) { ::free(p); }

// Scripted PS/2 transport. Status uses 2:1 scaling and resolution 2.
struct SynDevice {
    uint32_t words[4] = {0x100264, 0x054707, 0xC00002, 0x080800};
    uint8_t sent[64]{};
    unsigned count = 0, bytes = 0;
    int fail_send = -1, fail_read = -1, always_fail = -1;
    hid::Ps2AuxStats aux{};

    void run() {
        hid::read_synaptics(aux, [&](uint8_t cmd) {
            assert(count < sizeof(sent) && cmd != 0xF3 && cmd != 0xFF);
            sent[count++] = cmd;
            return cmd != always_fail && static_cast<int>(count - 1) != fail_send;
        }, [&](uint8_t& byte) {
            if (static_cast<int>(bytes) == fail_read) return false;
            assert(bytes < 12);
            byte = words[bytes / 3] >> (16 - (bytes % 3) * 8);
            ++bytes;
            return true;
        });
        assert(count >= 3 && sent[0] == 0xF5 && sent[count - 2] == 0xEA && sent[count - 1] == 0xF4);
    }
};

void test_synaptics() {
    SynDevice full;
    full.run();
    const auto& s = full.aux.syn;
    assert(s.restored && s.multifinger() && s.image_sensor() && s.advanced());
    const uint8_t expected[] = {
        0xF5, 0xE9,
        0xE6, 0xE8, 0, 0xE8, 0, 0xE8, 0, 0xE8, 0, 0xE9,
        0xE6, 0xE8, 0, 0xE8, 0, 0xE8, 0, 0xE8, 2, 0xE9,
        0xE6, 0xE8, 0, 0xE8, 0, 0xE8, 3, 0xE8, 0, 0xE9,
        0xE8, 2, 0xE7, 0xEA, 0xF4
    };
    assert(full.count == sizeof(expected) && !__builtin_memcmp(full.sent, expected, sizeof(expected)));

    SynDevice basic;
    basic.words[2] = 0xB00002; // only three extended requests
    basic.run();
    assert(basic.bytes == 9 && basic.aux.syn.multifinger() && !basic.aux.syn.has_ext);
    SynDevice legacy;
    legacy.words[1] = 0x044707;
    legacy.run();
    assert(!legacy.aux.syn.valid && legacy.bytes == 9);
    SynDevice mouse;
    mouse.words[1] = 0x000064;
    mouse.run();
    assert(mouse.bytes == 6 && !mouse.aux.syn.valid && mouse.aux.syn.restored);
    SynDevice separate;
    separate.words[3] = 0x080000;
    separate.run();
    assert(separate.aux.syn.advanced() && !separate.aux.syn.image_sensor());

    for (int i = 0; i < 12; ++i) {
        SynDevice partial;
        partial.fail_read = i;
        partial.run();
        assert(partial.aux.syn.restored && !partial.aux.syn.has_ext);
        assert(partial.aux.syn.valid == (i >= 9));
    }
    for (int i = 0; i < static_cast<int>(sizeof(expected)); ++i) {
        SynDevice lost;
        lost.fail_send = i;
        lost.run();
        assert(lost.aux.syn.restored);
        assert(lost.aux.syn.has_ext == (i >= 32));
    }
    SynDevice blocked;
    blocked.always_fail = 0xF4;
    blocked.run();
    assert(!blocked.aux.syn.restored && !blocked.aux.ack && blocked.count == 39);
    SynDevice scaling;
    scaling.always_fail = 0xE7;
    scaling.run();
    assert(!scaling.aux.syn.restored && scaling.aux.ack);
}

void test_trial() {
    hid::Ps2Dev ps{};
    auto& a = ps.aux;
    auto& t = a.trial;
    a.syn = {"ok", 0x024717, 0xD04731, 0x0A0000, true, true, true};
    uint8_t sent[256]{};
    unsigned n = 0, offset = 0;
    int fail = -1;
    uint32_t words[] = {0x100264, 0x024717, 0x000080, 0x3B4740, 0x3B4740};
    auto send = [&](uint8_t b) {
        assert(n < sizeof(sent));
        sent[n++] = b;
        return static_cast<int>(n - 1) != fail;
    };
    auto receive = [&](uint8_t& b) {
        unsigned i = offset / 3;
        b = words[i > 4 ? 4 : i] >> (16 - (offset % 3) * 8);
        ++offset;
        return true;
    };
    hid::SynCommands io{send, receive};
    a.syn.id = 0;
    assert(!io.begin(a, 100) && !n);
    a.syn.id = words[1];
    assert(io.begin(a, 100) && t.active && !a.syn.restored);
    const uint8_t enter[] = {
        0xE6, 0xE8, 2, 0xE8, 0, 0xE8, 1, 0xE8, 1, 0xF3, 0x14,
        0xE6, 0xE8, 0, 0xE8, 0, 0xE8, 0, 0xE8, 3, 0xF3, 0xC8, 0xF4
    };
    assert(n == 32 + sizeof(enter) && !__builtin_memcmp(sent + 32, enter, sizeof(enter)));
    assert(!io.begin(a, 200) && t.deadline == 15000100);

    hid::EventSink sink{};
    sink.push_mouse = [](void*, const abi::InputEvent&) { assert(false); };
    auto packet = [&](uint8_t first, uint8_t second, uint8_t z, uint8_t fourth, uint8_t last) {
        const uint8_t bytes[] = {first, second, z, fourth, 0, last};
        for (auto b : bytes) hid::aux_byte(&ps, 0x21, b, sink);
    };
    packet(0x90, 0, 50, 0xC0, 0);
    packet(0x80, 0, 50, 0xC0, 0);
    packet(0x80, 0, 50, 0xC4, 0);
    packet(0x80, 0, 0, 0xC4, 0); // no pressure
    packet(0x84, 0, 0, 0xC0, 0x10);
    packet(0x84, 2, 0, 0xC0, 0x20);
    packet(0x84, 3, 0, 0xC0, 0x20);
    packet(0x84, 3, 0, 0xC4, 0x20); // W=3, not AGM
    hid::aux_byte(&ps, 0x21, 0, sink);
    assert(t.bad == 1 && t.single == 1 && t.two == 1 && t.three_plus == 1);
    assert(t.secondary == 1 && t.contact2 == 1 && t.contact3 == 1 && !a.packets);
    io.expire(a, true, 15000099);
    assert(t.active);
    io.expire(a, true, 15000100);
    assert(a.syn.restored && !t.pending && !t.active && t.two == 1);
    const uint8_t exit[] = {
        0xF5, 0xE6, 0xE8, 1, 0xE8, 0, 0xE8, 0, 0xE8, 0, 0xF3, 0x14,
        0xE6, 0xE8, 0, 0xE8, 0, 0xE8, 0, 0xE8, 1, 0xE9,
        0xE8, 2, 0xE7, 0xEA, 0xF4
    };
    assert(n == 55 + sizeof(exit) && !__builtin_memcmp(sent + 55, exit, sizeof(exit)));

    for (fail = 32; fail < 82; ++fail) {
        n = offset = 0;
        const bool started = io.begin(a, 1);
        assert(started == (fail >= 55));
        if (started) assert(io.finish(a)); // early cancel and retry lost ACK
        assert(a.syn.restored && !t.pending);
    }
    n = offset = 0;
    fail = -1;
    assert(io.begin(a, 1));
    words[4] = 0x3B4785; // device still absolute
    io.expire(a, false, 0); // clock unavailable
    assert(!a.syn.restored && t.pending && !t.active);
    packet(0x80, 0, 50, 0xC0, 0);
    assert(!a.packets && !t.two);
    words[4] = 0x3B4740;
    assert(io.finish(a) && a.syn.restored);
    n = offset = 0;
    words[2] = 0; // old packet format
    assert(!io.begin(a, 1) && a.syn.restored && !t.changed);

    // SYN3098 uses a board ID in query 1. Only the requested pointer
    // mode may use it, and it must remain active past the trial timeout.
    n = offset = 0;
    assert(!io.begin(a, 100, true) && !n);
    a.syn = {"ok", 0x10471A, 0xF00423, 0x12E800, true, true, true};
    words[1] = a.syn.id;
    words[2] = 0x80;
    words[3] = words[4] = 0x123440;
    assert(!io.begin(a, 100) && !n);
    assert(io.begin(a, 100, true) && n == 44 && sent[43] == 0xF4);
    io.expire(a, true, 16000000);
    assert(t.active && t.pointer);

    struct Output { abi::InputEvent events[10]; unsigned count; } out{};
    sink.ctx = &out;
    sink.push_mouse = [](void* ctx, const abi::InputEvent& ev) {
        auto& o = *static_cast<Output*>(ctx);
        assert(o.count < 10);
        o.events[o.count++] = ev;
    };
    packet(0x90, 0x77, 50, 0xC0, 20);
    packet(0x90, 0x77, 50, 0xC0, 22);
    packet(0x90, 0x77, 50, 0xC0, 25);
    assert(out.count == 1 && out.events[0].code == 1 && out.events[0].value == -1);
    packet(0x90, 0x77, 0, 0xC0, 0);
    packet(0x80, 0x77, 50, 0xC0, 30);
    packet(0x80, 0x77, 50, 0xC0, 130);
    assert(out.count == 2 && out.events[1].code == 2 && out.events[1].value == 1);
    packet(0x80, 0x77, 50, 0xC1, 130);
    packet(0x90, 0x77, 50, 0xC1, 130);
    packet(0x90, 0x77, 0, 0xC0, 0);
    assert(out.count == 4 && out.events[2].type == static_cast<uint16_t>(abi::InputEvType::kBtn));
    assert(out.events[2].code == 1 && out.events[2].value == 1);
    assert(out.events[3].code == 1 && out.events[3].value == 0);
    assert(io.finish(a) && a.syn.restored && !t.active && !t.pending);

    // A warm reboot or HID service reload can leave the SYN3098 in the
    // exact absolute mode we selected. Cancel must still restore relative mode.
    constexpr uint32_t retained_modes[] = {0x367481, 0x367485};
    for (uint32_t mode : retained_modes) {
        n = offset = 0;
        words[3] = mode;
        assert(io.begin(a, 100, true) && t.mode == 0x40 && t.active);
        assert(io.finish(a) && a.syn.restored && !t.pending);
    }

    n = offset = 0;
    words[3] = 0x1234C5; // another absolute mode is not ours on this clickpad
    assert(!io.begin(a, 100, true) && a.syn.restored && !t.changed);

    // The HP stick answers the legacy probe. Only the verified pad on
    // the second mux channel may enter absolute mode, including reload.
    a.syn = {"ok", 0x014718, 0xD00123, 0x027C00, true, true, true};
    n = offset = 0;
    assert(!io.begin(a, 100, true) && !n);
    a.mux = true;
    words[1] = a.syn.id;
    words[2] = 0x01E2B1;
    words[3] = 0x20CBC5;
    words[4] = 0x20CB40;
    assert(io.begin(a, 100, true) && t.mode == 0x40 && t.active);
    assert(io.finish(a) && a.syn.restored && !t.pending);
}

void test_elan() {
    hid::Ps2Dev ps{};
    ps.aux.elan = true;
    ps.aux.elan_fw = 0x5f3001;
    struct Events {
        int dx = 0, dy = 0, wheel = 0;
        unsigned clicks = 0;
    } events;
    hid::EventSink sink{};
    sink.ctx = &events;
    sink.push_mouse = [](void* ctx, const abi::InputEvent& ev) {
        auto& e = *static_cast<Events*>(ctx);
        if (ev.type == static_cast<unsigned>(abi::InputEvType::kBtn)) {
            if (ev.value) ++e.clicks;
        } else if (ev.code == 0) e.dx += ev.value;
        else if (ev.code == 1) e.dy += ev.value;
        else if (ev.code == 2) e.wheel += ev.value;
    };
    auto packet = [&](const uint8_t (&bytes)[6]) {
        for (auto b : bytes) hid::aux_byte(&ps, 0x21, b, sink);
    };
    packet({0, 1, 0, 0x31, 1, 0});
    packet({0x20, 10, 5, 0x12, 0, 0});
    assert(events.dx == 2 && events.dy == -1);
    packet({0, 4, 0, 0x51, 3, 0});
    packet({0x30, 0, 40, 0x52, 0, 40});
    assert(events.wheel == 2 && events.dx == 2 && events.dy == -1);
    packet({0x30, 0, 216, 0x52, 0, 216});
    assert(events.wheel == 0 && ps.aux.scroll == 2);
    packet({0, 0, 0, 0x10, 0, 0});
    packet({1, 0, 0, 0x10, 0, 0});
    packet({0, 0, 0, 0x10, 0, 0});
    packet({0x11, 0, 128, 0x26, 252, 3});
    packet({0, 128, 128, 0x36, 0, 0});
    assert(events.dx == -2 && events.dy == -4 && events.clicks == 2);
    packet({0x20, 128, 0, 0x16, 4, 253});
    packet({0x30, 0, 0, 0x06, 252, 253});
    packet({0, 128, 128, 0x36, 4, 3});
    assert(events.dx == 2 && events.dy == -1);
    assert(ps.aux.stick == 5 && !ps.aux.unsynced);
}

void test_mux() {
    hid::Ps2Dev ps{};
    auto& a = ps.aux;
    a.mux = a.trial.active = a.trial.pointer = true;
    struct Output {
        abi::InputEvent events[48];
        unsigned n;
    } out{};
    hid::EventSink sink{};
    sink.ctx = &out;
    sink.push_mouse = [](void* ctx, const abi::InputEvent& ev) {
        auto& o = *static_cast<Output*>(ctx);
        assert(o.n < 48);
        o.events[o.n++] = ev;
    };
    auto stick = [&](uint8_t b) { hid::aux_byte(&ps, 0x61, b, sink); };
    auto pad = [&](uint8_t b) { hid::aux_byte(&ps, 0xA1, b, sink); };
    auto packet = [&](unsigned fingers, int x, int y, unsigned btn = 0) {
        pad((fingers < 2 ? 0x90 : 0x80) | btn);
        pad(0x77);
        pad(fingers ? 44 : 0);
        pad((fingers == 3 ? 0xC4 : 0xC0) | btn);
        pad(x);
        pad(y);
    };
    auto check = [&](unsigned i, abi::InputEvType type, unsigned code, int value) {
        assert(i < out.n);
        const auto& e = out.events[i];
        assert(e.type == static_cast<uint16_t>(type) && e.code == code && e.value == value);
    };
    constexpr auto btn = abi::InputEvType::kBtn, rel = abi::InputEvType::kRel;
    for (unsigned i = 1; i <= 3; ++i) {
        packet(i, 0, 0);
        packet(0, 0, 0);
        check(2*i-2, btn, i-1, 1);
        check(2*i-1, btn, i-1, 0);
        assert(a.taps[i-1] == 1);
    }
    out.n = 0;
    packet(2, 20, 20);
    stick(8);
    packet(2, 130, 25);
    stick(4);
    packet(2, 130, 200);
    stick(0);
    packet(0, 0, 0);
    check(0, rel, 3, 1);
    check(1, rel, 0, 4);
    assert(out.n == 2 && a.stick == 1 && a.horizontal == 1 && !a.scroll);
    packet(2, 20, 210);
    packet(2, 20, 10);
    packet(0, 0, 0);
    check(2, rel, 2, -2);
    assert(out.n == 3 && a.scroll == 1);
    // Hold the same button on both devices, releasing the pad first.
    packet(1, 0, 0, 1);
    stick(9); stick(0); stick(0);
    packet(0, 0, 0);
    assert(out.n == 4);
    stick(8); stick(0); stick(0);
    packet(0, 0, 0, 2);
    packet(0, 0, 0);
    check(3, btn, 0, 1);
    check(4, btn, 0, 0);
    check(5, btn, 1, 1);
    check(6, btn, 1, 0);
    assert(out.n == 7 && a.left == 1 && a.right == 1);
    // Holds, movement and interrupted packets cannot generate taps.
    for (int i = 0; i < 40; ++i) packet(1, 0, 0);
    packet(0, 0, 0);
    packet(1, 0, 0);
    packet(1, 200, 0);
    packet(0, 0, 0);
    check(7, rel, 0, 40);
    packet(1, 0, 0);
    pad(0x90);
    hid::aux_byte(&ps, 0xA5, 0xFE, sink);
    packet(0, 0, 0);
    assert(out.n == 8 && a.errors == 1 && !a.trial.bad && !a.unsynced);
}

void test_alps() {
    for (int tap = -1; tap <= 1; ++tap) {
        for (unsigned kind = 0; kind < 4; ++kind) {
            hid::Ps2AuxStats aux{};
            uint32_t words[] = {0x100264, 100, kind == 1 ? 0x100064u : 0x6303C8u, 0, 0, tap ? 100u : 10u};
            unsigned n = 0, count = 0;
            uint8_t sent[64]{};
            bool ok = hid::read_alps(aux, [&](uint8_t c) {
                assert(count < sizeof(sent));
                sent[count++] = c;
                return kind != 3 || c != 0xF4;
            }, [&](uint8_t& b) {
                if (kind == 2 && n == 7) return false;
                assert(n < 18);
                b = words[n / 3] >> (16 - n % 3 * 8);
                ++n;
                return true;
            }, tap);
            assert(ok == (kind == 0 || (kind == 1 && tap < 0)));
            assert(aux.alps.restored == (kind != 3));
            assert(sent[count - 2] == 0xEA && sent[count - 1] == 0xF4);
            if (kind == 1 || kind == 2 || tap < 0)
                for (unsigned j = 0; j < count; ++j) assert(sent[j] != 0xF3);
        }
    }
}

int main() {
    test_alps();
    test_elan();
    test_mux();
    test_trial();
    test_synaptics();
    usb::Device dev{};
    const uint8_t cfg[] = {
        9, 2, 46, 0, 2, 1, 0, 128, 50,
        9, 4, 0, 0, 1, 14, 1, 0, 0,
        9, 4, 1, 0, 0, 14, 2, 0, 0,
        9, 4, 1, 1, 1, 14, 2, 0, 0,
        4, 4, 2, 0, // short interface
        9, 4, 3, 0, 1, 14, // truncated descriptor
    };
    assert(dev.config.append(cfg, sizeof(cfg)));
    unsigned seen = 0;
    usb::each_default_interface(&dev, [&](uint8_t iface, uint8_t cls, uint8_t sub) {
        assert(iface == seen && cls == 14 && sub == seen + 1);
        ++seen;
    });
    assert(seen == 2 && dev.claims.empty());

    hid::Ps2Dev ps{};
    int x = 0;
    hid::EventSink sink{};
    sink.ctx = &x;
    sink.push_mouse = [](void* ctx, const abi::InputEvent& event) {
        assert(event.type == 2 && event.code == 0);
        *static_cast<int*>(ctx) += event.value;
    };
    unsigned commands = 0;
    hid::start_mouse(ps.aux, [&](uint8_t cmd) {
        assert(cmd == (commands == 0 ? 0xEA : 0xF4));
        ++commands;
        return cmd == 0xF4; // still enable reports if stream selection fails
    });
    assert(commands == 2 && !ps.aux.stream_ack && ps.aux.ack);

    hid::aux_byte(&ps, 0x21, 0, sink); // no sync bit
    hid::aux_byte(&ps, 0x21, 8, sink);
    hid::ps2_feed_mouse_byte(&ps.base, 8, sink);
    hid::ps2_feed_mouse_byte(&ps.base, 3, sink);
    hid::ps2_feed_mouse_byte(&ps.base, 0, sink);
    assert(!ps.aux.packets && x == 3);
    // The remaining movement bytes arrive during a keyboard LED command.
    const uint8_t replies[][2] = {{0x21, 2}, {0x21, 0}, {0x01, 0xFA}};
    unsigned index = 0;
    assert(hid::wait_ack(0, &ps, &sink, [&](uint8_t& st, uint8_t& data) {
        if (index == 3) return false;
        st = replies[index][0];
        data = replies[index++][1];
        return true;
    }));
    assert(ps.aux.packets == 1 && x == 5 && ps.aux.moves == 1);
    assert(ps.aux.bytes == 4 && ps.aux.unsynced == 1);

    hid::aux_byte(&ps, 0x21, 8, sink);
    hid::aux_byte(&ps, 0xA1, 1, sink); // parity error discards partial packet
    hid::aux_byte(&ps, 0x21, 8, sink);
    hid::aux_byte(&ps, 0x21, 0, sink);
    hid::aux_byte(&ps, 0x21, 0, sink);
    assert(ps.aux.errors == 1 && ps.aux.bytes == 9);
    assert(ps.aux.packets == 2 && ps.aux.moves == 1 && x == 5);
}
