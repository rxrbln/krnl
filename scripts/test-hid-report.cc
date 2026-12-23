// Host test of the HID report parser and event decoder
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Without arguments: checks built-in descriptors. With a file of hex descriptors, one per line: parses each of them,
// every truncation and random changes of them, and feeds random reports (build with -fsanitize=address,undefined).

#include "core/hid_input.h"
#include "drivers/gameport/probe.h"
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <vector>

void* usr::malloc(size_t n) { return n > (1u << 28) ? nullptr : ::malloc(n); }
void  usr::free(void* p) { ::free(p); }

namespace {

using Bytes = std::vector<uint8_t>;
int g_failed = 0;

struct Log {
    std::string text;
    hid::EventSink sink{push, push, this};

    static void push(void* ctx, const abi::InputEvent& ev) {
        static constexpr const char* kNames[] = {"sync", "key", "rel", "btn", "abs"};
        std::ostringstream o;
        o << kNames[ev.type] << ev.code << "=" << ev.value;
        if (ev.ascii) o << "'" << static_cast<char>(ev.ascii) << "'";
        if (ev.mods) o << "m" << int(ev.mods);
        static_cast<Log*>(ctx)->text += (static_cast<Log*>(ctx)->text.empty() ? "" : " ") + o.str();
    }
};

void expect(const char* what, const std::string& got, const std::string& want) {
    const bool ok = got == want;
    g_failed += !ok;
    std::cout << (ok ? "ok   " : "FAIL ") << what << (ok ? "" : ": got \"" + got + "\", want \"" + want + "\"") << "\n";
}

void gameport() {
    const auto probe = [](const Bytes& samples) {
        size_t i = 0;
        return hid::gameport_discharge([&] { return i < samples.size() ? samples[i++] : samples.back(); }) ? "yes" : "no";
    };
    expect("gameport stuck low", probe({0x00}), "no");
    expect("gameport floating", probe({0xff}), "no");
    expect("gameport static axes", probe({0xf3}), "no");
    expect("gameport buttons only", probe({0xff, 0x0f}), "no");
    expect("gameport single axis", probe({0xf8, 0xf8, 0xf0}), "yes");
    expect("gameport partial discharge", probe({0xff, 0xff, 0xfd}), "yes");
}

struct Device {
    hid::Input in;
    bool ok;
    explicit Device(const Bytes& d) : ok(in.init(d.data(), d.size())) {}
    std::string send(const Bytes& r) {
        Log l;
        in.report(r.data(), r.size(), l.sink);
        return l.text;
    }
    std::string release() {
        Log l;
        in.release(l.sink);
        return l.text;
    }
};

const Bytes kKeyboard = {0x05, 1, 0x09, 6, 0xA1, 1, 0x05, 7, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0, 0x25, 1, 0x75, 1, 0x95, 8, 0x81, 2, 0x95, 1,
                         0x75, 8, 0x81, 1, 0x95, 5, 0x75, 1, 0x05, 8, 0x19, 1, 0x29, 5, 0x91, 2, 0x95, 1, 0x75, 3, 0x91, 1, 0x95, 6, 0x75, 8,
                         0x15, 0, 0x25, 0x65, 0x05, 7, 0x19, 0, 0x29, 0x65, 0x81, 0, 0xC0};

void keyboard() {
    Device d(kKeyboard);
    expect("keyboard found", d.ok && d.in.keyboard() && !d.in.pointer() ? "yes" : "no", "yes");
    expect("a", d.send({0, 0, 4, 0, 0, 0, 0, 0}), "key30=1'a'");
    expect("a held, shift+b", d.send({2, 0, 4, 5, 0, 0, 0, 0}), "key42=1m1 key48=1'B'm1");
    expect("rollover keeps all", d.send({2, 0, 1, 1, 1, 1, 1, 1}), "");
    expect("order in the array does not matter", d.send({2, 0, 5, 4, 0, 0, 0, 0}), "");
    expect("a up", d.send({2, 0, 5, 0, 0, 0, 0, 0}), "key30=0'A'm1");
    expect("device gone", d.release(), "key42=0 key48=0'b'");
    expect("caps lock", d.send({0, 0, 0x39, 4, 0, 0, 0, 0}), "key58=1 key30=1'A'");
    expect("short report", d.send({0, 0, 0x39}), "");
    expect("empty", d.send({}), "");
}

void nkro() {
    // Report 1: bitmap of the usages 4..0x73, report 2: one consumer key, report 3: system keys
    Device d({0x05, 1, 0x09, 6, 0xA1, 1, 0x85, 1, 0x05, 7, 0x19, 0xE0, 0x29, 0xE7, 0x15, 0, 0x25, 1, 0x75, 1, 0x95, 8, 0x81, 2, 0x19, 4,
              0x29, 0x73, 0x95, 0x70, 0x81, 2, 0xC0, 0x05, 0x0C, 0x09, 1, 0xA1, 1, 0x85, 2, 0x15, 0, 0x26, 0xFF, 3, 0x19, 0, 0x2A, 0xFF, 3,
              0x75, 16, 0x95, 1, 0x81, 0, 0xC0, 0x05, 1, 0x09, 0x80, 0xA1, 1, 0x85, 3, 0x19, 0x81, 0x29, 0x83, 0x25, 1, 0x75, 1, 0x95, 3,
              0x81, 2, 0x95, 5, 0x81, 1, 0xC0});
    Bytes r(16);
    r[0] = 1;
    r[2] = 0x81, r[15] = 0x80;
    expect("bitmap a h F24", d.send(r), "key30=1'a' key35=1'h' key194=1");
    expect("volume up", d.send({2, 0xE9, 0}), "key115=1");
    expect("volume down next", d.send({2, 0xEA, 0}), "key115=0 key114=1");
    expect("volume released", d.send({2, 0, 0}), "key114=0");
    expect("sleep", d.send({3, 2}), "key142=1");
    expect("unknown report", d.send({9, 1, 2, 3}), "");
    expect("lengths", std::to_string(d.in.map().report_bytes(1)) + " " + std::to_string(d.in.map().report_bytes(2)) + " " +
                      std::to_string(d.in.map().report_bytes(3)) + " " + std::to_string(d.in.map().report_bytes(4)), "16 3 2 0");
}

void mouse() {
    // 5 buttons, 12-bit axes, wheel and tilt; the usages of X and Y come before their page
    Device d({0x05, 1, 0x09, 2, 0xA1, 1, 0x09, 1, 0xA1, 0, 0x05, 9, 0x19, 1, 0x29, 5, 0x15, 0, 0x25, 1, 0x75, 1, 0x95, 5, 0x81, 2, 0x95, 3,
              0x81, 1, 0x09, 0x30, 0x09, 0x31, 0x05, 1, 0x16, 1, 0xF8, 0x26, 0xFF, 7, 0x75, 12, 0x95, 2, 0x81, 6, 0x09, 0x38, 0x15, 0x81,
              0x25, 0x7F, 0x75, 8, 0x95, 1, 0x81, 6, 0x05, 0x0C, 0x0A, 0x38, 2, 0x81, 6, 0xC0, 0xC0});
    expect("mouse found", d.ok && d.in.pointer() && !d.in.keyboard() ? "yes" : "no", "yes");
    expect("12-bit motion", d.send({1, 0xFE, 0x0F, 0x80, 0, 0}), "rel0=-2 rel1=-2048 btn0=1");
    expect("wheel, tilt, side button", d.send({0x11, 0, 0, 0, 0xFF, 1}), "rel2=-1 rel3=1 btn4=1");
    expect("mouse gone", d.release(), "btn0=0 btn4=0");
}

void tablet() {
    Device d({0x05, 1, 0x09, 2, 0xA1, 1, 0x09, 1, 0xA1, 0, 0x05, 9, 0x19, 1, 0x29, 3, 0x15, 0, 0x25, 1, 0x95, 3, 0x75, 1, 0x81, 2, 0x95, 1,
              0x75, 5, 0x81, 1, 0x05, 1, 0x09, 0x30, 0x09, 0x31, 0x15, 0, 0x26, 0xFF, 0x7F, 0x35, 0, 0x46, 0xFF, 0x7F, 0x75, 0x10, 0x95, 2,
              0x81, 2, 0xC0, 0xC0});
    expect("click after motion", d.send({1, 0xFF, 0x7F, 0, 0}), "abs0=65535 abs1=0 btn0=1");
    expect("same place", d.send({0, 0xFF, 0x7F, 0, 0}), "btn0=0");
    expect("out of range", d.send({0, 0xFF, 0xFF, 0, 0x40}), "abs1=32768");
}

void touch() {
    // Two fingers per report, contact count at the end
    Bytes b = {0x05, 0x0D, 0x09, 4, 0xA1, 1, 0x85, 1};
    for (int i = 0; i < 2; ++i) {
        const Bytes f = {0x05, 0x0D, 0x09, 0x22, 0xA1, 2, 0x09, 0x42, 0x15, 0, 0x25, 1, 0x75, 1, 0x95, 1, 0x81, 2, 0x95, 7, 0x81, 3, 0x09, 0x51,
                         0x25, 0x7F, 0x75, 8, 0x95, 1, 0x81, 2, 0x05, 1, 0x26, 0xE8, 3, 0x75, 16, 0x09, 0x30, 0x81, 2, 0x09, 0x31, 0x81, 2, 0xC0};
        b.insert(b.end(), f.begin(), f.end());
    }
    const Bytes end = {0x05, 0x0D, 0x09, 0x54, 0x25, 0x7F, 0x75, 8, 0x81, 2, 0xC0};
    b.insert(b.end(), end.begin(), end.end());
    Device d(b);
    auto finger = [](bool tip, uint8_t id, uint16_t x, uint16_t y) {
        return Bytes{tip, id, uint8_t(x), uint8_t(x >> 8), uint8_t(y), uint8_t(y >> 8)};
    };
    auto two = [&](const Bytes& p, const Bytes& q, uint8_t n) {
        Bytes r{1};
        r.insert(r.end(), p.begin(), p.end());
        r.insert(r.end(), q.begin(), q.end());
        r.push_back(n);
        return d.send(r);
    };
    const Bytes none = finger(false, 0, 0, 0);
    expect("touch", two(finger(true, 0, 1000, 500), none, 1), "abs0=65535 abs1=32767 btn0=1");
    expect("second finger", two(finger(true, 0, 1000, 0), finger(true, 1, 5, 5), 2), "abs1=0");
    expect("three fingers, first report", two(finger(true, 2, 9, 9), finger(true, 1, 5, 5), 3), "");
    expect("three fingers, second report", two(finger(true, 0, 0, 0), none, 0), "abs0=0");
    expect("first finger lifts", two(finger(false, 0, 0, 0), finger(true, 1, 5, 5), 2), "btn0=0");
    expect("the other stays quiet", two(finger(true, 1, 500, 500), none, 1), "");
    expect("all lifted", two(finger(false, 1, 500, 500), none, 1), "");
    expect("next touch", two(finger(true, 5, 500, 0), none, 1), "abs0=32767 btn0=1");
    expect("finger vanishes", two(finger(true, 6, 0, 0), none, 1), "btn0=0");
}

void hybrid_touchpad() {
    // One contact per packet, with scan time and contact count as on the ALPS 044e:120a.
    Device d({0x05, 0x0D, 0x09, 5, 0xA1, 1, 0x85, 8, 0x09, 0x22, 0xA1, 2,
              0x15, 0, 0x25, 1, 0x09, 0x47, 0x09, 0x42, 0x95, 2, 0x75, 1, 0x81, 2,
              0x95, 1, 0x75, 3, 0x25, 5, 0x09, 0x51, 0x81, 2, 0x81, 3,
              0x05, 1, 0x26, 0xE8, 3, 0x75, 16, 0x09, 0x30, 0x81, 2, 0x09, 0x31, 0x81, 2, 0xC0,
              0x05, 0x0D, 0x09, 0x56, 0x81, 2, 0x09, 0x54, 0x25, 5, 0x75, 8, 0x81, 2, 0xC0});
    auto finger = [&](uint8_t flags, uint8_t y, uint8_t scan, uint8_t count) {
        return d.send({8, flags, 100, 0, y, 0, scan, 0, count});
    };
    expect("hybrid first finger", finger(3, 200, 1, 2), "");
    expect("hybrid second finger", finger(7, 200, 1, 0), "");
    expect("missing first packet is not a tap", finger(7, 180, 2, 0), "");
    expect("incomplete frame", finger(3, 200, 3, 2), "");
    expect("different scans stay separate", finger(7, 30, 4, 0), "");
    expect("resume scrolling", finger(3, 120, 5, 2), "");
    expect("one vertical tick", finger(7, 120, 5, 0), "rel2=1");
    expect("lift after scroll", finger(0, 0, 6, 0), "");
    expect("tap begins", finger(3, 100, 7, 2), "");
    expect("tap second finger", finger(7, 100, 7, 0), "");
    expect("two-finger tap", finger(0, 0, 8, 0), "btn1=1 btn1=0");
}

void pen() {
    Device d({0x05, 0x0D, 0x09, 2, 0xA1, 1, 0x09, 0x20, 0xA1, 0, 0x09, 0x42, 0x09, 0x44, 0x09, 0x32, 0x15, 0, 0x25, 1, 0x75, 1, 0x95, 3, 0x81, 2,
              0x95, 5, 0x81, 3, 0x05, 1, 0x09, 0x30, 0x09, 0x31, 0x25, 100, 0x75, 8, 0x95, 2, 0x81, 2, 0xC0, 0xC0});
    expect("pen hovers", d.send({4, 100, 0}), "abs0=65535 abs1=0");
    expect("pen touches", d.send({5, 0, 0}), "abs0=0 btn0=1");
    expect("barrel button", d.send({7, 0, 0}), "btn1=1");
    expect("pen leaves", d.send({0, 0, 0}), "btn0=0 btn1=0");
}

void ignored() {
    expect("gamepad makes no mouse", Device({0x05, 1, 0x09, 5, 0xA1, 1, 0x09, 0x30, 0x09, 0x31, 0x15, 0, 0x26, 0xFF, 0, 0x75, 8, 0x95, 2, 0x81, 2,
                                             0x05, 9, 0x19, 1, 0x29, 8, 0x25, 1, 0x75, 1, 0x95, 8, 0x81, 2, 0xC0}).ok ? "events" : "none", "none");
    expect("unbalanced end", Device({0xC0}).ok ? "ok" : "refused", "refused");
    expect("unbalanced pop", Device({0xB4}).ok ? "ok" : "refused", "refused");
    expect("report ID 0", Device({0x85, 0}).ok ? "ok" : "refused", "refused");
    expect("huge count", Device({0x05, 7, 0xA1, 1, 0x19, 0, 0x29, 9, 0x75, 8, 0x97, 0xFF, 0xFF, 0xFF, 0xFF, 0x81, 2, 0xC0}).ok ? "ok" : "refused", "refused");
}

Bytes parse_hex(const std::string& line) {
    std::istringstream in(line);
    Bytes b;
    unsigned v = 0;
    while (in >> std::hex >> v) b.push_back(static_cast<uint8_t>(v));
    return b;
}

void feed(std::mt19937& rng, const Bytes& desc) {
    // Exactly sized copies let the address sanitizer see every read past the end.
    auto d = std::make_unique<uint8_t[]>(desc.size() + 1);
    std::copy(desc.begin(), desc.end(), d.get() + 1);
    hid::Input in;
    if (!in.init(d.get() + 1, desc.size())) return;
    Log log;
    for (const hid::ReportLen& r : in.map().reports) {
        for (int k = 0; k < 4; ++k) {
            const size_t full = in.map().report_bytes(r.id), len = k == 3 ? rng() % (full + 1) : full;
            std::vector<uint8_t> buf(len);
            for (uint8_t& x : buf) x = static_cast<uint8_t>(rng() & rng());
            if (in.map().numbered && len) buf[0] = r.id;
            buf.shrink_to_fit();
            in.report(buf.data(), buf.size(), log.sink);
        }
    }
    in.release(log.sink);
}

int corpus(const char* path) {
    std::ifstream f(path);
    std::mt19937 rng(1);
    int n = 0, usable = 0, malformed = 0;
    for (std::string line; std::getline(f, line);) {
        const Bytes b = parse_hex(line);
        if (b.empty()) continue;
        ++n;
        hid::Input in;
        const bool ok = in.init(b.data(), b.size());
        usable += ok;
        hid::ReportMap m;
        const bool parsed = m.parse(b.data(), b.size());
        malformed += !parsed;
        std::printf("%3d: %4zu bytes %s%s%s, %zu reports, %zu fields, app %08x\n", n, b.size(), !parsed ? "MALFORMED" : ok ? "" : "nothing",
                    in.keyboard() ? " keyboard" : "", in.pointer() ? " pointer" : "", m.reports.size(), m.fields.size(),
                    m.collections.empty() ? 0u : m.collections[0].usage);
        for (size_t cut = 0; cut <= b.size(); ++cut) feed(rng, Bytes(b.begin(), b.begin() + static_cast<long>(cut)));
        for (int k = 0; k < 400; ++k) {
            Bytes c = b;
            for (unsigned i = 0, e = 1 + rng() % 4; i < e; ++i) c[rng() % c.size()] = static_cast<uint8_t>(rng());
            feed(rng, c);
        }
    }
    std::printf("%d descriptors, %d with events, %d malformed\n", n, usable, malformed);
    return n ? 0 : 1;
}

} // namespace

int main(int argc, char** argv) {
    if (argc > 1) return corpus(argv[1]);
    keyboard();
    nkro();
    mouse();
    tablet();
    touch();
    hybrid_touchpad();
    pen();
    ignored();
    gameport();
    std::cout << (g_failed ? "FAILED" : "PASS") << "\n";
    return g_failed ? 1 : 0;
}
