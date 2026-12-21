// Handle firmware power and volume button events
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "acpi/client/client.h"

namespace {

constexpr uint32_t kPressed = 0x80;

bool starts(const char* p, const char* end, const char* s) {
    while (*s && p < end && *p == *s) ++p, ++s;
    return !*s && p < end && *p == ' ';
}

uint32_t value(const char* p, const char* end) {
    uint32_t v = 0;
    while (p < end && *p != ' ') ++p;
    for (p += 3; p < end; ++p) v = v << 4 | static_cast<uint32_t>(*p <= '9' ? *p - '0' : *p - 'a' + 10);
    return v;
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);
    usr::Vec<char> buttons; // their paths, each with a 0
    {
        acpi::Client acpi(ring);
        acpi.each("PNP0C0C", [&](const char* path) { buttons.append(path, usr::cstr_len(path) + 1); });
    }
    const int32_t events = usr::p9_open(ring, "/acpi/event", abi::kOpenRead);
    if (events < 0) usr::exit(ring, 1);
    usr::SharedPage page(ring);
    for (;;) {
        const int32_t n = page.read(events, 0);
        if (n <= 0) usr::exit(ring, 1);
        for (const char *p = page.data(), *const stop = p + n; p < stop;) {
            const char* end = p;
            while (end < stop && *end != '\n') ++end;
            const char* key = starts(p, end, "button/mute") ? "toggle" :
                              starts(p, end, "button/voldown") ? "quieter" :
                              starts(p, end, "button/volup") ? "louder" : nullptr;
            if (key && value(p, end) == kPressed) {
                const int32_t fd = usr::p9_open(ring, "/dev/snd/controlC0", abi::kOpenWrite);
                if (fd >= 0) {
                    (void)usr::write(ring, fd, key, usr::cstr_len(key));
                    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 1));
                }
            }
            bool power = starts(p, end, "button/power");
            for (const char* q = buttons.begin(); q < buttons.end(); q += usr::cstr_len(q) + 1) power |= starts(p, end, q);
            if (power && value(p, end) == kPressed) {
                const int32_t fd = usr::p9_open(ring, "/dev/power", abi::kOpenWrite);
                if (fd >= 0) (void)usr::write(ring, fd, "poweroff", 8);
            }
            p = end + 1;
        }
    }
}
