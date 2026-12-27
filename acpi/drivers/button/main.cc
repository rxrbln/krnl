// Handle firmware power, brightness and volume button events
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/modinfo.h"
#include "acpi/client/client.h"
#include "acpi/client/brightness.h"
#include "user/common/brightness.h"

KRNL_MOD_NAME("acpi-button-drv");
KRNL_MOD_ROLE("button");
KRNL_MOD_CAPS("server,super");
KRNL_MOD_AUTO(1);
KRNL_MATCH_ACPI("*");

namespace {

constexpr uint32_t kPressed = 0x80;

bool starts(const char* p, const char* end, const char* s) {
    while (*s && p < end && *p == *s) ++p, ++s;
    return !*s && p < end && *p == ' ';
}

uint32_t value(const char* p, const char* end) {
    uint32_t v = 0;
    while (p < end && *p != ' ') ++p;
    if (end - p < 4 || p[1] != '0' || p[2] != 'x') return 0;
    for (p += 3; p < end; ++p) v = v << 4 | static_cast<uint32_t>(*p <= '9' ? *p - '0' : *p - 'a' + 10);
    return v;
}

// The notification codes are device-specific. Only act on video
// outputs advertising brightness levels, and use the running GPU's
// percentage rather than assuming firmware levels are percentages.
void brightness(abi::IoRing& ring, const char* p, const char* end, int direction) {
    const char* space = p;
    while (space < end && *space != ' ') ++space;
    if (p == space || *p != '\\' || space == end) return;
    usr::Vec<char> path;
    if (!path.append(p, space - p) || !path.push(0)) return;
    acpi::Client client(ring);
    acpi::Brightness levels;
    if (client.eval(path.data(), "_BCL") || !levels.load(client.reply())) return;
    usr::step_brightness(ring, direction);
}

void write_power(abi::IoRing& ring, const char* cmd, size_t len) {
    const int32_t fd = usr::p9_open(ring, "/dev/power", abi::kOpenWrite);
    if (fd < 0) return;
    const abi::Sqe wr = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd),
                                      reinterpret_cast<uintptr_t>(cmd), static_cast<uint32_t>(len), 0, 1);
    (void)usr::call_service(ring, wr);
    (void)usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 1));
}

bool lid_closed(abi::IoRing& ring, const char* path) {
    acpi::Client client(ring);
    uint64_t state = 1;
    return client.eval_int(path, "_LID", &state) && state == 0;
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);
    usr::Vec<char> buttons;       // power button paths, each with a 0
    usr::Vec<char> sleep_buttons; // sleep button paths, each with a 0
    usr::Vec<char> lids;          // lid switch paths (PNP0C0D), each with a 0
    {
        acpi::Client acpi(ring);
        acpi.each("PNP0C0C", [&](const char* path) { buttons.append(path, usr::cstr_len(path) + 1); });
        acpi.each("PNP0C0E", [&](const char* path) { sleep_buttons.append(path, usr::cstr_len(path) + 1); });
        acpi.each("PNP0C0D", [&](const char* path) { lids.append(path, usr::cstr_len(path) + 1); });
    }
    const int32_t events = usr::p9_open(ring, "/dev/acpi/event", abi::kOpenRead);
    if (events < 0) usr::exit(ring, 1);
    usr::SharedPage page(ring);
    for (;;) {
        const int32_t n = page.read(events, 0);
        if (n <= 0) usr::exit(ring, 1);
        for (const char *p = page.data(), *const stop = p + n; p < stop;) {
            const char* end = p;
            while (end < stop && *end != '\n') ++end;
            const int direction = acpi::brightness_direction(false, value(p, end));
            if (direction) brightness(ring, p, end, direction);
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
                write_power(ring, "poweroff", 8);
            }
            bool sleep = starts(p, end, "button/sleep");
            for (const char* q = sleep_buttons.begin(); q < sleep_buttons.end(); q += usr::cstr_len(q) + 1) sleep |= starts(p, end, q);
            if (sleep && value(p, end) == kPressed) {
                write_power(ring, "suspend", 7);
            }
            if (value(p, end) == kPressed) {
                for (const char* q = lids.begin(); q < lids.end(); q += usr::cstr_len(q) + 1) {
                    if (starts(p, end, q) && lid_closed(ring, q)) {
                        write_power(ring, "suspend", 7);
                        break;
                    }
                }
            }
            p = end + 1;
        }
    }
}
