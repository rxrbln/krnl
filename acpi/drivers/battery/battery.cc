// State of a battery, from the ACPI methods _BIF, _BIX and _BST or the registers of a Smart Battery
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "acpi/drivers/battery/battery.h"
#include "user/common/ring_client.h"

namespace battery {

namespace {

// value * mul / div, rounded; kUnknown if one of them is or the result does not fit
uint32_t scale(uint32_t v, uint32_t mul, uint32_t div) {
    if (v == kUnknown || mul == kUnknown || div == kUnknown || !div) return kUnknown;
    const uint64_t r = (static_cast<uint64_t>(v) * mul + div / 2) / div;
    return r < kUnknown ? static_cast<uint32_t>(r) : kUnknown;
}

uint32_t pow10(uint32_t n) {
    uint32_t v = 1;
    while (n-- && v < 1'000'000'000) v *= 10;
    return v;
}

bool next_num(acpi::Reader& r, uint32_t& v) {
    uint64_t n = 0;
    if (!r.next_int(n)) return false;
    v = static_cast<uint32_t>(n);
    return true;
}

// Firmware returns strings, buffers with a 0 or, for an empty text, anything else.
bool next_text(acpi::Reader& r, Text& out) {
    acpi::Reader::Item i;
    out.clear();
    if (!r.next(i) || !r.skip(i)) return false;
    if (i.type == abi::kAcpiString || i.type == abi::kAcpiBuffer) out.append(reinterpret_cast<const char*>(i.data), i.len);
    return true;
}

void put(Text& t, const char* s) { t.append(s, usr::cstr_len(s)); }

void put(Text& t, const char* key, uint32_t v, const char* unit) {
    if (v == kUnknown) return;
    char b[16];
    put(t, key), t.append(b, usr::append_uint(b, 0, v)), put(t, unit);
}

void put(Text& t, const char* key, const Text& v) {
    size_t from = 0, to = 0;
    while (to < v.size() && v[to]) ++to;
    while (from < to && v[from] <= ' ') ++from;
    while (to > from && v[to - 1] <= ' ') --to;
    if (from == to) return;
    put(t, key), t.push('"');
    for (; from < to; ++from) t.push(v[from] >= ' ' && v[from] < 127 && v[from] != '"' ? v[from] : '?');
    t.push('"');
}

} // namespace

bool parse_info(acpi::Reader r, bool extended, Info& out) {
    acpi::Reader::Item p;
    uint32_t unit = 0, skip = 0;
    if (!r.next(p) || p.type != abi::kAcpiPackage || p.len < (extended ? 20u : 13u)) return false;
    if (extended && !next_num(r, skip)) return false; // revision
    if (!next_num(r, unit) || !next_num(r, out.design) || !next_num(r, out.full) || !next_num(r, skip) || !next_num(r, out.design_mv)) return false;
    if (!next_num(r, skip) || !next_num(r, skip)) return false; // warning and low level
    out.cycles = kUnknown;
    if (extended && !next_num(r, out.cycles)) return false;
    for (uint32_t i = 0; i < (extended ? 7u : 2u); ++i) if (!next_num(r, skip)) return false;
    out.amps = unit == 1;
    return next_text(r, out.model) && next_text(r, out.serial) && next_text(r, out.type) && next_text(r, out.maker);
}

bool parse_status(acpi::Reader r, Status& out) {
    acpi::Reader::Item p;
    uint32_t state = 0;
    if (!r.next(p) || p.type != abi::kAcpiPackage || p.len < 4) return false;
    if (!next_num(r, state) || !next_num(r, out.rate) || !next_num(r, out.remain) || !next_num(r, out.mv)) return false;
    out.discharging = state & 1, out.charging = (state & 3) == 2, out.critical = state & 4;
    return true;
}

void from_smart(const SmartWords& w, Info& info, Status& status) {
    const uint32_t volts = pow10(w.spec >> 8 & 15), amps = pow10(w.spec >> 12 & 15);
    const auto current = static_cast<int16_t>(w.current);
    const uint32_t ma = scale(static_cast<uint32_t>(current < 0 ? -current : current), amps, 1);
    info.amps = !(w.mode & 0x8000); // else in 10 mWh
    const uint32_t unit = info.amps ? 1 : 10;
    info.design = scale(w.design, amps, 1), info.design = scale(info.design, unit, 1);
    info.full = scale(w.full, amps, 1), info.full = scale(info.full, unit, 1);
    info.design_mv = scale(w.design_mv, volts, 1);
    info.cycles = w.cycles == 0xFFFF ? kUnknown : w.cycles;
    status.remain = scale(w.remain, amps, 1), status.remain = scale(status.remain, unit, 1);
    status.mv = scale(w.mv, volts, 1);
    status.rate = info.amps ? ma : scale(ma, status.mv, 1000);
    status.tenth_k = w.tenth_k;
    // Full batteries may have the discharge bit set, so the current decides.
    status.charging = current > 0, status.discharging = current < 0;
    status.critical = w.status & 0x0810; // terminate discharge alarm, fully discharged
}

uint32_t percent(const Info& i, const Status& s) {
    const uint32_t p = scale(s.remain, 100, i.full && i.full != kUnknown ? i.full : i.design);
    return p == kUnknown || p < 100 ? p : 100;
}

uint32_t minutes(const Info& i, const Status& s) {
    if (s.discharging) return scale(s.remain, 60, s.rate);
    if (!s.charging || i.full == kUnknown || s.remain == kUnknown || s.remain > i.full) return kUnknown;
    return scale(i.full - s.remain, 60, s.rate);
}

const char* state(const Info& i, const Status& s) {
    if (s.charging) return "charging";
    if (s.discharging) return "discharging";
    const uint32_t p = percent(i, s);
    return p != kUnknown && p >= 99 ? "full" : "idle";
}

void format(Text& t, uint32_t index, const Info& i, const Status& s) {
    const char *const rate = i.amps ? "mA" : "mW", *const capacity = i.amps ? "mAh" : "mWh";
    put(t, "battery", index, "");
    put(t, " state="), put(t, state(i, s));
    if (s.critical) put(t, " critical=1");
    put(t, " percent=", percent(i, s), "");
    put(t, " minutes=", minutes(i, s), "");
    put(t, " rate=", s.rate, rate);
    put(t, " remain=", s.remain, capacity);
    put(t, " full=", i.full, capacity);
    put(t, " design=", i.design, capacity);
    put(t, " volt=", s.mv, "mV");
    put(t, " design_volt=", i.design_mv, "mV");
    put(t, " cycles=", i.cycles, "");
    if (s.tenth_k != kUnknown && s.tenth_k >= 2732) put(t, " temp=", (s.tenth_k - 2732 + 5) / 10, "C");
    put(t, " type=", i.type);
    put(t, " model=", i.model);
    put(t, " maker=", i.maker);
    put(t, " serial=", i.serial);
}

} // namespace battery
