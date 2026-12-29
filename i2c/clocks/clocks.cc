// Battery-backed clock chips on I2C buses, from their data sheets and the errata of the MCP794xx family (DS80000604F)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "clocks/clocks.h"

#include "abi/calendar.h"
#include "common/ring_client.h"

namespace i2c {

namespace {

// All of them count in BCD: seconds, minutes, hours, weekday, date, month, year of the century.
enum : uint8_t { kSec, kMin, kHour, kWeekday, kDate, kMonth, kYear, kTimeRegs };

// Bit 7 of the seconds stops the oscillator, of the MCP7940N it lets it run.
constexpr uint8_t kSecRun = 0x80;
constexpr uint8_t kHour12 = 0x40, kHourPm = 0x20; // not on the M41T81S, which has the century there

constexpr uint8_t kDsControl = 0x07, kDsStopped = 0x20; // DS1338: the oscillator has stood still

constexpr uint8_t kStTime = 0x01; // the hundredths come first
constexpr uint8_t kStAlarmHour = 0x0C, kStHalt = 0x40; // set at each loss of power: the registers keep that time
constexpr uint8_t kStFlags = 0x0F, kStStopped = 0x04;
constexpr uint32_t kStUpdateMs = 20;   // the registers follow the clock, which counts hundredths
constexpr uint32_t kStStartMs = 5000;  // the oscillator has to run for 4 s before kStStopped can be cleared

constexpr uint8_t kMcRunning = 0x20, kMcBattery = 0x08; // beside the weekday
constexpr uint32_t kMcStopMs = 20; // the data sheet has 1 ms as the least

struct Model {
    ClockModel model;
    const char* name;
    uint8_t time; // register of the seconds
};
constexpr Model kModels[] = {
    {ClockModel::kDs1307, "ds1307", 0},
    {ClockModel::kM41t81s, "m41t81s", kStTime},
    {ClockModel::kMcp7940n, "mcp7940n", 0},
};

const Model& model_of(const ClockChip& c) {
    for (const Model& m : kModels) if (m.model == c.model) return m;
    return kModels[0];
}

int32_t get(const ClockChip& c, uint8_t reg) { return smbus_read_byte_data(*c.ad, c.addr, reg); }
int32_t put(const ClockChip& c, uint8_t reg, int32_t v) { return smbus_write_byte_data(*c.ad, c.addr, reg, static_cast<uint8_t>(v)); }

// Lets the time registers of the M41T81S follow its clock again after a loss of power.
int32_t release(const ClockChip& c) {
    const int32_t alarm = get(c, kStAlarmHour);
    if (alarm < 0 || (alarm & kStHalt) == 0) return alarm;
    const int32_t r = put(c, kStAlarmHour, alarm & ~kStHalt);
    msleep(c.ring, kStUpdateMs);
    return r;
}

// The chip has kept time since it was set.
bool valid(const ClockChip& c, const uint8_t* r) {
    if (((r[kSec] & kSecRun) != 0) != (c.model == ClockModel::kMcp7940n)) return false;
    int32_t flags = 0;
    switch (c.model) {
    case ClockModel::kDs1307: flags = get(c, kDsControl); return flags >= 0 && (flags & kDsStopped) == 0;
    case ClockModel::kM41t81s: flags = get(c, kStFlags); return flags >= 0 && (flags & kStStopped) == 0;
    case ClockModel::kMcp7940n: return (r[kWeekday] & kMcRunning) != 0;
    case ClockModel::kNone: break;
    }
    return false;
}

// Stopped while the time is written: the rest of the MCP7940N would count on between two registers.
int32_t set_mcp7940n(const ClockChip& c, const uint8_t* r) {
    int32_t s = put(c, kSec, 0);
    for (uint32_t ms = 0; s >= 0 && ms < kMcStopMs; ++ms) {
        s = get(c, kWeekday);
        if (s >= 0 && (s & kMcRunning) == 0) break;
        msleep(c.ring, 1);
    }
    if (s >= 0) s = smbus_write_i2c_block(*c.ad, c.addr, kMin, r + kMin, kTimeRegs - kMin);
    if (s >= 0) s = put(c, kDate, r[kDate]); // errata: month and year can change it
    const int32_t start = put(c, kSec, r[kSec] | kSecRun); // also after an error
    return s < 0 ? s : start;
}

} // namespace

ClockModel clock_model(const char* name, size_t len) {
    for (const Model& m : kModels) {
        if (usr::cstr_len(m.name) == len && __builtin_memcmp(m.name, name, len) == 0) return m.model;
    }
    return ClockModel::kNone;
}

const char* clock_name(ClockModel model) { return model_of({nullptr, 0, model, nullptr}).name; }

uint64_t clock_read(const ClockChip& c) {
    uint8_t r[kTimeRegs];
    if (c.model == ClockModel::kM41t81s && release(c) < 0) return 0;
    if (smbus_read_i2c_block(*c.ad, c.addr, model_of(c).time, r, kTimeRegs) != kTimeRegs || !valid(c, r)) return 0;
    const auto num = [](uint32_t v) { return abi::bcd_to_bin(static_cast<uint8_t>(v)); };
    uint32_t hour = num(r[kHour] & 0x3Fu);
    if (c.model != ClockModel::kM41t81s && (r[kHour] & kHour12) != 0)
        hour = num(r[kHour] & 0x1Fu) % 12u + ((r[kHour] & kHourPm) != 0 ? 12u : 0u);
    const uint32_t sec = num(r[kSec] & 0x7Fu), min = num(r[kMin] & 0x7Fu);
    if (hour > 23u || min > 59u || sec > 59u) return 0;
    return abi::civil_to_unix(2000u + num(r[kYear]), num(r[kMonth] & 0x1Fu), num(r[kDate] & 0x3Fu), hour, min, sec);
}

int32_t clock_set(const ClockChip& c, uint64_t secs) {
    const abi::CivilTime t = abi::unix_to_civil(secs);
    if (t.year < 2000u || t.year > 2099u) return abi::kErrInval;
    const auto bcd = [](uint32_t v) { return abi::bin_to_bcd(static_cast<uint8_t>(v)); };
    // Before the seconds stand the hundredths of the M41T81S, which can only be written as 0.
    uint8_t all[1 + kTimeRegs] = {0, bcd(t.sec), bcd(t.min), bcd(t.hour), bcd(t.weekday + 1u), bcd(t.day), bcd(t.month), bcd(t.year - 2000u)};
    uint8_t* const r = all + 1;
    int32_t s = abi::kErrInval;
    switch (c.model) {
    case ClockModel::kDs1307:
        s = smbus_write_i2c_block(*c.ad, c.addr, 0, r, kTimeRegs);
        if (s >= 0) s = get(c, kDsControl);
        if (s >= 0 && (s & kDsStopped) != 0) s = put(c, kDsControl, s & ~kDsStopped);
        return s < 0 ? s : 0;
    case ClockModel::kM41t81s: {
        const int32_t flags = get(c, kStFlags);
        s = flags < 0 ? flags : release(c);
        if (s >= 0 && (flags & kStStopped) != 0) s = put(c, kStTime, kSecRun); // stopped and started again
        if (s >= 0) s = smbus_write_i2c_block(*c.ad, c.addr, 0, all, sizeof(all));
        return s < 0 ? s : (flags & kStStopped) != 0 ? static_cast<int32_t>(kStStartMs) : 0;
    }
    case ClockModel::kMcp7940n:
        r[kWeekday] |= kMcBattery;
        s = set_mcp7940n(c, r);
        return s < 0 ? s : 0;
    case ClockModel::kNone: break;
    }
    return s;
}

bool clock_confirm(const ClockChip& c) {
    int32_t flags = get(c, kStFlags);
    if (flags >= 0 && put(c, kStFlags, flags & ~kStStopped) >= 0) flags = get(c, kStFlags);
    return flags >= 0 && (flags & kStStopped) == 0;
}

} // namespace i2c
