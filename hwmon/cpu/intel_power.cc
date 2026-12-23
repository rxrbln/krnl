// Energy and idle state counters of Intel CPUs: which ones a model has and how they are read
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "cpu/intel_power.h"

namespace hwmon::intel_power {

namespace {

constexpr Counter kStatesC7[] = {{"c2", 0x60D}, {"c3", 0x3F8}, {"c6", 0x3F9}, {"c7", 0x3FA}, {}};
constexpr Counter kStatesC10[] = {{"c2", 0x60D}, {"c3", 0x3F8}, {"c6", 0x3F9}, {"c7", 0x3FA},
                                  {"c8", 0x630}, {"c9", 0x631}, {"c10", 0x632}, {}};
constexpr Counter kCoreStates[] = {{"c3", 0x3FC}, {"c6", 0x3FD}, {"c7", 0x3FE}, {}};
constexpr Counter kEnergy[] = {{"package", 0x611}, {"cores", 0x639}, {"graphics", 0x641}, {}};
constexpr Counter kEnergyDram[] = {{"package", 0x611}, {"cores", 0x639}, {"graphics", 0x641}, {"dram", 0x619}, {}};

constexpr Counter kNoReasons[] = {{}};
constexpr Counter kReasonsHsw[] = {{"cores", 0x690}, {"graphics", 0x6B0}, {"ring", 0x6B1}, {}};

// Bits 0 to 15 of a register, each with a copy that stays set (nullptr = not a reason).
constexpr const char* kReasonNames[16] = {"prochot", "thermal", nullptr, nullptr, "graphics", "utilization", "vr-thermal", nullptr,
                                          "current", "power", "pl1", "pl2", "turbo", "transitions"};
struct Event {
    const char* name;
    uint32_t bit; // the copy that stays set is the next one
};
constexpr Event kPackageEvents[] = {{"thermal", 0}, {"prochot", 2}, {"critical", 4}, {"power", 10}};

constexpr const char* kLimitsSnb[16] = {"c0", "c2", "c6n", "c6r", "c7", "c7s", nullptr, "unlimited"};
constexpr const char* kLimitsHsw[16] = {"c0", "c2", "c3", "c6", "c7", "c7s", "c8", "c9", "unlimited"};

constexpr PowerModel kModels[] = {
    {0x62A, kStatesC7, kCoreStates, kEnergy, kLimitsSnb, kNoReasons},       // Sandy Bridge
    {0x63A, kStatesC7, kCoreStates, kEnergy, kLimitsSnb, kNoReasons},       // Ivy Bridge
    {0x63C, kStatesC7, kCoreStates, kEnergyDram, kLimitsHsw, kReasonsHsw},  // Haswell
    {0x645, kStatesC10, kCoreStates, kEnergyDram, kLimitsHsw, kReasonsHsw}, // Haswell ULT
    {0x646, kStatesC7, kCoreStates, kEnergyDram, kLimitsHsw, kReasonsHsw},  // Haswell with Iris Pro
    {0x68E, kStatesC10, kCoreStates, kEnergy, kLimitsHsw, kNoReasons},     // Kaby Lake mobile
};

struct Out {
    Sink sink;
    void* ctx;

    Out& s(const char* t) {
        size_t n = 0;
        while (t[n]) ++n;
        sink(ctx, t, n);
        return *this;
    }
    Out& u(uint64_t v) {
        char b[20];
        size_t at = sizeof(b);
        do b[--at] = static_cast<char>('0' + v % 10u); while (v /= 10u);
        sink(ctx, b + at, sizeof(b) - at);
        return *this;
    }
    // " demote=c1,c3"
    void names(const char* key, bool c1, bool c3) {
        if (c1 || c3) s(key).s(c1 ? "c1" : "").s(c1 && c3 ? "," : "").s(c3 ? "c3" : "");
    }
    // " by_ring=pl1,current"
    void reasons(const char* kind, const char* part, uint64_t bits) {
        s(kind).s(part).s("=");
        bool any = false;
        for (uint32_t i = 0; i < 16; ++i)
            if (kReasonNames[i] && (bits >> i & 1u)) s(any ? "," : "").s(kReasonNames[i]), any = true;
        if (!any) s("none");
    }
    void events(const char* kind, uint64_t bits) {
        s(kind).s("package=");
        bool any = false;
        for (const Event& e : kPackageEvents)
            if (bits >> e.bit & 1u) s(any ? "," : "").s(e.name), any = true;
        if (!any) s("none");
    }
    // " pl1_mw=15000 pl1_us=28000000": 15 bits in units of 2^-n W, a switch, and 2^Y * (1 + Z / 4) units of time
    void power_limit(const char* name, uint32_t v, uint64_t unit) {
        if (!(v >> 15 & 1u)) return;
        s(" ").s(name).s("_mw=").u((v & 0x7FFFull) * 1000u >> (unit & 0xFu));
        s(" ").s(name).s("_us=").u(((4ull + (v >> 22 & 3u)) << (v >> 17 & 0x1Fu)) * 250000u >> (unit >> 16 & 0xFu));
    }
};

} // namespace

const PowerModel* find_model(const cpu::CpuModel& m) {
    if (m.vendor != cpu::Vendor::kIntel) return nullptr;
    for (const PowerModel& p : kModels)
        if (p.vfm == m.vfm()) return &p;
    return nullptr;
}

static void format_counters(const Counter* c, const char* prefix, uint64_t mask, ReadMsr read, void* ctx, uint32_t cpu, Out& o) {
    uint64_t v = 0;
    for (; c->name; ++c)
        if (read(ctx, cpu, c->msr, &v) == 0) o.s(" ").s(prefix).s(c->name).s("=").u(v & mask);
}

void format_package(const PowerModel& m, ReadMsr read, void* ctx, uint32_t package, uint32_t cpu, Sink sink, void* out) {
    Out o{sink, out};
    uint64_t v = 0;
    o.s("package=").u(package).s(" cpu=").u(cpu);
    if (read(ctx, cpu, kMsrTsc, &v) == 0) o.s(" tsc=").u(v);
    format_counters(m.states, "", ~uint64_t{0}, read, ctx, cpu, o);
    uint64_t unit = 0;
    if (read(ctx, cpu, kMsrPowerUnit, &unit) == 0 && unit != 0) {
        o.s(" shift=").u((unit >> 8) & 0x1Fu);
        format_counters(m.energy, "e_", 0xFFFFFFFFu, read, ctx, cpu, o);
        if (read(ctx, cpu, kMsrPkgPowerInfo, &v) == 0 && (v & 0x7FFFu) != 0) o.s(" tdp_mw=").u((v & 0x7FFFu) * 1000u >> (unit & 0xFu));
        if (read(ctx, cpu, kMsrPkgPowerLimit, &v) == 0) {
            o.power_limit("pl1", static_cast<uint32_t>(v), unit);
            o.power_limit("pl2", static_cast<uint32_t>(v >> 32) & 0x7FFFFFFFu, unit);
            o.s(" pl_locked=").u(v >> 63);
        }
    }
    if (read(ctx, cpu, kMsrPkgCstConfig, &v) == 0) {
        const char* limit = m.limits[v & 0xFu];
        o.s(" limit=").s(limit ? limit : "reserved").s(" locked=").u((v >> 15) & 1u);
        o.names(" demote=", (v >> 26) & 1u, (v >> 25) & 1u);
        o.names(" undemote=", (v >> 28) & 1u, (v >> 27) & 1u);
    }
    if (read(ctx, cpu, kMsrPkgThermStatus, &v) == 0) {
        o.events(" by_", v);
        o.events(" log_", v >> 1);
    }
    for (const Counter* c = m.reasons; c->name; ++c) {
        if (read(ctx, cpu, c->msr, &v) != 0) continue;
        o.reasons(" by_", c->name, v);
        o.reasons(" log_", c->name, v >> 16);
    }
}

void format_core(const PowerModel& m, ReadMsr read, void* ctx, uint32_t core, uint32_t cpu, Sink sink, void* out) {
    Out o{sink, out};
    uint64_t v = 0;
    o.s("core=").u(core).s(" cpu=").u(cpu);
    if (read(ctx, cpu, kMsrTsc, &v) == 0) o.s(" tsc=").u(v);
    format_counters(m.core_states, "", ~uint64_t{0}, read, ctx, cpu, o);
}

} // namespace hwmon::intel_power
