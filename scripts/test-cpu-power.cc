// Host test of the energy and idle state counters: which registers a CPU model reads and how they are shown
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "cpu/intel_power.h"
#include "hal/common/x86_cpu.h"
#include <cstdio>
#include <map>
#include <string>

using namespace hwmon;
using namespace hwmon::intel_power;

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s line %d: %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

using Msrs = std::map<uint32_t, uint64_t>;

static int32_t read_msr(void* ctx, uint32_t, uint32_t msr, uint64_t* out) {
    CHECK(hal::x86::msr_allowed(msr) && !hal::x86::msr_writable(msr));
    const Msrs& m = *static_cast<Msrs*>(ctx);
    const auto at = m.find(msr);
    if (at == m.end()) return -5;
    *out = at->second;
    return 0;
}

static void append(void* out, const char* s, size_t n) { static_cast<std::string*>(out)->append(s, n); }

static std::string package(uint32_t model, Msrs m) {
    cpu::CpuModel c;
    c.vendor = cpu::Vendor::kIntel, c.family = 6, c.model = model;
    const PowerModel* p = find_model(c);
    std::string s;
    if (p) format_package(*p, read_msr, &m, 0, 2, append, &s);
    return s;
}

int main() {
    hal::x86::CpuIdent id{};
    id.vendor = hal::x86::Vendor::kIntel;
    id.family = 6;
    id.model = 0x8E;
    for (uint32_t msr : {0x60Au, 0x60Bu, 0x60Cu, 0x633u, 0x634u, 0x635u}) {
        CHECK(hal::x86::irtl_allowed(id, msr));
        CHECK(!hal::x86::msr_writable(msr) && !hal::x86::msr_allowed(msr));
        auto other = id;
        other.model = 0x9E;
        CHECK(!hal::x86::irtl_allowed(other, msr));
        other = id;
        other.family = 15;
        CHECK(!hal::x86::irtl_allowed(other, msr));
        other = id;
        other.vendor = hal::x86::Vendor::kAmd;
        CHECK(!hal::x86::irtl_allowed(other, msr));
    }
    for (uint32_t msr : {0x609u, 0x60Du, 0x632u, 0x636u})
        CHECK(!hal::x86::irtl_allowed(id, msr));

    Msrs m = {{0x10, 1000}, {0x60D, 1}, {0x3F8, 2}, {0x3F9, 3}, {0x3FA, 4}, {0x630, 5}, {0x631, 6}, {0x632, 7}, {0x606, 0xA1003},
              {0x611, 0xFFFFFFFF00000008}, {0x639, 9}, {0x641, 10}, {0x619, 11}, {0x614, 136}, {0xE2, 0x1E008004}};
    CHECK(package(0x2A, m) == "package=0 cpu=2 tsc=1000 c2=1 c3=2 c6=3 c7=4 shift=16 e_package=8 e_cores=9 e_graphics=10 tdp_mw=17000"
                              " limit=c7 locked=1 demote=c1,c3 undemote=c1,c3");
    CHECK(package(0x45, m) == "package=0 cpu=2 tsc=1000 c2=1 c3=2 c6=3 c7=4 c8=5 c9=6 c10=7 shift=16 e_package=8 e_cores=9 e_graphics=10"
                              " e_dram=11 tdp_mw=17000 limit=c7 locked=1 demote=c1,c3 undemote=c1,c3");
    // Kaby Lake mobile has package C8-C10. The i7-7600U DRAM counter
    // remained zero under load, so only report package, cores and graphics.
    CHECK(package(0x8E, m) == "package=0 cpu=2 tsc=1000 c2=1 c3=2 c6=3 c7=4 c8=5 c9=6 c10=7 shift=16 e_package=8 e_cores=9 e_graphics=10"
                              " tdp_mw=17000 limit=c7 locked=1 demote=c1,c3 undemote=c1,c3");
    CHECK(package(0x8E, {{0x606, 0xA0E03}, {0x611, 42}, {0xE2, 0x8008}, {0x690, 1}}) ==
          "package=0 cpu=2 shift=14 e_package=42 limit=unlimited locked=1");
    cpu::CpuModel mobile{};
    mobile.vendor = cpu::Vendor::kIntel, mobile.family = 6, mobile.model = 0x8E;
    if (const PowerModel* p = find_model(mobile)) {
        Msrs core = {{0x10, 1000}, {0x3FC, 10}, {0x3FD, 20}, {0x3FE, 30}};
        std::string line;
        format_core(*p, read_msr, &core, 1, 1, append, &line);
        CHECK(line == "core=1 cpu=1 tsc=1000 c3=10 c6=20 c7=30");
    }
    mobile.vendor = cpu::Vendor::kAmd;
    CHECK(!find_model(mobile));
    // The same code stands for different states: 2 is C6 without retention on Sandy Bridge and C3 on Haswell.
    CHECK(package(0x2A, {{0xE2, 2}}) == "package=0 cpu=2 limit=c6n locked=0" && package(0x3C, {{0xE2, 2}}) == "package=0 cpu=2 limit=c3 locked=0");
    CHECK(package(0x2A, {{0xE2, 7}}) == "package=0 cpu=2 limit=unlimited locked=0" && package(0x3C, {{0xE2, 8}}) == "package=0 cpu=2 limit=unlimited locked=0");
    CHECK(package(0x2A, {{0xE2, 6}}) == "package=0 cpu=2 limit=reserved locked=0");
    CHECK(package(0x2A, {{0x606, 0}, {0x611, 0}}) == "package=0 cpu=2"); // a virtual machine without RAPL
    CHECK(package(0x17, m).empty());
    // 15 W over 28 s, 25 W over 2.44 ms, and limit 2 switched off; units of 1/8 W and 1/1024 s.
    CHECK(package(0x45, {{0x606, 0xA0E03}, {0x610, 0x004280C800DD8078}}) ==
          "package=0 cpu=2 shift=14 pl1_mw=15000 pl1_us=28000000 pl2_mw=25000 pl2_us=2441 pl_locked=0");
    CHECK(package(0x2A, {{0x606, 0xA0E03}, {0x610, 0x8000000000DD8078}}) ==
          "package=0 cpu=2 shift=14 pl1_mw=15000 pl1_us=28000000 pl_locked=1");
    CHECK(package(0x45, {{0x1B1, 0x88380C02}, {0x690, 0x0C000400}, {0x6B0, 0x05000100}, {0x6B1, 0}}) ==
          "package=0 cpu=2 by_package=power log_package=thermal,power by_cores=pl1 log_cores=pl1,pl2"
          " by_graphics=current log_graphics=current,pl1 by_ring=none log_ring=none");
    CHECK(package(0x2A, {{0x1B1, 0x3F}, {0x690, 1}}) == "package=0 cpu=2 by_package=thermal,prochot,critical log_package=thermal,prochot,critical");
    printf("%s test-cpu-power: %d failed\n", fails ? "FAIL" : "ok", fails);
    return fails != 0;
}
