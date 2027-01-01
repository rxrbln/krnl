// Boot tree and DVFS model for Apple Silicon
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cassert>
#include "../flash-test/kernel.h"
#include "power/drivers/apple-cpufreq/domain.h"

int main() {
    usr::ring_init(g_ring);
    usr::Vec<abi::CpuTopo> topo;
    assert(topo.push({.cpu = 3, .hw_id = 0}) && topo.push({.cpu = 0, .hw_id = 0x100}));
    g_files = {
        {"/dev/dt/cpus/cpu@0/reg", cells({0, 0})},
        {"/dev/dt/cpus/cpu@0/performance-domains", cells({11})},
        {"/dev/dt/cpus/cpu@0/operating-points-v2", cells({21})},
        {"/dev/dt/cpus/cpu@100/reg", cells({0, 0x100})},
        {"/dev/dt/cpus/cpu@100/performance-domains", cells({12})},
        {"/dev/dt/cpus/cpu@100/operating-points-v2", cells({22})}
    };
    auto table = [](const std::string& name, unsigned handle, unsigned high) {
        g_files[name + "phandle"] = cells({handle});
        g_files[name + "compatible"] = text("operating-points-v2");
        g_files[name + "slow/opp-level"] = cells({1});
        g_files[name + "slow/opp-hz"] = cells({0, 600000000});
        g_files[name + "fast/opp-level"] = cells({high});
        g_files[name + "fast/opp-hz"] = cells({0, 2500000000u});
        g_files[name + "turbo/turbo-mode"] = "";
        g_files[name + "turbo/opp-level"] = cells({12});
        g_files[name + "turbo/opp-hz"] = cells({0, 3400000000u});
        g_files[name + "unavailable/status"] = text("disabled");
    };
    table("/dev/dt/opp-table-0/", 21, 7);
    table("/dev/dt/opp-table-1/", 22, 19);
    apple::DomainTree tree(g_ring);
    apple::Domain e, p, missing;
    EXPECT(!tree.discover(13, topo, 15, missing));
    assert(!tree.discover(12, topo, 15, missing) && !missing.automatic);
    assert(tree.discover(11, topo, 15, e) && tree.discover(12, topo, 31, p));
    assert(e.members == 8 && p.members == 1 && !p.khz[12] && p.highest == 2500000);
    assert(g_open.empty());

    using namespace apple;
    uint64_t m1[32]{}, m2[32]{};
    ClusterDvfs d1, d2;
    assert(d1.init(reinterpret_cast<uintptr_t>(m1), DvfsVariant::kM1));
    assert(d2.init(reinterpret_cast<uintptr_t>(m2), DvfsVariant::kM2Plus));
    auto& c1 = m1[kDvfsRegCmd / 8];
    auto& c2 = m2[kDvfsRegCmd / 8];
    constexpr uint64_t keep = uint64_t{1} << 40;
    c1 = keep;
    c2 = keep | 0xf000;
    m1[kDvfsRegStatus / 8] = 0x77;
    m2[kDvfsRegStatus / 8] = 0x21;
    power::ClusterPoll poll;
    auto step = [&](const char* s) {
        poll.sample(s, s + strlen(s));
        e.update(d1, poll);
        p.update(d2, poll);
    };
    step("cpu0 busy_us=100000 idle_us=0\ncpu3 busy_us=0 idle_us=100000\n");
    assert(c1 == keep && c2 == (keep | 0xf000));
    step("cpu0 busy_us=200000 idle_us=0\ncpu3 busy_us=0 idle_us=200000\n");
    assert(c1 == (keep | kDvfsCmdSet | 0x1001));
    assert(c2 == (keep | kDvfsCmdSet | 0xf013));

    c1 = kDvfsCmdBusy;
    c2 = keep;
    m2[kDvfsRegStatus / 8] = 0x33; // hardware below requested state
    step("cpu0 busy_us=300000 idle_us=0\ncpu3 busy_us=0 idle_us=300000\n");
    assert(c1 == kDvfsCmdBusy && c2 == keep);
    m2[kDvfsRegStatus / 8] = 0x21;
    step("cpu3 busy_us=0 idle_us=400000\n");
    step("cpu0 busy_us=900000 idle_us=0\n");
    assert(c2 == keep); // fresh baseline after rejoining
    p.automatic = false;
    step("cpu0 busy_us=1000000 idle_us=0\n");
    assert(c2 == keep);
    assert(!g_failed);
    puts("apple-cpufreq passed");
}
