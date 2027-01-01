// Shared clock domains, counter resets and timed IPC on a simulated kernel
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../flash-test/kernel.h"
#include "power/cpu/cluster_poll.h"

int main() {
    usr::ring_init(g_ring);
    power::ClusterPoll poll;
    abi::IpcMsg msg{};
    uint32_t want = 0, ticks = 0;
    const auto tick = [&](auto&) { ++ticks; };
    auto& text = g_files["/proc/cpuidle"];
    const auto next = [&] {
        g_now += 100000000;
        auto q = poll.receive(g_ring, msg, true, tick);
        EXPECT((q.op_flags & abi::kIpcRecvTimeout) && q.aux[1] == 100);
    };
    text = "cpu0 busy_us=100 idle_us=100\ncpu3 busy_us=100 idle_us=100\n";
    next();
    EXPECT(!poll.demand(9, 1000, 3000, want));
    g_now += 50000000;
    EXPECT(poll.receive(g_ring, msg, true, tick).aux[1] == 50 && ticks == 1);
    text = "cpu0 busy_us=100 idle_us=100100\ncpu3 busy_us=80100 idle_us=20100 brief_us=20000\n";
    next();
    EXPECT(poll.demand(1, 1000, 3000, want) && want == 0);
    EXPECT(poll.demand(8, 1000, 3000, want) && want == 3000);
    text = "cpu0 busy_us=100 idle_us=200100\ncpu3 busy_us=80100 idle_us=120100 brief_us=20000\n";
    next();
    EXPECT(poll.demand(9, 3000, 3000, want) && want == 1500);
    text = "cpu0 busy_us=100 idle_us=300100\n";
    next();
    EXPECT(!poll.demand(8, 1000, 3000, want));
    text = "cpu3 busy_us=900000 idle_us=120100\n";
    next();
    EXPECT(!poll.demand(8, 1000, 3000, want));
    text = "cpu3 busy_us=1 idle_us=1\n";
    next();
    EXPECT(!poll.demand(8, 1000, 3000, want));
    text = "cpu3 busy_us=100001 idle_us=1\n";
    next();
    EXPECT(poll.demand(8, 1000, 3000, want) && want == 3000);
    text = "cpu3 busy_us=200001 idle_us=1"; // truncated snapshot
    next();
    EXPECT(!poll.demand(8, 1000, 3000, want));
    EXPECT(!poll.receive(g_ring, msg, false, tick).op_flags);

    // A fixed array in a HAL uses the same interval and domain logic.
    power::ClusterCpu cores[2]{};
    for (auto& c : cores) c.sample(1, 1, 0);
    cores[0].sample(1, 100001, 0);
    cores[1].sample(80001, 20001, 0);
    const auto d = power::cluster_demand(cores, 2, 3, 1500, 3000);
    EXPECT(d.valid && d.speed == 1600 && d.load == 80);
    printf("cluster-governor: %u checks, %u failures\n", g_checks, g_failed);
    return g_failed != 0;
}
