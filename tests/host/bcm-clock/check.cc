// Raspberry Pi clock policy with simulated firmware and CPU counters
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cassert>
#include "../flash-test/kernel.h"
#include "hwmon/drivers/bcm-temp/clock.h"

using namespace hal::bcm;

struct Firmware {
    mutable uint32_t rate = 600000000;
    uint32_t temp = 40000, limit = 80000, high = 1500000000;
    mutable unsigned writes = 0;
    bool fail = false;
    uint32_t query_u32(uint32_t tag, uint32_t id) const {
        if (tag == kTagGetMaxTemp) return limit;
        if (tag == kTagGetTemperature) return temp;
        assert(id == kClockArm);
        if (tag == kTagGetMinClockRate) return 600000000;
        if (tag == kTagGetMaxClockRate) return high;
        assert(tag == kTagGetClockRate);
        return rate;
    }
    uint32_t set_arm_clock_hz(uint32_t hz) const {
        assert(hz >= 600000000 && hz <= high);
        ++writes;
        return fail ? 0 : (rate = hz);
    }
};

int main() {
    usr::ring_init(g_ring);
    Firmware m;
    bcm::ArmClock clock;
    power::ClusterPoll poll;
    abi::IpcMsg msg{};
    m.limit = 0;
    EXPECT(!clock.enable(m));
    m.limit = 80000;
    assert(clock.enable(m));
    auto tick = [&](auto& sample) { clock.update(m, sample); };
    auto step = [&](unsigned busy, unsigned idle, unsigned brief = 0) {
        g_files["/proc/cpuidle"] = "cpu0 busy_us=0 idle_us=" + std::to_string(busy + idle) + " brief_us=0\n"
            "cpu3 busy_us=" + std::to_string(busy) + " idle_us=" + std::to_string(idle) + " brief_us=" + std::to_string(brief) + "\n";
        g_now += 100000000;
        const auto recv = poll.receive(g_ring, msg, clock.automatic, tick);
        assert(recv.aux[1] == 100 && (recv.op_flags & abi::kIpcRecvTimeout));
    };
    step(100000, 0);
    assert(!m.writes);
    g_now += 50000000;
    assert(poll.receive(g_ring, msg, true, tick).aux[1] == 50);
    step(180000, 20000);
    assert(m.rate == 640000000);
    step(260000, 40000, 20000);
    assert(m.rate == m.high);
    m.temp = m.limit;
    step(360000, 40000, 20000);
    assert(m.rate == 600000000);
    m.temp -= 1000;
    step(460000, 40000, 20000);
    assert(m.rate == 600000000);
    m.temp = 73000;
    step(560000, 40000, 20000);
    assert(m.rate == m.high);
    m.temp = 0;
    step(660000, 40000, 20000);
    assert(m.rate == 600000000);
    m.temp = 45000;
    m.fail = true;
    step(760000, 40000, 20000);
    assert(!clock.automatic);
    assert(!poll.receive(g_ring, msg, false, tick).op_flags);
    m.high = m.rate;
    assert(!clock.enable(m)); // fixed firmware rate
    assert(!g_failed);
    puts("bcm-clock passed");
}
