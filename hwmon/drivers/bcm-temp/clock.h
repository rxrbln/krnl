// The ARM clock shared by Raspberry Pi cores, in firmware limits
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "hal/bcm_mbox.h"
#include "power/cpu/cluster_poll.h"

namespace bcm {

struct ArmClock {
    uint32_t low = 0, high = 0, limit = 0;
    bool automatic = false, hot = false;

    template <class Mailbox> bool enable(const Mailbox& m) {
        using namespace hal::bcm;
        low = m.query_u32(kTagGetMinClockRate, kClockArm);
        high = m.query_u32(kTagGetMaxClockRate, kClockArm);
        limit = m.query_u32(kTagGetMaxTemp, 0);
        automatic = low >= 1000 && low < high && limit > 5000 && limit <= 125000;
        return automatic;
    }

    template <class Mailbox> void update(const Mailbox& m, power::ClusterPoll& poll) {
        using namespace hal::bcm;
        if (!automatic) return;
        const uint32_t rate = m.query_u32(kTagGetClockRate, kClockArm);
        const uint32_t temp = m.query_u32(kTagGetTemperature, 0);
        if (!temp || temp >= limit) hot = true;
        else if (temp < limit - 5000) hot = false;
        if (rate < low || rate > high) return;
        uint32_t want = low;
        if (!hot) {
            uint32_t khz;
            if (!poll.demand(~uint64_t{0}, rate / 1000, high / 1000, khz)) return;
            if (khz * 1000 > low) want = khz * 1000;
        }
        if (want != rate && !m.set_arm_clock_hz(want)) automatic = false;
    }
};

} // namespace bcm
