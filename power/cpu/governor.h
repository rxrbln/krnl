// Chooses the speed of a CPU from its load
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace power {

// What the hardware, or the governor, should prefer, as an 8-bit scale from performance to saving.
enum Preference : uint8_t { kPerformance = 0x00, kBalanced = 0x80, kPowerSave = 0xC0 };

// Idle time in short sleeps mostly waits for another CPU or a device that this one gives work to: both sides of such
// an exchange sleep a part of the time, and only a higher speed shortens it. Unless saving is preferred, it counts as busy.
constexpr uint64_t waiting(uint64_t brief_us, uint8_t preference) { return preference <= 128 ? brief_us : 0; }

// The speed is the lowest one at which the CPU would be busy for a target share of the time. A CPU that had next
// to no idle time says nothing about how much it needs and gets the highest. Speeds have any unit.
class LoadMeter {
public:
    // Ends an interval and starts the next one.
    void sample(uint64_t busy_us, uint64_t idle_us);
    // Cumulative counters, including the time spent in short waits.
    // A new or reset counter starts a baseline, without a usable interval.
    bool sample(uint64_t busy, uint64_t idle, uint64_t brief, uint8_t preference);
    // Takes the last interval, in which the CPU ran at `speed`, into account.
    void judge(uint32_t speed, uint32_t highest, uint8_t preference);
    uint32_t load() const { return total_ ? static_cast<uint32_t>(busy_ * 100 / total_) : 0; } // percent
    // Rises at once and falls gradually: work that comes in bursts finds the CPU fast.
    uint32_t needed() const { return need_; }

private:
    uint64_t busy_at_ = 0, idle_at_ = 0, busy_ = 0, total_ = 0;
    uint32_t need_ = 0;
    bool baseline_ = false;
};

// Busy share in percent that a preference between 0 (performance) and 255 (saving) aims at.
constexpr uint32_t target_load(uint8_t preference) { return 60 + preference * 30u / 255; }

// Time in which an idle CPU goes from its highest speed to 0.
constexpr uint32_t fall_us(uint8_t preference) { return preference <= 128 ? 200'000 : 60'000; }

// One history per logical CPU, even when several CPUs share a clock.
// The HAL can use fixed storage and a server can size it as CPUs appear.
inline constexpr uint32_t kClusterIntervalUs = 100'000;

struct ClusterCpu {
    LoadMeter meter;
    bool ready = false;

    void sample(uint64_t busy, uint64_t idle, uint64_t brief) {
        ready = meter.sample(busy, idle, brief, kBalanced);
    }
};

struct ClusterDemand {
    uint32_t speed = 0, load = 0;
    bool valid = false;
};

// Each bit in members names a logical CPU. Judge each clock domain once per interval.
ClusterDemand cluster_demand(ClusterCpu* cpus, size_t count, uint64_t members, uint32_t current, uint32_t highest);

// Calls fn(cpu, busy_us, idle_us, brief_us) for the CPUs in the text of /proc/cpuidle.
template <class F> void each_cpu_time(const char* p, const char* end, const F& fn) {
    const auto word = [&](const char* s) {
        const char* q = p;
        while (*s && q < end && *q == *s) ++q, ++s;
        return *s ? false : (p = q, true);
    };
    const auto number = [&] {
        uint64_t v = 0;
        while (p < end && *p >= '0' && *p <= '9') v = v * 10 + static_cast<uint64_t>(*p++ - '0');
        return v;
    };
    while (p < end) {
        if (word("cpu")) {
            const uint32_t cpu = static_cast<uint32_t>(number());
            if (word(" busy_us=")) {
                const uint64_t busy = number();
                if (word(" idle_us=")) {
                    const uint64_t idle = number();
                    fn(cpu, busy, idle, word(" brief_us=") ? number() : 0);
                }
            }
        }
        while (p < end && *p++ != '\n') {}
    }
}

} // namespace power
